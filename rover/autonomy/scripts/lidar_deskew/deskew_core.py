#!/usr/bin/env python3
"""
deskew_core.py - IMU (+ optional odometry) motion compensation for the RoboSense Airy.

No ROS imports: the rover node (lidar_deskew_node.py), the offline evaluator
(airy_deskew_eval.py) and the unit tests all run this same code.

Model
-----
A spinning lidar takes ~100 ms per scan. If the sensor moves during that time, each point
is measured from a slightly different pose, so walls bend or double ("skew"). For every point
we know its own timestamp, so we can move it into the frame the sensor had at one reference
time (the scan end by default, same convention as RKO-LIO and FAST-LIO):

    p_ref = R_ref^T ( R(t) p + x(t) - x_ref )

R(t), x(t) is the pose of the cloud frame at time t. They come from
  * rotation:    the gyro, rotated into the cloud frame and bias-corrected, integrated over the scan;
  * translation: the velocity of the cloud frame's origin. On the rover we get it from an
                 odometry source (wheel/EKF/ZED/FAST-LIO) as the velocity of the base frame,
                 plus the lever-arm term from rotating about the base:  v_o = v_b - w x b,
                 where b is the base origin written in the cloud frame.
                 Without odometry, v_b = 0 and b is the point assumed to stay still
                 (the sensor centre when the lidar is hand-held / on a turntable).
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

TIME_FIELDS = ("timestamp", "time", "t", "timestamps", "stamps")
PF_DTYPES = {1: "i1", 2: "u1", 3: "i2", 4: "u2", 5: "i4", 6: "u4", 7: "f4", 8: "f8"}
TIME_QUANTUM = 2e-5  # s; points closer in time than this share one pose (2.5 rad/s * 20 us * 30 m = 1.5 mm)


# --------------------------------------------------------------------------------------
# PointCloud2 <-> numpy (works for rclpy messages and rosbags messages alike)
# --------------------------------------------------------------------------------------
def cloud_dtype(msg) -> np.dtype:
    endian = ">" if msg.is_bigendian else "<"
    names, formats, offsets = [], [], []
    for f in msg.fields:
        if f.count == 1 and f.datatype in PF_DTYPES:
            names.append(f.name)
            formats.append(endian + PF_DTYPES[f.datatype])
            offsets.append(f.offset)
    return np.dtype({"names": names, "formats": formats, "offsets": offsets, "itemsize": msg.point_step})


def cloud_to_struct(msg) -> np.ndarray:
    """PointCloud2 -> writable structured array (one record per point, all fields kept)."""
    dtype = cloud_dtype(msg)
    n = msg.width * msg.height
    raw = np.frombuffer(msg.data, dtype=np.uint8)
    row_bytes = msg.width * msg.point_step
    if msg.height > 1 and msg.row_step != row_bytes:  # drop row padding
        raw = raw.reshape(msg.height, msg.row_step)[:, :row_bytes].reshape(-1)
    return np.frombuffer(raw.tobytes(), dtype=dtype, count=n).copy()


def struct_xyz(arr: np.ndarray) -> np.ndarray:
    return np.stack([arr["x"], arr["y"], arr["z"]], axis=1).astype(np.float64)


def struct_time_field(arr: np.ndarray):
    return next((n for n in TIME_FIELDS if n in arr.dtype.names), None)


def to_absolute_seconds(t_raw: np.ndarray, header: float):
    """Per-point times -> absolute seconds. Handles absolute/relative and s/ns.
    Returns (t, mode) with mode 'absolute' | 'relative' | 'empty'."""
    finite = t_raw[np.isfinite(t_raw)]
    if finite.size == 0:
        return None, "empty"
    t = t_raw.astype(np.float64, copy=True)
    if np.max(np.abs(finite)) > 1e15:  # absolute nanoseconds
        t *= 1e-9
    lo, hi = np.nanmin(t), np.nanmax(t)
    if abs(lo - header) < 1.0 or abs(hi - header) < 1.0:
        return t, "absolute"
    span = np.nanmax(np.abs(t))
    if span > 1.0:  # a ~0.1 s scan: offsets up to ~1e8 in ns, ~1e5 in us, ~100 in ms
        t *= 1e-9 if span > 1e6 else 1e-6 if span > 1e3 else 1e-3
    return t + header, "relative"


# FAST-LIO2's Velodyne handler (preprocess.lidar_type: 2) reads PCL fields by name: float x/y/z/intensity, a
# float32 'time' RELATIVE to the header stamp (timestamp_unit 0 = seconds) and uint16 'ring'. rslidar_sdk's XYZIRT
# has uint8 intensity and an ABSOLUTE float64 'timestamp', so PCL silently zeroes both and FAST-LIO falls back to
# guessing point times from the yaw angle, assuming a Velodyne-style clockwise spin. The driver's pitch=pi flip
# reverses the spin direction in the published frame, so if the Airy spins like a Velodyne the guess runs backwards
# and FAST-LIO adds skew instead of removing it. Real per-point times avoid the guess altogether.
VELODYNE_DTYPE = np.dtype({"names": ["x", "y", "z", "intensity", "time", "ring"],
                           "formats": ["<f4", "<f4", "<f4", "<f4", "<f4", "<u2"],
                           "offsets": [0, 4, 8, 12, 16, 20], "itemsize": 24})
VELODYNE_FIELDS = [("x", 0, 7), ("y", 4, 7), ("z", 8, 7), ("intensity", 12, 7), ("time", 16, 7), ("ring", 20, 4)]


def to_velodyne_struct(arr: np.ndarray, t_abs: np.ndarray):
    """rslidar XYZIRT records + absolute point times -> (Velodyne/FAST-LIO records, scan start time).

    Drops points with a non-finite position or time. The latest point is moved to the end of the array,
    because FAST-LIO only trusts the 'time' field when the last point's time is > 0."""
    ok = np.isfinite(t_abs) & np.isfinite(arr["x"]) & np.isfinite(arr["y"]) & np.isfinite(arr["z"])
    src, t = arr[ok], t_abs[ok]
    out = np.zeros(len(src), VELODYNE_DTYPE)
    if not len(src):
        return out, None
    t0 = float(t.min())
    for name in ("x", "y", "z"):
        out[name] = src[name]
    if "intensity" in src.dtype.names:
        out["intensity"] = src["intensity"]
    if "ring" in src.dtype.names:
        out["ring"] = src["ring"]
    out["time"] = t - t0
    last = int(np.argmax(out["time"]))
    out[[last, -1]] = out[[-1, last]]
    return out, t0


# --------------------------------------------------------------------------------------
# Gyro bias: re-estimated every time the sensor sits still for `window_s`
# --------------------------------------------------------------------------------------
class GyroBiasEstimator:
    def __init__(self, window_s: float = 1.0, still_gyro: float = 0.03, still_acc_rel: float = 0.02,
                 alpha: float = 0.3):
        self.window_s, self.still_gyro, self.still_acc_rel, self.alpha = window_s, still_gyro, still_acc_rel, alpha
        self.bias = np.zeros(3)
        self.has_bias = False
        self.updates = 0
        self._t, self._w, self._a = [], [], []

    def add(self, t: float, gyro: np.ndarray, acc_norm: float, moving: bool = False) -> bool:
        """Feed one raw IMU sample. Returns True when the bias was just updated.

        moving: another source (rover odometry) says the robot is moving. The current window is dropped, because a
        slow, steady turn looks exactly like a still gyro with a larger bias."""
        if moving:
            self._t, self._w, self._a = [], [], []
            return False
        self._t.append(t)
        self._w.append(np.asarray(gyro, float))
        self._a.append(float(acc_norm))
        if self._t[-1] - self._t[0] < self.window_s:
            return False
        w, a = np.asarray(self._w), np.asarray(self._a)
        self._t, self._w, self._a = [], [], []
        mean = w.mean(axis=0)
        still = (np.linalg.norm(w - mean, axis=1).max() < self.still_gyro
                 and a.std() < self.still_acc_rel * max(a.mean(), 1e-9)
                 and np.linalg.norm(mean - (self.bias if self.has_bias else 0.0)) < 0.2)
        if not still:
            return False
        self.bias = mean if not self.has_bias else (1 - self.alpha) * self.bias + self.alpha * mean
        self.has_bias = True
        self.updates += 1
        return True


# --------------------------------------------------------------------------------------
# Motion over one scan
# --------------------------------------------------------------------------------------
@dataclass
class Track:
    t: np.ndarray          # (K,) grid times
    rot: Rotation          # (K,) orientation of the cloud frame at t[k], relative to t[0]
    pos: np.ndarray        # (K,3) position of the cloud-frame origin at t[k], in the t[0] frame

    def at(self, times: np.ndarray):
        times = np.clip(np.asarray(times, float), self.t[0], self.t[-1])
        rot = Slerp(self.t, self.rot)(times)
        pos = np.stack([np.interp(times, self.t, self.pos[:, k]) for k in range(3)], axis=1)
        return rot, pos


def integrate_track(t_imu: np.ndarray, w_imu: np.ndarray, t_lo: float, t_hi: float,
                    v_lin=None, b=None) -> Track:
    """Pose of the cloud frame over [t_lo, t_hi].

    t_imu, w_imu : IMU times (s) and bias-corrected angular velocity IN THE CLOUD FRAME (rad/s).
                   Samples outside [t_lo, t_hi] are used for interpolation at the ends; before the
                   first / after the last sample the rate is held constant.
    v_lin        : (3,) velocity of point b, in the cloud frame (m/s). None = 0.
    b            : (3,) point (in the cloud frame) that moves with velocity v_lin, e.g. the base
                   origin when v_lin comes from rover odometry. None = cloud origin.
    """
    if t_hi <= t_lo:
        t_hi = t_lo + 1e-6
    t_imu = np.asarray(t_imu, float)
    w_imu = np.asarray(w_imu, float).reshape(-1, 3)
    if t_imu.size == 0:
        t_imu, w_imu = np.array([t_lo]), np.zeros((1, 3))
    inside = t_imu[(t_imu > t_lo) & (t_imu < t_hi)]
    g = np.concatenate([[t_lo], inside, [t_hi]])
    w = np.stack([np.interp(g, t_imu, w_imu[:, k]) for k in range(3)], axis=1)
    v_lin = np.zeros(3) if v_lin is None else np.asarray(v_lin, float)
    b = np.zeros(3) if b is None else np.asarray(b, float)
    v_o = v_lin[None, :] - np.cross(w, b[None, :])          # velocity of the cloud origin, cloud frame

    dt = np.diff(g)
    steps = Rotation.from_rotvec(0.5 * (w[1:] + w[:-1]) * dt[:, None])
    q = np.empty((len(g), 4))
    pos = np.zeros((len(g), 3))
    cur = Rotation.identity()
    q[0] = cur.as_quat()
    for k in range(len(dt)):
        nxt = cur * steps[k]
        pos[k + 1] = pos[k] + 0.5 * (cur.apply(v_o[k]) + nxt.apply(v_o[k + 1])) * dt[k]
        cur = nxt
        q[k + 1] = cur.as_quat()
    return Track(g, Rotation.from_quat(q), pos)


def deskew_points(xyz: np.ndarray, t: np.ndarray, track: Track, t_ref: float) -> np.ndarray:
    """Move every point into the cloud frame at time t_ref. NaN points stay NaN.

    Points closer in time than TIME_QUANTUM share one pose. The Airy fires whole columns at once and publishes
    them in time order (~1800 distinct times per scan), so the shared poses are found in O(N) without sorting;
    unordered clouds fall back to np.unique.
    """
    tq = np.rint((np.asarray(t, float) - track.t[0]) * (1.0 / TIME_QUANTUM))
    step = np.diff(tq)
    if len(tq) and np.all(step >= 0):                       # time-ordered (rslidar_sdk): run-length groups
        starts = np.empty(len(tq), bool)
        starts[0] = True
        np.greater(step, 0, out=starts[1:])
        ut = tq[starts]
        counts = np.diff(np.append(np.flatnonzero(starts), len(tq)))
        expand = lambda a: np.repeat(a, counts, axis=0)  # noqa: E731
    else:
        ut, inv = np.unique(tq, return_inverse=True)
        expand = lambda a: a[inv]  # noqa: E731
    rot, pos = track.at(track.t[0] + ut * TIME_QUANTUM)
    rot_ref, pos_ref = track.at(np.array([t_ref]))
    ref_inv = rot_ref.inv()
    m = (ref_inv * rot).as_matrix()                          # (U,3,3)
    d = ref_inv.apply(pos - pos_ref)                         # (U,3)
    return np.einsum("nij,nj->ni", expand(m), xyz) + expand(d)


def deskew_scan(xyz: np.ndarray, t: np.ndarray, t_imu: np.ndarray, w_imu_cloud: np.ndarray,
                t_ref: float | None = None, v_lin=None, b=None):
    """One call: integrate motion over the scan and deskew it. Returns (xyz_out, t_ref, track)."""
    finite = np.isfinite(t)
    lo, hi = float(np.min(t[finite])), float(np.max(t[finite]))
    t_ref = hi if t_ref is None else float(t_ref)
    track = integrate_track(t_imu, w_imu_cloud, min(lo, t_ref), max(hi, t_ref), v_lin, b)
    tt = np.where(finite, t, t_ref)
    return deskew_points(xyz, tt, track, t_ref), t_ref, track


# --------------------------------------------------------------------------------------
# Extrinsics helpers
# --------------------------------------------------------------------------------------
def axes_to_quat(up: str, x_down: str) -> np.ndarray:
    """Physical axis check -> quaternion [qx qy qz qw] mapping IMU-frame vectors into the cloud frame.
    up:     IMU axis reading +1 g while the cloud frame is upright and still, e.g. '+z' or '-z'
    x_down: tip so the cloud +x side goes down; the IMU axis whose reading drops, e.g. '+x'."""
    def parse(s):
        s = s.strip().lower()
        name = s.lstrip("+-")
        if name not in ("x", "y", "z"):
            raise ValueError(f"axis must look like +x, -y, +z (got {s!r})")
        v = np.zeros(3)
        v["xyz".index(name)] = -1.0 if s.startswith("-") else 1.0
        return v
    z_i, x_i = parse(up), parse(x_down)
    if abs(z_i @ x_i) > 0.5:
        raise ValueError("up and x-down must be different IMU axes")
    R = np.vstack([x_i, np.cross(z_i, x_i), z_i])  # rows: cloud axes in IMU coords
    q = Rotation.from_matrix(R).as_quat()
    q = -q if q[3] < 0 else q
    q[np.abs(q) < 1e-12] = 0.0
    return q


def fast_lio_extrinsic(q_cloud_from_imu, sensor_origin_in_cloud=(0.0, 0.0, 0.0)):
    """FAST-LIO's extrinsic_R / extrinsic_T are the LiDAR pose in the IMU frame (p_imu = R p_lidar + T),
    i.e. the INVERSE of q_cloud_from_imu. The Airy's IMU sits inside the sensor, so T is the cloud-frame
    origin seen from the sensor centre (zero unless the driver transform shifts the cloud)."""
    R_ci = Rotation.from_quat(q_cloud_from_imu)
    R_ic = R_ci.inv()
    T = R_ic.apply(-np.asarray(sensor_origin_in_cloud, float))
    return R_ic.as_matrix(), T


def solve_rotation(a: np.ndarray, b: np.ndarray, w=None):
    """Wahba / Kabsch: rotation R minimising sum_i w_i |a_i - R b_i|^2.

    Returns (Rotation, observability). observability = second / first singular value of the weighted
    cross-covariance: near 0 means all pairs point along one axis, so rotation about that axis is unknown."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    w = np.ones(len(a)) if w is None else np.asarray(w, float)
    B = (w[:, None] * a).T @ b
    U, S, Vt = np.linalg.svd(B)
    D = np.diag([1.0, 1.0, np.sign(np.linalg.det(U @ Vt)) or 1.0])
    return Rotation.from_matrix(U @ D @ Vt), float(S[1] / max(S[0], 1e-12))


def nearest_axis_rotation(rot: Rotation):
    """Closest of the 24 axis-aligned rotations (IMU chips are almost always mounted that way).
    Returns (Rotation, angle_deg between them)."""
    best, best_tr = None, -np.inf
    R = rot.as_matrix()
    for perm in ((0, 1, 2), (0, 2, 1), (1, 0, 2), (1, 2, 0), (2, 0, 1), (2, 1, 0)):
        for signs in np.array(np.meshgrid([1, -1], [1, -1], [1, -1])).T.reshape(-1, 3):
            P = np.zeros((3, 3))
            P[np.arange(3), perm] = signs
            if np.linalg.det(P) < 0:
                continue
            tr = np.trace(R.T @ P)
            if tr > best_tr:
                best, best_tr = P, tr
    snapped = Rotation.from_matrix(best)
    return snapped, float(np.degrees((snapped.inv() * rot).magnitude()))


class ClockOffset:
    """Offset between the lidar clock and the ROS clock, from messages stamped on one and received on the other.

    With rslidar_sdk's use_lidar_clock: true, clouds and IMU are stamped by the Airy's own clock (seconds since it
    powered up), while odometry uses ROS time. received - stamp = offset + transport delay, and the delay only adds,
    so the smallest value over the last `window_s` seconds is the offset (to within a few ms). Messages from a
    backlog (old stamps delivered late) give larger values and so never win the minimum."""

    def __init__(self, window_s: float = 5.0):
        self.window_s = window_s
        self._q: deque = deque()  # (received, offset), offsets increasing: a sliding-window minimum

    def add(self, stamp: float, received: float):
        off = received - stamp
        while self._q and self._q[0][0] < received - self.window_s:
            self._q.popleft()
        while self._q and self._q[-1][1] >= off:
            self._q.pop()
        self._q.append((received, off))

    @property
    def offset(self):
        """ROS time minus lidar time (s), or None before any message."""
        return self._q[0][1] if self._q else None


class ImuBuffer:
    """Time-ordered ring buffer of (t, w_cloud) for the node."""

    def __init__(self, seconds: float = 2.0):
        self.seconds = seconds
        self.t: deque = deque()
        self.w: deque = deque()

    def add(self, t: float, w: np.ndarray):
        if self.t and t <= self.t[-1]:
            return  # duplicate / out of order (e.g. doubled publishers on bag replay)
        self.t.append(t)
        self.w.append(np.asarray(w, float))
        while self.t and self.t[-1] - self.t[0] > self.seconds:
            self.t.popleft()
            self.w.popleft()

    @property
    def latest(self) -> float:
        return self.t[-1] if self.t else -np.inf

    def window(self, lo: float, hi: float, pad: float = 0.02):
        if not self.t:
            return np.zeros(0), np.zeros((0, 3))
        t = np.fromiter(self.t, float, len(self.t))
        m = (t >= lo - pad) & (t <= hi + pad)
        if not m.any():  # keep the nearest sample so the rate is held, not zeroed
            m[np.argmin(np.abs(t - hi))] = True
        w = np.asarray(self.w)[m]
        return t[m], w
