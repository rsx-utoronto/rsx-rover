#!/usr/bin/env python3
"""
airy_deskew_eval.py - offline checks and deskew evaluation for the RoboSense Airy.

Works directly on ROS 2 bags (no ROS install needed). Requires:
    pip install rosbags numpy scipy matplotlib

Commands
--------
  inspect   Sanity-check a bag before deskewing: topic rates, per-point timestamp
            format, IMU units (g vs m/s^2), gyro bias, gravity direction,
            and whether the IMU and lidar share a clock.

  evaluate  Measure how much deskewing helps. Each scan is aligned (rigid ICP)
            to a map built from the first few seconds while the robot is still.
            A skewed scan cannot be aligned perfectly by a rigid transform, so its
            fit error goes up with motion. Compares:
              raw - the scan straight from the driver
              own - the rover node's deskew (deskew_core.py, the exact code lidar_deskew_node runs):
                    gyro rotation, plus translation when --odom-topic is given
              rko - RKO-LIO's /rko_lio/deskewed_scan (if it's in the bag)

  axes      Turn the physical IMU axis check into the IMU->lidar quaternion used by
            lidar_deskew_node (imu_to_cloud_quat_xyzw), RKO-LIO (extrinsic_imu2base),
            'evaluate' (--imu-to-lidar-quat), and FAST-LIO2 (extrinsic_R / extrinsic_T).

Typical use
-----------
  python3 airy_deskew_eval.py inspect  bags/spin_fast
  python3 airy_deskew_eval.py axes --up=+z --x-down=+x      (use '=' so a leading minus works: --up=-z)
  python3 airy_deskew_eval.py evaluate bags/spin_fast --imu-to-lidar-quat QX QY QZ QW --out results/spin_fast
  python3 airy_deskew_eval.py evaluate bags/drive --imu-to-lidar-quat ... --odom-topic /odom/ekf \\
          --base-in-cloud BX BY BZ --out results/drive          (rover driving: adds translation)

Every run must start with the robot still for at least --ref-seconds (default 2 s).
"""

from __future__ import annotations

import argparse
import csv
import sys
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation, Slerp

try:
    from rosbags.highlevel import AnyReader
    from rosbags.typesys import Stores, get_typestore
except ImportError:  # pragma: no cover
    sys.exit("Missing dependency: pip install rosbags numpy scipy matplotlib")

sys.path.insert(0, str(Path(__file__).resolve().parent))
from deskew_core import (axes_to_quat, cloud_to_struct, deskew_scan, fast_lio_extrinsic,  # noqa: E402
                         nearest_axis_rotation, solve_rotation, struct_time_field, struct_xyz,
                         to_absolute_seconds)

G = 9.80665
LOST_INLIERS = 0.2  # fraction of scan points within 10 cm of the map below which tracking is "lost"
PF_NAMES = {1: "INT8", 2: "UINT8", 3: "INT16", 4: "UINT16", 5: "INT32", 6: "UINT32", 7: "FLOAT32", 8: "FLOAT64"}


# --------------------------------------------------------------------------------------
# Bag reading
# --------------------------------------------------------------------------------------
def open_reader(bag: Path) -> AnyReader:
    return AnyReader([bag], default_typestore=get_typestore(Stores.ROS2_HUMBLE))


def stamp_to_sec(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def cloud_fields(msg) -> dict:
    return {f.name: (f.datatype, f.offset, f.count) for f in msg.fields}


def cloud_to_arrays(msg):
    """PointCloud2 -> (xyz float64 (N,3), raw per-point time or None, time field name, ring or None)."""
    arr = cloud_to_struct(msg)
    tname = struct_time_field(arr)
    t = arr[tname].astype(np.float64) if tname else None
    ring = arr["ring"].astype(np.int64) if "ring" in arr.dtype.names else None
    return struct_xyz(arr), t, tname, ring


@dataclass
class OdomData:
    t: np.ndarray      # (N,)
    v: np.ndarray      # (N,3) linear velocity in the odometry child (base) frame


def read_odom(bag: Path, topic: str) -> OdomData:
    ts, vs, ps, qs = [], [], [], []
    with open_reader(bag) as reader:
        conns = [c for c in reader.connections if c.topic == topic]
        if not conns:
            raise SystemExit(f"Odometry topic {topic} not found in {bag}")
        for conn, _, raw in reader.messages(connections=conns):
            m = reader.deserialize(raw, conn.msgtype)
            ts.append(stamp_to_sec(m.header.stamp))
            tw = m.twist.twist.linear
            vs.append((tw.x, tw.y, tw.z))
            pp = m.pose.pose
            ps.append((pp.position.x, pp.position.y, pp.position.z))
            qs.append((pp.orientation.x, pp.orientation.y, pp.orientation.z, pp.orientation.w))
    t, v, p = np.asarray(ts), np.asarray(vs, float), np.asarray(ps, float)
    if not np.any(v) and len(t) > 1:  # twist not filled (e.g. FAST-LIO): differentiate the pose, same as the node
        R = Rotation.from_quat(np.asarray(qs, float))
        dv = np.diff(p, axis=0) / np.maximum(np.diff(t), 1e-6)[:, None]
        v = np.vstack([np.zeros((1, 3)), R[1:].inv().apply(dv)])
    return OdomData(t, v)


@dataclass
class ImuData:
    t: np.ndarray      # (N,)
    gyro: np.ndarray   # (N,3) rad/s, IMU frame
    accel: np.ndarray  # (N,3) as published (g or m/s^2)


def read_imu(bag: Path, topic: str) -> ImuData:
    ts, gy, ac = [], [], []
    with open_reader(bag) as reader:
        conns = [c for c in reader.connections if c.topic == topic]
        if not conns:
            raise SystemExit(f"IMU topic {topic} not found in {bag}")
        for conn, _, raw in reader.messages(connections=conns):
            m = reader.deserialize(raw, conn.msgtype)
            ts.append(stamp_to_sec(m.header.stamp))
            gy.append((m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z))
            ac.append((m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z))
    t = np.asarray(ts)
    order = np.argsort(t, kind="stable")
    t, gy, ac = t[order], np.asarray(gy)[order], np.asarray(ac)[order]
    keep = np.concatenate([[True], np.diff(t) > 0])  # drop duplicate stamps (e.g. doubled publishers)
    return ImuData(t[keep], gy[keep], ac[keep])


# --------------------------------------------------------------------------------------
# inspect
# --------------------------------------------------------------------------------------
def cmd_inspect(a):
    bag = Path(a.bag)
    print(f"\n=== Bag: {bag}")
    with open_reader(bag) as reader:
        dur = (reader.end_time - reader.start_time) * 1e-9
        print(f"Duration: {dur:.1f} s")
        for c in sorted(reader.connections, key=lambda c: c.topic):
            print(f"  {c.topic:35s} {c.msgtype:32s} {c.msgcount:7d} msgs  ~{c.msgcount / max(dur, 1e-9):6.1f} Hz")
        topics = {c.topic for c in reader.connections}

    verdicts = []

    # ---- IMU
    if a.imu_topic in topics:
        imu = read_imu(bag, a.imu_topic)
        dts = np.diff(imu.t)
        rate = 1.0 / max(float(np.median(dts)), 1e-9) if len(dts) else 0.0   # typical rate: a startup backlog
        gaps = int((dts > 0.05).sum())                                           # or a dropout doesn't skew it
        win = imu.t <= imu.t[0] + a.ref_seconds
        anorm = np.linalg.norm(imu.accel[win], axis=1)
        gmean = imu.gyro[win].mean(axis=0)
        gmax_still = np.linalg.norm(imu.gyro[win] - gmean, axis=1).max()
        g_dir = imu.accel[win].mean(axis=0)
        g_dir /= np.linalg.norm(g_dir)
        axis = int(np.argmax(np.abs(g_dir)))
        rms_axis = np.sqrt(((imu.gyro - gmean) ** 2).mean(axis=0))
        print(f"\n--- IMU ({a.imu_topic})")
        print(f"Rate: {rate:.1f} Hz (median spacing) over {imu.t[-1] - imu.t[0]:.1f} s; gaps over 50 ms: {gaps}")
        print(f"First {a.ref_seconds:.0f} s: |accel| mean {anorm.mean():.3f} (std {anorm.std():.3f})")
        if 0.8 < anorm.mean() < 1.2:
            units = "g"
            verdicts.append(("WARN", "Accel is in g, not m/s^2. Run imu_g_to_si.py before RKO-LIO (it needs SI units)."))
        elif 8.5 < anorm.mean() < 11.0:
            units = "m/s^2"
            verdicts.append(("OK", "Accel is in m/s^2."))
        else:
            units = "?"
            verdicts.append(("FAIL", f"Accel magnitude {anorm.mean():.2f} is neither ~1 g nor ~9.8 m/s^2. Robot moving at start?"))
        print(f"Accel units look like: {units}")
        print(f"Gravity direction (IMU frame, while still): [{g_dir[0]:+.3f} {g_dir[1]:+.3f} {g_dir[2]:+.3f}]"
              f"  -> mostly {'+-'[int(g_dir[axis] < 0)]}{'xyz'[axis]}")
        print(f"Gyro bias (mean while still): [{gmean[0]:+.4f} {gmean[1]:+.4f} {gmean[2]:+.4f}] rad/s")
        print(f"Gyro activity, whole bag (RMS per axis): x {rms_axis[0]:.3f}  y {rms_axis[1]:.3f}  z {rms_axis[2]:.3f} rad/s"
              f"  -> most rotation about IMU {'xyz'[int(np.argmax(rms_axis))]}")
        print(f"Max |omega|: {np.linalg.norm(imu.gyro - gmean, axis=1).max():.2f} rad/s")
        if gmax_still > 0.05:
            verdicts.append(("WARN", f"Robot not still in first {a.ref_seconds:.0f} s (gyro up to {gmax_still:.2f} rad/s). "
                                     "Start every run with a few seconds of no motion."))
        if rate < 40:
            verdicts.append(("WARN", f"IMU rate {rate:.0f} Hz is low (the Airy publishes 50 Hz): fast motion is followed "
                                     "less closely."))
        if gaps:
            verdicts.append(("WARN", f"{gaps} IMU gaps over 50 ms (dropouts, or a backlog of old messages at start-up)."))
    else:
        imu = None
        verdicts.append(("FAIL", f"No IMU topic {a.imu_topic}. Check ENABLE_IMU_DATA_PARSE=ON and imu_port."))

    # ---- Points
    if a.points_topic in topics:
        print(f"\n--- Point clouds ({a.points_topic})")
        spans, hdr_lo, hdr_hi, npts, finite_frac, ordered, cover, rings = [], [], [], [], [], [], [], []
        mode, tname, fields = None, None, None
        with open_reader(bag) as reader:
            conns = [c for c in reader.connections if c.topic == a.points_topic]
            for i, (conn, _, raw) in enumerate(reader.messages(connections=conns)):
                if i >= a.max_scans:
                    break
                m = reader.deserialize(raw, conn.msgtype)
                if fields is None:
                    fields = cloud_fields(m)
                hdr = stamp_to_sec(m.header.stamp)
                xyz, t_raw, tname, ring = cloud_to_arrays(m)
                npts.append(len(xyz))
                fin = np.isfinite(xyz).all(axis=1)
                finite_frac.append(fin.mean() if len(fin) else 0.0)
                if ring is not None:
                    rings.append((ring.min(), ring.max()))
                if t_raw is None:
                    continue
                t, mode = to_absolute_seconds(t_raw, hdr)
                if t is None:
                    continue
                spans.append(np.nanmax(t) - np.nanmin(t))
                hdr_lo.append(hdr - np.nanmin(t))
                hdr_hi.append(hdr - np.nanmax(t))
                d = np.diff(t[np.isfinite(t)])
                ordered.append((d >= -1e-6).mean() if d.size else 1.0)
                if imu is not None:
                    lo, hi = np.nanmin(t), np.nanmax(t)
                    cover.append(imu.t[0] <= lo and imu.t[-1] >= hi and np.any((imu.t >= lo) & (imu.t <= hi)))
        print("Fields: " + ", ".join(f"{k}({PF_NAMES.get(v[0], v[0])})" for k, v in fields.items()))
        print(f"Points per scan: median {int(np.median(npts))}, finite {100 * np.mean(finite_frac):.1f}%")
        if rings:
            r = np.array(rings)
            print(f"Ring index range: {r[:, 0].min()}..{r[:, 1].max()}  (= {r[:, 1].max() - r[:, 0].min() + 1} beams)")
        if not spans:
            verdicts.append(("FAIL", "No per-point time field. Set POINT_TYPE XYZIRT in rslidar_sdk and rebuild."))
        else:
            span_ms = 1e3 * np.median(spans)
            print(f"Per-point time field: '{tname}' ({mode})")
            print(f"Scan duration (first to last point): median {span_ms:.1f} ms")
            print(f"Header stamp minus first point: {1e3 * np.median(hdr_lo):+.2f} ms;"
                  f"  minus last point: {1e3 * np.median(hdr_hi):+.2f} ms")
            which = "LAST point (ts_first_point: false)" if abs(np.median(hdr_hi)) < 1e-3 else \
                    "FIRST point (ts_first_point: true)" if abs(np.median(hdr_lo)) < 1e-3 else "neither (check!)"
            print(f"Header is stamped with the {which}")
            print(f"Points in time order: {100 * np.mean(ordered):.1f}%")
            if 50 <= span_ms <= 150:
                verdicts.append(("OK", f"Per-point timestamps present ('{tname}', {mode}), scan spans {span_ms:.0f} ms."))
            else:
                verdicts.append(("WARN", f"Scan spans {span_ms:.0f} ms; expected ~100 ms at 10 Hz."))
            if imu is not None and cover:
                frac = float(np.mean(cover))
                (verdicts.append(("OK", "IMU and lidar stamps overlap (same clock).")) if frac > 0.9 else
                 verdicts.append(("FAIL", f"Only {100 * frac:.0f}% of scans have IMU data inside them. "
                                          "Clocks differ: set use_lidar_clock: true.")))
    else:
        verdicts.append(("FAIL", f"No point cloud topic {a.points_topic} in bag (record /rslidar_points, "
                                 "or replay packets through the driver first)."))

    print("\n=== Verdict")
    for level, text in verdicts:
        print(f"[{level:4s}] {text}")


# --------------------------------------------------------------------------------------
# Geometry helpers
# --------------------------------------------------------------------------------------
def voxel_down(points: np.ndarray, size: float) -> np.ndarray:
    if len(points) == 0:
        return points
    keys = np.floor(points / size).astype(np.int64)
    keys -= keys.min(axis=0)
    dims = keys.max(axis=0) + 1
    lin = (keys[:, 0] * dims[1] + keys[:, 1]) * dims[2] + keys[:, 2]
    _, inv, counts = np.unique(lin, return_inverse=True, return_counts=True)
    out = np.zeros((counts.size, 3))
    for k in range(3):
        out[:, k] = np.bincount(inv, weights=points[:, k]) / counts
    return out


def range_filter(points: np.ndarray, rmin: float, rmax: float) -> np.ndarray:
    r = np.linalg.norm(points, axis=1)
    return np.isfinite(r) & (r > rmin) & (r < rmax)


def estimate_normals(points: np.ndarray, tree: cKDTree, k: int = 20):
    _, idx = tree.query(points, k=k)
    nb = points[idx] - points[idx].mean(axis=1, keepdims=True)
    cov = np.einsum("nki,nkj->nij", nb, nb) / k
    w, v = np.linalg.eigh(cov)
    normals = v[:, :, 0]
    planarity = (w[:, 1] - w[:, 0]) / np.maximum(w[:, 2], 1e-12)
    return normals, planarity


def icp_point_to_plane(src, ref_pts, ref_nrm, tree, T_init, iters=20, gate_start=0.5, gate_end=0.15, huber=0.05):
    R, t = T_init[:3, :3].copy(), T_init[:3, 3].copy()
    for it in range(iters):
        gate = gate_start + (gate_end - gate_start) * min(1.0, it / 8)
        p = src @ R.T + t
        d, idx = tree.query(p, distance_upper_bound=gate, workers=-1)
        m = np.isfinite(d)
        if m.sum() < 30:
            break
        pm, q, n = p[m], ref_pts[idx[m]], ref_nrm[idx[m]]
        r = np.einsum("ij,ij->i", pm - q, n)
        J = np.hstack([np.cross(pm, n), n])
        w = np.where(np.abs(r) <= huber, 1.0, huber / np.maximum(np.abs(r), 1e-12))
        H = J.T @ (J * w[:, None])
        g = J.T @ (w * r)
        try:
            dx = -np.linalg.solve(H + 1e-9 * np.eye(6), g)
        except np.linalg.LinAlgError:
            break
        dR = Rotation.from_rotvec(dx[:3]).as_matrix()
        R, t = dR @ R, dR @ t + dx[3:]
        if it >= 8 and np.linalg.norm(dx) < 1e-5:
            break
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, t
    return T


def fit_error(src, T, ref_pts, ref_nrm, tree, gate=0.5, inlier=0.10):
    """90th-percentile |point-to-plane| distance (m) after alignment, and fraction of points within `inlier`.
    The 90th percentile is used because skew only shows on part of a scan (e.g. surfaces seen at a slant);
    the median hides it."""
    p = src @ T[:3, :3].T + T[:3, 3]
    d, idx = tree.query(p, distance_upper_bound=gate, workers=-1)
    m = np.isfinite(d)
    if m.sum() < 30:
        return np.nan, 0.0
    r = np.abs(np.einsum("ij,ij->i", p[m] - ref_pts[idx[m]], ref_nrm[idx[m]]))
    return float(np.percentile(r, 90)), float((r < inlier).sum() / len(p))


class GyroOrientation:
    """Integrates bias-corrected gyro (rotated into the lidar frame) into orientation vs time."""

    def __init__(self, imu: ImuData, R_lidar_imu: Rotation, bias: np.ndarray):
        w = R_lidar_imu.apply(imu.gyro - bias)
        dt = np.diff(imu.t)
        w_mid = 0.5 * (w[1:] + w[:-1])
        steps = Rotation.from_rotvec(w_mid * dt[:, None])
        quats = np.empty((len(imu.t), 4))
        cur = Rotation.identity()
        quats[0] = cur.as_quat()
        for k in range(len(steps)):
            cur = cur * steps[k]
            quats[k + 1] = cur.as_quat()
        self.t0, self.t1 = imu.t[0], imu.t[-1]
        self.slerp = Slerp(imu.t, Rotation.from_quat(quats))
        self.w_lidar, self.t = w, imu.t

    def covers(self, lo, hi):
        return self.t0 <= lo and hi <= self.t1

    def at(self, times):
        return self.slerp(np.clip(times, self.t0, self.t1))

    def mean_rate(self, lo, hi):
        m = (self.t >= lo) & (self.t <= hi)
        if not m.any():
            return np.nan, np.nan
        n = np.linalg.norm(self.w_lidar[m], axis=1)
        return float(np.linalg.norm(self.w_lidar[m].mean(axis=0))), float(n.max())


# --------------------------------------------------------------------------------------
# evaluate
# --------------------------------------------------------------------------------------
def cmd_evaluate(a):
    bag, out = Path(a.bag), Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    q = a.imu_to_lidar_quat
    R_li = Rotation.from_quat(q)  # maps IMU-frame vectors into the lidar frame; same as RKO-LIO imu2base when base=lidar

    imu = read_imu(bag, a.imu_topic)
    still = imu.t <= imu.t[0] + a.ref_seconds
    bias = imu.gyro[still].mean(axis=0)
    still_max = np.linalg.norm(imu.gyro[still] - bias, axis=1).max()
    if still_max > 0.05:
        print(f"[WARN] Gyro shows motion during the first {a.ref_seconds} s ({still_max:.2f} rad/s); "
              "the reference map may be smeared.")
    # Cheap check of the IMU->lidar rotation: while still and upright, gravity must point up the cloud's +z.
    g_cloud = R_li.apply(imu.accel[still].mean(axis=0))
    tilt = np.degrees(np.arccos(np.clip(g_cloud[2] / max(np.linalg.norm(g_cloud), 1e-9), -1, 1)))
    if tilt > 25:
        print(f"[WARN] With --imu-to-lidar-quat {' '.join(f'{v:g}' for v in q)}, the still IMU says the cloud's +z is "
              f"{tilt:.0f} deg from 'up'. Unless the sensor really was tilted, the quaternion is wrong: redo the axis "
              "check ('axes'). Every number below will be meaningless.")
    gyro = GyroOrientation(imu, R_li, bias)
    odom = read_odom(bag, a.odom_topic) if a.odom_topic else None
    R_cb = Rotation.from_quat(a.cloud_from_base_quat)
    rot_center = np.asarray(a.rotation_center, float)
    base_in_cloud = np.asarray(a.base_in_cloud, float)

    scans, rko = [], {}
    with open_reader(bag) as reader:
        topics = {c.topic for c in reader.connections}
        want = [c for c in reader.connections if c.topic in (a.points_topic, a.deskewed_topic)]
        if a.points_topic not in topics:
            raise SystemExit(f"No {a.points_topic} in bag.")
        has_rko = a.deskewed_topic in topics
        n_raw = 0
        for conn, _, raw in reader.messages(connections=want):
            m = reader.deserialize(raw, conn.msgtype)
            hdr = stamp_to_sec(m.header.stamp)
            xyz, t_raw, _, _ = cloud_to_arrays(m)
            if conn.topic == a.deskewed_topic:
                keep = range_filter(xyz, a.min_range, a.max_range)
                rko[round(hdr, 3)] = voxel_down(xyz[keep], a.voxel)
                continue
            n_raw += 1
            if n_raw > a.max_scans:
                continue
            if t_raw is None:
                raise SystemExit("Point clouds have no per-point time field (need XYZIRT).")
            t, _ = to_absolute_seconds(t_raw, hdr)
            # scan end = latest stamp over ALL points (RKO-LIO stamps its output with this)
            hi = float(np.nanmax(t))
            keep = range_filter(xyz, a.min_range, a.max_range) & np.isfinite(t)
            xyz, t = xyz[keep], t[keep]
            if len(t) < 50:
                continue
            lo = float(t.min())
            own = None
            if gyro.covers(lo, hi):
                m = (imu.t >= lo - 0.02) & (imu.t <= hi + 0.02)
                v_lin, b = None, rot_center
                if odom is not None and np.min(np.abs(odom.t - hi)) < 0.5:
                    mid = 0.5 * (lo + hi)
                    v_base = np.array([np.interp(mid, odom.t, odom.v[:, k]) for k in range(3)])
                    v_lin, b = R_cb.apply(v_base), base_in_cloud
                own_xyz, _, _ = deskew_scan(xyz, t, imu.t[m], gyro.w_lidar[m], t_ref=hi, v_lin=v_lin, b=b)
                own = voxel_down(own_xyz, a.voxel)
            w_mean, w_max = gyro.mean_rate(lo, hi)
            speed = float(np.linalg.norm(v_lin)) if gyro.covers(lo, hi) and v_lin is not None else 0.0
            scans.append(dict(t_end=hi, t_start=lo, raw=voxel_down(xyz, a.voxel), own=own,
                              w_mean=w_mean, w_max=w_max, speed=speed,
                              full=(xyz if hi <= imu.t[0] + a.ref_seconds else None)))
    if not scans:
        raise SystemExit("No scans read.")
    print(f"Read {len(scans)} scans" + (f", {len(rko)} RKO-LIO deskewed scans" if has_rko else
                                         f" (no {a.deskewed_topic} in bag; comparing raw vs own only)"))

    # Reference map from the still period (raw scans are not skewed when nothing moves)
    t_ref_end = scans[0]["t_start"] + a.ref_seconds
    ref_full = [s["full"] for s in scans if s["full"] is not None and s["t_end"] <= t_ref_end]
    if not ref_full:
        raise SystemExit("No scans inside the reference window; increase --ref-seconds.")
    ref_pts = voxel_down(np.vstack(ref_full), a.ref_voxel)
    tree = cKDTree(ref_pts)
    ref_nrm, planarity = estimate_normals(ref_pts, tree)
    good = planarity > 0.3  # keep surface-like points so point-to-plane is meaningful
    ref_pts, ref_nrm = ref_pts[good], ref_nrm[good]
    tree = cKDTree(ref_pts)
    print(f"Reference map: {len(ref_full)} still scans -> {len(ref_pts)} surface points")
    for s in scans:
        s.pop("full")

    # Pair RKO-LIO scans (header = last point time) with raw scans
    rko_keys = np.array(sorted(rko.keys())) if rko else np.array([])
    for s in scans:
        s["rko"] = None
        if rko_keys.size:
            j = int(np.argmin(np.abs(rko_keys - s["t_end"])))
            if abs(rko_keys[j] - s["t_end"]) < a.pair_tol:
                s["rko"] = rko[rko_keys[j]]

    variants = ["raw", "own"] + (["rko"] if has_rko else [])
    T_prev = {v: np.eye(4) for v in variants}
    t_prev_end = scans[0]["t_end"]
    rows = []
    for k, s in enumerate(scans):
        dR = np.eye(4)
        if gyro.covers(t_prev_end, s["t_end"]):
            dR[:3, :3] = (gyro.at(np.array([t_prev_end])).inv() * gyro.at(np.array([s["t_end"]]))).as_matrix()[0]
        row = dict(scan=k, t=s["t_end"] - scans[0]["t_start"], omega_mean=s["w_mean"], omega_max=s["w_max"],
                   speed=s["speed"])
        for v in variants:
            pts = s[v]
            if pts is None or len(pts) < 50:
                row[f"{v}_p90_cm"], row[f"{v}_inlier"] = np.nan, np.nan
                continue
            T_pred = T_prev[v] @ dR  # last pose + gyro-predicted rotation since then
            T = icp_point_to_plane(pts, ref_pts, ref_nrm, tree, T_pred)
            err, inl = fit_error(pts, T, ref_pts, ref_nrm, tree)
            row[f"{v}_p90_cm"], row[f"{v}_inlier"] = 100 * err, inl
            # carry the ICP pose forward only if the alignment looks sane, otherwise trust the gyro
            T_prev[v] = T if inl > LOST_INLIERS else T_pred
            s[f"T_{v}"] = T
        t_prev_end = s["t_end"]
        rows.append(row)

    csv_path = out / "per_scan.csv"
    with open(csv_path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)

    # Summary by rotation speed
    omega = np.array([r["omega_mean"] for r in rows])
    speed = np.array([r["speed"] for r in rows])
    if a.odom_topic:  # rover runs: translation counts as motion too (1 m/s skews about as much as 1 rad/s at 1 m)
        still_m = (omega < 0.05) & (speed < 0.05)
        fast_m = (omega >= 0.5) | (speed >= 0.5)
        bins = [("still (<0.05 rad/s, m/s)", still_m), ("slow   (<0.5 rad/s, m/s)", ~still_m & ~fast_m),
                ("fast  (>=0.5 rad/s or m/s)", fast_m)]
    else:
        bins = [("still   (<0.05 rad/s)", omega < 0.05), ("slow (0.05-0.5 rad/s)", (omega >= 0.05) & (omega < 0.5)),
                ("fast    (>=0.5 rad/s)", omega >= 0.5)]
    lines = [f"Bag: {bag}", f"Scans: {len(rows)}   variants: {', '.join(variants)}", "",
             "90th-percentile fit error to the still-period map (cm), median over scans - lower is better",
             f"{'motion':28s}{'scans':>6s}" + "".join(f"{v:>9s}" for v in variants) + "   change vs raw"]
    meds = {}
    for name, m in bins:
        if not m.any():
            continue
        med = {v: np.nanmedian([rows[i][f"{v}_p90_cm"] for i in np.where(m)[0]]) for v in variants}
        meds[name] = med
        change = "  ".join(f"{v} {100 * (med[v] - med['raw']) / med['raw']:+.0f}%" for v in variants[1:]
                           if np.isfinite(med[v]) and med["raw"] > 0)
        lines.append(f"{name:28s}{m.sum():6d}" + "".join(f"{med[v]:9.2f}" for v in variants) + f"   {change}")

    # Pass check that works at any speed: how much of the error ABOVE the still level does deskewing remove?
    still_name = bins[0][0]
    if still_name in meds and len(meds) > 1:
        floor = meds[still_name]["raw"]
        lines += ["", f"Share of the extra error (above the still level, {floor:.2f} cm) that deskewing removes"
                      " - pass if >= 50% in your fastest motion bin"]
        for name, med in meds.items():
            if name == still_name:
                continue
            excess = med["raw"] - floor
            if excess < 0.3:
                lines.append(f"{name:28s}  raw is only {excess:.2f} cm above still: motion too slow or room too small to judge")
                continue
            parts = "  ".join(f"{v} {100 * (med['raw'] - med[v]) / excess:.0f}%" for v in variants[1:] if np.isfinite(med[v]))
            lines.append(f"{name:28s}  {parts}")
    lost = {v: int(np.sum([r[f"{v}_inlier"] < LOST_INLIERS for r in rows if np.isfinite(r[f"{v}_inlier"])])) for v in variants}
    lines += ["", f"Scans where alignment looks lost (inliers < {100 * LOST_INLIERS:.0f}%): " + ", ".join(f"{v} {n}" for v, n in lost.items()),
              f"Max mean rotation rate in a scan: {np.nanmax(omega):.2f} rad/s"
              f"   (peak gyro rate: {np.nanmax([r['omega_max'] for r in rows]):.2f} rad/s)"]
    if a.odom_topic:
        lines.append(f"Max speed from odometry in a scan: {np.nanmax(speed):.2f} m/s")
    summary = "\n".join(lines)
    print("\n" + summary)
    (out / "summary.txt").write_text(summary + "\n")

    if not a.no_plots:
        make_plots(rows, scans, variants, ref_pts, out, a)
    print(f"\nWrote {csv_path}, {out / 'summary.txt'}" + ("" if a.no_plots else ", fit_vs_rotation.png, fastest_scan_topdown.png"))


def make_plots(rows, scans, variants, ref_pts, out, a):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    colors = {"raw": "#d62728", "own": "#1f77b4", "rko": "#2ca02c"}
    labels = {"raw": "raw (no deskew)",
              "own": "lidar_deskew_node" + (" (gyro + odometry)" if a.odom_topic else " (gyro rotation)"),
              "rko": "RKO-LIO deskewed" if a.deskewed_topic == "/rko_lio/deskewed_scan" else a.deskewed_topic}
    omega = np.array([r["omega_mean"] for r in rows])

    fig, ax = plt.subplots(figsize=(7, 4.2))
    for v in variants:
        ax.scatter(omega, [r[f"{v}_p90_cm"] for r in rows], s=10, alpha=0.7, color=colors[v], label=labels[v])
    ax.set_xlabel("mean rotation rate during scan (rad/s)")
    ax.set_ylabel("90th-percentile fit error to still map (cm)")
    ax.set_title("Scan fit error vs rotation speed")
    ax.grid(alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(out / "fit_vs_rotation.png", dpi=150)
    plt.close(fig)

    cand = [i for i, r in enumerate(rows) if np.isfinite(r["omega_mean"]) and "T_raw" in scans[i]]
    if not cand:
        return
    k = max(cand, key=lambda i: rows[i]["omega_mean"] + rows[i]["speed"])
    s = scans[k]
    zlo, zhi = a.slice_z
    ref_sl = ref_pts[(ref_pts[:, 2] > zlo) & (ref_pts[:, 2] < zhi)]
    shown = [v for v in variants if f"T_{v}" in s and s[v] is not None]
    fig, axes = plt.subplots(1, len(shown), figsize=(5 * len(shown), 5), squeeze=False)
    for ax, v in zip(axes[0], shown):
        p = s[v] @ s[f"T_{v}"][:3, :3].T + s[f"T_{v}"][:3, 3]
        p = p[(p[:, 2] > zlo) & (p[:, 2] < zhi)]
        ax.scatter(ref_sl[:, 0], ref_sl[:, 1], s=1, color="0.75", label="still map")
        ax.scatter(p[:, 0], p[:, 1], s=1.5, color=colors[v], label=v)
        ax.set_aspect("equal")
        ax.set_title(f"{v}: {rows[k][f'{v}_p90_cm']:.1f} cm (p90 fit error)")
        ax.legend(loc="best", markerscale=6)
    fig.suptitle(f"Fastest scan (#{k}, {rows[k]['omega_mean']:.2f} rad/s, {rows[k]['speed']:.2f} m/s), "
                 f"top-down slice z={zlo}..{zhi} m")
    fig.tight_layout()
    fig.savefig(out / "fastest_scan_topdown.png", dpi=150)
    plt.close(fig)


# --------------------------------------------------------------------------------------
# axes / calibrate: the IMU->lidar rotation, by hand or from data
# --------------------------------------------------------------------------------------
def fmt_float(v):
    """Always a float literal: ROS 2 rejects double arrays that mix 0 and 0.0."""
    s = f"{v:.6g}" if abs(v) > 1e-9 else "0.0"
    return s if any(c in s for c in ".en") else s + ".0"


def print_extrinsics(q, sensor_origin, imu_time_offset=None):
    R = Rotation.from_quat(q).as_matrix()
    qs = " ".join(fmt_float(v) for v in q)
    ql = ", ".join(fmt_float(v) for v in q)
    print("IMU -> lidar (cloud frame) rotation matrix:\n"
          + "\n".join("  [" + " ".join(f"{v:+.3f}" for v in row) + "]" for row in np.round(R, 6) + 0.0))
    print(f"\nQuaternion [qx qy qz qw]: {qs}")
    print(f"\nconfig/lidar_deskew.yaml (rover node):\n    imu_to_cloud_quat_xyzw: [{ql}]"
          + (f"\n    imu_time_offset: {fmt_float(round(imu_time_offset, 4))}" if imu_time_offset is not None else ""))
    print(f"\nairy_rko_lio.yaml:\n  extrinsic_imu2base_quat_xyzw_xyz:   [{ql},  0.0, 0.0, 0.0]")
    R_fl, T_fl = fast_lio_extrinsic(q, sensor_origin)
    print("\nFAST-LIO2 mapping section (LiDAR pose in the IMU frame = inverse of the above):"
          f"\n    extrinsic_T: [ {', '.join(fmt_float(v) for v in T_fl)} ]"
          f"\n    extrinsic_R: [ {', '.join(fmt_float(v) for v in R_fl.reshape(-1))} ]"
          + (f"\n    (common) time_offset_lidar_to_imu: {fmt_float(round(-imu_time_offset, 4))}"
             if imu_time_offset is not None else ""))
    print(f"\nairy_deskew_eval.py evaluate ... --imu-to-lidar-quat {qs}")


def cmd_axes(a):
    try:
        q = axes_to_quat(a.up, a.x_down)
    except ValueError as e:
        raise SystemExit(str(e))
    print_extrinsics(q, a.sensor_origin)


def _register_pair(s0, s1, R_li, off, gyro_I, w_I, imu_t):
    """Deskew two consecutive scans with (R_li, off) when R_li is given, then ICP scan 1 onto scan 0.
    Returns (rotvec of scan-1 frame in scan-0 frame, p90 fit error m, inlier fraction) or None."""
    if R_li is not None:
        w_c = R_li.apply(w_I)
        t_c = imu_t + off
        pts = []
        for s in (s0, s1):
            m = (t_c >= s["t_start"] - 0.02) & (t_c <= s["t_end"] + 0.02)
            p, _, _ = deskew_scan(s["xyz"], s["t"], t_c[m], w_c[m], t_ref=s["t_end"])
            pts.append(voxel_down(p, 0.1))
        ref, src = pts
        rel = (gyro_I.at(np.array([s0["t_end"] - off])).inv() * gyro_I.at(np.array([s1["t_end"] - off])))[0]
        T0 = np.eye(4)
        T0[:3, :3] = (R_li * rel * R_li.inv()).as_matrix()
    else:
        ref, src = voxel_down(s0["xyz"], 0.1), voxel_down(s1["xyz"], 0.1)
        T0 = np.eye(4)
    if len(ref) < 200 or len(src) < 200:
        return None
    tree = cKDTree(ref)
    nrm, planarity = estimate_normals(ref, tree, k=12)
    good = planarity > 0.3
    ref, nrm = ref[good], nrm[good]
    tree = cKDTree(ref)
    T = icp_point_to_plane(src, ref, nrm, tree, T0, iters=30, gate_start=0.6, gate_end=0.15)
    err, inl = fit_error(src, T, ref, nrm, tree)
    return Rotation.from_matrix(T[:3, :3]).as_rotvec(), err, inl


OFFSET_RESOLUTION = 0.005  # s; smaller IMU time offsets found by calibrate are indistinguishable from 0


def cmd_calibrate(a):
    """Estimate the IMU->lidar rotation and the IMU time offset from a recording.

    rotation: the rotation between consecutive scans (ICP) must equal the gyro's rotation over the same interval,
              rotated into the lidar frame (Wahba), plus 'gravity points up the cloud's +z' at the still start.
    offset:   deskewing with the right IMU time offset makes consecutive scans line up best (sharpest fit).
    """
    bag = Path(a.bag)
    imu = read_imu(bag, a.imu_topic)
    still = imu.t <= imu.t[0] + a.ref_seconds
    bias = imu.gyro[still].mean(axis=0)
    g_imu = imu.accel[still].mean(axis=0)
    g_imu /= np.linalg.norm(g_imu)
    gyro_I = GyroOrientation(imu, Rotation.identity(), bias)        # orientation of the IMU frame
    w_I = imu.gyro - bias
    rng = np.random.default_rng(0)

    scans = []
    with open_reader(bag) as reader:
        conns = [c for c in reader.connections if c.topic == a.points_topic]
        if not conns:
            raise SystemExit(f"No {a.points_topic} in bag.")
        for i, (conn, _, raw) in enumerate(reader.messages(connections=conns)):
            if i >= a.max_scans:
                break
            m = reader.deserialize(raw, conn.msgtype)
            xyz, t_raw, _, _ = cloud_to_arrays(m)
            if t_raw is None:
                raise SystemExit("Point clouds have no per-point time field (need XYZIRT).")
            t, _ = to_absolute_seconds(t_raw, stamp_to_sec(m.header.stamp))
            keep = range_filter(xyz, a.min_range, a.max_range) & np.isfinite(t)
            hi = float(np.nanmax(t))
            xyz, t = xyz[keep], t[keep]
            if len(t) > 20000:  # keep memory bounded on the full Airy
                sel = np.sort(rng.choice(len(t), 20000, replace=False))
                xyz, t = xyz[sel], t[sel]
            scans.append(dict(xyz=xyz, t=t, t_start=float(t.min()), t_end=hi))
    print(f"Read {len(scans)} scans, {len(imu.t)} IMU samples; gyro bias {np.round(bias, 4).tolist()} rad/s")

    pairs = [k for k in range(len(scans) - 1)
             if scans[k + 1]["t_end"] - scans[k]["t_end"] < 0.15
             and a.min_rate <= gyro_I.mean_rate(scans[k]["t_end"], scans[k + 1]["t_end"])[1] <= a.max_rate]
    print(f"Scan pairs turning {a.min_rate}-{a.max_rate} rad/s: {len(pairs)}")
    if len(pairs) < 10:
        raise SystemExit("Not enough motion. Record a calibration run: 3 s still, then tip forward/back, side to "
                         "side and twist (each ~4 s, about 1 rad/s), then 3 s still.")

    def solve_R(meas, off, time_key):
        """Wahba over pairs: meas = {k: (rotvec_lidar, err, inlier)}; gyro interval between scans' time_key."""
        ks = [k for k, r in meas.items() if r is not None and r[2] > 0.5]
        if len(ks) < 8:
            return None
        phi_L = np.array([meas[k][0] for k in ks])
        t0 = np.array([scans[k][time_key] for k in ks]) - off
        t1 = np.array([scans[k + 1][time_key] for k in ks]) - off
        phi_I = (gyro_I.at(t0).inv() * gyro_I.at(t1)).as_rotvec()
        A, B, w = list(phi_L), list(phi_I), [1.0] * len(ks)
        if not a.no_gravity:  # the still IMU's 'up' must map to the cloud's +z
            scale = float(np.median(np.linalg.norm(phi_L, axis=1)))
            A.append(np.array([0.0, 0.0, scale]))
            B.append(g_imu * scale)
            w.append(0.5 * len(ks))
        R, obs = solve_rotation(np.array(A), np.array(B), np.array(w))
        res = np.degrees(np.linalg.norm(phi_L - R.apply(phi_I), axis=1))
        return R, obs, float(np.sqrt(np.mean(res ** 2))), len(ks)

    # 1) rough rotation from raw scans: a raw scan is roughly in its mid-scan frame
    for s in scans:
        s["t_mid"] = 0.5 * (s["t_start"] + s["t_end"])
    raw = {k: _register_pair(scans[k], scans[k + 1], None, 0.0, gyro_I, w_I, imu.t) for k in pairs}
    sol = solve_R(raw, 0.0, "t_mid")
    if sol is None:
        raise SystemExit("ICP did not converge on enough scan pairs (needs walls/structure around the lidar).")
    R = sol[0]
    if sol[1] < a.min_observability:
        _calib_unobservable(sol[1])
        return

    # 2) time offset: deskew pairs with each candidate offset; the right one makes them line up best.
    #    Uses the pairs with the largest angular acceleration (that's where a wrong offset shows).
    acc = {k: np.linalg.norm(np.diff(np.stack([np.array([np.interp(scans[j]["t_end"], imu.t, w_I[:, c])
                                                         for c in range(3)]) for j in (k, k + 1)]), axis=0))
           for k in pairs}
    sharp = sorted(pairs, key=lambda k: -acc[k])[:a.offset_pairs]

    def sharpness(off):
        r = [_register_pair(scans[k], scans[k + 1], R, off, gyro_I, w_I, imu.t) for k in sharp]
        return float(np.mean([x[1] for x in r if x is not None and np.isfinite(x[1])]))

    grid = np.arange(-a.max_offset, a.max_offset + 1e-9, 0.005)
    errs = np.array([sharpness(o) for o in grid])
    j = int(np.argmin(errs))
    fine = np.arange(grid[j] - 0.004, grid[j] + 0.0041, 0.001)
    ferrs = np.array([sharpness(o) for o in fine])
    j = int(np.argmin(ferrs))
    off = fine[j]
    if 0 < j < len(fine) - 1:  # parabola through the minimum
        y0, y1, y2 = ferrs[j - 1:j + 2]
        den = y0 - 2 * y1 + y2
        if den > 0:
            off += 0.001 * 0.5 * (y0 - y2) / den
    off = float(off)
    contrast = (errs.max() - errs.min()) / max(errs.min(), 1e-9)

    # 3) final rotation from deskewed scans at that offset (now each scan is in its end frame)
    desk = {k: _register_pair(scans[k], scans[k + 1], R, off, gyro_I, w_I, imu.t) for k in pairs}
    sol = solve_R(desk, off, "t_end") or sol
    R, obs, rms, n = sol
    if obs < a.min_observability:
        _calib_unobservable(obs)
        return
    snapped, snap_deg = nearest_axis_rotation(R)

    print(f"\nScan pairs used: {n}   residual RMS {rms:.2f} deg per 0.1 s   observability {obs:.2f}")
    print(f"IMU time offset (add to IMU stamps): {1e3 * off:+.1f} ms   "
          f"(fit error {1e2 * errs.min():.2f}..{1e2 * errs.max():.2f} cm over +-{1e3 * a.max_offset:.0f} ms)")
    print(f"Estimate is {snap_deg:.1f} deg from the nearest axis-aligned mounting")
    verdicts = []
    if rms > 1.0:
        verdicts.append(("WARN", f"Large residual ({rms:.1f} deg): check timestamps (inspect) or use slower motion."))
    q = (snapped if snap_deg < a.snap_deg else R).as_quat()
    q = -q if q[3] < 0 else q
    if snap_deg < a.snap_deg:
        verdicts.append(("OK", f"Using the axis-aligned mounting ({snap_deg:.1f} deg away, below --snap-deg {a.snap_deg})."))
    else:
        verdicts.append(("WARN", f"Estimate is {snap_deg:.1f} deg from any axis-aligned mounting; using it as is."))
    # On simulated bags the estimate lands within ~4 ms of the true offset (true 0 -> -3.4 / -0.3 ms, true -10 ->
    # -13.6 ms), and a few ms barely changes the deskew. So only offsets above OFFSET_RESOLUTION are recommended.
    recommended_off = 0.0
    if contrast < 0.05:
        verdicts.append(("WARN", "Time offset is poorly determined (fit barely changes with it): use faster, jerkier "
                                 "motion, or leave imu_time_offset at 0."))
    elif abs(off) > OFFSET_RESOLUTION:
        recommended_off = off
        verdicts.append(("WARN", f"IMU clock offset {1e3 * off:+.1f} ms: put imu_time_offset in config/lidar_deskew.yaml."))
    else:
        verdicts.append(("OK", f"IMU and lidar clocks agree ({1e3 * off:+.1f} ms is within the "
                               f"+-{1e3 * OFFSET_RESOLUTION:.0f} ms calibrate can resolve): keep imu_time_offset at 0."))
    if a.imu_to_lidar_quat is not None:
        diff = np.degrees((Rotation.from_quat(a.imu_to_lidar_quat).inv() * Rotation.from_quat(q)).magnitude())
        verdicts.append(("OK" if diff < 3 else "FAIL",
                         f"Axis check quaternion is {diff:.1f} deg from this calibration"
                         + ("." if diff < 3 else ": they disagree. Redo the axis check.")))
    print("\n=== Verdict")
    for level, text in verdicts:
        print(f"[{level:4s}] {text}")
    print()
    print_extrinsics(q, a.sensor_origin, imu_time_offset=recommended_off)


def _calib_unobservable(obs):
    print(f"\n=== Verdict\n[FAIL] Observability {obs:.2f}: the run turned about one axis only (e.g. just twisting), so "
          "the rotation about that axis can't be found. No quaternion printed. Record a calibration run: 3 s still, "
          "tip forward/back ~4 s, side to side ~4 s, twist ~4 s, 3 s still (about 1 rad/s, structured room).")


# --------------------------------------------------------------------------------------
def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="cmd", required=True)

    def common(sp):
        sp.add_argument("bag", help="rosbag2 directory")
        sp.add_argument("--points-topic", default="/rslidar_points")
        sp.add_argument("--imu-topic", default="/rslidar_imu_data")
        sp.add_argument("--ref-seconds", type=float, default=2.0, help="still period at the start of the bag")
        sp.add_argument("--max-scans", type=int, default=100000)

    sp = sub.add_parser("inspect", help="sanity checks")
    common(sp)
    sp.set_defaults(func=cmd_inspect)

    sp = sub.add_parser("evaluate", help="measure deskew quality")
    common(sp)
    sp.add_argument("--deskewed-topic", default="/rko_lio/deskewed_scan")
    sp.add_argument("--out", default="deskew_results")
    sp.add_argument("--imu-to-lidar-quat", type=float, nargs=4, default=[0.0, 0.0, 0.0, 1.0],
                    metavar=("QX", "QY", "QZ", "QW"), help="rotation taking IMU-frame vectors into the lidar frame")
    sp.add_argument("--min-range", type=float, default=0.5)
    sp.add_argument("--max-range", type=float, default=30.0)
    sp.add_argument("--voxel", type=float, default=0.10, help="downsampling for scans (m)")
    sp.add_argument("--ref-voxel", type=float, default=0.05, help="downsampling for the still map (m)")
    sp.add_argument("--pair-tol", type=float, default=0.005, help="max stamp difference to pair RKO-LIO scans (s)")
    sp.add_argument("--slice-z", type=float, nargs=2, default=[0.2, 1.0], help="height band for the top-down plot (m)")
    sp.add_argument("--no-plots", action="store_true")
    sp.add_argument("--rotation-center", type=float, nargs=3, default=[0.0, 0.0, 0.0], metavar=("X", "Y", "Z"),
                    help="without odometry: point (cloud frame) assumed not to move, e.g. the sensor centre (default 0 0 0)")
    sp.add_argument("--odom-topic", default="", help="nav_msgs/Odometry with the rover's velocity (adds translation)")
    sp.add_argument("--base-in-cloud", type=float, nargs=3, default=[0.0, 0.0, 0.0], metavar=("X", "Y", "Z"),
                    help="odometry child-frame (base_link) origin written in the cloud frame (m)")
    sp.add_argument("--cloud-from-base-quat", type=float, nargs=4, default=[0.0, 0.0, 0.0, 1.0],
                    metavar=("QX", "QY", "QZ", "QW"), help="rotation taking base-frame vectors into the cloud frame")
    sp.set_defaults(func=cmd_evaluate)

    sp = sub.add_parser("axes", help="IMU->lidar quaternion from the physical axis check")
    sp.add_argument("--up", required=True,
                    help="IMU axis reading about +1 g while the lidar sits upright and still, e.g. --up=+z (--up=-z if z reads -1 g)")
    sp.add_argument("--x-down", required=True,
                    help="tip the lidar so its +x side goes down: the IMU axis whose reading drops (goes negative), "
                         "e.g. --x-down=+x. If instead an axis rises toward +1 g, give it with a minus sign, e.g. --x-down=-y")
    sp.add_argument("--sensor-origin", type=float, nargs=3, default=[0.0, 0.0, 0.0], metavar=("X", "Y", "Z"),
                    help="Airy optical centre in the published cloud frame; = the rslidar_sdk transform x y z if "
                         "ENABLE_TRANSFORM is ON (only used for FAST-LIO's extrinsic_T)")
    sp.set_defaults(func=cmd_axes)

    sp = sub.add_parser("calibrate", help="IMU->lidar rotation and IMU time offset estimated from a recording")
    common(sp)
    sp.add_argument("--min-rate", type=float, default=0.15, help="use scan pairs turning at least this fast (rad/s)")
    sp.add_argument("--max-rate", type=float, default=1.8, help="and at most this fast (rad/s)")
    sp.add_argument("--max-offset", type=float, default=0.03, help="search IMU time offsets within +-this (s)")
    sp.add_argument("--offset-pairs", type=int, default=30, help="scan pairs used for the time-offset search")
    sp.add_argument("--min-observability", type=float, default=0.05,
                    help="refuse to give a rotation below this (second/first singular value)")
    sp.add_argument("--snap-deg", type=float, default=3.0,
                    help="use the nearest axis-aligned mounting if the estimate is within this many degrees")
    sp.add_argument("--no-gravity", action="store_true",
                    help="do not assume the cloud's +z pointed up during the still start")
    sp.add_argument("--imu-to-lidar-quat", type=float, nargs=4, default=None, metavar=("QX", "QY", "QZ", "QW"),
                    help="the axis-check result, to cross-check")
    sp.add_argument("--min-range", type=float, default=0.5)
    sp.add_argument("--max-range", type=float, default=30.0)
    sp.add_argument("--sensor-origin", type=float, nargs=3, default=[0.0, 0.0, 0.0], metavar=("X", "Y", "Z"))
    sp.set_defaults(func=cmd_calibrate)

    a = p.parse_args()
    a.func(a)


if __name__ == "__main__":
    main()
