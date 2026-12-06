#!/usr/bin/env python3
"""
make_sim_bag.py - build a synthetic RoboSense Airy rosbag2 to test the deskew code without hardware.

What is simulated
  * A rectangular room (14 x 11 x 3.5 m) with a few pillars; the lidar starts 1 m above the floor.
  * A spinning lidar at 10 Hz: every point carries its own absolute 'timestamp' (float64, s),
    XYZIRT layout like rslidar_sdk; header stamp = last point (ts_first_point: false) or first (--first-point).
  * A motion profile (still 3 s / motion / still 3 s):
      twist  hand-held yaw twist +-45 deg every 2 s (peak ~2.5 rad/s)       -> slides' T2_twist
      rock   pitch then roll +-17 deg, period 1.5 s                         -> T3_rock
      slow   half turn and back at ~0.5 rad/s                              -> T1_slow_turn
      still  no motion                                                     -> T0_still
      drive  ROVER: lidar 0.5 m above / 0.3 m ahead of base_link; drives 4 m out and back (peak 1.6 m/s)
             with yaw wiggle and terrain bumps; also writes /odom (nav_msgs/Odometry, base_link twist)
  * A 200 Hz IMU, acceleration in g (like the Airy driver), gyro with bias + noise, mounted ROTATED relative
    to the lidar (IMU x = lidar y, IMU z = -lidar z): the axis check gives  axes --up=-z --x-down=+y.
  * /rko_lio/deskewed_scan = the PERFECT deskewed cloud (ground truth, same range noise), stamped at scan end,
    standing in for RKO-LIO so the evaluator's pairing and scoring can be checked.

Usage
  python make_sim_bag.py OUT_BAG_DIR [--profile twist|rock|slow|still|drive] [--seed 0]
  python airy_deskew_eval.py evaluate OUT_BAG_DIR --imu-to-lidar-quat 0.707107 0.707107 0 0 --out results/sim
  (drive)  ... --odom-topic /odom --base-in-cloud -0.3 0 -0.5
"""
from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

G = 9.80665
T0 = 1_760_000_000.0           # absolute lidar clock (s)
SCAN_HZ, IMU_HZ, ODOM_HZ = 10.0, 200.0, 50.0
N_RINGS, N_AZ = 32, 720        # ~23k points per scan (real Airy has more; enough for the test)
ELEV = np.deg2rad(np.linspace(-30.0, 60.0, N_RINGS))
STILL = 3.0

# Room interior (world frame; the lidar starts at 0,0,0, 1 m above the floor)
ROOM_LO = np.array([-5.0, -4.0, -1.0])
ROOM_HI = np.array([9.0, 7.0, 2.5])
PILLARS = [  # (lo, hi) solid boxes
    (np.array([2.0, 1.5, -1.0]), np.array([2.6, 2.1, 2.5])),
    (np.array([-2.5, 3.0, -1.0]), np.array([-1.9, 3.6, 2.5])),
    (np.array([4.0, -2.5, -1.0]), np.array([5.0, -1.8, 0.2])),   # low crate
    (np.array([-3.5, -2.8, -1.0]), np.array([-3.0, -2.3, 2.5])),
    (np.array([6.5, 2.5, -1.0]), np.array([7.2, 3.2, 2.5])),
]

# IMU mounting: rows = lidar axes written in IMU coords (IMU x = lidar y, IMU z = -lidar z)
R_LIDAR_FROM_IMU = Rotation.from_matrix(np.array([[0, 1, 0], [1, 0, 0], [0, 0, -1]], float))
LIDAR_IN_BASE = np.array([0.3, 0.0, 0.5])   # drive profile: lidar origin in base_link (no rotation)
GYRO_BIAS = np.array([0.012, -0.006, 0.004])   # rad/s, IMU frame
GYRO_NOISE, ACC_NOISE_G, ODOM_NOISE = 0.004, 0.003, 0.02


# ---------------------------------------------------------------- motion profiles
def _clip_active(t, dur):
    tt = np.clip(np.asarray(t, float) - STILL, 0.0, dur)
    return tt, (np.asarray(t) > STILL) & (np.asarray(t) < STILL + dur)


def profile(name: str):
    """Returns (duration_s, pose(t) -> (Rotation world_from_lidar, lidar origin in world (N,3)), has_base)."""
    def zero_pos(t):
        return np.zeros((np.atleast_1d(t).size, 3))

    def eul(r, p, y):
        n = max(np.atleast_1d(r).size, np.atleast_1d(p).size, np.atleast_1d(y).size)
        return Rotation.from_euler("xyz", np.stack([np.broadcast_to(np.atleast_1d(v), n) for v in (r, p, y)], axis=1))

    if name == "twist":
        def pose(t):
            tt, on = _clip_active(t, 12.0)
            return eul(0, 0, 0.785 * np.sin(2 * np.pi * tt / 2.0) * on), zero_pos(t)
        return STILL + 12.0 + STILL, pose, False
    if name == "rock":
        def pose(t):
            tt, on = _clip_active(t, 12.0)
            ang = 0.30 * np.sin(2 * np.pi * tt / 1.5) * on
            return eul(np.where(tt >= 6.0, ang, 0.0), np.where(tt < 6.0, ang, 0.0), 0.0), zero_pos(t)
        return STILL + 12.0 + STILL, pose, False
    if name == "slow":
        def pose(t):
            tt, _ = _clip_active(t, 12.0)
            return eul(0, 0, np.pi / 2 * (1 - np.cos(2 * np.pi * tt / 12.0))), zero_pos(t)
        return STILL + 12.0 + STILL, pose, False
    if name == "calib":  # the recommended calibration run: tip forward/back, side to side, then twist
        def pose(t):
            tt, on = _clip_active(t, 12.0)
            ang = np.sin(2 * np.pi * tt / 1.0) * on
            seg = np.floor(tt / 4.0)
            return eul(np.where(seg == 1, 0.15 * ang, 0.0), np.where(seg == 0, 0.15 * ang, 0.0),
                       np.where(seg >= 2, 0.25 * ang, 0.0)), zero_pos(t)
        return STILL + 12.0 + STILL, pose, False
    if name == "still":
        def pose(t):
            return eul(0, 0, np.zeros(np.atleast_1d(t).size)), zero_pos(t)
        return 10.0, pose, False
    if name == "drive":
        def base_pose(t):
            tt, on = _clip_active(t, 8.0)
            s = 2.0 * (1 - np.cos(2 * np.pi * tt / 8.0))                 # 0 -> 4 m -> 0, peak 1.57 m/s
            yaw = 0.25 * np.sin(2 * np.pi * tt / 4.0) * on               # steering wiggle, peak ~0.4 rad/s
            bump = 0.04 * np.sin(2 * np.pi * tt / 0.5) * on               # terrain, whole cycles, peak ~0.5 rad/s
            R = eul(0.6 * bump, bump, yaw)
            pos = np.stack([s, np.zeros_like(s), np.full_like(s, -LIDAR_IN_BASE[2])], axis=1)
            return R, pos

        def pose(t):
            R, p = base_pose(t)
            return R, p + R.apply(np.broadcast_to(LIDAR_IN_BASE, p.shape))
        pose.base = base_pose
        return STILL + 8.0 + STILL, pose, True
    raise SystemExit(f"unknown profile {name}")


def body_rate(pose, t, h=1e-4):
    """Angular velocity of the lidar in its own frame (rad/s)."""
    return (pose(t - h)[0].inv() * pose(t + h)[0]).as_rotvec() / (2 * h)


# ---------------------------------------------------------------- ray casting
def cast(origins: np.ndarray, dirs: np.ndarray) -> np.ndarray:
    """Distance along unit rays from origins (inside the room) to the first surface."""
    with np.errstate(divide="ignore", invalid="ignore"):
        inv = 1.0 / dirs
        t1, t2 = (ROOM_LO - origins) * inv, (ROOM_HI - origins) * inv
        d = np.nanmin(np.maximum(t1, t2), axis=1)  # exit distance from the room box
        for lo, hi in PILLARS:
            a, b = (lo - origins) * inv, (hi - origins) * inv
            tn = np.nanmax(np.minimum(a, b), axis=1)
            tf = np.nanmin(np.maximum(a, b), axis=1)
            hit = (tn <= tf) & (tn > 0)
            d = np.where(hit & (tn < d), tn, d)
    return d


# ---------------------------------------------------------------- messages
def header(ts, stamp_s: float, frame="rslidar"):
    sec = int(np.floor(stamp_s))
    return ts.types["std_msgs/msg/Header"](
        stamp=ts.types["builtin_interfaces/msg/Time"](sec=sec, nanosec=int(round((stamp_s - sec) * 1e9)) % 1_000_000_000),
        frame_id=frame)


def cloud_msg(ts, stamp_s, fields_spec, rec: np.ndarray):
    PF = ts.types["sensor_msgs/msg/PointField"]
    fields = [PF(name=n, offset=o, datatype=d, count=1) for n, o, d in fields_spec]
    data = np.frombuffer(rec.tobytes(), dtype=np.uint8)
    return ts.types["sensor_msgs/msg/PointCloud2"](
        header=header(ts, stamp_s), height=1, width=len(rec), fields=fields, is_bigendian=False,
        point_step=rec.dtype.itemsize, row_step=rec.dtype.itemsize * len(rec), data=data, is_dense=True)


XYZIRT = np.dtype({"names": ["x", "y", "z", "intensity", "ring", "timestamp"],
                   "formats": ["<f4", "<f4", "<f4", "<f4", "<u2", "<f8"],
                   "offsets": [0, 4, 8, 12, 16, 18], "itemsize": 26})
XYZIRT_FIELDS = [("x", 0, 7), ("y", 4, 7), ("z", 8, 7), ("intensity", 12, 7), ("ring", 16, 4), ("timestamp", 18, 8)]
XYZ = np.dtype({"names": ["x", "y", "z"], "formats": ["<f4"] * 3, "offsets": [0, 4, 8], "itemsize": 16})
XYZ_FIELDS = [("x", 0, 7), ("y", 4, 7), ("z", 8, 7)]


def simulate_scan(pose, s: int, rng, range_noise: float):
    """One scan: returns (p_raw (N,3) lidar frame at each point's time, t (N,) s, ring (N,), p_gt deskewed to scan end)."""
    az = np.linspace(0, 2 * np.pi, N_AZ, endpoint=False)
    dirs_l = np.stack([np.cos(ELEV)[None, :] * np.cos(az)[:, None],
                       np.cos(ELEV)[None, :] * np.sin(az)[:, None],
                       np.broadcast_to(np.sin(ELEV)[None, :], (N_AZ, N_RINGS))], axis=-1).reshape(-1, 3)
    rings = np.broadcast_to(np.arange(N_RINGS)[None, :], (N_AZ, N_RINGS)).reshape(-1)
    t_az = s / SCAN_HZ + (np.arange(N_AZ) + 0.5) / N_AZ / SCAN_HZ        # firing time per azimuth column
    t_pt = np.repeat(t_az, N_RINGS)
    R_pt, x_pt = pose(t_pt)
    d_w = R_pt.apply(dirs_l)
    r = cast(x_pt, d_w) + rng.normal(0, range_noise, len(t_pt))         # noise along the beam
    X_w = x_pt + d_w * r[:, None]                                        # measured points in the world
    p_raw = dirs_l * r[:, None]
    t_end = t_pt.max()
    R_e, x_e = pose(np.array([t_end]))
    p_gt = R_e[0].inv().apply(X_w - x_e[0])                              # perfect deskew to scan end
    return p_raw, t_pt, rings, p_gt


def main():
    from rosbags.rosbag2 import Writer
    from rosbags.typesys import Stores, get_typestore

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("out", type=Path)
    ap.add_argument("--profile", default="twist", choices=["twist", "rock", "slow", "still", "drive", "calib"])
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--range-noise", type=float, default=0.01, help="1-sigma range noise (m)")
    ap.add_argument("--first-point", action="store_true", help="stamp headers with the first point (ts_first_point: true)")
    ap.add_argument("--imu-delay", type=float, default=0.0,
                    help="s added to every IMU stamp (a late IMU clock); the node's imu_time_offset should be minus this")
    a = ap.parse_args()
    rng = np.random.default_rng(a.seed)
    ts = get_typestore(Stores.ROS2_HUMBLE)
    dur, pose, has_base = profile(a.profile)
    msgs = []  # (stamp_s, topic, msgtype, msg)
    zeros9 = np.zeros(9)
    V3, Q = ts.types["geometry_msgs/msg/Vector3"], ts.types["geometry_msgs/msg/Quaternion"]

    # IMU (at the lidar centre)
    t_imu = np.arange(0.0, dur, 1.0 / IMU_HZ)
    w_l = body_rate(pose, t_imu)
    R_wl, x_wl = pose(t_imu)
    h = 1e-3
    acc_w = (pose(t_imu + h)[1] - 2 * x_wl + pose(t_imu - h)[1]) / h ** 2
    f_l = R_wl.inv().apply(acc_w + np.array([0.0, 0.0, G]))           # specific force, lidar frame
    R_il = R_LIDAR_FROM_IMU.inv()
    w_i = R_il.apply(w_l) + GYRO_BIAS + rng.normal(0, GYRO_NOISE, w_l.shape)
    a_i = R_il.apply(f_l) / G + rng.normal(0, ACC_NOISE_G, f_l.shape)
    Imu = ts.types["sensor_msgs/msg/Imu"]
    for k, t in enumerate(t_imu):
        m = Imu(header=header(ts, T0 + t + a.imu_delay), orientation=Q(x=0.0, y=0.0, z=0.0, w=1.0), orientation_covariance=zeros9,
                angular_velocity=V3(x=w_i[k, 0], y=w_i[k, 1], z=w_i[k, 2]), angular_velocity_covariance=zeros9,
                linear_acceleration=V3(x=a_i[k, 0], y=a_i[k, 1], z=a_i[k, 2]), linear_acceleration_covariance=zeros9)
        msgs.append((T0 + t + a.imu_delay, "/rslidar_imu_data", "sensor_msgs/msg/Imu", m))

    # Rover odometry (base_link velocity in base_link, like robot_localization / ZED)
    if has_base:
        Odom = ts.types["nav_msgs/msg/Odometry"]
        P, PwC = ts.types["geometry_msgs/msg/Pose"], ts.types["geometry_msgs/msg/PoseWithCovariance"]
        Tw, TwC = ts.types["geometry_msgs/msg/Twist"], ts.types["geometry_msgs/msg/TwistWithCovariance"]
        Pt = ts.types["geometry_msgs/msg/Point"]
        t_od = np.arange(0.0, dur, 1.0 / ODOM_HZ)
        Rb, xb = pose.base(t_od)
        hb = 1e-3
        v_w = (pose.base(t_od + hb)[1] - pose.base(t_od - hb)[1]) / (2 * hb)
        v_b = Rb.inv().apply(v_w) * (1 + rng.normal(0, ODOM_NOISE, (len(t_od), 1)))
        w_b = (pose.base(t_od - hb)[0].inv() * pose.base(t_od + hb)[0]).as_rotvec() / (2 * hb)
        qb = Rb.as_quat()
        for k, t in enumerate(t_od):
            m = Odom(header=header(ts, T0 + t, "odom"), child_frame_id="base_link",
                     pose=PwC(pose=P(position=Pt(x=xb[k, 0], y=xb[k, 1], z=xb[k, 2]),
                                     orientation=Q(x=qb[k, 0], y=qb[k, 1], z=qb[k, 2], w=qb[k, 3])),
                              covariance=np.zeros(36)),
                     twist=TwC(twist=Tw(linear=V3(x=v_b[k, 0], y=v_b[k, 1], z=v_b[k, 2]),
                                        angular=V3(x=w_b[k, 0], y=w_b[k, 1], z=w_b[k, 2])),
                               covariance=np.zeros(36)))
            msgs.append((T0 + t, "/odom", "nav_msgs/msg/Odometry", m))

    # Lidar scans
    n_scans = int(dur * SCAN_HZ) - 1
    worst = 0.0
    for s in range(n_scans):
        p_raw, t_pt, rings, p_gt = simulate_scan(pose, s, rng, a.range_noise)
        worst = max(worst, float(np.percentile(np.linalg.norm(p_raw - p_gt, axis=1), 99)))
        t_end = t_pt.max()
        rec = np.zeros(len(p_raw), XYZIRT)
        rec["x"], rec["y"], rec["z"] = p_raw.T
        rec["intensity"], rec["ring"], rec["timestamp"] = 50.0, rings, T0 + t_pt
        stamp = T0 + (t_pt.min() if a.first_point else t_end)
        msgs.append((T0 + t_end, "/rslidar_points", "sensor_msgs/msg/PointCloud2",
                     cloud_msg(ts, stamp, XYZIRT_FIELDS, rec)))
        gt = np.zeros(len(p_gt), XYZ)
        gt["x"], gt["y"], gt["z"] = p_gt.T
        msgs.append((T0 + t_end, "/rko_lio/deskewed_scan", "sensor_msgs/msg/PointCloud2",
                     cloud_msg(ts, T0 + t_end, XYZ_FIELDS, gt)))

    msgs.sort(key=lambda m: m[0])
    a.out.parent.mkdir(parents=True, exist_ok=True)
    with Writer(a.out, version=8) as w:
        conns = {}
        for stamp, topic, mtype, m in msgs:
            if topic not in conns:
                conns[topic] = w.add_connection(topic, mtype, typestore=ts)
            w.write(conns[topic], int(round(stamp * 1e9)), ts.serialize_cdr(m, mtype))
    print(f"Wrote {a.out}: profile={a.profile}, {dur:.0f} s, {n_scans} scans, {len(t_imu)} IMU msgs"
          + (", /odom" if has_base else "")
          + f"; worst-scan 99th-pct skew {100 * worst:.1f} cm; peak |omega| {np.linalg.norm(w_l, axis=1).max():.2f} rad/s")


if __name__ == "__main__":
    main()
