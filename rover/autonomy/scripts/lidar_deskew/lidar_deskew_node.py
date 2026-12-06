#!/usr/bin/env python3
"""
lidar_deskew_node.py - motion-compensate (deskew) RoboSense Airy scans on the rover.

Subscribes
  cloud_topic  (sensor_msgs/PointCloud2, XYZIRT with per-point 'timestamp')   default /rslidar_points
  imu_topic    (sensor_msgs/Imu, the Airy's built-in IMU; g or m/s^2 both OK)  default /rslidar_imu_data
  odom_topic   (nav_msgs/Odometry, optional: rover velocity for translation)   default "" (off)
               e.g. /odom/ekf (robot_localization), /zed_node/odom, /Odometry (FAST-LIO)
Publishes
  output_topic (sensor_msgs/PointCloud2) same fields/frame as the input, x/y/z corrected,
               stamped at the reference time (scan end by default).    default /rslidar_points_deskewed
  /diagnostics (diagnostic_msgs/DiagnosticArray, 1 Hz) health for Foxglove's Diagnostics panel / rqt_robot_monitor
  ~/preview_raw, ~/preview_deskewed (PointCloud2, only if preview_stride > 0): every Nth point at preview_rate Hz,
               small enough to watch raw vs deskewed in Foxglove over the rover radio

Rotation comes from the Airy gyro (bias re-estimated whenever the rover stands still).
Translation comes from odometry, with the lever arm from the base to the lidar taken from TF.
See README.md in this folder for setup, the IMU axis check, and how this fits with FAST-LIO2.
"""
from __future__ import annotations

import array
import time
from collections import deque

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Imu, PointCloud2

try:
    import tf2_ros
except ImportError:  # pragma: no cover
    tf2_ros = None
try:
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
except ImportError:  # pragma: no cover
    DiagnosticArray = None

from deskew_core import (ClockOffset, GyroBiasEstimator, ImuBuffer, cloud_to_struct, deskew_scan,
                         struct_time_field, struct_xyz, to_absolute_seconds)


DIAG_OK, DIAG_WARN, DIAG_ERROR = 0, 1, 2


def stamp_sec(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


def sec_to_stamp(sec: float):
    return Time(seconds=int(np.floor(sec)), nanoseconds=int(round((sec - np.floor(sec)) * 1e9)) % 1_000_000_000).to_msg()


class LidarDeskewNode(Node):
    def __init__(self):
        super().__init__("lidar_deskew")
        p = self.declare_parameter
        self.cloud_topic = p("cloud_topic", "/rslidar_points").value
        self.imu_topic = p("imu_topic", "/rslidar_imu_data").value
        self.out_topic = p("output_topic", "/rslidar_points_deskewed").value
        self.odom_topic = p("odom_topic", "").value
        q = list(p("imu_to_cloud_quat_xyzw", [0.0, 0.0, 0.0, 1.0]).value)
        self.R_ci = Rotation.from_quat(q)
        self.imu_time_offset = float(p("imu_time_offset", 0.0).value)
        self.stamp_at = p("stamp_at", "end").value  # end | start | header
        self.rot_center = np.array(p("rotation_center_in_cloud_xyz", [0.0, 0.0, 0.0]).value, float)
        self.odom_max_age = float(p("odom_max_age", 0.5).value)
        self.base_from_tf = bool(p("base_from_tf", True).value)
        self.R_cb_param = Rotation.from_quat(list(p("cloud_from_base_quat_xyzw", [0.0, 0.0, 0.0, 1.0]).value))
        self.b_param = np.array(p("base_origin_in_cloud_xyz", [0.0, 0.0, 0.0]).value, float)
        self.imu_wait = float(p("imu_wait_timeout", 0.05).value)
        self.bias = GyroBiasEstimator(window_s=float(p("bias_window", 1.0).value),
                                      still_gyro=float(p("still_gyro_threshold", 0.03).value))
        # Odometry faster than this means "moving": the gyro bias is not re-estimated then.
        self.still_speed = float(p("still_speed", 0.03).value)            # m/s
        self.still_turn_rate = float(p("still_turn_rate", 0.02).value)    # rad/s
        init_bias = np.array(p("initial_gyro_bias", [0.0, 0.0, 0.0]).value, float)
        if np.any(init_bias):
            self.bias.bias, self.bias.has_bias = init_bias, True
        reliable_out = bool(p("publish_reliable", True).value)
        self.max_speed = float(p("max_speed", 10.0).value)       # m/s; faster odometry is treated as a glitch
        # Odometry stamped further than this from the lidar clock is on another clock (use_lidar_clock: true).
        self.odom_clock_tolerance = float(p("odom_clock_tolerance", 1.0).value)  # s
        self.max_scan_span = float(p("max_scan_span", 0.3).value)  # s; longer first-to-last point = bad timestamps
        # Odometry child frames that ARE the Airy IMU (FAST-LIO2 publishes camera_init -> body, and 'body' is not in
        # the rover TF tree): velocity is rotated with imu_to_cloud_quat and the IMU is taken to sit at
        # rotation_center_in_cloud_xyz (the Airy's IMU is inside the sensor, a few mm from the optical centre).
        self.imu_body_frames = set(p("imu_body_frames", ["body"]).value)
        self.preview_stride = int(p("preview_stride", 0).value)
        self.preview_period = 1.0 / max(float(p("preview_rate", 2.0).value), 1e-3)
        self._last_preview = -1e9

        self.imu = ImuBuffer(seconds=3.0)
        self.pending: list = []
        self.odom = deque(maxlen=200)  # (stamp, v_base(3), child_frame), ~2-4 s of odometry
        self._prev_pose = None   # (t, position, orientation) of the last odometry message
        self._twist_seen = False  # the odometry source fills in twist (else its pose is differentiated)
        self._motion = None       # (t, speed m/s, turn rate rad/s) from the last odometry message
        self.clock = ClockOffset(window_s=5.0)  # ROS time - lidar time, from IMU arrivals
        self._odom_mapped = False  # odometry stamps are being moved onto the lidar clock
        self._base_cache: dict = {}
        self.stats = dict(n=0, ms=0.0, w_max=0.0, passthrough=0, odom_used=0)
        self._last_report = time.monotonic()
        self.diag = dict(n=0, ms=0.0, w_max=0.0, passthrough=0, odom_used=0)
        self._last_diag = time.monotonic()
        self._problems: dict = {}  # level -> (message, monotonic time)

        sensor_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=5)
        imu_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=400)
        out_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE if reliable_out else ReliabilityPolicy.BEST_EFFORT,
                             history=HistoryPolicy.KEEP_LAST, depth=2)
        self.pub = self.create_publisher(PointCloud2, self.out_topic, out_qos)
        self.diag_pub = self.create_publisher(DiagnosticArray, "/diagnostics", 10) if DiagnosticArray else None
        if self.preview_stride > 0:
            self.preview_pubs = (self.create_publisher(PointCloud2, "~/preview_raw", out_qos),
                                 self.create_publisher(PointCloud2, "~/preview_deskewed", out_qos))
        self.create_subscription(Imu, self.imu_topic, self.on_imu, imu_qos)
        self.create_subscription(PointCloud2, self.cloud_topic, self.on_cloud, sensor_qos)
        if self.odom_topic:
            self.create_subscription(Odometry, self.odom_topic, self.on_odom, 20)
        if self.odom_topic and self.base_from_tf and tf2_ros is not None:
            self.tf_buffer = tf2_ros.Buffer()
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        else:
            self.tf_buffer = None
        self.create_timer(0.02, self.try_process)  # also flushes scans whose IMU never catches up
        self.create_timer(1.0, self.publish_diagnostics)

        self.get_logger().info(
            f"{self.cloud_topic} + {self.imu_topic}"
            + (f" + {self.odom_topic}" if self.odom_topic else " (rotation only)")
            + f" -> {self.out_topic}; imu_to_cloud_quat={np.round(self.R_ci.as_quat(), 4).tolist()}, stamp_at={self.stamp_at}")
        if self.R_ci.magnitude() < 1e-6:
            self._warn("imu_to_cloud_quat_xyzw is the identity placeholder. Confirm it with the axis check or "
                                   "`airy_deskew_eval.py calibrate`: a wrong value makes the cloud worse, not better.")

    # ------------------------------------------------------------------ logging + health
    def _warn(self, msg: str, **kw):
        self._problems[DIAG_WARN] = (msg, time.monotonic())
        self.get_logger().warn(msg, **kw)

    def _error(self, msg: str, **kw):
        self._problems[DIAG_ERROR] = (msg, time.monotonic())
        self.get_logger().error(msg, **kw)

    def health(self):
        """(level, summary, key/values) over the time since the last call; level 0 OK, 1 WARN, 2 ERROR."""
        now = time.monotonic()
        dt = max(now - self._last_diag, 1e-3)
        d = self.diag
        recent = {lvl: m for lvl, (m, t) in self._problems.items() if now - t < 5.0}
        if DIAG_ERROR in recent:
            level, summary = DIAG_ERROR, recent[DIAG_ERROR]
        elif d["n"] == 0:
            level, summary = DIAG_ERROR, (f"No scans deskewed in the last {dt:.0f} s"
                                          + (f" ({d['passthrough']} passed through unchanged)" if d["passthrough"]
                                             else f": nothing arriving on {self.cloud_topic}?"))
        elif DIAG_WARN in recent:
            level, summary = DIAG_WARN, recent[DIAG_WARN]
        elif self.R_ci.magnitude() < 1e-6:
            level, summary = DIAG_WARN, "imu_to_cloud_quat_xyzw is still the identity placeholder"
        elif not self.bias.has_bias:
            level, summary = DIAG_WARN, "Gyro bias not estimated yet: keep the rover still for 1 s"
        else:
            level, summary = DIAG_OK, f"Deskewing {d['n'] / dt:.1f} scans/s"
        values = {
            "scans_per_s": f"{d['n'] / dt:.2f}",
            "ms_per_scan": f"{d['ms'] / d['n']:.1f}" if d["n"] else "-",
            "passed_through": str(d["passthrough"]),
            "odometry_used": f"{d['odom_used']}/{d['n']}" if self.odom_topic else "off",
            "odometry_clock": ("off" if not self.odom_topic else
                               f"mapped onto lidar clock ({self.clock.offset:+.3f} s)" if self._odom_mapped
                               else "same as lidar"),
            "peak_rate_rad_s": f"{d['w_max']:.2f}",
            "gyro_bias_rad_s": str(np.round(self.bias.bias, 4).tolist()) if self.bias.has_bias else "not estimated",
            "imu_to_cloud_quat_xyzw": str(np.round(self.R_ci.as_quat(), 4).tolist()),
            "input": f"{self.cloud_topic} + {self.imu_topic}" + (f" + {self.odom_topic}" if self.odom_topic else ""),
            "output": self.out_topic,
        }
        self.diag = dict(n=0, ms=0.0, w_max=0.0, passthrough=0, odom_used=0)
        self._last_diag = now
        return level, summary, values

    def publish_diagnostics(self):
        level, summary, values = self.health()
        if self.diag_pub is None:
            return
        st = DiagnosticStatus(level=bytes([level]), name=f"lidar_deskew: {self.out_topic}", message=summary,
                              hardware_id="robosense_airy")
        st.values = [KeyValue(key=k, value=v) for k, v in values.items()]
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        arr.status = [st]
        self.diag_pub.publish(arr)

    # ------------------------------------------------------------------ inputs
    def _ros_now(self):
        """ROS time in seconds (sim time during bag playback), or None where no clock is available."""
        try:
            return self.get_clock().now().nanoseconds * 1e-9
        except Exception:
            return None

    def on_imu(self, msg: Imu):
        t = stamp_sec(msg.header.stamp) + self.imu_time_offset
        now = self._ros_now()
        if now is not None:
            self.clock.add(t, now)
        w = np.array([msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z])
        a = msg.linear_acceleration
        acc_norm = float(np.sqrt(a.x * a.x + a.y * a.y + a.z * a.z))
        if self.bias.add(t, w, acc_norm, moving=self.rover_moving(t)) and self.bias.updates == 1:
            self.get_logger().info(f"Gyro bias estimated (still for {self.bias.window_s:.1f} s): "
                                   f"{np.round(self.bias.bias, 4).tolist()} rad/s")
        self.imu.add(t, w)
        self.try_process()

    def odom_time_to_lidar(self, t: float):
        """Odometry stamp -> lidar clock, or None if it can't be placed yet.

        Odometry is stamped with ROS time. With use_lidar_clock: true the clouds and IMU are not (the Airy's clock
        counts from power-up), so without this the node would never pair odometry with a scan and would silently
        deskew rotation only."""
        if not self.imu.t:
            return t  # nothing on the lidar clock to compare with yet: assume the same clock until the IMU arrives
        gap = t - self.imu.latest
        mapped = abs(gap) > self.odom_clock_tolerance
        off = self.clock.offset
        if mapped:
            if off is None:
                self._warn(f"Odometry on {self.odom_topic} is {gap:+.1f} s from the lidar clock and the offset "
                           "between the clocks is not known yet; ignoring odometry.", throttle_duration_sec=5.0)
                return None
            t -= off
        if mapped != self._odom_mapped:  # clock domain changed: forget odometry stamped the other way
            self.odom.clear()
            self._prev_pose, self._motion, self._odom_mapped = None, None, mapped
            if mapped:
                self.get_logger().info(
                    f"Odometry on {self.odom_topic} is on another clock than the lidar ({gap:+.1f} s apart; "
                    f"rslidar_sdk use_lidar_clock: true?). Mapping its stamps with the measured offset "
                    f"{off:+.3f} s.")
        return t

    def on_odom(self, msg: Odometry):
        t = self.odom_time_to_lidar(stamp_sec(msg.header.stamp))
        if t is None:
            return
        tw = msg.twist.twist
        v = np.array([tw.linear.x, tw.linear.y, tw.linear.z])
        ang = getattr(tw, "angular", None)
        w = np.array([ang.x, ang.y, ang.z]) if ang is not None else np.zeros(3)
        pp = msg.pose.pose
        pos = np.array([pp.position.x, pp.position.y, pp.position.z])
        rot = Rotation.from_quat([pp.orientation.x, pp.orientation.y, pp.orientation.z, pp.orientation.w])
        if np.any(v) or np.any(w):
            self._twist_seen = True
        prev, self._prev_pose = self._prev_pose, (t, pos, rot)
        t_v, rate = t, float(np.linalg.norm(w))
        if not self._twist_seen and prev is not None and t > prev[0]:
            # Sources that never fill in twist (FAST-LIO /Odometry): differentiate the pose. That gives the mean
            # velocity over the interval, so it belongs to the interval's middle, in the middle orientation.
            # A source that has ever published a twist is trusted when it reports zero (the rover is stopped),
            # so a pose correction while stopped never turns into a velocity.
            dt = t - prev[0]
            delta = (prev[2].inv() * rot).as_rotvec()
            mid = prev[2] * Rotation.from_rotvec(0.5 * delta)
            v = mid.inv().apply((pos - prev[1]) / dt)
            t_v, rate = 0.5 * (t + prev[0]), float(np.linalg.norm(delta) / dt)
        if not np.all(np.isfinite(v)) or np.linalg.norm(v) > self.max_speed:
            self._warn(f"Ignoring odometry velocity {np.round(v, 2).tolist()} m/s from {self.odom_topic}.",
                                   throttle_duration_sec=5.0)
            return
        self._motion = (t_v, float(np.linalg.norm(v)), rate)
        if self.odom and t_v <= self.odom[-1][0]:
            return
        self.odom.append((t_v, v, msg.child_frame_id))

    def rover_moving(self, t: float) -> bool:
        """True when recent odometry shows the rover driving or turning (then the gyro bias is not re-estimated)."""
        if self._motion is None or abs(t - self._motion[0]) > self.odom_max_age:
            return False  # no odometry: the bias estimator relies on the gyro and accelerometer alone
        return self._motion[1] > self.still_speed or self._motion[2] > self.still_turn_rate

    def odom_velocity(self, t_query: float):
        """Base velocity interpolated at t_query, or None if odometry is missing/stale."""
        if not self.odom:
            return None
        ts = np.fromiter((o[0] for o in self.odom), float, len(self.odom))
        j = int(np.argmin(np.abs(ts - t_query)))
        if abs(ts[j] - t_query) > self.odom_max_age:
            return None
        if len(ts) > 1 and ts[0] <= t_query <= ts[-1]:
            vs = np.array([o[1] for o in self.odom])
            v = np.array([np.interp(t_query, ts, vs[:, k]) for k in range(3)])
        else:
            v = self.odom[j][1]
        return v, self.odom[j][2]

    def on_cloud(self, msg: PointCloud2):
        try:
            arr = cloud_to_struct(msg)
        except Exception as e:  # malformed cloud
            self._error(f"Cannot parse point cloud: {e}", throttle_duration_sec=5.0)
            return
        tname = struct_time_field(arr)
        hdr = stamp_sec(msg.header.stamp)
        t = None
        if tname is not None:
            t, _ = to_absolute_seconds(arr[tname].astype(np.float64), hdr)
        if t is None:
            self._error("Point cloud has no per-point time field: build rslidar_sdk with "
                                    "POINT_TYPE XYZIRT. Passing scans through unchanged.", throttle_duration_sec=10.0)
            self.publish(msg, arr, hdr)
            return
        finite = np.isfinite(t)
        if finite.any() and np.ptp(t[finite]) > self.max_scan_span:
            self._error(f"Point times span {np.ptp(t[finite]):.2f} s in one scan (expected ~0.1 s): the "
                                    "'timestamp' field is not what this node expects. Passing scans through unchanged.",
                                    throttle_duration_sec=10.0)
            self.publish(msg, arr, hdr)
            return
        self.pending.append((msg, arr, t, hdr, time.monotonic()))
        if len(self.pending) > 5:  # never build up latency
            m, a_, t_, h, _ = self.pending.pop(0)
            self._count("passthrough")
            self.publish(m, a_, self.ref_time(t_, h))
        self.try_process()

    # ------------------------------------------------------------------ processing
    def _count(self, key: str):
        self.stats[key] += 1
        self.diag[key] += 1

    def base_extrinsic(self, cloud_frame: str, base_frame: str):
        """(R_cloud_from_base, base origin in cloud frame)."""
        if base_frame in self.imu_body_frames:
            return self.R_ci, self.rot_center
        if self.tf_buffer is None or not base_frame or base_frame == cloud_frame:
            return (self.R_cb_param, self.b_param) if self.tf_buffer is None else (Rotation.identity(), np.zeros(3))
        key = (cloud_frame, base_frame)
        if key not in self._base_cache:
            try:
                tf = self.tf_buffer.lookup_transform(cloud_frame, base_frame, Time(), timeout=Duration(seconds=0.0))
            except Exception as e:
                self._warn(f"No TF {cloud_frame} <- {base_frame} yet ({e}); using rotation-only deskew.",
                                       throttle_duration_sec=5.0)
                return None
            r, tr = tf.transform.rotation, tf.transform.translation
            self._base_cache[key] = (Rotation.from_quat([r.x, r.y, r.z, r.w]), np.array([tr.x, tr.y, tr.z]))
            self.get_logger().info(f"Base extrinsic {cloud_frame} <- {base_frame}: base origin at "
                                   f"{np.round(self._base_cache[key][1], 3).tolist()} m in {cloud_frame}")
        return self._base_cache[key]

    def try_process(self):
        while self.pending:
            msg, arr, t, hdr, arrived = self.pending[0]
            finite = np.isfinite(t)
            if not finite.any():
                self.pending.pop(0)
                self._count("passthrough")
                self.publish(msg, arr, hdr)
                continue
            hi = float(t[finite].max())
            if self.imu.latest < hi and time.monotonic() - arrived < self.imu_wait:
                return  # wait for IMU to cover the whole scan
            self.pending.pop(0)
            self.process(msg, arr, t, hdr)

    def ref_time(self, t, hdr):
        """The time every published scan is stamped with (deskewed or passed through), so stamps stay consistent."""
        finite = np.isfinite(t)
        if not finite.any():
            return hdr
        return {"end": float(t[finite].max()), "start": float(t[finite].min())}.get(self.stamp_at, hdr)

    def process(self, msg, arr, t, hdr):
        t0 = time.perf_counter()
        finite = np.isfinite(t)
        lo, hi = float(t[finite].min()), float(t[finite].max())
        t_ref = self.ref_time(t, hdr)
        if not self.imu.t:
            self._warn(f"No IMU on {self.imu_topic}; publishing scans unchanged.", throttle_duration_sec=5.0)
            self._count("passthrough")
            self.publish(msg, arr, t_ref)
            return
        t_imu, w_raw = self.imu.window(min(lo, t_ref), max(hi, t_ref))
        gap_to_scan = max(t_imu[0] - lo, hi - t_imu[-1], 0.0)
        if gap_to_scan > 0.1:
            lag = self.imu.latest - hi
            self._error(
                f"IMU does not cover this scan (newest IMU is {lag:+.3f} s from the scan end). "
                + ("Clocks differ: set use_lidar_clock: true in rslidar.yaml, or imu_time_offset."
                   if abs(lag) > 1.0 else "IMU stalled or dropped.")
                + " Publishing scans unchanged.", throttle_duration_sec=5.0)
            self._count("passthrough")
            self.publish(msg, arr, t_ref)
            return
        if len(t_imu) > 1 and np.diff(t_imu).max() > 0.05:
            self._warn(f"IMU gap of {1e3 * np.diff(t_imu).max():.0f} ms inside a scan (expected 20 ms: the "
                                   "Airy IMU publishes 50 Hz); the rate is held across it.", throttle_duration_sec=5.0)
        w_c = self.R_ci.apply(w_raw - self.bias.bias)

        v_lin, b = None, self.rot_center
        if self.odom_topic:
            od = self.odom_velocity(0.5 * (lo + hi))
            if od is not None:
                ext = self.base_extrinsic(msg.header.frame_id, od[1])
                if ext is not None:
                    R_cb, b = ext
                    v_lin = R_cb.apply(od[0])
                    self._count("odom_used")
            else:
                self._warn(f"Odometry on {self.odom_topic} is missing or older than {self.odom_max_age} s; "
                                       "deskewing rotation only.", throttle_duration_sec=5.0)

        xyz = struct_xyz(arr)
        preview = self.preview_stride > 0 and time.monotonic() - self._last_preview >= self.preview_period
        raw_preview = arr[::self.preview_stride].copy() if preview else None
        out, t_ref, _ = deskew_scan(xyz, t, t_imu, w_c, t_ref=t_ref, v_lin=v_lin, b=b)
        ok = np.isfinite(out).all(axis=1)
        for k, name in enumerate("xyz"):
            arr[name][ok] = out[ok, k]
        self.publish(msg, arr, t_ref)
        if preview:
            self._last_preview = time.monotonic()
            self.publish(msg, raw_preview, t_ref, self.preview_pubs[0])
            self.publish(msg, arr[::self.preview_stride], t_ref, self.preview_pubs[1])

        ms = 1e3 * (time.perf_counter() - t0)
        w_max = float(np.linalg.norm(w_c, axis=1).max()) if len(w_c) else 0.0
        for d in (self.stats, self.diag):
            d["n"] += 1
            d["ms"] += ms
            d["w_max"] = max(d["w_max"], w_max)
        s = self.stats
        if time.monotonic() - self._last_report > 10.0 and s["n"]:
            self.get_logger().info(
                f"{s['n']} scans deskewed in the last {time.monotonic() - self._last_report:.0f} s, "
                f"{s['ms'] / s['n']:.1f} ms each, peak rate {s['w_max']:.2f} rad/s, "
                f"odometry used on {s['odom_used']}, passed through unchanged {s['passthrough']}"
                + ("" if self.bias.has_bias else "; gyro bias NOT estimated yet (keep the rover still for 1 s)"))
            self.stats = dict(n=0, ms=0.0, w_max=0.0, passthrough=0, odom_used=0)
            self._last_report = time.monotonic()

    def publish(self, msg_in: PointCloud2, arr: np.ndarray, stamp: float, pub=None):
        out = PointCloud2()
        out.header.frame_id = msg_in.header.frame_id
        out.header.stamp = sec_to_stamp(stamp)
        same_shape = len(arr) == msg_in.width * msg_in.height and msg_in.row_step == msg_in.width * msg_in.point_step
        out.height, out.width = (msg_in.height, msg_in.width) if same_shape else (1, len(arr))
        out.fields = msg_in.fields
        out.is_bigendian = msg_in.is_bigendian
        out.point_step = msg_in.point_step
        out.row_step = out.width * out.point_step
        out.is_dense = msg_in.is_dense
        buf = array.array("B")
        buf.frombytes(arr.tobytes())
        out.data = buf
        (pub or self.pub).publish(out)


def main():
    rclpy.init()
    node = LidarDeskewNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
