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

Rotation comes from the Airy gyro (bias re-estimated whenever the rover stands still).
Translation comes from odometry, with the lever arm from the base to the lidar taken from TF.
See README.md in this folder for setup, the IMU axis check, and how this fits with FAST-LIO2.
"""
from __future__ import annotations

import array
import time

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

from deskew_core import (GyroBiasEstimator, ImuBuffer, cloud_to_struct, deskew_scan, struct_time_field,
                         struct_xyz, to_absolute_seconds)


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
        init_bias = np.array(p("initial_gyro_bias", [0.0, 0.0, 0.0]).value, float)
        if np.any(init_bias):
            self.bias.bias, self.bias.has_bias = init_bias, True
        reliable_out = bool(p("publish_reliable", True).value)

        self.imu = ImuBuffer(seconds=3.0)
        self.pending: list = []
        self.odom = None  # (stamp, v_base(3), child_frame)
        self._prev_pose = None
        self._base_cache: dict = {}
        self.stats = dict(n=0, ms=0.0, w_max=0.0, passthrough=0, odom_used=0)
        self._last_report = time.monotonic()

        sensor_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=5)
        imu_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=400)
        out_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE if reliable_out else ReliabilityPolicy.BEST_EFFORT,
                             history=HistoryPolicy.KEEP_LAST, depth=2)
        self.pub = self.create_publisher(PointCloud2, self.out_topic, out_qos)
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

        self.get_logger().info(
            f"{self.cloud_topic} + {self.imu_topic}"
            + (f" + {self.odom_topic}" if self.odom_topic else " (rotation only)")
            + f" -> {self.out_topic}; imu_to_cloud_quat={np.round(self.R_ci.as_quat(), 4).tolist()}, stamp_at={self.stamp_at}")

    # ------------------------------------------------------------------ inputs
    def on_imu(self, msg: Imu):
        t = stamp_sec(msg.header.stamp) + self.imu_time_offset
        w = np.array([msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z])
        a = msg.linear_acceleration
        if self.bias.add(t, w, float(np.sqrt(a.x * a.x + a.y * a.y + a.z * a.z))) and self.bias.updates == 1:
            self.get_logger().info(f"Gyro bias estimated (still for {self.bias.window_s:.1f} s): "
                                   f"{np.round(self.bias.bias, 4).tolist()} rad/s")
        self.imu.add(t, w)
        self.try_process()

    def on_odom(self, msg: Odometry):
        t = stamp_sec(msg.header.stamp)
        tw = msg.twist.twist.linear
        v = np.array([tw.x, tw.y, tw.z])
        pp = msg.pose.pose
        pos = np.array([pp.position.x, pp.position.y, pp.position.z])
        rot = Rotation.from_quat([pp.orientation.x, pp.orientation.y, pp.orientation.z, pp.orientation.w])
        if not np.any(v) and self._prev_pose is not None and t > self._prev_pose[0]:
            # Some sources (e.g. FAST-LIO /Odometry) leave twist empty: differentiate the pose instead.
            v = rot.inv().apply((pos - self._prev_pose[1]) / (t - self._prev_pose[0]))
        self._prev_pose = (t, pos)
        self.odom = (t, v, msg.child_frame_id)

    def on_cloud(self, msg: PointCloud2):
        try:
            arr = cloud_to_struct(msg)
        except Exception as e:  # malformed cloud
            self.get_logger().error(f"Cannot parse point cloud: {e}", throttle_duration_sec=5.0)
            return
        tname = struct_time_field(arr)
        hdr = stamp_sec(msg.header.stamp)
        t = None
        if tname is not None:
            t, _ = to_absolute_seconds(arr[tname].astype(np.float64), hdr)
        if t is None:
            self.get_logger().error("Point cloud has no per-point time field: build rslidar_sdk with "
                                    "POINT_TYPE XYZIRT. Passing scans through unchanged.", throttle_duration_sec=10.0)
            self.publish(msg, arr, hdr)
            return
        self.pending.append((msg, arr, t, hdr, time.monotonic()))
        if len(self.pending) > 5:  # never build up latency
            m, a_, _, h, _ = self.pending.pop(0)
            self.stats["passthrough"] += 1
            self.publish(m, a_, h)
        self.try_process()

    # ------------------------------------------------------------------ processing
    def base_extrinsic(self, cloud_frame: str, base_frame: str):
        """(R_cloud_from_base, base origin in cloud frame)."""
        if self.tf_buffer is None or not base_frame or base_frame == cloud_frame:
            return (self.R_cb_param, self.b_param) if self.tf_buffer is None else (Rotation.identity(), np.zeros(3))
        key = (cloud_frame, base_frame)
        if key not in self._base_cache:
            try:
                tf = self.tf_buffer.lookup_transform(cloud_frame, base_frame, Time(), timeout=Duration(seconds=0.0))
            except Exception as e:
                self.get_logger().warn(f"No TF {cloud_frame} <- {base_frame} yet ({e}); using rotation-only deskew.",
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
                self.publish(msg, arr, hdr)
                continue
            hi = float(t[finite].max())
            if self.imu.latest < hi and time.monotonic() - arrived < self.imu_wait:
                return  # wait for IMU to cover the whole scan
            self.pending.pop(0)
            self.process(msg, arr, t, hdr)

    def process(self, msg, arr, t, hdr):
        t0 = time.perf_counter()
        finite = np.isfinite(t)
        lo, hi = float(t[finite].min()), float(t[finite].max())
        t_ref = {"end": hi, "start": lo}.get(self.stamp_at, hdr)
        if not self.imu.t:
            self.get_logger().warn(f"No IMU on {self.imu_topic}; publishing scans unchanged.", throttle_duration_sec=5.0)
            self.stats["passthrough"] += 1
            self.publish(msg, arr, hdr)
            return
        t_imu, w_raw = self.imu.window(min(lo, t_ref), max(hi, t_ref))
        w_c = self.R_ci.apply(w_raw - self.bias.bias)

        v_lin, b = None, self.rot_center
        if self.odom_topic:
            if self.odom is not None and abs(self.odom[0] - t_ref) < self.odom_max_age:
                ext = self.base_extrinsic(msg.header.frame_id, self.odom[2])
                if ext is not None:
                    R_cb, b = ext
                    v_lin = R_cb.apply(self.odom[1])
                    self.stats["odom_used"] += 1
            else:
                self.get_logger().warn(f"Odometry on {self.odom_topic} is missing or older than {self.odom_max_age} s; "
                                       "deskewing rotation only.", throttle_duration_sec=5.0)

        xyz = struct_xyz(arr)
        out, t_ref, _ = deskew_scan(xyz, t, t_imu, w_c, t_ref=t_ref, v_lin=v_lin, b=b)
        ok = np.isfinite(out).all(axis=1)
        for k, name in enumerate("xyz"):
            arr[name][ok] = out[ok, k]
        self.publish(msg, arr, t_ref)

        s = self.stats
        s["n"] += 1
        s["ms"] += 1e3 * (time.perf_counter() - t0)
        s["w_max"] = max(s["w_max"], float(np.linalg.norm(w_c, axis=1).max()) if len(w_c) else 0.0)
        if time.monotonic() - self._last_report > 10.0 and s["n"]:
            self.get_logger().info(
                f"{s['n']} scans deskewed in the last {time.monotonic() - self._last_report:.0f} s, "
                f"{s['ms'] / s['n']:.1f} ms each, peak rate {s['w_max']:.2f} rad/s, "
                f"odometry used on {s['odom_used']}, passed through unchanged {s['passthrough']}"
                + ("" if self.bias.has_bias else "; gyro bias NOT estimated yet (keep the rover still for 1 s)"))
            self.stats = dict(n=0, ms=0.0, w_max=0.0, passthrough=0, odom_used=0)
            self._last_report = time.monotonic()

    def publish(self, msg_in: PointCloud2, arr: np.ndarray, stamp: float):
        out = PointCloud2()
        out.header.frame_id = msg_in.header.frame_id
        out.header.stamp = sec_to_stamp(stamp)
        out.height, out.width = (msg_in.height, msg_in.width) if msg_in.row_step == msg_in.width * msg_in.point_step \
            else (1, msg_in.width * msg_in.height)
        out.fields = msg_in.fields
        out.is_bigendian = msg_in.is_bigendian
        out.point_step = msg_in.point_step
        out.row_step = out.width * out.point_step
        out.is_dense = msg_in.is_dense
        buf = array.array("B")
        buf.frombytes(arr.tobytes())
        out.data = buf
        self.pub.publish(out)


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
