#!/usr/bin/env python3
"""
rslidar_to_fastlio.py - republish the RAW Airy cloud in the layout mainline FAST-LIO2 reads (lidar_type: 2).

Why: FAST-LIO2's Velodyne handler reads float 'intensity', a float32 'time' RELATIVE to the header stamp and a
uint16 'ring'. rslidar_sdk (POINT_TYPE XYZIRT) publishes uint8 intensity and an ABSOLUTE float64 'timestamp'.
PCL silently zeroes the fields it can't match, and FAST-LIO then guesses point times from the yaw angle assuming a
Velodyne-style clockwise spin. The driver's pitch=pi flip reverses the spin direction in the published frame, so
the guess can run backwards. This node fixes the fields only: the points are NOT deskewed (FAST-LIO deskews them
itself).

Subscribes  input_topic   default /rslidar_points            (rslidar_sdk XYZIRT)
Publishes   output_topic  default /rslidar_points_fastlio    x y z intensity (float32), time (float32 s from the
                                                             first point), ring (uint16); header stamp = first point
FAST-LIO2 config: common.lid_topic: /rslidar_points_fastlio, preprocess.lidar_type: 2, timestamp_unit: 0.
"""
from __future__ import annotations

import array

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2, PointField

from deskew_core import VELODYNE_FIELDS, cloud_to_struct, struct_time_field, to_absolute_seconds, to_velodyne_struct


def stamp_sec(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


def sec_to_stamp(sec: float):
    return Time(seconds=int(np.floor(sec)), nanoseconds=int(round((sec - np.floor(sec)) * 1e9)) % 1_000_000_000).to_msg()


def velodyne_msg(header_frame: str, rec: np.ndarray, t0: float) -> PointCloud2:
    out = PointCloud2()
    out.header.frame_id = header_frame
    out.header.stamp = sec_to_stamp(t0)
    out.height, out.width = 1, len(rec)
    out.fields = [PointField(name=n, offset=o, datatype=d, count=1) for n, o, d in VELODYNE_FIELDS]
    out.is_bigendian = False
    out.point_step = rec.dtype.itemsize
    out.row_step = out.point_step * len(rec)
    out.is_dense = True
    buf = array.array("B")
    buf.frombytes(rec.tobytes())
    out.data = buf
    return out


class RslidarToFastLio(Node):
    def __init__(self):
        super().__init__("rslidar_to_fastlio")
        self.in_topic = self.declare_parameter("input_topic", "/rslidar_points").value
        self.out_topic = self.declare_parameter("output_topic", "/rslidar_points_fastlio").value
        self.max_scan_span = float(self.declare_parameter("max_scan_span", 0.3).value)
        sensor_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=5)
        # Reliable publisher: matches FAST-LIO's SensorDataQoS (best effort) and reliable subscribers alike.
        out_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=2)
        self.pub = self.create_publisher(PointCloud2, self.out_topic, out_qos)
        self.create_subscription(PointCloud2, self.in_topic, self.on_cloud, sensor_qos)
        self.get_logger().info(f"{self.in_topic} -> {self.out_topic} (FAST-LIO2 lidar_type 2, timestamp_unit 0)")

    def on_cloud(self, msg: PointCloud2):
        arr = cloud_to_struct(msg)
        tname = struct_time_field(arr)
        t = to_absolute_seconds(arr[tname].astype(np.float64), stamp_sec(msg.header.stamp))[0] if tname else None
        if t is None:
            self.get_logger().error("No per-point time field: build rslidar_sdk with POINT_TYPE XYZIRT. Dropping "
                                    "scans (FAST-LIO would deskew them wrongly).", throttle_duration_sec=10.0)
            return
        rec, t0 = to_velodyne_struct(arr, t)
        if t0 is None:
            return
        span = float(rec["time"].max())
        if span > self.max_scan_span:
            self.get_logger().error(f"Point times span {span:.2f} s in one scan (expected ~0.1 s); dropping scan.",
                                    throttle_duration_sec=10.0)
            return
        self.pub.publish(velodyne_msg(msg.header.frame_id, rec, t0))


def main():
    rclpy.init()
    node = RslidarToFastLio()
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
