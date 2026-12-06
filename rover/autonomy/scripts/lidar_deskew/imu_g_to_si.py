#!/usr/bin/env python3
"""
imu_g_to_si.py - republish the Airy IMU with acceleration in m/s^2.

rslidar_sdk publishes the Airy's linear_acceleration in g (about 1.0 at rest),
but RKO-LIO (and REP 145) expect m/s^2 (about 9.8 at rest). Gyro is already rad/s.

Run (after sourcing ROS 2):
    python3 imu_g_to_si.py
    python3 imu_g_to_si.py --ros-args -p input_topic:=/rslidar_imu_data -p output_topic:=/rslidar_imu_si

Parameters
    input_topic   (default /rslidar_imu_data)
    output_topic  (default /rslidar_imu_si)
    scale         (default 0.0 = auto: looks at the first 50 messages; ~1 -> multiply by 9.80665, ~9.8 -> pass through)
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu

G = 9.80665
AUTO_SAMPLES = 50


class ImuGToSI(Node):
    def __init__(self):
        super().__init__("imu_g_to_si")
        in_topic = self.declare_parameter("input_topic", "/rslidar_imu_data").value
        out_topic = self.declare_parameter("output_topic", "/rslidar_imu_si").value
        scale = float(self.declare_parameter("scale", 0.0).value)
        self.scale = scale if scale > 0.0 else None
        self.norms = []
        sub_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=200)
        self.pub = self.create_publisher(Imu, out_topic, QoSProfile(depth=200))  # reliable: works with any subscriber
        self.sub = self.create_subscription(Imu, in_topic, self.callback, sub_qos)
        self.get_logger().info(f"{in_topic} -> {out_topic}, scale "
                               + (f"{self.scale}" if self.scale else "auto (deciding from the first messages)"))

    def callback(self, msg: Imu):
        a = msg.linear_acceleration
        if self.scale is None:
            self.norms.append(math.sqrt(a.x * a.x + a.y * a.y + a.z * a.z))
            if len(self.norms) < AUTO_SAMPLES:
                return
            mean = sum(self.norms) / len(self.norms)
            self.scale = G if mean < 3.0 else 1.0
            self.get_logger().info(f"Mean |accel| over {AUTO_SAMPLES} msgs = {mean:.3f} -> "
                                   + ("input is in g, multiplying by 9.80665" if self.scale == G
                                      else "input already in m/s^2, passing through"))
        a.x *= self.scale
        a.y *= self.scale
        a.z *= self.scale
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = ImuGToSI()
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
