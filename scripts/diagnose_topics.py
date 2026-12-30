#!/usr/bin/env python3
"""Count key navigation topics over a fixed window (for README diagnostics)."""

import argparse
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, PointCloud2
from rosgraph_msgs.msg import Clock

try:
    from livox_ros_driver2.msg import CustomMsg
except Exception:
    CustomMsg = None


class Diagnose(Node):
    def __init__(self, namespace: str):
        super().__init__(
            "diagnose_topics",
            parameter_overrides=[Parameter("use_sim_time", value=True)],
        )
        ns = namespace.strip("/")

        def topic(name):
            return f"/{ns}/{name}" if ns else f"/{name}"

        self.counts = {
            "cloud_registered": 0,
            "odometry": 0,
            "livox_lidar": 0,
            "livox_imu": 0,
            "clock": 0,
        }
        self.frames = {}
        self.create_subscription(
            PointCloud2,
            topic("cloud_registered"),
            lambda m: self.hit("cloud_registered", m),
            qos_profile_sensor_data,
        )
        self.create_subscription(Odometry, topic("odometry"), lambda m: self.hit("odometry", m), 10)
        if CustomMsg is not None:
            self.create_subscription(
                CustomMsg, topic("livox/lidar"), lambda m: self.hit("livox_lidar", m), qos_profile_sensor_data
            )
        self.create_subscription(Imu, topic("livox/imu"), lambda m: self.hit("livox_imu", m), qos_profile_sensor_data)
        self.create_subscription(Clock, topic("clock"), lambda m: self.hit("clock", m), 10)

    def hit(self, key, msg):
        self.counts[key] += 1
        header = getattr(msg, "header", None)
        if header is not None:
            self.frames[key] = header.frame_id


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--namespace", default="")
    parser.add_argument("--duration", type=float, default=10.0)
    args = parser.parse_args()
    rclpy.init()
    node = Diagnose(args.namespace)
    start = time.monotonic()
    while time.monotonic() - start < args.duration and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.1)
    print("counts:", node.counts, "window_s:", round(time.monotonic() - start, 2))
    print("frames:", node.frames)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
