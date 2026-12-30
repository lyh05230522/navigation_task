#!/usr/bin/env python3
"""Seed small_gicp with the task initial pose (map origin, yaw 0)."""

import argparse
import time

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import PoseWithCovarianceStamped
from tf2_ros import Buffer
from tf_utils import NamespacedTFListener


class Seed(Node):
    def __init__(self, namespace: str):
        super().__init__(
            "seed_initial_pose",
            parameter_overrides=[Parameter("use_sim_time", value=True)],
        )
        self.buffer = Buffer(cache_time=Duration(seconds=10.0))
        self.listener = NamespacedTFListener(self, self.buffer, namespace)
        ns = namespace.strip("/")
        topic = f"/{ns}/initialpose" if ns else "/initialpose"
        self.pub = self.create_publisher(PoseWithCovarianceStamped, topic, 10)

    def has_tf(self, target, source):
        try:
            self.buffer.lookup_transform(
                target, source, rclpy.time.Time(), timeout=Duration(seconds=0.1)
            )
            return True
        except Exception:
            return False

    def run(self):
        start = time.monotonic()
        while time.monotonic() - start < 180.0 and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.2)
            if self.has_tf("odom", "gimbal_yaw") or self.has_tf("odom", "base_footprint"):
                break
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = 0.0
        msg.pose.pose.position.y = 0.0
        msg.pose.pose.position.z = 0.0
        msg.pose.pose.orientation.w = 1.0
        self.pub.publish(msg)
        self.get_logger().info("published /initialpose map (0,0,0)")
        start = time.monotonic()
        ok = False
        while time.monotonic() - start < 120.0 and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.2)
            if self.has_tf("map", "gimbal_yaw"):
                ok = True
                break
        print("MAP_READY" if ok else "MAP_NOT_READY")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--namespace", default="")
    args = parser.parse_args()
    rclpy.init()
    node = Seed(args.namespace)
    node.run()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
