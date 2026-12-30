#!/usr/bin/env python3
"""Wait until a registered scan and map->odom / odom->fake-base TF are reachable."""

import argparse
import time

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSPresetProfiles
from sensor_msgs.msg import PointCloud2
from tf2_ros import Buffer
from tf_utils import NamespacedTFListener


class Waiter(Node):
    def __init__(self, namespace: str, duration: float):
        super().__init__(
            "wait_for_localization",
            parameter_overrides=[Parameter("use_sim_time", value=True)],
        )
        self.deadline = time.monotonic() + duration
        self.cloud_seen = False
        self.tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = NamespacedTFListener(self, self.tf_buffer, namespace)
        ns = namespace.strip("/")
        cloud_topic = f"/{ns}/cloud_registered" if ns else "/cloud_registered"
        self.create_subscription(
            PointCloud2,
            cloud_topic,
            lambda msg: setattr(self, "cloud_seen", True),
            QoSPresetProfiles.SENSOR_DATA.value,
        )

    def ready(self) -> bool:
        if not self.cloud_seen:
            return False
        try:
            self.tf_buffer.lookup_transform(
                "map", "odom", rclpy.time.Time(), timeout=Duration(seconds=0.1)
            )
            self.tf_buffer.lookup_transform(
                "odom", "gimbal_yaw", rclpy.time.Time(), timeout=Duration(seconds=0.1)
            )
            return True
        except Exception:
            return False


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--namespace", default="")
    parser.add_argument("--timeout", type=float, default=600.0)
    args = parser.parse_args()

    rclpy.init()
    node = Waiter(args.namespace, args.timeout)
    started = time.monotonic()
    while rclpy.ok() and time.monotonic() < node.deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
        if node.ready():
            print(f"localization ready after {time.monotonic() - started:.1f}s")
            break
    else:
        print("localization NOT ready within timeout")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
