#!/usr/bin/env python3
"""Export the TF edge list of a robot to a text file."""

import argparse
import os
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_msgs.msg import TFMessage


class TFExporter(Node):
    def __init__(self, namespace: str, duration: float):
        super().__init__(
            "tf_export_node",
            parameter_overrides=[Parameter("use_sim_time", value=True)],
        )
        self.edges = set()
        self.deadline = time.monotonic() + duration
        ns = namespace.strip("/")
        tf_topic = f"/{ns}/tf" if ns else "/tf"
        static_topic = f"/{ns}/tf_static" if ns else "/tf_static"
        self.create_subscription(TFMessage, tf_topic, lambda msg: self._callback(msg, False), 100)
        static_qos = QoSProfile(
            depth=100,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(
            TFMessage, static_topic, lambda msg: self._callback(msg, True), static_qos
        )

    def _callback(self, msg: TFMessage, static: bool):
        for transform in msg.transforms:
            self.edges.add((transform.header.frame_id, transform.child_frame_id, static))

    def done(self) -> bool:
        return time.monotonic() >= self.deadline

    def write(self, path: str):
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        with open(path, "w", encoding="utf-8") as handle:
            handle.write("# parent -> child [static|dynamic]\n")
            for parent, child, static in sorted(self.edges):
                handle.write(
                    f"{parent} -> {child} {'static' if static else 'dynamic'}\n"
                )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--namespace", default="")
    parser.add_argument("--duration", type=float, default=8.0)
    parser.add_argument("--output", required=True)
    args = parser.parse_args()

    rclpy.init()
    node = TFExporter(args.namespace, args.duration)
    try:
        while rclpy.ok() and not node.done():
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.write(args.output)
        node.destroy_node()
        rclpy.shutdown()
    print(f"TF edges written to {args.output}")


if __name__ == "__main__":
    main()
