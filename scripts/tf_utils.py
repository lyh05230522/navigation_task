#!/usr/bin/env python3
"""TF listener for namespaced (or top-level) robots."""

from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_msgs.msg import TFMessage


class NamespacedTFListener:
    def __init__(self, node, buffer, namespace: str):
        self.buffer = buffer
        ns = namespace.strip("/")
        tf_topic = f"/{ns}/tf" if ns else "/tf"
        static_topic = f"/{ns}/tf_static" if ns else "/tf_static"
        node.create_subscription(
            TFMessage,
            tf_topic,
            self._dynamic_callback,
            QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE),
        )
        static_qos = QoSProfile(
            depth=100,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        node.create_subscription(TFMessage, static_topic, self._static_callback, static_qos)

    def _dynamic_callback(self, msg: TFMessage):
        for transform in msg.transforms:
            self.buffer.set_transform(transform, "default_authority")

    def _static_callback(self, msg: TFMessage):
        for transform in msg.transforms:
            self.buffer.set_transform_static(transform, "default_authority")
