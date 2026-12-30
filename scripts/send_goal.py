#!/usr/bin/env python3
"""Send one NavigateToPose goal and record the navigation result."""

import argparse
import json
import math
import os
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
import tf2_ros
from tf_utils import NamespacedTFListener


def yaw_from_quaternion(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def angle_diff(a: float, b: float) -> float:
    return math.atan2(math.sin(a - b), math.cos(a - b))


class GoalRunner(Node):
    def __init__(self, namespace: str):
        super().__init__(
            "single_goal_runner",
            parameter_overrides=[Parameter("use_sim_time", value=True)],
        )
        ns = namespace.strip("/")
        action_name = f"/{ns}/navigate_to_pose" if ns else "/navigate_to_pose"
        self.client = ActionClient(self, NavigateToPose, action_name)
        self.tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = NamespacedTFListener(self, self.tf_buffer, namespace)

    def lookup_pose(self, target_frame: str, source_frame: str):
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and rclpy.ok():
            try:
                return self.tf_buffer.lookup_transform(
                    target_frame,
                    source_frame,
                    rclpy.time.Time(),
                    timeout=Duration(seconds=0.2),
                )
            except Exception:
                rclpy.spin_once(self, timeout_sec=0.1)
        return None

    def run(self, x: float, y: float, yaw: float, timeout_s: float) -> dict:
        self.client.wait_for_server(timeout_sec=15.0)
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"
        # zero stamp: let Nav2 use the latest available TF (robust on slow sims)
        goal.pose.header.stamp.sec = 0
        goal.pose.header.stamp.nanosec = 0
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.position.z = 0.0
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)

        start = time.monotonic()
        goal_future = self.client.send_goal_async(goal)
        while not goal_future.done() and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
        goal_handle = goal_future.result()

        if goal_handle is None or not goal_handle.accepted:
            elapsed = time.monotonic() - start
            return self._record(x, y, yaw, None, elapsed, "FAILED")

        result_future = goal_handle.get_result_async()
        result_label = "TIMEOUT"
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
            if result_future.done():
                status = result_future.result().status
                result_label = {
                    GoalStatus.STATUS_SUCCEEDED: "SUCCEEDED",
                    GoalStatus.STATUS_CANCELED: "CANCELED",
                    GoalStatus.STATUS_ABORTED: "FAILED",
                }.get(status, "UNKNOWN")
                break
            if time.monotonic() - start > timeout_s:
                goal_handle.cancel_goal_async()
                rclpy.spin_once(self, timeout_sec=0.1)
                result_label = "TIMEOUT"
                break

        elapsed = time.monotonic() - start
        tf = self.lookup_pose("map", "gimbal_yaw")
        return self._record(x, y, yaw, tf, elapsed, result_label)

    def _record(self, x, y, yaw, tf, elapsed, result) -> dict:
        record = {
            "target_xyyaw": [x, y, yaw],
            "goal_frame": "map",
            "measured_frame": "gimbal_yaw",
            "stop_pose": None,
            "position_error_m": None,
            "yaw_error_rad": None,
            "elapsed_s": round(elapsed, 3),
            "result": result,
        }
        if tf is not None:
            p = tf.transform.translation
            stop_yaw = yaw_from_quaternion(tf.transform.rotation)
            record["stop_pose"] = [p.x, p.y, stop_yaw]
            record["position_error_m"] = round(math.hypot(p.x - x, p.y - y), 4)
            record["yaw_error_rad"] = round(abs(angle_diff(stop_yaw, yaw)), 4)
        return record


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--namespace", default="")
    parser.add_argument("--x", type=float, default=5.0)
    parser.add_argument("--y", type=float, default=0.0)
    parser.add_argument("--yaw", type=float, default=0.0)
    parser.add_argument("--timeout", type=float, default=60.0)
    parser.add_argument("--output", required=True)
    args = parser.parse_args()

    rclpy.init()
    runner = GoalRunner(args.namespace)
    record = runner.run(args.x, args.y, args.yaw, args.timeout)
    os.makedirs(os.path.dirname(os.path.abspath(args.output)), exist_ok=True)
    with open(args.output, "w", encoding="utf-8") as handle:
        json.dump(record, handle, ensure_ascii=False, indent=2)
    print(json.dumps(record, ensure_ascii=False, indent=2))
    runner.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
