#!/usr/bin/env python3
"""Run the upstream Nav2 waypoint follower and record per-waypoint results."""

import argparse
import json
import math
import os
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import FollowWaypoints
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


class WaypointRunner(Node):
    def __init__(self, namespace: str):
        super().__init__(
            "waypoint_runner",
            parameter_overrides=[Parameter("use_sim_time", value=True)],
        )
        ns = namespace.strip("/")
        self.ns = ns
        action_name = f"/{ns}/follow_waypoints" if ns else "/follow_waypoints"
        stop_topic = f"/{ns}/cmd_vel" if ns else "/cmd_vel"
        self.client = ActionClient(self, FollowWaypoints, action_name)
        self.stop_pub = self.create_publisher(Twist, stop_topic, 10)
        self.tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = NamespacedTFListener(self, self.tf_buffer, namespace)
        self.records = {}
        self.recorded = set()
        self.current_waypoint = 0
        self.waypoint_start = 0.0
        self.targets = []

    def lookup_pose(self):
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and rclpy.ok():
            try:
                return self.tf_buffer.lookup_transform(
                    "map",
                    "gimbal_yaw",
                    rclpy.time.Time(),
                    timeout=Duration(seconds=0.2),
                )
            except Exception:
                rclpy.spin_once(self, timeout_sec=0.1)
        return None

    def feedback_callback(self, msg):
        idx = int(msg.feedback.current_waypoint)
        if idx > self.current_waypoint:
            for i in range(self.current_waypoint, min(idx, len(self.targets))):
                self._record_waypoint(i, "SUCCEEDED", time.monotonic() - self.waypoint_start)
            self.current_waypoint = min(idx, len(self.targets))
            self.waypoint_start = time.monotonic()

    def _record_waypoint(self, index: int, result: str, elapsed: float):
        if index in self.recorded or index >= len(self.targets):
            return
        target = self.targets[index]
        tf = self.lookup_pose()
        record = {
            "index": index,
            "target_xyyaw": target,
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
            record["position_error_m"] = round(
                math.hypot(p.x - target[0], p.y - target[1]), 4
            )
            record["yaw_error_rad"] = round(abs(angle_diff(stop_yaw, target[2])), 4)
        self.records[index] = record
        self.recorded.add(index)

    def stop_robot(self):
        twist = Twist()
        for _ in range(10):
            self.stop_pub.publish(twist)
            rclpy.spin_once(self, timeout_sec=0.02)

    def run(self, waypoints, timeout_s: float) -> dict:
        self.targets = [[wp[0], wp[1], wp[2]] for wp in waypoints]
        self.client.wait_for_server(timeout_sec=15.0)

        goal = FollowWaypoints.Goal()
        for x, y, yaw in self.targets:
            pose = PoseStamped()
            pose.header.frame_id = "map"
            pose.header.stamp.sec = 0
            pose.header.stamp.nanosec = 0
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.position.z = 0.0
            pose.pose.orientation.z = math.sin(yaw / 2.0)
            pose.pose.orientation.w = math.cos(yaw / 2.0)
            goal.poses.append(pose)

        total_start = time.monotonic()
        self.waypoint_start = total_start
        goal_future = self.client.send_goal_async(goal, self.feedback_callback)
        while not goal_future.done() and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
        goal_handle = goal_future.result()

        if goal_handle is None or not goal_handle.accepted:
            self._record_waypoint(0, "FAILED", 0.0)
            self.stop_robot()
            return self._summary("PARTIAL", 0)

        result_future = goal_handle.get_result_async()
        status_label = None
        timed_out_index = None

        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
            if result_future.done():
                status = result_future.result().status
                status_label = {
                    GoalStatus.STATUS_SUCCEEDED: "SUCCEEDED",
                    GoalStatus.STATUS_CANCELED: "CANCELED",
                    GoalStatus.STATUS_ABORTED: "FAILED",
                }.get(status, "UNKNOWN")
                break
            if time.monotonic() - self.waypoint_start > timeout_s:
                timed_out_index = min(self.current_waypoint, len(self.targets) - 1)
                self._record_waypoint(
                    timed_out_index, "TIMEOUT", time.monotonic() - self.waypoint_start
                )
                cancel_future = goal_handle.cancel_goal_async()
                cancel_deadline = time.monotonic() + 3.0
                while (
                    not cancel_future.done()
                    and time.monotonic() < cancel_deadline
                    and rclpy.ok()
                ):
                    rclpy.spin_once(self, timeout_sec=0.05)
                self.stop_robot()
                break

        if status_label == "SUCCEEDED":
            for i in range(self.current_waypoint, len(self.targets)):
                self._record_waypoint(
                    i, "SUCCEEDED", time.monotonic() - self.waypoint_start
                )
            route_result = "COMPLETED"
            failure_index = None
        elif status_label is None:
            route_result = "PARTIAL"
            failure_index = timed_out_index
        else:
            idx = min(self.current_waypoint, len(self.targets) - 1)
            self._record_waypoint(idx, status_label, time.monotonic() - self.waypoint_start)
            self.stop_robot()
            route_result = "PARTIAL"
            failure_index = idx

        return self._summary(route_result, failure_index, time.monotonic() - total_start)

    def _summary(self, route_result, failure_index, elapsed_total=0.0) -> dict:
        return {
            "goal_frame": "map",
            "measured_frame": "gimbal_yaw",
            "route_result": route_result,
            "failure_index": failure_index,
            "elapsed_total_s": round(elapsed_total, 3),
            "waypoints": [
                self.records.get(i, {"index": i, "result": "NOT_REACHED"})
                for i in range(len(self.targets))
            ],
        }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--namespace", default="")
    parser.add_argument("--timeout", type=float, default=60.0)
    parser.add_argument("--output", required=True)
    parser.add_argument(
        "--waypoints",
        nargs="+",
        type=float,
        required=True,
        help="x1 y1 yaw1 x2 y2 yaw2 ...",
    )
    args = parser.parse_args()

    if len(args.waypoints) % 3 != 0:
        raise SystemExit("--waypoints must be groups of x y yaw")

    waypoints = [args.waypoints[i : i + 3] for i in range(0, len(args.waypoints), 3)]

    rclpy.init()
    runner = WaypointRunner(args.namespace)
    summary = runner.run(waypoints, args.timeout)
    os.makedirs(os.path.dirname(os.path.abspath(args.output)), exist_ok=True)
    with open(args.output, "w", encoding="utf-8") as handle:
        json.dump(summary, handle, ensure_ascii=False, indent=2)
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    runner.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
