#!/usr/bin/env python3
"""Fake FollowJointTrajectory action for MoveIt Execute (no real robot / no URDF change).

MoveIt SimpleControllerManager sends goals to:
  /fake_arm_controller/follow_joint_trajectory

This node interpolates the trajectory in time and publishes JointState to
/arm_planner/sync_joints so ec616_joint_state_bridge drives /joint_states + RViz.
"""
from __future__ import annotations

import threading
import time
from typing import List, Optional

import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint


JOINTS = ["Joint1", "Joint2", "Joint3", "Joint4", "Joint5", "Joint6"]


def _sec(dur) -> float:
    return float(dur.sec) + float(dur.nanosec) * 1e-9


def _lerp(a: List[float], b: List[float], t: float) -> List[float]:
    t = 0.0 if t < 0.0 else 1.0 if t > 1.0 else t
    return [ai + (bi - ai) * t for ai, bi in zip(a, b)]


class Ec616FakeTrajController(Node):
    def __init__(self) -> None:
        super().__init__("ec616_fake_traj_controller")
        self._lock = threading.Lock()
        self._busy = False
        self._cb = ReentrantCallbackGroup()
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._js_pub = self.create_publisher(JointState, "/arm_planner/sync_joints", qos)
        self._server = ActionServer(
            self,
            FollowJointTrajectory,
            "/fake_arm_controller/follow_joint_trajectory",
            execute_callback=self._execute,
            goal_callback=self._goal_cb,
            cancel_callback=self._cancel_cb,
            callback_group=self._cb,
        )
        self.get_logger().info(
            "fake FollowJointTrajectory ready at /fake_arm_controller/follow_joint_trajectory"
        )

    def _goal_cb(self, _goal_request):
        with self._lock:
            if self._busy:
                self.get_logger().warn("reject goal: already executing")
                return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _cancel_cb(self, _goal_handle):
        return CancelResponse.ACCEPT

    def _publish_q(self, names: List[str], q: List[float]) -> None:
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(names)
        msg.position = [float(x) for x in q]
        self._js_pub.publish(msg)

    def _execute(self, goal_handle):
        with self._lock:
            self._busy = True
        result = FollowJointTrajectory.Result()
        try:
            traj = goal_handle.request.trajectory
            names = list(traj.joint_names) or list(JOINTS)
            points: List[JointTrajectoryPoint] = list(traj.points or [])
            if not points:
                result.error_code = FollowJointTrajectory.Result.INVALID_GOAL
                result.error_string = "empty trajectory"
                goal_handle.abort()
                return result

            # Ensure times are monotonic; if all zero, synthesize 0.05s steps.
            times = [_sec(p.time_from_start) for p in points]
            if all(t <= 0.0 for t in times):
                times = [0.05 * i for i in range(len(points))]
            positions = [[float(x) for x in (p.positions or [])] for p in points]
            for i, pos in enumerate(positions):
                if len(pos) < len(names):
                    result.error_code = FollowJointTrajectory.Result.INVALID_GOAL
                    result.error_string = f"point {i} position size mismatch"
                    goal_handle.abort()
                    return result

            t0 = time.time()
            t_end = times[-1]
            rate_hz = 50.0
            dt = 1.0 / rate_hz
            idx = 0
            while True:
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
                    result.error_string = "canceled"
                    return result

                elapsed = time.time() - t0
                if elapsed >= t_end:
                    self._publish_q(names, positions[-1])
                    break

                while idx + 1 < len(times) and times[idx + 1] <= elapsed:
                    idx += 1
                if idx + 1 < len(times):
                    t_a, t_b = times[idx], times[idx + 1]
                    alpha = 0.0 if t_b <= t_a else (elapsed - t_a) / (t_b - t_a)
                    q = _lerp(positions[idx], positions[idx + 1], alpha)
                else:
                    q = positions[idx]
                self._publish_q(names, q)

                feedback = FollowJointTrajectory.Feedback()
                feedback.header.stamp = self.get_clock().now().to_msg()
                feedback.joint_names = names
                feedback.desired.positions = q
                feedback.actual.positions = q
                goal_handle.publish_feedback(feedback)
                time.sleep(dt)

            goal_handle.succeed()
            result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
            result.error_string = ""
            self.get_logger().info(
                f"executed trajectory points={len(points)} duration={t_end:.2f}s"
            )
            return result
        finally:
            with self._lock:
                self._busy = False


def main(argv: Optional[list] = None) -> None:
    rclpy.init(args=argv)
    node = Ec616FakeTrajController()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
