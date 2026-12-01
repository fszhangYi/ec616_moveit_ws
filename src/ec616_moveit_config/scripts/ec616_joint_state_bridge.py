#!/usr/bin/env python3
"""Persistently publish /joint_states + Start/Goal RobotState for RViz.

Arm Planner sync is a oneshot process: TRANSIENT_LOCAL DisplayRobotState dies
when that process exits, so RViz Start/Goal overlays go blank. This bridge
stays alive with move_group and keeps republishing the last synced poses.

Inputs (TRANSIENT_LOCAL JointState, URDF-space q):
  /arm_planner/sync_joints       → RobotModel + StartRobotState
  /arm_planner/sync_goal_joints  → GoalRobotState
"""
from __future__ import annotations

import threading
from typing import List, Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from moveit_msgs.msg import DisplayRobotState, ObjectColor, RobotState
from sensor_msgs.msg import JointState
from std_msgs.msg import ColorRGBA


JOINTS = ["Joint1", "Joint2", "Joint3", "Joint4", "Joint5", "Joint6"]
# elite_ec616 start_q / goal_q (machine) → URDF via q_urdf = q_machine - offset
DEFAULT_START = [
    3.11804816198,
    -0.47403142484210337,  # -2.0448 - (-π/2)
    2.061949431599,
    0.09817477042489653,  # -1.4726 - (-π/2)
    -1.571843524345793,  # 1.5697 - π
    -0.047088983219,
]
DEFAULT_GOAL = [
    3.178000221786,
    -0.6097133208921033,
    1.852195762094,
    0.053773594253896606,
    -1.6884664249647932,
    -0.209177710852,
]


def _extract_q(msg: JointState, fallback: List[float]) -> List[float]:
    q = list(fallback)
    if msg.name and msg.position:
        for name, pos in zip(msg.name, msg.position):
            if name in JOINTS:
                q[JOINTS.index(name)] = float(pos)
    elif msg.position and len(msg.position) >= 6:
        q = [float(x) for x in msg.position[:6]]
    return q


def _robot_state(q: List[float]) -> RobotState:
    rs = RobotState()
    js = JointState()
    js.name = list(JOINTS)
    js.position = [float(x) for x in q]
    rs.joint_state = js
    rs.is_diff = False
    return rs


class Ec616JointStateBridge(Node):
    def __init__(self) -> None:
        super().__init__("ec616_joint_state_bridge")
        self._lock = threading.Lock()
        self._q_start: List[float] = list(DEFAULT_START)
        self._q_goal: List[float] = list(DEFAULT_GOAL)

        self._js_pub = self.create_publisher(JointState, "/joint_states", 10)
        # Volatile is fine: we republish every tick while RViz is up.
        self._start_pub = self.create_publisher(
            DisplayRobotState, "/arm_planner/start_robot_state", 10
        )
        self._goal_pub = self.create_publisher(
            DisplayRobotState, "/arm_planner/goal_robot_state", 10
        )

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            JointState, "/arm_planner/sync_joints", self._on_sync_start, qos
        )
        self.create_subscription(
            JointState, "/arm_planner/sync_goal_joints", self._on_sync_goal, qos
        )

        rate = float(self.declare_parameter("rate", 30.0).value)
        period = 1.0 / max(rate, 1.0)
        self.create_timer(period, self._tick)
        self.get_logger().info(
            "ec616_joint_state_bridge ready "
            "(sync_joints + sync_goal_joints → persistent RobotState)"
        )

    def _on_sync_start(self, msg: JointState) -> None:
        with self._lock:
            self._q_start = _extract_q(msg, self._q_start)
            q = list(self._q_start)
        self.get_logger().info(f"synced START from Arm Planner: {q}")

    def _on_sync_goal(self, msg: JointState) -> None:
        with self._lock:
            self._q_goal = _extract_q(msg, self._q_goal)
            q = list(self._q_goal)
        self.get_logger().info(f"synced GOAL from Arm Planner: {q}")

    def _tick(self) -> None:
        with self._lock:
            q_s = list(self._q_start)
            q_g = list(self._q_goal)
        stamp = self.get_clock().now().to_msg()

        js = JointState()
        js.header.stamp = stamp
        js.name = list(JOINTS)
        js.position = q_s
        self._js_pub.publish(js)

        start = DisplayRobotState()
        start.state = _robot_state(q_s)
        sc = ObjectColor()
        sc.id = "start_hint"
        sc.color = ColorRGBA(r=0.1, g=0.9, b=0.25, a=0.55)
        start.highlight_links.append(sc)
        self._start_pub.publish(start)

        goal = DisplayRobotState()
        goal.state = _robot_state(q_g)
        gc = ObjectColor()
        gc.id = "goal_hint"
        gc.color = ColorRGBA(r=0.2, g=0.55, b=1.0, a=0.55)
        goal.highlight_links.append(gc)
        self._goal_pub.publish(goal)


def main(argv: Optional[list] = None) -> None:
    rclpy.init(args=argv)
    node = Ec616JointStateBridge()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
