#!/usr/bin/env python3
"""Latch the latest MoveIt/RViz DisplayTrajectory for Arm Planner pull_path.

Subscribes to /display_planned_path (volatile) and writes
  /tmp/ec616_last_display_path.json
so the frontend can sync RViz Plan results after the message is gone.
"""
from __future__ import annotations

import json
import time
from pathlib import Path
from typing import Any, List, Optional

import rclpy
from moveit_msgs.msg import DisplayTrajectory
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy


OUT_PATH = Path("/tmp/ec616_last_display_path.json")


def _traj_to_path(msg: DisplayTrajectory) -> List[List[float]]:
    path: List[List[float]] = []
    for rt in msg.trajectory or []:
        jt = rt.joint_trajectory
        names = list(jt.joint_names or [])
        for pt in jt.points or []:
            pos = [float(x) for x in (pt.positions or [])]
            if not pos:
                continue
            # Keep joint order as published; Arm Planner FK uses Joint1..Joint6 names.
            if names and len(names) == len(pos):
                # Reorder to Joint1..Joint6 when possible
                order = ["Joint1", "Joint2", "Joint3", "Joint4", "Joint5", "Joint6"]
                if all(n in names for n in order):
                    pos = [pos[names.index(n)] for n in order]
            if len(pos) >= 6:
                path.append(pos[:6])
    return path


class Ec616PathLatch(Node):
    def __init__(self) -> None:
        super().__init__("ec616_path_latch")
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.create_subscription(DisplayTrajectory, "/display_planned_path", self._on_path, qos)
        self.get_logger().info(f"latching /display_planned_path → {OUT_PATH}")

    def _on_path(self, msg: DisplayTrajectory) -> None:
        path = _traj_to_path(msg)
        if not path:
            self.get_logger().warn("DisplayTrajectory had no joint points; ignore")
            return
        payload: dict[str, Any] = {
            "ok": True,
            "source": "display_planned_path",
            # MoveIt/RViz JointTrajectory is always URDF joint space.
            # Arm Planner pull_path converts to machine via offset/sign before path_fk.
            "q_space": "urdf",
            "t": time.time(),
            "n_waypoints": len(path),
            "path": path,
            "model_id": (msg.trajectory[0].joint_trajectory.header.frame_id if msg.trajectory else ""),
        }
        OUT_PATH.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
        self.get_logger().info(f"latched planned path n={len(path)} → {OUT_PATH}")


def main(argv: Optional[list] = None) -> None:
    rclpy.init(args=argv)
    node = Ec616PathLatch()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
