#!/usr/bin/env python3
"""Headless OMPL plan for EC616 r5_demo_* joints + scene_ec616 AABB walls (R8 M2).

Requires: ros2 launch ec616_moveit_config demo.launch.py  (move_group up)

Exit 0 on success; non-zero with a classified reason otherwise.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path
from typing import List, Sequence, Tuple

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose
from moveit_msgs.msg import (
    CollisionObject,
    Constraints,
    JointConstraint,
    MotionPlanRequest,
    PlanningScene,
    PlanningSceneWorld,
    RobotState,
)
from moveit_msgs.srv import ApplyPlanningScene, GetMotionPlan
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive
from sensor_msgs.msg import JointState


JOINTS = ["Joint1", "Joint2", "Joint3", "Joint4", "Joint5", "Joint6"]
# arm-planner config/examples/ec616/robot_ec616.yaml
R5_START = [2.28624, -2.12658, 1.66393, -1.65629, 1.30951, -0.11071]
R5_GOAL = [4.06453, -1.68556, 1.8265, -1.86809, 1.15855, -0.00759]


def _load_obstacles() -> list:
    share = Path(get_package_share_directory("ec616_moveit_config"))
    import yaml

    data = yaml.safe_load((share / "config" / "scene_ec616_obstacles.yaml").read_text())
    return data.get("obstacles") or []


def _box_object(oid: str, xyz, rpy, size) -> CollisionObject:
    co = CollisionObject()
    co.id = oid
    co.header.frame_id = "world"
    prim = SolidPrimitive()
    prim.type = SolidPrimitive.BOX
    prim.dimensions = [float(size[0]), float(size[1]), float(size[2])]
    pose = Pose()
    pose.position.x = float(xyz[0])
    pose.position.y = float(xyz[1])
    pose.position.z = float(xyz[2])
    # scene YAML rpy are zeros; keep identity quaternion
    pose.orientation.w = 1.0
    co.primitives.append(prim)
    co.primitive_poses.append(pose)
    co.operation = CollisionObject.ADD
    return co


def _robot_state(q: Sequence[float]) -> RobotState:
    rs = RobotState()
    js = JointState()
    js.name = list(JOINTS)
    js.position = [float(x) for x in q]
    rs.joint_state = js
    rs.is_diff = False
    return rs


def _goal_constraints(q: Sequence[float]) -> Constraints:
    c = Constraints()
    for name, val in zip(JOINTS, q):
        jc = JointConstraint()
        jc.joint_name = name
        jc.position = float(val)
        jc.tolerance_above = 0.01
        jc.tolerance_below = 0.01
        jc.weight = 1.0
        c.joint_constraints.append(jc)
    return c


def _classify_error(error_code) -> str:
    # moveit_msgs/MoveItErrorCodes (Foxy values)
    val = int(error_code.val) if hasattr(error_code, "val") else int(error_code)
    mapping = {
        1: "SUCCESS",
        99999: "FAILURE",
        -1: "PLANNING_FAILED",
        -2: "INVALID_MOTION_PLAN",
        -3: "MOTION_PLAN_INVALIDATED_BY_ENVIRONMENT_CHANGE",
        -4: "CONTROL_FAILED",
        -5: "UNABLE_TO_AQUIRE_SENSOR_DATA",
        -6: "TIMED_OUT",
        -7: "PREEMPTED",
        -10: "START_STATE_IN_COLLISION",
        -11: "START_STATE_VIOLATES_PATH_CONSTRAINTS",
        -12: "GOAL_IN_COLLISION",
        -13: "GOAL_VIOLATES_PATH_CONSTRAINTS",
        -14: "GOAL_CONSTRAINTS_VIOLATED",
        -15: "INVALID_GROUP_NAME",
        -16: "INVALID_GOAL_CONSTRAINTS",
        -17: "INVALID_ROBOT_STATE",
        -18: "INVALID_LINK_NAME",
        -19: "INVALID_OBJECT_NAME",
        -21: "FRAME_TRANSFORM_FAILURE",
        -22: "COLLISION_CHECKING_UNAVAILABLE",
        -23: "ROBOT_STATE_STALE",
        -24: "SENSOR_INFO_STALE",
        -25: "COMMUNICATION_FAILURE",
        -31: "NO_IK_SOLUTION",
    }
    name = mapping.get(val, f"UNKNOWN({val})")
    return f"{name}({val})" if val not in mapping else name


def _ee_aabb_hit(path: List[List[float]], obstacles: list) -> Tuple[bool, str]:
    """Very coarse EE proxy: treat Link6 as point at approximate FK not available —
    skip FK here; rely on MoveIt collision. Kept for optional post-check hooks.
    """
    return False, ""


class PlanR5Demo(Node):
    def __init__(self):
        super().__init__("ec616_plan_r5_demo")
        self._apply = self.create_client(ApplyPlanningScene, "/apply_planning_scene")
        self._plan = self.create_client(GetMotionPlan, "/plan_kinematic_path")

    def wait_services(self, timeout_s: float = 60.0) -> bool:
        t0 = time.time()
        while time.time() - t0 < timeout_s:
            a = self._apply.wait_for_service(timeout_sec=1.0)
            p = self._plan.wait_for_service(timeout_sec=1.0)
            if a and p:
                return True
            self.get_logger().info("waiting for apply_planning_scene / plan_kinematic_path …")
        return False

    def apply_scene(self, obstacles: list) -> bool:
        scene = PlanningScene()
        scene.is_diff = True
        scene.world = PlanningSceneWorld()
        for o in obstacles:
            scene.world.collision_objects.append(
                _box_object(o["id"], o["xyz"], o.get("rpy") or [0, 0, 0], o["size"])
            )
        # Also clear ACM self-collision already handled in SRDF
        req = ApplyPlanningScene.Request()
        req.scene = scene
        fut = self._apply.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=30.0)
        if not fut.done():
            self.get_logger().error("ApplyPlanningScene timed out")
            return False
        resp = fut.result()
        ok = bool(resp.success) if resp is not None else False
        self.get_logger().info(f"ApplyPlanningScene success={ok} objects={len(obstacles)}")
        return ok

    def plan(
        self,
        start: Sequence[float],
        goal: Sequence[float],
        planner_id: str,
        planning_time: float,
    ):
        req = GetMotionPlan.Request()
        mreq = MotionPlanRequest()
        mreq.group_name = "arm"
        mreq.num_planning_attempts = 4
        mreq.allowed_planning_time = float(planning_time)
        mreq.max_velocity_scaling_factor = 1.0
        mreq.max_acceleration_scaling_factor = 1.0
        mreq.planner_id = planner_id
        mreq.start_state = _robot_state(start)
        mreq.goal_constraints.append(_goal_constraints(goal))
        req.motion_plan_request = mreq

        t0 = time.time()
        fut = self._plan.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=planning_time + 30.0)
        elapsed = time.time() - t0
        if not fut.done():
            return {
                "ok": False,
                "reason": "TIMED_OUT",
                "detail": "GetMotionPlan future timeout",
                "elapsed_s": elapsed,
            }
        resp = fut.result()
        if resp is None:
            return {"ok": False, "reason": "FAILURE", "detail": "null response", "elapsed_s": elapsed}

        err = _classify_error(resp.motion_plan_response.error_code)
        traj = resp.motion_plan_response.trajectory
        pts = []
        if traj and traj.joint_trajectory and traj.joint_trajectory.points:
            names = list(traj.joint_trajectory.joint_names)
            idx = [names.index(j) for j in JOINTS]
            for p in traj.joint_trajectory.points:
                pts.append([float(p.positions[i]) for i in idx])
        return {
            "ok": err == "SUCCESS",
            "reason": err,
            "elapsed_s": elapsed,
            "planning_time_s": float(resp.motion_plan_response.planning_time),
            "waypoints": len(pts),
            "path": pts,
            "planner_id": planner_id,
            "start_q": list(start),
            "goal_q": list(goal),
        }


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="EC616 R8 plan_r5_demo (MoveIt/OMPL)")
    parser.add_argument("--planner", default="RRTConnectkConfigDefault")
    parser.add_argument("--planning-time", type=float, default=10.0)
    parser.add_argument("--out", type=str, default="")
    parser.add_argument("--skip-scene", action="store_true")
    args = parser.parse_args(argv)

    rclpy.init()
    node = PlanR5Demo()
    try:
        if not node.wait_services(90.0):
            print(json.dumps({"ok": False, "reason": "SERVICE_UNAVAILABLE"}, indent=2))
            return 2

        obstacles = [] if args.skip_scene else _load_obstacles()
        if obstacles and not node.apply_scene(obstacles):
            print(json.dumps({"ok": False, "reason": "SCENE_APPLY_FAILED"}, indent=2))
            return 3

        # let scene settle
        time.sleep(0.5)
        result = node.plan(R5_START, R5_GOAL, args.planner, args.planning_time)
        result["scene_obstacles"] = [o["id"] for o in obstacles]
        result["note"] = (
            "MoveIt/RViz does not apply arm-planner viz.mirror_y; "
            "compare joint q / collision only."
        )

        text = json.dumps(result, indent=2)
        print(text)
        if args.out:
            Path(args.out).write_text(text + "\n", encoding="utf-8")
        return 0 if result.get("ok") else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
