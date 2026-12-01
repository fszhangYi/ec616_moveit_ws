#!/usr/bin/env python3
"""Headless OMPL plan for EC616 (R8).

Default joints/scene match arm-planner r5_demo; prefer --request JSON from
Arm Planner GUI (start / goal / obstacles) so MoveIt stays in sync.

Requires: ros2 launch ec616_moveit_config demo.launch.py  (move_group up)
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path
from typing import Any, List, Optional, Sequence, Tuple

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
    WorkspaceParameters,
)
from moveit_msgs.srv import ApplyPlanningScene, GetMotionPlan
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive
from sensor_msgs.msg import JointState


JOINTS = ["Joint1", "Joint2", "Joint3", "Joint4", "Joint5", "Joint6"]
# arm-planner config/examples/ec616/robot_ec616.yaml (fallback only)
R5_START = [2.28624, -2.12658, 1.66393, -1.65629, 1.30951, -0.11071]
R5_GOAL = [4.06453, -1.68556, 1.8265, -1.86809, 1.15855, -0.00759]
DEFAULT_OFFSET = [0.0, -1.5707963267948966, 0.0, -1.5707963267948966, 3.141592653589793, 0.0]
DEFAULT_SIGNS = [1.0, 1.0, 1.0, 1.0, 1.0, 1.0]


def _machine_to_urdf(
    q: Sequence[float],
    offsets: Sequence[float],
    signs: Sequence[float],
) -> List[float]:
    """Frontend / DH machine → RViz URDF: q_urdf = sign * (q_machine - offset)."""
    out: List[float] = []
    for i, qi in enumerate(q[:6]):
        off = float(offsets[i]) if i < len(offsets) else 0.0
        sign = float(signs[i]) if i < len(signs) else 1.0
        out.append(sign * (float(qi) - off))
    return out


def _urdf_to_machine(
    q: Sequence[float],
    offsets: Sequence[float],
    signs: Sequence[float],
) -> List[float]:
    """RViz URDF → frontend / DH machine: q_machine = sign * q_urdf + offset."""
    out: List[float] = []
    for i, qi in enumerate(q[:6]):
        off = float(offsets[i]) if i < len(offsets) else 0.0
        sign = float(signs[i]) if i < len(signs) else 1.0
        out.append(sign * float(qi) + off)
    return out


def _path_urdf_to_machine(
    path: Sequence[Sequence[float]],
    offsets: Sequence[float],
    signs: Sequence[float],
) -> List[List[float]]:
    return [_urdf_to_machine(row, offsets, signs) for row in path]


def _rpy_to_quat(rpy: Sequence[float]) -> Tuple[float, float, float, float]:
    """ROS RPY (fixed XYZ) → quaternion (x, y, z, w)."""
    roll = float(rpy[0]) if len(rpy) > 0 else 0.0
    pitch = float(rpy[1]) if len(rpy) > 1 else 0.0
    yaw = float(rpy[2]) if len(rpy) > 2 else 0.0
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    qw = cr * cp * cy + sr * sp * sy
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    return qx, qy, qz, qw


def _parse_vec(text: str) -> List[float]:
    parts = [p.strip() for p in (text or "").replace(";", ",").split(",") if p.strip()]
    return [float(x) for x in parts]


def _load_default_obstacles() -> list:
    share = Path(get_package_share_directory("ec616_moveit_config"))
    import yaml

    data = yaml.safe_load((share / "config" / "scene_ec616_obstacles.yaml").read_text())
    return data.get("obstacles") or []


def _load_request(path: str) -> dict:
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    return data if isinstance(data, dict) else {}


def _normalize_obstacles(raw: Any) -> list:
    out = []
    if not isinstance(raw, list):
        return out
    for i, o in enumerate(raw):
        if not isinstance(o, dict):
            continue
        if o.get("enabled") is False:
            continue
        oid = str(o.get("id") or f"obs_{i}")
        otype = str(o.get("type") or "box").lower()
        pose = o.get("pose") if isinstance(o.get("pose"), dict) else {}
        xyz = o.get("xyz") or pose.get("xyz") or [0, 0, 0]
        rpy = o.get("rpy") or pose.get("rpy") or [0, 0, 0]
        if otype == "sphere":
            r = float(o.get("radius") or 0.05)
            out.append(
                {
                    "id": oid,
                    "type": "box",
                    "xyz": list(xyz),
                    "rpy": list(rpy),
                    "size": [2.0 * r, 2.0 * r, 2.0 * r],
                }
            )
        elif otype in ("box", "cube", "aabb", ""):
            size = o.get("size") or [0.1, 0.1, 0.1]
            if not size:
                continue
            out.append(
                {
                    "id": oid,
                    "type": "box",
                    "xyz": list(xyz),
                    "rpy": list(rpy),
                    "size": list(size),
                }
            )
        else:
            # mesh / unsupported — skip (MoveIt script is AABB-only for now)
            continue
    return out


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
    qx, qy, qz, qw = _rpy_to_quat(rpy or [0, 0, 0])
    pose.orientation.x = qx
    pose.orientation.y = qy
    pose.orientation.z = qz
    pose.orientation.w = qw
    co.primitives.append(prim)
    co.primitive_poses.append(pose)
    co.operation = CollisionObject.ADD
    return co


def _remove_object(oid: str) -> CollisionObject:
    co = CollisionObject()
    co.id = oid
    co.header.frame_id = "world"
    co.operation = CollisionObject.REMOVE
    return co


def _robot_state(q: Sequence[float]) -> RobotState:
    rs = RobotState()
    js = JointState()
    js.name = list(JOINTS)
    js.position = [float(x) for x in q]
    rs.joint_state = js
    rs.is_diff = False
    return rs


def _goal_constraints(q: Sequence[float], tol: float = 0.01) -> Constraints:
    c = Constraints()
    t = abs(float(tol)) if tol is not None else 0.01
    for name, val in zip(JOINTS, q):
        jc = JointConstraint()
        jc.joint_name = name
        jc.position = float(val)
        jc.tolerance_above = t
        jc.tolerance_below = t
        jc.weight = 1.0
        c.joint_constraints.append(jc)
    return c


def _classify_error(error_code) -> str:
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
    return mapping.get(val, f"UNKNOWN({val})")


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

    def apply_scene(
        self,
        obstacles: list,
        clear_ids: Optional[Sequence[str]] = None,
        start: Optional[Sequence[float]] = None,
    ) -> bool:
        scene = PlanningScene()
        scene.is_diff = True
        if start is not None and len(start) >= 6:
            scene.robot_state = _robot_state(start)
        scene.world = PlanningSceneWorld()
        ids = list(clear_ids or [])
        for o in obstacles:
            oid = str(o.get("id") or "")
            if oid and oid not in ids:
                ids.append(oid)
        # Always attempt to clear the packaged demo walls so stale geometry does not linger
        for oid in ("table", "wall_a", "wall_b"):
            if oid not in ids:
                ids.append(oid)
        for oid in ids:
            scene.world.collision_objects.append(_remove_object(oid))
        for o in obstacles:
            scene.world.collision_objects.append(
                _box_object(o["id"], o["xyz"], o.get("rpy") or [0, 0, 0], o["size"])
            )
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
        *,
        motion_plan: Optional[dict] = None,
    ):
        mp = motion_plan if isinstance(motion_plan, dict) else {}
        req = GetMotionPlan.Request()
        mreq = MotionPlanRequest()
        mreq.group_name = str(mp.get("group_name") or "arm")
        attempts = int(mp.get("num_planning_attempts") or 4)
        mreq.num_planning_attempts = max(1, attempts)
        mreq.allowed_planning_time = float(
            mp.get("allowed_planning_time") if mp.get("allowed_planning_time") is not None else planning_time
        )
        mreq.max_velocity_scaling_factor = float(mp.get("max_velocity_scaling_factor") or 1.0)
        mreq.max_acceleration_scaling_factor = float(mp.get("max_acceleration_scaling_factor") or 1.0)
        mreq.planner_id = str(mp.get("planner_id") or planner_id)
        # workspace bounds
        ws = mp.get("workspace_parameters") if isinstance(mp.get("workspace_parameters"), dict) else None
        if ws:
            try:
                wp = WorkspaceParameters()
                mn = ws.get("min_corner") or {}
                mx = ws.get("max_corner") or {}
                wp.min_corner.x = float(mn.get("x", -1.5))
                wp.min_corner.y = float(mn.get("y", -1.5))
                wp.min_corner.z = float(mn.get("z", -0.2))
                wp.max_corner.x = float(mx.get("x", 1.5))
                wp.max_corner.y = float(mx.get("y", 1.5))
                wp.max_corner.z = float(mx.get("z", 1.8))
                mreq.workspace_parameters = wp
            except Exception:
                pass
        tol = float(mp.get("goal_joint_tolerance") or 0.01)
        mreq.start_state = _robot_state(start)
        mreq.goal_constraints.append(_goal_constraints(goal, tol=tol))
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
    parser = argparse.ArgumentParser(description="EC616 R8 plan (MoveIt/OMPL)")
    parser.add_argument("--planner", default="RRTConnectkConfigDefault")
    parser.add_argument("--planning-time", type=float, default=10.0)
    parser.add_argument("--out", type=str, default="")
    parser.add_argument("--skip-scene", action="store_true")
    parser.add_argument(
        "--request",
        type=str,
        default="",
        help="JSON from Arm Planner: {start,goal,obstacles}",
    )
    parser.add_argument("--start", type=str, default="", help="comma-separated rad")
    parser.add_argument("--goal", type=str, default="", help="comma-separated rad")
    args = parser.parse_args(argv)

    req_data: dict = {}
    if args.request:
        req_data = _load_request(args.request)

    start = R5_START
    goal = R5_GOAL
    if isinstance(req_data.get("start"), (list, tuple)) and len(req_data["start"]) >= 6:
        start = [float(x) for x in req_data["start"][:6]]
    if isinstance(req_data.get("goal"), (list, tuple)) and len(req_data["goal"]) >= 6:
        goal = [float(x) for x in req_data["goal"][:6]]
    if args.start:
        start = _parse_vec(args.start)[:6]
    if args.goal:
        goal = _parse_vec(args.goal)[:6]
    if len(start) != 6 or len(goal) != 6:
        print(
            json.dumps(
                {"ok": False, "reason": "INVALID_START_GOAL", "start": start, "goal": goal},
                indent=2,
            )
        )
        return 4

    mp_opts = req_data.get("motion_plan") if isinstance(req_data.get("motion_plan"), dict) else {}
    skip_scene_req = bool(args.skip_scene or req_data.get("skip_scene") or mp_opts.get("skip_scene"))
    if skip_scene_req:
        obstacles: list = []
        scene_source = "skipped"
    elif "obstacles" in req_data:
        obstacles = _normalize_obstacles(req_data.get("obstacles"))
        scene_source = "request"
    else:
        obstacles = _load_default_obstacles()
        scene_source = "package_yaml"

    rclpy.init()
    node = PlanR5Demo()
    try:
        if not node.wait_services(90.0):
            print(json.dumps({"ok": False, "reason": "SERVICE_UNAVAILABLE"}, indent=2))
            return 2

        viz = req_data.get("viz") if isinstance(req_data.get("viz"), dict) else {}
        offsets = (
            viz.get("joint_offset_rad")
            if isinstance(viz.get("joint_offset_rad"), list)
            else DEFAULT_OFFSET
        )
        signs = (
            viz.get("joint_signs") if isinstance(viz.get("joint_signs"), list) else DEFAULT_SIGNS
        )
        if len(offsets) < 6:
            offsets = list(DEFAULT_OFFSET)
        if len(signs) < 6:
            signs = list(DEFAULT_SIGNS)
        start_urdf = _machine_to_urdf(start, offsets, signs)
        goal_urdf = _machine_to_urdf(goal, offsets, signs)

        if not skip_scene_req:
            # Scene Robot + GetMotionPlan both use URDF q (same as RViz MotionPlanning).
            if not node.apply_scene(obstacles, start=start_urdf):
                print(json.dumps({"ok": False, "reason": "SCENE_APPLY_FAILED"}, indent=2))
                return 3

        # Drive RobotModel / joint bridge with URDF q (matches arm-planner canvas)
        try:
            from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

            qos = QoSProfile(
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
            js_pub = node.create_publisher(JointState, "/arm_planner/sync_joints", qos)
            js = JointState()
            js.name = list(JOINTS)
            js.position = [float(x) for x in start_urdf]
            for _ in range(3):
                js.header.stamp = node.get_clock().now().to_msg()
                js_pub.publish(js)
                rclpy.spin_once(node, timeout_sec=0.05)
                time.sleep(0.05)
        except Exception:
            pass

        time.sleep(0.5)
        # Plan in URDF space so DisplayTrajectory / path_latch match RViz Query overlays.
        # Prefer planner/time from motion_plan when present
        planner_id = str(mp_opts.get("planner_id") or args.planner)
        planning_time = float(
            mp_opts.get("allowed_planning_time")
            if mp_opts.get("allowed_planning_time") is not None
            else args.planning_time
        )
        result = node.plan(
            start_urdf,
            goal_urdf,
            planner_id,
            planning_time,
            motion_plan=mp_opts,
        )
        # Frontend path_fk / DH expect machine q — convert every waypoint back.
        path_urdf = result.get("path") if isinstance(result.get("path"), list) else []
        path_machine = _path_urdf_to_machine(path_urdf, offsets, signs)
        result["path"] = path_machine
        result["path_urdf"] = path_urdf
        result["q_space"] = "machine"
        result["start_q"] = list(start)
        result["goal_q"] = list(goal)
        result["start_q_urdf"] = list(start_urdf)
        result["goal_q_urdf"] = list(goal_urdf)
        result["viz"] = {
            "joint_offset_rad": list(offsets)[:6],
            "joint_signs": list(signs)[:6],
            "formula": "q_urdf=sign*(q_machine-offset); q_machine=sign*q_urdf+offset",
        }
        result["scene_obstacles"] = [o["id"] for o in obstacles]
        result["scene_source"] = scene_source
        result["note"] = (
            "MoveIt plans in URDF joint space; returned path is machine q for arm-planner. "
            "demo.launch prefers ec616_mirror_y.urdf (viz.mirror_y); "
            "obstacles stay in planning frame."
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
