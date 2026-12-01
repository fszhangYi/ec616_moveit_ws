#!/usr/bin/env python3
"""Push Arm Planner start/goal/scene into a running MoveIt + RViz stack.

- ApplyPlanningScene: obstacles + robot_state=start (Scene Robot)
- /arm_planner/sync_joints + sync_goal_joints: latched by ec616_joint_state_bridge,
  which persistently republishes Start/Goal RobotState overlays for RViz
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
    ObjectColor,
    PlanningScene,
    PlanningSceneWorld,
    RobotState,
)
from moveit_msgs.srv import ApplyPlanningScene
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import ColorRGBA


JOINTS = ["Joint1", "Joint2", "Joint3", "Joint4", "Joint5", "Joint6"]
# Machine-space teach start (elite_ec616 start_q); converted to URDF before publish.
HOME = [
    3.11804816198,
    -2.044827751637,
    2.061949431599,
    -1.47262155637,
    1.569749129244,
    -0.047088983219,
]
# elite_ec616 defaults (same as robot_ec616.yaml viz.*)
DEFAULT_OFFSET = [0.0, -1.5707963267948966, 0.0, -1.5707963267948966, 3.141592653589793, 0.0]
DEFAULT_SIGNS = [1.0, 1.0, 1.0, 1.0, 1.0, 1.0]


def _machine_to_urdf(
    q: Sequence[float],
    offsets: Sequence[float],
    signs: Sequence[float],
) -> List[float]:
    """Match arm-planner viz3d: q_urdf = sign * (q_machine - offset)."""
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
    """Inverse: q_machine = sign * q_urdf + offset (RViz → frontend)."""
    out: List[float] = []
    for i, qi in enumerate(q[:6]):
        off = float(offsets[i]) if i < len(offsets) else 0.0
        sign = float(signs[i]) if i < len(signs) else 1.0
        out.append(sign * float(qi) + off)
    return out


def _rpy_to_quat(rpy: Sequence[float]) -> Tuple[float, float, float, float]:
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


def _load_request(path: str) -> dict:
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    return data if isinstance(data, dict) else {}


def _load_default_obstacles() -> list:
    share = Path(get_package_share_directory("ec616_moveit_config"))
    import yaml

    data = yaml.safe_load((share / "config" / "scene_ec616_obstacles.yaml").read_text())
    return data.get("obstacles") or []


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
        # mesh skipped — MoveIt sync is AABB/sphere for now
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


def _object_color(oid: str, rgba: Sequence[float]) -> ObjectColor:
    c = ObjectColor()
    c.id = oid
    c.color = ColorRGBA(
        r=float(rgba[0]),
        g=float(rgba[1]),
        b=float(rgba[2]),
        a=float(rgba[3]) if len(rgba) > 3 else 0.9,
    )
    return c


class SyncFromPlanner(Node):
    def __init__(self) -> None:
        super().__init__("ec616_sync_from_planner")
        self._apply = self.create_client(ApplyPlanningScene, "/apply_planning_scene")
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        # Joint bridge (persistent) latches these and republishes RobotState overlays.
        self._js_pub = self.create_publisher(JointState, "/arm_planner/sync_joints", qos)
        self._goal_js_pub = self.create_publisher(
            JointState, "/arm_planner/sync_goal_joints", qos
        )
        # Extra push so RViz Scene Geometry refreshes even if a monitored diff was missed.
        self._scene_pub = self.create_publisher(PlanningScene, "/planning_scene", 10)

    def wait_services(self, timeout_s: float = 60.0) -> bool:
        t0 = time.time()
        while time.time() - t0 < timeout_s:
            if self._apply.wait_for_service(timeout_sec=1.0):
                return True
            self.get_logger().info("waiting for /apply_planning_scene …")
        return False

    def _build_scene(self, obstacles: list, start: Sequence[float]) -> PlanningScene:
        scene = PlanningScene()
        scene.is_diff = True
        scene.robot_state = _robot_state(start)
        scene.world = PlanningSceneWorld()
        ids = []
        for o in obstacles:
            oid = str(o.get("id") or "")
            if oid and oid not in ids:
                ids.append(oid)
        for oid in ("table", "wall_a", "wall_b"):
            if oid not in ids:
                ids.append(oid)
        for oid in ids:
            scene.world.collision_objects.append(_remove_object(oid))
        palette = {
            "table": (0.55, 0.45, 0.25, 0.85),
            "wall_a": (0.2, 0.75, 0.35, 0.9),
            "wall_b": (0.2, 0.75, 0.35, 0.9),
        }
        for i, o in enumerate(obstacles):
            scene.world.collision_objects.append(
                _box_object(o["id"], o["xyz"], o.get("rpy") or [0, 0, 0], o["size"])
            )
            rgba = palette.get(str(o["id"]), (0.15, 0.85, 0.55, 0.9))
            if str(o["id"]) not in palette:
                # Distinct-ish greens for extra obstacles
                rgba = (0.15, 0.55 + 0.05 * (i % 5), 0.75, 0.9)
            scene.object_colors.append(_object_color(str(o["id"]), rgba))
        return scene

    def apply_scene(self, obstacles: list, start: Sequence[float]) -> bool:
        scene = self._build_scene(obstacles, start)
        req = ApplyPlanningScene.Request()
        req.scene = scene
        fut = self._apply.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=30.0)
        if not fut.done():
            self.get_logger().error("ApplyPlanningScene timed out")
            return False
        resp = fut.result()
        ok = bool(resp.success) if resp is not None else False
        # Also publish to /planning_scene (RViz MotionPlanning listens via monitor).
        for _ in range(5):
            self._scene_pub.publish(scene)
            rclpy.spin_once(self, timeout_sec=0.05)
            time.sleep(0.05)
        self.get_logger().info(
            f"ApplyPlanningScene success={ok} objects={len(obstacles)} start_synced=1"
        )
        return ok

    def _publish_joint_latch(self, pub, q: Sequence[float]) -> None:
        msg = JointState()
        msg.name = list(JOINTS)
        msg.position = [float(x) for x in q]
        # Republish so the persistent bridge (TRANSIENT_LOCAL sub) definitely catches it.
        for _ in range(20):
            msg.header.stamp = self.get_clock().now().to_msg()
            pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.05)
            time.sleep(0.05)

    def publish_start_joints(self, q: Sequence[float]) -> None:
        self._publish_joint_latch(self._js_pub, q)

    def publish_goal_joints(self, q: Sequence[float]) -> None:
        self._publish_joint_latch(self._goal_js_pub, q)


def main(argv: Optional[list] = None) -> int:
    parser = argparse.ArgumentParser(description="Sync Arm Planner → MoveIt/RViz")
    parser.add_argument("--request", type=str, default="/tmp/ec616_r8_request.json")
    parser.add_argument("--skip-scene", action="store_true")
    args = parser.parse_args(argv)

    req = _load_request(args.request) if Path(args.request).is_file() else {}
    start = list(HOME)
    goal = list(HOME)
    if isinstance(req.get("start"), (list, tuple)) and len(req["start"]) >= 6:
        start = [float(x) for x in req["start"][:6]]
    if isinstance(req.get("goal"), (list, tuple)) and len(req["goal"]) >= 6:
        goal = [float(x) for x in req["goal"][:6]]

    viz = req.get("viz") if isinstance(req.get("viz"), dict) else {}
    offsets = viz.get("joint_offset_rad") if isinstance(viz.get("joint_offset_rad"), list) else DEFAULT_OFFSET
    signs = viz.get("joint_signs") if isinstance(viz.get("joint_signs"), list) else DEFAULT_SIGNS
    if len(offsets) < 6:
        offsets = list(DEFAULT_OFFSET)
    if len(signs) < 6:
        signs = list(DEFAULT_SIGNS)
    mirror_y = bool(viz.get("mirror_y", True))
    # RViz/URDF display space (matches arm-planner Three.js paintUrdfJoints)
    start_urdf = _machine_to_urdf(start, offsets, signs)
    goal_urdf = _machine_to_urdf(goal, offsets, signs)

    if args.skip_scene:
        obstacles: list = []
        scene_source = "skipped"
    elif "obstacles" in req:
        obstacles = _normalize_obstacles(req.get("obstacles"))
        scene_source = "request"
    else:
        obstacles = _load_default_obstacles()
        scene_source = "package_yaml"

    rclpy.init()
    node = SyncFromPlanner()
    try:
        if not node.wait_services(60.0):
            print(json.dumps({"ok": False, "reason": "SERVICE_UNAVAILABLE"}, indent=2))
            return 2
        scene_ok = True
        if not args.skip_scene:
            # Scene Robot uses URDF q so pose matches frontend canvas / RobotModel
            scene_ok = node.apply_scene(obstacles, start_urdf)
            if not scene_ok:
                print(json.dumps({"ok": False, "reason": "SCENE_APPLY_FAILED"}, indent=2))
                return 3
        node.publish_start_joints(start_urdf)
        node.publish_goal_joints(goal_urdf)
        out = {
            "ok": True,
            "action": "sync",
            "start_q": start,
            "goal_q": goal,
            "start_q_urdf": start_urdf,
            "goal_q_urdf": goal_urdf,
            "viz": {
                "joint_offset_rad": list(offsets)[:6],
                "joint_signs": list(signs)[:6],
                "mirror_y": mirror_y,
                "note": (
                    "Frontend→RViz: q_urdf=sign*(q_machine-offset). "
                    "RViz→Frontend (pull_path): q_machine=sign*q_urdf+offset. "
                    "Start/Goal overlays are kept alive by ec616_joint_state_bridge "
                    "(not SRDF r5_start/r5_goal dropdown entries)."
                ),
            },
            "scene_obstacles": [o["id"] for o in obstacles],
            "scene_source": scene_source,
            "published": {
                "sync_joints": "/arm_planner/sync_joints",
                "sync_goal_joints": "/arm_planner/sync_goal_joints",
                "start_robot_state": "/arm_planner/start_robot_state",
                "goal_robot_state": "/arm_planner/goal_robot_state",
                "planning_scene": "/planning_scene",
            },
        }
        print(json.dumps(out, indent=2))
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
