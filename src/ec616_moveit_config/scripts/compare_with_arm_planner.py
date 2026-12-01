#!/usr/bin/env python3
"""Compare Arm Planner bi_rrt (:7050) vs MoveIt OMPL on the same start/goal/scene (R8).

Prereq:
  - Arm Planner: http://127.0.0.1:7050
  - ros2 launch ec616_moveit_config demo.launch.py

Prefer --request JSON from Arm Planner GUI so both sides share start/goal/obstacles.
"""
from __future__ import annotations

import argparse
import json
import subprocess
import sys
import time
import urllib.error
import urllib.request
from pathlib import Path


R5_START = [2.28624, -2.12658, 1.66393, -1.65629, 1.30951, -0.11071]
R5_GOAL = [4.06453, -1.68556, 1.8265, -1.86809, 1.15855, -0.00759]


def _http_json(method: str, url: str, body=None, timeout=120.0):
    data = None
    headers = {}
    if body is not None:
        data = json.dumps(body).encode("utf-8")
        headers["Content-Type"] = "application/json"
    req = urllib.request.Request(url, data=data, headers=headers, method=method)
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        raw = resp.read().decode("utf-8")
        return json.loads(raw) if raw else {}


def _load_request(path: str) -> dict:
    if not path:
        return {}
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    return data if isinstance(data, dict) else {}


def _path_rows(raw) -> list:
    """Normalize plan path rows: [[q...]] or [{q:[...]}] → list[list[float]]."""
    out = []
    if not isinstance(raw, list):
        return out
    for row in raw:
        if isinstance(row, (list, tuple)) and row:
            try:
                out.append([float(x) for x in row])
            except Exception:
                continue
        elif isinstance(row, dict):
            q = row.get("q")
            if isinstance(q, (list, tuple)) and q:
                try:
                    out.append([float(x) for x in q])
                except Exception:
                    continue
    return out


def _q_close(a, b, tol: float = 0.08) -> bool:
    if not isinstance(a, (list, tuple)) or not isinstance(b, (list, tuple)):
        return False
    if len(a) < 6 or len(b) < 6:
        return False
    return all(abs(float(a[i]) - float(b[i])) <= tol for i in range(6))


def plan_arm_planner(base: str, start, goal, obstacles=None, sync_scene: bool = True) -> dict:
    """Prefer GUI last plan for compare — never overwrite user's local path with a fresh bi_rrt."""
    t0 = time.time()
    try:
        _http_json("POST", f"{base}/api/runtime/load-profile", {"id": "elite_ec616"})
    except Exception:
        try:
            _http_json("POST", f"{base}/api/runtime/load-ec616", {})
        except Exception as e:
            return {"ok": False, "reason": f"load_profile_failed: {e}", "elapsed_s": time.time() - t0}

    # Prefer the path already on the Arm Planner canvas / last result.
    try:
        last = _http_json("GET", f"{base}/api/plan/last", timeout=20.0)
        last_path = _path_rows(last.get("path") if isinstance(last, dict) else None)
        last_start = None
        last_goal = None
        if isinstance(last, dict):
            s = last.get("start")
            g = last.get("goal")
            if isinstance(s, dict) and isinstance(s.get("q"), (list, tuple)):
                last_start = list(s["q"])
            elif isinstance(s, (list, tuple)):
                last_start = list(s)
            if isinstance(g, dict) and isinstance(g.get("q"), (list, tuple)):
                last_goal = list(g["q"])
            elif isinstance(g, (list, tuple)):
                last_goal = list(g)
        if len(last_path) >= 2 and (
            (last_start is None and last_goal is None)
            or (
                _q_close(last_start or start, start)
                and _q_close(last_goal or goal, goal)
            )
        ):
            return {
                "ok": True,
                "reason": "FROM_LAST_PLAN",
                "elapsed_s": time.time() - t0,
                "waypoints": len(last_path),
                "path": last_path,
                "source": "plan/last",
                "note": "reused GUI last plan (no /api/plan/run — keeps local path)",
            }
    except Exception:
        pass

    # Fallback only when GUI has no usable last path (still avoid clobbering if possible).
    if sync_scene and obstacles is None:
        try:
            _http_json("POST", f"{base}/api/scene/reload-builtin?persist=true", {})
        except Exception:
            pass

    body = {
        "start": list(start),
        "goal": list(goal),
        "params": {
            "algorithm": "bi_rrt",
            "seed": 7,
            "extra": {"path_optimize": False, "traj_optimize": False},
        },
        "store": False,
    }
    try:
        out = _http_json("POST", f"{base}/api/plan/run", body, timeout=180.0)
    except Exception as e:
        return {"ok": False, "reason": f"plan_run_failed: {e}", "elapsed_s": time.time() - t0}

    elapsed = time.time() - t0
    result = out.get("result") if isinstance(out.get("result"), dict) else out
    clean_path = _path_rows(result.get("path") if isinstance(result, dict) else None)
    ok = bool(
        (result.get("ok", result.get("success", False)) if isinstance(result, dict) else False)
        and len(clean_path) >= 2
    )
    return {
        "ok": ok,
        "reason": (
            (result.get("message") if isinstance(result, dict) else None)
            or (result.get("error") if isinstance(result, dict) else None)
            or out.get("detail")
            or ("SUCCESS" if ok else "PLANNING_FAILED")
        ),
        "elapsed_s": elapsed,
        "waypoints": len(clean_path),
        "path": clean_path,
        "source": "plan/run",
        "raw_keys": sorted(list(out.keys()))[:20],
    }


def plan_moveit(out_path: Path, planner: str, planning_time: float, request_path: str = "") -> dict:
    script = Path(__file__).resolve().with_name("plan_r5_demo.py")
    cmd = [
        sys.executable,
        str(script),
        "--planner",
        planner,
        "--planning-time",
        str(planning_time),
        "--out",
        str(out_path),
    ]
    if request_path:
        cmd.extend(["--request", request_path])
    proc = subprocess.run(cmd, capture_output=True, text=True)
    data = {}
    if out_path.is_file():
        try:
            data = json.loads(out_path.read_text(encoding="utf-8"))
        except Exception:
            data = {}
    if not data and proc.stdout.strip():
        try:
            data = json.loads(proc.stdout.strip().split("\n\n")[-1])
        except Exception:
            data = {"ok": False, "reason": "PARSE_STDOUT", "stdout": proc.stdout[-2000:]}
    data["returncode"] = proc.returncode
    if proc.returncode != 0 and not data.get("ok"):
        data.setdefault("stderr_tail", (proc.stderr or "")[-1500:])
    return data


def main(argv=None) -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--planner-base", default="http://127.0.0.1:7050")
    parser.add_argument("--planner", default="RRTConnectkConfigDefault")
    parser.add_argument("--planning-time", type=float, default=10.0)
    parser.add_argument(
        "--out",
        default=str(Path.home() / "ec616_r8_compare.json"),
    )
    parser.add_argument(
        "--request",
        default="",
        help="JSON {start,goal,obstacles} from Arm Planner",
    )
    args = parser.parse_args(argv)

    req = _load_request(args.request)
    start = R5_START
    goal = R5_GOAL
    obstacles = None
    if isinstance(req.get("start"), (list, tuple)) and len(req["start"]) >= 6:
        start = [float(x) for x in req["start"][:6]]
    if isinstance(req.get("goal"), (list, tuple)) and len(req["goal"]) >= 6:
        goal = [float(x) for x in req["goal"][:6]]
    if "obstacles" in req:
        obstacles = req.get("obstacles") if isinstance(req.get("obstacles"), list) else []

    moveit_tmp = Path(args.out).with_suffix(".moveit.json")
    # MoveIt first with the request file (does not mutate planner scene before arm plan
    # if compare writes scene — arm plan uses same obstacles via PUT when provided).
    moveit = plan_moveit(moveit_tmp, args.planner, args.planning_time, args.request)
    arm = plan_arm_planner(
        args.planner_base.rstrip("/"),
        start,
        goal,
        obstacles=obstacles,
        sync_scene=(obstacles is None),
    )

    report = {
        "title": "R8 EC616 Arm Planner vs MoveIt OMPL",
        "start_q": start,
        "goal_q": goal,
        "request": args.request or None,
        "scene_obstacle_ids": [
            str(o.get("id"))
            for o in (obstacles or [])
            if isinstance(o, dict) and o.get("enabled", True)
        ]
        if obstacles is not None
        else None,
        "frame_note": (
            "Arm Planner GUI may apply viz.mirror_y for display; "
            "MoveIt/RViz does not. Compare joint-space success/waypoints only."
        ),
        "tip_link": "Link6 (MoveIt) / flange tool envelope (Arm Planner collision)",
        "arm_planner": arm,
        "moveit": {
            "ok": moveit.get("ok"),
            "reason": moveit.get("reason"),
            "elapsed_s": moveit.get("elapsed_s"),
            "planning_time_s": moveit.get("planning_time_s"),
            "waypoints": moveit.get("waypoints"),
            "planner_id": moveit.get("planner_id"),
            "scene_obstacles": moveit.get("scene_obstacles"),
            "scene_source": moveit.get("scene_source"),
            "path": moveit.get("path") or [],
        },
    }
    text = json.dumps(report, indent=2)
    print(text)
    Path(args.out).write_text(text + "\n", encoding="utf-8")
    print(f"wrote {args.out}", file=sys.stderr)
    return 0 if arm.get("ok") and moveit.get("ok") else 1


if __name__ == "__main__":
    sys.exit(main())
