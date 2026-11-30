#!/usr/bin/env python3
"""Compare Arm Planner bi_rrt (:7050) vs MoveIt OMPL on the same r5_demo_* q (R8 M3).

Prereq:
  - Arm Planner: http://127.0.0.1:7050
  - ros2 launch ec616_moveit_config demo.launch.py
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


def plan_arm_planner(base: str) -> dict:
    t0 = time.time()
    try:
        _http_json("POST", f"{base}/api/runtime/load-profile", {"id": "elite_ec616"})
    except Exception:
        try:
            _http_json("POST", f"{base}/api/runtime/load-ec616", {})
        except Exception as e:
            return {"ok": False, "reason": f"load_profile_failed: {e}", "elapsed_s": time.time() - t0}

    try:
        _http_json("POST", f"{base}/api/scene/reload-builtin?persist=true", {})
    except Exception:
        pass

    body = {
        "start": R5_START,
        "goal": R5_GOAL,
        "params": {
            "algorithm": "bi_rrt",
            "seed": 7,
            "extra": {"path_optimize": False, "traj_optimize": False},
        },
    }
    try:
        out = _http_json("POST", f"{base}/api/plan/run", body, timeout=180.0)
    except Exception as e:
        return {"ok": False, "reason": f"plan_run_failed: {e}", "elapsed_s": time.time() - t0}

    elapsed = time.time() - t0
    # Typical PlanResult envelope from /api/plan/run
    result = out.get("result") if isinstance(out.get("result"), dict) else out
    path = result.get("path") or []
    ok = bool(result.get("ok", result.get("success", False)))
    n = len(path) if isinstance(path, list) else 0
    clean_path = []
    if isinstance(path, list):
        for row in path:
            if isinstance(row, (list, tuple)) and row:
                clean_path.append([float(x) for x in row])
    return {
        "ok": ok,
        "reason": result.get("message")
        or result.get("error")
        or out.get("detail")
        or ("SUCCESS" if ok else "PLANNING_FAILED"),
        "elapsed_s": elapsed,
        "waypoints": n,
        "path": clean_path,
        "raw_keys": sorted(list(out.keys()))[:20],
    }


def plan_moveit(out_path: Path, planner: str, planning_time: float) -> dict:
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
    proc = subprocess.run(cmd, capture_output=True, text=True)
    data = {}
    if out_path.is_file():
        try:
            data = json.loads(out_path.read_text(encoding="utf-8"))
        except Exception:
            data = {}
    if not data and proc.stdout.strip():
        # last JSON object in stdout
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
    args = parser.parse_args(argv)

    moveit_tmp = Path(args.out).with_suffix(".moveit.json")
    arm = plan_arm_planner(args.planner_base.rstrip("/"))
    moveit = plan_moveit(moveit_tmp, args.planner, args.planning_time)

    report = {
        "title": "R8 EC616 Arm Planner vs MoveIt OMPL",
        "start_q": R5_START,
        "goal_q": R5_GOAL,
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
