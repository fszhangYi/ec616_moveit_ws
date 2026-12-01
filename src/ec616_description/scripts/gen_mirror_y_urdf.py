#!/usr/bin/env python3
"""Generate urdf/ec616_mirror_y.urdf from urdf/ec616.urdf.

Reflects the whole robot about the base XZ plane (Y-flip) so RViz/MoveIt
match arm-planner's viz.mirror_y (Three.js: scale.y=-1 on URDF root, then
Rx(-90°) for display).
"""
from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / "urdf" / "ec616.urdf"
DST = ROOT / "urdf" / "ec616_mirror_y.urdf"


def parse_vec(text, n):
    if not text:
        return [0.0] * n
    parts = [float(x) for x in text.replace(",", " ").split()]
    while len(parts) < n:
        parts.append(0.0)
    return parts[:n]


def fmt_vec(vals):
    out = []
    for v in vals:
        if abs(v) < 1e-12:
            out.append("0")
        else:
            out.append(f"{v:.12g}")
    return " ".join(out)


def rpy_to_R(r, p, y):
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    Rx = ((1, 0, 0), (0, cr, -sr), (0, sr, cr))
    Ry = ((cp, 0, sp), (0, 1, 0), (-sp, 0, cp))
    Rz = ((cy, -sy, 0), (sy, cy, 0), (0, 0, 1))

    def mmul(A, B):
        return tuple(
            tuple(sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3))
            for i in range(3)
        )

    return mmul(Rz, mmul(Ry, Rx))


def R_to_rpy(R):
    pitch = math.asin(max(-1.0, min(1.0, -R[2][0])))
    cp = math.cos(pitch)
    if abs(cp) > 1e-8:
        roll = math.atan2(R[2][1] / cp, R[2][2] / cp)
        yaw = math.atan2(R[1][0] / cp, R[0][0] / cp)
    else:
        roll = 0.0
        yaw = math.atan2(-R[0][1], R[1][1])
    return [roll, pitch, yaw]


def reflect_xyz(xyz):
    return [xyz[0], -xyz[1], xyz[2]]


def reflect_rpy(rpy):
    R = rpy_to_R(*rpy)
    M = ((1, 0, 0), (0, -1, 0), (0, 0, 1))

    def mmul(A, B):
        return tuple(
            tuple(sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3))
            for i in range(3)
        )

    return R_to_rpy(mmul(M, mmul(R, M)))


def reflect_origin(origin):
    if origin is None:
        return
    origin.set("xyz", fmt_vec(reflect_xyz(parse_vec(origin.get("xyz"), 3))))
    origin.set("rpy", fmt_vec(reflect_rpy(parse_vec(origin.get("rpy"), 3))))


def main() -> int:
    tree = ET.parse(SRC)
    root = tree.getroot()
    root.insert(
        0,
        ET.Comment(
            " Mirror about base XZ (Y-flip). Generated from ec616.urdf to match "
            "arm-planner viz.mirror_y. Run scripts/gen_mirror_y_urdf.py to regenerate. "
        ),
    )
    for joint in root.findall("joint"):
        reflect_origin(joint.find("origin"))
        axis = joint.find("axis")
        if axis is not None:
            # Y-reflection has det(M)=-1, so M R(a,θ) M = R(-M a, θ).
            # Use axis' = -M a = (-ax, ay, -az) so the same joint angle θ
            # yields the mirrored FK (matches Three.js scale.y=-1 on original URDF).
            a = parse_vec(axis.get("xyz"), 3)
            axis.set("xyz", fmt_vec([-a[0], a[1], -a[2]]))
    for link in root.findall("link"):
        inertial = link.find("inertial")
        if inertial is not None:
            reflect_origin(inertial.find("origin"))
            inertia = inertial.find("inertia")
            if inertia is not None:
                # Reflecting inertia about XZ: Ixy and Iyz flip sign; Ixx/Iyy/Izz/Ixz stay.
                for key in ("ixy", "iyz"):
                    raw = inertia.get(key)
                    if raw is not None:
                        inertia.set(key, fmt_vec([-float(raw)]))
        for tag in ("visual", "collision"):
            for block in link.findall(tag):
                reflect_origin(block.find("origin"))
                geom = block.find("geometry")
                if geom is None:
                    continue
                mesh = geom.find("mesh")
                if mesh is not None:
                    mesh.set("scale", "1 -1 1")
    try:
        ET.indent(root, space="  ")
    except Exception:
        pass
    tree.write(DST, encoding="utf-8", xml_declaration=True)
    print(f"wrote {DST}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
