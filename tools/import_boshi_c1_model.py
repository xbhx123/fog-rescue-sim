#!/usr/bin/env python3
"""Import & optimize the BoshiweiLong C1 smart-car CAD meshes into fog-rescue-sim.

Reads the 72 per-part STL meshes, _render_parts.json, and params_c1.py from
/home/xbhx123/Documents/默认项目/smartcar_c1_official and outputs:
  1. desktop/assets/boshi_c1.bin           (compact little-endian binary for wgpu)
  2. frontend/public/models/boshi_c1.glb   (glTF 2.0 binary for legacy Three.js)

Run with:
  ~/cad-env/bin/python tools/import_boshi_c1_model.py
"""
from __future__ import annotations

import importlib.util
import json
import math
import os
import struct
from pathlib import Path

import numpy as np
import pyvista as pv
import trimesh

REPO_ROOT = Path(__file__).resolve().parent.parent
SRC_ROOT = Path("/home/xbhx123/Documents/默认项目/smartcar_c1_official")
SRC_OUT = SRC_ROOT / "outputs"
SRC_MESHES = SRC_OUT / "_meshes"

BIN_OUT = REPO_ROOT / "desktop" / "assets" / "boshi_c1.bin"
GLB_OUT = REPO_ROOT / "frontend" / "public" / "models" / "boshi_c1.glb"

_spec = importlib.util.spec_from_file_location("c1_params", SRC_ROOT / "params_c1.py")
assert _spec is not None and _spec.loader is not None
P = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(P)

BODY_NAMES = [
    "ChassisStatic",  # 0
    "ServoHorn",      # 1
    "TieRod_L",       # 2
    "TieRod_R",       # 3
    "Knuckle_L",      # 4
    "Knuckle_R",      # 5
    "FrontWheel_L",   # 6
    "FrontWheel_R",   # 7
    "RearWheel_L",    # 8
    "RearWheel_R",    # 9
    "Pinion_L",       # 10
    "Pinion_R",       # 11
]

BODY_PARTS: dict[str, list[str]] = {
    "ChassisStatic": [
        "ChassisPan", "ChassisRulerMarks",
        "ServoTower", "FrontCrossBridge",
        "FrontSuspTower_L", "FrontSuspTower_R",
        "UpperHingePin_L", "UpperHingePin_R",
        "LowerHingePin_L", "LowerHingePin_R",
        "CasterClips_L", "CasterClips_R",
        "UpperArm_L", "UpperArm_R",
        "UpperCamberLink_L", "UpperCamberLink_R",
        "LowerArm_L", "LowerArm_R",
        "Kingpin_L", "Kingpin_R",
        "KingpinSpring_L", "KingpinSpring_R",
        "SteeringServo",
        "RearMotorPod",
        "RearMotor_L", "RearMotor_R",
        "MotorEndBell_L", "MotorEndBell_R",
        "MotorTerminal_L", "MotorTerminal_R",
        "RearBearings",
        "Screws_Steel", "Screws_Black",
        "Wires_Red", "Wires_Black",
        "ServoWire_Red", "ServoWire_Black", "ServoWire_White",
        "BulletConnectors", "HeatShrinkSleeves",
    ],
    "ServoHorn": ["ServoHorn", "ServoHornBalls"],
    "TieRod_L": ["TieRod_L", "TieRodEnds_L"],
    "TieRod_R": ["TieRod_R", "TieRodEnds_R"],
    "Knuckle_L": ["Knuckle_L", "KnuckleBall_L", "FrontStubAxle_L"],
    "Knuckle_R": ["Knuckle_R", "KnuckleBall_R", "FrontStubAxle_R"],
    "FrontWheel_L": ["Tire_FL", "Rim_FL", "WheelNut_FL"],
    "FrontWheel_R": ["Tire_FR", "Rim_FR", "WheelNut_FR"],
    "RearWheel_L": ["Tire_RL", "Rim_RL", "WheelNut_RL", "SpurGear_L", "RearAxle_L"],
    "RearWheel_R": ["Tire_RR", "Rim_RR", "WheelNut_RR", "SpurGear_R", "RearAxle_R"],
    "Pinion_L": ["Pinion_L", "MotorShaft_L"],
    "Pinion_R": ["Pinion_R", "MotorShaft_R"],
}

# Neutral body pivots in car frame (fwd_m, left_m, up_m) for verification & GLB placement
BODY_PIVOTS_M: dict[str, tuple[float, float, float]] = {
    "ChassisStatic": (0.0, 0.0, 0.0),
    "ServoHorn": ((P.HORN_X_MID - P.X_REAR) * 0.001, 0.0, P.Z_SERVO_SHAFT * 0.001),
    "TieRod_L": (0.0, 0.0, 0.0),  # solved dynamically
    "TieRod_R": (0.0, 0.0, 0.0),  # solved dynamically
    "Knuckle_L": ((P.X_KINGPIN - P.X_REAR) * 0.001, +P.Y_KINGPIN * 0.001, 0.0),
    "Knuckle_R": ((P.X_KINGPIN - P.X_REAR) * 0.001, -P.Y_KINGPIN * 0.001, 0.0),
    "FrontWheel_L": ((P.X_FRONT - P.X_REAR) * 0.001, +P.HALF_TRACK * 0.001, P.WHEEL_Z * 0.001),
    "FrontWheel_R": ((P.X_FRONT - P.X_REAR) * 0.001, -P.HALF_TRACK * 0.001, P.WHEEL_Z * 0.001),
    "RearWheel_L": (0.0, +P.HALF_TRACK * 0.001, P.WHEEL_Z * 0.001),
    "RearWheel_R": (0.0, -P.HALF_TRACK * 0.001, P.WHEEL_Z * 0.001),
    "Pinion_L": ((P.MOTOR_CENTER_X - P.X_REAR) * 0.001, +P.SPUR_Y * 0.001, P.MOTOR_Z * 0.001),
    "Pinion_R": ((P.MOTOR_CENTER_X - P.X_REAR) * 0.001, -P.SPUR_Y * 0.001, P.MOTOR_Z * 0.001),
}

MID_POLY_DECIMATE = {
    "ServoHornBalls", "RearMotorPod", "ChassisRulerMarks",
    "UpperCamberLink_L", "UpperCamberLink_R",
    "FrontSuspTower_L", "FrontSuspTower_R",
    "KnuckleBall_L", "KnuckleBall_R",
    "Screws_Steel", "Screws_Black",
    "SteeringServo",
}


def reduction_for_part(name: str, n_tris: int) -> float:
    if name.startswith("KingpinSpring_"):
        return 0.93
    if name.startswith("Tire_"):
        return 0.84
    if name in ("Wires_Red", "Wires_Black") or name.startswith("ServoWire_"):
        return 0.88
    if name == "RearBearings":
        return 0.85
    if name == "ChassisPan":
        return 0.72
    if name == "ChassisRulerMarks":
        return 0.68
    if name.startswith("SpurGear_"):
        return 0.70
    if name.startswith("Rim_"):
        return 0.65
    if name.startswith("Kingpin_"):
        return 0.55
    if name in MID_POLY_DECIMATE and n_tris >= 1150:
        return 0.58
    return 0.0


def calibrated_srgb(name: str, meta_color: list[float]) -> tuple[int, int, int, int]:
    """Lift dark matte nylon slightly for crisp readability under wgpu lighting."""
    c = list(meta_color)
    if name == "ChassisPan":
        c = [0.18, 0.19, 0.21]
    elif name == "ChassisRulerMarks":
        c = [0.38, 0.40, 0.44]
    elif name in (
        "ServoTower", "FrontCrossBridge",
        "FrontSuspTower_L", "FrontSuspTower_R",
        "UpperArm_L", "UpperArm_R",
        "LowerArm_L", "LowerArm_R",
        "Knuckle_L", "Knuckle_R",
        "SteeringServo", "RearMotorPod",
        "SpurGear_L", "SpurGear_R",
        "TieRodEnds_L", "TieRodEnds_R",
    ):
        c = [0.15, 0.16, 0.18]
    elif name.startswith("Tire_"):
        c = [0.10, 0.105, 0.115]
    elif name.startswith("Rim_"):
        c = [0.90, 0.11, 0.11]
    elif name.startswith("CasterClips_"):
        c = [0.95, 0.80, 0.12]
    elif name.startswith("Pinion_") or name.startswith("TieRod_") or name.startswith("MotorTerminal_") or name == "BulletConnectors":
        c = [0.88, 0.69, 0.22]
    elif (
        name.startswith("RearMotor_") or name.startswith("KingpinSpring_")
        or name == "ServoHorn" or name == "ServoHornBalls"
        or name.startswith("RearAxle_") or name == "RearBearings"
        or name.startswith("UpperHingePin_") or name.startswith("LowerHingePin_")
        or name.startswith("Kingpin_") or name.startswith("FrontStubAxle_")
        or name.startswith("KnuckleBall_") or name.startswith("MotorShaft_")
        or name == "Screws_Steel"
    ):
        c = [0.82, 0.85, 0.89]
    rgba = [max(0, min(255, int(round(v * 255.0)))) for v in c[:3]] + [255]
    return (rgba[0], rgba[1], rgba[2], rgba[3])


def load_and_process_part(
    name: str,
    body_name: str,
    rgba: tuple[int, int, int, int],
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Return (verts_m [N,3], normals [N,3], colors [N,4] uint8, faces [M,3] int32)."""
    stl_path = SRC_MESHES / f"{name}.stl"
    mesh = pv.read(str(stl_path)).triangulate().clean(tolerance=1e-6)
    n_tris_orig = int(mesh.n_cells)
    red = reduction_for_part(name, n_tris_orig)
    if red > 0.0:
        mesh = mesh.decimate(red).triangulate().clean(tolerance=1e-6)

    # Apply exact local-frame transforms in CAD mm before splitting normals
    pts = np.asarray(mesh.points, dtype=np.float64).copy()
    if body_name == "ChassisStatic":
        pts[:, 0] -= P.X_REAR  # +100.0 mm
    elif body_name == "ServoHorn":
        if name == "ServoHornBalls":
            pts[:, 0] += (P.X_HORN - P.HORN_X_MID)  # -1.8 mm
    elif body_name in ("TieRod_L", "TieRod_R", "Knuckle_L", "Knuckle_R", "FrontWheel_L"):
        pass  # already local_frame=True at correct orientation
    elif body_name == "FrontWheel_R":
        # Rotate 180 deg around Z: (x, y, z) -> (-x, -y, z) (det=+1, preserves winding)
        pts[:, 0] = -pts[:, 0]
        pts[:, 1] = -pts[:, 1]
    elif body_name == "RearWheel_L":
        pts[:, 0] -= P.X_REAR
        pts[:, 1] -= P.HALF_TRACK
        pts[:, 2] -= P.WHEEL_Z
    elif body_name == "RearWheel_R":
        pts[:, 0] -= P.X_REAR
        pts[:, 1] -= -P.HALF_TRACK
        pts[:, 2] -= P.WHEEL_Z
    elif body_name == "Pinion_L":
        pts[:, 0] -= P.MOTOR_CENTER_X
        pts[:, 1] -= P.SPUR_Y
        pts[:, 2] -= P.MOTOR_Z
    elif body_name == "Pinion_R":
        pts[:, 0] -= P.MOTOR_CENTER_X
        pts[:, 1] -= -P.SPUR_Y
        pts[:, 2] -= P.MOTOR_Z
    else:
        raise ValueError(f"Unknown body {body_name}")

    mesh.points = pts * 0.001

    # Compute crisp crease-aware normals without altering original triangle winding
    mesh_n = mesh.compute_normals(
        cell_normals=False,
        point_normals=True,
        split_vertices=True,
        feature_angle=45.0,
        consistent_normals=False,
        auto_orient_normals=False,
        inplace=False,
    )
    verts = np.asarray(mesh_n.points, dtype=np.float32)
    normals = np.asarray(mesh_n.point_data["Normals"], dtype=np.float32).copy()
    faces_raw = np.asarray(mesh_n.faces, dtype=np.int32).reshape(-1, 4)
    assert np.all(faces_raw[:, 0] == 3), f"Non-triangle face in {name}"
    faces = faces_raw[:, 1:4].copy()

    # Check winding vs vertex normals; flip normal if opposite to face normal
    v0 = verts[faces[:, 0]]
    v1 = verts[faces[:, 1]]
    v2 = verts[faces[:, 2]]
    fn = np.cross(v1 - v0, v2 - v0)
    f_len = np.linalg.norm(fn, axis=1, keepdims=True)
    valid = (f_len[:, 0] > 1e-18)
    # Remove degenerate triangles
    faces = faces[valid]
    fn = fn[valid] / f_len[valid]

    n_acc = np.zeros_like(normals, dtype=np.float64)
    for k in range(3):
        np.add.at(n_acc, faces[:, k], fn)
    dots = np.sum(normals.astype(np.float64) * n_acc, axis=1)
    flip_mask = dots < -1e-12
    normals[flip_mask] = -normals[flip_mask]

    # Renormalize safely
    n_len = np.linalg.norm(normals, axis=1, keepdims=True)
    bad_n = n_len[:, 0] < 1e-8
    if np.any(bad_n):
        normals[bad_n] = np.array([0.0, 0.0, 1.0], dtype=np.float32)
        n_len[bad_n] = 1.0
    normals = normals / n_len

    # Compact unused vertices (from degenerate face removal)
    used = np.zeros(len(verts), dtype=bool)
    used[faces.ravel()] = True
    if not np.all(used):
        remap = np.full(len(verts), -1, dtype=np.int32)
        remap[used] = np.arange(int(used.sum()), dtype=np.int32)
        verts = verts[used]
        normals = normals[used]
        faces = remap[faces]

    colors = np.tile(np.array(rgba, dtype=np.uint8), (len(verts), 1))
    print(f"  {name:<22s} ({body_name:<13s}): {n_tris_orig:5d} -> {len(faces):5d} tris  ({len(verts):5d} verts)")
    return verts, normals, colors, faces


def rod_rotation_matrix(p0: np.ndarray, p1: np.ndarray) -> np.ndarray:
    d = p1 - p0
    L = float(np.linalg.norm(d))
    u = d / L
    a = np.array([1.0, 0.0, 0.0])
    v = np.cross(a, u)
    c = float(np.dot(a, u))
    if np.linalg.norm(v) < 1e-10:
        return np.eye(3) if c > 0 else np.diag([-1.0, -1.0, 1.0])
    vx = np.array([[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]])
    return np.eye(3) + vx + vx @ vx * (1.0 / (1.0 + c))


def main() -> None:
    with open(SRC_OUT / "_render_parts.json") as f:
        meta = json.load(f)

    assigned: list[str] = []
    for b in BODY_NAMES:
        assigned.extend(BODY_PARTS[b])
    assert len(assigned) == len(set(assigned)), "Duplicate part assignment!"
    assert set(assigned) == set(meta.keys()), (
        f"Part mismatch! missing={set(meta.keys()) - set(assigned)} extra={set(assigned) - set(meta.keys())}"
    )
    print(f"Verified all {len(assigned)} parts assigned across {len(BODY_NAMES)} rigid bodies.")

    bodies: dict[str, tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]] = {}
    total_tris = 0
    total_verts = 0

    for body_name in BODY_NAMES:
        v_list, n_list, c_list, f_list = [], [], [], []
        v_off = 0
        for part_name in BODY_PARTS[body_name]:
            rgba = calibrated_srgb(part_name, meta[part_name]["color"])
            v, n, c, f = load_and_process_part(part_name, body_name, rgba)
            v_list.append(v)
            n_list.append(n)
            c_list.append(c)
            f_list.append(f + v_off)
            v_off += len(v)
        verts = np.concatenate(v_list, axis=0)
        normals = np.concatenate(n_list, axis=0)
        colors = np.concatenate(c_list, axis=0)
        faces = np.concatenate(f_list, axis=0)
        assert len(verts) <= 65535, f"Body {body_name} exceeds u16 vertex limit: {len(verts)}"
        bodies[body_name] = (verts, normals, colors, faces)
        total_tris += len(faces)
        total_verts += len(verts)
        print(f"=> Body {body_name:<14s}: {len(verts):5d} verts, {len(faces):5d} tris")

    print(f"\nTOTAL: {total_verts:,} verts, {total_tris:,} tris")

    # Verify neutral assembled bounding box in car frame (fwd_m, left_m, up_m)
    all_pts = []
    for body_name in BODY_NAMES:
        v = bodies[body_name][0].astype(np.float64)
        if body_name in ("TieRod_L", "TieRod_R"):
            side = +1 if body_name == "TieRod_L" else -1
            p0 = np.array(P.horn_ball_world(side, 0.0))
            p1 = np.array(P.arm_ball_world(side, 0.0))
            p0[0] -= P.X_REAR
            p1[0] -= P.X_REAR
            p0 *= 0.001
            p1 *= 0.001
            R = rod_rotation_matrix(p0, p1)
            mid = 0.5 * (p0 + p1)
            pts_w = (v @ R.T) + mid
        else:
            piv = np.array(BODY_PIVOTS_M[body_name], dtype=np.float64)
            pts_w = v + piv
        all_pts.append(pts_w)
    assembled = np.concatenate(all_pts, axis=0)
    bmin = assembled.min(axis=0)
    bmax = assembled.max(axis=0)
    size = bmax - bmin
    print(
        f"Assembled neutral bbox (m): "
        f"x=[{bmin[0]:.4f}, {bmax[0]:.4f}] ({size[0]:.4f}), "
        f"y=[{bmin[1]:.4f}, {bmax[1]:.4f}] ({size[1]:.4f}), "
        f"z=[{bmin[2]:.4f}, {bmax[2]:.4f}] ({size[2]:.4f})"
    )

    # 1. Write desktop/assets/boshi_c1.bin
    BIN_OUT.parent.mkdir(parents=True, exist_ok=True)
    with open(BIN_OUT, "wb") as bf:
        bf.write(b"BC1M")
        bf.write(struct.pack("<II", 1, len(BODY_NAMES)))
        for body_id, body_name in enumerate(BODY_NAMES):
            verts, normals, colors, faces = bodies[body_name]
            n_v = len(verts)
            n_i = len(faces) * 3
            bf.write(struct.pack("<III", body_id, n_v, n_i))
            qn = np.clip(np.round(normals * 127.0), -127, 127).astype(np.int8)
            pad = np.zeros((n_v, 1), dtype=np.uint8)
            rec_dtype = np.dtype([
                ("px", "<f4"), ("py", "<f4"), ("pz", "<f4"),
                ("nx", "i1"), ("ny", "i1"), ("nz", "i1"), ("pad", "u1"),
                ("r", "u1"), ("g", "u1"), ("b", "u1"), ("a", "u1"),
            ])
            recs = np.empty(n_v, dtype=rec_dtype)
            recs["px"] = verts[:, 0]
            recs["py"] = verts[:, 1]
            recs["pz"] = verts[:, 2]
            recs["nx"] = qn[:, 0]
            recs["ny"] = qn[:, 1]
            recs["nz"] = qn[:, 2]
            recs["pad"] = pad[:, 0]
            recs["r"] = colors[:, 0]
            recs["g"] = colors[:, 1]
            recs["b"] = colors[:, 2]
            recs["a"] = colors[:, 3]
            bf.write(recs.tobytes())
            bf.write(faces.astype("<u2").ravel().tobytes())
    print(f"Wrote {BIN_OUT} ({BIN_OUT.stat().st_size / 1024:.1f} KiB)")

    # 2. Write frontend/public/models/boshi_c1.glb in Three.js Y-up (fwd, up, -left)
    GLB_OUT.parent.mkdir(parents=True, exist_ok=True)
    scene = trimesh.Scene()
    for body_name in BODY_NAMES:
        verts, normals, colors, faces = bodies[body_name]
        v_yup = np.stack([verts[:, 0], verts[:, 2], -verts[:, 1]], axis=1)
        n_yup = np.stack([normals[:, 0], normals[:, 2], -normals[:, 1]], axis=1)
        tm = trimesh.Trimesh(
            vertices=v_yup,
            faces=faces,
            vertex_normals=n_yup,
            vertex_colors=colors,
            process=False,
        )
        tm.visual.material = trimesh.visual.material.PBRMaterial(
            baseColorFactor=[255, 255, 255, 255],
            metallicFactor=0.25,
            roughnessFactor=0.55,
        )
        # Keep each body at its local origin; WorldScene.ts places pivots dynamically
        scene.add_geometry(tm, node_name=body_name, geom_name=body_name)
    glb_bytes = scene.export(file_type="glb")
    GLB_OUT.write_bytes(glb_bytes)
    print(f"Wrote {GLB_OUT} ({len(glb_bytes) / 1024:.1f} KiB)")


if __name__ == "__main__":
    main()
