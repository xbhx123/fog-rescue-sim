#!/usr/bin/env python3
"""High-quality offscreen PyVista renderer & official photo side-by-side
comparison generator for the reconstructed BoshiweiLong C1 smart-car model.

Run:  ~/cad-env/bin/python render_views.py
"""
from __future__ import annotations
import importlib.util
import json
import math
import os
import numpy as np
import pyvista as pv
from PIL import Image, ImageChops, ImageDraw, ImageFont

pv.OFF_SCREEN = True

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "outputs")
MESH_DIR = os.path.join(OUT, "_meshes")
REF_DIR = "/home/xbhx123/.gemini/antigravity/brain/443b60d7-bf44-4ff9-b31f-ff3e2456e566/scratch/ref_imgs"

_spec = importlib.util.spec_from_file_location("c1_params", os.path.join(HERE, "params_c1.py"))
P = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(P)


def mat_from_pose(spec) -> np.ndarray:
    M = np.eye(4, dtype=float)
    kind = spec[0]
    if kind == "yaw_z":
        _, x, y, z, yaw = spec
        c, s = math.cos(yaw), math.sin(yaw)
        M[:3, :3] = [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]
        M[:3, 3] = [x, y, z]
    elif kind == "roll_x":
        _, x, y, z, phi = spec
        c, s = math.cos(phi), math.sin(phi)
        M[:3, :3] = [[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]]
        M[:3, 3] = [x, y, z]
    elif kind == "rod_3d":
        _, p0, p1 = spec
        v0 = np.asarray(p0, dtype=float)
        v1 = np.asarray(p1, dtype=float)
        mid = 0.5 * (v0 + v1)
        d = v1 - v0
        L = np.linalg.norm(d)
        u = d / L
        a = np.array([1.0, 0.0, 0.0])
        v = np.cross(a, u)
        c = float(np.dot(a, u))
        if np.linalg.norm(v) < 1e-10:
            R = np.eye(3) if c > 0 else np.diag([-1.0, -1.0, 1.0])
        else:
            vx = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
            R = np.eye(3) + vx + vx @ vx * (1.0 / (1.0 + c))
        M[:3, :3] = R
        M[:3, 3] = mid
    else:
        raise ValueError(f"unknown pose kind: {kind}")
    return M


def load_scene():
    with open(os.path.join(OUT, "_render_parts.json")) as f:
        meta = json.load(f)
    meshes = {}
    for nm in meta:
        path = os.path.join(MESH_DIR, f"{nm}.stl")
        if os.path.exists(path):
            meshes[nm] = pv.read(path)
    return meta, meshes


def render_view(meta, meshes, filename, cam_pos, focal, view_up=(0, 0, 1),
                u=0.0, hide_groups=(), parallel=False, parallel_scale=100.0,
                size=(1400, 1000), fov=32.0):
    pl = pv.Plotter(off_screen=True, window_size=size)
    pl.set_background("white")
    pl.enable_anti_aliasing("ssaa")

    # Studio lighting: key + cool fill + rim so matte black plastic details pop cleanly
    pl.remove_all_lights()
    pl.add_light(pv.Light(position=(350, -350, 500), focal_point=(0, 0, 25),
                          color="white", intensity=1.15))
    pl.add_light(pv.Light(position=(-300, 320, 420), focal_point=(0, 0, 25),
                          color=(0.92, 0.95, 1.0), intensity=0.80))
    pl.add_light(pv.Light(position=(80, 180, -350), focal_point=(0, 0, 25),
                          color=(0.95, 0.95, 0.98), intensity=0.65))
    pl.add_light(pv.Light(position=(400, 0, 60), focal_point=(0, 0, 30),
                          color="white", intensity=0.55))

    poses = P.placements_for_state(u)
    for nm, m_info in meta.items():
        if m_info["group"] in hide_groups:
            continue
        if nm not in meshes:
            continue
        poly = meshes[nm].copy()
        if m_info.get("local_frame") and nm in poses:
            poly.transform(mat_from_pose(poses[nm]), inplace=True)
        col = tuple(m_info["color"])
        met = float(m_info.get("metallic", 0.05))
        rough = float(m_info.get("roughness", 0.5))
        opa = float(m_info.get("opacity", 1.0))
        # Use Phong shading with tuned ambient/specular for clear geometric readability on black nylon
        amb = 0.28 if sum(col) < 0.8 else 0.22
        diff = 0.72
        spec = 0.35 + 0.55 * met
        spec_pow = max(12.0, (1.0 - rough) * 85.0)
        pl.add_mesh(
            poly, color=col, opacity=opa,
            smooth_shading=False,
            ambient=amb, diffuse=diff, specular=spec, specular_power=spec_pow,
            show_edges=False,
        )

    pl.camera.position = cam_pos
    pl.camera.focal_point = focal
    pl.camera.up = view_up
    pl.camera.view_angle = fov
    if parallel:
        pl.camera.parallel_projection = True
        pl.camera.parallel_scale = parallel_scale
    else:
        pl.camera.parallel_projection = False
    pl.reset_camera_clipping_range()
    out_path = os.path.join(OUT, filename)
    pl.screenshot(out_path)
    pl.close()
    return out_path


def trim_white(im: Image.Image, pad: int = 16) -> Image.Image:
    rgb = im.convert("RGB")
    bg = Image.new("RGB", rgb.size, (255, 255, 255))
    diff = ImageChops.difference(rgb, bg).convert("L")
    bbox = diff.point(lambda p: 255 if p > 8 else 0).getbbox()
    if bbox is None:
        return rgb
    x0 = max(0, bbox[0] - pad)
    y0 = max(0, bbox[1] - pad)
    x1 = min(rgb.width, bbox[2] + pad)
    y1 = min(rgb.height, bbox[3] + pad)
    return rgb.crop((x0, y0, x1, y1))


def make_comparison(ref_path, model_path, out_name, title_left, title_right, target_h=720):
    left = Image.open(ref_path).convert("RGB")
    right = trim_white(Image.open(model_path), pad=18)

    def fit_h(im, h):
        w = max(1, int(round(im.width * h / im.height)))
        return im.resize((w, h), Image.LANCZOS)

    l_im = fit_h(left, target_h)
    r_im = fit_h(right, target_h)
    hdr = 44
    gap = 20
    canvas = Image.new("RGB", (l_im.width + r_im.width + gap, target_h + hdr), (255, 255, 255))
    canvas.paste(l_im, (0, hdr))
    canvas.paste(r_im, (l_im.width + gap, hdr))
    draw = ImageDraw.Draw(canvas)
    try:
        font = ImageFont.truetype("/usr/share/fonts/noto/NotoSans-Bold.ttf", 20)
    except Exception:
        font = ImageFont.load_default()
    draw.text((14, 10), title_left, fill=(20, 20, 25), font=font)
    draw.text((l_im.width + gap + 14, 10), title_right, fill=(20, 20, 25), font=font)
    draw.line([(l_im.width + gap // 2, 0), (l_im.width + gap // 2, target_h + hdr)], fill=(210, 215, 220), width=2)
    out_path = os.path.join(OUT, out_name)
    canvas.save(out_path)
    return out_path


def main():
    meta, meshes = load_scene()
    print(f"Loaded {len(meshes)} meshes")

    # Complete-car views (with black S-U400 servo, pendulum horn, 3D tie rods)
    render_view(meta, meshes, "model_iso.png",
                cam_pos=(315, -285, 210), focal=(12, 0, 28), size=(1400, 1000), fov=30)
    render_view(meta, meshes, "model_rear.png",
                cam_pos=(-280, -210, 185), focal=(-45, 0, 28), size=(1400, 1000), fov=30)
    render_view(meta, meshes, "model_top.png",
                cam_pos=(12, 0, 520), focal=(12, 0, 25), view_up=(1, 0, 0),
                parallel=True, parallel_scale=152, size=(1100, 1400))
    render_view(meta, meshes, "model_bottom.png",
                cam_pos=(12, 0, -520), focal=(12, 0, 25), view_up=(1, 0, 0),
                parallel=True, parallel_scale=152, size=(1100, 1400))
    render_view(meta, meshes, "model_side.png",
                cam_pos=(12, -520, 36), focal=(12, 0, 36), view_up=(0, 0, 1),
                parallel=True, parallel_scale=68, size=(1400, 620))
    render_view(meta, meshes, "model_front_headon.png",
                cam_pos=(460, 0, 52), focal=(100, 0, 34), view_up=(0, 0, 1),
                size=(1400, 820), fov=24)

    # Full left-lock steering views (u = +1.0)
    render_view(meta, meshes, "model_steering_iso.png",
                cam_pos=(355, -315, 225), focal=(12, 0, 28), u=1.0, size=(1400, 1000), fov=30)
    render_view(meta, meshes, "model_steering_top.png",
                cam_pos=(12, 0, 520), focal=(12, 0, 25), view_up=(1, 0, 0),
                u=1.0, parallel=True, parallel_scale=155, size=(1100, 1400))
    render_view(meta, meshes, "model_steering_front.png",
                cam_pos=(-65, 0, 112), focal=(108, 0, 32), view_up=(0, 0, 1),
                u=1.0, size=(1400, 820), fov=30)
    # Close-up behind front suspension showing servo horn & tie rods clearly (matching taiqdz photo!)
    render_view(meta, meshes, "model_front_rearview.png",
                cam_pos=(-65, 0, 108), focal=(108, 0, 32), view_up=(0, 0, 1),
                size=(1400, 820), fov=30)

    # Bare-kit renders (hide 03_SteeringAndServo to match factory photos 1:1)
    bare_top = render_view(
        meta, meshes, "_bare_top.png",
        cam_pos=(10, 0, 520), focal=(10, 0, 25), view_up=(1, 0, 0),
        hide_groups=("03_SteeringAndServo",),
        parallel=True, parallel_scale=150, size=(1100, 1400),
    )
    bare_headon = render_view(
        meta, meshes, "_bare_headon.png",
        cam_pos=(480, 0, 48), focal=(100, 0, 34), view_up=(0, 0, 1),
        hide_groups=("03_SteeringAndServo",),
        size=(1400, 740), fov=22,
    )
    bare_front_zoom = render_view(
        meta, meshes, "_bare_front_zoom.png",
        cam_pos=(105, 0, 420), focal=(105, 0, 25), view_up=(1, 0, 0),
        hide_groups=("03_SteeringAndServo",),
        parallel=True, parallel_scale=62, size=(1400, 920),
    )
    bare_rear_top = render_view(
        meta, meshes, "_bare_rear_top.png",
        cam_pos=(-94, 0, 420), focal=(-94, 0, 25), view_up=(1, 0, 0),
        hide_groups=("03_SteeringAndServo",),
        parallel=True, parallel_scale=52, size=(1400, 680),
    )

    # Side-by-side comparison sheets
    make_comparison(
        os.path.join(REF_DIR, "m355_c1_full.jpg"), bare_top,
        "compare_top.png",
        "Official Boshi C1 Top View (m355_c1_full)",
        "Rebuilt C1 Top View (Bare Kit)",
        target_h=820,
    )
    make_comparison(
        os.path.join(REF_DIR, "detail_headon_susp.jpg"), bare_headon,
        "compare_front_headon.png",
        "Official Boshi C1 Front Head-On",
        "Rebuilt C1 Front Head-On (Bare Kit)",
        target_h=560,
    )
    make_comparison(
        os.path.join(REF_DIR, "msg478_c1_steer_zoom.jpg"), bare_front_zoom,
        "compare_front_zoom.png",
        "User Photo: Official Front Suspension (Top)",
        "Rebuilt C1 Front Suspension (Top, Bare Kit)",
        target_h=640,
    )
    make_comparison(
        os.path.join(REF_DIR, "detail_c1_rear_top.jpg"), bare_rear_top,
        "compare_rear_top.png",
        "Official Boshi C1 Rear Drive Pod (Top)",
        "Rebuilt C1 Rear Drive Pod (Top, 14T:64T)",
        target_h=520,
    )
    # Keep front_comparison.png updated too
    make_comparison(
        os.path.join(REF_DIR, "msg478_c1_steer_zoom.jpg"), bare_front_zoom,
        "front_comparison.png",
        "Official Boshi C1 Front Suspension (Top View)",
        "Rebuilt C1 Front Suspension (Double-Wishbone + Kingpin)",
        target_h=640,
    )
    print("All renders and comparison sheets saved to", OUT)


if __name__ == "__main__":
    main()
