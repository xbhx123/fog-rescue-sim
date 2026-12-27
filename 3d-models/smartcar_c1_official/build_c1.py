"""High-detail parametric reconstruction of the official BoshiweiLong C1
four-wheel Ackermann smart-car model, for FreeCAD 26.x.

Run (headless geometry + checks + STEP/STL + render meshes):
    QT_QPA_PLATFORM=offscreen freecadcmd build_c1.py

Run (colored native FCStd with GuiDocument.xml + ShapeAppearance):
    QT_QPA_PLATFORM=offscreen freecad build_c1.py --gui-exit
"""
from __future__ import annotations
import importlib.util
import json
import math
import os
import sys
import time
import FreeCAD as App
import Part
from FreeCAD import Placement, Rotation, Vector

HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in globals() else os.getcwd()
if HERE not in sys.path:
    sys.path.insert(0, HERE)
_spec = importlib.util.spec_from_file_location("c1_params", os.path.join(HERE, "params_c1.py"))
P = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(P)

OUT = os.path.join(HERE, "outputs")
MESH_DIR = os.path.join(OUT, "_meshes")
os.makedirs(OUT, exist_ok=True)
os.makedirs(MESH_DIR, exist_ok=True)

VX, VY, VZ = Vector(1, 0, 0), Vector(0, 1, 0), Vector(0, 0, 1)


# ---------------------------------------------------------------------------
# low-level geometry helpers
# ---------------------------------------------------------------------------
def box(sx, sy, sz, c=(0, 0, 0)):
    return Part.makeBox(sx, sy, sz, Vector(c[0] - sx / 2.0, c[1] - sy / 2.0, c[2] - sz / 2.0))


def cyl(r, h, axis="z", c=(0, 0, 0)):
    d = {"x": VX, "y": VY, "z": VZ}[axis]
    return Part.makeCylinder(r, h, Vector(c[0] - d.x * h / 2.0, c[1] - d.y * h / 2.0, c[2] - d.z * h / 2.0), d)


def sphere(r, c):
    return Part.makeSphere(r, Vector(*c))


def fuse_all(shapes):
    shapes = [s for s in shapes if s is not None]
    if not shapes:
        raise ValueError("empty fuse")
    try:
        out = shapes[0].multiFuse(shapes[1:]) if len(shapes) > 1 else shapes[0]
    except Exception:
        out = shapes[0]
        for s in shapes[1:]:
            out = out.fuse(s)
    return out.removeSplitter()


def cut_all(base, tools):
    tools = [t for t in tools if t is not None]
    if not tools:
        return base
    try:
        tool = tools[0].multiFuse(tools[1:]) if len(tools) > 1 else tools[0]
    except Exception:
        tool = tools[0]
        for t in tools[1:]:
            tool = tool.fuse(t)
    return base.cut(tool).removeSplitter()


def prism_xy(points, z0, z1):
    pts = [Vector(x, y, z0) for x, y in points]
    pts.append(pts[0])
    face = Part.Face(Part.makePolygon(pts))
    return face.extrude(Vector(0, 0, z1 - z0))


def prism_xz(points, y0, y1):
    pts = [Vector(x, y0, z) for x, z in points]
    pts.append(pts[0])
    face = Part.Face(Part.makePolygon(pts))
    return face.extrude(Vector(0, y1 - y0, 0))


def prism_yz(points, x0, x1):
    pts = [Vector(x0, y, z) for y, z in points]
    pts.append(pts[0])
    face = Part.Face(Part.makePolygon(pts))
    return face.extrude(Vector(x1 - x0, 0, 0))


def rod(a, b, r, rball=0.0):
    a, b = Vector(*a), Vector(*b)
    d = b - a
    L = d.Length
    if L < 1e-6:
        raise ValueError("zero-length rod")
    d.normalize()
    s = Part.makeCylinder(r, L, a, d)
    if rball > 0:
        s = s.fuse(Part.makeSphere(rball, a)).fuse(Part.makeSphere(rball, b))
    return s


def wire_tube(points, r, end_ball=True):
    segs = [rod(points[i], points[i + 1], r) for i in range(len(points) - 1)]
    if end_ball:
        segs += [sphere(r, p) for p in points]
    return fuse_all(segs)


def chaikin_open(points, iterations=2):
    """Smooth an open polyline while pinning both endpoints."""
    pts = list(points)
    for _ in range(iterations):
        if len(pts) < 3:
            break
        new = [pts[0]]
        for i in range(len(pts) - 1):
            p, q = pts[i], pts[i + 1]
            new.append((0.75 * p[0] + 0.25 * q[0], 0.75 * p[1] + 0.25 * q[1]))
            new.append((0.25 * p[0] + 0.75 * q[0], 0.25 * p[1] + 0.75 * q[1]))
        new.append(pts[-1])
        pts = new
    return pts


def mirror_half(half):
    """Closed CCW polygon from +y half outline (front -> rear)."""
    return list(half) + [(x, -y) for x, y in reversed(half[1:-1])]


def inset_triangle(A, B, C, d):
    """Inward offset of a triangle by uniform edge distance d."""
    def dist(p, q):
        return math.hypot(q[0] - p[0], q[1] - p[1])
    a, b, c = dist(B, C), dist(C, A), dist(A, B)
    s = 0.5 * (a + b + c)
    area = 0.5 * abs((B[0] - A[0]) * (C[1] - A[1]) - (B[1] - A[1]) * (C[0] - A[0]))
    if area < 1e-6:
        raise ValueError("degenerate triangle")
    inradius = area / s
    if d >= inradius * 0.92:
        raise ValueError(f"inset {d} exceeds triangle inradius {inradius}")
    # Homothety about incenter preserves exact uniform edge distance d
    ix = (a * A[0] + b * B[0] + c * C[0]) / (a + b + c)
    iy = (a * A[1] + b * B[1] + c * C[1]) / (a + b + c)
    k = 1.0 - d / inradius
    return [(ix + k * (p[0] - ix), iy + k * (p[1] - iy)) for p in (A, B, C)]


def rounded_rect(x0, x1, y0, y1, r, n=6):
    pts = []
    for cx, cy, a0 in ((x1 - r, y1 - r, 0), (x0 + r, y1 - r, 90),
                       (x0 + r, y0 + r, 180), (x1 - r, y0 + r, 270)):
        for k in range(n + 1):
            a = math.radians(a0 + 90 * k / n)
            pts.append((cx + r * math.cos(a), cy + r * math.sin(a)))
    return pts


def stadium_y(cx, cy, length, width, n=8):
    """CCW stadium with long axis along Y (fixed semicircle angles!)."""
    r = width / 2.0
    half = length / 2.0 - r
    pts = []
    # +Y semicircle: 0 -> pi
    for k in range(n + 1):
        a = math.pi * k / n
        pts.append((cx + r * math.cos(a), cy + half + r * math.sin(a)))
    # -Y semicircle: pi -> 2*pi
    for k in range(n + 1):
        a = math.pi + math.pi * k / n
        pts.append((cx + r * math.cos(a), cy - half + r * math.sin(a)))
    return pts


def hex_prism(r, h, axis="z", c=(0, 0, 0), phase=0.0):
    pts = [(r * math.cos(phase + math.pi / 3 * k), r * math.sin(phase + math.pi / 3 * k)) for k in range(6)]
    if axis == "z":
        s = prism_xy(pts, -h / 2.0, h / 2.0)
    elif axis == "y":
        s = prism_xz([(x, z) for x, z in pts], -h / 2.0, h / 2.0)
    else:
        s = prism_yz([(y, z) for y, z in pts], -h / 2.0, h / 2.0)
    return s.translated(Vector(*c))


def gear_shape(teeth, module, width, bore_r, holes=(), hole_r=2.6, web_recess=0.0, web_r_in=0.0, web_r_out=0.0):
    """Spur gear in local frame: axis = Y, centered at origin.
    Tooth #0 tip points straight along +X.
    """
    rp = module * teeth / 2.0
    ro = rp + 0.92 * module
    rr = rp - 1.25 * module
    dth = 2.0 * math.pi / teeth
    pts = []
    for i in range(teeth):
        th = dth * i
        for frac, rad in ((0.0, rr), (0.20, rp), (0.31, ro), (0.51, ro), (0.62, rp), (0.82, rr)):
            a = th + (frac - 0.41) * dth
            pts.append((rad * math.cos(a), rad * math.sin(a)))
    shape = prism_xz(pts, -width / 2.0, width / 2.0)
    cuts = [cyl(bore_r, width + 6.0, "y", (0, 0, 0))]
    if web_recess > 0 and web_r_out > web_r_in:
        for s in (-1, 1):
            ring = cyl(web_r_out, web_recess + 0.5, "y", (0, s * (width / 2.0 - web_recess / 2.0 + 0.25), 0))
            ring = ring.cut(cyl(web_r_in, web_recess + 2.0, "y", (0, s * (width / 2.0 - web_recess / 2.0 + 0.25), 0)))
            cuts.append(ring)
    for rr_, ang in holes:
        cuts.append(cyl(hole_r, width + 6.0, "y", (rr_ * math.cos(ang), 0, rr_ * math.sin(ang))))
    return cut_all(shape, cuts)


def helical_spring(cx, cy, z0, z1, mean_r, wire_r, turns=4.5, segs_per_turn=14):
    """Smooth coil spring built by sweeping a circular wire along a helix."""
    n = max(12, int(round(turns * segs_per_turn)))
    pts = []
    for i in range(n + 1):
        t = i / n
        a = 2.0 * math.pi * turns * t
        pts.append(Vector(cx + mean_r * math.cos(a), cy + mean_r * math.sin(a), z0 + (z1 - z0) * t))
    rods = [rod(pts[i], pts[i + 1], wire_r) for i in range(n)]
    rods += [sphere(wire_r, pts[i]) for i in range(n + 1)]
    return fuse_all(rods)


def make_placement(spec):
    """Convert a placement tuple from params_c1 into a FreeCAD Placement."""
    kind = spec[0]
    if kind == "yaw_z":
        _, x, y, z, yaw = spec
        return Placement(Vector(x, y, z), Rotation(VZ, math.degrees(yaw)))
    elif kind == "roll_x":
        _, x, y, z, phi = spec
        return Placement(Vector(x, y, z), Rotation(VX, math.degrees(phi)))
    elif kind == "rod_3d":
        _, p0, p1 = spec
        v0, v1 = Vector(*p0), Vector(*p1)
        mid = (v0 + v1) * 0.5
        d = v1 - v0
        return Placement(mid, Rotation(VX, d))
    raise ValueError(f"unknown placement kind: {kind}")


# ---------------------------------------------------------------------------
# colours & material hints (for FreeCAD GUI + PyVista PBR/Phong renderer)
# ---------------------------------------------------------------------------
# (rgb, metallic, roughness, opacity)
MATS = {
    "ChassisPan": ((0.14, 0.145, 0.155), 0.05, 0.52, 1.0),
    "ChassisRulerMarks": ((0.27, 0.28, 0.30), 0.05, 0.60, 1.0),
    "ServoTower": ((0.12, 0.125, 0.135), 0.05, 0.48, 1.0),
    "FrontCrossBridge": ((0.13, 0.135, 0.145), 0.05, 0.50, 1.0),
    "FrontSuspTower_L": ((0.13, 0.135, 0.145), 0.05, 0.50, 1.0),
    "FrontSuspTower_R": ((0.13, 0.135, 0.145), 0.05, 0.50, 1.0),
    "UpperHingePin_L": ((0.78, 0.80, 0.83), 0.90, 0.22, 1.0),
    "UpperHingePin_R": ((0.78, 0.80, 0.83), 0.90, 0.22, 1.0),
    "LowerHingePin_L": ((0.78, 0.80, 0.83), 0.90, 0.22, 1.0),
    "LowerHingePin_R": ((0.78, 0.80, 0.83), 0.90, 0.22, 1.0),
    "CasterClips_L": ((0.92, 0.78, 0.12), 0.08, 0.42, 1.0),
    "CasterClips_R": ((0.92, 0.78, 0.12), 0.08, 0.42, 1.0),
    "UpperArm_L": ((0.13, 0.135, 0.145), 0.05, 0.46, 1.0),
    "UpperArm_R": ((0.13, 0.135, 0.145), 0.05, 0.46, 1.0),
    "UpperCamberLink_L": ((0.20, 0.21, 0.22), 0.35, 0.45, 1.0),
    "UpperCamberLink_R": ((0.20, 0.21, 0.22), 0.35, 0.45, 1.0),
    "LowerArm_L": ((0.12, 0.125, 0.135), 0.05, 0.48, 1.0),
    "LowerArm_R": ((0.12, 0.125, 0.135), 0.05, 0.48, 1.0),
    "Kingpin_L": ((0.78, 0.80, 0.84), 0.92, 0.20, 1.0),
    "Kingpin_R": ((0.78, 0.80, 0.84), 0.92, 0.20, 1.0),
    "KingpinSpring_L": ((0.82, 0.84, 0.88), 0.92, 0.18, 1.0),
    "KingpinSpring_R": ((0.82, 0.84, 0.88), 0.92, 0.18, 1.0),
    "Knuckle_L": ((0.11, 0.115, 0.125), 0.06, 0.48, 1.0),
    "Knuckle_R": ((0.11, 0.115, 0.125), 0.06, 0.48, 1.0),
    "KnuckleBall_L": ((0.78, 0.80, 0.84), 0.90, 0.22, 1.0),
    "KnuckleBall_R": ((0.78, 0.80, 0.84), 0.90, 0.22, 1.0),
    "FrontStubAxle_L": ((0.80, 0.82, 0.86), 0.92, 0.20, 1.0),
    "FrontStubAxle_R": ((0.80, 0.82, 0.86), 0.92, 0.20, 1.0),
    "SteeringServo": ((0.10, 0.105, 0.115), 0.08, 0.42, 1.0),
    "ServoHorn": ((0.76, 0.78, 0.82), 0.88, 0.26, 1.0),
    "ServoHornBalls": ((0.80, 0.82, 0.86), 0.92, 0.20, 1.0),
    "TieRod_L": ((0.78, 0.66, 0.28), 0.82, 0.30, 1.0),
    "TieRod_R": ((0.78, 0.66, 0.28), 0.82, 0.30, 1.0),
    "TieRodEnds_L": ((0.11, 0.115, 0.125), 0.06, 0.50, 1.0),
    "TieRodEnds_R": ((0.11, 0.115, 0.125), 0.06, 0.50, 1.0),
    "RearMotorPod": ((0.12, 0.125, 0.135), 0.05, 0.48, 1.0),
    "RearMotor_L": ((0.77, 0.79, 0.82), 0.88, 0.28, 1.0),
    "RearMotor_R": ((0.77, 0.79, 0.82), 0.88, 0.28, 1.0),
    "MotorEndBell_L": ((0.28, 0.29, 0.31), 0.12, 0.50, 1.0),
    "MotorEndBell_R": ((0.28, 0.29, 0.31), 0.12, 0.50, 1.0),
    "MotorTerminal_L": ((0.84, 0.66, 0.20), 0.88, 0.26, 1.0),
    "MotorTerminal_R": ((0.84, 0.66, 0.20), 0.88, 0.26, 1.0),
    "MotorShaft_L": ((0.78, 0.80, 0.83), 0.92, 0.20, 1.0),
    "MotorShaft_R": ((0.78, 0.80, 0.83), 0.92, 0.20, 1.0),
    "RearBearings": ((0.80, 0.82, 0.86), 0.92, 0.18, 1.0),
    "RearAxle_L": ((0.80, 0.82, 0.86), 0.92, 0.18, 1.0),
    "RearAxle_R": ((0.80, 0.82, 0.86), 0.92, 0.18, 1.0),
    "Pinion_L": ((0.85, 0.66, 0.20), 0.90, 0.24, 1.0),
    "Pinion_R": ((0.85, 0.66, 0.20), 0.90, 0.24, 1.0),
    "SpurGear_L": ((0.09, 0.095, 0.105), 0.08, 0.45, 1.0),
    "SpurGear_R": ((0.09, 0.095, 0.105), 0.08, 0.45, 1.0),
    "Tire_FL": ((0.08, 0.082, 0.09), 0.02, 0.78, 1.0),
    "Tire_FR": ((0.08, 0.082, 0.09), 0.02, 0.78, 1.0),
    "Tire_RL": ((0.08, 0.082, 0.09), 0.02, 0.78, 1.0),
    "Tire_RR": ((0.08, 0.082, 0.09), 0.02, 0.78, 1.0),
    "Rim_FL": ((0.88, 0.10, 0.10), 0.10, 0.30, 1.0),
    "Rim_FR": ((0.88, 0.10, 0.10), 0.10, 0.30, 1.0),
    "Rim_RL": ((0.88, 0.10, 0.10), 0.10, 0.30, 1.0),
    "Rim_RR": ((0.88, 0.10, 0.10), 0.10, 0.30, 1.0),
    "WheelNut_FL": ((0.08, 0.085, 0.095), 0.45, 0.38, 1.0),
    "WheelNut_FR": ((0.08, 0.085, 0.095), 0.45, 0.38, 1.0),
    "WheelNut_RL": ((0.08, 0.085, 0.095), 0.45, 0.38, 1.0),
    "WheelNut_RR": ((0.08, 0.085, 0.095), 0.45, 0.38, 1.0),
    "Screws_Steel": ((0.76, 0.78, 0.82), 0.90, 0.24, 1.0),
    "Screws_Black": ((0.14, 0.145, 0.16), 0.55, 0.36, 1.0),
    "Wires_Red": ((0.82, 0.11, 0.10), 0.02, 0.50, 1.0),
    "Wires_Black": ((0.07, 0.07, 0.08), 0.02, 0.55, 1.0),
    "ServoWire_Red": ((0.82, 0.11, 0.10), 0.02, 0.50, 1.0),
    "ServoWire_Black": ((0.07, 0.07, 0.08), 0.02, 0.55, 1.0),
    "ServoWire_White": ((0.88, 0.88, 0.86), 0.02, 0.50, 1.0),
    "BulletConnectors": ((0.88, 0.72, 0.22), 0.92, 0.22, 1.0),
    "HeatShrinkSleeves": ((0.86, 0.84, 0.72), 0.05, 0.35, 0.65),
}


# ---------------------------------------------------------------------------
# 1. chassis pan & moulded scale ruler markings
# ---------------------------------------------------------------------------
def make_chassis():
    curved = chaikin_open(P.CHASSIS_CURVED_HALF, 2)
    half = curved + P.CHASSIS_REAR_HALF
    full = mirror_half(half)
    pan = prism_xy(full, P.PLATE_Z0, P.PLATE_Z1)

    cuts = []
    # Integral bat-wing front apron holes (4 x M3)
    for x, y, r in P.FRONT_APRON_HOLES:
        cuts.append(cyl(r, 12.0, "z", (x, y, 11.0)))
    # Central 2 x 6 M3 grid
    for x in P.CENTER_HOLES_X:
        for sy in (-1, 1):
            cuts.append(cyl(P.CENTER_HOLE_R, 12.0, "z", (x, sy * P.CENTER_HOLES_Y, 11.0)))
    # 4 groups x 3 rows of transverse slots (fixed stadium_y)
    for x in P.SLOT_ROWS_X:
        for sy in (-1, 1):
            pts = stadium_y(x, sy * P.SLOT_CENTER_Y, P.SLOT_LENGTH, P.SLOT_WIDTH, n=8)
            cuts.append(prism_xy(pts, P.PLATE_Z0 - 2.0, P.PLATE_Z1 + 2.0))
    # Side M3 holes
    for x, y in P.SIDE_HOLES:
        for sy in (-1, 1):
            cuts.append(cyl(P.SIDE_HOLE_R, 12.0, "z", (x, sy * y, 11.0)))
    # Rear pod floor cutout slot ahead of bumper crossbar
    rx0, rx1, ry0, ry1 = P.REAR_FLOOR_SLOT
    cuts.append(prism_xy(rounded_rect(rx0, rx1, ry0, ry1, 1.8, 5), P.PLATE_Z0 - 2.0, P.PLATE_Z1 + 2.0))
    return cut_all(pan, cuts)


def make_ruler_marks():
    """Subtle moulded crosshair millimetre scale markings on pan top (Z = 13.0)."""
    z0, z1 = P.PLATE_Z1 - 0.02, P.PLATE_Z1 + 0.20
    segs = []
    # Longitudinal centerline spine: main deck + rear bay
    segs.append(prism_xy([(-58.0, -0.40), (92.0, -0.40), (92.0, 0.40), (-58.0, 0.40)], z0, z1))
    segs.append(prism_xy([(-108.0, -0.40), (-64.0, -0.40), (-64.0, 0.40), (-108.0, 0.40)], z0, z1))
    for x in range(-55, 91, 5):
        hlen = 4.2 if (x % 10 == 0) else 2.2
        segs.append(prism_xy([(x - 0.32, -hlen), (x + 0.32, -hlen), (x + 0.32, hlen), (x - 0.32, hlen)], z0, z1))
    for x in range(-105, -64, 5):
        hlen = 4.0 if (x % 10 == 0) else 2.0
        segs.append(prism_xy([(x - 0.32, -hlen), (x + 0.32, -hlen), (x + 0.32, hlen), (x - 0.32, hlen)], z0, z1))
    # Transverse line at X = -15.5 (cleanly centered between front and rear slot groups)
    tx = -15.5
    segs.append(prism_xy([(tx - 0.40, -61.0), (tx + 0.40, -61.0), (tx + 0.40, 61.0), (tx - 0.40, 61.0)], z0, z1))
    for y in range(-60, 61, 5):
        hlen = 4.0 if (y % 10 == 0) else 2.1
        segs.append(prism_xy([(tx - hlen, y - 0.32), (tx + hlen, y - 0.32), (tx + hlen, y + 0.32), (tx - hlen, y + 0.32)], z0, z1))
    return fuse_all(segs)


# ---------------------------------------------------------------------------
# 2. front bulkhead, vertical S-U400 servo tower & double-wishbone suspension
# ---------------------------------------------------------------------------
def make_servo_tower():
    """Authentic slim tall rectangular hoop frame housing S-U400 servo (top Z=78.5 mm)."""
    x0, x1 = P.SERVO_TOWER_X0, P.SERVO_TOWER_X1
    tw = x1 - x0
    xc = 0.5 * (x0 + x1)
    hy = P.SERVO_TOWER_HALF_Y
    zt = P.SERVO_TOWER_Z1
    # Outer vertical frame with rounded top corners
    outer_pts = rounded_rect(-hy, hy, P.PLATE_Z0, zt, 2.8, 6)
    outer = prism_yz(outer_pts, x0, x1).cut(box(tw + 4.0, 2 * hy + 4.0, 4.0, (xc, 0.0, 11.0)))
    # Lower mounting base flush at X = SERVO_TOWER_X0..SERVO_TOWER_X1 so lower servo flange bolts cleanly against X=120.5
    base = box(tw, 2 * hy, P.SERVO_WIN_Z0 - P.PLATE_Z1,
               (xc, 0.0, 0.5 * (P.PLATE_Z1 + P.SERVO_WIN_Z0)))
    tower = fuse_all([outer, base])
    # Slim rectangular opening matching official head-on photo (top bar 4.0 mm thick)
    win = prism_yz(
        rounded_rect(-P.SERVO_WIN_HALF_Y, P.SERVO_WIN_HALF_Y, P.SERVO_WIN_Z0, zt - 4.0, 1.5, 4),
        x0 - 3.0, x1 + 3.0
    )
    tower = cut_all(tower, [win])
    # Two distinctive hanging upper screw-ear tabs inside top opening (Z = 63..74.5)
    tabs = []
    for sy in (-1, 1):
        tabs.append(cyl(3.4, tw, "x", (xc, sy * P.SERVO_MOUNT_Y, P.SERVO_MOUNT_Z[1])))
        tabs.append(box(tw, 6.8, (zt - 3.8) - P.SERVO_MOUNT_Z[1],
                        (xc, sy * P.SERVO_MOUNT_Y, 0.5 * ((zt - 3.8) + P.SERVO_MOUNT_Z[1]))))
    # Subtle side gussets on lower base block (kept strictly at X >= 120.5)
    for sy in (-1, 1):
        tabs.append(box(10.0, 2.5, 8.5, (125.5, sy * (hy - 1.25), 17.25)))
    tower = fuse_all([tower] + tabs)
    # 4 x M3 horizontal mounting holes
    cuts = []
    for mz in P.SERVO_MOUNT_Z:
        for sy in (-1, 1):
            cuts.append(cyl(1.65, 36.0, "x", (xc, sy * P.SERVO_MOUNT_Y, mz)))
    return cut_all(tower, cuts)


def make_front_susp_tower(side: int):
    """Left/right inner bulkhead holding both longitudinal upper & lower hinge pins."""
    by = side * P.BULKHEAD_Y
    parts = []
    # Base rail resting on pan top (Z = 13.0..17.0)
    parts.append(box(32.5, 7.6, 4.0, (119.5, by, 15.0)))
    # Lower clevis pillars (leaving X = 106.5..125.5 open for lower arm sleeve)
    parts.append(box(6.0, 7.2, 13.0, (103.5, by, 19.5)))
    parts.append(box(6.0, 7.2, 13.0, (128.5, by, 19.5)))
    # Rounded bosses at lower hinge pin X = 103.5 and 128.5, Z = 20.5
    parts.append(cyl(4.0, 6.0, "x", (103.5, by, P.LOWER_PIN_Z)))
    parts.append(cyl(4.0, 6.0, "x", (128.5, by, P.LOWER_PIN_Z)))
    # Vertical side gusset connecting front lower pillar to front upper ear
    parts.append(box(4.8, 7.0, 22.0, (133.9, by, 28.0)))
    # Rear vertical column up to rear upper ear (clear of lower arm sleeve)
    parts.append(box(4.8, 7.0, 22.0, (105.0, by, 28.0)))
    # Upper ears flanking the upper arm sleeve + yellow caster clips (X = 107.25..131.75)
    for ex in (105.0, 133.9):
        parts.append(box(4.2, 7.2, 11.0, (ex, by, 36.0)))
        parts.append(cyl(4.2, 4.2, "x", (ex, by, P.UPPER_PIN_Z)))
    tower = fuse_all(parts)
    cuts = [
        cyl(1.55, 42.0, "x", (119.5, by, P.UPPER_PIN_Z)),
        cyl(1.55, 40.0, "x", (116.0, by, P.LOWER_PIN_Z)),
    ]
    return cut_all(tower, cuts)


def make_front_cross_bridge():
    """Tapered black crossbridge joining ServoTower sides to front suspension towers."""
    parts = []
    for s in (-1, 1):
        # Main horizontal bridge plate (Z = 37.8..42.5)
        pts = [
            (121.0, s * 13.4),
            (136.5, s * 13.4),
            (136.5, s * 39.2),
            (128.0, s * 39.2),
        ]
        if s < 0:
            pts = list(reversed(pts))
        parts.append(prism_xy(pts, 37.8, 42.5))
        # Tapered upper reinforcing rib along X = 132.2
        rib = prism_xy(
            [(130.8, s * 13.4), (133.6, s * 13.4), (133.2, s * 38.8), (131.2, s * 38.8)] if s > 0
            else [(131.2, s * 38.8), (133.2, s * 38.8), (133.6, s * 13.4), (130.8, s * 13.4)],
            42.5, 44.8
        )
        parts.append(rib)
        # Screw boss pad near outer end
        parts.append(cyl(3.8, 4.9, "z", (132.5, s * 35.0, 40.25)))
    bridge = fuse_all(parts)
    cuts = [cyl(1.65, 12.0, "z", (132.5, s * 35.0, 40.0)) for s in (-1, 1)]
    return cut_all(bridge, cuts)


def make_hinge_pin(x0, x1, y, z):
    pin = cyl(1.5, x1 - x0, "x", (0.5 * (x0 + x1), y, z))
    clips = [cyl(2.6, 0.8, "x", (x0 + 0.4, y, z)), cyl(2.6, 0.8, "x", (x1 - 0.4, y, z))]
    return fuse_all([pin] + clips)


def make_caster_clips(side: int):
    """Bright yellow-gold caster adjustment clips flanking the upper arm sleeve."""
    by = side * P.BULKHEAD_Y
    clips = []
    for cx in P.CASTER_CLIP_X:
        outer = cyl(P.CASTER_CLIP_OD / 2.0, P.CASTER_CLIP_W, "x", (cx, by, P.UPPER_PIN_Z))
        # Subtle C-clip notch on outer top edge
        notch = box(P.CASTER_CLIP_W + 1.0, 1.4, 2.2, (cx, by + side * 2.8, P.UPPER_PIN_Z + 1.4))
        bore = cyl(1.6, P.CASTER_CLIP_W + 2.0, "x", (cx, by, P.UPPER_PIN_Z))
        clips.append(cut_all(outer, [notch, bore]))
    return fuse_all(clips)


def make_upper_arm(side: int):
    """Horizontal rearward-swept triangular upper A-arm with lightening window."""
    by = side * P.BULKHEAD_Y
    sx0, sx1 = P.UPPER_SLEEVE_X0, P.UPPER_SLEEVE_X1
    sleeve = cyl(3.3, sx1 - sx0, "x", (0.5 * (sx0 + sx1), by, P.UPPER_PIN_Z))
    A = (sx1 - 0.6, by)
    B = (sx0 + 0.6, by)
    C = (P.UPPER_ARM_TIP_X, side * P.UPPER_ARM_TIP_Y)
    tri = [A, B, C] if side > 0 else [B, A, C]
    plate = prism_xy(tri, P.UPPER_PIN_Z - 2.3, P.UPPER_PIN_Z + 2.3)
    win = inset_triangle(tri[0], tri[1], tri[2], 3.1)
    plate = plate.cut(prism_xy(win, P.UPPER_PIN_Z - 4.0, P.UPPER_PIN_Z + 4.0))
    tip_boss = cyl(3.6, 5.2, "z", (C[0], C[1], P.UPPER_PIN_Z))
    arm = fuse_all([sleeve, plate, tip_boss])
    cuts = [
        cyl(1.58, sx1 - sx0 + 4.0, "x", (0.5 * (sx0 + sx1), by, P.UPPER_PIN_Z)),
        cyl(1.5, 10.0, "z", (C[0], C[1], P.UPPER_PIN_Z)),
    ]
    return cut_all(arm, cuts)


def make_upper_camber_link(side: int):
    """Threaded camber turnbuckle from upper A-arm tip to upper kingpin pivot ball."""
    p0 = (P.UPPER_ARM_TIP_X, side * (P.UPPER_ARM_TIP_Y - 0.5), P.UPPER_PIN_Z)
    p1 = (P.X_KINGPIN, side * P.Y_KINGPIN, P.Z_UPPER_BALL)
    shank = rod(p0, p1, 1.45)
    cup = sphere(3.6, p1).fuse(cyl(2.8, 3.6, "z", (p1[0], p1[1], p1[2] + 0.2)))
    neck_a = rod(p0, (p0[0] * 0.65 + p1[0] * 0.35, p0[1] * 0.65 + p1[1] * 0.35, p0[2] * 0.65 + p1[2] * 0.35), 2.1)
    return fuse_all([shank, cup, neck_a])


def make_lower_arm(side: int):
    """Horizontal lower A-arm from inner lower hinge pin to bottom of kingpin."""
    by = side * P.BULKHEAD_Y
    sx0, sx1 = P.LOWER_SLEEVE_X0, P.LOWER_SLEEVE_X1
    sleeve = cyl(3.3, sx1 - sx0, "x", (0.5 * (sx0 + sx1), by, P.LOWER_PIN_Z))
    A = (sx1 - 0.8, by)
    B = (sx0 + 0.8, by)
    C = (P.X_KINGPIN, side * P.Y_KINGPIN)
    tri = [A, B, C] if side > 0 else [B, A, C]
    plate = prism_xy(tri, P.LOWER_PIN_Z - 2.3, P.LOWER_PIN_Z + 2.3)
    win = inset_triangle(tri[0], tri[1], tri[2], 3.3)
    plate = plate.cut(prism_xy(win, P.LOWER_PIN_Z - 4.0, P.LOWER_PIN_Z + 4.0))
    eye = cyl(4.2, 5.0, "z", (C[0], C[1], P.LOWER_PIN_Z))
    arm = fuse_all([sleeve, plate, eye])
    cuts = [
        cyl(1.58, sx1 - sx0 + 4.0, "x", (0.5 * (sx0 + sx1), by, P.LOWER_PIN_Z)),
        cyl(1.58, 10.0, "z", (C[0], C[1], P.LOWER_PIN_Z)),
    ]
    return cut_all(arm, cuts)


def make_kingpin(side: int):
    kx, ky = P.X_KINGPIN, side * P.Y_KINGPIN
    shaft = cyl(P.KINGPIN_R, 43.2 - P.Z_KP_BOTTOM, "z", (kx, ky, 0.5 * (P.Z_KP_BOTTOM + 43.2)))
    nut = hex_prism(3.2, 2.2, "z", (kx, ky, P.Z_KP_BOTTOM + 1.1), math.pi / 6.0)
    upper_ball = sphere(2.85, (kx, ky, P.Z_UPPER_BALL))
    return fuse_all([shaft, nut, upper_ball])


def make_kingpin_spring(side: int):
    return helical_spring(P.X_KINGPIN, side * P.Y_KINGPIN,
                          P.SPRING_Z0, P.SPRING_Z1,
                          P.SPRING_MEAN_R, P.SPRING_WIRE_R,
                          P.SPRING_TURNS, segs_per_turn=12)


def make_knuckle(side: int):
    """Steering block in local frame centered on kingpin (0, 0, 0)."""
    parts = [
        # Vertical barrel sliding on kingpin above coil spring
        cyl(4.2, 10.3, "z", (0.0, 0.0, 32.35)),         # Z = 27.2..37.5
        # Horizontal wheel axle boss facing outboard
        cyl(4.4, 7.0, "y", (0.0, side * 3.5, P.WHEEL_Z)),
        # Rearward-inward lower sleeve drop + integral tapered steering arm
        cyl(3.9, 5.2, "z", (0.0, 0.0, 25.0)),           # Z = 22.4..27.6
    ]
    bx, by = -P.ARM_X, -side * P.ARM_Y
    L = math.hypot(bx, by)
    nx, ny = -by / L, bx / L
    arm_pts = [
        (nx * 3.0, ny * 3.0),
        (-nx * 3.0, -ny * 3.0),
        (bx - nx * 2.3, by - ny * 2.3),
        (bx + nx * 2.3, by + ny * 2.3),
    ]
    parts.append(prism_xy(arm_pts, P.Z_TIE - 2.0, P.Z_TIE + 2.0))
    parts.append(cyl(2.8, 4.4, "z", (bx, by, P.Z_TIE)))
    kn = fuse_all(parts)
    return cut_all(kn, [cyl(P.KINGPIN_R + 0.08, 40.0, "z", (0.0, 0.0, 28.0))])


def make_knuckle_ball(side: int):
    bx, by = -P.ARM_X, -side * P.ARM_Y
    return fuse_all([
        sphere(P.TIE_BALL_R, (bx, by, P.Z_TIE)),
        cyl(1.4, 4.2, "z", (bx, by, P.Z_TIE + 2.0)),
        hex_prism(2.5, 1.5, "z", (bx, by, P.Z_TIE + 3.2), math.pi / 6.0),
    ])


def make_front_stub_axle(side: int):
    """Chrome steel Ø4 mm front wheel stub axle in local knuckle frame."""
    return fuse_all([
        cyl(2.0, 22.5, "y", (0.0, side * 11.25, P.WHEEL_Z)),
        cyl(3.4, 3.0, "y", (0.0, side * 6.5, P.WHEEL_Z)),
    ])


# ---------------------------------------------------------------------------
# 3. stock vertical S-U400 servo, pendulum horn & 3D tie rods
# ---------------------------------------------------------------------------
def make_servo():
    """Matte black S-U400 servo mounted vertically inside ServoTower."""
    dx, dy, dz = P.SERVO_SIZE                         # 38.1, 20.0, 40.0
    x_front = 110.5                                   # spline face towards -X
    xc = x_front + dx / 2.0                           # 129.55
    zc = 42.0                                         # Z = 22.0..62.0
    body = box(dx, dy, dz, (xc, 0.0, zc))
    # Mounting flanges flush against REAR (-X) face of ServoTower (X = 117.5..120.5)
    flange_bot = box(3.0, dy, 7.0, (P.SERVO_FLANGE_X - 1.5, 0.0, 18.5))
    flange_top = box(3.0, dy, 7.0, (P.SERVO_FLANGE_X - 1.5, 0.0, 65.5))
    # Output shaft spline boss facing -X
    boss = cyl(5.6, 3.6, "x", (x_front - 1.8, 0.0, P.Z_SERVO_SHAFT))
    servo = fuse_all([body, flange_bot, flange_top, boss])
    cuts = []
    # Case parting seams
    for sz in (29.0, 54.0):
        cuts.append(box(dx + 1.0, dy + 1.0, 0.5, (xc, 0.0, sz)).cut(box(dx - 0.8, dy - 0.8, 0.8, (xc, 0.0, sz))))
    # Middle heatsink grooves along sides
    for hz in (37.0, 40.0, 43.0, 46.0):
        for sy in (-1, 1):
            cuts.append(box(20.0, 0.8, 1.0, (xc + 2.0, sy * (dy / 2.0), hz)))
    # 4 x M3 mounting holes
    for mz in P.SERVO_MOUNT_Z:
        for sy in (-1, 1):
            cuts.append(cyl(1.65, 10.0, "x", (P.SERVO_FLANGE_X - 1.5, sy * P.SERVO_MOUNT_Y, mz)))
    return cut_all(servo, cuts)


def make_servo_horn():
    """Brushed silver vertical pendulum horn (local origin at spline pivot)."""
    t = P.HORN_THICK
    R = P.HORN_R
    dy = P.SAVER_DY
    top = cyl(5.5, t + 0.6, "x", (0.0, 0.0, 0.0))
    # Tapered vertical bar widening to twin-ball foot
    pts = [
        (5.2, 0.0), (10.5, -R + 1.5), (10.5, -R - 2.6),
        (-10.5, -R - 2.6), (-10.5, -R + 1.5), (-5.2, 0.0),
    ]
    bar = prism_yz(pts, -t / 2.0, t / 2.0)
    foot_l = cyl(3.2, t, "x", (0.0, dy, -R))
    foot_r = cyl(3.2, t, "x", (0.0, -dy, -R))
    horn = fuse_all([top, bar, foot_l, foot_r])
    cuts = [
        cyl(2.0, 6.0, "x", (0.0, 0.0, 0.0)),
        cyl(1.4, 6.0, "x", (0.0, dy, -R)),
        cyl(1.4, 6.0, "x", (0.0, -dy, -R)),
        # Lightening window in upper middle of arm
        prism_yz([(-3.0, -8.5), (3.0, -8.5), (4.6, -20.5), (-4.6, -20.5)], -3.0, 3.0),
    ]
    return cut_all(horn, cuts)


def make_servo_horn_balls():
    """Twin ball studs + central spline screw on rear (-X) face of pendulum horn."""
    out = []
    for s in (-1, 1):
        out.append(sphere(P.TIE_BALL_R, (0.0, s * P.SAVER_DY, -P.HORN_R)))
        out.append(cyl(1.4, 3.6, "x", (1.8, s * P.SAVER_DY, -P.HORN_R)))
    # Central M3 spline retaining screw head on outer (-X) face of horn pivot
    out.append(cyl(2.8, 1.8, "x", (0.2, 0.0, 0.0)))
    return fuse_all(out)


def make_tie_rod():
    """Brass/steel threaded tie-rod shaft along local X centered at origin."""
    L = P.TIE_ROD_LEN
    shaft = cyl(P.TIE_ROD_R, L - 13.0, "x", (0.0, 0.0, 0.0))
    return shaft


def make_tie_rod_ends():
    """Pair of black nylon keyhole ball cups centered at local (+-L/2, 0, 0)."""
    half = P.TIE_ROD_LEN / 2.0
    parts = []
    for s in (-1, 1):
        cup_outer = cyl(3.7, 3.8, "z", (s * half, 0.0, 0.0))
        cup_bore = cyl(2.2, 6.0, "z", (s * half, 0.0, 0.0))
        cup = cup_outer.cut(cup_bore)
        shank = cyl(2.35, 7.2, "x", (s * (half - 5.2), 0.0, 0.0))
        parts.append(cup)
        parts.append(shank)
    return fuse_all(parts)


# ---------------------------------------------------------------------------
# 4. rear twin RS-380 drive pod (authentic open pod + split axles + 14T:64T)
# ---------------------------------------------------------------------------
def make_rear_motor_pod():
    parts = []
    # Two outer pod side plates at |Y| = 45..50 with arched ear + triangular lightening window
    side_outline = [
        (-122.0, 11.5), (-62.0, 11.5), (-62.0, 26.0),
        (-69.0, 48.0), (-75.0, 52.0), (-86.0, 52.0),
        (-92.0, 46.5), (-106.0, 46.5), (-113.0, 38.0),
        (-122.0, 20.0),
    ]
    for s in (-1, 1):
        y0, y1 = (P.POD_SIDE_Y0, P.POD_SIDE_Y1) if s > 0 else (-P.POD_SIDE_Y1, -P.POD_SIDE_Y0)
        plate = prism_xz(side_outline, y0, y1)
        ym = 0.5 * (y0 + y1)
        tri_win = [(-73.0, 44.0), (-85.5, 44.0), (-80.0, 49.0)]
        cuts = [
            cyl(P.BEARING_OD / 2.0 + 0.08, 12.0, "y", (P.X_REAR, ym, P.WHEEL_Z)),
            cyl(4.2, 12.0, "y", (P.MOTOR_CENTER_X, ym, P.MOTOR_Z)),
            prism_xz(tri_win, y0 - 2.0, y1 + 2.0),
        ]
        # 2 arcuate motor mount screw holes around motor shaft
        for ang in (-35.0, 145.0):
            a = math.radians(ang)
            cuts.append(cyl(1.65, 12.0, "y",
                            (P.MOTOR_CENTER_X + 8.0 * math.cos(a), ym, P.MOTOR_Z + 8.0 * math.sin(a))))
        parts.append(cut_all(plate, cuts))

    # Two inner axle bearing pedestals at |Y| = 18..24 (encasing OD 19 mm 6800ZZ bearing cleanly!)
    ped_r = 12.2
    ped_pts = [(P.X_REAR - ped_r, 11.5), (P.X_REAR + ped_r, 11.5), (P.X_REAR + ped_r, P.WHEEL_Z)]
    for k in range(13):
        a = math.pi * k / 12.0
        ped_pts.append((P.X_REAR + ped_r * math.cos(a), P.WHEEL_Z + ped_r * math.sin(a)))
    ped_pts.append((P.X_REAR - ped_r, P.WHEEL_Z))
    for s in (-1, 1):
        y0, y1 = (P.INNER_BEARING_Y0, P.INNER_BEARING_Y1) if s > 0 else (-P.INNER_BEARING_Y1, -P.INNER_BEARING_Y0)
        ped = prism_xz(ped_pts, y0, y1)
        ped = ped.cut(cyl(P.BEARING_OD / 2.0 + 0.08, 12.0, "y", (P.X_REAR, 0.5 * (y0 + y1), P.WHEEL_Z)))
        parts.append(ped)

    # Low curved motor cradle ribs sitting cleanly on floor under each RS-380
    for s in (-1, 1):
        for ry in (13.5, 38.5):
            rib = box(28.0, 3.0, 6.0, (P.MOTOR_CENTER_X, s * ry, 16.0))
            rib = rib.cut(cyl(P.MOTOR_RADIUS + 0.15, 6.0, "y", (P.MOTOR_CENTER_X, s * ry, P.MOTOR_Z)))
            parts.append(rib)

    # Molded rear bumper / crossbar framing the rear floor cutout slot
    parts.append(box(5.5, 100.0, 10.5, (-119.75, 0.0, 14.25)))
    return fuse_all(parts)


def make_motor():
    """Canonical +Y RS-380 silver stamped can (|Y| = 7.4..43.0, clear of endbell)."""
    y0 = P.MOTOR_Y_IN + 2.4
    yc = 0.5 * (y0 + P.MOTOR_Y_OUT)
    can = cyl(P.MOTOR_RADIUS, P.MOTOR_Y_OUT - y0, "y", (0.0, yc, 0.0))
    # Front bearing pilot boss facing outward
    pilot = cyl(5.0, 1.8, "y", (0.0, P.MOTOR_Y_OUT + 0.9, 0.0))
    can = fuse_all([can, pilot])
    # Top cooling vent slots matching real RS-380 photo
    cuts = []
    for dx in (-4.8, 4.8):
        for yoff in (12.0, 21.5):
            cuts.append(box(2.8, 6.2, 4.0, (dx, P.MOTOR_Y_IN + yoff, P.MOTOR_RADIUS - 0.5)))
    return cut_all(can, cuts)


def make_motor_endbell():
    """Dark inner endbell + inner core so stamped top cooling vents read dark."""
    bell = cyl(P.MOTOR_RADIUS - 0.5, 2.6, "y", (0.0, P.MOTOR_Y_IN + 1.3, 0.0))
    # Slightly smaller dark core inside can so cooling slots reveal dark stator shadow
    core = cyl(P.MOTOR_RADIUS - 2.0, P.MOTOR_LEN - 4.0, "y", (0.0, P.MOTOR_Y_IN + 2.0 + 0.5 * (P.MOTOR_LEN - 4.0), 0.0))
    return fuse_all([bell, core])


def make_motor_terminal():
    parts = []
    for dx in (-3.2, 3.2):
        parts.append(box(2.2, 3.5, 5.5, (dx, P.MOTOR_Y_IN - 1.2, 8.5)))
        parts.append(cyl(1.0, 2.4, "x", (dx + (1.8 if dx > 0 else -1.8), P.MOTOR_Y_IN - 1.8, 10.8)))
    return fuse_all(parts)


def make_motor_shaft():
    return cyl(P.MOTOR_SHAFT_R, P.MOTOR_SHAFT_END - P.MOTOR_Y_OUT, "y",
               (0.0, 0.5 * (P.MOTOR_Y_OUT + P.MOTOR_SHAFT_END), 0.0))


def make_rear_bearings():
    """Four 6800ZZ shielded ball bearings (OD 19, ID 10, W 5)."""
    out = []
    for s in (-1, 1):
        for by in P.BEARING_Y:
            cy = s * by
            outer = cyl(P.BEARING_OD / 2.0, P.BEARING_W, "y", (P.X_REAR, cy, P.WHEEL_Z))
            inner_cut = cyl(P.BEARING_ID / 2.0, P.BEARING_W + 2.0, "y", (P.X_REAR, cy, P.WHEEL_Z))
            # Recessed shield rings on both faces
            groove = []
            for fs in (-1, 1):
                g = cyl(P.BEARING_OD / 2.0 - 1.4, 0.8, "y", (P.X_REAR, cy + fs * (P.BEARING_W / 2.0 - 0.2), P.WHEEL_Z))
                g = g.cut(cyl(P.BEARING_ID / 2.0 + 1.5, 1.5, "y", (P.X_REAR, cy + fs * (P.BEARING_W / 2.0 - 0.2), P.WHEEL_Z)))
                groove.append(g)
            out.append(cut_all(outer, [inner_cut] + groove))
    return fuse_all(out)


def make_rear_axle(side: int):
    """Split stainless rear half-axle (|Y| = 16.5..85.0)."""
    parts = [
        cyl(P.REAR_AXLE_R, 35.0, "y", (P.X_REAR, side * 34.0, P.WHEEL_Z)),       # 16.5..51.5
        cyl(3.0, 33.5, "y", (P.X_REAR, side * 68.25, P.WHEEL_Z)),                # 51.5..85.0
        hex_prism(6.9, 4.0, "y", (P.X_REAR, side * 64.5, P.WHEEL_Z)),            # 12 mm wheel hex
    ]
    return fuse_all(parts)


def make_pinion():
    """Stepped brass 14T pinion in canonical +Y frame (gear at Y=55.5..61.5, collar at 51.0..55.5)."""
    w = P.PINION_GEAR_Y1 - P.PINION_GEAR_Y0
    ym = 0.5 * (P.PINION_GEAR_Y0 + P.PINION_GEAR_Y1)
    g = gear_shape(P.PINION_TEETH, P.GEAR_MODULE, w, P.MOTOR_SHAFT_R + 0.05)
    g = g.translated(Vector(0.0, ym, 0.0))
    collar_w = P.PINION_COLLAR_Y1 - P.PINION_COLLAR_Y0
    collar_ym = 0.5 * (P.PINION_COLLAR_Y0 + P.PINION_COLLAR_Y1)
    collar = cyl(5.25, collar_w, "y", (0.0, collar_ym, 0.0)).cut(cyl(P.MOTOR_SHAFT_R + 0.05, collar_w + 2.0, "y", (0.0, collar_ym, 0.0)))
    return fuse_all([g, collar])


def make_spur_gear():
    """Black moulded 64T spur gear in canonical +Y frame (teeth at 56.5..61.0, hub at 51.5..56.5)."""
    g = gear_shape(
        P.SPUR_TEETH, P.GEAR_MODULE, P.GEAR_WIDTH, 3.05,
        holes=[(10.5, math.radians(90 * k + 45)) for k in range(4)],
        hole_r=2.55,
        web_recess=0.9, web_r_in=6.8, web_r_out=15.6,
    )
    g = g.translated(Vector(0.0, P.SPUR_Y, 0.0))
    hub_w = P.SPUR_HUB_Y1 - P.SPUR_HUB_Y0
    hub_ym = 0.5 * (P.SPUR_HUB_Y0 + P.SPUR_HUB_Y1)
    hub = cyl(5.6, hub_w, "y", (0.0, hub_ym, 0.0)).cut(cyl(3.05, hub_w + 2.0, "y", (0.0, hub_ym, 0.0)))
    return fuse_all([g, hub])


# ---------------------------------------------------------------------------
# 5. detailed tyres, red 5-spoke rims & flanged M4 locknuts
# ---------------------------------------------------------------------------
def make_tire():
    """Ø64x27 mm rounded-shoulder sport tyre with swept directional V-tread."""
    prof = [
        (P.TIRE_INNER_RADIUS, -P.WHEEL_WIDTH / 2.0),
        (27.5, -P.WHEEL_WIDTH / 2.0),
        (30.4, -12.0),
        (31.7, -9.2),
        (32.0, -5.5),
        (32.0, 5.5),
        (31.7, 9.2),
        (30.4, 12.0),
        (27.5, P.WHEEL_WIDTH / 2.0),
        (P.TIRE_INNER_RADIUS, P.WHEEL_WIDTH / 2.0),
    ]
    pts = [Vector(r, y, 0) for r, y in prof]
    pts.append(pts[0])
    tire = Part.Face(Part.makePolygon(pts)).revolve(Vector(0, 0, 0), VY, 360)

    # Batch-cut circumferential channels + 20 swept directional V-groove pairs
    cuts = []
    # Center narrow water channel
    cuts.append(cyl(32.5, 1.3, "y", (0, 0, 0)).cut(cyl(30.6, 1.3, "y", (0, 0, 0))))
    for y in (-9.6, 9.6):
        cuts.append(cyl(32.5, 1.0, "y", (0, y, 0)).cut(cyl(30.9, 1.0, "y", (0, y, 0))))
    n_tread = 20
    for k in range(n_tread):
        ang = 360.0 / n_tread * k
        for side in (1, -1):
            # Inner swept groove segment + outer swept groove segment for curved rain-tyre look
            b1 = box(4.2, 8.2, 1.35, (31.8, side * 4.5, 0.0)).rotate(Vector(0, 0, 0), VX, 30.0 * side)
            b2 = box(4.4, 6.2, 1.25, (31.5, side * 10.6, -1.6)).rotate(Vector(0, 0, 0), VX, 16.0 * side)
            seg = b1.fuse(b2).rotate(Vector(0, 0, 0), VY, ang)
            cuts.append(seg)
    # Cut in two batches for fast OpenCASCADE boolean performance
    tire = cut_all(tire, cuts[:len(cuts) // 2])
    tire = cut_all(tire, cuts[len(cuts) // 2:])
    return tire


def make_rim(is_rear: bool = False):
    """Smooth 5-spoke star red rim (canonical left wheel: outboard = +Y)."""
    barrel = cyl(22.4, 24.5, "y", (0, -0.5, 0)).cut(cyl(19.6, 26.0, "y", (0, -0.5, 0)))
    lip_out = cyl(23.5, 3.8, "y", (0, 10.2, 0)).cut(cyl(20.0, 5.0, "y", (0, 10.2, 0)))
    lip_in = cyl(22.6, 2.2, "y", (0, -11.4, 0)).cut(cyl(19.5, 3.5, "y", (0, -11.4, 0)))
    if is_rear:
        # Deep-dish rear wheel: spokes set deeper at Y = -2.5..+2.8
        spoke_y0, spoke_y1 = -2.5, 2.8
        hub = cyl(7.4, 15.0, "y", (0, -3.5, 0))
    else:
        # Front wheel: spokes near outboard face at Y = +2.5..+8.2
        spoke_y0, spoke_y1 = 2.5, 8.2
        hub = cyl(6.4, 13.5, "y", (0, 1.2, 0))
    parts = [barrel, lip_out, lip_in, hub]
    for k in range(P.RIM_SPOKES):
        ang = 72.0 * k + 18.0
        pts = [(5.6, -2.8), (11.5, -3.5), (20.6, -4.4), (20.6, 4.4), (11.5, 3.5), (5.6, 2.8)]
        spoke = prism_xz(pts, spoke_y0, spoke_y1).rotate(Vector(0, 0, 0), VY, ang)
        parts.append(spoke)
    rim = fuse_all(parts)
    # Clean central axle bore only (no bogus 5-lug holes through hub)
    bore_r = 3.05 if is_rear else 2.1
    return cut_all(rim, [cyl(bore_r, 34.0, "y", (0, 0, 0))])


def make_wheel_nut(is_rear: bool = False):
    """Black M4 flanged hex wheel locknut in canonical left-wheel frame."""
    y_face = 4.0 if is_rear else 8.0
    flange = cyl(4.4, 1.2, "y", (0.0, y_face + 0.6, 0.0))
    hx = hex_prism(3.9, 3.8, "y", (0.0, y_face + 3.0, 0.0))
    nut = fuse_all([flange, hx])
    return cut_all(nut, [cyl(2.0, 8.0, "y", (0.0, y_face + 2.0, 0.0))])


# ---------------------------------------------------------------------------
# 6. wires, bullet connectors & fasteners
# ---------------------------------------------------------------------------
def make_wires():
    red, black, bullets, sleeves = [], [], [], []
    for s in (-1, 1):
        # Motor leads rise cleanly from inner RS-380 terminals (|Y| = 3.8, clear of motor can!)
        # then curve forward onto the deck with gold bullet connectors + translucent sleeves
        r_pts = [
            (P.MOTOR_CENTER_X - 3.2, s * 3.8, P.MOTOR_Z + 10.8),
            (-76.0, s * 4.5, 45.0),
            (-64.0, s * 10.0, 39.0),
            (-52.0, s * 18.0, 22.0),
            (-42.0, s * 22.5, 15.0),
            (-24.0, s * 25.0, 14.5),
        ]
        b_pts = [
            (P.MOTOR_CENTER_X + 3.2, s * 3.8, P.MOTOR_Z + 10.8),
            (-71.0, s * 5.0, 44.5),
            (-58.0, s * 12.5, 38.0),
            (-48.0, s * 22.0, 21.5),
            (-36.0, s * 27.5, 15.0),
            (-18.0, s * 30.0, 14.5),
        ]
        red.append(wire_tube(r_pts, 1.05))
        black.append(wire_tube(b_pts, 1.05))
        for p in (r_pts[-1], b_pts[-1]):
            bullets.append(cyl(1.6, 5.8, "x", (p[0] + 2.9, p[1], p[2])))
            sleeves.append(cyl(2.35, 8.5, "x", (p[0] + 1.8, p[1], p[2])))

    # Servo 3-wire ribbon (separate parts inside 03_SteeringAndServo so bare-kit hides them!)
    s_red, s_blk, s_wht = [], [], []
    for off, bucket in ((-1.0, s_red), (0.0, s_blk), (1.0, s_wht)):
        pts = [
            (148.6, off * 1.0, 52.0),
            (150.2, off * 1.0 + 3.5, 44.0),
            (146.5, off * 1.0 + 13.5, 29.0),
            (126.0, off * 1.0 + 21.0, 16.5),
            (92.0, off * 1.0 + 20.0, 14.0),
            (48.0, off * 1.0 + 18.0, 13.8),
        ]
        bucket.append(wire_tube(pts, 0.50))
    return (fuse_all(red), fuse_all(black),
            fuse_all(s_red), fuse_all(s_blk), fuse_all(s_wht),
            fuse_all(bullets), fuse_all(sleeves))


def make_screws():
    """Silver steel fasteners (chassis / crossbridge washers) and black M3 tower screws."""
    steel = []
    black = []
    # 2 black Phillips flange screws on front crossbridge
    for sy in (-1, 1):
        s = cyl(2.8, 1.9, "z", (132.5, sy * 35.0, 45.75))
        s = s.cut(box(3.4, 0.8, 1.5, (132.5, sy * 35.0, 46.5)))
        s = s.cut(box(0.8, 3.4, 1.5, (132.5, sy * 35.0, 46.5)))
        black.append(s)
    # 4 long black M3 servo mounting screws through ServoTower front face
    for mz in P.SERVO_MOUNT_Z:
        for sy in (-1, 1):
            head = cyl(2.7, 2.2, "x", (P.SERVO_TOWER_X1 + 1.1, sy * P.SERVO_MOUNT_Y, mz))
            head = head.cut(hex_prism(1.3, 1.8, "x", (P.SERVO_TOWER_X1 + 1.6, sy * P.SERVO_MOUNT_Y, mz)))
            black.append(head)
    # 4 steel M3 screws on rear motor side plates
    for s in (-1, 1):
        for ang in (-35.0, 145.0):
            a = math.radians(ang)
            mx = P.MOTOR_CENTER_X + 8.0 * math.cos(a)
            mz = P.MOTOR_Z + 8.0 * math.sin(a)
            steel.append(cyl(2.6, 1.8, "y", (mx, s * (P.POD_SIDE_Y1 + 0.9), mz)))
    # Front apron small mounting screw heads on lower kingpin/bulkhead pad (visual steel washers)
    for sy in (-1, 1):
        steel.append(cyl(2.7, 0.7, "z", (119.5, sy * P.BULKHEAD_Y, 17.35)))
    return fuse_all(steel), fuse_all(black)


# ---------------------------------------------------------------------------
# build, validate, interference-check & export
# ---------------------------------------------------------------------------
def build():
    t0 = time.time()
    doc = App.newDocument("Boshi_C1_Official")
    doc.Label = "BoshiweiLong_C1_Official_Reconstruction"
    doc.Comment = (
        "Official Boshi C1 4-wheel Ackermann car model: "
        "280x180x80 mm class, 200 mm wheelbase, 155 mm track, "
        "double-wishbone + kingpin coil-spring front suspension, "
        "vertical S-U400 servo tower, open rear twin RS-380 pod with 14T:64T gears."
    )

    objs = {}
    part_owner = {}
    groups = {}

    asm_mod_dir = os.path.join(os.path.dirname(os.path.dirname(Part.__file__)), "Mod", "Assembly")
    for p in ("/usr/lib/freecad/Mod/Assembly", asm_mod_dir):
        if os.path.isdir(p) and p not in sys.path:
            sys.path.insert(0, p)
    import JointObject

    asm = doc.addObject("Assembly::AssemblyObject", "Assembly")
    asm.Label = "Boshi_C1_Assembly"
    asm.Type = "Assembly"
    joint_group = asm.newObject("Assembly::JointGroup", "Joints")

    # 12 rigid App::Part bodies (ChassisBody grounded + 11 movable bodies)
    chassis_body = asm.newObject("App::Part", "ChassisBody")
    chassis_body.Label = "00_ChassisBody_Grounded"
    for gname in ("01_Chassis", "02_FrontSuspensionStatic", "03_ServoStatic",
                  "04_RearPodAndMotors", "06_FastenersAndWires"):
        g = doc.addObject("App::DocumentObjectGroup", gname)
        chassis_body.addObject(g)
        groups[gname] = g

    neutral = P.placements_for_state(0.0)
    horn_body = asm.newObject("App::Part", "ServoHornBody")
    horn_body.Label = "ServoHornBody"
    horn_body.Placement = Placement(Vector(P.HORN_X_MID, 0.0, P.Z_SERVO_SHAFT), Rotation())

    tierod_bodies = {}
    knuckle_bodies = {}
    fw_bodies = {}
    pinion_bodies = {}
    rw_bodies = {}
    for s, tag in ((1, "L"), (-1, "R")):
        tb = asm.newObject("App::Part", f"TieRod_{tag}_Body")
        tb.Label = f"TieRod_{tag}_Body"
        tb.Placement = make_placement(neutral[f"TieRod_{tag}"])
        tierod_bodies[tag] = tb

        kb = asm.newObject("App::Part", f"Knuckle_{tag}_Body")
        kb.Label = f"Knuckle_{tag}_Body"
        kb.Placement = Placement(Vector(P.X_KINGPIN, s * P.Y_KINGPIN, 0.0), Rotation())
        knuckle_bodies[tag] = kb

        fwb = asm.newObject("App::Part", f"FrontWheel_{tag}_Body")
        fwb.Label = f"FrontWheel_{tag}_Body"
        fwb.Placement = Placement(Vector(P.X_FRONT, s * P.HALF_TRACK, P.WHEEL_Z), Rotation())
        fw_bodies[tag] = fwb

        pb = asm.newObject("App::Part", f"Pinion_{tag}_Body")
        pb.Label = f"Pinion_{tag}_Body"
        pb.Placement = Placement(Vector(P.MOTOR_CENTER_X, s * P.SPUR_Y, P.MOTOR_Z), Rotation())
        pinion_bodies[tag] = pb

        rwb = asm.newObject("App::Part", f"RearWheel_{tag}_Body")
        rwb.Label = f"RearWheel_{tag}_Body"
        rwb.Placement = Placement(Vector(P.X_REAR, s * P.HALF_TRACK, P.WHEEL_Z), Rotation())
        rw_bodies[tag] = rwb

    part_meta = {}

    def add(name, label, shape, meta_group, owner_body=None, container=None, local_pl=None):
        if not shape.isValid():
            print("WARNING invalid shape before placement:", name)
        o = doc.addObject("Part::Feature", name)
        o.Label = label
        o.Shape = shape
        if local_pl is not None:
            o.Placement = local_pl
        col, met, rough, opa = MATS.get(name, ((0.5, 0.5, 0.5), 0.1, 0.5, 1.0))
        if App.GuiUp:
            try:
                o.ViewObject.ShapeColor = col
                o.ViewObject.LineColor = tuple(c * 0.55 for c in col)
                o.ViewObject.DisplayMode = "Flat Lines"
                o.ViewObject.Deviation = 0.05
                if opa < 1.0:
                    o.ViewObject.Transparency = int((1.0 - opa) * 100)
            except Exception:
                pass
        owner = owner_body if owner_body is not None else chassis_body
        target = container if container is not None else owner
        target.addObject(o)
        objs[name] = o
        part_owner[name] = owner
        part_meta[name] = {
            "group": meta_group, "color": list(col),
            "metallic": met, "roughness": rough, "opacity": opa,
        }
        return o

    print("1/6 chassis...")
    add("ChassisPan", "C1_ChassisPan_FlatMoulded", make_chassis(), "01_Chassis", chassis_body, groups["01_Chassis"])
    add("ChassisRulerMarks", "C1_ScaleRulerMarkings", make_ruler_marks(), "01_Chassis", chassis_body, groups["01_Chassis"])

    print("2/6 front suspension & bulkhead...")
    add("ServoTower", "C1_ServoTower_Vertical", make_servo_tower(), "02_FrontSuspension", chassis_body, groups["02_FrontSuspensionStatic"])
    add("FrontCrossBridge", "C1_FrontCrossBridge", make_front_cross_bridge(), "02_FrontSuspension", chassis_body, groups["02_FrontSuspensionStatic"])
    for s, tag in ((1, "L"), (-1, "R")):
        add(f"FrontSuspTower_{tag}", f"C1_FrontSuspTower_{tag}", make_front_susp_tower(s), "02_FrontSuspension", chassis_body, groups["02_FrontSuspensionStatic"])
        add(f"UpperHingePin_{tag}", f"C1_UpperHingePin_{tag}",
            make_hinge_pin(P.UPPER_PIN_X0, P.UPPER_PIN_X1, s * P.BULKHEAD_Y, P.UPPER_PIN_Z), "02_FrontSuspension", chassis_body, groups["02_FrontSuspensionStatic"])
        add(f"LowerHingePin_{tag}", f"C1_LowerHingePin_{tag}",
            make_hinge_pin(P.LOWER_PIN_X0, P.LOWER_PIN_X1, s * P.BULKHEAD_Y, P.LOWER_PIN_Z), "02_FrontSuspension", chassis_body, groups["02_FrontSuspensionStatic"])
        add(f"CasterClips_{tag}", f"C1_CasterClips_Yellow_{tag}", make_caster_clips(s), "02_FrontSuspension", chassis_body, groups["02_FrontSuspensionStatic"])
        add(f"UpperArm_{tag}", f"C1_UpperArm_{tag}", make_upper_arm(s), "02_FrontSuspension", chassis_body, groups["02_FrontSuspensionStatic"])
        add(f"UpperCamberLink_{tag}", f"C1_UpperCamberLink_{tag}", make_upper_camber_link(s), "02_FrontSuspension", chassis_body, groups["02_FrontSuspensionStatic"])
        add(f"LowerArm_{tag}", f"C1_LowerArm_{tag}", make_lower_arm(s), "02_FrontSuspension", chassis_body, groups["02_FrontSuspensionStatic"])
        add(f"Kingpin_{tag}", f"C1_Kingpin_{tag}", make_kingpin(s), "02_FrontSuspension", chassis_body, groups["02_FrontSuspensionStatic"])
        add(f"KingpinSpring_{tag}", f"C1_KingpinSpring_{tag}", make_kingpin_spring(s), "02_FrontSuspension", chassis_body, groups["02_FrontSuspensionStatic"])
        # Movable knuckle parts live inside Knuckle_{L/R}_Body (local origin at kingpin!)
        add(f"Knuckle_{tag}", f"C1_SteeringKnuckle_{tag}", make_knuckle(s), "02_FrontSuspension", knuckle_bodies[tag])
        add(f"KnuckleBall_{tag}", f"C1_KnuckleBallStud_{tag}", make_knuckle_ball(s), "02_FrontSuspension", knuckle_bodies[tag])
        add(f"FrontStubAxle_{tag}", f"C1_FrontStubAxle_{tag}", make_front_stub_axle(s), "02_FrontSuspension", knuckle_bodies[tag])

    print("3/6 servo & steering linkage...")
    add("SteeringServo", "C1_SteeringServo_SU400", make_servo(), "03_SteeringAndServo", chassis_body, groups["03_ServoStatic"])
    add("ServoHorn", "C1_ServoHorn_Pendulum", make_servo_horn(), "03_SteeringAndServo", horn_body)
    add("ServoHornBalls", "C1_ServoHornBallStuds", make_servo_horn_balls(), "03_SteeringAndServo", horn_body,
        local_pl=Placement(Vector(P.X_HORN - P.HORN_X_MID, 0.0, 0.0), Rotation()))
    tr_shaft = make_tie_rod()
    tr_ends = make_tie_rod_ends()
    for tag in ("L", "R"):
        add(f"TieRod_{tag}", f"C1_TieRod_{tag}", tr_shaft.copy(), "03_SteeringAndServo", tierod_bodies[tag])
        add(f"TieRodEnds_{tag}", f"C1_TieRodBallCups_{tag}", tr_ends.copy(), "03_SteeringAndServo", tierod_bodies[tag])

    print("4/6 rear twin-motor drive pod...")
    add("RearMotorPod", "C1_RearMotorPod", make_rear_motor_pod(), "04_RearDrive", chassis_body, groups["04_RearPodAndMotors"])
    mot = make_motor()
    bell = make_motor_endbell()
    term = make_motor_terminal()
    shaft = make_motor_shaft()
    pinion_proto = make_pinion()
    spur_proto = make_spur_gear()
    # Exact tooth phasing in XZ plane:
    # FreeCAD Rotation(VY, deg) rotates +X towards -Z (right-hand rule about +Y).
    alpha_s = math.atan2(P.WHEEL_Z - P.MOTOR_Z, P.X_REAR - P.MOTOR_CENTER_X)
    alpha_to_motor = math.atan2(P.MOTOR_Z - P.WHEEL_Z, P.MOTOR_CENTER_X - P.X_REAR)
    pinion_deg_l = -math.degrees(alpha_s)
    spur_deg_l = -math.degrees(alpha_to_motor) + (180.0 / P.SPUR_TEETH)
    rz180 = Rotation(VZ, 180.0)
    for s, tag in ((1, "L"), (-1, "R")):
        yaw = 0.0 if s > 0 else math.pi
        m_pl = make_placement(("yaw_z", P.MOTOR_CENTER_X, 0.0, P.MOTOR_Z, yaw))
        add(f"RearMotor_{tag}", f"C1_RearMotor_RS380_{tag}", mot.copy(), "04_RearDrive", chassis_body, groups["04_RearPodAndMotors"], m_pl)
        add(f"MotorEndBell_{tag}", f"C1_MotorEndBell_{tag}", bell.copy(), "04_RearDrive", chassis_body, groups["04_RearPodAndMotors"], m_pl)
        add(f"MotorTerminal_{tag}", f"C1_MotorTerminal_{tag}", term.copy(), "04_RearDrive", chassis_body, groups["04_RearPodAndMotors"], m_pl)
        if s > 0:
            sh_pl = Placement(Vector(0.0, -P.SPUR_Y, 0.0), Rotation())
            pin_pl = Placement(Vector(0.0, -P.SPUR_Y, 0.0), Rotation(VY, pinion_deg_l))
            spur_pl = Placement(Vector(0.0, -P.HALF_TRACK, 0.0), Rotation(VY, spur_deg_l))
        else:
            sh_pl = Placement(Vector(0.0, +P.SPUR_Y, 0.0), rz180)
            pin_pl = Placement(Vector(0.0, +P.SPUR_Y, 0.0), Rotation(VY, pinion_deg_l).multiply(rz180))
            spur_pl = Placement(Vector(0.0, +P.HALF_TRACK, 0.0), Rotation(VY, spur_deg_l).multiply(rz180))
        add(f"MotorShaft_{tag}", f"C1_MotorShaft_{tag}", shaft.copy(), "04_RearDrive", pinion_bodies[tag], local_pl=sh_pl)
        add(f"Pinion_{tag}", f"C1_BrassPinion_14T_{tag}", pinion_proto.copy(), "04_RearDrive", pinion_bodies[tag], local_pl=pin_pl)
        add(f"SpurGear_{tag}", f"C1_SpurGear_64T_{tag}", spur_proto.copy(), "04_RearDrive", rw_bodies[tag], local_pl=spur_pl)
        add(f"RearAxle_{tag}", f"C1_RearHalfAxle_{tag}", make_rear_axle(s), "04_RearDrive", rw_bodies[tag],
            local_pl=Placement(Vector(-P.X_REAR, -s * P.HALF_TRACK, -P.WHEEL_Z), Rotation()))
    add("RearBearings", "C1_RearBearings_6800ZZ_x4", make_rear_bearings(), "04_RearDrive", chassis_body, groups["04_RearPodAndMotors"])

    print("5/6 wheels & tyres...")
    tire = make_tire()
    rim_f = make_rim(is_rear=False)
    rim_r = make_rim(is_rear=True)
    nut_f = make_wheel_nut(is_rear=False)
    nut_r = make_wheel_nut(is_rear=True)
    for tag, body, is_right in (("FL", fw_bodies["L"], False), ("FR", fw_bodies["R"], True)):
        wpl = Placement(Vector(), rz180) if is_right else Placement()
        add(f"Tire_{tag}", f"C1_Tire_64x27_{tag}", tire.copy(), "05_WheelsAndTires", body, local_pl=wpl)
        add(f"Rim_{tag}", f"C1_Rim_Red5Spoke_F_{tag}", rim_f.copy(), "05_WheelsAndTires", body, local_pl=wpl)
        add(f"WheelNut_{tag}", f"C1_WheelNut_M4_{tag}", nut_f.copy(), "05_WheelsAndTires", body, local_pl=wpl)
    for tag, body, is_right in (("RL", rw_bodies["L"], False), ("RR", rw_bodies["R"], True)):
        wpl = Placement(Vector(), rz180) if is_right else Placement()
        add(f"Tire_{tag}", f"C1_Tire_64x27_{tag}", tire.copy(), "05_WheelsAndTires", body, local_pl=wpl)
        add(f"Rim_{tag}", f"C1_Rim_Red5Spoke_R_{tag}", rim_r.copy(), "05_WheelsAndTires", body, local_pl=wpl)
        add(f"WheelNut_{tag}", f"C1_WheelNut_M4_{tag}", nut_r.copy(), "05_WheelsAndTires", body, local_pl=wpl)

    print("6/6 fasteners & wires...")
    sc_steel, sc_black = make_screws()
    add("Screws_Steel", "C1_Screws_Steel", sc_steel, "06_FastenersAndWires", chassis_body, groups["06_FastenersAndWires"])
    add("Screws_Black", "C1_Screws_Black", sc_black, "06_FastenersAndWires", chassis_body, groups["06_FastenersAndWires"])
    wr, wb, swr, swb, sww, bul, slv = make_wires()
    add("Wires_Red", "C1_MotorWires_Red", wr, "06_FastenersAndWires", chassis_body, groups["06_FastenersAndWires"])
    add("Wires_Black", "C1_MotorWires_Black", wb, "06_FastenersAndWires", chassis_body, groups["06_FastenersAndWires"])
    add("ServoWire_Red", "C1_ServoWire_Red", swr, "03_SteeringAndServo", chassis_body, groups["03_ServoStatic"])
    add("ServoWire_Black", "C1_ServoWire_Black", swb, "03_SteeringAndServo", chassis_body, groups["03_ServoStatic"])
    add("ServoWire_White", "C1_ServoWire_White", sww, "03_SteeringAndServo", chassis_body, groups["03_ServoStatic"])
    add("BulletConnectors", "C1_BulletConnectors_Gold", bul, "06_FastenersAndWires", chassis_body, groups["06_FastenersAndWires"])
    add("HeatShrinkSleeves", "C1_HeatShrinkSleeves", slv, "06_FastenersAndWires", chassis_body, groups["06_FastenersAndWires"])

    # ---------------- Native FreeCAD Assembly joints (16 joints) ----------------
    print("Adding native Assembly joints...")
    gnd = joint_group.newObject("App::FeaturePython", "Ground_Chassis")
    JointObject.GroundedJoint(gnd, chassis_body)
    if App.GuiUp:
        try:
            JointObject.ViewProviderGroundedJoint(gnd.ViewObject)
            gnd.ViewObject.Visibility = False
        except Exception:
            pass

    def add_joint(jname, jtype, p1, plc1, p2, plc2):
        j = joint_group.newObject("App::FeaturePython", jname)
        JointObject.Joint(j, JointObject.JointTypes.index(jtype))
        j.Detach1 = True
        j.Detach2 = True
        j.Reference1 = (p1, [""])
        j.Reference2 = (p2, [""])
        j.Placement1 = plc1
        j.Placement2 = plc2
        if App.GuiUp:
            try:
                JointObject.ViewProviderJoint(j.ViewObject)
                j.ViewObject.Visibility = False
            except Exception:
                pass
        return j

    rot_Z_to_X = Rotation(VY, 90.0)
    rot_Z_to_Y = Rotation(VX, -90.0)
    j_horn = add_joint("J_ServoHorn", "Revolute",
                       chassis_body, Placement(Vector(P.HORN_X_MID, 0.0, P.Z_SERVO_SHAFT), rot_Z_to_X),
                       horn_body, Placement(Vector(), rot_Z_to_X))
    j_horn.EnableAngleMin = True
    j_horn.AngleMin = -math.degrees(P.PHI_MAX)
    j_horn.EnableAngleMax = True
    j_horn.AngleMax = math.degrees(P.PHI_MAX)

    half_tie = P.TIE_ROD_LEN / 2.0
    dx_ball = P.X_HORN - P.HORN_X_MID
    for s, tag in ((1, "L"), (-1, "R")):
        jk = add_joint(f"J_Kingpin_{tag}", "Revolute",
                       chassis_body, Placement(Vector(P.X_KINGPIN, s * P.Y_KINGPIN, 0.0), Rotation()),
                       knuckle_bodies[tag], Placement())
        jk.EnableAngleMin = True
        jk.AngleMin = -30.0
        jk.EnableAngleMax = True
        jk.AngleMax = 30.0
        add_joint(f"J_Ball_Horn_{tag}", "Ball",
                  horn_body, Placement(Vector(dx_ball, s * P.SAVER_DY, -P.HORN_R), Rotation()),
                  tierod_bodies[tag], Placement(Vector(-half_tie, 0.0, 0.0), Rotation()))
        add_joint(f"J_Ball_Knuckle_{tag}", "Ball",
                  knuckle_bodies[tag], Placement(Vector(-P.ARM_X, -s * P.ARM_Y, P.Z_TIE), Rotation()),
                  tierod_bodies[tag], Placement(Vector(+half_tie, 0.0, 0.0), Rotation()))
        add_joint(f"J_FrontWheel_{tag}", "Revolute",
                  knuckle_bodies[tag], Placement(Vector(P.WHEEL_FRONT_DX, s * P.WHEEL_FRONT_DY, P.WHEEL_Z), rot_Z_to_Y),
                  fw_bodies[tag], Placement(Vector(), rot_Z_to_Y))
        add_joint(f"J_Pinion_{tag}", "Revolute",
                  chassis_body, Placement(Vector(P.MOTOR_CENTER_X, s * P.SPUR_Y, P.MOTOR_Z), rot_Z_to_Y),
                  pinion_bodies[tag], Placement(Vector(), rot_Z_to_Y))
        add_joint(f"J_RearWheel_{tag}", "Revolute",
                  chassis_body, Placement(Vector(P.X_REAR, s * P.HALF_TRACK, P.WHEEL_Z), rot_Z_to_Y),
                  rw_bodies[tag], Placement(Vector(), rot_Z_to_Y))
        jg = add_joint(f"J_Gear_{tag}", "Gears",
                       pinion_bodies[tag], Placement(Vector(), rot_Z_to_Y),
                       rw_bodies[tag], Placement(Vector(), rot_Z_to_Y))
        jg.Distance = P.PINION_R
        jg.Distance2 = P.SPUR_R

    doc.recompute()

    # ---------------- verify native OndselSolver kinematics ----------------
    rc_neutral = asm.solve()
    print(f"ASSEMBLY neutral solve rc={rc_neutral}")
    # Test full left lock by locking horn temporarily at -PHI_MAX about X
    saved_pls = {b.Name: b.Placement.copy() for b in (
        horn_body, tierod_bodies["L"], tierod_bodies["R"],
        knuckle_bodies["L"], knuckle_bodies["R"],
        fw_bodies["L"], fw_bodies["R"],
        pinion_bodies["L"], pinion_bodies["R"],
        rw_bodies["L"], rw_bodies["R"],
    )}
    horn_body.Placement = Placement(Vector(P.HORN_X_MID, 0.0, P.Z_SERVO_SHAFT),
                                    Rotation(VX, -math.degrees(P.PHI_MAX)))
    tmp_lock = joint_group.newObject("App::FeaturePython", "_TmpHornLock")
    JointObject.GroundedJoint(tmp_lock, horn_body)
    doc.recompute()
    rc_steer = asm.solve()
    knL_deg = knuckle_bodies["L"].Placement.Rotation.toEuler()[0]
    knR_deg = knuckle_bodies["R"].Placement.Rotation.toEuler()[0]
    fwL_deg = fw_bodies["L"].Placement.Rotation.toEuler()[0]
    fwR_deg = fw_bodies["R"].Placement.Rotation.toEuler()[0]
    print(f"ASSEMBLY full-left solve rc={rc_steer}  Knuckle=({knL_deg:+.2f}, {knR_deg:+.2f})  FrontWheel=({fwL_deg:+.2f}, {fwR_deg:+.2f})")
    doc.removeObject(tmp_lock.Name)
    for b_nm, b_pl in saved_pls.items():
        doc.getObject(b_nm).Placement = b_pl
    doc.recompute()
    rc_reset = asm.solve()
    print(f"ASSEMBLY reset solve rc={rc_reset}")

    # ---------------- validity, volume & global-shape helpers ----------------
    def world_shape(nm):
        o = objs[nm]
        b = part_owner[nm]
        sh = o.Shape.copy()
        sh.Placement = b.Placement.multiply(o.Placement)
        return sh

    invalid = [n for n, o in objs.items() if not o.Shape.isValid()]
    zero_vol = [n for n, o in objs.items() if o.Shape.Volume <= 0.0]
    print(f"PARTS={len(objs)}  INVALID={invalid}  ZERO_VOL={zero_vol}")

    # ---------------- 41-state envelope sweep & 3D interference check ----------------
    def apply_bodies(u):
        st_b = P.solve_steering_with_bump(u, 0.0, 0.0)
        for b_nm, pose in st_b["poses"].items():
            doc.getObject(b_nm).Placement = make_placement(pose)
        doc.recompute()

    def bbox():
        v = [1e9, -1e9, 1e9, -1e9, 1e9, -1e9]
        for nm in objs:
            b = world_shape(nm).BoundBox
            v[0] = min(v[0], b.XMin)
            v[1] = max(v[1], b.XMax)
            v[2] = min(v[2], b.YMin)
            v[3] = max(v[3], b.YMax)
            v[4] = min(v[4], b.ZMin)
            v[5] = max(v[5], b.ZMax)
        return v

    gear_checks = {}
    for tag in ("L", "R"):
        gv = world_shape(f"Pinion_{tag}").common(world_shape(f"SpurGear_{tag}")).Volume
        gear_checks[f"Pinion_{tag}_vs_SpurGear_{tag}"] = round(float(gv), 4)
        tv = world_shape(f"SpurGear_{tag}").common(world_shape(f"Tire_R{tag}")).Volume
        gear_checks[f"SpurGear_{tag}_vs_Tire_R{tag}"] = round(float(tv), 4)
        pv = world_shape(f"SpurGear_{tag}").common(world_shape("RearMotorPod")).Volume
        gear_checks[f"SpurGear_{tag}_vs_RearMotorPod"] = round(float(pv), 4)

    interferences = dict(gear_checks)
    interferences["SteeringServo_vs_ServoTower"] = round(
        float(world_shape("SteeringServo").common(world_shape("ServoTower")).Volume), 4
    )

    for u_chk in (0.0, 1.0, -1.0):
        apply_bodies(u_chk)
        tag_u = f"u{u_chk:+.0f}"
        for s_tag in ("L", "R"):
            tire_sh = world_shape(f"Tire_F{s_tag}")
            for other in ("ChassisPan", f"FrontSuspTower_{s_tag}", f"UpperArm_{s_tag}",
                          f"LowerArm_{s_tag}", "ServoTower"):
                cv = tire_sh.common(world_shape(other)).Volume
                if cv > 0.05:
                    interferences[f"{tag_u}_Tire_F{s_tag}_vs_{other}"] = round(float(cv), 3)
            rod_sh = world_shape(f"TieRod_{s_tag}")
            for other in (f"FrontSuspTower_{s_tag}", "ChassisPan", f"LowerArm_{s_tag}", f"UpperArm_{s_tag}"):
                cv = rod_sh.common(world_shape(other)).Volume
                if cv > 0.05:
                    interferences[f"{tag_u}_TieRod_{s_tag}_vs_{other}"] = round(float(cv), 3)

    apply_bodies(0.0)
    st = bbox()
    mx = list(st)
    max_res = 0.0
    for i in range(-20, 21):
        u = i / 20.0
        apply_bodies(u)
        max_res = max(max_res, P.steering_state(u)["max_residual_mm"])
        v = bbox()
        for k in (0, 2, 4):
            mx[k] = min(mx[k], v[k])
        for k in (1, 3, 5):
            mx[k] = max(mx[k], v[k])
    apply_bodies(0.0)

    env = {
        "straight": {"x": round(st[1] - st[0], 2), "y": round(st[3] - st[2], 2), "z": round(st[5] - st[4], 2)},
        "sweep": {"x": round(mx[1] - mx[0], 2), "y": round(mx[3] - mx[2], 2), "z": round(mx[5] - mx[4], 2)},
        "bbox": {"xmin": round(mx[0], 2), "xmax": round(mx[1], 2), "ymin": round(mx[2], 2),
                 "ymax": round(mx[3], 2), "zmin": round(mx[4], 2), "zmax": round(mx[5], 2)},
        "parts": len(objs),
        "bodies": 12,
        "joints": len(joint_group.Group),
        "asm_solve_neutral_rc": rc_neutral,
        "asm_solve_steer_rc": rc_steer,
        "asm_solve_steer_angles_deg": {
            "knuckle_L": round(knL_deg, 3), "knuckle_R": round(knR_deg, 3),
            "front_wheel_L": round(fwL_deg, 3), "front_wheel_R": round(fwR_deg, 3),
        },
        "invalid": invalid,
        "zero_vol": zero_vol,
        "max_tie_rod_residual_mm": max_res,
        "interferences": interferences,
    }
    with open(os.path.join(OUT, "envelope.json"), "w") as f:
        json.dump(env, f, indent=2)
    vols = {n: round(float(o.Shape.Volume), 2) for n, o in objs.items()}
    with open(os.path.join(OUT, "volumes.json"), "w") as f:
        json.dump(vols, f, indent=2)
    print("ENVELOPE straight:", env["straight"], "sweep:", env["sweep"])
    print("INTERFERENCES:", interferences)

    # ---------------- save FCStd, STEP, STL & per-part render meshes ----------------
    fcstd = os.path.join(OUT, "boshi_c1_official.FCStd")
    doc.saveAs(fcstd)
    print("SAVED", fcstd)

    import Import
    Import.export([asm], os.path.join(OUT, "boshi_c1_official.step"))

    moving_mesh_names = {
        "ServoHorn", "ServoHornBalls", "TieRod_L", "TieRod_R", "TieRodEnds_L", "TieRodEnds_R",
        "Knuckle_L", "Knuckle_R", "KnuckleBall_L", "KnuckleBall_R",
        "FrontStubAxle_L", "FrontStubAxle_R",
        "Tire_FL", "Tire_FR", "Rim_FL", "Rim_FR", "WheelNut_FL", "WheelNut_FR",
    }
    try:
        import MeshPart
        comp = Part.makeCompound([world_shape(nm) for nm in objs])
        mesh = MeshPart.meshFromShape(Shape=comp, LinearDeflection=0.12, AngularDeflection=0.28, Relative=False)
        mesh.write(os.path.join(OUT, "assembly.stl"))

        for f in os.listdir(MESH_DIR):
            if f.endswith(".stl"):
                os.remove(os.path.join(MESH_DIR, f))
        for nm, o in objs.items():
            if nm in moving_mesh_names:
                sh = o.Shape.copy()
                sh.Placement = Placement()
            else:
                sh = world_shape(nm)
            ld = 0.08 if ("Gear" in nm or "Pinion" in nm or "Spring" in nm or "Tire" in nm or "Caster" in nm) else 0.12
            m = MeshPart.meshFromShape(Shape=sh, LinearDeflection=ld, AngularDeflection=0.26, Relative=False)
            m.write(os.path.join(MESH_DIR, f"{nm}.stl"))
            part_meta[nm]["local_frame"] = nm in moving_mesh_names
        with open(os.path.join(OUT, "_render_parts.json"), "w") as f:
            json.dump(part_meta, f, indent=2)
    except Exception as e:
        print("STL/render-mesh export issue:", e)

    for f in os.listdir(OUT):
        if f.endswith(".FCBak"):
            os.remove(os.path.join(OUT, f))
    print(f"DONE in {time.time() - t0:.1f}s")


def main():
    build()
    if App.GuiUp:
        try:
            import FreeCADGui as Gui
            Gui.activeDocument().activeView().viewAxonometric()
            Gui.activeDocument().activeView().fitAll()
        except Exception:
            pass


if __name__ == "__main__":
    main()
elif __name__ == "build_c1" and any(os.path.basename(a) == "build_c1.py" for a in sys.argv):
    main()
