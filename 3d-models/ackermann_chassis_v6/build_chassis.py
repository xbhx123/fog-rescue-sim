"""Build the v5 Ackermann chassis in FreeCAD (雾境驰援 rule adaptation).

Based on v2/v3 running gear (double-wishbone suspension, 65 mm coil-over
shocks, dual 3650 rear brushless drive, dual-core-board architecture):
  * CENTRE: thin 7530 12 V PWM centrifugal blower (75 x 75 x 30 mm, bottom
    axial inlet, side exhaust into a 9 mm plenum) with top/bottom safety
    guards, directly UNDER the 5-inch shooting screen;
  * the screen lies HORIZONTALLY on a tray over the fan (ref 72 x 150 x 8.5 mm
    phone, 5 inch 16:9 active area 62 x 110 mm, face-up), inside an open-bottom
    matte-black light hood; a downward-looking camera hangs from the hood top
    at z=110..138 (lens to screen 49.5 mm, HFOV >= 96 deg);
  * BOTH ENDS stay free for PCBs: front deck = A control bay (H743 carrier
    93 x 63 + 4S battery), rear deck = B Loongson 2K0300 algorithm bay
    (93 x 63) + 2 motor ESCs + fan ESC + 5 V UBEC;
  * official envelope check 300 x 300 x 150 mm (height limit 150 mm).

Run headless:
    QT_QPA_PLATFORM=offscreen freecadcmd build_chassis.py

Outputs in ./outputs:
    ackermann_chassis_v6.FCStd, .step, assembly.stl, chassis_plate.stl
    envelope_check.json, volumes.json
"""

from __future__ import annotations

import json
import math
import os
import sys

import FreeCAD as App
import Part
from FreeCAD import Placement, Rotation, Vector

PROJECT_DIR = os.path.dirname(os.path.abspath(__file__)) if "__file__" in globals() else os.getcwd()
if PROJECT_DIR not in sys.path:
    sys.path.insert(0, PROJECT_DIR)

import importlib.util  # noqa: E402

_spec = importlib.util.spec_from_file_location("params_v6", os.path.join(PROJECT_DIR, "params.py"))
P = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(P)

OUT_DIR = os.path.join(PROJECT_DIR, "outputs")
os.makedirs(OUT_DIR, exist_ok=True)

VA = Vector(0, 0, 1)
VX = Vector(1, 0, 0)
VY = Vector(0, 1, 0)


# ---------------------------------------------------------------------------
# Geometry helpers (all shapes are built directly in local/world coordinates
# so their internal Placement stays identity)
# ---------------------------------------------------------------------------
def centered_box(sx, sy, sz, center=(0.0, 0.0, 0.0)):
    return Part.makeBox(sx, sy, sz,
                        Vector(center[0] - sx / 2.0, center[1] - sy / 2.0, center[2] - sz / 2.0))


def cylinder(radius, height, axis="z", center=(0.0, 0.0, 0.0)):
    d = {"x": VX, "y": VY, "z": VA}[axis]
    base = Vector(center[0] - d.x * height / 2.0,
                  center[1] - d.y * height / 2.0,
                  center[2] - d.z * height / 2.0)
    return Part.makeCylinder(radius, height, base, d)


def sphere(radius, center):
    return Part.makeSphere(radius, Vector(*center))


def fuse_all(shapes):
    out = shapes[0]
    for s in shapes[1:]:
        out = out.fuse(s)
    return out.removeSplitter()


def prism_xy(points_xy, z0, thickness):
    """Extrude a closed XY polygon along +Z."""
    pts = [Vector(x, y, z0) for x, y in points_xy]
    pts.append(pts[0])
    wire = Part.makePolygon(pts)
    face = Part.Face(wire)
    return face.extrude(Vector(0, 0, thickness))


def bar_xy(A, B, z, width, thickness):
    """Flat bar between two XY points, centered on height z."""
    ax, ay = A
    bx, by = B
    dx, dy = bx - ax, by - ay
    L = math.hypot(dx, dy)
    if L < 1e-9:
        raise ValueError("zero-length bar")
    nx, ny = -dy / L, dx / L
    hw = width / 2.0
    pts = [(ax + nx * hw, ay + ny * hw), (bx + nx * hw, by + ny * hw),
           (bx - nx * hw, by - ny * hw), (ax - nx * hw, ay - ny * hw)]
    return prism_xy(pts, z - thickness / 2.0, thickness)


def rod_between(A, B, radius, ball_radius=0.0):
    a, b = Vector(*A), Vector(*B)
    d = b - a
    L = d.Length
    d.normalize()
    rod = Part.makeCylinder(radius, L, a, d)
    if ball_radius > 0:
        rod = rod.fuse(Part.makeSphere(ball_radius, a)).fuse(Part.makeSphere(ball_radius, b))
    return rod


def pose_to_placement(pose):
    x, y, z, yaw = pose
    return Placement(Vector(x, y, z), Rotation(VA, math.degrees(yaw)))


def rotation_z_to(direction):
    d = Vector(*direction)
    d.normalize()
    axis = Vector(-d.y, d.x, 0.0)   # z_hat x d
    if axis.Length < 1e-9:
        if d.z > 0:
            return Rotation()
        return Rotation(Vector(1, 0, 0), 180.0)
    angle = math.degrees(math.acos(max(-1.0, min(1.0, d.z))))
    return Rotation(axis, angle)


def global_bbox(objs):
    inf = float("inf")
    vals = [inf, -inf, inf, -inf, inf, -inf]
    for obj in objs:
        bb = obj.Shape.BoundBox
        vals[0], vals[1] = min(vals[0], bb.XMin), max(vals[1], bb.XMax)
        vals[2], vals[3] = min(vals[2], bb.YMin), max(vals[3], bb.YMax)
        vals[4], vals[5] = min(vals[4], bb.ZMin), max(vals[5], bb.ZMax)
    return {"xmin": vals[0], "xmax": vals[1], "ymin": vals[2], "ymax": vals[3],
            "zmin": vals[4], "zmax": vals[5], "size_x": vals[1] - vals[0],
            "size_y": vals[3] - vals[2], "size_z": vals[5] - vals[4]}


# ---------------------------------------------------------------------------
# Part builders
# ---------------------------------------------------------------------------
def make_chassis_plate():
    plate = centered_box(P.PLATE_LENGTH, P.PLATE_WIDTH, P.PLATE_THICKNESS,
                         (0.0, 0.0, 0.5 * (P.PLATE_Z0 + P.PLATE_Z1)))
    cuts = []
    zc = 0.5 * (P.PLATE_Z0 + P.PLATE_Z1)
    # central thin-blower opening (square 77 x 77)
    cuts.append(centered_box(P.PLATE_FAN_HOLE, P.PLATE_FAN_HOLE, 20.0,
                             (P.FAN_X, P.FAN_Y, zc)))
    # spur gear clearance slots (gear dips below the plate top)
    for side in (+1, -1):
        yc = side * 0.5 * (P.GEAR_SLOT_Y0 + P.GEAR_SLOT_Y1)
        yw = P.GEAR_SLOT_Y1 - P.GEAR_SLOT_Y0
        cuts.append(centered_box(P.GEAR_SLOT_X1 - P.GEAR_SLOT_X0, yw, 20.0,
                                 (0.5 * (P.GEAR_SLOT_X0 + P.GEAR_SLOT_X1), yc, zc)))
    # lightening holes (8 x diameter 16 mm)
    for x, y in ((55.0, 35.0), (55.0, -35.0), (118.0, 38.0), (118.0, -38.0),
                 (-62.0, 35.0), (-62.0, -35.0), (-116.0, 35.0), (-116.0, -35.0)):
        cuts.append(cylinder(8.0, 20.0, "z", (x, y, zc)))
    return _cut_all(plate, cuts)


def _cut_all(base, tools):
    # cutting with a single fused tool is much faster than sequential cuts
    tool = tools[0]
    for t in tools[1:]:
        tool = tool.fuse(t)
    return base.cut(tool).removeSplitter()


def make_tire():
    outer = cylinder(P.WHEEL_RADIUS, P.WHEEL_WIDTH, "y", (0.0, 0.0, 0.0))
    bore = cylinder(P.TIRE_INNER_RADIUS, P.WHEEL_WIDTH + 20.0, "y", (0.0, 0.0, 0.0))
    tire = outer.cut(bore)
    for y in (-4.0, 4.0):
        ring_outer = cylinder(P.WHEEL_RADIUS + 2.0, 1.6, "y", (0.0, y, 0.0))
        ring_inner = cylinder(P.WHEEL_RADIUS - 1.0, 4.0, "y", (0.0, y, 0.0))
        tire = tire.cut(ring_outer.cut(ring_inner))
    return tire.removeSplitter()


def make_rim():
    rim = cylinder(P.RIM_RADIUS, P.RIM_WIDTH, "y", (0.0, 0.0, 0.0))
    holes = []
    for i in range(P.RIM_SPOKE_HOLE_COUNT):
        a = 2.0 * math.pi * i / P.RIM_SPOKE_HOLE_COUNT
        holes.append(cylinder(P.RIM_SPOKE_HOLE_RADIUS, P.RIM_WIDTH + 4.0, "y",
                              (P.RIM_SPOKE_HOLE_PCD_RADIUS * math.cos(a), 0.0,
                               P.RIM_SPOKE_HOLE_PCD_RADIUS * math.sin(a))))
    rim = _cut_all(rim, holes)
    hub = cylinder(P.RIM_HUB_RADIUS, P.RIM_HUB_WIDTH, "y", (0.0, 0.0, 0.0))
    return rim.fuse(hub).removeSplitter()


def make_gear(teeth, module, width, center_xz, y_center):
    """Simple 48P-style spur gear with trapezoidal teeth, axis along Y."""
    cx, cz = center_xz
    r_root = 0.5 * module * (teeth - 2.5)
    r_tip = 0.5 * module * (teeth + 2.0)
    step = 2.0 * math.pi / teeth
    pts2 = []
    for i in range(teeth):
        a = i * step
        for frac, rad in ((-0.38, r_root), (-0.22, r_root), (-0.12, r_tip),
                          (0.12, r_tip), (0.22, r_root), (0.38, r_root)):
            ang = a + frac * step
            pts2.append((cx + rad * math.cos(ang), cz + rad * math.sin(ang)))
    y0 = y_center - width / 2.0
    pts = [Vector(x, y0, z) for x, z in pts2]
    pts.append(pts[0])
    face = Part.Face(Part.makePolygon(pts))
    gear = face.extrude(Vector(0, width, 0))
    bore = cylinder(max(1.6, 0.12 * r_root), width + 4.0, "y", (cx, y_center, cz))
    return gear.cut(bore).removeSplitter()


def make_wishbone(x_axle, side, y_inner, z, dx, with_shock=False):
    """Printed A-arm: outer ball-joint boss + 2 inner hinge bosses + 2 legs."""
    outer = (x_axle, side * P.WISHBONE_OUTER_Y)
    in1 = (x_axle - dx, side * y_inner)
    in2 = (x_axle + dx, side * y_inner)
    parts = []
    # outer ball-joint boss (axis Z) and inner hinge bosses (axis X)
    parts.append(cylinder(P.ARM_OUTER_BOSS_RADIUS, P.WISHBONE_THICKNESS + 0.6, "z",
                          (outer[0], outer[1], z)))
    for p in (in1, in2):
        parts.append(cylinder(P.ARM_BOSS_RADIUS, 9.0, "x", (p[0], p[1], z)))
    # legs
    parts.append(bar_xy(outer, in1, z, P.ARM_LEG_WIDTH, P.WISHBONE_THICKNESS))
    parts.append(bar_xy(outer, in2, z, P.ARM_LEG_WIDTH, P.WISHBONE_THICKNESS))
    if with_shock:
        # cross brace between the legs + shock eye boss at y = +-86
        parts.append(centered_box(2.0 * dx * (14.0 / 34.0) + 10.0, 8.0, P.WISHBONE_THICKNESS,
                                  (x_axle, side * P.LOWER_SHOCK_Y, z)))
        parts.append(cylinder(2.3, 13.0, "x", (x_axle, side * P.LOWER_SHOCK_Y, z + 2.0)))
    arm = fuse_all(parts)
    holes = [cylinder(3.2, 14.0, "z", (outer[0], outer[1], z))]
    for p in (in1, in2):
        holes.append(cylinder(2.0, 20.0, "x", (p[0], p[1], z)))
    return _cut_all(arm, holes)


def make_lower_mount(x_pivot, side):
    blk = centered_box(*P.LOWER_MOUNT_SIZE, (x_pivot, side * P.LOWER_INNER_Y, P.LOWER_MOUNT_Z))
    pin = cylinder(1.8, 18.0, "x", (x_pivot, side * P.LOWER_INNER_Y, P.Z_LOW))
    return blk.fuse(pin).removeSplitter()


def make_front_tower(side):
    x0, x1 = P.FRONT_TOWER_X0, P.FRONT_TOWER_X1
    z0, z1 = P.FRONT_TOWER_Z0, P.FRONT_TOWER_Z1
    T = P.FRONT_TOWER_T
    yc = side * P.FRONT_TOWER_Y
    base = centered_box(x1 - x0, T, z1 - z0, (0.5 * (x0 + x1), yc, 0.5 * (z0 + z1)))
    # shock mounting tab on the outboard face
    base = base.fuse(centered_box(12.0, 8.0, 8.0,
                                  (P.X_FRONT, side * (P.FRONT_TOWER_Y + T / 2.0 + 2.0), 82.0)))
    cuts = []
    # tie-rod clearance slot (tie rod crosses this plane around x=80..90, z=34)
    cuts.append(centered_box(22.0, T + 4.0, 13.0, (85.0, yc, 34.0)))
    # lightening holes
    for x, z in ((80.0, 64.0), (120.0, 64.0)):
        cuts.append(cylinder(5.5, T + 4.0, "y", (x, yc, z)))
    # base fixing holes (M3, vertical)
    for x in (x0 + 5.0, x1 - 5.0):
        cuts.append(cylinder(1.7, 10.0, "z", (x, yc, z0 + 3.0)))
    plate = _cut_all(base, cuts)
    # upper-arm hinge pins at the outboard face where the A-arm bosses sit
    y_pin = side * P.UPPER_INNER_Y_FRONT
    pins = []
    for x in (P.X_FRONT - P.UPPER_INNER_DX, P.X_FRONT + P.UPPER_INNER_DX):
        pins.append(cylinder(1.8, 16.0, "x", (x, y_pin, P.Z_UP)))
    return fuse_all([plate] + pins)


def make_rear_tower(side):
    x0, x1 = P.REAR_TOWER_X0, P.REAR_TOWER_X1
    z0, z1 = P.REAR_TOWER_Z0, P.REAR_TOWER_Z1
    T = P.REAR_TOWER_T
    yc = side * P.REAR_TOWER_Y
    base = centered_box(x1 - x0, T, z1 - z0, (0.5 * (x0 + x1), yc, 0.5 * (z0 + z1)))
    base = base.fuse(centered_box(12.0, 8.0, 8.0,
                                  (P.X_REAR, side * (P.REAR_TOWER_Y + T / 2.0 + 2.0), 82.0)))
    cuts = []
    # 686 bearing bore for the output shaft
    cuts.append(cylinder(6.5, T + 4.0, "y", (P.X_REAR, yc, P.OUTPUT_Z)))
    # lightening holes
    for x, z in ((-116.0, 64.0), (-84.0, 64.0)):
        cuts.append(cylinder(5.5, T + 4.0, "y", (x, yc, z)))
    # base fixing holes
    for x in (x0 + 5.0, x1 - 5.0):
        cuts.append(cylinder(1.7, 10.0, "z", (x, yc, z0 + 3.0)))
    plate = _cut_all(base, cuts)
    y_pin = side * P.UPPER_INNER_Y_REAR
    pins = []
    for x in (P.X_REAR - P.UPPER_INNER_DX, P.X_REAR + P.UPPER_INNER_DX):
        pins.append(cylinder(1.8, 16.0, "x", (x, y_pin, P.Z_UP)))
    return fuse_all([plate] + pins)


def make_front_knuckle(side):
    """Local origin = kingpin axis at wheel-centre height z=32."""
    parts = []
    # barrel spans z = 19..48 (local -13..+16)
    parts.append(cylinder(P.KNUCKLE_BARREL_RADIUS, 29.0, "z", (0.0, 0.0, 1.5)))
    parts.append(cylinder(P.KNUCKLE_HUB_RADIUS, P.SCRUB_OFFSET, "y",
                          (0.0, side * P.SCRUB_OFFSET / 2.0, 0.0)))
    # steering arm to local B = (-ARM_DX, -side*ARM_DY, +2)
    b = (-P.ARM_DX, -side * P.ARM_DY, 2.0)
    parts.append(bar_xy((0.0, 0.0), (b[0], b[1]), b[2], P.STEERING_ARM_WIDTH, P.STEERING_ARM_HEIGHT))
    parts.append(cylinder(P.BALL_PIN_RADIUS, 8.0, "z", (b[0], b[1], b[2])))
    # ball joints at the top and bottom of the upright
    parts.append(sphere(4.1, (0.0, 0.0, -13.0)))
    parts.append(sphere(4.1, (0.0, 0.0, 16.0)))
    shape = fuse_all(parts)
    # lighten the barrel centre a little (cosmetic)
    return shape


def make_rear_upright(side):
    """Local origin = ball-joint axis at wheel-centre height z=32."""
    parts = []
    parts.append(cylinder(P.KNUCKLE_BARREL_RADIUS, 29.0, "z", (0.0, 0.0, 1.5)))
    # 608 bearing housing just inboard of the wheel
    parts.append(cylinder(10.0, 8.0, "y", (0.0, side * 2.0, 0.0)))
    # stub axle into the wheel hub
    parts.append(cylinder(4.0, 18.0, "y", (0.0, side * 13.0, 0.0)))
    # dogbone drive cup on the inboard side
    parts.append(cylinder(P.WHEEL_CUP_RADIUS, 6.0, "y", (0.0, -side * 3.0, 0.0)))
    parts.append(sphere(4.1, (0.0, 0.0, -13.0)))
    parts.append(sphere(4.1, (0.0, 0.0, 16.0)))
    return fuse_all(parts)


def make_tie_rod():
    half = P.TIE_ROD_LEN / 2.0
    rod = cylinder(P.TIE_ROD_RADIUS, P.TIE_ROD_LEN, "x", (0.0, 0.0, 0.0))
    b1 = Part.makeSphere(P.TIE_ROD_BALL_RADIUS, Vector(-half, 0.0, 0.0))
    b2 = Part.makeSphere(P.TIE_ROD_BALL_RADIUS, Vector(half, 0.0, 0.0))
    return rod.fuse(b1).fuse(b2).removeSplitter()


def make_rack():
    bar = centered_box(P.RACK_BAR_WIDTH_X, P.RACK_BAR_LENGTH, P.RACK_BAR_HEIGHT_Z)
    p1 = cylinder(P.RACK_JOINT_PIN_RADIUS, 8.0, "z", (0.0, P.RACK_HALF, 0.0))
    p2 = cylinder(P.RACK_JOINT_PIN_RADIUS, 8.0, "z", (0.0, -P.RACK_HALF, 0.0))
    # central vertical pin driven by the servo drag link (ball centre at local z=14 -> global z=48)
    pin = cylinder(P.RACK_INPUT_PIN_RADIUS, P.RACK_INPUT_LOCAL_Z + 1.0, "z",
                   (0.0, 0.0, 0.5 * (P.RACK_INPUT_LOCAL_Z + 1.0)))
    ball = sphere(P.RACK_INPUT_BALL_RADIUS, (0.0, 0.0, P.RACK_INPUT_LOCAL_Z))
    return bar.fuse(p1).fuse(p2).fuse(pin).fuse(ball).removeSplitter()


def make_motor(side):
    yc = side * P.MOTOR_HALF_SPACING_Y
    body = cylinder(P.MOTOR_RADIUS, P.MOTOR_LENGTH, "y", (P.MOTOR_X, yc, P.MOTOR_Z))
    # front bearing cap
    face_y = side * (P.MOTOR_HALF_SPACING_Y + P.MOTOR_LENGTH / 2.0)
    cap = cylinder(P.MOTOR_RADIUS - 2.0, 3.0, "y", (P.MOTOR_X, face_y + side * 1.0, P.MOTOR_Z))
    # shaft from motor face to the pinion plane
    shaft_len = abs(side * P.MOTOR_SHAFT_END_Y - face_y)
    shaft = cylinder(P.MOTOR_SHAFT_RADIUS, shaft_len, "y",
                     (P.MOTOR_X, 0.5 * (face_y + side * P.MOTOR_SHAFT_END_Y), P.MOTOR_Z))
    return fuse_all([body, cap, shaft])


def make_motor_plate(side):
    x0, x1 = P.MOTOR_PLATE_X0, P.MOTOR_PLATE_X1
    z0, z1 = P.MOTOR_PLATE_Z0, P.MOTOR_PLATE_Z1
    yc = side * P.MOTOR_PLATE_Y
    plate = centered_box(x1 - x0, P.MOTOR_PLATE_T, z1 - z0,
                         (0.5 * (x0 + x1), yc, 0.5 * (z0 + z1)))
    cuts = [cylinder(P.MOTOR_PLATE_HOLE_R, P.MOTOR_PLATE_T + 4.0, "y", (P.MOTOR_X, yc, P.MOTOR_Z))]
    for sx in (-1, 1):
        for sz in (-1, 1):
            cuts.append(cylinder(1.7, P.MOTOR_PLATE_T + 4.0, "y",
                                 (P.MOTOR_X + sx * P.MOTOR_MOUNT_X, yc,
                                  P.MOTOR_Z + sz * P.MOTOR_MOUNT_Z)))
    # lightening holes near the top
    for x in (x0 + 8.0, x1 - 8.0):
        cuts.append(cylinder(4.0, P.MOTOR_PLATE_T + 4.0, "y", (x, yc, z1 - 8.0)))
    return _cut_all(plate, cuts)


def make_drive_cup(side):
    y0 = side * 60.0
    y1 = side * 86.5
    shaft = cylinder(P.OUTPUT_SHAFT_RADIUS, abs(y1 - y0), "y",
                     (P.X_REAR, 0.5 * (y0 + y1), P.OUTPUT_Z))
    cup = cylinder(P.OUTPUT_CUP_RADIUS, P.OUTPUT_CUP_LENGTH, "y",
                   (P.X_REAR, side * P.OUTPUT_CUP_Y, P.OUTPUT_Z))
    return shaft.fuse(cup).removeSplitter()


def make_dogbone(side):
    A = (P.X_REAR, side * P.OUTPUT_CUP_Y, P.OUTPUT_Z)
    B = (P.X_REAR, side * P.WHEEL_CUP_Y, 32.0)
    return rod_between(A, B, 2.0, ball_radius=3.2).removeSplitter()


def shock_local_parts():
    """Return (body_shape, spring_shape) along local +Z from lower eye z=0 to upper eye z=65."""
    L = P.SHOCK_LEN
    eyes = [cylinder(3.2, 7.0, "x", (0.0, 0.0, 0.0)),
            cylinder(3.2, 7.0, "x", (0.0, 0.0, L))]
    body_parts = [
        cylinder(P.SHOCK_BODY_RADIUS, 27.0, "z", (0.0, 0.0, 18.5)),     # z 5..32
        cylinder(2.2, 30.5, "z", (0.0, 0.0, 47.25)),                    # shaft z 32..62.5
        cylinder(8.5, 2.0, "z", (0.0, 0.0, 11.0)),                      # lower perch
        cylinder(8.5, 2.0, "z", (0.0, 0.0, 46.0)),                      # upper retainer
    ] + eyes
    body = fuse_all(body_parts)
    rings = []
    n = 7
    for i in range(n):
        z = 13.0 + i * (31.0 / (n - 1))
        rings.append(Part.makeTorus(P.SHOCK_SPRING_RADIUS, P.SHOCK_WIRE_RADIUS,
                                    Vector(0.0, 0.0, z), VA))
    spring = fuse_all(rings)
    return body, spring


def shock_endpoints(x_axle, side, front=True):
    L = (x_axle, side * P.LOWER_SHOCK_Y, P.LOWER_SHOCK_Z)
    if front:
        U = (x_axle, side * P.UPPER_SHOCK_Y_FRONT, P.UPPER_SHOCK_Z_FRONT)
    else:
        U = (x_axle, side * P.UPPER_SHOCK_Y_REAR, P.UPPER_SHOCK_Z_REAR)
    return L, U


def shock_placement(L, U):
    d = (U[0] - L[0], U[1] - L[1], U[2] - L[2])
    return Placement(Vector(*L), rotation_z_to(d))


def make_blower_housing():
    """Thin 7530 blower housing: 75 x 75 x 30 mm, bottom inlet, +X side exhaust."""
    H = P.FAN_HOUSING
    h = P.FAN_Z1 - P.FAN_Z0
    housing = centered_box(H, H, h, (P.FAN_X, P.FAN_Y, P.FAN_ZC))
    # open-top rotor chamber leaving a 1 mm bottom plate
    chamber = cylinder(P.FAN_CHAMBER_R, h + 1.0, "z", (P.FAN_X, P.FAN_Y, 26.5))
    inlet = cylinder(P.FAN_INLET_R, 6.0, "z", (P.FAN_X, P.FAN_Y, 10.0))
    # tangential outlet cut through the +X side wall into the plenum
    outlet = centered_box(14.0, 2.0 * P.FAN_OUTLET_Y, P.FAN_OUTLET_Z[1] - P.FAN_OUTLET_Z[0],
                          (35.0, 0.0, 0.5 * (P.FAN_OUTLET_Z[0] + P.FAN_OUTLET_Z[1])))
    return _cut_all(housing, [chamber, inlet, outlet])


def make_blower_rotor():
    hub = cylinder(P.FAN_HUB_RADIUS, P.FAN_HUB_Z1 - P.FAN_HUB_Z0, "z",
                   (P.FAN_X, P.FAN_Y, 0.5 * (P.FAN_HUB_Z0 + P.FAN_HUB_Z1)))
    parts = [hub]
    blade_len = P.FAN_BLADE_R1 - P.FAN_BLADE_R0
    chord, thick = 6.0, 1.2
    for i in range(P.FAN_BLADES):
        ang = 360.0 * i / P.FAN_BLADES
        blade = Part.makeBox(blade_len, chord, thick,
                             Vector(P.FAN_BLADE_R0, -chord / 2.0, -thick / 2.0))
        blade.rotate(Vector(0, 0, 0), VX, P.FAN_ROTOR_PITCH_DEG)
        blade.rotate(Vector(0, 0, 0), VA, ang)
        blade.translate(Vector(P.FAN_X, P.FAN_Y, P.FAN_ROTOR_Z))
        parts.append(blade)
    return fuse_all(parts)


def make_blower_stator():
    core = cylinder(11.5, 8.0, "z", (P.FAN_X, P.FAN_Y, 17.0))     # z 13..21
    parts = [core]
    z0 = P.FAN_STATOR_Z[0]
    th = P.FAN_STATOR_Z[1] - P.FAN_STATOR_Z[0]
    for ang_deg in (0.0, 120.0, 240.0):
        a = math.radians(ang_deg)
        c, sn = math.cos(a), math.sin(a)
        rect = []
        for x, y in ((5.0, -2.0), (31.0, -2.0), (31.0, 2.0), (5.0, 2.0)):
            rect.append((P.FAN_X + x * c - y * sn, P.FAN_Y + x * sn + y * c))
        parts.append(prism_xy(rect, z0, th))
    return fuse_all(parts)


def make_fan_frame():
    """Printed reinforcement ring around the chassis blower opening (z 26..30)."""
    half = P.FAN_FRAME_SIZE / 2.0
    frame = centered_box(P.FAN_FRAME_SIZE, P.FAN_FRAME_SIZE, P.FAN_FRAME_Z1 - P.FAN_FRAME_Z0,
                         (P.FAN_X, P.FAN_Y, 0.5 * (P.FAN_FRAME_Z0 + P.FAN_FRAME_Z1)))
    hole = centered_box(P.PLATE_FAN_HOLE, P.PLATE_FAN_HOLE, 20.0,
                        (P.FAN_X, P.FAN_Y, 0.5 * (P.FAN_FRAME_Z0 + P.FAN_FRAME_Z1)))
    cuts = [hole]
    for sx in (-1, 1):
        for sy in (-1, 1):
            cuts.append(cylinder(1.7, 12.0, "z",
                                 (P.FAN_X + sx * (half - 5.0), P.FAN_Y + sy * (half - 5.0),
                                  0.5 * (P.FAN_FRAME_Z0 + P.FAN_FRAME_Z1))))
    return _cut_all(frame, cuts)


def make_fan_guard(z_center, spokes=None):
    """Concentric-ring + radial-spoke finger guard inside the 75 mm blower."""
    spokes = P.FAN_GUARD_SPOKES if spokes is None else spokes
    parts = [Part.makeTorus(rad, P.FAN_GUARD_RING_TUBE, Vector(0.0, 0.0, z_center), VA)
             for rad in P.FAN_GUARD_RING_RADII]
    parts.append(cylinder(4.0, 1.8, "z", (0.0, 0.0, z_center)))
    for i in range(spokes):
        a = 2.0 * math.pi * i / spokes
        c, sn = math.cos(a), math.sin(a)
        hw = P.FAN_GUARD_SPOKE_W / 2.0
        rect = []
        for x, y in ((3.0, -hw), (30.5, -hw), (30.5, hw), (3.0, hw)):
            rect.append((x * c - y * sn, x * sn + y * c))
        parts.append(prism_xy(rect, z_center - 0.9, 1.8))
    return fuse_all(parts)


def make_screen_stand():
    """Upright screen stand: 28 mm deep shelf + 2 pylons + 2 side clamps."""
    x0, x1, y0, y1, z0, z1 = P.SCREEN_SHELF
    parts = [centered_box(x1 - x0, y1 - y0, z1 - z0,
                          (0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.5 * (z0 + z1)))]
    for x, y in P.SCREEN_POST_XY:
        parts.append(cylinder(P.SCREEN_POST_R, z0 - P.PLATE_Z1, "z",
                              (x, y, 0.5 * (z0 + P.PLATE_Z1))))
    for side in (+1, -1):
        parts.append(centered_box(P.SCREEN_CLAMP_X[1] - P.SCREEN_CLAMP_X[0],
                                  P.SCREEN_CLAMP_Y[1] - P.SCREEN_CLAMP_Y[0],
                                  P.SCREEN_CLAMP_Z[1] - P.SCREEN_CLAMP_Z[0],
                                  (0.5 * (P.SCREEN_CLAMP_X[0] + P.SCREEN_CLAMP_X[1]),
                                   side * 0.5 * (P.SCREEN_CLAMP_Y[0] + P.SCREEN_CLAMP_Y[1]),
                                   0.5 * (P.SCREEN_CLAMP_Z[0] + P.SCREEN_CLAMP_Z[1]))))
    base = fuse_all(parts)
    cuts = []
    for side in (+1, -1):
        for z in (82.0, 112.0):
            cuts.append(cylinder(1.7, 20.0, "y",
                                 (0.5 * (P.SCREEN_CLAMP_X[0] + P.SCREEN_CLAMP_X[1]),
                                  side * 0.5 * (P.SCREEN_CLAMP_Y[0] + P.SCREEN_CLAMP_Y[1]), z)))
    return _cut_all(base, cuts)


def make_screen_hood():
    """Matte-black half hood: top + 2 side walls + rear wall + camera hanger."""
    x0, x1 = P.SCREEN_HOOD_X
    y0, y1 = P.SCREEN_HOOD_Y
    z0, z1 = P.SCREEN_HOOD_Z
    top0, top1 = P.SCREEN_HOOD_TOP_Z
    parts = [centered_box(x1 - x0, y1 - y0, top1 - top0,
                          (0.5 * (x0 + x1), 0.0, 0.5 * (top0 + top1)))]
    sy0, sy1 = P.SCREEN_HOOD_SIDE_Y
    for side in (+1, -1):
        parts.append(centered_box(x1 - x0, sy1 - sy0, top0 - z0,
                                  (0.5 * (x0 + x1), side * 0.5 * (sy0 + sy1),
                                   0.5 * (z0 + top0))))
    rx0, rx1 = P.SCREEN_HOOD_REAR_X
    parts.append(centered_box(rx1 - rx0, y1 - y0, top0 - z0,
                              (0.5 * (rx0 + rx1), 0.0, 0.5 * (z0 + top0))))
    bx0, bx1, by0, by1, bz0, bz1 = P.CAMERA_BRACKET
    parts.append(centered_box(bx1 - bx0, by1 - by0, bz1 - bz0,
                              (0.5 * (bx0 + bx1), 0.5 * (by0 + by1), 0.5 * (bz0 + bz1))))
    return fuse_all(parts)


def make_servo():
    """Real low-profile standard servo envelope 40 x 20 x 20 mm + top boss/shaft."""
    body = centered_box(*P.SERVO_SIZE, P.SERVO_CENTER)
    boss = cylinder(7.0, 1.2, "z", (P.SERVO_CENTER[0], P.SERVO_CENTER[1], 46.6))   # z 46..47.2
    shaft = cylinder(P.SERVO_SHAFT_RADIUS, 1.4, "z",
                     (P.SERVO_CENTER[0], P.SERVO_CENTER[1], 47.2))              # z 46.5..47.9
    # rear cable exit boss (wire exits -X)
    cable = centered_box(3.0, 8.0, 4.0, (38.5, 0.0, 36.0))
    # case seam line ring (cosmetic)
    seam = centered_box(40.3, 20.3, 0.6, (P.SERVO_CENTER[0], 0.0, 36.0))
    shape = fuse_all([body, boss, shaft, cable])
    return shape


def make_servo_bracket():
    """Printed PETG clamp bracket: side rails + 4 posts + 2 top straps (M3 countersunk)."""
    parts = []
    y0, y1 = P.SERVO_BRACKET_RAIL_Y
    x0, x1 = P.SERVO_BRACKET_RAIL_X
    z0, z1 = P.SERVO_BRACKET_RAIL_Z
    for side in (+1, -1):
        parts.append(centered_box(x1 - x0, y1 - y0, z1 - z0,
                                  (0.5 * (x0 + x1), side * 0.5 * (y0 + y1), 0.5 * (z0 + z1))))
    pz0, pz1 = P.SERVO_BRACKET_POST_Z
    for x in P.SERVO_BRACKET_POST_X:
        for side in (+1, -1):
            parts.append(centered_box(3.2, 3.2, pz1 - pz0,
                                      (x, side * P.SERVO_BRACKET_POST_Y, 0.5 * (pz0 + pz1))))
    sz0, sz1 = P.SERVO_BRACKET_STRAP_Z
    for x in P.SERVO_BRACKET_POST_X:
        parts.append(centered_box(P.SERVO_BRACKET_STRAP_X, 2.0 * (y1 + 0.5), sz1 - sz0,
                                  (x, 0.0, 0.5 * (sz0 + sz1))))
    base = fuse_all(parts)
    cuts = []
    for x in P.SERVO_BRACKET_POST_X:
        for side in (+1, -1):
            cuts.append(cylinder(1.7, 12.0, "z",
                                 (x, side * P.SERVO_BRACKET_POST_Y, 0.5 * (sz0 + sz1))))
    return _cut_all(base, cuts)


def make_servo_horn():
    """Aluminium 25T servo horn in its local plane: hub at origin, arm +X, ball at r=14."""
    hub = cylinder(5.5, 3.4, "z", (0.0, 0.0, 0.0))
    arm = centered_box(P.SERVO_HORN_RADIUS, 6.0, 2.5,
                       (0.5 * P.SERVO_HORN_RADIUS, 0.0, 0.0))
    ball = sphere(2.8, (P.SERVO_HORN_RADIUS, 0.0, 0.0))
    pin = cylinder(2.2, 6.0, "z", (P.SERVO_HORN_RADIUS, 0.0, 0.0))
    # lightening slot in arm (cosmetic cut)
    shape = fuse_all([hub, arm, ball, pin])
    slot = centered_box(6.0, 2.4, 6.0, (7.5, 0.0, 0.0))
    return shape.cut(slot).removeSplitter()


def make_steering_link():
    """Rigid ball-ended drag link of length STEERING_LINK_LEN, local axis +X."""
    half = 0.5 * P.STEERING_LINK_LEN
    rod = cylinder(P.STEERING_LINK_RADIUS, P.STEERING_LINK_LEN, "x", (0.0, 0.0, 0.0))
    b1 = sphere(P.STEERING_LINK_BALL_RADIUS, (-half, 0.0, 0.0))
    b2 = sphere(P.STEERING_LINK_BALL_RADIUS, (half, 0.0, 0.0))
    return fuse_all([rod, b1, b2])


def make_battery_tray():
    """Printed battery tray frame on front deck (open top/bottom, 1.5 mm walls)."""
    ox, oy, oz = P.BATTERY_TRAY_OUTER
    cx, cy, cz = P.BATTERY_TRAY_CENTER
    outer = centered_box(ox, oy, oz, (cx, cy, cz))
    inner = centered_box(ox - 2 * P.BATTERY_TRAY_WALL, oy - 2 * P.BATTERY_TRAY_WALL, oz + 4.0,
                         (cx, cy, cz))
    return outer.cut(inner).removeSplitter()


def make_battery_strap():
    """One hook-and-loop strap around battery + tray at x=90 (top + 2 legs)."""
    xc = P.BATTERY_STRAP_CENTER_X
    w = P.BATTERY_STRAP_WIDTH
    t = P.BATTERY_STRAP_THICK
    z0, z1 = P.BATTERY_STRAP_Z
    y0 = P.BATTERY_TRAY_CENTER[1] - P.BATTERY_TRAY_OUTER[1] / 2.0   # 11
    y1 = P.BATTERY_TRAY_CENTER[1] + P.BATTERY_TRAY_OUTER[1] / 2.0   # 51
    top = centered_box(w, (y1 - y0), t, (xc, 0.5 * (y0 + y1), z1 - t / 2.0))
    leg1 = centered_box(w, t, z1 - t - z0, (xc, y0 + t / 2.0, 0.5 * (z0 + z1 - t)))
    leg2 = centered_box(w, t, z1 - t - z0, (xc, y1 - t / 2.0, 0.5 * (z0 + z1 - t)))
    return fuse_all([top, leg1, leg2])


COLORS = {
    "ChassisPlate": (0.25, 0.34, 0.47),
    "FrontDeck": (0.17, 0.18, 0.21), "RearDeck": (0.17, 0.18, 0.21),
    "ScreenStand": (0.22, 0.25, 0.30), "ScreenHood": (0.035, 0.035, 0.04),
    "FanFrame": (0.25, 0.28, 0.33), "FanHousing": (0.18, 0.20, 0.24),
    "FanGuard_Top": (0.35, 0.37, 0.40), "FanGuard_Bottom": (0.35, 0.37, 0.40),
    "FrontTower_L": (0.30, 0.55, 0.65), "FrontTower_R": (0.30, 0.55, 0.65),
    "RearTower_L": (0.30, 0.55, 0.65), "RearTower_R": (0.30, 0.55, 0.65),
    "Wishbone_FL_Lower": (0.90, 0.45, 0.12), "Wishbone_FR_Lower": (0.90, 0.45, 0.12),
    "Wishbone_RL_Lower": (0.90, 0.45, 0.12), "Wishbone_RR_Lower": (0.90, 0.45, 0.12),
    "Wishbone_FL_Upper": (0.85, 0.62, 0.18), "Wishbone_FR_Upper": (0.85, 0.62, 0.18),
    "Wishbone_RL_Upper": (0.85, 0.62, 0.18), "Wishbone_RR_Upper": (0.85, 0.62, 0.18),
    "Knuckle_L": (0.90, 0.45, 0.12), "Knuckle_R": (0.90, 0.45, 0.12),
    "RearUpright_L": (0.90, 0.45, 0.12), "RearUpright_R": (0.90, 0.45, 0.12),
    "TieRod_L": (0.20, 0.72, 0.45), "TieRod_R": (0.20, 0.72, 0.45),
    "Rack": (0.58, 0.61, 0.66), "RackGuide_L": (0.30, 0.55, 0.65),
    "RackGuide_R": (0.30, 0.55, 0.65), "SteeringServo": (0.11, 0.12, 0.15),
    "ServoBracket": (0.30, 0.40, 0.50), "ServoHorn": (0.78, 0.80, 0.84),
    "SteeringLink": (0.90, 0.72, 0.25), "BatteryTray": (0.22, 0.28, 0.34),
    "BatteryStrap": (0.08, 0.08, 0.09), "FrontDeckScrew": (0.72, 0.74, 0.78),
    "Motor_L": (0.22, 0.26, 0.36), "Motor_R": (0.22, 0.26, 0.36),
    "MotorPlate_L": (0.30, 0.55, 0.65), "MotorPlate_R": (0.30, 0.55, 0.65),
    "PinionGear_L": (0.85, 0.72, 0.25), "PinionGear_R": (0.85, 0.72, 0.25),
    "SpurGear_L": (0.85, 0.72, 0.25), "SpurGear_R": (0.85, 0.72, 0.25),
    "DriveCup_L": (0.72, 0.74, 0.78), "DriveCup_R": (0.72, 0.74, 0.78),
    "Dogbone_L": (0.95, 0.62, 0.15), "Dogbone_R": (0.95, 0.62, 0.15),
    "FanDuct": (0.22, 0.24, 0.28), "FanRotor": (0.08, 0.08, 0.09),
    "FanStator": (0.45, 0.48, 0.53),
    "ShockBody_FL": (0.72, 0.74, 0.78), "ShockBody_FR": (0.72, 0.74, 0.78),
    "ShockBody_RL": (0.72, 0.74, 0.78), "ShockBody_RR": (0.72, 0.74, 0.78),
    "ShockSpring_FL": (0.95, 0.72, 0.15), "ShockSpring_FR": (0.95, 0.72, 0.15),
    "ShockSpring_RL": (0.95, 0.72, 0.15), "ShockSpring_RR": (0.95, 0.72, 0.15),
    "Tire_FL": (0.06, 0.06, 0.07), "Tire_FR": (0.06, 0.06, 0.07),
    "Tire_RL": (0.06, 0.06, 0.07), "Tire_RR": (0.06, 0.06, 0.07),
    "Rim_FL": (0.85, 0.85, 0.88), "Rim_FR": (0.85, 0.85, 0.88),
    "Rim_RL": (0.85, 0.85, 0.88), "Rim_RR": (0.85, 0.85, 0.88),
    "Skirt_Front": (0.10, 0.10, 0.11), "Skirt_Rear": (0.10, 0.10, 0.11),
    "Skirt_L": (0.10, 0.10, 0.11), "Skirt_R": (0.10, 0.10, 0.11),
    "Battery_Ref": (0.65, 0.22, 0.22), "ESCMotorL_Ref": (0.15, 0.17, 0.22),
    "ESCMotorR_Ref": (0.15, 0.17, 0.22), "ESCFan_Ref": (0.15, 0.17, 0.22),
    "UBEC_Ref": (0.15, 0.17, 0.22),
    "CoreA_Carrier_Ref": (0.10, 0.38, 0.22), "CoreB_Loongson_Ref": (0.10, 0.34, 0.20),
    "CoreA_H743_Ref": (0.18, 0.24, 0.36), "CoreB_Heatsink_Ref": (0.72, 0.74, 0.78),
    "CoreA_HeaderA": (0.12, 0.12, 0.13), "CoreA_HeaderB": (0.12, 0.12, 0.13),
    "Screen_Ref": (0.06, 0.06, 0.07), "DisplayTop_Ref": (0.16, 0.52, 0.86),
    "DisplayFPV_Ref": (0.95, 0.58, 0.16),
    "Cam_Ref": (0.15, 0.17, 0.20), "CamLens_Ref": (0.55, 0.62, 0.72),
}
DECK_POST_COLOR = (0.30, 0.55, 0.65)
MOUNT_COLOR = (0.30, 0.55, 0.65)
STANDOFF_COLOR = (0.80, 0.66, 0.25)
REF_NAMES = {"Battery_Ref", "ESCMotorL_Ref", "ESCMotorR_Ref", "ESCFan_Ref", "UBEC_Ref",
             "CoreA_Carrier_Ref", "CoreB_Loongson_Ref", "Screen_Ref",
             "Cam_Ref", "CamLens_Ref", "DisplayTop_Ref", "DisplayFPV_Ref"}


def build():
    doc = App.newDocument("AckermannChassisV6")
    doc.Label = "AckermannChassisV6_FullMechanical_RealServo"
    doc.Comment = ("Four-wheel Ackermann chassis v6: all major mechanical structures realized; real 40x20x20 low-profile servo in printed clamp bracket with aluminium horn + ball-ended drag link driving a central rack pin; upright 5-inch screen over thin 7530 blower; dual core boards at both ends; envelope <= 300 x 300 x 150 mm. Units: mm.")
    objs = {}

    def add(name, label, shape, pose=(0.0, 0.0, 0.0, 0.0), color=None, transparency=0):
        if not shape.Placement.isIdentity():
            # keep Part::Feature placement authoritative: bake the shape placement
            # into geometry through a no-op boolean with a remote tiny sphere is
            # avoided; instead rely on builders producing identity shapes.
            print("WARNING: shape placement not identity for", name)
        obj = doc.addObject("Part::Feature", name)
        obj.Label = label
        obj.Shape = shape
        obj.Placement = pose_to_placement(pose)
        col = color or COLORS.get(name, DECK_POST_COLOR)
        if App.GuiUp:
            try:
                obj.ViewObject.ShapeColor = col
                obj.ViewObject.LineColor = tuple(c * 0.6 for c in col)
                obj.ViewObject.DisplayMode = "Flat Lines"
                obj.ViewObject.Deviation = 0.05
                obj.ViewObject.AngularDeflection = 10.0
                obj.ViewObject.Visibility = True
                if transparency:

                    obj.ViewObject.Transparency = transparency
            except Exception:
                pass
        objs[name] = obj
        return obj

    # ===================== chassis plate & fixed mounts =====================
    add("ChassisPlate", "ChassisPlate_3mm_Al6061", make_chassis_plate())

    # fan
    add("FanFrame", "FanFrame_Reinforcement", make_fan_frame())
    add("FanHousing", "FanHousing_7530_Blower", make_blower_housing())
    add("FanRotor", "FanRotor_9blade_60mm", make_blower_rotor())
    add("FanStator", "FanStator_3arm", make_blower_stator())
    # rule: negative-pressure fan must have protective guards (top + bottom)
    add("FanGuard_Top", "FanGuard_Top_Safety", make_fan_guard(P.FAN_GUARD_TOP_Z, 6))
    add("FanGuard_Bottom", "FanGuard_Bottom_Safety", make_fan_guard(P.FAN_GUARD_BOTTOM_Z, 4))

    # steering system (from validated v1 kinematics)
    add("Rack", "SteeringRack", make_rack(), P.placements_for_state(0.0)["Rack"])
    for side, tag in ((+1, "L"), (-1, "R")):
        add(f"RackGuide_{tag}", f"RackGuide_{tag}",
            centered_box(*P.RACK_GUIDE_SIZE, (P.RACK_X, side * P.RACK_GUIDE_Y, 33.5)))
    add("ServoBracket", "ServoBracket_LowProfile_40x20", make_servo_bracket())
    add("SteeringServo", "SteeringServo_LowProfile_40x20x20_12kgcm", make_servo())
    neutral_poses = P.placements_for_state(0.0)
    add("ServoHorn", "ServoHorn_Alu_25T_R14", make_servo_horn(), neutral_poses["ServoHorn"])
    add("SteeringLink", "SteeringDragLink_L24.4", make_steering_link(), neutral_poses["SteeringLink"])

    neutral = P.placements_for_state(0.0)

    # ===================== suspension corners =====================
    corners = (("FL", +1, P.X_FRONT, True), ("FR", -1, P.X_FRONT, True),
               ("RL", +1, P.X_REAR, False), ("RR", -1, P.X_REAR, False))
    for tag, side, x_axle, front in corners:
        y_up = P.UPPER_INNER_Y_FRONT if front else P.UPPER_INNER_Y_REAR
        # lower A-arm with shock cross-brace
        add(f"Wishbone_{tag}_Lower", f"Wishbone_{tag}_Lower",
            make_wishbone(x_axle, side, P.LOWER_INNER_Y, P.Z_LOW, P.LOWER_INNER_DX, with_shock=True))
        # upper A-arm
        add(f"Wishbone_{tag}_Upper", f"Wishbone_{tag}_Upper",
            make_wishbone(x_axle, side, y_up, P.Z_UP, P.UPPER_INNER_DX, with_shock=False))
        # lower arm hinge blocks under the plate
        for i, sx in enumerate((-1, +1)):
            xp = x_axle + sx * P.LOWER_INNER_DX
            add(f"LowerMount_{tag}_{i+1}", f"LowerArmMount_{tag}_{i+1}",
                make_lower_mount(xp, side))
        # shock towers
        if front:
            add(f"FrontTower_{'L' if side > 0 else 'R'}", f"FrontShockTower_{'L' if side > 0 else 'R'}",
                make_front_tower(side))
        else:
            add(f"RearTower_{'L' if side > 0 else 'R'}", f"RearShockTower_{'L' if side > 0 else 'R'}",
                make_rear_tower(side))
        # shocks
        L, U = shock_endpoints(x_axle, side, front)
        pl = shock_placement(L, U)
        body, spring = shock_local_parts()
        for name, shape, col in ((f"ShockBody_{tag}", body, (0.72, 0.74, 0.78)),
                                 (f"ShockSpring_{tag}", spring, (0.95, 0.72, 0.15))):
            obj = doc.addObject("Part::Feature", name)
            obj.Label = name
            obj.Shape = shape
            obj.Placement = pl
            if App.GuiUp:
                obj.ViewObject.ShapeColor = col
                obj.ViewObject.LineColor = tuple(c * 0.6 for c in col)
                obj.ViewObject.DisplayMode = "Flat Lines"
                obj.ViewObject.Deviation = 0.05
            objs[name] = obj
            # register so add() is not used (custom placement object)
        # keep references so add() style block stays uniform for envelopes
        objs[f"ShockBody_{tag}"] = doc.getObject(f"ShockBody_{tag}")
        objs[f"ShockSpring_{tag}"] = doc.getObject(f"ShockSpring_{tag}")

    # ===================== uprights & steering knuckles =====================
    for side, tag, front in ((+1, "L", True), (-1, "R", True)):
        add(f"Knuckle_{tag}", f"SteeringKnuckle_{tag}", make_front_knuckle(side),
            neutral[f"Knuckle_{tag}"])
        add(f"TieRod_{tag}", f"TieRod_{tag}", make_tie_rod(), neutral[f"TieRod_{tag}"])
    for side, tag in ((+1, "L"), (-1, "R")):
        add(f"RearUpright_{tag}", f"RearUpright_{tag}", make_rear_upright(side),
            (P.X_REAR, side * P.KINGPIN_HALF_TRACK, P.WHEEL_Z, 0.0))

    # ===================== wheels =====================
    tire_shape = make_tire()
    rim_shape = make_rim()
    static_pose = P.static_placements()
    for tag in ("FL", "FR"):
        add(f"Tire_{tag}", f"Tire_{tag}", tire_shape, neutral[f"Tire_{tag}"], COLORS[f"Tire_{tag}"])
        add(f"Rim_{tag}", f"Rim_{tag}", rim_shape, neutral[f"Rim_{tag}"], COLORS[f"Rim_{tag}"])
    for tag in ("RL", "RR"):
        add(f"Tire_{tag}", f"Tire_{tag}", tire_shape, static_pose[f"Tire_R{tag[-1]}"], COLORS[f"Tire_{tag}"])
        add(f"Rim_{tag}", f"Rim_{tag}", rim_shape, static_pose[f"Rim_R{tag[-1]}"], COLORS[f"Rim_{tag}"])

    # ===================== dual rear brushless drive =====================
    for side, tag in ((+1, "L"), (-1, "R")):
        add(f"Motor_{tag}", f"Motor_3650_{tag}", make_motor(side))
        add(f"MotorPlate_{tag}", f"MotorMountPlate_{tag}", make_motor_plate(side))
        add(f"PinionGear_{tag}", f"Pinion_48P_15T_{tag}",
            make_gear(P.PINION_TEETH, P.GEAR_MODEULE, P.GEAR_WIDTH,
                      (P.MOTOR_X, P.MOTOR_Z), side * P.GEAR_PLANE_Y))
        add(f"SpurGear_{tag}", f"SpurGear_48P_60T_{tag}",
            make_gear(P.SPUR_TEETH, P.GEAR_MODEULE, P.GEAR_WIDTH,
                      (P.MOTOR_X, P.OUTPUT_Z), side * P.GEAR_PLANE_Y))
        add(f"DriveCup_{tag}", f"DriveCup_Output_{tag}", make_drive_cup(side))
        add(f"Dogbone_{tag}", f"CVD_Dogbone_{tag}", make_dogbone(side))

    # ===================== electronics decks & reference parts =====================
    # ---------------- FRONT END: A control core bay + 4S battery ----------------
    fcx = 0.5 * (P.FRONT_DECK_X0 + P.FRONT_DECK_X1)
    fcz = 0.5 * (P.FRONT_DECK_Z0 + P.FRONT_DECK_Z1)
    def front_holes(cx, cy, z):
        return [cylinder(1.7, 10.0, "z", (cx + sx * P.CORE_HOLE_DX, cy + sy * P.CORE_HOLE_DY, z))
                for sx in (-1, 1) for sy in (-1, 1)]
    fdeck = centered_box(P.FRONT_DECK_X1 - P.FRONT_DECK_X0, P.FRONT_DECK_Y1 - P.FRONT_DECK_Y0,
                         P.FRONT_DECK_Z1 - P.FRONT_DECK_Z0, (fcx, 0.0, fcz))
    fcut = list(front_holes(P.CORE_A_CENTER[0], P.CORE_A_CENTER[1], fcz))
    post_keys = set()
    for x, y in P.FRONT_DECK_POST_XY:
        key = (round(x, 2), round(y, 2))
        if key not in post_keys:
            post_keys.add(key)
            ax0, ay0 = P.CORE_A_CENTER
            if abs(abs(x - ax0) - P.CORE_HOLE_DX) > 0.1 or abs(abs(y - ay0) - P.CORE_HOLE_DY) > 0.1:
                fcut.append(cylinder(1.7, 10.0, "z", (x, y, fcz)))
    add("FrontDeck", "FrontCoreA_BatteryDeck_2.5mm", _cut_all(fdeck, fcut))
    for i, (x, y) in enumerate(P.FRONT_DECK_POST_XY):
        add(f"DeckPost_F{i+1}", f"FrontDeckPost_{i+1}",
            cylinder(P.CORE_POST_R, P.FRONT_DECK_Z0 - P.PLATE_Z1, "z",
                     (x, y, 0.5 * (P.FRONT_DECK_Z0 + P.PLATE_Z1))))
    sx, sy = P.FRONT_DECK_EXTRA_SCREW_XY
    add("FrontDeckScrew", "FrontDeckScrew_M3_FlatHead",
        cylinder(P.FRONT_DECK_SCREW_RADIUS, P.FRONT_DECK_SCREW_H, "z",
                 (sx, sy, P.FRONT_DECK_Z1 + P.FRONT_DECK_SCREW_H / 2.0)), color=COLORS["FrontDeckScrew"])
    add("BatteryTray", "BatteryTray_4S_1500", make_battery_tray(), color=COLORS["BatteryTray"])
    add("BatteryStrap", "BatteryStrap_Velcro", make_battery_strap(), color=COLORS["BatteryStrap"])

    ax, ay = P.CORE_A_CENTER
    a_board_z = P.CORE_A_Z0 + P.CORE_PCB_T / 2.0           # 63.3
    a_top_z = P.CORE_A_Z0 + P.CORE_PCB_T                   # 64.1
    for i, (sx, sy) in enumerate(((-1, -1), (1, -1), (-1, 1), (1, 1))):
        hx, hy = ax + sx * P.CORE_HOLE_DX, ay + sy * P.CORE_HOLE_DY
        add(f"CoreStandoff_A{i+1}", f"CoreStandoff_A{i+1}",
            cylinder(3.0, P.CORE_STANDOFF_H, "z",
                     (hx, hy, P.FRONT_DECK_Z1 + P.CORE_STANDOFF_H / 2.0)), color=STANDOFF_COLOR)
    coreA = centered_box(P.CORE_BOARD_MAX[0], P.CORE_BOARD_MAX[1], P.CORE_PCB_T,
                         (ax, ay, a_board_z))
    add("CoreA_Carrier_Ref", "Ref_CoreA_ControlCarrier_93x63",
        _cut_all(coreA, front_holes(ax, ay, a_board_z)), color=COLORS["CoreA_Carrier_Ref"], transparency=10)
    for i, sy in enumerate((-1, 1)):
        hy = ay + sy * (P.H743_HEADER_ROW_PITCH / 2.0)
        add(f"CoreA_Header{'AB'[i]}", f"CoreA_Socket_2x22_{'AB'[i]}",
            centered_box(P.H743_HEADER_LEN, 5.0, P.H743_HEADER_H,
                         (ax, hy, a_top_z + P.H743_HEADER_H / 2.0)), color=COLORS["CoreA_HeaderA"])
    add("CoreA_H743_Ref", "Ref_STM32H743_CoreModule_68.59x40.89",
        centered_box(P.H743_MODULE_X, P.H743_MODULE_Y, P.H743_MODULE_T,
                     (ax, ay, a_top_z + P.H743_HEADER_H + P.H743_MODULE_T / 2.0)),
        color=COLORS["CoreA_H743_Ref"], transparency=10)
    add("Battery_Ref", "Ref_Battery_4S1500", centered_box(*P.BATTERY_SIZE, P.BATTERY_CENTER),
        color=COLORS["Battery_Ref"], transparency=45)

    # ---------------- REAR END: B algorithm bay + ESCs / fan ESC / UBEC ----------------
    rcx = 0.5 * (P.REAR_DECK_X0 + P.REAR_DECK_X1)
    rcz = 0.5 * (P.REAR_DECK_Z0 + P.REAR_DECK_Z1)
    bx, by_c = P.CORE_B_CENTER
    rdeck = centered_box(P.REAR_DECK_X1 - P.REAR_DECK_X0, P.REAR_DECK_Y1 - P.REAR_DECK_Y0,
                         P.REAR_DECK_Z1 - P.REAR_DECK_Z0, (rcx, 0.0, rcz))
    rcut = list(front_holes(bx, by_c, rcz))
    for x, y in P.REAR_EXTRA_POST_XY:
        rcut.append(cylinder(1.7, 10.0, "z", (x, y, rcz)))
    add("RearDeck", "RearCoreB_ESCDeck_2.5mm", _cut_all(rdeck, rcut))
    for i, (sx, sy) in enumerate(((-1, -1), (1, -1), (-1, 1), (1, 1))):
        hx, hy = bx + sx * P.CORE_HOLE_DX, by_c + sy * P.CORE_HOLE_DY
        add(f"CorePost_B{i+1}", f"CoreDeckPost_B{i+1}",
            cylinder(P.CORE_POST_R, P.REAR_DECK_Z0 - P.PLATE_Z1, "z",
                     (hx, hy, 0.5 * (P.REAR_DECK_Z0 + P.PLATE_Z1))))
        add(f"CoreStandoff_B{i+1}", f"CoreStandoff_B{i+1}",
            cylinder(3.0, P.CORE_STANDOFF_H, "z",
                     (hx, hy, P.REAR_DECK_Z1 + P.CORE_STANDOFF_H / 2.0)), color=STANDOFF_COLOR)
    for i, (x, y) in enumerate(P.REAR_EXTRA_POST_XY):
        add(f"CorePost_R{i+1}", f"RearDeckExtraPost_{i+1}",
            cylinder(P.CORE_POST_R, P.REAR_DECK_Z0 - P.PLATE_Z1, "z",
                     (x, y, 0.5 * (P.REAR_DECK_Z0 + P.PLATE_Z1))))

    b_board_z = P.CORE_B_Z0 + P.CORE_PCB_T / 2.0            # 85.3
    b_top_z = P.CORE_B_Z0 + P.CORE_PCB_T                    # 86.1
    coreB = centered_box(P.CORE_BOARD_MAX[0], P.CORE_BOARD_MAX[1], P.CORE_PCB_T,
                         (bx, by_c, b_board_z))
    add("CoreB_Loongson_Ref", "Ref_CoreB_Loongson2K0300_93x63",
        _cut_all(coreB, front_holes(bx, by_c, b_board_z)),
        color=COLORS["CoreB_Loongson_Ref"], transparency=10)
    hs = P.LOONGSON_HEATSINK
    add("CoreB_Heatsink_Ref", "Ref_Loongson_Heatsink",
        centered_box(hs[0], hs[1], hs[2],
                     (P.LOONGSON_HEATSINK_CENTER[0], P.LOONGSON_HEATSINK_CENTER[1],
                      b_top_z + hs[2] / 2.0)), color=COLORS["CoreB_Heatsink_Ref"])

    for i, c in enumerate(P.ESC_MOTOR_CENTERS):
        add("ESCMotorL_Ref" if i == 0 else "ESCMotorR_Ref",
            "Ref_ESC_Motor_L" if i == 0 else "Ref_ESC_Motor_R",
            centered_box(*P.ESC_MOTOR_SIZE, c), color=COLORS["ESCMotorL_Ref"], transparency=45)
    add("ESCFan_Ref", "Ref_ESC_Fan", centered_box(*P.ESC_FAN_SIZE, P.ESC_FAN_CENTER),
        color=COLORS["ESCFan_Ref"], transparency=45)
    add("UBEC_Ref", "Ref_UBEC_5V", centered_box(*P.UBEC_SIZE, P.UBEC_CENTER),
        color=COLORS["UBEC_Ref"], transparency=45)

    # ---------------- CENTRE: UPRIGHT 5-inch screen above the thin blower ----------------
    add("ScreenStand", "ScreenStand_Vertical_OverBlower", make_screen_stand())
    add("ScreenHood", "ScreenHood_HalfHood_MatteBlack", make_screen_hood())
    add("Screen_Ref", "Ref_5inch_Phone_Upright_150x72x8.5",
        centered_box(*P.SCREEN_BODY, P.SCREEN_CENTER),
        color=COLORS["Screen_Ref"], transparency=35)
    vx, vy, vz = P.VIEWPORT_SIZE
    for tag, yc, colname in (("Top", P.VIEWPORT_Y_CENTERS[0], "DisplayTop_Ref"),
                             ("FPV", P.VIEWPORT_Y_CENTERS[1], "DisplayFPV_Ref")):
        add(colname, f"Ref_Display_{tag}Viewport",
            centered_box(vx, vy, vz, (P.SCREEN_ACTIVE_CENTER[0], yc, P.VIEWPORT_Z_CENTER)),
            color=COLORS[colname])
    cam_c = P.CAMERA_CENTER
    add("Cam_Ref", "Ref_Onboard_Camera_Front_LookingBack", centered_box(*P.CAMERA_BODY, cam_c),
        color=COLORS["Cam_Ref"], transparency=15)
    lens_xc = 0.5 * (P.CAMERA_LENS_X[0] + P.CAMERA_LENS_X[1])
    lens_len = P.CAMERA_LENS_X[1] - P.CAMERA_LENS_X[0]
    add("CamLens_Ref", "Ref_Camera_Lens_Front_LookingBack",
        cylinder(P.CAMERA_LENS_RADIUS, lens_len, "x", (lens_xc, 0.0, cam_c[2])),
        color=COLORS["CamLens_Ref"])

    # ===================== underbody skirts =====================
    add("Skirt_L", "Skirt_L_TPU", centered_box(P.SIDE_SKIRT_X1 - P.SIDE_SKIRT_X0, P.SKIRT_T,
                                                P.SKIRT_Z1 - P.SKIRT_Z0,
                                                (0.5 * (P.SIDE_SKIRT_X0 + P.SIDE_SKIRT_X1),
                                                 P.SIDE_SKIRT_Y, 0.5 * (P.SKIRT_Z0 + P.SKIRT_Z1))))
    add("Skirt_R", "Skirt_R_TPU", centered_box(P.SIDE_SKIRT_X1 - P.SIDE_SKIRT_X0, P.SKIRT_T,
                                                P.SKIRT_Z1 - P.SKIRT_Z0,
                                                (0.5 * (P.SIDE_SKIRT_X0 + P.SIDE_SKIRT_X1),
                                                 -P.SIDE_SKIRT_Y, 0.5 * (P.SKIRT_Z0 + P.SKIRT_Z1))))
    add("Skirt_Front", "Skirt_Front_TPU", centered_box(P.SKIRT_T, 2.0 * P.SKIRT_HALF_WIDTH,
                                                        P.SKIRT_Z1 - P.SKIRT_Z0,
                                                        (P.FRONT_SKIRT_X, 0.0,
                                                         0.5 * (P.SKIRT_Z0 + P.SKIRT_Z1))))
    add("Skirt_Rear", "Skirt_Rear_TPU", centered_box(P.SKIRT_T, 2.0 * P.SKIRT_HALF_WIDTH,
                                                      P.SKIRT_Z1 - P.SKIRT_Z0,
                                                      (P.REAR_SKIRT_X, 0.0,
                                                       0.5 * (P.SKIRT_Z0 + P.SKIRT_Z1))))

    # group
    group = doc.addObject("App::DocumentObjectGroup", "Assembly")
    group.Label = "AckermannChassisV6_Assembly"
    for o in objs.values():
        if o is not None:
            group.addObject(o)
    doc.recompute()

    # ------------------------------------------------------------------
    # Envelope sweep (exact FreeCAD bboxes) including reference parts
    # ------------------------------------------------------------------
    moving = ["Rack", "ServoHorn", "SteeringLink", "TieRod_L", "TieRod_R", "Knuckle_L", "Knuckle_R",
              "Tire_FL", "Tire_FR", "Rim_FL", "Rim_FR"]

    def apply_state(u):
        poses = P.placements_for_state(u)
        for name in moving:
            objs[name].Placement = pose_to_placement(poses[name])
        doc.recompute()

    all_objs = [o for o in objs.values() if o is not None]

    apply_state(0.0)
    straight = global_bbox(all_objs)
    max_bb = dict(straight)
    for i in range(-20, 21):
        u = i / 20.0
        apply_state(u)
        bb = global_bbox(all_objs)
        for k in ("xmin", "ymin", "zmin"):
            max_bb[k] = min(max_bb[k], bb[k])
        for k in ("xmax", "ymax", "zmax"):
            max_bb[k] = max(max_bb[k], bb[k])
    for k, a, b in (("size_x", "xmin", "xmax"), ("size_y", "ymin", "ymax"), ("size_z", "zmin", "zmax")):
        max_bb[k] = max_bb[b] - max_bb[a]
    apply_state(0.0)

    env = {
        "limit": {"x": P.ENVELOPE_X, "y": P.ENVELOPE_Y, "z": P.ENVELOPE_Z},
        "straight": straight,
        "sweep": max_bb,
        "margin": {
            "x_each_side": 0.5 * (P.ENVELOPE_X - max_bb["size_x"]),
            "y_each_side": 0.5 * (P.ENVELOPE_Y - max_bb["size_y"]),
            "z": P.ENVELOPE_Z - max_bb["size_z"],
        },
        "pass": (max_bb["size_x"] <= P.ENVELOPE_X + 1e-6 and
                 max_bb["size_y"] <= P.ENVELOPE_Y + 1e-6 and
                 max_bb["size_z"] <= P.ENVELOPE_Z + 1e-6),
        "samples": 41,
        "s_max_mm": P.S_MAX,
    }
    with open(os.path.join(OUT_DIR, "envelope_check.json"), "w", encoding="utf-8") as fh:
        json.dump(env, fh, indent=2)
    print("ENVELOPE straight %.2f x %.2f x %.2f" % (straight["size_x"], straight["size_y"], straight["size_z"]))
    print("ENVELOPE sweep    %.2f x %.2f x %.2f  pass=%s" % (
        max_bb["size_x"], max_bb["size_y"], max_bb["size_z"], env["pass"]))
    print("ENVELOPE bbox x[%.2f,%.2f] y[%.2f,%.2f] z[%.2f,%.2f]" % (
        max_bb["xmin"], max_bb["xmax"], max_bb["ymin"], max_bb["ymax"], max_bb["zmin"], max_bb["zmax"]))

    # volumes for mass budget
    vols = {name: round(float(o.Shape.Volume), 2) for name, o in objs.items() if o is not None}
    with open(os.path.join(OUT_DIR, "volumes.json"), "w", encoding="utf-8") as fh:
        json.dump(vols, fh, indent=2)
    print("PARTS", len([o for o in objs.values() if o is not None]))

    # ------------------------------------------------------------------
    # Save + export
    # ------------------------------------------------------------------
    fcstd = os.path.join(OUT_DIR, "ackermann_chassis_v6.FCStd")
    doc.saveAs(fcstd)
    import Import
    part_objs = [o for o in objs.values() if o is not None]
    try:
        Import.export(part_objs, os.path.join(OUT_DIR, "ackermann_chassis_v6.step"))
    except Exception as exc:
        print("STEP export failed:", exc)
    try:
        objs["ChassisPlate"].Shape.exportStl(os.path.join(OUT_DIR, "chassis_plate.stl"))
    except Exception as exc:
        print("plate STL export failed:", exc)
    try:
        import MeshPart
        compound = Part.makeCompound([o.Shape.copy() for o in part_objs])
        mesh = MeshPart.meshFromShape(Shape=compound, LinearDeflection=0.2,
                                      AngularDeflection=0.4, Relative=False)
        mesh.write(os.path.join(OUT_DIR, "assembly.stl"))
    except Exception as exc:
        print("assembly STL export failed:", exc)
    for fname in os.listdir(OUT_DIR):
        if fname.endswith(".FCBak"):
            try:
                os.remove(os.path.join(OUT_DIR, fname))
            except OSError:
                pass
    print("SAVED", fcstd)
    return doc, objs


def main():
    doc, objs = build()
    if App.GuiUp:
        try:
            import FreeCADGui as Gui
            Gui.activeDocument().activeView().viewAxonometric()
            Gui.activeDocument().activeView().fitAll()
        except Exception:
            pass


def _should_autorun():
    if __name__ == "__main__":
        return True
    # freecadcmd executes scripts with __name__ set to the module name; only
    # auto-run when this file was passed on the command line (not when imported
    # from the live GUI through MCP).
    try:
        return any(os.path.basename(a) == "build_chassis.py" for a in sys.argv)
    except Exception:
        return False


if _should_autorun():
    main()
