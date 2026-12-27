"""Build the Ackermann model-car chassis inside FreeCAD.

Run headless:
    QT_QPA_PLATFORM=offscreen freecadcmd build_chassis.py

Run with the GUI (keeps window open; set CHASSIS_GUI_EXIT=1 to auto-close):
    freecad build_chassis.py

Outputs go to ./outputs:
    ackermann_chassis.FCStd     native FreeCAD document
    ackermann_chassis.step      whole assembly (neutral steering)
    chassis_plate.step / .stl   single part exports
    assembly.stl                triangulated assembly for preview / printing checks
    envelope_check.json         exact FreeCAD bounding-box sweep over full steering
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

import params as P  # noqa: E402

OUT_DIR = os.path.join(PROJECT_DIR, "outputs")
os.makedirs(OUT_DIR, exist_ok=True)

Z_AXIS = Vector(0, 0, 1)
X_AXIS = Vector(1, 0, 0)
Y_AXIS = Vector(0, 1, 0)


# ---------------------------------------------------------------------------
# Shape helpers
# ---------------------------------------------------------------------------
def centered_box(sx, sy, sz, center=(0.0, 0.0, 0.0)):
    # Pass the corner directly to makeBox so the local shape has identity
    # placement (Part::Feature.Placement must not overwrite a baked placement).
    return Part.makeBox(
        sx, sy, sz,
        Vector(center[0] - sx / 2.0, center[1] - sy / 2.0, center[2] - sz / 2.0),
    )


def cylinder(radius, height, axis="z", center=(0.0, 0.0, 0.0)):
    direction = {"x": X_AXIS, "y": Y_AXIS, "z": Z_AXIS}[axis]
    base = Vector(
        center[0] - direction.x * height / 2.0,
        center[1] - direction.y * height / 2.0,
        center[2] - direction.z * height / 2.0,
    )
    return Part.makeCylinder(radius, height, base, direction)


def pose_to_placement(pose) -> Placement:
    x, y, z, yaw = pose
    return Placement(Vector(x, y, z), Rotation(Z_AXIS, math.degrees(yaw)))


def global_bbox(objs):
    """Union bounding box of objects in their current document placements."""
    inf = float("inf")
    xmin = ymin = zmin = inf
    xmax = ymax = zmax = -inf
    for obj in objs:
        bb = obj.Shape.BoundBox
        xmin, xmax = min(xmin, bb.XMin), max(xmax, bb.XMax)
        ymin, ymax = min(ymin, bb.YMin), max(ymax, bb.YMax)
        zmin, zmax = min(zmin, bb.ZMin), max(zmax, bb.ZMax)
    return {
        "xmin": xmin, "xmax": xmax, "ymin": ymin, "ymax": ymax, "zmin": zmin, "zmax": zmax,
        "size_x": xmax - xmin, "size_y": ymax - ymin, "size_z": zmax - zmin,
    }


# ---------------------------------------------------------------------------
# Part builders (local coordinates; placements carry global pose)
# ---------------------------------------------------------------------------
def make_plate():
    plate = centered_box(
        P.PLATE_LENGTH, P.PLATE_WIDTH, P.PLATE_THICKNESS,
        (0.0, 0.0, 0.5 * (P.PLATE_Z0 + P.PLATE_Z1)),
    )
    tools = []
    # lightening holes along centre line
    for x in (-55.0, -15.0, 25.0):
        tools.append(cylinder(10.0, 20.0, "z", (x, 0.0, 24.0)))
    # side lightening holes
    for x in (-55.0, -5.0):
        for y in (-62.0, 62.0):
            tools.append(cylinder(8.0, 20.0, "z", (x, y, 24.0)))
    # corner fixing holes
    for x in (-125.0, 125.0):
        for y in (-72.0, 72.0):
            tools.append(cylinder(3.2, 20.0, "z", (x, y, 24.0)))
    tool = tools[0]
    for t in tools[1:]:
        tool = tool.fuse(t)
    return plate.cut(tool)


def make_tire():
    outer = cylinder(P.WHEEL_RADIUS, P.WHEEL_WIDTH, "y", (0.0, 0.0, 0.0))
    bore = cylinder(P.TIRE_INNER_RADIUS, P.WHEEL_WIDTH + 20.0, "y", (0.0, 0.0, 0.0))
    tire = outer.cut(bore)
    # two shallow circumferential tread grooves (visual detail, keeps OD 64 mm)
    for y in (-4.0, 4.0):
        ring_outer = cylinder(P.WHEEL_RADIUS + 2.0, 1.6, "y", (0.0, y, 0.0))
        ring_inner = cylinder(P.WHEEL_RADIUS - 1.0, 4.0, "y", (0.0, y, 0.0))
        ring = ring_outer.cut(ring_inner)
        tire = tire.cut(ring)
    return tire.removeSplitter()


def make_rim():
    rim = cylinder(P.RIM_RADIUS, P.RIM_WIDTH, "y", (0.0, 0.0, 0.0))
    holes = []
    for i in range(P.RIM_SPOKE_HOLE_COUNT):
        a = 2.0 * math.pi * i / P.RIM_SPOKE_HOLE_COUNT
        hx = P.RIM_SPOKE_HOLE_PCD_RADIUS * math.cos(a)
        hz = P.RIM_SPOKE_HOLE_PCD_RADIUS * math.sin(a)
        holes.append(
            cylinder(P.RIM_SPOKE_HOLE_RADIUS, P.RIM_WIDTH + 4.0, "y", (hx, 0.0, hz))
        )
    tool = holes[0]
    for h in holes[1:]:
        tool = tool.fuse(h)
    rim = rim.cut(tool)
    hub = cylinder(P.RIM_HUB_RADIUS, P.RIM_HUB_WIDTH, "y", (0.0, 0.0, 0.0))
    return rim.fuse(hub).removeSplitter()


def make_front_bracket(side: int):
    arm = centered_box(
        P.BRACKET_ARM_SIZE[0], P.BRACKET_ARM_SIZE[1], P.BRACKET_ARM_SIZE[2],
        (P.X_FRONT, side * 91.5, 25.0),
    )
    pin = cylinder(
        P.KINGPIN_PIN_RADIUS, P.KINGPIN_PIN_Z1 - P.KINGPIN_PIN_Z0, "z",
        (P.X_FRONT, side * P.KINGPIN_HALF_TRACK, 0.5 * (P.KINGPIN_PIN_Z0 + P.KINGPIN_PIN_Z1)),
    )
    return arm.fuse(pin).removeSplitter()


def make_knuckle(side: int):
    """Local origin = kingpin axis at wheel-centre height (z = WHEEL_Z)."""
    # vertical barrel around the kingpin
    z0 = P.KNUCKLE_BARREL_Z0 - P.WHEEL_Z
    z1 = P.KNUCKLE_BARREL_Z1 - P.WHEEL_Z
    barrel = cylinder(P.KNUCKLE_BARREL_RADIUS, z1 - z0, "z", (0.0, 0.0, 0.5 * (z0 + z1)))
    # stub axle from kingpin out to wheel centre
    hub = cylinder(
        P.KNUCKLE_HUB_RADIUS, P.SCRUB_OFFSET, "y",
        (0.0, side * P.SCRUB_OFFSET / 2.0, 0.0),
    )
    # steering arm toward local B = (-ARM_DX, -side*ARM_DY)
    phi = math.atan2(-side * P.ARM_DY, -P.ARM_DX)
    arm = centered_box(P.STEERING_ARM_LEN, P.STEERING_ARM_WIDTH, P.STEERING_ARM_HEIGHT)
    arm.rotate(Vector(0, 0, 0), Z_AXIS, math.degrees(phi))
    arm.translate(
        Vector(-P.ARM_DX / 2.0, -side * P.ARM_DY / 2.0, P.ARM_LOCAL_Z)
    )
    arm.rotate(Vector(0, 0, 0), Z_AXIS, 0.0)
    # ball-joint pin at arm end
    ball_pin = cylinder(
        P.BALL_PIN_RADIUS, 8.0, "z",
        (-P.ARM_DX, -side * P.ARM_DY, P.ARM_LOCAL_Z),
    )
    shape = barrel.fuse(hub).fuse(arm).fuse(ball_pin)
    return shape.removeSplitter()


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
    return bar.fuse(p1).fuse(p2).removeSplitter()


# ---------------------------------------------------------------------------
# Build the document
# ---------------------------------------------------------------------------
def build():
    doc = App.newDocument("AckermannChassis")
    doc.Label = "AckermannChassis_30x30"
    doc.Comment = "Four-wheel Ackermann model-car chassis, envelope <= 300 x 300 x 300 mm. Units: mm."

    colors = {
        "ChassisPlate": (0.25, 0.34, 0.47),
        "FrontBracket_L": (0.30, 0.55, 0.65),
        "FrontBracket_R": (0.30, 0.55, 0.65),
        "RearBearing_L": (0.30, 0.55, 0.65),
        "RearBearing_R": (0.30, 0.55, 0.65),
        "RearAxle": (0.72, 0.74, 0.78),
        "Knuckle_L": (0.90, 0.45, 0.12),
        "Knuckle_R": (0.90, 0.45, 0.12),
        "TieRod_L": (0.20, 0.72, 0.45),
        "TieRod_R": (0.20, 0.72, 0.45),
        "Rack": (0.58, 0.61, 0.66),
        "RackGuide_L": (0.30, 0.55, 0.65),
        "RackGuide_R": (0.30, 0.55, 0.65),
        "SteeringServo": (0.12, 0.12, 0.14),
        "ServoShaft": (0.75, 0.75, 0.78),
        "Pinion": (0.55, 0.58, 0.62),
        "Tire_FL": (0.06, 0.06, 0.07), "Tire_FR": (0.06, 0.06, 0.07),
        "Tire_RL": (0.06, 0.06, 0.07), "Tire_RR": (0.06, 0.06, 0.07),
        "Rim_FL": (0.85, 0.85, 0.88), "Rim_FR": (0.85, 0.85, 0.88),
        "Rim_RL": (0.85, 0.85, 0.88), "Rim_RR": (0.85, 0.85, 0.88),
    }
    labels = {
        "ChassisPlate": "ChassisPlate",
        "FrontBracket_L": "FrontKingpinBracket_L", "FrontBracket_R": "FrontKingpinBracket_R",
        "RearBearing_L": "RearBearingBlock_L", "RearBearing_R": "RearBearingBlock_R",
        "Knuckle_L": "SteeringKnuckle_L", "Knuckle_R": "SteeringKnuckle_R",
        "TieRod_L": "TieRod_L", "TieRod_R": "TieRod_R",
        "Rack": "SteeringRack", "RackGuide_L": "RackGuide_L", "RackGuide_R": "RackGuide_R",
        "SteeringServo": "SteeringServo", "ServoShaft": "ServoShaft", "Pinion": "SteeringPinion",
        "Tire_FL": "Tire_FL", "Tire_FR": "Tire_FR", "Tire_RL": "Tire_RL", "Tire_RR": "Tire_RR",
        "Rim_FL": "Rim_FL", "Rim_FR": "Rim_FR", "Rim_RL": "Rim_RL", "Rim_RR": "Rim_RR",
    }

    objs = {}

    def add(name, shape, pose=(0.0, 0.0, 0.0, 0.0)):
        obj = doc.addObject("Part::Feature", name)
        obj.Label = labels.get(name, name)
        obj.Shape = shape
        obj.Placement = pose_to_placement(pose)
        col = colors.get(name, (0.7, 0.7, 0.7))
        try:
            obj.addProperty("App::PropertyString", "Material", "Chassis", "Intended material / process")
            obj.Material = MATERIALS.get(name, "")
        except Exception:
            pass
        if App.GuiUp:
            try:
                obj.ViewObject.ShapeColor = col
                obj.ViewObject.LineColor = tuple(c * 0.6 for c in col)
                obj.ViewObject.DisplayMode = "Flat Lines"
                obj.ViewObject.Deviation = 0.05
                obj.ViewObject.AngularDeflection = 10.0
                obj.ViewObject.Visibility = True
            except Exception:
                pass
        objs[name] = obj
        return obj

    MATERIALS = {
        "ChassisPlate": "6061-T6 aluminium, 4 mm plate (or PETG/CF-PA 3D print)",
        "FrontBracket_L": "PETG / PLA print", "FrontBracket_R": "PETG / PLA print",
        "RearBearing_L": "PETG / PLA print", "RearBearing_R": "PETG / PLA print",
        "RearAxle": "Steel M6 rod", "Knuckle_L": "PETG / PLA print", "Knuckle_R": "PETG / PLA print",
        "TieRod_L": "M3 turnbuckle / steel rod", "TieRod_R": "M3 turnbuckle / steel rod",
        "Rack": "PETG / PLA print", "RackGuide_L": "PETG / PLA print", "RackGuide_R": "PETG / PLA print",
        "SteeringServo": "Standard 20 mm servo (reference envelope)",
        "ServoShaft": "Steel", "Pinion": "PETG / PLA print",
    }

    # ---- fixed parts ----
    add("ChassisPlate", make_plate())
    add("RearAxle", cylinder(P.AXLE_RADIUS, 2.0 * P.WHEEL_HALF_TRACK, "y",
                             (P.X_REAR, 0.0, P.WHEEL_Z)))
    for side, tag in ((+1, "L"), (-1, "R")):
        blk = centered_box(*P.BEARING_SIZE, (P.X_REAR, side * P.BEARING_Y, 33.0))
        bore = cylinder(P.BEARING_BORE_RADIUS, 24.0, "y",
                        (P.X_REAR, side * P.BEARING_Y, P.WHEEL_Z))
        add(f"RearBearing_{tag}", blk.cut(bore).removeSplitter())
        add(f"FrontBracket_{tag}", make_front_bracket(side))
        guide = centered_box(*P.RACK_GUIDE_SIZE, (P.RACK_X, side * P.RACK_GUIDE_Y, 33.5))
        add(f"RackGuide_{tag}", guide)

    add("SteeringServo", centered_box(*P.SERVO_SIZE, P.SERVO_CENTER))
    add("ServoShaft", cylinder(P.SHAFT_RADIUS, P.SHAFT_X1 - P.SHAFT_X0, "x",
                               (0.5 * (P.SHAFT_X0 + P.SHAFT_X1), 0.0, P.SHAFT_Z)))
    add("Pinion", cylinder(P.PINION_RADIUS, P.PINION_HEIGHT, "z", P.PINION_CENTER))

    # ---- moving parts (neutral pose; updated by kinematics) ----
    add("Rack", make_rack(), P.placements_for_state(0.0)["Rack"])
    for side, tag in ((+1, "L"), (-1, "R")):
        neutral = P.placements_for_state(0.0)
        add(f"Knuckle_{tag}", make_knuckle(side), neutral[f"Knuckle_{tag}"])
        add(f"TieRod_{tag}", make_tie_rod(), neutral[f"TieRod_{tag}"])

    tire_shape = make_tire()
    rim_shape = make_rim()
    neutral = P.placements_for_state(0.0)
    static_pose = P.static_placements()
    for tag in ("FL", "FR"):
        add(f"Tire_{tag}", tire_shape, neutral[f"Tire_{tag}"])
        add(f"Rim_{tag}", rim_shape, neutral[f"Rim_{tag}"])
    for tag in ("RL", "RR"):
        add(f"Tire_{tag}", tire_shape, static_pose[f"Tire_R{tag[-1]}"])
        add(f"Rim_{tag}", rim_shape, static_pose[f"Rim_R{tag[-1]}"])

    # group for easy collapse in the tree
    group = doc.addObject("App::DocumentObjectGroup", "Assembly")
    group.Label = "AckermannChassis_Assembly"
    for o in objs.values():
        group.addObject(o)

    doc.recompute()

    # ------------------------------------------------------------------
    # Envelope sweep using exact FreeCAD bounding boxes
    # ------------------------------------------------------------------
    moving = ["Rack", "TieRod_L", "TieRod_R", "Knuckle_L", "Knuckle_R",
              "Tire_FL", "Tire_FR", "Rim_FL", "Rim_FR"]
    all_objs = list(objs.values())

    def apply_state(u):
        poses = P.placements_for_state(u)
        for name in moving:
            objs[name].Placement = pose_to_placement(poses[name])
        doc.recompute()

    apply_state(0.0)
    straight = global_bbox(all_objs)

    max_bb = {k: v for k, v in straight.items()}
    states = []
    for i in range(-20, 21):
        u = i / 20.0
        apply_state(u)
        bb = global_bbox(all_objs)
        states.append({"u": u, **bb})
        for k in ("xmin", "xmax", "ymin", "ymax", "zmin", "zmax", "size_x", "size_y", "size_z"):
            if k in ("xmin", "ymin", "zmin"):
                max_bb[k] = min(max_bb[k], bb[k])
            else:
                max_bb[k] = max(max_bb[k], bb[k])
    apply_state(0.0)  # leave document in neutral state

    sweep = {
        "limit": {"x": P.ENVELOPE_X, "y": P.ENVELOPE_Y, "z": P.ENVELOPE_Z},
        "straight": straight,
        "sweep": max_bb,
        "margin": {
            "x_each_side": 0.5 * (P.ENVELOPE_X - max_bb["size_x"]),
            "y_each_side": 0.5 * (P.ENVELOPE_Y - max_bb["size_y"]),
            "z": P.ENVELOPE_Z - max_bb["size_z"],
        },
        "pass": (
            max_bb["size_x"] <= P.ENVELOPE_X + 1e-6
            and max_bb["size_y"] <= P.ENVELOPE_Y + 1e-6
            and max_bb["size_z"] <= P.ENVELOPE_Z + 1e-6
        ),
        "samples": len(states),
        "s_max_mm": P.S_MAX,
    }
    with open(os.path.join(OUT_DIR, "envelope_check.json"), "w", encoding="utf-8") as fh:
        json.dump(sweep, fh, indent=2, ensure_ascii=False)

    print("ENVELOPE straight  size = %.2f x %.2f x %.2f mm" % (
        straight["size_x"], straight["size_y"], straight["size_z"]))
    print("ENVELOPE swept max size = %.2f x %.2f x %.2f mm  (limit 300 x 300 x 300) pass=%s" % (
        max_bb["size_x"], max_bb["size_y"], max_bb["size_z"], sweep["pass"]))
    print("ENVELOPE bbox x[%.2f, %.2f] y[%.2f, %.2f] z[%.2f, %.2f]" % (
        max_bb["xmin"], max_bb["xmax"], max_bb["ymin"], max_bb["ymax"], max_bb["zmin"], max_bb["zmax"]))

    # ------------------------------------------------------------------
    # Save native document + exchange formats
    # ------------------------------------------------------------------
    fcstd_path = os.path.join(OUT_DIR, "ackermann_chassis.FCStd")
    doc.saveAs(fcstd_path)

    import Import
    part_objs = [o for o in objs.values() if o.TypeId == "Part::Feature"]
    Import.export(part_objs, os.path.join(OUT_DIR, "ackermann_chassis.step"))

    chassis = objs["ChassisPlate"]
    chassis.Shape.exportStep(os.path.join(OUT_DIR, "chassis_plate.step"))
    try:
        chassis.Shape.exportStl(os.path.join(OUT_DIR, "chassis_plate.stl"))
    except Exception as exc:
        print("chassis STL export failed:", exc)

    # full assembly STL (global shapes, for preview)
    shapes = []
    for o in part_objs:
        s = o.Shape.copy()
        shapes.append(s)
    compound = Part.makeCompound(shapes)
    try:
        import MeshPart
        mesh = MeshPart.meshFromShape(
            Shape=compound, LinearDeflection=0.15, AngularDeflection=0.35, Relative=False
        )
        mesh.write(os.path.join(OUT_DIR, "assembly.stl"))
    except Exception as exc:
        print("assembly STL export via MeshPart failed, falling back:", exc)
        try:
            compound.exportStl(os.path.join(OUT_DIR, "assembly.stl"))
        except Exception as exc2:
            print("assembly STL export failed:", exc2)

    # clean stale FreeCAD backup files created when overwriting an existing doc
    for fname in os.listdir(OUT_DIR):
        if fname.endswith(".FCBak"):
            try:
                os.remove(os.path.join(OUT_DIR, fname))
            except OSError:
                pass

    print("SAVED", fcstd_path)
    return doc, objs


def main():
    doc, objs = build()
    if App.GuiUp:
        import FreeCADGui as Gui
        try:
            Gui.activeDocument().activeView().viewAxonometric()
            Gui.activeDocument().activeView().fitAll()
        except Exception:
            pass
        if os.environ.get("CHASSIS_GUI_EXIT") == "1":
            try:
                from PySide6.QtCore import QTimer
                from PySide6.QtWidgets import QApplication
                QTimer.singleShot(400, lambda: Gui.getMainWindow().close())
            except Exception:
                pass


# freecadcmd executes scripts with __name__ set to the module name, so accept
# both the normal Python and FreeCAD invocation forms.
if __name__ in ("__main__", "build_chassis"):
    main()
