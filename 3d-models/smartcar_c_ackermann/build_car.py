"""Rebuild a smart-car 'C-car' 4-wheel Ackermann model in FreeCAD.

Reference reconstruction based on public typical parameters:
wheelbase 260 mm, front wheel track 180 mm, rear twin independent motors,
front servo steering (low-profile 40x20x20 servo + horn + drag link -> rack),
long tie rods to steering arms, carbon/FRP lower plate, battery + control PCB.

Run: QT_QPA_PLATFORM=offscreen freecadcmd build_car.py
"""
from __future__ import annotations
import importlib.util, json, math, os, sys
import FreeCAD as App
import Part
from FreeCAD import Placement, Rotation, Vector

HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in globals() else os.getcwd()
if HERE not in sys.path:
    sys.path.insert(0, HERE)
_spec = importlib.util.spec_from_file_location("c_params", os.path.join(HERE, "params.py"))
P = importlib.util.module_from_spec(_spec); _spec.loader.exec_module(P)
OUT = os.path.join(HERE, "outputs"); os.makedirs(OUT, exist_ok=True)
VA, VX, VY = Vector(0, 0, 1), Vector(1, 0, 0), Vector(0, 1, 0)


def centered_box(sx, sy, sz, c=(0, 0, 0)):
    return Part.makeBox(sx, sy, sz, Vector(c[0]-sx/2, c[1]-sy/2, c[2]-sz/2))


def cylinder(r, h, axis="z", c=(0, 0, 0)):
    d = {"x": VX, "y": VY, "z": VA}[axis]
    base = Vector(c[0]-d.x*h/2, c[1]-d.y*h/2, c[2]-d.z*h/2)
    return Part.makeCylinder(r, h, base, d)


def sphere(r, c):
    return Part.makeSphere(r, Vector(*c))


def fuse_all(shapes):
    out = shapes[0]
    for s in shapes[1:]:
        out = out.fuse(s)
    return out.removeSplitter()


def cut_all(base, tools):
    tool = tools[0]
    for t in tools[1:]:
        tool = tool.fuse(t)
    return base.cut(tool).removeSplitter()


def prism_xy(points, z0, th):
    pts = [Vector(x, y, z0) for x, y in points]; pts.append(pts[0])
    return Part.Face(Part.makePolygon(pts)).extrude(Vector(0, 0, th))


def bar_xy(A, B, z, width, thick):
    dx, dy = B[0]-A[0], B[1]-A[1]; L = math.hypot(dx, dy); nx, ny = -dy/L, dx/L; h = width/2
    pts = [(A[0]+nx*h, A[1]+ny*h), (B[0]+nx*h, B[1]+ny*h), (B[0]-nx*h, B[1]-ny*h), (A[0]-nx*h, A[1]-ny*h)]
    return prism_xy(pts, z-thick/2, thick)


def rod_between(A, B, r, rball=0.0):
    a, b = Vector(*A), Vector(*B); d = b-a; L = d.Length; d.normalize()
    s = Part.makeCylinder(r, L, a, d)
    if rball > 0:
        s = s.fuse(Part.makeSphere(rball, a)).fuse(Part.makeSphere(rball, b))
    return s


def pose_to_pl(pose):
    x, y, z, yaw = pose
    return Placement(Vector(x, y, z), Rotation(VA, math.degrees(yaw)))


def make_plate():
    base = centered_box(P.PLATE_X1-P.PLATE_X0, 2*P.PLATE_HALF_W, P.PLATE_Z1-P.PLATE_Z0,
                        (0.5*(P.PLATE_X0+P.PLATE_X1), 0, 0.5*(P.PLATE_Z0+P.PLATE_Z1)))
    zc = 0.5*(P.PLATE_Z0+P.PLATE_Z1)
    cuts = []
    for x in (-132.0, 132.0):
        for y in (-48.0, 48.0):
            cuts.append(cylinder(3.0, 12, "z", (x, y, zc)))
    for x in (-90.0, -50.0, 0.0, 45.0, 85.0):
        for y in (-50.0, 50.0):
            cuts.append(cylinder(5.0, 12, "z", (x, y, zc)))
    return cut_all(base, cuts)


def make_tire():
    outer = cylinder(P.WHEEL_RADIUS, P.WHEEL_WIDTH, "y", (0, 0, 0))
    bore = cylinder(P.TIRE_INNER_R, P.WHEEL_WIDTH+20, "y", (0, 0, 0))
    tire = outer.cut(bore)
    for y in (-3.5, 3.5):
        ro = cylinder(P.WHEEL_RADIUS+2, 1.5, "y", (0, y, 0))
        ri = cylinder(P.WHEEL_RADIUS-1.0, 4.0, "y", (0, y, 0))
        tire = tire.cut(ro.cut(ri))
    return tire.removeSplitter()


def make_rim():
    rim = cylinder(P.RIM_RADIUS, P.RIM_WIDTH, "y", (0, 0, 0))
    holes = []
    for i in range(5):
        a = 2*math.pi*i/5
        holes.append(cylinder(4.0, P.RIM_WIDTH+4, "y", (11.0*math.cos(a), 0, 11.0*math.sin(a))))
    rim = cut_all(rim, holes)
    hub = cylinder(P.RIM_HUB_RADIUS, P.RIM_HUB_WIDTH, "y", (0, 0, 0))
    return rim.fuse(hub).removeSplitter()


def make_front_bridge():
    parts = []
    for side in (+1, -1):
        parts.append(centered_box(8.0, 8.0, 48.0, (P.X_FRONT, side*50.0, 42.0)))     # z18..66
        parts.append(cylinder(2.5, 51.0, "z", (P.X_FRONT, side*P.KINGPIN_HALF_TRACK, 43.5)))  # z18..69
    parts.append(centered_box(16.0, 162.0, 6.0, (P.X_FRONT, 0.0, 69.0)))            # bridge z66..72
    return fuse_all(parts)


def make_knuckle(side):
    parts = []
    # local origin = kingpin axis at wheel-centre height z=32.5
    parts.append(cylinder(4.5, 32.0, "z", (0, 0, 1.5)))          # barrel z18..50
    parts.append(cylinder(5.0, P.SCRUB_OFFSET, "y", (0, side*P.SCRUB_OFFSET/2, 0)))
    b = (-P.ARM_DX, -side*P.ARM_DY)
    parts.append(bar_xy((0, 0), b, 7.5, 6.0, 6.0))                # steering arm at global z=40
    parts.append(cylinder(2.5, 8.0, "z", (b[0], b[1], 7.5)))
    shape = fuse_all(parts)
    hole = cylinder(2.7, 40.0, "z", (0, 0, 0))
    return shape.cut(hole).removeSplitter()


def make_tie_rod():
    half = P.TIE_ROD_LEN/2
    rod = cylinder(2.0, P.TIE_ROD_LEN, "x", (0, 0, 0))
    return fuse_all([rod, sphere(3.0, (-half, 0, 0)), sphere(3.0, (half, 0, 0))])


def make_rack():
    bar = centered_box(P.RACK_BAR_W, P.RACK_BAR_LEN, P.RACK_BAR_H)
    p1 = cylinder(2.2, 8.0, "z", (0, P.RACK_HALF, 0))
    p2 = cylinder(2.2, 8.0, "z", (0, -P.RACK_HALF, 0))
    ball = sphere(P.RACK_PIN_BALL_RADIUS, (0, 0, 0))
    return fuse_all([bar, p1, p2, ball])


def make_servo():
    body = centered_box(*P.SERVO_SIZE, P.SERVO_CENTER)
    boss = cylinder(7.0, 1.2, "z", (P.SERVO_CENTER[0], 0, 38.6))
    shaft = cylinder(P.SERVO_SHAFT_RADIUS, 1.2, "z", (P.SERVO_CENTER[0], 0, 39.2))
    cable = centered_box(3.0, 8.0, 4.0, (P.SERVO_CENTER[0]-21.5, 0, 28.0))
    return fuse_all([body, boss, shaft, cable])


def make_servo_bracket():
    parts = []
    y0, y1 = P.SERVO_BRACKET_RAIL_Y; x0, x1 = P.SERVO_BRACKET_RAIL_X; z0, z1 = P.SERVO_BRACKET_RAIL_Z
    for side in (+1, -1):
        parts.append(centered_box(x1-x0, y1-y0, z1-z0, (0.5*(x0+x1), side*0.5*(y0+y1), 0.5*(z0+z1))))
    pz0, pz1 = P.SERVO_BRACKET_POST_Z
    for x in P.SERVO_BRACKET_POST_X:
        for side in (+1, -1):
            parts.append(centered_box(3.2, 3.2, pz1-pz0, (x, side*P.SERVO_BRACKET_POST_Y, 0.5*(pz0+pz1))))
    sz0, sz1 = P.SERVO_BRACKET_STRAP_Z
    for x in P.SERVO_BRACKET_POST_X:
        parts.append(centered_box(P.SERVO_BRACKET_STRAP_X, 2*(y1+0.5), sz1-sz0, (x, 0, 0.5*(sz0+sz1))))
    base = fuse_all(parts)
    cuts = [cylinder(1.7, 12, "z", (x, side*P.SERVO_BRACKET_POST_Y, 0.5*(sz0+sz1)))
            for x in P.SERVO_BRACKET_POST_X for side in (+1, -1)]
    return cut_all(base, cuts)


def make_horn():
    hub = cylinder(5.5, 3.4, "z", (0, 0, 0))
    arm = centered_box(P.SERVO_HORN_RADIUS, 6.0, 2.5, (0.5*P.SERVO_HORN_RADIUS, 0, 0))
    ball = sphere(2.8, (P.SERVO_HORN_RADIUS, 0, 0))
    pin = cylinder(2.2, 6.0, "z", (P.SERVO_HORN_RADIUS, 0, 0))
    shape = fuse_all([hub, arm, ball, pin])
    return shape.cut(centered_box(6.0, 2.4, 6.0, (7.5, 0, 0))).removeSplitter()


def make_link():
    half = P.STEERING_LINK_LEN/2
    rod = cylinder(P.STEERING_LINK_RADIUS, P.STEERING_LINK_LEN, "x", (0, 0, 0))
    return fuse_all([rod, sphere(P.STEERING_LINK_BALL_RADIUS, (-half, 0, 0)),
                     sphere(P.STEERING_LINK_BALL_RADIUS, (half, 0, 0))])


def make_motor(side):
    yc = side*38.0
    body = cylinder(18.0, 50.0, "y", (P.X_REAR, yc, 36.0))          # y 13..63, z18..54
    cap = cylinder(15.5, 3.0, "y", (P.X_REAR, side*64.0, 36.0))     # front cap toward gearbox
    return body.fuse(cap).removeSplitter()


def make_gearbox(side):
    box = centered_box(24.0, 18.0, 24.0, (P.X_REAR, side*72.0, 32.5))   # y63..81
    return box


def make_control_pcb():
    pcb = centered_box(75.0, 45.0, 1.6, (90.0, 0.0, 50.8))
    cuts = [cylinder(1.7, 6, "z", (90.0+sx*32.0, sy*17.0, 50.8)) for sx in (-1, 1) for sy in (-1, 1)]
    return cut_all(pcb, cuts)


def make_standoffs():
    out = []
    for sx in (-1, 1):
        for sy in (-1, 1):
            out.append(cylinder(3.0, 32.0, "z", (90.0+sx*32.0, sy*17.0, 34.0)))   # z18..50
    return out


COLORS = {
    "ChassisPlate": (0.16, 0.18, 0.21), "FrontBridge": (0.30, 0.55, 0.65),
    "Rack": (0.58, 0.61, 0.66), "RackGuide_L": (0.30, 0.55, 0.65), "RackGuide_R": (0.30, 0.55, 0.65),
    "ServoBracket": (0.30, 0.40, 0.50), "SteeringServo": (0.11, 0.12, 0.15),
    "ServoHorn": (0.78, 0.80, 0.84), "SteeringLink": (0.90, 0.72, 0.25),
    "Knuckle_L": (0.90, 0.45, 0.12), "Knuckle_R": (0.90, 0.45, 0.12),
    "TieRod_L": (0.20, 0.72, 0.45), "TieRod_R": (0.20, 0.72, 0.45),
    "RearMotor_L": (0.20, 0.25, 0.38), "RearMotor_R": (0.20, 0.25, 0.38),
    "Gearbox_L": (0.42, 0.45, 0.50), "Gearbox_R": (0.42, 0.45, 0.50),
    "Tire_FL": (0.06, 0.06, 0.07), "Tire_FR": (0.06, 0.06, 0.07),
    "Tire_RL": (0.06, 0.06, 0.07), "Tire_RR": (0.06, 0.06, 0.07),
    "Rim_FL": (0.85, 0.85, 0.88), "Rim_FR": (0.85, 0.85, 0.88),
    "Rim_RL": (0.85, 0.85, 0.88), "Rim_RR": (0.85, 0.85, 0.88),
    "Battery": (0.62, 0.22, 0.22), "BatteryTray": (0.22, 0.28, 0.34),
    "BatteryStrap": (0.07, 0.07, 0.08), "ControlPCB": (0.10, 0.45, 0.24),
    "PCBStandoff": (0.80, 0.66, 0.25), "Bumper_Front": (0.08, 0.08, 0.09),
    "Bumper_Rear": (0.08, 0.08, 0.09),
}


def build():
    doc = App.newDocument("SmartCarC_Ackermann")
    doc.Label = "SmartCarC_Ackermann_Reconstruction"
    doc.Comment = "Smart-car C-car 4-wheel Ackermann reference model reconstructed in FreeCAD (mm)."
    objs = {}

    def add(name, label, shape, pose=(0, 0, 0, 0), color=None, transparency=0):
        if not shape.Placement.isIdentity():
            print("WARNING placement not identity:", name)
        o = doc.addObject("Part::Feature", name); o.Label = label; o.Shape = shape
        o.Placement = pose_to_pl(pose)
        col = color or COLORS.get(name, (0.5, 0.5, 0.5))
        if App.GuiUp:
            try:
                o.ViewObject.ShapeColor = col
                o.ViewObject.LineColor = tuple(c*0.6 for c in col)
                o.ViewObject.DisplayMode = "Flat Lines"
                o.ViewObject.Deviation = 0.05
                o.ViewObject.Visibility = True
                if transparency:
                    o.ViewObject.Transparency = transparency
            except Exception:
                pass
        objs[name] = o
        return o

    # chassis & supports
    add("ChassisPlate", "ChassisPlate_3mm_FRP", make_plate())
    add("FrontBridge", "FrontSteeringBridge", make_front_bridge())
    add("Bumper_Front", "Bumper_Front", centered_box(8, 110, 10, (149, 0, 27)))
    add("Bumper_Rear", "Bumper_Rear", centered_box(8, 110, 10, (-149, 0, 27)))
    for side, tag in ((+1, "L"), (-1, "R")):
        add(f"RackGuide_{tag}", f"RackGuide_{tag}",
            cut_all(centered_box(14, 8, 28, (P.RACK_X, side*P.RACK_GUIDE_Y, 32.0)),
                    [centered_box(12, 12, 10, (P.RACK_X, side*P.RACK_GUIDE_Y, P.RACK_Z))]))
    # steering
    add("Rack", "SteeringRack", make_rack(), P.placements_for_state(0.0)["Rack"])
    neutral = P.placements_for_state(0.0)
    add("ServoBracket", "ServoBracket_40x20", make_servo_bracket())
    add("SteeringServo", "SteeringServo_LowProfile_40x20x20", make_servo())
    add("ServoHorn", "ServoHorn_R14", make_horn(), neutral["ServoHorn"])
    add("SteeringLink", "SteeringDragLink", make_link(), neutral["SteeringLink"])
    for side, tag in ((+1, "L"), (-1, "R")):
        add(f"Knuckle_{tag}", f"SteeringKnuckle_{tag}", make_knuckle(side), neutral[f"Knuckle_{tag}"])
        add(f"TieRod_{tag}", f"TieRod_{tag}", make_tie_rod(), neutral[f"TieRod_{tag}"])
    # rear twin drive
    for side, tag in ((+1, "L"), (-1, "R")):
        add(f"RearMotor_{tag}", f"RearMotor_540_{tag}", make_motor(side))
        add(f"Gearbox_{tag}", f"RearGearbox_{tag}", make_gearbox(side))
    # wheels
    tire, rim = make_tire(), make_rim()
    static = P.static_placements()
    for tag in ("FL", "FR"):
        add(f"Tire_{tag}", f"Tire_{tag}", tire, neutral[f"Tire_{tag}"])
        add(f"Rim_{tag}", f"Rim_{tag}", rim, neutral[f"Rim_{tag}"])
    for tag in ("RL", "RR"):
        add(f"Tire_{tag}", f"Tire_{tag}", tire, static[f"Tire_R{tag[-1]}"])
        add(f"Rim_{tag}", f"Rim_{tag}", rim, static[f"Rim_R{tag[-1]}"])
    # electronics
    add("Battery", "Battery_2S_LiPo_100x40x20", centered_box(100, 40, 20, (-55, 0, 28)))
    tray = centered_box(104, 44, 9, (-55, 0, 22.5)).cut(centered_box(101, 41, 12, (-55, 0, 22.5)))
    add("BatteryTray", "BatteryTray", tray, color=COLORS["BatteryTray"])
    for i, x in enumerate((-85.0, -25.0)):
        top = centered_box(8, 44.4, 1.2, (x, 0, 38.6))
        l1 = centered_box(8, 1.2, 20.0, (x, -21.2, 29.0)); l2 = centered_box(8, 1.2, 20.0, (x, 21.2, 29.0))
        add(f"BatteryStrap_{i+1}", f"BatteryStrap_{i+1}", fuse_all([top, l1, l2]), color=COLORS["BatteryStrap"])
    add("ControlPCB", "ControlPCB_75x45", make_control_pcb())
    for i, s in enumerate(make_standoffs()):
        add(f"PCBStandoff_{i+1}", f"PCBStandoff_{i+1}", s, color=COLORS["PCBStandoff"])

    grp = doc.addObject("App::DocumentObjectGroup", "Assembly")
    grp.Label = "SmartCarC_Assembly"
    for o in objs.values():
        grp.addObject(o)
    doc.recompute()

    # envelope sweep over steering states
    moving = ["Rack", "ServoHorn", "SteeringLink", "TieRod_L", "TieRod_R", "Knuckle_L", "Knuckle_R",
              "Tire_FL", "Tire_FR", "Rim_FL", "Rim_FR"]
    def apply(u):
        poses = P.placements_for_state(u)
        for nm in moving:
            objs[nm].Placement = pose_to_pl(poses[nm])
        doc.recompute()
    def bbox():
        v = [1e9, -1e9, 1e9, -1e9, 1e9, -1e9]
        for o in objs.values():
            b = o.Shape.BoundBox
            v[0] = min(v[0], b.XMin); v[1] = max(v[1], b.XMax)
            v[2] = min(v[2], b.YMin); v[3] = max(v[3], b.YMax)
            v[4] = min(v[4], b.ZMin); v[5] = max(v[5], b.ZMax)
        return v
    apply(0.0); st = bbox(); mx = list(st)
    for i in range(-20, 21):
        apply(i/20.0); v = bbox()
        for k in (0, 2, 4): mx[k] = min(mx[k], v[k])
        for k in (1, 3, 5): mx[k] = max(mx[k], v[k])
    apply(0.0)
    env = {"straight": {"x": st[1]-st[0], "y": st[3]-st[2], "z": st[5]-st[4]},
           "sweep": {"x": mx[1]-mx[0], "y": mx[3]-mx[2], "z": mx[5]-mx[4]},
           "bbox": {"xmin": mx[0], "xmax": mx[1], "ymin": mx[2], "ymax": mx[3], "zmin": mx[4], "zmax": mx[5]},
           "s_max_mm": P.S_MAX}
    with open(os.path.join(OUT, "envelope.json"), "w") as f:
        json.dump(env, f, indent=2)
    vols = {n: round(float(o.Shape.Volume), 2) for n, o in objs.items()}
    with open(os.path.join(OUT, "volumes.json"), "w") as f:
        json.dump(vols, f, indent=2)
    print("ENVELOPE straight", env["straight"], "sweep", env["sweep"], "parts", len(objs))

    fcstd = os.path.join(OUT, "smartcar_c_ackermann.FCStd")
    doc.saveAs(fcstd)
    import Import
    Import.export(list(objs.values()), os.path.join(OUT, "smartcar_c_ackermann.step"))
    try:
        objs["ChassisPlate"].Shape.exportStl(os.path.join(OUT, "chassis_plate.stl"))
        import MeshPart
        comp = Part.makeCompound([o.Shape.copy() for o in objs.values()])
        mesh = MeshPart.meshFromShape(Shape=comp, LinearDeflection=0.2, AngularDeflection=0.4, Relative=False)
        mesh.write(os.path.join(OUT, "assembly.stl"))
    except Exception as e:
        print("STL export issue", e)
    for f in os.listdir(OUT):
        if f.endswith(".FCBak"):
            os.remove(os.path.join(OUT, f))
    print("SAVED", fcstd)


def main():
    build()
    if App.GuiUp:
        try:
            import FreeCADGui as Gui
            Gui.activeDocument().activeView().viewAxonometric(); Gui.activeDocument().activeView().fitAll()
        except Exception:
            pass


if __name__ == "__main__":
    main()
elif __name__ == "build_car" and any(os.path.basename(a) == "build_car.py" for a in sys.argv):
    main()
