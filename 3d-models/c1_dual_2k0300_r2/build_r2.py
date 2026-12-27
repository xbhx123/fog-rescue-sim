"""C1 R2: use the stock C1 pan and the reusable R1 component models."""

import csv
import json
import math
import sys

import FreeCAD as App
import FreeCADGui as Gui
import ImportGui
import JointObject
import MeshPart
import Part
import r2_layout as S
from FreeCAD import Vector as V

sys.path.insert(0, str(S.R1))
import build_r1 as r1
from build_r1 import block, cyl, drill, fuse, hex_prism, ring, world
from validation import check

OUT, PCB = S.OUT, S.PCB
FRONT = "11 · 前舱 A / RTOS 控制"
REAR = "12 · 后舱 B / Linux 视觉"
POWER = "13 · 中置电源"
SCREEN = "14 · 屏架与拍屏相机"
HOOD = "15 · 可拆遮光罩与定位板"
SENSOR = "16 · 前向测距"


def log(obj):
    print(obj, file=sys.__stderr__, flush=True)


def hexagon(x, y, z, h, flat, bore):
    return drill(
        hex_prism(flat / math.sqrt(3), h, "z", (x, y, z + h / 2), math.pi / 6),
        [(x, y)],
        bore,
    )


def screw(x, y, z, length, d, up):
    # Simplified ISO 7380-1 button socket head. z denotes the bearing plane.
    dia, height, key = {3: (5.7, 1.65, 2), 2.5: (4.7, 1.5, 1.5)}[d]
    sign = 1 if up else -1
    head = cyl(dia / 2, height, "z", (x, y, z - sign * height / 2))
    head = head.cut(
        hex_prism(key / math.sqrt(3), height, "z", (x, y, z - sign * height))
    )
    return head.fuse(cyl(d / 2, length, "z", (x, y, z + sign * length / 2)))


class Revision(r1.Car):
    def __init__(self):
        super().__init__()
        d = self.doc
        d.Label = "C1 R2 · 原孔安装 · 双逐飞 LS2K0300"
        d.Assembly.Label = "C1_R2_Ackermann"
        d.Comment = "R2 | Original C1 pan | Direct-mounted A/B | +X forward | mm"
        d.ChassisPan.Label = "C1 · 原底板 / 保留原孔槽"
        self.bom = []
        self.source = App.openDocument(str(S.R1 / "outputs/C1_R1.FCStd"))
        App.setActiveDocument(d.Name)
        for tag in ("L", "R"):
            key = "KingpinSpring_" + tag
            self.stock[key].Shape = world(self.source.getObject(key))
        # Keep the tower untouched. Model small radii on the servo case so
        # the square placeholder corners no longer pierce the moulded opening.
        servo = d.SteeringServo.Shape
        limit = block(129, 0, 21.99, 44, 24, 1.1)
        for s in (-1, 1):
            corner = block(129, s * 9.5, 22, 40, 1, 1)
            arc = cyl(1, 42, "x", (129, s * 9, 23))
            servo = servo.cut(corner.cut(arc).common(limit))
        d.SteeringServo.Shape = servo.removeSplitter()

    def copy(self, group, key, dx=0, dy=0, dz=0, ref=False):
        src = self.source.getObject(key)
        shape = world(src)
        shape.translate(V(dx, dy, dz))
        color = "".join(f"{round(c * 255):02x}" for c in src.ViewObject.ShapeColor[:3])
        return self.add(group, key, shape, color, src.Label.split(" · ", 1)[-1], ref)

    def stock_item(self, group, key, shapes, kind, spec, color=r1.SILVER):
        self.bom.append((group[:2], key, kind, spec, len(shapes)))
        self.add(group, key, shapes, color, f"{len(shapes)} × {kind} {spec}")

    def bolts(self, group, key, pts, z, length, d=3, up=False):
        self.stock_item(
            group,
            key,
            [screw(x, y, z, length, d, up) for x, y in pts],
            "内六角圆头螺钉",
            f"M{d}×{length} 全牙",
        )

    def nuts(self, group, key, pts, z, d=3):
        flat, h = (5.5, 2.4) if d == 3 else (5, 2)
        self.stock_item(
            group,
            key,
            [hexagon(x, y, z, h, flat, d) for x, y in pts],
            "六角螺母",
            f"M{d} 对边{flat} 厚{h}",
        )

    def posts(self, group, key, pts, z, length, d=3, male=False):
        shapes = []
        for x, y in pts:
            post = hexagon(x, y, z, length, 5, d)
            if male:
                # 6 mm stud on the lower end; leave the top tapped hole open.
                post = post.fuse(
                    cyl(d / 2, length - 2, "z", (x, y, z - 6 + (length - 2) / 2))
                ).removeSplitter()
            shapes.append(post)
        self.stock_item(
            group,
            key,
            shapes,
            "单通六角铜柱" if male else "双通六角铜柱",
            f"M{d}×{length}" + ("+6" if male else "") + " 对边5",
            r1.GOLD,
        )

    def hardware(self):
        # The front crossbridge starts only 2 mm behind the front hole axis.
        # Only the 3 mm threaded shank passes through that gap.
        a = S.BOARDS["A"]["holes"]
        self.posts(FRONT, "ABase40", a[:2], 13, 40)
        self.posts(FRONT, "AUpper30", a[:2], 53, 30, male=True)
        self.bolts(FRONT, "ABottom", a[:2], 9, 10, up=True)
        self.bolts(FRONT, "AStud45", a[2:], 9, 45, up=True)
        self.nuts(FRONT, "AApronNuts", a[2:], 13)
        self.nuts(FRONT, "ALockNuts", a[2:], 45.6)
        self.posts(FRONT, "ANose35", a[2:], 48, 35)
        self.bolts(FRONT, "ATop", a, 83 + S.T, 6)

        b = S.BOARDS["B"]["holes"]
        self.posts(REAR, "BBase30", b[:2], 13, 30)
        self.bolts(REAR, "BBottom", b[:2], 9, 10, up=True)
        # Single stepped locator: toe on the pan, heel on the bumper. Tongue
        # keys in the stock 6 mm slot. Large washers bridge it on the underside.
        saddle = fuse(
            [
                block(-114.75, 0, 19.5, 15.5, 34, 3.5),
                block(-109, 0, 13, 4, 34, 6.5),
                block(-114, 0, 10.5, 5.4, 34, 9),
            ]
        )
        # Clear the raised centreline moulding without cutting the stock pan.
        saddle = saddle.cut(block(-109, 0, 12.5, 6, 3, 1))
        saddle = drill(saddle, b[2:], 3.4)
        self.add(REAR, "SlotSaddle", saddle, r1.FRAME, "后槽定位鞍座 / 1 件")
        self.stock_item(
            REAR,
            "SlotWashers",
            [ring(x, y, 8.2, 9, 9, 3.2) for x, y in b[2:]],
            "大平垫",
            "M3 3.2×9×0.8",
        )
        self.bolts(REAR, "SlotBolts", b[2:], 8.2, 20, up=True)
        self.posts(REAR, "BBase20", b[2:], 23, 20)
        self.posts(REAR, "BUpper30", b, 43, 30, male=True)
        self.bolts(REAR, "BTop", b, 73 + S.T, 6)
        for group, key, pts, length, d, t in [
            (SCREEN, "Optic", S.OPTIC, 40, 3, 3),
            (POWER, "Power", S.POWER, 10, 3, 1.6),
            (POWER, "Tray", S.TRAY, 10, 2.5, 2),
        ]:
            self.posts(group, key + "Pillars", pts, 13, length, d)
            self.bolts(group, key + "Bottom", pts, 9, 8, d, True)
            self.bolts(group, key + "Top", pts, 13 + length + t, 6, d)
        self.bolts(HOOD, "HoodTop", S.HOOD, 59, 10, 2.5)
        self.nuts(HOOD, "HoodNuts", S.HOOD, 51, 2.5)

    def electronics(self, tag, board):
        group = FRONT if tag == "A" else REAR
        x, y, z = board["center"]
        width, height = board["size"]
        plate = drill(block(x, y, z, width, height, S.T, S.R), board["holes"], S.HOLE)
        self.add(
            group,
            tag + "Carrier",
            plate,
            r1.MINT if tag == "A" else r1.BLUE,
            f"原孔直装 PCB {width}×{height}×{S.T}",
        )
        local = plate.copy()
        local.translate(V(-x, -y, -z))
        local.exportStep(str(PCB / f"carrier_{tag}.step"))
        oldx, oldz, _, _ = r1.L.NODES[tag]
        dz = z - (oldz + r1.L.FRAME + r1.L.GAP)
        for key in (
            "SeekFreeLS2K0300",
            "Headers",
            "HeaderTips",
            "Devices",
            "Sink",
            "Reset",
            "USB",
            "Tongues",
            "PlugZone",
            "Free",
            "Silk",
        ):
            center = board["free"] if key in ("Free", "Silk") else board["module"]
            self.copy(
                group, tag + key, center[0] - oldx, 0, dz, key in ("Free", "PlugZone")
            )
        self.add(
            group,
            tag + "Terminal",
            [block(u, v, z + S.T, 8, 24, 8, 1) for u, v in board["io"]],
            r1.INK,
            "侧边接口占位",
        )
        self.add(
            group,
            tag + "Contacts",
            [
                block(u, v + i * 2.54, z + S.T + 8, 4, 1.3, 0.35)
                for u, v in board["io"]
                for i in range(-4, 5)
            ],
            r1.GOLD,
            "接口示意",
        )

    def accessories(self):
        for tag, board in S.BOARDS.items():
            self.electronics(tag, board)
        for group, shift, names in [
            (POWER, 1, "BatteryTray Pack2S Straps"),
            (POWER, 0, "PowerBoard DriverSinks Regulator PowerIO PackIO"),
            (
                SCREEN,
                -1,
                "OpticBridge Display Glass Map FPV Cradle Pads CameraSeat Camera M12 OpticalGlass Sight",
            ),
            (HOOD, -1, "Hood IRBase IRBoard IRWindows"),
            (SENSOR, -1, "ToFBracket RangePCB RangeHeads RangeGlass"),
        ]:
            for name in names.split():
                self.copy(group, name, dz=shift, ref=name == "Sight")
        App.closeDocument(self.source.Name)
        self.doc.recompute()

    def access(self):
        # Check bit access from above with both the chosen modules and the
        # reserved component envelopes populated. Omit the screw being serviced.
        errors = []
        for tag, board in S.BOARDS.items():
            for x, y in board["holes"]:
                start = board["center"][2] + S.T
                bit = cyl(3.5, 55, "z", (x, y, start + 27.5))
                for key, obj in {**self.parts, **self.zones}.items():
                    if key == tag + "Top":
                        continue
                    other = world(obj)
                    if (
                        bit.BoundBox.intersect(other.BoundBox)
                        and bit.common(other).Volume > 1e-5
                    ):
                        errors.append((tag, x, y, key))
        assert not errors, errors

        def gap(a, b):
            return round(world(a).distToShape(world(b))[0], 3)

        d = self.doc
        return {
            "access_diameter_mm": 7,
            "accessible_top_screws": 8,
            "stud_bridge_gap_mm": gap(d.AStud45, d.FrontCrossBridge),
            "front_pcb_tower_mm": gap(d.ACarrier, d.ServoTower),
            "rear_pcb_tire_mm": gap(d.BCarrier, d.Tire_RL),
            "saddle_axle_mm": gap(d.SlotSaddle, d.RearAxle_L),
        }

    def export(self):
        self.ref.Visibility = False
        self.doc.recompute()
        view = Gui.activeDocument().activeView()
        view.viewAxonometric()
        view.fitAll()
        self.doc.saveAs(str(OUT / "C1_R2.FCStd"))
        ImportGui.export([self.doc.Assembly], str(OUT / "C1_R2.step"))
        for key in (
            "SlotSaddle",
            "BatteryTray",
            "CameraSeat",
            "Cradle",
            "ToFBracket",
            "Hood",
        ):
            s = world(self.parts[key])
            b = s.BoundBox
            s.translate(V(-b.XMin, -b.YMin, -b.ZMin))
            s.exportStep(str(S.PRINT / f"{key}.step"))
            MeshPart.meshFromShape(
                Shape=s, LinearDeflection=0.05, AngularDeflection=0.16, Relative=False
            ).write(str(S.PRINT / f"{key}.stl"))
        for k in ("OpticBridge", "PowerBoard", "RangePCB"):
            world(self.parts[k]).exportStep(
                str((OUT if k == "OpticBridge" else PCB) / f"{k}.step")
            )
        for k, obj in {**self.stock, **self.parts}.items():
            MeshPart.meshFromShape(
                Shape=world(obj),
                LinearDeflection=0.1,
                AngularDeflection=0.25,
                Relative=False,
            ).write(str(S.CACHE / f"{k}.stl"))
        (S.CACHE / "parts.json").write_text(json.dumps(self.meta))
        with (OUT / "fasteners.csv").open("w", encoding="utf-8-sig") as f:
            rows = csv.writer(f)
            rows.writerow(["类别", "规格 mm", "安装数量", "模型位置"])
            for kind, spec in sorted({(a, b) for _, _, a, b, _ in self.bom}):
                where = {k: n for _, k, a, b, n in self.bom if (a, b) == (kind, spec)}
                rows.writerow(
                    [
                        kind,
                        spec,
                        sum(where.values()),
                        " / ".join(f"{k} ×{v}" for k, v in where.items()),
                    ]
                )


def verify(report):
    d = App.openDocument(str(OUT / "C1_R2.FCStd"))
    d.recompute()
    objs = [
        o
        for o in d.Objects
        if o.TypeId == "Part::Feature" and o not in d.Clearance.Group
    ]
    assert len(objs) == report["features"] and all(o.Shape.isValid() for o in objs)
    assert d.Assembly.solve() == 0

    def angles():
        return [
            round(
                d.getObject("Knuckle_" + tag + "_Body").Placement.Rotation.toEuler()[0],
                4,
            )
            for tag in ("L", "R")
        ]

    report["neutral_deg"] = angles()
    assert max(map(abs, angles())) < 0.01
    d.ServoHornBody.Placement = r1.C.make_placement(
        r1.P.solve_steering_with_bump(1)["poses"]["ServoHornBody"]
    )
    lock = d.Joints.newObject("App::FeaturePython", "TestHornLock")
    JointObject.GroundedJoint(lock, d.ServoHornBody)
    d.recompute()
    assert d.Assembly.solve() == 0
    report["full_left_deg"] = angles()
    assert abs(angles()[0] - 28) < 0.05 and abs(angles()[1] - 21.42) < 0.05
    count = sum(len(o.Shape.Solids) for o in objs)
    App.closeDocument(d.Name)
    s = Part.read(str(OUT / "C1_R2.step"))
    b = s.optimalBoundingBox(False, False)
    dims = [round(k, 3) for k in (b.XLength, b.YLength, b.ZLength)]
    report.update(step_mm=dims, solids=len(s.Solids))
    assert count == len(s.Solids) and dims == report["straight_mm"]
    report["colored_items"] = (OUT / "C1_R2.step").read_bytes().count(b"STYLED_ITEM(")
    assert report["colored_items"] == count
    for tag, board in S.BOARDS.items():
        carrier = Part.read(str(PCB / f"carrier_{tag}.step"))
        w, h = board["size"]
        volume = (
            w * h - (4 - math.pi) * S.R**2 - 4 * math.pi * (S.HOLE / 2) ** 2
        ) * S.T
        assert carrier.isValid() and abs(carrier.Volume - volume) < 0.001
        for x, y in board["holes"]:
            u, v, _ = board["center"]
            assert carrier.common(cyl(1.64, 3, "z", (x - u, y - v, 0.8))).Volume < 1e-6


def build():
    for path in [PCB, S.PRINT, S.CACHE]:
        path.mkdir(parents=True, exist_ok=True)
    r1.L.CACHE = S.CACHE
    car = Revision()
    original = world(car.doc.ChassisPan)
    car.hardware()
    car.accessories()
    report = check(car)
    report["service"] = car.access()
    pan = world(car.doc.ChassisPan)
    report["pan_delta_mm3"] = original.cut(pan).Volume + pan.cut(original).Volume
    assert report["pan_delta_mm3"] < 1e-5
    log(report)
    if report["errors"]:
        raise RuntimeError("Interference or geometry errors")
    car.export()
    App.closeDocument(car.doc.Name)
    verify(report)
    (OUT / "checks.json").write_text(json.dumps(report, indent=2))
    log(report)
