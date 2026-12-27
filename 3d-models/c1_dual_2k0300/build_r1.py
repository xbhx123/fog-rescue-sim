"""Build on a copy of the jointed C1 reconstruction. Run with build.FCMacro."""

import csv
import json
import sys

import FreeCAD as App
import FreeCADGui as Gui
import ImportGui
import layout as L
import MeshPart
import Part
from FreeCAD import Vector as V

sys.path.insert(0, str(L.BASE))
import build_c1 as C
from build_c1 import box, cyl, hex_prism
from build_c1 import fuse_all as fuse

P = C.P
OUT, PCB = L.OUT, L.PCB
INK, FRAME, SILVER = "232b38", "384657", "b9c6d1"
GOLD, MINT, BLUE, AMBER = "e5ad4d", "07857a", "1767b0", "f58a32"
BLACK, WHITE, CORE = "151a21", "e6edf2", "164675"


def col(h):
    return tuple(int(h[i : i + 2], 16) / 255 for i in (0, 2, 4))


def block(x, y, bottom, w, h, t, r=0):
    s = box(w, h, t, (x, y, bottom + t / 2))
    if r:
        s = s.makeFillet(r, [e for e in s.Edges if abs(e.tangentAt(0).z) > 0.99])
    return s


def drill(shape, points, diameter):
    tools = [cyl(diameter / 2, 180, "z", (x, y, 80)) for x, y in points]
    return shape.cut(tuple(tools)).removeSplitter()


def ring(x, y, lo, hi, outer, inner):
    return cyl(outer / 2, hi - lo, "z", (x, y, (lo + hi) / 2)).cut(
        cyl(inner / 2, hi - lo + 1, "z", (x, y, (lo + hi) / 2))
    )


def screw(x, y, z, length, down=True, dia=3):
    sign = 1 if down else -1
    cap = cyl(dia * 0.92, 2, "z", (x, y, z + sign))
    cap = cap.cut(hex_prism(dia * 0.46, 1.6, "z", (x, y, z + sign * 1.7)))
    return cap.fuse(cyl(dia * 0.48, length, "z", (x, y, z - sign * length / 2)))


def carrier():
    return drill(block(0, 0, 0, L.W, L.H, L.T, L.R), L.HOLES, L.DRILL)


def world(o):
    sh = o.Shape.copy()
    sh.Placement = o.getGlobalPlacement()
    return sh


class Car:
    def __init__(self):
        self.doc = d = App.openDocument(str(L.BASE / "outputs/boshi_c1_official.FCStd"))
        d.Label = "C1 R1 · 雾境驰援 · 2 × SeekFree LS2K0300"
        d.Assembly.Label = "C1_R1_Ackermann"
        d.Comment = "C1 derivative | mm | +X forward | R1 | ECAD and optical envelopes"
        self.stock = {o.Name: o for o in d.Objects if o.TypeId == "Part::Feature"}
        # The user's reference document can be saved anywhere along its travel.
        # Reset all front joints in this copy before measuring or exporting it.
        for body, pose in P.solve_steering_with_bump(0)["poses"].items():
            d.getObject(body).Placement = C.make_placement(pose)
        self.parts, self.groups, self.zones = {}, {}, {}
        self.meta = {}
        for n, o in self.stock.items():
            color = C.MATS[n][0]
            o.ViewObject.ShapeColor = color
            self.meta[n] = {"color": color, "group": "C1"}
        d.Joints.Visibility = False
        # Detached local joint coordinates: FreeCAD 26 expects separate element
        # and vertex entries on restore, even when both are intentionally blank.
        for joint in d.Joints.Group:
            for key in ("Reference1", "Reference2"):
                if hasattr(joint, key):
                    body, sub = getattr(joint, key)
                    if len(sub) < 2:
                        setattr(joint, key, (body, ["", ""]))
        self.ref = d.addObject("App::DocumentObjectGroup", "Clearance")
        self.ref.Label = "90 · 设计净空（空格显示，排除于 STEP）"

    def add(self, group, name, shape, color, note, ref=False):
        if isinstance(shape, list):
            shape = Part.makeCompound(shape)
        d = self.doc
        if group not in self.groups:
            g = d.addObject("App::DocumentObjectGroup", "R1_" + group.split()[0])
            g.Label = group
            d.ChassisBody.addObject(g)
            self.groups[group] = g
        o = d.addObject("Part::Feature", name)
        o.Shape, o.Label = shape, name + " · " + note
        (self.ref if ref else self.groups[group]).addObject(o)
        vw = o.ViewObject
        vw.ShapeColor, vw.LineColor = col(color), tuple(0.48 * v for v in col(color))
        vw.DisplayMode, vw.Deviation = "Shaded", 0.1
        if ref:
            vw.Transparency = 68
            self.zones[name] = o
        else:
            self.parts[name] = o
            self.meta[name] = {
                "color": col(color),
                "group": group.split()[0],
                "note": note,
            }
        return o

    def pan(self):
        # Keep outside profile, wheelbase and suspension datums. Leave solid lands
        # for two tail pillars between the rear half-shafts and the shortened slot.
        old = P.REAR_FLOOR_SLOT
        try:
            P.REAR_FLOOR_SLOT = (-117.0, -111.0, -24.0, 24.0)
            pan = C.make_chassis()
        finally:
            P.REAR_FLOOR_SLOT = old
        extra = L.feet("A") + L.feet("B")[:2]
        pan = drill(pan, extra, 3.2)
        self.doc.ChassisPan.Shape = pan
        self.doc.ChassisPan.Label = "R1 · 自制底板 4 mm / C1 安装基准"
        pan.exportStep(str(OUT / "C1_R1_pan.step"))
        # Relieve the two lower moulded window corners around the servo case.
        tower = self.doc.ServoTower
        tower.Shape = tower.Shape.cut(box(19, 20.4, 3, (129, 0, 23.2))).removeSplitter()
        # Replace the stock chain of tiny cylinders/balls (fragile on BREP
        # restore) by one continuous round wire on each kingpin.
        for side, tag in [(1, "L"), (-1, "R")]:
            h = P.SPRING_Z1 - P.SPRING_Z0
            path = Part.makeHelix(h / P.SPRING_TURNS, h, P.SPRING_MEAN_R)
            e = path.Edges[0]
            wire = Part.Wire(
                Part.makeCircle(P.SPRING_WIRE_R, e.valueAt(0), e.tangentAt(0))
            )
            spring = Part.Wire(path.Edges).makePipeShell([wire], True, True)
            spring.translate(V(P.X_KINGPIN, side * P.Y_KINGPIN, P.SPRING_Z0))
            self.stock["KingpinSpring_" + tag].Shape = spring

    def pillars(self, group, tag, xy, top, sheet, dia=3):
        def many(f):
            return [f(x, y) for x, y in xy]

        self.add(
            group,
            tag + "Pillars",
            many(lambda x, y: ring(x, y, 13, top, 6, dia)),
            FRAME,
            f"{len(xy)} × Ø6 / M{dia} / L{top - 13:g}",
        )
        self.add(
            group,
            tag + "Bolts",
            many(lambda x, y: screw(x, y, 9, 8 if dia == 2.5 else 10, False, dia))
            + many(lambda x, y: screw(x, y, top + sheet, 6, True, dia)),
            SILVER,
            "上下对锁 / 螺纹简化",
        )

    def node(self, tag):
        cx, z0, turn, _ = L.NODES[tag]
        group = {"A": "11 · 前舱 A / RTOS 控制", "B": "12 · 后舱 B / Linux 视觉"}[tag]
        role = "RTOS" if tag == "A" else "Linux"
        color = MINT if tag == "A" else BLUE
        top = z0 + L.FRAME
        z = top + L.GAP
        pins = [(cx + x, y) for x, y in L.HOLES]
        foot = L.feet(tag)
        self.pillars(group, tag, foot, z0, L.FRAME)
        frame = block(cx, 0, z0, 82, 120, L.FRAME, 6)
        frame = frame.cut(block(cx, 0, z0 - 1, 48 if tag == "A" else 46, 54, 5, 6))
        for s in [-1, 1]:
            frame = frame.cut(block(cx, s * 43, z0 - 1, 48, 14, 5, 5))
        if tag == "A":
            frame = frame.fuse(block(148, 0, z0, 16, 92, L.FRAME, 3)).removeSplitter()
        frame = drill(frame, foot + pins, 3.3)
        self.add(group, tag + "Frame", frame, FRAME, "镂空转接架 / 2.5 mm")
        frame.exportStep(str(OUT / f"frame_{tag}.step"))
        self.add(
            group,
            tag + "Spacers",
            [ring(x, y, top, z, 6, 3) for x, y in pins],
            GOLD,
            "4 × M3×8 铜柱",
        )
        self.add(
            group,
            tag + "Fasteners",
            [screw(x, y, z + L.T, 5) for x, y in pins]
            + [screw(x, y, z0, 6, False) for x, y in pins],
            SILVER,
            "M3×5 + M3×6",
        )

        def put(key, shape, c, desc, ref=False):
            if isinstance(shape, list):
                shape = Part.makeCompound(shape)
            shape.rotate(V(), C.VZ, turn)
            shape.translate(V(cx, 0, z))
            return self.add(group, tag + key, shape, c, desc, ref)

        put("Carrier", carrier(), color, "自研 PCB 板框 / 80×116×1.6")
        x, y, w, h, d = L.FREE
        put(
            "Free",
            block(x + w / 2, y + h / 2, L.T, w, h, d),
            AMBER,
            "可布件空间 62×32×18",
            True,
        )
        put(
            "Silk",
            [
                block(u, v, L.T, a, b, 0.02)
                for u, v, a, b in (
                    (0, y - 0.3, w, 0.25),
                    (0, y + h + 0.3, w, 0.25),
                    (x - 0.3, y + h / 2, 0.25, h),
                    (x + w + 0.3, y + h / 2, 0.25, h),
                )
            ],
            WHITE,
            "预留区边界",
        )
        # Side-service I/O, outside the reserved rectangle.
        put(
            "Terminal",
            [block(s * 34, 2, L.T, 8, 24, 8, 1) for s in [-1, 1]],
            INK,
            "两侧低压接口占位",
        )
        put(
            "Contacts",
            [
                block(s * 34, 2 + i * 2.54, L.T + 8, 4, 1.3, 0.35)
                for s in [-1, 1]
                for i in range(-4, 5)
            ],
            GOLD,
            "信号 / 供电接口示意",
        )
        zc = L.T + L.SOCKET
        t = zc + 1.6
        a, b = L.MODULE
        board = block(0, L.SHIFT, zc, b, a, 1.6, 2.5)
        put(
            "SeekFreeLS2K0300",
            board,
            CORE,
            "逐飞 CoreBoard V1.0 / " + role + " / 66×48",
        )
        sockets, contacts = [], []
        for x0, y0, n, m in L.rows():
            p = L.PITCH
            sockets.append(
                block(
                    x0 + (n - 1) * p / 2,
                    y0 + (m - 1) * p / 2,
                    L.T,
                    n * p - 0.15,
                    m * p - 0.15,
                    L.SOCKET,
                )
            )
            for i in range(n):
                for j in range(m):
                    contacts.append(
                        cyl(0.78, 0.38, "z", (x0 + i * p, y0 + j * p, t + 0.19))
                    )
        put("Headers", sockets, BLACK, "2.54 双排母座包络 / H10")
        put("HeaderTips", contacts, GOLD, "焊端示意 / 非封装")
        # Front drawing: SoC, DDR, eMMC, Wi-Fi, reset and the two USB-A mouths.
        put(
            "Devices",
            [
                block(x, L.SHIFT + y, t, w, h, 1.5, 0.45)
                for x, y, w, h in (
                    (3, -12, 12, 12),
                    (3, 7, 14, 9),
                    (-10, 6, 10, 12),
                    (-10, -12, 9, 9),
                )
            ],
            INK,
            "SoC / DDR / eMMC / Wi-Fi",
        )
        put(
            "Sink",
            fuse(
                [block(3, 3, t + 1.5, 13, 13, 1)]
                + [block(3 + i * 2, 3, t + 2.5, 0.85, 13, 5) for i in range(-3, 4)]
            ),
            SILVER,
            "13×13 散热片参考",
        )
        put("Reset", cyl(2.6, 2, "z", (-14, L.SHIFT + 20, t + 1)), WHITE, "复位")
        shells, inserts = [], []
        for x, w, h, depth in [
            (16, 14.2, 7.2, 14),
            (-2, 14.2, 7.2, 14),
            (-18, 9, 3.4, 7),
        ]:
            end = L.SHIFT + a / 2 + 1
            mid = end - depth / 2
            shells.append(
                block(x, mid, t, w, depth, h).cut(
                    block(x, mid + 1, t + 0.48, w - 1, depth, h - 0.96)
                )
            )
            inserts.append(
                block(x, mid + 0.2, t + h * 0.55, w - 2, depth - 1.6, h * 0.22)
            )
        put("USB", shells, SILVER, "USB1 / USB0 / USB-UART · 外壳估算")
        put("Tongues", inserts, BLACK, "接口舌片")
        put(
            "PlugZone",
            block(0, end + 14, t - 1, 50, 28, 12),
            BLUE,
            "侧向插拔 28 mm",
            True,
        )

    def battery(self):
        g = "13 · 中置电源"
        self.pillars(g, "Tray", L.TRAY_POSTS, 22, 2, 2.5)
        tray = drill(block(-15.5, 0, 22, 42, 94, 2, 4), L.TRAY_POSTS, 2.8)
        tray = fuse(
            [tray]
            + [block(-15.5 + s * 18.5, 0, 24, 2, 76, 6) for s in [-1, 1]]
            + [block(-15.5, s * 39, 24, 15, 2, 6) for s in [-1, 1]]
        )
        self.add(g, "BatteryTray", tray, FRAME, "中置电池托盘 / 利用原 4 槽")
        self.add(
            g,
            "Pack2S",
            block(-15.5, 0, 24, 34, 76, 22, 2),
            AMBER,
            "2S 电池包参考 76×34×22",
        )
        straps = []
        for y in (-22, 22):
            straps.append(
                block(-15.5, y, 21, 44, 9, 26).cut(block(-15.5, y, 22, 42, 11, 24))
            )
        self.add(g, "Straps", straps, INK, "双环绑带")
        # Isolate the high-current stage from the two controller carriers.
        xy = [(x, s * P.CENTER_HOLES_Y) for s in [-1, 1] for x in (22, 52)]
        self.pillars(g, "Power", xy, 23, 1.6)
        power = drill(block(37, 0, 23, 42, 84, 1.6, 3), xy, 3.3)
        self.add(g, "PowerBoard", power, MINT, "有刷双 H 桥及稳压电源板 / 机械占位")
        power.exportStep(str(PCB / "power.step"))
        self.add(
            g,
            "DriverSinks",
            [
                fuse(
                    [block(35, y, 24.6, 24, 16, 3)]
                    + [block(x, y, 27.6, 1.5, 16, 7) for x in range(25, 46, 4)]
                )
                for y in (-25, 25)
            ],
            INK,
            "左右 RS-380 驱动 / 散热占位",
        )
        self.add(g, "Regulator", block(37, 0, 24.6, 18, 20, 9, 1), SILVER, "DC/DC 占位")
        self.add(
            g,
            "PowerIO",
            [block(53, y, 24.6, 7, 20, 10, 1) for y in (-28, 28)],
            AMBER,
            "左右电机端子",
        )
        self.add(g, "PackIO", block(19, 26, 24.6, 5, 18, 8), BLACK, "电池接口")

    def optics(self):
        g = "14 · 屏架与拍屏相机"
        self.pillars(g, "Optic", L.OPTICAL_POSTS, 54, 3)
        deck = drill(block(4, 0, 54, 100, 166, 3, 6), L.OPTICAL_POSTS, 3.3)
        tabs = [(x, s * 74) for x in (-39, 39) for s in (-1, 1)]
        deck = drill(deck, tabs, 2.8)
        for s in [-1, 1]:
            deck = deck.cut(block(13, s * 40, 53, 44, 50, 6, 6))
        self.add(g, "OpticBridge", deck, FRAME, "屏架横梁 / 3 mm")
        deck.exportStep(str(OUT / "optics_bridge.step"))
        glass, z = L.GLASS, L.AXIS
        self.add(
            g,
            "Display",
            box(8.5, 150, 72, (glass - 4.25, 0, z)),
            INK,
            "约 5 英寸横屏机身 / 150×72×8.5",
        )
        self.add(
            g, "Glass", box(0.1, 110, 62, (glass + 0.05, 0, z)), BLACK, "110×62 有效区"
        )
        for sy, cam, c in ((1, "Map", "28b6ca"), (-1, "FPV", AMBER)):
            self.add(
                g,
                cam,
                box(0.08, 52, 39, (glass + 0.14, sy * 27, z)),
                c,
                "720×540 视口示意",
            )
        shoe = fuse(
            [block(-27.5, 0, 57, 2, 150, 3.5), block(-16.5, 0, 57, 2, 150, 3.5)]
            + [block(-22, s * 77, 57, 15, 4, 74) for s in [-1, 1]]
        )
        self.add(g, "Cradle", shoe, INK, "U 形底槽与两侧限位")
        self.add(
            g,
            "Pads",
            [block(-22.25, 0, 129, 8.5, 148, 2), block(-29.25, 0, 62, 5.5, 144, 63)],
            "576878",
            "顶压与背衬泡棉",
        )
        hood = "15 · 可拆遮光罩与定位板"
        shell = fuse(
            [block(9, 0, 131, 86, 164, 2), block(-33, 0, 57, 2, 160, 74)]
            + [block(9, s * 81, 57, 86, 2, 74) for s in [-1, 1]]
        )
        for sy in [-1, 1]:
            for i in range(5):
                shell = shell.cut(box(4, 6, 38, (-33, sy * (20 + i * 10), 92)))
        # Through holes above the two inboard lugs give a hex key access from above.
        shell = drill(
            fuse([shell] + [block(x, y, 57, 10, 12, 3) for x, y in tabs]), tabs, 2.8
        )
        self.add(
            hood,
            "HoodFixings",
            [screw(x, y, 60, 10, True, 2.5) for x, y in tabs]
            + [
                drill(hex_prism(2.9, 2.5, "z", (x, y, 52.75)), [(x, y)], 2.5)
                for x, y in tabs
            ],
            SILVER,
            "4 × M2.5×10 / 下置六角螺母",
        )
        self.add(hood, "Hood", shell, INK, "黑色半罩 / 顶盖快拆")
        # Thin adhesive pad under the placeholder applies no assumed mounting pitch.
        self.add(
            hood, "IRBase", block(5, 0, 133, 60, 60, 2, 4), FRAME, "可换定位板底垫"
        )
        self.add(
            hood,
            "IRBoard",
            block(5, 0, 135, 60, 60, 1.6, 4),
            CORE,
            "红外定位板参考 / 待定",
        )
        self.add(
            hood,
            "IRWindows",
            [
                cyl(3, L.MARKER_TOP - 136.6, "z", (x, y, (136.6 + L.MARKER_TOP) / 2))
                for x, y in [(25, 0), (-15, 20), (-15, -20)]
            ],
            WHITE,
            "灯头限高示意 / 非官方灯型",
        )
        lens = L.PUPIL
        self.add(
            g,
            "CameraSeat",
            fuse(
                [
                    block(47, 0, 57, 14, 28, 3, 1),
                    block(47, 0, 60, 8, 16, z - 12.5 - 60),
                    block(47, 0, z - 12.5, 14, 25, 2),
                ]
            ),
            FRAME,
            "相机粘接底座",
        )
        self.add(
            g,
            "Camera",
            box(12, 25, 21, (lens + 14, 0, z)),
            MINT,
            "拍屏相机包络 / 经 B 端采集",
        )
        self.add(
            g,
            "M12",
            fuse([cyl(7, 8, "x", (lens + 4, 0, z)), cyl(8, 2, "x", (lens + 2, 0, z))]),
            INK,
            "广角近焦 / 沿 −X",
        )
        self.add(g, "OpticalGlass", cyl(5, 0.4, "x", (lens - 0.2, 0, z)), BLUE, "镜片")

        # Solid loft protects a 1 mm margin around the displayed area.
        def rect(x, w, h):
            return Part.makePolygon(
                [
                    V(x, s * w / 2, z + t * h / 2)
                    for s, t in [(-1, -1), (1, -1), (1, 1), (-1, 1), (-1, -1)]
                ]
            )

        self.add(
            g,
            "Sight",
            Part.makeLoft([rect(glass + 0.2, 112, 64), rect(lens - 0.4, 1, 1)], True),
            "5ce0de",
            "视锥净空 / 含 1 mm 画面余量",
            True,
        )

    def sensors(self):
        g = "16 · 前向测距"
        hooks = [
            fuse([block(151, y, 79, 6, 9, 5), block(152, y, 55, 2, 9, 24)])
            for y in (-36, 36)
        ]
        self.add(g, "ToFBracket", hooks, FRAME, "前伸下挂粘接耳")
        self.add(
            g, "RangePCB", box(1.6, 92, 20, (153.8, 0, 67)), MINT, "多区 ToF 阵列板占位"
        )
        self.add(
            g,
            "RangeHeads",
            [box(3.4, 10, 7, (156.3, y, 67)) for y in (-32, 0, 32)],
            INK,
            "三组多区测距窗口 / 逻辑 15 束待标定",
        )
        self.add(
            g,
            "RangeGlass",
            [
                cyl(1.6, 0.4, "x", (158.2, y + a, 67))
                for y in (-32, 0, 32)
                for a in (-2.4, 2.4)
            ],
            "71bada",
            "收发窗口",
        )

    def save(self, report):
        d = self.doc
        self.ref.Visibility = False
        d.recompute()
        view = Gui.activeDocument().activeView()
        view.viewAxonometric()
        view.fitAll()
        d.saveAs(str(OUT / "C1_R1.FCStd"))
        ImportGui.export([d.Assembly], str(OUT / "C1_R1.step"))
        for name in ("Hood", "CameraSeat", "Cradle", "BatteryTray", "ToFBracket"):
            world(self.parts[name]).exportStep(str(OUT / f"{name}.step"))
        carrier().exportStep(str(PCB / "carrier.step"))
        with (OUT / "parts.csv").open("w", encoding="utf-8-sig") as f:
            rows = csv.writer(f)
            rows.writerow(["组", "代号", "说明", "实体数", "X mm", "Y mm", "Z mm"])
            for n, o in {**self.stock, **self.parts}.items():
                sh = world(o)
                b = sh.BoundBox
                rows.writerow(
                    [
                        self.meta[n]["group"],
                        n,
                        o.Label,
                        len(sh.Solids),
                        *[round(i, 3) for i in (b.XLength, b.YLength, b.ZLength)],
                    ]
                )
                MeshPart.meshFromShape(
                    Shape=sh,
                    LinearDeflection=0.1,
                    AngularDeflection=0.25,
                    Relative=False,
                ).write(str(L.CACHE / f"{n}.stl"))
        (L.CACHE / "parts.json").write_text(json.dumps(self.meta))
        (OUT / "checks.json").write_text(
            json.dumps(report, indent=2, ensure_ascii=False)
        )


def build():
    for path in (PCB, L.CACHE):
        path.mkdir(exist_ok=True, parents=True)
    car = Car()
    car.pan()
    for tag in L.NODES:
        car.node(tag)
    car.battery()
    car.optics()
    car.sensors()
    car.doc.recompute()
    from validation import check

    report = check(car)
    print(json.dumps(report, indent=2), file=sys.__stderr__, flush=True)
    if report["errors"]:
        (L.CACHE / "failed.json").write_text(json.dumps(report, indent=2))
        raise RuntimeError("R1 validation failed")
    car.save(report)
    print("R1 exported", flush=True)
