"""Render the actual R2 BRep meshes and the mounting map in the same XY frame."""

import json
import sys

import pyvista as pv
import r2_layout as S
from PIL import Image, ImageDraw

sys.path.insert(0, str(S.R1))
from views import BLUE, GRAY, NAVY, ORANGE, PAPER, TEAL, fit, render, text

OUT = S.OUT


def page(number, title, subtitle):
    im = Image.new("RGB", (2100, 1440), "white")
    d = ImageDraw.Draw(im)
    d.rectangle((0, 0, 2100, 12), TEAL)
    text(
        d,
        68,
        68,
        "雾境驰援    /    C1   R2     +     SEEKFREE  LS2K0300   × 2",
        27,
        TEAL,
        True,
    )
    text(d, 68, 145, title, 56, NAVY, True)
    text(d, 2032, 70, f"0{number}   /   03", 29, GRAY, True, "rm")
    text(d, 2032, 148, subtitle, 27, GRAY, False, "rm")
    for y in (205, 1340):
        d.line((68, y, 2032, y), fill="#d2dfe4", width=2)
    text(
        d,
        68,
        1384,
        "C1 R2     /     单位 mm     /     机械设计复核图，按实车孔位与器件复测后加工",
        24,
        GRAY,
    )
    text(
        d,
        2032,
        1384,
        "+X 车头     ·     +Y 车左     ·     +Z 向上",
        24,
        GRAY,
        False,
        "rm",
    )
    return im, d


def overview(parts, stats):
    im, d = page(
        1,
        "原孔直装 · 双龙芯控制与视觉",
        "前舱 A   /   RTOS 控制        后舱 B   /   Linux 视觉",
    )
    for key, eye, hide, rect in [
        ("assembly", (360, -610, 510), (), (54, 230, 1230, 910)),
        ("open", (500, -565, 326), ("15",), (1330, 232, 680, 458)),
        ("service", (320, -620, 680), ("14", "15", "13"), (1330, 765, 680, 470)),
    ]:
        shot = render(parts, eye, hide=hide)
        shot.save(OUT / f"{key}.png")
        fit(im, shot, rect)
    text(d, 1670, 727, "拆下罩壳  /  横屏、相机与两侧接口", 25, GRAY, True, "mm")
    text(d, 1670, 1285, "隐藏中舱  /  载板直接落在原孔支柱上", 25, GRAY, True, "mm")
    d.line((1296, 244, 1296, 1300), fill="#d2dfe4", width=2)
    x, y = stats["sweep_xy_mm"]
    for i, (key, val) in enumerate(
        [
            ("转向与跳动扫掠", f"{x:.1f} × {y:.1f}"),
            ("含定位板占位 / 限高", f"{stats['nominal_top_mm']:g} / 150"),
            ("每板预留净空", "62 × 32 × 18"),
        ]
    ):
        px = 68 + i * 400
        d.rounded_rectangle((px, 1160, px + 378, 1300), 12, PAPER)
        text(d, px + 22, 1197, key, 24, GRAY)
        text(d, px + 22, 1255, val, 38, TEAL, True)
    return im


def mount_map(parts):
    im, d = page(2, "原底板安装点", "俯视图    /    车头向右    /    不新增底板孔槽")
    pan = {"ChassisPan": parts["ChassisPan"]}
    view = render(pan, (9, 0, 650), up=(0, 1, 0))
    mesh = parts["ChassisPan"][0]
    xmin, xmax, ymin, ymax, _, _ = mesh.bounds
    scale = 4.42
    origin = (640, 700)

    def pt(x, y):
        return round(origin[0] + scale * x), round(origin[1] - scale * y)

    im.paste(
        view.resize(
            (round((xmax - xmin) * scale), round((ymax - ymin) * scale)),
            Image.Resampling.LANCZOS,
        ),
        pt(xmin, ymax),
    )
    groups = [
        (
            "A",
            S.BOARDS["A"]["holes"],
            "#00bfa5",
            "前舱   /   Z83",
            "(72, ±8.8)  ·  (138.5, ±36.8)",
            "前裙孔用 M3×45 螺杆 + 35 铜柱。",
        ),
        (
            "B",
            S.BOARDS["B"]["holes"],
            "#4489f7",
            "后舱   /   Z73",
            "(−53.5, ±53.5)  ·  (−114, ±13)",
            "横槽夹装 1 件鞍座，底面配加大垫。",
        ),
        (
            "C",
            S.OPTIC,
            "#aa67d4",
            "屏架   /   Z53",
            "(−41.5, ±53.5)  ·  (26, ±53.5)",
            "M3×40 双通铜柱。",
        ),
        (
            "D",
            S.TRAY,
            "#e3862e",
            "电池托盘   /   Z23",
            "(−28.5, ±42.5)  ·  (−2.5, ±42.5)",
            "M2.5×10 铜柱利用四条腰槽。",
        ),
        (
            "E",
            S.POWER,
            "#ce5865",
            "动力板   /   Z23",
            "(22, ±8.8)  ·  (52, ±8.8)",
            "M3×10 铜柱利用中央孔列。",
        ),
    ]
    for i, (tag, xy, color, name, loc, desc) in enumerate(groups):
        for x, y in xy:
            u, v = pt(x, y)
            d.ellipse(
                (u - 16, v - 16, u + 16, v + 16), fill=color, outline="white", width=2
            )
            text(d, u, v, tag, 19, "white", True, "mm")
        z = 295 + 199 * i
        d.rounded_rectangle((1370, z - 23, 1416, z + 23), 8, color)
        text(d, 1393, z, tag, 25, "white", True, "mm")
        text(d, 1440, z, name, 30, NAVY, True)
        text(d, 1370, z + 57, loc, 26, GRAY)
        text(d, 1370, z + 107, desc, 24, GRAY)
    text(
        d, 700, 1110, "A / B 为载板安装点，C / D / E 为中舱安装点", 29, GRAY, True, "mm"
    )
    text(d, 700, 1170, "括号内为车身坐标，Z 为安装面距地高度。", 24, GRAY, False, "mm")
    text(
        d,
        700,
        1230,
        "优先实测前裙螺杆与横梁间隙，CAD 名义值仅 0.5 mm。",
        25,
        ORANGE,
        True,
        "mm",
    )
    return im


def pcb_map():
    im, d = page(
        3,
        "PCB 板框与孔位",
        "元件面俯视    /    两板按装车方向绘制    /    板心为各自原点",
    )
    for tag, cx in [("A", 556), ("B", 1544)]:
        board = S.BOARDS[tag]
        ox, oy, _ = board["center"]
        scale = 5.35

        def pt(x, y, cx=cx, ox=ox, oy=oy, scale=scale):
            return cx + (x - ox) * scale, 655 - (y - oy) * scale

        def rect(center, w, h, fill, outline, r=2, scale=scale, pt=pt):
            x, y = center
            d.rounded_rectangle(
                (*pt(x - w / 2, y + h / 2), *pt(x + w / 2, y - h / 2)),
                r * scale,
                fill,
                outline,
                3,
            )

        w, h = board["size"]
        rect((ox, oy), w, h, PAPER, NAVY, S.R)
        rect(board["module"], 48, 66, "#cbdfee", BLUE)
        rect(board["free"], 62, 32, "#b3e8da", TEAL)
        for xy in board["io"]:
            rect(xy, 8, 24, "#a4b6c1", GRAY)
        for x, y in board["holes"]:
            u, v = pt(x, y)
            for r, fill, edge in [
                (4 * scale, "#ffedd8", ORANGE),
                (1.65 * scale, "white", NAVY),
            ]:
                d.ellipse((u - r, v - r, u + r, v + r), fill, edge, 2)
        text(d, *pt(*board["module"]), "LS2K0300", 28, BLUE, True, "mm")
        text(d, *pt(*board["free"]), "62 × 32    H18", 23, TEAL, True, "mm")
        text(
            d,
            cx,
            270,
            f"{tag}    /    {w} × {h}    /    USB {'↑' if tag == 'A' else '↓'}",
            34,
            NAVY,
            True,
            "mm",
        )
        text(
            d,
            cx,
            1040,
            "孔心   "
            + "     ".join(f"({x - ox:g}, ±{y:g})" for x, y in board["holes"] if y > 0),
            26,
            NAVY,
            True,
            "mm",
        )
        text(
            d,
            cx,
            1096,
            f"预留区中心   ({board['free'][0] - ox}, {board['free'][1]})",
            25,
            GRAY,
            False,
            "mm",
        )
    text(
        d,
        1050,
        1200,
        "FR-4  1.6     /     R4     /     4 × Ø3.3 NPTH     /     Ø8 禁布区",
        30,
        TEAL,
        True,
        "mm",
    )
    text(
        d,
        1050,
        1265,
        "carrier_A / B.dxf 只含板框与孔位；zones_A / B.dxf 仅作布局参考。投板前核对逐飞实物封装。",
        25,
        GRAY,
        False,
        "mm",
    )
    return im


if __name__ == "__main__":
    stats = json.loads((OUT / "checks.json").read_text())
    meta = json.loads((S.CACHE / "parts.json").read_text())
    parts = {n: (pv.read(S.CACHE / f"{n}.stl"), info) for n, info in meta.items()}
    first = overview(parts, stats)
    second = mount_map(parts)
    third = pcb_map()
    first.save(OUT / "preview.png")
    second.save(OUT / "mounts.png")
    third.save(S.PCB / "layout.png")
    first.save(
        OUT / "C1_R2.pdf",
        save_all=True,
        append_images=[second, third],
        resolution=180,
        quality=94,
    )
