"""CAD previews from the exact exported part meshes, plus a PCB planning sheet."""

import json
from pathlib import Path

import layout as L
import pyvista as pv
from PIL import Image, ImageChops, ImageDraw, ImageFont

NAVY = "#152839"
GRAY = "#506779"
TEAL = "#008275"
BLUE = "#1567ac"
ORANGE = "#c25b19"
PAPER = "#f0f5f7"


def render(parts, eye, up=(0, 0, 1), hide=(), exploded=False):
    p = pv.Plotter(off_screen=True, window_size=(2000, 1600))
    p.set_background("white")
    p.enable_anti_aliasing("ssaa")
    p.remove_all_lights()
    for v, i in [
        ((400, -350, 600), 0.88),
        ((-400, 250, 400), 0.75),
        ((80, 300, -200), 0.35),
        ((100, -500, 100), 0.32),
    ]:
        p.add_light(pv.Light(position=v, focal_point=(0, 0, 60), intensity=i))
    for name, (mesh, info) in parts.items():
        group = info["group"]
        if group in hide:
            continue
        m = mesh.copy()
        if exploded:
            offset = {"11": 54, "12": 54, "14": 90, "15": 196, "16": 54, "13": 33}.get(
                group, 0
            )
            if name.startswith(
                ("AFrame", "BFrame", "APillars", "BPillars", "ABolts", "BBolts")
            ):
                offset = 15
            m.translate((0, 0, offset), inplace=True)
        p.add_mesh(
            m,
            color=tuple(info["color"]),
            ambient=0.28,
            diffuse=0.66,
            specular=0.24,
            specular_power=45,
            smooth_shading=True,
            split_sharp_edges=True,
        )
    p.camera_position = [eye, (9, 0, 164 if exploded else 71), up]
    p.camera.parallel_projection = True
    p.camera.parallel_scale = 224 if exploded else 165
    p.reset_camera_clipping_range()
    img = Image.fromarray(p.screenshot()).convert("RGB")
    p.close()
    return img.crop(
        ImageChops.difference(img, Image.new("RGB", img.size, "white")).getbbox()
    )


def fit(sheet, im, rect):
    x, y, w, h = rect
    im = im.copy()
    im.thumbnail((w, h), Image.Resampling.LANCZOS)
    sheet.paste(im, (x + (w - im.width) // 2, y + (h - im.height) // 2))


def text(d, x, y, s, sz, color=NAVY, bold=False, anchor="lm"):
    family = "Bold" if bold else "Regular"
    path = (
        Path("/usr/share/fonts/adobe-source-han-sans") / f"SourceHanSansCN-{family}.otf"
    )
    font = ImageFont.truetype(str(path) if path.exists() else "DejaVuSans.ttf", sz)
    d.text((x, y), s, font=font, anchor=anchor, fill=color)


def page(index, title, caption):
    img = Image.new("RGB", (2100, 1440), "white")
    d = ImageDraw.Draw(img)
    d.rectangle((0, 0, 2100, 12), TEAL)
    text(
        d,
        68,
        67,
        "雾境驰援     /     C1    +    SEEKFREE  LS2K0300    × 2",
        28,
        TEAL,
        True,
    )
    text(d, 68, 147, title, 58, NAVY, True)
    text(d, 2025, 83, index + "    /    02", 32, GRAY, True, "rm")
    text(d, 2025, 155, caption, 27, GRAY, False, "rm")
    d.line((68, 207, 2032, 207), fill="#c7d5da", width=2)
    d.line((68, 1340, 2032, 1340), fill="#c7d5da", width=2)
    text(
        d,
        68,
        1385,
        "R1    /    设计复核用     ·     单位 mm     ·     参考包络需按实物复测",
        24,
        GRAY,
    )
    text(
        d,
        2032,
        1385,
        "C1    /    200 mm 轴距    /    155 mm 轮距",
        24,
        GRAY,
        False,
        "rm",
    )
    return img, d


def assembly(checks, main, open_view, top):
    img, d = page(
        "01",
        "双龙芯四轮阿克曼装配",
        "前舱 A  ·  RTOS 控制      /      后舱 B  ·  Linux 视觉",
    )
    fit(img, main, (55, 242, 1195, 905))
    fit(img, open_view, (1320, 235, 700, 456))
    fit(img, top, (1320, 786, 700, 461))
    text(d, 1670, 730, "拆下遮光罩与定位板  ·  竖屏拍摄光路", 26, GRAY, True, "mm")
    text(d, 1670, 1289, "顶视  ·  车头向右  /  白框为 PCB 预留区", 26, GRAY, True, "mm")
    d.line((1280, 250, 1280, 1290), fill="#dbe4e6", width=2)
    x, y = checks["sweep_xy_mm"]
    for i, (k, v) in enumerate(
        [
            ("转向及跳动扫掠", f"{x:.1f} × {y:.1f}"),
            ("总高 / 上限", "142 / 150"),
            ("板载可用区 × 2", "62 × 32 × 18"),
        ]
    ):
        px = 68 + 399 * i
        d.rounded_rectangle((px, 1168, px + 376, 1303), 12, PAPER)
        text(d, px + 23, 1203, k, 23, GRAY)
        text(d, px + 23, 1260, v, 37, TEAL, True)
    return img


def plan():
    img, d = page(
        "02",
        "A / B 共用载板机械接口",
        "元件面俯视     /     板心原点     /     B 板整板旋转 180°",
    )

    def pt(x, y):
        return (510 + x * 8, 799 - y * 8)

    def rect(x, y, w, h, c, edge=None, r=0):
        d.rounded_rectangle(
            (*pt(x, y + h), *pt(x + w, y)), r * 8, c, outline=edge, width=3
        )

    rect(-40, -58, 80, 116, "#e6eff2", NAVY, 4)
    rect(-24, -18, 48, 66, "#c9dfef", BLUE, 2)
    rect(*L.FREE[:4], "#c6ede4", TEAL)
    for x0, y0, n, m in L.rows():
        p = L.PITCH
        for i in range(n):
            for j in range(m):
                x, y = pt(x0 + i * p, y0 + j * p)
                d.ellipse((x - 5, y - 5, x + 5, y + 5), fill=BLUE)
    for x, y in L.HOLES:
        x, y = pt(x, y)
        d.ellipse(
            (x - 32, y - 32, x + 32, y + 32), fill="#f8e2c9", outline=ORANGE, width=2
        )
        d.ellipse(
            (x - 13.2, y - 13.2, x + 13.2, y + 13.2),
            fill="white",
            outline=NAVY,
            width=2,
        )
    for i, w in [(-18, 9), (-2, 14), (16, 14)]:
        rect(i - w / 2, 40, w, 9, "#9baebf", GRAY)
    for x in [-38, 30]:
        rect(x, -10, 8, 24, "#afbec6", GRAY)
    for x, y, s, c in [
        (0, 21, "LS2K0300", BLUE),
        (0, 15, "48 × 66", BLUE),
        (0, -34, "自研布件区", TEAL),
        (0, -41, "62 × 32    H ≤ 18", TEAL),
    ]:
        text(d, *pt(x, y), s, 27, c, True, "mm")
    text(d, 510, 270, "+Y    ↑    USB 插拔方向", 26, GRAY, True, "mm")
    text(d, 855, 800, "+X", 23, GRAY, True)
    text(d, 510, 1300, "80 × 116    /    R4    /    FR-4   1.6", 25, NAVY, True, "mm")
    for i, (title, one, two, color) in enumerate(
        [
            (
                "01    固定孔与铜柱",
                "4 × Ø3.3 非金属化孔，孔距 70 × 90。",
                "孔心 (±35, ±45)，各留 Ø8 禁布区；柱高 8。",
                NAVY,
            ),
            (
                "02    核心板与侧向插拔",
                "逐飞 V1.0 板体 66 × 48，旋转后中心 (0, 15)。",
                "母座叠高暂取 10；USB 口外侧预留 28 深度。",
                BLUE,
            ),
            (
                "03    连续布件区",
                "X：−31 … +31     /     Y：−54 … −22",
                "从载板顶面计高 18，每板 1,984 mm²。",
                TEAL,
            ),
            (
                "04    导入 PCB 编辑器",
                "carrier.dxf 仅含板框与孔；zones_reference.dxf 仅作参考。",
                "排母位置示意，焊盘及引脚方向以逐飞封装和实物为准。",
                ORANGE,
            ),
        ]
    ):
        y = 330 + 253 * i
        text(d, 1005, y, title, 34, color, True)
        text(d, 1005, y + 69, one, 26, GRAY)
        text(d, 1005, y + 121, two, 26, GRAY)
    return img


if __name__ == "__main__":
    checks = json.loads((L.OUT / "checks.json").read_text())
    meta = json.loads((L.CACHE / "parts.json").read_text())
    parts = {n: (pv.read(L.CACHE / f"{n}.stl"), info) for n, info in meta.items()}
    main = render(parts, (380, -600, 478))
    opened = render(parts, (470, -580, 362), hide=("15",))
    top = render(parts, (9, 0, 630), up=(0, 1, 0))
    for key, im in [
        ("assembly", main),
        ("open", opened),
        ("top", top),
        ("exploded", render(parts, (310, -720, 454), exploded=True)),
        ("power", render(parts, (310, -530, 725), hide=("11", "12", "14", "15", "16"))),
    ]:
        im.save(L.OUT / f"{key}.png")
    a = assembly(checks, main, opened, top)
    b = plan()
    a.save(L.OUT / "preview.png")
    b.save(L.PCB / "layout.png")
    a.save(
        L.OUT / "C1_R1.pdf",
        save_all=True,
        append_images=[b],
        resolution=180,
        quality=94,
    )
