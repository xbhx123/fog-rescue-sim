"""Render the optional UART variant and its straight-through cable pinout."""

import json
import sys

import pyvista as pv
import r2_layout as S
from PIL import Image, ImageDraw

sys.path.insert(0, str(S.R1))
from views import BLUE, GRAY, NAVY, ORANGE, PAPER, TEAL, fit, render, text


def sheet():
    out = S.OUT / "uart"
    cache = S.CACHE / "uart"
    report = json.loads((out / "checks.json").read_text())
    meta = json.loads((cache / "parts.json").read_text())
    parts = {key: (pv.read(cache / f"{key}.stl"), info) for key, info in meta.items()}
    im = Image.new("RGB", (2100, 1440), "white")
    d = ImageDraw.Draw(im)
    d.rectangle((0, 0, 2100, 12), TEAL)
    text(d, 70, 65, "C1   R2     /     SEEKFREE   LS2K0300    × 2", 28, TEAL, True)
    text(d, 70, 145, "前后板通信线束", 58, NAVY, True)
    text(
        d,
        2030,
        145,
        "UART     /     115200   ·   8N1     /     4P 直通线",
        34,
        GRAY,
        True,
        "rm",
    )
    d.line((68, 210, 2032, 210), fill="#c7d5da", width=2)
    main = render(parts, (230, -635, 478))
    top = render(parts, (9, 0, 610), up=(0, 1, 0))
    fit(im, main, (40, 242, 1220, 860))
    fit(im, top, (1320, 255, 700, 490))
    text(d, 1670, 780, "俯视  ·  左为 B，右为 A，橙线沿车右侧", 26, GRAY, True, "mm")
    d.rounded_rectangle((1300, 842, 2030, 1295), 20, PAPER)
    for col, label in [(1420, "A  控制"), (1910, "B  视觉")]:
        text(d, col, 899, label, 30, NAVY, True, "mm")
    for i, (a, b, color, name) in enumerate(
        [
            ("1  GND", "1  GND", GRAY, "信号地"),
            ("2  TX", "2  RX", TEAL, "遥测  →"),
            ("3  GND", "3  GND", GRAY, "信号地"),
            ("4  RX", "4  TX", BLUE, "←  控制"),
        ]
    ):
        y = 976 + i * 80
        text(d, 1420, y, a, 28, color, True, "mm")
        text(d, 1910, y, b, 28, color, True, "mm")
        d.line((1510, y, 1588, y), fill=color, width=4)
        d.line((1740, y, 1820, y), fill=color, width=4)
        text(d, 1664, y, name, 25, color, True, "mm")
    length = report["centerline_mm"]
    text(
        d,
        70,
        1150,
        f"橙色线束    /    中心线 {length:.1f} mm    ·    Ø4 包络    ·    弯曲半径 10 mm",
        31,
        ORANGE,
        True,
    )
    text(
        d,
        70,
        1215,
        "A 端新增 4P 接口，B 端复用内侧接口区。青色为侧贴开口线夹。",
        28,
        GRAY,
    )
    text(
        d, 70, 1272, "1–2 与 3–4 分别绞合。两板分路供电，四芯线不接电源正极。", 28, GRAY
    )
    d.line((68, 1340, 2032, 1340), fill="#c7d5da", width=2)
    text(
        d,
        70,
        1385,
        "接口按针号定义；投板前复核电平、引脚复用、插头方向及实物弯曲半径。",
        25,
        GRAY,
    )
    im.save(out / "routing.png")
    im.save(out / "routing.pdf", resolution=180, quality=96)


if __name__ == "__main__":
    sheet()
