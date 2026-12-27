"""A4 paper fit check. 20 pixels/mm at 508 dpi; print at actual size."""

import sys

import r2_layout as S
from PIL import Image, ImageDraw

sys.path.insert(0, str(S.R1))
from views import GRAY, NAVY, TEAL, text


def panel(d, tag, ox, oy):
    b = S.BOARDS[tag]
    x, y, _ = b["center"]
    w, h = b["size"]

    def p(u, v):
        return round(20 * (ox + u - x)), round(20 * (oy - v + y))

    d.rounded_rectangle(
        (*p(x - w / 2, y + h / 2), *p(x + w / 2, y - h / 2)),
        S.R * 20,
        outline="black",
        width=3,
    )
    for i, (u, v) in enumerate(b["holes"], 1):
        a, c = p(u, v)
        d.ellipse((a - 33, c - 33, a + 33, c + 33), outline="black", width=3)
        d.line((a - 51, c, a + 51, c), fill=GRAY, width=2)
        d.line((a, c - 51, a, c + 51), fill=GRAY, width=2)
        text(d, a, c + (88 if v > 0 else -88), f"H{i}", 40, GRAY, False, "mm")
    u, v = b["module"]
    d.rectangle((*p(u - 24, v + 33), *p(u + 24, v - 33)), outline="#9fb1be", width=3)
    text(d, *p(u, v + 7), f"{tag}    /    {w} × {h}", 82, NAVY, True, "mm")
    text(d, *p(u, v - 1), "+X  车头  →", 54, GRAY, False, "mm")
    text(d, *p(u, v - 8), "USB  ↑" if tag == "A" else "USB  ↓", 50, TEAL, True, "mm")
    u, v = b["free"]
    d.rectangle((*p(u - 31, v + 16), *p(u + 31, v - 16)), outline=TEAL, width=3)
    text(d, *p(u, v), "预留 62 × 32", 54, TEAL, False, "mm")


def export():
    im = Image.new("RGB", (5940, 4200), "white")
    d = ImageDraw.Draw(im)
    text(d, 420, 350, "C1 R2    /    A、B 载板实车试装纸样", 100, NAVY, True)
    text(d, 5520, 350, "A4 横向    ·    1:1    ·    元件面朝上", 65, GRAY, False, "rm")
    panel(d, "A", 82, 101)
    panel(d, "B", 209, 101)
    for x, y, dx, dy in [(620, 3650, 2000, 0), (5370, 1000, 0, 2000)]:
        d.line((x, y, x + dx, y + dy), fill=NAVY, width=4)
        for i in range(11):
            u, v = x + i * dx / 10, y + i * dy / 10
            tick = 95 if i % 5 == 0 else 48
            d.line(
                (u, v, u - tick * dy / 2000, v - tick * dx / 2000), fill=NAVY, width=4
            )
    text(d, 1620, 3780, "100 mm", 62, NAVY, True, "mm")
    text(d, 5380, 3180, "100 mm", 54, NAVY, True, "mm")
    text(
        d,
        2950,
        3550,
        "100% 实际大小打印，关闭适应纸张；先量横、纵标尺。",
        58,
        TEAL,
        True,
    )
    text(d, 2950, 3735, "沿外框裁下试套支柱。只核孔位，请勿据此钻削底盘。", 58, GRAY)
    im.save(S.PCB / "fit_A4.pdf", resolution=508, quality=98, subsampling=0)


if __name__ == "__main__":
    export()
