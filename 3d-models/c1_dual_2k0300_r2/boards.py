"""1:1 mechanical DXFs with matching placement tables. Local XY axes parallel vehicle XY."""

import csv
import math

import ezdxf
import r2_layout as S
from ezdxf import bbox, units


def make_dxf(tag, board, overlay):
    doc = ezdxf.new("R2010", units=units.MM)
    m = doc.modelspace()
    for layer, color in [
        ("OUTLINE", 7),
        ("NPTH", 2),
        ("NO_COPPER", 1),
        ("FREE_H18", 3),
        ("MODULE_REF", 5),
        ("IO_REF", 6),
    ]:
        doc.layers.add(layer, color=color)
    w, h = board["size"]
    x, y, _ = board["center"]
    a, b, r = w / 2, h / 2, S.R
    k = math.tan(math.pi / 8)
    m.add_lwpolyline(
        [
            (-a + r, -b, 0),
            (a - r, -b, k),
            (a, -b + r, 0),
            (a, b - r, k),
            (a - r, b, 0),
            (-a + r, b, k),
            (-a, b - r, 0),
            (-a, -b + r, k),
        ],
        format="xyb",
        close=True,
        dxfattribs={"layer": "OUTLINE"},
    )
    for u, v in board["holes"]:
        m.add_circle((u - x, v - y), S.HOLE / 2, dxfattribs={"layer": "NPTH"})
        if overlay:
            m.add_circle((u - x, v - y), 4, dxfattribs={"layer": "NO_COPPER"})
        assert min(a - abs(u - x), b - abs(v - y)) >= 4
    if overlay:

        def box(layer, xy, w, h):
            cx, cy = xy
            m.add_lwpolyline(
                [
                    (cx - x + i * w / 2, cy - y + j * h / 2)
                    for i, j in [(-1, -1), (1, -1), (1, 1), (-1, 1)]
                ],
                close=True,
                dxfattribs={"layer": layer},
            )
            if layer != "IO_REF":
                for u, v in board["holes"]:
                    assert (
                        math.hypot(
                            max(0, abs(cx - u) - w / 2), max(0, abs(cy - v) - h / 2)
                        )
                        >= 4
                    )

        box("FREE_H18", board["free"], *S.FREE[:2])
        box("MODULE_REF", board["module"], 48, 66)
        box("IO_REF", (board["module"][0], board["usb"] * 63), 50, 28)
        for terminal in board["io"]:
            box("IO_REF", terminal, 8, 24)
    file = S.PCB / (f"zones_{tag}.dxf" if overlay else f"carrier_{tag}.dxf")
    doc.saveas(file)
    test = ezdxf.readfile(file)
    assert test.units == units.MM and not test.audit().has_errors
    out = test.modelspace().query('LWPOLYLINE[layer=="OUTLINE"]')
    size = bbox.extents(out).size
    assert out.first.closed and math.isclose(size.x, w) and math.isclose(size.y, h)
    holes = test.modelspace().query('CIRCLE[layer=="NPTH"]')
    assert len(holes) == 4 and all(c.dxf.radius == S.HOLE / 2 for c in holes)


def export():
    S.PCB.mkdir(exist_ok=True, parents=True)
    with (S.PCB / "mounting.csv").open("w", encoding="utf-8-sig") as f:
        rows = csv.writer(f)
        rows.writerow(
            [
                "板号",
                "孔",
                "孔径",
                "板心X",
                "板心Y",
                "左下角X",
                "左下角Y",
                "车身X",
                "车身Y",
                "板底Z",
            ]
        )
        for tag, board in S.BOARDS.items():
            x, y, z = board["center"]
            w, h = board["size"]
            for i, (u, v) in enumerate(board["holes"], 1):
                rows.writerow(
                    [
                        tag,
                        f"H{i}",
                        S.HOLE,
                        u - x,
                        v - y,
                        round(u - x + w / 2, 3),
                        round(v - y + h / 2, 3),
                        u,
                        v,
                        z,
                    ]
                )
            for overlay in [True, False]:
                make_dxf(tag, board, overlay)


if __name__ == "__main__":
    export()
