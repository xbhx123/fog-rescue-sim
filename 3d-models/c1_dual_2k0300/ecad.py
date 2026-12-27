"""Write an outline-only exchange file, a non-production planning overlay and coordinates."""

import csv
import math

import ezdxf
import layout as L
from ezdxf import units


def drawing(overlay):
    doc = ezdxf.new("R2010", units=units.MM)
    m = doc.modelspace()
    for layer, color in [
        ("OUTLINE", 7),
        ("NPTH", 2),
        ("NO_COPPER", 1),
        ("MODULE_REF", 5),
        ("FREE_H18", 3),
        ("IO_REF", 6),
    ]:
        doc.layers.add(layer, color=color)
    a, b, r = L.W / 2, L.H / 2, L.R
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
    for xy in L.HOLES:
        m.add_circle(xy, L.DRILL / 2, dxfattribs={"layer": "NPTH"})
        if overlay:
            m.add_circle(xy, L.COURTYARD / 2, dxfattribs={"layer": "NO_COPPER"})
    if overlay:

        def rect(layer, x, y, w, h):
            m.add_lwpolyline(
                [(x, y), (x + w, y), (x + w, y + h), (x, y + h)],
                close=True,
                dxfattribs={"layer": layer},
            )

        rect("FREE_H18", *L.FREE[:4])
        w, h = L.MODULE
        rect("MODULE_REF", -h / 2, L.SHIFT - w / 2, h, w)
        rect("IO_REF", -25, L.SHIFT + w / 2, 50, 29)
        for x in (-38, 30):
            rect("IO_REF", x, -10, 8, 24)
        for x, y, n, mrows in L.rows():
            p = L.PITCH
            rect("MODULE_REF", x - p / 2, y - p / 2, n * p, mrows * p)
    name = L.PCB / ("zones_reference.dxf" if overlay else "carrier.dxf")
    doc.saveas(name)
    reopened = ezdxf.readfile(name)
    assert not reopened.audit().has_errors
    assert len(reopened.modelspace().query('CIRCLE[layer=="NPTH"]')) == 4
    assert reopened.modelspace().query('LWPOLYLINE[layer=="OUTLINE"]').first.closed


def export():
    L.PCB.mkdir(parents=True, exist_ok=True)
    drawing(False)
    drawing(True)
    with (L.PCB / "mounting.csv").open("w", encoding="utf-8-sig") as f:
        writer = csv.writer(f)
        writer.writerow(
            [
                "node",
                "hole",
                "diameter",
                "local_x",
                "local_y",
                "bottom_left_x",
                "bottom_left_y",
                "vehicle_x",
                "vehicle_y",
                "board_bottom_z",
                "yaw_deg",
            ]
        )
        for tag, (cx, z, yaw, _) in L.NODES.items():
            s = 1 if yaw == 0 else -1
            for i, (x, y) in enumerate(L.HOLES, 1):
                writer.writerow(
                    [
                        tag,
                        f"H{i}",
                        L.DRILL,
                        x,
                        y,
                        x + L.W / 2,
                        y + L.H / 2,
                        cx + s * x,
                        s * y,
                        z + L.FRAME + L.GAP,
                        yaw,
                    ]
                )


if __name__ == "__main__":
    export()
