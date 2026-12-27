"""Direct mounts, mm, +X forward and +Y left. All coordinates in vehicle frame."""

from pathlib import Path

ROOT = Path(__file__).resolve().parent
R1 = ROOT.parent / "c1_dual_2k0300"
OUT = ROOT / "outputs"
PCB = OUT / "pcb"
PRINT = OUT / "print"
CACHE = ROOT / ".render"
T = 1.6
R = 4
HOLE = 3.3
FREE = (62, 32, 18)


def pair(x, y):
    return [(x, y), (x, -y)]


# Both board files are viewed from above, in the installed orientation.
BOARDS = {
    "A": {
        "center": (109, 0, 83),
        "size": (94, 116),
        "module": (105, 15),
        "free": (103, -38),
        "usb": 1,
        "holes": pair(72, 8.8) + pair(138.5, 36.8),
        "io": [(72, 27), (138, 2)],
    },
    "B": {
        "center": (-86, 0, 73),
        "size": (80, 120),
        "module": (-86, -15),
        "free": (-91, 38),
        "usb": -1,
        "holes": pair(-53.5, 53.5) + pair(-114, 13),
        "io": [(-118, -33), (-54, -33)],
    },
}
POWER = pair(22, 8.8) + pair(52, 8.8)
OPTIC = pair(-41.5, 53.5) + pair(26, 53.5)
TRAY = pair(-28.5, 42.5) + pair(-2.5, 42.5)
HOOD = pair(-39, 74) + pair(39, 74)
