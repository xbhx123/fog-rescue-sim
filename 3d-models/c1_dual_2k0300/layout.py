"""C1 R1 • mm. Coordinate system shared by FreeCAD and the ECAD drawings."""

from pathlib import Path

HERE = Path(__file__).resolve().parent
BASE = HERE.parent / "smartcar_c1_official"
OUT = HERE / "outputs"
PCB = OUT / "pcb"
CACHE = HERE / ".render"

# carrier, in the frame of node A (+X forward, +Y towards its USB ports).
# Node B uses the same board, rotated by 180° with respect to the car.
W, H, R, T = 80.0, 116.0, 4.0, 1.6
HOLES = [(x, y) for x in (-35, 35) for y in (-45, 45)]
DRILL, COURTYARD = 3.3, 8.0
FREE = (-31, -54, 62, 32, 18)  # lower left, w, h, available component height
MODULE = (66.0, 48.0)  # SeekFree LS2K0300 CoreBoard V1.0 drawing
SHIFT, SOCKET = 15.0, 10.0
PITCH = 2.54
NODES = {  # center x, frame bottom, rotation, chassis pillars (one side)
    "A": (107, 84, 0, [(72, 31), (141, 32)]),
    "B": (-90, 70, 180, [(-109, 34), (-53.5, 53.5)]),
}
FRAME, GAP = 2.5, 8.0
OPTICAL_POSTS = [(x, s * 53.5) for x in (-41.5, 26) for s in (-1, 1)]
TRAY_POSTS = [(x, s * 42.5) for x in (-28.5, -2.5) for s in (-1, 1)]
GLASS, PUPIL, AXIS = -18.0, 34.0, 93.0
ACTIVE = (110.0, 62.0)
MARKER_TOP = 142.0


def feet(node):
    return [(x, s * y) for x, y in NODES[node][3] for s in (-1, 1)]


def rows():
    """Double-row connector banks. Inferred extents, not a solder footprint."""
    # Manufacturer drawing viewed from above; +u goes towards USB, +v towards ANT.
    # Rotate CCW onto carrier A: (x,y) = (-v,u+SHIFT).
    a, b = MODULE[0] / 2, MODULE[1] / 2
    return [
        (-b + 2.41, -a + 3 * PITCH + SHIFT, 2, 20),
        (b - 2.41 - PITCH, -a + 3 * PITCH + SHIFT, 2, 18),
        (b - 2.41 - 15 * PITCH, -a + PITCH + SHIFT, 16, 2),
    ]
