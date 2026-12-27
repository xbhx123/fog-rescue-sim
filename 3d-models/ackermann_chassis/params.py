"""Shared geometry & kinematic parameters for the Ackermann model-car chassis.

All lengths in millimetres, angles in radians unless a name ends in ``_deg``.
Coordinate system: +X forward, +Y left, +Z up, ground plane at z = 0.

Only the Python standard library is used here so the same file can be imported
by ``freecadcmd`` (FreeCAD's embedded interpreter), a normal CPython venv and
inside the FreeCAD GUI macro.
"""

from __future__ import annotations

import math
from functools import lru_cache

# ---------------------------------------------------------------------------
# Requirement: overall envelope must stay inside 300 x 300 x 300 mm
# ---------------------------------------------------------------------------
ENVELOPE_X = 300.0
ENVELOPE_Y = 300.0
ENVELOPE_Z = 300.0

# ---------------------------------------------------------------------------
# Axles, wheels, steering geometry
# ---------------------------------------------------------------------------
WHEELBASE = 200.0                  # L
X_FRONT = 100.0                    # front axle x
X_REAR = -100.0                    # rear axle x
KINGPIN_HALF_TRACK = 100.0         # Tk = 200 mm between kingpin axes
WHEEL_HALF_TRACK = 118.0           # wheel centre track = 236 mm
SCRUB_OFFSET = WHEEL_HALF_TRACK - KINGPIN_HALF_TRACK  # 18 mm

WHEEL_RADIUS = 32.0                # tire outer radius (OD 64 mm)
WHEEL_WIDTH = 24.0
WHEEL_Z = 32.0                     # wheel / axle centre height
TIRE_INNER_RADIUS = 19.0
RIM_RADIUS = 19.5
RIM_WIDTH = 23.0
RIM_HUB_RADIUS = 6.5
RIM_HUB_WIDTH = 27.0
RIM_SPOKE_HOLE_RADIUS = 4.2
RIM_SPOKE_HOLE_PCD_RADIUS = 11.25
RIM_SPOKE_HOLE_COUNT = 6

# ---------------------------------------------------------------------------
# Chassis plate
# ---------------------------------------------------------------------------
PLATE_LENGTH = 280.0               # along X
PLATE_WIDTH = 170.0                # along Y
PLATE_THICKNESS = 4.0
PLATE_Z0 = 22.0                    # ground clearance
PLATE_Z1 = PLATE_Z0 + PLATE_THICKNESS

# ---------------------------------------------------------------------------
# Front steering linkage: rack-and-pinion behind the front axle
#   kingpin K = (100, +-100)
#   steering arm end B0 = K + (-ARM_DX, -side*ARM_DY)   (z = RACK_Z)
#   rack joint P0 = (RACK_X, +-RACK_HALF)               (z = RACK_Z)
# Parameters were selected by minimising the outer-wheel Ackermann error.
# ---------------------------------------------------------------------------
ARM_DX = 20.0
ARM_DY = 12.0
RACK_BACK = 20.0
RACK_X = X_FRONT - RACK_BACK        # 80 mm
RACK_HALF = 30.0                   # rack joint half spacing at centre
RACK_Z = 34.0                      # steering-arm / tie-rod plane height
TIE_ROD_LEN = (KINGPIN_HALF_TRACK - ARM_DY) - RACK_HALF   # 58 mm
STEERING_ARM_LEN = math.hypot(ARM_DX, ARM_DY)              # 23.324 mm
ARM_LOCAL_Z = RACK_Z - WHEEL_Z     # +2 mm relative to kingpin centre

MAX_INNER_DEG = 32.0               # maximum inner-wheel steering angle
MAX_INNER = math.radians(MAX_INNER_DEG)

# Rack bar
RACK_BAR_LENGTH = 88.0
RACK_BAR_WIDTH_X = 10.0
RACK_BAR_HEIGHT_Z = 8.0
RACK_JOINT_PIN_RADIUS = 2.8
RACK_GUIDE_Y = 13.0
RACK_GUIDE_SIZE = (18.0, 8.0, 15.0)  # x, y, z

# Steering servo + pinion (visual / packaging only, not part of kinematics)
SERVO_CENTER = (50.0, 0.0, 37.0)
SERVO_SIZE = (30.0, 20.0, 22.0)    # x, y, z -> z 26..48
PINION_RADIUS = 8.0
PINION_HEIGHT = 12.0
PINION_CENTER = (RACK_X, 0.0, 40.0)
SHAFT_RADIUS = 3.0
SHAFT_Z = 40.0
SHAFT_X0 = SERVO_CENTER[0] + SERVO_SIZE[0] / 2.0   # 65
SHAFT_X1 = RACK_X

# Rear axle and bearing blocks
AXLE_RADIUS = 3.0
BEARING_Y = 55.0
BEARING_SIZE = (16.0, 14.0, 14.0)  # x, y, z -> z 26..40
BEARING_BORE_RADIUS = 3.2

# Front kingpin supports
KINGPIN_PIN_RADIUS = 4.0
KINGPIN_PIN_Z0 = PLATE_Z0
KINGPIN_PIN_Z1 = 44.0
BRACKET_ARM_SIZE = (20.0, 23.0, 6.0)  # x, y, z centered at z = 25
KNUCKLE_BARREL_RADIUS = 5.5
KNUCKLE_BARREL_Z0 = 28.0
KNUCKLE_BARREL_Z1 = 40.0
KNUCKLE_HUB_RADIUS = 5.0
STEERING_ARM_WIDTH = 7.0
STEERING_ARM_HEIGHT = 6.0
BALL_PIN_RADIUS = 2.8
TIE_ROD_RADIUS = 2.5
TIE_ROD_BALL_RADIUS = 3.2


# ---------------------------------------------------------------------------
# Linkage kinematics
# ---------------------------------------------------------------------------
def _solve_theta(side: int, s: float) -> float:
    """Solve the tie-rod constraint for one knuckle.

    ``s`` is the lateral rack displacement (+Y positive).  ``side`` = +1 for
    the left knuckle, -1 for the right knuckle.  Returns the knuckle rotation
    about +Z in radians (positive = CCW = steering left).
    """
    xr = RACK_X
    ell = TIE_ROD_LEN
    vx = -ARM_DX
    vy = -side * ARM_DY

    def resid(theta: float) -> float:
        c, sn = math.cos(theta), math.sin(theta)
        rx = vx * c - vy * sn
        ry = vx * sn + vy * c
        bx = X_FRONT + rx
        by = side * KINGPIN_HALF_TRACK + ry
        px = xr
        py = side * RACK_HALF + s
        return math.hypot(bx - px, by - py) - ell

    # Find the physical branch by walking outward from theta = 0 in both
    # directions and taking the first sign change.  (A linkage can have a
    # second, folded solution far from zero that we do not want.)
    f0 = resid(0.0)
    if abs(f0) < 1e-12:
        return 0.0
    limit = math.radians(62.0)
    n = 62
    for direction in (+1.0, -1.0):
        prev_t, prev_f = 0.0, f0
        for i in range(1, n + 1):
            t = direction * limit * i / n
            f = resid(t)
            if abs(f) < 1e-12:
                return t
            if prev_f * f < 0.0:
                a, b = prev_t, t
                fa = prev_f
                for _ in range(50):
                    m = 0.5 * (a + b)
                    fm = resid(m)
                    if fa * fm <= 0.0:
                        b = m
                    else:
                        a, fa = m, fm
                return 0.5 * (a + b)
            prev_t, prev_f = t, f
    raise ValueError(f"tie-rod linkage has no solution for s={s:.3f}, side={side}")


@lru_cache(maxsize=None)
def linkage_angles(s_key: float):
    """Return (theta_left, theta_right) in radians for rack shift ``s``.

    The key is rounded to 1e-9 mm to make the cache effective.
    """
    s = s_key
    if abs(s) < 1e-12:
        return 0.0, 0.0
    return _solve_theta(+1, s), _solve_theta(-1, s)


def _angles(s: float):
    return linkage_angles(round(s, 9))


def _compute_s_max() -> float:
    """Rack travel magnitude at which the inner wheel reaches MAX_INNER."""
    prev_s = 0.0
    prev_f = _angles(0.0)[0] - MAX_INNER
    step = 0.25
    s = -step
    while s >= -40.0:
        try:
            th_l = _angles(s)[0]
        except ValueError:
            break
        f = th_l - MAX_INNER
        if f >= 0.0:
            a, b = prev_s, s
            for _ in range(60):
                m = 0.5 * (a + b)
                fm = _angles(m)[0] - MAX_INNER
                if fm >= 0.0:
                    b = m
                else:
                    a = m
            return 0.5 * (a + b)
        prev_s, prev_f = s, f
        s -= step
    raise RuntimeError("could not determine rack travel limit")


S_MAX = abs(_compute_s_max())       # ~8.008 mm rack travel each way


def ackermann_target_outer(theta_inner: float) -> float:
    """Ideal outer-wheel angle for 100 % Ackermann (angles in radians)."""
    if abs(theta_inner) < 1e-12:
        return 0.0
    ai = abs(theta_inner)
    ao = math.atan(1.0 / (1.0 / math.tan(ai) + (2.0 * KINGPIN_HALF_TRACK) / WHEELBASE))
    return math.copysign(ao, theta_inner)


def steering_state(u: float) -> dict:
    """Kinematic state for normalised steering command u in [-1, 1].

    u > 0 : turn left  (CCW yaw, inner wheel = front-left)
    u < 0 : turn right (CW yaw,  inner wheel = front-right)
    """
    u = max(-1.0, min(1.0, float(u)))
    s = -u * S_MAX
    th_l, th_r = _angles(s)
    if u >= 0:
        inner, outer = th_l, th_r
        inner_side = "L"
    else:
        inner, outer = -th_r, -th_l
        inner_side = "R"
    radius = None
    if abs(inner) > 1e-9:
        radius = KINGPIN_HALF_TRACK + WHEELBASE / math.tan(abs(inner))
    return {
        "u": u,
        "s": s,
        "theta_l": th_l,
        "theta_r": th_r,
        "inner": inner,
        "outer": outer,
        "inner_side": inner_side,
        "ideal_outer": ackermann_target_outer(inner),
        "outer_error": outer - ackermann_target_outer(inner),
        "turn_radius": radius,          # distance from rear-axle centre to turn centre
    }


def rot2(x: float, y: float, theta: float):
    c, sn = math.cos(theta), math.sin(theta)
    return x * c - y * sn, x * sn + y * c


def kingpin_xy(side: int):
    return X_FRONT, side * KINGPIN_HALF_TRACK


def arm_end_world(side: int, theta: float):
    """World position of the tie-rod ball joint on the steering arm."""
    c, sn = math.cos(theta), math.sin(theta)
    vx, vy = -ARM_DX, -side * ARM_DY
    rx, ry = vx * c - vy * sn, vx * sn + vy * c
    return X_FRONT + rx, side * KINGPIN_HALF_TRACK + ry, RACK_Z


def rack_joint_world(side: int, s: float):
    return RACK_X, side * RACK_HALF + s, RACK_Z


def front_wheel_center(side: int, theta: float):
    """Wheel centre after rotating the knuckle by theta about the kingpin."""
    c, sn = math.cos(theta), math.sin(theta)
    vx, vy = 0.0, side * SCRUB_OFFSET
    rx, ry = vx * c - vy * sn, vx * sn + vy * c
    return X_FRONT + rx, side * KINGPIN_HALF_TRACK + ry, WHEEL_Z


def tie_rod_endpoints(side: int, s: float, theta: float):
    return rack_joint_world(side, s), arm_end_world(side, theta)


def placements_for_state(u: float) -> dict:
    """Return FreeCAD-style poses for every moving object.

    Each value is ``(x, y, z, yaw_about_Z)`` where the object's local shape
    origin is placed at (x, y, z) and rotated about +Z by yaw.
    """
    st = steering_state(u)
    s, th_l, th_r = st["s"], st["theta_l"], st["theta_r"]
    poses = {}
    poses["Rack"] = (RACK_X, s, RACK_Z, 0.0)
    for side, tag, theta in ((+1, "L", th_l), (-1, "R", th_r)):
        p = rack_joint_world(side, s)
        b = arm_end_world(side, theta)
        mx, my, mz = 0.5 * (p[0] + b[0]), 0.5 * (p[1] + b[1]), 0.5 * (p[2] + b[2])
        yaw = math.atan2(b[1] - p[1], b[0] - p[0])
        poses[f"TieRod_{tag}"] = (mx, my, mz, yaw)
        poses[f"Knuckle_{tag}"] = (X_FRONT, side * KINGPIN_HALF_TRACK, WHEEL_Z, theta)
        wc = front_wheel_center(side, theta)
        poses[f"Tire_F{tag}"] = (wc[0], wc[1], wc[2], theta)
        poses[f"Rim_F{tag}"] = (wc[0], wc[1], wc[2], theta)
    return poses


def static_placements() -> dict:
    """Poses for fixed objects that still need a non-identity placement."""
    poses = {}
    for side, tag in ((+1, "L"), (-1, "R")):
        poses[f"Tire_R{tag}"] = (X_REAR, side * WHEEL_HALF_TRACK, WHEEL_Z, 0.0)
        poses[f"Rim_R{tag}"] = (X_REAR, side * WHEEL_HALF_TRACK, WHEEL_Z, 0.0)
    return poses


if __name__ == "__main__":
    print(f"S_MAX = {S_MAX:.4f} mm   TIE_ROD_LEN = {TIE_ROD_LEN:.2f} mm  "
          f"STEERING_ARM_LEN = {STEERING_ARM_LEN:.3f} mm")
    print("u      s[mm]   inner[deg] outer[deg] ideal[deg] err[deg]  R[mm]")
    for i in range(-5, 6):
        u = i / 5.0
        st = steering_state(u)
        r = "-" if st["turn_radius"] is None else f"{st['turn_radius']:.1f}"
        print(f"{u:+.1f}  {st['s']:7.3f}  {math.degrees(st['inner']):8.2f}  "
              f"{math.degrees(st['outer']):8.2f}  {math.degrees(st['ideal_outer']):8.2f}  "
              f"{math.degrees(st['outer_error']):+7.2f}  {r}")
