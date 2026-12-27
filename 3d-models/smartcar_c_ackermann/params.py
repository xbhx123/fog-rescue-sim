"""Smart-car 'C-car' 4-wheel Ackermann reference model parameters.

Publicly reported typical values (see README / report):
  wheelbase L ~ 260 mm, front wheel track ~ 180 mm, servo horn ~ 25 mm class,
  tie-rod ~ 70-100 mm, rear dual independent motor drive, front servo steering.
No official CAD/complete dimension sheet is publicly available, so this is a
parametric engineering reconstruction with explicitly stated assumptions.
All lengths in mm, angles in radians unless noted.
"""
from __future__ import annotations
import math

# ---- overall vehicle dimensions (reconstruction assumptions) ----
WHEELBASE = 260.0
X_FRONT = 130.0
X_REAR = -130.0
WHEEL_RADIUS = 32.5                 # tire OD 65 mm
WHEEL_WIDTH = 22.0
WHEEL_Z = 32.5
FRONT_WHEEL_HALF_TRACK = 90.0       # front wheel-centre track 180 mm
REAR_WHEEL_HALF_TRACK = 92.0        # rear wheel-centre track 184 mm
KINGPIN_HALF_TRACK = 74.0           # kingpin track 148 mm (scrub offset 16 mm)
SCRUB_OFFSET = FRONT_WHEEL_HALF_TRACK - KINGPIN_HALF_TRACK
TIRE_INNER_R = 20.0
RIM_RADIUS = 20.0
RIM_WIDTH = 20.0
RIM_HUB_RADIUS = 6.0
RIM_HUB_WIDTH = 24.0
PLATE_X0, PLATE_X1 = -145.0, 145.0
PLATE_HALF_W = 75.0
PLATE_Z0, PLATE_Z1 = 15.0, 18.0

# ---- steering linkage (optimised for Tk=148, L=260, max inner 28 deg) ----
ARM_DX = 11.6
ARM_DY = 3.0
RACK_BACK = 24.3
RACK_X = X_FRONT - RACK_BACK         # 105.7
RACK_HALF = 5.0                      # rack joint half spacing
RACK_Z = 40.0
RACK_BAR_LEN = 44.0
RACK_BAR_W = 8.0
RACK_BAR_H = 8.0
RACK_GUIDE_Y = 18.0
TIE_ROD_LEN = math.hypot(RACK_X - (X_FRONT - ARM_DX),
                         (KINGPIN_HALF_TRACK - ARM_DY) - RACK_HALF)  # ~67.21
STEERING_ARM_LEN = math.hypot(ARM_DX, ARM_DY)
MAX_INNER_DEG = 28.0
MAX_INNER = math.radians(MAX_INNER_DEG)

# ---- real servo + horn + drag link (40x20x20 low-profile class) ----
SERVO_SIZE = (40.0, 20.0, 20.0)
SERVO_Z0, SERVO_Z1 = 18.0, 38.0
SERVO_CENTER = (85.7, 0.0, 28.0)     # body x 65.7..105.7, y +-10, z 18..38
SERVO_SHAFT_RADIUS = 3.0
SERVO_HORN_Z = 40.0
SERVO_HORN_RADIUS = 14.0
SERVO_HORN_ANGLE0 = math.radians(90.0)
STEERING_LINK_RADIUS = 2.0
STEERING_LINK_BALL_RADIUS = 3.0
RACK_PIN_BALL_RADIUS = 2.8
# bracket (relative layout same as validated v6 bracket, shifted to this servo)
SERVO_BRACKET_RAIL_Y = (10.5, 14.0)
SERVO_BRACKET_RAIL_X = (61.7, 95.7)
SERVO_BRACKET_RAIL_Z = (18.0, 21.0)
SERVO_BRACKET_POST_X = (71.2, 90.2)
SERVO_BRACKET_POST_Y = 12.0
SERVO_BRACKET_POST_Z = (18.0, 38.3)
SERVO_BRACKET_STRAP_Z = (36.8, 38.3)
SERVO_BRACKET_STRAP_X = 4.5


def _solve_theta(side: int, s: float) -> float:
    xr = RACK_X
    ell = TIE_ROD_LEN
    vx, vy = -ARM_DX, -side * ARM_DY

    def res(theta: float) -> float:
        c, sn = math.cos(theta), math.sin(theta)
        rx = vx * c - vy * sn
        ry = vx * sn + vy * c
        bx = X_FRONT + rx
        by = side * KINGPIN_HALF_TRACK + ry
        px = xr
        py = side * RACK_HALF + s
        return math.hypot(bx - px, by - py) - ell

    f0 = res(0.0)
    if abs(f0) < 1e-12:
        return 0.0
    limit = math.radians(62.0)
    n = 62
    for direction in (+1.0, -1.0):
        prev_t, prev_f = 0.0, f0
        for i in range(1, n + 1):
            t = direction * limit * i / n
            f = res(t)
            if abs(f) < 1e-12:
                return t
            if prev_f * f < 0.0:
                a, b = prev_t, t
                fa = prev_f
                for _ in range(55):
                    m = 0.5 * (a + b)
                    fm = res(m)
                    if fa * fm <= 0.0:
                        b = m
                    else:
                        a, fa = m, fm
                return 0.5 * (a + b)
            prev_t, prev_f = t, f
    raise ValueError(f"no linkage solution for s={s}")


_cache = {}
def linkage_angles(s: float):
    key = round(s, 10)
    if key not in _cache:
        if abs(key) < 1e-12:
            _cache[key] = (0.0, 0.0)
        else:
            _cache[key] = (_solve_theta(+1, key), _solve_theta(-1, key))
    return _cache[key]


def _compute_s_max() -> float:
    prev = 0.0
    for i in range(1, 501):
        s = -i * 0.025
        th_l = linkage_angles(s)[0]
        if th_l >= MAX_INNER:
            a, b = prev, s
            for _ in range(60):
                m = 0.5 * (a + b)
                if linkage_angles(m)[0] >= MAX_INNER:
                    b = m
                else:
                    a = m
            return -0.5 * (a + b)
        prev = s
    raise RuntimeError("smax not found")


S_MAX = _compute_s_max()


def ackermann_target_outer(theta_inner: float) -> float:
    if abs(theta_inner) < 1e-12:
        return 0.0
    ai = abs(theta_inner)
    ao = math.atan(1.0 / (1.0 / math.tan(ai) + (2.0 * KINGPIN_HALF_TRACK) / WHEELBASE))
    return math.copysign(ao, theta_inner)


# servo horn / drag link kinematics (rack pin at (RACK_X, s, RACK_Z))
def _horn_ball(phi: float):
    return (SERVO_CENTER[0] + SERVO_HORN_RADIUS * math.cos(phi),
            SERVO_CENTER[1] + SERVO_HORN_RADIUS * math.sin(phi))


def _horn_dist(phi: float, s: float) -> float:
    bx, by = _horn_ball(phi)
    return math.hypot(RACK_X - bx, s - by)


STEERING_LINK_LEN = _horn_dist(SERVO_HORN_ANGLE0, 0.0)


def servo_horn_angle(s: float) -> float:
    L = STEERING_LINK_LEN
    lo = SERVO_HORN_ANGLE0 - math.radians(85.0)
    hi = SERVO_HORN_ANGLE0 + math.radians(85.0)
    n = 240
    prev_t = lo
    prev_f = _horn_dist(lo, s) - L
    roots = []
    for i in range(1, n + 1):
        t = lo + (hi - lo) * i / n
        f = _horn_dist(t, s) - L
        if abs(f) < 1e-12:
            roots.append(t)
        elif prev_f * f < 0.0:
            a, b = prev_t, t
            fa = prev_f
            for _ in range(55):
                m = 0.5 * (a + b)
                fm = _horn_dist(m, s) - L
                if fa * fm <= 0.0:
                    b = m
                else:
                    a, fa = m, fm
            roots.append(0.5 * (a + b))
        prev_t, prev_f = t, f
    if not roots:
        raise ValueError(f"servo horn linkage has no solution for s={s}")
    return min(roots, key=lambda p: abs(p - SERVO_HORN_ANGLE0))


HORN_TRAVEL_MIN = servo_horn_angle(-S_MAX)
HORN_TRAVEL_MAX = servo_horn_angle(+S_MAX)


def steering_state(u: float) -> dict:
    """u > 0 turns LEFT (CCW); u < 0 turns RIGHT."""
    u = max(-1.0, min(1.0, float(u)))
    s = -u * S_MAX
    th_l, th_r = linkage_angles(s)
    if u >= 0:
        inner, outer, inner_side = th_l, th_r, "L"
    else:
        inner, outer, inner_side = -th_r, -th_l, "R"
    R = None
    if abs(inner) > 1e-9:
        R = KINGPIN_HALF_TRACK + WHEELBASE / math.tan(abs(inner))
    phi = servo_horn_angle(s)
    return {"u": u, "s": s, "theta_l": th_l, "theta_r": th_r, "inner": inner,
            "outer": outer, "inner_side": inner_side,
            "ideal_outer": ackermann_target_outer(inner),
            "outer_error": outer - ackermann_target_outer(inner),
            "turn_radius": R, "horn_angle": phi,
            "horn_delta_deg": math.degrees(phi - SERVO_HORN_ANGLE0)}


def rot2(x, y, th):
    c, sn = math.cos(th), math.sin(th)
    return x * c - y * sn, x * sn + y * c


def front_wheel_center(side: int, theta: float):
    rx, ry = rot2(0.0, side * SCRUB_OFFSET, theta)
    return X_FRONT + rx, side * KINGPIN_HALF_TRACK + ry, WHEEL_Z


def arm_end_world(side: int, theta: float):
    vx, vy = -ARM_DX, -side * ARM_DY
    rx, ry = rot2(vx, vy, theta)
    return X_FRONT + rx, side * KINGPIN_HALF_TRACK + ry, RACK_Z


def rack_joint_world(side: int, s: float):
    return RACK_X, side * RACK_HALF + s, RACK_Z


def placements_for_state(u: float) -> dict:
    st = steering_state(u)
    s, th_l, th_r, phi = st["s"], st["theta_l"], st["theta_r"], st["horn_angle"]
    poses = {"Rack": (RACK_X, s, RACK_Z, 0.0)}
    poses["ServoHorn"] = (SERVO_CENTER[0], SERVO_CENTER[1], SERVO_HORN_Z, phi)
    bx, by = _horn_ball(phi)
    poses["SteeringLink"] = (0.5 * (bx + RACK_X), 0.5 * (by + s), RACK_Z,
                             math.atan2(s - by, RACK_X - bx))
    for side, tag, th in ((+1, "L", th_l), (-1, "R", th_r)):
        p = rack_joint_world(side, s)
        b = arm_end_world(side, th)
        poses[f"TieRod_{tag}"] = (0.5 * (p[0] + b[0]), 0.5 * (p[1] + b[1]), RACK_Z,
                                  math.atan2(b[1] - p[1], b[0] - p[0]))
        poses[f"Knuckle_{tag}"] = (X_FRONT, side * KINGPIN_HALF_TRACK, WHEEL_Z, th)
        wc = front_wheel_center(side, th)
        poses[f"Tire_F{tag}"] = (wc[0], wc[1], wc[2], th)
        poses[f"Rim_F{tag}"] = (wc[0], wc[1], wc[2], th)
    return poses


def static_placements() -> dict:
    out = {}
    for side, tag in ((+1, "L"), (-1, "R")):
        out[f"Tire_R{tag}"] = (X_REAR, side * REAR_WHEEL_HALF_TRACK, WHEEL_Z, 0.0)
        out[f"Rim_R{tag}"] = (X_REAR, side * REAR_WHEEL_HALF_TRACK, WHEEL_Z, 0.0)
    return out


if __name__ == "__main__":
    print(f"TIE_ROD_LEN={TIE_ROD_LEN:.3f} ARM={STEERING_ARM_LEN:.3f} S_MAX={S_MAX:.3f}")
    print(f"STEERING_LINK_LEN={STEERING_LINK_LEN:.3f} horn deltas L/R={math.degrees(HORN_TRAVEL_MIN-SERVO_HORN_ANGLE0):.1f}/{math.degrees(HORN_TRAVEL_MAX-SERVO_HORN_ANGLE0):.1f} deg")
    for u in (-1,-0.5,0,0.5,1):
        st=steering_state(u)
        print(f"u={u:+.1f} s={st['s']:+.2f} inner={math.degrees(st['inner']):.2f} outer={math.degrees(st['outer']):.2f} ideal={math.degrees(st['ideal_outer']):.2f} err={math.degrees(st['outer_error']):+.2f} R={st['turn_radius']} horn_d={st['horn_delta_deg']:+.1f}")
