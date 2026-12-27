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
ENVELOPE_Z = 150.0                 # 雾境驰援细则：车模总高度 ≤ 15 cm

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
PLATE_THICKNESS = 3.0              # 3 mm 6061-T6 aluminium (was 4 mm in v1)
PLATE_Z0 = 23.0                    # ground clearance (bottom of plate)
PLATE_Z1 = PLATE_Z0 + PLATE_THICKNESS   # top of plate stays at z = 26 mm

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
RACK_GUIDE_Y = 15.5                # moved outboard to clear the real servo body (y +-10)
RACK_GUIDE_SIZE = (18.0, 8.0, 15.0)  # x, y, z

# ---------------------------------------------------------------------------
# v6: REAL low-profile steering servo + horn + drag link -> central rack pin.
# Reference servo: Savox SC-1258TG-class low-profile standard servo,
# 40.0 x 20.0 x 20.0 mm, 12 kg.cm @ 6 V, 0.07 s/60 deg, 25T spline.
# Servo lies flat on the chassis top (z 26..46) under the front deck; output
# shaft is vertical (axis Z) at (60, 0); the horn rotates in the z=48 plane and
# drives a central vertical pin on the rack through a rigid ball-ended link.
# ---------------------------------------------------------------------------
SERVO_CENTER = (60.0, 0.0, 36.0)   # body centre: x 40..80, y -10..10, z 26..46
SERVO_SIZE = (40.0, 20.0, 20.0)
SERVO_Z0, SERVO_Z1 = 26.0, 46.0
SERVO_BODY_X = (40.0, 80.0)
SERVO_BODY_Y = (-10.0, 10.0)
SERVO_SHAFT_RADIUS = 3.0
SERVO_SHAFT_Z = (46.0, 46.8)
SERVO_HORN_Z = 48.0
SERVO_HORN_RADIUS = 14.0
SERVO_HORN_ANGLE0_DEG = 90.0       # horn points +Y at rack centre (s = 0)
SERVO_HORN_ANGLE0 = math.radians(SERVO_HORN_ANGLE0_DEG)
RACK_INPUT_PIN_RADIUS = 2.2
RACK_INPUT_BALL_RADIUS = 2.8
RACK_INPUT_LOCAL_Z = 14.0          # rack local origin z=34 -> ball centre z=48.0
STEERING_LINK_RADIUS = 2.0
STEERING_LINK_BALL_RADIUS = 3.0
# bracket (printed PETG) around the servo body
SERVO_BRACKET_RAIL_Y = (10.5, 14.0)    # side rails outside the body
SERVO_BRACKET_RAIL_X = (36.0, 70.0)
SERVO_BRACKET_RAIL_Z = (26.0, 29.0)
SERVO_BRACKET_POST_X = (45.5, 64.5)
SERVO_BRACKET_POST_Y = 12.0
SERVO_BRACKET_POST_Z = (26.0, 46.3)
SERVO_BRACKET_STRAP_Z = (44.8, 46.3)
SERVO_BRACKET_STRAP_X = 4.5            # strap width along X

# real horn/link kinematics
def _horn_ball(phi: float):
    return (SERVO_CENTER[0] + SERVO_HORN_RADIUS * math.cos(phi),
            SERVO_CENTER[1] + SERVO_HORN_RADIUS * math.sin(phi))

def _horn_link_dist(phi: float, s: float) -> float:
    bx, by = _horn_ball(phi)
    return math.hypot(RACK_X - bx, s - by)

STEERING_LINK_LEN = _horn_link_dist(SERVO_HORN_ANGLE0, 0.0)   # 24.413 mm

def servo_horn_angle(s: float) -> float:
    """Solve |P_rack(s) - B_horn(phi)| = L, physical branch near phi0."""
    L = STEERING_LINK_LEN
    lo = SERVO_HORN_ANGLE0 - math.radians(85.0)
    hi = SERVO_HORN_ANGLE0 + math.radians(85.0)
    n = 240
    prev_t = lo
    prev_f = _horn_link_dist(lo, s) - L
    roots = []
    for i in range(1, n + 1):
        t = lo + (hi - lo) * i / n
        f = _horn_link_dist(t, s) - L
        if abs(f) < 1e-12:
            roots.append(t)
        elif prev_f * f < 0.0:
            a, b = prev_t, t
            fa = prev_f
            for _ in range(55):
                m = 0.5 * (a + b)
                fm = _horn_link_dist(m, s) - L
                if fa * fm <= 0.0:
                    b = m
                else:
                    a, fa = m, fm
            roots.append(0.5 * (a + b))
        prev_t, prev_f = t, f
    if not roots:
        raise ValueError(f"servo horn linkage has no solution for s={s:.3f}")
    return min(roots, key=lambda p: abs(p - SERVO_HORN_ANGLE0))

# (reachability/travel is computed right after S_MAX below)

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

# real-servo horn linkage travel (full left s = -S_MAX, full right s = +S_MAX)
HORN_TRAVEL_MIN = servo_horn_angle(-S_MAX)
HORN_TRAVEL_MAX = servo_horn_angle(+S_MAX)
HORN_DELTA_LEFT_DEG = math.degrees(HORN_TRAVEL_MIN - SERVO_HORN_ANGLE0)   # negative
HORN_DELTA_RIGHT_DEG = math.degrees(HORN_TRAVEL_MAX - SERVO_HORN_ANGLE0)  # positive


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
    phi = servo_horn_angle(s)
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
        "horn_angle": phi,
        "horn_delta_deg": math.degrees(phi - SERVO_HORN_ANGLE0),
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
    # real servo horn + drag link
    phi = st["horn_angle"]
    poses["ServoHorn"] = (SERVO_CENTER[0], SERVO_CENTER[1], SERVO_HORN_Z, phi)
    bx, by = _horn_ball(phi)
    px, py, pz = RACK_X, s, SERVO_HORN_Z
    poses["SteeringLink"] = (0.5 * (bx + px), 0.5 * (by + py), pz,
                             math.atan2(py - by, px - bx))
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


# ===========================================================================
# v2 additions: double-wishbone suspension, dual rear brushless drive,
# central negative-pressure fan, electronics decks / PCB space
# ===========================================================================
import math as _math

# ---------------------------------------------------------------------------
# Double-wishbone suspension (front and rear share the same basic geometry)
# ---------------------------------------------------------------------------
Z_LOW = 19.0                       # lower ball joint / lower arm plane
Z_UP = 48.0                        # upper ball joint / upper arm plane
WISHBONE_THICKNESS = 4.0
LOWER_INNER_DX = 26.0             # lower arm inner pivots at x_axle +- 26
UPPER_INNER_DX = 22.0             # upper arm inner pivots at x_axle +- 22
LOWER_INNER_Y = 66.0              # lower arm inner pivots y = +-66
UPPER_INNER_Y_FRONT = 69.0        # upper arm inner pivots = front tower outer face
UPPER_INNER_Y_REAR = 75.0         # upper arm inner pivots = rear tower outer face
WISHBONE_OUTER_Y = 100.0          # ball joints on the steering axis / upright
ARM_LEG_WIDTH = 5.5               # in-plane width of printed A-arm legs
ARM_BOSS_RADIUS = 4.5
ARM_OUTER_BOSS_RADIUS = 5.0

# Shock towers (printed side plates in the X-Z plane)
FRONT_TOWER_Y = 66.0
FRONT_TOWER_T = 6.0               # plate thickness along Y
FRONT_TOWER_X0, FRONT_TOWER_X1 = 68.0, 132.0
FRONT_TOWER_Z0, FRONT_TOWER_Z1 = 26.0, 86.0
REAR_TOWER_Y = 72.0
REAR_TOWER_T = 6.0
REAR_TOWER_X0, REAR_TOWER_X1 = -132.0, -68.0
REAR_TOWER_Z0, REAR_TOWER_Z1 = 26.0, 88.0

# Coil-over shocks: common 65 mm eye-to-eye aluminium oil shocks
SHOCK_LEN = 65.0
SHOCK_BODY_RADIUS = 5.5
SHOCK_SPRING_RADIUS = 6.3
SHOCK_WIRE_RADIUS = 1.15
LOWER_SHOCK_Y = 86.0
LOWER_SHOCK_Z = 21.0               # lower eye sits on top of the lower arm
UPPER_SHOCK_Y_FRONT = 70.0         # just outboard of the front tower face
UPPER_SHOCK_Z_FRONT = LOWER_SHOCK_Z + _math.sqrt(
    SHOCK_LEN ** 2 - (LOWER_SHOCK_Y - UPPER_SHOCK_Y_FRONT) ** 2
)                                   # 84.0 mm
UPPER_SHOCK_Y_REAR = 77.0          # just outboard of the rear tower face
UPPER_SHOCK_Z_REAR = LOWER_SHOCK_Z + _math.sqrt(
    SHOCK_LEN ** 2 - (LOWER_SHOCK_Y - UPPER_SHOCK_Y_REAR) ** 2
)                                   # 85.37 mm
TRAVEL_FRONT_HALF = 6.0            # +-6 mm wheel travel (jounce/rebound)
TRAVEL_REAR_HALF = 5.0             # +-5 mm, limited by dogbone angle

# Lower arm inner hinge blocks under the chassis plate (printed PETG)
LOWER_MOUNT_SIZE = (12.0, 12.0, 7.0)   # x, y, z -> z 16..23 (bolted under plate)
LOWER_MOUNT_Z = 19.5

# ---------------------------------------------------------------------------
# Dual rear brushless drive: 2x 3650 inrunner, 48P 15T -> 60T, CVD/dogbone
# ---------------------------------------------------------------------------
MOTOR_X = X_REAR                   # -100
MOTOR_Z = 53.5                     # motor axis height (pinion plane)
MOTOR_HALF_SPACING_Y = 28.0        # left motor spans y 3..53, right -53..-3
MOTOR_RADIUS = 18.0
MOTOR_LENGTH = 50.0
MOTOR_SHAFT_RADIUS = 2.5
MOTOR_SHAFT_END_Y = 68.0           # shaft reaches through the pinion

MOTOR_PLATE_Y = 55.5               # thickness 5, 53..58
MOTOR_PLATE_T = 5.0
MOTOR_PLATE_X0, MOTOR_PLATE_X1 = -130.0, -70.0
MOTOR_PLATE_Z0, MOTOR_PLATE_Z1 = 26.0, 80.0
MOTOR_PLATE_HOLE_R = 15.0          # motor front face register
MOTOR_MOUNT_X = 12.5               # 25 mm square M3 pattern
MOTOR_MOUNT_Z = 12.5

GEAR_MODEULE = 25.4 / 48.0         # 48 diametral pitch -> module 0.529 mm
PINION_TEETH = 15
SPUR_TEETH = 60
PINION_OUTER_R = 0.5 * GEAR_MODEULE * (PINION_TEETH + 2.0)
SPUR_OUTER_R = 0.5 * GEAR_MODEULE * (SPUR_TEETH + 2.0)
GEAR_WIDTH = 6.0
GEAR_PLANE_Y = 64.0                # gear/pinion plane centered at y = +-64
OUTPUT_Z = 33.5                    # output shaft axis height (686 bearing in tower)
GEAR_SLOT_X0, GEAR_SLOT_X1 = -121.0, -79.0
GEAR_SLOT_Y0, GEAR_SLOT_Y1 = 58.0, 70.0   # one slot per side
OUTPUT_SHAFT_RADIUS = 3.0
OUTPUT_CUP_Y = 83.0
OUTPUT_CUP_RADIUS = 5.5
OUTPUT_CUP_LENGTH = 7.0
WHEEL_CUP_Y = 97.0                 # drive cup on each rear upright
WHEEL_CUP_RADIUS = 4.5

# ---------------------------------------------------------------------------
# v4: thin central negative-pressure blower under the screen
# Common part: 7530 12 V 4-wire PWM centrifugal blower (75 x 75 x 30 mm),
# bottom axial inlet, side (tangential) exhaust into a 9 mm plenum below the
# screen tray, then out through the tray perimeter.
# ---------------------------------------------------------------------------
FAN_X, FAN_Y = 0.0, 0.0
FAN_HOUSING = 75.0                 # square housing side
FAN_Z0, FAN_Z1 = 10.0, 40.0        # 30 mm thin (old EDF duct was 60 mm)
FAN_ZC = 0.5 * (FAN_Z0 + FAN_Z1)   # 25
FAN_CHAMBER_R = 31.0
FAN_INLET_R = 25.0
FAN_OUTLET_Y = 20.0                # side outlet half-width
FAN_OUTLET_Z = (17.0, 33.0)
FAN_HUB_RADIUS = 10.0
FAN_HUB_Z0, FAN_HUB_Z1 = 21.0, 33.0
FAN_BLADES = 9
FAN_BLADE_R0, FAN_BLADE_R1 = 9.0, 29.0
FAN_ROTOR_Z = 27.0
FAN_ROTOR_PITCH_DEG = 30.0
FAN_STATOR_Z = (13.0, 15.5)
PLATE_FAN_HOLE = 77.0              # square opening 77 x 77 in chassis plate
FAN_FRAME_SIZE = 97.0
FAN_FRAME_Z0, FAN_FRAME_Z1 = PLATE_Z1, PLATE_Z1 + 4.0
FAN_GUARD_TOP_Z = 38.5
FAN_GUARD_BOTTOM_Z = 8.8
FAN_GUARD_RING_RADII = (11.0, 17.0, 23.0, 28.5)
FAN_GUARD_RING_TUBE = 0.9
FAN_GUARD_SPOKES = 6
FAN_GUARD_SPOKE_W = 2.2

# ---------------------------------------------------------------------------
# Electronics decks and reference packaging (v4: PCBs at BOTH ends)
# ---------------------------------------------------------------------------
# Front deck: A control core bay + 4S battery
FRONT_DECK_X0, FRONT_DECK_X1 = 42.0, 138.0
FRONT_DECK_Y0, FRONT_DECK_Y1 = -55.0, 55.0
FRONT_DECK_Z0, FRONT_DECK_Z1 = 52.0, 54.5
# Rear deck: B algorithm core bay + 2 motor ESCs + fan ESC + UBEC
REAR_DECK_X0, REAR_DECK_X1 = -138.0, -42.0
REAR_DECK_Y0, REAR_DECK_Y1 = -66.0, 66.0
REAR_DECK_Z0, REAR_DECK_Z1 = 74.0, 76.5
DECK_POST_SIZE = 10.0
# front deck posts: 3 coaxial with A-bay standoff holes + 1 extra (46.5,-20)
FRONT_DECK_POST_XY = ((46.5, -51.5), (133.5, -51.5), (133.5, 5.5), (46.5, -20.0))
FRONT_DECK_EXTRA_SCREW_XY = (46.5, -20.0)
REAR_EXTRA_POST_XY = ((-133.5, 62.5), (-46.5, 62.5))   # extra support under rear-deck strip corners
FRONT_DECK_SCREW_RADIUS = 2.8
FRONT_DECK_SCREW_H = 1.8

CORE_BOARD_MAX = (93.0, 63.0)      # 龙芯 2K0300 蜂鸟板 / 控制载板 标准包络
CORE_HOLE_DX = 43.5                # 87 mm pitch
CORE_HOLE_DY = 28.5                # 57 mm pitch
CORE_STANDOFF_H = 8.0              # deck top -> board bottom
CORE_POST_R = 3.0
CORE_PCB_T = 1.6

# A bay on the front deck: centre (90, -23), board y -54.5..8.5
CORE_A_CENTER = (90.0, -23.0)
CORE_A_Z0 = FRONT_DECK_Z1 + CORE_STANDOFF_H          # 62.5
# B bay on the rear deck: centre (-90, -34), board y -65.5..-2.5
CORE_B_CENTER = (-90.0, -34.0)
CORE_B_Z0 = REAR_DECK_Z1 + CORE_STANDOFF_H           # 84.5

# A board: OWC STM32H743 core module (68.59 x 40.89 mm) on a 93 x 63 carrier
H743_MODULE_X, H743_MODULE_Y, H743_MODULE_T = 68.59, 40.89, 10.0
H743_HEADER_H = 8.5
H743_HEADER_ROW_PITCH = 35.56      # measured row centre distance from OWC docs
H743_HEADER_LEN = 53.34            # 22 pins x 2.54
# B board: Loongson 2K0300 / 2K0301 Linux algorithm board (ref 93 x 63)
LOONGSON_HEATSINK = (28.0, 28.0, 10.0)
LOONGSON_HEATSINK_CENTER = (-94.0, -34.0)

# Reference component envelopes (front deck battery + rear deck strip)
BATTERY_SIZE = (85.0, 35.0, 28.0)
BATTERY_CENTER = (93.0, 31.0, FRONT_DECK_Z1 + BATTERY_SIZE[2] / 2.0)   # x 50.5..135.5, y 13.5..48.5
# printed battery tray + strap (on front deck)
BATTERY_TRAY_OUTER = (90.0, 40.0, 10.0)     # x, y, z (z 54.5..64.5)
BATTERY_TRAY_CENTER = (93.0, 31.0, FRONT_DECK_Z1 + 5.0)
BATTERY_TRAY_WALL = 1.5
BATTERY_STRAP_CENTER_X = 90.0
BATTERY_STRAP_WIDTH = 10.0                  # along X
BATTERY_STRAP_THICK = 1.2
BATTERY_STRAP_Z = (64.5, BATTERY_CENTER[2] + BATTERY_SIZE[2] / 2.0 + 1.2)  # 64.5..83.7
ESC_MOTOR_SIZE = (40.0, 30.0, 12.0)
ESC_MOTOR_CENTERS = ((-112.0, 18.0, REAR_DECK_Z1 + 6.0),
                     (-66.0, 18.0, REAR_DECK_Z1 + 6.0))
ESC_FAN_SIZE = (45.0, 28.0, 10.0)
ESC_FAN_CENTER = (-112.0, 51.0, REAR_DECK_Z1 + 5.0)
UBEC_SIZE = (30.0, 20.0, 10.0)
UBEC_CENTER = (-66.0, 51.0, REAR_DECK_Z1 + 5.0)

# ---------------------------------------------------------------------------
# v5: 5-inch screen STOOD UPRIGHT (landscape, glass facing +X) at the centre
# above the thin blower, because lying flat wastes planar space. It only takes
# a 28 mm deep shelf (x -26..+2), leaving both front/rear decks for PCBs.
# Camera sits on the front side looking -X at the screen, inside a matte
# black half-hood (top + two sides + rear wall, open toward +X for access).
# ---------------------------------------------------------------------------
SCREEN_GLASS_X = -10.0                         # glass plane faces +X
SCREEN_BODY = (8.5, 150.0, 72.0)               # X thickness, Y width, Z height (upright phone)
SCREEN_CENTER = (SCREEN_GLASS_X - SCREEN_BODY[0] / 2.0, 0.0, 98.0)   # (-14.25, 0, 98)
SCREEN_BOTTOM_Z = SCREEN_CENTER[2] - SCREEN_BODY[2] / 2.0            # 62
SCREEN_TOP_Z = SCREEN_CENTER[2] + SCREEN_BODY[2] / 2.0               # 134
SCREEN_ACTIVE = (110.0, 62.0)                  # active Y width x Z height (5" 16:9)
SCREEN_ACTIVE_CENTER = (SCREEN_GLASS_X + 0.2, 0.0, SCREEN_CENTER[2])
SCREEN_MAX_BODY = (152.0, 72.5, 10.0)          # (Y width, Z height, X thickness) bay clearance
# Upright stand: shelf + 2 pylons + 2 side clamps
SCREEN_SHELF = (-26.0, 2.0, -84.0, 84.0, 58.0, 62.0)   # x0,x1,y0,y1,z0,z1
SCREEN_POST_XY = ((-14.0, 62.0), (-14.0, -62.0))
SCREEN_POST_R = 3.0
SCREEN_CLAMP_Y = (76.0, 82.0)                  # inner/outer faces (inner span 152)
SCREEN_CLAMP_X = (-21.0, -7.0)
SCREEN_CLAMP_Z = (66.0, 128.0)
# Half-hood: top panel + 2 side walls + rear wall + camera bracket
SCREEN_HOOD_X = (-24.0, 70.0)
SCREEN_HOOD_Y = (-84.0, 84.0)
SCREEN_HOOD_Z = (58.0, 138.0)
SCREEN_HOOD_WALL = 2.0
SCREEN_HOOD_TOP_Z = (136.0, 138.0)
SCREEN_HOOD_SIDE_Y = (82.0, 84.0)             # outside the clamps, inside chassis 85
SCREEN_HOOD_REAR_X = (-24.0, -22.0)
# Viewport reference panels on the glass plane (thin boxes in Y-Z plane)
VIEWPORT_SIZE = (0.3, 48.0, 36.0)              # X thin, Y, Z
VIEWPORT_Y_CENTERS = (-26.5, 26.5)
VIEWPORT_Z_CENTER = 98.0

# Onboard camera: centered above the front deck, looking -X at the screen
CAMERA_BODY = (22.0, 25.0, 25.0)               # X depth, Y width, Z height
CAMERA_CENTER = (54.0, 0.0, 98.0)              # x 43..65, z 85.5..110.5 (clears H743 top 82.6)
CAMERA_LENS_RADIUS = 7.0
CAMERA_LENS_X = (35.0, 43.0)                   # lens barrel protrudes toward -X; front x = 35
CAMERA_LENS_TO_SCREEN = CAMERA_LENS_X[0] - SCREEN_GLASS_X   # 45 mm
CAMERA_REQUIRED_HFOV_DEG = 2.0 * _math.degrees(
    _math.atan((SCREEN_ACTIVE[0] / 2.0) / CAMERA_LENS_TO_SCREEN))  # ~101.4 deg
CAMERA_BRACKET = (51.0, 63.0, -10.0, 10.0, 110.5, 136.0)   # x0,x1,y0,y1,z0,z1 hanger from hood top

# Printed underbody skirt panels (TPU 95A, 1.6 mm walls) for ground-effect sealing
SKIRT_Z0, SKIRT_Z1 = 8.0, PLATE_Z0
SKIRT_T = 2.0
SIDE_SKIRT_X0, SIDE_SKIRT_X1 = -58.0, 58.0
SIDE_SKIRT_Y = 83.5
FRONT_SKIRT_X = 138.0
REAR_SKIRT_X = -138.0
SKIRT_HALF_WIDTH = 72.0

# Material densities (g / mm^3) for the CAD mass budget
DENSITY = {
    "aluminium": 2.70e-3,
    "fr4": 1.85e-3,
    "petg": 1.27e-3,
    "steel": 7.85e-3,
    "tpu": 1.20e-3,
    "rubber": 1.10e-3,
}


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
