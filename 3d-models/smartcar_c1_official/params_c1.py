"""Official BoshiweiLong C1 smart-car model parameters (mm, radians).

Official published data (20th National Smart Car Competition car-platform page,
22nd competition hardware list, Boshi accessory list):
  - overall size  L x W x H = 280 x 180 x 80 mm
  - wheelbase 200 mm, track 155 mm
  - tire diameter 64 mm, width 27 mm
  - 2 x RS-380 brushed motors (7.2 V, 15000 rpm no-load, 27 W max)
  - steering servo S-U400 (40 x 20 x 38.1 mm, 7.9 kg.cm @7.4 V, default excluded)
  - one-piece injection-moulded black plastic chassis
  - double-wishbone + kingpin coil-spring front suspension
  - open rear twin-motor pod with split half-axles and external spur/pinion gears

Dimensions marked [photo] are measured/calibrated from the official Boshi C1
overhead top view, front head-on view, 3/4 views, and parts-kit sheets.
"""
from __future__ import annotations
import math

# ----------------------------------------------------------------------------
# official vehicle layout
# ----------------------------------------------------------------------------
WHEELBASE = 200.0
X_FRONT = 100.0
X_REAR = -100.0
TRACK = 155.0
HALF_TRACK = TRACK / 2.0            # 77.5
WHEEL_RADIUS = 32.0                 # tyre OD 64 mm
WHEEL_WIDTH = 27.0
TIRE_INNER_RADIUS = 21.0
RIM_OUTER_RADIUS = 23.0
WHEEL_Z = 32.0

# ----------------------------------------------------------------------------
# chassis pan  [photo top view: flat 4 mm moulded pan, NO raised rim]
# ----------------------------------------------------------------------------
PLATE_Z0, PLATE_Z1 = 9.0, 13.0      # 4 mm flat pan, 9 mm ground clearance

# +Y half outline, front -> rear.
# Curved apron/waist section is separated from crisp rear motor pod floor.
CHASSIS_CURVED_HALF = [
    (131.0, 0.0), (132.0, 14.0), (137.0, 21.0), (144.0, 27.0),
    (146.5, 34.0), (145.5, 42.0), (140.0, 47.0), (132.0, 46.5),
    (122.0, 44.5), (94.0, 44.5), (80.0, 45.0), (68.0, 47.0),
    (56.0, 51.5), (44.0, 57.5), (32.0, 62.5), (20.0, 65.5),
    (8.0, 67.0), (0.0, 67.6), (-24.0, 67.8), (-38.0, 67.5),
    (-42.0, 67.5),
]
# Rear side tab + crisp motor pod perimeter (keep corners sharp)
CHASSIS_REAR_HALF = [
    (-45.0, 70.5), (-49.0, 70.5), (-51.5, 65.5), (-56.0, 62.5),
    (-61.0, 59.5), (-63.0, 50.0), (-122.0, 50.0), (-122.0, 0.0),
]
CHASSIS_HALF_OUTLINE = CHASSIS_CURVED_HALF + CHASSIS_REAR_HALF

# 4 x M3 holes on integral twin-eared front apron  [photo]
FRONT_APRON_HOLES = [
    (138.5, 36.8, 1.6), (138.5, -36.8, 1.6),
    (134.0, 27.8, 1.6), (134.0, -27.8, 1.6),
]
# 2 columns x 6 rows of M3 holes on the centreline  [photo]
CENTER_HOLES_X = [72.0, 62.0, 52.0, 42.0, 32.0, 22.0]
CENTER_HOLES_Y = 8.8
CENTER_HOLE_R = 1.6
# 4 groups x 3 rows of transverse slots (2 sides x 2 groups)  [photo]
SLOT_ROWS_X = [13.5, 5.5, -2.5, -28.5, -36.5, -44.5]
SLOT_CENTER_Y = 35.0
SLOT_LENGTH = 21.5
SLOT_WIDTH = 3.0
# small M3 holes near the side edges  [photo]
SIDE_HOLES = [
    (26.0, 53.5), (14.0, 53.5), (20.0, 57.5),
    (-41.5, 53.5), (-53.5, 53.5),
]
SIDE_HOLE_R = 1.55
# rear pod floor cutout slot ahead of rear bumper crossbar
REAR_FLOOR_SLOT = (-117.0, -111.0, -42.0, 42.0)

# ----------------------------------------------------------------------------
# front bulkhead, vertical S-U400 servo tower & suspension  [photo]
# ----------------------------------------------------------------------------
SERVO_TOWER_X0, SERVO_TOWER_X1 = 120.5, 137.5
SERVO_TOWER_HALF_Y = 13.8
SERVO_TOWER_Z1 = 78.5               # explains official ~80 mm vehicle height
SERVO_WIN_HALF_Y = 10.3
SERVO_WIN_Z0, SERVO_WIN_Z1 = 21.5, 62.5
SERVO_MOUNT_Z = (17.5, 66.5)
SERVO_MOUNT_Y = 5.0
SERVO_BASE_X0, SERVO_BASE_X1 = 114.5, 137.5

# S-U400 servo mounted vertically inside ServoTower, spline facing -X
SERVO_SIZE = (38.1, 20.0, 40.0)     # (X depth, Y width, Z height)
SERVO_FLANGE_X = 120.5
Z_SERVO_SHAFT = 51.8
X_HORN = 103.5                      # ball-stud plane behind vertical pendulum horn
HORN_THICK = 2.2
HORN_X_MID = 105.3                  # horn body occupies X = 104.2..106.4
HORN_R = 26.8                       # spline-to-bottom-ball vertical drop -> Z = 25.0 at phi=0
SAVER_DY = 8.0                      # twin ball-stud half spacing in Y

# Inner suspension bulkheads & longitudinal hinge pins
BULKHEAD_Y = 42.0
UPPER_PIN_Z = 40.5
UPPER_PIN_X0, UPPER_PIN_X1 = 103.0, 136.0
LOWER_PIN_Z = 20.5
LOWER_PIN_X0, LOWER_PIN_X1 = 104.0, 128.0
CASTER_CLIP_X = (108.5, 130.5)
CASTER_CLIP_OD = 6.2
CASTER_CLIP_W = 2.5

# Upper & lower wishbone geometry
UPPER_SLEEVE_X0, UPPER_SLEEVE_X1 = 109.8, 129.2
UPPER_ARM_TIP_X, UPPER_ARM_TIP_Y = 102.0, 55.0
LOWER_SLEEVE_X0, LOWER_SLEEVE_X1 = 106.5, 125.5

# Vertical kingpins INSIDE the front wheel rims
X_KINGPIN = 100.0
Y_KINGPIN = 63.5
Z_KP_BOTTOM = 16.0
Z_KP_TOP = 45.0
Z_UPPER_BALL = 42.0
Z_LOWER_EYE = 20.5
Z_TIE = 25.0                        # ABOVE the chassis pan!
KINGPIN_R = 1.5
SPRING_Z0, SPRING_Z1 = 22.8, 27.3
SPRING_MEAN_R = 2.65
SPRING_WIRE_R = 0.35
SPRING_TURNS = 4.5

# Front wheel centre relative to vertical kingpin
WHEEL_FRONT_DX = X_FRONT - X_KINGPIN            # 0.0 mm (zero mechanical trail)
WHEEL_FRONT_DY = HALF_TRACK - Y_KINGPIN         # 14.0 mm (authentic scrub radius)
SCRUB_RADIUS = WHEEL_FRONT_DY
MECH_TRAIL = -WHEEL_FRONT_DX

# Optimized 3D Ackermann steering linkage (inner 28.00 deg, RMS error 0.107 deg)
ARM_X = 11.00                       # steering-arm rearward offset from kingpin
ARM_Y = 7.164                       # steering-arm inward offset from kingpin
PHI_MAX = math.radians(11.435)      # vertical pendulum horn roll at full lock
TIE_ROD_LEN = math.sqrt(
    ((X_KINGPIN - ARM_X) - X_HORN) ** 2
    + ((Y_KINGPIN - ARM_Y) - SAVER_DY) ** 2
    + (Z_TIE - (Z_SERVO_SHAFT - HORN_R)) ** 2
)                                   # 50.464 mm
TIE_ROD_R = 1.5
TIE_BALL_R = 2.3
MAX_INNER_DEG = 28.00

# ----------------------------------------------------------------------------
# rear twin-motor drive pod  [photo + kit_wheels_gears]
# ----------------------------------------------------------------------------
MOTOR_RADIUS = 13.85                # RS-380 can OD ~27.7 mm
MOTOR_LEN = 38.0                    # RS-380 body length ~38 mm
MOTOR_Y_IN = 5.0                    # inner endbell near centerline
MOTOR_Y_OUT = 43.0                  # outer mounting face inside pod side plate
MOTOR_Z = 28.5
MOTOR_SHAFT_R = 1.15
MOTOR_SHAFT_END = 61.5

GEAR_MODULE = 0.60
PINION_TEETH = 14
SPUR_TEETH = 64
PINION_R = GEAR_MODULE * PINION_TEETH / 2.0     # 4.20 mm pitch radius
SPUR_R = GEAR_MODULE * SPUR_TEETH / 2.0         # 19.20 mm pitch radius
GEAR_CENTER_DIST = PINION_R + SPUR_R            # 23.40 mm exact
MOTOR_CENTER_X = X_REAR + math.sqrt(
    GEAR_CENTER_DIST ** 2 - (WHEEL_Z - MOTOR_Z) ** 2
)                                               # -76.863 mm
GEAR_PHASE_ANGLE_DEG = math.degrees(
    math.atan2(WHEEL_Z - MOTOR_Z, X_REAR - MOTOR_CENTER_X)
)                                               # line from motor to axle

POD_X0, POD_X1 = -122.0, -62.0
POD_SIDE_Y0, POD_SIDE_Y1 = 45.0, 50.0
INNER_BEARING_Y0, INNER_BEARING_Y1 = 18.0, 24.0
REAR_AXLE_R = 5.0                   # Ø10 mm split half-axle main body
BEARING_OD = 19.0                   # 6800ZZ
BEARING_ID = 10.0
BEARING_W = 5.0
BEARING_Y = (20.5, 47.5)

SPUR_Y = 58.75                      # gear centre plane (|Y|)
GEAR_WIDTH = 4.5                    # spur tooth width: 56.5..61.0
PINION_COLLAR_Y0, PINION_COLLAR_Y1 = 51.0, 55.5
PINION_GEAR_Y0, PINION_GEAR_Y1 = 55.5, 61.5
SPUR_HUB_Y0, SPUR_HUB_Y1 = 51.5, 56.5

# detailed tyres / rims
RIM_WIDTH = 24.0
RIM_SPOKES = 5
TIRE_GROOVE_DEPTH = 1.5

# ----------------------------------------------------------------------------
# exact 3D steering kinematics (vertical pendulum servo horn rotating about X)
# ----------------------------------------------------------------------------
def horn_ball_world(side: int, phi: float):
    """3D position of servo-horn ball stud for rotation phi about +X axis.

    Local vector from horn pivot (X_HORN, 0, Z_SERVO_SHAFT) is
    (0, side*SAVER_DY, -HORN_R).
    """
    c, s = math.cos(phi), math.sin(phi)
    py = (side * SAVER_DY) * c + HORN_R * s
    pz = Z_SERVO_SHAFT + (side * SAVER_DY) * s - HORN_R * c
    return (X_HORN, py, pz)


def arm_ball_world(side: int, theta: float, dz: float = 0.0):
    """3D position of steering-knuckle ball stud for kingpin yaw theta (+Z) and bump dz."""
    ct, st = math.cos(theta), math.sin(theta)
    vx, vy = -ARM_X, -side * ARM_Y
    bx = X_KINGPIN + vx * ct - vy * st
    by = side * Y_KINGPIN + vx * st + vy * ct
    return (bx, by, Z_TIE + dz)


def _tie_residual(side: int, theta: float, phi: float, dz: float = 0.0) -> float:
    px, py, pz = horn_ball_world(side, phi)
    bx, by, bz = arm_ball_world(side, theta, dz)
    return math.sqrt((bx - px) ** 2 + (by - py) ** 2 + (bz - pz) ** 2) - TIE_ROD_LEN


def _solve_theta(side: int, phi: float, dz: float = 0.0) -> float:
    """Continuation from (phi=0, dz=0) along the physical branch (Newton)."""
    theta = 0.0
    h = 1e-5
    steps = 10
    for k in range(1, steps + 1):
        p = phi * k / steps
        dzz = dz * k / steps
        for _ in range(15):
            f = _tie_residual(side, theta, p, dzz)
            if abs(f) < 1e-10:
                break
            d = (_tie_residual(side, theta + h, p, dzz) - f) / h
            if abs(d) < 1e-7:
                raise ValueError(f"linkage singular (side={side}, phi={p}, dz={dzz})")
            step = max(-0.08, min(0.08, -f / d))
            theta += step
        else:
            if abs(_tie_residual(side, theta, p, dzz)) > 1e-6:
                raise ValueError(f"linkage did not converge (side={side}, phi={p}, dz={dzz})")
    return theta


def solve_steering_with_bump(u: float, dz_l: float = 0.0, dz_r: float = 0.0) -> dict:
    """Solve exact 3D steering + kingpin coil-spring bump/rebound kinematics.

    Returns state metrics and world poses for the native App::Part bodies:
    ServoHornBody, TieRod_L/R_Body, Knuckle_L/R_Body, FrontWheel_L/R_Body.
    """
    u = max(-1.0, min(1.0, float(u)))
    dz_l = max(-4.5, min(4.5, float(dz_l)))
    dz_r = max(-4.5, min(4.5, float(dz_r)))
    phi = -u * PHI_MAX
    th_l = _solve_theta(+1, phi, dz_l)
    th_r = _solve_theta(-1, phi, dz_r)
    if u >= 0:
        inner, outer, inner_side = th_l, th_r, "L"
    else:
        inner, outer, inner_side = -th_r, -th_l, "R"
    R = None
    if abs(inner) > 1e-9:
        R = HALF_TRACK + WHEELBASE / math.tan(abs(inner))
    res_l = abs(_tie_residual(+1, th_l, phi, dz_l))
    res_r = abs(_tie_residual(-1, th_r, phi, dz_r))
    poses = {
        "ServoHornBody": ("roll_x", HORN_X_MID, 0.0, Z_SERVO_SHAFT, phi),
    }
    for side, tag, th, dz in ((+1, "L", th_l, dz_l), (-1, "R", th_r, dz_r)):
        p0 = horn_ball_world(side, phi)
        p1 = arm_ball_world(side, th, dz)
        poses[f"TieRod_{tag}_Body"] = ("rod_3d", p0, p1)
        poses[f"Knuckle_{tag}_Body"] = ("yaw_z", X_KINGPIN, side * Y_KINGPIN, dz, th)
        wx, wy, wz = front_wheel_center(side, th)
        poses[f"FrontWheel_{tag}_Body"] = ("yaw_z", wx, wy, wz + dz, th)
    return {
        "u": u,
        "dz_l": dz_l,
        "dz_r": dz_r,
        "phi": phi,
        "phi_deg": math.degrees(phi),
        "theta_l": th_l,
        "theta_r": th_r,
        "inner": inner,
        "outer": outer,
        "inner_side": inner_side,
        "ideal_outer": ackermann_target_outer(inner),
        "outer_error": outer - ackermann_target_outer(inner),
        "turn_radius": R,
        "max_residual_mm": max(res_l, res_r),
        "poses": poses,
    }


def ackermann_target_outer(theta_inner: float) -> float:
    if abs(theta_inner) < 1e-12:
        return 0.0
    ai = abs(theta_inner)
    ao = math.atan(1.0 / (1.0 / math.tan(ai) + (2.0 * Y_KINGPIN) / WHEELBASE))
    return math.copysign(ao, theta_inner)


def steering_state(u: float) -> dict:
    """u > 0 turns LEFT (CCW, positive yaw).
    Because the steering arm points rearward (-ARM_X), turning left requires
    the bottom of the pendulum servo horn to swing toward -Y (phi < 0).
    """
    u = max(-1.0, min(1.0, float(u)))
    phi = -u * PHI_MAX
    th_l = _solve_theta(+1, phi)
    th_r = _solve_theta(-1, phi)
    if u >= 0:
        inner, outer, inner_side = th_l, th_r, "L"
    else:
        inner, outer, inner_side = -th_r, -th_l, "R"
    R = None
    if abs(inner) > 1e-9:
        R = HALF_TRACK + WHEELBASE / math.tan(abs(inner))
    res_l = abs(_tie_residual(+1, th_l, phi))
    res_r = abs(_tie_residual(-1, th_r, phi))
    return {
        "u": u,
        "phi": phi,
        "phi_deg": math.degrees(phi),
        "theta_l": th_l,
        "theta_r": th_r,
        "inner": inner,
        "outer": outer,
        "inner_side": inner_side,
        "ideal_outer": ackermann_target_outer(inner),
        "outer_error": outer - ackermann_target_outer(inner),
        "turn_radius": R,
        "max_residual_mm": max(res_l, res_r),
    }


def _rot2(x: float, y: float, th: float):
    c, s = math.cos(th), math.sin(th)
    return x * c - y * s, x * s + y * c


def front_wheel_center(side: int, theta: float):
    rx, ry = _rot2(WHEEL_FRONT_DX, side * WHEEL_FRONT_DY, theta)
    return X_KINGPIN + rx, side * Y_KINGPIN + ry, WHEEL_Z


def placements_for_state(u: float) -> dict:
    """Full 3D poses for all pieces that move with steering.

    - ServoHorn / ServoHornBalls: ("roll_x", x, y, z, phi_rad)
    - TieRod_L/R / TieRodEnds_L/R: ("rod_3d", p_start, p_end)
    - Knuckle/Wheel parts: ("yaw_z", x, y, z, yaw_rad)
    """
    st = steering_state(u)
    phi, th_l, th_r = st["phi"], st["theta_l"], st["theta_r"]
    poses = {
        "ServoHorn": ("roll_x", HORN_X_MID, 0.0, Z_SERVO_SHAFT, phi),
        "ServoHornBalls": ("roll_x", X_HORN, 0.0, Z_SERVO_SHAFT, phi),
    }
    for side, tag, th in ((+1, "L", th_l), (-1, "R", th_r)):
        p0 = horn_ball_world(side, phi)
        p1 = arm_ball_world(side, th)
        poses[f"TieRod_{tag}"] = ("rod_3d", p0, p1)
        poses[f"TieRodEnds_{tag}"] = ("rod_3d", p0, p1)
        poses[f"Knuckle_{tag}"] = ("yaw_z", X_KINGPIN, side * Y_KINGPIN, 0.0, th)
        poses[f"KnuckleBall_{tag}"] = ("yaw_z", X_KINGPIN, side * Y_KINGPIN, 0.0, th)
        poses[f"FrontStubAxle_{tag}"] = ("yaw_z", X_KINGPIN, side * Y_KINGPIN, 0.0, th)
        wx, wy, wz = front_wheel_center(side, th)
        yaw_wheel = th if side > 0 else th + math.pi
        poses[f"Tire_F{tag}"] = ("yaw_z", wx, wy, wz, yaw_wheel)
        poses[f"Rim_F{tag}"] = ("yaw_z", wx, wy, wz, yaw_wheel)
        poses[f"WheelNut_F{tag}"] = ("yaw_z", wx, wy, wz, yaw_wheel)
    return poses


def static_placements() -> dict:
    out = {}
    for side, tag in ((+1, "L"), (-1, "R")):
        yaw = 0.0 if side > 0 else math.pi
        out[f"Tire_R{tag}"] = ("yaw_z", X_REAR, side * HALF_TRACK, WHEEL_Z, yaw)
        out[f"Rim_R{tag}"] = ("yaw_z", X_REAR, side * HALF_TRACK, WHEEL_Z, yaw)
        out[f"WheelNut_R{tag}"] = ("yaw_z", X_REAR, side * HALF_TRACK, WHEEL_Z, yaw)
    return out


if __name__ == "__main__":
    us = [i / 20.0 for i in range(-20, 21)]
    states = [steering_state(u) for u in us]
    errs = [s["outer_error"] for s in states]
    rms = math.sqrt(sum(e * e for e in errs) / len(errs))
    max_res = max(s["max_residual_mm"] for s in states)
    print(f"TIE_ROD_LEN={TIE_ROD_LEN:.3f} mm  PHI_MAX={math.degrees(PHI_MAX):.3f} deg  "
          f"ARM=({ARM_X},{ARM_Y})  SAVER_DY={SAVER_DY}  HORN_R={HORN_R}")
    print(f"MOTOR_CENTER_X={MOTOR_CENTER_X:.3f} mm  GEAR_RATIO={SPUR_TEETH}:{PINION_TEETH}="
          f"{SPUR_TEETH/PINION_TEETH:.3f}  CENTER_DIST={GEAR_CENTER_DIST:.2f} mm")
    print(f"outer error RMS={math.degrees(rms):.3f} deg  max={math.degrees(max(abs(e) for e in errs)):.3f} deg  "
          f"max 3D residual={max_res:.2e} mm")
    for u in (-1, -0.5, 0, 0.5, 1):
        st = steering_state(u)
        R = st["turn_radius"]
        print(f"u={u:+.1f} phi={st['phi_deg']:+6.2f} thL={math.degrees(st['theta_l']):+6.2f} "
              f"thR={math.degrees(st['theta_r']):+6.2f} inner={math.degrees(st['inner']):5.2f} "
              f"outer={math.degrees(st['outer']):5.2f} ideal={math.degrees(st['ideal_outer']):5.2f} "
              f"err={math.degrees(st['outer_error']):+.3f} R={R if R is None else round(R, 1)}")
    assert max_res < 1e-6, f"residual too large: {max_res}"
    assert steering_state(1.0)["theta_l"] > steering_state(1.0)["theta_r"] > 0.0
    assert steering_state(-1.0)["theta_r"] < steering_state(-1.0)["theta_l"] < 0.0
    for bu, bzl, bzr in ((0.0, 4.0, -3.0), (1.0, 4.5, -4.5), (-1.0, -4.0, 4.0)):
        bs = solve_steering_with_bump(bu, bzl, bzr)
        print(f"bump test u={bu:+.1f} dz=({bzl:+.1f},{bzr:+.1f}) -> "
              f"thL={math.degrees(bs['theta_l']):+6.2f} thR={math.degrees(bs['theta_r']):+6.2f} "
              f"res={bs['max_residual_mm']:.2e} mm")
        assert bs["max_residual_mm"] < 1e-8
    print("ALL KINEMATICS CHECKS PASSED")
