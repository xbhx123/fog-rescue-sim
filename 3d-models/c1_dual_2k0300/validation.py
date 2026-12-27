"""OCC fit checks plus conservative moving bounds in vehicle coordinates."""

import itertools
import json
import math

from build_r1 import C, L, P, world


def bounds(s):
    b = s.BoundBox
    return (b.XMin, b.YMin, b.ZMin, b.XMax, b.YMax, b.ZMax)


def union(bb):
    return tuple((min if i < 3 else max)(values) for i, values in enumerate(zip(*bb)))


def overlap(a, b):
    return all(min(a[i + 3], b[i + 3]) - max(a[i], b[i]) > 1e-6 for i in range(3))


def size(b):
    return [round(b[i + 3] - b[i], 3) for i in range(3)]


def check(car):
    err = []
    d = car.doc
    code = d.Assembly.solve()
    d.recompute()
    report = {
        "solver": code,
        "joints": len(d.Joints.Group),
        "bodies": sum(o.TypeId == "App::Part" for o in d.Objects),
    }
    if code != 0 or report["joints"] != 16 or report["bodies"] != 12:
        err.append("C1 assembly")
    base = {k: world(o) for k, o in car.stock.items()}
    new = {k: world(o) for k, o in car.parts.items()}
    zones = {k: world(o) for k, o in car.zones.items()}
    vehicle = {**base, **new}
    bb = {k: bounds(s) for k, s in {**vehicle, **zones}.items()}
    for k, s in {**vehicle, **zones}.items():
        if s.isNull() or not s.isValid() or s.Volume <= 0:
            err.append(f"invalid {k}")
    report.update(features=len(vehicle), added=len(new), clearance_objects=len(zones))
    count = 0

    def test(k, a, j, b):
        nonlocal count
        count += 1
        v = a.common(b).Volume
        if abs(v) > 1.0e-4:
            err.append(f"{k} / {j}: {v:.5f} mm^3")

    for k, j in itertools.combinations(vehicle, 2):
        if (
            k in new or j in new or {k, j} == {"ServoTower", "SteeringServo"}
        ) and overlap(bb[k], bb[j]):
            test(k, vehicle[k], j, vehicle[j])
    for k, j in itertools.product(zones, vehicle):
        if overlap(bb[k], bb[j]):
            test(k, zones[k], j, vehicle[j])
    report["static_boolean_pairs"] = count
    (L.CACHE / "static.json").write_text(json.dumps(err, indent=2))

    # Same poses as the original control macro. Left/right mechanisms are
    # independent; taking each side at all three heave values covers mixed bumps.
    straight = union([bb[k] for k in vehicle])
    ext = straight
    residual = 0
    sampled = 0
    moving_pairs = 0
    targets = {**new, **zones}
    for i in range(-20, 21):
        for dz in (-4.5, 0, 4.5):
            st = P.solve_steering_with_bump(i / 20, dz, dz)
            sampled += 1
            residual = max(residual, st["max_residual_mm"])
            for body, pose in st["poses"].items():
                pl = C.make_placement(pose)
                for obj in d.getObject(body).Group:
                    if obj.TypeId != "Part::Feature":
                        continue
                    sh = obj.Shape.copy()
                    sh.Placement = pl.multiply(obj.Placement)
                    b = bounds(sh)
                    ext = union([ext, b])
                    for k, t in targets.items():
                        if overlap(b, bb[k]):
                            moving_pairs += 1
                            test(f"{body} u={i / 20} dz={dz}", sh, k, t)
    # Bump samples move a wheel relative to the chassis; z=0 remains the nominal
    # road. Also check a uniform upward displacement of the whole sprung mass.
    rules = json.loads((L.HERE.parents[1] / "scenes/constraints.json").read_text())[
        "vehicle"
    ]
    side = 1000 * rules["max_footprint_side_m"]["value"]
    height = 1000 * rules["max_total_height_m"]["value"]
    mark = 1000 * rules["max_marker_board_height_m"]["value"]
    report.update(
        straight_mm=size(straight),
        sweep_xy_mm=size(ext)[:2],
        sweep_xyz_bounds_mm=[round(x, 4) for x in ext],
        nominal_top_mm=round(straight[5], 3),
        marker_top_mm=round(bb["IRWindows"][5], 3),
        projected_limit_mm=side,
        height_limit_mm=height,
        marker_limit_mm=mark,
        steering_bump_samples=sampled,
        moving_boolean_pairs=moving_pairs,
        max_rod_closure_mm=residual,
        uniform_lift_4p5_top_mm=round(ext[5] + 4.5, 3),
    )
    if (
        max(size(ext)[:2]) > side
        or ext[5] + 4.5 > height
        or bb["IRWindows"][5] + 4.5 > mark
        or residual > 1e-6
    ):
        err.append("envelope or steering constraint")
    length = L.PUPIL - L.GLASS
    report["optics"] = {
        "nominal_distance_mm": length,
        "min_hv_deg": [
            round(math.degrees(2 * math.atan(v / (2 * length))), 2) for v in L.ACTIVE
        ],
    }
    report["errors"] = err
    return report
