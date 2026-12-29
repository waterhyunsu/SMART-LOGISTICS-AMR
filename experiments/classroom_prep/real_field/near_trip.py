"""Read-only review of a parked AMCL record and a 75 cm out-and-back.

No localization, goal, approval or motor publisher. Never substitute a historical
pose for today's HOME. Keep the map, pose and provisional goals on the field PC.
"""
import argparse
import json
import math
from pathlib import Path

from experiments.imu_drift.travel_bias import TravelBias

from .budget_bench import LegBudget, estimate, _number
from .stationary_amcl import raster, convergence, _triple


def turn_at_target(pose):
    """Alternative for A/D review only. The return always ends at the original yaw."""
    x, y, yaw = _triple(pose)
    return x, y, math.remainder(yaw + math.pi, math.tau)


def budget(origin, target, fit_age_s):
    """Idealized straight + rotations, ignoring acceleration and navigation delays."""
    x, y, yaw = _triple(origin)
    gx, gy, heading = _triple(target)
    distance = math.hypot(gx-x, gy-y)
    if (not math.isclose(distance, .75, abs_tol=1e-9, rel_tol=0.)
            or not _number(fit_age_s) or fit_age_s < 0):
        raise ValueError('expected a 75 cm leg and nonnegative fit age')
    bearing = math.atan2(gy-y, gx-x)
    rotation = sum(abs(math.remainder(a-bearing, math.tau)) for a in (yaw, heading))
    allowance = LegBudget('preview', 'preview', 'preview', distance, *estimate(distance), 0.)
    # Same nominal start and release as the 50 ms fixed-clock worker exercise.
    # The 90 s IMU age starts after fitting. Nothing renews it between samples.
    elapsed = .4 + distance/.03 + rotation/.10 + .3
    headroom = TravelBias.MAX_TRIAL_NS/1e9 - fit_age_s - elapsed
    return dict(turn_rad=rotation, nominal_s=elapsed, imu_margin_s=headroom,
                within_nominal_limits=(headroom > 0 and
                                       allowance.fits(distance, rotation, elapsed, 0.)))


def review(map_yaml, record, radius_m, fit_age_s=0.):
    """Map and time diagnostics only. No route is returned or persisted."""
    from amr_navigation.near_goal import Grid, plan

    if (record.get('motion_authorized') is not False or not _number(radius_m)
            or radius_m <= 0 or record['hashes'] != raster(map_yaml)[0]):
        raise ValueError('expected matching stationary data and a positive body radius')
    poses = record['poses']
    quality = convergence(record['seed'], poses)
    home = _triple(poses[-1]['pose'])
    points, corridor = plan(Grid(map_yaml), *home, radius=radius_m)
    if record['hashes'] != raster(map_yaml)[0]:
        raise ValueError('map changed while evaluating the corridor')
    forward = tuple(points['F75'][key] for key in ('x', 'y', 'yaw'))
    issues = list(quality['problems'])
    if record['diagnostics']['time_ready'] is not True:
        issues.append('timing')
    if corridor['problems']:
        issues.append('static_corridor')
    options = {}
    for name, target in (('same_heading', forward), ('face_home', turn_at_target(forward))):
        options[name] = dict(out=budget(home, target, fit_age_s),
                             back=budget(target, home, fit_age_s))
    return dict(source='OFFLINE_REPLAY' if record.get('replay') or
                record.get('source') == 'OFFLINE_REPLAY' else 'ARCHIVE',
                motion_authorized=False, amcl=quality, issues=issues,
                corridor_margin_m=corridor['corridor_margin_m'], radius_m=radius_m,
                fit_age_per_leg_s=fit_age_s, alternatives=options)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('map_yaml', type=Path)
    parser.add_argument('record', type=Path, help='private localization.json')
    parser.add_argument('--radius-m', type=float, required=True)
    parser.add_argument('--fit-age-s', type=float, default=0.,
                        help='assumed time since a separate stationary fit per leg')
    args = parser.parse_args()
    result = review(args.map_yaml, json.loads(args.record.read_text()),
                    args.radius_m, args.fit_age_s)
    print(json.dumps(result, allow_nan=False, indent=2))


if __name__ == '__main__':
    main()
