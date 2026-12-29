"""Offline laser-ray overlap with hypothetical straight sweeps. No driving interface."""
import argparse
from collections import Counter
from dataclasses import asdict, dataclass
import json
from math import atan2, copysign, cos, degrees, hypot, isfinite, radians, sin, sqrt
from pathlib import Path

from .field import NEAR_M
from .occlusion import wrap
from .recurring import _POST_BANDS_1228, post_label_mm_1228
from .reobserve import _record
from .stationary_posts import _read


def _max_dot(x, y, angle, half):
    """Largest dot product with any unit direction in a wrapped sector."""
    gap = abs(wrap(degrees(atan2(y, x))-angle))
    return hypot(x, y)*cos(radians(max(0., gap-half)))


def _disk_exit(projection, offset, radius):
    """Positive (far) root of |origin + t*direction|² = radius²."""
    return sqrt(max(0., projection**2+radius**2-offset**2))-projection


@dataclass(frozen=True)
class Capsule:
    """All lengths in metres. +x is forward and +y is left in the initial body frame."""
    length_m: float = .75
    radius_m: float = .22
    offset_m: tuple[float, float] = (-.064, 0.)
    position_error_m: float = .02
    yaw_error_deg: float = .5

    def __post_init__(self):
        if not isinstance(self.offset_m, (tuple, list)) or len(self.offset_m) != 2:
            raise ValueError('expected laser x, y in the initial body frame')
        values = (self.length_m, self.radius_m, *self.offset_m,
                  self.position_error_m, self.yaw_error_deg)
        if (not all(type(v) in (int, float) and isfinite(v) for v in values)
                or self.length_m <= 0 or self.position_error_m < 0
                or not 0 <= self.yaw_error_deg < 180
                or hypot(*self.offset_m)+self.position_error_m >= self.radius_m):
            raise ValueError('expected a finite positive sweep with the laser inside the disk')

    def _exit(self, sign, u, v, start):
        """Exact nominal exit and its outward unit normal, including the two end caps."""
        x, y = self.offset_m
        length, r = self.length_m, self.radius_m
        if sign*(x+start*u) <= 1e-15:
            return start, (x+start*u)/r, (y+start*v)/r
        if v:
            side = (copysign(r, v)-y)/v
            if 0 <= sign*(x+side*u) <= length:
                return side, 0., copysign(1., v)
        x -= sign*length
        end = _disk_exit(x*u+y*v, hypot(x, y), r)
        return end, (x+end*u)/r, (y+end*v)/r

    def _new(self, sign, angle, half, start, first):
        """Bound the newly swept part for the full sector, including the shifted origin."""
        end, nx, ny = self._exit(sign, cos(radians(angle)), sin(radians(angle)), start)
        x, y = self.offset_m
        r, length, err = self.radius_m, self.length_m, self.position_error_m
        # Every point in the capsule obeys n·p <= R + max(0, n·displacement).
        # Its nominal tangent plane bounds displaced rays too. If a ray is parallel
        # to that plane, use the global bound (triangle inequality) instead.
        last = length+r+hypot(x, y)+err
        minimum = -_max_dot(-nx, -ny, angle, half)
        if minimum > 0:
            support = r+max(0., sign*length*nx)
            last = min(last, (support-nx*x-ny*y+err)/minimum)
        # A point in the swept capsule outside the current disk must lie on
        # the moving side of the plane through the initial centre.
        speed = _max_dot(sign, 0., angle, half)
        possible = (sign*x+err+speed*(last if speed >= 0 else first) >= -1e-12
                    and last >= first)
        return dict(new_m=[start, end] if end > start else None,
                    possible_new_m=[first, last] if possible else None,
                    new_near_m=[first, min(last, .30)] if possible and first <= .30 else None,
                    new_far_m=[max(first, .30), last] if possible and last > .30 else None)

    def at(self, angle):
        """Central ray and conservative radial intervals covering an entire 1° bin."""
        if type(angle) not in (int, float) or not isfinite(angle):
            raise ValueError('expected a finite bearing')
        x, y = self.offset_m
        norm = hypot(x, y)
        r, err, half = self.radius_m, self.position_error_m, .5+self.yaw_error_deg
        start = _disk_exit(x*cos(radians(angle))+y*sin(radians(angle)), norm, r)
        # Translation by at most err places the exit between the exits of
        # concentric disks of radii R-err and R+err from the nominal origin.
        first = _disk_exit(_max_dot(x, y, angle, half), norm, r-err)
        last = _disk_exit(-_max_dot(-x, -y, angle, half), norm, r+err)
        return dict(current_exit_m=start, current_exit_bounds_m=[first, last],
                    forward=self._new(1, angle, half, start, first),
                    reverse=self._new(-1, angle, half, start, first))

    def pivot_gap(self, angle, side, yaw_limit_deg):
        """Nominal ray interval that remains too close for the direct-view test.

        Rotating about the current base centre moves the laser by at most
        a chord. Even the most favourable range increase cannot exceed that
        chord. A missing interval here never implies the rest is observable.
        """
        if (side not in ('forward', 'reverse') or type(yaw_limit_deg) not in (int, float)
                or not 0 <= yaw_limit_deg <= 180):
            raise ValueError('invalid sweep direction or yaw limit')
        segment = self.at(angle)[side]['new_m']
        if segment is None:
            return None
        shift = 2*hypot(*self.offset_m)*sin(radians(yaw_limit_deg/2))
        last = min(NEAR_M-shift, segment[1])
        return [segment[0], last] if last > segment[0] else None

    def near_locations(self, rows):
        """Keep every close echo, including candidates and sub-minimum returns."""
        counts = dict(current=0, forward=0, reverse=0, outside=0)
        candidates = counts.copy()
        inner = dict(forward=0, reverse=0)
        groups = Counter()
        # Enclose each point for all assumed translations and angular errors.
        chord = 2*sin(radians(min(180., self.yaw_error_deg+.5)/2))
        for row in rows:
            scan, _ = _read(row)
            for i, distance in enumerate(scan.ranges):
                if not 0 < distance <= NEAR_M:
                    continue
                bearing = wrap(scan.angle(i))
                x = self.offset_m[0]+distance*cos(radians(bearing))
                y = self.offset_m[1]+distance*sin(radians(bearing))
                angle, mm = round(bearing), round(1000*distance)
                if angle == 180:
                    angle = -180
                initial = hypot(x, y)
                swept = hypot(max(0., abs(x)-self.length_m), y)
                if initial <= self.radius_m:
                    region = 'current'
                elif swept <= self.radius_m:
                    region = 'forward' if x > 0 else 'reverse'
                    margin = self.position_error_m+distance*chord
                    if swept+margin <= self.radius_m < initial-margin:
                        inner[region] += 1
                        groups[region, angle, mm] += 1
                else:
                    region = 'outside'
                counts[region] += 1
                if post_label_mm_1228(angle, mm):
                    candidates[region] += 1
        return counts, candidates, inner, groups


def report(capture, *, length_m=.75, radius_m=.22, offset_m=(-.064, 0.),
           position_error_m=.02, yaw_error_deg=.5, details=False):
    """Use one independently verified stationary recording. Never infer clearance."""
    model = Capsule(length_m, radius_m, offset_m, position_error_m, yaw_error_deg)
    base, ready = _record(capture)
    bands = {a: name for name, lo, hi, _, _ in _POST_BANDS_1228 for a in range(lo, hi+1)}
    weak, short, near = [], [], []
    bearings = {}
    sides = {s: dict(new_near_deg=[], new_far_deg=[], nominal_pivot_gap_deg=[])
             for s in ('forward', 'reverse')}
    for key, cell in base['bearings'].items():
        a = int(key)
        ray = model.at(a)
        if not cell['recurring_direct'] or 5*cell['direct_only'] < 4*cell['sampled']:
            weak.append(a)
        if cell.get('near'):
            near.append(a)
        distance = cell['closest_direct_m']
        if distance is not None and any(
                ray[s]['possible_new_m'] and distance <= ray[s]['possible_new_m'][1]
                for s in sides):
            short.append(a)
        if a not in bands and a not in weak and a not in short and a not in near:
            continue
        for s, values in sides.items():
            gap = model.pivot_gap(a, s, 30)
            if gap:
                values['nominal_pivot_gap_deg'].append(a)
            if details:
                ray[s]['nominal_pivot_gap_m'] = gap
            if ray[s]['new_near_m']:
                values['new_near_deg'].append(a)
            if ray[s]['new_far_m']:
                values['new_far_deg'].append(a)
        if details:
            bearings[key] = dict(**cell, post_band=bands.get(a), **ray)
    locations, candidates, inner, groups = model.near_locations(capture['scans'])
    if (sum(locations.values()) != base['raw_near']
            or sum(candidates.values()) != base['candidate_points']):
        raise ValueError('close return count mismatch')
    result = dict(model=asdict(model), pivot_limit_deg=30, frames=base['frames'], timing_ready=ready,
                  source=capture.get('source', 'unspecified'), replay=capture.get('replay'),
                  real_evidence=False, motion_authorized=False, clearance='unknown', behind='unknown',
                  no_direct_deg=base['no_direct_deg'], post_band_deg=sorted(bands),
                  weak_deg=weak, near_deg=near, short_direct_deg=short,
                  raw_near=base['raw_near'], candidate_points=base['candidate_points'],
                  other_near_points=base['other_near_points'], near_locations=locations,
                  candidate_locations=candidates, new_near_inner_points=inner, **sides)
    if details:
        result['bearings'] = bearings
        result['new_near_inner_groups'] = [
            dict(direction=s, bearing_deg=a, range_mm=mm,
                 candidate=post_label_mm_1228(a, mm), points=count)
            for (s, a, mm), count in sorted(groups.items())]
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture', type=Path)
    parser.add_argument('--length-m', type=float, default=.75)
    parser.add_argument('--radius-m', type=float, default=.22)
    parser.add_argument('--offset-m', type=float, nargs=2, default=(-.064, 0.), metavar=('X', 'Y'))
    parser.add_argument('--position-error-m', type=float, default=.02)
    parser.add_argument('--yaw-error-deg', type=float, default=.5)
    parser.add_argument('--details', action='store_true')
    options = vars(parser.parse_args())
    data = json.loads(options.pop('capture').read_text())
    print(json.dumps(report(data, **options), allow_nan=False))
