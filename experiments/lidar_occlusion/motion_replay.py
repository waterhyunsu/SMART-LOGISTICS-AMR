"""Offline stationary_amcl capture replay. One session per file, no DDS."""
import argparse
from bisect import bisect_left
from collections import Counter
from dataclasses import replace
import json
from math import atan2, cos, degrees, hypot, nan, radians, sin
from pathlib import Path
from statistics import median
import struct
import subprocess

from .field import NEAR_M
from .motion_fusion import MotionFusion, Pose, ray_span_ns
from .occlusion import wrap
from .post_contrast import raw_near_runs
from .stationary_posts import _read
from .supports import review


def _receipt_lead_ns(row, span):
    stamp, received = row['stamp_ns'], row['received_ns']
    if any(type(value) is not int or value <= 0 for value in (stamp, received)):
        raise ValueError('invalid scan timing evidence')
    return max(0, stamp + span - received)


def scan_completion(rows):
    """Compare the declared last ray to receipt on the observing host.

    A positive lead can reflect clock offset or the driver's timestamp
    convention. This diagnostic never changes a header or grants coverage.
    """
    leads = []
    for row in rows:
        if 'time_increment' not in row or 'received_ns' not in row:
            continue
        span = ray_span_ns(len(row['ranges']), row['time_increment'])
        leads.append(_receipt_lead_ns(row, span))
    return dict(comparable=len(leads), unavailable=len(rows)-len(leads),
                last_after_receipt=sum(v > 0 for v in leads),
                max_lead_ms=max(leads)/1e6 if leads else None)


def angular_gaps(rows):
    """Raw scan geometry only. Endpoint returns never fill the unsampled arc."""
    widths = []
    forward = endpoints = 0
    for row in rows:
        scan, _ = _read(row)
        width = 360. - len(scan.ranges)*scan.step
        if scan.full_turn:
            continue
        widths.append(width)
        # Each end ray covers half a step towards the seam. Measure backwards
        # from the first cell's edge to zero, excluding both sampled edges.
        forward += 0 < (scan.start - scan.step/2) % 360 < width
        endpoints += all(scan.valid(r) and r < scan.maximum
                         for r in (scan.ranges[0], scan.ranges[-1]))
    return dict(frames=len(widths), includes_zero_frames=forward,
                valid_endpoint_frames=endpoints, max_deg=max(widths, default=None),
                median_deg=median(widths) if widths else None)


def _split(rows, audit, profile):
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import LaserScan

    data = bytearray()
    for row in rows:
        msg = LaserScan()
        msg.header.frame_id = row.get('frame_id', 'base_scan')
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(row['stamp_ns'], 10**9)
        for key in ('range_min', 'range_max', 'angle_min', 'angle_increment'):
            setattr(msg, key, float(row[key]))
        msg.ranges = [nan if r is None else float(r) for r in row['ranges']]
        msg.angle_max = row.get('angle_max', msg.angle_min+(len(msg.ranges)-1)*msg.angle_increment)
        msg.time_increment = float(row.get('time_increment', 0.))
        msg.scan_time = float(row.get('scan_time', 0.))
        packet = serialize_message(msg)
        data.extend(struct.pack('<I', len(packet)))
        data.extend(packet)
    out = subprocess.run([audit, '--split', profile], input=data, stdout=subprocess.PIPE,
                         check=True, timeout=30)
    return [json.loads(line) for line in out.stdout.splitlines()]


def _pair_layout(scan, indices):
    """Compare two close returns on the raw sweep, including a true 360° seam."""
    i, j = sorted(indices)
    n = len(scan.ranges)
    if scan.full_turn and j-i > n//2:
        i, j = j, i+n
    if j-i == 1:
        return 'adjacent'
    if j-i <= 3:  # Same maximum separation as the rear-pair diagnostic.
        middle = (scan.ranges[k % n] for k in range(i+1, j))
        if any(NEAR_M < r < scan.maximum and r >= scan.minimum for r in middle):
            return 'distant_between'
        return 'no_distant_between'
    return None


def _tie_patterns(scan, rear_pair, hits):
    """Stationary 30 Dec signatures only. An object can mimic either pair."""
    n = len(scan.ranges)
    full = scan.full_turn and 221 <= n <= 240
    if not full and not 1.5 <= scan.step <= 1.6:
        return

    def overlaps(index, low, high):
        # Recorded pre-binning bearings. A bin straddling a signature
        # can explain a residual, never clear that ray for driving.
        angle = wrap(scan.angle(index))
        return full and low-scan.step/2 <= angle <= high+scan.step/2

    if rear_pair:
        i, j = rear_pair
        second = round(scan.ranges[j]*1000)
        legacy = (119.5 <= wrap(scan.angle(i)) <= 121
                  and 122.25 <= wrap(scan.angle(j)) <= 124 and 193 <= second <= 195)
        wired = (overlaps(i, 121.1, 121.2) and overlaps(j, 123.8, 123.9)
                 and 192 <= second <= 194)
        if ((j-i) % n in (1, 2) and round(scan.ranges[i]*1000) == 164
                and (legacy or wired)):
            yield 'rear_left', i, j

    # The first ray must already fit the supplied C++ post profile.
    for i in hits:
        j = (i+1) % n
        if ((j == 0 and not scan.full_turn) or j in hits
                or not scan.valid(scan.ranges[i]) or not scan.valid(scan.ranges[j])):
            continue
        first, second = (round(scan.ranges[k]*1000) for k in (i, j))
        legacy = (-56.5 <= wrap(scan.angle(i)) <= -55.5
                  and -55 <= wrap(scan.angle(j)) <= -54 and second == 163)
        wired = (overlaps(i, -55.7, -55.3) and overlaps(j, -54.2, -53.5)
                 and second in (155, 156, 157, 163))
        if first in (158, 159) and (legacy or wired):
            yield 'front_right', i, j


def _tie_background(scan, i, j):
    """Both flanks and any intervening ray must show observed background."""
    n = len(scan.ranges)
    if j < i:
        j += n
    for k in range(i-1, j+2):
        if k in (i, j):
            continue
        if not scan.full_turn and not 0 <= k < n:
            return False
        depth = scan.ranges[k % n]
        if not (NEAR_M < depth < scan.maximum and depth >= scan.minimum):
            return False
    return True


def _residual_details(scan, stamp, remaining, rear_pair, patterns, centers):
    """Compare binned returns with surveyed centers without fitting a radius."""
    matches = {}
    if rear_pair:
        i, j = rear_pair
        matches[i] = ('rear_pair_first', centers[2:], i, j)
        matches[j] = ('rear_pair_second', centers[2:], i, j)
    for side, i, j in patterns:
        if side == 'front_right':
            matches[j] = ('front_right_neighbor', centers[:2], i, j)

    def neighbor(index):
        if not scan.full_turn and not 0 <= index < len(scan.ranges):
            return None
        depth = scan.ranges[index % len(scan.ranges)]
        if scan.valid(depth) and depth < scan.maximum:
            return round(depth * 1000, 3)
        return None

    for k in sorted(remaining):
        bearing = wrap(scan.angle(k))
        depth = scan.ranges[k] * 1000
        point = dict(stamp_ns=stamp, index=k, bearing_deg=bearing, range_mm=depth,
                     previous_mm=neighbor(k-1), next_mm=neighbor(k+1), pattern='other')
        if k in matches:
            pattern, (x, y), i, j = matches[k]
            radius = hypot(x, y)
            delta = radians(wrap(bearing - degrees(atan2(y, x))))
            half = radians(scan.step / 2)

            def offset(angle):
                return hypot(depth*cos(angle)-radius, depth*sin(angle))

            # Only angular quantization varies. Range and survey errors are unknown.
            point.update(pattern=pattern, background_observed=_tie_background(scan, i, j),
                         range_delta_mm=depth-radius, lateral_mm=depth*sin(delta),
                         offset_mm=offset(delta),
                         offset_bounds_mm=[offset(max(0., abs(delta)-half)),
                                           offset(abs(delta)+half)])
        yield point


def _source_context(frame, i, centers):
    """Keep packet order separate from binned base_scan coordinates."""
    indices = frame['raw_index']
    raw = indices[i]
    if raw is None:
        raise ValueError('missing residual source')

    def neighbor(index):
        # The journal only records surviving samples. Never skip a missing
        # source, bridge a rotation or infer a packet bearing from its slot.
        if index not in indices:
            return None
        j = indices.index(index)
        return dict(index=j, range_mm=round(frame['ranges'][j] * 1000, 3))

    angle = frame['angle_min'] + i * frame['angle_increment']
    depth = frame['ranges'][i] * 1000
    x, y = depth * cos(angle), depth * sin(angle)
    context = dict(raw_previous=neighbor(raw-1), raw_next=neighbor(raw+1),
                   base_scan_mm=[x, y])
    # Consecutive raw returns in this rotation, not a body classification.
    context['raw_near_run'] = next(run for bins, run in raw_near_runs(frame) if i in bins)
    if centers is not None:
        fx, fy, rx, ry = centers
        context['center_distances_mm'] = dict(front_right=hypot(x-fx, y-fy),
                                              rear_left=hypot(x-rx, y-ry))
    return context


def annotate_sources(output, rows, frames):
    """Match stationary diagnostic records only. Never reinterpret a missing bin."""
    from math import isclose
    def same_range(a, b):
        if a is None or b is None:
            return a is b
        return isclose(a, b, rel_tol=1e-8)

    by_stamp = {f['stamp_ns']: f for f in frames}
    if len(by_stamp) != len(frames):
        raise ValueError('duplicate journal header')
    for row in rows:
        f = by_stamp.get(row['stamp_ns'])
        if (f is None or len(row['ranges']) != len(f['ranges'])
                or not all(isclose(row[k], f[k], rel_tol=1e-8) for k in ('angle_min', 'angle_increment'))
                or not all(map(same_range, row['ranges'], f['ranges']))):
            raise ValueError('journal and original scan differ')
    pairs = Counter()
    for point in output['residual_details']:
        frame, i = by_stamp[point['stamp_ns']], point['index']
        point.update({key: frame[key][i] for key in ('raw_index', 'relative_ns', 'packet_received_ns')})
        point.update(_source_context(frame, i, output.get('post_centers_mm')))
        run = point['raw_near_run']
        if run['last'] == run['first']+1:
            pairs[point['stamp_ns'], run['first']] += 1
    output['raw_pair_points'] = sum(pairs.values())
    output['raw_pair_observations'] = len(pairs)
    output['absolute_time_verified'] = False


def scan_overlap(rows, *, audit, profile, sector=None, replay_mm=None, post_centers_mm=None):
    """Compare C++ outputs on complete scans, without requiring odometry.

    A sector selects raw near points by bearing, not verified object labels.
    Shadow points lose visibility evidence. Only self points lose obstacle evidence.
    Cable-tie counts annotate residuals with the observed pair geometry and
    distant background. Missing or close context is counted as ambiguous.
    Sector counts expose overlap with synthetic targets at matching depths.
    Optional front-right and rear-left survey coordinates only annotate retained hits.
    """
    if post_centers_mm is not None:
        fx, fy, rx, ry = post_centers_mm
        if not (fx > 0 > fy and rx < 0 < ry and max(hypot(fx, fy), hypot(rx, ry)) <= 300):
            raise ValueError('expected front-right and rear-left base_scan centers in mm')
    if sector is not None and not -180 <= sector[0] < sector[1] <= 180:
        raise ValueError('expected increasing bearings in [-180, 180]')
    if replay_mm is not None and (sector is None or type(replay_mm) is not int
                                  or not 1 <= replay_mm <= 300):
        raise ValueError('synthetic replay requires a sector and 1..300 mm')
    complete, scans = [], []
    previous = 0
    for row in rows:
        scan, stamp = _read(row)
        if stamp is None or stamp <= previous:
            raise ValueError('missing or unordered scan timestamp')
        previous = stamp
        if scan.step * len(scan.ranges) >= 355:
            if replay_mm is not None:
                # Replace only observed near returns, never missing or distant rays.
                ranges = list(row['ranges'])
                for i, r in enumerate(scan.ranges):
                    if 0 < r <= NEAR_M and sector[0] <= wrap(scan.angle(i)) <= sector[1]:
                        ranges[i] = replay_mm / 1000
                row = dict(row, ranges=ranges)
                scan, _ = _read(row)
            complete.append(row)
            scans.append(scan)
    if not complete:
        raise ValueError('no complete scans')
    result = dict(frames=len(rows), partial=len(rows)-len(complete),
                  angular_gaps=angular_gaps(rows), scan_completion=scan_completion(rows),
                  near_points=0, self_points=0, remaining_near_points=0,
                  raw_near_frames=0, remaining_near_frames=0, motion_authorized=False)
    if replay_mm is not None:
        result['synthetic_mm'] = replay_mm
    if post_centers_mm is not None:
        result.update(post_centers_mm=post_centers_mm, residual_details=[])
    for key in ('rear_pair', 'front_right_164', 'sector'):
        result[key] = dict(points=0, self_points=0, shadow_points=0)
    result['sector'].update(frames=0, lost_frames=0)
    result['cable_tie_candidates'] = {
        side: dict(frames=0, remaining_points=0, ambiguous_frames=0)
        for side in ('rear_left', 'front_right')}
    pairs = {'rear_pair': Counter()}
    if sector is not None:
        pairs['sector'] = Counter()
        for tally in result['cable_tie_candidates'].values():
            tally['sector_points'] = 0
    masks = _split(complete, audit, profile)
    for row, scan, mask in zip(complete, scans, masks, strict=True):
        near = {i for i, r in enumerate(scan.ranges) if 0 < r <= NEAR_M}
        hits, shadow = set(mask['self']), set(mask['masked'])
        if (mask['stamp_ns'] != row['stamp_ns'] or mask['motion_authorized'] is not False
                or not hits <= near & shadow):
            raise ValueError('unexpected audit response')
        result['near_points'] += len(near)
        result['self_points'] += len(hits)
        # A single retained near ray still vetoes the entire scan.
        result['raw_near_frames'] += bool(near)
        result['remaining_near_points'] += len(near - hits)
        result['remaining_near_frames'] += bool(near - hits)
        rear_pair = review(scan).candidate_pair
        groups = {
            'rear_pair': set(rear_pair),
            'front_right_164': {i for i in near if -90 < wrap(scan.angle(i)) < 0
                                and round(scan.ranges[i]*1000) == 164},
        }
        if sector is not None:
            selected = {i for i in near if sector[0] <= wrap(scan.angle(i)) <= sector[1]}
            groups['sector'] = selected
            if selected:
                result['sector']['frames'] += 1
                result['sector']['lost_frames'] += selected <= hits
        # Descriptive labels only. Never subtract them from the stop counts or masks.
        patterns = tuple(_tie_patterns(scan, rear_pair, hits))
        if post_centers_mm is not None:
            result['residual_details'].extend(_residual_details(
                scan, row['stamp_ns'], near - hits, rear_pair, patterns, post_centers_mm))
        for side, i, j in patterns:
            remaining = {i, j} - hits
            if not remaining:
                continue
            tally = result['cable_tie_candidates'][side]
            if not _tie_background(scan, i, j):
                tally['ambiguous_frames'] += 1
                continue
            tally['frames'] += 1
            tally['remaining_points'] += len(remaining)
            if sector is not None:
                tally['sector_points'] += len(remaining & groups['sector'])
        for key, indices in groups.items():
            result[key]['points'] += len(indices)
            result[key]['self_points'] += len(indices & hits)
            result[key]['shadow_points'] += len(indices & shadow)
            # A masked point can be part of a split pair. Retain the original
            # ray layout whenever at least one of the two returns survived.
            if key in pairs and len(indices) == 2 and indices - hits:
                layout = _pair_layout(scan, indices)
                if layout:
                    pairs[key][layout] += 1
    result['residual_pairs'] = {k: dict(v) for k, v in pairs.items()}
    if sector is None:
        del result['sector']
    return result


def _hide(scan, indices):
    depths = list(scan.ranges)
    for i in indices:
        depths[i] = nan
    return replace(scan, ranges=tuple(depths))


def replay(data, *, audit=None, profile=None):
    rows, odom = data['scans'], data['odometry']
    times = [a for a, *_ in odom]
    stamps = [row['stamp_ns'] for row in rows]
    for series in (times, stamps):
        if (not series or any(type(t) is not int or t <= 0 for t in series)
                or any(a >= b for a, b in zip(series, series[1:]))):
            raise ValueError('empty or unordered capture')
    if (audit is None) != (profile is None):
        raise ValueError('supply both audit executable and profile')
    masks = _split(rows, audit, profile) if profile is not None else [None]*len(rows)
    fusion = MotionFusion()
    counts = Counter()
    for row, mask in zip(rows, masks, strict=True):
        body, stamp = _read(row)
        view = body
        if mask is not None:
            if mask['stamp_ns'] != stamp or mask['motion_authorized'] is not False:
                raise ValueError('unexpected audit response')
            # A trial profile has no evidence that a matching return is on
            # the robot. It may restrict visibility, never erase occupancy.
            view = _hide(body, mask['masked'])
            counts['profile_matches'] += len(mask['self'])
        counts['near_frames'] += any(0 < d <= NEAR_M for d in body.ranges)
        dt = row.get('time_increment', 0.)
        # Bracket the final ray without changing its original acquisition time.
        span = ray_span_ns(len(body.ranges), dt)
        if 'received_ns' in row and _receipt_lead_ns(row, span):
            # Odometry cannot validate a ray that postdates receipt. Break
            # continuity so the next frame cannot reuse stale visibility.
            counts['last_after_receipt'] += 1
            fusion = MotionFusion()
            continue
        end = stamp + span
        i, j = bisect_left(times, stamp), bisect_left(times, end)
        if stamp < times[0] or j == len(times):
            counts['no_odom'] += 1
            continue
        poses = [Pose((a-times[0])/1e9, x, y, degrees(yaw))
                 for a, x, y, yaw in odom[max(0, i-1):j+1]]
        t = (stamp-times[0])/1e9
        now = t+dt*(len(body.ranges)-1)
        fusion.add(body, t, poses, time_increment_s=dt, now_s=now, visibility_scan=view)
        report = fusion.report(now_s=now)
        counts[report['state']] += 1
        counts['turn_candidates'] += report['turn_deg'] is not None
    return dict(frames=len(rows), counts=dict(counts), angular_gaps=angular_gaps(rows),
                scan_completion=scan_completion(rows),
                motion_authorized=False)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture', nargs='+', type=Path)
    parser.add_argument('--audit', type=Path)
    parser.add_argument('--journal', type=Path, help='matching LD08 stationary order file')
    parser.add_argument('--profile', type=Path)
    parser.add_argument('--scan-only', action='store_true', help='audit complete scans without odometry')
    parser.add_argument('--sector', type=float, nargs=2, metavar=('MIN_DEG', 'MAX_DEG'),
                        help='count near-point overlap in a scan-only bearing interval')
    parser.add_argument('--replay-mm', type=int,
                        help='replace near ranges in --sector with a synthetic depth')
    parser.add_argument('--post-centers-mm', type=float, nargs=4,
                        metavar=('FR_X', 'FR_Y', 'RL_X', 'RL_Y'),
                        help='report per-hit offsets from measured base_scan centers')
    args = parser.parse_args()
    if args.replay_mm is not None and not args.sector:
        parser.error('--replay-mm requires --sector')
    if args.scan_only and not (args.audit and args.profile):
        parser.error('--scan-only requires --audit and --profile')
    if args.sector and not args.scan_only:
        parser.error('--sector requires --scan-only')
    if args.post_centers_mm and not args.scan_only:
        parser.error('--post-centers-mm requires --scan-only')
    if args.journal and (not args.post_centers_mm or args.replay_mm is not None):
        parser.error('--journal needs original scans and --post-centers-mm')
    for path in args.capture:
        data = json.loads(path.read_text())
        if args.scan_only:
            output = scan_overlap(data['scans'], audit=args.audit, profile=args.profile,
                                  sector=args.sector, replay_mm=args.replay_mm,
                                  post_centers_mm=args.post_centers_mm)
            if args.journal:
                from .ray_timing import journal
                with args.journal.open() as raw:
                    summary, frames = journal(raw)
                annotate_sources(output, data['scans'], frames)
                output['journal'] = summary
        else:
            output = replay(data, audit=args.audit, profile=args.profile)
        print(json.dumps(output))
