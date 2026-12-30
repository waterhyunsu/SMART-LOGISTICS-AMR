"""Offline LDS-02 diagnostics at a single stationary pose. No motion interface."""
from collections import Counter
from math import nan
from types import SimpleNamespace

from .field import NEAR_M
from .occlusion import Scan, wrap
from .recurring import (ANGLE_DEG, MIN_FRAMES, post_offset_mm_1228,
                        shadow_evidence_1228)
from .supports import review


def _read(item):
    msg = SimpleNamespace(**item) if isinstance(item, dict) else item
    frame = getattr(msg, 'frame_id', 'base_scan')
    stamp = getattr(msg, 'stamp_ns', None)
    if hasattr(msg, 'header'):
        frame = msg.header.frame_id
        t = msg.header.stamp
        stamp = t.sec * 10**9 + t.nanosec
    if frame != 'base_scan' or (stamp is not None and (type(stamp) is not int or stamp <= 0)):
        raise ValueError('expected base_scan and positive nanosecond timestamps')
    if isinstance(item, dict):
        msg.ranges = tuple(nan if r is None else r for r in msg.ranges)
    return Scan.from_laserscan(msg), stamp


def _repeated(indices, split):
    """Five distinct complete sweeps per half. Both halves share the same pose."""
    first = sum(i < split for i in indices)
    return min(first, len(indices)-first) >= MIN_FRAMES


def report(scans, *, supports=()):
    """Summarize full LaserScans (or dictionaries, radians and metres).

    Optional supports are independently surveyed Support instances. Distinguish
    observed flanks from centre returns. A distant flank never fills a gap.
    Raw hits include subminimum echoes and those on partial startup sweeps.
    No data are removed, and even a survey match cannot authorize motion.
    """
    rows = list(scans)
    if not rows or len({id(row) for row in rows}) != len(rows):
        raise ValueError('expected distinct recorded sweeps')
    supports = tuple(supports)
    totals, hits, votes, residuals = Counter(), {}, {}, Counter()
    previous = None
    for i, row in enumerate(rows):
        scan, stamp = _read(row)
        if i and ((stamp is None) != (previous is None)
                  or stamp is not None and stamp <= previous):
            raise ValueError('expected consistently ordered timestamps')
        previous = stamp
        complete = scan.step <= ANGLE_DEG and len(scan.ranges)*scan.step >= 355
        totals['partial'] += not complete
        assessment = review(scan, supports)
        surveyed = set(assessment.self_hits)
        totals['rear_pair_frames'] += bool(assessment.candidate_pair)
        near = set()
        for j, distance in enumerate(scan.ranges):
            if not 0 < distance <= NEAR_M:
                continue
            near.add(j)
            a, mm = round(wrap(scan.angle(j))), round(distance*1000)
            offset = post_offset_mm_1228(a, mm)
            if offset == 0:
                totals['in_band'] += 1
            elif offset == 1:
                totals['boundary'] += 1
            else:
                residuals[a, mm] += 1
        totals['raw_near'] += len(near)
        totals['near_frames'] += bool(near)
        for name, evidence in shadow_evidence_1228(scan).items():
            data = hits.setdefault(name, Counter())
            indices = votes.setdefault(name, set())
            view = evidence.view
            if view.candidates:
                data['candidate_frames'] += 1
                data['candidate_points'] += len(view.candidates)
                data['survey_matches'] += len(surveyed.intersection(view.candidates))
                if complete and stamp is not None:
                    indices.add(i)
            # Include conflicting echoes even when they fall below range_min.
            if view.other_near:
                data['other_near_frames'] += 1
                data['mixed_frames'] += bool(view.candidates)
            if not complete:
                continue
            sides = (evidence.left_m, evidence.right_m)
            if None in sides:
                data['missing_flank_frames'] += 1
            if not evidence.centre_samples:
                data['unsampled_centre_frames'] += 1
            elif not evidence.centre_returns:
                data['no_other_centre_return_frames'] += 1
                if not view.other_near and all(r is not None and r > NEAR_M for r in sides):
                    data['distant_flanks_only_frames'] += 1

    regions = {}
    for name, data in hits.items():
        region = {k: data[k] for k in (
            'candidate_frames', 'candidate_points', 'survey_matches', 'other_near_frames',
            'mixed_frames', 'missing_flank_frames', 'unsampled_centre_frames',
            'no_other_centre_return_frames', 'distant_flanks_only_frames')}
        region['recurring_sector'] = _repeated(votes[name], len(rows)//2)
        region['behind'] = 'unknown'
        regions[name] = region
    return dict(frames=len(rows), partial=totals['partial'], ordered=previous is not None,
                near_frames=totals['near_frames'], raw_near=totals['raw_near'],
                rear_pair_frames=totals['rear_pair_frames'],
                in_band=totals['in_band'], boundary=totals['boundary'],
                residual=sum(residuals.values()), regions=regions,
                unmatched=[dict(bearing_deg=a, range_mm=mm, count=n)
                           for (a, mm), n in sorted(residuals.items())],
                survey_supplied=bool(supports), motion_authorized=False)
