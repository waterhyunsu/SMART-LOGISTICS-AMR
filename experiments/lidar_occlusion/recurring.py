"""Offline recurrence labels only. A matching pair can still be an obstacle.

Use independent, stationary recordings from different surroundings. The
caller supplies the environment names and acquisition order. Neither this
fingerprint nor repetition by itself establishes physical post geometry.
"""
from dataclasses import dataclass
from statistics import median
from math import inf, isnan

from .field import NEAR_M
from .occlusion import Scan, wrap

# Diagnostic tolerances for a narrow pair in LDS-02 samples, not exclusion
# zones. Require at least five distinct frames in each recording.
ANGLE_DEG = 2.
RANGE_M = .008
MIN_FRAMES = 5


@dataclass(frozen=True)
class Template:
    bearing_deg: float
    range_m: float
    counts: tuple[tuple[str, int], ...]

    def matches(self, bearing, distance):
        return (abs(wrap(bearing - self.bearing_deg)) <= ANGLE_DEG
                and abs(distance - self.range_m) <= RANGE_M)


def _pairs(scan: Scan):
    # Actual sweeps can end a few degrees short. Never join the ends or
    # count a partial startup arc. Both flanks must be directly observed.
    rays = scan.ranges
    if len(rays) * scan.step < 355 or scan.step > ANGLE_DEG:
        return
    for i in range(1, len(rays) - 2):
        a, b = rays[i], rays[i + 1]
        if not (scan.valid(a) and a <= NEAR_M and scan.valid(b) and b <= NEAR_M):
            continue
        if abs(a - b) > .012:
            continue
        if all(scan.valid(r) and r > NEAR_M for r in (rays[i - 1], rays[i + 2])):
            yield i, wrap(scan.angle(i) + scan.step / 2), (a + b) / 2


def _evidence(samples, anchor):
    # One vote per scan. Ambiguous matches do not vote.
    hits = {}
    for index, angle, distance in samples:
        if anchor.matches(angle, distance):
            hits[index] = (angle, distance) if index not in hits else None
    return [v for v in hits.values() if v is not None]


def fit(windows) -> tuple[Template, ...]:
    """Keep pair patterns that recur across every named environment."""
    if len(windows) < 2:
        return ()
    seen, recordings = set(), {}
    for name, scans in sorted(windows.items()):
        if not name.strip() or len(scans) < MIN_FRAMES:
            return ()
        if any(id(s) in seen for s in scans):
            return ()
        seen.update(id(s) for s in scans)
        recordings[name] = [(id(s), a, d) for s in scans for _, a, d in _pairs(s)]

    templates = []
    for _, angle, distance in min(recordings.values(), key=len):
        if any(t.matches(angle, distance) for t in templates):
            continue
        anchor = Template(angle, distance, ())
        groups = [_evidence(rows, anchor) for rows in recordings.values()]
        if any(len(g) < MIN_FRAMES for g in groups):
            continue
        # Equal weight across environments regardless of recording length.
        bearing = wrap(angle + median(median(wrap(a - angle) for a, _ in g) for g in groups))
        radius = median(median(d for _, d in g) for g in groups)
        if any(t.matches(bearing, radius) for t in templates):
            continue
        center = Template(bearing, radius, ())
        counts = tuple((name, len(_evidence(rows, center)))
                       for name, rows in recordings.items())
        if all(n >= MIN_FRAMES for _, n in counts):
            templates.append(Template(bearing, radius, counts))
    return tuple(sorted(templates, key=lambda t: t.bearing_deg))


def classify(scan: Scan, templates) -> tuple[tuple[int, int], ...]:
    """Return only candidate beam indices. Preserve all ranges and flags."""
    templates = tuple(templates)
    return tuple((i, i + 1) for i, a, d in _pairs(scan)
                 if sum(t.matches(a, d) for t in templates) == 1)


@dataclass(frozen=True)
class PairEvidence:
    """Beam labels only. Keep every close echo, even in mixed frames."""
    near: tuple[int, ...]
    candidates: tuple[tuple[int, int], ...]
    single: tuple[int, ...]
    unknown_neighbor: tuple[int, ...]
    other: tuple[int, ...]


def evidence(scan: Scan, templates) -> PairEvidence:
    """Explain why a near return was not assigned a recurring pair label."""
    pairs = classify(scan, templates)
    marked = {i for pair in pairs for i in pair}
    near = tuple(i for i, r in enumerate(scan.ranges) if scan.valid(r) and r <= NEAR_M)
    close = set(near)
    single, unknown, other = [], [], []
    for i in near:
        if i in marked:
            continue
        if i - 1 not in close and i + 1 not in close:
            single.append(i)
            continue
        first = i - 1 if i - 1 in close else i
        left, right = first - 1, first + 2
        if (left >= 0 and right < len(scan.ranges) and
                left not in close and right not in close and
                not all(scan.valid(scan.ranges[j]) for j in (left, right))):
            unknown.append(i)
        else:
            other.append(i)
    return PairEvidence(near, pairs, tuple(single), tuple(unknown), tuple(other))


@dataclass(frozen=True)
class ShadowPair:
    """A narrow recurring echo with one missing flank, never free space."""
    beams: tuple[int, int]
    missing: tuple[int, ...]
    template: Template


def shadow_pairs(scan: Scan, templates) -> tuple[ShadowPair, ...]:
    """Use only independently learned two-sided templates, never learn from gaps.

    Require two individual range matches, a bounded one-sided gap and a directly
    observed far return beyond it. Preserve the gap and all stop evidence.
    """
    if len(scan.ranges) * scan.step < 355 or scan.step > ANGLE_DEG:
        return ()
    templates = tuple(templates)
    out = []
    rays = scan.ranges

    def far(r):
        return scan.valid(r) and r > NEAR_M

    for i in range(2, len(rays) - 3):
        a, b = rays[i:i + 2]
        if not (scan.valid(a) and scan.valid(b) and max(a, b) <= NEAR_M
                and abs(a - b) <= .012):
            continue
        left, right = i-1, i+2
        if far(rays[left]) == far(rays[right]):
            continue
        direction = -1 if far(rays[right]) else 1
        outer = left if direction < 0 else right
        gap = []
        # Report the entire unknown arc. Do not bridge another positive hit,
        # a partial sweep boundary or more than eight degrees of missing rays.
        while 0 <= outer < len(rays) and len(gap) * scan.step < 8.:
            if rays[outer] not in (0., inf) and not isnan(rays[outer]):
                break
            gap.append(outer)
            outer += direction
        if (not gap or len(gap) * scan.step > 8. or not 0 <= outer < len(rays)
                or not far(rays[outer])):
            continue
        center = wrap(scan.angle(i) + scan.step / 2)
        matched = [t for t in templates if t.matches(center, a) and t.matches(center, b)]
        if len(matched) == 1:
            out.append(ShadowPair((i, i + 1), tuple(sorted(gap)), matched[0]))
    return tuple(out)


@dataclass(frozen=True)
class FixedShadow:
    """Repeated blind bearings adjacent to a known pair. Not a clearance mask."""
    template: Template
    degrees: tuple[int, ...]
    windows: int


def fixed_shadows(scans, templates, *, window=30) -> tuple[FixedShadow, ...]:
    """Require persistence in every complete window and at least three windows.

    Count at most once per sweep and degree. Do not infer empty rays across
    partial sweeps, use a missing return as a range, or modify a stop input.
    """
    from collections import Counter
    if type(window) is not int or window < 30:
        raise ValueError('need at least 30 sweeps per window')
    if len(scans) < 3*window or len({id(s) for s in scans}) != len(scans):
        return ()
    templates = tuple(templates)
    stable = None
    blocks = len(scans)//window
    for start in range(0, blocks*window, window):
        counts, missing = Counter(), Counter()
        for scan in scans[start:start+window]:
            # Missingness and echo frequency are independent. A post can
            # obscure rays even when its own return is intermittent.
            if scan.step > ANGLE_DEG or len(scan.ranges)*scan.step < 355:
                continue
            empty = set()
            for i, value in enumerate(scan.ranges):
                if value not in (0., inf) and not isnan(value):
                    continue
                angle = wrap(scan.angle(i))
                for bearing in range(round(angle)-1, round(angle)+2):
                    if abs(angle-bearing) <= scan.step/2:
                        empty.add(int(wrap(bearing)))
            missing.update(empty)
            votes = set()
            for pair in shadow_pairs(scan, templates):
                for index in pair.missing:
                    # Only a ray centre within half a beam votes for an integer bearing.
                    angle = wrap(scan.angle(index))
                    for bearing in range(round(angle)-1, round(angle)+2):
                        if abs(angle-bearing) <= scan.step/2:
                            votes.add((pair.template, int(wrap(bearing))))
            counts.update(votes)
        seen = {key for key, count in counts.items() if count >= MIN_FRAMES and missing[key[1]] >= .8*window}
        stable = seen if stable is None else stable & seen
    return tuple(FixedShadow(t, tuple(sorted(b for k, b in stable if k == t)), blocks)
                 for t in templates if any(k == t for k, _ in stable))


def stationary_labels(scan: Scan, templates) -> dict:
    """JSON labels for the passive recorder only. No filtered scan or clearance."""
    templates = tuple(templates)
    pairs = classify(scan, templates)
    partial = shadow_pairs(scan, templates)
    marked = {i for pair in pairs for i in pair}
    marked.update(i for pair in partial for i in pair.beams)
    # Keep even positive returns below the declared sensor minimum for review.
    near = tuple(i for i, r in enumerate(scan.ranges) if 0 < r <= NEAR_M)
    return {
        'raw_near': near,
        'pairs': pairs,
        'shadow_pairs': tuple((p.beams, p.missing) for p in partial),
        'unexplained': tuple(i for i in near if i not in marked),
    }


class ResidualHistory:
    """Look up individual rays in independent, stationary recordings.

    Only diagnostic. Repetition can also be caused by an external object.
    Keep every unresolved ray in the original labels, including matches.
    """

    def __init__(self, windows):
        self._frames = {}
        self._hits = {}
        for name, samples in windows.items():
            if not name.strip():
                raise ValueError('missing recording name')
            hits = []
            for old in samples:
                # Retain the objects so an allocator cannot reuse their IDs.
                if id(old) in self._frames:
                    raise ValueError('reused frame')
                self._frames[id(old)] = old
                if len(old.ranges) * old.step < 355 or old.step > ANGLE_DEG:
                    continue
                frame = tuple((old.angle(j), r) for j, r in enumerate(old.ranges)
                              if old.valid(r) and r <= NEAR_M)
                if frame:
                    hits.append(frame)
            self._hits[name] = hits

    def support(self, scan: Scan, templates) -> dict:
        """Require five separate votes per recording, at most one per frame."""
        if id(scan) in self._frames:
            raise ValueError('reused frame')
        if (len(self._hits) < 2 or len(scan.ranges) * scan.step < 355
                or scan.step > ANGLE_DEG):
            return {}
        result = {}
        for i in stationary_labels(scan, templates)['unexplained']:
            distance = scan.ranges[i]
            if not scan.valid(distance):
                continue
            anchor = Template(scan.angle(i), distance, ())
            counts = {name: sum(any(anchor.matches(a, r) for a, r in frame)
                                for frame in frames)
                      for name, frames in self._hits.items()}
            if min(counts.values()) >= MIN_FRAMES:
                result[i] = counts
        return result


# 12/28 assembly only. Rounded sensor bearings and observed surface distances,
# not surveyed post centres, exclusion masks or visibility behind the frame.
_POST_BANDS_1228 = (
    ('front_right', -58, -54, 155, 165),
    ('front_left', 56, 59, 162, 163),
    ('rear_left', 120, 121, 164, 164),
    ('rear_left', 122, 124, 192, 196),
)


def post_offset_mm_1228(angle: int, mm: int) -> int | None:
    """Signed gap to the measured band on this bearing, positive beyond it."""
    for _, start, end, low, high in _POST_BANDS_1228:
        if start <= angle <= end:
            return mm - min(high, max(low, mm))
    return None


def post_label_mm_1228(angle: int, mm: int) -> str | None:
    """Match one rounded return, without inferring visibility behind it."""
    for name, start, end, low, high in _POST_BANDS_1228:
        if start <= angle <= end and low <= mm <= high:
            return name
    return None


def post_labels_1228(scan: Scan) -> dict[int, str]:
    """Diagnostic labels, including subminimum returns. Never change raw hits."""
    labels = {}
    for i, r in enumerate(scan.ranges):
        if not 0 < r <= NEAR_M:
            continue
        angle, mm = round(wrap(scan.angle(i))), round(1000*r)
        name = post_label_mm_1228(angle, mm)
        if name is not None:
            labels[i] = name
    return labels


@dataclass(frozen=True)
class PostView:
    candidates: tuple[int, ...]
    other_near: tuple[int, ...]
    nearby_surface_m: float | None
    behind: str = 'unknown'


def post_views_1228(scan: Scan, *, flank_deg=10.) -> dict[str, PostView]:
    """Side evidence only. Never infer an unobstructed centre from either flank.

    nearby_surface_m is the nearest valid non-candidate in the observation
    sector, not an estimate of the distance behind the post.
    """
    if not 0 <= flank_deg <= 30:
        raise ValueError('invalid flank angle')
    labels = post_labels_1228(scan)
    views = {}
    for name in dict.fromkeys(row[0] for row in _POST_BANDS_1228):
        bands = [row for row in _POST_BANDS_1228 if row[0] == name]
        start = min(row[1] for row in bands) - .5 - flank_deg
        end = max(row[2] for row in bands) + .5 + flank_deg
        other = [i for i in range(len(scan.ranges))
                 if start <= wrap(scan.angle(i)) <= end and i not in labels]
        views[name] = PostView(
            tuple(i for i, label in labels.items() if label == name),
            tuple(i for i in other if 0 < scan.ranges[i] <= NEAR_M),
            min((scan.ranges[i] for i in other
                 if scan.valid(scan.ranges[i]) and scan.ranges[i] < inf), default=None))
    return views


@dataclass(frozen=True)
class ShadowEvidence:
    view: PostView
    left_m: float | None
    right_m: float | None
    centre_samples: int
    centre_returns: int


def shadow_evidence_1228(scan: Scan, *, flank_deg=10.) -> dict[str, ShadowEvidence]:
    """Separate real returns in a post band from both flanks. No interpolation.

    Even a return in the band only witnesses its own beam. The space behind
    the post remains unknown, including when both flanks see a wide target.
    """
    result = {}
    for name, view in post_views_1228(scan, flank_deg=flank_deg).items():
        bands = [row for row in _POST_BANDS_1228 if row[0] == name]
        lo = min(row[1] for row in bands) - .5
        hi = max(row[2] for row in bands) + .5
        left, right = [], []
        samples = returns = 0
        for i, r in enumerate(scan.ranges):
            a = wrap(scan.angle(i))
            if not lo-flank_deg <= a <= hi+flank_deg:
                continue
            valid = scan.valid(r) and i not in view.candidates
            if lo <= a <= hi:
                samples += 1
                returns += int(valid)
            elif valid:
                (left if a > hi else right).append(r)
        result[name] = ShadowEvidence(view, min(left, default=None),
                                      min(right, default=None), samples, returns)
    return result


def post_residuals_1228(scan: Scan) -> dict[int, str]:
    """Annotate unmatched hits without modifying candidates or stop decisions.

    Distinguish a contiguous pair within 2 mm from a separated range
    discontinuity in the same post band. Neither proves physical identity.
    """
    labels = post_labels_1228(scan)
    result = {}
    for i, distance in enumerate(scan.ranges):
        if i in labels or not 0 < distance <= NEAR_M:
            continue
        angle = round(wrap(scan.angle(i)))
        names = {name for name, lo, hi, _, _ in _POST_BANDS_1228 if lo <= angle <= hi}
        neighbours = [j for j in labels if labels[j] in names]
        if any(abs(j-i) == 1 and scan.step <= ANGLE_DEG
               and abs(distance-scan.ranges[j]) <= .002001 for j in neighbours):
            result[i] = 'adjacent_similar_unverified'
        elif post_offset_mm_1228(angle, round(distance * 1000)) == 1:
            result[i] = 'outer_boundary_unverified'
        elif neighbours:
            result[i] = 'separate_return_unverified'
        else:
            result[i] = 'unexplained'
    return result


def compare_residuals_1229(windows):
    """Count recurring residuals across disjoint, stationary sensor recordings.

    Input maps recording names to {(rounded bearing, mm): hit count}. Only
    compare adjacent bins, not chains. No inferred cause or clearance.
    """
    result = {}
    for name, rows in windows.items():
        if sum(rows is other for other in windows.values()) != 1:
            raise ValueError('expected separate recordings')
        repeated, isolated = {}, {}
        for (angle, mm), count in rows.items():
            if (not all(type(v) is int for v in (angle, mm, count))
                    or not -180 <= angle <= 180 or not 0 <= mm <= 300 or count <= 0
                    or post_offset_mm_1228(angle, mm) in (0, 1)):
                raise ValueError('expected unmatched near samples outside the boundary')
            match = any(
                abs(wrap(angle - a)) <= 1 and abs(mm - r) <= 1
                for key, other in windows.items() if key != name
                for a, r in other)
            (repeated if match else isolated)[angle, mm] = count
        result[name] = repeated, isolated
    return result
