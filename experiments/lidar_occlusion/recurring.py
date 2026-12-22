"""Offline recurrence labels only. A matching pair can still be an obstacle.

Use independent, stationary recordings from different surroundings. The
caller supplies the environment names and acquisition order. Neither this
fingerprint nor repetition by itself establishes physical post geometry.
"""
from dataclasses import dataclass
from statistics import median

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
