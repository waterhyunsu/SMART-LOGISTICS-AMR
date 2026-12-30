"""Passive, sensor-frame evidence from stationary LaserScan messages.

No ROS dependencies, gap filling, range editing or motion decisions. A fixed
bearing is a candidate to investigate, not a classification of its cause.
"""
from array import array
from collections import deque
from dataclasses import dataclass
from math import degrees, isfinite, pi

# LaserScan angles and ranges are float32, including inclusive boundaries.
MIN_M, NEAR_M = array("f", [.16, .30])
MAX_M = 8.
TURN_EPS_DEG = 1e-4


def _centres(phase):
    if type(phase) is not int or phase not in (0, 1):
        raise ValueError("use 0 or 1 degree offset")
    return range(phase, 360, 2)


def validate_geometry(scan):
    """Check increasing rays, including the driver's partial final interval."""
    start, step = scan.angle_min, scan.angle_increment
    lo, hi = scan.range_min, scan.range_max
    if (not all(map(isfinite, (start, step, lo, hi)))
            or not 0 <= lo < hi or not 0 < step < pi
            or len(scan.ranges) < 2
            or degrees(step * (len(scan.ranges) - 1)) >= 360 - TURN_EPS_DEG):
        raise ValueError("invalid scan geometry")
    # LDS-02's angle_max can include a partial interval after the final ray.
    end = start + (len(scan.ranges) - 1) * step
    limit = getattr(scan, "angle_max", end)
    if (not isfinite(limit) or degrees(limit - start) > 360 + TURN_EPS_DEG
            or not -1e-6 <= limit - end <= step + 1e-6):
        raise ValueError("inconsistent last beam")


def profile(scan, *, phase=0):
    """Return closest positive echo, None for invalid-only, absent for no beam."""
    _centres(phase)
    validate_geometry(scan)
    start, step = scan.angle_min, scan.angle_increment
    lo, hi = scan.range_min, scan.range_max
    # As in preflight.scan_bins, the first ray and the count may change.
    # A zero minimum in the driver metadata does not make 0 a usable range.
    row = {}
    for i, r in enumerate(scan.ranges):
        bearing = degrees(start + i * step)
        key = (2 * round((bearing - phase) / 2) + phase) % 360
        old = row.setdefault(key, None)
        if isfinite(r) and r > 0 and lo <= r <= hi and (old is None or r < old):
            row[key] = r
    return row


@dataclass(frozen=True)
class Evidence:
    frames: int
    seen: int
    invalid: int
    near: int

    @property
    def supported(self):
        return self.frames >= 5 and 5 * self.seen >= 4 * self.frames

    @property
    def candidate(self):
        return self.supported and 5 * (self.invalid + self.near) >= 4 * self.seen


def summarize(rows, *, phase=0):
    """One vote per frame. Keep real near returns distinct from missing echoes."""
    counts = {a: [0, 0, 0] for a in _centres(phase)}
    for row in rows:
        for angle, distance in row.items():
            if angle not in counts:
                raise ValueError("bin incompatible with selected grid")
            cell = counts[angle]
            cell[0] += 1
            if distance is None:
                cell[1] += 1
            elif distance <= NEAR_M:
                cell[2] += 1
    return {a: Evidence(len(rows), *c) for a, c in counts.items()}


@dataclass(frozen=True)
class Report:
    usable: bool
    fixed: tuple[int, ...]
    intermittent: tuple[int, ...]
    insufficient: tuple[int, ...]
    recent_near: tuple[int, ...]

    @property
    def motion_authorized(self):
        return False

    @property
    def sectors(self):
        """Pairs of end bin centres, including a possible 358°→0° crossing."""
        groups = []
        for angle in self.fixed:
            if groups and angle == groups[-1][1] + 2:
                groups[-1] = (groups[-1][0], angle)
            else:
                groups.append((angle, angle))
        if len(groups) > 1 and groups[0][0] + 360 - groups[-1][1] == 2:
            groups[0] = (groups.pop()[0], groups[0][1])
        return tuple(groups)


class FieldDetector:
    """Emit at window boundaries only. The caller gates source, freshness and odom."""

    def __init__(self, size=40, *, phase=0):
        if type(size) is not int or size < 5:
            raise ValueError("at least five scans per window")
        self._angles = _centres(phase)
        self.size = size
        self.reset()

    def reset(self):
        self._rows = []
        self._windows = deque(maxlen=3)
        self._frame = self._last = None

    def add(self, msg, stamp_ns):
        frame = msg.header.frame_id
        try:
            if (not frame or type(stamp_ns) is not int or stamp_ns <= 0 or
                    (self._last is not None and (frame != self._frame or
                     not 0 < stamp_ns - self._last < 1_000_000_000))):
                raise ValueError("frame or clock discontinuity")
            row = profile(msg, phase=self._angles.start)
        except ValueError:
            self.reset()
            raise
        self._frame, self._last = frame, stamp_ns
        self._rows.append(row)
        if len(self._rows) < self.size:
            return None
        # If >=80% of the sampled field is near/invalid, don't claim a
        # localized shadow from that frame. Preserve near evidence anyway.
        valid_frames = sum(
            5 * sum(v is not None and v > NEAR_M for v in r.values()) > len(r)
            for r in self._rows
        )
        stats = summarize(self._rows, phase=self._angles.start)
        self._windows.append((5 * valid_frames >= 4 * self.size, stats))
        self._rows = []
        if len(self._windows) < 3:
            return None
        angles = self._angles
        recent = tuple(a for a in angles if self._windows[-1][1][a].near)
        if not all(valid for valid, _ in self._windows):
            return Report(False, (), (), tuple(angles), recent)

        fixed, intermittent, insufficient = [], [], []
        for angle in angles:
            votes = [stats[angle] for _, stats in self._windows]
            if not all(v.supported for v in votes):
                insufficient.append(angle)
                continue
            count = sum(v.candidate for v in votes)
            if count == 3:
                fixed.append(angle)
            elif count == 2:
                intermittent.append(angle)
        return Report(len(insufficient) < len(angles), tuple(fixed), tuple(intermittent),
                      tuple(insufficient), recent)
