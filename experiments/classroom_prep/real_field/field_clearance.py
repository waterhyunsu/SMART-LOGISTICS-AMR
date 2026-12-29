"""Whole-segment clearance on reconciled maps and trusted raw occupancy updates."""
from dataclasses import dataclass
import hashlib
import math

from experiments.classroom_prep.map import check_map, reconcile

from .budget_bench import _fresh, _ns, _number
from .destinations import FieldFiles


@dataclass(frozen=True)
class GridSnapshot:
    """Full map registration, ROS row order (+x first, starting at lower left).

    stamp is acquisition time projected to the owner's local monotonic clock,
    in seconds. The producer validates clock and publisher before submission.
    """
    revision: str
    frame_id: str
    stamp: float
    width: int
    height: int
    resolution: float
    origin: tuple  # x, y, yaw
    data: tuple  # raw OccupancyGrid percentages and -1 unknown
    layer: str


def _touches(ax, ay, bx, by, left, bottom, right, top, radius):
    """Closed capsule vs closed cell. End caps, edge crossings, then corners."""
    for x, y in ((ax, ay), (bx, by)):
        if math.hypot(max(left-x, 0., x-right), max(bottom-y, 0., y-top)) <= radius:
            return True
    dx, dy = bx - ax, by - ay
    length2 = dx*dx + dy*dy
    if not length2:
        return False
    # Projection overlap on x, y and the segment normal implies intersection.
    # If the segment misses the box, the closest pair contains an endpoint
    # of the segment (above) or a corner of the box.
    corners = ((left, bottom), (left, top), (right, bottom), (right, top))
    sides = []
    for x, y in corners:
        u, v = x - ax, y - ay
        cross = dx*v - dy*u
        sides.append(cross)
        if 0 <= dx*u + dy*v <= length2 and cross*cross <= radius*radius*length2:
            return True
    return (min(ax, bx) <= right and max(ax, bx) >= left and
            min(ay, by) <= top and max(ay, by) >= bottom and min(sides) <= 0 <= max(sides))


def _valid_segment(a, b):
    return all(type(p) is tuple and len(p) == 2 and all(map(_number, p)) for p in (a, b))


class _Raster:
    def __init__(self, meta, image, radius_m):
        if not _number(radius_m) or radius_m <= 0:
            raise ValueError('positive measured radius plus margin required')
        self.x0, self.y0, step, ros_step = check_map.map_geometry(meta)
        self.width, self.height = image.size
        self.lo, self.hi = sorted((step, ros_step))
        # Take the envelope of each cell at YAML and ROS float32 resolutions.
        # Include a numerical guard for subtraction of large world origins.
        extent = max(abs(self.x0), abs(self.y0), max(image.size) * self.hi, radius_m)
        self.radius = radius_m + 16*math.ulp(extent)
        blocked = bytes(check_map.cell_state(meta, value) != '자유' for value in range(256))
        pixels = image.tobytes().translate(blocked)
        self.static = b''.join(pixels[i*self.width:(i+1)*self.width]
                               for i in reversed(range(self.height)))

    def mask(self, grid, revision):
        if (type(grid) is not GridSnapshot or grid.revision != revision or grid.frame_id != 'map'
                or grid.layer != 'raw_occupancy' or not _number(grid.resolution)
                or grid.resolution not in (self.lo, self.hi)
                or type(grid.origin) is not tuple or not all(map(_number, grid.origin))
                or grid.origin != (self.x0, self.y0, 0)
                or type(grid.width) is not int or type(grid.height) is not int
                or (grid.width, grid.height) != (self.width, self.height)
                or type(grid.data) is not tuple or len(grid.data) != len(self.static)):
            return None
        blocked = bytearray(self.static)
        for i, value in enumerate(grid.data):
            if type(value) is not int or not -1 <= value <= 100:
                return None
            if value != 0:
                blocked[i] = 1
        return bytes(blocked)

    def free(self, a, b, mask):
        if not _valid_segment(a, b):
            return False
        return self._geometry_free(a, b, mask)

    def _geometry_free(self, a, b, mask):
        ax, ay = a[0] - self.x0, a[1] - self.y0
        bx, by = b[0] - self.x0, b[1] - self.y0
        r = self.radius
        x1, x2 = min(ax, bx) - r, max(ax, bx) + r
        y1, y2 = min(ay, by) - r, max(ay, by) + r
        if not (0 < x1 <= x2 < self.width*self.lo and 0 < y1 <= y2 < self.height*self.lo):
            return False
        # Inclusive broad phase. Keep adjacent cells on exact boundaries.
        left, right = max(0, int(x1/self.hi)-1), min(self.width, int(x2/self.lo)+2)
        for row in range(max(0, int(y1/self.hi)-1), min(self.height, int(y2/self.lo)+2)):
            offset = row * self.width
            index = mask.find(b'\x01', offset+left, offset+right)
            while index >= 0:
                col = index - offset
                if _touches(ax, ay, bx, by, col*self.lo, row*self.lo,
                            (col+1)*self.hi, (row+1)*self.hi, r):
                    return False
                index = mask.find(b'\x01', index+1, offset+right)
        return True


class SweptClearance:
    """Pass as free_segment to PlannedDriver on the same serialized owner loop.

    Never pass an inflated costmap or a rolling local grid. Each invalid,
    repeated or expired update invalidates this instance, including at refresh.
    """

    def __init__(self, files, revision, *, radius_m, clock):
        from .direct_trip import F75Pair
        direct = type(files) is F75Pair
        if ((not direct and type(files) is not FieldFiles)
                or (direct and files.radius_m != radius_m)
                or type(revision) is not str or not callable(clock)):
            raise ValueError('expected reconciled files, revision and owner clock')
        files.load(revision)
        waypoints = files.waypoint_bytes() if direct else files.waypoints.read_bytes()
        with check_map.open_map(files.map_yaml) as (meta, image, raw, pgm):
            hashes = {name: hashlib.sha256(data).hexdigest() for name, data in (
                ('map_yaml', raw), ('image', pgm), ('waypoints_yaml', waypoints))}
            if reconcile.map_revision(hashes) != revision:
                raise ValueError('input changed after reconciliation')
            self._raster = _Raster(meta, image, radius_m)
        self.revision, self._clock = revision, clock
        self._mask = None
        self._clear_segments = set()
        self._last = self._stamp = 0
        self._failed = False

    def _time_ok(self):
        now = _ns(self._clock())
        if not now or now < self._last or (self._stamp and not _fresh(now, self._stamp)):
            self._failed = True
        self._last = now
        return not self._failed

    def update(self, grid):
        if not self._time_ok():
            return False
        mask = self._raster.mask(grid, self.revision)
        if mask is None or _ns(grid.stamp) <= self._stamp or not _fresh(self._last, _ns(grid.stamp)):
            self._failed = True
            return False
        if not self._time_ok():
            return False
        if self._mask != mask:
            self._clear_segments.clear()
        self._mask, self._stamp = mask, _ns(grid.stamp)
        return self.current()

    def current(self):
        return self._stamp > 0 and self._time_ok()

    def __call__(self, a, b):
        # Repeated plan suffixes share geometry only within one identical
        # occupancy mask. Never cache freshness or a failed validation.
        if not self.current() or not _valid_segment(a, b):
            return False
        key = (a, b)
        if key not in self._clear_segments:
            if not self._raster._geometry_free(a, b, self._mask):
                return False
            if len(self._clear_segments) >= 512:
                self._clear_segments.clear()
            self._clear_segments.add(key)
        return self.current()
