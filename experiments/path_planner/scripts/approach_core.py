"""ROS-free path geometry for the approach review: clearance, last approach heading, free space around a goal.

All distances are measured on the static map file (the scenario map), from the robot centre. They say nothing
about localization error, the real body outline or what the sensors see while driving.
"""

import math
import os
from dataclasses import dataclass

import bench_core as core

FREE, OCCUPIED, UNKNOWN = 0, 1, 2
SIDES = (('front', 0.0), ('left', 90.0), ('back', 180.0), ('right', -90.0))


@dataclass(frozen=True)
class Grid:
    """Static map cells, row 0 at the bottom (same indexing as nav_msgs/OccupancyGrid)."""
    width: int
    height: int
    resolution: float
    origin: tuple
    cells: bytes

    def state(self, i, j):
        if not (0 <= i < self.width and 0 <= j < self.height):
            return UNKNOWN
        return self.cells[j * self.width + i]

    def index(self, x, y):
        return (math.floor((x - self.origin[0]) / self.resolution),
                math.floor((y - self.origin[1]) / self.resolution))

    def state_at(self, x, y):
        return self.state(*self.index(x, y))


def load_grid(map_yaml):
    """Classify the pixels of a trinary map the way nav2_map_server does (occupied / free / unknown)."""
    doc = core._load_yaml(map_yaml)
    if str(doc.get('mode', 'trinary')) != 'trinary':
        raise ValueError(f'{map_yaml}: only trinary maps are supported')
    resolution, origin = core._map_geometry(doc)
    width, height, maxval, pixels = core.read_pgm_p5(core.map_image_path(map_yaml))
    negate = bool(int(doc.get('negate', 0)))
    occupied_thresh, free_thresh = float(doc['occupied_thresh']), float(doc['free_thresh'])
    cells = bytearray(width * height)
    for row in range(height):
        base = (height - 1 - row) * width          # the image starts at the top row
        for col in range(width):
            shade = pixels[row * width + col] / maxval
            occ = shade if negate else 1.0 - shade
            cells[base + col] = OCCUPIED if occ > occupied_thresh else FREE if occ < free_thresh else UNKNOWN
    return Grid(width, height, resolution, (origin[0], origin[1]), bytes(cells))


def obstacle_cells(grid):
    """Occupied cells with at least one neighbour that is not occupied (only these can be the nearest one)."""
    out = []
    for j in range(grid.height):
        for i in range(grid.width):
            if grid.state(i, j) == OCCUPIED and any(
                    0 <= i + di < grid.width and 0 <= j + dj < grid.height and grid.state(i + di, j + dj) != OCCUPIED
                    for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1))):
                out.append((i, j))
    return out


def clearance(grid, cells, x, y):
    """Distance (m) from a point to the nearest occupied cell square; 0 inside one, None without occupied cells."""
    best = None
    r, (ox, oy) = grid.resolution, grid.origin
    for i, j in cells:
        dx = max(ox + i * r - x, 0.0, x - (ox + (i + 1) * r))
        dy = max(oy + j * r - y, 0.0, y - (oy + (j + 1) * r))
        d = math.hypot(dx, dy)
        if best is None or d < best:
            best = d
    return best


def middle(points, skip):
    """Path points at least ``skip`` m (along the path) away from both ends."""
    if skip <= 0:
        return list(points)
    along, total = [0.0], 0.0
    for a, b in zip(points, points[1:]):
        total += math.dist(a, b)
        along.append(total)
    eps = 1e-9      # a point exactly ``skip`` m from an end counts as middle
    return [p for p, d in zip(points, along) if skip - eps <= d <= total - skip + eps]


def path_clearance(grid, cells, points, skip=0.0):
    """(smallest clearance in m, the path point where it occurs); (None, None) without points or obstacles.

    With ``skip`` the first and last ``skip`` m of the path are left out, so the start and goal themselves do not
    hide a narrow place on the way.
    """
    best, where = None, None
    for x, y in middle(points, skip):
        d = clearance(grid, cells, x, y)
        if d is not None and (best is None or d < best):
            best, where = d, (x, y)
    return best, where


def approach_heading(points, window=0.30):
    """Heading (deg, -180..180] of the straight line from the path point ``window`` m before the end to the end.

    Uses the first point at least ``window`` m (along the path) before the last one, or the first path point when
    the path is shorter. None when the path has no length.
    """
    if len(points) < 2:
        return None
    end, travelled, anchor = points[-1], 0.0, points[0]
    for a, b in zip(reversed(points[:-1]), reversed(points[1:])):
        travelled += math.dist(a, b)
        if travelled >= window:
            anchor = a
            break
    if math.dist(anchor, end) < 1e-6:
        return None
    return wrap_deg(math.degrees(math.atan2(end[1] - anchor[1], end[0] - anchor[0])))


def departure_heading(points, window=0.30):
    """Heading (deg, -180..180] of the straight line from the start to the path point ``window`` m after it.

    The mirror of ``approach_heading``: the direction the robot has to face to set off along the path.
    """
    back = approach_heading(list(reversed(points)), window)
    return None if back is None else wrap_deg(back + 180.0)


def enclosing_arc(headings):
    """(centre deg, half width deg) of the smallest arc that holds every heading; (None, None) without headings.

    A yaw at the centre keeps the largest turn to any of the headings as small as it can be: the half width.
    """
    angles = sorted({round(h % 360.0, 6) for h in headings})
    if not angles:
        return None, None
    if len(angles) == 1:
        return wrap_deg(angles[0]), 0.0
    gap, after = max(((angles[(i + 1) % len(angles)] - a) % 360.0, angles[(i + 1) % len(angles)])
                     for i, a in enumerate(angles))
    width = 360.0 - gap
    return wrap_deg(after + width / 2.0), width / 2.0


def wrap_deg(angle):
    """Angle in (-180, 180]."""
    wrapped = (angle + 180.0) % 360.0 - 180.0
    return 180.0 if wrapped == -180.0 else wrapped


def ray(grid, x, y, heading_deg, limit=10.0):
    """Free distance (m) from (x, y) along a heading before the first cell that is not free.

    Occupied, unknown and off-map cells all end the ray. Sampled every 1/20 cell; the last free sample is returned,
    so the value never overstates the free distance by more than that step.
    """
    step = grid.resolution / 20.0
    c, s = math.cos(math.radians(heading_deg)), math.sin(math.radians(heading_deg))
    n = 0
    while n * step <= limit:
        if grid.state_at(x + c * n * step, y + s * n * step) != FREE:
            return max(0.0, (n - 1) * step)
        n += 1
    return limit


def goal_sides(grid, pose):
    """Free distance (m) in front of, left of, behind and right of a goal pose, from its centre."""
    return {name: ray(grid, pose.x, pose.y, pose.yaw_deg + offset) for name, offset in SIDES}


class PathRecorder:
    """Wraps a ``plan_fn`` and keeps every distinct path it returned.

    Paths are grouped by map variant ('' = scenario map), planner and the exact start and goal poses. Identical
    paths are stored once with a call count (warmup calls included).
    """

    def __init__(self, plan_fn, variant=lambda: ''):
        self.plan_fn, self.variant, self.store = plan_fn, variant, {}

    def __call__(self, planner_id, start, goal):
        out = self.plan_fn(planner_id, start, goal)
        try:
            poses = [[round(float(x), 4), round(float(y), 4)] for x, y in out.poses] if out.success else []
        except (TypeError, ValueError):
            poses = []
        if poses:
            key = (self.variant(), planner_id, (start.x, start.y, start.yaw_deg), (goal.x, goal.y, goal.yaw_deg))
            found = self.store.setdefault(key, [])
            for item in found:
                if item['poses'] == poses:
                    item['count'] += 1
                    break
            else:
                found.append({'count': 1, 'poses': poses})
        return out

    def as_list(self):
        return [{'map_variant': v, 'planner_id': p, 'start': list(s), 'goal': list(g), 'paths': paths}
                for (v, p, s, g), paths in self.store.items()]


def find_paths(recorded, variant, planner_id, start, goal):
    """Recorded distinct paths for one request, most frequent first."""
    for entry in recorded:
        if (entry['map_variant'], entry['planner_id']) == (variant, planner_id) \
                and all(math.isclose(a, b, abs_tol=1e-9) for a, b in zip(entry['start'], start)) \
                and all(math.isclose(a, b, abs_tol=1e-9) for a, b in zip(entry['goal'], goal)):
            return sorted(entry['paths'], key=lambda p: -p['count'])
    return []


def variant_maps(scenarios, work_dir):
    """{variant: map yaml}: '' is the scenario map, the others are copies with the pair's boxes drawn in."""
    maps = {'': scenarios.map_yaml}
    for variant, boxes in scenarios.map_variants().items():
        maps[variant] = core.write_blocked_map(scenarios.map_yaml, boxes, work_dir,
                                               f'{scenarios.map_name}_{variant}')
    return maps


def relpath(path, start):
    try:
        return os.path.relpath(path, start).replace(os.sep, '/')
    except ValueError:        # another drive on Windows
        return os.path.basename(path)
