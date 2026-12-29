"""Match the two PC topics to the same #69 scan and paired odometry."""
from collections import deque
import time

from experiments.imu_drift.yaw import stamp_ns

from .direct_inputs import LocalizedFrame
from .field_inputs import _source, _stamp
from .navigation import _valid_gid

AMCL = '/amcl_pose'
GRID = '/moveit/observed_occupancy'


class DirectFeed:
    def __init__(self, node, pose_gid, grid_gid, emit_grid):
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from nav_msgs.msg import OccupancyGrid

        if not _valid_gid(pose_gid) or not _valid_gid(grid_gid) or grid_gid == pose_gid:
            raise ValueError('expected separate localization and occupied area sources')
        self.node, self.emit_grid = node, emit_grid
        self.sources = {
            AMCL: (PoseWithCovarianceStamped, pose_gid, '/', 'amcl'),
            GRID: (OccupancyGrid, grid_gid, '/global_costmap', 'global_costmap')}
        self.last = {}
        self.first_scan = None
        self.scans = deque(maxlen=16)
        self.history = deque(maxlen=16)
        self.poses = deque(maxlen=2)

    def scanned(self, scan):
        # Called only after the native and Python sensor checks.
        self.scans.append(stamp_ns(scan))
        if self.first_scan is None:
            self.first_scan = self.scans[0]

    def receive(self, topic, msg, gid, seq):
        kind, source, namespace, name = self.sources[topic]
        endpoint, = self.node.get_publishers_info_by_topic(topic)
        wall = time.time_ns()
        _source(msg, kind, gid, source, wall, wall)
        stamp = _stamp(msg.header, wall, wall)
        last = self.last.get(topic)
        if (endpoint.node_namespace != namespace or endpoint.node_name != name
                or bytes(endpoint.endpoint_gid) != gid
                or endpoint.topic_type != kind.__module__.split('.')[0]+'/msg/'+kind.__name__
                or type(seq) is not int or not 0 < seq < 2**64-1
                or last and (seq != last[0]+1 or stamp <= last[1])):
            raise ValueError('lost or substituted PC measurement')
        self.last[topic] = seq, stamp
        # The PC can process a scan before the owner attaches its feed.
        # Count its DDS sequence without using it for location or clearance.
        if self.first_scan is None or stamp < self.first_scan:
            return
        if stamp not in self.scans:
            raise ValueError(f'{topic} without original scan')
        if topic == GRID:
            self.emit_grid(msg, gid)
        else:
            self.poses.append(msg)

    def paired(self, odom, gid, reference):
        current = stamp_ns(odom)
        self.history.append((current, odom, gid, reference))
        # The PC may be one callback ahead of the joined wheel sample.
        # Never extrapolate a newer pose or drop back after a bad observation.
        pose = next((m for m in reversed(self.poses) if stamp_ns(m) <= current), None)
        if pose is None:
            return None
        target = stamp_ns(pose)
        before = None
        for stamp, sample, source, ref in self.history:
            if stamp == target:
                return LocalizedFrame(pose, odom, gid, ((sample, source),), ref)
            if stamp < target:
                before, start = (sample, source), ref
                continue
            if before is None:
                return None
            return LocalizedFrame(pose, odom, gid, (before, (sample, source)), start)
        return None
