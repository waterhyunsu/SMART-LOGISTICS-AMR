"""Match the two PC topics to the same #69 scan and paired odometry."""
from collections import deque
from dataclasses import replace
from math import ceil, hypot, remainder, tau
import time

from experiments.imu_drift.yaw import stamp_ns

from .direct_inputs import LocalizedFrame
from .field_inputs import _source, _stamp
from .field_sensors import sensor_value
from .navigation import _valid_gid

VIEW = '/moveit/visibility_scan'
AMCL = '/amcl_pose'
GRID = '/moveit/observed_occupancy'


class DirectFeed:
    def __init__(self, node, pose_gid, grid_gid, emit_grid, *, stop=None):
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from nav_msgs.msg import OccupancyGrid

        if not _valid_gid(pose_gid) or not _valid_gid(grid_gid) or grid_gid == pose_gid:
            raise ValueError('expected separate localization and occupied area sources')
        self.node, self.emit_grid = node, emit_grid
        self.stop = stop
        self.sources = {
            AMCL: (PoseWithCovarianceStamped, pose_gid, '/', 'amcl'),
            GRID: (OccupancyGrid, grid_gid, '/global_costmap', 'global_costmap')}
        self.last = {}
        self.first_scan = None
        self.scans = deque(maxlen=16)
        self.history = deque(maxlen=16)
        self.poses = deque(maxlen=2)
        self.posts = None

    def track_posts(self, view_gid, *, raw_gid, offset_m, radius_m):
        from sensor_msgs.msg import LaserScan
        from .post_clearance import PostClearance
        if (self.posts is not None or self.scans or not _valid_gid(view_gid)
                or not _valid_gid(raw_gid) or raw_gid == view_gid
                or any(cfg[1] in (view_gid, raw_gid) for cfg in self.sources.values())):
            raise ValueError('invalid or late visibility binding')
        self.sources[VIEW] = (LaserScan, view_gid, '/', 'moveit_post_scan')
        self.posts = PostClearance(offset_m=offset_m, radius_m=radius_m)
        self.raw_gid = raw_gid
        self.views = deque(maxlen=3)
        self.body = self.used_scan = None

    def _bounded_sweep(self, stamp, now, observation):
        # The LD08 stamp is at collection end. Check the whole interval
        # against the paired wheel stream without assigning times to beams.
        if not self.history or self.history[-1][0] < stamp:
            return False
        start = stamp - ceil(self.body.scan_time * 1e9)
        previous = now
        anchor = None
        for sample_ns, odom, gid, _ in reversed(self.history):
            if gid != observation.odom_gid or not 0 <= previous-sample_ns < 180_000_000:
                return False
            pose = sensor_value('/odom', odom)
            twist = odom.twist.twist
            if not 0 <= twist.linear.x <= .03 or abs(twist.angular.z) > .10:
                return False
            if observation.stopped and (twist.linear.x or twist.angular.z):
                return False
            if anchor is not None:
                if observation.stopped and pose != anchor:
                    return False
                dt = (previous - sample_ns) / 1e9
                if (dt <= 0 or hypot(pose[0]-anchor[0], pose[1]-anchor[1]) > .03*dt
                        or abs(remainder(pose[2]-anchor[2], tau)) > .10*dt):
                    return False
            if sample_ns <= start:
                return True
            previous, anchor = sample_ns, pose
        return False

    def restrict_posts(self, obs):
        """Only reduce an independent clearance. Never guess a missing view."""
        if self.posts is None:
            return obs
        held = replace(obs, clearance=False)
        if self.body is None:
            return held
        t = self.scans[-1]
        now = time.time_ns()
        if not t <= now < t + 180_000_000:
            return held
        if self.used_scan != t:
            view = next((msg for msg in self.views if stamp_ns(msg) == t), None)
            if view is None:
                return held
            # The pinned LD08 stamps after collection and sorts returns by angle.
            # Later odometry cannot establish when each of those rays was acquired.
            self.posts.add(self.body, view, now_ns=now)
            self.used_scan = t
        result = self.posts.restrict(obs, scan_ns=t, now_ns=now)
        if result.clearance and not self._bounded_sweep(t, now, obs):
            return replace(result, clearance=False)
        return result

    def scanned(self, scan):
        # Called only after the native and Python sensor checks.
        if self.posts is not None:
            self.body = scan
        self.scans.append(stamp_ns(scan))
        if self.first_scan is None:
            self.first_scan = self.scans[0]

    def receive(self, topic, msg, gid, seq):
        kind, source, namespace, name = self.sources[topic]
        endpoint, = self.node.get_publishers_info_by_topic(topic)
        wall = time.time_ns()
        _source(msg, kind, gid, source, wall, wall)
        if topic == VIEW:
            raw = self.node.get_publishers_info_by_topic('/moveit/scan_raw')
            if (len(raw) != 1 or raw[0].node_name != 'ld08_driver'
                    or raw[0].node_namespace != '/' or raw[0].topic_type != 'sensor_msgs/msg/LaserScan'
                    or bytes(raw[0].endpoint_gid) != self.raw_gid):
                raise ValueError('lost or changed raw LiDAR source')
            stamp = stamp_ns(msg)
            if not stamp <= wall < stamp + 180_000_000:
                raise ValueError('expired or future visibility scan')
        else:
            stamp = _stamp(msg.header, wall, wall)
        last = self.last.get(topic)
        if (endpoint.node_namespace != namespace or endpoint.node_name != name
                or bytes(endpoint.endpoint_gid) != gid
                or endpoint.topic_type != kind.__module__.split('.')[0]+'/msg/'+kind.__name__
                or type(seq) is not int or not 0 < seq < 2**64-1
                or last and (seq != last[0]+1 or stamp <= last[1])):
            raise ValueError('lost or substituted PC measurement')
        self.last[topic] = seq, stamp
        if topic == VIEW:
            self.views.append(msg)
            return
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
