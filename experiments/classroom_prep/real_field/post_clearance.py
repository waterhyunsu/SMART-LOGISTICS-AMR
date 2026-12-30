"""Optional additional F75 veto for paired, source-pinned scans in a single owner.

Only synchronized ray and odometry times can establish visibility. Never substitute
these for the owner's monotonic lease, Nav2 occupancy grid or independent interlocks.
"""
from dataclasses import replace

from experiments.imu_drift.yaw import stamp_ns
from experiments.lidar_occlusion.motion_fusion import MotionFusion, _visibility, ray_span_ns
from experiments.lidar_occlusion.occlusion import Scan
from .field_sensors import sensor_value


class PostClearance:
    def __init__(self, *, offset_m, radius_m):
        self.fusion = MotionFusion(offset_m, radius_m)
        self._stamp = self._epoch_ns = None
        self._received = self._hits = 0

    def add(self, obstacles, visibility, poses=None, *, now_ns, epoch_ns=0):
        """Only pass poses for a verified first-ray stamp and acquisition order.

        An untimed pair still contributes near hits and invalidates prior visibility.
        """
        self._stamp = None
        t = stamp_ns(obstacles)
        if (type(now_ns) is not int or not 0 < t <= now_ns < t + 180_000_000
                or type(epoch_ns) is not int or not 0 <= epoch_ns <= t
                or (poses is not None and self._epoch_ns not in (None, epoch_ns))
                or now_ns < self._received or t != stamp_ns(visibility)
                or obstacles.time_increment != visibility.time_increment
                or obstacles.scan_time != visibility.scan_time
                or obstacles.angle_max != visibility.angle_max):
            raise ValueError('unsynchronized post observations')
        hits = sensor_value('/scan', obstacles)
        sensor_value('/scan', visibility)
        body, view = Scan.from_laserscan(obstacles), Scan.from_laserscan(visibility)
        if poses is None:
            _visibility(body, view)  # Check the mask even without projecting any rays.
        else:
            # Check before converting the epoch to floating point seconds.
            if now_ns - t < ray_span_ns(len(body.ranges), obstacles.time_increment):
                raise ValueError('future ray')
            self.fusion.add(body, (t-epoch_ns)/1e9, poses,
                            time_increment_s=obstacles.time_increment, now_s=(now_ns-epoch_ns)/1e9,
                            visibility_scan=view)
            self._epoch_ns, self._stamp = epoch_ns, t
        self._received = now_ns
        self._hits = max(self._hits, hits)

    def restrict(self, observation, *, scan_ns, now_ns, length_m=.75, heading_deg=0.):
        """Only narrow an independently assessed, straight segment. Never start a turn."""
        if type(observation.raw_near_hits) is not int or observation.raw_near_hits < 0:
            self._stamp = None
            return replace(observation, clearance=False)
        hits = max(observation.raw_near_hits, self._hits)
        if (type(scan_ns) is not int or scan_ns != self._stamp or type(now_ns) is not int
                or not self._received <= now_ns < scan_ns + 180_000_000):
            self._stamp = None
            return replace(observation, raw_near_hits=hits, clearance=False)
        self._received = now_ns
        current = self.fusion.has_current_view(now_s=(now_ns-self._epoch_ns)/1e9, length_m=length_m,
                                               heading_deg=heading_deg)
        return replace(observation, raw_near_hits=hits,
                       clearance=observation.clearance is True and current)
