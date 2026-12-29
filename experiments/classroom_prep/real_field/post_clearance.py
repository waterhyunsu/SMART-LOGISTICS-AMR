"""Optional additional F75 veto for paired, source-pinned scans in a SIM owner.

The caller supplies matching odom and ROS source times. Never substitute these
for the owner's monotonic lease, Nav2 occupancy grid or independent interlocks.
"""
from dataclasses import replace

from experiments.imu_drift.yaw import stamp_ns
from experiments.lidar_occlusion.motion_fusion import MotionFusion
from experiments.lidar_occlusion.occlusion import Scan
from .field_sensors import sensor_value


class PostClearance:
    def __init__(self, *, offset_m, radius_m):
        self.fusion = MotionFusion(offset_m, radius_m)
        self._stamp = None
        self._received = self._hits = 0

    def add(self, obstacles, visibility, poses, *, now_ns):
        """Run once per synchronized pair. A rejected pair invalidates the old one."""
        self._stamp = None
        t = stamp_ns(obstacles)
        if (type(now_ns) is not int or not 0 < t <= now_ns < t + 180_000_000
                or now_ns < self._received or t != stamp_ns(visibility)
                or obstacles.time_increment != visibility.time_increment
                or obstacles.scan_time != visibility.scan_time
                or obstacles.angle_max != visibility.angle_max):
            raise ValueError('unsynchronized post observations')
        hits = sensor_value('/scan', obstacles)
        sensor_value('/scan', visibility)
        self.fusion.add(Scan.from_laserscan(obstacles), t/1e9, poses,
                        time_increment_s=obstacles.time_increment, now_s=now_ns/1e9,
                        visibility_scan=Scan.from_laserscan(visibility))
        self._stamp, self._received = t, now_ns
        self._hits = max(self._hits, hits)

    def restrict(self, observation, *, scan_ns, now_ns, length_m=.75, heading_deg=0.):
        """Only narrow an independently assessed, straight segment. Never start a turn."""
        if (type(scan_ns) is not int or scan_ns != self._stamp or type(now_ns) is not int
                or not self._received <= now_ns < scan_ns + 180_000_000
                or type(observation.raw_near_hits) is not int or observation.raw_near_hits < 0):
            self._stamp = None
            return replace(observation, clearance=False)
        self._received = now_ns
        report = self.fusion.report(now_s=now_ns/1e9, length_m=length_m, heading_deg=heading_deg)
        return replace(observation, raw_near_hits=max(observation.raw_near_hits, self._hits),
                       clearance=observation.clearance is True and report['state'] == 'current')
