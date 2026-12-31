"""Optional additional F75 veto for paired, source-pinned scans in a single owner.

Untimed scans check the current corridor in the sensor frame with a motion allowance.
Only synchronized rays and odometry can contribute to motion fusion.
"""
from dataclasses import replace
from math import cos, degrees, hypot, radians, sin

from experiments.imu_drift.yaw import stamp_ns
from experiments.lidar_occlusion.motion_fusion import MotionFusion, _visibility, ray_span_ns
from experiments.lidar_occlusion.occlusion import Scan
from experiments.lidar_occlusion.swept_shadow import Capsule
from .field_sensors import sensor_value


class PostClearance:
    def __init__(self, *, offset_m, radius_m):
        self.fusion = MotionFusion(offset_m, radius_m)
        self._stamp = self._epoch_ns = None
        self._received = self._hits = 0
        self._current_view = None

    def add(self, obstacles, visibility, poses=None, *, now_ns, epoch_ns=0):
        """Only pass poses for a verified first-ray stamp and acquisition order.

        An untimed pair has no history and cannot reuse the last timed view.
        """
        self._stamp = self._current_view = None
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
            _visibility(body, view)
            self.fusion.frames.clear()
            if (0 < obstacles.scan_time < .180 and view.full_turn
                    and ray_span_ns(len(body.ranges), obstacles.time_increment)
                    <= obstacles.scan_time * 1e9):
                self._current_view = (view, obstacles.scan_time)
        else:
            # Check before converting the epoch to floating point seconds.
            if now_ns - t < ray_span_ns(len(body.ranges), obstacles.time_increment):
                raise ValueError('future ray')
            self.fusion.add(body, (t-epoch_ns)/1e9, poses,
                            time_increment_s=obstacles.time_increment, now_s=(now_ns-epoch_ns)/1e9,
                            visibility_scan=view)
            self._epoch_ns = epoch_ns
        self._stamp = t
        self._received = now_ns
        self._hits = max(self._hits, hits)

    def _corridor_clear(self, length_m, heading_deg, age_s, stopped):
        # Test only the newly swept corridor. An unmeasured ray through it
        # remains unknown, even if the matching obstacle return was a post.
        scan, duration = self._current_view
        x, y = self.fusion.offset
        # Bound the entire sweep and its age without assigning times to rays.
        span = 0. if stopped is True else duration + age_s
        rotation = .10 * span
        shift = .03 * span + hypot(x, y) * rotation
        c, s = cos(radians(heading_deg)), sin(radians(heading_deg))
        sweep = Capsule(length_m, self.fusion.radius, (x*c+y*s, y*c-x*s),
                        position_error_m=.02 + shift,
                        yaw_error_deg=degrees(rotation) + max(0., (scan.step-1.)/2))
        for i, depth in enumerate(scan.ranges):
            interval = sweep.at(scan.angle(i)-heading_deg)['forward']['possible_new_m']
            if interval is not None and (not scan.measured(depth) or depth <= interval[1]):
                return False
        return True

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
        if hits or observation.clearance is not True:
            return replace(observation, raw_near_hits=hits, clearance=False)
        if self._current_view is not None:
            current = self._corridor_clear(length_m, heading_deg, (now_ns-scan_ns)/1e9,
                                           observation.stopped)
        elif self._epoch_ns is None or not self.fusion.frames:
            current = False
        else:
            current = self.fusion.has_current_view(now_s=(now_ns-self._epoch_ns)/1e9,
                                                   length_m=length_m, heading_deg=heading_deg)
        return replace(observation, raw_near_hits=hits, clearance=current)
