"""PC intake only. No ROS graph, driver control or authorization."""
from copy import deepcopy
from dataclasses import dataclass, replace
import math
import struct

from experiments.imu_drift.yaw import WHEELS, stamp_ns

from .budget_bench import _number
from .field_inputs import _seconds, _source
from .field_replay import PAIRED, REQUIRED, SensorWindow


# Mirror ros_input.hpp, including float32 boundary and below-minimum returns.
NEAR = struct.unpack('f', struct.pack('f', .3))[0]


def _hits(msg):
    n, step = len(msg.ranges), msg.angle_increment
    eps = 2e-6
    if (msg.header.frame_id != 'base_scan' or len(msg.intensities) not in (0, n)
            or not all(map(_number, (msg.angle_min, msg.angle_max, step, msg.range_min,
                                     msg.range_max, msg.scan_time, msg.time_increment)))
            or not 0 <= msg.range_min <= NEAR < msg.range_max
            or min(msg.scan_time, msg.time_increment) < 0
            or not 0 < step <= math.tau/180 + eps or n*step < math.radians(355)):
        raise ValueError('invalid scan metadata')
    emitted, declared = (n-1)*step, msg.angle_max - msg.angle_min
    if (emitted >= math.tau-eps or declared > math.tau+eps
            or not emitted-eps <= declared <= emitted+step+eps
            or not any(r > 0 and msg.range_min <= r <= msg.range_max for r in msg.ranges)):
        raise ValueError('unusable scan')
    # Coverage of missing rays must be established independently.
    return sum(0 < r <= NEAR for r in msg.ranges)


def _finite(v):
    return all(map(_number, (v.x, v.y, v.z)))


def _unit(q):
    return _finite(q) and _number(q.w) and abs(math.hypot(q.x, q.y, q.z, q.w)-1.) <= .002


def _covariance(c, n):
    return (len(c) == n*n and all(map(math.isfinite, c))
            and all(c[i] >= 0 for i in range(0, n*n, n+1)))


def _odom(msg):
    p, twist = msg.pose.pose, msg.twist.twist
    q = p.orientation
    if (msg.header.frame_id != 'odom' or msg.child_frame_id != 'base_footprint'
            or not _finite(p.position) or not _unit(q) or not _finite(twist.linear)
            or not _finite(twist.angular) or not _covariance(msg.pose.covariance, 6)
            or not _covariance(msg.twist.covariance, 6)):
        raise ValueError('invalid odometry')
    yaw = math.atan2(2*(q.w*q.z + q.x*q.y), q.w*q.w + q.x*q.x - q.y*q.y - q.z*q.z)
    return p.position.x, p.position.y, yaw


def sensor_value(topic, msg):
    """Check values in a typed message, separately from identity and timing."""
    if topic == '/scan':
        return _hits(msg)
    if topic == '/battery_state':
        if (msg.header.frame_id != '' or msg.present is not True
                or not _number(msg.voltage) or not 11.20 <= msg.voltage <= 13.):
            raise ValueError('invalid battery')
        return msg.voltage
    if topic == '/joint_states':
        if (msg.header.frame_id != 'base_link' or tuple(sorted(msg.name)) != WHEELS
                or len(msg.position) != 2 or len(msg.velocity) != 2
                or len(msg.effort) not in (0, 2)
                or not all(map(_number, (*msg.velocity, *msg.position, *msg.effort)))):
            raise ValueError('invalid wheel feedback')
    elif topic == '/moveit/imu_corrected':
        if (msg.header.frame_id != 'imu_link' or not _unit(msg.orientation)
                or not _finite(msg.angular_velocity) or not _finite(msg.linear_acceleration)
                or not all(_covariance(c, 3) for c in (msg.orientation_covariance,
                           msg.angular_velocity_covariance, msg.linear_acceleration_covariance))):
            raise ValueError('invalid corrected IMU')
    elif topic == '/odom':
        return _odom(msg)
    else:
        raise ValueError('unknown sensor')


@dataclass
class _Board:
    """Retain the exact odom message even if a later one arrives before pairing."""
    message: object = None
    seq: int = 0
    pose: tuple = ()
    moving: bool = False


@dataclass(frozen=True, slots=True)
class SensorSnapshot:
    """Monotonic seconds for the oldest sensor and the matched wheel group."""
    stamp: float
    feedback_stamp: float
    voltage: float
    raw_near_hits: int
    stopped: bool
    odom_gid: bytes


class LiveSensors:
    """One serialized session with operator-provisioned, per-topic GIDs.

    The caller supplies original publisher counters. Any malformed, delayed
    or missing report invalidates the session. A near ray remains a veto
    even if another scan arrives before the owner checks the observation.
    """

    def __init__(self, sources):
        from mission_manager.stop_window import _quiet_pose
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import BatteryState, Imu, JointState, LaserScan

        if (type(sources) is not dict or sources.keys() != REQUIRED
                or any(type(g) is not bytes or len(g) not in (16, 24) or not any(g)
                       for g in sources.values())
                or len(set(sources.values())) != len(sources)):
            raise ValueError('expected one known publisher per required topic')
        self._sources = sources.copy()
        self._quiet_pose = _quiet_pose
        self._types = {'/scan': LaserScan, '/battery_state': BatteryState,
                       '/joint_states': JointState, '/moveit/imu_corrected': Imu, '/odom': Odometry}
        self._window = SensorWindow()
        self._pending = {}
        self._odom = self._message = self._voltage = None
        self._ready = self._quiet = False
        self._near = 0
        self._failed = False

    def _stage(self, topic, msg, stamp, sequence, value, steady_ns):
        # SensorWindow verifies counters/order, limits outstanding stamps to
        # 32 and checks the previous completed tuple's age before replacement.
        if not self._ready:
            self._odom = None
        part = self._pending.setdefault(stamp, _Board())
        if topic == '/odom':
            part.message, part.seq, part.pose = deepcopy(msg), sequence, value
            part.moving |= self._quiet_pose(msg) is None
        elif topic == '/joint_states':
            part.moving |= any(msg.velocity)
        reference = self._window.matched_ns(stamp)
        if reference is None:
            return
        if self._ready:
            raise ValueError('previous completed pair was not consumed')
        self._pending = {k: v for k, v in self._pending.items() if k > stamp}
        self._odom = part.seq, _seconds(reference, steady_ns), part.pose
        self._message = part.message, self._sources['/odom']
        self._quiet = not part.moving
        self._ready = True

    def observe(self, topic, msg, publisher_gid, sequence, wall_ns, steady_ns):
        if self._failed:
            return False
        try:
            if (type(topic) is not str or topic not in REQUIRED or type(sequence) is not int
                    or not 1 <= sequence < 2**64 - 1):
                raise ValueError('unknown topic or missing publisher counter')
            _source(msg, self._types[topic], publisher_gid, self._sources[topic], wall_ns, steady_ns)
            stamp = stamp_ns(msg)
            if stamp < 1_000_000_000 or not self._window.observe(
                    topic, stamp, wall_ns, steady_ns, sequence=sequence):
                raise ValueError('invalid stream time')
            value = sensor_value(topic, msg)
            if topic == '/scan':
                self._near = max(self._near, value)
            elif topic == '/battery_state':
                self._voltage = value
            elif topic in PAIRED:
                self._stage(topic, msg, stamp, sequence, value, steady_ns)
            return True
        except (AttributeError, TypeError, ValueError, OverflowError):
            self._failed = True
            return False

    def odometry(self):
        """Return the newest matched tuple only. Consumer checks age at use."""
        return None if self._failed or self._window.reason else self._odom

    def paired_ready(self):
        """One owner tick must consume this pair before the next one completes."""
        return self._ready and self.odometry() is not None

    def paired_message(self):
        """Only a newly completed triple may contribute one stop-window sample."""
        if not self.paired_ready():
            return None
        result, self._message = self._message, None
        return result

    def _stopped(self):
        return (self.odometry() is not None and self._quiet
                and not any(p.moving for p in self._pending.values()))

    def consume_startup(self, wall_ns, steady_ns):
        """Consume an early wheel group only while the initial scan/battery is absent."""
        if (not self.paired_ready() or self._window.oldest_ns(wall_ns, steady_ns) is not None
                or self._window.reason):
            raise ValueError('cannot discard a complete, expired or failed frame')
        self._ready = False
        self._message = None

    def snapshot(self, wall_ns, steady_ns) -> SensorSnapshot | None:
        """Read the current frame before restrict() without consuming it."""
        if not self.paired_ready() or self._voltage is None:
            return None
        oldest = self._window.oldest_ns(wall_ns, steady_ns)
        if oldest is None:
            return None
        try:
            stamp = _seconds(oldest, steady_ns)
        except ValueError:
            return None
        return SensorSnapshot(stamp, self._odom[1], self._voltage, self._near,
                              self._stopped(), self._sources['/odom'])

    def restrict(self, observation, wall_ns, steady_ns):
        self._ready = False
        self._message = None
        obs = self._window.restrict(observation, wall_ns, steady_ns)
        if not self._stopped():
            obs = replace(obs, stopped=False)
        if (self._failed or self._voltage is None or not _number(obs.voltage)
                or not 11.20 <= obs.voltage <= 13. or type(obs.raw_near_hits) is not int
                or obs.raw_near_hits < 0 or type(obs.odom_gid) is not bytes
                or obs.odom_gid != self._sources['/odom']):
            return replace(obs, hw_ready=False)
        return replace(obs, voltage=min(obs.voltage, self._voltage),
                       raw_near_hits=max(obs.raw_near_hits, self._near))
