"""Stationary yaw update for a level, differential-drive Waffle Pi.

Preserve the moving IMU increments. Only learn the change of yaw offset
during a confirmed wheel stop. Never overwrite the input message.
"""
from collections import deque
from copy import deepcopy
from math import atan2, cos, hypot, isfinite, pi, remainder, sin

WHEELS = ('wheel_left_joint', 'wheel_right_joint')


def stamp_ns(msg):
    t = msg.header.stamp
    if (type(t.sec) is not int or type(t.nanosec) is not int or
            not 0 <= t.sec < 2**31 or not 0 <= t.nanosec < 1_000_000_000):
        raise ValueError("invalid stamp")
    return t.sec * 1_000_000_000 + t.nanosec


def heading(q):
    return atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))


class StationaryYaw:
    """One uninterrupted sensor epoch. No deadband on moving integration."""

    def __init__(self):
        self._samples = deque()
        self._wheel_bounds = None
        self._settling = False
        self._prev = None
        self.still = False
        self.offset = 0.0
        self.fault = None

    def update(self, ns, angle, positions, velocities, gyro, acceleration):
        if self.fault:
            raise ValueError(self.fault)
        if (type(ns) is not int or len(positions) != 2 or len(velocities) != 2 or len(gyro) != 3
                or not all(isfinite(v) for v in (angle, *positions, *velocities,
                                                  *gyro, acceleration)) or ns <= 0):
            raise ValueError("invalid yaw sample")
        previous = self._prev
        if previous is not None and ns <= previous[0]:
            raise ValueError("duplicate or out of order")
        delta = 0.0
        if previous is not None:
            dt = (ns - previous[0]) * 1e-9
            delta = remainder(angle - previous[1], 2*pi)
            if dt > 0.25 or abs(delta) > 4.0*dt + .01:
                self.fault = "timing gap or heading jump: start a new stationary session"
                self.still = False
                raise ValueError(self.fault)
        self._prev = (ns, angle)
        # Two encoder ticks peak-to-peak on this platform, not a per-step
        # tolerance. Continuous slow rolling must eventually exit the gate.
        quiet = (max(map(abs, velocities)) < .001 and
                 max(map(abs, gyro)) < .008 and 9.0 < acceleration < 11.1 and
                 (previous is None or abs(delta) <= .010 * dt))
        history = self._samples
        if not quiet:
            history.clear()
            self._wheel_bounds = None
            self._settling = False
        else:
            # Retain the encoder extrema for the entire candidate stop. A
            # sliding 2 s wheel window can indefinitely conceal slow creep.
            previous_bounds = self._wheel_bounds
            if previous_bounds is None:
                self._wheel_bounds = [(p, p) for p in positions]
            else:
                self._wheel_bounds = [
                    (min(lo, p), max(hi, p))
                    for (lo, hi), p in zip(self._wheel_bounds, positions)
                ]
            history.append((ns, angle))
            while len(history) > 1 and ns - history[1][0] >= 2_000_000_000:
                history.popleft()
            if any(hi - lo > .0032 for lo, hi in self._wheel_bounds):
                self._settling = True
                self._wheel_bounds = [(p, p) for p in positions]
                history.clear()
            elif ((self._settling and previous_bounds != self._wheel_bounds)
                  or abs(remainder(angle-history[0][1], 2*pi)) > .0032):
                # After ambiguous creep, each new encoder extreme restarts
                # the dwell. Bounded tick noise eventually settles.
                history.clear()
        self.still = bool(history and ns - history[0][0] >= 2_000_000_000)
        if self.still:
            self._settling = False
            self.offset = remainder(self.offset - delta, 2*pi)
        return self.offset


def correct_imu(state, imu, joint):
    """Correct yaw about world Z, retaining roll, pitch, stamp and frame."""
    ns = stamp_ns(imu)
    if (ns != stamp_ns(joint) or imu.header.frame_id != 'imu_link' or
            joint.header.frame_id != 'base_link'):
        raise ValueError("expected matching Waffle Pi sensor frames and stamps")
    if (any(joint.name.count(k) != 1 for k in WHEELS) or
            len(joint.name) != len(joint.position) or len(joint.name) != len(joint.velocity)):
        raise ValueError("missing or duplicated wheel data")
    indexes = [joint.name.index(k) for k in WHEELS]
    q = imu.orientation
    if not .998 <= hypot(q.x, q.y, q.z, q.w) <= 1.002:
        raise ValueError("invalid orientation")
    for cov in (imu.orientation_covariance, imu.angular_velocity_covariance,
                imu.linear_acceleration_covariance):
        if len(cov) != 9 or not all(map(isfinite, cov)) or any(cov[i] < 0 for i in (0, 4, 8)):
            raise ValueError("invalid covariance or unavailable IMU data")
    w, a = imu.angular_velocity, imu.linear_acceleration
    offset = state.update(ns, heading(q),
                          tuple(joint.position[i] for i in indexes),
                          tuple(joint.velocity[i] for i in indexes),
                          (w.x, w.y, w.z), hypot(a.x, a.y, a.z))
    out = deepcopy(imu)
    c, s = cos(offset / 2), sin(offset / 2)
    out.orientation.x = c*q.x - s*q.y
    out.orientation.y = c*q.y + s*q.x
    out.orientation.z = c*q.z + s*q.w
    out.orientation.w = c*q.w - s*q.z
    if state.still:
        out.angular_velocity.z = 0.0
    return out
