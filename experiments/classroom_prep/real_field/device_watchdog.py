"""One co-located REAL reservation, with an independent local proof channel.

Only the trusted owner may pass restricted observations. A web reservation,
an executing action and a valid observation never imply a motor grant.
"""
from dataclasses import replace
import os
import re
import socket
import time

from mission_manager.navigation_commands import MockGoal

from .budget_bench import LegBudget, _fresh as source_fresh, _ns, estimate
from .local_watchdog import LocalWatchdog
from .navigation import Observation, _valid_gid
from .planned_driver import Binding, Heartbeat


def _fresh(stamp, now):
    return 0 < stamp <= now < stamp + 100_000_000


def _id(value):
    return type(value) is str and re.fullmatch('[0-9a-f]{32}', value) and int(value, 16)


class DeviceWatchdog(LocalWatchdog):
    """Serialized owner API. One socketpair for exchanges, another for proofs."""

    requires_executing = True

    def __init__(self, channel, proof_channel, *, direct=False, onboard=False):
        super().__init__(channel, mode='REAL')
        if (proof_channel.family != socket.AF_UNIX or proof_channel.type != socket.SOCK_SEQPACKET
                or os.path.samestat(os.fstat(channel.fileno()), os.fstat(proof_channel.fileno()))):
            raise ValueError('expected a separate local packet socket for proofs')
        proof_channel.getpeername()
        if type(direct) is not bool or type(onboard) is not bool or (onboard and not direct):
            raise ValueError('expected a fixed proof format')
        self._direct, self._onboard = direct, onboard
        self._lifecycle_ns = None
        self._wheel_ns = None
        self._proof_channel = proof_channel
        self._ticket = self._obs = None
        self._sensor_types = None
        self._output = None
        self._input_ready = False
        self._used = self._live = self._granted = False
        self._offset = self._grant_ns = 0

    def close(self):
        self._proof_channel.close()
        self._obs = self._output = None
        self._grant_ns = 0
        return super().close()

    def output(self):
        """Most recent verified zero or acknowledged command, never Nav2 intent."""
        try:
            if not self._binding and self._output is None and self._sensor_types:
                label, stamp = self._request('idle').split()
                if label != 'idle':
                    raise ValueError('missing stationary evidence')
                self._output = int(stamp), (0., 0.)
            if not self._output or not _fresh(self._output[0], time.monotonic_ns()):
                raise ValueError('missing or stale command evidence')
            return self._output[0] / 1e9, self._output[1]
        except ValueError:
            self.close()
            raise

    def _request(self, msg):
        reply = super()._request(msg)
        if not msg.startswith(('tick ', 'stop ')):
            return reply
        try:
            status, seq, zero, read, checked, written, linear, turn, *extra = reply.split()
            self._input_ready = extra == ['armed_input']
            if extra and (not self._input_ready or not msg.startswith('tick ')
                          or self._granted or self._revoked):
                raise ValueError('unexpected motor prompt')
            stamp, x, w = map(int, (written, linear, turn))
            if (not int(read) <= stamp <= int(checked)
                    or not 0 <= x <= 3 or not -10 <= w <= 10
                    or ((self._revoked or not self._granted) and (x or w))
                    or (self._output and self._output[0] >= stamp)):
                raise ValueError('invalid writer receipt')
            if not self._revoked:
                first_zero = bool(self._output and any(self._output[1]) and not (x or w))
                if (first_zero != (status == 'stopping')
                        or first_zero and (not self._granted or not self._live or extra
                                           or not msg.startswith('tick ')
                                           or int(zero) != stamp or stamp != int(checked))):
                    raise ValueError('unverified early stop')
                if first_zero:
                    self._early_zero_ns = stamp
            self._output = stamp, (x/100., w/100.)
            return ' '.join((status, seq, zero, read, checked))
        except ValueError:
            self.close()
            return ''

    def receive_sensor(self, callback):
        """Consume one DDS take. Only this serialized owner drives the socket."""
        try:
            from experiments.command_watchdog.continuous.live import sensor_feed
            if self._sensor_types is None:
                self._sensor_types = sensor_feed.types(f75=self._direct)
                if self._binding or self._channel.send(b'sensors', socket.MSG_DONTWAIT) != 7:
                    raise ValueError('late or unavailable sensor link')
            return sensor_feed.receive(self._proof_channel, self._sensor_types, callback)
        except Exception:
            self.close()
            raise

    def _in_time(self, stamp, wheel, now, lifecycle_ns):
        if self._onboard:
            if type(lifecycle_ns) is not int or not _fresh(lifecycle_ns, now):
                return False
        elif lifecycle_ns is not None:
            return False
        if not self._direct:
            return wheel is None and _fresh(stamp, now)
        # Only the F75 owner supplies the exact acquisition time of the
        # matched board group. A new wheel never rejuvenates a held scan.
        return (type(wheel) is int and stamp <= wheel and _fresh(wheel, now)
                and source_fresh(now, stamp))

    def _current(self, now):
        return self._obs is not None and self._in_time(
            _ns(self._obs.stamp), self._wheel_ns, now, self._lifecycle_ns)

    def observe(self, obs, ticket, *, wheel_ns=None, lifecycle_ns=None):
        """Called after all field restrictions, before the same owner.step()."""
        if ticket is None and self._ticket is None:
            return True  # No reservation. No evidence is retained.
        now = time.monotonic_ns()
        if (self._channel.fileno() < 0 or type(ticket) is not MockGoal
                or not _id(ticket.goal_uuid) or type(obs) is not Observation
                or type(ticket.map_revision) is not str or not ticket.map_revision
                or not self._in_time(_ns(obs.stamp), wheel_ns, now, lifecycle_ns)
                or (self._lifecycle_ns is not None and lifecycle_ns < self._lifecycle_ns)
                or (self._direct and self._obs is not None and
                    (not self._current(now) or wheel_ns <= self._wheel_ns))
                or not obs.valid(now / 1e9, ticket.map_revision)
                or any(type(v) is not bool for v in
                       (obs.stopped, obs.no_pending_dispatch, obs.no_active_goal))
                or (self._ticket is not None and ticket != self._ticket)
                or (self._obs is not None and (
                    self._obs.odom_gid != obs.odom_gid or obs.stamp < self._obs.stamp))
                or (obs.goal_id != ticket.goal_uuid and not (
                    obs.goal_id is None and obs.idle() and (not self._live or self._revoked)))):
            return self.close()
        self._wheel_ns, self._lifecycle_ns = wheel_ns, lifecycle_ns
        self._obs, self._ticket, self._used = obs, ticket, False
        return True

    def pending_motor(self):
        """Offer a local prompt only after fresh stationary live exchanges."""
        now = time.monotonic_ns()
        if (self._channel.fileno() >= 0 and self._live and self._binding
                and self._input_ready and self._seq >= 3 and not self._revoked and not self._granted
                and not self._grant_ns and self._obs and self._obs.stopped is True
                and self._obs.goal_id == self._binding.leg.goal_id
                and self._current(now) and self._output
                and _fresh(self._output[0], now) and self._output[1] == (0., 0.)):
            return self._binding.leg.goal_id, self._binding.leg.plan_id
        return None

    def approve_motor(self, goal_id, plan_id):
        """Single local operator request. Only the next live tick can spend it."""
        now = time.monotonic_ns()
        if (not self._live or not self._binding or self._revoked or self._granted
                or self._grant_ns or goal_id != self._binding.leg.goal_id
                or plan_id != self._binding.leg.plan_id or not self._obs.stopped
                or not self._current(now)):
            return self.close()
        self._grant_ns = now
        return True

    def _proof(self, binding, phase, seq):
        now = time.monotonic_ns()
        if (not self._obs or type(binding) is not Binding or type(binding.leg) is not LegBudget
                or (phase != 'bind' and binding != self._binding)
                or self._ticket.goal_uuid != binding.leg.goal_id
                or self._ticket.map_revision != binding.leg.revision
                or (self._used and phase != 'release')
                or not self._current(now)):
            return self.close()
        stamp = _ns(self._obs.stamp)
        grant = 0
        if phase == 'tick':
            if self._obs.goal_id != binding.leg.goal_id:
                return self.close()
            if self._grant_ns:
                if not self._obs.stopped or not _fresh(self._grant_ns, now):
                    return self.close()
                grant, self._grant_ns, self._granted = self._grant_ns, 0, True
        suffix = f' {self._wheel_ns}' if self._direct else ''
        if self._onboard:
            suffix += f' {self._lifecycle_ns}'
        packet = (f'proof {binding.leg.goal_id} {binding.leg.plan_id} {phase} '
                  f'{seq} {stamp} {grant}{suffix}').encode('ascii')
        try:
            if self._proof_channel.send(packet, socket.MSG_DONTWAIT) != len(packet):
                return self.close()
        except OSError:
            return self.close()
        # Consecutive observations may share an older (still fresh) scan.
        # Consume one observe() per cycle without updating its source stamp.
        self._used = phase != 'bind'
        return True

    def bind(self, binding):
        if (self._binding or self._revoked or not self._obs or not self._obs.idle()
                or self._obs.goal_id is not None or type(binding) is not Binding
                or not _valid_gid(binding.status_gid) or type(binding.leg) is not LegBudget):
            return self.close()
        leg = binding.leg
        if (not _id(leg.plan_id) or leg.plan_id == leg.goal_id or type(leg.revision) is not str
                or not re.fullmatch(r'[a-zA-Z0-9_-]{1,128}', leg.revision)
                or type(leg.planned_m) not in (float, int) or not .16 < leg.planned_m <= 5
                or (leg.distance_m, leg.duration_s) != estimate(leg.planned_m)):
            return self.close()
        return self._proof(binding, 'bind', 0) and super().bind(binding)

    def _beat(self, beat, offset):
        return (not self._revoked and type(beat) is Heartbeat and self._binding
                and beat.binding == self._binding and type(beat.seq) is int
                and beat.seq == self._seq + 1 + offset
                and _fresh(_ns(beat.stamp), time.monotonic_ns())
                and type(beat.issued) is tuple and len(beat.issued) == 2
                and all(type(v) in (float, int) and -limit <= v <= limit
                        for v, limit in zip(beat.issued, (.03, .10)))
                and type(beat.remaining_m) in (float, int) and 0 <= beat.remaining_m <= 5)

    def preflight(self, beat):
        if (self._live or not self._beat(beat, 0) or beat.issued != (0., 0.)
                or not self._obs.stopped):
            self.close()
            return None
        if not self._proof(beat.binding, 'preflight', beat.seq):
            return None
        report = self._poll(beat.binding, beat.seq, f'preflight {beat.seq}')
        if report:
            self._output = report.read_ns, (0., 0.)
        return report

    def exchange(self, beat):
        if self._early_zero_ns:
            self.close()
            return None
        if not self._live:
            if not self._seq or not self._binding:
                self.close()
                return None
            # Keep the monotonic read / report fences across the transition.
            self._offset, self._seq = self._seq, 0
            self._live = True
        if not self._beat(beat, self._offset) or (not self._granted and beat.issued != (0., 0.)):
            self.close()
            return None
        wire = beat.seq - self._offset
        if not self._proof(beat.binding, 'tick', wire):
            return None
        report = super().exchange(replace(beat, seq=wire))
        return replace(report, seq=beat.seq) if report else None

    def revoke(self, goal_id):
        self._grant_ns = 0
        super().revoke(goal_id)

    def stopped(self, binding, seq):
        if (not self._live or not self._revoked or type(seq) is not int
                or seq != self._offset + self._seq + 1):
            self.close()
            return None
        wire = seq - self._offset
        if not self._proof(binding, 'stop', wire):
            return None
        report = super().stopped(binding, wire)
        return replace(report, seq=seq) if report else None

    def release(self, binding):
        if (not self._live or not self._confirmed or not self._revoked
                or not self._obs or not self._obs.idle()):
            return self.close()
        return self._proof(binding, 'release', self._seq) and super().release(binding)
