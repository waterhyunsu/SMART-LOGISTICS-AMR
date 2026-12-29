"""Single-owner Linux socketpair adapter for a co-located LegWorker.

Only the supervisor supplies the connected endpoint. No network listener,
velocity, source rewriting, remote approval or reconnection.
"""
import math
import socket
import time

from .planned_driver import Feedback


class LocalWatchdog:
    def __init__(self, channel, *, mode):
        if (mode not in ('REAL', 'BENCH') or channel.family != socket.AF_UNIX
                or channel.type != socket.SOCK_SEQPACKET):
            raise ValueError('expected a dedicated local packet socket')
        channel.getpeername()
        self._channel, self._mode = channel, mode
        self._binding = None
        self._revoked = self._confirmed = False
        self._seq = self._last_read = self._last_checked = 0
        self._early_zero_ns = 0  # Set only by the verified extended REAL receipt.

    @property
    def mode(self):
        return self._mode

    def close(self):
        self._channel.close()
        self._binding = None
        self._revoked = True
        return False

    def _request(self, msg):
        deadline = time.monotonic() + .075
        try:
            data = msg.encode('ascii')
            if self._channel.send(data, socket.MSG_DONTWAIT) != len(data):
                raise ValueError
            self._channel.settimeout(max(0., deadline - time.monotonic()))
            packet = self._channel.recv(513)
            if not 0 < len(packet) <= 512 or time.monotonic() >= deadline:
                raise ValueError
            return packet.decode('ascii')
        except (OSError, ValueError):
            self.close()
            return ''

    def bind(self, binding):
        leg = binding.leg
        if self._binding or self._revoked:
            return self.close()
        msg = (f'bind {self.mode} {leg.goal_id} {binding.status_gid.hex()} '
               f'{leg.plan_id} {leg.revision} {leg.planned_m!r} '
               f'{leg.distance_m!r} {leg.duration_s}')
        if self._request(msg) != 'bound ' + self.mode:
            return self.close()
        self._binding = binding
        return True

    def _poll(self, binding, seq, msg):
        if (not self._binding or binding != self._binding
                or type(seq) is not int or seq != self._seq + 1):
            self.close()
            return None
        try:
            state, number, zero, read, checked = self._request(msg).split()
            number, zero, read, checked = map(int, (number, zero, read, checked))
            now = time.monotonic_ns()
            early = (state == 'stopping' and self.mode == 'REAL' and not self._revoked
                     and msg.startswith('tick ') and 0 < zero == checked == self._early_zero_ns)
            if (number != seq or (not early and state not in ('pending', 'confirmed'))
                    or not self._last_read < read <= checked <= now < read + 180_000_000
                    or checked <= self._last_checked or not 0 <= zero <= checked
                    or (not self._revoked and zero and not early)
                    or (self._early_zero_ns and zero != self._early_zero_ns)
                    or (state == 'confirmed' and not 0 < zero < read)
                    or (self._confirmed and state != 'confirmed')):
                raise ValueError
        except ValueError:
            self.close()
            return None
        self._seq, self._last_read, self._last_checked = seq, read, checked
        self._confirmed = state == 'confirmed'
        return Feedback(binding, seq, checked / 1e9, state, zero, read, checked)

    def exchange(self, heartbeat):
        if self._revoked or not math.isfinite(heartbeat.stamp):
            self.close()
            return None
        stamp = round(heartbeat.stamp * 1e9)
        return self._poll(heartbeat.binding, heartbeat.seq,
                          f'tick {heartbeat.seq} {stamp} {heartbeat.remaining_m!r}')

    def revoke(self, goal_id):
        if not self._binding or goal_id != self._binding.leg.goal_id:
            self.close()
            return
        if not self._revoked:
            self._revoked = True
            try:
                if self._channel.send(b'revoke', socket.MSG_DONTWAIT) != 6:
                    self.close()
            except OSError:
                self.close()

    def stopped(self, binding, seq):
        if not self._revoked:
            self.close()
            return None
        return self._poll(binding, seq, f'stop {seq}')

    def release(self, binding):
        ok = bool(self._binding and binding == self._binding and self._revoked
                  and self._confirmed and self._request(f'release {self._seq}') == 'released')
        self.close()
        return ok


def inspect_stationary(channel, *, mode):
    """No goal binding or stop confirmation. Consume and retire this socket."""
    port = LocalWatchdog(channel, mode=mode)
    last = board = 0
    volts, gaps = [], []
    try:
        for seq in range(1, 121):
            sent = time.monotonic_ns()
            fields = port._request(f'inspect {mode} {seq}').split()
            if len(fields) != 6 or fields[:3] != ['idle', mode, str(seq)]:
                raise ValueError('missing stationary response')
            stamp, ms, cv = map(int, fields[3:])
            now = time.monotonic_ns()
            if (not sent <= stamp <= now < stamp + 75_000_000 or not 1120 <= cv <= 1300
                    or last and not (0 < stamp-last < 180_000_000 and 0 < ms-board < 180)):
                raise ValueError('invalid stationary observation')
            if last:
                gaps.append(ms-board)
            last, board = stamp, ms
            volts.append(cv)
            time.sleep(.045)
        return len(volts), min(volts), max(volts), max(gaps)
    finally:
        port.close()
