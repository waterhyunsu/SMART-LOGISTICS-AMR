"""Virtual guarded writer for integration tests only. No device or ROS access."""
import json
import os
from pathlib import Path
import select
import subprocess
import threading
import time

from .planned_driver import Feedback


def build(folder):
    source = Path(__file__).resolve().parents[2]/'command_watchdog/continuous/leg_bench.cpp'
    binary = folder/'leg_bench'
    subprocess.run(['g++', '-std=c++17', '-pthread', '-Wall', '-Wextra', '-Werror', '-pedantic',
                    str(source), '-o', str(binary)], check=True, timeout=60)
    return binary


class MemoryWatchdog:
    """One owner reads replies. Revoke can interrupt without waiting for one."""
    mode = 'BENCH'
    _timeout = .15  # host seconds, independent of both virtual clocks
    _limit = 2048

    def __init__(self, binary, clock):
        self._binary, self._clock = binary, clock
        self._proc = self._binding = None
        self._tx = threading.Lock()
        self.last = None
        self.revoked = False

    def bind(self, binding):
        if self._proc:
            return False
        leg = binding.leg
        self._proc = subprocess.Popen(
            [str(self._binary), '--leg', leg.goal_id, binding.status_gid.hex(),
             leg.plan_id, leg.revision, repr(leg.planned_m)],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0)
        os.set_blocking(self._proc.stdin.fileno(), False)
        os.set_blocking(self._proc.stdout.fileno(), False)
        self._binding, self.revoked, self._failed = binding, False, False
        self._first_stop = None
        self._next = 1
        self.last = None
        return True

    def _write(self, request):
        # One atomic nonblocking write, including for asynchronous revoke.
        data = (request+'\n').encode('ascii')
        deadline = time.monotonic() + self._timeout
        if len(data) > 256 or os.write(self._proc.stdin.fileno(), data) != len(data):
            raise OSError('invalid virtual watchdog write')
        return deadline

    def _read(self, deadline):
        # A ready pipe may contain only part of a line. Keep one absolute
        # deadline through all fragments and reject EOF or extra replies.
        fd = self._proc.stdout.fileno()
        data = bytearray()
        while len(data) < self._limit:
            left = deadline - time.monotonic()
            if left <= 0 or not select.select([fd], [], [], left)[0]:
                raise TimeoutError('stalled virtual watchdog')
            part = os.read(fd, self._limit-len(data))
            if not part:
                break
            data.extend(part)
            if b'\n' in part:
                if time.monotonic() >= deadline:
                    raise TimeoutError('late virtual watchdog reply')
                if data.count(b'\n') == 1 and data.endswith(b'\n'):
                    return json.loads(data)
                break
        raise ValueError('invalid virtual watchdog reply')

    def _poll(self, request, binding, seq):
        with self._tx:
            if (self._proc is None or self._binding != binding or self._failed
                    or self.revoked != (request == 'revoke')):
                return None
            if type(seq) is not int or seq != self._next:
                self._failed = True
                return None
            self._failed = True  # no retry or release after any failed exchange
            deadline = self._first_stop or self._write(request)
            self._first_stop = None
        answer = self._read(deadline)
        leg = binding.leg
        if (self.revoked != (request == 'revoke') or answer['motion_authorized'] is not False
                or answer['goal_id'] != leg.goal_id
                or answer['status_gid'] != binding.status_gid.hex()
                or answer['plan_id'] != leg.plan_id or answer['revision'] != leg.revision
                or type(answer['tick']) is not int or answer['tick'] != seq
                or self.revoked and (answer['linear_cm_s'] or answer['angular_centirad_s'])):
            return None
        report = Feedback(binding, seq, self._clock(), answer['state'], answer['zero_ack_at'],
                          answer['last_read_at'], answer['checked_at'])
        self.last = answer
        self._next += 1
        self._failed = False
        return report

    def exchange(self, heartbeat):
        if self.revoked:
            return None
        v, w = heartbeat.issued
        return self._poll(f'tick {heartbeat.remaining_m!r} {v!r} {w!r}',
                          heartbeat.binding, heartbeat.seq)

    def revoke(self, goal_id):
        with self._tx:
            if (self._proc and self._binding and self._binding.leg.goal_id == goal_id
                    and not self.revoked):
                self.revoked = True
                try:
                    self._first_stop = self._write('revoke')
                except OSError:
                    self._failed = True
                    raise

    def stopped(self, binding, seq):
        return self._poll('revoke', binding, seq) if self.revoked else None

    def release(self, binding):
        return bool(self.revoked and self._binding == binding and not self._failed and self.last
                    and self.last['state'] == 'confirmed' and self.close() == 0)

    def close(self):
        with self._tx:
            proc, self._proc = self._proc, None
        if proc is not None:
            try:
                proc.stdin.close()
                return proc.wait(timeout=1)
            finally:
                if proc.poll() is None:
                    proc.kill()
                    proc.wait()
                proc.stdout.close()
