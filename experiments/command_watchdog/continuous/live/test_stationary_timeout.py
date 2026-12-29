import struct

import pytest

from experiments.command_watchdog.continuous.live.stationary_timeout import observe


class Device:
    def __init__(self, fault=''):
        self.fault = fault
        self.t = 1.
        self.r = bytearray(174)
        self.r[:8] = bytes.fromhex('00500200000005c8')
        self.r[148:150] = bytes([1, 1])
        self.r[19] = 254
        struct.pack_into('<i', self.r, 42, 1200)
        self.writes = []
        self.calls = 0

    def wait(self, duration):
        self.t += duration

    def peer(self):
        self.calls += 1
        self.wait(.105 if self.fault == 'late' else .01)
        return self.calls <= 6 or self.fault == 'live'

    def heartbeat(self, value):
        self.writes.append((self.t, value))
        if self.fault != 'bad_echo':
            self.r[19] = value

    def read(self):
        self.wait(.005)
        struct.pack_into('<I', self.r, 10, round(self.t*1000))
        if self.writes:
            delay = self.t - self.writes[-1][0]
            self.r[15] = int(delay < .51 or self.fault == 'stuck'
                             or self.fault == 'restart' and delay > .7)
        return bytes(self.r)

    def trial(self):
        return observe(self.read, self.heartbeat, self.peer, lambda: self.t, self.wait)


def test_timeout_and_counter_wrap():
    d = Device()
    result = d.trial()
    assert [v for _, v in d.writes] == [255, 0, 1, 2, 3, 4]
    assert result['connected_until_ms'] <= 510 <= result['down_by_ms']
    assert not result['motion_authorized'] and not result['braking_verified']


@pytest.mark.parametrize('fault,count', [('late', 0), ('bad_echo', 1), ('live', 6),
                                         ('stuck', 6), ('restart', 6)])
def test_interruption(fault, count):
    d = Device(fault)
    with pytest.raises(ValueError):
        d.trial()
    assert len(d.writes) == count


@pytest.mark.parametrize('address', [0, 6, 7, 14, 15, 18, 26, 27, 43, 59, 128, 132, 148, 149, 150, 173])
def test_no_pulse_on_invalid_start(address):
    d = Device()
    d.r[address] ^= 1
    with pytest.raises(ValueError):
        d.trial()
    assert not d.writes


def test_repeated_counter_and_reconnect_do_not_restore_velocity(monkeypatch):
    from experiments.command_watchdog.mock_opencr import MockOpenCR

    # Exercise the reference model deterministically, without opening a PTY.
    board = MockOpenCR(model_heartbeat=True)
    board._updated = 1.
    clock = [1.]
    monkeypatch.setattr('time.monotonic', lambda: clock[0])

    def write(address, payload):
        board._handle(3, struct.pack('<H', address) + payload)

    write(19, b'\x01')
    write(150, struct.pack('<i16xi', 3, 0))
    assert all(board._velocity)
    clock[0] = 1.45
    write(19, b'\x01')
    board._expire(1.499)
    assert all(board._velocity)
    board._expire(1.5)
    assert board._velocity == (0, 0)
    clock[0] = 1.7
    write(19, b'\x02')
    assert board._velocity == (0, 0)
    assert board.firmware_stops == [1.5]
