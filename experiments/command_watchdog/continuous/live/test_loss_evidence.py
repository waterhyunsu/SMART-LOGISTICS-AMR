"""No serial port or ROS graph. Separate link loss, host stop and board stop."""
import struct

import pytest

from experiments.command_watchdog.mock_opencr import MockOpenCR
from experiments.command_watchdog.continuous.live.test_stationary_timeout import Device


@pytest.mark.parametrize("firmware", [False, True])
@pytest.mark.parametrize("command", [(3, 0), (0, 10), (3, -4)])
def test_lost_link_flag_alone_cannot_establish_braking(monkeypatch, firmware, command):
    """Identical disconnected readouts can accompany opposite wheel outcomes."""
    now = [1.]
    monkeypatch.setattr("time.monotonic", lambda: now[0])
    board = MockOpenCR(model_heartbeat=firmware, waffle_geometry=True)
    board._start = 0
    board._updated = now[0]

    def sample():
        board._handle(2, struct.pack("<HH", 0, 174))
        return (board._memory[15], board.wheels[-1][1:],
                struct.unpack_from("<ii", board._memory, 136))

    board._handle(3, struct.pack("<HB", 19, 1))
    board._handle(3, struct.pack("<Hi16xi", 150, *command))
    now[0] = 1.49
    link, speed, _ = sample()
    assert link and all(speed)
    now[0] = 1.5
    link, speed, ticks = sample()
    assert not link
    assert (speed == (0, 0)) == firmware
    now[0] = 1.75
    link, speed, later = sample()
    assert not link and (later == ticks) == firmware
    assert len(board.commands) == 1  # Host never wrote zero.
    assert board.firmware_stops == ([1.5] if firmware else [])
    board._handle(3, struct.pack("<HB", 19, 2))
    link, speed, _ = sample()
    assert link and (speed == (0, 0)) == firmware


@pytest.mark.parametrize("address,reason", [
    (128, "nonzero state"), (132, "nonzero state"),
    (136, "encoder excursion"), (140, "encoder excursion"),
    (150, "nonzero state"), (170, "nonzero state"),
    (19, "reconnect without owner"),
])
def test_last_post_loss_sample_still_matters(address, reason):
    """A late anomaly cannot be hidden by nineteen preceding quiet samples."""
    class LateFault(Device):
        disconnected = 0

        def read(self):
            image = super().read()
            if self.writes and not image[15]:
                self.disconnected += 1
                if self.disconnected == 21:  # first loss plus 20 checks
                    self.r[address] ^= 4
                    return bytes(self.r)
            return image

    device = LateFault()
    with pytest.raises(ValueError, match=reason):
        device.trial()
    assert len(device.writes) == 6
