import math

from amr_navigation.turn_log import totals

MS = 1_000_000


def test_half_turn_with_overshoot():
    # rotate pi + 0.1 at 0.1 rad/s then back 0.1
    s, t, yaw = [], 0, 0.0
    for _ in range(int((math.pi + 0.1) / 0.0033)):
        s.append((t, yaw, 0.1)); t += 33 * MS; yaw += 0.0033
    for _ in range(int(0.1 / 0.0033)):
        s.append((t, yaw, -0.1)); t += 33 * MS; yaw -= 0.0033
    r = totals([(a, math.atan2(math.sin(y), math.cos(y)), w) for a, y, w in s])
    assert 3.3 < r['turn_yaw_rad'] < 3.4 and r['extra_rad'] > 0.15
    assert abs(r['net_yaw_change_rad']) > 3.0 and not r['problems']


def test_too_few_samples():
    assert totals([(0, 0.0, 0.0)])['problems']
