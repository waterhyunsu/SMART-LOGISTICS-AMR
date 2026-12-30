import math

from amr_navigation.initial_pose_check import compare, stopped

MS = 1_000_000


def odom(n, period_ms=33, moving_at=()):
    return [(i * period_ms * MS, 0.05 if i in moving_at else 0.0, 0.0) for i in range(n)]


def test_stop_requires_full_quiet_window():
    assert stopped(odom(80), 2.0)[0]
    assert not stopped(odom(40), 2.0)[0]                      # 1.3 s only
    assert not stopped(odom(80, moving_at={75}), 2.0)[0]
    gap = odom(80)
    gap[70:] = [(t + 300 * MS, v, w) for t, v, w in gap[70:]]
    assert 'gap' in stopped(gap, 2.0)[1]


def test_compare_limits_and_duplicates():
    target = (1.0, 2.0, 0.5)
    good = [(i, 1.005, 2.01, 0.52, 0.001, 0.001) for i in range(5)]
    r = compare(target, good)
    assert r['ok'] and all(s['ok'] for s in r['samples'])
    bad = good[:4] + [(9, 1.03, 2.0, 0.5, 0.001, 0.001)]
    assert not compare(target, bad)['ok']
    yaw_wrap = [(i, 1.0, 2.0, 0.5 + 2 * math.pi, 0.001, 0.001) for i in range(5)]
    assert compare(target, yaw_wrap)['ok']
    assert not compare(target, [(1, 1.0, 2.0, 0.5, 0.01, 0.001)])['ok']
    assert not compare(target, [(1, 1.0, 2.0, 0.5, 0.001, 0.001)] * 2)['ok']
    assert not compare(target, [])['ok']
