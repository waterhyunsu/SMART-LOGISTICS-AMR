"""Local clocks and callbacks only, no ROS node or robot."""
from dataclasses import replace

import pytest

from .field_replay import ClockWindow, DEADLINE_NS, PAIRED, REQUIRED, SensorWindow
from .test_navigation import Trial, initial_observation


MS = 1_000_000
WALL = 1_800_000_000_000_000_000
MONO = 10_000_000_000


def batch(window, delta=0, *, seq=1, skip=()):
    for topic in sorted(REQUIRED - set(skip)):
        assert window.observe(topic, WALL + delta, WALL + delta, MONO + delta, sequence=seq)


def probe(start=0, *, seq=1):
    t = WALL + start
    return (seq, t, t + 2*MS, t + 3*MS, t + 5*MS, MONO + start, MONO + start + 5*MS)


def test_exact_tuple_retains_earliest_receipt_age_even_under_interleaving():
    window = SensorWindow()
    for topic in sorted(REQUIRED - {'/odom'}):
        assert window.observe(topic, WALL, WALL + 3*MS, MONO + 3*MS, sequence=1)
    assert window.oldest_ns(WALL + 4*MS, MONO + 4*MS) is None
    # A new wheel callback does not overwrite the pending older wheel sample.
    batch(window, 50*MS, seq=2, skip=['/odom', '/moveit/imu_corrected'])
    assert window.observe('/odom', WALL, WALL + 80*MS, MONO + 80*MS, sequence=1)
    assert window.oldest_ns(WALL + 85*MS, MONO + 85*MS) == MONO
    for t in ('/odom', '/moveit/imu_corrected'):
        assert window.observe(t, WALL + 50*MS, WALL + 90*MS, MONO + 90*MS, sequence=2)
    assert window.oldest_ns(WALL + 91*MS, MONO + 91*MS) == MONO + 50*MS


def test_unmatched_source_after_start_latches_fault():
    window = SensorWindow()
    batch(window)
    batch(window, 40*MS, seq=2, skip=['/odom'])
    assert not window.observe('/odom', WALL + 41*MS, WALL + 42*MS, MONO + 42*MS, sequence=2)
    assert window.reason == 'skipped feedback stamp'
    assert window.oldest_ns(WALL + 42*MS, MONO + 42*MS) is None


@pytest.mark.parametrize('topic', sorted(REQUIRED))
def test_loss_of_each_channel_cannot_be_repaired_by_late_sample(topic):
    window = SensorWindow()
    batch(window)
    batch(window, 50*MS, seq=2, skip=[topic])
    assert window.oldest_ns(WALL + DEADLINE_NS - 1, MONO + DEADLINE_NS - 1) == MONO
    assert not window.observe(topic, WALL + 50*MS, WALL + DEADLINE_NS, MONO + DEADLINE_NS,
                              sequence=2)
    assert window.oldest_ns(WALL + DEADLINE_NS, MONO + DEADLINE_NS) is None


@pytest.mark.parametrize('wall,steady', [(180, 170), (170, 180), (-1, 1), (1, -1)])
def test_independent_expiry_or_regression(wall, steady):
    window = SensorWindow()
    batch(window)
    assert window.oldest_ns(WALL + wall*MS, MONO + steady*MS) is None
    assert window.reason


@pytest.mark.parametrize('seq', [True, 2., -1, 0, 1, 3, None])
def test_missing_or_repeated_source_sequence(seq):
    window = SensorWindow()
    batch(window)
    assert not window.observe('/scan', WALL + MS, WALL + MS, MONO + MS, sequence=seq)
    assert not window.observe('/scan', WALL + 2*MS, WALL + 2*MS, MONO + 2*MS, sequence=2)


@pytest.mark.parametrize('stamp', [WALL, WALL - 1, WALL + MS + 1, True, float('nan')])
def test_invalid_future_or_reused_source_time(stamp):
    window = SensorWindow()
    batch(window)
    assert not window.observe('/scan', stamp, WALL + MS, MONO + MS, sequence=2)


def test_ages_initially_charged_and_never_obscured_by_newer_input():
    window = SensorWindow()
    for topic in sorted(REQUIRED):
        assert window.observe(topic, WALL, WALL + 60*MS, MONO, sequence=0)
    assert window.oldest_ns(WALL + 62*MS, MONO + 119*MS) == MONO - 60*MS
    assert window.oldest_ns(WALL + 63*MS, MONO + 120*MS) is None


def test_clock_window_two_legs_bound_and_expiry():
    clock = ClockWindow()
    assert clock.oldest_ns(WALL, MONO) is None
    assert clock.observe(*probe())
    assert clock.offset_bounds_ns == (-2*MS, 2*MS)
    assert clock.oldest_ns(WALL + 179*MS, MONO + 179*MS) == MONO
    assert clock.oldest_ns(WALL + 180*MS, MONO + 180*MS) is None
    assert not clock.observe(*probe(190*MS, seq=2))


@pytest.mark.parametrize('index,change', [
    (0, -1), (0, 1), (2, -3*MS), (3, -2*MS), (3, 3*MS), (4, 5*MS), (6, 5*MS),
])
def test_clock_replay_reverse_future_or_step(index, change):
    clock = ClockWindow()
    assert clock.observe(*probe())
    data = list(probe(50*MS, seq=2))
    data[index] += change
    assert not clock.observe(*data)
    assert clock.oldest_ns(WALL + 60*MS, MONO + 60*MS) is None


def test_clock_observations_rejected_at_exact_command_age_limit():
    clock = ClockWindow()
    assert not clock.observe(1, WALL, WALL + 150*MS, WALL + 151*MS,
                             WALL + 152*MS, MONO, MONO + 152*MS)
    assert clock.reason == 'future, reversed or expired transmission'


def test_windows_only_restrict_existing_evidence():
    obs = initial_observation(10.05, 'test', (0., 0., 0.))
    window, clock = SensorWindow(), ClockWindow()
    batch(window)
    assert clock.observe(*probe())
    when = WALL + 50*MS, MONO + 50*MS
    for gate in (clock, window):
        assert gate.restrict(obs, *when) == replace(obs, stamp=10.)
        older = replace(obs, stamp=9.95, hw_ready=False, clock_ok=False, raw_near_hits=1)
        assert gate.restrict(older, *when) == older
        assert not gate.restrict(replace(obs, stamp=10.06), *when).valid(10.05, 'test')
    diagnostic = SensorWindow()
    batch(diagnostic, seq=None)
    assert diagnostic.oldest_ns(*when) == MONO
    assert not diagnostic.restrict(obs, *when).hw_ready


def test_positive_clock_uncertainty_cannot_make_a_held_robot_sample_younger():
    obs = initial_observation(10., 'test', (0., 0., 0.))
    window, clock = SensorWindow(), ClockWindow()
    batch(window)
    assert not clock.restrict_robot(obs, WALL, MONO).clock_ok
    assert clock.observe(1, WALL, WALL + 20*MS, WALL + 21*MS, WALL + 23*MS,
                         MONO, MONO + 23*MS)
    assert clock.observe(*probe(100*MS, seq=2))
    # The latest round trip has a 2ms upper offset. The earlier 20ms
    # uncertainty still applies to the held sample acquired at t=10.
    when = WALL + 159*MS, MONO + 159*MS
    held = window.restrict(replace(obs, stamp=10.159), *when)
    charged = clock.restrict_robot(held, *when)
    assert charged.stamp == 9.98 and clock.restrict(charged, *when).valid(10.159, 'test')
    assert not clock.restrict_robot(replace(held, stamp=10.16), *when).clock_ok
    assert not clock.restrict_robot(replace(held, clock_ok=False), *when).clock_ok
    assert not clock.restrict_robot(held, WALL + 160*MS, MONO + 160*MS).clock_ok


@pytest.mark.parametrize('loss', [None, 'clock', *sorted(PAIRED), '/scan', '/battery_state'])
def test_owner_revokes_on_mid_leg_loss_and_stays_locked(tmp_path, loss):
    trial = Trial(tmp_path / 'commands.db')
    try:
        trial.start()
        start = trial.ns() - MONO
        clock, sensors = ClockWindow(), SensorWindow()
        for i in range(1, 7):
            delta = start + i * 50*MS
            if loss != 'clock' or i == 1:
                clock.observe(*probe(delta, seq=i))
            for topic in sorted(REQUIRED):
                if topic != loss or i == 1:
                    sensors.observe(topic, WALL + delta + 5*MS, WALL + delta + 5*MS,
                                    MONO + delta + 5*MS, sequence=i)
            now = delta + 5*MS
            trial.now = (MONO + now) / 1e9
            obs = replace(trial.data, stamp=trial.now, goal_id=trial.driver.goal,
                          stopped=False, no_active_goal=False)
            when = WALL + now, MONO + now
            obs = clock.restrict_robot(sensors.restrict(obs, *when), *when)
            trial.app.step(clock.restrict(obs, *when))
            if i == 1 or loss is None:
                assert trial.app.get('S1')['state'] == 'NAVIGATING'
        if loss is None:
            assert not trial.nav.canceled and not trial.driver.revoked
            return
        assert trial.app.get('S1')['state'] == 'REVIEW'
        assert trial.driver.revoked == [trial.nav.goal_id] and trial.nav.canceled
        trial.tick()
        assert trial.app.get('S1')['state'] == 'REVIEW' and len(trial.nav.sent) == 1
    finally:
        trial.app.close()
