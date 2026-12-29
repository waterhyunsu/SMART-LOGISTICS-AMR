import json
from math import inf, nan
from types import SimpleNamespace

import pytest

from . import trial
from .session import Session, ZERO


def inputs(s, t, skip=None, stopped=True):
    for topic in ('scan', 'imu', 'odom'):
        if topic != skip:
            s.sample(topic, t, t, stopped=stopped)


def prepared():
    s = Session()
    for t in (.8, .85, .9, .95, 1.):
        inputs(s, t)
    assert s.begin(1., 1.)
    return s


def test_requires_current_stop_and_feedback():
    s = Session()
    for i in range(10):
        inputs(s, 1. + .05*i, skip='imu')
    assert not s.begin(1.45, 1.45)
    inputs(s, 1.50, stopped=False)
    for t in (1.55, 1.60, 1.65):
        inputs(s, t)
    assert not s.begin(1.65, 1.65)
    inputs(s, 1.7)
    assert s.begin(1.7, 1.7)
    assert not s.begin(1.7, 1.7)


def test_admits_changing_curved_motion_and_one_goal_only():
    s = prepared()
    for i in range(1, 81):
        t = 1. + i * .05
        inputs(s, t, stopped=False)
        pair = (.08 + .02 * (i % 2), .30 - .01 * i)
        assert s.command(t, t, t, pair) == pair
    assert s.command(5.01, 5.01, 5.01, ZERO) == ZERO
    assert s.reason == 'zero'
    inputs(s, 5.02)
    assert s.command(5.02, 5.02, 5.02, (.1, 0.)) == ZERO
    assert not s.begin(5.02, 5.02)


@pytest.mark.parametrize('bad', [(nan, 0.), (-.1, 0.), (.21, 0.), (0., -inf), (0., .81)])
def test_bad_command_latches(bad):
    s = prepared()
    assert s.command(1., 1., 1., bad) == ZERO
    assert s.reason
    assert s.command(1.01, 1.01, 1.01, (.1, .1)) == ZERO


@pytest.mark.parametrize('topic', ['scan', 'imu', 'odom'])
def test_hung_stream_expires_with_other_streams_live(topic):
    s = prepared()
    for i in range(1, 14):
        t = 1 + .05*i
        inputs(s, t, skip=topic)
        s.command(t, t, t, (.1, .2))
    assert s.reason == topic
    inputs(s, 1.7)
    assert s.command(1.7, 1.7, 1.7, (.1, .1)) == ZERO


@pytest.mark.parametrize('bad', [0., .84, 1.02, nan, inf])
def test_stale_or_future_header_is_not_restamped(bad):
    s = prepared()
    assert s.command(1., 1., bad, (.1, .2)) == ZERO
    assert s.reason == 'stamp'


def test_duplicate_smoother_tick_cannot_forward_change_or_refresh_lease():
    s = prepared()
    assert s.command(1., 1., 1., (.1, .2)) != ZERO
    prior = s.last_command
    inputs(s, 1.1)
    assert s.command(1.1, 1.1, 1., (.2, .4)) is None
    assert s.duplicates == 1 and s.last_command == prior and not s.reason
    inputs(s, 1.21)
    assert s.command(1.21, 1.21, 1.21, (.1, .1)) == ZERO
    assert s.reason == 'command'
    assert s.timing['duplicates_since_valid'] == 1


@pytest.mark.parametrize('control_hz', [20, 25], ids=['S1', 'F75'])
def test_twice_as_many_smoother_ticks_still_allow_only_one_write_per_header(control_hz):
    s = prepared()
    for i in range(2 * control_hz):
        now = 1. + i / (2 * control_hz)
        stamp = 1. + (i // 2) / control_hz
        if i:
            inputs(s, now, stopped=False)
        value = s.command(now, now, stamp, (.1, .2))
        if i % 2:
            assert value is None
        else:
            assert value == (.1, .2)
        assert s.last_command == (stamp + .2, stamp)
    assert s.duplicates == control_hz
    assert s.command(1.98, 1.98, stamp, ZERO) == ZERO
    assert s.reason == 'zero'


def test_zero_still_stops_on_repeated_header():
    s = prepared()
    assert s.command(1., 1., 1., (.1, .2)) != ZERO
    assert s.command(1.01, 1.01, 1., ZERO) == ZERO
    assert s.reason == 'zero'


def test_reversed_header_latches():
    s = prepared()
    assert s.command(1.05, 1.05, 1.04, (.1, .2)) != ZERO
    assert s.command(1.06, 1.06, 1.03, (.1, .2)) == ZERO
    assert s.reason == 'stamp'


def test_expiry_cannot_be_hidden_by_late_callback():
    s = prepared()
    inputs(s, 1.1)
    assert s.command(1.1, 1.1, 1., (.1, .2)) != ZERO
    inputs(s, 1.16)
    assert s.command(1.21, 1.21, 1.21, (.1, .2)) == ZERO
    assert s.reason == 'command'


def test_paused_sim_and_rollback_fail_closed():
    s = prepared()
    assert s.command(1., 1., 1., (.1, .1)) != ZERO
    s.check(1.21, 1.)
    assert s.reason
    s = prepared()
    s.check(1.1, .9)
    assert s.reason == 'clock'


def test_clock_advancement_without_new_data_and_discontinuity():
    s = prepared()
    s.check(1.02, 1.51)
    assert s.reason
    s = prepared()
    s.sample('odom', 1.3, 1.3, stopped=True)
    assert s.reason == 'odom'


def test_spin_caps_wait_and_never_revives_expired_command(monkeypatch):
    s = prepared()
    assert s.command(1., 1.069, 1., (.1, .2)) != ZERO
    inputs(s, 1.1)
    wall = iter((1.128535, 1.131098))
    monkeypatch.setattr(trial, 'monotonic', lambda: next(wall))
    waits, zeros = [], []
    trial.guarded_spin(s, waits.append, lambda: 1.11, lambda: zeros.append(True))
    assert waits == [pytest.approx(.002465)]
    assert zeros and s.reason == 'command'
    assert s.timing['phase'] == 'post_spin'
    assert s.timing['expired_wall'] and not s.timing['expired_sim']
    assert s.timing['wall_over_ms'] == .098
    assert s.timing['effective_wall_budget_ms'] == 131.
    first = dict(s.timing)
    assert s.command(1.14, 1.15, 1.15, (.1, .2)) == ZERO
    assert s.timing == first


def test_expired_before_spin_stops_without_waiting(monkeypatch):
    s = prepared()
    monkeypatch.setattr(trial, 'monotonic', lambda: 1.18515)
    zeros = []
    trial.guarded_spin(s, lambda timeout: pytest.fail('already overdue'), lambda: 1.033,
                       lambda: zeros.append(True))
    assert zeros and s.reason == 'odom'
    assert s.timing['phase'] == 'before_spin'
    assert s.timing['sample_wall_ms'] == 185.15 and s.timing['sample_sim_ms'] == 33.


def test_late_graph_does_not_grant_a_new_lease(monkeypatch):
    s = prepared()
    assert s.command(1., 1.069, 1., (.1, .2)) != ZERO
    inputs(s, 1.1)
    wall = iter((1.128535, 1.128535, 1.172974))
    monkeypatch.setattr(trial, 'monotonic', lambda: next(wall))
    monkeypatch.setattr(trial, 'endpoints', lambda node: 'same')
    zeros = []
    trial.command_clock(None, 'same', s, lambda: 1.11, lambda: zeros.append(True))
    assert zeros and s.reason == 'command'
    assert s.timing['phase'] == 'after_graph'
    assert s.timing['graph_ms'] == 44.439
    assert s.timing['wall_over_ms'] == 41.974
    assert s.command(1.173, 1.11, 1.039, (.1, .2)) == ZERO


def test_pre_graph_expiry_still_runs_identity_check(monkeypatch):
    s = prepared()
    events = []
    monkeypatch.setattr(trial, 'monotonic', lambda: 1.18515)
    monkeypatch.setattr(trial, 'endpoints', lambda node: events.append('graph'))
    with pytest.raises(RuntimeError, match='graph changed'):
        trial.command_clock(None, 'old', s, lambda: 1.033, lambda: events.append('zero'))
    assert events == ['zero', 'graph']
    assert s.reason == 'odom' and s.timing['phase'] == 'before_graph'


def test_sim_clock_may_expire_first():
    s = prepared()
    assert s.command(1., 1., 1., (.1, .2)) != ZERO
    inputs(s, 1.1)
    assert s.wait_budget(1.16, 1.199) == pytest.approx(.001)
    assert not s.check(1.16, 1.201)
    assert s.reason == 'command'
    assert s.timing['expired_sim'] and not s.timing['expired_wall']


def test_sensor_clock_limits_wait_and_duplicate_is_not_timeout():
    s = prepared()
    assert s.wait_budget(1., 1.179) == pytest.approx(.001)
    assert s.wait_budget(1.179, 1.) == pytest.approx(.001)
    assert s.wait_budget(1., 1.) == .01
    s.sample('odom', 1.03, 1.)
    assert s.reason == 'odom' and s.timing['phase'] == 'sample'
    assert s.timing['stamp_gap_ms'] == 0. and s.timing['wall_gap_ms'] == 30.
    s = prepared()
    s.sample('odom', 1.03, nan)
    assert s.reason == 'odom'
    json.dumps(s.timing, allow_nan=False)


def test_circuit_diagnostics_never_renew_clock_or_duplicates():
    from .session import CircuitSession
    s = CircuitSession()
    for t in (.85, .9, .95, 1.):
        inputs(s, t)
    assert s.begin(1., 1.)
    assert s.command(1., 1., 1., (.1, .2)) != ZERO
    deadline = s.last_command
    s.observe_command(1.04, 10**9, 1.04, 1., {})
    assert not s.timing
    info = dict(source_timestamp=900000000, received_timestamp=901000000)
    s.observe_command(1.12, 906000000, 1.08, 1.06, info)
    assert s.timing == dict(max_receive_to_callback_ms=5., max_source_to_receive_ms=1.,
                            max_update_gap_ms=120., max_sim_age_ms=20.)
    assert s.last_command == deadline and s.accepted_at == 1.
    inputs(s, 1.10)
    assert not s.check(1.21, 1.11)
    assert s.reason == 'command' and s.timing['expired_wall'] and not s.timing['expired_sim']


def test_header_and_clock_agree_at_the_same_tick():
    from types import SimpleNamespace
    start = 1_130_000_000 * 1e-9
    command_stamp = trial.seconds(SimpleNamespace(sec=1, nanosec=130_000_000))
    assert start == command_stamp
    for delta in (0, -1):
        s = Session()
        for t in (1., 1.04, 1.08, start):
            inputs(s, t)
        assert s.begin(start, start)
        pair = s.command(start, start, command_stamp + delta*1e-9, (.1, .2))
        assert (pair == ZERO) == (delta == -1)


@pytest.mark.parametrize('age_ns,allowed', [(-10_000_000, True), (-10_000_001, False),
                                           (149_999_999, True), (150_000_000, False)])
def test_command_age_ns(age_ns, allowed):
    s = prepared()
    inputs(s, 1.16)
    stamp = (1_160_000_000 - age_ns) * 1e-9
    assert (s.command(1.16, 1.16, stamp, (.1, .2)) != ZERO) is allowed


def test_host_stall_does_not_reopen_old_session():
    from .session import CircuitSession
    s = CircuitSession()
    for t in (.85, .9, .95, 1.):
        inputs(s, t)
    assert s.begin(1., 1.)
    assert s.command(1., 1., 1., (.1, .2)) != ZERO
    assert not s.check(1.22, 1.04)
    assert s.reason == 'odom' and s.host_stall()
    inputs(s, 1.3)
    assert s.command(1.3, 1.3, 1.3, (.1, .2)) == ZERO
    assert not s.begin(1.3, 1.3)


@pytest.mark.parametrize('reason,details,expected', [
    ('command', dict(expired_wall=True, sim_over_ms=-120), True),
    ('command', dict(expired_wall=True, sim_over_ms=0), False),
    ('command', dict(expired_wall=False, sim_over_ms=-90), False),
    ('scan', dict(sample_wall_ms=530, sample_sim_ms=520), False),
    ('imu', dict(wall_gap_ms=250, stamp_gap_ms=50), True),
    ('odom', dict(wall_gap_ms=185, stamp_gap_ms=-1), False),
    ('odom', dict(wall_gap_ms=185, stamp_gap_ms=0), False),
    ('odom', dict(sample_wall_ms=185, sample_sim_ms=0), True),
    ('stamp', {}, False), ('zero', {}, False), ('limit', {}, False),
])
def test_host_stall_scope(reason, details, expected):
    from .session import CircuitSession
    s = CircuitSession()
    s.stop(reason, **details)
    assert s.host_stall() is expected


@pytest.mark.parametrize('delay, expected', [(.049, True), (.10, False)])
def test_dashboard_lock_cannot_extend_command_lease(monkeypatch, delay, expected):
    from contextlib import contextmanager
    from types import SimpleNamespace
    from threading import Event

    s = prepared()
    inputs(s, 1.1)
    # A 100ms-old header leaves 100ms of wall time for the accepted command.
    assert s.command(1.1, 1.1, 1., (.1, .2)) != ZERO
    wall = 1.1

    @contextmanager
    def dashboard_lock():
        nonlocal wall
        wall += delay
        yield

    monkeypatch.setattr(trial, 'monotonic', lambda: wall)
    circuit = SimpleNamespace(lock=dashboard_lock(), stop=Event())
    sent = []
    with trial.admission(circuit, s, lambda: 1.11, lambda: sent.append(ZERO)) as active:
        if active:
            sent.append((.1, .2))
    assert sent == [(.1, .2) if expected else ZERO]
    if not expected:
        assert s.reason == 'command' and s.timing['phase'] == 'before_send'


def test_dashboard_stop_blocks_pending_write():
    from types import SimpleNamespace
    from threading import Event, Lock
    circuit = SimpleNamespace(lock=Lock(), stop=Event())
    circuit.stop.set()
    sent = []
    with pytest.raises(RuntimeError, match='dashboard stop'):
        with trial.admission(circuit, prepared(), lambda: 1., lambda: sent.append(ZERO)):
            pytest.fail('stop was already accepted')
    assert sent == [ZERO]


@pytest.mark.parametrize('entry,after,deadline', [
    ((1.03, 1.08), (1.08, 1.08), 1.15),  # /clock frozen during graph reads
    ((1.03, 1.03), (1.08, 1.13), 1.15),  # simulated age grew more than wall delay
])
def test_graph_lookup_never_extends_incoming_lease_or_charges_delay_twice(entry, after, deadline):
    s = prepared()
    pair = (.1, .2)
    assert s.command(*after, 1., pair, entered=entry) == pair
    assert s.last_command == pytest.approx((deadline, 1.))
    assert not s.check(deadline + .001, after[1])
    assert s.reason == 'command' and s.timing['expired_wall']


def test_first_command_expiring_during_graph_lookup_never_authorizes_output():
    s = prepared()
    assert s.command(1.14, 1.08, 1., (.1, .2), entered=(1., 1.08)) == ZERO
    assert s.reason == 'command' and s.last_command is None
    assert s.command(1.15, 1.09, 1.09, (.1, .2)) == ZERO


@pytest.mark.parametrize('info', [
    {'source_timestamp': 900000000, 'received_timestamp': 901000000},
    SimpleNamespace(source_timestamp=900000000, received_timestamp=901000000),
])
def test_plain_trial_also_records_dds_delays_without_changing_command_deadlines(info):
    s = prepared()
    assert s.command(1., 1., 1., (.1, .2)) != ZERO
    before = s.last_command
    s.observe_command(1.1, 906000000, 1.08, 1.06, info)
    assert s.timing['max_source_to_receive_ms'] == 1.
    assert s.timing['max_receive_to_callback_ms'] == 5.
    assert s.last_command == before


def test_missing_dds_timestamps_leave_deadlines_unchanged():
    s = prepared()
    s.observe_command(1.1, 906000000, 1.08, 1.06, {'received_timestamp': None})
    assert not s.timing and s.last_command is None and not s.reason


def test_observed_clock_gap_survives_short_final_spin(monkeypatch):
    s = prepared()
    assert s.command(1., 1., 1., (.1, .2)) != ZERO
    wall = iter((1., 1.13, 1.13, 1.14, 1.14, 1.182))
    cpu = iter((2., 2.001, 2.002, 2.003, 2.004, 2.005))
    monkeypatch.setattr(trial, 'monotonic', lambda: next(wall))
    monkeypatch.setattr(trial, 'thread_time', lambda: next(cpu))
    zeros = []
    for _ in range(3):
        trial.guarded_spin(s, lambda _: None, lambda: 1., lambda: zeros.append(True))
    assert zeros == [True] and s.reason == 'odom'
    assert s.timing['max_clock_gap_ms'] == 182.
    assert s.timing['spin_ms'] == 42.
    assert s.timing['max_spin_ms'] == 130.
    assert s.timing['peak_spin_cpu_ms'] == 1.
    assert s.timing['peak_spin_sim_ms'] == 0.
    assert s.timing['peak_spin_requested_ms'] == 10.
    assert s.timing['stop_clock_window'] == s.timing['peak_clock_window'] == dict(
        wall_ms=182., sim_ms=0., cpu_ms=5., spins=3, dds={})


def test_peak_clock_gap_includes_only_its_own_dds_deliveries(monkeypatch):
    s = prepared()
    wall = iter((1., 1.008, 1.008, 1.061, 1.061, 1.065, 1.065, 1.069))
    cpu = iter((2., 2.001, 2.001, 2.002, 2.002, 2.003, 2.003, 2.004))
    sim = iter((1., 1.005, 1.005, 1.005, 1.005, 1.010, 1.010, 1.015))
    monkeypatch.setattr(trial, 'monotonic', lambda: next(wall))
    monkeypatch.setattr(trial, 'thread_time', lambda: next(cpu))
    for topic, latency in [('odom', 30), ('imu', 2), ('imu', 3), ('imu', 25)]:
        def receive(_):
            info = dict(source_timestamp=900000000, received_timestamp=901000000)
            s.observe_sensor(topic, 901000000+latency*10**6, info, .001)
        trial.guarded_spin(s, receive, lambda: next(sim), lambda: pytest.fail('not expired'))
    assert s.timing['imu_max_receive_to_callback_ms'] == 25.
    assert s.timing['peak_clock_window'] == dict(
        wall_ms=57., sim_ms=5., cpu_ms=2., spins=2,
        dds={'imu': dict(callbacks=2, source_to_receive_ms=1., receive_to_callback_ms=3.)})
    assert 'stop_clock_window' not in s.timing


def test_gc_measurement_preserves_policy_and_cleans_up_on_exception(monkeypatch):
    s = prepared()
    monkeypatch.setattr(trial, "gc", SimpleNamespace(callbacks=[], isenabled=trial.gc.isenabled,
                                                     get_threshold=trial.gc.get_threshold))
    previous = list(trial.gc.callbacks)
    policy = trial.gc.isenabled(), trial.gc.get_threshold()
    monkeypatch.setattr(trial, 'monotonic', iter((1., 1.002, 1.01, 1.011)).__next__)
    with pytest.raises(RuntimeError, match='finish'):
        with trial.observe_gc(s):
            record = trial.gc.callbacks[-1]
            for generation in [1, 0]:
                record('start', dict(generation=generation))
                record('stop', dict(generation=generation))
            raise RuntimeError('finish')
    assert trial.gc.callbacks == previous
    assert policy == (trial.gc.isenabled(), trial.gc.get_threshold())
    assert s.timing == dict(max_gc_ms=2., peak_gc_generation=1)


def test_sensor_dds_timing_cannot_renew_sample_or_mix_command_metrics():
    s = prepared()
    s.sample('odom', 1.01, 1.01)
    info = dict(source_timestamp=900000000, received_timestamp=901000000)
    s.observe_sensor('odom', 906000000, info, .185)
    s.observe_sensor('imu', 906000000, {}, .002)
    assert s.timing == dict(odom_max_validation_ms=185., imu_max_validation_ms=2.,
                            odom_max_receive_to_callback_ms=5., odom_max_source_to_receive_ms=1.)
    assert not s.check(1.195, 1.02)
    assert s.reason == 'odom'


def test_short_and_straight_legs_are_distinct():
    from math import pi
    assert trial.return_point(False) == ('S1', (.55, .20), pi / 2)
    assert trial.return_point(True) == ('F75', (.75, 0.), pi)
    assert trial.arrival_error((.75, 0.), -pi, (.75, 0.), pi, True) == (0., 0.)
    with pytest.raises(RuntimeError):
        trial.arrival_error((.75, 0.), 0., (.75, 0.), pi, True)


def test_return_waits_for_odom_with_room_for_acceptance():
    s = Session()
    assert not trial.fresh_departure(s, 1., 1.)
    inputs(s, 1.)
    assert trial.fresh_departure(s, 1.02, 1.02)
    assert not trial.fresh_departure(s, 1.08, 1.02)
    assert not trial.fresh_departure(s, 1.02, 1.08)
    assert not trial.fresh_departure(s, 1.01, .94)
    assert s.started is None and s.reason is None
