"""Four timestamp fixtures. No ROS nodes, control inputs or time adjustments."""
import json
import pytest

from .peer_clock import report

MS = 1_000_000


def probe(n, delta=0, forward=1, reverse=1, pc_step=0, pi_step=0):
    now = n*50*MS
    t1 = now + 1_000_000*MS
    t2 = t1 + (delta+forward)*MS
    t3 = t2 + MS
    t4 = t1 + (forward+reverse+1)*MS
    return (n, t1+pc_step*MS, t2+pi_step*MS, t3+pi_step*MS, t4+pc_step*MS,
            now, now+(forward+reverse+1)*MS,
            now+(forward+500)*MS, now+(forward+501)*MS)


def test_asymmetric_links_retain_uncertainty_and_round_trip_excludes_echo():
    out = report(4, [probe(1, forward=4), probe(2, reverse=3),
                     probe(3, forward=1, reverse=4), probe(4, forward=2, reverse=2)])
    assert out['pi_minus_pc_ms'] == 0 and out['asymmetry_uncertainty_ms'] == 1
    assert out['common_offset_ms'] == [-1.,1.]
    assert out['rtt_ms'] == dict(min=4., median=4.5, max=5.)
    assert not out['issues'] and not out['motion_authorized']
    json.dumps(out, allow_nan=False)


@pytest.mark.parametrize('delta, fault', [(-45, 'future_at_pi'), (45, 'future_at_pc')])
def test_raw_future_survives_diagnosis(delta, fault):
    out = report(4, [probe(n, delta=delta) for n in range(1, 5)])
    assert out['faults'][fault] == 4 and out['pi_minus_pc_ms'] == delta
    assert 'future, reversed or expired transmission' in out['issues']


@pytest.mark.parametrize('side', ['pc', 'pi'])
def test_visible_step_cancels_common_estimate(side):
    kw = {side+'_step': 5}
    out = report(4, [probe(1), probe(2), probe(3), probe(4, **kw)])
    assert out['faults'][side+'_clock_jump'] == 1
    assert out['pi_minus_pc_ms'] is None and out['common_offset_ms'] is None


def test_delayed_echo_not_silently_dropped_or_used_to_tighten():
    rows = [probe(n) for n in range(1, 5)] + [probe(5, reverse=200)]
    out = report(5, rows)
    assert out['faults']['age_ge_180ms_at_pc'] == 1
    assert out['faults']['excluded_from_bounds'] == 1
    assert out['common_offset_ms'] == [-1., 1.]


def test_loss_invalid_duplicate_and_empty():
    out = report(4, [probe(2), probe(2), probe(1), probe(8)])
    assert out['faults']['missing'] == 2 and out['faults']['invalid'] == 1
    assert out['faults']['reversed'] == out['faults']['duplicate'] == 1
    assert out['pi_minus_pc_ms'] is None
    assert report(0, [])['issues'] == ['insufficient_samples']
    with pytest.raises(ValueError):
        report(-1, [])


def test_no_intersection_no_midpoint():
    out = report(4, [probe(1), probe(2), probe(3), probe(4, delta=3)])
    assert 'inconsistent_offset' in out['issues'] and out['pi_minus_pc_ms'] is None


def test_raw_max_includes_expired_reply_outside_clock_bounds():
    data = [probe(n) for n in range(1, 5)] + [probe(5, forward=3, reverse=516)]
    out = report(5, data)
    assert out['rtt_ms']['max'] == 2.
    assert out['peak_exchange'] == dict(seq=5, pc_elapsed_ms=520.,
                                        request_ms=3., echo_ms=1., reply_ms=516.)
    assert out['faults']['excluded_from_bounds'] == 1
    assert report(1, [probe(2)])['peak_exchange'] is None
    assert not out['motion_authorized']


def test_reply_breakdown_keeps_callback_and_transport_separate():
    from .peer_clock import reply_breakdown
    # The DDS timestamp pair can be absent. Never infer a zero delay.
    assert reply_breakdown(7, 2*MS, 10*MS, None) is None
    assert reply_breakdown(7, 2*MS, 10*MS, {'received_timestamp': 0}) is None
    meta = dict(source_timestamp=3*MS, received_timestamp=2*MS)
    assert reply_breakdown(7, 2*MS, 10*MS, meta) == dict(
        seq=7, prepare_ms=1., dds_ms=-1., callback_ms=8.)


def test_probe_heartbeat_is_local_to_two_clock_writers(monkeypatch):
    import os
    from xml.etree import ElementTree
    from .peer_clock import probe_heartbeat

    key = 'FASTRTPS_DEFAULT_PROFILES_FILE'
    monkeypatch.delenv(key, raising=False)
    trace = {}
    with pytest.raises(RuntimeError, match='end probe'):
        with probe_heartbeat(trace):
            profiles = ElementTree.parse(os.environ[key]).findall('.//{*}data_writer')
            assert [p.attrib for p in profiles] == [
                {'profile_name': '/moveit_clock/probe20/query'},
                {'profile_name': '/moveit_clock/probe20/echo'}]
            for profile in profiles:
                assert profile.findtext('{*}times/{*}heartbeatPeriod/{*}sec') == '0'
                assert profile.findtext('{*}times/{*}heartbeatPeriod/{*}nanosec') == '20000000'
                assert profile.find('{*}qos') is None
            raise RuntimeError('end probe')
    assert key not in os.environ
    assert trace['heartbeat_ms'] == 20 and trace['synthetic_transport_only']
    monkeypatch.setenv(key, 'other.xml')
    with pytest.raises(ValueError), probe_heartbeat({}):
        pytest.fail('must not replace external settings')
    assert os.environ[key] == 'other.xml'


def test_tuned_echo_cannot_pair_with_an_unmarked_source(monkeypatch):
    from . import peer_clock
    observed = []

    def record(mode, seconds, trace, topics):
        observed.append((mode, tuple(topics), trace.copy()))

    monkeypatch.setattr(peer_clock, 'check_env', lambda env: None)
    monkeypatch.setattr(peer_clock, '_exchange', record)
    monkeypatch.delenv('FASTRTPS_DEFAULT_PROFILES_FILE', raising=False)
    for mode in ('source', 'echo'):
        peer_clock.run(mode, 2, trace={})
        peer_clock.run(mode, 2, trace={}, heartbeat_20ms=True)
    assert observed[0][1] == observed[2][1] == ('/moveit_clock/query', '/moveit_clock/echo')
    assert observed[1][1] == observed[3][1] == ('/moveit_clock/probe20/query',
                                                '/moveit_clock/probe20/echo')
    assert observed[1][2]['synthetic_transport_only']
    assert observed[3][2]['synthetic_transport_only']
