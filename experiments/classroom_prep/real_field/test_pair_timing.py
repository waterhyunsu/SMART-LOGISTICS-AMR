"""PC-side timestamp pairing only. No live ROS graph or robot access."""
import json
import os
import pytest

from .pair_timing import analyze, capture_trace, sensor_row
from .test_peer_clock import MS, probe


def fixtures(delta=3, age=-2):
    replies = [probe(n, delta=delta) for n in range(1, 8)]
    now, mono = replies[3][4], replies[3][6]
    stamp = now-age*MS
    info = dict(source_timestamp=stamp+10_000, received_timestamp=now-50_000)
    row = sensor_row('/scan', stamp, now, mono, info)
    return (dict(kind='sensors', complete=True, rows=[row]),
            dict(kind='clock', complete=True, rows=replies, sent=7, unmatched=0))


def test_exclusive_private_files_and_partial_run(tmp_path):
    filename = tmp_path/'sensor.json'
    with capture_trace(None, 'sensors') as trace:
        assert trace is None
    with capture_trace(filename, 'sensors') as trace:
        trace['rows'].append(fixtures()[0]['rows'][0])
    assert filename.stat().st_mode & 0o777 == 0o600
    content = filename.read_text()
    assert json.loads(content)['complete'] and 'ranges' not in content
    with pytest.raises(FileExistsError), capture_trace(filename, 'sensors'):
        pass
    alias = tmp_path/'alias'
    alias.symlink_to(filename)
    with pytest.raises(OSError), capture_trace(alias, 'sensors'):
        pass
    assert filename.read_text() == content
    with pytest.raises(RuntimeError), capture_trace(tmp_path/'broken', 'clock'):
        raise RuntimeError('interrupted')
    assert not json.loads((tmp_path/'broken').read_text())['complete']
    os.chmod(tmp_path, 0o755)
    with pytest.raises(ValueError), capture_trace(tmp_path/'public', 'sensors'):
        pass


@pytest.mark.parametrize('delta,age,bounds', [(3, -2, [2., 4.]), (-2, 301, [-3., -1.])])
def test_future_and_expired_keep_raw_age_and_uncertainty(delta, age, bounds):
    s, c = fixtures(delta, age)
    out = analyze(s, c)
    assert out['diagnostic_only'] and not out['motion_authorized']
    event, = out['events']
    assert event['age_ms'] == age
    assert event['pi_minus_pc_ms'] == bounds
    assert event['publish_to_receive_ms'] == pytest.approx(age-.06)
    assert event['header_to_publish_ms'] == .01
    assert event['receive_to_callback_ms'] == .05
    assert out['faults'] == {'future' if age < 0 else 'expired': 1}
    json.dumps(out, allow_nan=False)


@pytest.mark.parametrize('cause', ['jump', 'gap', 'outside', 'stale', 'short', 'duplicate',
                                    'unmatched', 'reverse', 'inconsistent', 'other_host'])
def test_unreliable_clocks_leave_event_unpaired(cause):
    s, c = fixtures()
    rows = c['rows']
    if cause == 'jump':
        rows[4] = probe(5, delta=3, pi_step=5)
    if cause == 'gap':
        rows.pop(4)
    if cause == 'outside':
        c['rows'] = [probe(n+8) for n in range(1, 8)]
        c['sent'] = 15
    if cause == 'stale':
        rows[3] = probe(4, reverse=200)
    if cause == 'short':
        c['rows'] = rows[:4]
        c['sent'] = 4
    if cause == 'duplicate':
        rows.insert(4, rows[3])
    if cause == 'reverse':
        rows[4], rows[5] = rows[5], rows[4]
    if cause == 'inconsistent':
        rows[4] = probe(5, delta=-1)
    if cause == 'unmatched':
        c['unmatched'] = 1
    if cause == 'other_host':
        s['rows'] = [sensor_row('/scan', 5_002*MS, 5_000*MS, rows[3][6], {})]
    event, = analyze(s, c)['events']
    assert event['pi_minus_pc_ms'] is None and event['age_ms'] == -2


@pytest.mark.parametrize('source', [None, 0, -1, True, 'bad', 2**63])
def test_missing_dds_stage_does_not_erase_the_issue(source):
    s, c = fixtures()
    t, mono = c['rows'][3][4], c['rows'][3][6]
    s['rows'] = [sensor_row('/odom', t+MS, t, mono, dict(source_timestamp=source,
                                                          received_timestamp=t))]
    event, = analyze(s, c)['events']
    assert event['age_ms'] == -1 and 'publish_to_receive_ms' not in event


def test_invalid_stamps_order_and_gaps():
    s, c = fixtures()
    t, mono = c['rows'][3][4], c['rows'][3][6]
    s['rows'] = [sensor_row('/scan', t+d*MS, t+d*MS, mono+d*MS, None)
                 for d in (0, 0, 180)]
    s['rows'].append(sensor_row('/odom', 0, t+200*MS, mono+200*MS, {}))
    result = analyze(s, c)
    assert result['faults'] == {'invalid': 1, 'regression': 1, 'gap': 1, 'held_expired': 1}
    assert result['events'][1]['expired_topics'] == ['/scan']
    c['complete'] = False
    with pytest.raises(ValueError):
        analyze(s, c)


def test_cli_probe_capture_then_join(tmp_path, monkeypatch, capsys):
    from . import peer_clock, pair_timing
    import sys
    s, c = fixtures()
    sensor_file = tmp_path/'sensor.json'
    clock_file = tmp_path/'clock.json'
    with capture_trace(sensor_file, 'sensors') as trace:
        trace.update(rows=s['rows'])

    def fake_source(mode, seconds, *, trace):
        assert mode == 'source' and seconds == 12
        trace.update(c)

    monkeypatch.setattr(peer_clock, 'run', fake_source)
    monkeypatch.setattr(sys, 'argv', ['prog', 'source', '--seconds', '12', '--timing-file', str(clock_file)])
    peer_clock.main()
    for details in (False, True):
        flags = ['--details'] if details else []
        monkeypatch.setattr(sys, 'argv', ['prog', str(sensor_file), str(clock_file), *flags])
        pair_timing.main()
        result = json.loads(capsys.readouterr().out)
        assert ('events' in result) is details
        assert result['bounded'] == result['exceptions'] == 1
        assert result['motion_authorized'] is False


@pytest.mark.parametrize('role', ['echo', 'replay'])
def test_trace_rejected_on_incompatible_roles(tmp_path, monkeypatch, role):
    import sys
    from . import peer_clock, peer_nav
    output = tmp_path/'trace.json'
    flag, program = ('echo', peer_clock) if role == 'echo' else ('--offline-replay', peer_nav)
    monkeypatch.setattr(sys, 'argv', ['prog', flag, '--timing-file', str(output)])
    with pytest.raises(SystemExit) as error:
        program.main()
    assert error.value.code == 2 and not output.exists()


def test_sensor_callback_stores_only_timing_metadata(monkeypatch):
    rclpy = pytest.importorskip('rclpy')
    import tf2_ros
    from unittest.mock import Mock
    from types import SimpleNamespace
    from . import peer_nav

    node = Mock()
    node.count_publishers.return_value = 0
    node.get_node_names.return_value = []
    callbacks = {}
    node.create_subscription.side_effect = lambda typ, key, cb, qos: callbacks.update({key: cb})
    monkeypatch.setattr(tf2_ros, 'Buffer', Mock())
    monkeypatch.setattr(tf2_ros, 'TransformListener', Mock())
    monkeypatch.setattr(rclpy, 'ok', lambda: True)
    monkeypatch.setattr(peer_nav, 'pins', lambda *args, **kwargs: ('known',))
    observed = []
    row = dict(source_timestamp=1000, received_timestamp=2000)
    stamp = SimpleNamespace(sec=2, nanosec=3)
    msg = SimpleNamespace(header=SimpleNamespace(stamp=stamp), ranges=[1234])

    def spin(*args, **kwargs):
        if observed:
            callbacks['/scan'](msg, row)
            raise RuntimeError('done')
        observed.append(True)

    monkeypatch.setattr(rclpy, 'spin_once', spin)
    trace = dict(rows=[])
    with pytest.raises(RuntimeError, match='done'):
        peer_nav.observe(node, [], 5, trace=trace)
    (topic, header, wall, mono, source, receive), = trace['rows']
    assert (topic, header, source, receive) == ('/scan', 2_000_000_003, 1000, 2000)
    assert wall > 0 and mono > 0


@pytest.mark.parametrize('index', [0, 1])
def test_synthetic_transport_is_identified_in_report(index):
    s, c = fixtures()
    (s, c)[index]['synthetic_transport_only'] = True
    result = analyze(s, c)
    assert result['synthetic_transport_only'] and not result['motion_authorized']


def test_future_row_is_a_fault_but_does_not_create_a_fictitious_receipt_gap():
    sensors, clock = fixtures()
    wall, mono = sensors['rows'][0][2:4]
    sensors['rows'] = [sensor_row('/scan', wall + stamp*MS, wall + delay*MS,
                                  mono + delay*MS, {}) for stamp, delay in
                       ((0, 0), (101, 100), (200, 200))]
    assert analyze(sensors, clock)['faults'] == {'future': 1}
