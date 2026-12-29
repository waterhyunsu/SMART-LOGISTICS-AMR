"""Offline checks for a fresh stationary trial. No ROS, daemon or clock changes."""
import json
import sys
from copy import deepcopy

import pytest

from . import peer_clock
from .pair_timing import capture_trace
from .test_peer_clock import MS, probe


def trial():
    common = dict(complete=True, diagnostic_only=True, motion_authorized=False,
                  boot_id='pc-boot', domain=20, peer='192.168.2.5')
    clock = dict(common, kind='clock', sent=10, unmatched=0, session=17,
                 rows=[probe(n) for n in range(1, 11)])
    sensors = dict(common, kind='sensors', rows=[])
    sensors['domain'] = 21
    for n, topic in enumerate(['/scan', '/odom']*3, 2):
        wall, mono = (clock['rows'][n][i] for i in (4, 6))
        sensors['rows'].append((topic, wall-MS, wall, mono, None, None))
    echo = dict(common, kind='echo', session=17, received=10, unmatched=0,
                selected_before=True, selected_after=True)
    echo.update(boot_id='pi-boot', peer='192.168.2.6')
    return clock, sensors, echo


def test_plan_is_single_peer_no_step_and_has_no_side_effects(tmp_path, monkeypatch):
    from .clock_restart import configuration
    monkeypatch.chdir(tmp_path)
    pc = configuration('pc', '192.168.2.6', '192.168.2.5')
    pi = configuration('pi', '192.168.2.6', '192.168.2.5')
    assert 'allow 192.168.2.5/32' in pc and 'bindaddress 192.168.2.6' in pc
    assert 'server 192.168.2.6 ' in pi and 'minpoll 0 maxpoll 0 maxdelay 0.020' in pi
    assert 'maxslewrate 500' in pi and 'port 0' in pi
    assert 'makestep' not in pc+pi and 'offset' not in pc+pi
    assert not list(tmp_path.iterdir())
    for bad in ('127.0.0.1', '192.168.2.6', '8.8.8.8', '10.2.3.4\nallow all', '10.1.2.0/24'):
        with pytest.raises(ValueError):
            configuration('pi', '192.168.2.6', bad)


def test_whole_run_checked_without_touching_stamps():
    from .clock_restart import review
    traces = trial()
    old = deepcopy(traces)
    out = review(*traces)
    assert not out['issues'] and not out['motion_authorized'] and out['diagnostic_only']
    assert not out['unpaired'] and traces == old
    clock, sensors, echo = traces
    clock['rows'][0] = probe(1, delta=2)
    sensors['rows'][0] = ('/scan', sensors['rows'][0][2]+MS, *sensors['rows'][0][2:])
    bad = review(clock, sensors, echo)
    assert 'future_at_pc' in bad['issues'] and bad['sensor_faults']['future'] == 1
    assert not bad['motion_authorized']


@pytest.mark.parametrize('index,change', [
    (0, dict(unmatched=1)), (0, dict(session=42)), (0, dict(boot_id=None)),
    (1, dict(boot_id='yesterday')), (1, dict(domain=20)), (1, dict(peer='192.168.2.8')),
    (1, dict(synthetic_transport_only=True)), (1, dict(rows=[])),
    (1, dict(source='OFFLINE_REPLAY')), (1, dict(diagnostic_only=False)),
    (2, dict(complete=False)), (2, dict(selected_before=False)),
    (2, dict(selected_after=False)), (2, dict(domain=21)), (2, dict(received=9)),
])
def test_missing_or_mixed_trial_never_clean(index, change):
    from .clock_restart import review
    traces = trial()
    traces[index].update(change)
    result = review(*traces)
    assert result['issues'] and not result['motion_authorized']


def test_outside_clock_window_or_missing_channel():
    from .clock_restart import review
    clock, sensors, echo = trial()
    sensors['rows'] = sensors['rows'][::2]
    assert 'missing_sensor_samples' in review(clock, sensors, echo)['issues']
    sensors['rows'] = [(topic, stamp, wall, mono+5000*MS, tx, rx)
                       for topic, stamp, wall, mono, tx, rx in sensors['rows']]
    assert review(clock, sensors, echo)['unpaired'] == 3


def test_source_selection_requires_single_expected_peer():
    from .clock_restart import selected
    row = '^* 192.168.2.6   10   0   377    1   +1us[+1us] +/- 250us'
    assert selected('MS Name/IP address\n' + '='*79 + '\n' + row, '192.168.2.6')
    assert not selected(row, '192.168.2.66')
    assert not selected(row.replace('^*', '^?'), '192.168.2.6')
    assert not selected(row+'\n'+row, '192.168.2.6')


def test_capture_attaches_boot_and_domain(tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', '020')
    monkeypatch.setenv('ROS_STATIC_PEERS', '192.168.2.5')
    with capture_trace(tmp_path/'new.json', 'sensors') as data:
        assert data['boot_id'] and data['domain'] == 20 and data['peer'] == '192.168.2.5'


def test_echo_records_source_before_and_after_only_when_requested(tmp_path, monkeypatch):
    from . import clock_restart
    path = tmp_path/'record'
    observations = iter([True, False])
    monkeypatch.setattr(clock_restart, 'source_selected', lambda peer: next(observations))
    monkeypatch.setenv('ROS_STATIC_PEERS', '192.168.2.6')
    monkeypatch.setattr(sys, 'argv', ['prog', 'echo', '--source-file', str(path)])

    def fake_run(mode, seconds, *, trace):
        assert mode == 'echo' and trace['selected_before'] is True
        trace.update(session=17, received=10, unmatched=0)

    monkeypatch.setattr(peer_clock, 'run', fake_run)
    peer_clock.main()
    saved = json.loads(path.read_text())
    assert saved['kind'] == 'echo' and saved['complete']
    assert not saved['selected_after'] and saved['session'] == 17


def test_cli_flags_failed_records_and_omits_private_metadata(tmp_path, monkeypatch, capsys):
    from .clock_restart import main
    clock, sensors, echo = trial()
    echo['selected_after'] = False
    files = []
    for record in (clock, sensors, echo):
        path = tmp_path/record['kind']
        path.write_text(json.dumps(record))
        files.append(str(path))
    monkeypatch.setattr(sys, 'argv', ['prog', 'review', *files])
    with pytest.raises(SystemExit) as failure:
        main()
    out = capsys.readouterr().out
    assert failure.value.code == 1 and 'pc_reference_unconfirmed' in json.loads(out)['issues']
    assert clock['peer'] not in out and clock['boot_id'] not in out


def test_local_chrony_command_failure_is_missing_evidence(monkeypatch):
    from . import clock_restart

    def fails(command, **kwargs):
        assert command == ['chronyc', '-n', 'sources']
        raise FileNotFoundError

    monkeypatch.setattr(clock_restart.subprocess, 'run', fails)
    assert not clock_restart.source_selected('192.168.2.6')


@pytest.mark.parametrize('delay, steady_extra, expired', [
    (79*MS - 1, 0, False),  # retained source age is 179,999,999 ns
    (79*MS, 0, True),       # source age reaches the deadline
    (78*MS, 2*MS, True),    # receipt gap reaches 180 ms first
    (90*MS, 0, True),       # late callback with an individually fresh replacement
])
def test_replacement_cannot_hide_expired_held_sample(delay, steady_extra, expired):
    from .clock_restart import review
    clock, sensors, echo = trial()
    rows = sensors['rows']
    rows[4:] = [(topic, stamp, wall+delay, mono+delay+steady_extra, tx, rx)
                for topic, stamp, wall, mono, tx, rx in rows[4:]]
    result = review(clock, sensors, echo)
    assert not result['unpaired']
    assert ('raw_sensor_faults' in result['issues']) is expired
    assert result['sensor_faults'] == ({'held_expired': 2} if expired else {})


def test_silent_topic_expires_even_if_only_other_stream_continues():
    from .clock_restart import review
    clock, sensors, echo = trial()
    rows = sensors['rows']
    del rows[4]  # Last scan now ages past the deadline during odometry.
    topic, stamp, wall, mono, tx, rx = rows[-1]
    rows[-1] = topic, stamp, wall+30*MS, mono+30*MS, tx, rx
    assert review(clock, sensors, echo)['sensor_faults'] == {'held_expired': 1}


def test_interleaved_receipts_cannot_regress_even_if_each_topic_is_ordered():
    from .clock_restart import review
    clock, sensors, echo = trial()
    rows = sensors['rows']
    rows[2:4] = reversed(rows[2:4])
    result = review(clock, sensors, echo)
    assert not result['unpaired']
    assert result['sensor_faults'] == {'callback_regression': 1}
    assert 'raw_sensor_faults' in result['issues']


@pytest.mark.parametrize('port', [1, 39323, 65535])
def test_local_chrony_override_used_for_both_echo_checks(tmp_path, monkeypatch, port):
    from . import clock_restart
    path = tmp_path/'record'
    peer = '192.168.2.6'
    monkeypatch.setenv('ROS_STATIC_PEERS', peer)
    monkeypatch.setattr(sys, 'argv', ['prog', 'echo', '--source-file', str(path),
                                      '--chrony-port', str(port)])
    calls = []

    def fake_client(command, **kwargs):
        calls.append(command)
        assert kwargs.get('check') and kwargs.get('timeout') == 3
        if len(calls) == 2:
            raise FileNotFoundError
        return clock_restart.subprocess.CompletedProcess(command, 0, stdout='^* '+peer+' 10 0 377')

    def fake_run(mode, seconds, *, trace):
        assert mode == 'echo' and trace['selected_before'] is True
        assert len(calls) == 1

    monkeypatch.setattr(clock_restart.subprocess, 'run', fake_client)
    monkeypatch.setattr(peer_clock, 'run', fake_run)
    peer_clock.main()
    saved = json.loads(path.read_text())
    assert saved['chrony_port'] == port and saved['selected_after'] is False
    assert calls == [['chronyc', '-n', '-h', '127.0.0.1', '-p', str(port), 'sources']]*2


@pytest.mark.parametrize('mode,record,port', [
    ('echo', False, '39323'), ('source', False, '39323'), ('source', True, '39323'),
    ('echo', True, '0'), ('echo', True, '-1'), ('echo', True, '65536'), ('echo', True, 'x'),
])
def test_chrony_override_requires_valid_port_and_echo_trace(tmp_path, monkeypatch,
                                                            mode, record, port):
    path = tmp_path/'trace'
    argv = ['prog', mode, '--chrony-port', port]
    if record:
        argv.extend(['--source-file', str(path)])
    monkeypatch.setattr(sys, 'argv', argv)
    with pytest.raises(SystemExit) as exc:
        peer_clock.main()
    assert exc.value.code == 2 and not path.exists()


@pytest.mark.parametrize('extra', ['', '^? 192.168.2.6', '^* 192.168.2.8',
                                    '^* 192.168.2.6\n   ^+ 192.168.2.7'])
def test_port_override_does_not_accept_missing_or_multiple_sources(monkeypatch, extra):
    from . import clock_restart

    def fake_client(command, **kwargs):
        return clock_restart.subprocess.CompletedProcess(command, 0, stdout=extra)

    monkeypatch.setattr(clock_restart.subprocess, 'run', fake_client)
    assert not clock_restart.source_selected('192.168.2.6', chrony_port=39323)


@pytest.mark.parametrize('port', [False, 0, -1, 65536, 3.2, '323'])
def test_malformed_port_does_not_call_client(monkeypatch, port):
    from . import clock_restart
    monkeypatch.setattr(clock_restart.subprocess, 'run', lambda *a, **kw: pytest.fail('unexpected'))
    assert not clock_restart.source_selected('192.168.2.6', chrony_port=port)
