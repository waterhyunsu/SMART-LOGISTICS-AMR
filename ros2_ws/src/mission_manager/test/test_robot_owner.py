"""One A process arbitrates one robot. No ROS clients or live devices."""
from ast import literal_eval
from concurrent.futures import ThreadPoolExecutor
from contextlib import closing
import sqlite3
from threading import Barrier

import pytest

from mission_manager.navigation_commands import Conditions, NavigationCommands, NavigationError
from mission_manager.navigation_mock import main as mock_cli
from mission_manager.robot_owner import LogisticsOwner


ACCEPTED = {'outcome': 'accepted', 'reason': ''}
BUSY = {'outcome': 'rejected', 'reason': 'owner_busy'}
MAP = 'classroom-example-01'


def ledger(path, sent):
    return NavigationCommands(
        path, sample=lambda: Conditions(stamp=5, pose=(0, 0, 0), hardware=True,
                                        navigation=True, approved=True, stopped=True),
        dispatch=sent.append, request_cancel=lambda ticket: None, clock=lambda: 5)


def submit(service, key='A'):
    return service.submit(key, 'S1', MAP)


def test_navigation_first_blocks_run_until_confirmed(tmp_path):
    sent = []
    with closing(ledger(tmp_path / 'db', sent)) as service:
        gate = LogisticsOwner(service, 'M')
        submit(service)
        ticket, = sent
        for event in ('ACCEPTED', 'WAITING_OBSTACLE'):
            assert gate.run(lambda: pytest.fail('logistics executed')) == BUSY
            assert service.report(ticket, 1 if event == 'ACCEPTED' else 2, event)
        assert gate.run(lambda: pytest.fail('waiting')) == BUSY
        service.cancel('A')
        assert gate.run(lambda: pytest.fail('canceling')) == BUSY
        assert service.report(ticket, 3, 'CANCELED', stopped=True,
                              no_pending_dispatch=True, no_active_goal=True)
        assert gate.run(lambda: pytest.fail('approval outstanding')) == BUSY
        assert service.confirm_idle('A', approved=True, no_active_goal=True, no_pending_dispatch=True)
        assert gate.run(lambda: ACCEPTED) == ACCEPTED


def test_logistics_first_durable_rejection_and_no_stale_release(tmp_path):
    sent = []
    with closing(ledger(tmp_path / 'db', sent)) as service:
        first = LogisticsOwner(service, 'M')
        another = LogisticsOwner(service, 'M')
        assert first.run(lambda: ACCEPTED) == ACCEPTED
        assert first.run(lambda: ACCEPTED) == ACCEPTED
        assert another.run(lambda: pytest.fail('reused ID')) == BUSY
        assert service.context()['blocked_reason'] == 'owner_busy'
        with pytest.raises(NavigationError, match='owner_busy'):
            submit(service)
        assert first.complete()
        assert another.run(lambda: ACCEPTED) == ACCEPTED
        assert not first.complete() and another.held()
        assert another.complete()
        with pytest.raises(NavigationError, match='owner_busy'):
            submit(service)
        assert not sent and submit(service, 'B')['state'] == 'ACCEPTED'


def test_run_rejection_releases_only_fresh_claim_and_ack_loss_holds(tmp_path):
    with closing(ledger(tmp_path / 'db', [])) as service:
        gate = LogisticsOwner(service, 'M')
        rejected = {'outcome': 'rejected', 'reason': 'empty'}
        assert gate.run(lambda: rejected) == rejected
        assert service.context()['ready']

        def timeout():
            raise TimeoutError

        with pytest.raises(TimeoutError):
            gate.run(timeout)
        assert gate.held()
        assert gate.run(lambda: rejected) == rejected
        assert gate.held() and not service.context()['ready']


def test_claim_committed_before_run_and_restart_requires_exact_token(tmp_path):
    path = tmp_path / 'db'
    with closing(ledger(path, [])) as service:
        def start():
            with closing(sqlite3.connect(path)) as db:
                assert db.execute('SELECT mission_id FROM logistics_claim').fetchone() == ('M',)
            return ACCEPTED

        assert LogisticsOwner(service, 'M').run(start) == ACCEPTED
        token = service.logistics_claim()['token']
    with closing(ledger(path, [])) as service:
        assert not service.context()['ready']
        assert not service.confirm_logistics_idle('wrong')
        assert LogisticsOwner(service, 'M').run(lambda: pytest.fail('replayed')) == BUSY
        assert service.confirm_logistics_idle(token)
        assert not service.confirm_logistics_idle(token)
        assert service.context()['ready']


def test_failed_claim_never_runs_callback(tmp_path):
    path = tmp_path / 'db'
    with closing(ledger(path, [])) as service:
        with closing(sqlite3.connect(path)) as db:
            db.execute("""CREATE TRIGGER deny BEFORE INSERT ON logistics_claim
                          BEGIN SELECT RAISE(ABORT, 'write failure'); END""")
        with pytest.raises(sqlite3.Error):
            LogisticsOwner(service, 'M').run(lambda: pytest.fail('unsafe approval'))
        assert service.context()['ready']


def test_race_one_winner_and_one_dispatch(tmp_path):
    with ThreadPoolExecutor(max_workers=2) as pool:
        for i in range(40):
            start = Barrier(2)
            sent = []
            with closing(ledger(tmp_path / str(i), sent)) as service:
                gate = LogisticsOwner(service, 'M')

                def logistics():
                    start.wait(timeout=3)
                    return gate.run(lambda: sent.append('M') or ACCEPTED)

                future = pool.submit(logistics)
                start.wait(timeout=3)
                try:
                    assert submit(service)['state'] == 'ACCEPTED'
                except NavigationError as exc:
                    assert exc.status == 409 and exc.reason == 'owner_busy'
                    assert future.result() == ACCEPTED and sent == ['M']
                else:
                    assert future.result() == BUSY
                    assert len(sent) == 1 and sent[0].command_id == 'A'


def test_offline_cli_only_retires_matching_interrupted_claim(tmp_path, capsys):
    path = tmp_path / 'db'
    args = ['--database', str(path)]
    with closing(ledger(path, [])) as service:
        assert LogisticsOwner(service, 'M').run(lambda: ACCEPTED) == ACCEPTED
        claim = service.logistics_claim()
        assert not service.confirm_logistics_idle(claim['token'])
        with pytest.raises(SystemExit) as locked:
            mock_cli(args + ['--confirm-logistics-idle', claim['token']])
        assert locked.value.code == 2 and 'locked' in capsys.readouterr().err
        assert service.logistics_claim() == claim
    mock_cli(args + ['--logistics-status'])
    assert literal_eval(capsys.readouterr().out) == claim
    with pytest.raises(SystemExit) as err:
        mock_cli(args + ['--confirm-logistics-idle', 'old-token'])
    assert err.value.code == 2
    with closing(ledger(path, [])) as service:
        assert service.logistics_claim() == claim and not service.context()['ready']
    mock_cli(args + ['--confirm-logistics-idle', claim['token']])
    with closing(ledger(path, [])) as service:
        assert not service.logistics_claim() and service.context()['ready']


def test_review_blocks_logistics_after_navigation_restart(tmp_path):
    path = tmp_path / 'db'
    with closing(ledger(path, [])) as service:
        submit(service)
    with closing(ledger(path, [])) as service:
        assert service.context()['blocked_reason'] == 'review'
        assert LogisticsOwner(service, 'M').run(lambda: pytest.fail('review')) == BUSY


def test_release_error_leaves_claim_in_place(tmp_path):
    path = tmp_path / 'db'
    with closing(ledger(path, [])) as service:
        owner = LogisticsOwner(service, 'M')
        assert owner.run(lambda: ACCEPTED) == ACCEPTED
        with closing(sqlite3.connect(path)) as db:
            db.execute("""CREATE TRIGGER deny BEFORE DELETE ON logistics_claim
                          BEGIN SELECT RAISE(ABORT, 'release failure'); END""")
        with pytest.raises(sqlite3.Error):
            owner.complete()
        assert owner.held()
        with closing(sqlite3.connect(path)) as db:
            db.execute('DROP TRIGGER deny')
        assert not owner.complete()  # storage recovery cannot auto-release a failed attempt
        with pytest.raises(NavigationError, match='owner_busy'):
            submit(service)


@pytest.mark.parametrize('guard', ['unconfirmed', 'known', 'pending', 'logistics'])
def test_missing_id_retirement_requires_reconciliation_and_idle_ledger(tmp_path, guard):
    path = tmp_path / 'db'
    args = ['--database', str(path), '--retire-missing', 'lost']
    tickets = []
    with closing(ledger(path, tickets)) as a:
        if guard == 'known':
            sent = submit(a, 'lost')
            a.report(tickets[0], 1, 'ACCEPTED')
            a.report(tickets[0], 2, 'SUCCEEDED', nav2_error_code=0)
        elif guard == 'pending':
            submit(a, 'other')
        elif guard == 'logistics':
            assert a.claim_logistics('mission', 'token') is None
    # Check the original ledger before a real restart can recover the pending command.
    before = path.read_bytes()
    with pytest.raises(SystemExit) as error:
        mock_cli(args if guard == 'unconfirmed' else args + ['--reconciled'])
    assert error.value.code == 2
    assert path.read_bytes() == before
    with closing(ledger(path, [])) as a:
        if guard == 'known':
            assert a.get('lost')['goal_uuid'] == sent['goal_uuid']
            assert a.get('lost')['state'] == 'ARRIVED'
        else:
            with pytest.raises(NavigationError, match='unknown_command'):
                a.get('lost')
        if guard == 'pending':
            assert a.get('other')['state'] == 'REVIEW'
        if guard == 'logistics':
            assert a.logistics_claim()['token'] == 'token'


@pytest.mark.parametrize('kind', ['missing', 'empty', 'unrelated'])
def test_retirement_never_initializes_a_ledger(tmp_path, kind):
    path = tmp_path / 'db'
    if kind == 'empty':
        path.touch()
    elif kind == 'unrelated':
        with closing(sqlite3.connect(path)) as db:
            db.execute('CREATE TABLE jobs(id INTEGER)')
    before = path.read_bytes() if path.exists() else None
    with pytest.raises(SystemExit) as error:
        mock_cli(['--database', str(path), '--retire-missing', 'lost', '--reconciled'])
    assert error.value.code == 2
    assert (path.read_bytes() if path.exists() else None) == before


@pytest.mark.parametrize('change', [
    dict(hardware=False), dict(approved=False), dict(navigation=False), dict(stopped=False),
    dict(logistics_busy=True), dict(stamp=4), dict(map_revision='replaced'), dict(pose=None),
])
def test_loss_observed_by_navigation_locks_existing_logistics_claim(tmp_path, change):
    from dataclasses import replace

    with closing(ledger(tmp_path / 'db', [])) as service:
        owner = LogisticsOwner(service, 'M')
        assert owner.run(lambda: ACCEPTED) == ACCEPTED
        trusted = service._sample
        service._sample = lambda: replace(trusted(), **change)
        service.context()
        service._sample = trusted
        assert owner.run(lambda: pytest.fail('resumed after evidence loss'))['outcome'] == 'rejected'
        assert owner.held() and not owner.complete()
        assert service.context()['blocked_reason'] == 'owner_busy'


def test_recheck_after_claim_commit_before_approval(tmp_path):
    with closing(ledger(tmp_path / 'db', [])) as service:
        trusted = service._sample()
        responses = iter([trusted, Conditions()])
        service._sample = lambda: next(responses, trusted)
        owner = LogisticsOwner(service, 'M')
        result = owner.run(lambda: pytest.fail('authorized after evidence loss'))
        assert result['outcome'] == 'rejected'
        assert owner.held() and not owner.complete()


def test_unreadable_sample_still_requires_review_when_reader_recovers(tmp_path):
    with closing(ledger(tmp_path / 'db', [])) as service:
        owner = LogisticsOwner(service, 'M')
        assert owner.run(lambda: ACCEPTED) == ACCEPTED
        trusted = service._sample
        service._sample = lambda: 1 / 0
        with pytest.raises(NavigationError, match='result_unknown'):
            service.context()
        service._sample = trusted
        assert not owner.complete()
        assert owner.held()


@pytest.mark.parametrize('flags', [
    ['--logistics-status'], ['--confirm-logistics-idle', 'stale'], ['--confirm-idle', 'A'],
])
@pytest.mark.parametrize('kind', ['missing', 'empty', 'unrelated'])
def test_offline_commands_only_open_existing_mock_ledger(tmp_path, flags, kind):
    path = tmp_path / 'db'
    if kind == 'empty':
        path.touch()
    elif kind == 'unrelated':
        with closing(sqlite3.connect(path)) as db:
            db.execute('CREATE TABLE jobs(id INTEGER)')
    before = path.read_bytes() if path.exists() else None
    with pytest.raises(SystemExit) as error:
        mock_cli(['--database', str(path), *flags])
    assert error.value.code == 2
    assert (path.read_bytes() if path.exists() else None) == before


def test_logistics_status_does_not_run_navigation_restart_recovery(tmp_path, capsys):
    path = tmp_path / 'db'
    with closing(ledger(path, [])) as service:
        submit(service)
    before = path.read_bytes()
    mock_cli(['--database', str(path), '--logistics-status'])
    assert capsys.readouterr().out.strip() == 'None'
    assert path.read_bytes() == before


@pytest.mark.parametrize('key', ['other', 'A'])
def test_idle_confirmation_cannot_reclassify_active_command_using_another_map(tmp_path, key):
    from dataclasses import replace

    path = tmp_path / 'db'
    with closing(ledger(path, [])) as service:
        sample = replace(service._sample(), map_revision='unified-map')
        service._sample = lambda: sample
        service.submit('A', 'S1', 'unified-map')
    before = path.read_bytes()
    with pytest.raises(SystemExit):
        mock_cli(['--database', str(path), '--confirm-idle', key])
    assert path.read_bytes() == before
