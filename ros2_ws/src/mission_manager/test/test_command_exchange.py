"""Wire order and identity checks for the no-load A/D MOCK exchange."""
from contextlib import closing

import pytest
from logistics_msgs.srv import DispatchGoal, ReportGoalEvent

from mission_manager.command_exchange import CommandExchange
from test_robot_owner import MAP, ledger, submit


@pytest.fixture
def session(tmp_path):
    sent = []
    with closing(ledger(tmp_path / 'db', sent)) as commands:
        submit(commands)
        exchange = CommandExchange(commands, sent[0], MAP)
        yield commands, exchange


def receipt(exchange, **changes):
    reply = DispatchGoal.Response()
    fields = dict(attempt_id=exchange.ticket.attempt_id, nav_goal_id=exchange.ticket.goal_uuid,
                  result=reply.RESULT_ACCEPTED, goal_state=reply.STATE_SENT)
    return DispatchGoal.Response(**(fields | changes))


def event(exchange, name, seq, **changes):
    req = exchange.request()
    fields = {k: getattr(req, k) for k in req.get_fields_and_field_types()}
    return ReportGoalEvent.Request(**(fields | changes), event_seq=seq,
                                   event=getattr(ReportGoalEvent.Request, 'EVENT_' + name))


@pytest.mark.parametrize('early', [True, False])
def test_receipt_is_never_arrival_and_both_orders_work(session, early):
    commands, x = session
    if not early:
        x.receipt(receipt(x))
        assert commands.get('A')['state'] == 'ACCEPTED'
    assert x.report(event(x, 'ACCEPTED', 1))
    assert not x.report(event(x, 'SUCCEEDED', 1))
    assert x.report(event(x, 'SUCCEEDED', 2))
    if early:
        assert commands.get('A')['state'] == 'NAVIGATING'
        assert not x.report(event(x, 'SUCCEEDED', 2))
        x.receipt(receipt(x))
    assert commands.get('A')['state'] == 'ARRIVED'
    assert not x.report(event(x, 'ACCEPTED', 3))


@pytest.mark.parametrize('field', ['mission_id', 'step_id', 'plan_version', 'waypoint_id',
                                   'attempt_id', 'nav_goal_id'])
def test_stale_event_cannot_take_over(session, field):
    commands, x = session
    x.receipt(receipt(x))
    wrong = 2 if field == 'plan_version' else 'old'
    assert not x.report(event(x, 'ACCEPTED', 91, **{field: wrong}))
    assert commands.get('A')['state'] == 'ACCEPTED'
    assert x.report(event(x, 'ACCEPTED', 1))
    assert commands.get('A')['state'] == 'NAVIGATING'


@pytest.mark.parametrize('changes', [{'attempt_id': 'wrong'}, {'nav_goal_id': 'wrong'},
                                     {'goal_state': DispatchGoal.Response.STATE_UNCERTAIN},
                                     {'result': DispatchGoal.Response.RESULT_NOT_READY}, None])
def test_untrusted_or_lost_receipt_overrides_pending_success(session, changes):
    commands, x = session
    assert x.report(event(x, 'ACCEPTED', 1))
    assert x.report(event(x, 'SUCCEEDED', 2))
    x.receipt(receipt(x, **changes) if changes is not None else None)
    x.receipt(receipt(x))
    assert commands.get('A')['state'] == 'REVIEW'
    assert not commands.context()['ready']


def test_result_without_acceptance_or_stop_evidence(session):
    commands, x = session
    x.receipt(receipt(x))
    x.report(event(x, 'SUCCEEDED', 1))
    assert commands.get('A')['state'] == 'REVIEW'


def test_map_mismatch_before_service_call(session):
    commands, x = session
    with pytest.raises(ValueError):
        CommandExchange(commands, x.ticket, MAP + '-different')
    assert commands.get('A')['state'] == 'REVIEW'


def test_conflicting_terminal_events_before_receipt(session):
    commands, x = session
    assert x.report(event(x, 'ACCEPTED', 1))
    assert x.report(event(x, 'SUCCEEDED', 2))
    x.report(event(x, 'ABORTED', 3))
    x.receipt(receipt(x))
    assert commands.get('A')['state'] == 'REVIEW'


def test_early_success_while_position_lost_cannot_be_recovered(session, monkeypatch):
    from mission_manager.navigation_commands import Conditions

    commands, x = session
    assert x.report(event(x, 'ACCEPTED', 1))
    with monkeypatch.context() as patch:
        patch.setattr(commands, '_sample', Conditions)
        assert not x.report(event(x, 'SUCCEEDED', 2))
    x.receipt(receipt(x))
    assert commands.get('A')['state'] == 'REVIEW'


def test_failed_hold_does_not_revive_early_success(session):
    import sqlite3

    commands, x = session
    assert x.report(event(x, 'ACCEPTED', 1))
    assert x.report(event(x, 'SUCCEEDED', 2))
    commands._db.execute("""CREATE TRIGGER deny BEFORE UPDATE ON navigation_commands
                            WHEN NEW.state='REVIEW'
                            BEGIN SELECT RAISE(ABORT, 'no write'); END""")
    with pytest.raises(sqlite3.Error):
        x.report(event(x, 'ABORTED', 3))
    commands._db.execute('DROP TRIGGER deny')
    x.receipt(receipt(x))
    assert commands.get('A')['state'] != 'ARRIVED'
    x.hold()
    assert commands.get('A')['state'] == 'REVIEW'


def test_single_delivery_despite_duplicate_queue_entry(session):
    commands, x = session
    sent = []
    assert x.dispatch(lambda req: sent.append(req) or 'pending') == 'pending'
    other = CommandExchange(commands, x.ticket, MAP)
    assert other.dispatch(sent.append) is None
    assert len(sent) == 1


@pytest.mark.parametrize('reason', ['cancel', 'hold', 'moving', 'stale'])
def test_stale_queue_is_never_dispatched(session, reason, monkeypatch):
    from dataclasses import replace

    commands, x = session
    if reason == 'cancel':
        commands.cancel('A')
    elif reason == 'hold':
        x.hold()
    else:
        sample = commands._sample()
        changes = {'stopped': False} if reason == 'moving' else {'map_revision': 'changed'}
        monkeypatch.setattr(commands, '_sample', lambda: replace(sample, **changes))
    assert x.dispatch(lambda req: pytest.fail('stale send')) is None
    assert commands.get('A')['state'] in ('REVIEW', 'CANCELING')
