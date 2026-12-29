"""Only a closed, confirmed outbound reservation may identify a retained success."""
import sqlite3

import pytest

from mission_manager.navigation_commands import Conditions, NavigationCommands
from .previous_goal import previous_f75


REVISION = 'd' * 64


def ledger(root, received):
    return NavigationCommands(root/'owner.db', sample=lambda: Conditions(
        map_revision=REVISION, waypoints=('HOME', 'F75'), pose=(0., 0., 0.),
        stamp=1., hardware=True, navigation=True, approved=True, stopped=True),
        dispatch=received.append, request_cancel=lambda _: None,
        clock=lambda: 1., ledger_identity='REAL/' + REVISION)


@pytest.fixture
def arrived(tmp_path):
    received = []
    book = ledger(tmp_path, received)
    try:
        book.submit('outbound', 'F75', REVISION)
        ticket, = received
        assert book.report(ticket, 1, 'ACCEPTED')
        assert book.report(ticket, 2, 'SUCCEEDED', nav2_error_code=0, stopped=True,
                           no_active_goal=True, no_pending_dispatch=True)
    finally:
        book.close()
    return ticket.goal_uuid


def test_no_creation_or_rewrite(tmp_path):
    path = tmp_path / 'owner.db'
    assert previous_f75(tmp_path, REVISION) is None and not path.exists()
    path.write_bytes(b'not an owner ledger')
    with pytest.raises(ValueError):
        previous_f75(tmp_path, REVISION)
    assert path.read_bytes() == b'not an owner ledger'


def test_only_last_confirmed_f75(tmp_path, arrived):
    before = (tmp_path/'owner.db').read_bytes()
    assert previous_f75(tmp_path, REVISION) == arrived
    assert before == (tmp_path/'owner.db').read_bytes()
    with pytest.raises(ValueError):
        previous_f75(tmp_path, 'e'*64)
    book = ledger(tmp_path, [])
    try:
        with pytest.raises(ValueError):
            previous_f75(tmp_path, REVISION)
        book.submit('return', 'HOME', REVISION)
    finally:
        book.close()
    assert previous_f75(tmp_path, REVISION) is None


@pytest.mark.parametrize('field, value', [
    ('state', 'REVIEW'), ('state', 'CLOSED_UNCONFIRMED'), ('state', 'CANCELED'),
    ('accepted', 0), ('slot', 1), ('cancel_requested', 1), ('waypoint_id', 'HOME'),
    ('map_revision', 'other'), ('goal_uuid', '0'*32), ('goal_uuid', 'garbage'),
])
def test_unconfirmed_or_wrong_goal(tmp_path, arrived, field, value):
    with sqlite3.connect(tmp_path/'owner.db') as db:
        db.execute(f'UPDATE navigation_commands SET {field}=?', (value,))
    assert previous_f75(tmp_path, REVISION) is None
