"""E's actual HTTP routes and REAL-mode validation. No device or ROS graph."""
import sqlite3

import pytest

from .navigation import FieldNavigation
from .test_destinations import EXTRA, packet
from .test_navigation import FakeDriver, Transport, Trial, initial_observation
from .test_web_control import ROOT, action, finish, panel, prepare


class SyntheticField(Trial):
    def __init__(self, folder):
        files, self.revision = packet(folder/'fixture', extra=EXTRA)
        self.points = files.load(self.revision)
        self.driver, self.nav = FakeDriver(), Transport()
        self.now, self.stamp_shift = 10., 0
        self.data = initial_observation(self.now, self.revision, self.points['HOME'])
        self.app = FieldNavigation(folder/'owner.db', self.revision, files, self.nav,
                                   self.driver, clock=lambda: self.now, clock_ns=self.ns)
        self.tick()


@pytest.mark.parametrize('stop', ['S1', 'S2', 'G1', 'G2'])
def test_real_contract_only_separate_home_approval(tmp_path, monkeypatch, stop):
    pytest.importorskip('app.navigation')
    monkeypatch.setenv('MOVEIT_TEST_E_NAVIGATION', '1')
    t = SyntheticField(tmp_path)
    journal = tmp_path/'e.db'
    try:
        ids, goals = set(), set()
        for index, target in enumerate((stop, 'HOME')):
            # Reopen the console between legs. No automatic return or reapproval.
            with panel(t.app, journal, revision=t.revision) as (fc, client):
                state = client.get(ROOT).json()
                assert state['context']['mode'] == 'REAL'
                assert target in state['context']['waypoints']
                assert prepare(client, target, t.revision).status_code == 200
                p = fc.pending()
                assert p.command_id not in ids
                ids.add(p.command_id)
                assert action(client, p).status_code == 409
                assert len(t.nav.sent) == index
                fc.grant(p, t.app.grant)
                receipt = action(client, p).json()
                assert receipt['state'] == 'ACCEPTED' and receipt['goal_uuid'] not in goals
                goals.add(receipt['goal_uuid'])
                finish(t, p)
                assert client.get(ROOT).json()['receipt']['state'] == 'ARRIVED'
                assert len(t.nav.sent) == index + 1
        with sqlite3.connect(journal) as db:
            assert db.execute('SELECT waypoint_id, attempts, state FROM nav_commands ORDER BY rowid'
                              ).fetchall() == [(stop, 1, 'ARRIVED'), ('HOME', 1, 'ARRIVED')]
    finally:
        t.app.close()
