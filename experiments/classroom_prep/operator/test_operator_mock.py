import unittest
from concurrent.futures import ThreadPoolExecutor
from threading import Barrier
from operator_mock import MockLedger, OperatorMock, Rejected


def review(obj):
    obj.review_idle(approved=True, no_active_goal=True, no_pending_dispatch=True)


class Contract(unittest.TestCase):
    def setUp(self):
        self.db = MockLedger()
        self.a = OperatorMock(self.db)
        self.a.observe_readiness(True)
        review(self.a)

    def send(self, command='a', stop='S1'):
        return self.a.submit(command, stop, self.a.MAP)

    def test_only_registered_points_and_current_map(self):
        for i, point in enumerate(['S3', 'S4', 'G8', '', [0, 0], {'x': 4}]):
            self.assertRaises(Rejected, self.send, f'bad-{i}', point)
        self.assertRaises(Rejected, self.a.submit, 'a', 'S1', 'airport')
        self.assertRaises(Rejected, self.send, ' ')
        self.assertEqual(self.db.mock_accepts, 0)

    def test_repeat_and_conflict(self):
        row = self.send()
        self.assertEqual(self.send(), row)
        self.assertRaises(Rejected, self.send, 'a', 'S2')
        self.assertRaises(Rejected, self.a.submit, 'a', 'S1', 'other')
        self.assertEqual(self.db.mock_accepts, 1)

    def race(self, commands):
        gate = Barrier(len(commands))
        def request(key):
            gate.wait()
            try:
                return self.send(key).goal_uuid
            except Rejected:
                return None
        with ThreadPoolExecutor(max_workers=len(commands)) as pool:
            return list(pool.map(request, commands))

    def test_concurrent_replay(self):
        results = self.race(['a'] * 8)
        self.assertEqual(len(set(results)), 1)
        self.assertEqual(self.db.mock_accepts, 1)

    def test_concurrent_distinct(self):
        self.assertEqual(self.race('abcdefgh').count(None), 7)
        self.assertEqual(self.db.mock_accepts, 1)

    def test_single_owner_both_directions(self):
        self.a.mission_owner(True)
        self.assertRaises(Rejected, self.send)
        self.a.mission_owner(False)
        self.send('fresh')
        self.assertRaises(Rejected, self.a.mission_owner, True)

    def test_readiness_loss_requires_review(self):
        row = self.send()
        self.a.observe_readiness(False)
        self.assertEqual(self.send().state, 'REVIEW')
        self.a.observe_readiness(True)
        self.assertFalse(self.a.result('a', row.goal_uuid, 'ARRIVED'))
        self.assertRaises(Rejected, self.send, 'b')
        for missing in ('approved','no_active_goal','no_pending_dispatch'):
            flags = dict(approved=True, no_active_goal=True, no_pending_dispatch=True)
            flags[missing] = False
            self.assertRaises(Rejected, self.a.review_idle, **flags)
        review(self.a)
        self.assertEqual(self.send().state, 'CLOSED_UNCONFIRMED')
        self.assertEqual(self.db.mock_accepts, 1)
        self.assertEqual(self.send('fresh').state, 'ACCEPTED')

    def test_old_or_mismatched_result(self):
        row = self.send()
        self.assertFalse(self.a.result('a', 'other', 'ARRIVED'))
        self.assertFalse(self.a.result('z', row.goal_uuid, 'ARRIVED'))
        self.assertTrue(self.a.result('a', row.goal_uuid, 'ARRIVED'))
        now = self.send('b')
        self.assertFalse(self.a.result('a', row.goal_uuid, 'ARRIVED'))
        self.assertFalse(self.a.result('b', row.goal_uuid, 'ARRIVED'))
        self.assertEqual(self.a.status('b'), now)

    def test_no_automatic_home_or_reissue(self):
        row = self.send()
        self.a.result('a', row.goal_uuid, 'ARRIVED')
        self.assertEqual(self.send().state, 'ARRIVED')
        self.assertIsNone(self.db.active)
        self.assertEqual(self.db.mock_accepts, 1)
        home = self.send('b', 'HOME')
        self.assertNotEqual(home.goal_uuid, row.goal_uuid)
        self.a.result('b', home.goal_uuid, 'ARRIVED')
        self.assertEqual(self.a.status('b').state, 'ARRIVED')
        self.assertEqual(self.db.mock_accepts, 2)

    def test_recreate_operator_blocks_unresolved(self):
        old = self.a
        row = self.send()
        self.a = OperatorMock(self.db)
        self.a.observe_readiness(True)
        self.assertEqual(self.send().state, 'REVIEW')
        self.assertRaises(Rejected, self.send, 'b')
        self.assertRaises(Rejected, old.result, 'a', row.goal_uuid, 'ARRIVED')
        self.assertEqual(self.db.mock_accepts, 1)

    def test_empty_ledger_cannot_prove_idle(self):
        self.a = OperatorMock(MockLedger())
        self.a.observe_readiness(True)
        self.assertRaises(Rejected, self.send)

    def test_uncertain_termination(self):
        for outcome in ('ABORTED','TIMEOUT','CANCELED','UNKNOWN'):
            row = self.send(outcome)
            self.a.result(outcome, row.goal_uuid, outcome)
            self.assertEqual(self.a.status(outcome).state, 'REVIEW')
            self.assertRaises(Rejected, self.send, 'next')
            review(self.a)

    def test_manual_review_cannot_replace_active_command(self):
        self.send()
        self.assertRaises(Rejected, review, self.a)
        self.assertEqual(self.db.active, 'a')


    def test_review_before_readiness_does_not_unlock_or_close_command(self):
        self.send()
        self.a.observe_readiness(False)
        self.assertRaises(Rejected, review, self.a)
        self.a.observe_readiness(True)
        self.assertEqual(self.a.status('a').state, 'REVIEW')
        self.assertRaises(Rejected, self.send, 'b')

    def test_ui_can_only_supply_the_three_request_fields(self):
        body = dict(command_id='A03', waypoint_id='S1', map_revision=self.a.MAP)
        for invalid in (None, [], {}, dict(body, approved=True), dict(body, goal_uuid='x'),
                        dict(body, x=0., y=0.), dict(body, state='ARRIVED')):
            with self.assertRaisesRegex(Rejected, 'invalid_request'):
                self.a.submit_request(invalid)
        self.assertEqual(self.db.mock_accepts, 0)
        first = self.a.submit_request(body)
        self.assertEqual(first.state, 'ACCEPTED')
        self.assertEqual(self.a.submit_request(body), first)
        self.assertEqual(self.db.mock_accepts, 1)

    def test_example_receipts_match_committed_fixture_without_fixed_uuids(self):
        import json
        from pathlib import Path
        from examples import scenarios

        def normalize(data):
            self.assertEqual(data['mode'], 'MOCK')
            self.assertIs(data['motion_authorized'], False)
            identifiers = {}
            for event in data['examples']:
                reply = event['response']
                if 'goal_uuid' in reply:
                    value = reply['goal_uuid']
                    self.assertRegex(value, r'^[a-f0-9]{32}$')
                    reply['goal_uuid'] = identifiers.setdefault(value, len(identifiers))
            self.assertEqual(len(identifiers), 3)
            return data

        fixture = json.loads(Path(__file__).with_name('examples.json').read_text(encoding='utf-8'))
        self.assertEqual(normalize(scenarios()), normalize(fixture))

    def test_busy_receipt_does_not_turn_into_a_trip_after_ack_loss(self):
        row = self.send('a')
        with self.assertRaisesRegex(Rejected, 'owner_busy'):
            self.send('b', 'HOME')
        self.a.result('a', row.goal_uuid, 'ARRIVED')
        with self.assertRaisesRegex(Rejected, 'owner_busy'):
            self.send('b', 'HOME')
        with self.assertRaisesRegex(Rejected, 'command_id_conflict'):
            self.send('b', 'S1')
        self.assertEqual(self.db.mock_accepts, 1)
        self.assertEqual(self.send('c', 'HOME').state, 'ACCEPTED')

    def test_rejected_ids_survive_recreation_and_are_queryable(self):
        self.a.observe_readiness(False)
        for key, dest, reason in [('x', 'G8', 'unknown_stop_or_map'), ('y', 'S1', 'not_ready')]:
            with self.assertRaisesRegex(Rejected, reason):
                self.send(key, dest)
        self.a = OperatorMock(self.db)
        self.a.observe_readiness(True)
        review(self.a)
        for key, reason in [('x', 'unknown_stop_or_map'), ('y', 'not_ready')]:
            with self.assertRaisesRegex(Rejected, 'command_id_conflict'):
                self.send(key, 'HOME')
            with self.assertRaisesRegex(Rejected, reason):
                self.a.status(key)
        self.assertIsNone(self.a.status('absent'))
        self.assertEqual(self.db.mock_accepts, 0)
