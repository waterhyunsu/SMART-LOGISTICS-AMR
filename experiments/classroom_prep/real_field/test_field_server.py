"""Exercise the stationary field API over loopback without starting ROS."""
from http.client import HTTPConnection
import json
import math
import unittest

if __package__:
    from .server import FieldSession, serve
else:  # unittest discover -s experiments/classroom_prep/real_field
    from server import FieldSession, serve


class FieldCase(unittest.TestCase):
    def setUp(self):
        self.now = 10.0
        self.session = FieldSession(clock=lambda: self.now)


class TestFieldHTTP(FieldCase):
    def setUp(self):
        super().setUp()
        self.port, token = self.enterContext(serve(self.session))
        self.auth = 'Bearer ' + token

    def call(self, method, path, expected, *, auth=None, body=b''):
        connection = HTTPConnection('127.0.0.1', self.port, timeout=3)
        try:
            connection.putrequest(method, path)
            for value in (self.auth,) if auth is None else auth:
                connection.putheader('Authorization', value)
            connection.putheader('Content-Length', str(len(body)))
            connection.endheaders(body)
            response = connection.getresponse()
            data = response.read()
            self.assertEqual(response.status, expected, data)
            self.assertEqual(response.getheader('Cache-Control'), 'no-store')
            return json.loads(data)
        finally:
            connection.close()

    def test_missing_wrong_and_duplicate_credentials(self):
        self.session.observe(1, 0, True)
        for auth in ((), ('Bearer wrong',), (self.auth, self.auth)):
            for method, path in (('GET', '/v1/field/status'), ('POST', '/v1/field/preview/S1')):
                with self.subTest(method=method, header_count=len(auth)):
                    self.assertEqual(self.call(method, path, 401, auth=auth),
                                     {'error': 'unauthorized'})
        self.assertIsNone(self.session.take())

    def test_no_dispatch_or_target_override(self):
        self.session.observe(1, 0, True)
        for method, path, code in (
            ('POST', '/v1/navigation/commands', 404),
            ('POST', '/v1/run', 404),
            ('POST', '/v1/field/dispatch/S1', 404),
            ('GET', '/openapi.json', 404),
            ('POST', '/v1/field/status', 405),
            ('GET', '/v1/field/preview/S1', 405),
            ('POST', '/v1/field/preview/HOME', 422),
            ('POST', '/v1/field/preview/S1?target=S2', 422),
        ):
            with self.subTest(path=path):
                self.call(method, path, code)
        self.call('POST', '/v1/field/preview/S1', 422, body=b'{"destination":"S2"}')
        self.assertIsNone(self.session.take())

    def test_preview_only_allows_one_request_until_result(self):
        status = self.call('GET', '/v1/field/status', 200)
        self.assertFalse(status['source_fresh'])
        self.assertFalse(status['preview_ready'])
        self.assertEqual(status['temporary_targets'], ['S1', 'S2'])
        self.call('POST', '/v1/field/preview/S1', 409)
        self.session.observe(4, 1, True)
        receipt = self.call('POST', '/v1/field/preview/S1', 202)
        self.assertIs(receipt['motion_authorized'], False)
        self.assertEqual(receipt['mode'], 'REAL')
        self.call('POST', '/v1/field/preview/S2', 409)
        job = self.session.take()
        self.assertEqual(job.request_id, receipt['request_id'])
        self.assertEqual(job.destination, 'S1')
        self.assertIsNone(self.session.take())
        self.call('POST', '/v1/field/preview/S2', 409)
        self.assertTrue(self.call('GET', '/v1/field/status', 200)['preview_busy'])
        self.assertTrue(self.session.finish(job, 1.25, 1.5))
        status = self.call('GET', '/v1/field/status', 200)
        self.assertIs(status['motion_authorized'], False)
        self.assertFalse(status['preview_busy'])
        self.assertEqual((status['scans'], status['near_frames']), (4, 1))
        self.assertEqual(status['last_preview'], {
            'request_id': job.request_id, 'destination': 'S1',
            'outbound_plan_m': 1.25, 'return_plan_m': 1.5,
        })
        self.call('POST', '/v1/field/preview/S2', 202)
        self.assertIsNone(self.call('GET', '/v1/field/status', 200)['last_preview'])
        self.now += .5
        self.call('POST', '/v1/field/preview/S1', 409)
        self.assertIsNone(self.session.take())


class TestFieldSession(FieldCase):
    def test_gap_between_observations_rejects_late_result_for_same_target(self):
        self.session.observe(1, 0, True)
        self.session.request('S1')
        old = self.session.take()
        self.now += .5
        self.session.observe(2, 0, True)
        self.session.request('S1')
        new = self.session.take()
        self.assertNotEqual(old.request_id, new.request_id)
        self.assertFalse(self.session.finish(old, 1, 2))
        self.assertTrue(self.session.finish(new, 3, 4))
        self.assertFalse(self.session.finish(new, 5, 6))
        self.assertEqual(self.session.status()['last_preview']['outbound_plan_m'], 3)
        self.now += .5
        self.assertIsNone(self.session.status()['last_preview'])

    def test_result_expires_even_without_a_status_poll(self):
        self.session.observe(1, 0, True)
        self.session.request('S2')
        job = self.session.take()
        self.now += .5
        self.assertFalse(self.session.finish(job, 1, 2))
        self.assertFalse(self.session.status()['source_fresh'])
        self.assertIsNone(self.session.status()['last_preview'])

    def test_planner_loss_invalidates_pending_and_active_work(self):
        self.session.observe(1, 0, True)
        self.session.request('S1')
        self.session.observe(2, 0, False)
        self.assertIsNone(self.session.take())
        self.assertIsNone(self.session.request('S1'))
        self.session.observe(3, 0, True)
        self.session.request('S1')
        job = self.session.take()
        self.session.observe(4, 0, False)
        self.assertFalse(self.session.finish(job, 1, 2))
        self.assertFalse(self.session.status()['preview_ready'])

    def test_invalid_frame_counters_invalidate_the_source(self):
        self.session.observe(5, 2, True)
        self.session.request('S1')
        for scans, near in ((5, 2), (6, 1), (6, 4), (6, 7)):
            with self.subTest(scans=scans, near=near):
                with self.assertRaises(ValueError):
                    self.session.observe(scans, near, True)
                self.assertFalse(self.session.status()['source_fresh'])
                self.assertIsNone(self.session.take())

    def test_invalid_distance_on_either_leg_discards_the_pair_and_releases_slot(self):
        self.session.observe(1, 0, True)
        for value in (0, -1, math.nan, math.inf):
            for outbound, inbound in ((value, 1), (1, value)):
                with self.subTest(outbound=outbound, inbound=inbound):
                    self.assertIsNotNone(self.session.request('S2'))
                    job = self.session.take()
                    self.assertFalse(self.session.finish(job, outbound, inbound))
                    status = self.session.status()
                    self.assertFalse(status['preview_busy'])
                    self.assertIsNone(status['last_preview'])


class FivePointPreview(FieldCase):
    def test_preview_is_opt_in_and_does_not_dispatch(self):
        with self.assertRaises(ValueError):
            self.session.request('G1')
        session = FieldSession(five_points=True)
        session.observe(1, 0, True)
        assert session.status()['temporary_targets'] == ['S1', 'S2', 'G1', 'G2']
        for key in session.status()['temporary_targets']:
            request = session.request(key)
            assert session.take() == request
            assert session.finish(request, .7, .75)
            assert session.status()['last_preview']['destination'] == key
            assert session.status()['motion_authorized'] is False
        with self.assertRaises(ValueError):
            session.request('HOME')
