"""Ephemeral loopback only. A spy replaces the owner, with no ROS or storage."""
from http.client import HTTPConnection
import json
import sqlite3
import unittest
from unittest.mock import Mock, call

try:
    from mission_manager.navigation_commands import NavigationError
except ModuleNotFoundError as exc:
    raise unittest.SkipTest('add ros2_ws/src/mission_manager to PYTHONPATH') from exc

if __package__:
    from .server import FieldSession, serve
else:
    from server import FieldSession, serve


CONTEXT = '/v1/navigation/context'
COMMANDS = '/v1/navigation/commands'
BODY = dict(command_id='X-01', waypoint_id='S1', map_revision='교실-test')
DATA = json.dumps(BODY, ensure_ascii=False).encode()
ITEM = COMMANDS + '/X-01'


class NavigationRoutes(unittest.TestCase):
    def setUp(self):
        self.navigation = Mock(spec=['context', 'submit', 'get', 'cancel', 'mode'])
        self.navigation.mode = 'REAL'
        self.navigation.context.return_value = {'mode': 'REAL', 'ready': False}
        self.navigation.submit.return_value = dict(BODY, state='ACCEPTED')
        self.navigation.get.return_value = dict(BODY, state='NAVIGATING')
        self.navigation.cancel.return_value = dict(BODY, state='CANCELING')
        self.session = FieldSession()
        self.port, token = self.enterContext(serve(self.session, navigation=self.navigation))
        self.auth = 'Bearer ' + token

    def request(self, method, path, expected, body=b'', *, auth=None, types=None, headers=()):
        connection = HTTPConnection('127.0.0.1', self.port, timeout=3)
        try:
            connection.putrequest(method, path)
            for value in (self.auth,) if auth is None else auth:
                connection.putheader('Authorization', value)
            for value in ('application/json',) if types is None else types:
                connection.putheader('Content-Type', value)
            for k, v in headers:
                connection.putheader(k, v)
            connection.putheader('Content-Length', str(len(body)))
            connection.endheaders(body)
            response = connection.getresponse()
            data = response.read()
            self.assertEqual(response.status, expected, data)
            self.assertEqual(response.getheader('Cache-Control'), 'no-store')
            return json.loads(data)
        finally:
            connection.close()

    def test_four_calls_forward_only_the_contract_fields(self):
        self.assertEqual(self.request('GET', CONTEXT, 200), {'mode': 'REAL', 'ready': False})
        receipt = self.request('POST', COMMANDS, 200, DATA, types=('application/json; charset=UTF-8',))
        self.assertEqual(receipt, dict(BODY, state='ACCEPTED'))
        self.assertEqual(self.request('GET', ITEM, 200)['state'], 'NAVIGATING')
        self.assertEqual(self.request('POST', ITEM + '/cancel', 200)['state'], 'CANCELING')
        self.assertEqual(self.navigation.mock_calls, [
            call.context(), call.submit('X-01', 'S1', '교실-test'),
            call.get('X-01'), call.cancel('X-01')])

    def test_auth_on_every_route(self):
        for auth in ((), ('Bearer wrong',), (self.auth, self.auth)):
            for method, path in (('GET', CONTEXT), ('POST', COMMANDS),
                                 ('GET', ITEM), ('POST', ITEM + '/cancel')):
                self.request(method, path, 401, DATA if path == COMMANDS else b'', auth=auth)
        self.assertFalse(self.navigation.mock_calls)

    def test_ambiguous_commands_never_forwarded(self):
        for data in (b'', b'[1]', b'null', b'{}', b'\xff', b'[' * 2000 + b']' * 2000,
                     DATA[:-1] + b',"waypoint_id":"HOME"}', DATA.replace(b'"S1"', b'NaN'),
                     DATA.replace(b'"S1"', b'""'), DATA.replace(b'X-01', b'A.B'),
                     DATA.replace(b'X-01', b'A' * 65),
                     *(json.dumps(dict(BODY, **{k: True})).encode()
                       for k in ('approved', 'x', 'goal_uuid', 'speed', 'state', 'command_id'))):
            self.request('POST', COMMANDS, 422, data)
        for types in ((), ('text/plain',), ('application/json; charset=latin-1',),
                      ('application/json', 'application/json')):
            self.request('POST', COMMANDS, 422, DATA, types=types)
        self.request('POST', COMMANDS, 422, DATA, headers=(('Content-Encoding', 'gzip'),))
        self.request('POST', COMMANDS + '?speed=1', 422, DATA)
        self.assertFalse(self.navigation.mock_calls)

    def test_no_queries_bodies_or_encoded_slash_cancellation(self):
        for method, path in (('GET', CONTEXT), ('GET', ITEM), ('POST', ITEM + '/cancel')):
            self.request(method, path, 422, DATA)
            self.request(method, path + '?approved=1', 422)
        for method, path in (('GET', 'a%2Fb'), ('POST', 'a%2Fcancel'), ('GET', 'a.b'),
                             ('POST', 'a%0A/cancel')):
            response = self.request(method, COMMANDS + '/' + path, 422)
            self.assertEqual(response['reason'], 'invalid_id')
        self.assertFalse(self.navigation.mock_calls)

    def test_service_decisions_forwarded_storage_details_masked(self):
        for status, error, reason in ((409, 'conflict', 'owner_busy'),
                                      (404, 'not_found', 'unknown_command'),
                                      (422, 'invalid_input', 'invalid_id'),
                                      (503, 'unconfirmed', 'result_unknown')):
            self.navigation.get.side_effect = NavigationError(status, reason)
            self.assertEqual(self.request('GET', ITEM, status), dict(error=error, reason=reason))
        for exc in (sqlite3.OperationalError('private'), OSError('private')):
            self.navigation.submit.side_effect = exc
            self.assertEqual(self.request('POST', COMMANDS, 503, DATA),
                             dict(error='unconfirmed', reason='result_unknown'))

    def test_preview_and_unsafe_controls_are_unavailable(self):
        self.session.observe(1, 0, True)
        status = self.request('GET', '/v1/field/status', 200)
        self.assertFalse(status['preview_ready'])
        self.request('POST', '/v1/field/preview/S1', 409)
        self.assertIsNone(self.session.take())
        for path in (ITEM + '/approve', ITEM + '/retire', '/v1/run', '/v1/cmd_vel', '/v1/pose'):
            self.request('POST', path, 404)
        self.assertFalse(self.navigation.mock_calls)

    def test_will_not_start_over_a_pending_preview(self):
        self.session.observe(1, 0, True)
        self.session.request('S1')
        with self.assertRaises(RuntimeError):
            self.enterContext(serve(self.session, navigation=self.navigation))
