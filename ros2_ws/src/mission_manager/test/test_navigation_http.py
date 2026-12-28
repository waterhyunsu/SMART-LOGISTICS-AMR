"""Check the local navigation HTTP boundary without ROS or a running gateway."""
import sqlite3
from unittest import IsolatedAsyncioTestCase
from unittest.mock import patch

from aiohttp.test_utils import TestClient, TestServer, make_mocked_request

from mission_manager.navigation_commands import NavigationError
from mission_manager.navigation_http import _command, make_app


CONTEXT_PATH = '/v1/navigation/context'
COMMANDS = '/v1/navigation/commands'
COMMAND = {'command_id': 'A_0-3', 'waypoint_id': 'S1', 'map_revision': 'classroom-example-01'}
RECEIPT = dict(COMMAND, goal_uuid='067c554fd6384688b62cafa184425cb2', state='ACCEPTED', revision=1)
CONTEXT = {
    'mode': 'MOCK',
    'map_revision': None,
    'waypoints': [],
    'current_pose': None,
    'ready': False,
    'blocked_reason': 'not_ready',
    'active_command_id': None,
    'can_cancel': False,
}


class Service:
    """Expose distinct snapshots to detect misrouted reads, submits, and cancels."""

    def __init__(self):
        self.calls = []

    def context(self):
        self.calls.append(('context',))
        return CONTEXT

    def submit(self, command_id, waypoint_id, map_revision):
        self.calls.append(('submit', command_id, waypoint_id, map_revision))
        return dict(RECEIPT, command_id=command_id, waypoint_id=waypoint_id,
                    map_revision=map_revision)

    def get(self, command_id):
        self.calls.append(('get', command_id))
        return dict(RECEIPT, command_id=command_id, state='NAVIGATING', revision=2)

    def cancel(self, command_id):
        self.calls.append(('cancel', command_id))
        return dict(RECEIPT, command_id=command_id, state='CANCELING', revision=3)


class TestNavigationHttp(IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.service = Service()
        server = TestServer(make_app(self.service), host='127.0.0.1')
        self.client = TestClient(server)
        self.addAsyncCleanup(self.client.close)
        await self.client.start_server()

    async def check(self, method, path, status, body, **kwargs):
        async with self.client.request(method, path, **kwargs) as response:
            self.assertEqual(response.status, status, await response.text())
            self.assertEqual(response.headers['Cache-Control'], 'no-store')
            self.assertEqual(await response.json(), body)

    async def test_four_routes_return_the_latest_snapshot_without_caching(self):
        path = COMMANDS + '/A_0-3'
        await self.check('GET', CONTEXT_PATH, 200, CONTEXT)
        await self.check('POST', COMMANDS, 200, RECEIPT, json=COMMAND)
        await self.check('GET', path, 200, dict(RECEIPT, state='NAVIGATING', revision=2))
        await self.check('POST', path + '/cancel', 200, dict(RECEIPT, state='CANCELING', revision=3))

    async def test_preserve_case_and_whitespace_for_exact_service_comparison(self):
        body = dict(COMMAND, command_id='a' * 64, waypoint_id='s1 ', map_revision='교실-01')
        await self.check('POST', COMMANDS, 200, dict(RECEIPT, **body), json=body)

    async def test_no_logistics_or_recovery_controls(self):
        for method, path, expected in [
            ('GET', '/v1/state', 404),
            ('POST', '/v1/jobs', 404),
            ('POST', COMMANDS + '/A_0-3/retire', 404),
            ('HEAD', CONTEXT_PATH, 405),
            ('HEAD', COMMANDS + '/A_0-3', 405),
        ]:
            async with self.client.request(method, path) as response:
                self.assertEqual(response.status, expected)
        self.assertEqual(self.service.calls, [])

    async def invalid(self, method, path, reason='invalid_request', **kwargs):
        await self.check(method, path, 422, {'error': 'invalid_input', 'reason': reason}, **kwargs)
        self.assertEqual(self.service.calls, [])

    async def test_only_three_named_fields_with_nonblank_codes_can_reach_submit(self):
        for body in [
            [], None, True, {},
            {'command_id': 'A_0-3', 'waypoint_id': 'S1'},
            dict(COMMAND, goal_uuid='067c554fd6384688b62cafa184425cb2'),
            dict(COMMAND, approved=True),
            dict(COMMAND, waypoint_id=12),
            dict(COMMAND, waypoint_id='\t '),
            dict(COMMAND, map_revision=False),
            dict(COMMAND, map_revision=''),
            dict(COMMAND, map_revision='\ud800'),
        ]:
            with self.subTest(body=body):
                await self.invalid('POST', COMMANDS, json=body)

    async def test_reject_ambiguous_or_malformed_json_before_submit(self):
        valid = b'{"command_id":"a","waypoint_id":"S1","map_revision":"r"}'
        for data, content_type in [
            (valid, 'text/plain'),
            (valid, 'application/json; charset=latin-1'),
            (valid[:-1] + b',"waypoint_id":"HOME"}', 'application/json'),
            (valid[:-1], 'application/json'),
            (valid.replace(b'"a"', b'NaN'), 'application/json'),
            (b'null', 'application/json'),
            (b' ' * (1024 * 1024) + valid, 'application/json'),
            (valid.replace(b'S1', b'\xff'), 'application/json'),
            (b'[' * 2000 + b']' * 2000, 'application/json'),
        ]:
            with self.subTest(content_type=content_type, size=len(data)):
                headers = {'Content-Type': content_type}
                await self.invalid('POST', COMMANDS, data=data, headers=headers)

    async def test_reject_ambiguous_content_type(self):
        headers = [('Content-Type', 'application/json'), ('Content-Type', 'text/plain')]
        # Exercise the application check even if this aiohttp parser rejects
        # duplicate singleton headers before dispatching to the application.
        request = make_mocked_request('POST', COMMANDS, headers=headers)
        with self.assertRaises(NavigationError) as rejected:
            await _command(request)
        self.assertEqual((rejected.exception.status, rejected.exception.reason),
                         (422, 'invalid_request'))

        with patch('mission_manager.navigation_http._command', wraps=_command) as parse:
            async with self.client.post(COMMANDS, json=COMMAND, headers=headers) as response:
                if response.status == 400:
                    parse.assert_not_called()
                    self.assertIn('content-type', (await response.text()).lower())
                else:
                    parse.assert_awaited_once()
                    self.assertEqual(response.status, 422)
                    self.assertEqual(response.headers['Cache-Control'], 'no-store')
                    self.assertEqual(await response.json(),
                                     {'error': 'invalid_input', 'reason': 'invalid_request'})
        self.assertEqual(self.service.calls, [])

    async def test_command_id_matches_the_entire_ascii_value_in_body_and_path(self):
        for invalid_id in ['', 1, 'a\n', '한', 'a.b', 'a' * 65]:
            with self.subTest(invalid_id=invalid_id):
                body = dict(COMMAND, command_id=invalid_id)
                await self.invalid('POST', COMMANDS, 'invalid_id', json=body)
        for encoded_id in ['a%0A', 'A%2FB', 'a' * 65]:
            with self.subTest(encoded_id=encoded_id):
                path = COMMANDS + '/' + encoded_id
                await self.invalid('GET', path, 'invalid_id')
                await self.invalid('POST', path + '/cancel', 'invalid_id')

    async def test_reject_query_and_bodies_on_bodyless_routes(self):
        path = COMMANDS + '/A_0-3'
        for method, endpoint in [('GET', CONTEXT_PATH), ('GET', path), ('POST', path + '/cancel')]:
            with self.subTest(method=method, endpoint=endpoint):
                await self.invalid(method, endpoint, json={})
                await self.invalid(method, endpoint + '?approved=true')
        await self.invalid('POST', COMMANDS + '?approved=true', json=COMMAND)

    async def test_preserve_service_errors_and_mask_storage_failures(self):
        for error, status, code, reason in [
            (NavigationError(404, 'unknown_command'), 404, 'not_found', 'unknown_command'),
            (NavigationError(409, 'retired_command'), 409, 'conflict', 'retired_command'),
            (NavigationError(503, 'result_unknown'), 503, 'unconfirmed', 'result_unknown'),
            (sqlite3.OperationalError('locked'), 503, 'unconfirmed', 'result_unknown'),
            (OSError('disk full'), 503, 'unconfirmed', 'result_unknown'),
        ]:
            with self.subTest(error=error), patch.object(self.service, 'get', side_effect=error):
                body = {'error': code, 'reason': reason}
                await self.check('GET', COMMANDS + '/A_0-3', status, body)
