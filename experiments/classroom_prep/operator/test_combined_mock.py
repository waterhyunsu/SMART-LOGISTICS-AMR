"""Bidirectional HTTP checks for the shared A/E fixture. No ROS, E server or robot."""
import asyncio
import importlib.util
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch


NAV = '/v1/navigation/commands'
CONTEXT = '/v1/navigation/context'
RUN = '/v1/run'
BUSY = {'outcome': 'rejected', 'reason': 'owner_busy'}
CONFLICT = {'error': 'conflict', 'reason': 'owner_busy'}


@unittest.skipUnless(importlib.util.find_spec('aiohttp'), 'install aiohttp for loopback checks')
class Combined(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        # Keep the existing operator-only tests runnable without installing ROS.
        root = Path(__file__).resolve().parents[3]
        paths = [str(root / 'ros2_ws/src/mission_manager'), str(root / 'web_control')]
        self.enterContext(patch('sys.path', paths + sys.path))
        tmp = self.enterContext(tempfile.TemporaryDirectory())
        self.database = Path(tmp) / 'ledger.sqlite'
        await self.open()

    async def open(self):
        from aiohttp.test_utils import TestClient, TestServer
        from combined_mock import create_app
        app = create_app(self.database, 'hold', interval=.02, speed_scale=30)
        self.client = await self.enterAsyncContext(TestClient(TestServer(app, host='127.0.0.1')))
        self.mid = {'mission_id': (await self.get('/v1/state'))['mission_id']}
        self.order = dict(self.mid, job_id='bag', pickup='PICKUP_1', dropoff='DROP_1')
        self.command = dict(command_id='go', waypoint_id='S1', map_revision='classroom-example-01')

    async def get(self, path):
        async with self.client.get(path) as res:
            self.assertEqual(res.status, 200)
            return await res.json()

    async def post(self, path, data=None, status=200):
        async with self.client.post(path, json=data) as res:
            self.assertEqual(res.status, status, await res.text())
            return await res.json()

    async def wait(self, path, predicate):
        async with asyncio.timeout(7):
            while not predicate(state := await self.get(path)):
                await asyncio.sleep(.02)
            return state

    async def test_invalid_or_ambiguous_input_never_claims(self):
        await self.post('/v1/jobs', dict(self.order, pickup='unknown'), 422)
        await self.post('/v1/jobs', self.order)
        await self.post(RUN, dict(self.mid, approved=True), 422)
        twice = '{"mission_id":"bad","mission_id":"%s"}' % self.mid['mission_id']
        async with self.client.post(RUN, data=twice, headers={'Content-Type': 'application/json'}) as res:
            self.assertEqual(res.status, 422)
        self.assertFalse((await self.get('/v1/state'))['run_authorized'])
        self.assertTrue((await self.get(CONTEXT))['ready'])

    async def test_navigation_blocks_run_including_cancel_and_restart(self):
        await self.post('/v1/jobs', self.order)
        self.assertTrue((await self.get(CONTEXT))['ready'])
        receipt = await self.post(NAV, self.command)
        self.assertEqual((await self.post(NAV, self.command))['goal_uuid'], receipt['goal_uuid'])
        self.assertEqual(await self.post(RUN, self.mid), BUSY)
        await self.post(NAV + '/go/cancel')
        await self.wait(NAV + '/go', lambda r: r['state'] == 'CANCELED')
        self.assertEqual(await self.post(RUN, self.mid), BUSY)
        self.assertFalse((await self.get('/v1/state'))['run_authorized'])
        await self.client.close()
        await self.open()
        await self.post('/v1/jobs', self.order)
        self.assertEqual(await self.post(RUN, self.mid), BUSY)

    async def test_logistics_holds_across_handoffs_and_home(self):
        self.assertEqual((await self.post(RUN, self.mid))['outcome'], 'rejected')
        self.assertTrue((await self.get(CONTEXT))['ready'])
        registered = await self.post('/v1/jobs', self.order)
        self.assertEqual(await self.post('/v1/jobs', self.order), registered)
        await self.post('/v1/jobs', dict(self.order, dropoff='HOME'), 409)
        await self.post(RUN, dict(mission_id='stale'), 409)
        for _ in range(2):
            self.assertEqual((await self.post(RUN, self.mid))['outcome'], 'accepted')
        self.assertEqual((await self.get(CONTEXT))['blocked_reason'], 'owner_busy')
        self.assertEqual(await self.post(NAV, self.command, 409), CONFLICT)
        for kind in ('PICKUP', 'DROPOFF'):
            state = await self.wait('/v1/state', lambda s: s['bag_slots']['handoff_ready'])
            self.assertEqual(state['current_goal']['step_id'], 'bag-' + kind)
            self.assertEqual(await self.post(NAV, dict(self.command, command_id=kind), 409), CONFLICT)
            ack = dict(self.mid, step_id='bag-' + kind, event_id=kind)
            for _ in range(2):
                self.assertEqual(await self.post('/v1/handoffs', ack), {'outcome': 'accepted'})
        self.assertEqual((await self.get('/v1/state'))['mission_status'], 'returning_home')
        self.assertEqual(await self.post(NAV, dict(self.command, command_id='home'), 409), CONFLICT)
        await self.wait('/v1/state', lambda s: s['mission_status'] == 'completed')
        self.assertTrue((await self.get(CONTEXT))['ready'])
        self.assertEqual(await self.post(NAV, self.command, 409), CONFLICT)
        self.assertEqual((await self.post(NAV, dict(self.command, command_id='next')))['state'],
                         'ACCEPTED')

    async def test_restart_never_transfers_logistics_ownership(self):
        await self.post('/v1/jobs', self.order)
        self.assertEqual((await self.post(RUN, self.mid))['outcome'], 'accepted')
        previous = self.mid
        await self.client.close()
        await self.open()
        self.assertNotEqual(previous, self.mid)
        self.assertEqual(await self.post(NAV, self.command, 409), CONFLICT)
        await self.post('/v1/jobs', self.order)
        self.assertEqual(await self.post(RUN, self.mid), BUSY)

    async def test_concurrent_run_and_go_admit_only_one(self):
        await self.post('/v1/jobs', self.order)
        async with asyncio.TaskGroup() as group:
            run = group.create_task(self.post(RUN, self.mid))
            move = group.create_task(self.client.post(NAV, json=self.command))
        async with move.result() as res:
            if run.result()['outcome'] == 'accepted':
                self.assertEqual(res.status, 409)
                self.assertEqual(await res.json(), CONFLICT)
            else:
                self.assertEqual(run.result(), BUSY)
                self.assertEqual(res.status, 200)
                self.assertEqual((await res.json())['state'], 'ACCEPTED')
