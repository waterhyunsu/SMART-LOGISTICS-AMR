"""Replay the classroom operator's 13 examples against A, without ROS."""
import asyncio
from contextlib import closing
from dataclasses import replace
import json
from pathlib import Path
import time
from uuid import UUID, uuid4

from aiohttp.test_utils import TestClient, TestServer

from mission_manager.navigation_http import make_app


EXAMPLES = Path(__file__).resolve().parents[4] / 'experiments/classroom_prep/operator/examples.json'
COMMANDS = '/v1/navigation/commands'


def test_operator_examples_over_http(tmp_path):
    asyncio.run(_replay(tmp_path / 'navigation.db'))


async def _replay(db_path):
    from mission_manager.navigation_commands import Conditions, NavigationCommands

    examples = json.loads(EXAMPLES.read_text(encoding='utf-8'))['examples']
    (unready, stale, s1, duplicate, conflict, busy, wrong_goal, arrived,
     home, returned, pending, review, blocked) = examples
    ready = False
    sent, canceled = [], []
    goals = {}

    def sample():
        if not ready:
            return Conditions()
        return Conditions(pose=(2.2, 2.35, 0.0), stamp=time.monotonic(), hardware=True,
                          navigation=True, approved=True, stopped=True)

    def start():
        return NavigationCommands(db_path, sample=sample, dispatch=sent.append,
                                  request_cancel=canceled.append)

    async def check(example, revision=None):
        expected = example['response']
        if 'request' in example:
            response = await client.post(COMMANDS, json=example['request'])
        else:
            response = await client.get(f"{COMMANDS}/{expected['command_id']}")
        async with response:
            body = await response.json()
            if 'rejected' in expected:
                assert response.status == 409
                assert body == {'error': 'conflict', 'reason': expected['rejected']}
                return
            assert response.status == 200
            # Fixture UUIDs are illustrative. Bind each one to the actual D dispatch.
            goal = goals.setdefault(expected['goal_uuid'], sent[-1].goal_uuid)
            assert UUID(goal).hex == goal
            assert body == dict(expected, goal_uuid=goal, revision=revision)

    async def arrive(example):
        ticket = sent[-1]
        assert service.report(ticket, 1, 'ACCEPTED')
        async with client.get(f'{COMMANDS}/{ticket.command_id}') as response:
            assert response.status == 200
            assert await response.json() == dict(example['response'], goal_uuid=ticket.goal_uuid,
                                                 state='NAVIGATING', revision=2)
        assert service.report(ticket, 2, 'SUCCEEDED', nav2_error_code=0)
        await check(example, revision=3)

    with closing(start()) as service:
        async with TestClient(TestServer(make_app(service), host='127.0.0.1')) as client:
            await check(unready)
            ready = True
            await check(stale)
            assert not sent
            await check(s1, revision=1)
            await check(duplicate, revision=1)
            await check(conflict)
            await check(busy)
            assert len(sent) == 1
            wrong = replace(sent[0], goal_uuid=uuid4().hex)
            assert not service.report(wrong, 1, 'SUCCEEDED', nav2_error_code=0)
            await check(wrong_goal, revision=1)
            await arrive(arrived)
            assert len(sent) == 1
            await check(home, revision=1)
            await arrive(returned)
            assert len(sent) == 2
            await check(pending, revision=1)
            assert [ticket.command_id for ticket in sent] == ['A03', 'A05', 'A06']
            assert len(set(goals.values())) == 3
            late = sent[-1]

    with closing(start()) as service:
        async with TestClient(TestServer(make_app(service), host='127.0.0.1')) as client:
            assert not service.report(late, 1, 'SUCCEEDED', nav2_error_code=0)
            await check(review, revision=2)
            await check(blocked)
            assert len(sent) == 3
            assert not canceled
