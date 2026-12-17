"""Gate 1 verdicts and cancellation, without a real Nav2 action server."""
from contextlib import ExitStack
import subprocess
import sys
from types import SimpleNamespace
from unittest.mock import Mock
from uuid import uuid4

import pytest

from amr_navigation import gate1_mock as gate
from test_nav2_lifecycle_gate import D_SCRIPT, run_process


@pytest.mark.parametrize('fault', [
    'receipt_attempt', 'receipt_uuid', 'lookup_id', 'lookup_context', 'missing_acceptance',
    'invalid_scenario',
])
def test_a_gate_exits_with_failure_on_insufficient_evidence(monkeypatch, fault):
    def call(node, client, req):
        if client is node.dispatch_cli:
            if fault != 'missing_acceptance':
                node.events.append('ACCEPTED')
            node.events.append('SUCCEEDED')
            return node.DispatchGoal.Response(
                result=node.DispatchGoal.Response.RESULT_ACCEPTED,
                attempt_id='stale' if fault == 'receipt_attempt' else req.attempt_id,
                nav_goal_id=uuid4().hex if fault == 'receipt_uuid' else req.nav_goal_id)
        reply = gate.GoalContext.from_msg(req).to_msg(node.LookupGoal.Response())
        reply.check_id = 'stale' if fault == 'lookup_id' else req.check_id
        if fault == 'lookup_context':
            reply.plan_version += 1
        reply.observation = reply.OBS_ARRIVED
        reply.no_pending_dispatch = True
        return reply

    monkeypatch.setattr(gate.AMockNode, 'call', call)
    scenario = 'nomral' if fault == 'invalid_scenario' else 'normal'
    monkeypatch.setattr(sys, 'argv', ['gate1_mock', 'a', scenario, '--ros-args',
                                     '-r', f'__ns:=/gate1_{uuid4().hex}'])
    with pytest.raises(SystemExit) as failure:
        gate.main()
    assert failure.value.code != 0


def test_inactive_probe_does_not_resend_if_absence_not_confirmed():
    ctx = gate.GoalContext('mission', 's', 1, 'A', 'attempt', uuid4().hex)
    node = Mock()
    node.dispatch.side_effect = ['NOT_READY', 'DUPLICATE', 'ACCEPTED']
    node.lookup.side_effect = [('UNKNOWN', False), ('REFUSED_BEFORE_SEND', False)]
    checks = []
    gate.run_inactive(node, ctx, lambda label, ok: checks.append(ok))
    assert False in checks
    assert [call.args[0] for call in node.dispatch.call_args_list] == [ctx]


def test_server_honors_cancel_during_final_feedback_interval(monkeypatch):
    server = Mock()
    server.mode.return_value = 'succeed'
    server.get_parameter.return_value.value = .1
    handle = Mock(is_cancel_requested=False)
    handle.goal_id.uuid = uuid4().bytes
    clock = SimpleNamespace(now=0.0)

    def sleep(duration):
        clock.now += duration
        handle.is_cancel_requested = True

    clock.sleep = sleep
    clock.monotonic = lambda: clock.now
    monkeypatch.setattr(gate, 'time', clock)
    gate.MockNav2Server.execute(server, handle)
    handle.canceled.assert_called_once()
    handle.succeed.assert_not_called()


@pytest.mark.parametrize('scenario,mode,delay,passes', [
    ('normal', 'abort', 0.2, False),
    ('normal', 'abotr', 0.2, False),
    ('cancel', 'succeed', 0.2, False),
    ('cancel', 'succeed', 2.0, True),
    ('dup', 'succeed', 0.2, True),
])
def test_demo_exits_according_to_requested_outcome(tmp_path, monkeypatch, scenario, mode, delay, passes):
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    namespace = '/gate1_' + uuid4().hex
    with ExitStack() as stack:
        log = run_process(stack, tmp_path, namespace, 'server', [f'mode:={mode}', f'delay_sec:={delay}'])
        completed = subprocess.run(
            [sys.executable, str(D_SCRIPT), 'demo', scenario, '--ros-args', '-r', f'__ns:={namespace}'],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=20)
        assert log.read_text().count('[GOAL]') == 1, completed.stdout
        assert (completed.returncode == 0) == passes, completed.stdout


def test_a_gate_duplicate_round_trip_sends_once(tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    namespace = '/gate1_' + uuid4().hex
    with ExitStack() as stack:
        log = run_process(stack, tmp_path, namespace, 'server', ['delay_sec:=0.2'])
        run_process(stack, tmp_path, namespace, 'd', ['wait_for_nav2_before_dispatch:=true'])
        completed = subprocess.run(
            [sys.executable, str(D_SCRIPT), 'a', 'dup', '--ros-args', '-r', f'__ns:={namespace}'],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=35)
        assert completed.returncode == 0, completed.stdout
        assert log.read_text().count('[GOAL]') == 1
