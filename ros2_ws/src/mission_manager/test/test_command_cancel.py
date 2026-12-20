"""No graph. A records intent before transport, and retains the slot after cancellation."""
from concurrent.futures import Future
from types import SimpleNamespace
from uuid import uuid4

from action_msgs.srv import CancelGoal
from logistics_msgs.srv import LookupGoal
from nav_msgs.msg import Odometry
import pytest

from mission_manager.command_cancel import CancelableExchange
from mission_manager.navigation_commands import NavigationError
from test_command_exchange import event, receipt
from test_robot_owner import MAP, ledger, submit


class Client:
    def __init__(self):
        self.messages = []
        self.reply = Future()

    def service_is_ready(self):
        return True

    def call_async(self, request):
        self.messages.append(request)
        return self.reply


@pytest.fixture
def flow(tmp_path):
    sent = []
    a = ledger(tmp_path / 'a.db', sent)
    try:
        submit(a)
        ctrl = SimpleNamespace(now=10., a=a, cancel=Client(), lookup=Client())
        x = ctrl.x = CancelableExchange(a, sent[0], MAP, ctrl.cancel, ctrl.lookup,
                                        now_ns=lambda: round(ctrl.now*1e9), clock=lambda: ctrl.now)
        a._request_cancel = x.request_cancel
        assert not x.can_cancel()
        x.receipt(receipt(x))
        assert not x.can_cancel()
        x.report(event(x, 'ACCEPTED', 1))
        assert x.can_cancel()
        assert a.cancel('A')['state'] == a.cancel('A')['state'] == 'CANCELING'
        assert not x.can_cancel()
        assert len(ctrl.cancel.messages) == 1
        info = ctrl.cancel.messages[0].goal_info
        assert bytes(info.goal_id.uuid).hex() == x.ticket.goal_uuid
        assert info.stamp.sec == info.stamp.nanosec == 0
        yield ctrl
    finally:
        a.close()


def acknowledge(f, code=0, *, wrong=False):
    info = f.cancel.messages[0].goal_info
    if wrong:
        info.goal_id.uuid = list(uuid4().bytes)
    f.cancel.reply.set_result(CancelGoal.Response(
        return_code=code, goals_canceling=[] if code else [info]))
    f.x.poll()


def terminal(f, name='CANCELED'):
    assert f.x.report(event(f.x, name, 2))
    f.x.poll()


def standstill(f):
    for _ in range(24):
        f.now += .1
        m = Odometry()
        m.header.frame_id = 'odom'
        m.child_frame_id = 'base_footprint'
        m.header.stamp.sec, m.header.stamp.nanosec = divmod(round(f.now * 1e9), 10**9)
        m.pose.pose.orientation.w = 1.
        f.x.odometry(m)
        f.x.poll()


def proof(f, **override):
    request, = f.lookup.messages
    fields = {k: getattr(request, k) for k in request.get_fields_and_field_types()}
    fields.update(observation=LookupGoal.Response.OBS_NO_ACTIVE_GOAL, no_pending_dispatch=True)
    f.lookup.reply.set_result(LookupGoal.Response(**(fields | override)))
    f.x.poll()


@pytest.mark.parametrize('first', ['event', 'response'])
def test_completion_requires_matching_stop_evidence_and_reapproval(flow, first):
    f = flow
    if first == 'event':
        terminal(f)
        acknowledge(f)
    else:
        acknowledge(f)
        terminal(f)
    assert not f.lookup.messages
    assert f.a.get('A')['state'] == 'CANCELING'
    standstill(f)
    assert f.a.get('A')['state'] == 'CANCELING'
    proof(f)
    assert f.x.closed
    assert f.a.get('A')['state'] == 'CANCELED'
    assert f.a.claim_logistics('other', 'token') == 'owner_busy'
    with pytest.raises(NavigationError):
        submit(f.a, 'different')
    assert f.a.confirm_idle('A', approved=True, no_active_goal=True, no_pending_dispatch=True)
    assert submit(f.a, 'new')['state'] == 'ACCEPTED'


@pytest.mark.parametrize('fault', ['wrong_uuid', 'no_reply', 'no_event', 'no_odom',
                                   'no_lookup', 'denied', 'outage', 'late_success'])
def test_uncertainty_never_releases_robot(flow, fault):
    f = flow
    if fault == 'outage':
        f.cancel.reply.set_exception(RuntimeError('lost'))
    elif fault == 'denied':
        acknowledge(f, CancelGoal.Response.ERROR_REJECTED)
    elif fault not in ('no_reply', 'late_success'):
        acknowledge(f, wrong=fault == 'wrong_uuid')
    if fault in ('no_odom', 'no_lookup', 'no_reply'):
        terminal(f)
    if fault == 'no_lookup':
        standstill(f)
    f.now += 30
    if fault == 'late_success':
        f.x.report(event(f.x, 'SUCCEEDED', 2))
    f.x.poll()
    assert f.x.closed
    assert f.a.get('A')['state'] == 'REVIEW'
    assert f.a.claim_logistics('other', 'token') == 'owner_busy'
    assert not f.x.report(event(f.x, 'SUCCEEDED', 55))


@pytest.mark.parametrize('mismatch', [{'check_id': 'previous'}, {'attempt_id': 'old'},
                                      {'mission_id': 'wrong'}, {'nav_goal_id': 'other'},
                                      {'no_pending_dispatch': False},
                                      {'observation': LookupGoal.Response.OBS_UNKNOWN}])
def test_reject_mismatched_stop(flow, mismatch):
    acknowledge(flow)
    terminal(flow)
    standstill(flow)
    proof(flow, **mismatch)
    assert flow.a.get('A')['state'] == 'REVIEW'


def test_stale_at_lookup_response(flow):
    acknowledge(flow)
    terminal(flow)
    standstill(flow)
    flow.now += .4
    proof(flow)
    assert flow.a.get('A')['state'] == 'REVIEW'


@pytest.mark.parametrize('first', ['event', 'response'])
def test_arrival_wins_only_with_consistent_evidence(flow, first):
    if first == 'event':
        terminal(flow, 'SUCCEEDED')
        assert flow.a.get('A')['state'] == 'CANCELING'
    acknowledge(flow, CancelGoal.Response.ERROR_GOAL_TERMINATED)
    if first != 'event':
        terminal(flow, 'SUCCEEDED')
    assert flow.a.get('A')['state'] == 'ARRIVED'


def test_success_conflicts_with_accepted_cancellation(flow):
    acknowledge(flow)
    terminal(flow, 'SUCCEEDED')
    assert flow.a.get('A')['state'] == 'REVIEW'
