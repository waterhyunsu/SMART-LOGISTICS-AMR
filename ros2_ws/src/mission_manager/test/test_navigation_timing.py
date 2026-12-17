"""Order dispatch, status and lookup callbacks on the real A state machine."""
from types import SimpleNamespace

import pytest
from rclpy.task import Future

from logistics_msgs.srv import DispatchGoal, LookupGoal, ReportGoalEvent
from mission_manager.navigation_services import NavigationServices
from mission_manager.node import NavigationObservation
from test_preflight import one_bag


@pytest.fixture
def trip(tmp_path, monkeypatch):
    with one_bag(tmp_path / 'mission.sqlite') as node:
        node.observe_slots(False, False)
        assert node.arrive(node.claim_next_goal().step_id)
        node.observe_slots(True, False)
        assert node.handoff('load', node.state.mission_id, 'a-p') == 'accepted'
        goal = node.claim_next_goal()
        nav = NavigationServices(node, request_stop=lambda _: None)
        clock = SimpleNamespace(now=10., send_delay=0., lookup_delay=0.)
        monkeypatch.setattr('mission_manager.navigation_services.monotonic', lambda: clock.now)
        receipt = Future()
        context = {}
        lookups = []

        def dispatch(req):
            context.update({k: getattr(req, k) for k in req.get_fields_and_field_types()})
            clock.now += clock.send_delay
            return receipt

        def lookup(req):
            future = Future()
            lookups.append((req.check_id, future))
            clock.now += clock.lookup_delay
            return future

        for client, send in [(nav.dispatch_client, dispatch), (nav.lookup_client, lookup)]:
            monkeypatch.setattr(client, 'service_is_ready', lambda: True)
            monkeypatch.setattr(client, 'call_async', send)

        def acknowledge(state=DispatchGoal.Response.STATE_SENT):
            receipt.set_result(DispatchGoal.Response(
                result=DispatchGoal.Response.RESULT_ACCEPTED, goal_state=state,
                attempt_id=goal.attempt_id, nav_goal_id=context['nav_goal_id']))

        def start(*, acknowledged=True, accepted=True):
            assert nav.dispatch(goal)
            if acknowledged:
                acknowledge()
            if accepted:
                report(ReportGoalEvent.Request.EVENT_ACCEPTED, 1)

        def report(event=ReportGoalEvent.Request.EVENT_SUCCEEDED, seq=2, error=0):
            req = ReportGoalEvent.Request(**context, event=event, event_seq=seq, nav2_error_code=error)
            return nav._report_event(req, ReportGoalEvent.Response())

        def answer(observation, *, mismatch=False):
            check, future = lookups[-1]
            future.set_result(LookupGoal.Response(
                **context, check_id='stale' if mismatch else check, observation=observation,
                no_pending_dispatch=observation == LookupGoal.Response.OBS_NO_ACTIVE_GOAL))

        yield SimpleNamespace(node=node, nav=nav, clock=clock, start=start,
                              report=report, answer=answer, goal=goal, acknowledge=acknowledge)


@pytest.mark.parametrize('fault', ['unknown', 'mismatch', 'timeout'])
def test_success_cannot_overtake_failed_active_lookup(trip, fault):
    trip.start()
    trip.nav._poll()  # active, with a lookup in flight
    if fault == 'timeout':
        trip.clock.now += 5.
    else:
        observation = (LookupGoal.Response.OBS_UNKNOWN if fault == 'unknown'
                       else LookupGoal.Response.OBS_ARRIVED)
        trip.answer(observation, mismatch=fault == 'mismatch')
    # ReportGoalEvent is dispatched before the next timer tick.
    assert not trip.report().handled
    assert trip.node.state.recovery_required and not trip.node.state.waiting
    assert trip.node.current_goal() == trip.goal
    assert trip.nav.lookup() is not None
    trip.answer(LookupGoal.Response.OBS_ARRIVED)
    trip.nav._poll()
    assert trip.node.state.waiting and not trip.node.state.recovery_required


@pytest.mark.parametrize('fault', ['no_receipt', 'no_acceptance', 'result_error'])
def test_success_requires_receipt_acceptance_and_consistent_result(trip, fault):
    trip.start(acknowledged=fault != 'no_receipt', accepted=fault != 'no_acceptance')
    trip.report(error=103 if fault == 'result_error' else 0)
    trip.clock.now += 5.
    trip.nav._poll()
    assert trip.node.state.recovery_required and not trip.node.state.waiting
    assert trip.node.current_goal() == trip.goal


@pytest.mark.parametrize('delay', [5., -.1])
def test_dispatch_deadline_includes_send_call(trip, delay):
    trip.clock.send_delay = delay
    trip.start()
    trip.nav._poll()
    assert trip.node.state.recovery_required and trip.node.current_goal() == trip.goal


@pytest.mark.parametrize('delay', [2., 5., -.1])
def test_lookup_and_resume_age_include_send_call(trip, delay):
    trip.start()
    trip.node.observe_slots(False, False)
    trip.nav._poll()
    assert trip.node.state.recovery_required
    trip.node.observe_slots(True, False)
    trip.clock.lookup_delay = delay
    lookup = trip.nav.lookup()
    trip.answer(LookupGoal.Response.OBS_NO_ACTIVE_GOAL)
    trip.nav._poll()
    assert trip.nav.bag_resume() == {'slots': [1], 'ready': False}
    if delay < 0 or delay >= 5.:
        assert trip.nav.last_report.observation is NavigationObservation.TIMEOUT
        assert trip.nav.approve_retry(lookup, explicitly_approved=True) is None
    else:
        assert trip.nav.last_report.observation is NavigationObservation.NO_ACTIVE_GOAL


@pytest.mark.parametrize('recovered', [False, True])
def test_arrival_write_failure_preserves_retryable_recovery(trip, recovered):
    trip.start()
    if recovered:
        trip.report(ReportGoalEvent.Request.EVENT_UNCERTAIN)
        assert trip.nav.lookup() is not None
        trip.answer(LookupGoal.Response.OBS_ARRIVED)
    trip.node.state.db.execute('PRAGMA query_only=ON')
    if recovered:
        trip.nav._poll()
        assert trip.nav.last_report.observation is NavigationObservation.UNKNOWN
    else:
        assert not trip.report().handled
    assert trip.node.state.recovery_required and not trip.node.state.waiting
    assert trip.node.current_goal() == trip.goal
    trip.node.state.db.execute('PRAGMA query_only=OFF')
    assert trip.nav.lookup() is not None
    trip.answer(LookupGoal.Response.OBS_ARRIVED)
    trip.nav._poll()
    assert trip.node.state.waiting and not trip.node.state.recovery_required


@pytest.mark.parametrize('state', [DispatchGoal.Response.STATE_SENT, DispatchGoal.Response.STATE_ABORTED])
def test_early_success_waits_for_dispatch_receipt(trip, state):
    trip.start(acknowledged=False)
    assert trip.report().handled
    assert not trip.node.state.waiting and not trip.node.state.recovery_required
    trip.acknowledge(state)
    trip.nav._poll()
    assert trip.node.state.waiting == (state == DispatchGoal.Response.STATE_SENT)
    assert trip.node.state.recovery_required == (state == DispatchGoal.Response.STATE_ABORTED)
