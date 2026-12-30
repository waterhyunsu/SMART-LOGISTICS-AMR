"""Jazzy messages and fake futures. No ROS context, node, or device traffic."""
from concurrent.futures import Future
from dataclasses import FrozenInstanceError, replace
import math
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

try:
    import rclpy.action
    from action_msgs.msg import GoalInfo, GoalStatus
    from action_msgs.srv import CancelGoal
    from builtin_interfaces.msg import Time
    from nav2_msgs.action import NavigateToPose
    from unique_identifier_msgs.msg import UUID
except ModuleNotFoundError as exc:
    raise unittest.SkipTest('source ROS 2 Jazzy with nav2_msgs') from exc

if __package__:
    from . import nav2_transport as nav
    from .budget_bench import LegBudget, estimate
else:
    from experiments.classroom_prep.real_field import nav2_transport as nav
    from experiments.classroom_prep.real_field.budget_bench import LegBudget, estimate


POINT = (.2, -.3, math.pi / 2)
GID = 'af' * 16


class Navigation(unittest.TestCase):
    def setUp(self):
        self.t = 10.
        self.enterContext(patch.object(nav, 'time', SimpleNamespace(monotonic=lambda: self.t)))
        self.node = Mock()
        self.node.get_parameter.return_value.value = False
        self.node.get_clock.return_value.ros_time_is_active = False
        self.node.get_clock.return_value.now.return_value.to_msg.return_value = Time(sec=20)
        self.node.count_publishers.return_value = 0
        self.node.count_services.return_value = 1
        self.node.resolve_topic_name.return_value = '/bench/navigate_to_pose'
        self.publisher = SimpleNamespace(endpoint_gid=[7])
        self.node.get_publishers_info_by_topic.return_value = [self.publisher]
        factory = self.enterContext(patch.object(rclpy.action, 'ActionClient'))
        self.client = factory.return_value
        self.client.server_is_ready.return_value = True
        self.accept = self.client.send_goal_async.return_value = Future()
        self.handle = Mock(accepted=True, goal_id=UUID(uuid=list(bytes.fromhex(GID))))
        self.ack = self.handle.cancel_goal_async.return_value = Future()
        self.result = self.handle.get_result_async.return_value = Future()
        self.free = Mock(return_value=True)
        self.transport = nav.Nav2Transport(self.node, self.free)
        factory.assert_called_once_with(self.node, NavigateToPose, '/navigate_to_pose')

    def pending(self):
        self.assertEqual(self.transport.send(POINT, goal_id=GID), GID)
        self.assertEqual(self.transport.poll(), 'pending')

    def active(self):
        self.pending()
        self.accept.set_result(self.handle)
        self.assertEqual(self.transport.poll(), 'active')

    def finish(self, status, code=0):
        reply = NavigateToPose.Impl.GetResultService.Response()
        reply.status, reply.result.error_code = status, code
        self.result.set_result(reply)

    def acknowledge(self):
        self.ack.set_result(CancelGoal.Response(
            goals_canceling=[GoalInfo(goal_id=self.handle.goal_id)]))

    def lost(self):
        self.assertEqual(self.transport.poll(), 'lost')
        self.assertTrue(self.transport.reason)
        self.assertFalse(self.transport.available())
        with self.assertRaises(RuntimeError):
            self.transport.send(POINT)
        self.client.send_goal_async.assert_called_once()

    def test_snapshot_does_not_dispatch_or_consume_an_admission(self):
        snap = self.transport.snapshot()
        self.assertEqual(snap, nav.TransportSnapshot(None, None, 'idle', False, False))
        self.client.server_is_ready.assert_not_called()
        self.node.get_publishers_info_by_topic.assert_not_called()
        with self.assertRaises(FrozenInstanceError):
            snap.state = 'active'
        self.assertIsNone(self.transport.send(POINT, goal_id=GID, admit=lambda: False))
        self.assertEqual(self.transport.snapshot(), replace(snap, status_gid=bytes([7])))
        self.client.send_goal_async.assert_not_called()

    def test_snapshot_never_polls_ready_futures_or_equates_a_result_with_idle(self):
        self.pending()
        pending = nav.TransportSnapshot(GID, bytes([7]), 'pending', True, True)
        self.accept.set_result(self.handle)
        self.assertEqual(self.transport.snapshot(), pending)
        self.handle.get_result_async.assert_not_called()
        self.assertEqual(self.transport.poll(), 'active')
        active = replace(pending, state='active', pending_dispatch=False)
        self.finish(GoalStatus.STATUS_SUCCEEDED)
        self.assertEqual(self.transport.snapshot(), active)
        self.assertEqual(self.transport.poll(), 'succeeded')
        result = replace(active, state='succeeded', outstanding=False)
        self.assertEqual(self.transport.snapshot(), result)
        self.assertIsNone(self.transport.send(POINT, goal_id='be'*16, admit=lambda: False))
        self.assertEqual(self.transport.snapshot(), result)
        self.client.send_goal_async.assert_called_once()

    def test_snapshot_separates_cancel_wait_from_unanswered_dispatch(self):
        self.pending()
        self.transport.cancel()
        waiting = nav.TransportSnapshot(GID, bytes([7]), 'canceling', True, True)
        self.assertEqual(self.transport.snapshot(), waiting)
        self.accept.set_result(self.handle)
        self.assertEqual(self.transport.poll(), 'canceling')
        self.assertEqual(self.transport.snapshot(), replace(waiting, pending_dispatch=False))
        self.finish(GoalStatus.STATUS_CANCELED)
        self.assertEqual(self.transport.poll(), 'canceling')
        self.assertTrue(self.transport.snapshot().outstanding)
        self.acknowledge()
        self.assertEqual(self.transport.poll(), 'canceled')
        self.assertEqual(self.transport.snapshot(),
                         nav.TransportSnapshot(GID, bytes([7]), 'canceled', False, False))

    def test_snapshot_keeps_an_unanswered_attempt_after_retirement(self):
        self.pending()
        self.transport.retire()
        self.client.destroy.assert_not_called()
        uncertain = nav.TransportSnapshot(GID, bytes([7]), 'lost', True, True)
        self.assertEqual(self.transport.snapshot(), uncertain)
        self.accept.set_result(self.handle)
        self.assertEqual(self.transport.snapshot(), uncertain)
        self.handle.cancel_goal_async.assert_called_once_with()

    def test_retire_removes_completed_client_before_home_on_same_node(self):
        self.active()
        self.finish(GoalStatus.STATUS_SUCCEEDED)
        self.assertEqual(self.transport.poll(), 'succeeded')
        # Jazzy keeps each action client in the node's waitables until destroy().
        clients = [self.client]
        self.client.destroy.side_effect = lambda: clients.remove(self.client)
        self.transport.retire()
        self.transport.retire()
        home_client = Mock()
        with patch.object(rclpy.action, 'ActionClient', return_value=home_client):
            home = nav.Nav2Transport(self.node, self.free)
            clients.append(home_client)
        self.assertEqual(clients, [home_client])
        self.assertTrue(home.available())
        self.assertFalse(self.transport.available())
        self.assertEqual(self.transport.snapshot().state, 'succeeded')
        with self.assertRaises(RuntimeError):
            self.transport.send(POINT)

    def test_retire_idle_client_once(self):
        self.transport.retire()
        self.transport.retire()
        self.client.destroy.assert_called_once_with()
        self.assertFalse(self.transport.available())

    def test_pose_identity_and_no_implicit_second_goal(self):
        self.assertEqual(self.transport.poll(), 'idle')
        self.active()
        (goal,), kwargs = self.client.send_goal_async.call_args
        self.assertEqual(goal.pose.header.frame_id, 'map')
        self.assertEqual(goal.pose.header.stamp.sec, 20)
        self.assertEqual(goal.behavior_tree, '')
        self.assertEqual(goal.pose.pose.position.y, POINT[1])
        self.assertAlmostEqual(goal.pose.pose.orientation.z, math.sqrt(.5))
        self.assertEqual(bytes(kwargs['goal_uuid'].uuid).hex(), GID)
        self.node.count_services.assert_any_call('/bench/navigate_to_pose/_action/cancel_goal')
        with self.assertRaises(RuntimeError):
            self.transport.send(POINT)
        self.finish(GoalStatus.STATUS_SUCCEEDED)
        self.assertEqual(self.transport.poll(), 'succeeded')
        with self.assertRaises(ValueError):
            self.transport.send(POINT, goal_id=GID)
        self.client.send_goal_async.assert_called_once()
        self.client.send_goal_async.return_value = Future()
        self.assertNotEqual(self.transport.send(POINT), GID)

    def test_accept_after_owner_exit_cancels_exactly_once_without_polling(self):
        self.pending()
        self.transport.cancel()
        self.transport.retire()
        self.transport.retire()
        self.accept.set_result(self.handle)
        self.handle.cancel_goal_async.assert_called_once_with()
        self.handle.get_result_async.assert_not_called()
        self.lost()
        self.transport.retire()
        self.handle.cancel_goal_async.assert_called_once_with()

    def test_accept_queued_before_owner_exit_cancels_once(self):
        self.pending()
        self.accept.set_result(self.handle)
        self.transport.retire()
        self.lost()
        self.handle.cancel_goal_async.assert_called_once_with()

    def test_unrelated_late_goal_is_not_canceled(self):
        self.pending()
        self.transport.retire()
        self.handle.goal_id = UUID(uuid=[7]*16)
        self.accept.set_result(self.handle)
        self.lost()
        self.handle.cancel_goal_async.assert_not_called()

    def test_output_change_during_discovery_never_consumes_admission(self):
        self.free.side_effect = [True, False]
        admit = Mock(return_value=True)
        with self.assertRaises(ValueError):
            self.transport.send(POINT, goal_id=GID, admit=admit)
        admit.assert_not_called()
        self.client.send_goal_async.assert_not_called()
        self.assertIsNone(self.transport.goal_id)

    def test_veto_after_costmap_and_graph_check(self):
        def late_veto():
            self.assertEqual(self.free.call_count, 2)
            self.client.server_is_ready.assert_called_once()
            return False

        self.assertIsNone(self.transport.send(POINT, goal_id=GID, admit=late_veto))
        self.client.send_goal_async.assert_not_called()
        self.assertIsNone(self.transport.goal_id)

    def _leg(self):
        return LegBudget(GID, 'a'*32, 'rev', 2., *estimate(2.), self.t-.1)

    def test_long_plan_keeps_original_deadline_across_acceptance(self):
        leg = self._leg()
        self.transport.send(POINT, goal_id=GID, admit=lambda: True, leg=leg)
        self.t += 1.
        self.accept.set_result(self.handle)
        self.assertEqual(self.transport.poll(), 'active')
        self.t = leg.started + 105.
        self.assertEqual(self.transport.poll(), 'active')
        self.t = leg.started + leg.duration_s
        self.lost()

    def test_explicit_transport_limit_is_not_extended(self):
        leg = self._leg()
        self.transport = nav.Nav2Transport(self.node, self.free, result_s=105.)
        self.transport.send(POINT, goal_id=GID, admit=lambda: True, leg=leg)
        self.accept.set_result(self.handle)
        self.assertEqual(self.transport.poll(), 'active')
        self.t = leg.started + 105.
        self.lost()

    def test_plan_must_match_goal_and_be_fresh_through_admission(self):
        leg = self._leg()
        for bad in (replace(leg, goal_id='f'*32), replace(leg, started=self.t-.18),
                    replace(leg, duration_s=600), replace(leg, distance_m=3.)):
            with self.assertRaises(ValueError):
                self.transport.send(POINT, goal_id=GID, admit=lambda: True, leg=bad)

        def slow():
            self.t += .08
            return True
        self.assertIsNone(self.transport.send(POINT, goal_id=GID, admit=slow, leg=leg))
        self.client.send_goal_async.assert_not_called()

    def test_local_invalid_input_never_sends(self):
        for point in (None, (0, 0), (0, 0, 4.), (math.inf, 0, 0), (0, math.nan, 0),
                      (True, 1, 1), ('0', 0, 0)):
            with self.assertRaises(ValueError):
                self.transport.send(point)
        for gid in ('', '0' * 32, 'x' * 32, 'AB' * 16, b'0' * 32):
            with self.assertRaises(ValueError):
                self.transport.send(POINT, goal_id=gid)
        self.free.return_value = False
        with self.assertRaises(ValueError):
            self.transport.send(POINT)
        self.client.send_goal_async.assert_not_called()

    def test_graph_and_clock_fail_closed(self):
        cases = [
            (self.node.get_parameter.return_value, 'value', True),
            (self.node.get_clock.return_value, 'ros_time_is_active', True),
            (self.node.count_publishers, 'return_value', 1),
            (self.node.count_services, 'return_value', 2),
            (self.client.server_is_ready, 'return_value', False),
            (self.publisher, 'endpoint_gid', [0]),
            (self.node.get_publishers_info_by_topic, 'return_value', [self.publisher] * 2),
        ]
        for obj, field, value in cases:
            with patch.object(obj, field, value):
                self.assertFalse(self.transport.available())
                with self.assertRaises(RuntimeError):
                    self.transport.send(POINT)
        self.node.get_clock.return_value.now.return_value.to_msg.return_value = Time()
        with self.assertRaises(RuntimeError):
            self.transport.send(POINT)
        self.client.send_goal_async.assert_not_called()

    def test_server_replacement_between_ready_and_first_dispatch(self):
        self.assertTrue(self.transport.available())
        self.publisher.endpoint_gid = [8]
        with self.assertRaises(RuntimeError):
            self.transport.send(POINT)
        self.client.send_goal_async.assert_not_called()

    def test_server_replacement_between_legs(self):
        self.active()
        self.finish(GoalStatus.STATUS_SUCCEEDED)
        self.assertEqual(self.transport.poll(), 'succeeded')
        self.assertTrue(self.transport.available())
        self.publisher.endpoint_gid = [8]
        with self.assertRaises(RuntimeError):
            self.transport.send(POINT)
        self.client.send_goal_async.assert_called_once()

    def test_rejection_does_not_request_result(self):
        self.pending()
        self.handle.accepted = False
        self.accept.set_result(self.handle)
        self.assertEqual(self.transport.poll(), 'rejected')
        self.assertEqual(self.transport.snapshot(),
                         nav.TransportSnapshot(GID, bytes([7]), 'rejected', False, False))
        self.handle.get_result_async.assert_not_called()

    def test_wrong_uuid_never_cancels_foreign_goal(self):
        self.pending()
        self.transport.cancel()
        self.handle.goal_id = UUID()
        self.accept.set_result(self.handle)
        self.lost()
        self.handle.cancel_goal_async.assert_not_called()

    def test_late_accept_after_timeout_canceled_once_and_keeps_lock(self):
        self.pending()
        self.t += 2.
        self.lost()
        self.accept.set_result(self.handle)
        self.lost()
        self.transport.cancel()
        self.lost()
        self.handle.cancel_goal_async.assert_called_once_with()

    def test_cancel_before_accept_ack_does_not_end_attempt(self):
        self.pending()
        self.transport.cancel()
        self.accept.set_result(self.handle)
        self.assertEqual(self.transport.poll(), 'canceling')
        self.acknowledge()
        self.assertEqual(self.transport.poll(), 'canceling')
        self.transport.cancel()
        self.finish(GoalStatus.STATUS_CANCELED)
        self.assertEqual(self.transport.poll(), 'canceled')
        self.handle.cancel_goal_async.assert_called_once_with()

    def test_result_before_ack_still_needs_matching_ack(self):
        self.active()
        self.transport.cancel()
        self.finish(GoalStatus.STATUS_CANCELED)
        self.assertEqual(self.transport.poll(), 'canceling')
        self.ack.set_result(CancelGoal.Response(goals_canceling=[GoalInfo()]))
        self.lost()

    def test_result_race_does_not_report_arrival(self):
        self.active()
        self.transport.cancel()
        self.finish(GoalStatus.STATUS_SUCCEEDED)
        self.lost()

    def test_cancel_deadline_is_not_renewed(self):
        self.active()
        self.transport.cancel()
        self.acknowledge()
        self.t += 1.5
        self.transport.cancel()
        self.t += .5
        self.lost()
        self.handle.cancel_goal_async.assert_called_once_with()

    def test_result_timeout_even_with_late_success(self):
        self.active()
        self.t += 105.
        self.finish(GoalStatus.STATUS_SUCCEEDED)
        self.lost()
        self.handle.cancel_goal_async.assert_called_once_with()

    def test_endpoint_replaced(self):
        self.active()
        self.publisher.endpoint_gid = [8]
        self.lost()
        self.handle.cancel_goal_async.assert_called_once_with()

    def test_send_exception_never_retries(self):
        self.client.send_goal_async.side_effect = RuntimeError()
        self.assertEqual(self.transport.send(POINT, goal_id=GID), GID)
        self.assertEqual(self.transport.snapshot(),
                         nav.TransportSnapshot(GID, bytes([7]), 'lost', True, True))
        self.lost()

    def test_result_lost(self):
        self.active()
        self.result.set_exception(RuntimeError())
        self.lost()
        self.handle.cancel_goal_async.assert_called_once_with()

    def test_abort(self):
        self.active()
        self.finish(GoalStatus.STATUS_ABORTED, 1)
        self.assertEqual(self.transport.poll(), 'aborted')
        self.assertEqual(self.transport.snapshot(),
                         nav.TransportSnapshot(GID, bytes([7]), 'aborted', False, False))

    def test_status_success_with_error_code_is_not_success(self):
        self.active()
        self.finish(GoalStatus.STATUS_SUCCEEDED, 1)
        self.lost()

    def expire_on_read(self, future, delay):
        reply = future.result()

        def slow_read():
            self.t += delay
            return reply

        with patch.object(future, 'result', side_effect=slow_read):
            self.lost()
        self.handle.cancel_goal_async.assert_called_once_with()

    def test_acceptance_expires_mid_poll(self):
        self.pending()
        self.accept.set_result(self.handle)
        self.expire_on_read(self.accept, 2.)
        self.handle.get_result_async.assert_not_called()

    def test_result_expires_mid_poll(self):
        self.active()
        self.finish(GoalStatus.STATUS_SUCCEEDED)
        self.expire_on_read(self.result, 105.)

    def test_cancel_ack_expires_mid_poll(self):
        self.active()
        self.transport.cancel()
        self.acknowledge()
        self.expire_on_read(self.ack, 2.)
