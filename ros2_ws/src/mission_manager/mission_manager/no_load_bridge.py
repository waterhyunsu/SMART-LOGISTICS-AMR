"""Opt-in, single-executor HTTP ledger to A/D bridge. No REAL entry point."""
from collections import deque
from dataclasses import replace
import math
import os
from time import monotonic

from action_msgs.srv import CancelGoal
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.qos import qos_profile_sensor_data

from logistics_msgs.srv import DispatchGoal, LookupGoal, ReportGoalEvent
from mission_manager.command_cancel import CancelableExchange
from mission_manager.navigation_commands import NavigationCommands
from mission_manager.navigation_services import _matches


class NoLoadBridge:
    """Owned by the caller's isolated A node. The caller supplies the map and observations.

    Only one command can be queued, dispatched or canceling. HTTP callbacks and
    spin_once must be serialized. Never block a ROS service while waiting for D.
    result_timeout is an isolated MOCK budget in seconds from the later of
    D's receipt and Nav2 acceptance. An initiated cancel uses its own timeout.
    """

    def __init__(self, node, database, sample, map_revision, *, timeout=6.0,
                 result_timeout=30.0):
        if (os.getenv('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'OFF'
                or any(map(os.getenv, ('ROS_STATIC_PEERS', 'ROS_DISCOVERY_SERVER',
                                        'ROS_LOCALHOST_ONLY', 'FASTRTPS_DEFAULT_PROFILES_FILE',
                                        'FASTDDS_DEFAULT_PROFILES_FILE', 'FASTDDS_ENVIRONMENT_FILE',
                                        'CYCLONEDDS_URI')))):
            raise RuntimeError('no-load bridge requires isolated MOCK discovery')
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError('invalid transport timeout')
        if not math.isfinite(result_timeout) or result_timeout <= 0:
            raise ValueError('invalid movement result timeout')
        self._result_timeout = result_timeout
        self._node = node
        self._read = sample
        self._revision = map_revision
        self._timeout = timeout
        self._queued = deque()
        self._exchange = None
        self._receipt = None
        self._dispatch = node.create_client(DispatchGoal, 'dispatch_goal')
        self._lookup = node.create_client(LookupGoal, 'lookup_goal')
        self._cancel = node.create_client(CancelGoal, 'cancel_navigation_goal')
        self.commands = NavigationCommands(database, sample=self._sample,
                                           dispatch=self._queued.append,
                                           request_cancel=self._request_cancel)
        self._reports = node.create_service(ReportGoalEvent, 'report_goal_event', self._report)
        self._odom = node.create_subscription(Odometry, 'odom', self._position,
                                              qos_profile_sensor_data)
        self._timer = node.create_timer(.025, self._poll, clock=Clock(
            clock_type=ClockType.STEADY_TIME))

    def services_ready(self):
        return all(cli.service_is_ready() for cli in (self._dispatch, self._lookup, self._cancel))

    def _sample(self):
        obs = self._read()
        # HTTP can run between ticks. The ledger lock prevents calling hold()
        # here. Close this exchange and let _observe persist REVIEW on this
        # sample, so a later manual reconciliation can take a fresh sample.
        if not self._queued and self._expired():
            self._exchange.closed = True
            return replace(obs, navigation=False, cancel_available=False,
                           result_timeout=self._result_deadline is not None)
        available = (obs.cancel_available is True and not self._queued
                     and self._exchange is not None
                     and self._exchange.can_cancel())
        return replace(obs, navigation=(obs.navigation is True and self.services_ready()
                                        and obs.map_revision == self._revision),
                       cancel_available=available)

    def permits_dispatch(self, target, map_revision):
        """Revalidate D's pending send in this process, before calling Nav2.

        This is a synchronous check on the shared MOCK executor, not a remote
        grant. A receipt or goal acceptance has already consumed this attempt.
        """
        exchange = self._exchange
        if (not exchange or exchange.closed or exchange.received or exchange.accepted
                or self._queued or not _matches(target, exchange.context)
                or map_revision != self._revision):
            return False
        row = self.commands.get(exchange.ticket.command_id)
        return (row['state'] == 'ACCEPTED' and row['goal_uuid'] == target.nav_goal_id
                and row['map_revision'] == map_revision and not self._expired())

    def _request_cancel(self, ticket):
        if self._expired():  # CANCELING was persisted since the last sample
            raise ValueError('movement deadline elapsed')
        self._exchange.request_cancel(ticket)
        # Missing evidence must never prevent forwarding a valid cancel.
        # Pin the only odometry source for the subsequent standstill proof.
        self._source = self._odom_source()

    def _odom_source(self):
        try:
            endpoints = self._node.get_publishers_info_by_topic('odom')
            if len(endpoints) == 1:
                gid = bytes(endpoints[0].endpoint_gid)
                if any(gid):
                    return gid
        except RuntimeError:
            return None
        return None

    def _same_source(self):
        # Jazzy subscription metadata does not include a publisher GID.
        return self._source is not None and self._odom_source() == self._source

    def _position(self, message):
        exchange = self._exchange
        if exchange is not None and exchange.canceling:
            if not self._same_source():
                exchange.hold()
                return
            exchange.odometry(message)

    def _start_result_timer(self):
        exchange = self._exchange
        if (self._result_deadline is None and exchange.received and exchange.accepted
                and not exchange.closed):
            self._result_deadline = monotonic() + self._result_timeout

    def _expired(self):
        exchange = self._exchange
        if exchange is None or exchange.closed or exchange.canceling:
            return False
        deadline = (self._result_deadline if self._result_deadline is not None
                    else self._transport_deadline)
        return monotonic() >= deadline

    def _hold_timeout(self):
        cause = 'result_timeout' if self._result_deadline is not None else 'review_required'
        self._exchange.hold(cause=cause)

    def _report(self, msg, reply):
        if self._expired():
            self._hold_timeout()
        reply.handled = self._exchange is not None and self._exchange.report(msg)
        if reply.handled:
            self._start_result_timer()
        return reply

    def _poll(self):
        if self._queued:
            if self._exchange is not None and not self._exchange.closed:
                self._exchange.hold()
            ticket = self._queued.popleft()
            self._exchange = CancelableExchange(
                self.commands, ticket, self._revision, self._cancel, self._lookup,
                now_ns=lambda: self._node.get_clock().now().nanoseconds,
                clock=monotonic, timeout=self._timeout)
            self._result_deadline = None
            self._transport_deadline = monotonic() + self._timeout
            self._receipt = self._exchange.dispatch(self._dispatch.call_async)
            if self._receipt is None:
                self._exchange.hold()
        exchange = self._exchange
        if exchange is None or exchange.closed:
            return
        if self._expired():
            self._hold_timeout()
            return
        if exchange.canceling and not self._same_source():
            exchange.hold()
            return
        if not exchange.received and self._receipt.done():
            try:
                exchange.receipt(self._receipt.result())
                self._start_result_timer()
            except Exception:
                exchange.hold()
                return
        exchange.poll()

    def close(self):
        self._node.destroy_timer(self._timer)
        self._node.destroy_subscription(self._odom)
        self._node.destroy_service(self._reports)
        for client in self._dispatch, self._lookup, self._cancel:
            self._node.destroy_client(client)
        self.commands.close()
