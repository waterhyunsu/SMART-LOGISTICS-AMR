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


class NoLoadBridge:
    """Owned by the caller's isolated A node. The caller supplies the map and observations.

    Only one command can be queued, dispatched or canceling. HTTP callbacks and
    spin_once must be serialized. Never block a ROS service while waiting for D.
    """

    def __init__(self, node, database, sample, map_revision, *, timeout=6.0):
        if (os.getenv('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'OFF'
                or any(map(os.getenv, ('ROS_STATIC_PEERS', 'ROS_DISCOVERY_SERVER',
                                        'ROS_LOCALHOST_ONLY', 'FASTRTPS_DEFAULT_PROFILES_FILE',
                                        'FASTDDS_DEFAULT_PROFILES_FILE', 'FASTDDS_ENVIRONMENT_FILE',
                                        'CYCLONEDDS_URI')))):
            raise RuntimeError('no-load bridge requires isolated MOCK discovery')
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError('invalid transport timeout')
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
        available = (obs.cancel_available is True and not self._queued
                     and self._exchange is not None
                     and self._exchange.can_cancel())
        return replace(obs, navigation=(obs.navigation is True and self.services_ready()
                                        and obs.map_revision == self._revision),
                       cancel_available=available)

    def _request_cancel(self, ticket):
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

    def _expired(self):
        exchange = self._exchange
        return not (exchange.received and exchange.accepted) and monotonic() >= self._deadline

    def _report(self, msg, reply):
        if self._exchange is not None and not self._exchange.closed and self._expired():
            self._exchange.hold()
        reply.handled = self._exchange is not None and self._exchange.report(msg)
        return reply

    def _poll(self):
        if self._queued:
            if self._exchange is not None and not self._exchange.closed:
                self._exchange.hold()
            ticket = self._queued.popleft()
            self._exchange = CancelableExchange(
                self.commands, ticket, self._revision, self._cancel, self._lookup,
                now_ns=lambda: self._node.get_clock().now().nanoseconds, timeout=self._timeout)
            self._deadline = monotonic() + self._timeout
            self._receipt = self._exchange.dispatch(self._dispatch.call_async)
            if self._receipt is None:
                self._exchange.hold()
        exchange = self._exchange
        if exchange is None or exchange.closed:
            return
        if self._expired() or (exchange.canceling and not self._same_source()):
            exchange.hold()
            return
        if not exchange.received and self._receipt.done():
            try:
                exchange.receipt(self._receipt.result())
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
