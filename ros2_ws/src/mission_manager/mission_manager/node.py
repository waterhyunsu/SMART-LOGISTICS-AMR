"""Single-executor mission manager. No navigation commands or web endpoints."""

import argparse
from dataclasses import dataclass
from enum import Enum, auto
from itertools import pairwise
from math import isfinite
import sqlite3
import sys
from time import monotonic
from uuid import uuid4

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.utilities import remove_ros_args

from logistics_msgs.msg import TaskStep
from logistics_msgs.srv import OptimizeRoute
from rcl_interfaces.msg import ParameterDescriptor
from mission_manager.persistence import PersistentMission
from mission_manager.unloading import UnloadingAlerts


class NavigationObservation(Enum):
    ARRIVED = auto()
    NOT_ARRIVED = auto()
    NO_ACTIVE_GOAL = auto()
    UNKNOWN = auto()
    DISCONNECTED = auto()
    TIMEOUT = auto()


@dataclass(frozen=True)
class RecoveryCheck:
    check_id: str
    mission_id: str
    step_id: str | None
    plan_version: int
    waypoint_id: str
    attempt_id: str | None


@dataclass(frozen=True)
class NavigationGoal:
    """Logical D target; step_id=None identifies the standalone HOME return."""

    mission_id: str
    step_id: str | None
    plan_version: int
    waypoint_id: str
    attempt_id: str | None


class MissionManager(Node):
    def __init__(self, *, readiness=None, **kwargs):
        super().__init__('mission_manager', **kwargs)
        mission_id = self.declare_parameter('mission_id', str(uuid4())).value
        database = self.declare_parameter('database_path', ':memory:').value
        self.max_payload_bags = self.declare_parameter(
            'max_payload_bags', 0, ParameterDescriptor(read_only=True)).value
        if self.max_payload_bags < 0:
            raise ValueError('max_payload_bags must be nonnegative')
        monitor = self.declare_parameter(
            'monitor_bag_slots', False, ParameterDescriptor(read_only=True)).value
        self.readiness = readiness
        self._cost_snapshot = None
        if monitor and self.max_payload_bags not in (1, 2):
            raise ValueError('two-slot monitoring requires max_payload_bags=1 or 2')
        self.state = PersistentMission(database, mission_id, monitor_bag_slots=monitor)
        if self.state.current and not self._fits_capacity([self.state.current]):
            self.state.close()
            raise ValueError('stored claim exceeds payload limit')
        self.unloading = UnloadingAlerts()
        self._beams = (None, None)
        self._sample_time = None
        self._sample_step = None
        self._handoff_cutoff = None
        self._resumed_wait = False
        self._pending_slot_alarm = False
        topic = self.declare_parameter(
            "bag_slot_topic", "", ParameterDescriptor(read_only=True)).value
        if topic:
            if not monitor:
                raise ValueError("bag_slot_topic requires monitoring")
            from mission_manager.slot_topic import subscribe
            subscribe(self, topic)
        self.timeout = self.declare_parameter('optimizer_timeout_sec', 5.0).value
        if not isfinite(self.timeout) or self.timeout <= 0:
            raise ValueError('optimizer_timeout_sec must be finite and positive')
        self.optimizer = self.create_client(OptimizeRoute, 'optimize_route')
        self.request = None
        self.future = None
        self.candidate = None
        self._recovery_check = None
        self._retry_check = None
        self.plan_status = 'recovery_required' if self.state.recovery_required else 'idle'
        self.timer = self.create_timer(
            min(0.02, self.timeout), self._poll, clock=Clock(clock_type=ClockType.STEADY_TIME),
            autostart=False)

    def destroy_node(self):
        self._stop_call()
        self.state.close()
        return super().destroy_node()

    def register_jobs(self, steps, start_waypoint_id, cost_revision):
        """Order intake boundary; while busy, plan from the current destination."""
        if self.state.work_completed:
            raise ValueError('mission has reached its HOME return or completion phase')
        if self.state.current:
            start_waypoint_id = self.state.steps[self.state.current].waypoint_id
        if not start_waypoint_id.strip() or not cost_revision.strip():
            raise ValueError('missing start waypoint or cost revision')
        request = self.state.register_and_request(steps, start_waypoint_id, cost_revision)
        return self._schedule_plan(request)

    def request_plan(self, start_waypoint_id, cost_revision):
        if self.state.work_completed:
            raise ValueError('all delivery steps are complete')
        return self._schedule_plan(self.state.request(start_waypoint_id, cost_revision))

    def _schedule_plan(self, request):
        self._stop_call()
        self.request = request
        self.candidate = None
        self.deadline = monotonic() + self.timeout
        self.plan_status = 'pending'
        self.timer.reset()
        return request.request_id

    def _stop_call(self):
        self.timer.cancel()
        if self.future is not None:
            self.optimizer.remove_pending_request(self.future)
        self.future = None
        self.request = None

    def _reject(self, status, reason):
        self._stop_call()
        self.state.invalidate_request()
        self.plan_status = status
        self.get_logger().warning(f'Optimization {status}: {reason}')

    def _poll(self):
        try:
            self._poll_optimizer()
        except sqlite3.Error as error:
            # A timer has no caller to retry a failed write. Keep the executor
            # alive so it can process a new request when storage recovers.
            self.plan_status = 'failed'
            self.get_logger().error(f'Could not persist optimization result: {error}')

    def _poll_optimizer(self):
        if self.request is None:
            return
        if monotonic() >= self.deadline:
            self._reject('timeout', 'no response before deadline')
            return
        try:
            if self.future is None:
                if self.optimizer.service_is_ready():
                    self.future = self.optimizer.call_async(self.request)
                return
            if not self.future.done():
                return
            result = self.future.result()
        except Exception as error:
            self._reject('failed', str(error))
            return
        if not self.state.valid_candidate(result):
            self._reject('rejected', result.failure_reason or 'candidate does not match mission')
            return
        current = [self.state.current] if self.state.current else []
        if not self._fits_capacity([*current, *result.ordered_step_ids]):
            self._reject('rejected', 'candidate exceeds the payload capacity')
            return
        if not self._reachable(result.ordered_step_ids, result.cost_revision,
                               start=self.request.start_waypoint_id):
            self._reject('rejected', 'no directed path for the route including HOME')
            return
        self._stop_call()
        self.candidate = result
        if self.state.current:
            self.plan_status = 'deferred'
        else:
            self._apply_candidate()

    def _fits_capacity(self, order):
        return (self.max_payload_bags == 0
                or self.state.fits_payload_capacity(order, self.max_payload_bags))

    def bind_cost_snapshot(self, revision, costs):
        """C's validated snapshot includes only reachable directed pairs."""
        self._cost_snapshot = revision, frozenset(costs)

    def last_waypoint(self):
        if not self.state.completed:
            return 'HOME'
        # The web handoff ledger is append-only, including after JSON restoration.
        for step, outcome in reversed(self.state.handoff_results.values()):
            if outcome == 'accepted':
                return self.state.steps[step].waypoint_id
        return None

    def _reachable(self, order, revision, *, start=None):
        if self._cost_snapshot is None:
            return True
        expected, edges = self._cost_snapshot
        if revision != expected:
            return False
        if start is None:
            start = self.last_waypoint()
        steps = self.state.steps
        # C orders task steps only. The standalone return is a separate goal.
        route = [start, *(steps[key].waypoint_id for key in order), 'HOME']
        return all(a == b or (a, b) in edges for a, b in pairwise(route))

    def active_route_reachable(self):
        if self._cost_snapshot is None or not self.state.steps:
            return True
        current = [self.state.current] if self.state.current else []
        return self._reachable([*current, *self.state.order], self.state.cost_revision)

    def _apply_candidate(self):
        if not self._fits_capacity(self.candidate.ordered_step_ids):
            self.candidate = None
            self._reject('rejected', 'candidate exceeds the payload capacity')
            return
        if not self._reachable(self.candidate.ordered_step_ids, self.candidate.cost_revision):
            self.candidate = None
            self._reject('rejected', 'no directed path from the confirmed handoff through HOME')
            return
        # The handoff may already be durable. A failed plan write must not
        # leave a deferred candidate blocking a fresh request from that stop.
        candidate, self.candidate = self.candidate, None
        try:
            accepted = self.state.apply(candidate)
        except sqlite3.Error:
            self.plan_status = 'failed'
            raise
        self.plan_status = 'applied' if accepted else 'rejected'
        self.get_logger().info(f'Plan {self.plan_status}, version {self.state.active_version}')

    @property
    def mission_status(self):
        if self.state.recovery_required:
            return 'recovery_required'
        if self.state.work_completed:
            return 'completed' if self.state.home_status == 'home' else 'returning_home'
        return 'active' if self.state.steps else 'idle'

    def step_status(self, step_id):
        if step_id not in self.state.steps:
            raise KeyError(step_id)
        if step_id in self.state.completed:
            return 'completed'
        if step_id == self.state.current:
            return 'waiting_confirmation' if self.state.waiting else 'executing'
        return 'pending'

    def job_status(self, job_id):
        """Derive the job outcome from its steps."""
        steps = [self.step_status(step.step_id) for step in self.state.steps.values()
                 if step.job_id == job_id]
        if not steps:
            raise KeyError(job_id)
        if all(status == 'completed' for status in steps):
            return 'completed'
        return 'active' if any(status != 'pending' for status in steps) else 'pending'

    def current_goal(self):
        """Read the last claimed target without authorizing another dispatch."""
        step_id = self.state.current
        if step_id is not None:
            waypoint = self.state.steps[step_id].waypoint_id
        elif self.state.home_status == 'returning':
            waypoint = 'HOME'
        else:
            return None
        return NavigationGoal(self.state.mission_id, step_id, self.state.active_version,
                              waypoint, self.state.attempt_id)

    def observe_slots(self, first, second, *, age=0.0):
        """Receive one local, debounced pair. True means blocked, None means unknown."""
        if self.state.slot_jobs is None:
            raise ValueError('slot monitoring is disabled')
        if any(v is not None and type(v) is not bool for v in (first, second)):
            raise ValueError('expected bool or None per slot')
        now = monotonic()
        if type(age) not in (int, float) or not 0 <= age < 1.0 or not isfinite(now):
            self._sample_time = None
            return
        expected = tuple(job is not None for job in self.state.slot_jobs)
        if (self.state.waiting and self._handoff_cutoff is not None
                and now - age < self._handoff_cutoff):
            # A late reading cannot verify pickup or restore the expected load.
            # A carried bag already missing before arrival is still a travel loss.
            self._sample_time = None
            # A restored handoff was already at the destination before the
            # restart. Recovery time is not evidence of its travel interval.
            if not self._resumed_wait and any(
                    want and seen is False for want, seen in zip(expected, (first, second))):
                self._latch_slot_alarm()
            return
        previous = self._sample_time
        self._beams = (first, second)
        self._sample_time = now - age
        self._sample_step = (self.state.current if self.state.waiting
                             and not self.state.recovery_required else None)
        if self._beams == expected:
            self.state.set_slot_alarm(False)
            self._pending_slot_alarm = False
        elif self._pending_slot_alarm or (not self.state.waiting and any(
                seen is not None and seen != want for seen, want in zip(self._beams, expected))):
            self._latch_slot_alarm()

        self.unloading.observe(self.state, self._beams == expected, previous, now, self._sample_time)

    def unloading_alert(self, slots, *, record=False):
        return self.unloading.current(self.state, slots, self._sample_time, record=record)

    def _latch_slot_alarm(self):
        # A failed write must not make a travel loss look like a valid handoff
        # when the next sensor callback runs after arrival.
        if not self.state.slot_alarm and not self._pending_slot_alarm:
            self.get_logger().warning('Unexpected bag occupancy, further dispatch blocked')
        self._pending_slot_alarm = True
        self.state.set_slot_alarm(True)
        self._pending_slot_alarm = False

    def slot_status(self):
        jobs = self.state.slot_jobs
        if jobs is None:
            return None
        if self._sample_time is not None and not 0 <= monotonic() - self._sample_time < 1.0:
            self._sample_time = None
        beams = self._beams if self._sample_time is not None else (None, None)
        alarm = self._pending_slot_alarm or self.state.slot_alarm
        before = [job is not None for job in jobs]
        target = self.state.target_slot()
        after = before.copy()
        if target:
            after[target - 1] = not after[target - 1]
        # While waiting only the designated slot may change. During travel an
        # unexpected change must be restored before a handoff can be accepted.
        wrong_slot = any(seen is not None and seen != before[i]
                         and not (self.state.waiting and i + 1 == target)
                         for i, seen in enumerate(beams))
        observed = (self.state.waiting and not self.state.recovery_required
                    and self._sample_step == self.state.current and None not in beams)
        ready = observed and target is not None and not alarm and list(beams) == after
        return {**({'observed_after_arrival': observed} if self.state.waiting else {}),
                'jobs': jobs, 'occupied': list(beams), 'target_slot': target,
                'alarm': alarm or wrong_slot, 'handoff_ready': ready,
                'dispatch_ready': not alarm and list(beams) == before}

    def payload_ready(self):
        status = self.slot_status()
        return status is None or status['dispatch_ready']

    def devices_ready(self):
        return self.readiness is None or self.readiness.ready()

    def motion_ready(self):
        return self.devices_ready() and self.payload_ready()

    def claim_next_goal(self):
        """Commit one logical dispatch before returning it to the D adapter."""
        if (not self.motion_ready() or self.state.recovery_required
                or self.current_goal() is not None or self.request is not None):
            return None
        if self.candidate is not None:
            self._apply_candidate()
        # Restored plans may predate the directional return check.
        if not self.active_route_reachable():
            self.plan_status = 'rejected'
            return None
        order = self.state.order
        if order:
            if not self._fits_capacity(order):
                if self.plan_status != 'rejected':
                    self.get_logger().warning('Active plan exceeds the payload capacity')
                self.plan_status = 'rejected'
                return None
            self.state.start_next()
        elif self.mission_status == 'returning_home':
            self.state.start_home_return()
        return self.current_goal()

    def handle_navigation_observation(self, goal, observation, nav_goal_id=None):
        """Advance only for the bound Nav2 Goal UUID when a mapping exists."""
        if self.state.nav_goal_id is not None and nav_goal_id != self.state.nav_goal_id:
            return False
        if (self.state.recovery_required or goal is None or goal != self.current_goal()
                or observation is not NavigationObservation.ARRIVED):
            return False
        if goal.step_id is None:
            return self.state.arrive_home()
        return not self.state.waiting and self.arrive(goal.step_id)

    def require_dispatch_recovery(self, goal, nav_goal_id):
        """Suspend a bound, unconfirmed goal without changing its durable claim."""
        if (goal is None or goal != self.current_goal() or nav_goal_id is None
                or nav_goal_id != self.state.nav_goal_id or self.state.waiting
                or self.state.recovery_required):
            return False
        # Restart already enters recovery for every persisted outstanding claim.
        self.state.recovery_required = True
        self.plan_status = 'recovery_required'
        return True

    def begin_recovery_check(self):
        """Identify the current recovered target for the D adapter."""
        if not self.state.recovery_required:
            raise ValueError('no recovered step awaiting confirmation')
        goal = self.current_goal()
        self._retry_check = None
        self._recovery_check = RecoveryCheck(
            check_id=uuid4().hex, mission_id=goal.mission_id, step_id=goal.step_id,
            plan_version=goal.plan_version, waypoint_id=goal.waypoint_id,
            attempt_id=goal.attempt_id)
        return self._recovery_check

    def handle_recovery_observation(self, check, observation):
        """Apply a verified observation on the single executor."""
        if (not self.state.recovery_required or self._recovery_check is None
                or check != self._recovery_check):
            return False
        if not isinstance(observation, NavigationObservation):
            raise ValueError('expected a NavigationObservation')
        if observation in (NavigationObservation.ARRIVED, NavigationObservation.NOT_ARRIVED):
            was_waiting = self.state.waiting
            self.state.reconcile(check.step_id, arrived=observation is NavigationObservation.ARRIVED)
            if self.state.waiting:
                self._handoff_cutoff = monotonic()
                self._resumed_wait = was_waiting
        self._recovery_check = None
        if observation is NavigationObservation.NO_ACTIVE_GOAL:
            self._retry_check = check
        if not self.state.recovery_required:
            self.plan_status = 'applied' if self.state.active_version else 'idle'
        return observation in (NavigationObservation.ARRIVED, NavigationObservation.NOT_ARRIVED,
                               NavigationObservation.NO_ACTIVE_GOAL)

    def approve_goal_retry(self, check):
        """Authorize a single retry after D rules out the previous execution."""
        if (not self.motion_ready() or not self.state.recovery_required or self.state.waiting
                or self._retry_check is None or check != self._retry_check
                or not self.active_route_reachable()):
            return None
        self.state._commit_recovery_retry(check.attempt_id)
        self._retry_check = None
        self.plan_status = 'applied'
        return self.current_goal()

    def arrive(self, step_id):
        arrived = self.state.arrive(step_id)
        if arrived:
            self._handoff_cutoff = monotonic()
            self._resumed_wait = False
        return arrived

    def handoff(self, event_id, mission_id, step_id):
        if not all(isinstance(value, str) and value.strip()
                   for value in (event_id, mission_id, step_id)):
            raise ValueError('event_id, mission_id and step_id must be nonempty strings')
        slots = self.slot_status()
        verified = slots['target_slot'] if slots and slots['handoff_ready'] else None
        outcome, completed_now = self.state.handoff_transition(
            event_id, mission_id, step_id, verified_slot=verified)
        if completed_now and self.candidate is not None:
            self._apply_candidate()
        return outcome


def main(args=None):
    argv = sys.argv if args is None else ['mission_manager', *args]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--job', nargs=3, action='append', metavar=('ID', 'PICKUP', 'DROPOFF'))
    parser.add_argument('--start', help='current waypoint for initial planning')
    parser.add_argument('--cost-revision', help='approved optimizer cost snapshot')
    options = parser.parse_args(remove_ros_args(argv)[1:])
    if options.job and not (options.start and options.cost_revision):
        parser.error('--job requires --start and --cost-revision')
    rclpy.init(args=argv)
    node = None
    try:
        node = MissionManager()
        if options.job:
            steps = []
            for job_id, pickup, dropoff in options.job:
                load = TaskStep(job_id=job_id, step_id=f'{job_id}/pickup',
                                kind=TaskStep.PICKUP, waypoint_id=pickup)
                unload = TaskStep(job_id=job_id, step_id=f'{job_id}/dropoff',
                                  kind=TaskStep.DROPOFF, waypoint_id=dropoff,
                                  prerequisite_ids=[load.step_id])
                steps.extend((load, unload))
            node.register_jobs(steps, options.start, options.cost_revision)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
