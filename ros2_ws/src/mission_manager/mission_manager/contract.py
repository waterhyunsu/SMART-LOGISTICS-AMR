"""In-memory mission state shared by the ROS node and contract tests."""

from copy import deepcopy
from graphlib import CycleError, TopologicalSorter
from math import isfinite
from uuid import uuid4

from logistics_msgs.msg import TaskStep
from logistics_msgs.srv import OptimizeRoute


class MissionState:
    def __init__(self, mission_id, steps):
        if not mission_id.strip():
            raise ValueError('missing mission ID')
        self.mission_id = mission_id
        self.steps = {}
        self.pending_request_id = None
        self.handoff_results = {}
        self.completed = set()
        self.add_steps(steps)
        self.slot_jobs = None
        self.slot_alarm = False
        self.current = None
        self.waiting = False
        self.active_version = 0
        self.order = []
        self.cost_revision = None
        self.latest_request_id = 0
        self.home_status = 'away'
        self.attempt_id = None
        self.nav_goal_id = None

    def add_steps(self, steps):
        """Register complete pickup/dropoff pairs atomically at order intake."""
        if self.work_completed:
            raise ValueError('mission has reached its HOME return or completion phase')
        additions = {}
        jobs = {}
        known_jobs = {s.job_id for s in self.steps.values()}
        for step in steps:
            if not all(value.strip() for value in (step.job_id, step.step_id, step.waypoint_id)):
                raise ValueError('missing job, step or waypoint ID')
            if step.step_id in self.steps or step.step_id in additions or step.job_id in known_jobs:
                raise ValueError('duplicate job or step')
            pair = jobs.setdefault(step.job_id, {})
            if step.kind in pair or step.kind not in (TaskStep.PICKUP, TaskStep.DROPOFF):
                raise ValueError('invalid or repeated step kind')
            pair[step.kind] = step
            additions[step.step_id] = step

        for pair in jobs.values():
            pickup = pair.get(TaskStep.PICKUP)
            dropoff = pair.get(TaskStep.DROPOFF)
            if not pickup or not dropoff or pickup.step_id not in dropoff.prerequisite_ids:
                raise ValueError('delivery requires its own pickup')
        for step in additions.values():
            if not set(step.prerequisite_ids) <= self.steps.keys() | additions.keys():
                raise ValueError('unknown prerequisite')
        # Existing steps were validated at intake and cannot depend on a new ID.
        graph = TopologicalSorter({key: step.prerequisite_ids for key, step in additions.items()})
        try:
            graph.prepare()
        except CycleError as error:
            raise ValueError('cyclic step prerequisites') from error
        self.steps.update(deepcopy(additions))
        if additions:
            self.pending_request_id = None

    def update_cost_revision(self, cost_revision):
        if not cost_revision.strip():
            raise ValueError('missing cost revision')
        if cost_revision != self.cost_revision:
            self.cost_revision = cost_revision
            self.pending_request_id = None

    def request(self, start_waypoint_id, cost_revision):
        if not start_waypoint_id.strip():
            raise ValueError('missing start waypoint')
        if self.current and start_waypoint_id != self.steps[self.current].waypoint_id:
            raise ValueError('start waypoint must match the current step destination')
        request = OptimizeRoute.Request(
            request_id=self.latest_request_id + 1,
            mission_id=self.mission_id, base_version=self.active_version,
            start_waypoint_id=start_waypoint_id, cost_revision=cost_revision,
            current_step_id=self.current or '', completed_step_ids=sorted(self.completed),
            pending_steps=[deepcopy(s) for key, s in self.steps.items()
                           if key != self.current and key not in self.completed])

        self.update_cost_revision(cost_revision)
        self.pending_request_id = request.request_id
        self.latest_request_id = request.request_id
        return request

    def onboard_jobs(self):
        picked = {self.steps[key].job_id for key in self.completed
                  if self.steps[key].kind == TaskStep.PICKUP}
        delivered = {self.steps[key].job_id for key in self.completed
                     if self.steps[key].kind == TaskStep.DROPOFF}
        return picked - delivered

    def fits_payload_capacity(self, order, limit):
        """Check a route from the last confirmed handoff, including any current step."""
        onboard = self.onboard_jobs()
        if len(onboard) > limit:
            return False
        for key in order:
            step = self.steps[key]
            if step.kind == TaskStep.PICKUP:
                onboard.add(step.job_id)
                if len(onboard) > limit:
                    return False
            else:
                onboard.discard(step.job_id)
        return True

    def valid_candidate(self, result):
        """Validate the suffix that starts after the protected current step."""
        if (not result.success or result.mission_id != self.mission_id
                or result.request_id != self.pending_request_id
                or result.base_version != self.active_version
                or result.cost_revision != self.cost_revision
                or not isfinite(result.estimated_distance_m) or result.estimated_distance_m < 0):
            return False
        order = list(result.ordered_step_ids)
        seen = self.completed.copy()
        if self.current:
            seen.add(self.current)
        pending = self.steps.keys() - seen
        if len(order) != len(pending) or set(order) != pending:
            return False
        for key in order:
            if not seen.issuperset(self.steps[key].prerequisite_ids):
                return False
            seen.add(key)
        return True

    def apply(self, result):
        if self.current or not self.valid_candidate(result):
            return False
        self.order = list(result.ordered_step_ids)
        self.pending_request_id = None
        self.active_version += 1
        return True

    @property
    def work_completed(self):
        return bool(self.steps) and self.completed == self.steps.keys()

    def start_home_return(self):
        if not self.work_completed or self.current or self.order or self.home_status != 'away':
            return False
        self.home_status = 'returning'
        self.attempt_id = uuid4().hex
        self.nav_goal_id = None
        return True

    def bind_nav_goal(self, attempt_id, nav_goal_id):
        """Persist a stable Nav2 UUID for one current logical execution attempt."""
        if (self.attempt_id is None or self.attempt_id != attempt_id
                or (self.current is None and self.home_status != 'returning')
                or self.waiting or self.nav_goal_id is not None):
            raise ValueError('no unbound active execution attempt')
        if (not isinstance(nav_goal_id, str) or len(nav_goal_id) != 32
                or any(char not in '0123456789abcdef' for char in nav_goal_id)):
            raise ValueError('Nav2 Goal ID must be 32 lowercase hexadecimal characters')
        self.nav_goal_id = nav_goal_id
        return True

    def arrive_home(self):
        if self.home_status != 'returning':
            return False
        self.home_status = 'home'
        self.attempt_id = None
        self.nav_goal_id = None
        return True

    def start_next(self):
        if self.current is None and self.order:
            self.current = self.order.pop(0)
            self.attempt_id = uuid4().hex
            self.nav_goal_id = None
        return self.current

    def arrive(self, step_id):
        if not self.current or self.current != step_id:
            return False
        self.waiting = True
        return True

    def target_slot(self):
        if self.slot_jobs is None or not self.current:
            return None
        step = self.steps[self.current]
        key = None if step.kind == TaskStep.PICKUP else step.job_id
        return self.slot_jobs.index(key) + 1 if key in self.slot_jobs else None

    def confirm(self, mission_id, step_id, *, verified_slot=None):
        if mission_id != self.mission_id or step_id != self.current or not self.waiting:
            return False
        if self.slot_jobs is not None:
            if self.slot_alarm or not verified_slot or verified_slot != self.target_slot():
                return False
            step = self.steps[step_id]
            self.slot_jobs[verified_slot - 1] = step.job_id if step.kind == TaskStep.PICKUP else None
        self.completed.add(step_id)
        self.attempt_id = None
        self.nav_goal_id = None
        self.home_status = 'home' if self.steps[step_id].waypoint_id == 'HOME' else 'away'
        self.current = None
        self.waiting = False
        return True

    def handoff(self, event_id, mission_id, step_id, *, verified_slot=None):
        """Process one operator event; replay the recorded outcome in this MOCK instance."""
        if not event_id.strip() or mission_id != self.mission_id:
            return 'rejected'
        if event_id in self.handoff_results:
            original_step, outcome = self.handoff_results[event_id]
            return outcome if original_step == step_id else 'conflict'
        confirmed = self.confirm(mission_id, step_id, verified_slot=verified_slot)
        outcome = 'accepted' if confirmed else 'rejected'
        self.handoff_results[event_id] = (step_id, outcome)
        return outcome


# Phase 0 callers import the same state machine under this name.
MockMission = MissionState
