"""Live, local observations for the single onboard F75 owner. No command output."""
from contextlib import ExitStack, contextmanager
import math
import time

from experiments.imu_drift.yaw import stamp_ns
from .device_watchdog import _fresh
from .direct_inputs import LocalizedFrame
from .direct_stop import NativeStopReader
from .peer_nav import STATUS


NODES = ('map_server', 'amcl', 'planner_server', 'controller_server',
         'behavior_server', 'velocity_smoother', 'collision_monitor', 'bt_navigator')
QUERY_INTERVAL_NS = 40_000_000


def _active_reply(job):
    from lifecycle_msgs.msg import State
    from lifecycle_msgs.srv import GetState
    reply = job.result()
    return type(reply) is GetState.Response and reply.current_state.id == State.PRIMARY_STATE_ACTIVE


def active(jobs, sent, now):
    return (len(jobs) == len(NODES) and _fresh(sent, now)
            and all(job.done() and _active_reply(job) for job in jobs))


class States:
    """One asynchronous query in flight per server, including while stopped."""

    def __init__(self, node, stack):
        from lifecycle_msgs.srv import GetState
        self.node = node
        self.clients = {}
        self.batch = None
        self.good = None
        names = node.get_node_names_and_namespaces()
        for owner in NODES:
            name = '/' + owner + '/get_state'
            if (names.count((owner, '/')) != 1 or node.resolve_service_name(name) != name
                    or dict(node.get_service_names_and_types_by_node(owner, '/')).get(name)
                    != ['lifecycle_msgs/srv/GetState']):
                raise ValueError('missing lifecycle owner: ' + owner)
            client = node.create_client(GetState, name)
            stack.callback(node.destroy_client, client)
            self.clients[name] = client
        self.last_query = None

    def pending(self):
        """Only wait for replies while this batch can still be all-active."""
        return self._collect(time.monotonic_ns())

    def _collect(self, now):
        if self.batch is None:
            return False
        sent, jobs = self.batch
        if not _fresh(sent, now):
            raise TimeoutError('Nav2 lifecycle reply expired')
        if all(f.done() for f in jobs):
            self.good = sent if active(jobs, sent, now) else None
            self.batch = None
        elif any(job.done() and not _active_reply(job) for job in jobs):
            # Keep outstanding requests in flight, but veto as soon as even
            # one node contradicts the last complete snapshot.
            self.good = None
        else:
            return True
        return False

    def tick(self):
        from lifecycle_msgs.srv import GetState
        now = time.monotonic_ns()
        self._collect(now)
        if self.batch is not None or (
                self.last_query is not None and now-self.last_query < QUERY_INTERVAL_NS):
            return
        self.last_query = now
        if not all(self.node.count_services(name) == 1 and c.service_is_ready()
                   for name, c in self.clients.items()):
            self.good = None
            return
        self.batch = now, [c.call_async(GetState.Request()) for c in self.clients.values()]

    def next_query_ns(self):
        """Only an all-active reply may trigger a refresh during this turn."""
        self._collect(time.monotonic_ns())
        if self.batch is None and self.good is not None:
            return self.last_query + QUERY_INTERVAL_NS

    def fresh(self):
        # The next query can also fall due during sensor collection.
        due = self.next_query_ns()
        if due is not None and time.monotonic_ns() >= due:
            self.tick()
        return self.good is not None and _fresh(self.good, time.monotonic_ns())


class ActionWatch:
    """Veto unsolicited work on the same original takes as D's stop observer."""

    def __init__(self):
        self.sent = None
        self.last = {}

    def receive(self, topic, message):
        if not topic.endswith('/_action/status'):
            return
        seen = set()
        for entry in message.status_list:
            uid = bytes(entry.goal_info.goal_id.uuid)
            key = topic, uid
            if (not any(uid) or uid in seen or entry.status not in range(1, 7)
                    or (self.last.get(key, 0) >= 4 and entry.status != self.last[key])):
                raise ValueError('invalid action history')
            seen.add(uid)
            if entry.status < 4 and (not self.sent or topic == STATUS and uid.hex() != self.sent):
                raise ValueError('unowned active goal')
            self.last[key] = entry.status
        if sum(s < 4 for (name, _), s in self.last.items() if name == topic) > 1:
            raise ValueError('overlapping action goals')

    def idle(self):
        # Disappearance is not a terminal status. A/D separately require
        # explicit initial supervision and the observed end of our own goal.
        return not any(s < 4 for s in self.last.values())


def only_owner(node):
    """Nav2 also creates its own /goal_pose bridge. Keep that bridge idle."""
    service = '/navigate_to_pose/_action/send_goal'
    owners = {(node.get_name(), node.get_namespace()), ('bt_navigator', '/')}
    return (len(owners) == 2 and node.count_clients(service) == 2
            and not node.count_publishers('/goal_pose')
            and all(dict(node.get_client_names_and_types_by_node(name, ns)).get(service)
                    == ['nav2_msgs/action/NavigateToPose_SendGoal'] for name, ns in owners))


class OnboardSupervisor:
    def __init__(self, node, peers):
        self.node, self.peers = node, peers
        self.actions = ActionWatch()
        self.states = self.pending = None

    def dispatched(self, goal, dispatch):
        """Record a matching send before the next native take, never at reservation."""
        if dispatch.goal_id is None and self.actions.sent is None and dispatch.state == 'idle':
            return
        if (not goal or dispatch.goal_id != goal or dispatch.status_gid != self.peers[1]
                or dispatch.state in ('idle', 'lost') or self.actions.sent not in (None, goal)):
            raise ValueError('unmatched onboard dispatch')
        self.actions.sent = goal

    def stage(self, r, terminal, leg, context, pose, sensors, dispatch):
        goal, odom, gid = context
        node = self.node
        if (self.pending is not None or r._node is not node or r._device_frame is not True
                or r._device._direct is not True or gid != sensors.odom_gid
                or self.actions.sent != dispatch.goal_id
                or (dispatch.goal_id is not None and dispatch.goal_id != goal)):
            raise ValueError('different onboard frame or dispatch')
        watched = terminal.attended(leg)
        available = (r._transport.available() is True and r._transport.status_gid == self.peers[1]
                     and r._output_ok() is True and r._output_gid == self.peers[0])
        single = only_owner(node)
        now = time.monotonic_ns()
        probe = r._link.oldest_ns(time.time_ns(), now)
        clock = (probe is not None and 0 < probe <= now < probe + 180_000_000
                 and node.get_parameter('use_sim_time').value is False
                 and not node.get_clock().ros_time_is_active and not node.count_publishers('/clock'))
        ready = available and single and self.states.fresh()
        here = type(pose) is LocalizedFrame and pose.odometry is odom and pose.odom_gid == gid
        # The terminal confirms the initial idle session. Never infer it from
        # a reservation, a silent publisher or the absence of a velocity.
        idle = watched and ready and self.actions.idle()
        fields = dict(
            stamp=sensors.feedback_stamp, revision=r.revision,
            hw_ready=r._sensors.paired_ready() is True and 11.20 <= sensors.voltage <= 13.,
            continuous_ready=(r._device._channel.fileno() >= 0 and r._device._proof_channel.fileno() >= 0),
            clearance=sensors.raw_near_hits == 0 and r._area.current() is True,
            localized=here, navigation_ready=ready, clock_ok=clock, supervised=watched,
            logistics_idle=r.owner._ledger.logistics_claim() is None,
            no_active_goal=idle and not dispatch.outstanding,
            no_pending_dispatch=watched and ready and not dispatch.pending_dispatch)
        self.pending = (goal, stamp_ns(odom), gid), fields

    def __call__(self, context):
        sample, self.pending = self.pending, None
        goal, odom, gid = context
        if sample is None or sample[0] != (goal, stamp_ns(odom), gid):
            raise ValueError('missing, reused or mismatched onboard supervision')
        return sample[1], None


def _smoother(node):
    """Read the running smoother, not a guessed velocity profile from disk."""
    import rclpy
    from rcl_interfaces.msg import ParameterType
    from rcl_interfaces.srv import GetParameters
    name = '/velocity_smoother/get_parameters'
    if (node.resolve_service_name(name) != name or node.count_services(name) != 1
            or dict(node.get_service_names_and_types_by_node('velocity_smoother', '/')).get(name)
            != ['rcl_interfaces/srv/GetParameters']):
        raise ValueError('expected one live smoother')
    client = node.create_client(GetParameters, name)
    try:
        if not client.wait_for_service(timeout_sec=2.):
            raise TimeoutError('missing smoother service')
        future = client.call_async(GetParameters.Request(names=['max_decel', 'smoothing_frequency']))
        rclpy.spin_until_future_complete(node, future, timeout_sec=2.)
        if not future.done():
            raise TimeoutError('missing smoother parameters')
        d, hz = future.result().values
        if d.type != ParameterType.PARAMETER_DOUBLE_ARRAY or hz.type != ParameterType.PARAMETER_DOUBLE:
            raise ValueError('unexpected smoother parameter types')
        x, y, w = d.double_array_value
        frequency = hz.double_value
        if y != 0. or not all(math.isfinite(v) and v > 0. for v in (-x, -w, frequency)):
            raise ValueError('unexpected smoother parameters')
        return dict(decel_lin=-x, decel_ang=-w, frequency=frequency)
    finally:
        node.destroy_client(client)


@contextmanager
def onboard_reader(node, peers):
    """Construct only for one supervised onboard leg, before opening the port."""
    settings = _smoother(node)
    with ExitStack() as stack:
        supervisor = OnboardSupervisor(node, peers)
        supervisor.states = States(node, stack)
        reader = NativeStopReader(node, peers, supervisor, **settings)
        yield reader
