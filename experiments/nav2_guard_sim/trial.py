"""Run a fixed synthetic goal with an optional separate HOME leg. The only output endpoint is a local Gazebo bridge."""
import argparse
from contextlib import ExitStack, contextmanager, nullcontext
import gc
import json
from math import atan2, cos, hypot, isfinite, remainder, sin, tau
import os
from pathlib import Path
import signal
import threading
import subprocess
from tempfile import TemporaryDirectory
from time import monotonic, thread_time, time_ns
from uuid import uuid4

from .isolation import require_isolation
from .session import CircuitSession, Session, World, ZERO, milliseconds, within_limits

WORLD = Path(__file__).with_name('world.launch.py')
GOAL = (1.15, .42)
# A synthetic pair within the first-leg distance range. No field coordinates.
SHORT_GOAL = (.55, .20)
OUTPUT = '/guard_sim/wheels'
INPUT = '/guard_sim/checked'
STAMPED = 'geometry_msgs/msg/TwistStamped'
ACTION = '/navigate_to_pose/_action/'
PATH_STATUS = '/follow_path/_action/status'
TRACK = '/guard_sim/world'


def endpoints(node):
    """Require the stamped path and sole simulator sink before admitting output."""
    identities = {}
    for name, owner in (('/clock', 'guard_bridge'), ('/imu', 'guard_bridge'),
                        ('/odom', 'guard_bridge'), ('/scan', 'guard_bridge'),
                        ('/cmd_vel_smoothed', 'velocity_smoother'), (INPUT, 'collision_monitor'),
                        (OUTPUT, 'guard_trial'), (TRACK, 'guard_bridge'),
                        (PATH_STATUS, 'controller_server'),
                        (ACTION+'status', 'bt_navigator'), (ACTION+'feedback', 'bt_navigator')):
        pubs = node.get_publishers_info_by_topic(name)
        if len(pubs) != 1 or pubs[0].node_name != owner or not any(pubs[0].endpoint_gid):
            return None
        if owner in ('velocity_smoother', 'collision_monitor') and pubs[0].topic_type != STAMPED:
            return None
        if name == TRACK and pubs[0].topic_type != 'nav_msgs/msg/Odometry':
            return None
        identities[name] = bytes(pubs[0].endpoint_gid)
    if any(node.count_services(ACTION + service) != 1
           for service in ('send_goal', 'get_result', 'cancel_goal')):
        return None
    sources = node.get_publishers_info_by_topic('/cmd_vel_nav')
    # Individual behavior plugins each create a publisher on the same node.
    owners = [p.node_name for p in sources]
    if (set(owners) != {'controller_server', 'behavior_server', 'docking_server'}
            or owners.count('controller_server') != 1 or owners.count('docking_server') != 1
            or node.get_node_names().count('behavior_server') != 1
            or any(p.topic_type != STAMPED or not any(p.endpoint_gid) for p in sources)
            or node.count_publishers('/cmd_vel') or node.count_subscribers('/cmd_vel')):
        return None
    identities['/cmd_vel_nav'] = sorted((p.node_name, bytes(p.endpoint_gid)) for p in sources)
    for name, owner in (('/cmd_vel_nav', 'velocity_smoother'),
                        ('/cmd_vel_smoothed', 'collision_monitor'),
                        (INPUT, 'guard_trial'), (OUTPUT, 'guard_bridge')):
        subs = node.get_subscriptions_info_by_topic(name)
        expected = STAMPED if name != OUTPUT else 'geometry_msgs/msg/Twist'
        if (len(subs) != 1 or subs[0].node_name != owner or subs[0].topic_type != expected
                or not any(subs[0].endpoint_gid)):
            return None
        identities['sub'+name] = bytes(subs[0].endpoint_gid)
    return identities


def seconds(stamp):
    # Match now() exactly, including a first command in the goal's clock tick.
    return (stamp.sec * 1_000_000_000 + stamp.nanosec) * 1e-9


class Paths:
    """Keep the last state per FollowPath goal, even when it leaves the status array."""
    def __init__(self):
        self.states = {}
        self.previous = {}

    def begin_leg(self):
        if self.active():
            raise RuntimeError('unfinished FollowPath before new goal')
        self.previous = self.states.copy()

    def current_states(self):
        return sorted(value for goal, value in self.states.items() if goal not in self.previous)

    def record(self, msg):
        for entry in msg.status_list:
            goal = bytes(entry.goal_info.goal_id.uuid)
            if goal in self.previous and entry.status != self.previous[goal]:
                raise RuntimeError('previous FollowPath status changed')
            before = self.states.get(goal)
            if before in (4, 5, 6) and entry.status != before:
                raise RuntimeError('terminal FollowPath status changed')
            self.states[goal] = entry.status

    def active(self):
        return {goal for goal, state in self.states.items() if state not in (4, 5, 6)}

    def outcome(self, required):
        """Summarize only this leg and the goals active at cancel, without IDs."""
        return dict(follow_path_states=self.current_states(),
                    required_states=sorted(self.states.get(goal, -1) for goal in required),
                    active_count=len(self.active()))

    def mismatch(self, expected, required):
        """Classify a blocked leg without accepting aborts as cancel receipts."""
        if any(self.states.get(goal) in (4, 5, 6) and self.states[goal] != expected
               for goal in required):
            return 'required_terminal_mismatch'
        if self.active():
            return 'still_active'
        if required - self.states.keys():
            return 'required_goal_missing'
        return 'expected_terminal_missing'

    def finished(self, expected, required):
        return (not self.active() and expected in self.current_states()
                and all(goal not in self.previous and self.states.get(goal) == expected
                        for goal in required))


@contextmanager
def observe_gc(session):
    """Measure collections during navigation without changing the GC policy."""
    start = None

    def observe(phase, info):
        nonlocal start
        if phase == 'start':
            start = monotonic()
        elif phase == 'stop' and start is not None:
            duration = milliseconds(monotonic() - start)
            if duration > session.timing.get('max_gc_ms', 0.):
                session.timing.update(max_gc_ms=duration, peak_gc_generation=info['generation'])
            start = None

    gc.callbacks.append(observe)
    try:
        yield
    finally:
        gc.callbacks.remove(observe)


def guarded_spin(session, spin, now, zero):
    """Bound the requested wait and recheck after synchronous callbacks."""
    if not session.started or session.reason:
        spin(.01)
        return
    wall, sim = monotonic(), now()
    if not session.check(wall, sim, phase='before_spin'):
        zero()
        return
    cpu = thread_time()
    requested = session.wait_budget(wall, sim)
    spin(requested)
    end = monotonic()
    after = now()
    # The deadline check and stop take precedence over diagnostics.
    if not session.reason and not session.check(end, after, phase='post_spin'):
        zero()
    timing = session.timing
    cpu_end = thread_time()
    timing['spin_ms'] = milliseconds(end - wall)
    if timing['spin_ms'] > timing.get('max_spin_ms', 0.):
        timing.update(max_spin_ms=timing['spin_ms'],
                      peak_spin_cpu_ms=milliseconds(cpu_end - cpu),
                      peak_spin_requested_ms=milliseconds(requested),
                      peak_spin_sim_ms=milliseconds(after - sim))
    previous_wall, previous_sim, previous_cpu = session.clock_observed or (wall, sim, cpu)
    session.clock_spins += 1
    gap = milliseconds(end - previous_wall)
    # Bind delivered DDS samples to the same interval as the stalled clock.
    # Lifetime maxima from different parts of a leg cannot explain one stall.
    if gap > timing.get('max_clock_gap_ms', 0.) or session.reason:
        window = dict(wall_ms=gap, cpu_ms=milliseconds(cpu_end - previous_cpu),
                      sim_ms=milliseconds(after - previous_sim), spins=session.clock_spins,
                      dds={k: dict(v) for k, v in session.clock_dds.items()})
        if gap > timing.get('max_clock_gap_ms', 0.):
            timing.update(max_clock_gap_ms=gap, peak_clock_window=window)
        if session.reason:
            timing['stop_clock_window'] = window
    if after != previous_sim:
        session.clock_observed = end, after, cpu_end
        session.clock_dds.clear()
        session.clock_spins = 0
    elif session.clock_observed is None:
        session.clock_observed = previous_wall, previous_sim, previous_cpu


@contextmanager
def admission(circuit, session, now, zero):
    """Serialize with dashboard stop. Never renew a lease while waiting for the lock."""
    with circuit.lock if circuit else nullcontext():
        if circuit and circuit.stop.is_set():
            zero()
            raise RuntimeError('dashboard stop')
        active = session.check(monotonic(), now(), phase='before_send')
        if not active:
            zero()
        yield active


def command_clock(node, origin, session, now, zero):
    """Keep full identity checks even after a timeout or simulated loss."""
    active = session.started and not session.reason
    if active and not session.check(monotonic(), now(), phase='before_graph'):
        zero()
    start = monotonic()
    current = endpoints(node)
    wall, sim = monotonic(), now()
    if active:
        session.timing['graph_ms'] = milliseconds(wall - start)
        session.timing['max_graph_ms'] = max(session.timing.get('max_graph_ms', 0.),
                                             session.timing['graph_ms'])
    if origin != current:
        raise RuntimeError('velocity graph changed')
    if active and not session.reason and not session.check(wall, sim, phase='after_graph'):
        zero()
    return wall, sim


def arrival_error(position, heading, target, yaw, round_trip):
    """Use independent world observations, never the requested or AMCL pose."""
    distance = hypot(position[0] - target[0], position[1] - target[1])
    angle = abs(remainder(heading - yaw, tau))
    if (not isfinite(distance) or not isfinite(angle) or distance > .20
            or round_trip and (distance > .08 or angle > .10)):
        raise RuntimeError(f'world pose outside tolerance: {distance:.4f} m, {angle:.4f} rad')
    return distance, angle


def fresh_departure(session, wall, sim):
    """F75 only. Before dispatch, leave 120 ms of the 180 ms odometry lease."""
    return session.missing(wall, sim) is None and session.missing(wall + .12, sim + .12) is None


def return_point(near_trip):
    """Synthetic world only. Split the two half-turns across separate goals."""
    return ('F75', (.75, 0.), tau / 2) if near_trip else ('S1', SHORT_GOAL, tau / 4)


def verify(node, process, interrupt, round_trip=False, circuit=None, *, near_trip=False):
    if near_trip and (not round_trip or circuit is not None):
        raise ValueError('F75 is a separate public round trip')
    if interrupt and round_trip:
        raise ValueError('interrupted sessions cannot have a return leg')
    from action_msgs.msg import GoalStatus, GoalStatusArray
    from geometry_msgs.msg import Twist, TwistStamped
    from lifecycle_msgs.msg import State
    from lifecycle_msgs.srv import GetState
    from nav2_msgs.action import NavigateToPose
    from nav2_msgs.srv import ManageLifecycleNodes
    from nav_msgs.msg import Odometry, Path as NavPath
    from rclpy.action import ActionClient
    from rclpy.qos import qos_profile_action_status_default, qos_profile_sensor_data
    from sensor_msgs.msg import Imu, LaserScan

    session = CircuitSession() if circuit else Session()
    paths = Paths()
    output = node.create_publisher(Twist, OUTPUT, 1)
    client = ActionClient(node, NavigateToPose, '/navigate_to_pose')
    manager = node.create_client(ManageLifecycleNodes, '/lifecycle_manager_navigation/manage_nodes')
    localization = node.create_client(
        ManageLifecycleNodes, '/lifecycle_manager_localization/manage_nodes')
    services = [node.create_client(GetState, '/' + name + '/get_state') for name in
                ('docking_server', 'bt_navigator', 'controller_server', 'collision_monitor')]
    world, writes, lost, rejected = World(), [], [], []
    origin = None
    handle = result = None
    goal_ids = set()
    phase = 'discovery'
    shutdown_rejected = 0
    world_yaw = None

    def now():
        return node.get_clock().now().nanoseconds * 1e-9

    # Keep the trial's single executor attached across callbacks.
    spin = node.executor.spin_once

    def zero():
        output.publish(Twist())

    def check_source(topic):
        if origin:
            pubs = node.get_publishers_info_by_topic(topic)
            if len(pubs) != 1 or bytes(pubs[0].endpoint_gid) != origin[topic]:
                raise RuntimeError('unexpected simulator publisher on ' + topic)

    def watch(topic):
        def receive(msg, info):
            entered, epoch = monotonic(), time_ns()
            check_source('/' + topic)
            stopped = False
            if topic == 'odom':
                v = msg.twist.twist
                stopped = hypot(v.linear.x, v.linear.y) < .001 and abs(v.angular.z) < .001
                if not all(map(isfinite, (v.linear.x, v.linear.y, v.angular.z))):
                    session.stop('invalid odom')
            elif topic == 'imu':
                q = msg.orientation
                if not .99 <= hypot(q.x, q.y, q.z, q.w) <= 1.01:
                    session.stop('invalid imu')
            elif not any(isfinite(r) and 0 < msg.range_min <= r <= msg.range_max for r in msg.ranges):
                session.stop('invalid scan')
            # Validation cannot renew a sample. Account for time in graph
            # lookups against its lease even if /clock stopped advancing.
            session.sample(topic, entered, seconds(msg.header.stamp), stopped=stopped)
            session.observe_sensor(topic, epoch, info, monotonic() - entered)
        return receive

    def command(msg, info):
        nonlocal shutdown_rejected
        if not handle:
            # After the final goal shutdown still spins the executor. Count
            # late inputs, never forward them or treat them as a new session.
            if goal_ids and (msg.twist.linear.x or msg.twist.angular.z):
                if phase != 'shutdown':
                    raise RuntimeError('nonzero command between goals')
                shutdown_rejected += 1
            return
        entered = monotonic(), now()
        stamp = seconds(msg.header.stamp)
        session.observe_command(entered[0], time_ns(), entered[1], stamp, info)
        wall, sim = command_clock(node, origin, session, now, zero)
        if (interrupt and writes and wall - writes[0][0] >= 1.5
                and sim - writes[0][1] >= 1.15):
            if not lost:
                lost.append(wall)
            if wall - lost[0] < .55:
                return
        v, w = msg.twist.linear, msg.twist.angular
        if any((v.y, v.z, w.x, w.y)):
            raise RuntimeError('unexpected velocity axes')
        pair = session.command(wall, sim, stamp, (v.x, w.z), entered=entered)
        if pair is None:
            return
        if session.reason == 'stamp':
            output.publish(Twist())
            raise RuntimeError('command timestamp rejected')
        if pair != ZERO:
            with admission(circuit, session, now, zero) as active:
                if active:
                    output.publish(msg.twist)
                    writes.append((wall, sim, *pair))
        else:
            if (lost and (v.x, w.z) != ZERO and within_limits((v.x, w.z))
                    and stamp > session.last_command[1] and -.01 <= sim-stamp < .15
                    and not session.missing(wall, sim)):
                rejected.append(wall)
            output.publish(Twist())

    def measure(msg):
        nonlocal world_yaw
        check_source(TRACK)
        q = msg.pose.pose.orientation
        if not .99 <= hypot(q.x, q.y, q.z, q.w) <= 1.01:
            raise RuntimeError('invalid world orientation')
        world_yaw = atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
        p, v = msg.pose.pose.position, msg.twist.twist
        if circuit:
            circuit.record(seconds(msg.header.stamp), p.x, p.y, world_yaw, v.linear.x)
        world.record(monotonic(), seconds(msg.header.stamp), p.x, p.y,
                     hypot(v.linear.x, v.linear.y), abs(v.angular.z))

    for topic, kind in (('imu', Imu), ('odom', Odometry), ('scan', LaserScan)):
        node.create_subscription(kind, '/' + topic, watch(topic), qos_profile_sensor_data)
    if circuit:
        node.create_subscription(NavPath, '/plan', circuit.plan, 5)
        from nav_msgs.msg import OccupancyGrid
        from rclpy.qos import DurabilityPolicy, QoSProfile
        from .circuit import AMCL_MAP, refine_grid
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        localization_map = node.create_publisher(OccupancyGrid, AMCL_MAP, map_qos)
        node.create_subscription(OccupancyGrid, '/map',
                                 lambda msg: localization_map.publish(refine_grid(msg)), map_qos)
    node.create_subscription(Odometry, TRACK, measure, qos_profile_sensor_data)
    node.create_subscription(GoalStatusArray, PATH_STATUS, paths.record,
                             qos_profile_action_status_default)
    node.create_subscription(TwistStamped, INPUT, command, 10)

    def wait(predicate, timeout, label):
        deadline = monotonic() + timeout
        while not predicate():
            if circuit and circuit.stop.is_set():
                zero()
                raise RuntimeError('dashboard stop')
            if process.poll() is not None or monotonic() >= deadline:
                raise RuntimeError(f'{label} timeout, stop={session.reason}, '
                                   f'streams={list(session.samples)}, writes={len(writes)}')
            guarded_spin(session, spin, now, zero)

    def settled(since):
        wall, sim = monotonic(), now()
        return (world.settled(since, wall, sim) and session.stopped == 4
                and not session.missing(wall, sim))

    def states(expected):
        for service in services:
            limit = monotonic() + 30
            wait(service.service_is_ready, 10, 'lifecycle service')
            while True:
                future = service.call_async(GetState.Request())
                wait(future.done, 5, service.srv_name)
                if future.result().current_state.id == expected:
                    break
                if monotonic() >= limit:
                    raise RuntimeError('wrong lifecycle state at ' + service.srv_name)
                tick = monotonic() + .2
                wait(lambda: monotonic() >= tick, 1, 'lifecycle')

    def run_leg(target, yaw=0.):
        nonlocal handle, result
        if near_trip:
            wait(lambda: settled(0) and fresh_departure(session, monotonic(), now()),
                 2, 'fresh F75 departure data')
        paths.begin_leg()
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = node.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = target
        goal.pose.pose.orientation.z = sin(yaw / 2)
        goal.pose.pose.orientation.w = cos(yaw / 2)
        if (not origin or origin != endpoints(node) or not settled(0)
                or not session.begin(monotonic(), now())):
            raise RuntimeError('unsafe simulation start')
        with admission(circuit, session, now, zero) as active:
            if not active:
                raise RuntimeError('simulation expired before goal dispatch')
            sent = client.send_goal_async(goal)
        wait(sent.done, 5, 'accept')
        handle = sent.result()
        if not handle.accepted or origin != endpoints(node) or not session.check(monotonic(), now()):
            raise RuntimeError('trial could not start')
        identifier = bytes(handle.goal_id.uuid)
        if len(identifier) != 16 or not any(identifier) or identifier in goal_ids:
            raise RuntimeError('invalid or repeated NavigateToPose goal ID')
        goal_ids.add(identifier)
        result = handle.get_result_async()
        with observe_gc(session):
            wait(lambda: result.done() or session.reason, session.goal_timeout + 3, 'motion')
        stopped_at = monotonic()
        session.stop('result')
        session.stopped = 0
        output.publish(Twist())
        required = set()
        # A host-time interruption ends this session irreversibly. The circuit
        # may offer a *new* action only after both actions acknowledge cancel.
        stalled = (circuit is not None and not result.done()
                   and session.host_stall() and not circuit.stop.is_set())
        if interrupt or stalled:
            if interrupt and (session.reason != 'command' or not lost or stopped_at - writes[-1][0] > .25):
                raise RuntimeError(f'unexpected stop during silence: {session.reason}')
            if interrupt:
                wait(lambda: rejected, 2, 'reconnection refused')
            required = paths.active()
            if not required:
                raise RuntimeError('missing live FollowPath goal before cancellation')
            cancel = handle.cancel_goal_async()
            wait(cancel.done, 4, 'cancel')
            if not any(x.goal_id == handle.goal_id for x in cancel.result().goals_canceling):
                raise RuntimeError('missing cancellation acknowledgement')
        elif session.reason not in ('zero', 'result'):
            raise RuntimeError(f'guard stopped at {len(writes)} writes: {session.reason}')
        wait(result.done, 5, 'terminal state')
        reply = result.result()
        if reply.result.error_code != 0:
            raise RuntimeError('navigation action reported an error')
        status = reply.status
        if status != (GoalStatus.STATUS_CANCELED if interrupt or stalled else GoalStatus.STATUS_SUCCEEDED):
            raise RuntimeError(f'unexpected result: {status}')
        try:
            wait(lambda: paths.finished(status, required), 3, 'FollowPath terminal state')
        except RuntimeError as exc:
            exc.add_note(json.dumps(dict(navigate_status=status,
                                         blocked_by=paths.mismatch(status, required),
                                         **paths.outcome(required))))
            raise
        wait(lambda: settled(stopped_at), 4, 'stationary')
        if not paths.finished(status, required):
            raise RuntimeError('unexpected FollowPath after terminal state')
        if stalled:
            if origin != endpoints(node):
                raise RuntimeError('graph changed during cancellation')
            handle = result = None
            return None
        if not writes or not world.moved(writes[0][0], lost[0] if lost else stopped_at):
            raise RuntimeError('no independent evidence of motion')
        if not interrupt:
            delta, angle = arrival_error(world.rows[-1][2:4], world_yaw, target, yaw, round_trip)
        if (writes[-1][1] - writes[0][1] <= 1
                or not any(v and w for _, _, v, w in writes)
                or len({row[2:] for row in writes}) < 2 or origin != endpoints(node)):
            raise RuntimeError('missing continuous curved motion or graph changed')
        report = dict(
            stamped_sources=[owner for owner, _ in origin['/cmd_vel_nav']],
            dropped_duplicates=session.duplicates, timing=session.timing,
            follow_path_states=paths.current_states(),
            mode='SIM', status=int(status), stop=session.reason, writes=len(writes),
            sim_motion_s=round(writes[-1][1]-writes[0][1], 3),
            curved=sum(bool(v and w) for _, _, v, w in writes),
            goal_error_m=round(delta, 4) if not interrupt else None,
            yaw_error_rad=round(angle, 4) if not interrupt else None,
            rejected_after_loss=len(rejected),
            last_forward_to_zero_ms=round((stopped_at-writes[-1][0])*1000, 1))
        handle = result = None
        return report

    try:
        wait(lambda: settled(0) and client.server_is_ready() and endpoints(node),
             55, 'discovery')
        states(State.PRIMARY_STATE_ACTIVE)
        wait(manager.service_is_ready, 5, 'manager')
        wait(localization.service_is_ready, 5, 'localization manager')
        origin = endpoints(node)
        if not circuit:
            # Lifecycle RPCs can outlast the initial stationary sample window.
            # Require new observations before the very first goal as for HOME.
            gc.collect()
            since = monotonic()
            wait(lambda: monotonic() - since >= .5 and settled(since), 4, 'first readiness')
        if circuit:
            circuit.state['status'] = 'READY'
            wait(circuit.start.is_set, 120, 'dashboard start')
            circuit.state['status'] = 'RUNNING'
            for index, name in enumerate(circuit.state['route'][1:], 1):
                phase = name
                # Collect cyclic ROS objects while stationary, before fresh samples.
                gc.collect()
                x, y, yaw = circuit.points[name]
                start_wall, start_sim = monotonic(), now()
                for attempt in range(3):
                    # Each attempt must supply its own independent motion evidence.
                    writes, lost, rejected = [], [], []
                    session = CircuitSession()
                    since = monotonic()
                    wait(lambda: monotonic()-since >= .5 and settled(since), 5, name+' readiness')
                    if circuit.stop.is_set():
                        raise RuntimeError('dashboard stop')
                    # Keep the original per-leg time cap, including approval waits.
                    remaining = CircuitSession.goal_timeout - max(
                        monotonic() - start_wall, now() - start_sim)
                    if remaining <= 0:
                        raise RuntimeError('circuit deadline')
                    session.goal_timeout = remaining
                    print('SIM leg', name, attempt+1, flush=True)
                    outcome = run_leg((x, y), yaw)
                    if outcome is not None:
                        circuit.legs[name] = outcome
                        break
                    with circuit.lock:
                        circuit.state['interruptions'].append(dict(
                            leg=name, cause=session.reason, timing=session.timing,
                            canceled=True, stopped=True, sample=len(circuit.track),
                            writes=len(writes), follow_path_states=paths.current_states()))
                        if attempt == 2:
                            raise RuntimeError('repeated host stalls')
                        circuit.retry.clear()
                        circuit.state.update(status='STOPPED', speed=0.,
                                             reason='지연 정지 · 목표 취소와 정지 확인 완료')
                    circuit.save()
                    wait(circuit.retry.is_set, min(30., remaining), 'new SIM request')
                    circuit.state.update(status='RUNNING', reason='')
                circuit.legs[name]['end_sample'] = len(circuit.track)
                circuit.state['index'] = index
                circuit.save()
                print('SIM arrived', name, circuit.legs[name]['goal_error_m'], flush=True)
            report = dict(mode='SIM', legs=circuit.legs)
            circuit.state['status'] = 'DONE'
        elif round_trip:
            marker, target, yaw = return_point(near_trip)
            phase = marker
            report = run_leg(target, yaw)
            # New measurements and a fresh stop gate. Preserve the graph and
            # old action identities to distinguish retained status history.
            phase = 'HOME readiness'
            gc.collect()
            since = monotonic()
            session = Session()
            writes, lost, rejected = [], [], []
            wait(lambda: monotonic() - since >= .5 and settled(since), 4, 'HOME readiness')
            phase = 'HOME'
            home = run_leg((0., 0.))
            report = {'mode': 'SIM', marker: report, 'HOME': home}
        else:
            phase = 'interrupt' if interrupt else 'outbound'
            report = run_leg(GOAL)
        phase = 'shutdown'
        request = ManageLifecycleNodes.Request()
        request.command = request.SHUTDOWN
        future = manager.call_async(request)
        wait(future.done, 15, 'navigation shutdown')
        if not future.result().success:
            raise RuntimeError('Nav2 shutdown failed')
        states(State.PRIMARY_STATE_FINALIZED)
        # Drain the second lifecycle manager before terminating the container.
        wait(localization.service_is_ready, 5, 'localization manager')
        future = localization.call_async(request)
        wait(future.done, 12, 'localization shutdown')
        if not future.result().success:
            raise RuntimeError('localization shutdown failed')
        report['shutdown_nonzero_rejected'] = shutdown_rejected
        return report
    except Exception as exc:
        # Attach only relative timing and counts. Do not print while driving.
        exc.add_note(json.dumps(dict(mode='SIM', leg=phase, stop=session.reason, writes=len(writes),
                                     timing=session.timing), allow_nan=False))
        raise
    finally:
        output.publish(Twist())
        if handle and handle.accepted and (result is None or not result.done()):
            session.stop('aborted')
            handle.cancel_goal_async()


def start_gazebo(launch, sdf, log, *, near_trip=False):
    until = monotonic() + 10.
    while not sdf.exists():
        if launch.poll() is not None or monotonic() > until:
            raise RuntimeError('missing simulator world')
        threading.Event().wait(.05)
    env = os.environ.copy()
    if near_trip:
        # Match the documented headless llvmpipe budget even outside the wrapper.
        env.setdefault('LP_NUM_THREADS', '2')
    return subprocess.Popen(['gz', 'sim', '-s', '-r', '--headless-rendering', str(sdf)], env=env,
                            start_new_session=True, stdout=log, stderr=log)


def stop_gazebo(server):
    """The ROS bridge has closed. Stop only this private Gazebo partition."""
    try:
        if server.poll() is not None:
            raise RuntimeError('Gazebo exited early')
        result = subprocess.run(
            ['gz', 'service', '-s', '/server_control', '--reqtype', 'gz.msgs.ServerControl',
             '--reptype', 'gz.msgs.Boolean', '--timeout', '2000', '--req', 'stop: true'],
            check=True, capture_output=True, text=True, timeout=6)
        if 'data: true' not in result.stdout or server.wait(timeout=8) != 0:
            raise RuntimeError('Gazebo did not exit cleanly')
    finally:
        if server.poll() is None:
            os.killpg(server.pid, signal.SIGINT)
            try:
                server.wait(timeout=6)
            except subprocess.TimeoutExpired:
                os.killpg(server.pid, signal.SIGKILL)
                server.wait(timeout=4)


def start_launch(env, log):
    # We signal the launch PID, not a foreground terminal group. In interactive
    # mode Jazzy assumes Ctrl+C has already reached every child and skips them.
    return subprocess.Popen(['ros2', 'launch', '--noninteractive', str(WORLD)],
                            stdin=subprocess.DEVNULL, stdout=log, stderr=log,
                            env=env, start_new_session=True)


def finish_launch(launch, gazebo):
    """Keep Gazebo alive until ROS (including the bridge) has drained."""
    try:
        if launch.poll() is not None:
            raise RuntimeError('ROS launch exited before shutdown')
        launch.send_signal(signal.SIGINT)
        try:
            launch.wait(timeout=18)
        except subprocess.TimeoutExpired:
            os.killpg(launch.pid, signal.SIGTERM)
            launch.wait(timeout=8)
            raise RuntimeError('ROS launch required SIGTERM')
    finally:
        if gazebo is not None:
            stop_gazebo(gazebo)


def check_launch(log, returncode, round_trip):
    if returncode or '[ERROR]' in log or 'failed to terminate' in log:
        raise RuntimeError('simulation launch or node error, inspect the trial log')
    if round_trip and 'nav2_controller::PoseProgressChecker' not in log:
        raise RuntimeError('no confirmation of the SIM return progress checker')


def main():
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.parameter import Parameter
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--interrupt', action='store_true')
    mode.add_argument('--round-trip', action='store_true',
                      help='after a confirmed stop, send a new synthetic HOME goal')
    mode.add_argument('--near-trip', action='store_true',
                      help='drive 75 cm in the public world, face HOME, stop, then return')
    parser.add_argument('--log', type=Path, required=True)
    mode.add_argument('--circuit', nargs=3, type=Path, metavar=('MAP', 'DRAFT', 'PRIVATE_DIR'))
    parser.add_argument('--obstacle', type=float, nargs=5, metavar=('X', 'Y', 'DX', 'DY', 'HEIGHT'))
    args = parser.parse_args()
    if args.near_trip:
        args.round_trip = True
    if args.obstacle and not args.circuit:
        parser.error('obstacle needs a circuit')
    circuit = None
    if args.circuit:
        from .circuit import Circuit
        if args.log.resolve().parent != args.circuit[2].resolve():
            parser.error('keep the circuit log in the private output directory')
        circuit = Circuit(*args.circuit, args.obstacle)
        args.round_trip = True
    os.environ['GZ_PARTITION'] = 'guard_sim_' + uuid4().hex
    require_isolation()
    with ExitStack() as cleanup:
        rclpy.init(args=[])
        cleanup.callback(rclpy.try_shutdown)
        node = rclpy.create_node('guard_trial', parameter_overrides=[
            Parameter('use_sim_time', value=True)])
        cleanup.callback(node.destroy_node)
        # rclpy.spin_once(node) would add/remove the node and wake its wait set
        # on every call. Keep one private executor from discovery through drain.
        executor = SingleThreadedExecutor(context=node.context)
        cleanup.callback(executor.shutdown)
        if not executor.add_node(node):
            raise RuntimeError('simulation executor rejected the trial node')
        cleanup.callback(executor.remove_node, node)
        until = monotonic() + 3.
        while monotonic() < until:
            executor.spin_once(timeout_sec=.05)
            if node.get_node_names() != ['guard_trial']:
                raise RuntimeError('simulation domain is already occupied')
        with args.log.open('x') as log, TemporaryDirectory(prefix='guard-world-') as tmp:
            env = dict(os.environ, MOVEIT_GUARD_ROUND_TRIP='1' if args.round_trip else '0')
            env['MOVEIT_GUARD_F75'] = '1' if args.near_trip else '0'
            env.pop('MOVEIT_CIRCUIT_CONFIG', None)
            if circuit:
                env['MOVEIT_CIRCUIT_CONFIG'] = str(circuit.config.resolve())
            world_dir = circuit.config.resolve().parent if circuit else Path(tmp)
            env['MOVEIT_GUARD_WORLD_DIR'] = str(world_dir)
            p = start_launch(env, log)
            gazebo = None
            failure = None
            try:
                gazebo = start_gazebo(p, world_dir / 'trial.sdf', log, near_trip=args.near_trip)
                server = circuit.serve() if circuit else None
                try:
                    evidence = verify(node, p, args.interrupt, args.round_trip, circuit,
                                      near_trip=args.near_trip)
                except Exception as exc:
                    if circuit:
                        circuit.state.update(status='FAILED', reason=str(exc))
                    raise
                finally:
                    if circuit:
                        circuit.save()
                        threading.Event().wait(2.)
                        server.shutdown()
                        server.server_close()
            except BaseException as exc:
                failure = exc
                raise
            finally:
                # A motion failure and a bridge crash can occur in the same
                # run. Keep the motion evidence and check the launch log too.
                try:
                    try:
                        finish_launch(p, gazebo)
                    except Exception as teardown:
                        # A Gazebo timeout must not hide a preceding ROS crash.
                        log.flush()
                        try:
                            check_launch(args.log.read_text(errors='replace'), p.returncode,
                                         args.round_trip)
                        except RuntimeError as ros_error:
                            raise RuntimeError(f'{teardown} / {ros_error}') from teardown
                        raise
                    log.flush()
                    check_launch(args.log.read_text(errors='replace'), p.returncode, args.round_trip)
                except Exception as shutdown:
                    if failure is None:
                        raise
                    failure.add_note(f'additional launch/teardown failure: {shutdown}')
        print(json.dumps(evidence, allow_nan=False))


if __name__ == '__main__':
    main()
