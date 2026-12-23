"""Run one fixed synthetic goal. The only output endpoint is a local Gazebo bridge."""
import argparse
import json
from math import hypot, isfinite
import os
from pathlib import Path
import signal
import subprocess
from time import monotonic
from uuid import uuid4

from .isolation import require_isolation
from .session import Session, World, ZERO, milliseconds, within_limits

WORLD = Path(__file__).with_name('world.launch.py')
GOAL = (1.15, .42)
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
    return stamp.sec + stamp.nanosec * 1e-9


class Paths:
    """Keep the last state per FollowPath goal, even when it leaves the status array."""
    def __init__(self):
        self.states = {}

    def record(self, msg):
        for entry in msg.status_list:
            self.states[bytes(entry.goal_info.goal_id.uuid)] = entry.status

    def active(self):
        return {goal for goal, state in self.states.items() if state not in (4, 5, 6)}

    def finished(self, expected, required):
        return (not self.active() and expected in self.states.values()
                and all(self.states.get(goal) == expected for goal in required))


def guarded_spin(session, spin, now, zero):
    """Bound the requested wait and recheck after synchronous callbacks."""
    if not session.started or session.reason:
        spin(.01)
        return
    wall, sim = monotonic(), now()
    if not session.check(wall, sim, phase='before_spin'):
        zero()
        return
    spin(session.wait_budget(wall, sim))
    end = monotonic()
    session.timing['spin_ms'] = milliseconds(end - wall)
    if not session.reason and not session.check(end, now(), phase='post_spin'):
        zero()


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
    if origin != current:
        raise RuntimeError('velocity graph changed')
    if active and not session.reason and not session.check(wall, sim, phase='after_graph'):
        zero()
    return wall, sim


def verify(node, process, interrupt):
    import rclpy
    from action_msgs.msg import GoalStatus, GoalStatusArray
    from geometry_msgs.msg import Twist, TwistStamped
    from lifecycle_msgs.msg import State
    from lifecycle_msgs.srv import GetState
    from nav2_msgs.action import NavigateToPose
    from nav2_msgs.srv import ManageLifecycleNodes
    from nav_msgs.msg import Odometry
    from rclpy.action import ActionClient
    from rclpy.qos import qos_profile_action_status_default, qos_profile_sensor_data
    from sensor_msgs.msg import Imu, LaserScan

    session = Session()
    paths = Paths()
    output = node.create_publisher(Twist, OUTPUT, 1)
    client = ActionClient(node, NavigateToPose, '/navigate_to_pose')
    manager = node.create_client(ManageLifecycleNodes, '/lifecycle_manager_navigation/manage_nodes')
    services = [node.create_client(GetState, '/' + name + '/get_state') for name in
                ('docking_server', 'bt_navigator', 'controller_server', 'collision_monitor')]
    world, writes, lost, rejected = World(), [], [], []
    origin = None
    handle = result = None

    def now():
        return node.get_clock().now().nanoseconds * 1e-9

    def spin(timeout):
        rclpy.spin_once(node, timeout_sec=timeout)

    def zero():
        output.publish(Twist())

    def check_source(topic):
        if origin:
            pubs = node.get_publishers_info_by_topic(topic)
            if len(pubs) != 1 or bytes(pubs[0].endpoint_gid) != origin[topic]:
                raise RuntimeError('unexpected simulator publisher on ' + topic)

    def watch(topic):
        def receive(msg):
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
            session.sample(topic, monotonic(), seconds(msg.header.stamp), stopped=stopped)
        return receive

    def command(msg):
        if not handle:
            return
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
        stamp = seconds(msg.header.stamp)
        pair = session.command(wall, sim, stamp, (v.x, w.z))
        if pair is None:
            return
        if session.reason == 'stamp':
            output.publish(Twist())
            raise RuntimeError('command timestamp rejected')
        if pair != ZERO:
            writes.append((wall, sim, *pair))
            output.publish(msg.twist)
        else:
            if (lost and (v.x, w.z) != ZERO and within_limits((v.x, w.z))
                    and stamp > session.last_command[1] and -.01 <= sim-stamp < .15
                    and not session.missing(wall, sim)):
                rejected.append(wall)
            output.publish(Twist())

    def measure(msg):
        check_source(TRACK)
        p, v = msg.pose.pose.position, msg.twist.twist
        world.record(monotonic(), seconds(msg.header.stamp), p.x, p.y,
                     hypot(v.linear.x, v.linear.y), abs(v.angular.z))

    for topic, kind in (('imu', Imu), ('odom', Odometry), ('scan', LaserScan)):
        node.create_subscription(kind, '/' + topic, watch(topic), qos_profile_sensor_data)
    node.create_subscription(Odometry, TRACK, measure, qos_profile_sensor_data)
    node.create_subscription(GoalStatusArray, PATH_STATUS, paths.record,
                             qos_profile_action_status_default)
    node.create_subscription(TwistStamped, INPUT, command, 10)

    def wait(predicate, timeout, label):
        deadline = monotonic() + timeout
        while not predicate():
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

    try:
        wait(lambda: client.server_is_ready() and endpoints(node) and settled(0),
             55, 'discovery')
        states(State.PRIMARY_STATE_ACTIVE)
        wait(manager.service_is_ready, 5, 'manager')
        origin = endpoints(node)
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = node.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = GOAL
        goal.pose.pose.orientation.w = 1.
        if (not origin or origin != endpoints(node) or not settled(0)
                or not session.begin(monotonic(), now())):
            raise RuntimeError('unsafe simulation start')
        sent = client.send_goal_async(goal)
        wait(sent.done, 5, 'accept')
        handle = sent.result()
        if not handle.accepted or origin != endpoints(node) or not session.check(monotonic(), now()):
            raise RuntimeError('trial could not start')
        result = handle.get_result_async()
        wait(lambda: result.done() or session.reason, 28, 'motion')
        stopped_at = monotonic()
        session.stop('result')
        session.stopped = 0
        output.publish(Twist())
        required = set()
        if interrupt:
            if session.reason != 'command' or not lost or stopped_at - writes[-1][0] > .25:
                raise RuntimeError(f'unexpected stop during silence: {session.reason}')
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
        status = result.result().status
        if status != (GoalStatus.STATUS_CANCELED if interrupt else GoalStatus.STATUS_SUCCEEDED):
            raise RuntimeError(f'unexpected result: {status}')
        wait(lambda: paths.finished(status, required), 3, 'FollowPath terminal state')
        wait(lambda: settled(stopped_at), 4, 'stationary')
        if not paths.finished(status, required):
            raise RuntimeError('unexpected FollowPath after terminal state')
        if not writes or not world.moved(writes[0][0], lost[0] if lost else stopped_at):
            raise RuntimeError('no independent evidence of motion')
        delta = hypot(world.rows[-1][2] - GOAL[0], world.rows[-1][3] - GOAL[1])
        if not interrupt and delta > .20:
            raise RuntimeError(f'world pose outside tolerance: {delta}')
        if (writes[-1][1] - writes[0][1] <= 1
                or not any(v and w for _, _, v, w in writes)
                or len({row[2:] for row in writes}) < 2 or origin != endpoints(node)):
            raise RuntimeError('missing continuous curved motion or graph changed')
        report = dict(
            stamped_sources=[owner for owner, _ in origin['/cmd_vel_nav']],
            dropped_duplicates=session.duplicates, timing=session.timing,
            follow_path_states=sorted(paths.states.values()),
            mode='SIM', status=int(status), stop=session.reason, writes=len(writes),
            sim_motion_s=round(writes[-1][1]-writes[0][1], 3),
            curved=sum(bool(v and w) for _, _, v, w in writes),
            goal_error_m=round(delta, 4) if not interrupt else None,
            rejected_after_loss=len(rejected),
            last_forward_to_zero_ms=round((stopped_at-writes[-1][0])*1000, 1))
        handle = None
        request = ManageLifecycleNodes.Request()
        request.command = request.SHUTDOWN
        future = manager.call_async(request)
        wait(future.done, 15, 'navigation shutdown')
        if not future.result().success:
            raise RuntimeError('Nav2 shutdown failed')
        states(State.PRIMARY_STATE_FINALIZED)
        return report
    except Exception as exc:
        # Attach only relative timing and counts. Do not print while driving.
        exc.add_note(json.dumps(dict(mode='SIM', stop=session.reason, writes=len(writes),
                                     timing=session.timing), allow_nan=False))
        raise
    finally:
        output.publish(Twist())
        if handle and handle.accepted and (result is None or not result.done()):
            session.stop('aborted')
            handle.cancel_goal_async()


def main():
    import rclpy
    from rclpy.parameter import Parameter
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--interrupt', action='store_true')
    parser.add_argument('--log', type=Path, required=True)
    args = parser.parse_args()
    os.environ['GZ_PARTITION'] = 'guard_sim_' + uuid4().hex
    require_isolation()
    rclpy.init(args=[])
    node = rclpy.create_node('guard_trial', parameter_overrides=[Parameter('use_sim_time', value=True)])
    try:
        until = monotonic() + 3.
        while monotonic() < until:
            rclpy.spin_once(node, timeout_sec=.05)
            if node.get_node_names() != ['guard_trial']:
                raise RuntimeError('simulation domain is already occupied')
        with args.log.open('x') as log:
            p = subprocess.Popen(['ros2', 'launch', str(WORLD)], stdout=log, stderr=log,
                                 start_new_session=True)
            try:
                evidence = verify(node, p, args.interrupt)
            finally:
                if p.poll() is None:
                    p.send_signal(signal.SIGINT)
                    try:
                        p.wait(timeout=18)
                    except subprocess.TimeoutExpired:
                        os.killpg(p.pid, signal.SIGTERM)
                        p.wait(timeout=8)
        if p.returncode or '[ERROR]' in args.log.read_text(errors='replace'):
            raise RuntimeError('simulation launch or node error, inspect the trial log')
        print(json.dumps(evidence, allow_nan=False))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
