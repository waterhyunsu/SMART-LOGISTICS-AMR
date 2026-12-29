"""Opt-in local Nav2 transport bench. No controller, ROS speed output or robot.

Stock Jazzy bt_navigator sends a synthetic path to a capture-only FollowPath
server in the optional end-to-end check. No controller or velocity topic is
used. The default context manager still only requests planning.
"""
import argparse
from contextlib import contextmanager
from dataclasses import dataclass
import math
import os
from pathlib import Path
import secrets
import signal
import subprocess
import tempfile
import threading
import time


_TREE = """<root BTCPP_format="4" main_tree_to_execute="Probe">
  <BehaviorTree ID="Probe">
    <ComputePathToPose goal="{goal}" path="{path}" planner_id="CaptureOnly"/>
  </BehaviorTree>
</root>"""


_WITH_CHILD = """<root BTCPP_format="4" main_tree_to_execute="Probe">
  <BehaviorTree ID="Probe">
    <Sequence>
      <ComputePathToPose goal="{goal}" path="{path}" planner_id="CaptureOnly"/>
      <FollowPath path="{path}" controller_id="CaptureOnly" error_code_id="{follow_path_error_code}"/>
    </Sequence>
  </BehaviorTree>
</root>"""


class _Child:
    """One synthetic FollowPath receiver. It never publishes or executes a path."""

    def __init__(self):
        self.started = threading.Event()
        self.done = threading.Event()
        self.seen = set()
        self.canceled = self.wait_for_cancel = False
        self.abort_requested = False
        self.aborted_goal = None

    def reset(self, wait_for_cancel, *, abort=False):
        if wait_for_cancel and abort:
            raise ValueError('choose cancellation or abort')
        if self.started.is_set() and not self.done.is_set():
            raise RuntimeError('previous child not terminated')
        self.abort_requested = abort
        self.aborted_goal = None
        self.started.clear()
        self.done.clear()
        self.canceled = False
        self.wait_for_cancel = wait_for_cancel

    def capture(self, handle):
        from nav2_msgs.action import FollowPath

        msg = handle.request
        uid = bytes(handle.goal_id.uuid)
        result = FollowPath.Result()
        if (self.started.is_set() or len(uid) != 16 or not any(uid) or uid in self.seen or
                msg.controller_id != 'CaptureOnly' or len(msg.path.poses) != 1):
            handle.abort()
            return result
        self.seen.add(uid)
        self.started.set()
        if self.abort_requested:
            result.error_code = FollowPath.Result.FAILED_TO_MAKE_PROGRESS
            result.error_msg = 'synthetic BENCH progress failure'
            handle.abort()
            self.aborted_goal = uid.hex()
        elif self.wait_for_cancel:
            end = time.monotonic() + 3.
            while not handle.is_cancel_requested:
                if time.monotonic() >= end:
                    handle.abort()
                    return result
                time.sleep(.005)
            handle.canceled()
            self.canceled = True
        else:
            handle.succeed()
        self.done.set()
        return result


@dataclass(frozen=True)
class Bench:
    node: object
    action_name: str
    received: list

    def check(self):
        expected = {'bench_client', 'bench_planner', 'bt_navigator',
                    'bt_navigator_navigate_to_pose_rclcpp_node'}
        nodes = self.node.get_node_names_and_namespaces()
        if (len(nodes) != len(set(nodes)) or
                any(namespace != self.node.get_namespace() or name not in expected
                    for name, namespace in nodes)):
            raise RuntimeError('unexpected node on transport-only bench')
        topics = self.node.get_topic_names_and_types()
        bad = [t for t, types in topics if self.node.count_publishers(t)
               and (t == '/clock' or 'cmd_vel' in t or
                    any(name in types for name in ('geometry_msgs/msg/Twist',
                                                   'geometry_msgs/msg/TwistStamped')))]
        if bad:
            raise RuntimeError('clock or velocity publisher on transport-only bench')


@contextmanager
def _isolate(directory):
    if os.getenv('ROS_DISTRO') != 'jazzy':
        raise RuntimeError('source ROS 2 Jazzy in a fresh process')
    settings = dict(ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
                    RMW_IMPLEMENTATION='rmw_fastrtps_cpp', SKIP_DEFAULT_XML='1',
                    ROS_DOMAIN_ID=str(secrets.choice([i for i in range(39, 95) if not 60 <= i <= 79])),
                    ROS_HOME=directory, ROS_LOG_DIR=directory)
    forbidden = ('ROS_STATIC_PEERS', 'ROS_DISCOVERY_SERVER', 'ROS_LOCALHOST_ONLY',
                 'FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE',
                 'FASTDDS_ENVIRONMENT_FILE', 'ROS_REMAP_ARGS', 'CYCLONEDDS_URI',
                 'ROS_NAMESPACE', 'ROS_SUPER_CLIENT', 'ROS_DISCOVERY_SERVER_LIST')
    original = {k: os.getenv(k) for k in (*forbidden, *settings)}
    try:
        for key in forbidden:
            os.environ.pop(key, None)
        os.environ.update(settings)
        yield
    finally:
        for key, value in original.items():
            if value is None:
                os.environ.pop(key, None)
            else:
                os.environ[key] = value


def _transition(node, client, transition_id):
    import rclpy
    from lifecycle_msgs.srv import ChangeState
    if not client.wait_for_service(timeout_sec=5.):
        raise RuntimeError('navigator lifecycle unavailable')
    request = ChangeState.Request()
    request.transition.id = transition_id
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=6.)
    if not future.done() or not future.result().success:
        raise RuntimeError(f'navigator transition {transition_id} failed')


@contextmanager
def bench(*, child=None, preview=None):
    """Enter before rclpy.init. Spin only the exposed client node in the caller."""
    with tempfile.TemporaryDirectory(prefix='moveit_nav_probe_') as home, _isolate(home):
        import rclpy
        from rclpy.action import ActionClient, ActionServer
        from rclpy.executors import MultiThreadedExecutor
        from rclpy.action import CancelResponse
        from rclpy.callback_groups import ReentrantCallbackGroup
        from lifecycle_msgs.msg import Transition
        from lifecycle_msgs.srv import ChangeState
        from nav2_msgs.action import ComputePathToPose, FollowPath, NavigateToPose
        from geometry_msgs.msg import TransformStamped
        from tf2_msgs.msg import TFMessage
        from rclpy.qos import DurabilityPolicy, QoSProfile
        if rclpy.ok():
            raise RuntimeError('use a fresh local process before ROS initialization')
        namespace = '/probe_' + secrets.token_hex(10)
        path = Path(home) / 'capture.xml'
        path.write_text(_TREE if child is None else _WITH_CHILD)
        child_server = None
        proc = planner = client = executor = thread = server = None
        received = []
        rclpy.init(args=[])
        try:
            client = rclpy.create_node('bench_client', namespace=namespace, cli_args=[
                '--ros-args', '-r', '/navigate_to_pose:=navigate_to_pose',
                '-r', '/compute_path_to_pose:=compute_path_to_pose'])
            for _ in range(12):
                rclpy.spin_once(client, timeout_sec=.05)
            if set(client.get_node_names_and_namespaces()) != {('bench_client', namespace)}:
                raise RuntimeError('bench domain already occupied')
            planner = rclpy.create_node('bench_planner', namespace=namespace)

            def capture(handle):
                pose = handle.request.goal
                result = ComputePathToPose.Result()
                if preview is not None and handle.request.planner_id == 'GridBased':
                    result.path = preview(handle.request, planner.get_clock().now().to_msg())
                    handle.succeed()
                    return result
                if handle.request.planner_id != 'CaptureOnly' or pose.header.frame_id != 'map':
                    handle.abort()
                    return result
                received.append(pose)
                result.path.header = pose.header
                result.path.poses = [pose]
                handle.succeed()
                return result

            server = ActionServer(planner, ComputePathToPose, 'compute_path_to_pose', capture)
            publisher = planner.create_publisher(
                TFMessage, 'tf_static', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            transform = TransformStamped()
            transform.header.frame_id = 'map'
            transform.child_frame_id = 'base_link'
            transform.header.stamp = planner.get_clock().now().to_msg()
            transform.transform.rotation.w = 1.
            publisher.publish(TFMessage(transforms=[transform]))
            if child is not None:
                # The cancel service must run while capture is waiting for it.
                child_server = ActionServer(
                    planner, FollowPath, 'follow_path', child.capture,
                    callback_group=ReentrantCallbackGroup(),
                    cancel_callback=lambda request: CancelResponse.ACCEPT)
            executor = MultiThreadedExecutor(num_threads=2)
            executor.add_node(planner)
            thread = threading.Thread(target=executor.spin, daemon=True)
            thread.start()
            proc = subprocess.Popen([
                '/opt/ros/jazzy/lib/nav2_bt_navigator/bt_navigator', '--ros-args',
                '-r', f'__ns:={namespace}', '-r', '/tf_static:=tf_static', '-r', '/tf:=tf',
                '-r', '/goal_pose:=goal_pose', '-r', '/odom:=odom',
                '-p', 'use_sim_time:=false', '-p', 'robot_base_frame:=base_link',
                '-p', 'navigators:=[navigate_to_pose]',
                '-p', 'navigate_to_pose.plugin:=nav2_bt_navigator::NavigateToPoseNavigator',
                '-p', 'error_code_names:=[compute_path_error_code,follow_path_error_code]',
                '-p', f'default_nav_to_pose_bt_xml:={path}',
                # Allow the synthetic FollowPath server to drain a cancellation
                # within A's original 2 s deadline, as in the guarded SIM.
                '-p', 'default_cancel_timeout:=500',
                '-p', 'wait_for_service_timeout:=2500', '--log-level', 'warn'],
                cwd=home, stdin=subprocess.DEVNULL, start_new_session=True)
            life = client.create_client(ChangeState, 'bt_navigator/change_state')
            _transition(client, life, Transition.TRANSITION_CONFIGURE)
            _transition(client, life, Transition.TRANSITION_ACTIVATE)
            probe = ActionClient(client, NavigateToPose, 'navigate_to_pose')
            try:
                if not probe.wait_for_server(timeout_sec=3.):
                    raise RuntimeError('navigator action unavailable')
            finally:
                probe.destroy()
            item = Bench(client, 'navigate_to_pose', received)
            item.check()
            yield item
            item.check()
        finally:
            if proc is not None and proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                try:
                    proc.wait(timeout=4)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait(timeout=3)
            if executor is not None:
                executor.shutdown(timeout_sec=2)
            if thread is not None:
                thread.join(timeout=2)
            if planner is not None:
                if child_server is not None:
                    child_server.destroy()
                if server is not None:
                    server.destroy()
                planner.destroy_node()
            if client is not None:
                client.destroy_node()
            rclpy.try_shutdown()


def _build_probe(directory):
    """Compile the memory-only driver test into this private scratch folder."""
    source = Path(__file__).resolve().parents[2] / 'command_watchdog/continuous/driver_cycle_test.cpp'
    probe = Path(directory) / 'driver_cycle_test'
    subprocess.run(['g++', '-std=c++17', '-Wall', '-Wextra', '-Werror', '-pedantic',
                    str(source), '-o', str(probe)], check=True, timeout=20)
    return probe


def _memory_stop(probe, goal_id, status_gid):
    """Verify the synthetic writer's own clock domain, never a hardware report."""
    import json

    response = subprocess.run([str(probe), '--stop-report', goal_id, status_gid.hex()],
                              capture_output=True, check=True, timeout=1.)
    report = json.loads(response.stdout)
    ack, read, checked = (report[k] for k in ('zero_ack_at', 'last_read_at', 'checked_at'))
    return (report['state'] == 'confirmed' and report['goal_id'] == goal_id
            and report['status_gid'] == status_gid.hex()
            and all(type(n) is int for n in (ack, read, checked))
            and 0 < ack < read <= checked and checked - read < 180_000_000)


def _draft_points(source, draft):
    from experiments.classroom_prep.map.draft_points import IDS, load_draft
    points = load_draft(source, draft)['draft']['candidates']
    if set(points) != set(IDS):
        raise ValueError('five draft points required')
    return {k: tuple(points[k][axis] for axis in ('x_m', 'y_m', 'yaw_rad')) for k in IDS}


def _verify(*, all_targets=False, draft=None, abort=False):
    """No external target data, motor services or ROS speed publishers."""
    from .nav2_transport import Nav2Transport

    child = _Child()

    class SyntheticDriver:
        goal = None
        revoked = False

        def bind(self, goal_id, status_gid):
            if self.goal is not None or status_gid != transport.status_gid:
                return False
            self.status_gid = status_gid
            self.goal = goal_id
            self.revoked = False
            return True

        def revoke(self, goal_id):
            if goal_id == self.goal:
                self.revoked = True

        def release(self, goal_id):
            if (goal_id != self.goal or not self.revoked or not child.done.is_set()
                    or not _memory_stop(probe, goal_id, self.status_gid)):
                return False
            self.goal = None
            self.revoked = False
            return True

    candidates = _draft_points(*draft) if draft else None
    with tempfile.TemporaryDirectory() as scratch, bench(child=child) as b:
        probe = _build_probe(scratch)
        points = {'S1': (.85, 0., 0.), 'HOME': (0., 0., 0.)}
        if all_targets:
            points.update(S2=(0., .65, math.pi / 2), G1=(-.75, 0., math.pi),
                          G2=(0., -.55, -math.pi / 2))
        if candidates:
            points = candidates
        cells = {pose[:2] for pose in points.values()}
        transport = Nav2Transport(b.node, lambda x, y: (x, y) in cells)
        if abort:
            _trip(b, child, transport, SyntheticDriver(), Path(scratch) / 'abort.db',
                  points, 'S1', cancel=False, abort=True)
            return
        targets = [name for name in points if name != 'HOME']
        for target in targets:
            _trip(b, child, transport, SyntheticDriver(), Path(scratch) / f'{target}.db',
                  points, target, cancel=False)
        _trip(b, child, transport, SyntheticDriver(), Path(scratch) / 'cancel.db',
              points, 'S1', cancel=True)
        expected = 2 * len(targets) + 1
        if len(child.seen) != expected:
            raise RuntimeError('distinct child actions required')
        print(f'{expected} distinct BENCH goals, no velocity publisher or physical movement')


def _check_abort(child, transport, goals, statuses):
    """Require the two actual action status streams, not just a failed receipt."""
    from action_msgs.msg import GoalStatus

    upper, lower = transport.goal_id, child.aborted_goal
    if (not child.done.is_set() or child.canceled or not lower or upper == lower
            or goals != {upper} or child.seen != {bytes.fromhex(lower)}
            or transport.poll() != 'aborted'
            or statuses['navigate_to_pose'] != {upper: GoalStatus.STATUS_ABORTED}
            or statuses['follow_path'] != {lower: GoalStatus.STATUS_ABORTED}):
        raise RuntimeError('missing or conflicting abort evidence')


def _trip(b, child, transport, driver, db, points, target, *, cancel, abort=False):
    from http.client import HTTPConnection
    import json
    import rclpy
    from nav_msgs.msg import Odometry
    from .navigation import FieldNavigation, Observation
    from .server import FieldSession, serve

    revision = 'synthetic-bench-only'

    odom_gid = b'o' * 16

    navigation = FieldNavigation(db, revision, points, transport, driver, bench=True)
    current = points['HOME']

    def tick():
        b.check()
        idle = driver.goal is None or (driver.revoked and child.done.is_set())
        odom = Odometry()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_footprint'
        odom.header.stamp = b.node.get_clock().now().to_msg()
        odom.pose.pose.orientation.w = math.cos(current[2] / 2)
        odom.pose.pose.orientation.z = math.sin(current[2] / 2)
        odom.pose.pose.position.x, odom.pose.pose.position.y = current[:2]
        navigation.odometry(odom, odom_gid)
        navigation.step(Observation(
            stamp=time.monotonic(), revision=revision, pose=current, voltage=12.,
            raw_near_hits=0, hw_ready=True, clearance=True, localized=True,
            navigation_ready=transport.available(), continuous_ready=True,
            brake_verified=True, comm_loss_verified=True, supervised=True,
            logistics_idle=True, stopped=idle, no_active_goal=idle,
            no_pending_dispatch=idle, goal_id=driver.goal, clock_ok=True, odom_gid=odom_gid))

    def http(method, path, body=None, *, expected=200, authenticated=True):
        conn = HTTPConnection('127.0.0.1', port, timeout=2.)
        try:
            headers = {'Authorization': 'Bearer ' + token} if authenticated else {}
            if body is not None:
                headers['Content-Type'] = 'application/json'
            conn.request(method, '/v1/navigation/' + path,
                         None if body is None else json.dumps(body), headers)
            response = conn.getresponse()
            payload = json.loads(response.read())
            if response.status != expected:
                raise RuntimeError(f'bench {path}: {response.status}, {payload}')
            return payload
        finally:
            conn.close()

    subscriptions = []
    statuses = {}

    def watch(action):
        from action_msgs.msg import GoalStatusArray
        from rclpy.qos import qos_profile_action_status_default

        observed = statuses[action] = {}

        def record(msg):
            for entry in msg.status_list:
                uid = bytes(entry.goal_info.goal_id.uuid).hex()
                observed[uid] = entry.status

        subscriptions.append(b.node.create_subscription(
            GoalStatusArray, action + '/_action/status', record, qos_profile_action_status_default))

    try:
        if abort:
            watch('navigate_to_pose')
            watch('follow_path')
        with serve(FieldSession(), navigation=navigation) as (port, token):
            limit = time.monotonic() + 5
            while not transport.available():
                if time.monotonic() >= limit:
                    raise RuntimeError('bench action endpoint unavailable')
                rclpy.spin_once(b.node, timeout_sec=.02)
            http('GET', 'context', expected=401, authenticated=False)
            goals = set()
            legs = (target,) if cancel or abort else (target, 'HOME')
            for count, name in enumerate(legs, len(b.received) + 1):
                child.reset(wait_for_cancel=cancel, abort=abort)
                requested = False
                command = 'bench-' + name
                body = dict(command_id=command, waypoint_id=name, map_revision=revision)
                tick()
                context = http('GET', 'context')
                choices = {'HOME'} if name == 'HOME' else set(points) - {'HOME'}
                if context['mode'] != 'BENCH' or set(context['waypoints']) != choices:
                    raise RuntimeError('unexpected mode or destination choices')
                http('POST', 'commands', body, expected=409)
                tick()
                navigation.grant(command, name)
                receipt = http('POST', 'commands', body)
                if (receipt['state'] != 'ACCEPTED' or receipt['goal_uuid'] in goals or
                        http('POST', 'commands', body) != receipt):
                    raise RuntimeError('invalid bench reservation')
                goals.add(receipt['goal_uuid'])
                limit = time.monotonic() + 5
                while time.monotonic() < limit:
                    rclpy.spin_once(b.node, timeout_sec=.01)
                    if driver.revoked and not (cancel or abort):
                        if len(b.received) != count:
                            raise RuntimeError('no matching planner request after stop')
                        pose = b.received[-1].pose
                        x, y, yaw = points[name]
                        q = pose.orientation
                        # Nav2 may normalize the quaternion by a few ULPs.
                        expected = (0., 0., math.sin(yaw / 2), math.cos(yaw / 2))
                        # q and -q represent the same orientation.
                        actual = (q.x, q.y, q.z, q.w)
                        error = min(math.dist(actual, expected),
                                    math.dist(actual, tuple(-v for v in expected)))
                        if ((pose.position.x, pose.position.y, pose.position.z) != (x, y, 0.)
                                or not error <= 1e-12):
                            raise RuntimeError('received pose mismatch')
                        # Fresh synthetic stop sample only after the captured request
                        # and revocation. No position or actuation data leaves the bench.
                        current = points[name]
                    tick()
                    state = http('GET', 'commands/' + command)['state']
                    if cancel and not requested and state == 'NAVIGATING' and child.started.is_set():
                        url = 'commands/' + command + '/cancel'
                        ack = http('POST', url)
                        if (ack['state'] != 'CANCELING' or not driver.revoked
                                or http('POST', url) != ack):
                            raise RuntimeError('cancel did not latch exactly once')
                        requested = True
                    if abort and state == 'FAILED':
                        _check_abort(child, transport, goals, statuses)
                        failed = http('GET', 'commands/' + command)
                        context = http('GET', 'context')
                        if (context['ready'] or context['waypoints']
                                or failed['goal_uuid'] != receipt['goal_uuid']
                                or http('POST', 'commands', body) != failed):
                            raise RuntimeError('abort was not retained')
                        http('POST', 'commands', dict(body, command_id='bench-next'), expected=409)
                        break
                    if not abort and state == ('CANCELED' if cancel else 'ARRIVED'):
                        if cancel and not (requested and child.canceled and child.done.is_set()):
                            raise RuntimeError('child cancellation not confirmed')
                        break
                    if state not in ('ACCEPTED', 'NAVIGATING', 'CANCELING'):
                        raise RuntimeError(f'unexpected state {state} {transport.reason}')
                else:
                    raise RuntimeError('receipt timeout')
                if (driver.goal is not None or transport.goal_id != receipt['goal_uuid'] or
                        len(b.received) != count):
                    raise RuntimeError('goal binding or stop proof missing')
                print(f'BENCH {name}: HTTP reservation, real Jazzy NavigateToPose, '
                      f'FollowPath ended, synthetic wheel and odom stop, {state}')
            b.check()
    finally:
        for sub in subscriptions:
            b.node.destroy_subscription(sub)
        navigation.close()
    if abort:
        navigation = FieldNavigation(db, revision, points, transport, driver, bench=True)
        try:
            tick()  # Fresh idle evidence cannot erase the failed reservation.
            if (navigation.get(command) != failed or navigation.context()['ready']
                    or len(b.received) != count):
                raise RuntimeError('aborted reservation lost on restart')
            print('BENCH abort: distinct FollowPath and NavigateToPose UUIDs both ABORTED, '
                  'FAILED retained on restart, no retry or HOME dispatch')
        finally:
            navigation.close()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    options = parser.add_mutually_exclusive_group()
    options.add_argument('--all-targets', action='store_true',
                        help='Check separate synthetic S1, S2, G1 and G2 round trips.')
    options.add_argument('--draft', nargs=2, type=Path, metavar=('MAP_YAML', 'DRAFT_JSON'),
                         help='Use five map-bound candidates on the isolated synthetic bench only.')
    options.add_argument('--abort', action='store_true',
                         help='Abort one synthetic S1 FollowPath and verify both goals and the ledger.')
    args = parser.parse_args()
    _verify(all_targets=args.all_targets, draft=args.draft, abort=args.abort)
