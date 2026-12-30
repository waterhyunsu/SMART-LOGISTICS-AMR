"""Stationary Jazzy peer check only. No goals, synthetic pose or activation."""
import argparse
from collections import deque
from contextlib import contextmanager, ExitStack, nullcontext
from ipaddress import IPv4Address, IPv4Network
from math import isfinite
import os
from pathlib import Path
import signal
import subprocess
from tempfile import TemporaryDirectory
import time


CMD = '/cmd_vel'
STATUS = '/navigate_to_pose/_action/status'
NAV = {CMD: ('collision_monitor', 'geometry_msgs/msg/TwistStamped'),
       STATUS: ('bt_navigator', 'action_msgs/msg/GoalStatusArray')}
SENSORS = {'/scan': (None, 'sensor_msgs/msg/LaserScan'),
           '/odom': ('moveit_field_odom', 'nav_msgs/msg/Odometry')}
FIELD_SENSORS = {'/scan': ('ld08_driver', SENSORS['/scan'][1]),
                 '/moveit/imu_corrected': ('moveit_imu_corrector', 'sensor_msgs/msg/Imu')}
FIELD_RELAY_SENSORS = {
    '/scan': ('moveit_post_scan', SENSORS['/scan'][1]),
    '/moveit/scan_raw': FIELD_SENSORS['/scan'],
    '/moveit/visibility_scan': ('moveit_post_scan', SENSORS['/scan'][1]),
    '/moveit/imu_corrected': FIELD_SENSORS['/moveit/imu_corrected'],
}
NODES = ('collision_monitor', 'bt_navigator')
REPLAY_SENSORS = {'/scan': ('moveit_replay_odom', SENSORS['/scan'][1]),
                  '/odom': ('moveit_replay_odom', SENSORS['/odom'][1])}


def check_env(env):
    addr = IPv4Address(env.get('ROS_STATIC_PEERS', ''))
    domain = env.get('ROS_DOMAIN_ID', '')
    if (not any(addr in IPv4Network(s) for s in ('10.0.0.0/8', '172.16.0.0/12', '192.168.0.0/16'))
            or env.get('ROS_DISTRO') != 'jazzy'
            or env.get('RMW_IMPLEMENTATION') != 'rmw_fastrtps_cpp'
            or env.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST'
            or env.get('SKIP_DEFAULT_XML') != '1'
            or not (domain.isascii() and domain.isdecimal() and len(domain) <= 3
                    and 0 < int(domain) <= 232)
            or any(k in env for k in ('ROS_NAMESPACE', 'ROS_LOCALHOST_ONLY',
                                      'ROS_DISCOVERY_SERVER', 'FASTRTPS_DEFAULT_PROFILES_FILE',
                                      'FASTDDS_DEFAULT_PROFILES_FILE', 'FASTDDS_ENVIRONMENT_FILE'))):
        raise ValueError('expected a nondefault, dedicated Jazzy domain with one static peer')


def pins(node, expected, *, wait=False):
    result = []
    for topic, (owner, kind) in expected.items():
        pubs = node.get_publishers_info_by_topic(topic)
        if not pubs and wait:
            continue
        if len(pubs) != 1:
            raise ValueError(f'{topic}: expected one publisher')
        p = pubs[0]
        # The DDS endpoint can precede the ROS participant metadata at
        # startup and outlast it at shutdown. Never attribute such samples.
        gid = bytes(p.endpoint_gid)
        if (wait and any(expected is group for group in
                         (NAV, SENSORS, REPLAY_SENSORS, FIELD_SENSORS, FIELD_RELAY_SENSORS))
                and p.node_name == '_NODE_NAME_UNKNOWN_' and p.topic_type == kind
                and len(gid) == 16 and any(gid)):
            continue
        if (p.topic_type != kind or p.node_namespace != '/'
                or (owner and owner != p.node_name)
                or len(gid) != 16 or not any(gid) or gid in result):
            raise ValueError(f'{topic}: unexpected source {p.node_name!r} '
                             f'{p.node_namespace!r} {p.topic_type!r}, GID size {len(gid)}')
        result.append(gid)
    if len(result) == len(expected):
        return tuple(g.hex() for g in result)


def peer_arguments(node, peers, *, onboard=False):
    """Bind known endpoints. A missing static peer never selects onboard mode."""
    if type(onboard) is not bool or (onboard and peers is None):
        raise ValueError('missing onboard Nav2 writers')
    if peers is None:
        if 'ROS_STATIC_PEERS' in os.environ:
            raise ValueError('missing peer pins')
        return ['--supervised']
    if onboard:
        from .onboard_nav import check_env as check_local
        check_local(os.environ)
    else:
        check_env(os.environ)
    if (type(peers) is not tuple or len(peers) != 2
            or not all(type(g) is bytes and len(g) == 16 and any(g) for g in peers)
            or peers[0] == peers[1]):
        raise ValueError('expected two independently supplied peer GIDs')
    expected = tuple(g.hex() for g in peers)
    if pins(node, NAV) != expected:
        raise ValueError('unexpected peer route')
    return ['--supervised-onboard-f75' if onboard else '--supervised-peer', *expected]


def lifecycle(node, name, configure=False, *, localization=False):
    import rclpy
    from lifecycle_msgs.msg import State, Transition
    from lifecycle_msgs.srv import ChangeState, GetState

    def call(topic, kind, req):
        cli = node.create_client(kind, f'/{name}/{topic}')
        try:
            if not cli.wait_for_service(timeout_sec=6.):
                raise RuntimeError(f'{name}: service missing')
            deadline = time.monotonic() + 2.
            owners = node.get_node_names_and_namespaces().count((name, '/'))
            while owners == 0 and time.monotonic() < deadline:
                time.sleep(.02)
                owners = node.get_node_names_and_namespaces().count((name, '/'))
            if owners != 1:
                raise RuntimeError(f'{name}: expected one lifecycle owner, found {owners}')
            future = cli.call_async(req)
            rclpy.spin_until_future_complete(node, future, timeout_sec=8.)
            if not future.done():
                raise TimeoutError(f'{name}: lifecycle timeout')
            return future.result()
        finally:
            node.destroy_client(cli)

    if localization and name not in ('map_server', 'amcl'):
        raise ValueError('only localization nodes may activate')
    if configure:
        req = ChangeState.Request()
        req.transition.id = Transition.TRANSITION_CONFIGURE
        if not call('change_state', ChangeState, req).success:
            raise RuntimeError(f'{name}: configure failed')
        if localization:
            req = ChangeState.Request()
            req.transition.id = Transition.TRANSITION_ACTIVATE
            if not call('change_state', ChangeState, req).success:
                raise RuntimeError(f'{name}: activation failed')
    state = call('get_state', GetState, GetState.Request()).current_state
    if state.id != (State.PRIMARY_STATE_ACTIVE if localization else State.PRIMARY_STATE_INACTIVE):
        raise RuntimeError(f'{name}: unexpected lifecycle state {state.label}')


@contextmanager
def inactive(node, config, *, model=False, localization=False):
    from ament_index_python.packages import get_package_prefix
    children = []
    try:
        if model:
            pkg = 'robot_state_publisher'
            exe = Path(get_package_prefix(pkg)) / 'lib' / pkg / pkg
            # Only fixed transforms are required. Do not add an off-board
            # wheel state subscriber to the time-critical IMU pairing path.
            children.append(subprocess.Popen(
                [str(exe), '--ros-args', '--params-file', str(config),
                 '-r', 'joint_states:=~/unused_joints', '--log-level', 'warn'],
                stdin=subprocess.DEVNULL))
        for name in NODES + (('map_server', 'amcl') if localization else ()):
            pkg = 'nav2_' + name
            exe = Path(get_package_prefix(pkg)) / 'lib' / pkg / name
            args = [str(exe), '--ros-args', '--params-file', str(config), '--log-level', 'warn']
            if name in NODES:
                args.extend(['-r', '__node:=' + name])
            children.append(subprocess.Popen(args, stdin=subprocess.DEVNULL))
            if name in NODES:
                lifecycle(node, name, configure=True)
            else:
                lifecycle(node, name, configure=True, localization=True)
        yield children
    finally:
        for p in children:
            if p.poll() is None:
                p.send_signal(signal.SIGINT)
        for p in children:
            try:
                p.wait(timeout=5)
            except subprocess.TimeoutExpired:
                p.kill()
                p.wait()
        if any(p.returncode for p in children):
            raise RuntimeError(f'Nav2 shutdown failed: {[p.returncode for p in children]}')


class Timing:
    """Raw source age on this host. Includes clock skew and callback scheduling."""

    def __init__(self):
        self.last = 0
        self.max_gap = 0
        self.count = self.invalid = self.regressions = self.future = self.expired = 0
        self.minimum = self.maximum = None
        self.breakdown_count = 0
        self.slowest = self.earliest = None

    def _stages(self, stamp, now, info):
        # Same-host durations bracket the cross-host interval. That middle
        # number includes clock skew, and may be negative. Never use the
        # breakdown to adjust the header stamp or change time_ready.
        if not isinstance(info, dict):
            return
        source = info.get('source_timestamp')
        receive = info.get('received_timestamp')
        if not all(type(t) is int and 0 < t < 2**63 for t in (source, receive)):
            return
        self.breakdown_count += 1
        row = dict(sample=self.count, age_ms=(now-stamp)/1e6,
                   header_to_publish_ms=(source-stamp)/1e6,
                   publish_to_receive_ms=(receive-source)/1e6,
                   receive_to_callback_ms=(now-receive)/1e6)
        if self.slowest is None or row['age_ms'] > self.slowest['age_ms']:
            self.slowest = row
        if self.earliest is None or row['age_ms'] < self.earliest['age_ms']:
            self.earliest = row

    def add(self, stamp, now, info=None):
        self.count += 1
        if stamp <= 0:
            self.invalid += 1
            return
        self._stages(stamp, now, info)
        self.regressions += stamp <= self.last
        if self.last:
            self.max_gap = max(self.max_gap, stamp - self.last)
        self.last = max(stamp, self.last)
        age = now - stamp
        self.future += age < 0
        self.expired += age >= 180_000_000
        self.minimum = age if self.minimum is None else min(self.minimum, age)
        self.maximum = age if self.maximum is None else max(self.maximum, age)

    def report(self):
        result = dict(count=self.count, invalid=self.invalid, out_of_order=self.regressions,
                    min_ms=None if self.minimum is None else round(self.minimum/1e6, 4),
                    max_ms=None if self.maximum is None else round(self.maximum/1e6, 4),
                    future=self.future, age_ge_180ms=self.expired,
                    max_source_gap_ms=self.max_gap/1e6,
                    time_ready=self.count >= 2 and self.max_gap < 180_000_000 and not any((
                        self.invalid, self.regressions, self.future, self.expired)))
        if self.breakdown_count:
            result['stages'] = dict(count=self.breakdown_count, slowest=self.slowest,
                                    earliest=self.earliest)
        return result


def matches_odom_tf(odom, tf, *, lookup=False):
    """The same corrected wheel sample must back the odometry and the transform."""
    if (odom.header.frame_id != 'odom' or tf.header.frame_id != 'odom'
            or odom.child_frame_id != 'base_footprint' or tf.child_frame_id != 'base_footprint'
            or odom.header.stamp != tf.header.stamp):
        return False
    p, q = odom.pose.pose.position, odom.pose.pose.orientation
    t, r = tf.transform.translation, tf.transform.rotation
    values = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
    received = (t.x, t.y, t.z, r.x, r.y, r.z, r.w)
    if not all(isfinite(x) for x in values) or abs(sum(v*v for v in values[3:])-1) >= 1e-6:
        return False
    # The direct ROS messages must match exactly. BufferCore rebuilds the
    # quaternion via a rotation matrix, changing its least significant bits.
    return (values == received if not lookup else
            all(abs(a-b) <= 1e-12 for a, b in zip(values, received)))


def observe(node, children, seconds, *, model=False, capture=None, trace=None):
    import rclpy
    from action_msgs.msg import GoalStatusArray
    from geometry_msgs.msg import TwistStamped
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data, qos_profile_action_status_default
    from sensor_msgs.msg import LaserScan
    from tf2_msgs.msg import TFMessage
    from tf2_ros import Buffer, TransformException, TransformListener

    def unexpected(msg):
        if not isinstance(msg, GoalStatusArray) or msg.status_list:
            raise RuntimeError('unexpected velocity or action during stationary inspection')

    timing = {key: Timing() for key in SENSORS}
    expected = REPLAY_SENSORS if capture is not None and capture.replay else SENSORS
    recent = deque(maxlen=60)
    raw = deque(maxlen=180)
    visible = None

    def transforms(batch):
        for transform in batch.transforms:
            if transform.child_frame_id == 'base_footprint':
                raw.append(transform)

    if trace is not None:
        from .pair_timing import sensor_row

    def sample(topic, msg, info):
        now = time.time_ns()
        if trace is not None:
            mono = time.monotonic_ns()
        if not visible or pins(node, expected, wait=True) != visible:
            return
        ts = msg.header.stamp
        stamp = ts.sec * 10**9 + ts.nanosec if 0 <= ts.nanosec < 10**9 else 0
        timing[topic].add(stamp, now, info)
        if trace is not None:
            trace['rows'].append(sensor_row(topic, stamp, now, mono, info))
        if capture is not None and topic == '/scan' and stamp > 0:
            capture.scan(msg, stamp, received_ns=now)
        if topic == '/odom' and stamp > 0:
            recent.append(msg)
            if capture is not None:
                capture.odom(msg, stamp)

    node.create_subscription(TwistStamped, CMD, unexpected, 5)
    node.create_subscription(GoalStatusArray, STATUS, unexpected, qos_profile_action_status_default)
    node.create_subscription(LaserScan, '/scan', lambda m, info: sample('/scan', m, info),
                             qos_profile_sensor_data)
    node.create_subscription(Odometry, '/odom', lambda m, info: sample('/odom', m, info),
                             qos_profile_sensor_data)
    node.create_subscription(TFMessage, '/tf', transforms, 100)
    tf = Buffer()
    listener = TransformListener(tf, node, spin_thread=False)
    if capture is not None:
        capture.attach(node, tf)
    nav = sensors = None
    ready_by = time.monotonic() + 6
    until = ready_by
    while time.monotonic() < until:
        rclpy.spin_once(node, timeout_sec=.05)
        if any(p.poll() is not None for p in children) or not rclpy.ok():
            raise RuntimeError('lost inactive Nav2 process')
        if node.count_publishers('/clock') or 'docking_server' in node.get_node_names():
            raise RuntimeError('unexpected clock or docking node')
        owners = pins(node, NAV, wait=not nav)
        if not owners:
            continue
        if not nav:
            nav = owners
            until = time.monotonic() + seconds
            print('PEER_READY inactive', flush=True)
            print('PEER_PINS', *nav, flush=True)
        if nav != owners:
            raise RuntimeError('Nav2 publisher changed')
        visible = current = pins(node, expected, wait=True)
        if current and sensors is None:
            sensors = current
            print('SENSOR_PINS', *sensors, flush=True)
        if current and current != sensors:
            raise RuntimeError('sensor publisher changed')
    if not nav:
        raise RuntimeError('Nav2 endpoints missing')
    for name in NODES:
        lifecycle(node, name)
    if capture is not None and capture.localizing:
        for name in ('map_server', 'amcl'):
            lifecycle(node, name, localization=True)
    listener.unregister()
    counts = {key: trace.count for key, trace in timing.items()}
    for topic, trace in timing.items():
        print('PEER_TIMING', topic, trace.report(), flush=True)
    raw_ready = all(t.report()['time_ready'] for t in timing.values())
    print('PEER_RAW_TIME_READY', raw_ready, flush=True)
    if not sensors or min(counts.values()) < 2:
        raise RuntimeError(f'insufficient paired-host traffic: {counts}')
    matched = rebuilt = 0
    for msg in recent:
        same_time = [item for item in raw if item.header.stamp == msg.header.stamp]
        if len(same_time) != 1 or not matches_odom_tf(msg, same_time[0]):
            raise RuntimeError('missing, ambiguous or inconsistent raw odometry transform')
        try:
            stamp = rclpy.time.Time.from_msg(msg.header.stamp)
            sample_tf = tf.lookup_transform('odom', 'base_footprint', stamp)
        except TransformException:
            continue
        if not matches_odom_tf(msg, sample_tf, lookup=True):
            raise RuntimeError('odometry transform does not match measurement')
        rebuilt += not matches_odom_tf(msg, sample_tf)
        matched += 1
    scan_link = tf.can_transform('base_footprint', 'base_scan', rclpy.time.Time())
    print('ODOM_TF_MATCH', matched, 'of', len(recent), 'lookup_roundoff=', rebuilt, 'base_to_scan=',
          scan_link, 'nominal_waffle_pi=', model, flush=True)
    if matched < 2 or matched != len(recent):
        raise RuntimeError('incomplete odometry transform chain')
    if model and (not scan_link or not tf.can_transform(
            'odom', 'base_scan', rclpy.time.Time.from_msg(recent[-1].header.stamp))):
        raise RuntimeError('nominal lidar chain unavailable')
    print('SENSOR_PINS', *sensors, flush=True)
    print('PEER_COUNTS', counts, 'map_to_base=', tf.can_transform(
        'map', 'base_footprint', rclpy.time.Time()), 'authorized=false', flush=True)
    ready = raw_ready
    if capture is not None:
        result = capture.finish(sensors, timing)
        if capture.localizing:
            ready = raw_ready and result is True
    print('PEER_TIME_READY', ready, flush=True)


def model_parameters():
    """Use only the installed Waffle Pi description, never a guessed field pose."""
    from ament_index_python.packages import get_package_share_directory
    import xacro
    path = Path(get_package_share_directory('turtlebot3_description')) / 'urdf'
    robot = xacro.process_file(str(path / 'turtlebot3_waffle_pi.urdf'))
    root = robot.documentElement
    if root.getAttribute('name') != 'turtlebot3_waffle_pi':
        raise ValueError('expected Waffle Pi')
    links = {link.getAttribute('name') for link in root.getElementsByTagName('link')}
    if not {'base_footprint', 'base_link', 'base_scan'} <= links or 'map' in links or 'odom' in links:
        raise ValueError('unexpected robot frames')
    return {'ros__parameters': {'robot_description': robot.toxml(), 'use_sim_time': False}}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=int, default=60, choices=range(5, 181), metavar='5..180')
    parser.add_argument('--waffle-pi-model', action='store_true',
                        help='check nominal factory transforms, not measured sensor geometry')
    parser.add_argument('--capture', type=Path, help='new private directory outside the checkout')
    parser.add_argument('--localize', nargs=2, type=Path, metavar=('MAP_YAML', 'PRIOR_CAPTURE'),
                        help='stationary map server and AMCL only, requires model and new capture')
    parser.add_argument('--offline-replay', action='store_true',
                        help='isolated PC, replay publisher only, never a field result')
    parser.add_argument('--align-parked', action='store_true',
                        help='align static AMCL to cell centres on a private map copy')
    parser.add_argument('--f75-refresh', action='store_true',
                        help='request 50 ms no-motion updates after the first aligned pose')
    parser.add_argument('--replay-cell-centres', action='store_true',
                        help='Jazzy 1.3.14: compare AMCL cell centres on a private replay topic')
    parser.add_argument('--replay-model', choices=['beam', 'likelihood_field_prob',
                                                  'likelihood_field_prob_default_beams'],
                        help='offline AMCL only. The default_beams variant keeps Jazzy max_beams')
    parser.add_argument('--timing-file', type=Path, metavar='NEW_ABSOLUTE_FILE',
                        help='PC timing trace in an existing private directory (0700)')
    args = parser.parse_args()
    if args.f75_refresh and not args.align_parked:
        parser.error('--f75-refresh requires --align-parked and --localize')
    if args.align_parked and (not args.localize or args.replay_cell_centres or args.replay_model):
        parser.error('parked alignment requires localization without replay overrides')
    if (args.replay_cell_centres or args.replay_model) and not args.offline_replay:
        parser.error('map and sensor-model comparisons require offline replay')
    if args.offline_replay:
        if args.timing_file is not None:
            parser.error('live paired timing is unavailable in offline replay')
        from .replay_parked import check_env as replay_env
        replay_env(os.environ)
        if not args.localize:
            parser.error('replay requires stationary localization')
        print('OFFLINE_REPLAY real_evidence=false', flush=True)
    else:
        if 'MOVEIT_OFFLINE_REPLAY' in os.environ:
            parser.error('unexpected replay environment')
        check_env(os.environ)
    capture = None
    if args.localize and not (args.capture and args.waffle_pi_model):
        parser.error('localization requires --capture and --waffle-pi-model')
    if args.capture:
        from .stationary_amcl import Capture, Localization
        capture = (Localization(args.capture, *args.localize) if args.localize
                   else Capture(args.capture))
        capture.replay = args.offline_replay
        if args.offline_replay:
            capture.centered = args.replay_cell_centres
            capture.replay_model = args.replay_model
        if args.align_parked:
            capture.align_parked()
    import rclpy
    import yaml
    from ament_index_python.packages import get_package_share_directory
    from amr_navigation.real_params import build, OVERRIDES

    base = Path(get_package_share_directory('nav2_bringup'))/'params/nav2_params.yaml'
    merged = build(yaml.safe_load(base.read_text()), yaml.safe_load(OVERRIDES.read_text()))
    trace_context = nullcontext()
    if args.timing_file is not None:
        from .pair_timing import capture_trace
        trace_context = capture_trace(args.timing_file, 'sensors')
    with trace_context as trace, TemporaryDirectory() as tmp:
        config = Path(tmp)/'stationary.yaml'
        params = {k: merged[k] for k in NODES}
        if args.waffle_pi_model:
            params['robot_state_publisher'] = model_parameters()
        if args.localize:
            params.update(capture.params(yaml.safe_load(base.read_text())['amcl'],
                                         f75_refresh=args.f75_refresh))
        config.write_text(yaml.safe_dump(params))
        rclpy.init(args=[])
        node = rclpy.create_node('moveit_stationary_peer', start_parameter_services=False)
        try:
            time.sleep(1.)
            if node.get_node_names() != [node.get_name()]:
                raise RuntimeError('start on the PC first in an empty peer domain')
            with inactive(node, config, model=args.waffle_pi_model,
                          localization=bool(args.localize)) as children, ExitStack() as refresh:
                if args.f75_refresh:
                    capture.refresh_stack = refresh
                observe(node, children, args.seconds, model=args.waffle_pi_model,
                        capture=capture, trace=trace)
        finally:
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
