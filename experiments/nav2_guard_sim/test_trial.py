from math import nan, pi
from types import SimpleNamespace
from uuid import uuid4

import pytest

from .isolation import require_isolation
from .session import World
from .trial import ACTION, INPUT, OUTPUT, PATH_STATUS, STAMPED, TRACK, Paths, endpoints


@pytest.fixture
def simulation(monkeypatch):
    for name in ('ROS_STATIC_PEERS', 'ROS_DISCOVERY_SERVER', 'ROS_LOCALHOST_ONLY',
                 'FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE', 'GZ_RELAY'):
        monkeypatch.delenv(name, raising=False)
    for key, value in dict(ROS_DOMAIN_ID='76', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
                           RMW_IMPLEMENTATION='rmw_fastrtps_cpp', SKIP_DEFAULT_XML='1',
                           GZ_IP='127.0.0.1', GZ_PARTITION='guard_sim_' + uuid4().hex).items():
        monkeypatch.setenv(key, value)
    require_isolation()


@pytest.mark.parametrize('key,value', [
    ('ROS_DOMAIN_ID', '3'), ('ROS_DOMAIN_ID', ''), ('GZ_IP', '0.0.0.0'),
    ('ROS_STATIC_PEERS', 'peer'), ('GZ_RELAY', 'peer'), ('ROS_DISCOVERY_SERVER', 'peer'),
    ('SKIP_DEFAULT_XML', '0'), ('ROS_AUTOMATIC_DISCOVERY_RANGE', 'SUBNET'),
    ('GZ_PARTITION', 'guard_sim_default'), ('GZ_PARTITION', uuid4().hex),
])
def test_unsafe_environment_rejected(simulation, monkeypatch, key, value):
    monkeypatch.setenv(key, value)
    with pytest.raises(ValueError):
        require_isolation()


def endpoint(name, kind=STAMPED):
    return SimpleNamespace(node_name=name, topic_type=kind, endpoint_gid=uuid4().bytes)


class Graph:
    def __init__(self):
        self.publishers = {topic: [endpoint('guard_bridge')] for topic in
                           ('/imu', '/odom', '/scan', '/clock')}
        self.publishers.update({
            TRACK: [endpoint('guard_bridge', 'nav_msgs/msg/Odometry')],
            PATH_STATUS: [endpoint('controller_server')],
            OUTPUT: [endpoint('guard_trial', 'geometry_msgs/msg/Twist')],
            ACTION+'status': [endpoint('bt_navigator')],
            ACTION+'feedback': [endpoint('bt_navigator')],
            '/cmd_vel_nav': [endpoint(n) for n in ('behavior_server', 'controller_server', 'docking_server')],
            '/cmd_vel_smoothed': [endpoint('velocity_smoother')],
            INPUT: [endpoint('collision_monitor')],
        })
        self.subscribers = {
            '/cmd_vel_nav': [endpoint('velocity_smoother')],
            '/cmd_vel_smoothed': [endpoint('collision_monitor')],
            INPUT: [endpoint('guard_trial')],
            OUTPUT: [endpoint('guard_bridge', 'geometry_msgs/msg/Twist')],
        }
        self.services = 1

    def get_publishers_info_by_topic(self, name):
        return self.publishers.get(name, [])

    def get_subscriptions_info_by_topic(self, name):
        return self.subscribers.get(name, [])

    def count_services(self, name):
        return self.services

    def get_node_names(self):
        return ['controller_server', 'behavior_server', 'docking_server']

    def count_publishers(self, name):
        return len(self.get_publishers_info_by_topic(name))

    def count_subscribers(self, name):
        return len(self.get_subscriptions_info_by_topic(name))


def test_no_alternative_driver_or_ambiguous_action():
    g = Graph()
    assert endpoints(g)
    g.services = 2
    assert endpoints(g) is None
    g.services = 1
    g.publishers['/cmd_vel_nav'].append(endpoint('behavior_server'))
    assert endpoints(g)
    g.publishers['/cmd_vel_nav'].append(endpoint('controller_server'))
    assert endpoints(g) is None
    g.publishers['/cmd_vel_nav'].pop()
    g.publishers[TRACK][0].endpoint_gid = bytes(16)
    assert endpoints(g) is None
    g = Graph()
    for table, topic in ((g.publishers, '/cmd_vel'), (g.subscribers, '/cmd_vel'),
                         (g.publishers, TRACK), (g.publishers, ACTION+'feedback'),
                         (g.subscribers, OUTPUT), (g.publishers, INPUT)):
        table.setdefault(topic, []).append(endpoint('other'))
        assert endpoints(g) is None
        table[topic].pop()


def test_stamped_chain_and_identities():
    g = Graph()
    original = endpoints(g)
    g.publishers[INPUT] = [endpoint('collision_monitor')]
    assert endpoints(g) != original
    for topic in ('/cmd_vel_nav', '/cmd_vel_smoothed', INPUT):
        item = g.publishers[topic][0]
        item.topic_type = 'geometry_msgs/msg/Twist'
        assert endpoints(g) is None
        item.topic_type = STAMPED


def test_real_movement_before_loss_and_fresh_stopped_evidence():
    w = World()
    for i in range(1, 10):
        w.record(i, i, 0., 0., 0., 0.)
    assert not w.moved(1, 9)
    assert not w.settled(5, 9, 9)
    assert not w.settled(1, 10, 9)
    assert not w.settled(1, 9, 10)
    assert w.settled(1, 9, 9)
    w.record(10, 10, 0., .03, .10, 0.)
    assert w.moved(1, 10)
    assert not w.settled(1, 10, 10)
    with pytest.raises(ValueError):
        w.record(11, 10, 0., .05, .10, 0.)
    with pytest.raises(ValueError):
        w.record(11, 11, nan, .05, .10, 0.)


def test_cannot_substitute_previous_cancel_for_current_goal_or_lose_active_id():
    paths = Paths()
    paths.states = {b'previous': 5, b'current': 2}
    ids = paths.active()
    assert ids == {b'current'}
    paths.record(SimpleNamespace(status_list=[]))
    assert not paths.finished(5, ids)
    paths.states[b'current'] = 6
    assert not paths.finished(5, ids)
    paths.states[b'current'] = 5
    assert paths.finished(5, ids)
    paths.states[b'new'] = 1
    assert not paths.finished(5, ids)


def path_state(goal, status):
    entry = SimpleNamespace(goal_info=SimpleNamespace(goal_id=SimpleNamespace(uuid=goal)),
                            status=status)
    return SimpleNamespace(status_list=[entry])


def test_return_requires_its_own_follow_path_success():
    paths = Paths()
    paths.record(path_state(b'out', 4))
    paths.begin_leg()
    paths.record(path_state(b'out', 4))  # DDS history can repeat this on HOME.
    paths.record(path_state(b'new', 6))
    assert not paths.finished(4, set())
    paths.record(path_state(b'last', 2))
    with pytest.raises(RuntimeError):
        paths.begin_leg()
    paths.record(path_state(b'last', 4))
    assert paths.finished(4, set())
    assert paths.current_states() == [4, 6]


def test_previous_terminal_cannot_restart_during_return():
    paths = Paths()
    paths.record(path_state(b'out', 4))
    paths.begin_leg()
    with pytest.raises(RuntimeError):
        paths.record(path_state(b'out', 2))


def test_interrupted_leg_cannot_start_a_return():
    from .trial import verify
    with pytest.raises(ValueError, match='return leg'):
        verify(None, None, interrupt=True, round_trip=True)


def test_round_trip_uses_world_pose_and_wrapped_heading_at_both_stops():
    from .trial import arrival_error

    assert arrival_error((.08, 0.), .10, (0., 0.), 0., True) == (.08, .10)
    _, yaw = arrival_error((0., 0.), -pi + .02, (0., 0.), pi - .02, True)
    assert yaw == pytest.approx(.04)
    for x, theta in [(.08001, 0.), (0., .10001), (nan, 0.), (0., nan)]:
        with pytest.raises(RuntimeError):
            arrival_error((x, 0.), theta, (0., 0.), 0., True)
    assert arrival_error((.2, 0.), 0., (0., 0.), 0., False) == (.2, 0.)


def test_cancel_timeout_evidence_distinguishes_preemption_and_incomplete_goals():
    paths = Paths()
    paths.states = {b'old': 4}
    paths.begin_leg()
    paths.states.update({b'replaced': 6, b'active': 2, b'cancel': 5})
    required = {b'active', b'cancel'}
    assert paths.outcome(required) == {
        'follow_path_states': [2, 5, 6], 'required_states': [2, 5], 'active_count': 1}
    paths.states[b'active'] = 6
    assert paths.outcome(required)['required_states'] == [5, 6]
    assert not paths.finished(5, required)


@pytest.mark.parametrize('terminal,changed', [(6, 5), (5, 4), (4, 2)])
def test_same_leg_terminal_status_cannot_be_rewritten(terminal, changed):
    paths = Paths()
    paths.record(path_state(b'goal', terminal))
    paths.record(path_state(b'goal', terminal))
    with pytest.raises(RuntimeError, match='terminal FollowPath status changed'):
        paths.record(path_state(b'goal', changed))
    assert paths.states[b'goal'] == terminal


def test_mixed_cancellation_is_not_a_missing_response():
    paths = Paths()
    paths.record(path_state(b'first', 5))
    required = {b'first', b'second'}
    assert paths.mismatch(5, required) == 'required_goal_missing'
    paths.record(path_state(b'second', 2))
    assert paths.mismatch(5, required) == 'still_active'
    paths.record(path_state(b'second', 6))
    assert paths.mismatch(5, required) == 'required_terminal_mismatch'
    assert not paths.finished(5, required)


def test_only_f75_matches_controller_and_smoother_to_odometry(simulation, monkeypatch, tmp_path):
    """Build the actual Jazzy launch settings without starting any ROS processes."""
    from runpy import run_path
    import tempfile
    from xml.etree import ElementTree as ET

    pytest.importorskip('launch_ros')
    pytest.importorskip('xacro')
    import yaml
    from ament_index_python.packages import get_packages_with_prefixes
    from .trial import WORLD

    required = {'nav2_minimal_tb3_sim', 'nav2_bringup', 'nav2_bt_navigator'}
    if not required.issubset(get_packages_with_prefixes()):
        pytest.skip('Jazzy Nav2 simulation packages unavailable')
    launch = run_path(str(WORLD))['generate_launch_description']
    monkeypatch.delenv('MOVEIT_CIRCUIT_CONFIG', raising=False)
    monkeypatch.delenv('MOVEIT_GUARD_WORLD_DIR', raising=False)

    def config(round_trip, near_trip):
        monkeypatch.setenv('MOVEIT_GUARD_ROUND_TRIP', str(int(round_trip)))
        monkeypatch.setenv('MOVEIT_GUARD_F75', str(int(near_trip)))
        root = tmp_path / f'{round_trip}-{near_trip}'
        root.mkdir()
        monkeypatch.setattr(tempfile, 'tempdir', str(root))
        description = launch()  # Keep the temporary parameter file alive.
        assert description.entities
        folder = next(root.glob('guard-gazebo-*'))
        world = ET.parse(folder / 'trial.sdf')
        drive = world.find(".//plugin[@name='gz::sim::systems::DiffDrive']")
        assert float(drive.findtext('odom_publish_frequency')) == 50.
        assert world.findtext('world/physics/max_step_size') == '0.005'
        assert world.findtext(".//sensor[@type='imu']/update_rate") == '100'
        assert world.findtext(".//sensor[@type='gpu_lidar']/update_rate") == '5'
        assert drive.findtext('left_joint') == 'wheel_left_joint'
        assert drive.findtext('right_joint') == 'wheel_right_joint'
        joint_feed = world.find(".//plugin[@name='gz::sim::systems::JointStatePublisher']")
        assert (joint_feed is None) == near_trip
        bridge = yaml.safe_load((folder / 'bridge.yaml').read_text())
        topics = {row['topic_name'].lstrip('/') for row in bridge}
        assert ('joint_states' not in topics) == near_trip
        assert {'clock', 'odom', 'tf', 'imu', 'scan', 'guard_sim/wheels', 'guard_sim/world'} <= topics
        return yaml.safe_load((folder / 'trial.yaml').read_text())

    single = config(False, False)
    short = config(True, False)
    near = config(True, True)
    # Nominal 50 Hz odometry. Every second tick should carry a new source
    # command and every tick should allow a smoother update.
    control = near['controller_server']['ros__parameters']
    smooth = near['velocity_smoother']['ros__parameters']
    assert control['controller_frequency'] == 25.
    assert smooth['smoothing_frequency'] == 50.
    assert single['controller_server']['ros__parameters']['controller_frequency'] == 20.
    assert single['velocity_smoother']['ros__parameters']['smoothing_frequency'] == 20.
    # No changes to speeds, collision checks, alignment or timeouts.
    control['controller_frequency'] = 20.
    smooth['smoothing_frequency'] = 40.
    for params in (near, short):
        params['bt_navigator']['ros__parameters'].pop('default_nav_to_pose_bt_xml')
    assert near == short
