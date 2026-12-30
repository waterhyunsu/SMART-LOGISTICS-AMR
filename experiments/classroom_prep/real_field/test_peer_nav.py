"""Stationary peer options, graph pins and lifecycle. No ROS graph or processes."""
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from . import peer_nav as peer


def env():
    return dict(ROS_STATIC_PEERS='10.0.0.1', ROS_DOMAIN_ID='42', ROS_DISTRO='jazzy', SKIP_DEFAULT_XML='1',
                ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST', RMW_IMPLEMENTATION='rmw_fastrtps_cpp')


@pytest.mark.parametrize('changes', [
    {'ROS_STATIC_PEERS': ''}, {'ROS_STATIC_PEERS': '192.0.2.1;192.0.2.5'},
    {'ROS_STATIC_PEERS': '0.0.0.0'}, {'ROS_STATIC_PEERS': '224.0.0.1'},
    {'ROS_STATIC_PEERS': '127.0.0.1'}, {'ROS_DOMAIN_ID': '0'}, {'ROS_DOMAIN_ID': '233'},
    {'ROS_AUTOMATIC_DISCOVERY_RANGE': 'SUBNET'}, {'ROS_DISCOVERY_SERVER': 'other'},
    {'ROS_NAMESPACE': '/my_robot'}, {'ROS_DISTRO': 'humble'},
    {'ROS_STATIC_PEERS': '192.0.2.10'}, {'FASTDDS_ENVIRONMENT_FILE': '/other'},
    {'ROS_DOMAIN_ID': '+1'}, {'SKIP_DEFAULT_XML': '0'},
    {'RMW_IMPLEMENTATION': 'rmw_cyclonedds_cpp'}, {'FASTRTPS_DEFAULT_PROFILES_FILE': 'profile'}])
def test_bad_discovery_options(changes):
    peer.check_env(env())
    with pytest.raises(ValueError):
        peer.check_env(env() | changes)


def endpoints():
    return {topic: [SimpleNamespace(node_name=owner, node_namespace='/', topic_type=kind,
                                    endpoint_gid=bytes([i])*16)]
            for i, (topic, (owner, kind)) in enumerate(peer.NAV.items(), 1)}


@pytest.mark.parametrize('bad', ['count', 'name', 'type', 'namespace', 'length', 'zero', 'shared'])
def test_reject_unauthorized_owner(bad):
    graph = endpoints()
    node = SimpleNamespace(get_publishers_info_by_topic=graph.get)
    assert peer.pins(node, peer.NAV) == ('01'*16, '02'*16)
    cmd = graph[peer.CMD][0]
    if bad == 'count':
        graph[peer.CMD].append(cmd)
    elif bad == 'name':
        cmd.node_name = 'docking_server'
    elif bad == 'type':
        cmd.topic_type = 'geometry_msgs/msg/Twist'
    elif bad == 'namespace':
        cmd.node_namespace = '/other'
    elif bad == 'length':
        cmd.endpoint_gid = b'a'
    elif bad == 'zero':
        cmd.endpoint_gid = bytes(16)
    else:
        cmd.endpoint_gid = graph[peer.STATUS][0].endpoint_gid
    with pytest.raises(ValueError):
        peer.pins(node, peer.NAV, wait=True)


def test_unready_status_never_produces_partial_pins():
    graph = endpoints()
    graph[peer.STATUS].clear()
    node = SimpleNamespace(get_publishers_info_by_topic=graph.get)
    assert peer.pins(node, peer.NAV, wait=True) is None
    with pytest.raises(ValueError):
        peer.pins(node, peer.NAV)


def test_only_configure_transition(monkeypatch):
    rclpy = pytest.importorskip('rclpy')
    from lifecycle_msgs.msg import State, Transition
    monkeypatch.setattr(rclpy, 'spin_until_future_complete', Mock())
    calls = []

    def respond(request):
        calls.append(request)
        result = SimpleNamespace(success=True,
                                 current_state=SimpleNamespace(id=State.PRIMARY_STATE_INACTIVE))
        return SimpleNamespace(done=lambda: True, result=lambda: result)
    node = Mock()
    node.get_node_names_and_namespaces.return_value = [('bt_navigator', '/')]
    node.create_client.return_value.call_async = respond
    peer.lifecycle(node, 'bt_navigator', configure=True)
    peer.lifecycle(node, 'bt_navigator')
    assert len(calls) == 3
    assert [req.transition.id for req in calls if hasattr(req, 'transition')] == [
        Transition.TRANSITION_CONFIGURE]


@pytest.mark.parametrize('model', [False, True])
def test_no_docking_and_cleanup_on_fault(monkeypatch, model):
    pytest.importorskip('ament_index_python.packages')
    children = []
    def launch(args, **kwargs):
        p = Mock(returncode=0)
        p.poll.return_value = None
        children.append((args, p))
        return p
    monkeypatch.setattr(peer.subprocess, 'Popen', launch)
    monkeypatch.setattr(peer, 'lifecycle', Mock())
    with pytest.raises(RuntimeError):
        with peer.inactive(None, 'sample.yaml', model=model):
            raise RuntimeError('lost sensor peer')
    names = ['collision_monitor', 'bt_navigator']
    if model:
        names.insert(0, 'robot_state_publisher')
        assert 'joint_states:=~/unused_joints' in children[0][0]
    assert [args[0].split('/')[-1] for args, _ in children] == names
    for _, child in children:
        child.send_signal.assert_called_once_with(peer.signal.SIGINT)


@pytest.mark.parametrize('extra', ['', 'map', 'odom', 'missing_scan'])
def test_waffle_model_has_no_localization_frames(monkeypatch, tmp_path, extra):
    packages = pytest.importorskip('ament_index_python.packages')
    from xml.dom import minidom
    import sys
    links = ['base_footprint', 'base_link', 'base_scan']
    if extra == 'missing_scan':
        links.pop()
    elif extra:
        links.append(extra)
    xml = ('<robot name="turtlebot3_waffle_pi">'
           + ''.join(f'<link name="{link}"/>' for link in links) + '</robot>')
    monkeypatch.setattr(packages, 'get_package_share_directory', lambda _: str(tmp_path))
    monkeypatch.setitem(sys.modules, 'xacro', SimpleNamespace(
        process_file=lambda _: minidom.parseString(xml)))
    if extra:
        with pytest.raises(ValueError):
            peer.model_parameters()
    else:
        params = peer.model_parameters()['ros__parameters']
        assert 'base_scan' in params['robot_description']
        assert params['use_sim_time'] is False


def test_age_window_and_order():
    age = peer.Timing()
    assert not age.report()['time_ready']
    age.add(10, 10)
    age.add(12, 180_000_011)
    assert age.report()['time_ready']
    age.add(13, 12)
    age.add(13, 180_000_013)
    age.add(0, 0)
    result = age.report()
    assert not result['time_ready']
    assert result['future'] == result['age_ge_180ms'] == 1
    assert result['out_of_order'] == result['invalid'] == 1
    assert result['max_ms'] == 180.0


@pytest.mark.parametrize('gap,ready', [(179_999_999, True), (180_000_000, False)])
def test_fresh_samples_do_not_conceal_interruption(gap, ready):
    age = peer.Timing()
    age.add(1_000_000_000, 1_000_000_050)
    age.add(1_000_000_000 + gap, 1_000_000_050 + gap)
    assert age.report()['time_ready'] is ready
    assert age.report()['max_source_gap_ms'] == gap/1e6


def test_future_alone_denies_time_readiness():
    age = peer.Timing()
    age.add(10_000_000, 9_000_000)
    age.add(20_000_000, 21_000_000)
    assert age.report()['min_ms'] == -1 and not age.report()['time_ready']


def test_wait_for_resolved_sensor_metadata_without_inventing_a_pin():
    graph = {k: [SimpleNamespace(node_name=owner or 'lidar', node_namespace='/',
                                  topic_type=kind, endpoint_gid=bytes([i])*16)]
             for i, (k, (owner, kind)) in enumerate(peer.SENSORS.items(), 1)}
    node = SimpleNamespace(get_publishers_info_by_topic=graph.get)
    odom = graph['/odom'][0]
    odom.node_name = '_NODE_NAME_UNKNOWN_'
    assert peer.pins(node, peer.SENSORS, wait=True) is None
    odom.node_name = 'unapproved'
    with pytest.raises(ValueError):
        peer.pins(node, peer.SENSORS, wait=True)
    odom.node_name = 'moveit_field_odom'
    assert peer.pins(node, peer.SENSORS, wait=True)[1] == odom.endpoint_gid.hex()


@pytest.mark.parametrize('change', ['stamp', 'position', 'frame', 'child', 'nan', 'quaternion'])
def test_same_instant_odom_tf(change):
    from copy import deepcopy
    ns = SimpleNamespace
    common = dict(header=ns(frame_id='odom', stamp=10), child_frame_id='base_footprint')
    pose = ns(position=ns(x=1., y=0., z=0.), orientation=ns(x=0., y=0., z=0., w=1.))
    odom = ns(**common, pose=ns(pose=pose))
    tf = deepcopy(ns(**common, transform=ns(translation=pose.position, rotation=pose.orientation)))
    assert peer.matches_odom_tf(odom, tf)
    if change == 'stamp':
        tf.header.stamp += 1
    elif change == 'position':
        tf.transform.translation.y += .01
    elif change == 'frame':
        tf.header.frame_id = 'map'
    elif change == 'child':
        tf.child_frame_id = 'base_link'
    elif change == 'nan':
        pose.position.x = tf.transform.translation.x = float('nan')
    elif change == 'quaternion':
        pose.orientation.w = tf.transform.rotation.w = 0.
    assert not peer.matches_odom_tf(odom, tf)
    assert not peer.matches_odom_tf(odom, tf, lookup=True)


def test_tf_buffer_round_trip_preserves_pose_but_raw_check_is_strict():
    import math
    rclpy = pytest.importorskip('rclpy.time')
    from tf2_ros import Buffer
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry
    msg, tf = Odometry(), TransformStamped()
    msg.header.frame_id = tf.header.frame_id = 'odom'
    msg.child_frame_id = tf.child_frame_id = 'base_footprint'
    stamp = rclpy.Time(seconds=1, nanoseconds=2000)
    msg.header.stamp = tf.header.stamp = stamp.to_msg()
    msg.pose.pose.orientation.z = tf.transform.rotation.z = math.sin(4.2e-6)
    msg.pose.pose.orientation.w = tf.transform.rotation.w = math.cos(4.2e-6)
    assert peer.matches_odom_tf(msg, tf)
    buffer = Buffer()
    buffer.set_transform(tf, 'test')
    rebuilt = buffer.lookup_transform('odom', 'base_footprint', stamp)
    assert peer.matches_odom_tf(msg, rebuilt, lookup=True)
    tf.transform.rotation.w -= 1e-16
    assert not peer.matches_odom_tf(msg, tf)


@pytest.mark.parametrize('error', ['missing', 'swapped', 'foreign', 'loopback', 'duplicate',
                                   'bytes', 'wrong_type', 'ok'])
def test_pinned_device_route(monkeypatch, error):
    for k, v in env().items():
        monkeypatch.setenv(k, v)
    graph = endpoints()
    pins = tuple(graph[k][0].endpoint_gid for k in peer.NAV)
    node = SimpleNamespace(get_publishers_info_by_topic=graph.get)
    if error == 'ok':
        assert peer.peer_arguments(node, pins) == ['--supervised-peer', *[g.hex() for g in pins]]
        return
    if error == 'missing':
        pins = None
    elif error == 'swapped':
        pins = pins[::-1]
    elif error == 'foreign':
        graph[peer.STATUS][0].endpoint_gid = b'x'*16
    elif error == 'loopback':
        monkeypatch.setenv('ROS_STATIC_PEERS', '127.0.0.1')
    elif error == 'duplicate':
        pins = (pins[0], pins[0])
    elif error == 'bytes':
        pins = (pins[0], b'x')
    elif error == 'wrong_type':
        graph[peer.CMD][0].topic_type = 'geometry_msgs/msg/Twist'
    with pytest.raises(ValueError):
        peer.peer_arguments(node, pins)



def test_source_and_receiver_breakdown_preserves_both_raw_timing_faults():
    timing = peer.Timing()
    timing.add(50_000_000, 49_000_000,
               dict(source_timestamp=51_000_000, received_timestamp=48_500_000))
    timing.add(150_000_000, 411_000_000,
               dict(source_timestamp=151_000_000, received_timestamp=157_000_000))
    data = timing.report()
    assert not data['time_ready'] and data['future'] == data['age_ge_180ms'] == 1
    slow = data['stages']['slowest']
    assert slow == dict(sample=2, age_ms=261., header_to_publish_ms=1.,
                        publish_to_receive_ms=6., receive_to_callback_ms=254.)
    first = data['stages']['earliest']
    assert first['sample'] == 1 and first['publish_to_receive_ms'] == -2.5


@pytest.mark.parametrize('missing', [None, {}, True, 0, -1, 2**63, 'invalid'])
def test_optional_dds_metadata_cannot_mask_a_late_sensor(missing):
    timing = peer.Timing()
    timing.add(1, 180_000_001, dict(source_timestamp=1, received_timestamp=missing))
    timing.add(2, 3)
    assert 'stages' not in timing.report()
    assert not timing.report()['time_ready']


@pytest.mark.parametrize('topic', [peer.CMD, peer.STATUS])
def test_nav_discovery_before_sensor_start_only(topic):
    graph = endpoints()
    node = SimpleNamespace(get_publishers_info_by_topic=graph.get)
    item = graph[topic][0]
    item.node_name, item.node_namespace = '_NODE_NAME_UNKNOWN_', '_NODE_NAMESPACE_UNKNOWN_'
    assert peer.pins(node, peer.NAV, wait=True) is None
    with pytest.raises(ValueError):
        peer.pins(node, peer.NAV)
    item.node_name, item.node_namespace = peer.NAV[topic][0], '/'
    assert peer.pins(node, peer.NAV) == ('01'*16, '02'*16)


@pytest.mark.parametrize('flags', [[], ['--localize', 'map', 'prior']])
def test_f75_refresh_requires_aligned_localization(monkeypatch, capsys, flags):
    monkeypatch.setattr('sys.argv', ['peer_nav', '--f75-refresh', *flags])
    with pytest.raises(SystemExit):
        peer.main()
    assert 'requires --align-parked' in capsys.readouterr().err


def test_onboard_uses_pinned_writers_without_pc(monkeypatch):
    for k, v in env().items():
        monkeypatch.setenv(k, v)
    monkeypatch.setenv('TURTLEBOT3_MODEL', 'waffle_pi')
    monkeypatch.setenv('LDS_MODEL', 'LDS-02')
    graph = endpoints()
    ids = tuple(graph[k][0].endpoint_gid for k in peer.NAV)
    node = SimpleNamespace(get_publishers_info_by_topic=graph.get)
    with pytest.raises(ValueError):
        peer.peer_arguments(node, ids, onboard=True)
    monkeypatch.delenv('ROS_STATIC_PEERS')
    assert peer.peer_arguments(node, ids, onboard=True) == [
        '--supervised-onboard-f75', *[g.hex() for g in ids]]
    with pytest.raises(ValueError):
        peer.peer_arguments(node, ids)
    with pytest.raises(ValueError):
        peer.peer_arguments(node, None, onboard=True)
    with pytest.raises(ValueError):
        peer.peer_arguments(node, ids[::-1], onboard=True)
    graph[peer.CMD].append(graph[peer.CMD][0])
    with pytest.raises(ValueError):
        peer.peer_arguments(node, ids, onboard=True)
