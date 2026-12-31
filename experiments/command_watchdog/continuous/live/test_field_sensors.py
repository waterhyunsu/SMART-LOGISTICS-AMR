"""No ROS graph, subprocess or serial device. Exercise only the #69 startup contract."""
from types import SimpleNamespace
from unittest.mock import Mock, call
import signal

import pytest

from experiments.command_watchdog.continuous.live import field_sensors as sensors


ENV = dict(TURTLEBOT3_MODEL='waffle_pi', LDS_MODEL='LDS-02', ROS_DISTRO='jazzy',
           ROS_DOMAIN_ID='42', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
           SKIP_DEFAULT_XML='1', RMW_IMPLEMENTATION='rmw_fastrtps_cpp')


@pytest.mark.parametrize('override', [
    dict(LDS_MODEL='LDS-01'), dict(TURTLEBOT3_MODEL='burger'), dict(ROS_DOMAIN_ID='0'),
    dict(ROS_AUTOMATIC_DISCOVERY_RANGE='SUBNET'), dict(MOVEIT_OFFLINE_REPLAY='1'),
    dict(MOVEIT_FIELD_PTY='/dev/pts/0'), dict(ROS_STATIC_PEERS='192.0.2.2')])
def test_isolation(override):
    sensors.check_env(ENV)
    with pytest.raises(ValueError):
        sensors.check_env(ENV | override)


def test_binary_identity(tmp_path, monkeypatch):
    binary = tmp_path / 'field_owner'
    binary.touch(mode=0o700)
    run = Mock(return_value=SimpleNamespace(stdout=b'field_owner MOVEIT_MOTOR_TIMER\n'))
    monkeypatch.setattr(sensors.subprocess, 'run', run)
    assert sensors.checked_owner(binary) == binary
    assert run.call_args.args == ([binary, '--build-info'],)
    run.return_value.stdout = b'field_owner\n'
    with pytest.raises(ValueError):
        sensors.checked_owner(binary)
    binary.chmod(0o722)
    with pytest.raises(ValueError):
        sensors.checked_owner(binary)
    assert run.call_count == 2


@pytest.mark.parametrize('code, out, err', [(0, b'1234', b''), (1, b'', b'denied'), (2, b'', b'')])
def test_unverifiable_port(monkeypatch, code, out, err):
    monkeypatch.setattr(sensors.Path, 'is_char_device', lambda _: True)
    monkeypatch.setattr(sensors.os, 'access', lambda *_: True)
    monkeypatch.setattr(sensors.subprocess, 'run', Mock(return_value=SimpleNamespace(
        returncode=code, stdout=out, stderr=err)))
    with pytest.raises(RuntimeError, match='unverifiable'):
        sensors._unused('test_port')


@pytest.fixture
def rig(monkeypatch):
    monkeypatch.setattr(sensors.os, 'environ', ENV.copy())
    monkeypatch.setattr(sensors.socket, 'socket', Mock(return_value=Mock(
        __enter__=Mock(), __exit__=Mock(return_value=False))))
    unused = Mock()
    monkeypatch.setattr(sensors, '_unused', unused)
    graph = {}
    node = Mock()
    node.get_parameter.return_value.value = False
    node.get_clock.return_value.ros_time_is_active = False
    node.count_publishers.side_effect = lambda topic: len(graph.get(topic, ()))
    node.get_publishers_info_by_topic.side_effect = graph.get
    node.get_subscriptions_info_by_topic.side_effect = lambda topic: graph['/moveit/imu_corrected']

    def publish(topic, index, expected):
        name, kind = expected[topic]
        graph[topic] = [SimpleNamespace(node_name=name, node_namespace='/',
                                        topic_type=kind, endpoint_gid=bytes([index])*16)]

    def start(command, **kwargs):
        assert kwargs['start_new_session'] and kwargs['stdin'] == sensors.subprocess.DEVNULL
        assert 'ttyACM' not in str(command) and 'turtlebot3_ros' not in str(command)
        if command[0].startswith('/proc/self/fd/'):
            if command[1] == '--inspection-bands':
                fd, = kwargs['pass_fds']
                assert command[0] == f'/proc/self/fd/{fd}'
            else:
                assert command[:2] == ('/proc/self/fd/11', '/proc/self/fd/12')
                assert kwargs['pass_fds'] == (11, 12)
            assert command[2:] == ('--exclude-posts', '--ros-args', '-r', '/moveit/body_scan:=/scan')
            publish('/scan', 3, sensors.RELAY_SENSORS)
            publish('/moveit/visibility_scan', 4, sensors.RELAY_SENSORS)
            return Mock(pid=3, poll=Mock(return_value=None))
        assert not kwargs.get('pass_fds')
        if command == sensors.LIDAR + ('-r', '/scan:=/moveit/scan_raw'):
            publish('/moveit/scan_raw', 1, sensors.RELAY_SENSORS)
            return Mock(pid=1, poll=Mock(return_value=None))
        if command == sensors.LIDAR:
            assert tuple(command[:4]) == ('ros2', 'run', 'ld08_driver', 'ld08_driver')
            assert '__node:=ld08_driver' in command and 'frame_id:=base_scan' in command
            topic, index = '/scan', 1
        else:
            assert 'main(fail_on_loss=True)' in command[-1]
            topic, index = '/moveit/imu_corrected', 2
        publish(topic, index, sensors.EXTERNAL)
        return Mock(pid=index, poll=Mock(return_value=None))

    launch, stop = Mock(side_effect=start), Mock()
    monkeypatch.setattr(sensors.subprocess, 'Popen', launch)
    monkeypatch.setattr(sensors.os, 'killpg', stop)
    return node, graph, unused, launch, stop


def test_relay_pins_both_views_and_raw_source(rig, monkeypatch):
    node, graph, _, launch, stop = rig
    original = launch.side_effect

    def delayed(command, **kwargs):
        child = original(command, **kwargs)
        if command == sensors.CORRECTOR:
            graph['/moveit/scan_raw'][0].node_name = '_NODE_NAME_UNKNOWN_'
        return child

    launch.side_effect = delayed
    monkeypatch.setattr(sensors.time, 'sleep',
                        lambda _: setattr(graph['/moveit/scan_raw'][0], 'node_name', 'ld08_driver'))
    with sensors.sensor_session(node, relay=(11, 12)) as pins:
        assert pins == {'/moveit/scan_raw': bytes([1])*16, '/moveit/imu_corrected': bytes([2])*16,
                        '/scan': bytes([3])*16, '/moveit/visibility_scan': bytes([4])*16}
    assert stop.call_args_list == [call(i, signal.SIGINT) for i in (2, 1, 3)]


def test_inspection_relay_forwards_only_filtered_scan(rig, tmp_path):
    node, _, _, launch, _ = rig
    binary = tmp_path / 'post_scan'
    binary.touch(mode=0o700)
    with sensors.sensor_session(node, inspection_relay=binary) as pins:
        assert pins['/scan'] == bytes([3])*16
        assert pins['/moveit/scan_raw'] == bytes([1])*16
        assert pins['/moveit/visibility_scan'] == bytes([4])*16
        assert launch.call_args_list[0].args[0][1:3] == ('--inspection-bands', '--exclude-posts')
        assert launch.call_args_list[1].args[0][-1] == '/scan:=/moveit/scan_raw'


@pytest.mark.parametrize('relay', [(2, 7), (7, 7), (5,), ('5', 8)])
def test_malformed_relay_never_starts(rig, relay):
    node, _, unused, launch, _ = rig
    with pytest.raises(ValueError), sensors.sensor_session(node, relay=relay):
        pytest.fail('unexpected startup')
    unused.assert_not_called()
    launch.assert_not_called()


@pytest.mark.parametrize('topic', sensors.RELAY_SENSORS)
@pytest.mark.parametrize('fault', ['duplicate', 'owner', 'type', 'gid'])
def test_relay_refuses_conflicting_sources(rig, topic, fault):
    node, graph, _, launch, stop = rig
    original = launch.side_effect

    def conflicting(command, **kwargs):
        child = original(command, **kwargs)
        if command == sensors.CORRECTOR:
            endpoint, = graph[topic]
            if fault == 'duplicate':
                graph[topic].append(endpoint)
            elif fault == 'owner':
                endpoint.node_name = 'unexpected'
            elif fault == 'type':
                endpoint.topic_type = 'unexpected'
            else:
                endpoint.endpoint_gid = next(v[0].endpoint_gid for k, v in graph.items() if k != topic)
        return child

    launch.side_effect = conflicting
    with pytest.raises(ValueError), sensors.sensor_session(node, relay=(11, 12)):
        pytest.fail('unexpected handoff')
    assert stop.call_count == 3


@pytest.mark.parametrize('topic', ('/clock', *sensors.BOARD, *sensors.EXTERNAL))
def test_conflicting_driver_never_starts(rig, topic):
    node, graph, unused, launch, _ = rig
    graph[topic] = [object()]
    with pytest.raises(RuntimeError, match='existing sensor'), sensors.sensor_session(node):
        pytest.fail('should not start')
    unused.assert_not_called()
    launch.assert_not_called()


@pytest.mark.parametrize('busy', [0, 1, 2])
def test_busy_before_start_or_handoff(rig, busy):
    node, _, unused, launch, stop = rig
    unused.side_effect = [None] * busy + [RuntimeError('busy')]
    with pytest.raises(RuntimeError, match='busy'), sensors.sensor_session(node):
        pytest.fail('should not admit owner')
    assert launch.call_count == stop.call_count == (2 if busy == 2 else 0)


@pytest.mark.parametrize('outcome', ['resolved', 'cold', 'timeout', 'wrong_owner', 'duplicate'])
def test_sensor_metadata_race(rig, monkeypatch, outcome):
    node, graph, unused, launch, stop = rig
    original = launch.side_effect
    elapsed = 0.

    def start(command, **kwargs):
        child = original(command, **kwargs)
        if command == sensors.LIDAR:
            lidar, = graph['/scan']
            lidar.node_name = '_NODE_NAME_UNKNOWN_'
            lidar.node_namespace = '_NODE_NAMESPACE_UNKNOWN_'
            if outcome == 'duplicate':
                graph['/scan'].append(lidar)
        return child

    def tick(seconds):
        nonlocal elapsed
        elapsed += seconds
        if outcome in ('resolved', 'wrong_owner') or (outcome == 'cold' and elapsed >= 4.5):
            lidar, = graph['/scan']
            lidar.node_name = 'other_lidar' if outcome == 'wrong_owner' else 'ld08_driver'
            lidar.node_namespace = '/'

    launch.side_effect = start
    monkeypatch.setattr(sensors.time, 'monotonic', lambda: elapsed)
    monkeypatch.setattr(sensors.time, 'sleep', tick)
    if outcome in ('resolved', 'cold'):
        with sensors.sensor_session(node) as pins:
            assert elapsed > 0 and pins['/scan'] == bytes([1])*16
    else:
        with pytest.raises(TimeoutError if outcome == 'timeout' else ValueError):
            with sensors.sensor_session(node):
                pytest.fail('unexpected handoff')
        assert unused.call_count == 2
    assert stop.call_count == 2


def test_teardown_on_owner_failure(rig):
    node, _, unused, launch, stop = rig
    with pytest.raises(RuntimeError, match='owner failure'), sensors.sensor_session(node) as pins:
        assert pins == {'/scan': b'\x01'*16, '/moveit/imu_corrected': b'\x02'*16}
        assert launch.call_count == 2
        assert unused.call_args_list == [call('/dev/ttyACM0'), call('/dev/ttyUSB0'),
                                         call('/dev/ttyACM0')]
        raise RuntimeError('owner failure')
    assert stop.call_args_list == [call(2, signal.SIGINT), call(1, signal.SIGINT)]


def test_inspection_uses_only_passive_channel(rig, monkeypatch):
    from experiments.command_watchdog.continuous.live import inspect_feed
    node, _, _, _, stop = rig
    ros = Mock()
    ros.create_node.return_value = node
    monkeypatch.setitem(sensors.sys.modules, 'rclpy', ros)
    monkeypatch.setattr(sensors.sys, 'argv', ['sensors', '--inspect', 'field_owner'])
    monkeypatch.setattr(sensors.time, 'sleep', Mock())
    monkeypatch.setattr(sensors, 'checked_owner', lambda p: p)
    monkeypatch.setattr(inspect_feed, 'prepare_codecs', Mock())

    def passive(binary, *, audit):
        assert binary == 'field_owner'
        audit.gids = {'/scan': b'\x01'*16, '/moveit/imu_corrected': b'\x02'*16}
        assert not stop.call_count

    def summarize(audit, paired):
        assert stop.call_count == 2
        assert not paired
        return {'authorized': False}

    monkeypatch.setattr(inspect_feed, 'capture', passive)
    monkeypatch.setattr(inspect_feed, 'summarize', summarize)
    sensors.main()
    assert stop.call_count == 2
    ros.try_shutdown.assert_called_once()


def test_band_mode_runs_only_inspector_with_relay(rig, monkeypatch, tmp_path):
    from experiments.command_watchdog.continuous.live import inspect_feed
    node, graph, _, launch, stop = rig
    owner = tmp_path / 'field_owner'
    owner.with_name('post_scan').touch(mode=0o700)
    ros = Mock()
    ros.create_node.return_value = node
    monkeypatch.setitem(sensors.sys.modules, 'rclpy', ros)
    monkeypatch.setattr(sensors.sys, 'argv', ['sensors', '--inspect', str(owner), '--exclude-posts'])
    monkeypatch.setattr(sensors.time, 'sleep', Mock())
    monkeypatch.setattr(sensors, 'checked_owner', lambda p: owner)
    monkeypatch.setattr(inspect_feed, 'prepare_codecs', Mock())
    run = Mock()
    monkeypatch.setattr(sensors.subprocess, 'run', run)
    sensors.main()
    run.assert_called_once_with([owner, '--inspect'], stdin=sensors.subprocess.DEVNULL,
                                check=True, timeout=40)
    assert launch.call_args_list[0].args[0][1:3] == ('--inspection-bands', '--exclude-posts')
    assert graph['/scan'][0].node_name == 'moveit_post_scan'
    assert stop.call_count == 3
    ros.try_shutdown.assert_called_once()


def test_driver_requires_one_cp2102_on_expected_port(tmp_path):
    root = tmp_path / 'ttyUSB0'
    root.mkdir()
    (root / 'device').symlink_to(root / 'usb' / 'interface' / 'port')
    (root / 'device').resolve().mkdir(parents=True)
    product = root / 'usb' / 'product'
    product.write_text('CP2102 USB to UART Bridge Controller')
    sensors._check_lidar(tmp_path)
    product.write_text('unrelated device')
    with pytest.raises(RuntimeError):
        sensors._check_lidar(tmp_path)
    product.write_text('CP2102')
    (tmp_path / 'ttyUSB1').mkdir()
    with pytest.raises(RuntimeError):
        sensors._check_lidar(tmp_path)


def test_inspect_waits_for_missing_peer_only(monkeypatch):
    monkeypatch.setattr(sensors.os, 'environ', ENV | {'ROS_STATIC_PEERS': '10.0.0.1'})
    nav = sensors.peer_nav
    gids = (b'a' * 16, b'b' * 16)
    cmd, status = [[SimpleNamespace(node_name=owner, node_namespace='/',
                                    topic_type=kind, endpoint_gid=gid)]
                   for (owner, kind), gid in zip(nav.NAV.values(), gids)]
    node = Mock()
    sleep = Mock()
    monkeypatch.setattr(sensors.time, 'sleep', sleep)
    node.get_publishers_info_by_topic.side_effect = [cmd, [], cmd, status, cmd, status]
    sensors._wait_inspect_peer(node, gids)
    sleep.assert_called_once()
    node.get_publishers_info_by_topic.side_effect = [cmd * 2]
    with pytest.raises(ValueError, match='expected one publisher'):
        sensors._wait_inspect_peer(node, gids)
    sleep.assert_called_once()
    node.get_publishers_info_by_topic.side_effect = [cmd, status, cmd, status]
    with pytest.raises(ValueError, match='unexpected peer route'):
        sensors._wait_inspect_peer(node, gids[::-1])
    monkeypatch.setattr(sensors.time, 'monotonic', Mock(side_effect=[1., 6., 6.]))
    node.get_publishers_info_by_topic.side_effect = [cmd, []]
    with pytest.raises(TimeoutError):
        sensors._wait_inspect_peer(node, gids)
