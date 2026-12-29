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

    def start(command, **kwargs):
        assert kwargs['start_new_session'] and kwargs['stdin'] == sensors.subprocess.DEVNULL
        assert 'ttyACM' not in str(command) and 'turtlebot3_ros' not in str(command)
        if command == sensors.LIDAR:
            assert tuple(command[:4]) == ('ros2', 'launch', 'ld08_driver', 'ld08.launch.py')
            assert 'port:=/dev/ttyUSB0' in command
            topic, index = '/scan', 1
        else:
            assert 'main(fail_on_loss=True)' in command[-1]
            topic, index = '/moveit/imu_corrected', 2
        name, kind = sensors.EXTERNAL[topic]
        graph[topic] = [SimpleNamespace(node_name=name or 'ld08_driver', node_namespace='/',
                                        topic_type=kind, endpoint_gid=bytes([index])*16)]
        return Mock(pid=index, poll=Mock(return_value=None))

    launch, stop = Mock(side_effect=start), Mock()
    monkeypatch.setattr(sensors.subprocess, 'Popen', launch)
    monkeypatch.setattr(sensors.os, 'killpg', stop)
    return node, graph, unused, launch, stop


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
        return {'authorized': False}

    monkeypatch.setattr(inspect_feed, 'inspect', passive)
    sensors.main()
    assert stop.call_count == 2
    ros.try_shutdown.assert_called_once()
