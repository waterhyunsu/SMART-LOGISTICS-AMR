"""Original CDR bytes on a local stream. No node, subprocess, serial I/O or DDS."""
from types import SimpleNamespace as NS
from unittest.mock import MagicMock, Mock

import pytest

from . import onboard_home as home
from .test_near_trip import archive
from .test_onboard_nav import local_env


MAP, POSE = b'm'*16, b'p'*16


def packet(tag, gid, seq, msg):
    from rclpy.serialization import serialize_message
    data = serialize_message(msg)
    return tag + gid + seq.to_bytes(8, 'little') + len(data).to_bytes(4, 'little') + data


def messages(case):
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import OccupancyGrid
    grid = OccupancyGrid(data=[0]*6400)
    grid.header.frame_id = 'map'
    grid.header.stamp.sec = 4
    grid.info.width = grid.info.height = 80
    grid.info.resolution = .05
    grid.info.origin.position.x = grid.info.origin.position.y = -2.
    if case == 'map mismatch':
        grid.data[0] = 100
    yield packet(b'M', POSE if case == 'map GID' else MAP, 1, grid)
    for i in range(5):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp.sec = 5 + i
        msg.pose.pose.position.x = i * .001
        if i == 2 and case == 'variance':
            msg.pose.covariance[0] = .1
        gid = MAP if i == 1 and case == 'pose GID' else POSE
        seq = 40 + i + int(i == 3 and case == 'gap')
        yield packet(b'P', gid, seq, msg)


@pytest.fixture
def session(tmp_path, archive, monkeypatch):
    import rclpy
    reader = tmp_path/'home_capture'
    reader.touch(mode=0o700)
    node = Mock()
    node.resolve_topic_name.side_effect = lambda topic: topic
    node.get_parameter.return_value.value = False
    node.get_clock.return_value.ros_time_is_active = False
    node.count_publishers.return_value = 0
    owners = {
        '/map': NS(node_name='map_server', node_namespace='/', endpoint_gid=MAP,
                   topic_type='nav_msgs/msg/OccupancyGrid'),
        '/amcl_pose': NS(node_name='amcl', node_namespace='/', endpoint_gid=POSE,
                         topic_type='geometry_msgs/msg/PoseWithCovarianceStamped'),
    }
    node.get_publishers_info_by_topic.side_effect = lambda topic: [owners[topic]]
    spin = Mock()
    monkeypatch.setattr(rclpy, 'spin_once', spin)
    monkeypatch.setattr(home, 'os', NS(environ=local_env(), read=home.os.read,
                                      geteuid=home.os.geteuid))
    process = MagicMock()
    process.__enter__.return_value = process
    process.wait.return_value = 0
    launch = Mock(return_value=process)
    monkeypatch.setattr(home, 'subprocess', NS(Popen=launch, DEVNULL=-3, PIPE=-1))

    def capture(case=''):
        when = 9_180_000_000 if case == 'expired' else 9_001_000_000
        start = 5_000_000_000 if case == 'seed' else 4_900_000_000
        times = iter([1., 11.]) if case == 'timeout' else None
        clock = NS(time_ns=lambda: when, monotonic=lambda: next(times) if times else 1.)
        monkeypatch.setattr(home, 'time', clock)
        data = b''.join(messages(case))
        if case == 'truncated':
            data = data[:-1]
            process.poll.return_value = None
        if case == 'new owner':
            spin.side_effect = lambda *a, **kw: setattr(owners['/amcl_pose'], 'endpoint_gid', b'q'*16)
        if case == 'reader failure':
            process.wait.return_value = 1
        stream = tmp_path/'observations'
        stream.write_bytes(data)
        with stream.open('rb') as process.stdout:
            return home.capture_pair(node, archive[0], (0., 0., 0.), started_ns=start,
                                     radius_m=.22, reader=reader)
    return NS(capture=capture, node=node, process=process, launch=launch, spin=spin)


def test_capture_freezes_last_original_pose_and_returns_its_gid(session):
    pair, gid = session.capture()
    assert gid == POSE and pair.home == (.004, 0., 0.)
    assert pair.load(pair.revision)['F75'][0] == pytest.approx(.754)
    assert session.spin.call_count >= 6
    session.process.kill.assert_not_called()


@pytest.mark.parametrize('case', [
    'map GID', 'pose GID', 'gap', 'variance', 'seed', 'expired', 'map mismatch',
    'new owner', 'reader failure', 'truncated', 'timeout',
])
def test_refuse_invalid_stationary_capture(session, case):
    with pytest.raises(TimeoutError if case == 'timeout' else ValueError):
        session.capture(case)
    if case == 'truncated':
        session.process.kill.assert_called_once_with()


def test_reject_sim_clock_before_starting_reader(session):
    session.node.count_publishers.return_value = 1
    with pytest.raises(ValueError, match='system time'):
        session.capture()
    session.launch.assert_not_called()
