"""No Nav2 goal or motor I/O. Each request is consumed by an already waiting operator."""
import os
from socket import AF_UNIX, SOCK_SEQPACKET, socket

import pytest

from . import onboard_goal


def test_single_selection(tmp_path):
    with onboard_goal.inbox(tmp_path) as wait:
        onboard_goal.send(tmp_path, 'F75')
        assert wait() == 'F75'
        with pytest.raises(OSError):
            onboard_goal.send(tmp_path, 'HOME')
    assert not list(tmp_path.iterdir())


def test_no_queued_goal_or_motor_command(tmp_path):
    with pytest.raises(OSError):
        onboard_goal.send(tmp_path, 'F75')
    with onboard_goal.inbox(tmp_path) as wait:
        with pytest.raises(ValueError):
            onboard_goal.send(tmp_path, 'GO 1')
        with socket(AF_UNIX, SOCK_SEQPACKET) as c:
            c.connect(str(tmp_path / 'target.sock'))
            c.sendall(b'F75\nHOME')
        with pytest.raises(ValueError):
            wait()
    assert not list(tmp_path.iterdir())


def test_no_replacement_or_public_directory(tmp_path):
    with onboard_goal.inbox(tmp_path) as wait:
        with pytest.raises(OSError):
            with onboard_goal.inbox(tmp_path):
                pass
        onboard_goal.send(tmp_path, 'HOME')
        assert wait() == 'HOME'
    os.chmod(tmp_path, 0o755)
    with pytest.raises(ValueError):
        with onboard_goal.inbox(tmp_path):
            pass


def test_onboard_clock_is_not_a_wireless_peer(monkeypatch):
    from .direct_clock import _route
    from .test_peer_nav import env
    for k, v in env().items():
        monkeypatch.setenv(k, v)
    monkeypatch.setenv('TURTLEBOT3_MODEL', 'waffle_pi')
    monkeypatch.setenv('LDS_MODEL', 'LDS-02')
    with pytest.raises(ValueError):
        _route(False, onboard=True)
    monkeypatch.delenv('ROS_STATIC_PEERS')
    assert _route(False, onboard=True)[0] != _route(False)[0]
    with pytest.raises(ValueError):
        _route(True, onboard=True)


def test_no_destination_wait_with_missing_stop_record(tmp_path):
    from .direct_owner import run_onboard_leg
    with pytest.raises(ValueError, match='brake_unverified'):
        run_onboard_leg(None, None, None, directory=tmp_path, drive=None, evidence=None)
    assert not list(tmp_path.iterdir())


def test_terminal_request_selects_leg_but_cannot_approve_it(tmp_path, monkeypatch):
    from contextlib import contextmanager
    from . import direct_owner
    from .stop_policy import DriveConfig, StopEvidence
    from .direct_trip import F75Pair
    from unittest.mock import Mock
    drive = DriveConfig('tb3', 'a'*64, 'b'*64, 'c'*64)
    record = StopEvidence(drive, 'REAL', *(['e'*64]*4))
    pair = object.__new__(F75Pair)
    object.__setattr__(pair, 'revision', 'revision')
    monkeypatch.setattr(F75Pair, 'load', lambda p, rev: None)
    from . import onboard_nav
    monkeypatch.setattr(onboard_nav, 'check_env', lambda env: None)
    target = 'HOME'
    from . import onboard_home
    map_gid = b'm'*16
    restart = False
    monkeypatch.setattr(onboard_home, '_pins', lambda _: {b'M': map_gid, b'P': b'p'*16})

    @contextmanager
    def select(directory):
        def take():
            nonlocal map_gid
            if restart:
                map_gid = b'n'*16
            return target
        yield take

    monkeypatch.setattr(onboard_goal, 'inbox', select)
    run = Mock(return_value='returned')
    monkeypatch.setattr(direct_owner, 'run_leg', run)
    from . import onboard_supervision
    from contextlib import nullcontext
    reader = object()
    build = Mock(return_value=nullcontext(reader))
    monkeypatch.setattr(onboard_supervision, 'onboard_reader', build)
    peers = b'c'*16, b's'*16
    settings = dict(directory=tmp_path, drive=drive, evidence=record, peer_gids=peers, pose_gid=b'p'*16)
    with pytest.raises(ValueError, match='own reader'):
        direct_owner.run_onboard_leg('node', 'exe', pair, read_frame=reader, **settings)
    with pytest.raises(ValueError, match='F75'):
        direct_owner.run_onboard_leg('node', 'exe', pair, **settings)
    run.assert_not_called()
    target = 'F75'
    restart = True
    with pytest.raises(ValueError, match='HOME sources'):
        direct_owner.run_onboard_leg('node', 'exe', pair, map_gid=b'm'*16, **settings)
    build.assert_not_called()
    run.assert_not_called()
    restart = False
    map_gid = b'm'*16
    assert direct_owner.run_onboard_leg(
        'node', 'exe', pair, map_gid=map_gid, **settings) == 'returned'
    build.assert_called_once_with('node', peers)
    run.assert_called_once_with('node', 'exe', pair, 'F75', onboard=True, read_frame=reader, **settings)
    # A finished or interrupted trial is not a new outbound session.
    from . import previous_goal
    monkeypatch.setattr(previous_goal, 'previous_f75', lambda *args: None)
    target = 'HOME'
    with pytest.raises(ValueError, match='arrival changed'):
        direct_owner.run_onboard_leg('node', 'exe', pair, expected_arrival='a'*32, **settings)
    target = 'F75'
    (tmp_path/'owner.db').touch()
    with pytest.raises(ValueError, match='F75'):
        direct_owner.run_onboard_leg('node', 'exe', pair, **settings)
    run.assert_called_once()


def test_onboard_echo_must_be_present_before_opening_board(monkeypatch):
    from .direct_clock import check_onboard_echo
    from . import onboard_nav
    from types import SimpleNamespace

    monkeypatch.setattr(onboard_nav, 'check_env', lambda env: None)
    info = SimpleNamespace(node_namespace='/', topic_type='std_msgs/msg/UInt64MultiArray',
                           node_name='moveit_onboard_echo', endpoint_gid=b'g'*16)
    node = SimpleNamespace(get_publishers_info_by_topic=lambda topic: [info],
                           count_publishers=lambda topic: 0)
    check_onboard_echo(node, b'g'*16)
    with pytest.raises(ValueError):
        check_onboard_echo(node, b'a'*16)
    info.node_name = 'moveit_clock_echo'
    with pytest.raises(ValueError):
        check_onboard_echo(node, b'g'*16)
