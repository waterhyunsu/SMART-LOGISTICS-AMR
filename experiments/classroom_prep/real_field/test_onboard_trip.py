"""Check HOME binding across two requests. No publishers, sockets or device I/O."""
from contextlib import nullcontext
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from . import onboard_trip as trip
from .test_onboard_nav import local_env


@pytest.fixture
def session(monkeypatch, tmp_path):
    for key, value in local_env().items():
        monkeypatch.setenv(key, value)
    writers = {}
    for i, (topic, (name, kind)) in enumerate(trip.TOPICS.items(), start=1):
        writers[topic] = [SimpleNamespace(
            node_namespace='/', node_name=name, topic_type=kind, endpoint_gid=bytes([i])*16)]
    writers[trip.GRID] = [SimpleNamespace(
        node_namespace='/global_costmap', node_name='global_costmap',
        topic_type='nav_msgs/msg/OccupancyGrid', endpoint_gid=b'g'*16)]
    node = Mock()
    node.resolve_topic_name.side_effect = lambda topic: topic
    node.get_publishers_info_by_topic.side_effect = writers.get
    node.count_publishers.return_value = 0
    pose = writers[trip.AMCL][0].endpoint_gid
    pair = object()
    capture = Mock(return_value=(pair, pose))
    monkeypatch.setattr(trip, 'capture_pair', capture)
    monkeypatch.setattr(trip, 'f75_amcl_updates', lambda _: nullcontext())
    owner = Mock()
    monkeypatch.setattr(trip, 'run_onboard_leg', owner)
    def prepare():
        return trip.prepare_trip(node, 'map', (0., 0., 0.), started_ns=1, radius_m=.3,
                                 reader='home_capture', directory=tmp_path)
    return prepare, writers, node, capture, pair, owner


def test_one_live_home_and_separate_calls(session):
    prepare, writers, node, capture, pair, owner = session
    run_one = prepare()
    owner.assert_not_called()
    for i in (1, 2):
        run_one('binary', drive='config', evidence='reports')
        assert owner.call_count == i
        args, settings = owner.call_args
        assert args == (node, 'binary', pair)
        assert settings['peer_gids'] == tuple(writers[t][0].endpoint_gid for t in trip.NAV)
        assert settings['map_gid'] == writers['/map'][0].endpoint_gid
        assert settings['grid_gid'] == b'g'*16
        assert settings['planner_gid'] == writers['/plan'][0].endpoint_gid
        assert settings['pose_gid'] == writers[trip.AMCL][0].endpoint_gid
        assert settings['evidence'] == 'reports'
        assert 'leg' not in settings
    capture.assert_called_once()


@pytest.mark.parametrize('topic', [*trip.TOPICS, trip.GRID])
def test_cannot_swap_any_endpoint_between_capture_and_run(session, topic):
    prepare, writers, _, _, _, owner = session
    run_one = prepare()
    writers[topic][0].endpoint_gid = b'z'*16
    with pytest.raises(ValueError):
        run_one('binary', drive='config', evidence=None)
    owner.assert_not_called()


def test_duplicate_velocity_source_cannot_prepare(session):
    prepare, writers, _, _, _, owner = session
    writers['/cmd_vel'] *= 2
    with pytest.raises(ValueError):
        prepare()
    owner.assert_not_called()


def test_bind_reloaded_planner_only_for_confirmed_return(session, monkeypatch):
    prepare, writers, node, capture, _, owner = session
    from . import previous_goal
    pair = Mock(revision='frozen')
    capture.return_value = pair, writers[trip.AMCL][0].endpoint_gid
    owner.return_value = 'a'*32
    previous = Mock(return_value=None)
    monkeypatch.setattr(previous_goal, 'previous_f75', previous)
    run = prepare()
    args = dict(drive='config', evidence='reports', return_after_reload=True)
    with pytest.raises(ValueError):
        run('exe', **args)
    owner.assert_not_called()
    run('exe', drive='config', evidence='reports')
    for i, topic in enumerate((trip.GRID, '/plan', trip.PLAN_STATUS)):
        writers[topic][0].endpoint_gid = bytes([80+i])*16
    for previous.return_value in (None, 'b'*32):
        with pytest.raises(ValueError):
            run('exe', **args)
    previous.return_value = 'a'*32
    for topic in ('/map', trip.AMCL, *trip.NAV, trip.ONBOARD_REPLY):
        pub = writers[topic][0]
        original = pub.endpoint_gid
        pub.endpoint_gid = b'z'*16
        with pytest.raises(ValueError):
            run('exe', **args)
        pub.endpoint_gid = original
    owner.assert_called_once()
    run('exe', **args)
    assert owner.call_args.args[2] is pair
    assert owner.call_args.kwargs['grid_gid'] == b'P'*16
    assert owner.call_args.kwargs['planner_gid'] == b'Q'*16
    assert owner.call_args.kwargs['planner_status_gid'] == b'R'*16
    capture.assert_called_once()
