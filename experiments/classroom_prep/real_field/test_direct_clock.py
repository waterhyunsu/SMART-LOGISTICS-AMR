"""Two synthetic Jazzy endpoints in memory. Never initialize DDS or contact a host."""
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from . import field_runtime, peer_clock
from .field_replay import ClockWindow


Msg = pytest.importorskip('std_msgs.msg').UInt64MultiArray
GID = b'e' * 16
MS = 1_000_000


@pytest.fixture
def pair(monkeypatch):
    from . import direct_clock
    state = SimpleNamespace(now=10_000*MS, node=Mock())
    state.clock = SimpleNamespace(
        monotonic_ns=lambda: state.now, time_ns=lambda: state.now + 20_000*MS)
    for module in (direct_clock, field_runtime, peer_clock):
        monkeypatch.setattr(module, 'time', state.clock)
    state.runtime = object.__new__(field_runtime.FieldRuntime)
    state.runtime._probe = None
    state.runtime._sequence = 0
    state.runtime._link = ClockWindow()
    state.runtime.owner = Mock()
    state.node.count_publishers.side_effect = lambda name: int(name != '/clock')
    state.endpoints = [SimpleNamespace(
        endpoint_gid=GID, node_name='moveit_clock_echo', node_namespace='/',
        topic_type='std_msgs/msg/UInt64MultiArray')]
    state.node.get_publishers_info_by_topic.return_value = state.endpoints
    state.pub = state.node.create_publisher.return_value
    state.sub = state.node.create_subscription.return_value
    state.pub.get_subscription_count.return_value = state.sub.get_publisher_count.return_value = 1
    state.open = lambda: direct_clock.direct_clock(state.node, state.runtime, GID)

    def reply(change=None, info=None):
        state.now += MS
        msg = state.pub.publish.call_args.args[0]
        assert len(msg.data) == 4
        received = []
        peer_clock._echo_request(tuple(msg.data), state.clock.time_ns(), state.now,
                                 {}, received.append, Msg)
        if change:
            change(received[0].data)
        state.now += MS
        state.node.create_subscription.call_args.args[2](
            received[0], {'publisher_gid': GID} if info is None else info)

    state.reply = reply
    return state


def test_query_nonblocking_one_outstanding_and_echo_no_stamp_rewrite(pair):
    with pair.open() as tick:
        assert not tick() and not tick()
        assert pair.pub.publish.call_count == 1
        expected = pair.runtime._probe
        assert tuple(pair.pub.publish.call_args.args[0].data[1:]) == (
            expected.seq, expected.wall_ns, expected.steady_ns)
        pair.reply(info={'publication_sequence_number': 1})
        assert pair.runtime._probe is None and tick()
        assert pair.runtime._link.oldest_ns(pair.clock.time_ns(), pair.now) == expected.steady_ns
        pair.now = expected.steady_ns + 50*MS
        assert tick()
        assert pair.pub.publish.call_count == 2
        pair.reply()
        assert tick()
        pair.runtime.owner.halt.assert_not_called()
    pair.node.destroy_subscription.assert_called_once_with(pair.sub)
    pair.node.destroy_publisher.assert_called_once_with(pair.pub)


@pytest.mark.parametrize('field', range(8))
def test_corrupt_challenge_or_peer_time_holds_owner(pair, field):
    with pair.open() as tick:
        tick()
        with pytest.raises(ValueError):
            pair.reply(lambda data: data.__setitem__(field, 0))
        pair.runtime.owner.halt.assert_called()
        with pytest.raises(ValueError):
            tick()


@pytest.mark.parametrize('fault', ['gid', 'publisher', 'multiple', 'duplicate', 'short',
                                   'clock_step', 'lost', 'timeout', 'stale_last'])
def test_unsafe_echo_or_missed_deadline_halts_before_accepting_more_probes(pair, fault):
    with pair.open() as tick:
        tick()
        if fault in ('duplicate', 'stale_last'):
            pair.reply()
        with pytest.raises((ValueError, TimeoutError)):
            if fault == 'gid':
                pair.reply(info={'publisher_gid': b'w'*16})
            elif fault == 'publisher':
                pair.endpoints[0].endpoint_gid = b'w'*16
                pair.reply()
            elif fault == 'multiple':
                pair.endpoints *= 2
                tick()
            elif fault == 'duplicate':
                pair.reply()
            elif fault == 'short':
                pair.reply(lambda data: data.pop())
            elif fault == 'clock_step':
                pair.reply(lambda data: data.__setitem__(7, data[5] + 5*MS))
            elif fault == 'lost':
                pair.sub.get_publisher_count.return_value = 0
                tick()
            else:
                pair.now = 10_180*MS
                tick()
        pair.runtime.owner.halt.assert_called()
        assert pair.pub.publish.call_count == 1


def test_discovery_never_starts_a_probe_before_both_topics_match(pair):
    pair.pub.get_subscription_count.return_value = 0
    with pair.open() as tick:
        assert not tick()
        pair.pub.publish.assert_not_called()
        pair.now += 10_000*MS
        with pytest.raises(TimeoutError):
            tick()
        pair.runtime.owner.halt.assert_called()


def test_pc_echo_uses_existing_wire_format_without_diagnostic_domain(monkeypatch, pair):
    import sys
    from . import direct_clock

    ros = Mock()
    ros.init.return_value = None  # rclpy Jazzy
    ros.create_node.return_value = pair.node
    query = [1, 2, 3, 4]
    ros.spin.side_effect = lambda node: node.create_subscription.call_args.args[2](
        Msg(data=query), {})
    monkeypatch.setitem(sys.modules, 'rclpy', ros)
    monkeypatch.setattr(sys, 'argv', ['direct_clock', 'echo'])
    monkeypatch.setattr(direct_clock, 'check_env', Mock())
    direct_clock.main()
    assert list(pair.pub.publish.call_args.args[0].data) == (
        query + [pair.clock.time_ns(), pair.now] * 2)
    pair.node.destroy_node.assert_called_once()
    ros.try_shutdown.assert_called_once()
