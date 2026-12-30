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


def wifi_pair(pair):
    from . import direct_clock
    return direct_clock.direct_clock(pair.node, pair.runtime, GID, wifi=True)


def test_wifi_loss_retries_the_original_and_ages_from_first_send(pair):
    from rclpy.qos import ReliabilityPolicy
    first = pair.now
    with wifi_pair(pair) as tick:
        tick()
        _, query, qos = pair.node.create_publisher.call_args.args
        assert query == '/moveit_clock/wifi/query'
        assert qos.reliability == ReliabilityPolicy.BEST_EFFORT
        for ms in (24, 25, 26, 50, 51, 80, 105, 130, 179):
            pair.now = first + ms*MS
            assert not tick()
        calls = pair.pub.publish.call_args_list
        assert len(calls) == 3
        assert all(c.args[0].data == calls[0].args[0].data for c in calls)
        assert pair.runtime._sequence == 1 and pair.runtime._probe.steady_ns == first
        pair.now += MS
        with pytest.raises(TimeoutError):
            tick()
        pair.runtime.owner.halt.assert_called()


def test_wifi_response_cache_keeps_the_first_pc_stamp_and_rejects_changes(pair):
    from .direct_clock import WifiEcho
    cache = WifiEcho()
    data = (55, 1, 10, 11)
    pair.now = 13
    wall = pair.clock.time_ns()
    first = cache.reply(data, wall, 13)
    assert tuple(first.data[:6]) == data+(wall, 13)
    assert tuple(cache.reply(data, wall+7, 20).data) == tuple(first.data)
    with pytest.raises(ValueError):
        cache.reply((55, 1, 99, 101), 22, 24)
    with pytest.raises(ValueError):
        cache.reply((54, 2, 21, 22), 23, 24)


def test_wifi_duplicate_allowed_only_after_retry_and_never_refreshes_age(pair):
    first = pair.now
    with wifi_pair(pair) as tick:
        tick()
        pair.now += 25*MS
        tick()
        data = tuple(pair.pub.publish.call_args.args[0].data)
        reply = Msg(data=[*data, pair.clock.time_ns(), pair.now,
                          pair.clock.time_ns(), pair.now])
        receive = pair.node.create_subscription.call_args.args[2]
        pair.now += MS
        receive(reply, {'publisher_gid': GID})
        pair.now += 25*MS
        tick()
        receive(reply, {'publisher_gid': GID})
        assert pair.runtime._probe.seq == 2
        assert pair.runtime._link.oldest_ns(pair.clock.time_ns(), pair.now) == first
        with pytest.raises(ValueError):
            receive(reply, {'publisher_gid': GID})
        pair.runtime.owner.halt.assert_called()


@pytest.mark.parametrize('fault', ['late', 'source', 'changed', 'unexpected', 'previous'])
def test_wifi_no_false_freshness_or_duplicate_exception(pair, fault):
    with wifi_pair(pair) as tick:
        first = pair.now
        tick()
        if fault != 'unexpected':
            pair.now += 25*MS
            tick()
        data = tuple(pair.pub.publish.call_args.args[0].data)
        reply = Msg(data=[*data, pair.clock.time_ns(), pair.now,
                          pair.clock.time_ns(), pair.now])
        receive = pair.node.create_subscription.call_args.args[2]
        pair.now += MS
        receive(reply, {'publisher_gid': GID})
        if fault == 'changed':
            reply.data[6] += 1
        if fault == 'previous':
            pair.now = first + 50*MS
            tick()
            data = tuple(pair.pub.publish.call_args.args[0].data)
            reply = Msg(data=[*data, pair.clock.time_ns(), pair.now,
                              pair.clock.time_ns(), pair.now])
        if fault in ('late', 'previous'):
            pair.now = first + 180*MS
        with pytest.raises((ValueError, TimeoutError)):
            receive(reply, {'publisher_gid': b'x'*16 if fault == 'source' else GID})
        pair.runtime.owner.halt.assert_called()


def test_wifi_cache_only_accepts_two_original_copies_and_no_late_replay(pair):
    from .direct_clock import WifiEcho
    cache = WifiEcho()
    key = (12, 1, 100, 77)
    pair.now = 80
    wall = pair.clock.time_ns()
    for i in range(3):
        assert tuple(cache.reply(key, wall+i, 80+i).data[:6]) == key+(wall, 80)
    with pytest.raises(ValueError):
        cache.reply(key, wall+5, 85)
    new = (12, 2, 150, 127)
    pair.now += 50
    assert tuple(cache.reply(new, wall+50, 130).data[:6]) == new+(wall+50, 130)
    with pytest.raises(ValueError):
        cache.reply(key, 155, 131)
    with pytest.raises(ValueError):
        cache.reply(new, wall+50+180*MS, 130+180*MS)


def test_wifi_rejects_unspecified_mode(pair):
    from .direct_clock import direct_clock
    with pytest.raises(ValueError, match='wifi'):
        with direct_clock(pair.node, pair.runtime, GID, wifi='false'):
            pytest.fail('ambiguous mode accepted')


@pytest.mark.parametrize('wall_delta,steady_delta', [
    (30*MS, 25*MS), (20*MS, 25*MS), (-1, 1), (1, -1)])
def test_wifi_cache_rejects_pc_step_even_when_first_reply_was_lost(pair, wall_delta, steady_delta):
    from .direct_clock import WifiEcho
    key = (10, 1, 123, 456)
    cache = WifiEcho()
    wall = pair.clock.time_ns()
    cache.reply(key, wall, pair.now)
    with pytest.raises(ValueError):
        cache.reply(key, wall+wall_delta, pair.now+steady_delta)


def test_new_leg_needs_new_wifi_echo_and_gid(pair):
    from .direct_clock import WifiEcho
    cache = WifiEcho()
    wall = pair.clock.time_ns()
    cache.reply((10, 1, 100, 100), wall, pair.now)
    with pytest.raises(ValueError):
        cache.reply((11, 1, 200, 200), wall, pair.now)
    assert WifiEcho().reply((11, 1, 200, 200), wall, pair.now).data[0] == 11
    with wifi_pair(pair) as tick:
        pair.endpoints[0].endpoint_gid = b'f'*16
        with pytest.raises(ValueError):
            tick()
        pair.runtime.owner.halt.assert_called()
