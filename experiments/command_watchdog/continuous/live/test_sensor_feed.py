"""Jazzy serialization and local packet limits, without a ROS node or a device."""
from array import array
import socket

import pytest

from experiments.command_watchdog.continuous.live import sensor_feed as feed

cdr = pytest.importorskip('rclpy.serialization')
GID = bytes(range(16))
SEQ = 0x0102030405060708


def packet(topic, body, gid=GID, seq=SEQ):
    return topic.encode() + b'\0' + gid + seq.to_bytes(8, 'little') + body


@pytest.mark.parametrize('topic', ['/amcl_pose', feed.GRID, '/odom'])
def test_original_take(topic):
    kinds = feed.types()
    msg = kinds[topic]()
    msg.header.frame_id = 'map'
    msg.header.stamp.sec = 123
    msg.header.stamp.nanosec = 456
    if topic == feed.GRID:
        count = feed.GRID_LIMIT - len(cdr.serialize_message(msg))
        msg.data = array('b', [-1]) * count
        msg.data[-1] = 100
    elif topic == '/amcl_pose':
        msg.pose.pose.position.x = 2.5
        msg.pose.covariance[35] = .03
    body = cdr.serialize_message(msg)
    if topic == feed.GRID:
        assert len(body) == 128 * 1024
    received = []

    def callback(*row):
        received.append(row)

    rx, tx = socket.socketpair(type=socket.SOCK_SEQPACKET)
    with rx, tx:
        tx.sendall(packet(topic, body))
        assert feed.receive(rx, kinds, callback)
        assert not feed.receive(rx, kinds, callback)
    assert received == [(topic, msg, GID, SEQ)]


@pytest.mark.parametrize('wire', [
    packet('/scan', b'x' * (16 * 1024 + 1)),
    packet('/amcl_pose', b'x' * (16 * 1024 + 1)),
    packet(feed.GRID, b'x' * (128 * 1024 + 1)),
    packet(feed.GRID, b'x' * (128 * 1024 + 100)),
    packet('/amcl_pose', b'x', gid=bytes(16)),
    packet('/amcl_pose', b'x', seq=0),
    packet(feed.GRID, b'x', seq=2**64-1),
    packet('/map', b'x'),
], ids=['large_scan', 'large_pose', 'large_grid', 'truncated', 'gid', 'zero', 'unknown', 'map'])
def test_reject_before_decode(wire, monkeypatch):
    monkeypatch.setattr(cdr, 'deserialize_message', lambda *_: pytest.fail('decoded invalid packet'))
    rx, tx = socket.socketpair(type=socket.SOCK_SEQPACKET)
    with rx, tx:
        tx.sendall(wire)
        with pytest.raises(ValueError):
            feed.receive(rx, feed.types(), lambda *_: pytest.fail('unexpected take'))
