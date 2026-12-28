"""Trusted CDR replay only. No DDS participants."""
import json
from pathlib import Path
import struct
import subprocess

import pytest

cdr = pytest.importorskip('rclpy.serialization')
sensor = pytest.importorskip('sensor_msgs.msg')


@pytest.fixture(scope='module')
def audit(tmp_path_factory):
    prefix = Path('/opt/ros/jazzy')
    exe = tmp_path_factory.mktemp('scan') / 'audit'
    subprocess.run(['g++', '-std=c++17', '-Wall', '-Wextra', '-Werror',
                    *(f'-isystem{p}' for p in sorted((prefix/'include').iterdir()) if p.is_dir()),
                    Path(__file__).with_name('scan_audit.cpp'), f'-L{prefix}/lib', '-lrclcpp',
                    '-lsensor_msgs__rosidl_typesupport_cpp', '-lrcutils', '-o', exe], check=True)

    def replay(data):
        return subprocess.run([exe], input=data, capture_output=True, timeout=5)
    return replay


def record(ns, value=1., frame='base_scan'):
    message = sensor.LaserScan()
    message.header.frame_id = frame
    message.header.stamp.sec = 3
    message.header.stamp.nanosec = ns
    message.range_min = .16
    message.range_max = 6.
    message.angle_increment = .0174532925
    message.angle_max = 359 * message.angle_increment
    message.ranges = [value] + [1.]*359
    payload = cdr.serialize_message(message)
    return struct.pack('<I', len(payload)) + payload


def test_replay_keeps_subminimum(audit):
    result = audit(record(1, .155)+record(2)+record(3, .30)+record(5, float('inf')))
    assert result.returncode == 0
    assert json.loads(result.stdout) == dict(motion_authorized=False, frames=4, near_frames=2,
                                             points=2, longest_without_hit=1, max_gap_ns=2)


def test_reject_unordered_or_truncated(audit):
    for data in (b'', record(5) + record(4), record(1) * 2, record(1)[:-1],
                 record(1, frame='odom'), b'\\xff'*4):
        result = audit(data)
        assert result.returncode == 2 and not result.stdout
