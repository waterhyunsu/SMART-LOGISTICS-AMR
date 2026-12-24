"""Opt-in Jazzy smoother only. No controller, bridge, robot or shared topics.

Source /opt/ros/jazzy/setup.bash in a fresh terminal, then from the repo root:
MOVEIT_TEST_SMOOTHER_STAMP=1 python3 -m pytest -qs experiments/nav2_guard_sim/test_smoother_stamp.py
"""
import math
import os
from pathlib import Path
import signal
import subprocess
from time import monotonic
from uuid import uuid4

import pytest


def _measure(timeout):
    import rclpy
    from ament_index_python.packages import get_package_prefix
    from geometry_msgs.msg import TwistStamped
    from lifecycle_msgs.msg import Transition
    from lifecycle_msgs.srv import ChangeState

    ns = '/stamp_probe_' + uuid4().hex
    request, response = ns + '/synthetic_request', ns + '/sampled_response'
    probe = rclpy.create_node('probe', namespace=ns, use_global_arguments=False)
    process = None
    received, sent, outputs = [], [], []

    def wait(done, seconds=4.):
        until = monotonic() + seconds
        while not done():
            if monotonic() >= until or (process and process.poll() is not None):
                pytest.fail(f'smoother probe timeout ({len(received)} inputs, {len(outputs)} outputs)')
            rclpy.spin_once(probe, timeout_sec=.01)

    def transition(code):
        change = ChangeState.Request()
        change.transition.id = code
        future = client.call_async(change)
        wait(future.done)
        assert future.result().success

    def read(msg):
        stamp = msg.header.stamp
        return stamp.sec * 10**9 + stamp.nanosec, msg.twist.angular.z

    def check_graph():
        assert sorted(probe.get_node_names_and_namespaces()) == [('probe', ns), ('smoother', ns)]
        assert probe.count_publishers(request) == probe.count_publishers(response) == 1
        assert probe.count_subscribers(request) == 2 and probe.count_subscribers(response) == 1
        for topic, types in probe.get_topic_names_and_types():
            if 'geometry_msgs/msg/TwistStamped' in types or 'geometry_msgs/msg/Twist' in types:
                assert topic in (request, response)

    def send(value):
        check_graph()
        msg = TwistStamped()
        msg.twist.angular.z = value
        msg.header.stamp = probe.get_clock().now().to_msg()
        sent.append(read(msg))
        pub.publish(msg)

    try:
        for _ in range(15):
            rclpy.spin_once(probe, timeout_sec=.05)
        assert probe.get_node_names_and_namespaces() == [('probe', ns)], 'domain 97 busy'
        exe = Path(get_package_prefix('nav2_velocity_smoother')) / 'lib' / 'nav2_velocity_smoother'
        process = subprocess.Popen([
            str(exe / 'velocity_smoother'), '--ros-args', '-r', '__ns:=' + ns,
            '-r', '__node:=smoother', '-r', 'cmd_vel:=' + request,
            '-r', 'cmd_vel_smoothed:=' + response, '-r', '/bond:=' + ns + '/probe_bond',
            '-p', 'enable_stamped_cmd_vel:=true', '-p', 'feedback:=OPEN_LOOP',
            '-p', 'smoothing_frequency:=20.0', '-p', 'max_accel:=[0.5, 0.0, 1.0]',
            '-p', 'max_decel:=[-0.5, 0.0, -1.0]', '-p', f'velocity_timeout:={timeout}',
            '-p', 'stamp_smoothed_velocity_with_smoothing_time:=false', '--log-level', 'warn'])
        client = probe.create_client(ChangeState, ns + '/smoother/change_state')
        wait(client.service_is_ready)
        transition(Transition.TRANSITION_CONFIGURE)
        pub = probe.create_publisher(TwistStamped, request, 20)
        probe.create_subscription(TwistStamped, request, lambda m: received.append(read(m)), 20)
        probe.create_subscription(TwistStamped, response,
                                  lambda m: outputs.append((*read(m), monotonic())), 20)
        transition(Transition.TRANSITION_ACTIVATE)
        wait(lambda: pub.get_subscription_count() == 2 and probe.count_publishers(response) == 1)
        for _ in range(60):
            send(.5)
            until = monotonic() + .03
            wait(lambda: monotonic() >= until)
            if outputs and outputs[-1][1] == .5:
                break
        assert outputs and outputs[-1][1] == .5
        outputs.clear()
        started = monotonic()
        send(0.)
        zero_stamp = sent[-1][0]
        wait(lambda: outputs and outputs[-1][1] == 0. and received == sent)
        until = monotonic() + .2
        wait(lambda: monotonic() >= until)
        check_graph()
        zero_inputs = [i for i, (_, value) in enumerate(received) if value == 0.]
        assert received == sent and len(zero_inputs) == 1
        after_zero = len(received) - 1 - zero_inputs[0]
        assert after_zero == 0
        # An in-flight callback can precede the first response to the zero.
        tail = [row for row in outputs if row[0] >= zero_stamp]
        first = next(row for row in tail if row[0] > zero_stamp)
        zero = next(row for row in tail if row[1] == 0.)
        assert tail[0][0] == zero_stamp
        # At .4 s the next smoother tick may already be effectively stopped.
        # Keep floating residues distinct from an exact zero message.
        if timeout == .2:
            assert first[1] > 1e-9
        speed, previous_stamp = .5, zero_stamp
        for stamp, value, _ in tail:
            assert stamp >= previous_stamp
            assert math.isclose(value, max(0., speed - .05), abs_tol=1e-9)
            speed, previous_stamp = value, stamp
        delay = (first[0] - zero_stamp) * 1e-9
        print(f'timeout={timeout}s first_header_ms={delay*1000:.2f} '
              f'first_receipt_ms={(first[2]-started)*1000:.2f} omega={first[1]:.6g} '
              f'exact_zero_ms={(zero[2]-started)*1000:.2f} '
              f'zero_inputs={len(zero_inputs)} inputs_after_zero={after_zero} '
              f'distinct_new_stamps={len({s for s, _, _ in tail if s > zero_stamp})} '
              f'changed_above_1e-9={sum(s > zero_stamp and v > 1e-9 for s, v, _ in tail)} '
              f'changed_nonzero={sum(s > zero_stamp and v > 0. for s, v, _ in tail)}')
        assert timeout <= delay < timeout + .1
        transition(Transition.TRANSITION_DEACTIVATE)
        transition(Transition.TRANSITION_CLEANUP)
        return delay
    finally:
        if process is not None and process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=4)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=3)
        probe.destroy_node()
        if process is not None:
            assert process.returncode == 0


@pytest.mark.skipif(os.getenv('MOVEIT_TEST_SMOOTHER_STAMP') != '1',
                    reason='opt-in isolated Jazzy component measurement')
def test_timeout_changes_output_stamp_during_deceleration(tmp_path, monkeypatch):
    assert os.getenv('ROS_DISTRO') == 'jazzy'
    for key in ('ROS_STATIC_PEERS', 'ROS_DISCOVERY_SERVER', 'ROS_DISCOVERY_SERVER_LIST',
                'ROS_LOCALHOST_ONLY', 'ROS_SUPER_CLIENT', 'ROS_NAMESPACE', 'ROS_REMAP_ARGS',
                'FASTDDS_ENVIRONMENT_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE',
                'FASTRTPS_DEFAULT_PROFILES_FILE'):
        monkeypatch.delenv(key, raising=False)
    for key, value in dict(ROS_DOMAIN_ID='97', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
                           RMW_IMPLEMENTATION='rmw_fastrtps_cpp', SKIP_DEFAULT_XML='1',
                           ROS_HOME=str(tmp_path), ROS_LOG_DIR=str(tmp_path)).items():
        monkeypatch.setenv(key, value)
    import rclpy
    assert not rclpy.ok(), 'use a fresh process'
    rclpy.init(args=[])
    try:
        short = _measure(.2)
        long = _measure(.4)
        assert long - short == pytest.approx(.2, abs=.065)
    finally:
        rclpy.shutdown()
