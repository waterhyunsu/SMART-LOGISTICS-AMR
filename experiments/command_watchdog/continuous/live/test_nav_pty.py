"""Opt-in Jazzy integration. Only virtual serial endpoints and private test topics."""
import math
import os
import select
import socket
import struct
import subprocess
import threading
import time
from uuid import uuid4

import pytest

from experiments.command_watchdog.mock_opencr import MockOpenCR
from experiments.imu_drift.ros_node import ExactPairs
from experiments.imu_drift.yaw import heading
from experiments.classroom_prep.real_field.budget_bench import LegBudget, estimate
from experiments.classroom_prep.real_field.local_watchdog import LocalWatchdog
from experiments.classroom_prep.real_field.planned_driver import Binding, Heartbeat


def wait_for(condition, seconds=5):
    until = time.monotonic() + seconds
    while not condition():
        if time.monotonic() >= until:
            raise TimeoutError("bench event missing")
        time.sleep(.005)


def trial(binary, b, capture, case):
    from rclpy.action import ActionClient
    from nav2_msgs.action import ComputePathToPose, NavigateToPose
    from action_msgs.msg import GoalStatus
    from experiments.classroom_prep.real_field.bench_continuous import POINTS
    from sensor_msgs.msg import Imu, JointState
    from nav_msgs.msg import Odometry
    from experiments.classroom_prep.real_field.plan_pair import _pose

    node = b.node
    pub = node.create_publisher(Imu, 'moveit/imu_corrected', 5)
    pairs = ExactPairs(pub.publish, lambda: node.get_clock().now().nanoseconds)
    samples = []
    subscriptions = [node.create_subscription(Imu, 'imu', pairs.on_imu, 5),
                     node.create_subscription(JointState, 'joint_states', pairs.on_joints, 5),
                     node.create_subscription(Odometry, 'odom', samples.append, 5)]
    client = ActionClient(node, NavigateToPose, 'navigate_to_pose')
    assert client.wait_for_server(timeout_sec=3.)
    req = NavigateToPose.Goal()
    req.pose = _pose(POINTS["S1"], node.get_clock().now().to_msg())
    planner = ActionClient(node, ComputePathToPose, 'compute_path_to_pose')
    assert planner.wait_for_server(timeout_sec=3.)
    preview = ComputePathToPose.Goal(goal=req.pose, planner_id='GridBased')
    pending = planner.send_goal_async(preview)
    wait_for(pending.done)
    assert pending.result().accepted
    plan = bytes(pending.result().goal_id.uuid).hex()
    path = pending.result().get_result_async()
    wait_for(path.done)
    assert path.result().status == GoalStatus.STATUS_SUCCEEDED
    poses = path.result().result.path.poses
    assert [(p.pose.position.x, p.pose.position.y) for p in poses] == [
        POINTS['HOME'][:2], POINTS['S1'][:2]]
    planner.destroy()
    sent = client.send_goal_async(req)
    wait_for(sent.done)
    handle = sent.result()
    assert handle.accepted and capture.started.wait(3)
    goal = bytes(handle.goal_id.uuid).hex()
    assert len(capture.seen) == 1 and goal not in capture.seen
    assert plan != goal and plan not in capture.seen
    result = handle.get_result_async()
    host, peer = socket.socketpair(type=socket.SOCK_SEQPACKET)
    grants, remote = socket.socketpair(type=socket.SOCK_SEQPACKET)
    args = [binary, node.get_namespace(), goal, plan, str(remote.fileno())]
    with MockOpenCR(waffle_geometry=True) as board, host, peer, grants, remote, subprocess.Popen(
            args, pass_fds=(remote.fileno(),), stdin=board._slave, stdout=peer,
            stderr=subprocess.PIPE, bufsize=0) as process:
        peer.close()
        remote.close()
        port = LocalWatchdog(host, mode='BENCH')
        try:
            while True:
                assert select.select([process.stderr], [], [], 6)[0]
                line = process.stderr.readline().strip()
                assert line and line.startswith((b'[INFO]', b'READY ')), line
                if line.startswith(b'READY '):
                    break
            gid = bytes.fromhex(line.decode().split()[1])
            endpoints = node.get_publishers_info_by_topic('navigate_to_pose/_action/status')
            assert len(endpoints) == 1 and bytes(endpoints[0].endpoint_gid) == gid
            binding = Binding(LegBudget(goal, plan, 'synthetic', 1.2, *estimate(1.2),
                                        time.monotonic()), gid)
            assert port.bind(binding)
            previous = time.monotonic()
            for seq in range(1, 71):
                started = time.monotonic()
                gap = started - previous
                previous = started
                # Slow stationary drift for >2 s, then keep the yaw fixed in motion.
                yaw = max(0, min(seq, 65) - 3) * .00004
                struct.pack_into('<ffff', board._memory, 96, math.cos(yaw/2), 0., 0.,
                                 math.sin(yaw/2))
                if seq == 66:
                    assert pairs.state.still and pairs.state.offset < -1.e-5
                    assert heading(samples[-1].pose.pose.orientation) == pytest.approx(
                        yaw + pairs.state.offset, abs=1.e-5)
                if (seq == 66 and case != 'no_grant') or (seq == 69 and case == 'duplicate'):
                    key = uuid4().hex if case == 'wrong' else goal
                    stamp = time.monotonic_ns() - (150000000 if case == 'stale' else 0)
                    approved = uuid4().hex if case == 'wrong_plan' else plan
                    grants.sendall(f'{key} {approved} {stamp}'.encode())
                report = port.exchange(Heartbeat(binding, seq, time.monotonic(), 1.2, (0., 0.)))
                if ((seq == 66 and case in ('wrong', 'wrong_plan', 'stale')) or
                        (seq == 68 and case == 'no_grant') or
                        (seq == 69 and case == 'duplicate')):
                    assert report is None and process.wait(timeout=3) == 3
                    break
                elapsed = time.monotonic() - started
                assert report and report.seq == seq, (
                    seq, gap, elapsed, pairs.drops, len(samples), board.commands[-3:])
                # Count work inside the 35 ms tick. Never queue catch-up heartbeats.
                time.sleep(max(.001, .035 - elapsed))
            else:
                port.revoke(goal)
                for seq in range(71, 80):
                    time.sleep(.03)
                    stopped = port.stopped(binding, seq)
                    assert stopped
                    if stopped.state == 'confirmed':
                        break
                assert port.release(binding) and process.wait(timeout=3) == 0
            assert not pairs.state.fault and not pairs.drops
            assert samples and board.commands[-1][1:] == (0, 0)
            assert any(v or w for _, v, w in board.commands) == (case in ('ok', 'duplicate'))
            if case == 'ok':
                assert samples[-1].pose.pose.position.x > 0
        finally:
            port.close()
            if process.poll() is None:
                process.wait(timeout=3)
            if process.returncode:
                print(process.stderr.read().decode()[-500:])
    cancel = handle.cancel_goal_async()
    wait_for(cancel.done)
    wait_for(result.done)
    assert result.result().status == GoalStatus.STATUS_CANCELED
    assert capture.canceled == capture.seen
    client.destroy()
    for sub in subscriptions:
        node.destroy_subscription(sub)
    node.destroy_publisher(pub)
    # The publisher can disappear before DDS removes the two process nodes.
    # Wait only for our exited child's names in this namespace. The outer
    # bench still rejects unexpected nodes, domains and velocity publishers.
    owned = {(name, node.get_namespace()) for name in ('pump_pty', 'pump_odom')}
    wait_for(lambda: not node.count_publishers('virtual_twist') and
             owned.isdisjoint(node.get_node_names_and_namespaces()))


@pytest.mark.parametrize('case', ['ok', 'no_grant', 'wrong', 'wrong_plan', 'stale', 'duplicate'])
def test_nav_pty(case):
    binary = os.getenv('MOVEIT_NAV_PTY')
    if not binary:
        pytest.skip('requires isolated nav_pty build')
    from experiments.classroom_prep.real_field.bench_continuous import Capture, _preview
    from experiments.classroom_prep.real_field.bench_navigator import bench
    from rclpy.executors import SingleThreadedExecutor
    capture = Capture()
    with bench(child=capture, preview=_preview) as b:
        executor = SingleThreadedExecutor()
        executor.add_node(b.node)
        thread = threading.Thread(target=executor.spin, daemon=True)
        thread.start()
        try:
            trial(binary, b, capture, case)
        finally:
            capture.finish.set()
            executor.shutdown(timeout_sec=2)
            thread.join(timeout=3)
