"""Run one obstruction case against a fresh, isolated airport launch."""
import argparse
import json
import math
from pathlib import Path
import subprocess
import shlex
from uuid import uuid4

from gz.transport13 import Node as Gazebo
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.entity_pb2 import Entity
import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_action_status_default

from sim_environment import require_airport_sim
from run_case import reserve_trial, stop
from verify_airport import initialize, pose, shutdown_navigation, wait


def obstacle(gz, name, x, depth):
    geom = f'<geometry><box><size>{depth} 2.4 0.7</size></box></geometry>'
    sdf = (f'<sdf version="1.6"><model name="{name}"><static>true</static>'
           f'<pose>{x} 0 0.35 0 0 0</pose><link name="link">'
           f'<collision name="solid">{geom}</collision><visual name="face">{geom}</visual>'
           '</link></model></sdf>')
    rpc(gz, 'create', EntityFactory(sdf=sdf))


def rpc(gz, service, request):
    ok, reply = gz.request('/world/default/' + service, request, type(request), Boolean, 3000)
    if not ok or not reply.data:
        raise RuntimeError(f'Gazebo {service} failed')


# Jazzy's airport launch remaps behavior output to cmd_vel_nav; collision_monitor
# publishes the final, unstamped Twist consumed by the Gazebo bridge.
COMMAND_SOURCES = {'/cmd_vel_nav': 'behavior_server', '/cmd_vel': 'collision_monitor'}


def matched_command_sources(node, subscriptions):
    sources = {}
    for topic, subscription in subscriptions.items():
        endpoints = node.get_publishers_info_by_topic(topic)
        gids = {bytes(info.endpoint_gid).hex() for info in endpoints
                if info.node_name == COMMAND_SOURCES[topic] and info.node_namespace == '/'
                and info.topic_type == 'geometry_msgs/msg/Twist'}
        if not gids or subscription.get_publisher_count() < len(endpoints):
            return {}
        sources[topic] = sorted(gids)
    return sources


def check_backup_commands(commands, start, end, expect_reverse):
    result = {}
    for topic in COMMAND_SOURCES:
        records = commands[topic]
        assert all(math.isfinite(v) for _, v in records), f'{topic}: invalid velocity'
        assert any(t < start and v > 0 for t, v in records), f'{topic}: no forward input before wait'
        assert any(t > end and v > 0 for t, v in records), f'{topic}: no forward input after release'
        speeds = [v for t, v in records if start <= t <= end]
        reverse = sum(v < 0 for v in speeds)
        assert bool(reverse) == expect_reverse, f'{topic}: {reverse} reverse commands during recovery'
        result[topic] = dict(samples=len(speeds), reverse_samples=reverse, min_x_mps=min(speeds, default=None))
    return result


def run(case, output, trial_id):
    require_airport_sim()
    rclpy.init()
    node = rclpy.create_node('airport_obstruction_trial', parameter_overrides=[
        Parameter('use_sim_time', value=True)])
    gz = Gazebo()
    samples, events = [], []
    statuses = {k: {} for k in ('wait', 'backup', 'compute_path_to_pose')}
    def now():
        return node.get_clock().now().nanoseconds * 1e-9

    def observe(msg):
        p = msg.pose.pose
        stamp = msg.header.stamp
        samples.append([stamp.sec + stamp.nanosec*1e-9, p.position.x, p.position.y,
                        2*math.atan2(p.orientation.z, p.orientation.w)])

    def record(kind, msg):
        for item in msg.status_list:
            uid = bytes(item.goal_info.goal_id.uuid).hex()
            if statuses[kind].get(uid) != item.status:
                statuses[kind][uid] = item.status
                events.append([now(), kind, uid, item.status])

    node.create_subscription(Odometry, '/airport/world_odom', observe, 500)
    for kind in statuses:
        node.create_subscription(GoalStatusArray, f'/{kind}/_action/status',
                                 lambda msg, k=kind: record(k, msg), qos_profile_action_status_default)
    command_subs, commands, command_sources = {}, {}, {}
    if case in ('delayed_ack', 'retreat'):
        for topic in COMMAND_SOURCES:
            commands[topic] = []
            command_subs[topic] = node.create_subscription(
                Twist, topic, lambda msg, name=topic: commands[name].append([now(), msg.linear.x]), 500)
    summary = {}
    goal = None
    try:
        initialize(node, dict(x=0., y=0., yaw=0.))
        action = ActionClient(node, NavigateToPose, 'navigate_to_pose')
        wait(node, action.server_is_ready, 20, 'navigator unavailable')
        if command_subs:
            wait(node, lambda: matched_command_sources(node, command_subs), 15, 'velocity publishers not matched')
            command_sources = matched_command_sources(node, command_subs)
            assert command_sources, 'velocity publishers disconnected before dispatch'
        target_x = 2.9 if case == 'repeated' else 2.0
        pending = action.send_goal_async(NavigateToPose.Goal(pose=pose(target_x, 0., 0.)))
        wait(node, pending.done, 8, 'goal acknowledgement')
        goal = pending.result()
        assert goal.accepted
        result = goal.get_result_async()

        def until(predicate, timeout=40):
            wait(node, lambda: predicate() or result.done(), timeout, 'scenario timeout')
            if not predicate():
                raise RuntimeError(f'premature navigation result {result.result()}')

        until(lambda: samples and samples[-1][1] > .32)
        if case == 'repeated':
            repeated_gates(gz, samples, statuses, events, now, until, target_x)
            wait(node, result.done, 65, 'same goal did not finish after eight obstructions')
            assert result.result().status == GoalStatus.STATUS_SUCCEEDED, result.result()
            error = math.hypot(samples[-1][1] - target_x, samples[-1][2])
            assert error < .25 and not statuses['backup']
            summary = dict(status='SUCCEEDED', backups=0, waits=len(statuses['wait']),
                           target_x_m=target_x, final_error_m=error)
            print(json.dumps(summary, indent=2))
            return
        x = samples[-1][1]
        if case == 'hold':
            obstacle(gz, 'rear_block', x-.50, .12)
        obstacle(gz, 'front_block', x+.58, .16)
        events.append([now(), 'insert'])
        until(lambda: bool(statuses['wait']))
        start = now()
        until(lambda: now() > start + 1.6)
        stationary = [p for p in samples if start+.35 <= p[0] <= start+1.5]
        check_still(stationary, 1.0)
        if case != 'clear':
            until(lambda: GoalStatus.STATUS_SUCCEEDED in statuses['wait'].values())
            wait_end = next(e[0] for e in events if e[1] == 'wait' and e[3] == GoalStatus.STATUS_SUCCEEDED)
            assert wait_end - start >= 3.8
            until(lambda: any(e[1] == 'compute_path_to_pose' and e[0] >= wait_end and
                              e[3] == GoalStatus.STATUS_ABORTED for e in events))
        delayed_reverse = None
        if case == 'delayed_ack':
            until(lambda: GoalStatus.STATUS_ABORTED in statuses['backup'].values())
            ended = now()
            until(lambda: now() > ended + 1.5)
            interval = [p for p in samples if start + .35 <= p[0] <= now() - .1]
            check_still(interval, 4.)
            delayed_reverse = max(interval[0][1] - p[1] for p in interval)
            assert len(statuses['backup']) == 1
        if case == 'midrear':
            until(lambda: GoalStatus.STATUS_EXECUTING in statuses['backup'].values())
            # Insert only after world odometry confirms actual reverse motion.
            from_x = stationary[-1][1]
            until(lambda: from_x - samples[-1][1] > .025)
            rear_reference = samples[-1][1]
            obstacle(gz, 'late_rear_block', rear_reference - .46, .10)
            events.append([now(), 'rear_insert'])
            stopped_status = {GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED}
            until(lambda: bool(stopped_status.intersection(statuses['backup'].values())))
            stopped = now()
            until(lambda: now() >= stopped + 4)
            check_still([p for p in samples if stopped + .35 <= p[0] <= stopped + 3.95], 3.4)
            assert rear_reference - samples[-1][1] < .075
        if case == 'cancel':
            until(lambda: GoalStatus.STATUS_EXECUTING in statuses['backup'].values())
            until(lambda: stationary[-1][1] - samples[-1][1] > .025)
            events.append([now(), 'cancel_request'])
            cancel = goal.cancel_goal_async()
            wait(node, cancel.done, 8, 'cancel acknowledgement')
            assert cancel.result().goals_canceling
            wait(node, result.done, 8, 'navigation cancellation')
            assert result.result().status == GoalStatus.STATUS_CANCELED
            # The native cancel and the server observing permit revocation may race.
            terminal = {GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED}
            wait(node, lambda: bool(terminal.intersection(statuses['backup'].values())),
                 5, 'backup did not stop')
            opened = now()
            events.append([opened, 'open'])
            rpc(gz, 'remove', Entity(name='front_block', type=Entity.MODEL))
            wait(node, lambda: now() > opened+6, 15, 'stop observation timeout')
            check_still([p for p in samples if opened+.35 <= p[0] <= opened+5.9], 5.4)
            assert len(statuses['backup']) == 1
            summary = dict(status='CANCELED', backup_status=next(iter(statuses['backup'].values())),
                           held_after_open_s=now()-opened)
            print(json.dumps(summary, indent=2))
            return
        if case == 'retreat':
            until(lambda: GoalStatus.STATUS_SUCCEEDED in statuses['backup'].values())
        if case == 'hold':
            until(lambda: now() > start+10)
            check_still([p for p in samples if start+.35 <= p[0] <= start+9.8], 9.0)
        backups = len(statuses['backup'])
        assert backups == int(case in ('retreat', 'midrear', 'delayed_ack')), backups
        if delayed_reverse is not None:
            retreat = delayed_reverse
        elif backups:
            retreat = stationary[-1][1] - samples[-1][1]
            if case == 'retreat':
                assert .11 <= retreat <= .22, retreat
            else:
                assert .025 <= retreat < .15, retreat
        else:
            retreat = 0.
        if case == 'retreat':
            backup_end = now()
            until(lambda: now() > backup_end + 2.0)
            assert any(e[1] == 'compute_path_to_pose' and e[0] >= backup_end and
                       e[3] == GoalStatus.STATUS_ABORTED for e in events)
        if case == 'clear':
            assert now() - start < 4 and GoalStatus.STATUS_SUCCEEDED not in statuses['wait'].values()
        opened = now()
        if command_subs:
            assert command_sources == matched_command_sources(node, command_subs), 'velocity publishers changed during recovery'
        events.append([opened, 'open'])
        rpc(gz, 'remove', Entity(name='front_block', type=Entity.MODEL))
        wait(node, result.done, 65, 'same goal did not finish')
        assert result.result().status == GoalStatus.STATUS_SUCCEEDED, result.result()
        assert math.hypot(samples[-1][1]-2., samples[-1][2]) < .25
        assert len(statuses['backup']) == backups
        assert any(e[1] == 'compute_path_to_pose' and e[0] >= opened and
                   e[3] == GoalStatus.STATUS_SUCCEEDED for e in events)
        if case == 'clear':
            assert GoalStatus.STATUS_CANCELED in statuses['wait'].values()
        velocity_evidence = {}
        if command_subs:
            vstart = start + .35  # after the approach settles, well before the backup request
            observations = check_backup_commands(commands, vstart, opened, case == 'retreat')
            velocity_evidence['velocity_window'] = dict(start_s=vstart, end_s=opened, channels=observations)
        summary = dict(status='SUCCEEDED', backups=backups, reverse_m=retreat, **velocity_evidence,
                       wait_to_open_s=opened-start, final_error_m=math.hypot(samples[-1][1]-2., samples[-1][2]))
        print(json.dumps(summary, indent=2))
    finally:
        trace = dict(case=case, goal=bytes(goal.goal_id.uuid).hex() if goal else None,
                     summary=summary, events=events, poses=samples)
        if command_subs:
            trace.update(velocity_x=commands, velocity_source_gids=command_sources)
        output.write_text(json.dumps(trace))
        try:
            if summary:
                shutdown_navigation(node, trial_id)
        finally:
            node.destroy_node()
            rclpy.shutdown()


def repeated_gates(gz, samples, statuses, events, now, until, target_x):
    # Each closure follows verified forward motion after the previous release.
    # Keep the goal and all subsequent gates in the original mapped corridor.
    advance_to = .32
    for index in range(8):
        until(lambda: samples[-1][1] >= advance_to)
        x = samples[-1][1]
        gate_x = x + .55
        assert gate_x + .08 < target_x - .20, 'gate too close to goal'
        gate = f'front_{index + 1}'
        obstacle(gz, gate, gate_x, .16)
        events.append([now(), 'insert', gate, x, gate_x])
        until(lambda: len(statuses['wait']) == index + 1)
        start = now()
        until(lambda: now() >= start + 1.6)
        check_still([p for p in samples if start+.35 <= p[0] <= start+1.5], 1.0)
        advance_to = samples[-1][1] + .05
        opened = now()
        events.append([opened, 'open', gate])
        rpc(gz, 'remove', Entity(name=gate, type=Entity.MODEL))
        until(lambda: list(statuses['wait'].values()).count(GoalStatus.STATUS_CANCELED) == index + 1)
        until(lambda: any(e[1] == 'compute_path_to_pose' and e[3] == GoalStatus.STATUS_SUCCEEDED
                          and e[0] >= opened for e in events))
        assert not statuses['backup']


def check_still(poses, duration):
    assert len(poses) >= 10 and poses[-1][0]-poses[0][0] >= duration
    assert max(b[0]-a[0] for a,b in zip(poses, poses[1:])) < .25
    assert max(math.hypot(p[1]-poses[0][1], p[2]-poses[0][2]) for p in poses) < .025
    assert max(abs(math.remainder(p[3]-poses[0][3], 2*math.pi)) for p in poses) < .05


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('case', choices=('clear', 'retreat', 'hold', 'cancel', 'midrear', 'repeated', 'delayed_ack'))
    parser.add_argument('directory', type=Path, help='new evidence directory for this trial')
    parser.add_argument('--delay-probe', type=Path, help='test-only delayed BackUp acknowledgement library')
    args = parser.parse_args()
    prefix_args = []
    if args.case == 'delayed_ack':
        probe = args.delay_probe.resolve() if args.delay_probe is not None else None
        if probe is None or probe.name != 'libairport_test_delay_ack.so' or not probe.is_file():
            parser.error('delayed_ack requires --delay-probe with the built libairport_test_delay_ack.so')
        prefix_args = ['--launch-prefix', shlex.join(['env', f'LD_PRELOAD={probe}']),
                       '--launch-prefix-filter', '^behavior_server$']
    elif args.delay_probe is not None:
        parser.error('The delay probe applies only to the delayed_ack trial')
    if not __debug__:
        parser.error('Run without Python optimization so trial assertions are enabled')
    require_airport_sim()
    with reserve_trial():
        args.directory.mkdir(parents=True, exist_ok=False)
        trial_id = uuid4().hex
        launch = Path(__file__).resolve().parents[1] / 'airport.launch.py'
        with (args.directory / 'launch.log').open('x') as log:
            process = subprocess.Popen(['ros2', 'launch', *prefix_args, str(launch), f'trial_id:={trial_id}',
                                        'obstacle_wait:=true', 'trial_corridor:=true'],
                                       stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            try:
                run(args.case, args.directory / 'trace.json', trial_id)
            finally:
                stop(process)
        if args.case == 'delayed_ack':
            assert 'AIRPORT_TEST_BACKUP_ACK_DELAY_MS 250' in (args.directory / 'launch.log').read_text(), (
                'No delayed BackUp acknowledgement observed at behavior_server')
