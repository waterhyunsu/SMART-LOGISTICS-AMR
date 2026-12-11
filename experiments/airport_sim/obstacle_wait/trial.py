"""Run one obstruction case against a fresh, isolated airport launch."""
import argparse
import json
import math
from pathlib import Path
import subprocess
from uuid import uuid4

from gz.transport13 import Node as Gazebo
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.entity_pb2 import Entity
import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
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
    summary = {}
    goal = None
    try:
        initialize(node, dict(x=0., y=0., yaw=0.))
        action = ActionClient(node, NavigateToPose, 'navigate_to_pose')
        wait(node, action.server_is_ready, 20, 'navigator unavailable')
        pending = action.send_goal_async(NavigateToPose.Goal(pose=pose(2.0, 0., 0.)))
        wait(node, pending.done, 8, 'goal acknowledgement')
        goal = pending.result()
        assert goal.accepted
        result = goal.get_result_async()

        def until(predicate, timeout=40):
            wait(node, lambda: predicate() or result.done(), timeout, 'scenario timeout')
            if not predicate():
                raise RuntimeError(f'premature navigation result {result.result()}')

        until(lambda: samples and samples[-1][1] > .32)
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
        if case == 'cancel':
            until(lambda: GoalStatus.STATUS_EXECUTING in statuses['backup'].values())
            cancel = goal.cancel_goal_async()
            wait(node, cancel.done, 8, 'cancel acknowledgement')
            assert cancel.result().goals_canceling
            wait(node, result.done, 8, 'navigation cancellation')
            assert result.result().status == GoalStatus.STATUS_CANCELED
            wait(node, lambda: GoalStatus.STATUS_CANCELED in statuses['backup'].values(),
                 5, 'backup did not cancel')
            opened = now()
            events.append([opened, 'open'])
            rpc(gz, 'remove', Entity(name='front_block', type=Entity.MODEL))
            wait(node, lambda: now() > opened+6, 15, 'stop observation timeout')
            check_still([p for p in samples if opened+.35 <= p[0] <= opened+5.9], 5.4)
            assert len(statuses['backup']) == 1
            summary = dict(status='CANCELED', held_after_open_s=now()-opened)
            print(json.dumps(summary, indent=2))
            return
        if case == 'retreat':
            until(lambda: GoalStatus.STATUS_SUCCEEDED in statuses['backup'].values())
        if case == 'hold':
            until(lambda: now() > start+10)
            check_still([p for p in samples if start+.35 <= p[0] <= start+9.8], 9.0)
        backups = len(statuses['backup'])
        assert backups == int(case == 'retreat'), backups
        if backups:
            retreat = stationary[-1][1] - samples[-1][1]
            assert .11 <= retreat <= .22, retreat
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
        events.append([opened, 'open'])
        rpc(gz, 'remove', Entity(name='front_block', type=Entity.MODEL))
        wait(node, result.done, 65, 'same goal did not finish')
        assert result.result().status == GoalStatus.STATUS_SUCCEEDED, result.result()
        assert math.hypot(samples[-1][1]-2., samples[-1][2]) < .25
        assert len(statuses['backup']) == backups
        assert any(e[1] == 'compute_path_to_pose' and e[0] >= opened and
                   e[3] == GoalStatus.STATUS_SUCCEEDED for e in events)
        summary = dict(status='SUCCEEDED', backups=backups, reverse_m=retreat,
                       wait_to_open_s=opened-start, final_error_m=math.hypot(samples[-1][1]-2., samples[-1][2]))
        print(json.dumps(summary, indent=2))
    finally:
        output.write_text(json.dumps(dict(case=case, goal=bytes(goal.goal_id.uuid).hex() if goal else None,
                                          summary=summary, events=events, poses=samples)))
        try:
            if summary:
                shutdown_navigation(node, trial_id)
        finally:
            node.destroy_node()
            rclpy.shutdown()


def check_still(poses, duration):
    assert len(poses) >= 10 and poses[-1][0]-poses[0][0] >= duration
    assert max(b[0]-a[0] for a,b in zip(poses, poses[1:])) < .25
    assert max(math.hypot(p[1]-poses[0][1], p[2]-poses[0][2]) for p in poses) < .025
    assert max(abs(math.remainder(p[3]-poses[0][3], 2*math.pi)) for p in poses) < .05


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('case', choices=('clear', 'retreat', 'hold', 'cancel'))
    parser.add_argument('directory', type=Path, help='new evidence directory for this trial')
    args = parser.parse_args()
    if not __debug__:
        parser.error('Run without Python optimization so trial assertions are enabled')
    require_airport_sim()
    with reserve_trial():
        args.directory.mkdir(parents=True, exist_ok=False)
        trial_id = uuid4().hex
        launch = Path(__file__).resolve().parents[1] / 'airport.launch.py'
        with (args.directory / 'launch.log').open('x') as log:
            process = subprocess.Popen(['ros2', 'launch', str(launch), f'trial_id:={trial_id}',
                                        'obstacle_wait:=true', 'trial_corridor:=true'],
                                       stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            try:
                run(args.case, args.directory / 'trace.json', trial_id)
            finally:
                stop(process)
