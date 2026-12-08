"""Airport SIM only. Inject a missing bag during G8 navigation and audit recovery."""
import json
import math
import os
from pathlib import Path
import sys
from time import monotonic

from action_msgs.msg import GoalStatus, GoalStatusArray
from amr_navigation.gate1_mock import DNavigationNode
from mission_manager.navigation_services import NavigationServices
from mission_manager.node import MissionManager, NavigationObservation
from mission_manager.readiness import Readiness
from mission_manager.slot_topic import make_publisher
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_action_status_default
from rclpy.time import Time
from route_optimizer.cost_snapshot import load_snapshot
from unique_identifier_msgs.msg import UUID
from verify_airport import steps, wait

CANCEL = '/airport_sim/stop_bag_goal'


def check(condition, reason):
    if not condition:
        raise RuntimeError(reason)


def run_d(node):
    requested = set()

    def stop(message):
        gid = bytes(message.uuid).hex()
        record = node.disp.records.get(gid)
        if gid not in requested and record and record.state == 'ACTIVE' and node.disp.cancel(gid):
            requested.add(gid)

    node.create_subscription(UUID, CANCEL, stop, 1)
    rclpy.spin(node)


def trial(node, snapshot, output):
    state = node.state
    stop = node.create_publisher(UUID, CANCEL, 1)
    bridge = NavigationServices(node, request_stop=lambda gid: stop.publish(
        UUID(uuid=list(bytes.fromhex(gid)))))
    publish = make_publisher(node)
    beams = [False, False]
    node.create_timer(.05, lambda: publish(beams))
    poses, statuses, ids = [], {}, []

    def track(msg):
        pos = msg.pose.pose.position
        poses.append((Time.from_msg(msg.header.stamp).nanoseconds, (pos.x, pos.y)))

    def status(msg):
        for entry in msg.status_list:
            statuses[bytes(entry.goal_info.goal_id.uuid).hex()] = entry.status

    node.create_subscription(Odometry, '/airport/world_odom', track, 500)
    node.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status',
                             status, qos_profile_action_status_default)
    wait(node, lambda: poses and node.payload_ready() and stop.get_subscription_count() == 1
         and bridge.dispatch_client.service_is_ready() and bridge.lookup_client.service_is_ready()
         and node.optimizer.service_is_ready(), 45, 'Missing telemetry or services')
    check(not statuses and math.dist(poses[-1][1], (0, 0)) <= .25, 'Not a fresh SIM')
    revision, _, _ = load_snapshot(snapshot)
    points = json.loads(snapshot.read_text())['metadata']['waypoints']
    errors = {}
    node.register_jobs(steps(1, 'S4', 'G8'), 'HOME', revision)
    wait(node, lambda: state.active_version == 1, 20, 'Missing initial plan')

    def send(target, goal=None):
        goal = goal or node.claim_next_goal()
        check(goal and goal.waypoint_id == target and bridge.dispatch(goal), f'Dispatch {target}')
        ids.append(state.nav_goal_id)
        print(target, ids[-1], flush=True)
        return goal

    def arrive(target):
        wait(node, lambda: state.recovery_required or (
            statuses.get(ids[-1]) == GoalStatus.STATUS_SUCCEEDED
            and (state.waiting or node.mission_status == 'completed')), 200, 'Arrival timeout')
        check(not state.recovery_required, 'Unexpected recovery')
        settled = node.get_clock().now().nanoseconds + 250_000_000
        wait(node, lambda: poses[-1][0] >= settled, 5, 'Stale pose at arrival')
        pos = points[target]
        errors[target] = math.dist(poses[-1][1], (pos['x'], pos['y']))
        check(errors[target] <= .40, f'World position mismatch at {target}')

    def handoff(loaded):
        beams[0] = loaded
        wait(node, lambda: node.slot_status()['handoff_ready'], 5, 'Beam mismatch')
        check(node.handoff(state.current, state.mission_id, state.current) == 'accepted',
              'Handoff rejected')

    if node.readiness is not None:
        # Only this isolated experiment supplies paired stand-ins for C and D.
        check(node.claim_next_goal() is None, 'Unknown readiness allowed motion')
        def refresh():
            node.readiness.observe(True, True, monotonic())
        node.create_timer(.1, refresh)
        refresh()
    send('S4')
    arrive('S4')
    handoff(True)
    start = poses[-1][1]
    original = send('G8')
    wait(node, lambda: math.dist(start, poses[-1][1]) >= .5, 45, 'No motion')
    check(statuses.get(ids[1]) == GoalStatus.STATUS_EXECUTING, 'G8 not active')
    beams[0] = False
    loss = poses[-1]
    wait(node, lambda: state.recovery_required and state.slot_alarm
         and statuses.get(ids[1]) == GoalStatus.STATUS_CANCELED, 15, 'Cancel not confirmed')
    check(state.slot_jobs == ['job-1', None] and not state.waiting, 'Unexpected unload')
    # Action status can precede D's terminal result callback.
    wait(node, lambda: poses[-1][0] >= loss[0] + 2_000_000_000, 10, 'No settling data')
    lookup = bridge.lookup()
    wait(node, lambda: bridge.last_report is not None, 8, 'Lookup missing')
    report = bridge.last_report
    check(report.observation == NavigationObservation.NO_ACTIVE_GOAL and report.no_pending_dispatch
          and report.lookup == lookup, 'D did not confirm absence')
    check(bridge.approve_retry(lookup, explicitly_approved=True) is None, 'Missing bag bypass')
    index = len(poses) - 1
    beams[0] = True
    wait(node, lambda: node.payload_ready() and poses[-1][0] >= poses[index][0] + 2_000_000_000,
         10, 'No stationary window')
    drift = max(math.dist(p, poses[index][1]) for _, p in poses[index:])
    check(drift < .02 and len(poses) - index >= 10, 'Robot still moving or missing odometry')
    check(set(statuses) == set(ids) and node.claim_next_goal() is None
          and bridge.approve_retry(lookup) is None, 'Resumed without approval')
    retry = bridge.approve_retry(lookup, explicitly_approved=True)
    check(retry and retry.attempt_id != original.attempt_id, 'No new execution attempt')
    send('G8', retry)
    arrive('G8')
    handoff(False)
    send('HOME')
    arrive('HOME')
    check(len(set(ids)) == 4 and set(statuses) == set(ids) and node.mission_status == 'completed'
          and not any(state.slot_jobs) and len(state.completed) == 2, 'Incomplete mission')
    output.write_text(json.dumps(dict(limit=node.max_payload_bags, ids=ids, canceled=ids[1], max_drift_m=drift,
                                      world_errors_m=errors, handoffs=2, home=state.home_status), indent=2) + '\n')


if __name__ == '__main__':
    check(os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') == 'LOCALHOST'
          and os.environ.get('GZ_PARTITION') and os.environ.get('ROS_DOMAIN_ID') not in (None, '3'),
          'Dedicated local SIM only')
    d_mode = sys.argv[1] == 'd'
    rclpy.init(args=sys.argv[2:] if d_mode else [])
    single = not d_mode and sys.argv[2] == 'one-bag-stop'
    node = DNavigationNode() if d_mode else MissionManager(
        readiness=Readiness() if single else None, parameter_overrides=[
        Parameter('use_sim_time', value=True), Parameter('monitor_bag_slots', value=True),
        Parameter('max_payload_bags', value=1 if single else 2), Parameter('bag_slot_topic', value='bag_slots')])
    try:
        if d_mode:
            run_d(node)
        else:
            trial(node, Path(sys.argv[3]), Path(sys.argv[4]))
    except (KeyboardInterrupt, ExternalShutdownException):
        if not d_mode:
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
