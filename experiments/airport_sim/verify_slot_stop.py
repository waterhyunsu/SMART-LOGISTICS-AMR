"""Airport SIM only. Inject a missing bag during G8 navigation and audit recovery."""
import csv
from functools import partial
import json
import math
import os
import time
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
from report_runs import planar_pose, stationary_window
from sim_environment import require_airport_sim
from verify_airport import steps, wait, wait_plan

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


def write_poses(path, poses):
    with path.open("x", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(("stamp_ns", "x_m", "y_m", "yaw_rad"))
        writer.writerows((stamp, *pose) for stamp, pose in poses)


def write_actions(path, changes):
    with path.open("x", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(("received_steady", "observed_sim_ns", "action", "uuid", "status"))
        writer.writerows(changes)


def confirm_stop(node, bridge, poses, goal_id, previous=None):
    """Poll D only while settling. A previous report never authorizes a fresh send."""
    deadline = monotonic() + 15
    while True:
        lookup = bridge.lookup()
        check(lookup is not None and lookup.nav_goal_id == goal_id and lookup != previous,
              'Missing fresh lookup for canceled parent')
        wait(node, lambda: bridge.last_report is not None, 8, 'Stop evidence lookup missing')
        report = bridge.last_report
        check(report.lookup == lookup, 'Unexpected stop lookup ID')
        if report.observation != NavigationObservation.UNKNOWN:
            break
        check(monotonic() < deadline, 'D stop confirmation timeout')
        stamp = poses[-1][0]
        wait(node, lambda: poses[-1][0] >= stamp + 300_000_000, 4, 'No settling odometry')
    check(report.observation == NavigationObservation.NO_ACTIVE_GOAL and report.no_pending_dispatch,
          'D did not confirm absence')
    if previous is not None:
        resume = bridge.bag_resume()
        check(resume and resume['ready'], 'Bag restoration or fresh stop evidence missing')
    return lookup


def trial(node, snapshot, output):
    poses, motion_changes = [], []
    try:
        _trial(node, snapshot, output, poses, motion_changes)
    except BaseException as failure:
        # Only observed samples, including the approach to S4. Never infer a stop.
        for suffix, write, rows in ((".failed.trajectory.csv", write_poses, poses),
                                    (".failed.actions.csv", write_actions, motion_changes)):
            if rows:
                try:
                    write(output.with_suffix(suffix), rows)
                except Exception as error:
                    failure.add_note(f"Could not preserve {output.stem}{suffix}: {error}")
        raise


def _trial(node, snapshot, output, poses, motion_changes):
    state = node.state
    stop = node.create_publisher(UUID, CANCEL, 1)
    bridge = NavigationServices(node, request_stop=lambda gid: stop.publish(
        UUID(uuid=list(bytes.fromhex(gid)))))
    publish = make_publisher(node)
    beams = [False, False]
    node.create_timer(.05, lambda: publish(beams))
    statuses, ids = {}, []

    def track(msg):
        poses.append((Time.from_msg(msg.header.stamp).nanoseconds, planar_pose(msg.pose.pose)))

    def status(msg):
        if not owned:
            motion_status("navigate_to_pose", msg)
        for entry in msg.status_list:
            statuses[bytes(entry.goal_info.goal_id.uuid).hex()] = entry.status

    owned = (output.parent / "follow-ownership" / "base.xml").is_file()
    last_motion = {}

    def motion_status(action, message):
        for entry in message.status_list:
            uid = bytes(entry.goal_info.goal_id.uuid).hex()
            if last_motion.get((action, uid)) != entry.status:
                last_motion[action, uid] = entry.status
                motion_changes.append((time.monotonic(), node.get_clock().now().nanoseconds,
                                       action, uid, entry.status))

    if owned:
        for action in ("navigate_to_pose", "follow_path", "spin", "backup", "drive_on_heading", "assisted_teleop"):
            node.create_subscription(GoalStatusArray, f"/{action}/_action/status",
                                     partial(motion_status, action), qos_profile_action_status_default)

    node.create_subscription(Odometry, '/airport/world_odom', track, 500)
    node.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status',
                             status, qos_profile_action_status_default)
    wait(node, lambda: poses and node.payload_ready() and stop.get_subscription_count() == 1
         and bridge.dispatch_client.service_is_ready() and bridge.lookup_client.service_is_ready()
         and node.optimizer.service_is_ready(), 45, 'Missing telemetry or services')
    check(not statuses and math.dist(poses[-1][1][:2], (0, 0)) <= .25, 'Not a fresh SIM')
    revision, _, _ = load_snapshot(snapshot)
    points = json.loads(snapshot.read_text())['metadata']['waypoints']
    errors, arrival_stamps = {}, {}
    node.register_jobs(steps(1, 'S4', 'G8'), 'HOME', revision)
    wait_plan(node, lambda: state.active_version == 1, 'initial plan')

    def send(target, goal=None):
        goal = goal or node.claim_next_goal()
        check(goal and goal.waypoint_id == target and bridge.dispatch(goal), f'Dispatch {target}')
        ids.append(state.nav_goal_id)
        print(target, ids[-1], flush=True)
        return goal

    def arrive(target):
        wait(node, lambda: state.recovery_required or statuses.get(ids[-1]) == GoalStatus.STATUS_ABORTED or (
            statuses.get(ids[-1]) == GoalStatus.STATUS_SUCCEEDED
            and (state.waiting or node.mission_status == 'completed')), 200, 'Arrival timeout')
        if state.recovery_required or statuses.get(ids[-1]) == GoalStatus.STATUS_ABORTED:
            raise RuntimeError('Navigation failed or entered recovery at ' + target)
        settled = node.get_clock().now().nanoseconds + 250_000_000
        wait(node, lambda: poses[-1][0] >= settled, 5, 'Stale pose at arrival')
        pos = points[target]
        arrival_stamps[target] = poses[-1][0]
        errors[target] = math.dist(poses[-1][1][:2], (pos['x'], pos['y']))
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
    departure_stamp, start_pose = poses[-1]
    original = send('G8')
    wait(node, lambda: math.dist(start_pose[:2], poses[-1][1][:2]) >= .5, 45, 'No motion')
    check(statuses.get(ids[1]) == GoalStatus.STATUS_EXECUTING, 'G8 not active')
    beams[0] = False
    loss = poses[-1]
    wait(node, lambda: state.recovery_required and state.slot_alarm
         and statuses.get(ids[1]) == GoalStatus.STATUS_CANCELED, 15, 'Cancel not confirmed')
    check(state.slot_jobs == ['job-1', None] and not state.waiting, 'Unexpected unload')
    # Action status can precede D's terminal result callback.
    wait(node, lambda: poses[-1][0] >= loss[0] + 2_000_000_000, 10, 'No settling data')
    lookup = confirm_stop(node, bridge, poses, ids[1])
    check(bridge.approve_retry(lookup, explicitly_approved=True) is None, 'Missing bag bypass')
    index = len(poses) - 1
    beams[0] = True
    wait(node, lambda: node.payload_ready() and poses[-1][0] >= poses[index][0] + 2_000_000_000,
         10, 'No stationary window')
    # The first lookup can expire while we collect the two-second window.
    # Apply the same bag-resume freshness check as the web gateway before approval.
    lookup = confirm_stop(node, bridge, poses, ids[1], previous=lookup)
    stationary = poses[index:]
    window = stationary_window(stationary)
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
    write_poses(output.with_suffix(".stationary.csv"), stationary)
    write_poses(output.with_suffix(".trajectory.csv"),
                ((stamp, pose) for stamp, pose in poses
                 if arrival_stamps["S4"] <= stamp <= arrival_stamps["HOME"]))
    if owned:
        write_actions(output.with_suffix(".actions.csv"), motion_changes)
    output.write_text(json.dumps(dict(limit=node.max_payload_bags, owned_follow=owned, cost_revision=revision, arrival_stamps_ns=arrival_stamps,
                                      departure_stamp_ns=departure_stamp, loss_stamp_ns=loss[0],
                                      ids=ids, canceled=ids[1], max_drift_m=window["max_drift_m"],
                                      stationary_window=window,
                                      world_errors_m=errors, handoffs=2, home=state.home_status), indent=2) + '\n')


if __name__ == '__main__':
    require_airport_sim()
    d_mode = sys.argv[1] == 'd'
    rclpy.init(args=sys.argv[2:] if d_mode else [])
    options = {}
    if d_mode and os.environ.get("MOVEIT_SIM_LEDGER"):
        from owned_stop_dispatcher import OwnedStopDispatcher
        options["dispatcher_type"] = OwnedStopDispatcher
    single = not d_mode and sys.argv[2] == "one-bag-stop"
    node = DNavigationNode(**options) if d_mode else MissionManager(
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
