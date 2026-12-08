"""Follow fixed airport paths in an isolated, headless Gazebo process."""
import argparse
import gzip
import json
import math
import os
from pathlib import Path
import subprocess
import sys

import rclpy
import yaml
from nav2_msgs.action import ComputePathToPose, FollowPath
from nav_msgs.msg import Odometry, Path as RosPath
from rcl_interfaces.srv import GetParameters
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from rclpy.time import Time

HERE = Path(__file__).resolve().parent
AIR = HERE.parent / 'airport_sim'
sys.path.insert(0, str(AIR))
from run_case import stop
from verify_airport import initialize, pose, result, wait, digest

ROUTE = HERE / 'paths.json'


def paths(node, points):
    if ROUTE.exists():
        return json.loads(ROUTE.read_text())
    planner = ActionClient(node, ComputePathToPose, '/compute_path_to_pose')
    wait(node, planner.server_is_ready, 10, 'planner absent')
    routes = {}
    for source, dest in [('HOME', 'S4'), ('S4', 'G8'), ('G8', 'HOME')]:
        req = ComputePathToPose.Goal(planner_id='GridBased', use_start=True,
                                     start=pose(**points[source]), goal=pose(**points[dest]))
        handle = result(node, planner.send_goal_async(req))
        reply = result(node, handle.get_result_async())
        if reply.status != 4 or len(reply.result.path.poses) < 2:
            raise RuntimeError('No reference path')
        routes[dest] = [[p.pose.position.x, p.pose.position.y,
                         p.pose.orientation.z, p.pose.orientation.w] for p in reply.result.path.poses]
    # Separate synthetic S-bend after HOME, not a new airport waypoint.
    bend = []
    for i in range(113):
        t = 2 * math.pi * i / 112
        yaw = math.atan(-.62 * 2 * math.pi / 5.6 * math.sin(t))
        bend.append([i*.05, .62*(math.cos(t)-1), math.sin(yaw/2), math.cos(yaw/2)])
    routes['bend'] = bend
    routes['straight'] = [[5.6 + .05*i, 0., 0., 1.] for i in range(81)]
    with ROUTE.open('x') as f:
        json.dump(routes, f)
    return routes


def measure(node, profile, output):
    points = yaml.safe_load((AIR / 'assets/waypoints.yaml').read_text())['waypoints']
    samples = []

    def observe(msg):
        p = msg.pose.pose
        v = msg.twist.twist
        samples.append([Time.from_msg(msg.header.stamp).nanoseconds, p.position.x, p.position.y,
                        2*math.atan2(p.orientation.z, p.orientation.w), v.linear.x, v.angular.z])

    node.create_subscription(Odometry, '/airport/world_odom', observe, 500)
    initialize(node, points['HOME'])
    params = node.create_client(GetParameters, '/controller_server/get_parameters')
    wait(node, params.service_is_ready, 10, 'no parameters')
    plugin = result(node, params.call_async(GetParameters.Request(
        names=['FollowPath.plugin']))).values[0].string_value
    if plugin != yaml.safe_load((HERE / 'profiles.yaml').read_text())[profile]['plugin']:
        raise RuntimeError('wrong controller')
    routes = paths(node, points)
    client = ActionClient(node, FollowPath, '/follow_path')
    wait(node, lambda: client.server_is_ready() and samples, 10, 'missing action or world pose')
    if math.hypot(*samples[-1][1:3]) > .05:
        raise RuntimeError('not at spawn')
    record = dict(profile=profile, plugin=plugin, paths=digest(ROUTE),
                  config=digest(HERE / 'profiles.yaml'), legs=[])
    for name, route in routes.items():
        path = RosPath()
        path.header.frame_id = 'map'
        for x, y, z, w in route:
            p = pose(x, y, 0.)
            p.pose.orientation.z, p.pose.orientation.w = z, w
            path.poses.append(p)
        start = len(samples) - 1
        print(profile, name, 'start', flush=True)
        goal = FollowPath.Goal(path=path, controller_id='FollowPath',
                               goal_checker_id='general_goal_checker', progress_checker_id='progress_checker')
        handle = result(node, client.send_goal_async(goal))
        if not handle.accepted:
            raise RuntimeError('FollowPath rejected')
        reply = result(node, handle.get_result_async(), timeout=150)
        end = len(samples)-1
        wait(node, lambda: samples[-1][0] >= samples[end][0]+500000000, 5, 'no settling data')
        leg = dict(name=name, status=reply.status, code=reply.result.error_code,
                   detail=reply.result.error_msg, end=end-start, samples=samples[start:])
        record['legs'].append(leg)
        print(profile, name, reply.status, reply.result.error_code,
              'endpoint', samples[-1][1:3], flush=True)
        if reply.status != 4:
            break
    with gzip.open(output, 'xt') as f:
        json.dump(record, f)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('profile', choices=['DWB', 'RPP', 'MPPI'])
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    if (os.getenv('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST'
            or not os.getenv('GZ_PARTITION') or int(os.getenv('ROS_DOMAIN_ID', '0')) in (0, 3)):
        parser.error('isolated simulation only')
    args.output.mkdir(parents=True, exist_ok=False)
    with (args.output / 'launch.log').open('w') as log:
        proc = subprocess.Popen(['ros2', 'launch', str(AIR / 'airport.launch.py'),
                                 'research_controller:='+args.profile],
                                start_new_session=True, stdout=log, stderr=subprocess.STDOUT)
        try:
            rclpy.init(args=[])
            node = rclpy.create_node('moveit_r3', parameter_overrides=[
                Parameter('use_sim_time', value=True)])
            measure(node, args.profile, args.output / 'trace.json.gz')
        finally:
            rclpy.try_shutdown()
            stop(proc)


if __name__ == '__main__':
    main()
