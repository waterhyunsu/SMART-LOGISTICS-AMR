"""Private simulation chain. The only wheel input is the Gazebo-only relay."""
import json
import os
from pathlib import Path
from runpy import run_path
from tempfile import TemporaryDirectory
from xml.etree import ElementTree as ET

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (ExecuteProcess, GroupAction, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler, TimerAction)
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, SetRemap

HERE = Path(__file__).resolve().parent
AIRPORT = HERE.parent / 'airport_sim'


def parameters(params, directory, *, round_trip=False, near_trip=False):
    for name in ('controller_server', 'behavior_server', 'velocity_smoother',
                 'collision_monitor', 'docking_server'):
        params[name]['ros__parameters']['enable_stamped_cmd_vel'] = True
    params['amcl']['ros__parameters'].update(
        set_initial_pose=True, initial_pose={'x': 0., 'y': 0., 'yaw': 0., 'z': 0.},
        laser_max_range=20., alpha1=.008, alpha2=.008, alpha3=.008, alpha4=.008,
        update_min_d=.12, update_min_a=.12)
    params['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'] = (
        run_path(str(AIRPORT / 'airport.launch.py'))['airport_pose_tree'](directory))
    # A 20 Hz controller can take longer than Jazzy's 20 ms halt-result
    # wait. This only affects the BT result wait, never the command lease.
    params['bt_navigator']['ros__parameters']['default_cancel_timeout'] = 500
    controller = params['controller_server']['ros__parameters']
    controller['general_goal_checker']['xy_goal_tolerance'] = .10
    if round_trip:
        # A short trip may have less than 0.5 m of translation between the
        # departure and parking turns. Keep the original radius and timeout.
        controller['general_goal_checker'].update(xy_goal_tolerance=.04, yaw_goal_tolerance=.05)
        controller['progress_checker'].update(
            plugin='nav2_controller::PoseProgressChecker', required_movement_angle=.5)
    controller['FollowPath'] = {
        'plugin': 'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController',
        'desired_linear_vel': .16, 'rotate_to_heading_angular_vel': .5,
        'use_collision_detection': True, 'allow_reversing': False,
        'regulated_linear_scaling_min_speed': .08, 'min_approach_linear_velocity': .05,
    }
    if round_trip:
        controller['FollowPath']['stateful'] = True
    params['velocity_smoother']['ros__parameters'].update(
        max_velocity=[.16, 0., .60], min_velocity=[0., 0., -.60],
        max_accel=[.5, 0., 1.], max_decel=[-.5, 0., -1.],
        velocity_timeout=.2, stamp_smoothed_velocity_with_smoothing_time=False)
    if round_trip:
        # Two smoother ticks per source command. For F75, use the same
        # 40/20 ms periods as the circuit, aligned to 50 Hz public odometry.
        # Repeated headers still cannot renew a lease or move a wheel.
        if near_trip:
            controller['controller_frequency'] = 25.
        params['velocity_smoother']['ros__parameters']['smoothing_frequency'] = 50. if near_trip else 40.
    params['collision_monitor']['ros__parameters'].update(
        cmd_vel_in_topic='cmd_vel_smoothed', cmd_vel_out_topic='/guard_sim/checked')
    return params


def generate_launch_description():
    run_path(str(HERE / 'isolation.py'))['require_isolation']()
    tb = Path(get_package_share_directory('nav2_minimal_tb3_sim'))
    nav = Path(get_package_share_directory('nav2_bringup'))
    temp = TemporaryDirectory(prefix='guard-gazebo-')
    folder = Path(temp.name)
    sdf = ET.fromstring(xacro.process_file(str(AIRPORT / 'assets/airport.sdf.xacro')).toxml())
    # Keep physics, odometry, IMU and the public controllers on integer
    # ticks. The classroom circuit overrides the step and odometry below.
    sdf.find('world/physics/real_time_factor').text = '1.0'
    sdf.find('world/physics/max_step_size').text = '0.005'
    model = ET.fromstring(xacro.process_file(str(tb / 'urdf/gz_waffle.sdf.xacro')).toxml()).find('model')
    # This test consumes only 2D scans. Avoid rendering an unused depth image
    # on the same CPU as the laser, TF and command watchdog.
    for link in model.findall('link'):
        for sensor in link.findall("sensor[@type='depth']"):
            link.remove(sensor)
    model.find("plugin[@name='gz::sim::systems::DiffDrive']/topic").text = '/guard_sim/wheels'
    model.find("plugin[@name='gz::sim::systems::DiffDrive']/odom_publish_frequency").text = '50'
    model.find(".//sensor[@type='imu']/update_rate").text = '100'
    observer = ET.SubElement(model, 'plugin', filename='gz-sim-odometry-publisher-system',
                             name='gz::sim::systems::OdometryPublisher')
    ET.SubElement(observer, 'odom_topic').text = '/guard_sim/world'
    params = yaml.safe_load((nav / 'params/nav2_params.yaml').read_text())
    round_trip = os.environ.get('MOVEIT_GUARD_ROUND_TRIP') == '1'
    near_trip = os.environ.get('MOVEIT_GUARD_F75') == '1'
    parameters(params, folder, round_trip=round_trip, near_trip=near_trip)
    map_path = AIRPORT / 'assets/airport.yaml'
    if os.environ.get('MOVEIT_CIRCUIT_CONFIG') or near_trip:
        from experiments.nav2_guard_sim.circuit import keep_valid_final_path
        keep_valid_final_path(params['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'])
    if os.environ.get('MOVEIT_CIRCUIT_CONFIG'):
        from experiments.nav2_guard_sim.circuit import build_world
        config = Path(os.environ['MOVEIT_CIRCUIT_CONFIG'])
        sdf.find('world/physics/max_step_size').text = '0.010'
        build_world(sdf, model, params, json.loads(config.read_text()))
        map_path = config.with_name('map.yaml')
    bridge = yaml.safe_load((tb / 'configs/turtlebot3_waffle_bridge.yaml').read_text())
    if near_trip:
        # Headless F75 uses DiffDrive odometry and the independent world pose.
        # Only wheel animation consumes this feed. Keep both physical joints,
        # DiffDrive, odom TF and the robot_state_publisher's static sensor TF.
        joints = model.find("plugin[@name='gz::sim::systems::JointStatePublisher']")
        if (joints is not None and joints.findtext('topic') == '/joint_states'
                and {j.text for j in joints.findall('joint_name')} ==
                {'wheel_left_joint', 'wheel_right_joint'}):
            model.remove(joints)
            bridge = [row for row in bridge if not (
                row['direction'] == 'GZ_TO_ROS' and row['topic_name'] == 'joint_states')]
    sdf.find('world').append(model)
    ET.ElementTree(sdf).write(folder / 'trial.sdf', encoding='utf-8')


    inputs = [row for row in bridge if row['direction'] != 'GZ_TO_ROS']
    if len(inputs) != 1 or inputs[0]['topic_name'] != 'cmd_vel':
        raise ValueError('Unexpected simulator bridge configuration')
    inputs[0]['topic_name'] = '/guard_sim/wheels'
    bridge.append(dict(topic_name='/guard_sim/world', ros_type_name='nav_msgs/msg/Odometry',
                       gz_type_name='gz.msgs.Odometry', direction='GZ_TO_ROS'))
    (folder / 'bridge.yaml').write_text(yaml.safe_dump(bridge))
    (folder / 'trial.yaml').write_text(yaml.safe_dump(params))
    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(nav / 'launch/bringup_launch.py')),
        launch_arguments={'map': str(map_path), 'use_sim_time': 'true',
                          'use_composition': 'False', 'params_file': str(folder / 'trial.yaml')}.items())
    # All trials drain ROS before stopping their own Gazebo server. Direct
    # launch still owns both processes. Publish a complete file without overwrite.
    simulation = []
    if output_dir := os.environ.get('MOVEIT_GUARD_WORLD_DIR'):
        target = Path(output_dir) / 'trial.sdf'
        staging = target.with_suffix('.sdf.tmp')
        with staging.open('xb') as stream:
            stream.write((folder / 'trial.sdf').read_bytes())
        target.hardlink_to(staging)
        staging.unlink()
    else:
        simulation.append(ExecuteProcess(
            cmd=['gz', 'sim', '-s', '-r', '--headless-rendering', str(folder / 'trial.sdf')]))
    return LaunchDescription([
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=lambda _: temp.cleanup())])),
        *simulation,
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='guard_bridge',
             parameters=[{'config_file': str(folder / 'bridge.yaml')}]),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'use_sim_time': True,
                          'robot_description': (tb / 'urdf/turtlebot3_waffle.urdf').read_text()}]),
        TimerAction(period=5., actions=[GroupAction(actions=[
            SetRemap(src='docking_server:cmd_vel', dst='cmd_vel_nav'), bringup])]),
    ])
