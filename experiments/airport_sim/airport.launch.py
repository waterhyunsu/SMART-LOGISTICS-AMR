"""Launch the airport world with Jazzy's packaged TurtleBot3 and Nav2."""

from pathlib import Path
from shutil import copyfile
from runpy import run_path
from tempfile import TemporaryDirectory
from xml.etree import ElementTree as ET

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnShutdown
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap
from rclpy.utilities import get_rmw_implementation_identifier

ASSETS = Path(__file__).resolve().parent / "assets"


def lifecycle_reply_profile(environment):
    # Preserve operator-selected DDS profiles, including the default file in the launch directory.
    if environment.get("FASTRTPS_DEFAULT_PROFILES_FILE") or environment.get("FASTDDS_DEFAULT_PROFILES_FILE"):
        return None
    if environment.get("SKIP_DEFAULT_XML") == "1" or Path("DEFAULT_FASTRTPS_PROFILES.xml").exists():
        return None
    middleware = environment.get("RMW_IMPLEMENTATION") or get_rmw_implementation_identifier()
    if middleware == "rmw_fastrtps_cpp":
        return ASSETS / "lifecycle_reply_fastdds.xml"
    return None


def airport_pose_tree(directory):
    # Limit the SIM acknowledgement override to the two path actions.
    trees = Path(get_package_share_directory("nav2_bt_navigator")) / "behavior_trees"
    source = trees / "navigate_to_pose_w_replanning_and_recovery.xml"
    tree = ET.parse(source)
    for name in ("ComputePathToPose", "FollowPath"):
        action = tree.find(f".//{name}")
        if action is None:
            raise ValueError(f"No {name} action in {source}")
        action.set("server_timeout", "100")  # milliseconds
    destination = directory / "navigate_to_pose.xml"
    tree.write(destination, encoding="utf-8")
    return str(destination)


def setup(context):
    # ros2 launch loads this file by path without adding its directory to sys.path.
    env = run_path(str(ASSETS.parent / "sim_environment.py"))
    env["require_airport_sim"]()
    trial_id = LaunchConfiguration("trial_id").perform(context)
    remaps = []
    if trial_id:
        remaps.append(SetRemap(src="/lifecycle_manager_navigation/manage_nodes",
                               dst=env["shutdown_service"](trial_id)))

    nav2 = Path(get_package_share_directory("nav2_bringup"))
    tb3 = Path(get_package_share_directory("nav2_minimal_tb3_sim"))
    home = yaml.safe_load((ASSETS / "waypoints.yaml").read_text())["waypoints"]["HOME"]
    headless = LaunchConfiguration("headless")
    use_rviz = LaunchConfiguration("use_rviz")

    # Write the SDF before launching the server. Starting a separate xacro
    # child alongside Gazebo can leave Gazebo trying to open a missing world.
    temp = TemporaryDirectory(prefix="moveit-airport-")
    world = Path(temp.name) / "airport.sdf"
    robot = Path(temp.name) / "waffle_observed.sdf"
    # Read-only Gazebo world pose for the experiment. It is never sent to AMCL,
    # TF, the controller, or either of the planners.
    waffle = ET.fromstring(xacro.process_file(str(tb3 / "urdf" / "gz_waffle.sdf.xacro")).toxml())
    observer = ET.SubElement(waffle.find("model"), "plugin",
                             filename="gz-sim-odometry-publisher-system",
                             name="gz::sim::systems::OdometryPublisher")
    for key, value in {"odom_topic": "/airport/world_odom", "odom_frame": "world",
                       "robot_base_frame": "base_footprint", "dimensions": "2",
                       "odom_publish_frequency": "30"}.items():
        ET.SubElement(observer, key).text = value
    ET.ElementTree(waffle).write(robot, encoding="utf-8")
    params_path = Path(temp.name) / "nav2_params.yaml"
    world.write_text(xacro.process_file(
        str(ASSETS / "airport.sdf.xacro"),
        mappings={"headless": headless.perform(context)},
    ).toxml())
    map_path = ASSETS / "airport.yaml"
    if LaunchConfiguration("trial_corridor", default="false").perform(context).lower() == "true":
        map_path = run_path(str(ASSETS.parent / "obstacle_wait" / "corridor.py"))["prepare"](world, map_path)
    params = yaml.safe_load((nav2 / "params" / "nav2_params.yaml").read_text())
    # Scope localization tuning to this simulated robot. Copy the planner,
    # controller and costmap configuration from the installed Jazzy profile.
    params["amcl"]["ros__parameters"].update({
        "set_initial_pose": True,
        "initial_pose": home,
        "alpha1": 0.008,
        "alpha2": 0.008,
        "alpha3": 0.008,
        "alpha4": 0.008,
        "update_min_d": 0.12,
        "update_min_a": 0.12,
        "laser_model_type": "likelihood_field_prob",
        "laser_max_range": 20.0,
        "max_beams": 90,
        "sigma_hit": 0.15,
    })
    params["controller_server"]["ros__parameters"]["general_goal_checker"]["xy_goal_tolerance"] = 0.15
    navigator = params["bt_navigator"]["ros__parameters"]
    obstacle_wait = LaunchConfiguration("obstacle_wait", default="false").perform(context).lower() == "true"
    if obstacle_wait:
        params["behavior_server"]["ros__parameters"]["backup"]["plugin"] = "airport_backup::GuardedBackUp"
        navigator["default_nav_to_pose_bt_xml"] = str(ASSETS.parent / "obstacle_wait" / "navigate.xml")
        navigator.setdefault("plugin_lib_names", []).append("moveit_airport_obstacle")
    if not navigator.get("default_nav_to_pose_bt_xml"):
        navigator["default_nav_to_pose_bt_xml"] = airport_pose_tree(Path(temp.name))
    ledger = context.environment.get("MOVEIT_SIM_LEDGER")
    if ledger:
        navigator.setdefault("plugin_lib_names", []).append("moveit_sim_identity")
        copyfile(navigator["default_nav_to_pose_bt_xml"], Path(ledger) / "base.xml")
    params_path.write_text(yaml.safe_dump(params))

    profile = lifecycle_reply_profile(context.environment)
    nav2_actions = []
    if obstacle_wait:
        permits = Path(temp.name) / "backup-permits"
        permits.mkdir(mode=0o700)
        nav2_actions.append(SetEnvironmentVariable("MOVEIT_AIRPORT_BACKUP_PERMITS", str(permits)))
    if profile is not None:
        nav2_actions.append(SetEnvironmentVariable("FASTRTPS_DEFAULT_PROFILES_FILE", str(profile)))
    nav2_actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(nav2 / "launch" / "bringup_launch.py")),
        launch_arguments={"map": str(map_path), "use_sim_time": "true",
                          "use_composition": "False", "params_file": str(params_path)}.items(),
    ))

    return [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(
            function=lambda _: temp.cleanup()
        )])),
        ExecuteProcess(cmd=["gz", "sim", "-r", "-s", str(world)], output="screen",
                       on_exit=[EmitEvent(event=Shutdown(reason="Gazebo server stopped"))]),
        ExecuteProcess(cmd=["gz", "sim", "-g"], condition=UnlessCondition(headless),
                       output="screen"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(tb3 / "launch" / "spawn_tb3.launch.py")),
            launch_arguments={"robot_sdf": str(robot),
                              "x_pose": str(home["x"]), "y_pose": str(home["y"]),
                              "yaw": str(home["yaw"])}.items(),
        ),
        Node(package="ros_gz_bridge", executable="parameter_bridge", name="airport_pose_observer",
             arguments=["/airport/world_odom@nav_msgs/msg/Odometry[gz.msgs.Odometry"]),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"use_sim_time": True, "robot_description":
                          (tb3 / "urdf" / "turtlebot3_waffle.urdf").read_text()}],
             output="screen"),
        *remaps,
        TimerAction(period=7.0, actions=[GroupAction(actions=nav2_actions)]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(nav2 / "launch" / "rviz_launch.py")),
            condition=IfCondition(use_rviz),
            launch_arguments={"use_sim_time": "true"}.items(),
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("trial_corridor", default_value="false"),
        DeclareLaunchArgument("obstacle_wait", default_value="false"),
        DeclareLaunchArgument("trial_id", default_value=""),
        DeclareLaunchArgument("headless", default_value="true"),
        DeclareLaunchArgument("use_rviz", default_value="false"),
        OpaqueFunction(function=setup),
    ])
