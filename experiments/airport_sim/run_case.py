"""Run one isolated airport trial from HOME, with machine-readable evidence."""

import argparse
import ctypes
from contextlib import ExitStack, contextmanager
from errno import EADDRINUSE
import fcntl
from hashlib import sha256
import json
import os
from pathlib import Path
import shlex
import signal
import socket
import subprocess
import sys
import time
from uuid import uuid4

from sim_environment import require_airport_sim


HERE = Path(__file__).resolve().parent


def dispatch_environment(environment):
    """Give only the SIM D server more time to match its dispatch response reader."""
    child = environment.copy()
    if (child.get("FASTRTPS_DEFAULT_PROFILES_FILE") or child.get("FASTDDS_DEFAULT_PROFILES_FILE")
            or child.get("SKIP_DEFAULT_XML") == "1" or Path("DEFAULT_FASTRTPS_PROFILES.xml").exists()
            or Path("DEFAULT_FASTDDS_PROFILES.xml").exists()):
        return child
    middleware = child.get("RMW_IMPLEMENTATION")
    if not middleware:
        from rclpy.utilities import get_rmw_implementation_identifier
        middleware = get_rmw_implementation_identifier()
    if middleware == "rmw_fastrtps_cpp":
        child["FASTRTPS_DEFAULT_PROFILES_FILE"] = str(HERE / "assets" / "dispatch_reply_fastdds.xml")
    return child


def stop(group):
    # Only signal process groups started by this trial.
    try:
        # ros2 launch forwards SIGINT to its children. Do not signal them twice.
        if group.args[:2] == ["ros2", "launch"]:
            group.send_signal(signal.SIGINT)
        else:
            os.killpg(group.pid, signal.SIGINT)
        group.wait(timeout=8)
    except ProcessLookupError:
        pass
    except subprocess.TimeoutExpired:
        pass

    # Gazebo can outlive the launch process during startup. The group belongs
    # to this trial because start() uses start_new_session for each command.
    try:
        os.killpg(group.pid, signal.SIGTERM)
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline:
            group.poll()
            os.killpg(group.pid, 0)
            time.sleep(0.05)
        os.killpg(group.pid, signal.SIGKILL)
    except ProcessLookupError:
        pass
    group.wait(timeout=8)


@contextmanager
def reserve_trial():
    # Linux abstract sockets are released by the kernel when the runner exits.
    # ROS and Gazebo must each be exclusive, even if the other setting differs.
    resources = {"ROS_DOMAIN_ID": str(int(os.environ["ROS_DOMAIN_ID"])),
                 "GZ_PARTITION": os.environ["GZ_PARTITION"]}
    with ExitStack() as leases:
        for setting, value in resources.items():
            sock = leases.enter_context(socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM))
            digest = sha256(value.encode()).hexdigest()
            try:
                sock.bind(f"\0moveit.airport.{setting}.{digest}")
            except OSError as error:
                if error.errno != EADDRINUSE:
                    raise
                raise ValueError(f"Another airport trial is using {setting}={value}") from error
        yield


@contextmanager
def reserve_costs(snapshot):
    # Lock the directory: the cost file may not exist yet. Readers of a saved
    # snapshot can share it; generating its recordings and table needs one writer.
    fd = os.open(snapshot.parent, os.O_RDONLY | os.O_DIRECTORY)
    try:
        mode = fcntl.LOCK_SH if snapshot.exists() else fcntl.LOCK_EX
        try:
            fcntl.flock(fd, mode | fcntl.LOCK_NB)
        except BlockingIOError as error:
            raise ValueError(f"Another trial is preparing the cost snapshot in {snapshot.parent}") from error
        yield
    finally:
        os.close(fd)


def validate_cached_costs(snapshot):
    from ament_index_python.packages import get_package_share_directory
    from verify_airport import ASSETS, digest
    from route_optimizer.cost_snapshot import build_snapshot, load_snapshot
    import yaml

    revision, waypoint_ids, costs = load_snapshot(snapshot)
    if len(costs) != len(waypoint_ids) ** 2:
        raise ValueError("Airport cost snapshot contains unreachable directed pairs")
    recordings = snapshot.with_suffix(".recordings.json")
    if recordings.is_file():
        raw = json.loads(recordings.read_text())
        if build_snapshot(raw["metadata"], raw["results"])["cost_revision"] != revision:
            raise ValueError("Cached airport costs differ from the Nav2 recordings")
    meta = json.loads(snapshot.read_text())["metadata"]
    waypoints = yaml.safe_load((ASSETS / "waypoints.yaml").read_text())["waypoints"]
    stock_params = Path(get_package_share_directory("nav2_bringup")) / "params" / "nav2_params.yaml"
    params = yaml.safe_load(stock_params.read_text())
    planner = params["planner_server"]["ros__parameters"]["GridBased"]
    expected_planner = {"id": "GridBased", **{key: planner[key] for key in
                        ("plugin", "use_astar", "tolerance", "allow_unknown")}}
    if meta["planner"] != expected_planner:
        raise ValueError("Cached airport planner settings differ from GridBased")
    expected_costmap = {"params_sha256": digest(stock_params),
                        **params["global_costmap"]["global_costmap"]["ros__parameters"]}
    if meta["global_costmap"] != expected_costmap:
        raise ValueError("Cached airport costmap differs from the Nav2 profile")
    assets = {"yaml_sha256": "airport.yaml", "pgm_sha256": "airport.pgm",
              "world_xacro_sha256": "airport.sdf.xacro"}
    if (meta["waypoints"] != waypoints
            or any(meta["map"][key] != digest(ASSETS / name) for key, name in assets.items())):
        raise ValueError("Costs do not match the airport map, waypoints or Nav2 profile")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("policy", choices=("fifo", "optimized", "one-bag", "two-slots", "slot-stop", "one-bag-stop",
                                          "unload-recovery", "unload-crash"))
    parser.add_argument("results", type=Path)
    capture = parser.add_mutually_exclusive_group()
    capture.add_argument("--trace-planner-acks", type=Path, metavar="PROBE_SO",
                         help="trace Nav2 planner goal handshakes with the optional SIM probe")
    capture.add_argument("--trace-follow-acks", type=Path, metavar="PROBE_SO",
                         help="trace FollowPath goal handshakes from bt_navigator to controller_server")
    parser.add_argument("--owned-follow-plugin", type=Path, metavar="PLUGIN_SO",
                        help="bag-stop trials only: verify owned controller goals and physical stop")
    parser.add_argument("--obstacle-wait-plugin", type=Path, metavar="PLUGIN_SO",
                        help="installed BT library for the airport SIM forward-obstacle wait and resume tree")
    args = parser.parse_args()
    stopping = args.policy in ("slot-stop", "one-bag-stop")
    child_env = os.environ.copy()
    child_env.pop("MOVEIT_SIM_LEDGER", None)
    if args.policy == "one-bag-stop" and not args.owned_follow_plugin:
        parser.error("one-bag-stop needs --owned-follow-plugin for verified restart")
    obstacle_args = []
    if args.obstacle_wait_plugin:
        obstacle_plugin = args.obstacle_wait_plugin.resolve()
        prefix = obstacle_plugin.parent.parent
        required = (
            prefix / "lib/libmoveit_airport_obstacle.so",
            prefix / "lib/libmoveit_airport_guarded_backup.so",
            prefix / "share/moveit_airport_obstacle/behavior_plugin.xml",
            prefix / "share/ament_index/resource_index/nav2_core__pluginlib__plugin/moveit_airport_obstacle",
        )
        if obstacle_plugin != required[0] or not all(path.is_file() for path in required):
            parser.error("Pass the installed libmoveit_airport_obstacle.so from the same prefix "
                         "as its guarded BackUp plugin and ament registration (cmake --install)")
        for key, directory in (("LD_LIBRARY_PATH", obstacle_plugin.parent), ("AMENT_PREFIX_PATH", prefix)):
            child_env[key] = os.pathsep.join(filter(None, (str(directory), child_env.get(key))))
        obstacle_args = ["obstacle_wait:=true"]
    if args.owned_follow_plugin:
        plugin = args.owned_follow_plugin.resolve()
        if not stopping or plugin.name != "libmoveit_sim_identity.so" or not plugin.is_file():
            parser.error("Pass the built libmoveit_sim_identity.so for bag-stop trials only")
        try:
            library = ctypes.CDLL(str(plugin))
            version = library.moveit_airport_motion_abi()
            if args.obstacle_wait_plugin and library.moveit_airport_guarded_backup_abi() != 1:
                parser.error("Unsupported guarded BackUp ABI; rebuild the airport SIM motion plugin")
        except (AttributeError, OSError) as error:
            parser.error(f"Cannot use {plugin}: {error}; rebuild the airport SIM motion plugin")
        if version != 1:
            parser.error(f"Unsupported airport motion ABI {version}; rebuild the airport SIM motion plugin")
        try:
            from amr_navigation.gate1_mock import Nav2Dispatcher
        except ImportError as error:
            parser.error(f"Missing airport dispatcher dependency: {error}; source the combined ROS workspace")
        if not callable(getattr(Nav2Dispatcher, "behavior_tree_for", None)):
            parser.error("Source the ROS workspace with the SIM behavior-tree dispatch hook from #35")
        child_env["LD_LIBRARY_PATH"] = os.pathsep.join(filter(None, (
            str(plugin.parent), child_env.get("LD_LIBRARY_PATH"))))
    trace_args = []
    probe = args.trace_planner_acks or args.trace_follow_acks
    follow = args.trace_follow_acks is not None
    if probe:
        library = probe.resolve()
        if not library.is_file() or any(c.isspace() or c == ":" for c in str(library)):
            parser.error("Use an action probe file with no whitespace or colon in its path")
        preload = os.pathsep.join(filter(None, (str(library), os.environ.get("LD_PRELOAD"))))
        action = "follow_path" if follow else "compute_path_to_pose"
        server = "controller_server" if follow else "planner_server"
        trace_args = ["--launch-prefix", f"env MOVEIT_SIM_ACK_ACTION={action} LD_PRELOAD={shlex.quote(preload)}",
                      "--launch-prefix-filter", f"^(bt_navigator|{server})$"]
    try:
        require_airport_sim()
    except ValueError as exc:
        parser.error(str(exc))
    root = args.results.resolve()
    prefix = "opt" if args.policy == "optimized" else args.policy
    limit = {"one-bag": 1, "two-slots": 2, "slot-stop": 2, "one-bag-stop": 1,
             "unload-recovery": 2, "unload-crash": 2}.get(args.policy)
    result_path = root / (args.policy + ".json")
    snapshot = root / "cost_snapshot.json"
    check = [sys.executable, "-u", str(HERE / "verify_airport.py")]
    with ExitStack() as stack:
        try:
            stack.enter_context(reserve_trial())
        except ValueError as exc:
            parser.error(str(exc))
        root.mkdir(parents=True, exist_ok=True)
        # Require fresh output paths for this policy. FIFO and optimized
        # trials may still share a directory and a common cost snapshot.
        outputs = [result_path.with_suffix(suffix) for suffix in
                   (".json", ".log", ".trajectory.csv", ".audit.json")]
        if stopping:
            outputs.extend(result_path.with_suffix(suffix) for suffix in (
                ".stationary.csv", ".actions.csv", ".failed.trajectory.csv", ".failed.actions.csv"))
        outputs.extend(root / f"{prefix}.{stage}.log" for stage in ("launch", "init", "shutdown", "c", "d"))
        for path in outputs:
            if path.exists() or path.is_symlink():
                raise FileExistsError(f"Existing trial output: {path}")

        if args.owned_follow_plugin:
            ledger = root / "follow-ownership"
            ledger.mkdir(mode=0o700)
            child_env["MOVEIT_SIM_LEDGER"] = str(ledger)

        def start(owner, cmd, log, *, env=child_env):
            stream = owner.enter_context((root / log).open("x"))
            proc = subprocess.Popen(cmd, env=env, stdout=stream, stderr=subprocess.STDOUT, start_new_session=True)
            owner.callback(stop, proc)
            return proc

        with reserve_costs(snapshot):
            if snapshot.exists():
                validate_cached_costs(snapshot)
            trial_id = uuid4().hex
            start(stack, ["ros2", "launch", *trace_args, str(HERE / "airport.launch.py"),
                   f"trial_id:={trial_id}", *obstacle_args], prefix + ".launch.log")
            with (root / (prefix + ".init.log")).open("x") as stream:
                subprocess.run([*check, "init"], stdout=stream, stderr=subprocess.STDOUT, check=True)

            shutdown_cmd = [*check, "shutdown", trial_id]

            def stop_navigation(exc_type, _exc, _tb):
                # Keep Gazebo and TF alive until the navigation manager finishes teardown.
                with (root / (prefix + ".shutdown.log")).open("x") as stream:
                    try:
                        subprocess.run(shutdown_cmd, stdout=stream, stderr=subprocess.STDOUT,
                                       timeout=45, check=True)
                    except (subprocess.SubprocessError, OSError) as error:
                        print(error, file=stream)
                        if exc_type is None:
                            raise

            # Stop this trial's Nav2 while its D and C processes are still alive.
            # A controller goal can outlive a failed outer NavigateToPose goal.
            services = stack.enter_context(ExitStack())
            stack.push(stop_navigation)
            if not snapshot.exists():
                subprocess.run([*check, "costs", str(snapshot)], check=True)
        if args.policy == "fifo":
            server = [sys.executable, str(HERE / "fifo_reference.py"), str(snapshot)]
        else:
            server = ["ros2", "run", "route_optimizer", "route_optimizer", "--ros-args",
                      "-p", f"cost_snapshot_path:={snapshot}"]
            if limit:
                server.extend(("-p", f"max_payload_bags:={limit}"))
        start(services, server, prefix + ".c.log")
        d_cmd = ["-m", "amr_navigation.gate1_mock", "d"]
        if stopping:
            check = [sys.executable, "-u", str(HERE / "verify_slot_stop.py")]
            d_cmd = [check[-1], "d"]
        start(services, [sys.executable, *d_cmd, "--ros-args",
               "-p", "use_sim_time:=true", "-p", "wait_for_nav2_before_dispatch:=true",
               "-p", f"waypoints_file:={HERE / 'assets' / 'waypoints.yaml'}"], prefix + ".d.log",
              env=dispatch_environment(child_env))
        if args.policy in ("unload-recovery", "unload-crash"):
            # The verifier restarts its own gateway. Reap both on interruption.
            command = [sys.executable, "-u", str(HERE / "verify_unloading.py"),
                       str(snapshot), str(result_path), args.policy]
            with ExitStack() as verifier:
                proc = start(verifier, command, prefix + ".log")
                if proc.wait():
                    raise subprocess.CalledProcessError(proc.returncode, command)
        else:
            scenario = args.policy if limit else "multi"
            with (root / (args.policy + ".log")).open("x") as stream:
                subprocess.run([*check, "mission", scenario, str(snapshot), str(result_path)],
                               stdout=stream, stderr=subprocess.STDOUT, check=True)
    launch_log = root / (prefix + ".launch.log")
    if "process has died" in launch_log.read_text():
        raise RuntimeError(f"Check SIM process failure in {launch_log.name}")
    if probe:
        from plan_ack_trace import summarize

        with launch_log.open() as stream:
            rows = summarize(stream, follow=follow)
        if not any(row["reply_rc"] == 0 and row["round_trip_ms"] is not None for row in rows):
            kind = "FollowPath" if follow else "planner"
            raise RuntimeError(f"No complete {kind} handshake recorded in {launch_log.name}")
    if args.owned_follow_plugin and not (root / f"{prefix}.actions.csv").is_file():
        raise ValueError("Independent goal observations missing from owned-stop trial")
    if args.policy in ("unload-recovery", "unload-crash"):
        from verify_unloading import audit
        audit(result_path)
    else:
        save_trip_audit(root, args.policy)


def save_trip_audit(root, policy):
    from report_runs import audit_current_trial

    evidence = audit_current_trial(root, policy, require_bag_loss_trace=True)
    if policy in ("slot-stop", "one-bag-stop"):
        if "max_yaw_drift_rad" not in evidence["stationary_window"]:
            raise ValueError("Missing world heading in current stop evidence")
        if "departure_stamp_ns" not in evidence:
            raise ValueError("Missing G8 departure sample in current stop evidence")
    with (root / f"{policy}.audit.json").open("x") as stream:
        json.dump(evidence, stream, indent=2)
        stream.write("\n")
    if policy in ("slot-stop", "one-bag-stop"):
        print("PASS", evidence)
        return
    print(f"PASS: {evidence['goals']} goals, {evidence['accepted_handoffs']} handoffs, "
          f"peak {evidence['peak_bags']} bag(s), HOME once")


def terminate_trial(signum, _frame):
    # Let the foreground verifier and the trial's ExitStack clean up their children.
    signal.signal(signum, signal.SIG_IGN)
    sys.exit(128 + signum)


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, terminate_trial)
    main()
