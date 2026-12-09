"""Run one isolated airport trial from HOME, with machine-readable evidence."""

import argparse
from contextlib import ExitStack, contextmanager
from errno import EADDRINUSE
from hashlib import sha256
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time
from uuid import uuid4

from sim_environment import require_airport_sim


HERE = Path(__file__).resolve().parent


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


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("policy", choices=("fifo", "optimized", "one-bag", "two-slots", "slot-stop"))
    parser.add_argument("results", type=Path)
    args = parser.parse_args()
    try:
        require_airport_sim()
    except ValueError as exc:
        parser.error(str(exc))
    root = args.results.resolve()
    prefix = "opt" if args.policy == "optimized" else args.policy
    limit = {"one-bag": 1, "two-slots": 2, "slot-stop": 2}.get(args.policy)
    result_path = root / (args.policy + ".json")
    snapshot = root / "cost_snapshot.json"
    check = [sys.executable, "-u", str(HERE / "verify_airport.py")]
    with ExitStack() as stack:
        try:
            stack.enter_context(reserve_trial())
        except ValueError as exc:
            parser.error(str(exc))
        root.mkdir(parents=True, exist_ok=True)

        def start(cmd, log):
            stream = stack.enter_context((root / log).open("x"))
            proc = subprocess.Popen(cmd, stdout=stream, stderr=subprocess.STDOUT, start_new_session=True)
            stack.callback(stop, proc)
            return proc

        trial_id = uuid4().hex
        start(["ros2", "launch", str(HERE / "airport.launch.py"), f"trial_id:={trial_id}"], prefix + ".launch.log")
        with (root / (prefix + ".init.log")).open("x") as stream:
            subprocess.run([*check, "init"], stdout=stream, stderr=subprocess.STDOUT, check=True)

        shutdown_cmd = [*check, "shutdown", trial_id]

        def stop_navigation(exc_type, _exc, _tb):
            # Keep Gazebo and TF alive until the navigation manager finishes teardown.
            with (root / (prefix + ".shutdown.log")).open("x") as stream:
                try:
                    subprocess.run(shutdown_cmd, stdout=stream, stderr=subprocess.STDOUT,
                                   timeout=30, check=True)
                except (subprocess.SubprocessError, OSError) as error:
                    print(error, file=stream)
                    if exc_type is None:
                        raise

        stack.push(stop_navigation)
        if not snapshot.exists():
            subprocess.run([*check, "costs", str(snapshot)], check=True)
        else:
            from ament_index_python.packages import get_package_share_directory
            from verify_airport import ASSETS, digest
            import yaml
            meta = json.loads(snapshot.read_text())["metadata"]
            waypoints = yaml.safe_load((ASSETS / "waypoints.yaml").read_text())["waypoints"]
            stock_params = Path(get_package_share_directory("nav2_bringup")) / "params" / "nav2_params.yaml"
            assets = {"yaml_sha256": "airport.yaml", "pgm_sha256": "airport.pgm",
                      "world_xacro_sha256": "airport.sdf.xacro"}
            if (meta["waypoints"] != waypoints
                    or meta["global_costmap"]["params_sha256"] != digest(stock_params)
                    or any(meta["map"][key] != digest(ASSETS / name) for key, name in assets.items())):
                raise ValueError("Costs do not match the airport map, waypoints or Nav2 profile")
        if args.policy == "fifo":
            server = [sys.executable, str(HERE / "fifo_reference.py"), str(snapshot)]
        else:
            server = ["ros2", "run", "route_optimizer", "route_optimizer", "--ros-args",
                      "-p", f"cost_snapshot_path:={snapshot}"]
            if limit:
                server.extend(("-p", f"max_payload_bags:={limit}"))
        start(server, prefix + ".c.log")
        d_cmd = ["-m", "amr_navigation.gate1_mock", "d"]
        if args.policy == "slot-stop":
            check = [sys.executable, "-u", str(HERE / "verify_slot_stop.py")]
            d_cmd = [check[-1], "d"]
        start([sys.executable, *d_cmd, "--ros-args",
               "-p", "use_sim_time:=true", "-p", "wait_for_nav2_before_dispatch:=true",
               "-p", f"waypoints_file:={HERE / 'assets' / 'waypoints.yaml'}"], prefix + ".d.log")
        scenario = args.policy if limit else "multi"
        with (root / (args.policy + ".log")).open("x") as stream:
            subprocess.run([*check, "mission", scenario, str(snapshot), str(result_path)],
                           stdout=stream, stderr=subprocess.STDOUT, check=True)
    launch_log = root / (prefix + ".launch.log")
    if "process has died" in launch_log.read_text():
        raise RuntimeError(f"Check SIM process failure in {launch_log.name}")
    if args.policy == "slot-stop":
        import re
        evidence = json.loads(result_path.read_text())
        log = (root / "slot-stop.d.log").read_text()
        if (re.findall(r"\[SEND\] (\w+) → waypoint (\w+)", log)
                != list(zip(evidence["ids"], ["S4", "G8", "G8", "HOME"]))
                or re.findall(r"\[CANCEL\] (\w+)", log) != [evidence["ids"][1]]):
            raise RuntimeError("Unexpected D sends or cancellations")
        print("PASS", evidence)
        return
    if limit:
        from report_runs import audit
        from verify_airport import SCENARIOS

        initial, extra = SCENARIOS[scenario]

        evidence = audit(result_path, result_path.with_suffix(".trajectory.csv"), snapshot,
                         root / (prefix + ".d.log"), orders=(*initial, extra),
                         limit=limit)
        if limit == 2 and evidence["peak_bags"] != 2:
            raise RuntimeError("Both slots must be occupied together during this trial")
        with (root / f"{scenario}.audit.json").open("x") as stream:
            json.dump(evidence, stream, indent=2)
            stream.write("\n")
        print(f"PASS: {evidence['goals']} goals, {evidence['accepted_handoffs']} handoffs, "
              f"peak {evidence['peak_bags']} bag, HOME once")


def terminate_trial(signum, _frame):
    # Let the foreground verifier and the trial's ExitStack clean up their children.
    signal.signal(signum, signal.SIG_IGN)
    sys.exit(128 + signum)


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, terminate_trial)
    main()
