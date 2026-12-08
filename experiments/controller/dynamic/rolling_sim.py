"""Rolling comparison. Use only in an isolated Gazebo environment with the R3 overlay."""

import json
import math
import os
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
from collections import deque
from pathlib import Path
from time import perf_counter

import numpy as np
import rclpy
from nav2_msgs.action import NavigateToPose, SmoothPath
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient, ActionServer
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

from gazebo import HERE, X, initialize, pose, prepare, result, scene, stop, wait
from rolling import Rolling, detect


def tree(dest):
    xml = ET.parse(
        "/opt/ros/jazzy/share/nav2_bt_navigator/behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml"
    )
    parent = xml.find(".//RateController/RecoveryNode")
    original = parent[0]
    assert original.tag == "ComputePathToPose"
    original.set("path", "{raw_path}")
    seq = ET.Element("Sequence")
    parent.remove(original)
    parent.insert(0, seq)
    seq.append(original)
    ET.SubElement(
        seq,
        "SmoothPath",
        server_name="r3_compare_path",
        server_timeout="100",
        unsmoothed_path="{raw_path}",
        smoothed_path="{path}",
        error_code_id="{r3_error}",
    )
    xml.write(dest)


def metrics(samples, obj, appeared):
    xy = [(x, y) for t, x, y in samples]
    return dict(
        min_gap=min(
            math.hypot(x - obj[0], y - obj[1]) - obj[2] - 0.22
            for t, x, y in samples
            if t >= appeared
        ),
        end_error=math.dist(xy[-1], (4, 0)),
        length=sum(math.dist(a, b) for a, b in zip(xy, xy[1:])),
    )


from contextlib import nullcontext

from gazebo import Node, Pose_V, move


def drive(node, arm, obj, bt, s, worker):
    actual = []
    gz = Node()

    def seen(msg):
        for item in msg.pose:
            if item.name == "r3_object":
                actual[:] = [item.position.x - X, item.position.y]

    gz.subscribe(Pose_V, "/world/default/pose/info", seen)
    appeared = 0.0 if s == 2 else None
    requested = None
    moved_at_x = None
    ox, oy, r, _, _ = obj
    poses = []
    plans = []
    scans = deque(maxlen=6)
    recoveries = []

    def world(msg):
        p = msg.pose.pose.position
        poses.append((Time.from_msg(msg.header.stamp).nanoseconds / 1e9, p.x - X, p.y))

    node.create_subscription(Odometry, "/airport/world_odom", world, 100)
    node.create_subscription(
        LaserScan, "/scan", lambda msg: scans.append(msg), qos_profile_sensor_data
    )
    buffer = Buffer(node=node)
    listener = TransformListener(buffer, node)
    policy = Rolling()

    def lookup(frame, stamp):
        tf = buffer.lookup_transform("map", frame, stamp).transform
        q = tf.rotation
        return (
            tf.translation.x - X,
            tf.translation.y,
            math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2)),
        )

    def observe():
        try:
            state = lookup("base_link", Time())
        except TransformException:
            return None, None, None
        for scan in reversed(scans):
            stamp = Time.from_msg(scan.header.stamp)
            age = poses[-1][0] - stamp.nanoseconds / 1e9
            if not -0.10 <= age <= 0.35:
                continue
            try:
                sensor = lookup(scan.header.frame_id, stamp)
            except TransformException:
                continue
            a = scan.angle_min + np.arange(len(scan.ranges)) * scan.angle_increment
            return state, detect(sensor, a, np.asarray(scan.ranges)), age
        return state, None, None

    amcl = initialize(node, dict(x=X, y=0.0, yaw=0.0))
    wait(node, lambda: poses and scans, 10, "no observations")
    assert math.hypot(*poses[-1][1:]) < 0.05
    wait(node, lambda: len(actual) == 2, 10, "no object pose")
    if s == 8:
        wait(
            node,
            lambda: "/world/default/set_pose_vector" in gz.service_list(),
            12,
            "missing Gazebo service",
        )
        assert abs(actual[1] - 3.0) < 0.01
        move(worker, ox + X, 3.0)
    else:
        assert math.dist(actual, obj[:2]) < 0.01

    def clearance(pts):
        return min(math.hypot(x - ox, y - oy) - r - 0.22 for x, y in pts)

    def filter_path(handle):
        tic = perf_counter()
        ans = SmoothPath.Result()
        path = handle.request.path
        raw = [(m.pose.position.x - X, m.pose.position.y) for m in path.poses]
        if not raw:
            ans.error_code = 505
            handle.abort()
            return ans
        pts = raw
        state, centre, age = observe()
        ref = policy.update(state, centre) if arm == "FOT" else None
        if ref:
            path.poses = [pose(float(X + x), float(y), float(yaw)) for x, y, yaw in ref]
            pts = [v[:2] for v in ref]
        plans.append(
            dict(
                t=poses[-1][0] - start,
                raw=raw,
                used=pts,
                state=state,
                centre=centre,
                age=age,
                mode=policy.mode,
                applied=pts is not raw,
                clearance=clearance(raw) if appeared is not None else None,
                ms=1000 * (perf_counter() - tic),
            )
        )
        ans.path = path
        ans.was_completed = True
        handle.succeed()
        return ans

    server = ActionServer(node, SmoothPath, "/r3_compare_path", filter_path)
    action = ActionClient(node, NavigateToPose, "/navigate_to_pose")
    wait(node, action.server_is_ready, 10, "navigation absent")
    t0 = poses[-1][0]
    wait(node, lambda: poses[-1][0] - t0 > 2.0, 10, "no settling")
    start = poses[-1][0]
    goal = NavigateToPose.Goal(pose=pose(X + 4.0, 0.0, 0.0), behavior_tree=str(bt))
    h = result(
        node,
        action.send_goal_async(
            goal,
            feedback_callback=lambda m: recoveries.append(
                m.feedback.number_of_recoveries
            ),
        ),
    )
    assert h.accepted
    f = h.get_result_async()
    if s == 8:
        wait(node, lambda: f.done() or poses[-1][0] - start >= 2.0, 30, "no approach")
        assert not f.done() and poses[-1][1] > 0.1
        requested = poses[-1][0] - start
        moved_at_x = poses[-1][1]
        move(worker, ox + X, oy)
        wait(node, lambda: math.dist(actual, obj[:2]) < 0.01, 3, "object did not move")
        appeared = poses[-1][0] - start
        assert appeared - requested < 0.25
    wait(node, lambda: f.done() or poses[-1][0] - start > 40, 125, "SIM stalled")
    timeout = not f.done()
    if timeout:
        result(node, h.cancel_goal_async())
    reply = result(node, f)
    end = poses[-1][0]
    wait(node, lambda: poses[-1][0] > end + 0.5, 5, "missing final odometry")
    samples = [(t - start, x, y) for t, x, y in poses if t >= start]
    assert plans and math.dist(actual, obj[:2]) < 0.01
    assert all(a[0] < b[0] for a, b in zip(samples, samples[1:]))
    return dict(
        arm=arm,
        obj=obj,
        status=reply.status,
        timeout=timeout,
        amcl=amcl,
        seconds=end - start,
        requested=requested,
        appeared=appeared,
        moved_at_x=moved_at_x,
        verified_object=actual,
        scene=s,
        ack_ms=100,
        **metrics(samples, obj, appeared),
        replans=len(plans) - 1,
        changes=sum(p["applied"] for p in plans),
        recoveries=max(recoveries, default=0),
        samples=samples,
        plans=plans,
    )


def run(arm, seed, s):
    assert int(os.environ["ROS_DOMAIN_ID"]) in range(50, 100) and os.environ[
        "GZ_PARTITION"
    ].startswith("r3_exp_")
    assert (
        os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] == "LOCALHOST"
        and arm in ["MPPI", "RPP", "FOT"]
        and s in [2, 8]
    )
    dest = Path(f"S{s}-{arm}-{seed}.json")
    assert not dest.exists()
    obj = scene(2, seed, 0)[0]
    with tempfile.TemporaryDirectory() as d, dest.with_suffix(".log").open("w") as log:
        launch = prepare(Path(d), obj if s == 2 else (obj[0], 3.0, 0.20, 0.0, 0.0))
        bt = Path(d) / "pilot.xml"
        tree(bt)
        group = subprocess.Popen(
            [
                "ros2",
                "launch",
                str(launch),
                "research_controller:=" + ("RPP" if arm == "FOT" else arm),
            ],
            start_new_session=True,
            stdout=log,
            stderr=subprocess.STDOUT,
        )
        try:
            rclpy.init(args=[])
            node = rclpy.create_node(
                "r3_trial", parameter_overrides=[Parameter("use_sim_time", value=True)]
            )
            with (
                subprocess.Popen(
                    [sys.executable, str(HERE / "move_object.py")],
                    stdin=subprocess.PIPE,
                    stdout=subprocess.PIPE,
                    text=True,
                )
                if s == 8
                else nullcontext()
            ) as worker:
                data = drive(node, arm, obj, bt, s, worker)
            data.update(
                seed=seed,
                sha=subprocess.check_output(
                    ["git", "-C", str(HERE), "rev-parse", "HEAD"], text=True
                ).strip(),
            )
            dest.write_text(json.dumps(data, allow_nan=False))
            print(
                {k: v for k, v in data.items() if k not in ("plans", "samples")},
                flush=True,
            )
        finally:
            rclpy.try_shutdown()
            stop(group)


if __name__ == "__main__":
    run(sys.argv[1], int(sys.argv[2]), int(sys.argv[3]))
