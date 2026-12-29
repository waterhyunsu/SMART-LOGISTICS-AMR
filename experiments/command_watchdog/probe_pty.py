"""Isolated PTY integration probe. Use only the reviewed watchdog test binary."""

import argparse
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import threading
import time
import uuid

from mock_opencr import MockOpenCR


ZERO = (0, 0)
FORWARD = (2, 0)
TURN = (0, 8)
NO_START = ("torque_off", "missing_imu", "missing_odom")
FAULTS = NO_START + ("read_delay", "frozen_clock", "lost_ack", "lost_stop_ack", "imu_hang", "odom_hang",
                     "invalid_imu", "invalid_odom", "duplicate_odom", "replayed_imu")


def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def child_owns_port(child, board):
    """Require the direct child, not a wrapper, to hold this exact PTY."""
    require(child.poll() is None, f"driver exited {child.returncode}")
    proc = Path("/proc") / str(child.pid)
    require(any(p.resolve() == Path(board.port) for p in (proc / "fd").iterdir()),
            "driver does not hold the mock PTY")
    caught = re.search(r"^SigCgt:\s*(\w+)", (proc / "status").read_text(), re.M)
    require(caught and int(caught[1], 16) & (1 << (signal.SIGUSR1 - 1)),
            "expected a watchdog binary with a SIGUSR1 handler")


class MockCorrection:
    """Use the real pair matcher on private topics. Keep its node alive on hangs."""

    def __init__(self, node, ns, fault):
        from sensor_msgs.msg import Imu, JointState
        sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
        from experiments.imu_drift.ros_node import ExactPairs

        self.mode = fault if fault in NO_START else None
        self.last = None
        self.delivered = 0
        self.bridge = fault in ("missing_odom", "odom_hang", "invalid_odom")
        self.output = node.create_publisher(Imu, ns + "/moveit/imu_corrected", 5)
        self.pairs = ExactPairs(self.publish, lambda: node.get_clock().now().nanoseconds)
        node.create_subscription(Imu, ns + "/imu", self.pairs.on_imu, 5)
        node.create_subscription(JointState, ns + "/joint_states", self.joints, 5)
        if self.bridge:
            self.relay = node.create_publisher(JointState, ns + "/to_odom", 5)

    def joints(self, msg):
        self.pairs.on_joints(msg)
        if self.bridge and self.mode not in ("missing_odom", "odom_hang"):
            if self.mode == "invalid_odom":
                msg.position[0] = float("inf")
            self.relay.publish(msg)

    def publish(self, msg):
        if self.mode in ("missing_imu", "imu_hang"):
            return
        if self.mode == "invalid_imu":
            msg.orientation.w = float("nan")
        if self.mode == "replayed_imu":
            msg = self.last
        self.output.publish(msg)
        self.last = msg
        self.delivered += 1


def probe(node, board, child, ns, fault, correction):
    from geometry_msgs.msg import TwistStamped
    from rclpy.duration import Duration

    topic = ns + "/cmd_vel"
    pub = node.create_publisher(TwistStamped, topic, 1)
    require(pub.topic_name == topic, "publisher remapped outside probe")
    deadline = time.monotonic() + 20
    while time.monotonic() < deadline:
        require(child.poll() is None, "driver exited during discovery")
        ready = len(board.commands) >= 40 if fault in NO_START else len(board.heartbeats) >= 3
        if ready and pub.get_subscription_count() == 1:
            # DDS can match before the ROS graph resolves the endpoint owner.
            # Wait only during discovery, before pinning the GID or sending.
            infos = node.get_subscriptions_info_by_topic(topic)
            require(len(infos) <= 1, "multiple test subscriptions")
            if infos and not infos[0].node_name.startswith("_NODE_NAME_UNKNOWN_"):
                break
        time.sleep(.05)
    else:
        raise RuntimeError(f"discovery timeout, corrected={correction.delivered}, "
                           f"heartbeats={len(board.heartbeats)}, writes={len(board.commands)}")

    def endpoint():
        child_owns_port(child, board)
        infos = node.get_subscriptions_info_by_topic(topic)
        require(len(infos) == 1 and pub.get_subscription_count() == 1
                and node.count_publishers(topic) == 1, "unexpected endpoint count")
        sub = infos[0]
        require((sub.node_namespace, sub.node_name, sub.topic_type) ==
                ("/", "turtlebot3_node", "geometry_msgs/msg/TwistStamped"),
                f"not the private test subscription {sub.node_namespace}/{sub.node_name} {sub.topic_type}")
        gid = bytes(sub.endpoint_gid)
        require(any(gid), "missing subscription GID")
        return gid

    expected = endpoint()

    def send(value, count, stale=False, period=.05):
        start = time.monotonic()
        times = []
        for i in range(count):
            time.sleep(max(0, start + i * period - time.monotonic()))
            require(endpoint() == expected, "driver subscription changed")
            m = TwistStamped()
            stamp = node.get_clock().now()
            if stale:
                stamp -= Duration(seconds=1)
            m.header.stamp = stamp.to_msg()
            m.twist.linear.x, m.twist.angular.z = (x / 100.0 for x in value)
            times.append(time.monotonic())
            pub.publish(m)
        time.sleep(max(0, start + count * period - time.monotonic()))
        return times

    def approve():
        send(ZERO, 10)
        require(endpoint() == expected, "subscription changed before approval")
        child.send_signal(signal.SIGUSR1)
        send(ZERO, 6)

    def locked(name, start):
        writes = board.commands[start:]
        require(writes and all(row[1:] == ZERO for row in writes), name)
        print(json.dumps(dict(case=name, zero_writes=len(writes))), flush=True)

    def stopped(name, start, value, stamps):
        writes = board.commands[start:]
        moving = [i for i, row in enumerate(writes) if row[1:] != ZERO]
        require(moving and all(writes[i][1:] == value for i in moving), name + ": no valid motion")
        first = moving[0]
        last = moving[-1]
        require(last - first + 1 == len(moving), name + ": command resumed")
        require(last + 1 < len(writes), name + ": no stop write")
        zero = writes[last + 1][0]
        elapsed = zero - writes[first][0]
        sent = [t for t in stamps if t <= zero]
        require(sent, name + ": no publication before stop")
        gap = zero - sent[-1]
        print(json.dumps(dict(case=name, sent_to_zero_ms=round(gap * 1000, 2),
                              wire_motion_ms=round(elapsed * 1000, 2),
                              zero_writes=len(writes) - last - 1)), flush=True)
        return elapsed, gap, len(writes) - last - 1

    if fault in NO_START:
        approve()
        send(FORWARD, 6)
        locked(fault + "_at_start", 0)
        require(not board.heartbeats, "heartbeat during startup fault")
        if fault == "missing_odom":
            require(correction.delivered > 5, "no healthy IMU stream during missing odometry")
        return

    def inject(name):
        from nav_msgs.msg import Odometry

        approve()
        send(FORWARD, 5)
        start = len(board.commands) - 1
        require(board.commands[-1][1:] == FORWARD and board.wheels[-1][1] > 0
                and board.wheels[-1][2] > 0, "no pre-fault motion with wheel feedback")
        injected = time.monotonic()
        delivered = correction.delivered
        if name == "frozen_clock":
            board.freeze_clock = True
        elif name == "read_delay":
            board.delay_read = .25
        elif name == "lost_ack":
            board.drop_writes = True
        elif name == "lost_stop_ack":
            board.drop_next_stop_ack = True
            send(ZERO, 1)
        elif name == "duplicate_odom":
            node.create_publisher(Odometry, ns + "/odom", 1)
        else:
            correction.mode = name
        # Maintain valid, fresh motion requests throughout the fault. Silence
        # timeout and the absolute one-second cap cannot explain a passing stop.
        send(FORWARD, 12)
        wire_fault = name in ("read_delay", "frozen_clock", "lost_ack", "lost_stop_ack")
        onset = board.first_fault if wire_fault else injected
        require(onset is not None and onset >= injected, "fault never reached the wire")
        writes = board.commands[start:]
        first = next((i for i, row in enumerate(writes)
                      if row[0] >= onset and row[1:] == ZERO), None)
        require(first is not None, "no stop after fault")
        require(all(row[1:] == FORWARD for row in writes[:first]), "stopped before fault")
        require(len(writes) - first >= 2 and all(row[1:] == ZERO for row in writes[first:]),
                "missing retries or motion resumed after fault")
        # For a lost stop ACK the zero itself reached the board. Time the
        # first retry instead of counting that original write as recovery.
        retry = name == "lost_stop_ack"
        delay = writes[first + int(retry)][0] - onset
        require(delay < (.15 if wire_fault else .35), f"{name} late stop: {delay:.3f}s")
        if name == "odom_hang":
            require(correction.delivered > delivered + 2, "IMU not live during odometry loss")
        metric = "fault_to_retry_ms" if retry else "fault_to_zero_ms"
        print(json.dumps({"case": name, metric: round(delay*1000, 2),
                          "zero_writes": len(writes)-first}), flush=True)
        board.drop_writes = False
        board.freeze_clock = False
        correction.mode = None
        start = len(board.commands)
        beats = len(board.heartbeats)
        child_owns_port(child, board)
        approve()
        send(FORWARD, 6)
        child_owns_port(child, board)
        locked(name + "_latched", start)
        require(len(board.heartbeats) == beats, "heartbeat after fault")

    if fault:
        inject(fault)
        return
    start = len(board.commands)
    send(FORWARD, 6)
    locked("unapproved", start)

    for name, value in (("normal_zero", FORWARD), ("silence", TURN), ("stale", FORWARD)):
        approve()
        start = len(board.commands)
        stamps = send(value, 6)
        if name == "normal_zero":
            requested = send(ZERO, 5)[0]
        elif name == "silence":
            time.sleep(.35)  # Publisher still present, no commands.
        else:
            send(value, 5, stale=True)
        _, gap, _ = stopped(name, start, value, stamps)
        if name == "normal_zero":
            delta = stamps[-1] + gap - requested
            require(0 <= delta < .1, "zero request was not followed promptly")
            print(json.dumps(dict(case="zero_delivery", request_to_zero_ms=round(delta*1000, 2))))
        if name == "silence":
            require(.17 <= gap <= .30, "unexpected silence timeout")
        else:
            require(.0 <= gap < .15, "zero or stale message did not stop promptly")
        start = len(board.commands)
        send(value, 5)
        locked(name + "_restart_denied", start)

    approve()
    start = len(board.commands)
    stamps = send(FORWARD, 5)
    node.destroy_publisher(pub)
    time.sleep(.38)
    _, gap, _ = stopped("publisher_removed", start, FORWARD, stamps)
    require(.17 <= gap <= .30, "publisher removal timeout")
    pub = node.create_publisher(TwistStamped, topic, 1)
    deadline = time.monotonic() + 4
    while pub.get_subscription_count() != 1 and time.monotonic() < deadline:
        time.sleep(.05)
    start = len(board.commands)
    send(FORWARD, 6)
    locked("publisher_replaced", start)
    approve()
    send(ZERO, 15)
    start = len(board.commands)
    send(FORWARD, 6)
    locked("approval_expired", start)
    approve()
    start = len(board.commands)
    stamps = send(TURN, 28)
    elapsed, _, _ = stopped("absolute_limit", start, TURN, stamps)
    require(.90 <= elapsed <= 1.10, "unexpected absolute motion limit")

    for rolling in (False, True):
        approve()
        send(FORWARD, 5)
        require(board.commands[-1][1:] == FORWARD, "no motion before restart trial")
        board.hold_wheels = rolling
        send(ZERO, 5, period=.02)
        require(board.commands[-1][1:] == ZERO, "missing stop before restart")
        start = len(board.commands)
        if rolling:
            send(ZERO, 5)
            require(board.wheels[-1][1] > 0, "no rolling wheel feedback")
        child.send_signal(signal.SIGUSR1)
        board.hold_wheels = False
        send(ZERO, 7)
        send(FORWARD, 4)
        locked("rolling_restart" if rolling else "premature_restart", start)

    inject("lost_ack")
    require(endpoint() == expected, "endpoint changed at end")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("driver_path", type=Path)
    parser.add_argument("params_file", type=Path)
    parser.add_argument("--fault", choices=FAULTS)
    args = parser.parse_args()
    require(args.driver_path.is_file() and args.params_file.is_file(), "expected regular files")
    for key in ("ROS_STATIC_PEERS", "ROS_DISCOVERY_SERVER", "ROS_LOCALHOST_ONLY",
                "FASTDDS_DEFAULT_PROFILES_FILE", "FASTRTPS_DEFAULT_PROFILES_FILE"):
        os.environ.pop(key, None)
    os.environ.update(ROS_DOMAIN_ID="91", ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST",
                      RMW_IMPLEMENTATION="rmw_fastrtps_cpp", SKIP_DEFAULT_XML="1")
    import rclpy
    from rclpy.executors import SingleThreadedExecutor

    ns = "/guard_mock_" + uuid.uuid4().hex
    with MockOpenCR() as board:
        if args.fault == "torque_off":
            board.set_mock_torque(False)
        require(re.fullmatch(r"/dev/pts/\d+", board.port), "expected fresh PTY")
        command = [str(args.driver_path.resolve()), "-i", board.port, "--ros-args",
                   "--params-file", str(args.params_file.resolve()),
                   "-p", "namespace:=''", "-p", "enable_stamped_cmd_vel:=true",
                   "-r", "diff_drive_controller:imu:=" + ns + "/moveit/imu_corrected"]
        rclpy.init(args=[], domain_id=91)
        node = rclpy.create_node("probe", namespace=ns, use_global_arguments=False,
                                 enable_rosout=False, start_parameter_services=False)
        corrector = rclpy.create_node("moveit_imu_corrector", use_global_arguments=False,
                                      enable_rosout=False, start_parameter_services=False)
        correction = MockCorrection(corrector, ns, args.fault)
        if correction.bridge:
            command += ["-r", "diff_drive_controller:joint_states:=" + ns + "/to_odom"]
        for topic in ("cmd_vel", "imu", "joint_states", "moveit/imu_corrected", "odom", "tf",
                      "battery_state", "magnetic_field", "sensor_state", "motor_power",
                      "sound", "reset_odometry"):
            command += ["-r", f"/{topic}:={ns}/{topic}"]
        executor = SingleThreadedExecutor()
        executor.add_node(corrector)
        thread = threading.Thread(target=executor.spin, daemon=True)
        thread.start()
        try:
            require(not node.count_subscribers(ns + "/cmd_vel"), "private topic already occupied")
            child = subprocess.Popen(command, stdin=subprocess.DEVNULL, start_new_session=True)
            try:
                probe(node, board, child, ns, args.fault, correction)
            finally:
                if child.poll() is None:
                    child.send_signal(signal.SIGINT)
                    try:
                        child.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        child.kill()
                        child.wait()
            require(child.returncode == 0, f"unclean driver shutdown: {child.returncode}")
        finally:
            executor.shutdown()
            thread.join()
            corrector.destroy_node()
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
