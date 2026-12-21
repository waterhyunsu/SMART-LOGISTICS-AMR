"""Isolated PTY integration probe. Use only the reviewed watchdog test binary."""

import argparse
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import time
import uuid

from mock_opencr import MockOpenCR


ZERO = (0, 0)
FORWARD = (2, 0)
TURN = (0, 8)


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


def probe(node, board, child, ns, fault):
    from geometry_msgs.msg import TwistStamped
    from rclpy.duration import Duration

    topic = ns + "/cmd_vel"
    pub = node.create_publisher(TwistStamped, topic, 1)
    require(pub.topic_name == topic, "publisher remapped outside probe")
    deadline = time.monotonic() + 20
    while time.monotonic() < deadline:
        require(child.poll() is None, "driver exited during discovery")
        ready = len(board.commands) >= 40 if fault == "torque_off" else len(board.heartbeats) >= 3
        if ready and pub.get_subscription_count() == 1:
            break
        time.sleep(.05)
    else:
        raise RuntimeError("mock driver discovery timeout")

    def endpoint():
        child_owns_port(child, board)
        infos = node.get_subscriptions_info_by_topic(topic)
        require(len(infos) == 1 and pub.get_subscription_count() == 1
                and node.count_publishers(topic) == 1, "unexpected endpoint count")
        sub = infos[0]
        require((sub.node_namespace, sub.node_name, sub.topic_type) ==
                ("/", "turtlebot3_node", "geometry_msgs/msg/TwistStamped"),
                "not the private test subscription")
        gid = bytes(sub.endpoint_gid)
        require(any(gid), "missing subscription GID")
        return gid

    expected = endpoint()

    def send(value, count, stale=False):
        start = time.monotonic()
        times = []
        for i in range(count):
            time.sleep(max(0, start + i * .05 - time.monotonic()))
            require(endpoint() == expected, "driver subscription changed")
            m = TwistStamped()
            stamp = node.get_clock().now()
            if stale:
                stamp -= Duration(seconds=1)
            m.header.stamp = stamp.to_msg()
            m.twist.linear.x, m.twist.angular.z = (x / 100.0 for x in value)
            times.append(time.monotonic())
            pub.publish(m)
        time.sleep(max(0, start + count * .05 - time.monotonic()))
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

    if fault == "torque_off":
        approve()
        send(FORWARD, 6)
        locked("torque_off_at_start", 0)
        require(not board.heartbeats, "heartbeat during torque-off fault")
        return
    if fault in ("read_delay", "frozen_clock"):
        approve()
        start = len(board.commands)
        send(FORWARD, 4)
        require(any(c[1:] == FORWARD for c in board.commands[start:]), "no pre-fault motion")
        if fault == "frozen_clock":
            board.freeze_clock = True
        else:
            board.delay_read = .25
        time.sleep(.60)
        require(board.delay_read == 0, "no read during fault")
        board.freeze_clock = False
        start = len(board.commands)
        beats = len(board.heartbeats)
        child_owns_port(child, board)
        require(board.commands[-1][1:] == ZERO, "last command after feedback loss not zero")
        approve()
        send(FORWARD, 6)
        child_owns_port(child, board)
        locked(fault + "_latched", start)
        require(len(board.heartbeats) == beats, "heartbeat during read fault")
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

    approve()
    start = len(board.commands)
    stamps = send(FORWARD, 4)
    require(any(c[1:] == FORWARD for c in board.commands[start:]), "ACK case never moved")
    try:
        board.drop_writes = True
        stamps.extend(send(FORWARD, 2))
        time.sleep(.28)
        _, gap, zeros = stopped("lost_ack", start, FORWARD, stamps)
        require(gap < .15 and zeros >= 2, "missing zero retries after write failure")
    finally:
        board.drop_writes = False
    start = len(board.commands)
    approve()
    send(TURN, 6)
    send(ZERO, 4)
    locked("permanent_fault", start)
    require(endpoint() == expected, "endpoint changed at end")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("driver_path", type=Path)
    parser.add_argument("params_file", type=Path)
    parser.add_argument("--fault", choices=("torque_off", "read_delay", "frozen_clock"))
    args = parser.parse_args()
    require(args.driver_path.is_file() and args.params_file.is_file(), "expected regular files")
    for key in ("ROS_STATIC_PEERS", "ROS_DISCOVERY_SERVER", "ROS_LOCALHOST_ONLY",
                "FASTDDS_DEFAULT_PROFILES_FILE", "FASTRTPS_DEFAULT_PROFILES_FILE"):
        os.environ.pop(key, None)
    os.environ.update(ROS_DOMAIN_ID="76", ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST",
                      RMW_IMPLEMENTATION="rmw_fastrtps_cpp", SKIP_DEFAULT_XML="1")
    import rclpy

    ns = "/guard_mock_" + uuid.uuid4().hex
    with MockOpenCR() as board:
        if args.fault == "torque_off":
            board.set_mock_torque(False)
        require(re.fullmatch(r"/dev/pts/\d+", board.port), "expected fresh PTY")
        command = [str(args.driver_path.resolve()), "-i", board.port, "--ros-args",
                   "--params-file", str(args.params_file.resolve()),
                   "-p", "namespace:=''", "-p", "enable_stamped_cmd_vel:=true",
                   "-r", "cmd_vel:=" + ns + "/cmd_vel"]
        rclpy.init(args=[], domain_id=76)
        node = rclpy.create_node("probe", namespace=ns, use_global_arguments=False,
                                 enable_rosout=False, start_parameter_services=False)
        try:
            require(not node.count_subscribers(ns + "/cmd_vel"), "private topic already occupied")
            child = subprocess.Popen(command, stdin=subprocess.DEVNULL, start_new_session=True)
            try:
                probe(node, board, child, ns, args.fault)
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
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
