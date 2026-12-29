"""One local operator and one #69 writer. No network approvals or automatic return."""
from copy import deepcopy
from dataclasses import replace
import math
from pathlib import Path
import os
import select
import termios
import time

from .direct_feed import DirectFeed
from .direct_inputs import direct_observation
from .direct_trip import F75Pair
from .field_runtime import checked_image, device_control_session
from .stop_policy import stop_blockers


class Terminal:
    """Read complete lines without blocking the board loop or accepting queued input."""

    def __init__(self, path='/dev/tty'):
        self.path = path
        self.key = None

    def __enter__(self):
        self.fd = os.open(self.path, os.O_RDWR | os.O_NONBLOCK | os.O_NOCTTY)
        try:
            if not os.isatty(self.fd) or not termios.tcgetattr(self.fd)[3] & termios.ICANON:
                raise ValueError('interactive terminal required')
            return self
        except BaseException:
            os.close(self.fd)
            raise

    def __exit__(self, *args):
        os.close(self.fd)

    def confirm(self, key, label):
        if key != self.key:
            termios.tcflush(self.fd, termios.TCIFLUSH)
            text = f'\n{label} 승인하려면 {key} 입력 후 Enter. 중지하려면 Ctrl+C\n'.encode()
            if os.write(self.fd, text) != len(text):
                raise OSError('incomplete prompt')
            self.key = key
            return False
        if not select.select([self.fd], [], [], 0)[0]:
            return False
        self.key = None
        if os.read(self.fd, 128) != (key+'\n').encode('ascii'):
            raise ValueError('local input canceled')
        return True


class Operator:
    """Advance only on a current proposal, its recheck, and a separate live motor prompt."""

    def __init__(self, runtime, console, terminal, leg):
        self.runtime, self.console, self.terminal = runtime, console, terminal
        self.leg = leg
        self.proposal = self.preview = self.receipt = self.offered = None
        self.checking = self.spent = False

    def poll(self):
        r = self.runtime
        if self.receipt is not None:
            return self._drive()
        if self.checking:
            self.receipt = r.poll_recheck()
        elif self.preview:
            if not r.owner.can_plan(self.leg):
                raise ValueError('lost departure conditions')
            path, _ = self.preview
            length = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
            if self.terminal.confirm(self.leg, f'{self.leg} 경로 {length:.2f} m'):
                r.approve_after_recheck(self.proposal)
                self.checking = True
        elif self.proposal:
            self.preview = r.poll_plan()
        elif r.owner.can_plan(self.leg):
            self.proposal = self.console.request(self.leg)
            r.begin_plan(self.proposal)
        return None

    def _drive(self):
        r = self.runtime
        state = r.owner.get(self.proposal.command_id)['state']
        if state in ('REVIEW', 'FAILED', 'CANCELED', 'CLOSED_UNCONFIRMED'):
            raise RuntimeError('held leg: ' + state)
        if state == 'ARRIVED' and r.owner.reservation() is None:
            if not self.spent:
                raise RuntimeError('no matching local approval')
            return self.receipt['goal_uuid']
        if self.spent:
            return None
        key = r.pending_motor()
        if self.offered and key != self.offered:
            raise ValueError('motor approval expired')
        if key:
            goal, plan = key
            if goal != self.receipt['goal_uuid']:
                raise ValueError('different motor reservation')
            self.offered = key
            if self.terminal.confirm('M'+plan[:2], f'{self.leg} 구동 {goal[:8]}'):
                if r.pending_motor() != key or r.approve_motor(goal, plan) is not True:
                    raise ValueError('motor approval rejected')
                self.spent = True
        return None


def _supervision(read_frame, context):
    # The callback must never gain a reference to our mutable ROS history.
    goal, odom, gid = context
    obs, replan = read_frame((goal, deepcopy(odom), gid))
    if obs.odom_gid != gid:
        raise ValueError('supervisor and device odometry differ')
    return obs, replan


def run_leg(node, executable, pair, leg, *, directory, drive, evidence, peer_gids,
            pose_gid, grid_gid, planner_gid, planner_status_gid, echo_gid, read_frame):
    """Entry point for the trusted, single-threaded C/D owner, never an HTTP handler.

    read_frame((reservation_uuid_or_None, paired_odom, odom_gid)) returns
    (independent C/D Observation, replan_or_None). The reservation identifies
    a request, not evidence of an active goal. The local device supplies
    original ROS localization, velocity, scan and occupancy measurements.
    No implicit attestations, cached poses, re-stamping or inferred plan ownership.
    Return only a confirmed arrival. Call separately with the same pair and ledger.
    """
    missing = stop_blockers(None, None, drive, evidence)
    if missing:
        raise ValueError(', '.join(missing))
    if (type(pair) is not F75Pair or leg not in ('F75', 'HOME') or not callable(read_frame)
            or not planner_status_gid or not peer_gids):
        raise ValueError('missing direct field inputs')
    pair.load(pair.revision)
    import rclpy
    from experiments.command_watchdog.continuous.live.field_sensors import checked_owner, sensor_session
    from .direct_clock import direct_clock

    path = Path(executable).resolve(strict=True)
    with checked_image(path, drive.host_sha256):
        binary = checked_owner(path)
    with Terminal() as terminal, sensor_session(node) as pins, device_control_session(
            node, binary, pair, pair.revision, directory=directory, radius_m=pair.radius_m,
            sensor_gids=pins, peer_gids=peer_gids, grid_gid=grid_gid,
            direct_leg=leg, host_sha256=drive.host_sha256,
            planner_gid=planner_gid, planner_status_gid=planner_status_gid) as (runtime, console), \
            direct_clock(node, runtime, echo_gid) as tick:
        feed = DirectFeed(node, pose_gid, grid_gid, lambda msg, source: runtime.grid(
            msg, source, revision=pair.revision, layer='raw_occupancy'))
        runtime._direct_feed = feed
        operator = Operator(runtime, console, terminal, leg)
        start, last = time.monotonic(), None
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.001)
            tick()
            if last is None and time.monotonic() - start >= 120.:
                raise TimeoutError('no initial paired device frame')
            if last is not None and time.monotonic() - last >= .18:
                raise TimeoutError('lost paired device frame')
            if not runtime.poll_device():
                continue
            last = time.monotonic()
            context, reference = runtime.frame_context()
            _, odom, odom_gid = context
            pose = feed.paired(odom, odom_gid, reference)
            twist = odom.twist.twist
            velocity = (twist.linear.x, twist.angular.z)
            obs, replan = _supervision(read_frame, context)
            supervision_stamp = obs.stamp
            if pose is None:
                # Warm-up frames still advance the sensor checks. No authority.
                obs = replace(obs, pose=None, localized=False)
            else:
                obs = direct_observation(obs, drive=drive, evidence=evidence, pose=pose,
                                         pose_gid=pose_gid, expected_pose_gid=pose_gid,
                                         velocity=velocity)
            runtime.step(obs, replan=replan, supervision_stamp=supervision_stamp)
            result = operator.poll()
            if result:
                return result
        raise RuntimeError('ROS shutdown during field session')
