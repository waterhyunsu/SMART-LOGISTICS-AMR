"""One local operator and one #69 writer. No network approvals or automatic return."""
from contextlib import contextmanager, nullcontext
from copy import deepcopy
from dataclasses import replace
import math
from pathlib import Path
import os
import select
import termios
import time

from .direct_feed import DirectFeed, VIEW
from .direct_inputs import direct_observation
from .direct_trip import F75Pair
from .direct_stop import NativeStopReader
from .field_runtime import checked_image, device_control_session
from .stop_policy import stop_blockers


@contextmanager
def _owner_callbacks(node, *, states):
    """Keep one serial executor. A #69 exchange can span a full 20 ms cycle."""
    import rclpy
    if states is None:
        yield lambda: rclpy.spin_once(node, timeout_sec=.001)
        return

    # Reuse spin_once's executor so late Nav2 acceptance/cancel callbacks
    # can still run after this leg. Attach once, not for every ready reply.
    executor = rclpy.get_global_executor()
    added = executor.add_node(node)

    def spin():
        # Submit queries before draining callbacks. A timer taken last can
        # otherwise defer all eight replies until after the next board cycle.
        states.tick()
        deadline = time.monotonic_ns() + 9_000_000
        wait_ns = 1_000_000
        for i in range(48):
            remaining = deadline - time.monotonic_ns()
            if remaining <= 0:
                break
            executor.spin_once(timeout_sec=min(wait_ns, remaining) / 1e9)
            # Also service clock, AMCL and action callbacks between batches.
            wait_ns = 0
            if i < 5:
                continue
            if states.pending():
                # Drain the eight ready responses first, then block briefly
                # on DDS instead of repeatedly polling for a delayed one.
                if i >= 7:
                    wait_ns = 1_000_000
                continue
            # A callback just before 40 ms can otherwise cost a board cycle.
            due = states.next_query_ns()
            now = time.monotonic_ns()
            if due is None or now >= deadline or due > min(deadline, now + 1_000_000):
                break
            if now >= due:
                states.tick()
            else:
                wait_ns = due - now

    try:
        yield spin
    finally:
        if added:
            executor.remove_node(node)


class Terminal:
    """Read complete lines without blocking the board loop or accepting queued input."""

    def __init__(self, path='/dev/tty'):
        self.path = path
        self.key = self.watching = None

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

    def attended(self, leg):
        """A local watch is separate from route acceptance and the motor grant."""
        monitor = select.poll()
        monitor.register(self.fd, select.POLLERR | select.POLLHUP | select.POLLNVAL)
        if monitor.poll(0) or self.watching not in (None, leg):
            raise ValueError('lost local supervisor')
        if self.watching is None and self.confirm('S'+leg, '현장 감독 시작과 다른 진행·대기 목표 없음'):
            self.watching = leg
        return self.watching == leg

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
        elif r.can_preview(self.leg):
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


def _supervision(read_frame, context, sensors, dispatch):
    """No extra reader, clock substitution or inferred Nav2 idle from a reservation."""
    from .navigation import Observation
    from .field_sensors import SensorSnapshot
    from .nav2_transport import TransportSnapshot
    goal, odom, gid = context
    if type(sensors) is not SensorSnapshot or sensors.odom_gid != gid:
        raise ValueError('sensor and device odometry differ')
    if (type(dispatch) is not TransportSnapshot or dispatch.state == 'lost'
            or (dispatch.goal_id is not None and dispatch.goal_id != goal)):
        raise ValueError('missing or conflicting dispatch')
    obs, replan = read_frame((goal, deepcopy(odom), gid), sensors=sensors, dispatch=dispatch)
    if type(obs) is not Observation or obs.odom_gid != gid:
        raise ValueError('supervisor and device odometry differ')
    if obs.goal_id != dispatch.goal_id:
        raise ValueError('supervisor and Nav2 dispatch differ')
    # The independent supervisor's stamp is checked against the wheel budget.
    # FieldRuntime also charges the oldest sensor before accepting the frame.
    # LiveSensors.restrict validates voltage and near counts before combining
    # them. Taking a min/max here could mask an invalid supervisor value.
    if type(obs.no_active_goal) is not bool or type(obs.no_pending_dispatch) is not bool:
        raise ValueError('missing dispatch or lower-goal observation')
    return replace(obs, no_active_goal=obs.no_active_goal and not dispatch.outstanding,
                   no_pending_dispatch=obs.no_pending_dispatch and not dispatch.pending_dispatch), replan


@contextmanager
def _post_relay(drive, relay_files):
    """Pin the exact filter and geometry reviewed with this drive. No CLI fallback."""
    if not drive.complete():
        raise ValueError('incomplete drive')
    if drive.post_filter_sha256 is None:
        if relay_files is not None:
            raise ValueError('unreviewed post filter')
        yield None
        return
    if type(relay_files) is not tuple or len(relay_files) != 2:
        raise ValueError('missing reviewed filter and geometry')
    binary, profile = map(Path, relay_files)
    with checked_image(binary, drive.post_filter_sha256) as exe, checked_image(
            profile, drive.body_profile_sha256) as data:
        yield exe.fileno(), data.fileno()


def run_leg(node, executable, pair, leg, *, directory, drive, evidence, peer_gids,
            pose_gid, grid_gid, planner_gid, planner_status_gid, echo_gid, read_frame,
            wifi_clock=False, relay_files=None, laser_offset_m=None, onboard=False):
    """Entry point for the trusted, single-threaded C/D owner, never an HTTP handler.

    read_frame((reservation_uuid_or_None, paired_odom, odom_gid), sensors=..., dispatch=...) returns
    (independent C/D Observation, replan_or_None). The reservation identifies
    a request, not evidence of an active goal. The local device supplies
    original ROS localization, velocity, scan and occupancy measurements.
    For onboard, use a fresh local --onboard echo. For wifi_clock use --wifi.
    Pin the echo GID before each leg. An onboard request only selects a destination.
    No implicit attestations, cached poses, re-stamping or inferred plan ownership.
    Return only a confirmed arrival. Call separately with the same pair and ledger.
    """
    missing = stop_blockers(None, None, drive, evidence)
    if missing:
        raise ValueError(', '.join(missing))
    if (type(wifi_clock) is not bool or type(pair) is not F75Pair or leg not in ('F75', 'HOME')
            or type(read_frame) is not NativeStopReader or read_frame.node is not node
            or read_frame.peers != peer_gids or read_frame.observer.evidence is not None
            or not planner_status_gid or not peer_gids):
        raise ValueError('missing direct field inputs')
    if type(onboard) is not bool or (onboard and wifi_clock):
        raise ValueError('conflicting onboard and remote drive')
    updates = nullcontext()
    if onboard:
        from .onboard_supervision import OnboardSupervisor
        if type(read_frame.supervisor) is not OnboardSupervisor:
            raise ValueError('missing onboard supervisor')
        from .direct_clock import check_onboard_echo
        from experiments.nav2_guard_sim.locked_rpp.amcl_updates import f75_amcl_updates
        from .peer_nav import peer_arguments
        check_onboard_echo(node, echo_gid)
        updates = f75_amcl_updates(node)
        peer_arguments(node, peer_gids, onboard=True)
    pair.load(pair.revision)
    import rclpy
    from experiments.command_watchdog.continuous.live.field_sensors import checked_owner, sensor_session
    from .direct_clock import direct_clock

    path = Path(executable).resolve(strict=True)
    with checked_image(path, drive.host_sha256):
        binary = checked_owner(path)
    if relay_files is not None and laser_offset_m is None:
        raise ValueError('missing measured base-to-laser offset')
    with Terminal() as terminal, _post_relay(drive, relay_files) as relay, \
            sensor_session(node, relay=relay) as pins, device_control_session(
            node, binary, pair, pair.revision, directory=directory, radius_m=pair.radius_m,
            sensor_gids={k: pins[k] for k in ('/scan', '/moveit/imu_corrected')},
            peer_gids=peer_gids, grid_gid=grid_gid, onboard=onboard,
            direct_leg=leg, host_sha256=drive.host_sha256, post_relay=relay is not None,
            planner_gid=planner_gid, planner_status_gid=planner_status_gid) as (runtime, console), \
            direct_clock(node, runtime, echo_gid, wifi=wifi_clock, onboard=onboard) as tick, updates, \
            _owner_callbacks(node, states=read_frame.supervisor.states if onboard else None) as spin:
        feed = DirectFeed(node, pose_gid, grid_gid, lambda msg, source: runtime.grid(
            msg, source, revision=pair.revision, layer='raw_occupancy'), stop=read_frame)
        if relay is not None:
            feed.track_posts(pins[VIEW], raw_gid=pins['/moveit/scan_raw'],
                             offset_m=laser_offset_m, radius_m=pair.radius_m)
        runtime._direct_feed = feed
        operator = Operator(runtime, console, terminal, leg)
        start, last = time.monotonic(), None
        while rclpy.ok():
            spin()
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
            sensors, dispatch = runtime.direct_sources()
            if sensors is None:
                # No observations or approvals before the first complete frame.
                if time.monotonic() - start >= 120.:
                    raise TimeoutError('no complete sensor frame')
                continue
            if onboard:
                read_frame.supervisor.stage(runtime, terminal, leg, context, pose, sensors, dispatch)
            lifecycle_ns = read_frame.supervisor.states.good if onboard else None
            obs, replan = _supervision(read_frame, context, sensors, dispatch)
            supervision_stamp = obs.stamp
            if pose is None:
                # Warm-up frames still advance the sensor checks. No authority.
                obs = replace(obs, pose=None, localized=False)
            else:
                obs = direct_observation(obs, drive=drive, evidence=evidence, pose=pose,
                                         pose_gid=pose_gid, expected_pose_gid=pose_gid,
                                         velocity=velocity)
            obs = feed.restrict_posts(obs)
            runtime.step(obs, replan=replan, supervision_stamp=supervision_stamp,
                         lifecycle_ns=lifecycle_ns)
            if onboard:
                read_frame.supervisor.dispatched(context[0], runtime._transport.snapshot())
            result = operator.poll()
            if result:
                return result
        raise RuntimeError('ROS shutdown during field session')


def run_onboard_leg(node, executable, pair, *, directory, drive, evidence, map_gid=None,
                    expected_arrival=None, **settings):
    """The PC selects one leg. Only the robot holds the map, plan and live operator.

    Call from the independent robot-side supervisor after freezing HOME. The
    client can exit before any planning. Never reopen a completed outbound leg.
    """
    from .onboard_goal import inbox
    from .onboard_home import _pins
    from .onboard_supervision import onboard_reader
    from .onboard_nav import check_env
    from .previous_goal import previous_f75

    missing = stop_blockers(None, None, drive, evidence)
    if missing:
        raise ValueError(', '.join(missing))
    check_env(os.environ)
    if type(pair) is not F75Pair or settings.get('wifi_clock', False) is not False:
        raise ValueError('onboard F75 pair required')
    if 'read_frame' in settings or 'onboard' in settings or not settings.get('peer_gids'):
        raise ValueError('the onboard owner supplies its own reader')
    pair.load(pair.revision)
    with inbox(directory) as take:
        leg = take()
    previous = previous_f75(directory, pair.revision)
    if expected_arrival is not None and (leg != 'HOME' or previous != expected_arrival):
        raise ValueError('F75 arrival changed before return')
    if (leg not in ('F75', 'HOME') or (leg == 'HOME' and not previous)
            or (leg == 'F75' and (previous or (Path(directory)/'owner.db').exists()))):
        raise ValueError('expected F75 followed by a separate HOME request')
    # A destination may arrive long after the original HOME was captured.
    if _pins(node) != {b'M': map_gid, b'P': settings.get('pose_gid')}:
        raise ValueError('HOME sources changed while waiting for destination')
    with onboard_reader(node, settings['peer_gids']) as read_frame:
        return run_leg(node, executable, pair, leg, directory=directory, drive=drive,
                       evidence=evidence, read_frame=read_frame, onboard=True, **settings)
