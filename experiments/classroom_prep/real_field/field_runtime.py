"""Assemble the REAL server in an already supervised, serialized ROS owner.

There is intentionally no default watchdog, approval source or live launcher.
Only this local executor receives authenticated C/D measurements. The web
thread can prepare, submit an approved proposal, observe or request a stop.
"""
from contextlib import contextmanager
from dataclasses import dataclass, replace
from hashlib import file_digest
import math
from pathlib import Path
import time
from uuid import uuid4

from .budget_bench import _ns, estimate
from .field_clearance import SweptClearance
from .device_watchdog import DeviceWatchdog
from .field_inputs import read_action_path, read_grid, read_path
from .field_replay import ClockWindow
from .field_sensors import LiveSensors
from .navigation import FieldNavigation, Observation, _valid_gid
from .nav2_transport import Nav2Transport
from .plan_request import PlanRequest
from .planned_driver import PlannedDriver, Progress
from .progress import PlanUpdate, ProgressFrame


@dataclass(frozen=True)
class Issued:
    """Local watchdog telemetry in owner time, never a velocity request."""
    goal_id: str
    seq: int
    stamp: float
    velocity: tuple


@dataclass(frozen=True)
class Probe:
    seq: int
    wall_ns: int
    steady_ns: int


def _now():
    return time.monotonic_ns()/1e9


def _times():
    # Include preemption between these reads in the charged age.
    steady = time.monotonic_ns()
    return time.time_ns(), steady


class FieldRuntime:
    """One lifetime per owner. A fault stops the session, including in callbacks."""

    def __init__(self, node, watchdog, files, revision, ledger, *, radius_m,
                 sensor_gids, grid_gid, planner_gid, planner_status_gid=None):
        if (watchdog.mode != 'REAL' or not _valid_gid(grid_gid) or not _valid_gid(planner_gid)
                or node.get_parameter('use_sim_time').value is not False
                or node.get_clock().ros_time_is_active or node.count_publishers('/clock')):
            raise ValueError('expected non-simulated field dependencies')
        self._device = watchdog if isinstance(watchdog, DeviceWatchdog) else None
        self._device_frame = False
        self._latest_pair = self._direct_feed = self._grid_stamp = None
        self.revision = revision
        self._sensors = LiveSensors(sensor_gids)
        inputs = (*sensor_gids.values(), planner_gid, grid_gid)
        if planner_status_gid is not None:
            if not _valid_gid(planner_status_gid):
                raise ValueError('invalid planner status publisher')
            inputs += (planner_status_gid,)
        self._input_gids = frozenset(inputs)
        if len(self._input_gids) != len(inputs):
            raise ValueError('expected distinct field publishers')
        self._link = ClockWindow()
        self._planner_gid, self._grid_gid = planner_gid, grid_gid
        self._targets = files.load(revision)
        self._area = SweptClearance(files, revision, radius_m=radius_m, clock=_now)
        self._planner = (PlanRequest(node, planner_status_gid, clock=_now)
                         if planner_status_gid is not None else None)
        self._preview = self._planning = self._confirmation = self._last_planned = None
        self._preview_only = False
        self._driver = PlannedDriver(watchdog, self._area, clock=_now)
        self._node, self._output_gid = node, None
        self._transport = Nav2Transport(node, self._target_clear)
        self.owner = FieldNavigation(ledger, revision, files, self._transport, self._driver,
                                     clock=_now, clock_ns=time.time_ns)
        self._console = self._probe = self._permit = self._plan = self._pose = None
        self._sequence = 0

    def _output_ok(self):
        """Veto a second route to the base. Per-message provenance is still required."""
        try:
            publisher, = self._node.get_publishers_info_by_topic('/cmd_vel')
            gid = bytes(publisher.endpoint_gid)
            if (publisher.node_name != 'collision_monitor'
                    or publisher.topic_type != 'geometry_msgs/msg/TwistStamped'
                    or not _valid_gid(gid) or gid in self._input_gids):
                return False
            status = self._transport.status_gid
            if status is not None and (not _valid_gid(status) or status == gid
                                       or status in self._input_gids):
                return False
        except Exception:
            return False
        if self._output_gid is None:
            self._output_gid = gid
        return self._output_gid == gid

    def _target_clear(self, x, y):
        return self._output_ok() and self._area((x, y), (x, y))

    def _fault(self):
        self.owner.halt()
        raise ValueError('invalid field input, session held')

    def begin_probe(self):
        if self._probe is not None:
            self._fault()
        self._sequence += 1
        self._probe = Probe(self._sequence, *_times())
        return self._probe

    def end_probe(self, echo, t2_ns, t3_ns):
        """The caller authenticates the peer before delivering its echoed challenge."""
        wall, steady = _times()
        probe, self._probe = self._probe, None
        if (type(echo) is not Probe or echo != probe
                or not self._link.observe(probe.seq, probe.wall_ns, t2_ns, t3_ns, wall,
                                          probe.steady_ns, steady)):
            self._fault()

    def sensor(self, topic, message, gid, sequence):
        feed = self._direct_feed
        if feed and feed.stop is not None and topic in feed.stop.types:
            feed.stop.receive(topic, message, gid, sequence)
            return
        if feed and topic in feed.sources:
            feed.receive(topic, message, gid, sequence)
            return
        if not self._sensors.observe(topic, message, gid, sequence, *_times()):
            self._fault()
        if feed and topic == '/scan':
            feed.scanned(message)
        paired = self._sensors.paired_message()
        if paired is not None:
            self.owner.odometry(*paired)
            self._latest_pair = paired

    def poll_device(self):
        """Drain original DDS evidence until the next exact board group is ready.

        The caller must service this on its serialized executor, provide current
        independent interlocks to step(), then continue polling. No grants here.
        """
        try:
            if self._device is None:
                self._fault()
            while not self.paired_ready():
                if not self._device.receive_sensor(self.sensor):
                    return False
            self._device_frame = True
            return True
        except Exception:
            self.owner.halt()
            raise

    def frame_context(self):
        """Current reservation and exact odom sample for independent C/D checks."""
        if not self._device_frame or not self.paired_ready() or self._latest_pair is None:
            self._fault()
        ticket = self.owner.reservation()
        return ((ticket.goal_uuid if ticket else None, *self._latest_pair),
                self._sensors.odometry()[1])

    def direct_sources(self):
        """Take immutable sensor and dispatch facts on this same owner turn."""
        if not self._device_frame or self._direct_feed is None:
            self._fault()
        now = _times()
        sample = self._sensors.snapshot(*now)
        dispatch = self._transport.snapshot()
        if sample is None:
            if self.owner.reservation() is not None or dispatch.state != 'idle':
                self._fault()
            self._sensors.consume_startup(*now)
            self._device_frame = False
        return sample, dispatch

    def paired_ready(self):
        """Run step once per complete board tuple, irrespective of callback order."""
        return self._sensors.paired_ready()

    def grid(self, message, gid, *, revision, layer):
        try:
            snapshot = read_grid(message, gid, self._grid_gid, *_times(),
                                 revision=revision, layer=layer)
            if not self._area.update(snapshot):
                raise ValueError('invalid or stale occupancy')
            self._grid_stamp = snapshot.stamp
        except Exception:
            self.owner.halt()
            raise

    def pending(self):
        return self._console.pending()

    def can_preview(self, target):
        return self._area.current() and self.owner.can_preview(target)

    def begin_plan(self, proposal):
        """Compute only. Never grant permission from a planner response."""
        if self._preview and self._preview[0] != self.pending():
            self._preview = None
        if (self._planner is None or self._planning or self._preview or proposal is None
                or self._last_planned == proposal
                or proposal != self.pending() or not self._area.current()):
            raise ValueError('unavailable or busy planner')
        from .direct_trip import DirectLeg
        preview_only = not self.owner.can_plan(proposal.waypoint_id)
        if preview_only and (type(self._console) is not DirectLeg
                             or not self.owner.can_preview(proposal.waypoint_id)):
            raise ValueError('unavailable or busy planner')
        self._preview_only = preview_only
        self._planning = self._last_planned = proposal
        try:
            return self._planner.begin(proposal, self._targets[proposal.waypoint_id])
        except Exception:
            self._retire_planner()
            raise

    def _retire_planner(self):
        self._planning = self._preview = self._confirmation = None
        try:
            self.owner.halt()
        finally:
            self._planner.abort()

    def poll_plan(self):
        if self._confirmation:
            raise RuntimeError('poll the locally approved recheck instead')
        return self._poll()

    def _poll(self):
        if self._planning is None:
            return None
        try:
            ready = self.owner.can_preview if self._preview_only else self.owner.can_plan
            if (self._planning != self.pending() or not self._area.current()
                    or not ready(self._planning.waypoint_id)):
                raise ValueError('planning inputs changed')
            result = self._planner.poll()
            if result is None:
                return None
            if result.proposal != self._planning:
                raise ValueError('proposal changed')
            path, stamp = read_action_path(result.path, *_times())
        except Exception:
            self._retire_planner()
            raise
        if self._preview_only:
            # This query started without motion clearance. Never promote it
            # to a grant, even if the field cleared during the planner call.
            self._retire_planner()
            length = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
            raise RuntimeError(f'정지 중 경로 {length:.2f} m 계산 완료. 통과 공간 미확인으로 구동 보류')
        self._preview = self._planning, path, stamp
        self._planning = None
        return path, stamp

    def approve_after_recheck(self, proposal):
        """Local decision on a reviewed path. Allow only one matching fresh result."""
        if (not self._preview or self._planning or self._confirmation
                or proposal != self._preview[0] or proposal != self.pending()
                or not self.owner.can_plan(proposal.waypoint_id) or not self._area.current()):
            raise ValueError('no current proposal to verify')
        self._confirmation = _now(), self._preview[1]
        self._planning, self._preview = proposal, None
        try:
            return self._planner.recheck(proposal)
        except Exception:
            self._retire_planner()
            raise

    def poll_recheck(self):
        """Consume the decision once. A mismatch never submits a goal."""
        if self._confirmation is None:
            return None
        when, approved_path = self._confirmation
        result = self._poll()
        if result is None:
            return None
        self._confirmation = None
        proposal, path, stamp = self._preview
        self._preview = None
        if path != approved_path or not 0 <= _now() - when < 2.:
            raise ValueError('changed or expired approval, discard and request again')
        return self._submit(proposal, path, stamp, when)

    def approve(self, proposal, message=None, gid=None):
        """Local operator action for the specific previewed request and its fresh path."""
        if (proposal is None or self.owner.reservation() or not self._pose
                or self.pending() != proposal or not self.owner.can_plan(proposal.waypoint_id)):
            raise ValueError('expected a current local proposal and position')
        if self._planner is None:
            # External planner owner already associated this topic with the proposal.
            path, stamp = read_path(message, gid, self._planner_gid, *_times())
        else:
            if message is not None or gid is not None or not self._preview or self._preview[0] != proposal:
                raise ValueError('expected the original planner result')
            _, path, stamp = self._preview
            self._preview = None
        return self._submit(proposal, path, stamp, _now())

    def _submit(self, proposal, path, stamp, when):
        target = self._targets[proposal.waypoint_id][:2]
        points = (self._pose[:2], *path, target)
        if (not self._output_ok() or math.dist(points[0], path[0]) > .08
                or math.dist(path[-1], target) > .08
                or not all(self._area(a, b) for a, b in zip(points, points[1:]))):
            raise ValueError('path not verified')
        estimate(sum(math.dist(a, b) for a, b in zip(points, points[1:])))
        plan_id = uuid4().hex
        # The owner must continue polling while the HTTP response is in flight.
        future = self._console.grant_and_submit(
            proposal, self.owner.grant, plan_id=plan_id, path=path, plan_stamp=stamp,
            decided_at=when)
        self._permit = proposal.command_id, plan_id, stamp, path
        self._plan = None
        return future

    def pending_motor(self):
        """No permission until the actual driver reports its zero/lock window."""
        ticket = self.owner.reservation()
        if self._device is not None and ticket and self._permit:
            key = self._device.pending_motor()
            if key and key[0] == ticket.goal_uuid and self._permit[:2] == (ticket.command_id, key[1]):
                return key
        return None

    def approve_motor(self, goal_id, plan_id):
        """The direct console requires the current board prompt, even for API callers."""
        from .direct_trip import DirectLeg

        if isinstance(self._console, DirectLeg) and self.pending_motor() != (goal_id, plan_id):
            self._fault()
        ticket = self.owner.reservation()
        if (self._device is None or ticket is None or ticket.goal_uuid != goal_id
                or not self._permit or self._permit[:2] != (ticket.command_id, plan_id)
                or not self._device.approve_motor(goal_id, plan_id)):
            self._fault()
        return True

    def _progress(self, ticket, issued, replan):
        if (type(issued) is not Issued or not self._permit
                or self._permit[0] != ticket.command_id or issued.goal_id != ticket.goal_uuid):
            self._fault()
        _, key, stamp, path = self._permit
        update = None
        if self._plan is None:
            if replan is not None:
                self._fault()
            update = PlanUpdate(ticket.goal_uuid, key, self.revision, stamp, path)
        elif replan is not None:
            # A topic name alone cannot attribute a global plan to a goal.
            goal_id, message, gid = replan
            if goal_id != ticket.goal_uuid:
                self._fault()
            path, stamp = read_path(message, gid, self._planner_gid, *_times())
            update = PlanUpdate(goal_id, key, self.revision, stamp, path)
        self._plan = update or self._plan
        odom = self._sensors.odometry()
        if odom is None:
            self._fault()
        return Progress(ProgressFrame(ticket.goal_uuid, key, self.revision, self._plan.stamp,
                                      *odom, issued.seq, issued.stamp, issued.velocity,
                                      self._pose[:2]), update)

    def step(self, observation, *, issued=None, replan=None, supervision_stamp=None, lifecycle_ns=None):
        """One paired frame per cycle. No interpolation over lost sensor or driver data."""
        try:
            if type(observation) is not Observation:
                self._fault()
            wall, steady = _times()
            obs = self._sensors.restrict(observation, wall, steady)
            if self._direct_feed and self._grid_stamp is not None:
                obs = replace(obs, stamp=min(obs.stamp, self._grid_stamp))
            obs = self._link.restrict_robot(obs, wall, steady)
            obs = self._link.restrict(obs, wall, steady)
            if not self._output_ok():
                obs = replace(obs, navigation_ready=False)
            if not self._area.current():
                obs = replace(obs, clearance=False)
            self._pose = obs.pose
            ticket = self.owner.reservation()
            progress = None
            if isinstance(self._device, DeviceWatchdog):
                if not self._device_frame or issued is not None:
                    self._fault()
                self._device_frame = False
                if ticket is not None:
                    # One verified output per matched odometry cycle, including
                    # the pre-dispatch zero and the post-revoke stop samples.
                    when, speed = self._device.output()
                    issued = Issued(ticket.goal_uuid, self._sensors.odometry()[0], when, speed)
            if issued is not None or replan is not None:
                if ticket is None or not obs.valid(_now(), self.revision):
                    self._fault()
                progress = self._progress(ticket, issued, replan)
            if self._device is not None:
                if self._direct_feed:
                    # Charge both independent supervision and the actual new
                    # wheel tuple to the short decision deadline. Slower
                    # scan, pose anchor and grid retain their original times.
                    supervisor = _ns(supervision_stamp)
                    if not 0 < supervisor <= steady:
                        self._fault()
                    wheel = min(_ns(self._sensors.odometry()[1]), supervisor)
                    if not self._device.observe(obs, ticket, wheel_ns=wheel, lifecycle_ns=lifecycle_ns):
                        self._fault()
                elif not self._device.observe(obs, ticket):
                    self._fault()
            self.owner.step(obs, plan=progress)
        except Exception:
            self.owner.halt()
            raise


@contextmanager
def control_session(node, watchdog, files, revision, *, directory, radius_m,
                    sensor_gids, grid_gid, planner_gid, planner_status_gid=None, e_navigation=None):
    """Use local-only temporary goals or the E navigation routes, never both."""
    from .direct_trip import DirectLeg, F75Pair
    direct = type(files) is F75Pair
    if direct and e_navigation is not None:
        raise ValueError('temporary goals are local only')
    if not direct and e_navigation is None:
        # Resolve the merged E module before opening the owner or binding ports.
        # Import only the route adapter, not E's app or its demo endpoints.
        from web_control.app import navigation as e_navigation

    root = Path(directory)
    if (not root.is_dir() or root.is_symlink() or root.stat().st_mode & 0o077
            or any((p/'.git').exists() for p in (root.resolve(), *root.resolve().parents))):
        raise ValueError('use a private directory outside git')
    runtime = FieldRuntime(node, watchdog, files, revision, root/'owner.db',
                           radius_m=radius_m, sensor_gids=sensor_gids,
                           grid_gid=grid_gid, planner_gid=planner_gid,
                           planner_status_gid=planner_status_gid)
    try:
        if direct:
            runtime._console = DirectLeg(runtime.owner, revision)
            try:
                yield runtime, runtime._console
            finally:
                runtime.owner.halt()
                if runtime._planner is not None:
                    runtime._planner.abort()
            return
        from .server import FieldSession, serve
        from .web_control import FieldConsole
        with serve(FieldSession(), navigation=runtime.owner) as link, FieldConsole(
                *link, mode='REAL', revision=revision, database=root/'operator.db',
                e_navigation=e_navigation) as console, console.serve() as login:
            runtime._console = console
            try:
                yield runtime, login
            finally:
                runtime.owner.halt()
                if runtime._planner is not None:
                    runtime._planner.abort()
    finally:
        runtime.owner.close()


@contextmanager
def local_control_session(node, channel, files, revision, **settings):
    """One REAL reservation on an inherited socket. Close on all exit paths.

    The supervisor must start a fresh device-side serve_leg with independently
    verified inputs for each goal. No connection to the stationary probe or
    automatic return leg is created here.
    """
    from .local_watchdog import LocalWatchdog

    with channel:
        port = LocalWatchdog(channel, mode='REAL')
        with control_session(node, port, files, revision, **settings) as session:
            yield session


# The LiDAR and corrector are already running. The board owner's publishers
# do not exist until Popen, so a GID from a previous process must never be used.
_EXTERNAL = {'/scan': 'sensor_msgs/msg/LaserScan',
             '/moveit/imu_corrected': 'sensor_msgs/msg/Imu'}
_CHILD = {'/imu': ('moveit_field_owner', 'sensor_msgs/msg/Imu'),
          '/joint_states': ('moveit_field_owner', 'sensor_msgs/msg/JointState'),
          '/battery_state': ('moveit_field_owner', 'sensor_msgs/msg/BatteryState'),
          '/odom': ('moveit_field_odom', 'nav_msgs/msg/Odometry')}


def _device_sources(node, pins, process=None):
    """Reject conflicts immediately. Wait only for absent child publishers."""
    if (type(pins) is not dict or pins.keys() != _EXTERNAL.keys()
            or not all(_valid_gid(value) for value in pins.values())):
        raise ValueError('pin the running LiDAR and corrected IMU only')
    ids = dict(pins)
    deadline = time.monotonic() + 5.
    while True:
        if node.count_publishers('/clock') or (process is not None and process.poll() is not None):
            raise RuntimeError('simulated clock or field owner exited')
        for topic in (*_EXTERNAL, *_CHILD):
            endpoints = node.get_publishers_info_by_topic(topic)
            if topic in _CHILD and process is None:
                if endpoints:
                    raise ValueError('board publisher already present')
                continue
            if not endpoints and topic not in ids:
                continue
            if len(endpoints) != 1:
                raise ValueError('missing or competing sensor source')
            pub = endpoints[0]
            if (topic == '/moveit/imu_corrected' and
                    (pub.node_name != 'moveit_imu_corrector' or pub.node_namespace != '/')):
                raise ValueError('expected the driving IMU corrector')
            gid = bytes(pub.endpoint_gid)
            if (not _valid_gid(gid) or ids.setdefault(topic, gid) != gid
                    or (topic in _EXTERNAL and pub.topic_type != _EXTERNAL[topic])
                    or (topic in _CHILD and (pub.node_namespace != '/'
                        or (pub.node_name, pub.topic_type) != _CHILD[topic]))):
                raise ValueError('unexpected sensor source')
        if len(set(ids.values())) != len(ids):
            raise ValueError('sensor sources share a GID')
        if process is None:
            return ids
        if time.monotonic() >= deadline:
            raise TimeoutError('field sensor discovery incomplete')
        if ids.keys() == _EXTERNAL.keys() | _CHILD.keys():
            # Raw /imu is consumed and checked by the C++ owner itself.
            del ids['/imu']
            return ids
        time.sleep(.02)


@contextmanager
def checked_image(path, expected):
    """Bind the reviewed host image to the Linux descriptor actually executed."""
    import os
    import stat

    with path.open('rb') as image:
        info = os.fstat(image.fileno())
        if (not stat.S_ISREG(info.st_mode) or info.st_uid != os.geteuid()
                or info.st_mode & 0o022 or file_digest(image, 'sha256').hexdigest() != expected):
            raise ValueError('untrusted owner or host digest mismatch')
        yield image


@contextmanager
def device_control_session(node, executable, files, revision, *, sensor_gids,
                           peer_gids=None, direct_leg=None, host_sha256=None, post_relay=False, onboard=False,
                           **settings):
    """Single local supervisor; requires independent field evidence each step.

    No approval, goal, clock echo or fake observation is supplied here.
    Bring up the LiDAR and exact IMU corrector first. Supply only their
    trusted /scan and /moveit/imu_corrected publisher IDs in sensor_gids.
    """
    import os
    import socket
    import subprocess
    from contextlib import ExitStack

    path = Path(executable).resolve(strict=True)
    if (path.name != 'field_owner' or not path.is_file()
            or path.stat().st_mode & 0o022 or path.stat().st_uid != os.geteuid()
            or os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST'
            or os.environ.get('MOVEIT_FIELD_PTY') is not None):
        raise ValueError('expected a private local field build')
    from .peer_nav import peer_arguments
    args = peer_arguments(node, peer_gids, onboard=onboard)
    from .direct_trip import F75Pair
    direct = type(files) is F75Pair
    if onboard and not direct:
        raise ValueError('onboard control requires a direct F75 pair')
    if type(post_relay) is not bool or (post_relay and not direct):
        raise ValueError('post relay requires a direct F75 pair')
    if direct:
        if direct_leg not in ('F75', 'HOME') or not peer_gids or not host_sha256:
            raise ValueError('missing direct owner configuration')
        if not onboard:
            args[0] = '--supervised-f75'
        if post_relay:
            args[0] += '-post'
        if direct_leg == 'HOME':
            from .previous_goal import previous_f75
            previous = previous_f75(settings['directory'], revision)
            if not previous:
                raise ValueError('no completed F75 in this ledger')
            args.append(previous)
    elif direct_leg is not None or host_sha256 is not None:
        raise ValueError('temporary owner settings outside F75')
    pins = _device_sources(node, sensor_gids)
    with ExitStack() as stack:
        control, child, proof, evidence = [
            stack.enter_context(s) for _ in range(2)
            for s in socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)]
        device = DeviceWatchdog(control, proof, direct=direct, onboard=onboard)
        child_options = {}
        if direct:
            image = stack.enter_context(checked_image(path, host_sha256))
            fd = image.fileno()
            child_options = dict(executable=f'/proc/self/fd/{fd}', pass_fds=(fd,))
        proc = subprocess.Popen([path, *args], stdin=child, stdout=evidence, **child_options)
        child.close()
        evidence.close()
        try:
            sources = _device_sources(node, pins, proc)
            peer_arguments(node, peer_gids, onboard=onboard)
            with control_session(node, device, files, revision,
                                 sensor_gids=sources, **settings) as session:
                yield session
        finally:
            device.close()
            # Allow the writer to invalidate and attempt zero on peer loss.
            # Never kill a running board owner as a substitute for a stop.
            if proc.wait(timeout=3) != 0:
                raise RuntimeError('field owner held; check the board before reusing it')
