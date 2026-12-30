"""Exercise REAL admission with synthetic messages and no graph or motor channel."""
from dataclasses import replace
import math
import socket
from types import SimpleNamespace
from unittest.mock import Mock

import httpx
import pytest

from . import field_runtime as runtime
from . import device_watchdog
from .test_destinations import packet, EXTRA
from .test_field_inputs import grid, path
from .test_field_sensors import SOURCES, messages
from .test_navigation import initial_observation
from .test_planned_driver import Endpoint, Virtual
from .test_web_control import ROOT, action, e_adapter, prepare


PLANNER = b'p'*16
GRID = b'g'*16


class Stand(Virtual):
    mode = 'REAL'  # Test double only. Does not implement hardware writes.

    def __init__(self):
        self.seq = 0
        self.t = 10.
        self.nav = Endpoint()
        self.node = Mock()
        self.node.get_parameter.return_value.value = False
        self.node.get_clock.return_value.ros_time_is_active = False
        self.node.count_publishers.return_value = 0
        self.output = SimpleNamespace(node_name='collision_monitor',
                                      topic_type='geometry_msgs/msg/TwistStamped',
                                      endpoint_gid=b'v'*16)
        self.node.get_publishers_info_by_topic.return_value = [self.output]

    def ns(self):
        return round(self.t*1e9)

    def update(self, *, x=0., yaw=0., near=False):
        self.seq += 1
        self.t += .048
        challenge = self.live.begin_probe()
        self.t += .002
        self.live.end_probe(challenge, self.ns()-1_000_000, self.ns()-1_000_000)
        rows = messages(self.ns()-5_000_000)
        rows['/odom'].pose.pose.position.x = x
        angle = rows['/odom'].pose.pose.orientation
        angle.z, angle.w = math.sin(yaw / 2), math.cos(yaw / 2)
        if near:
            rows['/scan'].ranges[1] = .16
        for topic, msg in rows.items():
            self.live.sensor(topic, msg, SOURCES[topic], self.seq)
        data = grid()
        self.stamp(data)
        self.live.grid(data, GRID, revision=self.revision, layer='raw_occupancy')
        self.obs = initial_observation(self.t, self.revision, (x, 0., yaw))
        if self.nav.goal_id:
            self.obs = replace(self.obs, goal_id=self.nav.goal_id)

    def stamp(self, msg):
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(self.ns()-5_000_000, 10**9)
        return msg

    def preview(self):
        self.update()
        self.live.step(self.obs)
        prepare(self.client, 'G2', self.revision).raise_for_status()
        self.proposal = self.live.pending()
        self.path = self.stamp(path())
        for pose in self.path.poses:
            self.stamp(pose)
        self.path.poses[-1].pose.position.x = 1.029
        self.path.poses[-1].pose.position.y = 0.

    def issue(self, speed=0., turn=0., **kw):
        issued = runtime.Issued(self.goal, self.seq, self.t, (speed, turn))
        self.live.step(self.obs, issued=issued, **kw)

    def start(self):
        self.preview()
        future = self.live.approve(self.proposal, self.path, PLANNER)
        self.goal = future.result(timeout=5)['goal_uuid']
        self.update()
        self.issue()
        assert self.nav.goal_id == self.goal
        assert self.bound.leg.planned_m == pytest.approx(1.029)
        self.nav.state = 'active'

    def state(self):
        return self.live.owner.get(self.proposal.command_id)['state']


@pytest.fixture
def rig(tmp_path, monkeypatch):
    r = Stand()
    files, r.revision = packet(tmp_path/'input', extra={**EXTRA, 'G2': dict(x=1.029, y=0., yaw=0.)})
    r.files = files
    monkeypatch.setattr(runtime, 'time', SimpleNamespace(monotonic_ns=r.ns, time_ns=r.ns))
    monkeypatch.setattr(runtime, 'Nav2Transport', lambda *a: r.nav)
    with runtime.control_session(
            r.node, r, files, r.revision, directory=tmp_path, radius_m=.04,
            sensor_gids=SOURCES, grid_gid=GRID, planner_gid=PLANNER,
            e_navigation=e_adapter()) as (r.live, (port, key)):
        with httpx.Client(base_url=f'http://127.0.0.1:{port}', trust_env=False,
                          headers={'Authorization': 'Bearer ' + key}) as r.client:
            yield r


@pytest.fixture
def device(rig, monkeypatch):
    """Exercise the real observation checks while keeping the stand's virtual driver."""
    control, peer = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    proofs, listener = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    with control, peer, proofs, listener:
        monkeypatch.setattr(device_watchdog, 'time', SimpleNamespace(monotonic_ns=rig.ns))
        port = Mock(wraps=device_watchdog.DeviceWatchdog(control, proofs))
        monkeypatch.setattr(rig.live, '_device', port)
        yield port


def test_device_observes_restricted_report_without_automatic_approval(rig, device):
    rig.start()
    rig.update()
    rig.issue()
    obs, ticket = device.observe.call_args.args
    assert ticket == rig.live.owner.reservation() and obs.goal_id == rig.goal
    assert rig.obs.voltage == 11.8 and obs.voltage == 11.5
    device.approve_motor.assert_not_called()
    device.approve_motor.return_value = True
    plan = rig.bound.leg.plan_id
    assert rig.live.approve_motor(rig.goal, plan) is True
    device.approve_motor.assert_called_once_with(rig.goal, plan)


@pytest.mark.parametrize('fault', ['near', 'output', 'grid'])
def test_device_never_receives_unrestricted_clearance(rig, device, monkeypatch, fault):
    rig.start()
    rig.update(near=fault == 'near')
    if fault == 'output':
        rig.output.node_name = 'docking_server'
    elif fault == 'grid':
        monkeypatch.setattr(rig.live._area, 'current', lambda: False)
    assert rig.obs.valid(rig.t, rig.revision)
    device.observe.reset_mock()
    with pytest.raises(ValueError):
        rig.live.step(rig.obs)
    device.observe.assert_called_once()
    obs, ticket = device.observe.call_args.args
    assert ticket.goal_uuid == rig.goal and not obs.valid(rig.t, rig.revision)
    if fault == 'near':
        assert obs.raw_near_hits > 0
    elif fault == 'output':
        assert not obs.navigation_ready
    else:
        assert not obs.clearance
    with pytest.raises(ValueError):
        rig.live.approve_motor(rig.goal, rig.bound.leg.plan_id)
    device.approve_motor.assert_not_called()
    assert rig.revoked and rig.nav.canceled and rig.state() == 'REVIEW'


@pytest.mark.parametrize('fault', ['goal', 'plan', 'refusal'])
def test_motor_grant_needs_ticket_plan_and_device_acceptance(rig, device, fault):
    rig.start()
    goal = 'wrong' if fault == 'goal' else rig.goal
    plan = 'wrong' if fault == 'plan' else rig.bound.leg.plan_id
    with pytest.raises(ValueError):
        rig.live.approve_motor(goal, plan)
    if fault == 'refusal':
        # The device itself has no executing binding on this virtual stand.
        device.approve_motor.assert_called_once_with(goal, plan)
    else:
        device.approve_motor.assert_not_called()
    assert rig.revoked and rig.nav.canceled and rig.state() == 'REVIEW'


@pytest.mark.parametrize('terminal_first', [False, True])
def test_control_session_accepts_new_plan_but_never_extends_cap(rig, terminal_first):
    rig.start()
    leg = rig.bound.leg
    for i in range(math.ceil(1.029/.0015)):
        x = .0015*i
        rig.update(x=x)
        plan = None
        if i == 200:
            rig.path.poses[0].pose.position.x = x
            for pose in rig.path.poses:
                rig.stamp(pose)
            plan = rig.goal, rig.stamp(rig.path), PLANNER
        rig.issue(.03, replan=plan)
    rig.stopped = Mock(wraps=rig.stopped)
    rig.update(x=1.029)
    if terminal_first:
        rig.nav.state = 'succeeded'
    rig.issue()
    # The owner cannot get another sensor tuple from the device until a
    # stop transaction reads the board. A bare revoke has no such receipt.
    rig.stopped.assert_called_once_with(rig.bound, rig.beat.seq+1)
    assert rig.revoked and not rig.released
    assert rig.beat.binding.leg == leg and leg.distance_m == pytest.approx(1.029*1.1)
    rig.nav.state = 'succeeded'
    for _ in range(50):
        if rig.state() == 'ARRIVED':
            break
        rig.update(x=1.029)
        rig.live.step(rig.obs)
    assert rig.released and rig.state() == 'ARRIVED'
    assert rig.client.get(ROOT).raise_for_status().json()['receipt']['state'] == 'ARRIVED'


@pytest.mark.parametrize('failure', ['outside', 'gid', 'expired', 'clock', 'stale_grid'])
def test_gate_never_dispatches_a_stale_or_different_plan(rig, failure):
    rig.preview()
    source = PLANNER
    if failure == 'outside':
        rig.path.poses[-1].pose.position.x = .6
    elif failure == 'gid':
        source = GRID
    elif failure == 'expired':
        rig.path.poses[-1].header.stamp.sec -= 1
    elif failure == 'clock':
        rig.live.step(replace(rig.obs, clock_ok=False))
    elif failure == 'stale_grid':
        rig.t += .18
        for pose in rig.path.poses:
            rig.stamp(pose)
        rig.stamp(rig.path)
    from mission_manager.navigation_commands import NavigationError
    with pytest.raises((ValueError, NavigationError)):
        rig.live.approve(rig.proposal, rig.path, source)
    assert not rig.nav.sent


@pytest.mark.parametrize('failure', ['probe', 'clock_gap', 'replan', 'gid', 'near', 'missing'])
def test_invalid_live_sources_revoke_the_same_goal(rig, failure):
    rig.start()
    rig.update()
    rig.issue(.03)
    if failure == 'missing':
        rig.update()
        rig.live.step(rig.obs)
    else:
        with pytest.raises(ValueError):
            if failure == 'probe':
                probe = rig.live.begin_probe()
                rig.live.end_probe(replace(probe, seq=0), rig.ns(), rig.ns())
            elif failure == 'clock_gap':
                rig.t += .18
                rig.update()
            elif failure == 'replan':
                rig.update()
                rig.issue(.03, replan=('f'*32, rig.path, PLANNER))
            elif failure == 'gid':
                rig.live.sensor('/odom', messages(rig.ns())['/odom'], b'u'*16, rig.seq+1)
            elif failure == 'near':
                rig.update(near=True)
                rig.issue(.03)
    assert rig.revoked and rig.nav.canceled and rig.state() == 'REVIEW'


def test_docking_bypass_between_preview_and_submit(rig):
    rig.preview()
    publishers = rig.node.get_publishers_info_by_topic
    publishers.return_value.append(SimpleNamespace(node_name='docking_server'))
    assert not rig.live._target_clear(1.029, 0.)
    publishers.assert_called_with('/cmd_vel')
    with pytest.raises(ValueError):
        rig.live.approve(rig.proposal, rig.path, PLANNER)
    assert not rig.nav.sent


@pytest.mark.parametrize('change', ['docking', 'duplicate', 'restarted', 'type', 'missing', 'error'])
def test_output_change_revokes_motion(rig, change):
    rig.start()
    publishers = rig.node.get_publishers_info_by_topic
    if change == 'duplicate':
        publishers.return_value.append(SimpleNamespace(node_name='docking_server'))
    elif change == 'docking':
        rig.output.node_name = 'docking_server'
    elif change == 'restarted':
        rig.output.endpoint_gid = b'w'*16
    elif change == 'type':
        rig.output.topic_type = 'geometry_msgs/msg/Twist'
    elif change == 'missing':
        publishers.return_value = []
    else:
        publishers.side_effect = RuntimeError
    rig.update()
    with pytest.raises(ValueError):
        rig.issue(.03)
    assert rig.revoked and rig.nav.canceled and rig.state() == 'REVIEW'


def test_sim_and_memory_endpoints_rejected_before_acceptance(rig, tmp_path):
    for node, port in ((Mock(), rig), (rig.node, Virtual())):
        with pytest.raises(ValueError):
            runtime.FieldRuntime(node, port, rig.files, rig.revision, tmp_path/'other',
                                 radius_m=.04, sensor_gids=SOURCES,
                                 grid_gid=GRID, planner_gid=PLANNER)


def test_ordinary_planner_cannot_fall_back_to_f75_preview(rig, monkeypatch):
    rig.preview()
    planner = rig.live._planner = Mock()
    # Readiness can expire after the UI prepared its proposal.
    monkeypatch.setattr(rig.live.owner, 'can_preview', lambda _: True)
    monkeypatch.setattr(rig.live.owner, 'can_plan', lambda _: False)
    with pytest.raises(ValueError, match='unavailable'):
        rig.live.begin_plan(rig.proposal)
    planner.begin.assert_not_called()
    assert not rig.nav.sent


def test_local_planner_result_never_auto_grants_or_switches_target(rig):
    rig.preview()
    planner = rig.live._planner = Mock()
    planner.poll.side_effect = [None, SimpleNamespace(proposal=rig.proposal, path=rig.path)]
    rig.live.begin_plan(rig.proposal)
    planner.begin.assert_called_once_with(rig.proposal, (1.029, 0., 0.))
    assert rig.live.poll_plan() is None
    points, _ = rig.live.poll_plan()
    assert points[-1] == (1.029, 0.)
    assert rig.live.owner.reservation() is None
    with pytest.raises(ValueError):
        rig.live.approve(rig.proposal, rig.path, PLANNER)
    future = rig.live.approve(rig.proposal)
    rig.goal = future.result(timeout=5)['goal_uuid']
    # A new ticket can appear during the first sensor callback. No contact
    # with Nav2 until matched board telemetry is available for the new UUID.
    rig.update()
    rig.live.step(rig.obs)
    assert rig.state() == 'ACCEPTED' and not rig.nav.sent
    rig.update()
    rig.issue()
    assert rig.nav.goal_id == rig.goal


def test_no_fresh_telemetry_does_not_extend_admission(rig):
    rig.preview()
    rig.live.approve(rig.proposal, rig.path, PLANNER).result(timeout=5)
    for _ in range(4):
        rig.update()
        rig.live.step(rig.obs)
    assert rig.state() == 'REVIEW' and not rig.nav.sent


def test_planning_cannot_outlive_withdrawal(rig):
    rig.preview()
    planner = rig.live._planner = Mock()
    rig.live.begin_plan(rig.proposal)
    action(rig.client, rig.proposal, 'discard').raise_for_status()
    with pytest.raises(ValueError):
        rig.live.poll_plan()
    planner.abort.assert_called_once()
    assert not rig.nav.sent


def test_discard_after_planning_cannot_reuse_original_result(rig):
    rig.preview()
    planner = rig.live._planner = Mock()
    planner.poll.return_value = SimpleNamespace(proposal=rig.proposal, path=rig.path)
    rig.live.begin_plan(rig.proposal)
    rig.live.poll_plan()
    action(rig.client, rig.proposal, 'discard').raise_for_status()
    prepare(rig.client, 'S1', rig.revision).raise_for_status()
    next_proposal = rig.live.pending()
    rig.live.begin_plan(next_proposal)
    with pytest.raises(ValueError):
        rig.live.approve(next_proposal)
    assert planner.begin.call_count == 2 and not rig.nav.sent


@pytest.mark.parametrize('variation', ['match', 'changed', 'expired'])
def test_approval_allows_one_fresh_identical_plan_after_human_review(rig, variation):
    rig.preview()
    planner = rig.live._planner = Mock()
    planner.poll.return_value = SimpleNamespace(proposal=rig.proposal, path=rig.path)
    rig.live.begin_plan(rig.proposal)
    rig.live.poll_plan()
    for _ in range(60):  # original plan is no longer fresh
        rig.update()
        rig.live.step(rig.obs)
    rig.live.approve_after_recheck(rig.proposal)
    planner.recheck.assert_called_once_with(rig.proposal)
    with pytest.raises(RuntimeError):
        rig.live.poll_plan()
    if variation == 'expired':
        for _ in range(41):
            rig.update()
            rig.live.step(rig.obs)
    for pose in rig.path.poses:
        rig.stamp(pose)
    rig.stamp(rig.path)
    if variation == 'changed':
        rig.path.poses[-1].pose.position.x -= .001
    if variation == 'match':
        assert rig.live.poll_recheck().result(timeout=5)['state'] == 'ACCEPTED'
    else:
        with pytest.raises(ValueError):
            rig.live.poll_recheck()
        assert rig.live.owner.reservation() is None and not rig.nav.sent
        with pytest.raises(ValueError):
            rig.live.begin_plan(rig.proposal)
    assert rig.live.poll_recheck() is None


def test_input_with_shared_gid_cannot_be_configured(rig, tmp_path):
    with pytest.raises(ValueError, match='distinct field publishers'):
        runtime.FieldRuntime(rig.node, rig, rig.files, rig.revision, tmp_path/'other',
                             radius_m=.04, sensor_gids=SOURCES,
                             grid_gid=SOURCES['/scan'], planner_gid=PLANNER)


@pytest.mark.parametrize('other', [PLANNER, GRID, SOURCES['/odom'], Endpoint.status_gid])
def test_output_with_shared_gid_cannot_be_pinned(rig, other):
    rig.output.endpoint_gid = other
    rig.update()
    rig.live.step(rig.obs)
    assert not rig.live.owner.context()['waypoints']


def test_e_http_real_round_trip_without_ros_or_devices(tmp_path, monkeypatch):
    """Real E routes and Nav2Transport, with the action client and sensors simulated."""
    from concurrent.futures import Future
    import sqlite3

    import rclpy.action
    from action_msgs.msg import GoalStatus
    from builtin_interfaces.msg import Time
    from nav2_msgs.action import NavigateToPose

    from . import nav2_transport

    rig = Stand()
    distance = 1.029
    files, rig.revision = packet(tmp_path/'input',
                                 extra={**EXTRA, 'G2': dict(x=distance, y=0., yaw=0.)})
    monkeypatch.setattr(runtime, 'time', SimpleNamespace(monotonic_ns=rig.ns, time_ns=rig.ns))
    monkeypatch.setattr(nav2_transport, 'time', SimpleNamespace(monotonic=lambda: rig.t))
    status = SimpleNamespace(endpoint_gid=b'n'*16)
    node = rig.node
    node.get_publishers_info_by_topic.side_effect = lambda name: [
        rig.output if name == '/cmd_vel' else status]
    node.count_services.return_value = 1
    node.resolve_topic_name.return_value = '/navigate_to_pose'
    node.get_clock.return_value.now.return_value.to_msg.return_value = Time(sec=10)
    client = Mock()
    client.server_is_ready.return_value = True
    monkeypatch.setattr(rclpy.action, 'ActionClient', lambda *a: client)

    def leg(target, start, end):
        prepare(rig.client, target, rig.revision).raise_for_status()
        rig.proposal = rig.live.pending()
        assert action(rig.client, rig.proposal).status_code == 409
        plan = rig.stamp(path())
        for pose, x in zip(plan.poses, (start, end)):
            rig.stamp(pose)
            pose.pose.position.x = x
            pose.pose.orientation.z, pose.pose.orientation.w = 0., 1.
        receipt = rig.live.approve(rig.proposal, plan, PLANNER).result(timeout=5)
        assert receipt['state'] == 'ACCEPTED'
        rig.goal = receipt['goal_uuid']
        accepted = client.send_goal_async.return_value = Future()
        rig.update(x=start)
        rig.obs = replace(rig.obs, goal_id=None)
        rig.issue()
        (goal,), kwargs = client.send_goal_async.call_args
        assert isinstance(goal, NavigateToPose.Goal) and goal.pose.pose.position.x == end
        uid = kwargs['goal_uuid']
        assert bytes(uid.uuid).hex() == rig.goal
        handle = Mock(accepted=True, goal_id=uid)
        result = handle.get_result_async.return_value = Future()
        accepted.set_result(handle)
        rig.update(x=start)
        rig.issue()
        assert rig.client.get(ROOT).json()['receipt']['state'] == 'NAVIGATING'

        def rotate(x, direction):
            # One synthetic half-turn in 629 frames of 50 ms.
            for i in range(629):
                yaw = math.pi * (i if direction > 0 else 629-i) / 629
                rig.update(x=x, yaw=yaw)
                rig.issue(turn=direction * math.pi / (629*.05))

        if target == 'HOME':
            rotate(start, 1)
        for i in range(686):
            rig.update(x=start+(end-start)*i/686, yaw=math.pi if target == 'HOME' else 0.)
            rig.issue(.03)
        if target == 'HOME':
            rotate(end, -1)
        rig.update(x=end)
        rig.issue()
        assert rig.revoked and not rig.released
        result.set_result(NavigateToPose.Impl.GetResultService.Response(
            status=GoalStatus.STATUS_SUCCEEDED))
        for _ in range(50):
            rig.update(x=end)
            rig.live.step(rig.obs)
            if rig.state() == 'ARRIVED':
                break
        assert rig.released and rig.state() == 'ARRIVED'
        assert rig.client.get(ROOT).json()['receipt']['state'] == 'ARRIVED'
        return rig.proposal.command_id, rig.goal

    with runtime.control_session(
            node, rig, files, rig.revision, directory=tmp_path, radius_m=.04,
            sensor_gids=SOURCES, grid_gid=GRID, planner_gid=PLANNER) as (rig.live, (port, key)):
        rig.nav = rig.live._transport
        with httpx.Client(base_url=f'http://127.0.0.1:{port}', trust_env=False,
                          headers={'Authorization': 'Bearer ' + key}) as rig.client:
            rig.update()
            rig.live.step(rig.obs)
            assert rig.client.get(ROOT).json()['context']['mode'] == 'REAL'
            first = leg('G2', 0., distance)
            assert rig.client.get(ROOT).json()['context']['waypoints'] == ['HOME']
            # Receipt alone does not release the previous observation's UUID.
            assert not rig.live.owner.can_plan('HOME')
            rig.update(x=distance)
            rig.live.step(replace(rig.obs, goal_id=None))
            assert rig.live.owner.can_plan('HOME')
            # The virtual board relinquished the first binding.
            rig.revoked = rig.released = False
            del rig.halt
            second = leg('HOME', distance, 0.)
            assert first[0] != second[0] and first[1] != second[1]
            assert client.send_goal_async.call_count == 2
            assert rig.client.get(ROOT).json()['context']['waypoints'] == []
    with sqlite3.connect(tmp_path/'operator.db') as db:
        assert db.execute('SELECT waypoint_id, attempts, state FROM nav_commands ORDER BY rowid'
                          ).fetchall() == [('G2', 1, 'ARRIVED'), ('HOME', 1, 'ARRIVED')]


def test_device_packets_preserve_actual_source_and_drive_restrictions(rig, monkeypatch):
    from rclpy.serialization import serialize_message
    from .test_device_watchdog import Session
    raw = Session()
    with raw.c, raw.p:
        monkeypatch.setattr(rig.live, '_device', raw.port)
        try:
            assert not rig.live.poll_device()
            assert raw.c.recv(64) == b'sensors'
            rows = messages(rig.ns()-5_000_000)
            rows['/scan'].ranges[57] = .164
            for topic in ('/scan', '/battery_state', '/joint_states', '/moveit/imu_corrected',
                          '/odom'):
                raw.p.send(topic.encode() + b'\0' + SOURCES[topic] +
                           (42).to_bytes(8, 'little') + serialize_message(rows[topic]))
            assert rig.live.poll_device()
            assert rig.live.paired_ready()
            obs = initial_observation(rig.t, rig.revision, (0., 0., 0.))
            restricted = rig.live._sensors.restrict(
                replace(obs, odom_gid=SOURCES['/odom']), rig.ns(), rig.ns())
            assert restricted.voltage == pytest.approx(11.5)
            assert restricted.raw_near_hits == 1 and not restricted.valid(rig.t, rig.revision)
        finally:
            raw.port.close()
