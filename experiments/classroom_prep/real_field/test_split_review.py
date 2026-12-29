"""Synthetic history only. No ROS context, services, sensors or connections."""
import json
import math
from dataclasses import replace

import pytest

from . import relative_preview
from .test_navigation import initial_observation, odometry
from .test_relative_preview import GID, pose

pytest.importorskip('nav2_msgs.action')
NS = 10**9
HOME = (1., -2., math.pi / 2)
F75 = (1., -1.25, -math.pi / 2)


def review():
    return relative_preview.SplitReview(
        pose(HOME[2]), GID, GID, 10*NS, 10*NS-60_000_000, revision='demo')


def parked(now):
    return [(now - 4_100_000_000 + i*50_000_000, 0., (0., 0.), (0., 0.),
             (0., 0., 0.), 9.81) for i in range(81)]


def departure(returning=False):
    now = (75 if returning else 10) * NS
    return dict(waypoint='HOME' if returning else 'F75',
                observation=initial_observation(now / NS, 'demo', F75 if returning else HOME),
                command_id='second' if returning else 'first',
                approved_ns=now - 50_000_000, now_ns=now, parked=parked(now))


def arrival(goal, returning=False):
    terminal = (133 if returning else 68) * NS
    stamps = [terminal + i * 100_000_000 for i in range(1, 24)]
    obs = initial_observation(stamps[-1]/NS, 'demo', HOME if returning else F75)
    return dict(goal_uuid=goal.goal_uuid, accepted=True, status=4, error_code=0,
                follow_path_status=4, zero_verified=True, terminal_ns=terminal,
                observation=replace(obs, goal_id=goal.goal_uuid),
                idle_samples=[(odometry(t), t, t) for t in stamps])


def returned():
    trial = review()
    out = trial.prepare(**departure())
    trial.finish(**arrival(out))
    return trial


def test_review_two_separate_nav2_goals_with_frozen_origin():
    from nav2_msgs.action import NavigateToPose
    import rclpy

    trial = review()
    ids = set()
    for back, xyz in ((False, F75), (True, HOME)):
        goal = trial.prepare(**departure(back))
        assert goal.waypoint == ('HOME' if back else 'F75')
        assert goal.motion_authorized is False and goal.nominal_s == pytest.approx(57.11593)
        assert len(bytes.fromhex(goal.goal_uuid)) == 16 and int(goal.goal_uuid, 16)
        ids.add(goal.goal_uuid)
        print(f'{goal.waypoint} nominal_s={goal.nominal_s:.2f} imu_margin_s={goal.imu_margin_s:.2f}')
        msg = goal.message()
        assert isinstance(msg, NavigateToPose.Goal) and msg.pose.header.frame_id == 'map'
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        assert (p.x, p.y, 2 * math.atan2(q.z, q.w)) == pytest.approx(xyz)
        p.x += .5  # detached message cannot replace the frozen original HOME
        trial.finish(**arrival(goal, back))
    assert len(ids) == 2 and not rclpy.ok()
    assert trial.report() == dict(mode='OFFLINE', motion_authorized=False, reviewed=['F75', 'HOME'])
    print(json.dumps(trial.report()))
    with pytest.raises(ValueError):
        trial.prepare(**departure())


@pytest.mark.parametrize('fault', ['order', 'duplicate', 'restart', 'reused_id', 'stale_approval',
                                   'wrong_map', 'not_parked', 'old_fit', 'old_start', 'imu_age',
                                   'insufficient_fit', 'unverified', 'changed_source'])
def test_no_reordering_or_reused_departure(fault):
    trial = review()
    first = departure()
    if fault == 'order':
        first['waypoint'] = 'HOME'
    elif fault == 'old_start':
        first['now_ns'] += 180_000_000
        first['observation'] = replace(first['observation'], stamp=10.18)
    else:
        goal = trial.prepare(**first)
        if fault != 'duplicate':
            trial.finish(**arrival(goal))
            first = departure(True)
            if fault == 'restart':
                trial = review()
            elif fault == 'reused_id':
                first['command_id'] = 'first'
            elif fault == 'stale_approval':
                first.update(now_ns=78*NS, approved_ns=76*NS,
                             observation=replace(first['observation'], stamp=78.))
            elif fault == 'old_fit':
                # Nominal budget fits, but calibration began before F75 handoff.
                first['parked'] = parked(74*NS)
            elif fault == 'imu_age':
                first.update(now_ns=108*NS, approved_ns=108*NS-1,
                             observation=replace(first['observation'], stamp=108.))
            elif fault == 'insufficient_fit':
                first['parked'].pop()
            elif fault == 'not_parked':
                first['parked'][3] = (*first['parked'][3][:3], (.1, .1), (0., 0., 0.), 9.81)
            else:
                fields = {'wrong_map': dict(revision='other'), 'unverified': dict(clock_ok=False),
                          'changed_source': dict(odom_gid=b'x'*16)}
                first['observation'] = replace(first['observation'], **fields[fault])
    with pytest.raises(ValueError):
        trial.prepare(**first)
    assert trial.report()['motion_authorized'] is False
    with pytest.raises(ValueError):
        trial.prepare(**departure(True))


@pytest.mark.parametrize('changes', [
    dict(accepted=False), dict(status=6), dict(error_code=1), dict(error_code=False),
    dict(goal_uuid='a'*32), dict(follow_path_status=2), dict(zero_verified=False),
    dict(idle_samples=[]), dict(terminal_ns=69*NS), dict(terminal_ns=9*NS),
    dict(pose=HOME), dict(pose=(1., -1.25, math.pi / 2)), dict(goal_id=None),
    dict(stopped=False), dict(no_pending_dispatch=False), dict(no_active_goal=False),
    dict(stamp=70.12), dict(odom_gid=b'q'*16)])
def test_invalid_arrival_never_unlocks_home(changes):
    trial = review()
    goal = trial.prepare(**departure())
    data = arrival(goal)
    if changes.keys() <= data.keys():
        data.update(changes)
    else:
        data['observation'] = replace(data['observation'], **changes)
    with pytest.raises(ValueError):
        trial.finish(**data)
    assert not trial.report()['reviewed']
    with pytest.raises(ValueError):
        trial.prepare(**departure(True))


def test_duplicate_arrival_and_wrong_session_receipt_cannot_resume():
    trial = returned()
    other = review()
    foreign = other.prepare(**departure())
    with pytest.raises(ValueError):
        trial.finish(**arrival(foreign))
    with pytest.raises(ValueError):
        trial.prepare(**departure(True))


def test_decision_must_follow_home_snapshot():
    trial = relative_preview.SplitReview(pose(HOME[2]), GID, GID, 10*NS, 10*NS, revision='demo')
    data = departure()
    data.update(now_ns=10*NS+10_000_000, approved_ns=10*NS-1)
    with pytest.raises(ValueError):
        trial.prepare(**data)


@pytest.mark.parametrize('fault', ['wrong_session', 'gap', 'moving', 'expired_fit', 'late_stop'])
def test_rechecks_termination_at_handoff(fault):
    trial = review()
    goal = trial.prepare(**departure())
    result = arrival(goal)
    samples = result['idle_samples']
    if fault == 'wrong_session':
        result['goal_uuid'] = review().prepare(**departure()).goal_uuid
    elif fault == 'moving':
        samples[-1][0].twist.twist.linear.x = .01
    elif fault == 'gap':
        del samples[10]
    elif fault == 'late_stop':
        result['terminal_ns'] = samples[0][2] - 2*NS
    else:
        # Fit at 9.9 s, final proof at 99.9 s: exactly 90 s is expired.
        delta = 99_900_000_000 - samples[-1][2]
        result['terminal_ns'] += delta
        result['idle_samples'] = [(odometry(t+delta), t+delta, t+delta) for _, _, t in samples]
        result['observation'] = replace(result['observation'], stamp=99.9)
    with pytest.raises(ValueError):
        trial.finish(**result)
    with pytest.raises(ValueError):
        trial.prepare(**departure(True))
