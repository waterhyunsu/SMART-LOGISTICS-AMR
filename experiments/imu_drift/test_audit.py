"""Audit compares changes across the same timestamps, not absolute IMU headings."""
from math import cos, radians, sin
from types import SimpleNamespace as NS

import pytest

from experiments.imu_drift import audit


def series(raw=False, drift=True):
    rows = {k: {} for k in ('imu', 'corrected', 'wheel', 'odom', 'tf')}
    for i in range(81):
        t = 1_000_000_000 + i * 50_000_000
        d = i * .005 if drift else 0.
        rows['imu'][t] = radians(179.8 + d)
        rows['corrected'][t] = radians(179.8)
        rows['wheel'][t] = (0., 0., 0., 0.)
        rows['odom'][t] = (radians(-90. + (d if raw else 0.)), 1., 2.)
        rows['tf'][t] = rows['odom'][t]
    return rows


def test_odom_with_independent_zero_and_matching_tf():
    result = audit.compare(series())
    assert result['samples'] == 81
    assert result['status'] == 'correction_observed'
    assert result['raw_delta_deg'] == pytest.approx(.4)
    assert result['odom_delta_deg'] == pytest.approx(0.)


def test_no_drift_is_not_evidence_of_correction():
    assert audit.compare(series(drift=False))['status'] == 'indistinguishable'


@pytest.mark.parametrize('raw_factor', [0., .5, -1., 2.])
def test_offset_must_cancel_drift_not_create_amplify_or_reverse_it(raw_factor):
    data = series(drift=False)
    for i, t in enumerate(data['imu']):
        angle = max(0, i - 39) * .00005
        data['imu'][t] = raw_factor * angle
        data['corrected'][t] = angle
        data['odom'][t] = data['tf'][t] = (angle, 0., 0.)
    with pytest.raises(ValueError, match='cancel'):
        audit.compare(data)


def test_sub_tolerance_invented_drift_cannot_build_up_to_positive_evidence():
    data = series(drift=False)
    for i in range(301):
        t = 1_000_000_000 + i * 50_000_000
        angle = i * .9e-6
        data['wheel'][t] = (0., 0., 0., 0.)
        data['imu'][t] = 0.
        data['corrected'][t] = angle
        data['odom'][t] = data['tf'][t] = (angle, 0., 0.)
    result = audit.compare(data)
    assert result['max_raw_corrected_separation_deg'] > .01
    assert result['status'] == 'indistinguishable'


def test_raw_odom_path_is_detected_even_when_tf_matches():
    with pytest.raises(ValueError, match='corrected'):
        audit.compare(series(raw=True))


@pytest.mark.parametrize('failure', ['rolling', 'rapid_yaw', 'both_frozen'])
def test_no_positive_result_for_suppressed_motion(failure):
    data = series()
    for i, t in enumerate(data['wheel']):
        if failure != 'rapid_yaw':
            data['wheel'][t] = (-.022*i, .022*i, 0., 0.)
        if failure == 'rapid_yaw':
            data['imu'][t] = .005*i
        if failure == 'both_frozen':
            data['imu'][t] = data['corrected'][t]
    with pytest.raises(ValueError):
        audit.compare(data)


@pytest.mark.parametrize('step', [.003, -.003, .0001])
def test_same_direction_creep_cannot_validate_a_frozen_heading(step):
    data = series()
    for i, t in enumerate(data['wheel']):
        data['wheel'][t] = (step*i, step*i, 0., 0.)
    with pytest.raises(ValueError, match='moving'):
        audit.compare(data)


@pytest.mark.parametrize('speed', [.001, -.001])
def test_speed_alone_blocks_correction_and_restarts_dwell(speed):
    data = series()
    data['wheel'][2_000_000_000] = (0., 0., speed, 0.)
    with pytest.raises(ValueError, match='moving'):
        audit.compare(data)


@pytest.mark.parametrize('wheel', [(0., 0.), (0., 0., 0., float('nan'))])
def test_cannot_claim_stationarity_without_both_velocities(wheel):
    data = series()
    data['wheel'][1_500_000_000] = wheel
    with pytest.raises(ValueError, match='wheel'):
        audit.compare(data)


def drifting_until(start, stop):
    data = series(drift=False)
    for i, t in enumerate(data['imu']):
        data['imu'][t] += radians(.005 * max(0, min(i, stop) - start + 1))
    return data


def test_already_correcting_at_capture_start_needs_independent_evidence():
    result = audit.compare(drifting_until(1, 39))
    assert result['max_raw_corrected_separation_deg'] > .01
    assert result['status'] == 'indistinguishable'
    assert result['max_stationary_separation_deg'] == pytest.approx(0.)
    assert result['stationary_samples'] == 41
    assert sum(section['samples'] for section in result['intervals']) == 80


@pytest.mark.parametrize('first', [50, 51])
def test_after_velocity_observation_require_full_dwell_from_first_quiet_sample(first):
    data = drifting_until(first, 80)
    data['wheel'][1_500_000_000] = (0., 0., 0., -.002)
    if first == 50:
        with pytest.raises(ValueError, match='dwell'):
            audit.compare(data)
    else:
        result = audit.compare(data)
        assert result['status'] == 'correction_observed'
        assert result['stationary_samples'] == 30
        assert result['max_stationary_separation_deg'] == pytest.approx(.15)


def test_new_extrema_after_ambiguous_creep_restart_dwell():
    data = drifting_until(70, 80)
    for i, t in enumerate(data['wheel']):
        p = min(i, 5) * .001 + (i >= 35) * .001
        data['wheel'][t] = (p, p, 0., 0.)
    with pytest.raises(ValueError, match='dwell'):
        audit.compare(data)


def test_bounded_encoder_jitter_can_still_qualify():
    data = series()
    for i, t in enumerate(data['wheel']):
        p = (i % 3) * .001534
        data['wheel'][t] = (p, -p, 0., 0.)
    assert audit.compare(data)['status'] == 'correction_observed'


def test_late_cumulative_excursion_invalidates_apparent_early_stop():
    data = drifting_until(40, 72)
    for i, t in enumerate(data['wheel']):
        # No two-second window exceeds two ticks. The third tick reveals creep.
        p = (i // 25) * .001534
        data['wheel'][t] = (p, p, 0., 0.)
    result = audit.compare(data)
    assert result['status'] == 'indistinguishable'
    assert result['stationary_samples'] == 0
    assert any(row['phase'] == 'ambiguous' for row in result['intervals'])


def test_small_moving_offset_errors_cannot_hide_across_velocity_changes():
    data = series(drift=False)
    for i, t in enumerate(data['wheel']):
        data['imu'][t] += i * .9e-6
        data['wheel'][t] = (0., 0., (i % 2) * .002, 0.)
    with pytest.raises(ValueError, match='dwell|moving'):
        audit.compare(data)


def test_corrector_stop_then_restart_matches_audit():
    from experiments.imu_drift.yaw import StationaryYaw

    data = series(drift=False)
    state = StationaryYaw()
    for i, t in enumerate(data['imu']):
        angle = i * .00003
        position = min(i, 15) * .01
        speed = .2 if i <= 15 else 0.
        positions = (position, position)
        speeds = (speed, speed)
        offset = state.update(t, angle, positions, speeds, (0., 0., .001), 9.81)
        data['wheel'][t] = (*positions, *speeds)
        data['imu'][t] = angle
        data['corrected'][t] = angle + offset
        data['odom'][t] = data['tf'][t] = (angle + offset, 0., 0.)
    result = audit.compare(data)
    assert result['status'] == 'correction_observed'
    assert result['stationary_samples'] == 25


@pytest.mark.parametrize('key', ['corrected', 'wheel', 'tf'])
def test_missing_interior_packet_is_detected(key):
    data = series()
    del data[key][2_000_000_000]
    with pytest.raises(ValueError):
        audit.compare(data)


def test_no_success_for_common_gap_or_lost_end_of_stream():
    data = series()
    for stream in data.values():
        for t in range(2_000_000_000, 2_400_000_000, 50_000_000):
            del stream[t]
    with pytest.raises(ValueError):
        audit.compare(data)
    data = series()
    data['odom'] = dict(list(data['odom'].items())[:-10])
    with pytest.raises(ValueError):
        audit.compare(data)


@pytest.mark.parametrize('bad', [(0., 1., 2.), (radians(-90.), 1., 3.),
                                 (radians(-90.), float('nan'), 2.)])
def test_tf_must_match_pose_and_be_finite(bad):
    data = series()
    data['tf'][2_000_000_000] = bad
    with pytest.raises(ValueError):
        audit.compare(data)


def test_duplicate_driver_detected_even_with_same_name():
    def info(name, number):
        return NS(node_name=name, node_namespace='/', endpoint_gid=[number])
    raw = info('turtlebot3_node', 1)
    driver = info('diff_drive_controller', 2)
    filter_node = info('moveit_imu_corrector', 3)
    pubs = {'/imu': [raw], '/joint_states': [raw], '/moveit/imu_corrected': [filter_node],
            '/odom': [driver], '/tf': [driver, info('robot_state_publisher', 4)]}
    subs = {'/imu': [filter_node], '/joint_states': [driver, filter_node],
            '/moveit/imu_corrected': [driver]}
    node = NS(get_publishers_info_by_topic=pubs.__getitem__,
              get_subscriptions_info_by_topic=subs.__getitem__)
    assert audit.check_graph(node)['tf'] == bytes([2])
    pubs['/odom'].append(info('diff_drive_controller', 5))
    with pytest.raises(ValueError):
        audit.check_graph(node)
    pubs['/odom'].pop()
    subs['/imu'].append(driver)
    with pytest.raises(ValueError):
        audit.check_graph(node)


def test_orientation_wrap_is_continuous():
    data = series(drift=False)
    for i, stamp in enumerate(data['odom']):
        a = radians(179.5 + i * .05)
        q = NS(w=cos(a/2), x=0., y=0., z=sin(a/2))
        data['corrected'][stamp] = audit.yaw(q)
        data['imu'][stamp] = audit.yaw(q)
        data['odom'][stamp] = (radians(.05 * i), 0., 0.)
        data['tf'][stamp] = data['odom'][stamp]
    assert audit.compare(data)['odom_delta_deg'] == pytest.approx(4.)
