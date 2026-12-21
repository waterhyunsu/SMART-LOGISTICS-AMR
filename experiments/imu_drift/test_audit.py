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
        rows['wheel'][t] = (0., 0.)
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


def test_raw_odom_path_is_detected_even_when_tf_matches():
    with pytest.raises(ValueError, match='corrected'):
        audit.compare(series(raw=True))


@pytest.mark.parametrize('failure', ['rolling', 'rapid_yaw', 'both_frozen'])
def test_no_positive_result_for_suppressed_motion(failure):
    data = series()
    for i, t in enumerate(data['wheel']):
        if failure != 'rapid_yaw':
            data['wheel'][t] = (-.022*i, .022*i)
        if failure == 'rapid_yaw':
            data['imu'][t] = .005*i
        if failure == 'both_frozen':
            data['imu'][t] = data['corrected'][t]
    with pytest.raises(ValueError):
        audit.compare(data)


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
