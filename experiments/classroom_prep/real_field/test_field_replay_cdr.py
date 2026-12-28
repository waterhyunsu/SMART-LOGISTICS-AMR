"""Synthetic archive fixtures. No ROS nodes, DDS graph or real files."""
import base64
import gzip
import json

import pytest

from .field_replay import REQUIRED
from .field_replay_cdr import Event, links, owner_ticks, pair_schedule, read_capture, summarize


MS = 1_000_000


def events(start=1000, count=5):
    for index in range(count):
        t = (start + 50*index) * MS
        for topic in sorted(REQUIRED):
            yield Event(topic, t, t + MS, t + MS)


def test_compare_after_first_matched_tuple_does_not_clear_earlier_loss():
    samples = [Event('/scan', MS, MS, MS), *events()]
    out = summarize(samples)
    assert out['matched_stamps'] == 5
    assert out['first_tuple_ms'] == 1000
    assert out['strict_first_fault'] == 'sensor expired'
    assert out['post_startup_first_fault'] is None
    assert out['post_startup_max_held_ms'] == 51
    assert out['simulated_post_startup']['20hz']['expired'] == 0
    assert out['pair_schedule']['clean_20hz_phases'] == 50
    assert out['pair_schedule']['clean_40hz_phases'] == 0
    assert out['issues'] and out['motion_authorized'] is False


def test_mid_record_loss_suppresses_optimistic_schedule_estimates():
    out = summarize([*events(), *events(2000)])
    assert out['post_startup_first_fault'] == 'sensor expired'
    assert out['simulated_post_startup'] is None
    assert out['pair_schedule'] is None


def test_completion_schedule_distinguishes_source_overlap_and_prior_expiry():
    first = Event('/joint_states', 900*MS, 910*MS, 910*MS)
    next_first = Event('/joint_states', 950*MS, 960*MS, 960*MS)
    one = Event('/odom', 900*MS, 980*MS, 980*MS)
    two = Event('/odom', 950*MS, 1080*MS, 1080*MS)
    out = pair_schedule([first, next_first, one, two], [(one, 900*MS), (two, 950*MS)])
    assert out['overlaps'] == 1 and out['last_topic'] == {'/odom': 2}
    assert out['max_previous_ms'] == 180 and out['expired'] == 1
    assert out['clean_20hz_phases'] == out['clean_40hz_phases'] == 0


def test_no_shared_stamp_or_missing_channel():
    without_odom = [e for e in events() if e.topic != '/odom']
    with pytest.raises(ValueError):
        summarize(without_odom)
    out = summarize([*without_odom, Event('/odom', 1250*MS, 1251*MS, 1251*MS)])
    assert out['issues'] == {'no_matched_feedback': 1}
    assert out['first_tuple_ms'] is None
    assert out['simulated_post_startup'] is None


def test_previous_sample_checked_at_the_next_tick_even_if_refreshed():
    # At phase 0 a previous sample aged 120 ms reaches exactly 180 ms if
    # the second poll slips by 10 ms. Other phases see the update at +1 ms.
    held = [(120*MS, 0), (121*MS, 120*MS), (220*MS, 220*MS)]
    assert owner_ticks(held, 50) == {
        'intervals': 51, 'delayed_intervals': 41, 'max_previous_ms': 170,
        'expired': 0, 'expired_with_10ms_delay': 1,
    }
    assert owner_ticks(held, 25)['expired_with_10ms_delay'] == 0


def test_clock_summaries_are_not_probes_or_stationary_approvals(tmp_path):
    data = dict(got=2, gap_ge_200ms=0, duplicate=0, reverse=0)
    source = dict(data, mode='source', sent=2, common_offset_ms=[-5., -1.])
    echo = dict(data, mode='echo', lat_ms=[-1.] * 5, negative_age=2)
    for name, row in [('source', source), ('echo', echo)]:
        (tmp_path / f'{name}.json').write_text(json.dumps(row))
    report = links([tmp_path])
    assert report['totals']['future'] == 2
    assert report['flagged_runs_by_reason'] == {'future': 1}
    assert report['motion_authorized'] is False and 'per_message_clock' in report['unverified']


def test_read_archive_and_reject_inconsistent_metadata(tmp_path):
    serialize = pytest.importorskip('rclpy.serialization').serialize_message
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import BatteryState, Imu, JointState, LaserScan
    scan = LaserScan(range_min=.1, range_max=5., ranges=[.0, .02, .30, 2.])
    scan.header.frame_id = 'base_scan'
    imu = Imu()
    imu.header.frame_id = 'imu_link'
    odom = Odometry(child_frame_id='base_footprint')
    odom.header.frame_id = 'odom'
    wheel = JointState(name=['wheel_right_joint', 'wheel_left_joint'],
                       velocity=[0., 0.], position=[0., 0.])
    wheel.header.frame_id = 'base_link'
    payload = {'/joint_states': wheel, '/moveit/imu_corrected': imu, '/odom': odom,
               '/scan': scan, '/battery_state': BatteryState(voltage=11.8, present=True)}
    rows = []
    for topic, msg in payload.items():
        msg.header.stamp.sec = 1
        rows.append(dict(topic=topic, pc_ns=1002*MS, monotonic_ns=100*MS,
                         cdr=base64.b64encode(serialize(msg)).decode('ascii')))
    end = dict(finish=True, constant_sources=sorted(REQUIRED), no_clock_or_cmd_publisher=True,
               counts={t: 1 for t in payload})

    def read(data):
        path = tmp_path / 'capture.jsonl.gz'
        with gzip.open(path, 'wt') as file:
            for item in data:
                print(json.dumps(item), file=file)
        return read_capture(path)

    result = summarize(read([*rows, end]))
    assert result['near_returns'] == 2 and result['issues'] == {'near_scan': 1, 'invalid_scan': 1}
    assert result['motion_authorized'] is False
    for invalid in (rows, rows[:-1]+[end], [*rows, end, end],
                    [*rows, dict(end, no_clock_or_cmd_publisher=False)]):
        with pytest.raises(ValueError):
            read(invalid)


def test_completion_delay_boundaries_do_not_count_one_interval_twice():
    points = [Event('/odom', n*MS, n*MS, n*MS) for n in (1000, 1095, 1145, 1245)]
    first, second, third, fourth = points
    stats = pair_schedule(points, [(first, 920*MS), (second, 970*MS),
                                  (third, 1140*MS), (fourth, 1240*MS)])
    assert stats['compared_intervals'] == 3
    assert stats['max_completion_gap_ms'] == 100
    assert stats['single_delay_ms']['0'] == {
        'previous_expired': 0, 'gap_at_least_100ms': 1, 'either': 1}
    assert stats['single_delay_ms']['5'] == {
        'previous_expired': 2, 'gap_at_least_100ms': 2, 'either': 3}
    assert stats['expired'] == 0  # injected delays never alter measured results


def test_held_source_attribution_retains_old_scan_despite_new_receipt():
    # At the first usable completion the scan is 125ms old. It is refreshed
    # before the next tuple, yet a 5ms delay still expires the prior snapshot.
    samples = [e for e in events(count=3) if e.topic != '/scan']
    samples.extend([Event('/scan', 925*MS, 1050*MS, 1050*MS),
                    Event('/scan', 1090*MS, 1091*MS, 1091*MS)])
    out = summarize(sorted(samples, key=lambda e: e.steady))
    held = out['held_sources']
    assert held['/scan']['max_previous_ms'] == 176
    assert held['/scan']['single_delay_ms']['0']['expired'] == 0
    assert held['/scan']['single_delay_ms']['5'] == dict(expired=1, newer_reference=1)
    assert held['feedback']['single_delay_ms']['5']['expired'] == 0
    assert held['/battery_state']['single_delay_ms']['5']['expired'] == 0
    assert out['motion_authorized'] is False
    assert summarize([*events(), *events(2000)])['held_sources'] is None
