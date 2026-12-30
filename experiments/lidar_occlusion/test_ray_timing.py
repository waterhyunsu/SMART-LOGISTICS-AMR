"""Synthetic captures with a known 6 ms packet cadence and a 30,000 tick seam."""
from io import BytesIO
from struct import pack

import pytest

from . import ray_timing


def _capture(ticks=(29994, 0, 6, 12), *, lag=0):
    stream = BytesIO()
    for i, tick in enumerate(ticks):
        # Known CRC bytes for the four empty packet bodies below.
        packet = b'\x54\x2c' + bytes(42) + pack('<H', tick)
        crc = {29994: 0x24, 0: 0xBE, 6: 0x34, 12: 0xE7}[tick]
        mono = 1_000_000_000 + 6_000_000*i + (lag if i == 1 else 0)
        stream.write(pack('<QQI', 9_000_000_000 + mono, mono, 47) + packet + bytes([crc]))
    stream.seek(0)
    return stream


def _frame():
    # Raw turn begins at slot 10 in packet 1. The first two rays are
    # followed by one in the next packet, plus one missing grid cell.
    return '10012000000 0 1 2.0 2 6 0 nan -1 0 0 0.2 1 0 11 2.1 0 0 10'


def test_reconstruct_preserves_original_bins_and_packet_receipts_across_wrap():
    report, frames = ray_timing.reconstruct(_capture(), [_frame()])
    assert report['wraps'] == 1 and report['slot_ns'] == 500000
    assert not report['absolute_time_verified'] and not report['motion_authorized']
    frame = frames[0]
    assert frame['relative_ns'] == [1000000, None, 500000, 0]
    assert frame['packet_received_ns'] == [10012000000, None, 10006000000, 10006000000]
    assert frame['latest_mono_ns'] == [1006500000, None, 1006000000, 1005500000]
    assert frame['received_ns'] == 10012000000


def test_packet_jitter_is_reported_and_does_not_rewrite_arrival():
    report, frames = ray_timing.reconstruct(_capture(lag=100_000), [_frame()])
    assert frames[0]['packet_received_ns'][-1] == 10006100000
    assert report['max_tick_fit_residual_ns'] > 0


@pytest.mark.parametrize('wrong', ['2 0 0', '2 6 1', '1 0 11', '4 6 0'])
def test_conflicting_tick_slot_or_duplicate_origin_rejected(wrong):
    with pytest.raises(ValueError):
        ray_timing.reconstruct(_capture(), [_frame().replace('2 6 0', wrong)])


def test_reject_discontinuity_corruption_and_missing_receipt():
    broken = _capture()
    broken.getbuffer()[-1] ^= 1
    for stream in [broken, _capture((29994, 0, 12)), _capture((29994, 0, 0))]:
        with pytest.raises(ValueError):
            ray_timing.reconstruct(stream, [_frame()])
    with pytest.raises(ValueError):
        ray_timing.reconstruct(_capture(), [_frame().replace('10012000000', '10012000001')])


def test_only_isolated_startup_fragment_can_be_skipped():
    records = _capture().getvalue()
    stale = pack('<QQI', 8_000_000_000, 950_000_000, 47) + records[-47:]
    first = pack('<QQI', 10_000_000_000, 1_000_000_000, 48) + b'?' + records[20:67]
    stream = BytesIO(stale + first + records[67:])
    summary, frames = ray_timing.reconstruct(stream, [_frame()])
    assert summary['skipped_initial_packets'] == summary['skipped_prefix_bytes'] == 1
    assert frames[0]['relative_ns'] == [1000000, None, 500000, 0]
    # Keep both clocks and all ticks monotone while injecting a byte midstream.
    damaged = records[:150] + pack('<I', 48) + b'?' + records[154:]
    with pytest.raises(ValueError):
        ray_timing.reconstruct(BytesIO(damaged), [_frame()])


def test_packet_offsets_drive_only_offline_hit_projection():
    from math import nan

    from .motion_fusion import MotionFusion, Pose
    from .occlusion import Scan

    _, frames = ray_timing.reconstruct(_capture(), [_frame()])
    fusion = MotionFusion(offset_m=(0., 0.))
    poses = [Pose(0., 0., 0., 0.), Pose(.001, .0004, 0., 0.)]
    fusion.add(Scan(0., 0., 90., (2., nan, .2, 2.1)), 0., poses, now_s=.001,
               ray_offsets_ns=frames[0]['relative_ns'])
    assert fusion.frames[-1].hits[1] == pytest.approx((-.1998, 0.))
    assert not fusion.has_current_view(now_s=.001)


def _journal_line():
    return ('10012001000 10012000000 1012000000 0 1 '
            '2.0 2 0 0 10012000000 1012000000 nan -1 0 0 0 0 '
            '.2 1 29994 11 10006000000 1006000000 2.1 0 29994 10 10006000000 1006000000')


def test_journal_preserves_measurements_across_tick_wrap():
    report, (frame,) = ray_timing.journal([_journal_line()])
    assert report['valid_bins'] == 3 and report['missing_bins'] == 1
    assert frame['stamp_ns'] == 10012001000 and frame['received_ns'] == 10012000000
    assert frame['received_mono_ns'] == 1012000000 and frame['tick_consistent']
    assert frame['packet_received_ns'] == [10012000000, None, 10006000000, 10006000000]
    assert frame['packet_mono_ns'] == [1012000000, None, 1006000000, 1006000000]
    assert frame['packet_stamp'] == [0, None, 29994, 29994]
    assert frame['packet_slot'] == [0, None, 11, 10]
    assert frame['ranges'] == [2., None, .2, 2.1]
    assert frame['relative_ns'] == [1000000, None, 500000, 0]
    assert not report['absolute_time_verified'] and not report['motion_authorized']


def test_bad_tick_gap_preserves_returns_but_withholds_relative_timing():
    line = _journal_line().replace('2.0 2 0 0', '2.0 2 3 0')
    report, (frame,) = ray_timing.journal([line])
    assert not frame['tick_consistent'] and report['tick_consistent_frames'] == 0
    assert frame['relative_ns'] == [None] * 4 and frame['valid_bins'] == 3


@pytest.mark.parametrize('rows', [
    [], [_journal_line()[:-11]], [_journal_line(), _journal_line()],
    [_journal_line().replace('nan -1', '0.2 -1')],
    [_journal_line().replace('29994 10', '29994 9')],
])
def test_malformed_or_unordered_journal_rejected(rows):
    with pytest.raises(ValueError):
        ray_timing.journal(rows)


def test_packet_receipt_is_only_a_one_sided_absolute_bound():
    summary, (f,) = ray_timing.journal([_journal_line()])
    assert f['acquisition_upper_ns'] == [10012000000, None, 10006000000, 10006000000]
    assert f['acquisition_lower_ns'] == [None] * 4
    # Elapsed at turn completion is measured on the monotonic clock.
    assert f['age_lower_ns'] == [0, None, 6000000, 6000000]
    # Constant 500 us spacing, unknown packet phase and transport delay.
    assert f['model_acquisition_ns'] == [10006500000, None, 10006000000, 10005500000]
    assert f['model_acquisition_mono_ns'] == [1006500000, None, 1006000000, 1005500000]
    assert summary['upper_bound_bins'] == summary['model_bins'] == 3
    assert summary['lower_bound_bins'] == 0
    assert not summary['absolute_time_verified'] and not summary['motion_authorized']


def test_tick_discontinuity_cancels_model_but_preserves_causal_bounds():
    line = _journal_line().replace('2.0 2 0 0', '2.0 2 3 0')
    summary, (f,) = ray_timing.journal([line])
    assert f['acquisition_upper_ns'] == [10012000000, None, 10006000000, 10006000000]
    assert f['model_acquisition_ns'] == [None] * 4
    assert summary['model_bins'] == 0 and summary['lower_bound_bins'] == 0


def test_preserve_absolute_nanoseconds_without_using_ros_stamp_as_packet_time():
    # One extra nanosecond in the wall clock difference. A naive float
    # conversion before subtracting epoch times would lose this evidence.
    base = 1_800_000_000_000_000_013
    values = _journal_line().split()
    for i in (0, 1, 9, 21, 27):
        values[i] = str(int(values[i])+base)
    values[0] = str(base+10019000000)
    values[1] = values[9] = str(base+10012000001)
    summary, (f,) = ray_timing.journal([' '.join(values)])
    assert f['stamp_ns'] == base+10019000000
    assert f['acquisition_upper_ns'][0] == base+10012000001
    assert f['model_acquisition_ns'][0] == base+10006500000
    assert f['age_lower_ns'][2] == 6000000
    assert summary['max_model_origin_spread_ns'] == 1


def _shared_packet_turns():
    # 물리적으로 6ms 간격인 세 패킷 중 경계 패킷 수신만 1ms 지연된다.
    first = (_journal_line().replace('10012001000', '10013001000')
             .replace('10012000000', '10013000000').replace('1012000000', '1013000000'))
    second = ('10018001000 10018000000 1018000000 0 1 '
              '2.0 0 0 2 10013000000 1013000000 '
              + 'nan -1 0 0 0 0 '*9 + '2.1 10 6 0 10018000000 1018000000')
    return first, second


def test_shared_packet_jitter_does_not_reset_ray_spacing_at_the_seam():
    summary, (a, b) = ray_timing.journal(_shared_packet_turns())
    assert a['slot_ns'] == b['slot_ns'] == 500_000
    # 첫 회전의 마지막 유효 광선과 다음 회전의 첫 광선 사이에 빈칸 하나가 있다.
    assert a['model_acquisition_mono_ns'][0] == 1_006_500_000
    assert b['model_acquisition_mono_ns'][0] == 1_007_500_000
    assert b['relative_ns'] == [0] + [None]*9 + [5_000_000]
    assert a['acquisition_upper_ns'][0] == b['acquisition_upper_ns'][0] == 10_013_000_000
    assert summary['lower_bound_bins'] == 0
    assert not summary['absolute_time_verified'] and not summary['motion_authorized']


def test_dropped_rotation_does_not_join_disconnected_packet_clocks():
    first, second = _shared_packet_turns()
    later = (second.replace('10018', '10118').replace('1018000000', '1118000000')
             .replace('10013000000', '10112000000').replace('1013000000', '1112000000')
             .replace('0 0 2 ', '0 100 2 ').replace('10 6 0 ', '10 106 0 '))
    _, (a, b) = ray_timing.journal([first, later])
    assert a['slot_ns'] == pytest.approx(7_000_000/12)
    assert b['slot_ns'] == 500_000


def test_first_ray_filtered_but_previous_turn_still_identifies_the_packet():
    first, _ = _shared_packet_turns()
    empty = 'nan -1 0 0 0 0 '
    # 첫 회전은 슬롯 10에서 끝난다. 다음 회전은 11이 비고 새 패킷부터 보인다.
    second = ('10024001000 10024000000 1024000000 0 1 '
              + empty + '2.0 1 6 0 10018000000 1018000000 '
              + empty*11 + '2.1 13 12 0 10024000000 1024000000')
    _, (a, b) = ray_timing.journal([first+' '+empty*9, second])
    assert a['slot_ns'] == b['slot_ns']
    assert b['relative_ns'][0] is None
    assert b['model_acquisition_ns'][0] is None
    assert b['model_acquisition_ns'][1] == a['model_acquisition_ns'][0]+5_900_000


def test_report_tick_residual_of_joint_fit_even_when_receipts_were_batched():
    first, second = _shared_packet_turns()
    report, _ = ray_timing.journal([first, second])
    # 패킷의 1ms 지연 중 1/3이 절편에 들어가고 나머지는 잔차다.
    assert report['max_tick_fit_residual_ns'] == 666_667
    first = first.replace('10006000000', '10013000000').replace('1006000000', '1013000000')
    report, _ = ray_timing.journal([first, second])
    assert report['max_tick_fit_residual_ns'] == 1_666_667
