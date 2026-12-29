from amr_navigation.time_audit import summarize

MS = 1_000_000


def stream(kind, start_ms, period_ms, n, latency_ms, tf=None):
    return [dict(kind=kind, stamp_ns=(start_ms + i * period_ms) * MS,
                 recv_ns=(start_ms + i * period_ms + latency_ms) * MS,
                 tf_stamp_ns=None if tf is None else (start_ms + i * period_ms + tf) * MS)
            for i in range(n)]


def merged(*streams):
    return sorted((r for s in streams for r in s), key=lambda r: r['recv_ns'])


def test_synced_clocks_small_lead():
    rows = merged(stream('scan', 1000, 200, 20, 30, tf=-10), stream('odom', 1000, 33, 120, 5, tf=-5),
                  stream('tf', 1000, 33, 120, 5, tf=-33))
    s = summarize(rows)
    assert s['scan']['latency_ms']['median'] == 30 and s['scan']['stamped_in_pc_future'] == 0
    assert s['scans_waiting_for_tf'] == 20 and s['scans_beyond_filter_tolerance'] == 0
    assert s['scan_odom_latency_difference_ms'] == 25
    assert s['pose_error_bound'] == dict(v_mps=0.03, w_radps=0.10, position_m=0.00075, yaw_rad=0.0025)
    assert any('initial pose' in n for n in s['notes'])
    assert not any('clocks' in n for n in s['notes'])


def test_clock_offset_is_flagged():
    rows = merged(stream('scan', 1000, 200, 5, -40, tf=-150), stream('odom', 1000, 33, 30, 5, tf=-5))
    s = summarize(rows)
    assert s['scan']['stamped_in_pc_future'] == 5
    assert s['scans_beyond_filter_tolerance'] == 5
    assert any('clocks' in n for n in s['notes']) and any('dropped' in n for n in s['notes'])
