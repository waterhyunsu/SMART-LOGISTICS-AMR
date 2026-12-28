from experiments.command_watchdog.continuous.pty_timing import fault_overlaps


def test_only_clipped_disjoint_probe_intervals_count_once():
    message = 'window_ns=1000000000..1200000000'
    samples = [(.8, 1.), (1., 1.02), (1.19, 1.3), (1.3, 1.5)]
    assert list(fault_overlaps(message + ' ' + message, samples)) == [
        (1000000000, 1200000000, 30000000)]


def test_invalid_windows_and_no_overlap():
    assert list(fault_overlaps('window_ns=0..5 window_ns=8..5 window_ns=5..9', [])) == [(5, 9, 0)]


def test_last_accepted_cycle_includes_late_wakeup_before_short_read():
    msg = 'window_ns=1180000000..1190000000 cycle_ns=1000000000..1200000000'
    assert list(fault_overlaps(msg, [(1.02, 1.12)])) == [(1000000000, 1200000000, 100000000)]
