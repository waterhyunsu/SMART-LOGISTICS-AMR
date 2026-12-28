from experiments.command_watchdog.continuous.pty_timing import cycle_summary, fault_overlaps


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


def test_cycle_summary_matches_clock_not_sequence_and_deduplicates():
    cycle = ('cycle_fail seq=7 last_checked=6 wake_age_us=20200 '
             'ack_age_us=112300 cycle_ns=100000000..220000000\n')
    write = ('write=12 start_ns=121000000 selected_ns=122000000 '
             'decided_ns=125000000 returned_ns=127000000 ok=0\n')
    after = write.replace('127000000', '221000000')
    inverted = write.replace('122000000', '126000000')
    assert list(cycle_summary((cycle + write) * 2 + after + inverted)) == [
        'cycle_ms=120.000 wake_ms=20.200 ack_age_ms=112.300 '
        'writes_in_cycle=1 max_decision_to_return_ms=2.000']


def test_missing_write_unknown_and_impossible_age_rejected():
    cycle = ('cycle_fail seq=2 last_checked=1 wake_age_us=20 '
             'ack_age_us=10 cycle_ns=1000..30000')
    assert list(cycle_summary(cycle))[0].endswith('max_decision_to_return_ms=unknown')
    assert not list(cycle_summary(cycle.replace('ack_age_us=10', 'ack_age_us=30')))
