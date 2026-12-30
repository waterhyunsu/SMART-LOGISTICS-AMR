"""Static peer clock diagnostic. Never sets clocks, rewrites stamps or grants motion.

Four wall times measured at the application boundary: PC send, Pi receive,
Pi send, PC receive. One monotonic clock per host checks for discontinuities.
"""
import argparse
from contextlib import contextmanager, nullcontext
import json
import os
import secrets
import time
from statistics import median
from tempfile import NamedTemporaryFile

from .peer_nav import check_env


def reply_breakdown(seq, stamp, arrival, info):
    """Diagnostic only. The cross-host DDS interval includes clock skew."""
    if not isinstance(info, dict):
        return None
    source, receive = info.get('source_timestamp'), info.get('received_timestamp')
    if not all(type(t) is int and 0 < t < 2**63 for t in (source, receive)):
        return None
    return dict(seq=seq, prepare_ms=(source-stamp)/1e6,
                dds_ms=(receive-source)/1e6, callback_ms=(arrival-receive)/1e6)


def _echo_request(data, wall, mono, info, publish, message):
    """Reply before processing the request metadata, preserving the wire layout."""
    publish(message(data=[*data, wall, mono, time.time_ns(), time.monotonic_ns()]))
    return reply_breakdown(data[1], data[2], wall, info)


def report(sent, replies):
    """Rows are (seq, t1, t2, t3, t4, mono1, mono4, mono2, mono3) in ns."""
    from .field_replay import ClockWindow, CLOCK_STEP_NS, DEADLINE_NS
    if type(sent) is not int or sent < 0:
        raise ValueError('invalid sent count')
    clock = ClockWindow()
    seen, paths, batches = set(), [], []
    bad = duplicate = reversed_seq = pc_jump = pi_jump = 0
    future_pc = future_pi = late_pc = late_pi = 0
    prev = peak = None
    max_elapsed = 0
    for row in replies:
        if (len(row) != 9 or any(type(v) is not int or not 0 < v < 2**63 for v in row)
                or row[0] > sent):
            bad += 1
            continue
        n, t1, t2, t3, t4, m1, m4, m2, m3 = row
        if n in seen:
            duplicate += 1
            continue
        if prev and n < prev[0]:
            reversed_seq += 1
        seen.add(n)
        if not clock.reason:
            clock.observe(n, t1, t2, t3, t4, m1, m4)
        forward, reverse = t2 - t1, t4 - t3
        future_pc += reverse < 0
        future_pi += forward < 0
        late_pc += reverse >= DEADLINE_NS
        late_pi += forward >= 150_000_000
        pc_step = abs((t4-t1)-(m4-m1)) >= CLOCK_STEP_NS
        pi_step = abs((t3-t2)-(m3-m2)) >= CLOCK_STEP_NS
        if prev and n > prev[0]:
            pc_step |= abs((t1-prev[1])-(m1-prev[5])) >= CLOCK_STEP_NS
            pi_step |= abs((t2-prev[2])-(m2-prev[7])) >= CLOCK_STEP_NS
        pc_jump += pc_step
        pi_jump += pi_step
        prev = row
        width = forward + reverse
        if t4 <= t1 or t3 < t2 or m4 <= m1 or m3 < m2 or width < 0:
            bad += 1
            continue
        # Show the worst measured PC round trip even if it was too slow for
        # offset estimation. Elapsed time uses one host's monotonic clock.
        if m4-m1 > max_elapsed:
            max_elapsed = m4-m1
            peak = dict(seq=n, pc_elapsed_ms=max_elapsed/1e6,
                        request_ms=forward/1e6, echo_ms=(m3-m2)/1e6, reply_ms=reverse/1e6)
        if not pc_step and not pi_step and max(m4-m1, t4-t1) < DEADLINE_NS:
            paths.append((width, -reverse, forward))
            batches.append(n)

    issues = []
    common = estimate = half = rtt_ms = None
    # One-way propagation and scheduling delays need only be nonnegative.
    # Robot-PC must be in [t3-t4, t2-t1] even when the links are asymmetric.
    if len(paths) >= 3:
        low = max(v[1] for v in paths)
        high = min(v[2] for v in paths)
        rtt_ms = {'min': min(v[0] for v in paths)/1e6,
                  'median': median(v[0] for v in paths)/1e6,
                  'max': max(v[0] for v in paths)/1e6}
        if low > high:
            issues.append('inconsistent_offset')
        elif not pc_jump and not pi_jump:
            common = [low/1e6, high/1e6]
            estimate, half = (low+high)/2e6, (high-low)/2e6
    else:
        issues.append('insufficient_samples')
    faults = {'missing': sent-len(seen), 'duplicate': duplicate, 'reversed': reversed_seq,
              'invalid': bad, 'pc_clock_jump': pc_jump, 'pi_clock_jump': pi_jump,
              'future_at_pc': future_pc, 'future_at_pi': future_pi,
              'age_ge_180ms_at_pc': late_pc, 'age_ge_150ms_at_pi': late_pi,
              'excluded_from_bounds': len(seen)-len(paths)}
    issues.extend(name for name, count in faults.items() if count)
    if clock.reason:
        issues.append(clock.reason)
    # Show changes without treating a trimmed estimate as valid evidence.
    windows = []
    for i in range(0, sent, 40):
        block = [p for n, p in zip(batches, paths) if i < n <= i+40]
        if len(block) >= 3:
            lo, hi = max(v[1] for v in block), min(v[2] for v in block)
            windows.append([i+1, lo/1e6, hi/1e6] if lo <= hi else [i+1, None, None])
    return dict(sent=sent, received=len(seen), faults=faults, issues=issues,
                peak_exchange=peak, rtt_ms=rtt_ms,
                pi_minus_pc_ms=estimate, common_offset_ms=common,
                asymmetry_uncertainty_ms=half, blocks_seq_low_high_ms=windows,
                diagnostic_only=True, motion_authorized=False)


# Mismatched options must never produce a normal, unmarked clock capture.
_CLOCK_TOPICS = ('/moveit_clock/query', '/moveit_clock/echo')
_PROBE_TOPICS = ('/moveit_clock/probe20/query', '/moveit_clock/probe20/echo')


@contextmanager
def probe_heartbeat(trace):
    """Compare repair latency on the two diagnostic writers, never the field graph."""
    key = 'FASTRTPS_DEFAULT_PROFILES_FILE'
    if key in os.environ:
        raise ValueError('unexpected external profile')
    if trace is not None:
        trace.update(heartbeat_ms=20, synthetic_transport_only=True)
    with NamedTemporaryFile(mode='w', suffix='.xml') as profile:
        profile.write('<dds xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles"><profiles>')
        for topic in _PROBE_TOPICS:
            profile.write(f'<data_writer profile_name="{topic}"><times>'
                          '<heartbeatPeriod><sec>0</sec><nanosec>20000000</nanosec></heartbeatPeriod>'
                          '</times></data_writer>')
        profile.write('</profiles></dds>')
        profile.flush()
        os.environ[key] = profile.name
        try:
            yield _PROBE_TOPICS
        finally:
            os.environ.pop(key, None)


def run(mode, seconds, *, trace=None, heartbeat_20ms=False):
    check_env(os.environ)
    profile = probe_heartbeat(trace) if heartbeat_20ms else nullcontext(_CLOCK_TOPICS)
    with profile as topics:
        _exchange(mode, seconds, trace, topics)


def _exchange(mode, seconds, trace, topics):
    import rclpy
    from std_msgs.msg import UInt64MultiArray as Msg

    source = mode == 'source'
    rclpy.init(args=[])
    node = rclpy.create_node('moveit_clock_' + mode, start_parameter_services=False,
                             enable_rosout=False)
    outgoing, incoming = topics
    if not source:
        incoming, outgoing = outgoing, incoming
    pub = node.create_publisher(Msg, outgoing, 20)
    session = secrets.randbits(60) + 1
    replies, sent, stages = [], {}, []
    received = rejected = 0
    echo_session = None

    def receive(msg, info):
        nonlocal received, rejected, echo_session
        wall, mono = time.time_ns(), time.monotonic_ns()
        data = tuple(msg.data)
        if source:
            if len(data) != 8 or data[0] != session or sent.get(data[1]) != data[2:4]:
                rejected += 1
                return
            _, n, t1, m1, t2, m2, t3, m3 = data
            replies.append((n, t1, t2, t3, wall, m1, mono, m2, m3))
            stage = reply_breakdown(n, t3, wall, info)
            if stage is not None:
                stages.append(stage)
        elif len(data) == 4:
            if echo_session is None:
                echo_session = data[0]
            elif echo_session != data[0]:
                rejected += 1
            received += 1
            stage = _echo_request(data, wall, mono, info, pub.publish, Msg)
            if trace is not None and stage is not None and echo_session == data[0]:
                stages.append(stage)
        else:
            rejected += 1

    sub = node.create_subscription(Msg, incoming, receive, 20)

    def step(timeout):
        if (node.count_publishers('/clock') or node.count_publishers('/cmd_vel')
                or node.count_publishers('/odom') or node.count_publishers('/scan')
                or node.count_publishers(incoming) > 1 or node.count_publishers(outgoing) > 1):
            raise RuntimeError('expected an isolated diagnostic domain')
        rclpy.spin_once(node, timeout_sec=timeout)

    try:
        if source:
            deadline = time.monotonic() + 10
            while pub.get_subscription_count() != 1 or sub.get_publisher_count() != 1:
                if time.monotonic() >= deadline:
                    raise TimeoutError('clock echo discovery failed')
                step(.05)
        print('CLOCK_READY', mode, flush=True)
        now = time.monotonic()
        until, tick = now + seconds, now
        while time.monotonic() < until:
            if source and time.monotonic() >= tick:
                n = len(sent) + 1
                t1, m1 = time.time_ns(), time.monotonic_ns()
                sent[n] = (t1, m1)
                pub.publish(Msg(data=[session, n, t1, m1]))
                tick = time.monotonic() + .05
            step(max(0., tick-time.monotonic()) if source else .1)
        if source:
            until = time.monotonic() + .4
            while time.monotonic() < until:
                step(.02)
            if trace is not None:
                trace.update(sent=len(sent), rows=replies, unmatched=rejected, session=session,
                             reply_stages=stages)
            result = report(len(sent), replies)
            peak = result['peak_exchange']
            result['stage_count'] = len(stages)
            result['peak_reply_stages'] = next(
                (s for s in stages if peak and s['seq'] == peak['seq']), None)
            if rejected:
                result['issues'].append('unmatched_echo')
        else:
            if trace is not None:
                trace.update(session=echo_session, received=received, unmatched=rejected,
                             request_stages=stages)
            result = dict(received=received, motion_authorized=False)
        if topics == _PROBE_TOPICS:
            result.update(heartbeat_requested_ms=20, synthetic_transport_only=True)
        print('CLOCK_REPORT', json.dumps(dict(result, unmatched=rejected)), flush=True)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=['source', 'echo'])
    parser.add_argument('--seconds', type=int, default=20, choices=range(2, 181), metavar='2..180')
    parser.add_argument('--timing-file', metavar='NEW_ABSOLUTE_FILE',
                        help='PC probe trace in an existing private directory (0700), source only')
    parser.add_argument('--source-file', metavar='NEW_ABSOLUTE_FILE',
                        help='Pi only: record request DDS stages and local chrony selection')
    parser.add_argument('--chrony-port', type=int, metavar='1..65535',
                        help='query this local chronyc port for echo --source-file only')
    parser.add_argument('--heartbeat-20ms', action='store_true',
                        help='Fast DDS diagnostic writers only, not field timing evidence')
    args = parser.parse_args()
    transport = {'heartbeat_20ms': True} if args.heartbeat_20ms else {}
    if args.heartbeat_20ms and args.source_file is not None:
        parser.error('do not mix transport comparison with clock source evidence')
    if args.chrony_port is not None:
        if args.mode != 'echo' or args.source_file is None or not 1 <= args.chrony_port <= 65535:
            parser.error('--chrony-port requires echo --source-file and a port in 1..65535')
    if args.source_file is not None:
        if args.mode != 'echo' or args.timing_file is not None:
            parser.error('--source-file needs the Pi echo role alone')
        from .clock_restart import source_selected
        from .pair_timing import capture_trace
        with capture_trace(args.source_file, 'echo') as trace:
            options = {} if args.chrony_port is None else {'chrony_port': args.chrony_port}
            trace.update(options)
            trace['selected_before'] = source_selected(trace['peer'], **options)
            run(args.mode, args.seconds, trace=trace)
            trace['selected_after'] = source_selected(trace['peer'], **options)
        return
    if args.timing_file is None:
        run(args.mode, args.seconds, **transport)
        return
    if args.mode != 'source':
        parser.error('--timing-file needs the PC source role')
    from .pair_timing import capture_trace
    with capture_trace(args.timing_file, 'clock') as trace:
        run(args.mode, args.seconds, trace=trace, **transport)


if __name__ == '__main__':
    main()
