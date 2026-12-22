"""Read-only check of the opt-in Waffle Pi IMU → odometry path. Never authorizes motion."""
import json
from math import degrees, hypot, isfinite, pi, remainder
from time import monotonic

from .ros_node import IMU, JOINTS, MAX_WAIT_S, OUTPUT
from .yaw import WHEELS, heading, stamp_ns

TOPICS = {'imu': IMU, 'corrected': OUTPUT, 'wheel': JOINTS, 'odom': '/odom', 'tf': '/tf'}
DRIVER = 'diff_drive_controller'
FILTER = 'moveit_imu_corrector'
MAX_NS = int(MAX_WAIT_S * 1e9)


def check_graph(node):
    """Check the default namespace and pin each expected publisher for the run."""
    ids = {}
    for key, topic in TOPICS.items():
        owner = {'imu': 'turtlebot3_node', 'wheel': 'turtlebot3_node',
                 'corrected': FILTER}.get(key, DRIVER)
        pubs = node.get_publishers_info_by_topic(topic)
        if key == 'tf':
            pubs = [p for p in pubs if p.node_name == DRIVER]
        if len(pubs) != 1 or (pubs[0].node_namespace, pubs[0].node_name) != ('/', owner):
            raise ValueError(f'{topic}: expected one {owner} publisher')
        ids[key] = bytes(pubs[0].endpoint_gid)
    for topic, expected in [(IMU, [FILTER]), (JOINTS, [FILTER, DRIVER]), (OUTPUT, [DRIVER])]:
        names = [s.node_name for s in node.get_subscriptions_info_by_topic(topic)
                 if s.node_name in (DRIVER, FILTER) and s.node_namespace == '/']
        if sorted(names) != sorted(expected):
            raise ValueError(f'{topic}: unexpected driver or filter subscription')
    return ids


def yaw(q):
    if not .998 <= hypot(q.x, q.y, q.z, q.w) <= 1.002:
        raise ValueError('invalid quaternion')
    return heading(q)


def _wheel_phases(stamps, wheels):
    """Independently check wheel evidence over each entire candidate stop."""
    phases = []
    bounds = previous = None
    initial = True
    settling = False
    for i, t in enumerate(stamps):
        pair = wheels[t]
        if len(pair) != 4 or not all(map(isfinite, pair)):
            raise ValueError('expected finite wheel positions and velocities')
        positions = pair[:2]
        step = max(abs(p-q) for p, q in zip(positions, previous)) if previous else 0.
        previous = positions
        if max(map(abs, pair[2:])) >= .001 or step > .0032:
            bounds = None
            initial = settling = False
            phases.append('moving')
            continue
        if bounds is None:
            bounds = [(p, p) for p in positions]
            candidate, since = i, t
        updated = [(min(lo, p), max(hi, p)) for (lo, hi), p in zip(bounds, positions)]
        if any(hi - lo > .0032 for lo, hi in updated):
            # The first few ticks may have already appeared stationary. Remove
            # that evidence even if correction stopped just before this tick.
            for j in range(candidate, i):
                if phases[j] == 'stationary':
                    phases[j] = 'ambiguous'
            phases.append('moving')
            bounds = [(p, p) for p in positions]
            initial, settling = False, True
            candidate, since = i + 1, None
            continue
        if settling and updated != bounds:
            since = None
        elif since is None:
            since = t
        bounds = updated
        if since is not None and t-since >= 2_000_000_000:
            phases.append('stationary')
            settling = False
        else:
            # On a running system the filter may have settled before capture.
            phases.append('initial' if initial else 'dwell')
    return phases


def _intervals(stamps, phases, offsets, errors, corrected):
    """Each increment belongs to the wheel phase at its ending timestamp."""
    result = []
    held_offset = offsets[0]
    stationary_separation = 0.
    for i in range(1, len(stamps)):
        t, prev_t = stamps[i], stamps[i-1]
        phase = phases[i]
        if not result or result[-1]['phase'] != phase:
            origin = offsets[i-1]
            hold_start = i-1
            result.append(dict(phase=phase, start_s=(prev_t-stamps[0])*1e-9, samples=0,
                               max_offset_change_deg=0., max_tracking_error_deg=0.))
        interval = result[-1]
        interval['samples'] += 1
        interval['end_s'] = (t-stamps[0])*1e-9
        step = abs(remainder(offsets[i]-offsets[i-1], 2*pi))
        # Alternating moving and dwell samples must preserve the same offset.
        blocked = phase in ('moving', 'dwell')
        if not blocked:
            held_offset = offsets[i]
        held_error = abs(remainder(offsets[i]-held_offset, 2*pi))
        limit = 0. if blocked else .010 * (t-prev_t) * 1e-9
        if step > limit + 1e-6 or held_error > 1e-6:
            raise ValueError(f'unexpected correction during {phase} at {(t-stamps[0])*1e-9:.6f}s')
        # StationaryYaw either preserves its offset or cancels the raw yaw
        # increment. Tracking an invented corrected drift is not a valid hold.
        if step > 1e-6 and abs(remainder(corrected[t]-corrected[prev_t], 2*pi)) > 1e-6:
            raise ValueError(f'offset did not cancel raw yaw at {(t-stamps[0])*1e-9:.6f}s')
        if phase == 'stationary':
            # Compare with the whole hold so sub-tolerance steps cannot
            # accumulate evidence as the corrected heading drifts.
            if abs(remainder(corrected[t]-corrected[stamps[hold_start]], 2*pi)) > 1e-6:
                hold_start = i
            held_change = abs(degrees(remainder(offsets[i]-offsets[hold_start], 2*pi)))
            stationary_separation = max(stationary_separation, held_change)
        change = abs(degrees(remainder(offsets[i]-origin, 2*pi)))
        interval['max_offset_change_deg'] = max(interval['max_offset_change_deg'], change)
        interval['max_tracking_error_deg'] = max(interval['max_tracking_error_deg'], errors[i])
    return result, stationary_separation


def compare(rows):
    """Check a shared interval, allowing only partial packets at the two edges."""
    if any(not rows.get(key) for key in TOPICS):
        raise ValueError('missing stream')
    starts = [min(rows[k]) for k in TOPICS]
    ends = [max(rows[k]) for k in TOPICS]
    if max(starts)-min(starts) > MAX_NS or max(ends)-min(ends) > MAX_NS:
        raise ValueError('streams do not cover the same interval')
    start, end = max(starts), min(ends)
    if end - start < 3_000_000_000:
        raise ValueError('observation too short')
    stamps = sorted({t for k in TOPICS for t in rows[k] if start <= t <= end})
    if any(b-a > MAX_NS for a, b in zip(stamps, stamps[1:])):
        raise ValueError('sampling gap')
    if any(t not in rows[k] for t in stamps for k in TOPICS):
        raise ValueError('missing matched timestamp')
    phases = _wheel_phases(stamps, rows['wheel'])
    origin = wheel_anchor = None
    offsets, errors = [], []
    separation = 0.
    for t in stamps:
        pose, tf = rows['odom'][t], rows['tf'][t]
        raw, corrected = rows['imu'][t], rows['corrected'][t]
        left, right = rows['wheel'][t][:2]
        if not all(map(isfinite, (*pose, *tf, raw, corrected, left, right))):
            raise ValueError('nonfinite pose')
        if (abs(remainder(tf[0]-pose[0], 2*pi)) > 1e-6
                or hypot(tf[1]-pose[1], tf[2]-pose[2]) > 1e-6):
            raise ValueError('TF and odometry disagree')
        offsets.append(corrected - raw)
        if wheel_anchor is None or abs(remainder(corrected-wheel_anchor[0], 2*pi)) > 1e-6:
            wheel_anchor = (corrected, right-left)
        elif abs(right-left-wheel_anchor[1]) > .05:
            raise ValueError('frozen heading during differential wheel motion')
        # The driver starts at an independent yaw zero. Compare relative rotation.
        angles = raw, corrected, pose[0]
        if origin is None:
            origin = angles
        changes = [degrees(remainder(a - ref, 2*pi)) for a, ref in zip(angles, origin)]
        errors.append(abs(remainder(changes[2]-changes[1], 360)))
        separation = max(separation, abs(remainder(changes[0]-changes[1], 360)))
    intervals, stationary_separation = _intervals(
        stamps, phases, offsets, errors, rows['corrected'])
    max_error = max(errors)
    if max_error > .001:
        when = (stamps[errors.index(max_error)]-start)*1e-9
        raise ValueError(f'odometry does not follow corrected IMU at {when:.6f}s')
    stationary = [row for row in intervals if row['phase'] == 'stationary']
    status = 'correction_observed' if stationary_separation > .01 else 'indistinguishable'
    return dict(status=status, intervals=intervals,
                stationary_samples=sum(row['samples'] for row in stationary),
                max_stationary_separation_deg=stationary_separation,
                samples=len(stamps), seconds=(end-start)*1e-9,
                raw_delta_deg=changes[0], corrected_delta_deg=changes[1],
                odom_delta_deg=changes[2], max_tracking_error_deg=max_error,
                max_raw_corrected_separation_deg=separation)


def observe(node, seconds=10.):
    """Sample locally. Use a normal wall clock on the same host as the driver."""
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu, JointState
    from tf2_msgs.msg import TFMessage

    rows = {key: {} for key in TOPICS}
    owners = None
    per_packet_id = True

    def callback(key):
        def record(msg, info):
            nonlocal per_packet_id
            if owners is None:
                return
            if key == 'tf':
                frames = [t for t in msg.transforms if t.child_frame_id == 'base_footprint']
                if not frames:
                    return
                if len(frames) != 1:
                    raise ValueError('duplicate transforms')
                msg = frames[0]
            gid = getattr(info, 'publisher_gid', None)
            if gid is None:
                per_packet_id = False
            elif bytes(gid) != owners[key]:
                raise ValueError(f'{key}: unexpected publisher')
            t = stamp_ns(msg)
            if not 0 <= node.get_clock().now().nanoseconds - t <= MAX_NS:
                raise ValueError(f'{key}: stale or future stamp')
            stream = rows[key]
            if stream and t <= next(reversed(stream)):
                raise ValueError(f'{key}: duplicate or reordered sample')
            if key in ('imu', 'corrected'):
                if msg.header.frame_id != 'imu_link':
                    raise ValueError('wrong IMU frame')
                value = yaw(msg.orientation)
            elif key == 'wheel':
                if (msg.header.frame_id != 'base_link' or tuple(msg.name) != WHEELS
                        or len(msg.position) != 2 or len(msg.velocity) != 2):
                    raise ValueError('unexpected stock driver wheel layout')
                value = (*msg.position, *msg.velocity)
                if not all(map(isfinite, value)):
                    raise ValueError('invalid wheel sample')
            else:
                if msg.header.frame_id != 'odom' or msg.child_frame_id != 'base_footprint':
                    raise ValueError('wrong odometry frames')
                if key == 'tf':
                    q, p = msg.transform.rotation, msg.transform.translation
                else:
                    q, p = msg.pose.pose.orientation, msg.pose.pose.position
                value = (yaw(q), p.x, p.y)
            stream[t] = value
        return record

    for key, typ in [('imu', Imu), ('corrected', Imu), ('wheel', JointState),
                     ('odom', Odometry), ('tf', TFMessage)]:
        node.create_subscription(typ, TOPICS[key], callback(key), qos_profile_sensor_data)
    start = monotonic()
    while monotonic() - start < 2.:
        rclpy.spin_once(node, timeout_sec=.05)
    owners = check_graph(node)
    start = monotonic()
    while monotonic() - start < seconds:
        rclpy.spin_once(node, timeout_sec=.05)
    if owners != check_graph(node):
        raise ValueError('publisher changed')
    result = compare(rows)
    if result['seconds'] < seconds - 2 * MAX_WAIT_S:
        raise ValueError('truncated capture')
    result['publisher_check'] = 'packet_and_graph' if per_packet_id else 'graph_only'
    return result


def main():
    import rclpy

    rclpy.init(args=[])
    node = rclpy.create_node('moveit_read_only_odom_audit', enable_rosout=False,
                             start_parameter_services=False)
    try:
        result = observe(node)
        print(json.dumps(result, allow_nan=False))
        return 0 if result['status'] == 'correction_observed' else 2
    except ValueError as error:
        print(json.dumps({'status': 'mismatch', 'reason': str(error)}))
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
