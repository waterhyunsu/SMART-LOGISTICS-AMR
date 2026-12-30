"""One trusted C/D frame for the local owner. No ROS node, files or control input."""
from dataclasses import dataclass, replace
import math
import time

from experiments.imu_drift.yaw import stamp_ns
from .budget_bench import _fresh, _ns, _number
from .field_inputs import _seconds, _source, _stamp
from .field_replay import CLOCK_STEP_NS
from .field_sensors import _covariance, sensor_value
from .navigation import Observation, _valid_gid
from .stationary_amcl import planar
from .stop_policy import DriveConfig


@dataclass(frozen=True)
class LocalizedFrame:
    """An original map→odom transform or AMCL pose and this #69 owner tuple.

    For AMCL only, anchors hold the matching (odometry, GID) or the two
    adjacent raw samples surrounding the scan. No synthesized ROS stamps.
    """
    source: object
    odometry: object
    odom_gid: bytes
    anchors: tuple = ()
    anchor_reference: float | None = None


def _wheel_pose(msg, gid, expected, wall, steady):
    from nav_msgs.msg import Odometry

    _source(msg, Odometry, gid, expected, wall, steady)
    stamp = stamp_ns(msg)
    if not _fresh(wall, stamp):
        raise ValueError('future or expired odometry')
    sensor_value('/odom', msg)
    return stamp, planar(msg.pose.pose.position, msg.pose.pose.orientation)


def _anchor(samples, stamp, current):
    if not samples and stamp == current[0]:
        return current[1]
    if len(samples) == 1 and samples[0][0] == stamp:
        return samples[0][1]
    if len(samples) != 2 or not samples[0][0] < stamp < samples[1][0]:
        raise ValueError('missing odometry at AMCL stamp')
    (t0, a), (t1, b) = samples
    k = (stamp-t0) / (t1-t0)
    return (a[0] + k*(b[0]-a[0]), a[1] + k*(b[1]-a[1]),
            a[2] + k*math.remainder(b[2]-a[2], math.tau))


def map_pose_at_odom(frame, gid, expected_gid, odom_gid, velocity, wall, steady):
    """Compose map←odom←base at the measured tick, retaining the oldest input."""
    from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped

    msg, odom = frame.source, frame.odometry
    current = _wheel_pose(odom, frame.odom_gid, odom_gid, wall, steady)
    if velocity != (odom.twist.twist.linear.x, odom.twist.twist.angular.z):
        raise ValueError('velocity does not match paired odometry')
    if gid == odom_gid or type(frame.anchors) is not tuple or len(frame.anchors) > 2:
        raise ValueError('invalid localization sources')
    if type(msg) is TransformStamped and msg.child_frame_id == 'odom' and not frame.anchors:
        _source(msg, TransformStamped, gid, expected_gid, wall, steady)
        _stamp(msg.header, wall, steady)
        x, y, yaw = planar(msg.transform.translation, msg.transform.rotation)
        anchor = (0., 0., 0.)
        oldest = stamp_ns(msg)
    elif type(msg) is PoseWithCovarianceStamped:
        (x, y, yaw), _ = _location(msg, gid, expected_gid, wall, steady)
        samples = [_wheel_pose(m, g, odom_gid, wall, steady) for m, g in frame.anchors]
        if any(t > current[0] or (t == current[0] and p != current[1]) for t, p in samples):
            raise ValueError('inconsistent odometry history')
        anchor = _anchor(samples, stamp_ns(msg), current)
        oldest = samples[0][0] if samples else current[0]
    else:
        raise ValueError('expected original map to odom or AMCL pose')
    if stamp_ns(msg) > current[0]:
        raise ValueError('localization newer than current odometry')
    dx, dy = current[1][0]-anchor[0], current[1][1]-anchor[1]
    angle = yaw-anchor[2]
    c, s = math.cos(angle), math.sin(angle)
    point = (x+c*dx-s*dy, y+s*dx+c*dy, math.remainder(angle+current[1][2], math.tau))
    if not all(map(_number, point)):
        raise ValueError('invalid composed pose')
    projected = steady - (wall-oldest)
    if frame.anchor_reference is not None:
        # LiveSensors already projected this exact paired reading once.
        # Repeating time_ns/monotonic_ns can otherwise regress it by nanoseconds.
        reference = _ns(frame.anchor_reference)
        if (not frame.anchors or not _fresh(steady, reference)
                or abs(reference-projected) >= CLOCK_STEP_NS):
            raise ValueError('inconsistent odometry reference')
        return point, frame.anchor_reference
    return point, _seconds(projected, steady)


def _location(msg, gid, expected_gid, wall, steady):
    from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped

    if type(msg) not in (PoseWithCovarianceStamped, TransformStamped):
        raise ValueError('missing or invalid map pose')
    _source(msg, type(msg), gid, expected_gid, wall, steady)
    stamp = _seconds(_stamp(msg.header, wall, steady), steady)
    if type(msg) is TransformStamped:
        if msg.child_frame_id != 'base_footprint':
            raise ValueError('expected map to base_footprint')
        return planar(msg.transform.translation, msg.transform.rotation), stamp
    if not _covariance(msg.pose.covariance, 6):
        raise ValueError('invalid AMCL covariance')
    return planar(msg.pose.pose.position, msg.pose.pose.orientation), stamp


_LIVE_CHECKS = ('hw_ready', 'clearance', 'localized', 'navigation_ready', 'continuous_ready',
                'supervised', 'logistics_idle', 'no_active_goal', 'no_pending_dispatch', 'clock_ok')


def direct_frame_reader(read_supervision, *, stop_observer=None):
    """Adapt an independent local reader for run_leg(read_frame=...).

    read_supervision(context) returns (Observation keyword fields, replan or None).
    Supply the original monotonic stamp, map revision and all live interlocks.
    The device provides stopped unless independently vetoed. Only reviewed
    evidence can supply a positive brake or communication-loss finding.
    An attached Nav2StopObserver belongs to this leg. It can only narrow
    independent idle evidence after the reserved goal has actually been sent.
    """
    from .device_watchdog import _fresh as decision_fresh, _id
    from .field_sensors import SensorSnapshot
    from .nav2_transport import TransportSnapshot, _IN_FLIGHT

    allowed = {*_LIVE_CHECKS, 'stamp', 'revision', 'stopped',
               'brake_verified', 'comm_loss_verified'}
    states = (*_IN_FLIGHT, 'idle', 'rejected', 'canceled', 'succeeded', 'aborted')
    if not callable(read_supervision):
        raise ValueError('missing independent supervision')

    bound = None

    def read_frame(context, *, sensors, dispatch):
        nonlocal bound
        reservation, odom, gid = context
        if (type(sensors) is not SensorSnapshot or sensors.odom_gid != gid
                or type(sensors.stopped) is not bool or not _number(sensors.voltage)
                or not 11.20 <= sensors.voltage <= 13.
                or type(sensors.raw_near_hits) is not int or sensors.raw_near_hits < 0):
            raise ValueError('missing or invalid device sample')
        if (type(dispatch) is not TransportSnapshot
                or dispatch.state not in states
                or dispatch.outstanding is not (dispatch.state in _IN_FLIGHT)
                or type(dispatch.pending_dispatch) is not bool
                or (dispatch.state == 'idle') != (dispatch.goal_id is None)
                or (dispatch.goal_id is not None and (
                    dispatch.goal_id != reservation or not _id(dispatch.goal_id)
                    or not _valid_gid(dispatch.status_gid)))):
            raise ValueError('missing or conflicting dispatch')
        result = read_supervision(context)
        if type(result) is not tuple or len(result) != 2 or type(result[0]) is not dict:
            raise ValueError('missing field supervision')
        fields, replan = result[0].copy(), result[1]
        now, wall = time.monotonic_ns(), time.time_ns()
        feedback = _ns(sensors.feedback_stamp)
        oldest = _ns(sensors.stamp)
        source, _ = _wheel_pose(odom, gid, sensors.odom_gid, wall, now)
        if (not decision_fresh(_ns(fields.get('stamp')), now)
                or not decision_fresh(feedback, now) or not _fresh(now, oldest)
                or oldest > feedback or abs(feedback - (now - (wall-source))) >= CLOCK_STEP_NS):
            raise ValueError('stale or unmatched field decision')
        if (type(fields.get('revision')) is not str or not fields['revision'].strip()
                or type(fields.get('stopped', sensors.stopped)) is not bool
                or any(fields.get(k) is not None and fields[k] is not False
                       for k in ('brake_verified', 'comm_loss_verified'))):
            raise ValueError('invalid field supervision')
        if replan is not None and (not dispatch.goal_id or type(replan) is not tuple
                                   or len(replan) != 3 or replan[0] != dispatch.goal_id):
            raise ValueError('unbound field replan')
        if fields.keys() - allowed or any(type(fields.get(k)) is not bool for k in _LIVE_CHECKS):
            raise ValueError('missing or unexpected field interlock')
        if stop_observer is not None:
            if stop_observer.odom_gid() != gid:
                raise ValueError('different odometry in stop observer')
            if bound is None and reservation is not None:
                if dispatch.goal_id is not None or not _id(reservation):
                    raise ValueError('bind stop observer before goal dispatch')
                stop_observer.bind(reservation)
                bound = reservation
            if bound != reservation:
                raise ValueError('stop observer reservation changed')
            if dispatch.goal_id is not None:
                report = stop_observer.report(local_queue_empty=(
                    fields['no_pending_dispatch'] and not dispatch.pending_dispatch))
                if report.get('goal_id') != bound:
                    raise ValueError('stop report belongs to another goal')
                if (report.get('no_active_goal') is True and
                        stop_observer.evidence.publishers.get('parent') != dispatch.status_gid):
                    raise ValueError('stop observer parent publisher differs')
                for key in ('no_active_goal', 'no_pending_dispatch'):
                    fields[key] = fields[key] and report.get(key) is True
        return Observation(
            stamp=fields['stamp'], revision=fields['revision'], pose=None,
            voltage=sensors.voltage, raw_near_hits=sensors.raw_near_hits, odom_gid=gid,
            stopped=sensors.stopped and fields.get('stopped', sensors.stopped),
            goal_id=dispatch.goal_id, brake_verified=fields.get('brake_verified'),
            comm_loss_verified=fields.get('comm_loss_verified'),
            **{key: fields[key] for key in _LIVE_CHECKS}), replan

    return read_frame


def direct_observation(observation, *, drive, evidence, pose, pose_gid,
                       expected_pose_gid, velocity):
    """Restrict a local sample with a measured map pose and physical velocity.

    The owner pins the localization publisher independently and includes the
    measurement time of (linear_x, angular_z) in the original oldest stamp.
    The results still pass through FieldRuntime.step for paired sensor, clock,
    clearance and output checks. Missing data raises, a negative verdict stays
    negative and missing reviewed records remain visible via stop_blockers().
    """
    steady = time.monotonic_ns()
    wall = time.time_ns()
    if type(observation) is not Observation:
        raise ValueError('missing field observation')
    if not _fresh(steady, _ns(observation.stamp)):
        raise ValueError('future or expired field stamp')
    if type(observation.revision) is not str or not observation.revision.strip():
        raise ValueError('missing revision')
    if not _number(observation.voltage):
        raise ValueError('missing voltage')
    if type(observation.raw_near_hits) is not int or observation.raw_near_hits < 0:
        raise ValueError('missing or invalid raw_near_hits')
    if not _valid_gid(observation.odom_gid):
        raise ValueError('missing odom_gid')
    if pose_gid == observation.odom_gid:
        raise ValueError('shared pose and odometry publisher')
    for field in (*_LIVE_CHECKS, 'stopped'):
        if type(getattr(observation, field)) is not bool:
            raise ValueError(f'missing or invalid {field}')
    if type(drive) is not DriveConfig or not drive.complete():
        raise ValueError('missing drive configuration')
    if ((observation.drive is not None and observation.drive != drive)
            or (observation.stop_evidence is not None and observation.stop_evidence != evidence)):
        raise ValueError('conflicting live drive configuration or stop evidence')
    if type(velocity) is not tuple or len(velocity) != 2 or not all(map(_number, velocity)):
        raise ValueError('missing or invalid measured velocity')
    if type(pose) is LocalizedFrame:
        point, stamp = map_pose_at_odom(pose, pose_gid, expected_pose_gid, observation.odom_gid,
                                        velocity, wall, steady)
    else:
        point, stamp = _location(pose, pose_gid, expected_pose_gid, wall, steady)
    obs = replace(observation, stamp=min(observation.stamp, stamp), pose=point,
                  stopped=observation.stopped and not any(velocity))
    return obs.with_stop_evidence(drive, evidence)
