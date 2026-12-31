"""Private stationary localization observations. Never submits navigation goals."""
from collections import deque
from copy import deepcopy
from itertools import pairwise
import json
import math
from pathlib import Path
import time


def amcl_scan(raw):
    """Mask the Waffle Pi's front-right post only in the localization copy."""
    if raw.header.frame_id != 'base_scan':
        raise ValueError('expected base_scan')
    filtered = deepcopy(raw)
    for index, distance in enumerate(raw.ranges):
        if not .150 <= distance < .160:
            continue
        angle = math.degrees(math.remainder(raw.angle_min + index * raw.angle_increment,
                                           math.tau))
        # One degree on either side of the observed -56 to -53 degree bins.
        if -57.5 <= angle <= -51.5:
            filtered.ranges[index] = math.nan
    return filtered


class ScanWindow:
    """Queue measured scans briefly for TF. Never re-stamp or approve a drive."""
    MAX_AGE_NS = 180_000_000

    def __init__(self):
        self.frames = deque()
        self.last = self.expired = self.rejected = self.sent = 0
        self.max_age_ns = 0

    def push(self, stamp, msg):
        if stamp <= self.last:
            raise ValueError('non-increasing scan time')
        self.last = stamp
        # Catch up only small delivery skew. The raw Timing record still fails.
        if stamp - time.time_ns() > 5_000_000 or len(self.frames) >= 3:
            self.rejected += 1
            return
        self.frames.append((stamp, time.monotonic_ns(), msg))

    def drain(self, covered, emit):
        while self.frames:
            stamp, received, msg = self.frames[0]
            age = time.time_ns() - stamp
            if (age >= self.MAX_AGE_NS or
                    time.monotonic_ns() - received >= self.MAX_AGE_NS):
                self.frames.popleft()
                self.expired += 1
                continue
            if age < 0 or not covered(stamp):
                break
            self.frames.popleft()
            age = time.time_ns() - stamp
            if (not 0 <= age < self.MAX_AGE_NS or
                    time.monotonic_ns() - received >= self.MAX_AGE_NS):
                self.expired += 1
                continue
            if emit(msg) is False:
                continue  # Initial localization context not ready yet.
            self.sent += 1
            self.max_age_ns = max(self.max_age_ns, age)

    def summary(self):
        return dict(sent=self.sent, expired=self.expired, rejected=self.rejected,
                    pending=len(self.frames), max_ms=self.max_age_ns/1e6)


def _visibility(scans):
    """Optional after acquisition. Keep the whole record, including partial sweeps."""
    try:
        from experiments.lidar_occlusion.recurring import ANGLE_DEG, MIN_FRAMES
        from experiments.lidar_occlusion.stationary_visibility import report

        def complete(row):
            step = math.degrees(row['angle_increment'])
            return 0 < step <= ANGLE_DEG and len(row['ranges'])*step >= 355

        mid = len(scans)//2
        if any(sum(map(complete, half)) < MIN_FRAMES for half in (scans[:mid], scans[mid:])):
            return None
        return report(scans)
    except (ImportError, ValueError, KeyError, TypeError, AttributeError, OverflowError):
        # A partial deployment or bad source geometry cannot erase raw evidence.
        return None


class Capture:
    localizing = False
    replay = False

    def label(self, result):
        if self.replay:
            result.update(replay=True, source='OFFLINE_REPLAY', real_evidence=False)

    def attach(self, node, tf):
        pass

    def __init__(self, directory):
        self.directory = Path(directory).resolve()
        if self.directory.is_relative_to(Path(__file__).resolve().parents[3]):
            raise ValueError('keep measurements outside the source tree')
        self.directory.mkdir(mode=0o700)
        self.scans = deque(maxlen=350)
        self.odometry = deque(maxlen=1200)

    def odom(self, msg, stamp):
        if msg.header.frame_id != 'odom' or msg.child_frame_id != 'base_footprint':
            raise ValueError('unexpected odometry frame')
        p = msg.pose.pose
        self.odometry.append((stamp, *planar(p.position, p.orientation)))

    def scan(self, msg, stamp, *, received_ns=None):
        if msg.header.frame_id != 'base_scan':
            raise ValueError('unexpected scan frame')
        row = dict(stamp_ns=stamp, frame_id=msg.header.frame_id, angle_min=msg.angle_min,
                   angle_increment=msg.angle_increment, range_min=msg.range_min,
                   range_max=msg.range_max,
                   ranges=[v if math.isfinite(v) else None for v in msg.ranges])
        # A declared end angle can differ from the last sampled ray. Keep
        # explicit zero timings distinct from fields missing in older inputs.
        for key in ('angle_max', 'scan_time', 'time_increment'):
            if hasattr(msg, key):
                row[key] = getattr(msg, key)
        if received_ns is not None:
            row['received_ns'] = received_ns
        self.scans.append(row)

    def finish(self, sensors, timing):
        report = dict(sensors=sensors, timing={k: v.report() for k, v in timing.items()},
                      scans=list(self.scans), odometry=list(self.odometry), motion_authorized=False)
        visibility = _visibility(report['scans'])
        self.label(report)
        if visibility is not None:
            report['visibility'] = visibility
        with (self.directory/'capture.json').open('x') as out:
            json.dump(report, out, allow_nan=False)


def seed_from(map_path, scans):
    """Rank hypotheses on disjoint time windows. Never use a waypoint as a prior."""
    from .scan_seed import candidates, evaluate
    if len(scans) < 60 or any(a['stamp_ns'] >= b['stamp_ns'] for a, b in zip(scans, scans[1:])):
        raise ValueError('need ordered stationary observations')
    num = len(scans)*2//5
    hypotheses = [candidates(map_path, s) for s in (scans[:num], scans[-num:])]
    # Diagnostic ambiguity rejection only. These are not driving thresholds.
    for rows in hypotheses:
        if (not rows or rows[0]['rays'] < 90 or rows[0]['inlier_fraction'] < .60
                or (len(rows) > 1 and rows[0]['score'] - rows[1]['score'] < .10)):
            raise ValueError('insufficient map support or ambiguous hypotheses')
    first, last = (group[0] for group in hypotheses)
    pose = tuple(first[k] for k in ('x', 'y', 'yaw'))
    if (math.hypot(last['x']-pose[0], last['y']-pose[1]) > .10
            or abs(math.remainder(last['yaw']-pose[2], math.tau)) > math.radians(5)
            or evaluate(map_path, scans[-num:], pose)['inlier_fraction'] < .60):
        raise ValueError('stationary scan windows disagree')
    return pose, hypotheses


def raster(path):
    from experiments.classroom_prep.map.check_map import open_map, map_geometry, cell_state
    from hashlib import sha256
    with open_map(path) as (meta, img, header, pgm):
        x, y, _, res = map_geometry(meta)
        table = {'자유': 0, '점유': 100, '미확인': -1}
        cells = [table[cell_state(meta, img.getpixel((u, v)))]
                 for v in reversed(range(img.height)) for u in range(img.width)]
        identity = [sha256(b).hexdigest() for b in (header, pgm)]
        return identity, (img.width, img.height, x, y, res), cells


def check_grid(msg, geometry, cells):
    info, p = msg.info, msg.info.origin
    dims = info.width, info.height, p.position.x, p.position.y, info.resolution
    q = p.orientation
    if (msg.header.frame_id != 'map' or dims != geometry or
            (p.position.z, q.x, q.y, q.z, q.w) != (0, 0, 0, 0, 1)
            or list(msg.data) != cells):
        raise ValueError('map_server is not serving the requested raster')


def planar(p, q):
    if not (all(math.isfinite(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w))
            and max(abs(q.x), abs(q.y), abs(p.z)) < 1e-5 and abs(math.hypot(q.z, q.w)-1) < 1e-6):
        raise ValueError('invalid planar pose')
    return p.x, p.y, math.remainder(2*math.atan2(q.z, q.w), math.tau)


def _triple(row):
    from .budget_bench import _number
    if type(row) not in (tuple, list) or len(row) != 3 or not all(map(_number, row)):
        raise ValueError('invalid pose or variance')
    return tuple(row)


def convergence(seed, poses):
    """D's five latest estimates vs the initial pose, not physical stop error."""
    x, y, yaw = _triple(seed)
    if len(poses) < 5:
        raise ValueError('need five AMCL estimates')
    error = angle = variance = 0.
    last = 0
    for row in poses[-5:]:
        stamp = row['stamp_ns']
        if type(stamp) is not int or stamp <= last:
            raise ValueError('out-of-order AMCL estimate')
        last = stamp
        a, b, heading = _triple(row['pose'])
        vx, vy, va = _triple(row['variance'])
        if min(vx, vy, va) < 0:
            raise ValueError('negative AMCL variance')
        error = max(error, math.hypot(x-a, y-b))
        angle = max(angle, abs(math.remainder(heading-yaw, math.tau)))
        variance = max(variance, vx, vy)
    problems = []
    if error > .02:
        problems.append('seed_position')
    if angle > .03:
        problems.append('seed_heading')
    if variance > .0025:
        problems.append('xy_variance')
    return dict(position_max_m=error, heading_max_rad=angle,
                xy_variance_max_m2=variance, problems=problems)


def diagnostics(odom, poses, fit, tf_pose, timing):
    """Describe consistency without inferring absolute accuracy or motion safety."""
    last = poses[-1]
    angles = [yaw for t, _, _, yaw in odom if poses[0]['stamp_ns'] <= t <= last['stamp_ns']]
    if len(angles) < 2:
        raise ValueError('missing odometry across AMCL poses')
    delta = [math.remainder(a-angles[0], math.tau) for a in angles]
    x, y, yaw = last['pose']
    return dict(odom_span_deg=math.degrees(max(delta)-min(delta)),
                tf_distance_m=math.hypot(x-tf_pose[0], y-tf_pose[1]),
                tf_angle_deg=math.degrees(abs(math.remainder(yaw-tf_pose[2], math.tau))),
                map_inlier_fraction=fit['inlier_fraction'],
                time_ready=(set(timing) == {'/scan', '/odom'} and
                            all(v.report()['time_ready'] for v in timing.values())),
                motion_authorized=False)


def replay_cell_centres(msg):
    """Match scan_seed's cell centres in a private Jazzy 1.3.14 localization copy.

    AMCL's MAP_GXWX/MAP_WXGX use the integer cell index as a reference.
    The original occupancy grid and coordinate frame stay unchanged.
    """
    from copy import deepcopy
    out = deepcopy(msg)
    half = out.info.resolution / 2
    out.info.origin.position.x += half
    out.info.origin.position.y += half
    return out


class Localization(Capture):
    replay_model = None
    centered = False
    parked_alignment = False
    refresh_stack = None
    # Only for numerical diagnostics in isolated playback. Jazzy 1.3.14
    # pf.c computes E[x²] - E[x]² and -2 log(|mean phasor|). Both can dip
    # slightly below zero when many resampled particles coincide. This cap
    # (~4000 double epsilons at unit scale) does not prove the cause.
    _REPLAY_ROUNDOFF = 1e-12
    CENTER_MAP = '/moveit/parked_center_map'
    localizing = True
    # Predeclare the finite observation interval; do not discover it by
    # discarding a frame that failed TF lookup at shutdown. Keep recording
    # both raw streams during the drain period, including all timing faults.
    _WARMUP_NS = 5_000_000_000
    _END_NS = 19_000_000_000

    def __init__(self, directory, path, previous):
        self.path = path.resolve(strict=True)
        self.hashes, self.geometry, self.cells = raster(self.path)
        prior = json.loads(previous.read_text())
        if (prior.get('replay') or prior.get('source') == 'OFFLINE_REPLAY'
                or prior['motion_authorized'] is not False or
                not all(prior['timing'][k]['time_ready'] for k in ('/scan', '/odom'))):
            raise ValueError('prior capture did not pass timing')
        self.seed, self.hypotheses = seed_from(self.path, prior['scans'])
        self.prior_end = prior['scans'][-1]['stamp_ns']
        self.map_seen = self.seed_sent = False
        self.poses = []
        self.pending = None
        self.next_update = 0
        self.sources = {}
        super().__init__(directory)

    def align_parked(self):
        """Use the grid centres of the scan matcher for a stationary comparison."""
        a, b = (h[0] for h in self.hypotheses)
        if (self.replay_model or self.seed_sent or not (
                math.hypot(a['x']-b['x'], a['y']-b['y']) <= self.geometry[-1]/2
                and abs(math.remainder(a['yaw']-b['yaw'], math.tau)) <= .03)):
            raise ValueError('inconsistent parked seed windows')
        self.centered = self.parked_alignment = True

    def prior_std(self):
        # Two disjoint windows agreed within half a cell. Use at least
        # 1.5 cells and 6 degrees, never a fitted posterior or a zero prior.
        if self.parked_alignment:
            return max(.075, 1.5*self.geometry[-1]), math.radians(6)
        return .15, math.radians(12)

    def params(self, amcl, *, f75_refresh=False):
        if f75_refresh and not self.parked_alignment:
            raise ValueError('F75 refresh requires parked alignment')
        settings = dict(amcl['ros__parameters'])
        tolerance = settings.setdefault('transform_tolerance', 1.)
        if type(tolerance) not in (int, float) or not math.isfinite(tolerance) or tolerance < 0:
            raise ValueError('invalid AMCL transform tolerance')
        self.transform_tolerance_ns = round(tolerance * 1e9)
        settings.update(use_sim_time=False, set_initial_pose=False, always_reset_initial_pose=True,
                        save_pose_rate=-1., base_frame_id='base_footprint', scan_topic=self.SCAN,
                        tf_broadcast=True, global_frame_id='map', odom_frame_id='odom',
                        sigma_hit=.075, max_beams=120)
        if self.parked_alignment:
            if self.replay_model or not self.centered:
                raise ValueError('mixed localization settings')
            # Keep the original seed and laser measurements. Give the filter
            # more particles near the seed without multiplying beam weights.
            settings.update(map_topic=self.CENTER_MAP, laser_model_type='likelihood_field',
                            min_particles=3000, max_particles=8000)
            # At scan cadence the parked particle budget stalls on the Pi.
            # Limit beams and cap particle count. Keep more hypotheses than
            # the 500-particle floor that collapsed in the parked field run.
            if f75_refresh:
                # Limit only parked AMCL work. Obstacle detection keeps the full scan.
                # Keep the packaged 0.2 m likelihood width: 0.075 m biased
                # repeated stationary estimates on this 5 cm occupancy grid.
                settings.update(min_particles=1500, max_particles=2000, max_beams=38,
                                sigma_hit=.2)
            self.parked_budget = {k: settings[k] for k in (
                'min_particles', 'max_particles', 'max_beams', 'sigma_hit')}
        elif self.centered or self.replay_model:
            if not self.replay:
                raise ValueError('localization variants require offline replay')
            if self.centered:
                settings['map_topic'] = self.CENTER_MAP
            if self.replay_model:
                # The probabilistic model multiplies per-beam likelihoods.
                # Compare the packaged beam budget without changing the prior.
                model, beams = {
                    'likelihood_field_prob': ('likelihood_field_prob', 120),
                    'likelihood_field_prob_default_beams': (
                        'likelihood_field_prob', amcl['ros__parameters'].get('max_beams')),
                    'beam': ('beam', 90),
                }[self.replay_model]
                if type(beams) is not int or beams < 2:
                    raise ValueError('invalid AMCL beam count')
                settings.update(laser_model_type=model, max_beams=beams,
                                min_particles=1500, max_particles=4000)
            self.replay_beams = settings['max_beams']
        return {'map_server': {'ros__parameters': {'use_sim_time': False,
                                                    'yaml_filename': str(self.path)}},
                'amcl': {'ros__parameters': settings}}

    SCAN = '/moveit/stationary_amcl_scan'

    def attach(self, node, tf):
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from sensor_msgs.msg import LaserScan
        from rclpy.qos import qos_profile_sensor_data
        from nav_msgs.msg import OccupancyGrid
        from rclpy.qos import QoSProfile, DurabilityPolicy
        from std_srvs.srv import Empty
        self.node, self.tf = node, tf
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        if self.centered:
            if (not (self.replay or self.parked_alignment)
                    or node.resolve_topic_name(self.CENTER_MAP) != self.CENTER_MAP):
                raise ValueError('expected a dedicated stationary grid')
            self.centres = node.create_publisher(OccupancyGrid, self.CENTER_MAP, qos)
        node.create_subscription(OccupancyGrid, '/map', self.grid, qos)
        node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.pose, 10)
        self.initial = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
        if self.refresh_stack is None:
            self.update = node.create_client(Empty, '/request_nomotion_update')
        else:
            self.forwarded = set()
        self.window = ScanWindow()
        self.aligned = node.create_publisher(LaserScan, self.SCAN, qos_profile_sensor_data)
        node.create_timer(.005, self._flush)

    def _flush(self):
        from rclpy.time import Time
        if not self.window.frames:
            return
        self.source(self.SCAN, self.node.get_name())

        def covered(stamp):
            return (self.odometry and self.odometry[-1][0] >= stamp and
                    self.tf.can_transform('odom', 'base_scan', Time(nanoseconds=stamp)))

        self.window.drain(covered, self._deliver)

    def source(self, topic, name):
        pubs = self.node.get_publishers_info_by_topic(topic)
        if len(pubs) != 1 or pubs[0].node_name != name or pubs[0].node_namespace != '/':
            raise RuntimeError(f'unexpected localization source {topic}')
        gid = bytes(pubs[0].endpoint_gid)
        if len(gid) != 16 or not any(gid) or self.sources.setdefault(topic, gid) != gid:
            raise RuntimeError('localization publisher changed')

    def grid(self, msg):
        self.source('/map', 'map_server')
        check_grid(msg, self.geometry, self.cells)
        if self.centered:
            if not (self.replay or self.parked_alignment):
                raise ValueError('unconfigured stationary grid')
            self.centres.publish(replay_cell_centres(msg))
        self.map_seen = True

    def pose(self, msg):
        if self.refresh_stack is not None:
            received, mono = time.time_ns(), time.monotonic_ns()
        self.source('/amcl_pose', 'amcl')
        if self.centered:
            self.source(self.CENTER_MAP, self.node.get_name())
        stamp = msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec
        if (not self.seed_sent or msg.header.frame_id != 'map' or stamp <= self.prior_end
                or (self.poses and stamp <= self.poses[-1]['stamp_ns'])):
            raise ValueError('unrequested or out-of-order AMCL pose')
        p = msg.pose.pose
        cov = [float(msg.pose.covariance[i]) for i in (0, 7, 35)]
        limit = self._REPLAY_ROUNDOFF if self.replay else 0.
        if not all(math.isfinite(v) and v >= -limit for v in cov):
            raise ValueError(f'invalid AMCL covariance sample={len(self.poses)+1} '
                             f'diagonal={tuple(cov)}')
        row = dict(stamp_ns=stamp, pose=planar(p.position, p.orientation), variance=cov)
        if self.replay and min(cov) < 0:
            # Keep the complete original diagonal and sample. Use the upper
            # bound for comparison rather than asserting zero uncertainty.
            row['raw_variance'] = cov
            row['variance'] = [limit if v < 0 else v for v in cov]
        if self.refresh_stack is not None:
            if stamp not in self.forwarded:
                raise ValueError('AMCL pose without a forwarded scan')
            row.update(received_ns=received, received_mono_ns=mono)
            if not self.poses:
                # The first measured pose confirms AMCL processed the initial pose.
                from experiments.nav2_guard_sim.locked_rpp.amcl_updates import f75_amcl_updates
                self.refresh_stack.enter_context(f75_amcl_updates(self.node))
        self.poses.append(row)

    # Match the PC sensor freshness check without importing the driving stack.
    _MAX_AGE_NS = ScanWindow.MAX_AGE_NS

    def _initial_time(self, scan_ns, now_ns):
        """Use a measured odom sample covered by TF, behind its advancing edge."""
        from rclpy.time import Time

        if not self.odometry or not 0 <= now_ns - scan_ns < self._MAX_AGE_NS:
            return None
        newer = self.odometry[-1][0]
        if not 0 <= now_ns - newer < self._MAX_AGE_NS:
            return None
        # AMCL has its own subscriber. Leave at least one newer TF sample so
        # that delivery skew does not routinely put the seed ahead of its cache.
        have_newer_tf = False
        for stamp_ns, *_ in reversed(self.odometry):
            if stamp_ns <= self.prior_end or now_ns - stamp_ns >= self._MAX_AGE_NS:
                break
            if stamp_ns > newer:
                return None
            when = Time(nanoseconds=stamp_ns)
            if self.tf.can_transform('odom', 'base_footprint', when):
                if (have_newer_tf and stamp_ns < newer and stamp_ns <= scan_ns
                        and self.tf.can_transform('base_footprint', 'base_scan', when)
                        and self.tf.can_transform('odom', 'base_scan', when)):
                    return when
                have_newer_tf = True
            newer = stamp_ns
        return None

    def scan(self, msg, stamp, *, received_ns=None):
        super().scan(msg, stamp, received_ns=received_ns)
        if stamp <= self.prior_end:
            raise RuntimeError('overlap between prior and live observations')
        if not self.map_seen or len(self.odometry) < 2:
            return
        start = self.odometry[0][0]
        if (self.odometry[-1][0] - start < self._WARMUP_NS or
                not self._WARMUP_NS <= stamp - start < self._END_NS):
            return
        self.window.push(stamp, msg)

    def _drained(self):
        if not self.odometry or not self.scans:
            return False
        until = self.odometry[0][0] + self._END_NS + self._MAX_AGE_NS
        return self.odometry[-1][0] >= until and self.scans[-1]['stamp_ns'] >= until

    def _deliver(self, msg):
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from std_srvs.srv import Empty
        stamp = msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec
        if not self.seed_sent:
            if not self.initial.get_subscription_count():
                return False
            self.source('/initialpose', self.node.get_name())
            when = self._initial_time(stamp, time.time_ns())
            if when is None:
                return False
            seed = PoseWithCovarianceStamped()
            seed.header.frame_id = 'map'
            seed.header.stamp = when.to_msg()
            p = seed.pose.pose
            p.position.x, p.position.y, yaw = self.seed
            p.orientation.z, p.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
            # Prior spread only. This is not measured localization accuracy.
            position_std, yaw_std = self.prior_std()
            seed.pose.covariance[0] = seed.pose.covariance[7] = position_std**2
            seed.pose.covariance[35] = yaw_std**2
            if not 0 <= time.time_ns() - when.nanoseconds < self._MAX_AGE_NS:
                return False
            self.initial.publish(seed)
            self.seed_sent = True
            self.next_update = stamp + 1_000_000_000
        if not 0 <= time.time_ns()-stamp < self._MAX_AGE_NS:
            self.window.expired += 1
            return False
        self.aligned.publish(amcl_scan(msg) if self.parked_alignment and not self.replay else msg)
        if self.refresh_stack is not None:
            self.forwarded.add(stamp)
            return
        if stamp >= self.next_update and self.update.service_is_ready():
            if self.pending is not None:
                if not self.pending.done():
                    return
                self.pending.result()
            self.pending = self.update.call_async(Empty.Request())
            self.next_update = stamp + 900_000_000

    def _refresh_report(self):
        # The old pose can expire before the next one arrives, even when both
        # callbacks are individually fresh. Never count a service reply as a pose.
        ages = [p['received_ns'] - p['stamp_ns'] for p in self.poses]
        gaps = [b['received_mono_ns'] - a['received_mono_ns'] for a, b in pairwise(self.poses)]
        source = [b['stamp_ns'] - a['stamp_ns'] for a, b in pairwise(self.poses)]
        return dict(forwarded=len(self.forwarded), poses=len(self.poses),
                    missing=len(self.forwarded) - len(self.poses),
                    max_source_gap_ms=max(source)/1e6 if source else None,
                    max_receive_gap_ms=max(gaps)/1e6 if gaps else None,
                    max_age_ms=max(ages)/1e6 if ages else None,
                    future=sum(age < 0 for age in ages),
                    age_ge_180ms=sum(age >= self._MAX_AGE_NS for age in ages),
                    expired_before_next=sum(age + gap >= self._MAX_AGE_NS
                                            for age, gap in zip(ages, gaps)))

    def finish(self, sensors, timing):
        import rclpy.time
        from .scan_seed import evaluate
        super().finish(sensors, timing)
        print('AMCL_OBSERVED', self.map_seen, self.seed_sent, len(self.poses), flush=True)
        if self.refresh_stack is not None:
            refresh = self._refresh_report()
            print('F75_REFRESH', refresh, flush=True)
        if len(self.poses) < 5 or not self.map_seen or not self.seed_sent:
            raise RuntimeError('missing AMCL observations')
        if self.hashes != raster(self.path)[0]:
            raise RuntimeError('map files changed')
        latest = self.poses[-1]
        when = rclpy.time.Time(nanoseconds=latest['stamp_ns'])
        # Jazzy AMCL postdates map -> odom by transform_tolerance. Match
        # that correction to the actual scan-time odom -> base transform.
        correction = rclpy.time.Time(nanoseconds=latest['stamp_ns'] + self.transform_tolerance_ns)
        link = self.tf.lookup_transform_full(
            'map', correction, 'base_footprint', when, 'odom').transform
        tf_pose = planar(link.translation, link.rotation)
        fit = evaluate(self.path, self.scans, latest['pose'])
        metrics = diagnostics(self.odometry, self.poses, fit, tf_pose, timing)
        metrics['map_to_odom_stamp_ns'] = correction.nanoseconds
        if self.refresh_stack is not None:
            metrics['f75_refresh'] = refresh
            if any(refresh[k] for k in ('missing', 'future', 'age_ge_180ms',
                                        'expired_before_next')):
                metrics['time_ready'] = False
        if self.replay:
            metrics['roundoff_candidates'] = [
                i for i, row in enumerate(self.poses, 1) if 'raw_variance' in row]
            # Flag possible particle impoverishment. A narrow distribution
            # on repeated stationary scans does not establish pose accuracy.
            metrics['both_xy_std_at_most_1mm'] = [
                i for i, row in enumerate(self.poses, 1) if max(row['variance'][:2]) <= 1e-6]
        # A passing transport clock says nothing about localization precision.
        metrics['amcl_window'] = convergence(self.seed, self.poses)
        metrics['scan_window'] = self.window.summary()
        metrics['scan_window']['drained'] = self._drained()
        if (not metrics['scan_window']['drained'] or not self.window.sent or self.window.rejected
                or self.window.expired or self.window.frames):
            metrics['time_ready'] = False
        observed = dict(hashes=self.hashes, seed=self.seed, hypotheses=self.hypotheses,
                        poses=self.poses, fit=fit, tf_pose=tf_pose, diagnostics=metrics,
                        motion_authorized=False)
        if self.parked_alignment:
            observed['parked_cell_centres'] = True
            if hasattr(self, 'parked_budget'):
                observed['parked_budget'] = self.parked_budget
            observed['prior_std_m_rad'] = self.prior_std()
        if self.replay:
            observed['replay_settings'] = dict(cell_centres=self.centered,
                                               max_beams=getattr(self, 'replay_beams', 120),
                                               model=self.replay_model or ('likelihood_field' if self.parked_alignment else 'default'))
        self.label(observed)
        with (self.directory/'localization.json').open('x') as out:
            json.dump(observed, out, allow_nan=False)
        print('AMCL_PROJECTED', fit['inliers'], 'of', fit['rays'], 'motion_authorized=false', flush=True)
        print('AMCL_DIAGNOSTICS', metrics, flush=True)
        return metrics['time_ready']
