"""Private stationary localization observations. Never submits navigation goals."""
from collections import deque
import json
import math
from pathlib import Path


class Capture:
    localizing = False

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

    def scan(self, msg, stamp):
        if msg.header.frame_id != 'base_scan':
            raise ValueError('unexpected scan frame')
        self.scans.append(dict(stamp_ns=stamp, angle_min=msg.angle_min,
                               angle_increment=msg.angle_increment, range_min=msg.range_min,
                               range_max=msg.range_max,
                               ranges=[v if math.isfinite(v) else None for v in msg.ranges]))

    def finish(self, sensors, timing):
        report = dict(sensors=sensors, timing={k: v.report() for k, v in timing.items()},
                      scans=list(self.scans), odometry=list(self.odometry), motion_authorized=False)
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


class Localization(Capture):
    localizing = True

    def __init__(self, directory, path, previous):
        self.path = path.resolve(strict=True)
        self.hashes, self.geometry, self.cells = raster(self.path)
        prior = json.loads(previous.read_text())
        if (prior['motion_authorized'] is not False or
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

    def params(self, amcl):
        settings = dict(amcl['ros__parameters'])
        settings.update(use_sim_time=False, set_initial_pose=False, always_reset_initial_pose=True,
                        save_pose_rate=-1., base_frame_id='base_footprint', scan_topic='scan',
                        tf_broadcast=True, global_frame_id='map', odom_frame_id='odom',
                        sigma_hit=.075, max_beams=120)
        return {'map_server': {'ros__parameters': {'use_sim_time': False,
                                                    'yaml_filename': str(self.path)}},
                'amcl': {'ros__parameters': settings}}

    def attach(self, node, tf):
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from nav_msgs.msg import OccupancyGrid
        from rclpy.qos import QoSProfile, DurabilityPolicy
        from std_srvs.srv import Empty
        self.node, self.tf = node, tf
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(OccupancyGrid, '/map', self.grid, qos)
        node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.pose, 10)
        self.initial = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
        self.update = node.create_client(Empty, '/request_nomotion_update')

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
        self.map_seen = True

    def pose(self, msg):
        self.source('/amcl_pose', 'amcl')
        stamp = msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec
        if (not self.seed_sent or msg.header.frame_id != 'map' or stamp <= self.prior_end
                or (self.poses and stamp <= self.poses[-1]['stamp_ns'])):
            raise ValueError('unrequested or out-of-order AMCL pose')
        p = msg.pose.pose
        cov = [msg.pose.covariance[i] for i in (0, 7, 35)]
        if not all(math.isfinite(v) and v >= 0 for v in cov):
            raise ValueError('invalid AMCL covariance')
        self.poses.append(dict(stamp_ns=stamp, pose=planar(p.position, p.orientation), variance=cov))

    def scan(self, msg, stamp):
        import rclpy.time
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from std_srvs.srv import Empty
        super().scan(msg, stamp)
        if stamp <= self.prior_end:
            raise RuntimeError('overlap between prior and live observations')
        if (not self.map_seen or len(self.odometry) < 2
                or self.odometry[-1][0]-self.odometry[0][0] < 5_000_000_000):
            return
        if not self.seed_sent:
            if (not self.initial.get_subscription_count()
                    or not self.tf.can_transform('odom', 'base_scan', rclpy.time.Time())):
                return
            self.source('/initialpose', self.node.get_name())
            seed = PoseWithCovarianceStamped()
            seed.header.frame_id = 'map'
            seed.header.stamp = self.tf.lookup_transform(
                'odom', 'base_footprint', rclpy.time.Time()).header.stamp
            p = seed.pose.pose
            p.position.x, p.position.y, yaw = self.seed
            p.orientation.z, p.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
            # Prior spread only. This is not measured localization accuracy.
            seed.pose.covariance[0] = seed.pose.covariance[7] = .15**2
            seed.pose.covariance[35] = math.radians(12)**2
            self.initial.publish(seed)
            self.seed_sent = True
            self.next_update = stamp + 1_000_000_000
        elif stamp >= self.next_update and self.update.service_is_ready():
            if self.pending is not None:
                if not self.pending.done():
                    return
                self.pending.result()
            self.pending = self.update.call_async(Empty.Request())
            self.next_update = stamp + 900_000_000

    def finish(self, sensors, timing):
        import rclpy.time
        from .scan_seed import evaluate
        super().finish(sensors, timing)
        print('AMCL_OBSERVED', self.map_seen, self.seed_sent, len(self.poses), flush=True)
        if len(self.poses) < 5 or not self.map_seen or not self.seed_sent:
            raise RuntimeError('missing AMCL observations')
        if self.hashes != raster(self.path)[0]:
            raise RuntimeError('map files changed')
        latest = self.poses[-1]
        when = rclpy.time.Time(nanoseconds=latest['stamp_ns'])
        link = self.tf.lookup_transform('map', 'base_footprint', when).transform
        tf_pose = planar(link.translation, link.rotation)
        fit = evaluate(self.path, self.scans, latest['pose'])
        metrics = diagnostics(self.odometry, self.poses, fit, tf_pose, timing)
        observed = dict(hashes=self.hashes, seed=self.seed, hypotheses=self.hypotheses,
                        poses=self.poses, fit=fit, tf_pose=tf_pose, diagnostics=metrics,
                        motion_authorized=False)
        with (self.directory/'localization.json').open('x') as out:
            json.dump(observed, out, allow_nan=False)
        print('AMCL_PROJECTED', fit['inliers'], 'of', fit['rays'], 'motion_authorized=false', flush=True)
        print('AMCL_DIAGNOSTICS', metrics, flush=True)
