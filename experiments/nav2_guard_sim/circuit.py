"""Five-stop private SIM. No user-supplied ROS names, velocities or goals over HTTP."""
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from array import array
from io import BytesIO
import json
import math
from pathlib import Path
import threading
from xml.etree import ElementTree as ET

from experiments.classroom_prep.map.check_map import open_map, cell_state
from experiments.classroom_prep.map.draft_points import load_draft

ROUTE = ('HOME', 'S1', 'S2', 'G1', 'G2', 'HOME')
AMCL_MAP = '/guard_sim/likelihood_map'


def refine_grid(grid):
    """Subdivide for the SIM likelihood field, preserving every source cell."""
    from copy import deepcopy
    info = grid.info
    if (grid.header.frame_id != 'map' or info.width < 1 or info.height < 1
            or len(grid.data) != info.width * info.height
            or not math.isfinite(info.resolution) or info.resolution <= 0):
        raise ValueError('invalid localization map')
    out = deepcopy(grid)
    data = array('b')
    for i in range(0, len(grid.data), info.width):
        row = array('b', (v for v in grid.data[i:i+info.width] for _ in range(4)))
        data.extend(row * 4)
    out.info.width *= 4
    out.info.height *= 4
    out.info.resolution /= 4
    out.data = data
    return out


def keep_valid_final_path(filename):
    """Preserve RPP's final orientation phase on the same valid approach."""
    tree = ET.parse(filename)
    recovery = tree.find(".//RateController/RecoveryNode")
    if recovery is None or recovery[0].tag != 'ComputePathToPose':
        raise ValueError('unexpected Jazzy replanning tree')
    plan = recovery[0]
    fallback = ET.Element('Fallback')
    checks = ET.SubElement(fallback, 'ReactiveSequence')
    ET.SubElement(ET.SubElement(checks, 'Inverter'), 'GlobalUpdatedGoal')
    ET.SubElement(checks, 'GetCurrentPose', current_pose='{approach_pose}')
    ET.SubElement(checks, 'ArePosesNear', ref_pose='{approach_pose}',
                  target_pose=plan.attrib['goal'], tolerance='0.08')
    ET.SubElement(checks, 'IsPathValid', path=plan.attrib['path'], server_timeout='100')
    fallback.append(plan)
    recovery[0] = fallback
    tree.write(filename, encoding='utf-8')


def boxes(grid, res, origin):
    """Merge contiguous occupied pixels into horizontal wall strips."""
    for v, row in enumerate(grid):
        start = None
        for u, occupied in enumerate(row + [False]):
            if occupied and start is None:
                start = u
            if not occupied and start is not None:
                yield (origin[0]+res*(u+start)/2, origin[1]+res*(len(grid)-v-.5),
                       res*(u-start), res, .6)
                start = None


def build_world(sdf, robot, params, config):
    world = sdf.find('world')
    for item in world.findall('model'):
        if item.get('name') != 'floor':
            world.remove(item)
    # This test consumes only 2D scans. Avoid rendering an unused depth image
    # on the same CPU as the laser, TF and command watchdog.
    for link in robot.findall('link'):
        for sensor in link.findall("sensor[@type='depth']"):
            link.remove(sensor)
    robot.find("plugin[@name='gz::sim::systems::DiffDrive']/odom_publish_frequency").text = '100'
    robot.find(".//sensor[@type='imu']/update_rate").text = '100'
    x, y, yaw = config['home']
    robot.find('pose').text = f'{x} {y} 0 0 0 {yaw}'
    # One static body avoids hundreds of per-model updates on CPU rendering.
    if config['walls']:
        model = ET.SubElement(world, 'model', name='room')
        ET.SubElement(model, 'static').text = 'true'
        link = ET.SubElement(model, 'link', name='body')
    for i, (cx, cy, dx, dy, dz) in enumerate(config['walls']):
        for kind in ('visual', 'collision'):
            part = ET.SubElement(link, kind, name=f'{kind}_{i}')
            ET.SubElement(part, 'pose').text = f'{cx} {cy} {dz/2} 0 0 0'
            shape = ET.SubElement(ET.SubElement(part, 'geometry'), 'box')
            ET.SubElement(shape, 'size').text = f'{dx} {dy} {dz}'
    params['amcl']['ros__parameters'].update(
        map_topic=AMCL_MAP,
        initial_pose=dict(x=x, y=y, z=0., yaw=yaw),
        update_min_d=.025, update_min_a=.025, sigma_hit=.055, max_beams=120,
        alpha1=.002, alpha2=.002, alpha3=.002, alpha4=.002,
        laser_model_type='likelihood_field_prob', do_beamskip=True)
    params['controller_server']['ros__parameters']['controller_frequency'] = 25.
    params['velocity_smoother']['ros__parameters']['smoothing_frequency'] = 50.
    params['controller_server']['ros__parameters']['general_goal_checker'].update(
        xy_goal_tolerance=.020, yaw_goal_tolerance=.04)
    params['planner_server']['ros__parameters']['GridBased'].update(
        tolerance=0., use_astar=False, allow_unknown=False)
    params['controller_server']['ros__parameters']['FollowPath'].update(
        lookahead_dist=.34, rotate_to_heading_min_angle=.55, max_angular_accel=.8,
        min_approach_linear_velocity=.04)
    params['global_costmap']['global_costmap']['ros__parameters']['update_frequency'] = 4.


class Circuit:
    def __init__(self, source, draft, folder, obstacle):
        if any((parent/".git").exists() for parent in folder.resolve().parents):
            raise ValueError("store private SIM output outside git")
        folder.mkdir(mode=0o700)
        self.folder = folder
        # Snapshot both files before validating. Gazebo and Nav2 use the same grid.
        with open_map(source) as (meta, image, raw, pgm):
            self.source = folder/'map.yaml'
            self.source.write_bytes(raw)
            (folder/meta['image']).write_bytes(pgm)
            buf = BytesIO()
            image.save(buf, format='PNG')
            self.png = buf.getvalue()
            res, origin = float(meta['resolution']), meta['origin'][:2]
            grid = [[cell_state(meta, image.getpixel((u, v))) == '점유'
                     for u in range(image.width)] for v in range(image.height)]
        points = load_draft(self.source, draft)['draft']['candidates']
        if set(points) != set(ROUTE):
            raise ValueError('five draft points required')
        self.points = {k: tuple(float(p[key]) for key in ('x_m','y_m','yaw_rad'))
                       for k, p in points.items()}
        walls = list(boxes(grid, res, origin))
        if obstacle:
            if not all(map(math.isfinite, obstacle)) or min(obstacle[2:]) <= 0:
                raise ValueError('invalid obstacle')
            walls.append(obstacle)
        self.config = folder/'world.json'
        self.config.write_text(json.dumps(dict(home=self.points['HOME'], walls=walls)))
        self.state = dict(mode='SIM', points=self.points, route=ROUTE, index=0, pose=None,
                          status='BOOT', trail=[], plan=[], origin=origin, resolution=res,
                          obstacle=obstacle[:4] if obstacle else None, speed=0., distance=0.,
                          reason='')
        self.stop = threading.Event()
        self.start = threading.Event()
        self.retry = threading.Event()
        self.state['interruptions'] = []
        self.lock = threading.Lock()
        self.plans = []
        self.track = []
        self.legs = {}

    def record(self, stamp, x, y, yaw, speed):
        with self.lock:
            if self.track:
                self.state['distance'] += math.dist((x, y), self.track[-1][1:3])
            self.track.append((stamp, x, y, yaw, speed))
            self.state.update(pose=[x, y, yaw], speed=speed)
            trail = self.state['trail']
            if not trail or math.dist((x,y), trail[-1]) > .015:
                trail.append([x,y])

    def plan(self, msg):
        if msg.header.frame_id == 'map' and msg.poses:
            path = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
            with self.lock:
                self.plans.append((self.state['index'], path, len(self.track)))
                self.state['plan'] = path

    def save(self):
        (self.folder/'result.json').write_text(json.dumps(
            dict(state=self.state, plans=self.plans, track=self.track, legs=self.legs),
            allow_nan=False))

    def serve(self):
        circuit = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def reply(self, code, body=b'', kind='text/plain'):
                self.send_response(code)
                self.send_header('Content-Type', kind)
                self.send_header('Content-Length', str(len(body)))
                self.send_header('Cache-Control', 'no-store')
                self.send_header('X-Frame-Options', 'DENY')
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):
                if self.headers.get('Host') != host:
                    return self.reply(403)
                if self.path == '/':
                    return self.reply(200, Path(__file__).with_name('dashboard.html').read_bytes(),
                                      'text/html; charset=utf-8')
                if self.path == '/map.png':
                    return self.reply(200, circuit.png, 'image/png')
                if self.path == '/state':
                    with circuit.lock:
                        data = json.dumps(circuit.state, allow_nan=False).encode()
                    return self.reply(200, data, 'application/json')
                self.reply(404)

            def do_POST(self):
                if (self.headers.get('Host') != host or self.headers.get('Origin') != 'http://'+host
                        or self.headers.get('X-Moveit-Sim') != '1'
                        or self.headers.get('Content-Length','0') != '0'
                        or 'Transfer-Encoding' in self.headers):
                    return self.reply(403)
                code = 202
                with circuit.lock:
                    if self.path == '/stop':
                        circuit.stop.set()
                    elif (self.path == '/start' and circuit.state['status'] == 'READY'
                          and not circuit.start.is_set() and not circuit.stop.is_set()):
                        circuit.start.set()
                    elif (circuit.state['status'] == 'STOPPED'
                          and self.path == '/retry/' + str(len(circuit.state['interruptions']))
                          and not circuit.retry.is_set() and not circuit.stop.is_set()):
                        circuit.retry.set()
                    else:
                        code = 409
                self.reply(code)

        server = ThreadingHTTPServer(('127.0.0.1', 0), Handler)
        host = '127.0.0.1:' + str(server.server_port)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        (self.folder/'url').write_text('http://'+host)
        print('SIM', 'http://'+host, flush=True)
        return server
