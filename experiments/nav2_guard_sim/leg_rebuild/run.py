"""실제 Jazzy Nav2에서 F75 → 센서 재시작 → 재생성 방식별 HOME 비교. 실차·장치 없음."""
import json, math, os, signal, subprocess, sys, time
from pathlib import Path
import rclpy
from action_msgs.msg import GoalStatusArray
from geometry_msgs.msg import PoseWithCovarianceStamped, TwistStamped
from lifecycle_msgs.srv import ChangeState, GetState
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ManageLifecycleNodes as M
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_srvs.srv import Empty
import world
# run.py MODE OUT_DIR PARAMS_YAML [--no-seed] [--f75-only]
MODE, SEED = sys.argv[1], '--no-seed' not in sys.argv
W = Path(sys.argv[2]).resolve(); W.mkdir(parents=True); world.write(str(W)); HERE = Path(__file__).parent
P = subprocess.Popen; procs = []; R = dict(mode=MODE, seed=SEED)
log = open(W/'nav.log', 'w')
nav = P([sys.executable, '-m', 'experiments.classroom_prep.real_field.onboard_nav', '--params', str(Path(sys.argv[3]).resolve()), '--map', str(W/'map.yaml'), '--grid-10hz'], stdout=log, stderr=log, start_new_session=True); procs.append(nav)
for a, b in (('base_footprint', 'base_link'), ('base_link', 'base_scan')):
    procs.append(P([os.environ['CONDA_PREFIX']+'/lib/tf2_ros/static_transform_publisher', '--frame-id', a, '--child-frame-id', b], stdout=log, stderr=log, start_new_session=True))
rclpy.init(); n = rclpy.create_node('bench')
poses, grids, cmds, stat = [], [], [], []
n.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', lambda m: poses.append((time.monotonic(), m.pose.pose.position.x, m.pose.pose.position.y, 2*math.atan2(m.pose.pose.orientation.z, m.pose.pose.orientation.w))), 10)
n.create_subscription(OccupancyGrid, '/moveit/observed_occupancy', lambda m: grids.append(time.monotonic()), 5)
n.create_subscription(TwistStamped, '/cmd_vel_nav', lambda m: cmds.append((time.monotonic(), m.twist.linear.x, m.twist.angular.z)), 50)
n.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status', lambda m: stat.append(len(m.status_list)), 10)
seed_pub = n.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
nomo = n.create_client(Empty, '/request_nomotion_update')
def spin(s):
    end = time.monotonic()+s
    while time.monotonic() < end: rclpy.spin_once(n, timeout_sec=.02)
CL = {}
def call(kind, name, req, t=40.):
    # 호출마다 만들지 않고 유지한다. 새 클라이언트의 첫 요청은 발견이 덜 끝나 유실될 수 있다.
    if name not in CL: CL[name] = n.create_client(kind, name); CL[name].wait_for_service(timeout_sec=20.); spin(.7)
    c = CL[name]; assert c.wait_for_service(timeout_sec=20.), name
    f = c.call_async(req); rclpy.spin_until_future_complete(n, f, timeout_sec=t)
    assert f.done(), name+' timeout'; return f.result()
def manage(which, command):
    r = call(M, f'/lifecycle_manager_{which}/manage_nodes', M.Request(command=command)).success
    print(' ', which, command, r, flush=True); return r
def change(node, *ids):
    for i in ids:
        q = ChangeState.Request(); q.transition.id = i
        r = call(ChangeState, f'/{node}/change_state', q).success; print('  change', node, i, r, flush=True)
        if not r: return False
    return True
def state(node): return call(GetState, f'/{node}/get_state', GetState.Request()).current_state.label
NODES = ('map_server','amcl','planner_server','controller_server','behavior_server','velocity_smoother','collision_monitor','bt_navigator')
T = {'/map': 'map_server', '/amcl_pose': 'amcl', '/cmd_vel': 'collision_monitor', '/navigate_to_pose/_action/status': 'bt_navigator', '/plan': 'planner_server', '/compute_path_to_pose/_action/status': 'planner_server', '/moveit/observed_occupancy': 'global_costmap', '/cmd_vel_nav': 'controller_server', '/follow_path/_action/status': 'controller_server', '/cmd_vel_smoothed': 'velocity_smoother'}
def gids(): return {t: sorted(bytes(p.endpoint_gid).hex() for p in n.get_publishers_info_by_topic(t) if p.node_name == o) for t, o in T.items()}
def diff(a, b): return {t: ('유지' if a[t] == b[t] else f'변경({len(b[t])}개)') for t in T}
def robot(pose, tag):
    p = P([sys.executable, str(HERE/'robot.py'), *map(str, pose), str(W/f'{tag}.json')], stdout=log, stderr=log, start_new_session=True); procs.append(p); spin(2.5); return p
def stop(p):
    os.killpg(p.pid, signal.SIGINT)
    try: p.wait(8)
    except subprocess.TimeoutExpired: os.killpg(p.pid, signal.SIGKILL); p.wait()
def seed(x, y, yaw):
    m = PoseWithCovarianceStamped(); m.header.frame_id = 'map'; m.header.stamp = n.get_clock().now().to_msg()
    m.pose.pose.position.x, m.pose.pose.position.y = x, y; m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
    m.pose.covariance[0] = m.pose.covariance[7] = .05**2; m.pose.covariance[35] = .05**2; seed_pub.publish(m)
def settle(k=10):
    poses.clear()
    for _ in range(k*6):
        if nomo.service_is_ready(): nomo.call_async(Empty.Request())
        spin(.12)
        if len(poses) >= k: break
    return poses[-1][1:] if poses else None
def err(a, b): return [round(math.dist(a[:2], b[:2])*100, 2), round(abs(math.degrees(math.remainder(a[2]-b[2], math.tau))), 2)]
ac = ActionClient(n, NavigateToPose, '/navigate_to_pose')
def go(pose, tag, limit=95.):
    assert ac.wait_for_server(timeout_sec=15.); g = NavigateToPose.Goal(); g.pose.header.frame_id = 'map'
    g.pose.pose.position.x, g.pose.pose.position.y = pose[:2]; g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(pose[2]/2), math.cos(pose[2]/2)
    before = json.loads((W/f'{tag}.json').read_text()); t0 = time.monotonic(); c0, g0 = len(cmds), len(grids); stat.clear()
    f = ac.send_goal_async(g); rclpy.spin_until_future_complete(n, f, timeout_sec=10.); h = f.result() if f.done() else None; track = []
    if not h or not h.accepted: return dict(result='거부')
    rf = h.get_result_async(); last = 0
    while not rf.done() and time.monotonic()-t0 < limit:
        if time.monotonic()-last > .1 and nomo.service_is_ready(): nomo.call_async(Empty.Request()); last = time.monotonic()
        rclpy.spin_once(n, timeout_sec=.02)
        a = json.loads((W/f'{tag}.json').read_text())
        track.append((time.monotonic(), a['x'], a['y'], a['yaw']))
        if time.monotonic()-t0 > 25 and a['moved']+a['turned'] < .01+before['moved']+before['turned']: break
    done = rf.done(); code = {4:'SUCCEEDED',5:'CANCELED',6:'ABORTED'}.get(rf.result().status) if done else '미완료(정지 유지)'
    secs = time.monotonic()-t0
    if not done: h.cancel_goal_async()
    spin(1.5); a = json.loads((W/f'{tag}.json').read_text())
    (W/f'{tag}_trace.json').write_text(json.dumps(dict(goal=pose, t0=t0, cmds=cmds[c0:], amcl=[p for p in poses if p[0] >= t0], true=track)))
    return dict(result=code, seconds=round(secs, 1), moved_m=round(a['moved']-before['moved'], 3), turned_rad=round(a['turned']-before['turned'], 3), true_error_cm_deg=err((a['x'], a['y'], a['yaw']), pose), nonzero_cmd=sum(1 for c in cmds[c0:] if c[1] or c[2]), zero_cmd=sum(1 for c in cmds[c0:] if not (c[1] or c[2])), grids=len(grids)-g0, status_rows_max=max(stat, default=0))
try:
    if '--f75-only' in sys.argv: MODE = 'stop'
    HOME = (-.4, -.2, 0.)
    r = robot(HOME, 'F75'); spin(4)
    assert manage('localization', M.Request.STARTUP); seed(*HOME); spin(1)
    home = settle(); R['HOME_amcl_error'] = err(home, HOME)
    assert manage('navigation', M.Request.STARTUP); spin(2)
    f75 = (home[0]+.75*math.cos(home[2]), home[1]+.75*math.sin(home[2]), home[2]+math.pi)
    first = gids(); assert all(first.values()), first
    R['F75'] = go(f75, 'F75'); print('F75', R['F75'], flush=True)
    t = json.loads((W/'F75.json').read_text()); true = (t['x'], t['y'], t['yaw']); at = settle(); R['F75_amcl_vs_true'] = err(at, true)
    if MODE == 'stop': raise SystemExit
    stop(r); spin(1.5); g0 = len(grids)
    if MODE in ('full', 'full_early'):
        ok = manage('navigation', M.Request.RESET); R['state_after_reset'] = {x: state(x) for x in NODES}
        ok = ok and manage('navigation', M.Request.CONFIGURE); spin(1.5); R['gid_after_configure'] = diff(first, gids())
        if MODE == 'full_early': R['activate_without_sensors'] = manage('navigation', M.Request.RESUME)
    if MODE == 'two': # 제어기·플래너만 직접 전환 (lifecycle manager 우회)
        R['ok'] = change('controller_server', 4, 2, 1) and change('planner_server', 4, 2, 1); spin(1)
    r = robot(true, 'HOME'); spin(1.5)
    R['amcl_after_new_odom_vs_true'] = err(settle(), true)
    if SEED: seed(*at); spin(1); R['amcl_after_reseed_vs_true'] = err(settle(), true)
    if MODE == 'full': R['activate'] = manage('navigation', M.Request.RESUME)
    if MODE == 'two': R['activate'] = change('planner_server', 3) and change('controller_server', 3)
    if MODE == 'pause': R['activate'] = manage('navigation', M.Request.PAUSE) and manage('navigation', M.Request.RESUME)
    spin(6); R['states_before_home'] = {x: state(x) for x in NODES}
    R['gid_final'] = diff(first, gids()); g1 = len(grids); spin(2); R['grid_hz_before_home'] = (len(grids)-g1)/2
    R['HOME'] = go(home, 'HOME'); print('HOME', R['HOME'], flush=True)
    t = json.loads((W/'HOME.json').read_text()); R['HOME_true_error_vs_start'] = err((t['x'], t['y'], t['yaw']), HOME)
except BaseException as e:
    import traceback; traceback.print_exc(); R['error'] = repr(e)
finally:
    (W/'result.json').write_text(json.dumps(R, ensure_ascii=False, indent=1)); print(json.dumps(R, ensure_ascii=False, indent=1), flush=True)
    for p in reversed(procs):
        if p.poll() is None:
            try: os.killpg(p.pid, signal.SIGINT)
            except ProcessLookupError: pass
    time.sleep(4)
    for p in procs:
        try: os.killpg(p.pid, signal.SIGKILL)
        except ProcessLookupError: pass
