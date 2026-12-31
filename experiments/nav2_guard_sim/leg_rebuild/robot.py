"""가상 기체 한 회차: 새 프로세스 = 새 발행자, 오돔은 (0,0,0)부터. #69 field_owner 대역."""
import json, math, sys, time
import numpy as np, rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from action_msgs.msg import GoalStatusArray
from geometry_msgs.msg import TransformStamped, TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster
from unique_identifier_msgs.msg import UUID
from world import SEGS
x, y, yaw = map(float, sys.argv[1:4]); out = sys.argv[4]
rclpy.init()
o = Node('moveit_field_odom'); l = Node('ld08_driver'); w = Node('moveit_field_owner')
S = dict(x=x, y=y, yaw=yaw, ox=0., oy=0., oyaw=0., v=0., w=0., t=time.monotonic(), cmd=0., goal=None, zero=0, acked=None, moved=0., turned=0., nz=0)
po = o.create_publisher(Odometry, '/odom', 10); br = TransformBroadcaster(o)
ps = l.create_publisher(LaserScan, '/scan', 10)
pu = w.create_publisher(UUID, '/moveit/zero_ack_goal', 1)
def cmd(m):
    v, a = m.twist.linear.x, m.twist.angular.z
    S.update(v=v, w=a, cmd=time.monotonic())
    if v or a: S['nz'] += 1
    # 실행 중 목표의 0 명령을 3개 본 뒤 계산 개시 통지 한 번 (#69 순서의 대역)
    if S['goal'] and S['acked'] != S['goal'] and not v and not a:
        S['zero'] += 1
        if S['zero'] >= 3:
            u = UUID(); u.uuid = list(S['goal']); pu.publish(u); S['acked'] = S['goal']; S['zero'] = 0
w.create_subscription(TwistStamped, '/cmd_vel', cmd, 10)
def status(m):
    run = [bytes(s.goal_info.goal_id.uuid) for s in m.status_list if s.status == 2]
    S['goal'] = run[0] if len(run) == 1 else None
w.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status', status, 10)
def step():
    now = time.monotonic(); dt = now - S['t']; S['t'] = now
    v, a = (S['v'], S['w']) if now - S['cmd'] < .2 else (0., 0.)
    for X, Y, T in (('x','y','yaw'), ('ox','oy','oyaw')):
        S[X] += v*dt*math.cos(S[T]+a*dt/2); S[Y] += v*dt*math.sin(S[T]+a*dt/2); S[T] += a*dt
    S['moved'] += abs(v*dt); S['turned'] += abs(a*dt)
    st = o.get_clock().now().to_msg()
    m = Odometry(); m.header.stamp = st; m.header.frame_id = 'odom'; m.child_frame_id = 'base_footprint'
    m.pose.pose.position.x, m.pose.pose.position.y = S['ox'], S['oy']
    m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(S['oyaw']/2), math.cos(S['oyaw']/2)
    m.twist.twist.linear.x, m.twist.twist.angular.z = v, a
    t = TransformStamped(); t.header = m.header; t.child_frame_id = 'base_footprint'
    t.transform.translation.x, t.transform.translation.y = S['ox'], S['oy']; t.transform.rotation = m.pose.pose.orientation
    br.sendTransform(t); po.publish(m)
rng = np.random.default_rng(1); ang = np.arange(360)*math.pi/180
A = np.array([s[:2] for s in SEGS]); D = np.array([s[2:] for s in SEGS]) - A
def scan():
    st = l.get_clock().now().to_msg()
    d = np.stack([np.cos(ang+S['yaw']), np.sin(ang+S['yaw'])], 1)
    q = A - np.array([S['x'], S['y']])
    den = d[:, None, 0]*D[None, :, 1] - d[:, None, 1]*D[None, :, 0]
    with np.errstate(divide='ignore', invalid='ignore'):
        r = (q[None, :, 0]*D[None, :, 1] - q[None, :, 1]*D[None, :, 0])/den
        u = (q[None, :, 0]*d[:, None, 1] - q[None, :, 1]*d[:, None, 0])/den
    r[(r <= 0) | (u < 0) | (u > 1) | ~np.isfinite(r)] = np.inf
    r = r.min(1) + rng.normal(0, .005, 360)
    m = LaserScan(); m.header.stamp = st; m.header.frame_id = 'base_scan'
    m.angle_min, m.angle_max, m.angle_increment = 0., 2*math.pi-math.pi/180, math.pi/180
    m.scan_time = .1; m.range_min, m.range_max = .16, 8.
    m.ranges = np.where(r < 8, r, np.inf).astype(np.float32).tolist(); ps.publish(m)
o.create_timer(.02, step); l.create_timer(.1, scan)
def dump():
    json.dump({k: v for k, v in S.items() if k not in ('goal', 'acked')}, open(out+'.tmp', 'w')); import os; os.replace(out+'.tmp', out)
o.create_timer(.25, dump)
ex = SingleThreadedExecutor(); [ex.add_node(n) for n in (o, l, w)]
try: ex.spin()
except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException): pass
finally: dump()
