"""Single obstacle in a throwaway copy of the airport. SIM use only."""
import argparse
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

import rclpy
import yaml
from gz.transport13 import Node
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.boolean_pb2 import Boolean
from nav2_msgs.action import FollowPath
from nav_msgs.msg import Odometry, Path as RosPath
from sensor_msgs.msg import LaserScan
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time

from study import HERE, LINE, X, gap, scene
AIR = HERE.parents[1]/'airport_sim'
sys.path.insert(0,str(AIR))
from run_case import stop
from verify_airport import initialize, wait, result, pose


def prepare(root,obj):
    folder = root/'airport_sim'
    shutil.copytree(AIR/'assets',folder/'assets')
    launch = folder/'airport.launch.py'
    shutil.copy(AIR/launch.name,launch)
    (root/'controller').symlink_to(HERE.parent)
    points = folder/'assets/waypoints.yaml'
    data = yaml.safe_load(points.read_text())
    data['waypoints']['HOME']['x'] = X
    points.write_text(yaml.safe_dump(data))
    x,y,r,_,_ = obj
    geom = f'<geometry><cylinder><radius>{r}</radius><length>1</length></cylinder></geometry>'
    sdf = folder/'assets/airport.sdf.xacro'
    xml = sdf.read_text().replace('<xacro:unless value="$(arg headless)">','').replace('</xacro:unless>','')
    xml = xml.replace('</world>',f'''
    <model name="r3_object"><static>true</static><pose>{X+x} {y} 0.5 0 0 0</pose>
    <link name="body"><collision name="solid">{geom}</collision>
    <visual name="visible">{geom}</visual></link></model></world>''')
    ET.fromstring(xml)
    sdf.write_text(xml)
    return launch


def drive(node,s,k,route):
    gz = Node()
    actual = []
    def collect(msg):
        for item in msg.pose:
            if item.name == 'r3_object':
                actual[:] = [item.position.x-X,item.position.y]
    gz.subscribe(Pose_V,'/world/default/pose/info',collect)
    poses = []
    scans = []
    def world(msg):
        p = msg.pose.pose.position
        poses.append((Time.from_msg(msg.header.stamp).nanoseconds/1e9,p.x-X,p.y,*actual))
    def scan(msg):
        scans.append((Time.from_msg(msg.header.stamp).nanoseconds/1e9,min(msg.ranges)))
    node.create_subscription(Odometry,'/airport/world_odom',world,100)
    node.create_subscription(LaserScan,'/scan',scan,qos_profile_sensor_data)
    amcl = initialize(node,dict(x=X,y=0.,yaw=0.))
    wait(node,lambda: actual and poses and len(poses[-1])==5 and scans,10,'missing observations')
    if math.hypot(*poses[-1][1:3])>.05:
        raise ValueError('unexpected spawn')
    action = ActionClient(node,FollowPath,'/follow_path')
    wait(node,action.server_is_ready,10,'no controller')
    path = RosPath()
    path.header.frame_id = 'map'
    path.poses = [pose(X+x,y,a) for x,y,a in route]
    if s == 3:
        # Resolve the transport endpoint before the crossing clock starts.
        wait(node,lambda:'/world/default/set_pose_vector' in gz.service_list(),12,'pose service absent')
        warm = Pose_V()
        model = warm.pose.add()
        model.name = 'r3_object'
        model.position.x,model.position.y,model.position.z = actual[0]+X,actual[1],.5
        model.orientation.w = 1.
        ok,reply = gz.request('/world/default/set_pose_vector',warm,Pose_V,Boolean,2500)
        if not ok or not reply.data:
            raise RuntimeError('pose service unavailable before dispatch')
    start = poses[-1][0]
    goal = FollowPath.Goal(path=path,controller_id='FollowPath',
                           goal_checker_id='general_goal_checker',progress_checker_id='progress_checker')
    handle = result(node,action.send_goal_async(goal))
    if not handle.accepted:
        raise RuntimeError('goal rejected')
    future = handle.get_result_async()
    last = -1
    cancel = False
    while not future.done():
        wait(node,lambda: future.done() or poses[-1][0]-start>=last+.05,5,'no world odometry')
        t = poses[-1][0]-start
        x,y,r,_,vy = scene(s,k,t)[0]
        if vy and t<9:
            req = Pose_V()
            model = req.pose.add()
            model.name = 'r3_object'
            model.position.x,model.position.y,model.position.z = x+X,y,.5
            model.orientation.w = 1.
            ok,ans = gz.request('/world/default/set_pose_vector',req,Pose_V,Boolean,1000)
            if not ok or not ans.data:
                raise RuntimeError('object update failed')
        last = t
        if t>25 and not future.done():
            result(node,handle.cancel_goal_async())
            cancel = True
            break
    reply = result(node,future)
    end = poses[-1][0]
    wait(node,lambda:poses[-1][0]>end+.5,5,'no settling data')
    samples = [[ts-start,x,y,ox,oy] for ts,x,y,ox,oy in poses if ts>=start]
    if s==3 and max(p[4] for p in samples)-min(p[4] for p in samples)<.5:
        raise RuntimeError('object did not move')
    closest = min(math.hypot(x-ox,y-oy)-r-.22 for _,x,y,ox,oy in samples)
    return dict(s=s,seed=k,amcl=amcl,seconds=end-start,status=reply.status,code=reply.result.error_code,
                canceled=cancel,gap=closest,samples=samples,
                scan_min=[[ts-start,d] for ts,d in scans if ts>=start and math.isfinite(d)])


def simulate(p,s,k,out,route):
    if (not os.getenv('GZ_PARTITION') or os.getenv('ROS_AUTOMATIC_DISCOVERY_RANGE')!='LOCALHOST'
            or int(os.getenv('ROS_DOMAIN_ID','0')) in (0,3)):
        raise RuntimeError('use dedicated SIM isolation')
    out.mkdir()
    with tempfile.TemporaryDirectory() as tmp, (out/'launch.log').open('w') as log:
        launch = prepare(Path(tmp),scene(s,k,0)[0])
        group = subprocess.Popen(['ros2','launch',str(launch),'research_controller:='+p],
                                 stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        try:
            rclpy.init(args=[])
            node = rclpy.create_node('r3_check',parameter_overrides=[Parameter('use_sim_time',value=True)])
            data = drive(node,s,k,route)
            data.update(profile=p,sha=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip())
            (out/'gazebo.json').write_text(json.dumps(data,allow_nan=False))
            print(p,s,k,data['status'],data['code'],data['gap'],len(data['scan_min']),flush=True)
        finally:
            rclpy.try_shutdown()
            stop(group)


if __name__ == '__main__':
    a = argparse.ArgumentParser()
    a.add_argument('profile',choices=['DWB','RPP','MPPI'])
    a.add_argument('scene',type=int,choices=[2,3])
    a.add_argument('out',type=Path)
    a.add_argument('--seed',type=int,default=301)
    args = a.parse_args()
    simulate(args.profile,args.scene,args.seed,args.out,LINE)
