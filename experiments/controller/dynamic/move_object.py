"""Gazebo request worker. Never wait for RPC in the Python pose callback process."""
import os
import sys

from gz.transport13 import Node
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.boolean_pb2 import Boolean

if __name__ == '__main__':
    if not os.environ.get('GZ_PARTITION','').startswith('r3_'):
        raise RuntimeError('use dedicated r3_ partition')
    gz = Node()
    for line in sys.stdin:
        x,y = map(float,line.split())
        req = Pose_V()
        obj = req.pose.add()
        obj.name = 'r3_object'
        obj.position.x,obj.position.y,obj.position.z = x,y,.5
        obj.orientation.w = 1.
        ok,answer = gz.request('/world/default/set_pose_vector',req,Pose_V,Boolean,2000)
        print('ok' if ok and answer.data else 'failed',flush=True)
