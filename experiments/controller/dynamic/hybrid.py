"""One-shot low speed Frenet path adapter for the 4 m experimental corridor."""
import argparse
from math import atan
from pathlib import Path
import os
import sys

import numpy as np

from study import HERE, LINE, R, run, scene

sys.path.insert(0, str(HERE.parent))
from frenet import X, map_gap, smooth, trajectory


def candidate(objects):
    fixed = [(x,y,r) for x,y,r,v,w in objects if v==0 and w==0]
    allowed = []
    for d in (.8,-.8,1.,-1.,1.2,-1.2):
        for sec in (15,17,19,21):
            _,xy,v,w = trajectory(sec,d)
            if v.max() > .500001 or max(abs(w))>1.9:
                continue
            if max(abs(np.diff(v)))*20>2.5 or max(abs(np.diff(w)))*20>3.2:
                continue
            clearance = min((np.hypot(xy[:,0]-X-x,xy[:,1]-y).min()-r-R
                             for x,y,r in fixed),default=np.inf)
            if clearance<.32+.5*.025 or map_gap(xy).min()<.22:
                continue
            score = sec+8*d*d+.01*(45*d*d+720*16/sec**5)
            allowed.append(dict(d=d,sec=sec,min_gap=clearance,score=score,
                                peak_v=v.max(),peak_w=max(abs(w))))
            # Longer duration only increases this score for the same offset.
            break
    return min(allowed,key=lambda a:a['score'],default=None)


def reference(objects):
    # Only stationary obstacles intruding on the direct route trigger a search.
    if not any(0<x<4 and abs(y)<r+R+.12 and vx==vy==0
               for x,y,r,vx,vy in objects):
        return LINE
    plan = candidate(objects)
    if not plan:
        return None
    d = plan['d']
    path = []
    for s,_,_ in LINE:
        z = min(s,4-s)/2
        slope = d*15*z*z*(1-z)**2*np.sign(2-s)
        path.append((s,d*smooth(z),atan(slope)))
    return path


class Adapter:
    def __init__(self):
        self.sent = False
        self.hold = False

    def __call__(self,p,objects,t):
        if self.sent:
            return None if self.hold else []
        route = reference(objects)
        self.sent = True
        self.hold = route is None
        return route


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('out',type=Path)
    ap.add_argument('--exe',type=Path,default=Path('/tmp/r3-build/probe'))
    ap.add_argument('--seeds',nargs='+',type=int,default=list(range(301,311)))
    ap.add_argument('--scenes',nargs='+',type=int,default=list(range(1,8)))
    args = ap.parse_args()
    if os.getenv('ROS_AUTOMATIC_DISCOVERY_RANGE')!='LOCALHOST' or int(os.getenv('ROS_DOMAIN_ID','0')) in (0,3):
        ap.error('isolated domain required')
    args.out.mkdir()
    for seed in args.seeds:
        for s in args.scenes:
            run('RPP',s,seed,args.out,args.exe,planner=Adapter(),prediction=True)
