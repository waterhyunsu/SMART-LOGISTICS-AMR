"""S8 ablation only. One new static obstacle on the x axis, ideal detection."""
import argparse
import os
from pathlib import Path

import numpy as np
from hybrid import X, map_gap, smooth
from study import DT, LINE, R, run


def curve(x, start, peak, offset):
    length = np.where(x < peak, peak-start, peak-4.)
    u = np.where(x < peak, (x-start)/length, (x-4)/length)
    slope = offset*30*u**2*(1-u)**2/length
    return offset*smooth(u), slope


def bypass(start, obj):
    ox, oy, radius, vx, vy = obj
    if vx or vy or not start+.75 < ox < 3.25:
        return None
    peak = start+.8*(ox-start)  # Reach the lateral offset before the object.
    # Prefer less lateral travel, then the side away from the object.
    for amplitude in (.8,1.,1.2,1.4):
        d = amplitude if oy <= 0 else -amplitude
        x = np.linspace(start,4.,301)
        y, slope = curve(x,start,peak,d)
        if min(np.hypot(x-ox,y-oy))-radius-R < .34:
            continue
        if min(map_gap(np.column_stack((X+x,y)))) < .24:
            continue
        for duration in (15,19,23,27,35,45):
            t = np.linspace(0,1,20*duration+1)
            s = start+(4-start)*smooth(t)
            _, dy = curve(s,start,peak,d)
            v = np.gradient(s,DT)*np.hypot(1,dy)
            w = np.gradient(np.arctan(dy),DT)
            if (max(v)<=.5 and max(abs(w))<=1.9 and
                    max(abs(np.diff(v)))<=2.5*DT and max(abs(np.diff(w)))<=3.2*DT):
                return list(zip(x,y,np.arctan(slope)))
    return None


class StopAndPlan:
    def __init__(self):
        self.phase = 'start'
        self.seen = None

    def __call__(self,p,objects,t):
        if self.phase == 'start':
            self.phase = 'straight' if not objects else 'hold'
            return LINE if not objects else None
        if self.phase == 'straight':
            if not objects:
                return []
            self.phase = 'brake'
            self.seen = objects.copy()
        if self.phase == 'hold' or len(objects)!=1 or objects!=self.seen:
            self.phase = 'hold'
            return None
        if self.phase == 'bypass':
            return []
        if any(abs(n)>1e-6 for n in p[1:]):
            return None
        route = bypass(p[0],objects[0])
        self.phase = 'bypass' if route else 'hold'
        return route


if __name__=='__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('out',type=Path)
    ap.add_argument('--exe',type=Path,default=Path('/tmp/r3-build/probe'))
    args = ap.parse_args()
    if os.getenv('ROS_AUTOMATIC_DISCOVERY_RANGE')!='LOCALHOST' or int(os.getenv('ROS_DOMAIN_ID','0')) in (0,3):
        ap.error('isolated domain required')
    args.out.mkdir()
    for seed in range(301,311):
        run('RPP',8,seed,args.out,args.exe,planner=StopAndPlan(),prediction=True)
