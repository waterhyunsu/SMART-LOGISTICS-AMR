"""Jazzy plugins in a fixed-step differential-drive loop; no ROS motor output."""
import argparse
import gzip
import hashlib
import json
from math import cos, sin, hypot, sqrt, inf
import os
from pathlib import Path
import random
import subprocess
from time import perf_counter
import numpy as np
import yaml
from crossing import wait_for_crossing

HERE = Path(__file__).resolve().parent
PROFILES = yaml.safe_load((HERE.parent/'profiles.yaml').read_text())
DT = .05
R = .22
X = 5.6
LINE = [(p[0]-X, 0., 0.) for p in json.loads((HERE.parent/'paths.json').read_text())['straight']]
Y, XS = np.mgrid[-60:60, -60:60]*.05 + .025


def scene(s, seed, t):
    rng = random.Random(seed)
    dx, dy, delay = rng.uniform(-.18,.18), rng.uniform(-.12,.12), rng.uniform(-.65,.65)
    bag = (2+dx,dy,.20,0.,0.)
    cross = (2+dx,.48*(t-4.2-delay),.27,0.,.48)
    if s == 1:
        return []
    if s == 2:
        return [bag]
    if s == 3:
        return [cross]
    if s == 4:
        return [(1.1+dx+.18*t,dy,.27,.18,0.)]
    if s == 5:
        return [cross, (2.9-dx,.38*(7.8+delay-t),.27,0.,-.38),
                (1.5+dx+.14*t, .85+dy, .27,.14,0.)]
    if s == 6:
        return [(i*.4, k*(.77+dy/2), .21,0.,0.) for k in (-1,1) for i in range(2,10)]
    if s == 7:
        return [(2+dx,i*.40,.23,0.,0.) for i in range(-6,7)]
    if s == 8:
        return [] if t < 2. else [bag]
    raise ValueError(s)


def gap(p, objects):
    return min((hypot(x-p[0], y-p[1])-r-R for x,y,r,_,_ in objects), default=inf)


def ttc(p, objects):
    x,y,a,v,_ = p
    first = inf
    for ox,oy,r,vx,vy in objects:
        dx, dy = ox-x, oy-y
        vx, vy = vx-v*cos(a), vy-v*sin(a)
        b, c, k = dx*vx+dy*vy, dx*dx+dy*dy-(R+r)**2, vx*vx+vy*vy
        if c <= 0:
            return 0.
        if k and b < 0 and b*b >= k*c:
            first = min(first, (-b-sqrt(b*b-k*c))/k)
    return first


def grid(x,y,objects):
    # Circular objects, exact input at the current tick, 5 cm cells.
    d = np.full(XS.shape, 5.)
    for ox,oy,r,_,_ in objects:
        i,j = round((ox-x)*20)+60, round((oy-y)*20)+60
        if min(i,j) < -21 or max(i,j) > 141:
            continue
        a = np.s_[max(0,j-21):j+21, max(0,i-21):i+21]
        d[a] = np.minimum(d[a],np.hypot(XS[a]+x-ox,Y[a]+y-oy)-r)
    return np.where(d<=0,254,np.where(d<=R,253,np.where(d<=.70,
                    252*np.exp(-3*(d-R)),0))).astype('uint8')


def step(p, cmd):
    x,y,a,v,w = p
    v = max(v-.125,min(v+.125,max(-.35,min(.5,cmd[0]))))
    w = max(w-.16,min(w+.16,max(-1.9,min(1.9,cmd[1]))))
    return (x+DT*v*cos(a+DT*w/2), y+DT*v*sin(a+DT*w/2), a+DT*w, v,w)


def probe(proc, p, objects, path):
    data = [*p,len(path),*(n for pt in path for n in pt)]
    proc.stdin.write((' '.join(map(str,data))+'\n').encode()+grid(*p[:2],objects).tobytes())
    proc.stdin.flush()
    line = proc.stdout.readline()
    if not line:
        raise RuntimeError('probe died, see stderr')
    return list(map(float,line.split()))


def guard(latched, clearance):
    # Experimental simulator stop only. Never commands the actual robot.
    return latched or clearance <= .12


def trial(proc, s, seed, planner=None, prediction=False):
    p = (0.,0.,0.,0.,0.)
    samples = []
    path = LINE
    blocked = 0
    latched = False
    reason = 'timeout'
    for i in range(501):
        t = i*DT
        obs = scene(s,seed,t)
        g = gap(p,obs)
        tau = ttc(p,obs)
        cost = 0.
        yielding = False
        if prediction:
            start = perf_counter()
            yielding = wait_for_crossing(p[0],obs)
            cost = (perf_counter()-start)*1000
        if planner is not None:
            start = perf_counter()
            path = planner(p,obs,t)
            cost += (perf_counter()-start)*1000
        status,v,w,ms,rss,cpu = probe(proc,p,obs,LINE if i==0 and path is None else path or [])
        latched = guard(latched, g)
        raw_v, raw_w = v,w
        hold = path is None or yielding
        path = []
        if hold or latched:
            v = w = 0.
        samples.append([t,*p,v,w,ms,cost,rss,cpu,g if g<inf else None,
                        tau if tau<inf else None,int(status),int(hold),int(latched),raw_v,raw_w])
        if g <= 0:
            reason = 'contact'
            break
        if latched and blocked >= 40:
            reason = 'guard'
            break
        if status == 1 and not latched:
            reason = 'goal'
            break
        if abs(p[3]) < .02 and abs(p[4]) < .05:
            blocked += 1
        else:
            blocked = 0
        if blocked >= 120:
            reason = 'stopped'
            break
        p = step(p,(v,w))
    return dict(s=s,seed=seed,reason=reason,samples=samples)


def run(p, s, seed, out, exe, planner=None, prediction=False):
    folder = out / f'{p}-{s}-{seed}'
    folder.mkdir()
    cfg = {'bench':{'ros__parameters':{'controller_frequency':20.,
        'goal':{'xy_goal_tolerance':.15,'yaw_goal_tolerance':.25},
        'FollowPath':PROFILES[p]}}}
    params = out / f'{p}.yaml'
    if not params.exists():
        params.write_text(yaml.safe_dump(cfg))
    cmd = [str(exe),PROFILES[p]['plugin'],'--ros-args','--params-file',str(params),
           '--log-level','error']
    with (folder/'stderr.log').open('wb') as err, subprocess.Popen(
            cmd,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=err) as proc:
        if proc.stdout.readline().strip() != b'READY':
            raise RuntimeError(str(folder))
        row = trial(proc,s,seed,planner,prediction)
        proc.stdin.close()
        if proc.wait(timeout=8):
            raise RuntimeError(str(folder))
    row.update(profile=p,prediction=prediction,sha=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),
               config=hashlib.sha256(params.read_bytes()).hexdigest())
    with gzip.open(folder/'trace.json.gz','wt') as f:
        json.dump(row,f,allow_nan=False)
    print(p,s,seed,row['reason'],row['samples'][-1][0],flush=True)


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('out',type=Path)
    ap.add_argument('--exe',type=Path,default=Path('/tmp/r3-build/probe'))
    ap.add_argument('--seeds',nargs='+',type=int,default=list(range(301,311)))
    ap.add_argument('--profiles',nargs='+',default=list(PROFILES))
    ap.add_argument('--predict',action='store_true')
    ap.add_argument('--scenes',nargs='+',type=int,default=list(range(1,8)))
    args = ap.parse_args()
    if os.getenv('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST' or int(os.getenv('ROS_DOMAIN_ID','0')) in (0,3):
        ap.error('isolated test domain required')
    args.out.mkdir()
    for seed in args.seeds:
        for scene_id in args.scenes:
            for i in range(len(args.profiles)):
                name = args.profiles[(seed+scene_id+i)%len(args.profiles)]
                run(name, scene_id, seed, args.out,args.exe,prediction=args.predict)
