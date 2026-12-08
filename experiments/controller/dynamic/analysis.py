"""Summaries use model time except for CPU and measured plugin/adapter latency."""
import argparse
import csv
import gzip
import json
from pathlib import Path
from collections import Counter

import numpy as np
from scipy.signal import savgol_filter
from study import DT


def jerk(u, window=7):
    return savgol_filter(u,window,3,deriv=2,delta=DT)


def rms(u):
    return float(np.sqrt(np.mean(u*u)))


def events(mask):
    return int(np.sum(np.diff(np.r_[0,mask])>0))


def summarize(r):
    a = np.asarray(r['samples'],float)
    t,x,y,yaw,v,w,cv,cw,ms,extra,rss,cpu,g,tau,status,hold,latch,rawv,raww = a.T
    if not np.allclose(np.diff(t),DT) or not np.isfinite(a[:,:12]).all():
        raise ValueError('Invalid time series')
    length = np.hypot(np.diff(x),np.diff(y)).sum()
    s = r['s']
    reason = r['reason']
    near = g<.15
    latency = (ms+extra)[status!=1]
    still = (np.abs(v)<.02)&(np.abs(w)<.05)
    turns = np.sign(w[np.abs(w)>.1])
    m = dict(profile=r['profile'],scene=s,seed=r['seed'],sha=r['sha'],reason=reason,
             goal=int(reason=='goal'),contact=int(reason=='contact'),guard=int(latch.any()),
             gap=np.nanmin(g) if s!=1 else '',near_count=events(near),near_s=DT*sum(near[:-1]),
             ttc=np.nanmin(tau) if np.isfinite(tau).any() else '',
             blocked_stop=int(s==7 and reason=='stopped' and x[-1]<2 and g[-1]>.12),
             seconds=t[-1],metres=length,speed=length/t[-1],rmse=rms(y),
             stop_s=DT*sum(still[:-1]),holds=events(hold>0),invalid_ticks=sum(status<0),
             turns=int(np.count_nonzero(np.diff(turns))),avg_ms=latency.mean(),
             p95_ms=np.percentile(latency,95),p99_ms=np.percentile(latency,99),
             max_ms=latency.max(),over50=int(sum(latency>50)),calls=len(latency),
             peak_mib=rss.max()/1024,cpu_s=cpu[-1]-cpu[0])
    for key,u in [('model_v',v),('model_w',w),('cmd_v',cv),('cmd_w',cw)]:
        acc = np.diff(u)/DT
        m[key+'_acc_peak'] = abs(acc).max()
        m[key+'_sharp'] = events(abs(acc)>(2 if key.endswith('v') else 2.5))
        for window in (5,7,9):
            m[key+'_jerk'+str(window)] = rms(jerk(u,window))
    return m


def records(root):
    if (root/"traces.jsonl.gz").exists():
        with gzip.open(root/"traces.jsonl.gz","rt") as src:
            for line in src:
                yield json.loads(line)
        return
    for f in sorted(root.glob('*/*json.gz')):
        with gzip.open(f) as src:
            yield json.load(src)


def main(root, profiles, scenes):
    runs = list(records(root))
    rows = [summarize(r) for r in runs]
    wanted = {(p,s,k) for p in profiles for s in scenes for k in range(301,311)}
    keys = {(r['profile'],r['scene'],r['seed']) for r in rows}
    if keys!=wanted or len(keys)!=len(rows) or len({r['sha'] for r in rows})!=1:
        raise ValueError('incomplete, duplicate, or mixed revision')
    with (root/'summary.csv').open('w') as f:
        out = csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator='\n')
        out.writeheader()
        out.writerows(rows)
    for p in profiles:
        part = [r for r in rows if r['profile']==p]
        print(p,Counter(r['reason'] for r in part))
        for s in scenes:
            rs = [r for r in part if r['scene']==s]
            print(s,*[sum(bool(r[k]) for r in rs) for k in
                    ('goal','contact','guard','near_count','blocked_stop')],
                  round(np.mean([r['seconds'] for r in rs]),2))
        ms = [v[8]+v[9] for r in runs if r['profile']==p for v in r['samples'] if v[14]!=1]
        print('ms mean,p95,p99,max,misses',round(np.mean(ms),3),
              np.round(np.percentile(ms,[95,99,100]),3),sum(m>50 for m in ms))


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('root',type=Path)
    ap.add_argument('profiles',nargs='+')
    ap.add_argument('--scenes',nargs='+',type=int,default=list(range(1,8)))
    args = ap.parse_args()
    main(args.root, args.profiles, args.scenes)
