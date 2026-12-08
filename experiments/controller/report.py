"""Audit and summarize all fifteen airport controller trials without ROS."""
import argparse
import csv
import gzip
from hashlib import sha256
import json
from pathlib import Path

import numpy as np
import yaml

from frenet import HERE, map_gap
from metrics import distance, errors, pauses, reverse_distance

PROFILES = yaml.safe_load((HERE/'profiles.yaml').read_text())
PATHS = json.loads((HERE/'paths.json').read_text())


def sha(path):
    return sha256(path.read_bytes()).hexdigest()


def load(root, trial):
    with gzip.open(root/trial/'trace.json.gz') as file:
        run = json.load(file)
    profile = run['profile']
    config = root/'pilot/pilot.yaml' if trial == 'pilot' else HERE/'profiles.yaml'
    path_hash = sha(HERE/'paths.json')
    if trial == 'pilot':
        # The straight leg was added after the pilot.
        subset = {k: v for k, v in PATHS.items() if k != 'straight'}
        path_hash = sha256(json.dumps(subset).encode()).hexdigest()
    if (profile != ('DWB' if trial == 'pilot' else trial[:-1])
            or run['plugin'] != PROFILES[profile]['plugin']
            or run['config'] != sha(config) or run['paths'] != path_hash):
        raise ValueError(f'{trial}: input mismatch')
    legs = run['legs']
    if not legs or [leg['name'] for leg in legs] != list(PATHS)[:len(legs)]:
        raise ValueError(f'{trial}: invalid sequence')
    if any(leg['status'] != 4 for leg in legs[:-1]) or (
            len(legs) < len(PATHS) and legs[-1]['status'] == 4):
        raise ValueError(f'{trial}: incomplete trial')
    return legs


def measure(trial, leg):
    a = np.asarray(leg['samples'])
    name = leg['name']
    t = (a[:, 0] - a[0, 0])*1e-9
    if (not np.isfinite(a).all() or np.diff(t).max() > .25 or np.diff(t).min() <= 0
            or t[-1]-t[leg['end']] < .49999):
        raise ValueError(f'{trial}/{name}: invalid samples')
    xy = a[:, 1:3]
    err = errors(xy, PATHS[name])
    gap = map_gap(xy)
    v, w = np.abs(a[:, 4:6].T)
    near = (xy[:, 0] >= 2.8) & (xy[:, 0] <= 4.2) & (name == 'S4')
    return dict(trial=trial, leg=name, status=leg['status'], code=leg['code'],
                seconds=t[leg['end']], metres=distance(xy), count=len(err),
                reverse_m=reverse_distance(xy, a[:, 3]),
                mean_error=err.mean(), max_error=err.max(), gap=gap.min(),
                end_error=np.linalg.norm(xy[-1]-PATHS[name][-1][:2]),
                pauses=pauses(t, (v < .02) & (w < .05)),
                rms_w=np.sqrt(np.mean(w*w)), peak_w=w.max(),
                near_gap=gap[near].min() if near.any() else '',
                near_min_v=v[near].min() if near.any() else '',
                near_max_v=v[near].max() if near.any() else '')


def main(root):
    rows = []
    for p in PROFILES:
        for i in range(1, 6):
            trial = p+str(i)
            rows.extend(measure(trial, leg) for leg in load(root, trial))
    with (root/'metrics.csv').open('w') as f:
        writer = csv.DictWriter(f, fieldnames=rows[0], lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)
    for p in PROFILES:
        for names in [('S4', 'G8', 'HOME'), ('bend',), ('straight',)]:
            runs = [[r for r in rows if r['trial'] == p+str(i) and r['leg'] in names]
                    for i in range(1, 6)]
            valid = [rs for rs in runs if len(rs) == len(names) and
                     all(r['status'] == 4 and not r['code'] for r in rs)]
            print(p, names[-1], len(valid), '/', sum(bool(rs) for rs in runs))
            if not valid:
                continue
            rs = sum(valid, [])
            times = [sum(r['seconds'] for r in run) for run in valid]
            print('  s ± sd, m, mean/max error, min gap, stops, worst endpoint:',
                  *(round(float(k), 4) for k in (
                    np.mean(times), np.std(times), sum(r['metres'] for r in rs)/len(valid),
                    np.average([r['mean_error'] for r in rs], weights=[r['count'] for r in rs]),
                    max(r['max_error'] for r in rs), min(r['gap'] for r in rs),
                    sum(r['pauses'] for r in rs), max(r['end_error'] for r in rs))))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    main(parser.parse_args().root)
