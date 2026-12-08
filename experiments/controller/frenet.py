"""Offline airport what-if only. No ROS client or velocity output."""
import csv
from functools import lru_cache
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

HERE = Path(__file__).resolve().parent
PATH = np.array(json.loads((HERE / 'paths.json').read_text())['straight'])
X = PATH[0, 0]
assert np.allclose(PATH[:, 1], 0) and np.isclose(PATH[-1, 0] - X, 4)
SCENES = ('clear', 'bag', 'crossing', 'blocked')
RADIUS = .22


@lru_cache
def boxes():
    world = ET.parse(HERE.parent / 'airport_sim/assets/airport.sdf.xacro')
    result = []
    for model in world.findall('world/model'):
        if model.get('name') == 'floor':
            continue
        x, y, _, _, _, yaw = map(float, model.findtext('pose').split())
        w, h, _ = map(float, model.findtext('link/collision/geometry/box/size').split())
        c, s = np.cos(yaw), np.sin(yaw)
        result.append(([x, y], [[c, -s], [s, c]], np.array([w, h])/2))
    return result


def map_gap(xy):
    xy = np.asarray(xy)
    return np.minimum.reduce([
        np.linalg.norm(np.maximum(np.abs((xy - centre) @ rot) - half, 0), axis=1)
        for centre, rot, half in boxes()
    ]) - RADIUS


def smooth(u):
    return u**3 * (10 - 15*u + 6*u*u)


def trajectory(duration, offset):
    t = np.linspace(0, duration, 20*duration+1)
    u = t/duration
    s = 4*smooth(u)
    v = 120*u**2*(1-u)**2/duration
    # Two low-speed quintics in longitudinal distance, joined at s=2.
    z = np.minimum(s, 4-s)/2
    slope = offset*15*z**2*(1-z)**2*np.sign(2-s)
    second = offset*15*z*(1-z)*(1-2*z)
    return (t, np.column_stack((X+s, offset*smooth(z))),
            v*np.hypot(1, slope), v*second/(1+slope**2))


def evaluate(scene, duration, offset, *, lag=0):
    t, xy, speed, omega = trajectory(duration, offset)
    # Allow for up to half a sample interval of relative motion.
    wall = map_gap(xy).min()
    gap = margin = None
    if scene in ('bag', 'crossing', 'blocked'):
        moving = scene == 'crossing'
        ys = np.arange(-2, 2.01, .5) if scene == 'blocked' else [0]
        gap = min(np.hypot(xy[:, 0] - (X+2),
                           xy[:, 1] - (.25*(t-7.5-lag) if moving else y)).min()
                  for y in ys) - RADIUS - (.30 if moving else .20)
        margin = .28 if moving else .18
    if speed.max() > .500001 or abs(omega).max() > 1.9:
        reason = 'motion'
    elif wall < .10 + .025*.5:
        reason = 'map'
    elif gap is not None and gap < margin + .025*.75:
        reason = 'obstacle'
    else:
        reason = 'ok' if scene in SCENES else 'unknown'
    # Integral of squared third derivatives, 720 * displacement^2 / span^5.
    score = duration + 8*offset**2 + .01*(45*offset**2 + 720*16/duration**5)
    return dict(scene=scene, duration=duration, offset=offset, speed=speed.max(),
                yaw_rate=abs(omega).max(), wall=wall, gap=gap, score=score, reason=reason)


def candidates(scene):
    return [evaluate(scene, t, d) for t in range(13, 28, 2)
            for d in (0, .4, -.4, .8, -.8, 1.2, -1.2)]


def best(rows):
    return min((r for r in rows if r['reason'] == 'ok'), key=lambda r: r['score'], default=None)


def select(scene):
    return best(candidates(scene)) if scene in SCENES else None


if __name__ == '__main__':
    import sys
    writer = csv.DictWriter(sys.stdout, lineterminator='\n', fieldnames=[*evaluate('clear', 15, 0), 'chosen'])
    writer.writeheader()
    for scene in SCENES:
        rows = candidates(scene)
        choice = best(rows)
        for row in rows:
            writer.writerow(dict(row, chosen=row is choice))
