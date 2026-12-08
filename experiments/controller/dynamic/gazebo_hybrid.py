"""SIM: known static luggage pose only. No odometry feedback into the generator."""
import argparse
from pathlib import Path

from gazebo import simulate, scene
from hybrid import reference


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('out',type=Path)
    ap.add_argument('--seed',type=int,required=True)
    args = ap.parse_args()
    route = reference(scene(2,args.seed,0))
    if route is None:
        raise RuntimeError('Blocked: no reference to send')
    simulate('RPP',2,args.seed,args.out,route)
