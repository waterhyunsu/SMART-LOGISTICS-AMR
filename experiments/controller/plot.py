"""Recreate the two report figures from the measurements and offline candidates."""
import argparse

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

from frenet import SCENES, X, select, trajectory
from report import PATHS, PROFILES, errors, load, Path

COLORS = dict(DWB='#b75014', RPP='#02786a', MPPI='#305ebd')


def tracking(root):
    fig, axes = plt.subplots(2, 2, figsize=(11, 6.5), layout='constrained')
    for col, name in enumerate(('HOME', 'bend')):
        ax, err = axes[:, col]
        path = np.array(PATHS[name])[:, :2]
        ax.plot(*path.T, '--', color='#202932', lw=2, label='Reference')
        for p in PROFILES:
            for i in range(1, 6):
                for leg in load(root, p+str(i)):
                    if leg['name'] != name:
                        continue
                    a = np.array(leg['samples'])
                    xy = a[:, 1:3]
                    ax.plot(*xy.T, color=COLORS[p], alpha=.75, label=p if i == 1 else None)
                    err.plot((a[:, 0]-a[0, 0])*1e-9, errors(xy, path)*100,
                             color=COLORS[p], alpha=.75, lw=1.2)
        ax.set_title('G8 to HOME' if not col else 'Continuous turns', loc='left', weight='bold')
        ax.set_aspect('equal', adjustable='datalim')
        ax.set(xlabel='World x (m)', ylabel='World y (m)')
        err.set(xlabel='Simulation time (s)', ylabel='Tracking error (cm)', ylim=(0, None))
        for plot in (ax, err):
            plot.grid(color='#dbe4eb')
            plot.set_axisbelow(True)
    fig.legend(*axes[0, 0].get_legend_handles_labels(), loc='upper center', bbox_to_anchor=(.5, 1.07), ncols=4)
    fig.savefig(root/'tracking.png', dpi=150, bbox_inches='tight')
    plt.close(fig)


def offline(root):
    fig, axes = plt.subplots(2, 2, figsize=(10, 5.6), layout='constrained', sharex=True, sharey=True)
    for ax, scene in zip(axes.flat, SCENES):
        choice = select(scene)
        ax.axhline(0, ls='--', color='#8093aa')
        if scene == 'crossing':
            ax.plot([2, 2], [-1.8, 1.8], ':', color='#b75014')
            ax.annotate('', (2, 1.65), (2, 1.1), arrowprops=dict(arrowstyle='->', color='#b75014'))
        if choice:
            t, xy, _, _ = trajectory(choice['duration'], choice['offset'])
            ax.plot(xy[:, 0]-X, xy[:, 1], color='#02786a', lw=2.5)
            ax.scatter(xy[::40, 0]-X, xy[::40, 1], color='#02786a', s=20)
            verdict = f"{choice['duration']} s, d = {choice['offset']:+.1f} m"
        else:
            verdict = 'HOLD'
        if scene != 'clear':
            ys = np.arange(-2, 2.01, .5) if scene == 'blocked' else [0]
            for y in ys:
                ax.add_patch(plt.Circle((2, y), .30 if scene == 'crossing' else .20,
                                        color='#bb4b20', alpha=.75))
        ax.set_title(f'{scene.title()}   /   {verdict}', loc='left', weight='bold')
        ax.set(xlim=(-.15, 4.15), ylim=(-1.7, 1.7), aspect='equal')
    fig.supxlabel('Progress s (m)   |   Green dots every 2 s, pedestrian shown at t = 7.5 s')
    fig.supylabel('Lateral offset d (m)')
    fig.savefig(root/'offline.png', dpi=150)
    plt.close(fig)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    args = parser.parse_args()
    offline(args.root)
    tracking(args.root)
