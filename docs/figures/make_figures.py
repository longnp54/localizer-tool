"""Draw the figures of docs/01_theory.md from the real code on a synthetic room (needs matplotlib).

  cd localizer-tool && PYTHONPATH=tb4_localizer:tb4_localizer/test python3 docs/figures/make_figures.py
"""
import math
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap
import numpy as np

from test_global_match import room
from tb4_localizer.anchor_ekf import AnchorEKF, compose
from tb4_localizer.check_map import cast
from tb4_localizer.global_match import GlobalMatcher
from tb4_localizer.map_match import WallField, match

HERE = os.path.dirname(os.path.abspath(__file__))
SURFACE, INK, MUTED, GRID = '#ffffff', '#191919', '#666666', '#e7e7e7'
S1, S2 = '#257de0', '#f47230'
SEQ = LinearSegmentedColormap.from_list('seq', ['#f3f7fd', '#86b6ef', '#2a78d6', '#0d366b'])
plt.rcParams.update({'figure.facecolor': SURFACE, 'axes.facecolor': SURFACE, 'text.color': INK,
                     'axes.labelcolor': MUTED, 'xtick.color': MUTED, 'ytick.color': MUTED,
                     'axes.edgecolor': GRID, 'font.size': 10, 'axes.titlesize': 11,
                     'axes.titlelocation': 'left', 'savefig.dpi': 150})
RES = 0.05
CELLS = room()
FIELD = WallField(CELLS, RES, 0.0, 0.0)
EXTENT = [0, CELLS.shape[1] * RES, 0, CELLS.shape[0] * RES]
RNG = np.random.default_rng(3)
TRUTH = (2.0, 1.5, 0.7)
SCAN = cast(CELLS, RES, 0.0, 0.0, TRUTH, noise=0.01, rng=RNG)


def points(pose):
    r, a0, da = SCAN
    a = pose[2] + a0 + da * np.arange(len(r))
    return pose[0] + r * np.cos(a), pose[1] + r * np.sin(a)


def walls(ax, color='#a5a49c'):
    i, j = np.nonzero(CELLS == 100)
    ax.scatter((j + 0.5) * RES, (i + 0.5) * RES, s=5, marker='s', color=color, linewidths=0)
    ax.set(aspect='equal', xlabel='x (m)', ylabel='y (m)', xlim=EXTENT[:2], ylim=EXTENT[2:])
    ax.spines[['top', 'right']].set_visible(False)


def fig_icp():
    guess = (2.18, 1.38, 0.7 + math.radians(6))
    p, c, eps, _ = match(FIELD, *SCAN, (0, 0, 0), guess, step=1)
    fig, axes = plt.subplots(1, 2, figsize=(10, 3.7), layout='constrained')
    for ax, q, t in ((axes[0], guess, 'Before: scan drawn at the predicted pose'),
                     (axes[1], p, 'After ICP')):
        walls(ax)
        ax.scatter(*points(q), s=7, color=S1, linewidths=0)
        ax.plot(q[0], q[1], 'o', ms=9, color=INK)
        ax.annotate('', (q[0] + 0.5 * math.cos(q[2]), q[1] + 0.5 * math.sin(q[2])), q[:2],
                    arrowprops=dict(arrowstyle='-|>', color=INK, lw=2))
        d = math.hypot(q[0] - TRUTH[0], q[1] - TRUTH[1]) * 100
        ax.set_title(f'{t}\nerror {d:.1f} cm, {abs(math.degrees(q[2] - TRUTH[2])):.1f} deg')
    fig.supxlabel('gray: map walls, blue: lidar points, black: robot (synthetic room)', fontsize=9, color=MUTED)
    fig.savefig(os.path.join(HERE, 'icp.png'))


def fig_global():
    gm = GlobalMatcher(CELLS, RES, 0.0, 0.0)
    bx, by = gm.scan_base_points(*SCAN, (0, 0, 0), max_points=100)
    th, di, dj = gm.rotations(bx, by)
    best = np.zeros((gm.h, gm.w), np.float32)
    ii, jj = np.arange(gm.h)[:, None, None], np.arange(gm.w)[None, :, None]
    for k in range(0, len(th), 2):                       # brute force, only to draw the score surface
        best = np.maximum(best, gm.levels[0][ii + di[k], jj + dj[k]].mean(2))
    best = np.where(gm.free, best, np.nan)
    fig, ax = plt.subplots(figsize=(7.6, 4), layout='constrained')
    im = ax.imshow(best, origin='lower', extent=EXTENT, cmap=SEQ, vmin=0, vmax=1)
    walls(ax, MUTED)
    ax.plot(*TRUTH[:2], 'o', ms=16, mfc='none', mec=INK, mew=2)
    ax.annotate('true position', TRUTH[:2], (14, 10), textcoords='offset points', color=INK)
    ax.set_title('Best score over all headings, for one scan (synthetic room)')
    fig.colorbar(im, label='score', shrink=0.85).outline.set_visible(False)
    fig.savefig(os.path.join(HERE, 'global_score.png'))


def fig_ekf():
    """9 m straight drive, odometry 3 % long and turning 2 deg/min, 3 cm noisy fixes, 0.3 s late."""
    ekf, a = AnchorEKF(), np.array([0.4, -0.4, 0.0])
    p, o, late, rows = a.copy(), np.zeros(3), [], []
    for k in range(1800):
        t = 0.05 * k
        p = p + [0.005, 0, 0]
        o = o + [1.03 * 0.005 * math.cos(o[2]), 1.03 * 0.005 * math.sin(o[2]), math.radians(2) / 60 * 0.05]
        ekf.odom(t, o)
        if k % 3 == 0:
            late.append((t, p + RNG.normal(0, 1, 3) * [0.03, 0.03, 0.006]))
        while late and late[0][0] <= t - 0.3:
            ekf.measure(*late.pop(0))
        q = ekf.pose()
        if q is not None:
            rows.append((p[0] - a[0], *(100 * np.hypot(*(e - p)[:2]) for e in (compose(a, o), q))))
    d = np.array(rows)
    fig, ax = plt.subplots(figsize=(7.6, 3.6), layout='constrained')
    for c, col, name in ((1, S1, 'odometry only'), (2, S2, 'anchor EKF')):
        ax.plot(d[:, 0], d[:, c], color=col, lw=2, label=name)
        ax.annotate(f'{name}: {d[-1, c]:.1f} cm', (d[-1, 0], d[-1, c]), (6, 0), textcoords='offset points',
                    va='center', color=INK, annotation_clip=False)
    ax.set(xlabel='distance driven (m)', ylabel='position error (cm)', xlim=(0, 9), ylim=(0, None))
    ax.grid(axis='y', color=GRID, lw=0.8)
    ax.spines[['top', 'right']].set_visible(False)
    ax.legend(frameon=False, loc='upper left')
    ax.set_title('Simulated drive: odometry 3 % long, heading drift 2 deg/min')
    fig.savefig(os.path.join(HERE, 'ekf_drift.png'))


if __name__ == '__main__':
    fig_icp()
    fig_global()
    fig_ekf()
