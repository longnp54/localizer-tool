"""Check a map BEFORE using it: file format, walls, and whether global localization works in it.

  ros2 run tb4_localizer check_map ~/maps/my_room.yaml

Puts a virtual lidar at random free places of the map, ray-casts a noisy scan there and runs the same
branch-and-bound search as the localizer. No robot and no running ROS graph needed.
`refused` = the search found a second place that looks the same (the localizer would wait or ask for an
initial pose); `WRONG` = accepted at a wrong place. The scan is cast from the map itself, so this is the
best case: a real room with people and moved furniture can only be harder.
"""
import argparse
import math

import numpy as np

from tb4_localizer.global_match import GlobalMatcher
from tb4_localizer.map_match import read_map


def cast(cells, res, ox, oy, pose, n=360, r_max=12.0, noise=0.0, rng=None):
    """Ranges of a lidar at `pose`, marching all beams together in 1/4-cell steps; inf = no wall hit."""
    ang = -math.pi + 2 * math.pi * np.arange(n) / n
    d = np.arange(res, r_max, res / 4)[None, :]
    j = np.floor((pose[0] + np.cos(pose[2] + ang)[:, None] * d - ox) / res).astype(int)
    i = np.floor((pose[1] + np.sin(pose[2] + ang)[:, None] * d - oy) / res).astype(int)
    on = (i >= 0) & (i < cells.shape[0]) & (j >= 0) & (j < cells.shape[1])
    hit = on & (cells[np.where(on, i, 0), np.where(on, j, 0)] >= 65)
    r = np.where(hit.any(1), d[0, hit.argmax(1)], np.inf)
    if noise:
        r = r + rng.normal(0.0, noise, n)
    return r, -math.pi, 2 * math.pi / n


def main(args=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('map_yaml')
    ap.add_argument('--samples', type=int, default=30, help='random places to test (default 30)')
    ap.add_argument('--noise', type=float, default=0.02, help='range noise, m (default 0.02)')
    ap.add_argument('--min-share', type=float, default=0.7, help='as global.min_share')
    ap.add_argument('--rival', type=float, default=0.8, help='as global.rival')
    ap.add_argument('--seed', type=int, default=0)
    a = ap.parse_args(args)

    cells, res, ox, oy = read_map(a.map_yaml)
    h, w = cells.shape
    free = int((cells == 0).sum())
    gm = GlobalMatcher(cells, res, ox, oy)
    walls = int((gm.field.dist == 0).sum())
    print(f'{a.map_yaml}: {w} x {h} cells of {res} m = {w * res:.1f} x {h * res:.1f} m, '
          f'x {ox:.2f}..{ox + w * res:.2f}, y {oy:.2f}..{oy + h * res:.2f}')
    print(f'free {free * res * res:.1f} m^2, wall cells {walls}, unknown {np.mean(cells < 0) * 100:.0f} %')
    spots = np.argwhere(gm.free & (gm.field.dist > 0.25))       # room for the robot body
    if not walls or not len(spots):
        print('NOT USABLE: no walls or no free space (wrong thresholds, or an unfinished map?)')
        return 1

    rng = np.random.default_rng(a.seed)
    good, refused, wrong, errs, secs = 0, 0, 0, [], []
    for i, j in spots[rng.integers(len(spots), size=a.samples)]:
        truth = (ox + (j + rng.random()) * res, oy + (i + rng.random()) * res, rng.uniform(-math.pi, math.pi))
        scan = cast(cells, res, ox, oy, truth, noise=a.noise, rng=rng)
        g = gm.localize(*scan, (0.0, 0.0, 0.0), rival=a.rival)
        secs.append(g['seconds'])
        where = f'({truth[0]:.2f}, {truth[1]:.2f}, {math.degrees(truth[2]):.0f} deg)'
        p = g['pose']
        if p is None or g['share'] < a.min_share or np.isfinite(g['score2']):
            refused += 1
            why = 'too few points' if p is None else f'on-wall {g["share"] * 100:.0f} %' \
                if not np.isfinite(g['score2']) else \
                f'looks like ({g["pose2"][0]:.2f}, {g["pose2"][1]:.2f}, {math.degrees(g["pose2"][2]):.0f} deg)'
            print(f'  refused at {where}: {why}')
            continue
        e = math.hypot(p[0] - truth[0], p[1] - truth[1])
        et = abs(math.degrees(math.atan2(math.sin(p[2] - truth[2]), math.cos(p[2] - truth[2]))))
        if e > 0.2 or et > 5.0:
            wrong += 1
            print(f'  WRONG at {where}: answered ({p[0]:.2f}, {p[1]:.2f}, {math.degrees(p[2]):.0f} deg)')
        else:
            good += 1
            errs.append(e)
    print(f'global search from {a.samples} places: {good} correct, {refused} refused, {wrong} WRONG; '
          f'{np.median(secs):.2f} s each on this computer')
    if errs:
        print(f'error of the correct ones: median {np.median(errs) * 100:.1f} cm, max {max(errs) * 100:.1f} cm')
    if wrong:
        print('Do not trust the automatic start in this map: give an initial_pose.')
    elif refused > a.samples // 4:
        print('Many places look alike: expect to need an initial_pose, or drive a little until it is accepted.')
    else:
        print('OK for the automatic start.')
    return 1 if wrong else 0


if __name__ == '__main__':
    raise SystemExit(main())
