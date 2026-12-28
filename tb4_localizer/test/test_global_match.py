"""Branch-and-bound global matching: exact optimum (vs brute force) and recovery of a known pose."""
import math

import numpy as np

from tb4_localizer.global_match import GlobalMatcher

RES = 0.05


def room():
    """6 x 3.5 m room with an L-shaped notch and a pillar (no symmetry), walls 1 cell thick."""
    h, w = 80, 130
    c = np.full((h, w), -1, np.int16)
    c[5:75, 5:125] = 0
    c[5:75, 5] = c[5:75, 124] = 100
    c[5, 5:125] = c[74, 5:125] = 100
    c[50:75, 95:125] = -1
    c[50, 95:125] = 100
    c[50:75, 95] = 100
    c[20:26, 40:46] = 100                       # pillar
    return c


def cast(cells, pose, n=360, r_max=8.0):
    """Ray-cast ranges of a laser at `pose` (map frame, origin 0,0) by marching 1 cm steps."""
    x0, y0, t0 = pose
    ang = -math.pi + 2 * math.pi * np.arange(n) / n
    out = np.full(n, np.inf)
    for k, a in enumerate(ang):
        for d in np.arange(0.05, r_max, 0.01):
            i = int((y0 + d * math.sin(t0 + a)) / RES)
            j = int((x0 + d * math.cos(t0 + a)) / RES)
            if not (0 <= i < cells.shape[0] and 0 <= j < cells.shape[1]):
                break
            if cells[i, j] == 100:
                out[k] = d
                break
    return out, -math.pi, 2 * math.pi / n


def test_branch_and_bound_is_exact():
    cells = room()
    gm = GlobalMatcher(cells, RES, 0.0, 0.0, depth=4)
    r, a0, da = cast(cells, (2.0, 1.5, 0.7))
    bx, by = gm.scan_base_points(r, a0, da, (0.0, 0.0, 0.0), max_points=60)
    th, di, dj = gm.rotations(bx, by)
    th, di, dj = th[::8], di[::8], dj[::8]                  # fewer rotations: brute force stays quick
    best, node = gm.search(th, di, dj)
    grid = gm.levels[0]
    brute = -np.inf
    for k in range(len(th)):
        sc = grid[np.arange(gm.h)[:, None, None] + di[k], np.arange(gm.w)[None, :, None] + dj[k]].mean(2)
        sc = np.where(gm.free, sc, -np.inf)
        brute = max(brute, float(sc.max()))
    assert abs(best - brute) < 1e-6


def test_recovers_pose_without_guess():
    cells = room()
    gm = GlobalMatcher(cells, RES, 0.0, 0.0)
    for truth in [(2.0, 1.5, 0.7), (4.3, 1.1, -2.4), (1.2, 2.9, 3.0)]:
        r, a0, da = cast(cells, truth)
        g = gm.localize(r, a0, da, (0.0, 0.0, 0.0))
        p = g['pose']
        assert math.hypot(p[0] - truth[0], p[1] - truth[1]) < 0.03
        assert abs(math.atan2(math.sin(p[2] - truth[2]), math.cos(p[2] - truth[2]))) < math.radians(1)
        assert g['share'] > 0.9 and not np.isfinite(g['score2'])     # unambiguous room


def test_symmetric_room_is_flagged():
    c = np.full((60, 100), -1, np.int16)
    c[5:55, 5:95] = 0
    c[5:55, 5] = c[5:55, 94] = c[5, 5:95] = c[54, 5:95] = 100     # plain rectangle: 180 deg symmetric
    gm = GlobalMatcher(c, RES, 0.0, 0.0)
    r, a0, da = cast(c, (1.5, 1.2, 0.3))
    g = gm.localize(r, a0, da, (0.0, 0.0, 0.0))
    assert np.isfinite(g['score2'])                              # twin pose found -> refused by the node
