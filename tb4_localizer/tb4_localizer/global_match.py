"""Global localization from ONE scan, no initial guess: branch-and-bound scan matching.
Theory: docs/01_theory.md §6.

Method = Hess, Kohler, Rapp, Andor, "Real-Time Loop Closure in 2D LIDAR SLAM", ICRA 2016, §V
(Cartographer's fast correlative scan matcher; Olson, ICRA 2009, correlative scan matching), numpy only:

  score(x, y, th) = mean_k S(T(x,y,th) p_k),  S = exp(-d^2 / 2 sigma^2), d = wall distance (map_match)
  * translations on the map grid (cell size r), rotations with step dth = acos(1 - r^2 / (2 d_max^2))
    (Hess eq. 7: the farthest scan point then moves at most about one cell per step);
  * precomputed grids M_h(i, j) = max of S over the 2^h x 2^h block starting at (i, j) (Hess eq. 14);
    a tree node (th, i, j, h) covers that block of translations and its bound
    mean_k M_h(cell of p_k) >= the score of every pose it covers (max of a sum <= sum of the maxes);
  * a node is dropped when its bound <= the best leaf score found so far (Hess Algorithm 3). Hence the
    returned pose has the HIGHEST score over the whole discretized search space (exact, not sampled).
    Here the tree is walked level by level with numpy (vectorized), with greedy dives for early leaves;
    the pruning rule and therefore the optimality are the same as the depth-first version in the paper.

Ambiguity (e.g. a nearly symmetric room): a second search excludes every leaf near the best
one and starts with the bound `floor` = rival * best instead of -inf, so it prunes hard. If it returns
nothing, it is PROVEN that no pose farther than (sep_xy OR sep_th) from the answer scores >= rival * best;
otherwise it returns the best such rival. Leaves must lie in known free space clear of walls (the robot stands on the
floor). The best leaf is then refined by map_match.match (ICP), which also gives c, eps and the share of
scan points on walls.
"""
import math
import time

import numpy as np

from tb4_localizer.map_match import WallField, match


class GlobalMatcher:
    def __init__(self, cells, res, ox, oy, field=None, sigma=0.05, depth=6, r_max=8.0, min_clear=0.12):
        self.field = field if field is not None else WallField(cells, res, ox, oy)
        self.res, self.ox, self.oy = res, ox, oy
        self.r_max, self.depth = r_max, depth
        s0 = np.exp(-0.5 * (self.field.dist / sigma) ** 2).astype(np.float32)
        self.h, self.w = s0.shape
        # zero padding: scan points up to r_max off the map on every side, plus one top block
        self.pad = int(math.ceil(r_max / res)) + 2
        big = 2 ** depth
        lv = np.zeros((self.h + 2 * self.pad + big, self.w + 2 * self.pad + big), np.float32)
        lv[self.pad:self.pad + self.h, self.pad:self.pad + self.w] = s0
        self.levels = [lv]
        for k in range(1, depth + 1):                       # M_k = max over 2^k x 2^k blocks
            s, prev = 2 ** (k - 1), self.levels[-1]
            m = prev.copy()
            m[:-s, :] = np.maximum(m[:-s, :], prev[s:, :])
            m2 = m.copy()
            m2[:, :-s] = np.maximum(m2[:, :-s], m[:, s:])
            self.levels.append(m2)
        self.free = (np.asarray(cells) == 0) & (self.field.dist > min_clear)

    # ------------------------------------------------------------------ scan
    def scan_base_points(self, ranges, angle_min, angle_inc, laser_offset, r_min=0.3, voxel=0.10,
                         max_points=200):
        """Beam end points in the BASE frame, voxel-filtered (Hess §IV), at most max_points."""
        r = np.asarray(ranges, float)
        a = angle_min + angle_inc * np.arange(len(r))
        ok = np.isfinite(r) & (r > r_min) & (r < self.r_max)
        r, a = r[ok], a[ok]
        lx, ly, lt = laser_offset
        bx, by = lx + r * np.cos(lt + a), ly + r * np.sin(lt + a)
        _, first = np.unique(np.stack([np.floor(bx / voxel), np.floor(by / voxel)], 1), axis=0,
                             return_index=True)
        first = np.sort(first)
        if len(first) > max_points:
            first = first[np.linspace(0, len(first) - 1, max_points).astype(int)]
        return bx[first], by[first]

    def rotations(self, bx, by):
        d = max(float(np.max(np.hypot(bx, by))), 4 * self.res)
        dth = math.acos(1.0 - self.res ** 2 / (2.0 * d * d))
        n = int(math.ceil(2 * math.pi / dth))
        th = 2 * math.pi * np.arange(n) / n
        c, s = np.cos(th)[:, None], np.sin(th)[:, None]
        di = np.rint((s * bx + c * by) / self.res).astype(np.int32) + self.pad     # rows = y
        dj = np.rint((c * bx - s * by) / self.res).astype(np.int32) + self.pad     # cols = x
        return th, di, dj

    # ------------------------------------------------------------------ search
    def _bound(self, lvl, k, i, j, di, dj, chunk=20000):
        grid = self.levels[lvl]
        out = np.empty(len(k), np.float32)
        for a in range(0, len(k), chunk):
            kk = k[a:a + chunk]
            out[a:a + chunk] = grid[i[a:a + chunk, None] + di[kk], j[a:a + chunk, None] + dj[kk]].mean(1)
        return out

    def _children(self, lvl, k, i, j):
        s = 2 ** (lvl - 1)
        k4 = np.repeat(k, 4)
        i4 = np.repeat(i, 4) + np.tile([0, 0, s, s], len(i))
        j4 = np.repeat(j, 4) + np.tile([0, s, 0, s], len(j))
        ok = (i4 < self.h) & (j4 < self.w)
        return k4[ok], i4[ok], j4[ok]

    def _leaf_ok(self, k, i, j, th, exclude):
        ok = self.free[i, j]
        if exclude is not None:
            ex, ey, et, sxy, sth = exclude
            x, y = self.ox + (j + 0.5) * self.res, self.oy + (i + 0.5) * self.res
            dth = np.abs(np.angle(np.exp(1j * (th[k] - et))))
            ok &= (np.hypot(x - ex, y - ey) > sxy) | (dth > sth)
        return ok

    def search(self, th, di, dj, exclude=None, dives=4, floor=-np.inf):
        """Exact best (score, k, i, j) over all rotations k and cells (i, j) scoring above `floor`;
        (-inf, None) if none does."""
        D = self.depth
        top = np.arange(0, self.h, 2 ** D), np.arange(0, self.w, 2 ** D)
        I, J = np.meshgrid(*top, indexing='ij')
        n = len(th)
        k = np.repeat(np.arange(n), I.size)
        i, j = np.tile(I.ravel(), n), np.tile(J.ravel(), n)
        best, best_node, nodes = floor, None, 0
        for lvl in range(D, -1, -1):
            b = self._bound(lvl, k, i, j, di, dj)
            nodes += len(k)
            if lvl == 0:
                b = np.where(self._leaf_ok(k, i, j, th, exclude), b, -np.inf)
                if len(b) and b.max() > best:
                    q = int(np.argmax(b))
                    best, best_node = float(b[q]), (int(k[q]), int(i[q]), int(j[q]))
                break
            keep = b > best
            k, i, j, b = k[keep], i[keep], j[keep], b[keep]
            for q in np.argsort(-b)[:dives]:                 # greedy dives: early leaves, tighter pruning
                sc, node = self._dive(lvl, k[q], i[q], j[q], th, di, dj, exclude)
                if sc > best:
                    best, best_node = sc, node
            keep = b > best
            k, i, j = self._children(lvl, k[keep], i[keep], j[keep])
            if not len(k):
                break
        self.nodes = nodes
        return (best, best_node) if best_node is not None else (-np.inf, None)

    def _dive(self, lvl, k, i, j, th, di, dj, exclude):
        k, i, j = np.array([k]), np.array([i]), np.array([j])
        while lvl > 0:
            k, i, j = self._children(lvl, k, i, j)
            lvl -= 1
            b = self._bound(lvl, k, i, j, di, dj)
            if lvl == 0:
                b = np.where(self._leaf_ok(k, i, j, th, exclude), b, -np.inf)
            q = int(np.argmax(b))
            if not np.isfinite(b[q]):
                return -np.inf, None
            k, i, j = k[q:q + 1], i[q:q + 1], j[q:q + 1]
        return float(b[q]), (int(k[0]), int(i[0]), int(j[0]))

    def node_pose(self, th, node):
        k, i, j = node
        return np.array([self.ox + (j + 0.5) * self.res, self.oy + (i + 0.5) * self.res,
                         math.atan2(math.sin(th[k]), math.cos(th[k]))])

    # ------------------------------------------------------------------ public
    def localize(self, ranges, angle_min, angle_inc, laser_offset, sep_xy=0.5, sep_th=math.radians(30),
                 rival=0.8):
        """Best pose of the BASE in the map from one scan, plus the runner-up for the ambiguity test.

        Returns a dict: pose (ICP-refined, or None), c, eps, share (of the refined pose), score (B&B),
        pose2 / score2 / share2 (best pose farther than sep_xy OR sep_th scoring >= rival * score; None /
        -inf if there is none: then the answer is unambiguous), seconds, rotations, nodes.
        """
        t0 = time.time()
        bx, by = self.scan_base_points(ranges, angle_min, angle_inc, laser_offset)
        out = dict(pose=None, c=0.0, eps=float('nan'), share=0.0, score=-np.inf, pose2=None,
                   score2=-np.inf, share2=0.0, seconds=0.0, rotations=0, nodes=0)
        if len(bx) < 30:
            return out
        th, di, dj = self.rotations(bx, by)
        s1, n1 = self.search(th, di, dj)
        nodes = self.nodes
        if n1 is None:
            return out
        p1 = self.node_pose(th, n1)
        s2, n2 = self.search(th, di, dj, exclude=(p1[0], p1[1], p1[2], sep_xy, sep_th), floor=rival * s1)
        nodes += self.nodes
        out.update(score=s1, score2=s2, rotations=len(th), nodes=nodes)
        for key, node in (('', n1), ('2', n2)):
            if node is None:
                continue
            guess = self.node_pose(th, node)
            p, c, eps, share = match(self.field, ranges, angle_min, angle_inc, laser_offset, guess,
                                     r_max=min(12.0, self.r_max + 4.0))
            if key == '':
                out.update(pose=p if p is not None else guess, c=c, eps=eps, share=share)
            else:
                out.update(pose2=p if p is not None else guess, share2=share)
        out['seconds'] = time.time() - t0
        return out
