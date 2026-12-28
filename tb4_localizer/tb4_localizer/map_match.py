"""Map side of the localizer, numpy only (no scipy on the robot): read a map_server map, build the wall
field once (exact Euclidean distance transform, Felzenszwalb-Huttenlocher 1D passes, with the nearest
wall cell of every cell), score a scan against it and refine a pose by point-to-point ICP.

Walls = occupied cells touching free space. Theory: docs/01_theory.md §3-4.
"""
import math
import os

import numpy as np

INF = 1e20
OUTSIDE = 1.0      # m, wall distance given to scan points off the map


def read_map(yaml_path):
    """(occupancy int array [row 0 = bottom], resolution, origin x, origin y) from a map_server yaml."""
    meta = {}
    with open(yaml_path) as f:
        for line in f:
            if ':' in line:
                k, v = line.split(':', 1)
                meta[k.strip()] = v.split('#')[0].strip().strip('"\'')
    image = meta['image']
    if not os.path.isabs(image):
        image = os.path.join(os.path.dirname(yaml_path), image)
    pix = read_pgm(image)
    origin = [float(v) for v in meta['origin'].strip('[]').split(',')]
    if len(origin) > 2 and abs(origin[2]) > 1e-6:
        raise ValueError(f'{yaml_path}: a map origin with a yaw angle ({origin[2]}) is not supported')
    res = float(meta['resolution'])
    negate = int(meta.get('negate', 0))
    occ_th, free_th = float(meta.get('occupied_thresh', 0.65)), float(meta.get('free_thresh', 0.25))
    p = pix.astype(float) / 255.0
    p = p if negate else 1.0 - p                     # probability of occupied
    cells = np.full(p.shape, -1, np.int16)
    cells[p > occ_th] = 100
    cells[p < free_th] = 0
    return cells[::-1], res, origin[0], origin[1]    # image row 0 is the top


def read_pgm(path):
    with open(path, 'rb') as f:
        data = f.read()
    tokens, i = [], 0
    while len(tokens) < 4:                           # magic, width, height, maxval
        while data[i:i + 1].isspace():
            i += 1
        if data[i:i + 1] == b'#':
            while data[i:i + 1] not in (b'\n', b''):
                i += 1
            continue
        j = i
        while not data[j:j + 1].isspace():
            j += 1
        tokens.append(data[i:j])
        i = j
    if tokens[0] != b'P5':
        raise ValueError(f'{path}: only binary PGM (P5) maps are supported')
    w, h, maxval = int(tokens[1]), int(tokens[2]), int(tokens[3])
    pix = np.frombuffer(data, np.uint8 if maxval < 256 else '>u2', w * h, i + 1).reshape(h, w)
    return (pix.astype(float) * 255.0 / maxval).astype(np.uint8) if maxval != 255 else pix


def _edt_1d(f):
    """Squared 1D distance (Felzenszwalb-Huttenlocher) and, per cell, the index it is nearest to."""
    n = len(f)
    d, v, z, arg = np.empty(n), np.zeros(n, int), np.empty(n + 1), np.empty(n, int)
    k, z[0], z[1] = 0, -INF, INF
    for q in range(1, n):
        s = ((f[q] + q * q) - (f[v[k]] + v[k] * v[k])) / (2 * q - 2 * v[k])
        while s <= z[k]:
            k -= 1
            s = ((f[q] + q * q) - (f[v[k]] + v[k] * v[k])) / (2 * q - 2 * v[k])
        k += 1
        v[k], z[k], z[k + 1] = q, s, INF
    k = 0
    for q in range(n):
        while z[k + 1] < q:
            k += 1
        d[q] = (q - v[k]) ** 2 + f[v[k]]
        arg[q] = v[k]
    return d, arg


def edt(target, return_nearest=False):
    """Euclidean distance (cells) of every cell to the nearest True cell of `target`;
    with return_nearest also the (row, col) of that cell."""
    f = np.where(target, 0.0, INF)
    h, w = f.shape
    f1, rows = np.empty_like(f), np.empty(f.shape, int)
    for j in range(w):
        f1[:, j], rows[:, j] = _edt_1d(f[:, j])
    f2, cols = np.empty_like(f), np.empty(f.shape, int)
    for i in range(h):
        f2[i], cols[i] = _edt_1d(f1[i])
    dist = np.sqrt(f2)
    if not return_nearest:
        return dist
    near_r = rows[np.arange(h)[:, None], cols]
    return dist, near_r, cols


class WallField:
    def __init__(self, cells, res, ox, oy):
        free = (cells >= 0) & (cells < 25)
        near_free = free.copy()
        near_free[1:] |= free[:-1]
        near_free[:-1] |= free[1:]
        near_free[:, 1:] |= free[:, :-1]
        near_free[:, :-1] |= free[:, 1:]
        surface = (cells >= 65) & near_free
        dist, nr, nc = edt(surface, return_nearest=True)
        self.dist = dist * res
        # map coordinates of the nearest wall-surface cell centre, for point-to-point ICP
        self.near_x = ox + (nc + 0.5) * res
        self.near_y = oy + (nr + 0.5) * res
        self.res, self.ox, self.oy = res, ox, oy

    @classmethod
    def from_yaml(cls, path):
        return cls(*read_map(path))

    def __call__(self, x, y):
        """Bilinear wall distance (m) at map points x, y; points off the map count as OUTSIDE
        (they must not be clamped onto the border, which is usually a wall)."""
        h, w = self.dist.shape
        gx0 = (np.asarray(x, float) - self.ox) / self.res - 0.5
        gy0 = (np.asarray(y, float) - self.oy) / self.res - 0.5
        gx, gy = np.clip(gx0, 0, w - 1.001), np.clip(gy0, 0, h - 1.001)
        i, j = gy.astype(int), gx.astype(int)
        fy, fx = gy - i, gx - j
        d = self.dist
        out = ((1 - fy) * ((1 - fx) * d[i, j] + fx * d[i, j + 1])
               + fy * ((1 - fx) * d[i + 1, j] + fx * d[i + 1, j + 1]))
        off = (gx0 < -0.5) | (gy0 < -0.5) | (gx0 > w - 0.5) | (gy0 > h - 0.5)
        return np.where(off, OUTSIDE, out)

    def nearest(self, x, y):
        """Nearest wall-surface point (cell centre) to map points x, y, and a mask of points on the map."""
        h, w = self.dist.shape
        j = np.floor((np.asarray(x, float) - self.ox) / self.res).astype(int)
        i = np.floor((np.asarray(y, float) - self.oy) / self.res).astype(int)
        on = (i >= 0) & (i < h) & (j >= 0) & (j < w)
        i, j = np.clip(i, 0, h - 1), np.clip(j, 0, w - 1)
        return self.near_x[i, j], self.near_y[i, j], on


def confidence(field, xs, ys, eps_max=0.5, min_points=30):
    """(c, eps, share within 10 cm) of scan points against the map; c = 0 with too few points."""
    if len(xs) < min_points:
        return 0.0, float('nan'), 0.0
    d = field(xs, ys)
    eps = float(np.median(d))
    return max(0.0, 1.0 - eps / eps_max), eps, float(np.mean(d < 0.10))


def match(field, ranges, angle_min, angle_inc, laser_offset, guess, r_min=0.3, r_max=12.0, step=4,
          iters=20, f_scale=0.05, f_start=0.4, max_shift=0.5, max_turn=math.radians(10)):
    """Scan-to-map pose of the BASE (x, y, yaw) by point-to-point ICP against the wall surface, started at
    `guess` (the EKF prediction): Gauss-Newton with Cauchy IRLS weights.

    Residual = scan point - nearest wall point (a vector: unlike the gradient of the distance field it does
    not vanish at the wall). The Cauchy scale shrinks from f_start to f_scale over the first half of the
    iterations (coarse to fine); the localizer sets f_start = 3 sigma of the EKF prediction, so while
    tracking it starts at f_scale and converges in a few iterations.

    Returns (pose, c, eps, share), c = max(0, 1 - eps/eps_max) at the matched pose (docs/01_theory.md §4.3),
    or (None, 0, nan, 0) with too few points or if the match ran away (> max_shift / max_turn).
    """
    r = np.asarray(ranges, float)[::step]
    a = angle_min + angle_inc * step * np.arange(len(r))
    ok = np.isfinite(r) & (r > r_min) & (r < r_max)
    r, a = r[ok], a[ok]
    if len(r) < 30:
        return None, 0.0, float('nan'), 0.0
    lx, ly, lt = laser_offset                       # beam end points in the BASE frame
    bx = lx + r * np.cos(lt + a)
    by = ly + r * np.sin(lt + a)
    p = np.array(guess, float)
    half = max(1, iters // 2)
    for k in range(iters):
        fs = max(f_scale, f_start * (f_scale / f_start) ** (k / half))
        c, s = math.cos(p[2]), math.sin(p[2])
        x = p[0] + c * bx - s * by
        y = p[1] + s * bx + c * by
        qx, qy, on = field.nearest(x, y)
        ex, ey = x - qx, y - qy
        dist = np.hypot(ex, ey)
        w = on / (1.0 + (dist / fs) ** 2)                    # Cauchy IRLS weights, off-map = 0
        dpx, dpy = -(s * bx + c * by), c * bx - s * by       # d(point)/d(theta)
        # rows: [1, 0, dpx] for ex and [0, 1, dpy] for ey
        sw, swx, swy = w.sum(), (w * dpx).sum(), (w * dpy).sum()
        A = np.array([[sw, 0.0, swx], [0.0, sw, swy], [swx, swy, (w * (dpx * dpx + dpy * dpy)).sum()]])
        b = np.array([(w * ex).sum(), (w * ey).sum(), (w * (dpx * ex + dpy * ey)).sum()])
        dp = -np.linalg.solve(A + 1e-9 * np.eye(3), b)
        p = p + dp
        if fs == f_scale and abs(dp[0]) < 1e-4 and abs(dp[1]) < 1e-4 and abs(dp[2]) < 1e-4:
            break
    if math.hypot(p[0] - guess[0], p[1] - guess[1]) > max_shift or \
            abs(math.atan2(math.sin(p[2] - guess[2]), math.cos(p[2] - guess[2]))) > max_turn:
        return None, 0.0, float('nan'), 0.0
    p[2] = math.atan2(math.sin(p[2]), math.cos(p[2]))
    c, s = math.cos(p[2]), math.sin(p[2])
    cc, eps, share = confidence(field, p[0] + c * bx - s * by, p[1] + s * bx + c * by)
    return p, cc, eps, share
