import math

import numpy as np

from tb4_localizer.map_match import WallField, confidence, edt


def test_edt_matches_brute_force():
    rng = np.random.default_rng(1)
    t = rng.random((23, 31)) < 0.05
    t[0, 0] = True
    pts = np.argwhere(t)
    yy, xx = np.mgrid[0:23, 0:31]
    brute = np.min(np.hypot(yy[..., None] - pts[:, 0], xx[..., None] - pts[:, 1]), axis=-1)
    assert np.allclose(edt(t), brute)


def test_confidence_on_a_box():
    cells = np.zeros((60, 60), np.int16)
    cells[0, :] = cells[-1, :] = cells[:, 0] = cells[:, -1] = 100
    field = WallField(cells, 0.05, 0.0, 0.0)
    n = 360
    ang = np.linspace(-math.pi, math.pi, n, endpoint=False)
    # laser at the centre (1.5, 1.5) of a box whose wall cell centres are 1.475 m away
    r = np.array([1.475 / max(abs(math.cos(a)), abs(math.sin(a))) for a in ang])

    def points(r, pose):
        return pose[0] + r * np.cos(ang + pose[2]), pose[1] + r * np.sin(ang + pose[2])
    xs, ys = points(r, (1.5, 1.5, 0.0))
    c, eps, share = confidence(field, xs, ys)
    assert eps < 0.03 and c > 0.9 and share > 0.95
    xs, ys = points(r, (1.8, 1.5, 0.3))                                         # wrong pose
    assert confidence(field, xs, ys)[0] < c


def _box_scan(field, pose, n=360):
    """Ray-cast a scan in the field (laser at the base) by marching to the wall."""
    ang = np.linspace(-math.pi, math.pi, n, endpoint=False)
    r = []
    for a in ang:
        d = 0.3
        while d < 12 and field(np.array([pose[0] + d * math.cos(pose[2] + a)]),
                               np.array([pose[1] + d * math.sin(pose[2] + a)]))[0] > 0.01:
            d += 0.005
        r.append(d)
    return np.array(r), -math.pi, 2 * math.pi / n


def test_match_recovers_offset_pose():
    from tb4_localizer.map_match import match
    cells = np.zeros((80, 60), np.int16)                       # 3 x 4 m room with a pillar
    cells[0, :] = cells[-1, :] = cells[:, 0] = cells[:, -1] = 100
    cells[50:56, 20:26] = 100
    field = WallField(cells, 0.05, 0.0, 0.0)
    truth = (1.2, 1.5, 0.3)
    r, a0, da = _box_scan(field, truth)
    guess = (1.32, 1.42, 0.3 + math.radians(4))                 # 14 cm, 4 deg off (odom drift)
    p, c, eps, share = match(field, r, a0, da, (0, 0, 0), guess, step=2)
    assert p is not None
    assert math.hypot(p[0] - truth[0], p[1] - truth[1]) < 0.01
    assert abs(p[2] - truth[2]) < math.radians(0.3)
    assert c > 0.9 and share > 0.9
