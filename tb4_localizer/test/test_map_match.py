import math

import numpy as np
import pytest

from tb4_localizer.map_match import WallField, confidence, edt, read_map


def test_edt_matches_brute_force():
    rng = np.random.default_rng(1)
    t = rng.random((23, 31)) < 0.05
    t[0, 0] = True
    pts = np.argwhere(t)
    yy, xx = np.mgrid[0:23, 0:31]
    brute = np.min(np.hypot(yy[..., None] - pts[:, 0], xx[..., None] - pts[:, 1]), axis=-1)
    assert np.allclose(edt(t), brute)


def write_map(tmp_path, cells, origin='[-1.0, 2.0, 0]'):
    """Write `cells` (row 0 = bottom) the way map_saver_cli does."""
    pix = np.full(cells.shape, 205, np.uint8)
    pix[cells == 0], pix[cells == 100] = 254, 0
    h, w = cells.shape
    (tmp_path / 'm.pgm').write_bytes(b'P5\n# comment\n%d %d\n255\n' % (w, h) + pix[::-1].tobytes())
    (tmp_path / 'm.yaml').write_text(f'image: m.pgm\nmode: trinary\nresolution: 0.05\norigin: {origin}\n'
                                     'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    return str(tmp_path / 'm.yaml')


def test_read_map_round_trip(tmp_path):
    cells = np.zeros((20, 30), np.int16)
    cells[0], cells[5, 7], cells[15:] = 100, 100, -1
    got, res, ox, oy = read_map(write_map(tmp_path, cells))
    assert np.array_equal(got, cells) and (res, ox, oy) == (0.05, -1.0, 2.0)


def test_rotated_origin_is_refused(tmp_path):
    with pytest.raises(ValueError):
        read_map(write_map(tmp_path, np.zeros((5, 5), np.int16), '[0, 0, 0.3]'))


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
