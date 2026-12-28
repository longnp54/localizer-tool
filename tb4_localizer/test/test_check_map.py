import math

import numpy as np

from tb4_localizer.check_map import cast


def test_cast_measures_the_wall_distance():
    cells = np.zeros((60, 80), np.int16)
    cells[0] = cells[-1] = cells[:, 0] = cells[:, -1] = 100
    r, a0, da = cast(cells, 0.05, 1.0, -1.0, (3.0, 0.5, 0.0))       # room x 1..5, y -1..2
    k = int(round((0.0 - a0) / da))                                 # beam along +x, wall face at x = 4.95
    assert abs(r[k] - 1.95) < 0.02
    k = int(round((math.pi / 2 - a0) / da))                         # beam along +y, wall face at y = 1.95
    assert abs(r[k] - 1.45) < 0.02
