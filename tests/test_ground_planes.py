"""Ground squares of generated maps meet their neighbours (eindhoven_rush_hour, 2026-12-12: lawn with dark holes
showing the slab under the map, where tilted or lowered squares met with steps and wedge-shaped gaps)."""
import math

import numpy as np

from coupledcarla import porttile
from coupledcarla import scenery as s


def _hill(x, y):
    return 10.0 + 0.002 * x * x - 0.003 * x * y + 0.04 * y + 0.5 * math.sin(x / 23.0)


def _squares(h, T=40.0, n=6, split=((1, 2), (3, 3))):
    """n x n squares of T on one lattice, a few split in four, each with its plane from corner_plane."""
    out = []
    for i in range(n):
        for j in range(n):
            x, y = (i + 0.5) * T, (j + 0.5) * T
            parts = [(x + a, y + b, T / 2) for a in (-T / 4, T / 4) for b in (-T / 4, T / 4)] if (i, j) in split \
                else [(x, y, T)]
            for px, py, t in parts:
                z, zx, zy = s.corner_plane(h, px, py, t)
                out.append((px, py, t, z, zx, zy))
    return out


def _centre_planes(h, T=40.0, n=6):
    """The planes as before 2026-12-12: the centre's height, slopes between edge midpoints."""
    out = []
    for i in range(n):
        for j in range(n):
            x, y = (i + 0.5) * T, (j + 0.5) * T
            out.append((x, y, T, h(x, y), (h(x + T / 2, y) - h(x - T / 2, y)) / T,
                        (h(x, y + T / 2) - h(x, y - T / 2)) / T))
    return out


def test_squares_from_shared_corners_meet_with_smaller_steps_than_centre_planes():
    before = porttile.edge_steps(_centre_planes(_hill), 40.0)
    after = porttile.edge_steps(_squares(_hill, split=()), 40.0)
    assert after.max() < 0.5 * before.max()
    # on a plane (any tilt) they meet exactly
    flat = porttile.edge_steps(_squares(lambda x, y: 3.0 + 0.05 * x - 0.02 * y, split=()), 40.0)
    assert flat.max() < 1e-9


def test_a_split_square_meets_its_bigger_neighbours_on_a_bilinear_lattice():
    T = 40.0
    lattice = {(i, j): _hill(i * T, j * T) for i in range(8) for j in range(8)}

    def bilinear(x, y):
        i, j = min(int(x // T), 6), min(int(y // T), 6)
        fu, fv = x / T - i, y / T - j
        return ((lattice[(i, j)] * (1 - fu) + lattice[(i + 1, j)] * fu) * (1 - fv)
                + (lattice[(i, j + 1)] * (1 - fu) + lattice[(i + 1, j + 1)] * fu) * fv)
    sq = _squares(bilinear)
    # the 20 m squares meet the 40 m ones along their edges up to the 40 m squares' twist
    twist = max(abs(lattice[(i, j)] - lattice[(i + 1, j)] - lattice[(i, j + 1)] + lattice[(i + 1, j + 1)]) / 4
                for i in range(6) for j in range(6))
    assert porttile.edge_steps(sq, 20.0).max() <= twist + 1e-9


def test_road_floor_keeps_the_ground_under_the_road_and_rises_beyond_the_squares_it_crosses():
    pts = np.array([[0.0, 0.0, 5.0], [10.0, 0.0, 5.2]])
    assert math.isclose(s.road_floor(30.0, 0.0, pts, 40.0), 5.0 - s.ROAD_CLEAR_M)
    far = s.road_floor(60.0, 0.0, pts, 40.0)       # 50 m from the first point, 10 m beyond the reach
    assert math.isclose(far, min(5.0 - s.ROAD_CLEAR_M + s.CORNER_GRADE * 20.0,
                                 5.2 - s.ROAD_CLEAR_M + s.CORNER_GRADE * 10.0))
    assert s.road_floor(0.0, 0.0, np.zeros((0, 3)), 40.0) == math.inf
