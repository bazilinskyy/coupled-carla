"""tools/port_water.py: estimated beds in water without soundings (no data files)."""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "tools"))
import port_water  # noqa: E402


def test_nearest_fill_is_euclidean_not_column_streaks():
    """A basin south of a measured strip whose bed varies along it: each cell takes its nearest measured cell. The
    old ring fill (4-neighbours, a fixed order) copied every edge cell straight down its column."""
    z = np.full((60, 60), np.nan)
    z[0, :] = np.arange(60, dtype=float)                          # measured along the top row only
    z[0, 30] = 100.0                                               # one odd sounding
    out = port_water.fill_nearest(z, np.ones(z.shape, bool))
    assert np.isfinite(out).all()
    assert (out[1:, 30] == 100.0).all()                            # straight below the odd cell: it is the nearest
    assert (out[59, :] != 100.0).sum() == 59                       # beside it, another row cell is nearer
    # a slanted edge (measured above the diagonal, the bed = the column): the nearest measured cell of (i, j) is
    # across the diagonal, bed about (i + j) / 2; the old fill copied the cell straight above: j
    ii, jj = np.mgrid[0:60, 0:60]
    slant = np.where(jj > ii, jj.astype(float), np.nan)
    s = port_water.fill_nearest(slant, np.ones(slant.shape, bool))
    assert abs(s[40, 10] - 25) <= 1.5 and abs(s[50, 20] - 35) <= 1.5
    corner = np.full((40, 40), np.nan)
    corner[0, 0], corner[39, 39] = 1.0, 2.0
    c = port_water.fill_nearest(corner, np.ones(corner.shape, bool))
    assert c[5, 30] == 1.0 and c[30, 5] == 1.0 and c[30, 35] == 2.0   # Voronoi halves, not rows or columns
    ii, jj = np.mgrid[0:40, 0:40]
    near1 = ii ** 2 + jj ** 2 < (39 - ii) ** 2 + (39 - jj) ** 2
    assert ((c == 1.0) == near1).mean() > 0.97


def test_smoothed_estimate_runs_out_of_the_measured_bed():
    h = np.full((50, 50), np.nan)
    h[:, :10] = -10.0                                              # measured
    est = np.zeros(h.shape, bool)
    est[:, 10:] = True
    h[:, 10:] = np.where(np.arange(50) % 2, -3.0, -9.0)[:, None]   # banded nearest-bed estimate
    out = port_water.smooth_estimate(h, est, np.ones(h.shape, bool), 5.0, over_m=100.0)
    assert (out[:, :10] == -10.0).all()                            # measured unchanged
    assert out[:, 30].std() < 0.5 and np.isfinite(out).all()       # the bands smoothed out
    assert out[25, 11] < out[25, 40]                               # deeper next to the measured bed
