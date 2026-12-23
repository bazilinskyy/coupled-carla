"""tools/readback_check.py: the comparison that says whether an image belongs to its tick (no server needed)."""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import readback_check as rc  # noqa: E402

STEPS = 6


def take(shift=0, noise=0):
    rng = np.random.default_rng(1)
    base = [rng.integers(0, 200, 4000, dtype=np.uint8) for _ in range(STEPS + 1)]
    return {k: base[k + shift] + np.uint8(noise) for k in range(STEPS)}


def test_same_images_fit():
    d = rc.compare(take(), take(), STEPS)
    assert d["identical"] == STEPS and d["worst"] == 0.0 and rc.fits(d)


def test_moving_clouds_fit():
    assert rc.fits(rc.compare(take(noise=3), take(), STEPS))


def test_images_one_tick_late_do_not_fit():
    d = rc.compare(take(shift=1), take(), STEPS)
    assert d["to_next"] == 0.0 and not rc.fits(d)


def test_other_size_does_not_fit():
    a = take()
    a[2] = a[2][:100]
    assert not rc.fits(rc.compare(a, take(), STEPS))
