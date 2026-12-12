"""Frame QA (coupledcarla/clipframes.py) on synthetic clips with known pops, flicker, exposure steps and frozen frames."""
import numpy as np
import pytest

from coupledcarla import clipframes as cf

PIL = pytest.importorskip("PIL")
from PIL import Image  # noqa: E402

W, H = 640, 360


def _texture(seed, w, h):
    """A city-like texture: blurred noise plus blocks and edges, values 30..220."""
    rng = np.random.default_rng(seed)
    a = rng.random((h // 8 + 1, w // 8 + 1))
    a = np.kron(a, np.ones((8, 8)))[:h, :w]
    b = rng.random((h // 2 + 1, w // 2 + 1))
    b = np.kron(b, np.ones((2, 2)))[:h, :w]
    img = 60 + 120 * a + 40 * b
    for _ in range(40):
        x, y = rng.integers(0, w - 40), rng.integers(0, h - 40)
        img[y:y + rng.integers(10, 40), x:x + rng.integers(10, 40)] = rng.integers(30, 220)
    return np.clip(img, 0, 255)


def _clip(tmp_path, n=40, pan=2, edits=None, name="frames"):
    """n frames of a world panning `pan` px per frame; edits(k, frame) changes frame k in place. Returns the folder."""
    world = _texture(1, W + pan * n + 64, H)
    folder = tmp_path / name
    folder.mkdir()
    for k in range(n):
        fr = world[:, pan * k:pan * k + W].copy()
        if edits:
            edits(k, fr)
        rgb = np.repeat(np.clip(fr, 0, 255).astype(np.uint8)[..., None], 3, axis=2)
        Image.fromarray(rgb).save(folder / f"{k:06d}.jpg", quality=92)
    return folder


def _checks(rep, check):
    return [p for p in rep["problems"] if p["check"] == check]


def test_clean_clip_has_no_problems(tmp_path):
    rep = cf.check_frames(_clip(tmp_path), fps=25.0, t0=10.0)
    assert rep["ok"], cf.summary_lines("clean", rep)
    assert rep["problems"] == []


def test_object_popping_in_is_found_where_and_when(tmp_path):
    obj = _texture(7, 70, 70)[::-1] * 0.4 + 140      # a bright object, unlike the world around it

    def edit(k, fr):
        if k >= 20:                                  # appears at frame 20 and moves with the world
            x = 300 - 2 * (k - 20)
            fr[150:220, x:x + 70] = obj
    rep = cf.check_frames(_clip(tmp_path, edits=edit), fps=25.0, t0=10.0)
    pops = _checks(rep, "pop")
    assert pops and not rep["ok"]
    p = pops[0]
    assert p["frame"] == 20 and p["how"] == "appears" and p["t"] == pytest.approx(10.8)
    x0, y0, x1, y1 = p["box"]
    assert x0 < 370 and x1 > 300 and y0 < 220 and y1 > 150
    assert all(q["check"] == "pop" for q in rep["problems"])


def test_object_vanishing_is_found(tmp_path):
    obj = _texture(8, 70, 70) * 0.3 + 20             # a dark object

    def edit(k, fr):
        if k < 25:
            x = 400 - 2 * k
            fr[100:170, x:x + 70] = obj
    rep = cf.check_frames(_clip(tmp_path, edits=edit), fps=25.0)
    pops = _checks(rep, "pop")
    assert [p["how"] for p in pops] == ["vanishes"] and pops[0]["frame"] == 25


def test_one_frame_shadow_flicker_and_shimmer(tmp_path):
    def edit(k, fr):
        if k == 12:
            fr[120:240, 200:360] *= 0.7               # a shadow for one frame
        if 25 <= k < 37 and k % 2:
            fr[60:160, 380:540] *= 0.8                # shimmering on every other frame for half a second
    rep = cf.check_frames(_clip(tmp_path, edits=edit), fps=25.0)
    fl = _checks(rep, "flicker")
    spikes = [p for p in fl if p["how"] == "one-frame spike"]
    assert any(p["frame"] == 12 and p["dmean"] < 0 for p in spikes)
    shim = [p for p in fl if p["how"] == "shimmer"]
    assert len(shim) == 1 and 24 <= shim[0]["frame"] <= 30 and shim[0]["box"][0] >= 340
    assert not _checks(rep, "pop") and not _checks(rep, "exposure")


def test_exposure_step_and_frozen_frame(tmp_path):
    def edit(k, fr):
        if k >= 18:
            fr *= 1.12                                # auto-exposure jumps 12 % at frame 18
    rep = cf.check_frames(_clip(tmp_path, edits=edit), fps=25.0)
    ex = _checks(rep, "exposure")
    assert [p["frame"] for p in ex] == [18] and ex[0]["how"] == "brighter"
    assert not _checks(rep, "pop") and not _checks(rep, "flicker")

    folder = tmp_path / "frozen"
    folder.mkdir()
    src = _clip(tmp_path, name="clean")
    for k in range(40):
        Image.open(src / f"{(29 if k == 30 else k):06d}.jpg").save(folder / f"{k:06d}.jpg", quality=95)
    rep = cf.check_frames(folder, fps=25.0)
    assert [p["frame"] for p in _checks(rep, "frozen")] == [30]


def test_measures_round_trip_and_sheets(tmp_path):
    obj = np.full((60, 60), 230.0)

    def edit(k, fr):
        if k >= 20:
            fr[200:260, 250 - 2 * (k - 20):310 - 2 * (k - 20)] = obj
    folder = _clip(tmp_path, n=30, edits=edit)
    meas = cf.measure(cf.frame_paths(folder))
    cf.save_measures(meas, tmp_path / "m.npz")
    again = cf.load_measures(tmp_path / "m.npz")
    a, b = cf.judge(meas, frame_w=W), cf.judge(again, frame_w=W)
    assert a["problems"] == b["problems"] and a["problems"]
    sheets = cf.contact_sheets(folder, a, tmp_path / "sheets")
    assert sheets and all((tmp_path / "sheets").glob("pop_*.jpg"))
