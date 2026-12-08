"""What-if rounds of the realism pilot (tools/realism_whatif.py): the colour grade, the ground paving detail and the
facade window grid on synthetic images. No GPU, no server."""
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))

import realism_whatif as W  # noqa: E402


def _street(h=180, w=320):
    """A building band over a terrain (twin ground) band, as CARLA labels them (3, 10), and its sky (11)."""
    sem = np.full((h, w), 11, np.uint8)
    sem[40:100] = 3
    sem[100:] = 10
    rgb = np.full((h, w, 3), 120, np.uint8)
    return rgb, sem


def test_ycc_round_trip():
    rgb = np.random.default_rng(1).integers(0, 256, (16, 16, 3)).astype(np.uint8)
    assert np.abs(W.to_rgb(W.to_ycc(rgb)).astype(int) - rgb).max() <= 1


def test_grade_onto_itself_changes_nothing_and_onto_another_matches_its_stats():
    rng = np.random.default_rng(2)
    a = rng.integers(40, 200, (64, 64, 3)).astype(np.uint8)
    b = np.clip(a.astype(int) * 0.6 + 30, 0, 255).astype(np.uint8)
    sa, sb = W.Stats().add(a), W.Stats().add(b)
    assert np.abs(W.grade(a, sa, sa).astype(int) - a).max() <= 2
    g = W.grade(a, sa, sb)
    assert abs(W.to_ycc(g)[..., 0].mean() - W.to_ycc(b)[..., 0].mean()) < 2.0
    # tone only: the chroma's mean is left
    gy = W.grade(a, sa, sb, parts=("y",))
    assert abs(W.to_ycc(gy)[..., 1].mean() - W.to_ycc(a)[..., 1].mean()) < 1.5


def test_paving_has_dark_joints_and_a_mean_near_one():
    x, y = np.meshgrid(np.linspace(0, 4, 800), np.linspace(0, 2, 400))
    f = W.paving(x, y)
    assert f.min() < 0.7 and 0.9 < f.mean() < 1.05
    assert np.allclose(W.paving(x, y, amp=0.0), 1.0)


def test_ground_xy_is_ahead_below_the_horizon_and_nan_above():
    x, y, foot = W.ground_xy(320, 180, 90.0, 0.0, 1.6)
    assert np.isnan(x[:90]).all() and (x[91:] > 0).all()
    assert x[100, 160] > x[170, 160]           # higher in the frame: farther away
    assert foot[100, 160] > foot[170, 160]     # and a bigger footprint


def test_ground_detail_only_on_terrain_with_its_mean_kept():
    rgb, sem = _street()
    out, share = W.add_detail(rgb, sem, 90.0, 0.0, 1.6)
    ground = sem == 10
    assert abs(share - ground.mean()) < 1e-6
    assert (out[~ground] == 120).all()
    assert abs(out[ground].mean() - 120) < 2.0 and out[ground].std() > 2.0


def test_facade_detail_only_on_buildings_with_its_mean_kept():
    rgb, sem = _street()
    out, share = W.add_facade(rgb, sem, 90.0, 0.0, 1.6)
    bld = sem == 3
    assert share > 0 and (out[~bld] == 120).all()
    assert abs(out[bld].mean() - 120) < 3.0 and out[bld].std() > 5.0
    # a building whose base is above the horizon (out of frame below, unknown distance) is left alone
    sem2 = sem.copy()
    sem2[60:] = 11
    out2, share2 = W.add_facade(rgb, sem2, 90.0, 0.0, 1.6)
    assert share2 == 0.0 and (out2 == 120).all()


def test_surface_swap_takes_the_base_only_where_the_ground_is_asphalt(tmp_path, monkeypatch):
    """Round 73: a what-if round from A (ground detail everywhere) and A0 (none): terrain pixels whose ground point is
    asphalt in the world surface raster take A0's pixel (times a fine grain); all else stays A's; top views kept."""
    import csv
    from PIL import Image
    h, w = 180, 320
    rgb_a, sem = _street(h, w)
    rgb_a[:] = 200                                       # A: the paving's brightness
    rgb_0 = np.full_like(rgb_a, 60)                      # A0: the photo only
    # camera at CARLA (10, -20), yaw 0 (looking along +x), 2 m up; the raster (model frame, y = -CARLA y):
    # asphalt for model x > 15 (more than 5 m ahead), units before
    res, x0, y1 = 0.5, -50.0, 70.0
    cls = np.full((240, 200), 2, np.uint8)
    cls[:, int((15 - x0) / res):] = 1
    np.savez(tmp_path / "world.npz", cls=cls, x0=x0, y1=y1, res=res)
    root = tmp_path / "logs" / "rounds"
    for rnd, img in (("A", rgb_a), ("A0", rgb_0)):
        d = root / rnd / "p"
        (d / "renders").mkdir(parents=True)
        Image.fromarray(img).save(d / "renders" / "v1.png")
        Image.fromarray(sem).save(d / "renders" / "v1_sem.png")
        with (d / "renders.csv").open("w", newline="") as f:
            wr = csv.writer(f)
            wr.writerow(["id", "x", "y", "ground_z", "cam_z", "yaw", "wide_w", "wide_h", "wide_hfov"])
            wr.writerow(["v1", 10.0, -20.0, 0.0, 2.0, 0.0, w, h, 90.0])
        (d / "top" / "renders").mkdir(parents=True)
        Image.fromarray(img).save(d / "top" / "renders" / "t1.png")
    import coupledcarla.realism as R
    monkeypatch.setattr(R, "read_views", lambda p: [{"id": "v1", "pitch": 0.0}])
    monkeypatch.setattr(W, "_places", lambda args: ["p"])

    class Args:
        cmd, a, b, base, amp, tags, places = "ground", "A", "B", "A0", 1.0, "10", None
    args = Args()
    args.root = str(tmp_path / "logs")
    args.surface = "p=%s" % (tmp_path / "world.npz")
    W.cmd_ground(args)
    out = np.asarray(Image.open(root / "B" / "p" / "renders" / "v1.png").convert("RGB")).astype(int)
    gx, _, _ = W.ground_xy(w, h, 90.0, 0.0, 2.0)
    far = (sem == 10) & (np.nan_to_num(gx) > 5.5)
    near = (sem == 10) & (np.nan_to_num(gx, nan=99) < 4.5)
    assert far.any() and near.any()
    assert np.abs(out[far].mean() - 60) < 6                 # asphalt: A0's pixel, mean kept
    assert (out[near] == 200).all()                          # pavers (units): A's pixel
    assert (out[sem != 10] == 200).all()                     # not terrain: A's pixel
    top = np.asarray(Image.open(root / "B" / "p" / "top" / "renders" / "t1.png").convert("RGB"))
    assert (top == 200).all()                                # from above: unchanged
    rep = __import__("json").loads((root / "B" / "whatif.json").read_text())
    assert 0 < rep["places"]["p"]["of_tagged_mean"] < 1
