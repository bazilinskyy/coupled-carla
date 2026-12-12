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


def test_toe_curve_lifts_the_black_only_and_meets_the_identity_at_the_knee():
    y = np.arange(256, dtype=np.float32)
    c = W.toe_curve(y, 12, 64)
    assert c[0] == 12 and np.all(c[64:] == y[64:])
    assert np.all(np.diff(c) > 0)                                   # monotone: no tone reversed
    assert abs((c[64] - c[63]) - 1.0) < 0.02                         # same slope as the identity at the knee
    assert np.all(c >= y) and W.toe_curve(y, 0, 64).tolist() == y.tolist()


def test_lift_shadows_keeps_the_colour_and_the_bright_parts():
    rng = np.random.default_rng(3)
    rgb = rng.integers(0, 256, (40, 40, 3)).astype(np.uint8)
    rgb[:20] = rng.integers(0, 30, (20, 40, 3)).astype(np.uint8)      # a dark canyon at the top
    out = W.lift_shadows(rgb, 16, 64)
    y0, y1 = W.to_ycc(rgb)[..., 0], W.to_ycc(out)[..., 0]
    bright = y0 > 70
    assert np.abs(out[bright].astype(int) - rgb[bright]).max() <= 1
    assert (y1[:20] - y0[:20]).mean() > 8
    c0, c1 = W.to_ycc(rgb)[..., 1:], W.to_ycc(out)[..., 1:]
    # chroma kept where nothing clipped (a dark saturated pixel can clip one channel at 0 before the lift)
    ok = (rgb.min(-1) > 3) & (out.max(-1) < 252)
    assert np.abs(c1[ok] - c0[ok]).max() <= 1.5
    assert W.lift_shadows(rgb, 0, 64) is not None and np.array_equal(W.lift_shadows(rgb, 0, 64), rgb)


def test_fit_lift_matches_the_photos_near_black_share_and_never_darkens():
    rng = np.random.default_rng(4)
    dark = rng.integers(0, 120, (60, 60, 3)).astype(np.uint8)          # renders: many near-black pixels
    photo = np.clip(dark.astype(int) + 12, 0, 255).astype(np.uint8)    # photos: fewer
    sr, sp = W.Stats().add(dark), W.Stats().add(photo)
    assert W.near_black_share(sr) > W.near_black_share(sp)
    lift = W.fit_lift(sr, sp, 64)
    assert 0 < lift <= 32
    assert abs(W.near_black_share(sr, lift, 64) - W.near_black_share(sp)) < 0.01
    assert W.fit_lift(sp, sr, 64) == 0.0                                 # renders lighter than photos: no change
    black = W.Stats().add(np.zeros((10, 10, 3), np.uint8))
    assert W.fit_lift(black, sp, 64, max_lift=10) == 10                 # capped


def test_shadow_gain_keeps_black_opens_the_darks_and_fits():
    y = np.arange(256, dtype=np.float32)
    c = W.toe_curve(y, 1.0, 64, "gain")
    assert c[0] == 0 and np.all(c[64:] == y[64:]) and np.all(np.diff(c) > 0)
    assert c[10] - c[5] > 1.5 * (y[10] - y[5])                      # the darks' contrast grows
    assert abs((c[64] - c[63]) - 1.0) < 0.05
    assert np.all(np.diff(W.toe_curve(y, W.max_strength(64, "gain"), 64, "gain")) > 0)
    rng = np.random.default_rng(5)
    dark = rng.integers(3, 120, (60, 60, 3)).astype(np.uint8)
    photo = np.clip(dark.astype(int) * 1.6, 0, 255).astype(np.uint8)
    sr, sp = W.Stats().add(dark), W.Stats().add(photo)
    g = W.fit_lift(sr, sp, 64, shape="gain")
    assert 0 < g <= 2.5 and W.near_black_share(sr, g, 64, "gain") <= W.near_black_share(sp) + 0.01


def test_box_mean_is_a_clamped_square_mean():
    a = np.random.default_rng(4).random((7, 9))
    ref = np.array([[np.pad(a, 2, mode="edge")[y:y + 5, x:x + 5].mean() for x in range(9)] for y in range(7)])
    assert np.abs(W._box(a, 2) - ref).max() < 1e-12


def test_lawn_only_on_terrain_over_measured_green(tmp_path):
    rgb, sem = _street()
    rgb[100:] = 140
    tex = np.zeros((64, 64, 3), np.uint8)
    tex[..., 1] = 160                                     # a green grass texture
    tex[::2, :, 0] = 40
    pyr = W._pyramid(tex)
    assert pyr[0].shape == (64, 64, 3) and pyr[-1].shape[0] <= 4
    # green on the right of the camera only (camera at 0, 0 looking along +x; CARLA's y to the right)
    green = (np.zeros((400, 400), bool), -50.0, -50.0, 0.25)
    green[0][200:, :] = True                              # y >= 0
    out, share = W.add_lawn(rgb, sem, 90.0, 0.0, 1.5, 0.0, 0.0, 0.0, green, pyr)
    assert 0 < share < (sem == 10).mean()
    changed = np.any(out != rgb, axis=-1)
    assert not changed[:100].any()                        # sky and buildings untouched
    w = sem.shape[1]
    assert changed[150:, w // 2 + 20:].mean() > 0.9 and not changed[150:, :w // 2 - 20].any()
    g = out[changed].astype(int)
    assert (g[:, 1] > g[:, 0]).mean() > 0.9               # it is green
    none = (np.zeros((10, 10), bool), 1000.0, 1000.0, 0.25)
    assert W.add_lawn(rgb, sem, 90.0, 0.0, 1.5, 0.0, 0.0, 0.0, none, pyr)[1] == 0.0


def test_measured_green_reads_the_bgt_planted_parts(tmp_path):
    import pytest
    pytest.importorskip("pyproj")
    (tmp_path / "real").mkdir()
    net = ('<net><location netOffset="0.00,0.00" convBoundary="0,0,1000,1000" origBoundary="5.4,51.4,5.5,51.5" '
           'projParameter="+proj=tmerc +lat_0=51.44 +lon_0=5.48 +k=1 +x_0=0 +y_0=0 +ellps=WGS84 +units=m"/></net>')
    (tmp_path / "geo.net.xml").write_text(net)
    sq = lambda lon, lat, d: [[[lon, lat], [lon + d, lat], [lon + d, lat + d], [lon, lat + d], [lon, lat]]]
    import json
    (tmp_path / "real" / "bgt.json").write_text(json.dumps({"surfaces": [
        {"c": "begroeidterreindeel", "f": "", "v": "grasland overig", "r": sq(5.48, 51.44, 0.0002)},
        {"c": "ondersteunendwegdeel", "f": "berm", "v": "groenvoorziening", "r": sq(5.4805, 51.44, 0.0001)},
        {"c": "ondersteunendwegdeel", "f": "berm", "v": "gesloten verharding", "r": sq(5.481, 51.44, 0.0001)},
        {"c": "wegdeel", "f": "rijbaan lokale weg", "v": "", "r": sq(5.482, 51.44, 0.0001)}]}))
    ras, x0, y0, res = W.measured_green(tmp_path)
    area = ras.sum() * res * res
    # 0.0002 deg squares: about 13.9 x 22.2 m; the planted verge a quarter of that; the paved verge and road left out
    assert 0.9 * (308 + 77) < area < 1.1 * (308 + 77)
    assert W.measured_green(tmp_path / "nowhere") is None
