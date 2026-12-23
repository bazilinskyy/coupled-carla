"""A/B rounds of the realism pilot (tools/realism_score.py compare, score --align-from) and the reference photos that
are not street views (realism_check.not_street, experiments/pilot/excluded_views.yaml). No GPU, no server."""
import csv
import json
import sys
import types
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))

from coupledcarla import realism as R  # noqa: E402
from test_realism import scene  # noqa: E402  (the synthetic street of the alignment tests)


def test_align_keeps_a_given_alignment():
    w, h, hfov = 320, 180, 90.0
    ww, wh, wf = R.wide_size(w, h, hfov, 15.0, 8.0)
    wide = scene(ww, wh, wf)
    real = scene(w, h, hfov, yaw=6.0)
    found = R.align(real, wide, hfov, w, h, wf, yaw_range=12, pitch_range=6, step=3)[:2]
    # an earlier round's (-3, 3): kept as it is, though another offset would match better
    kept = R.align(real, wide, hfov, w, h, wf, yaw_range=0, pitch_range=0, center=(-3.0, 3.0))[:2]
    assert found == (6.0, 0.0) and kept == (-3.0, 3.0)


def test_align_pano_keeps_a_given_cut():
    w, h, hfov = 160, 90, 90.0
    W, H = 720, 360
    pano = np.full((H, W), R.GROUPS.index("building"), np.uint8)
    pano[: H // 3] = R.GROUPS.index("sky")
    render = np.full((h, w), R.GROUPS.index("building"), np.uint8)
    err, perr, _, _, cut = R.align_pano(pano, render, hfov, w, h, src_yaw=0.0, yaw_range=0, pitch_range=0,
                                        center=(9.0, -3.0))
    assert cut == (9.0, -3.0) and (err, perr) == (-9.0, 3.0)      # the errors are the cut negated


def test_not_street_listed_and_by_the_photos_labels():
    import realism_check as RC
    listed = {"com_1": "indoors (a station platform)"}
    street = {"id": "map_2", "nom_real_road": 0.30, "nom_real_sidewalk": 0.05, "nom_real_sky": 0.20}
    wall = {"id": "map_3", "nom_real_road": 0.01, "nom_real_sidewalk": 0.0, "nom_real_sky": 0.0}
    facade = {"id": "map_4", "nom_real_road": 0.01, "nom_real_sidewalk": 0.0, "nom_real_sky": 0.15}   # sky: kept
    assert RC.not_street({**street, "id": "com_1"}, listed) == "indoors (a station platform)"
    assert RC.not_street(street, listed) == ""
    assert "no ground and no sky" in RC.not_street(wall, listed)
    assert RC.not_street(facade, listed) == ""
    assert RC.not_street({"id": "x"}, listed) == ""          # no labels (an old compare.csv): never guessed


def test_the_exclusion_list_reads_and_says_why():
    import realism_check as RC
    ex = RC.load_exclusions(ROOT / "experiments" / "pilot" / "excluded_views.yaml")
    assert "station" in ex["com_95642078"] and len(ex) >= 20
    assert all(r.split(" (")[0].split(";")[0] in ("indoors", "close-up of one object", "people filling the frame",
                                                  "from high up", "sky only", "not a street", "the ground only",
                                                  "motion blur") for r in ex.values())
    assert RC.load_exclusions(None) == {} and RC.load_exclusions("/nonexistent.yaml") == {}


def _row(i, spot, he=0.0, pe=0.0, road=0.3, sky=0.2, layout=0.5, side=0.05):
    return {"id": i, "spot_score": spot, "heading_error": he, "pitch_error": pe, "nom_real_road": road,
            "nom_real_sidewalk": side, "nom_real_sky": sky, "al_layout_tv": layout}


def test_compare_rounds_on_the_same_views():
    import realism_score as S
    a = {f"v{i}": _row(f"v{i}", 0.30 + 0.01 * (i % 5)) for i in range(40)}
    b = {f"v{i}": _row(f"v{i}", 0.30 + 0.01 * (i % 5) + 0.02, layout=0.52) for i in range(40)}
    b["v0"] = _row("v0", 0.10, he=6.0)                  # re-aligned and much worse
    b["v1"] = _row("v1", 0.20, he=3.0)
    a["v2"] = _row("v2", 0.9, road=0.0, sky=0.0, side=0.0)        # a wall photo: left out
    b["v2"] = _row("v2", 0.1, road=0.0, sky=0.0, side=0.0)
    a["only_a"] = _row("only_a", 0.5)                   # not in B: not compared
    r = S.compare_rounds(a, b, {"v3": "indoors"}, scale=0.2)
    assert r["views"]["n"] == 38 and set(r["excluded"]) == {"v2", "v3"} and r["realigned"] == 2
    s = r["same_alignment"]
    assert s["n"] == 36 and s["mean"] == pytest.approx(0.02) and s["ci95"][0] == pytest.approx(0.02)
    assert r["views"]["mean"] < s["mean"] and r["views"]["ci95"][0] < r["views"]["mean"] < r["views"]["ci95"][1]
    assert r["views"]["index_points"]["mean"] == pytest.approx(r["views"]["mean"] / 0.2)
    assert r["components"]["al_layout_tv"] == pytest.approx(0.02 * 36 / 38)
    assert r["biggest_drops"][0][0] == "v0"
    again = S.compare_rounds(a, b, {"v3": "indoors"}, scale=0.2)      # fixed seed: the same interval every time
    assert again["views"]["ci95"] == r["views"]["ci95"]
    a["v4"] = dict(a["v4"], dino_global=0.05)        # photo and render show different scenes in A (pose75)
    a["v5"] = dict(a["v5"], wall_share=0.9)
    same = S.compare_rounds(a, b, {"v3": "indoors"}, scale=0.2, same_scene=True)
    assert same["views"]["n"] == 36 and "different scenes: dino" in same["excluded"]["v4"]
    assert "wall" in same["excluded"]["v5"] and S.compare_rounds(a, b, {"v3": "indoors"})["views"]["n"] == 38


def _write(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(next(iter(rows)).keys()))
        w.writeheader()
        w.writerows(rows)


def test_compare_command_writes_a_table_and_json(tmp_path, capsys):
    import realism_score as S
    pilot = tmp_path / "pilot.yaml"
    pilot.write_text("places:\n- {name: alpha, role: train, experiment: experiments/a.yaml}\n"
                     "- {name: beta, role: held_out, experiment: experiments/b.yaml}\n")
    root = tmp_path / "logs"
    _write(root / "rounds" / "ra" / "alpha" / "compare.csv", [_row(f"v{i}", 0.3) for i in range(10)])
    _write(root / "rounds" / "rb" / "alpha" / "compare.csv", [_row(f"v{i}", 0.31) for i in range(10)])
    (root / "rounds" / "rb" / "alpha" / "pairs_summary.json").write_text(
        json.dumps({"neighbour": {"spot_score": 0.5}, "random": {"spot_score": 0.3}}))
    args = types.SimpleNamespace(pilot=str(pilot), root=str(root), a="ra", b="rb", places=None,
                                 exclude=str(tmp_path / "none.yaml"), out=None)
    S.cmd_compare(args)
    out = capsys.readouterr().out
    assert "| alpha | 10 | +0.0100 [+0.0100, +0.0100] | +0.050 | 0 |" in out and "beta" not in out
    js = json.loads((root / "rounds" / "rb" / "compare_ra.json").read_text())
    assert js["places"]["alpha"]["views"]["index_points"]["mean"] == pytest.approx(0.05)


def test_compare_pair_with_scores_both_rounds_over_shared_pixels(tmp_path, monkeypatch):
    """Round B adds a walker on the skyline that the segmenter calls building: per round B loses spot score, over
    the pixels neither round's people cover (compare --pair-with A) both rounds score the same."""
    pytest.importorskip("PIL")
    from PIL import Image
    import realism_check as RC
    import realism_score as S
    w, h, hfov = 320, 180, 90.0
    ww, wh, wf = R.wide_size(w, h, hfov, 12.0, 6.0)
    cs = {R.GROUPS.index(k): c for k, c in (("road", 0), ("sidewalk", 1), ("building", 2), ("vegetation", 8),
                                             ("sky", 10))}
    to_cs = np.vectorize(lambda g: cs[int(g)])
    v = {"id": "map_1", "source": "mapillary", "src_id": "1", "kind": "mapillary", "lat": 51.0, "lon": 5.0,
         "heading": 0.0, "pitch": 0.0, "roll": 0.0, "hfov": hfov, "width": w, "height": h, "height_m": 1.4,
         "projection": "pinhole", "src_heading": 0.0, "local_time": "2026-06-01 12:00", "url": "u"}
    wide = to_cs(scene(ww, wh, wf)).astype(np.uint8)
    walker = np.zeros(wide.shape, bool)
    walker[wh // 2 - 40:wh // 2 + 10, ww // 2 + 20:ww // 2 + 34] = True        # standing across the skyline
    rounds = {}
    for name, lab, sem in (("ra", wide, np.full(wide.shape, 3, np.uint8)),
                           ("rb", np.where(walker, 2, wide).astype(np.uint8),
                            np.where(walker, 12, 3).astype(np.uint8))):
        d = tmp_path / name / "alpha"
        (d / "renders").mkdir(parents=True)
        R.write_views(d / "views.csv", [v])
        Image.fromarray(np.repeat(lab[..., None] * 20, 3, -1)).save(d / "renders" / "map_1.png")
        Image.fromarray(sem).save(d / "renders" / "map_1_sem.png")
        (d / "renders.csv").write_text(f"id,wide_hfov\nmap_1,{wf}\n")
        rounds[name] = d
    pp = tmp_path / "photo.png"
    Image.fromarray(np.repeat(to_cs(scene(w, h, hfov)).astype(np.uint8)[..., None] * 20, 3, -1)).save(pp)
    monkeypatch.setattr(RC, "real_image", lambda v, out, sd=False: pp)

    class Labels:
        def __init__(self, *a):
            pass

        def __call__(self, name, rgb, width=None):
            return ((rgb[..., 0].astype(int) + 10) // 20).astype(np.uint8)

    monkeypatch.setattr(RC, "Labels", Labels)

    def args(out, align=None, pair=None):
        return types.SimpleNamespace(out=str(out), model="m", device="cpu", perceptual=False, exclude=None,
                                     align_from=align, pair_with=pair, sd=False, yaw_margin=12.0, pitch_margin=6.0,
                                     pano_yaw=30.0, lens="off", dino_model="d")
    RC.cmd_compare(args(rounds["ra"]))
    RC.cmd_compare(args(rounds["rb"], str(rounds["ra"] / "compare.csv"), str(rounds["ra"])))
    a = {r["id"]: r for r in csv.DictReader((rounds["ra"] / "compare.csv").open())}
    b = {r["id"]: r for r in csv.DictReader((rounds["rb"] / "compare.csv").open())}
    assert float(b["map_1"]["spot_score"]) < float(a["map_1"]["spot_score"]) - 0.01     # per round: B loses
    assert float(b["map_1"]["pair_spot_score"]) == pytest.approx(float(b["map_1"]["pair_a_spot_score"]))
    assert float(b["map_1"]["pair_boundary_f"]) == pytest.approx(float(b["map_1"]["pair_a_boundary_f"]))
    assert 0 < float(b["map_1"]["pair_masked"]) < 0.2 and "pair_spot_score" not in a["map_1"]
    assert json.loads((rounds["rb"] / "summary.json").read_text())["paired_with"] == str(rounds["ra"])
    r = S.compare_rounds(a, b)
    assert r["views"]["mean"] < -0.01 and r["paired"]["n"] == 1 and r["paired"]["mean"] == pytest.approx(0.0)
    assert r["paired"]["components"]["boundary_f"] == pytest.approx(0.0)
    assert S.compare_rounds(a, a)["paired"] is None
    b["map_1"]["pair_masked"] = str(S.PAIR_MAX_MASKED + 0.1)      # people over most of the frame: no paired change
    assert S.compare_rounds(a, b)["paired"] is None


def test_shared_miou_coarse_counts_the_same_classes_for_both_renders():
    import realism_check as RC
    b, v, s = (R.GROUPS.index(k) for k in ("building", "vegetation", "sky"))
    real = np.full((100, 100), b, np.uint8)
    real[:40] = s
    a = real.copy()
    bb = real.copy()
    bb[40:43, :30] = v                 # a sliver of vegetation (0.9 %): its own class only in B's per-render mIoU
    mask = np.zeros(real.shape, bool)
    own_a = R.compare_labels(real, a, 90.0)["miou_coarse"]
    own_b = R.compare_labels(real, bb, 90.0)["miou_coarse"]
    assert own_a == pytest.approx(1.0) and own_b < 0.7                     # the threshold jump
    sh = RC.shared_miou_coarse(real, {"a": a, "b": bb}, mask)
    assert sh["a"] == pytest.approx(2 / 3) and sh["b"] == pytest.approx((5910 / 6000 + 0 + 1) / 3)   # 0.005 apart
    mask[40:43] = True                  # masked: vegetation is no class for either
    sh = RC.shared_miou_coarse(real, {"a": a, "b": bb}, mask)
    assert sh["a"] == pytest.approx(1.0) and sh["b"] == pytest.approx(1.0)


def test_aligned_tags_cut_the_render_as_compared():
    import realism_check as RC
    gt = np.zeros((90, 160), np.uint8)
    gt[:, 80:] = 1                                       # right half road
    v = {"width": 80, "height": 45, "hfov": 60.0}
    nom = RC.aligned_tags(v, ("pano",), gt, 90.0, {"heading_error": 10.0, "pitch_error": 0.0})
    turned = RC.aligned_tags(v, ("photo",), gt, 90.0, {"heading_error": 10.0, "pitch_error": 0.0})
    assert nom.shape == (45, 80) and set(np.unique(nom)) <= {0, 1}
    assert (turned == 1).mean() != (nom == 1).mean()     # the photo's turn is applied, a panorama's is not
    assert RC.aligned_tags(v, ("photo",), None, 90.0, {}) is None
    assert RC.aligned_tags(v, ("photo",), np.zeros((9, 9, 3), np.uint8), 90.0, {}) is None
