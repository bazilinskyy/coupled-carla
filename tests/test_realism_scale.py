"""The realism index's scale per place (tools/realism_score.py): its zero from the place's own random photo pairs,
the reference place's same-street span kept, the index on the old scale beside it, and the mean view next to the
median. No GPU, no server, no photos fetched."""
import csv
import json
import sys
import types
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))

import realism_score as S  # noqa: E402

REF = {"neighbour": {"n": 60, "spot_score": 0.498, "dino_patch": 0.525, "al_skyline_mae_deg": 3.8},
       "random": {"n": 20, "spot_score": 0.305, "dino_patch": 0.335, "al_skyline_mae_deg": 6.6}}


def _rp(n, spot, dino=0.27):
    return {"n": n, "mean": {"spot_score": spot, "dino_patch": dino}, "median": {"spot_score": spot}}


def test_own_panoramas_keep_their_scale():
    sc, about = S.place_scale(REF, True, _rp(75, 0.2), _rp(231, 0.25))
    assert sc is REF and about["kind"] == "own panoramas"


def test_own_random_pairs_move_the_zero_and_keep_the_span():
    sc, about = S.place_scale(REF, False, _rp(75, 0.212, 0.257), _rp(231, 0.255, 0.278))
    assert sc["random"]["spot_score"] == pytest.approx(0.305 - 0.043)
    assert sc["neighbour"]["spot_score"] - sc["random"]["spot_score"] == pytest.approx(0.498 - 0.305)
    assert sc["random"]["dino_patch"] == pytest.approx(0.335 - 0.021)
    assert sc["random"]["al_skyline_mae_deg"] == 6.6                  # not measured by the pairs: kept
    assert REF["random"]["spot_score"] == 0.305                        # the reference's scale is not changed
    assert about["shift"]["spot_score"] == pytest.approx(-0.043) and about["random_pairs"]["own"] == 75
    # a place whose photos are as alike as the reference's: the same index
    same, _ = S.place_scale(REF, False, _rp(80, 0.255, 0.278), _rp(231, 0.255, 0.278))
    assert same["random"]["spot_score"] == pytest.approx(0.305)


def test_too_few_random_pairs_keep_the_reference_scale():
    for own, ref in ((_rp(S.MIN_RANDOM - 1, 0.2), _rp(231, 0.25)), (None, _rp(231, 0.25)), (_rp(75, 0.2), None)):
        sc, about = S.place_scale(REF, False, own, ref, "ehv_centre")
        assert sc is REF and about["kind"].startswith("ehv_centre")


def test_index_on_the_place_scale_is_higher_for_harder_photos():
    import realism_check as RC
    twin = {"spot_score": 0.26}
    sc, _ = S.place_scale(REF, False, _rp(75, 0.212), _rp(231, 0.255))
    old, new = RC.realism_index(twin, REF)["spot_score"], RC.realism_index(twin, sc)["spot_score"]
    assert old == pytest.approx((0.26 - 0.305) / 0.193, abs=0.01)
    assert new == pytest.approx((0.26 - 0.262) / 0.193, abs=0.01) and new > old


def test_random_pairs_are_fixed_and_never_a_photo_with_itself():
    photos = [(f"v{i}", i) for i in range(12)]
    rows = S.random_pairs(photos, lambda a, b: {"spot_score": abs(a - b) / 10})
    assert len(rows) == 12 * S.RANDOM_PER_VIEW and all(r["id"] != r["other"] for r in rows)
    assert rows == S.random_pairs(photos, lambda a, b: {"spot_score": abs(a - b) / 10})
    assert len(S.random_pairs(photos[:2], lambda a, b: {})) == 2         # fewer others than asked: all of them
    s = S.summarise_pairs([{"spot_score": 0.2}, {"spot_score": 0.4}, {"spot_score": float("nan")}])
    assert s["n"] == 3 and s["mean"]["spot_score"] == pytest.approx(0.3)


def test_pair_metrics_of_a_photo_with_itself_and_with_another():
    g = np.zeros((60, 80), np.uint8)       # groups: road below, building, sky above
    g[:20] = 5
    g[20:40] = 2
    rgb = np.full((60, 80, 3), 100, np.uint8)
    m = S.pair_metrics((rgb, g), (rgb, g), 90.0)
    assert m["al_miou_coarse"] == pytest.approx(1.0) and m["boundary_f"] == pytest.approx(1.0)
    assert m["spot_score"] == pytest.approx(1.0) and "dino_patch" not in m
    g2 = np.full((30, 40), 2, np.uint8)    # another place, smaller: all building
    m2 = S.pair_metrics((rgb, g), (rgb[:30, :40], g2), 90.0)
    assert m2["al_miou_coarse"] < 0.5
    m3 = S.pair_metrics((rgb, g), (rgb, g), 90.0, perc=lambda a, b: {"dino_patch": 0.4, "dino_global": 0.9, "x": 1})
    assert m3["spot_score"] == pytest.approx((1 + 1 + 0.4) / 3) and "x" not in m3


def test_street_photo_uses_the_not_street_rule():
    wall = np.full((30, 40), 2, np.uint8)
    street = np.zeros((30, 40), np.uint8)
    street[:10] = 5
    assert S.street_photo(wall, "a")
    assert S.street_photo(street, "b") == ""
    assert S.street_photo(street, "c", {"c": "indoors"}) == "indoors"


def test_pairs_file_depends_on_the_view_set():
    a, b = S.pairs_file("/x", ["v1", "v2"]), S.pairs_file("/x", ["v2", "v1"])
    assert a == b and a.name.startswith("random_pairs_2_") and S.pairs_file("/x", ["v1"]) != a


def _write(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)


def _views(path, ids):
    _write(path, [{"id": i, "lat": 0, "lon": 0} for i in ids])


def test_score_reports_both_indices_and_the_mean(tmp_path, monkeypatch, capsys):
    import realism_check as RC
    pilot = tmp_path / "pilot.yaml"
    pilot.write_text("places:\n- {name: ehv_centre, role: train, experiment: experiments/a.yaml}\n"
                     "- {name: shibuya, role: train, experiment: experiments/b.yaml}\n"
                     "- {name: lyon, role: held_out, experiment: experiments/c.yaml}\n")
    root = tmp_path / "logs"
    fz = root / "frozen"
    (fz / "ehv_centre").mkdir(parents=True)
    (fz / "ehv_centre" / "pairs_scale.json").write_text(json.dumps(REF))
    own = {"neighbour": {"n": 35, "spot_score": 0.56}, "random": {"n": 31, "spot_score": 0.28}}
    (fz / "lyon").mkdir(parents=True)
    (fz / "lyon" / "pairs_summary.json").write_text(json.dumps(own))
    ids = {"ehv_centre": [f"e{i}" for i in range(10)], "shibuya": [f"s{i}" for i in range(6)],
           "lyon": [f"l{i}" for i in range(5)]}
    _views(fz / "ehv_centre" / "views.csv", ids["ehv_centre"])
    _views(fz / "shibuya" / "views.csv", ids["shibuya"] + ["s_out"])      # the twin's box holds 6 of 7
    _views(fz / "lyon" / "views.csv", ids["lyon"])
    S.pairs_file(fz / "ehv_centre", ids["ehv_centre"]).write_text(json.dumps(_rp(231, 0.255, 0.278)))
    S.pairs_file(fz / "shibuya", ids["shibuya"]).write_text(json.dumps(_rp(75, 0.212, 0.257)))
    spots = {"ehv_centre": [0.30, 0.34, 0.36], "shibuya": [0.20, 0.24, 0.31], "lyon": [0.3, 0.32, 0.4]}
    for p, xs in spots.items():
        out = root / "rounds" / "r1" / p
        _views(out / "views.csv", ids[p])
        rows = [{"id": f"{p}{k}", "spot_score": x, "dino_patch": 0.3, "excluded": ""} for k, x in enumerate(xs)]
        rows.append({"id": "wall", "spot_score": 0.9, "dino_patch": 0.9, "excluded": "no ground and no sky"})
        _write(out / "compare.csv", rows)
        rr = own if p == "lyon" else REF
        allv = {"n": 3, "spot_score": float(np.median(xs)), "dino_patch": 0.3}
        (out / "summary.json").write_text(json.dumps({
            "views": {"all": allv}, "map": {"score": 100 * allv["spot_score"], "differences": {}},
            "real_vs_real": rr, "excluded": {"wall": "no ground and no sky"},
            "realism_index": RC.realism_index(allv, rr)}))
        (out / "renders.csv").write_text("id\n")
    monkeypatch.setattr(S, "_top_scores", lambda *a, **k: {})
    args = types.SimpleNamespace(pilot=str(pilot), root=str(root), round="r1", places=None, pairs_ref="ehv_centre",
                                 perceptual=False, device=None, again=False, align_from=None, top_sets="top",
                                 model="m", random_pairs=True)
    S.cmd_score(args)
    printed = capsys.readouterr().out
    sh = json.loads((root / "rounds" / "r1" / "shibuya" / "score.json").read_text())
    assert sh["street_index_ref"]["spot_score"] == pytest.approx((0.24 - 0.305) / 0.193, abs=0.01)
    assert sh["street_index"]["spot_score"] == pytest.approx((0.24 - 0.262) / 0.193, abs=0.01)
    assert sh["street"]["spot_score_mean"] == pytest.approx(0.25)        # the wall left out
    assert sh["street_index_mean"]["spot_score"] == pytest.approx((0.25 - 0.262) / 0.193, abs=0.01)
    assert sh["scale"]["shift"]["spot_score"] == pytest.approx(-0.043)
    assert (root / "rounds" / "r1" / "shibuya" / "pairs_place.json").exists()
    eh = json.loads((root / "rounds" / "r1" / "ehv_centre" / "score.json").read_text())
    assert eh["street_index"] == eh["street_index_ref"] and eh["scale"]["kind"] == "ehv_centre"
    ly = json.loads((root / "rounds" / "r1" / "lyon" / "score.json").read_text())
    assert ly["street_index"] == ly["street_index_ref"] and ly["scale"]["kind"] == "own panoramas"
    assert "on ehv_centre's scale" in printed
    md = S.table_md(root, ["r1"], S.load(pilot))
    assert "index, Eindhoven scale" in md and "index of the mean view" in md and "shibuya -0.043 (75 pairs)" in md
    line = next(x for x in md.splitlines() if x.startswith("| shibuya"))
    assert f"| {sh['street_index']['spot_score']:.2f} | {sh['street_index_ref']['spot_score']:.2f} |" in line
    assert "0.240 / 0.250" in line


def test_table_of_a_round_scored_before_the_place_scale(tmp_path):
    pilot = tmp_path / "pilot.yaml"
    pilot.write_text("places:\n- {name: shibuya, role: train, experiment: experiments/b.yaml}\n")
    out = tmp_path / "rounds" / "r0" / "shibuya"
    out.mkdir(parents=True)
    (out / "score.json").write_text(json.dumps({"street_index": {"spot_score": -0.22}, "street": {"n": 25}}))
    line = next(x for x in S.table_md(tmp_path, ["r0"], S.load(pilot)).splitlines() if x.startswith("| shibuya"))
    assert "| 25 | – | -0.22 | – |" in line           # the old index under its scale; the new one not known
