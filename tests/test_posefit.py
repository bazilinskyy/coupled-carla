"""Photo pose refinement (coupledcarla/posefit.py, tools/realism_pose.py): the turn search with its prior and
DINOv2 re-ranking, panoramas' signs, the same-scene rule, position candidates and the pick. No CARLA, no models."""
import csv
import sys
from pathlib import Path

import numpy as np
import pytest

from coupledcarla import posefit as PF
from coupledcarla import realism as R

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "tools"))
import realism_pose as RP  # noqa: E402

TO_CS = np.array([0, 1, 2, 5, 8, 10, 13] + [255] * 249, np.uint8)     # group -> a Cityscapes id of that group


def scene(w=320, h=180, hfov=90.0, yaw=0.0, flat=False):
    """A synthetic street as group labels (as tests/test_realism.py): sky above a skyline that varies with azimuth
    (flat: does not), road below."""
    d = R.pinhole_rays(w, h, hfov, yaw)
    az = np.degrees(np.arctan2(d[..., 0], d[..., 2]))
    el = np.degrees(np.arcsin(d[..., 1]))
    top = np.full(az.shape, 10.0) if flat else 10 + 8 * np.sin(np.radians(az * 4)) + 6 * (az > 20)
    g = np.full((h, w), R.GROUPS.index("building"), np.uint8)
    g[el > top] = R.GROUPS.index("sky")
    g[el < -8] = R.GROUPS.index("road")
    if not flat:
        g[(el < -8) & (az < -25)] = R.GROUPS.index("sidewalk")
        g[(el >= -8) & (el < 2) & (np.abs(az - 5) < 4)] = R.GROUPS.index("vegetation")
    return g


def pinhole_cut(true_yaw, flat=False, w=320, h=180, hfov=90.0):
    ww, wh, wf = R.wide_size(w, h, hfov, 12.0, 6.0)
    wide_g = scene(ww, wh, wf, flat=flat)
    real = scene(w, h, hfov, yaw=true_yaw, flat=flat)
    rgb = np.zeros((h, w, 3), np.uint8)
    v = {"width": w, "height": h, "hfov": hfov, "pitch": 0.0}
    return PF.Cutter(v, ("photo", rgb, TO_CS[real]), np.zeros((wh, ww, 3), np.uint8), wide_g, wf)


def test_refine_finds_a_heading_error_and_reports_the_edge():
    res = PF.refine(pinhole_cut(6.0), 12.0, 6.0, step=1.5)
    assert res["heading_error"] == pytest.approx(6.0, abs=0.8) and abs(res["pitch_error"]) <= 1.5
    assert res["at_edge"] == 0 and res["dino_patch"] is None and res["layout"] > 0.9
    far = PF.refine(pinhole_cut(11.6), 12.0, 6.0, step=1.5)       # beyond what the margin holds well: at the edge
    assert far["at_edge"] == 1


def test_prior_keeps_the_stated_pose_when_the_layout_does_not_tell():
    res = PF.refine(pinhole_cut(0.0, flat=True), 12.0, 6.0, step=3.0)
    assert (res["heading_error"], res["pitch_error"]) == (0.0, 0.0)
    assert PF.prior_cost(0, 0) == 0 and PF.prior_cost(8, 0) == pytest.approx(0.01)
    assert PF.prior_cost(12, 6) > PF.prior_cost(6, 3) > PF.prior_cost(3, 0)


def test_dino_reranks_the_layout_candidates():
    cut = pinhole_cut(0.0, flat=True)          # layout flat in yaw: DINOv2 decides among the candidates

    def perc(a, b):     # likes the cut whose render was turned by +6 deg (marked in the render's pixels)
        return {"dino_patch": 1.0 if b[0, 0, 0] == 6 else 0.0, "dino_global": 0.0}
    orig = cut.rgb

    def rgb(dy, dp):
        a, b = orig(dy, dp)
        b = b.copy()
        b[0, 0, 0] = int(round(dy)) % 256 if dp == 0 else 255
        return a, b
    cut.rgb = rgb
    res = PF.refine(cut, 12.0, 6.0, perc=perc, step=3.0, keep=[(6.0, 0.0)])
    assert (res["heading_error"], res["pitch_error"]) == (6.0, 0.0) and res["dino_patch"] == 1.0


def test_panorama_cut_uses_compare_csv_signs():
    w, h, hfov = 320, 180, 90.0
    W, H = 1440, 720
    az = (np.arange(W) + 0.5) / W * 360 - 180
    el = 90 - (np.arange(H) + 0.5) / H * 180
    A, E = np.meshgrid(az, el)
    pano = np.full((H, W), R.GROUPS.index("building"), np.uint8)
    pano[E > 10 + 8 * np.sin(np.radians(A * 4)) + 6 * (A > 20)] = R.GROUPS.index("sky")
    pano[E < -8] = R.GROUPS.index("road")
    pano[(E < -8) & (A < -25)] = R.GROUPS.index("sidewalk")
    ww, wh, wf = R.wide_size(w, h, hfov, 12.0, 6.0)
    v = {"width": w, "height": h, "hfov": hfov, "pitch": 0.0}
    cut = PF.Cutter(v, ("pano", np.zeros((H, W, 3), np.uint8), TO_CS[pano], 21.0), np.zeros((wh, ww, 3), np.uint8),
                    scene(ww, wh, wf), wf)
    res = PF.refine(cut, 30.0, 6.0, step=1.5, prior=False)
    # as realism.align_pano: the stated centre column looks 21 deg off, heading_error -21 (what --align-from takes)
    err, _, _, _, _ = R.align_pano(pano, scene(w, h, hfov), hfov, w, h, 21.0, 30.0, step=1.5)
    assert res["heading_error"] == pytest.approx(err, abs=1.6) and res["heading_error"] == pytest.approx(-21, abs=1.6)


def test_mismatched_rule_is_the_pick_pages():
    import realism_pick as P
    assert P.mismatched is PF.mismatched and P.MATCH is PF.MATCH
    assert PF.mismatched({"dino_global": "0.05", "al_miou_coarse": "0.2", "wall_share": "0.9"}) == \
        ["dino", "layout", "wall"]
    assert PF.mismatched({"dino_global": "0.3", "al_miou_coarse": "0.5", "wall_share": "0.75"}, max_wall=0.8) == []


def test_shift_and_candidate_views():
    lat, lon = PF.shift(52.0, 5.0, 0.0, 10.0, 0.0)
    assert lat == pytest.approx(52.0 + 10 / 111320) and lon == pytest.approx(5.0)
    lat, lon = PF.shift(52.0, 5.0, 90.0, 0.0, 10.0)          # heading east, 10 m right = south
    assert lat == pytest.approx(52.0 - 10 / 111320) and lon == pytest.approx(5.0, abs=1e-9)
    views = [{"id": "a", "lat": 52.0, "lon": 5.0, "heading": 350.0, "pitch": 0.0, "projection": "pinhole"},
             {"id": "b", "lat": 52.0, "lon": 5.0, "heading": 10.0, "pitch": 0.0, "projection": "equirect"},
             {"id": "c", "lat": 52.0, "lon": 5.0, "heading": 10.0, "pitch": 0.0, "projection": "pinhole"}]
    sets = PF.candidate_views(views, {"a", "b"}, ("f4", "r3"), turn={"a": (15.0, 3.0), "b": (5.0, 1.0)})
    assert sorted(sets) == ["f4", "r3"] and [v["id"] for v in sets["f4"]] == ["a", "b"]
    a = sets["f4"][0]
    assert a["heading"] == 5.0 and a["pitch"] == 3.0 and a["lat"] > 52.0      # turned, then moved along 350 deg
    assert sets["f4"][1]["heading"] == 10.0          # a panorama's photo is cut: its render keeps the stated heading


def test_pick_needs_a_clear_gain_the_same_scene_and_no_roof():
    base = {"a": {"spot_score": "0.30"}, "b": {"spot_score": "0.30"}, "c": {"spot_score": "0.30"},
            "d": {"spot_score": "0.30"}}
    good = {"dino_global": "0.3", "al_miou_coarse": "0.5", "wall_share": "0.2"}
    cands = {"f4": {"a": dict(good, spot_score="0.40"), "b": dict(good, spot_score="0.31"),
                    "c": dict(good, spot_score="0.45", dino_global="0.05"), "d": dict(good, spot_score="0.50")},
             "b4": {"a": dict(good, spot_score="0.42")}}
    renders = {"f4": {"d": {"ground_z": "20.0", "lane_z": "10.0", "cam_z": "21.4"}}}
    res = PF.pick(base, cands, renders)
    assert res["a"][0] == "b4" and res["a"][1] == pytest.approx(0.42)
    assert res["b"][0] is None and res["c"][0] is None and res["d"][0] is None
    assert PF.roof({"ground_z": "20", "lane_z": "10"}) and not PF.roof({"ground_z": "10.2", "lane_z": "10"})


def _csv(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="") as f:
        wr = csv.DictWriter(f, list(rows[0]))
        wr.writeheader()
        wr.writerows(rows)


def test_candidates_score_and_pick_commands(tmp_path, monkeypatch, capsys):
    base = tmp_path / "rounds" / "rA" / "p"
    vs = [{"id": i, "source": "mapillary", "src_id": i, "kind": "mapillary", "lat": 52.0, "lon": 5.0, "heading": 90.0,
           "pitch": 0.0, "roll": 0.0, "hfov": 60.0, "width": 64, "height": 36, "height_m": 1.4, "projection": "pinhole",
           "src_heading": 90.0} for i in ("m1", "m2")]
    R.write_views(base / "views.csv", vs)
    (base / "run.json").write_text('{"photos": "/x"}')
    street = {"nom_real_road": "0.3", "nom_real_sidewalk": "0.1", "nom_real_sky": "0.2", "excluded": ""}
    _csv(base / "compare.csv", [dict(street, id="m1", spot_score="0.2", dino_global="0.05", al_miou_coarse="0.4",
                                     wall_share="0.3"),
                                dict(street, id="m2", spot_score="0.4", dino_global="0.3", al_miou_coarse="0.5",
                                     wall_share="0.3")])
    _csv(base / "pose.csv", [{"id": "m1", "heading_error": "4.5", "pitch_error": "-1.5", "at_edge": "0"},
                             {"id": "m2", "heading_error": "0", "pitch_error": "0", "at_edge": "0"}])
    out = tmp_path / "out"
    monkeypatch.setattr(sys, "argv", ["x", "candidates", "rA", "--root", str(tmp_path), "--offsets", "f4,b4",
                                      "--exclude", "", "--out", str(out)])
    RP.main()
    fz = R.read_views(out / "frozen" / "p" / "views.csv")
    assert [v["id"] for v in fz] == ["m1~b4", "m1~c0", "m1~f4"] and fz[1]["heading"] == 94.5
    assert R.read_views(out / "frozen" / "p" / "top" / "views.csv") == [] and (out / "frozen" / "p" / "run.json").exists()
    # rendered as round r75pose (as realism_score render makes it), then split per offset and compared
    src = tmp_path / "rounds" / "r75pose" / "p"
    R.write_views(src / "views.csv", fz)
    (src / "renders").mkdir(parents=True)
    for v in fz:
        (src / "renders" / f"{v['id']}.png").write_bytes(b"png")
    _csv(src / "renders.csv", [{"id": v["id"], "wide_hfov": "100", "ground_z": "1", "lane_z": "1"} for v in fz])
    ran = []
    monkeypatch.setattr("subprocess.run", lambda cmd, check=False: ran.append(cmd))
    monkeypatch.setattr(sys, "argv", ["x", "score", "rA", "--root", str(tmp_path), "--exclude", ""])
    RP.main()
    assert len(ran) == 3 and "--yaw-margin" in ran[0]
    d = tmp_path / "rounds" / "r75pose_b4" / "p"
    assert [v["id"] for v in R.read_views(d / "views.csv")] == ["m1"] and (d / "renders" / "m1.png").read_bytes() == b"png"
    assert (d / "run.json").read_text() == '{"photos": "/x"}'
    # compared: b4 shows the same scene, clearly better than the stated position and the control c0
    good = dict(street, dino_global="0.3", al_miou_coarse="0.5", wall_share="0.2")
    _csv(d / "compare.csv", [dict(good, id="m1", spot_score="0.35")])
    _csv(tmp_path / "rounds" / "r75pose_f4" / "p" / "compare.csv", [dict(good, id="m1", spot_score="0.21")])
    _csv(tmp_path / "rounds" / "r75pose_c0" / "p" / "compare.csv", [dict(good, id="m1", spot_score="0.25")])
    monkeypatch.setattr(sys, "argv", ["x", "pick", "rA", "--root", str(tmp_path), "--offsets", "f4,b4",
                                      "--exclude", ""])
    RP.main()
    fixed = {v["id"]: v for v in R.read_views(base / "views_posefit.csv")}
    assert fixed["m1"]["lon"] < 5.0 and fixed["m1"]["heading"] == 94.5 and fixed["m2"]["lon"] == 5.0
    assert "1 of 1 candidate views moved" in capsys.readouterr().out


def test_pick_control_is_the_reference_and_never_picked():
    good = {"dino_global": "0.3", "al_miou_coarse": "0.5", "wall_share": "0.2"}
    base = {"a": {"spot_score": "0.30"}, "b": {"spot_score": "0.30"}, "c": {"spot_score": "0.30"}}
    cands = {"f4": {"a": dict(good, spot_score="0.40"), "b": dict(good, spot_score="0.40"),
                    "c": dict(good, spot_score="0.40")},
             "c0": {"a": dict(good, spot_score="0.39"), "b": dict(good, spot_score="0.31")}}
    res = PF.pick(base, cands, control="c0")
    # a: the same-night control is as good (content or the wider search, not the move); b: the move did it;
    # c: no control rendered: against the base round
    assert res["a"][0] is None and res["b"][0] == "f4" and res["c"][0] == "f4"


def test_score_takes_the_refined_alignment_file(tmp_path, monkeypatch):
    import types

    import realism_score as S
    pilot = tmp_path / "pilot.yaml"
    pilot.write_text("places:\n- {name: p, role: train, experiment: experiments/b.yaml}\n")
    a, b = tmp_path / "rounds" / "rA" / "p", tmp_path / "rounds" / "rB" / "p"
    for d in (a, b):
        d.mkdir(parents=True)
    (a / "pose_align.csv").write_text("id,heading_error,pitch_error\nv1,4.5,-1.5\n")
    (b / "renders.csv").write_text("id\n")
    ran = []
    monkeypatch.setattr(S.subprocess, "run", lambda cmd, check=False: ran.append(cmd))
    monkeypatch.setattr(S, "_top_scores", lambda *a, **k: {})
    args = types.SimpleNamespace(pilot=str(pilot), root=str(tmp_path), round="rB", places=None, pairs_ref="ehv_centre",
                                 perceptual=False, device="cpu", again=False, align_from="rA", top_sets="top",
                                 model="m", random_pairs=True, align_csv="pose_align.csv")
    with pytest.raises(SystemExit, match="NOT SCORED"):      # the stand-in for compare writes no summary
        S.cmd_score(args)
    assert ran and ran[0][ran[0].index("--align-from") + 1] == str(a / "pose_align.csv")


def test_refine_with_several_renders_fits_one_turn_for_all():
    w, h, hfov = 320, 180, 90.0
    ww, wh, wf = R.wide_size(w, h, hfov, 12.0, 6.0)
    real = scene(w, h, hfov, yaw=6.0)
    v = {"width": w, "height": h, "hfov": hfov, "pitch": 0.0}

    def cut(render_yaw):        # a round whose render of the street sits render_yaw deg further right
        return PF.Cutter(v, ("photo", np.zeros((h, w, 3), np.uint8), TO_CS[real]),
                         np.zeros((wh, ww, 3), np.uint8), scene(ww, wh, wf, yaw=-render_yaw), wf)
    a, b = cut(0.0), cut(-3.0)
    ra, rb = PF.refine(a, 12.0, 6.0, step=1.5), PF.refine(b, 12.0, 6.0, step=1.5)
    joint = PF.refine([a, b], 12.0, 6.0, step=1.5)
    assert ra["heading_error"] == pytest.approx(6.0, abs=0.8) and rb["heading_error"] == pytest.approx(3.0, abs=0.8)
    assert 3.0 - 0.8 <= joint["heading_error"] <= 6.0 + 0.8
    assert PF.refine([a], 12.0, 6.0, step=1.5) == ra
