"""Held-out photos (coupledcarla/heldout.py, realism_score.py freeze-heldout / score-heldout) and the second measure
(coupledcarla/embedscore.py, realism_score.py embed, compare's embed part). No GPU, no server, no model download."""
import csv
import json
import sys
import types
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))

from coupledcarla import embedscore as E  # noqa: E402
from coupledcarla import heldout as H  # noqa: E402
from coupledcarla import realism as R  # noqa: E402
from test_realism import scene  # noqa: E402  (the synthetic street of the alignment tests)

LAT, LON = 51.448, 5.485
M_LAT, M_LON = 1 / 110540.0, 1 / (111320.0 * np.cos(np.radians(LAT)))


def view(vid="map_1", heading=90.0, seq="s0", utc="2026-06-01T12:00:00Z", source="mapillary", hfov=90.0):
    return {"id": vid, "source": source, "src_id": vid.split("_")[-1], "kind": "mapillary", "lat": LAT, "lon": LON,
            "heading": heading, "pitch": 0.0, "roll": 0.0, "hfov": hfov, "width": 768, "height": 432,
            "height_m": 1.4, "projection": "pinhole", "src_heading": heading, "utc": utc, "sequence": seq}


def rec(sid, dx=0.0, dy=0.0, heading=90.0, seq="s1", time="2025-05-02T11:00:00Z", pano=False, fov=60.0,
        kind=None, source="mapillary"):
    return {"source": source, "src_id": sid, "lat": LAT + dy * M_LAT, "lon": LON + dx * M_LON, "heading": heading,
            "pitch": 0.0, "roll": 0.0, "fov": None if pano else fov, "projection": "equirect" if pano else "pinhole",
            "kind": kind or ("mly_pano" if pano else "mapillary"), "width": 2048, "height": 1536, "time": time,
            "camera": "cam", "url": f"https://x/{sid}", "page": "", "licence": "CC BY-SA 4.0", "author": "a",
            "sequence": seq}


def test_candidates_keep_other_rides_of_the_same_spot_only():
    v = view()
    recs = [rec("near", dx=3), rec("far", dx=12), rec("sameseq", dx=1, seq="s0"),
            rec("sameday", dx=1, time="2026-06-01T15:00:00Z"), rec("night", dx=1, time="2025-12-01T23:00:00Z"),
            rec("turned", dx=1, heading=130.0), rec("used", dx=1), rec("action", dx=1, kind="action"),
            rec("usedseq", dx=1, seq="frozen_seq"), rec("pano", dy=2, heading=300.0, pano=True, seq="s2")]
    c = H.candidates([v], recs, used={"used"}, used_seqs={"frozen_seq"})
    got = [hv["src_id"] for _, hv in c["map_1"]]
    assert got == ["pano", "near"]                  # nearest first; the rest fail one rule each
    pano = c["map_1"][0][1]
    # a panorama is cut at the render's heading and frame; it keeps its own heading as src_heading
    assert pano["heading"] == 90.0 and pano["src_heading"] == 300.0 and pano["yaw_offset"] == 0.0
    assert (pano["width"], pano["height"], pano["hfov"]) == (768, 432, 90.0)
    assert pano["for_view"] == "map_1" and pano["dist_m"] == pytest.approx(2.0, abs=0.05)


def test_candidates_turn_and_wide_render_fit():
    v = view(heading=350.0)
    recs = [rec("r10", dx=1, heading=0.0, fov=60.0), rec("wide", dx=1, heading=5.0, fov=100.0, seq="s3")]
    c = H.candidates([v], recs, wide_hfov={"map_1": 60.0})
    hv = {x["src_id"]: x for _, x in c["map_1"]}
    assert hv["r10"]["yaw_offset"] == pytest.approx(10.0)      # across north: +10, not -350
    # a 60 deg render covers 50 of the 60 deg photo turned 10 deg (0.83), 65 of the 100 deg one turned 15 (0.65)
    assert H.cover(60.0, 10.0, 60.0) == pytest.approx(50 / 60) and "wide" not in hv


def test_compare_rounds_counts_rendered_views_not_photos():
    import realism_score as S
    a = {f"h{i}": {"id": f"h{i}", "spot_score": "0.3"} for i in range(4)}
    b = {f"h{i}": {"id": f"h{i}", "spot_score": str(0.3 + d)} for i, d in enumerate((0.04, 0.0, 0.0, 0.02))}
    r = S.compare_rounds(a, b, clusters={"h0": "v1", "h1": "v1", "h2": "v2", "h3": "v3"})
    assert r["views"]["n"] == 3 and r["views"]["photos"] == 4
    assert r["views"]["mean"] == pytest.approx((0.02 + 0.0 + 0.02) / 3)     # v1's two photos averaged first
    assert S.compare_rounds(a, b)["views"]["n"] == 4


def test_pick_one_per_view_no_photo_twice():
    a, b = view("map_a"), view("map_b")
    recs = [rec("p1", dx=1), rec("p2", dx=2, seq="s9")]
    picked = H.pick(H.candidates([a, b], recs), per_view=1)
    assert [(p["for_view"], p["src_id"]) for p in picked] == [("map_a", "p1"), ("map_b", "p2")]
    assert len({p["id"] for p in picked}) == 2


def test_views_round_trip_and_link_round(tmp_path):
    from PIL import Image
    held = tmp_path / "frozen" / "held"
    rnd = tmp_path / "round"
    (rnd / "renders").mkdir(parents=True)
    (rnd / "seg").mkdir()
    for vid in ("map_a", "map_b"):
        Image.fromarray(np.zeros((8, 8, 3), np.uint8)).save(rnd / "renders" / f"{vid}.png")
    Image.fromarray(np.zeros((8, 8), np.uint8)).save(rnd / "seg" / "render_map_a.png")
    (rnd / "renders.csv").write_text("id,wide_hfov,yaw\nmap_a,117.8,10\nmap_b,117.8,20\n")
    hv = H.pick(H.candidates([view("map_a"), view("map_c")], [rec("p1", dx=1, heading=95.0),
                                                                rec("p3", dx=1, seq="s7")]))
    hv[1]["for_view"] = "map_c"          # a view this round did not render
    H.write_views(held / "views.csv", hv)
    (held / "run.json").write_text(json.dumps({"photos": str(held), "map": "m"}))
    back = H.read_views(held / "views.csv")
    assert back[0]["yaw_offset"] == pytest.approx(5.0) and back[0]["for_view"] == "map_a"
    out = rnd / "heldout"
    assert H.link_round(held, rnd, out) == 1
    hid = back[0]["id"]
    assert (out / "renders" / f"{hid}.png").is_symlink() and (out / "seg" / f"render_{hid}.png").is_symlink()
    rows = list(csv.DictReader((out / "renders.csv").open()))
    assert rows == [{"id": hid, "wide_hfov": "117.8", "yaw": "10"}]
    assert json.loads((out / "run.json").read_text())["photos"] == str(held)    # the held-out photo folder
    assert H.link_round(held, rnd, out) == 1                                   # rebuilt in place


def test_view_metrics_searches_around_the_photos_turn():
    import realism_check as RC
    w, h, hfov = 320, 180, 60.0
    ww, wh, wf = R.wide_size(w, h, hfov, 15.0, 8.0)
    cs = {R.GROUPS.index(k): c for k, c in (("road", 0), ("sidewalk", 1), ("building", 2), ("vegetation", 8),
                                             ("sky", 10))}
    to_cs = np.vectorize(lambda g: cs[int(g)])
    wide = to_cs(scene(ww, wh, wf)).astype(np.uint8)
    photo = to_cs(scene(w, h, hfov, yaw=12.0)).astype(np.uint8)       # looks 12 deg right of the render
    rgb = np.zeros((h, w, 3), np.uint8)
    v = {"width": w, "height": h, "hfov": hfov, "yaw_offset": 12.0}
    m, *_ = RC.view_metrics(v, ("photo", rgb, photo), np.zeros((wh, ww, 3), np.uint8), wide, wf,
                            yaw_range=3.0, pitch_range=0.0)
    assert m["heading_error"] == pytest.approx(12.0) and m["al_miou_coarse"] > 0.98
    assert m["nom_miou_coarse"] > 0.98                             # the stated pose includes the turn
    m0, *_ = RC.view_metrics(dict(v, yaw_offset=0.0), ("photo", rgb, photo), np.zeros((wh, ww, 3), np.uint8), wide,
                             wf, yaw_range=3.0, pitch_range=0.0)
    assert m0["al_miou_coarse"] < 0.95                             # without it the search cannot reach the photo


# ---------------------------------------------------------------- the second measure

def _unit(x):
    x = np.asarray(x, float)
    return x / np.linalg.norm(x, axis=-1, keepdims=True)


def test_kid_unbiased_zero_and_positive_apart():
    rng = np.random.default_rng(0)
    a, b = _unit(rng.normal(size=(60, 16))), _unit(rng.normal(size=(60, 16)))
    far = _unit(rng.normal(size=(60, 16)) + 3.0)
    assert abs(E.kid(a, b)) < 0.01             # same distribution: about 0 (unbiased, may be slightly negative)
    assert E.kid(a, far) > 10 * abs(E.kid(a, b))


def test_kid_change_sign_and_interval():
    rng = np.random.default_rng(1)
    photos = _unit(rng.normal(size=(40, 8)))
    near = _unit(photos + 0.1 * rng.normal(size=photos.shape))
    off = _unit(photos + 0.1 * rng.normal(size=photos.shape) + 1.5)
    k, lo, hi = E.kid_change(off, near, photos, n=300)
    assert k < 0 and hi < 0                    # B (near the photos) better than A
    k2, lo2, hi2 = E.kid_change(near, near, photos, n=50)
    assert k2 == pytest.approx(0.0) and lo2 == pytest.approx(0.0)


def test_pairwise_floor_ceiling_index():
    e = {f"v{i}": _unit(np.eye(6)[i]) for i in range(6)}
    renders = {k: _unit(x + 0.5 * np.ones(6) / 6) for k, x in e.items()}
    held = {k: x for k, x in list(e.items())[:2]}            # identical second photos: ceiling 1
    cos = E.cosines(e, renders)
    flo = E.floor_cosines(e, renders, per=3)
    assert all(cos[k] > flo[k] for k in cos) and set(flo) == set(cos)
    s = E.summary(e, renders, held, others=None, ceiling=0.9)
    assert s["ceiling_from"] == "pooled" and s["ceiling"] == 0.9 and s["ceiling_n"] == 2
    assert s["index"] == pytest.approx((s["cos_mean"] - s["floor"]) / (0.9 - s["floor"]))
    assert E.scale_index(0.5, 0.6, 0.6) is None
    s2 = E.summary(e, renders, {k: e[k] for k in e}, others=list(renders.values()))
    assert s2["ceiling_n"] == 6 and s2["ceiling_from"] is None and s2["index"] is None     # 6 < MIN_CEILING
    assert "kid" in s2 and "kid_ceiling" in s2 and "kid_floor" in s2


def test_compare_embed_from_files(tmp_path):
    import realism_score as S
    rng = np.random.default_rng(2)
    ids = [f"map_{i}" for i in range(12)]
    photos = _unit(rng.normal(size=(12, 8)))
    root = tmp_path / "pilot"
    fz = root / "frozen" / "alpha"
    fz.mkdir(parents=True)
    E.save(fz / "embed_photos_siglip2-base-patch16-256.npz", ids, photos, E.MODEL)
    for rnd, noise in (("ra", 1.0), ("rb", 0.2)):
        d = root / "rounds" / rnd / "alpha"
        d.mkdir(parents=True)
        E.save(d / "embed_renders_siglip2-base-patch16-256.npz", ids,
               _unit(photos + noise * rng.normal(size=photos.shape)), E.MODEL)
    (root / "rounds" / "rb" / "alpha" / "embed_summary.json").write_text(json.dumps({"floor": 0.1, "ceiling": 0.6}))
    args = types.SimpleNamespace(a="ra", b="rb", root=str(root), set=None)
    r = S.compare_embed(args, "alpha")
    assert r["n"] == 12 and r["cos"]["mean"] > 0 and r["cos"]["ci95"][0] > 0 and r["kid"]["change"] < 0
    assert r["index_points"]["mean"] == pytest.approx(r["cos"]["mean"] / 0.5)
    assert S.compare_embed(types.SimpleNamespace(a="ra", b="rc", root=str(root), set=None), "alpha") is None


def test_embed_pair_cuts_the_render_at_the_stated_pose(tmp_path, monkeypatch):
    from PIL import Image
    import realism_check as RC
    import realism_score as S
    w, h, hfov = 64, 36, 60.0
    ww, wh, wf = R.wide_size(w, h, hfov, 15.0, 8.0)
    wide = np.zeros((wh, ww, 3), np.uint8)
    wide[:, ww // 2:] = 255                     # right half white
    wp = tmp_path / "wide.png"
    Image.fromarray(wide).save(wp)
    pp = tmp_path / "photo.jpg"
    Image.fromarray(np.full((h * 2, w * 2, 3), 99, np.uint8)).save(pp)
    monkeypatch.setattr(RC, "real_image", lambda v, out, sd=False: pp)
    v = {"id": "x", "source": "mapillary", "projection": "pinhole", "width": w, "height": h, "hfov": hfov,
         "heading": 0.0, "src_heading": 0.0, "yaw_offset": 10.0}
    photo, ren = S.embed_pair(v, tmp_path, wp, wf, None)
    assert photo.shape == (h, w, 3) and abs(int(photo.mean()) - 99) <= 1      # the photo scaled to the view
    assert ren.shape == (h, w, 3) and ren[:, w // 2:].mean() > 250 and ren.mean() > 160   # turned 10 deg right: more white
    _, ren0 = S.embed_pair(dict(v, yaw_offset=0.0), tmp_path, wp, wf, None)
    assert 100 < ren0.mean() < 155                                            # straight on: half and half


def test_used_ids_all_frozen_sets_but_the_held_out_ones(tmp_path):
    for sub, sid, seq in (("alpha", "1", "sa"), ("alpha/street", "2", "sb"), ("beta", "3", ""),
                          ("alpha/heldout", "9", "sz")):
        R.write_views(tmp_path / sub / "views.csv", [dict(view(f"map_{sid}"), src_id=sid, sequence=seq)])
    R.write_views(tmp_path / "beta" / "top" / "views.csv", [dict(view("top_00"), source="aerial", src_id="t")])
    ids, seqs = H.used_ids(tmp_path)
    assert ids == {"1", "2", "3"} and seqs == {"sa", "sb"}     # held-out and aerial tiles left out
