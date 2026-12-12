"""The street-level view set of the realism score (coupledcarla/streetset.py, realism_score.py freeze-street and the
street sets of render / score / compare / objects, realism_pick.py --set) on a synthetic street: no CARLA, no model,
no network."""
import csv
import json
import math
import sys
import types
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))

from coupledcarla import realism as R  # noqa: E402
from coupledcarla import streetset as S  # noqa: E402

pytest.importorskip("shapely")


def box(x0, y0, x1, y1):
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


def street():
    """A street along x (CARLA): carriageway |y| < 3, pavements 3..6 on both sides, a row of 15 m buildings beyond
    each, parked cars on the +y kerb and two benches on the +y pavement; a square (no lanes, no buildings) at
    x > 120."""
    fps = [(box(0, 6, 100, 30), 15.0), (box(0, -30, 100, -6), 15.0)]
    roads = [box(-10, -3, 120, 3)]
    walks = [box(-10, 3, 120, 6), box(-10, -6, 120, -3)]
    parked = [(x, 2.0) for x in range(10, 60, 6)]
    props = [(30.0, 5.0, "furniture"), (34.0, 5.0, "furniture"), (40.0, 5.0, "tree")]
    return S.Scene(fps, roads, walks, parked, props)


def test_where_kerb_and_facade():
    sc = street()
    assert sc.where(20, 4.5) == "pavement"
    assert sc.where(20, 2.0) == "kerb" and sc.where(20, 0.0) == "road"
    assert sc.where(20, 10) == "building"
    assert sc.where(150, 40) == "open"
    assert sc.kerb_m(20, 0.0) == pytest.approx(3.0)
    assert sc.kerb_m(20, 4.5) == pytest.approx(1.5)
    assert sc.facade_m(20, 4.5) == pytest.approx(1.5)
    assert math.isinf(sc.kerb_m(500, 500))
    d, h = sc.ray(20, 0, 90.0)            # CARLA yaw 90: +y
    assert d == pytest.approx(6.0) and h == 15.0
    assert math.isinf(sc.ray(20, 0, 0.0)[0]) or sc.ray(20, 0, 0.0)[0] > 79


def test_building_cover_and_fov():
    assert S.building_cover(math.inf, 10, 1.5, -20, 20) == 0.0
    assert S.building_cover(2.0, 30, 1.5, -10, 10) == pytest.approx(1.0)      # a tall wall 2 m away fills it
    far = S.building_cover(50.0, 10, 1.5, -20, 20)
    assert 0.0 < far < 0.3
    assert S.vfov_of(90, 768, 432) == pytest.approx(58.7, abs=0.1)
    m = S.in_view([(10, 0), (10, 11), (-5, 0), (30, 0)], (0, 0), 0.0, 90.0, far=25)
    assert m.tolist() == [True, False, False, False]


def test_pavement_view_beats_road_centre_and_walls_are_dropped():
    sc = street()
    along = sc.features(20, 4.5, 0.0, 70.0, 768, 576, 1.5)       # on the pavement, along the street
    assert along["where"] == "pavement" and along["parked"] >= 3 and along["props"] == 2
    assert S.geometry_ok(along) == ""
    centre = sc.features(20, 0.0, 0.0, 70.0, 768, 576, 2.2)      # a car-roof camera in the middle, along it
    assert S.geometry_score(along) > S.geometry_score(centre)
    wall = sc.features(20, 5.5, 90.0, 70.0, 768, 576, 1.5)       # facing the facade 0.5 m away
    assert wall["wall_mid"] > S.MAX_WALL_MID and S.geometry_ok(wall) == "frame mostly wall"
    inside = sc.features(20, 12.0, 0.0, 70.0, 768, 576, 1.5)
    assert S.geometry_ok(inside) == "camera inside a footprint"
    side = sc.features(20, 0.0, 10.0, 70.0, 768, 576, 2.2)      # a panorama's oblique cut along the kerb
    assert S.geometry_ok(side) == "" and S.street_class(side) == "side"
    square = sc.features(200, 60, 0.0, 70.0, 768, 576, 1.5)
    assert S.geometry_ok(square) == "nothing close in view"


def test_content_rules():
    ok = {"road": 0.2, "sidewalk": 0.15, "building": 0.35, "vehicle": 0.05, "sky": 0.15}
    assert S.content_ok(ok) == "" and S.content_ok(ok, 0.4) == ""
    assert S.content_ok(dict(ok, road=0.6)).startswith("mostly road")
    assert S.content_ok(dict(ok, sky=0.7)) == "mostly sky"
    assert S.content_ok(dict(ok, sidewalk=0.0, vehicle=0.01)) == "no pavement and no cars"
    assert S.content_ok(dict(ok, building=0.02, vehicle=0.03)) == "no building and no cars"
    assert S.content_ok(ok, 0.9).startswith("building share")
    assert S.content_score(ok) > S.content_score(dict(ok, sidewalk=0.0))


def test_lonlat_from_a_net_location(tmp_path):
    pytest.importorskip("pyproj")
    f = tmp_path / "geo.net.xml"
    f.write_text('<?xml version="1.0"?>\n<net><location netOffset="0.00,0.00" convBoundary="0,0,1,1" '
                 'projParameter="+proj=tmerc +lat_0=51.44 +lon_0=5.48 +k=1 +x_0=0 +y_0=0 +datum=WGS84 +units=m '
                 '+no_defs"/><edge id="a"/></net>\n')
    ll = S.LonLat(f)
    x, y = ll(51.44, 5.48)
    assert abs(x) < 1e-6 and abs(y) < 1e-6
    x, y = ll(51.441, 5.48)          # 111 m north: CARLA y is south
    assert abs(x) < 0.5 and y == pytest.approx(-111.3, abs=0.5)
    x, _ = ll(51.44, 5.481)
    assert x == pytest.approx(69.5, abs=0.5)


def test_scene_from_a_map_folder(tmp_path):
    (tmp_path / "buildings.json").write_text(json.dumps([{"h": 12, "p": box(0, 6, 50, 20)}, {"p": [[0, 0]]}]))
    (tmp_path / "parked.json").write_text(json.dumps({"slots": [[0, 10.0, 2.0, 0, 0, 0, 0.3, 6],
                                                                [1, 10.0, 2.0, 0, 0, 0, 0.3, 6, 1]]}))
    (tmp_path / "scenery.json").write_text(json.dumps({"items": [[0, 5.0, 4.0, 0, 0, 1, "lamp"],
                                                                 [0, 5.0, 4.0, 0, 0, 1, "tree"]]}))
    sc = S.Scene.from_map(tmp_path, log=lambda m: None)
    assert len(sc.fp) == 1 and sc.fh == [12.0] and len(sc.parked) == 1 and sc.prop_kinds == ["lamp"]
    assert sc.where(10, 10) == "building" and sc.where(10, 0) == "open"     # no map.xodr: no lanes


# ---------------------------------------------------------------- realism_score: selection and the set's commands

def view(vid, src, lat, lon, heading, kind="phone", projection="pinhole"):
    return {"id": vid, "source": "panoramax", "src_id": src, "kind": kind, "lat": lat, "lon": lon,
            "heading": heading, "pitch": 0.0, "roll": 0.0, "hfov": 70.0, "width": 768, "height": 576,
            "height_m": 1.5, "projection": projection, "src_heading": heading, "utc": "", "local_time":
            "2024-06-01 12:00", "sun_alt": 50, "url": "", "url_sd": "", "page": "", "licence": "CC BY-SA 4.0",
            "author": "a", "camera": "", "sequence": "", "accuracy_m": ""}


def test_geometry_step_and_pick():
    import realism_score as RS
    sc = street()
    # lat/lon stand for CARLA x, y here (to_xy: identity)
    cands = [view("p_along", "1", 20, 4.5, 90.0), view("p_wall", "2", 20, 5.5, 180.0),
             view("p_in", "3", 20, 12, 90.0), view("p_far", "4", 200, 60, 90.0)]
    kept, dropped = RS.street_geometry(cands, sc, lambda lat, lon: (lat, lon))
    assert [v["id"] for v, _, _ in kept] == ["p_along"]
    assert dropped == {"frame mostly wall": 1, "camera inside a footprint": 1, "nothing close in view": 1}
    scored = [(view(f"v{k}_{o}", str(k), 51.44 + k * 1e-4, 5.48, 90.0 + o), {}, 1.0 + 0.01 * o)
              for k in range(10) for o in (0, 45)]
    pick = RS.street_pick(scored, 4, 17)
    assert len(pick) == 4 and len({v["src_id"] for v in pick}) == 4
    assert all(v["id"].endswith("_45") for v in pick)       # a panorama's best cut only


def write_set(d, views):
    d.mkdir(parents=True, exist_ok=True)
    R.write_views(d / "views.csv", views)
    (d / "run.json").write_text(json.dumps({"photos": str(d / "photos")}))


def test_street_sets_are_told_from_topdown_sets(tmp_path):
    import realism_score as RS
    write_set(tmp_path / "street", [view("a", "1", 1, 1, 0)])
    write_set(tmp_path / "top150", [dict(view("t", "t", 1, 1, 0), kind="topdown")])
    assert RS.is_street_set(tmp_path / "street") and not RS.is_street_set(tmp_path / "top150")
    assert not RS.is_street_set(tmp_path / "none")


def test_render_renders_a_street_set_as_street_views(tmp_path, monkeypatch):
    import realism_score as RS
    fz = tmp_path / "frozen" / "town"
    write_set(fz, [view("a", "1", 1, 1, 0)])
    write_set(fz / "top", [dict(view("t", "t", 1, 1, 0), kind="topdown")])
    write_set(fz / "top150", [dict(view("t", "t", 1, 1, 0), kind="topdown")])
    write_set(fz / "street", [view("s", "2", 1, 1, 0)])
    (fz / "street" / "ATTRIBUTION.csv").write_text("id,author\ns,a\n")
    pilot = tmp_path / "pilot.yaml"
    pilot.write_text(json.dumps({"places": [{"name": "town", "role": "train", "experiment": "x.yaml"}]}))
    calls = []
    monkeypatch.setattr(RS.subprocess, "run",
                        lambda cmd, check=False: calls.append(cmd) or RS.subprocess.CompletedProcess(cmd, 0))
    RS.cmd_render(types.SimpleNamespace(pilot=str(pilot), root=str(tmp_path), round="rX", places=None, twins=False,
                                        port=2000, budget_min=40.0, top_sets="top,top150,street",
                                        extra=["--profile", "Dashcam", "--people"]))
    outs = [c[c.index("--out") + 1] for c in calls]
    st = next(c for c, o in zip(calls, outs) if o.endswith("street"))
    top = next(c for c, o in zip(calls, outs) if o.endswith("top150"))
    assert "--people" in st and "--yaw-margin" not in st and "--budget-min" in st
    assert "--people" not in top and "--yaw-margin" in top
    rnd = Path(next(o for o in outs if o.endswith("street"))).parent
    assert (rnd / "street" / "ATTRIBUTION.csv").exists() and (rnd / "street" / "views.csv").exists()


def compare_csv(d, ids, score):
    d.mkdir(parents=True, exist_ok=True)
    with (d / "compare.csv").open("w", newline="") as f:
        wr = csv.DictWriter(f, ["id", "heading_error", "pitch_error", "nom_real_road", "nom_real_sidewalk",
                                "nom_real_sky", "spot_score"])
        wr.writeheader()
        for i in ids:
            wr.writerow({"id": i, "heading_error": 0, "pitch_error": 0, "nom_real_road": 0.2,
                         "nom_real_sidewalk": 0.2, "nom_real_sky": 0.2, "spot_score": score})


def test_compare_on_a_street_set(tmp_path, capsys):
    import realism_score as RS
    for rnd, sc_main, sc_set in (("rA", 0.3, 0.30), ("rB", 0.3, 0.35)):
        compare_csv(tmp_path / "rounds" / rnd / "town", ["m1", "m2"], sc_main)
        compare_csv(tmp_path / "rounds" / rnd / "town" / "street", ["s1", "s2", "s3"], sc_set)
    pilot = tmp_path / "pilot.yaml"
    pilot.write_text(json.dumps({"places": [{"name": "town", "role": "train", "experiment": "x.yaml"}]}))
    base = dict(pilot=str(pilot), root=str(tmp_path), places=None, exclude="", a="rA", b="rB", out=None)
    RS.cmd_compare(types.SimpleNamespace(**base, set="street"))
    out = capsys.readouterr().out
    assert "(set street)" in out and "| town | 3 | +0.0500" in out
    assert (tmp_path / "rounds" / "rB" / "compare_rA_street.json").exists()
    RS.cmd_compare(types.SimpleNamespace(**base))          # no set: the street views, as before
    out = capsys.readouterr().out
    assert "| town | 2 | +0.0000" in out and (tmp_path / "rounds" / "rB" / "compare_rA.json").exists()


def test_freeze_street_and_render_arguments():
    import realism_score as RS
    old = sys.argv
    try:
        sys.argv = ["realism_score.py", "freeze-street", "--places", "shibuya", "--n", "30", "--maps", "/m"]
        seen = {}
        orig = RS.cmd_freeze_street
        RS.cmd_freeze_street = lambda a: seen.update(vars(a))
        try:
            RS.main()
        finally:
            RS.cmd_freeze_street = orig
    finally:
        sys.argv = old
    assert seen["n"] == 30 and seen["name"] == "street" and seen["maps"] == "/m" and seen["pool"] > 0


def test_pick_page_on_a_street_set(tmp_path):
    import realism_pick as P
    from test_realism_objects import make_round
    for rnd, people in (("rA", ()), ("rB", (0, 1))):
        d = make_round(tmp_path, rnd, "town", people)
        # the same round's street set: its own views and spots under <place>/street
        s = make_round(tmp_path / "st", rnd, "town", people)
        (d / "street").mkdir()
        for f in s.iterdir():
            if f.is_dir():
                (d / "street" / f.name).symlink_to(f)
            else:
                (d / "street" / f.name).write_bytes(f.read_bytes())
    out = tmp_path / "page"
    P.main(["page", "rA", "rB", "--places", "town", "--root", str(tmp_path), "--out", str(out), "--exclude", "",
            "--set", "street"])
    key = json.loads((out / "key.json").read_text())
    assert key["set"] == "street" and len(key["items"]) == 2
    assert all(it["set"] == "street" and "_street_" in it["photo"] for it in key["items"])
    assert all((out / it["left"]).exists() for it in key["items"])
    assert "street views" in (out / "index.html").read_text()


@pytest.mark.parametrize("photos", [True, False])
def test_score_scores_a_street_set_beside_the_street_views(tmp_path, monkeypatch, capsys, photos):
    import realism_check as RC
    import realism_score as RS
    pilot = tmp_path / "pilot.yaml"
    pilot.write_text(json.dumps({"places": [{"name": "town", "role": "train", "experiment": "x.yaml"}]}))
    root = tmp_path / "logs"
    fz = root / "frozen" / "town"
    ref = {"neighbour": {"n": 40, "spot_score": 0.5}, "random": {"n": 40, "spot_score": 0.3}}
    (fz / "street").mkdir(parents=True)
    (fz / "pairs_summary.json").write_text(json.dumps(ref))
    (fz / "street" / "run.json").write_text(json.dumps({"photos": "/scorer/photos"}))
    out = root / "rounds" / "r1" / "town"
    for d, xs, kind in ((out, [0.3, 0.32, 0.34], "phone"), (out / "street", [0.36, 0.4, 0.44], "phone"),
                        (out / "top150", [0.1], "topdown")):
        src = "twin" if d == out / "street" and not photos else "mapillary"      # twin: a pose without a photo
        R.write_views(d / "views.csv", [dict(view(f"v{k}", str(k), 1, 1, 0), kind=kind, source=src)
                                        for k in range(len(xs))])
        with (d / "compare.csv").open("w", newline="") as f:
            wr = csv.DictWriter(f, ["id", "spot_score", "excluded"])
            wr.writeheader()
            wr.writerows([{"id": f"v{k}", "spot_score": x, "excluded": ""} for k, x in enumerate(xs)])
        allv = {"n": len(xs), "spot_score": float(np.median(xs))}
        (d / "summary.json").write_text(json.dumps({"views": {"all": allv}, "map": {"score": 1, "differences": {}},
                                                    "real_vs_real": ref, "excluded": {},
                                                    "realism_index": RC.realism_index(allv, ref)}))
        (d / "renders.csv").write_text("id\n")
    tops = []
    monkeypatch.setattr(RS, "_top_scores", lambda p, fz_, out_, perc, sub="top": tops.append(sub) or {})
    RS.cmd_score(types.SimpleNamespace(pilot=str(pilot), root=str(root), round="r1", places=None,
                                       pairs_ref="ehv_centre", perceptual=False, device=None, again=False,
                                       align_from=None, top_sets="top,top150,street", model="m", random_pairs=True))
    s = json.loads((out / "score.json").read_text())
    assert s["street_index"]["spot_score"] == pytest.approx(0.1)
    if not photos:
        assert s["street"] == {"views_without_photo": 3} and "pick pages only" in capsys.readouterr().out
        return
    assert s["street"]["street_index"]["spot_score"] == pytest.approx(0.5)      # (0.4 - 0.3) / 0.2
    assert s["street"]["street"]["n"] == 3 and tops == ["top", "top150"]
    assert json.loads((out / "street" / "run.json").read_text())["photos"] == "/scorer/photos"
    assert (out / "street" / "pairs_summary.json").exists()
    assert "street (street level): index 0.5" in capsys.readouterr().out


def test_own_vehicle_at_the_bottom_rules_a_frame_out():
    car = R.GROUPS.index("vehicle")
    g = np.full((100, 160), R.GROUPS.index("building"), np.uint8)
    assert S.own_vehicle(g) == 0.0
    g[90:, :] = car                     # a car roof across the bottom
    assert S.own_vehicle(g) > 0.8
    ok = {"road": 0.2, "sidewalk": 0.15, "building": 0.35, "vehicle": 0.15, "sky": 0.15}
    assert S.content_ok(ok, own=S.own_vehicle(g)).startswith("the camera's own car")
    g3 = np.full((100, 160), R.GROUPS.index("road"), np.uint8)
    g3[92:, 20:140] = R.IGNORE          # a bike's handlebars and front wheel
    assert S.own_vehicle(g3) >= 0.4
    g2 = np.full((100, 160), R.GROUPS.index("road"), np.uint8)
    g2[60:95, 10:40] = car              # a parked car standing on the road: not the camera's
    assert S.own_vehicle(g2) < 0.2 and S.content_ok(ok, own=S.own_vehicle(g2)) == ""


def test_panorama_cuts_look_up_and_go_all_round():
    import realism_score as RS
    recs = [{"source": "mapillary", "src_id": "p1", "kind": "mly_pano", "projection": "equirect", "lat": 51.44,
             "lon": 5.48, "heading": 10.0, "pitch": 0.0, "time": "2024-06-01T12:00:00Z"},
            {"source": "panoramax", "src_id": "f1", "kind": "phone", "projection": "pinhole", "lat": 51.4402,
             "lon": 5.48, "heading": 90.0, "pitch": 0.0, "fov": 65, "width": 4000, "height": 3000,
             "time": "2024-06-01T12:00:00Z"}]
    vs = RS.street_candidates(recs, [51.43, 5.47, 51.45, 5.49], log=lambda m: None)
    pano = [v for v in vs if v["projection"] == "equirect"]
    assert len(pano) == len(S.PANO_OFFSETS) and all(v["pitch"] == S.PANO_PITCH for v in pano)
    assert sorted(round((v["heading"] - 10) % 360) for v in pano) == [int(o) for o in S.PANO_OFFSETS]
    assert [v["pitch"] for v in vs if v["projection"] == "pinhole"] == [0.0]


def test_sequence_speeds_tell_cars_from_walkers():
    def seq(name, step_m, dt_s, n=6):
        return [{"source": "mapillary", "sequence": name, "lat": 51.44 + k * step_m / 111320.0, "lon": 5.48,
                 "time": f"2024-06-01T12:00:{k * dt_s:02d}Z"} for k in range(n)]
    sp = S.sequence_speeds(seq("car", 15.0, 2) + seq("walk", 3.0, 2) + seq("short", 3.0, 2, n=3)
                           + [{"source": "x", "sequence": "", "lat": 1, "lon": 1, "time": "2024-06-01T12:00:00Z"}])
    assert sp[("mapillary", "car")] == pytest.approx(27.0, abs=0.5)
    assert sp[("mapillary", "walk")] == pytest.approx(5.4, abs=0.2)
    assert ("mapillary", "short") not in sp and len(sp) == 2
    ok = {"road": 0.2, "sidewalk": 0.15, "building": 0.35, "vehicle": 0.05, "sky": 0.15}
    assert S.content_ok(ok, ignored=0.4) == "people or bikes fill the frame"


def test_views_sampled_on_the_pavements():
    sc = street()
    poses = S.sample_views(sc, 6, seed=3, spacing=15.0)
    assert 3 <= len(poses) <= 6
    for x, y, yaw, f in poses:
        assert sc.where(x, y) in ("pavement", "kerb") and not S.geometry_ok(f)
    for (x0, y0, *_), (x1, y1, *_) in zip(poses, poses[1:]):
        assert math.hypot(x1 - x0, y1 - y0) >= 15.0
    assert all(x < 50 for x, *_ in S.sample_views(sc, 4, seed=3, inside=lambda x, y: x < 50))
    v = S.sampled_view(0, 51.44, 5.48, 0.0, "2024-06-21 13:00")
    assert v["source"] == "twin" and v["heading"] == 90.0 and v["url"] == ""      # CARLA yaw 0 = east


def test_lonlat_inverse(tmp_path):
    pytest.importorskip("pyproj")
    f = tmp_path / "geo.net.xml"
    f.write_text('<?xml version="1.0"?>\n<net><location netOffset="0.00,0.00" convBoundary="0,0,1,1" '
                 'projParameter="+proj=tmerc +lat_0=51.44 +lon_0=5.48 +k=1 +x_0=0 +y_0=0 +datum=WGS84 +units=m '
                 '+no_defs"/><edge id="a"/></net>\n')
    ll = S.LonLat(f)
    lat, lon = ll.inverse(*ll(51.4412, 5.4823))
    assert lat == pytest.approx(51.4412, abs=1e-7) and lon == pytest.approx(5.4823, abs=1e-7)


def test_pick_page_shows_two_renders_where_a_view_has_no_photo(tmp_path):
    from PIL import Image
    import realism_pick as P
    from test_realism_objects import make_round
    for rnd, shade in (("rA", 90), ("rB", 160)):
        d = make_round(tmp_path, rnd, "town")
        views = R.read_views(d / "views.csv")
        views.append(dict(S.sampled_view(0, 1.0, 1.0, 0.0, "2024-06-21 13:00"), width=120, height=90, hfov=60.0))
        R.write_views(d / "views.csv", views)
        (d / "renders").mkdir()
        Image.fromarray(np.full((120, 160, 3), shade, np.uint8)).save(d / "renders" / "twin_000.png")
        with (d / "renders.csv").open("w", newline="") as f:
            wr = csv.DictWriter(f, ["id", "wide_hfov"])
            wr.writeheader()
            wr.writerow({"id": "twin_000", "wide_hfov": 90.0})
    out = tmp_path / "page"
    P.main(["page", "rA", "rB", "--places", "town", "--root", str(tmp_path), "--out", str(out), "--exclude", ""])
    key = json.loads((out / "key.json").read_text())
    twin = [it for it in key["items"] if it["view"] == "twin_000"]
    assert len(twin) == 1 and twin[0]["photo"] == "" and twin[0]["credit"] == P.NO_PHOTO
    assert (out / twin[0]["left"]).exists() and (out / twin[0]["right"]).exists()
    assert {it["view"] for it in key["items"]} == {"twin_000"}        # the photo views' renders did not change


def test_a_photo_host_that_does_not_answer_is_skipped_for_the_second_url(monkeypatch, tmp_path):
    import realism_check as RC
    import realism_score as RS
    from PIL import Image
    asked = []
    monkeypatch.setattr(RS, "_host_answers", lambda host, timeout=4.0: host != "old.example.org")

    def real_image(v, out, sd=False):
        asked.append((v["id"], sd))
        f = tmp_path / f"{v['id']}.jpg"
        Image.fromarray(np.zeros((30, 40, 3), np.uint8)).save(f)
        return f
    monkeypatch.setattr(RC, "real_image", real_image)
    labels = lambda name, rgb, w: np.zeros(rgb.shape[:2], np.uint8)      # noqa: E731
    dead = set()
    for vid, host in (("a", "old.example.org"), ("b", "cdn.example.org")):
        v = dict(view(vid, vid, 1, 1, 0), url=f"https://{host}/{vid}.jpg", url_sd=f"https://cdn.example.org/{vid}")
        RS.street_photo_groups(v, tmp_path, labels, dead)
    assert asked == [("a", True), ("b", False)] and dead == {"old.example.org"}


def test_render_exits_1_when_a_set_failed(tmp_path, monkeypatch):
    # up to round 75 realism_score render exited 0 after a server time-out ended a set early (job73.sh logged
    # "render exit 0, 67 of 80"): a failed set now makes it exit 1, after the remaining sets were tried
    import realism_score as RS
    fz = tmp_path / "frozen" / "town"
    write_set(fz, [view("a", "1", 1, 1, 0)])
    write_set(fz / "top", [dict(view("t", "t", 1, 1, 0), kind="topdown")])
    pilot = tmp_path / "pilot.yaml"
    pilot.write_text(json.dumps({"places": [{"name": "town", "role": "train", "experiment": "x.yaml"}]}))
    calls = []

    def run(cmd, check=False):
        calls.append(cmd)
        return RS.subprocess.CompletedProcess(cmd, 1 if len(calls) == 1 else 0)
    monkeypatch.setattr(RS.subprocess, "run", run)
    args = types.SimpleNamespace(pilot=str(pilot), root=str(tmp_path), round="rX", places=None, twins=False,
                                 port=2000, budget_min=40.0, top_sets="top", extra=[])
    with pytest.raises(SystemExit) as e:
        RS.cmd_render(args)
    assert e.value.code == 1 and len(calls) == 2           # the top-down tiles still rendered
    calls.clear()
    monkeypatch.setattr(RS.subprocess, "run", lambda cmd, check=False: RS.subprocess.CompletedProcess(cmd, 0))
    RS.cmd_render(args)                                       # all went well: no exit


def canal_street():
    """street() with a canal along its -y side: water at y -40..-31 (beyond the -y buildings) and over the -y
    pavement's last metre at x 100..120 (a quay lane at the water's edge), level -1."""
    sc = street()
    water = [{"level": -1.0, "rings": [[list(p) for p in box(-10, -40, 120, -31)],
                                      [list(p) for p in box(100, -7, 120, -5)]]}]
    return S.Scene([(list(p.exterior.coords), h) for p, h in zip(sc.fp, sc.fh)],
                   [list(p.exterior.coords) for p in sc.roads], [list(p.exterior.coords) for p in sc.walks],
                   [], [], water)


def test_a_camera_over_the_water_is_dropped_but_a_quay_lane_over_it_is_not():
    sc = canal_street()
    assert sc.where(50, -35) == "water"
    assert sc.where(110, -5.5) == "pavement"         # the lane wins over the water polygon (a quay edge, a bridge)
    assert sc.where(150, -35) == "open" and sc.where(20, 4.5) == "pavement"
    f = sc.features(50, -35, 90.0, 70.0, 768, 576)
    assert S.geometry_ok(f) == "camera over water" and "near_share" not in f
    assert street().water is None and street().where(50, -35) == "open"
    import realism_score as RS
    cands = [view("p_canal", "1", 50, -35, 90.0), view("p_along", "2", 20, 4.5, 90.0)]
    kept, dropped = RS.street_geometry(cands, sc, lambda lat, lon: (lat, lon))
    assert [v["id"] for v, _, _ in kept] == ["p_along"] and dropped == {"camera over water": 1}


def test_scene_from_a_map_folder_reads_its_water(tmp_path):
    ring = [list(p) for p in box(0, -20, 50, -10)]
    (tmp_path / "scenery.json").write_text(json.dumps({"items": [], "water": [{"level": -1.0, "rings": [ring]}]}))
    sc = S.Scene.from_map(tmp_path, log=lambda m: None)
    assert sc.where(10, -15) == "water" and sc.where(10, 0) == "open"


def test_the_frozen_views_leave_out_photos_over_the_water(tmp_path, monkeypatch):
    import realism_score as RS
    (tmp_path / "geo.net.xml").write_text("<net/>")
    vs = [view("dry", "1", 0, 0, 90.0), view("wet", "2", 1, 1, 90.0)]
    assert RS.off_water(vs, tmp_path, log=lambda m: None) == vs          # no water: every view kept
    ring = [list(p) for p in box(0.5, 0.5, 2, 2)]
    (tmp_path / "scenery.json").write_text(json.dumps({"items": [], "water": [{"level": -1.0, "rings": [ring]}]}))

    class Ident:
        def __init__(self, net):
            pass

        def __call__(self, lat, lon):
            return lat, lon
    monkeypatch.setattr(S, "LonLat", Ident)
    said = []
    assert [v["id"] for v in RS.off_water(vs, tmp_path, log=said.append)] == ["dry"]
    assert "1 of 2 candidate views stand over the water" in said[0]
    (tmp_path / "geo.net.xml").unlink()
    assert RS.off_water(vs, tmp_path, log=said.append) == vs              # no positions: kept
