"""Street objects in the realism score (coupledcarla/objectscore.py, realism_score.py objects / compare) and the
side-by-side pick page (tools/realism_pick.py), on synthetic counts and images. No GPU, no model, no server."""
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

from coupledcarla import objectscore as O  # noqa: E402
from coupledcarla import realism as R  # noqa: E402

PIL = pytest.importorskip("PIL")


def row(vid, render, photo):
    r = {"id": vid}
    for c in O.NAMES:
        r[f"render_n_{c}"] = render.get(c, 0)
        r[f"photo_n_{c}"] = photo.get(c, 0)
    return r


def place_rows(render_of, n=30, seed=3):
    """n views with random photo counts; render_of(photo counts, k) -> the render's."""
    rng = np.random.default_rng(seed)
    out = []
    for k in range(n):
        ph = {c: int(rng.integers(0, 5)) for c in O.NAMES}
        out.append(row(f"v{k}", render_of(ph, k), ph))
    return out


# ---------------------------------------------------------------- arithmetic

def test_term_is_a_capped_symmetric_log_ratio():
    assert O.term(3, 3) == 0.0
    assert O.term(1, 0) == pytest.approx(math.log(2))
    assert O.term(0, 1) == O.term(1, 0)
    assert O.term(400, 0) == O.CAP          # 400 people where the photo has none costs no more than 10
    assert O.log_ratio(5, 1) > 0 > O.log_ratio(1, 5)


def test_distance_means_over_the_classes_both_sides_have():
    a = {"person": 1, "car": 3}
    b = {"person": 0, "car": 3, "tree": 9}
    assert O.distance(a, b) == pytest.approx(math.log(2) / 2)
    assert O.distance({}, b) is None


def test_random_reference_is_fixed_and_zero_for_identical_photos():
    same = {f"v{k}": {c: 2 for c in O.NAMES} for k in range(10)}
    ref = O.random_reference(same)
    assert ref["n"] == 10 * O.RANDOM_PER_VIEW and ref["distance"] == 0.0
    varied = {f"v{k}": {c: k % 4 for c in O.NAMES} for k in range(10)}
    assert O.random_reference(varied) == O.random_reference(varied)       # fixed seed
    assert O.random_reference(varied)["distance"] > 0


def test_summary_of_renders_with_the_photos_counts_is_perfect():
    rows = place_rows(lambda ph, k: dict(ph))
    s = O.summarise(rows)
    assert s["n"] == 30 and s["distance"] == 0.0 and s["index"] == pytest.approx(1.0)
    assert s["density"]["gap"] == 0.0 and s["density"]["index"] == pytest.approx(1.0)
    assert all(e["log_ratio"] == 0.0 for e in s["per_class"].values())


def test_density_zero_for_renders_without_objects_negative_for_too_many():
    empty = O.summarise(place_rows(lambda ph, k: {}))
    assert empty["density"]["index"] == pytest.approx(0.0)
    assert all(e["bias"] < 0 for e in empty["density"]["per_class"].values())
    many = O.summarise(place_rows(lambda ph, k: {c: v + 12 for c, v in ph.items()}))
    assert many["density"]["index"] < 0
    assert all(e["bias"] > 0 for e in many["density"]["per_class"].values())
    lo, hi = many["density"]["index_ci95"]
    assert lo <= many["density"]["index"] <= hi


def test_density_sees_people_added_in_other_views_than_the_photos():
    """People are where they happen to be: renders with people in the wrong views get no better per view, but the
    place's density of people does."""
    def render(ph, k):
        r = {c: v for c, v in ph.items() if c != "person"}
        r["person"] = 0
        return r

    def with_people(ph, k):
        r = render(ph, k)
        r["person"] = ph["person"] if k % 2 == 0 else 0
        return r
    a, b = place_rows(render), place_rows(with_people)
    res = O.compare(a, b)
    assert res["n"] == 30
    assert res["density"]["index_change"] > 0
    assert res["density"]["per_class"]["person"]["abs_change"] < 0
    assert res["density"]["per_class"]["person"]["abs_change_ci95"][1] < 0
    assert res["per_class"]["person"]["render_b"] > res["per_class"]["person"]["render_a"]


def test_compare_closer_renders_give_positive_index_points_and_excluded_views_drop_out():
    a = place_rows(lambda ph, k: {c: v + 3 for c, v in ph.items()})
    b = place_rows(lambda ph, k: dict(ph))
    res = O.compare(a, b, excluded={"v0", "v1"})
    assert res["n"] == 28
    assert res["change"] < 0 and res["ci95"][1] < 0
    assert res["index_points"]["mean"] > 0
    assert O.compare(a, a)["change"] == 0.0


def test_rows_with_missing_counts_are_left_out():
    rows = place_rows(lambda ph, k: dict(ph), n=5)
    rows[0] = {"id": "v0", "render_n_person": ""}
    assert O.summarise(rows)["n"] == 4


# ---------------------------------------------------------------- boxes and areas

def test_keep_boxes_thresholds_merges_and_drops_the_bonnet():
    w, h = 400, 300
    dets = [("person", 0.9, (10, 10, 30, 60)), ("person", 0.8, (11, 11, 31, 61)),      # one person, twice
            ("person", 0.1, (100, 10, 120, 60)),                                          # under the minimum
            ("car", 0.9, (0, 250, 300, 300)),                                             # the photo's own bonnet
            ("car", 0.9, (200, 150, 260, 190)), ("tree", 0.6, (300, 0, 390, 200))]
    kept = O.keep_boxes(dets, w, h)
    n = O.count(kept)
    assert n["person"] == 1 and n["car"] == 1 and n["tree"] == 1 and n["pole"] == 0
    assert set(n) == set(O.NAMES)


def test_nms_keeps_separate_boxes():
    assert sorted(O.nms([(0, 0, 10, 10), (20, 20, 30, 30), (1, 1, 10, 10)], [0.5, 0.6, 0.4])) == [0, 1]


def test_areas_from_cityscapes_ids():
    lab = np.zeros((10, 10), np.uint8)
    lab[:2] = R.CITYSCAPES.index("person")
    lab[2:3] = R.CITYSCAPES.index("rider")
    lab[5:] = R.CITYSCAPES.index("vegetation")
    a = O.areas(lab)
    assert a["person"] == pytest.approx(0.2) and a["cyclist"] == pytest.approx(0.1)
    assert a["tree"] == pytest.approx(0.5) and "furniture" not in a


def test_prompts_id_ignores_minimum_scores():
    other = {c: (p, 0.99) for c, (p, _) in O.CLASSES.items()}
    assert O.prompts_id(other) == O.prompts_id()
    assert O.prompts_id({"person": (["a man"], 0.3)}) != O.prompts_id()


# ---------------------------------------------------------------- a round on disk

W, H = 64, 48


def spot(path, photo_val, render_val, person_box=None):
    """A spot image as realism_check compare writes it: photo | render on top (the layouts below)."""
    from PIL import Image
    im = np.full((2 * H + 40, 2 * W + 4, 3), 255, np.uint8)
    im[:H, :W] = photo_val
    im[:H, W + 4:2 * W + 4] = render_val
    if person_box:
        y0, y1, x0, x1 = person_box
        im[y0:y1, W + 4 + x0:W + 4 + x1] = 0
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray(im).save(path, quality=95)


def make_round(root, rnd, place, people_in=(), n=6):
    d = Path(root) / "rounds" / rnd / place
    views = []
    for k in range(n):
        vid = f"map_{k}"
        views.append({"id": vid, "source": "mapillary", "src_id": str(k), "kind": "mapillary", "lat": 1, "lon": 1,
                      "heading": 0, "pitch": 0, "roll": 0, "hfov": 90, "width": W, "height": H, "projection": "pinhole",
                      "height_m": 0, "src_heading": 0,
                      "licence": "CC BY-SA 4.0", "author": f"author{k}", "page": f"https://example.org/{k}"})
        spot(d / "spots" / f"{vid}.jpg", 120, 90, (10, 40, 20, 30) if k in people_in else None)
    R.write_views(d / "views.csv", views)
    with (d / "compare.csv").open("w", newline="") as f:
        wr = csv.DictWriter(f, ["id", "heading_error", "pitch_error", "nom_real_road", "nom_real_sidewalk",
                                "nom_real_sky", "spot_score"])
        wr.writeheader()
        for k, v in enumerate(views):     # the last view is a wall: no ground, no sky
            wall = k == n - 1
            wr.writerow({"id": v["id"], "heading_error": 1.0, "pitch_error": 0.0,
                         "nom_real_road": 0.0 if wall else 0.3, "nom_real_sidewalk": 0.0 if wall else 0.1,
                         "nom_real_sky": 0.0 if wall else 0.2, "spot_score": 0.3})
    with (d / "ATTRIBUTION.csv").open("w", newline="") as f:
        wr = csv.writer(f)
        wr.writerow(["id", "source", "author", "licence", "page"])
        for v in views:
            wr.writerow([v["id"], v["source"], v["author"], v["licence"], v["page"]])
    return d


class FakeDetector:
    """A dark block in the image is a person; the photo (grey 120) has one person in each view."""

    def __init__(self):
        self.calls = 0

    def __call__(self, rgb):
        self.calls += 1
        out = []
        if rgb.mean() > 110:        # the photo side
            out.append(("person", 0.9, (1.0, 1.0, 9.0, 30.0)))
        if (rgb.mean(2) < 30).sum() > 50:
            out.append(("person", 0.9, (20.0, 10.0, 30.0, 40.0)))
        return out


def test_objects_rows_and_photo_cache(tmp_path):
    import realism_score as RS
    d = make_round(tmp_path, "rA", "town", people_in=(0, 1, 2))
    views = {v["id"]: v for v in R.read_views(d / "views.csv")}
    cmp_rows = RS._rows(d / "compare.csv")
    det, cache = FakeDetector(), {}
    rows, dets = RS.objects_rows(d, views, cmp_rows, det, lambda im: None, cache)
    assert len(rows) == 6 and det.calls == 12 and len(cache) == 6
    by = {r["id"]: r for r in rows}
    assert by["map_0"]["render_n_person"] == 1 and by["map_4"]["render_n_person"] == 0
    assert all(r["photo_n_person"] == 1 for r in rows)
    # another round with the same alignment: the photos come from the cache
    det2 = FakeDetector()
    RS.objects_rows(d, views, cmp_rows, det2, lambda im: None, cache)
    assert det2.calls == 6


def test_objects_and_compare_commands(tmp_path, monkeypatch, capsys):
    import realism_score as RS
    for rnd, people in (("rA", ()), ("rB", (0, 1, 2, 3))):
        make_round(tmp_path, rnd, "town", people)
    (tmp_path / "frozen" / "town").mkdir(parents=True)
    pilot = tmp_path / "pilot.yaml"
    pilot.write_text(json.dumps({"places": [{"name": "town", "role": "train", "experiment": "x.yaml"}]}))
    monkeypatch.setattr(O, "Detector", lambda *a, **k: FakeDetector())
    base = types.SimpleNamespace(pilot=str(pilot), root=str(tmp_path), places=None, exclude="", areas=False,
                                 detector="fake/det", model="none", device="cpu", again=False)
    for rnd in ("rA", "rB"):
        RS.cmd_objects(types.SimpleNamespace(**{**vars(base), "round": rnd}))
    out = capsys.readouterr().out
    assert "town: 5 views" in out          # the wall left out
    s = json.loads((tmp_path / "rounds" / "rB" / "town" / "objects_summary.json").read_text())
    assert s["per_class"]["person"]["render"] == pytest.approx(0.8)
    assert list((tmp_path / "frozen" / "town").glob("objects_photo_fake_det_*.json"))
    RS.cmd_compare(types.SimpleNamespace(pilot=str(pilot), root=str(tmp_path), places=None, exclude="",
                                         a="rA", b="rB", out=str(tmp_path / "cmp.json")))
    out = capsys.readouterr().out
    assert "street objects" in out and "| town | 5 (4) |" in out
    res = json.loads((tmp_path / "cmp.json").read_text())["places"]["town"]["objects"]
    assert res["density"]["index_change"] > 0               # one person per photo: B's people bring it closer
    assert res["changed"]["n"] == 4


# ---------------------------------------------------------------- the pick page

def test_pick_views_and_balanced_sides():
    import realism_pick as P
    ids = P.pick_views({f"v{k}": 1 for k in range(50)}, {f"v{k}": 1 for k in range(45)}, {"v3"}, max_n=20)
    assert len(ids) == 20 and "v3" not in ids and all(int(i[1:]) < 45 for i in ids)
    assert ids == P.pick_views({f"v{k}": 1 for k in range(50)}, {f"v{k}": 1 for k in range(45)}, {"v3"}, max_n=20)
    s = P.sides(21)
    assert len(s) == 21 and abs(sum(s) - 10.5) <= 0.5
    assert P.pick_views({"a": 1, "b": 1}, {"a": 1, "b": 1}, set(), changed=["b"]) == ["b"]


def test_pick_page_from_two_rounds(tmp_path):
    import realism_pick as P
    make_round(tmp_path, "rA", "town")
    make_round(tmp_path, "rB", "town", people_in=(0, 1, 2))
    out = tmp_path / "page"
    P.main(["page", "rA", "rB", "--places", "town", "--root", str(tmp_path), "--out", str(out), "--exclude", ""])
    key = json.loads((out / "key.json").read_text())
    items = key["items"]
    assert len(items) == 3                                   # only the views whose renders differ; no wall
    assert key["places"]["town"]["unchanged"] == 2 and key["places"]["town"]["excluded"] == 1
    for it in items:
        assert {it["left_round"], it["right_round"]} == {"rA", "rB"}
        assert it["credit"].startswith("Photo: author") and "CC BY-SA 4.0" in it["credit"]
        for k in ("photo", "left", "right"):
            assert (out / it[k]).exists()
    page = (out / "index.html").read_text()
    assert "localStorage" in page and "Download CSV" in page and "CC BY-SA 4.0" in page
    assert json.dumps(items[0]["view"]) in page
    P.main(["page", "rA", "rB", "--places", "town", "--root", str(tmp_path), "--out", str(tmp_path / "all"),
            "--exclude", "", "--all"])
    assert len(json.loads((tmp_path / "all" / "key.json").read_text())["items"]) == 5


def test_wilson_sign_test_and_tally(tmp_path, capsys):
    import realism_pick as P
    p, lo, hi = P.wilson(8, 10)
    assert p == 0.8 and 0.44 < lo < 0.5 and 0.94 < hi < 0.97
    assert P.wilson(0, 0) == (None, None, None)
    assert P.sign_test(5, 10) == 1.0 and P.sign_test(10, 10) == pytest.approx(2 / 1024)
    f = tmp_path / "picks.csv"
    with f.open("w", newline="") as fh:
        wr = csv.writer(fh)
        wr.writerow(["page", "place", "view", "left_round", "right_round", "choice", "picked_round", "time_utc"])
        for k in range(8):
            wr.writerow(["rA_vs_rB", "town", f"v{k}", "rA", "rB", "right", "rB", "t"])
        wr.writerow(["rA_vs_rB", "town", "v8", "rA", "rB", "left", "rA", "t"])
        wr.writerow(["rA_vs_rB", "city", "v9", "rB", "rA", "same", "", "t"])
        wr.writerow(["rA_vs_rB", "town", "v0", "rA", "rB", "left", "rA", "t2"])     # changed its mind
    res = P.tally(P.read_picks([f]))
    assert res["town"]["n"] == 9 and res["town"]["b_wins"] == 7 and res["town"]["b"] == "rB"
    assert res["city"]["n"] == 0 and res["city"]["same"] == 1
    assert res["all"]["n"] == 9
    P.main(["tally", str(f)])
    assert "| town | 9 | 7 | 2 | 0 | 0 |" in capsys.readouterr().out


def test_mismatched_views_left_out_and_counted(tmp_path, capsys):
    import realism_pick as P
    assert P.mismatched({"pose_suspect": "1"}) == ["pose"]
    assert P.mismatched({"dino_global": "0.05", "al_miou_coarse": "0.1", "wall_share": "0.9"}) == \
        ["dino", "layout", "wall"]
    assert P.mismatched({"dino_global": "0.3", "al_miou_coarse": "0.4", "wall_share": "0.5"}) == []
    assert P.mismatched({"dino_global": "nan", "pose_suspect": ""}) == [] and P.mismatched(None) == []
    assert P.mismatched({"wall_share": "0.65"}, max_wall=0.6) == ["wall"]
    make_round(tmp_path, "rA", "town")
    make_round(tmp_path, "rB", "town", people_in=(0, 1, 2))
    cmp = tmp_path / "rounds" / "rB" / "town" / "compare.csv"
    rows = list(csv.DictReader(cmp.open(newline="")))
    shown = [r["id"] for r in rows][:5]
    for r in rows:
        r["pose_suspect"] = "1" if r["id"] == shown[0] else ""
    with cmp.open("w", newline="") as fh:
        wr = csv.DictWriter(fh, fieldnames=list(rows[0]))
        wr.writeheader()
        wr.writerows(rows)
    out = tmp_path / "page"
    P.main(["page", "rA", "rB", "--places", "town", "--root", str(tmp_path), "--out", str(out), "--exclude", "",
            "--all"])
    key = json.loads((out / "key.json").read_text())
    assert shown[0] not in {it["view"] for it in key["items"]} and key["places"]["town"]["mismatch"] == 1
    assert "photo doesn't match" in (out / "index.html").read_text()
    P.main(["page", "rA", "rB", "--places", "town", "--root", str(tmp_path), "--out", str(tmp_path / "keep"),
            "--exclude", "", "--all", "--keep-mismatch"])
    assert shown[0] in {it["view"] for it in json.loads((tmp_path / "keep" / "key.json").read_text())["items"]}
    f = tmp_path / "picks.csv"
    with f.open("w", newline="") as fh:
        wr = csv.writer(fh)
        wr.writerow(["page", "place", "view", "left_round", "right_round", "choice", "picked_round", "time_utc"])
        wr.writerow(["rA_vs_rB", "town", "v1", "rA", "rB", "right", "rB", "t"])
        wr.writerow(["rA_vs_rB", "town", "v2", "rA", "rB", "mismatch", "", "t"])
    res = P.tally(P.read_picks([f]))
    assert res["town"]["n"] == 1 and res["town"]["mismatch"] == 1
