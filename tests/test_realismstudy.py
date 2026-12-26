"""The online "photo or simulation?" study (coupledcarla/realismstudy.py, tools/realism_study.py): the build and what
it may not give away, the participant plan (Python and the page's JavaScript), and the analysis on simulated answers.
Images are tiny generated JPEGs; no network, no browser."""
import csv
import json
import random
import re
import shutil
import subprocess
import sys
from collections import Counter
from pathlib import Path

import numpy as np
import pytest
from PIL import Image

from coupledcarla import realismstudy as RS

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
import realism_study as cli  # noqa: E402

PLACES = ("zzplace_north", "zzplace_south")
ROUNDS = ("rnd_alpha", "rnd_beta")
SMALL = {"block1_trials": 10, "block2_trials": 8, "practice_trials": 2, "lists": 4}


def jpeg(path, colour, size=(80, 45), exif=False):
    path.parent.mkdir(parents=True, exist_ok=True)
    a = np.zeros((size[1], size[0], 3), np.uint8)
    a[:] = colour
    a[::7, :] = 255 - a[0, 0]
    kw = {}
    if exif:
        e = Image.Exif()
        e[0x013B] = "SecretAuthor"
        kw["exif"] = e
    Image.fromarray(a).save(path, **kw)


def pick_page(folder, ids, rounds=ROUNDS, photo=True):
    """A folder like tools/realism_pick.py page's."""
    items = []
    for i in ids:
        place = PLACES[i % 2]
        names = {k: f"img/{place}_orig{i}_{k}.jpg" for k in ("p", "a", "b")}
        jpeg(folder / names["p"], (10 + i, 100, 50), size=(96, 54), exif=True)
        jpeg(folder / names["a"], (200, 10 + i, 50))
        jpeg(folder / names["b"], (50, 200, 10 + i))
        items.append({"place": place, "view": f"origview{i}", "photo": names["p"] if photo else "",
                      "left": names["a"], "right": names["b"], "left_round": rounds[0], "right_round": rounds[1],
                      "credit": f"Photo: author{i}, CC BY-SA 4.0, via somewhere",
                      "page": f"https://example.org/{i}"})
    (folder / "key.json").write_text(json.dumps({"page": "x", "items": items}))
    return folder


def config(tmp_path, **kw):
    cfg = RS.load_config()
    cfg.update(SMALL)
    cfg.update(kw)
    return cfg


def do_build(tmp_path, n=30, out="out", folders=None, **kw):
    folders = folders or [pick_page(tmp_path / "pick", range(n))]
    cfg = kw.pop("cfg", None) or config(tmp_path)
    kw.setdefault("seed", 3)
    kw.setdefault("width", 96)
    summary = RS.build(tmp_path / out, folders, config=cfg, **kw)
    return summary, *RS.load_site(tmp_path / out)


@pytest.fixture(scope="module")
def built(tmp_path_factory):
    d = tmp_path_factory.mktemp("study")
    summary, study, key = do_build(d, n=36)
    return d / "out", summary, study, key


@pytest.fixture(scope="module")
def answers(built):
    _, _, study, key = built
    return RS.simulate_answers(study, key, n=80, dprime=1.2, prefer={"rnd_beta": 0.75}, seed=5)


# ---------------------------------------------------------------- build

def test_nothing_in_site_says_what_an_image_is(built):
    out, *_ = built
    secrets_ = ["rnd_alpha", "rnd_beta", "zzplace", "origview", "orig", "_p.jpg", "author", "example.org"]
    files = list((out / "site").rglob("*"))
    for f in files:
        assert not any(s in f.name for s in secrets_)
        if f.suffix in (".json", ".html"):
            text = f.read_text()
            for s in secrets_:
                assert s not in text, (f.name, s)
    for f in (out / "site" / "img").iterdir():
        assert re.fullmatch(r"[0-9a-f]{12}\.jpg", f.name)
    study = json.loads((out / "site" / "study.json").read_text())
    assert not re.search(r"photo(?!graph)|render", json.dumps(study["lists"]))


def test_key_and_credits_are_outside_the_site(built):
    out, *_ = built
    assert (out / "private" / "key.json").exists() and (out / "private" / "credits.html").exists()
    assert not list((out / "site").rglob("key.json")) and not list((out / "site").rglob("credits.html"))
    assert "author3" in (out / "private" / "credits.html").read_text()


def test_images_have_one_size_and_no_metadata(built):
    out, *_ = built
    for f in (out / "site" / "img").iterdir():
        with Image.open(f) as im:
            assert im.size == (96, 64)
            assert not im.getexif() and "icc_profile" not in im.info
        assert b"SecretAuthor" not in f.read_bytes()


def test_block2_uses_its_own_files(built):
    *_, study, _ = built
    single = {t["img"] for ls in study["lists"] for k in ("practice", "instructed", "block1") for t in ls[k]}
    two = {n for ls in study["lists"] for k in ("block2", "b2extra") for t in ls[k] for n in [t["top"], *t["lower"]]}
    assert not single & two


def test_width_aspect_and_crop_bottom(tmp_path):
    src = tmp_path / "s.jpg"
    a = np.zeros((100, 200, 3), np.uint8)
    a[80:] = 255                                   # the bonnet
    Image.fromarray(a).save(src, quality=100)
    v = {"photo": src, "renders": {"r": src}}
    ims, small = RS.view_images(v, 120, 16 / 9, 0.2)
    assert ims["photo"].size == (120, 68) and np.asarray(ims["photo"]).max() < 60
    assert small == round(80 * 16 / 9)


def test_a_sharper_photo_is_brought_to_the_renders_resolution(tmp_path):
    rng = np.random.default_rng(0)
    big, little = tmp_path / "big.png", tmp_path / "little.png"
    Image.fromarray(rng.integers(0, 255, (300, 450, 3), dtype=np.uint8)).save(big)
    Image.fromarray(np.zeros((100, 150, 3), np.uint8)).save(little)
    ims, small = RS.view_images({"photo": big, "renders": {"r": little}}, 450, 1.5, 0)
    assert small == 150
    assert np.asarray(ims["photo"], float).std() < 0.6 * np.asarray(Image.open(big), float).std()


def test_refuses_a_folder_in_the_repository(tmp_path):
    pick = pick_page(tmp_path / "pick", range(8))
    target = ROOT / "no_such_study_output"
    with pytest.raises(ValueError, match="inside the repository"):
        RS.build(target, [pick])
    assert not target.exists()
    assert RS.inside_repo(ROOT / "docs") and not RS.inside_repo(tmp_path)


def test_same_seed_same_build_other_seed_other_names(tmp_path):
    pick = pick_page(tmp_path / "pick", range(12))
    snap = []
    for out, seed in (("a", 7), ("b", 7), ("c", 8)):
        do_build(tmp_path, folders=[pick], out=out, seed=seed)
        snap.append({str(p.relative_to(tmp_path / out)): p.read_bytes()
                     for p in sorted((tmp_path / out).rglob("*")) if p.is_file()})
    assert snap[0] == snap[1]
    assert set(snap[0]) != set(snap[2])


def test_rebuild_leaves_no_old_images(tmp_path):
    pick = pick_page(tmp_path / "pick", range(12))
    do_build(tmp_path, folders=[pick], seed=1)
    _, _, key = do_build(tmp_path, folders=[pick], seed=2)
    assert {p.name for p in (tmp_path / "out" / "site" / "img").iterdir()} == set(key["images"])


def test_two_inputs_are_merged_and_exclusions_left_out(tmp_path):
    a = pick_page(tmp_path / "a", range(10))
    b = pick_page(tmp_path / "b", range(4, 14), rounds=("rnd_beta", "rnd_gamma"))
    ex = tmp_path / "exclude.txt"
    ex.write_text("zzplace_north/origview0   # a bonnet\n\nzzplace_south/origview5\n")
    summary, _, key = do_build(tmp_path, folders=[a, b], exclude=ex)
    assert summary["views"] == 12 and summary["skipped"]["excluded"] == 2
    rounds = {v["view"]: v["rounds"] for v in key["views"]}
    assert rounds["origview6"] == ["rnd_alpha", "rnd_beta", "rnd_gamma"]
    assert rounds["origview12"] == ["rnd_beta", "rnd_gamma"] and "origview0" not in rounds


def test_items_file_input_and_views_without_photo(tmp_path):
    for i in range(8):
        jpeg(tmp_path / "in" / f"p{i}.jpg", (i, 2, 3))
        jpeg(tmp_path / "in" / f"r{i}.jpg", (3, i, 3))
    items = [{"place": "a", "view": str(i), "photo": f"p{i}.jpg" if i else "", "renders": {"only": f"r{i}.jpg"}}
             for i in range(8)]
    (tmp_path / "in" / "items.json").write_text(json.dumps(items))
    summary = RS.build(tmp_path / "o", items_file=tmp_path / "in" / "items.json", width=80, seed=1,
                       config=config(tmp_path))
    study, _ = RS.load_site(tmp_path / "o")
    assert summary["views"] == 7 and summary["skipped"]["no_photo"] == 1
    assert summary["quota"]["block2"] == 0 and all(not ls["block2"] + ls["b2extra"] for ls in study["lists"])
    assert RS.participant_plan(study, 0, random.Random(1))["block2"] == []


def test_config_override_and_unknown_setting(tmp_path):
    (tmp_path / "c.yaml").write_text('contact: "the lab"\ntexts: {left: "L"}\n')
    cfg = RS.load_config(tmp_path / "c.yaml")
    assert cfg["contact"] == "the lab" and cfg["texts"]["left"] == "L" and cfg["texts"]["right"] == "Right"
    (tmp_path / "d.yaml").write_text("block1_trails: 3\n")
    with pytest.raises(ValueError, match="block1_trails"):
        RS.load_config(tmp_path / "d.yaml")


def test_page_is_self_contained(built):
    out, *_ = built
    page = (out / "site" / "index.html").read_text()
    assert not re.search(r"https?://", page)
    assert "<script src" not in page and "@import" not in page and "document.cookie" not in page
    assert "<name and email of the researcher>" not in page.split("const STUDY")[0]
    assert 'alt: "street view"' in page


def test_yaml_urls_reach_the_page_only_from_the_yaml(tmp_path):
    cfg = config(tmp_path, submit_url="https://collect.example/post")
    do_build(tmp_path, n=8, cfg=cfg)
    page = (tmp_path / "out" / "site" / "index.html").read_text()
    assert set(re.findall(r"https?://[^\"' <]+", page)) == {"https://collect.example/post"}


# ---------------------------------------------------------------- lists and plan

def check_plan(plan, study, key, list_no):
    images, ls = key["images"], study["lists"][list_no]
    main = [t for t in plan["block1"] if t["kind"] == "main"]
    views1 = [t["view"] for t in main + plan["practice"] + [t for t in plan["block1"] if t["kind"] == "instructed"]]
    assert len(views1) == len(set(views1))
    views2 = [t["view"] for t in plan["block2"]]
    assert len(views2) == len(set(views2)) and not set(views1) & set(views2)
    assert sorted(t["img"] for t in main) == sorted(t["img"] for t in ls["block1"])
    repeats = [i for i, t in enumerate(plan["block1"]) if t["kind"] == "repeat"]
    assert len(repeats) == study["repeats"] and min(repeats) >= len(plan["block1"]) // 2
    assert {plan["block1"][i]["img"] for i in repeats} <= {t["img"] for t in main}
    checks = [t for t in plan["block2"] if t["kind"] == "degraded"]
    assert len(checks) == len(ls["b2extra"]) > 0 and plan["block2"][0]["kind"] == "main"
    assert sum(t["kind"] == "instructed" for t in plan["block1"]) == 1
    for t in plan["block2"]:
        assert images[t["top"]]["kind"] == "photo"
        kinds = sorted(images[t[s]]["kind"] for s in ("left", "right"))
        assert kinds == (["degraded", "render"] if t["kind"] == "degraded" else ["render", "render"])
        assert {images[t[s]]["view"] for s in ("top", "left", "right")} == {images[t["top"]]["view"]}
        if t["kind"] == "main":
            assert images[t["left"]]["round"] != images[t["right"]]["round"]


def test_plan_constraints(built):
    *_, study, key = built
    for seed in range(20):
        for list_no in range(len(study["lists"])):
            check_plan(RS.participant_plan(study, list_no, random.Random(seed)), study, key, list_no)


def test_trial_numbers(built):
    _, summary, study, _ = built
    assert summary["quota"] == {"practice": 2, "instructed": 1, "degraded": 2, "block2": 8, "block1": 10}
    for ls in study["lists"]:
        assert (len(ls["practice"]), len(ls["block1"]), len(ls["block2"]), len(ls["b2extra"])) == (2, 10, 8, 2)


@pytest.mark.parametrize("n_views,rounds,n_lists", [(36, 2, 4), (36, 2, 12), (81, 2, 6), (81, 2, 12), (200, 3, 4),
                                                     (150, 1, 4), (70, 2, 8), (81, 3, 5)])
def test_list_constraints_and_balance(n_views, rounds, n_lists):
    """Every list: half photographs, renders spread over the rounds, no view twice or in both parts; over all lists
    the photos are shown equally often within one, and so are the renders."""
    names = [f"r{j}" for j in range(rounds)]
    views = [{"id": i, "rounds": names} for i in range(n_views)]
    cfg = RS.load_config()
    if n_views == 36:
        cfg.update(SMALL)
    quota = RS._quota(cfg, n_views, n_views if rounds > 1 else 0)
    for seed in range(4):
        lists = RS.make_lists(views, n_lists, quota, random.Random(seed))
        for ls in lists:
            kinds = Counter(k for _, k in ls["block1"])
            assert abs(kinds["photo"] - quota["block1"] / 2) <= 1 and kinds["photo"] <= quota["block1"] // 2
            per_round = [kinds[r] for r in names]
            assert max(per_round) - min(per_round) <= 1 and sum(kinds.values()) == quota["block1"]
            seen = [v for k in ("practice", "instructed", "block1") for v, _ in ls[k]]
            two = [v for k in ("block2", "b2extra") for v, _ in ls[k]]
            assert len(set(seen)) == len(seen) and len(set(two)) == len(two) and not set(seen) & set(two)
        shown = Counter(t for ls in lists for t in ls["block1"])
        for group in (["photo"], names):
            counts = [shown[v["id"], k] for v in views for k in group]
            assert max(counts) - min(counts) <= 1


def test_mixed_numbers_of_rounds_keep_the_list_constraints():
    views = [{"id": i, "rounds": ["a", "b"] if i % 3 else ["a"]} for i in range(90)]
    quota = RS._quota(RS.load_config(), 90, 60)
    for ls in RS.make_lists(views, 6, quota, random.Random(1)):
        kinds = Counter(k for _, k in ls["block1"])
        assert kinds["photo"] == quota["block1"] // 2 and abs(kinds["a"] - kinds["b"]) <= 1
        assert not {v for v, _ in ls["block1"]} & {v for v, _ in ls["block2"]}
        assert all(k == "photo" or k in views[v]["rounds"] for v, k in ls["block1"])


def test_auto_lists_shows_every_image_with_the_fewest_even_number():
    views = [{"id": i, "rounds": ["a", "b"]} for i in range(40)]
    quota = {"practice": 0, "instructed": 0, "degraded": 0, "block2": 8, "block1": 20}
    lists, shown = RS.choose_lists(views, "auto", quota, 1)       # 80 renders, 10 a list: 8 lists
    assert len(lists) == 8 and shown[8] == 120 and shown[6] < 120 and set(shown) == {2, 4, 6, 8, 10, 12}
    lists, shown = RS.choose_lists(views, 3, quota, 1)
    assert len(lists) == 3 and shown[3] < 120


def test_build_reports_narrow_images_rounds_and_too_few_lists(tmp_path):
    summary, study, _ = do_build(tmp_path, n=36, width=75, cfg=config(tmp_path, lists=2))
    assert summary["views_by_rounds"] == {2: 36} and summary["lists"] == len(study["lists"]) == 2
    text = " | ".join(summary["warnings"])
    assert "72 of 108 input images are narrower than 75 px" in text and "with 2 lists" in text


def test_credits_link_only_when_set(tmp_path):
    do_build(tmp_path, n=8)
    assert json.loads((tmp_path / "out" / "site" / "study.json").read_text())["credits_url"] == ""
    do_build(tmp_path, n=8, cfg=config(tmp_path, credits_url="https://lab.example/credits.html"))
    page = (tmp_path / "out" / "site" / "index.html").read_text()
    assert set(re.findall(r"https?://[^\"' <]+", page)) == {"https://lab.example/credits.html"}
    assert "T.credits_link" in page


def test_block2_comparisons_are_balanced(built):
    *_, study, key = built
    n = Counter(t["view"] for ls in study["lists"] for t in ls["block2"])
    assert max(n.values()) - min(n.values()) <= 1


def test_quota_scales_down_with_few_views():
    q = RS._quota(RS.load_config(), 20, 20)
    assert q["block1"] >= 1 and q["block2"] >= 1 and sum(q.values()) <= 20
    assert RS._quota(RS.load_config(), 200, 200) == {"practice": 3, "instructed": 1, "degraded": 2,
                                                      "block2": 30, "block1": 40}
    assert RS._quota(RS.load_config(), 200, 0)["block2"] == 0


@pytest.mark.skipif(shutil.which("node") is None, reason="node not installed")
def test_javascript_plan_meets_the_same_constraints(built, tmp_path):
    out, _, study, key = built
    page = (out / "site" / "index.html").read_text()
    code = page.split("// PLAN-BEGIN")[1].split("\n", 1)[1].split("// PLAN-END")[0]
    script = tmp_path / "plan.js"
    script.write_text(code + f"""
const study = {json.dumps(study)};
const out = [];
for (let i = 0; i < 100; i++) out.push([i % 4, makePlan(study, i % 4, Math.random)]);
console.log(JSON.stringify(out));
""")
    res = subprocess.run(["node", str(script)], capture_output=True, text=True, check=True)
    for list_no, plan in json.loads(res.stdout):
        check_plan(plan, study, key, list_no)


@pytest.mark.skipif(shutil.which("node") is None, reason="node not installed")
def test_page_script_parses(built, tmp_path):
    page = (built[0] / "site" / "index.html").read_text()
    script = tmp_path / "page.js"
    script.write_text(page.split("<script>")[1].split("</script>")[0])
    subprocess.run(["node", "--check", str(script)], check=True)


# ---------------------------------------------------------------- analysis

def test_wilson_and_sign_test_against_hand_computed_values():
    p, lo, hi = RS.wilson(8, 10)
    assert p == 0.8 and lo == pytest.approx(0.4902, abs=1e-4) and hi == pytest.approx(0.9433, abs=1e-4)
    assert RS.wilson(0, 0) == (None, None, None)
    assert RS.sign_test(9, 10) == pytest.approx(22 / 1024)
    assert RS.sign_test(5, 10) == 1.0 and RS.sign_test(0, 0) is None


def test_d_prime_and_auc():
    assert RS.d_prime(10, 20, 10, 20) == pytest.approx(0)
    assert RS.d_prime(15, 19, 4, 19) == pytest.approx(1.5108, abs=1e-3)   # z(.775) - z(.225)
    assert RS.auc([6, 6], [1, 2]) == 1.0 and RS.auc([3], [3]) == 0.5
    assert RS.auc([4, 2], [3, 1]) == 0.75


def test_analysis_recovers_dprime_and_preference(built, answers):
    key = built[3]
    res = RS.analyse(answers, key, draws=300, splits=20)
    assert res["n_in"] == 80 and res["n_out"] == 0
    all_rounds = {r["round"]: r for r in res["rounds"] if r["place"] == "all"}
    for r in all_rounds.values():
        assert r["dprime"] == pytest.approx(1.2, abs=0.25)
        assert r["share_low"] <= r["share_judged_photo"] <= r["share_high"]
    assert {r["place"] for r in res["rounds"]} == {"all", *PLACES}
    pair = next(p for p in res["pairs"] if p["place"] == "all")
    assert (pair["round_a"], pair["round_b"]) == ROUNDS
    assert pair["share_b"] == pytest.approx(0.75, abs=0.05)
    assert pair["b_low"] < pair["share_b"] < pair["b_high"] and pair["p_sign"] < 0.01
    assert pair["share_a"] == pytest.approx(1 - pair["share_b"])
    assert -1 <= res["reliability"] <= 1
    assert sum(r["n"] for r in res["labels"]) == pair["n"]


@pytest.mark.parametrize("change,reason", [
    (lambda a: a.update(complete=False), "incomplete"),
    (lambda a: a["trials"].pop(), "incomplete"),
    (lambda a: a.update(build_id="other"), "other build"),
    (lambda a: [t.update(response=6) for t in a["trials"] if t["kind"] == "instructed"], "failed instructed trial"),
    (lambda a: [t.update(rt_ms=300) for t in a["trials"]], "answered too fast"),
])
def test_exclusion_rules(built, answers, change, reason):
    key = built[3]
    a = json.loads(json.dumps(answers[0]))
    assert RS.exclusion_reason(a, key, key["exclusion"]) == ""
    change(a)
    assert RS.exclusion_reason(a, key, key["exclusion"]) == reason


def test_one_failed_degraded_check_is_allowed_two_are_not(built, answers):
    key = built[3]
    a = json.loads(json.dumps(answers[0]))
    checks = [t for t in a["trials"] if t["kind"] == "degraded"]
    for n, t in enumerate(checks, 1):
        t["response"] = "left" if key["images"][t["left"]]["kind"] == "degraded" else "right"
        assert RS.exclusion_reason(a, key, key["exclusion"]) == ("" if n == 1 else "failed degraded-image checks")


def test_careless_participants_are_mostly_excluded_and_second_submissions(built):
    _, _, study, key = built
    res = RS.analyse(RS.simulate_answers(study, key, n=40, careless=0.25, seed=2), key, draws=50, splits=0)
    assert 8 <= res["n_out"] <= 12 and res["n_in"] >= 28
    one = RS.simulate_answers(study, key, n=1, seed=9)
    res = RS.analyse(one + one, key, draws=50, splits=0)
    assert res["n_in"] == 1 and res["participants"][1]["reason"] == "second submission"


def test_nobody_left_does_not_crash(built, answers):
    key = built[3]
    bad = json.loads(json.dumps(answers[:2]))
    for a in bad:
        a["complete"] = False
    res = RS.analyse(bad, key, draws=20, splits=5)
    assert res["n_in"] == 0 and res["reliability"] is None
    assert "Participants used: 0" in RS.summary_md(res)


def test_split_half_of_consistent_raters_is_high():
    rows = [{"pid": p, "img": i, "rating": 6 if i < 5 else 1} for p in range(10) for i in range(10)]
    assert RS.split_half(rows, list(range(10)), splits=10) == pytest.approx(1.0)


def test_json_lines_and_command_line(built, answers, tmp_path, capsys):
    out = built[0]
    lines = tmp_path / "all.jsonl"
    lines.write_text("".join(json.dumps(a) + "\n" for a in answers[:12]))
    assert len(RS.read_answers(lines)) == 12
    cli.main(["analyse", str(lines), "--key", str(out / "private" / "key.json"), "--out", str(tmp_path / "res"),
              "--draws", "50"])
    for name in (*RS.FIELDS, "summary"):
        assert (tmp_path / "res" / f"{name}.{'md' if name == 'summary' else 'csv'}").exists()
    with (tmp_path / "res" / "labels.csv").open() as f:
        assert next(csv.reader(f)) == ["place", "view", "round_a", "round_b", "n", "share_b"]
    cli.main(["simulate", "--site", str(out / "site"), "--n", "3", "--prefer", "rnd_beta=0.6", "--out",
              str(tmp_path / "sim")])
    assert len(RS.read_answers(tmp_path / "sim")) == 3
    capsys.readouterr()
    cli.main(["plan", "--site", str(out / "site"), "--n", "10", "40", "--reps", "3"])
    assert "preference share" in capsys.readouterr().out


def test_more_participants_narrow_the_intervals(built):
    _, _, study, key = built
    rows = RS.plan_widths(study, key, [10, 90], reps=4, draws=200)
    by = {(r["n"], r["what"]): r["width"] for r in rows}
    for what in {r["what"] for r in rows}:
        assert by[90, what] < by[10, what]
