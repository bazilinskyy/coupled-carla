"""Clip critic (coupledcarla/clipcritic.py, tools/clip_critic.py) with a fake model and no ffmpeg."""
import json
import os
import subprocess
import sys
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))

import clip_critic  # noqa: E402

from coupledcarla import clipcritic as cc  # noqa: E402

CLIP = {"name": "c1", "title": "Rush hour", "place": "TU/e campus, Eindhoven", "role": "driver", "when": "17:15",
        "agents": "cars", "notice": "cyclists"}


def finding(cls, image, conf=0.9, t=0.0):
    return {"class": cls, "image": image, "time_s": t, "where": "lower left", "what": "broken", "confidence": conf}


class Fake:
    """A runner that reports `plan(image name, kind)` findings and confirms what `verdict(prompt)` says."""

    def __init__(self, plan=None, verdict=True):
        self.plan, self.verdict, self.calls = plan or (lambda name, kind: []), verdict, []

    def __call__(self, prompt, schema, model, timeout_s=600, add_dirs=()):
        self.calls.append((prompt, model, list(add_dirs)))
        if schema is cc.CONFIRM_SCHEMA:
            claims = [line for line in prompt.splitlines() if line.split(". ")[0].isdigit()]
            return {"verdicts": [{"index": i, "confirmed": self.verdict, "reason": "seen"}
                                 for i in range(len(claims))]}
        names = [os.path.basename(line[2:].split("  (")[0]) for line in prompt.splitlines()
                 if line.startswith("- /") and ".jpg" in line]
        found = [f for n in names for f in self.plan(n, "motion" if n.startswith("strip") else "still")]
        return {"findings": found, "giveaways": ["Flat grass.", "no plates"], "realism": 2}


@pytest.fixture
def no_ffmpeg(monkeypatch):
    def stills(mp4, times, out_dir):
        return [{"t": float(t), "path": str(Path(out_dir).resolve() / f"still_{t:05.1f}s.jpg")} for t in times]

    def strip(mp4, times, out_path, tile_width=784):
        return {"t0": times[0], "times": list(times), "path": str(Path(out_path).resolve())}

    monkeypatch.setattr(cc, "probe_duration", lambda mp4: 20.0)
    monkeypatch.setattr(cc, "extract_stills", stills)
    monkeypatch.setattr(cc, "make_strip", strip)


def test_checklist(tmp_path):
    cl = cc.load_checklist()
    ids = [c["id"] for c in cl["classes"]]
    assert cl["version"] and len(ids) == len(set(ids)) and "Netherlands" in cl["local"]
    good = {"id": "a", "severity": "major", "kind": "still", "look_for": "x"}
    for classes in ([good, good], [dict(good, severity="bad")], [dict(good, kind="film")]):
        p = tmp_path / "c.yaml"
        p.write_text(yaml.safe_dump({"version": 1, "classes": classes}))
        with pytest.raises(ValueError):
            cc.load_checklist(p)


def test_local_facts():
    cl = cc.load_checklist()
    assert cc.local_facts(cl, CLIP) == cl["local"]["Netherlands"]
    assert cc.local_facts(cl, {"place": "Shibuya scramble"}) == cl["local"]["Japan"]
    assert cc.local_facts(cl, {"place": "unknown", "country": "Rwanda"}) == cl["local"]["Rwanda"]
    assert cc.local_facts(cl, {"place": "unknown"}) == []


def test_sample_and_strip_times():
    t = cc.sample_times(20.0)
    assert len(t) == 11 and t[0] == 0.4 and t[-1] == 19.6 and max(b - a for a, b in zip(t, t[1:])) <= 2.0
    t = cc.sample_times(25.0, every_s=1.0, max_frames=12)
    assert len(t) == 12 and t[0] >= 0.4 and t[-1] <= 24.6
    assert cc.sample_times(0.5) == [0.25]
    strips = cc.strip_times(20.0)
    assert len(strips) == 4 and all(len(s) == 4 and s[1] - s[0] == pytest.approx(0.5) for s in strips)
    assert strips[0][0] == 0.4 and strips[-1][-1] == pytest.approx(19.6)
    short = cc.strip_times(1.6)
    assert len(short) == 1 and short[0][0] >= 0 and short[0][-1] <= 1.6


def test_build_prompt():
    cl = cc.load_checklist()
    images = [{"t": 2.4, "path": "/x/still_002.4s.jpg"}]
    text = cc.build_prompt(CLIP, cl, images, "still", references=["/r/photo.jpg"])
    for c in cl["classes"]:
        assert (f"- {c['id']} (" in text) == (c["kind"] == "still")
    assert "/x/still_002.4s.jpg  (at 2.4 s)" in text and "/r/photo.jpg" in text
    assert cl["local"]["Netherlands"][0] in text and "for comparison only" in text
    motion = cc.build_prompt(CLIP, cl, [{"t0": 1.0, "times": [1.0, 1.5], "path": "/x/s.jpg"}], "motion")
    assert "- overlap (" in motion and "- facades (" not in motion and "1.0 s, 1.5 s" in motion


@pytest.mark.parametrize("top", [{"structured_output": {"findings": []}, "result": "prose"},
                                 {"result": json.dumps({"findings": []})},
                                 {"result": "```json\n{\"findings\": []}\n```"}])
def test_claude_cli(monkeypatch, top):
    seen = {}

    def run(argv, **kw):
        seen.update(argv=argv, kw=kw)
        return subprocess.CompletedProcess(argv, 0, json.dumps(top), "")

    monkeypatch.setenv("COUPLED_CLAUDE", "/bin/claude")
    monkeypatch.setattr(cc.subprocess, "run", run)
    assert cc.claude_cli("p", {"type": "object"}, "sonnet", add_dirs=["/x"]) == {"findings": []}
    argv = seen["argv"]
    assert argv[:5] == ["/bin/claude", "-p", "p", "--model", "sonnet"] and argv[-2:] == ["--add-dir", "/x"]
    assert argv[argv.index("--setting-sources") + 1] == "" and seen["kw"]["stdin"] == subprocess.DEVNULL


@pytest.mark.parametrize("code,out", [(1, "boom"), (0, "not json"), (0, "{\"is_error\": true}"),
                                      (0, "{\"result\": \"I could not\"}")])
def test_claude_cli_error(monkeypatch, code, out):
    monkeypatch.setenv("COUPLED_CLAUDE", "/bin/claude")
    monkeypatch.setattr(cc.subprocess, "run",
                        lambda argv, **kw: subprocess.CompletedProcess(argv, code, out, "why"))
    with pytest.raises(cc.CriticError, match="why"):
        cc.claude_cli("p", {}, "sonnet")


def test_screen_drops_and_batches():
    stills = [{"t": float(i), "path": f"/x/still_{i:05.1f}s.jpg"} for i in range(8)]
    strips = [{"t0": float(i), "times": [i, i + 0.5], "path": f"/x/strip_{i:05.1f}s.jpg"} for i in range(3)]
    plan = {"still_000.0s.jpg": [finding("nonsense", "still_000.0s.jpg"), finding("facades", "other.jpg"),
                                 finding("facades", "still_000.0s.jpg", t=55)],
            "strip_002.0s.jpg": [finding("pop", "strip_002.0s.jpg", t=2.5)]}
    fake = Fake(lambda name, kind: plan.get(name, []))
    res = cc.screen(CLIP, cc.load_checklist(), stills, strips, "sonnet", fake)
    assert res["calls"] == 4 and len(res["realism"]) == 4 and res["dropped"] == 2
    assert [(f["class"], f["severity"], f["time_s"]) for f in res["findings"]] == [("facades", "major", 0.0),
                                                                                  ("pop", "major", 2.5)]
    assert fake.calls[0][2] == ["/x"]


def raw(cls, severity, conf, path="/x/still_001.0s.jpg", t=1.0):
    return {"class": cls, "severity": severity, "confidence": conf, "path": path, "image": os.path.basename(path),
            "time_s": t, "where": "left", "what": "w", "confirmed": None}


def test_confirm_marks():
    found = [raw("plates", "blocking", 0.9), raw("facades", "major", 0.6), raw("facades", "major", 0.3),
             raw("vegetation", "minor", 0.9), raw("brands", "blocking", 0.9, "/x/still_003.0s.jpg", 3.0)]
    fake = Fake(verdict=False)
    assert cc.confirm(CLIP, cc.load_checklist(), found, "opus", fake) == 2
    assert [f["confirmed"] for f in found] == [False, False, None, None, False]
    assert found[0]["confirm_reason"] == "seen" and all(c[1] == "opus" for c in fake.calls)
    found = [raw("plates", "blocking", 0.9)]
    cc.confirm(CLIP, cc.load_checklist(), found, "opus", lambda *a, **k: {"verdicts": []})
    assert found[0]["confirmed"] is False


def test_summarise():
    found = [raw("plates", "blocking", 0.6), raw("facades", "major", 0.9), raw("vegetation", "minor", 0.9)]
    res = cc.summarise(found, 30.0, [["no plates", "Flat  grass."], ["flat grass"], []], [2, 3])
    assert not res["blocking"] and res["defects_per_min"] == 8.5 and res["realism_mean"] == 2.5
    assert res["giveaways"] == ["Flat grass", "no plates"]
    found[0]["confidence"] = 0.7
    assert cc.summarise(found, 30.0, [], [])["blocking"]
    found[0]["confirmed"], found[1]["confirmed"] = False, True
    res = cc.summarise(found, 30.0, [], [])
    assert not res["blocking"] and res["counts"]["per_class"] == {"facades": 1, "vegetation": 1}
    found[0]["confirmed"] = True
    assert cc.summarise(found, 30.0, [], [])["blocking"]


def test_review_clip(tmp_path, no_ffmpeg):
    mp4 = tmp_path / "c1.mp4"
    mp4.write_bytes(b"video")
    fake = Fake(lambda name, kind: [finding("plates", name)] if name == "still_000.4s.jpg" else [])
    rep = cc.review_clip(mp4, CLIP, tmp_path / "out", runner=fake, log=lambda m: None)
    assert rep["summary"]["blocking"] and rep["calls"] == 7 and rep["id"].endswith("-5")
    assert json.loads((tmp_path / "out" / "report.json").read_text())["findings"][0]["confirmed"] is True
    md = (tmp_path / "out" / "report.md").read_text()
    assert "BLOCKING" in md and "still_000.4s.jpg" in md and "no plates" in md
    rep = cc.review_clip(mp4, CLIP, tmp_path / "out", runner=Fake(), confirm_findings=False, log=lambda m: None)
    assert not rep["summary"]["blocking"] and rep["models"]["confirm"] is None

    def fails(*a, **k):
        raise cc.CriticError("down")

    with pytest.raises(cc.CriticError):
        cc.review_clip(mp4, CLIP, tmp_path / "out", runner=fails, log=lambda m: None)
    assert not (tmp_path / "out" / "report.json").exists()


def test_make_strip(tmp_path, monkeypatch):
    Image = pytest.importorskip("PIL.Image")

    def extract(mp4, t, out_path, width=1568):
        Image.new("RGB", (width, width * 9 // 16), (40, 90, 40)).save(out_path)

    monkeypatch.setattr(cc, "extract_frame", extract)
    res = cc.make_strip("x.mp4", [1.0, 1.5, 2.0, 2.5], tmp_path / "strip_001.0s.jpg", tile_width=392)
    assert res["t0"] == 1.0 and res["times"][-1] == 2.5
    with Image.open(res["path"]) as im:
        assert im.size == (784 + cc.STRIP_GAP, 440 + cc.STRIP_GAP)
        assert im.crop((0, 0, 40, 16)).convert("L").getextrema()[1] > 200       # the label


def labels_and_reports():
    def rep(findings, blocking=False):
        return {"findings": findings, "summary": {"blocking": blocking}}

    def f(cls, t, confirmed=None, severity="major", conf=0.9):
        return {"class": cls, "time_s": t, "confirmed": confirmed, "severity": severity, "confidence": conf}

    labels = {"labels": [{"clip": "a", "class": "plates", "t": 5.0, "note": "n"},
                         {"clip": "a", "class": "facades", "t": 15.0, "note": "far"},
                         {"clip": "a", "class": "textures", "note": "n", "accept": ["road_markings"]},
                         {"clip": "a", "class": "pop", "note": "rejected"},
                         {"clip": "gone", "class": "pop", "note": "n"}],
              "clean": ["b", "c"]}
    reports = {"a": rep([f("plates", 7.0), f("facades", 2.0), f("road_markings", 1.0), f("pop", 1.0, False)]),
               "b": rep([f("pop", 1.0, True, "blocking"), f("pop", 2.0, False), f("pop", 3.0, conf=0.6),
                         f("vegetation", 1.0, severity="minor")], True),
               "c": rep([f("pop", 1.0, conf=0.8)])}
    return labels, reports


def test_calibrate():
    labels, reports = labels_and_reports()
    res = cc.calibrate(labels, reports)
    assert (res["labels"], res["hits"], res["recall"]) == (5, 2, 0.4)
    assert [(m["clip"], m["class"]) for m in res["misses"]] == [("a", "facades"), ("a", "pop"), ("gone", "pop")]
    assert res["per_class"]["pop"] == {"labels": 2, "hits": 0, "solid": 0}
    assert (res["solid_hits"], res["solid_recall"]) == (2, 0.4)
    assert [(m["label"]["class"], m["finding"]["class"], m["solid"]) for m in res["matches"]] == [
        ("plates", "plates", True), ("textures", "road_markings", True)]
    weak = dict(reports, a={"findings": [dict(reports["a"]["findings"][0], confidence=0.3),
                                         dict(reports["a"]["findings"][0], confidence=0.2)], "summary": {}})
    res_w = cc.calibrate(labels, weak)
    assert (res_w["hits"], res_w["solid_hits"]) == (1, 0) and res_w["matches"][0]["finding"]["confidence"] == 0.3
    assert res["clean"] == {"b": 1, "c": 1} and res["clean_blocking"] == ["b"] and res["no_report"] == ["gone"]
    assert cc.calibrate(labels["labels"], reports, clean=["b"])["clean"] == {"b": 1}


def test_cli(tmp_path, no_ffmpeg, monkeypatch, capsys):
    clips = tmp_path / "clips.yaml"
    clips.write_text(yaml.safe_dump({"clips": [{"name": "c1", "title": "T", "place": "Delft", "experiment": "x.yaml",
                                                "camera": {"kind": "follow"}}]}))
    (tmp_path / "c1.mp4").write_bytes(b"video")
    common = ["--clips", str(clips), "--mp4-dir", str(tmp_path)]

    def no_model(*a, **k):
        raise AssertionError("--frames-only called the model")

    monkeypatch.setattr(cc, "claude_cli", no_model)
    out = tmp_path / "frames_only"
    assert clip_critic.main(["review", "c1", "--frames-only", "--out", str(out), *common]) == 0
    assert sorted(p.name for p in out.glob("*.txt")) == ["prompt_still_1.txt", "prompt_still_2.txt",
                                                         "prompt_strip_1.txt", "prompt_strip_2.txt",
                                                         "prompt_strip_3.txt", "prompt_strip_4.txt"]
    assert "Delft" in (out / "prompt_still_1.txt").read_text()

    monkeypatch.setattr(cc, "claude_cli", Fake(lambda n, k: [finding("plates", n)] if k == "still" else []))
    out = tmp_path / "reports"
    assert clip_critic.main(["review", str(tmp_path / "c1.mp4"), "--out", str(out / "c1"), *common]) == 1
    assert "c1: BLOCKING" in capsys.readouterr().out
    assert clip_critic.main(["review", str(tmp_path / "none.mp4"), "--out", str(out / "none"), *common]) == 2

    labels = tmp_path / "labels.yaml"
    labels.write_text(yaml.safe_dump({"labels": [{"clip": "c1", "class": "plates", "note": "n"}]}))
    capsys.readouterr()
    assert clip_critic.main(["calibrate", str(labels), "--reports", str(out)]) == 0
    assert "recall 100%: 1 of 1" in capsys.readouterr().out


def test_strips_follow_the_clip_length():
    assert cc.strips_for(9.5) == cc.MIN_STRIPS and cc.strips_for(20.0) == 7 and cc.strips_for(25.0) == 9
    last = cc.strip_times(25.0, cc.strips_for(25.0))[-1]
    assert last[0] <= 23.5 and last[-1] == pytest.approx(24.6)      # the clip's last seconds are in a strip


def test_one_defect_seen_in_several_frames_counts_once_per_minute():
    def f(cls, t, sev="blocking"):
        return {"class": cls, "severity": sev, "time_s": t, "confidence": 0.9, "confirmed": True}
    one = cc.summarise([f("brands", 11.0)], 60.0, [], [3])
    three = cc.summarise([f("brands", 10.2), f("brands", 11.0), f("brands", 13.9)], 60.0, [], [3])
    assert three["defects_per_min"] == one["defects_per_min"] == 3.0
    assert three["counts"]["per_class"] == {"brands": 3}             # the counts keep every sighting
    later = cc.summarise([f("brands", 11.0), f("brands", 31.0), f("plates", 11.0)], 60.0, [], [3])
    assert later["defects_per_min"] == 9.0                           # another time, another class: other defects


def test_traffic_density_never_blocks():
    ids = {c["id"]: c for c in cc.load_checklist()["classes"]}
    assert ids["sparse_traffic"]["severity"] == "major" and ids["empty_world"]["severity"] == "blocking"
    assert "empty_scene" not in ids


def test_scorecard(tmp_path, capsys):
    def rep(dpm, dur, blocking=False, per_class=None):
        return {"duration_s": dur, "id": "x", "summary": {
            "defects_per_min": dpm, "blocking": blocking, "realism_mean": 3.0, "giveaways": ["flat facades"],
            "counts": {"per_class": per_class or {}}}}
    reports = {"a": rep(12.0, 20.0, True, {"brands": 2, "facades": 1}), "b": rep(3.0, 40.0, per_class={"facades": 2})}
    tally = {"b": "r2", "n": 10, "b_wins": 8, "a_wins": 2, "same": 3, "mismatch": 0, "rate": 0.8, "ci95": [0.49, 0.94],
             "p": 0.11}
    card = cc.scorecard(reports, {"sonnet": tally}, {"v1": 31.0, "v2": 24.0, "v3": 40.0})
    assert card["defects_per_min"] == 6.0                 # (12 * 20 s + 3 * 40 s) / 60 s: by clip length
    assert card["blocked"] == ["a"] and list(card["classes"].items()) == [("facades", 3), ("brands", 2)]
    assert card["fps"] == {"views": 3, "min": 24.0, "median": 31.0} and card["picks"]["sonnet"]["rate"] == 0.8
    later = cc.scorecard({"a": rep(6.0, 20.0), "c": rep(1.0, 20.0)}, before=card)
    assert later["change"] == {"clips": {"a": -6.0}, "defects_per_min": -2.5}
    text = cc.scorecard_markdown(later)
    assert "| a | 6.0 (-6.00) | no |" in text and "**3.5** (-2.50)" in text
    assert "r2 picked in 8 of 10" in cc.scorecard_markdown(card) and "slowest 24" in cc.scorecard_markdown(card)

    import clip_critic
    for name, r in reports.items():
        (tmp_path / name).mkdir()
        (tmp_path / name / "report.json").write_text(json.dumps(r))
    picks = tmp_path / "p.csv"
    picks.write_text("page,place,view,left_round,right_round,choice,picked_round,time_utc\n"
                     "r1_vs_r2,ehv,v1,r1,r2,right,r2,\nr1_vs_r2,ehv,v2,r2,r1,right,r1,\n"
                     "r1_vs_r3,ehv,v1,r1,r3,left,r1,\n")
    assert clip_critic.main(["scorecard", str(tmp_path), "--picks", f"pavlo={picks}"]) == 0
    card = json.loads((tmp_path / "scorecard.json").read_text())
    assert card["defects_per_min"] == 6.0
    assert card["picks"]["pavlo, r1_vs_r2"]["b_wins"] == 1 and card["picks"]["pavlo, r1_vs_r3"]["b"] == "r3"
    assert "| b | 3.0 | no |" in capsys.readouterr().out
    assert clip_critic.main(["scorecard", str(tmp_path / "a")]) == 2


def test_hedged_blocking_findings_are_still_confirmed():
    def f(sev, conf, path):
        return {"class": "placement", "severity": sev, "confidence": conf, "time_s": 1.0, "path": path, "what": "w"}
    findings = [f("blocking", 0.3, "/x/still_001.0s.jpg"), f("blocking", 0.25, "/x/still_003.0s.jpg"),
                f("major", 0.45, "/x/still_005.0s.jpg"), f("major", 0.5, "/x/still_007.0s.jpg"),
                f("minor", 0.9, "/x/still_009.0s.jpg")]
    asked = []

    def runner(prompt, schema, model, add_dirs=()):
        asked.append(prompt)
        return {"verdicts": [{"index": 0, "confirmed": True, "reason": "seen"}]}
    assert cc.confirm(CLIP, cc.load_checklist(), findings, "opus", runner) == 2
    assert [x["confirmed"] for x in findings] == [True, None, None, True, None]


def test_the_labels_file_names_known_classes_and_clips():
    labels = yaml.safe_load((ROOT / "experiments" / "videos" / "critic" / "labels.yaml").read_text())
    ids = {c["id"] for c in cc.load_checklist()["classes"]}
    clips = {c["name"] for c in yaml.safe_load((ROOT / "experiments" / "videos" / "clips.yaml").read_text())["clips"]}
    for lab in labels["labels"]:
        assert {lab["class"], *lab.get("accept", [])} <= ids and lab["clip"] in clips and lab["note"] and lab["source"]
    assert set(labels["clean"]) <= clips and not set(labels["clean"]) & {lab["clip"] for lab in labels["labels"]}

