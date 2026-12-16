"""Frame QA (coupledcarla/clipframes.py) on synthetic clips with known pops, flicker, exposure steps and frozen frames."""
import sys
import types
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))

from coupledcarla import clipframes as cf  # noqa: E402

PIL = pytest.importorskip("PIL")
from PIL import Image  # noqa: E402

W, H = 640, 360


def _texture(seed, w, h):
    """A city-like texture: blurred noise plus blocks and edges, values 30..220."""
    rng = np.random.default_rng(seed)
    a = rng.random((h // 8 + 1, w // 8 + 1))
    a = np.kron(a, np.ones((8, 8)))[:h, :w]
    b = rng.random((h // 2 + 1, w // 2 + 1))
    b = np.kron(b, np.ones((2, 2)))[:h, :w]
    img = 60 + 120 * a + 40 * b
    for _ in range(40):
        x, y = rng.integers(0, w - 40), rng.integers(0, h - 40)
        img[y:y + rng.integers(10, 40), x:x + rng.integers(10, 40)] = rng.integers(30, 220)
    return np.clip(img, 0, 255)


def _clip(tmp_path, n=40, pan=2, edits=None, name="frames"):
    """n frames of a world panning `pan` px per frame; edits(k, frame) changes frame k in place. Returns the folder."""
    world = _texture(1, W + pan * n + 64, H)
    folder = tmp_path / name
    folder.mkdir()
    for k in range(n):
        fr = world[:, pan * k:pan * k + W].copy()
        if edits:
            edits(k, fr)
        rgb = np.repeat(np.clip(fr, 0, 255).astype(np.uint8)[..., None], 3, axis=2)
        Image.fromarray(rgb).save(folder / f"{k:06d}.jpg", quality=92)
    return folder


def _checks(rep, check):
    return [p for p in rep["problems"] if p["check"] == check]


def test_clean_clip_has_no_problems(tmp_path):
    rep = cf.check_frames(_clip(tmp_path), fps=25.0, t0=10.0)
    assert rep["ok"], cf.summary_lines("clean", rep)
    assert rep["problems"] == []


def test_object_popping_in_is_found_where_and_when(tmp_path):
    obj = _texture(7, 70, 70)[::-1] * 0.4 + 140      # a bright object, unlike the world around it

    def edit(k, fr):
        if k >= 20:                                  # appears at frame 20 and moves with the world
            x = 300 - 2 * (k - 20)
            fr[150:220, x:x + 70] = obj
    rep = cf.check_frames(_clip(tmp_path, edits=edit), fps=25.0, t0=10.0)
    pops = _checks(rep, "pop")
    assert pops and not rep["ok"]
    p = pops[0]
    assert p["frame"] == 20 and p["how"] in ("appears", "appears or vanishes") and p["t"] == pytest.approx(10.8)
    x0, y0, x1, y1 = p["box"]
    assert x0 < 370 and x1 > 300 and y0 < 220 and y1 > 150
    assert all(q["check"] == "pop" for q in rep["problems"])


def test_object_vanishing_is_found(tmp_path):
    obj = _texture(8, 70, 70) * 0.3 + 20             # a dark object

    def edit(k, fr):
        if k < 25:
            x = 400 - 2 * k
            fr[100:170, x:x + 70] = obj
    rep = cf.check_frames(_clip(tmp_path, edits=edit), fps=25.0)
    pops = _checks(rep, "pop")
    assert len(pops) == 1 and pops[0]["frame"] == 25 and pops[0]["how"] in ("vanishes", "appears or vanishes")


def test_one_frame_shadow_flicker_and_shimmer(tmp_path):
    def edit(k, fr):
        if k == 12:
            fr[120:240, 200:360] *= 0.7               # a shadow for one frame
        if 25 <= k < 37 and k % 2:
            fr[60:160, 380:540] *= 0.8                # shimmering on every other frame for half a second
    rep = cf.check_frames(_clip(tmp_path, edits=edit), fps=25.0)
    fl = _checks(rep, "flicker")
    spikes = [p for p in fl if p["how"] == "one-frame spike"]
    assert any(p["frame"] == 12 and p["dmean"] < 0 for p in spikes)
    shim = [p for p in fl if p["how"] == "shimmer"]
    assert len(shim) == 1 and 24 <= shim[0]["frame"] <= 30 and shim[0]["box"][0] >= 340
    assert not _checks(rep, "pop") and not _checks(rep, "exposure")


def test_exposure_step_and_frozen_frame(tmp_path):
    def edit(k, fr):
        if k >= 18:
            fr *= 1.12                                # auto-exposure jumps 12 % at frame 18
    rep = cf.check_frames(_clip(tmp_path, edits=edit), fps=25.0)
    ex = _checks(rep, "exposure")
    assert [p["frame"] for p in ex] == [18] and ex[0]["how"] == "brighter"
    assert not _checks(rep, "pop") and not _checks(rep, "flicker")

    src = _clip(tmp_path, n=110, name="clean")       # one frame in 110 is under the 1 % share
    for name, held in (("one", {30: 29}), ("three", {20: 19, 21: 19, 22: 19})):
        folder = tmp_path / name
        folder.mkdir()
        for k in range(110):
            Image.open(src / f"{held.get(k, k):06d}.jpg").save(folder / f"{k:06d}.jpg", quality=95)
        rep = cf.check_frames(folder, fps=25.0)
        fz = _checks(rep, "frozen")
        if name == "one":       # one repeated frame is a 40 ms hold: reported, not blocking (as make_videos' gaps)
            assert [p["frame"] for p in fz] == [30] and rep["ok"]
        else:
            assert [(p["frame"], p["frames"]) for p in fz] == [(20, 3)] and not rep["ok"]


def test_measures_round_trip_and_sheets(tmp_path):
    obj = np.full((60, 60), 230.0)

    def edit(k, fr):
        if k >= 20:
            fr[200:260, 250 - 2 * (k - 20):310 - 2 * (k - 20)] = obj
    folder = _clip(tmp_path, n=30, edits=edit)
    meas = cf.measure(cf.frame_paths(folder))
    cf.save_measures(meas, tmp_path / "m.npz")
    again = cf.load_measures(tmp_path / "m.npz")
    a, b = cf.judge(meas, frame_w=W), cf.judge(again, frame_w=W)
    assert a["problems"] == b["problems"] and a["problems"]
    sheets = cf.contact_sheets(folder, a, tmp_path / "sheets")
    assert sheets and all((tmp_path / "sheets").glob("pop_*.jpg"))


def test_make_videos_gate_stops_on_a_frame_problem(tmp_path, monkeypatch):
    """make_videos.qa_gate runs the frame QA on the frames it encodes: a blocking frame problem stops the encode,
    --force encodes anyway, --no-frame-qa skips it; qa.json holds both reports."""
    import json
    import clip_check
    import make_videos as mv

    def edit(k, fr):
        if k >= 18:
            fr *= 1.15
    frames = _clip(tmp_path, edits=edit)
    clip = {"name": "c", "kind": "film", "fps": 25, "duration_s": 1.6, "start_s": 30.0}
    monkeypatch.setattr(clip_check, "check_clip", lambda c, w: ({"ok": True, "blocking": 0, "problems": [],
                                                                 "window": [30, 31.6], "metrics": {}}, tmp_path))
    logs = []
    ctx = types.SimpleNamespace(work=tmp_path / "work", log=logs.append,
                                args=types.SimpleNamespace(force=False, no_frame_qa=False))
    with pytest.raises(mv.QAFailed, match="frame problem"):
        mv.qa_gate(ctx, clip, frames)
    qa = json.loads((tmp_path / "work" / "c" / "qa.json").read_text())
    ex = [p for p in qa["frames"]["problems"] if p["check"] == "exposure"]
    assert ex and ex[0]["frame"] == 18 and ex[0]["t"] == pytest.approx(30.72)
    ctx.args.force = True
    assert mv.qa_gate(ctx, clip, frames)["frames"]["blocking"] >= 1
    assert any("encoding anyway" in m for m in logs)
    ctx.args.force, ctx.args.no_frame_qa = False, True
    assert "frames" not in mv.qa_gate(ctx, clip, frames)


def test_log_problems_get_frame_numbers_and_the_frames_folder():
    import clip_check
    rep = {"problems": [{"t": 31.0, "in_window": True}, {"t": 29.0, "in_window": True}, {"t": 50.0, "in_window": False}]}
    clip_check.add_frame_numbers(rep, 30.0, 25)
    assert [p.get("frame") for p in rep["problems"]] == [25, 0, None]
    film = {"name": "x", "kind": "film", "camera": {"name": "main"}}
    assert clip_check.frames_dir_of(film, "/w", "/t") == Path("/t/film/main")
    cut = {"name": "x", "kind": "film", "edit": "cut", "cameras": [{"name": "a"}, {"name": "b"}]}
    assert clip_check.frames_dir_of(cut, "/w", "/t") == Path("/w/x/cut")
    assert clip_check.frames_dir_of({"name": "x", "kind": "stations"}, "/w", "/t") == Path("/w/x/composite")


def test_a_cut_clip_is_checked_shot_by_shot(tmp_path):
    """A clip cut between three cameras (make_videos edit: cut): checked as one, each cut was a pop and an exposure
    step and the calm middle shot (a still view between panning ones) counted as frozen frames (the Hoek van Holland
    traffic and breakwater clips, 2026-12-14). With the cuts each shot is checked on its own: no problems."""
    n = 60
    a = _clip(tmp_path, n=n, name="a")
    world = _texture(7, W, H) * 0.7                                     # another camera: darker, and still
    c = _clip(tmp_path, n=n, pan=3, name="c")
    out = tmp_path / "cut"
    out.mkdir()
    cuts = cf.cut_starts(n, 3)
    assert cuts == [20, 40]
    for k in range(n):
        if k < cuts[0]:
            Image.open(a / f"{k:06d}.jpg").save(out / f"{k:06d}.jpg", quality=95)
        elif k < cuts[1]:
            rgb = np.repeat(np.clip(world, 0, 255).astype(np.uint8)[..., None], 3, axis=2)
            Image.fromarray(rgb).save(out / f"{k:06d}.jpg", quality=95)
        else:
            Image.open(c / f"{k:06d}.jpg").save(out / f"{k:06d}.jpg", quality=95)
    whole = cf.check_frames(out, fps=25.0)
    assert not whole["ok"] and {p["frame"] for p in whole["problems"] if p["blocking"]} & {20, 21, 40, 41}
    shots = cf.check_frames(out, fps=25.0, t0=5.0, cuts=cuts)
    assert shots["ok"], cf.summary_lines("cut", shots)
    assert shots["metrics"]["frames"] == n and shots["metrics"]["shots"] == 3
    # a real exposure jump inside a shot is still found, at its own frame and time
    def edit(k, fr):
        if k >= 50:
            fr *= 1.12
    c2 = _clip(tmp_path, n=n, pan=3, edits=edit, name="c2")
    for k in range(cuts[1], n):
        Image.open(c2 / f"{k:06d}.jpg").save(out / f"{k:06d}.jpg", quality=95)
    rep = cf.check_frames(out, fps=25.0, t0=5.0, cuts=cuts)
    ex = _checks(rep, "exposure")
    assert [p["frame"] for p in ex] == [50] and ex[0]["t"] == pytest.approx(5.0 + 50 / 25.0)


def _pulsing_bar(y0, x0):
    """An eHMI-like light bar fixed on screen (a car-fixed view) that goes on and off every six frames."""
    bar = np.full((40, 160), 40.0)
    for i in range(10):
        bar[8:32, 6 + 16 * i:18 + 16 * i] = 235.0

    def edit(k, fr):
        if (k // 6) % 2 == 0:
            fr[y0:y0 + 40, x0:x0 + 160] = bar
    return edit


def test_pulsing_patch_in_an_ignored_region_does_not_block(tmp_path):
    region = [0.38, 0.08, 0.70, 0.32]                 # x 243-448, y 29-115 of 640 x 360
    inside = cf.check_frames(_clip(tmp_path, edits=_pulsing_bar(50, 260), name="in"), fps=25.0, ignore=[region])
    assert inside["ok"], cf.summary_lines("inside", inside)
    assert not _checks(inside, "pop") and not _checks(inside, "flicker")
    assert inside["ignored_regions"] == [region]
    plain = cf.check_frames(tmp_path / "in", fps=25.0)          # the same frames without the region: it blocks
    assert not plain["ok"] and (_checks(plain, "pop") or _checks(plain, "flicker"))
    outside = cf.check_frames(_clip(tmp_path, edits=_pulsing_bar(230, 260), name="out"), fps=25.0, ignore=[region])
    assert not outside["ok"] and (_checks(outside, "pop") or _checks(outside, "flicker"))
    assert all(p["box"][1] >= 200 for p in outside["problems"] if p["check"] in ("pop", "flicker"))


def test_an_ignored_region_with_a_time_window_is_judged_outside_it(tmp_path):
    region = [0.38, 0.08, 0.70, 0.32]
    frames = _clip(tmp_path, edits=_pulsing_bar(50, 260), name="timed")    # 40 frames: 0.00-1.56 s at 25 fps
    whole = cf.check_frames(frames, fps=25.0, ignore=[region + [0.0, 2.0]])
    assert whole["ok"], cf.summary_lines("whole", whole)
    half = cf.check_frames(frames, fps=25.0, ignore=[region + [0.0, 0.7]])
    hits = [p for p in half["problems"] if p["check"] in ("pop", "flicker")]
    assert not half["ok"] and hits and all(p["t"] > 0.7 for p in hits), cf.summary_lines("half", half)


def test_ignore_regions_of_a_station_view_follow_the_grid():
    import clip_check
    clip = {"name": "x", "stations": {"layout": [2, 2], "views": [{"role": "pedestrian"}, {"role": "av_passenger"},
                                                                  {"role": "driver"}, {"role": "pilot"}]},
            "frame_qa": {"ignore_regions": [{"view": "av_passenger", "box": [0.2, 0.0, 0.8, 0.4]},
                                            {"view": "pilot", "box": [0, 0, 1, 1]}, [0.0, 0.9, 0.1, 1.0]]}}
    got = clip_check.ignore_regions(clip)
    assert got[0] == pytest.approx([0.6, 0.0, 0.9, 0.2])
    assert got[1] == pytest.approx([0.5, 0.5, 1.0, 1.0])
    assert got[2] == pytest.approx([0.0, 0.9, 0.1, 1.0])
    assert clip_check.ignore_regions({"name": "y"}) == []
    with pytest.raises(ValueError, match="names view"):
        clip_check.ignore_regions({**clip, "frame_qa": {"ignore_regions": [{"view": "cyclist", "box": [0, 0, 1, 1]}]}})
    with pytest.raises(ValueError, match="within 0..1"):
        clip_check.ignore_regions({**clip, "frame_qa": {"ignore_regions": [[0.5, 0.0, 0.4, 1.0]]}})
    timed = {**clip, "frame_qa": {"ignore_regions": [{"view": "pedestrian", "box": [0, 0.5, 1, 1], "t": [15, 23]}]}}
    assert clip_check.ignore_regions(timed)[0] == pytest.approx([0.0, 0.25, 0.5, 0.5, 15.0, 23.0])
    with pytest.raises(ValueError, match="t0 < t1"):
        clip_check.ignore_regions({**clip, "frame_qa": {"ignore_regions": [{"view": "pedestrian", "box": [0, 0, 1, 1],
                                                                            "t": [5, 2]}]}})
