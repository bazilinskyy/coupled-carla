"""Demo-video tool: clip specs, derived experiments, ffmpeg commands, sim-time frame grids, offline sound (no CARLA,
no ffmpeg)."""
import csv
import importlib.util
import math
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parent.parent
spec = importlib.util.spec_from_file_location("make_videos", ROOT / "tools" / "make_videos.py")
mv = importlib.util.module_from_spec(spec)
sys.modules["make_videos"] = mv
spec.loader.exec_module(mv)

from coupledcarla import film, filmaudio  # noqa: E402

SERVER = {"host": "127.0.0.1", "port": 2500, "launch": True, "quality": "Epic", "tm_port": 2550}


def test_clip_list_parses():
    clips = mv.load_clips()
    assert 8 <= len(clips) <= 24       # 23 with twin_shibuya_scramble (2026-11-28)
    names = [c["name"] for c in clips]
    assert len(names) == len(set(names))
    for c in clips:
        assert (ROOT / c["experiment"]).exists(), c["experiment"]
        assert 9 <= c["duration_s"] <= 30, c["name"]      # the pedestrian crossing is told in 9.5 s
        if c.get("segments"):                              # jump cuts: frames per segment
            assert c["frames"] == sum(round((b - a) * c["fps"]) for a, b in c["segments"])
            assert c["start_s"] == c["segments"][0][0]
        else:
            assert c["frames"] == round(c["duration_s"] * c["fps"])
        assert c["kind"] in ("film", "stations")


def test_bad_clips_are_refused(tmp_path):
    p = tmp_path / "v.yaml"
    p.write_text("clips:\n  - {name: a, experiment: experiments/eindhoven_centre.yaml}\n")
    with pytest.raises(ValueError, match="needs a camera"):
        mv.load_clips(p)
    p.write_text("clips:\n  - {name: a, experiment: x.yaml, camera: {kind: tripod}}\n"
                 "  - {name: a, experiment: x.yaml, camera: {kind: tripod}}\n")
    with pytest.raises(ValueError, match="twice"):
        mv.load_clips(p)


def test_derived_experiment():
    clips = {c["name"]: c for c in mv.load_clips()}
    c = clips["eindhoven_cyclist"]            # a clip that sets its own traffic (the cyclists' showcase)
    exp = mv.derive_experiment(c, SERVER)
    assert exp["name"] == "video_eindhoven_cyclist"
    assert exp["map"]["name"] == "eindhoven_centre"            # the base's map, not the clip's name
    assert exp["server"]["port"] == 2500 and exp["server"]["launch"] is True
    assert exp["simulation"]["time"] == c["time"] and exp["simulation"]["weather"] == c["weather"]
    assert exp["simulation"]["real_time"] is False
    assert exp["traffic"]["cars_per_hour"] == 2400 and exp["traffic"]["bikes_per_hour"] == 3000
    assert exp["logging"]["carla_recorder"] is False and exp["logging"]["frames_every_s"] == 0
    f = exp["film"]
    assert f["start_s"] == c["start_s"] and f["duration_s"] == c["duration_s"] and f["fps"] == 25
    assert f["hold"] == c["hold"] and f["camera"] == c["camera"]
    assert exp["trials"][0]["duration_s"] == c["start_s"] + c["duration_s"] + c["tail_s"]
    rush = mv.derive_experiment(clips["eindhoven_rush_hour"], SERVER)
    drv = rush["trials"][0]["patch"]["participants"]["driver"]
    assert drv["route"] and drv["vehicle"] == "vehicle.mercedes.coupe_2020"      # a planned route (SUMO driver), its ego
    assert rush["traffic"]["cars_per_hour"] == "auto"      # the place's traffic (crowdtraffic.py), not hand numbers


def test_derived_experiment_folds_trial_and_stations():
    c = mv.load_clips()[0]
    c = dict(c, trial=1, set={}, time=None, weather=None)      # eindhoven_centre's dusk trial
    exp = mv.derive_experiment(c, SERVER)
    assert exp["simulation"]["weather"] == "WetCloudySunset" and exp["simulation"]["sun_altitude"] == 4
    assert exp["traffic"]["cars_per_hour"] == 3600
    st = {x["name"]: x for x in mv.load_clips()}["crossing_four_views"]
    exp = mv.derive_experiment(st, dict(SERVER, launch=False))
    assert "camera" not in exp["film"] and exp["film"]["attributes"]["motion_blur_intensity"] == 0
    assert exp["coupling"]["port"] == 2510 and exp["server"]["launch"] is False
    assert exp["simulation"]["real_time"] is True
    assert {p["role"] for p in exp["participants"] if p.get("station")} == {v["role"] for v in st["stations"]["views"]}
    rt = {x["name"]: x for x in mv.load_clips()}["robotaxi_passenger"]
    assert mv.derive_experiment(rt, SERVER)["trials"][0]["patch"]["participants"]["driver"]["station"] is False


def test_derived_experiments_have_known_keys():
    from coupledcarla import config, validate
    for c in mv.load_clips():
        raw = mv.derive_experiment(c, SERVER)
        rep = validate.Report() if hasattr(validate, "Report") else None
        if rep is None:
            pytest.skip("validator without Report")
        validate._keys(rep, raw, config.DEFAULTS)
        bad = [i for i in rep.items if "unknown key" in i[2]]
        assert not bad, (c["name"], bad)


def test_encode_command():
    cmd = mv.encode_cmd("f/%06d.jpg", "o.mp4", 25, 27, audio="a.wav", audio_ss=40.0, duration=20, scale=(960, 540),
                        filters=["drawtext=x"])
    s = " ".join(cmd)
    assert cmd[:3] == ["ffmpeg", "-nostdin", "-y"]     # -nostdin: no hang under timeout in a terminal
    assert "-framerate 25 -start_number 0 -i f/%06d.jpg" in s
    assert "-ss 40.000 -t 20.000 -i a.wav" in s           # the sound trimmed to the clip's start
    assert "scale=960:540:flags=lanczos,drawtext=x,format=yuv420p" in s
    for part in ("-c:v libx264", "-preset slow", "-crf 27", "-pix_fmt yuv420p", "-movflags +faststart",
                 "-c:a aac", "-b:a 96k", "-ac 2", "-shortest"):
        assert part in s
    silent = mv.encode_cmd("f/%06d.jpg", "o.mp4", 25, 28)
    assert "-an" in silent and "aac" not in " ".join(silent)


def test_poster_preview_remux_commands():
    assert "scale=640:-2:flags=lanczos" in " ".join(mv.poster_cmd("a.jpg", "p.jpg"))
    pv = " ".join(mv.preview_cmd("f/%06d.jpg", "p.webp", 25, 200, 3.5))
    assert "-start_number 200" in pv and "-t 3.5" in pv and "libwebp" in pv and "-loop 0" in pv
    rm = " ".join(mv.remux_cmd("v.mp4", "a.wav", "o.mp4", 30.0, 20))
    assert "-c:v copy" in rm and "-ss 30.000 -i a.wav" in rm


def test_caption_filter():
    f = mv.caption_filter("/t/title.txt", "/t/line.txt", 720, "/f/Sans.ttf", "/f/Bold.ttf", 7.0)
    assert len(f) == 2
    assert f[0].startswith("drawtext=fontfile='/f/Bold.ttf':textfile='/t/title.txt'")
    assert "expansion=none" in f[0] and "fontsize=26" in f[0] and "fontsize=18" in f[1]
    assert "if(lt(t,7)" in f[0]                                  # fades out after 7 s
    assert "fontsize=13" in mv.caption_filter("a", None, 360, "x", None)[0]
    assert mv.caption_lines({"name": "n", "caption": False}) is None
    assert mv.caption_lines({"name": "n", "title": "T", "place": "P", "role": "R", "caption": True}) == ("T", "P  ·  R")


def test_grid_index_and_frame_check():
    step, fps, ts0 = 0.02, 25.0, 1234.56
    kept = {}
    for i in range(400):                 # every tick renders; floating-point timestamps
        ts = ts0 - 1.0 + i * step + 1e-9 * (i % 7)
        k = film.grid_index(ts, ts0, fps, step)
        if k is not None and 0 <= k < 100 and k not in kept:
            kept[k] = (1000 + i, ts - ts0)
    assert sorted(kept) == list(range(100))
    chk = film.check_frames([(k, v[0], v[1]) for k, v in kept.items()], fps, step, 100)
    assert chk["even"] and chk["missing"] == [] and chk["frame_steps"] == [2]
    del kept[50]
    chk = film.check_frames([(k, v[0], v[1]) for k, v in kept.items()], fps, step, 100)
    assert chk["missing"] == [50]
    assert film.grid_index(ts0 + 0.02, ts0, fps, step) is None     # half-way between grid points: not kept


def test_camera_paths():
    c = (10.0, 20.0, 5.0)
    p0 = film.orbit_point(c, 30, 12, 0, 10, 0)
    assert p0 == pytest.approx((10.0, -10.0, 17.0))           # compass 0: north = CARLA -y
    p9 = film.orbit_point(c, 30, 12, 0, 10, 9)                 # 90 degrees later: east = +x
    assert p9[0] == pytest.approx(40.0) and p9[1] == pytest.approx(20.0)
    keys = [(0.0, (0.0, 0.0, 50.0)), (10.0, (100.0, 0.0, 20.0)), (20.0, (100.0, 100.0, 10.0))]
    assert film.path_point(keys, -1) == (0.0, 0.0, 50.0) and film.path_point(keys, 25) == (100.0, 100.0, 10.0)
    xs = [film.path_point(keys, t)[0] for t in np.linspace(0, 10, 30)]
    assert all(b >= a - 1e-6 for a, b in zip(xs, xs[1:]))      # goes one way
    assert film.offset_point((0, 0, 0), 0, -6, 0, 2) == pytest.approx((-6, 0, 2))
    assert film.offset_point((0, 0, 0), 90, 0, 1, 0) == pytest.approx((-1, 0, 0))   # right of yaw 90 (south) is west
    pitch, yaw = film.look_rotation((0, 0, 10), (10, 10, 0))
    assert yaw == pytest.approx(45) and pitch == pytest.approx(-math.degrees(math.atan2(10, math.hypot(10, 10))))
    assert film.angle_lerp(350, 10, 0.5) == pytest.approx(360)
    assert film.ease(0) == 0 and film.ease(1) == 1 and film.ease(0.5) == 0.5


def test_an_over_the_shoulder_camera_keeps_its_walker_in_the_picture():
    cam, walker = (0.0, 0.0, 1.5), (1.4, 0.0, 1.0)              # 1.4 m behind her, looking east along her walk
    car_beside = (2.0, 8.0, 1.0)                                  # the car she watched is now at her side (north)
    look = film.keep_in_view(cam, car_beside, walker, 80.0)
    _, yaw = film.look_rotation(cam, look)
    assert yaw == pytest.approx(30.0)                             # turned only as far as keeps her 30 deg in: 0.75 x 40
    assert film.keep_in_view(cam, (10.0, 2.0, 1.0), walker, 80.0) == (10.0, 2.0, 1.0)   # she is in view: unchanged
    p0, _ = film.look_rotation(cam, car_beside)
    assert film.look_rotation(cam, look)[0] == pytest.approx(p0)  # the pitch is kept


def test_film_spec_names_cameras():
    s = film.spec({"camera": {"kind": "tripod"}, "cameras": [{"kind": "orbit"}], "duration_s": 2, "fps": 25})
    assert [c["name"] for c in s["cameras"]] == ["main", "cam1"] and s["frames"] == 50


def test_station_plan_aligns_parity():
    frame0, step, fps = 1000, 0.02, 25
    odd = list(range(1301, 1900, 2))                      # the stations' common grid fell on odd frames
    views = {"a": odd, "b": [f for f in odd if f != 1311]}
    plan, start = mv.station_plan(views, frame0, 6.0, 20, fps, step)
    assert start == 1301 and plan["a"][:3] == [1301, 1303, 1305]
    assert plan["b"][5] is None and plan["b"][6] == 1313


def test_cut_between_cameras(tmp_path):
    a, b, c = (tmp_path / n for n in "abc")
    for d in (a, b, c):
        d.mkdir()
        for k in range(7):
            (d / f"{k:06d}.jpg").write_bytes(d.name.encode())
    out = mv.cut_frames([a, b, c], 7, tmp_path / "cut")
    assert [(out / f"{k:06d}.jpg").read_bytes() for k in range(7)] == [b"a", b"a", b"a", b"b", b"b", b"c", b"c"]
    assert mv.cut_frames([a, b], 7, tmp_path / "cut") == out and len(list(out.iterdir())) == 7     # made again


def test_cut_sound_follows_the_cameras():
    """Each camera's part of a cut clip is heard from that camera: the same frames cut_frames gives it."""
    tracks = [np.full((70, 2), v, np.float32) for v in (1.0, 2.0, 3.0)]
    out = mv.splice_cut(tracks, 7)                       # frames 0-2, 3-4, 5-6 (as in test_cut_between_cameras)
    assert out.shape == (70, 2) and out[:30, 0].tolist() == [1.0] * 30
    assert out[30:50, 0].tolist() == [2.0] * 20 and out[50:, 1].tolist() == [3.0] * 20
    assert tracks[0][40, 0] == 1.0                       # the first camera's track is left as it was


def test_edit_must_be_first_or_cut(tmp_path):
    p = tmp_path / "v.yaml"
    p.write_text("clips:\n  - {name: a, experiment: x.yaml, camera: {kind: tripod}, edit: fade}\n")
    with pytest.raises(ValueError, match="edit"):
        mv.load_clips(p)
    p.write_text("clips:\n  - {name: a, experiment: x.yaml, cameras: [{name: s}, {name: t}], edit: cut}\n")
    assert mv.load_clips(p)[0]["edit"] == "cut"


def test_fill_gaps(tmp_path):
    for k in (0, 1, 4):
        (tmp_path / f"{k:06d}.jpg").write_bytes(bytes([k]))
    assert mv.fill_gaps(tmp_path, 6) == [2, 3, 5]
    assert (tmp_path / "000003.jpg").read_bytes() == bytes([1]) and (tmp_path / "000005.jpg").read_bytes() == bytes([4])



def test_gap_verdict():
    assert mv.gap_verdict([283], 625) is None                  # one 40 ms hold: logged, encoded
    assert mv.gap_verdict([10, 200, 400], 625) is None
    assert "in a row" in mv.gap_verdict([100, 101, 102], 625)
    assert "of 625 frames missing" in mv.gap_verdict(list(range(0, 625, 50)), 625)


def test_compose_grid(tmp_path):
    Image = pytest.importorskip("PIL.Image")
    folders = {}
    for i, role in enumerate(("a", "b")):
        d = tmp_path / role
        d.mkdir()
        Image.new("RGB", (64, 36), (200 * i, 50, 50)).save(d / "00000010.jpg")
        folders[role] = d
    plan = {"a": [10, None], "b": [10, 10]}
    rep = mv.compose_grid(plan, folders, {"a": "A"}, tmp_path / "out", (128, 36), (2, 1))
    assert rep == {"a": 1, "b": 0}
    im = Image.open(tmp_path / "out" / "000001.jpg")
    assert im.size == (128, 36)


def test_trial_frame0(tmp_path):
    p = tmp_path / "frames.csv"
    p.write_text("timestamp;frame;actor_id\n0.100;205;1\n")
    assert mv.trial_frame0(p, 0.02) == 200


# -- offline sound -----------------------------------------------------------------------------------------------

def test_samples_per_tick_no_drift():
    times = [i * 0.02 for i in range(100)]
    n = filmaudio.samples_per_tick(times, 0.0, 44100)
    assert sum(n) == 2 * 44100 and set(n) == {882}
    n = filmaudio.samples_per_tick([0.0, 0.0333, 0.0667, 0.1], 0.0, 44100)
    assert sum(n) == round((0.1 + 0.0333) * 44100)


def test_listener_interpolation():
    track = [(0.0, 0, 0, 0, 350.0), (1.0, 10, 0, 2, 10.0)]
    x, y, z, yaw = filmaudio.listener_at(track, 0.5)
    assert (x, z) == (5, 1) and yaw == pytest.approx(360.0)
    assert filmaudio.listener_at(track, 5)[0] == 10


def _frames_csv(path, seconds=3.0, step=0.02):
    cols = ["timestamp", "frame", "actor_id", "kind", "role", "type_id", "pos_x", "pos_y", "pos_z", "rot_pitch",
            "rot_yaw", "rot_roll", "lat", "lon", "vel_x", "vel_y", "vel_z", "speed_kmh", "acc_x", "acc_y", "acc_z",
            "blinkers", "front_lights", "stop_lights", "throttle", "steer", "brake", "reverse", "hand_brake",
            "next_tl", "next_tl_dist", "next_tl_state", "ehmi"]
    with open(path, "w", newline="") as fh:
        w = csv.writer(fh, delimiter=";")
        w.writerow(cols)
        for i in range(int(seconds / step)):
            t = i * step
            row = dict.fromkeys(cols, "")
            # a car passing 4 m to the listener's right (+y), at 50 km/h along x
            row.update(timestamp=f"{t:.3f}", frame=100 + i, actor_id=7, kind="car", type_id="vehicle.audi.a2",
                       pos_x=f"{-20 + 13.9 * t:.3f}", pos_y="4", pos_z="0", rot_yaw="0", vel_x="13.9", vel_y="0",
                       vel_z="0", blinkers="0")
            w.writerow([row[c] for c in cols])


def test_offline_render(tmp_path):
    p = tmp_path / "frames.csv"
    _frames_csv(p)
    listener = [(0.0, 0.0, 0.0, 1.6, 0.0), (3.0, 0.0, 0.0, 1.6, 0.0)]     # facing +x: the car passes on the right
    x = filmaudio.render(p, 0.5, 2.5, listener=listener, sound={"ambience": {"db": 0}})
    assert x.shape == (2 * 44100, 2)
    rms = np.sqrt((x ** 2).mean(axis=0))
    assert rms.max() > 1e-4                 # the car is heard
    assert rms[1] > rms[0]                  # on the right
    y = filmaudio.normalise(x, -20.0)
    assert 20 * math.log10(float(np.sqrt((y.astype(float) ** 2).mean()))) == pytest.approx(-20.0, abs=1.0)
    assert np.abs(y).max() <= 1.0


def test_hears_first_participant():
    h = mv.hears_first_participant
    assert h({"kind": "stations"})
    assert h({"kind": "film", "camera": {"kind": "drone", "view": "fpv"}})
    assert not h({"kind": "film", "camera": {"kind": "drone", "view": "chase"}})
    assert h({"kind": "film", "camera": {"kind": "follow", "offset": [0.22, 0, 0.72]}})
    assert not h({"kind": "film", "camera": {"kind": "follow", "offset": [-8.5, 0, 3.4]}})
    assert not h({"kind": "film", "camera": {"kind": "orbit"}})


def test_realism_ignores_blind_semantic_samples(tmp_path):
    class Rig:
        sem_tags = [np.zeros((18, 32), np.uint8)] * 10       # all unlabeled: the semantic camera saw nothing
        dir = tmp_path
    assert film.realism(Rig, 10) == []
    Rig.sem_tags = [np.full((18, 32), 1, np.uint8)] * 10    # all road: an empty world
    assert film.realism(Rig, 10)


def test_realism_ignores_a_drone_cameras_frozen_semantic_samples(tmp_path):
    # on 0.9.16 the drone's semantic camera stays at the take-off spot; in a town it sees that street, not the clip
    class Rig:
        kind = "drone"
        sem_tags = [np.full((18, 32), 1, np.uint8)] * 10
        dir = tmp_path
    assert film.realism(Rig, 10) == []
    Rig.kind = "tripod"                                    # a fixed camera's samples count
    assert film.realism(Rig, 10)


@pytest.mark.parametrize("path", sorted((ROOT / "experiments" / "videos").glob("*.yaml")), ids=lambda p: p.name)
def test_every_clip_file_loads(path):
    """Each clip list parses and names an experiment that exists (a colon in a caption broke ships.yaml on win5090,
    2026-12-03, after the tests had passed)."""
    clips = mv.load_clips(path)
    assert clips
    for c in clips:
        if c.get("experiment"):
            assert (ROOT / c["experiment"]).exists(), c["experiment"]


# -- jump cuts (segments) -------------------------------------------------------------------------------------------

def test_film_segments_map_frames_across_cuts():
    fc = film.spec({"camera": {"kind": "orbit"}, "fps": 25, "segments": [[90, 98], [127, 136], [172, 180.5]]})
    assert fc["start_s"] == 90 and fc["duration_s"] == pytest.approx(25.5)
    segs = film.segment_frames(fc["segments"], 25.0)
    assert segs == [(0, 200, 90.0), (200, 225, 127.0), (425, 212, 172.0)]
    assert fc["frames"] == 637
    step = 0.02
    assert film.segment_index(90.0, segs, 25.0, step) == 0
    assert film.segment_index(97.96, segs, 25.0, step) == 199
    assert film.segment_index(98.0, segs, 25.0, step) is None          # skipped time
    assert film.segment_index(110.0, segs, 25.0, step) is None
    assert film.segment_index(127.0 + 1e-9, segs, 25.0, step) == 200   # the first frame after the cut
    assert film.segment_index(127.02, segs, 25.0, step) is None        # between grid points
    assert film.frame_time(425, segs, 25.0) == pytest.approx(172.0)
    assert film.cut_frames(segs) == [200, 425]
    kept = {k: (k * 2, film.frame_time(k, segs, 25.0)) for k in range(637)}
    assert not film.check_frames([(k, *v) for k, v in kept.items()], 25.0, step, 637)["even"]   # the cuts
    chk = film.check_frames([(k, *v) for k, v in kept.items()], 25.0, step, 637, cuts=film.cut_frames(segs))
    assert chk["even"] and chk["missing"] == []
    with pytest.raises(ValueError, match="before segment"):
        film.check_segments([[10, 20], [15, 30]])
    with pytest.raises(ValueError, match="shorter than 1 s"):
        film.check_segments([[10, 10.5]])
    assert film.spec({"camera": {"kind": "orbit"}, "start_s": 5, "duration_s": 4})["segments"] is None


def test_clip_segments_in_spec_trial_sound_and_marks(tmp_path):
    p = tmp_path / "v.yaml"
    p.write_text("clips:\n  - {name: a, experiment: experiments/shibuya_twin.yaml, camera: {kind: orbit},\n"
                 "     segments: [[90, 98], [127, 136]]}\n")
    c = mv.load_clips(p)[0]
    assert (c["start_s"], c["duration_s"], c["frames"]) == (90, 17, 425)
    assert mv.clip_end(c) == 136
    assert mv.skip_labels(c) == [(8.0, 29.0)]
    exp = mv.derive_experiment(c, SERVER)
    assert exp["trials"][0]["duration_s"] == pytest.approx(136 + c["tail_s"])
    assert exp["film"]["segments"] == [[90, 98], [127, 136]]
    mv.shift_segments(c, 92.0)          # the camera waited 2 s for its vehicle: everything moves with it
    assert c["segments"] == [[92.0, 100.0], [129.0, 138.0]] and c["start_s"] == 92.0
    a, b = np.ones((441, 2), np.float32), np.ones((882, 2), np.float32)
    x = mv.splice_segments([a, b], rate=44100, fade_s=0.004)
    assert x.shape == (1323, 2)
    assert x[0, 0] == pytest.approx(1.0) and x[440, 0] < 0.01 and x[441, 0] < 0.01 and x[-1, 0] == pytest.approx(1.0)
    f = tmp_path / "s.txt"
    flt = mv.skip_filter([(8.0, 29.0)], [f], 720, "/x/font.ttf")
    assert len(flt) == 1 and "between(t,8,10.5)" in flt[0] and "textfile=" in flt[0]
    p.write_text("clips:\n  - {name: a, experiment: x.yaml, kind: stations, stations: {views: [{role: r}]},\n"
                 "     segments: [[90, 98], [127, 136]]}\n")
    with pytest.raises(ValueError, match="segments are for film clips"):
        mv.load_clips(p)


def test_clip_qa_ignores_the_skipped_time():
    cc = importlib.util.spec_from_file_location("clip_check", ROOT / "tools" / "clip_check.py")
    clip_check = importlib.util.module_from_spec(cc)
    cc.loader.exec_module(clip_check)
    rep = {"ok": False, "blocking": 2, "problems": [
        {"check": "jump", "t": 110.0, "t_end": 110.0, "in_window": True, "blocking": True, "detail": ""},
        {"check": "overlap", "t": 130.0, "t_end": 131.0, "in_window": True, "blocking": True, "detail": ""},
        {"check": "jump", "t": 60.0, "t_end": 60.0, "in_window": False, "blocking": False, "detail": ""}]}
    clip_check.only_segments(rep, [(90.0, 98.0), (127.0, 136.0)])
    assert rep["blocking"] == 1 and not rep["ok"] and rep["counts_in_window"] == {"overlap": 1}
    assert rep["problems"][0]["in_window"] is False
    clip_check.add_frame_numbers(rep, 90.0, 25.0, film.segment_frames([(90.0, 98.0), (127.0, 136.0)], 25.0))
    assert rep["problems"][1]["frame"] == 200 + 75


def test_every_clip_is_filmed_with_carlas_own_clouds(tmp_path):
    """server.clouds is "half" (a little softer) for speed; a clip does not run in real time (real74, 2026-12-23)."""
    from coupledcarla import config, multigpu
    half = multigpu.CLOUDS["half"][0]
    for path in [mv.CLIPS] + sorted(mv.CLIPS.parent.glob("*clips*.yaml")):
        for c in mv.load_clips(path):
            exp = mv.derive_experiment(c, SERVER)
            assert exp["server"]["clouds"] == "stock", c["name"]
            assert half not in multigpu.console_commands(config._merge(config.DEFAULTS["server"], exp["server"]))
    p = tmp_path / "clips.yaml"        # a clips file with a `set` of its own, in its defaults and in the clip
    p.write_text("defaults: {set: {birds: {density: 1}}}\nclips:\n  - {name: a, experiment: "
                 "experiments/places/delft_centre_twin.yaml, set: {server: {quality: High}}, camera: {kind: fixed}}\n")
    (c,) = mv.load_clips(p)
    assert c["set"] == {"server": {"clouds": "stock", "quality": "High"}, "birds": {"density": 1}}
