"""The 2026-11-29 clip fixes: the SUMO driver's car gets onto the road and films only once there (egostart.py,
film.py), clip QA fails a car that is underground, never moves or stands (clipcheck.py), chase cameras keep trees
off their boom and follow a placed car without bouncing (film.py), the drone bot pans slowly (droneinput.py), every
clip has a local time and the sun of its place's time zone (make_videos.py, realworld.py), left-hand twins get a
left-hand SUMO net (mapbuild.py). No CARLA, no SUMO."""
import csv
import json
import math
import sys
import types
from datetime import datetime, timedelta, timezone
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))

from coupledcarla import clipcheck, egostart, film, mapbuild, realworld  # noqa: E402
from coupledcarla import droneinput as di  # noqa: E402
from coupledcarla import dronemodel as dm  # noqa: E402


# -- egostart: the insertion spot, escalation, on the road, ready to film -------------------------------------------

def test_spot_blockers_finds_bodies_on_the_insertion_stretch():
    # the ego (4.7 m) goes in with its front at 30 m: stretch 30 - 4.7 - 3 = 22.3 .. 38
    rows = [("bike", 26.0, 1.8), ("car_ahead", 45.0, 4.5), ("car_behind", 21.0, 4.5), ("bus", 40.0, 12.0),
            ("ego_other", 30.0, 4.7)]
    got = egostart.spot_blockers(rows, 30.0, 4.7, keep={"ego_other"})
    assert got == ["bike", "bus"]          # the bus's tail reaches back to 28 m; the others are clear
    assert "car_behind" in egostart.spot_blockers(rows, 30.0, 4.7, behind=6.0)


def test_escalation_order():
    done = set()
    assert egostart.escalate(0.5, done) is None
    assert egostart.escalate(1.2, done) == "clear_wide"
    done.add("clear_wide")
    assert egostart.escalate(2.0, done) is None
    assert egostart.escalate(3.5, done) == "free_pos"
    done.add("free_pos")
    assert egostart.escalate(7.0, done) == "free_lane"
    done.add("free_lane")
    assert egostart.escalate(60.0, done) is None


def test_on_road_and_readiness():
    assert egostart.on_road(-13.1, 16.4, 0.3)[0] is False            # the hidden spawn, 29.5 m down
    assert "under the road" in egostart.on_road(-13.1, 16.4, 0.3)[1]
    assert egostart.on_road(16.5, 16.4, 0.2)[0]
    assert not egostart.on_road(16.5, 16.4, 6.0)[0]                   # beside the road
    assert not egostart.on_road(16.5, None, None)[0]
    rd = egostart.Readiness(ready_s=1.0, move_m=1.0, wait_ok_s=8.0, moving=False)
    assert not rd.update(20.0, (0.0, 0.0), False, "SUMO has not inserted it yet")
    assert not rd.update(20.5, (0.0, 0.0), True)                       # just appeared
    assert not rd.update(21.6, (0.5, 0.0), True)                       # on for 1.1 s but moved 0.5 m
    assert rd.update(21.8, (1.5, 0.0), True)                           # moved: ready
    # moving (the default): a car that crept 1.2 m to a stop line and waits there is not ready until it drives
    mv = egostart.Readiness()
    ready = [mv.update(20.0 + 0.1 * k, (min(1.2, 0.03 * k), 0.0), True) for k in range(0, 200)]
    assert not any(ready)
    assert any(mv.update(40.0 + 0.1 * k, (1.2 + 0.6 * k, 0.0), True) for k in range(1, 20))
    # a jolt of the standing car is not pulling away: twin_shibuya 2026-12-05, the taxi at the red dropped and
    # rocked 0.75 m in 0.4 s at 50 Hz before the bridge put it back (the clip started on the red, 24 s early)
    jt = egostart.Readiness()
    jolt = [0.0, 0.0, 0.05, 0.25, 0.45, 0.6, 0.7, 0.72, 0.6, 0.4, 0.2, 0.0]       # m from its spot, every 0.04 s
    ready = [jt.update(20.0 + 0.02 * k, (-min(1.2, 0.01 * k), 0.0), True) for k in range(0, 120)]   # crept 1.2 m
    ready += [jt.update(30.0 + 0.02 * k, (-1.2, 0.0), True) for k in range(0, 13)]
    ready += [jt.update(30.26 + 0.04 * k, (-1.2 - d, 0.0), True) for k, d in enumerate(jolt)]
    ready += [jt.update(30.8 + 0.02 * k, (-1.2, 0.0), True) for k in range(0, 100)]
    assert not any(ready)
    # pulling away (1.5 m/s2 from standstill): ready within about 1.2 s
    go = [jt.update(33.0 + 0.02 * k, (-1.2 - 0.75 * (0.02 * k) ** 2, 0.0), True) for k in range(1, 100)]
    assert any(go) and go.index(True) * 0.02 <= 1.3
    rd2 = egostart.Readiness(ready_s=1.0, move_m=1.0, wait_ok_s=8.0, moving=False)
    for k in range(0, 90):                                             # queued at a red light from the start
        ok = rd2.update(10.0 + 0.1 * k, (5.0, 5.0), True)
    assert ok


# -- clip QA: the filmed car -----------------------------------------------------------------------------------------

COLS = ["timestamp", "frame", "actor_id", "kind", "role", "type_id", "pos_x", "pos_y", "pos_z", "rot_pitch",
        "rot_yaw", "rot_roll", "lat", "lon", "vel_x", "vel_y", "vel_z", "speed_kmh"]


def _trial(tmp_path, ego, others=(), events=()):
    (tmp_path / "sumo").mkdir()
    (tmp_path / "sumo" / "sumo.log").write_text("")
    with open(tmp_path / "events.csv", "w") as f:
        f.write("timestamp;frame;event;actor_id;detail\n")
        for t, name, aid in events:
            f.write(f"{t};0;{name};{aid};driver\n")
    with open(tmp_path / "frames.csv", "w", newline="") as f:
        w = csv.writer(f, delimiter=";")
        w.writerow(COLS)
        for i in range(0, 500):
            t = i * 0.02
            x, y, z = ego(t)
            w.writerow([f"{t:.3f}", i, 1, "participant", "driver", "vehicle.tesla.model3", x, y, z, 0, 0, 0, 0, 0,
                        0, 0, 0, 0])
            for aid, (ox, oy, oz) in others:
                w.writerow([f"{t:.3f}", i, aid, "car", "", "vehicle.audi.a2", ox + 5 * t, oy, oz, 0, 0, 0, 0, 0,
                            5, 0, 0, 18])
    (tmp_path / "config.yaml").write_text(json.dumps({"simulation": {"step": 0.02}, "film": {
        "fps": 25, "camera": {"name": "main", "kind": "follow", "target": "driver"}}}))


def _ego_checks(rep):
    return [p for p in rep["problems"] if p["check"] == "ego" and p["blocking"]]


def test_qa_fails_a_clip_with_carlas_own_street_furniture(tmp_path):
    """2026-12-26: US banners and a second row of lamps in two clips of a generated map, and no check said so."""
    _trial(tmp_path, lambda t: (8.0 * t, 0.0, 16.4))

    def found():
        rep = clipcheck.check_trial(tmp_path, 2.0, 8.0, camera=None, fov=90.0, every=1)
        return [p for p in rep["problems"] if p["check"] == "carla_furniture" and p["blocking"]]
    assert found() == []                                        # no summary
    (tmp_path / "summary.json").write_text(json.dumps({"trial": 0}))
    assert found() == []
    (tmp_path / "summary.json").write_text(json.dumps({"carla_street_furniture": {"BP_StreetLightODR": 1082}}))
    assert len(found()) == 1 and "1082 BP_StreetLightODR" in str(found()[0])


def test_qa_fails_a_filmed_drone_that_never_takes_off(tmp_path):
    """2026-12-26 crossing_four_views: the drone pilot's quarter showed the ground for the whole clip and passed."""
    _trial(tmp_path, lambda t: (8.0 * t, 0.0, 16.4))

    def drones(phase):
        with open(tmp_path / "drones.csv", "w") as f:
            f.write("timestamp;frame;drone;kind;role;phase\n")
            for i in range(100):
                f.write(f"{i * 0.1:.3f};{i};pilot;drone;pilot;{phase(i * 0.1)}\n")
                f.write(f"{i * 0.1:.3f};{i};ai0;ai_drone;;landed\n")

    def grounded(viewers):
        rep = clipcheck.check_trial(tmp_path, 2.0, 8.0, camera=None, viewers=viewers, fov=90.0, every=1)
        return [p for p in rep["problems"] if p["check"] == "drone_grounded" and p["blocking"]]
    drones(lambda t: "landed")
    assert len(grounded(("driver", "pilot"))) == 1
    assert not grounded(("driver",))                      # nobody sees through it
    drones(lambda t: "crashed")                           # crashed before the clip, or lying there
    assert len(grounded(("driver", "pilot"))) == 1
    drones(lambda t: "crashed" if t < 5.0 else "landed")  # and "on the ground, ready" again
    assert len(grounded(("driver", "pilot"))) == 1
    drones(lambda t: "landed" if t < 7.0 else "flying")   # takes off in the clip
    assert not grounded(("driver", "pilot"))


def test_qa_fails_a_hidden_car_that_never_moves(tmp_path):
    _trial(tmp_path, lambda t: (251.3, 87.2, -13.1), others=[(7, (240.0, 80.0, 16.4)), (8, (260.0, 95.0, 16.3))])
    rep = clipcheck.check_trial(tmp_path, 2.0, 8.0, camera=None, viewers=("driver",), fov=90.0, every=1)
    what = " ".join(p["what"] for p in _ego_checks(rep))
    assert not rep["ok"] and "underground" in what and "never moves" in what


def test_qa_fails_a_car_that_stands_most_of_the_window_and_one_that_left_its_road(tmp_path):
    _trial(tmp_path, lambda t: (min(t, 3.0) * 8.0, 0.0, 16.4), others=[(7, (0.0, 20.0, 16.4))],
           events=[(6.0, "reset_to_lane", 1)])
    rep = clipcheck.check_trial(tmp_path, 2.0, 9.0, camera=None, viewers=("driver",), fov=90.0, every=1)
    what = " ".join(p["what"] for p in _ego_checks(rep))
    assert "stands still" in what and "reset to lane" in what
    ok = clipcheck.check_trial(tmp_path, 2.0, 9.0, camera=None, viewers=("driver",), fov=90.0, every=1,
                               max_still_share=0.95)
    assert "stands still" not in " ".join(p["what"] for p in _ego_checks(ok))


def test_qa_passes_a_car_that_drives_on_its_road(tmp_path):
    _trial(tmp_path, lambda t: (8.0 * t, 0.0, 16.4), others=[(7, (0.0, 20.0, 16.4))])
    rep = clipcheck.check_trial(tmp_path, 2.0, 9.0, camera=None, viewers=("driver",), fov=90.0, every=1)
    assert not _ego_checks(rep), rep["problems"]



def test_qa_fails_a_trial_that_ended_before_the_window(tmp_path):
    # 2026-12-15: a trial that crashed 2 s in passed clip QA with nothing to judge in its 91-189 s window
    _trial(tmp_path, lambda t: (8.0 * t, 0.0, 16.4))                        # logged up to 9.98 s
    rep = clipcheck.check_trial(tmp_path, 2.0, 9.0, camera=None, viewers=("driver",), fov=90.0, every=1)
    assert not [p for p in rep["problems"] if p["check"] == "trial"]
    late = clipcheck.check_trial(tmp_path, 8.0, 15.0, camera=None, viewers=("driver",), fov=90.0, every=1)
    assert not late["ok"] and [p for p in late["problems"] if p["check"] == "trial" and p["blocking"]]
    gone = clipcheck.check_trial(tmp_path, 20.0, 25.0, camera=None, viewers=("driver",), fov=90.0, every=1)
    assert not gone["ok"] and "logged nothing" in " ".join(p["what"] for p in gone["problems"])


def test_qa_bodies_on_different_levels_do_not_touch(tmp_path):
    # Shibuya 2026-12-06: a bus on the expressway 16 m above read as "0.05 m" from a van below; the car catching up
    # drives through the driver's car only when both are on one level
    for z, touch in ((16.4, True), (32.4, False)):
        d = tmp_path / str(z)
        d.mkdir()
        _trial(d, lambda t: (8.0 * t, 0.0, 16.4), others=[(7, (10.0, 0.0, z))])
        rep = clipcheck.check_trial(d, 2.0, 9.0, camera=None, viewers=("driver",), fov=90.0, every=1)
        assert any(p["check"] == "overlap" for p in rep["problems"]) == touch

def test_qa_underground_by_its_own_road_height_when_alone():
    series = [(0.02 * i, {"x": 0.3 * i, "y": 0.0, "z": (16.0 if i > 100 else -14.0), "role": "driver",
                          "kind": "participant"}) for i in range(400)]
    got = clipcheck.ego_problems(series, 1.0, 7.0, around=lambda t: [], z_road=16.0)
    assert any("underground" in w for _, _, w in got)
    assert clipcheck.ego_problems(series, 3.0, 7.0, around=lambda t: [], z_road=16.0) == []


def _station_trial(tmp_path, ego, others, tl=("", "")):
    """frames.csv with the light columns: ego(t) -> (x, y, z); others [(aid, kind, type_id, f(t) -> (x, y, z))];
    tl: the driver's (next_tl_dist, next_tl_state) on every row."""
    cols = COLS + ["next_tl", "next_tl_dist", "next_tl_state"]
    _trial(tmp_path, ego)
    with open(tmp_path / "frames.csv", "w", newline="") as f:
        w = csv.writer(f, delimiter=";")
        w.writerow(cols)
        for i in range(0, 500):
            t = i * 0.02
            x, y, z = ego(t)
            w.writerow([f"{t:.3f}", i, 1, "participant", "driver", "vehicle.lincoln.mkz", x, y, z] + [0] * 9
                       + ["468" if tl[1] else "", tl[0], tl[1]])
            for aid, kind, type_id, pos in others:
                ox, oy, oz = pos(t)
                w.writerow([f"{t:.3f}", i, aid, kind, "pilot" if kind == "drone" else "", type_id, ox, oy, oz]
                           + [0] * 9 + ["", "", ""])


def test_qa_a_drone_overhead_does_not_put_the_driver_underground(tmp_path):
    # audit77 2026-12-13, crossing_four_views: av1 and the pilot's drone 26.6 m up were the only two actors within
    # 40 m of the driver; the median of the two took the drone and the driver read "22 m below the road"
    _station_trial(tmp_path, lambda t: (8.0 * t, 0.0, 4.6),
                   [(7, "agent", "vehicle.tesla.model3", lambda t: (8.0 * t + 20.0, 3.0, 4.6)),
                    (9, "drone", "drone.consumer", lambda t: (8.0 * t - 10.0, -1.0, 26.6))])
    rep = clipcheck.check_trial(tmp_path, 2.0, 9.0, camera=None, viewers=("driver",), fov=90.0, every=1)
    assert not any("underground" in p["what"] for p in _ego_checks(rep)), rep["problems"]
    # a car really under the road among cars still fails
    d = tmp_path / "hidden"
    d.mkdir()
    _station_trial(d, lambda t: (8.0 * t, 0.0, -20.0),
                   [(7, "agent", "vehicle.tesla.model3", lambda t: (8.0 * t + 20.0, 3.0, 4.6)),
                    (8, "car", "vehicle.audi.a2", lambda t: (8.0 * t - 15.0, 3.0, 4.6)),
                    (9, "drone", "drone.consumer", lambda t: (8.0 * t - 10.0, -1.0, 26.6))])
    rep = clipcheck.check_trial(d, 2.0, 9.0, camera=None, viewers=("driver",), fov=90.0, every=1)
    assert any("underground" in p["what"] for p in _ego_checks(rep))


def test_qa_a_driver_waiting_at_its_red_is_not_stranded(tmp_path):
    # audit77 2026-12-13, town10_four_views: the driver station stood 15.5 s of the window at its red (light 468,
    # 11 m ahead) and read as "stands still"; at a green (or with no light) the same standing still fails
    ego = (lambda t: (min(t, 2.5) * 8.0, 0.0, 0.5))
    for tl, ok in ((("11.2", "r"), True), (("11.2", "y"), True), (("11.2", "G"), False), (("", ""), False),
                   (("140.0", "r"), False)):
        d = tmp_path / f"{tl[1] or 'none'}{tl[0]}"
        d.mkdir()
        _station_trial(d, ego, [(7, "car", "vehicle.audi.a2", lambda t: (0.0, 20.0, 0.5))], tl=tl)
        rep = clipcheck.check_trial(d, 4.0, 9.5, camera=None, viewers=("driver",), fov=90.0, every=1)
        what = " ".join(p["what"] for p in _ego_checks(rep))
        assert ("stands still" not in what and "never moves" not in what) == ok, (tl, what)


def test_clip_check_reads_the_films_real_start(tmp_path):
    import clip_check
    (tmp_path / "film").mkdir()
    (tmp_path / "film" / "film.json").write_text(json.dumps({"start_s": 27.4}))
    assert clip_check.film_start(tmp_path, 25) == pytest.approx(27.4)
    assert clip_check.film_start(tmp_path / "nothing", 25) == 25.0
    assert clip_check.clip_args({"kind": "film", "camera": {"kind": "follow"}, "qa": {"max_still_share": 0.8}}) == \
        {"camera": "main", "max_still_share": 0.8}


# -- chase cameras: trees, walls seen coming, a placed car's velocity --------------------------------------------------

def _beech(x, y, z=0.0, scale=0.5):
    return film.tree_shape(x, y, z, 0.0, scale, [8.02, 7.67, 9.42], [0.47, 0.12, 9.39])


def test_tree_shape_and_segment():
    sh = _beech(0.0, 0.0)
    cx, cy, tx, ty, tr, base, cz, rv, rh, top = sh
    assert top == pytest.approx(9.41, abs=0.05) and base == pytest.approx(2.82, abs=0.1)
    assert rh == pytest.approx(3.5, abs=0.1) and tr >= 0.25
    assert film.segment_hits_tree((-10, 0, 5.5), (10, 0, 5.5), [sh]) is not None      # through the crown
    assert film.segment_hits_tree((-10, 0, 1.5), (10, 0, 1.5), [sh]) is not None      # into the trunk
    assert film.segment_hits_tree((-10, 6, 1.5), (10, 6, 1.5), [sh]) is None          # beside it, under the crown
    items = [[0, 1.0, 2.0, 0.0, 0.0, 0.5, "tree"], [1, 5.0, 5.0, 0.0, 0.0, 1.0, "lamp"]]
    shapes = film.tree_shapes(items, ["/Game/Beech", "/Game/Lamp"],
                              {"/Game/Beech": {"ext": [8.02, 7.67, 9.42], "off": [0.47, 0.12, 9.39]}})
    assert len(shapes) == 1 and shapes[0][2:4] == (1.0, 2.0)


def test_tree_dolly_moves_in_and_down_under_an_overhanging_crown():
    off = (-8.5, 0.0, 3.4)
    # a street tree beside the lane, its crown over the camera's spot 7 m behind the car
    grid = film.TreeGrid([_beech(-7.0, 1.0)])
    k, now = film.tree_dolly([(0.0, 0.0, 0.0, 0.0)], off, grid)
    assert k < 1.0 and now == k
    f, r, u = film.dolly_offset(off, k)
    cam = film.offset_point((0, 0, 0), 0.0, f, r, u)
    assert film.segment_hits_tree((0, 0, film.TREE_PIVOT_UP), cam, grid.near((0, 0, 1.6), cam)) is None
    # no tree: the configured offset; a tree coming up 1 s ahead: smaller share ahead, full share now
    assert film.tree_dolly([(0.0, 0.0, 0.0, 0.0)], off, film.TreeGrid([]))[0] == 1.0
    k2, now2 = film.tree_dolly([(-40.0, 0.0, 0.0, 0.0), (1.5, 0.0, 0.0, 0.0)], off, grid)
    assert now2 == 1.0 and k2 < 1.0


def test_dolly_step_is_smooth():
    k, kv = film.dolly_step(None, 0.0, 0.4, 1.0, 0.02)
    assert k == 1.0
    seq = [k]
    for _ in range(40):
        k, kv = film.dolly_step(k, kv, 0.4, 1.0, 0.02)
        seq.append(k)
    steps = [a - b for a, b in zip(seq, seq[1:])]
    assert max(steps) < 0.05 and seq[-1] < 0.6 and steps[0] < steps[5]      # starts gently
    k, kv = film.dolly_step(1.0, 0.0, 0.3, 0.3, 0.02)     # not seen coming: fast, but not in one frame
    assert 0.3 < k < 0.99


def test_dolly_offset_ends():
    assert film.dolly_offset((-8.5, 0.0, 3.4), 1.0) == pytest.approx((-8.5, 0.0, 3.4))
    f, r, u = film.dolly_offset((-8.5, 0.0, 3.4), 0.0)
    assert f == pytest.approx(-8.5 * film.DOLLY_NEAR) and u == pytest.approx(film.DOLLY_LOW_M)


def test_boom_pulls_in_smoothly_when_seen_coming_and_fast_when_not():
    k, kv = 1.0, 0.0
    seq = []
    for _ in range(40):                     # a wall 0.6 s ahead: in smoothly (a gentle start), never past what is clear
        k, kv = film.boom_step(k, kv, 1.0, 0.4, 0.02, 0.6)
        seq.append(k)
    steps = [a - b for a, b in zip([1.0] + seq, seq)]
    assert 0.4 < seq[-1] < 0.6 and all(st >= -1e-9 for st in steps) and steps[0] < steps[8]
    k, kv = film.boom_step(0.9, 0.0, 0.3, 0.3, 0.02, 0.6)      # appeared without warning: at most 5 % beyond
    assert k <= 0.3 + film.BOOM_OVERSHOOT + 1e-9
    assert film.boom_step(None, 0.0, 0.7, 0.2, 0.02, 0.6) == (0.7, 0.0)
    # only a vehicle in the way: no jump (the camera jumped 0.9 m in a frame behind the taxi at Shibuya's red,
    # 2026-12-03), in over BOOM_IN_S
    k, kv, seq = 0.9, 0.0, []
    for _ in range(60):
        k, kv = film.boom_step(k, kv, 0.3, 0.3, 0.02, 0.6, hard=False)
        seq.append(k)
    steps = [a - b for a, b in zip([0.9] + seq, seq)]
    assert max(steps) < 0.05 and seq[-1] < 0.35


def test_follow_camera_measures_a_placed_cars_velocity():
    """A car the bridge places with physics off reports velocity 0 while it moves: the follow camera's spring then
    lagged 3 m and snapped back every 0.5 s (twin_salamanca). The velocity comes from its positions now."""
    rig = types.SimpleNamespace(_vel=None)
    v = None
    for k in range(60):
        t = 0.02 * k
        v = film.Rig._measured_velocity(rig, (7.5 * t, 0.0, 0.0), (0.0, 0.0, 0.0), t)
    assert v[0] == pytest.approx(7.5, abs=0.05)
    p, pv = (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)
    worst = 0.0
    for k in range(1, 200):                 # the spring fed that velocity keeps up (no 3 m lag, no reset)
        t = 0.02 * k
        target = (7.5 * t, 0.0, 0.0)
        p, pv = film.steady_step(p, pv, target, (7.5, 0.0, 0.0), 0.02, film.POS_SMOOTH_S)
        worst = max(worst, abs(target[0] - p[0])) if k > 120 else worst
    assert worst < 0.2                      # one tick behind (7.5 m/s x 0.02 s)
    p, pv = (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)
    for k in range(1, 50):                  # fed velocity 0 (as before): over 3 m behind within 1 s
        p, pv = film.steady_step(p, pv, (7.5 * 0.02 * k, 0.0, 0.0), (0.0, 0.0, 0.0), 0.02, film.POS_SMOOTH_S)
    assert 7.5 * 0.02 * 49 - p[0] > film.STEADY_RESET_M


# -- drone bot: slow pans -----------------------------------------------------------------------------------------

def test_drone_bot_turns_at_most_its_yaw_rate():
    bot = di.BotPilot([(0, 0, 30), (-100, 5, 30)], speed=7.0, start_s=0.0, max_yaw_deg_s=25.0,
                      airframe_yaw_rate=dm.CONSUMER.max_yaw_rate)
    st = bot.sticks(1.0, (0, 0, 30), (0, 0, 0), 0.0)        # the next point is behind: full turn wanted
    assert abs(st.yaw) * math.degrees(dm.CONSUMER.max_yaw_rate) == pytest.approx(25.0, abs=0.5)
    q = dm.Quadrotor(dm.CONSUMER, (0, 0, 0), 0.0)
    hold = di.Hold()
    worst = 0.0
    prev = q.yaw
    for k in range(1500):
        st = bot.sticks(0.02 * k, q.pos, q.vel, q.yaw)
        q.command(**di.pilot_command(st, q.pos, q.vel, q.yaw, q.on_ground, dm.CONSUMER, hold=hold))
        q.step(0.02)
        d = (q.yaw - prev + math.pi) % (2 * math.pi) - math.pi
        worst = max(worst, abs(math.degrees(d)) / 0.02)
        prev = q.yaw
    assert worst < 40.0                     # 25 deg/s commanded, the attitude loop's overshoot included
    old = di.BotPilot([(0, 0, 30), (-100, 5, 30)], speed=7.0)
    assert abs(old.sticks(1.0, (0, 0, 30), (0, 0, 0), 0.0).yaw) == 1.0


# -- clips: a local time for every clip, the sun of the place's zone ---------------------------------------------------

def test_every_clip_has_a_local_time_from_its_when():
    import make_videos as mv
    assert mv.clip_time({"time": "2026-06-17 17:15"}) == "2026-06-17 17:15"
    assert mv.clip_time({"time": "09:30"}) == f"{mv.CLIP_DATE} 09:30"
    assert mv.clip_time({"when": "weekday 17:20, June"}) == f"{mv.CLIP_DATE} 17:20"
    assert mv.clip_time({"when": "midday"}) == f"{mv.CLIP_DATE} 12:30"
    assert mv.clip_time({"when": "night, heavy rain"}) == f"{mv.CLIP_DATE} 23:00"
    assert mv.clip_time({"time": "now"}) == "now"
    for c in mv.load_clips():
        exp = mv.derive_experiment(c, {"port": 2000})
        assert exp["simulation"].get("time"), c["name"]


def test_zone_table_and_offsets():
    assert realworld.zone_of(40.96, -5.66) == "Europe/Madrid"
    assert realworld.zone_of(35.66, 139.70) == "Asia/Tokyo"
    assert realworld.zone_of(51.44, 5.48) == "Europe/Amsterdam"
    assert realworld.zone_of(0.0, -150.0) is None
    try:
        import zoneinfo
        zoneinfo.ZoneInfo("Europe/Madrid")
    except Exception:  # noqa: BLE001 - no tz database on this machine
        pytest.skip("no tz database")
    assert realworld.local_offset(40.96, -5.66, datetime(2026, 9, 22, 12, 30)) == 7200      # CEST
    assert realworld.local_offset(40.96, -5.66, datetime(2026, 1, 22, 12, 30)) == 3600      # CET
    assert realworld.local_offset(35.66, 139.70, datetime(2026, 9, 22, 12, 30)) == 9 * 3600


def test_midday_clips_have_a_high_sun():
    """Every CARLA 1.0 clip's sun at its local time and place: 'midday' clips well up in the southern sky (the
    scramble clip had no time and a low orange sun)."""
    import yaml
    import make_videos as mv
    try:
        import zoneinfo
        zoneinfo.ZoneInfo("Asia/Tokyo")
    except Exception:  # noqa: BLE001
        pytest.skip("no tz database")
    for c in mv.load_clips():
        if str(c.get("carla")) != "1.0":
            continue
        exp = yaml.safe_load((ROOT / c["experiment"]).read_text())
        pats = (c.get("patch") or {}).get("participants") or {}
        ll = None
        for p in exp.get("participants") or []:
            sp = (pats.get(p.get("role")) or {}).get("spawn") or p.get("spawn") or {}
            if "lat" in sp:
                ll = (sp["lat"], sp["lon"])
                break
        assert ll, c["name"]
        local = datetime.strptime(mv.clip_time(c), "%Y-%m-%d %H:%M")
        utc = local - timedelta(seconds=realworld.local_offset(*ll, local))
        alt, az = realworld.sun_position(ll[0], ll[1], utc.replace(tzinfo=timezone.utc))
        if "midday" in str(c.get("when")):
            assert alt > 35 and 120 < az < 240, (c["name"], alt, az)
        assert alt > 20, (c["name"], alt)


# -- left-hand twins: a left-hand SUMO net ---------------------------------------------------------------------------

def test_left_hand_opendrive_needs_a_left_hand_net(tmp_path):
    xodr = ('<?xml version="1.0"?><OpenDRIVE><header/><road id="1" rule="LHT" length="50" junction="-1">'
            '<planView/></road></OpenDRIVE>')
    (tmp_path / "map.xodr").write_text(xodr)
    (tmp_path / "map.net.xml").write_text('<net version="1.20"><location netOffset="0,0"/></net>')
    assert mapbuild.xodr_lefthand(tmp_path / "map.xodr")
    mapbuild.stamp_net(tmp_path)
    ok, why = mapbuild.net_status(tmp_path)
    assert not ok and "left" in why
    (tmp_path / "map.net.xml").write_text('<net version="1.20" lefthand="true"><location netOffset="0,0"/></net>')
    mapbuild.stamp_net(tmp_path)              # --lefthand alone (before 2026-12-01): one-sided roads mirrored
    ok, why = mapbuild.net_status(tmp_path)
    assert not ok and "mirrored" in why
    mapbuild.stamp_net(tmp_path, lht=True)    # sides swapped first (lhtxodr.py)
    assert mapbuild.net_status(tmp_path)[0]
    (tmp_path / "map.xodr").write_text(xodr.replace(' rule="LHT"', ""))
    assert not mapbuild.xodr_lefthand(tmp_path / "map.xodr")


# -- interactions: near misses between road users ------------------------------------------------------------------

def _row(kind, typ, x, y, yaw=0.0, z=16.0):
    return {"kind": kind, "role": "", "type": typ, "x": x, "y": y, "z": z, "yaw": yaw}


def _samples(fn, n=50, dt=0.04):
    return [(round(k * dt, 2), fn(k * dt)) for k in range(n)]


def test_interactions_flag_a_car_brushing_past_a_cyclist():
    # a car at 8 m/s passing a cyclist at 4 m/s, bodies 0.2 m apart (centres 1.55 m: car 2.24 / 2 + bike 0.8 / 2)
    s = _samples(lambda t: {"c": _row("car", "vehicle.ue4.bmw.grandtourer", -4 + 8 * t, 0.0),
                            "b": _row("bike", "vehicle.gazelle.omafiets", 4 * t, 1.72)})
    sizes = {**clipcheck_sizes()}
    got = clipcheck.interactions(s, sizes, {"passenger": 2.3, "bicycle": 0.8})
    assert got and all(d["why"] == "pass" and d["classes"] == ("bike", "car") for _, _, d in got)
    assert min(d["gap"] for _, _, d in got) < 0.5
    # the same pass 1.2 m apart is normal
    s = _samples(lambda t: {"c": _row("car", "vehicle.ue4.bmw.grandtourer", -4 + 8 * t, 0.0),
                            "b": _row("bike", "vehicle.gazelle.omafiets", 4 * t, 2.72)})
    assert not clipcheck.interactions(s, sizes, {"passenger": 2.3, "bicycle": 0.8})


def test_interactions_ignore_queues_meeting_traffic_and_other_levels():
    sizes = clipcheck_sizes()
    mw = {"passenger": 2.3, "bicycle": 0.8}
    queue = _samples(lambda t: {"a": _row("car", "vehicle.kia.niro", 3 * t, 0.0),
                                "b": _row("car", "vehicle.kia.niro", 3 * t - 6.0, 0.0)})
    assert not clipcheck.interactions(queue, sizes, mw)
    meet = _samples(lambda t: {"a": _row("car", "vehicle.kia.niro", -10 + 10 * t, 0.0),
                               "b": _row("car", "vehicle.kia.niro", 10 - 10 * t, 3.2, yaw=180.0)})
    assert not clipcheck.interactions(meet, sizes, mw)          # two lanes, 1.2 m between them, closing fast
    over = _samples(lambda t: {"a": _row("car", "vehicle.kia.niro", -10 + 10 * t, 0.0),
                               "b": _row("car", "vehicle.kia.niro", 10 - 10 * t, 0.0, yaw=180.0, z=24.0)})
    assert not clipcheck.interactions(over, sizes, mw)          # an expressway above the street
    head_on = _samples(lambda t: {"a": _row("car", "vehicle.kia.niro", -6 + 8 * t, 0.0),
                                  "b": _row("walker", "walker.pedestrian.0001", 2.0, 0.5)}, n=30)
    got = clipcheck.interactions(head_on, sizes, mw)
    assert any(d["why"] == "ttc" and d["classes"] == ("car", "walker") for _, _, d in got)


def test_interactions_ignore_a_walker_shifting_its_feet_beside_a_standing_car():
    # Shibuya 2026-11-29: the walker's root jumped 0.12 m in one tick ("13 km/h" from two samples) 0.3 m from a Mini
    # waiting at the light; neither was moving
    sizes = clipcheck_sizes()
    step = _samples(lambda t: {"c": _row("car", "vehicle.mini.cooper", 0.0, 0.0),
                               "w": _row("walker", "walker.pedestrian.0040", 1.5, 1.72 - (0.12 if t > 0.9 else 0.0)
                                         - (0.04 if t > 0.94 else 0.0))})
    assert not clipcheck.interactions(step, sizes, {"passenger": 2.3, "bicycle": 0.8})



def test_interactions_ignore_a_walker_weaving_past_a_standing_car():
    # Shibuya scramble 2026-12-06: a walker hurrying at the car's side (2.2 m/s) turned along it 0.3 m off ("0.55 s to
    # collision" against a car waiting at its red); contact with it is the overlap check's
    sizes = clipcheck_sizes()
    mw = {"passenger": 2.3, "bicycle": 0.8}

    def weave(t, v=2.2, stop=1.5):     # the car's side 0.95 m from its centre, the walker 0.25 m round
        y = max(4.0 - v * t, stop)
        x = v * max(0.0, t - (4.0 - stop) / v)
        return {"c": _row("car", "vehicle.kia.niro", 0.0, 0.0),
                "w": _row("walker", "walker.pedestrian.0001", -2.0 + x, y, yaw=-90.0)}
    assert not clipcheck.interactions(_samples(weave, n=60), sizes, mw)
    # a walker stepping out in front of a moving car is still a collision course
    moving = _samples(lambda t: {"c": _row("car", "vehicle.kia.niro", -8.0 + 8.0 * t, 0.0),
                                 "w": _row("walker", "walker.pedestrian.0001", 2.0, 3.0 - 1.5 * t, yaw=-90.0)}, n=40)
    assert any(d["why"] == "ttc" for _, _, d in clipcheck.interactions(moving, sizes, mw))

def clipcheck_sizes():
    from coupledcarla import drivers
    s = dict(drivers.sizes("1.0"))
    s.update(drivers.sizes())
    return s


def test_bikes_are_wider_in_sumo_by_their_side_space():
    from coupledcarla import drivers
    a = drivers.size_attrs("vehicle.gazelle.omafiets", "bicycle")
    w = float(a.split('width="')[1].split('"')[0])
    body = min(clipcheck_sizes()["vehicle.gazelle.omafiets"]["width"], drivers.MAX_WIDTH["bicycle"])
    assert abs(w - (body + 2 * drivers.BIKE_SIDE_M)) < 0.01


def test_boom_does_not_pull_in_for_a_vehicle_on_the_line_ahead(monkeypatch):
    """The boom's look-ahead (0.6 s) casts its ray on today's world: a bus following the taxi into the scramble box
    lay on it, and the boom pulled in to 0.18 with a jolt the clip QA flagged (2026-12-01). A vehicle there moves on
    with the target: only what stands still is seen coming."""
    ns = types.SimpleNamespace
    monkeypatch.setitem(sys.modules, "carla", ns(Location=lambda x, y, z: ns(x=x, y=y, z=z)))
    ahead_x = 20.0

    def cast_ray(a, b, label):
        if abs(a.x - ahead_x) < 1e-6:         # only the look-ahead ray hits it, 3 m from its pivot
            return [ns(label=label, location=ns(x=a.x - 3.0, y=a.y, z=a.z))]
        return []

    def run(label):
        rig = film.Rig.__new__(film.Rig)
        rig.name, rig.boom, rig.target = "main", 1.0, ns(bounding_box=ns(location=ns(z=0.7), extent=ns(z=0.7)))
        rig.film = ns(world=ns(cast_ray=lambda a, b: cast_ray(a, b, label)), t=0.0, log=lambda m: None)
        loc, pos = (0.0, 0.0, 0.0), (-8.5, 0.0, 3.4)
        for _ in range(25):
            rig._boom(loc, pos, 0.04, 0.6, ahead=((ahead_x, 0.0, 0.0), (ahead_x - 8.5, 0.0, 3.4)))
        return rig.boom
    assert run("CityObjectLabel.Bus") > 0.98                  # a vehicle: no pull-in
    assert run("CityObjectLabel.Buildings") < 0.6             # a wall coming: in smoothly beforehand


def _box_rig(monkeypatch, box, label="CityObjectLabel.Bus", gaps=None):
    """A follow rig behind a taxi at the origin (heading +x) whose boom rays meet an axis-aligned box (x0, x1, y0, y1,
    z1) standing on the ground; gaps(t, a, b) True lets a ray through (a bus's windows)."""
    ns = types.SimpleNamespace
    monkeypatch.setitem(sys.modules, "carla", ns(Location=lambda x, y, z: ns(x=x, y=y, z=z)))
    x0, x1, y0, y1, z1 = box

    def cast_ray(a, b):
        if gaps is not None and gaps(rig.film.t, a, b):
            return []
        p, q = (a.x, a.y, a.z), (b.x, b.y, b.z)
        t0, t1 = 0.0, 1.0
        for i, (lo, hi) in enumerate(((x0, x1), (y0, y1), (0.0, z1))):
            d = q[i] - p[i]
            if abs(d) < 1e-12:
                if not lo <= p[i] <= hi:
                    return []
                continue
            u, v = sorted(((lo - p[i]) / d, (hi - p[i]) / d))
            t0, t1 = max(t0, u), min(t1, v)
            if t0 > t1:
                return []
        return [ns(label=label, location=ns(x=p[0] + (q[0] - p[0]) * s, y=p[1] + (q[1] - p[1]) * s,
                                            z=p[2] + (q[2] - p[2]) * s)) for s in (t0, t1)]
    rig = film.Rig.__new__(film.Rig)
    rig.name, rig.boom, rig.target = "main", None, ns(bounding_box=ns(location=ns(z=0.75), extent=ns(z=0.75)))
    rig.film = ns(world=ns(cast_ray=cast_ray), t=0.0, log=lambda m: None)
    return rig


def _run_boom(rig, seconds=10.0, dt=0.04):
    loc, pos = (0.0, 0.0, 0.0), (-8.5, 0.0, 3.4)
    out = []
    for i in range(int(seconds / dt)):
        rig.film.t = i * dt
        out.append((rig.film.t, rig._boom(loc, pos, dt, 0.6, ahead=(loc, pos)), rig.boom, getattr(rig, "_raise", 0.0)))
    return out


def test_boom_never_puts_the_camera_inside_a_vehicle_beside_the_target(monkeypatch):
    """A minibus crossed the boom 0.6 m from its pivot: BOOM_MIN put the camera 1.5 m out, inside the bus's cab
    (main56 twin_shibuya, 2026-12-05). In front of the hit instead."""
    box = (-6.0, -0.6, -1.0, 1.0, 3.5)                    # its front 0.6 m behind the pivot, taller than the rises
    for t, cam, k, r in _run_boom(_box_rig(monkeypatch, box)):
        assert not (box[0] < cam[0] < box[1] and box[2] < cam[1] < box[3] and 0.0 < cam[2] < box[4]), (t, cam)


def test_boom_rise_does_not_cycle_while_a_bus_stays_behind(monkeypatch):
    """The boom cycle (Faye, 2026-12-05: the chase camera pulling in and out every ~2.2 s): a ray grazing a bus
    behind the taxi got through its windows now and then, the rise dropped, the camera came down into the bus's line
    and rose again. Once up for a vehicle, it stays up while the vehicle stays."""
    box = (-12.0, -6.0, -1.2, 1.2, 3.4)                   # a bus behind, cleared by the 1.5 m rise

    def windows(t, a, b):                                 # the unraised line slips through for 0.3 s every 0.8 s
        return (t % 0.8) < 0.3 and b.z < 3.5
    run = _run_boom(_box_rig(monkeypatch, box, gaps=windows), seconds=12.0)
    late = [(k, r) for t, cam, k, r in run if t > 4.0]
    assert min(r for k, r in late) > 1.4                  # stays up
    assert max(k for k, r in late) - min(k for k, r in late) < 0.05      # the boom does not pull in and out


# -- clip QA: over the kerb ------------------------------------------------------------------------------------------

def _two_roads(x, y, z):
    """Driving lanes |y| < 3.5 and |y - 20| < 3.5 (the others' road); metres outside them."""
    return max(0.0, min(abs(y), abs(y - 20.0)) - 3.5)


def _kerb(rep):
    return [p for p in rep["problems"] if p["check"] == "kerb" and p["in_window"]]


def test_qa_finds_the_followed_car_over_the_kerb(tmp_path):
    # twin_shibuya, 2026-12-05: the taxi cut a sharp left turn with its rear 1.2-1.5 m over the corner pavement and
    # the clip passed QA: nothing looked at where a body is against the map's lanes
    _trial(tmp_path, lambda t: (8.0 * t, 0.0 if t < 4.0 or t > 6.0 else 4.2, 16.4), others=[(7, (0.0, 20.0, 16.4))])
    rep = clipcheck.check_trial(tmp_path, 2.0, 9.0, camera=None, viewers=("driver",), fov=90.0, every=1,
                                lanes=_two_roads)
    got = _kerb(rep)
    assert len(got) == 1 and "driver" in got[0]["what"] and got[0]["in_view"], got
    assert got[0]["t"] == pytest.approx(4.0, abs=0.15) and got[0]["t_end"] == pytest.approx(6.0, abs=0.15)
    assert got[0]["blocking"] and not rep["ok"]
    assert rep["metrics"]["kerb"]["followed_max_m"] == pytest.approx(4.2 + 1.0 - 0.15 - 3.5, abs=0.15)


def test_qa_passes_cars_on_their_lanes_and_a_brief_corner_touch(tmp_path):
    # in lane, 0.4 m nearer the edge than the middle; then a corner 0.6 m over it for 0.2 s (a junction's gap
    # between two lanes in the map): neither is a car on the pavement
    _trial(tmp_path, lambda t: (8.0 * t, 2.0 if not 5.0 < t < 5.2 else 3.2, 16.4), others=[(7, (0.0, 20.0, 16.4))])
    rep = clipcheck.check_trial(tmp_path, 2.0, 9.0, camera=None, viewers=("driver",), fov=90.0, every=1,
                                lanes=_two_roads)
    assert not _kerb(rep), _kerb(rep)
    assert rep["metrics"]["kerb"]["followed_max_m"] == pytest.approx(0.55, abs=0.1)      # measured, too brief
    assert "kerb: followed car up to" in "\n".join(clipcheck.summary_lines("x", rep))


def test_qa_finds_another_car_in_view_over_the_kerb_and_says_when_it_could_not_look(tmp_path):
    _trial(tmp_path, lambda t: (8.0 * t, 0.0, 16.4), others=[(7, (0.0, 25.0, 16.4))])
    rep = clipcheck.check_trial(tmp_path, 2.0, 9.0, camera=None, viewers=("driver",), fov=90.0, every=1,
                                lanes=_two_roads)
    got = _kerb(rep)
    assert len(got) == 1 and "car 7" in got[0]["what"] and got[0]["blocking"] == clipcheck.KERB_BLOCKS_OTHERS
    plain = clipcheck.check_trial(tmp_path, 2.0, 9.0, camera=None, viewers=("driver",), fov=90.0, every=1)
    assert plain["metrics"]["kerb"] == {"checked": False} and not _kerb(plain)
    assert clipcheck.lane_probe(tmp_path / "no.xodr") is None


XODR = """<?xml version="1.0" standalone="yes"?>
<OpenDRIVE><header revMajor="1" revMinor="4" name="t" version="1"/>
<road name="r" length="100" id="1" junction="-1"><link/>
<planView><geometry s="0" x="0" y="0" hdg="0" length="100"><line/></geometry></planView>
<elevationProfile><elevation s="0" a="0" b="0" c="0" d="0"/></elevationProfile><lateralProfile/>
<lanes><laneSection s="0">
<left><lane id="2" type="sidewalk" level="false"><link/><width sOffset="0" a="2" b="0" c="0" d="0"/></lane>
<lane id="1" type="driving" level="false"><link/><width sOffset="0" a="3.5" b="0" c="0" d="0"/></lane></left>
<center><lane id="0" type="driving" level="false"><link/></lane></center>
<right><lane id="-1" type="driving" level="false"><link/><width sOffset="0" a="3.5" b="0" c="0" d="0"/></lane>
<lane id="-2" type="sidewalk" level="false"><link/><width sOffset="0" a="2" b="0" c="0" d="0"/></lane></right>
</laneSection></lanes></road></OpenDRIVE>
"""


def test_lane_probe_measures_against_the_opendrive_lanes(tmp_path):
    pytest.importorskip("carla")
    (tmp_path / "map.xodr").write_text(XODR)
    out = clipcheck.lane_probe(tmp_path / "map.xodr")
    assert out is not None and clipcheck.lane_probe(tmp_path / "map.xodr") is out
    assert out(50.0, 0.0, 0.5) == 0.0 and out(50.0, -3.0, 0.5) == 0.0 and out(50.0, 3.0, 0.5) == 0.0
    assert out(50.0, 4.5, 0.5) == pytest.approx(1.0, abs=0.05)       # on the sidewalk (CARLA y: xodr's right)
    assert out(50.0, -4.5, 0.5) == pytest.approx(1.0, abs=0.05)


def test_fpv_lens_sits_ahead_of_its_own_rotor_discs():
    """twin_drones (2026-12-12): the level FPV lens sat between the front rotors, and their blades flashed into the
    top corners whenever the drone pitched forward. Every point of every rotor disc stays behind the lens at any tilt
    up to the airframe's limit."""
    import numpy as np
    from coupledcarla import drones
    for af in (dm.CONSUMER, dm.INDUSTRIAL):
        ahead = drones.fpv_lens_ahead(af)
        worst = 0.0
        for tilt in np.linspace(-af.max_tilt, af.max_tilt, 15):
            for a in dm.ANGLES:
                cx, cy = af.arm * math.cos(a), af.arm * math.sin(a)
                for b in np.linspace(0, 2 * math.pi, 36, endpoint=False):
                    x, z = cx + af.rotor_radius * math.cos(b), 0.05 * af.size
                    worst = max(worst, x * math.cos(tilt) + z * math.sin(abs(tilt)))
        assert ahead > worst, (af.name, ahead, worst)


def test_in_view_knows_the_frame_s_bottom_edge():
    """A camera 18 m up, 3.4 deg down, 70 deg wide (the Hoek van Holland station clip, 2026-12-14) does not see the
    ground under it: walkers and bikes leaving 23 m from its foot were counted as vanishing in view."""
    from coupledcarla import clipcheck as cc
    cam = (0.0, 0.0, 0.0, 25.0, 0.0, -3.4)                     # t, x, y, z (18 m over ground at z 7), yaw, pitch
    assert cc.in_view(cam, 23.0, 0.0, 70.0)                     # without a height: as before
    assert not cc.in_view(cam, 23.0, 0.0, 70.0, z=7.0)          # under the bottom edge
    assert cc.in_view(cam, 60.0, 0.0, 70.0, z=7.0)              # far enough out to be in the picture
    assert not cc.in_view(cam, 40.0, 60.0, 70.0, z=7.0)         # beside it: as before
    low = (0.0, 0.0, 0.0, 9.0, 0.0, -2.0)                       # 2 m up: the same walker is in view
    assert cc.in_view(low, 23.0, 0.0, 70.0, z=7.0)


def test_a_camera_films_its_next_choice_when_the_model_is_not_there():
    """eindhoven_cyclist: the city bike once its rider's logo jacket is gone, else the hybrid."""
    fm = film.Film.__new__(film.Film)
    there = {"type:crossbike": "hybrid", "bike": "any", "driver": "car"}
    fm.actor = lambda name, near=None: there.get(name)
    c = {"kind": "follow", "target": "type:omafiets", "else_target": ["type:crossbike", "bike"]}
    assert fm.target_of(c) == "hybrid"
    there["type:omafiets"] = "city bike"
    assert fm.target_of(c) == "city bike"
    assert fm.target_of({"kind": "follow", "target": "driver"}) == "car"
    assert fm.target_of({"kind": "tripod", "look": "driver"}) == "car"
    assert fm.target_of({"kind": "follow", "target": "type:tandem"}) is None


def test_a_bike_on_its_cycle_path_is_ready_far_from_the_driving_lane(monkeypatch):
    # eindhoven_cyclist (2026-12-23): 7 m beside Vestdijk's lane the clip waited its whole max_wait_s for a riding bike
    from coupledcarla import geo
    V = types.SimpleNamespace
    monkeypatch.setattr(geo, "nearest_waypoint", lambda cmap, x, y: V(
        transform=V(location=V(x=x, y=0.0, z=0.0)), lane_width=3.5))

    def ready(wheels, ids=(7,)):
        fm = film.Film.__new__(film.Film)
        fm.cmap, fm.fc, fm.parts, fm._ready = None, {}, {}, {}
        fm.rigs = [V(kind="follow", name="main", c={"target": "bike"})]
        out = []
        for i in range(100):
            t, aid = i * 0.05, ids[i * len(ids) // 100]
            a = V(id=aid, type_id="vehicle.any", attributes={"number_of_wheels": wheels},
                  get_location=lambda: V(x=5.0 * t, y=8.8, z=0.0))
            fm.target_of = lambda c: a
            out.append(not fm.not_ready(t, V(find=lambda i: None)))
        return out
    assert ready("2")[-1] and not any(ready("4"))
    switched = ready("2", ids=(7, 8))
    assert switched[49] and not switched[51] and switched[-1]      # another bike: counted from its own start
