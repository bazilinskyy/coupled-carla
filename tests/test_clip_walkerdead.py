"""Clip QA `walker_dead`: walkers that a vehicle killed (clipcheck.dead_events, dead_check). 2026-12-27: the clip
eindhoven_cyclist passed QA with 0 blocking problems while a mother and child fell dead 5 m in front of the camera."""
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))

from coupledcarla import clipcheck  # noqa: E402

HEAD = "timestamp;frame;actor_id;kind;role;type_id;pos_x;pos_y;pos_z;rot_pitch;rot_yaw;vel_x;vel_y;vel_z\n"
BIKE = "vehicle.citybike.0032"      # CARLA 1.0's, without a measured size


def _trial(tmp_path, events, walkers, bike_y=0.0, seconds=10.0, step=0.1, cam_yaw=0.0):
    """walkers {id: (x, y, from s, until s)}; a bicycle along y = bike_y at 5 m/s, x = 0 at 0 s, its
    logged speed 0 as the bridge places it; a camera at the origin,
    3 m up, looking along cam_yaw."""
    tmp_path.mkdir(exist_ok=True, parents=True)
    rows, cam = [HEAD], ["t;x;y;z;yaw;pitch\n"]
    for i in range(int(round(seconds / step)) + 1):
        t = round(i * step, 2)
        cam.append(f"{t};0;0;3;{cam_yaw};0\n")
        rows.append(f"{t};{i};90;sumo;;{BIKE};{5 * t:.2f};{bike_y};0.0;0;0;0;0;0\n")
        for aid, (x, y, a, b) in walkers.items():
            if a <= t <= b:
                rows.append(f"{t};{i};{aid};walker;;walker.pedestrian.0043;{x};{y};1.0;0;0;0;0;0\n")
    (tmp_path / "frames.csv").write_text("".join(rows))
    (tmp_path / "events.csv").write_text("timestamp;frame;event;actor_id;detail\n" + "".join(
        f"{t};0;{e};;{d}\n" for t, e, d in events))
    (tmp_path / "config.yaml").write_text("film: {fps: 25, camera: {name: main, kind: fixed, fov: 90}}\n"
                                          "simulation: {step: 0.1}\n")
    (tmp_path / "film" / "main").mkdir(parents=True)
    (tmp_path / "film" / "main" / "camera.csv").write_text("".join(cam))
    return tmp_path


def _dead(trial, t0=0.0, t1=10.0, **kw):
    rep = clipcheck.check_trial(trial, t0, t1, **kw)
    return rep, [p for p in rep["problems"] if p["check"] == "walker_dead"]


KILLED = (4.0, "crowd_killed", "7 crowd at 20.0, 1.2: vehicle 90 passed 0.85 m from it at 5.0 m/s at 4.0 s")
GONE = "crowd killed by a vehicle: removed once unseen"


def test_a_body_in_the_picture_blocks_with_its_place_time_and_vehicle(tmp_path):
    rep, hits = _dead(_trial(tmp_path, [KILLED, (4.0, "crowd_dead", f"7 {GONE}")], {"7": (20.0, 1.2, 0, 10)}))
    assert len(hits) == 1 and hits[0]["blocking"] and not rep["ok"]      # both events, one death
    assert hits[0]["t"] == pytest.approx(4.0) and hits[0]["t_end"] == pytest.approx(10.0)
    assert "20.0, 1.2" in hits[0]["what"] and "vehicle 90 passed 0.85 m" in hits[0]["what"]
    assert rep["metrics"]["dead_walkers"] == {"trial": 1, "window": 1, "seen": 1}


def test_a_death_logged_without_its_vehicle_gets_it_from_the_frames(tmp_path):
    """The Eindhoven case: the walker tipped over, so only crowd_dead was logged, with neither place nor vehicle."""
    _, hits = _dead(_trial(tmp_path, [(4.4, "crowd_dead", f"7 {GONE}")], {"7": (20.0, 1.2, 0, 10)}))
    d = hits[0]["detail"]
    assert hits[0]["blocking"] and d["vehicle"] == "90" and (d["x"], d["y"]) == (20.0, 1.2)
    assert 0.5 < d["gap_m"] < 1.2 and d["passed_t"] == pytest.approx(4.0, abs=0.3)


@pytest.mark.parametrize("walker, cam_yaw", [((20.0, 1.2, 0, 10), 180.0),       # behind the camera
                                             ((20.0, 1.2, 0, 10), 60.0)])       # past the picture's edge
def test_a_death_out_of_the_picture_is_a_note(tmp_path, walker, cam_yaw):
    rep, hits = _dead(_trial(tmp_path, [KILLED], {"7": walker}, cam_yaw=cam_yaw))
    assert len(hits) == 1 and hits[0]["in_window"] and not hits[0]["blocking"]
    assert rep["metrics"]["dead_walkers"] == {"trial": 1, "window": 1, "seen": 0}


def test_a_body_from_before_the_clip_blocks_until_it_is_removed(tmp_path):
    trial = _trial(tmp_path, [KILLED], {"7": (20.0, 1.2, 0, 7.0)})
    _, hits = _dead(trial, 6.0, 9.0)
    assert hits[0]["blocking"] and hits[0]["t"] == pytest.approx(6.0) and hits[0]["t_end"] == pytest.approx(7.0)
    rep, hits = _dead(trial, 7.5, 9.5)
    assert not hits[0]["blocking"] and rep["metrics"]["dead_walkers"] == {"trial": 1, "window": 0, "seen": 0}


def test_a_walker_taken_away_as_it_dies_is_a_note(tmp_path):
    """The crowd takes a dead walker away at once only where no camera sees it."""
    trial = _trial(tmp_path, [KILLED], {"7": (20.0, 1.2, 0, 4.0)})
    assert not _dead(trial)[1][0]["blocking"]
    trial = _trial(tmp_path / "b", [KILLED], {"7": (20.0, 1.2, 0, 4.3)})
    assert _dead(trial)[1][0]["blocking"]


def test_without_a_camera_log_it_says_so(tmp_path):
    trial = _trial(tmp_path, [KILLED], {"7": (20.0, 1.2, 0, 10)})
    (tmp_path / "film" / "main" / "camera.csv").unlink()
    s = (tmp_path / "frames.csv").read_text().replace(";90;sumo;;", ";90;participant;driver;")
    (tmp_path / "frames.csv").write_text(s)
    hit = _dead(trial)[1][0]
    assert hit["blocking"] and "no camera log" in hit["what"]


def test_a_body_only_in_the_time_cut_out_of_the_clip_does_not_block(tmp_path):
    trial = _trial(tmp_path, [KILLED], {"7": (20.0, 1.2, 0, 6.0)})
    assert not _dead(trial, spans=[(0.0, 3.5), (6.5, 10.0)])[1][0]["blocking"]
    assert _dead(trial, spans=[(0.0, 3.5), (5.5, 10.0)])[1][0]["blocking"]


def test_crossing_walkers_are_found_by_their_place(tmp_path):
    ev = [(4.0, "crossing_killed", "walker 3 at 20.0, 1.2: vehicle 90 passed 0.85 m from it at 5.0 m/s at 4.0 s"),
          (6.0, "crossing_dead", "walker 3 killed by a vehicle at 20.0, 1.2: replaced"),
          (8.0, "crossing_dead", "walker 3 killed by a vehicle at 40.0, -1.2: replaced")]
    rep, hits = _dead(_trial(tmp_path, ev, {"7": (20.0, 1.2, 0, 6)}))
    assert [h["detail"]["kind"] for h in hits] == ["crossing", "crossing"] and hits[0]["blocking"]
    assert hits[0]["t_end"] == pytest.approx(6.0) and hits[1]["detail"]["vehicle"] == "90"


def test_no_deaths_no_finding_and_a_failed_check_blocks(tmp_path):
    trial = _trial(tmp_path, [(4.0, "crowd_stuck", "7 crowd")], {"7": (20.0, 1.2, 0, 10)})
    rep, hits = _dead(trial)
    assert not hits and rep["metrics"]["dead_walkers"]["trial"] == 0
    (tmp_path / "events.csv").write_text("timestamp;frame;event;actor_id;detail\n4.0;0;crowd_dead;;7 " + GONE + "\n")
    s = (tmp_path / "frames.csv").read_text().replace("rot_yaw", "yaw_deg")
    rep = clipcheck.Report(0.0, 10.0)
    (tmp_path / "frames.csv").write_text(s)
    with pytest.raises(KeyError):
        clipcheck.dead_check(rep, trial, [(0.0, 10.0)], lambda *a: True, {}, {})


def test_a_clip_cut_between_cameras_tells_of_a_death_once(tmp_path):
    import json

    import clip_check
    t = tmp_path / "t"
    _trial(t, [(2.0, "crowd_killed", KILLED[2].replace("at 4.0 s", "at 2.0 s")),
               (6.0, "crowd_killed", KILLED[2].replace("7 crowd at 20.0", "8 crowd at -20.0").replace("at 4.0 s", "at 6.0 s"))],
           {"7": (20.0, 1.2, 0, 3.5), "8": (-20.0, 1.2, 0, 10)})
    (t / "film" / "b").mkdir()
    (t / "film" / "b" / "camera.csv").write_text((t / "film" / "main" / "camera.csv").read_text())
    (tmp_path / "c").mkdir()
    (tmp_path / "c" / "run.json").write_text(json.dumps({"trial_dir": str(t)}))
    clip = {"name": "c", "kind": "film", "edit": "cut", "start_s": 1, "duration_s": 8, "fps": 25,
            "cameras": [{"name": "main"}, {"name": "b"}]}
    rep, _ = clip_check.check_clip(clip, tmp_path)
    hits = [p for p in rep["problems"] if p["check"] == "walker_dead"]
    assert [(p["detail"]["walker"], p["blocking"], p["in_window"]) for p in hits] == [("7", True, True), ("8", False, True)]
    assert rep["counts_in_window"]["walker_dead"] == 2
    assert rep["metrics"]["dead_walkers"] == {"trial": 2, "window": 2, "seen": 1}


def test_the_audit_reports_it_too(tmp_path):
    import behaviour_audit
    trial = _trial(tmp_path, [KILLED], {"7": (20.0, 1.2, 0, 10)})
    rep = behaviour_audit.audit(trial, 0.0, 10.0)
    hits = [p for p in rep["problems"] if p["check"] == "clip:walker_dead"]
    assert len(hits) == 1 and hits[0]["blocking"] and hits[0]["ids"] == ["7", "90"] and hits[0]["sub"] == "crowd"
