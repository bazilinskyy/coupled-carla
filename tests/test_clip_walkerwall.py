"""Clip QA `walker_wall`: a walker told to walk that keeps pressing into a building (clipcheck.walker_check,
walkerspace.pressing). 2026-12-19 twin_salamanca: a walker walked face first into a facade and slid along it 6 s in
view; walker_stuck saw her get somewhere and the clip passed QA with 0 blocking problems."""
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from coupledcarla import clipcheck, inbuildings, walkerspace  # noqa: E402

HEAD = "timestamp;frame;kind;role;type_id;actor_id;pos_x;pos_y;pos_z;rot_yaw;vel_x;vel_y\n"


def _trial(tmp_path, walkers, seconds=10.0, step=0.2):
    """frames.csv and walker_intents.csv of walkers {id: (pos(t) -> (x, y), yaw, commanded speed)}."""
    rows, intents = [HEAD], ["t;actor_id;cmd;src\n"]
    n = int(round(seconds / step))
    for i in range(n + 1):
        t = round(i * step, 2)
        for aid, (pos, yaw, cmd) in walkers.items():
            x, y = pos(t)
            yaw_t = yaw(t) if callable(yaw) else yaw
            rows.append(f"{t:.2f};{i};walker;;walker.pedestrian.0030;{aid};{x:.3f};{y:.3f};1.0;{yaw_t:.1f};0;0\n")
            if i % 2 == 0:
                intents.append(f"{t:.2f};{aid};{cmd(t) if callable(cmd) else cmd:.2f};crowd\n")
    (tmp_path / "frames.csv").write_text("".join(rows))
    (tmp_path / "walker_intents.csv").write_text("".join(intents))
    return tmp_path


def _facade():
    """A building whose north facade is the line y = 0 (it lies at y < 0)."""
    return inbuildings.Footprints([(-50.0, -20.0, 50.0, 0.0, [(-50.0, -20.0), (50.0, -20.0), (50.0, 0.0),
                                                              (-50.0, 0.0)], "b")])


def test_a_walker_sliding_face_first_along_a_facade_blocks_in_view(tmp_path):
    trial = _trial(tmp_path, {
        "7": (lambda t: (0.25 * t, 0.6), -95.0, 1.3),         # faces the facade, slides 0.25 m/s along it
        "8": (lambda t: (1.3 * t - 5.0, 3.0), 0.0, 1.3)})      # walks along the pavement
    rep = clipcheck.Report(0.0, 10.0)
    clipcheck.walker_check(rep, trial, 0.0, 10.0, [], 90.0, lambda t, x, y: True, _facade())
    hits = [p for p in rep.problems if p["check"] == "walker_wall"]
    assert len(hits) == 1 and "walker 7" in hits[0]["what"] and "a building" in hits[0]["what"]
    assert hits[0]["blocking"] and hits[0]["t_end"] - hits[0]["t"] >= clipcheck.WALL_BLOCK_S
    assert rep.metrics["walkers"]["pressing_walkers"] == 1
    assert not [p for p in rep.problems if p["check"] == "walker_stuck"]     # she got somewhere: stuck missed her


def test_a_short_press_or_one_out_of_view_does_not_block(tmp_path):
    trial = _trial(tmp_path, {
        "7": (lambda t: (0.25 * t, 0.6) if t < 2.5 else (0.625 + 1.3 * (t - 2.5), 0.6),
              lambda t: -95.0 if t < 2.5 else 0.0, 1.3)}, seconds=6.0)
    rep = clipcheck.Report(0.0, 6.0)
    clipcheck.walker_check(rep, trial, 0.0, 6.0, [], 90.0, lambda t, x, y: True, _facade())
    assert not any(p["blocking"] for p in rep.problems if p["check"] == "walker_wall")
    trial = _trial(tmp_path, {"7": (lambda t: (0.25 * t, 0.6), -95.0, 1.3)})
    rep = clipcheck.Report(0.0, 10.0)
    clipcheck.walker_check(rep, trial, 0.0, 10.0, [], 90.0, lambda t, x, y: False, _facade())
    hits = [p for p in rep.problems if p["check"] == "walker_wall"]
    assert hits and not hits[0]["blocking"]


def test_a_walker_told_to_walk_and_held_three_seconds_blocks(tmp_path):
    """2026-12-25: the check counts from the command to walk; standing before it is no excuse and no charge. Held from
    then on for 3.0 s, sliding a little along what holds it or standing dead still, it blocks a clip."""
    def told(t):
        return 1.3 if t >= 4.0 else 0.0

    def go(slide):
        return lambda t: (slide * min(max(0.0, t - 4.0), 3.0), 0.6 + 1.3 * max(0.0, t - 7.0))

    def facing(t):
        return -90.0 if t < 7.0 else 90.0
    for slide, checks in ((0.25, {"walker_wall"}), (0.0, {"walker_wall", "walker_stuck"})):
        trial = _trial(tmp_path, {"7": (go(slide), facing, told)}, seconds=12.0)
        rep = clipcheck.Report(0.0, 12.0)
        clipcheck.walker_check(rep, trial, 0.0, 12.0, [], 90.0, lambda t, x, y: True, _facade())
        hits = {p["check"]: p for p in rep.problems if p["blocking"]}
        assert set(hits) == checks, slide
        assert all(p["t"] >= 3.8 and p["t_end"] - p["t"] >= 3.0 for p in hits.values())
    # standing for 4 s and off as soon as told: nothing
    trial = _trial(tmp_path, {"7": (lambda t: (0.0, 0.6 + 1.3 * max(0.0, t - 4.2)), 90.0, told)}, seconds=8.0)
    rep = clipcheck.Report(0.0, 8.0)
    clipcheck.walker_check(rep, trial, 0.0, 8.0, [], 90.0, lambda t, x, y: True, _facade())
    assert not rep.problems


def test_a_walker_in_an_arcade_has_no_building_edge_ahead():
    walls = walkerspace.building_ahead(_facade())
    assert walls(0.0, 0.6, 0.0, -1.0) is not None and math.isclose(walls(0.0, 0.6, 0.0, -1.0), 0.6)
    assert walls(0.0, -5.0, 0.0, -1.0) == -1.0                # inside the footprint (an arcade): no edge ahead
    assert walls(0.0, 0.6, 1.0, 0.0) is None                  # along the facade
