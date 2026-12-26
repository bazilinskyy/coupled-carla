"""The crossing crowd's speed against its density (coupledcarla/crowdflow.py, tools/crowd_flow.py)."""
import json
import math
import random

import pytest

from coupledcarla import crowdflow as F
from coupledcarla import scramble as S
from tools import crowd_flow

AREA = math.pi * F.RADIUS_M ** 2


def walk(speed, seconds=4.0, dt=0.1, x0=0.0, y=0.0, crossing=True, who="a"):
    """Frames of one walker going east at a steady speed."""
    return [(round(k * dt, 3), {who: (x0 + speed * k * dt, y, crossing)}) for k in range(int(seconds / dt) + 1)]


def merge(*runs):
    out = {}
    for run in runs:
        for t, now in run:
            out.setdefault(t, {}).update(now)
    return sorted(out.items())


# --- density ----------------------------------------------------------------------------------------------------------

def test_density_counts_the_others_in_the_circle():
    d = F.densities({"a": (0.0, 0.0), "b": (1.0, 0.0), "c": (5.0, 0.0)})
    assert d["a"] == pytest.approx((1 / AREA, 1 / AREA))
    assert d["c"] == (0.0, 0.0)                       # alone: nobody within 1.5 m, and it does not count itself


def test_density_circle_edge_and_cells():
    pts = {"a": (0.0, 0.0), "in": (1.49, 0.0), "out": (1.51, 0.0), "far_cell": (-1.4, -0.4)}
    assert F.densities(pts)["a"][0] == pytest.approx(2 / AREA)        # a neighbour across a cell border counts


def test_strangers_leave_out_the_walkers_own_group():
    pts = {"a": (0.0, 0.0), "b": (0.7, 0.0), "c": (0.0, 1.0)}
    d = F.densities(pts, groups={"a": 1, "b": 1})
    assert d["a"] == pytest.approx((2 / AREA, 1 / AREA))
    assert d["c"] == pytest.approx((2 / AREA, 2 / AREA))              # c has no group: both are strangers


def test_density_of_a_crowd_standing_at_random_is_the_crowds():
    rng, rho, side = random.Random(4), 1.2, 30.0
    pts = {i: (rng.uniform(0, side), rng.uniform(0, side)) for i in range(int(rho * side * side))}
    d = F.densities(pts)
    inner = [d[i][0] for i, (x, y) in pts.items() if 2 < x < side - 2 and 2 < y < side - 2]
    assert sum(inner) / len(inner) == pytest.approx(rho, rel=0.06)


# --- samples ----------------------------------------------------------------------------------------------------------

def test_a_steady_walker_gives_its_speed():
    rows = F.samples(walk(1.2), free=1.3)
    assert len(rows) == 13                             # from 1.0 s on, every 0.25 s, to 4.0 s
    assert {r["speed_mps"] for r in rows} == {1.2}
    assert rows[0]["t"] == 1.0 and rows[0]["free_mps"] == 1.3 and rows[0]["density"] == 0.0


def test_speed_is_the_path_walked_not_the_straight_line():
    frames = [(round(k * 0.1, 1), {"a": (0.1 * k, 0.3 * (k % 2), True)}) for k in range(21)]
    rows = F.samples(frames, free=1.3)
    assert rows[0]["speed_mps"] == pytest.approx(math.hypot(0.1, 0.3) / 0.1, rel=0.01)       # 3.16, not 1.0


def test_no_sample_before_a_walker_has_crossed_for_the_window():
    late = [(t, {"a": (p[0], p[1], t >= 2.0)}) for t, now in walk(1.0) for p in [now["a"]]]
    rows = F.samples(late, free=1.3)
    assert rows and min(r["t"] for r in rows) == 3.0


def test_those_not_crossing_count_for_the_density_only():
    frames = merge(walk(1.0), walk(1.0, y=1.0, crossing=False, who="kerb"))
    rows = F.samples(frames, free=1.3)
    assert {r["walker"] for r in rows} == {"a"}
    assert rows[0]["density"] == pytest.approx(1 / AREA, abs=0.001)


def test_no_speed_across_a_hole_in_the_log():
    frames = [f for f in walk(1.0, seconds=8.0) if not 2.0 < f[0] < 5.0]
    ts = [r["t"] for r in F.samples(frames, free=1.3)]
    assert ts and not any(2.0 < t < 6.0 for t in ts)


def test_hurried_spans_and_free_speed_per_walker():
    frames = merge(walk(1.0), walk(2.0, y=10.0, who="b"))
    rows = F.samples(frames, free={"a": 1.3, "b": 1.5}, hurried={"b": [(0.0, 2.0)]}, crowd="x")
    b = [r for r in rows if r["walker"] == "b"]
    assert {r["free_mps"] for r in b} == {1.5}
    assert [r["hurried"] for r in b if r["t"] <= 2.0] and all(r["hurried"] for r in b if r["t"] <= 2.0)
    assert not any(r["hurried"] for r in b if r["t"] > 2.0)
    assert not any(r["hurried"] for r in rows if r["walker"] == "a") and rows[0]["crowd"] == "x"


def test_no_frames_no_samples():
    assert F.samples([], free=1.3) == []


# --- the summary ------------------------------------------------------------------------------------------------------

def row(density, speed, free=1.3, hurried=False, walker=0):
    return {"t": 0.0, "walker": walker, "x": 0.0, "y": 0.0, "free_mps": free, "speed_mps": speed,
            "density": density, "strangers": density, "hurried": hurried, "crowd": ""}


def test_pace_ratio_is_speed_over_the_relations_speed():
    rows = [row(1.0, 1.3 * S.weidmann(1.0), walker=i) for i in range(40)]
    s = F.summary(rows)
    assert s["all"]["pace_ratio"] == pytest.approx(1.0, abs=0.001)
    band = next(b for b in s["bands"] if b["from"] == 1.0)
    assert band["samples"] == 40 and band["judged"] and band["reference_share"] == pytest.approx(0.79, abs=0.005)
    assert band["share_of_free"] == pytest.approx(0.79, abs=0.005)


def test_a_fifth_slower_reads_as_point_eight():
    rows = [row(0.5, 0.8 * 1.3 * S.weidmann(0.5), walker=i) for i in range(40)]
    assert F.summary(rows)["all"]["pace_ratio"] == pytest.approx(0.8, abs=0.002)


def test_hurrying_walkers_are_left_out():
    rows = [row(0.3, 1.3, walker=i) for i in range(30)] + [row(0.3, 2.4, hurried=True, walker=99)]
    s = F.summary(rows)
    assert s["samples"] == 31 and s["hurried"] == 1 and s["all"]["samples"] == 30
    assert s["all"]["pace_ratio"] == pytest.approx(1.0, abs=0.01)
    assert s["hurried_share"] == pytest.approx(1 / 31, abs=0.0001) and s["hurried_share_of_free"] == 1.846
    assert "3 % of the samples are of walkers told to hurry" in F.text(s)


def test_standing_share_and_few_samples():
    rows = [row(0.6, 0.1, walker=1)] * 5 + [row(0.6, 1.0, walker=2)] * 15
    band = next(b for b in F.summary(rows)["bands"] if b["from"] == 0.5)
    assert band["stopped"] == 0.25 and not band["judged"]


def test_interval_counts_walkers_not_samples():
    one = F.summary([row(0.3, 1.0, walker=1)] * 500)["all"]
    assert one["pace_ratio_ci"] is None                # one walker, however many samples: no interval
    two = F.summary([row(0.3, 1.0, walker=1)] * 500 + [row(0.3, 1.2, walker=2)] * 500)["all"]
    assert two["pace_ratio_ci"] > 0.1


def test_summary_without_samples_and_its_text():
    s = F.summary([])
    assert s["all"] is None and "no samples" in F.text(s)
    assert "pace ratio 1.00" in F.text(F.summary([row(0.3, 1.3 * S.weidmann(0.3), walker=i) for i in range(40)]))


# --- a measured table as the reference --------------------------------------------------------------------------------

def test_reference_table_between_and_outside_its_points():
    ref = F.reference_table([(2.0, 0.4), (0.0, 1.0), (1.0, 0.8)])
    assert ref(0.5) == pytest.approx(0.9) and ref(1.5) == pytest.approx(0.6)
    assert ref(-1) == 1.0 and ref(9) == 0.4
    with pytest.raises(ValueError):
        F.reference_table([(1.0, 0.5)])


def test_read_reference_shares_or_speeds(tmp_path):
    a = tmp_path / "a.csv"
    a.write_text("# measured two-way flow\ndensity,share\n0,1\n2,0.5\n")
    assert F.read_reference(a)(1.0) == pytest.approx(0.75)
    b = tmp_path / "b.csv"
    b.write_text("density,speed_mps\n0.2,1.4\n2.2,0.7\n")
    assert F.read_reference(b)(1.2) == pytest.approx(0.75)
    c = tmp_path / "c.csv"
    c.write_text("rho,v\n1,1\n")
    with pytest.raises(ValueError):
        F.read_reference(c)


def test_summary_against_a_table():
    rows = [row(1.0, 1.3 * 0.5, walker=i) for i in range(40)]
    assert F.summary(rows, F.reference_table([(0, 1.0), (2, 0.0)]))["all"]["pace_ratio"] == pytest.approx(1.0)


# --- the model on its own ---------------------------------------------------------------------------------------------

@pytest.fixture(scope="module")
def small_run():
    frames, free, groups, hurried, model = F.run_kinematic(walkers=60, seed=2, seconds=130.0)
    return frames, free, groups, hurried, model, F.samples(frames, free, groups, hurried, crowd="60/2")


def test_the_model_runs_without_a_simulator(small_run):
    frames, free, groups, hurried, model, rows = small_run
    assert len(model.crossings) > 20 and len(rows) > 300
    assert all(0.6 <= v <= 2.4 for v in free.values())
    assert all(r["speed_mps"] < 4.0 for r in rows)                 # nobody teleports inside a sample


def test_a_thin_crowd_walks_at_about_its_free_speed(small_run):
    rows = small_run[-1]
    s = F.summary(rows)
    low = next(b for b in s["bands"] if b["from"] == 0.0)
    assert low["samples"] > 100 and 0.85 < low["pace_ratio"] < 1.1
    assert 0.7 < s["all"]["pace_ratio"] < 1.1


def test_the_run_is_the_same_for_the_same_seed():
    a = F.samples(*F.run_kinematic(walkers=30, seed=5, seconds=100.0)[:4])
    b = F.samples(*F.run_kinematic(walkers=30, seed=5, seconds=100.0)[:4])
    assert a == b and a


# --- a trial's logs ---------------------------------------------------------------------------------------------------

def write_trial(d, speed=1.0, seconds=6.0, hz=50):
    lines = ["timestamp;frame;actor_id;kind;role;type_id;pos_x;pos_y;pos_z"]
    for k in range(int(seconds * hz) + 1):
        t = k / hz
        lines.append(f"{t:.2f};{k};7;pedestrian;ai;walker.pedestrian.0001;{speed * t:.3f};0.0;0.0")
        lines.append(f"{t:.2f};{k};8;pedestrian;ai;walker.pedestrian.0002;{speed * t:.3f};1.0;0.0")
        lines.append(f"{t:.2f};{k};9;vehicle;ai;vehicle.x;{speed * t:.3f};0.5;0.0")
    (d / "frames.csv").write_text("\n".join(lines) + "\n")
    st = ["t;actor_id;state;leg;lead;to_end_m;cmd"]
    for t in range(int(seconds) + 1):
        st.append(f"{t:.1f};7;{'cross' if 1 <= t <= 4 else 'queue'};side;0;5.0;1.00")
        st.append(f"{t:.1f};8;queue;side;0;5.0;0.00")
    (d / "walker_states.csv").write_text("\n".join(st) + "\n")


def test_from_trial_reads_walkers_and_their_crossing(tmp_path):
    write_trial(tmp_path)
    frames = F.from_trial(tmp_path)
    assert all(set(now) == {"7", "8"} for _, now in frames)               # the vehicle is not a walker
    assert frames[1][0] - frames[0][0] == pytest.approx(0.125, abs=0.03)
    rows = F.samples(frames, free=1.3)
    assert {r["walker"] for r in rows} == {"7"}
    assert min(r["t"] for r in rows) >= 2.0 and max(r["t"] for r in rows) < 5.01
    assert all(r["speed_mps"] == pytest.approx(1.0, abs=0.02) for r in rows)
    assert all(r["density"] == pytest.approx(1 / AREA, abs=0.001) for r in rows)


# --- the tool ---------------------------------------------------------------------------------------------------------

def test_tool_trial_writes_summary_and_samples(tmp_path, capsys):
    write_trial(tmp_path)
    out = tmp_path / "out"
    assert crowd_flow.main(["trial", str(tmp_path), "--free-speed", "1.0", "--out", str(out)]) == 0
    s = json.loads((out / "summary.json").read_text())
    assert s["source"] == "trial" and s["all"]["pace_ratio"] == pytest.approx(1.0, abs=0.02)
    assert (out / "samples.csv").read_text().startswith("t;walker;x;y;free_mps;speed_mps;density;")
    assert "pace ratio" in capsys.readouterr().out


def test_tool_min_ratio_fails_a_slow_crowd(tmp_path):
    write_trial(tmp_path, speed=0.5)
    assert crowd_flow.main(["trial", str(tmp_path), "--free-speed", "1.0", "--min-ratio", "0.8"]) == 1
    assert crowd_flow.main(["trial", str(tmp_path), "--free-speed", "1.0", "--min-ratio", "0.4"]) == 0


def test_tool_table_reads_the_samples_of_an_earlier_run(tmp_path, capsys):
    write_trial(tmp_path)
    out = tmp_path / "out"
    crowd_flow.main(["trial", str(tmp_path), "--free-speed", "1.0", "--out", str(out)])
    first = json.loads((out / "summary.json").read_text())
    capsys.readouterr()
    assert crowd_flow.main(["table", str(out / "samples.csv"), "--out", str(tmp_path / "again")]) == 0
    again = json.loads((tmp_path / "again" / "summary.json").read_text())
    assert again["all"] == first["all"] and again["bands"] == first["bands"]


def test_tool_model_and_reference_table(tmp_path, capsys):
    ref = tmp_path / "ref.csv"
    ref.write_text("density,share\n0,1\n5.4,0\n")
    out = tmp_path / "out"
    assert crowd_flow.main(["model", "--walkers", "30", "--seeds", "5", "--seconds", "100", "--reference", str(ref),
                            "--out", str(out)]) == 0
    s = json.loads((out / "summary.json").read_text())
    assert s["reference"] == str(ref) and s["runs"][0]["walkers"] == 30 and s["runs"][0]["samples"] > 0
