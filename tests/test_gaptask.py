"""coupledcarla.gaptask: the gap schedule, the gaps offered in a trial's log and the critical gap, offline."""
import csv
import importlib.util
import math
from pathlib import Path

import numpy as np
import pytest
import yaml

from coupledcarla import analysis, gaptask

ROOT = Path(__file__).resolve().parent.parent
_spec = importlib.util.spec_from_file_location("gap_report", ROOT / "tools" / "gap_report.py")
gap_report = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(gap_report)

SPEED = 30.0
V = SPEED / 3.6
LEN = 2 * analysis.dims(gaptask.SIM_CAR)[0]
PASS = LEN / V
GAPS = [3.0, 2.0, 5.0]


def arrivals(gaps=GAPS, lead=4.0):
    out = [lead]
    for g in gaps:
        out.append(out[-1] + PASS + g)
    return out


def trial(tmp_path, decision=None, decide="step", arr=None, **kw):
    gaptask.write_trial(tmp_path / "20000101-000000_P03_trial1", arr or arrivals(), decision, **kw)
    return gaptask.trial_gaps(tmp_path / "20000101-000000_P03_trial1", decision=decide)


def in_gap(k, after=0.4, arr=None):
    """A time `after` seconds into the gap behind car k (1-based)."""
    return (arr or arrivals())[k - 1] + PASS + after


# ---------------------------------------------------------------------------------------------- schedule

def test_every_gap_value_occurs_repeats_times():
    cars = gaptask.gap_schedule([2, 3, 5], 4, SPEED, seed=7)
    got = [c["gap_s"] for c in cars[1:]]
    assert cars[0]["gap_s"] is None and len(cars) == 13
    assert sorted(got) == sorted([2.0, 3.0, 5.0] * 4)


def test_arrival_times_follow_gaps_and_vehicle_length():
    cars = gaptask.gap_schedule([2, 3, 5], 2, SPEED, seed=1, lead_s=6, vehicle_length_m=5.0)
    assert cars[0]["arrival_s"] == 6.0
    for a, b in zip(cars, cars[1:]):
        rear_leaves = a["arrival_s"] + 5.0 / V
        assert b["arrival_s"] - rear_leaves == pytest.approx(b["gap_s"])
        assert b["headway_s"] == pytest.approx(b["arrival_s"] - a["arrival_s"])


def test_seed_decides_the_order():
    def seq(seed):
        return [c["gap_s"] for c in gaptask.gap_schedule([2, 3, 4, 5, 6], 3, SPEED, seed)]
    assert seq(5) == seq(5)
    assert seq(5) != seq(6)


def test_largest_gaps_do_not_all_come_first():
    for seed in range(60):
        seq = [c["gap_s"] for c in gaptask.gap_schedule([2, 3, 8], 2, SPEED, seed)[1:]]
        assert 8.0 in seq[3:]


@pytest.mark.parametrize("order,block", [("ascending", [2.0, 3.0, 5.0]), ("descending", [5.0, 3.0, 2.0])])
def test_staircase_orders(order, block):
    cars = gaptask.gap_schedule([5, 2, 3], 2, SPEED, seed=1, order=order)
    assert [c["gap_s"] for c in cars[1:]] == block * 2


@pytest.mark.parametrize("kw,needle", [
    (dict(gaps_s=[0.5, 3]), "safe following time"),
    (dict(gaps_s=[]), "empty"),
    (dict(repeats=0), "repeats"),
    (dict(speed_kmh=0), "speed_kmh"),
    (dict(order="upwards"), "unknown order"),
])
def test_bad_schedules_are_refused(kw, needle):
    args = dict(gaps_s=[3, 4], repeats=1, speed_kmh=SPEED, seed=1)
    args.update(kw)
    with pytest.raises(ValueError, match=needle):
        gaptask.gap_schedule(**args)


def test_the_safe_gap_grows_at_walking_speeds():
    assert gaptask.safe_gap_s(30) == 1.0
    assert gaptask.safe_gap_s(3.6) == 2.0


def test_release_plan_reproduces_the_arrival_times():
    cars = gaptask.gap_schedule([3, 4, 6], 3, SPEED, seed=2)
    plan = gaptask.release_plan(cars, 80.0)
    for c, r in zip(cars, plan):
        assert r["release_s"] + r["start_m"] / V == pytest.approx(c["arrival_s"])
        assert r["release_s"] >= 0 and 0 < r["start_m"] <= 80.0 + 1e-9
    assert plan[0]["release_s"] == 0.0 and plan[0]["start_m"] < 80.0       # due before 80 m can be driven
    assert plan[-1]["start_m"] == pytest.approx(80.0)


# ---------------------------------------------------------------------------------------------- offered gaps

def test_synthetic_log_has_the_loggers_columns(tmp_path):
    gaptask.write_trial(tmp_path, [3.0], None)
    head = (tmp_path / "frames.csv").read_text().splitlines()[0].split(";")
    assert head == gaptask.frame_columns() and "rot_yaw" in head


def test_measured_gaps_and_headways_match_the_truth(tmp_path):
    rows = trial(tmp_path)
    assert [r["accepted"] for r in rows] == [0, 0, 0, 0]
    for r, gap in zip(rows[1:], GAPS):
        assert r["gap_s"] == pytest.approx(gap, abs=0.02)
        assert r["headway_s"] == pytest.approx(gap + PASS, abs=0.02)
        assert r["speed_kmh"] == pytest.approx(SPEED, abs=0.1)
        assert r["decision_s"] is None and r["braked"] is None


def test_the_lag_is_marked(tmp_path):
    rows = trial(tmp_path)
    assert [r["is_lag"] for r in rows] == [1, 0, 0, 0]
    assert [r["gap_index"] for r in rows] == [0, 1, 2, 3]
    assert rows[0]["gap_s"] == pytest.approx(4.0, abs=0.02) and rows[0]["headway_s"] is None


def test_step_decision_accepts_its_gap_and_stops_there(tmp_path):
    t_d = in_gap(2)
    rows = trial(tmp_path, t_d)
    assert [r["accepted"] for r in rows] == [0, 0, 1]
    last = rows[-1]
    assert last["gap_s"] == pytest.approx(2.0, abs=0.02)
    assert last["decision_s"] == pytest.approx(t_d, abs=0.02)
    assert last["since_gap_start_s"] == pytest.approx(0.4, abs=0.03)
    assert last["on_line"] == 0 and last["braked"] == 0


def test_safety_margin_of_a_crossing(tmp_path):
    t_d = in_gap(3)
    rows = trial(tmp_path, t_d)
    # the path ends a half car width and a walker's radius past the lane centre
    clear = gaptask.SIM_LANE_M + analysis.dims(gaptask.SIM_CAR)[1] + analysis.PED_R
    left = t_d + (clear - gaptask.THRESHOLD_M) / gaptask.SIM_WALK
    assert rows[-1]["safety_margin_s"] == pytest.approx(arrivals()[3] - left, abs=0.03)


def test_button_decision_has_no_safety_margin(tmp_path):
    t_d = in_gap(3)
    rows = trial(tmp_path, t_d, "button")
    assert [r["accepted"] for r in rows] == [0, 0, 0, 1]
    assert rows[-1]["decision_s"] == pytest.approx(t_d, abs=0.02)
    assert rows[-1]["safety_margin_s"] is None and rows[-1]["decision"] == "button"


def test_decision_before_the_first_car_accepts_the_lag(tmp_path):
    rows = trial(tmp_path, 1.0)
    assert len(rows) == 1
    assert rows[0]["is_lag"] == 1 and rows[0]["accepted"] == 1 and rows[0]["on_line"] == 0


def test_decision_while_a_car_is_on_the_line_counts_as_the_next_gap(tmp_path):
    rows = trial(tmp_path, arrivals()[1] + 0.2)
    assert [r["accepted"] for r in rows] == [0, 0, 1]
    assert rows[-1]["on_line"] == 1 and rows[-1]["gap_s"] == pytest.approx(2.0, abs=0.02)
    assert rows[-1]["since_gap_start_s"] < 0


def test_decision_after_the_last_car_has_no_gap_length(tmp_path):
    rows = trial(tmp_path, arrivals()[-1] + PASS + 1.0)
    assert rows[-1]["accepted"] == 1 and rows[-1]["gap_s"] is None
    assert sum(r["accepted"] for r in rows) == 1


def _track(aid, role, type_id, t, x, y, yaw=0.0):
    t, x = np.asarray(t, float), np.asarray(x, float)
    speed = np.gradient(x, t)
    rows = [[ti, i, xi, y, yaw, v, 0.0, 0.0, 0.0] for i, (ti, xi, v) in enumerate(zip(t, x, speed))]
    return analysis.Track(aid, "car", role, type_id, rows)


def test_a_car_that_stops_for_the_participant_counts_as_braking():
    t = np.arange(0, 12, 0.02)
    u = np.clip((t - 3.0) * 1.4, 0, 7)
    ped = _track(1, "pedestrian", "walker.pedestrian.0001", t, np.zeros_like(t), 0.0)
    ped.y = u
    half = analysis.dims(gaptask.SIM_CAR)[0]
    # 40 m away at the start, 6 m/s, stands 5 m short of the line from about t = 9 s
    front = np.where(t < 4, -40 + 6 * t, np.minimum(-5.0, -16 + 6 * (t - 4) - 0.55 * (t - 4) ** 2))
    front = np.maximum.accumulate(front)
    car = _track(2, "", gaptask.SIM_CAR, t, front - half, 2.0)
    rows = gaptask.offered_gaps({1: ped, 2: car}, gaptask.Line((0, 0), (0, 7)))
    assert len(rows) == 1 and rows[0]["accepted"] == 1 and rows[0]["gap_s"] is None
    assert rows[0]["braked"] == 1


def test_cars_from_both_sides_at_once_leave_no_gap_between_them():
    t = np.arange(0, 12, 0.02)
    ped = _track(1, "pedestrian", "walker.pedestrian.0001", t, np.zeros_like(t), 0.0)
    half = analysis.dims(gaptask.SIM_CAR)[0]
    east = _track(2, "", gaptask.SIM_CAR, t, V * (t - 3) - half, 2.0)
    west = _track(3, "", gaptask.SIM_CAR, t, -V * (t - 3.2) + half, 5.0, math.pi)
    rows = gaptask.offered_gaps({1: ped, 2: east, 3: west}, gaptask.Line((0, 0), (0, 7)))
    assert len(rows) == 1 and rows[0]["gap_s"] == pytest.approx(3.0, abs=0.02)


def test_line_and_missing_inputs(tmp_path):
    gaptask.write_trial(tmp_path, arrivals(), None)
    same = gaptask.trial_gaps(tmp_path, line=(0, 0, 0, 7))
    assert [r["gap_s"] for r in same] == pytest.approx([r["gap_s"] for r in gaptask.trial_gaps(tmp_path, across=180)])
    with pytest.raises(ValueError, match="kerb line"):
        gaptask.trial_gaps(tmp_path, line=(0, -5, 0, 7))
    (tmp_path / "responses.csv").unlink()
    with pytest.raises(ValueError, match="button"):
        gaptask.trial_gaps(tmp_path, decision="button")


def test_participant_condition_and_order_from_config_and_session_file(tmp_path):
    d = tmp_path / "20000101-000100_P07_trial2"
    gaptask.write_trial(d, arrivals(), None)
    (tmp_path / "session_P07_20000101-000000.csv").write_text(
        "participant;position;trial;block;condition;name;duration_s\n7;4;2;a;dusk;;45\n")
    row = gaptask.trial_gaps(d)[0]
    assert (row["participant"], row["order"], row["condition"]) == ("P07", "4", "dusk")
    assert row["session"] == "session_P07_20000101-000000"
    row = gaptask.trial_gaps(d, participant="X", condition="day")[0]
    assert (row["participant"], row["condition"]) == ("X", "day")


# ---------------------------------------------------------------------------------------------- critical gap

def decisions(n=600, critical=4.5, slope=2.0, seed=3, people=12):
    rng = np.random.default_rng(seed)
    gaps = rng.uniform(2, 7, n)
    acc = rng.random(n) < 1 / (1 + np.exp(-slope * (gaps - critical)))
    return [{"participant": f"P{i % people}", "trial": str(i), "gap_s": float(g), "accepted": int(a), "is_lag": 0}
            for i, (g, a) in enumerate(zip(gaps, acc))]


def test_logit_recovers_the_critical_gap_and_its_interval():
    r = gaptask.critical_gap(decisions(), draws=300)
    assert r["critical_gap_s"] == pytest.approx(4.5, abs=0.3)
    assert r["ci_low_s"] <= 4.5 <= r["ci_high_s"]
    assert r["gap_p25_s"] < r["critical_gap_s"] < r["gap_p75_s"]
    assert not r["separated"] and "participants" in r["bootstrap"]


def test_one_participant_bootstraps_over_trials():
    r = gaptask.critical_gap(decisions(100, people=1), draws=50)
    assert "trials" in r["bootstrap"] and "one participant" in r["note"]


def test_separated_data_still_give_an_answer():
    rows = [{"participant": "P1", "trial": str(i), "gap_s": g, "accepted": int(g > 4), "is_lag": 0}
            for i, g in enumerate([2, 3, 3.5, 4.5, 5, 6])]
    r = gaptask.critical_gap(rows, draws=100)
    assert r["separated"] and r["critical_gap_s"] == pytest.approx(4.0, abs=0.1)
    all_no = gaptask.critical_gap([dict(x, accepted=0) for x in rows])
    assert all_no["critical_gap_s"] is None and "both" in all_no["note"]


def test_raff_by_hand():
    # at t = 3: accepted shorter 0 of 3, rejected longer 2 of 4 -> -0.5; at t = 4: accepted shorter 1/3, rejected
    # longer 1/4 -> +1/12. Zero crossing between them at 3 + 0.5 / (0.5 + 1/12) = 3.857
    gaps = [2, 3, 4, 5, 3, 4, 6]
    accepted = [0, 0, 0, 0, 1, 1, 1]
    assert gaptask.raff(gaps, accepted) == pytest.approx(3 + 0.5 / (0.5 + 1 / 12))
    assert gaptask.raff([2, 3, 4, 5], [0, 0, 1, 1]) == pytest.approx(3.5)


def test_lags_are_left_out_unless_asked():
    rows = decisions(50) + [{"participant": "P1", "trial": "x", "gap_s": 9.0, "accepted": 0, "is_lag": 1},
                            {"participant": "P1", "trial": "y", "gap_s": None, "accepted": 1, "is_lag": 0}]
    assert gaptask.critical_gap(rows, "raff")["decisions"] == 50
    assert gaptask.critical_gap(rows, "raff", include_lags=True)["decisions"] == 51


def test_participant_measures_and_inconsistent_choices():
    rows = [{"participant": "P1", "gap_s": g, "accepted": a, "is_lag": 0}
            for g, a in ((2, 0), (5, 0), (3, 1), (6, 1), (6.5, 0))]
    rows += [{"participant": "P2", "gap_s": 2, "accepted": 0, "is_lag": 0}]
    one, two = gaptask.critical_gap(rows, "participants")
    assert (one["largest_rejected_s"], one["smallest_accepted_s"], one["midpoint_s"]) == (6.5, 3, 4.75)
    assert one["inconsistent"] == 2
    assert two["smallest_accepted_s"] is None and two["midpoint_s"] is None and two["inconsistent"] == 0


# ---------------------------------------------------------------------------------------------- command line

def read(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f, delimiter=";"))


def test_cli_schedule(capsys):
    assert gap_report.main(["schedule", "--gaps", "2", "4", "--repeats", "2", "--speed", "30"]) == 0
    assert "5 cars at 30 km/h" in capsys.readouterr().out
    assert gap_report.main(["schedule", "--gaps", "0.2", "--speed", "30"]) == 2
    assert "safe following time" in capsys.readouterr().err


def test_cli_simulate_and_analyse(tmp_path, capsys):
    logs, out = tmp_path / "logs", tmp_path / "out"
    assert gap_report.main(["simulate", "--n", "5", "--trials", "4", "--critical", "4.5", "--spread", "0.3",
                            "--out", str(logs)]) == 0
    assert gap_report.main(["analyse", str(logs), "--out", str(out), "--draws", "100"]) == 0
    assert "5 participant(s), 20 trial(s)" in capsys.readouterr().out
    assert "practice trials left out: 5" in (out / "summary.md").read_text()
    gaps = read(out / "gaps.csv")
    assert list(gaps[0]) == gaptask.COLUMNS
    logit, by_raff = read(out / "critical_gap.csv")
    assert float(logit["critical_gap_s"]) == pytest.approx(4.5, abs=0.7)
    assert float(by_raff["critical_gap_s"]) == pytest.approx(4.5, abs=0.9)
    assert len(read(out / "participants.csv")) == 5
    assert "95 % interval" in (out / "summary.md").read_text()


def test_practice_is_a_trial_without_a_block_before_the_first_block():
    plan = [{"_block": None}, {"_block": "a"}, {"_block": None}]

    def cfg(position, block=None):
        return {"trials": plan, "study": {"position": position, "block": block}}
    assert gaptask.is_practice(cfg(0))
    assert not gaptask.is_practice(cfg(1, "a"))
    assert not gaptask.is_practice(cfg(2))                        # an `after` trial
    assert not gaptask.is_practice({"trials": [{"_block": None}], "study": {"position": 0, "block": None}})
    assert not gaptask.is_practice({})


def test_cli_include_practice(tmp_path):
    folders = gaptask.simulate(tmp_path / "logs", n=2, trials=2)
    assert len(folders) == 6
    for flags, trials, left in (([], 4, 2), (["--include-practice"], 6, 0)):
        out = tmp_path / f"out{trials}"
        assert gap_report.main(["analyse", str(tmp_path / "logs"), "--out", str(out), "--draws", "10"] + flags) == 0
        assert len({r["trial"] + r["participant"] for r in read(out / "gaps.csv")}) == trials
        text = (out / "summary.md").read_text()
        assert f"{trials} trial(s)" in text and f"practice trials left out: {left}" in text


def test_cli_warns_about_few_decisions_and_skips_a_bad_trial(tmp_path, capsys):
    logs, out = tmp_path / "logs", tmp_path / "out"
    gaptask.write_trial(logs / "a_trial0", arrivals(), in_gap(2), study={"participant": 1, "condition": "day"})
    gaptask.write_trial(logs / "b_trial1", arrivals(), None)
    (logs / "b_trial1" / "config.yaml").write_text(yaml.safe_dump({"participants": []}))
    assert gap_report.main(["analyse", str(logs), "--out", str(out), "--draws", "20"]) == 0
    text = (out / "summary.md").read_text()
    assert "fewer than 30 decisions" in text and "b_trial1" in text
    assert gap_report.main(["analyse", str(tmp_path / "out"), "--out", str(out)]) == 1


# ---------------------------------------------------------------------------------------------- cars of a trial

ROUTE = [[51.4430915, 5.4908132], [51.4428289, 5.4889912], [51.4424551, 5.4863984]]
AT = [51.4428727, 5.4889750]
SIX = [2, 3, 4, 5, 6, 8]


def test_ramp_time_from_standstill():
    v = 30 / 3.6
    assert gaptask.ramp_time(0, 30, 2) == 0
    assert gaptask.ramp_time(4.0, 30, 2) == pytest.approx(2.0)                   # still speeding up: s = a t2 / 2
    ramp = v * v / 4
    assert gaptask.ramp_time(ramp, 30, 2) == pytest.approx(v / 2)
    assert gaptask.ramp_time(ramp + 50, 30, 2) == pytest.approx(v / 2 + 50 / v)


def test_orders_have_every_gap_in_every_place_and_after_every_other():
    orders = gaptask.gap_orders(SIX, 6, seed=1)
    assert all(sorted(o) == [float(g) for g in SIX] for o in orders)
    for place in range(6):
        assert sorted(o[place] for o in orders) == [float(g) for g in SIX]
    follows = {(a, b) for o in orders for a, b in zip(o, o[1:])}
    assert len(follows) == 30                                                    # each ordered pair once
    assert gaptask.gap_orders(SIX, 6, seed=1) == orders != gaptask.gap_orders(SIX, 6, seed=2)
    assert gaptask.gap_orders(SIX, 8, seed=1)[6] == orders[0]                    # a full set, then again
    with pytest.raises(ValueError, match="twice"):
        gaptask.gap_orders([2, 2, 3], 2, 1)


def test_stream_agents_queue_the_cars_and_time_their_arrival():
    seq = [4.0, 2.0, 8.0]
    agents, cars = gaptask.stream_agents(seq, ROUTE, AT, speed_kmh=SPEED, line_m=130.0)
    assert [a["id"] for a in agents] == ["gap1", "gap2", "gap3", "gap4"]
    assert [a["start_at_m"] for a in agents] == [24.0, 16.0, 8.0, 0.0]           # the first to pass stands in front
    assert [a["end_before_m"] for a in agents] == [0.0, 8.0, 16.0, 24.0]         # and drives farthest
    assert all(a["follow_vehicles"] is False and a["yield_to_pedestrians"] is False for a in agents)
    assert all(a["route"] == ROUTE and a["arrive"]["at"] == AT and "start_s" not in a for a in agents)
    times = [a["arrive"]["at_s"] for a in agents]
    for (t0, t1), gap in zip(zip(times, times[1:]), seq):
        assert t1 - t0 == pytest.approx(gap + PASS, abs=0.011)                   # rear to front, the car's own length
    front = 130.0 - 24.0 - LEN / 2                # the first car is released at 2 s and runs this far to the crossing
    assert times[0] == pytest.approx(gaptask.SETTLE_S + gaptask.ramp_time(front, SPEED, 2.0), abs=0.006)
    for a, c in zip(agents, cars):                # every car is released after the one in front of it
        a["release"] = c["arrival_s"] - gaptask.ramp_time(130.0 - a["start_at_m"] - LEN / 2, SPEED, 2.0)
    assert all(b["release"] - a["release"] > 0.2 for a, b in zip(agents, agents[1:]))
    assert "vehicle" not in agents[0]
    assert gaptask.stream_agents(seq, ROUTE, AT, vehicle="vehicle.audi.tt")[0][0]["vehicle"] == "vehicle.audi.tt"


@pytest.mark.parametrize("kw, needle", [
    ({"line_m": 60.0}, "must be at least"),
    ({"spacing_m": 5.0}, "leaves no room"),
    ({"seq": [0.3]}, "safe following time"),
    ({"seq": []}, "no gaps"),
    ({"route": ROUTE[:1]}, "at least two"),
    ({"seq": [1.2], "speed_kmh": 10.0, "line_m": 300.0, "min_gap_s": 1.0}, "before the one in front"),
])
def test_streams_that_cannot_work_are_refused(kw, needle):
    args = {"seq": [4.0, 2.0, 8.0], "route": ROUTE, "at": AT, "line_m": 130.0, **kw}
    with pytest.raises(ValueError, match=needle):
        gaptask.stream_agents(args.pop("seq"), args.pop("route"), args.pop("at"), **args)


def test_a_stream_offers_its_gaps_in_the_logs(tmp_path):
    """The schedule a stream follows, driven as the synthetic logs drive it, is measured back as the same gaps."""
    seq = [5.0, 2.0, 8.0, 3.0]
    _, cars = gaptask.stream_agents(seq, ROUTE, AT, speed_kmh=SPEED, line_m=130.0)
    rows = trial(tmp_path, arr=[c["arrival_s"] for c in cars])
    assert [r["gap_s"] for r in rows[1:]] == pytest.approx(seq, abs=0.02)


def test_conditions_design_and_yaml_block():
    conditions, design, plans = gaptask.stream_conditions(SIX, 6, ROUTE, AT, speed_kmh=SPEED, line_m=130.0)
    assert list(conditions) == [f"gaps_{i}" for i in range(1, 7)] == design["factors"]["gaps"]
    assert all(len(c["agents"]) == 7 for c in conditions.values())
    last = max(cars[-1]["arrival_s"] for _, cars in plans)
    assert design["trial"]["duration_s"] == math.ceil(last + gaptask.TAIL_S)
    assert design["practice"] == [{"condition": "gaps_1", "duration_s": design["trial"]["duration_s"],
                                   "name": "practice"}]
    text = gaptask.stream_yaml(conditions, design, plans, "python tools/gap_report.py experiment ...")
    assert yaml.safe_load(text) == {"conditions": conditions, "design": design}
    assert "#   gaps_1: first car at" in text and max(len(line) for line in text.splitlines()[2:]) <= 130


def _made_by(path):
    line = next(ln for ln in path.read_text(encoding="utf-8").splitlines() if ln.startswith("# Made by: "))
    return line.split("gap_report.py ", 1)[1].split()


def test_the_eindhoven_gap_study_is_what_the_tool_writes(tmp_path):
    """experiments/eindhoven_gap_study.yaml holds the tool's block: its `Made by` command gives the same cars."""
    exp = ROOT / "experiments" / "eindhoven_gap_study.yaml"
    doc = yaml.safe_load(exp.read_text(encoding="utf-8"))
    assert gap_report.main(_made_by(exp) + ["--out", str(tmp_path / "block.yaml")]) == 0
    block = yaml.safe_load((tmp_path / "block.yaml").read_text(encoding="utf-8"))
    assert doc["conditions"] == block["conditions"] and doc["design"] == block["design"]
    spawn = doc["participants"][0]["spawn"]
    assert [spawn["lat"], spawn["lon"]] == block["conditions"]["gaps_1"]["agents"][0]["arrive"]["at"]
    last = max(a["arrive"]["at_s"] for c in doc["conditions"].values() for a in c["agents"])
    assert doc["participants"][0]["bot"]["start_s"] > last + 1.0      # the bot crosses behind the last car


def test_cli_experiment(capsys):
    argv = ["experiment", "--gaps", "2", "4", "--route", *"51.4430915 5.4908132 51.4424551 5.4863984".split(),
            "--at", "51.4428727", "5.4889750", "--line-m", "130"]
    assert gap_report.main(argv) == 0
    out = capsys.readouterr().out
    assert "Made by: python tools/gap_report.py experiment --gaps 2 4" in out
    assert len(yaml.safe_load(out)["conditions"]) == 2
    assert gap_report.main(argv[:-1] + ["30"]) == 2 and "must be at least" in capsys.readouterr().err
    assert gap_report.main(argv + ["--route", "51.44", "5.49", "51.45"]) == 2


def test_a_route_that_ends_in_view_is_warned_about():
    # the cars stop at the route's end (at_end: stop): with 185 m after the crossing the first car stood there 36 s
    # into a 60 s trial and the others queued behind it in view (CARLA, 2026-12-27)
    assert gaptask.route_after_m(ROUTE, AT) == pytest.approx(185.0, abs=6.0)
    assert gaptask.route_after_m(ROUTE[:2], AT) == pytest.approx(0.0, abs=6.0)       # the route ends at the crossing
    conditions, design, plans = gaptask.stream_conditions(SIX, 6, ROUTE, AT, speed_kmh=SPEED, line_m=130.0)
    notes = gaptask.stream_notes(plans, design, ROUTE, AT, SPEED)
    assert len(notes) == 1 and "goes on for about 18" in notes[0] and "Add route points" in notes[0]
    far = ROUTE + [[51.4419599, 5.4825313]]
    assert gaptask.route_after_m(far, AT) > 440.0
    assert gaptask.stream_notes(plans, design, far, AT, SPEED) == []
    text = gaptask.stream_yaml(conditions, design, plans, "cmd", notes)
    assert text.splitlines()[2].startswith("# WARNING: the route goes on for about")
    assert yaml.safe_load(text)["design"] == design
