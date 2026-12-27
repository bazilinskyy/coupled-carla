"""Ferries on a timetable (ferry.py): the timetable, the speed that keeps it, the assisted berthing, whole crossings in
the ships' world with a fake CARLA, giving way, the logs and the config checks. No CARLA, no network."""
import csv
import math

import pytest
from test_ships import FakeLogger, FakeWorld, carla_mod  # noqa: F401
from test_shippilot import CHANNEL, GEO, bridge, north_east

from coupledcarla import ferry, ships
from coupledcarla import shipmodel as sm

HULL = {"estimate": {"name": "small ferry", "lpp": 40.0, "beam": 10.0, "draught": 2.2, "cb": 0.5,
                     "service_speed_kn": 11.0, "d_prop": 1.4, "a_rudder": 2.6}}


def berth(name, n, e, psi, **more):
    return {"name": name, "at": north_east(n, e), "heading_deg": psi, **more}


def spec(**tt):
    """West to east and back along the channel, 1200 m."""
    return {"id": "ferry", "hull": HULL, "speed_kn": 11.0,
            "timetable": {"berths": [berth("west", 0.0, -600.0, 0.0), berth("east", 0.0, 600.0, 0.0)],
                          "interval_s": 680.0, "first_s": 10.0, "dwell_s": 60.0, **tt}}


def world(tmp_path, carla_mod, *fleet, **ship_cfg):  # noqa: F811
    tc = {"ships": {"fleet": list(fleet), "visual": "none", "environment": {"wind_mps": 0.0}, **ship_cfg},
          "simulation": {"step": 0.1}, "map": {}}
    sw = ships.ShipWorld(FakeWorld(carla_mod), None, GEO, tc, tmp_path, tmp_path, log=lambda m: None)
    sw.queue = lambda c: None
    sw.start()
    return sw


def run(sw, t0, t1, dt=0.1, each=None):
    for k in range(int(round(t0 / dt)), int(round(t1 / dt))):
        sw.step(k * dt, dt)
        if each:
            each(k * dt, sw)


def calls(tmp_path):
    with open(tmp_path / "ferries.csv") as f:
        return list(csv.DictReader(f, delimiter=";"))


# -- the timetable -----------------------------------------------------------------------------------------------

def test_departures_from_an_interval_or_a_list():
    t = ferry.Timetable({"interval_s": 600, "first_s": 30, "dwell_s": 120})
    assert [t.departure(k) for k in (0, 1, 5)] == [30, 630, 3030] and t.arrival(0) == 510
    t = ferry.Timetable({"departures": [5, 400], "dwell_s": 60})
    assert t.departure(1) == 400 and t.departure(2) is None and t.arrival(1) is None and t.arrival(0) == 340


def test_clock_departures_count_from_the_trials_clock():
    start = ferry.start_clock("2026-05-04 08:00")
    t = ferry.Timetable({"departures": ["07:50", "08:05", "08:20:30"]}, start)
    assert t.list == [300, 1230]                                     # 07:50 has gone
    assert ferry.Timetable({"departures": ["00:10"]}, ferry.start_clock("23:50")).list == [1200]
    with pytest.raises(ValueError, match="simulation.time"):
        ferry.Timetable({"departures": ["08:05"]}, None)


def test_the_speed_that_arrives_on_time():
    profile = [(0.0, 2.0), (100.0, 5.0)]
    assert ferry.allowed(profile, 50.0) == pytest.approx(3.5) and ferry.allowed(profile, 1e4) == 5.0
    v = ferry.speed_for(profile, 1000.0, 300.0, 1.5, 5.5)
    assert ferry.time_for(profile, 1000.0, v) == pytest.approx(300.0, abs=1.0)
    assert ferry.speed_for(profile, 1000.0, 50.0, 1.5, 5.5) == 5.5    # late: all she has
    assert ferry.speed_for(profile, 1000.0, 5000.0, 1.5, 5.5) == 1.5


# -- the assisted control ----------------------------------------------------------------------------------------

def test_assisted_control_is_bounded_and_touches_gently():
    pose, vel, rate, target = (0.0, 0.0, 0.0), (0.0, 0.0), 0.0, (3.0, 25.0, math.radians(20))
    most = ferry.turn_rate(40.0)
    assert most == math.radians(1.0) and ferry.turn_rate(200.0) == pytest.approx(0.005)
    for k in range(5000):
        before, turning = vel, rate
        pose, vel, rate = ferry.assist(pose, vel, rate, target, 0.1, 0.6, most, True)
        assert math.hypot(*vel) <= 0.6 + 1e-9 and abs(rate) <= most + 1e-9
        assert math.hypot(vel[0] - before[0], vel[1] - before[1]) <= 0.05 * 0.1 + 1e-9
        assert abs(rate - turning) <= most / 20 * 0.1 + 1e-12
        if ferry.near(pose, target, ferry.ALONGSIDE_M, ferry.ALONGSIDE_DEG):
            break
    assert k < 4999 and math.hypot(*vel) <= 0.12


def test_the_side_that_touches_is_the_one_away_from_the_way_out():
    b = ferry.berths(spec()["timetable"], lambda p: ships.route_points(GEO, [p])[0])
    assert [x.side for x in b] == ["port", "starboard"]              # both head north, the water lies between them
    n, e = b[0].clear(25.0, 40.0)
    assert (n, e) == pytest.approx((0.0, -575.0), abs=0.5)
    assert ferry.berths({"berths": [{**berth("a", 0, 0, 90), "side": "bow"}, berth("b", 0, 900, 0)]},
                        lambda p: ships.route_points(GEO, [p])[0])[0].clear(25.0, 40.0)[1] == pytest.approx(-45, abs=.5)


def test_the_way_back_is_the_way_out_reversed():
    b = ferry.berths({"berths": [berth("a", 0, 0, 0, via=[north_east(10, 100), north_east(20, 200)]),
                                 berth("b", 0, 900, 0)]}, lambda p: tuple(p))
    assert b[1].via == b[0].via[::-1] and len(b[1].via) == 2


# -- whole crossings ---------------------------------------------------------------------------------------------

def test_she_crosses_berths_waits_and_goes_back_on_time(carla_mod, tmp_path):  # noqa: F811
    sw = world(tmp_path, carla_mod, spec(), whistle=True)
    blasts = []
    sw.whistle = lambda s, kind, *a: blasts.append(kind)
    s = sw.ships[0]
    psi = []
    run(sw, 0, 1400, each=lambda t, w: psi.append(s.ship.psi))
    r = calls(tmp_path)
    assert [(x["what"], x["berth"]) for x in r] == [("departed", "west"), ("arrived", "east"), ("departed", "east"),
                                                    ("arrived", "west"), ("departed", "west")]
    assert all(abs(float(x["delay_s"])) < 30 for x in r), r
    for x in r:
        if x["what"] == "arrived":
            assert float(x["off_m"]) <= ferry.ALONGSIDE_M and float(x["speed_mps"]) <= 0.15
    assert blasts == ["long"] * 3
    assert sw.summary()["ferries"]["ferry"]["arrived"] == 2
    sw.close()


def test_her_motion_has_no_jumps(carla_mod, tmp_path):  # noqa: F811
    sw = world(tmp_path, carla_mod, spec())
    s, last = sw.ships[0], []

    def look(t, w):
        now = (s.ship.x, s.ship.y, s.ship.psi)
        if last:
            assert math.hypot(now[0] - last[0][0], now[1] - last[0][1]) < 0.1 * 11.5 * sm.KNOT, t
            assert abs(sm.wrap(now[2] - last[0][2])) < math.radians(0.6), t
        last[:] = [now]
    run(sw, 0, 650, each=look)
    assert s.ferry.count["arrived"] == 1


def test_a_double_ended_ferry_never_turns_round(carla_mod, tmp_path):  # noqa: F811
    berths = [{**berth("west", 0, -600, 90), "side": "bow"}, {**berth("east", 0, 600, 90), "side": "bow"}]
    berths[0]["heading_deg"] = 270                                   # each end of hers at its own ramp
    sw = world(tmp_path, carla_mod, spec(double_ended=True, berths=berths))
    s, seen = sw.ships[0], []
    # her picture's heading: the model's, turned back while her other end is ahead
    run(sw, 0, 1350, each=lambda t, w: seen.append(s.ship.psi + (math.pi if s.ferry.flipped else 0.0)))
    assert s.ferry.count["arrived"] == 2
    assert max(abs(sm.wrap(p - seen[0])) for p in seen) < math.radians(30)


def test_a_late_ferry_sails_faster_and_an_early_one_slower(carla_mod, tmp_path):  # noqa: F811
    top = {}
    for name, gap in (("short", 600.0), ("long", 1100.0)):
        out = tmp_path / name
        out.mkdir()
        sw = world(out, carla_mod, spec(interval_s=gap))
        s, v = sw.ships[0], []
        run(sw, 0, gap, each=lambda t, w: v.append(s.ship.speed))
        top[name] = max(v) / sm.KNOT
        assert s.ferry.count["arrived"] == 1
    assert top["short"] > 9.5 and top["long"] < 7.0


def test_current_and_wind_do_not_move_her_at_the_berth(carla_mod, tmp_path):  # noqa: F811
    sw = world(tmp_path, carla_mod, spec(first_s=200), environment={
        "wind_mps": 10.0, "wind_from_deg": 270.0, "current_mps": 0.5, "current_to_deg": 90.0})
    s = sw.ships[0]
    x, y = s.ship.x, s.ship.y
    run(sw, 0, 190)
    assert (s.ship.x, s.ship.y) == (x, y)


def test_she_waits_for_a_ship_passing_her_berth(carla_mod, tmp_path):  # noqa: F811
    passing = {"id": "tanker", "hull": "feeder", "speed_kn": 8.0,
               "route": [north_east(-700.0, -560.0), north_east(900.0, -560.0)]}
    sw = world(tmp_path, carla_mod, spec(), passing)
    got = []
    s = sw.ships[0]
    run(sw, 0, 400, each=lambda t, w: got.append((t, s.ferry.state)))
    left = next(t for t, state in got if state != "moored")
    assert left > 60 and any(e[0] == "ferry_waits" for e in sw.events)


def test_she_gives_way_by_the_rules(carla_mod, tmp_path):  # noqa: F811
    # a ship from her starboard side, who would meet her half way
    other = {"id": "other", "hull": "feeder", "speed_kn": 8.0,
             "route": [north_east(-1400.0, 100.0), north_east(1500.0, 100.0)]}
    near = {}
    for rules in (False, True):
        out = tmp_path / str(rules)
        out.mkdir()
        sw = world(out, carla_mod, spec(), other, colregs=rules)
        a, b = sw.ships
        gap = []
        run(sw, 0, 480, each=lambda t, w: gap.append(math.hypot(a.ship.x - b.ship.x, a.ship.y - b.ship.y)))
        near[rules] = min(gap)
    assert near[True] > near[False] + 50.0, near


def test_a_water_taxi_keeps_a_timetable_too(carla_mod, tmp_path):  # noqa: F811
    taxi = {**spec(interval_s=240.0, dwell_s=30.0), "id": "taxi", "hull": "water_taxi", "speed_kn": 18.0}
    sw = world(tmp_path, carla_mod, taxi, colregs=True, intent="share")
    run(sw, 0, 560)
    rows = calls(tmp_path)
    assert [(r["berth"], r["what"]) for r in rows][:5] == [
        ("west", "departed"), ("east", "arrived"), ("east", "departed"), ("west", "arrived"), ("west", "departed")]
    arrived = [r for r in rows if r["what"] == "arrived"]
    assert all(abs(float(r["delay_s"])) < 60 and float(r["off_m"]) <= 0.31 and float(r["speed_mps"]) < 0.2 for r in arrived)


def test_she_sends_her_track_only_while_she_sails(carla_mod, tmp_path):  # noqa: F811
    other = {"id": "other", "hull": "feeder", "speed_kn": 8.0,
             "route": [north_east(-3400.0, 100.0), north_east(1500.0, 100.0)]}
    sw = world(tmp_path, carla_mod, spec(), other, colregs=True, intent="share")
    ferry_, got = sw.ships[0], {}
    run(sw, 0, 700, each=lambda t, w: got.setdefault(ferry_.ferry.state, []).append(w.told(ferry_)[0]))
    assert {"moored", "leaving", "sailing", "approaching", "berthing"} <= set(got)
    for state, tracks in got.items():
        assert all((x is not None) == (state == "sailing") for x in tracks), state
    first = got["sailing"][0]
    assert first[-1][1] > first[0][1] + 500.0               # to the berth in the east
    assert sw.told(sw.ships[1])[0] is not None


def test_beside_a_participants_ship_she_is_not_moved_off_her_quay(carla_mod, tmp_path):  # noqa: F811
    sw, p, _ = bridge(tmp_path, carla_mod, fleet=[spec()])
    s = next(x for x in sw.ships if x.name == "ferry")
    assert (s.ship.x, s.ship.y) == pytest.approx((0.0, -600.0), abs=0.5)
    lg = FakeLogger()
    for k in range(600):
        sw.step(k * 0.1, 0.1)
        sw.log_frame(lg, k * 0.1, k)
    assert any(n == "ferry_departed" for _, n, _ in lg.events) and CHANNEL


# -- config ------------------------------------------------------------------------------------------------------

def problems(entry, **sim):
    errs, warns = [], []
    ships.check_config({"ships": {"fleet": [entry]}, "simulation": sim}, "trial", lambda w, m: errs.append(f"{w}: {m}"),
                       lambda w, m: warns.append(f"{w}: {m}"), lambda *a: None)
    return errs, warns


def test_a_good_timetable_passes():
    assert problems(spec()) == ([], [])


@pytest.mark.parametrize("change, says", [
    ({"berths": [berth("a", 0, 0, 0)]}, "at least two"),
    ({"interval_s": None}, "interval_s or departures"),
    ({"departures": [10]}, "one of the two"),
    ({"interval_s": None, "departures": ["08:00"]}, "simulation.time"),
    ({"interval_s": None, "departures": [50, 20]}, "time order"),
    ({"dwell_s": -1}, "at least 0"),
    ({"dwel_s": 5}, "unknown key"),
    ({"double_ended": "yes"}, "true or false"),
    ({"berths": [berth("a", 0, 0, 0, side="left"), berth("b", 0, 900, 0)]}, "is not auto"),
    ({"berths": [berth("a", 0, 0, 0), berth("a", 0, 900, 0)]}, "same name"),
    ({"berths": [{"at": [1.0]}, berth("b", 0, 900, 0)]}, "[lat, lon]"),
])
def test_bad_timetables_are_named(change, says):
    errs, _ = problems(spec(**change))
    assert any(says in e for e in errs), errs


def test_her_speed_is_checked():
    assert any("speed_kn" in e for e in problems({**spec(), "speed_kn": "fast"})[0])


def test_a_yacht_keeps_no_timetable():
    assert any("no timetable" in m for m in problems({**spec(), "hull": "yacht"})[0])


def test_a_route_beside_a_timetable_is_an_error_and_too_little_time_a_warning():
    errs, _ = problems({**spec(), "route": [north_east(0, 0), north_east(0, 100)]})
    assert any("does not go with a timetable" in e for e in errs)
    _, warns = problems(spec(interval_s=150.0))
    assert any("she will be late" in w for w in warns)
