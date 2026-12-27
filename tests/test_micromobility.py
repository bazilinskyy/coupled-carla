"""Delivery robots and e-scooters (micromobility.py): the robot's behaviour at kerbs, among people and vehicles, the
random ways, what a trial shows and logs against a fake world, the scooters' SUMO types, draws and routes, and the
config checks. No CARLA, no SUMO, no network."""
import importlib.util
import math
import random
import sys
import types
import xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace as NS

import pytest
from test_ships import FakeWorld, carla_mod  # noqa: F401

from coupledcarla import compat, config, drivermix, drivers, traffic, validate
from coupledcarla import micromobility as mm
from coupledcarla.crowdpeds import Segment, critical_gap
from coupledcarla.strokefont import GLYPHS

DT = 0.05


def road(x, y):
    """A carriageway 7 m wide across the way, x 20 to 27."""
    return 20.0 < x < 27.0


def drive(r, seconds, people=lambda t: (), vehicles=lambda t: (), t0=0.0):
    """[(t, x, y, v, state)] and the least distance between the robot's middle and a person's."""
    out, least = [], math.inf
    for k in range(int(round(seconds / DT))):
        t = t0 + k * DT
        ppl = list(people(t))
        r.step(t, DT, ppl, list(vehicles(t)))
        x, y = r.pos
        least = min([least] + [math.hypot(px - x, py - y) for px, py, *_ in ppl])
        out.append((t, x, y, r.v, r.state))
    return out, least


def fresh(name):
    """coupledcarla.<name> read again with this test's stand-ins, whatever other tests imported."""
    spec = importlib.util.spec_from_file_location(f"coupledcarla._{name}_micro",
                                                  Path(mm.__file__).with_name(f"{name}.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def car(x, y, yaw, v):
    a = math.radians(yaw)
    return x, y, yaw, v, 2.3, 0.95, v * math.cos(a), v * math.sin(a)


def names(r):
    return [n for n, _ in r.events]


# -- the way -----------------------------------------------------------------------------------------------------------

def test_the_crossings_of_a_way():
    way = mm.Way([(0, 0), (50, 0)])
    (s0, s1), = mm.crossings(way, road)
    assert (s0, s1) == (pytest.approx(20, abs=0.3), pytest.approx(27, abs=0.3))
    narrow = lambda x, y: 20 < x < 23 or 24 < x < 27                    # noqa: E731 - a refuge of 1 m, one of 3 m
    assert len(mm.crossings(way, narrow)) == 1
    assert len(mm.crossings(way, lambda x, y: 20 < x < 23 or 26 < x < 29)) == 2
    for bad, word in ((lambda x, y: x < 5, "starts"), (lambda x, y: x > 45, "ends"), (lambda x, y: 5 < x < 45, "along")):
        with pytest.raises(ValueError, match=word):
            mm.crossings(way, bad)
    assert mm.Way([(0, 0), (0, 10)]).beside(5, 1.0) == (pytest.approx(-1.0), pytest.approx(5.0))   # right of south: west


# -- alone -------------------------------------------------------------------------------------------------------------

def test_it_drives_its_route_at_its_speed_and_stops_at_the_end():
    r = mm.Robot("r", [(0, 0), (30, 0), (30, 20)], 6)
    log, _ = drive(r, 60)
    assert max(v for *_, v, _ in log) == pytest.approx(6 / 3.6, rel=0.01)
    assert math.dist(r.pos, (30, 20)) < 0.1 and r.done and r.state == "arrived" and r.v == 0.0
    assert mm.Robot("r", [(0, 0), (9, 0)], 40).cruise == pytest.approx(6 / 3.6)       # never faster than that
    assert abs(r.yaw - 90.0) < 1.0


def test_return_turns_back():
    r = mm.Robot("r", [(0, 0), (10, 0)], 6, at_end="return")
    drive(r, 9)
    assert "robot_arrived" in names(r) and not r.done
    log, _ = drive(r, 7)
    assert log[-1][1] < 5.0


def test_it_waits_for_its_start():
    r = mm.Robot("r", [(0, 0), (10, 0)], start_s=5)
    log, _ = drive(r, 8)
    assert all(x == 0.0 for t, x, *_ in log if t < 5) and log[-1][1] > 2.0


# -- the road ----------------------------------------------------------------------------------------------------------

def crossing_robot(**kw):
    return mm.Robot("r", [(10, 0), (40, 0)], 6, on_road=road, **kw)


def test_it_stops_at_the_kerb_and_crosses_an_empty_road():
    r = crossing_robot()
    log, _ = drive(r, 40)
    waits = [q for q in log if q[4] == "waiting"]
    assert waits and all(q[1] + mm.ROBOT_L / 2 < 20.0 for q in waits)
    assert waits[-1][0] - waits[0][0] >= mm.LOOK_S - 2.1 * DT
    assert names(r)[:3] == ["robot_waits", "robot_crosses", "robot_crossed"] and r.done and r.crossed == 1
    assert all(q[4] == "crossing" for q in log if 20.0 < q[1] < 27.0)


def stream(gap_s, v=10.0, until=60.0):
    """Cars down the road (x 23.5, from y -300 on), one every gap_s; then none."""
    def at(t):
        out = []
        for k in range(200):
            y = -30.0 + v * (t - k * gap_s)
            if -300 < y < 100 and k * gap_s < until:
                out.append(car(23.5, y, 90.0, v))
        return out
    return at


def test_it_waits_for_a_gap_that_is_long_enough():
    need = critical_gap(7 + mm.ROBOT_L + 2 * mm.KERB_M, 6 / 3.6)
    r = crossing_robot()
    drive(r, 55, vehicles=stream(0.6 * need))
    assert r.state == "waiting" and "robot_crosses" not in names(r)          # however long it waits
    log, _ = drive(r, 40, vehicles=stream(0.6 * need), t0=55)
    assert r.done                                                             # behind the last car
    r = crossing_robot()
    hit = []
    cars = stream(1.6 * need, until=600.0)
    for k in range(int(60 / DT)):
        now = cars(k * DT)
        r.step(k * DT, DT, (), now)
        hit.append(any(mm.box_hits(*r.pos, b, 0.0, 0.3) for b in now))
    assert r.done and not any(hit)


def test_a_signal_decides():
    asked = []

    def signal(a, b, need):
        asked.append((a, b, need))
        return len(asked) > 100
    r = crossing_robot(signal=signal)
    log, _ = drive(r, 40, vehicles=lambda t: [car(23.5, -14.0, 90.0, 0.6)])         # a car close by, held by its red
    wait = [t for t, *_, s in log if s == "waiting"]
    assert wait[-1] - wait[0] > 5.0 and r.done
    a, b, need = asked[0]
    assert a[0] < 20 < 27 < b[0] and need > 7 / (6 / 3.6)


def test_it_holds_rather_than_drive_under_a_car():
    r = crossing_robot()
    k = 0
    while r.pos[0] < 21.0:
        r.step(k * DT, DT)
        k += 1
    t0 = k * DT
    # a car that comes out of nowhere in the far lane and does not brake
    log, _ = drive(r, 12, vehicles=lambda t: [car(25.2, -20.0 + 10.0 * (t - t0), 90.0, 10.0)], t0=t0)
    assert "robot_holds" in names(r)
    for t, x, y, *_ in log:
        assert not mm.box_hits(x, y, car(25.2, -20.0 + 10.0 * (t - t0), 90.0, 10.0), 0.0, 0.3)
    assert log[-1][1] > 27.0


def test_a_vehicle_that_stands_in_its_way():
    bus = (23.5, 0.5, 90.0, 0.0, 5.1, 1.25, 0.0, 0.0)
    r = crossing_robot()
    log, _ = drive(r, 60, vehicles=lambda t: [bus] if t < 30 else [])
    assert all(x < 20.0 for t, x, *_ in log if t < 30) and r.done                    # behind the kerb until it leaves
    r = crossing_robot()
    k = 0
    while r.pos[0] < 20.5:
        r.step(k * DT, DT)
        k += 1
    t0 = k * DT                                                                       # stops across its way meanwhile
    log, _ = drive(r, 40, vehicles=lambda t: [bus] if t < t0 + 15 else [], t0=t0)
    assert not any(mm.box_hits(x, y, bus, 0.0, 0.3) for t, x, y, *_ in log if t < t0 + 15)
    assert "robot_holds" in names(r) and r.done


# -- people --------------------------------------------------------------------------------------------------------------

def test_it_stops_for_somebody_in_its_way_who_leaves():
    r = mm.Robot("r", [(0, 0), (40, 0)], 6, free=lambda x, y: abs(y) < 0.5)          # no room beside
    log, least = drive(r, 40, people=lambda t: [(12.0, 0.0, 0.0, 0.0)] if t < 20 else [])
    stood = [q for q in log if q[4] == "after_you"]
    assert stood and all(q[3] < 0.2 for q in stood[20:]) and least > mm.ROBOT_L / 2 + mm.PED_R + 0.3
    assert "robot_after_you" in names(r) and r.done


@pytest.mark.parametrize("walk", [0.6, 0.9, 1.0, 1.25, 1.4])
@pytest.mark.parametrize("wobble", [0.0, 0.15])
def test_behind_somebody_who_walks_its_way_it_does_not_twitch(walk, wobble):
    r = mm.Robot("r", [(0, 0), (90, 0)], 6)                  # it follows, or passes once (CARLA, 2026-12-27: 20 a second)
    yaws, near = [], 9.0
    for k in range(int(45 / DT)):
        t = k * DT
        p = (6.0 + walk * t, 0.1 + wobble * math.sin(1.3 * t), walk + wobble * math.sin(9.0 * t), 0.0)
        r.step(t, DT, [p])
        yaws.append(r.yaw)
        near = min(near, math.dist(r.pos[:2], p[:2]))
    turns = sum(abs(b - a) > 1.0 and abs(c - b) > 1.0 and (b - a) * (c - b) < 0 for a, b, c in zip(yaws, yaws[1:], yaws[2:]))
    assert names(r).count("robot_passes") <= 2 and turns < 10
    assert near > mm.ROBOT_W / 2 + mm.PED_R
    assert (r.s > 6.0 + walk * 45) == (walk < 0.8)


def test_it_goes_round_somebody_who_stands_there():
    r = mm.Robot("r", [(0, 0), (30, 0)], 6)
    log, least = drive(r, 40, people=lambda t: [(12.0, 0.1, 0.0, 0.0)])
    assert r.done and "robot_passes" in names(r)
    assert least > mm.ROBOT_W / 2 + mm.PED_R + 0.1
    assert abs(log[-1][2]) < 0.05                                                    # back on its route
    assert min(q[3] for q in log if 10 < q[1] < 13) < 0.7 * 6 / 3.6                  # slower beside them
    assert max(abs(q[2]) for q in log) <= mm.MAX_SIDE_M


def test_somebody_who_steps_in_front_of_it():
    r = mm.Robot("r", [(0, 0), (30, 0)], 6)
    front = []

    def people(t):                                                                   # 0.9 m before its front at t = 5
        if not front and t >= 5.0:
            front.append(r.pos[0] + mm.ROBOT_L / 2 + 0.9)
        return [(front[0], 0.0, 0.0, 0.0)] if front else []
    log, least = drive(r, 40, people=people)
    x0 = front[0]
    assert all(q[1] + mm.ROBOT_L / 2 < x0 for q in log if 5.0 < q[0] < 5.0 + mm.AFTER_YOU_S)
    assert least > mm.ROBOT_W / 2 + mm.PED_R - 0.05 and r.done                       # it asked first, then went round


def test_it_does_not_step_onto_the_road_or_through_a_wall():
    only_left = mm.Robot("r", [(0, 0), (30, 0)], 6, on_road=lambda x, y: y > 0.6)
    log, _ = drive(only_left, 40, people=lambda t: [(12.0, 0.0, 0.0, 0.0)])
    assert only_left.done and min(q[2] for q in log) < -0.5 and max(q[2] for q in log) < 0.1
    nowhere = mm.Robot("r", [(0, 0), (30, 0)], 6, on_road=lambda x, y: y > 0.6, free=lambda x, y: y > -0.6)
    log, _ = drive(nowhere, 40, people=lambda t: [(12.0, 0.0, 0.0, 0.0)])
    assert log[-1][1] < 11.5 and nowhere.state == "after_you"


def test_it_lets_somebody_cross_its_way():
    r = mm.Robot("r", [(0, 0), (30, 0)], 6)
    log, least = drive(r, 30, people=lambda t: [(9.0, -8.0 + 1.3 * t, 0.0, 1.3)])
    assert least > 0.8 and "robot_after_you" in names(r) and r.done


def test_a_person_walking_towards_it_and_two_robots():
    r = mm.Robot("r", [(0, 0), (40, 0)], 6)
    _, least = drive(r, 40, people=lambda t: [(30.0 - 1.3 * t, 0.0, -1.3, 0.0)])
    assert least > mm.ROBOT_W / 2 + mm.PED_R and r.done
    a, b = mm.Robot("a", [(0, 0), (30, 0)], 6), mm.Robot("b", [(30, 0), (0, 0)], 6)
    least = math.inf
    for k in range(int(60 / DT)):
        pa, pb = (*a.pos, *a.vel), (*b.pos, *b.vel)
        a.step(k * DT, DT, [pb])
        b.step(k * DT, DT, [pa])
        least = min(least, math.dist(a.pos, b.pos))
    assert a.done and b.done and least > mm.ROBOT_W


def test_speeds_change_gently():
    r = crossing_robot()
    log, _ = drive(r, 40, people=lambda t: [(12.0, 0.1, 0.0, 0.0)])
    steps = [(b[3] - a[3]) / DT for a, b in zip(log, log[1:]) if a[3] > 0.3 or b[3] > a[3]]   # but the last crawl
    assert max(steps) <= mm.ACCEL + 1e-6 and min(steps) >= -mm.HARD_BRAKE - 1e-6


# -- random ways ---------------------------------------------------------------------------------------------------------

def test_random_ways_keep_to_the_pavements():
    # a road 100 m long along x, its kerbs at net y +5 and -5, a marked crossing in the middle
    seg = Segment("e", [(2.5 * i, 5.0) for i in range(41)], [(2.5 * i, -5.0) for i in range(41)], crossings=[20])
    on = lambda x, y: abs(y) < 3.5                                                   # noqa: E731
    ways = mm.random_routes([seg], [(50, 0)], 60, 5, 3, 200, on)
    assert len(ways) == 5 and ways == mm.random_routes([seg], [(50, 0)], 60, 5, 3, 200, on)
    assert ways != mm.random_routes([seg], [(50, 0)], 60, 5, 4, 200, on)
    for w in ways:
        way = mm.Way(w)
        assert 40 <= way.length <= 201 and len(mm.crossings(way, on)) <= 3
    assert mm.random_routes([seg], [(900, 900)], 60, 5, 3, 200, on) == []


def test_a_way_stops_where_it_would_turn_straight_back():
    assert mm.without_backtracks([(0, 0), (5, 0), (5, 0), (9, 1), (9, 8), (9, 2), (0, 0)]) == [(0, 0), (5, 0), (9, 1), (9, 8)]
    ring = [(0, 0), (10, 0), (10, 10), (0, 10), (0, 1), (10, 0.5)]
    assert mm.without_backtracks(ring) == ring[:4]


# -- in a trial ------------------------------------------------------------------------------------------------------------

class Log:
    def __init__(self):
        self.events, self.rows = [], []

    def event(self, t, frame, name, aid, detail):
        self.events.append((name, aid, detail))

    def drone_rows(self, t, frame, recs):
        self.rows += recs


GEO = NS(to_carla=lambda lat, lon: (lat, lon))                                       # metres as degrees


def micro(carla, cfg, **kw):
    sent, lines = [], []
    m = mm.Micro(FakeWorld(carla), GEO, cfg, None, road, lambda x, y: True, lambda a, b, n: None, [(0, 0)], lambda: [],
                 60, NS(draw_line=lambda a, b, **k: lines.append(k)), sent.append, None, lambda x, y: 2.0 + 0.01 * x,
                 lambda m: None, **kw)
    return m, sent, lines


@pytest.fixture
def drawn(monkeypatch, carla_mod):  # noqa: F811
    words = []
    monkeypatch.setattr(carla_mod, "Color", lambda *a: a, raising=False)
    monkeypatch.setitem(sys.modules, "coupledcarla.ai",
                        NS(stroke_text=lambda d, at, along, up, text, **k: words.append((text, at, along))))
    return words


def test_robots_in_a_trial(carla_mod, drawn):  # noqa: F811
    m, sent, lines = micro(carla_mod, {"robots": {"speed_kmh": 5, "fleet": [
        {"id": "r1", "route": [[10, 0], [40, 0]], "start_s": 1}, {"id": "bad", "route": [[22, 0], [40, 0]]}]}})
    log = Log()
    assert len(m.robots) == 1 and not m.walkers
    on = 0
    for k in range(int(40 / DT)):
        m.step(k * DT, DT, [], lambda: [])
        m.log_frame(log, k * DT, k)
        on += bool(m.on_road())
    assert [n for n, *_ in log.events][:3] == ["micro_failed", "robot_spawn", "robot_waits"]
    assert 0 < on * DT < 10.0                                                        # only while it crosses
    assert len(m.world.spawned) == len(mm.robot_parts()) == 11
    assert all(not a.physics and not a.collisions for a in m.world.spawned)
    role, kind, type_id, aid, tf, v, a, state = log.rows[-1]
    assert (role, kind, type_id, state) == ("r1", "robot", "robot.delivery", "arrived") and aid == m.world.spawned[0].id
    assert tf.location.z == pytest.approx(2.4, abs=0.02)                              # on the ground there
    ups = [c[2].location.z for c in sent[-11:]]
    assert min(ups) >= tf.location.z and max(ups) < tf.location.z + mm.ROBOT_H
    assert {w for w, *_ in drawn} >= {"WAITING", "CROSSING", "ARRIVED"} and lines
    assert {r[7] for r in log.rows} == {"driving", "waiting", "crossing", "arrived"}
    assert m.bodies()[0][4] > 0 and m.summary()["crossings"] == {"r1": 1}


def test_the_word_is_readable_from_the_front(carla_mod, drawn):  # noqa: F811
    m, _, _ = micro(carla_mod, {"robots": {"fleet": [{"id": "r", "route": [[10, 0], [40, 0]]}]}})
    for k in range(int(9 / DT)):
        m.step(k * DT, DT, [], lambda: [])
    text, at, along = next(w for w in drawn if w[0] == "WAITING")
    # it heads east; who reads its front looks west and has the north (CARLA -y) at the right
    assert 19.5 < at.x < 20.0 and (along.x, along.y) == (pytest.approx(0, abs=1e-6), pytest.approx(-1))
    assert all(set(word.replace(" ", "")) <= set(GLYPHS) for word, _ in mm.STATES.values())


def test_visual_none_only_logs(carla_mod, drawn):  # noqa: F811
    m, sent, lines = micro(carla_mod, {"visual": "none", "robots": {"fleet": [{"id": "r", "route": [[0, 0], [15, 0]]}]}})
    log = Log()
    for k in range(40):
        m.step(k * DT, DT, [], lambda: [])
        m.log_frame(log, k * DT, k)
    assert not m.world.spawned and not sent and not lines and not drawn and len(log.rows) == 40
    assert log.rows[0][3] < 0


def test_a_vehicle_that_touches_it_is_logged(carla_mod, drawn):  # noqa: F811
    m, _, _ = micro(carla_mod, {"robots": {"fleet": [{"id": "r", "route": [[0, 0], [15, 0]]}]}})
    log = Log()
    for k in range(20):
        m.step(k * DT, DT, [], lambda: [car(1.0, 0.0, 0.0, 0.0)])
        m.log_frame(log, k * DT, k)
    assert [n for n, *_ in log.events].count("robot_hit") == 1


def test_the_yielding_takes_a_robot_for_a_walker(carla_mod, drawn, monkeypatch):  # noqa: F811
    """yielding.SumoYield itself, with a stand-in for TraCI: a car stops for a robot on the road, not for one at the kerb."""
    calls = []
    traci = types.ModuleType("traci")
    traci.TraCIException = type("E", (Exception,), {})
    traci.vehicle = NS(setSpeed=lambda s, v: calls.append(("speed", v)), slowDown=lambda s, v, d: calls.append(("slow", v)),
                       setSpeedMode=lambda *a: None)
    monkeypatch.setitem(sys.modules, "traci", traci)
    yielding = fresh("yielding")
    m, _, _ = micro(carla_mod, {"robots": {"fleet": [{"id": "r", "route": [[10, 0], [40, 0]]}]}})
    y = yielding.SumoYield(every=1)
    y.on_carriageway = road
    sync = NS(sumo2carla_ids={"car": 7}, poses={7: (23.5, -14.0, 90.0, 8.0, 2.3, 0.95)})
    k = 0
    while m.robots[0].robot.state != "waiting":
        m.step(k * DT, DT, [], lambda: [])
        k += 1
    for _ in range(10):
        y.step(sync, None, m.walkers, DT)
    assert not calls and not y.events
    while m.robots[0].robot.pos[0] < 22.0:
        m.step(k * DT, DT, [], lambda: [])
        k += 1
    for _ in range(10):
        y.step(sync, None, m.walkers, DT)
    assert calls and y.events[0][0] == "sumo_yields"


def test_the_logger_writes_the_display_state(carla_mod, monkeypatch):  # noqa: F811
    monkeypatch.setattr(carla_mod, "VehicleLightState", type("LS", (), {"__getattr__": lambda s, n: 1})(), raising=False)
    logger = fresh("logger")
    lg = object.__new__(logger.TrialLogger)
    lg.geo, lg.rows, rows = NS(to_latlon=lambda x, y: (x, y)), 0, []
    lg.w = NS(writerow=rows.append)
    c, z = carla_mod, carla_mod.Vector3D()
    lg.drone_rows(1.0, 5, [("r", "robot", "robot.delivery", 3, c.Transform(), z, z, "waiting"),
                           ("d", "drone", "drone.x", 4, c.Transform(), z, z)])
    i = logger.COLUMNS.index("ehmi")
    assert [r[i] for r in rows] == ["waiting", ""] and [r[logger.COLUMNS.index("kind")] for r in rows] == ["robot", "drone"]


# -- e-scooters ------------------------------------------------------------------------------------------------------------

def tc_with(share, bikes=None, **sc):
    tc = config._merge(config.DEFAULTS, {"micromobility": {"scooters": {"share": share, **sc}}})
    if bikes:
        tc["traffic"]["bike_types"] = dict(bikes)
    return tc


def test_a_share_of_the_bicycles():
    tc = tc_with(0.2, {"vehicle.gazelle.omafiets": 4, "vehicle.bh.crossbike": 1})
    mm.add_scooters(tc)
    mm.add_scooters(tc)                                                              # once
    b = tc["traffic"]["bike_types"]
    sid = "vehicle.gazelle.omafiets#scooter25"
    assert b[sid] / sum(b.values()) == pytest.approx(0.2) and len(b) == 3
    assert b["vehicle.gazelle.omafiets"] / b["vehicle.bh.crossbike"] == pytest.approx(4)
    tc = tc_with(1.0, blueprint="vehicle.my.scooter", speed_kmh=20)
    mm.add_scooters(tc)
    assert list(tc["traffic"]["bike_types"]) == ["vehicle.my.scooter#scooter20"]


def test_without_a_share_the_traffic_is_as_before():
    tc = config._merge(config.DEFAULTS, {})
    was = dict(tc["traffic"]["bike_types"])
    before = traffic._vtypes(tc["traffic"])
    mm.add_scooters(tc)
    assert tc["traffic"]["bike_types"] == was and traffic._vtypes(tc["traffic"]) == before and "scooter" not in before
    assert not mm.wanted(tc) and mm.make(tc, *[None] * 13) is None


def test_the_scooters_vtype():
    tc = tc_with(0.3)
    mm.add_scooters(tc)
    types_ = {v.get("id"): v for v in ET.fromstring(traffic._vtypes(tc["traffic"])).iter("vType")}
    sid, = [k for k in types_ if mm.is_scooter(k)]
    v, bike = types_[sid], types_[sid.split("#")[0]]
    assert v.get("vClass") == "bicycle" and float(v.get("maxSpeed")) == pytest.approx(25 / 3.6, abs=0.001)
    assert float(v.get("accel")) == 1.5 > float(bike.get("accel")) and float(v.get("length")) == 1.2
    assert float(v.get("width")) == pytest.approx(0.6 + 2 * drivers.BIKE_SIDE_M)
    red = ET.fromstring(drivers.bike_red_runner(sid, "EIDM"))                         # the red-runners' file stays valid
    assert red.get("id") == sid + drivers.RED_RUNNER


def test_their_kind():
    assert mm.kind("vehicle.bh.crossbike#scooter25@bike7") == "scooter" and mm.kind("vehicle.bh.crossbike") is None
    assert mm.kind(None) is None
    assert compat.traffic_kind("vehicle.bh.crossbike", "bicycle", {}, None) == "bike"


class Vehicles:
    def __init__(self, type_id):
        self.type_id, self.set = type_id, {}

    def getTypeID(self, vid):
        return self.type_id

    def getSpeed(self, vid):
        return 0.0

    def __getattr__(self, name):
        return lambda vid, *a: self.set.__setitem__(name if len(a) == 1 else (name, a[0]), a[-1])


def test_riders_differ_but_keep_the_scooters_speed():
    speeds = []
    for k in range(200):
        v = Vehicles("vehicle.bh.crossbike#scooter25@x")
        p = drivermix.apply(f"bike{k}", "bicycle", 42, NS(vehicle=v, vehicletype=NS(getIDList=lambda: [
            "vehicle.bh.crossbike#scooter25#red"])))
        assert "setType" not in v.set and "setAccel" not in v.set and not p["red_runner"]
        speeds.append(3.6 * v.set["setMaxSpeed"])
    assert max(speeds) <= 25.01 and min(speeds) >= 14.9 and 21.5 < sum(speeds) / 200 < 24
    v = Vehicles("vehicle.bh.crossbike@x")                                           # a cyclist as before
    p = drivermix.apply("bike1", "bicycle", 42, NS(vehicle=v, vehicletype=NS(getIDList=lambda: [])))
    want = drivermix.draw("bike", drivermix.rng_for("bike1", 42))
    assert p == {**want, "red_runner": False} and v.set["setAccel"] == want["accel"]


def test_the_cheapest_route_over_the_candidates():
    links = {("a", "c"): (10, ["a", "x", "c"]), ("b", "c"): (3, ["b", "c"]), ("a", "d"): (1, ["a", "d"]),
             ("c", "e"): (1, ["c", "e"]), ("d", "e"): (50, ["d", "y", "e"])}
    link = lambda a, b: links.get((a, b))                                            # noqa: E731
    assert mm.best_route([["a", "b"], ["c", "d"], ["e"]], link) == ["b", "c", "e"]
    assert mm.best_route([["e"], ["a"]], link) is None
    assert mm.best_route([["a"], ["a"]], link) == ["a"]


def test_a_scripted_scooter():
    calls, there = [], []

    def rec(name):
        return lambda *a, **k: calls.append((name, *a, k)) if k else calls.append((name, *a))
    vt = NS(getIDList=lambda: ["vehicle.bh.crossbike"], **{n: rec(n) for n in (
        "copy", "setMaxSpeed", "setSpeedFactor", "setAccel", "setDecel", "setLength", "setWidth")})
    tr = NS(vehicletype=vt, route=NS(add=rec("route")), vehicle=NS(
        add=lambda sid, *a, **k: (there.append(sid), calls.append(("add", sid, k))), getIDList=lambda: there,
        setMaxSpeed=rec("max"), getDistance=lambda sid: 60.0),
        simulation=NS(findRoute=lambda a, b, t: NS(edges=[a, b], length=5.0)))

    def lane(eid, d):
        return NS(getEdge=lambda: NS(getID=lambda: eid), allows=lambda c: c == "bicycle", getLength=lambda: 100.0,
                  getClosestLanePosAndDist=lambda p: (30.0, d)), d
    net = NS(getNeighboringLanes=lambda x, y, r: [lane("e1" if x < 50 else "e2", 2.0)])
    tc = {"traffic": {"bike_types": {"vehicle.bh.crossbike": 1}}}
    s = mm.Scooters({"speed_kmh": 25, "fleet": [{"id": "s", "route": [[0, 0], [90, 0]], "start_s": 2, "speed_kmh": 18,
                                                 "triggers": [{"at_m": 50, "speed_kmh": 9}]}]},
                    tc, lambda lat, lon: (lat, lon), net, traci_mod=tr)
    s.step(1.0)
    assert not calls
    s.step(2.0)
    assert ("copy", "vehicle.bh.crossbike", "vehicle.bh.crossbike#scooter25") in calls and there == ["scooter_s"]
    assert ("route", "scooter_s", ["e1", "e2"]) in calls
    s.step(2.1)
    assert [c for c in calls if c[0] == "max"] == [("max", "scooter_s", 5.0), ("max", "scooter_s", 2.5)]
    there.clear()
    s.step(3.0)
    assert [n for n, _ in s.events] == ["scooter_start", "scooter_speed", "scooter_arrived"]


# -- the crowd, the config ---------------------------------------------------------------------------------------------------

def test_the_crowd_sees_the_robots():
    from coupledcarla.crowdpeds import CrowdSim
    sim = NS(state=[], _participant_xy=lambda: [], PARTICIPANT_RADIUS=0.5, _known_spots=lambda: [], HELD_BODY=0.3,
             props=None, crossings=None, bodies=None, _gid=None)
    assert CrowdSim._others(sim) == []
    sim.bodies = lambda: [(1.0, 2.0, 0.5, 0.0, 0.45)]
    assert CrowdSim._others(sim) == [(1.0, 2.0, 0.5, 0.0, -5, 0.45)]


def problems(mc, **tc):
    err, warn = [], []
    mm.check_config({"micromobility": mc, "traffic": {"bikes_per_hour": 100}, **tc}, "t", 100,
                    lambda w, m: err.append(f"{w}: {m}"), lambda w, m: warn.append(f"{w}: {m}"), lambda *a: None)
    return err, warn


def test_config_checks():
    r = [[51.44, 5.47], [51.45, 5.47]]
    assert problems(config.DEFAULTS["micromobility"]) == ([], []) == problems({})
    ok = {"robots": {"fleet": [{"id": "a", "route": r, "at_end": "return"}], "count": 3},
          "scooters": {"share": 0.2, "fleet": [{"id": "b", "route": r, "triggers": [{"at_m": 5, "speed_kmh": 0}]}]}}
    assert problems(ok) == ([], [])
    for mc, word in (({"visual": "mesh"}, "visual"), ({"robots": {"count": 2.5}}, "count"), ({"robots": {"count": 99}}, "count"),
                     ({"robots": {"speed_kmh": 9}}, "0.5 to 6"), ({"scooters": {"share": 3}}, "0 to 1"),
                     ({"scooters": {"blueprint": "scooter"}}, "blueprint"), ({"robots": {"fleet": [{"route": r}]}}, "id"),
                     ({"robots": {"fleet": [{"id": "a", "route": r[:1]}]}}, "two"),
                     ({"robots": {"fleet": [{"id": "a", "route": r, "at_end": "loop"}]}}, "at_end"),
                     ({"robots": {"fleet": [{"id": "a", "route": r, "wheels": 6}]}}, "unknown"),
                     ({"scooters": {"fleet": [{"id": "a b", "route": r}]}}, "letters"),
                     ({"scooters": {"fleet": [{"id": "a", "route": r, "triggers": [{"speed_kmh": 5}]}]}}, "trigger 1"),
                     ({"robots": {"fleet": [{"id": "a", "route": r}, {"id": "a", "route": r}]}}, "taken")):
        err, _ = problems(mc)
        assert len(err) == 1 and word in err[0], (mc, err)
    assert "taken" in problems({"robots": {"fleet": [{"id": "x", "route": r}]}}, agents=[{"id": "x"}])[0][0]
    assert "no bicycles" in problems({"scooters": {"share": 0.2}}, traffic={"bikes_per_hour": 0})[1][0]


def test_the_example_is_valid_and_a_trial_may_override_it():
    raw, cfg = validate.load(Path(__file__).parents[1] / "experiments" / "eindhoven_robots_scooters.yaml")
    rep, _ = validate.check(raw, cfg, roads=False)
    assert rep.errors == []
    tc = config.trial_config(cfg, {"micromobility": {"robots": {"count": 7}}})
    assert tc["micromobility"]["robots"]["count"] == 7 and tc["micromobility"]["robots"]["fleet"]
    assert mm.wanted(tc)
