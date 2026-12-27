"""Trams in a trial (trams.py): the timetable, the bent body, walkers on the track, the picture, the logs and the
sounds, against a fake SUMO and a fake CARLA."""
import csv
import math
import xml.etree.ElementTree as ET
from datetime import datetime
from types import SimpleNamespace as NS

import pytest
from test_ships import FakeWorld, carla_mod  # noqa: F401

from coupledcarla import config, trams

O = dict(trams.DEFAULTS)


# -- config ------------------------------------------------------------------------------------------------------

def test_defaults_are_off_and_agree_with_the_config():
    assert not trams.enabled({}) and not trams.enabled({"map": {"trams": "auto"}, "traffic": {"trams": False}})
    assert trams.enabled({"map": {"trams": "auto"}})
    assert config.DEFAULTS["map"]["trams"] is False
    assert trams.options({"traffic": {"trams": config.DEFAULTS["traffic"]["trams"]}}) == O


@pytest.mark.parametrize("change, says", [
    ({"dwel_s": 3}, "not a setting"), ({"length_m": 500}, "from 8 to 80"), ({"sections": 2.5}, "whole number"),
    ({"visual": "mesh"}, "no tram mesh"), ({"priority": "yes"}, "true, false"),
    ({"priority": {"extend": 1}}, "not a set"),
    ({"priority": {"clear_s": 1}}, "from 4 to 60"),
])
def test_wrong_settings_are_named(change, says):
    assert trams.check_config({"traffic": {"trams": O}}) == []
    got = trams.check_config({"traffic": {"trams": change}})
    assert len(got) == 1 and says in got[0], got
    assert trams.check_config({"map": {"trams": "metro"}})


# -- the timetable -----------------------------------------------------------------------------------------------

def test_the_timetables_hour_or_the_default():
    hourly = {"weekday": [0] * 8 + [6] + [0] * 15}
    assert trams.headway_s({"hourly": hourly}, {}, "weekday", 8, 10) == 600
    assert trams.headway_s({"hourly": hourly}, {}, "weekday", 9, 10) is None          # none then, not the default


def test_trams_stand_along_the_line_at_the_start_and_follow_at_the_headway():
    import random
    stops = [(0, 100.0, "a"), (1, 100.0, "b"), (2, 300.0, "c")]
    got = trams.departures({}, [400.0, 400.0, 1200.0], stops, 120.0, 600.0, random.Random(1))
    later = [d for d in got if d[0] > 0]
    assert all(b[0] - a[0] == pytest.approx(120) for a, b in zip(later, later[1:])) and len(later) == 5
    assert all(d[3] == ["a", "b", "c"] for d in later)
    for _, i, pos, ids in [d for d in got if d[0] == 0]:
        assert ids == [s for j, p, s in stops if (j, p) > (i, pos)]         # only the stops still ahead


def test_routes_and_stops_are_written(tmp_path):
    import json
    (tmp_path / "trams.json").write_text(json.dumps({
        "gtfs": {}, "stops": [{"id": "s0", "lane": "e1_0", "pos": 50.0, "len": 300.0, "lines": ["7"]}],
        "lines": [{"ref": "7", "name": "Seven & Co", "osm_id": 1, "colour": "", "edges": ["e1", "e2"], "stops": ["s0"],
                   "interval_min": 5},
                  {"ref": "9", "name": "", "osm_id": 2, "colour": "", "edges": ["gone"], "stops": []}]}))
    net = NS(getEdges=lambda: [NS(getID=lambda k=k: k, getLength=lambda: 300.0) for k in ("e1", "e2")])
    (tmp_path / "stops.add.xml").write_text('<additional>\n  <busStop id="bus" lane="x_0"/>\n</additional>\n')
    said = []
    name, stops, s = trams.routes(tmp_path, tmp_path, 900.0, O, datetime(2026, 5, 4, 8), 1, net, "stops.add.xml",
                                  said.append)
    root = ET.parse(tmp_path / name).getroot()
    v = root.findall("vehicle")
    assert root.find("vType").get("vClass") == "tram" and s["trams"] == len(v) >= 3 and s["lines_running"] == 1
    assert all(x.get("id").startswith("pt_tram_0_") for x in v) and any("left out" in m for m in said)
    assert v[-1].find("stop").attrib == {"busStop": "s0", "duration": "20"}
    b = {x.get("id"): x for x in ET.parse(tmp_path / stops).getroot()}
    assert set(b) == {"bus", "s0"} and float(b["s0"].get("endPos")) == 65.0


# -- the body ----------------------------------------------------------------------------------------------------

def test_the_sections_follow_the_track_round_a_corner():
    r = 25.0                                                       # a quarter circle after a straight
    arc = [(r * math.sin(a), r - r * math.cos(a), 0.0) for a in [k * math.pi / 60 for k in range(31)]]
    trail = [(-60.0, 0.0, 0.0)] + arc[:-1]
    poses = trams.section_poses(trail, arc[-1], 30.0, 5)
    yaws = [p[3] for p in poses]
    assert yaws[0] > 80 and yaws[-1] < 30 and yaws == sorted(yaws, reverse=True)
    for (x, y, _, yaw), (x1, y1, _, yaw1) in zip(poses, poses[1:]):       # each hangs on the one before it
        c = [math.cos(math.radians(a)) * 3.0 for a in (yaw, yaw1)]
        s = [math.sin(math.radians(a)) * 3.0 for a in (yaw, yaw1)]
        assert math.hypot(x - c[0] - (x1 + c[1]), y - s[0] - (y1 + s[1])) < 0.1


def test_a_short_trail_goes_on_straight():
    assert trams.behind([(9.0, 0.0, 0.0)], (10.0, 0.0, 0.0), 30.0) == pytest.approx((-20.0, 0.0, 0.0))


def test_the_boxes_fill_the_length_and_height():
    parts = trams.section_parts(O)
    body = O["length_m"] / 5 - trams.GAP_M
    for sec in parts:
        assert max(f + s / 2 for _, s, f, _ in sec) == pytest.approx(body / 2)
        assert min(u - s / 2 for _, s, _, u in sec) == pytest.approx(trams.FLOOR_M)


# -- walkers -----------------------------------------------------------------------------------------------------

def test_walkers_now_or_soon_on_the_track():
    path = [(s, float(s), 0.0) for s in range(0, 60, 1)]
    assert trams.walker_ahead(path, [(30.0, 0.5, 0, 0)], 8.0, 1.8) == pytest.approx(29, abs=1)
    assert trams.walker_ahead(path, [(30.0, 6.0, 0, 0)], 8.0, 1.8) is None
    assert trams.walker_ahead(path, [(30.0, 6.0, 0, -1.4)], 8.0, 1.8) is not None       # steps on as it comes
    assert trams.walker_ahead(path, [(-5.0, 0.0, 0, 0)], 8.0, 1.8) is None


def test_it_brakes_when_the_service_brake_just_does_and_harder_when_not():
    assert trams.brake(10.0, 200.0) == (0.0, False)
    a, hard = trams.brake(10.0, 45.0)
    assert a == trams.SERVICE and not hard
    assert trams.brake(10.0, 10.0) == (trams.EMERGENCY, True)


# -- the trial ---------------------------------------------------------------------------------------------------

class FakeSumo:
    """One tram going east at 8 m/s that obeys setSpeed."""
    TraCIException = RuntimeError

    def __init__(self):
        self.t, self.x, self.v, self.want, self.stopped, self.mode = 0.0, 0.0, 8.0, -1, False, 31
        self.vehicle = NS(getIDList=lambda: ["car1", "pt_tram_0_0"], getPosition3D=lambda i: (self.x, 0.0, 1.0),
                          getAngle=lambda i: 90.0, getLine=lambda i: "7", getSpeed=lambda i: self.v,
                          isStopped=lambda i: self.stopped, getStops=lambda i, n=0: [1], setSpeed=self._speed,
                          setSpeedMode=lambda i, m: setattr(self, "mode", m), getLanePosition=lambda i: 0.0,
                          getLaneID=lambda i: "l_0")
        self.lane = NS(getShape=lambda i: [(0.0, 0.0), (900.0, 0.0)])
        self.simulation = NS(getTime=lambda: self.t)

    def _speed(self, i, v):
        self.want = v

    def step(self, dt):
        self.t += dt
        self.v = 0.0 if self.stopped else min(8.0, self.v + dt) if self.want < 0 else self.want
        self.x += self.v * dt


def world(tmp_path, carla, sumo, **o):
    tw = trams.TramWorld(FakeWorld(carla) if carla else None, None, {"traffic": {"trams": o}}, tmp_path,
                         log=lambda m: None, traci=sumo)
    tw._paths = NS(_lane_path=lambda vid, reach: [(s, sumo.x + s, 0.0) for s in range(int(reach))])
    return tw


def test_a_walker_on_the_track_stops_it_and_it_goes_on(tmp_path):
    sumo = FakeSumo()
    tw = world(tmp_path, None, sumo)
    man = NS(get_location=lambda: NS(x=100.0, y=0.0), get_velocity=lambda: NS(x=0.0, y=0.0))
    tw.start()
    for k in range(600):
        sumo.step(0.1)
        tw.read()
        tw.step(k * 0.1, 0.1, [man] if k < 400 else [])
        if k == 399:
            assert sumo.v == 0.0 and 90.0 < sumo.x < 99.0
    assert sumo.x > 105.0 and sumo.want == -1 and sumo.mode == 31
    assert tw.summary()["yields_to_walkers"] == 1
    assert [e["kind"] for e in tw.sound_events][0] == "double"
    tw.close()
    with open(tmp_path / "trams.csv") as f:
        r = list(csv.DictReader(f))
    assert len(r) == 120 and any(x["held_by_walker"] == "1" for x in r)


def test_shown_logged_shared_and_heard(carla_mod, tmp_path):  # noqa: F811
    sumo = FakeSumo()
    tw = world(tmp_path, carla_mod, sumo, max_shown=1)
    sent, rows, events, told = [], [], [], []
    tw.queue = sent.append
    tw.focus = lambda: [NS(x=50.0, y=0.0)]
    tw.start()
    for k in range(50):
        sumo.stopped = 20 <= k < 40
        sumo.step(0.1)
        tw.read()
        tw.step(k * 0.1, 0.1)
        tw.log_frame(NS(drone_rows=lambda t, f, r: rows.extend(r), event=lambda *a: events.append(a[2])), k * 0.1, k)
        tw.broadcast(NS(broadcast=told.append), k)
    assert len(tw.world.spawned) == sum(map(len, tw.parts)) and all(not a.physics for a in tw.world.spawned)
    assert len(rows) == 50 and {r[1] for r in rows} == {"tram"}
    assert events == ["tram_arrives", "tram_departs"]
    poses, velocity = {}, {}
    tw.share(poses, velocity)
    assert len(poses) == 5 and len(tw.vehicles()) == 5
    from coupledcarla import scramble       # props: a walker beside a moving one is not counted as killed
    fast = {i: (x, y, yaw, 8.0, hl, hw) for i, (x, y, yaw, _, hl, hw) in poses.items()}
    beside = {1: next(iter(fast.values()))[:2]}
    assert scramble.kill_suspects(beside, fast, 0.04) == {}
    assert scramble.kill_suspects(beside, {99999: next(iter(fast.values()))}, 0.04)[1][0] == 99999
    kinds = [m["type"] for m in told]
    assert kinds.count("tram_sounds") == 10 and [m["kind"] for m in told if m["type"] == "sound_event"] == ["single"]
    last = [c for c in sent if c[0] == "tf"][-len(tw.world.spawned):]
    assert max(c[2].location.x for c in last) <= sumo.x < max(c[2].location.x for c in last) + 3.0
    tw.close()


def test_the_stations_hear_trams_and_bells():
    pytest.importorskip("numpy")
    from coupledcarla import soundscape
    assert any("tram_bell" in getattr(c, "EVENT_DBA", {}) for c in vars(soundscape).values())
    assert {"trams", "tram_db", "tram_distance_m"} <= set(config.DEFAULTS["sound"])
