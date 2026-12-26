"""Ships that sail by themselves: who gives way (colregs.py), routes and triggers (shiproute.py), the AI ships and the
participant's automated ship with its take-over (studytools.py), and the analysis of a trial (shipanalysis.py)."""
import csv
import math
import types
from types import SimpleNamespace as NS

import numpy as np
import pytest
from test_responses import FakeLogger as StudyLogger
from test_shippilot import bridge
from test_ships import carla_mod, north_east  # noqa: F401
from test_takeover import FakeDashboard

from coupledcarla import colregs, shiproute, takeover, validate
from coupledcarla import shipinput as si
from coupledcarla import shipmodel as sm
from coupledcarla import shippilot as sp
from coupledcarla.studytools import HostStudy, StationStudy

E, N, W, S = (math.radians(d) for d in (90, 0, 270, 180))


def going(psi, v):
    return (v * math.cos(psi), v * math.sin(psi))


# -- the rules ---------------------------------------------------------------------------------------------------

@pytest.mark.parametrize("at, psi, v, kind, gives", [
    ((0, 2000), W, 5, "head_on", True),
    ((1000, 1000), S, 5, "crossing", False),            # from port (north of a ship going east): she stands on
    ((-1000, 1000), N, 5, "crossing", True),            # from starboard
    ((0, 1000), E, 2, "overtaking", True),
    ((0, -1000), E, 9, "overtaken", False),
    ((-20, 1000), E, 0, "stopped", True),
    ((400, 1000), math.radians(265), 5, "head_on", True),      # nearly opposite, each to port of the other
    ((400, 1000), math.radians(240), 5, "crossing", False),
])
def test_who_gives_way(at, psi, v, kind, gives):
    assert colregs.encounter((0, 0), E, going(E, 5), at, psi, going(psi, v)) == (kind, gives)


def test_overtaking_begins_22_5_deg_abaft_the_beam():
    for deg, kind in ((112, "crossing"), (113, "overtaking")):          # seen from the slower ship going north
        a = math.radians(deg)
        me = (1000 * math.cos(a), 1000 * math.sin(a))
        assert colregs.encounter(me, N, going(N, 8), (0, 0), N, going(N, 4))[0] == kind


def meet(tracks, rules, seconds=1500, dt=0.5):
    """Ships [(north, east, heading deg, speed kn, hull)] that sail 12 km straight ahead; the least hull-to-hull gap,
    the voyages and how far each ended from her line."""
    ships, voyages = [], []
    for k, (n, e, deg, kn, hull) in enumerate(tracks):
        a = math.radians(deg)
        route = [(n, e), (n + 12000 * math.cos(a), e + 12000 * math.sin(a))]
        s = sm.Ship.at_speed(hull, kn, x=n, y=e, psi=a)
        ships.append(NS(name=f"s{k}", hull=hull, ship=s))
        voyages.append(shiproute.Voyage(f"s{k}", hull, route, kn, colregs=colregs.settings(rules[k])))
    least, events = math.inf, []
    for i in range(int(seconds / dt)):
        for s, v in zip(ships, voyages):
            v.step(i * dt, s.ship, lambda s=s: [shiproute.seen(o) for o in ships if o is not s])
            s.ship.autopilot = v.pilot
            events += v.events
            v.events = []
        for s in ships:
            s.ship.step(dt)
        if i % 4 == 0:
            rings = [sp.placed(sp.outline(s.hull), *sm.to_carla(s.ship.x, s.ship.y, s.ship.psi)) for s in ships]
            least = min(least, sp.gap(*rings[:2]))
    return least, voyages, ships, events


F = sm.FEEDER


@pytest.mark.parametrize("name, tracks, alters", [
    ("head_on", [(0, 0, 90, 10, F), (0, 4000, 270, 10, F)], (True, True)),
    ("crossing", [(0, 0, 90, 10, F), (-2500, 2500, 0, 10, F)], (True, False)),
    ("overtaking", [(0, 0, 90, 14, F), (0, 1500, 90, 6, F)], (True, False)),
])
def test_ships_keep_clear_by_the_rules(name, tracks, alters):
    assert meet(tracks, (False, False))[0] == 0.0                     # without the rules they touch
    least, voyages, ships, events = meet(tracks, (True, True))
    assert least > 100.0
    for k, does in enumerate(alters):
        mine = [d for n, d in events if n == "ship_gives_way" and d.startswith(f"s{k} ")]
        assert bool(mine) == does
        if does and name != "overtaking":
            assert all("(+" in d for d in mine)                       # to starboard
        assert voyages[k].way.alter == 0.0                            # past and clear: back on the way to her last point
    assert any(n == "ship_resumes" for n, _ in events)
    assert len([1 for n, _ in events if n == "ship_gives_way"]) <= 4     # no hunting


def test_ships_on_opposite_courses_a_little_to_port_do_not_both_stand_on():
    least, _, _, events = meet([(0, 0, 90, 10, F), (150, 6000, 268, 10, F)], (True, True))
    assert {d.split()[0] for n, d in events if n == "ship_gives_way"} >= {"s0"} and least > 150
    assert all("(+" in d for n, d in events if n == "ship_gives_way")


def test_the_one_that_stands_on_acts_when_the_other_does_not():
    crossing = [(0, 0, 90, 10, F), (-2500, 2500, 0, 10, F)]
    least, _, _, events = meet(crossing, (False, True))
    acts = [d for n, d in events if n == "ship_gives_way"]
    assert acts and all(d.startswith("s1 ") and "(+" in d for d in acts)
    assert least > 0.0


def test_she_holds_the_course_she_altered_to():
    """Off her route the course back to it turns; the ship that gave way does not follow it round."""
    way = colregs.GiveWay(colregs.settings(True))
    other = NS(name="o", hull=F, x=0.0, y=2500.0, psi=W, vel=going(W, 5))
    me = NS(name="me", hull=F, x=0.0, y=0.0, psi=E, vel=going(E, 5))
    first = way.decide(me, E, [other])[0]
    for back in (2, 5, 9):
        assert way.decide(me, E - math.radians(back), [other])[0] == pytest.approx(first + back)
    assert [n for n, _ in way.events] == ["ship_meets", "ship_gives_way"]


def test_the_shore_limits_the_way_out():
    me = NS(name="me", hull=F, x=0.0, y=0.0, psi=E, vel=going(E, 5))
    other = NS(name="o", hull=F, x=0.0, y=2000.0, psi=W, vel=going(W, 5))
    free = colregs.GiveWay(colregs.settings(True)).decide(me, E, [other])
    assert free[0] >= 20 and free[1] == 1.0
    walls = colregs.GiveWay(colregs.settings(True)).decide(me, E, [other],
                                                           room=lambda course, share, s: float(abs(course - E) < 0.2))
    assert walls[0] == 0.0 and walls[1] < 1.0                         # no water beside her course: slower, on it
    assert colregs.GiveWay(colregs.settings(True)).decide(me, E, []) == (0.0, 1.0)


def test_with_no_water_at_any_speed_she_stops_and_says_so():
    me = NS(name="me", hull=F, x=0.0, y=0.0, psi=E, vel=going(E, 5))
    other = NS(name="o", hull=F, x=0.0, y=2000.0, psi=W, vel=going(W, 5))
    way = colregs.GiveWay(colregs.settings(True))
    assert way.decide(me, E, [other], room=lambda course, share, s: float(share == 0.0))[1] == 0.0
    assert [d for n, d in way.events if n == "ship_no_room"][0].startswith("me land at +")
    assert any("engine stopped" in d for n, d in way.events if n == "ship_gives_way")
    gone = NS(name="o", hull=F, x=0.0, y=-900.0, psi=W, vel=going(W, 5))
    me.vel = (0.0, 0.0)
    assert way.decide(me, E, [gone], room=lambda *a: 1.0, full=5.0) == (0.0, 1.0)    # past: under way again


@pytest.mark.parametrize("half", [130.0, 200.0, 900.0])
def test_giving_way_keeps_her_off_the_land(tmp_path, carla_mod, half):  # noqa: F811
    """A tanker meets the participant head on in a channel: without the look at the land she turned onto its bank."""
    channel = [{"level": 1.5, "rings": [[[-2900, -half], [2900, -half], [2900, half], [-2900, half]]]}]
    sw, p, _ = bridge(tmp_path, carla_mod, [{"id": "ai", "hull": "tanker", "speed_kn": 8, "colregs": True,
                                             "route": [north_east(0, 2000), north_east(0, -2000)]}], water=channel)
    log, least = [], 1e9
    for i in range(6000):
        sw.step(i * 0.1, 0.1)
        log += sw.events
        sw.events = []
        if i % 10 == 0:
            s = next(s for s in sw.ships if s.name == "ai")
            ring = sp.placed(sp.outline(s.hull), *sm.to_carla(s.ship.x, s.ship.y, s.ship.psi))
            assert not sw.shore.on_land(ring)
            least = min(least, sw.shore.distance(ring))
    assert least > (0.0 if half == 130.0 else 12.0) and any(n == "ship_gives_way" for n, *_ in log)
    assert any(n == "ship_no_room" for n, *_ in log) == (half < 900.0)
    assert not any(n == "ship_on_land" for n, *_ in log)
    sw.close()


def test_a_ship_starts_clear_of_the_land(tmp_path, carla_mod):  # noqa: F811
    spec = {"id": "ai", "hull": "feeder", "speed_kn": 6, "route": [north_east(-310, 900), north_east(200, 900)]}
    sw, p, _ = bridge(tmp_path, carla_mod, [spec])                          # the south bank is at -300 m
    sw.step(0.0, 0.1)
    s = next(s for s in sw.ships if s.name == "ai")
    assert -310 + 70 < s.ship.x < -310 + 100 and "ship_start_moved" in [n for n, *_ in sw.events]
    ring = sp.placed(sp.outline(s.hull), *sm.to_carla(s.ship.x, s.ship.y, s.ship.psi))
    assert not sw.shore.on_land(ring)
    sw.close()


def test_an_ai_ship_grounds_among_people_on_ships(tmp_path, carla_mod):  # noqa: F811
    sw, s, log = ai(tmp_path, carla_mod, {"route": [north_east(0, -1500), north_east(500, -1500)]}, seconds=100)
    assert [n for n, *_ in log].count("ship_aground") == 1 and s.ship.x < 300 - 60    # her route goes over the north bank
    sw.close()


def test_without_them_she_sails_on_and_the_log_says_so(tmp_path, carla_mod):  # noqa: F811
    sw, s, log = ai(tmp_path, carla_mod, {"route": [north_east(0, -1500), north_east(500, -1500)]})
    sw.on_board = False
    for i in range(1000):
        sw.step(i * 0.1, 0.1)
        log += sw.events
        sw.events = []
    assert [n for n, *_ in log].count("ship_on_land") == 1 and s.ship.x > 300
    sw.close()


def test_the_room_by_the_grid_is_the_distance(tmp_path):
    shore = sp.Shore([{"level": 0.0, "rings": [[[-300, -100], [300, -100], [300, 100], [-300, 100]],
                                                      [[0, -20], [40, -20], [40, 20], [0, 20]]]}], 0.0,
                            ((-250.0, -200.0), (250.0, 200.0)))
    room = shore.room(np.array([[-100.0, 0.0], [20.0, 0.0], [-200.0, 90.0], [-100.0, 150.0], [900.0, 0.0]]))
    assert room[0] == pytest.approx(97, abs=6) and room[1] < 0 and 0 < room[2] < 13 and room[3] < 0
    assert np.isinf(room[4])                                                # off the map: not known


# -- routes and triggers -------------------------------------------------------------------------------------------

def test_a_track_knows_how_far_she_is():
    t = shiproute.Track([(0, 0), (0, 1000), (1000, 1000), (1000, 0)])
    assert t.length == 3000
    for y in range(0, 1001, 20):
        t.at(30.0, y)
    assert t.m == pytest.approx(1000, abs=35)
    for x in range(30, 1001, 20):
        t.at(x, 1000.0)
    assert 1950 <= t.m <= 2000 and t.ahead() == [(1000, 1000), (1000, 0)][int(t.m >= 2000 - 1e-6):]
    assert t.nearest(1000, 500) == 2500


def ai(tmp_path, carla_mod, spec, ships=None, seconds=0, **part):  # noqa: F811
    """An AI ship on a straight route east, 200 m north of a participant who lies still."""
    spec = {"id": "ai", "hull": "feeder", "speed_kn": 8, "route": [north_east(200, -1500), north_east(200, 1500)],
            **spec}
    sw, p, sent = bridge(tmp_path, carla_mod, [spec], speed_kn=0.0, **part)
    sw.cfg.update(ships or {})
    log = []
    for i in range(int(seconds / 0.1)):
        sw.step(i * 0.1, 0.1)
        log += sw.events
        sw.events = []
    return sw, next(s for s in sw.ships if s.name == "ai"), log


def test_triggers_of_an_ai_ship(tmp_path, carla_mod):  # noqa: F811
    trg = [{"at_m": 300, "speed_kn": 4}, {"at": north_east(200, -800), "course_deg": 80}, {"at_s": 220, "resume": True}]
    sw, s, log = ai(tmp_path, carla_mod, {"triggers": trg}, seconds=215)
    fired = [d for n, _, d in log if n == "trigger"]
    assert len(fired) == 2 and "'speed_kn': 4" in fired[0] and "_m" not in fired[1]
    assert s.ship.n_cmd == pytest.approx(s.hull.revolutions_for(4 * sm.KNOT))
    assert math.degrees(s.ship.autopilot.heading) == pytest.approx(80)
    for i in range(2150, 2400):
        sw.step(i * 0.1, 0.1)
    assert s.voyage.course is None and s.ship.autopilot.waypoints
    assert math.degrees(s.ship.autopilot.heading) > 88


def test_a_cpa_trigger_and_a_stop(tmp_path, carla_mod):  # noqa: F811
    _, s, log = ai(tmp_path, carla_mod, {"triggers": [{"cpa_m": 250, "tcpa_s": 120, "ship": "helm", "stop": True}]},
                   seconds=300)
    fired = [d for n, _, d in log if n == "trigger"]
    assert len(fired) == 1 and s.ship.n_cmd == 0.0 and -500 < s.ship.y < 0 and s.ship.speed < 4.0


def test_without_the_keys_the_ai_ships_sail_as_before(tmp_path, carla_mod):  # noqa: F811
    _, s, log = ai(tmp_path, carla_mod, {}, seconds=30)
    assert s.voyage is None and s.ship.autopilot.waypoints and [n for n, _, _ in log] == \
        ["ship_spawn", "ship_autopilot", "ship_spawn"]                  # the participant's bot holds her heading


def test_an_ai_ship_gives_way_to_the_participant(tmp_path, carla_mod):  # noqa: F811
    lane = [north_east(0, 2500), north_east(0, -2500)]
    for rules in (False, True):
        sw, p, _ = bridge(tmp_path, carla_mod, [{"id": "ai", "hull": "barge", "speed_kn": 8, "route": lane,
                                                 "colregs": rules and {"cpa_m": 160}}])
        names = []
        for i in range(6000):
            sw.step(i * 0.1, 0.1)
            names += [n for n, _, _ in sw.events]
            sw.events = []
        assert (p.ship.nearest_gap["ai"][0] == 0.0) != rules
        assert ("ship_gives_way" in names) == rules and "ship_aground" not in names


# -- the participant's automation ------------------------------------------------------------------------------------

LINE = [north_east(0, 0), north_east(0, 1500), north_east(100, 2500)]
NONE = types.SimpleNamespace(input="keyboard", response=None)


def study(tmp_path, carla_mod, automation, fleet=(), **part):  # noqa: F811
    auto = {"route": LINE, **automation}
    sw, p, _ = bridge(tmp_path, carla_mod, fleet, automation=auto, **part)
    sent = []
    p.light, p.agent, p.input = None, None, None
    tools = HostStudy({"name": "demo"}, {"duration_s": 900}, [p], tmp_path, log=lambda *a: None,
                      control=NS(send=lambda role, m: sent.append(m), connected=lambda: set(), broadcast=lambda m: None),
                      dashboard=FakeDashboard())
    tools.add_ship(p, sw)
    log = StudyLogger()
    tools.bind(log, queue=lambda c: None)

    def run(t0, t1, messages=()):
        for i in range(round(t0 * 10), round(t1 * 10)):
            tools.step(i * 0.1, 0.1, frame=i)
            sw.step(i * 0.1, 0.1)
            for m in messages if i == round(t0 * 10) else ():
                m = {**m, "role": "helm"}
                assert sw.on_message(m) or tools.on_message(m, i * 0.1, i)
    return NS(sw=sw, p=p, s=p.ship, tools=tools, tor=tools.tor["helm"], log=log, run=run, sent=sent)


def table(tmp_path):
    with open(tmp_path / "takeover.csv") as f:
        return list(csv.DictReader(f))


def test_a_station_takes_the_helm_and_hands_it_back(tmp_path, carla_mod):  # noqa: F811
    x = study(tmp_path, carla_mod, {"speed_kn": 8, "takeover": {"at_s": 20, "budget_s": 15}}, station=True,
              input="keyboard")
    assert (x.s.ship.x, x.s.ship.y) == pytest.approx((0, 0), abs=0.5) and math.degrees(x.s.ship.psi) == pytest.approx(90, abs=.1)
    hard = {"type": "ship_input", "rudder": 35.0, "telegraph": -4, "autopilot": False, "look": 30.0, "e": ["view"]}
    x.run(0, 10, [hard])
    assert x.s.automated and abs(math.degrees(x.s.ship.rudder_cmd)) < 5 and x.s.ship.n_cmd > 0       # not taken ...
    assert x.s.view == "bridge_wing" and x.s.look != 0                                               # but the view is
    x.run(10, 21)
    assert x.tor.state == takeover.REQUESTED and x.sent[-1]["state"] == "requested"
    # the station's side: the wheel follows the automation, a key takes over, its orders then count
    st = StationStudy({"automation": x.tools.welcome(x.p)["automation"]}, NONE, x.sent.append)
    st.tor.state = takeover.REQUESTED
    keys = si.HelmKeys()
    st.input = NS(follow=keys.follow)
    none = lambda key: False  # noqa: E731
    from test_shippilot import K
    st.follow(3.0, 2)
    assert st.drive(keys.keys(none, [], K, 0.0), [], now=100.0) is False
    st.follow(3.0, 2)
    helm = keys.keys(none, ["d"], K, 0.1)
    assert helm.rudder_deg == 8.0 and st.drive(helm, [], now=104.5) is True
    taken = x.sent[-1]
    assert taken == {"type": "takeover", "how": "rudder", "reaction_s": 4.5}
    st.follow(0.0, 0)
    assert helm.rudder_deg == 8.0                                       # hers now
    x.run(21, 40, [taken, helm.message()])
    assert x.tor.state == takeover.MANUAL and not x.s.automated and x.s.pilot is None
    assert math.degrees(x.s.ship.delta) == pytest.approx(8.0, abs=0.1) and x.s.ship.n_cmd > 0        # engine as it was
    turned = x.s.ship.psi
    assert math.degrees(turned) > 90.5
    x.run(40, 300, [{"type": "engage"}])
    assert x.tor.state == takeover.AUTOMATED and x.s.pilot.waypoints
    assert abs(math.degrees(x.s.ship.psi) - 90) < 12
    assert [r["event"] for r in table(tmp_path)] == ["request", "takeover", "engaged"]
    assert table(tmp_path)[1]["detail"] == "rudder; reaction 4.500 s"
    assert float(table(tmp_path)[0]["speed_kmh"]) == pytest.approx(8 * 1.852, abs=1.0)
    assert x.tools.status()["participants"][0]["speed_kmh"] > 5


@pytest.mark.parametrize("helm, how", [(dict(telegraph=1), "telegraph"), (dict(autopilot=True), "autopilot"),
                                       (dict(rudder_deg=-3.5, base_deg=-1.0), "rudder"), (dict(rudder_deg=1.0), None)])
def test_what_counts_as_taking_the_helm(helm, how):
    assert takeover.detect(si.Helm(**helm), takeover.spec({"route": LINE}, "ship")) == how


@pytest.mark.parametrize("way, note", [("brake", "BrakeToStop"), ("stop", "StopEngine"), ("keep", "KeepDriving")])
def test_nobody_takes_over(tmp_path, carla_mod, way, note):  # noqa: F811
    x = study(tmp_path, carla_mod, {"speed_kn": 8, "takeover": {"at_s": 5, "budget_s": 10, "no_reaction": way}},
              station=True, input="keyboard")
    x.run(0, 330)
    rows = table(tmp_path)
    assert [r["event"] for r in rows] == ["request", "no reaction"] and rows[1]["detail"] == note
    v = x.s.ship.u / sm.KNOT
    if way == "keep":
        assert x.tor.state == takeover.AUTOMATED and v > 7
    elif way == "brake":
        assert abs(v) < 0.5 and x.s.ship.n_cmd == 0.0 and x.s.telegraph == 0
        x.run(330, 332, [{"type": "takeover", "how": "telegraph", "reaction_s": 325.0},
                         {"type": "ship_input", "telegraph": 2}])        # still possible
        assert x.tor.state == takeover.MANUAL and x.s.ship.n_cmd > 0
    else:
        assert 1 < v < 7 and x.s.ship.n_cmd == 0.0


def test_a_bot_takes_over_on_a_cpa_trigger_and_sails_on(tmp_path, carla_mod):  # noqa: F811
    lane = [north_east(150, 2500), north_east(150, -2500)]
    x = study(tmp_path, carla_mod, {"triggers": [{"cpa_m": 200, "tcpa_s": 200, "takeover": True}],
                                    "takeover": {"bot_reaction_s": 6}},
              [{"id": "ai", "hull": "barge", "speed_kn": 8, "route": lane}])
    x.run(0, 200)
    rec = x.tor.records
    assert len(rec) == 1 and rec[0]["source"] == "trigger" and rec[0]["how"] == "bot"
    assert rec[0]["reaction_s"] == pytest.approx(6.0, abs=0.15) and 80 < rec[0]["t_request"] < 130
    assert x.tor.state == takeover.MANUAL and x.s.pilot is not None and x.s.pilot.waypoints
    summary = {}
    x.tools.close(summary)
    assert summary["takeovers"] == rec


def test_the_dashboard_asks_and_the_route_ends(tmp_path, carla_mod):  # noqa: F811
    x = study(tmp_path, carla_mod, {"speed_kn": 10, "takeover": {"no_reaction": "keep", "budget_s": 5}}, station=True,
              input="keyboard")
    x.tools.dash.queue.append({"cmd": "takeover", "role": "helm"})
    x.run(0, 600)
    assert x.tor.records[0]["source"] == "dashboard"
    assert "ship_arrived" in [r[2] for r in x.log.rows] and x.s.ship.n_cmd == 0.0
    assert x.tools.status()["participants"][0]["automation"] == "automated"


def test_config_checks():
    def problems(automation=None, fleet=(), ships=None):
        tc = {"duration_s": 300, "participants": [{"role": "helm", "kind": "ship", "hull": "feeder", **(
            {"automation": automation} if automation else {"spawn": {"lat": 51.97, "lon": 4.12}})}],
            "ships": {"fleet": list(fleet), **(ships or {})}, "map": {}, "agents": []}
        errors = []
        if automation:
            a = automation
            sp.check_automation(a, takeover.spec(a, "ship")["takeover"], "a", lambda w, m: errors.append(f"{w}: {m}"),
                                lambda *x: None)
        from coupledcarla import ships as fleet_mod
        fleet_mod.check_config(tc, "t", lambda w, m: errors.append(f"{w}: {m}"), lambda *x: None, lambda *x: None)
        return errors
    ok = {"route": LINE, "triggers": [{"at_m": 5, "takeover": True}], "colregs": {"cpa_m": 200}}
    assert problems(ok) == []
    bad = problems({"route": LINE, "speed_kn": 0, "colregs": {"cpa": 3}, "triggers": [{"at_m": 3}, {"speed_kn": 3}, 7],
                    "takeover": {"stop_order": "half ahead", "rudder_threshold_deg": 9}})
    assert len(bad) == 7
    route = {"id": "a", "hull": "barge", "route": LINE}
    assert problems(fleet=[{**route, "triggers": [{"at_s": 3, "speed_kn": 4}], "colregs": True}]) == []
    assert any("take" in m for m in problems(fleet=[{**route, "triggers": [{"at_s": 3, "takeover": True}]}]))
    track = {"id": "t", "hull": "barge", "track": [[0, *LINE[0]], [9, *LINE[1]]], "colregs": True}
    assert any("replayed" in m for m in problems(fleet=[track]))
    assert any("colregs" in m for m in problems(ships={"colregs": "yes"}))


# -- the analysis of a trial -----------------------------------------------------------------------------------------

HEAD = ["timestamp", "frame", "kind", "role", "actor_id", "type_id", "pos_x", "pos_y", "pos_z", "rot_yaw", "vel_x",
        "vel_y", "lat", "lon", "speed_kmh", "next_tl_state", "next_tl_dist", "ehmi"]


def sailed(folder, carla_mod, seconds=520):  # noqa: F811
    """A trial folder as the host writes it: the participant's bot alters to starboard for an oncoming barge."""
    import yaml
    folder.mkdir()
    fleet = [{"id": "barge1", "hull": "barge", "speed_kn": 6, "route": [north_east(10, 2600), north_east(10, -2600)]},
             {"id": "far", "hull": "barge", "speed_kn": 6, "route": [north_east(9000, 0), north_east(9000, 900)]}]
    sw, p, _ = bridge(folder, carla_mod, fleet, bot={"rudder": [[60, 10], [100, 0]], "engine": [[80, "dead slow ahead"]]})
    frames, events = [HEAD], [["timestamp", "frame", "event", "actor_id", "detail"]]
    logger = NS(event=lambda t, f, n, a, d: events.append([f"{t:.3f}", f, n, a, d]), drone_rows=lambda t, f, recs: [
        frames.append([f"{t + 50:.3f}", f, kind, role, aid, tid, tf.location.x, tf.location.y, tf.location.z,
                       tf.rotation.yaw, v.x, v.y, 0, 0, 3.6 * math.hypot(v.x, v.y), "", "", ""])
        for role, kind, tid, aid, tf, v, _ in recs])
    for i in range(seconds * 5):
        sw.step(i * 0.2, 0.2)
        sw.log_frame(logger, i * 0.2, i)
    sw.close()
    for name, rows in (("frames.csv", frames), ("events.csv", events)):
        with open(folder / name, "w", newline="") as f:
            csv.writer(f, delimiter=";").writerows(rows)
    (folder / "config.yaml").write_text(yaml.safe_dump({"participants": [p.cfg], "ships": {"fleet": fleet},
                                                        "study": {"participant": 3, "condition": "rules"}}))
    return p.ship


def test_the_analysis_measures_the_encounter(tmp_path, carla_mod, capsys):  # noqa: F811
    from coupledcarla import analysis, shipanalysis
    exp = tmp_path / "exp"
    exp.mkdir()
    ship = sailed(exp / "x_trial0", carla_mod)
    sailed(exp / "x_trial1", carla_mod)
    analysis.main([str(exp)])
    said = capsys.readouterr().out
    assert "helm / barge1: head on (gives way), least gap" in said and "first action rudder at 6" in said
    with open(exp / "x_trial0" / "analysis" / "ship_encounters.csv") as f:
        rows = list(csv.DictReader(f, delimiter=";"))
    assert [r["ship"] for r in rows] == ["barge1"]                    # the far one never came near
    r = rows[0]
    assert float(r["min_gap_m"]) == pytest.approx(ship.nearest_gap["barge1"][0], abs=0.5)
    assert float(r["t_min_gap"]) == pytest.approx(ship.nearest_gap["barge1"][1], abs=0.5)
    assert float(r["t_action"]) == pytest.approx(60, abs=0.5) and float(r["tcpa_action_s"]) > 200
    assert float(r["course_change_deg"]) > 5 and float(r["speed_change_kn"]) < -0.5 and r["contact"] == "0"
    with open(exp / "study_ship_voyages.csv") as f:
        v = list(csv.DictReader(f, delimiter=";"))
    assert len(v) == 2 and v[0]["participant"] == "3" and v[0]["telegraph_orders"] == "1"
    assert int(v[0]["groundings"]) == ship.counts["aground"] > 0       # her turn ends on the bank
    assert float(v[0]["sailed_m"]) == pytest.approx(ship.sailed_m, abs=5) and v[0]["max_rudder_order_deg"] == "10.0"
    assert shipanalysis.analyse(exp / "x_trial0", {}, [], {}, tmp_path) == ([], [])


def test_the_viewer_gets_the_ships_outlines(tmp_path, carla_mod):  # noqa: F811
    pytest.importorskip("sumolib")
    from coupledcarla import export_trial
    sailed(tmp_path / "x_trial0", carla_mod, seconds=5)
    data = export_trial.trial_layers(tmp_path / "x_trial0")
    export_trial.ship_outlines(data, {"participants": [{"role": "helm", "kind": "ship", "hull": "feeder"}]})
    mine = next(t for t in data["tracks"].values() if t["kind"] == "ship")
    assert max(q[0] for q in mine["o"]) == 70.0 and mine["h"] == pytest.approx(sm.FEEDER.freeboard, abs=0.1)


def test_pet_is_the_time_between_two_hulls_on_the_same_water():
    from coupledcarla import analysis, shipanalysis

    def track(name, x0, y0, vx, vy):
        yaw = math.degrees(math.atan2(vy, vx))
        rows = [[0.5 * i, i, x0 + vx * 0.5 * i, y0 + vy * 0.5 * i, yaw, vx, vy, 0, 0] for i in range(800)]
        return analysis.Track(1, "ship", name, "ship.feeder", rows)
    ring = sp.outline(F)
    a, b = track("a", -1000, 0, 5, 0), track("b", 0, -1300, 0, 5)          # b's middle crosses 60 s after a's
    v, first = shipanalysis.pet(a, ring, b, ring)
    assert first == "a" and v == pytest.approx((1300 - 70 - 11.25) / 5 - (1000 + 70) / 5, abs=2.0)
    assert shipanalysis.pet(a, ring, track("c", -1000, 500, 5, 0), ring) == (None, "")
