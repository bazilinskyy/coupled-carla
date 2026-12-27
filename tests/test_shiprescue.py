"""Rescue craft (shiprescue.py) in the participant's world of tests/test_shippilot.py: the way over the water, a mission
to a ship that ran aground, ships that make way, the blue light, siren and radar mark; nothing of it unless asked."""
import csv
import math
from types import SimpleNamespace as NS

import numpy as np
import pytest
from test_shippilot import CHANNEL, bridge, rows, sail
from test_ships import FakeLogger, carla_mod, north_east  # noqa: F401

from coupledcarla import shiplights, shiprescue, ships
from coupledcarla import shipmodel as sm
from coupledcarla import soundscape as ss


def ll(n, e):
    return list(north_east(n, e))


def craft(route=((-250.0, -1500.0), (-250.0, -1400.0)), hull="lifeboat", **mission):
    return {"id": "lifeboat", "hull": hull, "route": [ll(*p) for p in route], "mission": mission}


def events(lg, *names):
    return [(round(t, 1), n, d) for t, n, d in lg.events if n in names]


# -- the hulls -------------------------------------------------------------------------------------------------------

@pytest.mark.parametrize("name", ["lifeboat", "police_boat", "fire_boat"])
def test_the_hulls_turn_check_and_stop_quickly(name):
    h = sm.preset(name)
    assert h.cb * h.beam / h.lpp < sm.CBBL_MAX and h.lpp ** 3 / h.volume > 60       # inside the estimate's formulas
    c, z = sm.turning_circle(h), sm.zigzag(h, 20)
    assert c["advance"] < 4.5 and c["tactical_diameter"] < 5.0                      # IMO MSC.137(76)
    assert z["osa1"] < 50 and sm.crash_stop(h, dt=0.1)["track_reach"] < 15
    s = sm.Ship.at_speed(h)
    s.autopilot = sm.Autopilot(heading=1.0)
    for _ in range(600):
        s.step(0.05)
    assert abs(s.psi - 1.0) < 0.01


# -- the way ---------------------------------------------------------------------------------------------------------

def test_the_way_goes_round_the_land():
    def water(p):                             # a wall across at north 0 with a gap at east 300 to 360
        p = np.asarray(p, float)
        gap = np.minimum(p[:, 1] - 300.0, 360.0 - p[:, 1])
        off = np.abs(p[:, 0]) - 10.0
        return np.maximum(np.where(off > 0, off, -1.0), np.where(gap > 0, gap, -1.0))
    way = shiprescue.water_way(water, (-300.0, 0.0), (300.0, 0.0), 10.0)
    assert way[-1] == (300.0, 0.0) and 2 <= len(way) <= 8
    pts = np.vstack([np.linspace(a, b, 50) for a, b in zip([(-300.0, 0.0), *way], way)])
    assert water(pts).min() > 5.0
    assert shiprescue.water_way(water, (-300.0, 0.0), (-300.0, 500.0), 10.0) == [(-300.0, 500.0)]       # straight

    def closed(p):
        return np.where((np.abs(p[:, 0]) < 10) | (np.abs(p[:, 1]) > 500), -1.0, 50.0)
    assert shiprescue.water_way(closed, (-300.0, 0.0), (300.0, 0.0), 10.0) is None


def test_beside_the_ship_where_there_is_water():
    h, o = sm.preset("lifeboat"), NS(x=0.0, y=0.0, psi=0.0, hull=sm.preset("feeder"))
    off = (o.hull.beam + h.beam) / 2 + 6.0
    n, e, psi = shiprescue.berth_beside(h, o, 6.0, (0.0, -500.0))
    assert (n, e, psi) == (0.0, -off, 0.0)                             # the nearer side
    west_shore = lambda p: p[:, 1] + 20.0  # noqa: E731
    assert shiprescue.berth_beside(h, o, 6.0, (0.0, -500.0), west_shore)[1] == off
    assert shiprescue.berth_beside(h, o, 6.0, (0.0, -500.0), lambda p: np.zeros(len(p))) is None


# -- a mission -------------------------------------------------------------------------------------------------------

def test_a_lifeboat_comes_to_a_ship_aground(carla_mod, tmp_path):  # noqa: F811
    sw, p, _ = bridge(tmp_path, carla_mod, [craft(to_ship="helm", when="aground", delay_s=10)], speed_kn=8.0,
                      spawn=dict(zip(("lat", "lon"), north_east(200.0, 0.0)), heading=60.0),
                      env={"wind_mps": 8.0, "wind_from_deg": 200.0, "current_mps": 0.3, "current_to_deg": 90.0},
                      bot={"engine": [[60, "stop"]]})
    boat = sw.ships[-1]
    lg = sail(sw, 0, 20)
    assert (boat.ship.x, boat.ship.y) == pytest.approx((-250.0, -1500.0), abs=0.5) and not shiprescue.blue(boat)
    assert sw.hud_message(p.ship)["lights"] is None
    sail(sw, 20, 60, lg)                                               # she grounds and is called
    aground = events(lg, "ship_aground")[0]
    assert aground[2].startswith("helm")
    called, left = events(lg, "rescue_called", "rescue_under_way")
    assert called[0] == pytest.approx(aground[0], abs=0.2) and left[0] == pytest.approx(called[0] + 10, abs=0.2)
    assert shiprescue.siren(boat) and boat.ship.speed_over_ground / sm.KNOT > 15
    msg = sw.hud_message(p.ship)
    lights = {o["id"]: [r[0] for r in o["lights"]] for o in msg["lights"]["ships"]}
    assert lights == {"helm": [], "lifeboat": ["blue"]}                # by day: only her blue light
    assert [s.get("siren") for s in msg["sources"]] == [True] and msg["radar"]["ships"][0]["rescue"] is True
    sail(sw, 60, 300, lg)
    assert not events(lg, "ship_contact") and not [e for e in events(lg, "ship_aground") if "lifeboat" in e[2]]
    there = events(lg, "rescue_on_station")[0]
    assert 80 < there[0] - left[0] < 200                               # 1.6 km
    ring = sw._ring_ne(boat)
    from coupledcarla import shippilot
    gap = shippilot.gap(ring, sw._ring_ne(p.ship))
    assert 4.0 < gap < 9.0 and shiprescue.blue(boat) and not shiprescue.siren(boat)      # 6 m wanted, still there
    sw.close()
    out = shiprescue.analyse(tmp_path, [(t, 0, n, "", d) for t, n, d in lg.events], tmp_path)
    r = next(csv.DictReader(open(tmp_path / "rescues.csv"), delimiter=";"))
    assert len(out) == 1 and r["craft"] == "lifeboat" and r["to"] == "helm" and float(r["max_speed_kn"]) > 18
    assert 1500 < float(r["sailed_m"]) < 2100


def test_she_keeps_up_with_a_moving_ship_and_goes_home(carla_mod, tmp_path):  # noqa: F811
    sw, p, _ = bridge(tmp_path, carla_mod, [
        craft(((-200.0, -900.0), (-200.0, -800.0)), "police_boat", to_ship="helm", start_s=5, delay_s=0, stay_s=30,
              beside_m=10)], speed_kn=6.0,
                      bot={"path": [ll(0.0, 2500.0)]})
    boat, gaps = sw.ships[-1], []
    lg = FakeLogger()
    from coupledcarla import shippilot
    for k in range(9000):
        sw.step(0.1 * k, 0.1)
        sw.log_frame(lg, 0.1 * k, k)
        if boat.voyage.phase == "on station":
            gaps.append(shippilot.gap(sw._ring_ne(boat), sw._ring_ne(p.ship)))
    names = [n for _, n, _ in lg.events if n.startswith("rescue")]
    assert names == ["rescue_called", "rescue_under_way", "rescue_slows", "rescue_on_station", "rescue_leaves",
                     "rescue_home"]
    assert len(gaps) == pytest.approx(300, abs=2) and 7.0 < min(gaps) and max(gaps) < 14.0
    assert not events(lg, "ship_contact") and (boat.ship.x, boat.ship.y) == pytest.approx((-200.0, -900.0), abs=3.5)
    sw.close()


def test_a_rubber_boat_rescues_and_tells_her_way(carla_mod, tmp_path):  # noqa: F811
    from coupledcarla import shipintent
    sw, p, _ = bridge(tmp_path, carla_mod, [], speed_kn=0.5, bot={"path": [ll(0.0, 2500.0)]})
    sw.intent = shipintent.settings("share")
    sw._add(craft(((-200.0, -900.0), (-200.0, -800.0)), "rib", to_ship="helm", start_s=5, delay_s=0))
    boat = sw.ships[-1]
    lg = sail(sw, 0, 4)
    assert boat.voyage.phase == "ready" and sw.told(boat) == (None, False)            # she lies at her berth
    sail(sw, 4, 15, lg)
    track, _ = sw.told(boat)
    assert boat.voyage.phase == "going" and math.dist(track[0], track[-1]) > 500.0
    sail(sw, 15, 300, lg)
    assert boat.voyage.phase == "on station" and sw.told(boat) == (None, False)
    assert not events(lg, "ship_contact", "ship_aground")
    sw.close()


def test_to_a_place_past_the_island(carla_mod, tmp_path):  # noqa: F811
    boat = craft(((-150.0, 300.0), (-150.0, 400.0)), "fire_boat", to=ll(-150.0, 850.0), delay_s=0, light=True)
    sw, _, _ = bridge(tmp_path, carla_mod, [boat], speed_kn=0.0,
                      spawn=dict(zip(("lat", "lon"), north_east(250.0, -2500.0)), heading=90.0))
    # the island: north -200 to -100, east 500 to 600
    lg = sail(sw, 0, 240)
    s = sw.ships[-1]
    assert events(lg, "rescue_on_station") and not events(lg, "ship_aground", "rescue_no_way")
    assert math.dist((s.ship.x, s.ship.y), (-150.0, 850.0)) < 4.0
    sw.close()


# -- the others ------------------------------------------------------------------------------------------------------

TANKER = {"id": "inbound", "hull": "feeder", "speed_kn": 8, "route": [ll(50.0, 1500.0), ll(50.0, -2500.0)]}


def fleet_run(tmp_path, carla_mod, **ship):  # noqa: F811
    boat = craft(((0.0, -1200.0), (0.0, -1100.0)), to=ll(0.0, 2500.0), delay_s=0, start_s=20)
    sw, _, _ = bridge(tmp_path, carla_mod, [{**TANKER, **ship}, boat], speed_kn=0.0,
                      spawn=dict(zip(("lat", "lon"), north_east(-250.0, -2700.0)), heading=90.0))
    lg = sail(sw, 0, 460)
    sw.close()
    return lg, [r for r in rows(tmp_path / "ships.csv") if r["ship"] == "inbound"]


def test_a_ship_makes_way_only_when_asked(carla_mod, tmp_path):  # noqa: F811
    lg, plain = fleet_run(tmp_path, carla_mod)
    assert not events(lg, "ship_makes_way") and {r["pos_y"] for r in plain} == {plain[0]["pos_y"]}
    lg, r = fleet_run(tmp_path, carla_mod, make_way=True)
    names = [e[1] for e in events(lg, "ship_makes_way", "ship_way_made")]
    assert names == ["ship_makes_way", "ship_way_made"]
    aside = [float(plain[0]["pos_y"]) - float(q["pos_y"]) for q in r]          # she heads west: starboard is north
    assert 25.0 < max(aside) < 75.0 and min(aside) > -8.0
    kn = [float(q["speed_kn"]) for q in r]                                     # a heavy ship: slowly
    assert min(kn) < min(float(q["speed_kn"]) for q in plain) - 0.4 and kn[-1] > min(kn) + 0.1, (min(kn), kn[-1])
    assert abs(aside[-1]) < 0.35 * max(aside)                                  # on her way back to her route


def test_the_shares_and_water_of_making_way():
    v = NS(name="a", hull=sm.preset("barge"), track=None)
    from coupledcarla.shiproute import Track
    v.track = Track([(0.0, 0.0), (0.0, 3000.0)])                       # east; starboard is south
    room = lambda least: lambda hull, poses: np.array([least + n for n, _, _ in poses])  # noqa: E731
    assert shiprescue.MakeWay(True)._aside(v) == pytest.approx(2 * v.hull.beam)
    assert shiprescue.MakeWay(True, room(100.0))._aside(v) == pytest.approx(2 * v.hull.beam)
    assert shiprescue.MakeWay({"aside_m": 40}, room(38.0))._aside(v) == 20.0         # half of it: 15 m of water left
    assert shiprescue.MakeWay({"aside_m": 40}, room(16.0))._aside(v) == 0.0


# -- light, siren, radar ---------------------------------------------------------------------------------------------

def test_the_blue_light_flashes_and_the_others_are_as_before():
    row = shiplights.blue(17.0, 1.5, 3.0, 5.0, True)
    assert [shiplights.flashes("blue", t) for t in (0.1, 0.3, 0.6)] == [True, False, True]
    assert all(shiplights.flashes("masthead", t) for t in (0.1, 0.3))
    assert "blue" not in [r[0] for r in shiplights.fit(17.0, 5.6, 1.5, 3.0, 5.0)]
    ship = {"id": "b", "x": 0.0, "y": 0.0, "z": 0.0, "yaw": 0.0, "l": 17.0, "b": 5.6, "fb": 1.5, "lights": [row]}
    for a in range(0, 360, 45):                                        # all round
        eye = (1000 * math.cos(math.radians(a)), 1000 * math.sin(math.radians(a)), 10.0)
        assert [r[6] for r in shiplights.seen([ship], eye)] == ["blue"]


def test_the_siren_of_a_craft_is_heard_on_the_bridge():
    sc = ss.Soundscape({"enabled": True, "environment": False}, log=lambda s: None)
    row = {"id": 3, "x": 400.0, "y": 0.0, "z": 0.0, "yaw": 180.0, "vx": -10.0, "vy": 0.0, "l": 17.0, "b": 5.6,
           "fb": 1.5, "rpm": 900.0, "share": 1.0, "stw": 10.0}
    for t, siren in ((0.0, False), (0.1, True), (0.2, False)):
        sc.ships = [{**row, **({"siren": True} if siren else {})}]
        sc.update(t, (0.0, 0.0, 12.0, 0.0), [])
        v = sc.mixer.get(("ship", 3, "siren"))
        assert (v is not None) == siren
        if siren:
            assert v.rate > 1.02 and 55 < sc.info[("ship", 3, "siren")]["siren_db"] < 70


def test_the_radar_rings_her():
    pytest.importorskip("pygame")
    import pygame

    from coupledcarla import shipdisplay
    ship = {"id": "lifeboat", "x": 500.0, "y": 0.0, "yaw": 0.0, "vx": 5.0, "vy": 0.0, "l": 17.0, "b": 5.6, "cpa": 900.0,
            "tcpa": -1.0}
    seen = []
    for more in ({}, {"rescue": True}):
        r = shipdisplay.Radar({"range_m": 1000, "rect": [0, 0, 0.4]}, (1000, 600))
        r.on_message({"type": "ship_hud", "radar": {"own": [0, 0, 0, 0, 0, 100, 20], "ships": [{**ship, **more}]}})
        surf = pygame.Surface((1000, 600))
        r.draw(surf)
        px = pygame.surfarray.array3d(surf).reshape(-1, 3)
        seen.append(int((np.abs(px.astype(int) - shipdisplay.RESCUE).max(axis=1) < 12).sum()))
    assert seen[0] == 0 and seen[1] > 30


# -- the settings ----------------------------------------------------------------------------------------------------

def test_the_settings_are_checked():
    def problems(entry, **cfg):
        out = []
        tc = {"ships": {"fleet": [TANKER, entry], **cfg}, "participants": [{"role": "helm", "kind": "ship"}]}
        ships.check_config(tc, "t", lambda w, m: out.append(f"{w}: {m}"), lambda w, m: None, lambda *a: None)
        return " | ".join(out)
    assert problems(craft(to_ship="helm", when="trouble")) == "" == problems(craft(to=ll(0, 0)), make_way={"slow": 0.5})
    for mission, part in (({}, "to ([lat, lon]) or to_ship"), ({"to_ship": "ghost"}, "'ghost' is no other ship"),
                          ({"to": [1, 2], "when": "aground"}, "aground needs to_ship"),
                          ({"to_ship": "helm", "when": "bored"}, "'bored' is not"),
                          ({"to_ship": "helm", "speed": 3}, "unknown key 'speed'"),
                          ({"to_ship": "helm", "slow_mps2": 0}, "must be above 0"),
                          ({"to_ship": "helm", "colregs": {"cpa": 3}}, "colregs")):
        assert part in problems(craft(**mission)), mission
    assert "goes without triggers" in problems({**craft(to_ship="helm"), "triggers": [{"at_s": 1, "stop": True}]})
    assert "an engine" in problems(craft(to_ship="helm", hull="yacht"))
    both = {**craft(to_ship="helm"), "timetable": {"berths": [], "interval_s": 600}}
    assert "goes without a timetable" in problems(both)
    assert "unknown key 'far'" in problems(craft(to_ship="helm"), make_way={"far": 1})
    assert "at most 1" in problems(craft(to_ship="helm"), make_way={"slow": 2})


def test_the_example_calls_the_lifeboat_when_she_grounds():
    from coupledcarla import config
    cfg = config.load(config.Path(__file__).parent.parent / "experiments" / "hoek_van_holland_rescue.yaml")
    first, second = (config.trial_config(cfg, t) for t in cfg["trials"])
    assert [s["mission"]["when"] for s in first["ships"]["fleet"] if s.get("mission")] == ["aground"]
    assert first["ships"]["make_way"] is True and len(second["ships"]["fleet"]) == 3
    assert CHANNEL and config.DEFAULTS["ships"]["make_way"] is False
