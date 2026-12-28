"""Small craft (smallcraft.py): the first-order model, the yacht's tacking, who gives way, lights, noise, the logs in a
trial against the fake CARLA world of test_ships.py, and the config checks. No CARLA, no network."""
import copy
import csv
import math
import sys
from pathlib import Path
from types import SimpleNamespace as NS

import pytest
from test_shippilot import bridge
from test_ships import FakeLogger, carla_mod, make, north_east  # noqa: F401

from coupledcarla import colregs, ships, shiproute, soundscape, validate
from coupledcarla import shipmodel as sm
from coupledcarla import smallcraft as sc

E, N, W, S = (math.radians(d) for d in (90, 0, 270, 180))
TAXI, RIB, YACHT, ROW, WORK = (sc.CRAFT[k] for k in ("water_taxi", "rib", "yacht", "rowing_boat", "workboat"))
WIND = sm.Environment(wind_mps=8.0, wind_from_deg=0.0)          # from the north


def sail(ship, seconds, dt=0.1, each=None):
    for _ in range(int(round(seconds / dt))):
        ship.step(dt)
        if each:
            each(ship)
    return ship


# -- the model -------------------------------------------------------------------------------------------------------

@pytest.mark.parametrize("hull", [TAXI, RIB, WORK, ROW])
def test_she_reaches_the_ordered_speed_and_no_more_than_she_can(hull):
    s = sc.CraftShip.at_speed(hull, 0.0)
    s.order_speed(hull.service_speed_kn)
    assert sail(s, 60).speed / sm.KNOT == pytest.approx(hull.service_speed_kn, rel=0.01)
    s.order_speed(99.0)
    assert sail(s, 60).speed / sm.KNOT == pytest.approx(hull.top_kn, rel=0.01)
    if not hull.planing:
        assert hull.top_kn == pytest.approx(2.43 * math.sqrt(hull.lpp))
    s.order_speed(0.0)
    assert sail(s, 60).speed < 0.05


def test_only_the_planing_boats_plane():
    assert sail(sc.CraftShip.at_speed(RIB), 5).planing
    assert not sail(sc.CraftShip.at_speed(RIB, 5.0), 5).planing
    assert not sail(sc.CraftShip.at_speed(WORK), 5).planing


@pytest.mark.parametrize("hull", [TAXI, RIB, WORK, ROW])
def test_the_tightest_turn_is_a_radius_or_a_sideways_acceleration(hull):
    s = sc.CraftShip.at_speed(hull)
    s.rudder_cmd = math.radians(35)
    sail(s, 20)
    radius = s.u / s.r
    assert radius == pytest.approx(hull.turn_radius(s.u), rel=0.03) or math.degrees(s.r) == pytest.approx(
        hull.spin_dps, rel=0.03)
    assert s.u * s.r <= hull.lateral_g * 9.81 * 1.03


def test_the_step_length_hardly_matters():
    """The host steps 0.02 s, looking ahead 2 s (shiproute.foresee), the way before the trial 1 s."""
    ends = []
    for dt in (0.02, 0.1, 1.0, 2.0):
        s = sc.CraftShip.at_speed(TAXI, 20.0)
        s.autopilot = sm.Autopilot(waypoints=[(300.0, 0.0), (300.0, 400.0), (0.0, 400.0)], reach_m=shiproute.reach(TAXI))
        sail(s, 60, dt)
        ends.append((s.x, s.y))
    assert all(math.dist(ends[0], p) < 12.0 for p in ends[1:]), ends       # after 600 m


def test_current_carries_her_and_wind_pushes_her():
    s = sail(sc.CraftShip.at_speed(ROW, 0.0, env=sm.Environment(current_mps=0.5, current_to_deg=90)), 100)
    assert (s.x, s.y) == (pytest.approx(0.0, abs=0.01), pytest.approx(48.5, abs=0.5))    # 50 m less the still air
    s = sail(sc.CraftShip.at_speed(ROW, 0.0, env=WIND), 100)               # northerly: she drifts south
    assert s.x < -10.0 and abs(s.y) < 1.0


def test_astern_only_for_a_participant():
    s = sc.CraftShip.at_speed(RIB, 0.0)
    s.n_cmd = RIB.astern
    assert sail(s, 20).u == pytest.approx(0.0)
    s = sc.CraftShip.at_speed(RIB, 0.0, all_quadrants=True)
    s.n_cmd = RIB.astern
    assert sail(s, 20).u == pytest.approx(-0.4 * RIB.service_speed_kn * sm.KNOT, rel=0.01)


# -- the yacht -------------------------------------------------------------------------------------------------------

def test_the_polar():
    assert sc.polar(8, 20) == 0.0 and sc.polar(8, -90) == sc.polar(8, 90) == sc.polar(8, 270)
    assert sc.polar(8, 90) > sc.polar(8, 45) > 0.0 and sc.polar(8, 90) > sc.polar(8, 180)
    assert sc.sail_speed(YACHT, 40, 90) <= YACHT.hull_speed_kn * sm.KNOT


def upwind(hull=YACHT, course=(1200.0, 0.0), room=None, seconds=1500, env=WIND):
    s = sc.CraftShip.at_speed(hull, x=0.0, y=0.0, psi=math.atan2(course[1], course[0]), env=env)
    s.autopilot = sm.Autopilot(waypoints=[course], reach_m=shiproute.reach(hull))
    s.room = room
    track, angles, angle_t = [], [], []

    def each(s):
        if s.autopilot.done:
            return
        track.append((s.x, s.y))
        if s.u > 1.0 and abs(s.r) < math.radians(0.5):
            angles.append(abs(math.degrees(sm.wrap(s.psi))))
            angle_t.append(s.t)
    while s.t < seconds and not s.autopilot.done:
        sail(s, 1.0, each=each)
    return s, track, angles


def test_she_beats_to_windward():
    s, track, angles = upwind()
    assert s.autopilot.done and math.dist((s.x, s.y), (1200.0, 0.0)) < 60.0
    assert s.tacks >= 4
    assert max(abs(y) for _, y in track) < YACHT.tack_m + 25.0             # within her corridor
    assert min(angles) > sc.NO_GO_DEG - 3.0                                # never steady nearer to the wind
    made_good = 1200.0 / s.t
    assert 0.4 * sc.sail_speed(YACHT, 8, 45) < made_good < math.cos(math.radians(43)) * sc.sail_speed(YACHT, 8, 45)


def test_a_wider_corridor_means_fewer_tacks():
    wide = sc.make({"craft": {"type": "yacht", "tack_m": 200}}, "wide")
    assert upwind(wide)[0].tacks < upwind()[0].tacks and wide.name == "YACHT_WIDE"


def test_off_the_wind_she_sails_straight():
    s, track, _ = upwind(course=(0.0, 1000.0))
    assert s.autopilot.done and s.tacks == 0 and max(abs(x) for x, _ in track) < 30.0        # the leeway only
    s, _, _ = upwind(course=(-1000.0, 0.0))
    assert s.autopilot.done and s.t < 1000.0 / sc.sail_speed(YACHT, 8, 180) * 1.2


def test_she_tacks_off_the_shore():
    def room(_, poses):                                                    # land from 40 m east
        return [30.0 - y for _, y, _ in poses]
    s, track, _ = upwind(room=room)
    assert s.autopilot.done and max(y for _, y in track) < 30.0
    assert max(y for _, y in upwind()[1]) > 40.0                           # without the land she goes further


def test_no_wind_no_way():
    s = sc.CraftShip.at_speed(YACHT, env=sm.Environment())
    assert sail(s, 60).speed < 0.05


def test_out_of_irons():
    s = sc.CraftShip(YACHT, psi=0.0, env=WIND)                             # stopped, head to wind
    s.order_speed(6.0)
    s.autopilot = sm.Autopilot(heading=0.0)
    assert sail(s, 30).u > 1.0


def test_looking_ahead_changes_nothing():
    s, _, _ = upwind(seconds=100)
    was = {k: v for k, v in vars(s).items() if k not in ("autopilot", "log")}
    c = copy.copy(s)
    c.autopilot = sm.Autopilot(heading=1.0)
    sail(c, 200, 2.0)
    assert was == {k: v for k, v in vars(s).items() if k not in ("autopilot", "log")} and c.x != s.x


# -- who gives way ---------------------------------------------------------------------------------------------------

def vessel(hull, at=(0.0, 0.0), tack=0, wind_from=None):
    return NS(hull=hull, x=at[0], y=at[1], tack=tack, wind_from=wind_from)


@pytest.mark.parametrize("met", [("head_on", True), ("crossing", False), ("overtaking", True), ("stopped", True)])
def test_ships_among_each_other_are_as_before(met):
    a, b = vessel(sm.FEEDER), vessel(sm.preset("tanker"))
    assert sc.conduct(met, a, b, {}) == met
    assert sc.conduct(met, a, b, {"narrow_channel": True}) == met


def test_power_gives_way_to_sail_and_oars():
    y, r, f = vessel(YACHT, tack=1, wind_from=0.0), vessel(ROW), vessel(sm.FEEDER)
    for met in (("head_on", True), ("crossing", False), ("crossing", True)):
        for power in (f, vessel(TAXI), vessel(WORK)):
            assert sc.conduct(met, power, y, {}) == ("sail", True)
            assert sc.conduct(met, y, power, {}) == ("sail", False)
            assert sc.conduct(met, power, r, {}) == ("oars", True)
            assert sc.conduct(met, r, power, {}) == ("oars", False)
    assert sc.conduct(("overtaking", True), y, f, {}) == ("overtaking", True)        # rule 13 first
    assert sc.conduct(("overtaken", False), f, y, {}) == ("overtaken", False)


def test_a_narrow_channel_is_the_ships():
    sp = {"narrow_channel": True}
    y, f, t = vessel(YACHT), vessel(sm.FEEDER), vessel(TAXI)
    for small in (y, t, vessel(ROW)):
        assert sc.conduct(("crossing", False), small, f, sp) == ("channel", True)
        assert sc.conduct(("crossing", True), f, small, sp) == ("channel", False)
    assert sc.conduct(("crossing", False), t, y, sp) == ("sail", True)               # small ones: rule 18


def test_sail_and_sail():
    port, starboard = vessel(YACHT, (0, 0), -1, 0.0), vessel(YACHT, (0, 100), 1, 0.0)
    assert sc.conduct(("crossing", False), port, starboard, {}) == ("sail", True)
    assert sc.conduct(("crossing", True), starboard, port, {}) == ("sail", False)
    up, down = vessel(YACHT, (50, 0), 1, 0.0), vessel(YACHT, (-50, 0), 1, 0.0)       # a northerly
    assert sc.conduct(("crossing", False), up, down, {}) == ("sail", True)
    assert sc.conduct(("crossing", True), down, up, {}) == ("sail", False)


def test_small_craft_look_less_far():
    assert colregs.settings(True) == colregs.DEFAULTS == colregs.settings(True, sm.FEEDER)
    assert colregs.settings(True, TAXI)["cpa_m"] == 60.0
    assert colregs.settings({"cpa_m": 90}, TAXI)["cpa_m"] == 90
    assert colregs.settings(False, TAXI) is None


def meet(tracks, rules, env=None, seconds=400, dt=0.25):
    """[(north, east, heading deg, kn, hull)] on straight routes; the least distance, the voyages, the events."""
    boats, voyages, least, events = [], [], math.inf, []
    for k, (n, e, deg, kn, hull) in enumerate(tracks):
        a = math.radians(deg)
        cls = getattr(hull, "ship_class", sm.Ship)
        s = cls.at_speed(hull, kn, x=n, y=e, psi=a, env=env)
        boats.append(NS(name=f"s{k}", hull=hull, ship=s))
        voyages.append(shiproute.Voyage(f"s{k}", hull, [(n, e), (n + 9000 * math.cos(a), e + 9000 * math.sin(a))], kn,
                                        colregs=colregs.settings(rules[k], hull)))
    for i in range(int(seconds / dt)):
        for b, v in zip(boats, voyages):
            v.step(i * dt, b.ship, lambda b=b: [shiproute.seen(o) for o in boats if o is not b])
            b.ship.autopilot = v.pilot
            events += v.events
            v.events = []
        for b in boats:
            b.ship.step(dt)
        least = min(least, math.dist(*((b.ship.x, b.ship.y) for b in boats)))
    return least, voyages, events


def acts(events):
    return {d.split()[0] for n, d in events if n == "ship_gives_way"}


def test_a_taxi_keeps_clear_of_a_yacht_on_her_port_side():
    """By the crossing rule alone the taxi (the yacht to port of her) would stand on."""
    t = 60.0
    yacht = sc.sail_speed(YACHT, 8, 90)
    tracks = [(0, 0, 90, 15, TAXI), (yacht * t, 15 * sm.KNOT * t, 180, 6, YACHT)]
    env = sm.Environment(wind_mps=8, wind_from_deg=270)                    # abeam of the yacht
    assert meet(tracks, (False, False), env)[0] < 15.0
    least, voyages, events = meet(tracks, (True, True), env)
    assert acts(events) == {"s0"} and least > 45.0
    assert any("sail, gives way" in d for n, d in events if n == "ship_meets")
    assert voyages[0].way.alter == 0.0 and voyages[0].way.factor == 1.0


def test_a_taxi_keeps_clear_of_a_rowing_boat_and_two_taxis_as_ships_do():
    t = 60.0
    row = [(0, 0, 90, 15, TAXI), (2.8 * sm.KNOT * t, 15 * sm.KNOT * t, 180, 2.8, ROW)]
    assert meet(row, (False, False))[0] < 12.0
    least, _, events = meet(row, (True, True))
    assert acts(events) == {"s0"} and least > 45.0
    v = 15 * sm.KNOT * t
    least, _, events = meet([(0, 0, 90, 15, TAXI), (-v, v, 0, 15, TAXI)], (True, True))
    assert acts(events) == {"s0"} and least > 45.0                         # the other on her starboard side


def test_in_a_channel_the_taxi_clears_the_ship():
    v, w, t = 12 * sm.KNOT, 10 * sm.KNOT, 90.0
    tracks = [(0, 0, 90, 12, TAXI), (w * t, v * t, 180, 10, sm.FEEDER)]     # the ship to port of her
    rules = {"narrow_channel": True, "cpa_m": 200}
    least, _, events = meet(tracks, (rules, rules))
    assert acts(events) == {"s0"} and least > 150.0


def test_a_yacht_does_not_give_way_into_the_wind():
    s = sc.CraftShip.at_speed(YACHT, psi=E, env=WIND)
    assert not s.can_head(math.radians(30)) and s.can_head(math.radians(50))
    assert abs(math.degrees(sm.wrap(s.sails_to(math.radians(10))))) == pytest.approx(sc.NO_GO_DEG)
    assert s.sails_to(E) == E


# -- lights, noise, looks --------------------------------------------------------------------------------------------

def test_lights_by_their_kind():
    names = {h.craft: [r[0] for r in sc.lights(h, "transit")] for h in sc.CRAFT.values()}
    assert names["water_taxi"] == names["rib"] == ["all-round", "green", "red"]
    assert names["yacht"] == ["green", "red", "stern"]                     # no masthead light under sail
    assert names["rowing_boat"] == ["lantern"]
    assert names["workboat"] == ["all-round", "green", "red", "status"]
    for h in (TAXI, RIB, WORK):                                            # Annex I 2(d)
        rows = {r[0]: r for r in sc.lights(h)}
        assert rows["all-round"][3] >= rows["green"][3] + 1.0
    assert sc.lights(WORK, "giving_way")[-1][4] != sc.lights(WORK, "transit")[-1][4]
    long = sc.make({"craft": {"type": "workboat", "lpp": 13}}, "x")
    assert "masthead" in [r[0] for r in sc.lights(long)]


def test_noise_by_the_engine():
    assert sc.noise(TAXI)["db"] == 75.0 and sc.noise(YACHT)["db"] is None and sc.noise(WORK)["db"] is None
    assert sc.noise(sc.make({"craft": {"type": "rib", "engine_kw": 30}}))["db"] == 72.0


@pytest.mark.parametrize("hull", list(sc.CRAFT.values()))
def test_looks_stay_within_the_boat(hull):
    parts = ships.shape_parts(hull)
    for _, size, x, y, z in parts[:-2]:
        assert abs(x) + size / 2 <= hull.lpp / 2 + 0.01 and y == 0.0 and z + size / 2 == pytest.approx(hull.freeboard)
    assert parts[-2][4] - parts[-2][1] / 2 < hull.freeboard                 # the house stands on the deck
    s = sc.CraftShip.at_speed(hull, env=WIND, psi=E)
    n = len(sc.lines(hull, s, 3.0))
    assert (n > 0) == (hull.craft in ("yacht", "rowing_boat", "workboat"))
    if hull is YACHT:
        up = [b[1] for a, b, *_ in sc.lines(hull, s, 0.0)[1:2]]             # wind from port: the boom to starboard
        assert up[0] > 0.0
        s.n_cmd = 0.0
        assert len(sc.lines(hull, s, 0.0)) == 1                             # sails down: the mast


# -- in a trial ------------------------------------------------------------------------------------------------------

class Debug:
    def __init__(self):
        self.lines = 0

    def draw_line(self, a, b, **kw):
        self.lines += 1


def test_the_fleet_sails_and_logs(carla_mod, tmp_path, monkeypatch):  # noqa: F811
    monkeypatch.setattr(carla_mod, "Color", lambda *a: a, raising=False)
    monkeypatch.setitem(sys.modules, "coupledcarla.ai",                     # it needs traci
                        NS(stroke_text=lambda debug, *a, **k: debug.draw_line(None, None)))
    route = lambda n: [north_east(n, 0), north_east(n + 400, 0)]            # noqa: E731 - north, into the wind
    fleet = [{"id": k, "hull": h, "route": route(200 * i)} for i, (k, h) in enumerate([
        ("taxi", "water_taxi"), ("sail", "yacht"), ("dinghy", {"craft": {"type": "rowing_boat", "lpp": 4.2}}),
        ("robot", "workboat"), ("ship", "tug")])]
    sw, log = make(carla_mod, tmp_path, fleet, env={"wind_mps": 7.0, "wind_from_deg": 0.0})[0], FakeLogger()
    sw.debug = Debug()
    for i in range(3000):
        sw.step(0.1 * i, 0.1)
        sw.log_frame(log, 0.1 * i, i)
    sw.close()
    rows = list(csv.DictReader(open(tmp_path / "smallcraft.csv"), delimiter=";"))
    assert {r["ship"] for r in rows} == {"taxi", "sail", "dinghy", "robot"}
    yacht = [r for r in rows if r["ship"] == "sail"]
    assert {r["tack"] for r in yacht} == {"starboard", "port"} and int(yacht[-1]["tacks"]) >= 2
    assert any(n == "craft_tack" and "tacks to" in d for _, n, d in log.events)
    assert any(r["planing"] == "1" for r in rows if r["ship"] == "taxi")
    assert [d for _, n, d in log.events if n == "craft_status"] == ["robot arrived"]
    assert sw.debug.lines > 1000
    kinds = {r[2] for r in csv.reader(open(tmp_path / "ships.csv"), delimiter=";")}
    assert {"taxi", "sail", "dinghy", "robot", "ship"} <= kinds             # and the ships' own log


def test_without_small_craft_there_is_no_log(carla_mod, tmp_path):  # noqa: F811
    sw = make(carla_mod, tmp_path, [{"id": "a", "hull": "tug", "route": [north_east(0, 0), north_east(900, 0)]}])[0]
    assert sw.extras is None and not (tmp_path / "smallcraft.csv").exists()


def test_a_participant_steers_a_rib_among_them(carla_mod, tmp_path):  # noqa: F811
    sw = bridge(tmp_path, carla_mod, hull="rib", speed_kn=0,
                 fleet=[{"id": "row", "hull": "rowing_boat", "route": [north_east(100, 0), north_east(100, 300)]}])[0]
    s = sw.pilots[0]
    assert isinstance(s.ship, sc.CraftShip) and s.eye[:2] == RIB.eye
    s.order(NS(rudder_deg=0.0, telegraph=4, autopilot=False, events=[], look=0.0))
    x, y = s.ship.x, s.ship.y
    for i in range(200):
        sw.step(0.1 * i, 0.1)
    assert s.ship.speed > 5.0 and math.dist((x, y), (s.ship.x, s.ship.y)) > 50.0
    other = next(o for o in sw.sources(s))
    assert other["db"] is None and other["stw"] > 1.0
    sw.shining = True                             # by night
    assert "lantern" in str(sw.lights(s)["ships"]) and sw.radar(s)["ships"]


def test_the_soundscape_takes_their_levels(monkeypatch):
    src = Path(soundscape.__file__).read_text()
    assert 'o.get("db", cfg.get("ship_db", 70.0))' in src                  # a ship's level where they bring none


# -- config ----------------------------------------------------------------------------------------------------------

def problems(fleet, env=None, parts=()):
    from coupledcarla import shippilot
    out = {"error": [], "warn": []}
    tc = {"ships": {"fleet": fleet, "environment": env or {}}, "participants": list(parts)}
    args = [lambda w, m: out["error"].append(f"{w}: {m}"), lambda w, m: out["warn"].append(f"{w}: {m}"),
            lambda *a: None]
    ships.check_config(tc, "t", *args)
    shippilot.check_config(tc, "t", 100, *args)
    return out["error"], out["warn"]


def test_config_checks():
    r = [[51.98, 4.12], [51.99, 4.12]]
    assert problems([{"hull": h, "route": r} for h in sc.CRAFT]) == ([], [])
    for hull, word in (({"craft": {"type": "submarine"}}, "craft needs"), ({"craft": {"type": "rib", "wings": 2}}, "unknown"),
                       ({"craft": {"type": "rib", "lpp": 80}}, "3 to 15"), ({"craft": {}}, "craft needs"),
                       ({"craft": {"type": "rib"}, "estimate": {}}, "craft needs")):
        err, _ = problems([{"hull": hull, "route": r}])
        assert len(err) == 1 and word in err[0], (hull, err)
    assert "at most" in problems([{"hull": "workboat", "speed_kn": 20, "route": r}])[1][0]
    assert "hardly moves" in problems([{"hull": "yacht", "route": r}], {"wind_mps": 0.5})[1][0]
    p = {"role": "me", "kind": "ship", "spawn": {"lat": 51.98, "lon": 4.12}}
    assert problems([], parts=[{**p, "hull": "rib"}]) == ([], [])
    assert "cannot steer" in problems([], parts=[{**p, "hull": "yacht"}])[0][0]
    assert "small craft" in problems([], parts=[{**p, "hull": "rib", "water_depth_m": 5}])[0][0]
    err = problems([{"hull": "rib", "route": r, "colregs": {"narrow_channel": 3}}])[0]
    assert err and "true or false" in err[0]


def test_the_example_is_valid():
    raw, cfg = validate.load(Path(__file__).parents[1] / "experiments" / "hoek_van_holland_small_craft.yaml")
    rep, _ = validate.check(raw, cfg, roads=False)
    assert rep.errors == []
    kinds = {s["hull"] if isinstance(s["hull"], str) else s["hull"]["craft"]["type"] for s in cfg["ships"]["fleet"]}
    assert set(sc.CRAFT) <= kinds


def test_every_type_has_a_mesh_of_its_size():
    """tools/craft_mesh.py: the length and the freeboard of the type, its keel no deeper than the draught, the lights to
    their own sides (y is to port), and only materials that tools/ue_ship_assets.py makes."""
    np = pytest.importorskip("numpy")
    from tools.craft_mesh import build_craft
    from tools.ship_mesh import COLOURS
    for c in sc.CRAFT.values():
        m, _, info = build_craft(c)
        assert set(m.parts) <= set(COLOURS), c.craft
        v = {k: np.concatenate(p[0]) for k, p in m.parts.items()}
        every = np.concatenate(list(v.values()))
        assert info["loa"] == pytest.approx(c.lpp, rel=0.07), c.craft
        assert every[:, 2].min() >= -c.draught - 0.01 and every[:, 2].max() > c.freeboard
        assert np.abs(every[:, 1]).max() <= 0.62 * c.beam
        if "NavRed" in v:
            assert v["NavRed"][:, 1].min() > 0 > v["NavGreen"][:, 1].max()
        elif c.craft != "rowing_boat":
            raise AssertionError(c.craft)


def test_the_chase_view_has_a_small_craft_in_the_picture():
    """The camera behind her sees her amidships near the middle (pitch, field of view 90 deg at 16:9: 29 deg up and down)."""
    from coupledcarla import shippilot as sp
    for hull in (*sc.CRAFT.values(), sm.preset("FEEDER")):
        s = NS(eye=sp.bridge_eye(hull), look=0.0, hull=hull, view="chase", wing=1)
        fwd, side, up, look, pitch = sp.BridgeWorld._stand(s)
        below = math.degrees(math.atan2(up, -fwd))
        assert fwd < -hull.lpp and side == look == 0.0 and abs(below + pitch) < 15.0, hull.name
