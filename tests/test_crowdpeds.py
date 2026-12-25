"""CROWD-calibrated pedestrians: the table, the map's place and fallbacks, kerbs, the walker plan, gap acceptance
(no network, no SUMO binary, no CARLA)."""
import json
import math
import random

import pytest

from coupledcarla import crowdpeds as cp

NL = [51.436, 5.47, 51.45, 5.493]          # Eindhoven
CAIRO = [30.03811, 31.22844, 30.05069, 31.24296]
OCEAN = [-40.0, -30.0, -39.99, -29.99]     # South Atlantic: no CROWD locality near


@pytest.fixture(autouse=True)
def no_network(monkeypatch):
    def refuse(*a, **k):
        raise OSError("no network in tests")
    import requests
    monkeypatch.setattr(requests, "get", refuse)
    monkeypatch.setattr(requests, "post", refuse)


def test_table_has_sources_and_world_values():
    t = cp.table()
    assert "CC BY 4.0" in t["source"]["licence"] and t["source"]["crowd_version"]
    w = t["world"]
    assert 5 < w["persons_per_min"] < 40 and 1.1 < w["speed_mps"] < 1.6
    assert 0 < w["crossing_share_city_median"] < 0.1 and 0 < w["jaywalk_share"] < 0.2
    # the measured countries of crowd-jaywalking
    for iso3 in ("JPN", "BGD", "VNM", "FRA", "NLD"):
        assert t["countries"][iso3]["jaywalk_n"] >= 50
    assert t["countries"]["BGD"]["jaywalk_share"] > 0.5 > t["countries"]["JPN"]["jaywalk_share"]


def test_country_codes():
    assert cp.country_code("USA") == "USA" and cp.country_code("United States") == "USA"
    assert cp.country_code("Egypt") == "EGY" and cp.country_code("NL") == "NLD" and cp.country_code("jpn") == "JPN"
    assert cp.country_code("Atlantis") is None and cp.country_code(None) is None


def test_locate_from_experiment_nearest_locality_and_offline(tmp_path):
    assert cp.locate({"city": {"country": "Egypt"}}, CAIRO)[0] == "EGY"
    iso3, how = cp.locate({}, NL)
    assert iso3 == "NLD" and "nearest CROWD locality" in how
    iso3, how = cp.locate({}, OCEAN, tmp_path / "c.json")        # Nominatim refused: unknown
    assert iso3 is None and not (tmp_path / "c.json").exists()
    (tmp_path / "c.json").write_text(json.dumps({"iso2": "AR"}))  # a cached answer is used
    assert cp.locate({}, OCEAN, tmp_path / "c.json") == ("ARG", "OSM Nominatim")


def test_behaviour_levels_and_fallbacks():
    b = cp.behaviour({}, {}, NL)
    assert b["country"] == "NLD" and b["persons_per_min_from"] == "locality Eindhoven"
    assert b["speed_from"] == "locality Eindhoven" and 1.2 < b["speed_median"] < 1.5 and b["speed_sd"] > 0
    assert b["jaywalk_from"].startswith("measured")
    eg = cp.behaviour({}, {"city": {"country": "Egypt"}}, CAIRO)
    assert eg["jaywalk_from"].startswith("modelled") and 0 < eg["jaywalk_share"] < 1
    assert eg["speed_from"].startswith("continent")          # no Egyptian city in crowd-city's table
    none = cp.behaviour({}, {}, OCEAN)
    assert none["country"] is None and none["speed_from"] == "world" and none["persons_per_min_from"] == "world"
    assert none["density_factor"] == 1.0 and none["crossing_factor"] > 0
    # overrides
    o = cp.behaviour({"jaywalk_share": 0.3, "speed_mps": 1.1}, {}, NL)
    assert o["jaywalk_share"] == 0.3 and o["speed_median"] == 1.1


def test_night_lowers_density_where_crowd_saw_it():
    day, night = cp.behaviour({}, {}, NL), cp.behaviour({}, {}, NL, night=True)
    assert night["night_factor"] < 1 and night["walkers_per_km"] < day["walkers_per_km"]


def _street(n=81, width=10.0, crossings=(40,), step=2.5):
    a = [(i * step, 0.0) for i in range(n)]
    b = [(i * step, width) for i in range(n)]
    return cp.Segment("s", a, b, step, crossings, (True, True))


PARAMS = {"crossings_per_km": 5.0, "jaywalk_share": 0.3, "speed_median": 1.3, "speed_sd": 0.2}


def test_plan_crosses_where_and_as_often_as_asked():
    seg = _street()
    att = cp.attraction([seg], [])
    walkers = cp.plan([seg], att, PARAMS, 300, 600, random.Random(2))
    st = cp.plan_stats([seg], walkers, 600)
    assert st["walkers"] == 300 and st["crossings"] > 100
    assert 0.15 < st["midblock_share"] < 0.45
    assert st["junction"] == 0                                 # the street has a marked crossing
    for w in walkers:
        for leg in w["legs"]:
            if leg[0] == "cross" and leg[4] == "crosswalk":
                assert leg[3] == 40
            if leg[0] == "cross" and leg[4] == "midblock":
                assert abs(leg[3] - 40) > 4 and 4 <= leg[3] <= 76
    # walking legs join up: each starts where the previous one ended
    for w in walkers[:30]:
        side, i = w["side"], w["i"]
        for leg in w["legs"]:
            if leg[0] == "stop":         # a moment's pause before walking back from a dead end
                continue
            assert leg[2] == side and leg[3] == i
            if leg[0] == "walk":
                i = leg[4]
            else:
                side = 1 - side
    # no crossings asked: none planned
    none = cp.plan([seg], att, {**PARAMS, "crossings_per_km": 0.0}, 50, 600, random.Random(1))
    assert cp.plan_stats([seg], none, 600)["crossings"] == 0


def test_plan_without_marked_crossing_uses_junctions():
    seg = _street(crossings=())
    walkers = cp.plan([seg], cp.attraction([seg], []), {**PARAMS, "jaywalk_share": 0.0}, 100, 600, random.Random(3))
    st = cp.plan_stats([seg], walkers, 600)
    assert st["crosswalk"] == 0 and st["midblock"] == 0 and st["junction"] > 0


def test_calibration_reaches_the_target_rate():
    seg = _street(n=200)
    att = cp.attraction([seg], [])
    walkers, rate, jay = cp.plan_calibrated([seg], att, {**PARAMS, "crossings_per_km": 3.0}, 300, 900)
    st = cp.plan_stats([seg], walkers, 900)
    assert abs(st["crossings_per_km"] - 3.0) < 0.5 and abs(st["midblock_share"] - 0.3) < 0.1 and jay >= 0.3


def test_places_and_counts_draw_walkers():
    seg = _street()
    att = cp.attraction([seg], [(10.0, -5.0, 10.0)])          # a station near the west end of side 0
    walkers = cp.plan([seg], att, PARAMS, 400, 60, random.Random(4))
    west = sum(1 for w in walkers if w["side"] == 0 and w["i"] < 15)
    assert west > 2 * 400 * 15 / 162                          # far more than an even spread
    att2 = cp.attraction([seg], [], counts_xy=[(0.0, 0.0, 1000), (200.0, 0.0, 100), (100.0, 300.0, 400)])
    assert att2[0][0][0] > att2[0][0][80]                     # the busy count site weighs more


def test_gap_acceptance():
    a, b = (0.0, 0.0), (0.0, 10.0)                            # crossing northwards, road along x
    t_c = cp.critical_gap(10.0, 1.25)
    assert abs(t_c - 10.0) < 1e-9 and cp.critical_gap(10.0, 1.25, 60) == pytest.approx(6.0)
    near = [(-40.0, 3.0, 12.0, 0.0)]                          # 40 m away at 12 m/s: 3.3 s
    far = [(-200.0, 3.0, 12.0, 0.0)]                          # 16.7 s
    away = [(-10.0, 3.0, -12.0, 0.0)]
    standing = [(0.5, 5.0, 0.0, 0.0)]
    assert not cp.gap_ok(a, b, near, t_c) and cp.gap_ok(a, b, far, t_c) and cp.gap_ok(a, b, away, t_c)
    assert not cp.gap_ok(a, b, standing, t_c)
    # at a marked crossing a car that can still stop does not hold the walker back; one that cannot does
    slow = [(-40.0, 3.0, 8.0, 0.0)]                           # 5 s away, stops in 8 + 10.7 + 3 m
    assert not cp.gap_ok(a, b, slow, t_c) and cp.gap_ok(a, b, slow, t_c, marked=True)
    assert not cp.gap_ok(a, b, [(-12.0, 3.0, 8.0, 0.0)], t_c, marked=True)


class _Lane:
    def __init__(self, shape, width=3.2, allow=("passenger",)):
        self._s, self._w, self._a = shape, width, allow

    def getShape(self):
        return self._s

    def getWidth(self):
        return self._w

    def allows(self, c):
        return c in self._a


class _Node:
    def __init__(self, deg):
        self._d = deg

    def getIncoming(self):
        return [0] * self._d

    def getOutgoing(self):
        return [0] * self._d


class _Edge:
    def __init__(self, eid, lanes, typ="highway.residential"):
        self._id, self._l, self._t = eid, lanes, typ

    def getID(self):
        return self._id

    def getType(self):
        return self._t

    def getLanes(self):
        return self._l

    def getLength(self):
        s = self._l[0].getShape()
        return math.hypot(s[-1][0] - s[0][0], s[-1][1] - s[0][1])

    def getFromNode(self):
        return _Node(3)

    def getToNode(self):
        return _Node(1)

    def getName(self):
        return "Teststraat"


class _Net:
    def __init__(self, edges):
        self._e = edges

    def getEdges(self):
        return self._e


def test_kerbs_of_a_two_way_street_and_a_one_way_street():
    # right-hand two-way street along x: eastbound lane at y = -1.6, westbound at y = +1.6
    east = _Edge("7", [_Lane([(0, -1.6), (100, -1.6)])])
    west = _Edge("-7", [_Lane([(100, 1.6), (0, 1.6)])])
    cyc = _Edge("9", [_Lane([(0, 20), (100, 20)], allow=("bicycle",))], "highway.cycleway")
    one = _Edge("8", [_Lane([(0, 50), (100, 50)]), _Lane([(0, 53.2), (100, 53.2)])])
    segs = cp.kerb_segments(_Net([east, west, cyc, one]))
    assert len(segs) == 2
    two = next(s for s in segs if s.id == "7")
    ys = sorted([two.sides[0][10][1], two.sides[1][10][1]])
    assert ys == pytest.approx([-1.6 - 1.6 - 1.5, 1.6 + 1.6 + 1.5])
    assert two.width(10) == pytest.approx(9.4) and two.junction == (True, False)
    o = next(s for s in segs if s.id == "8")
    assert sorted([o.sides[0][5][1], o.sides[1][5][1]]) == pytest.approx([50 - 3.1, 53.2 + 3.1])
    # an OSM crossing on the street is snapped onto it, one off the street is not
    assert cp.snap_crossings(segs, [(50.0, 0.5), (50.0, 30.0)]) == 1 and two.crossings == [20]
    # crop to 30 m around (50, 0)
    c = cp.crop(segs, [(50.0, 0.0)], 30.0)
    assert len(c) == 1 and c[0].length <= 60 and c[0].crossings and c[0].junction == (False, False)


def test_prepare_takes_opendrive_crossings_without_map_osm(tmp_path):
    # a baked level's map folder has no map.osm: make_crowd passes its OpenDRIVE crosswalks (geo.net x, y)
    east = _Edge("7", [_Lane([(0, -1.6), (200, -1.6)])])
    west = _Edge("-7", [_Lane([(200, 1.6), (0, 1.6)])])
    net = _Net([east, west])
    net.convertLonLat2XY = lambda lon, lat: (0.0, 0.0)
    tc = {"traffic": {"walkers": {"count": 6, "places": False, "radius_m": 300}}, "map": {"bbox": NL},
          "simulation": {"time": "2026-11-17 14:00"}}
    _, segs, walkers, stats = cp.prepare(tc, tmp_path, net, [(100.0, 0.0)], 60, fetch=False,
                                         crossings_xy=[(100.0, 0.4), (100.0, 40.0)])
    assert stats["osm_crossings"] == 0 and stats["xodr_crossings"] == 2 and stats["crossings_snapped"] == 1
    assert any(s.crossings for s in segs) and len(walkers) == 6


def test_osm_crossings(tmp_path):
    f = tmp_path / "map.osm"
    f.write_text('<osm><node id="1" lat="51.1" lon="5.1"><tag k="highway" v="crossing"/>'
                 '<tag k="crossing" v="traffic_signals"/></node><node id="2" lat="51.2" lon="5.2">'
                 '<tag k="highway" v="crossing"/><tag k="crossing" v="no"/></node>'
                 '<node id="3" lat="51.3" lon="5.3"><tag k="railway" v="crossing"/></node>'
                 '<way id="4"><nd ref="1"/><tag k="highway" v="residential"/></way></osm>')
    assert cp.osm_crossings(f) == [(51.1, 5.1, True)]
    assert cp.osm_crossings(tmp_path / "missing.osm") == []


def test_nyc_counts_take_the_latest_survey(monkeypatch):
    class R:
        def raise_for_status(self):
            pass

        def json(self):
            return [{"the_geom": {"coordinates": [-73.98, 40.75]}, "from_stree": "Broadway", "to_street": "W 42",
                     "may_07_am": "N", "sept_19_md": "100", "oct24_am": "2,000", "oct24_pm": "1000",
                     "may25_md": "3,000", "may_22_p_m": "5"}]
    import requests
    monkeypatch.setattr(requests, "get", lambda *a, **k: R())
    c = cp._nyc_counts([40.748, -73.99, 40.76, -73.97])
    assert c == [{"lat": 40.75, "lon": -73.98, "count": 3000.0, "year": 2025, "name": "Broadway W 42"}]


def test_ped_counts_fail_soft_and_skip_elsewhere(tmp_path):
    nyc = cp.ped_counts([40.748, -73.99, 40.76, -73.97], tmp_path / "a.json")
    assert nyc["counts"] == [] and not (tmp_path / "a.json").exists()     # refused: not cached, retried later
    ehv = cp.ped_counts(NL, tmp_path / "b.json")
    assert ehv == {"source": None, "counts": []} and (tmp_path / "b.json").exists()


class _V:
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x, self.y, self.z = x, y, z


def _fake_carla():
    import types
    m = types.ModuleType("carla")
    m.Location = lambda x=0.0, y=0.0, z=0.0: _V(x, y, z)
    m.Vector3D = lambda x=0.0, y=0.0, z=0.0: _V(x, y, z)
    m.Transform = lambda loc=None, rot=None: types.SimpleNamespace(location=loc)
    m.WalkerControl = lambda direction=None, speed=0.0: types.SimpleNamespace(direction=direction or _V(), speed=speed)
    m.LaneType = types.SimpleNamespace(Any=0)
    return m


class _Actor:
    _ids = iter(range(100, 1000))

    def __init__(self, loc, vel=None, type_id="walker.pedestrian.0015"):
        self.id, self.loc, self.vel, self.type_id, self.ctl = next(self._ids), loc, vel or _V(), type_id, None

    def get_location(self):
        return self.loc

    def get_velocity(self):
        return self.vel

    def apply_control(self, ctl):
        self.ctl = ctl


class _BP:
    id = "walker.pedestrian.0015"

    def has_attribute(self, k):
        return True

    def set_attribute(self, k, v):
        pass


class _World:
    def __init__(self):
        import types
        self.vehicles, self.walkers = [], []
        wp = types.SimpleNamespace(transform=types.SimpleNamespace(location=_V(z=0.2)))
        self._map = types.SimpleNamespace(get_waypoint=lambda *a, **k: wp)

    def get_map(self):
        return self._map

    def get_blueprint_library(self):
        import types
        return types.SimpleNamespace(filter=lambda pat: [_BP()])

    def try_spawn_actor(self, bp, tf):
        a = _Actor(_V(tf.location.x, tf.location.y, tf.location.z))
        self.walkers.append(a)
        return a

    def get_actors(self):
        import types
        return types.SimpleNamespace(filter=lambda pat: list(self.vehicles))


def test_crowdsim_waits_for_a_gap_then_crosses_and_counts_as_on_the_road(monkeypatch):
    import sys
    monkeypatch.setitem(sys.modules, "carla", _fake_carla())
    seg = _street(n=9, width=8.0, crossings=(4,))
    plan = [{"seg": 0, "side": 0, "i": 2, "speed": 1.6,
             "legs": [("walk", 0, 0, 2, 4), ("cross", 0, 0, 4, "crosswalk"), ("walk", 0, 1, 4, 8)]}]
    world = _World()
    # a car on the road (CARLA y = -geo y: the road runs along x at y between 0 and -8) coming fast from the west
    car = _Actor(_V(-30.0, -4.0), _V(14.0, 0.0), "vehicle.tesla.model3")
    world.vehicles.append(car)
    sim = cp.CrowdSim(world, None, [seg], plan, {}, log=lambda m: None)
    (w,) = sim.walkers
    assert (w.loc.x, w.loc.y, w.loc.z) == (5.0, 0.0, 1.2)

    def tick(t, dt=0.1):
        sim.step(t)
        if w.ctl is not None and w.ctl.speed > 0:
            w.loc = _V(w.loc.x + w.ctl.direction.x * w.ctl.speed * dt, w.loc.y + w.ctl.direction.y * w.ctl.speed * dt)

    t = 0.0
    for _ in range(40):                     # walks 5 m to the crossing, then waits at the kerb
        tick(t)
        t += 0.1
    assert abs(w.loc.x - 10.0) < 1.0 and w.ctl.speed == 0.0 and sim.on_road() == [] and not sim.events
    world.vehicles.clear()                  # the car has passed
    tick(t)
    assert sim.on_road() == [w] and sim.events[0][0] == "crowd_crosses"
    for _ in range(80):
        t += 0.1
        tick(t)
    assert sim.on_road() == [] and w.loc.y < -7.0 and w.loc.x > 12.0     # across, walking on along the far kerb


def test_replay_waits_for_traffic_and_reports_the_gap():
    seg = _street(n=9, width=8.0, crossings=(4,))
    plan = [{"seg": 0, "side": 0, "i": 4, "speed": 1.6, "legs": [("cross", 0, 0, 4, "midblock")]}]
    # CARLA y = -geo y: the crossing runs from (10, 0) to (10, -8); a car at 13 m/s on y = -4 passes x = 10 at 3 s
    frames = [(t / 2, [(-29.0 + 13.0 * t / 2, -4.0, 13.0, 0.0)] if t / 2 < 3.0 else []) for t in range(0, 40)]
    (r,) = cp.replay([seg], plan, frames, 30.0)
    assert not r["censored"] and r["kind"] == "midblock" and 2.5 <= r["wait"] <= 3.5 and r["gap"] is None
    (r,) = cp.replay([seg], plan, [(0.0, [(-60.0, -4.0, 0.5, 0.0)])], 30.0)       # a crawling car far off
    assert r["wait"] == 0.0 and r["gap"] > 60


def test_group_leader_found_after_a_refused_spawn(monkeypatch):
    # CARLA refusing one spot shifted the crowd's indices, and a follower looked its leader up by the plan's index:
    # Kigali's and Chernihiv's trials crashed with IndexError in _follow
    import sys
    monkeypatch.setitem(sys.modules, "carla", _fake_carla())
    seg = _street(n=9, width=8.0, crossings=(4,))
    legs = [("walk", 0, 0, 2, 6)]
    plan = [{"seg": 0, "side": 0, "i": 1, "speed": 1.3, "legs": legs},                       # 0: refused by CARLA
            {"seg": 0, "side": 0, "i": 2, "speed": 1.3, "legs": legs},                       # 1: the leader
            {"seg": 0, "side": 0, "i": 2, "speed": 1.3, "legs": legs, "follow": (1, 0.6, 0.0)},
            {"seg": 0, "side": 0, "i": 2, "speed": 1.3, "legs": legs, "follow": (0, 0.6, 0.0)}]   # its leader is gone
    world = _World()
    spawn, calls = world.try_spawn_actor, []

    def refuse_first(bp, tf):
        calls.append(1)
        return None if len(calls) == 1 else spawn(bp, tf)
    world.try_spawn_actor = refuse_first
    sim = cp.CrowdSim(world, None, [seg], plan, {}, log=lambda m: None)
    assert len(sim.state) == 3
    assert sim.state[1]["follow"] == (0, 0.6, 0.0) and sim.state[2]["follow"] is None
    sim.step(0.0)
    sim.step(0.1)                                     # no IndexError; the follower walks beside the leader


def test_group_member_waits_for_a_car_in_its_way(monkeypatch):
    # Salamanca 2026-12-07: a member hurrying after its group (2.5 m/s) ran straight into a car and was killed; walkers
    # on their own route already waited for a vehicle in their way (blocked), members did not
    import sys
    import math
    monkeypatch.setitem(sys.modules, "carla", _fake_carla())
    seg = _street(n=9, width=8.0, crossings=(4,))
    legs = [("walk", 0, 0, 2, 6)]
    plan = [{"seg": 0, "side": 0, "i": 2, "speed": 1.3, "legs": legs},
            {"seg": 0, "side": 0, "i": 2, "speed": 1.3, "legs": legs, "follow": (0, 0.6, 0.0)}]
    for car, waits in ((True, True), (False, False)):
        sim = cp.CrowdSim(_World(), None, [seg], plan, {}, log=lambda m: None)
        lead, member = sim.walkers
        sim.step(0.0)
        member.loc = _V(lead.loc.x - 6.0, lead.loc.y, lead.loc.z)        # fallen behind: hurries after the leader
        sim.poses = {7: (member.loc.x + 2.0, member.loc.y, 90.0, 0.0, 2.3, 0.9)} if car else {}
        sim.step(0.1)
        assert (member.ctl.speed == 0.0) == waits, (car, member.ctl.speed)
        if not waits:            # it hurries after its group (speeding up as walkerspace.smooth lets it)
            assert sim.state[1]["cmd"] > 0.0 and math.isclose(abs(member.ctl.direction.x), 1.0, abs_tol=0.2)
            for k in range(20):
                member.loc = _V(lead.loc.x - 6.0, lead.loc.y, lead.loc.z)
                sim.step(0.2 + 0.08 * k)
            assert member.ctl.speed > 1.3


def test_kerbs_on_another_carriageway_are_not_walkable():
    """A dual carriageway's two one-way roads: each road's inner 'kerb' lies on the other road's lanes (the Shibuya
    twin had 15.6 % of its kerb samples on a lane, 2026-11-29): not walkable, nobody planned or crossing there."""
    north = _Edge("20", [_Lane([(0, 1.6), (120, 1.6)]), _Lane([(0, 4.8), (120, 4.8)])])     # one-way, 2 lanes
    south = _Edge("30", [_Lane([(120, -1.6), (0, -1.6)]), _Lane([(120, -4.8), (0, -4.8)])])  # beside it
    segs = cp.kerb_segments(_Net([north, south]))
    assert len(segs) == 2
    for s in segs:
        ys = [s.sides[k][10][1] for k in (0, 1)]
        inner = min((0, 1), key=lambda k: abs(ys[k]))
        assert not s.walkable[inner] and s.walkable[1 - inner]
    att = cp.attraction(segs, [])
    assert all(sum(att[i][k]) == 0 for i, s in enumerate(segs) for k in (0, 1) if not s.walkable[k])
    rng = random.Random(3)
    params = {"crossings_per_km": 8.0, "jaywalk_share": 0.3, "speed_median": 1.3, "speed_sd": 0.1}
    for w in cp.plan(segs, att, params, 30, 300, rng):
        s = segs[w["seg"]]
        assert s.walkable[w["side"]]
        assert not [leg for leg in w["legs"] if leg[0] == "cross"]       # the other side is no pavement
    # without the check (the old kerbs) both sides were walkable
    assert all(all(s.walkable) for s in cp.kerb_segments(_Net([north, south]), check_lanes=False))


def test_kerb_ends_inside_a_junction_are_trimmed_and_walls_pull_kerbs_to_the_road():
    east = _Edge("7", [_Lane([(0, -1.6), (100, -1.6)])])
    west = _Edge("-7", [_Lane([(100, 1.6), (0, 1.6)])])
    cross = _Edge("9", [_Lane([(1, -40), (1, 40)])])          # a road across the street's west end (x -0.6-2.6)
    segs = cp.kerb_segments(_Net([east, west, cross]))
    s = next(s for s in segs if s.id == "7")
    assert min(p[0] for p in s.sides[0]) == pytest.approx(5.0) and s.junction[0]   # samples at 0 and 2.5 m cut
    # a building whose wall is 0.2 m beyond the north kerb line (y = 4.7): that kerb moves towards the road
    walls = lambda x, y: y > 4.5            # noqa: E731
    s2 = next(s for s in cp.kerb_segments(_Net([east, west]), walls=walls) if s.id == "7")
    north = max((0, 1), key=lambda k: s2.sides[k][10][1])
    assert s2.sides[north][10][1] == pytest.approx(4.7 - 0.3) and s2.walkable == [True, True]


def test_a_waiter_turned_in_its_first_tick_stays_where_it_was_spawned(monkeypatch):
    # CARLA reads a walker spawned this tick at (0, 0, 0) until the next snapshot; the turn to face the road set it
    # there: all 9 bus-stop waiters of the Shibuya drive stood at the world origin, under the scramble box (2026-12-02)
    import sys
    import types
    fake = _fake_carla()
    fake.Rotation = lambda yaw=0.0, **k: types.SimpleNamespace(yaw=yaw)
    monkeypatch.setitem(sys.modules, "carla", fake)
    seg = _street(n=9, width=8.0, crossings=(4,))
    plan = [{"xy": (12.0, 3.0), "yaw": 90.0, "speed": 1.3, "legs": [("stop", None, 30.0, 90.0), ("wait", "s1")]}]
    world = _World()
    sim = cp.CrowdSim(world, None, [seg], plan, {}, log=lambda m: None)
    (w,) = sim.walkers
    placed, moves = w.loc, []
    w.loc = _V(0.0, 0.0, 0.0)                         # not in a snapshot yet
    w.set_transform = lambda tf: moves.append(tf.location)
    sim.step(0.0)
    assert moves == []                                # not turned "at the origin"
    w.loc = placed                                    # the next tick: where it was spawned
    sim.step(0.1)
    assert len(moves) == 1 and (moves[0].x, moves[0].y) == (12.0, 3.0)
    sim.step(0.2)
    assert len(moves) == 1                            # turned once


def test_a_walker_killed_in_view_is_logged_once_and_goes_once_unseen(monkeypatch):
    import sys
    monkeypatch.setitem(sys.modules, "carla", _fake_carla())
    seg = _street(n=9, width=8.0, crossings=(4,))
    plan = [{"seg": 0, "side": 0, "i": 2, "speed": 1.6, "legs": [("walk", 0, 0, 2, 8)]}]
    world = _World()
    sim = cp.CrowdSim(world, None, [seg], plan, {}, log=lambda m: None)
    (w,) = sim.walkers
    w.destroy = lambda: setattr(w, "gone", True)
    seen = [True]
    sim.hidden = lambda x, y, occ=None: not seen[0]
    sim.dead_ids.add(w.id)
    for i in range(50):                     # a camera sees it: it stays, and its death is logged once
        sim.step(i * 0.1)
    assert [e[0] for e in sim.events] == ["crowd_dead"] and not getattr(w, "gone", False)
    seen[0] = False
    sim.step(5.0)
    assert getattr(w, "gone", False) and [e[0] for e in sim.events] == ["crowd_dead"]


def test_a_walker_that_keeps_tipping_over_is_logged_dead_once(monkeypatch):
    import sys
    import types
    monkeypatch.setitem(sys.modules, "carla", _fake_carla())
    seg = _street(n=9, width=8.0, crossings=(4,))
    plan = [{"seg": 0, "side": 0, "i": 2, "speed": 1.6, "legs": [("walk", 0, 0, 2, 8)]}]
    sys.modules["carla"].Rotation = lambda yaw=0.0, pitch=0.0, roll=0.0: types.SimpleNamespace(yaw=yaw)
    sim = cp.CrowdSim(_World(), None, [seg], plan, {}, log=lambda m: None)
    (w,) = sim.walkers
    w.get_transform = lambda: types.SimpleNamespace(location=w.loc, rotation=types.SimpleNamespace(pitch=80.0,
                                                                                                    roll=0.0, yaw=0.0))
    w.set_transform = lambda tf: None
    sim.hidden = lambda x, y, occ=None: False        # in a camera's view: it cannot go yet
    for i in range(60):                              # lying in a car, tipped over on every tick
        sim.step(i * 0.1)
    assert [e[0] for e in sim.events] == ["crowd_dead"]


def test_a_walker_in_front_of_a_standing_car_walks_round_it_instead_of_waiting():
    # twin_shibuya 2026-12-13: a car stopped on Shibuya's east crossing for a walker crossing on red and stood there
    # 80 s, the crowd walkers in front of it waiting for it to go while it waited for them
    import types
    car = (0.0, 0.0, 0.0, 0.0, 2.2, 0.9)                     # standing, facing +x, 4.4 m long
    poses = {7: car}
    assert cp.blocker(2.8, -1.3, poses, margin=cp.CAR_KEEP_M) == car
    assert cp.blocker(2.8, -3.0, poses, margin=cp.CAR_KEEP_M) is None
    way = cp.round_way(2.8, -2.0, 2.8, 10.0, car)            # crossing its path just in front of its bumper
    assert way[0] > 0.9                                       # round its front (the shorter way), not its rear
    way = cp.round_way(-1.5, -2.0, -1.5, 10.0, car)          # beside its rear half: round its rear
    assert way[0] < -0.9
    sim = types.SimpleNamespace()
    st = {}
    loc = types.SimpleNamespace(x=2.8, y=-2.0)
    assert cp.CrowdSim._round(sim, st, car, loc, 2.8, 10.0, 0.0) is None          # waits a moment first
    assert cp.CrowdSim._round(sim, st, car, loc, 2.8, 10.0, cp.ROUND_AFTER_S + 0.1) is not None
    moving = (0.0, 0.0, 0.0, 2.0, 2.2, 0.9)
    assert cp.CrowdSim._round(sim, {}, moving, loc, 2.8, 10.0, 99.0) is None      # a moving car: waited for


def test_kerbs_on_a_cycle_path_move_off_it_onto_the_footway():
    """A Dutch street: the kerb line 1.5 m beyond the outer lane lies on the red cycle path beside the carriageway,
    and walkers walked and waited on it (Pavlo's review of twin_eindhoven, 2026-12-12). With the map's cycle
    surfaces the samples move away from the road off the path, onto the footway where the register has one."""
    pytest.importorskip("shapely")
    from shapely.geometry import box
    from coupledcarla.cyclepaths import Surfaces
    east = _Edge("7", [_Lane([(0, -1.6), (100, -1.6)])])
    west = _Edge("-7", [_Lane([(100, 1.6), (0, 1.6)])])
    path = box(-10, 3.4, 110, 5.4)                  # the north side's cycle path, 2 m wide, over the kerb line (4.7)
    st = {}
    s = next(s for s in cp.kerb_segments(_Net([east, west]), stats=st, cycle=Surfaces([path])) if s.id == "7")
    north = max((0, 1), key=lambda k: s.sides[k][10][1])
    assert s.sides[north][10][1] == pytest.approx(4.7 + 1.25)            # first point 0.4 m clear of the path
    assert s.sides[1 - north][10][1] == pytest.approx(-4.7)              # the south kerb has no path: as it was
    assert s.walkable == [True, True] and st["cycle"] == st["cycle_moved"] > 0 and not st.get("cycle_left")
    # a footway (BGT voetpad) 1 m further: the samples go onto it
    s = next(s for s in cp.kerb_segments(_Net([east, west]), cycle=Surfaces([path], [box(-10, 6.4, 110, 8.4)]))
             if s.id == "7")
    assert max(s.sides[k][10][1] for k in (0, 1)) == pytest.approx(4.7 + 1.75)
    # a building right behind the path: nowhere to go within reach, the side is no pavement there
    st = {}
    walls = lambda x, y: y > 5.6            # noqa: E731
    s = next(s for s in cp.kerb_segments(_Net([east, west]), walls=walls, stats=st, cycle=Surfaces([path]))
             if s.id == "7")
    assert st.get("cycle_left", 0) > 0
    assert not s.walkable[max((0, 1), key=lambda k: s.sides[k][10][1])]


def test_a_street_walker_killed_by_a_passing_car_is_found():
    """CARLA 1.0 kills a walker a moving car passes within capsule + 50 cm and answers its controls Success
    (2026-12-17): CrowdSim._kills finds it from that rule; out of sight it is dead at once, in view once it stands
    still told to walk; one that walks on was not killed."""
    import types
    ns = types.SimpleNamespace
    vel = {}
    sim = cp.CrowdSim.__new__(cp.CrowdSim)
    sim.actors = [ns(id=200 + k, get_velocity=lambda k=k: ns(x=vel.get(k, 0.0), y=0.0, z=0.0)) for k in range(4)]
    sim.state = [{"alive": True, "pos": p, "tag": f"w{k}"} for k, p in
                 enumerate([(1.6, 0.0), (-1.6, 0.0), (1.5, 0.6), (6.0, 0.0)])]
    sim.poses = {7: (0.0, 0.0, 90.0, 3.0, 1.9, 0.85)}
    sim.dead_ids, sim.events = set(), []
    seen = {(1.6, 0.0), (1.5, 0.6)}
    sim.hidden = lambda x, y, occ: (x, y) not in seen
    vel[2] = 1.1                                              # walks on
    sim._wants = [(0, None, 1.0, 0.0, 1.3), (2, None, 1.0, 0.0, 1.3)]
    sim._kills(65.5)
    assert sim.dead_ids == {201}                              # out of sight: dead at once
    assert set(sim._suspect) == {0} and "vehicle 7" in sim.events[0][1]
    sim.poses = {}
    sim._kills(65.6)
    sim._kills(66.3)
    assert 200 not in sim.dead_ids
    sim._kills(66.7)
    assert 200 in sim.dead_ids and not sim._suspect          # stood still 1 s told to walk: dead


def _square_wall(x0=0.0, y0=0.0, x1=10.0, y1=10.0):
    shapely = pytest.importorskip("shapely")
    from shapely.geometry import Polygon
    from coupledcarla import walkerspace
    return walkerspace.RoadWall([shapely.make_valid(Polygon([(x0, y0), (x1, y0), (x1, y1), (x0, y1)]))], flip=False)


def test_a_walker_does_not_cut_a_building_corner_on_to_its_next_point():
    """twin_salamanca 2026-12-19: the corner point of a walk round a block counted as reached 0.8 m before it, and
    the straight walk on to the next kerb point passed 0.1 m off the building's corner: three walkers pressed into it
    3-6 s. _cuts holds such a walker on to the corner point first."""
    import types
    sim = cp.CrowdSim.__new__(cp.CrowdSim)
    sim.walls = _square_wall()                    # a building 0..10 x 0..10 (CARLA x, y)
    route = [("walk", [(10.6, 10.6), (8.0, 10.5)], 0.0, False)]
    st = {"leg": 0, "pt": 0, "route": route}
    loc = types.SimpleNamespace(x=10.5, y=9.9)    # 0.71 m from the corner point, short of the corner
    assert sim._cuts(st, "walk", route[0][1], loc)
    loc = types.SimpleNamespace(x=10.6, y=10.5)   # at the corner point: the way on keeps off the building
    assert not sim._cuts(st, "walk", route[0][1], loc)
    st2 = {"leg": 0, "pt": 0, "route": [("walk", [(10.6, 10.6)], 0.0, False), ("walk", [(8.0, 10.5)], 0.0, False)]}
    assert sim._cuts(st2, "walk", st2["route"][0][1], types.SimpleNamespace(x=10.5, y=9.9))   # the next leg's point
    door = {"leg": 0, "pt": 0, "route": [("walk", [(10.6, 10.6), (9.9, 5.0)], 0.0, False)]}
    assert not sim._cuts(door, "walk", door["route"][0][1], types.SimpleNamespace(x=10.5, y=9.9))  # into a door
    sim.walls = None
    assert not sim._cuts(st, "walk", route[0][1], types.SimpleNamespace(x=10.5, y=9.9))


def test_walks_into_a_facade_are_turned_along_it_and_arcades_are_free():
    """CrowdSim's building wall: a walk that brings a walker closer than FACADE_M to a footprint is turned along it
    (RoadWall.wall), its wall side goes to the avoidance; a walker in a footprint (an arcade) or bound for a door
    walks as it was."""
    sim = cp.CrowdSim.__new__(cp.CrowdSim)
    sim.walls = _square_wall()
    sim.state = [{"pos": (5.0, 10.65), "target": (9.0, 10.45)},     # beside the north facade, heading along it
                 {"pos": (5.0, 9.0), "target": (5.0, 4.0)},         # in the footprint (an arcade)
                 {"pos": (5.0, 11.0), "target": (5.0, 10.1)}]       # to a door in the facade
    wants = [(0, None, 0.6, -0.8, 1.3), (1, None, 0.0, -1.0, 1.3), (2, None, 0.0, -1.0, 1.3)]
    sides, free = sim._facades(wants)
    assert sides[0] is not None and sides[0][1] < -0.9 and sides[1] is None
    assert free == [False, True, True]
    out = sim.walls.wall([((0.6, -0.8), 1.3), ((0.0, -1.0), 1.3), ((0.0, -1.0), 1.3)],
                         [st["pos"] for st in sim.state], free, margin=sim.FACADE_M)
    (dx, dy), sp = out[0]
    assert dy > -1e-6 and dx > 0.9 and sp > 0.5         # along the facade, not into it
    assert out[1] == ((0.0, -1.0), 1.3) and out[2] == ((0.0, -1.0), 1.3)


def test_scenery_props_are_bodies_the_crowd_walks_round(tmp_path):
    """The released twin_salamanca (2026-12-19): the kerb line ran through a CarlaCola vending machine on the plaza
    and a walker pushed into it 9.4 s in view. scenery_props gives the crowd the scenery's furniture (its mesh's box
    as discs), posts and trunks: bodies in its avoidance, and route points on them given up."""
    cola = "/Game/Carla/Static/Static/00_LegacyAssets/SM_CarlaCola.SM_CarlaCola"
    lamp = "/Game/Carla/Static/Static/SM_StreetLight03.SM_StreetLight03"
    (tmp_path / "scenery.json").write_text(json.dumps({
        "meshes": [cola, lamp],
        "items": [[0, 164.56, 242.77, 784.95, 109.9, 1.0, "furniture"], [1, 150.0, 240.0, 0.0, 0.0, 1.0, "lamp"],
                  [0, 100.0, 100.0, 0.0, 0.0, 1.0, "roof"], [1, 120.0, 240.0, 0.0, 0.0, 1.256, "tree"]]}))
    props = cp.scenery_props(tmp_path)
    # a trunk at its item's scale (twin_drones 2026-12-20: a walker stood 0.65 m from a 1.26x tree for 25 s)
    assert (120.0, 240.0, cp.POLE_KINDS["tree"] * 1.256) in props
    props = [p for p in props if p[0] != 120.0]
    cola_discs = [p for p in props if math.hypot(p[0] - 164.56, p[1] - 242.77) < 1.0]
    assert len(cola_discs) == 2 and all(0.4 < p[2] < 0.5 for p in cola_discs)      # 0.88 x 1.10 m: two discs
    assert (150.0, 240.0, cp.POLE_KINDS["lamp"]) in props and len(props) == 3        # a roof is no prop
    sim = cp.CrowdSim.__new__(cp.CrowdSim)
    sim.held_spots, sim.participants, sim.crossings = [], [], None
    sim.set_props(props)
    assert sim._near_spot(164.6, 242.8) and not sim._near_spot(166.5, 242.8)
    sim.state = [{"alive": True, "pos": (163.0, 243.0), "vel": (0.0, 0.0), "follow": None, "radius": 0.25,
                  "plan": {}}]
    sim._leaders = set()
    bodies = [o for o in sim._others(crossings=False) if o[4] == -4]
    assert len(bodies) == 2                            # the vending machine; the lamp 13 m away is left out


def test_scenery_with_tilted_items_still_gives_the_crowd_its_props(tmp_path):
    """eindhoven_centre 2026-12-23: 3,788 of its scenery items end in their tilt [pitch, roll], which was read as the
    item's kind and raised: "no scenery props (TypeError)", and the walkers pressed into bus shelters, parked bikes
    and signs (11 s in one shelter)."""
    lamp = "/Game/Carla/Static/Static/SM_StreetLight03.SM_StreetLight03"
    (tmp_path / "scenery.json").write_text(json.dumps({"meshes": [lamp], "items": [
        [0, 1.0, 2.0, 0.0, 0.0, 1.0, "ground", [3.0, 1.5]], [0, 5.0, 2.0, 0.0, 0.0, 1.0, "surface", "a", [1.0, 0.0]],
        [0, 150.0, 240.0, 0.0, 0.0, 1.0, "lamp"], [0, 160.0, 240.0, 0.0, 0.0, 1.0, "lamp", [2.0, 0.0]], [0, 1.0]]}))
    r = cp.POLE_KINDS["lamp"]
    assert cp.scenery_props(tmp_path) == [(150.0, 240.0, r), (160.0, 240.0, r)]


def test_a_generated_map_s_building_meshes_are_walls(tmp_path):
    """eindhoven_centre 2026-12-23: a walker pressed into SM_Apt31_A 6 s in view; the crowd had no building wall there
    (OSM's outlines are none, see below). The meshes its scenery puts down are."""
    pytest.importorskip("shapely")
    dims = cp.mesh_dims()
    path = next(p for p in dims if p.endswith("SM_Apt31_A"))
    m, k = dims[path], 0.5
    (tmp_path / "scenery.json").write_text(json.dumps({"meshes": [path], "items": [
        [0, 100.0, 50.0, 0.0, 90.0, k, "building"], [0, 300.0, 50.0, 0.0, 0.0, k, "facade"]]}))
    (tmp_path / "buildings.json").write_text(json.dumps([{"p": [[0, 0], [9, 0], [9, 9], [0, 9]]}]))
    wall = cp.building_walls(tmp_path)
    # yaw 90: the mesh's x is CARLA's y, its y is -x
    cx, cy = 100.0 - m["off"][1] * k, 50.0 + m["off"][0] * k
    ex, ey = m["ext"][1] * k, m["ext"][0] * k
    d = wall.distance([(cx, cy), (cx + ex + 1.0, cy), (cx, cy - ey - 2.0), (4.0, 4.0)])
    assert d[0][0] == 0.0 and abs(d[1][0] - 1.0) < 1e-6 and abs(d[2][0] - 2.0) < 1e-6
    assert d[1][1] == pytest.approx(1.0) and d[2][2] == pytest.approx(-1.0)      # the ways off it
    assert d[3][0] > 20.0                                        # OSM's outline at the origin is no wall


def test_a_walker_whose_place_lies_behind_a_footprint_spawns_on_its_walk(monkeypatch):
    """twin_salamanca 2026-12-19: a walker's kerb place lay on the road side of a 0.3 m wide, 22 m long footprint and
    its walk on the other side; it slid along it its whole way, never reaching a point, and a car waiting for it
    touched it. A place the building wall cuts off from the walk's first point gives way to that point."""
    import sys
    monkeypatch.setitem(sys.modules, "carla", _fake_carla())
    seg = _street(n=9, width=8.0, crossings=(4,))
    plan = [{"seg": 0, "side": 0, "i": 2, "speed": 1.3, "legs": [("walk", 0, 0, 2, 6)]}]
    for wall, at in ((None, 5.0),                                          # its place (5, 0)
                     (_square_wall(6.0, -1.0, 6.3, 1.0), 7.5),             # a strip between it and (7.5, 0)
                     (_square_wall(4.0, 1.0, 9.0, 4.0), 5.0)):             # a building beside the way: no matter
        sim = cp.CrowdSim(_World(), None, [seg], plan, {}, log=lambda m: None, walls=wall)
        (w,) = sim.walkers
        assert (w.loc.x, w.loc.y) == (at, 0.0) and sim.state[0]["pos"] == (at, 0.0)


def test_two_walkers_planned_on_one_place_spawn_apart_along_the_walk(monkeypatch):
    """twin_salamanca 2026-12-19: a window's re-plan put a walker on a kerb sample another one stood on; spawned in
    one another, CARLA pushed one out through a thin footprint onto the road side. The second moves on along its walk
    to the first free spot; a member of a group keeps its place beside its leader."""
    import sys
    monkeypatch.setitem(sys.modules, "carla", _fake_carla())
    seg = _street(n=9, width=8.0, crossings=(4,))
    one = {"seg": 0, "side": 0, "i": 2, "speed": 1.3, "legs": [("walk", 0, 0, 2, 6)]}
    sim = cp.CrowdSim(_World(), None, [seg], [one, dict(one)], {}, log=lambda m: None)
    a, b = sim.walkers
    assert (a.loc.x, a.loc.y) == (5.0, 0.0)
    assert b.loc.y == 0.0 and 5.0 + cp.CrowdSim.SPAWN_CLEAR_M <= b.loc.x <= 7.5     # on along its walk to (7.5, 0)
    sim = cp.CrowdSim(_World(), None, [seg], [one, dict(one, xy=(5.0, 0.6), follow=(0, 0.6, 0.0))], {},
                      log=lambda m: None)
    assert (sim.walkers[1].loc.x, sim.walkers[1].loc.y) == (5.0, 0.6)


def test_nobody_starts_inside_a_building(monkeypatch):
    """twin_salamanca 2026-12-23: 3-4 of 110 walkers started 0.5-2.5 m inside a house with every seed and pressed
    against its walls from inside: friends placed beside a leader whose place had just been moved out of the facade."""
    import sys
    monkeypatch.setitem(sys.modules, "carla", _fake_carla())
    seg = _street(n=9, width=8.0, crossings=(4,))
    one = {"seg": 0, "side": 0, "i": 2, "speed": 1.3, "legs": [("walk", 0, 0, 2, 6)]}
    friends = [one] + [dict(one, follow=(0, 0.7, 0.0), group=3), dict(one, follow=(0, -0.7, 0.0), group=3)]
    for wall in (_square_wall(-5.0, 0.3, 40.0, 12.0), _square_wall(-5.0, -12.0, 40.0, -0.3),   # beside the kerb line
                 _square_wall(-5.0, -0.5, 40.0, 12.0), _square_wall(-5.0, -12.0, 40.0, 1.4),   # over it
                 _square_wall(3.0, -8.0, 7.2, 8.0)):                       # the place deep in a house, the walk not
        sim = cp.CrowdSim(_World(), None, [seg], [dict(w) for w in friends], {}, log=lambda m: None, walls=wall)
        at = [(w.loc.x, w.loc.y) for w in sim.walkers]
        assert len(at) == 3 and (wall.distance(at)[:, 0] > 0.3).all(), at
        assert min(math.dist(a, b) for i, a in enumerate(at) for b in at[:i]) > 0.5
    deep = _square_wall(-60.0, -60.0, 60.0, 60.0)                           # nowhere outdoors: not spawned
    sim = cp.CrowdSim(_World(), None, [seg], [dict(one)], {}, log=lambda m: None, walls=deep)
    assert not sim.walkers


def test_a_walker_not_yet_ticked_is_where_it_spawned_not_at_the_origin(monkeypatch):
    """Before CARLA's first tick a new walker reads 0, 0, 0: the crowd took it for standing at the map's origin, and
    the window's re-plan at the start put another walker on its place (twin_salamanca 2026-12-19)."""
    import sys
    monkeypatch.setitem(sys.modules, "carla", _fake_carla())
    seg = _street(n=9, width=8.0, crossings=(4,))
    one = {"seg": 0, "side": 0, "i": 2, "speed": 1.3, "legs": [("walk", 0, 0, 2, 6)]}
    sim = cp.CrowdSim(_World(), None, [seg], [one], {}, log=lambda m: None)
    (a,) = sim.walkers
    a.loc = _V()                                     # not ticked yet
    sim.step(0.0)
    assert sim.state[0]["pos"] == (5.0, 0.0) and not any(e[0] == "crowd_crosses" for e in sim.events)
    k = sim.add(dict(one))
    assert k == 1 and sim.state[1]["pos"][0] >= 5.0 + cp.CrowdSim.SPAWN_CLEAR_M


def test_building_walls_only_of_a_twin_s_own_footprints(tmp_path):
    """A twin's footprints (twin_buildings.json: its meshes are built from them) are walls for the kerb crowd; OSM
    outlines (buildings.json) reach over the pavement on most maps and are not (eindhoven_centre: 12 of 120 walkers
    stuck when they were)."""
    pytest.importorskip("shapely")
    import json
    ring = [[0.0, 0.0], [10.0, 0.0], [10.0, 10.0], [0.0, 10.0]]
    osm, twin = tmp_path / "osm", tmp_path / "twin"
    osm.mkdir(), twin.mkdir()
    (osm / "buildings.json").write_text(json.dumps([{"p": ring}]))
    (twin / "twin_buildings.json").write_text(json.dumps([{"p": ring}]))
    assert cp.building_walls(osm) is None
    wall = cp.building_walls(twin)
    d = wall.distance([(12.0, 5.0), (5.0, 5.0)])
    assert abs(d[0][0] - 2.0) < 1e-6 and d[1][0] == 0.0


def test_kerbs_in_a_building_are_no_pavement_unless_the_road_runs_through_it():
    """delft_centre_twin 2026-12-23: a tenth of the kerb samples lay in houses whose fronts stand at the road's edge
    (no pull towards the road brings them out), and a walker roamed in one for 30 s."""
    east = _Edge("7", [_Lane([(0, -1.6), (100, -1.6)])])
    west = _Edge("-7", [_Lane([(100, 1.6), (0, 1.6)])])

    def walls(x0, y0):
        def near(x, y, margin=0.4):
            return x0 - margin < x < 70 + margin and y > y0 - margin
        near.inside = lambda x, y: near(x, y, 0.0)
        return near
    st = {}
    segs = cp.kerb_segments(_Net([east, west]), walls=walls(40, 3.4), stats=st)        # houses along the north side
    pts = [p for s in segs for k in (0, 1) if s.walkable[k] for p in s.sides[k]]
    assert pts and st["walled"] > 5 and not [p for p in pts if walls(40, 3.4).inside(*p)]
    segs = cp.kerb_segments(_Net([east, west]), walls=walls(40, -50.0))      # the road itself in it: a passage
    assert any(40 < p[0] < 70 for s in segs for p in s.sides[0])


def test_a_group_walks_in_a_line_and_spawns_clear_of_the_facade_on_a_narrow_pavement():
    """delft_canal 2026-12-23: two friends abreast on 1.6 m of pavement: the one at the road pushed the leader along
    the facade into the next house, and it walked on the spot there."""
    sim = cp.CrowdSim.__new__(cp.CrowdSim)
    sim.walls, sim.road = _square_wall(), _square_wall(-50.0, 11.6, 50.0, 15.0)      # facade y 10, carriageway y 11.6
    assert sim._narrow(5.0, 10.5) and not sim._narrow(5.0, 9.0)                # (in the footprint: an arcade)
    sim.road = _square_wall(-50.0, 13.0, 50.0, 15.0)
    assert not sim._narrow(5.0, 10.5)                                          # 3 m: room for two
    x, y = sim._out_of_wall(5.0, 9.9)
    assert x == pytest.approx(5.0) and y == pytest.approx(10.0 + sim.SPAWN_WALL_M, abs=0.02)
    assert sim._out_of_wall(5.0, 5.0)[1] == pytest.approx(10.0 + sim.SPAWN_WALL_M, abs=0.02) or \
        sim.walls.distance([sim._out_of_wall(5.0, 5.0)])[0, 0] > 0.4           # deep in: out of it all the same
    sim.road = _square_wall(-50.0, 6.0, 50.0, 8.0)
    assert sim._out_of_wall(5.0, 5.0) == (5.0, 5.0)                            # a passage: the road runs through too
    assert sim._out_of_wall(5.0, 11.0) == (5.0, 11.0)
    sim.walls = None
    assert sim._out_of_wall(5.0, 9.9) == (5.0, 9.9) and not sim._narrow(5.0, 10.5)


def test_a_walker_along_a_facade_drifts_to_the_middle_of_a_narrow_pavement():
    sim = cp.CrowdSim.__new__(cp.CrowdSim)
    sim.walls, sim.road = _square_wall(), _square_wall(-50.0, 11.6, 50.0, 15.0)      # facade y 10, carriageway y 11.6
    sim.state = [{"pos": (0.0, 10.18), "crossing": False, "target": (8.0, 10.18), "tgt_road": False}]
    wants = [(0, None, 1.0, 0.0, 1.1)]
    x, y = 0.0, 10.18
    for _ in range(100):                                    # 5 s of walking east
        sim.state[0]["pos"] = (x, y)
        ((dx, dy), sp), = sim._off_facade([((1.0, 0.0), 1.1)], wants, [False])
        assert abs(dx * dx + dy * dy - 1.0) < 1e-6 and sp == 1.1 and 0.0 <= dy <= sim.FACADE_OUT + 1e-6
        x, y = x + dx * sp * 0.05, y + dy * sp * 0.05
    assert 10.5 < y <= 10.61 and x > 5.0
    sim.state[0]["pos"] = (0.0, 10.18)
    assert sim._off_facade([((1.0, 0.0), 1.1)], wants, [True]) == [((1.0, 0.0), 1.1)]           # bound for a door
    assert sim._off_facade([((1.0, 0.0), 0.0)], wants, [False]) == [((1.0, 0.0), 0.0)]          # standing
    sim.walls = None
    assert sim._off_facade([((1.0, 0.0), 1.1)], wants, None) == [((1.0, 0.0), 1.1)]


def test_kerb_points_against_a_facade_move_to_the_middle_of_the_pavement():
    wall, road = _square_wall(), _square_wall(-50.0, 11.6, 50.0, 15.0)              # CARLA y: facade 10, lanes 11.6
    seg = cp.Segment("a", [(x, -10.18) for x in range(0, 10, 2)], [(x, -16.0) for x in range(0, 10, 2)], 2.0, [],
                     (False, False), "", [True, True])
    seg.sides[0][1] = (2, -5.0)                                                     # in the building: not ours
    skip = {tuple(seg.sides[0][4])}
    said = []
    assert cp.kerbs_off_facades([seg], road, wall, skip, said.append) == 3 and "3 kerb points" in said[0]
    ys = [-y for _x, y in seg.sides[0]]
    assert ys[0] == ys[2] == ys[3] == pytest.approx(10.6, abs=0.01) and ys[1] == 5.0 and ys[4] == 10.18
    assert all(y == -16.0 for _x, y in seg.sides[1])
    narrow = cp.Segment("b", [(x, -10.1) for x in range(5)], [(x, -16.0) for x in range(5)], 1.0, [],
                        (False, False), "", [True, True])
    cp.kerbs_off_facades([narrow], _square_wall(-50.0, 10.8, 50.0, 15.0), wall, (), said.append)
    assert -narrow.sides[0][0][1] == pytest.approx(10.4, abs=0.01)                  # 0.8 m: its middle
    assert cp.kerbs_off_facades([narrow], road, None) == 0


def test_walkers_get_past_the_posts_beside_the_kerb(monkeypatch):
    """2026-12-23 eindhoven_centre: once the crowd knew the posts, 19 of 56 walkers stood 12 s between a post and the
    kerb (told 0 m/s by their own steering) and were taken out. One walk of 40 m along the kerb, past lamp posts, a
    row of bollards and a bin, is walked at nearly the walker's pace, touching nothing and off the road."""
    import sys
    pytest.importorskip("shapely")
    from shapely.geometry import box
    from coupledcarla import walkerspace as ws
    monkeypatch.setitem(sys.modules, "carla", _fake_carla())
    road = ws.RoadWall([box(-20, 0.7, 220, 9.3)])                        # OpenDRIVE y = -CARLA y
    posts = [(12.0, 0.0, 0.12), (17.0, -0.15, 0.12), (22.0, 0.2, 0.2), (27.0, 0.0, 0.1), (28.5, 0.0, 0.1),
             (30.0, 0.0, 0.1), (35.0, 0.3, 0.35)]
    seg = _street(crossings=())
    for i, j, end in ((2, 20, 45.0), (18, 0, 5.0)):                     # the road on the left, then on the keep side
        plan = [{"seg": 0, "side": 0, "i": i, "speed": 1.3, "legs": [("walk", 0, 0, i, j)]}]
        sim = cp.CrowdSim(_World(), None, [seg], plan, {}, log=lambda m: None)
        sim.road = road
        sim.set_props(posts)
        (a,) = sim.walkers
        t, near, edge = 0.0, 9.0, 9.0
        while (a.loc.x - end) * (j - i) < 0.0 and t < 60.0:
            sim.step(t)
            if a.ctl is not None and a.ctl.speed > 0:
                d, v = a.ctl.direction, a.ctl.speed * 0.08
                a.loc = _V(a.loc.x + d.x * v, a.loc.y + d.y * v)
            near = min(near, min(math.hypot(a.loc.x - x, a.loc.y - y) - r for x, y, r in posts))
            edge = min(edge, float(road.distance([(a.loc.x, a.loc.y)])[0][0]))
            t += 0.08
        assert t < 40.0 / 1.3 * 1.35, (t, a.loc.x, a.loc.y)
        assert near > 0.25 and edge > 0.3, (near, edge)
        assert not any(e[0] in ("crowd_stuck", "crowd_blocked") for e in sim.events)


def test_a_walker_of_the_street_crowd_steps_over_an_edge_with_nothing_to_see(monkeypatch):
    """2026-12-24: on Lyon's and Salamanca's pavements walkers pushed 4 s against an edge no ray shows; every detour
    round it ends at the same edge. Against a wall, or behind somebody, no step."""
    import sys
    import types
    carla = _fake_carla()
    carla.Transform = lambda loc=None, rot=None: types.SimpleNamespace(location=loc, rotation=rot)
    monkeypatch.setitem(sys.modules, "carla", carla)

    class Edge(_World):
        wall = False

        def cast_ray(self, p, q):
            if abs(p.x - q.x) < 1e-6 and abs(p.y - q.y) < 1e-6:
                return [types.SimpleNamespace(location=_V(p.x, p.y, 0.0), label="Sidewalks")]
            hit = self.wall and (p.x - 6.0) * (q.x - 6.0) < 0
            return [types.SimpleNamespace(location=_V(6.0, p.y, p.z), label="Buildings")] if hit else []

    class Walker(_Actor):                       # CARLA holds it at x = 6 while it has physics
        physics = True

        def get_transform(self):
            return types.SimpleNamespace(location=self.loc, rotation=types.SimpleNamespace(pitch=0.0, yaw=0.0, roll=0.0))

        def set_transform(self, tf):
            self.loc = _V(tf.location.x, tf.location.y, tf.location.z)

        def set_simulate_physics(self, on):
            self.physics = on

        def destroy(self):
            pass

    for wall, ahead, over in ((False, False, True), (True, False, False), (False, True, False)):
        seg = _street(n=9, width=8.0)
        world = Edge()
        world.wall = wall
        world.try_spawn_actor = lambda bp, tf, w=world: w.walkers.append(
            Walker(_V(tf.location.x, tf.location.y, 0.92))) or w.walkers[-1]
        plan = [{"seg": 0, "side": 0, "i": 2, "speed": 1.4, "legs": [("walk", 0, 0, 2, 8)]}]
        sim = cp.CrowdSim(world, None, [seg], plan, {}, log=lambda m: None)
        (w,) = sim.walkers
        if ahead:
            monkeypatch.setattr(cp.CrowdSim, "_walker_ahead", lambda self, st, x, y, reach=1.5: True)
        t, last, jump, x0 = 0.0, None, 0.0, w.loc.x
        while t < 8.0:
            sim.step(t)
            if w.physics and w.ctl is not None and w.ctl.speed > 0:
                x = w.loc.x + w.ctl.direction.x * w.ctl.speed * 0.08
                y = w.loc.y + w.ctl.direction.y * w.ctl.speed * 0.08
                if not (w.loc.x < 6.0 <= x):
                    w.loc = _V(x, y, w.loc.z)
            jump = max(jump, abs(w.loc.x - last)) if last is not None else 0.0
            last, t = w.loc.x, t + 0.08
        assert (w.loc.x > 6.5) == over, (wall, ahead, x0, w.loc.x)
        assert any(e[0] == "crowd_edge" for e in sim.events) == over and w.physics
        assert jump < 0.2                                            # a step, not a jump


def test_a_held_walker_of_the_street_crowd_goes_round_what_it_sees_without_pushing_again(monkeypatch):
    """Lyon 2026-12-25: along a facade standing out over the pavement a walker went aside for a second and back into
    the wall, 20 s long. It now looks again before it turns back (geo.free_turn)."""
    import sys
    import types
    carla = _fake_carla()
    monkeypatch.setitem(sys.modules, "carla", carla)

    class Bench(_World):                                         # x 6-7, y from -9 to 0.6 beside its line
        def cast_ray(self, p, q):
            if abs(p.x - q.x) < 1e-6 and abs(p.y - q.y) < 1e-6:
                return [types.SimpleNamespace(location=_V(p.x, p.y, 0.0), label="Sidewalks")]
            n, was = 60, True                                    # (a ray that starts inside a mesh does not hit it)
            for k in range(n + 1):
                x, y = p.x + (q.x - p.x) * k / n, p.y + (q.y - p.y) * k / n
                inside = 6.0 <= x <= 7.0 and y0 - 9.0 <= y <= y0 + 0.6
                if inside and not was:
                    return [types.SimpleNamespace(location=_V(x, y, p.z), label="Static")]
                was = inside
            return []

    class Walker(_Actor):
        def destroy(self):
            pass
    world = Bench()
    world.try_spawn_actor = lambda bp, tf: world.walkers.append(
        Walker(_V(tf.location.x, tf.location.y, 0.92))) or world.walkers[-1]
    plan = [{"seg": 0, "side": 0, "i": 2, "speed": 1.4, "legs": [("walk", 0, 0, 2, 8)]}]
    sim = cp.CrowdSim(world, None, [_street(n=9, width=8.0)], plan, {}, log=lambda m: None)
    (w,) = sim.walkers
    y0, t, held = w.loc.y, 0.0, 0.0
    while t < 14.0 and w.loc.x < 8.0:
        sim.step(t)
        if w.ctl is not None and w.ctl.speed > 0:
            x = w.loc.x + w.ctl.direction.x * w.ctl.speed * 0.08
            y = w.loc.y + w.ctl.direction.y * w.ctl.speed * 0.08
            inside = lambda a, b: 5.75 <= a <= 7.25 and y0 - 9.25 <= b <= y0 + 0.85  # noqa: E731
            if inside(x, y):                                     # it slides along it
                held += 0.08
                x, y = (w.loc.x, y) if not inside(w.loc.x, y) else (w.loc.x, w.loc.y)
            w.loc = _V(x, y, w.loc.z)
        t += 0.08
    assert w.loc.x >= 8.0 and held < 2.5, (w.loc.x, w.loc.y - y0, t, held)


def test_a_walker_that_sees_no_way_round_turns_back_at_once(monkeypatch):
    """Town10 2026-12-25: at the end panel of a bus shelter a walker tried fixed angles for 5 s in view."""
    import sys
    import types
    monkeypatch.setitem(sys.modules, "carla", _fake_carla())
    sim = cp.CrowdSim.__new__(cp.CrowdSim)
    sim.keep_left, sim.detours, sim.events = False, 0, []
    sim._walker_ahead = lambda *a, **k: False
    sim._edge = lambda *a: False
    sim._held_spot = lambda *a: None

    def blind(labels):
        def cast(p, q):
            if abs(p.x - q.x) < 1e-6 and abs(p.y - q.y) < 1e-6:
                return [types.SimpleNamespace(location=_V(p.x, p.y, 0.0), label="Sidewalks")]
            return [types.SimpleNamespace(location=_V((p.x + q.x) / 2, (p.y + q.y) / 2, p.z), label=k) for k in labels]
        sim.world = types.SimpleNamespace(cast_ray=cast)
        st = {"pos": (0.0, 0.0), "z": 0.92, "cmd": 1.3, "dir": (1.0, 0.0), "tag": "crowd"}
        for k in range(40):
            sim._feel(st, 1.0, 0.0, 1.3, 0.08 * k)
            if st.get("hopeless") or st.get("detour"):
                break
        return st
    # a way that only looks free: it does not push on it for LOOKS looks, but tries others (Shibuya 2026-12-25, 4 s)
    sim._look = lambda st, ex, ey, side=0.0: 30.0
    sim.world = types.SimpleNamespace(cast_ray=lambda p, q: [])
    st, ways = {"pos": (0.0, 0.0), "z": 0.92, "cmd": 1.3, "dir": (1.0, 0.0), "tag": "crowd"}, []
    for k in range(60):
        d = sim._feel(st, 1.0, 0.0, 1.3, 0.08 * k)
        ways.append(round(math.degrees(math.atan2(d[1], d[0]))))
    assert ways.count(30) * 0.08 < 1.0 and len(set(ways)) >= 3, ways
    del sim._look
    st = blind(["Static"])                                        # shut in on every side
    assert st.get("hopeless") and st.get("detour") is None
    assert not blind([]).get("hopeless")
