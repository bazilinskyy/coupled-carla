"""coupledcarla/stillpeople.py: pedestrians and cyclists in a realism render, as a trial would have them (no server:
pure sites, counts and plans, and the CARLA side against a stand-in)."""
import math
import random
import sys
import types
from pathlib import Path

import numpy as np
import pytest

from coupledcarla import bikeriders, stillpeople as SP
from coupledcarla.crowdpeds import Segment

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "tools"))


def street(length=120.0, half=5.0, walkable=(True, True)):
    """A straight street along net +x from x = 0: kerbs at net y = +half (side 0) and -half (side 1)."""
    xs = np.arange(0.0, length + 1e-6, SP.STEP_M)
    return Segment("s", [(x, half) for x in xs], [(x, -half) for x in xs], SP.STEP_M, walkable=walkable)


def sites_of(seg, att=None):
    att = att or [[[1.0] * seg.n, [1.0] * seg.n]]
    return SP.walker_sites([seg], att)


class StubRates:
    def __init__(self, wpk=14.0, persons=1.0, bikes=1.0, bpm=1.0, ratio=0.1):
        self.wpk, self.f, self.bpm, self.ratio = wpk, {"persons": persons, "bicycles": bikes}, bpm, ratio
        self.asked = []

    def at(self, night):
        self.asked.append(night)
        return {"walkers_per_km": self.wpk * (0.3 if night else 1.0), "speed": (1.3, 0.2), "country": "NLD",
                "bicycles_per_min": self.bpm, "bikes_per_motor": self.ratio, "world_persons": 17.2}

    def place_type(self, lat, lon):
        return "urban", dict(self.f)


def test_in_view_keeps_the_near_field_free_and_the_back_out():
    xy = np.array([[10.0, 0.0], [2.0, 0.0], [-10.0, 0.0], [10.0, 15.0], [70.0, 0.0], [20.0, -19.0]])
    m = SP.in_view(xy, (0.0, 0.0), 0.0, 90.0)
    assert m.tolist() == [True, False, False, False, False, True]     # 43.5 deg inside 45 + 8
    # the camera's yaw turns the view: looking south (CARLA yaw 90 = +y)
    assert SP.in_view(np.array([[0.0, 20.0], [20.0, 0.0]]), (0.0, 0.0), 90.0, 60.0).tolist() == [True, False]


def test_walker_sites_run_along_the_kerb_away_from_the_road():
    seg = street(walkable=(True, False))      # side 1 lies on a carriageway: nobody there
    s = sites_of(seg)
    assert len(s["xy"]) == seg.n
    assert np.allclose(s["xy"][:, 1], -5.0)                  # net y +5 -> CARLA y -5
    assert np.allclose(s["yaw"], 0.0)                        # along net +x = CARLA yaw 0
    assert np.allclose(s["away"], [0.0, -1.0])               # away from the road: further to CARLA -y
    assert np.allclose(s["w"], 1.0)


def test_weights_are_relative_to_the_maps_average_kerb():
    seg = street()
    att = [[[3.0] * seg.n, [1.0] * seg.n]]
    s = SP.walker_sites([seg], att)
    assert s["w"].mean() == pytest.approx(1.0)
    assert s["w"][0] == pytest.approx(1.5) and s["w"][-1] == pytest.approx(0.5)


def test_expected_walkers_is_the_crowds_density_times_the_kerb_in_view():
    s = sites_of(street())
    cam = (0.0, 0.0)
    m = SP.in_view(s["xy"], cam, 0.0, 90.0)
    n = int(m.sum())
    assert 30 < n < 48                                       # both kerbs from about 5 m to 60 m
    e = SP.expected_walkers(s, m, 14.0)
    assert e == pytest.approx(14.0 * n * SP.STEP_M / 1000.0)
    assert SP.expected_walkers(s, m, 14.0, local=2.5) == pytest.approx(2.5 * e)
    assert SP.expected_walkers(s, SP.in_view(s["xy"], cam, 180.0, 90.0), 14.0) == 0.0     # looking away


def test_poisson_mean():
    rng = random.Random(3)
    for lam in (0.4, 3.0, 25.0, 90.0):
        got = np.mean([SP.poisson(lam, rng) for _ in range(4000)])
        assert got == pytest.approx(lam, rel=0.06)
    assert SP.poisson(0.0, rng) == 0


def test_bikes_per_km_is_the_bike_windows_floor():
    # traffic.py: _bikes_per_route_km = 2 x 14 x CROWD bicycles per minute / world persons per minute x bicycles factor
    assert SP.bikes_per_km(2.0, 17.2, 2.5) == pytest.approx(2 * 14.0 * 2.0 / 17.2 * 2.5)


def _net(extra=None):
    """A two-way road (e1 east, -e1 west, 3.2 m lanes, 3.2 m apart) and a cycle track (t1) along net +x."""
    class Lane:
        def __init__(self, idx, shape, allow, width=3.2):
            self.idx, self.shape, self.allow, self.width = idx, shape, allow, width

        def allows(self, c):
            return c in self.allow

        def getIndex(self):
            return self.idx

        def getShape(self):
            return self.shape

        def getWidth(self):
            return self.width

    class Edge:
        def __init__(self, eid, lanes):
            self.eid, self.lanes = eid, lanes

        def getID(self):
            return self.eid

        def getLanes(self):
            return self.lanes

        def getFunction(self):
            return ""
    both = {"passenger", "bicycle", "bus"}
    edges = [Edge("e1", [Lane(0, [(0.0, 0.0), (100.0, 0.0)], both)]),
             Edge("-e1", [Lane(0, [(100.0, 3.2), (0.0, 3.2)], both)]),
             Edge("t1", [Lane(0, [(0.0, -6.0), (100.0, -6.0)], {"bicycle"}, 2.0)]),
             Edge("c1", [Lane(0, [(0.0, 50.0), (100.0, 50.0)], {"passenger"})])]     # no bikes allowed
    if extra:
        edges = [Edge(eid, [Lane(i, [(0.0, y), (100.0, y)], allow) for i, y, allow in lanes]) for eid, lanes in extra]
    return types.SimpleNamespace(getEdges=lambda: edges)


def test_bike_sites_ride_the_outer_edge_of_their_lane_their_way():
    b = SP.bike_sites(_net())
    assert len(b["xy"]) == 60                                 # 20 samples on each of e1, -e1, t1; none on c1
    east = b["road"] & (b["yaw"] == 0.0)
    west = b["road"] & (np.abs(b["yaw"]) == 180.0)
    assert east.sum() == 20 and west.sum() == 20
    # e1 runs east: its outer edge is south (net y < 0, CARLA y > 0), 0.7 m inside the lane's edge
    assert np.allclose(b["xy"][east, 1], 1.6 - 0.7)
    # -e1 runs west at net y 3.2: its outer edge is north (net y 3.2 + 0.9 -> CARLA -4.1)
    assert np.allclose(b["xy"][west, 1], -(3.2 + 0.9))
    track = b["only"]
    assert track.sum() == 20 and np.allclose(b["xy"][track, 1], 6.0)   # a cycle track: its middle


def test_bike_sites_keep_off_the_sidewalk_lane_side_of_a_road_and_take_the_nets_offset():
    # map.net.xml's roads from OpenDRIVE: lane 0 a sidewalk (pedestrians only), lane 1 the outer driving lane
    walk, car = {"pedestrian"}, {"passenger", "bicycle"}
    net = _net(extra=[("w1", [(0, -30.0, walk), (1, -27.0, car), (2, -23.8, {"passenger"})]),   # inner lane north
                      ("w2", [(0, -40.0, walk), (1, -37.0, car)])])                         # one-way, sidewalk south
    b = SP.bike_sites(net)
    assert np.allclose(sorted(set(np.round(b["xy"][:, 1], 3))), [27.9, 37.9])    # 0.9 m towards the sidewalk side
    moved = SP.bike_sites(net, offset=(10.0, 5.0))       # CARLA x = x - 10, CARLA y = -(y - 5)
    assert np.allclose(moved["xy"][:, 0], b["xy"][:, 0] - 10.0)
    assert np.allclose(moved["xy"][:, 1], b["xy"][:, 1] + 5.0)


def test_expected_bikes_per_km_of_road_and_per_motor_vehicle():
    b = SP.bike_sites(_net())
    road = b["road"].copy()
    m = road & (b["yaw"] == 0.0)          # 100 m of one way of the road in view
    assert SP.expected_bikes(b, m, 10.0) == pytest.approx(10.0 / 2 * 0.1)
    assert SP.expected_bikes(b, m, 10.0, ratio=0.5, motors=4) == pytest.approx(2.0)
    assert SP.expected_bikes(b, b["only"], 10.0) == pytest.approx(10.0 / 2 * 0.1)    # a track alone counts itself


def test_plan_view_is_the_same_for_a_view_every_round_and_respects_the_view():
    s = sites_of(street(400.0))
    b = SP.bike_sites(_net())
    r = StubRates(wpk=140.0, bpm=8.0)
    cam, yaw, fov = (0.0, 0.0), 0.0, 90.0
    a = SP.plan_view(s, b, r, "v1", cam, yaw, fov, "2024-06-01 14:00", seed=1)
    again = SP.plan_view(s, b, r, "v1", cam, yaw, fov, "2024-06-01 14:00", seed=1)
    other = SP.plan_view(s, b, r, "v2", cam, yaw, fov, "2024-06-01 14:00", seed=1)
    assert a == again and a["walkers"] != other["walkers"]
    assert a["walkers"] and a["bikes"]
    xy = np.array([[w["x"], w["y"]] for w in a["walkers"]])
    d = np.hypot(xy[:, 0], xy[:, 1])
    assert d.min() >= SP.NEAR_M and d.max() <= SP.FAR_M + 3.0      # members up to 2 m behind a leader
    assert len(a["walkers"]) <= SP.MAX_WALKERS
    assert all(w["speed"] == 0.0 or 0.5 < w["speed"] < 2.5 for w in a["walkers"])
    assert any(w["speed"] == 0.0 for w in a["walkers"]) and any(w["speed"] > 0 for w in a["walkers"])
    # night: CROWD's night rates (fewer); scale 0: nobody
    night = SP.plan_view(s, b, r, "v1", cam, yaw, fov, "2024-06-01 23:00", seed=1)
    assert night["expected_walkers"] == pytest.approx(0.3 * a["expected_walkers"])
    none = SP.plan_view(s, b, r, "v1", cam, yaw, fov, "2024-06-01 14:00", seed=1, scale=0.0)
    assert none["walkers"] == [] and none["bikes"] == []
    walkers_only = SP.plan_view(s, b, r, "v1", cam, yaw, fov, "2024-06-01 14:00", seed=1, bike_scale=0.0)
    assert walkers_only["walkers"] == a["walkers"] and walkers_only["bikes"] == []


def test_mean_people_follow_the_expectation():
    s = sites_of(street(400.0))
    r = StubRates(wpk=14.0, persons=2.0)
    got, exp = [], None
    for k in range(300):
        p = SP.plan_view(s, None, r, f"v{k}", (0.0, 0.0), 0.0, 90.0)
        got.append(len(p["walkers"]))
        exp = p["expected_walkers"]
    assert 1.5 < exp < 4.5
    assert np.mean(got) == pytest.approx(exp, rel=0.2)


def test_group_members_stand_beside_their_leader_on_the_pavement():
    s = sites_of(street(400.0))
    m = SP.in_view(s["xy"], (0.0, 0.0), 0.0, 90.0)
    rng = random.Random(5)
    plan = SP.plan_walkers(s, m, 30, rng)
    units = {}
    for w in plan:
        units.setdefault(w["unit"], []).append(w)
    groups = [u for u in units.values() if len(u) > 1]
    assert groups
    for u in groups:
        lead = u[0]
        for w in u[1:]:
            assert math.hypot(w["x"] - lead["x"], w["y"] - lead["y"]) <= 2.2
            assert abs(w["y"]) >= 5.0 - 1e-6       # beside the leader away from the road (|y| grows), never onto it
    leaders = [u[0] for u in units.values()]
    for i, a in enumerate(leaders):
        for b in leaders[i + 1:]:
            assert math.hypot(a["x"] - b["x"], a["y"] - b["y"]) >= SP.UNIT_GAP_M - 1e-6


def test_rates_from_the_places_data():
    # CROWD's rates for a Dutch map: walkers per km of kerb around the crowd's 14, fewer at night; bikes per minute
    r = SP.Rates({"city": {"country": "NLD"}, "map": {}, "traffic": {}}, Path("/nonexistent"),
                 [51.436, 5.47, 51.45, 5.493], log=lambda m: None, fetch_landuse=False)
    day, night = r.at(False), r.at(True)
    assert 3.5 <= day["walkers_per_km"] <= 56.0
    assert night["walkers_per_km"] < day["walkers_per_km"]
    assert day["bicycles_per_min"] > 0 and day["bikes_per_motor"] > 0
    assert r.place_type(51.44, 5.48)[0] == "urban"           # no landuse.json: the city's rates
    assert SP.is_night("2024-06-01 23:10") and not SP.is_night("2024-06-01 12:00") and not SP.is_night("")


# --- the CARLA side, against a stand-in -----------------------------------------------------------------------------

def fake_carla(refuse=()):
    c = types.ModuleType("carla")

    class Location:
        def __init__(self, x=0.0, y=0.0, z=0.0):
            self.x, self.y, self.z = x, y, z

    class Rotation:
        def __init__(self, pitch=0.0, yaw=0.0, roll=0.0):
            self.pitch, self.yaw, self.roll = pitch, yaw, roll

    class Transform:
        def __init__(self, location=None, rotation=None):
            self.location, self.rotation = location or Location(), rotation or Rotation()

    class Spawn:
        def __init__(self, bp, tf):
            self.bp, self.tf, self.after = bp, tf, None

        def then(self, other):
            self.after = other
            return self

    class Attr:
        def __init__(self, v):
            self.v, self.recommended_values = v, ["1,2,3"]

        def as_int(self):
            return int(self.v)

        def as_str(self):
            return str(self.v)

    class BP:
        def __init__(self, id_, attrs=None):
            self.id, self.attrs = id_, dict(attrs or {})

        def has_attribute(self, k):
            return k in self.attrs or k == "role_name"

        def get_attribute(self, k):
            return Attr(self.attrs[k])

        def set_attribute(self, k, v):
            self.attrs[k] = v

    walkers = [BP(f"walker.pedestrian.{i:04d}") for i in range(1, 6)]
    bikes = [BP("vehicle.gazelle.omafiets", {"number_of_wheels": 2, "base_type": "bicycle"}),
             BP("vehicle.tesla.model3", {"number_of_wheels": 4, "base_type": "car"})]

    class Lib:
        def __iter__(self):
            return iter(list(walkers) + list(bikes))

        def filter(self, pat):
            if pat.startswith("walker"):
                return list(walkers)
            if pat == "vehicle.*":
                return list(bikes)
            return [b for b in bikes if b.id == pat]

    class Map:
        def get_waypoint(self, loc, project_to_road=True, lane_type=None):
            return types.SimpleNamespace(transform=Transform(Location(loc.x, loc.y, 10.0)))

    class Result:
        def __init__(self, aid, error=""):
            self.actor_id, self.error = aid, error

    class Client:
        def __init__(self):
            self.batches, self.next = [], 100

        def apply_batch_sync(self, cmds, sync=False):
            self.batches.append(cmds)
            out = []
            for cmd in cmds:
                if isinstance(cmd, Spawn):
                    self.next += 1
                    out.append(Result(self.next, "collision" if self.next in refuse else ""))
                else:
                    out.append(Result(0))
            return out

    class World:
        def __init__(self):
            self.rays = 0

        def get_map(self):
            return Map()

        def get_blueprint_library(self):
            return Lib()

        def cast_ray(self, a, b):      # the level's pavement 0.2 m above the lane there
            self.rays += 1
            return [types.SimpleNamespace(location=Location(a.x, a.y, 10.2), label="CityObjectLabel.Sidewalks")]

    c.Location, c.Rotation, c.Transform = Location, Rotation, Transform
    c.Vector3D = lambda x=0.0, y=0.0, z=0.0: (x, y, z)
    c.WalkerControl = lambda direction, speed: ("control", direction, speed)
    c.LaneType = types.SimpleNamespace(Any=0)
    c.command = types.SimpleNamespace(SpawnActor=Spawn, SetSimulatePhysics=lambda a, b: ("physics", b),
                                      FutureActor=None, ApplyWalkerControl=lambda i, ctl: ("walk", i, ctl),
                                      DestroyActor=lambda i: ("destroy", i))
    c.Client, c.World = Client, World
    return c


def _people(monkeypatch, refuse=(), rates=None, sites=None):
    from coupledcarla import liveries
    for k in ("_clean", "_asked", "_old"):            # what the fake server tells is gone after the test
        monkeypatch.setattr(liveries, k, getattr(liveries, k))
    carla = fake_carla(refuse)
    monkeypatch.setitem(sys.modules, "carla", carla)
    client, world = carla.Client(), carla.World()
    tc = {"map": {}, "traffic": {"walkers": {"looks": False}, "bike_types": {"vehicle.gazelle.omafiets": 1}}}
    if sites is None:
        sites = (sites_of(street(400.0)), SP.bike_sites(_net()))
    sp = SP.StillPeople(client, world, tc, Path("/nonexistent"), None, [0, 0, 1, 1], seed=1, log=lambda m: None,
                        sites=sites, rates=rates or StubRates(wpk=140.0, bpm=8.0), calibration="off")
    return carla, client, world, sp


def test_still_people_spawn_on_the_levels_ground_and_go_before_the_next_view(monkeypatch):
    carla, client, world, sp = _people(monkeypatch, refuse={102})
    cam = carla.Location(0.0, 0.0, 12.0)
    nw, nb = sp.place("v1", cam, 0.0, 90.0, "2024-06-01 14:00")
    plan = sp.last
    assert nb == len(plan["bikes"]) > 0
    assert nw == len([w for w in plan["walkers"]]) - 1          # actor 102 refused (a parked car there): skipped
    spawns = [c for c in client.batches[0]]
    assert all(c.tf.location.z == pytest.approx(11.2) for c in spawns)     # pavement 10.2 + 1 m (capsule)
    assert all(c.bp.id.startswith("walker.pedestrian.") for c in spawns)
    walking = [c for b in client.batches for c in b if isinstance(c, tuple) and c[0] == "walk"]
    assert walking and all(c[1] != 102 for c in walking)
    bikes = client.batches[2]
    assert all(c.bp.id == "vehicle.gazelle.omafiets" and c.after == ("physics", False) for c in bikes)
    assert all(c.tf.location.z == pytest.approx(10.25) for c in bikes)
    ids = sp.loaded["walkers"] + sp.loaded["bikes"]
    sp.place("v2", cam, 0.0, 90.0)                               # the first view's people removed first
    gone = [c[1] for c in client.batches[3]]
    assert all(c[0] == "destroy" for c in client.batches[3]) and sorted(gone) == sorted(ids)
    assert 102 not in gone


def test_still_people_fail_soft(monkeypatch):
    carla, client, world, sp = _people(monkeypatch)

    def broken(*a):
        raise RuntimeError("time-out")
    world.cast_ray = broken
    sp.cmap.get_waypoint = broken
    assert sp.place("v1", carla.Location(0, 0, 2), 0.0, 90.0) == (0, 0)      # no ground anywhere: nobody, no error

    class BadRates(StubRates):
        def at(self, night):
            raise ValueError("no table")
    carla, client, world, sp = _people(monkeypatch, rates=BadRates())
    assert sp.place("v1", carla.Location(0, 0, 2), 0.0, 90.0) == (0, 0)
    carla, client, world, sp = _people(monkeypatch, sites=(None, None))     # a map without kerbs or bike lanes
    assert sp.place("v1", carla.Location(0, 0, 2), 0.0, 90.0) == (0, 0)


def test_top_down_renders_stay_without_people():
    import realism_score as S
    assert S.street_only(["--profile", "Dashcam", "--people", "--people-scale", "1.5", "--season", "photo"]) == \
        ["--profile", "Dashcam", "--season", "photo"]
    assert S.street_only(["--people-scale=2", "--no-people"]) == []


def test_render_writes_the_people_of_each_view(tmp_path, monkeypatch):
    pytest.importorskip("sumolib")
    import test_realism_render as TR
    carla = TR.fake_carla()
    monkeypatch.setitem(sys.modules, "carla", carla)
    T, R, out, args = TR._render_setup(tmp_path, monkeypatch, carla)
    calls = []

    class Fake:
        def __init__(self, client, world, tc, mdir, net, bbox, seed, scale, log=None, bike_scale=1.0, **kw):
            # **kw: StillPeople's later options (calibration, clustered, ...)
            self.loaded, self.last, self.scale = {"walkers": [], "bikes": []}, {}, (scale, bike_scale)
            calls.append(("init", self.scale))

        def place(self, vid, loc, yaw, hfov, local_time, lat, lon, motors):
            calls.append((vid, round(hfov, 1), motors))
            self.last = {"expected_walkers": 2.345, "expected_bikes": 0.5}
            return 2, 1
    import coupledcarla.stillpeople as mod
    monkeypatch.setattr(mod, "StillPeople", Fake)
    args.people, args.people_scale, args.bike_scale = True, 1.5, 0.5
    T.cmd_render(args)
    import csv
    rows = list(csv.DictReader((out / "renders.csv").open()))
    assert [(r["walkers"], r["cyclists"], r["walkers_expected"]) for r in rows] == [("2", "1", "2.35")] * 2
    assert [c[0] for c in calls] == ["init", "v0", "v1"] and calls[0][1] == (1.5, 0.5)


def test_render_without_people_when_they_cannot_be_set_up(tmp_path, monkeypatch):
    pytest.importorskip("sumolib")
    import test_realism_render as TR
    carla = TR.fake_carla()          # its blueprint library has no filter(): StillPeople fails, the views render
    monkeypatch.setitem(sys.modules, "carla", carla)
    T, R, out, args = TR._render_setup(tmp_path, monkeypatch, carla)
    args.people = True
    T.cmd_render(args)
    import csv
    rows = list(csv.DictReader((out / "renders.csv").open()))
    assert [r["id"] for r in rows] == ["v0", "v1"] and {r["walkers"] for r in rows} == {"0"}


# --- round 76 (crowd76): visible kerb, calibration, clusters, dressing ---------------------------------------------

def _box(x0, y0, x1, y1):
    return (x0, y0, x1, y1, [(x0, y0), (x1, y0), (x1, y1), (x0, y1)], "b")


def test_walls_hide_what_is_behind_them_but_not_the_walker_at_the_facade():
    sight = SP.sight_of([_box(10.0, -5.0, 20.0, 5.0)])
    pts = np.array([[30.0, 0.0], [30.0, 20.0], [9.5, 0.0], [5.0, 0.0]])
    assert SP.visible(pts, (0.0, 0.0), sight).tolist() == [False, True, True, True]
    # standing inside a footprint (an arcade): its own walls do not block
    assert SP.visible(np.array([[30.0, 0.0]]), (15.0, 0.0), sight).tolist() == [True]
    assert SP.visible(pts, (0.0, 0.0), None).all() and SP.sight_of([]) is None


def test_hotspots_draw_cluster_centres():
    xy = np.array([[0.0, 0.0], [10.0, 0.0], [100.0, 0.0]])
    h = SP.hot_weights(xy, [(0.0, 1.0)])
    assert h[0] == pytest.approx(1 + SP.HOT_BOOST, rel=0.01) and h[0] > h[1] > h[2] == pytest.approx(1.0)
    assert SP.hot_weights(xy, []).tolist() == [1.0, 1.0, 1.0]


def test_expected_people_count_the_visible_kerb_times_the_calibration():
    s = sites_of(street(400.0))
    b = SP.bike_sites(_net())
    r = StubRates(wpk=140.0, bpm=8.0)
    cal = {"global": {"walkers": {"factor": 0.5}, "cyclists": {"factor": 0.25}}}
    base = SP.plan_view(s, b, r, "v1", (0.0, 0.0), 0.0, 90.0, "2024-06-01 14:00")
    got = SP.plan_view(s, b, r, "v1", (0.0, 0.0), 0.0, 90.0, "2024-06-01 14:00", cal=cal)
    assert got["expected_walkers"] == pytest.approx(0.5 * base["expected_walkers"])
    assert got["expected_bikes"] == pytest.approx(0.25 * base["expected_bikes"])
    assert got["people_factor"] == 0.5 and got["bike_factor"] == 0.25 and got["calibration"] == "global"
    # a building over the far half of the street's left kerb (y = +5): that kerb's far part is not seen
    wall = SP.sight_of([_box(30.0, 6.0, 80.0, 30.0), _box(30.0, 1.0, 31.0, 4.0)])
    hid = SP.plan_view(s, None, r, "v1", (0.0, 0.0), 0.0, 90.0, "2024-06-01 14:00", sight=wall)
    assert hid["visible_share"] < 1.0 and hid["expected_walkers"] < base["expected_walkers"]


def test_density_per_view_follows_the_calibrated_expectation():
    s = sites_of(street(400.0))
    r = StubRates(wpk=14.0, persons=2.0)
    cal = {"global": {"walkers": {"factor": 2.0}, "cyclists": {"factor": 1.0}}}
    got, exp = [], None
    for k in range(300):
        p = SP.plan_view(s, None, r, f"v{k}", (0.0, 0.0), 0.0, 90.0, cal=cal)
        got.append(len(p["walkers"]))
        exp = p["expected_walkers"]
    assert np.mean(got) == pytest.approx(exp, rel=0.15)


def _clark_evans(units, s, mask, rng):
    """Mean nearest-neighbour distance of units over that of as many random kerb samples in mask."""
    def nn(a):
        a = np.asarray(a, float)
        d = np.hypot(*(a[:, None, :] - a[None, :, :]).transpose(2, 0, 1))
        np.fill_diagonal(d, np.inf)
        return d.min(1).mean()
    idx = np.nonzero(mask)[0]
    base = np.mean([nn(s["xy"][rng.sample(list(idx), len(units))]) for _ in range(30)])
    return nn(units) / base


def test_walkers_cluster_instead_of_spreading_in_rows():
    s = sites_of(street(400.0))
    m = SP.in_view(s["xy"], (0.0, 0.0), 0.0, 90.0)
    ce = {True: [], False: []}
    on_grid = []
    for k in range(60):
        for clustered in (True, False):
            plan = SP.plan_walkers(s, m, 12, random.Random(k), clustered=clustered)
            units = [(w["x"], w["y"]) for i, w in enumerate(plan) if i == 0 or plan[i - 1]["unit"] != w["unit"]]
            if len(units) >= 4:
                ce[clustered].append(_clark_evans(units, s, m, random.Random(k)))
            if clustered:
                on_grid += [abs((x / SP.STEP_M) - round(x / SP.STEP_M)) < 0.01 for x, _ in units]
    assert np.median(ce[True]) < 0.8 < np.median(ce[False])
    assert np.mean(on_grid) < 0.2              # off the kerb samples' 2.5 m grid
    plan = SP.plan_walkers(s, m, 30, random.Random(1))
    lead = [w for i, w in enumerate(plan) if i == 0 or plan[i - 1]["unit"] != w["unit"]]
    assert min(math.hypot(a["x"] - b["x"], a["y"] - b["y"]) for i, a in enumerate(lead)
               for b in lead[i + 1:]) >= SP.UNIT_GAP_M - 1e-6


def test_bikes_none_twice_in_a_view_while_one_is_left():
    ids = sorted(bikeriders.STOCK_RIDER)
    for k in range(50):
        got = SP.pick_bikes(5, ids, random.Random(k))
        assert len(got) == 5 and len(set(got[:3])) == 3 and len(set(got[3:])) == 2
    assert SP.pick_bikes(2, [], random.Random(1)) == []


def test_dress_keeps_the_riders_outfits_out_and_repeats_none():
    from coupledcarla import walkerlooks as wl
    rows = [r for r in wl.catalogue() if r["carla"] == "1.0"]
    ents = wl.entries_for([{"id": r["blueprint"], "age": r["carla_age"], "gender": r["carla_gender"],
                            "wheelchair": r["wheelchair"] == "true"} for r in rows])[0]
    s = sites_of(street(400.0))
    m = SP.in_view(s["xy"], (0.0, 0.0), 0.0, 90.0)
    for k in range(40):
        plan = SP.plan_walkers(s, m, 7, random.Random(k))
        lk = wl.Looks(ents, wl.street("eindhoven"), seed=k)
        ids, view = SP.dress(plan, ["vehicle.gazelle.omafiets"], lk, random.Random(k), "2024-12-11 10:00", 51.4)
        assert len(ids) == len(plan) and all(ids)
        assert "walker.pedestrian.0048" not in ids          # the omafiets' rider wears 0048's jacket
        assert view.repeats() <= 1


def test_people_in_a_still_never_overlap_and_standing_groups_face_each_other():
    s = sites_of(street(400.0))
    m = SP.in_view(s["xy"], (0.0, 0.0), 0.0, 90.0)
    for seed in range(6):
        plan = SP.plan_walkers(s, m, 40, random.Random(seed))
        for i, a in enumerate(plan):
            for b in plan[i + 1:]:
                d = math.hypot(a["x"] - b["x"], a["y"] - b["y"])
                assert d >= (0.55 if a["unit"] == b["unit"] else SP.PERSON_GAP_M) - 1e-6
    spots = SP.member_spots(0.0, 5.0, (0.0, 1.0), (1.0, 0.0), 0.0, 3, True, random.Random(1))
    cx = sum(p[0] for p in spots) / 3
    cy = sum(p[1] for p in spots) / 3
    for x, y, yaw in spots:                  # each faces the circle's centre (within the jitter)
        want = math.degrees(math.atan2(cy - y, cx - x))
        assert abs((yaw - want + 180) % 360 - 180) < 25.0
        assert y >= 5.0 - 1e-6               # none on the road side of the leader's kerb spot
