"""The bike window (coupledcarla/bikewindow.py): the place's share of cyclists around the drivers. No SUMO, no CARLA:
a stand-in TraCI and actors."""
import math

from coupledcarla import bikewindow as bw
from coupledcarla.crowdwindow import RouteIndex


def test_settings_and_target():
    tc = {"traffic": {"_bikes_per_motor": 0.226, "bikes_per_hour": 900}, "participants": [{"role": "driver"}]}
    s = bw.settings(tc)
    assert s["enabled"] and s["ratio"] == 0.226
    assert not bw.settings({**tc, "participants": [{"role": "p", "kind": "pedestrian"}]})["enabled"]
    assert not bw.settings({"traffic": {"bikes_per_hour": 900}, "participants": [{"role": "driver"}]})["enabled"]
    off = {"traffic": {**tc["traffic"], "cycling": {"window": {"enabled": False}}}, "participants": tc["participants"]}
    assert not bw.settings(off)["enabled"]
    fixed = {"traffic": {"bikes_per_hour": 900, "cycling": {"window": {"ratio": 0.5}}}, "participants": [{}]}
    assert bw.settings(fixed)["ratio"] == 0.5 and bw.settings(fixed)["enabled"]
    assert bw.target(0.226, 20) == 5 and bw.target(0.226, 2) == 0 and bw.target(0.226, 3) == 1
    assert bw.target(None, 20) == 0


def _anchor_on_route():
    ri = RouteIndex([(0.0, 0.0), (400.0, 0.0)])
    return {"x": 0.0, "y": 0.0, "yaw": 0.0, "ri": ri, "s": 0.0}


def test_zones_along_a_route_and_around_a_car():
    cfg = dict(bw.DEFAULTS)
    an = _anchor_on_route()
    assert bw.in_zone(100.0, 20.0, an, cfg) and not bw.in_zone(100.0, 60.0, an, cfg)     # band 40 m
    assert bw.in_zone(-20.0, 0.0, an, cfg) and not bw.in_zone(-60.0, 0.0, an, cfg)       # 30 m behind
    assert not bw.in_zone(300.0, 0.0, an, cfg)                                            # beyond 250 m ahead
    assert bw.in_zone(150.0, 0.0, an, cfg, spawn=True) and not bw.in_zone(40.0, 0.0, an, cfg, spawn=True)
    free = {"x": 0.0, "y": 0.0, "yaw": 90.0, "ri": None}
    assert bw.in_zone(0.0, -120.0, free, cfg) and not bw.in_zone(0.0, -120.0, free, cfg, spawn=True)  # behind
    assert bw.in_zone(0.0, 120.0, free, cfg, spawn=True) and not bw.in_zone(0.0, 200.0, free, cfg)


def test_candidates_keep_away_from_viewers():
    cfg = dict(bw.DEFAULTS)
    lanes = [("a_0", "a", 0, 50.0, 100.0, 10.0, True), ("b_0", "b", 0, 50.0, 200.0, -10.0, False),
             ("c_0", "c", 0, 50.0, 30.0, 0.0, True), ("d_0", "d", 0, 50.0, 100.0, 90.0, True)]
    an = _anchor_on_route()
    assert bw.candidates(lanes, an, cfg) == [0, 1]
    assert bw.candidates(lanes, an, cfg, viewers=[(110.0, 0.0)]) == [1]      # a film camera stands there


class Actor:
    def __init__(self, x, y, yaw=0.0):
        self.x, self.y, self.yaw = x, y, yaw

    def get_transform(self):
        class L:
            pass
        tf, loc, rot = L(), L(), L()
        loc.x, loc.y, loc.z = self.x, self.y, 0.0
        rot.yaw = self.yaw
        tf.location, tf.rotation = loc, rot
        return tf


class FakeTraci:
    def __init__(self):
        self.vehicles, self.routes = {}, {}
        tr = self

        class Vehicle:
            @staticmethod
            def getIDList():
                return list(tr.vehicles)

            @staticmethod
            def add(vid, rid, typeID, departLane, departPos, departSpeed):
                tr.vehicles[vid] = {"route": tr.routes[rid], "type": typeID, "lane": departLane, "pos": departPos}

            @staticmethod
            def setColor(vid, c):
                tr.vehicles[vid]["color"] = c

            @staticmethod
            def getPosition(vid):
                return tr.vehicles[vid].get("xy", (100.0, 0.0))

            @staticmethod
            def remove(vid):
                tr.vehicles.pop(vid)

        class Route:
            @staticmethod
            def add(rid, edges):
                tr.routes[rid] = edges

        class Sim:
            @staticmethod
            def findRoute(a, b, t):
                class S:
                    edges = [a, "x", b]
                return S()
        self.vehicle, self.route, self.simulation = Vehicle, Route, Sim


def test_window_adds_bikes_to_the_place_share_and_takes_them_off():
    lanes = [(f"e{i}_0", f"e{i}", 0, 60.0, 80.0 + 20.0 * i, 15.0, i % 2 == 0) for i in range(8)] + \
            [("far_0", "far", 0, 60.0, 900.0, 0.0, True)]
    car = Actor(0.0, 0.0)
    poses = {i: (60.0 + 10 * i, 0.0) for i in range(20)}             # 20 motor vehicles ahead on the route
    ids = {i: f"car{i}" for i in range(20)}
    tr = FakeTraci()
    cfg = bw.settings({"traffic": {"_bikes_per_motor": 0.226, "bikes_per_hour": 900}, "participants": [{}]})
    w = bw.BikeWindow([{"actor": car, "route": lambda: [(0.0, 0.0), (400.0, 0.0)]}], lanes, cfg,
                      {"vehicle.gazelle.omafiets": 4, "vehicle.bh.crossbike": 1}, lambda: [], poses, lambda: ids,
                      log=lambda m: None, seed=3, traci=tr)
    w.step(0.0)
    assert len(tr.vehicles) == 4                                      # at most 4 a check
    w.step(1.0)                                                       # within check_s: nothing
    assert len(tr.vehicles) == 4
    w.step(2.0)
    assert len(tr.vehicles) == 5                                      # 0.226 x 20 -> 5 (none shown in CARLA yet)
    v = next(iter(tr.vehicles.values()))
    assert v["route"][0].startswith("e") and v["route"][-1] == "far" and v["type"].startswith("vehicle.")
    assert len(v["color"]) == 4
    # once shown in CARLA near the car, they count: no more are added
    for k, vid in enumerate(list(tr.vehicles)):
        poses[100 + k] = (120.0, 5.0)
        ids[100 + k] = vid
    w.step(4.0)
    assert len(tr.vehicles) == 5 and w.summary()["added"] == 5
    car.x = 2000.0                                                    # the car drives off: its bikes far behind go
    w.step(6.0)
    assert w.dropped == 5 and not any(k.startswith("bikewin") for k in tr.vehicles)
    assert math.isclose(w.summary()["ratio"], 0.226)


def test_a_failing_window_stops_quietly():
    msgs = []

    class Bad:
        def get_transform(self):
            raise ValueError("boom")
    w = bw.BikeWindow([{"actor": Bad(), "route": None}], [], dict(bw.DEFAULTS, ratio=0.2), {}, lambda: [], {},
                      lambda: {}, log=msgs.append, traci=FakeTraci())
    w.step(0.0)
    w.step(5.0)
    assert w.broken and len(msgs) == 1 and w.summary()["broken"]


def test_window_bikes_never_get_a_one_edge_route():
    """A bike whose lane has no way on is not added: SUMO took the TU/e take's off at the end of its 69 m one-edge
    route, 30 m in front of the car (2026-11-29)."""
    lanes = [(f"e{i}_0", f"e{i}", 0, 60.0, 80.0 + 20.0 * i, 15.0, True, 0.0) for i in range(8)] + \
            [("far_0", "far", 0, 60.0, 900.0, 0.0, True, 0.0)]
    tr = FakeTraci()

    class Sim:
        @staticmethod
        def findRoute(a, b, t):
            class S:
                edges = [a, "x", b] if a in ("e2", "e5") else []      # only two lanes lead anywhere
            return S()
    tr.simulation = Sim
    poses = {i: (60.0 + 10 * i, 0.0) for i in range(20)}
    ids = {i: f"car{i}" for i in range(20)}
    cfg = bw.settings({"traffic": {"_bikes_per_motor": 0.226, "bikes_per_hour": 900}, "participants": [{}]})
    w = bw.BikeWindow([{"actor": Actor(0.0, 0.0), "route": lambda: [(0.0, 0.0), (400.0, 0.0)]}], lanes, cfg,
                      {"vehicle.gazelle.omafiets": 1}, lambda: [], poses, lambda: ids, log=lambda m: None, seed=3,
                      traci=tr)
    for k in range(6):
        w.step(2.0 * k)
    assert tr.vehicles and all(len(v["route"]) >= 2 and v["route"][0] in ("e2", "e5") for v in tr.vehicles.values())


def test_the_near_field_gets_bikes_riding_along_the_route_from_where_nobody_sees():
    # lanes: along the route (yaw 0) behind and beside the car, one across it, one far ahead
    lanes = [("a_0", "a", 0, 60.0, -30.0, 15.0, True, 0.0), ("b_0", "b", 0, 60.0, 10.0, 25.0, True, 2.0),
             ("x_0", "x", 0, 60.0, -20.0, 20.0, True, 90.0), ("f_0", "f", 0, 60.0, 330.0, 10.0, True, 0.0)]
    car = Actor(0.0, 0.0)
    tr = FakeTraci()
    cfg = bw.settings({"traffic": {"_bikes_per_motor": 0.2, "_bikes_per_route_km": 30.0, "bikes_per_hour": 900},
                       "participants": [{}]})
    hidden = lambda x, y: x < 5.0                                    # noqa: E731 - the camera looks along +x
    w = bw.BikeWindow([{"actor": car, "route": lambda: [(0.0, 0.0), (500.0, 0.0)]}], lanes, cfg,
                      {"vehicle.gazelle.omafiets": 1}, lambda: [], {}, lambda: {}, log=lambda m: None, seed=1,
                      traci=tr, hidden=hidden)
    w.step(0.0)
    near = [v for v in tr.vehicles.values() if v["route"][0] in ("a", "b", "x")]
    assert near and all(v["route"][0] == "a" for v in near)          # behind the camera, along the route
    assert all(v["route"][-1] == "f" for v in near)                  # routed on along it, 250-450 m ahead
    assert w.added_near == len(near) and w.summary()["added_near"] == len(near)


def test_far_bikes_also_come_towards_the_driver_and_end_behind_it():
    """The Delft canal take (2026-12-12): every far bike rode a random trip, none came down the street towards the
    camera. Now oncoming_share of them start on a lane against the route, routed to a lane back_m behind the driver."""
    an = _anchor_on_route()
    with_ = ("w_0", "w", 0, 60.0, 150.0, 2.0, True, 0.0)
    against = ("a_0", "a", 0, 60.0, 150.0, -2.0, True, 180.0)
    behind = ("b_0", "b", 0, 60.0, -150.0, -2.0, True, 178.0)
    assert bw.against_route(against, an) and not bw.against_route(with_, an)
    x, y = bw.point_behind(an, 150.0)                    # before the route's start: on along its first leg
    assert abs(x + 150.0) < 1e-6 and abs(y) < 1e-6
    assert bw.point_behind({**an, "s": 300.0, "x": 300.0}, 150.0) == (150.0, 0.0)
    tr = FakeTraci()
    cfg = bw.settings({"traffic": {"_bikes_per_motor": 0.2, "_bikes_per_route_km": 30.0, "bikes_per_hour": 900},
                       "participants": [{}]})
    cfg["oncoming_share"] = 1.0
    w = bw.BikeWindow([{"actor": Actor(0.0, 0.0), "route": lambda: [(0.0, 0.0), (400.0, 0.0)]}],
                      [with_, against, behind], cfg, {"vehicle.gazelle.omafiets": 1}, lambda: [], {}, lambda: {},
                      log=lambda m: None, seed=1, traci=tr)
    w.step(0.0)
    assert tr.vehicles and all(v["route"][0] == "a" and v["route"][-1] == "b" for v in tr.vehicles.values())
    assert w.summary()["added_oncoming"] == len(tr.vehicles)
    cfg["oncoming_share"] = 0.0                          # off: random trips from any lane, as before
    tr2 = FakeTraci()
    w2 = bw.BikeWindow([{"actor": Actor(0.0, 0.0), "route": lambda: [(0.0, 0.0), (400.0, 0.0)]}],
                       [with_, against, behind], cfg, {"vehicle.gazelle.omafiets": 1}, lambda: [], {}, lambda: {},
                       log=lambda m: None, seed=1, traci=tr2)
    w2.step(0.0)
    assert w2.added_oncoming == 0


def test_oncoming_bikes_prefer_the_drivers_own_street():
    an = _anchor_on_route()
    own = ("o_0", "o", 0, 60.0, 150.0, -3.0, True, 180.0)              # a contraflow lane on the route's street
    across = ("c_0", "c", 0, 60.0, 150.0, -22.0, True, 180.0)          # the far quay, across the canal
    assert bw.on_own_street([own, across], an) == [own]
    assert bw.on_own_street([across], an) == [across]                  # none on it: the others


def test_the_near_field_also_gets_bikes_coming_down_the_drivers_street():
    """The Delft canal street (roadfix77): its contraflow bike edge is one 200 m lane whose middle lies outside the
    near field, and nothing ran against the route there, so the near field's bikes all rode along it. Now a share of
    them start on the piece of such a lane in the field, where nobody sees them, routed back past the camera (to a
    lane nearer behind when nothing lies back_m behind)."""
    def lane(lid, x0, x1, y, yaw):
        L = abs(x1 - x0)
        pts = bw._along([(x0, y), (x1, y)], 20.0)
        return (lid + "_0", lid, 0, L, (x0 + x1) / 2.0, y, True, yaw, pts)
    contra = lane("cf", 300.0, 100.0, -1.5, 180.0)       # against the route, from 300 m ahead to 100 m ahead
    behind = lane("bk", -10.0, -70.0, -1.5, 180.0)       # 10-70 m behind the car
    along = lane("al", -60.0, 0.0, 1.5, 0.0)
    assert bw._along([(0.0, 0.0), (50.0, 0.0)], 20.0) == [(10.0, 10.0, 0.0), (30.0, 30.0, 0.0), (50.0, 50.0, 0.0)]
    tr = FakeTraci()
    cfg = bw.settings({"traffic": {"_bikes_per_motor": 0.2, "_bikes_per_route_km": 30.0, "bikes_per_hour": 900},
                       "participants": [{}]})
    cfg["oncoming_share"] = 1.0
    hidden = lambda x, y: x > 105.0 or x < 0.0          # noqa: E731 - the camera sees 0-105 m ahead
    w = bw.BikeWindow([{"actor": Actor(0.0, 0.0), "route": lambda: [(0.0, 0.0), (500.0, 0.0)]}],
                      [contra, behind, along], cfg, {"vehicle.gazelle.omafiets": 1}, lambda: [], {}, lambda: {},
                      log=lambda m: None, seed=1, traci=tr, hidden=hidden)
    w.step(0.0)
    near = [v for k, v in tr.vehicles.items() if k in w.near_pending]
    assert near and all(v["route"][0] == "cf" and v["route"][-1] == "bk" for v in near)   # back past the camera
    # on the lane's piece in the field (up to 120 m ahead) out of the camera's sight (beyond 105 m): x 105-120,
    # i.e. 180-195 m along the lane from its start at x 300
    assert all(180.0 <= float(v["pos"]) <= 198.0 for v in near)
    assert w.added_oncoming >= len(near)
