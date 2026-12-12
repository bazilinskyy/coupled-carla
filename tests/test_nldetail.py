"""Dutch street details from registers (nldetail77): shark teeth at the NDW register's B6 signs (their code is in
"c"; matched to the lane of the bearing's traffic, cycle paths included) and OSM give-way nodes; bike stand rows
from the BGT's fietsenrek points. No network, no CARLA."""
import math
from types import SimpleNamespace

import pytest

from coupledcarla import streetlook


class V:
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x, self.y, self.z = x, y, z


Lane = SimpleNamespace(Driving="Driving", Biking="Biking", Any="Any")
FakeCarla = SimpleNamespace(Location=lambda x=0.0, y=0.0, z=0.0: V(x, y, z), LaneType=Lane)


class Wp:
    """A lane of a straight road. Roads: 'ew' along x (lanes -1 eastbound at y=+1.6, 1 westbound at y=-1.6, 3.2 m),
    junction at x in [50, 60]; 'ns' along y crossing it at x=55 (lane -1 northbound, yaw -90, east of it); a cycle path 'cy' along x
    at y=+8 (one lane, eastbound, 2.0 m, type Biking) ending at the same junction."""

    def __init__(self, road, lane_id, s):
        self.road_id, self.section_id, self.lane_id = road, 0, lane_id
        self.s = s
        if road == "ew":
            self.lane_type, self.lane_width = Lane.Driving, 3.2
            east = lane_id < 0
            x, y, yaw = s, (1.6 if east else -1.6), (0.0 if east else 180.0)
        elif road == "ns":
            self.lane_type, self.lane_width = Lane.Driving, 3.2
            north = lane_id < 0     # CARLA y grows "down": northbound = yaw -90
            x, y, yaw = (55.0 + 1.6 if north else 55.0 - 1.6), s, (-90.0 if north else 90.0)
        else:
            self.lane_type, self.lane_width = Lane.Biking, 2.0
            x, y, yaw = s, 8.0, 0.0
        self.is_junction = (road in ("ew", "cy") and 50.0 <= x <= 60.0) or (road == "ns" and -5.0 <= y <= 5.0)
        r = math.radians(yaw)
        self.transform = SimpleNamespace(location=V(x, y, 0.2), rotation=SimpleNamespace(yaw=yaw),
                                         get_forward_vector=lambda: V(math.cos(r), math.sin(r)))

    def _step(self, d):
        if self.road == "ew" or self.road == "cy":
            sign = 1 if (self.road == "cy" or self.lane_id < 0) else -1
        else:
            sign = -1 if self.lane_id < 0 else 1
        return Wp(self.road, self.lane_id, self.s + sign * d)

    @property
    def road(self):
        return self.road_id

    def next(self, d):
        return [self._step(d)]

    def previous(self, d):
        return [self._step(-d)]

    def get_left_lane(self):
        if self.road == "cy":
            return None
        return Wp(self.road, -self.lane_id, self.s)

    def get_right_lane(self):
        return None


class FakeMap:
    def get_waypoint(self, loc, project_to_road=True, lane_type=None):
        x, y = loc.x, loc.y
        if lane_type == Lane.Biking:
            return Wp("cy", -1, x) if abs(y - 8.0) < 3.0 and x < 60 else None
        cands = [Wp("ew", -1 if y >= 0 else 1, x)]
        if abs(x - 55.0) < 12.0:
            cands.append(Wp("ns", -1 if x > 55.0 else 1, y))
        return min(cands, key=lambda w: math.hypot(w.transform.location.x - x, w.transform.location.y - y))


class Pl:
    def __init__(self):
        self.items, self.counts = [], {}

    def add(self, kind, mesh, x, y, yaw, scale, z=None, prov=None, **kw):
        self.items.append((kind, mesh, round(x, 2), round(y, 2), round(yaw % 360, 1), prov))


CAT = {"SM_CC_NL_SharkTeeth_3", "SM_CC_NL_SharkTeeth_4", "SM_CC_NL_SharkTeeth_5"}


def ndw(code, x, y, b):
    return {"c": code, "lat": y, "lon": x, "b": b}


def xy(lat, lon):
    return lon, lat


def test_register_b6_code_is_read_from_c_and_osm_duplicates_dropped():
    els = [{"type": "node", "lat": 4.0, "lon": 44.0, "tags": {"highway": "give_way"}},          # near the B6
           {"type": "node", "lat": -20.0, "lon": 52.0, "tags": {"traffic_sign": "NL:B6"}},
           {"type": "node", "lat": 0.0, "lon": 0.0, "tags": {"highway": "stop"}}]
    signs = [ndw("B6", 45.0, 4.0, 90), ndw("B06", 10.0, 4.0, 90), ndw("B7", 0, 0, 90),
             {"rvv_code": "B6", "lat": 1.0, "lon": 1.0}]     # an older cache's key; no bearing
    pts = streetlook.give_way_points(els, signs, xy)
    assert [(p[3], p[2]) for p in pts] == [("ndw", 0.0), ("ndw", 0.0), ("ndw", None), ("osm", None)]
    assert pts[-1][:2] == (52.0, -20.0)


def test_b6_marks_the_lane_of_its_bearing():
    # a B6 on the corner at (47, 4), read by eastbound traffic (bearing 90 = east): the eastbound lane of 'ew'
    # ends at the junction at x = 50; teeth on that lane only (not the crossing road nor the westbound lane)
    pl = Pl()
    n = streetlook.shark_teeth(pl, CAT, FakeMap(), FakeCarla, streetlook.give_way_points([], [ndw("B6", 47, 4, 90)],
                                                                                          xy))
    assert n == 1
    kind, mesh, x, y, yaw, prov = pl.items[0]
    assert kind == "marking" and mesh == "SM_CC_NL_SharkTeeth_4" and prov == ("register", "ndw_b6")
    assert 48.0 < x < 50.0 and y == pytest.approx(1.6) and yaw == pytest.approx(180.0)     # tips to the driver
    # the same spot read by southbound traffic (bearing 180): the crossing road's southbound lane
    pl = Pl()
    assert streetlook.shark_teeth(pl, CAT, FakeMap(), FakeCarla, [(53.0, -8.0, 90.0, "ndw")]) == 1
    assert pl.items[0][3] == pytest.approx(-6.4) and pl.items[0][2] == pytest.approx(53.4)


def test_cycle_path_b6_and_osm_point_and_one_row_per_lane():
    pl = Pl()
    pts = [(47.0, 10.5, 0.0, "ndw"),       # beside the cycle path, read eastwards; no eastbound car lane near
           (40.0, 1.0, None, "osm"), (41.0, 1.5, None, "osm")]     # two OSM nodes on the same lane
    n = streetlook.shark_teeth(pl, CAT, FakeMap(), FakeCarla, pts)
    meshes = [i[1] for i in pl.items]
    assert n == 2 and pl.counts["marking_shark_teeth_cycle"] == 1
    assert "SM_CC_NL_SharkTeeth_3" in meshes        # 2.0 m cycle path: three teeth
    cy = [i for i in pl.items if i[1] == "SM_CC_NL_SharkTeeth_3"][0]
    assert cy[3] == pytest.approx(8.0) and cy[5] == ("register", "ndw_b6")
    car = [i for i in pl.items if i[1] == "SM_CC_NL_SharkTeeth_4"][0]
    assert car[5] == ("inferred", "osm_give_way")


def test_far_or_wrong_direction_point_unmatched():
    pl = Pl()
    assert streetlook.shark_teeth(pl, CAT, FakeMap(), FakeCarla, [(10.0, 200.0, 0.0, "ndw")]) == 0
    assert pl.counts["marking_shark_teeth_unmatched"] == 1
    assert streetlook.shark_teeth(Pl(), set(), FakeMap(), FakeCarla, [(47.0, 4.0, 0.0, "ndw")]) == 0


# --- BGT bike stands --------------------------------------------------------------------------------------------

def test_row_yaws_follow_the_row():
    from coupledcarla import bgt
    row = [(10.0 + 0.85 * k * math.cos(math.radians(30)), 5.0 + 0.85 * k * math.sin(math.radians(30)))
           for k in range(8)]
    yaws = bgt.row_yaws(row + [(100.0, 100.0)] + [(200.0, 200.0), (200.5, 200.0), (200.0, 200.5), (200.5, 200.5)])
    assert all(y == pytest.approx(30.0, abs=0.2) for y in yaws[:8])
    assert yaws[8] is None              # alone: the road decides
    assert yaws[9:] == [None] * 4       # a block with no clear row


def test_bike_stands_layer_replaces_the_old_stands_only():
    from coupledcarla import sceneryfeatures as sf
    nj, bench, b6 = ("/Game/x/SM_CC_NL_Nietje_x3.SM_CC_NL_Nietje_x3", "/Game/x/SM_CC_NL_BenchEindhoven_A.B",
                     "/Game/x/SM_CC_NL_SharkTeeth_4.SM_CC_NL_SharkTeeth_4")
    old = {"meshes": [nj, bench, b6], "counts": {"marking_shark_teeth": 1},
           "items": [[0, 0.0, 0.0, 0.0, 0.0, 1.0, "furniture"], [1, 5.0, 0.0, 0.0, 0.0, 1.0, "furniture"],
                     [2, 9.0, 0.0, 0.0, 0.0, 1.0, "marking"]],
           "prov": {"keys": [["register", "bgt-straatmeubilair"], ["inferred", "lanes"]], "items": [0, 0, 1]}}
    n1 = "/Game/x/SM_CC_NL_Nietje_x1.SM_CC_NL_Nietje_x1"
    new = {"meshes": [n1, b6], "counts": {"marking_shark_teeth": 2, "marking_shark_teeth_cycle": 0},
           "items": [[0, 0.0, 0.0, 0.0, 30.0, 1.0, "furniture"], [0, 0.85, 0.5, 0.0, 30.0, 1.0, "furniture"],
                     [1, 9.0, 0.0, 0.0, 0.0, 1.0, "marking"], [1, 20.0, 0.0, 0.0, 0.0, 1.0, "marking"]],
           "prov": {"keys": [["register", "bgt-fietsenrek"], ["register", "ndw_b6"], ["inferred", "osm_give_way"]],
                    "items": [0, 0, 1, 2]}}
    r = sf.merge_layer(old, new, "bike_stands")
    assert r["added"] == 2 and r["removed"] == 1
    names = [old["meshes"][it[0]] for it in old["items"] if it is not None]
    assert bench in names and nj not in names and names.count(n1) == 2
    r = sf.merge_layer(old, new, "shark_teeth")
    assert r["added"] == 2 and r["removed"] == 1 and old["counts"]["marking_shark_teeth"] == 2
    assert "shark_teeth" in sf.stamp() and sf.FEATURES["parked_bikes"]["version"] == 6
    ap = sf.FEATURES["shark_teeth"]["applies"]
    assert ap({}, {}, {"iso3": "NLD"}) and not ap({}, {}, {"iso3": "ESP"}) and not ap({}, {"shark_teeth": False},
                                                                                       {"iso3": "NLD"})
