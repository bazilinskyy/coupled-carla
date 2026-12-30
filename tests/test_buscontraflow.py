"""Buses both ways on one-way streets with a bus lane against the cars (buscontraflow.py) and bus lines kept whole
across a cross street the track touches at a junction (transit._connected). No SUMO needed."""
import math

from coupledcarla import buscontraflow as B
from coupledcarla import transit


def _lane(i, y, allow=None, disallow=None, w=3.5, x0=0.0, x1=100.0):
    ln = {"index": str(i), "shape": f"{x0},{y},16 {x1},{y},16", "width": str(w), "speed": "8.33"}
    if allow:
        ln["allow"] = allow
    if disallow:
        ln["disallow"] = disallow
    return ln


def _street():
    """A one-way street A -> B along +x: sidewalk, two car lanes (SUMO numbers them from the right, -y)."""
    return {"c": {"from": "A", "to": "B", "type": "sidewalk|driving|driving", "lanes": [
        _lane(0, -5.0, allow="pedestrian", w=2.0), _lane(1, -1.75, disallow="pedestrian bicycle"),
        _lane(2, 1.75, disallow="pedestrian bicycle")]}}


def test_kind_reads_the_bus_contraflow_tags():
    one = {"highway": "tertiary", "oneway": "yes"}
    assert B.kind({**one, "oneway:bus": "no"}) == "lane"
    assert B.kind({**one, "oneway:psv": "no"}) == "lane"
    assert B.kind({**one, "busway:left": "opposite_lane"}) == "lane"
    assert B.kind({**one, "lanes:bus:backward": "1"}) == "lane"
    assert B.kind(one) is None                                       # one-way for buses too
    assert B.kind({"highway": "tertiary", "oneway:bus": "no"}) is None   # two-way street: buses go both ways anyway
    assert B.kind({"highway": "footway", "oneway": "yes", "oneway:bus": "no"}) is None


def test_a_bus_lane_back_beside_the_inner_car_lane():
    edges = _street()
    line = ([(0.0, 0.0), (100.0, 0.0)], "lane", "w1")                # OSM's way, in the cars' direction
    rows = B.plan_from_lines(edges, [line])
    assert len(rows) == 1
    r = rows[0]
    assert (r["bus"], r["from"], r["to"], r["existing"]) == ("bcf_c", "B", "A", False)
    xs = [p[0] for p in r["shape"]]
    assert xs[0] > xs[-1]                                            # runs B -> A, against the cars
    y = 1.75 + 3.5 / 2 + B.BUS_LANE_W / 2                            # beside the inner (left) car lane
    assert all(abs(p[1] - y) < 1e-6 for p in r["shape"]) and r["shape"][0][2] == 16.0
    lht = B.plan_from_lines(edges, [line], lefthand=True)[0]         # left-hand traffic: its mirror
    assert all(abs(p[1] - (1.75 - 3.5 / 2 - B.BUS_LANE_W / 2)) < 1e-6 for p in lht["shape"])
    # a way against the cars' direction (the street's other side) or 20 m off is not this street
    assert not B.plan_from_lines(edges, [([(100.0, 0.0), (0.0, 0.0)], "lane", "w2")])
    assert not B.plan_from_lines(edges, [([(0.0, 20.0), (100.0, 20.0)], "lane", "w3")])


def test_a_street_with_a_bus_edge_back_already_gets_none():
    edges = _street()
    edges["back"] = {"from": "B", "to": "A", "type": "driving", "lanes": [
        _lane(0, 5.0, allow="bus taxi", x0=100.0, x1=0.0)]}
    rows = B.plan_from_lines(edges, [([(0.0, 0.0), (100.0, 0.0)], "route", "r1.0")])
    assert [(r["bus"], r["existing"]) for r in rows] == [("back", True)]


def test_connections_lead_into_and_out_of_the_bus_lane():
    edges = _street()
    edges["in"] = {"from": "Z", "to": "B", "type": "driving", "lanes": [   # buses come from the east, straight on
        _lane(0, 1.0, disallow="pedestrian", x0=200.0, x1=100.0), _lane(1, 4.0, disallow="pedestrian", x0=200.0, x1=100.0)]}
    edges["on"] = {"from": "A", "to": "Y", "type": "driving", "lanes": [   # and go on west
        _lane(0, 1.0, disallow="pedestrian", x0=0.0, x1=-100.0)]}
    edges["walk"] = {"from": "Z2", "to": "B", "type": "sidewalk", "lanes": [_lane(0, 9.0, allow="pedestrian", x0=200.0, x1=100.0)]}
    rows = B.plan_from_lines(edges, [([(0.0, 0.0), (100.0, 0.0)], "lane", "w1")])
    cons = B.connections(edges, rows)
    assert ("in", 1, "bcf_c", 0) in cons                             # from its inner lane buses may use
    assert ("bcf_c", 0, "on", 0) in cons
    assert not any(f == "c" or t == "c" for f, _, t, _ in cons)      # never a U-turn onto its own car edge
    assert not any(f == "walk" for f, _, _, _ in cons)
    xml = B.con_xml(cons)
    assert xml.startswith("<connections>") and 'from="in" to="bcf_c" fromLane="1" toLane="0"' in xml
    assert 'allow="bus coach taxi emergency"' in B.edge_xml(rows)


class _E:
    def __init__(self, i, x0, x1, nxt=()):
        self.i, self.shape, self.nxt = i, [(x0, 0.0), (x1, 0.0)], list(nxt)

    def getID(self):
        return self.i

    def getOutgoing(self):
        return {e: None for e in self.nxt}

    def getShape(self):
        return self.shape

    def getLength(self):
        return abs(self.shape[1][0] - self.shape[0][0])


class _Net:
    def __init__(self, paths):
        self.paths = paths

    def getShortestPath(self, a, b, vClass=None):
        p = self.paths.get((a.i, b.i))
        return (p, sum(e.getLength() for e in p)) if p else (None, math.inf)


def test_a_cross_street_the_track_touches_does_not_cut_the_line():
    b = _E("b", 100, 200)
    a = _E("a", 0, 100, [b])
    detour = [_E("d1", 100, 120), _E("d2", 120, 110)]
    x = _E("x", 110, 105)                                           # a cross street under the track at the junction
    net = _Net({("a", "x"): [a, *detour, x]})                       # reachable from a by a short detour, but not on to b
    parts = transit._connected([a, x, b], net)
    assert [[e.getID() for e in p] for p in parts] == [["a", "b"]]
    # where the line really leaves the net (nothing joins on), it is still cut
    c = _E("c", 500, 600)
    parts = transit._connected([a, b, c], _Net({}))
    assert [[e.getID() for e in p] for p in parts] == [["a", "b"], ["c"]]


def test_a_cycle_track_beside_the_street_hands_the_buses_the_inner_car_lane():
    # the twin's Vestdijk: its red two-way cycle path lies where OSM's bus lane is; buses ran through the cyclists
    edges = _street()
    edges["track"] = {"from": "T1", "to": "T2", "type": "biking", "lanes": [_lane(0, 5.0, allow="bicycle", w=2.0)]}
    r = B.plan_from_lines(edges, [([(0.0, 0.0), (100.0, 0.0)], "lane", "w1")])[0]
    assert r["takes_lane"] == 2 and all(abs(p[1] - 1.75) < 1e-6 for p in r["shape"]) and r["shape"][0][0] == 100.0
    xml = B.edge_xml([r])
    assert f'<edge id="c"><lane index="2" allow="{B.CLOSED}"/></edge>' in xml
    # the closed lane's way on and in moves to the car lane beside it
    conns = [("c", 2, "next", 0), ("c", 1, "right", 0), ("up", 1, "c", 2)]
    assert B.moved_connections(conns, [r]) == [("c", 1, "next", 0), ("up", 1, "c", 1)]
    # one car lane only: the buses keep to the side (the street keeps its cars)
    one = {"c": dict(edges["c"], lanes=edges["c"]["lanes"][:2]), "track": edges["track"]}
    r1 = B.plan_from_lines(one, [([(0.0, 0.0), (100.0, 0.0)], "lane", "w1")])[0]
    assert r1["takes_lane"] is None


def test_only_a_route_with_a_direction_of_travel_is_evidence(tmp_path):
    # Chernihiv, prospekt Myru (one-way, three lanes, no bus tag): lines 5 and 33A, relations without
    # public_transport:version, got a bus lane against the cars, over the grass beside the road
    import json

    class Net:
        def convertLonLat2XY(self, lon, lat):
            return lon, lat
    way = {"type": "way", "ref": 1, "role": "", "geometry": [{"lat": 51.490, "lon": 31.29}, {"lat": 51.495, "lon": 31.29}]}

    def rel(i, **tags):
        return {"type": "relation", "id": i, "tags": {"type": "route", "route": "bus", "ref": str(i), **tags}, "members": [way]}
    (tmp_path / "real").mkdir()
    (tmp_path / "real" / "osm_transit.json").write_text(json.dumps({"elements": [
        rel(5), rel(6, **{"public_transport:version": "1"}), rel(7, **{"public_transport:version": "2"})]}))
    assert [i for _, _, i in B.route_lines(Net(), tmp_path, [51.48, 31.28, 51.50, 31.30])] == ["r7.0"]


def test_a_line_without_a_known_direction_runs_the_way_the_street_allows():
    # New York (2026-12-28): with the false bus lanes against the cars gone, six express lines (old relations, whose
    # track runs whichever way _chain guessed) had no street left; the other way round they fit the one-way streets
    class Edge:
        def getID(self):
            return "e"

        def getLength(self):
            return 500.0

        def getShape(self):
            return [(0.0, 0.0), (500.0, 0.0)]

        def getLanes(self):
            return [self]

        def allows(self, vclass):
            return True

        def getOutgoing(self):
            return []

    class Net:
        def convertLonLat2XY(self, lon, lat):
            return lon, lat

        def getNeighboringEdges(self, x, y, r):
            return [(Edge.one, abs(y))] if 0 <= x <= 500 else []
    Edge.one = Edge()
    line = {"osm_id": 1, "ref": "QM5", "name": "", "from": "", "to": "", "route": "bus", "operator": "", "colour": "",
            "interval_min": None, "pieces": [[(0.0, 500.0), (0.0, 0.0)]], "stops": []}      # (lat, lon): westward
    assert transit.match([dict(line, directed=False)], Net())[0][0]["edges"] == ["e"]
    assert transit.match([dict(line, directed=True)], Net())[0] == []      # a known direction is never turned round
