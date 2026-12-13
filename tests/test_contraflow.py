"""contraflow.py: cyclists both ways on one-way streets that let them (OSM oneway:bicycle=no), and cars passing
them on the shared carriageway. Pure parts and the runner hook with a fake TraCI; no SUMO needed."""
import json
import math
import sys
import types
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from coupledcarla import contraflow as cf


def test_kind_from_osm_tags():
    road = {"highway": "residential", "oneway": "yes"}
    assert cf.kind({**road, "oneway:bicycle": "no"}) == "shared"
    assert cf.kind({**road, "cycleway": "opposite"}) == "shared"
    assert cf.kind({**road, "cycleway": "opposite_lane"}) == "lane"
    assert cf.kind({**road, "cycleway:left": "lane", "cycleway:left:oneway": "-1"}) == "lane"
    assert cf.kind({**road, "oneway": "-1", "oneway:bicycle": "no"}) == "shared"
    # not on the carriageway: a track (cycletracks.py) or a separately mapped path
    assert cf.kind({**road, "oneway:bicycle": "no", "cycleway:left": "track"}) is None
    assert cf.kind({**road, "oneway:bicycle": "no", "cycleway:both": "separate"}) is None
    # two-way streets, one-ways without the exception, roads that are no car roads
    assert cf.kind({"highway": "residential", "oneway:bicycle": "no"}) is None
    assert cf.kind(road) is None
    assert cf.kind({"highway": "cycleway", "oneway": "yes", "oneway:bicycle": "no"}) is None


def test_car_line_follows_the_cars():
    geom = [(52.0, 4.0), (52.001, 4.0)]
    assert cf.car_line(geom, {"oneway": "yes"}) == geom
    assert cf.car_line(geom, {"oneway": "-1"}) == geom[::-1]


def _edge(fr, to, shape, lanes=None, typ="driving"):
    lanes = lanes or [{"index": "0", "width": "3.2", "disallow": "pedestrian", "shape": shape}]
    return {"from": fr, "to": to, "type": typ, "lanes": lanes}


def test_one_way_car_edges_and_bike_way_back():
    s = "0,0 100,0"
    edges = {
        "a": _edge("A", "B", s),                                   # one-way for cars
        "b": _edge("B", "C", s), "-b": _edge("C", "B", "100,0 0,0"),   # two-way
        "pk": _edge("B", "A", "100,0 0,0", [{"index": "0", "width": "2", "disallow": "pedestrian",
                                              "shape": "100,0 0,0"}], typ="parking"),   # a parking lane: no way back
    }
    one = cf.one_way_car_edges(edges)
    assert set(one) == {"a"}
    assert cf.bike_way_back(edges, edges["a"]) is None
    edges["bk"] = _edge("B", "A", "100,1 0,1", [{"index": "0", "width": "1", "allow": "bicycle",
                                                 "shape": "100,1 0,1"}], typ="biking")
    assert cf.bike_way_back(edges, edges["a"]) == "bk"


def test_bike_shape_on_the_left_edge_against_the_cars():
    e = _edge("A", "B", "0,0 100,0", [{"index": "0", "width": "3.2", "disallow": "pedestrian",
                                       "shape": "0,0,1.0 100,0,2.0"}])
    pts = cf.bike_shape(e)
    assert pts[0][0] == pytest.approx(100.0) and pts[-1][0] == pytest.approx(0.0)    # runs back
    assert pts[0][1] == pytest.approx(1.6 - cf.BIKE_OFFSET_M)                         # 0.75 m in from the left edge
    assert pts[0][2] == pytest.approx(2.0)                                            # heights kept
    assert cf.offset_line([(0, 0), (10, 0)], -1.0)[0][1] == pytest.approx(-1.0)


def test_plan_from_lines_matches_in_the_cars_direction_only():
    edges = {"a": _edge("A", "B", "0,0 100,0"), "c": _edge("B", "D", "100,0 100,100")}
    way_along = [(0.0, 2.0), (100.0, 2.0)]
    rows = cf.plan_from_lines(edges, [(way_along, "shared", "7")])
    assert [(r["car"], r["bike"], r["from"], r["to"], r["existing"]) for r in rows] == [("a", "cf_a", "B", "A", False)]
    assert rows[0]["width"] == pytest.approx(3.2) and rows[0]["way"] == "7"
    # a way drawn the other way round is a different street's direction: no match
    assert cf.plan_from_lines(edges, [(way_along[::-1], "shared", "7")]) == []
    # an existing bike edge back is kept and paired (Passing knows the street), not doubled
    edges["bk"] = _edge("B", "A", "100,1 0,1", [{"index": "0", "width": "1", "allow": "bicycle",
                                                 "shape": "100,1 0,1"}], typ="biking")
    rows = cf.plan_from_lines(edges, [(way_along, "shared", "7")])
    assert rows[0]["bike"] == "bk" and rows[0]["existing"] and rows[0]["width"] == pytest.approx(4.2)


def test_edge_xml_is_bikes_only():
    rows = [{"bike": "cf_a", "from": "B", "to": "A", "shape": [(100.0, 0.85, 2.0), (0.0, 0.85, 1.0)]}]
    el = ET.fromstring(cf.edge_xml(rows)).find("edge")
    assert el.get("allow") == "bicycle" and el.get("from") == "B" and el.get("to") == "A"
    assert el.get("spreadType") == "center" and float(el.get("width")) >= 1.66


def test_pass_speed_by_carriageway_width():
    free, limit, wait = cf.pass_speed(5.5)
    assert limit is None and not wait                       # wide street: passes at its own speed
    free, limit, wait = cf.pass_speed(3.5)
    assert limit == cf.PASS_SPEED and not wait               # Dutch canal street: slows to 15 km/h
    assert free == pytest.approx(3.5 - 1.9 - 0.66 - 0.5)
    assert cf.pass_speed(3.0)[2]                              # 3 m: waits for the bike to pass


def test_meeting_distance():
    # car at 10 m on a 100 m edge, bike at 30 m on its 100 m reverse edge (70 m from the car edge's start)
    assert cf.meeting(10.0, 30.0, 100.0, 100.0) == pytest.approx(60.0)
    assert cf.meeting(80.0, 30.0, 100.0, 100.0) < 0           # past the car's front


class _FakeTraci(types.ModuleType):
    class TraCIException(Exception):
        pass

    def __init__(self):
        super().__init__("traci")
        self.on = {"car": ["c1", "carla7"], "cf_car": ["b1"]}
        self.pos = {"c1": 10.0, "b1": 60.0}
        self.speed, self.align = {}, {}
        t = self

        class _Edge:
            @staticmethod
            def getLastStepVehicleIDs(e):
                return list(t.on.get(e, []))

        class _Lane:
            @staticmethod
            def getLength(lane):
                return 100.0

        class _Veh:
            getLaneID = staticmethod(lambda v: v + "_lane")
            getLanePosition = staticmethod(lambda v: t.pos[v])
            getLength = staticmethod(lambda v: 4.5)
            getSpeed = staticmethod(lambda v: 8.0)
            setLateralAlignment = staticmethod(lambda v, a: t.align.__setitem__(v, a))
            setSpeed = staticmethod(lambda v, s: t.speed.__setitem__(v, s))
        self.edge, self.lane, self.vehicle = _Edge, _Lane, _Veh


def test_passing_slows_waits_and_lets_go(monkeypatch, tmp_path):
    fake = _FakeTraci()
    monkeypatch.setitem(sys.modules, "traci", fake)
    (tmp_path / "contraflow.json").write_text(json.dumps({"version": cf.VERSION, "pairs": [
        {"car": "car", "bike": "cf_car", "width": 3.0, "kind": "shared", "way": "1", "existing": False},
        {"car": "wide", "bike": "cf_wide", "width": 6.0, "kind": "shared", "way": "2", "existing": False}]}))
    keep = set()
    hook = cf.Passing.from_dir(tmp_path, keep, log=lambda *a: None)
    assert [p["car"] for p in hook.pairs] == ["car"]          # the wide street needs no hook
    hook.step()                                                # bike 30 m ahead on a 3 m street: brakes to wait
    assert fake.align["c1"] == "right" and "c1" in keep
    assert "carla7" not in fake.speed                         # a participant the bridge moves is left alone
    assert fake.speed["c1"] == pytest.approx(min(cf.PASS_SPEED, math.sqrt(4.0 * (30.0 - cf.WAIT_M))))
    assert hook.events and hook.events[0][0] == "contraflow_pass"
    fake.pos["b1"] = 92.0                                      # bike beside the car: stands
    hook.step()
    assert fake.speed["c1"] == 0.0
    fake.on["cf_car"] = []                                     # bike gone: let go
    hook.step()
    assert fake.speed["c1"] == -1 and fake.align["c1"] == "center" and not keep
