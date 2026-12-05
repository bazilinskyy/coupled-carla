"""The place type around the route (coupledcarla/landuse.py, data/landuse_mix.json) and its local multipliers.
No network: a hand-made OSM extract (lat/lon around 51.448, 5.49)."""
import json

import pytest

from coupledcarla import landuse as L

LAT, LON = 51.448, 5.490
D = 0.001       # ~111 m north, ~70 m east


def _box(lat, lon, h, w):
    return [[lat - h, lon - w], [lat - h, lon + w], [lat + h, lon + w], [lat + h, lon - w], [lat - h, lon - w]]


OSM = {
    "polygons": [{"kind": "campus", "ring": _box(LAT, LON, 3 * D, 3 * D)},
                 {"kind": "residential", "ring": _box(LAT + 20 * D, LON, 3 * D, 3 * D)},
                 {"kind": "industrial", "ring": _box(LAT - 20 * D, LON, 3 * D, 3 * D)}],
    "pedestrian": [[[LAT + 40 * D, LON - 2 * D], [LAT + 40 * D, LON + 2 * D]],
                   [[LAT + 39 * D, LON - 2 * D], [LAT + 39 * D, LON + 2 * D]]],
    "stations": [[LAT, LON + 40 * D]],
    "shops": [[LAT + 60 * D + 0.0001 * k, LON] for k in range(20)],
    "arterials": [[[LAT + 80 * D, LON - 5 * D], [LAT + 80 * D, LON + 5 * D]],
                  [[LAT + 39.5 * D, LON - 9 * D], [LAT + 39.5 * D, LON - 8 * D]]],
    "collectors": [[[LAT + 22 * D, LON - 9 * D], [LAT + 22 * D, LON + 9 * D]]],
}


def test_table_types_and_factors():
    t = L.table()
    assert set(t["priority"]) == set(t["types"])
    for name, ty in t["types"].items():
        for k in ("persons", "bicycles", "motor", "buses", "trucks"):
            assert 0 < ty[k] <= 5, (name, k)
        assert ty["why"]
    assert L.factors("urban") == {"persons": 1.0, "bicycles": 1.0, "motor": 1.0, "buses": 1.0, "trucks": 1.0}
    c = L.factors("campus")
    assert c["persons"] > 2 and c["bicycles"] > 2 and c["motor"] < 0.5
    assert L.factors("no such type") == L.factors("urban")


def test_classify_each_place_type():
    assert L.classify_point(LAT, LON, OSM)[0] == "campus"
    assert L.classify_point(LAT + 40 * D, LON, OSM)[0] == "pedestrian_zone"
    assert L.classify_point(LAT, LON + 38 * D, OSM)[0] == "station"
    assert L.classify_point(LAT + 60 * D, LON, OSM)[0] == "shopping"
    assert L.classify_point(LAT - 20 * D, LON, OSM)[0] == "industrial"
    assert L.classify_point(LAT + 20 * D, LON, OSM)[0] == "residential"
    assert L.classify_point(LAT + 22 * D, LON, OSM)[0] == "urban"        # a tertiary through street: the city's mix
    assert L.classify_point(LAT + 80 * D, LON, OSM)[0] == "arterial"
    assert L.classify_point(LAT + 100 * D, LON + 100 * D, OSM)[0] == "urban"


def test_classify_votes_over_the_route_points():
    pts = [(LAT, LON), (LAT + D, LON), (LAT + 80 * D, LON)]
    t, votes, why = L.classify(pts, OSM)
    assert t == "campus" and votes == {"campus": 2, "arterial": 1} and "university" in why
    t, votes, _ = L.classify([(LAT, LON), (LAT + 80 * D, LON)], OSM)       # a tie: the higher priority
    assert t == "campus"
    assert L.classify([], OSM)[0] == "urban"


def test_points_of_participants():
    cfg = {"participants": [
        {"role": "driver", "spawn": {"lat": LAT, "lon": LON}, "route": [[LAT, LON], [LAT + 0.0045, LON]]},
        {"role": "pilot", "kind": "drone", "bot": {"path": [[LAT, LON, 30], [LAT, LON + 0.003, 40]]}}]}
    pts = L.points_of(cfg)
    assert pts[0] == (LAT, LON) and len(pts) >= 1 + 6 + 2           # 500 m of route every 80 m, the drone's flight
    assert all(abs(a - LAT) < 0.01 and abs(b - LON) < 0.01 for a, b in pts)


def test_parse_overpass_elements():
    data = {"elements": [
        {"type": "way", "tags": {"amenity": "university"}, "geometry": [{"lat": a, "lon": b} for a, b in
                                                                        _box(LAT, LON, D, D)]},
        {"type": "relation", "tags": {"landuse": "industrial"},
         "members": [{"role": "outer", "geometry": [{"lat": a, "lon": b} for a, b in _box(LAT, LON, D, D)]}]},
        {"type": "way", "tags": {"highway": "pedestrian"}, "geometry": [{"lat": LAT, "lon": LON},
                                                                       {"lat": LAT, "lon": LON + D}]},
        {"type": "way", "tags": {"highway": "pedestrian", "area": "yes"},
         "geometry": [{"lat": a, "lon": b} for a, b in _box(LAT, LON, D, D)]},
        {"type": "node", "lat": LAT, "lon": LON, "tags": {"railway": "station"}},
        {"type": "node", "lat": LAT, "lon": LON, "tags": {"shop": "bakery"}},
        {"type": "way", "tags": {"highway": "primary"}, "geometry": [{"lat": LAT, "lon": LON},
                                                                    {"lat": LAT + D, "lon": LON}]},
        {"type": "node", "lat": LAT, "lon": LON, "tags": {"amenity": "bicycle_parking", "capacity": "120",
                                                          "bicycle_parking": "stands", "covered": "no"}},
        {"type": "node", "lat": LAT, "lon": LON + D, "tags": {"entrance": "main"}},
        {"type": "way", "tags": {"amenity": "bicycle_parking"},
         "geometry": [{"lat": a, "lon": b} for a, b in _box(LAT, LON, D, D)]}]}
    out = L.parse(data)
    assert [p["kind"] for p in out["polygons"]] == ["campus", "industrial", "pedestrian_area"]
    assert len(out["pedestrian"]) == 1 and len(out["arterials"]) == 1
    assert out["stations"] == [[LAT, LON]] and out["shops"] == [[LAT, LON]]
    assert out["bike_parking"][0] == [LAT, LON, 120, None, {"bicycle_parking": "stands", "covered": "no"}]
    assert out["entrances"] == [[LAT, LON + D]]
    assert out["bike_parking"][1][2] is None and len(out["bike_parking"][1][3]) == 5


def test_plan_from_the_cache_and_fixed_type(tmp_path):
    (tmp_path / "real").mkdir()
    (tmp_path / "real" / "landuse.json").write_text(json.dumps(dict(OSM, version=L.VERSION)))
    cfg = {"traffic": {}, "participants": [{"role": "driver", "spawn": {"lat": LAT, "lon": LON}}]}
    p = L.plan(cfg, tmp_path, [LAT - 0.01, LON - 0.01, LAT + 0.01, LON + 0.01])
    assert p["type"] == "campus" and p["factors"]["bicycles"] == L.factors("campus")["bicycles"]
    assert len(p["polygons"]) == 1 and p["kinds"] == ["campus"]
    cfg["traffic"]["local"] = {"type": "station"}
    assert L.plan(cfg, tmp_path, [0, 0, 1, 1])["type"] == "station"
    cfg["traffic"]["local"] = {"enabled": False}
    assert L.plan(cfg, tmp_path, [0, 0, 1, 1]) is None


class _Net:
    def convertLonLat2XY(self, lon, lat):
        return (lon - LON) * 70000.0, (lat - LAT) * 111000.0


def test_edge_scale_inside_the_campus():
    plan = {"polygons": [_box(LAT, LON, 3 * D, 3 * D)], "kinds": ["campus"]}
    edges = [{"id": "in", "shape": [(-50.0, 0.0), (0.0, 0.0), (50.0, 0.0)]},
             {"id": "out", "shape": [(0.0, 900.0), (0.0, 1000.0), (0.0, 1100.0)]}]
    es = L.edge_scale(edges, plan, _Net())
    assert es == {"in": L.factors("campus")["motor"]}
    assert L.edge_scale(edges, {"polygons": []}, _Net()) == {}


def test_crowd_density_takes_the_local_factor():
    from coupledcarla import crowdpeds
    bbox = [51.43, 5.47, 51.45, 5.49]
    base = crowdpeds.behaviour({}, {"city": {"country": "NLD"}}, bbox)
    loc = crowdpeds.behaviour({"_local_persons": 2.5}, {"city": {"country": "NLD"}}, bbox)
    assert loc["walkers_per_km"] == pytest.approx(2.5 * base["walkers_per_km"])
    assert loc["max_count"] == 2 * base["max_count"] and loc["local_factor"] == 2.5
