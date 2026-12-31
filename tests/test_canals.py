"""Boats on a city's canals (coupledcarla/canals.py): the ways through the map's water, the lanes, the boats at a rate, the
catalogue and its data. No CARLA, no network."""
import math
from pathlib import Path

import pytest
import yaml
from shapely.geometry import LineString, Point, Polygon

from coupledcarla import canals, cities, smallcraft

REPO = Path(__file__).resolve().parent.parent
BOX = (0.0, 0.0, 800.0, 600.0)
# an L of canal 16 m wide with an island at its bend, and a ditch 3 m wide
CANAL = [{"level": 0.0, "rings": [
    [[0, 100], [600, 100], [600, 600], [584, 600], [584, 116], [0, 116]]]},
    {"level": 0.0, "rings": [[[0, 300], [500, 300], [500, 303], [0, 303]]]}]


def test_the_way_through_the_water_keeps_to_the_middle():
    found = canals.routes(CANAL, BOX, 2.9)
    assert len(found) == 1                                          # the ditch is too narrow
    r = found[0]
    water = Polygon(CANAL[0]["rings"][0])
    line = LineString(r["points"])
    assert 1000 < r["length_m"] < 1100                              # from end to end, less the map's margin
    assert water.contains(line) and line.distance(water.exterior) >= 2.9 / 2 + canals.CLEAR_M - canals.BEND_M
    assert all(abs(line.interpolate(d).y - 108.0) < 3.0 for d in range(700, 1000, 50)) or \
        all(abs(line.interpolate(d).y - 108.0) < 3.0 for d in range(50, 500, 50))


def test_an_island_is_no_water():
    pond = [{"level": 0.0, "rings": [[[0, 0], [800, 0], [800, 100], [0, 100]], [[300, 20], [500, 20], [500, 80], [300, 80]]]}]
    line = LineString(canals.routes(pond, BOX, 2.9)[0]["points"])
    assert not line.intersects(Polygon([(302, 22), (498, 22), (498, 78), (302, 78)]))


def test_a_lane_lies_to_starboard_both_ways():
    there = [(0.0, 0.0), (100.0, 0.0), (200.0, 0.0)]                 # east; CARLA's y points south
    assert all(p[1] == pytest.approx(2.0) for p in canals.lane(there, 2.0))
    back = canals.lane(there[::-1], 2.0)
    assert all(p[1] == pytest.approx(-2.0) for p in back) and back[0][0] > back[-1][0]
    assert canals.lane(there, 0.0) == there


def ll(x, y):
    return 52.0 - y / 111320.0, 4.0 + x / (111320.0 * math.cos(math.radians(52.0)))


def test_boats_come_at_the_rate_and_clear_of_each_other():
    wide = [{"points": [(0.0, 0.0), (1000.0, 0.0)], "length_m": 1000.0, "least_clear_m": 10.0}]
    boats = canals.fleet(wide, 6.0, {"water_taxi": 3, "rowing_boat": 1}, 3.2, 100 * 3600, 1, ll)
    assert 540 < sum("start_s" in b for b in boats) < 660           # 6 an hour, 100 hours
    assert canals.fleet(wide, 6.0, {"rib": 1}, 3.2, 3600, 1, ll) == canals.fleet(wide, 6.0, {"rib": 1}, 3.2, 3600, 1, ll)
    ways = {}
    for b in boats:
        ways.setdefault(tuple(map(tuple, b["route"])), []).append(b)
    assert len(ways) == 2                                           # both ways, each on its own side
    for same in ways.values():
        same.sort(key=lambda b: b.get("start_s", -b.get("advance_s", 0.0)))
        for a, b in zip(same, same[1:]):
            ta, tb = (q.get("start_s", -q.get("advance_s", 0.0)) for q in (a, b))
            assert tb - ta >= canals.GAP_S - 1.0
            assert tb + 1000 / (b["speed_kn"] * 0.5144) >= ta + 1000 / (a["speed_kn"] * 0.5144) + canals.GAP_S - 35.0
    assert all(b["speed_kn"] <= min(3.2, smallcraft.CRAFT[b["hull"]].service_speed_kn) for b in boats)
    narrow = [dict(wide[0], least_clear_m=3.0)]
    assert len({tuple(map(tuple, b["route"])) for b in canals.fleet(narrow, 6.0, {"rib": 1}, 3.2, 36000, 1, ll)}) == 1
    assert canals.fleet([], 6.0, {"rib": 1}, 3.2, 3600, 1, ll) == [] == canals.fleet(wide, 0.0, {"rib": 1}, 3.2, 60, 1, ll)


def test_the_catalogue_its_counts_and_the_written_files():
    from coupledcarla import config, validate
    cat = yaml.safe_load((REPO / "experiments" / "canals.yaml").read_text())
    assert canals.crowd_rate("Delft") > canals.crowd_rate("Eindhoven")
    with pytest.raises(ValueError):
        canals.crowd_rate("Atlantis")
    for c in cat["cities"]:
        assert canals.crowd_rate(c["crowd"]) > 1.0 and 3 <= c["boats_kmh"] <= 12 and cities.flag(c["country"])
        assert set(c.get("crafts") or cat["crafts"]) <= set(smallcraft.CRAFT)
        cfg = yaml.safe_load((canals.OUT / f"{c['slug']}.yaml").read_text())
        assert cfg["map"]["bbox"] == cities.bbox(c["lat"], c["lon"], cat["size_km"])
        f = canals.OUT / f"{c['slug']}_boats.yaml"
        boats = yaml.safe_load(f.read_text())
        assert boats["map"]["name"] == c["slug"] and boats["ships"]["fleet"]
        s, w, n, e = cfg["map"]["bbox"]
        for b in boats["ships"]["fleet"]:
            assert b["speed_kn"] * 1.852 <= c["boats_kmh"] + 0.01
            assert all(s < lat < n and w < lon < e for lat, lon in b["route"])
        rep, _ = validate.check(boats, config.load(f), roads=False, participants=[])
        assert not [i for i in rep.items if i[0] == "error"], f.name


def test_boats_keep_their_distance_from_the_bank_on_the_lanes():
    found = canals.routes([{"level": 0.0, "rings": [[[0, 100], [800, 100], [800, 120], [0, 120]]]}], BOX, 2.9)
    boats = canals.fleet(found, 60.0, {"water_taxi": 1}, 3.2, 3600, 1, lambda x, y: (y, x))
    ys = {round(p[0]) for b in boats for p in b["route"]}
    assert len(boats) > 20 and min(ys) >= 100 + 2 and max(ys) <= 120 - 2
    assert Point(0, min(ys)).distance(Point(0, max(ys))) >= 2.9 + canals.CLEAR_M - 1.0


def test_the_squares_that_carry_water_beyond_the_edge_are_no_canal():
    box = (0.0, 0.0, 1400.0, 1280.0)                                # 1400 = 4 squares of 320 and 120 m of a fifth
    fill = canals.filler(box)
    assert len(fill) == 4 and all(q.bounds[0] == 1280.0 and q.bounds[2] == 1400.0 for q in fill)
    square = {"level": 0.0, "rings": [[[1280, 320], [2880, 320], [2880, 640], [1280, 640]]]}
    canal = {"level": 0.1, "rings": [[[1300, 0], [1312, 0], [1312, 1280], [1300, 1280]]]}
    found = canals.routes([square, canal], box, 2.9, fill)
    assert len(found) == 1 and all(1302 < x < 1310 for x, _ in found[0]["points"])


def test_boats_keep_to_water_at_one_height():
    def canal(y, z):
        return {"level": z, "rings": [[[0, y], [600, y], [600, y + 20], [0, y + 20]]]}

    def route(y):
        return {"points": [(1.0, y + 10.0), (599.0, y + 10.0)], "length_m": 598.0, "least_clear_m": 10.0}
    bodies = [canal(0, 2.92), canal(100, 1.67), canal(200, 3.07)]
    found = [route(0), route(100), route(200)]
    assert canals.one_level(found, bodies) == [found[0], found[2]]             # the boats float at 2.92 m, not over 1.67
    assert canals.one_level([], bodies) == []


def test_a_lane_is_cut_to_where_the_whole_hull_floats():
    wet = canals.water([{"level": 0.0, "rings": [[[0, 0], [600, 0], [600, 20], [0, 20]]]}])
    cut = canals.afloat([(1.0, 10.0), (599.0, 10.0)], 10.0, 3.0, wet)
    assert 5.0 <= cut[0][0] <= 7.5 and 592.5 <= cut[-1][0] <= 595.0            # half a boat from either end
    assert canals.afloat([(0.0, 40.0), (600.0, 40.0)], 10.0, 3.0, wet) == []
    pinch = wet.difference(Point(200, 10).buffer(12))
    assert canals.afloat([(1.0, 10.0), (599.0, 10.0)], 10.0, 3.0, pinch)[0][0] > 212    # the longer side of it
    found = [{"points": [(1.0, 10.0), (599.0, 10.0)], "length_m": 598.0, "least_clear_m": 10.0}]
    for b in canals.fleet(found, 60.0, {"rib": 1}, 3.2, 3600, 1, lambda x, y: (y, x), wet):
        assert smallcraft.CRAFT["rib"].lpp / 2 <= b["route"][0][1] <= 600 - smallcraft.CRAFT["rib"].lpp / 2
