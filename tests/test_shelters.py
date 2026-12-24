"""Bus shelters along the kerb (shelters.py) and the furniture rule on bus lanes."""
import json
import math

import pytest

pytest.importorskip("shapely")
pytest.importorskip("numpy")

from test_pavements import _road, _xodr  # noqa: E402

from coupledcarla import scenery, sceneryfeatures as sf, shelters  # noqa: E402
from coupledcarla.odroutline import parse  # noqa: E402

BUS_STOP = {"1.0": "/Game/Carla/Static/Static/Materials/BusStop/SM_BusStop.SM_BusStop",
            "0.9.16": "/Game/Carla/Static/Static/Materials/BusStop/SM_BusStop.SM_BusStop"}
LAMP = "/Game/Carla/Static/Pole/SM_StreetLight06_A.SM_StreetLight06_A"


def _data(yaw, y=5.6, version="1.0", more=()):
    return {"version": 1, "catalog": version, "meshes": [BUS_STOP[version], LAMP],
            "items": [[0, 50.0, y, 0.0, yaw, 1.0, "furniture"], *more], "counts": {"furniture": 1}}


def _span(data, version="1.0", i=0):
    """(length along the road, x) x (from, to) of the shelter's footprint across it."""
    a, b, c, d = sf.footprint(scenery.Catalog(version), data, data["items"][i]).bounds
    return c - a, (b, d)


@pytest.mark.parametrize("version", ["1.0", "0.9.16"])
def test_a_shelter_stands_along_the_kerb_and_opens_to_the_road(version):
    """2026-12-24: CARLA 1.0's SM_BusStop is 0.9.16's turned by 90 degrees, so every shelter stood across its pavement."""
    ext = scenery.Catalog(version).by_name["SM_BusStop"][1]["ext"]
    assert (ext[1] > ext[0]) == (version == "1.0")
    roads = parse(_xodr(_road("1", 0, 0, 0.0, 100)))[0]         # kerbs at y -3.2 and 3.2
    for y, front in ((5.6, 270.0), (-5.6, 90.0)):               # CARLA's y runs down: the road lies at -y, then at +y
        data = _data(front + 90.0, y, version)                  # as scenery.py had it: X along the road
        n = shelters.fix_items(data, scenery.Catalog(version), roads)
        along, across = _span(data, version)
        assert along == pytest.approx(3.9, abs=0.1) and across[1] - across[0] == pytest.approx(1.9, abs=0.1)
        assert min(abs(v) for v in across) >= 3.2 + shelters.KERB_M - 0.1
        # the back wall and the bench are at local +X on 1.0 and at local -Y on 0.9.16: they face away from the road
        assert data["items"][0][4] == ((front + 180) % 360 if version == "1.0" else (front - 90) % 360)
        assert n["turned"] == 1 and n["tight"] == 0
        assert shelters.fix_items(data, scenery.Catalog(version), roads)["turned"] == 0       # once is enough


def test_a_turned_shelter_keeps_clear_of_lanes_paths_houses_and_posts():
    # a bus lane outside the driving lane: its kerb is at y 6.4; a cycle path (the BGT's) behind the pavement
    from shapely.geometry import box
    roads = parse(_xodr(_road("1", 0, 0, 0.0, 100, left=("driving", "restricted"))))[0]
    assert any(abs(q[1] + 4.8) < 0.01 for q in shelters.lanes_of(roads))        # the bus lane counts
    data = _data(0.0, -7.0, more=[[1, 50.0, -7.9, 0.0, 0.0, 1.0, "lamp"]])
    path = box(0, -12.0, 100, -9.6)
    n = shelters.fix_items(data, scenery.Catalog("1.0"), roads, [path])
    (lo, hi), poly = _span(data)[1], sf.footprint(scenery.Catalog("1.0"), data, data["items"][0])
    assert n["moved"] == 1 and hi <= -6.4 - shelters.KERB_M + 0.1 and lo >= -9.6 + shelters.PATH_M - 1e-6
    from shapely.geometry import Point
    assert poly.distance(Point(50.0, -7.9)) >= 0.2 - 1e-6 and data["items"][1][:3] == [1, 50.0, -7.9]
    # no clear spot, but off the lanes and the path where it is: it stays, turned
    data = _data(0.0, -7.7)
    n = shelters.fix_items(data, scenery.Catalog("1.0"), roads, [box(0, -30.0, 100, -8.75)])
    assert n["tight"] == 1 and n["out"] == 0 and data["items"][0][2] == -7.7 and data["items"][0][4] == 270.0
    # the path is only 10 m long here: past its end there is room
    data = _data(0.0, -7.0)
    n = shelters.fix_items(data, scenery.Catalog("1.0"), roads, [box(44.0, -30.0, 54.0, -7.1)])
    assert n["moved"] == 1 and n["out"] == 0 and 4.0 < abs(data["items"][0][1] - 50.0) <= 8.0
    # no room at all: never in a lane or on a cycle path, so it goes
    data = _data(0.0, -7.0)
    n = shelters.fix_items(data, scenery.Catalog("1.0"), roads, [box(0, -30.0, 100, -7.1)])
    assert n["out"] == 1 and n["tight"] == 0 and data["items"] == [] and data["counts"]["furniture"] == 0


def test_a_footway_is_not_its_road_and_far_roads_do_not_count():
    # netconvert's 2 m "restricted" footway beside the shelter: it still faces the street
    roads = parse(_xodr(_road("1", 0, 0, 0.0, 100), _road("2", 0, -9.0, 0.0, 100, left=(), right=("restricted",),
                                                          width=2.0)))[0]
    data = _data(0.0, 6.0)
    shelters.fix_items(data, scenery.Catalog("1.0"), roads)
    assert data["items"][0][4] == 90.0
    data = _data(12.0, 60.0)
    assert shelters.fix_items(data, scenery.Catalog("1.0"), roads)["turned"] == 0 and data["items"][0][4] == 12.0
    # far from any road, but on a cycle path: it steps off it
    from shapely.geometry import box
    data = _data(0.0, 60.0)
    n = shelters.fix_items(data, scenery.Catalog("1.0"), roads, [box(0, 59.0, 100, 61.0)])
    assert n["moved"] == 1 and n["turned"] == 0 and not 58.0 < data["items"][0][2] < 62.0 and data["items"][0][4] == 0.0


def test_furniture_in_a_bus_lane_is_taken_out(tmp_path):
    (tmp_path / "map.xodr").write_text(_xodr(
        _road("1", 0, 0, 0.0, 100, left=("driving", "restricted")),
        _road("2", 0, -9.0, 0.0, 100, left=(), right=("restricted",), width=2.0)))
    lanes = sf.drive_lanes(tmp_path)
    data = _data(0.0, -4.8, more=[[0, 20.0, 10.0, 0.0, 0.0, 1.0, "furniture"]])      # in the bus lane; on the footway
    n, _names = sf.clear_lanes(data, scenery.Catalog("1.0"), lanes)
    assert n == 1 and [it[1] for it in data["items"]] == [20.0]


def test_the_net_tells_a_bus_lane_from_a_street_for_walking(tmp_path):
    (tmp_path / "map.xodr").write_text(_xodr(_road("1", 0, 0, 0.0, 100, left=("restricted",), right=("restricted",))))
    assert shelters.bus_lanes(tmp_path) is None
    (tmp_path / "geo.net.xml").write_text(
        '<net><edge id="a"><lane id="a_0" allow="bus bicycle" length="100" shape="0,1.6 100,1.6"/></edge>'
        '<edge id="b"><lane id="b_0" allow="pedestrian bus bicycle" length="100" shape="0,-1.6 100,-1.6"/></edge></net>')
    lanes = sf.drive_lanes(tmp_path)
    assert {round(y, 1) for _x, y, _hw in lanes.points} == {-1.6}


def test_an_older_map_is_fixed_once(tmp_path):
    (tmp_path / "map.xodr").write_text(_xodr(_road("1", 0, 0, 0.0, 100)))
    data = _data(0.0)
    assert sf.have(data)["shelters_along_kerb"] == 0 and sf.have({"items": []})["shelters_along_kerb"] == 1
    assert "1 of 1 turned" in sf.fix_in_place("shelters_along_kerb", data, {"name": "t"}, tmp_path)
    order = list(sf.FEATURES)       # first turned and moved, then the lane rule
    assert order.index("shelters_along_kerb") < order.index("furniture_off_lanes")
    json.dumps(data)
    assert math.isclose(data["items"][0][4], 90.0)
