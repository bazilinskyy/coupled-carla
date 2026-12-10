"""Parked cars kept off the real cycle paths, footways and crossings (parking.path_conflicts, tools/check_parked.py):
a twin's street canyon made parking lanes on top of the cycle tracks OSM maps as ways of their own (EhvCentre r74k:
132 cars of its parking lanes over the BGT's fietspaden)."""
import json
import sys
from pathlib import Path

import pytest

from coupledcarla import parking

pytest.importorskip("pyproj")
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "tools"))
import check_parked  # noqa: E402

MESH = "/Game/Test/SM_Car.SM_Car"
SIZES = {MESH: {"ext": [2.2, 0.9, 0.7], "off": [0.0, 0.0, 0.7]}}     # a 4.4 x 1.8 m car
GEOREF = "+proj=tmerc +lat_0=51.443 +lon_0=5.4815 +k=1 +x_0=0 +y_0=0 +datum=WGS84 +units=m +no_defs"
TAGGED, LANE, LOT = (parking.SOURCES.index(k) for k in ("osm_tag", "parking_lane", "lot_osm"))


def _xodr(crosswalk=False):
    """One road along x: driving 3.5 m, parking 2.5 m (CARLA y 3.5..6.0), sidewalk 2 m; optionally a 4 m crosswalk
    across it at s = 80."""
    obj = ""
    if crosswalk:
        obj = """<objects><object id="c1" type="crosswalk" s="80" t="-4" hdg="1.5708" length="10" width="4">
          <outline><cornerLocal u="-5" v="-2" z="0"/><cornerLocal u="5" v="-2" z="0"/><cornerLocal u="5" v="2" z="0"/>
          <cornerLocal u="-5" v="2" z="0"/></outline></object></objects>"""
    return f"""<?xml version="1.0"?><OpenDRIVE><header revMajor="1" revMinor="4">
    <geoReference><![CDATA[{GEOREF} +geoidgrids=egm96_15.gtx +vunits=m]]></geoReference></header>
    <road id="1" junction="-1" length="100"><planView>
      <geometry s="0" x="0" y="0" hdg="0" length="100"><line/></geometry></planView>
      <lanes><laneSection s="0"><center><lane id="0" type="none"/></center><right>
        <lane id="-1" type="driving"><width sOffset="0" a="3.5" b="0" c="0" d="0"/></lane>
        <lane id="-2" type="parking"><width sOffset="0" a="2.5" b="0" c="0" d="0"/></lane>
        <lane id="-3" type="sidewalk"><width sOffset="0" a="2.0" b="0" c="0" d="0"/></lane>
      </right></laneSection></lanes>{obj}</road></OpenDRIVE>"""


def _ll(x, y):
    """CARLA x, y -> (lat, lon) through GEOREF (CARLA y = -OpenDRIVE y)."""
    from pyproj import Transformer
    lon, lat = Transformer.from_crs(GEOREF, "EPSG:4326", always_xy=True).transform(x, -y)
    return lat, lon


def _way(tags, pts):
    return {"type": "way", "tags": tags, "geometry": [dict(zip(("lat", "lon"), _ll(x, y))) for x, y in pts]}


def _map(tmp_path, ways=(), bgt=(), crosswalk=False):
    (tmp_path / "map.xodr").write_text(_xodr(crosswalk))
    (tmp_path / "real").mkdir(exist_ok=True)
    (tmp_path / "real" / "osm_streets.json").write_text(json.dumps({"elements": list(ways)}))
    if bgt:
        surf = [{"c": "wegdeel", "f": f, "r": [[list(_ll(x, y))[::-1] for x, y in ring]]} for f, ring in bgt]
        (tmp_path / "real" / "bgt.json").write_text(json.dumps({"surfaces": surf}))
    return tmp_path


def _data(cars):
    """parked.json data: cars (x, y, yaw, source) in CARLA coordinates, each with its window glass."""
    slots = []
    for x, y, yaw, src in cars:
        slots.append([0, x, y, 0.0, yaw, 0, 0.5, src])
        slots.append([0, x, y, 0.0, yaw, 0, 0.5, src, 1])
    return {"meshes": [MESH], "sources": list(parking.SOURCES), "slots": slots, "catalog": "test"}


def _conflicts(mdir, cars):
    d = _data(cars)
    bad = parking.path_conflicts(d, SIZES, mdir)
    return {d["slots"][i][1]: why for i, why in bad.items()}


def test_car_in_a_parking_lane_over_a_separate_cycle_track(tmp_path):
    # OSM's cycle track runs down the twin's parking lane (y 4.75): the lane is the canyon's leftover, the track real
    m = _map(tmp_path, [_way({"highway": "cycleway"}, [(30, 4.75), (70, 4.75)])])
    assert _conflicts(m, [(50, 4.75, 0.0, LANE), (90, 4.75, 0.0, LANE)]) == {50: "cycle"}


def test_cycle_track_beside_the_parking_lane_keeps_its_cars(tmp_path):
    # the track drawn beside the lane (its edge 0.25 m into the car: a door, a mirror) keeps the car
    m = _map(tmp_path, [_way({"highway": "cycleway", "width": "2"}, [(30, 6.4), (70, 6.4)])])
    assert _conflicts(m, [(50, 4.75, 0.0, LANE)]) == {}


def test_designated_path_and_tagged_cars_on_a_cycle_track(tmp_path):
    # a path with bicycle=designated is a cycle path; an OSM parking tag does not make a cycle track a parking lane
    m = _map(tmp_path, [_way({"highway": "path", "bicycle": "designated"}, [(30, 4.75), (70, 4.75)])])
    assert _conflicts(m, [(50, 4.75, 0.0, TAGGED)]) == {50: "cycle"}


def test_bgt_fietspad_under_the_car(tmp_path):
    ring = [(40, 3.6), (60, 3.6), (60, 6.0), (40, 6.0), (40, 3.6)]
    m = _map(tmp_path, bgt=[("fietspad", ring)])
    assert _conflicts(m, [(50, 4.75, 0.0, LANE), (80, 4.75, 0.0, LANE)]) == {50: "cycle"}
    # a BGT parking strip is no path
    m = _map(tmp_path, bgt=[("parkeervlak", ring)])
    assert _conflicts(m, [(50, 4.75, 0.0, LANE)]) == {}


def test_bgt_voetpad_holds_car_parks_not_lane_cars(tmp_path):
    # a BGT voetpad under the twin's parking lane: the level's street is the twin's (OSM's centre lines, metres off
    # the BGT's), so a lane car stays; a car-park or lay-by stall on a voetpad goes
    ring = [(40, 3.6), (60, 3.6), (60, 6.0), (40, 6.0), (40, 3.6)]
    m = _map(tmp_path, bgt=[("voetpad", ring)])
    lay_by = parking.SOURCES.index("bgt")
    assert _conflicts(m, [(50, 4.75, 0.0, LANE), (45, 4.75, 0.0, TAGGED), (55, 4.75, 0.0, lay_by)]) == {55: "foot"}


def test_footway_through_a_car_park_stall_and_tagged_kerb_cars(tmp_path):
    # a footway across a car park (x 20) and one along the kerb under a kerb car (x 50, y 4.75)
    m = _map(tmp_path, [_way({"highway": "footway"}, [(20, 20), (20, 40)]),
                        _way({"highway": "footway"}, [(40, 4.75), (60, 4.75)])])
    cars = [(20, 30, 90.0, LOT), (50, 4.75, 0.0, LANE), (25, 30, 90.0, LOT)]
    assert _conflicts(m, cars) == {20: "foot", 50: "foot"}
    # where OSM tags parking on that side the car may stand on the pavement (on_kerb, half_on_kerb)
    assert _conflicts(m, [(50, 4.75, 0.0, TAGGED)]) == {}


def test_sidewalk_lines_are_left_to_the_opendrive(tmp_path):
    # footway=sidewalk lines run a metre or two off the twin's kerb (Salamanca): not a reason to drop a car
    m = _map(tmp_path, [_way({"highway": "footway", "footway": "sidewalk"}, [(30, 4.75), (70, 4.75)])])
    assert _conflicts(m, [(50, 4.75, 0.0, LANE)]) == {}
    # the OpenDRIVE's own sidewalk lane (y 6.0..8.0) is: a car standing on it
    assert _conflicts(m, [(50, 7.0, 0.0, LANE)]) == {50: "foot"}


def test_crossings(tmp_path):
    # an OSM crossing way across the road at x 40, and the OpenDRIVE's crosswalk object at s 80 (x 75..85)
    m = _map(tmp_path, [_way({"highway": "footway", "footway": "crossing"}, [(40, -2), (40, 10)])], crosswalk=True)
    cars = [(41.5, 4.75, 0.0, LANE), (80, 4.75, 0.0, LANE), (60, 4.75, 0.0, LANE)]
    assert _conflicts(m, cars) == {41.5: "crossing", 80: "crossing"}


def test_map_osm_of_a_generated_map(tmp_path):
    (tmp_path / "map.xodr").write_text(_xodr())
    (la, lo), (lb, lob) = _ll(30, 4.75), _ll(70, 4.75)
    (tmp_path / "map.osm").write_text(f"""<?xml version="1.0"?><osm>
      <node id="1" lat="{la}" lon="{lo}"/><node id="2" lat="{lb}" lon="{lob}"/>
      <way id="9"><nd ref="1"/><nd ref="2"/><tag k="highway" v="cycleway"/></way></osm>""")
    geo = parking._XodrGeo(tmp_path / "map.xodr")      # (a generated map has geo.net.xml; the same projection here)
    d = _data([(50, 4.75, 0.0, LANE)])
    assert parking.path_conflicts(d, SIZES, tmp_path, geo) == {0: "cycle"}


def test_xodr_geo_matches_the_georeference(tmp_path):
    (tmp_path / "map.xodr").write_text(_xodr())
    g = parking.offline_geo(tmp_path)
    x, y = g.to_carla(*_ll(12.0, -34.0))
    assert abs(x - 12.0) < 1e-3 and abs(y + 34.0) < 1e-3


def test_check_parked_drops_cars_on_paths(tmp_path):
    m = _map(tmp_path, [_way({"highway": "cycleway"}, [(30, 4.75), (70, 4.75)])])
    d = _data([(50, 4.75, 0.0, LANE), (90, 4.75, 0.0, LANE)])
    (m / "parked.json").write_text(json.dumps(d))
    orig = parking.catalogue_sizes
    try:
        parking.catalogue_sizes = lambda version: SIZES
        assert check_parked.check(m, drop=False, log=lambda s: None, paths=False) == {}
        assert check_parked.check(m, drop=True, log=lambda s: None) == {0: "cycle"}
    finally:
        parking.catalogue_sizes = orig
    new = json.loads((m / "parked.json").read_text())
    assert [s[1] for s in new["slots"]] == [90, 90]
    assert new["counts"]["skip_path_cycle"] == 1 and new["checked"]["cycle"] == 1
