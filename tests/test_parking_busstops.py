"""Kerb stalls at bus stops stay empty (parking.bus_stop_zones / off_bus_stops): the stops the buses use come from
transit.json on the SUMO net, so baked twins without map.osm know them too. No CARLA or SUMO needed."""
import json

import pytest

pytest.importorskip("shapely")

from coupledcarla import parking  # noqa: E402

# a 100 m lane along SUMO x at y=1000 (map.net offset 500,1000; geo.net 0,0): CARLA y = -(1000 - 1000) = 0
NET = ('<net><location netOffset="500.00,1000.00"/>'
       '<edge id="e1"><lane id="e1_0" index="0" width="3.20" shape="500.00,1000.00 600.00,1000.00"/></edge></net>')
GEO = '<net><location netOffset="0.00,0.00"/></net>'


def _map(tmp_path, stops):
    (tmp_path / "map.net.xml").write_text(NET)
    (tmp_path / "geo.net.xml").write_text(GEO)
    (tmp_path / "transit.json").write_text(json.dumps({"lines": [], "stops": stops}))
    return tmp_path


def test_stalls_at_a_stop_left_empty(tmp_path):
    m = _map(tmp_path, [{"id": "stop0", "lane": "e1_0", "start": 40.0, "end": 60.0}])
    zones = parking.bus_stop_zones(m)
    assert len(zones) == 1
    side = -(1.6 + 1.2)                 # a kerb stall's centre beside the lane (CARLA y)
    slots = [[0, 50.0, side, 0.0, 0.0, 0, 0.1, 6],          # in the stop
             [0, 50.0, side, 0.0, 0.0, 0, 0.1, 6, 1],       # its window glass
             [0, 30.0, side, 0.0, 0.0, 0, 0.1, 6],          # 10 m before it: within STOP_ALONG
             [0, 85.0, side, 0.0, 0.0, 0, 0.1, 6],          # 25 m past it: parks
             [0, 50.0, -12.0, 0.0, 0.0, 0, 0.1, 6]]         # across the road: parks
    kept, dropped = parking.off_bus_stops(slots, zones)
    assert dropped == 2
    assert [s[1:3] for s in kept] == [[85.0, side], [50.0, -12.0]]


def test_no_transit_no_zones(tmp_path):
    (tmp_path / "map.net.xml").write_text(NET)
    assert parking.bus_stop_zones(tmp_path) == []
    slots = [[0, 1.0, 2.0, 0.0, 0.0, 0, 0.1, 6]]
    assert parking.off_bus_stops(slots, []) == (slots, 0)
    m = _map(tmp_path, [{"id": "s", "lane": "missing_0", "start": 0.0, "end": 10.0}])
    assert parking.bus_stop_zones(m) == []                  # a stop on a lane this net has not got
