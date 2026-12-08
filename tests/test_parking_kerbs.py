"""Kerb parking on baked levels: OSM street tags without map.osm, the gaps (hydrants, driveways), cars that fit their
parking lane with a margin to the traffic, and the place's vehicle mix (parking.py)."""
import json
from types import SimpleNamespace

from coupledcarla import parking


class FakeGeo:
    """lat/lon are metres here: CARLA x = lon, y = lat."""

    def to_carla(self, lat, lon):
        return lon, lat


def _way(tags, pts):
    return {"type": "way", "tags": tags, "geometry": [{"lat": y, "lon": x} for x, y in pts]}


def test_street_ways_from_overpass_json():
    data = {"elements": [
        _way({"highway": "residential", "parking:both": "lane", "parking:both:orientation": "parallel"},
             [(0, 0), (100, 0)]),
        _way({"highway": "footway"}, [(0, 5), (100, 5)]),
        _way({"highway": "service", "service": "driveway"}, [(50, 0), (50, 30)]),
        _way({"highway": "service", "service": "parking_aisle"}, [(80, 0), (80, 4)]),
        _way({"highway": "service", "service": "emergency_access"}, [(90, 0), (90, 30)]),
        {"type": "node", "lat": 0, "lon": 20, "tags": {"highway": "crossing"}},
        {"type": "node", "lat": 0, "lon": 30, "tags": {"crossing": "zebra", "highway": "footway"}},
        {"type": "node", "lat": 3, "lon": 40, "tags": {"emergency": "fire_hydrant"}},
        {"type": "node", "lat": 3, "lon": 60, "tags": {"highway": "bus_stop"}},
        {"type": "node", "lat": 3, "lon": 70, "tags": {"highway": "traffic_signals"}},
        {"type": "node", "lat": 3, "lon": 75, "tags": {"amenity": "bench"}},
    ]}
    ways, pts = parking._street_ways(data, FakeGeo(), set(parking.CAR_ROADS))
    assert len(ways) == 1 and ways[0][0]["parking:both"] == "lane"
    assert parking.side_tags(ways[0][0], "right") == {"orientation": "parallel", "position": "lane"}
    assert pts["crossing"] == [(20, 0), (30, 0)]
    assert pts["hydrant"] == [(40, 3)] and pts["bus_stop"] == [(60, 3)] and pts["signals"] == [(70, 3)]
    # driveways: the first and last 12 m of each (one end meets the street); not other service ways
    ends = pts["driveway"]
    assert len(ends) == 4
    assert ends[0] == [(50, 0), (50, 12.0)] and ends[1] == [(50, 30), (50, 18.0)]
    assert ends[2] == [(80, 0), (80, 4)]          # shorter than 12 m: the whole way


def test_end_pieces_follow_the_line():
    a, b = parking._end_pieces([(0, 0), (5, 0), (5, 20)], reach=10.0)
    assert a == [(0, 0), (5, 0), (5, 5.0)]
    assert b == [(5, 20), (5, 10.0)]


def test_map_osm_gives_hydrants_and_driveways(tmp_path):
    (tmp_path / "map.osm").write_text("""<osm>
      <node id="1" lat="0" lon="0"/><node id="2" lat="0" lon="100"/>
      <node id="3" lat="0" lon="50"/><node id="4" lat="20" lon="50"/>
      <node id="5" lat="3" lon="40"><tag k="emergency" v="fire_hydrant"/></node>
      <way id="10"><nd ref="1"/><nd ref="2"/><tag k="highway" v="residential"/></way>
      <way id="11"><nd ref="3"/><nd ref="4"/><tag k="highway" v="service"/><tag k="service" v="driveway"/></way>
    </osm>""")
    ways, pts = parking._osm_ways(tmp_path, FakeGeo(), {"residential"})
    assert len(ways) == 1
    assert pts["hydrant"] == [(40.0, 3.0)]
    assert pts["driveway"][0] == [(50.0, 0.0), (50.0, 12.0)]


def test_baked_level_without_map_osm_reads_the_street_cache(tmp_path):
    data = {"elements": [_way({"highway": "residential", "parking:right": "no"}, [(0, 0), (50, 0)])]}
    f = tmp_path / "real" / "osm_streets.json"
    f.parent.mkdir()
    f.write_text(json.dumps(data))
    got = parking.osm_streets((0, 0, 1, 1), f, log=lambda m: None)      # cached: no Overpass
    ways, _ = parking._osm_ways(tmp_path, FakeGeo(), {"residential"}, got)
    assert parking.side_tags(ways[0][0], "right") is False
    assert parking._osm_ways(tmp_path, FakeGeo(), {"residential"}) == ([], {})     # no map.osm, no streets


def test_osm_streets_offline_is_empty(tmp_path, monkeypatch):
    from coupledcarla import realworld

    def fail(*a, **k):
        raise RuntimeError("no Overpass server answered")
    monkeypatch.setattr(realworld, "overpass_json", fail)
    logs = []
    assert parking.osm_streets((0, 0, 1, 1), tmp_path / "s.json", log=logs.append) == {}
    assert not (tmp_path / "s.json").exists() and "not fetched" in logs[0]


def test_buffers_cover_the_new_gaps():
    assert parking.BUFFER["hydrant"] >= 5.0 and parking.BUFFER["driveway"] >= 1.5


def test_kerb_fit_keeps_the_traffic_side_clear():
    # Salamanca's 2.0 m parking lanes: a 1.8 m car stands centred; a 2.1 m one moves to the kerb and its kerb-side
    # mirror reaches over it by 0.2 m; a 2.16 m one does not fit (it gives way to a narrower model)
    for lane, box in ((2.0, 1.8), (2.0, 1.94), (2.0, 2.1), (2.4, 2.04), (2.5, 2.5)):
        fit = parking.kerb_fit(lane, box)
        assert fit is not None, (lane, box)
        shift, a, b = fit
        traffic_edge = shift - box / 2                  # from the lane's centre, + towards the kerb
        assert traffic_edge >= -lane / 2 + parking.TRAFFIC_MARGIN - 1e-9
        kerb_edge = shift + box / 2
        assert kerb_edge - lane / 2 <= parking.KERB_OVERHANG + 1e-9
        assert shift + b < lane / 2 and shift + a > -lane / 2         # the tested part is inside the lane
    assert abs(parking.kerb_fit(2.0, 1.8)[0]) < 1e-9 and parking.kerb_fit(2.4, 1.8)[0] == 0.0
    assert parking.kerb_fit(2.0, 2.16) is None and parking.kerb_fit(2.0, 2.54) is None


def test_chooser_fit_draws_a_narrower_car():
    cars = {"N1": ("hatchback", "grey", []), "N2": ("hatchback", "red", []), "W1": ("suv", "grey", [])}
    sizes = {"N1": (3.8, 1.8, 1.5), "N2": (4.2, 1.9, 1.5), "W1": (5.6, 2.42, 2.0)}
    cat = SimpleNamespace(size=lambda m: sizes[m])
    ch = parking.Chooser(cars, {"body": {"suv": 50, "hatchback": 50}, "colors": {"grey": 1, "red": 1}})
    picks = {ch.fit(i / 50.0, 2.0, cat) for i in range(50)}
    assert picks == {"N1", "N2"}
    assert ch.fit(0.5, 1.5, cat) is None


def test_japan_has_no_default_kerb_parking():
    assert not parking.DEFAULT_SIDE["japan"]
    assert parking.default_share("residential", "japan", 1) == 0.0
    assert parking.default_share("residential", "europe", 1) > 0.5
    assert parking.default_share("primary", "europe", 1) == 0.0          # arterials: only where tagged
    assert parking.region((35.65, 139.69, 35.67, 139.71)) == "japan"
    assert parking.region((40.96, -5.67, 40.97, -5.66)) == "europe"


def test_place_fleet_uses_the_regional_mix(tmp_path, monkeypatch):
    from coupledcarla import crowdpeds
    monkeypatch.setattr(crowdpeds, "locate", lambda cfg, bbox, cache=None: ("ESP", "test"))
    reg = parking.place_fleet({}, (40.96, -5.67, 40.97, -5.66), tmp_path, log=lambda m: None)
    assert reg and reg["body"] and "place_vehicles" in reg["source"]
    ch = parking.Chooser({"H": ("hatchback", "grey", []), "S": ("suv", "grey", [])}, reg)
    assert ch.weights["S"] > 0

    def boom(*a, **k):
        raise OSError("offline")
    monkeypatch.setattr(crowdpeds, "locate", boom)
    logs = []
    assert parking.place_fleet({}, (0, 0, 1, 1), tmp_path, log=logs.append) is None and logs
