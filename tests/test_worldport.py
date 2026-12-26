"""Port tiles anywhere in the world from global open data (coupledcarla/worldport.py), the ports of
experiments/ports.yaml (coupledcarla/ports.py) and their use in a map's scenery (no network, no CARLA)."""
import json
import math
from pathlib import Path

import numpy as np
import pytest
import yaml
from shapely.geometry import LineString, Point, box

from coupledcarla import porttile, ports, realworld, worldport as wp

REPO = Path(__file__).resolve().parent.parent
LAT, LON = 35.893, 14.518            # a point at Valletta (UTM 33N)


def test_utm_zone_and_box():
    assert wp.utm_epsg(35.893, 14.518) == 32633
    assert wp.utm_epsg(-33.97, 151.21) == 32756              # southern hemisphere
    assert wp.utm_epsg(58.3, -134.4) == 32608
    s, w, n, e = wp.box_latlon(LAT, LON, 8.0)
    fr = wp.Frame(32633)
    (x0, y0), (x1, y1) = fr.xy(w, s), fr.xy(e, n)
    assert x1 - x0 == pytest.approx(8000, rel=0.01) and y1 - y0 == pytest.approx(8000, rel=0.01)
    lon, lat = fr.lonlat(*fr.xy(LON, LAT))
    assert (lat, lon) == pytest.approx((LAT, LON), abs=1e-9)


def test_sea_lies_right_of_the_coastline():
    area = box(0, 0, 1000, 1000)
    coast = LineString([(-50, 500), (1050, 500)])           # running east: land on its left (north), sea south
    sea = wp.sea_faces([coast], area)
    assert len(sea) == 1 and sea[0].contains(Point(500, 200)) and sea[0].area == pytest.approx(5e5)
    sea = wp.sea_faces([LineString(coast.coords[::-1])], area)     # running west: the sea is north
    assert len(sea) == 1 and sea[0].contains(Point(500, 800))
    island = LineString([(400, 400), (600, 400), (600, 600), (400, 600), (400, 400)])   # anticlockwise: land inside
    sea = wp.sea_faces([island], area)
    assert len(sea) == 1 and sea[0].area == pytest.approx(1e6 - 4e4) and not sea[0].contains(Point(500, 500))
    assert wp.sea_faces([], area) == []                      # no coastline through the box: no sea


def osm_answer(fr):
    """An Overpass answer: a coastline running east along the middle (sea south), a harbour basin and a pond north."""
    def way(i, tags, pts):
        geom = []
        for x, y in pts:
            lon, lat = fr.lonlat(x, y)
            geom.append({"lat": lat, "lon": lon})
        return {"type": "way", "id": i, "tags": tags, "geometry": geom}
    cx, cy = fr.xy(LON, LAT)
    sq = lambda x0, y0, x1, y1: [(x0, y0), (x1, y0), (x1, y1), (x0, y1), (x0, y0)]   # noqa: E731
    return {"elements": [
        way(1, {"natural": "coastline"}, [(cx - 6000, cy), (cx + 6000, cy)]),
        way(2, {"natural": "water", "water": "harbour"}, sq(cx - 300, cy - 1, cx + 300, cy + 400)),
        way(3, {"natural": "water", "water": "pond"}, sq(cx + 1500, cy + 1500, cx + 1550, cy + 1550)),
        way(4, {"natural": "water"}, sq(cx - 2000, cy + 50, cx - 1700, cy + 250)),      # untyped, 0.06 km2, inland
        {"type": "node", "id": 5, "lat": LAT, "lon": LON, "tags": {"seamark:type": "buoy_lateral"}}]}, (cx, cy)


def test_water_layers_and_navigable_water():
    fr = wp.Frame(32633)
    osm, (cx, cy) = osm_answer(fr)
    area = box(cx - 4000, cy - 4000, cx + 4000, cy + 4000)
    sea, bodies = wp.water_layers(osm, fr, area)
    assert len(sea) == 1 and sea[0].contains(Point(cx, cy - 100))
    kinds = sorted(k for _, k, _ in bodies)
    assert kinds == ["harbour", "pond", "water"]
    nav = wp.navigable_union(sea, bodies)
    assert nav.contains(Point(cx, cy + 200))                 # the harbour basin, north of the coastline
    assert not nav.contains(Point(cx + 1525, cy + 1525))     # the pond
    assert not nav.contains(Point(cx - 1850, cy + 150))      # untyped water away from the sea: not the port's


def make_world_tile(folder):
    """A world tile folder as worldport.fetch leaves it (no network): coverage, OSM, a flat 6 m terrain and a GEBCO
    bed that deepens southward (its northern half reaches over the shore: -1 m, too shallow for a bed)."""
    fr = wp.Frame(32633)
    osm, (cx, cy) = osm_answer(fr)
    (folder / "osm.json").write_text(json.dumps(osm))
    (folder / "osm_port.geojson").write_text(json.dumps({"type": "FeatureCollection", "features": []}))
    half = 2000.0
    lon0, lat0 = fr.lonlat(cx - half, cy - half)
    lon1, lat1 = fr.lonlat(cx + half, cy + half)
    cov = {"tile": folder.name, "kind": "world", "crs": "EPSG:32633",
           "box_xy": [cx - half, cy - half, cx + half, cy + half], "box_latlon": [lat0, lon0, lat1, lon1],
           "sources": {}}
    (folder / "coverage.json").write_text(json.dumps(cov))
    n = 2 ** 10 * 256       # a Web Mercator Dem at zoom 10 that covers the tile: 6 m everywhere
    x0 = int((LON + 180.0) / 360.0 * n) - 64
    y0 = int((1.0 - math.log(math.tan(math.radians(LAT)) + 1 / math.cos(math.radians(LAT))) / math.pi) / 2 * n) - 64
    realworld.Dem(np.full((128, 128), 6.0), "merc", {"zoom": 10, "x0": x0, "y0": y0, "source": "terrarium"}).save(
        folder / "dem.npz")
    lats = np.linspace(lat0 - 0.01, lat1 + 0.01, 12)
    lons = np.linspace(lon0 - 0.01, lon1 + 0.01, 12)
    z = np.repeat(np.r_[np.linspace(-40.0, -10.0, 6), np.full(6, -1.0)][:, None], 12, axis=1)   # rows from the south
    np.savez_compressed(folder / "bed_gebco.npz", lat0=lats[0], lon0=lons[0], dlat=lats[1] - lats[0],
                        dlon=lons[1] - lons[0], z=z)
    return fr, (cx, cy)


def test_build_water_marks_every_source(tmp_path):
    fr, (cx, cy) = make_world_tile(tmp_path)
    st = wp.build_water(tmp_path, log=lambda *_: None)
    z = np.load(tmp_path / "water_5m.npz")
    assert str(z["crs"]) == "EPSG:32633" and float(z["sea_level"]) == 0.0 and float(z["cell"]) == wp.CELL_M
    src, h, nav = z["source"], z["height"], z["navigable"]
    land = ~z["water"]
    assert (src[land] == porttile.SRC_LAND_TILES).all() and np.allclose(h[land], 6.0)
    assert set(np.unique(src[nav])) <= {porttile.SRC_BED_GEBCO, porttile.SRC_BED_ESTIMATED, porttile.SRC_BED_ASSUMED}
    assert (src[nav] == porttile.SRC_BED_GEBCO).mean() > 0.5
    assert (h[nav] <= -wp.BED_MIN_DEPTH_M + 1e-4).all()            # no bed shallower than the minimum
    assert np.isnan(h[z["water"] & ~nav]).all()                     # the pond and the inland water: no bed
    est = st["navigable_by_bed_source_km2"][porttile.SOURCES[porttile.SRC_BED_ESTIMATED]]
    assert est > 0                                                  # the harbour north of the shore: estimated
    geo = json.loads((tmp_path / "water_map.geojson").read_text())["features"]
    assert len(geo) == 1 and geo[0]["properties"]["level_m"] == 0.0


def test_port_tile_reads_a_world_tile(tmp_path):
    fr, (cx, cy) = make_world_tile(tmp_path)
    wp.build_water(tmp_path, log=lambda *_: None)
    tile = porttile.PortTile(tmp_path)
    assert tile.crs == "EPSG:32633" and tile.sea_level == 0.0

    def to_latlon(x, y):                                            # a stand-in map frame: UTM less the centre
        lon, lat = fr.lonlat(x + cx, cy - y)
        return lat, lon
    tile.bind(to_latlon, (-1500, -1500, 1500, 1500))
    assert tile.classify(0.0, 1000.0, 100.0) == "water"            # CARLA y south: the sea
    assert tile.classify(1000.0, -1000.0, 100.0) == "land"
    assert tile.land_height(1000.0, -1000.0) == pytest.approx(6.0)  # the terrain tiles count as land
    dam = box(900, -1100, 1100, -900)                               # on land from the terrain tiles: not a survey
    assert tile.crest(dam, 0.0) is None                             # its crest is assumed, not measured
    assert tile.navigable_xy(cx, cy - 500) and not tile.navigable_xy(cx + 1000, cy + 1000)
    assert len(tile.map_water()) == 1


def test_channel_line_and_lanes_follow_a_channel(tmp_path):
    n, cell = 400, 5.0
    nav = np.zeros((n, n), bool)
    nav[180:220, :] = True                                          # a 200 m channel running east-west
    np.savez(tmp_path / "water_5m.npz", height=np.where(nav, -10.0, 2.0).astype("float32"),
             source=np.where(nav, 8, 6).astype("uint8"), water=nav, navigable=nav, x0=0.0, y1=2000.0, cell=cell,
             crs="EPSG:32633", sea_level=0.0)
    tile = porttile.PortTile(tmp_path)
    line = wp.channel_line(tile, (200.0, 400.0, 1800.0, 1600.0))
    (xa, ya), (xb, yb), L = line
    assert L >= 1500 and abs(ya - 1000) <= 40 and abs(yb - 1000) <= 40      # along the channel's middle
    off, ab, ba = wp.lanes(tile, line)
    assert 20 <= off <= 60
    right = ab[0][1] < ya if xb > xa else ab[0][1] > ya             # a -> b keeps to its right
    assert right and ba[0] == pytest.approx((xb - (ab[1][0] - xb), yb - (ab[1][1] - yb)))
    narrow = nav.copy()
    narrow[:, :] = False
    narrow[195:205, :] = True                                       # 50 m: too narrow to keep clear of the banks
    np.savez(tmp_path / "water_5m.npz", height=np.zeros((n, n), "float32"), source=np.zeros((n, n), "uint8"),
             water=narrow, navigable=narrow, x0=0.0, y1=2000.0, cell=cell, crs="EPSG:32633", sea_level=0.0)
    assert wp.channel_line(porttile.PortTile(tmp_path), (200.0, 400.0, 1800.0, 1600.0)) is None


def test_gebco_csv_and_bilinear():
    text = "latitude,longitude,elevation\ndegrees_north,degrees_east,m\n" + "\n".join(
        f"{la},{lo},{-10 * i - j}" for i, la in enumerate((1.0, 1.5)) for j, lo in enumerate((2.0, 2.5, 3.0)))
    lat0, lon0, dlat, dlon, z = wp.parse_gebco_csv(text)
    assert (lat0, lon0, dlat, dlon) == (1.0, 2.0, 0.5, 0.5) and z.shape == (2, 3)
    assert wp.bilinear(lat0, lon0, dlat, dlon, z, 1.25, 2.25) == pytest.approx(-5.5)
    assert np.isnan(wp.bilinear(lat0, lon0, dlat, dlon, z, 0.0, 2.0))


def test_a_floor_raises_low_terrain():
    d = realworld.Dem(np.array([[-20.0, 0.5], [3.0, 8.0]]), "merc", {"zoom": 10, "x0": 0, "y0": 0})
    realworld.floored(d, 1.0)
    assert d.z.tolist() == [[1.0, 1.0], [3.0, 8.0]] and d.meta["floor_raised_share"] == 0.5
    assert realworld.floored(d, None) is d


def test_a_cached_floor_is_kept_and_fetched_again_when_it_no_longer_holds(tmp_path, monkeypatch):
    pulls = []

    def tiles(bbox, zoom=15):
        pulls.append(1)
        return realworld.Dem(np.array([[-20.0, 0.5], [3.0, 8.0]], dtype=np.float32), "merc",
                             {"zoom": 10, "x0": 0, "y0": 0, "voids": realworld.TERRARIUM_VOIDS_VERSION})
    monkeypatch.setattr(realworld, "_terrarium", tiles)
    path, box = tmp_path / "dem.npz", (-33.04, -71.63, -33.03, -71.62)
    assert float(realworld.dem(box, path)[0].z.min()) == -20.0 and len(pulls) == 1
    assert float(realworld.dem(box, path, floor=1.0)[0].z.min()) == 1.0 and len(pulls) == 1    # raised in the cache
    assert float(realworld.dem(box, path, floor=1.0)[0].z.min()) == 1.0 and len(pulls) == 1
    assert float(realworld.dem(box, path, floor=2.0)[0].z.min()) == 2.0 and len(pulls) == 2    # another floor
    assert float(realworld.dem(box, path)[0].z.min()) == -20.0 and len(pulls) == 3             # no floor any more
    d = realworld.Dem.load(path)                    # from before the voids were filled: a floor may hide one
    d.meta.pop("voids")
    realworld.floored(d, 1.0).save(path)
    realworld.dem(box, path, floor=1.0)
    assert len(pulls) == 4


# -- the ports -------------------------------------------------------------------------------------------------------

def catalogue():
    return yaml.safe_load((REPO / "experiments" / "ports.yaml").read_text())


def test_ports_three_per_continent_one_of_each_size():
    from coupledcarla.cities import ISO2
    cat = catalogue()
    ps = cat["ports"]
    assert len(ps) == 18 and len({p["slug"] for p in ps}) == 18
    for cont in ("Africa", "Asia", "Europe", "North America", "South America", "Oceania"):
        here = [p for p in ps if p["continent"] == cont]
        assert sorted(p["size"] for p in here) == ["large", "medium", "small"], cont
        big = {p["size"]: p["population"] for p in here}
        assert big["large"] > big["medium"] > big["small"], cont
    cities = {c["slug"] for c in yaml.safe_load((REPO / "experiments" / "cities.yaml").read_text())["cities"]}
    assert not cities & {p["slug"] for p in ps}                  # a port's map is not a city's map
    assert all(p["country"] in ISO2 and p["drive"] in ("left", "right") and p["role"] in cat["role_ships"] for p in ps)


def test_generated_experiments_match_the_catalogue():
    """experiments/ports/<slug>.yaml is what ports.experiment makes of experiments/ports.yaml (regenerate with
    python -m coupledcarla.ports --no-build), and every experiment loads and validates."""
    from coupledcarla import config, validate
    cat = catalogue()
    for p in cat["ports"]:
        path = REPO / "experiments" / "ports" / f"{p['slug']}.yaml"
        assert yaml.safe_load(path.read_text()) == ports.experiment(p, cat), p["slug"]
        for f in (path, path.with_name(f"{p['slug']}_ships.yaml")):
            if f.exists():
                cfg = config.load(f)
                assert cfg["map"]["scenery"]["port_tile"] == f"~/port-twin/{p['slug']}"
                assert cfg["map"]["name"] == p["slug"]                 # the driver and the ships share one map
                rep, _ = validate.check(yaml.safe_load(f.read_text()), cfg, roads=False, participants=[])
                errs = [e for e in rep.items if e[0] == "error"]
                assert not errs, (f.name, errs)


def test_ships_fleet_fits_the_fairway():
    cat = catalogue()
    p = next(p for p in cat["ports"] if p["role"] == "container")
    fw = {"length_m": 500.0, "offset_m": 40.0, "a_to_b": [[0, 0], [0, 0.01]], "b_to_a": [[0, 0.01], [0, 0]],
          "source": "channel_centreline"}
    f = ports.fleet(p, cat, fw)
    assert [s["hull"] for s in f] == ["feeder", "feeder"]           # a 230 m KCS needs 575 m x 2.5: too long here
    assert f[0]["route"] == fw["a_to_b"] and f[1]["route"] == fw["b_to_a"] and f[1]["start_s"] > 0
    one = ports.fleet(p, cat, dict(fw, offset_m=0.0, length_m=3000.0))
    assert [s["hull"] for s in one] == ["kcs", "feeder"] and one[1]["route"] == fw["a_to_b"]   # one lane: same way
    assert ports.fit_hull("cruise", 50.0) == "tug"


def lane_tile(folder, nav, cell=5.0):
    """A tile of the navigable cells nav near the equator of zone 33: what a lane's check reads."""
    fr = wp.Frame(32633)
    np.savez(folder / "water_5m.npz", height=np.where(nav, -10.0, 2.0).astype("float32"),
             source=np.where(nav, 8, 6).astype("uint8"), water=nav, navigable=nav, x0=400000.0, y1=3990000.0, cell=cell,
             crs="EPSG:32633", sea_level=0.0)

    def ll(x, y):
        lon, lat = fr.lonlat(400000.0 + x, 3990000.0 - y)
        return [round(float(lat), 6), round(float(lon), 6)]
    return ll


def test_a_ships_whole_outline_starts_and_sails_in_the_water(tmp_path):
    """Halifax and others: the lane's line kept off the bank, the half of the ship behind its start lay on land."""
    nav = np.zeros((200, 500), bool)
    nav[60:140, 100:400] = True                                     # water from x = 500 to 2000 m, y = 300 to 700 m
    ll = lane_tile(tmp_path, nav)
    ships = [{"id": "ok", "hull": "feeder", "speed_kn": 7.0, "route": [ll(700, 500), ll(1950, 500)]},
             {"id": "start", "hull": "feeder", "speed_kn": 7.0, "start_s": 45.0, "route": [ll(520, 500), ll(1950, 500)]},
             {"id": "end", "hull": "feeder", "speed_kn": 7.0, "route": [ll(1100, 400), ll(1980, 400)]},
             {"id": "short", "hull": "kcs", "speed_kn": 7.0, "route": [ll(520, 600), ll(1250, 600)]}]
    got = ports.in_water(ships, tmp_path)
    assert got[0] == ships[0]                                       # no fault: as it was
    fr = wp.Frame(32633)

    def x(p):
        return fr.xy(p[1], p[0])[0] - 400000.0
    assert 500 + 70 + 10 <= x(got[1]["route"][0]) <= 500 + 70 + 20 and got[1]["speed_kn"] == 7.0
    assert got[1]["route"][1] == ships[1]["route"][1] and got[1]["start_s"] == 45.0
    assert got[2]["route"] == ships[2]["route"] and 4.0 <= got[2]["speed_kn"] < 6.0     # 880 m of lane for 300 s
    assert got[3]["hull"] in ports.SMALLER[ports.SMALLER.index("kcs") + 1:]     # too short for her even at 4 kn
    with pytest.raises(ValueError, match="no hull"):
        ports.in_water([{**ships[0], "route": [ll(100, 100), ll(300, 100)]}], tmp_path)     # a lane on land


def test_the_ports_ships_keep_to_their_tiles_water():
    """The committed files are what in_water leaves alone (where the tiles are: they are not in git)."""
    cat = catalogue()
    here = [p for p in cat["ports"] if Path(ports.tile_dir(p, cat)).expanduser().joinpath("water_5m.npz").exists()]
    if not here:
        pytest.skip("no port tiles on this machine")
    for p in here:
        fleet = yaml.safe_load((REPO / "experiments" / "ports" / f"{p['slug']}_ships.yaml").read_text())["ships"]["fleet"]
        assert ports.in_water(fleet, ports.tile_dir(p, cat)) == fleet, p["slug"]


def test_port_tile_water_becomes_the_maps_water(tmp_path):
    from shapely.geometry import Polygon
    from coupledcarla import scenery
    fr, (cx, cy) = make_world_tile(tmp_path)
    wp.build_water(tmp_path, log=lambda *_: None)

    class Net:
        def convertLonLat2XY(self, lon, lat):
            x, y = fr.xy(lon, lat)
            return x - cx, y - cy

    class Geo:
        net = Net()

        def to_carla(self, lat, lon):
            x, y = fr.xy(lon, lat)
            return x - cx, -(y - cy)
    s, w, n, e = wp.box_latlon(LAT, LON, 1.4)
    polys, level = scenery.port_tile_water({"port_tile": str(tmp_path)}, {"bbox": [s, w, n, e]}, Geo(), Polygon,
                                           log=lambda *_: None)
    assert level == 0.0 and polys
    assert any(p.contains(Point(0.0, 300.0)) for p in polys)         # the sea south of the coast (CARLA y south)
    assert not any(p.contains(Point(0.0, -600.0)) for p in polys)    # land north of the harbour
    assert max(p.bounds[3] for p in polys) <= 700 + scenery.PORT_SEA_MARGIN_M + 5
    assert scenery.port_tile_water({}, {"bbox": [s, w, n, e]}, Geo(), Polygon) == ([], None)


def test_ships_trial_lasts_until_every_ship_has_sailed():
    """The smoke test's ships trial runs past the last ship's start: a fleet that sets off late is not failed for it."""
    import importlib.util
    spec = importlib.util.spec_from_file_location("test_ports_tool", Path(__file__).parent.parent / "tools" / "test_ports.py")
    tool = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(tool)
    fleet = ports.fleet({"role": "container"}, {"role_ships": {"container": ["kcs", "feeder"]}},
                        {"length_m": 2000.0, "offset_m": 30.0, "a_to_b": [[0, 0], [2000, 0]],
                         "b_to_a": [[2000, 30], [0, 30]]})
    last = max(float(f.get("start_s", 0)) for f in fleet)
    assert tool.ships_duration(fleet, 40) >= last + tool.SAIL_S
    assert tool.ships_duration([{"id": "a"}], 40) == 40
