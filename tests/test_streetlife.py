"""streetlife.py: bike variants and Swapfiets share, stone strips, context, bikes against facades and shop signs
facing the street (no network, no CARLA)."""
import collections
import math

import pytest

from coupledcarla import scenery, streetlife


@pytest.fixture(scope="module")
def cat10():
    return scenery.Catalog("1.0")


def test_bike_mix(cat10):
    names = [streetlife.bike_mesh(cat10, i, j) for i in range(60) for j in range(50)]
    assert all(n and n in cat10 for n in names)
    swap = sum("Swapfiets" in n for n in names) / len(names)
    assert 0.09 < swap < 0.15                                  # about 1 in 8
    men = sum("BikeMen_" in n for n in names) / len(names)
    assert 0.33 < men < 0.47
    black = sum(n.endswith("_Black") for n in names) / len(names)
    assert black > 0.33 and names == [streetlife.bike_mesh(cat10, i, j) for i in range(60) for j in range(50)]
    assert streetlife.bike_mesh(scenery.Catalog("0.9.16"), 1) is None


def test_stone_strip_sizes(cat10):
    assert streetlife.strip_mesh("clinker", 3.2, cat10) == ("SM_CC_NL_Clinker_W3", pytest.approx(1.067, abs=0.01))
    assert streetlife.strip_mesh("sett", 6.3, cat10)[0] == "SM_CC_Any_Sett_W6"
    assert streetlife.strip_mesh("clinker", 20.0, cat10)[1] == 1.25          # capped: the stones barely grow
    assert streetlife.strip_mesh("clinker", 3.0, scenery.Catalog("0.9.16")) is None


def test_context():
    near = streetlife.Near([(0.0, 0.0, "station", {}), (500.0, 0.0, "cafe", {}), (900.0, 0.0, "shop", {})])
    assert near.context(100.0, 0.0) == "station"
    assert near.context(520.0, 0.0) == "cafe" and near.context(905.0, 10.0) == "shop"
    assert near.context(700.0, 0.0) == "home"


class Placer:
    def __init__(self, cat):
        self.cat, self.items, self.bases, self.mesh_index = cat, [], [], {}
        self.counts = collections.defaultdict(int)
        self.ground = lambda x, y: 0.0

    def add(self, kind, mesh, cx, cy, yaw, scale, sink=0.0, tilt=None, z=None, **kw):
        idx = self.mesh_index.setdefault(mesh, len(self.mesh_index))
        it = [idx, cx, cy, z or 0.0, yaw, scale, kind]
        self.items.append(it)
        self.bases.append((cx, cy, 0.0))
        return it

    def on_lane(self, x, y, z=0.0, masks=None):
        return y < -6.0          # a road south of the building


def test_bikes_against_a_facade_lean_on_it(cat10):
    pytest.importorskip("shapely")
    from shapely.geometry import Polygon
    pl = Placer(cat10)
    shop = Polygon([(0, 0), (20, 0), (20, 10), (0, 10)])
    near = streetlife.Near([(10.0, -2.0, "station", {})])
    taken = streetlife.Taken(pl)

    def free(x, y, r=0.6, masks=None):
        return not shop.contains(__import__("shapely.geometry", fromlist=["Point"]).Point(x, y)) and y > -6.0
    got = streetlife.parked_bikes(pl, cat10, [{"poly": shop}], near, taken, free)
    assert got.get("facades", 0) >= 5
    from shapely.geometry import Point
    for idx, x, y, z, yaw, s, kind in pl.items:
        assert not shop.contains(Point(x, y))
        r = math.radians(yaw)
        ends = [Point(x + math.cos(r) * t, y + math.sin(r) * t) for t in (-0.95, 0.0, 0.95)]
        assert min(shop.exterior.distance(e) for e in ends) < 0.6       # along a wall (parallel, angled or nose-in)
        assert not any(shop.contains(e) for e in ends)
        # the wall is on the bike's left (Unreal: left = yaw - 90): stepping that way gets closer to the building
        lx, ly = x + math.cos(math.radians(yaw - 90)) * 0.5, y + math.sin(math.radians(yaw - 90)) * 0.5
        assert shop.exterior.distance(Point(lx, ly)) < shop.exterior.distance(Point(x, y)) or \
            shop.contains(Point(lx, ly))


def test_shop_sign_faces_the_street(cat10):
    pytest.importorskip("shapely")
    from shapely.geometry import Polygon
    pl = Placer(cat10)
    shop = Polygon([(0, 0), (20, 0), (20, 10), (0, 10)])
    n = streetlife.shop_signs(pl, cat10, [{"poly": shop}], [(8.0, -3.0, "cafe", {"amenity": "cafe"}),
                                                            (9.0, -3.0, "shop", {"shop": "bakery"})])
    assert n == 1            # one sign per wall
    idx, x, y, z, yaw, s, kind = pl.items[0]
    assert abs(y) < 0.1 and 1.5 < x < 18.5 and z == pytest.approx(2.9)
    # the face is the mesh's Unreal -y, i.e. direction yaw - 90: south, out of the wall, towards the road
    fx, fy = math.cos(math.radians(yaw - 90)), math.sin(math.radians(yaw - 90))
    assert fy == pytest.approx(-1.0, abs=1e-6)
    assert [m for m, i in pl.mesh_index.items()] == ["SM_CC_NL_ShopSign_cafe"]


def test_level_paving_reads_the_twin_marker(tmp_path):
    x = tmp_path / "map.xodr"
    x.write_text('<OpenDRIVE><header name="T"><userData code="twinPaving" value="clinker,sett"/></header></OpenDRIVE>')
    assert streetlife.level_paving(x) == {"clinker", "sett"}
    x.write_text('<OpenDRIVE><header name="T"/></OpenDRIVE>')
    assert streetlife.level_paving(x) == set()


class _Geo:
    def to_carla(self, lat, lon):          # the tests use metres directly
        return lon, lat


def test_bike_parks_filled_to_their_capacity_by_context(cat10):
    pytest.importorskip("shapely")
    pl = Placer(cat10)
    taken = streetlife.Taken(pl)

    def free(x, y, r=0.6, masks=None):
        return y > -6.0
    near = streetlife.Near([(0.0, 300.0, "station", {})])
    racks = [(0.0, 300.0, 100, 0.0), (500.0, 20.0, None, None)]      # a station's bike park, a stand of unknown size
    got = streetlife.parked_bikes(pl, cat10, [], near, taken, free, racks=racks)
    station = [it for it in pl.items if abs(it[2] - 300.0) < 40.0]
    home = [it for it in pl.items if abs(it[1] - 500.0) < 40.0]
    assert len(station) == 90 and len(home) == round(10 * 0.45)       # 100 x 0.9; 10 x 0.45
    assert got["bike parks"] == len(station) + len(home)
    assert all(it[2] > -6.0 for it in pl.items)                        # never on the road
    xs = sorted({round(it[1], 2) for it in station})
    assert len(xs) == 12 and xs[1] - xs[0] == pytest.approx(0.65, abs=0.01)   # rows of 12, 0.65 m apart
    # a place where few people cycle: thinned
    pl2 = Placer(cat10)
    streetlife.parked_bikes(pl2, cat10, [], near, streetlife.Taken(pl2), free, racks=racks[:1], share=0.1)
    assert len(pl2.items) == 9


def test_campus_context_and_racks_from_landuse(cat10):
    pytest.importorskip("shapely")
    lu = {"polygons": [{"kind": "campus", "ring": [[0, 0], [0, 100], [100, 100], [100, 0], [0, 0]]}],
          "bike_parking": [[50.0, 50.0, 40, [[48, 40], [48, 60], [52, 60], [52, 40], [48, 40]]], [300.0, 0.0, None, None]]}
    geo = _Geo()
    near = streetlife.Near([])
    near.campus = streetlife.campus_test(lu, geo)
    assert near.context(50.0, 50.0) == "campus" and near.context(500.0, 500.0) == "home"
    racks = streetlife.bike_racks(lu, geo)
    assert racks[0][:3] == (50.0, 50.0, 40) and racks[0][3] == pytest.approx(0.0, abs=1e-6)   # its long side
    assert racks[1] == (0.0, 300.0, None, None, None)
    assert streetlife.campus_test({"polygons": []}, geo) is None


def test_bike_share_by_place():
    assert streetlife.bike_share("NLD", [51.43, 5.47, 51.45, 5.49]) == 1.0
    esp = streetlife.bike_share("ESP", [40.96, -5.67, 40.97, -5.66])
    assert 0.03 <= esp < 0.3


# --- v4: country profiles, indoor bike parks, keep-outs, a free walkway, CARLA's own bikes -----------------------

def test_country_profiles():
    assert streetlife.bike_profile("NLD")["name"] == "NL" and streetlife.bike_profile(None, "NL")["name"] == "NL"
    jp = streetlife.bike_profile("JPN")
    assert jp["name"] == "JP" and jp["swapfiets"] == 0.0 and jp["lamp"] == 0.0 and "station" in jp["full"]
    assert streetlife.bike_profile("DEU")["swapfiets"] == pytest.approx(0.02)
    assert streetlife.bike_profile("ESP")["swapfiets"] == 0.0 and streetlife.bike_profile("ESP")["name"] == "other"


def test_japanese_bikes_mix(cat10):
    jp = streetlife.bike_profile("JPN")
    names = [streetlife.bike_mesh(cat10, i, j, profile=jp) for i in range(40) for j in range(40)]
    assert not any("Swapfiets" in n for n in names)
    assert sum("BikeMen_" in n for n in names) / len(names) < 0.22           # mostly step-through mamachari
    assert sum(n.endswith("_Grey") for n in names) > sum(n.endswith("_Black") for n in names) * 0.9


def _station_street(cat10, profile, share=1.0):
    from shapely.geometry import Polygon
    pl = Placer(cat10)
    shops = [{"poly": Polygon([(x, 0), (x + 20, 0), (x + 20, 10), (x, 10)])} for x in range(0, 200, 25)]
    near = streetlife.Near([(100.0, -3.0, "station", {})])

    def free(x, y, r=0.6, masks=None):
        return y > -6.0 and not any(b["poly"].contains(__import__("shapely.geometry", fromlist=["Point"])
                                                       .Point(x, y)) for b in shops)
    racks = [(100.0, 40.0, 200, 0.0)]           # the station's bike park, behind the shops
    got = streetlife.parked_bikes(pl, cat10, shops, near, streetlife.Taken(pl), free, racks=racks, share=share,
                                  profile=profile)
    return got


def test_japan_parks_its_bikes_at_the_station_not_loose(cat10):
    pytest.importorskip("shapely")
    nl = _station_street(cat10, streetlife.bike_profile("NLD"))
    jp = _station_street(cat10, streetlife.bike_profile("JPN"), share=0.4)
    assert nl.get("facades", 0) >= 20                      # Dutch: rows against the facades near the station
    assert jp.get("facades", 0) <= nl["facades"] / 4       # Japan: the station area is a no-parking zone
    # the station's bike park full whatever the place's cycling: 150 (RACK_MAX_BIKES) x 0.9
    assert jp["bike parks"] == round(streetlife.RACK_MAX_BIKES * streetlife.RACK_OCCUPANCY["station"])


def test_indoor_bike_parks_are_left_out():
    lu = {"bike_parking": [[0.0, 0.0, 3000, None, {"bicycle_parking": "building"}],
                           [10.0, 0.0, 50, None, {"bicycle_parking": "stands", "location": "underground"}],
                           [20.0, 0.0, 20, None, {"bicycle_parking": "two-tier", "layer": "-1"}],
                           [30.0, 0.0, 12, None, {"bicycle_parking": "stands", "covered": "yes"}],
                           [40.0, 0.0, 8, None]]}             # a version-3 cache: no tags
    skipped = {}
    racks = streetlife.bike_racks(lu, _Geo(), skipped)
    assert [r[2] for r in racks] == [12, 8] and skipped == {"indoor": 3}
    assert racks[0][4] == "stands" and racks[1][4] is None


def test_no_bikes_in_doors_crosswalks_or_cycle_tracks(cat10):
    pytest.importorskip("shapely")
    from shapely.geometry import LineString, Point, Polygon
    shop = Polygon([(0, 0), (60, 0), (60, 10), (0, 10)])
    near = streetlife.Near([(30.0, -3.0, "station", {})])
    doors = streetlife.door_points([{"poly": shop}], [(12.0, 5.0, "shop", {}), (45.0, 9.0, "cafe", {})])
    assert doors == [(12.0, 0.0), (45.0, 10.0)]            # on the facade nearest each shop
    crossing = Polygon([(28, -6), (34, -6), (34, -0.5), (28, -0.5)])
    keep = streetlife.KeepOut([(Point(x, y).buffer(streetlife.DOOR_R), "doors") for x, y in doors]
                              + [(crossing.buffer(streetlife.CROSSING_BUFFER), "crossings"),
                                 (LineString([(-5, -20), (-5, 30)]).buffer(streetlife.CYCLE_TRACK_BUFFER),
                                  "cycle tracks")])
    assert keep.kinds == {"doors": 2, "crossings": 1, "cycle tracks": 1}

    def free(x, y, r=0.6, masks=None):
        return y > -6.0 and not shop.contains(Point(x, y))
    for k in (None, keep):
        pl = Placer(cat10)
        streetlife.parked_bikes(pl, cat10, [{"poly": shop}], near, streetlife.Taken(pl), free, keep=k)
        pts = [Point(it[1] + math.cos(math.radians(it[4])) * t, it[2] + math.sin(math.radians(it[4])) * t)
               for it in pl.items for t in (-0.75, 0.0, 0.75)]
        blocked = sum(1 for p in pts if keep(p.x, p.y))
        if k is None:
            assert blocked > 0                              # without keep-outs bikes stand in the door and crossing
        else:
            assert blocked == 0 and len(pl.items) > 5


def test_a_walkway_stays_free_beside_facade_bikes(cat10):
    pytest.importorskip("shapely")
    from shapely.geometry import Point, Polygon
    shop = Polygon([(0, 0), (40, 0), (40, 10), (0, 10)])
    near = streetlife.Near([(20.0, -1.0, "station", {})])

    def narrow(x, y, r=0.6, masks=None):        # 1.6 m of pavement south of the shop, then the road
        return y > -1.6 and not shop.contains(Point(x, y))
    pl = Placer(cat10)
    got = streetlife.parked_bikes(pl, cat10, [{"poly": shop}], near, streetlife.Taken(pl), narrow)
    assert not [it for it in pl.items if it[2] < 0.0]      # none on the south wall: no walkway would be left
    assert got.get("no_walkway", 0) > 0
    assert got.get("facades", 0) > 0                       # the other walls (their pavements wide) have them


def test_facade_rows_have_varied_angles(cat10):
    pytest.importorskip("shapely")
    from shapely.geometry import Polygon
    pl = Placer(cat10)
    blds = [{"poly": Polygon([(x, 0), (x + 30, 0), (x + 30, 12), (x, 12)])} for x in range(0, 900, 45)]
    near = streetlife.Near([(450.0, -3.0, "station", {})])
    near.campus = lambda x, y: True

    def free(x, y, r=0.6, masks=None):
        return not any(b["poly"].contains(__import__("shapely.geometry", fromlist=["Point"]).Point(x, y))
                       for b in blds)
    streetlife.parked_bikes(pl, cat10, blds, near, streetlife.Taken(pl), free)
    rel = collections.Counter()
    for it in pl.items:
        a = (it[4] % 90)
        rel[min(int(round(min(a, 90 - a) / 15)), 3)] += 1
    assert rel[0] > 0 and (rel[2] + rel[3]) > 0             # parallel (or nose-in) rows and angled ones


def test_carla_bikes_join_the_mix_under_their_own_names(tmp_path, monkeypatch):
    f = tmp_path / "bikes.json"
    f.write_text('{"meshes": {"SM_Ebike": {"path": "/Game/X/SM_Ebike.SM_Ebike", '
                 '"1.0": {"ext": [0.9, 0.3, 0.55], "off": [0, 0, 0.55]}}, '
                 '"SM_RoadBike": {"path": "/Game/X/SM_RoadBike.SM_RoadBike", '
                 '"1.0": {"ext": [0.8, 0.2, 0.5], "off": [0, 0, 0.5]}}}}')
    monkeypatch.setattr(streetlife, "CARLA_BIKES", f)
    cat = scenery.Catalog("1.0")
    assert streetlife.carla_bikes(cat) == ["parked/SM_Ebike", "parked/SM_RoadBike"]
    assert "SM_Ebike" not in cat                            # gbfs.py's shared bikes keep their choice
    assert streetlife.carla_bikes(scenery.Catalog("0.9.16")) == []
    other = streetlife.bike_profile("ESP")
    names = [streetlife.bike_mesh(cat, i, j, profile=other) for i in range(40) for j in range(20)]
    e, r = names.count("parked/SM_Ebike") / len(names), names.count("parked/SM_RoadBike") / len(names)
    assert 0.25 < e + r < 0.45 and e > 0.1 and r > 0.1            # both of CARLA's bikes
    nl = [streetlife.bike_mesh(cat, i, j) for i in range(40) for j in range(20)]
    assert 0.02 < sum(n.startswith("parked/") for n in nl) / len(nl) < 0.11
    x, y, z, yaw = cat.place("parked/SM_Ebike", 1.0, 2.0, 0.0, 0.0, 1.0)
    assert z == pytest.approx(0.0)


def test_keep_outs_of_a_map(tmp_path, monkeypatch):
    pytest.importorskip("shapely")
    import json
    from shapely.geometry import Polygon
    from coupledcarla import stoplines
    (tmp_path / "map.xodr").write_text("<OpenDRIVE/>")
    (tmp_path / "real").mkdir()
    # _Geo: (lat, lon) -> (x = lon, y = lat); a cycleway along y = 0 from x = -50 to 10
    (tmp_path / "real" / "cycletracks.json").write_text(json.dumps({"ways": [
        {"id": 1, "tags": {"highway": "cycleway"}, "geom": [[0.0, -50.0], [0.0, 10.0]]}]}))
    # a crosswalk in OpenDRIVE x, y (CARLA's y is -y): 20-26 m east, 3-9 m north in OpenDRIVE
    monkeypatch.setattr(stoplines, "crossings", lambda d, cache=True, log=print: [[(20, 3), (26, 3), (26, 9), (20, 9)]])
    shop = {"poly": Polygon([(40, 0), (60, 0), (60, 10), (40, 10)])}
    keep = streetlife.keep_outs(tmp_path, _Geo(), [(50.0, 5.0, "shop", {})], [shop], {"entrances": [[-20.0, 30.0]]})
    assert keep.kinds == {"crossings": 1, "doors": 2, "cycle tracks": 1}
    assert keep(23.0, -6.0) and not keep(23.0, 6.0)          # the crosswalk at CARLA y -3..-9 (and 1.5 m round it)
    assert keep(30.0, -20.0) and not keep(30.0, -22.0)       # the OSM entrance
    assert keep(-30.0, 1.0) and not keep(-30.0, 3.0)         # on the cycle track
    assert keep(50.0, 0.3) or keep(50.0, 9.7)                # the shop's door on its nearest facade
