"""streetlife.py: bike variants and blue-tyre share, stone strips, context, bikes against facades and shop signs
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
    swap = sum("BlueTyre" in n for n in names) / len(names)
    assert 0.09 < swap < 0.15                                  # about 1 in 8
    men = sum("BikeMen_" in n for n in names) / len(names)
    assert 0.25 < men < 0.40                                   # 40 % of the bikes that are no e-bike
    ebike = sum("_Bike_E_" in n for n in names) / len(names)
    assert 0.13 < ebike < 0.22                                 # city e-bikes, about 18 % (2024)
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
    assert len(xs) == 12 and xs[1] - xs[0] == pytest.approx(streetlife.RACK_PITCH, abs=0.01)   # rows of 12
    # rows nose to nose in pairs, each bike a little forward or back (no longer every other one 0.35 m), an aisle
    # between the pairs
    north = sorted(round(it[2], 2) for it in station if math.cos(math.radians(it[4] - 90)) > 0.9)    # facing +y
    rows = [[y for y in north if abs(y - y0) < 0.5] for y0 in north[:1]]
    assert 0.02 < max(rows[0]) - min(rows[0]) <= 2 * streetlife.ROW_JITTER + 0.03
    assert got.get("clash", 0) == 0                                    # the designed layout never clips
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
    assert jp["name"] == "JP" and jp["bluetyre"] == 0.0 and jp["lamp"] == 0.0 and "station" in jp["full"]
    assert streetlife.bike_profile("DEU")["bluetyre"] == pytest.approx(0.02)
    assert streetlife.bike_profile("ESP")["bluetyre"] == 0.0 and streetlife.bike_profile("ESP")["name"] == "other"


def test_japanese_bikes_mix(cat10):
    jp = streetlife.bike_profile("JPN")
    names = [streetlife.bike_mesh(cat10, i, j, profile=jp) for i in range(40) for j in range(40)]
    assert not any("BlueTyre" in n for n in names)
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
    assert streetlife.carla_bikes(cat) == ["parked/SM_Ebike"]     # SM_RoadBike: data/branded_props.json
    assert "SM_Ebike" not in cat                            # gbfs.py's shared bikes keep their choice
    assert streetlife.carla_bikes(scenery.Catalog("0.9.16")) == []
    other = streetlife.bike_profile("ESP")
    names = [streetlife.bike_mesh(cat, i, j, profile=other) for i in range(40) for j in range(20)]
    e, r = names.count("parked/SM_Ebike") / len(names), names.count("parked/SM_RoadBike") / len(names)
    assert 0.25 < e < 0.45 and r == 0                              # CARLA's e-bike, never its branded road bike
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


# --- v5 (2026-12-07): no two bikes clip, none off the map's ground, the bike mesh inside its parts --------------

def _parts_meet(a, b):
    """Two placed bikes' parts (BikeSpace.shape) overlap (shapely: independent of BikeSpace's own test)."""
    from shapely.geometry import Polygon
    return any(az0 < bz1 and bz0 < az1 and Polygon(pa).intersects(Polygon(pb))
               for pa, az0, az1 in a for pb, bz0, bz1 in b)


def _clipping_pairs(cat, items, mesh_of):
    shapes = [(it[1], it[2], streetlife.BikeSpace.shape(streetlife.bike_parts(cat, mesh_of(it)), it[1], it[2], it[4]))
              for it in items]
    bad = []
    for i in range(len(shapes)):
        for j in range(i + 1, len(shapes)):
            if math.hypot(shapes[i][0] - shapes[j][0], shapes[i][1] - shapes[j][1]) < 2.6 and \
                    _parts_meet(shapes[i][2], shapes[j][2]):
                bad.append((i, j))
    return bad


def test_the_bike_mesh_stays_inside_its_parts():
    import sys
    from pathlib import Path
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "tools"))
    sp = pytest.importorskip("street_props")
    np = pytest.importorskip("numpy")
    for step_through, ebike in ((True, False), (False, False), (True, True)):
        m, extra = sp.dutch_bike("FrameBlack", step_through, ebike=ebike)
        V = np.concatenate([v for v, _n, _uv, _i in m.merged().values()]).astype(float)
        V[:, 1] *= -1                                          # Unreal sees (x, -y, z)
        inside = np.zeros(len(V), bool)
        for u0, u1, v0, v1, z0, z1 in streetlife.BIKE_PARTS:
            inside |= ((V[:, 0] >= u0 - 0.005) & (V[:, 0] <= u1 + 0.005) & (V[:, 1] >= v0 - 0.005)
                       & (V[:, 1] <= v1 + 0.005) & (V[:, 2] >= z0 - 0.005) & (V[:, 2] <= z1 + 0.005))
        assert inside.all(), V[~inside][:5]
        assert extra["lods"][1][1] <= 0.1                      # the full mesh to about 20 m


def test_neighbouring_bikes_never_clip(cat10):
    """Racks a bike every RACK_PITCH m, stands with two bikes a hoop, nose-in and angled rows against facades, lamp
    posts: no two bikes' parts meet (before 2026-12-07 rows of 0.65 m clipped with 0.70 m bars)."""
    pytest.importorskip("shapely")
    from shapely.geometry import Point, Polygon
    pl = Placer(cat10)
    for k in range(6):                                          # six stands of six hoops by the station
        pl.add("furniture", "SM_CC_NL_Nietje_x6", 40.0 + k * 3.0, -3.0, 0.0, 1.0)
    for k in range(4):
        pl.add("lamp", "SM_CC_NL_LampTopLed6", 10.0 + k * 8.0, -4.0, 0.0, 1.0)
    blds = [{"poly": Polygon([(x, 0), (x + 20, 0), (x + 20, 10), (x, 10)])} for x in range(0, 200, 24)]
    near = streetlife.Near([(60.0, -3.0, "station", {})])

    def free(x, y, r=0.6, masks=None):
        return y > -8.0 and not any(b["poly"].contains(Point(x, y)) for b in blds)
    racks = [(100.0, 40.0, 150, 0.0), (130.0, 40.0, 150, 30.0)]    # two big bike parks, one turned
    got = streetlife.parked_bikes(pl, cat10, blds, near, streetlife.Taken(pl), free, racks=racks)
    bikes = [it for it in pl.items if "Bike" in streetlife.pl_name(pl, it[0])]
    assert got["bike parks"] >= 200 and got.get("stands", 0) >= 20 and got.get("facades", 0) >= 20
    names = {i: m for m, i in pl.mesh_index.items()}
    assert _clipping_pairs(cat10, bikes, lambda it: names[it[0]]) == []
    # rows 0.5 m apart without a stagger clip: the check sees it
    old = [[0, x * 0.5, 0.0, 0.0, 90.0, 1.0, "furniture"] for x in range(4)]
    assert _clipping_pairs(cat10, old, lambda it: "SM_CC_NL_Bike_Black")


def test_carla_bikes_give_way_to_dutch_ones_where_they_would_clip(cat10, monkeypatch):
    space = streetlife.BikeSpace()
    wide = ((-0.95, 0.95, -0.45, 0.45, 0.0, 1.3),)              # CARLA's e-bike's bounding box is 0.9 m wide
    space.add(streetlife.BIKE_PARTS, 0.0, 0.0, 90.0)
    assert space.clashes(wide, 0.5, 0.0, 90.0) and not space.clashes(streetlife.BIKE_PARTS, 0.5, 0.35, 90.0)
    assert space.clashes(streetlife.BIKE_PARTS, 0.3, 0.0, 90.0, z=0.4)        # on a step beside it: still clips
    assert not space.clashes(streetlife.BIKE_PARTS, 0.3, 0.0, 90.0, z=1.2)    # a level above it
    monkeypatch.setattr(streetlife, "bike_mesh", lambda cat, *key, profile=None:
                        "parked/SM_Ebike" if (profile or {}).get("carla", 1) else "SM_CC_NL_Bike_Black")
    monkeypatch.setattr(streetlife, "bike_parts", lambda cat, n, pivot=False: wide if n.startswith("parked/")
                        else streetlife.BIKE_PARTS)
    pl, out = Placer(cat10), {}
    assert streetlife.place_bike(pl, cat10, None, 0.5, 0.35, 90.0, 0.0, (1,), out, "bike parks", space=space)
    assert streetlife.pl_name(pl, pl.items[0][0]) == "SM_CC_NL_Bike_Black" and len(space) == 2


def test_bikes_stand_only_on_the_maps_ground(cat10):
    """Only inside the map's box (GROUND_MARGIN in) and near its other scenery: TU/e's landuse.json reached 0.003
    degrees past the box and a full bike park stood on the bare plain past the twin's south-west edge."""
    pytest.importorskip("shapely")
    from shapely.geometry import Polygon
    pl = Placer(cat10)
    pl.add("tree", "SM_Tree", 50.0, 50.0, 0.0, 1.0)              # the map's scenery: around (50, 50) only
    blds = [{"poly": Polygon([(60, 60), (80, 60), (80, 70), (60, 70)])}]
    cover = streetlife.ground_cover(pl, _Geo(), [0.0, 0.0, 400.0, 400.0], blds)     # box 0-400 m both ways
    assert cover(55.0, 55.0) and cover(75.0, 75.0)
    assert not cover(-10.0, 50.0) and not cover(1.0, 50.0)       # outside the box, inside its margin
    assert not cover(300.0, 300.0)                               # in the box, but nothing of the map near
    assert streetlife.ground_cover(pl, _Geo(), None) is None
    near = streetlife.Near([(50.0, 50.0, "station", {})])
    racks = [(50.0, 40.0, 40, 0.0), (50.0, -40.0, 40, 0.0)]       # one in the map, one past its south edge
    out = streetlife.parked_bikes(pl, cat10, [], near, streetlife.Taken(pl), lambda x, y, r=0.6, masks=None: True,
                                  racks=racks, space=streetlife.BikeSpace(cover))
    bikes = [it for it in pl.items if "Bike" in streetlife.pl_name(pl, it[0])]
    assert bikes and all(it[2] > streetlife.GROUND_MARGIN for it in bikes) and out["no_ground"] > 0


# --- v7 (2026-12-20): CROW rack pitch, the bike leans onto its kickstand, bikes rest on their hoops, none in a wall --

def _dutch_mesh(step_through=True, ebike=False):
    import sys
    from pathlib import Path
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "tools"))
    sp = pytest.importorskip("street_props")
    np = pytest.importorskip("numpy")
    m, _ = sp.dutch_bike("FrameBlack", step_through, ebike=ebike)
    return m, np


def test_the_dutch_bike_leans_onto_its_kickstand():
    """The kickstand is on the bike's left (Unreal -y, the chain guard on its right); a parked bike leans that way
    (until 2026-12-20 it leant away from it, to Unreal +y), and the kickstand's foot meets the ground."""
    for step_through, ebike in ((True, False), (False, False), (True, True)):
        m, np = _dutch_mesh(step_through, ebike)
        V = np.concatenate([v for v, _n, _uv, _i in m.merged().values()]).astype(float)
        V[:, 1] *= -1
        top = V[V[:, 2] > 0.85]
        assert top[:, 1].mean() < -0.08                       # bars and saddle to the left
        chrome = np.concatenate(m.parts["Chrome"][0]).astype(float)
        chrome[:, 1] *= -1
        foot = chrome[(chrome[:, 0] < -0.2) & (chrome[:, 0] > -0.35) & (chrome[:, 2] < 0.03)]
        assert len(foot) and foot[:, 1].mean() < -0.1           # the kickstand's foot on the left too
        assert abs(foot[:, 2].min()) < 0.01                     # on the ground, not floating or sunk
        assert V[:, 2].min() > -0.01
    # bars about 0.60 m wide (CROW: a touring bike's 50-60 cm)
    bars = streetlife.BIKE_PARTS[4]
    assert 0.55 <= bars[3] - bars[2] <= 0.62 and streetlife.LEAN_REACH > 0.3


def test_bike_park_rows_keep_the_crow_pitch(cat10):
    """Side by side in a bike park's row a bike every 0.65-0.75 m (CROW, Fietsparkeren: 65 cm at one level), never
    closer, and none of them clip."""
    pl = Placer(cat10)
    near = streetlife.Near([(0.0, 300.0, "station", {})])
    streetlife.parked_bikes(pl, cat10, [], near, streetlife.Taken(pl), lambda x, y, r=0.6, masks=None: True,
                            racks=[(0.0, 300.0, 150, 0.0)])
    bikes = [it for it in pl.items if "Bike" in streetlife.pl_name(pl, it[0])]
    assert len(bikes) > 100 and 0.65 <= streetlife.RACK_PITCH <= 0.75
    for a in bikes:
        side = [math.hypot(b[1] - a[1], b[2] - a[2]) for b in bikes if b is not a
                and abs((b[4] - a[4] + 180) % 360 - 180) < 20 and abs(b[2] - a[2]) < 0.5]
        assert min(side) >= 0.65 - 0.01
    names = {i: m for m, i in pl.mesh_index.items()}
    assert _clipping_pairs(cat10, bikes, lambda it: names[it[0]]) == []


def test_carla_bikes_keep_the_row_pitch_by_their_wheels(cat10):
    """An NL bike's box centre lies 0.12 m to its lean side of its wheels, CARLA's road bike's on its wheels: a CARLA
    bike in a row moves by the difference, so its wheels stand a pitch from its NL neighbours' (2026-12-20: 0.58 m,
    TU/e's 50 rows closer than CROW's 65 cm)."""
    streetlife.carla_bikes(cat10)
    assert abs(streetlife.wheel_shift(cat10, "parked/SM_Ebike") - 0.12) < 0.01
    assert streetlife.wheel_shift(cat10, "SM_CC_NL_Bike_Black") == 0.0
    # placed at the same spot, the two pivots (the wheels' plane, where scenery.json stands them) coincide
    piv = []
    for mesh in ("SM_CC_NL_Bike_Black", "parked/SM_Ebike"):
        x, y, yaw, _z = streetlife._shifted((0.0, 0.0, 90.0, 0.0), streetlife.wheel_shift(cat10, mesh))
        piv.append(cat10.place(mesh, x, y, 0.0, yaw, 1.0)[:2])
    assert abs(piv[0][0] - piv[1][0]) < 0.02           # across the row (yaw 90: x)
    assert abs(piv[0][1] - piv[1][1]) < 0.05           # along the bike: the e-bike's box sits 4 cm off its pivot


def test_stand_bikes_rest_on_their_hoop(cat10):
    """Two bikes a hoop, one on either side, each leaning onto it (its left towards the hoop, the two facing opposite
    ways), as close as their parts allow and never through it (2026-12-20: 39 of TU/e's stand bikes were in their
    hoop)."""
    pytest.importorskip("shapely")
    pl = Placer(cat10)
    pl.add("furniture", "SM_CC_NL_Nietje_x6", 10.0, 5.0, 30.0, 1.0)
    near = streetlife.Near([(10.0, 5.0, "station", {})])
    got = streetlife.parked_bikes(pl, cat10, [], near, streetlife.Taken(pl), lambda x, y, r=0.6, masks=None: True)
    bikes = [it for it in pl.items if "Bike" in streetlife.pl_name(pl, it[0])]
    assert got.get("stands", 0) >= 8
    names = {i: m for m, i in pl.mesh_index.items()}
    r = math.radians(30.0)
    hoops = [streetlife.BikeSpace.shape(streetlife.HOOP_PARTS, 10.0 + math.cos(r) * off, 5.0 + math.sin(r) * off,
                                        30.0) for off in ((k - 2.5) * streetlife.HOOP_PITCH for k in range(6))]
    for it in bikes:
        shape = streetlife.BikeSpace.shape(streetlife.bike_parts(cat10, names[it[0]]), it[1], it[2], it[4])
        assert not any(_parts_meet(shape, h) for h in hoops)
        # its nearest hoop is on its left (yaw - 90) and close: it leans on it
        along = (it[1] - 10.0) * math.cos(r) + (it[2] - 5.0) * math.sin(r)
        k = min(range(6), key=lambda k: abs(along - (k - 2.5) * streetlife.HOOP_PITCH))
        gap = along - (k - 2.5) * streetlife.HOOP_PITCH
        left = math.radians(it[4] - 90.0)
        towards = -math.copysign(1.0, gap) * (math.cos(left) * math.cos(r) + math.sin(left) * math.sin(r))
        if abs(gap) < 0.4:
            assert towards > 0.9 and abs(gap) <= 0.32
    assert _clipping_pairs(cat10, bikes, lambda it: names[it[0]]) == []


def test_no_bike_reaches_into_a_wall(cat10):
    """Bikes against facades lean towards the wall on their kickstand: no part of them goes into the building, also
    where the twin's own footprint (walls) differs from the scenery's."""
    pytest.importorskip("shapely")
    from shapely.geometry import Point, Polygon
    shop = Polygon([(0, 0), (40, 0), (40, 10), (0, 10)])
    twin = Polygon([(0, -0.3), (40, -0.3), (40, 10), (0, 10)])          # the baked facade 0.3 m further out
    pl = Placer(cat10)
    near = streetlife.Near([(20.0, -2.0, "station", {})])

    def free(x, y, r=0.6, masks=None):
        return not shop.contains(Point(x, y)) and y > -8.0
    space = streetlife.BikeSpace(walls=[shop, twin])
    got = streetlife.parked_bikes(pl, cat10, [{"poly": shop}], near, streetlife.Taken(pl), free, space=space)
    assert got.get("facades", 0) >= 5
    names = {i: m for m, i in pl.mesh_index.items()}
    for it in pl.items:
        for corners, _z0, _z1 in streetlife.BikeSpace.shape(streetlife.bike_parts(cat10, names[it[0]]),
                                                             it[1], it[2], it[4]):
            assert twin.intersection(Polygon(corners)).area <= 6e-4


def test_no_three_identical_bikes_in_a_row(cat10):
    """Owners' bikes are mixed: two of the same model and colour side by side happen, a third in a row is drawn
    again."""
    pl = Placer(cat10)
    near = streetlife.Near([(0.0, 300.0, "station", {})])
    streetlife.parked_bikes(pl, cat10, [], near, streetlife.Taken(pl), lambda x, y, r=0.6, masks=None: True,
                            racks=[(0.0, 300.0, 150, 0.0), (60.0, 300.0, 150, 0.0), (120.0, 300.0, 150, 0.0)])
    rows = collections.defaultdict(list)
    for it in pl.items:
        rows[(round(it[2] / 0.5), round(it[4] / 45))].append(it)
    runs = 0
    for row in rows.values():
        row.sort(key=lambda it: it[1])
        for a, b, c in zip(row, row[1:], row[2:]):
            if a[0] == b[0] == c[0] and c[1] - a[1] < 1.6:
                runs += 1
    assert runs == 0


def test_parked_bike_audit_sees_clips_and_tight_rows(tmp_path):
    """tools/parked_bike_audit.py, from the real mesh: two bikes 0.15 m apart side by side clip and are too tight,
    0.7 m apart neither; a bike in a stand's hoop and one in a building are found."""
    import json
    import sys
    from pathlib import Path
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "tools"))
    pytest.importorskip("numpy")
    pytest.importorskip("shapely")
    audit = pytest.importorskip("parked_bike_audit")
    sp = audit._props(Path(__file__).resolve().parent.parent / "tools")
    sh = audit.shapes(sp)
    bike = "/Game/X/SM_CC_NL_Bike_Black.SM_CC_NL_Bike_Black"
    stand = "/Game/X/SM_CC_NL_Nietje_x1.SM_CC_NL_Nietje_x1"
    items = [[0, 0.0, 0.0, 0.0, 90, 1, "furniture"], [0, 0.15, 0.0, 0.0, 90, 1, "furniture"],
             [0, 10.0, 0.0, 0.0, 90, 1, "furniture"], [0, 10.7, 0.0, 0.0, 90, 1, "furniture"],
             [1, 20.0, 0.0, 0.0, 0, 1, "furniture"], [0, 20.0, 0.0, 0.0, 90, 1, "furniture"],
             [0, 31.0, 0.0, 0.0, 0, 1, "furniture"]]
    (tmp_path / "scenery.json").write_text(json.dumps({"meshes": [bike, stand], "items": items}))
    (tmp_path / "buildings.json").write_text(json.dumps([{"p": [[30, 0.0], [40, 0.0], [40, 9], [30, 9]]}]))
    rep = audit.audit(tmp_path, sh)
    assert rep["bikes"] == 6 and rep["clip_pairs"] == 1 and rep["tight_pitch"] == 1
    assert rep["stand_clips"] == 1 and rep["wall_clips"] == 1
    lean = audit.lean_sides(sp)
    assert all(v["lean"] == v["kickstand"] == -1 for v in lean.values())


def test_asphalts_dark_overlays_stay_off_brick_and_gutter_grime_at_a_kerb():
    """2026-12-23: oil stains lay as ragged dark patches on Delft's clinkers, and gutter grime as dark strips along
    the line between the driving lane and the parking lane at TU/e."""
    from types import SimpleNamespace as NS

    def lane(kind):
        return NS(lane_type="LaneType." + kind)

    def wp(side):
        return NS(get_right_lane=lambda: side, get_left_lane=lambda: lane("Driving"))
    sides = {0: None, 1: lane("Sidewalk"), 2: lane("Parking"), 3: lane("Biking")}
    pre = "/Game/CoupledCarla/Street/"
    meshes = [pre + f"{m}.{m}" for m in ("SM_CC_Any_Grime_A", "SM_CC_Any_Oil_A", "SM_CC_Any_Litter_A")]
    items = [[m, 10.0 * k, y, 0.0, 0.0, 1.0, "wear"] for m in range(3) for k in range(4) for y in (0.0, 50.0)]
    items.insert(0, None)
    bad = streetlife.misplaced_wear(items, meshes, lambda x, y: wp(sides[int(x // 10)]), lambda x, y: y > 40)
    gone = {(items[i][0], items[i][1] // 10, items[i][2]) for i in bad}
    assert gone == {(0, k, 50.0) for k in range(4)} | {(1, k, 50.0) for k in range(4)} | {(0, 2, 0.0), (0, 3, 0.0)}
    left = streetlife.misplaced_wear(items, meshes, lambda x, y: None)          # no lane there, no surface known
    assert left == []


def test_open_paving_of_the_bgt_is_stone(tmp_path):
    import json
    from coupledcarla import streetlook
    ring = [[4.0, 52.0], [4.001, 52.0], [4.001, 52.001], [4.0, 52.001]]
    (tmp_path / "real").mkdir()
    xy = lambda lat, lon: ((lon - 4.0) * 68000, -(lat - 52.0) * 111000)       # noqa: E731
    assert streetlook.stone_paved(tmp_path, xy) is None
    for surface, want in (("open verharding", True), ("gesloten verharding", False)):
        (tmp_path / "real" / "bgt.json").write_text(json.dumps({"surfaces": [
            {"c": "wegdeel", "f": "rijbaan lokale weg", "v": surface, "r": [ring]}]}))
        stone = streetlook.stone_paved(tmp_path, xy)
        assert (stone is not None and stone(30.0, -50.0)) is want and not (stone and stone(300.0, -50.0))
