"""streetlook.py: register mast types to lamp meshes, regional furniture, fallbacks, roof clutter and the prop
manifest / catalogue entries (no network, no CARLA)."""
import json
import math
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

from coupledcarla import scenery, streetlook

ROOT = Path(__file__).resolve().parent.parent


@pytest.fixture(scope="module")
def cat10():
    return scenery.Catalog("1.0")


def test_parse_mast():
    p = streetlook.parse_mast
    assert p("AL 3,5 CONISCH NIEUW") == ("AL", 3.5, None, 0.0)
    assert p("ST 9 STANDAARD VZ", "ST ENKEL 1,50 M LOS VZ")[:3] == ("ST", 9.0, "single")
    assert p("ST 9 STANDAARD VZ", "ST ENKEL 1,50 M LOS VZ")[3] == pytest.approx(1.5)
    assert p("ST 11 M.V.U. 0,44/0,38 DUB.A/S VZ", "ST DUBBEL 1,50 M L. MET TREKSTANG VZ")[2] == "double"
    assert p("AL 6 NEDAL V.061PT03.6E.000", "AL OPZETSTUK 0,20 M")[2] == "top"
    assert p("BB IN/OP/AAN WAND/GEVEL")[0] == "BB" and p("BB IN/OP/AAN WAND/GEVEL")[1] is None
    assert p("Mast met trap")[0] == "TRAP"
    assert p("GY 3,5 (met deur)")[:2] == ("GY", 3.5)
    assert p("ST 12 V-100.T.609 VZ", "ST ENKEL 100 X 162 VZ 1,5M")[3] == pytest.approx(1.5)
    assert p("", "ST WANDARM OPZET 450X200 VZ")[2] == "wall"
    assert p(None) == (None, None, None, 0.0)


def test_lamps_by_register_type(cat10):
    c = streetlook.Chooser(cat10, "NLD", (51.43, 5.47, 51.45, 5.49))
    lamp = c.street_lamp
    assert lamp({"support:register": "AL 3,5 CONISCH NIEUW"}, True)[0] == "SM_CC_NL_LampPostTop4"
    assert lamp({"support:register": "AL 3,5 CONISCH NIEUW"}, True)[1] == pytest.approx(0.875)
    assert lamp({"support:register": "AL 6 NEDAL V.061PT03.6E.000", "lamp_arm": "AL OPZETSTUK 0,20 M"}, True)[0] == \
        "SM_CC_NL_LampTopLed6"
    m, s, arm = lamp({"support:register": "ST 9 STANDAARD VZ", "lamp_arm": "ST ENKEL 1,50 M LOS VZ"}, True)
    assert (m, s, arm) == ("SM_CC_NL_LampArm9", 1.0, True)
    assert lamp({"support:register": "ST 15 CONISCH VZ"}, True)[0] == "SM_CC_NL_LampArm12"
    assert lamp({"support:register": "ST 11 M.V.U. 0,44/0,38 DUB.A/S VZ", "lamp_arm": "ST DUBBEL 1,50 M"}, True)[0] == \
        "SM_CC_NL_LampDouble10"
    assert lamp({"support:register": "GY 3,5 (met deur)"}, True)[0] == "SM_CC_NL_LampHeritage4"
    assert lamp({}, True)[0] == "SM_CC_NL_LampTopLed6" and lamp({}, False)[0] == "SM_CC_NL_LampPostTop4"
    # scale stays within the limits (a 30 m mast does not become a 40 m lamp)
    assert lamp({"height": "25"}, True)[1] == streetlook.SCALE_LIMITS[1]
    assert c.counts["lamp_post_top"] >= 2


def test_regions_and_catalogue_versions(cat10):
    assert streetlook.region("NLD") == "NL" and streetlook.region("GBR") == "UK" and streetlook.region("USA") is None
    us = streetlook.Chooser(cat10, "USA")
    assert us.street_lamp({"support:register": "AL 4"}, True) is None and us.furniture("amenity", "bench", {}) is None
    old = streetlook.Chooser(scenery.Catalog("0.9.16"), "NLD")      # 0.9.16 has none of our meshes: CARLA's props
    assert old.street_lamp({"support:register": "AL 4"}, True) is None
    assert old.furniture("barrier", "bollard", {}) is None
    uk = streetlook.Chooser(cat10, "GBR")
    assert uk.street_lamp({}, True)[0] == "SM_CC_UK_LampColumn8" and uk.street_lamp({}, False) is None
    assert uk.furniture("amenity", "waste_basket", {}) == "SM_CC_UK_BinCast"
    assert streetlook.Chooser(cat10, "JPN").street_lamp({}, True)[0] == "SM_CC_JP_LampGooseneck8"


def test_dutch_furniture(cat10):
    c = streetlook.Chooser(cat10, "NLD", (51.43, 5.47, 51.45, 5.49))
    f = c.furniture
    assert f("amenity", "bench", {"ehv:model": "Model Eindhoven", "colour": "Donker bruin"}) == \
        "SM_CC_NL_BenchEindhoven_DarkBrown"
    assert f("amenity", "bench", {"colour": "Licht bruin"}) == "SM_CC_NL_BenchEindhoven_LightBrown"
    assert f("amenity", "bench", {"ehv:model": "Picknickset"}) is None
    assert f("amenity", "waste_basket", {"ehv:model": "Bammens Prestige", "colour": "Grijs"}) == \
        "SM_CC_NL_BinRound_Grey"
    assert f("amenity", "waste_basket", {"ehv:model": "Bammens Prestige", "colour": "Groen"}) == \
        "SM_CC_NL_BinRound_Green"
    assert f("amenity", "waste_basket", {"ehv:model": "Grijsen Constructo"}) == "SM_CC_NL_BinSquare_Grey"
    assert f("barrier", "bollard", {}) == "SM_CC_NL_Bollard"
    assert f("amenity", "bicycle_parking", {"capacity": "2"}) == "SM_CC_NL_Nietje_x1"
    assert f("amenity", "bicycle_parking", {"capacity": "40"}) == "SM_CC_NL_Nietje_x6"
    assert f("amenity", "post_box", {}) == "SM_CC_Any_PostBox"     # ours, any country (brand80c)
    ams = streetlook.Chooser(cat10, "NLD", (52.36, 4.88, 52.38, 4.90))
    assert ams.furniture("barrier", "bollard", {}) == "SM_CC_NL_Amsterdammertje"
    # OSM bins without colour: green and grey in about the register's mix, the same each build
    picks = [f("amenity", "waste_basket", {}, uid=i) for i in range(400)]
    grey = picks.count("SM_CC_NL_BinRound_Grey") / len(picks)
    assert 0.25 < grey < 0.5 and picks == [f("amenity", "waste_basket", {}, uid=i) for i in range(400)]


def test_fallbacks_are_stock_meshes(cat10):
    names = [n for n in streetlook.props() if n in cat10]
    assert len(names) == len(streetlook.props()) >= 39
    fb = streetlook.fallbacks(names, cat10)
    assert fb[cat10.path("SM_CC_NL_LampArm9")] == cat10.path("SM_StreetLight06_A")
    assert all(v.startswith("/Game/Carla/") for v in fb.values())
    # markings, decals, roofs and signal heads have no stock stand-in
    assert cat10.path("SM_CC_NL_SharkTeeth_4") not in fb and cat10.path("SM_CC_Any_RoofAC") not in fb


def test_manifest_matches_catalogue_and_generator(cat10):
    sys.path.insert(0, str(ROOT / "tools"))
    sp = pytest.importorskip("street_props")
    data = json.loads((ROOT / "coupledcarla" / "data" / "street_props.json").read_text())
    specs = sp.specs()
    assert len(specs) == len(data["meshes"])
    for name, region, folder, role, make, fallback, note in specs:
        n = sp.mesh_name(region, name)
        m, _ = make()
        ext, off = sp.unreal_bounds(m)
        spec = data["meshes"][n]
        assert spec["ext"] == ext and spec["off"] == off, n       # regenerate with tools/street_props.py --data
        assert spec["path"] == cat10.path(n)
        L, W, H = cat10.size(n)
        assert H == pytest.approx(2 * ext[2])
        assert all(slot in sp.PALETTE for slot in spec["slots"]), n
        assert folder in ("Pole", "Static", "TrafficLight", "RoadLine", "Road", "Building", "SideWalk",
                          "Terrain", "Bicycle")     # tagger labels
    # the conventions the placement relies on: lamp arms towards +x, bench seat and bin slot towards Unreal -y,
    # signal lenses towards Unreal +y, shark-teeth tips towards +x, everything standing on z = 0
    lamp = data["meshes"]["SM_CC_NL_LampArm9"]
    assert lamp["off"][0] > 0.5 and lamp["light"][0] > 1.5
    head = data["meshes"]["SM_CC_NL_SignalCar200"]
    assert all(c[1] > 0 for c in head["lenses"]) and head["off"][1] > 0
    for n, spec in data["meshes"].items():
        assert spec["off"][2] - spec["ext"][2] == pytest.approx(0.0, abs=0.06) or "Signal" in n or "ShopSign" in n \
            or "Screen" in n or "SignV" in n or any(k in n for k in ("Fascia", "Kanban", "Tenant", "_Billboard", "Panniers")), \
            n       # (wall-mounted: their pivot at mid-height; panniers hang from the rack)


class FakePlacer:
    def __init__(self):
        self.items, self.bases, self.counts = [], [], {}

    def add(self, kind, mesh, cx, cy, yaw, scale, sink=0.0, tilt=None, z=None, **kw):
        self.items.append((kind, mesh, cx, cy, yaw, scale, z))


def test_roof_clutter_inside_flat_measured_roofs(cat10):
    pytest.importorskip("shapely")
    from shapely.geometry import Point, Polygon
    pl = FakePlacer()
    office = Polygon([(0, 0), (40, 0), (40, 25), (0, 25)])
    blds = [{"poly": office, "h": 18.0, "z": 2.0, "cls": "office", "src": "3dbag", "roof": "flat"},
            {"poly": Polygon([(100, 0), (140, 0), (140, 25), (100, 25)]), "h": 18.0, "z": 0.0, "cls": "office",
             "src": "osm", "roof": "flat"},                                  # an OSM guess: no clutter
            {"poly": Polygon([(200, 0), (240, 0), (240, 25), (200, 25)]), "h": 9.0, "z": 0.0, "cls": "house",
             "src": "3dbag", "roof": "pitched"}]                             # a pitched roof: none
    got = streetlook.roof_clutter(pl, cat10, blds)
    assert got.get("bulkhead") == 1 and got.get("ac", 0) >= 3 and got.get("ac_large") == 1
    inner = office.buffer(-1.0)
    for kind, mesh, x, y, yaw, s, z in pl.items:
        assert inner.contains(Point(x, y)) and z == pytest.approx(20.0)
    # the same placements on every build
    pl2 = FakePlacer()
    streetlook.roof_clutter(pl2, cat10, blds)
    assert pl2.items == pl.items


def test_roof_clutter_needs_the_meshes():
    pytest.importorskip("shapely")
    from shapely.geometry import Polygon
    pl = FakePlacer()
    blds = [{"poly": Polygon([(0, 0), (40, 0), (40, 25), (0, 25)]), "h": 18.0, "z": 0.0, "cls": "office",
             "src": "3dbag", "roof": "flat"}]
    assert streetlook.roof_clutter(pl, scenery.Catalog("0.9.16"), blds) == {} and not pl.items


def test_xodr_lanes(tmp_path):
    x = tmp_path / "m.xodr"
    x.write_text("""<OpenDRIVE><road id="7" length="50"><lanes>
      <laneSection s="0"><left><lane id="1" type="driving"/></left><center><lane id="0" type="none"/></center>
        <right><lane id="-1" type="driving"/><lane id="-2" type="biking"/></right></laneSection>
      <laneSection s="30"><right><lane id="-1" type="driving"/><lane id="-2" type="parking"/></right></laneSection>
    </lanes></road></OpenDRIVE>""")
    assert streetlook.xodr_lanes(x, ("biking",)) == [(7, -2, 0.0, 30.0)]
    assert streetlook.xodr_lanes(x, ("parking",)) == [(7, -2, 30.0, 50.0)]


def test_municipal_cache_version(tmp_path, monkeypatch):
    from coupledcarla import realworld as rw
    path = tmp_path / "municipal.json"
    path.write_text(json.dumps({"elements": [{"tags": {"highway": "street_lamp"}}], "sources": ["eindhoven"]}))
    calls = []

    def fake(bbox):
        calls.append(bbox)
        return [{"type": "node", "id": -1, "lat": 51.44, "lon": 5.47,
                 "tags": {"highway": "street_lamp", "support:register": "AL 4"}}]
    monkeypatch.setattr(rw, "MUNICIPAL", [("eindhoven", (51.38, 5.38, 51.50, 5.57), fake, "test")])
    got = rw.municipal_scenery((51.43, 5.47, 51.45, 5.49), path)
    assert calls and got["version"] == rw.MUNICIPAL_VERSION and got["elements"][0]["tags"]["support:register"] == "AL 4"
    calls.clear()
    rw.municipal_scenery((51.43, 5.47, 51.45, 5.49), path)       # now current: read from the cache
    assert not calls

    def down(bbox):
        raise OSError("portal down")
    path.write_text(json.dumps({"elements": [{"tags": {"natural": "tree"}}], "sources": ["eindhoven"]}))
    monkeypatch.setattr(rw, "MUNICIPAL", [("eindhoven", (51.38, 5.38, 51.50, 5.57), down, "test")])
    assert rw.municipal_scenery((51.43, 5.47, 51.45, 5.49), path)["elements"] == [{"tags": {"natural": "tree"}}]


def test_scenery_drops_leaves_out_of_autumn(monkeypatch):
    """Leaf litter (kind "leaves") is spawned only when the trial's season is autumn."""
    data = {"meshes": ["/Game/a.a"], "cell_m": 100.0, "items": [[0, 1.0, 1.0, 0.0, 0.0, 1.0, "leaves"],
                                                                 [0, 2.0, 2.0, 0.0, 0.0, 1.0, "wear"]]}

    class W:
        def get_blueprint_library(self):
            return SimpleNamespace(find=lambda name: None)
    for state, want in (("leaf", 1), ("autumn", 2)):
        sc = scenery.Scenery(None, W(), None, {"radius_m": 0}, log=lambda *a: None,
                             season={"state": state} if state == "autumn" else None, data=data)
        assert sum(len(v) for v in sc.cells.values()) == want


def test_vienna_faces_for_osm_signs(cat10):
    f = streetlook.osm_face
    assert f("give_way", None, "UKR", cat10) == "SM_NL_B6"            # Chernihiv's UA:2.1
    assert f("give_way", None, "USA", cat10) is None and f("give_way", None, "GBR", cat10) is None
    assert f("speed", 50, "UKR", cat10) == "SM_NL_A1_50" and f("speed", 50, "GBR", cat10) == "SM_NL_A1_50"
    assert f("speed", 50, "USA", cat10) is None and f("speed", 55, "FRA", cat10) is None   # no such face
    assert f("give_way", None, "UKR", scenery.Catalog("0.9.16")) is None
    assert f("stop", None, "UKR", cat10) is None and f("give_way", None, None, cat10) is None


def test_night_stand_in_for_regional_lamps(cat10):
    """A regional lamp records CARLA's lit lamp as its night stand-in, relative to it; Scenery swaps it in when the
    trial has lamp lights."""
    from coupledcarla.scenery import Placer
    pl = Placer.__new__(Placer)
    pl.cat, pl.items, pl.bases, pl.counts, pl.mesh_index = cat10, [], [], {}, {}
    pl.ground = lambda x, y: 1.5
    pl.counts = __import__("collections").defaultdict(int)
    item = pl.add("lamp", "SM_CC_NL_LampArm9", 10.0, 20.0, 90.0, 1.0)
    alt = streetlook.night_stand_in(pl, cat10, item, "SM_StreetLight06_A", 10.0, 20.0, 90.0)
    assert alt[0] == pl.mesh_index["SM_StreetLight06_A"]
    rows = streetlook.night_rows(pl)
    assert rows[0][0] == 0 and rows[0][1] == alt[0]
    assert item[1] + rows[0][2] == pytest.approx(alt[1]) and item[3] + rows[0][4] == pytest.approx(alt[3])

    class W:
        def get_blueprint_library(self):
            return SimpleNamespace(find=lambda name: name)
    meshes = [None] * len(pl.mesh_index)
    for name, i in pl.mesh_index.items():
        meshes[i] = cat10.path(name)
    data = {"meshes": meshes, "cell_m": 100.0, "items": [item], "lamp_night": rows}
    night = scenery.Scenery(None, W(), None, {"radius_m": 0}, log=lambda *a: None, data=data,
                            season={"lights": {"SM_StreetLight06_A": "blueprint.cc_streetlight06_a"}})
    got = [it for v in night.cells.values() for it in v]
    assert got[0][0] == alt[0] and got[0][1] == pytest.approx(alt[1])
    day = scenery.Scenery(None, W(), None, {"radius_m": 0}, log=lambda *a: None, data=data)
    assert [it for v in day.cells.values() for it in v][0][0] == item[0]


def test_dutch_paving_squares(cat10):
    assert streetlook.ground_mesh("open", 40.0, cat10, "NL") == "SM_CC_NL_Paving_40"
    assert streetlook.ground_mesh("open", 10.0, cat10, "NL") == "SM_CC_NL_Paving_10"
    assert streetlook.ground_mesh("open", 5.0, cat10, "NL") is None          # no 5 m square: CARLA's
    assert streetlook.ground_mesh("green", 40.0, cat10, "NL") is None
    assert streetlook.ground_mesh("open", 40.0, cat10, None) is None
    assert scenery.tile_cover(cat10.size("SM_CC_NL_Paving_20"), 20.0) == [((0.0, 0.0), 1.0)]   # scale 1


def test_red_cycle_paths_from_bgt(cat10):
    pytest.importorskip("shapely")
    pl = FakePlacer()
    pl.ground = lambda x, y: 0.0

    class Geo:
        def to_carla(self, lat, lon):
            return lon * 1000.0, lat * 1000.0
    carla_ = SimpleNamespace(LaneType=SimpleNamespace(Any=0), Location=lambda **k: k)
    cmap = SimpleNamespace(get_waypoint=lambda *a, **k: None)
    # a straight 2.5 m wide, 60 m long cycle path along x, and a footway (not red)
    ring = [[0.0, 0.0], [0.06, 0.0], [0.06, 0.0025], [0.0, 0.0025], [0.0, 0.0]]
    data = {"surfaces": [{"c": "wegdeel", "f": "fietspad", "v": "gesloten verharding", "r": [ring]},
                         {"c": "wegdeel", "f": "voetpad", "v": "open verharding", "r": [ring]}]}
    n, polys = streetlook.red_cycle_paths(pl, cat10, cmap, carla_, Geo(), data)
    assert len(polys) == 1 and n == pytest.approx(60 / (5.7 * 2.5), abs=6)
    for kind, mesh, x, y, yaw, s, z in pl.items:
        assert 0 <= x <= 60 and 0 <= y <= 2.5 and s == pytest.approx(2.5, abs=0.1)
        assert yaw % 180 == pytest.approx(0, abs=1) or yaw % 180 == pytest.approx(180, abs=1)


def test_campus_bins_and_flagpoles():
    from coupledcarla import streetlook
    # inside the TU/e campus (data/furniture_areas.json) a bin is the campus's post bin, outside the region's
    assert streetlook.area_model("amenity", "waste_basket", 51.4480, 5.4880) == "SM_CC_NL_BinPost_Anthracite"
    assert streetlook.area_model("amenity", "waste_basket", 51.4380, 5.4780) is None
    assert streetlook.area_model("amenity", "bench", 51.4480, 5.4880) is None
    cat = {"SM_CC_NL_BinPost_Anthracite", "SM_CC_Any_Flagpole8", "SM_CC_NL_BinRound_Green", "SM_CC_NL_BinRound_Grey"}
    look = streetlook.Chooser(cat, "NLD", [51.44, 5.47, 51.46, 5.50])
    assert look.furniture("amenity", "waste_basket", {}, 1, (51.4480, 5.4880)) == "SM_CC_NL_BinPost_Anthracite"
    assert look.furniture("amenity", "waste_basket", {}, 1, (51.4380, 5.4780)).startswith("SM_CC_NL_BinRound_")
    assert look.furniture("man_made", "flagpole", {}, 1) == "SM_CC_Any_Flagpole8"


def test_red_cycle_paths_turn_with_an_l_shaped_path(cat10):
    pytest.importorskip("shapely")
    pl = FakePlacer()
    pl.ground = lambda x, y: 0.0

    class Geo:
        def to_carla(self, lat, lon):
            return lon * 1000.0, lat * 1000.0
    carla_ = SimpleNamespace(LaneType=SimpleNamespace(Any=0), Location=lambda **k: k)
    cmap = SimpleNamespace(get_waypoint=lambda *a, **k: None)
    # an L: 60 m east along y 0-2.5, then 60 m north along x 57.5-60 (2026-11-29: the strips took the whole
    # polygon's direction, so one leg got slabs turned 45 degrees across the road)
    ring = [[0.0, 0.0], [0.06, 0.0], [0.06, 0.06], [0.0575, 0.06], [0.0575, 0.0025], [0.0, 0.0025], [0.0, 0.0]]
    data = {"surfaces": [{"c": "wegdeel", "f": "fietspad", "v": "gesloten verharding", "r": [ring]}]}
    n, _ = streetlook.red_cycle_paths(pl, cat10, cmap, carla_, Geo(), data)
    assert n >= 6
    for kind, mesh, x, y, yaw, s, z in pl.items:
        a = yaw % 90
        assert min(a, 90 - a) < 3.0                     # along one of the legs, never across
        assert s <= 3.0
        assert (y <= 2.5 + 0.1) or (x >= 57.5 - 0.1)     # on the path


def _red_over_road(cat10, road, w=3.0, yaw=0.0):
    """Lay one red strip over road(u) (u: metres along it) and return (strips, [strip's height - road's, along them])."""
    import math
    from coupledcarla.scenery import Placer
    pl = Placer.__new__(Placer)
    pl.cat, pl.items, pl.bases, pl.mesh_index, pl.prov_of = cat10, [], [], {}, {}
    pl.counts = __import__("collections").defaultdict(int)
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    n = streetlook.lay_red(pl, lambda x, y, z: road(x * c + y * s), 0.0, 0.0, road(0.0), yaw, w, ("inferred", "t"))
    top = cat10.by_name[streetlook.RED_MESH][1]
    gaps = []
    for it in pl.items:
        X, Y, Z = scenery._axes(it[7][0] if len(it) > 7 else 0.0, it[4], 0.0)
        for k in range(-8, 9):
            lx, lz = k / 8.0 * 3.0 * it[5], it[5] * (top["off"][2] - top["ext"][2])
            x, y, z = (it[1 + i] + lx * X[i] + lz * Z[i] for i in range(3))
            gaps.append((x * c + y * s, z - road(x * c + y * s)))
    assert n == len(pl.items)
    return pl.items, gaps


@pytest.mark.parametrize("yaw", [0.0, 34.5, 214.5])
def test_red_strips_lie_on_a_sloping_road(cat10, yaw):
    """2026-12-24: the strips lay level, so the road came up through half of each as a grey rectangle."""
    items, gaps = _red_over_road(cat10, lambda u: 4.0 + 0.02 * u, yaw=yaw)
    assert len(items) == 1 and all(0.0 <= g <= 0.015 for _u, g in gaps)      # CARLA's lines: 0.015
    items, gaps = _red_over_road(cat10, lambda u: 4.0, yaw=yaw)
    assert len(items) == 1 and len(items[0]) == 7 and all(0.0 <= g <= 0.01 for _u, g in gaps)      # level: no tilt


def test_red_strips_are_shorter_where_the_road_bends(cat10):
    items, gaps = _red_over_road(cat10, lambda u: 4.0 + 0.06 * max(0.0, u))         # the foot of a 6 % ramp
    assert len(items) > 1 and min(it[5] for it in items) >= streetlook.RED_MIN_W
    assert all(-0.005 <= g <= 0.06 for _u, g in gaps)
    assert min(u for u, _g in gaps) == pytest.approx(-9.0, abs=0.1) and max(u for u, _g in gaps) == pytest.approx(
        9.0, abs=0.1)
    items, gaps = _red_over_road(cat10, lambda u: 4.0 if u < 5 else 9.0)            # a bridge over its end: not climbed
    assert len(items) == 1 and max(abs(g) for u, g in gaps if u < 5) <= 0.03


def test_markings_lie_on_the_red_not_under_it(cat10):
    red, block, tree = (f"/Game/x/{n}.{n}" for n in (streetlook.RED_MESH, "SM_CC_NL_BlockMarking", "SM_CC_Any_Bollard"))
    b = cat10.by_name["SM_CC_NL_BlockMarking"][1]
    low = b["off"][2] - b["ext"][2]
    items = [[0, 0.0, 0.0, 4.0, 0.0, 3.0, "surface", [1.0, 0.0]],
             [1, 6.0, 0.5, 4.0, 0.0, 1.0, "marking"],           # on the strip's high end (+0.10 m): under it
             [1, -6.0, 0.5, 4.0, 0.0, 1.0, "marking"],          # on its low end: over it already
             [1, 6.0, 4.0, 4.0, 0.0, 1.0, "marking"],           # beside it
             [1, 6.0, 0.5, 1.0, 0.0, 1.0, "marking"],           # a street under a bridge
             [2, 6.0, 0.5, 4.0, 0.0, 1.0, "furniture"], None]
    out, n = streetlook.over_red(items, [red, block, tree], cat10)
    assert n == 1 and [k for k, (a, c) in enumerate(zip(items, out)) if a != c] == [1]
    r = cat10.by_name[streetlook.RED_MESH][1]
    surface = 4.0 + 3.0 * (r["off"][2] - r["ext"][2]) + 6.0 * 0.017455
    assert out[1][3] + low == pytest.approx(surface + streetlook.OVER_RED_M, abs=0.002)
    assert streetlook.over_red(items, ["/Game/x/A.A", block, tree], cat10) == (items, 0)


def test_no_red_strips_when_the_level_has_them_in_its_surface():
    from coupledcarla import scenery as sc_mod

    class Map:
        def __init__(self, head):
            self.head = head

        def to_opendrive(self):
            return self.head
    w = SimpleNamespace(get_map=lambda: Map('<header><userData code="twinPaving" value="clinker,red_asphalt"/>'),
                        get_names_of_all_objects=lambda: [])
    assert sc_mod.red_in_surface(w)
    w2 = SimpleNamespace(get_map=lambda: Map('<header><userData code="twinPaving" value="clinker"/>'),
                         get_names_of_all_objects=lambda: ["Road_1", "RoadSurface_red_asphalt_3"])
    assert sc_mod.red_in_surface(w2)
    w3 = SimpleNamespace(get_map=lambda: Map("<header/>"), get_names_of_all_objects=lambda: ["Road_1"])
    assert not sc_mod.red_in_surface(w3)


def test_red_cycle_paths_follow_a_bend(cat10):
    # a cycle path bending through a quarter circle (inner radius 8 m, 3 m wide): the strips stay on the path, none
    # lies as a wedge over the inside of the bend (round 3)
    pytest.importorskip("shapely")
    from shapely.geometry import Point, Polygon, box
    from shapely import affinity
    pl = FakePlacer()
    pl.ground = lambda x, y: 0.0

    class Geo:
        def to_carla(self, lat, lon):
            return lon * 1000.0, lat * 1000.0
    arc = Point(0, 0).buffer(11.0, 64).difference(Point(0, 0).buffer(8.0, 64)).intersection(box(0, 0, 20, 20))
    ring = [[x / 1000.0, y / 1000.0] for x, y in arc.exterior.coords]
    data = {"surfaces": [{"c": "wegdeel", "f": "fietspad", "v": "gesloten verharding", "r": [ring]}]}
    carla_ = SimpleNamespace(LaneType=SimpleNamespace(Any=0), Location=lambda **k: k)
    n, polys = streetlook.red_cycle_paths(pl, cat10, SimpleNamespace(get_waypoint=lambda *a, **k: None), carla_,
                                          Geo(), data)
    assert n >= 4
    path = Polygon(arc.exterior.coords)
    cover = None
    for kind, mesh, x, y, yaw, s, z in pl.items:
        strip = affinity.rotate(box(x - 3 * s, y - s / 2, x + 3 * s, y + s / 2), yaw, origin=(x, y))
        assert strip.intersection(path).area >= 0.7 * strip.area
        cover = strip if cover is None else cover.union(strip)
    assert cover.intersection(path).area >= 0.5 * path.area


def test_grass_mats_on_green_verges_off_lanes(cat10):
    """Grass mats (tools/street_props.py) on green squares within GRASS_BAND_M of a carriageway, never on a lane,
    the dry-summer mat in a Mediterranean map."""
    import numpy as np
    assert "SM_CC_Any_GrassMat_T" in cat10 and "SM_CC_Any_GrassMat_D" in cat10

    class P(FakePlacer):
        def on_lane(self, x, y, z=0.0, masks=None):
            return abs(y) < 3.5          # the carriageway along y = 0

    road = np.array([[x, y, 0.0] for x in np.arange(-20, 21, 2.0) for y in (-1.75, 0.0, 1.75)])
    pl = P()
    n, mesh = streetlook.grass_mats(pl, cat10, [(0.0, 10.0, 20.0, 1.0, 0.0, 0.0, (0.0, 0.0))],
                                    lambda x, y: road, (51.4, 5.4, 51.5, 5.5))
    assert mesh == "SM_CC_Any_GrassMat_T" and n == len(pl.items) > 0
    ys = [it[3] for it in pl.items]
    assert min(ys) > 3.5 and max(ys) <= streetlook.GRASS_BAND_M + 1.0
    assert all(it[0] == "grass" and it[6] == pytest.approx(1.005) for it in pl.items)
    n2, mesh2 = streetlook.grass_mats(P(), cat10, [(0.0, 10.0, 20.0, 1.0, 0.0, 0.0, (0.0, 0.0))],
                                      lambda x, y: road, (40.9, -5.7, 41.0, -5.6))     # Salamanca
    assert mesh2 == "SM_CC_Any_GrassMat_D" and n2 == n


def test_grass_loads_only_near(monkeypatch):
    """Grass mats live in their own cells, loaded within near_radius_m, and come with the ground."""
    data = {"meshes": ["/Game/a.a"], "cell_m": 100.0, "items": [[0, 1.0, 1.0, 0.0, 0.0, 1.0, "grass"],
                                                                 [0, 2.0, 2.0, 0.0, 0.0, 1.0, "ground"]]}

    class W:
        def get_blueprint_library(self):
            return SimpleNamespace(find=lambda name: None)
    sc = scenery.Scenery(None, W(), None, {"radius_m": 0}, log=lambda *a: None, data=data)
    assert set(sc.cells) == {(0, 0), (0, 0, "near")}
    assert sc.near_radius == scenery.NEAR_RADIUS_M < sc.radius or sc.radius == 0


def test_grass_mat_geometry():
    sys.path.insert(0, str(ROOT / "tools"))
    sp = pytest.importorskip("street_props")
    m, extra = sp.grass_mat("T", size=1.0, density=400)
    (v, n, uv, ix), = m.merged().values()
    assert extra["nanite"] and len(ix) == 400 * 9 and len(v) == 400 * 5
    assert v[:, 2].min() == pytest.approx(0.0) and v[:, 2].max() < 0.13
    assert (n[:, 2] > 0.5).all()                       # lit like a lawn, from above
    assert ((uv >= 0) & (uv <= 1)).all()
    assert sp.grass_mat("D", size=1.0, density=400)[0].merged()["GrassBladeD"][0][:, 2].max() < 0.12
