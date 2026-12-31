"""Paved ground between the pavements and the buildings of a dense area (coupledcarla/forecourts.py)."""
import math
import sys
from types import SimpleNamespace

import pytest

pytest.importorskip("shapely")
np = pytest.importorskip("numpy")
from shapely.geometry import Point, box  # noqa: E402
from shapely.ops import unary_union  # noqa: E402

from coupledcarla import forecourts as F  # noqa: E402
from coupledcarla import pavements as P  # noqa: E402
from coupledcarla import lawn, placement  # noqa: E402
from coupledcarla.odroutline import parse  # noqa: E402


def road(rid, x0, y0, hdg, length, z=0.0, slope=0.0, width=3.2, walk=0.0):
    lane = f'<width sOffset="0" a="{width}" b="0" c="0" d="0"/></lane>'
    side = "".join(f'<lane id="{k}" type="sidewalk"><width sOffset="0" a="{walk}" b="0" c="0" d="0"/></lane>|'
                   if walk else "|" for k in (2, -2)).split("|")
    return (f'<road name="" length="{length}" id="{rid}" junction="-1"><planView><geometry s="0" x="{x0}" y="{y0}" '
            f'hdg="{hdg}" length="{length}"><line/></geometry></planView><elevationProfile><elevation s="0" a="{z}" '
            f'b="{slope}" c="0" d="0"/></elevationProfile><lanes><laneSection s="0"><left><lane id="1" type="driving">'
            f'{lane}{side[0]}</left><center><lane id="0" type="none"/></center><right><lane id="-1" type="driving">{lane}{side[1]}</right>'
            '</laneSection></lanes><objects/><signals/></road>')


def xodr(*roads):
    return '<?xml version="1.0"?><OpenDRIVE><header/>' + "".join(roads) + "</OpenDRIVE>"


REAL_LAWN = lawn.height


@pytest.fixture(autouse=True)
def _no_lawn(monkeypatch):
    """Paving at the kerbs' height all over: CARLA's own lawn sags between a few roads (test_carlas_lawn...)."""
    monkeypatch.setattr(lawn, "height", lambda roads, kerb=0.0: None)


LANES = box(0, -3.2, 200, 3.2)
PAVED = [box(0, 3.2, 200, 7.2), box(0, -7.2, 200, -3.2)]
TOWN = [box(0, 27, 200, 60), box(0, -60, 200, -7.2)]        # a square 20 m deep on the left


def _squares(z=5.0, slope=0.0, lawns=(), paves=lambda x, y: True, town=TOWN, home=lambda g: False):
    roads, _ = parse(xodr(road("1", 0, 0, 0.0, 200, z=z, slope=slope, walk=4.0)))
    return F.squares(roads, PAVED, [LANES], town, lawns, paves, P.KERB_HEIGHT_M, home=home)


def _ground(sqs):
    return unary_union([box(x - T / 2, y - T / 2, x + T / 2, y + T / 2) for x, y, T, *_ in sqs])


def test_the_square_is_paved_at_the_pavements_height():
    sqs = _squares()
    open_ = box(1, 7.2, 199, 27)
    assert open_.difference(_ground(sqs)).area < 0.02 * open_.area
    assert _ground(sqs).intersection(LANES).area == pytest.approx(0.0, abs=1e-6)     # a pavement lies between
    assert {s[2] for s in sqs} <= {10.0, 5.0, 2.5}
    for _, _, _, z, zx, zy in sqs:
        assert z == pytest.approx(5.0 + P.KERB_HEIGHT_M - F.UNDER_KERB_M, abs=1e-3) and abs(zx) + abs(zy) < 1e-3


def test_squares_follow_a_sloping_street():
    for x, y, _T, z, zx, zy in _squares(slope=0.05):
        if 30 < x < 170 and 8 < y < 27:
            assert z == pytest.approx(5.0 + 0.05 * x + 0.12, abs=0.25) and zx == pytest.approx(0.05, abs=0.03)


def test_lawns_open_country_and_covered_ground_get_none():
    lawn = box(50, 9, 90, 27)
    sqs = _squares(lawns=[lawn])
    assert _ground(sqs).intersection(lawn).area < 0.1 * lawn.area and not _ground(sqs).contains(Point(70, 18))
    assert _squares(paves=lambda x, y: False) == [] and _squares(town=[]) == []
    shut = _ground(_squares(home=lambda g: True, town=[box(0, 7.2, 200, 60), box(0, -60, 200, -7.2)]))     # houses at the pavement on both
    assert shut.intersection(box(0, -60, 200, 60)).area == pytest.approx(0.0, abs=1e-6)     # sides: nothing between


def test_a_shopping_street_far_from_any_road_is_paved():
    far = _ground(_squares(town=TOWN + [box(0, 160, 200, 190), box(0, 200, 200, 230)]))
    assert far.contains(Point(100, 195))                    # 190 m from the only road


def test_crumbs_in_a_verge_are_left_out():
    house, slab = box(0, 0, 20, 20), box(50, 0, 60, 2.5)
    at = lambda x, y, T=2.5: (x, y, T, 0.0, 0.0, 0.0)       # noqa: E731
    verge, yard, corner, square = at(100, 100), at(21.25, 10), at(55, 3.75), at(200, 200, 10.0)
    got = F.without_crumbs([verge, yard, corner, square], [house], [slab, box(50, 5, 60, 8)])
    assert verge not in got and yard in got and square in got and corner in got


def test_gardens_stay_green_where_homes_stand():
    """Ground 0-20 beside a row of houses, 100-120 beside a shop, 200-220 beside a tower without a kind."""
    b = [(box(0, 20, 60, 30), "house", 8.0), (box(100, 20, 130, 40), "retail", 9.0), (box(200, 20, 230, 50), None, 60.0),
         (box(300, 20, 310, 30), None, 7.0), (box(0, 10, 4, 13), "shed", 2.5)]
    f = F.ground_of(b, busy=[box(290, 0, 320, 60)], paved=[box(40, 0, 60, 20)])
    assert f(10, 15) == "garden" and f(2, 9) == "garden"        # behind the shed too
    assert f(50, 10) == "paved"                                 # the register: a public footway before the houses
    assert f(110, 15) == f(210, 10) == "open"
    assert f(305, 10) == "paved"                                # a small building on shopping land
    assert F.ground_of(b, busy=[box(290, 0, 320, 60)], paved=[box(40, 0, 60, 20)], register=True)(305, 10) == "garden"
    assert F.ground_of(b)(305, 10) == "garden" and F.ground_of(b)(30, 80) == "open"      # 50 m from any home


def test_a_small_building_between_towers_is_no_home():
    small, tower = (box(0, 0, 12, 12), None, 8.0), lambda x: (box(x, 0, x + 30, 40), None, 90.0)
    assert F.ground_of([small, tower(14), tower(46), tower(-32)])(6, -3) == "open"
    houses = [(box(x, 0, x + 10, 10), None, 8.0) for x in (14, 28, -14)]
    assert F.ground_of([small, *houses, tower(42), tower(-50)])(6, -3) == "garden"
    big = [(box(x, 0, x + 30, 40), None, 9.0) for x in (14, 46, -32)]         # low buildings, however wide, are no towers
    assert F.ground_of([small, *big])(6, -3) == "garden"
    assert F.ground_of([(small[0], "house", 8.0), tower(14), tower(46), tower(-32)])(6, -3) == "garden"


def test_squares_stay_under_the_pavement():
    edges = [(2.0, 0.0, 10.0), (-2.0, 0.0, 9.97), (30.0, 0.0, 5.0)]
    down = F.under_pavement(edges, 0.15)
    level = 10.0 + 0.15 - F.UNDER_KERB_M
    assert down(0, 0, 5.0, level, 0, 0) == pytest.approx(0.03)
    assert down(0, 0, 5.0, level - 0.2, 0, 0) == 0.0 and down(0, 60, 5.0, level, 0, 0) == 0.0
    assert down(0, 0, 5.0, level + 1.0, 0, 0) == F.SINK_MAX_M


def test_squares_leave_a_garden_and_a_tree_pit_open():
    pit = box(100.0, 15.0, 101.25, 16.25)
    ground = _ground(_squares(lawns=[pit], paves=lambda x, y: x > 60))
    assert ground.intersection(pit).area < 0.05 and ground.contains(Point(103, 15.5))
    assert ground.intersection(box(0, 7.2, 59, 27)).area == 0.0 and ground.contains(Point(65, 15))


def test_the_terrain_goes_under_the_middle_of_the_squares():
    sqs = [(5.0, 5.0, 10.0, 4.0, 0.1, 0.0), (15.0, 5.0, 10.0, 3.0, 0.0, 0.0), (205.0, 5.0, 10.0, 9.0, 0.0, 0.0)]
    a, b = F.bodies(sqs)
    assert a["level"] - placement.TERRAIN_WATER_M == pytest.approx(3.0 - F.DIP_M)
    assert b["level"] - placement.TERRAIN_WATER_M == pytest.approx(9.0 - F.DIP_M)
    from shapely.geometry import Polygon
    under, = [Polygon(r) for r in a["rings"]]           # the two touching squares are one floor, short of their edge
    assert under.equals(box(2.5, 2.5, 17.5, 7.5))
    assert 'code="coupledcarla.water"' in placement.with_water("<OpenDRIVE></OpenDRIVE>", [a, b])
    assert F.bodies([]) == [] and F.bodies([(1.0, 1.0, 2.5, 0.0, 0.0, 0.0)]) == []     # a lone small square


def test_an_items_top_face_is_the_square():
    """The cube's pivot is its middle: its top's middle has to lie on the square's middle whatever the tilt."""
    (k, x, y, z, yaw, scale, kind, tilt, at), = F.items([(100.0, 50.0, 10.0, 7.0, 0.05, -0.02)], 3)
    n = [-0.05, 0.02, 1.0]
    top = [a + 5.0 * b for a, b in zip((x, y, z), n)]
    assert (k, yaw, scale, kind, at) == (3, 0.0, 10.0, "ground", [100.0, 50.0])
    assert math.dist(top, (100.0, 50.0, 7.0)) < 0.02
    assert tilt == [pytest.approx(math.degrees(math.atan(0.05)), abs=1e-3), pytest.approx(math.degrees(math.atan(0.02)), abs=1e-3)]


def test_what_stood_on_the_ground_stands_on_the_squares(tmp_path):
    P._FORECOURTS[str(tmp_path)] = [(100.0, 50.0, 10.0, 7.0, 0.1, 0.0)]
    try:
        lift = P.lift_for(tmp_path)
        bench, house, far = [0, 102.0, 50.0, 6.5, 0, 1, "furniture"], [0, 100.0, 50.0, 6.5, 0, 1, "building"], \
            [0, 120.0, 50.0, 6.5, 0, 1, "furniture"]
        assert lift([bench, house, far]) == 1 and bench[3] == pytest.approx(7.2) and house[3] == far[3] == 6.5
    finally:
        P._FORECOURTS.pop(str(tmp_path))
    assert P.lift_for(tmp_path) is None


def test_no_grass_blades_on_paving(tmp_path):
    P._FORECOURTS[str(tmp_path)] = [(100.0, 50.0, 10.0, 7.0, 0.0, 0.0)]
    try:
        on, edge, off = ([0, x, 50.0, 6.9, 0, 1, "grass"] for x in (102.0, 105.5, 107.0))
        P.lift_for(tmp_path)([on, edge, off])
        assert [m[6] for m in (on, edge, off)] == ["grass_on_paving", "grass_on_paving", "grass"] and on[3] == 6.9
    finally:
        P._FORECOURTS.pop(str(tmp_path))


def test_paving_reaches_under_shops_but_not_under_homes():
    under = box(20, 28, 180, 34)        # behind the front of the row at y = 27
    assert under.difference(_ground(_squares())).area < 1.0
    ground = _ground(_squares(home=lambda g: True))
    assert ground.intersection(box(20, 30.5, 180, 34)).area == 0.0 and ground.contains(Point(100, 20))
    assert not _ground(_squares()).contains(Point(100, 45))        # nor deep under a big building


def test_a_maps_plan_is_kept_until_something_changes(tmp_path, monkeypatch):
    monkeypatch.setattr(P, "PLANS", tmp_path / "plans")
    mdir = tmp_path / "town"
    (mdir / "real").mkdir(parents=True)
    for f in ("map.osm", "geo.net.xml"):
        (mdir / f).write_text("x")
    calls, said = [], []

    def work(m, text, mc, log):
        calls.append(text)
        log("laid")
        return text + "+", 1, [(box(0, 0, 4, 2), 0.15)], {"lanes": 1}, [(1.0, 2.0, 10.0, 3.0, 0.0, 0.1)]
    monkeypatch.setattr(P, "_pavements_for", work)
    low = [{"level": 5.9, "rings": [[[0.0, 0.0], [2.5, 0.0], [2.5, 2.5]]]}]
    known = []
    monkeypatch.setattr(F, "lowered", lambda sqs, text, kerb, by_grid=True, check=None: known.append(by_grid) or low)
    for k in range(2):
        assert P.pavements_for(mdir, "a", {}, log=said.append) == ("a+", 1)
        assert P.forecourts_of(mdir) == [(1.0, 2.0, 10.0, 3.0, 0.0, 0.1)] and P.provenance_of(mdir) == {"lanes": 1}
        assert P.lawn_lowered_of(mdir) == low
        (g, z), = P._SLABS[str(mdir)]
        assert g.equals(box(0, 0, 4, 2)) and z == 0.15
    assert len(calls) == 1 and said == ["laid", "laid"]
    P.pavements_for(mdir, "a", {"scenery": {"building_fronts": False}}, log=said.append)      # an option
    (mdir / "real" / "osm_scenery.json").write_text("{}")                                       # the map's data
    P.pavements_for(mdir, "a", {}, log=said.append)
    P.pavements_for(mdir, "b", {}, log=said.append)                                             # the roads
    assert len(calls) == 4
    for f in (tmp_path / "plans").iterdir():
        f.write_bytes(b"damaged")
    assert P.pavements_for(mdir, "b", {}, log=said.append) == ("b+", 1) and len(calls) == 5
    (tmp_path / "plans" / f"{P._GRID[str(mdir)][0]}.elsewhere").touch()     # check_lawn found it wrong: once more, without
    for _ in range(2):
        assert P.pavements_for(mdir, "b", {}, log=said.append) == ("b+", 1) and not P._GRID[str(mdir)][1]
    assert len(calls) == 6 and known == [True] * 5 + [False]
    for d in (P._SLABS, P._PROV, P._FORECOURTS, P._LOWERED):
        d.pop(str(mdir), None)


def test_a_street_without_a_pavement_meets_the_paving_flush():
    """Eindhoven 2026-12-26: squares at a pavement's height stopped short of such a street, a sawtooth 0.2 m high."""
    roads, _ = parse(xodr(road("1", 0, 0, 0.0, 200, z=5.0)))
    sqs = F.squares(roads, [], [LANES], TOWN, [], lambda x, y: True, P.KERB_HEIGHT_M, kinds=P.TRAFFIC)
    edge = LANES.bounds[3]
    ground = _ground(sqs)
    assert ground.contains(box(20, edge - 0.1, 180, edge + 5.0))        # no gap beside it, and under its edge
    z0 = roads[0].z(50.0)
    near = [s for s in sqs if 20 < s[0] < 180 and abs(s[1] - edge) < 5]
    assert near and all(z0 - 0.05 < s[3] <= z0 - 0.02 for s in near)    # under the road's surface, over CARLA's lawn


def test_a_hole_in_the_paving_is_closed_but_not_a_garden():
    hole = box(95, 20, 100, 25)

    def paves(x, y):
        return not hole.contains(Point(x, y))
    assert _ground(_squares(paves=paves)).contains(hole.centroid)
    paves.garden = lambda x, y: hole.contains(Point(x, y))
    assert not _ground(_squares(paves=paves)).contains(hole.centroid)



def _lifted(tmp_path, items, planes=(), sqs=((100.0, 50.0, 10.0, 7.0, 0.0, 0.0),), slabs=()):
    """The items after lift_for on a map with these squares and pavements beside one level street at z = 6.85."""
    key, mesh = str(tmp_path), "/Game/T/SM_T_House.SM_T_House"
    P._FORECOURTS[key], P._SLABS[key] = list(sqs), list(slabs)
    P._TEXTS[key] = xodr(road("1", 0, -40, 0.0, 200, z=7.0 - P.KERB_HEIGHT_M, walk=4.0))
    try:
        P.lift_for(tmp_path)(items, [mesh], planes)
    finally:
        for d in (P._FORECOURTS, P._SLABS, P._TEXTS):
            d.pop(key)
    return items


def test_houses_beside_the_paving_stand_on_the_ground_that_is_seen(tmp_path, monkeypatch):
    from coupledcarla import crowdpeds
    monkeypatch.setattr(lawn, "height", lambda roads, kerb=0.0: lambda x, y: 7.0 - P.KERB_HEIGHT_M - 0.05)
    monkeypatch.setattr(crowdpeds, "mesh_dims", lambda: {"/Game/T/SM_T_House.SM_T_House": {"ext": [5, 5, 4], "off": [0, 0, 4]}})
    hidden = [(100.0, 50.0, 80.0, 6.0, 0.0, 0.0)]       # the scenery's own ground, a metre under the paving
    house, glass, far = [0, 100.0, 58.0, 5.7, 0, 1, "building"], [0, 100.0, 58.0, 5.7, 0, 1, "building"], \
        [0, 130.0, 80.0, 5.7, 0, 1, "building"]
    shop = [0, 100.0, 53.2, 8.7, 0, 1, "facade"]
    _lifted(tmp_path, [house, glass, far, shop], hidden)
    behind = 7.0 - P.KERB_HEIGHT_M - 0.05   # 5 cm under the road: the lowest ground at its foot
    assert house[3] == glass[3] == pytest.approx(behind - P.HOUSE_SINK_M, abs=0.02)
    assert shop[3] - house[3] == pytest.approx(3.0, abs=0.011) and far[3] == 5.7
    monkeypatch.setattr(crowdpeds, "mesh_dims", lambda: {"/Game/T/SM_T_House.SM_T_House": {"ext": [5, 5, 4], "off": [0, 0, 4.4]}})
    assert _lifted(tmp_path, [[0, 100.0, 58.0, 5.7, 0, 1, "building"]], hidden)[0][3] == pytest.approx(house[3] - 0.4, abs=0.02)
    high = [0, 100.0, 58.0, 6.95, 0, 1, "building"]
    assert _lifted(tmp_path, [high], hidden)[0][3] == 6.95      # never down


def test_a_signs_plate_goes_up_with_its_post(tmp_path):
    post, plate = [0, 100.0, 50.0, 6.0, 0, 1, "sign"], [0, 100.0, 50.0, 8.2, 0, 1, "sign"]
    _lifted(tmp_path, [post, plate], [(100.0, 50.0, 80.0, 6.0, 0.0, 0.0)])
    assert post[3] == 7.0 and plate[3] == pytest.approx(9.2)


def test_things_on_a_sloping_pavement_stand_at_its_height_there(tmp_path):
    line = [(x, 1.0, 5.0 + 0.05 * x) for x in range(0, 101, 5)]
    lamps = [[0, float(x), 1.5, 4.0 + 0.05 * x, 0, 1, "lamp"] for x in (3, 50, 98)]
    _lifted(tmp_path, lamps, sqs=(), slabs=[(box(0, 0, 100, 2), line)])
    assert [it[3] for it in lamps] == [pytest.approx(5.0 + 0.05 * it[1], abs=0.011) for it in lamps]


def test_ground_under_closed_tree_crowns_is_found(tmp_path):
    np = pytest.importorskip("numpy")
    pytest.importorskip("requests")
    from coupledcarla import canopy
    left, top = canopy.mercator(51.5, 31.3)
    z = np.zeros((200, 200), np.uint8)
    z[50:100, 50:100] = 12          # a grove north-west of the middle
    (tmp_path / "real").mkdir()
    canopy.Canopy(z, left, top, 1.2).save(tmp_path / "real" / "canopy.npz")
    k = math.cos(math.radians(51.5))        # ground metres per Mercator metre

    def xy(lat, lon):
        x, y = canopy.mercator(lat, lon)
        return (x - left) * k, (y - top) * k
    share = P.canopy_share(tmp_path, xy)
    assert share(75 * 1.2 * k, -75 * 1.2 * k) == 1.0 and share(150 * 1.2 * k, -75 * 1.2 * k) == 0.0
    assert share(50 * 1.2 * k, -75 * 1.2 * k) == pytest.approx(0.5, abs=0.06) and share(9e4, 9e4) == 0.0
    assert P.canopy_share(tmp_path / "none", xy)(1.0, 1.0) == 0.0


def test_an_enclosed_bed_is_level_with_the_paving(tmp_path):
    bed, park = box(90, 14, 98, 19), box(20, 7, 60, 26.9)
    roads, _ = parse(xodr(road("1", 0, 0, 0.0, 200, z=5.0, walk=4.0)))
    level = []
    sqs = F.squares(roads, PAVED, [LANES], TOWN, [bed, park], lambda x, y: True, P.KERB_HEIGHT_M, level=level)
    ground, turf = _ground(sqs), _ground(level)
    assert bed.difference(ground.union(turf)).area < 0.01 and bed.difference(ground).area > 0.7 * bed.area
    top = 5.0 + P.KERB_HEIGHT_M - F.UNDER_KERB_M
    assert all(-1e-9 <= top - F.LEVEL_UNDER_M - z <= 0.036 for _, _, _, z, *_ in level) and turf.intersection(LANES).area == 0.0
    P._LAWNS[str(tmp_path)], P._FORECOURTS[str(tmp_path)] = [(94.0, 16.0, 10.0, 5.1, 0.0, 0.0, "lawn")], [(105.0, 16.0, 10.0, 5.12, 0.0, 0.0)]
    try:        # what grows there stands on it; no blades, as on CARLA's own lawn
        tree, blades = [0, 94.0, 16.0, 4.6, 0, 1, "tree"], [0, 93.0, 16.0, 4.6, 0, 1, "grass"]
        P.lift_for(tmp_path)([tree, blades])
        assert tree[3] == 5.1 and blades[3] == 4.6
    finally:
        P._LAWNS.pop(str(tmp_path)), P._FORECOURTS.pop(str(tmp_path))


def test_the_dip_under_the_paving_ends_a_lawn_grid_inside_it():
    small, big = (parse(xodr(road("1", 0, 0, 0.0, n)))[0] for n in (2000, 2700))
    assert REAL_LAWN(small).step == 2.5 and REAL_LAWN(big).step == 5.0
    ring = F.bodies([(5.0, 5.0, 10.0, 4.0, 0.0, 0.0), (15.0, 5.0, 10.0, 4.0, 0.0, 0.0)], inside=4.0)[0]["rings"][0]
    assert [f(x for x, _ in ring) for f in (min, max)] == pytest.approx([4.0, 16.0])
    ring = F.bodies([(5.0, 5.0, 10.0, 4.0, 0.0, 0.0), (15.0, 5.0, 10.0, 4.0, 0.0, 0.0)], inside=4.0, roads=[box(0, -8, 20, 0.5)])[0]["rings"][0]
    assert min(y for _, y in ring) == pytest.approx(0.0) and max(y for _, y in ring) == pytest.approx(6.0)     # up to the road


def test_paving_slopes_down_to_a_sunk_square():
    sqs = [(5.0, 5.0, 10.0, 4.0, 0.0, 0.0), (15.0, 5.0, 10.0, 4.0, 0.0, 0.0), (20.625, 5.0, 1.25, 3.85, 0.0, 0.0), (35.0, 5.0, 10.0, 9.0, 0.0, 0.0)]
    got, _ = F.eased(sqs)
    assert _ground(got).symmetric_difference(_ground(sqs)).area < 0.01 and sqs[0] in got and sqs[3] in got

    def top(x, y):
        return max(z + zx * (x - a) + zy * (y - b) for a, b, T, z, zx, zy in got if abs(x - a) <= T / 2 and abs(y - b) <= T / 2)
    assert top(19.99, 5.0) - 3.85 < 0.05 and top(17.0, 5.0) == pytest.approx(4.0, abs=0.01) and 3.85 < top(19.0, 5.0) < 3.97
    terrace = [(5.0, 5.0, 10.0, 4.0, 0.0, 0.0), (15.0, 5.0, 10.0, 4.5, 0.0, 0.0)]
    assert F.eased(terrace) == (terrace, [])
    hill = [(x, 5.0, 10.0, 4.0 + 0.1 * x, 0.1, 0.0) for x in (5.0, 15.0)] + [(20.625, 5.0, 1.25, 5.9125, 0.1, 0.0)]
    got = F.eased(hill)[0]      # 0.15 m under a street that climbs at 10 %
    assert top(19.99, 5.0) - 5.85 < 0.05 and top(12.0, 5.0) == pytest.approx(5.2, abs=0.01)
    paving, lawn = F.eased([sqs[2]], [(26.25, 5.0, 10.0, 3.98, 0.0, 0.0)])     # a bed beside it goes down with it
    assert paving == [sqs[2]] and min(z - abs(zx) * T / 2 for _, _, T, z, zx, _ in lawn) < 3.9 and _ground(lawn).area == pytest.approx(100.0)


def test_the_ground_under_the_paving_is_polygons_only():
    # a row of 2.5 m squares along a road: 2.5 m in from its open side is the row's edge at the road, a line
    row = [(1.25 + 2.5 * k, 8.75, 2.5, 0.0, 0.0, 0.0) for k in range(4)]
    road, big = box(-10, 10, 60, 20), (35.0, 5.0, 10.0, 0.0, 0.0, 0.0)
    squares = unary_union([box(0, 7.5, 10, 10), box(30, 0, 40, 10)])
    whole = unary_union([squares, road]).buffer(0.02, join_style=2).buffer(-2.52, join_style=2)
    assert whole.intersection(squares).geom_type == "GeometryCollection"        # what shapely is slow with
    got = F._within([*row, big], 2.5, [road])
    assert got.geom_type == "MultiPolygon" and got.is_valid
    assert got.area == pytest.approx(5.0 * 7.5) == pytest.approx(whole.intersection(squares).area)
    assert F._within(row, 2.5, [road]).is_empty


def test_the_level_lawn_is_carlas_own_raised():
    turf = [(25.0, 25.0, 10.0, 1.0, 0.0, 0.0), (31.25, 21.25, 2.5, 0.96, 0.0, 0.0), (350.0, 25.0, 2.5, 7.0, 0.1, 0.0)]
    near, far = sorted(F.lawn_meshes(turf), key=lambda m: m[0][0])
    pts = {tuple(near[0][i:i + 2]): near[0][i + 2] for i in range(0, len(near[0]), 3)}
    assert pts[20.0, 20.0] == 1.0 and pts[30.0, 21.25] == pts[32.5, 20.0] == 0.96     # no step: the lower
    assert pts[18.75, 25.0] == 0.88 and pts[33.75, 20.0] == 0.84 and min(pts.values()) == 0.84 and len(pts) == 11 * 11 + 2 * 5
    assert len(near[1]) == 6 * (10 * 10 + 2 * 4) and len(far[1]) == 6 * 16 and max(far[0][2::3]) == 7.125 and min(far[0][2::3]) == 6.755
    v = [near[0][3 * k:3 * k + 3] for k in near[1][:3]]     # Unreal's front face looks up
    assert (v[2][0] - v[0][0]) * (v[1][1] - v[0][1]) - (v[2][1] - v[0][1]) * (v[1][0] - v[0][0]) > 0
    assert F.lawn_meshes([]) == []
    low = [z for m in F.lawn_meshes(turf[:1], lambda x, y: 0.5 if x < 25.0 else -9.0) for z in m[0][2::3]]
    assert {round(z, 2) for z in low} == {1.0, 0.48, -0.62}       # under CARLA's own beside it, however low ... not that low


def test_the_lawn_goes_up_to_the_pavings_edges():
    """2026-12-27, Burlington: 5 to 10 cm of dark side all along the paving in the open."""
    lane = box(-100.0, 0.0, 100.0, 19.0)
    sqs = [(25.0, 25.0, 10.0, 1.0, 0.01, 0.0), (31.25, 21.25, 2.5, 1.06, 0.01, 0.0)]
    rims = F.verges(sqs, [(17.5, 27.5, 5.0, 1.0, 0.0, 0.0)], lambda sq: sq.intersects(lane))
    assert (30.625, 28.125) in rims and (24.375, 30.625) in rims and (33.125, 20.625) in rims
    assert not any(x < 20.0 and 25.0 < y < 30.0 or y < 19.0 for x, y in rims) and not any(20 < x < 30 and 20 < y < 30 for x, y in rims)
    (v, _), = F.lawn_meshes([], lambda x, y: 0.9, sqs, rims)
    z = {tuple(v[i:i + 2]): v[i + 2] for i in range(0, len(v), 3)}
    assert z[30.0, 27.5] == pytest.approx(1.05 - F.VERGE_LIP_M) and z[31.25, 27.5] == pytest.approx(0.88)      # under CARLA's own
    assert F.verges([], [], None) == []
    roads, rims = parse(xodr(road("1", 0, 0, 0.0, 200, z=5.0)))[0], []      # flush with a street: also at its edge, under it
    F.squares(roads, [], [LANES], TOWN, [], lambda x, y: x < 100.0, P.KERB_HEIGHT_M, kinds=P.TRAFFIC, rims=rims)
    assert any(100.0 < x < 101.0 and 2.5 < y < 4.5 for x, y, _ in rims) and not any(5.0 < x < 195.0 and abs(y) < 1.8 for x, y, _ in rims)


def test_the_raised_lawn_never_stands_over_a_lane():
    """2026-12-27, Eindhoven, CARLA (502.5, -1417.5): the lane at 6.846, the raised lawn at 6.918 over 5 cm of its edge."""
    roads, edge = parse(xodr(road("1", 400, 1420.65, 0.0, 200, z=6.846)))[0], -1417.45     # CARLA y of its edge
    turf = [(503.125, -1416.875, 1.25, 6.918, 0.0, 0.0)]

    def over(off):
        return [(x, y, z) for v, t in F.lawn_meshes(turf, off=off) for k in sorted(set(t)) for x, y, z in [v[3 * k:3 * k + 3]]
                if y < edge and z > 6.846 - F.LANE_CLEAR_M]
    off = F.over_lanes(roads, P.TRAFFIC, turf)
    assert over(()) and (503.125, -1416.875) in off and not over(off)
    assert F.lawn_meshes(turf, off=off)         # the pieces away from the lane stay
    low = [(*turf[0][:3], 6.846 - 0.05, 0.0, 0.0)]      # well under the lane it may lie: that closes the paving's edge
    assert F.over_lanes(roads, P.TRAFFIC, low) == [] == F.over_lanes(roads, P.TRAFFIC, []) == F.over_lanes([], P.TRAFFIC, turf)
    assert F.over_lanes(roads, P.TRAFFIC, [(503.125, -1396.875, 1.25, 6.918, 0.0, 0.0)]) == []


def test_the_lawn_is_raised_once_a_world():
    from coupledcarla import scenery
    made, w = [], SimpleNamespace(id=7, spawn_custom_mesh=lambda *a: made.append(a))
    s = SimpleNamespace(world=w, log=lambda m: None)
    for world_id in (7, 7, 8):
        w.id = world_id
        scenery.Scenery._raise_lawn(s, [([0.0] * 9, [0, 1, 2])])
    assert len(made) == 2 and made[0][2] == "grass"
    s.world = SimpleNamespace(id=9)     # a server without it keeps its lawn as it is
    scenery.Scenery._raise_lawn(s, [([0.0] * 9, [0, 1, 2])])


def test_carlas_lawn_is_raised_only_where_it_lies_under_the_paving(monkeypatch):
    bed, roads = box(90, 14, 98, 19), parse(xodr(road("1", 0, 0, 0.0, 200, z=5.0, walk=4.0)))[0]
    for z, n in ((5.05, True), (5.3, False)):
        from coupledcarla import lawn
        monkeypatch.setattr(lawn, "height", lambda *a, z=z: lambda x, y: z)
        level = []
        F.squares(roads, PAVED, [LANES], TOWN, [bed], lambda x, y: True, P.KERB_HEIGHT_M, level=level)
        assert bool(level) == n


def test_a_hole_that_nothing_says_is_green_is_paved(monkeypatch):
    hole, roads = box(92.5, 15, 95, 17.5), parse(xodr(road("1", 0, 0, 0.0, 200, z=5.0, walk=4.0)))[0]
    kept = F.without_crumbs         # squares there are refused, as over a road's end in Burlington
    monkeypatch.setattr(F, "without_crumbs", lambda sqs, *a: [s for s in kept(sqs, *a) if not (
        box(s[0] - s[2] / 2, s[1] - s[2] / 2, s[0] + s[2] / 2, s[1] + s[2] / 2).intersects(hole.buffer(-0.1)))])
    for garden in (False, True):
        def paves(x, y):
            return True
        paves.garden = lambda x, y: garden
        level = []
        ground = _ground(F.squares(roads, PAVED, [LANES], TOWN, [], paves, P.KERB_HEIGHT_M, level=level))
        assert bool(level) == garden and (hole.difference(ground).area < 0.01) != garden


def test_planning_over_processes_gives_the_same(monkeypatch):
    seen = [i * i for i in range(50)]       # read, not sent
    assert F._spread(lambda i: seen[i] + 1, 50, True) == F._spread(lambda i: seen[i] + 1, 50, False) == [v + 1 for v in seen]
    import multiprocessing as mp
    monkeypatch.setattr(mp, "get_context", lambda kind: (_ for _ in ()).throw(OSError("no memory")))
    assert F._spread(lambda i: i, 3, True) == [0, 1, 2]


def test_the_lawn_goes_under_the_pavings_edge_and_no_further():
    from shapely.geometry import Polygon
    sqs = [(5.0 + 10 * i, 5.0, 10.0, 4.0 + 0.5 * i, 0.05, 0.0) for i in range(4)]       # one slope, 3.75 at x = 0

    def own(up, road=()):       # a lawn on the same slope, this much over the paving
        z = np.array([[3.75 + 0.05 * (0.3 + 2.5 * i) + up for i in range(40)] for _ in range(30)])
        paved = np.zeros(z.shape, bool)
        for k in road:
            paved[k] = True
        return SimpleNamespace(step=2.5, x0=0.3, y0=-20.7, grid=z, by_road=paved, paved=paved)

    def lowest(lawn, i, j):
        x, y = 0.3 + 2.5 * i, -20.7 + 2.5 * j
        zs = [b["level"] - 3.0 for b in F.apron(sqs, lawn) for r in b["rings"] if Polygon(r).contains(Point(x, y))]
        return (min(zs) - 3.75 - 0.05 * x) if zs else None
    # a point just outside the edge (y = -0.7, 11.8) and on it go under the slope at their own place, not under its foot
    assert -0.12 < lowest(own(0.2), 4, 8) < 0.0 and -0.12 < lowest(own(0.2), 10, 9) < 0.0
    assert lowest(own(0.2), 4, 3) is None and lowest(own(0.2), 10, 10) is None      # out of reach; the dip's own
    assert F.apron(sqs, own(-0.05)) == [] == F.apron(sqs, None) and F.apron([], own(0.2)) == []     # under it anyway
    # beside a point under a road, which the server leaves, nothing is pulled down for nothing
    assert all((lowest(own(0.2, [(8, 4), (9, 4)]), i, j) or 0.0) > -0.3 for i in range(3, 6) for j in range(7, 11))


def test_paving_and_level_lawn_lower_carlas_lawn(monkeypatch):
    monkeypatch.setattr(lawn, "height", REAL_LAWN)
    street = xodr(road("1", 0, 0, 0.0, 200, z=7.0))
    sqs = [(x, 15.0, 10.0, 6.5, 0.0, 0.0) for x in (95.0, 105.0)] + [(115.0, 15.0, 10.0, 6.48, 0.0, 0.0, 90)]
    got = F.lowered(sqs, street, P.KERB_HEIGHT_M)
    dip, edge = min(b["level"] for b in got) - 3.0, max(b["level"] for b in got) - 3.0
    assert dip == pytest.approx(6.5 - F.DIP_M) and 6.3 < edge < 6.7     # a point beside it may stay higher than it
    assert F.lowered([], street, P.KERB_HEIGHT_M) == []


def test_carlas_lawn_is_worked_out_from_the_roads():
    def level(*roads):
        return REAL_LAWN(parse(xodr(*roads))[0])
    grid = [road(str(k), 0, 40 * k, 0.0, 200, z=7.0) for k in range(5)]
    f = level(*grid)
    assert f.step == 2.5 and f(500.0, 0.0) is None
    assert f(100, 80) == f(60, 41) == pytest.approx(6.95, abs=0.001)     # 5 cm under a level road
    assert f(100, 100) == pytest.approx(6.95, abs=0.15)                 # between them it sags a little, as CARLA's does
    up = level(road("1", 0, 0, 0.0, 200, z=7.0, slope=0.05))
    assert up(100, 1) == pytest.approx(11.95, abs=0.03) and up(151, -1) == pytest.approx(14.5, abs=0.03)
    kerbed = REAL_LAWN(parse(xodr(road("1", 0, 0, 0.0, 200, z=7.0, walk=6.0)))[0], 0.15)
    assert kerbed(100, 6.5) == pytest.approx(7.1, abs=0.03)             # under a pavement, 5 cm under that
    assert REAL_LAWN([]) is None


def test_paving_lies_on_the_lawn_away_from_the_streets():
    kerb = [(float(x), 0.0, 7.0) for x in range(0, 201, 3)]
    z = F.height_of(kerb, lawn=lambda x, y: 4.0)
    assert z(100, 2) == pytest.approx(7.0, abs=0.01)                # at the kerb: the pavement's height
    assert z(100, 5) > z(100, 9) > z(100, 14)
    assert z(100, 20) == z(100, 100) == pytest.approx(4.0 + F.LAWN_LIP_M)
    assert F.height_of(kerb, lawn=lambda x, y: None)(100, 100) == pytest.approx(7.0) and z(100, 900) is None


def test_the_lawn_never_comes_through_a_wide_lane():
    """2026-12-27, New York: green patches on the carriageway, from paving at a kerb's height with no road point near."""
    pts = F.rim_points(parse(xodr(road("1", 0, 0, 0.0, 20, z=5.0)))[0], ("driving",))
    ys = sorted({round(y, 3) for _, y, _ in pts})
    assert ys[-1] == pytest.approx(3.2, abs=0.4) and max(b - a for a, b in zip(ys, ys[1:])) <= 1.0
    level = [(25.0, 25.0, 10.0, 1.0, 0.0, 0.0)]
    (v, t), = F.lawn_meshes(level, bare=[(30.625, 20.625)])
    assert len(t) == 6 * (10 * 10 - 1)


def _junction_49():
    """Burlington's junction 49: one cycle path (road 1692) between the ends of two (1496, 1334), these cut to 3 m."""
    lanes = ('<lanes><laneOffset s="0" a="{}" b="0" c="0" d="0"/><laneSection s="0"><center><lane id="0" type="none"/></center><right>'
             '<lane id="-1" type="biking"><width sOffset="0" a="2.0" b="0" c="0" d="0"/></lane></right></laneSection></lanes></road>')

    def path(rid, junction, x, y, hdg, length, shape, off, link=""):
        return (f'<road name="" length="{length}" id="{rid}" junction="{junction}"><link>{link}</link><planView><geometry s="0" x="{x}" '
                f'y="{y}" hdg="{hdg}" length="{length}">{shape}</geometry></planView><elevationProfile><elevation s="0" a="37.74" b="0" '
                f'c="0" d="0"/></elevationProfile>' + lanes.format(off))
    turn = ('<paramPoly3 aU="0" bU="8.94427191" cU="-7.15541753" dU="0" aV="0" bV="0" cV="3.57770876" dV="0" pRange="normalized"/>')
    on = '<{}cessor elementType="road" elementId="{}" contactPoint="{}"/>'
    return xodr(path(1692, 49, 370.38555712, 2053.73459922, 0.53147817, 5.90591096, turn, 2.0,
                     on.format("prede", 1496, "end") + on.format("suc", 1334, "start")),
                path(1496, -1, 370.25 - 3 * math.cos(0.069), 2055.73 - 3 * math.sin(0.069), 0.069, 3.0, "<line/>", 0.0),
                path(1334, -1, 370.25, 2055.73, 0.069 - math.pi, 3.0, "<line/>", 0.0))


def test_a_junctions_fill_is_carlas_own():
    """As CARLA's library (Map::GenerateJunctionFill) printed it: its caps lean into the junction, y the other way."""
    (x0, y0, fill, lanes, verts), = lawn.junction_fills(parse(_junction_49())[0])
    assert (x0, y0) == pytest.approx((368.34, -2058.73), abs=0.03)
    assert ["".join(".f"[int(c)] for c in row) for row in fill] == (
        ["f" * 17] * 2 + ["fff...........fff"] * 7 + ["ffff...........ff"] * 2 + ["f" * 17] * 2)
    assert verts[:, 2] == pytest.approx(37.74) and lanes.area == pytest.approx(6.65, abs=0.05)


def test_the_lawns_grid_starts_where_carlas_does():
    """From the lanes' own edge it lay 0.9 m off on three of four maps, and what was lowered lay beside the paving."""
    f = REAL_LAWN(parse(_junction_49())[0])
    # the outermost of the junction's fill, here its box; CARLA: 50 m and twice 10 m on, and half a cell
    assert (f.y0 + 2058.73 + 70.0) % 2.5 == pytest.approx(1.25, abs=0.03)
    j, i = np.nonzero(f.paved)
    assert len(i) and (f.y0 + j * f.step).min() > -2058.9 and (f.x0 + i * f.step).max() < 377.0


@pytest.mark.parametrize("name", ["burlington_vt", "chernihiv", "new_york_midtown", "eindhoven_centre"])
def test_the_lawns_grid_starts_where_carlas_does_on_four_maps(name):
    """tests/data/lawn_grid.json.gz: the outermost roads of each map, and the bounds CARLA's library gave its whole mesh.
    Nobody has that library at hand, so the start is our own sum (lawn.height); 0.9 m beside it, grass came through."""
    import gzip
    import json
    from pathlib import Path
    with gzip.open(Path(__file__).parent / "data" / "lawn_grid.json.gz", "rt") as f:
        cut = json.load(f)[name]
    got = REAL_LAWN(parse(cut["xodr"])[0], P.KERB_HEIGHT_M)
    assert got.step == cut["step"]
    # CARLA pads the mesh by 50 m and twice 10, and the lawn's points lie in the middle of cells of 2.5 m
    assert (got.x0, got.y0) == pytest.approx([v - 70.0 + 1.25 for v in cut["carla"][0]], abs=0.03)


def test_a_lawn_that_lies_elsewhere_is_told_and_left_alone(tmp_path, monkeypatch):
    """Where the sum does not hold, rays say so after the load, and the next plan lowers and raises nothing by it."""
    monkeypatch.setitem(sys.modules, "carla", SimpleNamespace(Location=lambda x, y, z: (x, y, z)))
    monkeypatch.setattr(P, "PLANS", tmp_path / "plans")
    monkeypatch.setattr(lawn, "height", REAL_LAWN)
    street = xodr(road("1", 0, 0, 0.0, 200, z=7.0, slope=0.02))
    sqs = [(x, 15.0, 10.0, 6.4 + 0.02 * x, 0.02, 0.0) for x in range(25, 180, 10)]
    at, md = [], str(tmp_path)
    low = F.lowered(sqs, street, P.KERB_HEIGHT_M, check=at)
    assert 20 < len(at) <= F.CHECKS and F.lowered(sqs, street, P.KERB_HEIGHT_M) == low
    dip = F.lowered(sqs, street, P.KERB_HEIGHT_M, known=False)
    assert 0 < len(dip) < len(low) and all(b in low for b in dip)       # the dip under the paving needs no grid
    monkeypatch.setitem(P._LAWNS, md, [(x, y, 0.0, z, 0.0, 0.0, "check") for x, y, z in at])
    want = {(round(x, 1), round(y, 1)): z for x, y, z in at}

    def world(off, label="Terrain"):
        return SimpleNamespace(cast_ray=lambda a, b: [SimpleNamespace(label=label, location=SimpleNamespace(
            z=want[round(a[0] - 0.003, 1), round(a[1] - 0.002, 1)] + off))])
    said = []
    monkeypatch.setitem(P._GRID, md, ("key", True))
    assert P.check_lawn(world(0.01), md, said.append) == 1.0 and not said
    assert P.check_lawn(world(0.2, "Roads"), md, said.append) is None and not said      # no terrain there (yet)
    assert P.check_lawn(world(0.2), md, said.append) == 0.0 and "elsewhere" in said[0]
    assert (tmp_path / "plans" / "key.elsewhere").exists()
    monkeypatch.setitem(P._GRID, md, ("key", False))
    assert P.check_lawn(world(0.2), md, said.append) is None and len(said) == 1


def test_level_lawn_stays_under_the_paving_it_reaches_under():
    """2026-12-27, Eindhoven: 160 m2 of our own raised lawn up to 2 cm over sloping paving round a bed."""
    paving = [(6.25, 1.25, 2.5, 5.0, 0.02, 0.01), (6.25, 3.75, 2.5, 5.02, 0.02, 0.0)]
    bed = [(3.75, 2.5, 2.5, 5.0, 0.0, 0.0), (6.25, 2.5, 2.5, 5.01, 0.0, 0.0)]        # the second reaches under the paving
    _, z = F._raised(bed, None, paving)
    top = {p: min(q[3] + q[4] * (p[0] / 1000 - q[0]) + q[5] * (p[1] / 1000 - q[1]) for q in paving
                  if max(abs(p[0] / 1000 - q[0]), abs(p[1] / 1000 - q[1])) <= q[2] / 2) for p in z
           if 5000 <= p[0] <= 7500 and 0 <= p[1] <= 5000}
    assert len(top) > 5 and all(z[p] <= t - F.VERGE_LIP_M + 1e-9 for p, t in top.items())
    assert z[2500, 2500] == 5.0         # the bed itself keeps its height


# New York, CARLA (1505, -615): 9.8 m2 of lawn over the paving of a street corner, its points under the junction's fill
SPOT = [(1503.75, -616.25, 2.5, 12.439, -0.0145, 0.0048), (1506.25, -613.75, 2.5, 12.4119, -0.0152, -0.004),
        (1508.75, -611.25, 2.5, 12.3832, -0.0172, -0.0025), (1508.75, -613.75, 2.5, 12.3478, -0.0361, 0.0309),
        (1507.5, -617.5, 5.0, 12.2783, -0.0345, 0.03), (1511.25, -611.25, 2.5, 12.3352, -0.0212, 0.0152),
        (1511.25, -613.75, 2.5, 12.258, -0.0357, 0.0466)]
SPOT_LAWN = [[12.446, 12.444, 12.438, 12.431, 12.428, 6.535, 6.535], [12.446, 12.465, 6.535, 12.426, 12.424, 6.535, 6.535],
             [12.445, 12.449, 12.44, 12.412, 12.407, 6.535, 6.535], [12.447, 12.438, 12.427, 12.409, 12.396, 6.535, 6.535],
             [12.425, 12.417, 12.427, 12.398, 12.379, 12.358, 6.535], [12.42, 12.406, 12.398, 12.391, 12.383, 12.347, 12.326],
             [12.42, 12.406, 12.398, 12.392, 12.39, 12.345, 12.326]]


def _spot(roads=(), cover=(), up=0.0):
    z = np.array(SPOT_LAWN) + up
    ground = SimpleNamespace(step=2.5, x0=1499.991, y0=-619.644, grid=z, by_road=np.ones(z.shape, bool), paved=z > 10.0,
                             pressed=lambda h: h)

    def lawn_at(x, y):
        u, v = (x - ground.x0) / 2.5, (y - ground.y0) / 2.5
        i, j = int(u), int(v)
        u, v = u - i, v - j
        return z[j, i] + (u * (z[j, i + 1] - z[j, i]) + v * (z[j + 1, i + 1] - z[j, i + 1]) if u >= v else
                          v * (z[j + 1, i] - z[j, i]) + u * (z[j + 1, i + 1] - z[j + 1, i]))
    return F.raised(SPOT, list(roads), P.KERB_HEIGHT_M, P.TRAFFIC, list(cover), ground), lawn_at


def _top(sqs, x, y):
    return max((q[3] + q[4] * (x - q[0]) + q[5] * (y - q[1]) for q in sqs if max(abs(x - q[0]), abs(y - q[1])) <= q[2] / 2), default=None)


def _spot_points():
    return [(x, y) for x in np.arange(1502.53, 1512.4, 0.1) for y in np.arange(-619.55, -610.1, 0.1) if _top(SPOT, x, y) is not None]


def test_paving_goes_up_over_a_lawn_the_server_leaves():
    sqs, lawn_at = _spot()
    at = _spot_points()
    grass = [[(x, y) for x, y in at if lawn_at(x, y) > _top(q, x, y)] for q in (SPOT, sqs)]
    assert len(grass[0]) > 3000 and len(grass[1]) < 0.6 * len(grass[0])        # 100 a square metre
    # what is left is a lawn higher than paving may go up
    assert all(lawn_at(x, y) - _top(SPOT, x, y) > F.RAISED_MAX_M - 2 * F.RAISED_FIT_M - 0.01 for x, y in grass[1])
    rise = {p: _top(sqs, *p) - _top(SPOT, *p) for p in at}
    assert 0.02 < max(rise.values()) <= F.RAISED_MAX_M + F.RAISED_FIT_M and min(rise.values()) > -F.RAISED_FIT_M
    # no step grows by more than 1 cm: side by side they go up together
    beside = [abs(rise[p] - rise[q]) for p in rise for q in ((p[0] + 0.1, p[1]), (p[0], p[1] + 0.1)) if q in rise]
    assert beside and max(beside) <= 0.01 + 0.1 * F.RAISED_SLOPE
    assert sum(q[2] ** 2 for q in sqs) == pytest.approx(sum(q[2] ** 2 for q in SPOT))       # no square is lost
    assert _spot(up=-0.5)[0] == SPOT                                    # nothing comes through: as they were
    assert _spot(cover=[box(1495, -625, 1520, -605)])[0] == SPOT        # nor in sight, under a pavement
    assert F.raised(SPOT, [], 0.15, P.TRAFFIC, [], None) == SPOT and F.raised([], [], 0.15, P.TRAFFIC, [], None) == []


def test_raised_paving_stays_under_the_kerb_beside_it():
    """A lane 2.5 cm over the paving along x = 1508.75: the raise leaves it 1 cm, and water still runs off to it."""
    p, s = (1508.6, -612.5), _spot()[0]
    beside = parse(xodr(road("1", p[0] + 3.2 + 0.15, 600, math.pi / 2, 30, z=_top(SPOT, *p) + 0.025)))[0]
    held = _spot(roads=beside)[0]
    assert _top(held, *p) <= _top(SPOT, *p) + 0.015 + F.RAISED_FIT_M < _top(s, *p)
    assert any(_top(held, x, y) > _top(SPOT, x, y) + 0.02 for x, y in _spot_points())       # away from it, it goes up


def test_a_tree_and_a_post_go_up_with_raised_paving(tmp_path):
    sqs, _ = _spot()
    x, y = max(_spot_points(), key=lambda p: _top(sqs, *p) - _top(SPOT, *p))
    got = []
    for paving in (SPOT, sqs):
        P._FORECOURTS[str(tmp_path)] = paving
        try:
            items = [[0, x, y, 12.2, 0, 1, kind] for kind in ("tree", "furniture", "sign")]
            P.lift_for(tmp_path)(items)
        finally:
            P._FORECOURTS.pop(str(tmp_path))
        got.append([m[3] for m in items])
        assert got[-1] == [pytest.approx(_top(paving, x, y), abs=0.01)] * 3
    assert all(b - a > 0.02 for a, b in zip(*got))
