"""japanstreet.py: the Japanese street look (street trees, planting strips, guard fences, utility poles and wires,
vending machines) on a synthetic street, its meshes and its scenery feature (no network, no CARLA)."""
import json
import math
from pathlib import Path
from types import SimpleNamespace

import pytest

from coupledcarla import japanstreet as js
from coupledcarla import scenery, sceneryfeatures, streetlook

ROOT = Path(__file__).resolve().parent.parent
pytest.importorskip("shapely")


@pytest.fixture(scope="module")
def cat10():
    return scenery.Catalog("1.0")


LT = SimpleNamespace(Driving=1, Parking=2, Bidirectional=4, Sidewalk=8, Biking=16)
FAKE_CARLA = SimpleNamespace(LaneType=LT)


def placer(cat):
    return scenery.Placer(cat, None, lambda x, y: 0.0, FAKE_CARLA, sidewalks_free=True, lanes=set())


def street(cls, pave, length=120.0, key=(7, 0, -1), z=lambda s: 0.0, kerb_y=0.0, junction_m=4.0):
    """One kerb along +x at y = kerb_y: the road is y < kerb_y, outwards is +y."""
    return {key: [js.Station(float(s), float(s), kerb_y, z(s), 1.0, 0.0, 0.0, 1.0, pave, cls,
                             s < junction_m or s > length - junction_m) for s in range(int(length) + 1)]}


class Buildings:
    """Building fronts at y = front (a row of blocks with gaps)."""

    def __init__(self, front=6.0, gaps=()):
        self.front, self.gaps = front, gaps

    def __call__(self, x, y):
        return y >= self.front and not any(a <= x <= b for a, b in self.gaps)


def space_of(pl, buildings, keep=None, trees=()):
    def lanes(poly, z=None):
        return max(-p[1] for p in poly.exterior.coords) > 0.05       # reaches into the road (y < 0)

    def free(x, y, r):
        return y - r > -0.05 and not buildings(x, y)
    return js.Space(pl, free, lanes, buildings, keep, None, trees)


def in_road(cat, pl, margin=sceneryfeatures.LANE_MARGIN):
    """Furniture whose mesh footprint (as sceneryfeatures.clear_lanes measures it) reaches into the road."""
    data = {"meshes": [cat.path(m) for m, _i in sorted(pl.mesh_index.items(), key=lambda kv: kv[1])],
            "items": pl.items}
    out = []
    for it in pl.items:
        if it[6] != "furniture":
            continue
        poly = sceneryfeatures.footprint(cat, data, it)
        if poly is not None and max(-p[1] for p in poly.exterior.coords) > margin:
            out.append(it)
    return out


def names(pl):
    return {i: m for m, i in pl.mesh_index.items()}


def test_applies_in_japan_only():
    assert js.applies("JP", {}) and js.applies(streetlook.region("JPN"), {"jp_street": "auto"})
    assert not js.applies("NL", {}) and not js.applies(None, {}) and not js.applies("UK", {})
    assert not js.applies("JP", {"jp_street": False}) and not js.applies("JP", {"jp_street": "off"})


def test_road_class_follows_the_way_along_the_lane():
    rc = js.RoadClass([("primary", [(0.0, 0.0), (0.002, 0.0)]), ("tertiary_link", [(0.0, 0.001), (0.001, 0.001)])],
                      lambda la, lo: (lo * 1e5, la * 1e5))       # (lat, lon) -> metres: x = lon, y = lat
    assert rc(8.0, 100.0, 0.0, 1.0) == "primary"           # 8 m beside it, running along it
    assert rc(8.0, 100.0, 1.0, 0.0) is None                # a side street crossing it
    assert rc(40.0, 100.0, 0.0, 1.0) is None               # too far
    assert rc(103.0, 50.0, 0.0, -1.0) == "tertiary"        # _link: its road's class
    assert js.RoadClass(None, lambda la, lo: (lo, la))(0, 0, 1, 0) is None


def test_street_trees_in_wide_pavements_of_main_roads(cat10):
    pl = placer(cat10)
    sp = space_of(pl, Buildings(8.0), trees=[(60.0, 1.0)])         # one tree OSM maps
    n = js.street_trees(pl, cat10, street("primary", 4.0), sp, 35.66)
    trees = sorted(it[1] for it in pl.items if it[6] == "tree")
    assert n == len(trees) >= 8
    assert all(b - a >= js.TREE_SPACING - 1.0 for a, b in zip(trees, trees[1:]))
    assert all(abs(it[2] - js.TREE_KERB) < 1.2 for it in pl.items)     # in the pavement, near the kerb (pivot off)
    assert not any(abs(x - 60.0) < js.TREE_GAP for x in trees)          # the mapped tree's place is kept
    assert all(js.JUNCTION_GAP <= x <= 120 - js.JUNCTION_GAP for x in trees)
    prov = {pl.prov_of[id(it)] for it in pl.items}
    assert prov == {("inferred", "jp_street_trees")}
    # no trees in a narrow pavement, nor along a side street
    for cls, pave in (("primary", 2.5), (None, 4.0)):
        pl2 = placer(cat10)
        assert js.street_trees(pl2, cat10, street(cls, pave), space_of(pl2, Buildings(8.0)), 35.66) == 0


def test_kerb_treatment_by_class_and_shares():
    got = {c: [js.treatment((r, 0, -1), c) for r in range(3000)] for c in ("primary", "tertiary", None)}
    assert set(got[None]) == {None}
    for c in ("primary", "tertiary"):
        sh = got[c].count("shrub") / 3000
        fe = got[c].count("fence") / 3000
        assert abs(sh - js.P_SHRUB[c]) < 0.04 and abs(fe - js.P_FENCE[c]) < 0.04
    assert js.treatment((5, 0, -1), "primary") == js.treatment((5, 0, -1), "primary")       # the same every build


def _key_with(treat, cls="primary"):
    return next((r, 0, -1) for r in range(5000) if js.treatment((r, 0, -1), cls) == treat)


def test_planting_strips_and_fences_stay_off_the_road(cat10):
    pl = placer(cat10)
    sp = space_of(pl, Buildings(8.0))
    js.planting(pl, cat10, street("primary", 3.0, key=_key_with("shrub")), sp)
    bushes = [it for it in pl.items if it[6] == "bush"]
    assert len(bushes) >= 30 and {names(pl)[it[0]] for it in bushes} <= set(js.SHRUB_MESHES)
    assert all(0.4 < it[2] < 1.2 for it in bushes)
    pl = placer(cat10)
    sp = space_of(pl, Buildings(8.0))
    panels, posts = js.guard_fences(pl, cat10, street("secondary", 2.0, key=_key_with("fence", "secondary")), sp)
    assert panels >= 35 and 1 <= posts <= panels
    assert not in_road(cat10, pl, 0.0)
    ys = [it[2] for it in pl.items]
    assert all(0.2 < y < 0.45 for y in ys)
    # rows of 6-15 panels with 4 m access gaps
    xs = sorted(it[1] for it in pl.items if names(pl)[it[0]] == js.FENCE_PANEL)
    gaps = [b - a for a, b in zip(xs, xs[1:]) if b - a > 3.0]
    assert gaps and all(5.5 < g < 6.5 for g in gaps)


def test_nothing_in_a_crosswalk(cat10):
    from shapely.geometry import box
    cross = box(50.0, -10.0, 56.0, 10.0).buffer(js.CROSSING_GAP)
    keep = lambda x, y: cross.contains(__import__("shapely.geometry", fromlist=["Point"]).Point(x, y))  # noqa: E731
    pl = placer(cat10)
    sp = space_of(pl, Buildings(8.0), keep=keep)
    runs = street("primary", 4.0, key=_key_with("fence"))
    js.street_trees(pl, cat10, runs, sp, 35.66)
    js.guard_fences(pl, cat10, runs, sp)
    assert pl.items and not any(49.5 < it[1] < 56.5 for it in pl.items)     # (pivots: up to 1 m off)


def _wires(cat, pl):
    return [it for it in pl.items if it[6] == "sign"]


def test_utility_poles_and_wires_along_side_streets(cat10):
    key = next((7, 0, l) for l in (-1, 1) if js.pole_side((7, 0, l)))
    pl = placer(cat10)
    sp = space_of(pl, Buildings(1.5, gaps=[(0, 300)]))     # no buildings in the way
    poles, spans = js.utility_poles(pl, cat10, street(None, 0.0, length=130.0, key=key), sp, twin=True)
    nm = names(pl)
    ps = [it for it in pl.items if it[6] == "furniture"]
    assert poles == len(ps) >= 4 and spans == poles - 1
    assert not in_road(cat10, pl, 0.0)
    for it in ps:
        assert nm[it[0]] in js.POLES
        y_axis = (-math.sin(math.radians(it[4])), math.cos(math.radians(it[4])))
        assert y_axis[1] > 0.99                     # the crossarm (Unreal +y) away from the road
        assert abs(it[2] - (js.POLE_KERB + 0.1)) < 0.05      # the pole's axis (its pivot) by the road's edge
    xs = sorted(it[1] for it in ps)
    for w in _wires(cat10, pl):
        L = float(nm[w[0]].replace("SM_CC_JP_Wires", "")) * w[5]
        x0 = w[1]
        assert any(abs(x0 - x) < 0.05 for x in xs)           # starts at a pole
        end = x0 + L * math.cos(math.radians(w[4]))
        assert any(abs(end - x) < 0.05 for x in xs)          # and ends at the next
        y_axis = (-math.sin(math.radians(w[4])), math.cos(math.radians(w[4])))
        assert y_axis[1] > 0.99                     # the wires' crossarm side is the poles'
        assert abs(w[5] - 1.0) <= js.POLE_SPAN_TOL
    assert {pl.prov_of[id(it)] for it in pl.items} == {("inferred", "jp_utility_poles")}
    # the other side of the same road and main roads have none
    other = (key[0], key[1], -key[2])
    pl2 = placer(cat10)
    assert js.utility_poles(pl2, cat10, street(None, 0.0, key=other), space_of(pl2, Buildings(9.0)))[0] == 0
    assert js.utility_poles(pl2, cat10, street("tertiary", 0.0, key=key), space_of(pl2, Buildings(9.0)))[0] == 0


def test_wires_follow_a_slope(cat10):
    key = next((9, 0, l) for l in (-1, 1) if js.pole_side((9, 0, l)))
    pl = placer(cat10)
    sp = space_of(pl, Buildings(1.5, gaps=[(0, 300)]))
    js.utility_poles(pl, cat10, street(None, 0.0, length=100.0, key=key, z=lambda s: 0.05 * s), sp)
    for w in _wires(cat10, pl):
        assert len(w) > 7 and w[7][0] == pytest.approx(math.degrees(math.atan(0.05)), abs=0.3)
        # its pivot (the first pole's foot) at that pole's ground height
        assert w[3] == pytest.approx(0.05 * w[1], abs=0.08)


def test_wire_meshes_match_the_spans(cat10):
    for L in js.POLE_SPANS:
        n = f"SM_CC_JP_Wires{L}"
        assert n in cat10 and cat10.size(n)[0] == pytest.approx(L, abs=0.01)
    assert js.span_mesh(30.4, cat10)[0] == "SM_CC_JP_Wires30"
    assert js.span_mesh(11.0, cat10) is None
    m = cat10.by_name["SM_CC_JP_UtilityPole"][1]
    assert m["off"][1] > 0.4                     # the crossarm is on the Unreal +y side
    for s0, s1 in ((0.0, 100.0), (10.0, 37.0), (0.0, 17.0)):
        plan = js.pole_plan(s0, s1, (1, 0, -1))
        assert plan and s0 <= plan[0] and plan[-1] <= s1
        steps = {round(b - a, 6) for a, b in zip(plan, plan[1:])}
        assert len(steps) <= 1 and all(st in js.POLE_SPANS for st in steps)


def test_vending_machines_back_onto_a_building(cat10):
    pl = placer(cat10)
    sp = space_of(pl, Buildings(3.0))
    runs = {(k, 0, -1): street(None, 1.5, key=(k, 0, -1))[(k, 0, -1)] for k in range(40)}
    n = js.vending_machines(pl, cat10, runs, sp)
    vm = [it for it in pl.items if it[6] == "furniture"]
    assert n == len(vm) >= 5
    for it in vm:
        name = names(pl)[it[0]]
        assert name in js.VENDING
        L, W, _H = cat10.size(name)
        assert min(it[4] % 360, 360 - it[4] % 360) < 0.5      # yaw 0: its front (Unreal -y) towards the road
        cy = it[2] + cat10.by_name[name][1]["off"][1]
        assert 3.0 - 0.6 <= cy + W / 2 <= 3.0 and cy - W / 2 > 0.0     # its back at the facade, off the road
    assert {pl.prov_of[id(it)] for it in vm} == {("generated", "jp_vending")}


def test_meshes_and_fallbacks():
    data = json.loads((ROOT / "coupledcarla" / "data" / "street_props.json").read_text())["meshes"]
    cat = scenery.Catalog("1.0")
    for n in list(js.POLES) + list(js.VENDING) + [js.FENCE_PANEL, js.FENCE_POST] + \
            [f"SM_CC_JP_Wires{L}" for L in js.POLE_SPANS]:
        assert n in data and n in cat, n       # regenerate: python tools/street_props.py OUT --data
    assert all(data[n]["fallback"] == "SM_CarlaCola" for n in js.VENDING)
    assert all(m in cat for m in js.SHRUB_MESHES)


def test_feature_applies_to_maps_in_japan_only(tmp_path):
    f = sceneryfeatures.FEATURES["japan_street"]
    assert f["kind"] == "layer" and set(f["sources"]) >= {"jp_street_trees", "jp_utility_poles"}
    stamp = {k: v["version"] for k, v in sceneryfeatures.FEATURES.items() if k != "japan_street"}
    mc = {"bbox": [35.65, 139.69, 35.66, 139.70], "_mdir": str(tmp_path)}
    for iso3, want in (("JPN", True), ("NLD", False), ("GBR", False), (None, False)):
        data = {"features": stamp, "place": {"iso3": iso3}, "items": []}
        missing = [k for k, _h, _w in sceneryfeatures.status(data, mc, tmp_path)]
        assert ("japan_street" in missing) is want, iso3
    data = {"features": stamp, "place": {"iso3": "JPN"}, "items": []}
    mc_off = dict(mc, scenery={"jp_street": False})
    assert "japan_street" not in [k for k, _h, _w in sceneryfeatures.status(data, mc_off, tmp_path)]
    assert sceneryfeatures.stamp()["japan_street"] == 1


def test_layer_merges_into_an_older_file():
    old = {"meshes": ["/Game/a.SM_A"], "items": [[0, 0.0, 0.0, 1.0, 0.0, 1.0, "tree"]], "counts": {"tree": 1}}
    new = {"meshes": ["/Game/a.SM_A", "/Game/CoupledCarla/Street/JP/Pole/SM_CC_JP_UtilityPole.SM_CC_JP_UtilityPole"],
           "items": [[0, 0.0, 0.0, 0.8, 0.0, 1.0, "tree"], [1, 5.0, 0.0, 0.8, 0.0, 1.0, "furniture"]],
           "prov": {"keys": [["register", "osm"], ["inferred", "jp_utility_poles"]], "items": [0, 1]},
           "counts": {"tree": 1, "jp_poles": 1}}
    r = sceneryfeatures.merge_layer(old, new, "japan_street")
    assert r["added"] == 1 and old["counts"]["jp_poles"] == 1
    assert old["items"][-1][3] == pytest.approx(1.0)       # the height its unchanged neighbour was moved by
