"""Raised pavements on generated maps (coupledcarla/pavements.py): sidewalk lanes where OSM / the BGT have them."""

import pytest

pytest.importorskip("shapely")
from shapely.geometry import Polygon, box  # noqa: E402

from coupledcarla import pavements as P  # noqa: E402
from coupledcarla.odroutline import parse, _eval_records  # noqa: E402


def _road(rid, x0, y0, hdg, length, right=("driving",), left=("driving",), width=3.2):
    lanes_r = "".join(f'<lane id="-{i + 1}" type="{t}"><width sOffset="0" a="{width}" b="0" c="0" d="0"/></lane>'
                      for i, t in enumerate(right))
    lanes_l = "".join(f'<lane id="{i + 1}" type="{t}"><width sOffset="0" a="{width}" b="0" c="0" d="0"/></lane>'
                      for i, t in enumerate(left))
    return (f'<road name="" length="{length}" id="{rid}" junction="-1"><planView><geometry s="0" x="{x0}" y="{y0}" '
            f'hdg="{hdg}" length="{length}"><line/></geometry></planView><lanes><laneSection s="0">'
            f'<left>{lanes_l}</left><center><lane id="0" type="none"/></center><right>{lanes_r}</right>'
            f'</laneSection></lanes><objects/><signals/></road>')


def _xodr(*roads):
    return '<?xml version="1.0"?><OpenDRIVE><header/>' + "".join(roads) + "</OpenDRIVE>"


BOTH = {"left": True, "right": True, "separate": set()}
NONE = {"left": False, "right": False, "separate": set()}


def _widths(text, rid="1"):
    """{sign: mid-road width} of the road's sidewalk lanes."""
    r = next(r for r in parse(text)[0] if r.id == rid)
    out = {}
    for s0, s1, sides in r.sections:
        for sign, lanes in sides.items():
            for _, typ, w in lanes:
                if typ == "sidewalk":
                    out[sign] = round(_eval_records(w, (s1 - s0) / 2), 2)
    return out


def test_side_tags():
    assert P._side_tags({"sidewalk": "both"}) == {"left": True, "right": True, "separate": set()}
    assert P._side_tags({"sidewalk": "right"})["left"] is False
    assert P._side_tags({"sidewalk:left": "yes"})["left"] is True
    assert P._side_tags({"sidewalk": "separate"})["separate"] == {"left", "right"}
    assert P._side_tags({"sidewalk": "no"}) == {"left": False, "right": False, "separate": set()}


def test_tagged_street_gets_pavements_both_sides():
    text = _xodr(_road("1", 0, 0, 0.0, 100))
    plan, rings = P.plan(text, [(0, 0, 100, 0, BOTH)], [])
    new, n = P.apply(text, plan)
    assert n == 2
    assert _widths(new) == {1: P.DEFAULT_M, -1: P.DEFAULT_M}
    assert len(rings) == 2 and all(abs(Polygon(r).area - 2.0 * 100) < 30 for r, _ in rings)


def test_osm_side_follows_the_way_direction():
    text = _xodr(_road("1", 0, 0, 0.0, 100))
    right_only = {"left": False, "right": True, "separate": set()}
    # the OSM way drawn against the road: its right is the road's left
    plan, _ = P.plan(text, [(100, 0, 0, 0, right_only)], [])
    assert _widths(P.apply(text, plan)[0]) == {1: P.DEFAULT_M}


def test_untagged_street_gets_none():
    text = _xodr(_road("1", 0, 0, 0.0, 100))
    plan, _ = P.plan(text, [(0, 0, 100, 0, NONE)], [])
    assert plan == {} and P.apply(text, plan) == (text, 0)


def test_separate_footway_sets_the_width():
    text = _xodr(_road("1", 0, 0, 0.0, 100))     # kerbs at y = +-3.2
    foot = [(0, -3.2 - 2.5, 100, -3.2 - 2.5)]   # a footway 2.5 m out from the right kerb
    plan, _ = P.plan(text, [(0, 0, 100, 0, NONE)], foot)
    assert _widths(P.apply(text, plan)[0]) == {-1: 3.5}


def test_voetpad_sets_the_width():
    text = _xodr(_road("1", 0, 0, 0.0, 100))
    vp = [box(-5, 3.4, 105, 3.2 + 2.8)]          # starts 0.2 m from the left kerb, 2.8 m wide
    stats = {}
    plan, _ = P.plan(text, [(0, 0, 100, 0, BOTH)], [], vp, stats=stats)
    w = _widths(P.apply(text, plan)[0])
    assert abs(w[1] - 2.8) < 0.05 and w[-1] == P.DEFAULT_M
    assert set(stats) == {"bgt_voetpad", "osm_sidewalk_tag"} and 250 < stats["bgt_voetpad"] < 300


def test_pavement_stops_before_a_building_and_leaves_out_a_strip():
    text = _xodr(_road("1", 0, 0, 0.0, 100))
    near = [box(-5, 3.2 + 1.6, 105, 20)]         # a wall 1.6 m from the left kerb: 1.45 m of pavement
    far = [box(-5, -20, 105, -3.2 - 0.9)]        # 0.9 m on the right: too narrow, none
    plan, _ = P.plan(text, [(0, 0, 100, 0, BOTH)], [], walls=near + far)
    assert _widths(P.apply(text, plan)[0]) == {1: round(1.6 - P.GAP_M, 2)}


def test_pavement_stops_before_another_road():
    # a footway road of its own 1.5 m out (since round 3 a cycle path there means no pavement at all: below)
    foot = _road("2", 0, 3.2 + 1.5 + 2.0, 0.0, 100, right=("sidewalk",), left=(), width=2.0)
    text = _xodr(_road("1", 0, 0, 0.0, 100), foot)
    plan, _ = P.plan(text, [(0, 0, 100, 0, BOTH)], [])
    w = _widths(P.apply(text, plan)[0])
    assert w[1] == round(1.5 - P.GAP_M, 2) and w[-1] == P.DEFAULT_M


def test_road_with_sidewalk_lanes_left_alone():
    text = _xodr(_road("1", 0, 0, 0.0, 100, right=("driving", "sidewalk")))
    plan, _ = P.plan(text, [(0, 0, 100, 0, BOTH)], [])
    assert set(plan["1"]) == {(0, 1)}


def test_short_runs_dropped_and_holes_closed():
    rows = [(s, 0.0, 3.0) for s in range(0, 9, 3)] + [(9, 2.0, 3.0)] + [(s, 0.0, 3.0) for s in range(12, 30, 3)]
    assert all(w == 0 for _, w in P._clean(rows))                       # one sample: dropped
    rows = [(0, 2.0, 3), (3, 2.0, 3), (6, 0.0, 3), (9, 2.0, 3), (12, 2.0, 3)]
    assert [w for _, w in P._clean(rows)] == [2.0] * 5                  # one-sample hole closed


def test_lift_moves_props_onto_the_pavement(tmp_path):
    P._SLABS[str(tmp_path)] = [(box(0, 0, 10, 2), 0.15)]
    lift = P.lift_for(tmp_path)
    items = [[0, 5, 1, 0.0, 0, 1.0, "lamp"], [0, 5, 5, 0.0, 0, 1.0, "lamp"], [0, 5, 1, 0.0, 0, 1.0, "building"],
             [0, 5, 1, 3.0, 0, 1.0, "sign"]]
    assert lift(items) == 1
    assert [it[3] for it in items] == [0.15, 0.0, 0.0, 3.0]
    P._SLABS.pop(str(tmp_path))
    assert P.lift_for(tmp_path) is None


def test_lift_reaches_things_deep_under_the_pavement_but_not_a_lower_street(tmp_path):
    """Eindhoven's Vestdijk 2026-12-24: racks stored 0.62 m under the pavement stayed there, sunk to the saddles."""
    P._SLABS[str(tmp_path)] = [(box(0, 0, 10, 2), 4.38)]
    items = [[0, 5, 1, 3.76, 0, 1.0, "furniture"], [0, 6, 1, 2.9, 0, 1.0, "tree"], [0, 5, 1, 1.5, 0, 1.0, "lamp"]]
    assert P.lift_for(tmp_path)(items) == 2
    assert [it[3] for it in items] == [4.38, 4.38, 1.5]
    P._SLABS.pop(str(tmp_path))


def test_pavements_for_skips_maps_without_osm(tmp_path):
    text = _xodr(_road("1", 0, 0, 0.0, 100))
    assert P.pavements_for(tmp_path, text, {}, log=lambda m: None) == (text, 0)
    (tmp_path / "map.osm").write_text("<osm/>")
    (tmp_path / "geo.net.xml").write_text("<net/>")
    assert P.pavements_for(tmp_path, text, {"scenery": {"pavements": False}}, log=lambda m: None) == (text, 0)
    assert P.pavements_for(tmp_path, text, {}, log=lambda m: None, server_major=0) == (text, 0)   # CARLA 0.9.16
    assert P.pavements_for(tmp_path, text, {"sidewalks": True}, log=lambda m: None) == (text, 0)


def _width_at(text, rid, sign, s):
    """The sidewalk lane's width on that side of the road at s (0 where it has none)."""
    r = next(r for r in parse(text)[0] if r.id == rid)
    for s0, s1, sides in r.sections:
        if s0 - 1e-6 <= s <= s1 + 1e-6:
            return round(sum(_eval_records(w, s - s0) for _, typ, w in sides.get(sign, ()) if typ == "sidewalk"), 2)
    return 0.0


def _zebra(x, y, ux=1.0, uy=0.0, width=4.0):
    return {"x": x, "y": y, "dir": (ux, uy), "dirs": [(ux, uy)], "width": width, "paint": "zebra", "id": "7"}


def test_crossing_lands_on_pavement_at_both_ends():
    # an untagged street with a mapped zebra: a pavement at each end of it, not all along the street
    text = _xodr(_road("1", 0, 0, 0.0, 100))
    stats = {}
    plan, _ = P.plan(text, [(0, 0, 100, 0, NONE)], [], stats=stats, crossings=[_zebra(50.0, 0.0)])
    new, n = P.apply(text, plan)
    assert n == 2 and set(stats) == {"crossing_landing"}
    assert _width_at(new, "1", 1, 50) >= P.MIN_M and _width_at(new, "1", -1, 50) >= P.MIN_M
    assert _width_at(new, "1", 1, 20) == 0 and _width_at(new, "1", -1, 80) == 0


def test_crossing_over_a_cycle_path_lands_beyond_it():
    # the Dutch street: pavement | cycle path | verge | carriageway. The zebra's far end is the cycle path's outer
    # side; the verge between cycle path and carriageway gets a landing too, so it never ends on grass
    cycle = _road("2", 0, 3.2 + 2.0 + 2.0, 0.0, 100, right=("biking",), left=(), width=2.0)  # y 5.2 .. 7.2
    text = _xodr(_road("1", 0, 0, 0.0, 100), cycle)
    plan, _ = P.plan(text, [(0, 0, 100, 0, NONE)], [], crossings=[_zebra(50.0, 0.0)])
    new, _ = P.apply(text, plan)
    assert _width_at(new, "2", 1, 50) >= P.MIN_M              # beyond the cycle path
    assert _width_at(new, "2", -1, 50) == 0                   # never on the carriageway side of it
    assert 0 < _width_at(new, "1", 1, 50) <= 2.0 - P.GAP_M + 0.01   # the verge, up to the cycle path
    assert _width_at(new, "2", 1, 20) == 0


def test_landing_joins_the_pavement_beyond_the_verge():
    # an untagged street with a zebra; 5.6 m beyond its left kerb lies the pavement of another street (tagged): the
    # landing crosses the verge and joins it (0.3 m over), not a slab floating in the grass
    other = _road("2", 0, 14.0, 0.0, 100, left=())                         # carriageway y 10.8 .. 14
    text = _xodr(_road("1", 0, 0, 0.0, 100), other)
    right_only = {"left": False, "right": True, "separate": set()}
    plan, _ = P.plan(text, [(0, 0, 100, 0, NONE), (0, 12.4, 100, 12.4, right_only)], [],
                     crossings=[_zebra(50.0, 0.0)])
    new, _ = P.apply(text, plan)
    assert _width_at(new, "2", -1, 50) == P.DEFAULT_M                      # y 8.8 .. 10.8
    assert abs(_width_at(new, "1", 1, 50) - (8.8 - 3.2 + 0.3)) < 0.05
    assert _width_at(new, "1", -1, 50) == P.REFUGE_M                       # nothing to join: a small refuge


def _linked(road, pred=None, succ=None):
    link = "".join(f'<{k} elementType="junction" elementId="{v}"/>' for k, v in (("predecessor", pred),
                                                                              ("successor", succ)) if v)
    return road.replace("<planView>", f"<link>{link}</link><planView>", 1)


def test_junction_corner_joins_the_two_kerbs():
    # a one-way street east into junction 5, a one-way street south out of it: their right kerbs' pavements are
    # joined round the corner by a pavement road of its own (CARLA draws none in a junction)
    import math
    a = _linked(_road("1", -100, 0, 0.0, 100, left=()), succ="5")                       # kerb y -3.2, ends x 0
    b = _linked(_road("2", 6.4, -6.4, -math.pi / 2, 100, left=()), pred="5")            # kerb x 3.2, from y -6.4
    right_only = {"left": False, "right": True, "separate": set()}
    osm = [(-100, -1.6, 0, -1.6, right_only), (4.8, -6.4, 4.8, -106.4, right_only)]
    stats = {}
    plan, rings = P.plan(_xodr(a, b), osm, [], stats=stats)
    (pc,) = plan[P.PIECES]
    assert pc["side"] == -1 and pc["w0"] == pc["w1"] == P.DEFAULT_M and "junction_corner" in stats
    assert math.dist(pc["pa"], (0, -3.2)) < 0.05 and math.dist(pc["pb"], (3.2, -6.4)) < 0.05
    new, n = P.apply(_xodr(a, b), plan)
    assert n == 3 and new.count('name="pavement corner"') == 1
    r = next(r for r in parse(new)[0] if r.id not in ("1", "2"))
    x, y, _ = r.ref(r.length)
    assert abs(x - 3.2) < 0.05 and abs(y + 6.4) < 0.05                    # the paramPoly3 ends on the other kerb
    assert _width_at(new, r.id, -1, r.length / 2) == P.DEFAULT_M
    # a cycle path round the same corner: no pavement over it
    cyc = _road("3", -1.0, -4.0, -math.pi / 4, 8.0, left=(), right=("biking",), width=2.0)
    plan, rings = P.plan(_xodr(a, b, cyc), osm, [])
    assert not [pc for pc in plan.get(P.PIECES) or [] if pc.get("kind") != "strip"]     # (strips: the arms' own, cut)
    from coupledcarla.odroutline import lane_outlines
    way = Polygon(lane_outlines(next(r for r in parse(_xodr(cyc))[0]), {"biking"})[0])
    assert max(Polygon(r).intersection(way).area for r, _ in rings) < 0.02


def test_no_pavement_squeezed_between_a_road_and_a_cycle_path():
    # Kennedyplein (eindhoven_centre, round 3): OSM tags the street sidewalk=both, but 1.6 m beyond its left kerb runs
    # a cycle path: the strip between them is a separator, and crowd walkers stood trapped on it. The right side,
    # with nothing beyond, keeps its pavement
    cyc = _road("2", 0, 6.8, 0.0, 100, left=(), right=("biking",), width=2.0)      # the cycle lane on y 4.8 .. 6.8
    text = _xodr(_road("1", 0, 0, 0.0, 100), cyc)
    plan, _ = P.plan(text, [(0, 0, 100, 0, BOTH)], [])
    new, _ = P.apply(text, plan)
    assert _widths(new) == {-1: P.DEFAULT_M}
    assert "2" not in plan                       # nor does the cycle path get one of its own


def test_the_bgt_overrules_osm_where_it_has_no_pavement():
    # OSM sidewalk=both, but the BGT has a parking bay along the left kerb and a verge along the right one: no
    # pavement from OSM on either (the real one lies beyond); where the BGT has a voetpad at the kerb it is laid
    text = _xodr(_road("1", 0, 0, 0.0, 100))
    bay, verge = box(0, 3.2, 100, 5.7), box(0, -6.2, 50, -3.2)
    plan, _ = P.plan(text, [(0, 0, 100, 0, BOTH)], [], voetpad=[box(50, -5.2, 100, -3.2)], not_walked=[bay, verge])
    new, _ = P.apply(text, plan)
    assert 1 not in _widths(new)
    assert _width_at(new, "1", -1, 25) == 0.0 and _width_at(new, "1", -1, 80) == P.DEFAULT_M


def _strips(text):
    """[(road, sidewalk outline polygon)] of the moved pavements' roads of their own ("pavement strip")."""
    import re
    from coupledcarla.odroutline import lane_outlines
    ids = set(re.findall(r'<road name="pavement strip"[^>]*\bid="([^"]+)"', text))
    roads = [r for r in parse(text)[0] if r.id in ids]
    return [(r, Polygon(ring).buffer(0)) for r in roads for ring in lane_outlines(r, {"sidewalk"}, step=1.0)]


def test_a_pavement_on_a_parking_bay_moves_to_the_voetpad_beyond():
    # OSM sidewalk=right, the BGT has a 2.5 m parking bay at the kerb and the voetpad beyond it: the pavement is laid
    # on the voetpad, at its width, as a road of its own; the bay stays ground
    text = _xodr(_road("1", 0, 0, 0.0, 100, left=()))
    bay, vp = box(0, -5.7, 100, -3.2), box(0, -8.7, 100, -5.7)
    trace = []
    plan, rings = P.plan(text, [(0, 0, 100, 0, {"left": False, "right": True, "separate": set()})], [],
                         voetpad=[vp], not_walked=[bay], trace=trace)
    new, _ = P.apply(text, plan)
    assert -1 not in _widths(new)
    (road, g), = _strips(new)
    assert g.area > 0.9 * 100 * 3.0 and g.intersection(vp).area > 0.97 * g.area
    assert not g.intersects(box(0, -5.6, 100, -3.2))
    assert {e["outcome"] for e in trace} == {"moved"} and all(e["src"] == "moved_bgt" for e in trace)


def test_a_moved_pavement_is_joined_to_the_kerb_pavement_and_the_junction():
    # the bay runs from x 30 to 70; before and after it the voetpad reaches the kerb: the moved pavement is joined to
    # the kerb's pavement by a kerb extension at each end of the bay, so walkers can walk on
    text = _xodr(_road("1", 0, 0, 0.0, 100, left=()))
    vp = box(0, -8.7, 100, -3.2).difference(box(30, -5.7, 70, -3.2))
    plan, _ = P.plan(text, [(0, 0, 100, 0, {"left": False, "right": True, "separate": set()})], [],
                     voetpad=[vp], not_walked=[box(30, -5.7, 70, -3.2)])
    new, _ = P.apply(text, plan)
    (road, g), = _strips(new)
    assert _width_at(new, "1", -1, 50) == 0.0 and _width_at(new, "1", -1, 10) == P.MAX_M
    joins = [s for s in range(25, 76) if _width_at(new, "1", -1, s) > 5.0]
    assert joins and min(joins) < 32 and max(joins) > 68         # an extension at each end of the bay
    from coupledcarla.odroutline import lane_outlines
    kerb = Polygon(lane_outlines(next(r for r in parse(new)[0] if r.id == "1"), {"sidewalk"}, step=0.5)[0]).buffer(0)
    assert kerb.buffer(0.05).intersects(g)


def test_a_moved_pavement_follows_the_footway_line_where_the_bgt_has_no_walkway():
    # the BGT has a verge at the kerb and no walkway mapped beyond it; OSM's footway runs 6 m out (width=1.8): the
    # pavement is laid on it, at that width
    text = _xodr(_road("1", 0, 0, 0.0, 100, left=()))
    plan, _ = P.plan(text, [(0, 0, 100, 0, {"left": False, "right": True, "separate": set()})],
                     [(0, -9.2, 100, -9.2, 1.8)], not_walked=[box(0, -7.0, 100, -3.2)])
    new, _ = P.apply(text, plan)
    assert -1 not in _widths(new)
    (road, g), = _strips(new)
    assert g.bounds[1] == pytest.approx(-10.1, abs=0.15) and g.bounds[3] == pytest.approx(-8.3, abs=0.15)


def test_a_pavement_with_nothing_walkable_beyond_is_dropped():
    # a verge 8.8 m deep and the nearest voetpad 35 m out: nothing walkable in reach, no pavement anywhere
    text = _xodr(_road("1", 0, 0, 0.0, 100, left=()))
    trace = []
    plan, _ = P.plan(text, [(0, 0, 100, 0, {"left": False, "right": True, "separate": set()})], [],
                     voetpad=[box(0, -40, 100, -38)], not_walked=[box(0, -12, 100, -3.2)], trace=trace)
    new, _ = P.apply(text, plan)
    assert -1 not in _widths(new) and not _strips(new)
    assert trace and {e["outcome"] for e in trace} == {"dropped"}


def _slab(rings):
    from shapely.ops import unary_union
    return unary_union([Polygon(r).buffer(0) for r, _ in rings])


def test_a_cycle_path_through_a_pavement_parts_it():
    # a BGT cycle path 3 m wide crosses the pavement at x 40 .. 43: the pavement ends at it and goes on beyond it, in the
    # text CARLA gets too (pieces of their own: a lane's width is drawn every 2 m only)
    text = _xodr(_road("1", 0, 0, 0.0, 100, left=()))
    osm = [(0, 0, 100, 0, {"left": False, "right": True, "separate": set()})]
    path = box(40, -30, 43, 0)
    cuts = {}
    plan, rings = P.plan(text, osm, [], cycle_paths=[path], cuts=cuts)
    new, n = P.apply(text, plan)
    assert _slab(P.plan(text, osm, [])[1]).intersection(path).area == pytest.approx(6.0, abs=0.1)      # before
    got = sorted((g for _, g in _strips(new)), key=lambda g: g.bounds[0])
    assert n == 2 and len(got) == 2 and -1 not in _widths(new)
    inner = path.buffer(-P.TUCK_M)          # (the kerb may stand a hand's width over the outline)
    assert max(g.intersection(inner).area for g in got) < 0.01 and _slab(rings).intersection(inner).area < 0.01
    assert got[0].bounds[2] == pytest.approx(40, abs=0.3) and got[1].bounds[0] == pytest.approx(43, abs=0.3)
    assert cuts["m2"] == pytest.approx(6.0, abs=1.5)


def test_a_cycle_path_along_a_pavement_leaves_what_is_beside_it():
    # the BGT's path covers the outer 0.8 m of a 2 m pavement: 1.2 m stay; with a path over its inner half the pavement
    # moves out behind the path; with a path over nearly all of it nothing is laid
    text = _xodr(_road("1", 0, 0, 0.0, 100, left=()))           # kerb y -3.2, pavement to -5.2
    osm = [(0, 0, 100, 0, {"left": False, "right": True, "separate": set()})]
    for path, want in ((box(-1, -8, 101, -4.4), (-4.52, -3.2)), (box(-1, -4.2, 101, -3.0), (-5.2, -4.08))):
        new, _ = P.apply(text, P.plan(text, osm, [], cycle_paths=[path])[0])
        (_, g), = _strips(new)
        assert (g.bounds[1], g.bounds[3]) == (pytest.approx(want[0], abs=0.03), pytest.approx(want[1], abs=0.03))
        assert g.length > 195
    plan, rings = P.plan(text, osm, [], cycle_paths=[box(-1, -5.0, 101, -3.0)])
    assert not plan and not rings


def test_a_slanting_cycle_path_is_kept_clear_between_carlas_sections():
    text = _xodr(_road("1", 0, 0, 0.0, 100, left=()))
    osm = [(0, 0, 100, 0, {"left": False, "right": True, "separate": set()})]
    path = Polygon([(30, -3.0), (33, -3.0), (45, -8.0), (42, -8.0)])
    new, _ = P.apply(text, P.plan(text, osm, [], cycle_paths=[path])[0])
    got = [g for _, g in _strips(new)]
    assert got and max(g.intersection(path.buffer(-P.TUCK_M)).area for g in got) < 0.02
    assert sum(g.area for g in got) > 185            # 200 m2 less the path's 6 and what a 2 m section costs beside it


def test_a_junction_corner_and_a_landing_give_way_to_a_cycle_path():
    import math
    a = _linked(_road("1", -100, 0, 0.0, 100, left=()), succ="5")
    b = _linked(_road("2", 6.4, -6.4, -math.pi / 2, 100, left=()), pred="5")
    right_only = {"left": False, "right": True, "separate": set()}
    osm = [(-100, -1.6, 0, -1.6, right_only), (4.8, -6.4, 4.8, -106.4, right_only)]
    path = box(-0.2, -9, 1.0, -2)
    _, rings = P.plan(_xodr(a, b), osm, [], cycle_paths=[path])
    assert _slab(rings).intersection(path.buffer(-P.TUCK_M)).area < 0.02
    text = _xodr(_road("1", 0, 0, 0.0, 100))
    plan, rings = P.plan(text, [(0, 0, 100, 0, NONE)], [], crossings=[_zebra(50.0, 0.0)],
                         cycle_paths=[box(-1, -9, 101, -4.0)])
    assert _slab(rings).intersection(box(-1, -9, 101, -4.0).buffer(-P.TUCK_M)).area < 0.02
    assert _slab(rings).area > 4                                    # the other end, and 0.8 m on this side


def test_a_streets_own_bike_lane_does_not_cut_its_pavement():
    text = _xodr(_road("1", 0, 0, 0.0, 100, right=("driving", "biking"), left=(), width=2.0))
    plan, _ = P.plan(text, [(0, 0, 100, 0, {"left": False, "right": True, "separate": set()})], [])
    new, _ = P.apply(text, plan)
    assert _widths(new)[-1] == P.DEFAULT_M and P.PIECES not in plan


def test_the_kerb_never_stands_over_the_maps_own_bike_lane():
    # the same path in the BGT (outline 0.3 m wider) and as the map's own lane, beside a street whose pavement would run
    # over it: a hand's width over the outline at most, nothing over the lane riders use
    lane = _road("2", 0, -4.4, 0.0, 100, left=(), right=("biking",), width=2.0)     # y -4.4 .. -6.4
    text = _xodr(_road("1", 0, 0, 0.0, 100, left=()), lane)
    kerb = {"1": {(0, -1): [(0.0, 2.5), (50.0, 2.5), (100.0, 2.5)]}}
    from coupledcarla.odroutline import parse as _parse
    roads = _parse(text)[0]

    def at(r, s, s0, lanes, sign):
        return s, 0.0, 0.0, s, -3.2, 0.0, -1.0
    P.cut_paths(kerb, roads, at, [box(0, -6.7, 100, -4.1)])
    (pc,) = kerb[P.PIECES]
    g = Polygon(pc["ring"])
    assert g.bounds[1] == pytest.approx(-4.25, abs=0.04) and g.intersection(box(0, -6.4, 100, -4.4)).area == 0


def _row(y0, y1, x0=0, x1=100, step=20):
    """A closed row of houses along the street between y0 and y1."""
    return [box(x, y0, x + step, y1) for x in range(x0, x1, step)]


def _fronts(*buildings, **kw):
    return {"buildings": list(buildings), "greens": [], "bare": [], "shared": [], **kw}


def test_a_dense_street_is_paved_to_the_buildings_front():
    text = _xodr(_road("1", 0, 0, 0.0, 100))        # kerbs at y = +-3.2; the fronts 6 m from them
    town = _row(9.2, 40) + _row(-40, -9.2)
    assert P.built_up(town)(50, 0) > P.BUILT_UP
    plan, _ = P.plan(text, [(0, 0, 100, 0, NONE)], [], walls=town, fronts=_fronts(*town))
    assert _widths(P.apply(text, plan)[0]) == {1: 5.85, -1: 5.85}       # less GAP_M; wider than MAX_M is right here
    stats = {}
    P.plan(text, [(0, 0, 100, 0, BOTH)], [], walls=town, fronts=_fronts(*town), stats=stats)
    assert set(stats) == {"building_front"}         # OSM's sidewalk=both says that there is one, not how wide
    # the same houses without the rule: OSM's evidence alone
    plan, _ = P.plan(text, [(0, 0, 100, 0, BOTH)], [], walls=town)
    assert _widths(P.apply(text, plan)[0]) == {1: P.DEFAULT_M, -1: P.DEFAULT_M}


def test_front_gardens_parks_and_bare_streets_stay_green():
    text = _xodr(_road("1", 0, 0, 0.0, 100))
    villas = [box(x, s * 13 - 4, x + 8, s * 13 + 4) for x in range(0, 100, 25) for s in (-1, 1)]
    assert P.plan(text, [(0, 0, 100, 0, NONE)], [], walls=villas, fronts=_fronts(*villas))[0] == {}
    town = _row(9.2, 40) + _row(-40, -9.2)
    lawn = box(0, 4.5, 100, 8)      # OSM maps grass between the left kerb and the houses
    plan, _ = P.plan(text, [(0, 0, 100, 0, NONE)], [], walls=town, fronts=_fronts(*town, greens=[lawn]))
    assert _widths(P.apply(text, plan)[0]) == {-1: 5.85}
    plan, _ = P.plan(text, [(0, 0, 100, 0, NONE)], [], walls=town, fronts=_fronts(*town, bare=[(0, 0, 100, 0)]))
    assert plan == {}               # a viaduct, a tunnel, sidewalk=no
    # a dense row of homes with front gardens 6 m deep; and one whose doors open onto the pavement
    plan, _ = P.plan(text, [(0, 0, 100, 0, NONE)], [], walls=town, fronts=_fronts(*town, garden=lambda x, y: y > 0))
    assert _widths(P.apply(text, plan)[0]) == {1: P.DENSE_M, -1: 5.85}
    near = _row(7.7, 40) + _row(-40, -7.7)
    plan, _ = P.plan(text, [(0, 0, 100, 0, NONE)], [], walls=near, fronts=_fronts(*near, garden=lambda x, y: True))
    assert _widths(P.apply(text, plan)[0]) == {1: 4.35, -1: 4.35}


def test_an_open_place_in_a_dense_area_gets_a_pavement_and_an_alley_does_not():
    text = _xodr(_road("1", 0, 0, 0.0, 100))
    town = _row(9.2, 60) + _row(-80, -30)           # a square on the right: the fronts are 27 m off
    for shared, want in (([], {1: 5.85, -1: P.DENSE_M}), ([(0, 0, 100, 0)], {1: 5.85})):
        plan, _ = P.plan(text, [(0, 0, 100, 0, NONE)], [], walls=town, fronts=_fronts(*town, shared=shared))
        assert _widths(P.apply(text, plan)[0]) == want


def test_a_streets_own_cycle_lane_road_gets_the_front_pavement():
    # the street's cycle track is a road of its own along its left kerb (netconvert)
    text = _xodr(_road("1", 0, 0, 0.0, 100, left=()), _road("2", 100, 0.2, 3.14159265, 100, right=("biking",), left=(),
                                                            width=1.5))
    town = _row(9.2, 40) + _row(-40, -9.2)
    plan, _ = P.plan(text, [(0, 0, 100, 0, NONE)], [], walls=town, fronts=_fronts(*town))
    assert set(plan) == {"1", "2"}
    assert _widths(P.apply(text, plan)[0], "2")[-1] == pytest.approx(9.2 - 1.7 - P.GAP_M, abs=0.02)


def test_close_fronts():
    assert P._close_fronts([6.0, 0.0, 0.0, 5.0]) == [6.0, 5.0, 5.0, 5.0]        # an alley between two houses
    assert P._close_fronts([6.0, None, 5.0]) == [6.0, 0.0, 5.0]                 # a side road: stays open
    assert P._close_fronts([6.0] + [0.0] * 6 + [5.0]) == [6.0] + [0.0] * 6 + [5.0]     # a square
    assert P._close_fronts([0.0, 6.0]) == [0.0, 6.0]


def test_front_evidence(tmp_path):
    def way(i, nds, **tags):
        return f'<way id="{i}">' + "".join(f'<nd ref="{n}"/>' for n in nds) + "".join(
            f'<tag k="{k}" v="{v}"/>' for k, v in tags.items()) + "</way>"
    nodes = {1: (0, 0), 2: (0, 1), 3: (1, 1), 4: (1, 0)}
    (tmp_path / "map.osm").write_text("<osm>" + "".join(f'<node id="{i}" lat="{a}" lon="{b}"/>' for i, (a, b) in nodes.items())
                                      + way(1, [1, 2, 3, 4, 1], leisure="park") + way(2, [1, 2], highway="trunk")
                                      + way(3, [2, 3], highway="primary", bridge="viaduct")
                                      + way(4, [3, 4], highway="residential", sidewalk="no")
                                      + way(5, [4, 1], highway="service") + way(6, [1, 3], highway="primary") + "</osm>")
    greens, bare, shared = P.front_evidence(tmp_path, lambda lat, lon: (lon, lat))
    assert [round(g.area, 3) for g in greens] == [1.0] and len(bare) == 3 and shared == [(0, 1, 0, 0)]
    # the scenery's own OSM download has the parks, multipolygons too
    import json
    ring = [{"lat": a, "lon": b} for a, b in ((0, 0), (0, 3), (3, 3), (0, 0))]
    (tmp_path / "real").mkdir()
    (tmp_path / "real" / "osm_scenery.json").write_text(json.dumps({"elements": [
        {"type": "relation", "tags": {"leisure": "park"}, "members": [{"role": "outer", "geometry": ring},
                                                                     {"role": "inner", "geometry": ring}]},
        {"type": "way", "tags": {"building": "yes"}, "geometry": ring}, {"type": "node", "lat": 0, "lon": 0}]}))
    assert [g.area for g in P.front_evidence(tmp_path, lambda lat, lon: (lon, lat))[0]] == [4.5]


def test_a_wide_corner_keeps_its_whole_ground():
    """Two 6 m pavements round a tight corner: the strip folds over itself, and its ground is still all of the corner."""
    text = _xodr(_road("1", -50, 0, 0.0, 42), _road("2", 0, -8, -1.5707963, 42))
    for rid, end in (("1", "successor"), ("2", "predecessor")):
        text = text.replace(f'id="{rid}" junction="-1">', f'id="{rid}" junction="-1"><link><{end} elementType="junction" '
                                                          'elementId="9"/></link>')
    town = [box(-50, -40, -9.2, -9.2)] + [box(9.2, -50, 40, 40), box(-50, 9.2, 0, 40)]
    plan, rings = P.plan(text, [(-50, 0, -8, 0, NONE), (0, -8, 0, -50, NONE)], [], walls=town, fronts=_fronts(*town))
    pc, = plan[P.PIECES]
    assert max(pc["w0"], pc["w1"]) > 2.0
    g = Polygon(pc["ring"])
    assert g.is_valid and pc["area"] == pytest.approx(g.area) and pc["area"] > 0.6 * g.convex_hull.area


def test_a_zebra_clears_the_other_roads_under_it():
    """A street of two roads side by side, the second 4 cm higher: CARLA lays the zebra at its own road's height."""
    from coupledcarla import roadmarks as R
    def up(z, *a, **k):
        return _road(*a, **k).replace("</planView>", f'</planView><elevationProfile><elevation s="0" a="{z}" b="0" c="0" '
                                                     'd="0"/></elevationProfile>')
    for z, want in ((0.0, None), (0.04, 0.045), (3.0, None)):       # 3 m: a bridge, another level
        roads, _ = parse(_xodr(_road("1", 0, 0, 0.0, 100, left=()), up(z, "2", 0, 0, 0.0, 100, right=())))
        got = R.zebra_lifts(roads, {"1": [(50.0, 0.0, 4.0, 3.2, "n", 100.0)]})
        if want is None:
            assert got == {}
        else:
            right, left = got[("1", 0)]
            assert right + (left - right) * 0.55 >= z and max(right, left) <= 2 * z + 0.01
    hill = parse(_xodr(up(0.0, "1", 0, 0, 0.0, 100).replace('b="0"', 'b="0.02"', 1)))[0]        # a street climbing 2 %
    assert R.zebra_lifts(hill, {"1": [(50.0, 0.0, 4.0, 3.2, "n", 100.0)]}) == {}
    assert R._own_slope(hill[0], 50.0, 2.0) == pytest.approx(0.04) == -R._own_slope(hill[0], 50.0, -2.0)
    assert R._least_line([(1.0, 0.04)]) == pytest.approx((0.0, 0.04))
    assert R._least_line([(0.0, 0.02), (1.0, 0.04)]) == pytest.approx((0.02, 0.04))
