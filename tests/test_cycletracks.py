"""OSM cycle tracks as bike-only edges of SUMO's net (coupledcarla/cycletracks.py): the pure parts (no SUMO)."""
import math

import pytest

from coupledcarla import cycletracks as C


def xy(lat, lon):            # the tests use metres directly
    return lon, lat


def test_cycleways_and_road_side_tracks():
    ways = [{"id": 1, "tags": {"highway": "cycleway"}, "geom": [[0, 0], [0, 100]]},
            {"id": 2, "tags": {"highway": "cycleway", "oneway": "yes"}, "geom": [[10, 0], [10, 100]]},
            {"id": 3, "tags": {"highway": "path", "bicycle": "designated"}, "geom": [[20, 0], [20, 100]]},
            {"id": 4, "tags": {"highway": "footway"}, "geom": [[30, 0], [30, 100]]},
            {"id": 5, "tags": {"highway": "secondary", "cycleway:both": "track", "lanes": "2"},
             "geom": [[50, 0], [50, 100]]}]
    lines = C.lines_of(ways, xy)
    assert len(lines) == 5                                     # the plain footway is not one
    (p1, two1), (p2, two2), (p3, two3) = lines[:3]
    assert two1 and not two2 and two3
    right, left = lines[3], lines[4]
    d = 3.2 * 2 / 2 + 2.5
    assert not right[1] and not left[1]
    # the road runs along +x (lon 0 -> 100 at lat 50): right of it is -y, left is +y
    assert right[0][0][1] == pytest.approx(50 - d) and left[0][-1][1] == pytest.approx(50 + d)
    assert right[0][0][0] < right[0][-1][0] and left[0][0][0] > left[0][-1][0]   # right with, left against


def test_offset_line_keeps_its_distance():
    pts = [(0.0, 0.0), (100.0, 0.0), (100.0, 100.0)]
    o = C.offset_line(pts, 3.0)
    assert o[0] == pytest.approx((0.0, -3.0)) and o[-1] == pytest.approx((103.0, 100.0))


def test_graph_splits_where_tracks_meet():
    lines = [([(0.0, 0.0), (50.0, 0.0), (100.0, 0.0)], True), ([(50.0, 0.0), (50.0, 80.0)], False)]
    nodes, edges = C.graph(lines)
    assert len(nodes) == 4                                    # the two ends, the meeting point, the branch's end
    assert len(edges) == 3
    mid = [n for n, p in nodes.items() if p == (50.0, 0.0)][0]
    assert sum(1 for a, b, _, _ in edges if mid in (a, b)) == 3
    assert [two for _, _, pts, two in edges if len(pts) == 2 and pts[-1] == (50.0, 80.0)] == [False]


def test_plain_joins_ends_to_junctions_and_takes_lane_heights():
    nodes = {"cyc_n0": (0.0, 0.0), "cyc_n1": (100.0, 0.0)}
    edges = [("cyc_n0", "cyc_n1", [(0.0, 0.0), (50.0, 0.0), (100.0, 0.0)], True)]
    junctions = {"J1": (105.0, 3.0, 16.4)}                    # 5.8 m from the track's east end
    lanes = [(0.0, 4.0, 15.9), (50.0, 4.0, 16.1), (100.0, 4.0, 16.3)]
    nod, edg, s = C.plain(nodes, edges, junctions, lanes)
    assert 'id="cyc_n0"' in nod and 'id="cyc_n1"' not in nod  # joined to J1
    assert 'from="cyc_n0" to="J1"' in edg and 'from="J1" to="cyc_n0"' in edg   # both directions
    assert 'allow="bicycle"' in edg and ",16.10" in edg and 'z="15.90"' in nod
    assert s == {"edges": 1, "joined": 1, "junction_ids": {"J1"}, "length_km": 0.1}
    assert 'id="J1"' not in nod                               # a joined junction keeps its shape only when told
    far = {"J9": (200.0, 200.0, 20.0)}                        # 220-280 m away: not joined, its height
    nod2, edg2, s2 = C.plain(nodes, edges, far, [])
    assert s2["joined"] == 0 and 'z="20.00"' in nod2          # no lane near: the nearest junction's height


def test_a_junction_a_track_grows_keeps_its_old_shape():
    """ZurichHB (net80, 2026-12-23): netconvert stretched junction 51.begin 22 m up road 260 to take in a joined
    track's end; such a junction gets its old shape back in the second patch run."""
    before = {"J1": "0,0 10,0 10,10 0,10", "J2": "50,0 60,0 60,10 50,10", "J3": "100,0 100,10"}
    after = {"J1": "0,0 10,0 10,10 0,10 -2,5",                # 2 m past its old shape: netconvert's own
             "J2": "50,0 60,0 60,10 55,31 50,10",              # a sliver 21 m out: kept
             "J3": "100,0 104,0 104,10 100,10"}                # a road end (no area) grown 4 m: kept
    keep = C.grown(before, after)
    assert set(keep) == {"J2", "J3"} and keep["J2"] == before["J2"]
    nodes = {"cyc_n0": (0.0, 0.0), "cyc_n1": (100.0, 0.0)}
    edges = [("cyc_n0", "cyc_n1", [(0.0, 0.0), (100.0, 0.0)], False)]
    junctions = {"J2": (105.0, 3.0, 16.4), "J5": (500.0, 0.0, 1.0)}
    nod, _, s = C.plain(nodes, edges, junctions, [], keep={"J2": before["J2"], "J5": "1,1 2,2 3,1"})
    assert '<node id="J2" x="105.00" y="3.00" z="16.40" shape="50,0 60,0 60,10 50,10"/>' in nod
    assert 'id="J5"' not in nod                               # not joined: left as it is


def test_only_a_junction_that_cut_its_track_to_a_stub_keeps_its_shape(tmp_path):
    """net80: kept for every grown junction, the checks had more jams at them; now only where a track attached to it
    came out shorter than STUB_M."""
    net = tmp_path / "n.net.xml"
    net.write_text('<net>\n'
                   '  <edge id="cyc_1" from="J2" to="cyc_n1"><lane id="cyc_1_0" length="0.20"/></edge>\n'
                   '  <edge id="cyc_2" from="cyc_n2" to="J1"><lane id="cyc_2_0" length="12.0"/></edge>\n'
                   '  <edge id="r9" from="J1" to="J3"><lane id="r9_0" length="0.5"/></edge>\n'
                   '  <junction id="J1" type="priority" shape="0,0 1,0 1,1"/>\n'
                   '</net>\n')
    assert C.stubs(net, {"cyc_1", "cyc_2"}, {"J1", "J2", "J3"}) == {"J2"}     # r9 is a road: not a track
    assert C.stubs(net, {"cyc_1", "cyc_2"}, {"J1"}) == set()


def test_road_width():
    assert C.road_width({"width": "7.5"}) == 7.5
    assert C.road_width({"lanes": "3"}) == pytest.approx(9.6)
    assert C.road_width({"oneway": "yes"}) == pytest.approx(3.2)
    assert C.road_width({}) == pytest.approx(6.4)


def test_a_two_way_track_has_each_direction_on_its_own_side():
    # audit77 2026-12-13: Delft's cyc_46 / -cyc_46 shared one centre line, so oncoming bikes passed 3-9 cm apart
    import re
    nodes = {"cyc_n0": (0.0, 0.0), "cyc_n1": (100.0, 0.0)}
    two = [("cyc_n0", "cyc_n1", [(0.0, 0.0), (50.0, 0.0), (100.0, 0.0)], True)]
    one = [("cyc_n0", "cyc_n1", [(0.0, 0.0), (50.0, 0.0), (100.0, 0.0)], False)]

    def ys(edg, eid):
        shape = re.search(rf'id="{re.escape(eid)}" [^>]*shape="([^"]*)"', edg).group(1)
        return {round(float(p.split(",")[1]), 2) for p in shape.split()}
    _, edg, _ = C.plain(nodes, two, {}, [])
    assert ys(edg, "cyc_0") == {-C.TWO_WAY_SIDE_M}          # eastwards: south of the line (its right)
    assert ys(edg, "-cyc_0") == {C.TWO_WAY_SIDE_M}          # westwards: north
    _, edg1, _ = C.plain(nodes, one, {}, [])
    assert ys(edg1, "cyc_0") == {0.0}                        # one-way: on the line
    _, edgl, _ = C.plain(nodes, two, {}, [], lefthand=True)
    assert ys(edgl, "cyc_0") == {C.TWO_WAY_SIDE_M}           # left-hand traffic: keep left


def test_tunnels_are_left_out_but_building_passages_stay():
    # walls79 2026-12-21: a track's bikes ride at the height of the road beside it, so a cycle tunnel came up on the
    # surface (Eindhoven's Vestdijktunnel under the station)
    ways = [{"id": 1, "tags": {"highway": "cycleway", "tunnel": "yes", "layer": "-1"}, "geom": [[0, 0], [0, 100]]},
            {"id": 2, "tags": {"highway": "cycleway", "tunnel": "building_passage"}, "geom": [[10, 0], [10, 100]]},
            {"id": 3, "tags": {"highway": "cycleway", "covered": "yes"}, "geom": [[20, 0], [20, 100]]},
            {"id": 4, "tags": {"highway": "cycleway", "tunnel": "culvert"}, "geom": [[30, 0], [30, 100]]}]
    assert [C.underground(w["tags"]) for w in ways] == [True, False, False, True]
    assert [round(p[0][1]) for p, _ in C.lines_of(ways, xy)] == [10, 20]      # xy: (lon, lat)


def test_no_track_inside_a_twins_building():
    # walls79 2026-12-21, twin_drones: three bikes 2-4 s inside Eindhoven station's front (OSM's Stationsplein
    # cycleway 1.7-3.3 m inside the twin's footprint, which the twin builds down to the ground)
    pytest.importorskip("shapely")
    from shapely.geometry import box
    house = [box(40.0, -5.0, 60.0, 5.0)]
    one = [([(0.0, 0.0), (100.0, 0.0)], False)]                      # one-way, straight through the house
    got, removed = C.building_cut(one, house)
    assert [(round(p[0][0], 1), round(p[-1][0], 1)) for p, _ in got] == [(0.0, 39.6), (60.4, 100.0)]
    assert removed == pytest.approx(20.8, abs=0.1) and all(not two for _, two in got)
    back = [([(100.0, 0.0), (0.0, 0.0)], False)]                     # pieces keep the way the track runs
    got, _ = C.building_cut(back, house)
    assert [(round(p[0][0], 1), round(p[-1][0], 1)) for p, _ in got] == [(100.0, 60.4), (39.6, 0.0)]
    # along the facade: a two-way track rides TWO_WAY_SIDE_M either side, so it keeps clear by that much more
    graze = [([(0.0, 5.7), (100.0, 5.7)], True)]
    got, removed = C.building_cut(graze, house)
    assert len(got) == 2 and removed > 19.0
    clear = [([(0.0, 6.2), (100.0, 6.2)], True)]
    assert C.building_cut(clear, house) == (clear, 0.0)
    assert C.building_cut(one, []) == (one, 0.0)                    # no twin footprints: as they were
    tiny = [([(0.0, 0.0), (42.0, 0.0)], False)]                      # what is left shorter than MIN_EDGE_M goes
    got, _ = C.building_cut([([(38.0, 0.0), (61.0, 0.0)], False)], house)
    assert got == []
    assert C.building_cut(tiny, house)[0][0][0][-1][0] == pytest.approx(39.6, abs=0.05)


def test_twin_footprints_in_the_nets_coordinates(tmp_path):
    pytest.importorskip("shapely")
    import json
    (tmp_path / "map.net.xml").write_text('<net><location netOffset="100.00,200.00"/></net>')
    (tmp_path / "twin_buildings.json").write_text(json.dumps([{"id": "a", "p": [[0, 0], [10, 0], [10, 10], [0, 10]]}]))
    (fp,) = C.twin_footprints(tmp_path, tmp_path / "map.net.xml")
    assert fp.bounds == pytest.approx((100.0, 190.0, 110.0, 200.0))      # CARLA (x, y) -> net (x + ox, oy - y)
    assert C.twin_footprints(tmp_path / "none", tmp_path / "map.net.xml") == []


def test_no_track_on_top_of_a_lane_of_the_net_but_crossings_stay():
    # walls79 2026-12-21, EhvCentre: OSM cycleways lying on the OpenDRIVE's car or bike lanes (-cyc_6 55 m on car
    # lane -408_1, -cyc_221 77 m against bike lane 469_1): SUMO's bikes rode through that lane's traffic unseen
    pytest.importorskip("shapely")
    from shapely.geometry import LineString
    road = [(LineString([(40.0, 0.5), (80.0, 0.5)]), 3.5)]                  # a car lane along the track's middle
    track = [([(0.0, 0.0), (120.0, 0.0)], False)]
    got, removed = C.lane_cut(track, road)
    assert len(got) == 2 and 38.0 < removed < 42.0
    assert got[0][0][0] == (0.0, 0.0) and got[1][0][-1] == (120.0, 0.0)     # the way the track runs
    beside = [([(0.0, 3.2), (120.0, 3.2)], False)]                           # beside the lane, clear of it
    assert C.lane_cut(beside, road) == (beside, 0.0)
    cross = [([(60.0, -30.0), (60.0, 30.0)], True)]                         # across it: a crossing stays
    assert C.lane_cut(cross, road) == (cross, 0.0)
    short = [(LineString([(40.0, 0.0), (44.0, 0.0)]), 3.5)]                 # on a lane for less than LANE_RUN_M
    assert C.lane_cut(track, short) == (track, 0.0)
