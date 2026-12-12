"""Cyclists on their cycle paths in nets made from OpenDRIVE (coupledcarla/sidepaths.py, rush77 2026-12-12)."""
from coupledcarla import sidepaths as S


def _net(tmp_path, edges, conns):
    rows = ['<net>']
    for eid, a, b, lanes in edges:
        rows.append(f'<edge id="{eid}" from="{a}" to="{b}">')
        for i, allow in enumerate(lanes):
            al = f' allow="{allow}"' if allow else ''
            rows.append(f'<lane id="{eid}_{i}" index="{i}"{al} length="100" shape="0,{i} 100,{i}"/>')
        rows.append('</edge>')
    for f, fl, t, tl in conns:
        rows.append(f'<connection from="{f}" to="{t}" fromLane="{fl}" toLane="{tl}"/>')
    rows.append('</net>')
    p = tmp_path / "map.net.xml"
    p.write_text("\n".join(rows))
    return p


def test_cycle_paths_get_joined_at_junctions_but_not_straight_back(tmp_path):
    # an OpenDRIVE junction connects the car edges only: the cycle path b1 ends at n2, nothing leads into -b1
    net = _net(tmp_path, [("c1", "n1", "n2", [""]), ("c2", "n2", "n3", [""]),
                          ("b1", "n0", "n2", ["bicycle"]), ("-b1", "n2", "n0", ["bicycle"])],
               [("c1", 0, "c2", 0)])
    new = S.junction_connections(net)
    assert ("b1", 0, "c2", 0) in new and ("c1", 0, "-b1", 0) in new
    assert not any(f == "b1" and t == "-b1" for f, _, t, _ in new)        # no U-turn
    assert not any(f == "c1" and t == "c2" for f, _, t, _ in new)         # car to car: left to the junction


def test_a_car_edge_beside_a_cycle_path_closes_only_when_no_route_is_cut(tmp_path):
    bike = "bicycle"
    # a ring n1 -> n2 -> n3 -> n1 (car edges X, Y, R) with the cycle path P beside X
    edges = [("X", "n1", "n2", [""]), ("P", "n1", "n2", [bike]), ("Y", "n2", "n3", [""]), ("R", "n3", "n1", [""])]
    conns = [("X", 0, "Y", 0), ("P", 0, "Y", 0), ("Y", 0, "R", 0), ("R", 0, "X", 0), ("R", 0, "P", 0)]
    lanes, cn, _ = S.read_lanes(_net(tmp_path, edges, conns))
    patch = {"X": [(0, ("disallow", "bicycle"))]}
    done, kept = S.keep_routes(patch, lanes, cn)
    assert done == patch and kept == []
    # without the cycle path, closing X breaks the ring for bikes: X stays open
    lanes, cn, _ = S.read_lanes(_net(tmp_path, [e for e in edges if e[0] != "P"],
                                     [c for c in conns if "P" not in (c[0], c[2])]))
    done, kept = S.keep_routes(patch, lanes, cn)
    assert done == {} and kept == ["X"]


def test_banned_roads_match_the_car_lanes_along_them_only():
    lane = {"id": "e_0", "index": "0", "shape": "0,0 100,0"}
    cross = {"id": "f_0", "index": "0", "shape": "50,-50 50,50"}
    bus = {"id": "e_1", "index": "1", "allow": "bus", "shape": "0,3 100,3"}
    edges = {"e": {"lanes": [lane, bus], "length": 100}, "f": {"lanes": [cross], "length": 100}}
    patch = S.plan_from_lines(edges, [[(-10, 2), (120, 2)]])
    assert patch == {"e": [(0, ("disallow", "bicycle"))]}      # the crossing road and the bus lane untouched


def test_a_bike_lane_that_ends_while_its_car_lanes_go_on_is_led_on(tmp_path):
    # E: a bike lane (0) beside two car lanes; only the car lanes connect on into T (an OpenDRIVE junction)
    net = _net(tmp_path, [("E", "n1", "n2", ["bicycle", "", ""]), ("T", "n2", "n3", ["", ""])],
               [("E", 1, "T", 0), ("E", 2, "T", 1)])
    assert S.junction_connections(net) == [("E", 0, "T", 0)]


def test_a_banned_edge_keeps_its_car_lanes_open_while_its_bike_lane_leads_nowhere(tmp_path):
    # ring n1 -> n2 -> n3 -> n1; X has a bike lane (0) that connects to nothing, bikes go on from its car lane only
    edges = [("X", "n1", "n2", ["bicycle", ""]), ("Y", "n2", "n3", [""]), ("R", "n3", "n1", [""])]
    conns = [("X", 1, "Y", 0), ("Y", 0, "R", 0), ("R", 0, "X", 0), ("R", 0, "X", 1)]
    lanes, cn, _ = S.read_lanes(_net(tmp_path, edges, conns))
    done, kept = S.keep_routes({"X": [(1, ("disallow", "bicycle"))]}, lanes, cn)
    assert done == {} and kept == ["X"]


def test_a_lane_closed_to_all_is_neither_a_car_nor_a_bike_lane():
    assert not S._allows({"disallow": "all"}, "bicycle") and not S._allows({"disallow": "all"}, "passenger")
    assert S._allows({"allow": "all"}, "bicycle") and S._allows({}, "passenger")
    assert S.plan_from_lines({"e": {"lanes": [{"id": "e_0", "index": "0", "disallow": "all", "shape": "0,0 100,0"}],
                                    "length": 100}}, [[(0, 0), (100, 0)]]) == {}
