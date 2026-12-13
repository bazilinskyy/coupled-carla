"""SUMO's cyclists keep to the bike lanes of a net built from OpenDRIVE (coupledcarla/cycletracks.py:
bike_lane_connections, bike_lane_plan, _bike_scc): the pure parts, on hand-written nets (no SUMO)."""
from coupledcarla import cycletracks as C


def _net(tmp_path, edges, conns):
    """edges: {id: [lane attrs, ...]} (index = position), conns: [(from, fromLane, to, toLane)]."""
    out = ["<net>"]
    for e, lanes in edges.items():
        out.append(f'  <edge id="{e}" from="a{e}" to="b{e}">')
        for i, attrs in enumerate(lanes):
            a = " ".join(f'{k}="{v}"' for k, v in attrs.items())
            out.append(f'    <lane id="{e}_{i}" index="{i}" {a}/>')
        out.append("  </edge>")
    out += [f'  <connection from="{f}" to="{t}" fromLane="{fl}" toLane="{tl}"/>' for f, fl, t, tl in conns]
    out.append("</net>")
    p = tmp_path / "map.net.xml"
    p.write_text("\n".join(out) + "\n")
    return p


BIKE = {"allow": "bicycle"}
CAR = {"disallow": "pedestrian"}         # cars and bikes
ROAD = {"A": [BIKE, CAR], "B": [BIKE, CAR], "C": [CAR]}       # A -> B with a bike lane, then C without


def test_bike_lanes_get_their_junction_connections(tmp_path):
    # OpenDRIVE junctions connect the driving lanes only: the bike lanes had no way in or out
    p = _net(tmp_path, ROAD, [("A", 1, "B", 1), ("B", 1, "C", 0)])
    assert C.bike_lane_connections(p) == [("A", 0, "B", 0), ("B", 0, "C", 0)]


def test_car_lanes_close_to_bikes_only_where_the_bike_lane_goes_on(tmp_path):
    p = _net(tmp_path, ROAD, [("A", 1, "B", 1), ("B", 1, "C", 0), ("A", 0, "B", 0), ("B", 0, "C", 0)])
    plan = C.bike_lane_plan(p)
    assert plan["edges_with_bike_lane"] == 2 and plan["lanes_closed"] == 2
    assert plan["patch"] == {"A": [(1, ("disallow", "pedestrian bicycle"))], "B": [(1, ("disallow", "pedestrian bicycle"))]}
    # B's bike lane stops (no connection on to C): bikes must take B's car lane, so it and A's stay open
    p = _net(tmp_path, ROAD, [("A", 1, "B", 1), ("B", 1, "C", 0), ("A", 0, "B", 0)])
    plan = C.bike_lane_plan(p)
    assert "B" not in plan["patch"] and plan["edges_open"] == 2
    # an edge that feeds bikes onto A's car lane only (no way onto its bike lane) keeps A's car lane open
    edges = dict(ROAD, Z=[CAR])
    p = _net(tmp_path, edges, [("Z", 0, "A", 1), ("A", 1, "B", 1), ("B", 1, "C", 0), ("A", 0, "B", 0),
                               ("B", 0, "C", 0)])
    assert "A" not in C.bike_lane_plan(p)["patch"]


def test_bike_scc_counts_the_largest_cycle_of_bike_edges(tmp_path):
    p = _net(tmp_path, {"A": [CAR], "B": [CAR], "C": [CAR], "D": [{"allow": "passenger"}]},
             [("A", 0, "B", 0), ("B", 0, "C", 0), ("C", 0, "A", 0), ("C", 0, "D", 0), ("D", 0, "A", 0)])
    assert C._bike_scc(p) == 3          # D is closed to bikes


def test_all_in_a_lanes_permissions_is_read_as_every_class(tmp_path):
    # birds77 2026-12-13: a lane with disallow="all" counted as open to bikes and was patched to disallow="all
    # bicycle", which netconvert refuses ("Unknown vehicle class 'all'") in every net build
    assert not C._lane_allows({"disallow": "all"}, "bicycle")
    assert C._lane_allows({"allow": "all"}, "bicycle")
    shut = {"disallow": "all"}
    every = {"allow": "all"}
    p = _net(tmp_path, {"A": [BIKE, shut, every], "B": [BIKE, shut, every], "C": [CAR]},
             [("A", 2, "B", 2), ("B", 2, "C", 0), ("A", 0, "B", 0), ("B", 0, "C", 0)])
    patch = C.bike_lane_plan(p)["patch"]
    assert patch == {"A": [(2, ("disallow", "bicycle"))], "B": [(2, ("disallow", "bicycle"))]}
    assert all("all" not in v.split() for lanes in patch.values() for _, (_, v) in lanes)
