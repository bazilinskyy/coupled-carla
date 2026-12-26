"""Lamp posts and trees stand beside the cycle path (coupledcarla/trackside.py)."""
import math
from types import SimpleNamespace

import pytest

pytest.importorskip("shapely")
from shapely.geometry import LineString, Point  # noqa: E402

from coupledcarla import trackside as T  # noqa: E402

PATH = LineString([(0, 0), (100, 0)]).buffer(2.0, cap_style=2)         # 4 m wide, y -2 .. 2


def _lamp(x, y, kind="lamp"):
    return [0, x, y, 1.5, 90.0, 1.0, kind]


FREE = T.Taken()


def test_poles_and_trunks_on_the_edge_move_beside_the_path():
    """Vestdijk 2026-12-24: one lamp just inside the track's edge, one 2 cm outside it."""
    items = [_lamp(10, 1.9), _lamp(20, 2.02), _lamp(30, -1.7, "tree"), _lamp(40, 2.5), _lamp(50, 1.0, "furniture"), None]
    out, moved, left = T.clear(items, [PATH], FREE)
    assert (moved, left) == (3, []) and out[3:] == items[3:]
    for a, b in zip(items[:3], out[:3]):
        assert PATH.distance(Point(b[1], b[2])) >= T.GAP_M - 0.02
        assert math.hypot(a[1] - b[1], a[2] - b[2]) <= 0.8 and a[3:] == b[3:]
        assert a[2] * b[2] > 0                                              # to the side it stood on
    assert items[0][1:3] == [10, 1.9]


def test_a_pole_in_the_middle_of_a_wide_path_stays():
    wide = LineString([(0, 0), (100, 0)]).buffer(6.0, cap_style=2)
    items = [_lamp(10, 0.5)]
    assert T.clear(items, [wide], FREE) == (items, 0, [0])


def test_a_moved_pole_never_lands_on_a_road_a_walking_line_in_a_building_or_in_water():
    """Every pole along both edges of a path, with something else right beside it: each one that moves keeps its
    distance from all of it, and one without a free spot stays where it is."""
    n = [0, 0]
    for what in ("roads", "houses", "walks", "wet"):
        for start in (2.0, 2.2, 2.5, 2.8, 3.2):         # where the other thing begins, from the path's middle
            line = LineString([(0, start), (60, start)])
            thing = line if what == "walks" else line.buffer(3.0, cap_style=2, single_sided=True)
            taken = T.Taken(**{what: (lambda x, y, t=thing: t.contains(Point(x, y))) if what == "wet" else [thing]})
            items = [_lamp(5.0 + 2 * k, y) for k, y in enumerate((1.3, 1.6, 1.9, 2.02, 2.2, 2.34, -1.3, -1.9, -2.2))]
            out, moved, left = T.clear(items, [PATH], taken)
            assert moved + len(left) == len(items)
            for k, (a, b) in enumerate(zip(items, out)):
                if k in left:
                    assert a == b
                    n[0] += 1
                    continue
                n[1] += 1
                p = Point(b[1], b[2])
                assert PATH.distance(p) >= T.GAP_M - 0.02 and math.hypot(a[1] - b[1], a[2] - b[2]) <= T.MOVE_M + 0.02
                least = {"roads": T.ROAD_M, "houses": T.HOUSE_M, "walks": T.WALK_M, "wet": 0.0}[what]
                assert thing.distance(p) >= least - 0.02 and (what == "walks" or not thing.contains(p))
    assert min(n) > 10                                                      # both kinds of outcome were tried


def test_poles_do_not_move_against_another_pole():
    out, moved, _left = T.clear([_lamp(10, 1.9), _lamp(10, 2.4, "tree")], [PATH], FREE)
    assert moved == 1 and math.hypot(out[0][1] - 10, out[0][2] - 2.4) >= T.APART_M
    out, moved, _left = T.clear([_lamp(10, 1.9), _lamp(10.1, 1.9), _lamp(10.2, 1.9)], [PATH], FREE)   # nor a moved one
    p = [(o[1], o[2]) for o in out]
    assert all(math.dist(p[i], p[j]) >= T.APART_M - 0.02 for i in range(3) for j in range(i) if moved == 3)


def test_the_scenery_file_moves_with_its_lights_and_names_what_stays(tmp_path, monkeypatch):
    from coupledcarla import sceneryfeatures as sf
    data = {"meshes": ["/Game/X/SM_LampA.SM_LampA"], "items": [_lamp(10, 1.9), _lamp(20, 0.0)],
            "lamp_specs": [[10, 1.9, 3000, 4000], [20, 0.0, 3000, 4000]]}
    (tmp_path / "geo.net.xml").write_text("<net/>")
    monkeypatch.setattr(T, "net_of", lambda m: None)
    monkeypatch.setattr(T, "tracks_of", lambda m, net=None: [PATH])
    monkeypatch.setattr(T, "taken_of", lambda m, net, water=None, near=None: FREE)
    msg = sf.fix_in_place("poles_off_cycle_paths", data, {"name": "t"}, tmp_path)
    assert "1 moved" in msg and "1 without a free spot" in msg and "SM_LampA (20.0, 0.0)" in msg
    assert [r[:2] for r in data["lamp_specs"]] == [it[1:3] for it in data["items"]]
    assert data["items"][0][2] > 2.3 and data["items"][1][1:3] == [20, 0.0]

    def broken(*a, **k):
        raise OSError("no map.xodr")
    monkeypatch.setattr(T, "taken_of", broken)
    data["items"] = [_lamp(10, 1.9)]
    with pytest.raises(OSError):                # what may not be stood on is unknown: nothing moves, and it is said
        T.fix_items(data, tmp_path)
    assert data["items"] == [_lamp(10, 1.9)]


def test_no_path_no_change(tmp_path):
    items = [_lamp(10, 1.9)]
    assert T.clear(items, [], FREE) == (items, 0, []) and "no SUMO net" in T.fix_items({"items": items}, tmp_path)


class _Pl:
    """A placer on flat ground that keeps the strips' outlines."""
    def __init__(self):
        self.items = []

    def ground(self, x, y):
        return 0.0

    def add(self, kind, mesh, x, y, yaw, w, **k):
        from shapely import affinity
        from shapely.geometry import box
        self.items.append(affinity.rotate(box(x - 3 * w, y - w / 2, x + 3 * w, y + w / 2), yaw, origin=(x, y)))


def _red_on(ring_m, monkeypatch=None, lanes=None):
    """(the red's outline, the path) for a BGT cycle path of these metres, on flat ground."""
    from shapely.geometry import Polygon
    from shapely.ops import unary_union

    from coupledcarla import scenery, streetlook
    pl = _Pl()
    if lanes is not None:
        monkeypatch.setattr(streetlook, "_biking_outlines", lambda xodr: lanes)
    geo = SimpleNamespace(to_carla=lambda lat, lon: (lon * 1000.0, lat * 1000.0))
    carla = SimpleNamespace(LaneType=SimpleNamespace(Any=0), Location=lambda **k: k)
    ring = [[x / 1000.0, y / 1000.0] for x, y in ring_m]
    data = {"surfaces": [{"c": "wegdeel", "f": "fietspad", "v": "gesloten verharding", "r": [ring]}]}
    streetlook.red_cycle_paths(pl, scenery.Catalog("1.0"), SimpleNamespace(get_waypoint=lambda *a, **k: None), carla,
                               geo, data, xodr="map.xodr" if lanes is not None else None)
    return unary_union(pl.items), Polygon(ring_m)


def test_red_is_as_wide_as_the_path():
    """A 4 m path got two 3 m strips side by side, half a metre over each edge."""
    red, path = _red_on([(0, 0), (60, 0), (60, 4), (0, 4)])
    x0, y0, x1, y1 = red.bounds
    assert y0 >= -0.05 and y1 <= 4.05 and path.difference(red).area < 0.01 * path.area


def test_no_slits_in_the_red_of_a_path_that_widens_or_bends():
    """Vestdijk 2026-12-24: strips of the path's mean width, spaced by its local width, left grey slits between the
    rows and a grey band along the edge."""
    bend = [(40 * math.sin(a / 20), 40 - 40 * math.cos(a / 20)) for a in range(21)]
    bend += [(35.8 * math.sin(a / 20), 40 - 35.8 * math.cos(a / 20)) for a in range(20, -1, -1)]
    for ring in ([(0, 0), (60, 0), (60, 5.2), (0, 3.6)], bend):
        red, path = _red_on(ring)
        bare = path.difference(red)
        assert bare.area < 0.02 * path.area, bare.area / path.area
        assert bare.intersection(path.buffer(-0.5)).area < 0.05          # none inside, between the rows
        assert red.difference(path.buffer(0.45)).area < 0.03 * path.area


def test_red_reaches_the_edge_of_the_roads_own_cycle_lane(monkeypatch):
    from shapely.geometry import box
    red, _path = _red_on([(0, 0), (60, 0), (60, 4), (0, 4)], monkeypatch, [box(0, 0.5, 60, 4.4), box(0, 9, 60, 11)])
    assert 4.35 <= red.bounds[3] <= 4.45 and red.bounds[1] >= -0.05      # the lane along it, not the one 5 m off


def _red_on_a_generated_map(ring_m, roads, lanes, monkeypatch, cars=(), yaw=None):
    """The red's outline for a BGT cycle path (metres) on a map generated with these road, cycle and driving lanes."""
    from shapely.ops import unary_union
    from coupledcarla import scenery, streetlook
    pl = _Pl()
    monkeypatch.setattr(streetlook, "_road_outlines", lambda xodr, types=None: roads if types is None else list(cars))
    monkeypatch.setattr(streetlook, "_biking_outlines", lambda xodr: lanes)
    geo = SimpleNamespace(to_carla=lambda lat, lon: (lon * 1000.0, lat * 1000.0))
    def waypoint(loc, lane_type=0, **k):      # yaw: the heading of the cycle lane under the path
        return SimpleNamespace(transform=SimpleNamespace(rotation=SimpleNamespace(yaw=yaw))) \
            if lane_type == 1 and yaw is not None else None
    carla = SimpleNamespace(LaneType=SimpleNamespace(Any=0, Biking=1), Location=lambda **k: k)
    data = {"surfaces": [{"c": "wegdeel", "f": "fietspad", "v": "gesloten verharding",
                          "r": [[[x / 1000.0, y / 1000.0] for x, y in ring_m]]}]}
    streetlook.red_cycle_paths(pl, scenery.Catalog("1.0"), SimpleNamespace(get_waypoint=waypoint), carla,
                               geo, data, xodr="map.xodr", on_roads=True)
    return unary_union(pl.items)


def test_on_a_generated_map_the_red_stays_on_its_roads(monkeypatch):
    """eindhoven_centre 2026-12-26, junction (1603, -833): the register's path turns the corner over the generated map's
    grass, and its red lay there as loose rectangles."""
    from shapely.geometry import Polygon, box
    lane, street = box(0, 0, 40, 3), box(36, -30, 42, 30)      # the map's cycle lane into a street, and that street
    ring = [(0, 0), (30, 0), (52, 14), (50, 17), (29, 3), (0, 3)]    # the registered path leaves the lane at x 30
    red = _red_on_a_generated_map(ring, [lane, street], [lane], monkeypatch, [street])
    ground = lane.union(street)
    assert red.difference(ground).area < 1.0 < Polygon(ring).difference(ground).area
    assert box(0, 0, 29, 3).difference(red).area < 0.02 * 87        # its part on the lane is red ...
    assert box(37, 4.5, 41, 8.5).intersection(red).area > 8         # ... and so is where it crosses the street


def test_on_a_generated_map_the_red_takes_the_lane_beside_the_registers_line(monkeypatch):
    """OSM's line of a path lies a metre or two off the register's: the map's lane is red over its full width."""
    from shapely.geometry import box
    lane = box(0, 1.5, 50, 4.5)
    red = _red_on_a_generated_map([(0, 0), (50, 0), (50, 3), (0, 3)], [lane], [lane], monkeypatch)
    assert lane.difference(red).area < 0.03 * lane.area and red.difference(lane).area < 0.03 * lane.area


def test_on_a_generated_map_without_a_road_there_is_no_red(monkeypatch):
    from shapely.geometry import box
    assert _red_on_a_generated_map([(0, 0), (50, 0), (50, 3), (0, 3)], [box(0, 60, 50, 66)], [], monkeypatch).is_empty


def test_a_strip_that_sticks_out_gives_way_to_smaller_ones():
    from shapely import affinity
    from shapely.geometry import box
    from shapely.ops import unary_union
    from coupledcarla import streetlook
    lane = box(0, 0, 14, 2)
    fit = streetlook._on_road([lane])
    assert fit(6.5, 1.0, 0.0, 2.0) == [(6.5, 1.0, 2.0)]
    got = fit(11.0, 1.0, 0.0, 2.0)             # 3 of its 12 m past the lane's end
    red = unary_union([affinity.rotate(box(x - 3 * w, y - w / 2, x + 3 * w, y + w / 2), 0) for x, y, w in got])
    assert len(got) > 1 and red.difference(lane).area < 0.3 and red.area > 14
    assert fit(40.0, 1.0, 0.0, 2.0) == [] and streetlook._on_road([])(0.0, 0.0, 0.0, 1.0) == []


def test_the_red_of_a_bend_has_no_corners_over_the_grass(monkeypatch):
    """eindhoven_centre 2026-12-26, junction (1932, -280): 3 % of a long strip over the grass was one spike at its corner,
    and strip after strip made the path's edge a saw blade."""
    import math
    from shapely.geometry import Point
    from coupledcarla import streetlook
    bend = Point(0, 0).buffer(28, 64).difference(Point(0, 0).buffer(25, 64)).intersection(
        Point(20, 20).buffer(20, 32)).buffer(0)
    red = _red_on_a_generated_map(list(bend.exterior.coords)[:-1], [bend], [bend], monkeypatch)
    assert red.difference(bend.buffer(streetlook.RED_POKE_M + 0.02)).area < 0.01
    assert red.intersection(bend).area > 0.9 * bend.area
    fit = streetlook._on_road([bend])
    for deg in (30, 45, 60):
        t = math.radians(deg)
        for x, y, w in fit(26.5 * math.cos(t), 26.5 * math.sin(t), deg + 90.0, 3.0):
            assert math.hypot(x, y) == pytest.approx(26.5, abs=1.6) and w < 3.0


def test_red_that_stops_on_a_carriageway_ends_at_its_edge(monkeypatch):
    """eindhoven_centre 2026-12-26, the clip's junction: the register's path ended 1.2 m into the generated side road,
    two red tongues of different length on the asphalt. A path that runs across the road stays red there."""
    from shapely.geometry import box
    lane, street = box(0, 0, 60, 3), box(30, -30, 37, 30)
    ends = [(0, 0), (31.0, 0), (31.8, 3), (0, 3)]
    red = _red_on_a_generated_map(ends, [lane, street], [box(0, 0, 60, 3)], monkeypatch, [street])
    assert red.intersection(street).area < 0.35 and box(0, 0, 29.5, 3).difference(red).area < 1.5
    over = _red_on_a_generated_map([(0, 0), (60, 0), (60, 3), (0, 3)], [lane, street], [lane], monkeypatch, [street])
    assert over.intersection(street).area > 0.95 * 21


def test_the_last_bit_of_a_path_is_red_along_its_lane(monkeypatch):
    """The same junction: the stub before the side road is as wide as long, its strips lay askew, and the red's end
    was a row of steps. On the lane they lie along it; a long bit that crosses a lane keeps its own direction."""
    from shapely.geometry import box
    lane, seen = box(0, 0, 15, 3), []
    add = _Pl.add
    monkeypatch.setattr(_Pl, "add", lambda self, kind, mesh, x, y, yaw, w, **k: (seen.append(yaw % 180.0),
                                                                                 add(self, kind, mesh, x, y, yaw, w, **k)))
    ring = [(0, 0), (13.2, 0), (14.6, 1.5), (13.2, 3), (0, 3)]
    red = _red_on_a_generated_map(ring, [lane], [lane], monkeypatch, yaw=180.0)
    assert seen and set(seen) == {0.0} and red.difference(lane.buffer(0.13)).area < 0.01
    seen.clear()
    _red_on_a_generated_map([(0, 0), (40, 0), (40, 3), (0, 3)], [box(0, 0, 40, 3)], [], monkeypatch, yaw=70.0)
    assert seen and all(min(a, 180.0 - a) < 1.0 for a in seen)


def test_beside_a_registered_path_the_lanes_own_red_leaves_the_crossing_to_the_register():
    """eindhoven_centre 2026-12-26 at (777, -1099): the register's path ends at both kerbs, and the map's lane went red
    over half of the crossing between them."""
    from shapely.geometry import box
    from shapely.ops import unary_union
    from coupledcarla import streetlook
    lane, street, far = box(0, 0, 60, 3), box(25, -30, 35, 30), box(200, 0, 260, 3)
    near = [box(0, 0, 24, 3).buffer(2.5), box(36, 0, 60, 3).buffer(2.5)]
    left = unary_union(streetlook._beside_the_register([lane, street, far], [lane, far], [street], near))
    assert left.intersection(box(25, 0, 35, 3)).area < 1
    assert left.area > 0.99 * unary_union([lane, street, far]).area - 30
    assert streetlook._beside_the_register([lane, street], [lane], [street], []) == [lane, street]     # no register here


# Eindhoven's Vestdijk, as the BGT (open data) draws its cycle path, in metres: the path the slits were seen on
VESTDIJK = [(265.96, 341.5), (196.86, 228.69), (147.11, 144.46), (140.77, 134.87), (136.78, 129.61), (131.81, 123.93),
            (126.82, 118.76), (121.57, 113.89), (112.9, 106.94), (94.42, 94.22), (91.32, 97.56), (110.18, 110.56),
            (118.8, 117.46), (124.11, 122.43), (129.17, 127.73), (134.17, 133.6), (137.88, 138.6), (143.75, 147.59),
            (195.72, 235.6), (261.96, 343.58), (262.18, 344.79), (261.57, 345.75), (269.24, 343.79), (267.58, 343.42)]
BARE_MOST = 0.02
PATHS = {
    "vestdijk": VESTDIJK,
    "narrow": [(0, 0), (50, 0), (50, 1.6), (0, 1.6)],
    "slanted ends": [(0, 0), (60, 0), (66, 4), (6, 4)],
    "corner": [(0, 0), (40, 0), (40, 40), (36, 40), (36, 4), (0, 4)],
    "fork": [(0, 0), (30, 0), (60, -18), (62, -14.6), (33, 2), (62, 17.4), (60, 20.8), (30, 4), (0, 4)],
    "widening": [(0, 0), (80, 0), (80, 7), (0, 2.4)],
}


@pytest.mark.parametrize("name", PATHS)
def test_no_part_of_a_cycle_path_stays_without_red(name):
    """The share of the path's surface that no strip covers, and what of it lies inside the path (a slit between two
    rows), where the ragged rim does not count. The strips of 93a241f, withdrawn for their slits, fail here."""
    red, path = _red_on(PATHS[name])
    bare = path.difference(red)
    inside = bare.intersection(path.buffer(-0.4)).area
    assert bare.area < BARE_MOST * path.area, f"{100 * bare.area / path.area:.1f} % of the path has no red"
    assert inside < 0.004 * path.area, f"{inside:.2f} m2 without red inside the path"
    assert red.difference(path.buffer(0.45)).area < 0.03 * path.area
