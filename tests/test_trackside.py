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
                assert PATH.distance(p) >= T.GAP_M - 0.02 and math.hypot(a[1] - b[1], a[2] - b[2]) <= \
                    (T.ON_MOVE_M if abs(a[2]) < 2.0 else T.MOVE_M) + 0.02
                least = {"roads": T.ROAD_M, "houses": T.HOUSE_M, "walks": T.WALK_M, "wet": 0.0}[what]
                assert thing.distance(p) >= least - 0.02 and (what == "walks" or not thing.contains(p))
    assert min(n) > 10                                                      # both kinds of outcome were tried


def test_a_trunk_in_the_riders_way_moves_further_than_one_beside_the_path():
    """Eindhoven's twin 2026-12-24: a cyclist rode into a tree 1.2 m into the track; its next free ground was 1.7 m
    away."""
    out, moved, left = T.clear([_lamp(10, 0.8, "tree")], [PATH], FREE)
    assert (moved, left) == (1, []) and out[0][2] >= 2.0 + T.GAP_M - 0.02
    walk = LineString([(0, 2.9), (60, 2.9)])                 # free only from 3.5 m on: 1.4 m from the pole beside it
    assert T.clear([_lamp(10, 2.1)], [PATH], T.Taken(walks=[walk]))[1] == 0


def test_a_moved_pole_keeps_clear_of_crossings_and_doors(tmp_path, monkeypatch):
    """real74's condition for the 2 m: half a metre from a crossing and from a door."""
    from shapely.geometry import box
    for keep in (box(9.0, 1.9, 13.0, 8.0), Point(10.0, 2.5)):
        assert T.clear([_lamp(10, 1.6)], [PATH], FREE)[1] == 1
        out, moved, _left = T.clear([_lamp(10, 1.6)], [PATH], T.Taken(keep=[keep]))
        assert moved == 1 and keep.distance(Point(out[0][1], out[0][2])) >= T.CLEAR_M - 0.02
    assert T.clear([_lamp(10, 1.6)], [PATH], T.Taken(keep=[box(0, 1.9, 20, 8)]))[1:] == (0, [0])
    net = tmp_path / "geo.net.xml"
    net.write_text('<net><edge id=":j_c0" function="crossing"><lane id=":j_c0_0" allow="pedestrian" width="3.20" '
                   'shape="0.00,0.00 0.00,6.00"/></edge><edge id="f"><lane id="f_0" allow="pedestrian" '
                   'shape="5.00,0.00 9.00,0.00"/></edge></net>')
    assert T.foot_lanes(net) == [([(0.0, 0.0), (0.0, 6.0)], 3.2), ([(5.0, 0.0), (9.0, 0.0)], None)]
    (tmp_path / "real").mkdir()
    (tmp_path / "real" / "landuse.json").write_text('{"entrances": [[1.0, 2.0]], "shops": [[3.0, 20.0]]}')
    geo = SimpleNamespace(convertLonLat2XY=lambda lon, lat: (lon, lat))
    doors = T.doors_of(tmp_path, geo, [box(15, -10, 19, 10)])
    assert [(round(p.x, 2), round(p.y, 2)) for p in doors] == [(2.0, -1.0), (19.0, -3.0)]
    assert T.doors_of(tmp_path / "none", geo) == []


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


def _red_on(ring_m, monkeypatch=None, lanes=None):
    """(the red's outline, the path) for a BGT cycle path of these metres, on flat ground."""
    from shapely import affinity
    from shapely.geometry import Polygon, box
    from shapely.ops import unary_union

    from coupledcarla import scenery, streetlook

    class Pl:
        def __init__(self):
            self.items = []

        def ground(self, x, y):
            return 0.0

        def add(self, kind, mesh, x, y, yaw, w, **k):
            self.items.append(affinity.rotate(box(x - 3 * w, y - w / 2, x + 3 * w, y + w / 2), yaw, origin=(x, y)))
    pl = Pl()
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
