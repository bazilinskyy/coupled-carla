"""Stall lines on a baked twin's plain car parks (coupledcarla/stalllines.py)."""
import json
import math

from shapely.geometry import Polygon, box

from coupledcarla import parking, sceneryfeatures, stalllines, streetlook


def _lot(cx, cy, length, width, yaw=0.0):
    return parking._rect(cx, cy, length, width, yaw)


ROW_W = parking.STALL_L + 2 * parking.LOT_MARGIN + 0.1   # one row of stalls


def _row_lot(n, yaw=0.0, cx=0.0, cy=0.0):
    """A one-row lot with n stalls."""
    return _lot(cx, cy, n * parking.STALL_W + 2 * parking.LOT_MARGIN + 0.1, ROW_W, yaw)


def test_one_row_has_a_line_between_and_beside_every_stall():
    lot = _row_lot(10)
    stalls = list(parking.lot_stalls(lot))
    assert len(stalls) == 10
    got = stalllines.lines([(lot, "lot", "osm")], [lot.buffer(1.0)])
    assert len(got) == 11                               # shared lines laid once
    xs = sorted(round(x, 2) for x, _y, _yaw in got)
    assert all(abs((b - a) - parking.STALL_W) < 1e-6 for a, b in zip(xs, xs[1:]))
    ys = {round(y, 3) for _x, y, _yaw in got}
    assert ys == {round(stalls[0][3], 3)}               # through the stalls' centres
    assert all(abs(yaw % 180 - 90) < 1e-6 for _x, _y, yaw in got)


def test_lines_follow_the_lot_axis():
    lot = _row_lot(6, yaw=30.0, cx=100, cy=-50)
    got = stalllines.lines([(lot, "lot", "osm")], [lot.buffer(1.0)])
    assert len(got) == 7
    assert all(abs((yaw - 120.0) % 180) < 1e-6 or abs((yaw - 120.0) % 180 - 180) < 1e-6 for _x, _y, yaw in got)


def test_no_lines_where_the_twin_has_no_parking_surface():
    lot = _lot(0, 0, 30, 12)
    assert stalllines.lines([(lot, "lot", "osm")], []) == []
    assert stalllines.lines([(lot, "lot", "osm")], [box(200, 200, 260, 240)]) == []
    assert stalllines.lines([(lot, "street", "osm")], [lot.buffer(1.0)]) == []


def test_only_the_stalls_on_the_surface_get_lines():
    lot = _row_lot(20)
    half = box(-100, -20, 0, 20)                       # the surface covers the lot's west half
    got = stalllines.lines([(lot, "lot", "osm")], [half])
    assert 0 < len(got) < 21
    assert all(x <= stalllines.ON_SURFACE_M + parking.STALL_W for x, _y, _yaw in got)


def test_surfaces_from_geojson_keeps_parking_and_flips_y(tmp_path):
    def feat(kind, ring):
        return {"type": "Feature", "properties": {"kind": kind}, "geometry": {"type": "Polygon", "coordinates": [ring]}}
    ring = [[0, 10], [20, 10], [20, 30], [0, 30], [0, 10]]
    multi = {"type": "Feature", "properties": {"kind": "parking"},
             "geometry": {"type": "MultiPolygon", "coordinates": [[ring], [[[50, 0], [60, 0], [60, 5], [50, 5], [50, 0]]]]}}
    f = tmp_path / "surfaces.geojson"
    f.write_text(json.dumps({"type": "FeatureCollection", "features": [feat("parking", ring), feat("drivable", ring),
                                                                       multi]}))
    rings = stalllines.surfaces_from_geojson(f)
    assert len(rings) == 3
    assert rings[0][0] == [0, -10] and rings[0][2] == [20, -30]
    stalllines.write(tmp_path, rings, f)
    polys = stalllines.twin_parking(tmp_path)
    assert len(polys) == 3 and math.isclose(polys[0].area, 400.0)


def test_twin_parking_without_a_file_is_empty(tmp_path):
    assert stalllines.twin_parking(tmp_path) == []


def test_feature_applies_to_baked_twins_with_their_surfaces(tmp_path):
    f = sceneryfeatures.FEATURES["stall_lines"]
    mc = {"carla_level": "EuropoortPort", "_mdir": str(tmp_path)}
    assert not f["applies"](mc, {}, None)
    (tmp_path / "twin_parking.json").write_text('{"polygons": []}')
    assert f["applies"](mc, {}, None)
    assert not f["applies"](mc, {"stall_lines": False}, None)
    assert not f["applies"]({"_mdir": str(tmp_path)}, {}, None)
    assert f["infer"]({}, {"stall_grid"}) == f["version"] and f["infer"]({}, set()) == 0


def test_the_mesh_is_in_the_street_props():
    meshes = json.loads(streetlook.DATA.read_text())["meshes"]
    m = meshes[stalllines.MESH]
    assert m["folder"] == "RoadLine" and m["length"] == parking.STALL_L
    assert math.isclose(m["width"], stalllines.LINE_W) and math.isclose(m["ext"][0] * 2, parking.STALL_L)
    from coupledcarla.scenery import Catalog
    cat = Catalog("1.0")            # add_to_scenery lays nothing with a mesh the catalogue does not know
    assert stalllines.MESH in cat and cat.size(stalllines.MESH)[0] == parking.STALL_L


def test_lot_stalls_fill_the_lot_from_its_edges():
    # rows from the lot's -v edge, an aisle, two rows nose to nose; every row and stall LOT_MARGIN inside the lot (up
    # to 2026-12-22 the grid started on the edge, and the first row and each row's first stall were left out)
    lot = Polygon(_lot(10, 20, 40, 3 * parking.STALL_L + parking.AISLE + 1.0).exterior.coords)
    rows, n, inner = {}, {}, lot.buffer(-parking.LOT_MARGIN)
    for ri, _k, x, y, yaw0, facing, _c in parking.lot_stalls(lot):
        rows.setdefault(ri, facing)
        n[ri] = n.get(ri, 0) + 1
        assert inner.contains(parking._rect(x, y, parking.STALL_L, parking.STALL_W, yaw0 + 90.0))
    assert rows == {0: 1, 1: -1, 2: 1}
    assert n == {0: 15, 1: 15, 2: 15}                   # (40 - 0.4) // 2.5


def test_a_one_row_lot_has_stalls():
    lot = _row_lot(4)
    got = list(parking.lot_stalls(lot))
    assert len(got) == 4 and {s[0] for s in got} == {0}
    assert abs(sum(s[2] for s in got) / 4) < 1e-6        # the run centred on the lot


def test_no_lines_on_stalls_a_kerb_car_stands_on():
    lot = _row_lot(10)
    stalls = list(parking.lot_stalls(lot))
    ends = sorted(stalls, key=lambda s: s[2])
    _ri, _k, sx, sy, yaw0, _f, _c = ends[0]
    car = parking._rect(sx, sy, 4.6, 1.9, yaw0 + 90.0)        # a kerb car parked across the row's end stall
    got = stalllines.lines([(lot, "lot", "osm")], [lot.buffer(1.0)], cars=[car])
    assert len(got) == 11 - 1               # its outer line goes; the one it shares stays with its neighbour
    assert min(x for x, _y, _ in got) > sx
    mid = ends[4]
    got = stalllines.lines([(lot, "lot", "osm")], [lot.buffer(1.0)],
                           cars=[parking._rect(mid[2], mid[3], 4.6, 1.9, mid[4] + 90.0)])
    assert len(got) == 11                   # a middle stall's lines are its neighbours' too


def test_kerb_cars_reads_only_the_kerb_slots_of_parked_json(tmp_path):
    slots = [[0, 1.0, 2.0, 0.0, 90.0, 0, 0.5, 1],          # bgt kerb car
             [0, 9.0, 2.0, 0.0, 90.0, 0, 0.5, 4],          # lot_osm: the car park's own
             [0, 1.0, 2.0, 0.0, 90.0, 0, 0.5, 1, 1]]       # the kerb car's glass
    (tmp_path / "parked.json").write_text(json.dumps({"sources": list(parking.SOURCES), "meshes": ["/Game/x.SM_X"],
                                                      "slots": slots}))
    cars = stalllines.kerb_cars(tmp_path)
    assert len(cars) == 1 and cars[0].centroid.distance(Polygon([(0, 0), (2, 0), (2, 4), (0, 4)]).centroid) < 1e-6
    assert stalllines.kerb_cars(tmp_path / "none") == []


def test_lines_follow_the_grid_of_the_maps_parked_cars(tmp_path):
    lot = _lot(0, 0, 10 * parking.STALL_W + 1.0, 2 * parking.STALL_L + parking.AISLE + 1.0)
    surf = [lot.buffer(1.0)]
    new = stalllines.lines([(lot, "lot", "osm")], surf)
    old = stalllines.lines([(lot, "lot", "osm")], surf, version=1)
    assert len(new) > len(old) > 0                       # version 1 left out the first row and stalls
    assert stalllines.grid_version(tmp_path) == parking.VERSION == 2
    (tmp_path / "parked.json").write_text(json.dumps({"version": 1, "slots": []}))
    assert stalllines.grid_version(tmp_path) == 1
