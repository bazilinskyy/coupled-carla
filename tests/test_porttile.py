"""A port twin tile's water, land and harbour structures for a generated map's scenery (coupledcarla/porttile.py;
no CARLA)."""
import json
import math

import numpy as np
import pytest
from shapely.geometry import LineString, Polygon

from coupledcarla import porttile as pt


def test_squares_split_along_a_bank_down_to_the_minimum():
    bank = 37.0                                                   # water south of y = 37

    def classify(x, y, T):
        lo, hi = y - T / 2, y + T / 2
        return "water" if hi <= bank else "land" if lo >= bank else "mixed"
    sq = pt.squares(0.0, 0.0, 320.0, classify, 20.0)
    assert sum(T * T for *_, T, _ in sq) == pytest.approx(320.0 ** 2)          # covered once, no overlap
    assert min(T for *_, T, _ in sq) == 20.0 and max(T for *_, T, _ in sq) == 160.0
    for x, y, T, k in sq:
        if T > 20.0:
            assert k == classify(x, y, T)                        # whole squares are pure
    mixed = [s for s in sq if s[2] == 20.0 and classify(*s[:3]) == "mixed"]
    assert mixed and all(k == "land" for *_, k in mixed)        # a strip at the minimum stays dry (a dam)
    assert pt.squares(0.0, 0.0, 320.0, lambda x, y, T: None, 20.0) == []


def test_structure_rects_follow_a_bent_dam_and_blocks_cover_it():
    dam = LineString([(0, 0), (1000, 0), (1700, 700)]).buffer(10, cap_style=2, join_style=2)
    rects = pt.structure_rects(dam)
    assert len(rects) >= 2
    covered = sum(L * W for _, _, L, W, _ in rects)
    assert covered == pytest.approx(dam.area, rel=0.25)
    assert all(W < 40 for *_, W, _ in rects)
    for r in rects:
        blocks = pt.block_row(r)
        e = blocks[0][2]
        assert e == pytest.approx(min(r[3], 40.0)) and len(blocks) * e >= r[2] - 1e-6
    wide = pt.block_row((0.0, 0.0, 100.0, 90.0, 0.0))            # wider than 40 m: three rows of 30 m
    assert {round(b[2], 6) for b in wide} == {30.0} and len(wide) == 3 * 4


def make_tile(tmp_path):
    """A 2 x 2 km tile in RD New: water south of RD y = 445000 + 1000, land 2 m NAP north, a breakwater in the
    water (AHN-measured at 5 m), a pier (OSM line) and the same pier mapped by BGT as an area."""
    n, cell, x0, y1 = 400, 5.0, 60000.0, 447000.0
    water = np.zeros((n, n), bool)
    water[200:, :] = True                                      # rows from the north: the south half is water
    height = np.where(water, -12.0, 2.0).astype("float32")
    source = np.where(water, 2, 1).astype("uint8")
    height[300:304, 100:300] = 5.0                              # a dam in the water, AHN-measured
    source[300:304, 100:300] = 1
    np.savez(tmp_path / "water_5m.npz", height=height, source=source, water=water, navigable=water,
             x0=x0, y1=y1, cell=cell)
    from pyproj import Transformer
    to_ll = Transformer.from_crs("EPSG:28992", "EPSG:4326", always_xy=True).transform

    def ll(X, Y):
        return list(to_ll(X, Y))
    dam = [ll(60500, 445495), ll(61500, 445495), ll(61500, 445480), ll(60500, 445480), ll(60500, 445495)]
    pier = [ll(61800, 446000), ll(61800, 445900)]
    pier_bgt = [ll(61798, 446000), ll(61802, 446000), ll(61802, 445900), ll(61798, 445900), ll(61798, 446000)]
    (tmp_path / "osm_port.geojson").write_text(json.dumps({"features": [
        {"properties": {"man_made": "breakwater", "name": "Dam"}, "geometry": {"type": "Polygon", "coordinates": [dam]}},
        {"properties": {"man_made": "pier"}, "geometry": {"type": "LineString", "coordinates": pier}}]}))
    (tmp_path / "bgt_kunstwerkdeel_vlak.geojson").write_text(json.dumps({"features": [
        {"properties": {"type": "steiger"}, "geometry": {"type": "Polygon", "coordinates": [pier_bgt]}}]}))
    # a stand-in map frame: CARLA x = RD X - 61000, y = -(RD Y - 446000) (y south, as CARLA)
    rd_from_ll = Transformer.from_crs("EPSG:4326", "EPSG:28992", always_xy=True).transform

    def to_latlon(x, y):
        lon, lat = to_ll(x + 61000.0, 446000.0 - y)
        return lat, lon

    def to_carla(lat, lon):
        X, Y = rd_from_ll(lon, lat)
        return X - 61000.0, 446000.0 - Y
    return pt.PortTile(tmp_path).bind(to_latlon, (-900, -900, 900, 900)), to_carla


def test_tile_classifies_squares_and_finds_the_land_height(tmp_path):
    tile, _ = make_tile(tmp_path)
    assert tile.classify(0.0, 500.0, 100.0) == "water"           # RD Y 445500: south half
    assert tile.classify(0.0, -500.0, 100.0) == "land"
    assert tile.classify(0.0, 0.0, 100.0) == "mixed"             # on the bank (RD Y 446000)
    assert tile.classify(5000.0, 0.0, 100.0) is None             # off the tile
    assert tile.land_height(0.0, -500.0) == pytest.approx(2.0)
    assert tile.land_height(0.0, 300.0) is None                  # no AHN on the water
    sq = pt.squares(0.0, 0.0, 320.0, tile.classify, 20.0)
    assert {k for *_, k in sq} == {"water", "land"}


def test_tile_structures_with_crests_and_no_duplicate_pier(tmp_path):
    tile, to_carla = make_tile(tmp_path)
    st = tile.structures(to_carla, (-900, -900, 900, 900))
    kinds = sorted(s["kind"] for s in st)
    assert kinds == ["breakwater", "pier"]                       # the OSM pier line is the BGT jetty: left out
    dam = next(s for s in st if s["kind"] == "breakwater")
    assert dam["name"] == "Dam" and dam["poly"].area == pytest.approx(1000 * 15, rel=0.05)
    assert tile.crest(dam["poly"], 0.0) == pytest.approx(5.0)    # AHN measured it
    pier = next(s for s in st if s["kind"] == "pier")
    assert pier["src"] == "bgt" and tile.crest(pier["poly"], 0.0) is None    # on water: the assumed height
    far = tile.structures(to_carla, (5000, 5000, 6000, 6000))
    assert far == []
    assert math.isclose(pt.CREST_ABOVE_WATER_M["breakwater"], 3.5)


def test_a_line_structure_gets_its_kind_width(tmp_path):
    tile, to_carla = make_tile(tmp_path)
    (tmp_path / "bgt_kunstwerkdeel_vlak.geojson").write_text(json.dumps({"features": []}))
    pier = next(s for s in tile.structures(to_carla) if s["kind"] == "pier")
    assert pier["src"] == "osm" and pier["poly"].area == pytest.approx(100 * pt.LINE_WIDTH_M["pier"], rel=0.05)
    assert isinstance(pier["poly"], Polygon)


def test_land_planes_follow_a_slope_and_meet_their_neighbours(tmp_path):
    tile, _ = make_tile(tmp_path)
    rows = np.arange(tile.ny)[:, None] + 0.5
    Y = tile.y1 - rows * tile.cell                               # RD Y of each row
    land = ~tile.navigable
    tile.height = np.where(land, 2.0 + 0.02 * (Y - 446000.0), tile.height).astype("float32")   # rising north
    tile._surface = None
    a, zx, zy, miss = tile.land_plane(0.0, -500.0, 160.0)
    assert a == pytest.approx(12.0, abs=0.3)                     # RD Y 446500
    assert zx == pytest.approx(0.0, abs=0.005) and zy == pytest.approx(-0.02, abs=0.003)   # CARLA y points south
    assert miss < 0.3
    sq = [(0.0, y, 160.0) + tile.land_plane(0.0, y, 160.0)[:3] for y in (-500.0, -660.0)]
    assert pt.edge_steps(sq, 40.0).max() < 0.3                   # the two planes meet
    flat = tile.land_plane(0.0, -960.0, 160.0)                  # a quarter off the tile's north edge: flat
    assert flat[1] == 0.0 and flat[2] == 0.0
    assert tile.land_plane(0.0, 600.0, 160.0) is not None        # over the water the land nearby still reaches


def test_worldwide_terrain_keeps_its_hills(tmp_path):
    """A hill of 1:2 on the worldwide terrain: its squares follow it and meet; AHN's keep the cap meant for dikes."""
    tile, _ = make_tile(tmp_path)
    Y = tile.y1 - (np.arange(tile.ny)[:, None] + 0.5) * tile.cell
    land = ~tile.navigable
    tile.height = np.where(land, 2.0 + 0.5 * (Y - 446000.0), tile.height).astype("float32")
    steps = {}
    for name, src in (("ahn", pt.SRC_AHN), ("hills", pt.SRC_LAND_TILES)):
        tile.source, tile._surface, tile._ahn = np.where(land, src, 2).astype("uint8"), None, None
        sq = [(0.0, y, 160.0) + tile.land_plane(0.0, y, 160.0)[:3] for y in (-500.0, -660.0)]
        steps[name] = pt.edge_steps(sq, 40.0).max()
    assert steps["ahn"] > 40.0 and steps["hills"] < 1.0


def test_a_steep_square_lies_on_its_plane_and_covers_its_ground():
    from coupledcarla.scenery import steep_square
    for zx, zy in ((0.0, 0.0), (0.5, 0.0), (0.0, -0.6), (0.5, 0.7), (-1.0, 0.9)):
        (pitch, roll), s = steep_square(zx, zy)
        p, r = np.radians(pitch), np.radians(roll)
        ex = np.array([np.cos(p), 0.0, np.sin(p)])                                  # CARLA's axes, pitched then rolled
        ey = np.array([np.sin(r) * np.sin(p), np.cos(r), -np.sin(r) * np.cos(p)])
        for e in (ex, ey):
            assert e[2] == pytest.approx(zx * e[0] + zy * e[1], abs=1e-9)
        assert s * ex[0] >= 1.0 - 1e-9 and s * ey[1] >= 1.0 - 1e-9


def _plate(x, y, s, yaw, tilt):
    """A flat s x s mesh at (x, y), turned and tilted as CARLA does it, seen from above."""
    from shapely.geometry import Polygon
    w, p, r = (np.radians(v) for v in (yaw, *tilt))
    ex = np.array([np.cos(p) * np.cos(w), np.cos(p) * np.sin(w)])
    ey = np.array([np.sin(r) * np.sin(p) * np.cos(w) - np.cos(r) * np.sin(w),
                   np.sin(r) * np.sin(p) * np.sin(w) + np.cos(r) * np.cos(w)])
    return Polygon([np.array([x, y]) + a * ex * s / 2 + b * ey * s / 2 for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1))])


def test_squares_on_a_steep_hillside_leave_no_gaps():
    """Juneau's hillside, 20 m squares at up to 50 degrees: rows of gaps between them (2026-12-31)."""
    from shapely import box, unary_union
    from coupledcarla.scenery import on_slope
    for zx, zy in ((0.0, 0.0), (1.0, 0.0), (0.0, -1.2), (0.6, 0.7), (-0.8, 0.5)):
        for yaw in (0.0, 180.0):
            plates = [_plate(20 * i + dx, 20 * j + dy, s, w, tilt) for i in range(5) for j in range(5)
                      for (dx, dy), s, w, tilt in on_slope([((0.0, 0.0), 20.0, yaw)], zx, zy)]
            assert box(10, 10, 70, 70).difference(unary_union(plates).buffer(1e-6)).area < 1e-3
    assert on_slope([((1.0, 2.0), 20.0, 90.0)], 0.0, 0.0) == [((1.0, 2.0), 20.0, 90.0, (0.0, -0.0))]


def test_grass_reaches_under_its_uphill_neighbours():
    """A hillside of squares that step up 0.8 m at every edge: from below one looked in under each (Bergen, 2026-12-31)."""
    from coupledcarla.placement import GroundSurface
    from coupledcarla.scenery import uphill_reach, whole_square
    for sx, sy in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1)):
        zx, zy = 0.5 * sx, 0.5 * sy

        def rows(step, slope=1.0):
            return GroundSurface([(40.0 * i, 40.0 * j, 40.0, (20 * abs(sx) + step) * i * sx + (20 * abs(sy) + step) * j * sy
                                   if i * sx + j * sy else 0.0, zx * slope if i or j else zx, zy * slope if i or j else zy)
                                  for i in (-1, 0, 1) for j in (-1, 0, 1)])
        ex, ey = uphill_reach(rows(0.8).z, 0.0, 0.0, 40.0, 0.0, zx, zy)
        for e, s in ((ex, sx), (ey, sy)):
            assert (e * s >= 0.8 / 0.5) if s else e == 0.0          # its edge is now as high as the one over it
        assert max(abs(ex), abs(ey)) <= 18.0
        assert uphill_reach(rows(0.0).z, 0.0, 0.0, 40.0, 0.0, zx, zy) == (0.0, 0.0)      # they meet
        assert uphill_reach(rows(-1.0).z, 0.0, 0.0, 40.0, 0.0, zx, zy) == (0.0, 0.0)     # the neighbour lies lower: covered
        only = GroundSurface([(0.0, 0.0, 40.0, 0.0, zx, zy)])
        assert uphill_reach(only.z, 0.0, 0.0, 40.0, 0.0, zx, zy) == (0.0, 0.0)           # no ground there
    level = GroundSurface([(0.0, 0.0, 40.0, 0.0, 0.5, 0.0), (40.0, 0.0, 40.0, 11.0, 0.0, 0.0)])    # flat, 1 m up
    ex, _ = uphill_reach(level.z, 0.0, 0.0, 40.0, 0.0, 0.5, 0.0)
    assert 1.0 < ex <= 2.2                                          # stops where it would come out of the flat ground
    (_, _, a), (at, _, b) = whole_square(40.0, None, (-0.5, 0.1), (-3.0, 0.0))
    assert (a, at, b) == (90.0, (-3.0, 0.0), 270.0)                 # the notch uphill, the other copy further up


def test_unmapped_hillsides_are_grass():
    """Paved squares at slopes of 0.26 to 0.29 stood out on Bergen's hills (2026-12-31); a steep street keeps its paving."""
    from coupledcarla.scenery import unpaved
    assert [unpaved(s, False) for s in (0.0, 0.1, 0.2, 0.28, 0.5)] == [False, False, True, True, True]
    assert [unpaved(s, True) for s in (0.0, 0.1, 0.2, 0.28, 0.5)] == [False, False, False, False, True]


def test_whole_square_has_no_hole():
    """The grass mesh's notch (its corner towards +x +y) is covered or lies on land that may be covered, never on the rest."""
    from coupledcarla.scenery import whole_square
    n = (np.arange(200) + 0.5) / 200 - 0.5

    def covered(parts, X, Y):
        hit = np.zeros(X.shape, bool)
        for (dx, dy), s, yaw in parts:
            c, q = round(np.cos(np.radians(yaw))), round(np.sin(np.radians(yaw)))
            u, v = (X - dx) * c + (Y - dy) * q, (Y - dy) * c - (X - dx) * q         # the mesh's own axes
            hit |= (abs(u) <= s / 2) & (abs(v) <= s / 2) & ~((u > -0.01 * s) & (v > 0.25 * s))
        return hit
    X, Y = np.meshgrid(n * 160, n * 160)
    inside = (abs(X) < 20) & (abs(Y) < 20)
    for sides, n_parts in ((((1, 1),), 1), (((-1, 1),), 1), (((-1, -1),), 1), (((1, -1),), 1), ((), 2)):
        free = np.zeros(X.shape, bool) | inside
        for a, b in sides:
            free |= (a * X > -20) & (b * Y > -20)
        parts = whole_square(40.0, lambda x0, y0, x1, y1: bool(
            free[(X > x0) & (X < x1) & (Y > y0) & (Y < y1)].all()))
        hit = covered(parts, X, Y)
        assert len(parts) == n_parts and hit[inside].all() and not hit[~free].any()
    assert covered(whole_square(40.0), X, Y)[inside].all()
    for up in ((1, 1), (-1, 1), (-1, -1), (1, -1)):                 # ... as far uphill as the second copy goes
        for ex, ey in ((18, 18), (18, 0), (0, 18), (5, 2)):
            assert covered(whole_square(40.0, None, up, (up[0] * ex, up[1] * ey)), X, Y)[inside].all()


def test_edge_steps_between_flat_squares():
    sq = [(20.0, 20.0, 40.0, 1.0, 0.0, 0.0), (60.0, 20.0, 40.0, 3.0, 0.0, 0.0),
          (40.0, 80.0, 80.0, 1.0, 0.0, 0.0)]                     # a big square under the two small ones
    st = pt.edge_steps(sq, 40.0)
    assert sorted(st.round(6)) == [0.0, 2.0, 2.0]               # 1 | 3 side by side; 3 over 1 below; 1 over 1
    assert pt.edge_steps([], 40.0).size == 0


def test_edge_blend_bends_the_land_into_the_map_ground(tmp_path):
    tile, _ = make_tile(tmp_path)                               # land 2 m NAP north of the bank (CARLA y < 0)
    box = (-200.0, -800.0, 200.0, -400.0)
    blend = pt.EdgeBlend(box, tile, lambda x, y: 4.0)            # the map's ground stands 2 m higher at its edge
    xs = np.array([0.0, 0.0, 0.0, 0.0])
    ys = np.array([-400.0, -320.0, -240.0, -100.0])              # at the edge, 80 m, 160 m and 300 m south of it
    assert blend(xs, ys) == pytest.approx([2.0, 1.0, 0.0, 0.0], abs=0.05)
    assert blend.near(0.0, -300.0, 40.0) and not blend.near(0.0, 0.0, 40.0)
    a = tile.land_plane(0.0, -360.0, 40.0, adjust=blend)[0]
    assert a == pytest.approx(2.0 + 1.5, abs=0.1)                # 40 m out: three quarters of the 2 m
    none = pt.EdgeBlend(box, tile, lambda x, y: None)            # water at the map's edge: no change
    assert np.all(none(xs, ys) == 0.0)


def test_port_objects_are_placed_on_the_water_and_the_ground(tmp_path):
    from coupledcarla import scenery
    tile, to_carla = make_tile(tmp_path)
    (tmp_path / "port_objects.json").write_text(json.dumps({"marks": [
        {"id": "B1", "kind": "buoy", "x": 61000.0, "y": 445500.0},           # in the water (CARLA y 500)
        {"id": "B2", "kind": "buoy", "x": 69000.0, "y": 445500.0}]}))       # far off: outside the box
    (tmp_path / "port_meshes.json").write_text(json.dumps({
        "uses": {"B1": "SM_CCPort_Buoy_Can_Red", "B2": "SM_CCPort_Buoy_Can_Red"},
        "tank_placements": [{"mesh": "SM_CCPort_Tank_y100_z30", "x": 61000.0, "y": 446500.0, "scale": 40.0,
                             "ground_m_nap": 4.0}],
        "crane_placements": [{"mesh": "SM_CCPort_CraneSTS", "x": 61200.0, "y": 446300.0, "yaw_deg": 90.0,
                              "scale": 1.0}],
        "stack_placements": [{"mesh": "SM_CCPort_Stack06_1", "x": 61300.0, "y": 446300.0, "yaw_deg": 0.0}],
        "light_placements": [{"mesh": "SM_CCPort_LightPoint_Red", "x": 61100.0, "y": 446200.0, "z": 12.0,
                              "yaw_deg": 0.0, "scale": 1.0}]}))

    class Cat:
        def __contains__(self, name):
            return name != "SM_CCPort_Stack06_1"          # one mesh not measured yet

    class Pl:
        items = []

        def add(self, kind, mesh, x, y, yaw, scale, z=None, anchor="bottom"):
            self.items.append((kind, mesh, x, y, yaw, scale, z, anchor))
    pl = Pl()
    n = scenery.place_port_objects(tile, pl, Cat(), 1.1, -2.0, (-900, -900, 900, 900), log=lambda *a: None)
    assert n == {"buoy": 1, "tank": 1, "crane": 1, "stack_no_mesh": 1, "light": 1}
    got = {it[1]: it for it in pl.items}
    assert all(it[0] == ("harbour_near" if "Buoy" in it[1] else "harbour") and it[7] == "pivot" for it in pl.items)
    assert got["SM_CCPort_Buoy_Can_Red"][6] == pytest.approx(1.1)              # on the water
    assert got["SM_CCPort_Tank_y100_z30"][6] == pytest.approx(6.0)             # 4 m NAP, base -2
    assert got["SM_CCPort_Tank_y100_z30"][5] == 40.0
    assert got["SM_CCPort_CraneSTS"][6] == pytest.approx(4.0)                  # AHN 2 m NAP under it
    assert got["SM_CCPort_LightPoint_Red"][6] == pytest.approx(16.0)           # 12 m up the structure
    # RD north points along CARLA -y here (yaw -90): a crane with its boom east (bearing 90) has yaw 0
    assert got["SM_CCPort_CraneSTS"][4] == pytest.approx(0.0, abs=0.5) or \
        got["SM_CCPort_CraneSTS"][4] == pytest.approx(360.0, abs=0.5)
    x, y = got["SM_CCPort_Buoy_Can_Red"][2:4]
    assert (x, y) == pytest.approx(to_carla(*__import__("pyproj").Transformer.from_crs(
        "EPSG:28992", "EPSG:4326", always_xy=True).transform(61000.0, 445500.0)[::-1]), abs=0.5)


def test_rock_flank_lines_both_sides():
    pts = pt.rock_flank((0.0, 0.0, 100.0, 12.0, 0.0), 4.0)
    ys = sorted({round(y, 3) for _, y in pts})
    assert ys == pytest.approx([-6 - 4 / 3, 6 + 4 / 3], abs=0.01)     # a third of a rock outside each edge
    xs = sorted(x for x, y in pts if y > 0)
    assert xs[0] == pytest.approx(-50) and xs[-1] == pytest.approx(50)
    assert max(b - a for a, b in zip(xs, xs[1:])) <= pt.ROCK_STEP * 4.0 + 1e-9


def test_rocks_and_buoys_stream_by_cell_and_the_dams_stay(monkeypatch, tmp_path):
    """Kind harbour stays loaded all trial (dams, tanks: seen from afar); harbour_near (rocks, buoys) comes and goes
    with the cells near the focus points, as the street things do."""
    import sys
    import types
    from types import SimpleNamespace

    from coupledcarla import scenery
    m = types.ModuleType("carla")
    m.Location = lambda x=0.0, y=0.0, z=0.0: SimpleNamespace(x=x, y=y, z=z)
    m.Rotation = lambda pitch=0.0, yaw=0.0, roll=0.0: SimpleNamespace(pitch=pitch, yaw=yaw, roll=roll)
    m.Transform = lambda loc, rot: SimpleNamespace(location=loc, rotation=rot)
    m.command = SimpleNamespace(SpawnActor=lambda bp, tf: SimpleNamespace(tf=tf),
                                DestroyActor=lambda a: SimpleNamespace(actor=a))
    monkeypatch.setitem(sys.modules, "carla", m)

    class Client:
        spawned, destroyed = [], 0

        def apply_batch_sync(self, cmds, _due=False):
            if cmds and hasattr(cmds[0], "tf"):
                self.spawned += [(c.tf.location.x, c.tf.location.y) for c in cmds]
            return [SimpleNamespace(actor_id=len(self.spawned) * 100 + i + 1, error="") for i in range(len(cmds))]

        def apply_batch(self, cmds):
            self.destroyed += len(cmds)

    world = SimpleNamespace(get_blueprint_library=lambda: SimpleNamespace(
        find=lambda k: SimpleNamespace(set_attribute=lambda *a: None)))
    data = {"meshes": ["/Game/Cube.Cube", "/Game/Rock.Rock"], "cell_m": 100.0,
            "items": [[0, 2000.0, 0.0, 1.0, 0.0, 1.0, "harbour"], [1, 2000.0, 10.0, 1.0, 0.0, 1.0, "harbour_near"],
                      [1, 20.0, 10.0, 1.0, 0.0, 1.0, "harbour_near"]]}
    client = Client()
    sc = scenery.Scenery(client, world, tmp_path, {"radius_m": 100.0}, lambda m: None, data=data)
    assert client.spawned == [(2000.0, 0.0)]                           # the dam at once, no rock yet
    sc.update([SimpleNamespace(x=0.0, y=0.0)])
    assert (20.0, 10.0) in client.spawned and (2000.0, 10.0) not in client.spawned
    sc.update([SimpleNamespace(x=-5000.0, y=0.0)])                    # far away: the rock goes, the dam stays
    assert client.destroyed == 1 and len(sc.loaded[("always",)]) == 1


def test_push_out_moves_a_point_to_the_edge_of_what_covers_it():
    covered = lambda x, y: abs(x) < 20 and abs(y) < 20                       # a 40 m land square
    assert pt.push_out(5.0, 0.0, 1.0, 0.0, covered) == pytest.approx((20.0, 0.0))
    assert pt.push_out(30.0, 0.0, 1.0, 0.0, covered) == (30.0, 0.0)          # on the water already: as it is
    assert pt.push_out(5.0, 0.0, 1.0, 0.0, lambda x, y: True) is None        # land all the way: left out
    pts = pt.rock_flank((0.0, 0.0, 100.0, 12.0, 0.0), 4.0, normals=True)
    assert {(round(nx), round(ny)) for *_, nx, ny in pts} == {(0, -1), (0, 1)}    # outward on each side
    assert all(y * ny > 0 for _, y, _, ny in pts)


def test_flank_rocks_on_a_land_square_go_to_its_edge(tmp_path):
    """A 15 m dam inside a 40 m land square (the tile's squares are at least 40 m): its flank rocks were buried under
    the square's grass; now they line the square's edge, where the water starts."""
    from types import SimpleNamespace

    from coupledcarla import scenery
    tile, to_carla = make_tile(tmp_path)
    added = []

    class Pl:
        def add(self, kind, mesh, x, y, yaw, scale, **kw):
            added.append((kind, mesh, x, y))

        def on_lane(self, *a):
            return False

    class Cat:
        by_name = {"SM_Rock01_A": 1, "SM_Rock02_A": 1}

        def __contains__(self, name):
            return name in ("SideWalkCube", "SM_Rock01_A", "SM_Rock02_A")

        def size(self, name):
            return (1.0, 1.0, 1.0) if name == "SideWalkCube" else (3.0, 3.0, 3.0)

    ms = SimpleNamespace(PAVING="SideWalkCube", GROUND_MESH={})
    geo = SimpleNamespace(to_carla=to_carla)
    dam = next(s for s in tile.structures(to_carla, (-900, -900, 900, 900)) if s["kind"] == "breakwater")
    x0, y0, x1, y1 = dam["poly"].bounds
    cy = (y0 + y1) / 2
    land = [(x, cy, 40.0) for x in np.arange(x0 - 20, x1 + 40, 40.0)]       # one row of squares over the dam

    def rocks(land_sq):
        added.clear()
        n = scenery.place_port_structures(tile, geo, Pl(), Cat(), ms, 0.0, 0.0, (-900, -900, 900, 900),
                                          land=land_sq, log=lambda m: None)
        return [(x, y) for k, m, x, y in added if k == scenery.HARBOUR_NEAR], n

    bare, _ = rocks(None)
    assert bare and max(abs(y - cy) for x, y in bare) < 20                   # without: inside the square
    moved, n = rocks(land)
    assert n["rocks_pushed"] > 0 and len(moved) == len(bare)
    assert min(abs(y - cy) for x, y in moved) >= 20 - 1e-6                    # all at or past its edge
    assert max(abs(y - cy) for x, y in moved) <= 21


def test_a_baked_level_gets_the_rocks_and_objects_but_no_cubes(tmp_path):
    """map.scenery.port_tile on a baked twin (map.carla_level, 2026-12-14): the level has its water and the dams in
    its own terrain, so only the dams' rubble flanks and the port objects are added, at the level's water level."""
    from types import SimpleNamespace

    from coupledcarla import scenery
    tile_dir = tmp_path / "tile"
    tile_dir.mkdir()
    _, to_carla = make_tile(tile_dir)
    (tile_dir / "port_objects.json").write_text(json.dumps({"marks": [{"id": "B1", "kind": "buoy", "x": 61000.0,
                                                                       "y": 445600.0}]}))
    (tile_dir / "port_meshes.json").write_text(json.dumps({"uses": {"B1": "SM_CCPort_Buoy_Can_Red"}}))
    from pyproj import Transformer
    to_ll = Transformer.from_crs("EPSG:28992", "EPSG:4326", always_xy=True).transform

    def to_latlon(x, y):
        lon, lat = to_ll(x + 61000.0, 446000.0 - y)
        return lat, lon
    geo = SimpleNamespace(to_carla=to_carla, to_latlon=to_latlon)
    mdir = tmp_path / "map"
    mdir.mkdir()
    (mdir / "map.xodr").write_text('<OpenDRIVE><userData code="twinWater">\n'
                                   'w0 0.4 -900,0 900,0 900,900 -900,900\nw1 3.0 0,-10 10,-10 10,-5\n'
                                   '</userData></OpenDRIVE>')
    added = []

    class Pl:
        def add(self, kind, mesh, x, y, yaw, scale, **kw):
            added.append((kind, mesh, kw.get("z")))

        def on_lane(self, *a):
            return False

    class Cat:
        by_name = {"SM_Rock01_A": 1}

        def __contains__(self, name):
            return name in ("SideWalkCube", "SM_Rock01_A", "SM_CCPort_Buoy_Can_Red")

        def size(self, name):
            return (1.0, 1.0, 1.0) if name == "SideWalkCube" else (3.0, 3.0, 3.0)

    ll = [to_latlon(-700, -700), to_latlon(700, 700)]
    mc = {"bbox": [min(p[0] for p in ll), min(p[1] for p in ll), max(p[0] for p in ll), max(p[1] for p in ll)]}
    n = scenery.place_port_on_level(mdir, {"port_tile": str(tile_dir)}, mc, geo, Pl(), Cat(),
                                    SimpleNamespace(PAVING="SideWalkCube", GROUND_MESH={}), 0.0, log=lambda m: None)
    kinds = {k for k, *_ in added}
    assert n["rocks"] > 0 and n.get("buoy") == 1 and not n.get("blocks")
    assert "harbour" not in {k for k, m, z in added if m == "SideWalkCube"} and kinds <= {scenery.HARBOUR_NEAR}
    buoy = [z for k, m, z in added if m == "SM_CCPort_Buoy_Can_Red"]
    assert buoy == [pytest.approx(0.4)]                          # the largest body's level, not the pond's 3.0


def test_port_tile_boxes_are_named_once():
    # a dict literal keeps the last of two equal keys without a word: "nieuwe_waterweg" was there twice (2026-12-18)
    import ast
    from pathlib import Path
    src = (Path(__file__).parents[1] / "tools" / "port_tile_data.py").read_text()
    for node in ast.walk(ast.parse(src)):
        if isinstance(node, ast.Dict):
            keys = [k.value for k in node.keys if isinstance(k, ast.Constant)]
            assert len(keys) == len(set(keys)), (node.lineno, sorted(k for k in set(keys) if keys.count(k) > 1))
