"""The ground under every way (coupledcarla/pathground.py): cycle paths, bus lanes and footways, not only car lanes."""
import numpy as np
import pytest

pytest.importorskip("shapely")
from coupledcarla import pathground as pg  # noqa: E402


def road(rid, y, z, kind, width=3.0, length=120.0):
    return (f'<road id="{rid}" length="{length}" junction="-1"><planView><geometry s="0" x="0" y="{y}" hdg="0" '
            f'length="{length}"><line/></geometry></planView><elevationProfile><elevation s="0" a="{z}" b="0" c="0" d="0"/>'
            f'</elevationProfile><lanes><laneSection s="0"><center><lane id="0" type="none"/></center><right><lane id="-1" '
            f'type="{kind}"><width sOffset="0" a="{width}" b="0" c="0" d="0"/></lane></right></laneSection></lanes></road>')


def town(*roads):
    return "<OpenDRIVE><header/>" + "".join(roads) + "</OpenDRIVE>"


STREET = town(road(1, 0, 5.0, "driving"), road(2, -12, 4.7, "biking"), road(3, -60, 4.0, "restricted"))


def test_a_square_goes_under_the_cycle_path_beside_the_street():
    # the square lies 0.15 m under the street, as it did: 0.15 m over the cycle path beside it
    ways = pg.lane_points(STREET)
    assert pg.under(20, 20, 40, 4.85, 0, 0, ways) == [(20, 20, 40, pytest.approx(4.55))]
    street_only = pg.lane_points(STREET, {"driving"})
    assert pg.under(20, 20, 40, 4.85, 0, 0, street_only) == [(20, 20, 40, 4.85)]      # what the build saw before


def test_a_square_far_over_a_path_is_split_and_a_tunnel_stays_closed():
    low = pg.lane_points(town(road(2, -12, 3.9, "biking")))
    got = pg.under(20, 20, 40, 5.0, 0, 0, low)
    assert len(got) > 4 and min(q[2] for q in got) == 10.0
    assert sum(q[2] ** 2 for q in got) == 1600                      # the same ground, in smaller squares
    for x, y, T, z in got:
        near = abs(y - 13.5) <= T / 2 + 2.5
        assert z == pytest.approx(3.75 if near else 5.0)
    assert pg.under(20, 20, 40, 9.0, 0, 0, low) == [(20, 20, 40, 9.0)]


def test_a_tilted_square_keeps_its_slope():
    ways = pg.lane_points(STREET)
    for x, y, T, z in pg.under(20, 20, 40, 5.0, 0.01, 0.0, ways):
        p = ways.near(x, y, T / 2)
        assert (p[:, 2] - (z + 0.01 * (p[:, 0] - x)) >= pg.CLEAR_M - 1e-6).all()


def test_a_footway_without_a_surface_of_its_own_keeps_its_ground():
    assert pg.lane_points(STREET, version="0.9.16").n < pg.lane_points(STREET, version="1.0").n
    assert len(pg.lane_points(STREET, version="1.0").near(20, 61, 3)) and \
        not len(pg.lane_points(STREET, version="0.9.16").near(20, 61, 3))


def test_an_older_map_is_put_right_once_with_what_stands_on_it():
    from coupledcarla import scenery
    cat = scenery.Catalog("1.0")
    green, tree = scenery.GRASS, next(n for n in cat.by_name if n.startswith("SM_CC_NL_Paving_40"))
    planes, items, meshes = [], [], [cat.path(green), cat.path(tree)]
    for x, y in ((20, 20), (60, 20), (20, 60)):
        z, mesh = 4.85, green if x == 20 else tree
        planes.append([x, y, 40.0, z, 0.0, 0.0])
        for (dx, dy), s in scenery.tile_cover(cat.size(mesh), 40.0):
            ix, iy, iz, yaw = cat.place(mesh, x + dx, y + dy, z, 0.0, s, 0.0, 0.0, 0.0, anchor="top")
            items.append([meshes.index(cat.path(mesh)), ix, iy, iz, yaw, s, "ground", [0.0, 0.0], [x + dx, y + dy]])
    n = len(items)
    items += [[0, 20.0, 30.0, 4.85, 0, 1, "tree"], [0, 20.0, 13.5, 4.7, 0, 1, "furniture"], [0, 30.0, 30.0, 7.0, 0, 1, "sign"],
              [0, 100.0, 100.0, 4.85, 0, 1, "tree"]]
    data = {"catalog": "1.0", "meshes": meshes, "items": items, "ground_planes": planes, "counts": {"ground": n}}
    ways = pg.lane_points(STREET)
    before = pg.hidden_share(planes, STREET)
    r = pg.fix_items(data, cat, ways)
    after = pg.hidden_share(data["ground_planes"], STREET)
    assert before[1] > 0.5 * before[0] and after[1] == 0
    assert r["lowered"] + r["split"] == 3
    left = {i[6]: i[3] for i in data["items"] if i[6] in ("furniture", "sign")}
    assert left == {"furniture": 4.7, "sign": 6.7}        # the bollard stands on the path; the sign goes with its post
    assert [i[3] for i in data["items"] if i[6] == "tree"] == [pytest.approx(4.55), 4.85]
    assert pg.fix_items(data, cat, ways)["lowered"] == 0            # once
    # the meshes lie where the planes say
    from coupledcarla.sceneryfeatures import ground_tops
    for cx, cy, *_r, top, _zx, _zy, _g in ground_tops(data, cat):
        near = [p for p in data["ground_planes"] if abs(p[0] - cx) <= p[2] / 2 and abs(p[1] - cy) <= p[2] / 2]
        assert min(abs(top - p[3]) for p in near) < 0.04


def test_no_grass_grows_on_a_bus_lane():
    from coupledcarla import streetlook

    class Placer:
        items = []

        def on_lane(self, *a):
            return False

        def add(self, *a, **k):
            self.items.append(a[2:4])
    ways = pg.lane_points(STREET)
    name = "SM_CC_Any_GrassMat_T"
    pl = Placer()
    sq = [(20.0, 60.0, 40.0, 3.9, 0.0, 0.0, (0.0, 0.0))]
    n, _ = streetlook.grass_mats(pl, {name: 1}, sq, lambda x, y: np.array([[x, y, 4.0]]), ways=ways)
    assert 0 < n < 400 and not [q for q in pl.items if 60.0 <= q[1] <= 63.0]


def test_a_house_beside_a_cutting_does_not_sink_into_it(monkeypatch):
    from shapely.geometry import box

    from coupledcarla import scenery, sceneryfeatures
    cat = scenery.Catalog("1.0")
    mesh = scenery.GRASS
    planes = [[20.0, 20.0, 40.0, 5.0, 0.0, 0.0]]
    items = []
    for (dx, dy), s in scenery.tile_cover(cat.size(mesh), 40.0):
        ix, iy, iz, yaw = cat.place(mesh, 20 + dx, 20 + dy, 5.0, 0.0, s, 0.0, 0.0, 0.0, anchor="top")
        items.append([0, ix, iy, iz, yaw, s, "ground", [0.0, 0.0], [20 + dx, 20 + dy]])
    items.append([0, 25.0, 27.0, 5.0, 0, 1, "building"])
    monkeypatch.setattr(sceneryfeatures, "footprint", lambda *_: box(20, 17, 30, 37))
    data = {"catalog": "1.0", "meshes": [cat.path(mesh)], "items": items, "ground_planes": planes, "counts": {}}
    pg.fix_items(data, cat, pg.lane_points(town(road(2, -12, 2.5, "biking"))))       # 2.5 m down, under one end of it
    assert [i[3] for i in data["items"] if i[6] == "building"] == [pytest.approx(5.0 - pg.HOUSE_SINK_M)]
