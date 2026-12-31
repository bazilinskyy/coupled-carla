"""Water on CARLA 1.0 (placement.py): the scenery's water bodies sent with the OpenDRIVE as <userData>, which
unreal/patches/OpenDriveGenerator_WaterTerrain.patch reads to lower CARLA's generated terrain under them."""
from coupledcarla import placement

SQUARE = [[-500.0, -500.0], [1500.0, -500.0], [1500.0, 1500.0], [-500.0, 1500.0], [-500.0, -500.0]]
ISLAND = [[100.0, -50.0], [300.0, -50.0], [300.0, 50.0], [100.0, 50.0], [100.0, -50.0]]
XODR = '<?xml version="1.0"?>\n<OpenDRIVE>\n<header/>\n</OpenDRIVE>\n'


def test_water_userdata_in_the_opendrive():
    water = [{"level": 1.1, "rings": [SQUARE, ISLAND]}, {"level": 4.6, "rings": [SQUARE[:4] + SQUARE[:1]]}]
    out, n = placement.carla_xodr(XODR, keep_lights=True, water=water)
    assert n == 0 and out.index('<userData code="coupledcarla.water">') < out.index("</OpenDRIVE>")
    lines = out.split('<userData code="coupledcarla.water">')[1].split("</userData>")[0].strip().splitlines()
    assert len(lines) == 3
    assert lines[0].startswith("0 1.100 -500.0,-500.0 1500.0,-500.0") and lines[1].startswith("0 1.100 100.0,-50.0")
    assert lines[2].startswith("1 4.600 ")                         # the body's index, then its level


def test_no_water_leaves_the_opendrive_alone():
    assert placement.carla_xodr(XODR, keep_lights=True)[0] == XODR
    assert placement.with_water(XODR, [{"level": 1.0, "rings": [[[0, 0], [1, 1]]]}]) == XODR      # too few points
    assert placement.with_water("<not-opendrive/>", [{"level": 1.0, "rings": [SQUARE]}]) == "<not-opendrive/>"


def test_water_stays_loaded_all_trial(monkeypatch, tmp_path):
    """The water is spawned at the start and kept, whatever the participants' distance: streamed by cell, the river
    beyond radius_m was left bare and ships sailed over the grey ground slab (Hoek van Holland, 2026-11-30)."""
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
        spawned = []

        def apply_batch_sync(self, cmds, _due=False):
            if cmds and hasattr(cmds[0], "tf"):
                self.spawned += [(c.tf.location.x, c.tf.location.y) for c in cmds]
            return [SimpleNamespace(actor_id=len(self.spawned) * 100 + i + 1, error="") for i in range(len(cmds))]

    world = SimpleNamespace(get_blueprint_library=lambda: SimpleNamespace(
        find=lambda k: SimpleNamespace(set_attribute=lambda *a: None)))
    data = {"meshes": ["/Game/Lake.Lake", "/Game/Tree.Tree"], "cell_m": 100.0,
            "items": [[0, 2000.0, 0.0, 1.0, 0.0, 0.4, "water"], [1, 2000.0, 50.0, 1.0, 0.0, 1.0, "tree"],
                      [0, 10.0, 0.0, 1.0, 0.0, 0.4, "water"]]}
    client = Client()
    sc = scenery.Scenery(client, world, tmp_path, {"radius_m": 100.0}, lambda m: None, data=data)
    assert sorted(client.spawned) == [(10.0, 0.0), (2000.0, 0.0)]      # both water tiles at once, not the far tree
    sc.update([SimpleNamespace(x=0.0, y=0.0)])
    sc.update([SimpleNamespace(x=-5000.0, y=0.0)])                    # far from everything: the water stays
    assert ("always",) in sc.loaded and len(sc.loaded[("always",)]) == 2


def test_water_goes_on_beyond_the_map_edge():
    """A water body that reaches the map's edge goes on straight out (scenery.water_beyond_edge); land at the edge
    does not; nothing inside the map or farther than the reach."""
    from shapely.geometry import box

    from coupledcarla import scenery
    river = box(-100.0, 400.0, 1100.0, 600.0)          # crosses the map (0..1000 square) from west to east
    lake = box(300.0, 100.0, 400.0, 200.0)             # inside, away from the edges
    sq = scenery.water_beyond_edge([river, lake], 0.0, 0.0, 1000.0, 1000.0, reach=700.0, size=100.0)
    xs = {round(x) for x, y, k in sq}
    assert sq and all(k == 0 for _, _, k in sq)                         # only the river, never the lake
    assert all(400 <= y <= 600 for _, y, _ in sq)                       # straight out: the river's width
    assert min(xs) == -650 and max(xs) == 1650                          # out to the reach on both sides
    assert all(x < 0 or x > 1000 for x, _, _ in sq)                     # nothing inside the map
    assert scenery.water_beyond_edge([lake], 0.0, 0.0, 1000.0, 1000.0) == []


def test_the_ground_to_the_horizon_lies_under_the_maps_water():
    """The 20 km slab's top was a fixed -0.45 m: over the harbour of Copenhagen, whose water lies at -1.0 m."""
    from coupledcarla import placement
    def body(level, side):
        return {"level": level, "rings": [[[0, 0], [side, 0], [side, side], [0, side]]]}
    assert placement.slab_top(None) == placement.slab_top([]) == -0.45
    assert placement.slab_top([body(2.9, 500), body(0.0, 500)]) == -0.45          # as before
    assert abs(placement.slab_top([body(0.0, 500), body(-1.0, 500)]) + 1.45) < 1e-9
    assert placement.slab_top([body(-8.0, 20)]) == -0.45                          # a pond in a pit
