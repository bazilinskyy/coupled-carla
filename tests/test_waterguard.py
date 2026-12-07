"""Walkers out of the water (waterguard.py): the point test, where the water comes from, the crowd's kerbs beside and
over a canal (crowdpeds.clean_kerbs) and CARLA's AI walkers on a navigation mesh that covers a canal bed
(towns.NavWalkers). No CARLA, no SUMO."""
import json
import sys
import types

import pytest

from coupledcarla import crowdpeds as cp
from coupledcarla import waterguard as wg

from test_crowdpeds import _Edge, _Lane, _Net

# a canal 20 m wide (CARLA y 10..30) with an island (x 40..50, y 15..25), level -1.0; a pond at level 2.0
CANAL = {"level": -1.0, "rings": [[[0, 10], [100, 10], [100, 30], [0, 30]],
                                  [[40, 15], [50, 15], [50, 25], [40, 25]]]}
POND = {"level": 2.0, "rings": [[[200, 200], [220, 200], [220, 220], [200, 220]]]}


def test_point_test_outlines_islands_and_heights():
    w = wg.Water([CANAL, POND])
    assert len(w) == 2
    assert w.level_at(20, 20) == -1.0 and w.level_at(210, 210) == 2.0
    assert w.level_at(45, 20) is None               # the island
    assert w.level_at(20, 5) is None and w.level_at(-5, 20) is None and w.level_at(150, 150) is None
    assert w.wet(20, 20) and not w.wet(45, 20)       # no height: the outline alone
    assert w.wet(20, 20, z=-2.5)                     # on the bed
    assert w.wet(20, 20, z=-0.8)                     # the shore just over the surface
    assert not w.wet(20, 20, z=4.0)                  # a bridge deck over the canal
    assert not w.wet(20, 20, z=-1.0 + wg.WET_ABOVE_M)


def test_bodies_without_rings_or_level_are_no_water():
    assert wg.of_bodies([]) is None
    assert wg.of_bodies([{"level": 0.0, "rings": [[[0, 0], [1, 1]]]}]) is None     # a ring needs 3 points
    assert wg.of_bodies([{"rings": [[[0, 0], [1, 0], [1, 1]]]}]) is None            # no level
    assert wg.kerb_test(None) is None


def test_water_from_the_scenery_then_the_level_opendrive(tmp_path):
    assert wg.of_mapdir(tmp_path) is None and wg.of_mapdir(None) is None
    (tmp_path / "map.xodr").write_text('<OpenDRIVE>\n<userData code="twinWater">\n'
                                       'canal_1 -1.0 0,10 100,10 100,30 0,30\n</userData>\n</OpenDRIVE>\n')
    w = wg.of_mapdir(tmp_path)          # no scenery.json: map.xodr's twinWater
    assert w is not None and w.level_at(20, 20) == -1.0
    (tmp_path / "scenery.json").write_text(json.dumps({"water": [POND]}))
    w = wg.of_mapdir(tmp_path)          # scenery.json "water" first
    assert w.level_at(210, 210) == 2.0 and w.level_at(20, 20) is None


def test_water_of_a_running_level():
    xodr = '<OpenDRIVE><userData code="twinWater">\npond_1 2.0 200,200 220,200 220,220 200,220\n</userData></OpenDRIVE>'
    world = types.SimpleNamespace(get_map=lambda: types.SimpleNamespace(to_opendrive=lambda: xodr))
    assert wg.of_world(world).level_at(210, 210) == 2.0
    bare = types.SimpleNamespace(get_map=lambda: types.SimpleNamespace(to_opendrive=lambda: "<OpenDRIVE/>"))
    assert wg.of_world(bare) is None


def test_the_map_folder_first_then_the_level(tmp_path):
    asked = []

    def opendrive():
        asked.append(1)
        return '<OpenDRIVE><userData code="twinWater">\npond_1 2.0 200,200 220,200 220,220 200,220\n</userData></OpenDRIVE>'
    world = types.SimpleNamespace(get_map=lambda: types.SimpleNamespace(to_opendrive=opendrive))
    (tmp_path / "scenery.json").write_text(json.dumps({"water": [CANAL]}))
    assert wg.of_world(world, tmp_path).level_at(20, 20) == -1.0 and not asked     # no 19 MB OpenDRIVE fetched
    assert wg.of_world(world, tmp_path / "none").level_at(210, 210) == 2.0 and asked


def test_kerb_test_takes_net_coordinates():
    wet = wg.kerb_test(wg.Water([CANAL]))
    assert wet(20, -20) and not wet(20, 20)          # net y = -CARLA y


def _street():
    east = _Edge("7", [_Lane([(0, -1.6), (100, -1.6)])])
    west = _Edge("-7", [_Lane([(100, 1.6), (0, 1.6)])])
    return _Net([east, west])                         # kerbs at net y -4.7 and +4.7


def _north(s):
    return max((0, 1), key=lambda k: s.sides[k][len(s.sides[k]) // 2][1])


def test_a_kerb_over_a_quay_edge_moves_to_the_road():
    st = {}
    segs = cp.kerb_segments(_street(), water=lambda x, y: y > 4.5, stats=st)
    assert len(segs) == 1
    s = segs[0]
    k = _north(s)
    assert all(p[1] == pytest.approx(4.2) for p in s.sides[k]) and s.walkable == [True, True]
    assert st["wet"] == len(s.sides[k]) == st["moved"] and not st.get("bridge")


def test_a_kerb_with_no_dry_room_before_the_lanes_is_no_kerb():
    segs = cp.kerb_segments(_street(), water=lambda x, y: y > 3.9)       # the water reaches 0.7 m off the lane
    k = _north(segs[0])
    assert not segs[0].walkable[k] and segs[0].walkable[1 - k]
    att = cp.attraction(segs, [])
    assert sum(att[0][k]) == 0                        # nobody starts there


def test_kerbs_on_a_bridge_stay():
    st = {}
    segs = cp.kerb_segments(_street(), water=lambda x, y: 40 <= x <= 60, stats=st)     # the river under the street
    assert len(segs) == 1 and segs[0].walkable == [True, True] and segs[0].n == 41
    assert st["bridge"] == st["wet"] > 0


def test_wet_samples_inside_a_kerb_cut_the_segment():
    """A basin reaching up to the lanes for 20 m of a quay road: the north kerb is walkable either side of it, but no
    walker walks over it: the segment splits in two and neither piece has a sample in the water."""
    water = lambda x, y: 40 <= x <= 60 and y > 3.9      # noqa: E731
    st = {}
    segs = cp.kerb_segments(_street(), water=water, stats=st)
    assert len(segs) == 2 and st["wet_left"] == 9
    for s in segs:
        k = _north(s)
        assert s.walkable[k] and not any(water(x, y) for x, y in s.sides[k])
    for s in segs:                       # the ends at the cut meet no junction; the street's own ends keep theirs
        for end, i in ((0, 0), (1, -1)):
            if abs(s.sides[0][i][0] - 50.0) < 15.0:
                assert s.junction[end] is False
    assert sorted(j for s in segs for j in s.junction) == [False, False, False, True]
    # without water: one segment as before
    assert len(cp.kerb_segments(_street())) == 1


def test_water_of_a_map_folder(tmp_path):
    assert cp.water_of(tmp_path) is None
    (tmp_path / "scenery.json").write_text(json.dumps({"water": [CANAL]}))
    wet = cp.water_of(tmp_path)
    assert wet(20, -20) and not wet(45, -20)


class _Loc:
    def __init__(self, x, y, z):
        self.x, self.y, self.z = x, y, z

    def __add__(self, o):
        return _Loc(self.x + o.x, self.y + o.y, self.z + o.z)


class _Ctl:
    def __init__(self):
        self.dest, self.started = None, False

    def start(self):
        self.started = True

    def go_to_location(self, loc):
        self.dest = loc

    def set_max_speed(self, v):
        self.speed = v


class _Walker:
    def __init__(self, i, loc):
        self.id, self.loc = i, loc

    def get_location(self):
        return self.loc

    def get_velocity(self):
        return types.SimpleNamespace(x=1.0, y=0.0, z=0.0)


class _BP:
    def has_attribute(self, k):
        return False


class _NavWorld:
    """A level whose navigation mesh covers the canal bed: every other point is on the bed."""

    def __init__(self, points):
        self.points, self.i, self.spawned = points, 0, []
        self.walkers = {}

    def get_random_location_from_navigation(self):
        p = self.points[self.i % len(self.points)]
        self.i += 1
        return _Loc(*p)

    def get_blueprint_library(self):
        lib = types.SimpleNamespace(filter=lambda pat: [_BP()], find=lambda name: _BP())
        return lib

    def set_pedestrians_seed(self, s):
        pass

    def set_pedestrians_cross_factor(self, f):
        pass

    def get_actors(self, ids):
        return [self.walkers[i] for i in ids]

    def spawn_actor(self, bp, tf, attach_to=None):
        return _Ctl()

    def get_map(self):
        xodr = '<OpenDRIVE><userData code="twinWater">\ncanal_1 -1.0 0,10 100,10 100,30 0,30\n</userData></OpenDRIVE>'
        return types.SimpleNamespace(to_opendrive=lambda: xodr)


class _Client:
    def __init__(self, world):
        self.world = world

    def apply_batch_sync(self, cmds):
        out = []
        for c in cmds:
            i = 100 + len(self.world.walkers)
            self.world.walkers[i] = _Walker(i, c.transform.location)
            out.append(types.SimpleNamespace(actor_id=i, error=""))
        return out


@pytest.fixture
def fake_carla(monkeypatch):
    fake = types.ModuleType("carla")
    fake.Location = lambda x=0.0, y=0.0, z=0.0: _Loc(x, y, z)
    fake.Transform = lambda loc=None, rot=None: types.SimpleNamespace(location=loc)
    fake.command = types.SimpleNamespace(SpawnActor=lambda bp, tf: types.SimpleNamespace(transform=tf))
    fake.LaneType = types.SimpleNamespace(Driving=1)
    monkeypatch.setitem(sys.modules, "carla", fake)
    from coupledcarla import walkerlooks
    monkeypatch.setattr(walkerlooks, "allowed", lambda bps: bps)
    monkeypatch.setattr(walkerlooks, "choose_blueprint", lambda lib, rng, bps, **k: _BP())
    return fake


def test_ai_walkers_spawn_and_go_only_on_dry_navigation_points(fake_carla):
    from coupledcarla import towns
    dry, bed, bridge = (20.0, 5.0, 0.1), (20.0, 20.0, -2.4), (60.0, 20.0, 4.5)
    world = _NavWorld([bed, dry, bed, bridge])
    logs = []
    nav = towns.NavWalkers(_Client(world), world, {"count": 4, "radius_m": 0}, [], logs.append)
    assert len(nav.walkers) == 4 and nav.wet["spawn"] >= 4
    assert all(w.loc.z > 0 for w in nav.walkers)              # spawned on the land and the bridge only
    assert any("in the water left out" in m for m in logs)
    nav.start()
    nav.go()
    assert all(c.started and c.dest is not None and c.dest.z > 0 for c in nav.controllers)
    # a walker that the old mesh took onto the bed gets another destination once, at the next check
    nav.walkers[0].loc = _Loc(20.0, 20.0, -2.4 + 0.9)
    nav.controllers[0].dest = None
    cmap = types.SimpleNamespace(get_waypoint=lambda *a, **k: None)
    nav.step(1.0, cmap)
    assert nav.controllers[0].dest is not None and nav.controllers[0].dest.z > 0 and nav.wet["walked_in"] == 1
    nav.controllers[0].dest = None
    nav.step(2.0, cmap)                                        # still there: not sent again every check
    assert nav.controllers[0].dest is None and nav.wet["walked_in"] == 1


def test_ai_walkers_without_water_take_every_point(fake_carla):
    from coupledcarla import towns
    world = _NavWorld([(20.0, 20.0, -2.4)])
    nav = towns.NavWalkers(_Client(world), world, {"count": 2, "radius_m": 0}, [], lambda m: None, water=None)
    assert len(nav.walkers) == 2 and nav.wet["spawn"] == 0


def test_dry_location_gives_up_after_its_tries():
    w = wg.Water([CANAL])
    pts = iter([_Loc(20, 20, -2.0)] * 30)
    assert wg.dry_location(None, w, tries=5, sample=lambda: next(pts)) is None
    assert wg.dry_location(None, w, sample=lambda: None) is None
    assert wg.dry_location(None, None, sample=lambda: _Loc(20, 20, -2.0)).z == -2.0
