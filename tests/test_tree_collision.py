"""Trees whose collision is their crown's (tools/ue_tree_collision.py, scenery.slim_trunks, crowdpeds.scenery_props)."""
import json
import math
import sys
from pathlib import Path

import pytest

from coupledcarla import crowdpeds, scenery

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
import ue_tree_collision as T  # noqa: E402

RED_OAK = scenery._TREES_10 + "SM_QuercusRubra01_D.SM_QuercusRubra01_D"
OAK = scenery._TREES_10 + "SM_Oak01_L_D.SM_Oak01_L_D"
BOX = ("(SphereElems=,BoxElems=((Center=(X=0.000000,Y=-10.000000,Z=1626.99),X=500.0,Y=300.0,Z=3253.98,"
       "bIsGenerated=True)),SphylElems=,ConvexElems=,TaperedCapsuleElems=,LevelSetElems=)")


def test_cover_of_a_box_and_a_crown_s_hull():
    assert T.shapes(BOX) == [("box", 0.0, -0.1, 16.2699, 5.0, 3.0, 32.5398)]
    assert T.profile(BOX) == [[1.85, 0.0, -0.1, 2.5, 1.5]]                     # the same all the way up: one row
    # a hull from a point at the ground to a 10 x 10 m square 5 m up: at 1.85 m it is 3.7 m wide
    v = ",".join(f"(X={x},Y={y},Z={z})" for x, y, z in
                 ((0.0, 0.0, 0.0), (500.0, 500.0, 500.0), (500.0, -500.0, 500.0), (-500.0, 500.0, 500.0),
                  (-500.0, -500.0, 500.0)))
    hull = f"(SphereElems=,BoxElems=,SphylElems=,ConvexElems=((VertexData=({v}),ElemBox=(IsValid=True))),TaperedCapsuleElems=)"
    rows = T.profile(hull)
    assert [r[0] for r in rows] == list(T.HEIGHTS)
    assert rows[0][3] == pytest.approx(1.85, abs=0.02) and rows[1][3] == pytest.approx(3.0, abs=0.02)
    assert T.too_wide("SM_X", rows, 10.0) and not T.too_wide("SM_Cypress01", rows, 10.0)
    assert not T.too_wide("SM_X", [[1.85, 0.7, 0.0, 0.25, 0.25]], 10.0) and T.profile("(BoxElems=,)") == []


def test_a_trunk_is_measured_from_the_mesh_at_breast_height():
    ring = [(0.4 + 0.3 * math.cos(a / 5), 0.3 * math.sin(a / 5)) for a in range(32)]
    leaves = [(1.2 * math.cos(a), 1.2 * math.sin(a)) for a in range(20)]
    cx, cy, r = T.trunk(ring + leaves, 20.0)
    assert math.hypot(cx - 0.4, cy) < 0.06 and r == pytest.approx(0.3, abs=0.06)
    low = [(0.5 + 0.02 * k, 0.1 * j) for k in range(40) for j in range(-6, 7)]           # low branches on one side
    ring = [(0.31 * math.cos(a / 5), 0.31 * math.sin(a / 5)) for a in range(32)]
    cx, cy, r = T.trunk(ring + leaves + low, 30.0)
    assert math.hypot(cx, cy) < 0.08 and r == pytest.approx(0.31, abs=0.06)
    v = [(1.0, 0.0, 0.0), (1.0, 0.0, 2.0), (0.0, 1.0, 0.0)]                  # a triangle's cut at 1 m and its middle
    cut = sorted(T.slice_points(v, [0, 1, 2], (1.0, 3.0), 0.4))
    assert cut == [(0.5, 0.5), (0.75, 0.25), (1.0, 0.0)] and len(T.slice_points(v, [0, 1, 2], (1.0,))) > 15
    assert T.trunk([], 20.0) == (0.0, 0.0, pytest.approx(0.2))


def test_a_reading_that_is_no_trunk_is_not_applied():
    """SM_Ash01_B 2026-12-23: from the ends of the few faces' cuts its trunk read as 0.74 m wide, 0.78 m beside the pivot
    (a gap between leaves), which would have put an invisible wall beside the tree again."""
    assert not T.credible(0.31, -0.72, 0.74) and not T.credible(0.0, 0.0, 0.61) and not T.credible(0.31, 0.0, 0.3)
    assert T.credible(0.11, 0.0, 0.30)
    # the same trunk as it is, a triangle 0.6 m wide with leaves from 0.65 m on, read along its cuts
    tri = [(-0.12, -0.33), (0.51, 0.0), (-0.11, 0.32)]
    v = [(x, y, z) for x, y in tri for z in (0.0, 3.0)]
    faces = [i for a, b in ((0, 1), (1, 2), (2, 0)) for i in (2 * a, 2 * b, 2 * a + 1, 2 * b, 2 * b + 1, 2 * a + 1)]
    for a in range(14):                                                        # leaves: small cards standing about
        x, y = (0.8 + 0.05 * (a % 7)) * math.cos(a * 2.1), (0.8 + 0.05 * (a % 7)) * math.sin(a * 2.1)
        faces += [len(v), len(v) + 1, len(v) + 2]
        v += [(x, y, 0.5), (x + 0.1, y, 0.5), (x, y + 0.1, 1.6)]
    cx, cy, r = T.trunk(T.slice_points(v, faces, (0.7, 1.0, 1.4)), 29.6)
    assert T.credible(cx, cy, r) and math.hypot(cx - 0.09, cy) < 0.1 and 0.2 < r < 0.4


def test_no_street_tree_puts_an_invisible_wall_round_itself():
    """twin_salamanca 2026-12-23: walkers pressed into thin air 2-4 m from the trunks for up to 20 s: the half-bare
    oaks' stand-in SM_QuercusRubra01_D collides 5 x 3 m to each side of its trunk at scale 1. Every tree a build plants as
    an oak, maple, walnut or ash now spawns with a body within a pavement tree's reach."""
    cat = json.loads((ROOT / "coupledcarla" / "data" / "meshes_1.0.json").read_text())["meshes"]
    assert scenery.tree_body(RED_OAK, 0.48)[2] > 2.0
    for wide, (slim, k) in scenery.SLIM_10.items():
        assert cat[slim]["ext"][2] * k == pytest.approx(cat[wide]["ext"][2], rel=0.03)         # the tree's height kept
        assert scenery.tree_body(slim, k)[2] < 0.75 * scenery.tree_body(wide, 1.0)[2]
    thin = list(scenery.THIN_10) + [scenery._TREES_10 + "SM_Ash01_B.SM_Ash01_B"]
    items = [[i, 400.0 * a, 400.0 * b, 0.0, 0.0, 1.0, "tree"] for i in range(len(thin)) for a in range(4) for b in range(4)]
    meshes, got = scenery.slim_trunks(*scenery.full_crowns(thin, items))
    assert len(got) == len(items) and [g[1:5] for g in got] == [o[1:5] for o in items]
    for it in got:
        cx, cy, r = scenery.tree_body(meshes[it[0]], it[5])
        assert math.hypot(cx, cy) + r < 1.25, (meshes[it[0]], it[5])
    # a small one whose hull stays under TRUNK_MAX_M keeps its mesh; None (an item left out) stays
    small = [[0, 0.0, 0.0, 0.0, 0.0, 0.05, "tree"], None]
    assert scenery.slim_trunks([RED_OAK], small) == ([RED_OAK], small)


def test_the_crowd_knows_the_tree_that_is_spawned_not_the_one_listed(tmp_path):
    """The crowd took the trunk of the oak in scenery.json (0.25 m), while another tree stood there."""
    (tmp_path / "scenery.json").write_text(json.dumps({"meshes": [OAK], "items": [
        [0, 162.15, 194.86, 785.72, 90.0, 1.0, "tree"]]}))
    (x, y, r), = crowdpeds.scenery_props(tmp_path)
    meshes, items = scenery.slim_trunks(*scenery.full_crowns([OAK], [[0, 162.15, 194.86, 785.72, 90.0, 1.0, "tree"]]))
    cx, cy, want = scenery.tree_body(meshes[items[0][0]], items[0][5])
    assert r == pytest.approx(want) and 0.4 < r < 1.0
    assert (x, y) == (pytest.approx(162.15 - cy), pytest.approx(194.86 + cx))             # turned with the tree


def test_the_table_finds_a_body_wider_than_the_mesh_and_reads_a_turned_box():
    text = ("(SphereElems=,BoxElems=((Center=(X=0.0,Y=0.0,Z=100.0),Rotation=(Pitch=0.0,Yaw=90.0,Roll=0.0),X=400.0,"
            "Y=40.0,Z=200.0)),SphylElems=,ConvexElems=,TaperedCapsuleElems=)")
    body = T.cover(T.solids(text), 1.8, 0.3)
    assert body == pytest.approx((0.0, 0.0, 0.2, 2.0), abs=1e-6)
    verts = [(-0.2, -0.5, 0.0), (0.2, -0.5, 0.0), (0.0, 0.5, 2.0), (3.0, 3.0, 2.5), (4.0, 3.0, 2.5), (3.0, 4.0, 2.5)]
    mesh = T.seen(verts, [0, 1, 2, 3, 4, 5], 0.3, 1.8)               # (the roof above head height does not count)
    assert mesh[3] == pytest.approx(0.375) and mesh[1] == pytest.approx(0.025)
    assert T.excess(body, mesh) == pytest.approx(2.0 + 0.025 - 0.375)
    assert T.seen(verts, [3, 4, 5], 0.3, 1.8) is None


class _Solid:
    """A server whose rays meet a tree's body: (cx, cy, half x, half y[, from z, to z]) per mesh (m)."""

    def __init__(self, bodies, rays=True, ready=0):
        import types
        self.bodies, self.rays, self.trees, self.spawned = bodies, rays, [], 0
        self.ticks, self.ready, self.up = 0, ready, []          # ready: ticks until a new tree has a body
        self.get_settings = lambda: types.SimpleNamespace(synchronous_mode=True)

    def tick(self):
        self.ticks += 1

    def get_blueprint_library(self):
        import types
        prop = types.SimpleNamespace(id="static.prop.mesh", at={})
        prop.set_attribute = prop.at.__setitem__
        return types.SimpleNamespace(find=lambda _n: prop)

    def try_spawn_actor(self, bp, tf):
        import types
        self.spawned += 1
        self.up.append(tf.location.z)
        cx, cy, hx, hy, *zs = self.bodies[bp.at["mesh_path"]]
        lo, hi = zs or (0.0, 99.0)
        self.trees.append((tf.location.x + cx, tf.location.y + cy, hx, hy, tf.location.z + lo, tf.location.z + hi))
        return types.SimpleNamespace(destroy=self.trees.pop)

    def cast_ray(self, a, b):
        import types
        out = []
        for cx, cy, hx, hy, zlo, zhi in self.trees if self.rays and self.ticks >= self.ready else ():
            t0, t1 = (0.0, 1.0) if zlo <= a.z <= zhi else (2.0, 1.0)
            for p, d, lo, hi in ((a.x, b.x - a.x, cx - hx, cx + hx), (a.y, b.y - a.y, cy - hy, cy + hy)):
                if abs(d) < 1e-9:
                    if not lo <= p <= hi:
                        t0 = 2.0
                    continue
                u, v = sorted(((lo - p) / d, (hi - p) / d))
                t0, t1 = max(t0, u), min(t1, v)
            if t0 <= t1:
                out.append(types.SimpleNamespace(location=types.SimpleNamespace(
                    x=a.x + t0 * (b.x - a.x), y=a.y + t0 * (b.y - a.y), z=a.z)))
        return out


def test_the_trees_real_bodies_are_measured_on_the_server(monkeypatch):
    """A package with trunk-sized bodies (pkg56 on) keeps the oak species; an older one gets the slim stand-ins, and so
    does a server that gives no answer: a wrong "narrow" would bring the invisible walls back."""
    import copy
    import types
    carla = types.ModuleType("carla")
    carla.Location = lambda x=0.0, y=0.0, z=0.0: types.SimpleNamespace(x=x, y=y, z=z)
    carla.Transform = lambda location=None, rotation=None: types.SimpleNamespace(location=location)
    monkeypatch.setitem(sys.modules, "carla", carla)
    monkeypatch.setattr(scenery.time, "sleep", lambda _s: None)
    scenery.tree_body(RED_OAK)
    table = copy.deepcopy(scenery._TREE_COLLISION)
    items = [[0, 10.0, 20.0, 0.0, 0.0, 1.0, "tree"], [0, 30.0, 20.0, 0.0, 0.0, 0.5, "tree"]]
    for body, rays, kept in (((0.1, -0.1, 0.45, 0.45), True, True), ((0.12, -0.23, 5.19, 2.87), True, False),
                             ((0.1, -0.1, 0.45, 0.45, 0.0, 4.2), True, True),       # lower than the highest rays
                             ((0.0, 0.0, 2.0, 2.0, 0.0, 1.4), True, False),         # wide at the foot alone
                             ((0.1, -0.1, 0.45, 0.45), False, False)):
        monkeypatch.setattr(scenery, "_TREE_COLLISION", copy.deepcopy(table))
        monkeypatch.setattr(scenery, "_PROBED", set())
        world = _Solid({RED_OAK: body}, rays)
        meshes, got = scenery.trial_trees([RED_OAK], items, world)
        assert ([meshes[it[0]] for it in got] == [RED_OAK] * 2) == kept and not world.trees
        if rays:
            x, y, r = scenery.tree_body(RED_OAK, 1.0)
            assert (x, y) == pytest.approx(body[:2], abs=0.13) and r == pytest.approx(max(body[2:4]), abs=0.45)
        n = world.spawned
        scenery.trial_trees([RED_OAK], items, world)                       # once per process
        assert world.spawned == n
    # an editor that still builds the mesh: no body for some ticks (0 of 8 measured on SalamancaPlaza, 2026-12-23), on a
    # map 1500 m up
    monkeypatch.setattr(scenery.time, "sleep", lambda _s: None)
    for ready, kept in ((3, True), (10 ** 6, False)):
        monkeypatch.setattr(scenery, "_TREE_COLLISION", copy.deepcopy(table))
        monkeypatch.setattr(scenery, "_PROBED", set())
        world, said = _Solid({RED_OAK: (0.1, -0.1, 0.45, 0.45)}, True, ready), []
        high = [it[:3] + [1520.0] + it[4:] for it in items]
        meshes, got = scenery.trial_trees([RED_OAK], high, world, said.append)
        assert ([meshes[it[0]] for it in got] == [RED_OAK] * 2) == kept and not world.trees
        assert world.ticks == min(ready, scenery.PROBE_TICKS) and world.up[0] > 2000.0
        assert ("taken as wide: SM_QuercusRubra01_D" in said[-1]) != kept
