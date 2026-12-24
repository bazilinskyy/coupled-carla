"""Crowns that clear the road and paths under them (coupledcarla/treecrowns.py, tools/ue_tree_crowns.py)."""
import importlib.util
import json
from pathlib import Path

import numpy as np
import pytest

from coupledcarla import crowdpeds, scenery, treecrowns as tc

ROOT = Path(__file__).resolve().parents[1]
T = scenery._TREES_10
SASS, OAK, BUSH = (T + f"{n}.{n}" for n in ("SM_Sassafras01_C", "SM_QuercusRubra01_A", "SM_QuercusRubra01_C"))


def box(x0, y0, x1, y1):
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


def scale(mesh, height):
    return round(height / tc.crowns()[mesh.rsplit(".", 1)[-1]][1], 3)


def low(meshes, it, ground):
    name = meshes[it[0]].rsplit(".", 1)[-1]
    need, _house = tc._around(ground, it[1], it[2])
    return tc.low_area(tc._turned(tc.low_profile(name, tc.crowns()[name][1] * it[5]), it[4]), need)


def test_every_mesh_that_may_be_planted_is_measured_and_used_by_the_scenery():
    cat = json.loads((ROOT / "coupledcarla" / "data" / "meshes_1.0.json").read_text())["meshes"]
    for names in tc.KINDS.values():
        for n in names:
            path, h, reach = tc.crowns()[n]
            assert path in cat and reach.shape == (80, tc.TURNS) and h > 1.0
    # leaves to the foot are read as such: the ash and the bush-like oak; the white ash is the high one
    assert tc.low_profile("SM_Ash01_A", 8.0)[:, 1].min() < 0.5
    assert tc.low_profile("SM_WhiteAsh02_A", 8.0)[np.isfinite(tc.low_profile("SM_WhiteAsh02_A", 8.0))].min() > 2.5


def test_a_low_tree_over_a_footway_becomes_one_that_clears_it():
    g = tc.paint([], [box(-20, -20, 20, 20)])
    items = [[0, 0.0, 0.0, 1.5, 40.0, scale(SASS, 9.0), "tree", 7], None, [1, 1.0, 1.0, 0.0, 0.0, 1.0, "bench"]]
    st = {}
    meshes, got = tc.clear([SASS, "/Game/X.X"], items, g, stats=st)
    assert low([SASS], items[0], g) > 5 and low(meshes, got[0], g) <= tc.LOW_AREA_M2
    assert got[0][1:4] == items[0][1:4] and got[0][6:] == ["tree", 7] and got[1:] == items[1:]
    name = meshes[got[0][0]].rsplit(".", 1)[-1]
    assert tc.crowns()[name][1] * got[0][5] == pytest.approx(9.0, rel=0.01)                   # the height stays
    assert (st["trees"], st["low"], st["still_low"]) == (1, 1, 0)


def test_a_tree_in_the_grass_keeps_its_branches():
    items = [[0, 0.0, 0.0, 0.0, 0.0, 0.7, "tree"]]
    g = tc.paint([box(30, -5, 60, 5)], [])
    assert tc.clear([SASS], items, g) == ([SASS], items)
    assert tc.clear([SASS], items, None) == ([SASS], items)                                   # no map.xodr


def test_a_road_wants_more_than_a_path_and_a_low_side_turns_away():
    road, path = tc.paint([box(2, -20, 9, 20)], []), tc.paint([], [box(2, -20, 9, 20)])
    assert road.need(5.0, 0.0) == 4.5 and path.need(5.0, 0.0) == 2.5 and road.need(-5.0, 0.0) == 0
    assert float(road.need(900.0, 0.0)) == 0
    for h in (9.0, 12.0, 15.0):
        for m in (SASS, OAK):
            it = [0, 0.0, 0.0, 0.0, 0.0, scale(m, h), "tree"]
            for g in (road, path):
                meshes, (got,) = tc.clear([m], [it], g)
                assert low(meshes, got, g) <= max(tc.LOW_AREA_M2, low([m], it, g))


def test_its_own_species_first_then_what_stands_beside_it():
    g = tc.paint([], [box(-200, -200, 200, 200)])
    items = [[0, 10.0 + 8 * k, 10.0, 0.0, 30.0 * k, scale(OAK, 9.0), "tree"] for k in range(8)]
    meshes, got = tc.clear([OAK], items, g)
    assert len({it[0] for it in got}) == 1                              # one species in the street
    WA = T + "SM_WhiteAsh01_A.SM_WhiteAsh01_A"
    meshes, (it,) = tc.clear([WA], [[0, 0.0, 0.0, 0.0, 0.0, scale(WA, 9.0), "tree"]], g)
    assert tc.species(meshes[it[0]].rsplit(".", 1)[-1]) == "WhiteAsh"


def test_the_bush_like_oak_and_other_kinds():
    g = tc.paint([], [box(-20, -20, 20, 20)])
    meshes, (it,) = tc.clear([BUSH], [[0, 0.0, 0.0, 0.0, 0.0, scale(BUSH, 7.0), "tree"]], g)
    assert meshes[it[0]] != BUSH
    assert not any("QuercusRubra01_C" in n for v in tc.KINDS.values() for n in v)              # never planted
    maple = T + "SM_JapaneseMaple01_A.SM_JapaneseMaple01_A"
    meshes, (it,) = tc.clear([maple], [[0, 0.0, 0.0, 0.0, 0.0, scale(maple, 8.0), "tree"]], g)
    assert "JapaneseMaple" in meshes[it[0]]                             # autumn colours stay autumn colours
    palm = T + "SM_PalmTree01_A.SM_PalmTree01_A"
    old = "/Game/Carla/Static/Vegetation/Trees/SM_Beech.SM_Beech"        # CARLA 0.9.16
    for m in (palm, old):
        assert tc.clear([m], [[0, 0.0, 0.0, 0.0, 0.0, 0.5, "tree"]], g)[0] == [m]


def test_no_stand_in_with_an_invisible_wall_and_none_farther_into_a_house():
    ways = [box(-20, -20, 20, 20)]
    it = [0, 0.0, 0.0, 0.0, 0.0, scale(SASS, 9.0), "tree"]
    meshes, (got,) = tc.clear([SASS], [it], tc.paint([], ways), fits=lambda name, h: False)
    assert meshes[got[0]] == SASS                                       # at most turned
    g = tc.paint([], ways, [box(2.0, -20, 20, 20), box(-20, -20, -2.0, 20)])
    meshes, (got,) = tc.clear([SASS], [it], g)
    _need, house = tc._around(g, 0.0, 0.0)

    def inside(ms, i):
        n = ms[i[0]].rsplit(".", 1)[-1]
        return tc.house_area(tc._turned(tc.low_profile(n, tc.crowns()[n][1] * i[5]), i[4]), house)
    assert house.any() and inside(meshes, got) <= inside([SASS], it) + tc.HOUSE_M2


def test_the_trial_and_its_crowd_see_the_same_tree(tmp_path, monkeypatch):
    items = [[0, 0.0, 0.0, 0.0, 0.0, scale(SASS, 9.0), "tree"]]
    (tmp_path / "scenery.json").write_text(json.dumps({"meshes": [SASS], "items": items}))
    monkeypatch.setitem(tc._GROUND, str(tmp_path), tc.paint([], [box(-20, -20, 20, 20)]))
    said = []
    meshes, (got,) = scenery.trial_trees([SASS], items, None, said.append, tmp_path)
    assert meshes[got[0]] != SASS and any("1 of 1 trees hung under" in s for s in said)
    (x, y, r), = crowdpeds.scenery_props(tmp_path)
    cx, cy, want = scenery.tree_body(meshes[got[0]], got[5]) or (0.0, 0.0, r)
    assert r == pytest.approx(max(want, crowdpeds.POLE_KINDS["tree"] * max(got[5], 0.5)))
    assert scenery.trial_trees([SASS], items) == ([SASS], items)                               # no map: as listed


def test_the_stand_ins_bodies_are_measured_too(monkeypatch, tmp_path):
    asked = []
    monkeypatch.setattr(scenery, "measure_trees", lambda world, meshes, log=None, top=0.0: asked.extend(meshes))
    items = [[0, 0.0, 0.0, 0.0, 0.0, 0.7, "tree"]]
    monkeypatch.setitem(tc._GROUND, str(tmp_path), None)
    scenery.trial_trees([SASS], items, object(), None, tmp_path)
    assert asked[0] == SASS and T + "SM_WhiteAsh02_A.SM_WhiteAsh02_A" in asked and len(asked) == len(set(asked))
    assert not any("Pine" in m or "JapaneseMaple" in m for m in asked)


def test_the_ground_comes_from_the_maps_roads_and_a_broken_one_changes_nothing(tmp_path):
    lane = ('<lane id="{}" type="{}"><width sOffset="0" a="{}" b="0" c="0" d="0"/></lane>')
    (tmp_path / "map.xodr").write_text(
        '<OpenDRIVE><road id="1" length="40" junction="-1"><planView><geometry s="0" x="0" y="0" hdg="0" length="40">'
        '<line/></geometry></planView><lanes><laneSection s="0"><center><lane id="0" type="none"/></center><right>'
        + lane.format(-1, "driving", 3) + lane.format(-2, "sidewalk", 2)
        + '</right></laneSection></lanes></road></OpenDRIVE>')
    g = tc.of_mapdir(tmp_path)
    assert [float(g.need(20.0, y)) for y in (1.5, 4.0, 8.0)] == [4.5, 2.5, 0.0]                # CARLA's y: right is +
    assert tc.of_mapdir(tmp_path) is g
    said = []
    (tmp_path / "b").mkdir()
    assert tc.of_mapdir(tmp_path / "b", said.append) is None and "left as they are" in said[0]


def test_the_measure_of_a_mesh():
    spec = importlib.util.spec_from_file_location("ue_tree_crowns", ROOT / "tools" / "ue_tree_crowns.py")
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    got = m.reach([([(0, 0, 0), (0.1, 0, 0), (0, 0.1, 0.5), (0, 3, 4), (0.2, 3, 4), (0, 2.5, 4.5)], [0, 1, 2, 3, 4, 5])], 10.0)
    assert got[0][0] == 0.1 and max(got[20]) == 0 and got[40][6] == 3.0 and got[40][12] == 0
