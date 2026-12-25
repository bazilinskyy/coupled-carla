"""Trees that look like copies of a neighbour: the measure (coupledcarla/treeclones.py) and the choice against it
(scenery.TreePicker)."""
import zlib

import pytest

from coupledcarla import scenery, treeclimate, treeclones


@pytest.fixture(autouse=True)
def dutch_winter():
    scenery._CLIMATE[0] = treeclimate.Climate(4.0, 51.4, "test")
    yield
    scenery._CLIMATE[0] = None


def test_a_clone_is_the_same_mesh_size_and_turn_close_by():
    a = (0.0, 0.0, "oak", 1.0, 10.0)
    assert treeclones.clone_share([]) == 0.0 and treeclones.clone_share([a]) == 0.0
    assert treeclones.clone_share([a, (8.0, 0.0, "oak", 1.04, 355.0)]) == 1.0      # turns compare round the circle
    for other in ((16.0, 0.0, "oak", 1.0, 10.0), (8.0, 0.0, "ash", 1.0, 10.0),
                  (8.0, 0.0, "oak", 1.06, 10.0), (8.0, 0.0, "oak", 1.0, 26.0)):
        assert treeclones.clone_share([a, other]) == 0.0
    assert treeclones.clone_share([a, a, (100.0, 0.0, "oak", 1.0, 10.0)]) == pytest.approx(2 / 3)
    assert treeclones.clone_share([(-1.0, -1.0) + a[2:], (13.0, -1.0) + a[2:]]) == 1.0     # across grid cells


def row(cat, fam, height, vary, n=60, step=7.0):
    picker = scenery.TreePicker(cat)
    return [(step * k, picker.pick(fam, height, 5000 + k, step * k, 0.0, vary)) for k in range(n)]


@pytest.mark.parametrize("version", ["0.9.16", "1.0"])
def test_a_row_mixes_meshes_of_its_family_at_its_height(version):
    cat = scenery.Catalog(version)
    got = row(cat, "maple", 12.0, scenery.MEASURED_VARY)
    family = scenery._ms(cat).TREES["maple"]
    shown = [scenery.shown_mesh(cat, m, s, x, 0.0) for x, (m, s) in got]
    assert len({m for _, (m, _) in got}) >= 3 and {m for _, (m, _) in got} <= set(family)
    # never the next tree's, except where CARLA 1.0 has one mesh to show: its red oaks all spawn as the slim one
    one = scenery._TREES_10 + "SM_QuercusRubra01_A.SM_QuercusRubra01_A"
    assert all(a != b or a == one for a, b in zip(shown, shown[1:]))
    for _, (m, s) in got:
        assert s * cat.size(m)[2] == pytest.approx(12.0, rel=0.031)
    assert row(cat, "maple", 12.0, scenery.MEASURED_VARY) == got            # the same map every build


def test_a_guessed_height_varies_and_a_sapling_is_not_stretched():
    cat = scenery.Catalog("1.0")
    hs = [s * cat.size(m)[2] for _, (m, s) in row(cat, "maple", 12.0, scenery.GUESSED_VARY, 200)]
    assert min(hs) < 11.0 and max(hs) > 13.0 and all(12 * 0.879 <= h <= 12 * 1.121 for h in hs)
    assert {m for _, (m, _) in row(cat, "maple", 4.0, 0.0)} == {"SM_Maple01_S_D"}      # one mesh fits: it stays
    for m, s in (scenery._tree(cat, "ash", 10.0, k) for k in range(40)):
        assert s * cat.size(m)[2] >= 10.0 - 1e-6                            # no clamped ash of 30 m as a 15 m one


def test_a_family_without_meshes_takes_one_other_species():
    """CARLA 1.0's planes look palm-like and are swapped: a row of them stays one broadleaf family."""
    cat = scenery.Catalog("1.0")
    used = {scenery._tree(cat, "plane", 12.0, k)[0] for k in range(60)}
    assert len(used) == 3 and len({m.split("_")[1] for m in used}) == 1


def test_turns_from_the_hash_go_all_round():
    turns = [zlib.crc32(str(2800000000 + 7919 * k).encode()) % 360 for k in range(720)]
    assert len({t // 30 for t in turns}) == 12
    assert scenery._h(2800000000) == zlib.crc32(b"2800000000")


def test_tree_check_prints_the_share(tmp_path, capsys):
    import importlib.util
    import json
    from pathlib import Path

    spec = importlib.util.spec_from_file_location("tree_check", Path(__file__).parents[1] / "tools" / "tree_check.py")
    tool = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(tool)
    mesh = scenery.Catalog("0.9.16").path("SM_Maple_M_v1")
    items = [[0, 0.0, 0.0, 0.0, 5.0, 1.0, "tree"], [0, 8.0, 0.0, 0.0, 5.0, 1.0, "tree"],
             [0, 90.0, 0.0, 0.0, 5.0, 1.0, "tree"], [0, 8.0, 0.0, 0.0, 5.0, 1.0, "bush"], None]
    (tmp_path / "scenery.json").write_text(json.dumps({"catalog": "0.9.16", "meshes": [mesh], "items": items}))
    assert tool.main(["--clones", str(tmp_path)]) == 0
    assert "66.7 % of 3 trees" in capsys.readouterr().out
