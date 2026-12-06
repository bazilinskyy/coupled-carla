"""A baked level's own water (levelwater.py): TwinModel's water step writes the twin's water bodies into the level's
OpenDRIVE as <userData code="twinWater">; a map on that level gets them in scenery.json "water" (where the ships
read their waterline), and nothing of the scenery's own water goes over them."""
import json

from coupledcarla import levelwater, placement
from coupledcarla.ships import point_in_ring

RIVER = [[-150.0, -10.0], [150.0, -10.0], [150.0, 10.0], [-150.0, 10.0], [-150.0, -10.0]]
ISLAND = [[0.0, -2.0], [10.0, -2.0], [10.0, 2.0], [0.0, 2.0], [0.0, -2.0]]
POND = [[60.0, 80.0], [70.0, 80.0], [70.0, 90.0], [60.0, 90.0], [60.0, 80.0]]


def _ud(code, bodies):
    lines = []
    for k, (level, rings) in enumerate(bodies):
        for ring in rings:
            lines.append(f"{k} {level:.3f} " + " ".join(f"{x:.1f},{y:.1f}" for x, y in ring))
    return f'<userData code="{code}">\n' + "\n".join(lines) + "\n</userData>\n"


def _xodr(extra=""):
    return ('<?xml version="1.0"?>\n<OpenDRIVE>\n<header/>\n<road id="1" length="10"/>\n' + extra + "</OpenDRIVE>\n")


def test_read_twin_water_bodies():
    text = _xodr(_ud("twinWater", [(9.2, [RIVER, ISLAND]), (9.6, [POND])]))
    bodies = levelwater.read(text)
    assert [b["level"] for b in bodies] == [9.2, 9.6]
    assert len(bodies[0]["rings"]) == 2 and bodies[0]["rings"][0][1] == [150.0, -10.0]
    assert levelwater.has_twin_water(text)


def test_same_format_as_coupled_carlas_own_water():
    water = [{"level": 1.1, "rings": [RIVER, ISLAND]}, {"level": 4.6, "rings": [POND]}]
    text = placement.with_water(_xodr(), water)
    assert levelwater.read(text) == [{"level": 1.1, "rings": [RIVER, ISLAND]}, {"level": 4.6, "rings": [POND]}]
    assert not levelwater.has_twin_water(text)


def test_no_water_no_change(tmp_path):
    assert levelwater.read(_xodr()) == []
    (tmp_path / "map.xodr").write_text(_xodr())
    (tmp_path / "scenery.json").write_text('{"items": []}')
    assert levelwater.into_scenery(tmp_path, log=lambda m: None) == 0
    assert json.loads((tmp_path / "scenery.json").read_text()) == {"items": []}


def test_level_water_into_scenery_for_the_ships(tmp_path):
    (tmp_path / "map.xodr").write_text(_xodr(_ud("twinWater", [(9.2, [RIVER, ISLAND]), (9.6, [POND])])))
    (tmp_path / "scenery.json").write_text('{"items": [1, 2]}')
    assert levelwater.into_scenery(tmp_path, log=lambda m: None) == 2
    data = json.loads((tmp_path / "scenery.json").read_text())
    assert data["items"] == [1, 2] and data["water_source"] == "level (twinWater)"
    # ships.scenery_level's even-odd test: in the river, not on the island
    river = data["water"][0]
    inside = sum(point_in_ring(-50.0, 0.0, r) for r in river["rings"])
    on_island = sum(point_in_ring(5.0, 0.0, r) for r in river["rings"])
    assert inside % 2 == 1 and on_island % 2 == 0
    # the scenery's own water (a generated map's) is never replaced
    assert levelwater.into_scenery(tmp_path, log=lambda m: None) == 0


def test_ships_float_on_the_level_water(tmp_path):
    from coupledcarla import ships
    (tmp_path / "map.xodr").write_text(_xodr(_ud("twinWater", [(9.2, [RIVER])])))
    (tmp_path / "scenery.json").write_text("{}")
    levelwater.into_scenery(tmp_path, log=lambda m: None)
    fleet = ships.ShipWorld.__new__(ships.ShipWorld)
    fleet.mdir = tmp_path
    assert fleet.scenery_level([(-50.0, 0.0), (20.0, 5.0)]) == 9.2


# --------------------------------------------------------------------------- a level re-baked with its water

def _levelmap(tmp_path, map_text, scenery='{"items": [1]}'):
    from coupledcarla import levelxodr
    mdir = tmp_path / "maps" / "twin"
    mdir.mkdir(parents=True)
    (mdir / "map.xodr").write_text(map_text)
    (mdir / "scenery.json").write_text(scenery)
    levelxodr.store_signature(mdir)
    return mdir


class _World:
    def __init__(self, text):
        self.text = text

    def get_map(self):
        from types import SimpleNamespace
        return SimpleNamespace(to_opendrive=lambda: self.text)


def test_check_copies_a_rebaked_levels_water_without_touching_net_or_roads(tmp_path):
    """The level differs from map.xodr only by its twinWater element: the run goes on, map.xodr and scenery.json
    "water" take the level's water, SUMO's net stamp and the stored signature stay valid, map.xodr keeps its time."""
    import os
    from coupledcarla import levelxodr, mapbuild
    plain = _xodr()
    level = _xodr(_ud("twinWater", [(9.2, [RIVER, ISLAND]), (9.6, [POND])]))
    mdir = _levelmap(tmp_path, plain)
    (mdir / "map.net.xml").write_text("<net/>")
    mapbuild.stamp_net(mdir)
    os.utime(mdir / "map.xodr", (1_000_000, 1_000_000))
    cfg = {"map": {"carla_level": "Twin"}}
    logs = []
    assert levelxodr.check(_World(level), mdir, cfg, logs.append) is True
    assert (mdir / "map.xodr").read_text() == level
    assert (mdir / "map.xodr").stat().st_mtime == 1_000_000
    data = json.loads((mdir / "scenery.json").read_text())
    assert data["items"] == [1] and len(data["water"]) == 2 and data["water_source"] == levelwater.LEVEL_SOURCE
    assert mapbuild.net_status(mdir)[0]                                    # no net rebuild
    sig = json.loads((mdir / "xodr_signature.json").read_text())
    assert sig["size"] == (mdir / "map.xodr").stat().st_size               # the stored signature still used
    assert levelxodr.map_signature(mdir)["hash"] == levelxodr.signature(plain)["hash"]
    assert any("twinWater" in m for m in logs)
    # again: nothing to do, also when the server's copy has Windows line ends
    assert levelwater.sync(mdir, level, logs.append) is None
    assert levelwater.sync(mdir, level.replace("\n", "\r\n"), logs.append) is None
    # the level re-baked with other water: replaced, not added
    level2 = _xodr(_ud("twinWater", [(8.0, [POND])]))
    assert levelxodr.check(_World(level2), mdir, cfg, logs.append) is True
    assert (mdir / "map.xodr").read_text() == level2
    assert json.loads((mdir / "scenery.json").read_text())["water"] == [{"level": 8.0, "rings": [POND]}]
    # a level without water (an older package): taken out again, the scenery's own water would stay
    assert levelxodr.check(_World(plain), mdir, cfg, logs.append) is True
    assert (mdir / "map.xodr").read_text() == plain
    assert "water" not in json.loads((mdir / "scenery.json").read_text())


def test_sync_never_replaces_the_scenerys_own_water(tmp_path):
    own = [{"level": 1.0, "rings": [RIVER]}]
    mdir = _levelmap(tmp_path, _xodr(), scenery=json.dumps({"water": own}))
    level = _xodr(_ud("twinWater", [(9.2, [POND])]))
    levelwater.sync(mdir, level, log=lambda m: None)
    assert json.loads((mdir / "scenery.json").read_text())["water"] == own
    levelwater.sync(mdir, _xodr(), log=lambda m: None)
    assert json.loads((mdir / "scenery.json").read_text())["water"] == own


def test_tool_copies_the_water_into_source_and_map(tmp_path, monkeypatch):
    import importlib.util
    from pathlib import Path
    spec = importlib.util.spec_from_file_location(
        "cc_tool_level_xodr_w", Path(__file__).resolve().parent.parent / "tools" / "level_xodr.py")
    tool = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(tool)
    mdir = _levelmap(tmp_path, _xodr())
    (tmp_path / "twins").mkdir()
    (tmp_path / "twins" / "Twin.xodr").write_text(_xodr())
    level = _xodr(_ud("twinWater", [(9.2, [RIVER])]))
    (tmp_path / "level.xodr").write_text(level)
    monkeypatch.setattr(tool.config, "load", lambda p: {
        "_root": str(tmp_path), "_path": p, "map": {"name": "twin", "opendrive": "twins/Twin.xodr", "carla_level": "Twin"}})
    monkeypatch.setattr(tool.config, "map_dir", lambda c: mdir)
    assert tool.main(["x.yaml", "--from", str(tmp_path / "level.xodr"), "--check"]) == 0
    assert "twinWater" not in (tmp_path / "twins" / "Twin.xodr").read_text()
    assert tool.main(["x.yaml", "--from", str(tmp_path / "level.xodr")]) == 0
    assert (tmp_path / "twins" / "Twin.xodr").read_text() == level and (mdir / "map.xodr").read_text() == level
    assert json.loads((mdir / "scenery.json").read_text())["water"][0]["level"] == 9.2
