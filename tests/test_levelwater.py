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
