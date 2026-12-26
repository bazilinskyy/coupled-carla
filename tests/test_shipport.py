"""Bridge experiments for ports with a built map (shipport.py): the start is in the water with room to sail."""
import json
import math
from pathlib import Path

import pytest
import yaml
from test_ships import GEO, north_east

from coupledcarla import config, shipport, validate

PORTS = Path(__file__).parents[1] / "experiments" / "ports"
BRIDGES = sorted(PORTS.glob("*_bridge.yaml"))


def port(tmp_path, half_width=150.0, block=None, hull="kcs"):
    """A channel from west to east, 2 km of it on the map, and its ships experiment."""
    w = half_width
    rings = [[[-1500, -w], [1500, -w], [1500, w], [-1500, w]]]
    if block is not None:                                                   # an island across the lane
        rings.append([[block, -w], [block + 600, -w], [block + 600, w - 1], [block, w - 1]])
    (tmp_path / "scenery.json").write_text(json.dumps({"water": [{"level": 0.0, "rings": rings}]}))
    return {"name": "test_ships", "city": {"name": "Test"}, "map": {"name": "test", "elevation_floor_m": 1.0,
                                                                    "bbox": north_east(-600, -1000) + north_east(600, 1000)},
            "traffic": {}, "ships": {"fleet": [
                {"id": "first", "hull": hull, "speed_kn": 7.0, "route": [north_east(-60, -950), north_east(-60, 950)]},
                {"id": "second", "hull": "barge", "speed_kn": 7.0, "start_s": 45.0,
                 "route": [north_east(60, 950), north_east(60, -950)]}]}}


def test_a_start_in_the_water_with_room(tmp_path):
    exp, rep = shipport.bridge(port(tmp_path), GEO, tmp_path)
    p = exp["participants"][0]
    x, y = GEO.to_carla(p["spawn"]["lat"], p["spawn"]["lon"])
    assert p["hull"] == "kcs" and y == pytest.approx(60, abs=0.2) and x - 115 > -1000 and p["spawn"]["heading"] == 90.0
    assert rep["shore_m"] == pytest.approx(150 - 60 - 16.1, abs=0.5) and rep["free_ahead_m"] >= 575
    assert rep["sailed_s"] == 300.0 and rep["least_gap_m"] == pytest.approx(120 - 16.1 - 5.7, abs=1.0)
    assert exp["name"] == "test_bridge" and ("elevation_floor_m" in exp["map"]) == ("elevation_floor_m" in config.DEFAULTS["map"])
    assert [s["id"] for s in exp["ships"]["fleet"]] == ["second"]


def test_a_smaller_ship_or_none_where_there_is_no_room(tmp_path):
    _, rep = shipport.bridge(port(tmp_path, block=-200.0), GEO, tmp_path)
    assert rep["hull"] != "kcs" and rep["role_hull"] == "kcs"               # too little for her on both sides of the island
    exp, rep = shipport.bridge(port(tmp_path, half_width=70.0), GEO, tmp_path)
    assert exp is None and set(rep["why"][0]["first"]) >= {"kcs", "tug"}    # nobody lies 20 m off the bank
    (tmp_path / "scenery.json").unlink()
    assert "scenery.json" in shipport.bridge(port(tmp_path) and yaml.safe_load("{map: {bbox: [0, 0, 1, 1]}}"), GEO,
                                             tmp_path / "none")[1]["why"]


@pytest.mark.parametrize("path", BRIDGES, ids=lambda p: p.stem)
def test_the_ports_experiments_are_valid(path):
    raw, cfg = validate.load(path)
    rep, _ = validate.check(raw, cfg, roads=False)
    assert not rep.errors
    starts = json.loads((PORTS / "bridge_starts.json").read_text())[path.stem.removesuffix("_bridge")]
    sp = raw["participants"][0]["spawn"]
    assert starts["start"] == [sp["lat"], sp["lon"], sp["heading"]] and starts["least_shore_m"] >= shipport.KEEP_M
    assert math.isfinite(starts["least_gap_m"]) and starts["least_gap_m"] >= shipport.MEET_M


def test_every_port_with_a_start_has_its_file():
    starts = json.loads((PORTS / "bridge_starts.json").read_text())
    assert {k for k, v in starts.items() if v["start"]} == {p.stem.removesuffix("_bridge") for p in BRIDGES}
    assert all(v.get("why") for v in starts.values() if not v["start"])
