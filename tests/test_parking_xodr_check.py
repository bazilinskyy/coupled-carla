"""Parked cars checked against the OpenDRIVE's own lanes (parking.lane_conflicts, tools/check_parked.py): no car in a
lane traffic uses, none askew, none on a road whose reference line folds (r73k: Eindhoven's road 477)."""
import json
import math
import sys
from pathlib import Path

from coupledcarla import parking

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "tools"))
import check_parked  # noqa: E402

MESH = "/Game/Test/SM_Car.SM_Car"
SIZES = {MESH: {"ext": [2.2, 0.9, 0.7], "off": [0.0, 0.0, 0.7]}}     # a 4.4 x 1.8 m car


def _lanes(park_w):
    return f"""<lanes><laneSection s="0">
      <center><lane id="0" type="none"/></center>
      <right>
        <lane id="-1" type="driving"><width sOffset="0" a="3.5" b="0" c="0" d="0"/></lane>
        <lane id="-2" type="parking"><width sOffset="0" a="{park_w}" b="0" c="0" d="0"/></lane>
        <lane id="-3" type="sidewalk"><width sOffset="0" a="1.5" b="0" c="0" d="0"/></lane>
      </right></laneSection></lanes>"""


def _xodr():
    """Road 1: straight along x, a 2 m parking lane. Road 2: straight, a 6 m parking strip (angled cars fit).
    Road 3: its reference line folds at s = 10 (heading 0, then 2 rad), as the twin export's road 477 does."""
    return f"""<?xml version="1.0"?><OpenDRIVE><header revMajor="1" revMinor="4"/>
    <road id="1" junction="-1" length="100"><planView>
      <geometry s="0" x="0" y="0" hdg="0" length="100"><line/></geometry></planView>{_lanes(2.0)}</road>
    <road id="2" junction="-1" length="100"><planView>
      <geometry s="0" x="0" y="-100" hdg="0" length="100"><line/></geometry></planView>{_lanes(6.0)}</road>
    <road id="3" junction="-1" length="20"><planView>
      <geometry s="0" x="300" y="0" hdg="0" length="10"><line/></geometry>
      <geometry s="10" x="310" y="0" hdg="2.0" length="10"><line/></geometry></planView>{_lanes(2.0)}</road>
    </OpenDRIVE>"""


def _data(cars, source=6):
    """parked.json data: cars (x, y, yaw) as CARLA coordinates (y = -OpenDRIVE y), each with its window glass."""
    slots = []
    for x, y, yaw in cars:
        slots.append([0, x, y, 0.0, yaw, 0, 0.5, source])
        slots.append([0, x, y, 0.0, yaw, 0, 0.5, source, 1])
    return {"meshes": [MESH], "sources": list(parking.SOURCES), "slots": slots, "catalog": "test"}


def _conflicts(tmp_path, cars, source=6):
    (tmp_path / "map.xodr").write_text(_xodr())
    d = _data(cars, source)
    bad = parking.lane_conflicts(d, SIZES, tmp_path / "map.xodr")
    return {(d["slots"][i][1], d["slots"][i][2], d["slots"][i][4]): why for i, why in bad.items()}


def test_parallel_car_in_its_parking_lane_is_fine(tmp_path):
    # lane -1 spans CARLA y 0..3.5, the parking lane 3.5..5.5: a 1.8 m car centred at 4.5, either way along the road
    assert _conflicts(tmp_path, [(50, 4.5, 0.0), (60, 4.55, 180.0), (70, 4.5, 1.5)]) == {}


def test_car_reaching_into_the_driving_lane(tmp_path):
    # its box from 2.9 to 4.7: 0.6 m into the driving lane
    assert _conflicts(tmp_path, [(50, 3.8, 0.0)]) == {(50, 3.8, 0.0): "lane"}
    # a mirror's width over the line is not a conflict (INTRUDE_M)
    assert _conflicts(tmp_path, [(50, 4.35, 0.0)]) == {}


def test_car_at_25_degrees_in_a_narrow_lane_reaches_into_traffic(tmp_path):
    # the r73k defect: a car standing 25 deg to the kerb in a 2 m parking lane, its front in the driving lane
    assert _conflicts(tmp_path, [(50, 4.6, 25.0)]) == {(50, 4.6, 25.0): "lane"}


def test_askew_car_on_a_wide_strip(tmp_path):
    # road 2's parking strip is 6 m wide (CARLA y 103.5..109.5): room for any angle, but only 0, 60 and 90 deg are how
    # cars park
    y = 106.5
    bad = _conflicts(tmp_path, [(20, y, 30.0), (35, y, 60.0), (50, y, 90.0), (65, y, 270.0), (80, y, 0.0)])
    assert bad == {(20, y, 30.0): "angle"}


def test_car_where_the_reference_line_folds(tmp_path):
    # road 3 runs east for 10 m, then turns by 115 deg: a car across the fold stands on no real kerb
    x, y = 309.0, 4.5
    assert _conflicts(tmp_path, [(x, y, 0.0)]) == {(x, y, 0.0): "kink"}
    # well before the fold the same road is fine
    assert _conflicts(tmp_path, [(303.0, 4.5, 0.0)]) == {}


def test_car_parks_are_not_checked_for_angle(tmp_path):
    y = 106.5       # a lot stall at 30 deg to the nearest road: a car park's rows follow its own outline
    assert _conflicts(tmp_path, [(20, y, 30.0)], source=parking.SOURCES.index("lot_osm")) == {}


def test_drop_slots_takes_the_glass_with_its_car():
    d = _data([(1, 0, 0), (2, 0, 0), (3, 0, 0)])
    out = parking.drop_slots(d["slots"], {2})       # slot 2 is the second car (0, 1 the first car and its glass)
    assert [s[1] for s in out] == [1, 1, 3, 3]
    assert len(out[1]) == 9 and len(out[3]) == 9


def test_check_parked_drops_and_keeps_the_old_file(tmp_path):
    (tmp_path / "map.xodr").write_text(_xodr())
    d = _data([(50, 4.5, 0.0), (60, 3.8, 0.0)])
    d["snapped"] = {"cars": 2}
    (tmp_path / "parked.json").write_text(json.dumps(d))
    orig = parking.catalogue_sizes
    try:
        parking.catalogue_sizes = lambda version: SIZES
        assert check_parked.check(tmp_path, drop=False, log=lambda m: None) == {2: "lane"}
        assert json.loads((tmp_path / "parked.json").read_text())["slots"] == d["slots"]     # untouched
        check_parked.check(tmp_path, drop=True, log=lambda m: None)
    finally:
        parking.catalogue_sizes = orig
    new = json.loads((tmp_path / "parked.json").read_text())
    assert [s[1] for s in new["slots"]] == [50, 50]
    assert new["snapped"] == {"cars": 2} and new["checked"]["dropped"] == 1 and new["counts"]["skip_xodr_lane"] == 1
    assert len(list(tmp_path.glob("parked.json.before-check-*"))) == 1


def test_turn():
    assert parking._turn(350, 10) == 20 and parking._turn(90, 270) == 180 and math.isclose(parking._turn(0, 0), 0)
