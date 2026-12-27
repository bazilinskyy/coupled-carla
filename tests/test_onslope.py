"""Flat things on a road lie on its slope (onslope.py)."""
import math

import pytest

pytest.importorskip("numpy")
pytest.importorskip("shapely")
from coupledcarla import onslope  # noqa: E402

ROAD = ('<road id="{i}" length="100" junction="-1"><planView><geometry s="0" x="{x}" y="{y}" hdg="{h}" length="100"><line/>'
        '</geometry></planView><elevationProfile><elevation s="0" a="{z}" b="{g}" c="0" d="0"/></elevationProfile><lanes>'
        '<laneSection s="0"><center><lane id="0" type="none"/></center><right><lane id="-1" type="driving">'
        '<width sOffset="0" a="4" b="0" c="0" d="0"/></lane></right></laneSection></lanes></road>')


def _map(tmp_path, *roads):
    f = tmp_path / "map.xodr"
    f.write_text("<OpenDRIVE>" + "".join(ROAD.format(i=k, **r) for k, r in enumerate(roads)) + "</OpenDRIVE>")
    onslope._columns.cache_clear()
    return f


def _end(it, u, v):
    """Height of the thing's point u ahead of its zero and v to its right, as Unreal turns it."""
    return it[3] + u * math.tan(math.radians(it[7][0])) - v * math.tan(math.radians(it[7][1]))


def test_flat_things_get_the_roads_slope_in_their_own_turn(tmp_path):
    up = dict(x=0, y=0, h=0.0, z=5.0, g=0.02)
    f = _map(tmp_path, up, dict(x=0, y=50, h=0.0, z=5.0, g=0.0), dict(x=0, y=0, h=0.0, z=12.0, g=-0.1))
    along = [0, 50.0, 2.0, 6.0, 0.0, 1.0, "wear"]           # CARLA y = -OpenDRIVE y: the right lane
    back = [0, 50.0, 2.0, 6.0, 180.0, 1.0, "puddle"]
    across = [0, 50.0, 2.0, 6.0, 90.0, 1.0, "marking"]
    flat, bridge = [0, 50.0, -48.0, 5.0, 0.0, 1.0, "wear"], [0, 50.0, 2.0, 7.0, 0.0, 1.0, "wear"]
    beside, tree = [0, 50.0, 9.0, 6.0, 0.0, 1.0, "wear"], [0, 50.0, 2.0, 6.0, 0.0, 1.0, "tree"]
    own = [0, 50.0, 2.0, 6.0, 0.0, 1.0, "wear", [3.0, 0.0]]
    items = [along, None, back, across, flat, bridge, beside, tree, own]
    assert onslope.lay(items, f) == 4
    assert _end(along, 2.5, 0.0) == pytest.approx(6.05, abs=0.002) and _end(along, 0.0, 1.0) == pytest.approx(6.0, abs=0.002)
    assert _end(back, 2.5, 0.0) == pytest.approx(5.95, abs=0.002)
    # turned 90 degrees (CARLA's clockwise) its right side looks back down the road
    assert _end(across, 0.0, 1.0) == pytest.approx(5.98, abs=0.002) and _end(across, 1.0, 0.0) == pytest.approx(6.0, abs=0.002)
    assert all(len(it) == 7 for it in (flat, beside, tree)) and bridge[7] == [-5.71, 0.0] and own[7] == [3.0, 0.0]
    assert onslope.lay(items, f) == 0           # once


def test_one_whose_zero_is_its_end_keeps_its_middle(tmp_path):
    f = _map(tmp_path, dict(x=0, y=0, h=math.pi / 2, z=0.0, g=0.1))       # climbs north: towards CARLA's -y
    it = [0, 2.0, -50.0, 5.0, -90.0, 2.0, "marking"]
    assert onslope.lay([it], f, lambda k: {"off": [1.5, 0.0, 0.0]}) == 1
    assert it[7] == [pytest.approx(5.71), pytest.approx(0.0, abs=0.01)] and _end(it, 3.0, 0.0) == pytest.approx(5.0, abs=0.002)
