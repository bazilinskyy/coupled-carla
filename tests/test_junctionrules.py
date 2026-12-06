"""Speeds of roads a map's OpenDRIVE gives none (coupledcarla/junctionrules.py), and the junction rule per country
(planned, off: junctionrules.JUNCTIONS). A tiny net written by hand."""
import pytest

from coupledcarla import junctionrules

# Roads 1 (30 km/h, tagged) - 2 - 3 (untagged, netconvert's 50) in a row west to east; road 6 (untagged) between
# road 1's end and road 5 (50 km/h, tagged) to the north; road 7 a footpath.
XODR = """<?xml version="1.0"?>
<OpenDRIVE>
  <road id="1"><type s="0" type="town"><speed max="30" unit="km/h"/></type></road>
  <road id="2"><type s="0" type="town"/></road>
  <road id="3"><type s="0" type="town"/></road>
  <road id="5"><type s="0" type="town"><speed max="50" unit="km/h"/></type></road>
  <road id="6"><type s="0" type="town"/></road>
</OpenDRIVE>
"""


def _edge(eid, a, b, speed, pts, allow="", parking=False):
    allow = f' allow="{allow}"' if allow else ""
    lanes = [f'    <lane id="{eid}_0" index="0"{allow} speed="{speed}" length="50.00" shape="{pts}"/>\n']
    if parking:         # a parking lane at walking speed beside it (TU/e road 249's lane 0)
        lanes.insert(0, f'    <lane id="{eid}_0" index="0" speed="1.39" length="50.00" shape="{pts}"/>\n')
        lanes[1] = lanes[1].replace(f'{eid}_0" index="0"', f'{eid}_1" index="1"')
    return f'  <edge id="{eid}" from="{a}" to="{b}" priority="1">\n' + "".join(lanes) + "  </edge>\n"


def _net():
    edges = [("1", "A", "B", 8.33, "0,0 50,0"), ("2", "B", "C", 13.89, "50,0 100,0", "", True),
             ("3", "C", "D", 13.89, "100,0 150,0"), ("6", "B", "E", 13.89, "50,0 50,50"),
             ("5", "E", "F", 13.89, "50,50 50,100")]
    nodes = {"A": (0, 0), "B": (50, 0), "C": (100, 0), "D": (150, 0), "E": (50, 50), "F": (50, 100)}
    s = '<?xml version="1.0" encoding="UTF-8"?>\n<net version="1.20">\n'
    s += '  <location netOffset="0.00,0.00" convBoundary="0,0,150,100" origBoundary="0,0,150,100" projParameter="!"/>\n'
    s += "".join(_edge(*e) for e in edges)
    s += _edge("7", "D", "C", 1.4, "150,0 100,0", allow="pedestrian")
    for n, (x, y) in nodes.items():
        s += f'  <junction id="{n}" type="priority" x="{x}" y="{y}" incLanes="" intLanes="" shape=""/>\n'
    return s + "</net>\n"


def test_rule_per_country():
    assert junctionrules.rule("NLD", False) == "right"
    assert junctionrules.rule("JPN", True) == "left"
    assert junctionrules.rule("AUS", True) == "right"
    assert junctionrules.rule("GBR", True) is None and junctionrules.rule("USA", False) is None
    assert junctionrules.rule(None, False) is None


def test_xodr_speeds(tmp_path):
    (tmp_path / "map.xodr").write_text(XODR)
    got = junctionrules.xodr_speeds(tmp_path / "map.xodr")
    assert got == {"1": True, "2": False, "3": False, "5": True, "6": False}


def test_untagged_roads_take_their_neighbours_limit_only_lower(tmp_path):
    pytest.importorskip("sumolib")
    (tmp_path / "map.xodr").write_text(XODR)
    (tmp_path / "map.net.xml").write_text(_net())
    nodes, edges, counts = junctionrules.plan(tmp_path, tmp_path / "map.net.xml", tmp_path / "map.xodr", "NLD",
                                              False, log=lambda *a: None)
    # road 3 through road 2; road 2's parking lane keeps its walking speed; road 6 meets a 50 road: stays 50
    assert edges == {"2": {1: 8.33}, "3": {0: 8.33}}
    assert counts["untagged_slowed"] == 2
    assert nodes == {} and not junctionrules.JUNCTIONS        # junction types off (module doc)


def test_patch_files(tmp_path):
    args = junctionrules.patch_files(tmp_path, {}, {"2": {1: 8.33}})
    assert args == ["--edge-files", str(tmp_path / "rules.edg.xml")]
    assert '<edge id="2"><lane index="1" speed="8.33"/></edge>' in (tmp_path / "rules.edg.xml").read_text()
    assert junctionrules.patch_files(tmp_path, {}, {}) == []
