"""stubjoin: overlapping opposite stub roads between two junctions are found, their junctions joined, and the joined
traffic light keeps its CARLA landmarks (junc79, 2026-12-21)."""
import re
import shutil
import xml.etree.ElementTree as ET

import pytest

from coupledcarla import stubjoin


def _edge(eid, a, b, shape, width=3.5, allow=None):
    perm = f' allow="{allow}"' if allow else ""
    (x0, y0), (x1, y1) = [tuple(float(v) for v in p.split(",")) for p in shape.split()]
    length = ((x1 - x0) ** 2 + (y1 - y0) ** 2) ** 0.5
    return (f'  <edge id="{eid}" from="{a}" to="{b}" priority="1" shape="{shape}" spreadType="center">\n'
            f'    <lane id="{eid}_0" index="0"{perm} speed="13.89" length="{length:.2f}" width="{width}" shape="{shape}"/>\n'
            "  </edge>\n")


def _net(stub_gap=0.0):
    """Junctions 1 (x=0) and 2 (x=3) linked by two 3 m stubs, one each way, the westbound one stub_gap m north of the
    eastbound one (0: on top of each other); an arm each way west of W and east of E."""
    s = '<?xml version="1.0" encoding="UTF-8"?>\n<net version="1.20">\n'
    s += '  <location netOffset="0.00,0.00" convBoundary="-60,-10,60,10" origBoundary="-60,-10,60,10" projParameter="!"/>\n'
    s += _edge("ab", "1", "2", "0,0 3,0")
    s += _edge("ba", "2", "1", f"3,{stub_gap} 0,{stub_gap}")
    s += _edge("w_in", "8", "1", "-50,0 -1,0") + _edge("w_out", "1", "8", "-1,3.5 -50,3.5")
    s += _edge("e_in", "9", "2", "50,3.5 4,3.5") + _edge("e_out", "2", "9", "4,0 50,0")
    for n, (x, y) in {"1": (0, 0), "2": (3, 0), "8": (-50, 0), "9": (50, 0)}.items():
        kind = "dead_end" if n in "89" else "priority"
        s += f'  <junction id="{n}" type="{kind}" x="{x}" y="{y}" incLanes="" intLanes="" shape=""/>\n'
    for f, t in (("w_in", "ab"), ("ab", "e_out"), ("e_in", "ba"), ("ba", "w_out")):
        s += f'  <connection from="{f}" to="{t}" fromLane="0" toLane="0" dir="s" state="M"/>\n'
    return s + "</net>\n"


def test_split_street_stubs_are_found(tmp_path):
    sumolib = pytest.importorskip("sumolib")
    (tmp_path / "a.net.xml").write_text(_net(0.0))
    pairs = stubjoin.find_pairs(sumolib.net.readNet(str(tmp_path / "a.net.xml"), withInternal=False))
    assert [sorted(p[2:]) for p in pairs] == [["ab", "ba"]]
    assert stubjoin.node_groups(pairs) == [["1", "2"]]


def test_a_two_way_stub_road_is_left_alone(tmp_path):
    sumolib = pytest.importorskip("sumolib")
    text = _net(0.0).replace('"ab"', '"7"').replace('"ab_0"', '"7_0"').replace('"ba"', '"-7"').replace('"ba_0"', '"-7_0"')
    (tmp_path / "b.net.xml").write_text(text)        # one road's two directions: a junction sliver, not a split street
    assert stubjoin.find_pairs(sumolib.net.readNet(str(tmp_path / "b.net.xml"), withInternal=False)) == []
    assert stubjoin._road("-214") == stubjoin._road("214#1") == "214"


def test_node_groups_chain():
    pairs = [("A", "B", "1", "2"), ("B", "C", "3", "4"), ("D", "E", "5", "6")]
    assert sorted(stubjoin.node_groups(pairs)) == [["A", "B", "C"], ["D", "E"]]


OLD = """<net>
  <tlLogic id="in:stub" type="static" programID="0" offset="0">
    <phase duration="42" state="G"/>
    <param key="linkSignalID:0" value="sig7"/>
  </tlLogic>
  <tlLogic id="x:out" type="static" programID="0" offset="0">
    <phase duration="42" state="G"/>
    <param key="linkSignalID:0" value="sig9"/>
  </tlLogic>
  <connection from="in" to="stub" fromLane="0" toLane="0" tl="in:stub" linkIndex="0"/>
  <connection from="stub" to="out" fromLane="0" toLane="0"/>
  <connection from="x" to="out" fromLane="0" toLane="0" tl="x:out" linkIndex="0"/>
</net>"""

NEW = """<net>
  <tlLogic id="cluster_a_b" type="static" programID="0" offset="0">
    <phase duration="42" state="GG"/>
  </tlLogic>
  <connection from="in" to="out" fromLane="0" toLane="0" tl="cluster_a_b" linkIndex="0"/>
  <connection from="x" to="out" fromLane="0" toLane="0" tl="cluster_a_b" linkIndex="1"/>
</net>"""


def test_joined_light_keeps_its_carla_landmarks():
    old, new = ET.fromstring(OLD), ET.fromstring(NEW)
    assert stubjoin.landmark_links(old) == {("in", "stub", "0", "0"): "sig7", ("x", "out", "0", "0"): "sig9"}
    assert stubjoin.carry_landmarks(old, new, {"stub"}) == 2
    params = {p.get("key"): p.get("value") for p in new.find("tlLogic").findall("param")}
    # the link over the stub takes the landmark of the link onto it; the untouched link keeps its own
    assert params == {"linkSignalID:0": "sig7", "linkSignalID:1": "sig9"}


def test_apply_joins_the_two_junctions(tmp_path):
    pytest.importorskip("sumolib")
    pytest.importorskip("shapely")
    if shutil.which("netconvert") is None:
        pytest.skip("no netconvert")
    import subprocess

    def netconvert(*args):
        subprocess.check_call(["netconvert", "--no-warnings", *args])

    (tmp_path / "map.net.xml").write_text(_net(0.0))
    got = stubjoin.apply(tmp_path, netconvert, log=lambda *a: None)
    assert got["pairs"] == 1 and got["joined"] == 1
    text = (tmp_path / "map.net.xml").read_text()
    assert 'id="cluster_1_2"' in text
    assert re.search(r'<junction id="cluster_1_2" type="[a-z_]+" x="1\.50" y="0\.00"', text)   # the stubs' middle
    assert "-1073741824" not in text
    assert stubjoin.apply(tmp_path, netconvert, log=lambda *a: None)["pairs"] == 0      # nothing left to join


def test_no_departure_on_a_stub_road(tmp_path):
    pytest.importorskip("sumolib")
    (tmp_path / "map.net.xml").write_text(_net(0.0))
    rou = tmp_path / "car.rou.xml"
    rou.write_text('<routes>\n'
                   '  <vehicle id="a" depart="0"><route edges="ab e_out"/></vehicle>\n'      # 3 m stub first
                   '  <vehicle id="b" depart="1"><route edges="w_in ab e_out"/></vehicle>\n'
                   '  <vehicle id="c" depart="2"><route edges="ab"/></vehicle>\n'            # nothing longer follows
                   '</routes>\n')
    assert stubjoin.clear_stub_departures([rou], tmp_path / "map.net.xml", log=lambda *a: None) == 1
    text = rou.read_text()
    assert '<route edges="e_out"/>' in text and '<route edges="w_in ab e_out"/>' in text
    assert '<route edges="ab"/>' in text


def test_no_arrival_on_a_sliver(tmp_path):
    """A route whose last edge is shorter than ARRIVE_MIN_M (ZurichHB's 0.20 m edge -85: SUMO 1.28 segfaulted) carries
    on over it to the next edge at least that long, straight on first; where nothing follows it ends on the last edge
    at least that long before it (not before a departEdge). A 3 m stub is no sliver: a route ending there keeps it."""
    pytest.importorskip("sumolib")
    sliver = _net(0.0).replace('"0,0 3,0"', '"0,0 0.2,0"').replace('length="3.00"', 'length="0.20"')
    (tmp_path / "map.net.xml").write_text(sliver)
    rou = tmp_path / "car.rou.xml"
    rou.write_text('<routes>\n'
                   '  <vehicle id="a" depart="0"><route edges="w_in ab"/></vehicle>\n'               # 0.2 m sliver last
                   '  <vehicle id="b" depart="1" departEdge="1"><route edges="w_in ab"/></vehicle>\n'
                   '  <vehicle id="c" depart="2"><route edges="w_in"/></vehicle>\n'
                   '</routes>\n')
    assert stubjoin.clear_stub_departures([rou], tmp_path / "map.net.xml", log=lambda *a: None) == 2
    text = rou.read_text()
    assert '<vehicle id="a" depart="0"><route edges="w_in ab e_out"/>' in text
    assert '<vehicle id="b" depart="1" departEdge="1"><route edges="w_in ab e_out"/>' in text
    assert '<vehicle id="c" depart="2"><route edges="w_in"/>' in text
    # nothing past the sliver: the route ends before it instead (never before its departEdge)
    (tmp_path / "map.net.xml").write_text(sliver.replace(
        '  <connection from="ab" to="e_out" fromLane="0" toLane="0" dir="s" state="M"/>\n', ""))
    rou.write_text('<routes>\n'
                   '  <vehicle id="a" depart="0"><route edges="w_in ab"/></vehicle>\n'
                   '  <vehicle id="b" depart="1" departEdge="1"><route edges="w_in ab"/></vehicle>\n'
                   '</routes>\n')
    assert stubjoin.clear_stub_departures([rou], tmp_path / "map.net.xml", log=lambda *a: None) == 1
    text = rou.read_text()
    assert '<vehicle id="a" depart="0"><route edges="w_in"/>' in text
    assert '<vehicle id="b" depart="1" departEdge="1"><route edges="w_in ab"/>' in text
    (tmp_path / "map.net.xml").write_text(_net(0.0))                               # ab 3 m: no sliver
    rou.write_text('<routes>\n  <vehicle id="e" depart="0"><route edges="w_in ab"/></vehicle>\n</routes>\n')
    assert stubjoin.clear_stub_departures([rou], tmp_path / "map.net.xml", log=lambda *a: None) == 0
