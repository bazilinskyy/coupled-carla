"""Left-hand OpenDRIVE for SUMO (coupledcarla/lhtxodr.py): sides swapped for netconvert, origIds restored."""
import shutil
import subprocess
import xml.etree.ElementTree as ET

import pytest

from coupledcarla import lhtxodr

XODR = """<?xml version="1.0"?>
<OpenDRIVE><header revMajor="1" revMinor="4"/>
<road name="one" length="100" id="1" junction="-1" rule="LHT"><link/>
<planView><geometry s="0" x="0" y="0" hdg="0" length="100"><line/></geometry></planView>
<lanes>{offset}<laneSection s="0">
<left><lane id="2" type="sidewalk" level="false"><width sOffset="0" a="2" b="0" c="0" d="0"/></lane>
<lane id="1" type="driving" level="false"><link><successor id="1"/></link><width sOffset="0" a="3.5" b="0" c="0" d="0"/></lane></left>
<center><lane id="0" type="none" level="false"/></center>
<right><lane id="-1" type="sidewalk" level="false"><width sOffset="0" a="1" b="0" c="0" d="0"/></lane></right>
</laneSection></lanes>
<signals><signal s="90" t="4" id="7" name="sig" dynamic="yes" orientation="+" type="1000001"><validity fromLane="1" toLane="2"/></signal></signals>
</road>
<road name="two" length="100" id="2" junction="-1" rule="LHT"><link/>
<planView><geometry s="0" x="0" y="50" hdg="0" length="100"><line/></geometry></planView>
<lanes>{offset}<laneSection s="0">
<left><lane id="1" type="driving" level="false"><width sOffset="0" a="3.0" b="0" c="0" d="0"/></lane></left>
<center><lane id="0" type="none" level="false"/></center>
<right><lane id="-1" type="driving" level="false"><width sOffset="0" a="3.0" b="0" c="0" d="0"/></lane>
<lane id="-2" type="parking" level="false"><width sOffset="0" a="2.5" b="0" c="0" d="0"/></lane></right>
</laneSection></lanes></road>
<junction id="9"><connection id="0" incomingRoad="1" connectingRoad="2" contactPoint="start"><laneLink from="1" to="-1"/></connection></junction>
</OpenDRIVE>
"""


def _write(tmp_path, offset=""):
    p = tmp_path / "lht.xodr"
    p.write_text(XODR.format(offset=offset))
    return p


def test_swap_sides_mirrors_the_lane_ids(tmp_path):
    src = _write(tmp_path)
    dst = tmp_path / "swapped.xodr"
    assert lhtxodr.swap_sides(src, dst) == 2
    root = ET.parse(dst).getroot()
    sec = root.find("road[@id='1']/lanes/laneSection")
    assert [e.tag for e in sec] == ["left", "center", "right"]
    assert [ln.get("id") for ln in sec.find("left")] == ["1"]
    assert [ln.get("id") for ln in sec.find("right")] == ["-1", "-2"]
    drive = sec.find("right/lane[@id='-1']")
    assert drive.get("type") == "driving" and drive.find("link/successor").get("id") == "-1"
    val = root.find("road[@id='1']/signals/signal/validity")
    assert (val.get("fromLane"), val.get("toLane")) == ("-2", "-1")
    ll = root.find("junction/connection/laneLink")
    assert (ll.get("from"), ll.get("to")) == ("-1", "1")
    assert root.find("road[@id='1']").get("rule") == "RHT"


def test_restore_orig_ids(tmp_path):
    net = tmp_path / "n.net.xml"
    net.write_text('<net><edge id="-1"><lane id="-1_0"><param key="origId" value="1_-1"/></lane></edge>'
                   '<connection from="a" to="b"><param key="origId" value="12_-2 13_1"/></connection>'
                   '<param key="other" value="1_-1"/></net>')
    assert lhtxodr.restore_orig_ids(net) == 2
    text = net.read_text()
    assert 'value="1_1"' in text and 'value="12_2 13_-1"' in text and 'key="other" value="1_-1"' in text


def _lanes(net_file):
    out = {}
    for lane in ET.parse(net_file).getroot().iter("lane"):
        if lane.get("id", "").startswith(":"):
            continue
        pts = [tuple(float(v) for v in p.split(",")[:2]) for p in lane.get("shape").split()]
        out[lane.get("id")] = pts
    return out


@pytest.mark.skipif(shutil.which("netconvert") is None, reason="needs SUMO's netconvert")
@pytest.mark.parametrize("offset,dy", [("", 0.0), ('<laneOffset s="0" a="0.5" b="0" c="0" d="0"/>', 0.5)])
def test_lanes_lie_where_the_lefthand_opendrive_has_them(tmp_path, offset, dy):
    """netconvert --lefthand alone mirrors each road's lanes across its reference line (a one-sided road's lane
    ends up on the wrong side); with the sides swapped first every lane lies where the OpenDRIVE has it and drives
    the way left-hand traffic does (positive lanes along the reference line)."""
    src = _write(tmp_path, offset)
    dst = tmp_path / "swapped.xodr"
    lhtxodr.swap_sides(src, dst)
    net = tmp_path / "lht.net.xml"
    subprocess.check_call(["netconvert", "--no-warnings", "--opendrive-files", str(dst), "--lefthand",
                           "--offset.disable-normalization", "--no-internal-links", "-o", str(net)],
                          stdout=subprocess.DEVNULL)
    lanes = _lanes(net)
    one = [pts for lid, pts in lanes.items() if pts[0][1] < 25]
    assert len(one) == 1
    (x0, y0), (x1, y1) = one[0][0], one[0][-1]
    assert x1 > x0 and y0 == pytest.approx(1.75 + dy, abs=0.05)          # lane 1: left of the line, along it
    two = sorted((pts[0][1] - 50, pts[-1][0] > pts[0][0]) for lid, pts in lanes.items() if pts[0][1] > 25)
    assert [round(y - dy, 2) for y, _ in two] == [-4.25, -1.5, 1.5]          # parking, -1 on the right, 1 left
    assert [fwd for _, fwd in two] == [False, False, True]


JUNCTION_ROAD = """<?xml version="1.0"?>
<OpenDRIVE><header revMajor="1" revMinor="4"/>
<road name="turn" length="20" id="5" junction="9" rule="LHT"><link/>
<planView><geometry s="0" x="0" y="0" hdg="0" length="20"><line/></geometry></planView>
<lanes>{offset}<laneSection s="0">
<left><lane id="1" type="driving" level="false"><width sOffset="0" a="3.25" b="0.01" c="0" d="0"/></lane></left>
<center><lane id="0" type="none" level="false"/></center>
</laneSection></lanes></road>
<road name="both" length="20" id="6" junction="9" rule="LHT"><link/>
<planView><geometry s="0" x="0" y="30" hdg="0" length="20"><line/></geometry></planView>
<lanes><laneOffset s="0" a="0.2" b="0" c="0" d="0"/><laneSection s="0">
<left><lane id="1" type="driving" level="false"><width sOffset="0" a="3" b="0" c="0" d="0"/></lane></left>
<center><lane id="0" type="none" level="false"/></center>
<right><lane id="-1" type="driving" level="false"><width sOffset="0" a="3" b="0" c="0" d="0"/></lane></right>
</laneSection></lanes></road>
</OpenDRIVE>
"""


@pytest.mark.parametrize("offset,a0", [("", 0.0), ('<laneOffset s="0" a="0.4" b="0" c="0" d="0"/>', 0.4)])
def test_a_one_sided_junction_road_keeps_its_ground_when_swapped(tmp_path, offset, a0):
    # netconvert takes SUMO's junction lanes from the connecting roads without --lefthand's mirror (2026-12-05,
    # Shibuya: every junction lane a lane's width beside CARLA's): the swapped lane must cover the same ground
    src, dst = tmp_path / "j.xodr", tmp_path / "s.xodr"
    src.write_text(JUNCTION_ROAD.format(offset=offset))
    lhtxodr.swap_sides(src, dst)
    root = ET.parse(dst).getroot()
    road = root.find("road[@id='5']/lanes")
    off = road.find("laneOffset")
    assert float(off.get("a")) == pytest.approx(a0 + 3.25) and float(off.get("b")) == pytest.approx(0.01)
    assert [ln.get("id") for ln in road.find("laneSection/right")] == ["-1"]
    both = root.find("road[@id='6']/lanes/laneOffset")
    assert float(both.get("a")) == pytest.approx(0.2)                  # lanes on both sides: as it was
