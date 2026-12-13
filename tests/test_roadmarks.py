"""Road markings from the map's own traffic data (roadmarks.py, layout77): stop lines where SUMO's lanes wait at a
signal, lane arrows from OSM turn:lanes (else the lanes' connections), the country's style, and OSM zebra crossings
as OpenDRIVE crosswalk objects CARLA's generator paints (one per street, across every carriageway)."""
import math

import pytest

from coupledcarla import roadmarks as R

NET = """<?xml version="1.0"?>
<net version="1.20">
  <location netOffset="0.00,0.00" convBoundary="0,0,200,10" origBoundary="0,0,1,1" projParameter="!"/>
  <edge id=":j_0" function="internal"><lane id=":j_0_0" index="0" speed="10" length="5" shape="100,0 105,0"/></edge>
  <edge id="in" from="a" to="j" priority="1">
    <lane id="in_0" index="0" speed="13.9" length="100.00" width="3.20" shape="0.00,-4.80 100.00,-4.80"/>
    <lane id="in_1" index="1" speed="13.9" length="100.00" width="3.20" shape="0.00,-1.60 100.00,-1.60"/>
  </edge>
  <edge id="side" from="b" to="j" priority="1">
    <lane id="side_0" index="0" speed="8" length="60.00" width="3.00" shape="101.6,-60 101.6,-6"/>
  </edge>
  <edge id="out" from="j" to="c" priority="1">
    <lane id="out_0" index="0" speed="13.9" length="90.00" width="3.20" shape="110,-1.6 200,-1.6"/>
  </edge>
  <edge id="left" from="j" to="d" priority="1">
    <lane id="left_0" index="0" speed="13.9" length="50.00" width="3.20" shape="106,1 106,50"/>
  </edge>
  <edge id="right" from="j" to="e" priority="1">
    <lane id="right_0" index="0" speed="13.9" length="50.00" width="3.20" shape="106,-8 106,-60"/>
  </edge>
  <junction id="j" type="traffic_light" x="105" y="0"/>
  <connection from="in" to="right" fromLane="0" toLane="0" via=":j_0_0" tl="j" linkIndex="0" dir="r" state="o"/>
  <connection from="in" to="out" fromLane="0" toLane="0" via=":j_0_0" tl="j" linkIndex="1" dir="s" state="o"/>
  <connection from="in" to="left" fromLane="1" toLane="0" via=":j_0_0" tl="j" linkIndex="2" dir="l" state="o"/>
  <connection from="side" to="out" fromLane="0" toLane="0" via=":j_0_0" dir="r" state="s"/>
</net>
"""


@pytest.fixture
def mapdir(tmp_path):
    (tmp_path / "map.net.xml").write_text(NET)
    return tmp_path


def test_arrow_kinds_and_osm_turns():
    assert R.arrow_kind({"through"}) == "Through"
    assert R.arrow_kind({"left", "through"}) == "ThroughLeft"
    assert R.arrow_kind({"right", "through"}) == "ThroughRight"
    assert R.arrow_kind({"left", "right"}) == "LeftRight"
    assert R.arrow_kind({"left", "through", "right"}) == "All"
    assert R.arrow_kind(set()) is None
    assert R.osm_turn("slight_left;through") == {"left", "through"}
    assert R.osm_turn("none") is None and R.osm_turn("") is None and R.osm_turn("merge_to_left") is None
    assert all(k in R.ARROW_KINDS for k in ("Through", "ThroughLeft", "All"))


def test_styles():
    assert R.style("NLD").stop_m == 0.30 and R.style("NLD").signal_crossing == "dots"
    assert R.style("usa").arrow_m < R.style("DEU").arrow_m
    assert R.style("XXX") == R.DEFAULT and R.style(None) == R.DEFAULT
    assert R.stop_mesh(0.30) == "SM_CC_Any_StopLine30" and R.stop_mesh(0.47) == "SM_CC_Any_StopLine45"


def test_stop_lines_at_signal_and_stop_sign(mapdir):
    p = R.plan(mapdir, "DEU", offsets={}, log=lambda *a: None)
    by = {s["lane"]: s for s in p["stop_lines"]}
    assert set(by) == {"in_0", "in_1", "side_0"}
    assert by["in_0"]["why"] == "signal" and by["side_0"]["why"] == "stop"
    assert by["in_0"]["depth"] == 0.50
    assert abs(by["in_0"]["x"] - 100.0) < 0.01 and abs(by["in_0"]["y"] + 4.8) < 0.01
    assert abs(by["in_0"]["yaw"]) < 0.1 and abs(by["side_0"]["yaw"] - 90.0) < 0.1
    # pieces across the lane, 1 m each, covering its width
    pcs = R.stop_pieces(by["in_0"])
    assert len(pcs) == 4 and all(abs(x - 100.0) < 1e-6 for x, _ in pcs)
    ys = sorted(y for _, y in pcs)
    assert abs((ys[-1] - ys[0]) - (3.2 - R.STOP_PIECE_M)) < 1e-6


def test_stop_offset_moves_the_line_back(mapdir):
    p = R.plan(mapdir, "NLD", offsets={"in_0": 4.0}, log=lambda *a: None)
    s = next(s for s in p["stop_lines"] if s["lane"] == "in_0")
    assert abs(s["x"] - 96.0) < 0.01 and s["depth"] == 0.30


def test_arrows_from_connections(mapdir):
    p = R.plan(mapdir, "DEU", offsets={}, log=lambda *a: None)
    a = {(x["lane"], x["n"]): x for x in p["arrows"]}
    assert a[("in_0", 0)]["kind"] == "ThroughRight" and a[("in_1", 0)]["kind"] == "Left"
    assert a[("in_0", 0)]["source"] == "lane_connections"
    st = R.style("DEU")
    # the first arrow's tip arrow_gap_m before the stop line, centred half an arrow further back
    assert abs(a[("in_0", 0)]["x"] - (100.0 - st.arrow_gap_m - st.arrow_m / 2)) < 0.01
    assert ("in_0", 1) in a and abs(a[("in_0", 1)]["x"] - (a[("in_0", 0)]["x"] - st.repeat_m)) < 0.01
    assert not any(x["lane"] == "side_0" for x in p["arrows"])       # one lane: no arrow


def test_osm_turn_lanes_win(mapdir):
    # an OSM way along the approach, left to right: left | through;right (SUMO index 1 is the left lane)
    ways = [([(0.0, -3.0), (100.0, -3.0)], ["left;through", "right"], None)]
    p = R.plan(mapdir, "DEU", offsets={}, osm_ways=ways, log=lambda *a: None)
    a = {x["lane"]: x for x in p["arrows"] if x["n"] == 0}
    assert a["in_1"]["kind"] == "ThroughLeft" and a["in_0"]["kind"] == "Right"
    assert a["in_1"]["source"] == "osm_turn_lanes"
    ways = [([(0.0, -3.0), (100.0, -3.0)], ["none", "right"], None)]
    p = R.plan(mapdir, "DEU", offsets={}, osm_ways=ways, log=lambda *a: None)
    assert {x["lane"] for x in p["arrows"]} == {"in_0"}               # OSM "none": no arrow
    # a way counting other lanes is not this approach's
    ways = [([(0.0, -3.0), (100.0, -3.0)], ["left", "through", "right"], None)]
    p = R.plan(mapdir, "DEU", offsets={}, osm_ways=ways, log=lambda *a: None)
    assert all(x["source"] == "lane_connections" for x in p["arrows"])


def test_crossing_paint():
    nl, de = R.style("NLD"), R.style("DEU")
    assert R.crossing_paint({"highway": "crossing", "crossing": "zebra"}, nl) == "zebra"
    assert R.crossing_paint({"highway": "crossing", "crossing": "traffic_signals"}, nl) == "dots"
    assert R.crossing_paint({"highway": "crossing", "crossing": "traffic_signals"}, de) == "dashes"
    assert R.crossing_paint({"highway": "crossing", "crossing:markings": "zebra"}, nl) == "zebra"
    assert R.crossing_paint({"highway": "crossing", "crossing": "unmarked"}, nl) is None
    assert R.crossing_paint({"highway": "crossing", "crossing:markings": "no"}, de) is None


def _road(rid, x0, y0, hdg, length, right=("driving",), left=(), width=3.2):
    lanes_r = "".join(f'<lane id="-{i + 1}" type="{t}"><width sOffset="0" a="{width}" b="0" c="0" d="0"/></lane>'
                      for i, t in enumerate(right))
    lanes_l = "".join(f'<lane id="{i + 1}" type="{t}"><width sOffset="0" a="{width}" b="0" c="0" d="0"/></lane>'
                      for i, t in enumerate(left))
    return (f'<road name="" length="{length}" id="{rid}" junction="-1"><planView><geometry s="0" x="{x0}" y="{y0}" '
            f'hdg="{hdg}" length="{length}"><line/></geometry></planView><lanes><laneSection s="0">'
            f'<left>{lanes_l}</left><center><lane id="0" type="none"/></center><right>{lanes_r}</right>'
            f'</laneSection></lanes><objects/><signals/></road>')


def _xodr(*roads):
    return '<?xml version="1.0"?><OpenDRIVE><header/>' + "".join(roads) + "</OpenDRIVE>"


def test_crosswalk_spans_both_directions_of_a_street():
    # netconvert: a two-way street is two roads on one centre line, each with its lanes on the right
    text = _xodr(_road("1", 0, 0, 0.0, 100), _road("2", 100, 0, math.pi, 100), _road("3", 0, 20, 0.0, 100,
                                                                                         right=("sidewalk",)))
    xs = [{"x": 50.0, "y": 0.0, "dir": (1.0, 0.0), "width": 4.0, "paint": "zebra", "id": "7"},
          {"x": 30.0, "y": 0.0, "dir": (1.0, 0.0), "width": 4.0, "paint": "dots", "id": "8"}]
    out, n = R.crosswalk_objects(text, xs)
    assert n == 1                      # one object for the street; none for the dots crossing
    import re
    o = re.search(r'<object type="crosswalk"[^>]*s="([\d.]+)" t="(-?[\d.]+)"[^>]*>(.*?)</object>', out)
    s, t, body = float(o.group(1)), float(o.group(2)), o.group(3)
    vs = [float(v) for v in re.findall(r'v="(-?[\d.]+)"', body)]
    us = [float(u) for u in re.findall(r'u="(-?[\d.]+)"', body)]
    assert abs(s - 50.0) < 0.6 and abs(t) < 0.01
    assert abs(max(vs) - min(vs) - 6.4) < 0.01                        # both carriageways
    assert abs((max(us) - min(us)) + 2.0 - 4.0) < 0.01                 # CARLA adds 1 m each end along u
    # the road's empty <objects/> is replaced: CARLA reads the first <objects> only
    road = out.split(f'id="{o.group(0).split("cw_")[1].split("_")[0]}"')[1].split("</road>")[0]
    assert road.count("<objects") == 1


def test_crosswalk_not_on_footways_or_narrow_paths():
    text = _xodr(_road("1", 0, 0, 0.0, 100, right=("restricted",), width=2.0),
                 _road("2", 0, 0, 0.0, 100, right=("biking",), width=2.0))
    xs = [{"x": 50.0, "y": -1.0, "dir": (1.0, 0.0), "width": 3.0, "paint": "zebra", "id": "7"}]
    assert R.crosswalk_objects(text, xs)[1] == 0


def test_crosswalk_narrower_than_the_road():
    # a 10 m crossing over a 6.4 m street: the outline along the road stays under the width across it
    text = _xodr(_road("1", 0, 0, 0.0, 100), _road("2", 100, 0, math.pi, 100))
    xs = [{"x": 50.0, "y": 0.0, "dir": (1.0, 0.0), "width": 10.0, "paint": "zebra", "id": "7"}]
    out, n = R.crosswalk_objects(text, xs)
    import re
    us = [float(u) for u in re.findall(r'u="(-?[\d.]+)"', out)]
    assert n == 1 and (max(us) - min(us)) + 2.0 < 6.4


def test_crosswalks_for_skips_maps_with_their_own(tmp_path):
    text = _xodr(_road("1", 0, 0, 0.0, 100)).replace("<objects/>", '<objects><object type="crosswalk"/></objects>')
    assert R.crosswalks_for(tmp_path, text, {})[1] == 0
    assert R.crosswalks_for(tmp_path, text, {"scenery": {"road_markings": "off"}})[1] == 0


def test_feature_registered():
    from coupledcarla import sceneryfeatures as F
    f = F.FEATURES["road_markings"]
    assert f["kind"] == "layer" and set(f["sources"]) >= {"sumo_signals", "osm_turn_lanes"}
    assert F._marks_infer({}, {"osm_turn_lanes"}) == f["version"] and F._marks_infer({}, set()) == 0


def test_parking_lanes_closed_in_sumo():
    """netconvert's lane types: an OpenDRIVE parking lane is where cars stand, not a lane to drive (layout77: open to
    all, a one-way street's left parking lane became a contraflow lane in SUMO)."""
    import xml.etree.ElementTree as ET
    from pathlib import Path
    data = Path(R.__file__).parent / "bridge" / "util" / "data"
    for f in ("opendrive_netconvert.typ.xml", "opendrive_netconvert_nosidewalks.typ.xml"):
        t = {e.get("id"): e for e in ET.parse(data / f).getroot().iter("type")}
        assert t["parking"].get("disallow") == "all" and t["parking"].get("discard") != "true"
        assert "passenger" not in (t["driving"].get("disallow") or "")


def _marked(rid, centre_colour="standard"):
    """A netconvert road: centre lane and one right lane, each with a solid roadMark."""
    return (f'<road name="" length="50" id="{rid}" junction="-1"><planView><geometry s="0" x="0" y="0" hdg="0" '
            f'length="50"><line/></geometry></planView><lanes><laneSection s="0"><center><lane id="0" type="none">'
            f'<roadMark sOffset="0" type="solid" weight="standard" color="{centre_colour}" width="0.13"/></lane>'
            f'</center><right><lane id="-1" type="driving"><width sOffset="0" a="3.2" b="0" c="0" d="0"/>'
            f'<roadMark sOffset="0" type="solid" weight="standard" color="standard" width="0.13"/></lane>'
            f'<lane id="-2" type="driving"><width sOffset="0" a="3.2" b="0" c="0" d="0"/>'
            f'<roadMark sOffset="0" type="broken"/></lane></right></laneSection></lanes></road>')


def _colours(text):
    import xml.etree.ElementTree as ET
    root = ET.fromstring(text)
    return [(lane.get("id"), rm.get("color")) for lane in root.iter("lane") for rm in lane.findall("roadMark")]


def test_mark_colours_white_in_the_netherlands_and_japan():
    # rush77 (CARLA 1.0, eindhoven_centre): the generator painted the centre lane - netconvert's left edge - yellow
    for iso3 in ("NLD", "DEU", "ESP", "JPN", None):
        text, n = R.mark_colours(_xodr(_marked("1")), iso3)
        assert n == 3 and _colours(text) == [("0", "white"), ("-1", "white"), ("-2", "white")]


def test_mark_colours_yellow_left_edge_in_the_us():
    text, n = R.mark_colours(_xodr(_marked("1"), _marked("2")), "USA")
    assert n == 6 and _colours(text) == [("0", "yellow"), ("-1", "white"), ("-2", "white")] * 2


def test_mark_colours_keep_named_colours():
    text, n = R.mark_colours(_xodr(_marked("1", centre_colour="blue")), "NLD")
    assert n == 2 and _colours(text)[0] == ("0", "blue")
    again, n2 = R.mark_colours(text, "NLD")
    assert n2 == 0 and again == text


def test_mark_colour_patch_ships_with_the_repo():
    from pathlib import Path
    patch = Path(__file__).resolve().parents[1] / "unreal" / "patches" / "MeshFactory_LaneMarkColour.patch"
    body = patch.read_text()
    assert "LaneMarkColour(lane_section, lane.second, \"yellow\")" in body and "\r" not in body
