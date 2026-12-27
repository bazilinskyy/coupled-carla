"""Tram tracks in SUMO's net (tramnet.py): the lines of a timetable, the plan, the patch files; with SUMO's own tools,
when they are installed, whole small nets and who waits for whom where a track crosses a street."""
import json
import math
import subprocess
import xml.etree.ElementTree as ET
import zipfile

import pytest

from coupledcarla import mapbuild, tramnet, trams

LAT0, LON0 = 45.52, -122.68
M_LAT, M_LON = 111_140.0, 111_320.0 * math.cos(math.radians(LAT0))


def ll(x, y):
    return LAT0 + y / M_LAT, LON0 + x / M_LON


def lane(i, shape, **kw):
    return {"index": str(i), "shape": " ".join(f"{x},{y}" for x, y in shape), **kw}


def road(a, b, shape, **kw):
    return {"from": a, "to": b, "type": "highway.secondary", "lanes": [lane(0, shape, **kw)]}


JUNCTIONS = {"A": (0.0, 0.0), "B": (200.0, 0.0), "C": (400.0, 0.0), "N": (300.0, 150.0), "S": (300.0, -150.0)}
EDGES = {"ab": road("A", "B", [(0, -1.6), (200, -1.6)]), "ba": road("B", "A", [(200, 1.6), (0, 1.6)]),
         "ns": road("N", "S", [(298.4, 150), (298.4, -150)])}


# -- the switch --------------------------------------------------------------------------------------------------

def test_off_unless_asked_for():
    assert [tramnet.wanted(m) for m in (None, {}, {"trams": False}, {"trams": "off"})] == [None] * 4
    assert [tramnet.wanted({"trams": v}) for v in (True, "auto", "osm", "gtfs")] == ["auto", "auto", "osm", "gtfs"]


def test_the_map_build_hands_nothing_on_when_off():
    assert mapbuild._trams({"name": "x"}) == {} and mapbuild._trams({"trams": "gtfs"}) == {"trams": "gtfs"}


# -- lines -------------------------------------------------------------------------------------------------------

def gtfs(path, route_type=0):
    pts = [ll(x, 0) for x in range(0, 1001, 100)]
    rows = {
        "routes.txt": f"route_id,route_short_name,route_long_name,route_type\nR,7,Seven,{route_type}\nB,20,Bus,3\n",
        "stops.txt": "stop_id,stop_lat,stop_lon\n" + "".join(
            f"s{i},{pts[i][0]},{pts[i][1]}\n" for i in (1, 5, 9)),
        "calendar.txt": "service_id,monday,tuesday,wednesday,thursday,friday,saturday,sunday,start_date,end_date\n"
                        "W,1,1,1,1,1,0,0,20260101,20261231\n",
        "trips.txt": "route_id,service_id,trip_id,direction_id,shape_id,trip_headsign\n" + "".join(
            f"R,W,t{k},0,{'long' if k < 5 else 'other'},East\n" for k in range(6)) + "B,W,b0,0,long,Bus\n",
        "stop_times.txt": "trip_id,arrival_time,departure_time,stop_id,stop_sequence\n" + "".join(
            f"{t},08:{m:02d}:00,08:{m:02d}:00,s{i},{i}\n" for k, t in enumerate("t0 t1 t2 t3 t4 t5 b0".split())
            for i, m in ((1, 5 * k), (5, 5 * k + 1), (9, 5 * k + 2))),
        "shapes.txt": "shape_id,shape_pt_lat,shape_pt_lon,shape_pt_sequence\n" + "".join(
            f"{s},{la},{lo},{i}\n" for s in ("long", "other") for i, (la, lo) in enumerate(pts))}
    with zipfile.ZipFile(path, "w") as z:
        for name, text in rows.items():
            z.writestr(name, text)
    return path


BOX = [*ll(-50, -300), *ll(1050, 300)]


def test_a_timetables_trams_and_only_those(tmp_path):
    lines = tramnet.gtfs_lines(gtfs(tmp_path / "f.zip"), BOX)
    assert [(ln["ref"], ln["to"], len(ln["stops"])) for ln in lines] == [("7", "East", 3)]
    assert lines[0]["hourly"]["weekday"][8] == 6 and sum(lines[0]["hourly"]["weekday"]) == 6
    assert len(lines[0]["pieces"][0]) == 11
    assert tramnet.gtfs_lines(gtfs(tmp_path / "bus.zip", route_type=3), BOX) == []


def test_a_line_is_cut_at_the_box():
    pts = [(1, 1), (9, 9), (2, 2), (3, 3), (4, 4), (9, 9)]
    assert tramnet._inside(pts, [0, 0, 5, 5]) == [(2, 2), (3, 3), (4, 4)]


# -- the plan ----------------------------------------------------------------------------------------------------

def test_a_track_in_the_street_takes_the_lane_and_then_its_own_way():
    track = [(0, -1.4), (200, -1.4), (400, -1.4)]
    p = tramnet.plan([track], EDGES, JUNCTIONS)
    assert p["open"] == {("ab", 0)}
    assert {o["from"] for o in p["own"]} >= {"B"} and all(o["id"].startswith("tram_") for o in p["own"])
    assert list(p["splits"]) == ["ns"]                         # the street it crosses between two junctions
    (pos, node), = p["splits"]["ns"]
    assert pos == pytest.approx(151.4, abs=0.1) and node.startswith("tramx_")
    assert (("ab", 0), (p["own"][0]["id"], 0)) in p["moves"]


def test_the_other_way_is_not_its_lane():
    p = tramnet.plan([[(200, -1.4), (0, -1.4)]], EDGES, JUNCTIONS)     # 3 m beside ba, against ab
    assert ("ab", 0) not in p["open"]


def test_two_lines_on_the_same_rails_share_them():
    a = [(210, 40), (600, 40)]
    p = tramnet.plan([a, [(210, 40.5), (600, 40.5)]], {}, {})
    assert len(p["own"]) == 1
    assert len(tramnet.plan([a, [(210, 52), (600, 52)]], {}, {})["own"]) == 2


def test_the_patch_keeps_the_lanes_other_users():
    edges = {"x": road("A", "B", [(0, 0), (200, 0)], allow="bus bicycle"),
             "y": road("B", "C", [(200, 0), (400, 0)], disallow="tram rail")}
    p = tramnet.plan([[(0, 0), (400, 0)]], edges, JUNCTIONS)
    root = ET.fromstring(tramnet.edge_xml(p, edges))
    got = {e.get("id"): e.find("lane").attrib for e in root if e.find("lane") is not None}
    assert got["x"]["allow"] == "bus bicycle tram" and got["y"]["disallow"] == "rail"


def test_only_missing_movements_are_added_and_for_trams_alone():
    text, n = tramnet.con_xml([(("a", 0), ("b", 0)), (("b", 0), ("c", 1))], [("a", 0, "b", 0)])
    rows = ET.fromstring(text).findall("connection")
    assert n == 1 and rows[0].get("allow") == "tram" and (rows[0].get("from"), rows[0].get("to")) == ("b", "c")


# -- with SUMO's tools -------------------------------------------------------------------------------------------

def tools():
    sumolib = pytest.importorskip("sumolib")
    pytest.importorskip("pyproj")
    try:
        return sumolib.checkBinary("netconvert"), sumolib.checkBinary("sumo")
    except (SystemExit, FileNotFoundError, OSError):
        pytest.skip("no SUMO binaries")


def convert(*args):
    subprocess.run([tools()[0], "--no-warnings", *args], check=True, capture_output=True)


def built(tmp_path, tracks):
    """One street from west to east (600 m, a lane each way, no lights), opened to trams along the tracks (x, y)."""
    corner = {k: ll(x, 0) for k, x in (("W", -300), ("M", 100), ("E", 300))}
    (tmp_path / "n.xml").write_text("<nodes>" + "".join(
        f'<node id="{k}" x="{lo:.8f}" y="{la:.8f}"/>' for k, (la, lo) in corner.items()) + "</nodes>")
    (tmp_path / "e.xml").write_text("<edges>" + "".join(
        f'<edge id="{a}{b}" from="{a}" to="{b}" numLanes="1" speed="13.9" priority="7" disallow="tram"/>'
        for a, b in ("WM", "ME", "EM", "MW")) + "</edges>")
    convert("-n", str(tmp_path / "n.xml"), "-e", str(tmp_path / "e.xml"), "--proj.utm", "true",
            "-o", str(tmp_path / "map.net.xml"))
    lines = [{"osm_id": k, "ref": str(k), "name": "", "from": "", "to": "", "route": "tram", "operator": "",
              "colour": "",
              "interval_min": 5, "pieces": [[ll(x, y) for x, y in tr]], "stops": [ll(*tr[len(tr) // 2])]}
             for k, tr in enumerate(tracks)]
    got = tramnet.apply(tmp_path, convert, lines=lines, source="osm", log=lambda m: None)
    return got, lines


def test_a_crossing_track_splits_the_street_and_keeps_it_whole(tmp_path):
    got, lines = built(tmp_path, [[(0, -250), (0, -100), (0, 250)]])
    assert got["kept"] and got["roads_split"] == 2 and got["street_lanes"] == 0
    import sumolib
    net = sumolib.net.readNet(str(tmp_path / "map.net.xml"))
    ways = {e.getID() for e in net.getEdges()}
    assert {"WM", "WM.x0", "MW", "MW.x0", "ME", "EM"} <= ways
    assert all(e.allows("tram") == e.getID().startswith("tram_") for e in net.getEdges())
    a, b = net.getEdge("WM"), net.getEdge("ME")
    assert net.getShortestPath(a, b, vClass="passenger")[0] is not None
    tramnet.write_lines(tmp_path, lines, "osm", [], None, cache=tmp_path, log=lambda m: None)
    data = json.loads((tmp_path / tramnet.FILE).read_text())
    assert data["lines"][0]["length_m"] > 480 and len(data["stops"]) == 1


def test_a_track_along_the_street_opens_its_lanes(tmp_path):
    got, _ = built(tmp_path, [[(-300, -1.6), (300, -1.6)]])
    assert got["kept"] and got["street_lanes"] == 2 and got["own_edges"] == 0


@pytest.mark.parametrize("kind", ["passenger", "bicycle"])
def test_road_users_wait_for_the_tram_where_no_light_decides(tmp_path, kind):
    """A stream of cars or cyclists over the crossing, a tram every 60 s: it is never held up, they are."""
    built(tmp_path, [[(0, -250), (0, 250)]])
    import sumolib
    own = [e.getID() for e in sumolib.net.readNet(str(tmp_path / "map.net.xml")).getEdges()
           if e.getID().startswith("tram_")]
    speed = 13.9 if kind == "passenger" else 5.5
    (tmp_path / "r.xml").write_text(
        f'<routes>{trams.vtype(trams.DEFAULTS)}<vType id="v" vClass="{kind}" maxSpeed="{speed}" sigma="0"/>'
        '<flow id="v" type="v" begin="0" end="600" period="4" departSpeed="max"><route edges="WM WM.x0 ME"/></flow>'
        f'<flow id="t" type="tram" begin="20" end="600" period="60"><route edges="{" ".join(own)}"/></flow></routes>')
    subprocess.run([tools()[1], "-n", str(tmp_path / "map.net.xml"), "-r", str(tmp_path / "r.xml"),
                    "--step-length", "0.1", "--end", "800", "--collision.action", "warn",
                    "--collision.check-junctions", "true",
                    "--collision-output", str(tmp_path / "c.xml"), "--tripinfo-output", str(tmp_path / "t.xml"),
                    "--no-step-log", "true"], check=True, capture_output=True)
    rows = ET.parse(tmp_path / "t.xml").getroot().findall("tripinfo")
    wait = {k: [float(r.get("waitingTime")) for r in rows if r.get("id").startswith(k)] for k in "tv"}
    assert len(wait["t"]) == 10 and max(wait["t"]) == 0.0
    assert len(wait["v"]) == 150 and sum(w > 0 for w in wait["v"]) >= 5       # the others slow down only
    assert not ET.parse(tmp_path / "c.xml").getroot().findall("collision")
