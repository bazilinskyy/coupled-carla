"""SUMO's net must be built from the map's own OpenDRIVE (mapbuild.net_status / ensure_net), nets without geoid grids
(mapbuild.strip_geoid_file), transit.json lines on edges the net lacks left out (transit.routes). No SUMO needed."""
import json
import os
import time
from datetime import datetime

import pytest

from coupledcarla import mapbuild, transit

XODR = """<?xml version="1.0"?>
<OpenDRIVE><header><geoReference><![CDATA[+proj=tmerc +lat_0=51.4 +lon_0=5.4 +datum=WGS84 +units=m
 +geoidgrids=egm96_15.gtx +vunits=m +no_defs]]></geoReference></header>
<road id="1" length="{L}" junction="-1"><planView><geometry s="0" x="0" y="0" hdg="0" length="{L}"><line/></geometry>
</planView><lanes><laneSection s="0"><right><lane id="-1" type="driving"/></right></laneSection></lanes></road>
</OpenDRIVE>
"""
NET = '<net><location netOffset="0,0" projParameter="+proj=tmerc +units=m +geoidgrids=egm96_15.gtx +no_defs"/></net>'


def _map(tmp_path, length=100):
    (tmp_path / "map.xodr").write_text(XODR.format(L=length))
    (tmp_path / "map.net.xml").write_text(NET)
    return tmp_path


def test_strip_geoid_from_xodr_and_net(tmp_path):
    m = _map(tmp_path)
    assert mapbuild.strip_geoid_file(m / "map.xodr") and mapbuild.strip_geoid_file(m / "map.net.xml")
    assert "geoidgrids" not in (m / "map.xodr").read_text() and "vunits" not in (m / "map.xodr").read_text()
    assert 'projParameter="+proj=tmerc +units=m +no_defs"' in (m / "map.net.xml").read_text()
    assert not mapbuild.strip_geoid_file(m / "map.net.xml")          # nothing left: unchanged
    assert not mapbuild.strip_geoid_file(m / "missing.xml")


def test_net_status_by_stamp(tmp_path):
    m = _map(tmp_path)
    mapbuild.stamp_net(m)
    ok, why = mapbuild.net_status(m)
    assert ok, why
    (m / "map.xodr").write_text(XODR.format(L=121))                  # another OpenDRIVE (a road 21 m longer)
    ok, why = mapbuild.net_status(m)
    assert not ok and "another map.xodr" in why
    mapbuild.stamp_net(m)
    assert mapbuild.net_status(m)[0]
    (m / "map.net.xml").write_text(NET + " ")                        # a net replaced by hand
    assert not mapbuild.net_status(m)[0]


def test_net_status_by_file_times_without_a_stamp(tmp_path):
    m = _map(tmp_path)
    old = time.time() - 7 * 86400
    os.utime(m / "map.net.xml", (old, old))                          # a 17 Nov net, a 24 Nov OpenDRIVE
    ok, why = mapbuild.net_status(m)
    assert not ok and "older than map.xodr" in why
    os.utime(m / "map.net.xml", None)
    assert mapbuild.net_status(m)[0]
    (m / "map.net.xml").unlink()
    assert not mapbuild.net_status(m)[0]


def test_ensure_net_modes(tmp_path, monkeypatch):
    m = _map(tmp_path)
    old = time.time() - 86400
    os.utime(m / "map.net.xml", (old, old))
    msgs, calls = [], []
    monkeypatch.setattr(mapbuild, "rebuild_net", lambda cfg, out: calls.append(out) or mapbuild.stamp_net(out))
    assert mapbuild.ensure_net({"map": {"stale_net": "warn"}}, m, msgs.append) == "stale" and not calls
    assert any("WARNING" in s for s in msgs)
    assert "geoidgrids" not in (m / "map.net.xml").read_text()       # stripped on the way
    os.utime(m / "map.net.xml", (old, old))
    with pytest.raises(SystemExit, match="--sumo-net"):
        mapbuild.ensure_net({"map": {"stale_net": "stop"}, "_path": "experiments/x.yaml"}, m, msgs.append)
    os.utime(m / "map.net.xml", (old, old))
    off = {"map": {"cycle_tracks": False}}            # the cycle tracks: their own test below
    assert mapbuild.ensure_net(off, m, msgs.append) == "rebuilt" and calls == [m]
    assert mapbuild.ensure_net(off, m, msgs.append) == "ok"   # stamped by the rebuild


class _Lane:
    def __init__(self, i):
        self.i = i

    def getID(self):
        return self.i


class _Edge:
    def __init__(self, e):
        self.e = e

    def getID(self):
        return self.e

    def getLength(self):
        return 200.0

    def getLanes(self):
        return [_Lane(f"{self.e}_0")]


class _Net:
    def __init__(self, ids):
        self.edges = {e: _Edge(e) for e in ids}

    def getEdges(self):
        return list(self.edges.values())

    def getEdge(self, e):
        return self.edges[e]


def test_transit_lines_on_unknown_edges_are_left_out(tmp_path, monkeypatch):
    data = {"lines": [{"ref": "1", "name": "1", "edges": ["a", "b"], "stops": ["s1"], "interval_min": 10},
                      {"ref": "2", "name": "2", "edges": ["a", "-85"], "stops": ["s2"], "interval_min": 10}],
            "stops": [{"id": "s1", "lane": "b_0", "start": 10, "end": 30, "lines": ["1"]},
                      {"id": "s2", "lane": "-85_0", "start": 10, "end": 30, "lines": ["2"]}],
            "gtfs": None}
    (tmp_path / "transit.json").write_text(json.dumps(data))
    seen = []
    monkeypatch.setattr(transit, "headway_s", lambda line, gtfs, day, hour, d: (seen.append(line["ref"]), 600)[1])
    out = transit.routes(tmp_path, tmp_path, 120, "bus", '<vType id="bus"/>', datetime(2026, 9, 22, 12), {}, 1,
                         _Net(["a", "b"]))
    assert seen == ["1"]                     # line 2 runs on edge -85 of an old net: left out, no KeyError
    assert out is not None and "-85" not in (tmp_path / out[1]).read_text()


def test_a_stamped_net_with_a_geoid_stays_fresh(tmp_path):
    m = _map(tmp_path)
    mapbuild.stamp_net(m)                     # stamped while it still named the geoid grid
    assert mapbuild.ensure_net({"map": {"cycle_tracks": False}}, m, lambda s: None) == "ok"
    assert "geoidgrids" not in (m / "map.net.xml").read_text() and mapbuild.net_status(m)[0]


def test_a_net_without_the_cycle_tracks_is_rebuilt_once(tmp_path):
    from coupledcarla import cycletracks
    m = _map(tmp_path)
    mapbuild.stamp_net(m)                                            # built before cycle tracks
    assert mapbuild.net_status(m)[0] and not mapbuild.net_status(m, cycle_tracks=True)[0]
    from coupledcarla import sidepaths
    from coupledcarla import contraflow
    sp = {"sidepaths": {"version": sidepaths.VERSION, "edges_closed": 0},
          "contraflow": {"version": contraflow.VERSION, "osm_ways": 0, "edges_added": 0}}
    mapbuild.stamp_net(m, {"edges": 3, "joined": 1, "length_km": 0.4, **sp})
    assert mapbuild.net_status(m, cycle_tracks=True)[0]
    mapbuild.stamp_net(m, dict(sp))                                  # none in OSM here: not asked again
    assert mapbuild.net_status(m, cycle_tracks=True)[0]
    # 2026-12-12: a net with the cycle tracks but built before sidepaths.py (bikes on Fellenoord's carriageway)
    mapbuild.stamp_net(m, {"edges": 3, "joined": 1, "length_km": 0.4})
    ok, why = mapbuild.net_status(m, cycle_tracks=True)
    assert not ok and "side path" in why
    # 2026-12-13: built before contraflow.py (no oncoming cyclists on Oude Delft; parking lanes cars drove the wrong
    # way along in New York): rebuilt once
    mapbuild.stamp_net(m, {"edges": 3, "joined": 1, "length_km": 0.4, "sidepaths": sp["sidepaths"]})
    ok, why = mapbuild.net_status(m, cycle_tracks=True)
    assert not ok and "contraflow" in why
    assert json.loads((m / mapbuild.NET_STAMP).read_text())["cycle_tracks"]["version"] == cycletracks.VERSION


def test_a_net_smoothed_by_an_older_netsmooth_is_rebuilt_once(tmp_path, monkeypatch):
    # 2026-12-05: junction lanes redrawn as arcs (netsmooth.VERSION 2); nets smoothed before (no "smooth" in their
    # stamp) get them at their next check
    from coupledcarla import netsmooth
    m = _map(tmp_path)
    mapbuild.stamp_net(m)
    st = json.loads((m / mapbuild.NET_STAMP).read_text())
    assert st["smooth"] == netsmooth.VERSION and mapbuild.net_status(m, smooth=True)[0]
    del st["smooth"]
    (m / mapbuild.NET_STAMP).write_text(json.dumps(st))        # a net stamped before 2026-12-05
    ok, why = mapbuild.net_status(m, smooth=True)
    assert not ok and "older netsmooth" in why
    assert mapbuild.net_status(m)[0]                           # not asked: fresh
    calls = []
    monkeypatch.setattr(mapbuild, "rebuild_net", lambda cfg, out: calls.append(out) or mapbuild.stamp_net(out))
    cfg = {"map": {"cycle_tracks": False}}
    assert mapbuild.ensure_net(cfg, m, lambda s: None) == "rebuilt" and calls == [m]
    assert mapbuild.ensure_net(cfg, m, lambda s: None) == "ok"
    mapbuild.stamp_net(m, smooth=False)                        # map.smooth_net off: not smoothed, not asked
    assert mapbuild.ensure_net({"map": {"cycle_tracks": False, "smooth_net": False}}, m, lambda s: None) == "ok"
    assert calls == [m]


def test_traffic_prepare_checks_the_net(tmp_path, monkeypatch):
    # 2026-12-06: the SUMO-only tools (traffic_check, signal_check, ...) call traffic.prepare without run.py's
    # check, so they ran on a net from before netsmooth's junction lanes were joined (a 56 m gap at Shibuya's
    # 1435 put a bus 56 m off its lane, and SUMO 1.28 crashed at 216 s): prepare checks it itself now
    from coupledcarla import traffic
    m = _map(tmp_path)
    (m / "meta.json").write_text(json.dumps({"bbox": [5.0, 51.0, 5.1, 51.1]}))
    calls = []

    class Checked(Exception):
        pass

    def ensure(cfg, out, log):
        calls.append(out)
        raise Checked
    monkeypatch.setattr(mapbuild, "ensure_net", ensure)
    with pytest.raises(Checked):
        traffic.prepare({"traffic": {}, "simulation": {}, "map": {}}, m, tmp_path / "w", 60, log=lambda s: None)
    assert calls == [m]


# -- buses of a line that starts or ends inside the net drive in and out of sight ----------------------------------------

class _Ln:
    def __init__(self, i, bus=True):
        self.i, self.bus = i, bus

    def getIndex(self):
        return self.i

    def allows(self, vc):
        return self.bus


class _Cn:
    def __init__(self, a, b):
        self.a, self.b = _Ln(a), _Ln(b)

    def getFromLane(self):
        return self.a

    def getToLane(self):
        return self.b


class _E:
    """A straight edge between two nodes (node names; coordinates in net.nodes)."""
    def __init__(self, net, eid, n0, n1, bus=True):
        self.net, self.eid, self.n0, self.n1, self.bus = net, eid, n0, n1, bus

    def getID(self):
        return self.eid

    def getShape(self):
        return [self.net.nodes[self.n0], self.net.nodes[self.n1]]

    def getLength(self):
        (x0, y0), (x1, y1) = self.getShape()
        return ((x1 - x0) ** 2 + (y1 - y0) ** 2) ** 0.5

    def getFromNode(self):
        return self.n0

    def getToNode(self):
        return self.n1

    def allows(self, vc):
        return self.bus

    def getIncoming(self):
        return {e: None for e in self.net.e.values() if e.n1 == self.n0}

    def getOutgoing(self):
        return {e: None for e in self.net.e.values() if e.n0 == self.n1}

    def getConnections(self, to):
        return [_Cn(0, 0)] if to.n0 == self.n1 else []


class _LeadNet:
    def __init__(self):
        # a street west to east through A-B-C-D with a side street into B from the south, and a dead end at W
        self.nodes = {"W": (-400, 0), "A": (0, 0), "B": (200, 0), "C": (400, 0), "D": (600, 0), "S": (200, -300),
                      "F": (900, 0)}
        self.e = {}
        for eid, a, b in (("wa", "W", "A"), ("ab", "A", "B"), ("bc", "B", "C"), ("cd", "C", "D"), ("sb", "S", "B"),
                          ("ba", "B", "A"), ("df", "D", "F")):
            self.e[eid] = _E(self, eid, a, b)

    def getEdge(self, e):
        return self.e[e]


def test_a_line_starting_inside_the_net_gets_a_lead_in_and_out():
    net = _LeadNet()
    # the line runs bc, cd: its buses come straight on along ab and wa (not the side street, not a U-turn) ...
    assert transit.lead(net, "bc", -1, need=300.0, beyond="cd") == ["wa", "ab"]
    assert transit.lead(net, "bc", -1, need=100.0) == ["ab"]           # ... as far as needed
    assert transit.lead(net, "cd", 1, need=300.0, beyond="bc") == ["df"]   # and leave to the net's edge
    assert transit.lead(net, "wa", -1) == []                             # a line from the net's edge needs none
    assert transit.lead(net, "bc", -1, avoid={"ab"}) == ["sb"]           # the line's own edges are not used
    assert transit.lead(object(), "bc", -1) == []                         # a net that cannot say


def test_a_net_without_the_contraflow_bus_lanes_is_rebuilt_once(tmp_path):
    # 2026-12-13 (birds77): the twin's Vestdijk had no lane for the buses south from the station (buscontraflow.py);
    # nets stamped before get it at their next check
    from coupledcarla import buscontraflow
    m = _map(tmp_path)
    mapbuild.stamp_net(m, buses={"version": buscontraflow.VERSION, "osm_ways": 3, "edges_added": 5})
    assert mapbuild.net_status(m)[0]
    st = json.loads((m / mapbuild.NET_STAMP).read_text())
    assert st["bus_contraflow"]["edges_added"] == 5
    del st["bus_contraflow"]
    (m / mapbuild.NET_STAMP).write_text(json.dumps(st))
    ok, why = mapbuild.net_status(m)
    assert not ok and "buscontraflow" in why


def test_a_twins_footprints_are_found_where_the_map_maker_made_it(tmp_path, monkeypatch):
    # walls79 2026-12-21: twinmaker copied only DelftCentre.xodr to twins/, so the Delft map had no
    # twin_buildings.json and every check fell back on buildings.json (281 m of car lanes "inside buildings")
    from coupledcarla import mapbuild, twinmaker
    twins, build = tmp_path / "twins", tmp_path / "builds" / "delft_centre"
    twins.mkdir()
    build.mkdir(parents=True)
    (build / "DelftCentre.xodr").write_text("<OpenDRIVE/>")
    (build / "DelftCentre.buildings.json").write_text("[]")
    (twins / "DelftCentre.xodr").write_text("<OpenDRIVE/>")
    monkeypatch.setattr(twinmaker, "load_config", lambda: {"builds": str(tmp_path / "builds")})
    assert mapbuild.twin_footprints_source(twins / "DelftCentre.xodr", "DelftCentre") == \
        build / "DelftCentre.buildings.json"
    (twins / "DelftCentre.xodr").write_text("<OpenDRIVE version='other'/>")      # another bake: not its footprints
    assert mapbuild.twin_footprints_source(twins / "DelftCentre.xodr", "DelftCentre") is None
    (twins / "DelftCentre.buildings.json").write_text("[]")                     # beside it: that one
    assert mapbuild.twin_footprints_source(twins / "DelftCentre.xodr") == twins / "DelftCentre.buildings.json"
