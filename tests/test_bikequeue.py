"""bikequeue: the stop line of a bike road too short to wait on before a light moves back, so the cyclists wait on
their own road and not inside the junction before it, in the way of the cyclists crossing it (net80j, 2026-12-23:
Eindhoven's junction 134)."""
import subprocess
import xml.etree.ElementTree as ET

import pytest

from coupledcarla import drivecheck


def _bins():
    sumolib = pytest.importorskip("sumolib")
    try:
        return sumolib.checkBinary("netconvert"), sumolib.checkBinary("sumo")
    except Exception:  # noqa: BLE001
        pytest.skip("no SUMO binaries")


def _net(tmp_path):
    """Bike node B 4 m west of light T on a north-south car road; bikes come to B from the west (W) and the south (P),
    and go on north (Q) or over the 0.x m bike edge BT through the light to the east (E)."""
    netconvert, _ = _bins()
    nodes = {"B": (0, 0, "priority"), "T": (4, 0, "traffic_light"), "W": (-80, 0, "dead_end"),
             "P": (0, -60, "dead_end"), "Q": (0, 60, "dead_end"), "E": (80, 0, "dead_end"), "N": (4, 80, "dead_end"),
             "S": (4, -80, "dead_end")}
    (tmp_path / "n.nod.xml").write_text("<nodes>" + "".join(
        f'<node id="{k}" x="{x}" y="{y}" type="{t}"/>' for k, (x, y, t) in nodes.items()) + "</nodes>")
    bike = 'numLanes="1" speed="5.5" allow="bicycle" width="2.0"'
    car = 'numLanes="1" speed="13.9" allow="passenger"'
    edges = [("WB", bike), ("PB", bike), ("BQ", bike), ("BT", bike), ("TE", bike),
             ("NT", car), ("TN", car), ("ST", car), ("TS", car)]
    (tmp_path / "n.edg.xml").write_text("<edges>" + "".join(
        f'<edge id="{e}" from="{e[0]}" to="{e[1]}" {a}/>' for e, a in edges) + "</edges>")
    from coupledcarla import mapbuild, netsmooth
    subprocess.run([netconvert, "-n", str(tmp_path / "n.nod.xml"), "-e", str(tmp_path / "n.edg.xml"),
                    "-o", str(tmp_path / "map.net.xml"), "--no-turnarounds", "--tls.default-type", "static",
                    *mapbuild.NO_INTERNAL_JUNCTIONS, *netsmooth.NET_ARGS], check=True, capture_output=True)
    return tmp_path / "map.net.xml"


def test_the_short_bike_road_before_the_light_is_found(tmp_path):
    sumolib = pytest.importorskip("sumolib")
    from coupledcarla import bikequeue
    net = sumolib.net.readNet(str(_net(tmp_path)), withInternal=True)
    assert net.getEdge("BT").getLength() < bikequeue.QUEUE_M
    assert bikequeue.find(net) == [("B", "T", "BT")]
    offs = bikequeue.offsets(net)
    via = max(net.getLane(c.getViaLaneID()).getLength() for e in ("WB", "PB")
              for c in net.getEdge(e).getOutgoing()[net.getEdge("BT")])
    assert list(offs) == ["BT_0"] and offs["BT_0"] > net.getEdge("BT").getLength() + via


def test_only_the_short_roads_stop_line_changes(tmp_path):
    from coupledcarla import bikequeue, stoplines
    path = _net(tmp_path)
    out = bikequeue.prepare(tmp_path, path, tmp_path, log=lambda *a: None)
    assert out is not None and set(stoplines.read_offsets(out, bike_queues=True)) == {"BT_0"}
    assert stoplines.read_offsets(out) == {}           # the heads and next-light distances keep the light's own line

    def bare(p):
        root = ET.parse(p).getroot()
        for lane in root.iter("lane"):
            for so in lane.findall("stopOffset"):
                lane.remove(so)
        return [ET.tostring(el) for el in root]
    assert bare(out) == bare(path)                     # junctions, lights, programmes, lanes, connections as they were
    assert bikequeue.prepare(tmp_path, out, tmp_path, log=lambda *a: None) is None      # nothing left to do


def _waits_in_b(tmp_path, net):
    """Cyclists standing 2 s or more inside junction B, in 300 s with 30 bikes W -> E and 60 bikes P -> Q."""
    _, sumo = _bins()
    trips = [(2 + 4 * i, f'<vehicle id="we{i}" type="bike" depart="{2 + 4 * i}"><route edges="WB BT TE"/></vehicle>')
             for i in range(30)]
    trips += [(1 + 2 * i, f'<vehicle id="pq{i}" type="bike" depart="{1 + 2 * i}"><route edges="PB BQ"/></vehicle>')
              for i in range(60)]
    rou = tmp_path / "r.rou.xml"
    rou.write_text('<routes><vType id="bike" vClass="bicycle" length="1.8" minGap="0.5" maxSpeed="5.5" '
                   'speedDev="0"/>' + "".join(x for _, x in sorted(trips)) + "</routes>")
    fcd = tmp_path / "fcd.xml"
    subprocess.run([sumo, "-n", str(net), "-r", str(rou), "--fcd-output", str(fcd), "--step-length", "0.5",
                    "--end", "300", "--no-step-log", "--no-warnings", "--seed", "1"], check=True, capture_output=True)
    bc = drivecheck.BikeConflicts()
    t = 0.0
    for _ev, el in ET.iterparse(fcd):
        if el.tag == "timestep":
            t = float(el.get("time"))
            bc.add_step(t, [{"id": v.get("id"), "x": float(v.get("x")), "y": float(v.get("y")),
                             "angle": float(v.get("angle")), "speed": float(v.get("speed")), "lane": v.get("lane")}
                            for v in el.findall("vehicle")])
            el.clear()
    return dict(bc.result(t)["wait_places"]).get("B", 0)


def test_cyclists_wait_for_the_light_on_their_own_road(tmp_path):
    from coupledcarla import bikequeue
    net = _net(tmp_path)
    assert _waits_in_b(tmp_path, net) > 0          # the fault: queued inside the bike node, in the crossing bikes' way
    work = tmp_path / "work"
    work.mkdir()
    out = bikequeue.prepare(tmp_path, net, work, log=lambda *a: None)
    assert _waits_in_b(tmp_path, out) == 0
