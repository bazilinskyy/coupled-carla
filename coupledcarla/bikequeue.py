"""Room for cyclists to wait at a light: the stop line of a bike road too short to wait on moves back (net80j).

A bike-only road shorter than one bike (QUEUE_M) that ends at a traffic light's junction leaves its stop line no
room: SUMO's cyclists then wait for the light inside the junction before it, one behind the other, on the line of
the cyclists crossing that junction, who ride straight through them (SUMO does not see two cyclists standing on two
internal lanes of a junction as a conflict), and block it: one that waited inside for a crossing cyclist and reached
the light as it turned yellow stood there for a whole cycle. Eindhoven's junction 134 at Vestdijk (film82,
2026-12-23): -5785 (134 -> the light) is 0.2 m, so the cyclists from -5375 stood on :134_13_0 for over a minute, nine
in a queue at 3000 bikes/h, and the oncoming ones on :134_1_0 passed 0.00-0.09 m from them. Bike-only roads under
QUEUE_M into a light's junction: lyon 37, eindhoven_centre 24, chernihiv 4, eindhoven_twin 3, tue_campus_twin 3,
delft_centre_twin 1.

Here (prepare, a hook of traffic.prepare, on the net the trial runs: SUMO's, Dutch or replayed programmes alike) each
such road, when it starts at a junction without a light and only bike lanes lead onto it (find), gets a stop line (the lane's
<stopOffset>, as stoplines.py's) longer than the road and the way back to room to wait (offsets): SUMO then stops a
cyclist for the light before the junction before it, at the end of its own road (an offset longer than the lane
carries onto the lanes before it, stoplines.py), and one already past that line when the light changes goes on
through. The stop line is for bicycles only (vClasses "bicycle"): the signal heads, the participants' next-light
distance and redhold.py still take the light's own line (stoplines.read_offsets leaves it out unless asked for).
Only the lane's stop line changes: no junction, light, programme, lane, car road or connection does, and
map.xodr stays byte for byte what a level was baked from (levelxodr.check).
"""
from pathlib import Path

QUEUE_M = 3.0         # a bike-only road shorter than this (a bike is 1.6-1.9 m, plus its gap) leaves no room to wait
MARGIN_M = 0.3        # the stop line this far before the junction before the short road
BIKE_ONLY = {"bicycle", "pedestrian"}


def _bike_only(edge):
    """All lanes of the edge let bikes and nothing but bikes (and walkers) on."""
    lanes = edge.getLanes()
    return bool(lanes) and all(ln.allows("bicycle") and set(ln.getPermissions()) <= BIKE_ONLY for ln in lanes)


def _light(node):
    return node.getType().startswith("traffic_light")


def _bike_lane(lane):
    return lane.allows("bicycle") and set(lane.getPermissions()) <= BIKE_ONLY


def _approaches(edge):
    """[(lane, connection)] of the lanes that lead onto the edge."""
    return [(c.getFromLane(), c) for inc in edge.getIncoming() if inc.getFunction() != "internal"
            for cs in inc.getOutgoing().values() for c in cs if c.getTo() is edge]


def find(net):
    """[(node, light junction, edge)] of a sumolib net: bike-only edges shorter than QUEUE_M from a junction without
    a light, all of whose lanes onto the edge are bike-only (the cyclists then wait on bike lanes, never in a car's
    way), to a junction with a traffic light."""
    out = []
    for e in net.getEdges(withInternal=False):
        if e.getFunction() or e.getLength() >= QUEUE_M or not _bike_only(e):
            continue
        n, t = e.getFromNode(), e.getToNode()
        if n is t or not _light(t) or _light(n) or n.getType() == "dead_end":
            continue
        app = _approaches(e)
        if not app or not all(_bike_lane(ln) for ln, _c in app):
            continue
        out.append((n.getID(), t.getID(), e.getID()))
    return out


def _via_length(net, conn):
    """The length of the junction lanes of a connection (0 without internal lanes)."""
    total, lane_id, seen = 0.0, conn.getViaLaneID(), set()
    while lane_id and lane_id not in seen:
        seen.add(lane_id)
        try:
            lane = net.getLane(lane_id)
        except KeyError:
            break
        total += lane.getLength()
        nxt = [c.getViaLaneID() for c in lane.getOutgoing() if c.getViaLaneID()]
        lane_id = nxt[0] if nxt and nxt[0].startswith(":") else None
    return total


def _back(net, lane, depth=0):
    """The distance from the start of a lane back to where a cyclist has room to wait: over the junction lanes into
    it and, where the lane before is itself a short bike lane after a junction without a light (Eindhoven's 14:
    -5802 0.3 m, then -5803 0.2 m), over that too (at most 4 such)."""
    best = 0.0
    for ln, c in _approaches(lane.getEdge()):
        if c.getToLane() is not lane:
            continue
        d = _via_length(net, c)
        e = ln.getEdge()
        if depth < 4 and e.getLength() < QUEUE_M and _bike_only(e) and not _light(e.getFromNode()):
            d += ln.getLength() + _back(net, ln, depth + 1)
        best = max(best, d)
    return best


def offsets(net):
    """{lane id: stop offset (m)} for the lanes of find()'s edges: the lane, the way back to room to wait (_back) and
    MARGIN_M; a sumolib net read with its internal lanes."""
    return {ln.getID(): round(ln.getLength() + _back(net, ln) + MARGIN_M, 2)
            for _n, _t, eid in find(net) for ln in net.getEdge(eid).getLanes()}


def prepare(map_dir, net_file, work, log=print):
    """traffic.prepare's hook: the trial's net with the stop lines of find()'s short bike roads moved back
    (work/bikequeue.net.xml), or None (none, or the net has them already)."""
    import sumolib
    from . import stoplines
    net = sumolib.net.readNet(str(net_file), withInternal=True, withPedestrianConnections=False)
    offs = offsets(net)
    have = stoplines.read_offsets(net_file, bike_queues=True)
    offs = {k: v for k, v in offs.items() if have.get(k, 0.0) < v}
    if not offs:
        return None
    out = Path(work) / "bikequeue.net.xml"
    n = stoplines.write_net(net_file, out, offs, vclasses="bicycle")
    log(f"bike queues: {n} bike road(s) under {QUEUE_M:g} m before a light: stop line moved back "
        f"{min(offs.values()):.1f}-{max(offs.values()):.1f} m, so cyclists wait on their own road, not inside the "
        f"junction before it")
    return out
