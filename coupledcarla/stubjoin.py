"""Split-street stub roads in SUMO's net: the two junctions they link become one (junc79, 2026-12-21).

carla-digitaltwins' lane graph cut a street that is split around an island for one block (two one-way OSM ways between
the same two junctions, meeting at one node) down to two 1 m roads lying on top of each other in opposite directions:
each carriageway had sidewalks on both sides, each band covered the other road's lanes, and the band-overlap cut read
that overlap at the far junction as one at the near junction (EhvCentre 3 such pairs, among them Pastoor Petersstraat
at Vestdijk; DelftCentre 1; SalamancaPlaza 1; more split-street roads ended under 5 m). Here such a pair is two
different OpenDRIVE roads linking the same two junctions in opposite directions, both under STUB_M (find_pairs:
EhvCentre 6 junction pairs, TUeCampus 2, Shibuya 2, SalamancaPlaza 2, DelftCentre 2). In SUMO
the two 1 m edges are no room at all: a car stopped at the next junction's light stands inside the junction behind
it, the cars that have right of way there drive into it, and the side road that must give way to them never gets a
gap (twin_drones, 2026-12-21: 7 of 8 SUMO collisions and the yield teleports of the minor approach -357 at junctions
2121/2132, 3 m apart). carla-digitaltwins fixes the lane graph (branch junc79: the two carriageways keep their
length, side by side), but a twin keeps its OpenDRIVE until its network is built again and the level re-baked.

This pass repairs SUMO's side only: map.xodr stays byte for byte what the level was baked from (levelxodr.check),
so CARLA's roads, lanes and signals do not change. In map.net.xml the two nodes of each such pair are joined into one
junction (netconvert's <join>): the two stub edges become part of it, and SUMO's right of way covers the whole
crossing area, as on the street. A traffic light on either node becomes the joined junction's light; its links keep
the CARLA traffic-light landmarks they had (the tlLogic "linkSignalID:<i>" parameters the bridge reads), a link that
ran over a stub taking the landmark of the stub's own link, so tls_manager "carla" and the "sumo" programmes still
show CARLA's lights. signalplan.py ("dutch", "real") designs its controllers from the joined net as from any other.

Departures on stub roads (clear_stub_departures, traffic.prepare): randomTrips and routeSampler start vehicles on any
edge, a 0.35 m road at the map's edge too, and SUMO inserted car after car at the end of such a lane while the one
before still stood there (twin_shibuya 2026-12-21: 27 of its 30 SUMO collisions on -340_1, 0.35 m, where 41 of 1148
cars started). A route that starts on edges shorter than DEPART_MIN_M starts on the first longer one instead.
"""
import xml.etree.ElementTree as ET
from collections import defaultdict
from pathlib import Path

VERSION = 1            # of the pass (net_source.json "stubjoin"): a net built before is rebuilt on its next check
STUB_M = 5.0           # both edges of a pair shorter than this (validate.SLIVER_M in carla-digitaltwins: one car)
DEPART_MIN_M = 5.0     # a vehicle does not start on an edge shorter than this (a car is 4-5 m)
ARRIVE_MIN_M = 1.0     # ... and does not arrive on one shorter than this (SUMO 1.28 segfaulted on a 0.20 m edge)


def _road(edge_id):
    """The OpenDRIVE road of a netconvert edge id: '-214' and '214#1' -> '214'."""
    return edge_id.lstrip("-").split("#", 1)[0]


def find_pairs(net):
    """[(node a, node b, edge a->b, edge b->a)] of a sumolib net (withInternal=False): edges of two different OpenDRIVE
    roads that link the same two OpenDRIVE junctions in opposite directions, both shorter than STUB_M. That is the
    split-street pair (two one-way roads); a two-way road's own two directions (X and -X) are not one. Run on the net
    as netconvert_carla.py made it (node ids = OpenDRIVE junction ids; its junction shapes leave such a stub 0.1-0.3 m
    of edge, so lane overlap cannot be measured there)."""
    out, seen = [], set()
    for e in net.getEdges():
        if e.getFunction() or e.getLength() >= STUB_M:
            continue
        a, b = e.getFromNode(), e.getToNode()
        if a is b or "dead_end" in (a.getType(), b.getType()):
            continue
        if not (a.getID().isdigit() and b.getID().isdigit()):
            continue      # OpenDRIVE junctions only (netconvert names them by the junction id), not road links
        if not any(ln.allows("passenger") or ln.allows("bus") or ln.allows("bicycle") for ln in e.getLanes()):
            continue
        for o in b.getOutgoing():
            if o.getToNode() is not a or o.getFunction() or o.getLength() >= STUB_M:
                continue
            if _road(o.getID()) == _road(e.getID()):
                continue
            key = frozenset((e.getID(), o.getID()))
            if key in seen:
                continue
            seen.add(key)
            out.append((a.getID(), b.getID(), e.getID(), o.getID()))
    return out


def node_groups(pairs):
    """Node id sets to join: the pairs' nodes, chained where pairs share a node."""
    parent = {}

    def find(x):
        parent.setdefault(x, x)
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x

    for a, b, _e, _o in pairs:
        parent[find(a)] = find(b)
    groups = defaultdict(set)
    for n in list(parent):
        groups[find(n)].add(n)
    return [sorted(g) for g in groups.values() if len(g) > 1]


def join_position(net, group, pairs):
    """(x, y) of a joined junction: the middle of its stub edges, where the two junctions meet. Not netconvert's
    default (the mean of the node positions): an OpenDRIVE junction's node can lie far from that contact point
    (Shibuya's 1500 and 1504: 130 m apart for a 0.2 m stub), and for those two netconvert wrote an invalid y
    (-1073741824) that spoilt the net's boundary."""
    pts = []
    for a, b, e, o in pairs:
        if a in group:
            for eid in (e, o):
                shape = net.getEdge(eid).getShape()
                pts += [shape[0][:2], shape[-1][:2]]
    return (sum(p[0] for p in pts) / len(pts), sum(p[1] for p in pts) / len(pts))


def landmark_links(root):
    """{(from, to, fromLane, toLane): landmark id} of every connection a tlLogic parameter "linkSignalID:<i>" names."""
    by_tl = {}
    for tl in root.iter("tlLogic"):
        m = {}
        for p in tl.findall("param"):
            k = p.get("key", "")
            if k.startswith("linkSignalID:"):
                try:
                    m[int(k.split(":", 1)[1])] = p.get("value")
                except ValueError:
                    pass
        if m:
            by_tl.setdefault(tl.get("id"), {}).update(m)
    out = {}
    for c in root.iter("connection"):
        tl, li = c.get("tl"), c.get("linkIndex")
        if tl in by_tl and li is not None and int(li) in by_tl[tl]:
            out[(c.get("from"), c.get("to"), c.get("fromLane"), c.get("toLane"))] = by_tl[tl][int(li)]
    return out


def _connections(root):
    """{(from, fromLane): [(to, toLane)]} of the normal (non-internal) connections."""
    out = defaultdict(list)
    for c in root.iter("connection"):
        f = c.get("from", "")
        if f.startswith(":") or c.get("to", "").startswith(":"):
            continue
        out[(f, c.get("fromLane"))].append((c.get("to"), c.get("toLane")))
    return out


def carry_landmarks(old_root, new_root, gone_edges):
    """Writes "linkSignalID:<i>" parameters into new_root's tlLogics for its controlled links that had a CARLA
    landmark in old_root: the same link, or for a link that replaced a path over a joined stub (from -> stub -> to)
    the landmark of the stub's link (or of the link onto the stub). Returns how many links got one."""
    old = landmark_links(old_root)
    conns = _connections(old_root)
    params = defaultdict(dict)
    for c in new_root.iter("connection"):
        tl, li = c.get("tl"), c.get("linkIndex")
        if tl is None or li is None:
            continue
        f, t, fl, tlane = c.get("from"), c.get("to"), c.get("fromLane"), c.get("toLane")
        lm = old.get((f, t, fl, tlane))
        if lm is None:       # a path over a stub: from -> stub (lane k) -> to
            for stub, sl in conns.get((f, fl), ()):
                if stub not in gone_edges:
                    continue
                for t2, tl2 in conns.get((stub, sl), ()):
                    if t2 == t:
                        lm = old.get((stub, t2, sl, tl2)) or old.get((f, stub, fl, sl))
                        if lm is not None:
                            break
                if lm is not None:
                    break
        if lm is not None:
            params[tl][int(li)] = lm
    n = 0
    for tl in new_root.iter("tlLogic"):
        m = params.get(tl.get("id"))
        if not m:
            continue
        have = {p.get("key") for p in tl.findall("param")}
        for li in sorted(m):
            k = f"linkSignalID:{li}"
            if k not in have:
                ET.SubElement(tl, "param", {"key": k, "value": m[li]})
                n += 1
    return n


def apply(out, netconvert, extra_args=(), log=print):
    """Joins the nodes of the split-street stub pairs (find_pairs) of out/map.net.xml (in place). Returns a summary for
    the net stamp: {"version", "pairs", "joined", "landmarks"} (pairs 0: the net is unchanged)."""
    import sumolib
    out = Path(out)
    net_file = out / "map.net.xml"
    summary = {"version": VERSION, "pairs": 0, "joined": 0}
    net = sumolib.net.readNet(str(net_file), withInternal=False)
    pairs = find_pairs(net)
    if not pairs:
        return summary
    groups = node_groups(pairs)
    gone = {e for _a, _b, e, o in pairs for e in (e, o)}
    nod = out / "stubjoin.nod.xml"
    nod.write_text("<nodes>\n" + "".join(f'    <join nodes="{" ".join(g)}" x="{x:.2f}" y="{y:.2f}"/>\n'
                                          for g, (x, y) in ((g, join_position(net, g, pairs)) for g in groups))
                   + "</nodes>\n")
    old_root = ET.parse(net_file).getroot()
    tmp = out / "map.stubjoin.net.xml"
    netconvert("--sumo-net-file", str(net_file), "--node-files", str(nod), *extra_args, "-o", str(tmp))
    tree = ET.parse(tmp)
    n_lm = carry_landmarks(old_root, tree.getroot(), gone)
    if n_lm:
        tree.write(tmp, encoding="UTF-8", xml_declaration=True)
    tmp.replace(net_file)
    summary.update(pairs=len(pairs), joined=len(groups), landmarks=n_lm)
    log(f"stub roads: {len(pairs)} split-street pair(s) of opposite stubs (< {STUB_M:g} m) -> {len(groups)} junction(s) "
        f"joined in SUMO's net ({', '.join('+'.join(g) for g in groups)}); {n_lm} light link(s) kept their CARLA "
        f"landmark; map.xodr unchanged")
    return summary


def clear_stub_departures(route_files, net_file, log=print):
    """Routes (<route edges=...> in the vehicles of these files) that start on edges shorter than DEPART_MIN_M start
    on the first edge at least that long (when one follows), and routes whose last edge is shorter than ARRIVE_MIN_M
    carry on over it to the next edge at least that long (straight on first), or where none follows end on the last
    edge at least that long before it (not before a departEdge). Returns how many routes were
    changed.

    The ends (net80, 2026-12-23): a car arriving on ZurichHB's 0.20 m edge -85 with its own lane-change parameters
    (the sublane model, laneChangeModel.lcAssertive set over TraCI) made SUMO 1.28 segfault on the step it entered
    the edge (traffic_check seed 7, reproduced from a TraCI trace and bisected to that one vehicle). Only such
    slivers move an arrival: every other route ends where it did."""
    import re
    import sumolib
    net = sumolib.net.readNet(str(net_file), withInternal=False, withPedestrianConnections=False)
    length = {e.getID(): e.getLength() for e in net.getEdges()}
    pat = re.compile(r'(<vehicle\b[^>]*>\s*)?(<route\b[^>]*\bedges=")([^"]+)(")')

    def onward(eid):
        """The edges past a sliver to the first one at least ARRIVE_MIN_M long (straight on first, else the longest
        next edge cars may take), or None."""
        path, cur = [], net.getEdge(eid) if net.hasEdge(eid) else None
        for _ in range(4):
            if cur is None:
                return None
            nxt = [(o, cs) for o, cs in cur.getOutgoing().items() if o.allows("passenger")]
            if not nxt:
                return None
            o = next((o for o, cs in nxt if any(c.getDirection() == "s" for c in cs)), None) or \
                max((o for o, _ in nxt), key=lambda e: e.getLength())
            path.append(o.getID())
            if o.getLength() >= ARRIVE_MIN_M:
                return path
            cur = o
        return None
    total, starts, ends = 0, 0, 0

    def trim(m):
        nonlocal total, starts, ends
        veh = m.group(1) or ""
        edges = m.group(3).split()
        changed = False
        k = 0
        while k < len(edges) - 1 and length.get(edges[k], DEPART_MIN_M) < DEPART_MIN_M:
            k += 1
        if k > 0 and length.get(edges[k], 0.0) >= DEPART_MIN_M:
            edges = edges[k:]
            starts += 1
            changed = True
        dep = re.search(r'\bdepartEdge="(\d+)"', veh)
        first = int(dep.group(1)) if dep else 0
        if length.get(edges[-1], ARRIVE_MIN_M) < ARRIVE_MIN_M:
            more = onward(edges[-1])
            if more:                                   # carry on over the sliver: the route stays as it was before it
                edges = edges + more
                ends += 1
                changed = True
            else:
                j = len(edges)
                while j - 1 > first and length.get(edges[j - 1], ARRIVE_MIN_M) < ARRIVE_MIN_M:
                    j -= 1
                if j < len(edges) and length.get(edges[j - 1], 0.0) >= ARRIVE_MIN_M:
                    edges = edges[:j]
                    ends += 1
                    changed = True
        if not changed:
            return m.group(0)
        total += 1
        return veh + m.group(2) + " ".join(edges) + m.group(4)

    for f in route_files:
        f = Path(f)
        text = f.read_text()
        new = pat.sub(trim, text)
        if new != text:
            f.write_text(new)
    if starts:
        log(f"stub roads: {starts} route(s) start on the first edge of at least {DEPART_MIN_M:g} m instead of a "
            f"shorter one (SUMO stacks cars inserted on a lane shorter than they are)")
    if ends:
        log(f"stub roads: {ends} route(s) end past a sliver on an edge of at least {ARRIVE_MIN_M:g} m "
            f"(a car arriving on a 0.2 m edge made SUMO segfault)")
    return total
