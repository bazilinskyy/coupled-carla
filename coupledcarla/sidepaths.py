"""Cyclists off the carriageway where they must ride the cycle path beside it (rush77, 2026-12-12).

Where a road has a separate cycle path, OpenStreetMap tags the road bicycle=use_sidepath (the cycle path is
compulsory: in the Netherlands the round blue G11/G12a sign) or bicycle=no. A generated map's first SUMO net
(geo.net.xml, netconvert from OSM with --osm.bike-access) keeps that: on Eindhoven centre 182 car edges let no bikes
in. But SUMO's trial net (map.net.xml) is re-made from the OpenDRIVE (mapbuild.sumo_net), whose "driving" lanes
carry no vehicle classes, so every car lane there let bikes in again (371 of 371 car edges), and SUMO's cyclists
rode Fellenoord's carriageway at rush hour beside the empty cycle path (Pavlo's review of eindhoven_rush_hour). A
twin's net comes from its own OpenDRIVE and never had the tags.

This module gives the OSM ban back to map.net.xml, for any map:

- the ways: car roads tagged bicycle=use_sidepath or bicycle=no, from the map folder's map.osm (generated maps) or
  from Overpass (twins; cached as real/osm_sidepaths.json);
- the match: each car edge of map.net.xml whose lanes let bikes in is sampled every SAMPLE_M along its middle car
  lane; a sample matches a way when a segment of it lies within MATCH_M and runs within MATCH_DEG of the lane
  (either direction); an edge whose samples match banned ways for at least SHARE of them gets its car lanes closed
  to bikes (bus and other lanes are left as they are);
- plan() returns the patch in cycletracks.bike_lane_plan's format ({edge: [(lane index, (attr, value))]}), so one
  netconvert pass with one bike-route check can apply it together with the bike-lane rule (apply()).

Before that, apply() joins the cycle paths at their junctions (join(), junction_connections()): a net made from
OpenDRIVE connects driving lanes only, so a separate cycle path stopped at every junction and roads did not lead into
the OSM cycle tracks (eindhoven_centre: the bike network grew from 661 to 1289 edges once joined).

First of all, apply() lets bikes into the bus lanes OSM says they share (open_bus_lanes(): cycleway[:side]=
share_busway, the French couloir bus-velo; the OpenDRIVE's restricted lanes lost that as well: Lyon's 79 bus lanes).

Closing lanes never cuts a bike route: keep_routes() closes the matched edges one at a time, longest first, each only
when every edge of the bike graph's largest strongly connected part stays in it (lane by lane), and apply() checks
the patched net once more. Pure parts (match, plan from given ways) need no SUMO.
"""
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

VERSION = 6
SAMPLE_M = 5.0        # along each car edge
MATCH_M = 7.0         # a lane's sample is on the way when the way's centre line is this near (half a wide road)
MATCH_DEG = 30.0      # ... and runs this close to the lane's direction (either way)
SHARE = 0.6           # of an edge's samples on banned ways: its car lanes are closed to bikes
BANNED = ("use_sidepath", "no")
CAR_ROADS = "motorway|trunk|primary|secondary|tertiary|unclassified|residential|living_street|service"
CAR_CLASSES = ("passenger", "taxi", "delivery", "truck")

QUERY = ('[out:json][timeout:{t}];way["highway"~"^(' + CAR_ROADS + ')(_link)?$"]["bicycle"~"^(use_sidepath|no)$"]'
         '{b};out geom;')


def _allows(lane, vclass):
    allow, disallow = lane.get("allow"), (lane.get("disallow") or "").split()
    if allow:
        return vclass in allow.split() or "all" in allow.split()
    return vclass not in disallow and "all" not in disallow      # disallow="all": a lane nothing may use


def _car_road(hw):
    base = (hw or "").replace("_link", "")
    return base in CAR_ROADS.split("|")


def ways_from_osm(osm_path):
    """[{"id", "bicycle", "geom": [(lat, lon)]}] of the car roads that ban bikes, from an OSM XML file."""
    nodes, out = {}, []
    for _, el in ET.iterparse(str(osm_path)):
        if el.tag == "node":
            nodes[el.get("id")] = (float(el.get("lat")), float(el.get("lon")))
            el.clear()
        elif el.tag == "way":
            tags = {t.get("k"): t.get("v") for t in el.findall("tag")}
            if _car_road(tags.get("highway")) and tags.get("bicycle") in BANNED:
                geom = [nodes[n.get("ref")] for n in el.findall("nd") if n.get("ref") in nodes]
                if len(geom) >= 2:
                    out.append({"id": el.get("id"), "bicycle": tags["bicycle"], "geom": geom})
            el.clear()
    return out


def _overpass(path, query, bbox, timeout=90):
    """Ways [{"id", "tags", "geom": [[lat, lon]]}] of an Overpass query on the box, cached in `path`."""
    if path.exists():
        return json.loads(path.read_text())["ways"]
    import requests
    from .realworld import OVERPASS, UA
    s, w, n, e = bbox
    q = query.format(t=timeout, b=f"({s},{w},{n},{e})")
    data = None
    for url in OVERPASS:
        try:
            r = requests.post(url, data={"data": q}, headers=UA, timeout=timeout + 5)
            r.raise_for_status()
            data = r.json()
            break
        except (requests.RequestException, ValueError):
            continue
    if data is None:
        raise RuntimeError("no Overpass server answered")
    ways = [{"id": str(el["id"]), "tags": el.get("tags") or {}, "geom": [[g["lat"], g["lon"]] for g in el["geometry"]]}
            for el in data.get("elements", []) if el.get("type") == "way" and len(el.get("geometry") or []) >= 2]
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps({"source": "OpenStreetMap via Overpass (ODbL)", "ways": ways}))
    return ways


def ways_from_overpass(map_dir, bbox, timeout=90):
    """The same from Overpass, cached in real/osm_sidepaths.json (a twin's map folder has no map.osm)."""
    ways = _overpass(Path(map_dir) / "real" / "osm_sidepaths.json", QUERY, bbox, timeout)
    return [{"id": w["id"], "bicycle": w.get("bicycle") or (w.get("tags") or {}).get("bicycle"), "geom": w["geom"]}
            for w in ways]


def ways_for(map_dir, bbox=None):
    """The banning ways of a map folder: its map.osm when there is one, else Overpass."""
    osm = Path(map_dir) / "map.osm"
    if osm.exists() and osm.stat().st_size > 0:
        return ways_from_osm(osm)
    if bbox is None:
        bbox = json.loads((Path(map_dir) / "meta.json").read_text())["bbox"]
    return ways_from_overpass(map_dir, bbox)


class _SegGrid:
    def __init__(self, lines, cell=25.0):
        self.cell, self.g = cell, {}
        for li, pts in enumerate(lines):
            for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
                for gx in range(int(min(x0, x1) // cell) - 1, int(max(x0, x1) // cell) + 2):
                    for gy in range(int(min(y0, y1) // cell) - 1, int(max(y0, y1) // cell) + 2):
                        self.g.setdefault((gx, gy), []).append((li, x0, y0, x1, y1))

    def near(self, x, y):
        return self.g.get((int(x // self.cell), int(y // self.cell)), ())


def _seg_dist(px, py, x0, y0, x1, y1):
    dx, dy = x1 - x0, y1 - y0
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((px - x0) * dx + (py - y0) * dy) / L2))
    return math.hypot(px - x0 - t * dx, py - y0 - t * dy)


def samples(shape, step=SAMPLE_M):
    """Points (x, y, heading deg) every `step` m along a polyline (at least its middle)."""
    out, carry = [], step / 2.0
    for (x0, y0), (x1, y1) in zip(shape, shape[1:]):
        L = math.hypot(x1 - x0, y1 - y0)
        if L <= 0:
            continue
        h = math.degrees(math.atan2(y1 - y0, x1 - x0))
        s = carry
        while s <= L:
            out.append((x0 + (x1 - x0) * s / L, y0 + (y1 - y0) * s / L, h))
            s += step
        carry = s - L
    if not out and len(shape) >= 2:
        (x0, y0), (x1, y1) = shape[0], shape[-1]
        out.append(((x0 + x1) / 2, (y0 + y1) / 2, math.degrees(math.atan2(y1 - y0, x1 - x0))))
    return out


def matched_share(shape, grid, match_m=MATCH_M, match_deg=MATCH_DEG):
    """Share of a lane's samples that lie on one of the grid's lines, running its way (either direction)."""
    pts = samples(shape)
    hit = 0
    for x, y, h in pts:
        for _, x0, y0, x1, y1 in grid.near(x, y):
            if _seg_dist(x, y, x0, y0, x1, y1) > match_m:
                continue
            sh = math.degrees(math.atan2(y1 - y0, x1 - x0))
            d = abs((h - sh + 180.0) % 360.0 - 180.0)
            if min(d, 180.0 - d) <= match_deg:
                hit += 1
                break
    return hit / len(pts) if pts else 0.0


def read_car_edges(net_path):
    """{edge id: {"lanes": [lane attrib dicts], "length": m}} of the net's non-internal edges with a car lane that
    lets bikes in."""
    out = {}
    for _, el in ET.iterparse(str(net_path)):
        if el.tag == "edge":
            if el.get("function") != "internal":
                lanes = [dict(ln.attrib) for ln in el.findall("lane")]
                if any(_allows(ln, "passenger") and _allows(ln, "bicycle") for ln in lanes):
                    out[el.get("id")] = {"lanes": lanes,
                                         "length": max(float(ln.get("length") or 0.0) for ln in lanes)}
            el.clear()
    return out


def _shape(lane):
    return [tuple(float(v) for v in p.split(",")[:2]) for p in (lane.get("shape") or "").split()]


def plan_from_lines(edges, banned_lines, share=SHARE):
    """{edge: [(lane index, (attr, value))]}: the car lanes (car classes and bikes allowed) of each edge whose
    middle car lane runs along the banned lines for at least `share` of its samples, closed to bikes."""
    grid = _SegGrid(banned_lines)
    patch = {}
    for eid, e in edges.items():
        cars = [ln for ln in e["lanes"] if _allows(ln, "passenger") and _allows(ln, "bicycle")]
        if not cars:
            continue
        mid = cars[len(cars) // 2]
        if matched_share(_shape(mid), grid) < share:
            continue
        patch[eid] = _closed_to_bikes(cars)
    return patch


def _closed_to_bikes(cars):
    """[(lane index, (attr, value))] closing these lanes to bikes, keeping every other class."""
    rows = []
    for ln in cars:
        i = int(ln.get("index", ln["id"].rsplit("_", 1)[-1]))
        if ln.get("allow") and "all" not in ln["allow"].split():
            rows.append((i, ("allow", " ".join(v for v in ln["allow"].split() if v != "bicycle"))))
        else:
            rows.append((i, ("disallow", " ".join((ln.get("disallow") or "").split() + ["bicycle"]))))
    return rows


def plan_beside_bus_lanes(edges):
    """{edge: rows}: the car lanes of each edge that also has a bus lane bikes share (bus and bike, no cars), closed
    to bikes: they ride the bus lane, as on an edge with a bike lane. edges: read_car_edges()."""
    patch = {}
    for eid, e in edges.items():
        if not any(_allows(ln, "bus") and _allows(ln, "bicycle") and not _allows(ln, "passenger") for ln in e["lanes"]):
            continue
        cars = [ln for ln in e["lanes"] if _allows(ln, "passenger") and _allows(ln, "bicycle")]
        if cars:
            patch[eid] = _closed_to_bikes(cars)
    return patch


def plan(net_path, ways):
    """The patch for map.net.xml from OSM ways ([{"geom": [(lat, lon)]}], ways_for()); needs sumolib for the
    projection. Returns (patch, summary)."""
    import sumolib
    net = sumolib.net.readNet(str(net_path), withInternal=False, withPedestrianConnections=False)
    lines = [[net.convertLonLat2XY(lon, lat) for lat, lon in w["geom"]] for w in ways]
    edges = read_car_edges(net_path)
    patch = plan_from_lines(edges, lines)
    km = sum(edges[e]["length"] for e in patch) / 1000.0
    return patch, {"version": VERSION, "osm_ways": len(ways), "car_edges_open_to_bikes": len(edges),
                   "edges_closed": len(patch), "lanes_closed": sum(len(v) for v in patch.values()),
                   "km_closed": round(km, 2)}


def read_lanes(net_path):
    """({edge: {lane index: lane attrib}}, [(from, from lane, to, to lane)], {edge: (from node, to node)}) of a SUMO
    net's non-internal edges and connections."""
    lanes, conns, ends = {}, [], {}
    for _, el in ET.iterparse(str(net_path)):
        if el.tag == "edge" and el.get("function") != "internal":
            lanes[el.get("id")] = {int(ln.get("index")): dict(ln.attrib) for ln in el.findall("lane")}
            ends[el.get("id")] = (el.get("from"), el.get("to"))
            el.clear()
        elif el.tag == "connection" and not el.get("from", "").startswith(":"):
            conns.append((el.get("from"), int(el.get("fromLane")), el.get("to"), int(el.get("toLane"))))
            el.clear()
    return lanes, conns, ends


def graph_of(lanes, conns, closed=frozenset()):
    """(edges that bikes may use, {edge: next edges bikes may take}) with the (edge, lane index) pairs in `closed`
    shut to bikes."""
    ok = {e: {i for i, ln in ls.items() if _allows(ln, "bicycle") and (e, i) not in closed} for e, ls in lanes.items()}
    g = {}
    for f, fl, t, tl in conns:
        if fl in ok.get(f, ()) and tl in ok.get(t, ()):
            g.setdefault(f, set()).add(t)
    return {e for e, ls in ok.items() if ls}, g


def bike_graph(net_path):
    """(edges that bikes may use, {edge: next edges bikes may take}) from a SUMO net's lane connections."""
    lanes, conns, _ = read_lanes(net_path)
    return graph_of(lanes, conns)


def _turn(lanes, f, t):
    """The turn in degrees from edge f's end into edge t's start (0 straight on, 180 straight back)."""
    def heading(shape, at_end):
        pts = [tuple(float(v) for v in q.split(",")[:2]) for q in (shape or "").split()]
        if len(pts) < 2:
            return None
        (x0, y0), (x1, y1) = (pts[-2], pts[-1]) if at_end else (pts[0], pts[1])
        return math.degrees(math.atan2(y1 - y0, x1 - x0))
    a = heading(next(iter(lanes[f].values())).get("shape"), True)
    b = heading(next(iter(lanes[t].values())).get("shape"), False)
    return 0.0 if a is None or b is None else abs((b - a + 180.0) % 360.0 - 180.0)


def junction_connections(net_path):
    """Connections bikes miss at the junctions of a net built from OpenDRIVE: its junctions connect driving lanes
    only, so a separate cycle path (an OpenDRIVE road of biking lanes, or a cycle track added by cycletracks.add)
    ended at a junction without going on, and roads did not lead into the cycle tracks (eindhoven_centre: 621 cycle
    track edges and 157 cycle path roads outside the bike network, so SUMO's cyclists rode the carriageway). At each
    junction: from every edge bikes may use into every edge bikes may use leaving it (but straight back or a hairpin
    between a road and a path), when either has a lane for bikes only, from its bike-only lane, else its rightmost
    lane for bikes, onto the same of the other, unless bikes go that way already (a bike lane of an edge that ended
    while its car lanes went on: the twins' and the generated maps' biking lanes inside a road, cycle77's
    cycletracks.bike_lane_connections does the same for those). -> [(from, from lane, to, to lane)]."""
    lanes, conns, ends = read_lanes(net_path)

    def bike(e):
        return sorted(i for i, ln in lanes[e].items() if _allows(ln, "bicycle"))

    def only(e):
        return [i for i in bike(e) if not _allows(lanes[e][i], "passenger")]
    have = {(f, t) for f, fl, t, tl in conns if fl in bike(f) and tl in bike(t)}
    lane_to = {(f, fl, t) for f, fl, t, tl in conns if tl in bike(t)}          # a lane of f leads bikes into t
    into_lane = {(f, t, tl) for f, fl, t, tl in conns if fl in bike(f)}        # bikes of f reach this lane of t
    into, out_of = {}, {}
    for e, (a, b) in ends.items():
        if bike(e):
            out_of.setdefault(a, []).append(e)
            into.setdefault(b, []).append(e)
    new = []
    for node, ins in into.items():
        for f in ins:
            for t in out_of.get(node, ()):
                if t == f or ends[t][1] == ends[f][0] or not (only(f) or only(t)):
                    continue
                src, dst = (only(f) or bike(f))[0], (only(t) or bike(t))[0]
                if (f, t) in have and (f, src, t) in lane_to and (f, t, dst) in into_lane:
                    continue        # bikes already go from f's bike lane on into t's
                if (f, t) not in have and not (only(f) and only(t)) and _turn(lanes, f, t) > 150.0:
                    continue        # no new hairpin turn between a road and a path
                new.append((f, src, t, dst))
    return sorted(new)


def largest_scc(nodes, g):
    """The largest strongly connected set of a directed graph (iterative Tarjan)."""
    index, low, on, stack, best, k = {}, {}, set(), [], set(), 0
    for v0 in sorted(nodes):
        if v0 in index:
            continue
        work = [(v0, iter(sorted(g.get(v0, ()))))]
        index[v0] = low[v0] = k
        k += 1
        stack.append(v0)
        on.add(v0)
        while work:
            v, it = work[-1]
            nxt = next(it, None)
            if nxt is not None:
                if nxt not in index:
                    index[nxt] = low[nxt] = k
                    k += 1
                    stack.append(nxt)
                    on.add(nxt)
                    work.append((nxt, iter(sorted(g.get(nxt, ())))))
                elif nxt in on:
                    low[v] = min(low[v], index[nxt])
                continue
            work.pop()
            if work:
                low[work[-1][0]] = min(low[work[-1][0]], low[v])
            if low[v] == index[v]:
                comp = set()
                while True:
                    w = stack.pop()
                    on.discard(w)
                    comp.add(w)
                    if w == v:
                        break
                if len(comp) > len(best):
                    best = comp
    return best


def keep_routes(patch, lanes, conns, lengths=None):
    """(patch, kept open): the patch's edges closed one at a time, longest first, each only when every bike edge of
    the lane graph's largest strongly connected part stays in it (but the patch's edges it leaves with no lane for
    bikes: a run of banned edges closes edge by edge): where OSM's cycle path beside a road does not go
    through in the net (cut off at the map's edge, a gap in OSM, a junction the OpenDRIVE does not join), the road
    stays open to bikes. Banned edges left out of the bike network by the others' closing are closed too."""
    nodes, g = graph_of(lanes, conns)
    before = largest_scc(nodes, g)
    closed, done = set(), []
    lengths = lengths or {}
    # edges the patch shuts to bikes altogether (no bike lane left): a run of them closes edge by edge
    gone = {e for e, rows in patch.items()
            if {i for i, ln in lanes.get(e, {}).items() if _allows(ln, "bicycle")} <= {i for i, _ in rows}}
    for eid in sorted(patch, key=lambda e: (-lengths.get(e, 0.0), e)):
        trial = closed | {(eid, i) for i, _ in patch[eid]}
        n2, g2 = graph_of(lanes, conns, trial)
        if not ((before & n2) - largest_scc(n2, g2) - gone):
            closed, done = trial, done + [eid]
    while True:                  # banned edges the closing left unreachable: closed as well
        n2, g2 = graph_of(lanes, conns, closed)
        off = [e for e in gone if e not in done and e in n2 and e not in largest_scc(n2, g2)]
        if not off:
            break
        done += off
        closed |= {(e, i) for e in off for i, _ in patch[e]}
    return {e: patch[e] for e in done}, sorted(set(patch) - set(done))


def write_patch(patch, path):
    lines = ["<edges>"]
    for eid, lanes in sorted(patch.items()):
        lines.append(f'  <edge id="{eid}">')
        for i, (attr, val) in lanes:
            lines.append(f'    <lane index="{i}" {attr}="{val}"/>')
        lines.append("  </edge>")
    lines.append("</edges>")
    Path(path).write_text("\n".join(lines) + "\n")


# --- bus lanes shared with bikes ------------------------------------------------------------------------------------
BUS_QUERY = ('[out:json][timeout:{t}];(way["highway"]["cycleway"="share_busway"]{b};'
             'way["highway"]["cycleway:right"="share_busway"]{b};way["highway"]["cycleway:left"="share_busway"]{b};'
             'way["highway"]["cycleway:both"="share_busway"]{b};);out geom;')
BUS_MATCH_M = 9.0     # a bus lane lies at the road's edge: farther from the way's centre line than a middle lane


def bus_sides(tags):
    """The sides of an OSM way whose bus lane bikes share (cycleway[:side]=share_busway): a set of "right", "left"."""
    out = set()
    for k, sides in (("cycleway", ("right", "left")), ("cycleway:both", ("right", "left")),
                     ("cycleway:right", ("right",)), ("cycleway:left", ("left",))):
        if tags.get(k) == "share_busway":
            out.update(sides)
    return out


def bus_ways_from_osm(osm_path):
    """[{"id", "sides", "oneway", "geom": [(lat, lon)]}] of the roads whose bus lanes bikes share, from OSM XML."""
    nodes, out = {}, []
    for _, el in ET.iterparse(str(osm_path)):
        if el.tag == "node":
            nodes[el.get("id")] = (float(el.get("lat")), float(el.get("lon")))
            el.clear()
        elif el.tag == "way":
            tags = {t.get("k"): t.get("v") for t in el.findall("tag")}
            sides = bus_sides(tags) if tags.get("highway") else set()
            if sides:
                geom = [nodes[n.get("ref")] for n in el.findall("nd") if n.get("ref") in nodes]
                if len(geom) >= 2:
                    out.append({"id": el.get("id"), "sides": sorted(sides), "oneway": tags.get("oneway") == "yes",
                                "geom": geom})
            el.clear()
    return out


def bus_ways_for(map_dir, bbox=None):
    """The shared bus lanes' ways of a map folder: its map.osm, else Overpass (real/osm_busbike.json)."""
    osm = Path(map_dir) / "map.osm"
    if osm.exists() and osm.stat().st_size > 0:
        return bus_ways_from_osm(osm)
    if bbox is None:
        bbox = json.loads((Path(map_dir) / "meta.json").read_text())["bbox"]
    return [{"id": w["id"], "sides": sorted(bus_sides(w["tags"])), "oneway": w["tags"].get("oneway") == "yes",
             "geom": w["geom"]} for w in _overpass(Path(map_dir) / "real" / "osm_busbike.json", BUS_QUERY, bbox)]


def _directions(sides, oneway, lefthand=False):
    """Which way a bus lane must run along its OSM way to be one of the shared sides: {"fwd", "bwd"}."""
    near, far = ("left", "right") if lefthand else ("right", "left")
    out = set()
    if near in sides:
        out.add("fwd")
    if far in sides:
        out.add("fwd" if oneway else "bwd")
    return out


def plan_bus_from_lines(lanes, ways_xy, match_m=BUS_MATCH_M, share=SHARE, lefthand=False):
    """{edge: [(lane index, ("allow", ... bicycle))]}: the bus lanes (bus, no cars, no bikes) running along a way
    whose bus lane on that side bikes share, for at least `share` of the lane. lanes: read_lanes()[0]; ways_xy:
    [(sides, oneway, [(x, y)])]."""
    fwd = {"fwd": [], "bwd": []}
    for sides, oneway, pts in ways_xy:
        for d in _directions(set(sides), oneway, lefthand):
            fwd[d].append(pts)
    grids = {d: _SegGrid(v) for d, v in fwd.items() if v}
    patch = {}
    for eid, ls in lanes.items():
        for i, ln in ls.items():
            if not (_allows(ln, "bus") and not _allows(ln, "passenger") and not _allows(ln, "bicycle")):
                continue
            pts = samples(_shape(ln))
            hit = 0
            for x, y, h in pts:
                ok = False
                for d, g in grids.items():
                    for _, x0, y0, x1, y1 in g.near(x, y):
                        if _seg_dist(x, y, x0, y0, x1, y1) > match_m:
                            continue
                        a = abs((h - math.degrees(math.atan2(y1 - y0, x1 - x0)) + 180.0) % 360.0 - 180.0)
                        if (d == "fwd" and a <= MATCH_DEG) or (d == "bwd" and a >= 180.0 - MATCH_DEG):
                            ok = True
                            break
                    if ok:
                        break
                hit += ok
            if pts and hit / len(pts) >= share and ln.get("allow"):
                patch.setdefault(eid, []).append((i, ("allow", ln["allow"] + " bicycle")))
    return patch


def _net_lefthand(net_path):
    with open(net_path, encoding="utf-8", errors="replace") as f:
        head = f.read(4000)
    return 'lefthand="true"' in head


def open_bus_lanes(out, netconvert, extra_args=(), log=print, bbox=None, ways=None):
    """Lets bikes into map.net.xml's bus lanes where OSM says they share them (cycleway[:side]=share_busway: the
    French 'couloir bus-velo', British bus lanes): the OpenDRIVE's restricted lanes lost it (Lyon: the net from OSM
    let bikes into 79 of 79 bus lanes, the one from the OpenDRIVE into none, so SUMO's cyclists rode the car lane
    beside the empty bus lane). Returns the number of lanes opened."""
    import sumolib
    out = Path(out)
    net_path = out / "map.net.xml"
    ways = bus_ways_for(out, bbox) if ways is None else ways
    if not ways:
        return 0
    net = sumolib.net.readNet(str(net_path), withInternal=False, withPedestrianConnections=False)
    xy = [(w["sides"], w["oneway"], [net.convertLonLat2XY(lon, lat) for lat, lon in w["geom"]]) for w in ways]
    lanes, _, _ = read_lanes(net_path)
    patch = plan_bus_from_lines(lanes, xy, lefthand=_net_lefthand(net_path))
    if not patch:
        return 0
    edg = out / "busbike.edg.xml"
    write_patch(patch, edg)
    tmp = out / "map.net.busbike.xml"
    netconvert("--sumo-net-file", str(net_path), "--edge-files", str(edg), "--offset.disable-normalization", "true",
               *extra_args, "-o", str(tmp))
    edg.unlink(missing_ok=True)
    tmp.replace(net_path)
    n = sum(len(v) for v in patch.values())
    log(f"bus lanes: bikes let into {n} bus lanes on {len(patch)} edges where OSM says they share them "
        f"(cycleway=share_busway, {len(ways)} ways)")
    return n


def join(out, netconvert, extra_args=(), log=print):
    """Adds junction_connections() to out/map.net.xml (in place), kept when the bike network does not shrink.
    Returns the number added."""
    out = Path(out)
    net_path = out / "map.net.xml"
    add = junction_connections(net_path)
    if not add:
        return 0
    before = largest_scc(*bike_graph(net_path))
    con = out / "sidepaths.con.xml"
    con.write_text("<connections>\n" + "".join(
        f'  <connection from="{f}" to="{t}" fromLane="{fl}" toLane="{tl}"/>\n' for f, fl, t, tl in add)
        + "</connections>\n")
    tmp = out / "map.net.sidepaths.xml"
    netconvert("--sumo-net-file", str(net_path), "--connection-files", str(con),
               "--offset.disable-normalization", "true", *extra_args, "-o", str(tmp))
    con.unlink(missing_ok=True)
    after = largest_scc(*bike_graph(tmp))
    if len(after) < len(before):
        tmp.unlink(missing_ok=True)
        log(f"bike junctions: {len(add)} connections would shrink the bike network ({len(before)} -> {len(after)} "
            f"edges): not added")
        return 0
    tmp.replace(net_path)
    log(f"bike junctions: {len(add)} connections join the cycle paths at their junctions (bike network "
        f"{len(before)} -> {len(after)} edges)")
    return len(add)


def apply(out, netconvert, extra_args=(), log=print, ways=None, bbox=None):
    """Joins the cycle paths at their junctions (join()), then closes map.net.xml's car lanes on roads where OSM
    says bikes must use the side path (in place), keeping the bike graph's largest strongly connected part. Returns
    the summary (written to the net stamp)."""
    out = Path(out)
    net_path = out / "map.net.xml"
    try:
        bus = open_bus_lanes(out, netconvert, extra_args, log, bbox)
    except Exception as err:  # noqa: BLE001 - the bus lanes stay closed to bikes
        log(f"bus lanes: not opened to bikes ({type(err).__name__}: {err})")
        bus = 0
    joined = join(out, netconvert, extra_args, log)
    if ways is None:
        ways = ways_for(out, bbox)
    if ways:
        patch, summary = plan(net_path, ways)
    else:
        patch, summary = {}, {"version": VERSION, "osm_ways": 0, "edges_closed": 0}
    beside = {e: rows for e, rows in plan_beside_bus_lanes(read_car_edges(net_path)).items() if e not in patch}
    summary.update(connections_added=joined, bus_lanes_opened=bus)
    if not patch and not beside:
        log("side paths: " + (f"{len(ways)} OSM roads ask cyclists to use a side path; no car lane of the net matches"
                              if ways else "no OSM road here asks cyclists to use a side path"))
        return summary
    patch.update(beside)
    lanes, conns, _ = read_lanes(net_path)
    before = largest_scc(*graph_of(lanes, conns))
    lengths = {e: v["length"] for e, v in read_car_edges(net_path).items()}
    patch, kept_open = keep_routes(patch, lanes, conns, lengths)
    kept_open = [e for e in kept_open if e not in beside]
    if kept_open:
        log(f"side paths: {len(kept_open)} edges kept open to bikes (closing them would cut a bike route: the cycle "
            f"path beside them does not go through in the net)")
    beside_kept = [e for e in beside if e in patch]
    patch = {e: v for e, v in patch.items() if e not in beside}
    summary.update(edges_closed=len(patch), lanes_closed=sum(len(v) for v in patch.values()), kept_open=len(kept_open),
                   km_closed=round(sum(lengths.get(e, 0.0) for e in patch) / 1000.0, 2),
                   beside_bus_lanes_closed=len(beside_kept))
    patch.update({e: beside[e] for e in beside_kept})
    if not patch:
        summary["kept"] = False
        return summary
    tmp = out / "map.net.sidepaths.xml"
    write_patch(patch, out / "sidepaths.edg.xml")
    netconvert("--sumo-net-file", str(net_path), "--edge-files", str(out / "sidepaths.edg.xml"),
               "--offset.disable-normalization", "true", *extra_args, "-o", str(tmp))
    (out / "sidepaths.edg.xml").unlink(missing_ok=True)
    n_after, g_after = bike_graph(tmp)
    cut = (before & n_after) - largest_scc(n_after, g_after)     # check of the patched net itself
    if cut:
        tmp.unlink(missing_ok=True)
        log(f"side paths: the patched net cuts {len(cut)} bike edges off: not done")
        summary["kept"] = False
        return summary
    tmp.replace(net_path)
    summary.update(kept=True, bike_routes_before=len(before), bike_routes_after=len(before & n_after))
    if summary["edges_closed"]:
        log(f"side paths: {summary['lanes_closed']} car lanes on {summary['edges_closed']} edges "
            f"({summary['km_closed']} km) closed to bikes where OSM asks cyclists to use the cycle path beside the "
            f"road (bicycle=use_sidepath|no, {len(ways)} ways); every other bike edge still reachable")
    if beside_kept:
        log(f"bus lanes: the car lanes beside the shared bus lane closed to bikes on {len(beside_kept)} edges "
            f"({len(beside) - len(beside_kept)} kept open: the bus lane does not go through)")
    return summary
