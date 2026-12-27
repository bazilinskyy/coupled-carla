"""Buses both ways on one-way streets that let them (contraflow bus lanes; birds77, 2026-12-13).

OpenStreetMap tags a one-way street with a bus lane against the cars oneway=yes + oneway:bus=no (or oneway:psv=no),
busway[:left|:right]=opposite_lane, or lanes:bus:backward / lanes:psv:backward; in Dutch centres this is the
"busbaan in tegenrichting" (Eindhoven's Vestdijk: two lanes north for cars, one lane south for the buses from the
station). A map's OpenDRIVE often keeps only the cars' direction: the Eindhoven twin's Vestdijk has its two car lanes
and no lane south, so transit.py could match only 317 m of the 1.4 km that 11 of its 13 bus lines run south from the
station, cut each line there (MIN_PART_M), and the clip of the bus corridor had no bus in it (twin_drones, birds77
round 3: 0 buses where the timetable runs ~30 an hour at 17:00).

This module gives map.net.xml that lane, for any map:

- the ways: one-way car roads tagged as above, from the map folder's map.osm (generated maps) or from Overpass
  (twins; cached as real/osm_buscontraflow.json), and the OSM bus routes' own tracks (transit.py's relations) in
  their direction of travel: OSM's routes are mapped where the buses really run, its lane tags often are not (the
  Vestdijk: several one-way stretches the southbound routes use carry no oneway:bus tag, one is a separate busway
  way the OpenDRIVE left out). A car edge matched by a route only counts where buses have no edge of their own
  running that way within transit.py's match radius (a parallel carriageway or busway the net has);
- the match: as contraflow.py's for bikes (each one-way car edge sampled along its middle car lane; one that runs
  along such ways in the cars' direction for at least contraflow.SHARE of its samples), and an edge that already has
  a way back for buses (a reverse edge whose lanes buses may use: the OpenDRIVE has the lane there, as on the twin's
  Vestdijk south of the Stationsplein) is left alone;
- the lane: a bus-only reverse edge ("bcf_<edge>") of one BUS_LANE_W lane, from the car edge's end junction to its
  start, beside the leftmost car lane (the right-hand traffic's centre side; the left-hand's mirror), where the real
  bus lane is: OSM counts it in lanes=, the OpenDRIVE left it out, so it lies on the ground beside the modelled
  carriageway (a twin's aerial photo shows the real lane there). Where a cycle track, biking lane or sidewalk lies
  there instead (the OpenDRIVE drew the street without the bus lane's width) and the car edge has two or more car
  lanes, the buses take its inner car lane, closed to cars (TAKEN_SHARE). It joins the existing junctions; the connections
  into it (netconvert adds none from a loaded net's edges) and on from it are written (connections()). Its heights
  follow that car lane's.

transit.py then matches the lines onto it (transit.json is rebuilt with the net: mapbuild.ensure_net).
"""
import json
from pathlib import Path

from . import contraflow as cf

VERSION = 2              # 2 (2026-12-27): only routes with a direction of travel are evidence (route_lines)
BUS_LANE_W = 3.2         # m: a Dutch bus lane (CROW: 3.10-3.25 m)
MATCH_M = 8.0            # a car-lane sample is on a way when its centre line is this near: OSM draws a street with a
#                          contraflow bus lane on the middle of all its lanes, ~6 m from the twin Vestdijk's inner
#                          car lane (contraflow.MATCH_M, 6 m, is for a bike's way on the carriageway itself)
MIN_EDGE_M = 0.0         # every matched car edge gets its bus edge back, also the junction stubs contraflow.py's bikes
#                          skip (MIN_EDGE_M 5 m): without the 3 m and 0.2 m stubs on the twin's Vestdijk the
#                          southbound lines stopped at each
TAKEN_SHARE = 0.3        # a bus lane beside the carriageway covering a bike or foot lane over this share of it goes on
#                          the inner car lane instead (twin Vestdijk: its red two-way cycle path lies where OSM's bus
#                          lane is, 0.6-1.8 m from the line beside the car lanes; buses ran through the cyclists)
CLOSED = "custom1"       # a car lane that became the bus lane: open to no vehicle class anyone uses (netconvert takes
#                          no "all" in a lane's disallow there)
ALLOW = "bus coach taxi emergency"     # who may use it: OSM psv (bus, taxi) and emergency services, as SUMO's bus lanes
ONEWAY = cf.ONEWAY
CAR_ROADS = cf.CAR_ROADS
_W = 'way["highway"~"^(' + CAR_ROADS + ')(_link)?$"]["oneway"~"' + ONEWAY + '"]'
QUERY = ('[out:json][timeout:{t}];('
         + _W + '["oneway:bus"="no"]{b};' + _W + '["oneway:psv"="no"]{b};'
         + _W + '["busway"="opposite_lane"]{b};' + _W + '["busway:left"="opposite_lane"]{b};'
         + _W + '["busway:right"="opposite_lane"]{b};' + _W + '["lanes:bus:backward"]{b};'
         + _W + '["lanes:psv:backward"]{b};'
         + ');out geom;')


def _num(v):
    try:
        return int(str(v).split(";")[0])
    except (TypeError, ValueError):
        return 0


def kind(tags):
    """'lane' when buses may run against the cars of a one-way car road (see the module doc), else None."""
    if not cf._car_road(tags.get("highway")) or not cf._yes(tags.get("oneway")):
        return None
    if tags.get("oneway:bus") == "no" or tags.get("oneway:psv") == "no":
        return "lane"
    if any(tags.get(k) == "opposite_lane" for k in ("busway", "busway:left", "busway:right")):
        return "lane"
    if _num(tags.get("lanes:bus:backward")) > 0 or _num(tags.get("lanes:psv:backward")) > 0:
        return "lane"
    return None


def ways_from_osm(osm_path):
    """[{"id", "tags", "geom": [(lat, lon)]}] of the contraflow bus ways in an OSM XML file."""
    import xml.etree.ElementTree as ET
    nodes, out = {}, []
    for _, el in ET.iterparse(str(osm_path)):
        if el.tag == "node":
            nodes[el.get("id")] = (float(el.get("lat")), float(el.get("lon")))
            el.clear()
        elif el.tag == "way":
            tags = {t.get("k"): t.get("v") for t in el.findall("tag")}
            if kind(tags):
                geom = [nodes[n.get("ref")] for n in el.findall("nd") if n.get("ref") in nodes]
                if len(geom) >= 2:
                    out.append({"id": el.get("id"), "tags": tags, "geom": geom})
            el.clear()
    return out


def ways_for(map_dir, bbox=None):
    """The contraflow bus ways of a map folder: its map.osm when there is one, else Overpass."""
    from .sidepaths import _overpass
    osm = Path(map_dir) / "map.osm"
    if osm.exists() and osm.stat().st_size > 0:
        return ways_from_osm(osm)
    if bbox is None:
        bbox = json.loads((Path(map_dir) / "meta.json").read_text())["bbox"]
    ways = _overpass(Path(map_dir) / "real" / "osm_buscontraflow.json", QUERY, bbox)
    return [w for w in ways if kind(w.get("tags") or {})]


def bus_way_back(edges, e):
    """The edge on which buses can already drive from e's end junction to its start, or None."""
    for oid, o in sorted(edges.items()):
        if o["from"] == e["to"] and o["to"] == e["from"] and o["type"] != "parking":
            if any(cf._allows(ln, "bus") for ln in o["lanes"]):
                return oid
    return None


def bus_shape(e, lefthand=False, width=BUS_LANE_W):
    """The bus lane's line beside car edge e (reversed: in the buses' direction): the leftmost car lane's line moved
    half its width plus half the bus lane's to the centre side (left in right-hand traffic)."""
    cars = cf.car_lanes(e)
    inner = cars[-1]                      # SUMO numbers lanes from the outside (right in right-hand traffic)
    w = float(inner.get("width") or 3.2)
    d = w / 2.0 + width / 2.0
    return cf.offset_line(cf._pts(inner["shape"]), -d if lefthand else d)[::-1]


def _side_paths(edges):
    """[(lane line, half width)] of the lanes for bikes or people only (cycle tracks, the twin's biking lanes,
    sidewalks), where a bus lane beside the carriageway would run over them."""
    out = []
    for e in edges.values():
        for ln in e["lanes"]:
            if not cf._allows(ln, "passenger") and not cf._allows(ln, "bus") and (
                    cf._allows(ln, "bicycle") or cf._allows(ln, "pedestrian")):
                pts = [p[:2] for p in cf._pts(ln.get("shape"))]
                if len(pts) >= 2:
                    out.append((pts, float(ln.get("width") or 2.0) / 2.0))
    return out


def side_taken(shape, paths, grid, width=BUS_LANE_W, overlap_m=0.3):
    """The share of a bus lane's line whose lane would cover a bike or foot lane (paths, _side_paths) by more than
    overlap_m."""
    from .sidepaths import _seg_dist, samples
    sm = samples([p[:2] for p in shape])
    if not sm:
        return 0.0
    hit = 0
    for x, y, _ in sm:
        for li, x0, y0, x1, y1 in grid.near(x, y):
            if _seg_dist(x, y, x0, y0, x1, y1) < width / 2.0 + paths[li][1] - overlap_m:
                hit += 1
                break
    return hit / len(sm)


def plan_from_lines(edges, lines, lefthand=False, share=cf.SHARE):
    """[{"car", "bus", "from", "to", "shape", "way", "existing"}] for the one-way car edges that run along the lines
    ([(pts in the cars' direction, kind, way id)]) in their direction for at least `share` of their samples."""
    import math
    from .sidepaths import _SegGrid, _seg_dist, samples
    grid = _SegGrid([pts for pts, _, _ in lines])
    paths = _side_paths(edges)
    pgrid = _SegGrid([pts for pts, _ in paths])
    out = []
    for eid, e in sorted(cf.one_way_car_edges(edges).items()):
        cars = cf.car_lanes(e)
        mid = cf._pts(cars[len(cars) // 2]["shape"])
        if len(mid) < 2 or cf._length(mid) <= MIN_EDGE_M:
            continue
        pts = samples([p[:2] for p in mid])
        hits = {}
        for x, y, h in pts:
            for li, x0, y0, x1, y1 in grid.near(x, y):
                if _seg_dist(x, y, x0, y0, x1, y1) > MATCH_M:
                    continue
                sh = math.degrees(math.atan2(y1 - y0, x1 - x0))
                if abs((h - sh + 180.0) % 360.0 - 180.0) <= cf.MATCH_DEG:
                    hits[li] = hits.get(li, 0) + 1
                    break
        if not pts or sum(hits.values()) < share * len(pts):
            continue
        li = max(hits, key=hits.get)
        back = bus_way_back(edges, e)
        if back is not None:
            out.append({"car": eid, "bus": back, "from": e["to"], "to": e["from"], "shape": None,
                        "way": lines[li][2], "kind": lines[li][1], "existing": True})
            continue
        shape, takes = bus_shape(e, lefthand), None
        if len(cars) >= 2 and side_taken(shape, paths, pgrid) >= TAKEN_SHARE:
            inner = cars[-1]          # beside the carriageway lies a cycle track or sidewalk: the inner car lane it is
            shape, takes = [tuple(p) for p in cf._pts(inner["shape"])][::-1], int(inner["index"])
        out.append({"car": eid, "bus": f"bcf_{eid}", "from": e["to"], "to": e["from"], "shape": shape,
                    "takes_lane": takes, "way": lines[li][2], "kind": lines[li][1], "existing": False,
                    "speed": max(float(ln.get("speed") or 8.33) for ln in cars)})
    return out


def route_lines(net, map_dir, bbox):
    """[(pts in the cars' direction, "route", id)]: the OSM bus routes' tracks (real/osm_transit.json, transit.py's
    relations) reversed, so that a one-way car edge they run against matches them as a tagged way would. Only those
    that are one direction of travel (public_transport:version=2): the others' direction is a guess, and half the time
    it sent buses against the cars where no such lane exists (Chernihiv's prospekt Myru, over the grass; 51 streets of
    Midtown New York; film82, 2026-12-27)."""
    from . import transit
    rels = transit.parse_relations(transit.osm_routes(bbox, Path(map_dir) / "real" / "osm_transit.json"))
    return [([net.convertLonLat2XY(lon, lat) for lat, lon in piece][::-1], "route", f"r{line['osm_id']}.{k}")
            for line in rels if line["directed"] for k, piece in enumerate(line["pieces"])]


def buses_have_way(net, e, share=cf.SHARE):
    """Whether buses already have an edge running against car edge e within transit.py's match radius along at
    least 1 - share of it (a parallel carriageway or busway the net has: then a route along it is no evidence)."""
    from . import transit
    from .sidepaths import samples
    cars = cf.car_lanes(e)
    pts = [p[:2] for p in cf._pts(cars[len(cars) // 2]["shape"])][::-1]
    sm = samples(pts)
    if not sm:
        return False
    have = 0
    for x, y, h in sm:
        import math
        dx, dy = math.cos(math.radians(h)), math.sin(math.radians(h))
        if transit._nearest_edges([(x - dx, y - dy), (x, y), (x + dx, y + dy)], net):
            have += 1
    return have > (1.0 - share) * len(sm)


def plan(net_path, ways, lefthand=False, map_dir=None, bbox=None):
    import sumolib
    net = sumolib.net.readNet(str(net_path), withInternal=False, withPedestrianConnections=False)
    lines = [([net.convertLonLat2XY(lon, lat) for lat, lon in cf.car_line(w["geom"], w["tags"])], kind(w["tags"]),
              str(w["id"])) for w in ways]
    if map_dir is not None and bbox is not None:
        lines += route_lines(net, map_dir, bbox)
    edges = cf.read_edges(net_path)
    rows = plan_from_lines(edges, lines, lefthand)
    return [r for r in rows if r["kind"] != "route" or r["existing"] or not buses_have_way(net, edges[r["car"]])]


def edge_xml(rows):
    lines = ["<edges>"]
    for r in rows:
        shape = " ".join(",".join(f"{v:.2f}" for v in p) for p in r["shape"])
        lines.append(f'  <edge id="{r["bus"]}" from="{r["from"]}" to="{r["to"]}" numLanes="1" '
                     f'speed="{r.get("speed", 8.33):.2f}" width="{BUS_LANE_W}" allow="{ALLOW}" priority="1" '
                     f'spreadType="center" type="buscontraflow" shape="{shape}"/>')
        if r.get("takes_lane") is not None:       # the car lane the buses run on against the cars: closed to cars
            lines.append(f'  <edge id="{r["car"]}"><lane index="{r["takes_lane"]}" allow="{CLOSED}"/></edge>')
    lines.append("</edges>")
    return "\n".join(lines) + "\n"


def connections(edges, rows, max_turn=150.0):
    """[(from, from lane, to, to lane)] into and out of the new bus edges: netconvert guesses the new edge's way on
    but adds no connection into it from the loaded net's edges. Each edge buses may use that ends at a bus edge's
    start leads into it from its leftmost lane buses may use (the inner side: right-hand traffic; the bus changes
    lanes before the junction), and the bus edge leads on into each edge buses may use from its end, but not straight
    back along its own car edge or a hairpin (turn over max_turn degrees)."""
    import math

    def bus_lanes(e):
        return [int(ln["index"]) for ln in e["lanes"] if cf._allows(ln, "bus")]

    def heading(pts, at_end):
        (x0, y0), (x1, y1) = (pts[-2][:2], pts[-1][:2]) if at_end else (pts[0][:2], pts[1][:2])
        return math.degrees(math.atan2(y1 - y0, x1 - x0))

    def turn(a_pts, b_pts):
        return abs((heading(b_pts, False) - heading(a_pts, True) + 180.0) % 360.0 - 180.0)

    def line(e):
        return cf._pts(e["lanes"][len(e["lanes"]) // 2]["shape"])
    new = {r["bus"]: r for r in rows}
    out = []
    for r in rows:
        bus_pts = r["shape"]
        for fid, f in sorted(edges.items()):
            if fid in new or f["to"] != r["from"] or fid == r["car"] or not bus_lanes(f):
                continue
            if f["from"] == r["to"] or len(line(f)) < 2 or turn(line(f), bus_pts) > max_turn:
                continue
            out.append((fid, max(bus_lanes(f)), r["bus"], 0))
        for tid, t in sorted(edges.items()):
            if tid in new or t["from"] != r["to"] or tid == r["car"] or not bus_lanes(t):
                continue
            if t["to"] == r["from"] or len(line(t)) < 2 or turn(bus_pts, line(t)) > max_turn:
                continue
            out.append((r["bus"], 0, tid, min(bus_lanes(t))))
    # bus edge to bus edge along a street (both new)
    for a in rows:
        for b in rows:
            if a is not b and a["to"] == b["from"] and b["to"] != a["from"] and turn(a["shape"], b["shape"]) <= max_turn:
                out.append((a["bus"], 0, b["bus"], 0))
    return sorted(set(out))


def moved_connections(conns, rows):
    """[(from, from lane, to, to lane)] that keep the traffic of a car lane the buses took (rows' takes_lane) going:
    each connection from or into that lane again from or into the car lane beside it, unless that one exists (the
    twin's Vestdijk edge -174 led into -428 from its inner lane only: buses teleported after the lane closed)."""
    have = set(conns)
    out = []
    for r in rows:
        k = r.get("takes_lane")
        if k is None or k < 1:
            continue
        for f, fl, t, tl in conns:
            if f == r["car"] and fl == k and (f, k - 1, t, tl) not in have:
                out.append((f, k - 1, t, tl))
            if t == r["car"] and tl == k and (f, fl, t, k - 1) not in have:
                out.append((f, fl, t, k - 1))
    return sorted(set(out))


def con_xml(cons):
    return "<connections>\n" + "".join(f'  <connection from="{f}" to="{t}" fromLane="{fl}" toLane="{tl}"/>\n'
                                       for f, fl, t, tl in cons) + "</connections>\n"


def _bus_graph(net_path, vclass="bus"):
    """(edges vclass may use, {edge: next edges}) from a net's connections."""
    import xml.etree.ElementTree as ET
    ok, g = set(), {}
    for _, el in ET.iterparse(str(net_path)):
        if el.tag == "edge" and el.get("function") != "internal":
            if any(cf._allows(dict(ln.attrib), vclass) for ln in el.findall("lane")):
                ok.add(el.get("id"))
            el.clear()
        elif el.tag == "connection":
            g.setdefault(el.get("from"), set()).add(el.get("to"))
    return ok, {f: {t for t in ts if t in ok} for f, ts in g.items() if f in ok}


def apply(out, netconvert, extra_args=(), log=print, ways=None, bbox=None, lefthand=False):
    """Adds the contraflow bus edges to out/map.net.xml (in place). Returns the summary (written to the net stamp)."""
    from .sidepaths import largest_scc
    out = Path(out)
    net_path = out / "map.net.xml"
    if ways is None:
        ways = ways_for(out, bbox)
    if bbox is None and (out / "meta.json").exists():
        bbox = json.loads((out / "meta.json").read_text()).get("bbox")
    summary = {"version": VERSION, "osm_ways": len(ways), "edges_added": 0}
    try:
        pairs = plan(net_path, ways, lefthand, out, bbox) if (ways or bbox) else []
    except Exception as err:  # noqa: BLE001 - the routes not read (offline, no relations): the tagged ways only
        log(f"contraflow bus lanes: bus routes not used ({type(err).__name__}: {err})")
        pairs = plan(net_path, ways, lefthand) if ways else []
    summary["from_routes"] = sum(1 for r in pairs if r["kind"] == "route" and not r["existing"])
    rows = [r for r in pairs if not r["existing"]]
    summary["existing"] = sum(r["existing"] for r in pairs)
    if not rows:
        log("contraflow bus lanes: " + (
            f"{len(ways)} OSM one-way streets let buses run both ways and no bus route runs against the cars where "
            f"the net has no bus edge back ({summary['existing']} edges have one)"))
        return summary
    n0, g0 = _bus_graph(net_path)
    before = largest_scc(n0, g0)
    c0 = largest_scc(*_bus_graph(net_path, "passenger"))
    (out / "buscontraflow.edg.xml").write_text(edge_xml(rows))
    from .sidepaths import read_lanes
    cons = connections(cf.read_edges(net_path), rows)
    if any(r.get("takes_lane") is not None for r in rows):
        _, conns, _ = read_lanes(net_path)
        cons = sorted(set(cons) | set(moved_connections([tuple(c) for c in conns], rows)))
    (out / "buscontraflow.con.xml").write_text(con_xml(cons))
    tmp = out / "map.net.buscontraflow.xml"
    netconvert("--sumo-net-file", str(net_path), "--edge-files", str(out / "buscontraflow.edg.xml"),
               "--connection-files", str(out / "buscontraflow.con.xml"),
               "--offset.disable-normalization", "true", *extra_args, "-o", str(tmp))
    n1, g1 = _bus_graph(tmp)
    after = largest_scc(n1, g1)
    c1 = largest_scc(*_bus_graph(tmp, "passenger"))
    if c0 - c1:
        tmp.unlink(missing_ok=True)
        log(f"contraflow bus lanes: the patched net cuts {len(c0 - c1)} car edges off: not done")
        summary["kept"] = False
        return summary
    if before - after:
        tmp.unlink(missing_ok=True)
        log(f"contraflow bus lanes: the patched net cuts {len(before - after)} bus edges off: not done")
        summary["kept"] = False
        return summary
    tmp.replace(net_path)
    km = sum(cf._length(r["shape"]) for r in rows) / 1000.0
    matched = {r["way"] for r in rows if r["kind"] != "route"}
    summary.update(kept=True, edges_added=len(rows), ways_matched=len(matched), km=round(km, 2),
                   connections=len(cons), bus_scc=[len(before), len(after)],
                   car_lanes_taken=sum(r.get("takes_lane") is not None for r in rows))
    log(f"contraflow bus lanes: {len(rows)} bus edges ({summary['km']} km) against the cars on {len(matched)} of "
        f"{len(ways)} OSM one-way streets with a bus lane the other way ({summary['from_routes']} edges where an OSM bus route "
        f"runs against the cars)"
        + (f"; {summary['existing']} edges had a bus edge back already" if summary["existing"] else "")
        + f"; {summary['car_lanes_taken']} on the inner car lane (a cycle track or sidewalk lies beside the carriageway)"
        + f"; buses' largest connected network {len(before)} -> {len(after)} edges, cars' {len(c0)} -> {len(c1)}")
    return summary
