"""Road markings of the place: stop lines, lane arrows and painted crossings, from the map's own traffic data.

Before (2026-12-12, Pavlo on eindhoven_rush_hour and eindhoven_pedestrian_ehmi: "no road marking make things look
not realistic"; on twin_shibuya the scramble without stop lines): a map generated from OSM got lane lines only where
CARLA's OpenDRIVE generator draws the OpenDRIVE roadMarks, and no crosswalk, stop line or arrow at all; the CARLA 1.0
twins have their crossings and lane lines baked in (carla-digitaltwins), but no stop line and no arrow. Now:

- **stop lines** across every lane that waits at a signal or a stop sign: SUMO's net says which (a connection with a
  traffic light, or state "s"/"w": stop sign, all-way stop), at the lane's own stop position (its stopOffset, as
  stoplines.py puts it before the crosswalk, so the painted line is where SUMO's cars and the autopilot stop), the
  country's depth (STYLES), laid as 1 m pieces over the lane's width (SM_CC_Any_StopLine<cm>); on a cycle lane or
  track only where a light controls it;
- **lane arrows** on the lanes of an approach with two lanes or more: the lane's own turn:lanes value from OSM where
  the way has one (the real marking; "none" = no arrow), else, at a signal only (multi-lane signalised approaches
  carry arrows in every country here; elsewhere OSM must say so), the directions SUMO's connections give the lane;
  one arrow the country's ARROW_GAP_M before the stop line, a second REPEAT_M further back where the lane is long
  enough (SM_CC_Any_Arrow_<kind>, 5 m, scaled to the country's length);
- **crossings on maps without baked ones** (maps generated from OSM): every OSM crossing node painted as OSM maps it
  (crossing:markings, crossing=*; the country's default for a signalised crossing where nothing is tagged): zebras as
  OpenDRIVE crosswalk objects added to the OpenDRIVE text CARLA generates the world from (CARLA 1.0's generator draws
  their bars, clipped to the outline, on the road's height: crosswalk_objects()), block and dash crossings as two rows
  of SM_CC_NL_BlockMarking along their edges (scenery items). Their width is OSM's width / crossing:width, else
  the country's.

Everything is scenery (kind "marking", feature "road_markings", added to built maps before their next trial by
sceneryfeatures), so it needs no re-bake and no rebuild; it needs the CoupledCarla street content (tools/
street_props.py + ue_street_props.py on CARLA 1.0). CARLA 0.9.16 cannot load new meshes (streetlook.py): there the
crosswalk objects are still drawn by servers whose generator draws crosswalks; the props are missing.

Provenance: stop lines inferred/sumo_signals (positions from the signal data the net was built with), arrows
inferred/osm_turn_lanes (OSM's turn:lanes) or inferred/lane_connections, crossings inferred/osm_crossing. Every
dimension comes from STYLES (national marking rules, approximate where marked so).
"""
from __future__ import annotations

import json
import math
import re
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

ARROW_REF_M = 5.0           # the arrow meshes' length (tools/street_props.lane_arrow)
STOP_PIECE_M = 1.0          # a stop-line piece across the lane (tools/street_props.stop_line)
STOP_DEPTHS = (30, 40, 45, 50, 60)      # cm: the stop-line meshes there are
ARROW_KINDS = ("Through", "Left", "Right", "ThroughLeft", "ThroughRight", "LeftRight", "All")
MIN_ARROW_LANES = 2         # arrows on approaches with this many lanes or more (one lane: the road says it)
OSM_REACH_M = 15.0          # an OSM way with turn:lanes this close to a lane's end, running its way, is its way
JUNCTION_REACH_M = 4.0      # an OSM crossing node this far past a road's end still crosses that road
MIN_ACROSS_M = 1.6          # narrower: no crosswalk object (CARLA's zebra bars are 0.4 m with 0.4 m gaps: 1 m gave one bar, a
                            # lane dash, in the lyon render of round 3; netconvert
                            # draws many cycleways 1 m wide); the outline keeps its longest edge across the road
CROSS_REACH_M = 12.0        # an OSM crossing node this close to a road's reference line crosses that road
VERSION = 1


@dataclass(frozen=True)
class Style:
    """A country's marking dimensions. stop_m: stop line depth; arrow_m: lane arrow length; arrow_gap_m: from the
    stop line to the first arrow's tip; repeat_m: the second arrow this far behind the first (tip to tip);
    crossing_m: a crossing's width along the road where OSM gives none; signal_crossing: how a signalised
    crossing with no crossing:markings tag is painted ("zebra", "dots", "dashes", "lines"); source: where the
    numbers come from; zebra_m: a zebra's width along the road where OSM gives none (0: crossing_m)."""
    stop_m: float = 0.40
    arrow_m: float = 5.0
    arrow_gap_m: float = 4.0
    repeat_m: float = 30.0
    crossing_m: float = 4.0
    signal_crossing: str = "zebra"
    source: str = "approximate (Vienna Convention practice)"
    zebra_m: float = 0.0


STYLES = {
    # Netherlands: RVV 1990 / BABW, CROW publicatie 207 (markeringen): stopstreep 0.30 m; voorsorteerpijlen 5 m
    # binnen de bebouwde kom; a signalised pedestrian crossing has two lines of blocks, not a zebra (a zebra gives
    # pedestrians priority, RVV art. 49); a zebrapad at least 4 m wide, bars 0.4-0.6 m (BABW, as e.g. gemeente
    # Leudal's beleidskader zichtbare zebra's 2026 par. 4.1 quotes it), on 30 and 50 km/h roads; no stop line and no
    # haaientanden before it (the BABW has none for a zebra; haaientanden mean B6, give way at a junction).
    "NLD": Style(0.30, 5.0, 4.0, 30.0, 3.0, "dots", "RVV 1990 / BABW, CROW 207 (approximate)", zebra_m=4.0),
    # Germany, Austria: RMS (Haltlinie 0.50 m, Richtungspfeil 5 m innerorts); signalised crossings: Furt (dashes)
    "DEU": Style(0.50, 5.0, 4.0, 30.0, 4.0, "dashes", "RMS 1980/2019 (approximate)"),
    "AUT": Style(0.50, 5.0, 4.0, 30.0, 4.0, "dashes", "BodenmarkierungsV (approximate)"),
    # Switzerland: SN 640 850 (Haltelinie 0.50 m); crossings yellow in reality (paint is white here)
    "CHE": Style(0.50, 5.0, 4.0, 30.0, 4.0, "zebra", "SN 640 850 (approximate; Swiss crossings are yellow)"),
    # Japan: 道路標識、区画線及び道路標示に関する命令 別表第六: 停止線 0.30-0.45 m, 進行方向別通行区分 5 m (3 m on
    # narrow roads), 横断歩道 4 m wide (wider at large junctions: the Shibuya scramble 7-12 m)
    "JPN": Style(0.45, 5.0, 5.0, 30.0, 4.0, "zebra", "標識令 別表第六 (approximate)"),
    # USA: MUTCD 2009 §3B.16 stop line 12-24 in (0.6 m in cities), §3B.20 lane-use arrows 8 ft (2.4 m) urban;
    # crosswalks 6-15 ft (continental bars in New York)
    "USA": Style(0.60, 2.5, 3.0, 25.0, 4.0, "zebra", "MUTCD 2009 (approximate)"),
    # United Kingdom: TSRGD 2016 (stop line at signals 0.2-0.3 m; arrows 4 m at low speed); signalised crossings:
    # two lines of studs / dashes, no zebra
    "GBR": Style(0.30, 4.0, 4.0, 25.0, 3.0, "dashes", "TSRGD 2016 (approximate)"),
    # Spain: Norma 8.2-IC (línea de detención M-4.1 0.40 m; flechas M-5.2 5 m urbanas); pasos de peatones 4 m
    "ESP": Style(0.40, 5.0, 4.0, 30.0, 4.0, "zebra", "Norma 8.2-IC (approximate)"),
    # France: IISR 7e partie (ligne d'arrêt 0.50 m; flèches 4 m en agglomération)
    "FRA": Style(0.50, 4.0, 4.0, 25.0, 4.0, "zebra", "IISR 7e partie (approximate)"),
    # Finland: Liikennevirasto (pysäytysviiva 0.50 m)
    "FIN": Style(0.50, 5.0, 4.0, 30.0, 4.0, "zebra", "Väylävirasto ohje (approximate)"),
}
DEFAULT = Style()


def style(iso3):
    """The marking style of a country (ISO 3166 alpha-3); DEFAULT elsewhere."""
    return STYLES.get((iso3 or "").upper(), DEFAULT)


def stop_mesh(depth_m):
    """The stop-line piece mesh nearest a depth."""
    cm = min(STOP_DEPTHS, key=lambda d: abs(d - depth_m * 100))
    return f"SM_CC_Any_StopLine{cm}"


# --- the net -------------------------------------------------------------------------------------------------------

VEHICLES = {"passenger", "bus", "taxi", "delivery", "truck", "trailer", "coach", "motorcycle", "evehicle"}


def read_net(net_file):
    """({lane id: {"edge", "index", "width", "shape": [(x, y)], "length", "allow": set|None, "disallow": set,
    "stop": stopOffset}}, {lane id: [(to lane, dir, state, tl)]}, {edge: [lane ids]}) of a SUMO net's normal
    lanes."""
    lanes, conns, edges = {}, {}, {}
    edge = None
    for ev, el in ET.iterparse(str(net_file), events=("start", "end")):
        if ev == "start":
            if el.tag == "edge":
                edge = None if el.get("function") else el.get("id")
            continue
        if el.tag == "lane" and edge is not None:
            shape = [tuple(float(v) for v in p.split(",")[:2]) for p in el.get("shape", "").split()]
            if len(shape) >= 2:
                so = el.find("stopOffset")
                lanes[el.get("id")] = {
                    "edge": edge, "index": int(el.get("index", 0)), "width": float(el.get("width", 3.2)),
                    "shape": shape, "length": float(el.get("length", 0)),
                    "allow": set(el.get("allow").split()) if el.get("allow") else None,
                    "disallow": set((el.get("disallow") or "").split()),
                    "stop": float(so.get("value", 0)) if so is not None else 0.0}
                edges.setdefault(edge, []).append(el.get("id"))
        elif el.tag == "edge":
            edge = None
        elif el.tag == "connection":
            if not el.get("from", "").startswith(":"):
                a, b = f"{el.get('from')}_{el.get('fromLane')}", f"{el.get('to')}_{el.get('toLane')}"
                conns.setdefault(a, []).append((b, el.get("dir", "s"), el.get("state", "M"), el.get("tl")))
            el.clear()
        elif el.tag == "junction":
            el.clear()
    return lanes, conns, edges


def allows(lane, cls):
    a = lane["allow"]
    return (cls in a) if a is not None else (cls not in lane["disallow"] and "all" not in lane["disallow"])


def is_car_lane(lane):
    """A lane general traffic drives (not a bus-, bike- or pedestrian-only lane)."""
    return allows(lane, "passenger")


def is_road_lane(lane):
    """A lane any vehicle or cyclist uses (stop lines go on bus and cycle lanes too)."""
    return any(allows(lane, c) for c in VEHICLES | {"bicycle"})


def arrow_kind(dirs):
    """The arrow of a set of turn directions ("left", "through", "right"; others ignored), or None."""
    d = set(dirs) & {"left", "through", "right"}
    if not d:
        return None
    if d == {"left", "through", "right"}:
        return "All"
    return "".join(n for k, n in (("through", "Through"), ("left", "Left"), ("right", "Right")) if k in d)


SUMO_DIR = {"s": "through", "l": "left", "L": "left", "r": "right", "R": "right"}      # t, T: turnarounds, no arrow
OSM_DIR = {"through": "through", "left": "left", "slight_left": "left", "sharp_left": "left", "right": "right",
           "slight_right": "right", "sharp_right": "right"}


def osm_turn(value):
    """OSM's turn value of one lane ("left;through") -> set of directions, None for "none"/"" (no arrow) and for
    merges and turnarounds alone."""
    parts = [p.strip() for p in (value or "").split(";")]
    d = {OSM_DIR[p] for p in parts if p in OSM_DIR}
    return d or None


def point_back(shape, back):
    """(x, y, ux, uy): `back` m before the end of a polyline and the direction of travel there (stoplines.py)."""
    from .stoplines import point_back as pb
    return pb([shape], back)


# --- OSM turn:lanes ------------------------------------------------------------------------------------------------

def osm_lane_ways(map_dir, to_xy):
    """[(polyline [(x, y)] in OpenDRIVE x, y, forward lane turns [str], backward lane turns [str])] of the map's OSM
    ways with turn:lanes: map.osm (a generated map), else real/osm_lanes.json (Overpass JSON with geometry; fetched
    by fetch_osm_lanes). The lists run left to right in each way's direction of travel."""
    mdir = Path(map_dir)
    out = []

    def add(pts, t):
        one = t.get("oneway") in ("yes", "1", "true") or t.get("junction") in ("roundabout", "circular") or \
            t.get("highway") in ("motorway", "motorway_link")
        if t.get("oneway") == "-1":
            pts, fw, bw = pts[::-1], t.get("turn:lanes"), None
        elif one:
            fw, bw = t.get("turn:lanes") or t.get("turn:lanes:forward"), None
        else:       # a two-way road: only the directed keys (plain turn:lanes there is ambiguous)
            fw, bw = t.get("turn:lanes:forward"), t.get("turn:lanes:backward")
        if (fw or bw) and len(pts) >= 2:
            out.append((pts, fw.split("|") if fw else None, bw.split("|") if bw else None))

    osm = mdir / "map.osm"
    cache = mdir / "real" / "osm_lanes.json"
    if osm.exists():
        nodes, cur, tags, refs = {}, None, {}, []
        for ev, el in ET.iterparse(str(osm), events=("start", "end")):
            if ev == "start":
                if el.tag in ("node", "way"):
                    cur, tags, refs = el.tag, {}, []
                continue
            if el.tag == "tag" and cur:
                tags[el.get("k")] = el.get("v")
            elif el.tag == "nd" and cur == "way":
                refs.append(el.get("ref"))
            elif el.tag == "node":
                nodes[el.get("id")] = (float(el.get("lat")), float(el.get("lon")))
                cur = None
                el.clear()
            elif el.tag == "way":
                if any(k.startswith("turn:lanes") for k in tags) and "highway" in tags:
                    pts = [to_xy(*nodes[r]) for r in refs if r in nodes]
                    add(pts, tags)
                cur = None
                el.clear()
    elif cache.exists():
        for e in json.loads(cache.read_text()).get("elements", []):
            t = e.get("tags") or {}
            if e.get("type") == "way" and e.get("geometry") and any(k.startswith("turn:lanes") for k in t):
                add([to_xy(g["lat"], g["lon"]) for g in e["geometry"]], t)
    return out


OVERPASS_LANES = """[out:json][timeout:120];
(
  way["highway"]["turn:lanes"]({s},{w},{n},{e});
  way["highway"]["turn:lanes:forward"]({s},{w},{n},{e});
  way["highway"]["turn:lanes:backward"]({s},{w},{n},{e});
);
out tags geom;"""


def fetch_osm_lanes(map_dir, bbox, log=print):
    """real/osm_lanes.json (OSM ways with turn:lanes, Overpass) for a map without map.osm (a twin)."""
    path = Path(map_dir) / "real" / "osm_lanes.json"
    if path.exists() or (Path(map_dir) / "map.osm").exists():
        return path
    from .realworld import overpass_json
    s, w, n, e = bbox
    data = overpass_json(OVERPASS_LANES.format(s=s, w=w, n=n, e=e))
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data))
    log(f"road markings: {len(data.get('elements', []))} OSM ways with turn:lanes cached in {path}")
    return path


def _seg_match(pts, x, y, ux, uy, reach):
    """(distance, +1 forward / -1 backward) of the polyline segment nearest (x, y) whose direction is within 30
    degrees of (ux, uy) or its opposite, or None."""
    best = None
    for (x0, y0), (x1, y1) in zip(pts[:-1], pts[1:]):
        dx, dy = x1 - x0, y1 - y0
        L2 = dx * dx + dy * dy
        if L2 < 1e-6:
            continue
        t = max(0.0, min(1.0, ((x - x0) * dx + (y - y0) * dy) / L2))
        d = math.hypot(x - x0 - t * dx, y - y0 - t * dy)
        if d > reach or (best and d >= best[0]):
            continue
        L = math.sqrt(L2)
        c = (dx * ux + dy * uy) / L
        if c > 0.866:
            best = (d, 1)
        elif c < -0.866:
            best = (d, -1)
    return best


def lane_turns(ways, x, y, ux, uy, n_lanes, reach=OSM_REACH_M):
    """The OSM turn values (left to right in the direction of travel) of the way under an approach's end at
    (x, y) heading (ux, uy) with n_lanes lanes, or None (no way, or OSM counts other lanes)."""
    best = None
    for pts, fw, bw in ways:
        m = _seg_match(pts, x, y, ux, uy, reach)
        if not m:
            continue
        turns = fw if m[1] > 0 else bw
        if turns and (best is None or m[0] < best[0]):
            best = (m[0], turns)
    if best is None or len(best[1]) != n_lanes:
        return None
    return best[1]


# --- the plan ------------------------------------------------------------------------------------------------------

def upstream_shapes(net_lanes, lid):
    """The polylines of a lane and of the lanes it simply continues (one lane in, one way on, no signal), nearest first
    (stoplines.net_lanes; the junction lanes between them too): netconvert cuts a street into edges, some under 1 m
    long at a signal, so an approach is often longer than its last lane. Stops where lanes merge or split."""
    shapes, cur, seen = [net_lanes[lid]["shape"]], lid, {lid}
    while True:
        preds = net_lanes[cur]["preds"]
        if len(preds) != 1 or preds[0] in seen:
            return shapes
        p = preds[0]
        if net_lanes[p]["tls"] or len(net_lanes[p]["succs"]) != 1:
            return shapes
        shapes += [net_lanes[v]["shape"] for v in reversed(net_lanes[cur]["via"].get(p, ()))]
        shapes.append(net_lanes[p]["shape"])
        seen.add(p)
        cur = p


def _length(shapes):
    return sum(math.dist(a, b) for shape in shapes for a, b in zip(shape, shape[1:]))


def plan(map_dir, iso3=None, net_file=None, lefthand=False, osm_ways=None, offsets=None, log=print):
    """{"stop_lines": [...], "arrows": [...]} of a built map, in OpenDRIVE x, y (CARLA = (x, -y)):
    stop line: {"x", "y", "yaw" (deg, direction of travel, OpenDRIVE frame), "width" (lane), "depth", "lane",
    "why": "signal"|"stop"}; arrow: {"x", "y" (centre), "yaw", "kind", "scale", "lane", "source"}.
    offsets: {lane: stop offset} (default: the net's own stopOffsets and stoplines.py's)."""
    from . import stoplines
    mdir = Path(map_dir)
    net_file = Path(net_file or mdir / "map.net.xml")
    st = style(iso3)
    lanes, conns, edges = read_net(net_file)
    nl, _, _ = stoplines.net_lanes(net_file)
    # a left-hand net says so itself (netconvert --lefthand): a map whose config does not still has its lanes' order
    lefthand = lefthand or stoplines.net_lefthand(net_file)
    shift = stoplines.net_shift(mdir, net_file)
    if offsets is None:
        offsets = {k: v["stop"] for k, v in lanes.items() if v["stop"] > 0}
        try:
            _, aps, _ = stoplines.plan(mdir, net_file, log=lambda *a: None)
            for k, v in stoplines.offsets(aps).items():
                offsets[k] = max(offsets.get(k, 0.0), v)
        except Exception as err:  # noqa: BLE001 - no crosswalks known: stop lines at the lanes' ends
            log(f"road markings: stop offsets not computed ({type(err).__name__}: {err})")
    ways = osm_ways or []
    stops, arrows = [], []
    for lid, ln in lanes.items():
        cs = conns.get(lid)
        if not cs or not is_road_lane(ln):
            continue
        off = offsets.get(lid, 0.0)
        signal = any(c[3] for c in cs)
        stop_sign = any(c[2] in ("s", "w") for c in cs)
        shapes = upstream_shapes(nl, lid)
        reach = _length(shapes)
        # a stop offset longer than the lane is on the lanes before it: along their bends, not straight on
        x, y, ux, uy = stoplines.point_back(shapes, off)
        x, y = x - shift[0], y - shift[1]
        yaw = math.degrees(math.atan2(uy, ux))
        # a cycle lane or track has a line only where a light controls it (not for a give-way or an all-way stop)
        if signal or (stop_sign and any(allows(ln, c) for c in VEHICLES)):
            stops.append({"x": round(x, 2), "y": round(y, 2), "yaw": round(yaw, 1), "width": ln["width"],
                          "depth": st.stop_m, "lane": lid, "why": "signal" if signal else "stop"})
        # arrows: general traffic lanes of an approach of MIN_ARROW_LANES or more car lanes; a lane that only runs
        # on into the next one is part of that approach (upstream_shapes), not one of its own
        if not is_car_lane(ln) or not (signal or ways) or stoplines._plain_join(nl, lid):
            continue
        car = sorted((lanes[k] for k in edges.get(ln["edge"], ()) if is_car_lane(lanes[k])),
                     key=lambda v: v["index"])
        if len(car) < MIN_ARROW_LANES:
            continue
        dirs = {SUMO_DIR[c[1]] for c in cs if c[1] in SUMO_DIR}
        source = "lane_connections"
        order = car if lefthand else car[::-1]        # left to right in the direction of travel
        turns = lane_turns(ways, x, y, ux, uy, len(order)) if ways else None
        if turns is None and not signal:
            continue                                    # no OSM turn:lanes: arrows only where a signal is
        if turns is not None:
            k = next(i for i, v in enumerate(order) if v is ln)
            got = osm_turn(turns[k])
            source = "osm_turn_lanes"
            if got is None:
                continue                                # OSM: none / empty = no arrow on this lane
            dirs = got
        kind = arrow_kind(dirs)
        if kind is None:
            continue
        L = st.arrow_m
        for n, back in enumerate((off + st.arrow_gap_m, off + st.arrow_gap_m + st.repeat_m)):
            if back + L > reach - 1.0:
                break
            cx, cy, vx, vy = stoplines.point_back(shapes, back + L / 2)
            arrows.append({"x": round(cx - shift[0], 2), "y": round(cy - shift[1], 2),
                           "yaw": round(math.degrees(math.atan2(vy, vx)), 1), "kind": kind,
                           "scale": round(L / ARROW_REF_M, 3), "lane": lid, "source": source, "n": n})
    return {"stop_lines": stops, "arrows": arrows, "style": st.source}


def stop_pieces(stop):
    """[(x, y)] centres of the STOP_PIECE_M pieces covering a stop line's lane width (OpenDRIVE x, y)."""
    w = stop["width"]
    n = max(1, math.ceil((w - 0.05) / (STOP_PIECE_M * 0.95)))
    r = math.radians(stop["yaw"])
    nx, ny = -math.sin(r), math.cos(r)
    half = max(0.0, w / 2 - STOP_PIECE_M / 2)
    ts = [0.0] if n == 1 else [-half + 2 * half * i / (n - 1) for i in range(n)]
    return [(stop["x"] + nx * t, stop["y"] + ny * t) for t in ts]


# --- crossings -----------------------------------------------------------------------------------------------------

ZEBRA = ("zebra", "ladder", "ladder:skewed", "ladder:paired", "yes", "marked")


def crossing_paint(tags, st):
    """How an OSM crossing node is painted: "zebra", "dots", "dashes", "lines" or None (as carla-digitaltwins'
    export.ue.crossing_pattern: crossing:markings wins, then crossing=*, then the country's signalised default)."""
    t = tags or {}
    for m in str(t.get("crossing:markings") or "").split(";"):
        m = m.strip().lower()
        if m in ("no", "surface", "pictograms"):
            return None
        if m.startswith("zebra") or m.startswith("ladder") or m in ("yes", "marked"):
            return "zebra"
        if m in ("dots", "dashes"):
            return m
        if m.startswith("lines"):
            return "lines"
    c = str(t.get("crossing") or "").lower()
    if c in ("unmarked", "no", "informal"):
        return None
    if c == "traffic_signals":
        return st.signal_crossing
    return "zebra" if c in ("zebra", "marked", "uncontrolled", "") or t.get("highway") == "crossing" else None


def _num(v):
    try:
        return float(re.findall(r"[\d.]+", str(v))[0])
    except (IndexError, ValueError):
        return None


def osm_crossing_nodes(map_dir, to_xy, iso3=None):
    """[{"x", "y", "dir": (ux, uy) of the road way, "dirs": of every road way through it, "width", "paint", "id"}] of
    map.osm's crossing nodes on road ways (OpenDRIVE x, y), painted or not."""
    from .stoplines import ROADS
    st = style(iso3)
    osm = Path(map_dir) / "map.osm"
    if not osm.exists():
        return []
    nodes, ntags, ways = {}, {}, []
    cur, tags, refs = None, {}, []
    for ev, el in ET.iterparse(str(osm), events=("start", "end")):
        if ev == "start":
            if el.tag in ("node", "way"):
                cur, tags, refs = el.tag, {}, []
            continue
        if el.tag == "tag" and cur:
            tags[el.get("k")] = el.get("v")
        elif el.tag == "nd" and cur == "way":
            refs.append(el.get("ref"))
        elif el.tag == "node":
            nodes[el.get("id")] = (float(el.get("lat")), float(el.get("lon")))
            if tags.get("highway") == "crossing" or tags.get("crossing") not in (None, "no"):
                ntags[el.get("id")] = dict(tags)
            cur = None
            el.clear()
        elif el.tag == "way":
            if tags.get("highway") in ROADS and any(r in ntags for r in refs):
                ways.append(refs)
            cur = None
            el.clear()
    out, done = [], {}
    for refs in ways:
        for i, r in enumerate(refs):
            if r not in ntags:
                continue
            a, b = refs[max(0, i - 1)], refs[min(len(refs) - 1, i + 1)]
            if a == b or a not in nodes or b not in nodes:
                continue
            (x0, y0), (x1, y1) = to_xy(*nodes[a]), to_xy(*nodes[b])
            d = math.hypot(x1 - x0, y1 - y0)
            if d < 1e-6:
                continue
            if r in done:       # a node on two road ways (a street and a cycleway): each way's direction
                done[r]["dirs"].append(((x1 - x0) / d, (y1 - y0) / d))
                continue
            x, y = to_xy(*nodes[r])
            t = ntags[r]
            paint = crossing_paint(t, st)
            w = _num(t.get("crossing:width") or t.get("width")) or (
                st.zebra_m if paint == "zebra" and st.zebra_m else st.crossing_m)
            out.append({"x": x, "y": y, "dir": ((x1 - x0) / d, (y1 - y0) / d), "width": max(2.0, min(w, 15.0)),
                        "paint": paint, "id": r})
            out[-1]["dirs"] = [out[-1]["dir"]]
            done[r] = out[-1]
    return out


CARRIAGEWAY = {"driving", "parking", "biking", "bidirectional", "bus", "taxi", "hov", "shoulder", "restricted",
               "entry", "exit", "onRamp", "offRamp", "stop", "slipLane"}


def _road_samples(road, step=1.0):
    n = max(2, int(road.length / step) + 1)
    return [(road.length * i / (n - 1),) + tuple(road.ref(road.length * i / (n - 1))) for i in range(n)]


DRIVEN = {"driving", "bidirectional", "bus", "taxi", "hov", "entry", "exit", "onRamp", "offRamp", "slipLane"}


def _carriageway_t(road, s):
    """(t min, t max) of the carriageway lanes (CARRIAGEWAY types, contiguous from the centre) at s, or None (no
    lane cars or bikes ride on: a footway the crossing node also lies on; a zebra over a cycle path is painted)."""
    from .odroutline import _eval_records
    for s0, s1, sides in road.sections:
        if not (s0 - 1e-6 <= s <= s1 + 1e-6):
            continue
        ride = CARRIAGEWAY
        if not any(typ in DRIVEN or typ == "biking" for lanes in sides.values() for _, typ, _ in lanes):
            # netconvert's "restricted" lanes: a busway, a cycleway open to mopeds or both ways (Vestdijktunnel), a
            # footway. The caller only asks for roads running along a road way the crossing node lies on (OSM
            # highway road types, cycleway, busway), so a footway crossing the street never gets here
            if not any(typ == "restricted" for lanes in sides.values() for _, typ, _ in lanes):
                return None
            ride = CARRIAGEWAY | {"restricted"}
        lo = hi = _eval_records(road.offsets, s)
        base = lo
        for sign, lanes in sides.items():
            t = base
            for _, typ, widths in lanes:
                if typ not in ride:
                    break
                t += sign * max(0.0, _eval_records(widths, s - s0))
            lo, hi = min(lo, t), max(hi, t)
        return (lo, hi) if hi - lo >= MIN_ACROSS_M else None
    return None


def _cycle_only(road, s):
    """Whether a road at s is a cycle track of its own: cyclists are all that drives on it."""
    for s0, s1, sides in road.sections:
        if s0 - 1e-6 <= s <= s1 + 1e-6:
            types = {typ for lanes in sides.values() for _, typ, _ in lanes}
            return "biking" in types and not types & DRIVEN
    return False


def crosswalk_objects(xodr_text, crossings, reach=CROSS_REACH_M, why=None):
    """A cycle track of its own (a road only cyclists drive) beside the street keeps its surface: a zebra reaches onto
    it only where OSM maps a crossing node on the track itself (OSM maps a node on every way crossed), which then gets
    an object of its own; cycle lanes within a street's road are crossed with the street.

    The OpenDRIVE text with a crosswalk object (outline in cornerLocal u, v) on every road a zebra crossing
    crosses (crossings: osm_crossing_nodes' dicts, OpenDRIVE x, y; paint "zebra" only), its outline the road's
    carriageway across and the crossing's width along (_crosswalk_outline: as mapped, on roads of any width). A node
    near no other road (inside a wide junction) goes on the junction road running along its way. why: a dict filled
    with {node id: reason} for each zebra without an object of its own ("no_road": no road of the map along its way
    within reach, "off_carriageway", "narrow", "same_crossing": another node's object covers it). Returns (text,
    objects added)."""
    import numpy as np
    from .odroutline import parse
    zebras = [c for c in crossings if c.get("paint") == "zebra"]
    if not zebras:
        return xodr_text, 0
    roads, _ = parse(xodr_text)
    samples, jsamples = [], []
    for r in roads:
        a = np.array(_road_samples(r))
        (samples if r.junction in ("-1", None, "") else jsamples).append((r, a))
    add = {}
    def span(hst, o):
        _, _, hx_, hy_, hnx, hny, _ = hst
        _, _, x, y, nx, ny, tt = o
        ends = [((x + nx * t) - hx_) * hnx + ((y + ny * t) - hy_) * hny for t in tt]
        return min(ends), max(ends)

    for c in zebras:
        # the carriageways the node lies on (within `slack` of one): normal roads first; a node inside a junction
        # (OSM: the crossing in the mouth of a wide one) on the junction road along its way, whose turning path
        # lies further off the OSM line
        seen, own = False, []
        for pool, slack in ((samples, 2.0), (jsamples, 3.5)):
            for d in c.get("dirs") or [c["dir"]]:       # a node on two ways: the one a road of the map runs along
                hits = _crossing_hits(dict(c, dir=d), pool, reach)
                seen = seen or bool(hits)
                own = [o for o in hits
                       if o[6][0] - slack <= (c["x"] - o[2]) * o[4] + (c["y"] - o[3]) * o[5] <= o[6][1] + slack]
                if own:
                    break
            if own:
                break
        if not own:
            if why is not None:
                why[c["id"]] = "off_carriageway" if seen else "no_road"
            continue
        # one object for the whole street: netconvert writes each direction as its own road, so a two-way street
        # is two roads side by side; the outline spans every carriageway touching the one the node lies on
        def on(o):      # the node lies between the carriageway's edges
            return o[6][0] <= (c["x"] - o[2]) * o[4] + (c["y"] - o[3]) * o[5] <= o[6][1]
        streets = [o for o in own if not _cycle_only(o[0], o[1])]
        tracks = [o for o in own if _cycle_only(o[0], o[1]) and on(o)]
        track = not streets or (bool(tracks) and not any(on(o) for o in streets))
        host = max((tracks or own) if track else streets, key=lambda o: o[6][1] - o[6][0])
        lo, hi = span(host, host)
        hits = [o for o in hits if _cycle_only(o[0], o[1]) == track]
        for o in sorted(hits, key=lambda o: abs(sum(span(host, o)) / 2 - (lo + hi) / 2)):
            a_, b_ = span(host, o)
            if a_ <= hi + 1.0 and b_ >= lo - 1.0:
                lo, hi = min(lo, a_), max(hi, b_)
        r, s = host[0], host[1]
        across = hi - lo
        if across < MIN_ACROSS_M:
            if why is not None:
                why[c["id"]] = "narrow"
            continue
        if any(abs(s - o[0]) < 2.5 for o in add.get(r.id, ())):
            if why is not None:
                why[c["id"]] = "same_crossing"
            continue                                    # this road has that crossing already
        depth = max(1.0, min(c["width"], 15.0))         # the crossing's width along the road (OSM, else the style)
        add.setdefault(r.id, []).append((s, (lo + hi) / 2, depth, across / 2, c["id"], r.length))
    if not add:
        return xodr_text, 0
    lifts, by = zebra_lifts(roads, add), {r.id: r for r in roads}

    def objs(rid):
        out = []
        for k, (s, t, depth, vh, oid, length) in enumerate(add[rid]):
            s_obj, ring = _crosswalk_outline(s, depth, vh, length)
            zr, zl = lifts.get((rid, k), (0.0, 0.0))
            zs = [(zl if v > 0 else zr) + _own_slope(by[rid], s_obj, u) + ZEBRA_OVER_M for u, v in ring]
            corners = "".join(f'<cornerLocal u="{u:.3f}" v="{v:.3f}" z="{z:.3f}"/>' for (u, v), z in zip(ring, zs))
            out.append(f'<object type="crosswalk" id="cw_{rid}_{k}" name="osm_crossing_{oid}" s="{s_obj:.3f}" '
                       f't="{t:.3f}" zOffset="0" hdg="0" pitch="0" roll="0" orientation="none" '
                       f'width="{depth:.2f}" length="{2 * vh:.2f}"><outline>{corners}</outline></object>')
        return "".join(out)
    return _insert_objects(xodr_text, add, objs)


ZEBRA_OVER_M = 0.01         # a zebra lies this far over the street: level with it, a cycle path beside its own road, drawn a
#                             few mm higher, hid half the bars (Vestdijk, 2026-12-26)
ZEBRA_LIFT_MAX_M = 0.25     # more: the other road is on another level there, not the same crossing's surface


def zebra_lifts(roads, add):
    """{(road id, k): (z of the right end, z of the left end)} for the zebras of `add` (crosswalk_objects) over which
    another road's surface stands higher than their own road's. CARLA lays a zebra at the height of the one road it
    belongs to; a wide street is several roads side by side and a junction's mouth the start of its turning lanes,
    and where one of those rises a few cm it covered part of the bars (new_york_avenue, 2026-12-26). The zebra's
    plane, which follows its own road's slope (_own_slope), is raised across the street to clear them, as little as
    does it."""
    import numpy as np
    from .odroutline import _eval_records
    cols = []           # (x, y, dir x, dir y, t from, t to, z, index of the road) every metre of every carriageway
    for n, r in enumerate(roads):
        for s0, s1, sides in r.sections:
            for s in np.arange(s0, s1 + 0.999, 1.0):
                s = float(min(s, s1 - 1e-3, r.length))
                off, lim = _eval_records(r.offsets, s), {}
                for sign, lanes in sides.items():
                    t = 0.0
                    for _, typ, w in lanes:
                        t2 = t + max(0.0, _eval_records(w, s - s0))
                        if typ in CARRIAGEWAY:
                            lim[sign] = max(lim.get(sign, 0.0), t2)
                        t = t2
                if any(v > 0.3 for v in lim.values()):
                    x, y, h = r.ref(s)
                    cols.append((x, y, math.cos(h), math.sin(h), off - lim.get(-1, 0.0), off + lim.get(1, 0.0), r.z(s), n))
    if not cols:
        return {}
    a = np.array(cols)
    index, out = {r.id: n for n, r in enumerate(roads)}, {}
    for rid, zs in add.items():
        r = roads[index[rid]]
        for k, (s, t, depth, vh, _oid, _length) in enumerate(zs):
            x, y, h = r.ref(s)
            c, d = math.cos(h), math.sin(h)
            mx, my = x - d * t, y + c * t
            near = a[(np.hypot(a[:, 0] - mx, a[:, 1] - my) < vh + depth + 12.0) & (a[:, 7] != index[rid])]
            if not len(near):
                continue
            need = {}       # share of the way from the right end to the left -> how far another surface stands over it
            for v in np.linspace(-vh, vh, max(3, int(2 * vh) + 1)):
                for u in np.linspace(-depth / 2, depth / 2, 5):
                    px, py = mx + c * u - d * v, my + d * u + c * v
                    ds = (px - near[:, 0]) * near[:, 2] + (py - near[:, 1]) * near[:, 3]
                    dt = -(px - near[:, 0]) * near[:, 3] + (py - near[:, 1]) * near[:, 2]
                    on = near[(np.abs(ds) <= 0.55) & (dt >= near[:, 4]) & (dt <= near[:, 5])]
                    if len(on):
                        up = on[:, 6] - r.z(s) - _own_slope(r, s, u)
                        up = up[up <= ZEBRA_LIFT_MAX_M]
                        if len(up) and up.max() > 0.005:
                            w = round(float((v + vh) / (2 * vh)), 3)
                            need[w] = max(need.get(w, 0.0), float(up.max()))
            if need:
                out[(rid, k)] = tuple(round(q + 0.005, 3) if q > 0 else 0.0 for q in _least_line(sorted(need.items())))
    return out


def _own_slope(r, s, u):
    """How much higher road r lies u metres on from s: CARLA lays a zebra level, at the height of its middle, and on a
    street climbing 2 % one side of a 4 m wide one was 4 cm under the road."""
    return r.z(min(max(s + u, 0.0), r.length)) - r.z(s)


def _least_line(points):
    """(z at 0, z at 1), neither below 0, of the lowest straight line over the points [(w in 0..1, z)]."""
    best = None
    top = max(z for _, z in points)
    lines = [(top, top)]
    for i, (w0, z0) in enumerate(points):
        for w1, z1 in points[i + 1:]:
            m = (z1 - z0) / (w1 - w0)
            lines.append((z0 - m * w0, z0 + m * (1.0 - w0)))
        if w0 < 1.0:
            lines.append((z0 / (1.0 - w0), 0.0))
        if w0 > 0.0:
            lines.append((0.0, z0 / w0))
    for a, b in lines:
        a, b = max(a, 0.0), max(b, 0.0)
        if all(a + (b - a) * w >= z - 1e-6 for w, z in points) and max(a, b) <= 2 * top + 1e-6:
            if best is None or a + b < sum(best) - 1e-9:
                best = (a, b)
    return best or (top, top)


def _crossing_hits(c, samples, reach):
    """[(road, s, x, y, nx, ny, carriageway t range)]: the roads of samples running along the way a crossing node
    lies on, within reach of it."""
    import numpy as np
    hits = []
    for r, a in samples:
        d = np.hypot(a[:, 1] - c["x"], a[:, 2] - c["y"])
        i = int(d.argmin())
        if d[i] > reach:
            continue
        s, x, y, h = a[i]
        hx, hy = math.cos(h), math.sin(h)
        if abs(hx * c["dir"][0] + hy * c["dir"][1]) < 0.866:   # the road must run along the crossed way
            continue
        ds = (c["x"] - x) * hx + (c["y"] - y) * hy
        if not (-JUNCTION_REACH_M <= s + ds <= r.length + JUNCTION_REACH_M):
            continue        # well past the road's end: another road's crossing
        # a node a few metres into the junction (OSM puts crossings at the mouth): on the road's end, as close to
        # it as the crossing's width allows (_crosswalk_outline keeps the outline on the road)
        edge = min(max(1.0, min(c["width"], 15.0)) / 2 + 0.1, r.length / 2)
        s = min(max(edge, s + ds), r.length - edge)
        x, y, h = r.ref(s)
        nx, ny = -math.sin(h), math.cos(h)
        tt = _carriageway_t(r, s)
        if tt is None:
            continue
        hits.append((r, s, x, y, nx, ny, tt))
    return hits


def _crosswalk_outline(s, depth, vh, length):
    """(object s, [(u, v)] closed ring) of a crosswalk `depth` m along the road centred at s, `2 vh` m across.
    CARLA 1.0 (Map::GetAllCrosswalkZones) moves every corner with u < 0 back 1 m and every other forward 1 m
    ("contact with the sidewalk"), and lays its zebra bars across the outline's longest edge
    (AOpenDriveGenerator::GenerateCrosswalkMesh). So all corners get u >= 0 (or all u < 0 at a road's start: the
    whole outline moves 1 m and the object's s makes up for it), keeping the depth as mapped, and the edges along the
    road are cut into pieces shorter than the edge across it, so the bars run along the road on any width: the
    crossing of a 3.2 m one-way lane or a 2 m cycle path too (Nachtegaallaan, eindhoven_centre)."""
    pieces = int(depth / (0.9 * 2 * vh)) + 1
    if s - 1.0 - depth / 2 >= 0.0:
        s_obj, u0, u1 = s - 1.0 - depth / 2, 0.0, depth
    elif s + 1.0 + depth / 2 <= length:
        s_obj, u0, u1 = s + 1.0 + depth / 2, -depth - 0.001, -0.001
    else:                   # a road shorter than the crossing: CARLA's own widening, centred
        h = max(0.05, depth / 2 - 1.0)
        s_obj, u0, u1, pieces = s, -h, h, 1
    us = [u0 + (u1 - u0) * k / pieces for k in range(pieces + 1)]
    ring = [(u, -vh) for u in us] + [(u, vh) for u in us[::-1]] + [(u0, -vh)]
    return s_obj, ring


def _insert_objects(xodr_text, add, objs):
    """(text, objects inserted): objs(road id) (OpenDRIVE <object> elements) put into the <objects> of each road
    in add. netconvert writes an empty <objects/> and CARLA reads a road's first <objects> only."""
    n = 0
    parts, pos = [], 0
    for m in re.finditer(r'<road\b[^>]*\bid="([^"]+)"[^>]*>', xodr_text):
        rid = m.group(1)
        if rid not in add:
            continue
        end = xodr_text.find("</road>", m.end())
        if end < 0:
            continue
        body = xodr_text[m.end():end]
        new = objs(rid)
        n += new.count("<object ")
        o = body.rfind("</objects>")
        e = re.search(r"<objects\s*/>", body)
        if o >= 0:
            at = m.end() + o
            parts += [xodr_text[pos:at], new]
        elif e:
            parts += [xodr_text[pos:m.end() + e.start()], "<objects>" + new + "</objects>"]
            at = m.end() + e.end()
        else:
            at = end
            parts += [xodr_text[pos:at], "<objects>" + new + "</objects>"]
        pos = at
    parts.append(xodr_text[pos:])
    return "".join(parts), n


def edge_rows(c, st, step=0.6, block=0.3):
    """[(x, y, yaw)] of the blocks of a dots/dashes crossing: two rows along its edges, block centres every `step`
    m across the road over CROSS_REACH_M... clipped by the caller to the carriageway (OpenDRIVE x, y)."""
    ux, uy = c["dir"]
    nx, ny = -uy, ux
    out = []
    half = c["width"] / 2 - block / 2
    across = c.get("across", 8.0)
    k = int(across / step)
    for side in (-1, 1):
        for i in range(-k, k + 1):
            t = i * step
            out.append((c["x"] + ux * side * half + nx * t, c["y"] + uy * side * half + ny * t,
                        math.degrees(math.atan2(uy, ux))))
    return out


# --- scenery -------------------------------------------------------------------------------------------------------

def add_to_scenery(pl, cat, cmap, carla, geo, mc, mdir, iso3, log=print, baked_crossings=None):
    """scenery.build's hook (streetlook.add_to_scenery): stop lines, lane arrows and (maps without baked crossings)
    the block/dash crossings as kind "marking" items. geo.to_carla(lat, lon) -> CARLA x, y. Returns counts."""
    from .geo import nearest_waypoint
    mdir = Path(mdir)
    net = mdir / "map.net.xml"
    counts = {"marking_stop_line": 0, "marking_arrow": 0, "marking_arrow_osm": 0, "marking_crossing_blocks": 0}
    if not net.exists() or not any(stop_mesh(d / 100) in cat for d in STOP_DEPTHS):
        return counts
    st = style(iso3)

    def to_xodr(lat, lon):
        x, y = geo.to_carla(lat, lon)
        return x, -y
    ways = []
    try:
        ways = osm_lane_ways(mdir, to_xodr)
    except Exception as err:  # noqa: BLE001 - arrows from the net alone
        log(f"road markings: OSM turn:lanes not read ({type(err).__name__}: {err})")
    p = plan(mdir, iso3, net, bool(mc.get("lefthand")), ways, log=log)

    def z_at(x, y):
        wp = nearest_waypoint(cmap, x, y, carla=carla) if cmap is not None else None
        return wp.transform.location.z if wp is not None else None
    mesh = stop_mesh(st.stop_m)
    if mesh in cat:
        for s in p["stop_lines"]:
            for x, y in stop_pieces(s):
                z = z_at(x, -y)
                pl.add("marking", mesh, x, -y, -s["yaw"], 1.0, z=z, prov=("inferred", "sumo_signals"))
            counts["marking_stop_line"] += 1
    for a in p["arrows"]:
        m = f"SM_CC_Any_Arrow_{a['kind']}"
        if m not in cat:
            continue
        pl.add("marking", m, a["x"], -a["y"], -a["yaw"], a["scale"], z=z_at(a["x"], -a["y"]),
               prov=("inferred", a["source"]))
        counts["marking_arrow"] += 1
        counts["marking_arrow_osm"] += a["source"] == "osm_turn_lanes"
    if not baked_crossings and "SM_CC_NL_BlockMarking" in cat:
        xs = osm_crossing_nodes(mdir, to_xodr, iso3)
        for c in xs:
            if c["paint"] not in ("dots", "dashes", "lines"):
                continue
            for x, y, yaw in edge_rows(c, st):
                if not pl.on_lane(x, -y, 0.0):
                    continue
                pl.add("marking", "SM_CC_NL_BlockMarking", x, -y, -yaw, 1.0, z=z_at(x, -y),
                       prov=("inferred", "osm_crossing"))
            counts["marking_crossing_blocks"] += 1
    log(f"road markings ({st.source}): {counts['marking_stop_line']} stop lines, {counts['marking_arrow']} lane "
        f"arrows ({counts['marking_arrow_osm']} from OSM turn:lanes), {counts['marking_crossing_blocks']} block "
        f"crossings")
    return counts


# --- world load (generated maps) -----------------------------------------------------------------------------------

def _iso3_of(mdir, mc):
    """The map's country (ISO 3166 alpha-3) from scenery.json's place or the config, None when unknown."""
    try:
        from .sceneryfeatures import place_of
        mdir = Path(mdir)
        data = json.loads((mdir / "scenery.json").read_text()) if (mdir / "scenery.json").exists() else {}
        return (place_of(data, mc or {}, mdir) or {}).get("iso3")
    except Exception:  # noqa: BLE001 - unknown country: the default style
        return None


# The line between opposing traffic and the left edge of a one-way or divided carriageway: yellow in these countries
# (MUTCD 2009 §3A.05 in the US; Canada's MUTCDC, Mexico's NOM-034, Brazil's CTB, Argentina, Colombia, Norway's
# N302, Finland, South Korea), white elsewhere (Vienna Convention practice: the Netherlands' RVV/CROW 207, Germany's
# RMS, Spain's 8.2-IC, the UK's TSRGD, Japan's 標識令; yellow there is for road works, parking bans or no-passing).
# Approximate.
YELLOW_CENTRE = {"USA", "CAN", "MEX", "BRA", "ARG", "COL", "NOR", "FIN", "KOR"}
_ROADMARK = re.compile(r"<roadMark\b[^>]*>")
_CENTER = re.compile(r"<center>.*?</center>", re.S)
_COLOR = re.compile(r'\scolor="([^"]*)"')


def mark_colours(xodr_text, iso3):
    """(text, marks named): the OpenDRIVE text with every roadMark whose colour is "standard" or missing named white,
    and the centre lane's yellow where the country paints that line yellow (YELLOW_CENTRE). netconvert writes each
    direction of a street as a road of its own with its lanes on the right, so a road's centre-lane mark is the line
    between opposing traffic or a one-way carriageway's left edge. CARLA 1.0's generator paints every centre-lane mark
    yellow; with unreal/patches/MeshFactory_LaneMarkColour.patch it paints the colour named here. Colours the text
    names already stay."""
    centre = "yellow" if (iso3 or "").upper() in YELLOW_CENTRE else "white"
    n = 0

    def namer(colour):
        def sub(m):
            nonlocal n
            tag = m.group(0)
            c = _COLOR.search(tag)
            if c and c.group(1) not in ("standard", ""):
                return tag
            n += 1
            if c:
                return tag[:c.start(1)] + colour + tag[c.end(1):]
            end = len(tag) - (2 if tag.endswith("/>") else 1)
            return tag[:end].rstrip() + f' color="{colour}"' + tag[end:]
        return sub

    out, pos = [], 0
    for m in _CENTER.finditer(xodr_text):
        out.append(_ROADMARK.sub(namer("white"), xodr_text[pos:m.start()]))
        out.append(_ROADMARK.sub(namer(centre), m.group(0)))
        pos = m.end()
    out.append(_ROADMARK.sub(namer("white"), xodr_text[pos:]))
    return "".join(out), n


def mark_colours_for(mdir, xodr_text, mc=None, log=print):
    """run.load_world's step for a map generated from OSM: its lane marks in the country's colours (mark_colours).
    Returns (text, marks named)."""
    iso3 = _iso3_of(mdir, mc)
    text, n = mark_colours(xodr_text, iso3)
    if n:
        line = "yellow" if (iso3 or "").upper() in YELLOW_CENTRE else "white"
        log(f"[run] OpenDRIVE for CARLA: {n} lane marks coloured for {iso3 or 'an unknown country'} (edge lines "
            f"white, the line between opposing traffic and one-way left edges {line}; needs the server's "
            f"MeshFactory_LaneMarkColour patch)")
    return text, n


def crosswalks_for(mdir, xodr_text, mc=None, log=print):
    """run.load_world's step for a map generated from OSM: the OpenDRIVE text with crosswalk objects at the map's
    painted OSM zebra crossings (crosswalk_objects), so CARLA's generator draws their bars. Nothing for a text that
    has crosswalks of its own, a map without map.osm / geo.net.xml, or map.scenery.road_markings off. Returns
    (text, objects added)."""
    mdir = Path(mdir)
    mc = mc or {}
    if (mc.get("scenery") or {}).get("road_markings", "auto") in (False, "off", "false", None):
        return xodr_text, 0
    if 'type="crosswalk"' in xodr_text or not (mdir / "map.osm").exists() or not (mdir / "geo.net.xml").exists():
        return xodr_text, 0
    iso3 = _iso3_of(mdir, mc)
    try:
        from .signalplan import _xy_of
        xy = _xy_of(mdir / "geo.net.xml")
    except Exception:  # noqa: BLE001 - no pyproj: sumolib's projection
        from .signalplan import _xy_of_sumolib
        xy = _xy_of_sumolib(mdir / "geo.net.xml")
    xs = osm_crossing_nodes(mdir, xy, iso3)
    text, n = crosswalk_objects(xodr_text, xs)
    if n:
        log(f"[run] OpenDRIVE for CARLA: {n} crosswalks at {sum(c['paint'] == 'zebra' for c in xs)} OSM zebra "
            f"crossings ({style(iso3).source})")
    return text, n
