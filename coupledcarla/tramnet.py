"""Tram tracks in SUMO's net and the tram lines on them, from open data (map.trams).

    map:
      trams: auto        # false (default) | auto | osm | gtfs

The maps know roads only: the OpenDRIVE has no rails and netconvert's road types shut trams out of every lane. This
pass (mapbuild.sumo_net, after buscontraflow.py and before netsmooth.py) opens map.net.xml to trams and writes the
lines to trams.json. map.xodr, and so the CARLA level, is not touched; a map built without map.trams comes out byte
for byte as before, and an old map gets its trams with `python -m coupledcarla.mapbuild <experiment> --sumo-net`.

Where the tracks come from (auto: the first that has any):
- osm: the route=tram (and light_rail) relations in the box: their member ways are OpenStreetMap's railway=tram ways in
  the direction of travel, their stop members the tram stops (real/osm_trams.json). Frequencies: the lines' GTFS
  timetable (transit.gtfs_frequencies with the tram route types), else OSM's `interval`, else a default.
- gtfs: the tram routes (route type 0, 900-906) of the timetables the map's buses use already (transit.json's feeds):
  the shape most trips of a route and direction follow, its stops and its trips an hour.

How a track gets into the net (plan()):
- street running: a road edge along which the track lies within ON_LANE_M of a lane's middle, the same way, over at
  least STREET_SHARE of its length: trams may use that lane, together with the cars; the edge keeps its id;
- own track: everything else becomes edges for trams only ("tram_<n>") with the track's own line, from junction to
  junction: a track that passes a junction within JOIN_M goes through it, so the lights and the right of way there
  hold for trams too. Two lines on the same rails share their edges;
- a road that crosses an own track between two junctions is split there by a new junction (the first half keeps the
  road's id), where the track has the higher priority: cars, bikes wait for the tram;
- a movement of a line that a junction does not have (a turn banned for cars) is added for trams alone.

ASSUMED (our choices): the distances below; the tram's priority over roads where no light says otherwise.
LEFT OUT: tracks no line uses (depots, OSM ways in no relation); rails on bridges or in tunnels over or under a road are
taken as level crossings when the net has the road there (a tunnel=yes member way is left out); one line on a single
track in both directions gets two edges on the same ground (SUMO does not hold one tram back for the other).
"""
import json
import math
import zipfile
from pathlib import Path

from . import contraflow as cf

VERSION = 1
FILE = "trams.json"
OSM_ROUTES = ("tram", "light_rail")
GTFS_TRAM_TYPES = {0} | set(range(900, 907))      # GTFS: tram, streetcar, light rail; the extended tram types
STEP_M = 5.0             # m: spacing of the samples along a track
ON_LANE_M = 2.5          # m: a track this near a lane's middle runs in that lane
PARALLEL_DEG = 25.0      # ... and this near its direction
STREET_SHARE = 0.6       # of an edge's length
JOIN_M = 14.0            # m: a track passing a junction this near goes through it (cycletracks.JOIN_M)
MIN_OWN_M = 8.0          # m: shorter tails of a track at the box's edge are left out
SAME_TRACK_M = 2.5       # m: two own-track pieces between the same junctions this near are the same rails
MIN_LINE_M = 300.0       # m: shorter pieces of a line in the box are left out (transit.MIN_PART_M)
TRACK_SPEED = 13.9       # m/s on own track: 50 km/h
TRACK_W = 3.0            # m: an own track's lane
TRACK_PRIORITY = 14      # above every road type's (SUMO's own types go up to 13 or so)
SPLIT_CLEAR_M = 12.0     # m: a road is not split nearer than this to one of its ends (the junction there does it)


# -- lines and tracks from open data -----------------------------------------------------------------------------

def osm_query(bbox):
    b = "({},{},{},{})".format(*bbox)
    return f'[out:json][timeout:180];relation["type"="route"]["route"~"^({"|".join(OSM_ROUTES)})$"]{b};out geom{b};'


def osm_lines(out, bbox):
    """transit.parse_relations' lines of the tram routes in the box (cached in real/osm_trams.json)."""
    from . import realworld, transit
    path = Path(out) / "real" / "osm_trams.json"
    if path.exists():
        data = json.loads(path.read_text())
    else:
        data = realworld.overpass_json(osm_query(bbox), timeout=200)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(data))
    return transit.parse_relations(data)


def feed_files(out, cache, bbox=None):
    """The GTFS zips the map's buses use (transit.json, or the copy kept while the net is rebuilt) that are cached; at
    a map's first build, before its buses, the ones transit.build will use (fetched as it would)."""
    for name in ("transit.json", "transit.json.stale"):
        f = Path(out) / name
        if f.exists():
            ids = [x["id"] for x in json.loads(f.read_text()).get("feeds", [])]
            return [Path(cache) / f"{i}.zip" for i in ids if (Path(cache) / f"{i}.zip").exists()]
    if bbox is None:
        return []
    from . import transit
    got = [transit._fetch_feed(row, Path(cache)) for row in transit.feeds_for(bbox, Path(cache))[:transit.MAX_FEEDS]]
    return [f for f in got if f]


def _inside(pts, bbox):
    """The longest run of consecutive (lat, lon) points inside the box."""
    s, w, n, e = bbox
    best, run = [], []
    for p in pts:
        if s <= p[0] <= n and w <= p[1] <= e:
            run.append(p)
            if len(run) > len(best):
                best = run
        else:
            run = []
    return best


def gtfs_lines(path, bbox):
    """The tram lines of a GTFS zip in the box: transit.parse_relations' fields plus "hourly" {day type: [24 trips per
    hour in this direction]}. One line per route and direction, on the shape most of its trips in the box follow."""
    from . import transit as T
    z = zipfile.ZipFile(path)
    routes = {}
    for r in T._rows(z, "routes.txt"):
        try:
            if int(r.get("route_type") or 3) in GTFS_TRAM_TYPES:
                routes[r["route_id"]] = r
        except ValueError:
            continue
    if not routes:
        return []
    s, w, n, e = bbox
    stops = {r["stop_id"]: (float(r["stop_lat"]), float(r["stop_lon"])) for r in T._rows(z, "stops.txt")
             if T._in(r.get("stop_lat"), r.get("stop_lon"), s, w, n, e)}
    trips = {r["trip_id"]: r for r in T._rows(z, "trips.txt") if r.get("route_id") in routes and r.get("shape_id")}
    seen = {}                       # trip -> [(sequence, stop id, seconds)] in the box
    for r in T._rows(z, "stop_times.txt"):
        if r.get("trip_id") in trips and r.get("stop_id") in stops:
            sec = T._secs(r.get("departure_time") or r.get("arrival_time") or "")
            seen.setdefault(r["trip_id"], []).append((int(r["stop_sequence"]), r["stop_id"], sec))
    active, lo, hi = T._service_dates(z)
    days = T._days_in(lo, hi)
    groups = {}                     # (route, direction) -> trips in the box
    for t in seen:
        groups.setdefault((trips[t]["route_id"], trips[t].get("direction_id") or "0"), []).append(t)
    pick = {}
    for key, ts in groups.items():
        n_of = {}
        for t in ts:
            n_of[trips[t]["shape_id"]] = n_of.get(trips[t]["shape_id"], 0) + 1
        pick[key] = max(sorted(n_of), key=n_of.get)
    shapes = {}
    want = set(pick.values())
    for r in T._rows(z, "shapes.txt"):
        if r["shape_id"] in want:
            shapes.setdefault(r["shape_id"], []).append(
                (int(r["shape_pt_sequence"]), float(r["shape_pt_lat"]), float(r["shape_pt_lon"])))
    out = []
    for (rid, direction), sid in sorted(pick.items()):
        piece = _inside([(a, b) for _, a, b in sorted(shapes.get(sid, []))], bbox)
        if len(piece) < 2 or T._length(piece) < MIN_LINE_M:
            continue
        ts = groups[(rid, direction)]
        longest = max((t for t in ts if trips[t]["shape_id"] == sid), key=lambda t: (len(seen[t]), t))
        hourly = {}
        for day, d in days.items():
            counts = [0] * 24
            for t in ts:
                secs = [x[2] for x in seen[t] if x[2] is not None]
                if secs and active(trips[t].get("service_id"), d):
                    counts[(min(secs) // 3600) % 24] += 1
            hourly[day] = counts
        r = routes[rid]
        name = (r.get("route_short_name") or "").strip() or (r.get("route_long_name") or "").strip()
        out.append({"osm_id": f"gtfs:{rid}:{direction}", "ref": name,
                    "name": (r.get("route_long_name") or name).strip(),
                    "from": "", "to": (trips[longest].get("trip_headsign") or "").strip(), "route": "tram",
                    "operator": (r.get("agency_id") or "").strip(), "colour": (r.get("route_color") or "").strip(),
                    "interval_min": None, "directed": True, "pieces": [piece],
                    "stops": [stops[x[1]] for x in sorted(seen[longest])], "hourly": hourly})
    return out


def lines_for(out, bbox, source="auto", cache=None, log=print):
    """(lines, "osm" | "gtfs" | None, [feed ids])."""
    from . import transit
    cache = Path(cache or transit.CACHE)
    if source in ("auto", "osm"):
        try:
            lines = osm_lines(out, bbox)
            if lines or source == "osm":
                return lines, "osm" if lines else None, []
        except Exception as err:  # noqa: BLE001 - offline: the timetable's shapes
            log(f"trams: OpenStreetMap's tram routes not read ({type(err).__name__}: {err})")
            if source == "osm":
                raise
    for f in feed_files(out, cache, bbox):
        lines = gtfs_lines(f, bbox)
        if lines:
            return lines, "gtfs", [f.stem]
    return [], None, []


# -- the plan ----------------------------------------------------------------------------------------------------

def _cum(pts):
    c = [0.0]
    for a, b in zip(pts, pts[1:]):
        c.append(c[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
    return c


def cut(pts, s0, s1):
    """The polyline between arc lengths s0 and s1."""
    c = _cum(pts)
    s0, s1 = max(0.0, s0), min(c[-1], s1)

    def at(s):
        for i in range(len(pts) - 1):
            if s <= c[i + 1] and c[i + 1] > c[i]:
                f = (s - c[i]) / (c[i + 1] - c[i])
                return (pts[i][0] + f * (pts[i + 1][0] - pts[i][0]), pts[i][1] + f * (pts[i + 1][1] - pts[i][1]))
        return tuple(pts[-1][:2])
    return [at(s0)] + [tuple(p[:2]) for p, s in zip(pts, c) if s0 + 0.01 < s < s1 - 0.01] + [at(s1)]


def _project(pts, x, y):
    """(distance, arc length) of the point of the polyline nearest to (x, y)."""
    best, acc = (float("inf"), 0.0), 0.0
    for a, b in zip(pts, pts[1:]):
        dx, dy = b[0] - a[0], b[1] - a[1]
        L = math.hypot(dx, dy)
        if L > 0:
            u = max(0.0, min(1.0, ((x - a[0]) * dx + (y - a[1]) * dy) / (L * L)))
            d = math.hypot(a[0] + u * dx - x, a[1] + u * dy - y)
            if d < best[0]:
                best = (d, acc + u * L)
        acc += L
    return best


def _samples(pts, step=STEP_M):
    """[(s, x, y, heading deg)] along the polyline."""
    c, out, s, i = _cum(pts), [], 0.0, 0
    while s <= c[-1]:
        while i < len(pts) - 2 and c[i + 1] < s:
            i += 1
        L = c[i + 1] - c[i]
        f = (s - c[i]) / L if L > 0 else 0.0
        a, b = pts[i], pts[i + 1]
        out.append((s, a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]),
                    math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))))
        s += step
    return out


def street_runs(track, edges):
    """[(s0, s1, edge, lane index)] along the track: the road edges it runs in, by lane (see the module doc)."""
    from .sidepaths import _SegGrid, _seg_dist
    lanes, shapes = [], []
    for eid, e in sorted(edges.items()):
        if e["type"] == "parking":
            continue
        for ln in e["lanes"]:
            pts = [p[:2] for p in cf._pts(ln["shape"])]
            if len(pts) >= 2 and (cf._allows(ln, "passenger") or cf._allows(ln, "bus")):
                lanes.append((eid, int(ln["index"])))
                shapes.append(pts)
    grid = _SegGrid(shapes)
    hits = {}                       # (edge, lane) -> [(s, distance)]
    for s, x, y, h in _samples(track):
        near = {}
        for li, x0, y0, x1, y1 in grid.near(x, y):
            d = _seg_dist(x, y, x0, y0, x1, y1)
            sh = math.degrees(math.atan2(y1 - y0, x1 - x0))
            if d <= ON_LANE_M and abs((h - sh + 180.0) % 360.0 - 180.0) <= PARALLEL_DEG:
                near[li] = min(d, near.get(li, 9e9))
        for li, d in near.items():
            hits.setdefault(lanes[li], []).append((s, d))
    best = {}
    for (eid, k), hs in hits.items():
        L = cf._length([p[:2] for p in cf._pts(edges[eid]["lanes"][k]["shape"])])
        if len(hs) * STEP_M < STREET_SHARE * L or len(hs) * STEP_M > 1.6 * L + 2 * STEP_M:
            continue                # too little of it, or passed twice (a loop): own track there
        mean = sum(d for _, d in hs) / len(hs)
        if eid not in best or (len(hs), -mean) > best[eid][0]:
            best[eid] = ((len(hs), -mean), hs[0][0], hs[-1][0], k)
    runs = sorted((s0, s1, eid, k) for eid, (_, s0, s1, k) in best.items())
    out = []                        # two edges over the same stretch (one above the other): the longer one
    for r in runs:
        if out and r[0] < out[-1][1] - 2 * STEP_M:
            if r[1] - r[0] > out[-1][1] - out[-1][0]:
                out[-1] = r
            continue
        out.append(r)
    return out


def net_info(net_path):
    """({junction: (x, y, z)}, [(x, y, z)] lane points) of a SUMO net."""
    import xml.etree.ElementTree as ET
    junctions, pts = {}, []
    for _, el in ET.iterparse(str(net_path)):
        if el.tag == "edge":
            for ln in el.findall("lane"):
                pts += [q for q in cf._pts(ln.get("shape")) if len(q) == 3]
            el.clear()
        elif el.tag == "junction" and el.get("type") != "internal":
            junctions[el.get("id")] = (float(el.get("x")), float(el.get("y")), float(el.get("z") or 0.0))
    return junctions, pts


def road_junctions(edges, junctions):
    """{junction: (x, y)} of the junctions with a road edge (not those of cycle tracks alone)."""
    used = {n for e in edges.values() for n in (e["from"], e["to"])
            if any(cf._allows(ln, "passenger") or cf._allows(ln, "bus") for ln in e["lanes"])}
    return {n: p[:2] for n, p in junctions.items() if n in used}


def chain(track, edges, junctions):
    """The track as [("edge", edge id, lane)] and [("own", from, to, s0, s1)] parts in driving order; from/to None: the
    track starts or ends there (a new dead end)."""
    total = _cum(track)[-1]
    runs = street_runs(track, edges)
    passes = []
    for n, (x, y) in junctions.items():
        d, s = _project(track, x, y)
        if d <= JOIN_M:
            passes.append((s, n))
    passes.sort()
    parts, at, s_at = [], None, 0.0

    def own(to, s_to):
        nonlocal at, s_at
        for s, n in passes:
            if s_at + 1.0 < s < s_to - 1.0 and n not in (at, to) and s - s_at >= MIN_OWN_M and \
                    (to is None or s_to - s >= MIN_OWN_M):
                parts.append(("own", at, n, s_at, s))
                at, s_at = n, s
        if s_to - s_at >= MIN_OWN_M or (at is not None and to is not None and at != to):
            if at != to or at is None:           # both None: a track that meets no junction at all
                parts.append(("own", at, to, s_at, max(s_to, s_at)))
        at, s_at = to, s_to
    for s0, s1, eid, k in runs:
        e = edges[eid]
        if at != e["from"]:
            j = junctions.get(e["from"])
            own(e["from"], max(s_at, _project(track, *j)[1]) if j else max(s_at, s0))
        parts.append(("edge", eid, k))
        j = junctions.get(e["to"])
        at, s_at = e["to"], max(s_at, _project(track, *j)[1] if j else s1, s0)
    if s_at < total:
        own(None, total)
    return parts


def _mean_gap(a, b):
    return max(sum(_project(b, x, y)[0] for x, y in a) / len(a), sum(_project(a, x, y)[0] for x, y in b) / len(b))


def _cross(p, q, a, b):
    """The point where segments p-q and a-b cross, or None."""
    r, s = (q[0] - p[0], q[1] - p[1]), (b[0] - a[0], b[1] - a[1])
    den = r[0] * s[1] - r[1] * s[0]
    if abs(den) < 1e-9:
        return None
    t = ((a[0] - p[0]) * s[1] - (a[1] - p[1]) * s[0]) / den
    u = ((a[0] - p[0]) * r[1] - (a[1] - p[1]) * r[0]) / den
    return (p[0] + t * r[0], p[1] + t * r[1]) if 0.0 <= t <= 1.0 and 0.0 <= u <= 1.0 else None


def crossings(shape, ends, edges, junctions):
    """[(arc length on the track, edge, arc length on the edge, (x, y))]: road edges an own track crosses between their
    junctions."""
    out = []
    c = _cum(shape)
    for eid, e in sorted(edges.items()):
        cars = [ln for ln in e["lanes"] if cf._allows(ln, "passenger") or cf._allows(ln, "bus")]
        if not cars or e["type"] == "parking" or e["from"] in ends or e["to"] in ends:
            continue
        road = [p[:2] for p in cf._pts(cars[len(cars) // 2]["shape"])]
        L, acc = cf._length(road), 0.0
        for a, b in zip(road, road[1:]):
            for i, (p, q) in enumerate(zip(shape, shape[1:])):
                x = _cross(p, q, a, b)
                if x is None:
                    continue
                pos = acc + math.hypot(x[0] - a[0], x[1] - a[1])
                if min(pos, L - pos) >= SPLIT_CLEAR_M:
                    out.append((c[i] + math.hypot(x[0] - p[0], x[1] - p[1]), eid, pos, x))
            acc += math.hypot(b[0] - a[0], b[1] - a[1])
    return sorted(out)


def plan(tracks, edges, junctions, lane_pts=()):
    """Everything the net needs for the tracks ([[(x, y)] in the direction of travel]): {"nodes": {id: (x, y, z)},
    "own": [{"id", "from", "to", "shape"}], "open": {(edge, lane)}, "moves": [((edge, lane), (edge, lane))], "splits":
    {edge: [(pos, node)]}, "passed": n}. lane_pts: [(x, y, z)] for the heights."""
    from .cycletracks import _Grid
    grid = _Grid(list(lane_pts)) if lane_pts else None

    def z_at(x, y):
        got = grid.nearest(x, y, 40.0) if grid else None
        return round(got[2], 2) if got and len(got) > 2 else 0.0
    roads = road_junctions(edges, junctions)
    nodes, own, open_, moves, splits, order = {}, [], set(), set(), {}, []

    def dead_end(x, y):
        for n, p in nodes.items():
            if n.startswith("tramend_") and math.hypot(p[0] - x, p[1] - y) <= SAME_TRACK_M:
                return n
        n = f"tramend_{len(nodes)}"
        nodes[n] = (round(x, 2), round(y, 2), z_at(x, y))
        return n

    def own_edge(a, b, shape):
        for o in own:
            if o["from"] == a and o["to"] == b and _mean_gap(o["shape"], shape) <= SAME_TRACK_M:
                return o["id"]
        o = {"id": f"tram_{len(own)}", "from": a, "to": b, "shape": shape}
        own.append(o)
        return o["id"]
    for track in tracks:
        prev = None
        for p in chain(track, edges, roads):
            if p[0] == "edge":
                cur = [(p[1], p[2])]
                open_.add(cur[0])
            else:
                _, a, b, s0, s1 = p
                # two junctions at the same place along the track (a junction in two parts): straight between them
                shape = cut(track, s0, s1) if s1 - s0 >= 2.0 or a is None or b is None else [roads[a], roads[b]]
                a = a if a is not None else dead_end(*shape[0])
                b = b if b is not None else dead_end(*shape[-1])
                order.append((a, b, shape))
                cur = [(a, b, shape)]
            prev = (prev or []) + cur
        # own pieces first cut where they cross roads, then the movements along the whole track
        seq = []
        for q in prev or []:
            if len(q) == 2:
                seq.append(q)
                continue
            a, b, shape = q
            s_at, at, last = 0.0, a, None
            for s, eid, pos, (x, y) in crossings(shape, {a, b}, edges, roads):
                if last is not None and s - last < 1.0:
                    continue
                last = s
                node = next((n for k, n in splits.get(eid, []) if abs(k - pos) <= 4.0), None)
                near = next((n for n, w in nodes.items() if n.startswith("tramx_")
                             and math.hypot(w[0] - x, w[1] - y) <= 8.0), None)
                if node is None:
                    node = near or f"tramx_{len(nodes)}"
                    nodes.setdefault(node, (round(x, 2), round(y, 2), z_at(x, y)))
                    splits.setdefault(eid, []).append((round(pos, 2), node))
                if node == at or s - s_at < 1.0:
                    continue
                seq.append((own_edge(at, node, cut(shape, s_at, s)), 0))
                at, s_at = node, s
            seq.append((own_edge(at, b, cut(shape, s_at, _cum(shape)[-1])), 0))
        moves.update((f, t) for f, t in zip(seq, seq[1:]) if f != t)
    return {"nodes": nodes, "own": own, "open": open_, "moves": sorted(moves), "splits": splits, "z_at": z_at}


# -- the patch ---------------------------------------------------------------------------------------------------

def _num(v):
    return f"{v:.2f}"


def node_xml(p, crossings=False):
    """The new dead ends, or the new junctions where a road is split."""
    rows = []
    for n, (x, y, z) in sorted(p["nodes"].items()):
        if n.startswith("tramx_") == crossings:
            rows.append(f'  <node id="{n}" x="{_num(x)}" y="{_num(y)}" z="{_num(z)}" type="priority"/>')
    return "<nodes>\n" + "\n".join(rows) + "\n</nodes>\n"


def edge_xml(p, edges):
    rows = ["<edges>"]
    for o in p["own"]:
        shape = " ".join(f"{_num(x)},{_num(y)},{_num(p['z_at'](x, y))}" for x, y in o["shape"])
        rows.append(f'  <edge id="{o["id"]}" from="{o["from"]}" to="{o["to"]}" numLanes="1" speed="{TRACK_SPEED}" '
                    f'width="{TRACK_W}" allow="tram" priority="{TRACK_PRIORITY}" spreadType="center" type="tramtrack" '
                    f'shape="{shape}"/>')
    lanes = {}
    for eid, k in p["open"]:
        lanes.setdefault(eid, set()).add(k)
    for eid in sorted(lanes):
        inner = ""
        for k in sorted(lanes[eid]):
            ln = edges[eid]["lanes"][k]
            if ln.get("allow"):
                inner += f'<lane index="{k}" allow="{" ".join(ln["allow"].split() + ["tram"])}"/>'
            elif ln.get("disallow"):
                left = [c for c in ln["disallow"].split() if c != "tram"]
                inner += f'<lane index="{k}" ' + (f'disallow="{" ".join(left)}"/>' if left else 'allow="all"/>')
        if inner:
            rows.append(f'  <edge id="{eid}">{inner}</edge>')
    return "\n".join(rows + ["</edges>"]) + "\n"


def split_xml(p):
    """The roads an own track crosses, cut there (netconvert's <split>): the first part keeps the road's id."""
    rows = ["<edges>"]
    for eid, cuts in sorted(p["splits"].items()):
        rows.append(f'  <edge id="{eid}">')
        before = eid
        for i, (pos, node) in enumerate(sorted(cuts)):
            rows.append(f'    <split pos="{_num(pos)}" id="{node}" idBefore="{before}" idAfter="{eid}.x{i}"/>')
            before = f"{eid}.x{i}"
        rows.append("  </edge>")
    return "\n".join(rows + ["</edges>"]) + "\n"


def con_xml(moves, have=()):
    """The lines' movements the net lacks, for trams alone."""
    rows = [f'  <connection from="{f}" to="{t}" fromLane="{fl}" toLane="{tl}" allow="tram"/>'
            for (f, fl), (t, tl) in moves if (f, fl, t, tl) not in set(have)]
    return "<connections>\n" + "\n".join(rows) + "\n</connections>\n", len(rows)


# -- the lines on the net ----------------------------------------------------------------------------------------

def match(lines, net):
    """transit.match for trams: [{line fields, "edges", "stops", "hourly"}], [stops]."""
    from . import transit as T
    out, stops = [], {}
    for line in lines:
        for k, piece in enumerate(line["pieces"]):
            trace = T._densify([net.convertLonLat2XY(lon, lat) for lat, lon in piece], STEP_M)
            for part in T._connected(T._nearest_edges(trace, net, vclass="tram"), net, vclass="tram"):
                length = sum(e.getLength() for e in part)
                if length < MIN_LINE_M:
                    continue
                on = []
                for lat, lon in line["stops"]:
                    st = _stop_on(part, *net.convertLonLat2XY(lon, lat))
                    if st:
                        on.append(st)
                on.sort(key=lambda s: (s[0], s[2]))
                seq = []
                for idx, lane, pos, lane_len in on:
                    if seq and seq[-1][0] == idx and abs(seq[-1][1] - pos) < 30:
                        continue
                    key = f"{lane}@{int(pos // 25)}"
                    if key not in stops:
                        stops[key] = {"id": f"tramstop{len(stops)}", "lane": lane, "pos": round(pos, 1),
                                      "len": round(lane_len, 1), "lines": []}
                    if line["ref"] and line["ref"] not in stops[key]["lines"]:
                        stops[key]["lines"].append(line["ref"])
                    seq.append((idx, pos, stops[key]["id"]))
                out.append({f: line.get(f) for f in ("osm_id", "ref", "name", "from", "to", "route", "operator",
                                                     "colour", "interval_min", "hourly")} |
                           {"piece": k, "edges": [e.getID() for e in part], "length_m": round(length),
                            "track_m": round(T._length(piece)), "stops": [s[2] for s in seq]})
    return out, list(stops.values())


def _stop_on(part, x, y, radius=35.0):
    """(edge index, lane id, position, lane length) of the route's tram lane nearest to (x, y) within radius."""
    best = None
    for i, e in enumerate(part):
        for ln in e.getLanes():
            if ln.allows("tram"):
                pos, dist = ln.getClosestLanePosAndDist((x, y))
                if dist <= radius and (best is None or dist < best[0]):
                    best = (dist, i, ln.getID(), pos, ln.getLength())
    return best[1:] if best else None


# -- the pass ----------------------------------------------------------------------------------------------------

def wanted(mc):
    """map.trams -> None (off) | "auto" | "osm" | "gtfs"."""
    v = (mc or {}).get("trams", False)
    if v in (False, None, "off", "false", "none"):
        return None
    return "auto" if v in (True, "auto", "true") else str(v)


def write_lines(out, lines, source, feeds, bbox, cache=None, log=print):
    """trams.json: the lines matched onto map.net.xml with their stops and frequencies. Returns the summary."""
    import sumolib
    from . import transit
    net = sumolib.net.readNet(str(Path(out) / "map.net.xml"), withInternal=False, withPedestrianConnections=False)
    matched, stops = match(lines, net)
    freq = {}
    if source == "osm":
        refs = {ln["ref"] for ln in matched if ln["ref"]}
        try:
            if refs:
                freq, used = transit.gtfs_frequencies(bbox, Path(cache or transit.CACHE), refs, GTFS_TRAM_TYPES)
                feeds = [f["id"] for f in used]
        except Exception as err:  # noqa: BLE001 - the lines still run at OSM's or the default interval
            log(f"trams: timetable not read ({type(err).__name__}: {err}); OSM or default intervals")
    (Path(out) / FILE).write_text(json.dumps({"version": VERSION, "source": source, "feeds": feeds, "lines": matched,
                                              "stops": stops, "gtfs": freq}, indent=1))
    return {"lines": len(matched), "stops": len(stops)}


def apply(out, netconvert, extra_args=(), log=print, bbox=None, source="auto", lines=None, cache=None):
    """Adds the tram tracks to out/map.net.xml (in place). Returns the summary (written to the net stamp)."""
    import sumolib
    from .buscontraflow import _bus_graph
    from .sidepaths import largest_scc, read_lanes
    out = Path(out)
    net_path = out / "map.net.xml"
    feeds = []
    if lines is None:
        lines, source, feeds = lines_for(out, bbox, source, cache, log)
    summary = {"version": VERSION, "source": source, "lines_in_box": len(lines)}
    (out / FILE).unlink(missing_ok=True)
    if not lines:
        log("trams: no tram line in the box (OpenStreetMap's tram routes, the buses' timetables)")
        return summary
    net = sumolib.net.readNet(str(net_path), withInternal=False, withPedestrianConnections=False)
    tracks = [[net.convertLonLat2XY(lon, lat) for lat, lon in piece] for ln in lines for piece in ln["pieces"]]
    edges = cf.read_edges(net_path)
    junctions, lane_pts = net_info(net_path)
    p = plan(tracks, edges, junctions, lane_pts)
    before = {v: largest_scc(*_bus_graph(net_path, v)) for v in ("passenger", "bus", "bicycle")}
    names = {k: out / f"trams.{k}.xml" for k in ("nod", "edg", "con", "split.nod", "split.edg")}
    names["nod"].write_text(node_xml(p))
    tmp = out / "map.net.trams.xml"
    if p["splits"]:              # the roads first cut where a track crosses them, then the track through those points
        names["split.nod"].write_text(node_xml(p, True))
        names["split.edg"].write_text(split_xml(p))
        netconvert("--sumo-net-file", str(net_path), "--node-files", str(names["split.nod"]),
                   "--edge-files", str(names["split.edg"]),
                   "--offset.disable-normalization", "true", *extra_args, "-o", str(tmp))
        cur = tmp
        edges = cf.read_edges(tmp)
    else:
        cur = net_path
    names["edg"].write_text(edge_xml(p, edges))
    _, conns, _ = read_lanes(cur)
    text, n_new = con_xml(p["moves"], [tuple(c) for c in conns])
    names["con"].write_text(text)
    tmp2 = out / "map.net.trams2.xml"
    netconvert("--sumo-net-file", str(cur), "--node-files", str(names["nod"]), "--edge-files", str(names["edg"]),
               "--connection-files", str(names["con"]), "--offset.disable-normalization", "true",
               *extra_args, "-o", str(tmp2))
    tmp.unlink(missing_ok=True)
    lost = {v: len(before[v] - largest_scc(*_bus_graph(tmp2, v))) for v in before}
    if any(lost.values()):
        tmp2.unlink(missing_ok=True)
        log(f"trams: the patched net cuts edges off ({lost}): not done")
        return dict(summary, kept=False)
    tmp2.replace(net_path)
    summary.update(kept=True, own_edges=len(p["own"]), street_lanes=len(p["open"]), new_movements=n_new,
                   own_km=round(sum(cf._length(o["shape"]) for o in p["own"]) / 1000.0, 2),
                   street_km=round(sum(cf._length(cf._pts(edges[e]["lanes"][k]["shape"])) for e, k in p["open"])
                                   / 1000.0, 2),
                   roads_split=sum(len(v) for v in p["splits"].values()), feeds=feeds)
    log(f"trams: {len(lines)} lines ({source}): {summary['street_km']} km in {len(p['open'])} road lanes, "
        f"{summary['own_km']} km of own track ({len(p['own'])} edges, {summary['roads_split']} roads cut where it "
        f"crosses them), {n_new} movements added")
    summary["_lines"] = lines
    return summary
