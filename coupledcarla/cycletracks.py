"""The real cycle tracks in SUMO's net: bike-only edges from OpenStreetMap beside the roads.

A twin's net comes from its OpenDRIVE, which has the roads but few of the paths beside them (the EhvCentre twin: 19
lanes for bikes only; TUeCampus: 3), so SUMO's cyclists rode the carriageway among the cars and a Dutch campus showed
few of them near the camera (7.5 a minute within 50 m against CROWD's 28 for its place type). This module adds the
OSM cycle network to map.net.xml (mapbuild.sumo_net, map.cycle_tracks):

- highway=cycleway, and paths or footways with bicycle=designated, as edges for bikes only (both directions unless
  oneway), split where they meet;
- road-side tracks mapped on the road (cycleway[:left|:right|:both]=track), as one-way edges beside the road at
  half its width + 2.5 m, in the road's direction on the right and against it on the left (as Dutch tracks run);
- each end within join_m of a junction of the net whose roads let bikes through is joined to that junction, so the
  tracks meet the roads at junctions and crossings and SUMO's bikes and cars see each other there; the junction's
  existing connections are kept (netconvert re-reads them) and the new edges get theirs guessed;
- heights from the nearest road lane of the net (a track runs beside its road), so the bridge draws the bikes on the
  ground; with no lane within 40 m, the nearest junction's height;
- tunnels (tunnel=yes and the like, not building_passage) are left out: a track's bikes ride at the height of the
  road beside it, so a cycle tunnel under a railway or a road came up on the surface (walls79, 2026-12-21);
- on a baked twin, no part of a track inside the twin's solid building footprints (twin_buildings.json, its road
  clearance and passages cut out: inbuildings.footprint_records): the twin's buildings are solids down to the
  ground, so OSM cycle paths under a canopy, through a passage or under a building that the twin did not cut
  (carla-digitaltwins clears only its OpenDRIVE's lanes) had SUMO's bikes riding through walls (twin_drones
  2026-12-20: three bikes 2-4 s inside Eindhoven station's front, on OSM's Stationsplein cycleway 1.7-3.3 m inside
  the BAG outline; EhvCentre 165 m of tracks inside buildings, TUeCampus 141 m). The pieces either side stay and
  their cut ends join a junction within JOIN_M; once a twin cuts a passage for the path, the track comes back;
- no part of a track running on top of a lane of the net for LANE_RUN_M (lane_cut): where OSM's cycleway and the
  OpenDRIVE's road or bike lane are the same strip a little apart, SUMO's bikes rode on the track through the cars
  (or the oncoming bikes) of that lane, which SUMO does not see as a conflict (EhvCentre 2026-12-21: -cyc_6 55 m on
  car lane -408_1, -cyc_221 77 m against bike lane 469_1; 13 such pairs, 352 m). Crossings stay.

Netconvert patches the net (plain nodes and edges added to the loaded net, offset kept). The Dutch BGT's cycle-path
polygons (bgt.py, streetlook.py's red asphalt) are surfaces, not centre lines: they are not added; in the Netherlands
OSM maps the separate cycle paths as their own ways. Pure parts (lines_of, graph, offset_line) need no SUMO.
"""
import json
import math
import re
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

VERSION = 5           # of the patch (net_source.json "cycle_tracks"): a net built before gets them on its next check
                      # (2: + keep_bikes_on_bike_lanes, cycle77 2026-12-12; 3: two-way tracks one side per direction; "all" in lane permissions;
                      # 4: no tunnels, nothing inside a twin's buildings or on the net's lanes, walls79 2026-12-21;
                      # 5: a joined junction that grew over GROW_M and cut its track to a stub keeps its shape, net80 2026-12-23)
SPEED = 6.0           # m/s on the tracks (cyclists ride at their own pace below it, drivermix.py)
WIDTH = 2.0           # m per direction
TWO_WAY_SIDE_M = 0.6  # a two-way track's directions ride this far right of its centre line: on one line, oncoming
                      # bikes passed 3-9 cm apart in CARLA (Delft's cyc_46 / -cyc_46, audit77 2026-12-13)
JOIN_M = 14.0         # an end of a track this near a junction is joined to it
GROW_M = 3.0          # ... and when netconvert then grows that junction's shape more than this past its old one, the
                      # junction keeps its old shape (grown; net80, 2026-12-23): to take in a track's end up to JOIN_M
                      # away it drew slivers over the roads (ZurichHB: junction 51.begin reached 22 m up road 260 and
                      # cut its own track cyc_29 to a 0.2 m stub inside a car lane's path, where bikes stuck) ...
STUB_M = 2.0          # ... but only when that cut one of its tracks shorter than this: kept for every junction grown
                      # over GROW_M, 17-56 per twin, the SUMO-only checks had more jams at them (Eindhoven teleports
                      # 117 -> 145 over 2 seeds), as a track end left outside the junction makes long internal lanes
MIN_EDGE_M = 3.0
BUILDING_CLEAR_M = 0.4  # a track's lane centre keeps this far outside a twin's building footprints (a bike is 0.7 m
                        # wide; the clip QA's "building" counts a bike whose shrunk body has 2 corners inside)
NOT_TUNNELS = ("no", "building_passage", "avalanche_protector")   # OSM tunnel values at street level
LANE_RUN_M = 6.0        # a track part running on top of a lane of the net this far is cut out (lane_cut) ...
LANE_OVERLAP_M = 0.5    # ... when its strip overlaps the lane by this much

QUERY = ('[out:json][timeout:{t}];('
         'way["highway"="cycleway"]{b};'
         'way["highway"~"^(path|footway)$"]["bicycle"="designated"]{b};'
         'way["highway"]["cycleway"="track"]{b};way["highway"]["cycleway:right"="track"]{b};'
         'way["highway"]["cycleway:left"="track"]{b};way["highway"]["cycleway:both"="track"]{b};'
         ');out geom;')


def fetch(map_dir, bbox, timeout=90):
    """OSM ways for the box (cached in real/cycletracks.json): [{"id", "tags", "geom": [[lat, lon], ...]}]."""
    path = Path(map_dir) / "real" / "cycletracks.json"
    if path.exists():
        return json.loads(path.read_text())["ways"]
    import requests
    from .realworld import OVERPASS, UA
    s, w, n, e = bbox
    q = QUERY.format(t=timeout, b=f"({s},{w},{n},{e})")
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
    ways = [{"id": el["id"], "tags": el.get("tags") or {}, "geom": [[g["lat"], g["lon"]] for g in el["geometry"]]}
            for el in data.get("elements", []) if el.get("type") == "way" and len(el.get("geometry") or []) >= 2]
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps({"source": "OpenStreetMap via Overpass (ODbL)", "ways": ways}))
    return ways


def _yes(v):
    return str(v).lower() in ("yes", "1", "true", "-1")


def road_width(tags):
    try:
        return float(str(tags.get("width", "")).split()[0])
    except (ValueError, IndexError):
        pass
    try:
        lanes = int(str(tags.get("lanes", "")).split(";")[0])
    except ValueError:
        lanes = 2 if not _yes(tags.get("oneway")) else 1
    return 3.2 * max(1, lanes)


def offset_line(pts, d):
    """The polyline (x, y) moved d metres to its right (negative: left)."""
    out = []
    n = len(pts)
    for i in range(n):
        a = pts[max(0, i - 1)]
        b = pts[min(n - 1, i + 1)]
        dx, dy = b[0] - a[0], b[1] - a[1]
        L = math.hypot(dx, dy) or 1.0
        out.append((pts[i][0] + d * dy / L, pts[i][1] - d * dx / L))
    return out


def underground(tags):
    """Whether an OSM way runs in a tunnel (tunnel=yes, culvert, ...; a building passage is at street level)."""
    v = str(tags.get("tunnel") or "no").lower()
    return v not in NOT_TUNNELS


def lines_of(ways, to_xy):
    """[(pts (x, y), two_way)] of the cycle tracks, in the net's x, y (to_xy(lat, lon)); tunnels left out."""
    out = []
    for w in ways:
        t = w["tags"]
        if underground(t):
            continue
        pts = [to_xy(a, b) for a, b in w["geom"]]
        hw = t.get("highway")
        if hw == "cycleway" or (hw in ("path", "footway") and t.get("bicycle") == "designated"):
            one = _yes(t.get("oneway")) or _yes(t.get("oneway:bicycle"))
            out.append((pts[::-1] if t.get("oneway") == "-1" else pts, not one))
            continue
        both = t.get("cycleway") == "track" or t.get("cycleway:both") == "track"
        right, left = both or t.get("cycleway:right") == "track", both or t.get("cycleway:left") == "track"
        d = road_width(t) / 2.0 + 2.5
        if right:
            out.append((offset_line(pts, d), False))               # along the road on its right
        if left:
            out.append((offset_line(pts, -d)[::-1], False))         # against it on its left
    return out


def twin_footprints(map_dir, net_path):
    """[shapely Polygon] of a baked twin's solid building footprints (twin_buildings.json with the passages its
    OpenDRIVE runs through cut out: inbuildings.footprint_records) in the net's x, y (CARLA x + netOffset x,
    -CARLA y + netOffset y), or [] for a map without them (an OSM map's scenery leaves out the buildings over its
    cycle paths itself: clipcheck.placed_only)."""
    path = Path(map_dir) / "twin_buildings.json"
    if not path.exists():
        return []
    import shapely
    from shapely.geometry import Polygon
    from . import cyclepaths, inbuildings
    ox, oy = cyclepaths.net_offset(net_path)
    out = []
    for rec in inbuildings.footprint_records(path):
        p = rec.get("p") if isinstance(rec, dict) else None
        if not p or len(p) < 3:
            continue
        g = shapely.make_valid(Polygon([(float(q[0]) + ox, oy - float(q[1])) for q in p]))
        out += [q for q in getattr(g, "geoms", [g]) if q.geom_type == "Polygon" and q.area > 0.5]
    return out


def building_cut(lines, footprints, clear_m=BUILDING_CLEAR_M, side_m=TWO_WAY_SIDE_M, min_m=MIN_EDGE_M):
    """(lines, removed metres): the lines (lines_of's [(pts, two_way)]) without their parts inside the footprints
    (shapely Polygons in the lines' x, y), each grown by clear_m, and by side_m more for a two-way track (its
    directions ride side_m either side of its line: plain). Pieces shorter than min_m are dropped; a piece keeps its
    line's direction."""
    if not footprints or not lines:
        return list(lines), 0.0
    import shapely
    from shapely.geometry import LineString
    tree = shapely.STRtree(footprints)
    out, removed = [], 0.0
    for pts, two in lines:
        if len(pts) < 2:
            continue
        line = LineString(pts)
        grow = clear_m + (side_m if two else 0.0)
        hit = tree.query(line.buffer(grow + 0.01), predicate="intersects")
        if not len(hit):
            out.append((pts, two))
            continue
        rest = line.difference(shapely.union_all([footprints[i].buffer(grow, quad_segs=4) for i in hit]))
        pieces = [rest] if rest.geom_type == "LineString" else [g for g in getattr(rest, "geoms", [])
                                                                 if g.geom_type == "LineString"]
        pieces = [g for g in pieces if not g.is_empty and g.length >= min_m]
        kept = 0.0
        for g in sorted(pieces, key=lambda q: line.project(shapely.Point(q.coords[0]))):
            c = list(g.coords)
            if line.project(shapely.Point(c[0])) > line.project(shapely.Point(c[-1])):
                c = c[::-1]           # the way the track runs (one-way tracks)
            out.append(([(float(x), float(y)) for x, y, *_ in c], two))
            kept += g.length
        removed += max(0.0, line.length - kept)
    return out, removed


def lane_shapes(net):
    """[(shapely LineString, width)] of the lanes of a sumolib net that cars, buses or bikes use (not internal, not
    sidewalks), in the net's x, y."""
    from shapely.geometry import LineString
    out = []
    for e in net.getEdges(withInternal=False):
        if e.getID().lstrip("-").startswith("cyc_"):      # tracks added before (a net patched again)
            continue
        for ln in e.getLanes():
            if any(ln.allows(c) for c in ("passenger", "bus", "bicycle")) and len(ln.getShape()) >= 2:
                out.append((LineString([p[:2] for p in ln.getShape()]), ln.getWidth()))
    return out


def lane_cut(lines, lanes, run_m=LANE_RUN_M, overlap_m=LANE_OVERLAP_M, side_m=TWO_WAY_SIDE_M, min_m=MIN_EDGE_M,
             step=1.0):
    """(lines, removed metres): the lines (lines_of's [(pts, two_way)]) without their parts that run along a lane of
    the net (lane_shapes: [(LineString, width)]) on top of it for run_m or more: within 25 deg of the lane's
    direction either way, and the track's strip (WIDTH, side_m either side more for a two-way track) overlapping the
    lane by overlap_m or more. Crossings stay. Pieces shorter than min_m are dropped; a piece keeps its line's
    direction."""
    if not lanes or not lines:
        return list(lines), 0.0
    import numpy as np
    import shapely
    from shapely.geometry import LineString
    from shapely.ops import substring
    geoms = [g for g, _ in lanes]
    widths = np.array([w for _, w in lanes])
    tree = shapely.STRtree(geoms)
    cos_par = math.cos(math.radians(25.0))
    out, removed = [], 0.0
    for pts, two in lines:
        if len(pts) < 2:
            continue
        line = LineString(pts)
        L = line.length
        n = max(2, int(L // step) + 1)
        ss = np.linspace(0.0, L, n)
        sample = shapely.line_interpolate_point(line, ss)
        ahead = shapely.line_interpolate_point(line, np.minimum(ss + 0.5, L))
        behind = shapely.line_interpolate_point(line, np.maximum(ss - 0.5, 0.0))
        reach = (WIDTH / 2 + (side_m if two else 0.0)) + float(widths.max()) / 2 - overlap_m
        si, li = tree.query(sample, predicate="dwithin", distance=max(reach, 0.1))
        on = np.zeros(n, bool)
        if len(si):
            d = shapely.distance(sample[si], np.array(geoms, dtype=object)[li])
            lim = WIDTH / 2 + (side_m if two else 0.0) + widths[li] / 2 - overlap_m
            near = d < lim
            si, li = si[near], li[near]
            if len(si):
                g = np.array(geoms, dtype=object)[li]
                s0 = shapely.line_locate_point(g, sample[si])
                a = shapely.line_interpolate_point(g, np.maximum(s0 - 0.5, 0.0))
                b = shapely.line_interpolate_point(g, s0 + 0.5)
                tx, ty = shapely.get_x(b) - shapely.get_x(a), shapely.get_y(b) - shapely.get_y(a)
                ux, uy = shapely.get_x(ahead[si]) - shapely.get_x(behind[si]), \
                    shapely.get_y(ahead[si]) - shapely.get_y(behind[si])
                c = np.abs(tx * ux + ty * uy) / np.maximum(np.hypot(tx, ty) * np.hypot(ux, uy), 1e-9)
                inside = (s0 > 0.05) & (s0 < shapely.length(g) - 0.05)     # beside the lane, not off its ends
                on[si[(c >= cos_par) & inside]] = True
        cut, i = [], 0
        while i < n:                        # runs of samples on a lane, run_m long or more
            if on[i]:
                j = i
                while j + 1 < n and on[j + 1]:
                    j += 1
                if ss[j] - ss[i] >= run_m:
                    cut.append((max(0.0, ss[i] - step / 2), min(L, ss[j] + step / 2)))
                i = j + 1
            else:
                i += 1
        if not cut:
            out.append((pts, two))
            continue
        keep, a = [], 0.0
        for c0, c1 in cut:
            keep.append((a, c0))
            a = c1
        keep.append((a, L))
        kept = 0.0
        for k0, k1 in keep:
            if k1 - k0 >= min_m:
                g = substring(line, k0, k1)
                out.append(([(float(x), float(y)) for x, y, *_ in g.coords], two))
                kept += g.length
        removed += max(0.0, L - kept)
    return out, removed


def graph(lines, snap=0.5):
    """Nodes and edges of the lines split where they meet: (nodes {id: (x, y)}, edges [(from, to, pts, two_way)]).
    Points within snap metres are the same node; a line's inner point is a node when another line uses it."""
    key = lambda p: (round(p[0] / snap), round(p[1] / snap))       # noqa: E731
    uses = {}
    for pts, _ in lines:
        for p in pts:
            uses[key(p)] = uses.get(key(p), 0) + 1
    nodes, ids = {}, {}

    def node(p):
        k = key(p)
        if k not in ids:
            ids[k] = f"cyc_n{len(ids)}"
            nodes[ids[k]] = p
        return ids[k]
    edges = []
    for pts, two in lines:
        cur = [pts[0]]
        for p in pts[1:]:
            cur.append(p)
            if uses[key(p)] > 1 or p is pts[-1]:
                a, b = node(cur[0]), node(cur[-1])
                if a != b and _length(cur) >= MIN_EDGE_M:
                    edges.append((a, b, cur, two))
                cur = [p]
    return nodes, edges


def _length(pts):
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))


def junction_shapes(net_path, ids=None):
    """{junction id: shape string} of the net's (non-internal) junctions, or of ``ids`` only."""
    out = {}
    for _, el in ET.iterparse(str(net_path)):
        if el.tag == "junction" and el.get("type") != "internal" and (ids is None or el.get("id") in ids):
            out[el.get("id")] = el.get("shape") or ""
        el.clear()
    return out


def _poly(shape):
    from shapely.geometry import Polygon
    pts = [tuple(float(v) for v in p.split(",")[:2]) for p in (shape or "").split()]
    if len(pts) < 3:
        return None
    p = Polygon(pts).buffer(0)
    return None if p.is_empty else p


def grown(before, after, grow_m=GROW_M):
    """{junction id: old shape} of the junctions whose shape in ``after`` reaches more than grow_m past their shape in
    ``before`` (both {id: shape string}); a junction with no area before (a road's end) counts from its old outline."""
    from shapely.geometry import LineString, Point
    out = {}
    for jid, old in before.items():
        new = after.get(jid)
        if not old or not new:
            continue
        po = _poly(old)
        if po is None:
            pts = [tuple(float(v) for v in p.split(",")[:2]) for p in old.split()]
            po = LineString(pts) if len(pts) > 1 else (Point(pts[0]) if pts else None)
        if po is None:
            continue
        reach = max((po.distance(Point(float(q.split(",")[0]), float(q.split(",")[1]))) for q in new.split()), default=0.0)
        if reach > grow_m:
            out[jid] = old
    return out


def stubs(net_path, edge_ids, ids, stub_m=STUB_M):
    """The junctions of ``ids`` with an edge of ``edge_ids`` (the tracks) shorter than stub_m attached in the net."""
    out = set()
    for _, el in ET.iterparse(str(net_path)):
        if el.tag == "edge" and el.get("id") in edge_ids:
            ln = el.find("lane")
            if ln is not None and float(ln.get("length", "1e9")) < stub_m:
                out.update(j for j in (el.get("from"), el.get("to")) if j in ids)
        if el.tag in ("edge", "junction"):
            el.clear()
    return out


def _net_info(net_path):
    """Junctions {id: (x, y, z)} whose roads let bikes through, and lane points [(x, y, z)] for heights."""
    junctions, lane_pts, bike_nodes = {}, [], set()
    for _, el in ET.iterparse(str(net_path)):
        if el.tag == "edge" and el.get("function") != "internal":
            for ln in el.findall("lane"):
                ok = _lane_allows(ln.attrib, "bicycle")
                pts = [tuple(float(v) for v in p.split(",")) for p in (ln.get("shape") or "").split()]
                lane_pts += [p for p in pts if len(p) == 3]
                if ok:
                    bike_nodes.update((el.get("from"), el.get("to")))
            el.clear()
        elif el.tag == "junction" and el.get("type") != "internal":
            junctions[el.get("id")] = (float(el.get("x")), float(el.get("y")), float(el.get("z") or 0.0))
    return {j: p for j, p in junctions.items() if j in bike_nodes}, lane_pts


class _Grid:
    def __init__(self, pts, cell=20.0):
        self.cell, self.g = cell, {}
        for p in pts:
            self.g.setdefault((int(p[0] // cell), int(p[1] // cell)), []).append(p)

    def nearest(self, x, y, r):
        n, best = int(r // self.cell) + 1, (None, r)
        gx, gy = int(x // self.cell), int(y // self.cell)
        for dx in range(-n, n + 1):
            for dy in range(-n, n + 1):
                for p in self.g.get((gx + dx, gy + dy), ()):
                    d = math.hypot(p[0] - x, p[1] - y)
                    if d < best[1]:
                        best = (p, d)
        return best[0]


def plain(nodes, edges, junctions, lane_pts, join_m=JOIN_M, lefthand=False, keep=None):
    """Plain-XML text of the new nodes and edges: ends joined to nearby junctions, heights from the lanes; a two-way
    track's directions TWO_WAY_SIDE_M to their right of its line (lefthand: to their left). ``keep`` {junction id:
    shape}: these junctions keep this shape (see grown). The summary's "junction_ids" are the joined junctions."""
    side = -TWO_WAY_SIDE_M if lefthand else TWO_WAY_SIDE_M
    jgrid = _Grid([(x, y, z, jid) for jid, (x, y, z) in junctions.items()])
    lgrid = _Grid(lane_pts, cell=10.0)
    deg = {}
    for a, b, _, _ in edges:
        deg[a], deg[b] = deg.get(a, 0) + 1, deg.get(b, 0) + 1
    rename, used = {}, set()
    for nid, (x, y) in nodes.items():
        j = jgrid.nearest(x, y, join_m)
        if j is not None and (deg.get(nid, 0) <= 2):
            rename[nid] = j[3]          # the track meets the road network at this junction
            used.add(j[3])

    def z_at(x, y):
        p = lgrid.nearest(x, y, 40.0)
        if p is not None:
            return p[2]
        j = jgrid.nearest(x, y, 400.0)
        return j[2] if j is not None else 0.0
    nod = ['<nodes>']
    for nid, (x, y) in nodes.items():
        if nid not in rename:
            nod.append(f'  <node id="{nid}" x="{x:.2f}" y="{y:.2f}" z="{z_at(x, y):.2f}" type="priority"/>')
    for jid, shp in sorted((keep or {}).items()):
        if jid in used:
            x, y, z = junctions[jid]
            nod.append(f'  <node id="{jid}" x="{x:.2f}" y="{y:.2f}" z="{z:.2f}" shape="{shp}"/>')
    nod.append('</nodes>')
    edg = ['<edges>']
    k = 0
    for a, b, pts, two in edges:
        fa, fb = rename.get(a, a), rename.get(b, b)
        if fa == fb:
            continue
        def shape_of(line):
            return " ".join(f"{x:.2f},{y:.2f},{z_at(x, y):.2f}" for x, y in line)
        attrs = f'numLanes="1" speed="{SPEED}" width="{WIDTH}" allow="bicycle" priority="1" spreadType="center"'
        fwd = offset_line(pts, side) if two else pts       # each direction on its own side of the line
        edg.append(f'  <edge id="cyc_{k}" from="{fa}" to="{fb}" {attrs} shape="{shape_of(fwd)}"/>')
        if two:
            back = offset_line(list(reversed(pts)), side)
            edg.append(f'  <edge id="-cyc_{k}" from="{fb}" to="{fa}" {attrs} shape="{shape_of(back)}"/>')
        k += 1
    edg.append('</edges>')
    return "\n".join(nod) + "\n", "\n".join(edg) + "\n", {"edges": k, "joined": len(used), "junction_ids": used,
                                                        "length_km": round(sum(_length(e[2]) for e in edges) / 1000, 2)}


def add(out, bbox, netconvert, extra_args=(), log=print):
    """Adds the OSM cycle tracks of the box to out/map.net.xml (in place). Returns the summary or None."""
    import sumolib
    out = Path(out)
    net_path = out / "map.net.xml"
    ways = fetch(out, bbox)
    if not ways:
        log("cycle tracks: none in OSM here")
        return None
    net = sumolib.net.readNet(str(net_path), withInternal=False, withPedestrianConnections=False)

    def to_xy(lat, lon):
        return net.convertLonLat2XY(lon, lat)
    lines = lines_of(ways, to_xy)
    tunnels = sum(1 for w in ways if underground(w["tags"]))
    lines, in_bld = building_cut(lines, twin_footprints(out, net_path))
    lines, on_lanes = lane_cut(lines, lane_shapes(net))
    nodes, edges = graph(lines)
    if not edges:
        return None
    junctions, lane_pts = _net_info(net_path)
    head = net_path.read_text(errors="replace")[:4000]
    lefthand = 'lefthand="true"' in head
    nod, edg, s = plain(nodes, edges, junctions, lane_pts, lefthand=lefthand)
    used = s.pop("junction_ids")
    before = junction_shapes(net_path, used)
    tmp = out / "map.net.cycletracks.xml"

    def patch(nod, edg):
        (out / "cycletracks.nod.xml").write_text(nod)
        (out / "cycletracks.edg.xml").write_text(edg)
        netconvert("--sumo-net-file", str(net_path), "--node-files", str(out / "cycletracks.nod.xml"),
                   "--edge-files", str(out / "cycletracks.edg.xml"), "--offset.disable-normalization", "true",
                   *extra_args, "-o", str(tmp))
    patch(nod, edg)
    track_ids = set(re.findall(r'<edge id="(-?cyc_[^"]+)"', edg))
    cut = stubs(tmp, track_ids, used)
    keep = {j: v for j, v in grown(before, junction_shapes(tmp, cut)).items() if j in cut}
    if keep:                    # again, those junctions with their old shapes
        nod, edg, _ = plain(nodes, edges, junctions, lane_pts, lefthand=lefthand, keep=keep)
        patch(nod, edg)
    s["shapes_kept"] = len(keep)
    tmp.replace(net_path)
    s.update(tunnels_left_out=tunnels, in_buildings_m=round(in_bld), on_lanes_m=round(on_lanes))
    log(f"cycle tracks: {s['edges']} OSM cycle tracks ({s['length_km']} km) added to SUMO's net for bikes only, "
        f"{s['joined']} junctions where they meet the roads ({len(keep)} kept their shape: grown over {GROW_M:g} m, a track cut under {STUB_M:g} m); {tunnels} tunnel ways left out, {round(in_bld)} m "
        f"inside the twin's buildings and {round(on_lanes)} m on top of the net's lanes cut out")
    return s


# --- bikes keep to their bike lane (cycle77, 2026-12-12) ------------------------------------------------------------

def _lane_allows(lane, vclass):
    """Whether a plain-XML lane (attributes) lets vclass in; "all" counts in allow and in disallow (a lane with
    disallow="all" was taken as open to bikes and patched to disallow="all bicycle", which netconvert refuses:
    "Unknown vehicle class 'all'", birds77 2026-12-13)."""
    allow, disallow = lane.get("allow"), (lane.get("disallow") or "").split()
    if allow:
        return vclass in allow.split() or "all" in allow.split()
    return vclass not in disallow and "all" not in disallow


def bike_lane_plan(net_path, stats_only=False):
    """The car lanes of map.net.xml that bikes need not use: on an edge with a lane for bikes only (an OpenDRIVE
    biking lane), its car lanes that let bikes in, when the bike lane reaches every next edge the car lanes lead
    bikes to and every edge that sends bikes onto the car lanes also sends them onto the bike lane. Closing them to
    bikes then cuts no route, and SUMO's cyclists ride the bike lane instead of the carriageway beside it (Pavlo's
    review of twin_eindhoven, 2026-12-12: a cyclist on the Parklaan's car lane next to its cycle lane). A bike lane
    that stops without a successor (a dead end in the OpenDRIVE) keeps the car lanes open: the bikes must use them.
    -> {"edges_with_bike_lane", "open_car_lanes", "edges_open", "edges_closed", "lanes_closed", "patch": {edge:
    [(lane index, new disallow)]}} (no patch with stats_only)."""
    edges, conns = {}, []
    for _, el in ET.iterparse(str(net_path)):
        if el.tag == "edge" and el.get("function") != "internal":
            edges[el.get("id")] = [dict(ln.attrib) for ln in el.findall("lane")]
            el.clear()
        elif el.tag == "connection":
            if not el.get("from", "").startswith(":"):
                conns.append((el.get("from"), int(el.get("fromLane")), el.get("to"), int(el.get("toLane"))))
            el.clear()

    def idx(lane):
        return int(lane["id"].rsplit("_", 1)[1])
    out = {"edges_with_bike_lane": 0, "open_car_lanes": 0, "edges_open": 0, "edges_closed": 0, "lanes_closed": 0}
    patch = {}
    succ, pred = {}, {}
    for f, fl, t, tl in conns:
        if f in edges and t in edges:
            succ.setdefault((f, fl), set()).add((t, tl))
            pred.setdefault(t, []).append((f, fl, tl))
    for eid, lanes in edges.items():
        bike = {idx(l) for l in lanes if _lane_allows(l, "bicycle") and not _lane_allows(l, "passenger")}
        cars = {idx(l) for l in lanes if _lane_allows(l, "bicycle") and _lane_allows(l, "passenger")}
        if not bike:
            continue
        out["edges_with_bike_lane"] += 1
        if not cars:
            continue
        out["edges_open"] += 1
        out["open_car_lanes"] += len(cars)

        def bike_ok(t, tl):
            ls = edges.get(t) or []
            return any(idx(l) == tl and _lane_allows(l, "bicycle") for l in ls)
        to_b = {t for i in bike for t, tl in succ.get((eid, i), ()) if bike_ok(t, tl)}
        to_c = {t for i in cars for t, tl in succ.get((eid, i), ()) if bike_ok(t, tl)}
        if to_c and not to_b:
            continue                         # the bike lane ends: the bikes go on along the car lanes
        if not to_c <= to_b:
            continue
        ok = True
        for p in {f for f, fl, tl in pred.get(eid, ())}:
            pl = edges.get(p) or []
            p_bike = {idx(l) for l in pl if _lane_allows(l, "bicycle")}
            into = {tl for f, fl, tl in pred[eid] if f == p and fl in p_bike}
            if into & cars and not into & bike:
                ok = False                   # bikes from p reach this edge on its car lanes only
                break
        if not ok:
            continue
        out["edges_closed"] += 1
        out["lanes_closed"] += len(cars)
        if not stats_only:
            patch[eid] = []
            for l in lanes:
                if idx(l) in cars:
                    if l.get("allow") and "all" in l["allow"].split():
                        new = ("disallow", "bicycle")            # everything but bikes
                    elif l.get("allow"):
                        new = ("allow", " ".join(v for v in l["allow"].split() if v != "bicycle"))
                    else:
                        new = ("disallow", " ".join((l.get("disallow") or "").split() + ["bicycle"]))
                    patch[eid].append((idx(l), new))
    if not stats_only:
        out["patch"] = patch
    return out


def _bike_scc(net_path):
    """Edges in the largest strongly connected set of the net's bike graph (lane-level connections)."""
    edges, conns = {}, []
    for _, el in ET.iterparse(str(net_path)):
        if el.tag == "edge" and el.get("function") != "internal":
            edges[el.get("id")] = {int(ln.get("index")): _lane_allows(ln.attrib, "bicycle") for ln in el.findall("lane")}
            el.clear()
        elif el.tag == "connection" and not el.get("from", "").startswith(":"):
            conns.append((el.get("from"), int(el.get("fromLane")), el.get("to"), int(el.get("toLane"))))
            el.clear()
    g = {}
    for f, fl, t, tl in conns:
        if edges.get(f, {}).get(fl) and edges.get(t, {}).get(tl):
            g.setdefault(f, set()).add(t)
    nodes = [e for e, ls in edges.items() if any(ls.values())]
    # Tarjan, iterative
    index, low, on, stack, best, k = {}, {}, set(), [], 0, 0
    for v0 in nodes:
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
                n = 0
                while True:
                    w = stack.pop()
                    on.discard(w)
                    n += 1
                    if w == v:
                        break
                best = max(best, n)
    return best


def _read_net(net_path):
    edges, conns = {}, set()
    for _, el in ET.iterparse(str(net_path)):
        if el.tag == "edge" and el.get("function") != "internal":
            edges[el.get("id")] = {int(ln.get("index")): dict(ln.attrib) for ln in el.findall("lane")}
            el.clear()
        elif el.tag == "connection" and not el.get("from", "").startswith(":"):
            conns.add((el.get("from"), int(el.get("fromLane")), el.get("to"), int(el.get("toLane"))))
            el.clear()
    return edges, conns


def bike_lane_connections(net_path):
    """Connections that let bikes into and out of the bike-only lanes of a net built from OpenDRIVE: its junctions
    connect the driving lanes only (OpenDRIVE junctions have no biking lanes), so a bike lane was an island that
    bikes reached only by changing lanes within the edge, and left before its end: SUMO's cyclists rode the car
    lanes (twin_eindhoven, 2026-12-12). For each edge with a bike lane: from the bike lane to every next edge its
    car lanes take bikes to (onto that edge's bike lane, else its rightmost lane for bikes), and from every edge
    that sends bikes onto its car lanes onto the bike lane (from that edge's bike lane, else its rightmost lane for
    bikes). -> [(from, from lane, to, to lane)] not in the net yet."""
    edges, conns = _read_net(net_path)

    def bike_only(e):
        return sorted(i for i, l in edges.get(e, {}).items()
                      if _lane_allows(l, "bicycle") and not _lane_allows(l, "passenger"))

    def bike_any(e):
        return sorted(i for i, l in edges.get(e, {}).items() if _lane_allows(l, "bicycle"))
    by_from, by_to = {}, {}
    for c in conns:
        by_from.setdefault(c[0], []).append(c)
        by_to.setdefault(c[2], []).append(c)
    new = set()
    for eid in edges:
        bl = bike_only(eid)
        if not bl:
            continue
        b = bl[0]
        cars = set(bike_any(eid)) - set(bl)
        have_to = {t for f, fl, t, tl in by_from.get(eid, ()) if fl == b}
        for f, fl, t, tl in by_from.get(eid, ()):
            if fl in cars and tl in bike_any(t) and t not in have_to and not t.startswith(":"):
                tgt = (bike_only(t) or bike_any(t))[0]
                new.add((eid, b, t, tgt))
                have_to.add(t)
        have_from = {f for f, fl, t, tl in by_to.get(eid, ()) if tl == b}
        for f, fl, t, tl in by_to.get(eid, ()):
            if tl in cars and fl in bike_any(f) and f not in have_from:
                src = (bike_only(f) or bike_any(f))[0]
                new.add((f, src, eid, b))
                have_from.add(f)
    return sorted(new - conns)


def keep_bikes_on_bike_lanes(out, netconvert, extra_args=(), log=print):
    """Connects the bike lanes (bike_lane_connections), then closes the car lanes bike_lane_plan finds to bikes, in
    out/map.net.xml (netconvert patches; in place). Each step is kept only when the largest strongly connected part
    of the bike graph stays as large. Returns the summary."""
    out = Path(out)
    net_path = out / "map.net.xml"
    summary = {}
    add_c = bike_lane_connections(net_path)
    if add_c:
        before = _bike_scc(net_path)
        (out / "bikelanes.con.xml").write_text(
            "<connections>\n" + "".join(f'  <connection from="{f}" to="{t}" fromLane="{fl}" toLane="{tl}"/>\n'
                                         for f, fl, t, tl in add_c) + "</connections>\n")
        tmp = out / "map.net.bikelanes.xml"
        netconvert("--sumo-net-file", str(net_path), "--connection-files", str(out / "bikelanes.con.xml"),
                   "--offset.disable-normalization", "true", *extra_args, "-o", str(tmp))
        after = _bike_scc(tmp)
        if after >= before:
            tmp.replace(net_path)
            summary["connections_added"] = len(add_c)
            log(f"bike lanes: {len(add_c)} connections into and out of the bike lanes added (bike routes "
                f"{before} -> {after} edges)")
        else:
            tmp.unlink()
            log(f"bike lanes: connections not added (bike routes {before} -> {after} edges)")
    plan = bike_lane_plan(net_path)
    plan.update(summary)
    patch = plan.pop("patch")
    if not patch:
        log(f"bike lanes: {plan['edges_with_bike_lane']} edges with a bike lane, none whose car lanes bikes can "
            f"leave to it")
        return plan
    before = _bike_scc(net_path)
    lines = ["<edges>"]
    for eid, lanes in sorted(patch.items()):
        lines.append(f'  <edge id="{eid}">')
        for i, (attr, val) in lanes:
            lines.append(f'    <lane index="{i}" {attr}="{val}"/>')
        lines.append("  </edge>")
    lines.append("</edges>")
    (out / "bikelanes.edg.xml").write_text("\n".join(lines) + "\n")
    tmp = out / "map.net.bikelanes.xml"
    netconvert("--sumo-net-file", str(net_path), "--edge-files", str(out / "bikelanes.edg.xml"),
               "--offset.disable-normalization", "true", *extra_args, "-o", str(tmp))
    after = _bike_scc(tmp)
    plan.update(scc_before=before, scc_after=after)
    if after < before:
        tmp.unlink()
        log(f"bike lanes: closing {plan['lanes_closed']} car lanes to bikes would cut bike routes (largest connected "
            f"part {before} -> {after} edges): not done")
        plan["kept"] = False
        return plan
    tmp.replace(net_path)
    plan["kept"] = True
    log(f"bike lanes: {plan['lanes_closed']} car lanes on {plan['edges_closed']} of {plan['edges_with_bike_lane']} "
        f"edges with a bike lane closed to bikes (they ride the bike lane; bike routes kept, {after} edges)")
    return plan
