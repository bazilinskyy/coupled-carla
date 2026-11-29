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
  ground; with no lane within 40 m, the nearest junction's height.

Netconvert patches the net (plain nodes and edges added to the loaded net, offset kept). The Dutch BGT's cycle-path
polygons (bgt.py, streetlook.py's red asphalt) are surfaces, not centre lines: they are not added; in the Netherlands
OSM maps the separate cycle paths as their own ways. Pure parts (lines_of, graph, offset_line) need no SUMO.
"""
import json
import math
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

VERSION = 1           # of the patch (net_source.json "cycle_tracks"): a net built before gets them on its next check
SPEED = 6.0           # m/s on the tracks (cyclists ride at their own pace below it, drivermix.py)
WIDTH = 2.0           # m per direction
JOIN_M = 14.0         # an end of a track this near a junction is joined to it
MIN_EDGE_M = 3.0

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


def lines_of(ways, to_xy):
    """[(pts (x, y), two_way)] of the cycle tracks, in the net's x, y (to_xy(lat, lon))."""
    out = []
    for w in ways:
        t, pts = w["tags"], [to_xy(a, b) for a, b in w["geom"]]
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


def _net_info(net_path):
    """Junctions {id: (x, y, z)} whose roads let bikes through, and lane points [(x, y, z)] for heights."""
    junctions, lane_pts, bike_nodes = {}, [], set()
    for _, el in ET.iterparse(str(net_path)):
        if el.tag == "edge" and el.get("function") != "internal":
            for ln in el.findall("lane"):
                allow, disallow = ln.get("allow"), ln.get("disallow") or ""
                ok = ("bicycle" in allow.split()) if allow else ("bicycle" not in disallow.split())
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


def plain(nodes, edges, junctions, lane_pts, join_m=JOIN_M):
    """Plain-XML text of the new nodes and edges: ends joined to nearby junctions, heights from the lanes."""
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
    nod.append('</nodes>')
    edg = ['<edges>']
    k = 0
    for a, b, pts, two in edges:
        fa, fb = rename.get(a, a), rename.get(b, b)
        if fa == fb:
            continue
        shape = " ".join(f"{x:.2f},{y:.2f},{z_at(x, y):.2f}" for x, y in pts)
        attrs = f'numLanes="1" speed="{SPEED}" width="{WIDTH}" allow="bicycle" priority="1" spreadType="center"'
        edg.append(f'  <edge id="cyc_{k}" from="{fa}" to="{fb}" {attrs} shape="{shape}"/>')
        if two:
            rshape = " ".join(reversed(shape.split()))
            edg.append(f'  <edge id="-cyc_{k}" from="{fb}" to="{fa}" {attrs} shape="{rshape}"/>')
        k += 1
    edg.append('</edges>')
    return "\n".join(nod) + "\n", "\n".join(edg) + "\n", {"edges": k, "joined": len(used),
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
    nodes, edges = graph(lines_of(ways, to_xy))
    if not edges:
        return None
    junctions, lane_pts = _net_info(net_path)
    nod, edg, s = plain(nodes, edges, junctions, lane_pts)
    (out / "cycletracks.nod.xml").write_text(nod)
    (out / "cycletracks.edg.xml").write_text(edg)
    tmp = out / "map.net.cycletracks.xml"
    netconvert("--sumo-net-file", str(net_path), "--node-files", str(out / "cycletracks.nod.xml"),
               "--edge-files", str(out / "cycletracks.edg.xml"), "--offset.disable-normalization", "true",
               *extra_args, "-o", str(tmp))
    tmp.replace(net_path)
    log(f"cycle tracks: {s['edges']} OSM cycle tracks ({s['length_km']} km) added to SUMO's net for bikes only, "
        f"{s['joined']} junctions where they meet the roads")
    return s
