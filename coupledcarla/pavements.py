"""Raised pavements on maps generated from OSM: sidewalk lanes in the OpenDRIVE text CARLA generates the world from.

netconvert writes no pavements unless map.sidewalks guesses them (one 2 m lane on the right of every edge, often on a
cycle path or in a building, and none where OSM maps the pavement as a footway of its own, as most Dutch streets do:
ehmi77, round 77), so the ground beside a generated road lay 0.15-0.5 m under it and walkers at the kerb looked sunk
(eindhoven_pedestrian_ehmi). Here each kerb of a road gets a sidewalk lane where the map's own data say a pavement
runs there:

- the street's OSM tags: ``sidewalk=both|left|right|yes`` (and ``sidewalk:<side>=yes``) on the way the road comes
  from, a pavement of DEFAULT_M;
- a footway OSM maps beside the street (``highway=footway|path|pedestrian``, e.g. ``footway=sidewalk`` of a street
  tagged ``sidewalk=separate``): the pavement reaches from the kerb to that footway's far edge;
- in the Netherlands, the BGT's voetpad (real/bgt.json): the pavement as wide as the voetpad that starts at the kerb;
- both ends of every mapped crossing: a landing that joins the nearest road edge, pavement or building within
  LANDING_PROBE_M, else a small refuge of REFUGE_M;
- junction corners (CARLA draws no pavement in a junction): two arms' kerb-end pavements joined round the corner by a
  link-less road of one sidewalk lane along a cubic curve (_corner_pieces, _piece_xml), unless it would cover a
  carriageway, cycle path, building or water.

It ends where something else begins: another road (a cycle track, a footway road, the other carriageway), a building
or water, less GAP_M; narrower than MIN_M it is left out. A pavement from OSM evidence squeezed by a cycle path or another carriageway
is a separator and left out; in the Netherlands also one whose middle lies on a BGT surface nobody walks along
(NOT_WALKED). CARLA draws a sidewalk lane 0.1524 m above the road
(Lane.cpp, in 0.9.x and 1.0) and walkers stand on it; its navigation mesh (pedestrian_navigation) uses it. The SUMO net
is not touched (map.xodr stays as it is; this is the text CARLA gets, as roadmarks.crosswalks_for). Scenery placed
before on the ground where a pavement now lies is lifted onto it (lift_for, Scenery).
"""
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

DEFAULT_M = 2.0     # a pavement OSM tags but does not measure (NL CROW: 1.8-2.0 m; most countries' urban minimum)
MIN_M = 1.2         # narrower: no pavement (a kerbstone strip, a gap between a road and a wall)
MAX_M = 4.5         # wider pavements are squares or forecourts: the ground there stays ground
STEP_M = 3.0        # the width is measured every this many metres along the road
GAP_M = 0.15        # kept free before another road, a building or water
FOOT_REACH_M = 7.0  # a footway this far out from the kerb (its centre) can be the street's pavement
LANDING_PROBE_M = 8.0   # a crossing's landing joins the next road, pavement or building this close
REFUGE_M = 1.5      # a landing with nothing to join within LANDING_PROBE_M: a small kerbed refuge this deep
CORNER_MAX_M = 30.0     # junction corners: kerb ends at most this far apart are joined by a corner pavement
CORNER_OVERLAP = 0.08   # a corner pavement may cover this share of its area of carriageway or cycle path, no more
LANDING_REACH_M = 20.0  # a cycle path this far beside a street gets the landing of the street's crossings
DEFAULT_CROSSING_M = 3.0    # a crossing's width along the road when OSM gives none (roadmarks.style)
JUNCTION_REACH_M = 4.0  # a crossing node this far past a road's end is on that road's end (roadmarks)
KERB_HEIGHT_M = 0.1524      # CARLA's sidewalk lane offset (LibCarla road/Lane.cpp)
BUS_MIN_M = 2.8     # a "restricted" lane this wide is a bus lane (netconvert's OSM footways are 2 m "restricted")
FOOTWAYS = {"footway", "path", "pedestrian"}
ROADS = {"motorway", "trunk", "primary", "secondary", "tertiary", "unclassified", "residential", "living_street",
         "service", "motorway_link", "trunk_link", "primary_link", "secondary_link", "tertiary_link", "road"}
NO_PAVEMENT = {"motorway", "motorway_link", "trunk", "trunk_link"}
VOETPAD = {"voetpad", "voetgangersgebied", "voetpad op trap"}
JOIN_M = 2.0        # a moved pavement's kerb extension across the bay, along the kerb
MOVE_REACH_M = 8.0  # a pavement OSM puts at a kerb the BGT has no pavement at: the walkway this far out is the real one
WALKWAYS = VOETPAD | {"woonerf", "inrit"}       # BGT wegdeel functions a moved pavement may lie on (then erf: yards)
SOURCES = ("osm_sidewalk_tag", "osm_footway", "bgt_voetpad", "crossing_landing", "junction_corner", "moved_bgt",
           "moved_osm_footway", "moved_join")  # provenance "inferred": what set the width
TRAFFIC = {"driving", "parking", "biking", "bidirectional", "bus", "taxi", "hov", "restricted", "entry", "exit",
           "onRamp", "offRamp", "slipLane"}

CUT_STEP_M = 0.25   # a pavement is held against the cycle paths this often along it
CUT_GAP_M = 0.03    # and keeps this far off them
TUCK_M = 0.15       # the kerb may stand this far over the BGT's outline of a cycle path (never over the map's own lane): the
#                     cut's edge bends every MESH_STEP_M only, and clear of the whole outline it left a strip of grass
CUT_MIN_M = 0.5     # what is left beside a cycle path is laid down to this width (a kerbed strip between road and path)
MESH_STEP_M = 2.0   # CARLA draws a sidewalk lane's cross-section every so often (map.carla.vertex_distance)
CUT_RUN_M = 2.05    # CARLA draws no road of its own shorter than 2 m (Map.cpp IsOrphanSliverRoad)
PIECES = "__pieces__"   # plan's key for the pavement pieces of their own (junction corners)

_SLABS = {}         # str(map dir) -> [(shapely Polygon in CARLA x, y, top z)] of the last world generated
_PROV = {}          # str(map dir) -> the pavements' provenance (provenance_of)


def _side_tags(tags):
    """{"left": bool, "right": bool, "separate": {side,...}}: the pavements a road way's tags say it has, left and
    right of its drawing direction."""
    out = {"left": False, "right": False, "separate": set()}
    v = str(tags.get("sidewalk", "")).lower()
    for side in ("left", "right"):
        if v in ("both", "yes", side) or str(tags.get("sidewalk:both", "")).lower() == "yes" or \
                str(tags.get(f"sidewalk:{side}", "")).lower() == "yes":
            out[side] = True
        if v == "separate" or "separate" in (str(tags.get("sidewalk:both", "")).lower(),
                                             str(tags.get(f"sidewalk:{side}", "")).lower()):
            out["separate"].add(side)
    return out


def _metres(v):
    """OSM's width tag in metres ("2", "1.5 m", "2,5"), None when missing or unreadable."""
    import re
    m = re.match(r"\s*([0-9]+(?:[.,][0-9]+)?)\s*(m|metres?|meters?)?\s*$", str(v or ""))
    if not m:
        return None
    w = float(m.group(1).replace(",", "."))
    return w if 0.5 <= w <= 20.0 else None


def osm_evidence(mdir, to_xy):
    """(road segments, footway segments) of map.osm in OpenDRIVE x, y: [(x0, y0, x1, y1, side tags)] of the road ways
    and [(x0, y0, x1, y1, width or None)] of the footways (FOOTWAYS, not areas or steps; width: OSM's width tag)."""
    nodes, roads, feet = {}, [], []
    osm = Path(mdir) / "map.osm"
    if not osm.exists():
        return roads, feet
    for _, el in ET.iterparse(str(osm), events=("end",)):
        if el.tag == "node":
            nodes[el.get("id")] = (float(el.get("lat")), float(el.get("lon")))
        elif el.tag == "way":
            t = {c.get("k"): c.get("v") for c in el.findall("tag")}
            hw = t.get("highway")
            if hw in ROADS or (hw in FOOTWAYS and t.get("area") != "yes"):
                pts = []
                for nd in el.findall("nd"):
                    ll = nodes.get(nd.get("ref"))
                    if ll is not None:
                        pts.append(tuple(to_xy(*ll)))
                st = _side_tags(t) if hw in ROADS else None
                fw = _metres(t.get("width")) if hw in FOOTWAYS else None
                for a, b in zip(pts, pts[1:]):
                    if a != b:
                        (roads.append((a[0], a[1], b[0], b[1], st)) if hw in ROADS else
                         feet.append((a[0], a[1], b[0], b[1], fw)))
            el.clear()
    return roads, feet


# BGT surfaces nobody walks along (round 3: at Kennedyplein OSM's sidewalk=right and a footway line laid a 2 m
# pavement where the BGT has carriageway and bus lane, between the map's road and its cycle path; crowd walkers stood
# trapped on it). A pavement from OSM evidence whose middle lies on one of these is not laid.
NOT_WALKED = {"wegdeel": ("rijbaan", "OV-baan", "fietspad", "parkeervlak", "spoorbaan", "overweg"),
              "ondersteunendwegdeel": ("",), "begroeidterreindeel": ("",), "waterdeel": ("",)}


def bgt_not_walked(mdir, to_xy):
    """Shapely polygons (OpenDRIVE x, y) of the BGT's surfaces that are no pavement (NOT_WALKED: carriageways, bus
    lanes, cycle paths, parking bays, rails, verges and islands, green, water), [] without real/bgt.json."""
    def keep(s):
        pre = NOT_WALKED.get(s.get("c"))
        return pre is not None and any(str(s.get("f") or "").startswith(k) for k in pre)
    return _bgt_polys(mdir, to_xy, keep)


def _bgt_polys(mdir, to_xy, keep):
    """Shapely polygons (OpenDRIVE x, y) of the BGT surfaces s (real/bgt.json) with keep(s), [] without the file."""
    p = Path(mdir) / "real" / "bgt.json"
    if not p.exists():
        return []
    from shapely.geometry import Polygon
    out = []
    for s in (json.loads(p.read_text()).get("surfaces") or []):
        if not s.get("r") or not keep(s):
            continue
        rings = [[tuple(to_xy(lat, lon)) for lon, lat in ring] for ring in s["r"]]
        try:
            g = Polygon(rings[0], rings[1:]).buffer(0)
        except (ValueError, TypeError):
            continue
        if not g.is_empty:
            out.append(g)
    return out


def bgt_voetpad(mdir, to_xy):
    """Shapely polygons (OpenDRIVE x, y) of the BGT's voetpad around the map (real/bgt.json), [] elsewhere."""
    return _bgt_polys(mdir, to_xy, lambda s: s.get("c") == "wegdeel" and s.get("f") in VOETPAD)


def bgt_fietspad(mdir, to_xy):
    """Shapely polygons (OpenDRIVE x, y) of the BGT's cycle paths (real/bgt.json), [] elsewhere."""
    return _bgt_polys(mdir, to_xy, lambda s: s.get("c") == "wegdeel" and str(s.get("f") or "").startswith("fietspad"))


def bgt_walkable(mdir, to_xy):
    """([public walkways], [yards]): shapely polygons (OpenDRIVE x, y) of the BGT surfaces a moved pavement may lie
    on: wegdeel voetpad, voetgangersgebied, voetpad op trap, woonerf, inrit (WALKWAYS); then onbegroeidterreindeel
    erf (yards, used only where no walkway is in reach). ([], []) without real/bgt.json."""
    return (_bgt_polys(mdir, to_xy, lambda s: s.get("c") == "wegdeel" and s.get("f") in WALKWAYS),
            _bgt_polys(mdir, to_xy, lambda s: s.get("c") == "onbegroeidterreindeel" and
                       "erf" in (s.get("f"), s.get("v"))))


def _ray_hits(tree, geoms, x, y, nx, ny, reach):
    """Distance along the ray from (x, y) outward (nx, ny) to the first of geoms it enters, or reach."""
    from shapely.geometry import LineString, Point
    ray = LineString([(x + nx * 0.05, y + ny * 0.05), (x + nx * reach, y + ny * reach)])
    best = reach
    for k in tree.query(ray):
        g = geoms[int(k)]
        if g.contains(Point(x + nx * 0.05, y + ny * 0.05)):
            return 0.0
        inter = g.intersection(ray)
        if inter.is_empty:
            continue
        for piece in getattr(inter, "geoms", [inter]):
            for px, py in getattr(piece, "coords", []):
                best = min(best, (px - x) * nx + (py - y) * ny)
    return max(0.0, best)


def _ray_span(tree, geoms, x, y, nx, ny, start_max=0.8, reach=MAX_M + 1.0):
    """How far out the area that starts within start_max of (x, y) along the ray reaches (0: none)."""
    from shapely.geometry import LineString
    ray = LineString([(x - nx * 0.3, y - ny * 0.3), (x + nx * reach, y + ny * reach)])
    out = 0.0
    for k in tree.query(ray):
        inter = geoms[int(k)].intersection(ray)
        for piece in getattr(inter, "geoms", [inter]):
            cs = list(getattr(piece, "coords", []))
            if len(cs) < 2:
                continue
            ts = sorted((px - x) * nx + (py - y) * ny for px, py in (cs[0], cs[-1]))
            if ts[0] <= start_max and ts[1] > out:
                out = ts[1]
    return out


def _ray_intervals(tree, geoms, x, y, nx, ny, reach):
    """[[from, to]] along the ray from (x, y) outward (nx, ny), up to reach, of the stretches inside geoms, nearest
    first; stretches less than 0.3 m apart merged (two voetpad parts that touch)."""
    from shapely.geometry import LineString
    ray = LineString([(x, y), (x + nx * reach, y + ny * reach)])
    iv = []
    for k in tree.query(ray):
        inter = geoms[int(k)].intersection(ray)
        for piece in getattr(inter, "geoms", [inter]):
            cs = list(getattr(piece, "coords", []))
            if len(cs) >= 2:
                iv.append(sorted((px - x) * nx + (py - y) * ny for px, py in (cs[0], cs[-1])))
    out = []
    for a, b in sorted(iv):
        if out and a <= out[-1][1] + 0.3:
            out[-1][1] = max(out[-1][1], b)
        else:
            out.append([a, b])
    return out


def _moved_runs(mvs, rows, min_run=2):
    """[(first, last sample, gaps, widths, sources)] of the moved pavements (mvs: per kerb sample (gap, width, source)
    or None; rows: the kerb's [(s, width)]): runs of at least min_run samples where the kerb has no pavement, the gap
    and width each the median of five samples within the run (a pavement runs straight, the BGT's edges do not)."""
    ok = [m is not None and w <= 0 for m, (_, w) in zip(mvs, rows)]
    out, i, n = [], 0, len(ok)
    while i < n:
        if not ok[i]:
            i += 1
            continue
        j = i
        while j + 1 < n and ok[j + 1]:
            j += 1
        if j - i + 1 >= min_run:
            gs = [mvs[k][0] for k in range(i, j + 1)]
            ws = [mvs[k][1] for k in range(i, j + 1)]

            def med(v, k):
                win = sorted(v[max(0, k - 2):k + 3])
                return win[len(win) // 2]
            out.append((i, j, [round(med(gs, k), 2) for k in range(len(gs))],
                        [round(med(ws, k), 2) for k in range(len(ws))], [mvs[k][2] for k in range(i, j + 1)]))
        i = j + 1
    return out


def _lay_moved(r, si, s0, s1, lanes, sign, rows, runs, kerb, room, junction_end, stats=None):
    """The joins [(s from, s to, width)] of the kerb's moved pavements, laid over the kerb's rows as the landings are
    (_with_landings), and those pavements as pieces of their own ({"kind": "strip", ...}: the inner edge's points,
    tangents, widths and elevations, side, ring, z, area). A moved run is joined by a kerb extension across the bay,
    JOIN_M along the kerb and as deep as the gap plus the moved pavement: at the kerb sample before / after it where
    the kerb has a pavement, and at the road's end where it meets a junction; elsewhere it ends half a step past its
    last sample."""
    import numpy as np
    from shapely.geometry import Polygon
    n = len(rows)
    strips, joins = [], []

    def join(s, reach, a, b):
        """A join over [a, b] reaching `reach` out from the kerb at s (when there is room); True when laid."""
        *_, ex, ey, nx, ny = kerb(r, min(max(s, s0), s1 - 1e-3), s0, lanes, sign)
        if room(r.id, ex, ey, nx, ny, reach + GAP_M) < reach + GAP_M - 1e-6:
            return False
        a, b = max(a, s0), min(b, s1)
        joins.append((a, b, round(reach, 2)))
        if stats is not None:
            stats["moved_join"] = stats.get("moved_join", 0.0) + (b - a) * reach
        return True
    h = JOIN_M / 2
    for i, j, gaps, ws, srcs in runs:
        pts = [(rows[k][0], gaps[k - i], ws[k - i]) for k in range(i, j + 1)]
        sa, sb = rows[i][0], rows[j][0]
        if i > 0 and rows[i - 1][1] > 0 and join(rows[i - 1][0], gaps[0] + ws[0], rows[i - 1][0] - h,
                                                 rows[i - 1][0] + h):
            pts.insert(0, (rows[i - 1][0], gaps[0], ws[0]))
        elif i == 0 and si == 0 and junction_end(r, False) and join(s0, gaps[0] + ws[0], s0, s0 + JOIN_M):
            pts.insert(0, (s0, gaps[0], ws[0]))
        else:
            pts.insert(0, (max(s0, sa - STEP_M / 2), gaps[0], ws[0]))
        if j < n - 1 and rows[j + 1][1] > 0 and join(rows[j + 1][0], gaps[-1] + ws[-1], rows[j + 1][0] - h,
                                                     rows[j + 1][0] + h):
            pts.append((rows[j + 1][0], gaps[-1], ws[-1]))
        elif j == n - 1 and si == len(r.sections) - 1 and junction_end(r, True) and \
                join(s1, gaps[-1] + ws[-1], s1 - JOIN_M, s1):
            pts.append((s1, gaps[-1], ws[-1]))
        else:
            pts.append((min(s1, rows[j][0] + STEP_M / 2), gaps[-1], ws[-1]))
        pts = [p for k, p in enumerate(pts) if k == 0 or p[0] - pts[k - 1][0] > 0.2]
        if len(pts) < 2:
            continue
        P, N, W, Z = [], [], [], []
        for s, g, w in pts:
            s = min(max(s, s0), s1 - 1e-3)
            *_, ex, ey, nx, ny = kerb(r, s, s0, lanes, sign)
            P.append((ex + nx * g, ey + ny * g))
            N.append((nx, ny))
            W.append(w)
            Z.append(r.z(s))
        P = np.array(P)
        T = []
        for k in range(len(P)):
            d = P[min(k + 1, len(P) - 1)] - P[max(k - 1, 0)]
            L = float(np.hypot(*d))
            T.append((float(d[0] / L), float(d[1] / L)) if L > 1e-6 else (-N[k][1] * sign, N[k][0] * sign))
        outer = [(float(P[k][0] + N[k][0] * W[k]), float(P[k][1] + N[k][1] * W[k])) for k in range(len(P))]
        ring = [(float(x), float(y)) for x, y in P] + outer[::-1]
        g = Polygon(ring).buffer(0)
        area = float(g.area) if not g.is_empty else 0.0
        strips.append({"kind": "strip", "pts": [(float(x), float(y)) for x, y in P], "tans": T, "ws": W, "zs": Z,
                       "side": sign, "ring": ring, "z": float(sum(Z) / len(Z)), "area": area})
        if stats is not None:
            key = max(set(srcs), key=srcs.count)
            stats[key] = stats.get(key, 0.0) + area
    return joins, strips


def plan(xodr_text, roads_osm, feet, voetpad=(), walls=None, water=None, default_m=DEFAULT_M, stats=None,
         crossings=(), not_walked=(), walkable=None, trace=None, cycle_paths=(), cuts=None):
    """{road id: {(section index, sign): [(s, width), ...]}} of the sidewalk lanes to add (sign -1 right, +1 left of
    the reference line; s from the road's start), and their outlines [(ring of (x, y), z)] (OpenDRIVE x, y; z the
    road's elevation there). walls / water: shapely geometries (OpenDRIVE x, y) a pavement must keep clear of.
    stats: a dict filled with the pavement's m2 per source that set its width (SOURCES). crossings: OSM crossing
    nodes (roadmarks.osm_crossing_nodes: x, y, dir of the street, width): a pavement lands at both ends of each.
    not_walked: polygons where no pavement runs (bgt_not_walked): a pavement from OSM's tags or footways whose middle
    lies on one is not laid there (the real one is elsewhere: the map's road is narrower than the real street).
    It moves out instead (round 4): to the first walkway within MOVE_REACH_M of the kerb on the same side, before
    another road, a building or water (walkable: bgt_walkable's (walkways, yards); default (voetpad, ()); else an OSM
    footway line there, at its width tag or default_m), at that walkway's width; the same where a pavement from OSM
    would be squeezed between two traffic lanes. The moved pavement is a road of its own (a "pavement strip" in
    PIECES, beyond the parking bay or verge, which stays ground), joined to the kerb's pavement before and after it and
    to the junction at a road's end by a kerb extension across the bay (as Dutch streets end their parking bays
    short of a corner). Only where nothing walkable lies in reach is the pavement dropped. trace: a list filled with
    one dict per kerb sample whose OSM pavement was vetoed or squeezed ("x", "y" of its middle, "want", "why",
    "outcome": "moved" | "kerb" | "dropped", "gap", "w", "src", "kerb": (x, y, nx, ny), "road"). cycle_paths: the
    BGT's cycle paths; whatever was planned is cut there and at the map's own bike lanes (cut_paths; cuts: a dict given
    the "m2" taken out).

    Kerbs of carriageways get them; so does the outer side of a cycle path of its own (the side away from every
    carriageway: the Dutch street of pavement | cycle path | verge | carriageway), from footways and the voetpad,
    not the street's sidewalk tags."""
    import numpy as np
    from shapely.geometry import LineString, Polygon
    from shapely.strtree import STRtree
    from .odroutline import parse, lane_outlines, _eval_records
    from .roadmarks import CARRIAGEWAY, DRIVEN
    roads, _ = parse(xodr_text)

    def driven(lanes_by_side):
        return any(typ in DRIVEN or (typ == "restricted" and _eval_records(w, 0.0) >= BUS_MIN_M)
                   for lanes in lanes_by_side.values() for _, typ, w in lanes)
    drive_roads = {r.id for r in roads if any(driven(sides) for _, _, sides in r.sections)}
    surf, owner = [], []
    for r in roads:
        for ring in lane_outlines(r, CARRIAGEWAY | {"sidewalk", "walking", "curb", "none", "border", "median"},
                                  step=2.0):
            if len(ring) >= 3:
                g = Polygon(ring).buffer(0)
                if not g.is_empty:
                    surf.append(g)
                    owner.append(r.id)
    blockers = list(walls or []) + list(water or [])
    surf_tree = STRtree(surf) if surf else None
    drive_geoms = [g for g, o in zip(surf, owner) if o in drive_roads]
    drive_owner = [o for o in owner if o in drive_roads]
    drive_tree = STRtree(drive_geoms) if drive_geoms else None
    block_tree = STRtree(blockers) if blockers else None
    vp = [g for g in voetpad if not g.is_empty]
    vp_tree = STRtree(vp) if vp else None
    tr, tr_owner = [], []           # traffic lanes (carriageways, cycle paths): what a pavement's far edge may not touch
    for r in roads:
        for ring in lane_outlines(r, TRAFFIC, step=2.0):
            if len(ring) >= 3:
                g = Polygon(ring).buffer(0)
                if not g.is_empty:
                    tr.append(g)
                    tr_owner.append(r.id)
    tr_tree = STRtree(tr) if tr else None

    def traffic_beyond(rid, x, y):
        """Is (x, y) on another road's traffic lane?"""
        if tr_tree is None:
            return False
        from shapely.geometry import Point
        p = Point(x, y)
        return any(tr_owner[int(k)] != rid and tr[int(k)].contains(p) for k in tr_tree.query(p))
    nw = [g for g in not_walked if not g.is_empty]
    nw_tree = STRtree(nw) if nw else None

    def not_walked_at(x, y):
        if nw_tree is None:
            return False
        from shapely.geometry import Point
        p = Point(x, y)
        return any(nw[int(k)].contains(p) for k in nw_tree.query(p))
    ra = np.array([[a, b, c, d] for a, b, c, d, _ in roads_osm]) if roads_osm else np.zeros((0, 4))
    fa = np.array([f[:4] for f in feet], dtype=float) if feet else np.zeros((0, 4))
    fwid = [(f[4] if len(f) > 4 else None) for f in feet] if feet else []
    pub, yards = walkable if walkable is not None else (voetpad, ())
    wk = [[g for g in grp if not g.is_empty] for grp in (pub, yards)]
    wk_trees = [STRtree(g) if g else None for g in wk]
    links = _road_links(xodr_text)
    cr = [(c["x"], c["y"], c["dir"][0], c["dir"][1], float(c.get("width") or DEFAULT_CROSSING_M)) for c in crossings]
    ca = np.array([[c[0], c[1]] for c in cr]) if cr else np.zeros((0, 2))

    def seg_near(arr, x, y, hx, hy, reach, parallel=0.9):
        """Indices of segments of arr whose nearest point to (x, y) is within reach and that run along (hx, hy)."""
        if not len(arr):
            return [], None, None
        x0, y0, x1, y1 = arr.T
        dx, dy = x1 - x0, y1 - y0
        L2 = np.maximum(dx * dx + dy * dy, 1e-9)
        u = np.clip(((x - x0) * dx + (y - y0) * dy) / L2, 0.0, 1.0)
        px, py = x0 + u * dx, y0 + u * dy
        d = np.hypot(px - x, py - y)
        L = np.sqrt(L2)
        cos = np.abs(dx * hx + dy * hy) / L
        idx = np.nonzero((d <= reach) & (cos >= parallel))[0]
        return idx, px, py

    def room(rid, ex, ey, nx, ny, probe):
        """Metres free outward from (ex, ey) before another road, a building or water, up to probe."""
        free = probe
        if surf_tree is not None:
            own = [k for k in surf_tree.query(LineString([(ex, ey), (ex + nx * free, ey + ny * free)]))
                   if owner[int(k)] != rid]
            if own:
                sub = [surf[int(k)] for k in own]
                free = min(free, _ray_hits(STRtree(sub), sub, ex, ey, nx, ny, free))
        if block_tree is not None:
            free = min(free, _ray_hits(block_tree, blockers, ex, ey, nx, ny, free))
        return free

    def squeezed(rid, ex, ey, nx, ny, outer, far):
        """Would a pavement out to `outer` from the kerb end against another road's traffic lane (a separator)?"""
        return far < outer + 0.5 and traffic_beyond(rid, ex + nx * (far + GAP_M + 0.3), ey + ny * (far + GAP_M + 0.3))

    def moved(rid, ex, ey, nx, ny, hx, hy):
        """(gap from the kerb, width, source, room) of the walkway a pavement OSM puts at this kerb really runs on: the
        first BGT walkway (then yard) the ray outward enters within MOVE_REACH_M, before another road, a building or
        water, at least MIN_M of it (no more than MAX_M); else the nearest OSM footway line running along the street
        there (its width tag or default_m) not on a surface nobody walks along. None: nothing walkable in reach."""
        far = room(rid, ex, ey, nx, ny, MOVE_REACH_M + MAX_M + GAP_M) - GAP_M
        for geoms, tree in zip(wk, wk_trees):
            if tree is None:
                continue
            for a, b in _ray_intervals(tree, geoms, ex, ey, nx, ny, MOVE_REACH_M + MAX_M):
                if a > MOVE_REACH_M or a + MIN_M > far:
                    break
                w = min(b, far, a + MAX_M) - max(a, 0.0)
                if w >= MIN_M and not squeezed(rid, ex, ey, nx, ny, max(a, 0.0) + w, far):
                    return max(a, 0.0), w, "moved_bgt", far
        best = None
        idx, px, py = seg_near(fa, ex + nx * MOVE_REACH_M / 2, ey + ny * MOVE_REACH_M / 2, hx, hy,
                               MOVE_REACH_M / 2 + 0.01)
        for i in idx:
            i = int(i)
            d = (px[i] - ex) * nx + (py[i] - ey) * ny
            fw = min(fwid[i] or default_m, MAX_M)
            a = d - fw / 2
            if a < 0.0 or a > MOVE_REACH_M or d + fw / 2 > far or not_walked_at(px[i], py[i]) or \
                    squeezed(rid, ex, ey, nx, ny, d + fw / 2, far):
                continue
            if best is None or a < best[0]:
                best = (a, fw, "moved_osm_footway", far)
        return best

    def junction_end(r, at_end):
        el = links.get(r.id, {}).get("successor" if at_end else "predecessor")
        return bool(el) and el[0] == "junction"

    laid, laid_own = [], []         # the pavements of the first pass, which a landing can join
    laid_tree = None

    def landing_width(rid, sign, ex, ey, nx, ny):
        """How far a crossing's landing reaches out from the kerb: to the nearest walking surface it can join within
        LANDING_PROBE_M (the edge of the next road, e.g. the cycle path beside the street; a pavement laid for another
        kerb; a building's wall), so the crossing's end reads as one with it; with nothing there, REFUGE_M (a small
        kerbed refuge). Never into another road, a building or water."""
        free = room(rid, ex, ey, nx, ny, LANDING_PROBE_M + GAP_M)
        cand = [free - GAP_M] if free < LANDING_PROBE_M + GAP_M - 1e-6 else []
        if laid_tree is not None:
            ray = LineString([(ex + nx * 0.3, ey + ny * 0.3), (ex + nx * LANDING_PROBE_M, ey + ny * LANDING_PROBE_M)])
            sub = [laid[int(k)] for k in laid_tree.query(ray)
                   if laid_own[int(k)] != (rid, sign) and laid[int(k)].intersects(ray)]
            if sub:
                d = _ray_hits(STRtree(sub), sub, ex, ey, nx, ny, LANDING_PROBE_M)
                cand.append(min(d + 0.3, free - GAP_M))
        return min(cand) if cand else min(REFUGE_M, free - GAP_M)

    def kerb(r, s, s0, lanes, sign):
        x, y, h = r.ref(s)
        t = _eval_records(r.offsets, s)
        for _, _typ, widths in lanes:
            t += sign * max(0.0, _eval_records(widths, s - s0))
        return x, y, h, t, x - math.sin(h) * t, y + math.cos(h) * t, -math.sin(h) * sign, math.cos(h) * sign

    out, rings, kerbs, moved_pieces = {}, [], [], []
    for r in roads:
        if r.junction not in ("-1", None, ""):
            continue
        for si, (s0, s1, sides) in enumerate(r.sections):
            drive = driven(sides)
            cycle = not drive and any(typ in ("biking", "restricted") for lanes in sides.values()
                                      for _, typ, _ in lanes)
            if not drive and not cycle:
                continue                # a footway or an empty section
            for sign in (-1, 1):
                lanes = sides.get(sign) or []
                if lanes and lanes[-1][1] in ("sidewalk", "walking"):
                    continue            # it has its pavement
                if any(typ not in CARRIAGEWAY | {"none", "border", "shoulder"} for _, typ, _ in lanes):
                    continue            # something outside the carriageway already (a median, a wall)
                if cycle:               # a cycle path: only its side away from every carriageway
                    *_, ex, ey, nx, ny = kerb(r, (s0 + s1) / 2, s0, lanes, sign)
                    ray = LineString([(ex + nx * 0.05, ey + ny * 0.05), (ex + nx * 12.0, ey + ny * 12.0)])
                    if drive_tree is not None and any(drive_owner[int(k)] != r.id and
                                                      drive_geoms[int(k)].intersects(ray)
                                                      for k in drive_tree.query(ray)):
                        continue
                rows, srcs, mvs, drops = [], [], [], {}
                for s in np.arange(s0 + STEP_M / 2, s1, STEP_M):
                    s = float(min(s, s1 - 0.5))
                    x, y, h, t, ex, ey, nx, ny = kerb(r, s, s0, lanes, sign)
                    hx, hy = math.cos(h), math.sin(h)
                    want, src = 0.0, None
                    # the street's tags: the OSM road way the road lies on (its centre within 6 m)
                    cx, cy = (x + ex) / 2, (y + ey) / 2
                    idx, _, _ = seg_near(ra, cx, cy, hx, hy, 6.0) if drive else ([], None, None)
                    for i in idx:
                        st = roads_osm[int(i)][4] or {}
                        x0, y0, x1, y1 = ra[int(i)]
                        same = (x1 - x0) * hx + (y1 - y0) * hy > 0
                        osm_side = ("left" if sign > 0 else "right") if same else ("right" if sign > 0 else "left")
                        if st.get(osm_side) and default_m > want:
                            want, src = default_m, "osm_sidewalk_tag"
                    # a footway beside the street, out from the kerb
                    idx, px, py = seg_near(fa, ex + nx * FOOT_REACH_M / 2, ey + ny * FOOT_REACH_M / 2, hx, hy,
                                           FOOT_REACH_M / 2 + 0.01)
                    for i in idx:
                        d = (px[int(i)] - ex) * nx + (py[int(i)] - ey) * ny
                        if 0.5 <= d <= FOOT_REACH_M and d + 1.0 > want:
                            want, src = d + 1.0, "osm_footway"
                    osm_want, why = (want, None) if src in ("osm_sidewalk_tag", "osm_footway") else (0.0, None)
                    if want > 0 and not_walked_at(ex + nx * want / 2, ey + ny * want / 2):
                        want, src, why = 0.0, None, "not_walked"    # the BGT says carriageway, bus lane, verge there
                    if vp_tree is not None:
                        span = _ray_span(vp_tree, vp, ex, ey, nx, ny)
                        if span > want:
                            want, src = span, "bgt_voetpad"
                    want = min(want, MAX_M)
                    free = room(r.id, ex, ey, nx, ny, max(want, DEFAULT_M) + GAP_M)   # measured without evidence too
                    w = min(want, free - GAP_M) if want > 0 else 0.0
                    if w > 0 and src in ("osm_sidewalk_tag", "osm_footway") and free - GAP_M < want + 0.5 and \
                            traffic_beyond(r.id, ex + nx * (free + 0.3), ey + ny * (free + 0.3)):
                        w, why = 0.0, "separator"   # squeezed between two traffic lanes (Kennedyplein)
                    mv, room_k = None, free - GAP_M
                    if why and w < MIN_M:      # the pavement OSM says is there lies further out: move it there
                        m = moved(r.id, ex, ey, nx, ny, hx, hy)
                        if m and m[0] < 0.5:    # it starts at the kerb after all (a yard, a woonerf)
                            w, src, room_k = m[0] + m[1], m[2], m[3]
                        elif m:
                            mv = m[:3]
                        drops[len(rows)] = (ex + nx * osm_want / 2, ey + ny * osm_want / 2, osm_want, why, m,
                                            (ex, ey, nx, ny))
                    rows.append((s, w if w >= MIN_M else 0.0, room_k))
                    srcs.append(src)
                    mvs.append(mv)
                rows = _clean(rows) if rows else []
                if stats is not None:
                    for (_, w), src in zip(rows, srcs):
                        if w > 0:       # a closed hole takes its neighbour's source
                            key = src or "osm_sidewalk_tag"
                            stats[key] = stats.get(key, 0.0) + w * STEP_M
                runs, joins = _moved_runs(mvs, rows), []
                if runs:
                    joins, strips = _lay_moved(r, si, s0, s1, lanes, sign, rows, runs, kerb, room, junction_end, stats)
                    for pc in strips:
                        moved_pieces.append(pc)
                        g = Polygon(pc["ring"]).buffer(0)
                        if not g.is_empty:
                            laid.append(g)
                            laid_own.append((r.id, sign))
                if trace is not None:
                    inrun = {k: run for run in runs for k in range(run[0], run[1] + 1)}
                    for k, (x_, y_, ow, why, m, kn) in drops.items():
                        e = {"x": x_, "y": y_, "want": ow, "why": why, "kerb": kn, "road": r.id}
                        if k in inrun:
                            i0, _, gaps, ws_, srcs_ = inrun[k]
                            e.update(outcome="moved", gap=gaps[k - i0], w=ws_[k - i0], src=srcs_[k - i0])
                        elif rows[k][1] > 0:
                            e.update(outcome="kerb", gap=0.0, w=rows[k][1], src=m[2] if m else None)
                        else:
                            e.update(outcome="dropped", gap=m[0] if m else None, w=m[1] if m else None,
                                     src=m[2] if m else None)
                        trace.append(e)
                kerbs.append((r, si, s0, s1, lanes, sign, drive, rows, joins))
                if any(w > 0 for _, w in rows):
                    for ring, _ in _outline(r, s0, lanes, sign, rows):
                        g = Polygon(ring).buffer(0)
                        if not g.is_empty:
                            laid.append(g)
                            laid_own.append((r.id, sign))
    # second pass: the crossings' landings, joining what the first pass laid
    laid_tree = STRtree(laid) if laid else None
    for r, si, s0, s1, lanes, sign, drive, rows, joins in kerbs:
        lands = _landings(r, s0, s1, lanes, sign, drive, cr, ca, kerb, landing_width) if len(ca) else []
        if lands or joins:
            rows = _with_landings(rows, lands + joins, s0, s1)
            if stats is not None:
                stats["crossing_landing"] = stats.get("crossing_landing", 0.0) + sum((b - a) * w for a, b, w in lands)
        if any(w > 0 for _, w in rows):
            out.setdefault(r.id, {})[(si, sign)] = rows
    # junction corners: the kerb ends of a junction's arms joined round the corner (pieces of their own)
    traffic = []
    for r in roads:
        for ring in lane_outlines(r, TRAFFIC, step=1.0):
            if len(ring) >= 3:
                g = Polygon(ring).buffer(0)
                if not g.is_empty:
                    traffic.append(g)
    pieces = _corner_pieces(roads, links, out, kerb, traffic, blockers) + moved_pieces
    if pieces:
        out[PIECES] = pieces
        for pc in pieces:
            if stats is not None and pc.get("kind") != "strip":     # a moved pavement counted by _lay_moved
                stats["junction_corner"] = stats.get("junction_corner", 0.0) + pc["area"]
    gone = cut_paths(out, roads, kerb, cycle_paths)
    if cuts is not None:
        cuts["m2"] = gone
    by_id = {r.id: r for r in roads}
    for rid, rp in out.items():
        for (si, sign), rows in rp.items() if rid != PIECES else ():
            s0, _s1, sides = by_id[rid].sections[si]
            rings.extend(_outline(by_id[rid], s0, sides.get(sign) or [], sign, rows))
    rings.extend((pc["ring"], pc["z"]) for pc in out.get(PIECES) or ())
    return out, rings


def _tangents(P):
    """Unit tangents along the points P (central differences)."""
    out = []
    for k in range(len(P)):
        a, b = P[max(k - 1, 0)], P[min(k + 1, len(P) - 1)]
        d = math.hypot(b[0] - a[0], b[1] - a[1]) or 1.0
        out.append(((b[0] - a[0]) / d, (b[1] - a[1]) / d))
    return out


def _cut(track, side, paths, tree):
    """What is left of one pavement beside the cycle paths: None when it touches none, else strips (_strip_xml's pieces).
    track: [(x, y, outward normal x, y, z, width)] every CUT_STEP_M along its inner edge; paths: shapely polygons, tree
    their STRtree. Each cross-section keeps its parts clear of the paths; a run of them is a strip that starts and ends at
    the path (a lane cannot: CARLA draws its width every MESH_STEP_M only, so a gap for a path would be smeared
    over the path's edges)."""
    from shapely.geometry import LineString, Polygon
    if len(track) < 2:
        return None
    ring = [(q[0], q[1]) for q in track] + [(q[0] + q[2] * q[5], q[1] + q[3] * q[5]) for q in track[::-1]]
    area = Polygon(ring).buffer(0)
    near = [paths[int(k)] for k in tree.query(area)]
    near = [g for g in near if g.intersection(area).area > 0.05]
    if not near:
        return None
    runs, live = [], []         # a run: [(section, from, to)], both sides of a path that parts the pavement
    for k, (x, y, nx, ny, _z, w) in enumerate(track):
        free = [(0.0, w)] if w > 0 else []
        ray = LineString([(x, y), (x + nx * w, y + ny * w)]) if w > 0 else None
        for g in near if ray is not None else ():
            hit = ray.intersection(g)
            for part in getattr(hit, "geoms", [hit]):
                if part.is_empty or part.length < 1e-3:
                    continue
                d = [(c[0] - x) * nx + (c[1] - y) * ny for c in part.coords]
                a, b = min(d) - CUT_GAP_M, max(d) + CUT_GAP_M
                free = [q for u, v in free for q in ((u, min(v, a)), (max(u, b), v)) if q[1] - q[0] > 1e-3]
        going = []
        for a, b in free:
            if b - a < CUT_MIN_M:
                continue
            run = next((r for r in live if r not in going and abs(r[-1][1] - a) <= 0.6 and
                        min(b, r[-1][2]) - max(a, r[-1][1]) > 0), None)
            if run is None:
                run = []
                runs.append(run)
            run.append((k, a, b))
            going.append(run)
        live = going
    out = []
    for full in runs:
        run, keep = [q[0] for q in full], [q[1:] for q in full]
        s = [0.0]
        for a, b in zip(run, run[1:]):
            s.append(s[-1] + math.dist(track[a][:2], track[b][:2]))
        if len(run) < 2 or s[-1] < CUT_RUN_M:
            continue
        n = max(1, int(math.ceil(s[-1] / MESH_STEP_M - 1e-6)))
        at = [min(range(len(s)), key=lambda i, v=s[-1] * j / n: abs(s[i] - v)) for j in range(n + 1)]
        P, W, Z, outer = [], [], [], []
        for j, i in enumerate(at):      # between two sections the edges run straight: clear of the path all the way
            span = keep[at[max(j - 1, 0)]:at[min(j + 1, n)] + 1]
            a, b = max(q[0] for q in span), min(q[1] for q in span)
            x, y, nx, ny, z, _w = track[run[i]]
            if b - a < CUT_MIN_M / 2:
                a, b = (a + b) / 2 - 0.02, (a + b) / 2 + 0.02
            P.append((x + nx * a, y + ny * a))
            outer.append((x + nx * b, y + ny * b))
            W.append(b - a)
            Z.append(z)
        ring = P + outer[::-1]
        g = Polygon(ring).buffer(0)
        if g.is_empty or g.area < 0.5:
            continue
        out.append({"kind": "strip", "pts": P, "tans": _tangents(P), "ws": W, "zs": Z, "side": side, "ring": ring,
                    "z": sum(Z) / len(Z), "area": float(g.area), "cut": True})
    return out


def _track(points):
    """[(x, y, nx, ny, z, w)] of _cut every CUT_STEP_M from sparser ones (straight between them)."""
    out = []
    for p, q in zip(points, points[1:]):
        n = max(1, int(math.ceil(math.dist(p[:2], q[:2]) / CUT_STEP_M)))
        for k in range(n):
            u = k / n
            v = [a + (b - a) * u for a, b in zip(p, q)]
            d = math.hypot(v[2], v[3]) or 1.0
            out.append((v[0], v[1], v[2] / d, v[3] / d, v[4], v[5]))
    return out + [tuple(points[-1])] if points else []


def cut_paths(out, roads, kerb, cycle_paths):
    """The plan `out` with every pavement cut where it lies on a cycle path: the path wins (2026-12-24: 8 % of
    eindhoven_centre's cycle path ran under a generated pavement, a red tongue lay on the kerb beside it, a crossing's
    landing closed the path). cycle_paths: shapely polygons (the BGT's fietspad); the map's own lanes for bikes count
    too, but not a road's own under its own pavement. Lanes that meet a path become pieces of their own. Returns the
    m2 taken out."""
    import numpy as np
    from shapely.geometry import Polygon
    from shapely.strtree import STRtree
    from .odroutline import lane_outlines
    geoms = [g for g in (p.buffer(-TUCK_M) for p in cycle_paths) if not g.is_empty]
    owner = [None] * len(geoms)
    for r in roads:
        for ring in lane_outlines(r, {"biking"}, step=1.0):
            g = Polygon(ring).buffer(0) if len(ring) >= 3 else None
            if g is not None and not g.is_empty:
                geoms.append(g)
                owner.append(r.id)
    if not geoms:
        return 0.0
    tree = STRtree(geoms)

    class Others:       # the paths but the road's own lanes
        def __init__(self, rid):
            self.rid = rid

        def query(self, area):
            return [k for k in tree.query(area) if owner[int(k)] is None or owner[int(k)] != self.rid]
    gone, pieces = 0.0, []

    def area_of(track):
        return sum((a[5] + b[5]) / 2 * math.dist(a[:2], b[:2]) for a, b in zip(track, track[1:]))
    by_id = {r.id: r for r in roads}
    for rid in [k for k in out if k != PIECES]:
        r = by_id[rid]
        for (si, sign), rows in list(out[rid].items()):
            s0, s1, sides = r.sections[si]
            lanes = sides.get(sign) or []
            rs, rw = [v for v, _ in rows], [w for _, w in rows]
            track = []
            for s in np.linspace(s0, s1, max(2, int(math.ceil((s1 - s0) / CUT_STEP_M)) + 1)):
                *_, ex, ey, nx, ny = kerb(r, min(max(float(s), s0), s1 - 1e-3), s0, lanes, sign)
                track.append((ex, ey, nx, ny, r.z(float(s)), float(np.interp(s, rs, rw))))
            left = _cut(track, sign, geoms, Others(rid))
            if left is None:
                continue
            gone += area_of(track) - sum(pc["area"] for pc in left)
            pieces.extend(left)
            del out[rid][(si, sign)]
        if not out[rid]:
            del out[rid]
    for pc in out.get(PIECES) or []:
        if pc.get("kind") == "strip":
            pts, side = pc["pts"], pc["side"]
            sparse = [(x, y, -ty * side, tx * side, z, w)
                      for (x, y), (tx, ty), z, w in zip(pts, pc["tans"], pc["zs"], pc["ws"])]
        else:
            side = pc["side"]
            curve = _hermite(pc["pa"], pc["ta"], pc["pb"], pc["tb"])
            n = len(curve) - 1
            sparse = [(x, y, -uy * side, ux * side, pc["z0"] + (pc["z1"] - pc["z0"]) * k / n,
                       pc["w0"] + (pc["w1"] - pc["w0"]) * k / n) for k, (x, y, ux, uy) in enumerate(curve)]
        track = _track(sparse)
        left = _cut(track, side, geoms, Others(None))
        if left is None:
            pieces.append(pc)
            continue
        gone += area_of(track) - sum(q["area"] for q in left)
        pieces.extend(left)
    out.pop(PIECES, None)
    if pieces:
        out[PIECES] = pieces
    return gone


def _landings(r, s0, s1, lanes, sign, drive, cr, ca, kerb, landing_width):
    """[(s from, s to, width)] of the pavement at the ends of the crossings that reach this kerb: a crossing of
    this street (its node on the road or the opposite direction's) lands on both kerbs; a cycle path's outer side
    gets the landing of a crossing of the street beside it (within LANDING_REACH_M). The landing is as deep as the
    crossing + 0.5 m each side, where roadmarks.crosswalk_objects puts the crossing (a node in the junction's mouth:
    at the road's end), and as wide as landing_width: a crossing never ends in a verge with no pavement."""
    import numpy as np
    from .odroutline import _eval_records
    xm, ym, _ = r.ref((s0 + s1) / 2)
    near = np.nonzero(np.hypot(ca[:, 0] - xm, ca[:, 1] - ym) <= (s1 - s0) / 2 + LANDING_REACH_M + 5.0)[0]
    if not len(near):
        return []
    ss = np.linspace(s0, s1, max(2, int((s1 - s0) / 1.0) + 1))
    refs = np.array([r.ref(float(v)) for v in ss])
    half = sum(max(0.0, _eval_records(w, 0.0)) for _, _, w in lanes) + 2.0
    out = []
    for k in near:
        cx, cy, ux, uy, cw = cr[int(k)]
        d = np.hypot(refs[:, 0] - cx, refs[:, 1] - cy)
        i = int(d.argmin())
        x, y, h = refs[i]
        hx, hy = math.cos(h), math.sin(h)
        if abs(hx * ux + hy * uy) < 0.8:
            continue                    # a crossing of another street
        ds = (cx - x) * hx + (cy - y) * hy
        lat = (cx - x) * -hy + (cy - y) * hx
        if (abs(lat) > half) if drive else not (2.0 <= abs(lat) <= LANDING_REACH_M):
            continue
        sc = float(ss[i] + ds)
        if not (-JUNCTION_REACH_M <= sc <= r.length + JUNCTION_REACH_M):
            continue                    # well past the road's end: another road's crossing
        edge = min(cw / 2 + 0.1, r.length / 2)
        sc = min(max(sc, edge), r.length - edge)
        a, b = max(s0, sc - cw / 2 - 0.5), min(s1, sc + cw / 2 + 0.5)
        if b - a < 0.5:
            continue
        *_, ex, ey, nx, ny = kerb(r, min(max(sc, s0), s1 - 0.01), s0, lanes, sign)
        w = landing_width(r.id, sign, ex, ey, nx, ny)
        if w >= MIN_M:
            out.append((a, b, round(w, 2)))
    return out


def _with_landings(rows, lands, s0, s1, ramp=0.4):
    """rows [(s, width)] with each landing (s from, s to, width) laid over them (the wider wins), ramping in over
    `ramp` m."""
    import numpy as np
    if rows:
        rs = np.array([v for v, _ in rows])
        rw = np.array([w for _, w in rows])
    pts = {round(v, 3) for v, _ in rows}
    for a, b, _ in lands:
        pts.update(round(min(max(v, s0), s1), 3) for v in (a - ramp, a, b, b + ramp))
    out = []
    for v in sorted(pts):
        base = float(np.interp(v, rs, rw)) if rows else 0.0
        land = max([w for a, b, w in lands if a - 1e-6 <= v <= b + 1e-6] or [0.0])
        if out and v - out[-1][0] < 0.05:
            continue
        out.append((v, round(max(base, land), 2)))
    return out


def _road_links(xodr_text):
    """{road id: {"predecessor"|"successor": (elementType, elementId, contactPoint)}} of the roads' own links."""
    import re
    out = {}
    for m in re.finditer(r"<road\b([^>]*)>(.*?)<planView", xodr_text, re.S):
        rid = re.search(r'\bid="([^"]*)"', m.group(1))
        if not rid:
            continue
        ends = {}
        for kind in ("predecessor", "successor"):
            k = re.search(rf"<{kind}\b([^>]*?)/?>", m.group(2))
            if k:
                a = dict(re.findall(r'(\w+)="([^"]*)"', k.group(1)))
                ends[kind] = (a.get("elementType"), a.get("elementId"), a.get("contactPoint"))
        out[rid.group(1)] = ends
    return out


def _hermite(pa, ta, pb, tb, n=40):
    """[(x, y, ux, uy)] along the cubic Hermite curve from pa (tangent ta) to pb (tangent tb), unit tangents."""
    pts = []
    for k in range(n + 1):
        t = k / n
        h00, h10, h01, h11 = 2 * t ** 3 - 3 * t ** 2 + 1, t ** 3 - 2 * t ** 2 + t, -2 * t ** 3 + 3 * t ** 2, t ** 3 - t ** 2
        x = h00 * pa[0] + h10 * ta[0] + h01 * pb[0] + h11 * tb[0]
        y = h00 * pa[1] + h10 * ta[1] + h01 * pb[1] + h11 * tb[1]
        d00, d10, d01, d11 = 6 * t ** 2 - 6 * t, 3 * t ** 2 - 4 * t + 1, -6 * t ** 2 + 6 * t, 3 * t ** 2 - 2 * t
        dx = d00 * pa[0] + d10 * ta[0] + d01 * pb[0] + d11 * tb[0]
        dy = d00 * pa[1] + d10 * ta[1] + d01 * pb[1] + d11 * tb[1]
        dn = math.hypot(dx, dy) or 1.0
        pts.append((x, y, dx / dn, dy / dn))
    return pts


def _corner_pieces(roads, links, lanes_plan, kerb, traffic, blockers):
    """Pavement round a junction's corners, where its arms' kerbs both have a pavement at the junction: the kerb end
    of one arm joined to the next arm's (the kerb a walker follows round the corner: same side, turning towards it,
    or straight on where a road just continues), along a cubic curve tangent to both kerbs, as wide as the two
    pavements there (linear between them). CARLA draws no pavement in a junction, so walkers waiting at a corner stood
    on the ground under the road (round 3, t0/t24 of the Nachtegaallaan zebra). A corner that would cover more than
    CORNER_OVERLAP of its area of any carriageway or cycle path (a cycle crossing round the corner, a side road's
    mouth on a straight join), or a building or water, is left out. Returns [{"pa", "ta", "pb", "tb", "side", "w0",
    "w1", "z0", "z1", "length", "ring", "z", "area"}] (OpenDRIVE x, y; side -1: the pavement right of the curve)."""
    import numpy as np
    from shapely.geometry import Polygon
    from shapely.strtree import STRtree

    ends = {}                       # junction id -> kerb ends [(road, s, sign, width, (x, y), t_in, n_out, z)]
    for r in roads:
        if r.junction not in ("-1", None, "") or r.id not in lanes_plan:
            continue
        lk = links.get(r.id, {})
        for kind, at_end in (("predecessor", False), ("successor", True)):
            el = lk.get(kind)
            if not el or el[0] != "junction":
                continue
            se = r.length if at_end else 0.0
            si = len(r.sections) - 1 if at_end else 0
            s0, s1, sides = r.sections[si]
            for sign in (-1, 1):
                rows = lanes_plan[r.id].get((si, sign))
                if not rows:
                    continue
                rs = [v for v, _ in rows]
                if min(abs(v - se) for v in rs) > STEP_M + 0.6:
                    continue            # the pavement stops short of the junction
                w = float(np.interp(se, rs, [w for _, w in rows]))
                if w < MIN_M:
                    continue
                lanes = sides.get(sign) or []
                *_, ex, ey, nx, ny = kerb(r, min(max(se, s0), s1 - 1e-3), s0, lanes, sign)
                h = r.ref(se)[2]
                t_in = (math.cos(h), math.sin(h)) if at_end else (-math.cos(h), -math.sin(h))
                ends.setdefault(el[1], []).append((r, se, sign, w, (ex, ey), t_in, (nx, ny), r.z(se)))
    tree = STRtree(traffic) if traffic else None
    btree = STRtree(list(blockers)) if blockers else None
    blockers = list(blockers or [])

    def cross(a, b):
        return a[0] * b[1] - a[1] * b[0]
    cands = []
    for jid, es in ends.items():
        for i, a in enumerate(es):
            side_a = 1 if cross(a[5], a[6]) > 0 else -1
            for j, b in enumerate(es):
                if i == j or a[0].id == b[0].id:
                    continue
                t_out = (-b[5][0], -b[5][1])
                side_b = 1 if cross(t_out, b[6]) > 0 else -1
                if side_a != side_b:
                    continue
                pa, pb = a[4], b[4]
                ch = (pb[0] - pa[0], pb[1] - pa[1])
                dist = math.hypot(*ch)
                if not (0.5 <= dist <= CORNER_MAX_M):
                    continue
                turn = math.atan2(cross(a[5], t_out), a[5][0] * t_out[0] + a[5][1] * t_out[1])
                if abs(turn) > math.radians(165):
                    continue
                if abs(turn) < math.radians(15):
                    if abs(cross(a[5], ch)) > 1.5:
                        continue        # straight on, but the kerbs do not line up
                elif (1 if turn > 0 else -1) != side_a:
                    continue            # the kerb turns away from its pavement: the far side of the junction
                if ch[0] * a[5][0] + ch[1] * a[5][1] < -0.5 or ch[0] * t_out[0] + ch[1] * t_out[1] < -0.5:
                    continue
                cands.append((dist, i, j, jid, a, b, t_out, side_a))
    cands.sort(key=lambda c: c[0])
    used, out = set(), []
    for dist, i, j, jid, a, b, t_out, side in cands:
        if (jid, i) in used or (jid, j) in used:
            continue
        k = 1.1 * dist
        ta, tb = (a[5][0] * k, a[5][1] * k), (t_out[0] * k, t_out[1] * k)
        curve = _hermite(a[4], ta, b[4], tb)
        length = sum(math.dist(p[:2], q[:2]) for p, q in zip(curve, curve[1:]))
        if length < 2.0:
            continue                    # CARLA skips link-less roads under 2 m (Map.cpp IsOrphanSliverRoad)
        best = None
        for w0, w1 in ((a[3], b[3]), (MIN_M, MIN_M)):
            edge_in, edge_out = [], []
            for kk, (x, y, ux, uy) in enumerate(curve):
                w = w0 + (w1 - w0) * kk / (len(curve) - 1)
                nx, ny = -uy * side, ux * side
                edge_in.append((x + nx * 0.05, y + ny * 0.05))
                edge_out.append((x + nx * w, y + ny * w))
            g = Polygon(edge_in + edge_out[::-1]).buffer(0)
            if g.is_empty or g.area < 1.0:
                continue
            bad = 0.0
            if tree is not None:
                bad = max([g.intersection(traffic[int(q)]).area for q in tree.query(g)] or [0.0])
            if btree is not None:
                bad = max([bad] + [g.intersection(blockers[int(q)]).area * 10 for q in btree.query(g)])
            if bad <= CORNER_OVERLAP * g.area:
                best = (w0, w1, g)
                break
        if best is None:
            continue
        w0, w1, g = best
        used.update({(jid, i), (jid, j)})
        ring = list(g.exterior.coords) if g.geom_type == "Polygon" else list(max(g.geoms, key=lambda p: p.area).exterior.coords)
        out.append({"pa": a[4], "ta": ta, "pb": b[4], "tb": tb, "side": side, "w0": round(w0, 2), "w1": round(w1, 2),
                    "z0": a[7], "z1": b[7], "length": length, "ring": ring, "z": (a[7] + b[7]) / 2,
                    "area": g.area, "between": (a[0].id, b[0].id)})
    return out


def _piece_xml(pc, rid):
    """An OpenDRIVE road of its own carrying only the piece's sidewalk lane: a paramPoly3 (normalized) reference line
    along the kerb curve, the elevation linear between the two ends, no links (CARLA meshes link-less roads of 2 m
    and more; with no driving lane it is no road for traffic)."""
    (xa, ya), (xb, yb) = pc["pa"], pc["pb"]
    hdg = math.atan2(pc["ta"][1], pc["ta"][0])
    c, s_ = math.cos(-hdg), math.sin(-hdg)

    def loc(v):
        return v[0] * c - v[1] * s_, v[0] * s_ + v[1] * c
    d = loc((xb - xa, yb - ya))
    ta, tb = loc(pc["ta"]), loc(pc["tb"])
    # P(t) = P0 + T0 t + (3 D - 2 T0 - T1) t^2 + (-2 D + T0 + T1) t^3, local frame (u along hdg, v left)
    bu, bv = ta
    cu, cv = 3 * d[0] - 2 * ta[0] - tb[0], 3 * d[1] - 2 * ta[1] - tb[1]
    du, dv = -2 * d[0] + ta[0] + tb[0], -2 * d[1] + ta[1] + tb[1]
    L = pc["length"]
    lane = (f'<lane id="{1 if pc["side"] > 0 else -1}" type="sidewalk" level="false"><link/>'
            f'<width sOffset="0" a="{pc["w0"]:.3f}" b="{(pc["w1"] - pc["w0"]) / L:.5f}" c="0" d="0"/>'
            f'<roadMark sOffset="0" type="none"/></lane>')
    side = f"<left>{lane}</left>" if pc["side"] > 0 else f"<right>{lane}</right>"
    return (f'<road name="pavement corner" length="{L:.3f}" id="{rid}" junction="-1"><link/>'
            f'<planView><geometry s="0" x="{xa:.3f}" y="{ya:.3f}" hdg="{hdg:.6f}" length="{L:.3f}">'
            f'<paramPoly3 aU="0" bU="{bu:.4f}" cU="{cu:.4f}" dU="{du:.4f}" aV="0" bV="{bv:.4f}" cV="{cv:.4f}" '
            f'dV="{dv:.4f}" pRange="normalized"/></geometry></planView>'
            f'<elevationProfile><elevation s="0" a="{pc["z0"]:.3f}" b="{(pc["z1"] - pc["z0"]) / L:.5f}" c="0" d="0"/>'
            f'</elevationProfile><lanes><laneSection s="0">{side}<center><lane id="0" type="none" level="false">'
            f'<roadMark sOffset="0" type="none"/></lane></center></laneSection></lanes><objects/><signals/></road>')


def _strip_xml(pc, rid):
    """An OpenDRIVE road of its own carrying a moved pavement's sidewalk lane: one normalized paramPoly3 per pair of
    points along the pavement's inner edge (cubic Hermite, tangent-continuous), the width and elevation linear
    between the points, no links."""
    P, T, W, Z = pc["pts"], pc["tans"], pc["ws"], pc["zs"]
    geos, wids, elev, s = [], [], [], 0.0
    for k in range(len(P) - 1):
        (xa, ya), (xb, yb) = P[k], P[k + 1]
        ch = math.hypot(xb - xa, yb - ya)
        if ch < 1e-3:
            continue
        ta, tb = (T[k][0] * ch, T[k][1] * ch), (T[k + 1][0] * ch, T[k + 1][1] * ch)
        hdg = math.atan2(ta[1], ta[0])
        c, s_ = math.cos(-hdg), math.sin(-hdg)

        def loc(v):
            return v[0] * c - v[1] * s_, v[0] * s_ + v[1] * c
        d, la, lb = loc((xb - xa, yb - ya)), loc(ta), loc(tb)
        bu, bv = la
        cu, cv = 3 * d[0] - 2 * la[0] - lb[0], 3 * d[1] - 2 * la[1] - lb[1]
        du, dv = -2 * d[0] + la[0] + lb[0], -2 * d[1] + la[1] + lb[1]
        L, pu, pv = 0.0, 0.0, 0.0
        for q in range(1, 21):
            u = q / 20
            qu, qv = bu * u + cu * u * u + du * u ** 3, bv * u + cv * u * u + dv * u ** 3
            L += math.hypot(qu - pu, qv - pv)
            pu, pv = qu, qv
        geos.append(f'<geometry s="{s:.3f}" x="{xa:.3f}" y="{ya:.3f}" hdg="{hdg:.6f}" length="{L:.3f}">'
                    f'<paramPoly3 aU="0" bU="{bu:.4f}" cU="{cu:.4f}" dU="{du:.4f}" aV="0" bV="{bv:.4f}" '
                    f'cV="{cv:.4f}" dV="{dv:.4f}" pRange="normalized"/></geometry>')
        wids.append(f'<width sOffset="{s:.3f}" a="{W[k]:.3f}" b="{(W[k + 1] - W[k]) / L:.5f}" c="0" d="0"/>')
        elev.append(f'<elevation s="{s:.3f}" a="{Z[k]:.3f}" b="{(Z[k + 1] - Z[k]) / L:.5f}" c="0" d="0"/>')
        s += L
    lane = (f'<lane id="{1 if pc["side"] > 0 else -1}" type="sidewalk" level="false"><link/>{"".join(wids)}'
            f'<roadMark sOffset="0" type="none"/></lane>')
    side = f"<left>{lane}</left>" if pc["side"] > 0 else f"<right>{lane}</right>"
    return (f'<road name="pavement strip" length="{s:.3f}" id="{rid}" junction="-1"><link/>'
            f'<planView>{"".join(geos)}</planView><elevationProfile>{"".join(elev)}</elevationProfile>'
            f'<lanes><laneSection s="0">{side}<center><lane id="0" type="none" level="false">'
            f'<roadMark sOffset="0" type="none"/></lane></center></laneSection></lanes><objects/><signals/></road>')


def _clean(rows, min_run=2):
    """[(s, width)] from [(s, width, room)]: pavement runs shorter than min_run samples dropped, each width no more
    than its neighbours' + 0.5 m (a wider pavement at one sample is a gap in the building row, not the pavement),
    then the median of five samples within the run, never more than the room at the sample."""
    ws = [w for _, w, _ in rows]
    room = [c for _, _, c in rows]
    n = len(ws)
    # a one-sample hole in a pavement (a gap between two voetpad parts, a footway that bends away) is closed where
    # there is room
    for k in range(1, n - 1):
        if ws[k] <= 0 < ws[k - 1] and ws[k + 1] > 0 and room[k] >= MIN_M:
            ws[k] = min(ws[k - 1], ws[k + 1], room[k])
    i = 0
    while i < n:
        if ws[i] > 0:
            j = i
            while j < n and ws[j] > 0:
                j += 1
            if j - i < min_run:
                for k in range(i, j):
                    ws[k] = 0.0
            i = j
        else:
            i += 1
    for k in range(n):
        nb = [ws[m] for m in (k - 1, k + 1) if 0 <= m < n and ws[m] > 0]
        if ws[k] > 0 and nb:
            ws[k] = min(ws[k], max(nb) + 0.5)
    # a kerb runs straight: dips of a sample or two filled (the widths' closing: the largest of three neighbours, then
    # the smallest of three), then the median of five samples (15 m) within each run, so the pavement's edge does
    # not follow every dent of the voetpad or the building row; never past the room at the sample
    pos = [w > 0 for w in ws]
    dil = [max(ws[m] for m in range(max(0, k - 1), min(n, k + 2)) if pos[m]) if pos[k] else 0.0 for k in range(n)]
    ws = [min(min(dil[m] for m in range(max(0, k - 1), min(n, k + 2)) if pos[m]), room[k]) if pos[k] else 0.0
          for k in range(n)]
    sm = list(ws)
    for k in range(n):
        if ws[k] > 0:
            win = sorted(ws[m] for m in range(max(0, k - 2), min(n, k + 3)) if ws[m] > 0)
            sm[k] = min(win[len(win) // 2], room[k])
    return [(r[0], round(w, 2)) for r, w in zip(rows, sm)]


def _outline(road, s0, lanes, sign, rows):
    """[(ring, z)] of the pavement's runs (OpenDRIVE x, y), z the road's mean elevation along the run."""
    from .odroutline import _eval_records
    out, cur = [], []
    for s, w in rows + [(None, 0.0)]:
        if s is not None and w > 0:
            x, y, h = road.ref(s)
            t = _eval_records(road.offsets, s)
            for _, _typ, widths in lanes:
                t += sign * max(0.0, _eval_records(widths, s - s0))
            nx, ny = -math.sin(h), math.cos(h)
            cur.append(((x + nx * t, y + ny * t), (x + nx * (t + sign * w), y + ny * (t + sign * w)),
                        road.z(s)))
        elif cur:
            if len(cur) >= 2:
                ring = [a for a, _, _ in cur] + [b for _, b, _ in cur[::-1]]
                out.append((ring, sum(z for _, _, z in cur) / len(cur)))
            cur = []
    return out


def apply(xodr_text, lanes_plan):
    """The OpenDRIVE text with the planned sidewalk lanes (plan) outside each road's outermost lane: width records
    every STEP_M (linear between the samples, from the section's start), no road mark."""
    if not lanes_plan:
        return xodr_text, 0
    root = ET.fromstring(xodr_text.encode("utf-8"))
    n = 0
    pieces = lanes_plan.get(PIECES) or []
    for road in root.findall("road"):
        rp = lanes_plan.get(road.get("id"))
        if not rp:
            continue
        secs = road.findall("lanes/laneSection")
        for (si, sign), rows in rp.items():
            if si >= len(secs):
                continue
            sec = secs[si]
            s0 = float(sec.get("s", 0.0))
            tag = "left" if sign > 0 else "right"
            side = sec.find(tag)
            if side is None:
                side = ET.SubElement(sec, tag)
            ids = [int(l.get("id")) for l in side.findall("lane")]
            lid = (max(ids) + 1 if ids else 1) if sign > 0 else (min(ids) - 1 if ids else -1)
            lane = ET.SubElement(side, "lane", {"id": str(lid), "type": "sidewalk", "level": "false"})
            ET.SubElement(lane, "link")
            pts = [(0.0, rows[0][1])] + [(s - s0, w) for s, w in rows]
            for (a_s, a_w), (b_s, b_w) in zip(pts, pts[1:] + [(pts[-1][0] + STEP_M, pts[-1][1])]):
                ds = max(b_s - a_s, 1e-6)
                ET.SubElement(lane, "width", {"sOffset": f"{a_s:.3f}", "a": f"{a_w:.3f}",
                                              "b": f"{(b_w - a_w) / ds:.5f}", "c": "0", "d": "0"})
            ET.SubElement(lane, "roadMark", {"sOffset": "0", "type": "none"})
            n += 1
    if pieces:                      # roads of their own, after the last road (numeric ids: CARLA's RoadId)
        ids = [int(r.get("id")) for r in root.findall("road") if str(r.get("id", "")).isdigit()]
        nxt = max(ids or [0]) + 1
        roads_ = root.findall("road")
        at = list(root).index(roads_[-1]) + 1 if roads_ else len(root)
        for k, pc in enumerate(pieces):
            xml = _strip_xml(pc, nxt + k) if pc.get("kind") == "strip" else _piece_xml(pc, nxt + k)
            root.insert(at + k, ET.fromstring(xml))
            n += 1
    head = '<?xml version="1.0" encoding="UTF-8"?>\n' if xodr_text.lstrip().startswith("<?xml") else ""
    return head + ET.tostring(root, encoding="unicode"), n


def _blockers(mdir):
    """Shapely footprints (OpenDRIVE x, y) of the map's buildings and water bodies a pavement keeps clear of."""
    from shapely.geometry import Polygon
    out = []
    try:
        from . import inbuildings
        fp = inbuildings.footprints_path(mdir)
        for b in (inbuildings.load_footprints(fp) if fp else []):
            ring = [(x, -y) for x, y in b[4]]          # CARLA x, y -> OpenDRIVE
            if len(ring) >= 3:
                g = Polygon(ring).buffer(0)
                if not g.is_empty:
                    out.append(g)
    except Exception:  # noqa: BLE001 - no footprints: only the roads bound the pavements
        pass
    try:
        data = json.loads((Path(mdir) / "scenery.json").read_text()).get("water") or []
        for w in data:          # {"level", "rings": the outlines and holes of its parts} in CARLA x, y
            for ring in (w.get("rings") or []):        # each ring on its own (an island's ground is kept clear too)
                if len(ring) >= 3:
                    g = Polygon([(float(p[0]), -float(p[1])) for p in ring]).buffer(0)
                    if not g.is_empty:
                        out.append(g)
    except (OSError, ValueError, TypeError, KeyError, IndexError):
        pass
    return out


def pavements_for(mdir, xodr_text, mc=None, log=print, server_major=1):
    """run.load_world's step for a map generated from OSM: the OpenDRIVE text with sidewalk lanes where the map's
    data say a pavement runs (plan), and the slabs registered for lift_for. Nothing for a map with netconvert's
    guessed sidewalks (map.sidewalks; elsewhere a kerb that has a sidewalk lane keeps it), a map without map.osm /
    geo.net.xml, or map.scenery.pavements off; "auto" (the default) lays them on CARLA 1.0 only (server_major:
    compat.server_major), as walkers fall through CARLA 0.9.16's generated sidewalk meshes (README, known limits);
    true lays them on any server. Returns (text, lanes added)."""
    mdir = Path(mdir)
    mc = mc or {}
    _SLABS.pop(str(mdir), None)
    _PROV.pop(str(mdir), None)
    want = (mc.get("scenery") or {}).get("pavements", "auto")
    if want in (False, "off", "false", None) or (want == "auto" and server_major < 1):
        return xodr_text, 0
    if mc.get("sidewalks") or not (mdir / "map.osm").exists() or not (mdir / "geo.net.xml").exists():
        return xodr_text, 0
    try:
        from .signalplan import _xy_of
        xy = _xy_of(mdir / "geo.net.xml")
    except Exception:  # noqa: BLE001 - no pyproj: sumolib's projection
        from .signalplan import _xy_of_sumolib
        xy = _xy_of_sumolib(mdir / "geo.net.xml")
    roads_osm, feet = osm_evidence(mdir, xy)
    vp = bgt_voetpad(mdir, xy)
    stats, cuts = {}, {}
    from . import roadmarks
    crossings = roadmarks.osm_crossing_nodes(mdir, xy, roadmarks._iso3_of(mdir, mc))
    lanes_plan, rings = plan(xodr_text, roads_osm, feet, vp, walls=_blockers(mdir), stats=stats, crossings=crossings,
                             not_walked=bgt_not_walked(mdir, xy), walkable=bgt_walkable(mdir, xy),
                             cycle_paths=bgt_fietspad(mdir, xy), cuts=cuts)
    text, n = apply(xodr_text, lanes_plan)
    if n:
        from shapely.geometry import Polygon
        slabs = []
        for ring, z in rings:
            g = Polygon([(x, -y) for x, y in ring]).buffer(0)       # CARLA x, y
            if not g.is_empty:
                slabs.append((g, z + KERB_HEIGHT_M))
        _SLABS[str(mdir)] = slabs
        area = sum(g.area for g, _ in slabs)
        k = area / max(1e-6, sum(stats.values()))   # the plan's samples before smoothing, scaled to what was laid
        _PROV[str(mdir)] = {"tag": "inferred", "lanes": n, "m2": round(area),
                            "m2_by_source": {s: round(v * k) for s, v in sorted(stats.items())}}
        log(f"[run] OpenDRIVE for CARLA: {n} sidewalk lanes ({area:.0f} m2 of pavement from OSM sidewalk tags, "
            f"footways{', the BGT voetpad' if vp else ''} and {len(crossings)} crossings' ends; "
            f"{cuts.get('m2', 0.0):.0f} m2 cut where a cycle path runs; pavements.py)")
    return text, n


LIFT_SKIP = {"building", "ground", "water", "roof", "facade", "marking", "puddle"}


LIFT_REACH_M = 2.0  # what stands this far under a pavement's top or less stands on it: there is no headroom to stand below


def lift_for(mdir):
    """f(items) for Scenery: scenery.json items (CARLA x, y, z) standing on the ground where pavements_for laid a
    pavement are moved up onto it (not buildings, ground tiles, water, roofs, facades, road paint). LIFT_REACH_M was
    0.6 m until 2026-12-24: where the ground lies deeper under the road, 414 bikes, trees, lamps and other things of
    eindhoven_centre stayed in the pavement. None without pavements. Returns the number of items moved."""
    slabs = _SLABS.get(str(Path(mdir)))
    if not slabs:
        return None
    from shapely.geometry import Point
    from shapely.strtree import STRtree
    geoms = [g for g, _ in slabs]
    tree = STRtree(geoms)

    def lift(items):
        n = 0
        for it in items:
            if len(it) > 6 and it[6] in LIFT_SKIP:
                continue
            p = Point(it[1], it[2])
            for k in tree.query(p):
                g, top = slabs[int(k)]
                if top - LIFT_REACH_M < it[3] < top - 0.02 and g.contains(p):
                    it[3] = round(top, 2)
                    n += 1
                    break
        return n
    return lift


def provenance_of(mdir):
    """The pavements laid on the map's last generated world for the trial's provenance.json: {"tag": "inferred",
    "lanes", "m2", "m2_by_source": {SOURCES: m2}}, or None."""
    return _PROV.get(str(Path(mdir)))
