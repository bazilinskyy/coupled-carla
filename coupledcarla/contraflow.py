"""Cyclists both ways on one-way streets that let them (contraflow cycling; roadfix77, 2026-12-13).

OpenStreetMap tags a one-way street that cyclists may ride both ways oneway=yes + oneway:bicycle=no (in the
Netherlands "uitgezonderd (brom)fietsers" under the C2/C3 sign; very common in old centres: Delft's canal streets,
Eindhoven's centre), older data cycleway=opposite / opposite_lane, and a painted contraflow lane cycleway:<side>=lane
+ cycleway:<side>:oneway=-1. A map's OpenDRIVE has only the cars' direction, so SUMO's net (mapbuild.sumo_net) had
no way back for bikes: no cyclist ever came towards the camera on such a street (delft77: Oude Delft).

This module gives map.net.xml that way back, for any map:

- the ways: one-way car roads tagged as above, from the map folder's map.osm (generated maps) or from Overpass
  (twins; cached as real/osm_contraflow.json); a way whose contraflow cyclists ride a separate track or path
  (cycleway[:left|:both]=track|separate) is left out: cycletracks.py adds the track, the path is a way of its own;
- the match: each one-way car edge (no car edge back between its two junctions; a parking-lane edge does not count)
  is sampled along its middle car lane as in sidepaths.py; an edge that runs along such ways, in their direction,
  for at least SHARE of its samples gets a reverse edge for bicycles only ("cf_<edge>"), from its end junction to
  its start junction, on the carriageway's left edge (the bikes' right): its centre BIKE_OFFSET_M in from the edge
  of the leftmost car lane, its heights from that lane. It joins the existing junctions, so netconvert guesses its
  connections and bikes and cars see each other at both ends as at any junction. An edge that already has a way
  back for bikes (a bike-only edge or lane, e.g. netconvert's own from OSM, or a cycle track) is left alone.
- along the street, where the bikes ride on the cars' carriageway, the two edges are tied by contraflow.json
  (car edge, bike edge, carriageway width) and Passing (a runner hook): a car meeting an oncoming bike on its
  street keeps right and slows to the passing speed the room allows, or waits where the two do not fit. SUMO's own
  bidirectional edges (bidi, sublane model) do this too, but stop both for good where they do not fit side by side
  (tested on SUMO 1.28: a 3.0 and a 3.5 m street with a car and a bike, 1.66 m wide in SUMO with its side space,
  stood nose to nose to the end), and most of these streets are 3-3.5 m.

Netconvert patches the net (plain edges added to the loaded net, offset kept). Pure parts (tags, match, plan from
given lines) need no SUMO.
"""
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

VERSION = 1
SHARE = 0.6              # of a car edge's samples along contraflow ways (in their direction)
MATCH_M = 6.0            # a sample is on a way when its centre line is this near
MATCH_DEG = 30.0         # ... and runs this close to the cars' direction
BIKE_OFFSET_M = 0.75     # the contraflow bike's centre from the carriageway's left edge (cyclists keep ~0.4 m off the
#                          kerb and parked cars: CROW Ontwerpwijzer fietsverkeer 2016, 'schrikafstand')
BIKE_LANE_W = 1.7        # m: the new edge's lane (SUMO's bike is 1.66 m wide with its side space, drivers.BIKE_SIDE_M)
SPEED = 6.0              # m/s on the new edges (bikes ride their own pace below it, drivermix.py)
MIN_EDGE_M = 5.0         # shorter car edges get no reverse edge of their own (a junction stub)
CAR_ROADS = "primary|secondary|tertiary|unclassified|residential|living_street|service|road"
ONEWAY = "^(yes|1|true|-1)$"
QUERY = ('[out:json][timeout:{t}];('
         'way["highway"~"^(' + CAR_ROADS + ')(_link)?$"]["oneway"~"' + ONEWAY + '"]["oneway:bicycle"="no"]{b};'
         'way["highway"~"^(' + CAR_ROADS + ')(_link)?$"]["oneway"~"' + ONEWAY + '"]["cycleway"~"^opposite"]{b};'
         'way["highway"~"^(' + CAR_ROADS + ')(_link)?$"]["oneway"~"' + ONEWAY + '"]["cycleway:left:oneway"="-1"]{b};'
         'way["highway"~"^(' + CAR_ROADS + ')(_link)?$"]["oneway"~"' + ONEWAY + '"]["cycleway:right:oneway"="-1"]{b};'
         ');out geom;')

# passing an oncoming bike on the shared carriageway (Passing): the free width between the two bodies when the car
# keeps right decides the car's speed; Dutch guidance for passing a cyclist is 0.85-1.0 m at 30 km/h (CROW 2016)
CAR_BODY_M = 1.9         # a car's body (SUMO's passenger types are 1.8-2.0 m)
BIKE_BODY_M = 0.66       # a cyclist's (drivers.BIKE: body width without the side space)
KERB_M = 0.25            # each keeps this far off its edge of the carriageway
PASS_FREE_M = 1.0        # free width at which a car passes at its own speed
PASS_SLOW_M = 0.3        # ... below PASS_FREE_M it slows to PASS_SPEED; below this it waits for the bike to pass
PASS_SPEED = 4.2         # m/s (15 km/h)
LOOK_S = 4.0             # a car reacts to an oncoming bike this many seconds ahead of meeting it ...
LOOK_MIN_M = 20.0        # ... and at least this far
WAIT_M = 6.0             # a waiting car stops this far before the oncoming bike (front to front)


def _yes(v):
    return str(v).strip().lower() in ("yes", "1", "true", "-1")


def _car_road(hw):
    return (hw or "").replace("_link", "") in CAR_ROADS.split("|")


def kind(tags):
    """'lane' (a painted contraflow lane), 'shared' (cyclists ride against the cars on the carriageway) or None (no
    contraflow cycling on the carriageway: two-way, not a car road, or the contraflow rides a separate track/path)."""
    if not _car_road(tags.get("highway")) or not _yes(tags.get("oneway")):
        return None
    sides = [tags.get(k, "") for k in ("cycleway", "cycleway:left", "cycleway:both", "cycleway:right")]
    if any(s in ("track", "opposite_track", "separate") for s in sides):
        return None            # cycletracks.py adds the track; a separate path is a way of its own
    if tags.get("cycleway") == "opposite_lane" or any(
            tags.get(f"cycleway:{s}") == "lane" and tags.get(f"cycleway:{s}:oneway") == "-1" for s in ("left", "right")):
        return "lane"
    if tags.get("oneway:bicycle") == "no" or tags.get("cycleway") == "opposite" or any(
            tags.get(f"cycleway:{s}:oneway") in ("-1", "no") for s in ("left", "right")):
        return "shared"
    return None


def car_line(geom, tags):
    """The way's points in the cars' direction (oneway=-1 runs against the way)."""
    return list(geom)[::-1] if str(tags.get("oneway")).strip() == "-1" else list(geom)


def ways_from_osm(osm_path):
    """[{"id", "tags", "geom": [(lat, lon)]}] of the contraflow ways (kind() not None) in an OSM XML file."""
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
    """The contraflow ways of a map folder: its map.osm when there is one, else Overpass (real/osm_contraflow.json)."""
    from .sidepaths import _overpass
    osm = Path(map_dir) / "map.osm"
    if osm.exists() and osm.stat().st_size > 0:
        return ways_from_osm(osm)
    if bbox is None:
        bbox = json.loads((Path(map_dir) / "meta.json").read_text())["bbox"]
    ways = _overpass(Path(map_dir) / "real" / "osm_contraflow.json", QUERY, bbox)
    return [w for w in ways if kind(w.get("tags") or {})]


# --- the net --------------------------------------------------------------------------------------------------------

def _allows(lane, vclass):
    allow, disallow = (lane.get("allow") or "").split(), (lane.get("disallow") or "").split()
    if allow:
        return vclass in allow or "all" in allow
    return vclass not in disallow and "all" not in disallow


def _pts(shape):
    return [tuple(float(v) for v in p.split(",")) for p in (shape or "").split()]


def read_edges(net_path):
    """{edge: {"from", "to", "type", "lanes": [lane attribs, index order]}} of the net's non-internal edges."""
    out = {}
    for _, el in ET.iterparse(str(net_path)):
        if el.tag == "edge":
            if el.get("function") != "internal":
                lanes = sorted((dict(ln.attrib) for ln in el.findall("lane")), key=lambda ln: int(ln["index"]))
                out[el.get("id")] = {"from": el.get("from"), "to": el.get("to"), "type": el.get("type") or "",
                                     "lanes": lanes}
            el.clear()
    return out


def car_lanes(e):
    return [ln for ln in e["lanes"] if _allows(ln, "passenger")]


def one_way_car_edges(edges):
    """Car edges with no car edge back between the same two junctions (a parking lane's edge is no way back)."""
    back = {}
    for eid, e in edges.items():
        if car_lanes(e) and e["type"] != "parking":
            back.setdefault((e["from"], e["to"]), []).append(eid)
    return {eid: e for eid, e in edges.items()
            if car_lanes(e) and e["type"] != "parking" and (e["to"], e["from"]) not in back}


def bike_way_back(edges, e):
    """The edge on which bikes can already ride from e's end junction to its start (not a parking lane's edge, which
    cars could use too before layout77 closed them), or None. A generated map's net has one where netconvert read
    oneway:bicycle=no from OSM (a biking road of its own beside the street)."""
    for oid, o in sorted(edges.items()):
        if o["from"] == e["to"] and o["to"] == e["from"] and o["type"] != "parking":
            if any(_allows(ln, "bicycle") for ln in o["lanes"]):
                return oid
    return None


def offset_line(pts, d):
    """The polyline (x, y[, z]) moved d metres to its left (negative: right), heights kept."""
    out, n = [], len(pts)
    for i in range(n):
        a, b = pts[max(0, i - 1)], pts[min(n - 1, i + 1)]
        dx, dy = b[0] - a[0], b[1] - a[1]
        L = math.hypot(dx, dy) or 1.0
        q = (pts[i][0] - d * dy / L, pts[i][1] + d * dx / L)
        out.append(q + tuple(pts[i][2:3]))
    return out


def _length(pts):
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))


def bike_shape(e, offset=BIKE_OFFSET_M):
    """The contraflow bike's line on car edge e (reversed: in the bikes' direction): the leftmost car lane's line
    moved to `offset` from its left edge (never past the lane's middle)."""
    cars = car_lanes(e)
    left = cars[-1]                       # SUMO numbers lanes from the right
    w = float(left.get("width") or 3.2)
    return offset_line(_pts(left["shape"]), max(0.0, w / 2.0 - min(offset, w / 2.0)))[::-1]


def carriageway_width(e):
    return round(sum(float(ln.get("width") or 3.2) for ln in car_lanes(e)), 2)


def plan_from_lines(edges, lines, share=SHARE):
    """[{"car", "bike", "from", "to", "shape", "width", "kind", "way", "existing"}] for the one-way car edges that run
    along the lines ([(pts in the cars' direction, kind, way id)]) in their direction for at least `share` of their
    samples: a new bike edge, or (existing: True, no shape) the bike edge back the net already has, with the width
    of the car lanes and its lane together (both on the street)."""
    from .sidepaths import _SegGrid, _seg_dist, samples
    grid = _SegGrid([pts for pts, _, _ in lines])
    out = []
    for eid, e in sorted(one_way_car_edges(edges).items()):
        cars = car_lanes(e)
        mid = _pts(cars[len(cars) // 2]["shape"])
        if len(mid) < 2 or _length(mid) < MIN_EDGE_M:
            continue
        pts = samples([p[:2] for p in mid])
        hits = {}
        for x, y, h in pts:
            for li, x0, y0, x1, y1 in grid.near(x, y):
                if _seg_dist(x, y, x0, y0, x1, y1) > MATCH_M:
                    continue
                sh = math.degrees(math.atan2(y1 - y0, x1 - x0))
                if abs((h - sh + 180.0) % 360.0 - 180.0) <= MATCH_DEG:     # the cars' direction, not either way
                    hits[li] = hits.get(li, 0) + 1
                    break
        if not pts or sum(hits.values()) < share * len(pts):
            continue
        li = max(hits, key=hits.get)
        back = bike_way_back(edges, e)
        if back is not None:
            w = carriageway_width(e) + sum(float(ln.get("width") or 1.0) for ln in edges[back]["lanes"]
                                           if _allows(ln, "bicycle"))
            out.append({"car": eid, "bike": back, "from": e["to"], "to": e["from"], "shape": None,
                        "width": round(w, 2), "kind": lines[li][1], "way": lines[li][2], "existing": True})
            continue
        out.append({"car": eid, "bike": f"cf_{eid}", "from": e["to"], "to": e["from"],
                    "shape": bike_shape(e), "width": carriageway_width(e), "kind": lines[li][1],
                    "way": lines[li][2], "existing": False})
    return out


def plan(net_path, ways):
    """The new edges for map.net.xml from OSM ways (ways_for()); needs sumolib for the projection."""
    import sumolib
    net = sumolib.net.readNet(str(net_path), withInternal=False, withPedestrianConnections=False)
    lines = [([net.convertLonLat2XY(lon, lat) for lat, lon in car_line(w["geom"], w["tags"])], kind(w["tags"]),
              str(w["id"])) for w in ways]
    return plan_from_lines(read_edges(net_path), lines)


def edge_xml(rows):
    lines = ["<edges>"]
    for r in rows:
        shape = " ".join(",".join(f"{v:.2f}" for v in p) for p in r["shape"])
        lines.append(f'  <edge id="{r["bike"]}" from="{r["from"]}" to="{r["to"]}" numLanes="1" speed="{SPEED}" '
                     f'width="{BIKE_LANE_W}" allow="bicycle" priority="1" spreadType="center" type="contraflow" '
                     f'shape="{shape}"/>')
    lines.append("</edges>")
    return "\n".join(lines) + "\n"


def apply(out, netconvert, extra_args=(), log=print, ways=None, bbox=None):
    """Adds the contraflow bike edges to out/map.net.xml (in place) and writes out/contraflow.json for Passing.
    Returns the summary (written to the net stamp)."""
    out = Path(out)
    net_path = out / "map.net.xml"
    if ways is None:
        ways = ways_for(out, bbox)
    summary = {"version": VERSION, "osm_ways": len(ways), "edges_added": 0}
    pairs = plan(net_path, ways) if ways else []
    rows = [r for r in pairs if not r["existing"]]
    have = [r for r in pairs if r["existing"]]
    summary["existing"] = len(have)
    (out / "contraflow.json").unlink(missing_ok=True)
    if have:
        _write_pairs(out, pairs)
    if not rows:
        log("contraflow cycling: " + (
            f"{len(ways)} OSM one-way streets let cyclists ride both ways; the net has a bike edge back on "
            f"{len({r['way'] for r in have})} of them already ({len(have)} edges), no other one-way car edge matches"
            if ways else "no OSM one-way street here lets cyclists ride against it"))
        return summary
    from .sidepaths import bike_graph, largest_scc
    n0, g0 = bike_graph(net_path)
    before = largest_scc(n0, g0)
    (out / "contraflow.edg.xml").write_text(edge_xml(rows))
    tmp = out / "map.net.contraflow.xml"
    netconvert("--sumo-net-file", str(net_path), "--edge-files", str(out / "contraflow.edg.xml"),
               "--offset.disable-normalization", "true", *extra_args, "-o", str(tmp))
    n1, g1 = bike_graph(tmp)
    after = largest_scc(n1, g1)
    if before - after:
        tmp.unlink(missing_ok=True)
        log(f"contraflow cycling: the patched net cuts {len(before - after)} bike edges off: not done")
        summary["kept"] = False
        _write_pairs(out, have)
        return summary
    tmp.replace(net_path)
    km = sum(_length(r["shape"]) for r in rows) / 1000.0
    matched = {r["way"] for r in rows}
    summary.update(kept=True, edges_added=len(rows), ways_matched=len(matched), km=round(km, 2),
                   lanes=sum(r["kind"] == "lane" for r in rows),
                   narrow=sum(r["width"] < CAR_BODY_M + BIKE_BODY_M + 2 * KERB_M + PASS_FREE_M for r in rows))
    _write_pairs(out, pairs)
    log(f"contraflow cycling: {len(rows)} bike edges ({summary['km']} km) against the cars on {len(matched)} of "
        f"{len(ways)} OSM one-way streets that let cyclists ride both ways ({summary['narrow']} too narrow to pass an oncoming bike at speed: cars slow or wait, Passing)"
        + (f"; {len(have)} edges had a bike edge back already" if have else ""))
    return summary


def _write_pairs(out, pairs):
    (Path(out) / "contraflow.json").write_text(json.dumps({"version": VERSION, "pairs": [
        {k: r[k] for k in ("car", "bike", "width", "kind", "way", "existing")} for r in pairs]}, indent=1))


# --- passing an oncoming cyclist on the street (runner hook) --------------------------------------------------------

def pass_speed(width, car_w=CAR_BODY_M, bike_w=BIKE_BODY_M):
    """(free width between the bodies when both keep to their side, speed limit for the car or None, wait?) on a
    carriageway `width` m wide."""
    free = width - car_w - bike_w - 2 * KERB_M
    if free >= PASS_FREE_M:
        return free, None, False
    if free >= PASS_SLOW_M:
        return free, PASS_SPEED, False
    return free, 0.0, True


def meeting(car_pos, bike_pos, car_edge_len, bike_edge_len):
    """Metres from a car's front to an oncoming bike's front along the car's edge (car_pos, bike_pos: SUMO lane
    positions of their fronts on the car edge and on its reverse bike edge; the bike's position scaled to the car
    edge's length); negative once the bike is past the car's front, past the car altogether below minus its length."""
    return (1.0 - bike_pos / max(bike_edge_len, 0.1)) * car_edge_len - car_pos


class Passing:
    """Runner hook: step() every few ticks with TraCI. A car on a contraflow street with an oncoming bike on the
    street's bike edge within LOOK_S (at least LOOK_MIN_M) keeps right in its lane and keeps to pass_speed() of the
    street's width (waits WAIT_M before the bike where they do not fit), until the bike is past it; then it is let
    go. events [(name, detail)] for the log."""

    def __init__(self, pairs, keep=None, log=print):
        self.pairs = [p for p in pairs if pass_speed(p["width"])[1] is not None]
        self.held = {}               # car -> (bike, how)
        self.keep = keep if keep is not None else set()
        self.events, self.log = [], log

    @classmethod
    def from_dir(cls, map_dir, keep=None, log=print):
        path = Path(map_dir) / "contraflow.json"
        if not path.exists():
            return None
        pairs = json.loads(path.read_text()).get("pairs") or []
        hook = cls(pairs, keep, log)
        if not hook.pairs:
            return None
        log(f"contraflow passing: {len(hook.pairs)} of {len(pairs)} contraflow streets too narrow to pass an oncoming "
            f"bike at speed (cars keep right and slow or wait)")
        return hook

    def step(self):
        import traci
        seen = set()
        for p in self.pairs:
            try:
                cars = traci.edge.getLastStepVehicleIDs(p["car"])
                bikes = traci.edge.getLastStepVehicleIDs(p["bike"])
            except traci.TraCIException:
                continue
            if not cars or not bikes:
                continue
            _, limit, wait = pass_speed(p["width"])
            Lb = traci.lane.getLength(traci.vehicle.getLaneID(bikes[0]))
            Lc = traci.lane.getLength(traci.vehicle.getLaneID(cars[0]))
            bpos = [(b, traci.vehicle.getLanePosition(b)) for b in bikes]
            for c in cars:
                if c.startswith("carla"):      # a participant CARLA drives (the bridge moves it): not ours to slow
                    continue
                try:
                    cpos, clen, v = (traci.vehicle.getLanePosition(c), traci.vehicle.getLength(c),
                                     traci.vehicle.getSpeed(c))
                    near = [(meeting(cpos, q, Lc, Lb), b) for b, q in bpos]
                    near = [(d, b) for d, b in near if -clen - 1.0 < d < max(LOOK_MIN_M, v * LOOK_S + WAIT_M)]
                    if not near:
                        continue
                    d, b = min(near)
                    seen.add(c)
                    if c not in self.held:
                        traci.vehicle.setLateralAlignment(c, "right")
                        self.keep.add(c)
                        self.events.append(("contraflow_pass", f"{c} meets bike {b} on {p['car']} "
                                            f"({p['width']:.1f} m wide): {'waits' if wait else 'slows'}"))
                    self.held[c] = (b, "wait" if wait else "slow")
                    if wait and d > 0:      # brake to stand WAIT_M before the bike (2 m/s^2 at most)
                        traci.vehicle.setSpeed(c, min(PASS_SPEED, math.sqrt(2.0 * 2.0 * max(0.0, d - WAIT_M))))
                    elif wait:              # the bike is beside it: stand until it is past
                        traci.vehicle.setSpeed(c, 0.0)
                    else:
                        traci.vehicle.setSpeed(c, limit)
                except traci.TraCIException:
                    self.held.pop(c, None)
                    self.keep.discard(c)
        for c in [c for c in self.held if c not in seen]:
            self._release(c)

    def _release(self, c):
        import traci
        self.held.pop(c, None)
        self.keep.discard(c)
        try:
            traci.vehicle.setSpeed(c, -1)
            traci.vehicle.setLateralAlignment(c, "center")
        except traci.TraCIException:
            pass
