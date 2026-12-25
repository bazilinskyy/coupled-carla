"""How complete and how well placed a built map's road markings are (tools/marking_audit.py; roadmarks.plan).

A signal-controlled junction is one a traffic light controls a connection into (SUMO's net, built from the
OpenDRIVE); its approach lanes are the lanes connecting into it. Counted: how many approach lanes get a stop line, how
many lanes of multi-lane approaches (and dedicated turn lanes) get an arrow, the OSM crossings by paint, and the
markings that lie where they do not belong: inside a junction, on a cycle lane or footway nothing controls, or a stop
line on a crosswalk. Each gap class lists its worst examples (OpenDRIVE road, lane id, x, y) for a person to look at.
"""
import math
from collections import Counter
from pathlib import Path

from . import odroutline
from . import roadmarks as R
from . import stoplines

EXAMPLES = 3                # examples per gap class
INSIDE_M = 0.5              # this far past a connecting road's ends is inside the junction (lane ends lie on them)
CELL_M = 25.0               # the OpenDRIVE's reference lines, sampled every metre, hashed in cells this wide
STUB_M = stoplines.CAR_M    # a shorter lane fed only by signalled lanes is inside the junction, not an approach
GAPS = ("no_stop_line", "no_arrow", "in_junction", "on_bike_or_foot", "stop_on_crosswalk")


class Carriageways:
    """Where a map's OpenDRIVE (in its x, y) has lanes, on ordinary roads and on junctions' connecting roads."""

    def __init__(self, xodr):
        roads, _ = odroutline.parse(Path(xodr).read_text(encoding="utf-8"))
        self.cells = {}
        for road in roads:
            connecting = road.junction not in ("-1", None, "")
            for s, x, y, h in R._road_samples(road):
                self.cells.setdefault((int(x // CELL_M), int(y // CELL_M)), []).append((road, connecting, s, x, y, h))

    def interior(self, x, y):
        """Whether a point lies in a junction: on a connecting road (INSIDE_M or more past its ends) and on no
        ordinary road (a lane's end, where a stop line belongs, is on both)."""
        nearest = {}                                    # road id: the sample nearest the point
        i, j = int(x // CELL_M), int(y // CELL_M)
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                for road, connecting, s, sx, sy, h in self.cells.get((i + di, j + dj), ()):
                    d = math.hypot(x - sx, y - sy)
                    if d < nearest.get(road.id, (CELL_M,))[0]:
                        nearest[road.id] = (d, road, connecting, s, sx, sy, h)
        inside = False
        for _, road, connecting, s, sx, sy, h in nearest.values():
            along = s + (x - sx) * math.cos(h) + (y - sy) * math.sin(h)
            t = (y - sy) * math.cos(h) - (x - sx) * math.sin(h)
            margin = INSIDE_M if connecting else -INSIDE_M
            span = R._carriageway_t(road, min(max(along, 0.0), road.length))
            if not (margin <= along <= road.length - margin and span and span[0] <= t <= span[1]):
                continue
            if not connecting:
                return False
            inside = True
        return inside


def depth_inside(x, y, poly):
    """How far (m) a point lies inside a polygon; 0 outside it."""
    inside, d = False, math.inf
    for (x0, y0), (x1, y1) in zip(poly, poly[1:] + poly[:1]):
        if (y0 > y) != (y1 > y) and x < x0 + (y - y0) / (y1 - y0) * (x1 - x0):
            inside = not inside
        dx, dy = x1 - x0, y1 - y0
        L2 = dx * dx + dy * dy
        t = max(0.0, min(1.0, ((x - x0) * dx + (y - y0) * dy) / L2)) if L2 > 1e-12 else 0.0
        d = min(d, math.hypot(x - x0 - t * dx, y - y0 - t * dy))
    return d if inside else 0.0


def road_lane(lane_id):
    """(OpenDRIVE road id, SUMO lane index) of a SUMO lane id netconvert wrote ("-12.0.00_1": road 12, lane 1)."""
    edge, _, index = lane_id.rpartition("_")
    return edge.lstrip("-").split(".")[0], int(index)


def _example(lane_id, x, y):
    road, lane = road_lane(lane_id)
    return {"road": road, "lane": lane, "sumo_lane": lane_id, "x": round(x, 2), "y": round(y, 2)}


def signal_approaches(net_lanes, lanes, conns):
    """The lanes (ids) that lead into a signal-controlled junction; a cycle or foot lane only where a light controls
    it (no line belongs on one that no light does)."""
    signalled = {a for a, cs in conns.items() if any(c[3] for c in cs)}
    junctions = {net_lanes[a]["to"] for a in signalled if a in net_lanes}
    out = []
    for lid, ln in net_lanes.items():
        if ln.get("internal") or ln["to"] not in junctions or lid not in conns or lid not in lanes:
            continue
        if lid not in signalled and not any(R.allows(lanes[lid], c) for c in R.VEHICLES):
            continue
        if ln["length"] < STUB_M and ln["preds"] and all(p in signalled for p in ln["preds"]):
            continue
        out.append(lid)
    return out


def audit(map_dir, iso3=None, net_file=None, lefthand=None, osm_ways=None, offsets=None, log=print):
    """The counts and examples of a built map (module doc). lefthand None: as the net says."""
    mdir = Path(map_dir)
    net_file = Path(net_file or mdir / "map.net.xml")
    if lefthand is None:
        lefthand = stoplines.net_lefthand(net_file)
    plan = R.plan(mdir, iso3, net_file, lefthand, osm_ways, offsets=offsets, log=log)
    lanes, conns, edges = R.read_net(net_file)
    nl, _, _ = stoplines.net_lanes(net_file)
    shift = stoplines.net_shift(mdir, net_file)
    polys = stoplines.crossings(mdir, cache=False, log=log)

    def end(lid):
        x, y = lanes[lid]["shape"][-1]
        return x - shift[0], y - shift[1]

    gaps = {k: [] for k in GAPS}          # (rank, example): the highest rank is the worst
    approaches = [a for a in signal_approaches(nl, lanes, conns) if R.is_road_lane(lanes[a])]
    lined = {s["lane"] for s in plan["stop_lines"]}
    for a in approaches:
        if a not in lined:
            gaps["no_stop_line"].append((lanes[a]["length"], _example(a, *end(a))))

    arrowed = {a["lane"] for a in plan["arrows"]}
    due = []
    for a in approaches:
        ln = lanes[a]
        car = [k for k in edges.get(ln["edge"], ()) if R.is_car_lane(lanes[k])]
        if R.is_car_lane(ln) and len(car) >= R.MIN_ARROW_LANES:
            due.append(a)
            if a not in arrowed:
                gaps["no_arrow"].append((ln["length"], _example(a, *end(a))))

    ways = Carriageways(mdir / "map.xodr") if (mdir / "map.xodr").exists() else None
    signalled = {a for a, cs in conns.items() if any(c[3] for c in cs)}
    for kind, items in (("stop", plan["stop_lines"]), ("arrow", plan["arrows"])):
        for m in items:
            x, y, lid = m["x"], m["y"], m["lane"]
            if ways and ways.interior(x, y):
                gaps["in_junction"].append((lanes[lid]["width"], dict(_example(lid, x, y), marking=kind)))
            ln = lanes[lid]
            if not any(R.allows(ln, c) for c in R.VEHICLES) and (kind == "arrow" or lid not in signalled):
                gaps["on_bike_or_foot"].append((ln["width"], dict(_example(lid, x, y), marking=kind)))
            if kind == "stop" and any(depth_inside(x, y, p) > 0.1 for p in polys):
                gaps["stop_on_crosswalk"].append((max(depth_inside(x, y, p) for p in polys), _example(lid, x, y)))

    crossings = Counter()
    if (mdir / "map.osm").exists() and (mdir / "geo.net.xml").exists():
        from .signalplan import _xy_of
        for c in R.osm_crossing_nodes(mdir, _xy_of(mdir / "geo.net.xml"), iso3):
            crossings[c["paint"] or "unpainted"] += 1
    return {
        "map": mdir.name, "lefthand": lefthand, "iso3": iso3,
        "signal_approach_lanes": len(approaches),
        "with_stop_line": sum(a in lined for a in approaches),
        "stop_lines": len(plan["stop_lines"]),
        "arrow_lanes": len(due), "with_arrow": sum(a in arrowed for a in due), "arrows": len(plan["arrows"]),
        "crosswalk_polygons": len(polys), "crossings": dict(crossings),
        "gaps": {k: len(v) for k, v in gaps.items()},
        "examples": {k: [e for _, e in sorted(v, key=lambda g: -g[0])[:EXAMPLES]] for k, v in gaps.items() if v},
    }


COLUMNS = (("map", "map"), ("signal_approach_lanes", "signal lanes"), ("with_stop_line", "stop line"),
           ("arrow_lanes", "arrow lanes"), ("with_arrow", "arrow"), ("no_stop_line", "no stop"),
           ("in_junction", "in junction"), ("on_bike_or_foot", "on bike/foot"), ("stop_on_crosswalk", "stop on zebra"),
           ("crosswalk_polygons", "crosswalks"))


def table(results):
    """The audits as a text table."""
    rows = [[h for _, h in COLUMNS]]
    for r in results:
        rows.append([str(r[k] if k in r else r["gaps"][k]) for k, _ in COLUMNS])
    widths = [max(len(row[i]) for row in rows) for i in range(len(COLUMNS))]
    return "\n".join("  ".join(c.ljust(w) if i == 0 else c.rjust(w) for i, (c, w) in enumerate(zip(row, widths)))
                     for row in rows)
