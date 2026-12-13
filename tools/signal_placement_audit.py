"""Audit where the signal heads, their poles and the road signs of built maps stand (offline: no server, no SUMO).

    python tools/signal_placement_audit.py maps/shibuya_twin maps/eindhoven_twin ... [--out DIR] [--plots N]

Needs the carla client package (carla.Map built from map.xodr offline) and sumolib. Per map it places the heads as a
trial does (signals.plan_heads, signals.plan_ped_heads: the same code, on the map's own net and stop lines) and reads
the road signs of scenery.json (NDW register signs, OSM signs: their posts) and the level's own signal records
(the OpenDRIVE's traffic-light and pedestrian-light signals, which a baked twin carries as rigs), then counts by
signalaudit's rules (README "Traffic lights" and "Road signs and number plates of the place"):

    ped heads      not_at_crossing, facing_off, in_walk, on_lane, on_cycle, in_building, faces_wall
    vehicle heads  not_at_stop, facing_off, in_walk, on_lane, on_cycle, in_building, faces_wall
    signs (posts)  facing_off, wrong_side, in_walk, on_cycle, in_building, faces_wall, stacked

on_cycle: on a cycle path the OpenDRIVE lacks (cyclepaths.py: the Dutch BGT fietspad, the net's bike-only lanes); a
sign's in_walk is measured from the nearest traffic surface, cycle paths included.
    level lights   (xodr 1000001/1000002) in_walk, on_lane, and for pedestrian ones not_at_crossing, facing_off

Writes <out>/<map>.json (counts and every flagged item with its position) and <out>/audit.md (one table); with
--plots N a top-down sketch of the N worst flagged items per map (<out>/<map>_<kind>_<k>.png: lanes, crosswalks,
buildings, heads with their face arrows).
"""
import argparse
import json
import math
import sys
from pathlib import Path

import carla
import sumolib

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from coupledcarla import signalaudit as SA, signals, stoplines  # noqa: E402
from coupledcarla.geo import nearest_waypoint  # noqa: E402
from coupledcarla.placement import approach  # noqa: E402

LT = carla.LaneType
CARRIAGEWAY = signals.carriageway_types(carla)
TRAFFIC = LT.Driving | LT.Biking | LT.Bidirectional


class MapGeo:
    """Lane and building lookups on one built map."""

    def __init__(self, mdir):
        self.mdir = Path(mdir)
        self.cmap = carla.Map(self.mdir.name, (self.mdir / "map.xodr").read_text(encoding="utf-8"))
        self.buildings = []
        bj = self.mdir / "buildings.json"
        if bj.exists():
            try:
                from shapely.geometry import Polygon
                from shapely.strtree import STRtree
                polys = [Polygon(b["p"]) for b in json.loads(bj.read_text()) if len(b.get("p") or ()) >= 3]
                self.buildings = [p for p in polys if p.is_valid and p.area > 4.0]
                self._tree = STRtree(self.buildings)
            except Exception as err:  # noqa: BLE001
                print(f"  buildings not read: {err}")
                self.buildings = []

        self._cycle = None
        try:        # the cycle paths the OpenDRIVE lacks (BGT fietspad, the net's bike-only lanes): cyclepaths.py
            import sumolib as _sl
            from coupledcarla import cyclepaths
            if (self.mdir / "geo.net.xml").exists():
                self._cycle = cyclepaths.of_mapdir(self.mdir, _sl.net.readNet(str(self.mdir / "geo.net.xml")))
        except Exception as err:  # noqa: BLE001 - code before cyclepaths, or no data: lanes only
            print(f"  cycle paths not read: {type(err).__name__}: {err}")

    def on_cycle(self, x, y):
        """A cycle path the OpenDRIVE lacks is at (x, y) (CARLA; geo.net y = -y)."""
        return bool(self._cycle) and self._cycle.on_cycle(x, -y, margin=0.0)

    def edge_m(self, x, y, types=CARRIAGEWAY):
        """Metres from (x, y) to the nearest traffic surface (a lane of `types`, or a cycle path) on the way to the
        nearest such lane; negative: on one; None when no lane is near (as kerb_m)."""
        k = self.kerb_m(x, y, types)
        if k is None or k < 0:
            return k
        if self.on_cycle(x, y):
            return -0.1
        loc = carla.Location(x=x, y=y, z=self.z(x, y))
        wp = self.cmap.get_waypoint(loc, project_to_road=True, lane_type=types)
        lx, ly = wp.transform.location.x, wp.transform.location.y
        d = math.hypot(lx - x, ly - y) or 1.0
        t = 0.1
        while t < k:
            if self.on_cycle(x + (lx - x) * t / d, y + (ly - y) * t / d):
                return round(t, 2)
            t += 0.1
        return k

    def head_kerb(self, x, y):
        """A head's kerb measure: kerb_m when on a lane or with no lane near, else edge_m (past the traffic's edge,
        cycle paths included; a head on a cycle path keeps its kerb_m: on_cycle flags it)."""
        k = self.kerb_m(x, y)
        if k is None or k < 0 or not self._cycle:
            return k
        e = self.edge_m(x, y)
        return k if e is None or e < 0 else e

    def cycle_between(self, x, y, poly):
        """Metres of cycle path on the straight line from (x, y) to the nearest point of polygon poly."""
        if not self._cycle:
            return 0.0
        from shapely.geometry import Point, Polygon
        from shapely.ops import nearest_points
        q = nearest_points(Polygon(poly).buffer(0), Point(x, y))[0]
        d = math.hypot(q.x - x, q.y - y)
        n = int(d / 0.1)
        return sum(0.1 for k in range(n) if self.on_cycle(x + (q.x - x) * (k + 0.5) / max(n, 1),
                                                          y + (q.y - y) * (k + 0.5) / max(n, 1)))

    def z(self, x, y):
        wp = nearest_waypoint(self.cmap, x, y, lane_type=LT.Any, carla=carla)
        return wp.transform.location.z if wp is not None else 0.0

    def kerb_m(self, x, y, types=CARRIAGEWAY):
        """Metres past the nearest lane of `types` (negative: on one), None when no such lane is near."""
        loc = carla.Location(x=x, y=y, z=self.z(x, y))
        if self.cmap.get_waypoint(loc, project_to_road=False, lane_type=types) is not None:
            return -0.1
        wp = self.cmap.get_waypoint(loc, project_to_road=True, lane_type=types)
        if wp is None:
            return None
        t = wp.transform
        r = t.get_right_vector()
        lat = abs((x - t.location.x) * r.x + (y - t.location.y) * r.y)
        d = lat - wp.lane_width / 2.0
        return round(d, 2) if math.hypot(x - t.location.x, y - t.location.y) < 40.0 else None

    def lane_yaw(self, x, y, types=LT.Driving):
        wp = self.cmap.get_waypoint(carla.Location(x=x, y=y, z=self.z(x, y)), project_to_road=True, lane_type=types)
        if wp is None:
            return None
        if wp.is_junction:
            wp = approach(wp)
        return wp.transform.rotation.yaw

    def in_building(self, x, y):
        if not self.buildings:
            return False
        from shapely.geometry import Point
        p = Point(x, y)
        hits = self._tree.query(p)
        return any(self.buildings[int(i)].contains(p) if not hasattr(i, "contains") else i.contains(p) for i in hits)

    def wall_ahead(self, x, y, face_yaw, d=SA.WALL_M):
        r = math.radians(face_yaw)
        return self.in_building(x + d * math.cos(r), y + d * math.sin(r))

    def traffic_lanes(self, x, y, tyaw, reach=15.0):
        """(lane x, lane y, lane yaw) of the nearest carriageway lane within reach whose traffic travels within
        45 deg of tyaw, and whether a lane of the other direction lies between it and (x, y)."""
        best = None
        for d in (0.0, 2.0, 4.0, 6.0, 9.0, 12.0):
            for side in (90.0, -90.0):
                r = math.radians(tyaw + side)
                px, py = x + d * math.cos(r), y + d * math.sin(r)
                wp = self.cmap.get_waypoint(carla.Location(x=px, y=py, z=self.z(px, py)), project_to_road=True,
                                            lane_type=TRAFFIC)
                if wp is None:
                    continue
                t = wp.transform
                dist = math.hypot(t.location.x - x, t.location.y - y)
                if dist > reach or SA.angle(t.rotation.yaw, tyaw) > 45.0:
                    continue
                if best is None or dist < best[0]:
                    best = (dist, (t.location.x, t.location.y, t.rotation.yaw))
                if d == 0.0:
                    break
        if best is None:
            return None, False
        lx, ly, lyaw = best[1]
        between = False
        n = int(best[0] / 0.5)
        for k in range(1, n):
            px, py = x + (lx - x) * k / n, y + (ly - y) * k / n
            wp = self.cmap.get_waypoint(carla.Location(x=px, y=py, z=self.z(px, py)), project_to_road=False,
                                        lane_type=TRAFFIC)
            if wp is not None and SA.angle(wp.transform.rotation.yaw, tyaw) > 135.0:
                between = True
                break
        return best[1], between


def map_offset(mdir, net):
    geo = sumolib.net.readNet(str(Path(mdir) / "geo.net.xml"))
    mo, go = net.getLocationOffset(), geo.getLocationOffset()
    return (mo[0] - go[0], mo[1] - go[1])


def stop_point(net, offset, lane_id, stop_offsets):
    lane = net.getLane(lane_id)
    off = stop_offsets.get(lane_id, 0.0)
    chain, cur, total = [lane.getShape()], lane, lane.getLength()
    while total < off + 6.0 and len(chain) < 6:
        inc = cur.getIncoming()
        if not inc:
            break
        cur = inc[0]
        chain.append(cur.getShape())
        total += cur.getLength()
    x1, y1, ux, uy = stoplines.point_back(chain, off)
    return x1 - offset[0], -(y1 - offset[1]), math.degrees(math.atan2(-uy, ux))


def audit_map(mdir, lefthand=None):
    mdir = Path(mdir)
    meta = json.loads((mdir / "meta.json").read_text()) if (mdir / "meta.json").exists() else {}
    lefthand = bool(meta.get("lefthand")) if lefthand is None else lefthand
    g = MapGeo(mdir)
    net = sumolib.net.readNet(str(mdir / "map.net.xml"))
    offset = map_offset(mdir, net)
    _lanes, aps, polys0 = stoplines.plan(mdir, cache=False, log=lambda *a: None)
    stop_offsets = stoplines.offsets(aps) if aps else {}
    controlled, programmes = signals.sumo_controlled(net)
    oc = g.on_cycle if g._cycle else None
    try:        # what a trial places (run.py passes the map's cycle paths)
        plan = signals.plan_heads(g.cmap, net, offset, controlled, programmes, stop_offsets, lefthand, on_cycle=oc)
    except TypeError:       # code before cycle paths
        plan = signals.plan_heads(g.cmap, net, offset, controlled, programmes, stop_offsets, lefthand)
    out = {"map": mdir.name, "lefthand": lefthand, "flagged": {}}

    # vehicle heads
    by_link = {}
    for lane_id, entries in plan["lanes"].items():
        for tls, idxs, _stop, _outs in entries:
            for i in idxs:
                by_link.setdefault((tls, i), lane_id)
    rows, flagged = [], []
    for (tls, idxs, loc, yaw), mode in zip(plan["heads"], plan["head_modes"]):
        lane_id = by_link.get((tls, idxs[0]))
        dist = lane_yaw = None
        if lane_id:
            sx, sy, lane_yaw = stop_point(net, offset, lane_id, stop_offsets)
            r = math.radians(lane_yaw)
            dist = abs((loc.x - sx) * math.cos(r) + (loc.y - sy) * math.sin(r))
        kerb = g.head_kerb(loc.x, loc.y)
        c = SA.vehicle_checks(dist, yaw, lane_yaw, kerb, g.in_building(loc.x, loc.y),
                              g.wall_ahead(loc.x, loc.y, SA.face_of(yaw)))
        c["on_cycle"] = g.on_cycle(loc.x, loc.y)
        rows.append(c)
        if any(c.values()):
            flagged.append({"x": round(loc.x, 2), "y": round(loc.y, 2), "yaw": round(yaw, 1), "mode": mode,
                            "kerb_m": kerb, "stop_m": None if dist is None else round(dist, 1),
                            "problems": [k for k, v in c.items() if v]})
    out["vehicle"] = SA.tally(rows)
    out["flagged"]["vehicle"] = flagged

    # pedestrian heads, per crosswalk (so each head is measured against its own crosswalk)
    polys = [[(x, -y) for x, y in p] for p in polys0]
    rows, flagged = [], []
    for k, poly in enumerate(polys):
        if len(poly) < 3:
            continue
        try:
            heads = signals.plan_ped_heads(g.cmap, net, offset, [poly], plan["heads"], on_cycle=oc)
        except TypeError:
            heads = signals.plan_ped_heads(g.cmap, net, offset, [poly], plan["heads"])
        if not heads:
            continue
        cx = sum(p[0] for p in poly) / len(poly)
        cy = sum(p[1] for p in poly) / len(poly)
        ryaw = g.lane_yaw(cx, cy)
        for loc, yaw, _ctl in heads:
            kerb = g.head_kerb(loc.x, loc.y)
            c = SA.ped_checks(loc.x, loc.y, yaw, poly, ryaw, kerb, g.in_building(loc.x, loc.y),
                              g.wall_ahead(loc.x, loc.y, SA.face_of(yaw)), cycle_m=g.cycle_between(loc.x, loc.y, poly))
            c["on_cycle"] = g.on_cycle(loc.x, loc.y)
            rows.append(c)
            if any(c.values()):
                flagged.append({"x": round(loc.x, 2), "y": round(loc.y, 2), "yaw": round(yaw, 1), "crosswalk": k,
                                "kerb_m": kerb, "dist_m": round(SA.point_poly_dist(loc.x, loc.y, poly), 1),
                                "problems": [p for p, v in c.items() if v]})
    out["ped"] = SA.tally(rows)
    out["flagged"]["ped"] = flagged

    # road signs of scenery.json: their posts
    rows, flagged, posts = [], [], []
    sj = mdir / "scenery.json"
    if sj.exists():
        data = json.loads(sj.read_text())
        try:        # what a trial sees: an older file gets the signs-at-kerb feature first (sceneryfeatures.ensure)
            from coupledcarla import sceneryfeatures, signkerb
            if (data.get("features") or {}).get("signs_at_kerb", 0) < sceneryfeatures.FEATURES["signs_at_kerb"][
                    "version"]:
                try:
                    out["signs_moved"] = signkerb.fix_items(data, *signkerb.carla_lookups(g.cmap, carla),
                                                            on_cycle=g.on_cycle if g._cycle else None)
                except TypeError:       # signkerb before cycle paths
                    out["signs_moved"] = signkerb.fix_items(data, *signkerb.carla_lookups(g.cmap, carla))
        except (ImportError, KeyError):
            pass            # code before the feature
        meshes = data.get("meshes") or []
        seen = set()
        for it in data.get("items") or ():
            if not isinstance(it, list) or len(it) < 7 or it[6] != "sign":
                continue
            name = str(meshes[it[0]]) if isinstance(it[0], int) and it[0] < len(meshes) else str(it[0])
            if "Pole" not in name.rsplit("/", 1)[-1]:
                continue
            key = (round(it[1], 1), round(it[2], 1))
            if key in seen:            # the second post of a tall sign, in line with the first
                continue
            seen.add(key)
            posts.append((float(it[1]), float(it[2]), float(it[4])))
    stack = set(SA.stacked(posts))
    for i, (x, y, pyaw) in enumerate(posts):
        face = (pyaw + 90.0) % 360.0          # plates face their post's +y: towards the oncoming traffic
        tyaw = (face + 180.0) % 360.0
        gov, between = g.traffic_lanes(x, y, tyaw)
        against = None if gov is not None else g.traffic_lanes(x, y, (tyaw + 180.0) % 360.0)[0]
        edge = g.edge_m(x, y)
        if edge is not None and gov is None and against is None:
            edge = None                       # by no road of its own: a path, a square (not measured)
        c = SA.sign_checks(x, y, face, gov or against, edge, lefthand, between and gov is not None,
                           g.in_building(x, y), g.wall_ahead(x, y, face))
        c["stacked"] = i in stack
        c["on_cycle"] = g.on_cycle(x, y)
        rows.append(c)
        if any(c.values()):
            flagged.append({"x": round(x, 2), "y": round(y, 2), "face": round(face, 1), "edge_m": edge,
                            "problems": [p for p, v in c.items() if v]})
    out["signs"] = SA.tally(rows)
    out["flagged"]["signs"] = flagged

    # the level's own signal records (a baked twin's rigs stand there; hidden near our heads during a trial)
    rows_c, rows_p, flagged = [], [], []
    try:
        marks = g.cmap.get_all_landmarks()
    except RuntimeError:
        marks = []
    for lm in marks:
        if lm.type not in ("1000001", "1000002"):
            continue
        t = lm.transform
        x, y = t.location.x, t.location.y
        kerb = g.kerb_m(x, y)
        c = {"in_walk": kerb is not None and kerb > SA.KERB_STRIP_M, "on_lane": kerb is not None and kerb < 0}
        if lm.type == "1000002" and polys:
            k = min(range(len(polys)), key=lambda j: SA.point_poly_dist(x, y, polys[j]))
            c["not_at_crossing"] = SA.point_poly_dist(x, y, polys[k]) > SA.AT_CROSSING_M
            rows_p.append(c)
        else:
            rows_c.append(c)
        if any(c.values()):
            flagged.append({"id": lm.id, "type": lm.type, "x": round(x, 2), "y": round(y, 2), "kerb_m": kerb,
                            "problems": [p for p, v in c.items() if v]})
    out["level_car"] = SA.tally(rows_c)
    out["level_ped"] = SA.tally(rows_p)
    out["flagged"]["level"] = flagged
    out["_geo"] = g
    out["_polys"] = polys
    return out


def sketch(g, polys, item, path, r=25.0, heads=()):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    cx, cy = item["x"], item["y"]
    fig, ax = plt.subplots(figsize=(7, 7))
    col = {LT.Driving: "#555555", LT.Sidewalk: "#d8cfb8", LT.Biking: "#c05050", LT.Parking: "#5080b0",
           LT.Shoulder: "#999999"}
    for wp in g.cmap.generate_waypoints(1.0):
        for lane in [wp] + [v for v in (wp.get_left_lane(), wp.get_right_lane()) if v is not None]:
            loc = lane.transform.location
            if abs(loc.x - cx) <= r and abs(loc.y - cy) <= r:
                ax.add_patch(plt.Circle((loc.x, loc.y), lane.lane_width / 2, color=col.get(lane.lane_type, "#eeeeee"),
                                        lw=0, alpha=0.5))
    for p in polys:
        if any(abs(x - cx) <= r and abs(y - cy) <= r for x, y in p):
            ax.plot([q[0] for q in p] + [p[0][0]], [q[1] for q in p] + [p[0][1]], color="gold", lw=1.5)
    for b in g.buildings:
        if b.distance(__import__("shapely.geometry", fromlist=["Point"]).Point(cx, cy)) < r * 1.5:
            xs, ys = b.exterior.xy
            ax.plot(xs, ys, color="k", lw=0.7)
    for hx, hy, face, colr in heads:
        if abs(hx - cx) <= r and abs(hy - cy) <= r:
            f = math.radians(face)
            ax.plot(hx, hy, "o", color=colr, ms=5)
            ax.arrow(hx, hy, 2.0 * math.cos(f), 2.0 * math.sin(f), color=colr, width=0.12)
    ax.plot(cx, cy, "rx", ms=14, mew=2)
    ax.set_title(f"{', '.join(item.get('problems', []))} at ({cx:.1f}, {cy:.1f})", fontsize=9)
    ax.set_xlim(cx - r, cx + r)
    ax.set_ylim(cy + r, cy - r)
    ax.set_aspect("equal")
    fig.savefig(path, dpi=80)
    plt.close(fig)


COLS = [("ped", ("n", "not_at_crossing", "facing_off", "in_walk", "on_lane", "on_cycle", "in_building", "faces_wall")),
        ("vehicle", ("n", "not_at_stop", "facing_off", "in_walk", "on_lane", "on_cycle", "in_building", "faces_wall")),
        ("signs", ("n", "facing_off", "wrong_side", "in_walk", "on_cycle", "in_building", "faces_wall", "stacked")),
        ("level_ped", ("n", "not_at_crossing", "in_walk", "on_lane")),
        ("level_car", ("n", "in_walk", "on_lane"))]


def table(results):
    lines = []
    for kind, keys in COLS:
        lines.append(f"\n{kind}\n")
        lines.append("| map | " + " | ".join(keys) + " |")
        lines.append("|---|" + "---:|" * len(keys))
        for r in results:
            t = r.get(kind) or {}
            lines.append(f"| {r['map']} | " + " | ".join(str(t.get(k, 0)) for k in keys) + " |")
    return "\n".join(lines) + "\n"


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("maps", nargs="+")
    ap.add_argument("--out", default="signal_audit")
    ap.add_argument("--plots", type=int, default=0, help="sketch the N worst flagged items per map and kind")
    a = ap.parse_args(argv)
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    results = []
    for m in a.maps:
        mdir = Path(m)
        if not (mdir / "map.xodr").exists() or not (mdir / "map.net.xml").exists():
            print(f"{mdir.name}: no map.xodr / map.net.xml, skipped")
            continue
        r = audit_map(mdir)
        g, polys = r.pop("_geo"), r.pop("_polys")
        (out / f"{mdir.name}.json").write_text(json.dumps(r, indent=1))
        print(f"{mdir.name}: ped {r['ped']}  vehicle {r['vehicle']}  signs {r['signs']}", flush=True)
        if a.plots:
            for kind in ("ped", "vehicle", "signs"):
                items = r["flagged"][kind][:a.plots]
                for k, it in enumerate(items):
                    sketch(g, polys, it, out / f"{mdir.name}_{kind}_{k}.png",
                           heads=[(it["x"], it["y"], it.get("face", SA.face_of(it.get("yaw", 0.0))), "green")])
        results.append(r)
    (out / "audit.md").write_text(table(results))
    print(table(results))


if __name__ == "__main__":
    main()
