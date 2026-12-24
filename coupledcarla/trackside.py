"""Lamp posts and trees beside the cycle path, not on it.

Municipal registers give a pole or a trunk to a few decimetres, and the map's cycle paths come from another source
(the BGT, or SUMO's lanes), so on Eindhoven's Vestdijk lamp posts stood on the edge of the red cycle track (2026-12-24).
A lamp or tree on a cycle path or nearer than GAP_M to its edge moves out to that distance, by the shortest way, MOVE_M
at most, or ON_MOVE_M when its middle stands on the path itself (Eindhoven's twin: a trunk 1.2 m into the track had free
ground 1.7 m away, and a cyclist rode into it, 2026-12-24). It never lands
on a carriageway or in a parking bay, in or against a building, in water, on a line the crowd walks along or a net's
footway, or against another pole, nor within CLEAR_M of a crossing or a building's door (Taken; OSM's entrances and the
facade nearest each shop). One without such a spot stays and is named in the log. Trees that stand close together stay: they are the registers' own (Vestdijk's rows have a trunk every 3 m).

Written into the scenery (scenery.build; older scenery.json files before a trial: feature "poles_off_cycle_paths",
sceneryfeatures.py), so the lamps' lights, the walkers' obstacles and the checks know the same places.
"""
import json
import math
from pathlib import Path

KINDS = ("lamp", "tree")
GAP_M = 0.35        # from the pole's or trunk's middle to the path's edge
MOVE_M = 1.0        # at most ...
ON_MOVE_M = 2.0     # ... for one that stands on the path itself, in the riders' way
APART_M = 0.6       # from another lamp or tree
ROAD_M = 0.25       # from a carriageway's or parking bay's edge
HOUSE_M = 0.3       # from a wall
WALK_M = 0.6        # from a line people walk along: half a walker, the pole and a little air
CLEAR_M = 0.5       # from a crossing and from a door
PARKING = {"parking", "stop"}
STREET_M = 15.0     # a kerb line at least this far from a pole is not in its way, wherever its street's lanes push it


def net_of(mdir):
    """The map's geo.net.xml (else map.net.xml) as a sumolib net."""
    import sumolib
    gn = Path(mdir) / "geo.net.xml"
    return sumolib.net.readNet(str(gn if gn.exists() else Path(mdir) / "map.net.xml"))


def tracks_of(mdir, net=None):
    """The map's cycle paths [shapely polygon] in CARLA x, y (cyclepaths.of_mapdir: the BGT's and the SUMO net's bike
    lanes); [] without any."""
    from shapely import affinity

    from . import cyclepaths
    s = cyclepaths.of_mapdir(mdir, net)
    return [affinity.scale(g, 1.0, -1.0, origin=(0, 0)) for p in (s.cycle if s is not None else ())
            for g in getattr(p, "geoms", [p])]


class Taken:
    """Where a moved pole may not stand: roads and houses [polygon], walks [line], keep (crossings and doors) [shape],
    wet (x, y) -> bool, CARLA x, y."""

    def __init__(self, roads=(), houses=(), walks=(), wet=None, keep=()):
        from shapely.strtree import STRtree
        self.wet = wet
        self.layers = [(list(g), STRtree(list(g)), m) for g, m in ((roads, ROAD_M), (houses, HOUSE_M), (walks, WALK_M),
                                                                              (keep, CLEAR_M)) if len(g)]

    def free(self, x, y):
        from shapely.geometry import Point
        if self.wet is not None and self.wet(x, y):
            return False
        p = Point(x, y)
        return not any(geoms[int(k)].distance(p) < m for geoms, tree, m in self.layers
                       for k in tree.query(p.buffer(m)))


def taken_of(mdir, net, bodies=None, near=None):
    """The map's Taken. net: its sumolib net (net_of); bodies: scenery.json's "water"; near: [(x, y)] of the poles it is
    asked about: only the kerbs of the streets beside them are worked out (a whole city's took a minute). Raises when a
    part of it cannot be read: then nothing moves."""
    from shapely.geometry import LineString, Polygon

    from . import crowdpeds, cyclepaths, inbuildings, odroutline, treecrowns, waterguard
    mdir = Path(mdir)

    def polys(rings):
        got = [Polygon(r).buffer(0) for r in rings if len(r) >= 3]
        return [g for g in got if not g.is_empty]
    parsed = odroutline.parse(str(mdir / "map.xodr"))[0]
    roads = treecrowns.lanes_of(parsed)[0]
    for r in parsed:
        roads += [[(q[0], -q[1]) for q in o] for o in odroutline.lane_outlines(r, PARKING)]
    fp = inbuildings.footprints_path(mdir)
    houses = [b[4] for b in (inbuildings.load_footprints(fp) if fp else [])]
    # the crowd's kerb lines as a trial has them (crowdpeds.prepare), then the nets' footways and crossings
    water = waterguard.of_bodies(bodies or [])
    wet = waterguard.kerb_test(water)
    segs = crowdpeds.kerb_segments(net, walls=crowdpeds.walls_of(mdir), water=wet, cycle=crowdpeds.cycle_of(mdir, net))
    if near is not None:
        spots = {(int(x // STREET_M) + i, int(-y // STREET_M) + j)
                 for x, y in near for i in (-1, 0, 1) for j in (-1, 0, 1)}
        segs = [s for s in segs if any((int(p[0] // STREET_M), int(p[1] // STREET_M)) in spots
                                       for side in s.sides for p in side)]
    road, drive = crowdpeds.lane_walls(mdir)
    if road is not None:
        off = crowdpeds.kerbs_off_lanes(segs, road, drive, crowdpeds.walls_of(mdir, margin=0.0), lambda s: None,
                                        water=wet)
        crowdpeds.kerbs_off_facades(segs, road, crowdpeds.building_walls(mdir), off, lambda s: None)
    lines = [side for s in segs for side, ok in zip(s.sides, s.walkable) if ok]
    bands = []
    for name in ("geo.net.xml", "map.net.xml"):
        if not (mdir / name).exists():
            continue
        ox, oy = 0.0, 0.0
        if name == "map.net.xml" and (mdir / "geo.net.xml").exists():
            mo, go = cyclepaths.net_offset(mdir / name), net.getLocationOffset()
            ox, oy = mo[0] - go[0], mo[1] - go[1]
        for ln, w in foot_lanes(mdir / name):
            lines.append([(x - ox, y - oy) for x, y in ln])
            if w and len(ln) >= 2:                  # a crossing as wide as it is, not its middle line alone
                bands.append(LineString([(x - ox, oy - y) for x, y in ln]).buffer(w / 2, cap_style=2))
    walks = [LineString([(p[0], -p[1]) for p in ln]) for ln in lines if len(ln) >= 2]
    return Taken(polys(roads), polys(houses), walks,
                 None if water is None else lambda x, y: water.level_at(x, y) is not None,
                 keep=bands + crossings_of(mdir) + doors_of(mdir, net, polys(houses)))


def crossings_of(mdir):
    """The map's crossings [polygon] in CARLA x, y (stoplines.crossings)."""
    from shapely.geometry import Polygon

    from . import stoplines
    if not (Path(mdir) / "map.xodr").exists():
        return []
    got = [Polygon([(x, -y) for x, y in p]).buffer(0) for p in stoplines.crossings(mdir, log=lambda m: None)
           if len(p) >= 3]
    return [g for g in got if not g.is_empty]


def doors_of(mdir, net, houses=()):
    """[point] CARLA x, y of the doors known: OSM's entrances (real/landuse.json) and the facade nearest each shop and
    station (streetlife.door_points)."""
    from shapely.geometry import Point

    from . import streetlife
    f = Path(mdir) / "real" / "landuse.json"
    if not f.exists():
        return []
    lu = json.loads(f.read_text())

    def at(lat, lon):
        x, y = net.convertLonLat2XY(float(lon), float(lat))
        return x, -y
    shops = [(*at(*q[:2]), kind) for key, kind in (("shops", "shop"), ("stations", "station")) for q in lu.get(key, [])]
    rings = [{"poly": g} for h in houses for g in getattr(h, "geoms", [h])]
    return [Point(*at(*q[:2])) for q in lu.get("entrances", [])] + \
        [Point(*q) for q in streetlife.door_points(rings, shops)]


def foot_lanes(net_path):
    """[(middle line [(x, y), ...], width of a crossing or None)] of a SUMO net's lanes for people only: footways,
    sidewalks and crossings."""
    import xml.etree.ElementTree as ET
    out = []
    for _, el in ET.iterparse(str(net_path)):
        if el.tag != "edge":
            continue
        if el.get("function") not in ("internal", "walkingarea"):
            for ln in el.findall("lane"):
                if set((ln.get("allow") or "").split()) == {"pedestrian"}:
                    out.append(([tuple(map(float, p.split(",")[:2])) for p in (ln.get("shape") or "").split()],
                                float(ln.get("width") or 4.0) if el.get("function") == "crossing" else None))
        el.clear()
    return out


def gap_of(tracks):
    """(x, y) -> the distance to the nearest path's edge, negative on a path (at most GAP_M + 1 beside one)."""
    from shapely.geometry import Point
    from shapely.strtree import STRtree
    tree = STRtree(tracks)

    def gap(x, y):
        p = Point(x, y)
        d = GAP_M + 1.0
        for k in tree.query(p.buffer(GAP_M)):
            t = tracks[int(k)]
            d = min(d, -t.exterior.distance(p) if t.contains(p) else t.distance(p))
        return d
    return gap


def on_tracks(items, gap):
    """The indices of the lamps and trees on a cycle path or too near its edge."""
    return [k for k, it in enumerate(items) if it is not None and it[6] in KINDS and gap(it[1], it[2]) < GAP_M - 0.01]


def clear(items, tracks, taken):
    """(items, moved, left): the lamps and trees of items (scenery.json's) off the tracks: how many moved, and the
    indices of those without a free spot. taken: Taken."""
    if not tracks:
        return items, 0, []
    gap = gap_of(tracks)
    poles = {}
    for it in items:
        if it is not None and it[6] in KINDS:
            poles.setdefault((int(it[1] // 4), int(it[2] // 4)), []).append(it)

    def alone(x, y, me):
        i, j = int(x // 4), int(y // 4)
        return all(o is me or math.hypot(o[1] - x, o[2] - y) >= APART_M
                   for a in (-1, 0, 1) for b in (-1, 0, 1) for o in poles.get((i + a, j + b), ()))
    out, moved, left = list(items), 0, []
    for k in on_tracks(items, gap):
        it = items[k]
        far = ON_MOVE_M if gap(it[1], it[2]) < 0.0 else MOVE_M
        spot = next(((x, y) for r in range(1, int(far / 0.05 + 0.5) + 1) for q in range(24)
                     for x, y in [(it[1] + 0.05 * r * math.cos(math.pi * q / 12),
                                   it[2] + 0.05 * r * math.sin(math.pi * q / 12))]
                     if gap(x, y) >= GAP_M and alone(x, y, it) and taken.free(x, y)), None)
        if spot is None:
            left.append(k)
            continue
        out[k] = [it[0], round(spot[0], 2), round(spot[1], 2)] + it[3:]
        if len(it) > 8:         # (the mesh's centre where its pivot is far off)
            out[k][8] = [round(it[8][0] + spot[0] - it[1], 1), round(it[8][1] + spot[1] - it[2], 1)]
        poles[(int(it[1] // 4), int(it[2] // 4))].remove(it)
        poles.setdefault((int(spot[0] // 4), int(spot[1] // 4)), []).append(out[k])
        moved += 1
    return out, moved, left


def fix_items(data, mdir):
    """Moves the lamps and trees of scenery data (in place, with their "lamp_specs" rows, which are found by position)
    off the map's cycle paths. Returns a log phrase."""
    items = data.get("items") or []
    if not any(it is not None and it[6] in KINDS for it in items):
        return "no lamp posts or trees"
    mdir = Path(mdir)
    if not any((mdir / n).exists() for n in ("geo.net.xml", "map.net.xml")):
        return "no SUMO net, no cycle paths known"
    net = net_of(mdir)
    tracks = tracks_of(mdir, net)
    if not tracks:
        return "no cycle paths"
    near = [items[k][1:3] for k in on_tracks(items, gap_of(tracks))]
    if not near:
        return "none on or against one"
    out, moved, left = clear(items, tracks, taken_of(mdir, net, data.get("water"), near))
    rows = {}
    for r in data.get("lamp_specs") or ():
        rows.setdefault((r[0], r[1]), []).append(r)
    for a, b in zip(items, out):
        if a is not b and a[6] == "lamp":
            for r in rows.get((a[1], a[2]), ()):
                r[0], r[1] = b[1], b[2]
    data["items"] = out
    names = [f"{data['meshes'][out[k][0]].rsplit('.', 1)[-1]} ({out[k][1]:.1f}, {out[k][2]:.1f})" for k in left]
    return (f"{moved} moved beside the path, {len(left)} without a free spot within {MOVE_M:g} m "
            f"({ON_MOVE_M:g} m from on the path) left"
            + (": " + ", ".join(names) if names else ""))
