"""Bus shelters along the kerb, open side to the road.

scenery.py turned a shelter's X axis along its road. In CARLA 0.9.16 that is SM_BusStop's long side (3.9 m); CARLA 1.0
has the same mesh turned by 90 degrees (its long side is Y: the only one of the 969 meshes both versions have), so on
1.0 every shelter stood across its pavement: on Eindhoven's Vestdijk it reached to 0.7 m from the middle of the bus lane
and pushed a passing car aside, on Salamanca's walkers pressed into them (both 2026-12-24). Here the long side of the
mesh, read from the catalogue, goes along the nearest lane cars or buses drive on, at build time and once on an older
scenery.json (sceneryfeatures "shelters_along_kerb"). The open side goes to the road: on 1.0 that is local -X (read
from the mesh: its back wall stands at x +0.5 m, the bench at 0 to 0.4 m before it), on 0.9.16 local +Y, so until now a
shelter that stood along its kerb showed the road its back. A turned shelter that would reach over a lane, a cycle path, a
building or another street thing moves to the nearest spot where it does not (MOVE_M).
"""
import math

from . import odroutline

MESH = "SM_BusStop"
BUS_MIN_M = 2.8     # a "restricted" lane this wide is a bus lane (netconvert's OSM footways are 2 m: pavements.BUS_MIN_M)
CARS = {"driving", "bidirectional", "bus", "taxi", "hov", "entry", "exit", "onRamp", "offRamp", "slipLane"}
KERB_M = 0.3        # kept free between a shelter and a lane cars or buses drive on
PATH_M = 0.1        # and a cycle path
MOVE_M = 2.5        # a turned shelter moves at most this far away from the road, and 2 m along it
REACH_M = 30.0      # a lane further away than this is not its road
FAR_M = (4.0, 8.0)    # one left in a lane or on a cycle path looks this far back and along, and goes when that fails
THINGS = ("tree", "lamp", "furniture", "sign", "shared")


def drives(typ, width):
    """True for a lane of an OpenDRIVE that cars or buses drive on."""
    return typ in CARS or (typ == "restricted" and width >= BUS_MIN_M)


def bus_lanes(mdir, reach=1.2):
    """(x, y) in CARLA metres -> True on a lane of the map's SUMO net that buses use and people on foot do not, or None
    without a net. An OpenDRIVE only says "restricted", for a busway as for a wide footway or a pedestrian street
    (Eindhoven: 97 % of its wide ones are bus lanes; most of Sydney's are streets for walking)."""
    from pathlib import Path
    import xml.etree.ElementTree as ET
    f = Path(mdir) / "geo.net.xml"
    if not f.exists():
        return None
    g = {}
    for _, e in ET.iterparse(str(f)):
        if e.tag != "edge":
            continue
        for lane in e.iter("lane"):
            allow, ban = (lane.get("allow") or "").split(), (lane.get("disallow") or "").split()
            if "bus" not in allow and (allow or "bus" in ban):
                continue
            if "pedestrian" in allow or not (allow or "pedestrian" in ban or ban):
                continue
            pts = [tuple(map(float, q.split(",")[:2])) for q in lane.get("shape", "").split()]
            for (xa, ya), (xb, yb) in zip(pts, pts[1:]):
                n = max(1, math.ceil(math.hypot(xb - xa, yb - ya)))
                for k in range(n + 1):
                    x, y = xa + (xb - xa) * k / n, -(ya + (yb - ya) * k / n)
                    g.setdefault((int(x // 5), int(y // 5)), []).append((x, y))
        e.clear()

    def at(x, y):
        i, j = int(x // 5), int(y // 5)
        return any(math.hypot(a - x, b - y) <= reach for u in (-1, 0, 1) for v in (-1, 0, 1)
                   for a, b in g.get((i + u, j + v), ()))
    return at


def lanes_of(xodr, keep=drives, step=2.0, buses=None):
    """[(x, y, half width, z, yaw)] in CARLA metres and degrees along the middle of every lane keep(type, width) takes.
    buses: bus_lanes(map folder), asked for every point of a "restricted" lane."""
    out = []
    for r in xodr if isinstance(xodr, list) else odroutline.parse(xodr)[0]:
        for s0, s1, sides in r.sections:
            ss = odroutline._samples(s0, s1, step)
            for sign, lanes in sides.items():
                if not lanes:
                    continue
                for s, ts in zip(ss, odroutline._borders(r, s0, ss, sign, lanes)):
                    x, y, h = r.ref(s)
                    for (_, typ, _w), a, b in zip(lanes, ts, ts[1:]):
                        w, t = abs(b - a), (a + b) / 2
                        if w > 0.5 and keep(typ, w):
                            px, py = x - math.sin(h) * t, -(y + math.cos(h) * t)
                            if typ != "restricted" or buses is None or buses(px, py):
                                out.append((px, py, w / 2, r.z(s), -math.degrees(h)))
    return out


def _grid(rows, cell=20.0):
    g = {}
    for q in rows:
        g.setdefault((int(q[0] // cell), int(q[1] // cell)), []).append(q)
    return lambda x, y, reach: (q for i in range(int((x - reach) // cell), int((x + reach) // cell) + 1)
                                for j in range(int((y - reach) // cell), int((y + reach) // cell) + 1)
                                for q in g.get((i, j), ()))


def facing(x, y, z, near):
    """The yaw from (x, y) square to the nearest lane (near: _grid of lanes_of), or None without one."""
    from .placement import LANE_DZ
    best = min((q for q in near(x, y, REACH_M) if abs(q[3] - z) <= LANE_DZ),
               key=lambda q: math.hypot(q[0] - x, q[1] - y) - q[2], default=None)
    if best is None:
        return None
    a = math.radians(best[4])
    side = (best[0] - x) * -math.sin(a) + (best[1] - y) * math.cos(a)
    return (best[4] + (90.0 if side >= 0 else -90.0)) % 360


def fix_items(data, cat, roads, paths=(), buses=None):
    """Turns the shelters of a scenery.json's data (in place). roads: odroutline.parse's; paths: shapely polygons of
    cycle paths the OpenDRIVE lacks (CARLA x, y); buses: as in lanes_of. Returns {"shelters", "turned", "moved",
    "tight", "out"}: tight ones found no clear spot and stand turned where they were, off the lanes and cycle paths;
    those that could not even do that are taken out."""
    from shapely.geometry import Point
    from shapely.strtree import STRtree
    from .placement import LANE_DZ, LanePoints
    from .sceneryfeatures import drop_items, footprint
    names = [m.rsplit(".", 1)[-1] for m in data.get("meshes") or ()]
    items = data.get("items") or []
    mine = [i for i, it in enumerate(items)
            if isinstance(it, list) and len(it) > 6 and it[6] == "furniture" and names[it[0]] == MESH]
    out = {"shelters": len(mine), "turned": 0, "moved": 0, "tight": 0, "out": 0}
    if not mine or MESH not in cat.by_name:
        return out
    ext = cat.by_name[MESH][1]["ext"]
    turn = 180.0 if ext[1] > ext[0] else 270.0      # the open side: local -X with the long side along Y, else local +Y
    rows = lanes_of(roads, step=1.0, buses=buses)
    near, cars = _grid(rows), LanePoints([q[:4] for q in rows])
    bikes = LanePoints([q[:4] for q in lanes_of(roads, lambda typ, w: typ == "biking", 1.0)])
    paths = [g for g in paths if not g.is_empty]
    tree = STRtree(paths) if paths else None
    set_ = set(mine)
    walls = _grid([(it[1], it[2], it) for it in items if isinstance(it, list) and len(it) > 6
                   and it[6] in ("building", "landmark")])
    things = _grid([(it[1], it[2], it[3]) for i, it in enumerate(items) if isinstance(it, list) and len(it) > 6
                    and it[6] in THINGS and i not in set_])
    steps = sorted(((a, b) for a in [k * 0.25 for k in range(-2, int(MOVE_M / 0.25) + 1)]
                    for b in (0.0, 0.5, -0.5, 1.0, -1.0, 1.5, -1.5, 2.0, -2.0)), key=lambda q: math.hypot(*q))
    far = sorted(((a * 0.5, b * 0.5) for a in range(-1, int(FAR_M[0] * 2) + 1)
                  for b in range(-int(FAR_M[1] * 2), int(FAR_M[1] * 2) + 1)), key=lambda q: math.hypot(*q))

    def in_the_way(poly, z):
        return cars.hits(poly, 0.0, z) or bikes.hits(poly, 0.0, z) or \
            (tree is not None and any(paths[int(k)].intersects(poly) for k in tree.query(poly)))
    gone = []
    for i in mine:
        it = items[i]
        x, y, z = float(it[1]), float(it[2]), float(it[3])
        front = facing(x, y, z, near)
        if front is None:           # no road near: it keeps its direction, off the cycle paths all the same
            if not in_the_way(footprint(cat, data, it), z):
                continue
            front = (it[4] - turn) % 360
        yaw = round((front + turn) % 360, 1)
        if abs((yaw - it[4] + 180) % 360 - 180) > 1.0:
            out["turned"] += 1
        it[4] = yaw
        houses = [p for p in (footprint(cat, data, q[2]) for q in walls(x, y, 60.0)) if p is not None
                  and p.distance(Point(x, y)) < 8.0]
        posts = [Point(q[0], q[1]) for q in things(x, y, 8.0) if abs(q[2] - z) < LANE_DZ]
        c, s, spot = math.cos(math.radians(front)), math.sin(math.radians(front)), None
        for strict, where in ((True, steps), (False, steps), (False, far)):
            if where is far and not in_the_way(footprint(cat, data, it), z):
                break
            kerb, path = (0.0, 0.0) if where is far else (KERB_M, PATH_M)
            for a, b in where:
                q = list(it)
                q[1], q[2] = x - c * a - s * b, y - s * a + c * b
                poly = footprint(cat, data, q)
                if cars.hits(poly.buffer(kerb), 0.0, z) or bikes.hits(poly.buffer(path), 0.0, z) or \
                        any(poly.intersects(h) for h in houses):
                    continue
                if tree is not None and any(paths[int(k)].distance(poly) <= path
                                            for k in tree.query(poly.buffer(path))):
                    continue
                if strict and any(poly.distance(p) < 0.2 for p in posts):
                    continue
                spot = q
                break
            if spot is not None:
                break
        if spot is None and in_the_way(footprint(cat, data, it), z):
            out["out"] += 1
            gone.append(i)
        elif spot is None:
            out["tight"] += 1
        elif math.hypot(spot[1] - x, spot[2] - y) > 0.01:
            it[1], it[2] = round(spot[1], 2), round(spot[2], 2)
            out["moved"] += 1
    if gone:
        drop_items(data, gone)
        if "furniture" in data.get("counts", {}):
            data["counts"]["furniture"] -= len(gone)
    return out


def cycle_paths(mdir):
    """The Dutch BGT's cycle paths of a map as shapely polygons in CARLA x, y ([] elsewhere)."""
    from pathlib import Path
    from shapely.affinity import scale
    from . import pavements
    from .signalplan import _xy_of
    mdir = Path(mdir)
    if not (mdir / "real" / "bgt.json").exists() or not (mdir / "geo.net.xml").exists():
        return []
    return [scale(g, 1, -1, origin=(0, 0)) for g in pavements.bgt_fietspad(mdir, _xy_of(mdir / "geo.net.xml"))]


def phrase(n):
    return (f"bus shelters along the kerb: {n['turned']} of {n['shelters']} turned, {n['moved']} moved clear of a lane, "
            f"cycle path, building or post" + (f", {n['tight']} without a clear spot" if n["tight"] else "") +
            (f", {n['out']} taken out: no spot off the lanes and cycle paths" if n.get("out") else ""))
