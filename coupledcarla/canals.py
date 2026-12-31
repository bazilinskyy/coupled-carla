"""Cities with boats on their canals or in their harbour, as Delft: experiments/canals.yaml.

    python -m coupledcarla.canals                        # maps and experiments/canals/<slug>.yaml of every city
    python -m coupledcarla.canals --only delft --no-build --minutes 60 --seed 3

The boats sail along the middle of the map's own water (scenery.json), found without any chart: of every spot on the water
the distance to the bank is taken, and a route is the longest way through the water that keeps CLEAR_M from the bank
beside the boat and prefers the middle; more routes follow where water is left. On a canal wide enough for two boats to
pass each keeps to the right (rule 9(a)); on a narrower one all of a trial sail the same way.

How many: CROWD's boats per hour of dashcam footage in that city (data/crowd_boats.json, tools/crowd_boats.py). A driver
there sees that many an hour, moored ones too; here that many set off an hour (--rate for another number), a stand-in,
as nobody publishes counts of the boats on these canals. The trial starts with those already under way.
"""
import argparse
import heapq
import json
import math
import random
import time
import traceback
from pathlib import Path

import yaml

from . import cities, ports

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / "experiments" / "canals"
BOATS = Path(__file__).resolve().parent / "data" / "crowd_boats.json"
CELL_M = 2.0
CLEAR_M = 1.0               # between a boat's side and the bank
MIDDLE_M = 24.0             # the way prefers the middle up to this far from the bank
ROUTES_MAX, ROUTE_MIN_M = 3, 250.0
APART_M = 60.0              # a second route keeps this far from the first
EDGE_M = 10.0               # routes end this far inside the map
BEND_M = 1.5                # a route's points: its bends, this exact
TURN_RAD = 0.2
LEVEL_M = 0.3               # routes on water this near the height of the longest route's: all boats float at one height
GAP_S = 40.0                # between two boats on one route, the same way, at least


def crowd_rate(place):
    """CROWD's boats per hour of footage in a city."""
    p = json.loads(BOATS.read_text())["places"]
    if place not in p or p[place]["hours"] <= 0:
        raise ValueError(f"no boat count of {place!r} (there are: {', '.join(sorted(p))})")
    return p[place]["boats"] / p[place]["hours"]


def filler(box):
    """The parts inside the map's box of the squares that carry its water on beyond the edge (scenery.water_beyond_edge):
    on a grid from the box's low corner, they reach in under the land at the far edges."""
    from shapely.geometry import box as rect
    from .scenery import WATER_FAR_TILE_M as size
    x0, y0, x1, y1 = box
    nx, ny = math.ceil((x1 - x0) / size), math.ceil((y1 - y0) / size)
    return [rect(x0 + i * size, y0 + j * size, min(x0 + (i + 1) * size, x1), min(y0 + (j + 1) * size, y1))
            for i in range(nx) for j in range(ny) if x0 + (i + 0.5) * size > x1 or y0 + (j + 0.5) * size > y1]


def water(bodies, fill=()):
    """The map's water as one shape. fill: filler's squares, no water where a body holds one whole."""
    from shapely.geometry import Polygon
    from shapely.ops import unary_union
    polys = []
    for b in bodies:
        rings = [r for r in b.get("rings") or [] if len(r) >= 3]
        shape = Polygon()
        for r in rings:             # even-odd: an island is a ring inside another
            shape = shape.symmetric_difference(Polygon([q[:2] for q in r]).buffer(0))
        for q in fill:
            if shape.intersection(q).area > 0.99 * q.area:
                shape = shape.difference(q)
        polys.append(shape)
    return unary_union(polys) if polys else Polygon()


def afloat(points, lpp, beam, wet, step=2.0):
    """The longest stretch of a route on which a boat this long and wide lies on the water `wet` all the way, from
    where she starts to where she ends ([] without one). At both ends there is room to lie TURN_RAD off the line: she
    starts on the smoothed route, not quite along its first piece."""
    from shapely import prepare
    from shapely.geometry import LineString, Polygon
    from shapely.ops import substring
    prepare(wet)
    line = LineString(points)
    n = max(1, int(line.length / step))

    def fits(d, turn=0.0):
        a, b = line.interpolate(min(d, line.length - 0.5)), line.interpolate(min(d + 0.5, line.length))
        p, h = line.interpolate(d), math.atan2(b.y - a.y, b.x - a.x) + turn
        c, s, u, v = math.cos(h), math.sin(h), lpp / 2, beam / 2
        return wet.contains(Polygon([(p.x + f * c - g * s, p.y + f * s + g * c)
                                     for f, g in ((u, v), (u, -v), (-u, -v), (-u, v))]))
    best, since = (0.0, 0.0), None
    for i in range(n + 1):
        d = line.length * i / n
        if not fits(d):
            since = None
            continue
        if since is None and not (fits(d, TURN_RAD) and fits(d, -TURN_RAD)):
            continue
        since = d if since is None else since
        if d - since > best[1] - best[0] and fits(d, TURN_RAD) and fits(d, -TURN_RAD):
            best = (since, d)
    return [] if best[1] <= best[0] else list(substring(line, *best).coords)


def water_grid(bodies, box, fill=()):
    """(clear, x0, y0) on cells of CELL_M over box (x0, y0, x1, y1, CARLA metres): the metres from a cell on the water to
    the nearest bank, up to MIDDLE_M (0 on land). fill: filler's squares, no water where a body holds one whole."""
    import numpy as np
    from shapely import contains_xy, prepare
    x0, y0, x1, y1 = box
    nx, ny = int((x1 - x0) / CELL_M), int((y1 - y0) / CELL_M)
    shape = water(bodies, fill)
    prepare(shape)
    gx, gy = np.meshgrid(x0 + (np.arange(nx) + 0.5) * CELL_M, y0 + (np.arange(ny) + 0.5) * CELL_M)
    wet = contains_xy(shape, gx.ravel(), gy.ravel()).reshape(ny, nx)
    clear, left, k = np.zeros((ny, nx)), wet, 0
    while left.any() and k * CELL_M < MIDDLE_M:     # one ring of cells off the bank after another
        clear[left] = (k + 0.5) * CELL_M
        p = np.pad(left, 1, constant_values=True)   # the map's edge is no bank
        n = p[:-2, 1:-1] & p[2:, 1:-1] & p[1:-1, :-2] & p[1:-1, 2:]
        if k % 2:                                   # every second time the corners too: rings nearly round
            n &= p[:-2, :-2] & p[2:, 2:] & p[:-2, 2:] & p[2:, :-2]
        left, k = left & n, k + 1
    return clear, x0, y0


STEPS = [(0, 1, 1.0), (1, 0, 1.0), (0, -1, 1.0), (-1, 0, 1.0),
         (1, 1, 1.415), (1, -1, 1.415), (-1, 1, 1.415), (-1, -1, 1.415)]


def _ways(ok, clear, start):
    """Dijkstra over the cells ok from start: ({cell: length, m}, {cell: the one before}); near the bank a metre counts
    for more, so the ways keep to the middle."""
    ny, nx = ok.shape
    cost, length, prev, heap = {start: 0.0}, {start: 0.0}, {}, [(0.0, start)]
    while heap:
        c, at = heapq.heappop(heap)
        if c > cost[at]:
            continue
        i, j = at
        for di, dj, d in STEPS:
            q = (i + di, j + dj)
            if not (0 <= q[0] < ny and 0 <= q[1] < nx) or not ok[q]:
                continue
            new = c + d * CELL_M * (1.0 + 8.0 / clear[q])
            if new < cost.get(q, math.inf):
                cost[q], length[q], prev[q] = new, length[at] + d * CELL_M, at
                heapq.heappush(heap, (new, q))
    return length, prev


def longest_way(ok, clear):
    """The cells of (about) the longest of the best ways through the largest piece of water: from the farthest cell of any
    one to the farthest from that."""
    import numpy as np
    left, best = ok.copy(), {}
    while left.any():
        i, j = np.argwhere(left)[0]
        length, _ = _ways(left, clear, (int(i), int(j)))
        if len(length) > len(best):
            best = length
        for q in length:
            left[q] = False
    if not best:
        return []
    a = max(best, key=best.get)
    length, prev = _ways(ok, clear, a)
    at = max(length, key=length.get)
    way = [at]
    while at in prev:
        at = prev[at]
        way.append(at)
    return way


def routes(bodies, box, beam, fill=()):
    """[{"points": [(x, y), ...], "length_m", "least_clear_m"}] (CARLA metres), longest first, for a boat
    this wide. fill: water_grid."""
    import numpy as np
    from shapely.geometry import LineString
    clear, x0, y0 = water_grid(bodies, box, fill)
    ok = clear >= beam / 2 + CLEAR_M
    e = int(EDGE_M / CELL_M)
    inner = np.zeros_like(ok)
    inner[e:-e, e:-e] = True
    ok &= inner
    out = []
    while len(out) < ROUTES_MAX:
        way = longest_way(ok, clear)
        if len(way) < 2:
            break
        pts = [(x0 + (j + 0.5) * CELL_M, y0 + (i + 0.5) * CELL_M) for i, j in way]
        line = LineString(pts).simplify(BEND_M)
        if line.length < ROUTE_MIN_M:
            break
        out.append({"points": [tuple(p) for p in line.coords], "length_m": round(line.length, 1),
                    "least_clear_m": round(float(min(clear[q] for q in way)), 1)})
        ii, jj = np.nonzero(ok)
        from shapely import distance, points
        near = distance(points(x0 + (jj + 0.5) * CELL_M, y0 + (ii + 0.5) * CELL_M), line) < APART_M
        ok[ii[near], jj[near]] = False
    return out


def one_level(found, bodies):
    """The routes whose water lies at the height of the longest route's: a map's water bodies can differ by metres (Delft),
    and ships.py has one water level for all boats."""
    from shapely.geometry import LineString
    if not found:
        return []
    shapes = [(float(b.get("level", 0.0)), water([b])) for b in bodies]

    def level(r):
        line = LineString(r["points"])
        return max((line.intersection(g).length, z) for z, g in shapes)[1]
    first = level(found[0])
    return [r for r in found if abs(level(r) - first) <= LEVEL_M]


def lane(points, off):
    """The line `off` metres to starboard of the points (CARLA: x east, y south, so to the right of the way they go)."""
    if off <= 0:
        return list(points)
    from shapely.geometry import LineString
    g = LineString(points).offset_curve(off, join_style=2, mitre_limit=2.0)     # y points south: left there is right here
    parts = [p for p in getattr(g, "geoms", [g]) if p.length > 0]
    pts = list(max(parts, key=lambda p: p.length).coords) if parts else list(points)
    if math.dist(pts[0], points[0]) > math.dist(pts[-1], points[0]):
        pts.reverse()
    return pts


def length(points):
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))


def fleet(found, rate, crafts, kn, seconds, seed, to_latlon, wet=None):
    """The boats of a trial on the routes found: [{id, hull, speed_kn, start_s | advance_s, at_end, route, colregs}]. wet:
    the water (water()): each lane is cut to where the longest and widest of the boats stays on it."""
    from . import smallcraft
    from .shipmodel import KNOT
    rng = random.Random(seed)
    beam, lpp = (max(getattr(smallcraft.CRAFT[c], k) for c in crafts) for k in ("beam", "lpp"))
    ways = []
    for r in found:
        room = r["least_clear_m"]
        off = beam / 2 + CLEAR_M / 2 if room >= 1.5 * beam + 1.5 * CLEAR_M else 0.0
        there, back = r["points"], r["points"][::-1]
        lanes = [lane(there, off), lane(back, off)] if off else [rng.choice([there, back])]
        if wet is not None:
            lanes = [w for w in (afloat(w, lpp, beam, wet) for w in lanes) if length(w) >= ROUTE_MIN_M]
        if lanes:
            ways.append((max(length(w) for w in lanes), lanes))
    if not ways or rate <= 0:
        return []
    before = max(w[0] for w in ways) / (kn * KNOT)
    out, last, t = [], {}, -before
    while True:
        t += rng.expovariate(rate / 3600.0)
        if t >= seconds:
            break
        k = rng.choices(range(len(ways)), weights=[w[0] for w in ways])[0]     # a longer canal has more of them
        d = rng.randrange(len(ways[k][1]))
        kind = rng.choices(list(crafts), weights=list(crafts.values()))[0]
        c = smallcraft.CRAFT[kind]
        v = min(kn, c.service_speed_kn)
        at, v0 = last.get((k, d), (-math.inf, v))
        behind = GAP_S + max(0.0, ways[k][0] / (v0 * KNOT) - ways[k][0] / (v * KNOT))   # she does not catch up on the way
        go = max(t, at + behind)
        if go >= seconds:
            continue
        last[(k, d)] = (go, v)
        if go < 0 and -go * v * KNOT > ways[k][0] - 5.0 * c.lpp:
            continue                                        # already past
        s = {"id": f"{kind}_{len(out) + 1}", "hull": kind, "speed_kn": round(v, 1), "at_end": "remove",
             "route": [[round(float(a), 6), round(float(b), 6)] for a, b in (to_latlon(*p) for p in ways[k][1][d])]}
        if go >= 0:
            s["start_s"] = float(round(go))
        else:
            s["advance_s"] = float(round(-go))
        out.append(s)
    return out


def driver(c, cat):
    """The driver experiment of a city: as cities.experiment, on a port tile where its water is the sea (`sea`), as OSM maps
    that by its coastline only (worldport.py)."""
    e = cities.experiment(c, cat)
    if c.get("sea"):
        e["map"]["elevation_floor_m"] = cat["elevation_floor_m"]
        e["map"]["scenery"] = {**(e["map"].get("scenery") or {}), "port_tile": tile_dir(c, cat)}
    e["logging"] = dict(ports.LOGGING)
    return e


def tile_dir(c, cat):
    return f"{cat['tile_root'].rstrip('/')}/{c['slug']}"


def fetch_tile(c, cat):
    from . import worldport
    folder = Path(tile_dir(c, cat)).expanduser()
    if not (folder / "coverage.json").exists():
        worldport.fetch(c["lat"], c["lon"], cat["tile_km"], folder, c["slug"])
    worldport.build_water(folder)


def experiment(c, cat, maps, minutes, seed, rate=None):
    """(the city's experiment with its boats, what was found) on its built map."""
    from . import smallcraft
    from .geo import Geo
    mdir = Path(maps) / c["slug"]
    e = driver(c, cat)
    e["name"] = f"{c['slug']}_boats"
    e["map"]["name"] = c["slug"]
    geo = Geo(mdir / "geo.net.xml")
    s, w, n, east = e["map"]["bbox"]
    (ax, ay), (bx, by), (cx, cy), (dx, dy) = (geo.to_carla(*p) for p in ((s, w), (n, w), (s, east), (n, east)))
    bodies = json.loads((mdir / "scenery.json").read_text()).get("water") or []
    crafts = c.get("crafts") or cat["crafts"]
    beam = max(smallcraft.CRAFT[k].beam for k in crafts)
    fill = filler((min(ax, bx), min(by, dy), max(cx, dx), max(ay, cy)))
    found = routes(bodies, (max(ax, bx), max(by, dy), min(cx, dx), min(ay, cy)), beam, fill)   # inside the turned box
    found = one_level(found, bodies)
    rate = crowd_rate(c["crowd"]) if rate is None else rate
    kn = math.floor(c["boats_kmh"] / 1.852 * 10.0 + 1e-6) / 10.0
    boats = fleet(found, rate, crafts, kn, minutes * 60, seed, geo.to_latlon, water(bodies, fill))
    e["trials"] = [{"duration_s": int(minutes * 60)}]
    e["ships"] = {"visual": "auto", "environment": {"wind_mps": "auto"}, "fleet": boats}
    return e, {"routes_m": [r["length_m"] for r in found], "least_clear_m": [r["least_clear_m"] for r in found],
               "boats_per_hour": round(rate, 1), "speed_kn": kn, "boats": [b["hull"] for b in boats]}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--only", action="append", help="this city only (its slug; repeat for more)")
    ap.add_argument("--no-build", action="store_true", help="the maps are built already")
    ap.add_argument("--maps", default=str(ROOT / "maps"), help="the folder of the built maps")
    ap.add_argument("--minutes", type=float, default=20.0)
    ap.add_argument("--rate", type=float, help="boats an hour (default: CROWD's)")
    ap.add_argument("--seed", type=int, default=2)
    args = ap.parse_args(argv)
    from . import config, mapbuild
    cat = yaml.safe_load((ROOT / "experiments" / "canals.yaml").read_text())
    slugs = [c["slug"] for c in cat["cities"]]
    for s in args.only or ():
        if s not in slugs:
            ap.error(f"{s} is not in experiments/canals.yaml ({', '.join(slugs)})")
    OUT.mkdir(exist_ok=True)
    bad = 0
    for c in cat["cities"]:
        if args.only and c["slug"] not in args.only:
            continue
        head = f"# {c['name']}, {c['country']}: {{}}. Generated from experiments/canals.yaml by coupledcarla/canals.py.\n"
        path = OUT / f"{c['slug']}.yaml"
        path.write_text(head.format("a driver in the city") +
                        yaml.safe_dump(driver(c, cat), sort_keys=False, allow_unicode=True))
        try:
            if not args.no_build:
                if c.get("sea"):
                    fetch_tile(c, cat)
                mapbuild.build(config.load(path))
                time.sleep(5)       # be gentle with the public Overpass servers
            e, got = experiment(c, cat, args.maps, args.minutes, args.seed, args.rate)
        except Exception as err:  # noqa: BLE001 - one city failing should not stop the others
            traceback.print_exc()
            print(f"{c['slug']:26s} FAILED: {type(err).__name__}: {err}")
            bad += 1
            continue
        whose = f"CROWD's {got['boats_per_hour']} an hour" if args.rate is None else f"{args.rate:g} an hour"
        (OUT / f"{c['slug']}_boats.yaml").write_text(head.format(f"boats on the water, {whose}, seed {args.seed}") +
                                                     yaml.safe_dump(e, sort_keys=False, allow_unicode=True))
        print(f"{c['slug']:26s} {json.dumps(got)}", flush=True)
    return 1 if bad else 0


if __name__ == "__main__":
    raise SystemExit(main())
