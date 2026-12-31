"""Paved ground between the pavements and the buildings of a dense built-up area, on maps CARLA 1.0 generates from
OpenDRIVE.

Such a map's ground is CARLA's own terrain, one lawn over the whole map at the height of its roads. The scenery's paving
squares (scenery.py, 40 m wide, kept 0.3 m under every road they touch) lay under it and were never seen: in Midtown
Manhattan grass grew from the kerb to the towers (new_york_avenue, 2026-12-26). Shown by lowering the terrain they stood
a median 0.6 m under the pavements in New York and 0.43 m in Eindhoven, a ledge along every street.

So the open ground there is laid again in small squares (TILE_M, halved down to TILE_MIN_M beside a carriageway and to
PIT_M at a tree pit) at the height of the pavements around it, and CARLA's terrain goes under the middle of them
(placement.with_water's rings, read by unreal/patches/OpenDriveGenerator_WaterTerrain.patch, in every package since
pkg56). What is paved follows the place (ground_of), not the mere nearness of a building: ground the map's data have as
green or bare earth stays so, ground they have as paved, a pedestrian area or shopping or office land is paved, and for
the rest the nearest building decides: beside a home it is a garden, beside a shop, an office or a tower it is paved
where the area is dense. The Dutch register's "erf" (a yard) says neither, so there the building decides too. The
squares are worked out from the map's own files when it loads: older maps need no new build.
"""
import functools
import math

TILE_M = 10.0
TILE_MIN_M = 2.5
UNDER_KERB_M = 0.03     # a square's top lies this far under the pavements' (KERB_HEIGHT_M over the road), or the road's own
#                         surface where a street has no pavement (CARLA's lawn: 0.05)
UNDER_ROAD_MAX_M = 0.25 # the smallest squares reach under a carriageway's edge, sunk by at most this to stay under it
SUNK_M = 0.05           # ... and one sunk by more than this is divided once more, else a trench stays behind the kerb
FLAT_M = 0.03           # a square further than this from the ground's own shape is divided: its neighbours stood over it
STEP_M = 0.04           # a square standing this much over its neighbour ...
RAMP = 0.08             # ... goes down to it at this slope
EVEN_M = 0.02           # ... a plane this near to that slope will do
STEP_PIECE_M = 1.25     # ... measured along their common edge in pieces this long
STEP_MAX_M = 0.3        # ... unless it is a terrace, this high
LEVEL_M2 = 2500.0       # green ground up to this big with paving round it is laid level with it (planting beds, front gardens)
LEVEL_UNDER_M = 0.02    # ... this far under the paving, which hides its edges
FILL_UNDER_M = 0.005    # ... and a square that paves a hole this far, where nothing says it is green
TURF_GAP_M = 0.02       # ... and only where CARLA's own lawn lies more than this under it, else that one is seen
TURF_RIM_M = 0.12       # ... with a rim PIT_M wide that goes down this far
TURF_RIM_MAX_M = 1.5    # ... and at most this further (a path on a bank, with the lawn low behind it)
VERGE_LIP_M = 0.01      # ... beside paving in the open it starts this far under its top
LANE_CLEAR_M = 0.02     # ... none where it comes this near under a lane's surface, or over it
TURF_CELL_M = 100.0     # the raised lawn's meshes are this wide
LEVEL_RIM = 0.5         # ... where paving or a pavement makes this much of its edge (not a verge between two roads)
HOLE_M2 = 100.0         # a hole in the paving up to this big that is no mapped green and no garden is paved too
PIT_M = 1.25            # the smallest square, only around a small mapped green (a tree pit, a planter) and beside a kerb
PIT_MAX_M2 = 12.0
OPEN_MIN = 0.02         # a square with less of its ground open than this is not needed
LAWN_MAX = 0.5          # ... nor one at the smallest size but one with more of a lawn than this
REACH_M = 60.0          # road edges this near give a square its height
FAR_M = 250.0           # ... else (shopping streets without a road, deep courtyards) those this near; none: no square
KERB_NEAR_M, KERB_FAR_M = 3.0, 15.0     # ... which goes over to that of CARLA's lawn between these distances: away from
                        # the streets the edges' height stood a median 1.8 m over the ground (Burlington, 2026-12-26)
LAWN_LIP_M = 0.08       # ... a square's top UNDER_KERB_M less than this over the lawn
SINK_MAX_M = 0.08       # squares are sunk by at most this to stay under the pavement beside them
EAVES_M = 8.0           # squares also go this far under a building that is no home: the models stand back inside their
#                         footprints and have glass fronts, with CARLA's lawn between them and the pavement and as a floor
CRUMB_M2 = 100.0        # a patch smaller than this that touches no building and is not framed by pavement is dropped:
                        # what the map's data leave open in a verge between two lanes is a verge
MESH = "/Game/Carla/Static/SideWalk/SideWalkCube.SideWalkCube"     # CARLA's concrete flags: a 1 m cube, pivot in the middle
SLOPE_MAX = 0.15        # steeper than any forecourt: the road edges around are on two levels (a ramp, an underpass)
DIP_M = 1.0             # the terrain goes this far under the squares
DIP_IN_M = 2.5          # ... from this far inside their edge (the terrain's raster: nearer, a lawn beside them sank with it)
BLOCK_M = 40.0          # ... in blocks this wide, each at the height of its lowest square


HOMES = {"house", "detached", "terrace", "semidetached_house", "semi", "bungalow", "villa", "farm", "cabin", "residential"}
SHEDS = {"shed", "garage", "garages", "carport", "roof", "service", "shelter", "greenhouse", "hut"}   # they say nothing
HOME_M2, HOME_H = 250.0, 10.0   # a building without a kind this small and low is a home, but not on shopping or office land
HOME_REACH_M = 25.0             # a garden lies this near to its home
HOME_NEAR_M, TOWER_H = 40.0, 15.0   # ... unless half its neighbours this near or more are this high: a shop among towers
BUSY_LAND = {"retail", "commercial", "pedestrian_area"}      # real/landuse.json


def ground_of(buildings, busy=(), paved=(), register=False):
    """f(x, y) -> "paved" | "garden" | "open" (nothing known) of ground that is no mapped green. buildings: [(shapely
    footprint, kind or None, height)]; busy: polygons of shopping and office land and pedestrian areas; paved: what a
    surface register says is paved, and pedestrian areas. Beside a home only the latter is paved, whatever the land is for.
    register: the map has such a register, so what it leaves out at a small building of no known kind stays a garden;
    without one, a small building on shopping land is taken for a shop."""
    from shapely.geometry import Point
    from shapely.strtree import STRtree

    def holder(geoms):
        geoms = [g for g in geoms if not g.is_empty]
        tree = STRtree(geoms) if geoms else None
        return lambda p: tree is not None and any(geoms[int(k)].contains(p) for k in tree.query(p))
    on_busy, on_paved = holder(busy), holder(paved)
    main = [b for b in buildings if b[1] not in SHEDS and not b[0].is_empty]
    tree = STRtree([b[0] for b in main]) if main else None

    def is_home(b):
        g, kind, h = b
        return kind in HOMES or kind is None and g.area <= HOME_M2 and (h or 0.0) <= HOME_H and \
            (register or not on_busy(g.representative_point()))
    homes = [is_home(b) for b in main]
    if tree is not None:        # by its size alone a home, but wedged between towers: a shop or office
        by_size = [h and b[1] is None for h, b in zip(homes, main)]
        for k in [k for k, h in enumerate(by_size) if h]:
            near = [int(j) for j in tree.query(main[k][0].buffer(HOME_NEAR_M)) if int(j) != k and
                    main[int(j)][0].distance(main[k][0]) <= HOME_NEAR_M]
            if len(near) >= 3 and sum((main[j][2] or 0.0) >= TOWER_H for j in near) >= len(near) / 2:
                homes[k] = False
    home_ids = {b[0].wkb for b, h in zip(main, homes) if h} | {b[0].wkb for b in buildings if b[1] in SHEDS}

    def kind(x, y):
        p = Point(x, y)
        if on_paved(p):
            return "paved"
        if tree is not None:
            k = int(tree.nearest(p))
            if homes[k] and main[k][0].distance(p) <= HOME_REACH_M:
                return "garden"
        return "paved" if on_busy(p) else "open"
    kind.home = lambda g: g.wkb in home_ids
    return kind


def edge_points(roads, step=3.0, top=0.0, taken=lambda x, y: False):
    """[(x, y, z)] (OpenDRIVE x, y) along both kerbs of every road, and along the outer edge of its pavement: a
    square's neighbour, so that it has its height (from the kerbs alone, a street climbing past a corner left a ledge
    of 0.3 m, New York 2026-12-26). z is the pavement's, `top` over the road, or the road's own on a side without one:
    squares at a pavement's height beside such a street ended 0.2 m over it (Eindhoven, 2026-12-26). Where another
    lane or pavement adjoins (taken) it is no edge: the middle of a two-way street, a cycle path beside it."""
    import numpy as np
    from .odroutline import _eval_records
    out = []
    for r in roads:
        for s0, s1, sides in r.sections:
            for s in np.arange(s0, s1, step):
                s = float(s)
                x, y, h = r.ref(s)
                off, z = _eval_records(r.offsets, s), r.z(s)
                w = {sign: [sum(max(0.0, _eval_records(q, s - s0)) for _, typ, q in sides.get(sign) or ()
                                if (typ == "sidewalk") == k) for k in (False, True)] for sign in (-1, 1)}
                for sign in (-1, 1):
                    road, walk = w[sign]
                    # a strip of pavement of its own has one side only, and its line at the kerb
                    up = top if walk > 0.3 or road + walk + w[-sign][0] == 0.0 < w[-sign][1] else 0.0
                    if not up:
                        t = off + sign * (road + walk + 0.5)
                        if taken(x - math.sin(h) * t, y + math.cos(h) * t):
                            continue
                    for wide in {road, road + walk}:
                        t = off + sign * wide
                        out.append((x - math.sin(h) * t, y + math.cos(h) * t, z + up))
    return out


def rim_points(roads, kinds, step=1.0):
    """[(x, y, z)] (OpenDRIVE x, y) all over every carriageway (lanes of `kinds`), at most 1 m apart across it, at its
    surface: what a square reaching under it must stay under."""
    import numpy as np
    from .odroutline import _eval_records
    out = []
    for r in roads:
        for s0, s1, sides in r.sections:
            if not any(typ in kinds for lanes in sides.values() for _, typ, _ in lanes):
                continue
            for s in np.arange(s0, s1 + step - 1e-3, step):
                s = float(min(s, s1 - 1e-3))
                x, y, h = r.ref(s)
                off, z, ts = _eval_records(r.offsets, s), r.z(s), {0.0}
                for sign, lanes in sides.items():
                    t = 0.0
                    for _, typ, q in lanes:
                        w = max(0.0, _eval_records(q, s - s0))
                        if typ in kinds:
                            n = max(1, math.ceil(w))
                            ts.update(sign * (t + w * k / n) for k in range(1, n + 1))
                        t += w
                out += [(x - math.sin(h) * (off + t), y + math.cos(h) * (off + t), z) for t in ts]
    return out


def height_of(points, reach=REACH_M, far=FAR_M, lawn=None):
    """z(x, y): the height of the road edges (points of edge_points) within reach, weighted by the cube of their
    nearness; else of a tenth of those within far; None with none. lawn(x, y): CARLA's own lawn (lawn.height): from
    KERB_NEAR_M off the edges the height goes over to it, and is LAWN_LIP_M over it from KERB_FAR_M on."""
    import numpy as np
    a = np.array(points, dtype=float).reshape(-1, 3)

    def index(b, r):
        grid = {}
        for k, (x, y) in enumerate(b[:, :2]):
            grid.setdefault((int(x // r), int(y // r)), []).append(k)
        return {k: b[v] for k, v in grid.items()}, r
    levels = [index(a, reach), index(a[::10], far)]
    known = {}

    def look(x, y):
        for grid, r in levels:
            i, j = int(x // r), int(y // r)
            near = [grid[(i + p, j + q)] for p in (-1, 0, 1) for q in (-1, 0, 1) if (i + p, j + q) in grid]
            if near:
                b = np.concatenate(near)
                d2 = (b[:, 0] - x) ** 2 + (b[:, 1] - y) ** 2
                on = d2 <= r * r
                if on.any():
                    w = 1.0 / np.maximum(d2[on], 0.25) ** 1.5
                    z = float((w * b[on, 2]).sum() / w.sum())
                    k = (math.sqrt(float(d2.min())) - KERB_NEAR_M) / (KERB_FAR_M - KERB_NEAR_M)
                    own = lawn(x, y) if lawn is not None and k > 0.0 else None
                    return z if own is None else z + (own + LAWN_LIP_M - z) * min(1.0, k)
        return None

    def z(x, y):
        key = (round(x, 2), round(y, 2))
        if key not in known:
            known[key] = look(x, y)
        return known[key]
    return z


def without_crumbs(sqs, built, paved, traffic=()):
    """The squares without the small loose patches (CRUMB_M2), as seen beside the carriageways (traffic)."""
    from shapely.geometry import box
    from shapely.ops import unary_union
    from shapely.strtree import STRtree
    if not sqs:
        return []
    boxes = [box(x - T / 2, y - T / 2, x + T / 2, y + T / 2) for x, y, T, *_ in sqs]
    patches = unary_union(boxes)
    if traffic:
        patches = patches.difference(unary_union(traffic).buffer(0.01))
    patches = [g for g in getattr(patches, "geoms", [patches])]
    houses, slabs = STRtree(built), STRtree(paved) if paved else None
    bad, good = [], []
    for g in patches:
        if g.area >= CRUMB_M2 or any(built[int(k)].distance(g) < TILE_MIN_M for k in houses.query(g.buffer(TILE_MIN_M))):
            good.append(g)
            continue
        ring = g.buffer(1.0).difference(g)
        near = [paved[int(k)].intersection(ring) for k in slabs.query(ring)] if slabs is not None else []
        if not near or unary_union(near).area < 0.5 * ring.area:
            bad.append(g)
        else:
            good.append(g)
    if not bad:
        return list(sqs)
    trees = [(q, STRtree(q)) for q in (bad, good) if q]

    def on(b, q, tree):
        return any(q[int(k)].intersection(b).area > 0.01 for k in tree.query(b))
    return [s for s, b in zip(sqs, boxes) if not on(b, *trees[0]) or len(trees) > 1 and on(b, *trees[1])]


def under_pavement(points, top=0.0, reach=1.5, most=SINK_MAX_M):
    """f(x, y, T, z, zx, zy) -> how far a square must go down so that it lies UNDER_KERB_M or more under the surface
    `top` over every point (edge_points, rim_points) in it or within reach of it, at most `most`: a level square on a
    bending street came through the pavement in places, with a wavy edge."""
    import numpy as np
    a, grid = np.array(points, dtype=float).reshape(-1, 3), {}
    for k, (x, y) in enumerate(a[:, :2]):
        grid.setdefault((int(x // 10.0), int(y // 10.0)), []).append(k)

    def down(x, y, T, z, zx, zy):
        r = T / 2 + reach
        near = [k for i in range(int((x - r) // 10.0), int((x + r) // 10.0) + 1)
                for j in range(int((y - r) // 10.0), int((y + r) // 10.0) + 1) for k in grid.get((i, j), ())]
        b = a[near]
        b = b[(np.abs(b[:, 0] - x) <= r) & (np.abs(b[:, 1] - y) <= r)]
        if not len(b):
            return 0.0
        over = z + zx * (b[:, 0] - x) + zy * (b[:, 1] - y) - (b[:, 2] + top - UNDER_KERB_M)
        return float(min(max(over.max(), 0.0), most))
    return down


SPREAD_MIN = 4000      # squares of TILE_M on a map from which their planning is split over processes
SPREAD_S = 600.0       # ... which get this long
_WORK = None


def _work(i):
    return _WORK(i)


def _spread(work, n, many):
    """[work(0), ..., work(n - 1)], over processes if there are many and the system can fork (work reads what is in
    memory already). One process does it all where that fails: the result is the same."""
    global _WORK
    import multiprocessing as mp
    import os
    import warnings
    k = min(os.cpu_count() or 1, 12)
    if many and k > 1 and "fork" in mp.get_all_start_methods() and not mp.current_process().daemon:
        _WORK = work
        try:
            with warnings.catch_warnings():     # Python 3.12 warns of a fork beside CARLA's threads; none is used there
                warnings.simplefilter("ignore", DeprecationWarning)
                with mp.get_context("fork").Pool(k) as pool:
                    return pool.map_async(_work, range(n), chunksize=1).get(SPREAD_S)
        except (OSError, mp.TimeoutError):
            pass
        finally:
            _WORK = None
    return [work(i) for i in range(n)]


def squares(roads, paved, traffic, buildings, lawns, paves, top, water=(), home=lambda g: False, kinds=("driving",),
            level=None, rims=None):
    """[(x, y, T, z, zx, zy)] (OpenDRIVE x, y; z the top's height in the middle, zx and zy its slope): the squares of
    paving. paved: the pavements' polygons; water: more nothing is laid on; traffic: the outlines of the lanes nothing may stand on, of
    the types kinds;
    lawns: polygons that stay green; paves(x, y): is open ground there to be paved; top: a pavement's height over its road;
    home(footprint): a home, with nothing laid under it; level: a list that gets the squares of lawn, as those of paving,
    for the green patches enclosed by it: CARLA's lawn lies some 0.17 m under a pavement, a bed there was a pit; rims: one
    that gets the pieces beside its other edges (verges) as (x, y, "verge"), and as "bare" those beside level that must have none."""
    from shapely.geometry import Point, Polygon, box
    from shapely.ops import unary_union
    from shapely.strtree import STRtree
    built = [g for g in buildings if not g.is_empty]
    if not built:
        return []
    ground = [g for g in list(paved) + list(traffic) if not g.is_empty]
    ground_tree = STRtree(ground) if ground else None

    def taken(x, y):
        p = Point(x, y)
        return ground_tree is not None and any(ground[int(k)].contains(p) for k in ground_tree.query(p))
    edges = edge_points(roads, top=top, taken=taken)
    from . import lawn
    own = lawn.height(roads, top)       # CARLA's, there anyway
    z_at, down = height_of(edges, lawn=own), under_pavement(edges)
    under_road = under_pavement(rim_points(roads, kinds), reach=0.5, most=1e9)
    garden = getattr(paves, "garden", lambda x, y: False)
    core = [g for g in built if home(g)]
    # a row of buildings is one: squares go under its outer edge only
    rows = unary_union([g.buffer(0.5, join_style=2) for g in built if not home(g)]).buffer(-EAVES_M - 0.5, join_style=2)
    core += [g for g in getattr(rows, "geoms", [rows]) if not g.is_empty]

    def layer(geoms):
        geoms = [g for g in geoms if not g.is_empty]
        tree = STRtree(geoms) if geoms else None

        def share(sq):
            """How much of the square the layer covers (0..1)."""
            if tree is None:
                return 0.0, None
            near = [geoms[int(k)].intersection(sq) for k in tree.query(sq)]
            near = [g for g in near if g.area > 0]
            u = unary_union(near) if near else None
            return (u.area / sq.area if u is not None else 0.0), u
        return share
    pits = [g for g in lawns if 0 < g.area <= PIT_MAX_M2]
    pit_tree = STRtree(pits) if pits else None
    in_taken, in_traffic, in_lawn = layer(list(paved) + list(water) + core), layer(traffic), layer(lawns)
    out, left = [], []

    def quarter(x, y, h):
        for a in (-h / 2, h / 2):
            for b in (-h / 2, h / 2):
                lay(x + a, y + b, h)

    def lay(x, y, T, fill=False):
        h = T / 2
        asked = [True] if fill else [paves(x, y)] if T < TILE_MIN_M * 1.5 else [paves(x + a * h / 2, y + b * h / 2)
                                                            for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
        if not any(asked):
            left.append((x, y, T))
            return
        sq = box(x - h, y - h, x + h, y + h)
        first = in_taken(sq)
        if first[0] > 1.0 - OPEN_MIN:
            return
        shares = [first, in_traffic(sq), in_lawn(sq)]
        parts = [u for _, u in shares if u is not None]
        if parts and 1.0 - unary_union(parts).area / sq.area < OPEN_MIN:
            return
        busy, green = shares[1][0] > 1e-3, shares[2][0]
        if not fill and TILE_MIN_M <= T < TILE_MIN_M * 1.5:     # the edge of a garden: finer, not half a square into it
            at = [(x + a * h / 2, y + b * h / 2) for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
            off = [p for p in at if not paves(*p)]
            if off and any(garden(*p) for p in off):
                return quarter(x, y, h)
        if (busy or green > 0.05 or not all(asked)) and h >= TILE_MIN_M:
            return quarter(x, y, h)
        if 0 < green <= 0.95 and not busy and h >= PIT_M and pit_tree is not None and any(
                pits[int(k)].intersection(sq).area > 0.25 for k in pit_tree.query(sq)):
            return quarter(x, y, h)
        if green > LAWN_MAX:
            return
        zs = [z_at(x + a, y + b) for a, b in ((-h, -h), (h, -h), (h, h), (-h, h))]
        if any(z is None for z in zs):
            return
        zx, zy = (zs[1] + zs[2] - zs[0] - zs[3]) / (2 * T), (zs[2] + zs[3] - zs[0] - zs[1]) / (2 * T)
        z = sum(zs) / 4
        if h >= TILE_MIN_M and any(abs((z_at(x + a, y + b) or z) - z - zx * a - zy * b) > FLAT_M for a, b in (
                (-h, -h), (0.0, 0.0), (h, 0.0), (0.0, h), (-h, 0.0), (0.0, -h))):
            return quarter(x, y, h)
        if math.hypot(zx, zy) <= SLOPE_MAX:
            z -= UNDER_KERB_M
            z -= down(x, y, T, z, zx, zy)
            sink = under_road(x, y, T, z, zx, zy) if busy else 0.0
            if sink > SUNK_M and h >= PIT_M:
                return quarter(x, y, h)
            if sink <= UNDER_ROAD_MAX_M:
                out.append((x, y, T, z - sink, zx, zy))

    bounds = [g.bounds for g in built]
    x0, y0 = (math.floor((min(b[k] for b in bounds) - 20.0) / TILE_M) * TILE_M for k in (0, 1))
    x1, y1 = (max(b[k] for b in bounds) + 20.0 for k in (2, 3))
    nx, ny = int((x1 - x0) / TILE_M) + 1, int((y1 - y0) / TILE_M) + 1

    def row(i):
        del out[:], left[:]
        for j in range(ny):
            lay(x0 + (i + 0.5) * TILE_M, y0 + (j + 0.5) * TILE_M, TILE_M)
        return out[:], left[:]
    rows = _spread(row, nx, nx * ny >= SPREAD_MIN)
    out, left = [s for a, _ in rows for s in a], [s for _, b in rows for s in b]
    slabs, lanes = [g for g in paved if not g.is_empty], [g for g in traffic if not g.is_empty]
    if out:                     # holes: a planter's worth of ground in a square that nothing says is green
        whole = unary_union([box(x - T / 2, y - T / 2, x + T / 2, y + T / 2) for x, y, T, *_ in out] + slabs + lanes +
                            built).buffer(0.02, join_style=2)
        holes = [g for q in getattr(whole, "geoms", [whole]) for r in q.interiors for g in [Polygon(r)]
                 if 0.5 < g.area <= HOLE_M2]
        tree, todo = STRtree(holes) if holes else None, left[:]
        for x, y, T in todo if holes else ():
            p = Point(x, y)
            if any(holes[int(k)].contains(p) for k in tree.query(p)) and not garden(x, y):
                lay(x, y, T, fill=True)
    out = without_crumbs(out, built, slabs, lanes)
    if level is not None and out:
        paving = [box(x - T / 2, y - T / 2, x + T / 2, y + T / 2) for x, y, T, *_ in out] + slabs
        rim = STRtree(paving)
        whole = unary_union(paving + lanes + built).buffer(0.02, join_style=2)
        beds = [g for q in getattr(whole, "geoms", [whole]) for r in q.interiors for g in [Polygon(r)] if 0.5 < g.area <= LEVEL_M2]

        def enclosed(g):
            near = [paving[int(k)] for k in rim.query(g.buffer(0.3))]
            return bool(near) and g.exterior.intersection(unary_union(near).buffer(0.1)).length >= LEVEL_RIM * g.exterior.length
        beds = [g for g in beds if enclosed(g)]
        tree = STRtree(beds) if beds else None

        def turf(x, y, T):
            h = T / 2
            sq = box(x - h, y - h, x + h, y + h)
            if not any(beds[int(k)].intersection(sq).area > 0.05 for k in tree.query(sq)):
                return
            zs = [z_at(x + a, y + b) for a, b in ((-h, -h), (h, -h), (h, h), (-h, h))]
            if any(z is None for z in zs):
                return
            zx, zy = (zs[1] + zs[2] - zs[0] - zs[3]) / (2 * T), (zs[2] + zs[3] - zs[0] - zs[1]) / (2 * T)
            z, busy = sum(zs) / 4, in_traffic(sq)[0] > 1e-3
            if h >= TILE_MIN_M and (busy or abs(zs[0] + zs[2] - zs[1] - zs[3]) > 4 * FLAT_M):
                parts = [(x + a, y + b) for a in (-h / 2, h / 2) for b in (-h / 2, h / 2)]
                return [turf(*p, h) for p in parts]
            z -= UNDER_KERB_M + LEVEL_UNDER_M + down(x, y, T, z, zx, zy)
            sink = under_road(x, y, T, z, zx, zy) if busy else 0.0
            if math.hypot(zx, zy) <= SLOPE_MAX and sink <= UNDER_ROAD_MAX_M:
                level.append((x, y, T, z - sink, zx, zy))
        cells = {(i, j) for g in beds for b in [g.bounds] for i in range(int((b[0] - x0) // TILE_M), int((b[2] - x0) // TILE_M) + 1)
                 for j in range(int((b[1] - y0) // TILE_M), int((b[3] - y0) // TILE_M) + 1)}
        for i, j in sorted(cells):
            turf(x0 + (i + 0.5) * TILE_M, y0 + (j + 0.5) * TILE_M, TILE_M)
    for _ in range(3):          # each leaves a little less; none over 5 cm after three on the maps tried
        out = eased(out)[0]
    if level:
        # a hole in the paving that nothing says is green is paved too, by squares reaching under what is around it only
        def green(g):
            p = g.representative_point()
            return in_lawn(g)[0] > 0.05 or garden(p.x, p.y) or not paves(p.x, p.y)
        green, shut, turfs, fill = [green(g) for g in beds], layer(paving + lanes + built + [g.buffer(0.03) for g in beds]), [], []

        def sort(s):
            x, y, T, z, zx, zy = s
            h = T / 2
            sq = box(x - h, y - h, x + h, y + h)
            here = {green[int(k)] for k in tree.query(sq) if beds[int(k)].intersection(sq).area > 0.02}
            if here == {True} or not here and T < TILE_M:
                return turfs.append(s) if here else None
            if False in here and True not in here and h < TILE_MIN_M and shut(sq)[0] > 0.99:
                zs = [z_at(x + a, y + b) for a, b in ((-h, -h), (h, -h), (h, h), (-h, h))]      # small, at paving's own height
                zx, zy = (zs[1] + zs[2] - zs[0] - zs[3]) / (2 * T), (zs[2] + zs[3] - zs[0] - zs[1]) / (2 * T)
                if h < PIT_M or abs(zs[0] + zs[2] - zs[1] - zs[3]) < 2 * FLAT_M:
                    z = sum(zs) / 4 - UNDER_KERB_M - FILL_UNDER_M
                    z -= down(x, y, T, z, zx, zy)
                    return fill.append((x, y, T, z - (under_road(x, y, T, z, zx, zy) if in_traffic(sq)[0] > 1e-3 else 0.0), zx, zy))
            if h < PIT_M:
                return turfs.append(s)
            for a in (-h / 2, h / 2):
                for b in (-h / 2, h / 2):
                    sort((x + a, y + b, h, z + zx * a + zy * b, zx, zy))
        for s in level:
            sort(s)
        level[:] = turfs
        if fill:
            out = out + fill
            for _ in range(2):
                out = eased(out)[0]
        for _ in range(2):
            level[:] = eased(level)[0]
        level[:] = eased(out, level)[1]

        def low(s):
            """Is CARLA's own lawn anywhere under this square of lawn? Else it is what is seen there."""
            x, y, T, z, zx, zy = s
            o = [k * PIT_M - T / 2 for k in range(int(T / PIT_M) + 1)]
            return any(zl is None or z + zx * a + zy * b - zl > TURF_GAP_M for a in o for b in o for zl in [own(x + a, y + b)])
        level[:] = [s for s in level if own is None or low(s)]
    if rims is not None:
        wet = layer(list(water))

        def over(squares):
            """f(piece): would lawn level with the squares it touches come through a lane there?"""
            boxes = [box(x - T / 2, y - T / 2, x + T / 2, y + T / 2) for x, y, T, *_ in squares]
            tree = STRtree(boxes) if boxes else None

            def f(sq):
                if tree is None or in_traffic(sq)[0] <= 0.0:
                    return False
                tops = [z + zx * (u - x) + zy * (v - y) for k in tree.query(sq) for x, y, _, z, zx, zy in [squares[int(k)]]
                        for b in [boxes[int(k)].intersection(sq).bounds] if b for u in b[::2] for v in b[1::2]]
                return bool(tops) and under_road(*sq.centroid.coords[0], PIT_M, max(tops), 0.0, 0.0) > TURF_GAP_M
            return f
        paving, turf = over(out), over(level or ())
        rims[:] = [(x, y, "verge") for x, y in verges(out, level or (), lambda sq: wet(sq)[0] > 0.0 or paving(sq))] + \
            [(x, y, "bare") for x, y in verges(level or (), (), lambda sq: not turf(sq))]
    return out


def eased(sqs, lawn=()):
    """The squares (squares) with those standing over STEP_M above a neighbour sloped down to it, at RAMP: beside the
    end of a pavement a square under the street's edge sinks to the road, its neighbour stayed a kerb's height up.
    lawn: squares of lawn level with them: these are sloped down to them then, the squares left as they are.
    Gives (squares, lawn)."""
    import numpy as np
    from shapely import STRtree, box
    n_paved, sqs = len(sqs), list(sqs) + list(lawn)
    if len(sqs) < 2:
        return sqs[:n_paved], sqs[n_paved:]
    a = np.array(sqs, dtype=float)
    h = a[:, 2] / 2
    x0, y0, x1, y1 = a[:, 0] - h, a[:, 1] - h, a[:, 0] + h, a[:, 1] + h
    boxes = box(x0, y0, x1, y1)
    i, j = STRtree(boxes).query(boxes, predicate="intersects")
    lo = np.stack([np.maximum(x0[i], x0[j]), np.maximum(y0[i], y0[j])])
    hi = np.stack([np.minimum(x1[i], x1[j]), np.minimum(y1[i], y1[j])])
    side = (i != j) & (j < n_paved) & ((hi - lo).max(0) > 0.1)      # lawn sinks under a street unseen
    i, j, lo, hi = i[side], j[side], lo[:, side], hi[:, side]

    def z(k, x, y):
        return a[k, 3] + a[k, 4] * (x - a[k, 0]) + a[k, 5] * (y - a[k, 1])
    # the edges in common, in pieces of STEP_PIECE_M, each with its step
    n = np.maximum(1, np.ceil((hi - lo).max(0) / STEP_PIECE_M - 1e-6)).astype(int)
    e = np.repeat(np.arange(len(i)), n)
    f = (np.arange(len(e)) - np.repeat(np.cumsum(n) - n, n)) / n[e]
    p0, d = lo[:, e] + (hi - lo)[:, e] * f, (hi - lo)[:, e] / n[e]
    mid, low = p0 + d / 2, j[e]
    step = z(i[e], *mid) - z(low, *mid)
    on = (step > STEP_M) & (step <= STEP_MAX_M)
    if not on.any():
        return sqs[:n_paved], sqs[n_paved:]
    p0, p1, mid, low, step = p0[:, on], (p0 + d)[:, on], mid[:, on], low[on], step[on]
    below = z(low, *mid)
    reach = step / RAMP
    q, m = STRtree(box(p0[0] - reach, p0[1] - reach, p1[0] + reach, p1[1] + reach)).query(boxes, predicate="intersects")
    own = z(q, *mid[:, m]) - below[m] > step[m] / 2        # it lies on the upper side of that step
    near = {}
    for k, v in zip(q[own].tolist(), m[own].tolist()):
        near.setdefault(k, []).append(v)
    out = []

    def fit(x, y, T, z0, zx, zy, v):
        t = T / 2       # corners, sides, middle, and where each piece is nearest
        px = np.concatenate([x + t * np.array([-1, 1, 1, -1, 0, 0, 1, 0, -1]), np.clip(mid[0, v], x - t, x + t)])
        py = np.concatenate([y + t * np.array([-1, -1, 1, 1, 0, -1, 0, 1, 0]), np.clip(mid[1, v], y - t, y + t)])
        far = np.hypot(px[:, None] - np.clip(px[:, None], p0[0, v], p1[0, v]), py[:, None] - np.clip(py[:, None], p0[1, v], p1[1, v]))
        down = np.maximum(step[v] - RAMP * far, 0.0).max(1)
        if down.max() <= EVEN_M:
            out.append((x, y, T, z0, zx, zy))
            return
        c = (z0 + zx * (px - x) + zy * (py - y) - down)
        sq = (x, y, T, float(c[:4].mean()), float(c[1] + c[2] - c[0] - c[3]) / (2 * T), float(c[2] + c[3] - c[0] - c[1]) / (2 * T))
        if t < PIT_M or np.abs(sq[3] + sq[4] * (px - x) + sq[5] * (py - y) - c).max() <= EVEN_M:
            out.append(sq)
            return
        for u in (-t / 2, t / 2):
            for w in (-t / 2, t / 2):
                fit(x + u, y + w, t, z0 + zx * u + zy * w, zx, zy, v)
    paved = None
    for k, sq in enumerate(sqs):
        if k == n_paved:
            paved = len(out)
        if k in near and (k >= n_paved or n_paved == len(sqs)):
            fit(*sq, np.array(near[k]))
        else:
            out.append(sq)
    paved = len(out) if paved is None else paved
    return out[:paved], out[paved:]


def verges(sqs, turf, busy):
    """The middles [(x, y)] of the pieces PIT_M wide along the edges of the squares of paving where CARLA's lawn may go up to
    them (lawn_meshes): not on the squares, on level lawn turf, or where busy(square) says something else lies."""
    import numpy as np
    from shapely.geometry import box
    if not sqs:
        return []

    def cells(squares):
        a, out = np.array([s[:3] for s in squares], dtype=float).reshape(-1, 3), []
        for T in np.unique(a[:, 2]):
            b, n = a[a[:, 2] == T], max(1, round(T / PIT_M))
            i, j = (np.rint((b[:, k] - T / 2) / PIT_M).astype(np.int64)[:, None, None] for k in (0, 1))
            u = np.arange(n)
            out.append(np.stack(np.broadcast_arrays(i + u[:, None], j + u), -1).reshape(-1, 2))
        return np.concatenate(out) if out else np.zeros((0, 2), np.int64)
    key = lambda c: c[:, 0] * 10 ** 7 + c[:, 1]     # noqa: E731
    paved, done = cells(sqs), cells(turf)
    round_ = np.unique(np.concatenate([paved + (a, b) for a in (-1, 0, 1) for b in (-1, 0, 1)]), axis=0)
    ring = round_[~np.isin(key(round_), np.concatenate([key(paved), key(done)]))]
    mid = ((ring + 0.5) * PIT_M).tolist()
    return [(x, y) for x, y in mid if not busy(box(x - PIT_M / 2, y - PIT_M / 2, x + PIT_M / 2, y + PIT_M / 2))]


def _raised(turf, own=None, paving=(), rims=(), bare=()):
    """lawn_meshes' pieces {corner: its four corners} and their corners' heights {(x, y): z}, x and y in mm."""
    z_of, quads, d = {}, {}, round(PIT_M * 1000)

    def corners(x, y):
        return (x, y), (x, y + d), (x + d, y + d), (x + d, y)

    def heights(squares, only=None):
        got, cells = {}, []
        for x, y, T, z, zx, zy, *_ in squares:
            n = max(1, round(T / PIT_M))
            at = [(k / n - 0.5) * T for k in range(n + 1)]
            if only is None:
                x1, y1 = round((x - T / 2) * 1000), round((y - T / 2) * 1000)
                cells += [(x1 + i * d, y1 + j * d) for i in range(n) for j in range(n)]
            for a in at:
                for b in at if only is None or abs(abs(a) - T / 2) < 0.01 else (at[0], at[-1]):
                    p = (round((x + a) * 1000), round((y + b) * 1000))
                    if only is None or p in only:
                        got[p] = min(got.get(p, math.inf), z + zx * a + zy * b)
        return got, cells
    z_of, cells = heights(turf)
    if z_of and len(paving):        # it reaches under the paving round it: on slopes it lay up to 2 cm over that (Eindhoven)
        import numpy as np
        from shapely import STRtree, box, points
        a, at, low = np.array([s[:6] for s in paving], dtype=float), np.array(list(z_of)) / 1000.0, np.full(len(z_of), np.inf)
        r = a[:, 2] / 2
        i, k = STRtree(box(a[:, 0] - r, a[:, 1] - r, a[:, 0] + r, a[:, 1] + r)).query(points(at), predicate="intersects")
        np.minimum.at(low, i, a[k, 3] + a[k, 4] * (at[i, 0] - a[k, 0]) + a[k, 5] * (at[i, 1] - a[k, 1]) - VERGE_LIP_M)
        z_of = {p: min(z, t) for (p, z), t in zip(z_of.items(), low.tolist())}
    quads = {c: corners(*c) for c in cells}
    def piece(x, y):
        return round((x - PIT_M / 2) * 1000), round((y - PIT_M / 2) * 1000)
    rim, bare = {}, {piece(*c) for c in bare}
    for x, y in quads:
        for a in (x - d, x, x + d):
            for b in (y - d, y, y + d):
                if (a, b) not in quads and (a, b) not in bare:
                    rim[a, b] = corners(a, b)
    verge = {c: corners(*c) for p in rims for c in [piece(*p)]}
    beside, _ = heights(paving, {p for q in verge.values() for p in q})
    for p, z in beside.items():
        z_of.setdefault(p, z - VERGE_LIP_M)
    rim.update(verge)
    low = {}
    for q in rim.values():
        z = min(z_of[p] for p in q if p in z_of) - TURF_RIM_M
        for p in q:
            if p not in z_of:
                low[p] = min(low.get(p, z), z)
    for p, z in low.items():
        under = own(p[0] / 1000, p[1] / 1000) if own else None
        z_of[p] = z if under is None else min(z, max(under - TURF_GAP_M, z - TURF_RIM_MAX_M))
    quads.update(rim)
    return quads, z_of


def over_lanes(roads, kinds, *lawn):
    """The middles [(x, y)] of the pieces of raised lawn (lawn_meshes' arguments, CARLA x, y) that come within LANE_CLEAR_M
    under the surface of a lane of `kinds`, or over it: green edges stood up to 7 cm over the lanes (Eindhoven, 2026-12-27)."""
    import numpy as np
    from shapely import STRtree, box, points
    from shapely.geometry import Polygon
    from .odroutline import lane_outlines
    quads, z_of = _raised(*lawn)
    lanes = [g for r in roads for ring in lane_outlines(r, kinds, step=0.5) if len(ring) >= 3
             for g in [Polygon([(x, -y) for x, y in ring]).buffer(0)] if not g.is_empty]
    if not quads or not lanes:
        return []
    tree, k = STRtree(lanes), np.array(sorted(quads))
    k = k[np.unique(tree.query(box(*(k / 1000.0).T, *(k / 1000.0 + PIT_M).T), predicate="intersects")[0])]
    if not len(k):
        return []
    n = 6       # points from edge to edge of a piece: a lane may touch no more than its corner
    v, u = (g.ravel() for g in np.meshgrid(*[np.arange(n) / (n - 1.0)] * 2))
    a, b, c, e = (np.array([z_of[quads[tuple(q)][m]] for q in k.tolist()])[:, None] for m in range(4))
    z = np.where(v >= u, a + v * (b - a) + u * (c - b), a + u * (e - a) + v * (c - e)).ravel()    # its two triangles
    x, y = (k[:, :1] / 1000.0 + u * PIT_M).ravel(), (k[:, 1:] / 1000.0 + v * PIT_M).ravel()
    at = np.unique(tree.query(points(x, y), predicate="intersects")[0])
    road = np.array(rim_points(roads, kinds))
    i, j = STRtree(points(road[:, 0], -road[:, 1])).query(points(x[at], y[at]), predicate="dwithin", distance=0.75)
    low = np.full(len(at), np.inf)
    np.minimum.at(low, i, road[j, 2])
    bad = np.unique(at[z[at] > low - LANE_CLEAR_M] // (n * n))
    return [(q[0] / 1000 + PIT_M / 2, q[1] / 1000 + PIT_M / 2) for q in k[bad].tolist()]


def lawn_meshes(turf, own=None, paving=(), rims=(), bare=(), off=()):
    """The squares of level lawn (CARLA x, y) as meshes [(vertices, triangles)] for World.spawn_custom_mesh, which gives
    them the material and scale of CARLA's own lawn: where that one lies higher it is simply seen, without a seam. One
    surface, its points PIT_M apart, each as low as the lowest square there, with a rim going down TURF_RIM_M and
    under CARLA's own lawn (own(x, y): its height or None): it ends in that or under the paving, not in a dark step. The
    same rim goes up to the edges of the squares of paving in the open (rims: verges), whose dark sides showed all along
    (5 to 10 cm, Burlington); none at bare, where a lane lies lower, and no piece at off (over_lanes). Tiles of grass (Town03's)
    looked flat and artificially green beside the lawn, with black lines between them (New York, 2026-12-27)."""
    quads, z_of = _raised(turf, own, paving, rims, bare)
    for x, y in off:
        quads.pop((round((x - PIT_M / 2) * 1000), round((y - PIT_M / 2) * 1000)), None)
    cells = {}
    for (x, y), q in sorted(quads.items()):
        cells.setdefault((x // (TURF_CELL_M * 1000), y // (TURF_CELL_M * 1000)), []).append(q)
    out = []
    for qs in cells.values():
        index, tris = {}, []
        for q in qs:
            a, b, c, d_ = (index.setdefault(p, len(index)) for p in q)
            tris += [a, b, c, a, c, d_]         # Unreal's front face: seen from above
        out.append(([v for p in index for v in (p[0] / 1000, p[1] / 1000, round(z_of[p], 3))], tris))
    return out


def _within(sqs, inside, roads=()):
    """The ground under the squares, at least `inside` from the open. Beside a road (polygons, CARLA x, y) is not: with
    that edge left out too, CARLA's lawn came through in strips and patches along the roads (Burlington, 2026-12-27)."""
    import numpy as np
    from shapely import STRtree, box, get_dimensions, get_parts, multipolygons, unary_union
    a = np.array([s[:3] for s in sqs], dtype=float)
    own = unary_union(box(a[:, 0] - a[:, 2] / 2, a[:, 1] - a[:, 2] / 2, a[:, 0] + a[:, 2] / 2, a[:, 1] + a[:, 2] / 2))
    whole, roads = own, [g for g in roads if not g.is_empty]
    if roads:
        near = np.unique(STRtree(roads).query(own.buffer(0.1), predicate="intersects"))
        whole = unary_union([own, *(roads[int(k)] for k in near)])
    got = whole.buffer(0.02, join_style=2).buffer(-inside - 0.02, join_style=2)
    if not roads:
        return got
    # polygons only: with the lines and points where two edges just touch it is a collection, which shapely tests point by
    # point against every part (Delft's first load took 43 minutes, 2026-12-30)
    parts = get_parts(got.intersection(own))
    return multipolygons(parts[get_dimensions(parts) == 2])


def bodies(sqs, dip=DIP_M, inside=DIP_IN_M, roads=(), within=None):
    """The squares (squares, but CARLA x, y) as bodies for placement.water_userdata: the terrain under them, from
    `inside` (a step of the lawn's grid) their edge (_within, unless given), goes `dip` under the lowest square of each
    block of BLOCK_M."""
    from shapely.geometry import box
    from .placement import TERRAIN_WATER_M
    if not sqs:
        return []
    inner = _within(sqs, inside, roads) if within is None else within
    low = {}
    for x, y, T, z, zx, zy in sqs:
        k, z = (int(x // BLOCK_M), int(y // BLOCK_M)), z - (abs(zx) + abs(zy)) * T / 2
        low[k] = min(low.get(k, z), z)
    parts = [g for g in getattr(inner, "geoms", [inner]) if not g.is_empty]
    out = []
    for (i, j), z in sorted(low.items()):
        cell = box(i * BLOCK_M, j * BLOCK_M, (i + 1) * BLOCK_M, (j + 1) * BLOCK_M)
        rings = []
        for g in parts:
            if g.intersects(cell):
                c = g.intersection(cell)
                for q in getattr(c, "geoms", [c]):
                    if q.geom_type == "Polygon" and q.area > 1.0:
                        rings += [[(x, y) for x, y in r.coords[:-1]] for r in (q.exterior, *q.interiors)]
        if rings:
            out.append({"level": z + TERRAIN_WATER_M - dip, "rings": rings})
    return out


APRON_M = 0.01         # the lawn goes this far under the paving where it would reach it ...
APRON_STEP_M = 0.02    # ... in levels this far apart
APRON_SURE_M = (0.04, 0.02)     # ... or might: lawn.height is right to this, within 10 m of a road and elsewhere
APRON_PIECE_M = 1.25   # ... looked at in points this far apart on the paving


def _settled(sqs, lawn, within=None):
    """The lawn's grid (lawn.height) under the squares of paving (CARLA x, y), its points lowered as far as they may be
    so that no triangle comes through: (h, own, free, k, u, tri, share, top). h: the points' heights then; own: as they
    were, with what the sum may be out by; free: those the server lowers (not under a road or a junction's fill, nor in the dip);
    k, tri, share, top: points all over the squares, each with its square, the lawn's triangle over it, its corners'
    shares and the height the lawn must stay under."""
    import numpy as np
    from shapely import contains_xy, prepare
    a, step, at = np.array([q[:6] for q in sqs], dtype=float), lawn.step, (lawn.x0, lawn.y0)
    ny, nx = lawn.grid.shape
    at_x, at_y = at[0] + np.arange(nx) * step, at[1] + np.arange(ny) * step
    inner = _within(sqs, step) if within is None else within      # the dip's own
    prepare(inner)
    held = lawn.paved.ravel()
    deep = contains_xy(inner, *(v.ravel() for v in np.meshgrid(at_x, at_y))) & ~held
    own = (lawn.grid + np.where(lawn.by_road, *APRON_SURE_M)).ravel()
    h, free = np.where(deep, own - DIP_M, own), ~held & ~deep
    which, tri, share, top = [], [], [], []
    for T in np.unique(a[:, 2]):            # points all over the squares, the lawn's triangle over each and its shares
        of = np.flatnonzero(a[:, 2] == T)
        b, n = a[of], math.ceil(T / APRON_PIECE_M)
        o = (np.arange(n + 1) / n - 0.5) * (T - 0.02)
        dx, dy = (v.ravel()[None] for v in np.meshgrid(o, o))
        u, v = (b[:, :1] + dx - at[0]) / step, (b[:, 1:2] + dy - at[1]) / step
        z = (b[:, 3:4] + b[:, 4:5] * dx + b[:, 5:6] * dy - APRON_M).ravel()
        i, j = np.floor(u).astype(int).ravel(), np.floor(v).astype(int).ravel()
        on = (i >= 0) & (j >= 0) & (i < nx - 1) & (j < ny - 1)
        i, j, u, v, z = i[on], j[on], (u.ravel() - np.floor(u).ravel())[on], (v.ravel() - np.floor(v).ravel())[on], z[on]
        c = j * nx + i
        which.append(np.repeat(of, dx.size)[on])
        tri.append(np.stack([c, np.where(u >= v, c + 1, c + nx), c + nx + 1]))
        share.append(np.stack([1 - np.maximum(u, v), np.abs(u - v), np.minimum(u, v)]))
        top.append(z)
    which, tri, share, top = np.concatenate(which), np.concatenate(tri, 1), np.concatenate(share, 1), np.concatenate(top)
    some = (h[tri] * share).sum(0) > top - 1.0
    which, tri, share, top = which[some], tri[:, some], share[:, some], top[some]
    # none goes under the lowest paving its triangles touch; a triangle still too high then has a point under a road, which
    # the server leaves (raised)
    floor = np.full(len(h), np.inf)
    np.minimum.at(floor, tri.ravel(), np.where(share > 1e-6, top, np.inf).ravel())
    floor = np.where(free, np.minimum(floor, h), h)
    move = share * free[tri]
    move /= np.maximum((move ** 2).sum(0), 1e-3)
    for _ in range(60):
        over = (h[tri] * share).sum(0) - top
        up = (over > 0.002) & free[tri].any(0)
        if not up.any():
            break
        down = np.zeros(len(h))
        np.maximum.at(down, tri[:, up].ravel(), (move[:, up] * (over[up] + 0.002)).ravel())
        h = np.maximum(h - down, floor)
    return h, own, free, which, tri, share, top


RAISED_MAX_M = 0.04     # paving goes up by at most this over a lawn the server leaves ...
RAISED_OVER_M = 0.01    # ... to this over it, and stays this far under a lane or a pavement's top beside it
RAISED_SLOPE = 0.025    # ... falling off to its old height, and to that room beside a kerb, no steeper than this ...
RAISED_FIT_M = 0.004    # ... in pieces that follow it this closely, or as small as half a PIT_M
RAISED_GRID_M = 0.3125  # ... worked out in points this far apart


def _slopes(k, v, wide, fall):
    """Values v > 0 at the points k (row * wide + column) of a grid, spread around them, less fall for each point on:
    (points, sorted, and their values), the highest where several reach."""
    import numpy as np
    way = [(a * wide + b, math.hypot(a, b) * fall) for a in (-1, 0, 1) for b in (-1, 0, 1)]
    for _ in range(100):
        n, total = len(k), v.sum()
        k, v = np.concatenate([k + a for a, _ in way]), np.concatenate([v - b for _, b in way])
        k, v = k[v > 0], v[v > 0]
        o = np.lexsort((-v, k))
        o = o[np.r_[True, np.diff(k[o]) != 0]] if len(o) else o
        k, v = k[o], v[o]
        if len(k) == n and v.sum() - total < 1e-9:
            break
    return k, v


def raised(sqs, roads, kerb, kinds, cover, lawn=None, within=None):
    """The squares of paving (CARLA x, y), those the lawn comes through in sight (not under one of the polygons cover:
    pavements, lanes) and those beside them divided, their pieces tilted to lie RAISED_OVER_M over it. The server never
    lowers a point of its lawn under a lane, a pavement or a junction's fill (lawn.paved), and its triangles, 2.5 to 5 m
    wide, reach out of there over the paving: patches of grass of up to 14 m2 at street corners (New York, 2026-12-27).
    The rise is one surface over all of them, at most RAISED_MAX_M high and RAISED_SLOPE steep, so what lies side by side
    goes up together; a lawn higher than that stays in sight."""
    import numpy as np
    from shapely import STRtree, box, points
    if not sqs or lawn is None:
        return sqs
    h, own, free, k, tri, share, top = _settled(sqs, lawn, within)
    h = lawn.pressed(np.where(free & (h < own - 1e-6), h, np.minimum(h, lawn.grid.ravel())))    # as it will be, not as it might
    k = np.unique(k[(h[tri] * share).sum(0) > top + APRON_M - EVEN_M])       # squares it may come through
    if not len(k):
        return sqs
    ny, nx = lawn.grid.shape
    a, g = np.array([q[:6] for q in sqs], dtype=float), RAISED_GRID_M
    r = a[:, 2] / 2
    x0, y0 = (a[:, 0] - r).min() - 10.0, (a[:, 1] - r).min() - 10.0
    wide = int(((a[:, 0] + r).max() + 10.0 - x0) / g) + 2
    tree = STRtree(box(a[:, 0] - r, a[:, 1] - r, a[:, 0] + r, a[:, 1] + r))

    def spot(c):
        return x0 + (c % wide) * g, y0 + (c // wide) * g

    def tops(c):
        """The paving's height at these points of the fine grid, the highest square's; -inf beside it."""
        x, y = spot(c)
        n, q = tree.query(points(x, y), predicate="intersects")
        z = np.full(len(c), -np.inf)
        np.maximum.at(z, n, a[q, 3] + a[q, 4] * (x[n] - a[q, 0]) + a[q, 5] * (y[n] - a[q, 1]))
        return z
    near = []
    for q in k:
        x, y, t = a[q, :3]
        i, j = (np.arange(math.ceil((v - t / 2 - v0) / g), math.floor((v + t / 2 - v0) / g) + 1) for v, v0 in ((x, x0), (y, y0)))
        near.append((j[:, None] * wide + i[None]).ravel())
    c = np.unique(np.concatenate(near))
    x, y = spot(c)
    u, v = (x - lawn.x0) / lawn.step, (y - lawn.y0) / lawn.step
    i, j = np.floor(u).astype(int).clip(0, nx - 2), np.floor(v).astype(int).clip(0, ny - 2)
    u, v, q = u - i, v - j, j * nx + i
    over = ((1 - np.maximum(u, v)) * h[q] + np.abs(u - v) * np.where(u >= v, h[q + 1], h[q + nx]) + np.minimum(u, v) * h[q + nx + 1]
            - tops(c))
    n = np.flatnonzero((over > 0) & (over < np.inf))
    cover = STRtree([o for o in cover if not o.is_empty])
    seen = np.ones(len(n), bool)
    seen[np.unique(cover.query(points(x[n], y[n]), predicate="within")[0])] = False
    n = n[seen]
    if not len(n):
        return sqs
    fall = RAISED_SLOPE * g
    c, up = _slopes(c[n], np.minimum(over[n] + RAISED_OVER_M, RAISED_MAX_M), wide, fall)
    # the room under the kerbs and lanes beside it
    beside = np.concatenate([np.array(edge_points(roads, step=1.0, top=kerb), dtype=float).reshape(-1, 3),
                             np.array(rim_points(roads, kinds), dtype=float).reshape(-1, 3)]) * (1.0, -1.0, 1.0)
    n, q = STRtree(points(beside[:, 0], beside[:, 1])).query(points(*spot(c)), predicate="dwithin", distance=0.75)
    room = np.full(len(c), np.inf)
    np.minimum.at(room, n, beside[q, 2] - RAISED_OVER_M - tops(c)[n])
    n = np.flatnonzero(room < RAISED_MAX_M)
    held, less = _slopes(c[n], RAISED_MAX_M - np.maximum(room[n], 0.0), wide, fall)
    if len(held):
        n = np.searchsorted(held, c).clip(0, len(held) - 1)
        up = np.minimum(up, RAISED_MAX_M - np.where(held[n] == c, less[n], 0.0))

    def rise(x, y):
        u, v = (x - x0) / g, (y - y0) / g
        i, j = np.floor(u).astype(int), np.floor(v).astype(int)
        u, v, out = u - i, v - j, 0.0
        for b, d, w in ((0, 0, (1 - u) * (1 - v)), (1, 0, u * (1 - v)), (0, 1, (1 - u) * v), (1, 1, u * v)):
            q = (j + d) * wide + i + b
            n = np.searchsorted(c, q).clip(0, len(c) - 1)
            out = out + w * np.where(c[n] == q, up[n], 0.0)
        return out
    whole = np.unique(tree.query(points(*(v[up > 0] for v in spot(c))), predicate="intersects")[1])
    o = np.arange(9) / 8.0 - 0.5
    dx, dy = (v.ravel()[None] for v in np.meshgrid(o, o))
    square, out, a = (dx ** 2).sum(), [], a[whole]
    while len(a):
        T = a[:, 2]
        z = rise(a[:, :1] + dx * a[:, 2:3], a[:, 1:2] + dy * a[:, 2:3])
        m, gx, gy = z.mean(1), (z * dx).sum(1) / square, (z * dy).sum(1) / square
        flat = z.max(1) < 1e-4
        fits = flat | (np.abs(m[:, None] + gx[:, None] * dx + gy[:, None] * dy - z).max(1) <= RAISED_FIT_M) & (T <= TILE_MIN_M) | (T < PIT_M)
        m, gx, gy = (np.where(flat, 0.0, v)[fits] for v in (m, gx, gy))
        b = a[fits]
        out.append(np.c_[b[:, :3], b[:, 3] + m, b[:, 4] + gx / b[:, 2], b[:, 5] + gy / b[:, 2]])
        b, parts = a[~fits], []
        for p in (-0.25, 0.25):
            for q in (-0.25, 0.25):
                e = b[:, 2]
                parts.append(np.c_[b[:, 0] + p * e, b[:, 1] + q * e, e / 2, b[:, 3] + p * e * b[:, 4] + q * e * b[:, 5], b[:, 4:6]])
        a = np.concatenate(parts)
    whole = set(whole.tolist())
    return [q for n, q in enumerate(sqs) if n not in whole] + [tuple(q) for q in np.concatenate(out).tolist()]


def apron(sqs, lawn, within=None):
    """The edges of the squares of paving (CARLA x, y) as more such bodies. The dip (bodies) keeps a step of the lawn's
    grid (lawn.height) away from the edges, and there a lawn higher than the paving came through it (roadside126 in
    Eindhoven, 2026-12-26). The points of the grid whose triangles would reach the paving are lowered, together and no
    further than that takes: the lawn's points lie 2.5 to 5 m apart, and each one lowered opens the paving's edge
    beside it too (at the lowest square near them the lawn lay 0.3 m down beside a slope, Burlington)."""
    import numpy as np
    from shapely import box, unary_union
    from .placement import TERRAIN_WATER_M
    if not sqs or lawn is None:
        return []
    h, own, free, *_ = _settled(sqs, lawn, within)
    nx, step = lawn.grid.shape[1], lawn.step
    k = np.flatnonzero(free & (h < own - 1e-6))
    levels = {}
    for *c, q in zip((lawn.x0 + (k % nx) * step).tolist(), (lawn.y0 + (k // nx) * step).tolist(),
                     np.floor(h[k] / APRON_STEP_M).astype(int).tolist()):
        levels.setdefault(q, []).append(c)
    out, h = [], step / 2
    for k, c in sorted(levels.items()):
        x, y = np.array(c).T
        g = unary_union(box(x - h, y - h, x + h, y + h), grid_size=0.01)
        rings = [[(x, y) for x, y in r.coords[:-1]] for q in getattr(g, "geoms", [g]) for r in (q.exterior, *q.interiors)]
        out.append({"level": k * APRON_STEP_M + TERRAIN_WATER_M, "rings": rings})
    return out


def lawn_under(paving, text, kerb):
    """(lawn.height with .pressed (lawn.pressing), the ground its dip may take) under squares of paving on the map with this
    OpenDRIVE text; (None, None) without either."""
    from . import lawn
    own, streets = _ground(text, kerb, lawn.height) if paving else (None, ())
    if own is None:
        return None, None
    # the raised lawn (verges) is PIT_M wide along the edges in the open, so a point of the grid that near may be lowered
    return own, _within(paving, own.step - PIT_M, streets)


@functools.lru_cache(maxsize=1)
def _ground(text, kerb, height):
    """(lawn.height with .pressed, None without roads; its roads' outlines) of a map: a plan asks for them three times."""
    from . import lawn
    from shapely.geometry import Polygon
    from .odroutline import lane_outlines, parse
    roads = parse(text)[0]
    own = height(roads, kerb) if roads else None
    if own is None:
        return None, ()
    done = []

    def pressed(h):
        if not done:
            done.append(lawn.pressing(own, roads, kerb))
        return done[0](h)
    own.pressed = pressed
    return own, [Polygon([(x, -y) for x, y in ring]).buffer(0) for r in roads
                 for ring in lane_outlines(r, lawn.SURFACES, step=2.0) if len(ring) >= 3]


CHECKS, CHECK_M, CHECK_SHARE = 400, 0.03, 0.8     # right to 3 cm: 85 to 96 % on four maps, 61 to 73 % with the grid 0.9 m off


def checks(low, lawn):
    """[(x, y, z)]: up to CHECKS of the lawn's points lowered by the bodies low beside one that is not, and the height the server
    must then have there, if its grid lies where lawn (lawn.height) has it (pavements.check_lawn)."""
    import numpy as np
    from shapely import contains_xy, polygons, prepare
    from .placement import TERRAIN_WATER_M
    ny, nx = lawn.grid.shape
    x, y, h = lawn.x0 + np.arange(nx) * lawn.step, lawn.y0 + np.arange(ny) * lawn.step, lawn.grid.copy()
    for b in low:
        rings = [np.array(r) for r in b["rings"]]
        p = np.concatenate(rings)
        i0, i1 = np.searchsorted(x, (p[:, 0].min(), p[:, 0].max()))
        j0, j1 = np.searchsorted(y, (p[:, 1].min(), p[:, 1].max()))
        if i1 <= i0 or j1 <= j0:
            continue
        inside = np.zeros((j1 - j0, i1 - i0), bool)
        for r in rings:
            a0, a1 = np.searchsorted(x, (r[:, 0].min(), r[:, 0].max()))
            b0, b1 = np.searchsorted(y, (r[:, 1].min(), r[:, 1].max()))
            if a1 > a0 and b1 > b0:
                g = polygons(r)
                prepare(g)
                inside[b0 - j0:b1 - j0, a0 - i0:a1 - i0] ^= contains_xy(g, *np.meshgrid(x[a0:a1], y[b0:b1]))
        part = h[j0:j1, i0:i1]
        part[inside] = np.minimum(part[inside], b["level"] - TERRAIN_WATER_M)
    down = ~lawn.paved & (h < lawn.grid - 0.1)
    calm = np.zeros_like(down)
    still = ~lawn.paved & (h >= lawn.grid)
    for a in (-1, 0, 1):
        for b in (-1, 0, 1):
            calm |= np.roll(still, (a, b), (0, 1))
    j, i = np.nonzero(down & calm)
    k = np.linspace(0, len(i) - 1, min(CHECKS, len(i))).astype(int)
    return list(zip(x[i[k]].tolist(), y[j[k]].tolist(), h[j[k], i[k]].tolist()))


def lowered(sqs, text, kerb, known=True, check=None):
    """All bodies the server lowers its lawn by for these squares (CARLA x, y): text the map's OpenDRIVE, kerb its
    pavements' height over the road. known: False where its grid lies elsewhere than worked out (pavements.check_lawn):
    only what needs no grid, the dip under the paving. check: a list that gets checks()."""
    paving = [s for s in sqs if len(s) == 6]
    own, within = lawn_under(paving, text, kerb)
    if own is None:
        return []
    out = bodies(paving, within=within)
    if known:
        out += apron(paving, own, within)
        if check is not None:
            check += checks(out, own)
    return out


def items(sqs, mesh):
    """The squares (CARLA x, y) as scenery.json items of the paving cube, mesh its index: tilted with the ground, the
    cube's middle half its side under its top along the tilted normal."""
    out = []
    for x, y, T, z, zx, zy in sqs:
        h = T / 2
        out.append([mesh, round(x + zx * h, 2), round(y + zy * h, 2), round(z - h, 3), 0.0, T, "ground",
                    [round(math.degrees(math.atan(zx)), 3), round(-math.degrees(math.atan(zy)), 3)], [x, y]])
    return out
