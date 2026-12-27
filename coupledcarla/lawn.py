"""The height of CARLA 1.0's own lawn on a generated map, worked out before there is a server.

AOpenDriveGenerator::GenerateGroundPlane lays one terrain under the whole map: a multilevel B-spline through the road
surface (at the middle of cells of 2.5 m, the lowest one there), blended into the nearest road's own height within 10 m of it, 5 cm
under it all, on a grid of 2.5 m or a multiple. This is the same sum. The paving of forecourts.py takes its height from
it away from the roads: carried on from distant kerbs it stood a median 1.8 m over the lawn in Burlington
(2026-12-26). Left out: the median strips and stacked roads the generator treats apart, and the lowering under water.
"""
import math

CELL_M, PAD_M, SKIRT_M, HOLD_M, OFFSET_M = 2.5, 50.0, 10.0, 3.0, 0.05     # the generator's own numbers
MAX_POINTS = 1024
EDGE_M = 0.1            # a cell whose middle lies this near a lane counts as road
EDGE_SHARE = 0.045      # ... or within this share of its width (on the server 0.05 of a triangle's)
# lanes with a surface of their own (a railway, restricted, too: Burlington's, along the lake, was missing here first)
SURFACES = {"driving", "bidirectional", "bus", "taxi", "biking", "parking", "shoulder", "restricted", "rail", "tram", "sidewalk",
            "walking", "stop"}


def road_surface(roads, kerb=0.0, along=1.0, across=0.8, kinds=None):
    """Points (n x 9 array) all over the roads' surface: OpenDRIVE x, y, z, z's slope along the road, the road's
    direction x, y, how far the lane goes on to its left and right of there, and along it. Sidewalks lie `kerb` over it.
    kinds: of these types of lane only (SURFACES)."""
    import numpy as np
    from .odroutline import _eval_records
    out, reach = [], along / 2 + EDGE_M

    def side(t, w, sign):
        return (w - t, t) if sign > 0 else (t, w - t)
    for r in roads:
        for s0, s1, sides in r.sections:
            for s in (*np.arange(s0, s1, along), s1 - 1e-3):
                s = float(s)
                x, y, h = r.ref(s)
                off, z, sn, cs = _eval_records(r.offsets, s), r.z(s), math.sin(h), math.cos(h)
                a, b = max(s0, s - 0.5), min(s1, s + 0.5)
                g = (r.z(b) - r.z(a)) / (b - a) if b > a else 0.0
                for sign, lanes in sides.items():
                    t = 0.0
                    for _, typ, q in lanes:
                        w = max(0.0, _eval_records(q, s - s0))
                        if typ in (kinds or SURFACES) and w > 0.05:
                            up = z + (kerb if typ == "sidewalk" else 0.0)
                            n = max(1, math.ceil(w / across))
                            for k in range(n + 1):
                                v = off + sign * (t + w * k / n)
                                out.append((x - sn * v, y + cs * v, up, g, cs, sn, *side(w * k / n, w, sign), reach))
                        t += w
    return np.array(out, dtype=float).reshape(-1, 9)


FILL_M, FILL_CAP_M, FILL_SNAP_M, FILL_BIN_M, FILL_UNDER_M = 0.5, 5.0, 3.0, 4.0, 0.015     # Map::GenerateJunctionFill's
LANE_WIDER_M = 0.6      # ... and what a driving lane in a junction is wider on each side (map.carla.additional_width)


def _chamfer(d):
    """The distance over a grid in steps of 1 and 1.4142 to its cells that are 0 (d is changed)."""
    import numpy as np
    x = np.arange(d.shape[1], dtype=float)
    for a in (d, d[::-1, ::-1]):
        for j in range(len(a)):
            v = a[j]
            if j:
                u = a[j - 1]
                np.minimum(v, u + 1.0, out=v)
                v[1:] = np.minimum(v[1:], u[:-1] + 1.4142)
                v[:-1] = np.minimum(v[:-1], u[1:] + 1.4142)
            np.minimum(v, np.minimum.accumulate(v - x) + x, out=v)
    return d


def _outside(free):
    """The cells of free (a grid of booleans) that hang together with its border."""
    import numpy as np
    out = np.zeros_like(free)
    out[[0, -1]], out[:, [0, -1]] = free[[0, -1]], free[:, [0, -1]]

    def along(a, f):
        """a carried on over f from left to right."""
        k = np.arange(a.shape[1])
        last = np.maximum.accumulate(np.where(a, k, -1), axis=1)
        wall = np.maximum.accumulate(np.where(f, -1, k), axis=1)
        return (last > wall) & f
    while True:
        n = out.sum()
        for a, f in ((out, free), (out[:, ::-1], free[:, ::-1]), (out.T, free.T), (out.T[:, ::-1], free.T[:, ::-1])):
            a |= along(a, f)
        if out.sum() == n:
            return out


def _offset(r, s):
    from .odroutline import _eval_records
    return _eval_records(r.offsets, s)


def junction_fills(roads, turn=2.0):
    """Where CARLA paves a junction (Map::GenerateChunkedMesh): its lanes, driving ones LANE_WIDER_M wider on both sides,
    and a sheet that fills the ground between them (GenerateJunctionFill), which no picture shows but under which the
    lawn stays up (held against CARLA's own library at 909 junctions of four maps, 2026-12-27). [(x0, y0, fill, lanes,
    verts)], one a junction (CARLA x, y): fill[j, i] the squares of FILL_M from (x0, y0) on that have the sheet, lanes a
    polygon, verts the lanes' points (x, y, z). The sum is CARLA's: lanes and arms on a grid of 0.5 m, bays closed as far
    as 8 to 20 m reach (so a small junction's whole box), and the holes that leaves."""
    import numpy as np
    from shapely import contains_xy, prepare, unary_union
    from shapely.geometry import Polygon
    from .odroutline import _borders, _samples
    inside, arms = {}, {}

    def spot(r, s, t):
        x, y, h = r.ref(s)
        return x - math.sin(h) * t, -(y + math.cos(h) * t)
    for r in roads:
        if str(r.junction) in ("-1", "", "None"):
            arms[r.id] = r
        else:
            inside.setdefault(r.junction, []).append(r)

    def cap(r, tips):
        """An arm's roadway carried on by FILL_CAP_M at its end at the junction, or None. CARLA takes the way on in OpenDRIVE's
        y and the corners in its own, the other way round, so a cap leans to the wrong side: so does this one."""
        s, to = min(((s, spot(r, s, _offset(r, s))) for s in (r.length, 0.0)),
                    key=lambda e: (min(math.dist(e[1], q) for q in tips), e[0]))
        if min(math.dist(to, q) for q in tips) > FILL_SNAP_M:
            return None
        on = min(1.0, r.length) if s == 0.0 else max(0.0, r.length - 1.0)
        a = spot(r, on, _offset(r, on))
        n = math.dist(a, to)
        if n < 1e-4:
            return None
        u, v = (to[0] - a[0]) / n, (a[1] - to[1]) / n
        ends = []
        for s0, s1, sides in r.sections:
            if s0 - 1e-6 <= s <= s1 + 1e-6 and (s < s1 - 1e-6 or s1 >= r.length - 1e-6):
                for sign, lanes in sides.items():
                    b = _borders(r, s0, [s], sign, lanes)[0]
                    ends += [spot(r, s, t) for k, (_, typ, _) in enumerate(lanes) if typ not in ("sidewalk", "none") for t in b[k:k + 2]]
        ends.sort(key=lambda c: c[1] * u - c[0] * v)
        if not ends or (ends[-1][1] - ends[0][1]) * u - (ends[-1][0] - ends[0][0]) * v < 0.5:
            return None
        p, q, u, v = ends[0], ends[-1], u * FILL_CAP_M, v * FILL_CAP_M
        return Polygon([p, q, (q[0] + u, q[1] + v), (p[0] + u, p[1] + v)]).buffer(0)
    out = []
    for own in inside.values():
        polys, verts, tips, links = [], [], [], set()
        for r in own:
            tips += [spot(r, s, _offset(r, s)) for s in (0.0, r.length)]
            links |= r.links
            for s0, s1, sides in r.sections:
                ss = _samples(s0, s1, turn)
                for sign, lanes in sides.items():
                    rows = _borders(r, s0, ss, sign, lanes) if lanes else []
                    for k, (_, typ, _) in enumerate(lanes):
                        if typ == "sidewalk":
                            continue
                        more = sign * (LANE_WIDER_M if typ == "driving" else 0.0)
                        p = [spot(r, s, b[k] - more) for s, b in zip(ss, rows)]
                        q = [spot(r, s, b[k + 1] + more) for s, b in zip(ss, rows)]
                        polys.append(Polygon(p + q[::-1]).buffer(0))
                        verts += [(*c, r.z(s)) for e in (p, q) for c, s in zip(e, ss)]
        polys = [g for g in polys if g.area > 1e-6]
        if not polys:
            continue
        caps = [c for c in (cap(arms[k], tips) for k in sorted(links & arms.keys())) if c is not None]
        lanes, shut, verts = unary_union(polys), unary_union(caps) if caps else Polygon(), np.array(verts)
        x0, y0, x1, y1 = unary_union([lanes, shut]).bounds
        reach = min(20.0, max(8.0, 0.12 * max(x1 - x0, y1 - y0))) / FILL_M
        nx, ny = (math.ceil((b - a) / FILL_M) + 5 for a, b in ((x0, x1), (y0, y1)))
        x0, y0 = x0 - 2 * FILL_M, y0 - 2 * FILL_M
        X, Y = np.meshgrid(x0 + np.arange(nx) * FILL_M, y0 + np.arange(ny) * FILL_M)
        prepare(lanes)
        prepare(shut)

        def corners(a, f):
            return f(f(a[:-1, :-1], a[1:, :-1]), f(a[:-1, 1:], a[1:, 1:]))
        full = corners(contains_xy(lanes, X, Y), np.logical_and)
        shut = full | corners(contains_xy(shut, X, Y), np.logical_or)
        d = _chamfer(np.where(full, 0.0, 1e9))
        shut_too = shut | (_chamfer(np.where(d > reach, 0.0, 1e9)) > reach)
        fill = (shut_too & ~shut) | (~shut_too & ~_outside(~shut_too))
        out.append((x0, y0, fill, lanes, verts))
    return out


def fill_points(fills, step, at=(0.0, 0.0)):
    """The points [(x, y, z)] (n x 3 array) of the grid step apart through `at` that lie in the paving of junction_fills."""
    import numpy as np
    from shapely import contains_xy, prepare
    out = []
    for x0, y0, fill, lanes, verts in fills:
        ny, nx = fill.shape
        gx, gy = (a + np.arange(math.ceil((lo - a) / step), math.floor((lo + n * FILL_M - a) / step) + 1) * step
                  for a, lo, n in ((at[0], x0, nx), (at[1], y0, ny)))
        gx, gy = (v.ravel() for v in np.meshgrid(gx, gy))
        k = np.zeros(len(gx), bool)
        for a in (-0.02, 0.02):         # a triangle takes a cell's middle a hair outside it too
            for b in (-0.02, 0.02):
                i, j = ((gx + a - x0) // FILL_M).astype(int), ((gy + b - y0) // FILL_M).astype(int)
                k |= fill[j.clip(0, ny - 1), i.clip(0, nx - 1)] & (i >= 0) & (j >= 0) & (i < nx) & (j < ny)
        prepare(lanes)
        on = contains_xy(lanes, gx, gy)
        vb = ((verts[:, :2] - (x0, y0)) // FILL_BIN_M).astype(int)
        for x, y, lane in zip(*(v[k | on].tolist() for v in (gx, gy, on))):
            ring = np.abs(vb - ((x - x0) // FILL_BIN_M, (y - y0) // FILL_BIN_M)).max(1)
            r = 0
            while r <= 12 and (ring <= r).sum() < 4:
                r += 1
            v = verts[ring <= r]
            if len(v):
                w = 1.0 / ((v[:, 0] - x) ** 2 + (v[:, 1] - y) ** 2 + 1e-2)
                out.append((x, y, float((w * v[:, 2]).sum() / w.sum()) - (0.0 if lane else FILL_UNDER_M)))
    return np.array(out, dtype=float).reshape(-1, 3)


PRESS_M, SHOULDER_M = 0.03, 1.0     # the server presses its lawn this far under every road, and beside it up to here


def pressing(lawn, roads, kerb):
    """f(h): the points' heights h of a lawn (height; a flat array) as the server leaves them at last, with every triangle
    of the grid pressed PRESS_M under the roads, pavements and junctions over it, each corner by its share."""
    import numpy as np
    ny, nx = lawn.grid.shape
    p, r = road_surface(roads, kerb), road_surface(roads, kinds=SURFACES - {"sidewalk"})
    side = [np.c_[r[k, 0] - w * r[k, 5], r[k, 1] + w * r[k, 4], r[k, 2]] for k, w in (
        (r[:, 6] < 1e-6, SHOULDER_M), (r[:, 7] < 1e-6, -SHOULDER_M))]
    p = np.concatenate([np.concatenate([p[:, :3], *side]) * (1.0, -1.0, 1.0), fill_points(lawn.fills, 1.0)])
    u, v = (p[:, 0] - lawn.x0) / lawn.step, (p[:, 1] - lawn.y0) / lawn.step
    i, j = np.floor(u).astype(int), np.floor(v).astype(int)
    on = (i >= 0) & (j >= 0) & (i < nx - 1) & (j < ny - 1)
    c, u, v, top = (j * nx + i)[on], (u - i)[on], (v - j)[on], p[on, 2] - PRESS_M
    tri = np.stack([c, np.where(u >= v, c + 1, c + nx), c + nx + 1])
    share = np.stack([1 - np.maximum(u, v), np.abs(u - v), np.minimum(u, v)])

    def pressed(h):
        # one after the other, as the server: all at once they press each corner further than it goes there (1 to 4 cm)
        k = np.flatnonzero((h[tri] * share).sum(0) > top)
        h = h.tolist()
        for (a, b, c), (x, y, z), t in zip(tri[:, k].T.tolist(), share[:, k].T.tolist(), top[k].tolist()):
            over = x * h[a] + y * h[b] + z * h[c] - t
            if 0.0 < over <= 4.0:       # deeper is a tunnel
                over /= x * x + y * y + z * z
                h[a] -= over * x
                h[b] -= over * y
                h[c] -= over * z
        return np.array(h)
    return pressed


def _basis(t):
    import numpy as np
    t2, t3 = t * t, t * t * t
    return np.stack([(1 - t) ** 3, 3 * t3 - 6 * t2 + 4, -3 * t3 + 3 * t2 + 3 * t + 1, t3]) / 6.0


class _Lattice:
    def __init__(self, x0, y0, spacing, wx, wy):
        self.x0, self.y0, self.h = x0, y0, spacing
        self.nx, self.ny = max(1, math.ceil(wx / spacing)), max(1, math.ceil(wy / spacing))

    def _local(self, x, y):
        import numpy as np
        fx = np.clip((x - self.x0) / self.h, 0.0, self.nx - 1e-4)
        fy = np.clip((y - self.y0) / self.h, 0.0, self.ny - 1e-4)
        i, j = np.floor(fx).astype(int), np.floor(fy).astype(int)
        return i, j, _basis(fx - i), _basis(fy - j)

    def fit(self, x, y, z):
        import numpy as np
        i, j, bx, by = self._local(x, y)
        n = (self.nx + 3) * (self.ny + 3)
        num, den = np.zeros(n), np.zeros(n)
        total = (bx ** 2).sum(0) * (by ** 2).sum(0)
        for m in range(4):
            for k in range(4):
                w = bx[k] * by[m]
                at = (j + m) * (self.nx + 3) + i + k
                num += np.bincount(at, w * w * w * z / total, n)
                den += np.bincount(at, w * w, n)
        self.c = np.where(den > 1e-4, num / np.maximum(den, 1e-12), 0.0)

    def at(self, x, y):
        i, j, bx, by = self._local(x, y)
        return sum(bx[k] * by[m] * self.c[(j + m) * (self.nx + 3) + i + k] for m in range(4) for k in range(4))


def height(roads, kerb=0.0):
    """f(x, y) (OpenDRIVE) -> the lawn's height there, None outside the lawn; None instead of f without roads. Its
    grid's points f.grid[j, i] lie f.step apart from (f.x0, f.y0) on (CARLA x, y); f.by_road[j, i]: near a road,
    f.paved[j, i]: under one or in a junction's fill, which the server never lowers. f.fills: junction_fills.
    Against rays on the server, more than 10 m from a road, 99 of 100 were right to 0.07 m on four maps (2026-12-26)."""
    import numpy as np
    p = road_surface(roads, kerb)
    if not len(p):
        return None
    p[:, [1, 5]] *= -1.0    # as in CARLA, whose y the grid counts along: left is now to the right of the direction
    # the grid starts at the edge of all that CARLA paves: from the lanes' own edge it lay 0.9 m off on three of four maps,
    # and what was to be lowered was lowered beside there (Burlington, Chernihiv, Eindhoven, 2026-12-27)
    fills = junction_fills(roads)
    kinds = {typ for r in roads for _, _, sides in r.sections for lanes in sides.values() for _, typ, _ in lanes}
    ends = [road_surface(roads, along=2.0, kinds=kinds)[:, :2] * (1.0, -1.0)]     # every 2 m along, as CARLA's mesh
    for x0, y0, fill, lanes, _ in fills:
        j, i = np.nonzero(fill)
        ends.append(np.reshape(lanes.bounds, (2, 2)))
        ends += [np.c_[x0 + (i + k) * FILL_M, y0 + (j + k) * FILL_M] for k in (0, 1)]
    ends = np.concatenate(ends)
    lo, hi = ends.min(0), ends.max(0)
    o = lo - PAD_M - 2 * SKIRT_M
    nx, ny = (int(v) for v in np.ceil((hi - lo + 2 * PAD_M + 4 * SKIRT_M) / CELL_M) + 1)
    cell = ((p[:, :2] - o) // CELL_M).astype(int)
    off = o + (cell + 0.5) * CELL_M - p[:, :2]
    ahead, left = off[:, 0] * p[:, 4] + off[:, 1] * p[:, 5], off[:, 0] * p[:, 5] - off[:, 1] * p[:, 4]
    edge = np.maximum(EDGE_M, EDGE_SHARE * (p[:, 6] + p[:, 7]))
    mid = (np.abs(ahead) <= p[:, 8]) & (left <= p[:, 6] + edge) & (left >= -p[:, 7] - edge)
    low = np.full(nx * ny, np.inf)
    np.minimum.at(low, (cell[:, 1] * nx + cell[:, 0])[mid], (p[:, 2] + p[:, 3] * ahead)[mid])
    fill = fill_points(fills, CELL_M, o + 0.5 * CELL_M)
    if len(fill):
        i, j = np.round((fill[:, :2] - o) / CELL_M - 0.5).astype(int).T
        np.minimum.at(low, j * nx + i, fill[:, 2])
    on = np.flatnonzero(np.isfinite(low))
    x, y, rest = o[0] + (on % nx + 0.5) * CELL_M, o[1] + (on // nx + 0.5) * CELL_M, low[on].copy()
    ext, levels = hi - lo + 2 * PAD_M, []
    n = 1
    while max(nx, ny) // n > MAX_POINTS:
        n += 1
    step, spacing = CELL_M * n, float(ext.max()) / 4.0
    while len(levels) < 12:
        g = _Lattice(lo[0] - PAD_M, lo[1] - PAD_M, spacing, *ext)
        g.fit(x, y, rest)
        rest -= g.at(x, y)
        levels.append(g)
        if spacing <= max(4 * CELL_M, step):
            break
        spacing *= 0.5
    # the nearest road cell within the skirt
    low = low.reshape(ny, nx)
    dist, near = np.where(np.isfinite(low), 0.0, np.inf), np.where(np.isfinite(low), low, 0.0)
    r = int(SKIRT_M // CELL_M) + 1
    pad = np.pad(low, r, constant_values=np.inf)
    for q in sorted(((a, b) for a in range(-r, r + 1) for b in range(-r, r + 1)), key=lambda q: q[0] ** 2 + q[1] ** 2)[1:]:
        d = math.hypot(*q) * CELL_M
        v = pad[r + q[0]:r + q[0] + ny, r + q[1]:r + q[1] + nx]
        new = np.isfinite(v) & (d < dist)
        dist[new], near[new] = d, v[new]
    mx, my = max(2, nx // n), max(2, ny // n)
    ix, iy = np.meshgrid(np.arange(mx), np.arange(my))
    gx, gy = o[0] + 0.5 * CELL_M + ix * step, o[1] + 0.5 * CELL_M + iy * step
    free = sum(g.at(gx.ravel(), gy.ravel()) for g in levels).reshape(my, mx)
    d, c = dist[iy * n, ix * n], near[iy * n, ix * n]
    a = np.clip((d - HOLD_M) / (SKIRT_M - HOLD_M), 0.0, 1.0)
    grid = np.where(d < SKIRT_M, c + (free - c) * a, free) - OFFSET_M
    z = grid.tolist()

    def f(x, y):
        u, v = (x - o[0]) / step - 0.5 / n, (-y - o[1]) / step - 0.5 / n
        i, j = math.floor(u), math.floor(v)
        if not (0 <= i < mx - 1 and 0 <= j < my - 1):
            return None
        u, v = u - i, v - j
        p00, p10, p01, p11 = z[j][i], z[j][i + 1], z[j + 1][i], z[j + 1][i + 1]
        # its two triangles share the side from the cell's lowest corner in x and y ... to the highest in both, or not
        if u >= v:
            return p00 + u * (p10 - p00) + v * (p11 - p10)
        return p00 + v * (p01 - p00) + u * (p11 - p01)
    f.step, f.x0, f.y0, f.grid = step, float(gx[0, 0]), float(gy[0, 0]), grid
    f.by_road, f.paved, f.fills = d < SKIRT_M, d == 0.0, fills
    return f
