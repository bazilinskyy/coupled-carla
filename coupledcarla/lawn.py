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
# lanes with a surface of their own (a railway, restricted, too: Burlington's, along the lake, was missing here first)
SURFACES = {"driving", "bidirectional", "bus", "taxi", "biking", "parking", "shoulder", "restricted", "rail", "tram", "sidewalk",
            "walking", "stop"}


def road_surface(roads, kerb=0.0, along=1.0, across=0.8):
    """Points (n x 9 array) all over the roads' surface: OpenDRIVE x, y, z, z's slope along the road, the road's
    direction x, y, how far the lane goes on to its left and right of there, and along it. Sidewalks lie `kerb` over it."""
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
                        if typ in SURFACES and w > 0.05:
                            up = z + (kerb if typ == "sidewalk" else 0.0)
                            n = max(1, math.ceil(w / across))
                            for k in range(n + 1):
                                v = off + sign * (t + w * k / n)
                                out.append((x - sn * v, y + cs * v, up, g, cs, sn, *side(w * k / n, w, sign), reach))
                        t += w
    return np.array(out, dtype=float).reshape(-1, 9)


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
    f.paved[j, i]: under one.
    Against rays on the server, more than 10 m from a road, 99 of 100 were right to 0.07 m on four maps (2026-12-26)."""
    import numpy as np
    p = road_surface(roads, kerb)
    if not len(p):
        return None
    p[:, [1, 5]] *= -1.0    # as in CARLA, whose y the grid counts along: left is now to the right of the direction
    lo, hi = p[:, :2].min(0), p[:, :2].max(0)
    o = lo - PAD_M - 2 * SKIRT_M
    nx, ny = (int(v) for v in np.ceil((hi - lo + 2 * PAD_M + 4 * SKIRT_M) / CELL_M) + 1)
    cell = ((p[:, :2] - o) // CELL_M).astype(int)
    off = o + (cell + 0.5) * CELL_M - p[:, :2]
    ahead, left = off[:, 0] * p[:, 4] + off[:, 1] * p[:, 5], off[:, 0] * p[:, 5] - off[:, 1] * p[:, 4]
    mid = (np.abs(ahead) <= p[:, 8]) & (left <= p[:, 6] + EDGE_M) & (left >= -p[:, 7] - EDGE_M)
    low = np.full(nx * ny, np.inf)
    np.minimum.at(low, (cell[:, 1] * nx + cell[:, 0])[mid], (p[:, 2] + p[:, 3] * ahead)[mid])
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
    f.by_road, f.paved = d < SKIRT_M, d == 0.0
    return f
