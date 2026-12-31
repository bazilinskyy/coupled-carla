"""A port twin tile's data for a generated map's scenery: where the water is around the map and the port's
breakwaters, groynes and piers (docs/rotterdam_port.md; the tile from tools/port_tile_data.py and
tools/port_water.py, e.g. ~/port-twin/maasmond, out of git).

A generated map ends at its box. Beyond it the scenery used to carry the water straight on from the map's edge in
320 m squares and leave everything else to the run's grey ground slab, and the land more than radius_m from the
cameras unloaded: from the station at Hoek van Holland the Splitsingsdam and the far bank were grey slabs at the
water's level and the Nieuwe Noorderdam lay under water tiles (2026-12-04). With ``map.scenery.port_tile`` set, the
scenery (scenery.py) asks this module instead:

* ``PortTile.classify``: is a square of the map water, land or both, from the tile's 5 m mask of navigable water
  (BGT waterdeel: sea, river, harbours; ditches and ponds count as land), and the land's height (AHN, m NAP);
* ``PortTile.structures``: the breakwaters and groynes (OSM man_made=breakwater|groyne, BGT kunstwerkdeel strekdam)
  and the piers and jetties (OSM man_made=pier, BGT steiger) as polygons in CARLA metres, with their crest from AHN
  where AHN measured them, else a height of their kind above the water (assumed, see CREST_ABOVE_WATER_M);
* ``squares``: splits a square in four until each part is one kind (or as small as allowed);
* ``structure_rects``: covers a structure's outline with rectangles, for rows of blocks.

Coordinates: the Dutch tiles are in RD New (EPSG:28992), a world tile (worldport.py) in its UTM zone (the npz's
``crs``), the map in CARLA metres; ``bind`` fits the affine map between the two over the area used (a few cm over
10 km: both are conformal projections of the same small area). Heights: m NAP on the Dutch tiles, m above mean sea
level on a world tile (its ``sea_level``, 0).
"""
from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np

# what a structure's top stands above the water where AHN did not measure it (assumed, from the Rijkswaterstaat and
# port drawings' usual levels: rubble-mound breakwaters NAP +3 to +6, groynes about mean high water, jetties' decks
# NAP +3 to +4 at the Nieuwe Waterweg)
CREST_ABOVE_WATER_M = {"breakwater": 3.5, "groyne": 1.2, "pier": 3.0}
# the width of a structure mapped only as a line (OSM ways without an area), m
LINE_WIDTH_M = {"breakwater": 12.0, "groyne": 8.0, "pier": 4.0}
AHN_SHARE_MIN = 0.5        # a structure takes AHN's crest when AHN measured at least this share of it
SAMPLE_M = 5.0             # the tile's cell: squares are sampled about this densely (at least 4 x 4)
# the land around the map is laid as flat squares of 40-320 m; each at its own median height, neighbours stood up to
# 6 m apart (dunes, dikes, the raised Maasvlakte) with open gaps under the higher one: from the station the far bank
# was a patchwork of steps (2026-12-04). Now each square is a plane fitted to AHN smoothed over this window (m), so
# neighbours meet; slopes are capped (a dike's 1:3 face over a 40 m square would tip it)
SURFACE_WINDOW_M = 160.0
SLOPE_MAX = 0.2
HILL_SLOPE_MAX = 2.0       # ... on a tile without AHN (worldport.py's worldwide terrain): it has no dikes, but real hills
                           # (capped at 0.2, Hong Kong's and Juneau's stood in steps with the sky between, 2026-12-30)
PLANE_MISS_M = 0.5         # a land square whose plane misses the smoothed land by more along its edge is split
EDGE_SAMPLE_M, EDGE_ALONG_M, EDGE_FADE_M = 10.0, 40.0, 160.0    # EdgeBlend: the land bent into the map's own ground

# where each cell's height came from (water_5m.npz "source"): 0-5 written by tools/port_water.py (Dutch tiles), 6-9 by
# worldport.py (a tile anywhere: global open data)
SRC_AHN, SRC_LAND_TILES = 1, 6
SRC_BED_ESTIMATED, SRC_BED_EMODNET, SRC_BED_GEBCO, SRC_BED_ASSUMED = 5, 7, 8, 9
SOURCES = {0: "none (small water: ditch, pond)", 1: "AHN", 2: "bed 1 m (NAP)", 3: "bed 1 m (LAT to NAP)",
           4: "bed 20 m (NAP)", 5: "bed estimated (from the measured beds round it)",
           6: "land: AWS Terrain Tiles (raised to the land floor where lower)", 7: "bed EMODnet DTM (LAT)",
           8: "bed GEBCO 2020", 9: "bed assumed (no measured bed reaches)"}
LAND_SOURCES = (SRC_AHN, SRC_LAND_TILES)    # land heights
SURVEY_LAND = (SRC_AHN,)                    # land fine enough to measure a breakwater's crest (AHN: 0.5 m lidar);
                                            # the terrain tiles (~30 m, smoothed) are not: those crests are assumed


def _box(a, r):
    """The sum of a over a (2r+1) x (2r+1) window around every cell (zeros beyond the edge), with cumulative sums."""
    for ax in (0, 1):
        pad = [(0, 0), (0, 0)]
        pad[ax] = (r + 1, r)
        c = np.cumsum(np.pad(a, pad), axis=ax)
        n = c.shape[ax]
        hi = [slice(None)] * 2
        lo = [slice(None)] * 2
        hi[ax], lo[ax] = slice(2 * r + 1, n), slice(0, n - 2 * r - 1)
        a = c[tuple(hi)] - c[tuple(lo)]
    return a


def _features(path):
    try:
        return json.loads(Path(path).read_text()).get("features", [])
    except (OSError, ValueError):
        return []


def _polys(geom):
    """The outer rings of a GeoJSON Polygon or MultiPolygon, or the line of a LineString, as ("poly"|"line", [[lon,
    lat], ...]) pairs."""
    t, c = geom.get("type"), geom.get("coordinates") or []
    if t == "Polygon" and c:
        return [("poly", c[0])]
    if t == "MultiPolygon":
        return [("poly", p[0]) for p in c if p]
    if t == "LineString" and len(c) >= 2:
        return [("line", c)]
    if t == "MultiLineString":
        return [("line", ln) for ln in c if len(ln) >= 2]
    return []


class PortTile:
    def __init__(self, folder):
        self.folder = Path(folder).expanduser()
        z = np.load(self.folder / "water_5m.npz")
        self.height, self.source = z["height"], z["source"]
        self.water = z["water"]
        # the squares follow the navigable water (sea, river, harbours, port basins): the polders' ditches and ponds
        # are in the water mask too and split the land into 20 m squares (11,239 at Hoek van Holland, 3 km out)
        self.navigable = z["navigable"] if "navigable" in z.files else self.water
        self.x0, self.y1, self.cell = float(z["x0"]), float(z["y1"]), float(z["cell"])
        self.crs = str(z["crs"]) if "crs" in z.files else "EPSG:28992"
        self.sea_level = float(z["sea_level"]) if "sea_level" in z.files else None    # world tiles: 0 (MSL)
        self.ny, self.nx = self.water.shape
        self.A = None       # CARLA (x, y, 1) -> RD (X, Y)
        self._surface = None
        self._ahn = None

    # -- frames ------------------------------------------------------------------------------------------------
    def bind(self, to_latlon, box):
        """Fit CARLA -> the tile's frame (RD, UTM) over box (x0, y0, x1, y1) in CARLA metres; to_latlon(x, y) ->
        (lat, lon)."""
        from pyproj import Transformer
        rd = Transformer.from_crs("EPSG:4326", self.crs, always_xy=True)
        x0, y0, x1, y1 = box
        src, dst = [], []
        for x in np.linspace(x0, x1, 5):
            for y in np.linspace(y0, y1, 5):
                lat, lon = to_latlon(float(x), float(y))
                src.append((x, y, 1.0))
                dst.append(rd.transform(lon, lat))
        self.A, *_ = np.linalg.lstsq(np.array(src), np.array(dst), rcond=None)
        self.A_inv = np.linalg.inv(np.vstack([self.A.T, [0.0, 0.0, 1.0]]))
        return self

    def rd(self, x, y):
        x, y = np.asarray(x, float), np.asarray(y, float)
        X = self.A[0, 0] * x + self.A[1, 0] * y + self.A[2, 0]
        Y = self.A[0, 1] * x + self.A[1, 1] * y + self.A[2, 1]
        return X, Y

    def carla(self, X, Y):
        X, Y = np.asarray(X, float), np.asarray(Y, float)
        m = self.A_inv
        return m[0, 0] * X + m[0, 1] * Y + m[0, 2], m[1, 0] * X + m[1, 1] * Y + m[1, 2]

    def _cells(self, x, y):
        X, Y = self.rd(x, y)
        j = np.floor((X - self.x0) / self.cell).astype(int)
        i = np.floor((self.y1 - Y) / self.cell).astype(int)
        inside = (i >= 0) & (i < self.ny) & (j >= 0) & (j < self.nx)
        return np.clip(i, 0, self.ny - 1), np.clip(j, 0, self.nx - 1), inside

    def _grid(self, x, y, T):
        n = max(4, int(round(T / SAMPLE_M)))
        o = (np.arange(n) + 0.5) / n * T - T / 2
        gx, gy = np.meshgrid(x + o, y + o)
        return gx.ravel(), gy.ravel()

    # -- the ground --------------------------------------------------------------------------------------------
    def classify(self, x, y, T, pure=0.97):
        """"water", "land" or "mixed" for the T x T square at (x, y) (CARLA), or None where the tile has no data for
        most of it (beyond the tile's box)."""
        i, j, inside = self._cells(*self._grid(x, y, T))
        if inside.mean() < 0.5:
            return None
        w = self.navigable[i[inside], j[inside]].mean()
        return "water" if w >= pure else "land" if w <= 1 - pure else "mixed"

    def navigable_xy(self, X, Y):
        """Whether the tile's own coordinates (X, Y) lie on its navigable water."""
        j, i = int(math.floor((X - self.x0) / self.cell)), int(math.floor((self.y1 - Y) / self.cell))
        return 0 <= i < self.ny and 0 <= j < self.nx and bool(self.navigable[i, j])

    def map_water(self):
        """The tile's navigable water as lon/lat GeoJSON geometries for the map's own water (water_map.geojson, world
        tiles only: the Dutch maps take theirs from OSM and the BGT), [] without."""
        return [f.get("geometry") for f in _features(self.folder / "water_map.geojson") if f.get("geometry")]

    def is_water(self, x, y):
        i, j, inside = self._cells(x, y)
        return bool(inside) and bool(self.navigable[i, j])

    def land_height(self, x, y, T=10.0):
        """The land's height (m NAP) under a square: the median of AHN there, None where AHN has none."""
        i, j, inside = self._cells(*self._grid(x, y, T))
        i, j = i[inside], j[inside]
        h = self.height[i, j][np.isin(self.source[i, j], LAND_SOURCES)]
        h = h[np.isfinite(h)]
        return float(np.median(h)) if h.size else None

    def surface(self):
        """AHN's land heights (m NAP) smoothed over SURFACE_WINDOW_M (two box passes: a pyramid weight), from the land
        cells only (no water beds), on the tile's grid; cells far from any land (more than 4 or 16 windows) take a
        wider window, NaN where none reaches."""
        if self._surface is None:
            land = np.isin(self.source, LAND_SOURCES) & ~self.navigable & np.isfinite(self.height)
            h = np.where(land, self.height, 0.0).astype(float)
            w = land.astype(float)
            r0 = max(1, int(round(SURFACE_WINDOW_M / 2 / self.cell)))
            out = np.full(h.shape, np.nan)
            for k in (1, 4, 16):
                r = r0 * k
                num, den = _box(_box(h, r), r), _box(_box(w, r), r)
                share = den / float(2 * r + 1) ** 4
                fill = np.isnan(out) & (share > 0.05)
                out[fill] = num[fill] / den[fill]
            self._surface = out
        return self._surface

    def smooth_at(self, x, y):
        """The smoothed land (surface, m NAP) at CARLA points, NaN off the tile."""
        i, j, inside = self._cells(x, y)
        return np.where(inside, self.surface()[i, j], np.nan)

    def land_plane(self, x, y, T, adjust=None):
        """(height m NAP at the centre, dz/dx, dz/dy in CARLA metres, the largest miss along its edge in m) of the
        plane best fitting the smoothed land (surface) over the T x T square at (x, y), slopes at most SLOPE_MAX
        (HILL_SLOPE_MAX on a tile without AHN);
        None where it has no land nearby. adjust(xs, ys) -> metres added to the land there (EdgeBlend)."""
        gx, gy = self._grid(x, y, T)
        i, j, inside = self._cells(gx, gy)
        H = self.surface()[i, j]
        if adjust is not None:
            H = H + adjust(gx, gy)
        ok = inside & np.isfinite(H)
        if ok.sum() < 3:
            return None
        if ok.mean() < 0.9:     # at the tile's edge: a plane fitted to part of the square tipped its far side (to -7 m)
            return float(H[ok].mean()), 0.0, 0.0, 0.0
        dx, dy = gx[ok] - x, gy[ok] - y
        M = np.column_stack([np.ones(ok.sum()), dx, dy])
        (a, b, c), *_ = np.linalg.lstsq(M, H[ok], rcond=None)
        if self._ahn is None:
            self._ahn = bool((self.source == SRC_AHN).any())
        most = SLOPE_MAX if self._ahn else HILL_SLOPE_MAX
        b, c = float(np.clip(b, -most, most)), float(np.clip(c, -most, most))
        a = float(np.clip(a, H[ok].min(), H[ok].max()))
        # how far the plane misses the land along the square's edge (where it meets its neighbours)
        rim = np.maximum(np.abs(dx), np.abs(dy)) > T / 2 - SAMPLE_M
        miss = float(np.abs(a + b * dx + c * dy - H[ok])[rim].max()) if rim.any() else 0.0
        return float(a), b, c, miss

    # -- structures --------------------------------------------------------------------------------------------
    def structures(self, to_carla, box=None):
        """[{"kind", "poly" (shapely, CARLA metres), "name", "src"}] of the breakwaters, groynes and piers whose
        outline touches box (x0, y0, x1, y1, CARLA metres). BGT outlines first; an OSM area covered for more than
        half by a BGT one of the same kind is left out (the same jetty twice)."""
        from shapely.geometry import LineString, Polygon, box as shp_box
        area = shp_box(*box) if box else None
        out = []

        def add(kind, part, ring, name, src):
            pts = [to_carla(lat, lon) for lon, lat in ring]
            try:
                if part == "line":
                    g = LineString(pts).buffer(LINE_WIDTH_M[kind] / 2, cap_style=2)
                else:
                    g = Polygon(pts)
                    if not g.is_valid:
                        g = g.buffer(0)
            except ValueError:
                return
            if g.is_empty or g.area < 4.0 or (area is not None and not g.intersects(area)):
                return
            out.append({"kind": kind, "poly": g, "name": name, "src": src})

        for f in _features(self.folder / "bgt_kunstwerkdeel_vlak.geojson"):
            t = (f.get("properties") or {}).get("type")
            kind = {"strekdam": "groyne", "steiger": "pier"}.get(t)
            for part, ring in _polys(f.get("geometry") or {}) if kind else ():
                add(kind, part, ring, None, "bgt")
        bgt = {k: [s["poly"] for s in out if s["kind"] == k] for k in ("groyne", "pier")}
        for f in _features(self.folder / "osm_port.geojson"):
            p = f.get("properties") or {}
            kind = {"breakwater": "breakwater", "groyne": "groyne", "pier": "pier"}.get(p.get("man_made"))
            for part, ring in _polys(f.get("geometry") or {}) if kind else ():
                n0 = len(out)
                add(kind, part, ring, p.get("name"), "osm")
                if len(out) > n0 and kind in bgt:
                    g = out[-1]["poly"]
                    same = sum(g.intersection(b).area for b in bgt[kind] if b.intersects(g))
                    if same > 0.5 * g.area:
                        out.pop()
        return out

    def crest(self, poly, water_nap):
        """(top of a structure in m NAP, "ahn" | "assumed"): AHN's 90th percentile inside it where AHN measured at
        least AHN_SHARE_MIN of it and stands over the water, else the kind's assumed height (caller adds it)."""
        x0, y0, x1, y1 = poly.bounds
        from shapely import contains_xy
        n = max(4, int(max(x1 - x0, y1 - y0) / SAMPLE_M))
        gx, gy = np.meshgrid(np.linspace(x0, x1, n), np.linspace(y0, y1, n))
        gx, gy = gx.ravel(), gy.ravel()
        m = contains_xy(poly, gx, gy)
        if m.sum() < 3:
            return None
        i, j, inside = self._cells(gx[m], gy[m])
        i, j = i[inside], j[inside]
        if not i.size:
            return None
        ahn = np.isin(self.source[i, j], SURVEY_LAND)
        h = self.height[i, j][ahn]
        h = h[np.isfinite(h)]
        if ahn.mean() >= AHN_SHARE_MIN and h.size:
            top = float(np.percentile(h, 90))
            if top > water_nap + 0.5:
                return top
        return None


def squares(x, y, T, classify, t_min):
    """[(x, y, T, kind)]: the square split in four until each part is "water" or "land" or T reaches t_min (then
    the kind at its centre's majority: classify's "mixed" at t_min counts as land, so a 20 m dam stays dry). Parts
    classify() calls None (no data) are left out."""
    k = classify(x, y, T)
    if k is None:
        return []
    if k != "mixed":
        return [(x, y, T, k)]
    if T / 2 < t_min - 1e-6:
        return [(x, y, T, "land")]
    q, h = T / 4, T / 2
    return [s for a in (-q, q) for b in (-q, q) for s in squares(x + a, y + b, h, classify, t_min)]


def structure_rects(poly, depth=0, fill_min=0.7, max_depth=10):
    """Rectangles (cx, cy, length, width, yaw deg) covering a structure's outline: its minimum rotated rectangle,
    halved across the long axis while it fills less than fill_min of it (a bent dam becomes straight pieces)."""
    from shapely.affinity import rotate
    from shapely.geometry import box
    if poly.is_empty or poly.area < 4.0:
        return []
    r = poly.minimum_rotated_rectangle
    xs, ys = r.exterior.coords.xy
    p = list(zip(xs, ys))[:4]
    e1 = (p[1][0] - p[0][0], p[1][1] - p[0][1])
    e2 = (p[2][0] - p[1][0], p[2][1] - p[1][1])
    l1, l2 = math.hypot(*e1), math.hypot(*e2)
    L, W, e = (l1, l2, e1) if l1 >= l2 else (l2, l1, e2)
    yaw = math.degrees(math.atan2(e[1], e[0]))
    c = r.centroid
    if depth < max_depth and L > 2 * W and poly.area / max(L * W, 1e-6) < fill_min:
        out = []
        for b in (box(c.x - L, c.y - 2 * W, c.x, c.y + 2 * W), box(c.x, c.y - 2 * W, c.x + L, c.y + 2 * W)):
            piece = poly.intersection(rotate(b, yaw, origin=(c.x, c.y)))
            for g in getattr(piece, "geoms", [piece]):
                if g.geom_type == "Polygon":
                    out += structure_rects(g, depth + 1, fill_min, max_depth)
        return out
    return [(c.x, c.y, L, W, yaw)]


def block_row(rect, w_min=2.0, w_max=40.0):
    """[(x, y, edge, yaw)]: cubes along a rectangle, each as wide as the rectangle (w_min..w_max; wider ones in
    several rows), overlapping a little so no gap shows."""
    cx, cy, L, W, yaw = rect
    rows = max(1, math.ceil(W / w_max))
    e = max(w_min, min(w_max, W / rows))
    n = max(1, math.ceil(L / e))
    r = math.radians(yaw)
    ux, uy, vx, vy = math.cos(r), math.sin(r), -math.sin(r), math.cos(r)
    out = []
    for k in range(rows):
        b = (k + 0.5) * W / rows - W / 2
        for i in range(n):
            a = (i + 0.5) * L / n - L / 2 if n > 1 else 0.0
            a = max(-L / 2 + e / 2, min(L / 2 - e / 2, a)) if L >= e else 0.0
            out.append((cx + a * ux + b * vx, cy + a * uy + b * vy, e, yaw))
    return out


ROCK_STEP = 0.9            # rocks along a flank this many rock heights apart (they overlap: a closed rubble line;
                           # at 1.3 the breakwater clip showed single rocks with water between, 2026-12-05)
ROCK_PUSH_M = 45.0         # a flank rock that falls on a land square is moved out along the side's normal up to this
                           # far, to the square's edge (a 40 m land square covered the narrower dams' flanks)
ROCK_H_M = (2.5, 8.0)      # a flank rock's height, m: from the crest over the water (x ROCK_OVER_CREST), clamped
ROCK_OVER_CREST = 1.6      # rock height / crest height over the water: the rock reaches from under the water to the
                           # crest at the structure's edge (a rubble mound's flank; the cubes stay its core)


def rock_flank(rect, h, normals=False):
    """[(x, y)]: where the rocks of a rubble flank of height h go along both long sides of a rectangle (cx, cy, L, W,
    yaw), a third of a rock outside its edge; normals=True: [(x, y, nx, ny)] with the side's outward unit normal."""
    cx, cy, L, W, yaw = rect
    r = math.radians(yaw)
    ux, uy, vx, vy = math.cos(r), math.sin(r), -math.sin(r), math.cos(r)
    step = max(0.5, ROCK_STEP * h)
    n = max(1, int(math.ceil(L / step)))
    out = []
    for side in (-1.0, 1.0):
        b = side * (W / 2 + h / 3)
        for i in range(n + 1):
            a = -L / 2 + i * L / n
            p = (cx + a * ux + b * vx, cy + a * uy + b * vy)
            out.append(p + (side * vx, side * vy) if normals else p)
    return out


def push_out(x, y, nx, ny, covered, reach=ROCK_PUSH_M, step=1.0):
    """(x, y) moved along (nx, ny) to the first point covered(x, y) is False, at most reach metres; None if it stays
    covered that far. covered(x, y) False at the start: (x, y) as it is."""
    d = 0.0
    while d <= reach + 1e-9:
        px, py = x + d * nx, y + d * ny
        if not covered(px, py):
            return px, py
        d += step
    return None


class EdgeBlend:
    """Bends the tile's smoothed land into the map's own ground at the edge of the map's ground grid: along the
    grid's box (x0, y0, x1, y1) the difference (map ground - tile land) every EDGE_SAMPLE_M, averaged over
    +-EDGE_ALONG_M along the edge, fading linearly to nothing EDGE_FADE_M out. Where the map's ground has no land at
    the edge (water there), no change. (The map's ground follows its own terrain model, the tile AHN smoothed over
    160 m: where they met, 95 % of the steps were within 2.8 m, the largest 3.5 m; 2026-12-04.)"""

    def __init__(self, box, tile, map_ground):
        x0, y0, x1, y1 = box
        self.box = box
        per = []
        for a, b, c, d in ((x0, y0, x1, y0), (x1, y0, x1, y1), (x1, y1, x0, y1), (x0, y1, x0, y0)):
            n = max(1, int(math.hypot(c - a, d - b) // EDGE_SAMPLE_M))
            t = (np.arange(n) + 0.5) / n
            per += list(zip(a + (c - a) * t, b + (d - b) * t))
        bx, by = np.array(per).T
        g = np.array([np.nan if (v := map_ground(px, py)) is None else v for px, py in zip(bx, by)])
        delta = g - tile.smooth_at(bx, by)
        k = int(EDGE_ALONG_M // EDGE_SAMPLE_M)          # average along the edge (it is a closed loop)
        ext = np.concatenate([delta[-k:], delta, delta[:k]]) if k else delta
        ok = np.isfinite(ext)
        num = np.convolve(np.where(ok, ext, 0.0), np.ones(2 * k + 1), "valid")
        den = np.convolve(ok.astype(float), np.ones(2 * k + 1), "valid")
        self.bx, self.by = bx, by
        self.delta = np.where(den > 0, num / np.maximum(den, 1), 0.0)

    def near(self, x, y, T):
        x0, y0, x1, y1 = self.box
        dx = max(x0 - (x + T / 2), (x - T / 2) - x1, 0.0)
        dy = max(y0 - (y + T / 2), (y - T / 2) - y1, 0.0)
        return math.hypot(dx, dy) < EDGE_FADE_M

    def __call__(self, xs, ys):
        x0, y0, x1, y1 = self.box
        xs, ys = np.asarray(xs, float), np.asarray(ys, float)
        px, py = np.clip(xs, x0, x1), np.clip(ys, y0, y1)
        d = np.hypot(xs - px, ys - py)
        out = np.zeros(xs.shape)
        m = d < EDGE_FADE_M
        if m.any():
            k = np.argmin((px[m, None] - self.bx[None]) ** 2 + (py[m, None] - self.by[None]) ** 2, axis=1)
            out[m] = self.delta[k] * (1.0 - d[m] / EDGE_FADE_M)
        return out


def edge_steps(sq, t_min):
    """The height jumps (m) between neighbouring squares where they meet: sq [(x, y, T, z, dz/dx, dz/dy)] on one
    lattice of t_min, compared at the middle of every t_min of shared edge (each square's plane there)."""
    if not sq:
        return np.zeros(0)
    ox = min(x - T / 2 for x, y, T, *_ in sq)
    oy = min(y - T / 2 for x, y, T, *_ in sq)
    at = {}
    for k, (x, y, T, *_) in enumerate(sq):
        n = int(round(T / t_min))
        i0, j0 = int(round((x - T / 2 - ox) / t_min)), int(round((y - T / 2 - oy) / t_min))
        for a in range(n):
            for b in range(n):
                at[(i0 + a, j0 + b)] = k

    def z(k, px, py):
        x, y, _, h, zx, zy = sq[k]
        return h + zx * (px - x) + zy * (py - y)
    out = []
    for (i, j), k in at.items():
        for di, dj in ((1, 0), (0, 1)):
            m = at.get((i + di, j + dj))
            if m is None or m == k:
                continue
            px = ox + (i + 0.5 + 0.5 * di) * t_min
            py = oy + (j + 0.5 + 0.5 * dj) * t_min
            out.append(abs(z(k, px, py) - z(m, px, py)))
    return np.array(out)
