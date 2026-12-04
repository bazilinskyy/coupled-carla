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

Coordinates: the tile is in RD New (EPSG:28992), the map in CARLA metres; ``bind`` fits the affine map between the
two over the area used (a few cm over 10 km: both are conformal projections of the same small area).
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
        self.ny, self.nx = self.water.shape
        self.A = None       # CARLA (x, y, 1) -> RD (X, Y)

    # -- frames ------------------------------------------------------------------------------------------------
    def bind(self, to_latlon, box):
        """Fit CARLA -> RD over box (x0, y0, x1, y1) in CARLA metres; to_latlon(x, y) -> (lat, lon)."""
        from pyproj import Transformer
        rd = Transformer.from_crs("EPSG:4326", "EPSG:28992", always_xy=True)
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

    def is_water(self, x, y):
        i, j, inside = self._cells(x, y)
        return bool(inside) and bool(self.navigable[i, j])

    def land_height(self, x, y, T=10.0):
        """The land's height (m NAP) under a square: the median of AHN there, None where AHN has none."""
        i, j, inside = self._cells(*self._grid(x, y, T))
        i, j = i[inside], j[inside]
        h = self.height[i, j][self.source[i, j] == 1]
        h = h[np.isfinite(h)]
        return float(np.median(h)) if h.size else None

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
        ahn = self.source[i, j] == 1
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
