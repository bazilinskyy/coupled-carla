"""A port tile anywhere in the world, from global open data, in the same form as the Dutch tiles of
tools/port_tile_data.py + tools/port_water.py (water_5m.npz and the OSM port objects), so that
``map.scenery.port_tile`` (porttile.py, scenery.py) and the ships (ships.py) work on a generated port map outside
the Netherlands (experiments/ports.yaml, coupledcarla/ports.py).

    python -m coupledcarla.worldport fetch --lat 35.893 --lon 14.518 --size-km 8 --out ~/port-twin/valletta_port
    python -m coupledcarla.worldport water ~/port-twin/valletta_port

Sources (each cell of the grid says which one its height came from, porttile.SOURCES):
  water      OSM: the sea from natural=coastline (land on its left, the sea on its right), natural=water,
             waterway=riverbank|dock areas (ODbL)
  land       AWS Terrain Tiles (Mapzen Terrarium: SRTM, national DEMs; as the generated city maps use), raised to at
             least LAND_FLOOR_M above the sea (the tiles carry their coarse bathymetry a little onto the shore)
  bed        EMODnet Bathymetry DTM (Europe's seas, ~115 m, its datum LAT) where it covers the water, else GEBCO 2020
             (global, ~450 m, MSL) through NOAA's ERDDAP; a bed shallower than BED_MIN_DEPTH_M in navigable water is a
             coarse cell that also covers the shore: the bed smoothed from the deeper cells round it (estimated), else
             BED_ASSUMED_M (assumed)
  objects    OSM: cranes, tanks, piers, quays, breakwaters, groynes, lighthouses, moorings and every seamark (as the
             Dutch tiles' osm_port.geojson)
The grid is the local UTM zone (WGS 84), north up, 5 m; heights in metres above mean sea level (the sea at 0).
Data stay outside git.
"""
from __future__ import annotations

import argparse
import copy
import io
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

from . import porttile

CELL_M = 5.0
LAND_FLOOR_M = 1.0          # land is at least this high above the sea (assumed: quays and port land stand 1-5 m above
                            # mean sea level; the terrain tiles carry the sea's coarse bed a few cells onto the shore)
BED_MIN_DEPTH_M = 3.0       # a "bed" shallower than this in navigable water is a coarse cell over the shore
BED_SMOOTH_M = 1000.0       # ... replaced by the deeper beds averaged over about this much round it (estimated)
DREDGED_BANK_M = 5.0        # a dredged canal has its depth up to this far from the bank (assumed: the slopes are left out)
BED_ASSUMED_M = -12.0       # where no bed reaches: an assumed harbour depth (m below mean sea level)
NAVIGABLE_MIN_KM2 = 0.02    # an untyped natural=water this big that touches navigable water is a basin of the port
NAVIGABLE_WATER = {"river", "canal", "harbour", "dock", "lock", "fairway", "tidal", "bay", "lagoon"}   # OSM water=*
NOT_NAVIGABLE = {"pond", "reservoir", "lake", "wastewater", "stream_pool", "fountain", "reflecting_pool", "swimming_pool",
                 "basin", "moat"}
GEBCO = "https://coastwatch.pfeg.noaa.gov/erddap/griddap/GEBCO_2020.csv"
EMODNET = "https://ows.emodnet-bathymetry.eu/wcs"
EUROPE = (25.0, -36.0, 85.0, 43.0)          # EMODnet's DTM covers about this (s, w, n, e)
UA = {"User-Agent": "coupled-carla-port-tile/0.1 (https://github.com/bazilinskyy/coupled-carla)"}
PORT_SELECT = ['nwr["man_made"~"^(crane|storage_tank|silo|pier|quay|breakwater|groyne|lighthouse|bridge|dolphin)$"]',
               'nwr["landuse"="port"]', 'nwr["industrial"~"^(port|container_terminal)$"]', 'nwr["seamark:type"]',
               'nwr["mooring"]', 'nwr["waterway"~"^(lock_gate|dock)$"]']


# -- frames --------------------------------------------------------------------------------------------------------

def utm_epsg(lat, lon):
    """The EPSG code of the WGS 84 UTM zone at (lat, lon)."""
    zone = int((lon + 180.0) // 6) % 60 + 1
    return (32600 if lat >= 0 else 32700) + zone


def box_latlon(lat, lon, size_km):
    """(south, west, north, east) of a size_km square round (lat, lon)."""
    half = size_km / 2.0
    dlat = half / 111.32
    dlon = half / (111.32 * math.cos(math.radians(lat)))
    return (round(lat - dlat, 5), round(lon - dlon, 5), round(lat + dlat, 5), round(lon + dlon, 5))


class Frame:
    """lat/lon <-> the tile's UTM metres."""

    def __init__(self, epsg):
        from pyproj import Transformer
        self.epsg = int(epsg)
        self.crs = f"EPSG:{self.epsg}"
        self._fwd = Transformer.from_crs("EPSG:4326", self.crs, always_xy=True)
        self._inv = Transformer.from_crs(self.crs, "EPSG:4326", always_xy=True)

    def xy(self, lon, lat):
        return self._fwd.transform(lon, lat)

    def lonlat(self, x, y):
        return self._inv.transform(x, y)


# -- OSM: water and port objects -------------------------------------------------------------------------------------

def osm_query(b):
    s, w, n, e = b
    bb = f"({s},{w},{n},{e})"
    sel = ['way["natural"="coastline"]', 'way["natural"="water"]', 'relation["natural"="water"]',
           'way["waterway"~"^(riverbank|dock)$"]', 'relation["waterway"="riverbank"]'] + PORT_SELECT
    return "[out:json][timeout:240];(" + "".join(f"{x}{bb};" for x in sel) + ");out geom;"


def fetch_osm(b, log=print):
    from . import realworld
    data = realworld.overpass_json(osm_query(b), timeout=300)
    log(f"osm: {len(data.get('elements', []))} elements (water, coastline, port objects)")
    return data


def _ll_rings(el):
    """[(role, [[lon, lat], ...])] of a way or a relation's member ways."""
    if el["type"] == "way" and el.get("geometry"):
        return [("outer", [[p["lon"], p["lat"]] for p in el["geometry"]])]
    out = []
    for m in el.get("members") or []:
        if m.get("type") == "way" and m.get("geometry"):
            out.append((m.get("role") or "outer", [[p["lon"], p["lat"]] for p in m["geometry"]]))
    return out


def area_of(el, fr):
    """The element's area (a closed way, or a multipolygon relation's outer rings less the inner) in the tile's
    metres, or None."""
    from shapely.geometry import LineString, Polygon
    from shapely.ops import linemerge, polygonize, unary_union
    parts = {"outer": [], "inner": []}
    for role, pts in _ll_rings(el):
        if len(pts) < 2:
            continue
        xy = [fr.xy(lon, lat) for lon, lat in pts]
        parts["inner" if role == "inner" else "outer"].append(xy)

    def polys(lines):
        closed = [Polygon(l) for l in lines if len(l) >= 4 and l[0] == l[-1]]
        open_ = [LineString(l) for l in lines if not (len(l) >= 4 and l[0] == l[-1])]
        if open_:
            closed += list(polygonize(linemerge(open_)))
        good = [p if p.is_valid else p.buffer(0) for p in closed]
        return unary_union([p for p in good if not p.is_empty]) if good else None
    if el["type"] == "way":
        pts = parts["outer"][0] if parts["outer"] else []
        if len(pts) < 4 or pts[0] != pts[-1]:
            return None
    outer = polys(parts["outer"])
    if outer is None or outer.is_empty:
        return None
    inner = polys(parts["inner"])
    return outer.difference(inner) if inner is not None and not inner.is_empty else outer


COAST_END_M = 300.0     # a coastline that stops this near the tile's edge goes on to it


def to_the_edge(coast_lines, box):
    """The coastline with its loose ends just inside the box carried on to its edge: the next OSM way lies wholly outside
    the box asked for, so it is not in the answer, and a coast that stops 5 m short does not part land from sea (Bergen,
    2026-12-30: the whole tile became sea)."""
    import collections
    from shapely.geometry import LineString, Point
    ends = collections.Counter(q for ln in coast_lines for q in (ln.coords[0], ln.coords[-1]))
    more = []
    for ln in coast_lines:
        for q, first in ((ln.coords[0], True), (ln.coords[-1], False)):
            if ends[q] > 1 or not box.contains(Point(q)) or box.exterior.distance(Point(q)) > COAST_END_M:
                continue
            e = box.exterior.interpolate(box.exterior.project(Point(q)))
            out = (e.x + (e.x - q[0]) * 0.01, e.y + (e.y - q[1]) * 0.01)       # just past the edge
            more.append(LineString([out, q] if first else [q, out]))
    return list(coast_lines) + more


def sea_faces(coast_lines, box):
    """The parts of box (a shapely polygon) that are sea: the box split by the coastline pieces (OSM: land on the
    left of the way's direction, the sea on its right), each part judged on its coastline edges. Without a coastline
    through the box: no sea."""
    from shapely.geometry import LineString, Point
    from shapely.ops import polygonize, unary_union
    pieces = []
    for ln in to_the_edge(coast_lines, box):
        g = ln.intersection(box)
        for p in getattr(g, "geoms", [g]):
            if p.geom_type == "LineString" and p.length > 0:
                pieces.append(p)
    if not pieces:
        return []
    faces = list(polygonize(unary_union(pieces + [box.exterior])))
    coast = unary_union(pieces)
    out = []
    for f in faces:
        votes = 0
        edges = [e for r in [f.exterior] + list(f.interiors) for e in zip(list(r.coords), list(r.coords)[1:])]
        for a, b in edges:
            mx, my = (a[0] + b[0]) / 2, (a[1] + b[1]) / 2
            if coast.distance(Point(mx, my)) > 0.01 or math.hypot(b[0] - a[0], b[1] - a[1]) < 0.05:
                continue
            ln = min(pieces, key=lambda p: p.distance(Point(mx, my)))
            d = ln.project(Point(mx, my))
            p0, p1 = ln.interpolate(max(0.0, d - 0.5)), ln.interpolate(min(ln.length, d + 0.5))
            dx, dy = p1.x - p0.x, p1.y - p0.y
            n = math.hypot(dx, dy)
            if n == 0:
                continue
            rx, ry = dy / n, -dx / n            # the right of the way's direction (x east, y north)
            eps = min(0.2, 0.25 * math.hypot(b[0] - a[0], b[1] - a[1]))
            if f.contains(Point(mx + eps * rx, my + eps * ry)):
                votes += 1
            elif f.contains(Point(mx - eps * rx, my - eps * ry)):
                votes -= 1
        if votes > 0:
            out.append(f)
    return out


def water_layers(osm, fr, box):
    """(sea [polygons], [(polygon, kind, navigable-by-tag or None)]) in the tile's metres from the Overpass answer."""
    from shapely.geometry import LineString
    coast, bodies = [], []
    for el in osm.get("elements", []):
        t = el.get("tags") or {}
        if t.get("natural") == "coastline" and el["type"] == "way" and el.get("geometry"):
            pts = [fr.xy(p["lon"], p["lat"]) for p in el["geometry"]]
            if len(pts) >= 2:
                coast.append(LineString(pts))
            continue
        kind = None
        if t.get("natural") == "water":
            kind = t.get("water") or "water"
        elif t.get("waterway") in ("riverbank", "dock"):
            kind = {"riverbank": "river", "dock": "dock"}[t["waterway"]]
        if kind is None:
            continue
        g = area_of(el, fr)
        if g is None or g.is_empty:
            continue
        g = g.intersection(box)
        if g.is_empty or g.area < 1.0:
            continue
        nav = True if kind in NAVIGABLE_WATER else False if kind in NOT_NAVIGABLE else None
        bodies.append((g, kind, nav))
    return sea_faces(coast, box), bodies


def navigable_union(sea, bodies):
    """The navigable water: the sea, water tagged as river, harbour, dock, canal ..., and untyped water of at least
    NAVIGABLE_MIN_KM2 touching those (a port basin mapped without its kind)."""
    from shapely.ops import unary_union
    nav = list(sea) + [g for g, _, n in bodies if n]
    u = unary_union(nav) if nav else None
    for g, _, n in bodies:
        if n is None and g.area / 1e6 >= NAVIGABLE_MIN_KM2 and u is not None and g.buffer(10.0).intersects(u):
            nav.append(g)
    return unary_union(nav) if nav else None


# -- grids -----------------------------------------------------------------------------------------------------------

def rasterize(geom, x0, y1, cell, shape):
    """Boolean grid (north up) of a shapely (Multi)Polygon's interior in the tile's metres."""
    from PIL import Image, ImageDraw
    h, w = shape
    img = Image.new("1", (w, h), 0)
    d = ImageDraw.Draw(img)
    if geom is None or geom.is_empty:
        return np.zeros(shape, bool)

    def px(ring):
        return [((x - x0) / cell, (y1 - y) / cell) for x, y in ring.coords]
    for p in getattr(geom, "geoms", [geom]):
        if p.geom_type != "Polygon" or p.is_empty:
            continue
        d.polygon(px(p.exterior), fill=1)
        for hole in p.interiors:
            d.polygon(px(hole), fill=0)
    return np.array(img, dtype=bool)


def bilinear(lat0, lon0, dlat, dlon, z, lat, lon):
    """Bilinear sample of a regular lat/lon grid z (rows from lat0 by dlat, columns from lon0 by dlon; NaN where
    missing) at points; NaN off the grid or where a corner is NaN."""
    fy = (np.asarray(lat) - lat0) / dlat
    fx = (np.asarray(lon) - lon0) / dlon
    ny, nx = z.shape
    ok = (fy >= 0) & (fy <= ny - 1) & (fx >= 0) & (fx <= nx - 1)
    fy, fx = np.clip(fy, 0, ny - 1.000001), np.clip(fx, 0, nx - 1.000001)
    i, j = np.floor(fy).astype(int), np.floor(fx).astype(int)
    i1, j1 = np.minimum(i + 1, ny - 1), np.minimum(j + 1, nx - 1)
    ty, tx = fy - i, fx - j
    v = (z[i, j] * (1 - tx) * (1 - ty) + z[i, j1] * tx * (1 - ty) + z[i1, j] * (1 - tx) * ty + z[i1, j1] * tx * ty)
    return np.where(ok, v, np.nan)


def parse_gebco_csv(text):
    """ERDDAP's griddap CSV (latitude, longitude, elevation; a units row) as (lat0, lon0, dlat, dlon, z)."""
    rows = [r.split(",") for r in text.strip().splitlines()[2:] if r.count(",") == 2]
    a = np.array([[float(x) if x not in ("", "NaN") else np.nan for x in r] for r in rows])
    lats, lons = np.unique(a[:, 0]), np.unique(a[:, 1])
    z = np.full((lats.size, lons.size), np.nan)
    z[np.searchsorted(lats, a[:, 0]), np.searchsorted(lons, a[:, 1])] = a[:, 2]
    dlat = float(np.median(np.diff(lats))) if lats.size > 1 else 1.0
    dlon = float(np.median(np.diff(lons))) if lons.size > 1 else 1.0
    return float(lats[0]), float(lons[0]), dlat, dlon, z


def fetch_gebco(b, pad=0.02):
    import requests
    s, w, n, e = b
    q = f"elevation%5B({s - pad}):({n + pad})%5D%5B({w - pad}):({e + pad})%5D"
    for i in range(4):
        r = requests.get(f"{GEBCO}?{q}", headers=UA, timeout=180)
        if r.status_code == 200:
            return parse_gebco_csv(r.text)
        time.sleep(10 * (i + 1))
    r.raise_for_status()


def fetch_emodnet(b, pad=0.02):
    """EMODnet's DTM mean depth over the box as (lat0, lon0, dlat, dlon, z) (rows from the south), or None outside
    Europe or when the service has nothing there. Needs tifffile."""
    s, w, n, e = b
    if not (EUROPE[0] <= s and n <= EUROPE[2] and EUROPE[1] <= w and e <= EUROPE[3]):
        return None
    import requests
    import tifffile
    params = [("service", "WCS"), ("version", "2.0.1"), ("request", "GetCoverage"), ("coverageId", "emodnet__mean"),
              ("format", "image/tiff"), ("subset", f"Lat({s - pad},{n + pad})"), ("subset", f"Long({w - pad},{e + pad})")]
    r = requests.get(EMODNET, params=params, headers=UA, timeout=180)
    if r.status_code != 200 or r.content[:4] not in (b"II*\x00", b"MM\x00*"):
        return None
    with tifffile.TiffFile(io.BytesIO(r.content)) as tf:
        page = tf.pages[0]
        tags = {tg.code: tg.value for tg in page.tags.values()}
        z = page.asarray().astype("float64")
    if z.ndim > 2:
        z = z[..., 0]
    z[~np.isfinite(z) | (np.abs(z) > 1e20)] = np.nan
    if 34264 in tags:
        m = tags[34264]
        lon0, lat_top, dlon, dlat = float(m[3]), float(m[7]), float(m[0]), float(-m[5])
    else:
        sc, tp = tags[33550], tags[33922]
        lon0, lat_top, dlon, dlat = float(tp[3] - tp[0] * sc[0]), float(tp[4] + tp[1] * sc[1]), float(sc[0]), float(sc[1])
    # cell centres, rows turned to run from the south
    return lat_top - dlat * (z.shape[0] - 0.5), lon0 + dlon / 2, dlat, dlon, z[::-1]


def _box(a, r):
    return porttile._box(a, r)


def smooth_from(height, good, where, cell, over_m):
    """height inside `where` replaced by the mean of the `good` cells over about over_m (two box passes), where any
    reach; the rest unchanged. Returns (new height, which cells changed)."""
    r = max(1, int(round(over_m / 2 / cell)))
    h = np.where(good, height, 0.0).astype(float)
    w = good.astype(float)
    num, den = _box(_box(h, r), r), _box(_box(w, r), r)
    take = where & (den > 0)
    out = height.copy()
    out[take] = num[take] / den[take]
    return out, take


# -- the tile --------------------------------------------------------------------------------------------------------

def fetch(lat, lon, size_km, out, slug=None, log=print, skip=()):
    """Pull the tile's open data into out: osm.json (water, coastline and port objects), osm_port.geojson (the port
    objects as the Dutch tiles have them), bed_*.npz (the bed grids), dem.npz (the terrain tiles), coverage.json."""
    from . import realworld
    out = Path(out).expanduser()
    out.mkdir(parents=True, exist_ok=True)
    b = box_latlon(lat, lon, size_km)
    fr = Frame(utm_epsg(lat, lon))
    xs, ys = zip(*(fr.xy(x, y) for y in (b[0], b[2]) for x in (b[1], b[3])))
    cov = {"tile": slug or out.name, "kind": "world", "centre": [lat, lon], "size_km": size_km, "box_latlon": list(b),
           "crs": fr.crs, "box_xy": [round(min(xs), 1), round(min(ys), 1), round(max(xs), 1), round(max(ys), 1)],
           "pulled": time.strftime("%Y-%m-%dT%H:%M:%S%z"), "sources": {}}
    old = json.loads((out / "coverage.json").read_text()) if (out / "coverage.json").exists() else {}
    cov["sources"] = dict(old.get("sources", {})) if skip else {}
    if "osm" not in skip:
        data = fetch_osm(b, log)
        (out / "osm.json").write_text(json.dumps(data, separators=(",", ":")))
        feats, kinds = [], {}
        for e in data.get("elements", []):
            t = e.get("tags") or {}
            if t.get("natural") in ("coastline", "water") or t.get("waterway") == "riverbank":
                continue
            if e["type"] == "node":
                g = {"type": "Point", "coordinates": [e["lon"], e["lat"]]}
            elif e.get("geometry"):
                pts = [[p["lon"], p["lat"]] for p in e["geometry"]]
                closed = len(pts) > 3 and pts[0] == pts[-1]
                g = {"type": "Polygon", "coordinates": [pts]} if closed else {"type": "LineString", "coordinates": pts}
            else:
                continue
            feats.append({"type": "Feature", "id": f"{e['type']}/{e['id']}", "properties": t, "geometry": g})
            k = t.get("man_made") or ("seamark:" + t["seamark:type"] if "seamark:type" in t else None) or \
                t.get("landuse") or t.get("industrial") or t.get("waterway") or ("mooring" if "mooring" in t else "other")
            kinds[k] = kinds.get(k, 0) + 1
        (out / "osm_port.geojson").write_text(json.dumps({"type": "FeatureCollection", "features": feats}))
        cov["sources"]["osm"] = {"elements": len(data.get("elements", [])), "port_objects": len(feats),
                                 "kinds": dict(sorted(kinds.items(), key=lambda x: -x[1])), "licence": "ODbL"}
    if "dem" not in skip:
        d = realworld._terrarium(b, zoom=14)
        d.meta["source"] = "terrarium"
        d.save(out / "dem.npz")
        cov["sources"]["land"] = {"file": "dem.npz", "zoom": 14, "datum": "MSL (EGM96)",
                                  "name": "AWS Terrain Tiles (Mapzen Terrarium: SRTM, national DEMs, ...)"}
        log("land: AWS Terrain Tiles, zoom 14")
    if "bed" not in skip:
        g = fetch_gebco(b)
        np.savez_compressed(out / "bed_gebco.npz", lat0=g[0], lon0=g[1], dlat=g[2], dlon=g[3], z=g[4])
        cov["sources"]["gebco"] = {"file": "bed_gebco.npz", "cells": int(np.isfinite(g[4]).sum()),
                                   "cell_deg": round(g[2], 6), "datum": "MSL",
                                   "name": "GEBCO 2020 Grid (NOAA CoastWatch ERDDAP GEBCO_2020)",
                                   "licence": "public domain, credit 'GEBCO Compilation Group (2020) GEBCO 2020 Grid'"}
        log(f"bed: GEBCO {g[4].shape}")
        try:
            em = fetch_emodnet(b)
        except Exception as err:  # noqa: BLE001 - EMODnet down or no tifffile: GEBCO alone
            log(f"bed: EMODnet failed ({type(err).__name__}: {err}); GEBCO alone")
            em = None
        if em is not None and np.isfinite(em[4]).any():
            np.savez_compressed(out / "bed_emodnet.npz", lat0=em[0], lon0=em[1], dlat=em[2], dlon=em[3], z=em[4])
            cov["sources"]["emodnet"] = {"file": "bed_emodnet.npz", "cells": int(np.isfinite(em[4]).sum()),
                                         "cell_deg": round(em[2], 6), "datum": "LAT (not shifted to MSL)",
                                         "name": "EMODnet Bathymetry DTM (mean)", "licence": "CC-BY 4.0 (EMODnet)"}
            log(f"bed: EMODnet {em[4].shape}")
        elif (out / "bed_emodnet.npz").exists():
            (out / "bed_emodnet.npz").unlink()
    (out / "coverage.json").write_text(json.dumps(cov, indent=1))
    log(f"coverage: {out / 'coverage.json'}")
    return cov


def build_water(folder, log=print, dredged_m=None):
    """water_5m.npz (as tools/port_water.py writes it, plus `crs` and `sea_level`), water_map.geojson (the navigable
    water in lon/lat: the generated map's own water, scenery.py) and water.json (areas and shares by source) from
    what fetch() pulled. dredged_m: the known depth of a dredged canal, for its water clear of the banks."""
    import shapely
    from shapely.geometry import box as shp_box, mapping
    from . import realworld
    d = Path(folder).expanduser()
    cov = json.loads((d / "coverage.json").read_text())
    fr = Frame(int(cov["crs"].split(":")[1]))
    bx0, by0, bx1, by1 = cov["box_xy"]
    x0, y1 = math.floor(bx0 / CELL_M) * CELL_M, math.ceil(by1 / CELL_M) * CELL_M
    nx, ny = int(math.ceil((bx1 - x0) / CELL_M)), int(math.ceil((y1 - by0) / CELL_M))
    shape = (ny, nx)
    box = shp_box(x0, y1 - ny * CELL_M, x0 + nx * CELL_M, y1)
    osm = json.loads((d / "osm.json").read_text())
    sea, bodies = water_layers(osm, fr, box)
    from shapely.ops import unary_union
    all_water = unary_union(list(sea) + [g for g, _, _ in bodies]) if (sea or bodies) else None
    nav = navigable_union(sea, bodies)
    water = rasterize(all_water, x0, y1, CELL_M, shape)
    navigable = rasterize(nav, x0, y1, CELL_M, shape) & water
    # every cell's lat/lon
    cx = x0 + (np.arange(nx) + 0.5) * CELL_M
    cy = y1 - (np.arange(ny) + 0.5) * CELL_M
    gx, gy = np.meshgrid(cx, cy)
    lon, lat = fr.lonlat(gx, gy)
    lon, lat = np.asarray(lon), np.asarray(lat)
    height = np.full(shape, np.nan, dtype="float64")
    src = np.zeros(shape, np.uint8)
    # land: the terrain tiles, at least LAND_FLOOR_M
    dem = realworld.Dem.load(d / "dem.npz")
    land = ~water
    hz = np.asarray(dem.sample(lat[land], lon[land]), dtype="float64")
    raised = int((hz < LAND_FLOOR_M).sum())
    height[land] = np.maximum(hz, LAND_FLOOR_M)
    src[land] = porttile.SRC_LAND_TILES
    # the bed in navigable water: EMODnet, else GEBCO
    bed, bsrc = np.full(shape, np.nan), np.zeros(shape, np.uint8)
    for name, code in (("bed_emodnet.npz", porttile.SRC_BED_EMODNET), ("bed_gebco.npz", porttile.SRC_BED_GEBCO)):
        if not (d / name).exists():
            continue
        g = np.load(d / name)
        v = bilinear(float(g["lat0"]), float(g["lon0"]), float(g["dlat"]), float(g["dlon"]), g["z"], lat, lon)
        take = navigable & np.isnan(bed) & np.isfinite(v) & (v <= -BED_MIN_DEPTH_M)
        bed[take], bsrc[take] = v[take], code
    measured = navigable & np.isfinite(bed)
    height[measured], src[measured] = bed[measured], bsrc[measured]
    # navigable water whose coarse cell lies over the shore: the deeper beds round it, smoothed (estimated)
    gap = navigable & ~measured
    est, took = smooth_from(np.where(measured, bed, 0.0), measured, gap, CELL_M, BED_SMOOTH_M)
    height[took], src[took] = np.minimum(est[took], -BED_MIN_DEPTH_M), porttile.SRC_BED_ESTIMATED
    left = navigable & np.isnan(height)
    height[left], src[left] = BED_ASSUMED_M, porttile.SRC_BED_ASSUMED
    if dredged_m:           # a dredged canal: the coarse beds (about 450 m cells) cannot see it
        r = int(round(DREDGED_BANK_M / CELL_M))
        cut = (_box(navigable.astype(float), r) >= (2 * r + 1) ** 2 - 0.5) & (height > -dredged_m)
        height[cut], src[cut] = -dredged_m, porttile.SRC_BED_ASSUMED
    np.savez_compressed(d / "water_5m.npz", height=height.astype("float32"), source=src, water=water,
                        navigable=navigable, x0=x0, y1=y1, cell=CELL_M, crs=fr.crs, sea_level=0.0)
    # the navigable water in lon/lat for the map
    if nav is not None and not nav.is_empty:
        ll = shapely.transform(nav.simplify(1.0), lambda c: np.column_stack(fr.lonlat(c[:, 0], c[:, 1])))
        fc = {"type": "FeatureCollection", "features": [{"type": "Feature", "properties": {"kind": "navigable",
                                                                                          "level_m": 0.0},
                                                        "geometry": mapping(ll)}]}
    else:
        fc = {"type": "FeatureCollection", "features": []}
    (d / "water_map.geojson").write_text(json.dumps(fc))
    a = CELL_M * CELL_M / 1e6
    stats = {"tile": cov["tile"], "crs": fr.crs, "grid": {"shape": list(shape), "cell_m": CELL_M},
             "box_km2": round(nx * ny * a, 2), "water_km2": round(float(water.sum()) * a, 2),
             "navigable_km2": round(float(navigable.sum()) * a, 2), "sea_km2": round(sum(g.area for g in sea) / 1e6, 2),
             "water_bodies": len(bodies), "heights_m": "above mean sea level (the sea at 0)",
             "land_raised_to_floor_share": round(raised / max(1, int(land.sum())), 4), "land_floor_m": LAND_FLOOR_M,
             "navigable_by_bed_source_km2": {porttile.SOURCES[k]: round(float(((src == k) & navigable).sum()) * a, 3)
                                            for k in (porttile.SRC_BED_EMODNET, porttile.SRC_BED_GEBCO,
                                                      porttile.SRC_BED_ESTIMATED, porttile.SRC_BED_ASSUMED)},
             "assumed": {"bed_min_depth_m": BED_MIN_DEPTH_M, "bed_assumed_m": BED_ASSUMED_M,
                         "bed_smooth_m": BED_SMOOTH_M, "dredged_m": dredged_m},
             "bed_range_m": ([round(float(np.nanmin(height[navigable])), 2), round(float(np.nanmax(height[navigable])), 2)]
                             if navigable.any() else None)}
    (d / "water.json").write_text(json.dumps(stats, indent=1))
    log(json.dumps(stats))
    return stats


# -- the fairway -----------------------------------------------------------------------------------------------------

FAIRWAY_CLEAR_M = 30.0      # a fairway keeps at least this far from the bank
FAIRWAY_SAMPLE_M = 10.0
SEAMARK_LINES = ("recommended_track", "navigation_line")


def clear_water(tile, clear_m):
    """Boolean grid: navigable cells with navigable water all round them for clear_m (a square window)."""
    r = max(1, int(round(clear_m / tile.cell)))
    nav = tile.navigable.astype(float)
    return _box(nav, r) >= (2 * r + 1) ** 2 - 0.5


def _runs(ok):
    """[(start, end)] of the True runs of a 1-D bool array (end exclusive)."""
    d = np.diff(np.concatenate([[0], ok.astype(int), [0]]))
    return list(zip(np.where(d == 1)[0], np.where(d == -1)[0]))


def channel_line(tile, box_xy, clear_m=FAIRWAY_CLEAR_M, step_deg=5.0, offset_m=40.0):
    """The longest straight line through the box (x0, y0, x1, y1, tile metres) that keeps clear_m from the bank
    (a channel's centreline, roughly): ((xa, ya), (xb, yb), length m) or None."""
    ok = clear_water(tile, clear_m)
    x0, y0, x1, y1 = box_xy
    cxm, cym = (x0 + x1) / 2, (y0 + y1) / 2
    half = math.hypot(x1 - x0, y1 - y0) / 2
    t = np.arange(-half, half, FAIRWAY_SAMPLE_M)
    best = None
    for deg in np.arange(0.0, 180.0, step_deg):
        ux, uy = math.cos(math.radians(deg)), math.sin(math.radians(deg))
        for off in np.arange(-half, half, offset_m):
            px, py = cxm + t * ux - off * uy, cym + t * uy + off * ux
            inside = (px >= x0) & (px <= x1) & (py >= y0) & (py <= y1)
            j = np.floor((px - tile.x0) / tile.cell).astype(int)
            i = np.floor((tile.y1 - py) / tile.cell).astype(int)
            good = inside & (i >= 0) & (i < tile.ny) & (j >= 0) & (j < tile.nx)
            good[good] = ok[i[good], j[good]]
            for a, b in _runs(good):
                L = (b - a - 1) * FAIRWAY_SAMPLE_M
                if best is None or L > best[2]:
                    best = ((float(px[a]), float(py[a])), (float(px[b - 1]), float(py[b - 1])), L)
    return best if best and best[2] > 0 else None


def seamark_line(tile, fr, box_xy, osm_port):
    """The longest OSM recommended track or navigation line inside the box that lies on navigable water (at least
    90 % of its samples): ((xa, ya), (xb, yb), length m) as its two ends, or None."""
    from shapely.geometry import LineString, box as shp_box
    area = shp_box(*box_xy)
    best = None
    for f in osm_port.get("features", []):
        p = f.get("properties") or {}
        g = f.get("geometry") or {}
        if p.get("seamark:type") not in SEAMARK_LINES or g.get("type") != "LineString":
            continue
        ln = LineString([fr.xy(lon, lat) for lon, lat in g["coordinates"]]).intersection(area)
        for part in getattr(ln, "geoms", [ln]):
            if part.geom_type != "LineString" or part.length < 100:
                continue
            s = np.arange(0, part.length, FAIRWAY_SAMPLE_M)
            pts = [part.interpolate(v) for v in s]
            wet = np.mean([tile.navigable_xy(q.x, q.y) for q in pts])
            if wet >= 0.9 and (best is None or part.length > best[2]):
                a, b = part.coords[0], part.coords[-1]
                best = ((a[0], a[1]), (b[0], b[1]), part.length)
    return best


LANE_MAX_OFF_M = 60.0


def lanes(tile, line, max_off=LANE_MAX_OFF_M, clear_m=15.0):
    """The two ship lanes either side of a fairway line: (offset m, [inbound ends], [outbound ends]): offset as far as
    both lanes keep clear_m from the bank, at most max_off (0: one lane for both ways)."""
    (xa, ya), (xb, yb), L = line
    ux, uy = (xb - xa) / max(L, 1e-6), (yb - ya) / max(L, 1e-6)
    nx, ny = uy, -ux                                   # the right of a->b
    ok = clear_water(tile, clear_m)

    def wet(off):
        s = np.linspace(0, 1, max(2, int(L / FAIRWAY_SAMPLE_M)))
        px, py = xa + s * (xb - xa) + off * nx, ya + s * (yb - ya) + off * ny
        j = np.floor((px - tile.x0) / tile.cell).astype(int)
        i = np.floor((tile.y1 - py) / tile.cell).astype(int)
        inside = (i >= 0) & (i < tile.ny) & (j >= 0) & (j < tile.nx)
        return inside.all() and ok[i, j].all()
    off = 0.0
    for o in np.arange(max_off, 0, -5.0):
        if wet(o) and wet(-o):
            off = float(o)
            break
    a_to_b = [(xa + off * nx, ya + off * ny), (xb + off * nx, yb + off * ny)]          # keeps right going a -> b
    b_to_a = [(xb - off * nx, yb - off * ny), (xa - off * nx, ya - off * ny)]
    return off, a_to_b, b_to_a


def inner_box(fr, bbox, margin_m=20.0):
    """The largest axis-aligned box in the tile's metres inside the lat/lon box (s, w, n, e) (the box is turned a
    little in UTM), less margin_m on every side: a route inside it is inside the map's box."""
    s, w, n, e = bbox
    (xsw, ysw), (xse, yse), (xnw, ynw), (xne, yne) = (fr.xy(w, s), fr.xy(e, s), fr.xy(w, n), fr.xy(e, n))
    return (max(xsw, xnw) + margin_m, max(ysw, yse) + margin_m, min(xse, xne) - margin_m, min(ynw, yne) - margin_m)


def clip_lane(pts, box_xy):
    """A lane [(x, y), (x, y)] cut to the box (its longest piece inside), so its ends lie in the map's box."""
    from shapely.geometry import LineString, box as shp_box
    g = LineString(pts).intersection(shp_box(*box_xy))
    parts = [p for p in getattr(g, "geoms", [g]) if p.geom_type == "LineString" and p.length > 0]
    if not parts:
        return pts
    c = max(parts, key=lambda p: p.length).coords
    return [tuple(c[0]), tuple(c[-1])]


LANE_KEEP_M = 10.0          # a lane that must change keeps a hull this far from the bank
LANE_STEP_M = 5.0


def lane_in_water(folder, route, ring, speed_mps, seconds, min_speed_mps):
    """A ship's whole outline on her straight lane (worldport.fairway: the lane keeps only its own line off the bank):
    route [[lat, lon], [lat, lon]], ring her outline [[forward, starboard], ...], seconds how long she sails in the
    trial. (route, speed) as they are when she stays in navigable water; else the lane's longest piece on which she
    keeps LANE_KEEP_M from the bank, at a speed at which it lasts the trial; None: no such piece at min_speed_mps."""
    d = Path(folder).expanduser()
    tile = porttile.PortTile(d)
    fr = Frame(int(tile.crs.split(":")[1]))
    (xa, ya), (xb, yb) = (fr.xy(lon, lat) for lat, lon in (route[0], route[-1]))
    length = math.hypot(xb - xa, yb - ya)
    ux, uy = (xb - xa) / length, (yb - ya) / length
    half = float(np.ptp(ring[:, 0])) / 2.0
    pts = []
    for p, q in zip(ring, np.roll(ring, -1, axis=0)):               # her outline, a point at least every cell
        k = np.linspace(0.0, 1.0, int(np.hypot(*(q - p)) / tile.cell) + 2)[:-1, None]
        pts.append(p + k * (q - p))
    pts = np.vstack(pts)
    px, py = xa + pts[:, 0] * ux + pts[:, 1] * uy, ya + pts[:, 0] * uy - pts[:, 1] * ux

    def wet(ok, m):
        """Per place m along the lane: her whole outline on cells that are ok."""
        j = np.floor((px + m[:, None] * ux - tile.x0) / tile.cell).astype(int)
        i = np.floor((tile.y1 - py - m[:, None] * uy) / tile.cell).astype(int)
        inside = (i >= 0) & (i < tile.ny) & (j >= 0) & (j < tile.nx)
        good = np.zeros(inside.shape, bool)
        good[inside] = ok[i[inside], j[inside]]
        return good.all(axis=1)
    sails = np.arange(0.0, speed_mps * seconds + LANE_STEP_M, LANE_STEP_M)  # past the lane's end she runs on
    if wet(tile.navigable, sails).all():
        return route, speed_mps
    m = np.arange(0.0, length - half, LANE_STEP_M)                  # up to her bow at the lane's end: she does not arrive
    runs = _runs(wet(clear_water(tile, LANE_KEEP_M), m)) if len(m) else []
    if not runs:
        return None
    a, b = max(runs, key=lambda r: r[1] - r[0])
    speed = min(speed_mps, (b - 1 - a) * LANE_STEP_M / seconds)
    if speed < min_speed_mps:
        return None
    lon, lat = fr.lonlat(xa + m[a] * ux, ya + m[a] * uy)
    start = route[0] if a == 0 else [round(float(lat), 6), round(float(lon), 6)]
    return [start, *route[1:]], speed


def deep_part(tile, min_depth_m):
    """The tile with only its navigable water of min_depth_m or deeper: what a ship of that draught may use."""
    deep = copy.copy(tile)
    deep.navigable = tile.navigable & (-np.asarray(tile.height) >= min_depth_m)
    return deep


CHANNEL_SIDE_M = 40.0       # a harbour's dredged channel reaches this far beyond the ships' lanes either side (assumed)
CHANNEL_ON_M = 400.0        # ... and this far past the lanes' ends, where a ship sails on out of the map (assumed)


def deepen_channel(folder, fw, depth_m):
    """The published depth of a harbour's dredged channel, laid along the fairway's lanes in the tile's bed, which the
    coarse open data cannot see (only deeper, only in navigable water; marked as assumed). Returns the area, km²."""
    from shapely.geometry import LineString
    from shapely.ops import unary_union
    d = Path(folder).expanduser()
    z = dict(np.load(d / "water_5m.npz"))
    fr = Frame(int(str(z["crs"]).split(":")[1]))
    strips = []
    for route in (fw["a_to_b"], fw["b_to_a"]):
        (xa, ya), (xb, yb) = (fr.xy(lon, lat) for lat, lon in (route[0], route[-1]))
        k = CHANNEL_ON_M / max(1.0, math.hypot(xb - xa, yb - ya))
        strips.append(LineString([(xa - k * (xb - xa), ya - k * (yb - ya)), (xb + k * (xb - xa), yb + k * (yb - ya))])
                      .buffer(CHANNEL_SIDE_M, cap_style="flat"))
    cut = rasterize(unary_union(strips), float(z["x0"]), float(z["y1"]), float(z["cell"]), z["height"].shape)
    cut &= z["navigable"] & (z["height"] > -depth_m)
    z["height"][cut], z["source"][cut] = -depth_m, porttile.SRC_BED_ASSUMED
    np.savez_compressed(d / "water_5m.npz", **z)
    km2 = round(float(cut.sum()) * float(z["cell"]) ** 2 / 1e6, 3)
    stats = json.loads((d / "water.json").read_text()) if (d / "water.json").exists() else {}
    stats["channel"] = {"depth_m": depth_m, "deepened_km2": km2, "side_m": CHANNEL_SIDE_M, "beyond_m": CHANNEL_ON_M}
    (d / "water.json").write_text(json.dumps(stats, indent=1))
    return km2


def least_depth(tile, route, beam=0.0):
    """(the least water depth on a route [[lat, lon], ...], metres along it) over a strip `beam` wide in a tile
    (porttile.PortTile); None where no part of the route lies on the tile's navigable water with a known bed."""
    fr = Frame(int(tile.crs.split(":")[1]))
    pts = [fr.xy(lon, lat) for lat, lon in route]
    least, at, done = None, 0.0, 0.0
    for (xa, ya), (xb, yb) in zip(pts, pts[1:]):
        length = math.hypot(xb - xa, yb - ya)
        if length <= 0:
            continue
        ux, uy = (xb - xa) / length, (yb - ya) / length
        s = np.linspace(0.0, length, int(length / tile.cell) + 2)
        for off in ((-beam / 2, 0.0, beam / 2) if beam else (0.0,)):
            j = np.floor((xa + s * ux + off * uy - tile.x0) / tile.cell).astype(int)
            i = np.floor((tile.y1 - ya - s * uy + off * ux) / tile.cell).astype(int)
            ok = (i >= 0) & (i < tile.ny) & (j >= 0) & (j < tile.nx)
            depth = np.full(len(s), np.inf)
            h = np.where(tile.navigable[i[ok], j[ok]], -np.asarray(tile.height)[i[ok], j[ok]], np.inf)
            depth[ok] = np.where(np.isfinite(h), h, np.inf)
            k = int(np.argmin(depth))
            if np.isfinite(depth[k]) and (least is None or depth[k] < least):
                least, at = float(depth[k]), done + float(s[k])
        done += length
    return None if least is None else (round(least, 1), round(at))


def fairway(folder, map_bbox, log=print, min_depth_m=None):
    """{"source", "length_m", "offset_m", "a_to_b": [[lat, lon], ...], "b_to_a": [...]} for the map's box (s, w, n,
    e): an OSM recommended track or navigation line where one crosses the map's water, else the channel's centreline
    (channel_line); None where no water clear of the banks crosses the map. min_depth_m: only water this deep."""
    d = Path(folder).expanduser()
    tile = porttile.PortTile(d)
    if min_depth_m:
        tile = deep_part(tile, min_depth_m)
    fr = Frame(int(tile.crs.split(":")[1]))
    box_xy = inner_box(fr, map_bbox)
    search = inner_box(fr, map_bbox, 20.0 + LANE_MAX_OFF_M)     # the line leaves room for its lanes either side
    osm_port = json.loads((d / "osm_port.geojson").read_text()) if (d / "osm_port.geojson").exists() else {}
    line, source = seamark_line(tile, fr, box_xy, osm_port), "osm_seamark"
    if line is None:
        line, source = channel_line(tile, search), "channel_centreline"
    if line is None:
        log("fairway: no water clear of the banks crosses the map")
        return None
    off, ab, ba = lanes(tile, line)
    ab, ba = clip_lane(ab, box_xy), clip_lane(ba, box_xy)

    def ll(pts):
        out = []
        for x, y in pts:
            lon, lat = fr.lonlat(x, y)
            out.append([round(float(lat), 6), round(float(lon), 6)])
        return out
    fw = {"source": source, "length_m": round(float(line[2]), 1), "offset_m": off, "a_to_b": ll(ab), "b_to_a": ll(ba)}
    log(f"fairway: {source}, {fw['length_m']:.0f} m, lanes {off:.0f} m either side")
    return fw


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    f = sub.add_parser("fetch")
    f.add_argument("--lat", type=float, required=True)
    f.add_argument("--lon", type=float, required=True)
    f.add_argument("--size-km", type=float, default=8.0)
    f.add_argument("--out", required=True)
    f.add_argument("--slug")
    f.add_argument("--skip", default="", help="comma list: osm,dem,bed")
    w = sub.add_parser("water")
    w.add_argument("folder")
    a = ap.parse_args(argv)
    if a.cmd == "fetch":
        fetch(a.lat, a.lon, a.size_km, a.out, a.slug, skip=set(filter(None, a.skip.split(","))))
    else:
        build_water(a.folder)
    return 0


if __name__ == "__main__":
    sys.exit(main())
