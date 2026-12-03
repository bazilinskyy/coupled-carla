"""The port objects of a port twin tile (docs/rotterdam_port.md) as one catalogue, from what tools/port_tile_data.py
pulled plus AHN's surface model: fairway marks, storage tanks, cranes, wind turbines and lighthouses, each with its
position, size and what it should look like, for the twin's export.

    python tools/port_objects.py ~/port-twin/maasmond

Writes into the tile folder:
  ahn_dsm_2m/             AHN 0.5 m surface model (PDOK WCS dsm_05m) sampled at 2 m, in 2 km tiles (cached)
  port_objects.json       {"marks", "tanks", "cranes", "crane_instances", "container_blocks", "light_structures",
                          "wind_turbines", "lighthouses", "summary"};
                          positions in RD New
                          (x, y) and WGS84 (lat, lon), heights in metres above the ground around the object
Sources and choices:
  marks          Rijkswaterstaat's fairway marks (CC0): floating buoys with their shape (obj_vorm: spits conical,
                 stomp can, spar, bol spherical, pilaar pillar), colour and pattern, topmark, light colour, rhythm and
                 period; fixed marks are lights (navigation lines, harbour lights, aviation lights on structures)
  tanks          BGT `overigbouwwerk` of type opslagtank (the register); diameter from the footprint's area, height
                 the 90th percentile of the surface model inside the footprint minus the ground (the median terrain
                 in a ring 3-12 m outside it; above 100 m: unknown); OSM's `height` where tagged (in the Maasmond all
                 20.0: a blanket value, no check)
  cranes         OSM `man_made=crane` outlines (crane:type); the outline's long side and heading from its minimum
                 rotated rectangle; `height_seen_m` the surface model's maximum inside it minus the ground (AHN sees the
                 portal at most), `height_m` at least a typical height for the role (assumed); ship-to-shore when
                 the outline is within 60 m of navigable water
  wind_turbines  BGT `overigbouwwerk` of type windturbine; tip height from the surface model within 25 m (often low:
                 lidar seldom hits the blades)
  lighthouses    OSM man_made=lighthouse, with OSM height where tagged
Needs numpy, tifffile, shapely, pyproj and requests.
"""
import argparse
import json
import math
import sys
import time
import zlib
from pathlib import Path

import numpy as np
from pyproj import Transformer
from shapely.geometry import Point, shape
import shapely

sys.path.insert(0, str(Path(__file__).resolve().parent))
import port_tile_data as ptd          # noqa: E402
from port_water import onto, read_grid  # noqa: E402

TO_RD = Transformer.from_crs("EPSG:4326", "EPSG:28992", always_xy=True)
TO_LL = Transformer.from_crs("EPSG:28992", "EPSG:4326", always_xy=True)
DSM_RES, DSM_TILE = 2.0, 2000.0
TANK_MAX_M = 100.0     # above this the footprint caught something else (a chimney, a crane): unknown
# cranes: lidar seldom hits a crane's boom, so the surface model sees the portal at most; the height is at least a
# typical one for the role (assumed, not from data): container ship-to-shore cranes about 50 m to the boom's hinge,
# yard gantries about 25 m, bulk (coal) cranes about 40 m
CRANE_TYPICAL_M = {"ship_to_shore": 50.0, "yard": 25.0, "coal_crane": 40.0, "crane": 20.0}
SHAPES = {"spits": "conical", "stomp": "can", "spar": "spar", "bol": "spherical", "Pilaar": "pillar",
          "pilaar": "pillar"}
COLOURS = {"Rood": "red", "Groen": "green", "Geel": "yellow", "Zwart": "black", "Wit": "white"}


def rd_geom(g):
    """A GeoJSON geometry (CRS84 or RD) as a shapely geometry in RD New."""
    s = shape(g)
    x, _ = s.representative_point().coords[0]
    return shapely.transform(s, lambda c: np.column_stack(TO_RD.transform(c[:, 0], c[:, 1]))) if abs(x) <= 180 else s


def latlon(x, y):
    lon, lat = TO_LL.transform(x, y)
    return round(lat, 7), round(lon, 7)


class Raster:
    """A north-up grid in RD New with nearest-cell lookups."""

    def __init__(self, a, x0, y1, cell):
        self.a, self.x0, self.y1, self.cell = a, x0, y1, cell

    def values(self, geom):
        """The cells whose centres lie in geom (a shapely polygon in RD)."""
        minx, miny, maxx, maxy = geom.bounds
        c0, c1 = int((minx - self.x0) / self.cell), int((maxx - self.x0) / self.cell) + 1
        r0, r1 = int((self.y1 - maxy) / self.cell), int((self.y1 - miny) / self.cell) + 1
        c0, r0 = max(c0, 0), max(r0, 0)
        c1, r1 = min(c1, self.a.shape[1]), min(r1, self.a.shape[0])
        if c1 <= c0 or r1 <= r0:
            return np.array([])
        from shapely import contains_xy
        xs = self.x0 + (np.arange(c0, c1) + 0.5) * self.cell
        ys = self.y1 - (np.arange(r0, r1) + 0.5) * self.cell
        X, Y = np.meshgrid(xs, ys)
        inside = contains_xy(geom, X, Y)
        v = self.a[r0:r1, c0:c1][inside]
        return v[np.isfinite(v)]


def dsm_tiles(s, box, out, log):
    """AHN's surface model at DSM_RES m over the box, fetched in DSM_TILE m tiles (kept in out), as one Raster."""
    out.mkdir(exist_ok=True)
    x0, y0, x1, y1 = box
    nx, ny = int(math.ceil((x1 - x0) / DSM_RES)), int(math.ceil((y1 - y0) / DSM_RES))
    a = np.full((ny, nx), np.nan, np.float32)
    tx = x0
    while tx < x1:
        ty = y0
        while ty < y1:
            bx1, by1 = min(tx + DSM_TILE, x1), min(ty + DSM_TILE, y1)
            p = out / f"dsm_{int(tx)}_{int(ty)}.tif"
            if not p.exists():
                ll = TO_LL.transform(tx, ty)
                ur = TO_LL.transform(bx1, by1)
                b = (ll[1], ll[0], ur[1], ur[0])            # lat/lon box of the tile, for wcs_get's rd_box
                err = ptd.wcs_get(s, ptd.AHN_WCS, "dsm_05m", b, DSM_RES, p)
                if err:
                    log(f"dsm tile {p.name}: {err}")
                    ty += DSM_TILE
                    continue
            g = onto(p, (x0, y0, x1, y1), (ny, nx))
            a = np.where(np.isnan(a), g.astype(np.float32), a)
            ty += DSM_TILE
        tx += DSM_TILE
    log(f"dsm: {np.isfinite(a).mean():.0%} of the box")
    return Raster(a, x0, y1, (x1 - x0) / nx)


def ground_around(dtm, geom, inner=3.0, outer=12.0):
    v = dtm.values(geom.buffer(outer).difference(geom.buffer(inner)))
    return float(np.median(v)) if len(v) else None


def _num(v):
    """'44,0' -> 44.0; None or unreadable -> None."""
    try:
        return float(str(v).replace(",", ".")) if v not in (None, "", "#", "X") else None
    except ValueError:
        return None


def light_structures(marks_):
    """The fixed marks grouped by position (within 2 m): one structure (a light tower, a beacon, a mast) carries one
    or more lights (a leading light, aviation and flood lights). Each: x, y, height_m (the highest light + 2 m, at
    least 5 m), colours (its daymark bands, top first), kind (leading_line | harbour | beacon | structure: aviation,
    flood and emergency lights sit on something else), lights (colour, height, rhythm, period, function, bearing)."""
    groups = []
    for m in (m for m in marks_ if m["kind"] == "light"):
        for g in groups:
            if abs(g["x"] - m["x"]) < 2 and abs(g["y"] - m["y"]) < 2:
                g["marks"].append(m)
                break
        else:
            groups.append({"x": m["x"], "y": m["y"], "marks": [m]})
    out = []
    for g in groups:
        fns = {m["function"] for m in g["marks"]}
        hs = [m["light"]["height_m"] for m in g["marks"] if m["light"] and m["light"].get("height_m")]
        kind = "leading_line" if "Lichtenlijn" in fns else "harbour" if fns & {"Havenlicht", "Oeverlicht", "Lichtopstand"} \
            else "beacon" if "Kribbaken" in fns else "structure"
        out.append({"id": g["marks"][0]["id"], "x": g["x"], "y": g["y"], "lat": g["marks"][0]["lat"],
                    "lon": g["marks"][0]["lon"], "kind": kind, "height_m": round(max([5.0] + [h + 2.0 for h in hs]), 1),
                    "height_known": bool(hs), "colours": next((m["colours"] for m in g["marks"] if m["colours"]), []),
                    "lights": [{"colour": (m["light"] or {}).get("colour"), "height_m": (m["light"] or {}).get("height_m"),
                                "rhythm": (m["light"] or {}).get("rhythm"), "period_s": (m["light"] or {}).get("period_s"),
                                "function": m["function"], "bearing_deg": (m["light"] or {}).get("bearing_deg"),
                                "name": m["name"]} for m in g["marks"]]})
    return out


def marks(d):
    out = []
    for f in json.loads((d / "marks.geojson").read_text())["features"]:
        p = f["properties"]
        g = f.get("geometry") or {}
        c = g["coordinates"][0] if g.get("type") == "MultiPoint" else g.get("coordinates")
        if not c:
            continue
        x, y = TO_RD.transform(c[0], c[1]) if abs(c[0]) <= 180 else c
        vorm = p.get("obj_vorm")
        colour = p.get("obj_kleur") or ""
        out.append({
            "id": p.get("benam_cod"), "name": p.get("benaming"), "x": round(x, 2), "y": round(y, 2),
            "lat": latlon(x, y)[0], "lon": latlon(x, y)[1],
            "kind": "buoy" if vorm in SHAPES else "light",
            "shape": SHAPES.get(vorm), "function": p.get("naut_funct"),
            "colours": [COLOURS[w.strip().capitalize()] for w in colour.replace(" repeterend", "").split("/")
                        if w.strip().capitalize() in COLOURS],     # "Rood/wit repeterend": red and white, repeated
            "pattern": {"Horizontaal": "horizontal bands", "Verticaal": "vertical stripes"}.get(p.get("kleurpatr"),
                                                                                            None),
            "topmark": None if p.get("tt_toptek") in (None, "X") else p.get("tt_toptek"),
            "light": None if (p.get("licht_klr") or p.get("licht_kl")) in (None, "X") else {   # buoys: licht_klr, fixed: licht_kl
                "colour": COLOURS.get(p.get("licht_klr") or p.get("licht_kl"), p.get("licht_klr") or p.get("licht_kl")),
                "rhythm": p.get("sign_kar"), "group": p.get("sign_groep"), "period_s": p.get("sign_perio"),
                "height_m": _num(p.get("licht_hgt")),
                "bearing_deg": _num(p.get("licht_rich")) or None},          # a leading line's direction
            "fairway": p.get("vaarwater"), "iala_category": p.get("iala_categorie"),
            "source": "Rijkswaterstaat Vaarwegmarkeringen (CC0)"})
    return out


def tanks(d, dsm, dtm, osm):
    osm_h = []
    for f in osm:
        p = f["properties"]
        if p.get("man_made") == "storage_tank" and p.get("height"):
            try:
                osm_h.append((rd_geom(f["geometry"]), float(str(p["height"]).split()[0].replace(",", "."))))
            except (ValueError, TypeError):
                pass
    out = []
    for f in json.loads((d / "bgt_overigbouwwerk.geojson").read_text())["features"]:
        if f["properties"].get("type") != "opslagtank":
            continue
        g = rd_geom(f["geometry"])
        if g.is_empty or g.area < 4:
            continue
        top = dsm.values(g)
        gnd = ground_around(dtm, g)
        h = float(np.percentile(top, 90)) - gnd if len(top) >= 3 and gnd is not None else None
        c = g.centroid
        oh = next((hh for og, hh in osm_h if og.contains(c)), None)
        out.append({"id": f["properties"].get("lokaal_id"), "x": round(c.x, 2), "y": round(c.y, 2),
                    "lat": latlon(c.x, c.y)[0], "lon": latlon(c.x, c.y)[1],
                    "diameter_m": round(2 * math.sqrt(g.area / math.pi), 2),
                    "roundness": round(4 * math.pi * g.area / g.length ** 2, 3),
                    "height_m": None if h is None or h < 1 or h > TANK_MAX_M else round(h, 1),
                    "ground_m_nap": None if gnd is None else round(gnd, 2),
                    "osm_height_m": oh, "source": "BGT overigbouwwerk opslagtank; height AHN DSM - DTM"})
    return out


def cranes(d, dsm, dtm, osm, water):
    out = []
    for f in osm:
        p = f["properties"]
        if p.get("man_made") != "crane":
            continue
        g = rd_geom(f["geometry"])
        if g.geom_type == "Point":
            fp = g.buffer(6.0)
        elif g.geom_type == "LineString":
            fp = g.buffer(4.0)
        else:
            fp = g
        rect = fp.minimum_rotated_rectangle
        xs, ys = rect.exterior.coords.xy
        sides = [(math.hypot(xs[i + 1] - xs[i], ys[i + 1] - ys[i]),
                  math.degrees(math.atan2(xs[i + 1] - xs[i], ys[i + 1] - ys[i])) % 180) for i in range(2)]
        long_side, heading = max(sides)
        short_side = min(s[0] for s in sides)
        top = dsm.values(fp)
        gnd = ground_around(dtm, fp)
        h = float(np.max(top)) - gnd if len(top) and gnd is not None else None
        c = fp.centroid
        near_water = water is not None and water(c.x, c.y, 60.0)
        kind = p.get("crane:type") or "crane"
        role = "ship_to_shore" if (near_water and kind == "gantry_crane") else \
            "yard" if kind == "gantry_crane" else kind.lower().replace(" ", "_")
        out.append({"id": f["id"], "x": round(c.x, 2), "y": round(c.y, 2), "lat": latlon(c.x, c.y)[0],
                    "lon": latlon(c.x, c.y)[1], "type": kind, "role": role, "geometry": g.geom_type,
                    "length_m": round(long_side, 1), "width_m": round(short_side, 1), "heading_deg": round(heading, 1),
                    "height_seen_m": None if h is None or h < 2 else round(h, 1),
                    "height_m": round(max(h or 0.0, CRANE_TYPICAL_M.get(role, 20.0)), 1),
                    "height_assumed": (h or 0.0) < CRANE_TYPICAL_M.get(role, 20.0),
                    "source": "OSM man_made=crane (ODbL); height AHN DSM - DTM, at least the role's typical height"})
    return out


YARD_PER_RUNWAY = 2         # yard gantries placed on each OSM crane runway (an outline over a container block)
RAIL_SPACING_M = 200.0      # bulk unloaders / quay cranes placed this far apart along an OSM crane rail line


def crane_instances(osm, cats, water_dir):
    """The cranes to place: one per OSM seamark crane point (a ship-to-shore crane, its boom towards the nearest
    navigable water); YARD_PER_RUNWAY yard gantries on each runway outline, spanning its width; along a crane rail
    line one crane every RAIL_SPACING_M (bulk unloaders on coal-crane rails, quay cranes on untyped rails), booms
    towards the water. Each entry: mesh (sts | yard | bulk), x, y (RD), yaw_deg (compass bearing of the boom or the
    span), span_m, height_m, and what was assumed."""
    by_id = {c["id"]: c for c in cats}
    out = []
    for f in osm:
        if f["properties"].get("man_made") != "crane" or f["id"] not in by_id:
            continue
        c = by_id[f["id"]]
        g = rd_geom(f["geometry"])
        if g.geom_type == "Point":
            yaw = water_dir(g.x, g.y) if water_dir else None
            out.append({"source": c["id"], "mesh": "sts", "x": round(g.x, 2), "y": round(g.y, 2),
                        "yaw_deg": None if yaw is None else round(yaw, 1), "span_m": 30.0,
                        "height_m": c["height_m"], "assumed": ["height"] * c["height_assumed"] +
                        (["boom direction"] if yaw is None else [])})
        elif g.geom_type == "Polygon":
            rect = g.minimum_rotated_rectangle
            xs, ys = rect.exterior.coords.xy
            p0, p1, p2 = np.array([xs[0], ys[0]]), np.array([xs[1], ys[1]]), np.array([xs[2], ys[2]])
            a, b = p1 - p0, p2 - p1
            rail, across = (a, b) if np.linalg.norm(a) >= np.linalg.norm(b) else (b, a)
            start = p0 if np.linalg.norm(a) >= np.linalg.norm(b) else p1
            span = float(np.linalg.norm(across))
            yaw = math.degrees(math.atan2(across[0], across[1])) % 360
            for k in range(YARD_PER_RUNWAY):
                q = start + rail * (k + 1) / (YARD_PER_RUNWAY + 1) + across / 2
                out.append({"source": c["id"], "mesh": "yard", "x": round(float(q[0]), 2), "y": round(float(q[1]), 2),
                            "yaw_deg": round(yaw, 1), "span_m": round(span, 1), "height_m": c["height_m"],
                            "assumed": ["placement on the runway"] + ["height"] * c["height_assumed"]})
        elif g.geom_type == "LineString":
            n = max(1, int(g.length // RAIL_SPACING_M))
            for k in range(n):
                s = (k + 0.5) * g.length / n
                q = g.interpolate(s)
                q2 = g.interpolate(min(s + 1.0, g.length)) if s + 1.0 <= g.length else g.interpolate(s - 1.0)
                rail_deg = math.degrees(math.atan2(q2.x - q.x, q2.y - q.y)) % 360
                yaw = water_dir(q.x, q.y) if water_dir else None
                mesh = "bulk" if c["role"] == "coal_crane" or yaw is None else "sts"
                # no water within 90 m: a stockyard machine (stacker-reclaimer), its boom across the rail
                out.append({"source": c["id"], "mesh": mesh, "x": round(q.x, 2), "y": round(q.y, 2),
                            "yaw_deg": round(yaw if yaw is not None else (rail_deg + 90) % 360, 1),
                            "span_m": 30.0, "height_m": c["height_m"],
                            "assumed": ["placement along the rail"] + ["height"] * c["height_assumed"] +
                            (["boom across the rail (stockyard)"] if yaw is None else [])})
    return out


BLOCK_END_M = 12.0          # each end of a yard runway: the transfer zone, left free of containers
SEGMENT_M = 4 * (12.19 + 0.4)   # a stack segment: four 40 ft bays
ROW_M = 2.44 + 0.30         # a container row with its gap
CRANE_LEG_M = 1.6           # kept clear inside each side of the crane span


def container_blocks(osm, cats):
    """The container stacks under the yard crane runways (automated stacking blocks): each runway outline filled with
    50 m segments of four 40 ft bays from one transfer zone to the other, as many rows as fit between the crane's legs
    (2-12). Each segment: x, y (its centre, RD), yaw_deg (compass bearing of the rails), rows, seed (which of the
    mesh variants: tools/port_mesh.py draws each with its own stack heights and colours). Stacks outside the runways
    (straddle-carrier and empty-container yards) are not covered."""
    by_id = {c["id"]: c for c in cats}
    out = []
    for f in osm:
        if f["properties"].get("man_made") != "crane" or f["id"] not in by_id or f["geometry"]["type"] != "Polygon":
            continue
        rect = rd_geom(f["geometry"]).minimum_rotated_rectangle
        xs, ys = rect.exterior.coords.xy
        p0, p1, p2 = np.array([xs[0], ys[0]]), np.array([xs[1], ys[1]]), np.array([xs[2], ys[2]])
        a, b = p1 - p0, p2 - p1
        rail, across, start = (a, b, p0) if np.linalg.norm(a) >= np.linalg.norm(b) else (b, a, p1)
        length, span = float(np.linalg.norm(rail)), float(np.linalg.norm(across))
        rows = int(min(12, max(2, (span - 2 * CRANE_LEG_M) // ROW_M)))
        usable = length - 2 * BLOCK_END_M
        n = int(usable // SEGMENT_M)
        if n < 1:
            continue
        u = rail / length
        yaw = math.degrees(math.atan2(u[0], u[1])) % 360
        first = BLOCK_END_M + (usable - n * SEGMENT_M) / 2 + SEGMENT_M / 2
        for k in range(n):
            q = start + u * (first + k * SEGMENT_M) + across / 2
            out.append({"source": f["id"], "x": round(float(q[0]), 2), "y": round(float(q[1]), 2),
                        "yaw_deg": round(yaw, 1), "rows": rows,
                        "seed": int(zlib.crc32(f"{f['id']}/{k}".encode()) % 4)})
    return out


def water_direction(d):
    """bearing(x, y): the compass bearing (degrees) from (x, y) towards the most navigable water within 20-90 m,
    or None when there is none (tools/port_water.py's layer)."""
    p = d / "water_5m.npz"
    if not p.exists():
        return None
    z = np.load(p)
    nav, x0, y1, cell = z["navigable"], float(z["x0"]), float(z["y1"]), float(z["cell"])
    dists = np.arange(20.0, 91.0, 5.0)

    def bearing(x, y):
        best, best_n = None, 0
        for deg in range(0, 360, 5):
            r = math.radians(deg)
            cs = ((x + np.sin(r) * dists - x0) / cell).astype(int)
            rs = ((y1 - (y + np.cos(r) * dists)) / cell).astype(int)
            ok = (cs >= 0) & (cs < nav.shape[1]) & (rs >= 0) & (rs < nav.shape[0])
            n = int(nav[rs[ok], cs[ok]].sum())
            if n > best_n:
                best, best_n = deg, n
        return float(best) if best is not None else None
    return bearing


def turbines(d, dsm, dtm):
    out = []
    for f in json.loads((d / "bgt_overigbouwwerk.geojson").read_text())["features"]:
        if f["properties"].get("type") != "windturbine":
            continue
        g = rd_geom(f["geometry"])
        c = g.centroid
        top = dsm.values(c.buffer(25.0))
        gnd = ground_around(dtm, c.buffer(8.0), 0.0, 20.0)
        h = float(np.max(top)) - gnd if len(top) and gnd is not None else None
        out.append({"id": f["properties"].get("lokaal_id"), "x": round(c.x, 2), "y": round(c.y, 2),
                    "lat": latlon(c.x, c.y)[0], "lon": latlon(c.x, c.y)[1],
                    "base_diameter_m": round(2 * math.sqrt(max(g.area, 1) / math.pi), 1),
                    "height_seen_m": None if h is None else round(h, 1),
                    "source": "BGT overigbouwwerk windturbine; height seen in AHN DSM (a lower bound)"})
    return out


def lighthouses(osm):
    out = []
    for f in osm:
        p = f["properties"]
        if p.get("man_made") != "lighthouse":
            continue
        c = rd_geom(f["geometry"]).centroid
        out.append({"id": f["id"], "name": p.get("name"), "x": round(c.x, 2), "y": round(c.y, 2),
                    "lat": latlon(c.x, c.y)[0], "lon": latlon(c.x, c.y)[1], "height_m": p.get("height"),
                    "colour": p.get("building:colour") or p.get("colour"), "source": "OSM man_made=lighthouse (ODbL)"})
    return out


def water_lookup(d):
    """near(x, y, r): navigable water within r metres, from tools/port_water.py's layer (None without it)."""
    p = d / "water_5m.npz"
    if not p.exists():
        return None
    z = np.load(p)
    nav, x0, y1, cell = z["navigable"], float(z["x0"]), float(z["y1"]), float(z["cell"])

    def near(x, y, r):
        k = int(r / cell)
        c, rr = int((x - x0) / cell), int((y1 - y) / cell)
        sub = nav[max(rr - k, 0):rr + k + 1, max(c - k, 0):c + k + 1]
        return bool(sub.any())
    return near


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("tile_dir")
    a = ap.parse_args(argv)
    d = Path(a.tile_dir).expanduser()
    log = lambda m: print(f"{time.strftime('%H:%M:%S')} {m}", flush=True)   # noqa: E731
    cov = json.loads((d / "coverage.json").read_text())
    box = cov["box_rd"]
    dsm = dsm_tiles(ptd.session(), box, d / "ahn_dsm_2m", log)
    shape_ = read_grid(d / "ahn_dtm_5m.tif").shape
    dtm = Raster(onto(d / "ahn_dtm_5m.tif", box, shape_), box[0], box[3], (box[2] - box[0]) / shape_[1])
    osm = json.loads((d / "osm_port.geojson").read_text())["features"]
    cat = {"tile": cov["tile"], "made": time.strftime("%Y-%m-%dT%H:%M:%S%z"), "crs": "EPSG:28992",
           "marks": marks(d), "tanks": tanks(d, dsm, dtm, osm),
           "cranes": cranes(d, dsm, dtm, osm, water_lookup(d)), "wind_turbines": turbines(d, dsm, dtm),
           "lighthouses": lighthouses(osm)}
    cat["crane_instances"] = crane_instances(osm, cat["cranes"], water_direction(d))
    cat["container_blocks"] = container_blocks(osm, cat["cranes"])
    cat["light_structures"] = light_structures(cat["marks"])

    def stat(xs, k):
        v = [x[k] for x in xs if x.get(k) is not None]
        return {"n": len(xs), "with_" + k: len(v), "median": round(float(np.median(v)), 1) if v else None,
                "max": round(float(np.max(v)), 1) if v else None}
    tank_check = [(t["height_m"], t["osm_height_m"]) for t in cat["tanks"] if t["height_m"] and t["osm_height_m"]]
    cat["summary"] = {
        "marks": {"buoys": sum(m["kind"] == "buoy" for m in cat["marks"]), "lights": sum(m["kind"] == "light" for m in cat["marks"]),
                  "shapes": {s: sum(m["shape"] == s for m in cat["marks"]) for s in sorted({m["shape"] for m in cat["marks"] if m["shape"]})}},
        "tanks": {**stat(cat["tanks"], "height_m"), "diameter_median": round(float(np.median([t["diameter_m"] for t in cat["tanks"]])), 1),
                  "vs_osm_height": {"n": len(tank_check), "median_diff_m": round(float(np.median([a - b for a, b in tank_check])), 1) if tank_check else None}},
        "cranes": {**stat(cat["cranes"], "height_seen_m"), "height_assumed": sum(c["height_assumed"] for c in cat["cranes"]), "roles": {r: sum(c["role"] == r for c in cat["cranes"]) for r in sorted({c["role"] for c in cat["cranes"]})}},
        "crane_instances": {m: sum(i["mesh"] == m for i in cat["crane_instances"]) for m in ("sts", "yard", "bulk")},
        "container_blocks": {"segments": len(cat["container_blocks"]),
                             "runways": len({s["source"] for s in cat["container_blocks"]}),
                             "rows": {r: sum(s["rows"] == r for s in cat["container_blocks"])
                                      for r in sorted({s["rows"] for s in cat["container_blocks"]})}},
        "light_structures": {k: sum(s["kind"] == k for s in cat["light_structures"])
                             for k in ("leading_line", "harbour", "beacon", "structure")},
        "wind_turbines": stat(cat["wind_turbines"], "height_seen_m"), "lighthouses": len(cat["lighthouses"])}
    (d / "port_objects.json").write_text(json.dumps(cat, indent=1, ensure_ascii=False))
    print(json.dumps(cat["summary"], indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
