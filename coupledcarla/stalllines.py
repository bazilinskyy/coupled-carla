"""Stall lines on a baked twin's plain car parks.

A carla-digitaltwins twin draws an OSM car park (amenity=parking) as its own "parking" surface: plain dark asphalt
over the aerial photo, without the photo's painted bays. Coupled CARLA parks cars there in rows of stalls
(parking.lot_stalls), so from the air they stood scattered on a blank slab (EuropoortPort's car parks, looked at on
2026-12-22). Now every stall of such a car park gets its white side lines: one STALL_L long line along each long side
of the stall (parking.STALL_W x STALL_L, the grid the parked cars stand in), a line two stalls share laid once. Only
stalls that lie on one of the twin's own parking surfaces get lines: on a car park whose bays show in the aerial
photo (no parking surface there), painted lines would stand beside the photo's. Nor do stalls a kerb car of
parked.json stands on (a road through the car park whose BGT kerb stalls cross the lot's grid: parking.build leaves
those lot stalls empty); a first build without parked.json lays them, the next scenery build drops them. The lines
follow the stall grid of the map's parked.json (its version: parking.lot_stalls' grid moved LOT_MARGIN in from the
lot's edges in version 2); after tools/rebuild_parked.py, rebuild the stall lines too (scenery_features --fix on a
scenery.json without the layer, or mapbuild --scenery).

The twin's parking surfaces are read from maps/<map>/twin_parking.json ({"source": ..., "polygons": [[[x, y], ...],
...]} in CARLA coordinates), written by `python tools/twin_parking.py <Name>.twin/surfaces.geojson maps/<map>` (or
by mapbuild beside twin_buildings.json, from the twin's build folder). The lines are scenery (kind "marking", feature
"stall_lines", provenance generated/stall_grid: the layout is Coupled CARLA's, not the real bays), so they need no
re-bake; the mesh SM_CC_Any_StallLine (tools/street_props.stall_line: 5.0 m x 0.10 m, white, 6 mm) comes with the
CoupledCarla street content (CARLA 1.0). Line width 0.10 m: CROW's parking-bay marking (approximate).
"""
from __future__ import annotations

import json
import math
from pathlib import Path

MESH = "SM_CC_Any_StallLine"
LINE_W = 0.10           # m: a bay line's width (the mesh's)
ON_SURFACE_M = 0.3      # a stall may reach this far past the twin's parking surface (its outline is OSM's)
FILE = "twin_parking.json"


def twin_parking(mdir):
    """[shapely Polygon] of the twin's parking surfaces in CARLA coordinates (twin_parking.json); [] when none."""
    from shapely.geometry import Polygon
    f = Path(mdir) / FILE
    if not f.exists():
        return []
    out = []
    for ring in json.loads(f.read_text()).get("polygons") or []:
        if len(ring) >= 4:
            p = Polygon(ring)
            p = p if p.is_valid else p.buffer(0)
            if not p.is_empty:
                out.append(p)
    return out


def surfaces_from_geojson(path):
    """The parking surfaces of a twin's surfaces.geojson (TwinModel, OpenDRIVE coordinates: y up) as CARLA rings
    (y flipped): [[[x, y], ...]] (exterior rings; parts of a multipolygon each)."""
    data = json.loads(Path(path).read_text())
    rings = []
    for f in data.get("features") or []:
        if (f.get("properties") or {}).get("kind") != "parking":
            continue
        g = f.get("geometry") or {}
        if g.get("type") == "Polygon":
            polys = [g.get("coordinates") or []]
        elif g.get("type") == "MultiPolygon":
            polys = g.get("coordinates") or []
        else:
            polys = []
        for poly in polys:
            if poly and len(poly[0]) >= 4:
                rings.append([[round(x, 3), round(-y, 3)] for x, y, *_ in poly[0]])
    return rings


def write(mdir, rings, source):
    f = Path(mdir) / FILE
    f.write_text(json.dumps({"source": str(source), "polygons": rings}, separators=(",", ":")))
    return f


def kerb_cars(mdir, cat=None):
    """[shapely Polygon]: footprints of parked.json's kerb cars (not the car parks' own; a 9-field slot is a car's
    glass), sized by the catalogue (a 4.6 x 1.9 m car when it does not know the mesh); [] without parked.json."""
    from . import parking
    f = Path(mdir) / "parked.json"
    if not f.exists():
        return []
    d = json.loads(f.read_text())
    srcs, meshes = d.get("sources", parking.SOURCES), d.get("meshes", [])
    lots = {i for i, s in enumerate(srcs) if s in parking.LOT_SOURCES}
    out = []
    for s in d.get("slots", []):
        if len(s) != 8 or s[7] in lots:
            continue
        name = meshes[s[0]].rsplit(".", 1)[-1] if s[0] < len(meshes) else ""
        L, W = cat.size(name)[:2] if cat is not None and name in cat else (4.6, 1.9)
        out.append(parking._rect(s[1], s[2], L, W, s[4]))
    return out


def grid_version(mdir):
    """The stall grid of the map's parked cars: parked.json's version (parking.lot_stalls), today's without one."""
    from . import parking
    f = Path(mdir) / "parked.json"
    try:
        return int(json.loads(f.read_text()).get("version", 1)) if f.exists() else parking.VERSION
    except (ValueError, TypeError, AttributeError):
        return parking.VERSION


def lines(areas, surfaces, length=None, width=None, cars=(), version=None):
    """[(x, y, yaw)]: the side lines of every lot stall (parking.lot_stalls of the "lot"/"any" areas) that lies on a
    parking surface and holds none of the cars (kerb_cars): centre and heading (deg, CARLA) of each STALL_L line,
    each line once. version: the stall grid's (parking.lot_stalls; the map's parked cars', grid_version)."""
    from . import parking
    from shapely.ops import unary_union
    if not surfaces:
        return []
    L = parking.STALL_L if length is None else length
    W = parking.STALL_W if width is None else width
    surf = unary_union(surfaces).buffer(ON_SURFACE_M)
    cars = list(cars)
    out, seen = [], set()
    for poly, kind, _src in areas:
        if kind == "street" or not poly.intersects(surf):
            continue
        for _ri, _k, sx, sy, yaw0, _facing, _c in parking.lot_stalls(poly, version=version or parking.VERSION):
            stall = parking._rect(sx, sy, L, W, yaw0 + 90.0)
            if not surf.contains(stall):
                continue
            if cars:
                inner = stall.buffer(-0.2)
                if any(c.intersects(inner) for c in cars):
                    continue
            r = math.radians(yaw0)
            ux, uy = math.cos(r), math.sin(r)
            for side in (-1, 1):
                x, y = sx + side * ux * W / 2, sy + side * uy * W / 2
                key = (round(x * 5), round(y * 5))
                if key in seen:
                    continue
                seen.add(key)
                out.append((x, y, (yaw0 + 90.0) % 360.0))
    return out


def add_to_scenery(pl, cat, geo, mc, mdir, bgt_data=None, log=print, version=None):
    """scenery.build's hook (streetlook.add_to_scenery): the stall lines of the twin's plain car parks as kind
    "marking" items. version: the stall grid (default: that of the map's parked.json; a build that also places the
    parked cars passes parking.VERSION, the grid it is about to write). Returns {"marking_stall_line": n}."""
    from . import parking
    counts = {"marking_stall_line": 0}
    surfaces = twin_parking(mdir)
    if not surfaces or MESH not in cat:
        return counts
    osm = parking.osm_parking(mc["bbox"], Path(mdir) / "real" / "osm_parking.json", log) if mc.get("bbox") else {}
    for x, y, yaw in lines(parking._areas(osm or {}, bgt_data, geo), surfaces, cars=kerb_cars(mdir, cat),
                           version=version or grid_version(mdir)):
        pl.add("marking", MESH, x, y, yaw, 1.0, prov=("generated", "stall_grid"))
        counts["marking_stall_line"] += 1
    log(f"stall lines: {counts['marking_stall_line']} on {len(surfaces)} of the twin's plain car parks")
    return counts
