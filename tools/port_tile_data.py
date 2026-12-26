"""Pulls the open data for a tile of the Rotterdam port twin (docs/rotterdam_port.md) and reports what each source
covers in its box, before an export with carla-digitaltwins' TwinModel.

    python tools/port_tile_data.py maasmond --out ~/port-twin/maasmond
    python tools/port_tile_data.py valletta_port --out ~/port-twin/valletta_port     # a port of experiments/ports.yaml

A tile outside the Netherlands (a slug of experiments/ports.yaml) is pulled from global open data instead
(coupledcarla/worldport.py: OSM water, coastline and port objects, the AWS Terrain Tiles, the EMODnet or GEBCO bed);
then tools/port_water.py makes its water layer the same way.

Writes into <out>:
  osm_port.geojson       OSM port objects (Overpass): cranes, storage tanks, silos, piers, quays, breakwaters, groynes,
                         lighthouses, wind turbines, bridges, locks, berths, moorings and every seamark
  marks.geojson          Rijkswaterstaat fairway marks, floating and fixed (PDOK OGC API, CC0): buoys, beacons, lights
  bgt_<layer>.geojson    BGT (PDOK OGC API): waterdeel, ondersteunendwaterdeel, kunstwerkdeel_vlak/_lijn (jetties,
                         pontoons, breakwaters), overigbouwwerk (storage tanks, wind turbines), scheiding_lijn/_vlak
                         (quay walls, sheet piles, bank protection)
  ahn_dtm_5m.tif         AHN terrain, 5 m (PDOK WCS dtm_05m, from the 0.5 m grid)
  bathy_<region>_5m.tif  Rijkswaterstaat bed levels, 5 m (WCS bodemhoogte_1mtr / 20mtr, CC0), every region touching the box;
                         the Rotterdam sea access channel is in LAT, the others in NAP
  photo_overview.jpg     PDOK aerial photo (WMS), 2048 px over the box
  coverage.json          counts, shares of the box covered, sizes
Data stay outside git (each source's licence: OSM ODbL, PDOK/RWS CC0 or CC-BY, 3DBAG CC-BY).
Needs requests, pyproj (and numpy + tifffile or rasterio for the grids' coverage; without them only file sizes).
"""
import argparse
import json
import math
import sys
import time
from pathlib import Path

import requests
from pyproj import Transformer

UA = "coupled-carla-port-twin/0.1 (https://github.com/bazilinskyy/coupled-carla)"
TILES = {   # (min lat, min lon, max lat, max lon), docs/rotterdam_port.md
    "maasmond": (51.94, 4.02, 52.00, 4.16),
    "nieuwe_waterweg": (51.90, 4.14, 51.97, 4.27),     # tile 2: the river channel to Maassluis, the Maeslantkering
    "europoort": (51.90, 4.02, 51.97, 4.20),
    "maasvlakte": (51.93, 3.96, 52.00, 4.06),
    "botlek_waalhaven": (51.86, 4.26, 51.93, 4.48),
}
OVERPASS = "https://overpass-api.de/api/interpreter"
PDOK = "https://api.pdok.nl"
MARKS = ("vaarweg_markeringen_drijvend_rd", "vaarweg_markeringen_vast_rd")
BGT = ("waterdeel", "ondersteunendwaterdeel", "kunstwerkdeel_vlak", "kunstwerkdeel_lijn", "overigbouwwerk",
       "scheiding_lijn", "scheiding_vlak")      # scheiding: quay walls (kademuur), sheet piles (damwand), bank protection
BAG3D_WFS = "https://data.3dbag.nl/api/BAG3D/wfs"
AHN_WCS = "https://service.pdok.nl/rws/ahn/wcs/v1_0"
BATHY = {"bodemhoogte_1mtr": "https://geo.rijkswaterstaat.nl/services/ogc/gdr/bodemhoogte_1mtr/ows",
         "bodemhoogte_20mtr": "https://geo.rijkswaterstaat.nl/services/ogc/gdr/bodemhoogte_20mtr/ows"}
PHOTO_WMS = "https://service.pdok.nl/hwh/luchtfotorgb/wms/v1_0"
RD = Transformer.from_crs("EPSG:4326", "EPSG:28992", always_xy=True)


def session():
    s = requests.Session()
    s.headers["User-Agent"] = UA
    return s


def rd_box(b):
    """(min x, min y, max x, max y) in RD New (EPSG:28992) around the lat/lon box."""
    xs, ys = zip(*(RD.transform(lon, lat) for lat in (b[0], b[2]) for lon in (b[1], b[3])))
    return min(xs), min(ys), max(xs), max(ys)


def box_km2(b):
    x0, y0, x1, y1 = rd_box(b)
    return (x1 - x0) * (y1 - y0) / 1e6


def osm(s, b, log):
    bb = f"{b[0]},{b[1]},{b[2]},{b[3]}"
    sel = ['nwr["man_made"~"^(crane|storage_tank|silo|pier|quay|breakwater|groyne|lighthouse|bridge|dolphin)$"]',
           'nwr["power"="generator"]["generator:source"="wind"]', 'nwr["waterway"~"^(lock_gate|dock)$"]',
           'nwr["lock"="yes"]', 'nwr["landuse"="port"]', 'nwr["industrial"~"^(port|container_terminal)$"]',
           'nwr["seamark:type"]', 'nwr["mooring"]']
    q = "[out:json][timeout:120];(" + "".join(f"{x}({bb});" for x in sel) + ");out geom;"
    for attempt in range(4):                # Overpass answers 429/502/504 when busy: wait and ask again
        r = s.post(OVERPASS, data={"data": q}, timeout=180)
        if r.status_code not in (429, 502, 503, 504):
            break
        log(f"osm: Overpass busy (HTTP {r.status_code}), again in {30 * (attempt + 1)} s")
        time.sleep(30 * (attempt + 1))
    r.raise_for_status()
    feats = []
    for e in r.json()["elements"]:
        if e["type"] == "node":
            g = {"type": "Point", "coordinates": [e["lon"], e["lat"]]}
        elif "geometry" in e:
            pts = [[p["lon"], p["lat"]] for p in e["geometry"]]
            closed = len(pts) > 3 and pts[0] == pts[-1]
            g = {"type": "Polygon", "coordinates": [pts]} if closed else {"type": "LineString", "coordinates": pts}
        else:
            continue
        feats.append({"type": "Feature", "id": f"{e['type']}/{e['id']}", "properties": e.get("tags", {}), "geometry": g})
    log(f"osm: {len(feats)} port objects")
    return {"type": "FeatureCollection", "features": feats}


def ogc_items(s, base, coll, b, log, limit=1000):
    url = f"{base}/collections/{coll}/items"
    params = {"bbox": f"{b[1]},{b[0]},{b[3]},{b[2]}", "limit": limit, "f": "json"}
    feats = []
    while url:
        r = s.get(url, params=params, headers={"Accept": "application/geo+json"}, timeout=120)
        r.raise_for_status()
        d = r.json()
        feats += d.get("features", [])
        url = next((l["href"] for l in d.get("links", []) if l.get("rel") == "next"), None)
        params = None                       # the next link carries them
    log(f"{coll}: {len(feats)} features")
    return {"type": "FeatureCollection", "features": feats}


def bag3d_hits(s, b):
    x0, y0, x1, y1 = rd_box(b)
    r = s.get(BAG3D_WFS, params={"service": "WFS", "version": "2.0.0", "request": "GetFeature", "typeNames": "BAG3D:lod13",
                                 "resultType": "hits", "bbox": f"{x0},{y0},{x1},{y1},EPSG:28992"}, timeout=120)
    r.raise_for_status()
    import re
    m = re.search(r'numberMatched="(\d+)"', r.text)
    return int(m.group(1)) if m else None


def wcs_get(s, url, cov, b, res_m, path, version="2.0.1", native_m=None):
    """A GeoTIFF of coverage `cov` over the box at about res_m metres (EPSG:28992)."""
    x0, y0, x1, y1 = rd_box(b)
    w, h = max(1, round((x1 - x0) / res_m)), max(1, round((y1 - y0) / res_m))
    ax, ay = axis_labels(s, url, cov, version)
    params = [("service", "WCS"), ("version", version), ("request", "GetCoverage"), ("coverageId", cov),
              ("format", "image/tiff"), ("subset", f"{ax}({x0},{x1})"), ("subset", f"{ay}({y0},{y1})")]
    r = s.get(url, params=params + [("scaleSize", f"{ax}({w}),{ay}({h})")], timeout=300)
    if r.status_code != 200 and native_m:       # no scaleSize (Rijkswaterstaat's GeoServer): scaleFactor instead
        r = s.get(url, params=params + [("scaleFactor", f"{native_m / res_m:g}")], timeout=300)
    if r.status_code != 200 or not r.content[:4] in (b"II*\x00", b"MM\x00*"):
        return f"HTTP {r.status_code}: {r.text[:200]}"
    Path(path).write_bytes(r.content)
    return None


def axis_labels(s, url, cov, version="2.0.1"):
    """The coverage's two axis names (AHN: x y; Rijkswaterstaat's bed levels: X Y)."""
    import re
    r = s.get(url, params={"service": "WCS", "version": version, "request": "DescribeCoverage", "coverageId": cov},
              timeout=120)
    m = re.search(r'axisLabels="(\S+) (\S+)"', r.text) if r.status_code == 200 else None
    return (m.group(1), m.group(2)) if m else ("x", "y")


def grid_stats(path):
    """(valid share, min, max) of a single-band GeoTIFF, or None without a reader."""
    try:
        import numpy as np
        try:
            import rasterio
            with rasterio.open(path) as src:
                a, nd = src.read(1).astype("float64"), src.nodata
        except ImportError:
            import tifffile
            a, nd = tifffile.imread(path).astype("float64"), None
        ok = np.isfinite(a) & (a > -1e30) & (a < 1e30)
        if nd is not None:
            ok &= a != nd
        ok &= a != -9999
        return (float(ok.mean()), float(a[ok].min()) if ok.any() else None, float(a[ok].max()) if ok.any() else None)
    except Exception:  # noqa: BLE001 - no reader: sizes only
        return None


def coverages(s, url):
    import re
    r = s.get(url, params={"service": "WCS", "request": "GetCapabilities", "version": "2.0.1"}, timeout=120)
    r.raise_for_status()
    return re.findall(r"<wcs:CoverageId>([^<]+)", r.text)


def save(path, obj):
    Path(path).write_text(json.dumps(obj))
    return Path(path).stat().st_size


def world_tile(slug, out, skip=""):
    """A port of experiments/ports.yaml from global open data (coupledcarla/worldport.py)."""
    import yaml
    root = Path(__file__).resolve().parent.parent
    sys.path.insert(0, str(root))
    from coupledcarla import worldport
    cat = yaml.safe_load((root / "experiments" / "ports.yaml").read_text())
    p = next((p for p in cat["ports"] if p["slug"] == slug), None)
    if p is None:
        sys.exit(f"{slug}: neither a Dutch tile ({', '.join(sorted(TILES))}) nor a port of experiments/ports.yaml")
    worldport.fetch(p["lat"], p["lon"], cat["tile_km"], out, slug, skip=set(filter(None, skip.split(","))))
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("tile", help=f"a Dutch tile ({', '.join(sorted(TILES))}) or a port of experiments/ports.yaml")
    ap.add_argument("--out", required=True)
    ap.add_argument("--res", type=float, default=5.0, help="grid resolution of the terrain and bed samples (m)")
    ap.add_argument("--skip", default="", help="comma list of steps to skip: osm,marks,bgt,bag3d,ahn,bathy,photo")
    a = ap.parse_args(argv)
    if a.tile not in TILES:
        return world_tile(a.tile, a.out, a.skip)
    b, out, skip = TILES[a.tile], Path(a.out).expanduser(), set(filter(None, a.skip.split(",")))
    out.mkdir(parents=True, exist_ok=True)
    log = lambda m: print(f"{time.strftime('%H:%M:%S')} {m}", flush=True)   # noqa: E731
    s = session()
    cov = {"tile": a.tile, "box_latlon": b, "box_rd": [round(v, 1) for v in rd_box(b)], "box_km2": round(box_km2(b), 1),
           "pulled": time.strftime("%Y-%m-%dT%H:%M:%S%z"), "sources": {}}
    if "osm" not in skip:
        fc = osm(s, b, log)
        kinds = {}
        for f in fc["features"]:
            p = f["properties"]
            k = p.get("man_made") or ("seamark:" + p["seamark:type"] if "seamark:type" in p else None) or \
                ("wind_turbine" if p.get("power") == "generator" else None) or p.get("landuse") or p.get("industrial") or \
                p.get("waterway") or ("mooring" if "mooring" in p else "other")
            kinds[k] = kinds.get(k, 0) + 1
        cov["sources"]["osm"] = {"features": len(fc["features"]), "kinds": dict(sorted(kinds.items(), key=lambda x: -x[1])),
                                 "bytes": save(out / "osm_port.geojson", fc), "licence": "ODbL"}
    if "marks" not in skip:
        feats = []
        for c in MARKS:
            feats += ogc_items(s, f"{PDOK}/rws/vaarwegmarkeringen-nederland/ogc/v1", c, b, log)["features"]
        types = {}
        for f in feats:
            p = f.get("properties", {})
            t = p.get("benaming_type") or p.get("objecttype") or p.get("type") or p.get("vorm") or "?"
            types[t] = types.get(t, 0) + 1
        cov["sources"]["marks"] = {"features": len(feats), "types": dict(sorted(types.items(), key=lambda x: -x[1])[:15]),
                                   "bytes": save(out / "marks.geojson", {"type": "FeatureCollection", "features": feats}),
                                   "licence": "CC0 (Rijkswaterstaat)"}
    if "bgt" not in skip:
        cov["sources"]["bgt"] = {}
        for layer in BGT:
            fc = ogc_items(s, f"{PDOK}/lv/bgt/ogc/v1", layer, b, log)
            kinds = {}
            for f in fc["features"]:
                p = f.get("properties", {})
                k = p.get("type") or p.get("class") or p.get("bgt_type") or p.get("plus_type") or "?"
                kinds[k] = kinds.get(k, 0) + 1
            cov["sources"]["bgt"][layer] = {"features": len(fc["features"]),
                                            "kinds": dict(sorted(kinds.items(), key=lambda x: -x[1])[:12]),
                                            "bytes": save(out / f"bgt_{layer}.geojson", fc)}
        cov["sources"]["bgt"]["licence"] = "CC-BY 4.0 (BGT)"
    if "bag3d" not in skip:
        n = bag3d_hits(s, b)
        log(f"3dbag: {n} buildings (lod13)")
        cov["sources"]["3dbag"] = {"buildings": n, "licence": "CC-BY 4.0 (3DBAG)"}
    if "ahn" not in skip:
        p = out / f"ahn_dtm_{a.res:g}m.tif"
        err = wcs_get(s, AHN_WCS, "dtm_05m", b, a.res, p)
        st = None if err else grid_stats(p)
        log(f"ahn: {err or p.name} {st or ''}")
        cov["sources"]["ahn"] = {"error": err} if err else {"file": p.name, "bytes": p.stat().st_size,
                                                             "valid_share_min_max": st, "licence": "CC0 (AHN)"}
    if "bathy" not in skip:
        cov["sources"]["bathy"] = {}
        for svc, url in BATHY.items():
            for c in coverages(s, url):
                if "hillshade" in c or (svc.endswith("20mtr") and c.replace(svc + "__", "") != "bodemhoogte_20mtr"):
                    continue                # the 20 m grid's shaded relief and its yearly copies: the latest only
                p = out / f"bathy_{c.replace(svc + '__', '')}_{a.res:g}m.tif"
                native = 1.0 if svc.endswith("1mtr") else 20.0
                err = wcs_get(s, url, c, b, max(a.res, native), p, native_m=native)
                st = None if err else grid_stats(p)
                if err or (st is not None and st[0] == 0):
                    if p.exists() and st is not None and st[0] == 0:
                        p.unlink()
                    continue
                log(f"bathy {c}: {st}")
                cov["sources"]["bathy"][c] = {"file": p.name, "bytes": p.stat().st_size, "valid_share_min_max": st,
                                              "datum": "LAT" if c.endswith("LAT") else "NAP"}
        cov["sources"]["bathy"]["licence"] = "CC0 (Rijkswaterstaat)"
    if "photo" not in skip:
        x0, y0, x1, y1 = rd_box(b)
        w = 2048
        h = round(w * (y1 - y0) / (x1 - x0))
        r = s.get(PHOTO_WMS, params={"service": "WMS", "version": "1.3.0", "request": "GetMap", "layers": "Actueel_orthoHR",
                                     "styles": "", "crs": "EPSG:28992", "bbox": f"{x0},{y0},{x1},{y1}", "width": w,
                                     "height": h, "format": "image/jpeg"}, timeout=180)
        ok = r.status_code == 200 and r.headers.get("content-type", "").startswith("image")
        if ok:
            (out / "photo_overview.jpg").write_bytes(r.content)
        log(f"photo: {'ok' if ok else r.text[:200]}")
        cov["sources"]["photo"] = {"overview": "photo_overview.jpg" if ok else None, "licence": "CC-BY 4.0 (PDOK)"}
    if skip and (out / "coverage.json").exists():        # a partial run keeps what the earlier runs found
        old = json.loads((out / "coverage.json").read_text())
        cov["sources"] = {**old.get("sources", {}), **cov["sources"]}
    (out / "coverage.json").write_text(json.dumps(cov, indent=1))
    log(f"coverage: {out / 'coverage.json'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
