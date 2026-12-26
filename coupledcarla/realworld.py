"""Real-world data for a map's bounding box, from free services that need no account or key.

Everything is cached in maps/<name>/real/, so a map is fetched once and then builds offline. Each fetch says
where its data came from (SOURCES), and meta.json lists what a map was built from.

- OpenStreetMap (Overpass API): street trees with species and height, tree rows, parks, woods and grass, water,
  street lamps, benches, bins, bus shelters, bollards, post boxes, bicycle racks, fountains, ad columns, stop,
  give-way and speed-limit signs.
- Overture Maps buildings (S3, GeoParquet via DuckDB): footprints conflated from OSM, Microsoft and Google ML
  buildings and Esri, with height and floor counts where known.
- National building heights replacing guessed ones: 3DBAG (Netherlands, lidar), IGN BD TOPO (France),
  NYC Open Data building footprints (New York City), MLIT PLATEAU (Japan, the cities it covers).
- Elevation: AHN 0.5 m DTM from PDOK (Netherlands) or the AWS Terrain Tiles (Terrarium, worldwide; SRTM, 3DEP,
  national lidar where available).
- Open-Meteo: hourly weather for the place and time of a trial (forecast and ERA5 archive back to 1940).
"""
import io
import json
import math
import time
from datetime import datetime, timedelta, timezone
from pathlib import Path

import numpy as np
import requests

from . import __version__
from . import treeregisters as _treeregisters

UA = {"User-Agent": f"coupled-carla/{__version__} (+https://github.com/bazilinskyy/coupled-carla)"}
OVERPASS = ["https://overpass-api.de/api/interpreter", "https://overpass.openstreetmap.fr/api/interpreter",
            "https://overpass.kumi.systems/api/interpreter",
            "https://overpass.private.coffee/api/interpreter",
            "https://maps.mail.ru/osm/tools/overpass/api/interpreter"]
OVERTURE_RELEASE = "2026-12-16.0"   # Overture keeps about two releases on S3: overture_release() takes the newest
OVERTURE_RELEASES = "s3://overturemaps-us-west-2/release/*/theme=buildings/type=building/part-00000*"
OVERTURE = "s3://overturemaps-us-west-2/release/{rel}/theme=buildings/type=building/*"
THREEDBAG = "https://api.3dbag.nl/collections/pand/items"
AHN_WCS = "https://service.pdok.nl/rws/ahn/wcs/v1_0"
TERRARIUM = "https://s3.amazonaws.com/elevation-tiles-prod/terrarium/{z}/{x}/{y}.png"
METEO = "https://api.open-meteo.com/v1/forecast"
METEO_ARCHIVE = "https://archive-api.open-meteo.com/v1/archive"

SOURCES = {
    "osm": ("OpenStreetMap contributors via the Overpass API", "ODbL 1.0"),
    "overture": ("Overture Maps Foundation buildings (OSM, Microsoft, Google, Esri)", "ODbL 1.0 / CDLA Permissive 2.0"),
    "3dbag": ("3DBAG by the 3D geoinformation group, TU Delft (BAG + AHN)", "CC BY 4.0"),
    "bdtopo": ("IGN BD TOPO buildings (heights, use) via the Géoplateforme WFS", "Licence Ouverte 2.0 (Etalab)"),
    "nyc": ("NYC Open Data Building Footprints (roof heights, OTI)", "NYC Open Data terms of use"),
    "plateau": ("MLIT Project PLATEAU 3D city models (LOD1 heights), as GeoParquet by Pacific Spatial Solutions "
                "(Flateau, Source Cooperative)", "CC BY 4.0 (PLATEAU terms of use)"),
    "ahn": ("AHN4 DTM 0.5 m via PDOK (Rijkswaterstaat)", "CC0 1.0"),
    "bgt": ("Basisregistratie Grootschalige Topografie (BGT, with IMGeo plus objects) via the PDOK OGC API "
            "(Kadaster and the bronhouders)", "CC0 1.0"),
    "ndw": ("NDW Verkeersborden: the national traffic sign register of the Dutch road authorities "
            "(Nationaal Dataportaal Wegverkeer)", "CC0 1.0"),
    "wkd": ("Rijkswaterstaat Wegkenmerkendatabase: maximum speeds per NWB road section", "CC0 1.0"),
    "terrarium": ("AWS Terrain Tiles (Mapzen Terrarium: SRTM, 3DEP, national lidar, ...)", "see their attribution"),
    "open-meteo": ("Open-Meteo.com weather API (national weather services, ERA5)", "CC BY 4.0"),
    "eindhoven": ("Gemeente Eindhoven open data: trees (bomen) and street lights (openbare verlichting)",
                  "public domain"),
    "nyc_trees": ("NYC Parks 2015 Street Tree Census", "NYC Open Data terms of use"),
    "amsterdam": ("Gemeente Amsterdam open data: bomen (stamgegevens: species, height class), api.data.amsterdam.nl",
                  "open data (data.amsterdam.nl terms of use)"),
    "canopy": ("Meta and WRI High Resolution Canopy Height Maps (Tolan et al. 2024), AWS open data", "CC BY 4.0"),
    "gtfs": ("GTFS timetables of the local transit agencies, found via the Mobility Database catalogue",
             "per feed (see transit.json)"),
    "gbfs": ("GBFS feeds of the shared bike and scooter systems (MobilityData systems catalogue, CC BY 3.0; "
             "TfL BikePoint, YouBike)", "per system (see real/gbfs.json)"),
}
# the tree registers a map opts in to (map.scenery.tree_registers; treeregisters.REGISTERS, cached in
# real/tree_registers.json); Eindhoven's and Amsterdam's are the ones above
SOURCES.update({r["name"]: (r["what"], r["licence"]) for r in _treeregisters.REGISTERS if r["name"] not in SOURCES})


def log(msg, t0=[time.time()]):
    print(f"[realworld {time.time() - t0[0]:6.1f}s] {msg}", flush=True)


# --- OpenStreetMap -------------------------------------------------------------------------------------------

def overpass_json(query, timeout=100):
    for attempt in range(2):
        for url in OVERPASS:
            try:
                r = requests.post(url, data={"data": query}, headers=UA, timeout=timeout)
                r.raise_for_status()
                data = r.json()
                # a query that ran out of time or memory answers 200 with what it had so far and a remark: never
                # cache that as the box's data
                if "runtime error" in str(data.get("remark", "")):
                    raise ValueError(data["remark"])
                return data
            except (requests.RequestException, ValueError) as err:
                log(f"Overpass {url} failed: {err}")
        time.sleep(15)
    raise RuntimeError("no Overpass server answered")


def osm_scenery(bbox, path):
    """Trees, green and water areas and street furniture in the box (Overpass JSON with geometry and tags)."""
    if path.exists():
        return json.loads(path.read_text())
    s, w, n, e = bbox
    b = f"({s},{w},{n},{e})"
    query = f"""[out:json][timeout:180];
(
  node["natural"="tree"]{b};
  way["natural"="tree_row"]{b};
  way["natural"~"^(wood|scrub|grassland|heath|water)$"]{b};
  relation["natural"~"^(wood|water)$"]{b};
  way["landuse"~"^(grass|forest|meadow|village_green|recreation_ground|cemetery|allotments|farmland|orchard|flowerbed|basin|reservoir)$"]{b};
  way["leisure"~"^(park|garden|pitch|playground|dog_park|common)$"]{b};
  relation["leisure"="park"]{b};
  way["waterway"="riverbank"]{b};
  node["highway"~"^(street_lamp|bus_stop)$"]{b};
  node["amenity"~"^(bench|waste_basket|post_box|bicycle_parking|fountain|drinking_water|telephone|vending_machine|atm|recycling|shelter|waste_disposal)$"]{b};
  node["leisure"="picnic_table"]{b};
  node["barrier"~"^(bollard|planter)$"]{b};
  node["emergency"="fire_hydrant"]{b};
  node["advertising"~"^(column|billboard|board|poster_box|screen)$"]{b};
  node["public_transport"="platform"]["bus"="yes"]{b};
  node["man_made"="street_cabinet"]{b};
  node["highway"~"^(stop|give_way)$"]{b};
  node["traffic_sign"]{b};
);
out geom tags;"""
    data = overpass_json(query)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, separators=(",", ":")))
    log(f"OSM scenery: {len(data.get('elements', []))} features")
    return data


# --- municipal registers (trees, street lights) ------------------------------------------------------------------

EHV = "https://data.eindhoven.nl/api/explore/v2.1/catalog/datasets/{}/exports/json"
EHV_HEIGHTS = {"0-6": 4.5, "6-9": 7.5, "9-12": 10.5, "12-15": 13.5, "15-18": 16.5, "18-24": 21.0, ">24": 26.0}
NYC_TREES = "https://data.cityofnewyork.us/resource/uvpi-gqnh.json"


def _ehv(bbox):
    s, w, n, e = bbox
    where = f"in_bbox(geo_point_2d,{s},{w},{n},{e})"
    out = []
    trees = requests.get(EHV.format("bomen"), params={"where": where, "select": "boomsoort,hoogte,geo_point_2d"},
                         headers=UA, timeout=180).json()
    for i, t in enumerate(trees):
        g = t.get("geo_point_2d") or {}
        if "lat" not in g:
            continue
        latin = (t.get("boomsoort") or "").strip()
        tags = {"natural": "tree", "genus": latin.split(" ")[0] if latin else "", "species": latin,
                "source": "eindhoven-bomen"}
        if EHV_HEIGHTS.get(t.get("hoogte")):
            tags["height"] = str(EHV_HEIGHTS[t["hoogte"]])
        out.append({"type": "node", "id": -1_000_000 - i, "lat": g["lat"], "lon": g["lon"], "tags": tags})
    lights = requests.get(EHV.format("data-openbare-verlichting"),
                          params={"where": where, "select": "geo_point_2d,lph_armatuur,soort_lamp,kleur_lamp,"
                                                             "type_lamp,lumen_lamp,wattage_lamp,type_drager_mast,type_drager_uithouder,"
                                                             "type_armatuur"},
                          headers=UA, timeout=180).json()
    seen = set()
    for i, lt in enumerate(lights):
        g = lt.get("geo_point_2d") or {}
        if "lat" not in g:
            continue
        key = (round(g["lat"], 6), round(g["lon"], 6))      # a mast with two lamps is listed twice
        if key in seen:
            continue
        seen.add(key)
        tags = {"highway": "street_lamp", "source": "eindhoven-openbare-verlichting",
                "lamp_type": lt.get("soort_lamp") or "", "light:colour": lt.get("kleur_lamp") or "",
                # the lamp, its flux and how it is mounted (nightlights.lamp_spec)
                "lamp_model": lt.get("type_lamp") or "", "light:lumen": lt.get("lumen_lamp") or "",
                "light:wattage": lt.get("wattage_lamp") or "", "support:register": lt.get("type_drager_mast") or "",
                "lamp_arm": lt.get("type_drager_uithouder") or ""}
        if lt.get("lph_armatuur"):
            tags["height"] = f"{float(lt['lph_armatuur']) / 100:.1f}"      # light point height, cm
        if lt.get("type_armatuur"):
            tags["lamp_luminaire"] = lt["type_armatuur"]      # the luminaire (streetlook.py)
        out.append({"type": "node", "id": -2_000_000 - i, "lat": g["lat"], "lon": g["lon"], "tags": tags})
    out += _ehv_furniture(where)
    return out


def _ehv_furniture(where):
    """Eindhoven's benches (zitbanken0: model, colour, material) and waste bins (afvalbakken0: model, colour,
    litres) as OSM-like nodes; [] when the portal does not answer (the trees and lights still count)."""
    out = []
    for i, (ds, sel) in enumerate((("zitbanken0", "soort,kleur,zitobject,geo_point_2d"),
                                   ("afvalbakken0", "soort,kleur,inhoud,geo_point_2d"))):
        try:
            rows = requests.get(EHV.format(ds), params={"where": where, "select": sel}, headers=UA,
                                timeout=180).json()
        except Exception as err:  # noqa: BLE001 - optional
            log(f"eindhoven {ds} failed ({err})")
            continue
        for j, r in enumerate(rows if isinstance(rows, list) else []):
            g = r.get("geo_point_2d") or {}
            if "lat" not in g:
                continue
            soort = (r.get("soort") or "").strip()
            if ds == "zitbanken0":
                tags = ({"leisure": "picnic_table"} if "picknick" in soort.lower() else {"amenity": "bench"})
                if r.get("zitobject"):
                    tags["material"] = r["zitobject"]
            else:
                tags = {"amenity": "waste_basket"}
                if r.get("inhoud"):
                    tags["capacity:litres"] = str(r["inhoud"])
            tags.update({"ehv:model": soort, "colour": (r.get("kleur") or "").strip(), "source": f"eindhoven-{ds}"})
            out.append({"type": "node", "id": -5_000_000 - i * 100_000 - j, "lat": g["lat"], "lon": g["lon"],
                        "tags": tags})
    return out


def _nyc_trees(bbox):
    s, w, n, e = bbox
    rows = requests.get(NYC_TREES, params={
        "$select": "spc_latin,tree_dbh,latitude,longitude", "$limit": 50000,
        "$where": f"latitude between {s} and {n} AND longitude between {w} and {e} AND status='Alive'"},
        headers=UA, timeout=180).json()
    out = []
    for i, t in enumerate(rows):
        try:
            lat, lon, dbh = float(t["latitude"]), float(t["longitude"]), float(t.get("tree_dbh") or 0)
        except (KeyError, ValueError):
            continue
        latin = (t.get("spc_latin") or "").strip()
        # no heights in the census: a street tree's height from its trunk diameter (inches), capped
        h = min(25.0, 2.0 + 0.55 * dbh) if dbh else None
        tags = {"natural": "tree", "genus": latin.split(" ")[0] if latin else "", "species": latin,
                "source": "nyc-street-tree-census-2015"}
        if h:
            tags["height"] = f"{h:.1f}"
        out.append({"type": "node", "id": -3_000_000 - i, "lat": lat, "lon": lon, "tags": tags})
    return out


AMS_TREES = "https://api.data.amsterdam.nl/v1/bomen/stamgegevens/"


def _ams_height(cls):
    """'e. 15 tot 18 m.' -> 16.5; None when the class says nothing."""
    import re
    nums = [float(v) for v in re.findall(r"\d+(?:[.,]\d+)?", (cls or "").replace(",", "."))]
    if len(nums) >= 2:
        return (nums[-2] + nums[-1]) / 2
    if nums:
        return nums[-1] + (1.5 if "meer" in (cls or "") or ">" in (cls or "") else -1.5)
    return None


def _ams(bbox):
    """Gemeente Amsterdam's tree register (stamgegevens: species, height class), via the DSO API in RD New."""
    from pyproj import Transformer
    s, w, n, e = bbox
    to_rd = Transformer.from_crs("EPSG:4326", "EPSG:28992", always_xy=True)
    to_ll = Transformer.from_crs("EPSG:28992", "EPSG:4326", always_xy=True)
    xs, ys = to_rd.transform([w, e, e, w], [s, s, n, n])
    ring = ",".join(f"{x:.1f} {y:.1f}" for x, y in zip(xs + xs[:1], ys + ys[:1]))
    url, params = AMS_TREES, {"geometrie[intersects]": f"POLYGON(({ring}))", "_pageSize": 5000, "_format": "json",
                              "_fields": "soortnaam,boomhoogteklasseActueel,geometrie,typeSoortnaam"}
    hdr = dict(UA, **{"Accept-Crs": "EPSG:28992", "Content-Crs": "EPSG:28992"})
    out, i = [], 0
    while url:
        j = requests.get(url, params=params, headers=hdr, timeout=180).json()
        for t in (j.get("_embedded") or {}).get("stamgegevens", []):
            g = t.get("geometrie") or {}
            if g.get("type") != "Point" or (t.get("typeSoortnaam") or "Bomen") != "Bomen":
                continue
            lon, lat = to_ll.transform(*g["coordinates"][:2])
            latin = (t.get("soortnaam") or "").strip()
            tags = {"natural": "tree", "genus": latin.split(" ")[0] if latin else "", "species": latin,
                    "source": "amsterdam-bomen"}
            h = _ams_height(t.get("boomhoogteklasseActueel"))
            if h:
                tags["height"] = f"{h:.1f}"
            out.append({"type": "node", "id": -4_000_000 - i, "lat": lat, "lon": lon, "tags": tags})
            i += 1
        url = ((j.get("_links") or {}).get("next") or {}).get("href")
        params = None       # the next link carries them
    return out


def _in_box(bbox, s, w, n, e):
    lat, lon = (bbox[0] + bbox[2]) / 2, (bbox[1] + bbox[3]) / 2
    return s <= lat <= n and w <= lon <= e


MUNICIPAL_VERSION = 4      # 2: Eindhoven's lamps with their lamp model, lumens, watts, mast and arm; 3: its luminaires,
                           # benches and bins (streetlook.py); 4: Amsterdam's tree register
MUNICIPAL = [   # (name, area (s, w, n, e) the register covers, fetch, what it has)
    ("eindhoven", (51.38, 5.38, 51.50, 5.57), _ehv, "Gemeente Eindhoven open data: bomen, openbare verlichting"),
    ("nyc_trees", (40.49, -74.27, 40.92, -73.68), _nyc_trees, "NYC Parks 2015 Street Tree Census"),
    ("amsterdam", (52.27, 4.72, 52.43, 5.08), _ams, "Gemeente Amsterdam open data: bomen (stamgegevens)"),
]


def municipal_scenery(bbox, path):
    """Trees and street lights (and Eindhoven's benches and bins) from the city's own registers, as OSM-like nodes
    ({elements, sources}); empty where no register is known. Cached in path."""
    old = None
    if path.exists():
        data = json.loads(path.read_text())
        # caches written when the tree census was listed as "nyc", the key of NYC's building footprints
        data["sources"] = ["nyc_trees" if s == "nyc" else s for s in data.get("sources", [])]
        missing = [nm for nm, area, _, _ in MUNICIPAL if _in_box(bbox, *area) and nm not in data["sources"]]
        if data.get("version", 1) >= MUNICIPAL_VERSION or ("eindhoven" not in data["sources"] and not missing):
            return data
        old = data      # Eindhoven's lamps without their lamp, flux and mount (before MUNICIPAL_VERSION 2)
    els, used, failed = [], [], False
    for name, area, fetch, what in MUNICIPAL:
        if _in_box(bbox, *area):
            try:
                got = fetch(bbox)
            except Exception as err:  # noqa: BLE001 - the register is down: OSM alone (and asked again next build)
                log(f"{name} register failed ({err})")
                failed = True
                continue
            els += got
            used.append(name)
            log(f"{what}: {sum(1 for x in got if x['tags'].get('natural') == 'tree')} trees, "
                f"{sum(1 for x in got if x['tags'].get('highway') == 'street_lamp')} street lights")
    if failed and old is not None:      # the register is down: the older cache rather than none
        return old
    data = {"elements": els, "sources": used}
    if not failed:      # a register that was down is not cached as "no register here"
        data["version"] = MUNICIPAL_VERSION
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(data))
    return data


def osm_buildings(bbox, path):
    if path.exists():
        return json.loads(path.read_text())
    s, w, n, e = bbox
    data = overpass_json(f'[out:json][timeout:180];(way["building"]({s},{w},{n},{e});'
                         f'relation["building"]({s},{w},{n},{e}););out geom tags;')
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, separators=(",", ":")))
    return data


OPEN_TOWER_BUILT = {"lattice", "guyed_mast", "guyed_lattice", "dish", "dome", "freestanding_lattice"}


def open_structure(tags):
    """Whether OSM tags describe a lattice tower or mast (a TV or radio tower): drawn as a building it would be a
    solid block the tower's height (Chernihiv's 156 m lattice TV tower is tagged building=yes as well)."""
    mm, built = tags.get("man_made"), tags.get("tower:construction")
    if mm in ("mast", "communications_tower"):
        return True
    if mm == "tower" and (built in OPEN_TOWER_BUILT or tags.get("tower:type") in ("communication", "transmission")):
        return built not in ("concrete", "masonry", "brick", "stone")
    return False


def osm_towers(bbox, path):
    """Towers and masts in the box (Overpass JSON, centres and tags), to keep open structures out of the buildings."""
    if path.exists():
        return json.loads(path.read_text())
    s, w, n, e = bbox
    data = overpass_json(f'[out:json][timeout:90];nwr["man_made"~"^(tower|mast|communications_tower)$"]'
                         f'({s},{w},{n},{e});out center tags;')
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, separators=(",", ":")))
    return data


# --- buildings: Overture and 3DBAG ---------------------------------------------------------------------------

_RELEASE = {}


def overture_release(con, pinned=OVERTURE_RELEASE, log=None):
    """The Overture release to read: the pinned one while the bucket still has it, else its newest (Overture drops
    old releases after about two months: 2026-10-21.0 was gone by 2026-12-22 and every map quietly fell back to OSM's
    buildings). con: a DuckDB connection with httpfs. Asked once per process."""
    if pinned in _RELEASE:
        return _RELEASE[pinned]
    rel = pinned
    try:
        have = sorted({f.split("/release/", 1)[1].split("/", 1)[0]
                       for (f,) in con.execute(f"SELECT file FROM glob('{OVERTURE_RELEASES}')").fetchall()})
        if have and pinned not in have:
            rel = have[-1]
            (log or globals()["log"])(f"Overture release {pinned} is no longer on S3: {rel} (of {', '.join(have)})")
    except Exception:  # noqa: BLE001 - listing failed: try the pinned one (the read says why if it fails)
        pass
    _RELEASE[pinned] = rel
    return rel


def overture_buildings(bbox, path, release=OVERTURE_RELEASE):
    """[{ring: [[lon, lat], ...], height, floors, cls, src}] from Overture Maps, or None without DuckDB."""
    if path.exists():
        return json.loads(path.read_text())
    try:
        import duckdb
    except ImportError:
        log("Overture skipped: pip install duckdb")
        return None
    s, w, n, e = bbox
    try:
        con = duckdb.connect()
        con.execute("INSTALL httpfs; LOAD httpfs; INSTALL spatial; LOAD spatial; SET s3_region='us-west-2';")
        release = overture_release(con, release)
        q = f"""SELECT height, num_floors, class, subtype, sources[1].dataset AS src, ST_AsGeoJSON(geometry) AS g
                FROM read_parquet('{OVERTURE.format(rel=release)}', hive_partitioning=1)
                WHERE bbox.xmin < {e} AND bbox.xmax > {w} AND bbox.ymin < {n} AND bbox.ymax > {s}"""
        rows = con.execute(q).fetchall()
    except Exception as err:  # noqa: BLE001 - offline or S3 down: OSM's buildings (not cached: tried again next build)
        log(f"Overture failed ({type(err).__name__}: {err}); OSM buildings")
        return None
    out = []
    for height, floors, cls, sub, src, g in rows:
        geom = json.loads(g)
        polys = [geom["coordinates"]] if geom["type"] == "Polygon" else geom["coordinates"]
        for poly in polys:
            out.append({"ring": [[round(x, 7), round(y, 7)] for x, y in poly[0]], "height": height,
                        "floors": floors, "cls": cls or sub, "src": src})
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(out, separators=(",", ":")))
    log(f"Overture {release}: {len(out)} buildings ({sum(b['height'] is not None for b in out)} with height)")
    return out


def _rd_bbox(bbox):
    from pyproj import Transformer
    to_rd = Transformer.from_crs("EPSG:4326", "EPSG:28992", always_xy=True)
    s, w, n, e = bbox
    xs, ys = zip(*(to_rd.transform(lon, lat) for lat, lon in ((s, w), (s, e), (n, w), (n, e))))
    return min(xs), min(ys), max(xs), max(ys)


def in_netherlands(bbox):
    """A rough test (3DBAG and AHN cover the Netherlands only; the API answers empty elsewhere)."""
    s, w, n, e = bbox
    lat, lon = (s + n) / 2, (w + e) / 2
    if not (50.75 <= lat <= 53.6 and 3.3 <= lon <= 7.25):
        return False
    # Belgium and Germany inside that box: south of 51.5 only the Limburg/Brabant strip is Dutch
    if lat < 51.25 and not (5.6 <= lon <= 6.1 and lat > 50.75):
        return False
    return True


def threedbag_buildings(bbox, path):
    """[{ring: [[lon, lat]...], height, ground, roof, id}] from 3DBAG (lidar heights), [] outside NL."""
    if path.exists():
        return json.loads(path.read_text())
    if not in_netherlands(bbox):
        return []
    from pyproj import Transformer
    to_ll = Transformer.from_crs("EPSG:28992", "EPSG:4326", always_xy=True)
    url, params, out = THREEDBAG, {"bbox": ",".join(f"{v:.1f}" for v in _rd_bbox(bbox)), "limit": 100}, []
    while url:
        for attempt in range(3):
            try:
                r = requests.get(url, params=params, timeout=120, headers=UA)
                r.raise_for_status()
                page = r.json()
                break
            except (requests.RequestException, ValueError) as err:
                log(f"3DBAG failed ({err}), retrying")
                time.sleep(5)
        else:
            raise RuntimeError("3DBAG did not answer")
        tf = page["metadata"]["transform"]
        scale, translate = np.array(tf["scale"]), np.array(tf["translate"])
        for f in page["features"]:
            verts = np.asarray(f["vertices"], dtype=np.float64) * scale + translate
            for oid, obj in f["CityObjects"].items():
                if obj.get("type") != "Building":
                    continue
                a = obj.get("attributes", {})
                roof = a.get("b3_h_dak_70p") or a.get("b3_h_70p") or a.get("b3_h_dak_50p")
                ground = a.get("b3_h_maaiveld")
                ring = None
                for g in obj.get("geometry", []):
                    if str(g.get("lod")) == "0":
                        b = g["boundaries"]
                        ring = b[0][0] if g["type"] == "MultiSurface" else b[0][0][0]
                if ring is None:      # no LoD0: the lowest ring of a part's LoD1.2 solid
                    for child in obj.get("children", []):
                        part = f["CityObjects"].get(child, {})
                        for g in part.get("geometry", []):
                            if g["type"] == "Solid" and ring is None:
                                rings = [s[0] for s in g["boundaries"][0]]
                                ring = min(rings, key=lambda r: float(np.mean(verts[r, 2])))
                if ring is None or roof is None or ground is None:
                    continue
                lon, lat = to_ll.transform(verts[ring, 0], verts[ring, 1])
                out.append({"ring": [[round(x, 7), round(y, 7)] for x, y in zip(lon, lat)],
                            "height": round(float(roof) - float(ground), 2), "ground": round(float(ground), 2),
                            "roof": a.get("b3_dak_type"), "id": oid})
        url = next((l["href"] for l in page.get("links", []) if l.get("rel") == "next"), None)
        params = None
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(out, separators=(",", ":")))
    log(f"3DBAG: {len(out)} buildings with lidar heights")
    return out


BDTOPO_WFS = "https://data.geopf.fr/wfs/ows"
NYC_FOOTPRINTS = "https://data.cityofnewyork.us/resource/5zhs-2jue.geojson"
BDTOPO_USE = {"Résidentiel": "residential", "Commercial et services": "commercial", "Industriel": "industrial",
              "Religieux": "church", "Agricole": "farm", "Sportif": "commercial", "Annexe": "garage"}


def _get(url, params, tries=4):
    for attempt in range(tries):
        try:
            r = requests.get(url, params=params, headers=UA, timeout=120)
            r.raise_for_status()
            return r.json()
        except (requests.RequestException, ValueError) as err:
            log(f"{url} failed ({err}), retrying")
            time.sleep(10 * (attempt + 1))
    raise RuntimeError(f"{url} did not answer")


def _rings(geom):
    polys = [geom["coordinates"]] if geom["type"] == "Polygon" else geom["coordinates"]
    return [[[round(x, 7), round(y, 7)] for x, y, *_ in poly[0]] for poly in polys]


def bdtopo_buildings(bbox, path):
    """France: [{ring, height, cls}] from IGN BD TOPO (photogrammetric heights), [] elsewhere."""
    if path.exists():
        return json.loads(path.read_text())
    s, w, n, e = bbox
    if not (41.3 <= (s + n) / 2 <= 51.1 and -5.2 <= (w + e) / 2 <= 9.6):
        return []
    out, start = [], 0
    while True:
        page = _get(BDTOPO_WFS, {"SERVICE": "WFS", "VERSION": "2.0.0", "REQUEST": "GetFeature",
                                 "TYPENAMES": "BDTOPO_V3:batiment", "outputFormat": "application/json",
                                 "BBOX": f"{s},{w},{n},{e},urn:ogc:def:crs:EPSG::4326", "COUNT": 1000,
                                 "STARTINDEX": start})
        for f in page.get("features", []):
            p = f["properties"]
            if f.get("geometry") is None or p.get("hauteur") is None:
                continue
            for ring in _rings(f["geometry"]):
                out.append({"ring": ring, "height": float(p["hauteur"]), "cls": BDTOPO_USE.get(p.get("usage_1"))})
        if len(page.get("features", [])) < 1000:
            break
        start += 1000
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(out, separators=(",", ":")))
    log(f"BD TOPO: {len(out)} buildings with heights")
    return out


def nyc_buildings(bbox, path):
    """New York City: [{ring, height}] from NYC Open Data (roof heights in feet), [] elsewhere."""
    if path.exists():
        return json.loads(path.read_text())
    s, w, n, e = bbox
    if not (40.49 <= (s + n) / 2 <= 40.92 and -74.27 <= (w + e) / 2 <= -73.68):
        return []
    data = _get(NYC_FOOTPRINTS, {"$where": f"within_box(the_geom, {n}, {w}, {s}, {e})", "$limit": 50000})
    out = []
    for f in data.get("features", []):
        h = f["properties"].get("height_roof")
        if f.get("geometry") is None or h is None:
            continue
        for ring in _rings(f["geometry"]):
            out.append({"ring": ring, "height": round(float(h) * 0.3048, 2), "cls": None})
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(out, separators=(",", ":")))
    log(f"NYC Open Data: {len(out)} buildings with roof heights")
    return out


FLATEAU = "https://data.source.coop/pacificspatial/flateau/parquet/"
FLATEAU_LIST = "https://s3.us-west-2.amazonaws.com/us-west-2.opendata.source.coop"
GSI_REVERSE = "https://mreversegeocoder.gsi.go.jp/reverse-geocoder/LonLatToAddress"
PLATEAU_USE = {"住宅": "house", "共同住宅": "apartments", "店舗等併用住宅": "retail", "店舗等併用共同住宅": "retail",
               "作業所併用住宅": "residential", "業務施設": "office", "商業施設": "commercial",
               "商業系複合施設": "commercial", "宿泊施設": "hotel", "文教厚生施設": "school",
               "官公庁施設": "government", "防衛施設": "government", "運輸倉庫施設": "warehouse", "工場": "industrial",
               "供給処理施設": "service", "農林漁業用施設": "farm"}


def in_japan(bbox):
    lat, lon = (bbox[0] + bbox[2]) / 2, (bbox[1] + bbox[3]) / 2
    return 24.0 <= lat <= 45.6 and 122.9 <= lon <= 146.0


def _jp_municipalities(bbox, n=5):
    """JIS municipality codes under the corners and an n x n grid of the box (GSI's reverse geocoder, no key)."""
    s, w, north, e = bbox
    codes = []
    pts = [(s, w), (s, e), (north, w), (north, e)] + [
        (s + (north - s) * (i + 0.5) / n, w + (e - w) * (j + 0.5) / n) for i in range(n) for j in range(n)]
    session = requests.Session()
    for lat, lon in pts:
        for attempt in range(4):    # the geocoder drops connections when asked quickly
            try:
                r = session.get(GSI_REVERSE, params={"lat": f"{lat:.6f}", "lon": f"{lon:.6f}"}, headers=UA,
                                timeout=30)
                r.raise_for_status()
                break
            except requests.RequestException:
                if attempt == 3:
                    raise
                time.sleep(2 * (attempt + 1))
        time.sleep(0.2)
        code = ((r.json() or {}).get("results") or {}).get("muniCd")
        if code and code not in codes:
            codes.append(code)
    return codes


def _plateau_files(codes):
    """Flateau footprint files for the municipalities (a designated city's wards are in the city's file)."""
    import re
    out = []
    for code in codes:
        for c in dict.fromkeys([code, code[:3] + "00"]):
            r = requests.get(FLATEAU_LIST, params={"list-type": "2", "prefix": f"pacificspatial/flateau/parquet/{c}_"},
                             headers=UA, timeout=60)
            r.raise_for_status()
            keys = sorted(k for k in re.findall(r"<Key>([^<]+)</Key>", r.text) if k.endswith("_building_lod0.parquet"))
            if keys:
                url = FLATEAU + keys[-1].rsplit("/", 1)[-1]    # the newest year
                if url not in out:
                    out.append(url)
                break
    return out


def _plateau_rows(url, bbox):
    """(height LOD1, measured height, usage, storeys, geojson, id) of the footprints in the box (DuckDB)."""
    import duckdb
    s, w, n, e = bbox
    con = duckdb.connect()
    con.execute("SET enable_progress_bar=false; INSTALL httpfs; LOAD httpfs; INSTALL spatial; LOAD spatial;")
    return con.execute(f"""SELECT cal_height_m, measured_height, usage, storeys_above_ground, ST_AsGeoJSON(GEOM),
                                  gml_id FROM read_parquet('{url}')
                           WHERE cal_xmax > {w} AND cal_xmin < {e} AND cal_ymax > {s} AND cal_ymin < {n}""").fetchall()


def plateau_buildings(bbox, path):
    """Japan: [{ring, height, cls, measured, id}] from MLIT PLATEAU (aerial-survey heights of the LOD1 model), []
    outside Japan or the cities PLATEAU covers. `height` is the LOD1 block's height (a typical roof height, as
    3DBAG's 70th percentile), `measured` PLATEAU's measuredHeight (to the highest point)."""
    if path.exists():
        return json.loads(path.read_text())
    if not in_japan(bbox):
        return []
    try:
        import duckdb  # noqa: F401
    except ImportError:
        log("PLATEAU skipped: pip install duckdb")
        return []
    urls = _plateau_files(_jp_municipalities(bbox))
    out = []
    for url in urls:
        for lod1, measured, use, floors, g, gid in _plateau_rows(url, bbox):
            ok = lambda v: v is not None and 1.0 < v < 700    # noqa: E731 - PLATEAU uses 0 / 9999 / -9999 for none
            h = lod1 if ok(lod1) else measured if ok(measured) else (3.2 * floors + 1.5 if floors else None)
            for ring in _rings(json.loads(g)):
                out.append({"ring": ring, "height": round(h, 2) if h else None, "cls": PLATEAU_USE.get(use),
                            "measured": round(measured, 2) if ok(measured) else None, "id": gid})
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(out, separators=(",", ":"), ensure_ascii=False))
    log(f"PLATEAU: {len(out)} buildings from {', '.join(u.rsplit('/', 1)[-1] for u in urls) or 'no covered city'}")
    return out


# --- elevation -----------------------------------------------------------------------------------------------

class Dem:
    """A ground elevation grid (metres above sea level) that samples at lat/lon."""

    def __init__(self, z, kind, meta):
        self.z, self.kind, self.meta = z.astype(np.float32), kind, meta
        self._to_rd = None

    def _pixel(self, lat, lon):
        lat, lon = np.asarray(lat, dtype=np.float64), np.asarray(lon, dtype=np.float64)
        m = self.meta
        if self.kind == "merc":
            n = 2.0 ** m["zoom"] * 256
            px = (lon + 180.0) / 360.0 * n - m["x0"]
            py = (1.0 - np.log(np.tan(np.radians(lat)) + 1.0 / np.cos(np.radians(lat))) / math.pi) / 2.0 * n - m["y0"]
            return px, py
        if self._to_rd is None:
            from pyproj import Transformer
            self._to_rd = Transformer.from_crs("EPSG:4326", "EPSG:28992", always_xy=True)
        x, y = self._to_rd.transform(lon, lat)
        return (np.asarray(x) - m["x0"]) / m["res"], (m["y1"] - np.asarray(y)) / m["res"]

    def sample(self, lat, lon):
        """Bilinear elevation at lat/lon (scalars or arrays)."""
        px, py = self._pixel(lat, lon)
        h, w = self.z.shape
        px = np.clip(px - 0.5, 0, w - 1.001)
        py = np.clip(py - 0.5, 0, h - 1.001)
        x0, y0 = np.floor(px).astype(int), np.floor(py).astype(int)
        fx, fy = px - x0, py - y0
        z = self.z
        v = (z[y0, x0] * (1 - fx) * (1 - fy) + z[y0, x0 + 1] * fx * (1 - fy) + z[y0 + 1, x0] * (1 - fx) * fy
             + z[y0 + 1, x0 + 1] * fx * fy)
        return float(v) if np.ndim(v) == 0 else v

    def save(self, path):
        np.savez_compressed(path, z=self.z, kind=self.kind, meta=json.dumps(self.meta))

    @classmethod
    def load(cls, path):
        d = np.load(path, allow_pickle=False)
        return cls(d["z"], str(d["kind"]), json.loads(str(d["meta"])))


def _fill_holes(z):
    """Fill NaN cells (DTM gaps under buildings and water) from their neighbours."""
    z = z.copy()
    for _ in range(400):
        bad = np.isnan(z)
        if not bad.any():
            break
        p = np.pad(z, 1, constant_values=np.nan)
        nb = np.stack([p[:-2, 1:-1], p[2:, 1:-1], p[1:-1, :-2], p[1:-1, 2:]])
        cnt = (~np.isnan(nb)).sum(0)
        mean = np.where(cnt > 0, np.nansum(nb, 0) / np.maximum(cnt, 1), np.nan)
        z[bad] = mean[bad]
    return np.where(np.isnan(z), np.nanmean(z), z)


# Terrarium pixels with no data are RGB (0, 0, 0): -32768 m (nothing on Earth is below -11000 m). Port Moresby's
# tiles (2026-12-23) also have 1-pixel lines of pits across the land (-1967 m between 4 m and 6 m); blurred, they
# made trenches down to -1956 m and the map's base height -1441 m. A pixel (~5 m at zoom 15) TERRARIUM_PIT_M below
# the median of its 5 x 5 neighbourhood is no terrain either.
TERRARIUM_VOID_M = -11000.0
TERRARIUM_PIT_M = 100.0
TERRARIUM_VOIDS_VERSION = 2      # dem.npz caches of the terrain tiles from before the voids (2: and pits) were filled are refetched


def _terrarium_voids(z):
    """Boolean mask of a Terrarium mosaic's pixels with no data or in a pit (see TERRARIUM_PIT_M)."""
    import warnings
    void = z < TERRARIUM_VOID_M
    win = np.lib.stride_tricks.sliding_window_view(np.pad(np.where(void, np.nan, z), 2, mode="edge"), (5, 5))
    med = np.empty(z.shape)
    for r0 in range(0, z.shape[0], 128):          # in row blocks: a city's mosaic x 25 would not fit
        block = win[r0:r0 + 128].reshape(-1, z.shape[1], 25)
        with warnings.catch_warnings():
            warnings.simplefilter("ignore", RuntimeWarning)      # all-NaN windows (inside a large void)
            med[r0:r0 + 128] = np.nanmedian(block, axis=-1)
    return void | (np.nan_to_num(med, nan=np.inf) - z > TERRARIUM_PIT_M)


def _fill_voids(z, void):
    """z with each void cell set to the mean of its valid neighbours, growing in from the edges of each hole."""
    z, void = np.array(z, dtype=np.float64), np.array(void, dtype=bool)
    if void.all():
        return np.zeros_like(z)
    while void.any():
        val = np.pad(np.where(void, 0.0, z), 1)              # zero padding: nothing from beyond the grid
        ok = np.pad((~void).astype(np.float64), 1)
        h, w = z.shape
        win = [(dy, dx) for dy in range(3) for dx in range(3) if (dy, dx) != (1, 1)]
        s = sum(val[dy:dy + h, dx:dx + w] for dy, dx in win)
        n = sum(ok[dy:dy + h, dx:dx + w] for dy, dx in win)
        edge = void & (n > 0)
        z[edge] = s[edge] / n[edge]
        void = void & ~edge
    return z


def _box_blur(z, r):
    if r <= 0:
        return z
    k = 2 * r + 1
    p = np.pad(z, r, mode="edge")
    c = p.cumsum(0).cumsum(1)
    c = np.pad(c, ((1, 0), (1, 0)))
    return (c[k:, k:] - c[:-k, k:] - c[k:, :-k] + c[:-k, :-k]) / (k * k)


def _ahn(bbox, res=2.0):
    import tifffile   # AHN tiles are float32 with the floating-point predictor: also needs imagecodecs
    x0, y0, x1, y1 = _rd_bbox(bbox)
    x0, y0, x1, y1 = math.floor(x0) - 20, math.floor(y0) - 20, math.ceil(x1) + 20, math.ceil(y1) + 20
    # PDOK answers at most 4000 x 4000 px: a city-sized box (EhvCity, 9 km) takes a coarser grid
    res = max(res, max(x1 - x0, y1 - y0) / 3900.0)
    r = requests.get(AHN_WCS, params={"SERVICE": "WCS", "VERSION": "2.0.1", "REQUEST": "GetCoverage",
                                      "COVERAGEID": "dtm_05m", "FORMAT": "image/tiff",
                                      "SCALEFACTOR": str(0.5 / res),
                                      "SUBSET": [f"x({x0},{x1})", f"y({y0},{y1})"]}, headers=UA, timeout=300)
    r.raise_for_status()
    z = tifffile.imread(io.BytesIO(r.content)).astype(np.float64)
    z[(z > 1e30) | (z < -1e3)] = np.nan
    res_x = (x1 - x0) / z.shape[1]
    z = _box_blur(_fill_holes(z), 1)
    return Dem(z, "rd", {"x0": x0, "y1": y1, "res": res_x})


def _get_retry(url, tries=4, timeout=60, wait_s=5.0):
    """requests.get with retries (a slow or busy tile server: S3 timed out on one of Chernihiv's tiles)."""
    last = None
    for i in range(tries):
        try:
            r = requests.get(url, headers=UA, timeout=timeout)
            r.raise_for_status()
            return r
        except (requests.Timeout, requests.ConnectionError, requests.HTTPError) as err:
            last = err
            if i + 1 < tries:
                log(f"terrain tile: {type(err).__name__}, trying again ({i + 2} of {tries})")
                time.sleep(wait_s * (i + 1))
    raise last


def _terrarium(bbox, zoom=15):
    from PIL import Image
    s, w, n, e = bbox

    def tile_xy(lat, lon):
        nt = 2 ** zoom
        x = (lon + 180.0) / 360.0 * nt
        y = (1.0 - math.log(math.tan(math.radians(lat)) + 1 / math.cos(math.radians(lat))) / math.pi) / 2.0 * nt
        return x, y

    tx0, ty0 = (int(v) for v in tile_xy(n, w))
    tx1, ty1 = (int(v) for v in tile_xy(s, e))
    mosaic = np.zeros(((ty1 - ty0 + 1) * 256, (tx1 - tx0 + 1) * 256))
    for ty in range(ty0, ty1 + 1):
        for tx in range(tx0, tx1 + 1):
            r = _get_retry(TERRARIUM.format(z=zoom, x=tx, y=ty))
            a = np.asarray(Image.open(io.BytesIO(r.content)).convert("RGB"), dtype=np.float64)
            mosaic[(ty - ty0) * 256:(ty - ty0 + 1) * 256, (tx - tx0) * 256:(tx - tx0 + 1) * 256] = \
                a[..., 0] * 256 + a[..., 1] + a[..., 2] / 256 - 32768
    void = _terrarium_voids(mosaic)
    if void.any():
        log(f"elevation (terrarium): {int(void.sum())} void or pit pixels (no data, or {TERRARIUM_PIT_M:g} m and "
            f"more below their 5 x 5 neighbourhood) filled from their neighbours")
    mosaic = _fill_voids(mosaic, void)
    # most of the world is SRTM (30 m, a surface model): smooth out building and tree bumps
    return Dem(_box_blur(mosaic, 4), "merc", {"zoom": zoom, "x0": tx0 * 256, "y0": ty0 * 256,
                                                "voids": TERRARIUM_VOIDS_VERSION})


def floored(d, floor):
    """The Dem with every height below floor (m) raised to it, the share raised in meta["floor_raised_share"]; floor
    None: as it is."""
    if floor is None or d.meta.get("floor_m") == floor:
        return d
    low = d.z < floor
    d.z = np.maximum(d.z, np.float32(floor))
    d.meta["floor_m"], d.meta["floor_raised_share"] = float(floor), round(float(low.mean()), 4)
    return d


def dem(bbox, path, source="auto", floor=None):
    """Dem for the box (cached as dem.npz), from AHN in the Netherlands, else the AWS Terrain Tiles; floor: heights
    below it raised to it (map.elevation_floor_m)."""
    if path.exists():
        d = Dem.load(path)
        # terrain tiles cached before their voids were filled: a void's blurred trench (TERRARIUM_VOID_M), or a floor
        # that may hide one, is fetched again
        stale = d.meta.get("source") == "terrarium" and d.meta.get("voids", 0) < TERRARIUM_VOIDS_VERSION and \
            (float(d.z.min()) < -300.0 or d.meta.get("floor_m") is not None)
        if stale:
            log(f"elevation: cached terrain tiles with unfilled voids (down to {float(d.z.min()):.0f} m): fetched again")
        elif d.meta.get("floor_m") not in (None, floor):
            log(f"elevation: cached heights raised to another floor ({d.meta['floor_m']:g} m): fetched again")
        else:
            if floor is not None and d.meta.get("floor_m") is None:
                d = floored(d, floor)
                d.save(path)
                log(f"elevation: raised to {floor:g} m where lower ({100 * d.meta['floor_raised_share']:.1f} %)")
            return d, d.meta.get("source", d.kind)
    d = None
    if source in ("auto", "ahn") and in_netherlands(bbox):
        try:
            d = _ahn(bbox)
            d.meta["source"] = "ahn"
        except Exception as err:  # noqa: BLE001 - missing tifffile/imagecodecs or PDOK down: fall back
            log(f"AHN failed ({err}); using the AWS Terrain Tiles")
    if d is None:
        d = _terrarium(bbox)
        d.meta["source"] = "terrarium"
    d = floored(d, floor)
    if floor is not None:
        log(f"elevation: raised to {floor:g} m where lower ({100 * d.meta['floor_raised_share']:.1f} %)")
    path.parent.mkdir(parents=True, exist_ok=True)
    d.save(path)
    s, w, n, e = bbox
    grid = d.sample(*np.meshgrid(np.linspace(s, n, 30), np.linspace(w, e, 30)))
    log(f"elevation ({d.meta['source']}): {grid.min():.1f} to {grid.max():.1f} m")
    return d, d.meta["source"]


# --- weather and sun -----------------------------------------------------------------------------------------

HOURLY = ["temperature_2m", "relative_humidity_2m", "precipitation", "rain", "snowfall", "cloud_cover",
          "wind_speed_10m", "wind_direction_10m", "is_day", "snow_depth"]   # snow_depth (m): logged only (no snow in CARLA)
# the sun's direct and the sky's diffuse light (W/m2, mean over the hour BEFORE the stamp) and the sunshine seconds of
# that hour: whether the sun was out, which cloud_cover does not say (ERA5's cover counts thin high cloud: an Eindhoven
# June day at 80-99 % cover had full sunshine and 683 W/m2 direct, light77 2026-12-12). Asked for with the others;
# a cached day without them is fetched again when a caller needs them (weather_at(radiation=True))
RADIATION = ["direct_radiation", "diffuse_radiation", "sunshine_duration"]


def weather_at(lat, lon, when, cache_dir=None, radiation=False):
    """Open-Meteo's hourly weather around `when` (a local naive datetime at the place, or 'now'). radiation: the
    record must hold RADIATION (a cached day from before they were asked for is fetched again).

    Returns (record, local datetime, utc offset seconds). The record holds the hour's values plus
    precipitation over the 3 hours before (for wet roads) and visibility (forecast API only).
    """
    now = when in (None, "now")
    day = datetime.now(timezone.utc).date() if now else when.date()
    key = f"weather_{lat:.3f}_{lon:.3f}_{day.isoformat()}.json"
    cached = Path(cache_dir) / key if cache_dir else None
    data = None
    if cached and cached.exists() and not now:
        data = json.loads(cached.read_text())
        if radiation and any(k not in data.get("hourly", {}) for k in RADIATION):     # cached before they were asked for
            try:
                data = _fetch_day(lat, lon, day, now, cached)
            except Exception:  # noqa: BLE001 - offline: the cached day without radiation
                pass
    else:
        data = _fetch_day(lat, lon, day, now, cached)
    return _hour_record(data, when, now)


def _fetch_day(lat, lon, day, now, cached):
    """Open-Meteo's hourly weather of `day` and the day before (written to the cache file `cached` when given)."""
    start = (day - timedelta(days=1)).isoformat()
    params = {"latitude": lat, "longitude": lon, "hourly": ",".join(HOURLY + RADIATION), "timezone": "auto",
              "start_date": start, "end_date": day.isoformat()}
    recent = (datetime.now(timezone.utc).date() - day).days < 80
    if now:     # the hours come in local time: east of UTC the local date can be a day ahead of UTC's
        params["end_date"] = (day + timedelta(days=1)).isoformat()
    if recent:
        params["hourly"] += ",visibility"
        url = METEO
    else:
        url = METEO_ARCHIVE
    r = requests.get(url, params=params, headers=UA, timeout=60)
    r.raise_for_status()
    data = r.json()
    if cached:
        cached.parent.mkdir(parents=True, exist_ok=True)
        cached.write_text(json.dumps(data))
    return data


def _hour_record(data, when, now):
    """The hour of `when` (local naive, or 'now') from an Open-Meteo response: (record, local, utc offset s)."""
    # Open-Meteo gives one utc_offset_seconds per response: the zone's offset when it was asked (in November:
    # Amsterdam's +1 h), and its hourly times keep that one offset all year. The sun and the hour of a summer date
    # must use that date's own offset (+2 h): the zone's rules (zoneinfo) give it; Open-Meteo's offset is only the
    # frame of its hourly times. Until 2026-11-21 summer scenes got the sun of one hour later (realism pilot).
    om_off = data.get("utc_offset_seconds", 0)
    off = om_off
    if now:
        local = datetime.now(timezone.utc).replace(tzinfo=None) + timedelta(seconds=om_off)
        off = _zone_offset(data.get("timezone"), local, om_off)
        local = datetime.now(timezone.utc).replace(tzinfo=None) + timedelta(seconds=off)
    else:
        local = when
        off = _zone_offset(data.get("timezone"), local, om_off)
    times = data["hourly"]["time"]
    om_local = local - timedelta(seconds=off - om_off)      # the same instant in Open-Meteo's hourly frame
    stamp = om_local.replace(minute=0, second=0, microsecond=0).strftime("%Y-%m-%dT%H:%M")
    i = times.index(stamp) if stamp in times else len(times) - 1
    rec = {k: v[i] for k, v in data["hourly"].items() if k != "time"}
    for k in RADIATION:     # a mean over the hour before its stamp: the hour that holds the instant is the next one
        vals = data["hourly"].get(k)
        if vals and i + 1 < len(vals) and vals[i + 1] is not None:
            rec[k] = vals[i + 1]
    rec["precipitation_3h"] = sum(x or 0 for x in data["hourly"]["precipitation"][max(0, i - 2):i + 1])   # 3 h
    rec["precipitation_before_3h"] = sum(x or 0 for x in data["hourly"]["precipitation"][max(0, i - 3):i])
    rec["time"] = times[i]
    rec["timezone"] = data.get("timezone")
    return rec, local, off


def _zone_offset(tzname, local, fallback):
    """UTC offset (seconds) of a naive local datetime in an IANA zone (summer time included), else fallback."""
    if not tzname:
        return fallback
    try:
        from zoneinfo import ZoneInfo
        return int(local.replace(tzinfo=ZoneInfo(tzname)).utcoffset().total_seconds())
    except Exception:  # noqa: BLE001 - unknown zone or no tz database: Open-Meteo's offset
        return fallback


# the time zones of the places coupled-carla's maps and twins are in: (south, west, north, east, IANA zone), first
# match wins; elsewhere Open-Meteo's zone, else solar time from the longitude (which is up to ~2.5 h off in western
# Europe in summer: Salamanca at "12:30" would get the sun of 10:05)
ZONES = (
    (49.4, 2.5, 53.6, 7.3, "Europe/Amsterdam"), (49.4, 2.5, 51.6, 6.5, "Europe/Brussels"),
    (35.9, -9.6, 43.9, 3.4, "Europe/Madrid"), (41.3, -5.2, 51.2, 9.6, "Europe/Paris"),
    (45.8, 5.9, 47.9, 10.5, "Europe/Zurich"), (47.2, 5.8, 55.1, 15.1, "Europe/Berlin"),
    (59.7, 19.0, 70.1, 31.6, "Europe/Helsinki"), (49.9, -8.7, 60.9, 1.8, "Europe/London"),
    (44.3, 22.1, 52.4, 40.3, "Europe/Kyiv"), (24.0, 122.9, 45.6, 146.0, "Asia/Tokyo"),
    (-2.9, 28.8, -1.0, 30.9, "Africa/Kigali"), (-35.0, 16.4, -22.1, 33.0, "Africa/Johannesburg"),
    (-47.5, 166.0, -34.0, 179.0, "Pacific/Auckland"), (24.5, -87.7, 47.5, -66.9, "America/New_York"),
)


def zone_of(lat, lon):
    """The IANA time zone of a place from ZONES, or None."""
    for s, w, n, e, z in ZONES:
        if s <= lat <= n and w <= lon <= e:
            return z
    return None


def local_offset(lat, lon, local, fallback=None):
    """UTC offset (seconds, summer time included) of a naive local datetime at (lat, lon) by ZONES, else
    fallback."""
    z = zone_of(lat, lon)
    return _zone_offset(z, local, fallback) if z else fallback


def sun_position(lat, lon, utc):
    """Solar altitude and compass azimuth (degrees, 0 = north, 90 = east) at a UTC datetime (NOAA formulas)."""
    jd = utc.timestamp() / 86400.0 + 2440587.5
    t = (jd - 2451545.0) / 36525.0
    l0 = (280.46646 + t * (36000.76983 + 0.0003032 * t)) % 360
    m = 357.52911 + t * (35999.05029 - 0.0001537 * t)
    e = 0.016708634 - t * (0.000042037 + 0.0000001267 * t)
    c = (math.sin(math.radians(m)) * (1.914602 - t * (0.004817 + 0.000014 * t))
         + math.sin(math.radians(2 * m)) * (0.019993 - 0.000101 * t) + math.sin(math.radians(3 * m)) * 0.000289)
    true_long = l0 + c
    omega = 125.04 - 1934.136 * t
    app_long = true_long - 0.00569 - 0.00478 * math.sin(math.radians(omega))
    eps0 = 23 + (26 + (21.448 - t * (46.815 + t * (0.00059 - t * 0.001813))) / 60) / 60
    eps = eps0 + 0.00256 * math.cos(math.radians(omega))
    decl = math.degrees(math.asin(math.sin(math.radians(eps)) * math.sin(math.radians(app_long))))
    y = math.tan(math.radians(eps / 2)) ** 2
    eq_time = 4 * math.degrees(y * math.sin(2 * math.radians(l0)) - 2 * e * math.sin(math.radians(m))
                               + 4 * e * y * math.sin(math.radians(m)) * math.cos(2 * math.radians(l0))
                               - 0.5 * y * y * math.sin(4 * math.radians(l0))
                               - 1.25 * e * e * math.sin(2 * math.radians(m)))
    minutes = utc.hour * 60 + utc.minute + utc.second / 60
    tst = (minutes + eq_time + 4 * lon) % 1440
    ha = tst / 4 - 180
    zen = math.degrees(math.acos(max(-1.0, min(1.0, math.sin(math.radians(lat)) * math.sin(math.radians(decl))
                                               + math.cos(math.radians(lat)) * math.cos(math.radians(decl))
                                               * math.cos(math.radians(ha))))))
    alt = 90 - zen
    az = math.degrees(math.atan2(math.sin(math.radians(ha)),
                                 math.cos(math.radians(ha)) * math.sin(math.radians(lat))
                                 - math.tan(math.radians(decl)) * math.cos(math.radians(lat))))
    return alt, (az + 180) % 360


def sun_at(lat, lon, local, offset_s=None):
    """sun_position at a naive local clock time at (lat, lon). offset_s: the clock's UTC offset (s); None: the
    place's zone (ZONES), else solar time from the longitude, as run.set_weather reads a clock time offline."""
    if offset_s is None:
        offset_s = local_offset(lat, lon, local)
    if offset_s is None:
        offset_s = lon * 240.0
    return sun_position(lat, lon, (local - timedelta(seconds=offset_s)).replace(tzinfo=timezone.utc))


def clear_sky_direct(alt):
    """Direct (beam) sunlight on a horizontal surface under a clear sky (W/m2) at sun altitude alt (deg): Meinel's
    beam attenuation with Kasten and Young's air mass."""
    if alt <= 0.5:
        return 0.0
    s = math.sin(math.radians(alt))
    am = 1.0 / (s + 0.50572 * (alt + 6.07995) ** -1.6364)
    return 1353.0 * 0.7 ** (am ** 0.678) * s


def sun_beam(rec, alt):
    """The share of the clear-sky direct sunlight that reached the ground that hour (0 overcast .. 1 clear), from
    Open-Meteo's direct_radiation; None without it or with the sun under 3 degrees."""
    d = rec.get("direct_radiation")
    if d is None or alt < 3.0:
        return None
    return max(0.0, min(1.0, float(d) / max(clear_sky_direct(alt), 1e-6)))


# clouds "light": CARLA 1.0 closes its overcast deck from cloudiness 80, so the hour's beam share must be this low
# before a render commits to a grey sky. Under it the street photos were overcast (17 of 17 white or pale skies on
# the round-77 views); between 0.1 and 0.2, where 100 x (1 - beam) put the deck before, 9 of 20 had a blue sky
# (hourly modelled radiation is too coarse to tell a sunny spell from a grey one there) (light77b, 2026-12-12).
DECK_BEAM = 0.1


def light_cloudiness(beam):
    """CARLA cloudiness from the share of the clear-sky direct sunlight that got through (0 .. 1): falls linearly
    from 80 at DECK_BEAM to 0 in full sun, and closes the deck (80 -> 100) only below DECK_BEAM."""
    beam = max(0.0, min(1.0, float(beam)))
    if beam >= DECK_BEAM:
        return round(80.0 * (1.0 - beam) / (1.0 - DECK_BEAM), 1)
    return round(80.0 + 20.0 * (DECK_BEAM - beam) / DECK_BEAM, 1)


def carla_weather_fields(rec, alt, az, cloud_scale=0.6, clouds="cover"):
    """Open-Meteo hour + sun position -> carla.WeatherParameters fields (see README for the mapping); cloud_scale:
    CARLA cloudiness per % of cloud cover (simulation.cloud_scale). clouds "light": cloudiness from how much of the
    clear-sky sunlight got through (light_cloudiness(sun_beam)), as CARLA 1.0 dims its sun by cloudiness and closes
    an overcast deck from 80; cloud cover x cloud_scale where the hour has no radiation."""
    rain = (rec.get("rain") or 0) + (rec.get("snowfall") or 0) * 0.7          # mm/h
    vis = rec.get("visibility")
    fog = 0.0 if vis is None or vis >= 10000 else min(100.0, 100.0 * (1 - vis / 10000.0) ** 1.5)
    return {
        # 100 % cover -> 60: above about 60 CARLA 0.9.16 renders an OpenDRIVE world's sky dark grey to black
        # (sky brightness 66, 18 and 1 of 255 at 60, 80 and 90, measured)
        "cloudiness": min(100.0, float(cloud_scale) * float(rec.get("cloud_cover") or 0))
        if clouds != "light" or sun_beam(rec, alt) is None else light_cloudiness(sun_beam(rec, alt)),
        "precipitation": min(100.0, rain * 20.0),
        "precipitation_deposits": min(100.0, (rec.get("precipitation_3h") or 0) * 15.0),
        "wetness": min(100.0, (rec.get("precipitation_3h") or 0) * 25.0),
        "wind_intensity": min(100.0, (rec.get("wind_speed_10m") or 0) * 2.0),
        "fog_density": fog,
        "fog_distance": 0.0 if vis is None else min(150.0, vis / 20.0),
        "sun_altitude_angle": alt,
        # CARLA's sun azimuth is the yaw the light travels along (0: light towards +x = east, so the sun in the
        # west; measured with a pole's shadow): compass bearing of the sun + 90
        "sun_azimuth_angle": (az + 90.0) % 360.0,
    }
