"""Municipal tree registers: every tree a city manages, at its own position, with its genus and size.

Where a city publishes its tree register, the scenery plants those trees (provenance "register", source = the
register's name) and guesses only elsewhere: OSM trees that are the same tree are left out, OSM tree rows and the
park/wood fill give way to them, and the canopy map (canopy.py) adds only the crowns no tree stands under
(scenery.build). Registers differ in what they measure; each record becomes an OSM-like node with OSM's tree tags:

    natural=tree, genus, species, height (m), diameter_crown (m), circumference (m at 1.3 m), start_date (year)

and what a register lacks comes from the genus's form (FORM: crown width over height and height from trunk
diameter, fitted on the Lyon register's 103,000 trees with all three measured; tools/tree_registers.py allometry).

A new city joins with one entry in REGISTERS: its box, its protocol (ods: Opendatasoft, wfs: OGC WFS with GeoJSON,
socrata: Socrata SODA, dso: Amsterdam's DSO API, csv: one file), where its fields are and what they hold, and its
licence. cached() fetches the registers whose box holds the map into real/tree_registers.json.

Opt-in (map.scenery.tree_registers: true; off by default): the full re-plant from the registers (rounds r77t-r77w,
trees77, 2026-12-12) put the register trees where AHN sees vegetation (93-94 %) but lowered the realism score of the
Eindhoven and TU/e renders on the held-out photos (README, "Tree registers"). A map without the option is planted as
before: realworld.MUNICIPAL's own trees (Eindhoven, Amsterdam, NYC's 2015 census) within 3 m replace OSM's.
"""
from __future__ import annotations

import csv
import io
import math
import re

import requests

# --- the registers ---------------------------------------------------------------------------------------------
# fields: {our name: the register's field}; ours: species (Latin, "Genus species ..."), genus, epithet (species
# without the genus), name_ja (a Japanese name: JA_GENUS), height (m), height_class (text: a class -> metres),
# crown (diameter, m), circumference (cm), dbh_cm, dbh_in, dbh_class (text, cm), planted (a year or a date),
# lat/lon (csv only), point (socrata: the location column), keep (a filter on a field: (field, values)).

REGISTERS = [
    {"name": "eindhoven", "area": (51.38, 5.38, 51.50, 5.57), "protocol": "ods",
     "url": "https://data.eindhoven.nl/api/explore/v2.1/catalog/datasets/bomen/exports/json",
     "point": "geo_point_2d", "source": "eindhoven-bomen",
     "fields": {"species": "boomsoort", "height_class": "hoogte", "planted": "plantjaar"},
     "what": "Gemeente Eindhoven open data: bomen (species, height class, planting year)",
     "licence": "public domain (data.eindhoven.nl)"},
    {"name": "amsterdam", "area": (52.27, 4.72, 52.43, 5.08), "protocol": "dso",
     "url": "https://api.data.amsterdam.nl/v1/bomen/stamgegevens/", "collection": "stamgegevens",
     "source": "amsterdam-bomen", "keep": ("typeSoortnaam", ("Bomen", None, "")),
     "fields": {"species": "soortnaam", "height_class": "boomhoogteklasseActueel", "dbh_class": "stamdiameterklasse",
                "planted": "jaarVanAanleg"},
     "what": "Gemeente Amsterdam open data: bomen (stamgegevens: species, height class, year), api.data.amsterdam.nl",
     "licence": "open data (data.amsterdam.nl terms of use)"},
    {"name": "nyc_forestry", "area": (40.49, -74.27, 40.92, -73.68), "protocol": "socrata",
     "url": "https://data.cityofnewyork.us/resource/hn5i-inap.json", "point": "location",
     "where": "tpstructure='Full'", "source": "nyc-forestry-tree-points",
     "fields": {"species": "genusspecies", "dbh_in": "dbh", "planted": "planteddate"},
     "what": "NYC Parks Forestry Tree Points (street and park trees, kept current; trunk diameter)",
     "licence": "NYC Open Data terms of use"},
    {"name": "helsinki", "area": (60.10, 24.78, 60.30, 25.26), "protocol": "wfs",
     "url": "https://kartta.hel.fi/ws/geoserver/avoindata/wfs", "layer": "avoindata:Puurekisteri_piste",
     "source": "helsinki-puurekisteri",
     "fields": {"genus": "suku", "epithet": "laji", "dbh_class": "kokoluokka", "planted": "istutusvuosi"},
     "what": "City of Helsinki urban tree database (Puurekisteri: genus, species, trunk diameter class)",
     "licence": "CC BY 4.0"},
    {"name": "lyon", "area": (45.55, 4.65, 45.95, 5.15), "protocol": "wfs",
     "url": "https://data.grandlyon.com/geoserver/metropole-de-lyon/ows",
     "layer": "metropole-de-lyon:abr_arbres_alignement.abrarbre", "source": "lyon-arbres-alignement",
     "fields": {"genus": "genre", "epithet": "espece", "height": "hauteurtotale_m", "crown": "diametrecouronne_m",
                "circumference": "circonference_cm", "planted": "anneeplantation"},
     "what": "Métropole de Lyon: arbres d'alignement (genus, species, height, crown, trunk circumference)",
     "licence": "Licence Ouverte 2.0 (Etalab)"},
    {"name": "tokyo", "area": (35.50, 139.55, 35.82, 139.92), "protocol": "csv",
     "url": "https://www.opendata.metro.tokyo.lg.jp/kensetsu/tokyo_gairoju.csv", "encoding": "cp932",
     "source": "tokyo-gairoju",
     "fields": {"lat": "緯度", "lon": "経度", "name_ja": "樹種", "height": "樹高(m)", "crown": "枝張(m)",
                "circumference": "幹周(cm）"},
     "what": "Tokyo Metropolitan Government, Bureau of Construction: street trees of the metropolitan roads in the "
             "23 wards (species, height, crown spread, trunk circumference)",
     "licence": "CC BY 4.0"},
]

HEIGHT_CLASSES = {"0-6": 4.5, "6-9": 7.5, "9-12": 10.5, "12-15": 13.5, "15-18": 16.5, "18-24": 21.0, ">24": 26.0}
MAX_TREES = 200000      # a register query of one map's box never holds more (Tokyo's whole file: 144,000)
TIMEOUT = 180


def ua():
    from . import realworld
    return realworld.UA


def covering(bbox):
    """The registers whose area holds the box's centre."""
    lat, lon = (bbox[0] + bbox[2]) / 2, (bbox[1] + bbox[3]) / 2
    return [r for r in REGISTERS if r["area"][0] <= lat <= r["area"][2] and r["area"][1] <= lon <= r["area"][3]]


def by_name(name):
    for r in REGISTERS:
        if r["name"] == name:
            return r
    raise KeyError(name)


# --- what a genus looks like -------------------------------------------------------------------------------------
# crown diameter / height, and height (m) = a * dbh (cm) ** b: median ratio and a log-log fit per genus on the Lyon
# register (2026-12-12: 103,124 trees with height, crown and circumference; genera with >= 500 trees)
FORM = {
    "platanus": (0.67, 1.97, 0.57), "acer": (0.54, 1.97, 0.49), "quercus": (0.50, 1.95, 0.50),
    "fraxinus": (0.57, 2.11, 0.46), "celtis": (0.67, 2.54, 0.37), "tilia": (0.70, 2.02, 0.47),
    "prunus": (0.50, 2.66, 0.31), "pyrus": (0.50, 2.38, 0.41), "sophora": (0.77, 2.52, 0.38),
    "styphnolobium": (0.77, 2.52, 0.38), "gleditsia": (0.50, 2.60, 0.39), "alnus": (0.40, 1.98, 0.52),
    "ulmus": (0.43, 2.10, 0.47), "corylus": (0.57, 2.29, 0.42), "zelkova": (0.57, 3.12, 0.29),
    "koelreuteria": (0.60, 3.28, 0.21), "malus": (0.50, 1.76, 0.48), "aesculus": (0.71, 1.77, 0.50),
    "cedrus": (0.67, 1.41, 0.58), "pinus": (0.67, 1.68, 0.50), "liquidambar": (0.50, 2.11, 0.48),
    "carpinus": (0.60, 1.75, 0.53), "magnolia": (0.57, 2.34, 0.38), "populus": (0.43, 0.82, 0.83),
    "robinia": (0.57, 1.47, 0.60), "ostrya": (0.71, 1.96, 0.47),
}
FORM_DEFAULT = (0.60, 1.64, 0.56)       # all 103,124 trees
H_MIN, H_MAX = 2.0, 35.0


# height (m) by age (years since planting): the median of the Lyon register's 83,000 dated trees (street trees are
# planted at 4-6 m), for registers that give a planting year but no size (Eindhoven's private trees)
AGE_HEIGHT = ((0, 5.0), (5, 6.0), (10, 6.5), (15, 7.0), (25, 9.0), (37, 13.0), (52, 15.0), (80, 17.0), (120, 20.0))


def height_from_age(years):
    if years is None or years < 0:
        return None
    for (a0, h0), (a1, h1) in zip(AGE_HEIGHT, AGE_HEIGHT[1:]):
        if years <= a1:
            return h0 + (h1 - h0) * (years - a0) / (a1 - a0)
    return AGE_HEIGHT[-1][1]


def form(genus):
    return FORM.get((genus or "").lower(), FORM_DEFAULT)


def height_from_dbh(genus, dbh_cm):
    a, b = form(genus)[1:]
    return max(H_MIN, min(H_MAX, a * dbh_cm ** b)) if dbh_cm and dbh_cm > 0 else None


def crown_from_height(genus, height):
    return form(genus)[0] * height if height else None


# --- Japanese names (Tokyo) ---------------------------------------------------------------------------------------
JA_GENUS = {
    "イチョウ": "Ginkgo", "トキワマンサク": "Loropetalum", "ハナミズキ": "Cornus", "スズカケノキ": "Platanus",
    "プラタナス": "Platanus", "トウカエデ": "Acer", "キンモクセイ": "Osmanthus", "ケヤキ": "Zelkova",
    "クスノキ": "Cinnamomum", "ムクゲ": "Hibiscus", "ハナカイドウ": "Malus", "モッコク": "Ternstroemia",
    "マテバシイ": "Lithocarpus", "ハナズオウ": "Cercis", "クロガネモチ": "Ilex", "ヤマモモ": "Morella",
    "ホルトノキ": "Elaeocarpus", "ソヨゴ": "Ilex", "コブシ": "Magnolia", "アメリカフウ": "Liquidambar",
    "アオギリ": "Firmiana", "マサキ": "Euonymus", "サルスベリ": "Lagerstroemia", "ウバメガシ": "Quercus",
    "ユリノキ": "Liriodendron", "エンジュ": "Styphnolobium", "カツラ": "Cercidiphyllum",
    "カラタネオガタマ": "Magnolia", "ヤマボウシ": "Cornus", "モミジバフウ": "Liquidambar", "シラカシ": "Quercus",
    "ライラック": "Syringa", "フウ": "Liquidambar", "ロウバイ": "Chimonanthus", "マンサク": "Hamamelis",
    "ツゲ": "Buxus", "アキニレ": "Ulmus", "シャリンバイ": "Rhaphiolepis", "ドウダンツツジ": "Enkianthus",
    "イスノキ": "Distylium", "サンゴジュ": "Viburnum", "モチノキ": "Ilex", "サカキ": "Cleyera", "イヌツゲ": "Ilex",
    "アジサイ": "Hydrangea", "カナメモチ": "Photinia", "ボダイジュ": "Tilia", "ナンテン": "Nandina",
    "ネズミモチ": "Ligustrum", "クチナシ": "Gardenia", "フェイジョア": "Acca", "カクレミノ": "Dendropanax",
    "ナンキンハゼ": "Triadica", "ギンバイカ": "Myrtus", "ナナカマド": "Sorbus", "トチノキ": "Aesculus",
    "スダジイ": "Castanopsis", "ユキヤナギ": "Spiraea", "ニシキギ": "Euonymus", "ユズリハ": "Daphniphyllum",
    "アベリア": "Abelia", "タブノキ": "Machilus", "ゲッケイジュ": "Laurus", "オガタマノキ": "Magnolia",
    "ウメモドキ": "Ilex", "ヒメリンゴ": "Malus", "ニワウメ": "Prunus", "ナツツバキ": "Stewartia",
    "ハクウンボク": "Styrax", "ハマヒサカキ": "Eurya", "モクレン": "Magnolia", "マユミ": "Euonymus",
    "ヒイラギ": "Osmanthus", "シマトネリコ": "Fraxinus", "トネリコ": "Fraxinus", "ヨウコウ": "Prunus",
    "シナノキ": "Tilia", "メタセコイア": "Metasequoia", "ヒマラヤスギ": "Cedrus", "クロマツ": "Pinus",
    "アカマツ": "Pinus", "ポプラ": "Populus", "オリーブ": "Olea", "ハルニレ": "Ulmus", "エゴノキ": "Styrax",
    "ムクノキ": "Aphananthe", "エノキ": "Celtis", "ウメ": "Prunus", "モモ": "Prunus", "コナラ": "Quercus",
    "クヌギ": "Quercus", "アラカシ": "Quercus", "シイ": "Castanopsis", "カシ": "Quercus",
}
JA_SUFFIX = [("ザクラ", "Prunus"), ("サクラ", "Prunus"), ("モミジ", "Acer"), ("カエデ", "Acer"),
             ("ツバキ", "Camellia"), ("サザンカ", "Camellia"), ("モクセイ", "Osmanthus"), ("ヤナギ", "Salix"),
             ("マンサク", "Loropetalum"), ("ヤマボウシ", "Cornus"), ("カナメモチ", "Photinia"), ("モモ", "Prunus"),
             ("イブキ", "Juniperus"), ("ヒノキ", "Chamaecyparis"), ("マツ", "Pinus"), ("ガシ", "Quercus"),
             ("カシ", "Quercus"), ("ニレ", "Ulmus"), ("フウ", "Liquidambar"), ("ツゲ", "Ilex")]


def ja_genus(name):
    """The Latin genus of a Japanese tree name (katakana), or "" when not known."""
    n = (name or "").strip().replace("常緑", "").replace("ジョウリョク", "")
    if n in JA_GENUS:
        return JA_GENUS[n]
    for suf, g in JA_SUFFIX:
        if n.endswith(suf):
            return g
    for k in sorted(JA_GENUS, key=len, reverse=True):
        if len(k) >= 3 and k in n:
            return JA_GENUS[k]
    return ""


# --- parsing --------------------------------------------------------------------------------------------------

def _num(v):
    try:
        x = float(str(v).replace(",", ".")) if v not in (None, "") else None
    except ValueError:
        return None
    return x if x is not None and math.isfinite(x) else None


def class_value(text, table=None):
    """A class label -> its middle value: '15-18' -> 16.5, 'e. 15 tot 18 m.' -> 16.5, '10 - 20 cm' -> 15,
    'a. tot 6 m.' -> 4.5 (the lower edge 3 m short of the upper), '>24' / 'meer dan 24' -> 26 (2 m over)."""
    if text in (None, ""):
        return None
    t = str(text)
    if table and t in table:
        return table[t]
    nums = [float(v) for v in re.findall(r"\d+(?:[.,]\d+)?", t.replace(",", "."))]
    if len(nums) >= 2:
        return (nums[-2] + nums[-1]) / 2
    if nums:
        if ">" in t or "meer" in t or "yli" in t or "over" in t:
            return nums[-1] + 2.0
        return nums[-1] - 1.5
    return None


def _year(v):
    m = re.search(r"(1[6-9]\d\d|20\d\d)", str(v or ""))
    return m.group(1) if m else None


def record(reg, props, lat, lon):
    """One register row -> an OSM-like node (dict), or None when it is no tree or has no position."""
    f = reg["fields"]
    if lat is None or lon is None:
        return None
    keep = reg.get("keep")
    if keep and props.get(keep[0]) not in keep[1]:
        return None

    def g(k):
        return props.get(f[k]) if k in f else None
    species = (g("species") or "").strip()
    species = re.split(r"\s+-\s+", species)[0].strip()       # NYC: "Acer nigrum - black maple"
    genus = (g("genus") or "").strip() or (species.split(" ")[0] if species else "")
    if not genus and "name_ja" in f:
        genus = ja_genus(g("name_ja"))
    if "epithet" in f and genus and not species:
        ep = (g("epithet") or "").strip()
        species = f"{genus} {ep}".strip() if ep and ep.lower() not in ("sp", "sp.", "spp") else genus
    genus = genus[:1].upper() + genus[1:].lower() if genus else ""
    if genus.lower() in ("onbekend", "unknown", "vacant", "dead", "stump"):
        genus = ""
    height = _num(g("height")) if "height" in f else None
    if height is None and "height_class" in f:
        height = class_value(g("height_class"), reg.get("height_classes", HEIGHT_CLASSES))
    crown = _num(g("crown")) if "crown" in f else None
    dbh = None
    if "circumference" in f and _num(g("circumference")):
        dbh = _num(g("circumference")) / math.pi
    elif "dbh_cm" in f:
        dbh = _num(g("dbh_cm"))
    elif "dbh_in" in f and _num(g("dbh_in")):
        dbh = _num(g("dbh_in")) * 2.54
    if dbh is None and "dbh_class" in f:
        dbh = class_value(g("dbh_class"))
    if height is not None and height <= 0:
        height = None
    if crown is not None and crown <= 0:
        crown = None
    tags = {"natural": "tree", "genus": genus, "species": species or genus, "source": reg["source"]}
    if "name_ja" in f and g("name_ja"):
        tags["taxon:ja"] = str(g("name_ja")).strip()
    if height:
        tags["height"] = f"{height:.1f}"
    if crown:
        tags["diameter_crown"] = f"{crown:.1f}"
    if dbh:
        tags["circumference"] = f"{dbh * math.pi / 100:.2f}"      # OSM: metres, at 1.3 m
    y = _year(g("planted")) if "planted" in f else None
    if y:
        tags["start_date"] = y
    return {"type": "node", "lat": float(lat), "lon": float(lon), "tags": tags, "_src": reg["name"]}


def size(tags):
    """(height m, crown diameter m, how) of a tree from its tags: measured where given, else from the genus's form
    (height from the trunk, crown from the height); (None, None, "") when nothing says."""
    genus = (tags.get("genus") or tags.get("species") or "").split(" ")[0]
    h = _num(tags.get("height"))
    how = []
    if h is None:
        circ = _num(tags.get("circumference"))
        if circ:
            h = height_from_dbh(genus, circ * 100 / math.pi)
            how.append("height from trunk")
    if h is None and _year(tags.get("start_date")):
        import time
        h = height_from_age(time.gmtime().tm_year - int(_year(tags["start_date"])))
        how.append("height from age")
    c = _num(tags.get("diameter_crown"))
    if c is None and h is not None:
        c = crown_from_height(genus, h)
        how.append("crown from height")
    return h, c, ", ".join(how)


# --- fetching -------------------------------------------------------------------------------------------------

def _ods(reg, bbox):
    s, w, n, e = bbox
    pt = reg["point"]
    sel = ",".join(sorted(set(reg["fields"].values()) | {pt}))
    rows = requests.get(reg["url"], params={"where": f"in_bbox({pt},{s},{w},{n},{e})", "select": sel},
                        headers=ua(), timeout=TIMEOUT).json()
    out = []
    for r in rows if isinstance(rows, list) else []:
        p = r.get(pt) or {}
        out.append(record(reg, r, p.get("lat"), p.get("lon")))
    return out


def _wfs(reg, bbox, page=10000):
    s, w, n, e = bbox
    out, start = [], 0
    while start < MAX_TREES:
        j = requests.get(reg["url"], params={
            "service": "WFS", "version": "2.0.0", "request": "GetFeature", "typeNames": reg["layer"],
            "outputFormat": "application/json", "srsName": "EPSG:4326", "count": page, "startIndex": start,
            "bbox": f"{s},{w},{n},{e},urn:ogc:def:crs:EPSG::4326"}, headers=ua(), timeout=TIMEOUT).json()
        feats = j.get("features") or []
        for ft in feats:
            gm = ft.get("geometry") or {}
            if gm.get("type") != "Point":
                continue
            lon, lat = gm["coordinates"][:2]
            out.append(record(reg, ft.get("properties") or {}, lat, lon))
        if len(feats) < page:
            break
        start += page
    return out


def _socrata(reg, bbox, page=50000):
    s, w, n, e = bbox
    pt = reg["point"]
    where = f"within_box({pt},{n},{w},{s},{e})" + (f" AND {reg['where']}" if reg.get("where") else "")
    sel = ",".join(sorted(set(reg["fields"].values()) | {pt}))
    out, off = [], 0
    while off < MAX_TREES:
        rows = requests.get(reg["url"], params={"$select": sel, "$where": where, "$limit": page, "$offset": off,
                                                "$order": ":id"}, headers=ua(), timeout=TIMEOUT).json()
        if not isinstance(rows, list):
            raise ValueError(f"{reg['name']}: {str(rows)[:200]}")
        for r in rows:
            p = r.get(pt) or {}
            c = p.get("coordinates") or [None, None]
            out.append(record(reg, r, c[1], c[0]))
        if len(rows) < page:
            break
        off += page
    return out


def _dso(reg, bbox):
    """Amsterdam's DSO API (RD New), paged by its next links."""
    from pyproj import Transformer
    s, w, n, e = bbox
    to_rd = Transformer.from_crs("EPSG:4326", "EPSG:28992", always_xy=True)
    to_ll = Transformer.from_crs("EPSG:28992", "EPSG:4326", always_xy=True)
    xs, ys = to_rd.transform([w, e, e, w], [s, s, n, n])
    ring = ",".join(f"{x:.1f} {y:.1f}" for x, y in zip(list(xs) + [xs[0]], list(ys) + [ys[0]]))
    fields = sorted(set(reg["fields"].values()) | {"geometrie"} | ({reg["keep"][0]} if reg.get("keep") else set()))
    url, params = reg["url"], {"geometrie[intersects]": f"POLYGON(({ring}))", "_pageSize": 5000, "_format": "json",
                               "_fields": ",".join(fields)}
    hdr = dict(ua(), **{"Accept-Crs": "EPSG:28992", "Content-Crs": "EPSG:28992"})
    out = []
    while url and len(out) < MAX_TREES:
        j = requests.get(url, params=params, headers=hdr, timeout=TIMEOUT).json()
        for t in (j.get("_embedded") or {}).get(reg["collection"], []):
            gm = t.get("geometrie") or {}
            if gm.get("type") != "Point":
                continue
            lon, lat = to_ll.transform(*gm["coordinates"][:2])
            out.append(record(reg, t, lat, lon))
        url = ((j.get("_links") or {}).get("next") or {}).get("href")
        params = None       # the next link carries them
    return out


def _csv(reg, bbox):
    s, w, n, e = bbox
    r = requests.get(reg["url"], headers=ua(), timeout=TIMEOUT)
    r.raise_for_status()
    text = r.content.decode(reg.get("encoding", "utf-8"), errors="replace")
    f = reg["fields"]
    out = []
    for row in csv.DictReader(io.StringIO(text)):
        row = {(k or "").strip(): v for k, v in row.items()}
        lat, lon = _num(row.get(f["lat"])), _num(row.get(f["lon"]))
        if lat is None or lon is None or not (s <= lat <= n and w <= lon <= e):
            continue
        out.append(record(reg, row, lat, lon))
    return out


PROTOCOLS = {"ods": _ods, "wfs": _wfs, "socrata": _socrata, "dso": _dso, "csv": _csv}


def fetch(reg, bbox):
    """The register's trees in the box as OSM-like nodes (ids -9e6 - i), [] when it has none there; raises when
    the register does not answer (the caller keeps OSM's trees and asks again next build)."""
    got = [x for x in PROTOCOLS[reg["protocol"]](reg, bbox) if x is not None]
    base = -9_000_000 - 100_000 * REGISTERS.index(reg) if reg in REGISTERS else -9_000_000
    for i, x in enumerate(got):
        x["id"] = base - i
    return got


CACHE_VERSION = 1


def cached(bbox, path, log=print, refresh=False):
    """{elements, sources, version}: the trees of the registers covering the box, from path (real/tree_registers.json)
    or fetched and written there. A register that does not answer is logged and the result is not cached."""
    import json
    from pathlib import Path
    path = Path(path)
    if path.exists() and not refresh:
        data = json.loads(path.read_text())
        if data.get("version") == CACHE_VERSION:
            return data
    els, used, failed = [], [], False
    for reg in covering(bbox):
        try:
            got = fetch(reg, bbox)
        except Exception as err:  # noqa: BLE001 - the register is down: not cached, asked again next time
            log(f"{reg['name']} tree register failed ({err})")
            failed = True
            continue
        els += [dict(x, _src=reg["name"]) for x in got]       # provenance ("register", name)
        used.append(reg["name"])
        log(f"{reg['what']}: {len(got)} trees")
    data = {"elements": els, "sources": used, "version": CACHE_VERSION}
    if not failed:
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(data))
    return data
