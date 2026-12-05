"""The place type around a trial's route, from OpenStreetMap, and its local road-user multipliers.

CROWD gives a city's road users per minute (crowdtraffic.py, crowdpeds.py), but its dashcam segments carry no
position, so it cannot tell a Dutch campus from a ring road in the same city. This module looks at OSM around the
participants' starts and routes (and a drone's flight) and picks the place type (data/landuse_mix.json, in its
priority order): campus, pedestrian_zone, station, shopping, industrial, residential, arterial or urban. The type's
multipliers scale the city's rates where the participants are:

- persons: the crowd's walkers per km of kerb (crowdpeds.behaviour; its max_count up to twice);
- bicycles: the bike window's bikes per motor vehicle and its floor of bikes per km of route (bikewindow.py);
- motor: the main roads' class flows on edges inside a campus or pedestrian zone (counts.class_flows);
- buses and trucks: reported, used by the multipliers' table only.

OSM features are fetched once per map (Overpass, real/landuse.json): campus and land-use polygons, pedestrian ways
and squares, stations, shops and main roads. classify() is pure (shapely). Settings: traffic.local (config.py).
"""
import json
import math
from functools import lru_cache
from pathlib import Path

DATA = Path(__file__).resolve().parent / "data" / "landuse_mix.json"
DEFAULTS = {"enabled": True, "type": "auto"}
VERSION = 4          # of real/landuse.json (2: tertiary roads as collectors; 3: bicycle parking with capacity; 4: its
                     # type, covered, access and location, and the entrances of buildings)     # type: "auto" (from OSM) or a place type of landuse_mix.json


@lru_cache(maxsize=None)
def table():
    return json.loads(DATA.read_text(encoding="utf-8"))


def settings(tc):
    return {**DEFAULTS, **((tc.get("traffic") or {}).get("local") or {})}


def factors(place_type):
    t = table()["types"].get(place_type) or table()["types"]["urban"]
    return {k: float(t[k]) for k in ("persons", "bicycles", "motor", "buses", "trucks")}


# --- OSM -------------------------------------------------------------------------------------------------------------

QUERY = ('[out:json][timeout:{t}];('
         'way["amenity"~"^(university|college)$"]{b};relation["amenity"~"^(university|college)$"]{b};'
         'way["landuse"~"^(education|university|residential|industrial|retail|commercial)$"]{b};'
         'relation["landuse"~"^(education|university|residential|industrial|retail|commercial)$"]{b};'
         'way["highway"="pedestrian"]{b};way["place"="square"]{b};'
         'node["railway"="station"]{b};node["public_transport"="station"]{b};way["railway"="station"]{b};'
         'node["shop"]{b};way["highway"~"^(trunk|primary|secondary|tertiary)$"]{b};'
         'node["amenity"="bicycle_parking"]{b};way["amenity"="bicycle_parking"]{b};'
         'node["entrance"]{b};'
         ');out geom;')
BIKE_PARKING_TAGS = ("bicycle_parking", "covered", "access", "location", "layer", "fee")   # kept per bike park


def fetch(map_dir, bbox, timeout=90):
    """OSM features of the box (cached in real/landuse.json): {"polygons": [{"kind", "ring"}], "pedestrian": [lines],
    "stations": [[lat, lon]], "shops": [[lat, lon]], "arterials": [lines], "collectors": [tertiary lines]}; lat/lon
    lists."""
    path = Path(map_dir) / "real" / "landuse.json"
    if path.exists():
        cached = json.loads(path.read_text())
        if cached.get("version") == VERSION:
            return cached
    import requests
    from .realworld import OVERPASS, UA
    s, w, n, e = bbox
    pad = 0.003
    q = QUERY.format(t=timeout, b=f"({s - pad},{w - pad},{n + pad},{e + pad})")
    data = None
    for url in OVERPASS:
        try:
            r = requests.post(url, data={"data": q}, headers=UA, timeout=timeout + 5)
            r.raise_for_status()
            data = r.json()
            break
        except (requests.RequestException, ValueError):
            continue
    if data is None:
        raise RuntimeError("no Overpass server answered")
    out = parse(data)
    out["source"] = "OpenStreetMap via Overpass (ODbL)"
    out["version"] = VERSION
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(out))
    return out


def parse(data):
    """Overpass JSON -> the lists fetch() caches."""
    out = {"polygons": [], "pedestrian": [], "stations": [], "shops": [], "arterials": [], "collectors": [],
           "bike_parking": [],     # [lat, lon, capacity or None, ring or None, {type, covered, ...}] (streetlife)
           "entrances": []}        # [lat, lon] of building entrances (streetlife keeps bikes out of the doors)

    def ring(geom):
        return [[g["lat"], g["lon"]] for g in geom or [] if "lat" in g]
    for el in data.get("elements", []):
        tags = el.get("tags") or {}
        if tags.get("amenity") == "bicycle_parking":
            g = ring(el.get("geometry")) if el["type"] == "way" else []
            lat, lon = (el["lat"], el["lon"]) if el["type"] == "node" else \
                ((sum(q[0] for q in g) / len(g), sum(q[1] for q in g) / len(g)) if g else (None, None))
            if lat is not None:
                try:
                    cap = int(float(str(tags.get("capacity", "")).split(";")[0]))
                except ValueError:
                    cap = None
                info = {k: str(tags[k]) for k in BIKE_PARKING_TAGS if k in tags}
                out["bike_parking"].append([lat, lon, cap, g if len(g) >= 4 else None, info])
            continue
        if el["type"] == "node":
            p = [el["lat"], el["lon"]]
            if tags.get("entrance") and tags.get("entrance") != "no":
                out["entrances"].append(p)
            if tags.get("railway") == "station" or tags.get("public_transport") == "station":
                out["stations"].append(p)
            if tags.get("shop"):
                out["shops"].append(p)
            continue
        kind = None
        if tags.get("amenity") in ("university", "college") or tags.get("landuse") in ("education", "university"):
            kind = "campus"
        elif tags.get("landuse") in ("residential", "industrial", "retail", "commercial"):
            kind = tags["landuse"]
        elif tags.get("place") == "square" or (tags.get("highway") == "pedestrian" and tags.get("area") == "yes"):
            kind = "pedestrian_area"
        if el["type"] == "way":
            g = ring(el.get("geometry"))
            if tags.get("railway") == "station" and g:
                out["stations"].append([sum(p[0] for p in g) / len(g), sum(p[1] for p in g) / len(g)])
            if tags.get("highway") == "pedestrian" and kind is None and len(g) >= 2:
                out["pedestrian"].append(g)
            elif tags.get("highway") in ("trunk", "primary", "secondary") and len(g) >= 2:
                out["arterials"].append(g)
            elif tags.get("highway") == "tertiary" and len(g) >= 2:
                out["collectors"].append(g)
            elif kind and len(g) >= 4:
                out["polygons"].append({"kind": kind, "ring": g})
        elif el["type"] == "relation" and kind:
            for m in el.get("members") or []:
                g = ring(m.get("geometry"))
                if m.get("role") == "outer" and len(g) >= 4:
                    out["polygons"].append({"kind": kind, "ring": g})
    return out


# --- classification (pure) -------------------------------------------------------------------------------------------

def _xy(lat, lon, lat0, lon0):
    return ((lon - lon0) * 111320.0 * math.cos(math.radians(lat0)), (lat - lat0) * 110540.0)


def classify_point(lat, lon, osm, rules=None):
    """(place type, evidence) at one point."""
    from shapely.geometry import LineString, Point, Polygon
    r = {**table()["rules"], **(rules or {})}
    p = Point(0.0, 0.0)

    def poly(ring):
        try:
            g = Polygon([_xy(a, b, lat, lon) for a, b in ring])
            return g if g.is_valid else g.buffer(0)
        except ValueError:
            return None

    def line(pts):
        return LineString([_xy(a, b, lat, lon) for a, b in pts])
    near = {}
    for pg in osm.get("polygons", []):
        if abs(pg["ring"][0][0] - lat) > 0.05 or abs(pg["ring"][0][1] - lon) > 0.08:
            continue
        g = poly(pg["ring"])
        if g is not None and not g.is_empty and g.contains(p):
            near.setdefault(pg["kind"], True)
    rad = float(r["radius_m"])
    disc = p.buffer(rad)
    if "campus" in near:
        return "campus", "inside an OSM university/college area"
    ped_len = sum(line(l).intersection(disc).length for l in osm.get("pedestrian", [])
                  if abs(l[0][0] - lat) < 0.02 and abs(l[0][1] - lon) < 0.03)
    road_len = ped_len + sum(line(l).intersection(disc).length for l in osm.get("arterials", [])
                             if abs(l[0][0] - lat) < 0.02 and abs(l[0][1] - lon) < 0.03)
    if "pedestrian_area" in near or (road_len > 0 and ped_len / road_len >= float(r["pedestrian_share"])
                                     and ped_len > 100.0):
        return "pedestrian_zone", f"pedestrian streets {ped_len:.0f} m within {rad:.0f} m"
    for st in osm.get("stations", []):
        x, y = _xy(st[0], st[1], lat, lon)
        if math.hypot(x, y) <= float(r["station_m"]):
            return "station", f"a station {math.hypot(x, y):.0f} m away"
    shops = sum(1 for s in osm.get("shops", []) if math.hypot(*_xy(s[0], s[1], lat, lon)) <= rad)
    density = shops / (math.pi * (rad / 1000.0) ** 2)
    if density >= float(r["shops_per_km2"]) or "retail" in near:
        return "shopping", f"{shops} shops within {rad:.0f} m ({density:.0f} per km2)"
    if "industrial" in near:
        return "industrial", "inside an OSM industrial area"
    def on(kind):
        return any(line(l).distance(p) <= float(r["arterial_m"]) for l in osm.get(kind, [])
                   if any(abs(q[0] - lat) < 0.02 and abs(q[1] - lon) < 0.03 for q in (l[0], l[-1], l[len(l) // 2])))
    on_arterial = on("arterials")
    on_collector = not on_arterial and on("collectors")
    if "residential" in near and not on_arterial and not on_collector:
        return "residential", "inside an OSM residential area, off main roads"
    if on_arterial:
        return "arterial", f"within {float(r['arterial_m']):.0f} m of a trunk, primary or secondary road"
    if on_collector:
        return "urban", f"on a tertiary road (a through street of the neighbourhood: the city's mix)"
    return "urban", "none of the above"


def classify(points, osm, rules=None):
    """(place type, {type: points}, evidence of the first point of that type) over the participants' points: the
    most frequent type, ties to the higher one in the priority list."""
    prio = table()["priority"]
    votes, ev = {}, {}
    for lat, lon in points:
        t, why = classify_point(lat, lon, osm, rules)
        votes[t] = votes.get(t, 0) + 1
        ev.setdefault(t, why)
    if not votes:
        return "urban", {}, "no points"
    best = max(votes, key=lambda t: (votes[t], -prio.index(t)))
    return best, votes, ev[best]


def points_of(cfg, step_m=80.0):
    """[(lat, lon)] of the participants: each spawn, route and destination point (routes resampled every step_m) and
    a drone bot's flight points."""
    pts = []
    for p in cfg.get("participants") or []:
        sp = p.get("spawn") or {}
        if "lat" in sp:
            pts.append((float(sp["lat"]), float(sp["lon"])))
        route = [(float(a), float(b)) for a, b, *_ in (p.get("route") or [])]
        bot = [(float(q[0]), float(q[1])) for q in ((p.get("bot") or {}).get("path") or []) if len(q) >= 2]
        for poly in (route, bot):
            for (a0, b0), (a1, b1) in zip(poly, poly[1:]):
                d = math.hypot(*_xy(a1, b1, a0, b0))
                n = max(1, int(d // step_m))
                pts += [(a0 + (a1 - a0) * k / n, b0 + (b1 - b0) * k / n) for k in range(1, n + 1)]
            if len(poly) == 1:
                pts.append(poly[0])
        dest = p.get("destination") or {}
        if "lat" in dest:
            pts.append((float(dest["lat"]), float(dest["lon"])))
    return pts


def plan(cfg, map_dir, bbox, log=print):
    """{"type", "factors", "votes", "evidence", "polygons" (campus / pedestrian rings for counts)} for the trial."""
    s = settings(cfg)
    if not s.get("enabled", True):
        return None
    if s.get("type", "auto") != "auto":
        t = s["type"]
        return {"type": t, "factors": factors(t), "votes": {}, "evidence": "traffic.local.type", "polygons": []}
    pts = points_of(cfg)
    if not pts:
        c = ((bbox[0] + bbox[2]) / 2, (bbox[1] + bbox[3]) / 2)
        pts = [c]
    osm = fetch(map_dir, bbox)
    t, votes, why = classify(pts, osm)
    rings = [pg["ring"] for pg in osm.get("polygons", []) if pg["kind"] in ("campus", "pedestrian_area")]
    return {"type": t, "factors": factors(t), "votes": votes, "evidence": why, "polygons": rings,
            "kinds": [pg["kind"] for pg in osm.get("polygons", []) if pg["kind"] in ("campus", "pedestrian_area")]}


def edge_scale(edges, plan_, net):
    """{edge id: motor factor} for the edges whose middle lies inside a campus or pedestrian area of the plan
    (counts.class_flows multiplies their class flow by it)."""
    if not plan_ or not plan_.get("polygons"):
        return {}
    from shapely.geometry import Point, Polygon
    polys = []
    for ring, kind in zip(plan_["polygons"], plan_.get("kinds") or []):
        try:
            g = Polygon([net.convertLonLat2XY(lon, lat) for lat, lon in ring])
            polys.append((g if g.is_valid else g.buffer(0), factors("campus" if kind == "campus" else
                                                                    "pedestrian_zone")["motor"]))
        except ValueError:
            continue
    out = {}
    for e in edges:
        sh = e["shape"]
        x, y = sh[len(sh) // 2]
        for g, f in polys:
            if g.contains(Point(x, y)):
                out[e["id"]] = f
                break
    return out
