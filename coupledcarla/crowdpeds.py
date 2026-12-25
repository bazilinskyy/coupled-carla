"""Pedestrians that behave like the real pedestrians of the map's country and are where real pedestrians are.

The crowd (traffic.walkers) is calibrated with CROWD, City Road Observations With Dashcams (crowd-dataset/crowd:
YouTube dashcam driving in 238 countries, with YOLO tracks; data CC BY 4.0), whose numbers per country and city are
in data/crowd_pedestrians.json (built by tools/crowd_table.py, which lists the versions used):

  how many      walkers per km of kerb in proportion to CROWD's pedestrians per minute of driving footage in the
                place (city, else country, else continent), relative to the world rate; at night the place's
                night/day ratio
  how fast      walking speeds drawn from crowd-city's median crossing speed of the place and its quartiles (m/s)
  how often     crossings per km walked in proportion to the share of the tracked pedestrians that crossed in front
  they cross    of the dashcam (crowd-city), relative to the world share
  where they    at a marked crossing (OSM highway=crossing) or a junction, or mid-block with the country's share of
  cross         crossings without a marked crosswalk or pedestrian light (crowd-jaywalking; elsewhere modelled from
                CROWD's pedestrians per minute, see data/crowd_pedestrians.json "jaywalk_model")
  gap           CROWD measures no gap acceptance: a walker steps out when the next vehicle needs at least the HCM
  acceptance    critical headway t_c = crossing width / walking speed + 2 s (Highway Capacity Manual, two-way stop
                control, pedestrian critical headway), shrinking with waiting (impatience, to 60 % after 60 s); at a
                marked crossing also when every approaching vehicle can still stop
  where they    walkers start and walk where Overture Maps places (shops, food, education, culture, transit
  are           stations) and OSM bus stops are dense, and near open pedestrian counts where a city publishes them
                keyless (NYC DOT bi-annual counts, City of Sydney walking counts)

Everything but the CARLA side (CrowdSim) is plain Python on the SUMO net (geo.net.xml, whose x, y are CARLA's
x, -y), so a crowd can be planned and measured without a server (tools/crowdpeds_check.py).

traffic.walkers: {count, radius_m, seed, behaviour: auto | off, places: auto, walkers_per_km, max_count,
                  crossings_per_km, speed_mps: auto, jaywalk_share: auto}
"""
import bisect as _bisect
import json
import math
import random
import time
import types
import xml.etree.ElementTree as ET
from functools import lru_cache
from pathlib import Path

from . import parking, walkerspace
from .geo import nearest_waypoint

DATA = Path(__file__).resolve().parent / "data" / "crowd_pedestrians.json"
SOURCES = {
    "crowd": ("CROWD: City Road Observations With Dashcams (crowd-dataset/crowd), with crowd-city crossing speeds "
              "and crowd-jaywalking crossing checks; Alam, Bazilinska & Bazilinskyy (2026), arXiv:2604.01044",
              "CC BY 4.0"),
    "overture_places": ("Overture Maps Foundation places (Meta, Microsoft, Foursquare, ...)", "CDLA Permissive 2.0"),
    "nyc_ped_counts": ("NYC DOT Bi-Annual Pedestrian Counts (NYC Open Data cqsj-cfgu)", "NYC Open Data terms of use"),
    "sydney_walking_counts": ("City of Sydney walking count surveys", "CC BY 4.0"),
}
OVERTURE_PLACES = "s3://overturemaps-us-west-2/release/{rel}/theme=places/type=place/*"
NYC_PED = "https://data.cityofnewyork.us/resource/cqsj-cfgu.json"
SYD = "https://services1.arcgis.com/cNVyNtjGVZybOQWZ/arcgis/rest/services"
NOMINATIM = "https://nominatim.openstreetmap.org/reverse"

FACTOR_MAX = 4.0                     # crossing and density factors are clipped to [1/4, 4] x the world's
HCM_START_S = 2.0                    # HCM pedestrian start-up and clearance time in t_c = L / S_p + t_s
# walkers_per_km (per km of kerb, at the world's CROWD pedestrians per minute): 14. A car passing a crowd of lambda
# walkers per kerb-km at u km/min meets about 2 * lambda * u new walkers a minute, a CROWD dashcam's count; the
# re-filmed twin clips (2026-11-24) saw 1.5 x that (walkers gather at shops and stops). The world's 18.1 persons a
# minute at an urban 25 km/h then needs about 14.5. With 8 the clips saw about half their place's CROWD rate
# (Eindhoven 8.7 vs 15.8 a minute, Salamanca 12.2 vs Spain's 21.6); CROWD records no dashcam speed, so this rests on
# the 25 km/h (tools/crowd_seen.py measures a trial against CROWD).
DEFAULTS = {"behaviour": "auto", "places": "auto", "walkers_per_km": 14.0, "max_count": 80,
            "crossings_per_km": 2.0, "speed_mps": "auto", "jaywalk_share": "auto",
            "off_cycle_paths": True}    # kerbs moved off the cycle paths (cyclepaths.py, clean_kerbs); False: as before
# place weights by Overture's top category (taxonomy.hierarchy[0]); stations and stops are found by name
PLACE_WEIGHT = {"food_and_drink": 3.0, "shopping": 2.0, "arts_and_entertainment": 2.0, "cultural_and_historic": 2.0,
                "education": 2.0, "community_and_government": 1.5, "lodging": 1.5, "sports_and_recreation": 1.0,
                "lifestyle_services": 1.0, "health_care": 1.0, "travel_and_transportation": 1.0,
                "services_and_business": 0.5, "geographic_entities": 0.0, None: 0.5}
STATION_WORDS = ("train_station", "subway_station", "metro_station", "railway_station", "light_rail", "tram_station",
                 "bus_station", "transportation_hub", "ferry_terminal")


def _log(msg):
    print(f"[crowdpeds] {msg}", flush=True)


# --- the CROWD table and the map's place --------------------------------------------------------------------------

@lru_cache(maxsize=1)
def table():
    return json.loads(DATA.read_text(encoding="utf-8"))


ALIASES = {"usa": "USA", "us": "USA", "united states of america": "USA", "america": "USA", "uk": "GBR",
           "great britain": "GBR", "england": "GBR", "scotland": "GBR", "wales": "GBR", "holland": "NLD",
           "the netherlands": "NLD", "korea": "KOR", "republic of korea": "KOR", "czech republic": "CZE",
           "turkey": "TUR", "ivory coast": "CIV", "russian federation": "RUS", "viet nam": "VNM"}


def country_code(name):
    """ISO3 of a country name, ISO2 or ISO3 code (as in the experiment's city.country), else None."""
    if not name:
        return None
    key = str(name).strip().lower()
    if key in ALIASES:
        return ALIASES[key]
    for iso3, c in table()["countries"].items():
        if key in (iso3.lower(), (c.get("iso2") or "").lower(), c["name"].lower()):
            return iso3
    return None


def _km(lat1, lon1, lat2, lon2):
    x = math.radians(lon2 - lon1) * math.cos(math.radians((lat1 + lat2) / 2))
    return 6371.0 * math.hypot(x, math.radians(lat2 - lat1))


def nearest_place(lat, lon):
    """(iso3, km) of the nearest CROWD locality."""
    best = (None, 1e9)
    for iso3, pts in table()["places"].items():
        for plat, plon in pts:
            if abs(plat - lat) < 3 and abs(plon - lon) < 4:
                d = _km(lat, lon, plat, plon)
                if d < best[1]:
                    best = (iso3, d)
    return best


def _reverse_geocode(lat, lon, cache):
    """ISO2 of the country at (lat, lon) from OSM Nominatim (no key; one request, cached), else None."""
    if cache is not None and cache.exists():
        return json.loads(cache.read_text()).get("iso2")
    try:
        import requests
        from .realworld import UA
        r = requests.get(NOMINATIM, params={"lat": f"{lat:.4f}", "lon": f"{lon:.4f}", "format": "jsonv2",
                                            "zoom": 3}, headers=UA, timeout=20)
        r.raise_for_status()
        iso2 = (r.json().get("address") or {}).get("country_code", "").upper() or None
    except Exception as err:  # noqa: BLE001 - offline: the world's values
        _log(f"reverse geocoding failed ({err})")
        return None
    if cache is not None:
        cache.parent.mkdir(parents=True, exist_ok=True)
        cache.write_text(json.dumps({"lat": lat, "lon": lon, "iso2": iso2, "source": "OSM Nominatim (ODbL)"}))
    return iso2


def locate(cfg, bbox, cache=None):
    """The map's country: (iso3 or None, how). The experiment's city.country, else the nearest CROWD locality within
    25 km, else OSM Nominatim (cached in `cache`), else the nearest CROWD locality within 150 km."""
    lat, lon = (bbox[0] + bbox[2]) / 2, (bbox[1] + bbox[3]) / 2
    named = country_code(((cfg or {}).get("city") or {}).get("country"))
    if named:
        return named, "experiment city.country"
    iso3, km = nearest_place(lat, lon)
    if iso3 and km <= 25:
        return iso3, f"nearest CROWD locality ({km:.0f} km)"
    iso2 = _reverse_geocode(lat, lon, cache)
    if iso2 and country_code(iso2):
        return country_code(iso2), "OSM Nominatim"
    if iso3 and km <= 150:
        return iso3, f"nearest CROWD locality ({km:.0f} km)"
    return None, "unknown (world values)"


def _nearest_locality(lat, lon, iso3, max_km=25.0):
    best, bd = None, max_km
    for loc in table()["localities"]:
        if loc["iso3"] == iso3 and abs(loc["lat"] - lat) < 0.5 and abs(loc["lon"] - lon) < 0.7:
            d = _km(lat, lon, loc["lat"], loc["lon"])
            if d < bd:
                best, bd = loc, d
    return best


def behaviour(wcfg, cfg, bbox, night=False, cache=None):
    """The crowd's parameters for the map, each with where it came from (locality, country, continent, world)."""
    w = {**DEFAULTS, **(wcfg or {})}
    t = table()
    lat, lon = (bbox[0] + bbox[2]) / 2, (bbox[1] + bbox[3]) / 2
    iso3, how = locate(cfg, bbox, cache)
    country = t["countries"].get(iso3) or {}
    cont = t["continents"].get(country.get("continent")) or {}
    loc = _nearest_locality(lat, lon, iso3) if iso3 else None
    world = t["world"]
    levels = [("locality " + loc["name"], loc)] if loc else []
    levels += [("country " + country["name"], country)] if country else []
    levels += [("continent " + country["continent"], cont)] if cont else []
    levels += [("world", world)]

    def pick(key, ok):
        for name, d in levels:
            if d.get(key) is not None and ok(d):
                return d[key], name, d
        return None, None, None

    ppm, ppm_src, ppm_d = pick("persons_per_min", lambda d: d.get("hours", 1e9) >= (5 if d is loc else 10))
    spd, spd_src, spd_d = pick("speed_mps", lambda d: d.get("speed_n", 0) >= 30)
    # the crossing share comes from the same crowd-city table, at the same level as the speed
    share = spd_d.get("crossing_share") if "crossing_share" in spd_d else \
        spd_d["crossing_tracks"] / max(1, spd_d["person_tracks"])
    share_src = spd_src
    # jaywalking: measured for the country, else modelled from its pedestrians per minute, else the world median
    jay, jay_src = None, None
    if w["jaywalk_share"] != "auto":
        jay, jay_src = float(w["jaywalk_share"]), "traffic.walkers.jaywalk_share"
    elif country.get("jaywalk_share") is not None and country.get("jaywalk_n", 0) >= 50:
        jay, jay_src = country["jaywalk_share"], f"measured, {country['name']} ({country['jaywalk_n']} crossings)"
    elif t.get("jaywalk_model") and country.get("persons_per_min") and country.get("hours", 0) >= 10:
        m = t["jaywalk_model"]
        z = m["a"] + m["b"] * math.log(country["persons_per_min"])
        jay, jay_src = 1 / (1 + math.exp(-z)), f"modelled from {country['name']}'s pedestrians per minute"
    else:
        jay, jay_src = world.get("jaywalk_share") or 0.02, "world median of the measured countries"
    density = min(FACTOR_MAX, max(1 / FACTOR_MAX, ppm / world["persons_per_min"]))
    local = float(w.get("_local_persons", 1.0) or 1.0)     # the place type around the route (landuse.py)
    night_factor = 1.0
    if night:
        d = next((d for _, d in levels if d.get("persons_per_min_night") and d.get("persons_per_min_day")), world)
        night_factor = d["persons_per_min_night"] / d["persons_per_min_day"]
    ref = world.get("crossing_share_city_median") or world["crossing_share"]
    cross = min(FACTOR_MAX, max(1 / FACTOR_MAX, share / ref)) if share else 1.0
    if w["speed_mps"] != "auto":
        median, sd, spd_src = float(w["speed_mps"]), 0.15, "traffic.walkers.speed_mps"
    else:
        median, sd = spd, max(0.05, (spd_d["speed_q75"] - spd_d["speed_q25"]) / 1.349)
    return {
        "country": iso3, "country_name": country.get("name"), "located_by": how,
        "persons_per_min": ppm, "persons_per_min_from": ppm_src,
        "density_factor": round(density, 3), "night_factor": round(night_factor, 3),
        "speed_median": round(median, 3), "speed_sd": round(sd, 3), "speed_from": spd_src,
        "crossing_share": round(share, 4) if share else None, "crossing_share_from": share_src,
        "crossing_factor": round(cross, 3), "crossings_per_km": round(float(w["crossings_per_km"]) * cross, 3),
        "jaywalk_share": round(jay, 4), "jaywalk_from": jay_src,
        "walkers_per_km": float(w["walkers_per_km"]) * density * night_factor * local,
        "local_factor": local, "max_count": int(round(int(w["max_count"]) * max(1.0, min(2.0, local)))),
        "crowd_version": t["source"]["crowd_version"],
    }


# --- kerbs from the SUMO net ----------------------------------------------------------------------------------------

class Segment:
    """One road between junctions, as its two kerbs: sides[0] and sides[1] are lists of (x, y) every `step` metres,
    aligned so that sides[0][i] faces sides[1][i]. `crossings` holds the sample indices of marked crossings,
    `junction` whether each end (start, end) meets a junction."""

    def __init__(self, sid, a, b, step=2.5, crossings=(), junction=(True, True), name="", walkable=(True, True)):
        self.id, self.sides, self.step, self.name = sid, [list(a), list(b)], step, name
        self.crossings = sorted(set(crossings))
        self.junction = tuple(junction)
        # walkable[side]: False for a "kerb" that lies on the carriageway (clean_kerbs): the inner side of one
        # carriageway of a dual carriageway is the other carriageway's lanes, not a pavement
        self.walkable = list(walkable)

    @property
    def n(self):
        return len(self.sides[0])

    @property
    def length(self):
        return (self.n - 1) * self.step

    def width(self, i):
        (ax, ay), (bx, by) = self.sides[0][i], self.sides[1][i]
        return math.hypot(bx - ax, by - ay)

    def mid(self, i):
        (ax, ay), (bx, by) = self.sides[0][i], self.sides[1][i]
        return (ax + bx) / 2, (ay + by) / 2


def _resample(pts, step):
    out, carry = [pts[0]], 0.0
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        seg = math.hypot(x1 - x0, y1 - y0)
        d = step - carry
        while d <= seg:
            out.append((x0 + (x1 - x0) * d / seg, y0 + (y1 - y0) * d / seg))
            d += step
        carry = seg - (d - step)
    return out


def _offset(pts, dist):
    """The polyline moved `dist` metres to its right (negative: left)."""
    out = []
    for i, (x, y) in enumerate(pts):
        (x0, y0), (x1, y1) = pts[max(0, i - 1)], pts[min(len(pts) - 1, i + 1)]
        dx, dy = x1 - x0, y1 - y0
        n = math.hypot(dx, dy) or 1.0
        out.append((x + dy / n * dist, y - dx / n * dist))
    return out


def _project(p, pts):
    """The point of polyline pts closest to p."""
    best, bd = pts[0], 1e18
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        dx, dy = x1 - x0, y1 - y0
        L = dx * dx + dy * dy
        u = 0.0 if L == 0 else max(0.0, min(1.0, ((p[0] - x0) * dx + (p[1] - y0) * dy) / L))
        q = (x0 + u * dx, y0 + u * dy)
        d = (q[0] - p[0]) ** 2 + (q[1] - p[1]) ** 2
        if d < bd:
            best, bd = q, d
    return best


def _mean(pts):
    return sum(p[0] for p in pts) / len(pts), sum(p[1] for p in pts) / len(pts)


def _road_edge(e):
    t = e.getType() or ""
    if "cycleway" in t or "footway" in t or "pedestrian" in t or "path" in t:
        return False
    return any(l.allows("passenger") or l.allows("bus") for l in e.getLanes())


def _outer_kerb(lane, away_from, kerb_m):
    """The kerb beside `lane`, on the side away from the point `away_from` (the rest of the road)."""
    shape = lane.getShape()
    if not lane.allows("passenger") and not lane.allows("bus") and lane.allows("pedestrian"):
        return list(shape)                         # a sidewalk lane: walk on it
    d = lane.getWidth() / 2 + kerb_m
    right = _offset(shape, d)
    mx, my = _mean(shape)
    rx, ry = _mean(right)
    ax, ay = away_from
    return right if (rx - mx) * (mx - ax) + (ry - my) * (my - ay) >= 0 else _offset(shape, -d)


def kerb_segments(net, step=2.5, kerb_m=1.5, min_len=25.0, check_lanes=True, walls=None, water=None, stats=None,
                  cycle=None):
    """Segments (see Segment) of the SUMO net's roads (not cycleways): a two-way road's kerbs are its two edges'
    outer lanes moved out by half a lane and kerb_m; a one-way road's are its outermost lanes'. Then clean_kerbs:
    no kerb on another road's lanes (check_lanes), in a building (walls, see walls_of), in the water (water, see
    water_of) or on a cycle path (cycle, see cycle_of)."""
    edges = {e.getID(): e for e in net.getEdges() if _road_edge(e)}
    done, out = set(), []
    for eid, e in sorted(edges.items()):
        if eid in done or e.getLength() < min_len:
            continue
        opp = edges.get(eid[1:] if eid.startswith("-") else "-" + eid)
        done.add(eid)
        lanes = e.getLanes()
        if opp is not None:
            done.add(opp.getID())
            a = _outer_kerb(lanes[0], _mean(opp.getLanes()[0].getShape()), kerb_m)
            b = _outer_kerb(opp.getLanes()[0], _mean(lanes[0].getShape()), kerb_m)[::-1]
        elif len(lanes) > 1:
            a = _outer_kerb(lanes[0], _mean(lanes[-1].getShape()), kerb_m)
            b = _outer_kerb(lanes[-1], _mean(lanes[0].getShape()), kerb_m)
        else:
            shape = lanes[0].getShape()
            d = lanes[0].getWidth() / 2 + kerb_m
            a, b = _offset(shape, d), _offset(shape, -d)
        a = _resample(a, step)
        if len(a) < 4:
            continue
        b = [_project(p, b) for p in a]
        jn = (len(e.getFromNode().getIncoming()) + len(e.getFromNode().getOutgoing()) > 2 + (opp is not None) * 2,
              len(e.getToNode().getIncoming()) + len(e.getToNode().getOutgoing()) > 2 + (opp is not None) * 2)
        out.append(Segment(eid.lstrip("-"), a, b, step, junction=jn, name=e.getName() or ""))
    if check_lanes or walls is not None or water is not None or cycle:
        lanes = LaneIndex(net) if check_lanes else None
        out = clean_kerbs(out, lanes, walls, water=water, stats=stats, cycle=cycle)
        link_corners(out, lanes, walls, water)
    return out


class LaneIndex:
    """The net's road lanes (cars or buses, internal junction lanes too where the net has them) and its junction
    areas (node shapes: turning cars cut across them, 2026-11-29 a Mini turning at Shibuya killed walkers waiting at
    the corner) on a grid, for point queries in the net's x, y: is a point on a carriageway?"""

    def __init__(self, net, cell=10.0, areas=True):
        self.cell, self.grid, self.lanes = cell, {}, []
        self.jgrid, self.junctions = {}, []
        try:
            nodes = net.getNodes() if areas else []      # areas False: lanes only
        except AttributeError:
            nodes = []
        for nd in nodes:
            try:
                shape = [tuple(p[:2]) for p in (nd.getShape() or [])]
                if len(shape) < 3 or not any(_road_edge(e) for e in list(nd.getIncoming()) + list(nd.getOutgoing())):
                    continue
            except (AttributeError, TypeError):
                continue
            k = len(self.junctions)
            self.junctions.append(shape)
            xs, ys = [p[0] for p in shape], [p[1] for p in shape]
            for gx in range(int(min(xs) // cell) - 1, int(max(xs) // cell) + 2):
                for gy in range(int(min(ys) // cell) - 1, int(max(ys) // cell) + 2):
                    self.jgrid.setdefault((gx, gy), set()).add(k)
        try:
            edges = net.getEdges(withInternal=True)
        except TypeError:
            edges = net.getEdges()
        for e in edges:
            if not _road_edge(e):
                continue
            for lane in e.getLanes():
                if not (lane.allows("passenger") or lane.allows("bus")):
                    continue
                shape = lane.getShape()
                k = len(self.lanes)
                self.lanes.append((shape, lane.getWidth() / 2.0))
                for (ax, ay), (bx, by) in zip(shape, shape[1:]):
                    for gx in range(int(min(ax, bx) // cell) - 1, int(max(ax, bx) // cell) + 2):
                        for gy in range(int(min(ay, by) // cell) - 1, int(max(ay, by) // cell) + 2):
                            self.grid.setdefault((gx, gy), set()).add(k)

    def push_off(self, x, y, margin=0.6, tries=4):
        """(x, y) moved square off the lanes it lies on (within half width + margin of a lane's middle line) to that
        distance; unchanged when on none. Junction areas are not lanes here."""
        for _ in range(tries):
            best = None
            for k in self.grid.get((int(x // self.cell), int(y // self.cell)), ()):
                shape, hw = self.lanes[k]
                for (ax, ay), (bx, by) in zip(shape, shape[1:]):
                    dx, dy = bx - ax, by - ay
                    L = dx * dx + dy * dy
                    u = 0.0 if L == 0 else max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / L))
                    fx, fy = ax + u * dx, ay + u * dy
                    d = math.hypot(x - fx, y - fy)
                    over = hw + margin - d
                    if over > 0.0 and (best is None or over > best[0]):
                        if d > 1e-6:
                            nx, ny = (x - fx) / d, (y - fy) / d
                        else:
                            n = math.sqrt(L) or 1.0
                            nx, ny = -dy / n, dx / n
                        best = (over, nx, ny)
            if best is None:
                break
            over, nx, ny = best
            x, y = x + nx * (over + 1e-3), y + ny * (over + 1e-3)
        return x, y

    def on_lane(self, x, y, margin=0.25, junctions=True):
        """Whether (x, y) is on a road lane or (junctions) in a junction area, or within margin of their edges."""
        from .inbuildings import dist_to_ring, point_in_ring
        for k in (self.jgrid.get((int(x // self.cell), int(y // self.cell)), ()) if junctions else ()):
            ring = self.junctions[k]
            if point_in_ring(x, y, ring) or dist_to_ring(x, y, ring) < margin:
                return True
        for k in self.grid.get((int(x // self.cell), int(y // self.cell)), ()):
            shape, hw = self.lanes[k]
            lim = (hw + margin) ** 2
            for (ax, ay), (bx, by) in zip(shape, shape[1:]):
                dx, dy = bx - ax, by - ay
                L = dx * dx + dy * dy
                u = 0.0 if L == 0 else max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / L))
                if (x - ax - u * dx) ** 2 + (y - ay - u * dy) ** 2 < lim:
                    return True
        return False


KERB_BAD_SHARE = 0.3     # a side with this share of its samples on a lane is no kerb (walkable False)
KERB_TRIM_MAX = 8        # samples trimmed at most from each end of a segment whose kerb ends lie on a lane
KERB_FACADE_M = 0.6             # a kerb sample stands this far off a building where there is room (kerbs_off_facades)
WALL_PULL_M = (0.3, 0.6, 0.9)    # a kerb sample in or at a building moves this far towards the road (first clear)
WALL_PULL_KEEP_M = 1.0           # ... but stays this far off every lane (a car passing closer kills a walker on 1.0)
WATER_PULL_M = (0.5, 1.0, 1.5)   # a kerb sample in the water (its road beside it on land) moves this far to the road


def clean_kerbs(segments, lanes=None, walls=None, bad_share=KERB_BAD_SHARE, trim_max=KERB_TRIM_MAX, water=None,
                stats=None, cycle=None):
    """Kerbs where walkers can be (2026-11-29: 15.6 % of the Shibuya twin's kerb samples lay on a lane, and walkers
    walked and waited on the carriageway, where SUMO's cars ran into them): kerb_segments puts a kerb 1.5 m beyond
    an outer lane, which for one carriageway of a dual carriageway (or a road beside another) is the other road.

      walls     (x, y) -> bool, net x, y: a sample in (or against) a building moves towards the road (the narrow
                pavements of a twin: the kerb line ran into the facades) by the first of WALL_PULL_M that is clear
      lanes     a LaneIndex: a side with bad_share of its samples on a lane is not walkable; samples on a lane at a
                segment's ends (inside a junction) are trimmed off, at most trim_max a side; a segment without a
                walkable side, or shorter than 4 samples after trimming, is dropped
      water     (x, y) -> bool, net x, y: in a water body's outline (water_of; 2026-12-07, the twins re-baked with
                water: a kerb line drawn 1.5 m past the lanes of a quay road ran over the canal, where a walker
                falls to the bed). A sample whose road middle is in the water too is on a bridge and stays; any
                other moves towards the road by the first of WATER_PULL_M that is dry and WALL_PULL_KEEP_M off the
                lanes, else it is wet: wet samples count as on a lane above (a side bad_share wet is no kerb, wet
                ends are trimmed) and a walkable side is cut at the wet samples left in its middle (the segment
                splits in two)
      cycle     a cyclepaths.Surfaces (cycle_of; 2026-12-12, cycle77: the kerb 1.5 m beyond the outer car lane was
                the cycle track beside it, and walkers walked along the Parklaan's red fietspad): a sample on a
                cycle path moves away from its road off it (to the register's footway when one is in reach,
                cyclepaths.Surfaces.push), clear of buildings, water and lanes; one that cannot counts as on a lane
                A sample that no pull brings out of a building's footprint is no pavement either, and counts as wet
                (delft_centre_twin 2026-12-23: 990 of 9361 kerb samples lay in houses whose fronts stand at the
                road's edge, and a walker roamed in one for 30 s); a sample whose road runs through the building
                too (a passage) stays
      stats     a dict that gets the counts {"wet", "moved", "bridge", "wet_left"} of the water samples,
                {"cycle", "cycle_moved", "cycle_left"} of the cycle-path samples and {"walled"} of those in buildings
    """
    out = []
    for s in segments:
        sides = [list(p) for p in s.sides]
        if walls is not None:
            for k in (0, 1):
                other = sides[1 - k]
                for i, (x, y) in enumerate(sides[k]):
                    if not walls(x, y):
                        continue
                    ox, oy = other[i]
                    d = math.hypot(ox - x, oy - y) or 1.0
                    for m in WALL_PULL_M:
                        nx, ny = x + (ox - x) / d * m, y + (oy - y) / d * m
                        if not walls(nx, ny) and (lanes is None or not lanes.on_lane(nx, ny, WALL_PULL_KEEP_M)):
                            sides[k][i] = (nx, ny)
                            break
        wet = [[False] * len(sides[0]), [False] * len(sides[1])]
        if water is not None:
            wet = _dry_kerbs(sides, water, lanes, stats)
        inside = getattr(walls, "inside", None)
        if inside is not None:
            # a sample still in a building has no pavement (the facade stands at the road's edge): no walk there,
            # unless its road runs through the building too (a passage, an arcade)
            for i, (a, b) in enumerate(zip(*sides)):
                within = [inside(*a), inside(*b)]
                if any(within) and not inside((a[0] + b[0]) / 2, (a[1] + b[1]) / 2):
                    for k in (0, 1):
                        wet[k][i] = wet[k][i] or within[k]
                        if stats is not None and within[k]:
                            stats["walled"] = stats.get("walled", 0) + 1
        if cycle:
            cyc = _off_cycle_paths(sides, cycle, lanes, walls, water, stats)
            wet = [[a or b for a, b in zip(wet[k], cyc[k])] for k in (0, 1)]
        walk = list(s.walkable)
        on = [[False] * len(sides[0]), [False] * len(sides[1])]
        if lanes is not None:
            on = [[lanes.on_lane(x, y) for x, y in side] for side in sides]
        on = [[a or b for a, b in zip(on[k], wet[k])] for k in (0, 1)]
        for k in (0, 1):
            if on[k] and sum(on[k]) >= bad_share * len(on[k]):
                walk[k] = False
        if not any(walk):
            continue
        n = len(sides[0])
        lo, hi = 0, n - 1
        while lo < min(trim_max, n - 1) and any(walk[k] and on[k][lo] for k in (0, 1)):
            lo += 1
        while hi > max(n - 1 - trim_max, lo) and any(walk[k] and on[k][hi] for k in (0, 1)):
            hi -= 1
        # wet samples left inside a walkable side cut the segment there (walkers would walk over the water)
        runs, start = [], lo
        for i in range(lo, hi + 1):
            if any(walk[k] and wet[k][i] for k in (0, 1)):
                if i - 1 >= start:
                    runs.append((start, i - 1))
                start = i + 1
                if stats is not None:
                    stats["wet_left"] = stats.get("wet_left", 0) + 1
        if hi >= start:
            runs.append((start, hi))
        for a, b in runs:
            if b - a < 3:
                continue
            out.append(Segment(s.id, sides[0][a:b + 1], sides[1][a:b + 1], s.step,
                               [i - a for i in s.crossings if a <= i <= b],
                               (s.junction[0] and a == lo, s.junction[1] and b == hi), s.name, walk))
    return out


def cycle_of(mdir, geo_net=None, log=None):
    """The map's cycle surfaces (cyclepaths.of_mapdir: map.net.xml's bike-only lanes, the BGT's fietspaden) for
    clean_kerbs, or None."""
    from . import cyclepaths
    try:
        return cyclepaths.of_mapdir(mdir, geo_net, log)
    except Exception as err:  # noqa: BLE001 - kerbs as before
        if log:
            log(f"cycle paths not read ({type(err).__name__}: {err}); kerbs may lie on them")
        return None


def _off_cycle_paths(sides, cycle, lanes=None, walls=None, water=None, stats=None):
    """clean_kerbs' cycle-path pass: moves the kerb samples (sides, changed in place) that lie on a cycle path away
    from their road off it; [[left, ...], [left, ...]] of the samples no point within reach would take."""
    from .cyclepaths import unit_away
    left = [[False] * len(sides[0]), [False] * len(sides[1])]

    def ok(px, py):
        return ((walls is None or not walls(px, py)) and (water is None or not water(px, py))
                and (lanes is None or not lanes.on_lane(px, py, WALL_PULL_KEEP_M)))
    for k in (0, 1):
        other = sides[1 - k]
        for i, (x, y) in enumerate(sides[k]):
            if not cycle.on_cycle(x, y):
                continue
            if stats is not None:
                stats["cycle"] = stats.get("cycle", 0) + 1
            got = cycle.push(x, y, *unit_away(x, y, *other[i]), ok=ok)
            if got is None:
                left[k][i] = True
                if stats is not None:
                    stats["cycle_left"] = stats.get("cycle_left", 0) + 1
            else:
                sides[k][i] = got
                if stats is not None:
                    stats["cycle_moved"] = stats.get("cycle_moved", 0) + 1
    return left


def _dry_kerbs(sides, water, lanes=None, stats=None):
    """clean_kerbs' water pass: moves the kerb samples (sides, changed in place) out of the water where their road
    runs beside it; [[wet, ...], [wet, ...]] of the samples left in it (a bridge's are not wet)."""
    wet = [[False] * len(sides[0]), [False] * len(sides[1])]
    for k in (0, 1):
        other = sides[1 - k]
        for i, (x, y) in enumerate(sides[k]):
            if not water(x, y):
                continue
            ox, oy = other[i]
            if stats is not None:
                stats["wet"] = stats.get("wet", 0) + 1
            if water((x + ox) / 2, (y + oy) / 2):       # the road's middle is over the water too: a bridge
                if stats is not None:
                    stats["bridge"] = stats.get("bridge", 0) + 1
                continue
            d = math.hypot(ox - x, oy - y) or 1.0
            for m in WATER_PULL_M:
                nx, ny = x + (ox - x) / d * m, y + (oy - y) / d * m
                if not water(nx, ny) and (lanes is None or not lanes.on_lane(nx, ny, WALL_PULL_KEEP_M)):
                    sides[k][i] = (nx, ny)
                    if stats is not None:
                        stats["moved"] = stats.get("moved", 0) + 1
                    break
            else:
                wet[k][i] = True
    return wet


def water_of(mdir, to_carla=None):
    """(x, y) -> bool for net x, y: in a water body of the map (waterguard.of_mapdir: scenery.json "water", else
    map.xodr's twinWater; CARLA x, y = net x, -y unless to_carla says otherwise), or None without water."""
    from . import waterguard
    return waterguard.kerb_test(waterguard.of_mapdir(mdir), to_carla) if mdir else None


def walls_of(mdir, to_carla=None, margin=0.4):
    """(x, y) -> bool for net x, y: in or within margin of a building footprint of the map (inbuildings.footprints_path:
    a twin's cut footprints, else buildings.json, in CARLA x, y = net x, -y unless to_carla says otherwise), or None
    without footprints."""
    from . import inbuildings
    fp = inbuildings.footprints_path(mdir) if mdir else None
    items = inbuildings.load_footprints(fp) if fp else []
    if not items:
        return None
    grid = inbuildings.Footprints(items)
    to_carla = to_carla or (lambda x, y: (x, -y))

    def near(x, y, margin=margin):
        cx, cy = to_carla(x, y)
        g = inbuildings.GRID_M
        for gx in (int((cx - margin) // g), int((cx + margin) // g)):
            for gy in (int((cy - margin) // g), int((cy + margin) // g)):
                for i in grid.grid.get((gx, gy), ()):
                    b = grid.items[i]
                    if b[0] - margin <= cx <= b[2] + margin and b[1] - margin <= cy <= b[3] + margin and (
                            inbuildings.point_in_ring(cx, cy, b[4]) or inbuildings.dist_to_ring(cx, cy, b[4]) < margin):
                        return True
        return False
    near.inside = lambda x, y: near(x, y, 0.0)      # in a footprint itself (clean_kerbs)
    return near


# lane types of map.xodr the kerb crowd keeps off unless it crosses (VEHICLE_LANES) and never walks across without a
# crossing (DRIVE_LANES). "restricted" only at RESTRICTED_BUS_MPS or faster: netconvert writes it for lanes no car may
# use that are neither footway nor cycleway only: shared foot and cycle paths (Eindhoven centre: 408 of its 651, 2 m
# wide at 10-20 km/h, and slow 3.2 m ones) and bus-only lanes (219, at 30-50 km/h; eindhoven_cyclist: a walker stood
# on one in front of a bus)
DRIVE_LANES = frozenset({"driving", "bidirectional", "bus", "taxi", "hov", "entry", "exit", "onRamp", "offRamp",
                         "connectingRamp", "slipLane", "tram", "rail", "roadWorks"})
VEHICLE_LANES = DRIVE_LANES | {"parking", "biking", "shoulder", "stop"}
RESTRICTED_BUS_MPS = 8.0
KERB_ON_M = 0.3       # a kerb point within this of a vehicle lane is on it (kerbs_off_lanes) ...
KERB_ISLAND_M = 3.0   # ... and one with a vehicle lane within this beyond it, away from its nearest one, on an island
KERB_OFF_M = 0.6      # a moved kerb point lies this far off every vehicle lane
KERB_REACH_M = 8.0    # ... within this of where it was, across no driving lane


def kerbs_off_lanes(segments, lanes, drive=None, walls=None, log=_log, water=None):
    """Moves the crowd's kerb points (segments, net x, y) that lie on one of CARLA's vehicle lanes (lanes: a
    walkerspace.RoadWall of map.xodr's VEHICLE_LANES, CARLA x, y = net x, -y), or on a strip between two of them (a
    pavement island between a cycle track and the road), to the nearest point KERB_OFF_M off every vehicle lane and
    off such strips, within KERB_REACH_M and across no driving lane (drive: a RoadWall of DRIVE_LANES), outside the
    buildings (walls: (x, y) -> bool, net x, y) and the water (water, the same). audit77 2026-12-13: kerb-crowd walkers walked along bike lanes for
    41 s in twin_drones and a parking lane in tue_campus_ehmi; at Eindhoven's (1119.5, -1156) the kerb lay on the
    pavement strip CARLA lays between the cycle track and the road, and six walkers were held there (the wall on
    both sides). Returns the set of net (x, y) of the points that could not be moved (in a junction's middle): route_of
    leaves them out of walks; a side with KERB_BAD_SHARE of its points left so is no kerb (walkable False: a dual
    carriageway's median, 3-5 m wide between its two roads on the TU/e twin)."""
    import numpy as np
    keys = [(si, side, i) for si, sg in enumerate(segments) for side in (0, 1) if sg.walkable[side]
            for i in range(len(sg.sides[side]))]      # not the kerbs clean_kerbs found on a carriageway
    if not keys or lanes is None:
        return set()
    P = np.array([segments[si].sides[side][i] for si, side, i in keys], float) * np.array([1.0, -1.0])

    def bad(Q):
        d = lanes.distance(Q)
        on = d[:, 0] < KERB_ON_M
        isl = np.zeros(len(Q), bool)
        for step in np.arange(0.5, KERB_ISLAND_M + 1e-6, 0.5):
            idx = np.nonzero(~on & ~isl)[0]
            if not len(idx):
                break
            far = Q[idx] + d[idx, 1:3] * step
            isl[idx] |= lanes.distance(far)[:, 0] < 1e-9
        return on | isl, d

    b, _d = bad(P)
    ang = np.radians(np.arange(0.0, 360.0, 22.5))
    rad = np.arange(0.5, KERB_REACH_M + 1e-6, 0.5)
    ring = np.array([(r * math.cos(a), r * math.sin(a)) for r in rad for a in ang])
    moved, stuck = 0, set()
    for j in np.nonzero(b)[0]:
        p = P[j]
        Q = p + ring
        dq = lanes.distance(Q)[:, 0]
        ok = dq >= KERB_OFF_M
        if ok.any():
            ok[ok] = ~bad(Q[ok])[0]
        for m in np.nonzero(ok)[0]:
            if walls is not None and walls(Q[m, 0], -Q[m, 1]) or water is not None and water(Q[m, 0], -Q[m, 1]):
                ok[m] = False
            elif drive is not None and drive.crossed(p, Q[m]) > 0.0:
                ok[m] = False
            else:
                break          # the ring goes out by radius: the first good point is the nearest
        good = np.nonzero(ok)[0]
        si, side, i = keys[j]
        if len(good):
            q = Q[good[0]]
            segments[si].sides[side][i] = (float(q[0]), float(-q[1]))
            moved += 1
        else:
            stuck.add(keys[j])
    per = {}
    for si, side, _i in stuck:
        per[(si, side)] = per.get((si, side), 0) + 1
    gone = [k for k, n in per.items() if n >= KERB_BAD_SHARE * len(segments[k[0]].sides[k[1]])]
    for si, side in gone:
        segments[si].walkable[side] = False
    if moved or stuck:
        log(f"crowd: {moved} kerb points moved off vehicle lanes and lane islands, {len(stuck)} left out of the "
            f"walks (no pavement within {KERB_REACH_M:.0f} m), {len(gone)} kerb sides no kerb")
    return {tuple(segments[si].sides[side][i]) for si, side, i in stuck}


def kerbs_off_facades(segments, road, buildings, skip=(), log=_log):
    """Moves the crowd's kerb points (segments, net x, y) that stand outside a building but closer to it than
    KERB_FACADE_M straight away from it, to KERB_FACADE_M or the middle between the facade and CARLA's vehicle lanes,
    whichever is nearer (road, buildings: walkerspace.RoadWalls, CARLA x, y): the twins' facades stand about 0.3 m
    out of their footprints, so a walk along points 0.18 m off one brushed the houses until a corner held the walker
    (delft_canal 2026-12-23: 1.6 m of pavement). Never through another building. skip: net points left alone
    (kerbs_off_lanes' stuck ones). The number moved."""
    import numpy as np
    keys = [(si, side, i) for si, sg in enumerate(segments) for side in (0, 1) if sg.walkable[side]
            for i in range(len(sg.sides[side])) if tuple(sg.sides[side][i]) not in skip]
    if not keys or buildings is None:
        return 0
    P = np.array([segments[si].sides[side][i] for si, side, i in keys], float) * np.array([1.0, -1.0])
    d = buildings.distance(P)
    room = road.distance(P)[:, 0] + d[:, 0] if road is not None else np.full(len(P), np.inf)
    want = np.minimum(KERB_FACADE_M, room / 2)
    near = np.nonzero((d[:, 0] > 1e-9) & (want - d[:, 0] > 0.03))[0]
    if not len(near):
        return 0
    Q = P[near] + d[near, 1:3] * (want[near] - d[near, 0])[:, None]
    better = buildings.distance(Q)[:, 0] > d[near, 0] + 0.02
    for j, q, ok in zip(near, Q, better):
        if ok:
            si, side, i = keys[j]
            segments[si].sides[side][i] = (float(q[0]), float(-q[1]))
    n = int(better.sum())
    if n:
        log(f"crowd: {n} kerb points moved off facades, to the middle of a narrow pavement at most")
    return n


_LANE_WALLS = {}
_BUILDING_WALLS = {}
_PROPS = {}
POLE_KINDS = {"lamp": 0.15, "sign": 0.12, "tree": 0.25}    # a pole's or a trunk's radius at the item's pivot (m)
BOX_KINDS = ("furniture", "bush")      # ... the mesh's box (data/meshes_*.json) as discs (scenery_props)
PROP_MIN_R = 0.12


def bus_lanes(roads, xodr):
    """Relabels map.xodr's "restricted" lanes at RESTRICTED_BUS_MPS or faster (its bus-only lanes) "bus" in roads
    (odroutline.parse's, changed in place). The number relabelled."""
    import xml.etree.ElementTree as ET
    fast = set()
    for road in ET.parse(str(xodr)).getroot().iter("road"):
        lanes = road.find("lanes")
        secs = sorted(lanes.findall("laneSection") if lanes is not None else [], key=lambda x: float(x.get("s", 0)))
        for i, sec in enumerate(secs):
            for side, sign in (("left", 1), ("right", -1)):
                for ln in sec.findall(f"{side}/lane"):
                    sp = ln.find("speed")
                    if ln.get("type") == "restricted" and sp is not None and \
                            float(sp.get("max", 0)) >= RESTRICTED_BUS_MPS:
                        fast.add((road.get("id"), i, sign, abs(int(ln.get("id")))))
    n = 0
    for r in roads:
        for i, (_s0, _s1, sides) in enumerate(r.sections):
            for sign, lanes_ in sides.items():
                for k, (lid, typ, w) in enumerate(lanes_):
                    if typ == "restricted" and (r.id, i, sign, lid) in fast:
                        lanes_[k] = (lid, "bus", w)
                        n += 1
    return n


def lane_walls(mdir):
    """(VEHICLE_LANES, DRIVE_LANES) walkerspace.RoadWalls of the map's map.xodr (as scramble.carriageway, by lane
    type, and bus_lanes; None, None without one), read once per map."""
    key = str(mdir)
    if key not in _LANE_WALLS:
        xodr = Path(mdir) / "map.xodr"
        walls = (None, None)
        if xodr.exists():
            import shapely
            from shapely.geometry import Polygon
            from . import odroutline
            roads, _ = odroutline.parse(str(xodr))
            bus_lanes(roads, xodr)
            out = []
            for types in (VEHICLE_LANES, DRIVE_LANES):
                polys = [p for r in roads for p in odroutline.lane_outlines(r, types, 1.0)]
                shapes = [shapely.make_valid(Polygon([q[:2] for q in p])) for p in polys if len(p) >= 3]
                out.append(walkerspace.RoadWall(shapes, flip=True) if shapes else None)
            walls = tuple(out)
        _LANE_WALLS[key] = walls
    return _LANE_WALLS[key]


def scenery_props(mdir, world=None, log=None):
    """[(x, y, r)] (CARLA x, y) discs of the street furniture, lamp posts, signs and tree trunks the map's scenery.json
    puts down (its mesh's box from data/meshes_1.0.json or meshes_0.9.16.json as discs along its long side, radius
    its half width; a pole or trunk at its pivot), read once per map; [] without a scenery. The crowd walks round
    them (CrowdSim._others, _near_spot): it knew only what had held two walkers already (_held_spot), and the
    kerb line ran through a vending machine on Salamanca's plaza (2026-12-19: a walker pushed into it 9.4 s in
    view in the released twin_salamanca, two more held there in a re-run). An item's kind is its 7th entry, not its
    last: a tilted one ends in its [pitch, roll] (2026-12-23: read as the kind, that list raised on every generated
    map with one, and the crowds there knew no post, shelter or parked bike: walkers pressed into eindhoven_centre's
    bus shelter 11 s)."""
    key = str(mdir)
    if key not in _PROPS:
        out = []
        try:
            sc = json.loads((Path(mdir) / "scenery.json").read_text())
            items, paths = sc.get("items") or [], sc.get("meshes") or []
        except (OSError, ValueError, AttributeError, TypeError):
            items, paths = [], []
        if items:
            dims = mesh_dims()
            from . import scenery               # the trees that will stand there (CARLA 1.0's stand-ins)
            try:
                paths, items = scenery.trial_trees(paths, items, world, log, mdir)
            except Exception:  # noqa: BLE001 - an odd item: the trees as listed
                pass
            for o in items:
                try:
                    kind, x, y, yaw, sc_ = o[6], float(o[1]), float(o[2]), float(o[4]), float(o[5] or 1.0)
                except (IndexError, TypeError, ValueError):
                    continue
                body = None
                if kind == "tree":          # what its collision covers there, where measured (never under a trunk's)
                    try:
                        body = scenery.tree_body(paths[int(o[0])], sc_)
                    except (IndexError, TypeError, ValueError):
                        body = None
                if body is not None:
                    c, s_ = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
                    out.append((x + body[0] * c - body[1] * s_, y + body[0] * s_ + body[1] * c,
                                max(body[2], POLE_KINDS["tree"] * max(sc_, 0.5))))
                    continue
                if kind in POLE_KINDS:      # at the item's scale (twin_drones 2026-12-20: a walker stood 0.65 m from
                    out.append((x, y, POLE_KINDS[kind] * max(sc_, 0.5)))    # a 1.26x tree, 0.25 m read as its trunk)
                    continue
                if kind not in BOX_KINDS:
                    continue
                try:
                    m = dims.get(paths[int(o[0])])
                except (IndexError, TypeError, ValueError):
                    m = None
                if not m:
                    continue
                ex, ey = abs(m["ext"][0]) * sc_, abs(m["ext"][1]) * sc_
                ox, oy = m["off"][0] * sc_, m["off"][1] * sc_
                c, s_ = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
                cx, cy = x + ox * c - oy * s_, y + ox * s_ + oy * c
                ux, uy = (c, s_) if ex >= ey else (-s_, c)          # along its long side
                a, r = max(ex, ey), max(PROP_MIN_R, min(ex, ey))
                n = max(1, int(math.ceil((a - r) / r)) + 1) if a > r else 1
                for j in range(n):
                    f = 0.0 if n == 1 else -(a - r) + 2.0 * (a - r) * j / (n - 1)
                    out.append((cx + f * ux, cy + f * uy, r))
        _PROPS[key] = out
    return _PROPS[key]


def building_walls(mdir):
    """walkerspace.RoadWall (CARLA x, y) of a twin's building footprints (twin_buildings.json, its passages cut out:
    inbuildings.footprints_path), or None; read once per map. The crowd's walks keep off them (CrowdSim._steer, _cuts,
    _walled_off). Only a twin's own: its meshes are built from them (their facades stand ~0.3 m out), while OSM
    outlines (buildings.json) reach over the pavement on most maps, and walls of them left 12 of 120 walkers stuck on
    eindhoven_centre (README, walkers' bodies). A generated map's walls are the building meshes its scenery.json puts
    down (mesh_boxes): what a walker meets there, whatever OSM's outline says (290 of eindhoven_centre's 28,056 kerb
    points lie in one, none of new_york_midtown's 29,232)."""
    key = str(mdir)
    if key not in _BUILDING_WALLS:
        wall = None
        from . import inbuildings
        fp = inbuildings.footprints_path(mdir) if mdir else None
        if fp is not None and fp.name == "twin_buildings.json":
            from . import clipcheck
            blds = clipcheck.load_buildings(fp)
            if blds:
                import shapely
                from shapely.geometry import Polygon
                shapes = [shapely.make_valid(Polygon(b[4])) for b in blds]
                wall = walkerspace.RoadWall([g for g in shapes if not g.is_empty], flip=False)
        elif mdir:
            boxes = mesh_boxes(mdir)
            if boxes:
                wall = walkerspace.RoadWall(boxes, flip=False)
        _BUILDING_WALLS[key] = wall
    return _BUILDING_WALLS[key]


def mesh_dims():
    """{mesh path: {"ext", "off", ...}} of data/meshes_0.9.16.json and meshes_1.0.json (1.0's measures win)."""
    dims = {}
    for name in ("meshes_0.9.16.json", "meshes_1.0.json"):
        try:
            dims.update(json.loads((DATA.parent / name).read_text()).get("meshes") or {})
        except (OSError, ValueError, AttributeError):
            pass
    return dims


def mesh_boxes(mdir, kinds=("building",)):
    """The boxes (shapely polygons, CARLA x, y) of the meshes of these kinds that the map's scenery.json puts down;
    [] without a scenery or their sizes."""
    try:
        sc = json.loads((Path(mdir) / "scenery.json").read_text())
        items, paths = sc.get("items") or [], sc.get("meshes") or []
    except (OSError, ValueError, AttributeError, TypeError):
        return []
    from shapely.geometry import Polygon
    dims, out = None, []
    for o in items:
        try:
            if o[6] not in kinds:
                continue
            dims = mesh_dims() if dims is None else dims
            m, k = dims[paths[int(o[0])]], float(o[5] or 1.0)
            x, y, a = float(o[1]), float(o[2]), math.radians(float(o[4]))
            ex, ey, ox, oy = m["ext"][0] * k, m["ext"][1] * k, m["off"][0] * k, m["off"][1] * k
        except (IndexError, KeyError, TypeError, ValueError):
            continue
        c, s = math.cos(a), math.sin(a)
        out.append(Polygon([(x + u * c - v * s, y + u * s + v * c) for u, v in
                            ((ox + ex, oy + ey), (ox + ex, oy - ey), (ox - ex, oy - ey), (ox - ex, oy + ey))]))
    return out


def osm_crossings(osm_path):
    """[(lat, lon, signals)] of the OSM highway=crossing nodes in map.osm."""
    out = []
    try:
        for _, el in ET.iterparse(str(osm_path)):
            if el.tag == "node":
                tags = {t.get("k"): t.get("v") for t in el.findall("tag")}
                if tags.get("highway") == "crossing" and tags.get("crossing") != "no":
                    sig = tags.get("crossing") == "traffic_signals" or tags.get("crossing_ref") == "pelican"
                    out.append((float(el.get("lat")), float(el.get("lon")), sig))
                el.clear()
            elif el.tag in ("way", "relation"):
                el.clear()
    except (OSError, ET.ParseError) as err:
        _log(f"no OSM crossings ({err})")
    return out


def snap_crossings(segments, points_xy, max_off=4.0):
    """Marks each crossing point (x, y) on the segment it lies on: within the road (half its width + max_off)."""
    cell, grid = 20.0, {}
    for s in segments:
        for i in range(s.n):
            mx, my = s.mid(i)
            grid.setdefault((int(mx // cell), int(my // cell)), []).append((mx, my, s, i))
    n = 0
    for x, y in points_xy:
        best = None
        gx, gy = int(x // cell), int(y // cell)
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                for mx, my, s, i in grid.get((gx + dx, gy + dy), ()):
                    d = math.hypot(mx - x, my - y)
                    if d <= s.width(i) / 2 + max_off and (best is None or d < best[0]):
                        best = (d, s, i)
        if best:
            s, i = best[1], best[2]
            s.crossings = sorted(set(s.crossings) | {i})
            n += 1
    return n


ROUTE_AHEAD_MAX_M = 1500.0       # m of a driving participant's route the crowd also covers (crowd planned at the start)
ROUTE_SPEED_MPS = 13.9           # m/s: how far a driver gets in the trial, for that length (50 km/h)
ROUTE_STEP_M = 60.0              # m between the corridor's centres (the crop radius is 120 m)


def route_reach(duration_s, cap=ROUTE_AHEAD_MAX_M):
    """m of a driving participant's route ahead that its crowd covers: what it can drive in the trial, capped (the
    rolling window, crowdwindow.py, prepares kerbs further: traffic.walkers.window.route_max_m)."""
    return min(float(cap), ROUTE_SPEED_MPS * float(duration_s or 0.0))


def route_centres(polylines, step=ROUTE_STEP_M):
    """Points every `step` m along each polyline [(x, y), ...] (CARLA x, y), first and last included: extra crowd
    centres along a driving participant's route. The crowd was planned only around where the participants start, so a
    car that drove off left it behind (TU/e twin clip, 2026-11-24: no walker seen in 13 s of driving)."""
    out = []
    for line in polylines:
        pts = [(float(x), float(y)) for x, y in (line or [])]
        if not pts:
            continue
        out.append(pts[0])
        carry = 0.0
        for (ax, ay), (bx, by) in zip(pts, pts[1:]):
            seg = math.hypot(bx - ax, by - ay)
            d = step - carry
            while d <= seg:
                f = d / seg
                out.append((ax + f * (bx - ax), ay + f * (by - ay)))
                d += step
            carry = (carry + seg) % step if seg else carry
        if out[-1] != pts[-1]:
            out.append(pts[-1])
    return out


def edges_xy(net, edges, offset, max_m, start_pos=0.0):
    """The shapes of `edges` (SUMO ids, in driving order) in CARLA x, y, up to max_m along them from start_pos on the
    first edge; edges the net lacks are skipped."""
    out, left = [], float(max_m)
    for k, e in enumerate(edges):
        try:
            edge = net.getEdge(e)
        except (KeyError, AttributeError):
            continue
        shape = list(edge.getShape())
        skip = start_pos if k == 0 else 0.0
        for (ax, ay), (bx, by) in zip(shape, shape[1:]):
            seg = math.hypot(bx - ax, by - ay)
            if skip >= seg:
                skip -= seg
                continue
            f0 = skip / seg if seg else 0.0
            skip = 0.0
            p0 = (ax + f0 * (bx - ax), ay + f0 * (by - ay))
            if not out:
                out.append((p0[0] - offset[0], offset[1] - p0[1]))
            run = seg * (1.0 - f0)
            if run >= left:
                f1 = f0 + (left / seg if seg else 0.0)
                out.append((ax + f1 * (bx - ax) - offset[0], offset[1] - (ay + f1 * (by - ay))))
                return out
            out.append((bx - offset[0], offset[1] - by))
            left -= run
    return out


def driver_route_xy(net, offset, route, pos, live, max_m):
    """A SUMO driver's route ahead in CARLA x, y up to max_m (sumodriver.SumoDriver.route_xy): live = (SUMO's route,
    the index of the edge it is on) once SUMO drives the car, from the start of that edge; else the planned route
    (edges) from pos m into its first edge."""
    if net is None:
        return []
    if live:
        edges, idx = live
        return edges_xy(net, list(edges[max(0, idx):]), offset, max_m, 0.0)
    if not route:
        return []
    return edges_xy(net, route, offset, max_m, float(pos or 0.0))


def crop(segments, centres, radius):
    """The part of each segment within `radius` of any centre (its longest run of samples); [] centres: all."""
    if not centres:
        return list(segments)
    cell = max(1.0, float(radius))
    grid = {}
    for cx, cy in centres:
        grid.setdefault((int(cx // cell), int(cy // cell)), []).append((cx, cy))

    def near(x, y):
        gx, gy = int(x // cell), int(y // cell)
        return any(math.hypot(x - cx, y - cy) <= radius for dx in (-1, 0, 1) for dy in (-1, 0, 1)
                   for cx, cy in grid.get((gx + dx, gy + dy), ()))

    out = []
    for s in segments:
        inside = [near(*s.mid(i)) for i in range(s.n)]
        best, start = (0, -1), None
        for i, ok in enumerate(inside + [False]):
            if ok and start is None:
                start = i
            elif not ok and start is not None:
                if i - start > best[1] - best[0] + 1:
                    best = (start, i - 1)
                start = None
        lo, hi = best
        if hi - lo < 3:
            continue
        c = Segment(s.id, s.sides[0][lo:hi + 1], s.sides[1][lo:hi + 1], s.step,
                    [i - lo for i in s.crossings if lo <= i <= hi],
                    (s.junction[0] and lo == 0, s.junction[1] and hi == s.n - 1), s.name, s.walkable)
        if "_clear" in s.__dict__:       # corners are worked out afresh on the crop, with the same checks
            c.__dict__["_clear"] = s.__dict__["_clear"]     # (2026-12-13 delft_canal: they were not; one ran
        out.append(c)                                       # over the canal and its walker fell 4 m)
    return out


# --- where pedestrians are ----------------------------------------------------------------------------------------

def overture_places(bbox, path, release=None):
    """[[lat, lon, weight, kind]] of the Overture places in the box (cached in path), or None without DuckDB."""
    if path.exists():
        return json.loads(path.read_text())
    try:
        import duckdb
    except ImportError:
        _log("Overture places skipped: pip install duckdb")
        return None
    from .realworld import OVERTURE_RELEASE, overture_release
    s, w, n, e = bbox
    try:
        con = duckdb.connect()
        con.execute("INSTALL httpfs; LOAD httpfs; INSTALL spatial; LOAD spatial; SET s3_region='us-west-2';")
        rel = overture_release(con, release or OVERTURE_RELEASE, _log)
        q = f"""SELECT taxonomy.hierarchy[1], basic_category, taxonomy.primary, confidence, ST_Y(geometry), ST_X(geometry)
                FROM read_parquet('{OVERTURE_PLACES.format(rel=rel)}', hive_partitioning=1)
                WHERE bbox.xmin < {e} AND bbox.xmax > {w} AND bbox.ymin < {n} AND bbox.ymax > {s}
                  AND (operating_status IS NULL OR operating_status = 'open')"""
        rows = con.execute(q).fetchall()
    except Exception as err:  # noqa: BLE001 - S3 down or offline: no places
        _log(f"Overture places failed ({err})")
        return None
    out = []
    for top, basic, primary, conf, lat, lon in rows:
        cat = f"{basic or ''} {primary or ''}"
        station = any(k in cat for k in STATION_WORDS)
        wgt = 10.0 if station else PLACE_WEIGHT.get(top, 0.5)
        if wgt > 0:
            out.append([round(lat, 6), round(lon, 6), round(wgt * (conf if conf is not None else 0.5), 3),
                        "station" if station else (top or "other")])
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(out, separators=(",", ":")))
    _log(f"Overture places: {len(out)} ({sum(p[3] == 'station' for p in out)} stations)")
    return out


def osm_places(bbox, path):
    """The same from OSM (shops, food, schools, stations) where DuckDB is missing; cached in path."""
    if path.exists():
        return json.loads(path.read_text())
    from .realworld import overpass_json
    s, w, n, e = bbox
    b = f"({s},{w},{n},{e})"
    q = f"""[out:json][timeout:120];
(nwr["shop"]{b};
 nwr["amenity"~"^(restaurant|cafe|bar|pub|fast_food|food_court|school|university|college|library|theatre|cinema|marketplace|place_of_worship|townhall|hospital|bank)$"]{b};
 nwr["railway"~"^(station|halt|subway_entrance|tram_stop)$"]{b};
 nwr["public_transport"="station"]{b};);
out center tags;"""
    try:
        data = overpass_json(q)
    except Exception as err:  # noqa: BLE001
        _log(f"OSM places failed ({err})")
        return None
    out = []
    for el in data.get("elements", []):
        lat, lon = el.get("lat") or (el.get("center") or {}).get("lat"), el.get("lon") or (el.get("center") or {}).get("lon")
        if lat is None:
            continue
        t = el.get("tags", {})
        if t.get("railway") or t.get("public_transport") == "station":
            out.append([lat, lon, 10.0, "station"])
        elif t.get("amenity") in ("restaurant", "cafe", "bar", "pub", "fast_food", "food_court"):
            out.append([lat, lon, 3.0, "food_and_drink"])
        elif "shop" in t:
            out.append([lat, lon, 2.0, "shopping"])
        else:
            out.append([lat, lon, 1.5, "other"])
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(out, separators=(",", ":")))
    _log(f"OSM places: {len(out)}")
    return out


def transit_stops(real_dir):
    """[[lat, lon, weight, 'stop']] of the bus/tram stops in the map's cached OSM scenery."""
    p = real_dir / "osm_scenery.json"
    if not p.exists():
        return []
    out = []
    for el in json.loads(p.read_text()).get("elements", []):
        t = el.get("tags", {})
        if el.get("type") == "node" and (t.get("highway") == "bus_stop" or t.get("public_transport") == "platform"):
            out.append([el["lat"], el["lon"], 5.0, "stop"])
    return out


def _num(v):
    try:
        return float(str(v).replace(",", ""))
    except (TypeError, ValueError):
        return None


def _nyc_counts(bbox):
    s, w, n, e = bbox
    import requests
    from .realworld import UA
    r = requests.get(NYC_PED, params={"$where": f"within_box(the_geom,{n + 0.005},{w - 0.006},{s - 0.005},{e + 0.006})",
                                      "$limit": 500}, headers=UA, timeout=60)
    r.raise_for_status()
    out = []
    for row in r.json():
        g = row.get("the_geom") or {}
        if not g.get("coordinates"):
            continue
        # the survey columns are named like may_07_am, sept_19_md, oct24_pm: take the latest year's mean
        by_year = {}
        for k, v in row.items():
            parts = k.replace("_p_m", "_pm").split("_")
            tag = "".join(ch for ch in parts[0] + (parts[1] if len(parts) > 2 else "") if ch.isdigit())
            if len(tag) == 2 and parts[-1] in ("am", "pm", "md") and _num(v) is not None:
                by_year.setdefault(int(tag), []).append(_num(v))
        if by_year:
            yr = max(by_year)
            out.append({"lat": g["coordinates"][1], "lon": g["coordinates"][0], "count": sum(by_year[yr]) / len(by_year[yr]),
                        "year": 2000 + yr, "name": f"{row.get('from_stree', '')} {row.get('to_street', '')}".strip()})
    return out


def _sydney_counts(bbox):
    s, w, n, e = bbox
    import requests
    from .realworld import UA
    env = f"{w - 0.006},{s - 0.005},{e + 0.006},{n + 0.005}"
    r = requests.get(f"{SYD}/WalkingCountSites/FeatureServer/0/query",
                     params={"where": "1=1", "outFields": "Site_ID,Location", "geometry": env, "inSR": 4326,
                             "geometryType": "esriGeometryEnvelope", "spatialRel": "esriSpatialRelIntersects",
                             "outSR": 4326, "f": "json"}, headers=UA, timeout=60)
    r.raise_for_status()
    sites = {f["attributes"]["Site_ID"]: (f["geometry"]["y"], f["geometry"]["x"], f["attributes"]["Location"])
             for f in r.json().get("features", []) if f.get("geometry")}
    if not sites:
        return []
    ids = ",".join(str(i) for i in sites)
    r = requests.get(f"{SYD}/Walking_count_surveys/FeatureServer/0/query",
                     params={"where": f"SiteID IN ({ids}) AND Period='weekday'", "outFields": "SiteID,Year,TotalCount",
                             "f": "json", "resultRecordCount": 5000}, headers=UA, timeout=60)
    r.raise_for_status()
    latest = {}
    for f in r.json().get("features", []):
        a = f["attributes"]
        if a.get("TotalCount") and (a["SiteID"] not in latest or a["Year"] > latest[a["SiteID"]][0]):
            latest[a["SiteID"]] = (a["Year"], a["TotalCount"])
    return [{"lat": sites[i][0], "lon": sites[i][1], "count": c, "year": y, "name": sites[i][2]}
            for i, (y, c) in latest.items()]


PED_COUNTS = [   # (name, area (s, w, n, e), fetch, source key)
    ("nyc", (40.49, -74.27, 40.92, -73.68), _nyc_counts, "nyc_ped_counts"),
    ("sydney", (-33.93, 151.15, -33.84, 151.25), _sydney_counts, "sydney_walking_counts"),
]


def ped_counts(bbox, path):
    """Open pedestrian counts in and around the box: {source, counts: [{lat, lon, count, year, name}]}; cached."""
    if path.exists():
        return json.loads(path.read_text())
    lat, lon = (bbox[0] + bbox[2]) / 2, (bbox[1] + bbox[3]) / 2
    data = {"source": None, "counts": []}
    for name, (s, w, n, e), fetch, key in PED_COUNTS:
        if s <= lat <= n and w <= lon <= e:
            try:
                data = {"source": key, "counts": fetch(bbox)}
            except Exception as err:  # noqa: BLE001 - the service is down: places alone, not cached
                _log(f"{name} pedestrian counts failed ({err})")
                return data
            _log(f"{name} pedestrian counts: {len(data['counts'])} sites")
            break
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data))
    return data


def attraction(segments, pois_xy, counts_xy=(), sigma=40.0, floor_share=0.25, count_sigma=150.0):
    """Weights per segment side and sample: the places' weights with a Gaussian of sigma metres, plus a floor of
    floor_share x the mean (streets without places keep some walkers), times the relative pedestrian count of the
    count sites nearby (count / median; Gaussian of count_sigma) where there are any."""
    cell = 3 * sigma
    grid = {}
    for x, y, w in pois_xy:
        grid.setdefault((int(x // cell), int(y // cell)), []).append((x, y, w))
    k2 = 2 * sigma * sigma
    att = []
    for s in segments:
        sides = []
        for side in s.sides:
            vals = []
            for x, y in side:
                gx, gy = int(x // cell), int(y // cell)
                v = 0.0
                for dx in (-1, 0, 1):
                    for dy in (-1, 0, 1):
                        for px, py, w in grid.get((gx + dx, gy + dy), ()):
                            v += w * math.exp(-((px - x) ** 2 + (py - y) ** 2) / k2)
                vals.append(v)
            sides.append(vals)
        att.append(sides)
    total = [v for s in att for side in s for v in side]
    mean = sum(total) / len(total) if total else 0.0
    floor = floor_share * mean if mean > 0 else 1.0
    counts = [(x, y, c) for x, y, c in counts_xy if c and c > 0]
    med = sorted(c for _, _, c in counts)[len(counts) // 2] if counts else None
    kc = 2 * count_sigma * count_sigma
    for s, sides in zip(segments, att):
        for k, (side, vals) in enumerate(zip(s.sides, sides)):
            if not getattr(s, "walkable", (True, True))[k]:      # no pavement there (clean_kerbs): nobody starts
                vals[:] = [0.0] * len(vals)
                continue
            for i, (x, y) in enumerate(side):
                f = 1.0
                if counts:
                    ws = [(math.exp(-((cx - x) ** 2 + (cy - y) ** 2) / kc), c / med) for cx, cy, c in counts]
                    wsum = sum(w for w, _ in ws)
                    if wsum > 0.05:     # near a count site: its relative count, blended to 1 further away
                        f = (sum(w * r for w, r in ws) + max(0.0, 1 - wsum)) / max(1.0, wsum)
                vals[i] = (vals[i] + floor) * f
    return att


# --- the walker plan ------------------------------------------------------------------------------------------------

def plan(segments, att, params, count, duration_s, rng):
    """Plans `count` walkers: [{seg, side, i, speed, legs}], legs = [("walk", seg, side, i0, i1) |
    ("cross", seg, from_side, i, kind)] with kind crosswalk (a marked crossing), junction (at the junction end of a
    segment without a marked crossing) or midblock. A walker walks along its kerb, turning at the ends of its
    stretch; the wish to cross comes as a Poisson process in the distance walked (params["crossings_per_km"]). It
    then crosses where it is with probability params["jaywalk_share"] (mid-block, not within 10 m of a marked
    crossing or an end), else walks to the nearest marked crossing of its segment, else to a junction end."""
    choices, cum, acc = [], [], 0.0
    for k, sides in enumerate(att):
        for side in (0, 1):
            choices.append((k, side))
            acc += sum(sides[side])
            cum.append(acc)
    walkers = []
    if not choices or acc <= 0:
        return walkers
    for _ in range(count):
        k, side = choices[min(len(choices) - 1, _bisect.bisect(cum, rng.random() * acc))]
        i = rng.choices(range(segments[k].n), weights=att[k][side])[0]
        walkers.append(plan_from(segments, params, k, side, i, duration_s, rng))
    return walkers


CORNER_M = 30.0         # a kerb end continues round its block corner (or along its road) onto another kerb end this close
TURN_BACK_S = (1.0, 3.0)    # where no kerb continues, a walker stands a moment before it walks back


def corner_next(segments, k, side, end, clear=None):
    """Where a walker at kerb end (k, side, end) goes on round its block's corner, or along its road onto the next
    stretch's kerb (a road whose next piece is a new edge): (k2, side2, end2, via) with via the CARLA points to walk
    (the corner where the two kerb lines meet, then the other kerb's end), or None (a dead end, or no kerb of another
    road on the same block within CORNER_M). The other kerb end must lie on the same side of road k as this one, and
    this one on the same side of road k2 as that one: the walk round the corner crosses no road. clear(x, y) (net
    x, y) -> bool: the walk's points every metre must be clear (no building, no lane; link_corners). Cached on the
    segment (link_corners fills the cache with clear when the kerbs are made); without clear, the one link_corners
    gave the segment (crop keeps it: a cropped segment has no cache)."""
    s = segments[k]
    if clear is None:
        clear = s.__dict__.get("_clear")
    cache = s.__dict__.setdefault("_corners", {})
    key = (side, end)
    if key in cache:
        return cache[key]
    best = None
    px, py = s.sides[side][end]
    mx, my = s.mid(end)
    nx, ny = px - mx, py - my
    nn = math.hypot(nx, ny) or 1.0
    nx, ny = nx / nn, ny / nn
    j = end - 1 if end > 0 else 1
    tx, ty = px - s.sides[side][j][0], py - s.sides[side][j][1]     # out of the segment at this end
    tn = math.hypot(tx, ty) or 1.0
    tx, ty = tx / tn, ty / tn
    for k2, s2 in enumerate(segments):
        if k2 == k or s2.n < 2:
            continue
        for side2 in (0, 1):
            if not getattr(s2, "walkable", (True, True))[side2]:
                continue
            for end2 in (0, s2.n - 1):
                qx, qy = s2.sides[side2][end2]
                d = math.hypot(qx - px, qy - py)
                if d > CORNER_M or (best is not None and d >= best[0]):
                    continue
                if (qx - mx) * nx + (qy - my) * ny < 0.5:          # across road k
                    continue
                m2x, m2y = s2.mid(end2)
                n2x, n2y = qx - m2x, qy - m2y
                n2 = math.hypot(n2x, n2y) or 1.0
                if (px - m2x) * n2x / n2 + (py - m2y) * n2y / n2 < 0.5:    # across road k2
                    continue
                j2 = end2 - 1 if end2 > 0 else 1
                ux, uy = qx - s2.sides[side2][j2][0], qy - s2.sides[side2][j2][1]
                un = math.hypot(ux, uy) or 1.0
                ux, uy = ux / un, uy / un
                via = []
                cr = tx * uy - ty * ux
                if abs(cr) > 0.2:                 # the two kerb lines meet at the block corner: walk round it there
                    a = ((qx - px) * uy - (qy - py) * ux) / cr
                    b = ((qx - px) * ty - (qy - py) * tx) / cr
                    if 0.0 < a < CORNER_M and 0.0 < b < CORNER_M:
                        via.append((px + tx * a, -(py + ty * a)))
                if clear is not None:            # round the corner, else cutting it (a building on the corner)
                    via = next((v for v in ([via, []] if via else [[]])
                                if _path_clear([(px, -py)] + v + [(qx, -qy)], clear)), None)
                    if via is None:
                        continue
                best = (d, k2, side2, end2, via + [(qx, -qy)])
    cache[key] = None if best is None else best[1:]
    return cache[key]


def _path_clear(pts, clear, step=1.0, skip=0.6):
    """Whether the CARLA polyline pts is clear(x, y) (net x, y) every step metres, skip metres at its ends left out."""
    total = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))
    run = 0.0
    for a, b in zip(pts, pts[1:]):
        L = math.hypot(b[0] - a[0], b[1] - a[1])
        n = max(1, int(L / step))
        for j in range(n + 1):
            u = j / n
            at = run + u * L
            if skip <= at <= total - skip and not clear(a[0] + (b[0] - a[0]) * u, -(a[1] + (b[1] - a[1]) * u)):
                return False
        run += L
    return True


def link_corners(segments, lanes=None, walls=None, water=None):
    """Fills every walkable kerb end's corner_next cache with walks that stay off the road lanes and out of the
    buildings and the water: a walker going on round a corner never cuts across a road, through a block or over a
    canal (2026-12-13 delft_canal: a walk round a quay corner ran over the canal, and the walker fell 4 m). (Junction
    areas do not count: a node's shape covers its pavements and cycle lanes too, and the walk round a block corner
    touches it.)"""
    if lanes is None and walls is None and water is None:
        return

    def clear(x, y):
        return not (walls is not None and walls(x, y)) and not (water is not None and water(x, y)) and not (
            lanes is not None and lanes.on_lane(x, y, 0.0, junctions=False))
    for k, s in enumerate(segments):
        s.__dict__["_corners"] = {}
        s.__dict__["_clear"] = clear
    for k, s in enumerate(segments):
        if s.n < 2:
            continue
        for side in (0, 1):
            if getattr(s, "walkable", (True, True))[side]:
                for end in (0, s.n - 1):
                    corner_next(segments, k, side, end, clear)


def plan_from(segments, params, k, side, i, duration_s, rng):
    """One walker of plan() that starts at kerb sample (k, side, i) (crowdwindow.py places walkers ahead of a
    driver with it); the same draws, in the same order, as plan() makes after choosing the start. At the end of its
    stretch it walks on round the block's corner onto the next road's kerb (corner_next); only where none goes on
    does it stand a moment and walk back (2026-12-12, twin_tue_campus: walkers walked to a junction and turned
    straight back)."""
    rate = params["crossings_per_km"] / 1000.0
    jay = params["jaywalk_share"]
    s = segments[k]
    speed = min(2.4, max(0.6, rng.gauss(params["speed_median"], params["speed_sd"])))
    d = rng.choice((-1, 1))
    start, legs, walked = (k, side, i), [], 0.0
    need = speed * duration_s + 30.0
    wish = rng.expovariate(rate) if rate > 0 else float("inf")    # metres until the next wish to cross

    def walk(j):
        nonlocal i, walked
        if j != i:
            legs.append(("walk", k, side, i, j))
            walked += abs(j - i) * s.step
            i = j

    for _ in range(5000):
        if walked >= need:
            break
        end = s.n - 1 if d > 0 else 0
        stretch = abs(end - i) * s.step
        if wish > stretch:
            walk(end)
            wish -= stretch
            nxt = corner_next(segments, k, side, end)
            if nxt is not None:
                ex, ey = s.sides[side][end]
                k, side, i, via = nxt
                s = segments[k]
                legs.append(("to", list(via)))
                path = [(ex, -ey)] + list(via)            # CARLA x, y
                walked += sum(math.hypot(q[0] - p[0], q[1] - p[1]) for p, q in zip(path, path[1:]))
                d = 1 if i == 0 else -1
            else:
                legs.append(("stop", None, round(rng.uniform(*TURN_BACK_S), 1), None))
                d = -d
            continue
        walk(max(0, min(s.n - 1, i + d * int(round(wish / s.step)))))
        wish = rng.expovariate(rate)
        kind = None
        if not getattr(s, "walkable", (True, True))[1 - side]:     # the other side is no pavement: no crossing
            continue
        if rng.random() < jay and 4 <= i <= s.n - 5 and all(abs(i - c) > 4 for c in s.crossings):
            kind = "midblock"
        elif s.crossings:
            walk(_ahead(s.crossings, i, d, s.step))
            kind = "crosswalk"
        else:
            ends = [e for e, jn in ((0, s.junction[0]), (s.n - 1, s.junction[1])) if jn]
            if ends:
                walk(_ahead(ends, i, d, s.step))
                kind = "junction"
        if kind:
            legs.append(("cross", k, side, i, kind))
            side = 1 - side
            d = rng.choice((-1, 1))
    return {"seg": start[0], "side": start[1], "i": start[2], "speed": round(speed, 3), "legs": legs}


def _turn(ex, ey, deg):
    """(ex, ey) turned by deg degrees."""
    a = math.radians(deg)
    c, s_ = math.cos(a), math.sin(a)
    return ex * c - ey * s_, ex * s_ + ey * c


def _ahead(spots, i, d, step, far_m=60.0):
    """The sample of spots a walker at i heading d goes to for a crossing: the nearest ahead unless it is over far_m
    off and more than twice as far as the nearest behind (people seldom turn back for a crossing just behind them)."""
    near = min(spots, key=lambda c: abs(c - i))
    ahead = [c for c in spots if (c - i) * d >= 0]
    if not ahead:
        return near
    a = min(ahead, key=lambda c: abs(c - i))
    if abs(a - i) * step > far_m and abs(a - i) > 2 * abs(near - i):
        return near
    return a


def _leg_s(leg, speed):
    """Seconds a ("to", points) or ("stop", spot, seconds, face) leg takes at speed (a corner: about its points'
    length)."""
    if leg[0] == "stop":
        return float(leg[2])
    if leg[0] == "to":
        pts = list(leg[1])
        return (2.0 + sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))) / max(0.3, speed)
    return 0.0


def plan_calibrated(segments, att, params, count, duration_s, seed=1, rounds=6, sample=1500):
    """plan() with its crossing rate and mid-block probability adjusted so that the walkers cross
    params["crossings_per_km"] per km walked in the trial and params["jaywalk_share"] of the crossings are mid-block:
    on a short segment a walker cannot cross mid-block, on one without a marked crossing or a junction end it cannot
    cross legally, and walking to a crossing adds distance. Calibrated on `sample` walkers; each is raised at most 4
    times. Returns (walkers, rate used, mid-block probability used)."""
    target, jay = params["crossings_per_km"], params["jaywalk_share"]
    p = dict(params)
    for _ in range(rounds if target > 0 else 0):
        st = plan_stats(segments, plan(segments, att, p, sample, duration_s, random.Random(seed + 7)), duration_s)
        got, got_j = st["crossings_per_km"], st["midblock_share"]
        ok = got and abs(got / target - 1) < 0.05
        ok_j = jay <= 0 or (got_j is not None and abs(got_j - jay) < max(0.1 * jay, 0.003))
        if ok and ok_j:
            break
        if got and not ok:
            p["crossings_per_km"] = min(4 * target, p["crossings_per_km"] * target / got)
        if jay > 0 and not ok_j:
            p["jaywalk_share"] = min(1.0, 4 * jay, p["jaywalk_share"] * (jay / got_j if got_j else 2.0))
    return plan(segments, att, p, count, duration_s, random.Random(seed)), p["crossings_per_km"], p["jaywalk_share"]


def plan_stats(segments, walkers, duration_s):
    """Counts and shares of a plan, for the log and the checks: crossings by kind within the trial's duration."""
    kinds = {"crosswalk": 0, "junction": 0, "midblock": 0}
    walked = 0.0
    for w in walkers:
        t = 0.0
        for leg in w["legs"]:
            if leg[0] not in ("walk", "cross"):         # round a corner, a stop
                t += _leg_s(leg, w["speed"])
                if t > duration_s:
                    break
                continue
            s = segments[leg[1]]
            if leg[0] == "walk":
                t += abs(leg[4] - leg[3]) * s.step / w["speed"]
                walked += abs(leg[4] - leg[3]) * s.step if t <= duration_s else 0.0
            else:
                t += s.width(leg[3]) / w["speed"]
                if t <= duration_s:
                    kinds[leg[4]] += 1
            if t > duration_s:
                break
    n = sum(kinds.values())
    return {"walkers": len(walkers), "crossings": n, **kinds,
            "midblock_share": round(kinds["midblock"] / n, 3) if n else None,
            "crossings_per_km": round(n / (walked / 1000), 2) if walked else None,
            "km_walked": round(walked / 1000, 2),
            "median_speed": round(sorted(w["speed"] for w in walkers)[len(walkers) // 2], 3) if walkers else None}


# --- gap acceptance ------------------------------------------------------------------------------------------------

def critical_gap(width, speed, waited_s=0.0):
    """HCM pedestrian critical headway t_c = L / S_p + t_s (s), reduced with waiting to 60 % after 60 s."""
    return (width / max(0.3, speed) + HCM_START_S) * max(0.6, 1.0 - 0.4 * waited_s / 60.0)


def gap_ok(a, b, vehicles, t_c, marked=False, decel=3.0, react=1.0):
    """Whether a walker may step out from a to cross to b: no vehicle reaches the crossing line within t_c seconds
    (vehicles: (x, y, vx, vy)); at a marked crossing a vehicle that can still stop (comfortable deceleration after a
    reaction time) does not count. A vehicle standing on the crossing line blocks it."""
    ax, ay = a
    bx, by = b
    ux, uy = bx - ax, by - ay
    L = math.hypot(ux, uy) or 1.0
    ux, uy = ux / L, uy / L
    for x, y, vx, vy in vehicles:
        # position along and across the crossing line
        along = (x - ax) * ux + (y - ay) * uy
        off = -(x - ax) * uy + (y - ay) * ux        # signed distance from the line
        v = math.hypot(vx, vy)
        if -2.0 <= along <= L + 2.0 and abs(off) < 2.5:
            return False                             # standing or driving on the crossing
        if v < 0.5:
            continue
        closing = -(vx * -uy + vy * ux) * (1 if off > 0 else -1)   # speed towards the line
        if closing <= 0.3:
            continue
        tta = abs(off) / closing
        hit = along + (vx * ux + vy * uy) * tta
        if not (-3.0 <= hit <= L + 3.0) or abs(off) > 120:
            continue
        if tta >= t_c:
            continue
        if marked and abs(off) > v * react + v * v / (2 * decel) + 3.0:
            continue
        return False
    return True


def replay(segments, walkers, frames, duration_s, dt=0.5, decider=None):
    """Walks the planned walkers through recorded traffic without CARLA: frames = sorted [(t, [(x, y, vx, vy)])] in
    CARLA coordinates (e.g. SUMO's FCD). Returns one dict per crossing started within duration_s: kind, the wait at
    the kerb (s), whether the walker gave up waiting before the trial ended (then wait is censored), the gap that
    was accepted (time until the nearest approaching vehicle reached the crossing line, s; None: no vehicle came).
    decider: a perception model (embodiedped.EmbodiedCrossing) in place of gap_ok; its frames are (t, vehicles,
    vehicle ids)."""
    times = [f[0] for f in frames]

    def at(t):
        k = max(0, min(len(frames) - 1, _bisect.bisect_right(times, t) - 1))
        return frames[k][1] if frames else []

    def ok(n, t, a, b, t_c, marked):
        if decider is None:
            return gap_ok(a, b, at(t), t_c, marked)
        k = max(0, min(len(frames) - 1, _bisect.bisect_right(times, t) - 1))
        return decider.decide(n, t, a, b, t_c, frames[k][1], frames[k][2], marked)

    def xy(seg, side, i):
        x, y = segments[seg].sides[side][i]
        return x, -y

    out = []
    for n, w in enumerate(walkers):
        t, v = 0.0, w["speed"]
        for leg in w["legs"]:
            if t > duration_s:
                break
            if leg[0] not in ("walk", "cross"):
                t += _leg_s(leg, v)
                continue
            s = segments[leg[1]]
            if leg[0] == "walk":
                t += abs(leg[4] - leg[3]) * s.step / v
                continue
            a, b = xy(leg[1], leg[2], leg[3]), xy(leg[1], 1 - leg[2], leg[3])
            marked = leg[4] in ("crosswalk", "junction")
            t0 = t
            while t <= duration_s and not ok(n, t, a, b, critical_gap(s.width(leg[3]), v, t - t0), marked):
                t += dt
            if t > duration_s:
                out.append({"kind": leg[4], "wait": t - t0, "censored": True, "gap": None})
                break
            out.append({"kind": leg[4], "wait": round(t - t0, 2), "censored": False,
                        "gap": _next_arrival(a, b, at(t)), "gap_speed": _next_arrival(a, b, at(t), speed=True),
                        "t": round(t, 2), "t_c": round(critical_gap(s.width(leg[3]), v, t - t0), 2),
                        "cross_s": round(s.width(leg[3]) / v, 2)})
            t += s.width(leg[3]) / v
    return out


def _next_arrival(a, b, vehicles, speed=False):
    """Seconds until the first vehicle heading for the crossing line a-b reaches it (None: none within 120 m); with
    speed, that vehicle's speed (m/s) instead."""
    ax, ay = a
    ux, uy = b[0] - ax, b[1] - ay
    L = math.hypot(ux, uy) or 1.0
    ux, uy = ux / L, uy / L
    best = None
    for x, y, vx, vy in vehicles:
        off = -(x - ax) * uy + (y - ay) * ux
        closing = -(vx * -uy + vy * ux) * (1 if off > 0 else -1)
        if closing <= 0.3 or abs(off) > 120:
            continue
        tta = abs(off) / closing
        hit = (x - ax) * ux + (y - ay) * uy + (vx * ux + vy * uy) * tta
        if -3.0 <= hit <= L + 3.0 and (best is None or tta < best):
            best, v_best = tta, math.hypot(vx, vy)
    if best is None:
        return None
    return round(v_best, 2) if speed else round(best, 2)


# --- set-up for a trial ---------------------------------------------------------------------------------------------

def prepare(tc, mdir, geo_net, centres_xy, duration_s, night=False, log=_log, fetch=True, crossings_xy=None,
            want_att=False, region=None, extend=None):
    """Everything about the crowd that needs no server: (params, segments, walkers, stats). centres_xy in geo.net
    x, y (the participants; [] for the whole map). crossings_xy: crossings in geo.net x, y for a map without
    map.osm (a baked level: its OpenDRIVE crosswalks, see make_crowd). region(segments) -> [[side 0 bools, side 1
    bools] per segment]: plan the walkers only on those kerb samples, count "auto" from their length (the drivers'
    windows, crowdwindow.initial_mask); the kerbs outside stay in `segments` for walkers placed later. extend: a
    dict filled with what kerbs further away need (all the map's segments, the places and count sites in geo.net
    x, y): crowdwindow adds them when a driver's route grows past the prepared ones."""
    wc = {**DEFAULTS, **(tc["traffic"].get("walkers") or {})}
    bbox = tc["map"]["bbox"]
    real = Path(mdir) / "real"
    params = behaviour(wc, tc, bbox, night, real / "crowdpeds_country.json")
    t0 = time.time()
    water, wst = water_of(mdir), {}
    cycle = cycle_of(mdir, geo_net, log) if wc.get("off_cycle_paths", True) else None
    segs = kerb_segments(geo_net, walls=walls_of(mdir), water=water, stats=wst, cycle=cycle)
    kerb_off = set()
    try:          # kerbs off CARLA's own vehicle lanes and lane islands (map.xodr: SUMO's lanes leave some out)
        road, drive = lane_walls(mdir)
        if road is not None:
            kerb_off = kerbs_off_lanes(segs, road, drive, walls_of(mdir, margin=0.0), log, water=water)
            kerbs_off_facades(segs, road, building_walls(mdir), kerb_off, log)
            link_corners(segs, LaneIndex(geo_net), walls_of(mdir), water)     # the corners of the moved kerb ends
    except Exception as err:  # noqa: BLE001 - a refinement: the kerbs as they were rather than no crowd
        log(f"crowd: kerbs not checked against map.xodr ({type(err).__name__}: {err})")
    if wst.get("cycle"):
        log(f"crowd: {wst['cycle']} kerb samples on cycle paths ({cycle.sources}): {wst.get('cycle_moved', 0)} "
            f"moved off them, {wst.get('cycle_left', 0)} left out")
    if wst.get("wet"):
        log(f"crowd: {wst['wet']} kerb samples in the water: {wst.get('bridge', 0)} on bridges, "
            f"{wst.get('moved', 0)} moved to the road, {wst['wet'] - wst.get('bridge', 0) - wst.get('moved', 0)} "
            f"left out")
    if wst.get("walled"):
        log(f"crowd: {wst['walled']} kerb samples in buildings left out (the house stands at the road's edge)")
    osm = Path(mdir) / "map.osm"
    xings = osm_crossings(osm) if osm.exists() else []
    pts = [geo_net.convertLonLat2XY(lon, lat) for lat, lon, _ in xings]
    if not xings and crossings_xy:
        pts = list(crossings_xy)
    n_x = snap_crossings(segs, pts)
    all_segs = segs
    segs = crop(segs, centres_xy, float(wc.get("radius_m", 120)) + 30.0)
    pois, counts, used = [], [], []
    if wc["places"] not in (False, "off", None):
        got = overture_places(bbox, real / "overture_places.json") if fetch or (real / "overture_places.json").exists() else None
        if got is None and (fetch or (real / "osm_places.json").exists()):
            got = osm_places(bbox, real / "osm_places.json")
            used += ["osm"] if got else []
        elif got is not None:
            used.append("overture_places")
        pois = (got or []) + transit_stops(real)
        pc = ped_counts(bbox, real / "ped_counts.json") if fetch or (real / "ped_counts.json").exists() else {}
        counts = pc.get("counts") or []
        if counts:
            used.append(pc["source"])
    to_xy = geo_net.convertLonLat2XY
    pois_xy = [(*to_xy(lon, lat), w) for lat, lon, w, _ in pois]
    counts_xy = [(*to_xy(c["lon"], c["lat"]), c["count"]) for c in counts]
    att = attraction(segs, pois_xy, counts_xy)
    if extend is not None:
        extend.update({"segments": all_segs, "pois": pois_xy, "counts": counts_xy})
    kerb_km = sum(2 * s.length for s in segs) / 1000.0
    att_plan, plan_km = att, kerb_km
    if region is not None:
        got, km = masked(segs, att, region(segs))
        if km > 0:          # a window without kerbs (a motorway): the whole corridor as before
            att_plan, plan_km = got, km
    count = wc.get("count", 0)
    want = None
    if count == "auto":
        want = params["walkers_per_km"] * plan_km
        count = int(round(min(params["max_count"], want)))
    count = int(count)
    walkers, rate, jay = plan_calibrated(segs, att_plan, params, count, duration_s, int(wc.get("seed", 1)))
    stats = plan_stats(segs, walkers, duration_s)
    stats["rate_used"], stats["jaywalk_used"] = round(rate, 3), round(jay, 4)
    stats["kerb_off"] = kerb_off      # kerb points left on a lane (kerbs_off_lanes): CrowdSim leaves them out of walks
    stats.update({"kerb_km": round(kerb_km, 2), "plan_kerb_km": round(plan_km, 2),
                  "walkers_per_kerb_km": round(count / plan_km, 2) if plan_km else None, "segments": len(segs), "osm_crossings": len(xings),
                  "xodr_crossings": len(crossings_xy or []) if not xings else 0, "crossings_snapped": n_x, "segments_with_crossing": sum(1 for s in segs if s.crossings),
                  "places": len(pois), "count_sites": len(counts), "place_sources": used, "kerb_water": wst,
                  "plan_s": round(time.time() - t0, 1)})
    log(f"crowd: {params['country_name'] or 'unknown country'} ({params['located_by']}): {count} walkers "
        f"({params['persons_per_min']} pedestrians/min, {params['persons_per_min_from']}), speed "
        f"{params['speed_median']} ± {params['speed_sd']} m/s ({params['speed_from']}), "
        f"{params['crossings_per_km']} crossings/km, mid-block share {params['jaywalk_share']:.3f} "
        f"({params['jaywalk_from']}); {stats['crossings']} crossings planned "
        f"({stats['crosswalk']} marked, {stats['junction']} at junctions, {stats['midblock']} mid-block); "
        f"{len(pois)} places, {len(counts)} count sites"
        + (f"; planned on {plan_km:.2f} of {kerb_km:.2f} kerb-km (the drivers' windows), "
           f"{stats['walkers_per_kerb_km']} walkers per kerb-km" if plan_km != kerb_km else "")
        + (f"; max_count {params['max_count']} caps it at {count / plan_km:.1f} walkers per kerb-km of the "
           f"calibrated {params['walkers_per_km']:.1f} ({plan_km:.1f} kerb-km)" if want and want > count and plan_km
           else ""))
    if want_att:        # the living city plans walks of its own on the same weights (livingcity.walk_from)
        return params, segs, walkers, stats, att
    return params, segs, walkers, stats


def masked(segments, att, mask):
    """(att with the samples outside mask set to 0, kerb-km of the samples inside): plan() then starts walkers only
    inside (prepare's region)."""
    km = sum(s.step for s, m in zip(segments, mask) for side in m for on in side if on) / 1000.0
    return [[[v if on else 0.0 for v, on in zip(vals, m_side)] for vals, m_side in zip(sides, m)]
            for sides, m in zip(att, mask)], km


def got_on(st, x, y, ref, moved_m, blocked_s):
    """CrowdSim._feel over its last blocked_s: whether walker st (now at x, y; at ref's x, y then) got on its way, i.e.
    is not blocked. Blocked: it moved less than moved_m (CARLA holds it; 2026-12-13), or, along the way its commands
    would have taken it (st["feel_exp"]), less than walkerspace.PRESS_SHARE of that way: it slides along a facade it
    presses into, or walks slower than 0.4 m/s into a gap between two tree trunks that CARLA's collision does not let
    it through (twin_drones 2026-12-20: told to walk at 0.12-0.45 m/s for 25 s between two trees 1.37 m apart; slow
    commands were never checked). The clip QA's walker_wall (walkerspace.pressing) uses the same share."""
    return slid(st, x, y, ref, moved_m, blocked_s) is None


def slid(st, x, y, ref, moved_m, blocked_s):
    """got_on's verdict: None (it got on), "held" (it moved less than the distance) or "slide" (too little of the
    commanded way)."""
    dx, dy = x - ref[0], y - ref[1]
    if math.hypot(dx, dy) < min(moved_m, 0.5 * max(st["cmd"], walkerspace.INTENT_MPS) * blocked_s):
        return "held"
    ex, ey = st.get("feel_exp") or (0.0, 0.0)
    L = math.hypot(ex, ey)
    if L < 0.2:                # hardly told to go anywhere: nothing to judge
        return None
    return None if (dx * ex + dy * ey) / L >= walkerspace.PRESS_SHARE * L else "slide"


class CrowdSim:
    """The CARLA side: spawns the planned walkers and walks them, waiting at the kerb for a gap before each crossing.
    Walkers on the road are returned by on_road(), so SUMO traffic and scripted cars yield to them.

    The living city (livingcity.py) adds to a plan's walkers (all optional, absent: as before):
      bp, wheelchair      the blueprint (a child's) and CARLA 0.9.16's wheelchair (use_wheelchair) for the walker
      speed_factor        times its speed (a phone user, a group at group pace)
      follow              (leader index, right m, back m): walks beside its group's leader instead of its own route
      phone               at the kerb looks again only every PHONE_RECHECK_S (fewer looks; Thompson et al. 2013)
      xy, yaw             a start in CARLA x, y (a door, a bus door) instead of a kerb sample
      legs                besides walk and cross: ("to", [(x, y), ...]) walks to CARLA points, ("stop", (x, y) or
                          None, seconds, face yaw or None) stands there, ("vanish", reason) leaves the street (a door,
                          a bus, a car), ("wait", key) stands until release(index) (a bus stop, a taxi)
    and add() spawns such a walker during the trial. Hooks: on_stand(index, actor, state, kind) when a walker starts
    standing (a stop, a wait, the kerb before a crossing), on_walk(index, actor, state) when it walks on again,
    on_vanish(index, actor, reason). Reactions (reactions.py) set state "hurry"/"hurry_until" (faster on the road)
    and "back_until" (a step back from the kerb)."""

    PHONE_RECHECK_S = 2.0

    PARTICIPANT_RADIUS = 0.9   # a participant on foot (and its eye camera) as an obstacle: ~1.5 m centre to centre
    PARTICIPANT_CLEAR_M = 2.5  # nobody of the crowd appears closer than this to a participant on foot
    SPAWN_CLEAR_M = 0.8        # nor this close to another walker of the crowd (_spawn_spot) ...
    SPAWN_STEP_M = 0.4         # ... moved on along its walk in steps of this

    def __init__(self, world, geo, segments, walkers, params, seed=1, log=_log, keep_clear=(), kerb_off=(),
                 walls=None, road=None):
        # participants on foot (run.py: pedestrians, scripted walkers): obstacles every walker keeps its distance from
        # (2026-12-12, eindhoven_pedestrian_ehmi: a crowd walker walked into the participant's eye camera and its
        # clothes filled the picture); keep_clear: their places at the start (no walker spawns there)
        self.participants = []
        self.keep_clear = [tuple(p) for p in keep_clear]
        self.kerb_off = set(kerb_off)   # net (x, y) of kerb points left on a lane (kerbs_off_lanes): out of walks
        self.drive = None               # walkerspace.RoadWall of map.xodr's DRIVE_LANES (make)
        self.send = None   # (actor, WalkerControl) -> None; the runner sends them with the tick's batch
        self.velocities = None   # {actor id: (vx, vy)}: SUMO vehicles' speeds (CARLA reads 0 m/s for them)
        self.signals = None      # pedsignals.PedSignals: at a signal, cross only when the cars crossing it have red
        self.poses = None        # the bridge's SUMO vehicle poses: walkers on the road wait for a car in their way
        self.decider = None      # embodiedped.EmbodiedCrossing: crossing decisions from what each walker sees
        self.on_stand = self.on_walk = self.on_vanish = None
        # hidden(x, y, occluder actor id or None) -> bool: whether a walker may vanish there unseen (livingcity.py:
        # beyond every participant's and camera's sight, or behind a bus or car); None: at once
        self.hidden = None
        self._ids = []           # actor ids of the vehicles of the last _vehicles()
        self.crossings = None    # scramble.CrossingCrowd: crowds at busy and scramble crossings (start_crossings)
        self.extend = None       # prepare()'s extend: the map's kerbs, places and count sites
        import carla
        self.carla, self.world = carla, world
        self.params, self.events = params, []
        self.segments = segments
        self.cmap = world.get_map()
        self.rng = random.Random(seed)
        self.lib = world.get_blueprint_library()
        from .walkerlooks import allowed
        self.bps = allowed(sorted(self.lib.filter("walker.pedestrian.*"), key=lambda b: b.id))
        self._z, self.uprighted = {}, 0
        self.dead_ids = set()         # actor ids whose controls came back "dead" (the bridge's batch replies)
        self.actors, self.state = [], []
        self.log = log
        self._leaders = set()    # walkers someone follows (group ids, _gid)
        self.keep_left = False   # walkers meeting keep left (a left-hand country's map: make_crowd), else right
        self.road = road         # walkerspace.RoadWall: CARLA's carriageway, a wall for walkers not crossing (make)
        self.walls = walls       # walkerspace.RoadWall: the buildings (building_walls; make), a wall for every walker
        self.props = {}          # scenery_props on a PROP_CELL_M grid: {(gx, gy): [(x, y, r)]} (make, set_props)
        self._wants = []
        self._intents, self._intent_t = None, -1e9     # walker_intents.csv (open_log): what each walker is told
        self._step_t = None
        self.detours = 0                # blocked walkers that felt their way round (_feel)
        self.held_spots = []     # [[x, y, {walkers}]]: where walkers were held by something unseen (_held_spot)
        index = {}               # plan index -> state index (CARLA can refuse a spot, which shifts the indices)
        for i, w in enumerate(walkers):
            f = w.get("follow")
            k = None
            if f is not None and "xy" not in w and f[0] in index:
                # beside its leader in the group's formation, not on the leader's own kerb sample (a group spawned
                # on one spot and pushed itself apart: walkerspace.py)
                k = self.add(dict(w, **self._beside(index[f[0]], w)))
            if k is None:
                k = self.add(w)
            if k is not None:
                index[i] = k
        for st in self.state:    # a group member's leader by its index in the plan: re-pointed, or alone
            f = st["follow"]
            if f is not None:
                st["follow"] = (index[f[0]], f[1], f[2]) if f[0] in index else None
        n = len(index)
        log(f"crowd: {n} of {len(walkers)} walkers spawned")

    @property
    def walkers(self):
        """The walkers on the street now (not those gone through a door or onto a bus), the crossing crowds'
        included."""
        own = [a for a, st in zip(self.actors, self.state) if st["alive"]]
        return own + (self.crossings.walkers if self.crossings is not None else [])

    def start_crossings(self, tc, mdir, geo, centres_xy, queue=None, on_spawn=None, viewers=None, log=None):
        """Crowds at the busy and scramble crossings near centres_xy (CARLA x, y: the participants and their routes;
        scramble.py), once self.signals is set. Returns the CrossingCrowd or None."""
        from . import scramble
        log = log or self.log
        try:
            cc = scramble.make(self, tc, mdir, geo, self.signals, centres_xy, log)
            if cc is None:
                return None
            cc.queue, cc.viewers = queue, viewers
            cc.vehicles = self._vehicles
            cc.start(on_spawn)
        except Exception as err:  # noqa: BLE001 - the trial without them rather than none
            import traceback
            traceback.print_exc()
            log(f"crossings: not started ({type(err).__name__}: {err})")
            return None
        self.crossings = cc
        return cc

    def xy(self, seg, side, i):
        x, y = self.segments[seg].sides[side][i]
        return x, -y                                 # geo.net -> CARLA

    def route_of(self, w):
        """[(kind, [(x, y), ...], width or seconds, marked or face yaw or reason)] of a planned walker."""
        route = []
        for leg in w["legs"]:
            if leg[0] == "walk":
                step = 1 if leg[4] > leg[3] else -1
                side = self.segments[leg[1]].sides[leg[2]]
                js = [j for j in range(leg[3] + step, leg[4] + step, step) if tuple(side[j]) not in self.kerb_off]
                route.append(("walk", [self.xy(leg[1], leg[2], j) for j in js], 0.0, False))
            elif leg[0] == "cross":
                s = self.segments[leg[1]]
                route.append(("cross", [self.xy(leg[1], leg[2], leg[3]), self.xy(leg[1], 1 - leg[2], leg[3])],
                              s.width(leg[3]), leg[4] in ("crosswalk", "junction")))
            elif leg[0] == "to":
                route.append(("walk", [tuple(p) for p in leg[1]], 0.0, False))
            elif leg[0] == "stop":
                route.append(("stop", [tuple(leg[1])] if leg[1] else [], float(leg[2]), leg[3]))
            elif leg[0] == "wait":
                route.append(("wait", [], 0.0, leg[1]))
            elif leg[0] == "vanish":
                route.append(("vanish", [], leg[2] if len(leg) > 2 else None, leg[1] if len(leg) > 1 else ""))
        return route

    def add(self, w):
        """Spawns one walker of a plan (see the class doc); its index, or None when CARLA refused the spot."""
        carla = self.carla
        x, y = w["xy"] if "xy" in w else self.xy(w["seg"], w["side"], w["i"])
        route = self.route_of(w)
        first = next((p for _kind, pts, _w, _m in route for p in pts), None)
        if first is not None and self._walled_off((x, y), first):
            x, y = first                 # its place lies behind a building from its walk: spawned on the walk
        if w.get("follow") is None:      # not onto another walker: along its walk to the first free spot
            x, y = self._spawn_spot(x, y, route)
        at = self._out_of_wall(x, y, route)
        if at is None:                   # nowhere outdoors for it
            return None
        x, y = at
        clear = self.PARTICIPANT_CLEAR_M ** 2
        if any((x - px) ** 2 + (y - py) ** 2 < clear for px, py, *_ in self._participant_xy() or self.keep_clear):
            return None                  # on a participant on foot (in its eye camera)
        if w.get("bp"):
            bp = self.lib.find(w["bp"])
        else:       # the place's look (walkerlooks.py), else a uniform pick
            from . import walkerlooks
            bp = walkerlooks.choose_blueprint(self.lib, self.rng, self.bps, plan=w)
        if bp.has_attribute("is_invincible"):
            bp.set_attribute("is_invincible", "false")
        if w.get("wheelchair") and bp.has_attribute("use_wheelchair"):
            bp.set_attribute("use_wheelchair", "true")
        bp.set_attribute("role_name", w.get("role", "crowd"))
        wp = nearest_waypoint(self.cmap, x, y, carla.LaneType.Any, carla=carla)
        z = wp.transform.location.z if wp is not None else 0.0      # the road's height there (geo.ground)
        at = carla.Location(x=x, y=y, z=z + 1.0)
        actor = self.world.try_spawn_actor(bp, carla.Transform(at, carla.Rotation(yaw=float(w["yaw"])))
                                           if "yaw" in w else carla.Transform(at))
        if w.get("wheelchair") and bp.has_attribute("use_wheelchair"):
            bp.set_attribute("use_wheelchair", "false")
        if actor is None:
            return None
        self.actors.append(actor)
        self.state.append({"route": route, "leg": 0, "pt": 0,
                           "speed": w["speed"] * float(w.get("speed_factor", 1.0)), "wait_from": None,
                           "crossing": False, "kinds": [leg[4] for leg in w["legs"] if leg[0] == "cross"],
                           "alive": True, "follow": w.get("follow"), "phone": bool(w.get("phone")),
                           "tag": w.get("tag", "crowd"), "standing": None, "stop_until": None, "pos": (x, y),
                           "heading": (1.0, 0.0), "cmd": 0.0, "hurry": 1.0, "hurry_until": -1.0,
                           "back_until": -1.0, "next_check": -1.0, "released": False, "plan": w,
                           "vel": (0.0, 0.0), "dir": None, "best": None, "stall_t": None,
                           "squeeze": 1.0 if self._narrow(x, y) else 0.0,
                           "radius": walkerspace.radius_of(bp.id)})
        return len(self.actors) - 1

    @staticmethod
    def _where(actor, st):
        """Walker st's actor's location, or where the crowd last had it (its spawn place) while it reads 0, 0, 0:
        CARLA has not ticked since it spawned. The crowd took such walkers for standing at the map's origin: 17
        "crossed" 200-300 m at 0 s, and a window's re-plan put a walker on a taken place (twin_salamanca 2026-12-19)."""
        loc = actor.get_location()
        if loc.x == 0.0 and loc.y == 0.0 and loc.z == 0.0:
            return types.SimpleNamespace(x=float(st["pos"][0]), y=float(st["pos"][1]), z=0.0)
        st["z"] = loc.z
        return loc

    def _spawn_spot(self, x, y, route):
        """(x, y), or the first spot SPAWN_CLEAR_M from every walker of the crowd along the way to its walk's first
        points (SPAWN_STEP_M apart, none behind a building from the last): two walkers planned on one kerb sample
        (a window's re-plan on a taken place) spawned in one another, and CARLA pushed one out through a 0.3 m wide
        footprint onto the road side, where it slid along it its whole way (twin_salamanca 2026-12-19)."""
        taken = [st["pos"] for st in self.state if st["alive"]]
        c2 = self.SPAWN_CLEAR_M ** 2

        def free(p):
            return all((p[0] - q[0]) ** 2 + (p[1] - q[1]) ** 2 >= c2 for q in taken)
        if free((x, y)):
            return x, y
        last = (x, y)
        for p in [q for _kind, pts, _w, _m in route for q in pts][:3]:
            L = math.hypot(p[0] - last[0], p[1] - last[1])
            n = max(1, int(L / self.SPAWN_STEP_M))
            for j in range(1, n + 1):
                c = (last[0] + (p[0] - last[0]) * j / n, last[1] + (p[1] - last[1]) * j / n)
                if free(c) and not self._walled_off((x, y), c):
                    return c
            last = p
        return x, y

    def _out_of_wall(self, x, y, route=()):
        """(x, y), or a spot SPAWN_WALL_M off every building when it lies in a footprint or against one: a walker
        spawned in a facade walks about inside the house (delft_canal 2026-12-23: 30 s). The nearest such spot within
        SPAWN_WALL_IN_M, else the first free point of its walk outdoors, else the nearest within SPAWN_WALL_FAR_M;
        None when there is none: nobody starts inside a building (twin_salamanca 2026-12-23: 3-4 of 110 walkers did
        with every seed, and pressed against its walls from inside). Only in a passage, where the carriageway runs
        under the building too, a place in the footprint is kept."""
        walls = getattr(self, "walls", None)
        if walls is None:
            return x, y
        try:
            d = float(walls.distance([(x, y)])[0, 0])
            if d >= self.SPAWN_WALL_M - 0.05:
                return x, y
            ox, oy = (float(v) for v in walls.off(x, y, self.SPAWN_WALL_M))
            far = math.hypot(ox - x, oy - y)
            clear = float(walls.distance([(ox, oy)])[0, 0]) > 0.05      # (not into the next house)
            if far <= self.SPAWN_WALL_IN_M and clear:
                return ox, oy
            if d > 1e-9 or self._passage(x, y):
                return x, y
            pts = [p for _kind, leg, _w, _m in route for p in leg][:20]
            if pts:
                taken, c2 = [st["pos"] for st in getattr(self, "state", ()) if st["alive"]], self.SPAWN_CLEAR_M ** 2
                for p, q in zip(pts, walls.distance(pts)[:, 0]):
                    if q >= self.SPAWN_WALL_M - 0.05 and all((p[0] - o[0]) ** 2 + (p[1] - o[1]) ** 2 >= c2
                                                             for o in taken):
                        return float(p[0]), float(p[1])
            return (ox, oy) if far <= self.SPAWN_WALL_FAR_M and clear else None
        except Exception:  # noqa: BLE001 - a refinement: spawned as before
            return x, y

    def _passage(self, x, y):
        """Whether the carriageway nearest to (x, y), within PASSAGE_M, runs through a building's footprint as well:
        the pavement of a passage or a street under a building."""
        road = getattr(self, "road", None)
        if road is None:
            return False
        d, nx, ny = road.distance([(x, y)])[0]
        if d > self.PASSAGE_M:
            return False
        return float(self.walls.distance([(x - nx * (d + 0.5), y - ny * (d + 0.5))])[0, 0]) <= 1e-9

    def _narrow(self, x, y, d_wall=None):
        """Whether the pavement at (x, y) is too narrow for two people side by side: from the facade to the
        carriageway less than what a walker keeps off each and ABREAST_M between them. A group walks in a line
        there (delft_canal 2026-12-23: 1.6 m of pavement; the friend beside pushed the leader along the facade and
        into the next house, which stood 0.2 m farther out)."""
        walls, road = getattr(self, "walls", None), getattr(self, "road", None)
        if walls is None or road is None:
            return False
        try:
            if d_wall is None:
                d_wall = float(walls.distance([(x, y)])[0, 0])
            if d_wall <= 1e-9 or d_wall > self.FACADE_M + self.ABREAST_M:
                return False
            return d_wall + float(road.distance([(x, y)])[0, 0]) < self.FACADE_M + self.KERB_WALL_M + self.ABREAST_M
        except Exception:  # noqa: BLE001 - a refinement: abreast as before
            return False

    def _walled_off(self, a, b):
        """Whether the straight way from a to b (CARLA x, y) goes through a building's footprint (the building
        wall) while neither end lies in one: a walker spawned at a beside its walk at b could never get there
        (twin_salamanca 2026-12-19: a walker's kerb place lay on the road side of a 0.3 m wide, 22 m long
        footprint, its walk on the other; it slid along it its whole way, and a car waiting for it touched it)."""
        if getattr(self, "walls", None) is None:
            return False
        L = math.hypot(b[0] - a[0], b[1] - a[1])
        if L < 0.2:
            return False
        n = max(2, int(L / 0.1))
        line = [(a[0] + (b[0] - a[0]) * j / n, a[1] + (b[1] - a[1]) * j / n) for j in range(n + 1)]
        try:
            dist = self.walls.distance(line)[:, 0]
        except Exception:  # noqa: BLE001 - a refinement: spawned as before
            return False
        return bool(dist[0] > 1e-9 and dist[-1] > 1e-9 and (dist[1:-1] <= 1e-9).any())

    def _beside(self, li, w):
        """{"xy"} of a group member's spawn: its formation spot beside its leader (state li), the leader facing
        its first route point."""
        from .walkerspace import formation_offset
        lead = self.state[li]
        lx, ly = lead["pos"]
        hx, hy = 1.0, 0.0
        for _kind, pts, _w, _m in lead["route"]:
            for tx, ty in pts:
                d = math.hypot(tx - lx, ty - ly)
                if d > 0.5:
                    hx, hy = (tx - lx) / d, (ty - ly) / d
                    break
            else:
                continue
            break
        f = w["follow"]
        rank = sum(1 for st in self.state if st.get("follow") and st["follow"][0] == f[0]) + 1
        right, back = formation_offset(int(w.get("group") or 2), rank, lead.get("squeeze", 0.0),
                                       bool(w.get("child")))
        spots = [(lx - hx * b - hy * r, ly - hy * b + hx * r) for r, b in
                 ((right, back), (-right, back), (0.0, 0.8 * rank), (0.0, -0.8 * rank), (0.0, 0.8 * rank + 0.8))]
        walls = getattr(self, "walls", None)
        if walls is not None:       # a spot in the house beside its leader: the other side, else in a line with it
            try:
                taken = [st["pos"] for st in self.state if st["alive"]]
                for s, d in zip(spots, walls.distance(spots)[:, 0]):
                    if d >= self.SPAWN_WALL_M - 0.05 and all(math.hypot(s[0] - q[0], s[1] - q[1]) >= 0.55
                                                             for q in taken):
                        return {"xy": s}
            except Exception:  # noqa: BLE001 - a refinement: beside it as before
                pass
        return {"xy": spots[0]}

    def _gid(self, k, st):
        """The group id of walker k (its leader's index; -1 alone)."""
        if st["follow"] is not None:
            return st["follow"][0]
        return k if k in self._leaders or int((st.get("plan") or {}).get("group") or 1) > 1 else -1

    def walkers_near(self, x, y, r):
        """Whether a walker of the crowd (or of its crossing crowds) is within r m of (x, y) (CARLA)."""
        r2 = r * r
        for st in self.state:
            if st["alive"]:
                px, py = st["pos"]
                if (px - x) ** 2 + (py - y) ** 2 < r2:
                    return True
        cc = self.crossings
        if cc is not None:
            for p in cc.model.peds:
                if p.state != "gone" and (p.pos[0] - x) ** 2 + (p.pos[1] - y) ** 2 < r2:
                    return True
        return False

    def release(self, k):
        """A walker waiting at a ("wait", key) leg walks on (a bus came, its taxi stopped)."""
        if 0 <= k < len(self.state):
            self.state[k]["released"] = True

    def redirect(self, k, legs):
        """Walker k walks these legs (see route_of) from now on instead of the rest of its route."""
        st = self.state[k]
        st["route"] = self.route_of({"legs": legs})
        st["gave_up"] = set()
        st["leg"], st["pt"], st["crossing"], st["wait_from"], st["stop_until"] = 0, 0, False, None, None

    def remove(self, k, reason="", occluder=None, force=False):
        """Takes walker k off the street (through a door, onto a bus, into a car) once nobody sees it go (hidden(),
        unless force): until then it stands where it is. True when it is gone."""
        st = self.state[k]
        if not st["alive"]:
            return True
        if not force and self.hidden is not None:
            x, y = st["pos"]
            try:
                unseen = self.hidden(x, y, occluder)
            except Exception:  # noqa: BLE001 - when in doubt, let it go
                unseen = True
            if not unseen:
                st["leaving"], st["crossing"] = (reason, occluder), False
                return False
        st["alive"], st["crossing"] = False, False
        actor = self.actors[k]
        try:
            actor.destroy()
        except RuntimeError:
            pass
        if self.on_vanish is not None:
            self.on_vanish(k, actor, reason)
        return True

    def tick(self):
        """Every tick (the walkers' own controls go every 4th): what moves with a walker (pushed bicycles)."""
        if self.crossings is not None:
            self.crossings.tick()

    def on_road(self):
        own = [a for a, st in zip(self.actors, self.state) if st["alive"] and st["crossing"]]
        return own + (self.crossings.on_road() if self.crossings is not None else [])

    def _vehicles(self):
        out, self._ids = [], []
        skip = self.crossings.not_vehicles if self.crossings is not None else ()
        for v in self.world.get_actors().filter("vehicle.*"):
            if v.id in skip or parking.is_parked_actor(v.id):     # a bicycle pushed by a crossing walker, a parked car
                continue
            try:
                loc = v.get_location()
                sumo_v = self.velocities.get(v.id) if self.velocities else None
                vx, vy = sumo_v if sumo_v is not None else (lambda u: (u.x, u.y))(v.get_velocity())
            except RuntimeError:
                continue
            out.append((loc.x, loc.y, vx, vy))
            self._ids.append(v.id)
        return out

    def open_log(self, out):
        try:
            self._intents = open(Path(out) / "walker_intents.csv", "w", encoding="utf-8")
            self._intents.write("t;actor_id;cmd;kind\n")
        except OSError:
            self._intents = None
        if self.decider is not None:
            self.decider.open_log(out)
        if self.crossings is not None:
            self.crossings.open_log(out)

    def close(self):
        if self._intents is not None:
            self._intents.close()
            self._intents = None
        if self.decider is not None:
            self.decider.close()
        up = self.uprighted + (getattr(self.crossings, "uprighted", 0) if self.crossings is not None else 0)
        dead = sum(1 for st in self.state if st.get("dead")) + \
            (getattr(self.crossings, "replaced", 0) if self.crossings is not None else 0)
        if up or dead:
            self.log(f"crowd: walkers stood up again {up} times after tipping over (crowdpeds.upright); {dead} killed "
                     f"by vehicles (removed or replaced)")
        if self.detours:
            self.log(f"crowd: blocked walkers felt their way round {self.detours} times (crowdpeds._feel)")
        if self.crossings is not None:
            self.crossings.close()

    def _stand(self, k, actor, st, kind, send, face=None):
        carla = self.carla
        send(actor, carla.WalkerControl(speed=0.0))
        st["moved"] = None                  # standing on purpose: the stuck clock starts again when it walks
        st["feel_ref"] = None               # ... and so does _feel's
        if face is not None and st.get("face") != face:   # turn to face (a shop window, the road), once
            try:
                here = actor.get_location()
                # a walker spawned this tick reads (0, 0, 0) until the next snapshot: turned "there" it stood at the
                # world origin all trial (2026-12-02, Shibuya: all 9 bus-stop waiters, under the scramble box)
                if not (abs(here.x) < 1e-3 and abs(here.y) < 1e-3 and abs(here.z) < 1e-3):
                    actor.set_transform(carla.Transform(here, carla.Rotation(yaw=face)))
                    st["face"] = face
            except (RuntimeError, AttributeError):
                st["face"] = face
        st["cmd"] = 0.0
        if st["standing"] != kind:
            st["standing"] = kind
            if self.on_stand is not None:
                self.on_stand(k, actor, st, kind)

    def _round(self, st, pose, loc, tx, ty, t):
        """The way round the vehicle (pose) in st's way once it has stood there ROUND_AFTER_S, else None (wait)."""
        if abs(pose[3]) >= ROUND_MPS:
            st["blk_t"] = None
            return None
        if st.get("blk_t") is None:
            st["blk_t"] = t
        if t - st["blk_t"] < ROUND_AFTER_S:
            return None
        return round_way(loc.x, loc.y, tx, ty, pose)

    def _walking(self, k, actor, st):
        if st["standing"] is not None:
            st["standing"], st["face"] = None, None
            if self.on_walk is not None:
                self.on_walk(k, actor, st)

    def _check_stuck(self, k, actor, st, t, loc, after_s=12.0):
        """A walker told to walk that has not moved 0.5 m in after_s: one crowd_stuck event (a wall, a prop, a car)."""
        mx, my, mt = st.get("moved") or (loc.x, loc.y, t)
        if (loc.x - mx) ** 2 + (loc.y - my) ** 2 > 0.25:
            st["moved"], st["stuck"] = (loc.x, loc.y, t), False
        else:
            st["moved"] = (mx, my, mt)
            if t - mt > after_s and not st.get("stuck"):
                st["stuck"] = True
                self.events.append(("crowd_stuck", f"{actor.id} {st['tag']} at {loc.x:.1f}, {loc.y:.1f} for "
                                                   f"{t - mt:.0f} s"))
                # it cannot walk on (spawned in a wall, a knot it cannot leave): it leaves the street once nobody sees
                # it go (remove); the crowd's window plans another (before 2026-12-12 crowd walkers stayed, pushing
                # into a shop front for a whole twin_shibuya trial)
                self.remove(k, "stuck")

    def _follow(self, k, actor, st, t, send):
        """A group member: beside its leader (offset right/back in the leader's heading), at the leader's pace."""
        carla = self.carla
        li, right, back = st["follow"]
        if (st.get("plan") or {}).get("group"):        # the group's formation (walkerspace.FORMATION), squeezed
            rank = st.setdefault("rank", 1 + sum(1 for j, o in enumerate(self.state[:k])
                                                 if o.get("follow") and o["follow"][0] == li))
            lead_sq = self.state[li].get("squeeze", 0.0) if 0 <= li < len(self.state) else 0.0
            right, back = walkerspace.formation_offset(int(st["plan"]["group"]), rank, lead_sq,
                                                       bool(st["plan"].get("child")))
        if not 0 <= li < len(self.state) or li == k:      # no such leader: walks its own route
            st["follow"] = None
            return
        lead = self.state[li]
        if not lead["alive"]:
            self.remove(k, "with its group")
            return
        loc = self._where(actor, st)
        st["pos"] = (loc.x, loc.y)
        hx, hy = lead["heading"]
        lx, ly = lead["pos"]
        tx, ty = lx - hx * back - hy * right, ly - hy * back + hx * right
        dx, dy = tx - loc.x, ty - loc.y
        d = math.hypot(dx, dy)
        if d > 3.0:              # fallen behind (a post, a wall at its side place): on the leader's trail instead
            tx, ty = lx - hx * 1.0, ly - hy * 1.0
            dx, dy = tx - loc.x, ty - loc.y
            d = math.hypot(dx, dy)
        st["crossing"] = lead["crossing"]
        st["target"], st["tgt_road"] = lead.get("target"), lead.get("tgt_road")
        if lead["cmd"] <= 0.0 and d < 1.5:
            self._stand(k, actor, st, lead["standing"] or "group", send,
                        face=lead.get("face") if lead["standing"] == "stop" else None)
            return
        if d < 1e-3:
            dx, dy, d = hx, hy, 1.0
        hit = blocker(loc.x + 0.7 * dx / d, loc.y + 0.7 * dy / d, self.poses, margin=CAR_KEEP_M)
        if hit is not None and not blocked(loc.x, loc.y, self.poses, margin=0.0):
            way = self._round(st, hit, loc, loc.x + dx, loc.y + dy, t)
            if way is None:
                self._stand(k, actor, st, "blocked", send)     # a vehicle in the way: wait, as a walker on its own route
                return  # (2026-12-07, Salamanca: a member hurrying after its group at 2.5 m/s ran into a car and died)
            self._walking(k, actor, st)
            self._want(k, actor, st, way[0], way[1], min(lead.get("speed", 1.1), 1.1))
            return
        st["blk_t"] = None
        self._walking(k, actor, st)
        self._check_stuck(k, actor, st, t, loc)
        speed = min(2.2, max(0.0, lead["cmd"]) + 0.8 * d) if d > 0.3 else lead["cmd"]
        # a member that cannot reach its spot (a wall, a post, strangers beside the leader): the group walks in a line
        moving = math.hypot(*st.get("vel", (0.0, 0.0)))
        if d > 0.6 and moving < 0.25 and speed > 0.3:
            st["stall_t"] = st["stall_t"] if st.get("stall_t") is not None else t
            if t - st["stall_t"] > 1.0:
                lead["squeeze_until"] = t + 6.0
        else:
            st["stall_t"] = None
        self._want(k, actor, st, dx / d, dy / d, speed)

    def _want(self, k, actor, st, ex, ey, speed):
        """Walker k wants to walk (ex, ey) at speed: steered among the others in _steer (this step)."""
        self._wants.append((k, actor, ex, ey, float(speed)))

    STALL_S = 3.0          # no closer to its next kerb point for this long: that point is passed (walkerspace)
    STALL_NEAR_M = 4.0
    BLOCKED_S = 1.0        # told to walk but not moving for this long: something it cannot see is in the way
    MOVED_M = 0.3          # ... not moving: not this far from where it was
    FACADE_M = 0.6         # walkers keep their centre this far off the building footprints (RoadWall.wall): the twins'
    #                        facades stand out of their footprints (twin_salamanca 2026-12-19: walkers pressed against
    #                        a facade stood 0.59-0.83 m off its footprint, the kerb line beside it 0.45 m), and a walk
    #                        closer pushed the walker into the wall: it slid along it facing it, or stood there pushing
    FACADE_SIDE_M = 1.2    # a facade within this is the side a walker passes nobody on (walkerspace.avoid walls)
    KERB_SIDE_M = 1.0      # ... and the kerb within this: KERB_WALL_M of it is the road wall's, and what is left is no
    #                        room to pass a post in (2026-12-23 eindhoven_centre: walkers 0.7 m off the road went to
    #                        pass posts on the keep side, the road's; the road wall took that sidestep out, and they
    #                        crept to a stop beside the post until they were taken out)
    DOOR_M = 0.3           # a walk to a point this close to a building (a door) may go up to it
    CUT_M = 0.35           # the straight walk on to the next route point passing a building closer than this cuts its
    #                        corner: the walker goes on to the point it is at first (_cuts)
    KERB_WALL_M = 0.6      # walkers off a crossing keep their centre this far off CARLA's carriageway (RoadWall: a
    #                        walker on a corner's edge, 0.23 m from a passing car, 2026-12-13 twin_salamanca)
    FACADE_OUT = 0.35      # a walker closer to a facade leaves it with at most this share of its walk (_off_facade)
    ABREAST_M = 0.75       # between two friends side by side (walkerspace.FORMATION): _narrow
    SPAWN_WALL_M = 0.45    # nobody spawns closer to a building than this (_out_of_wall) ...
    SPAWN_WALL_IN_M = 1.6  # ... nor in one: moved out of it when that is at most this far, else onto its walk ...
    SPAWN_WALL_FAR_M = 6.0  # ... else out of it by at most this (else not spawned)
    PASSAGE_M = 6.0        # a place in a footprint is a passage's when the carriageway within this lies in one too
    HELD_R = 1.0           # walkers held (_feel) within this of one spot ...
    HELD_N = 2             # ... this many of them: something stands there that the crowd does not know (a bench,
    #                        an A-board, a facade standing out of its footprint): a body there for everyone from
    #                        then on, and route points within HELD_SKIP_M of it are given up
    HELD_BODY = 0.3
    HELD_SKIP_M = 1.2
    HALF_M = 0.92          # a walker actor's height over its feet (scramble.WALKER_HALF_M)
    EDGE_M, EDGE_KERB_M, EDGE_MPS = 0.6, 0.3, 1.0     # a step over a kerb's edge (_edge): how far, how high, how fast
    DETOUR_S = 1.0         # ... it then tries another way for this long
    DETOUR_DEG = (70.0, -70.0, 110.0, -110.0, 160.0)
    LOOK_S, LOOKS = 0.6, 20     # ... a way round found by looking (_look): this long, then it looks again, this often
    LOOK_MIN_M, BLIND_S = 0.15, 3.0     # ... while it gets this far on it; else fixed angles for this long
    DETOUR_TRIES = 3       # ... this many of them; then it turns back (_turn_back), once, else it stands and goes
    #                        once unseen (audit77 2026-12-13: walkers held 20 s in clumps at the same corners)
    ACROSS_M = 0.5         # a walk over a vehicle lane for more than this is a crossing (_across)
    TURN_BACK_M = 30.0     # the walk back: the route points it passed, this far at most, then it goes once unseen

    def _across(self, k, actor, st, t, loc, tx, ty, d, vehicles, send):
        """Whether walker k walks on to its walk's next point (tx, ty), d m away: when the straight walk there crosses
        one of CARLA's vehicle lanes (a junction's mouth, a side street between two kerbs, a cycle track) it waits at
        the kerb for a gap (and its light) as at a crossing, then crosses (crossing: no road wall, vehicles and bikes
        yield); one already on a vehicle lane walks on at once. audit77 2026-12-13: kerb walks led walkers through
        junctions and along the road, and the wall then held them at its edge (at an Eindhoven corner of cycle
        tracks a walker skipped route point after route point for 40 s)."""
        key = (st["leg"], st["pt"])
        if st.get("across_key") != key:
            st["across_key"], st["wait_from"] = key, None
            try:
                st["across"] = self.road.crossed((loc.x, loc.y), (tx, ty)) > self.ACROSS_M
                if st["across"] and self.road.on(loc.x, loc.y):
                    st["across"], st["crossing"] = False, True
            except Exception:  # noqa: BLE001 - a refinement: walked as before
                st["across"] = False
        if not st.get("across"):
            return True
        if st["wait_from"] is None:
            st["wait_from"] = t
        t_c = critical_gap(d, st["speed"], t - st["wait_from"])
        light = self.signals.may_cross((loc.x, loc.y), (tx, ty), need_s=d / max(0.5, st["speed"]) + 2.0) \
            if self.signals is not None else None
        if light is False or not gap_ok((loc.x, loc.y), (tx, ty), vehicles, t_c, False):
            self._stand(k, actor, st, "kerb", send)
            return False
        self.events.append(("crowd_crosses", f"{actor.id} across {d:.1f} m on its walk after "
                                             f"{t - st['wait_from']:.1f} s{' on its light' if light else ''}"))
        st["crossing"], st["across"], st["wait_from"] = True, False, None
        return True

    def _feel(self, st, ex, ey, sp, t):
        """The direction walker st walks in place of (ex, ey): its own, unless it is blocked (told to walk, CARLA
        moves it less than MOVED_M in BLOCKED_S: a facade's corner, a bench, an A-board, a parked bike: none of them
        in the avoidance), then it feels its way round: DETOUR_S at the next angle of DETOUR_DEG off its way, and the
        same angle again when it is blocked soon after one that worked (along a wall); when every angle failed it
        stands and leaves once nobody sees it (_steer: crowd_blocked). 2026-12-12, twin_salamanca:
        walkers walked into a bench, an A-board and a building's corner and stood there pushing for 20 s in view.
        By distance, not speed: a held walker's capsule jitters 2 cm a tick, 0.75 m/s by its velocity (2026-12-13
        lyon_night_rain: one was told to walk for 12 s on the spot and never felt blocked). Also blocked: sliding
        along what it presses into, and slow commands (_got_on, walls79 2026-12-21)."""
        x, y = st["pos"]
        last = st.get("feel_t")
        st["feel_t"] = t
        if last is None or t - last > 2.0 * self.BLOCKED_S:    # not steered here since (it stood): a fresh start
            st["feel_ref"], last = None, None
        det = st.get("detour")
        if det is not None:
            if math.hypot(x - det[2], y - det[3]) > self.MOVED_M:
                st["detour_ok"] = det[1]
            if t < det[0]:
                return _turn(ex, ey, det[1])
            stuck = len(det) > 4 and math.hypot(x - det[2], y - det[3]) < self.LOOK_MIN_M
            if stuck:       # a way that only looks free: at Shibuya's kerb one pushed 4 s on it, unmoved (2026-12-25)
                st["blind_until"], st["detour_ok"] = t + self.BLIND_S, None
            elif len(det) > 4 and st.get("look_n", 0) < self.LOOKS:    # found by looking: it looks again before it
                ang = self._look(st, ex, ey, det[1])                  # turns back into what held it
                if ang:
                    st["look_n"] = st.get("look_n", 0) + 1
                    st["detour"] = (t + self.LOOK_S, ang, x, y, True)
                    return _turn(ex, ey, ang)
            st["detour"], st["detour_end"] = None, t
            # that way it did not move either: the next way at once
            st["feel_ref"] = (x, y, t - self.BLOCKED_S if st.get("detour_ok") is None else t)
            st["feel_exp"] = (0.0, 0.0)
        ref = st.get("feel_ref")
        # the way its commands since ref would have taken it (the command of the step before, at that step's length)
        if ref is not None and last is not None and st.get("dir") is not None:
            ax, ay = st.get("feel_exp") or (0.0, 0.0)
            st["feel_exp"] = (ax + st["dir"][0] * st["cmd"] * (t - last), ay + st["dir"][1] * st["cmd"] * (t - last))
        slow = walkerspace.INTENT_MPS
        moved = math.hypot(x - ref[0], y - ref[1]) if ref is not None else 0.0
        why = slid(st, x, y, ref, self.MOVED_M, self.BLOCKED_S) if ref is not None and t - ref[2] >= self.BLOCKED_S \
            else "wait"
        if (why == "slide" or (why == "held" and st["cmd"] < 0.4)) and self._walker_ahead(st, x, y):
            why = None              # slowed by the walkers ahead: the avoidance's work, not a wall (Shibuya's crowd)
        if sp < slow or st["cmd"] < slow or ref is None or why is None:
            if ref is not None and moved > self.MOVED_M and \
                    t - (st.get("detour_end") or -1e9) > 4.0:      # walking freely again: the tries start afresh
                st["detour_i"], st["detour_ok"], st["detour_n"] = 0, None, 0
            st["feel_ref"], st["feel_exp"] = (x, y, t), (0.0, 0.0)
            return ex, ey
        if t - ref[2] < self.BLOCKED_S:
            return ex, ey
        if getattr(self, "world", None) is not None and self._edge(st, ex, ey, t):
            return ex, ey
        ok = st.get("detour_ok")
        st["detour_n"] = st.get("detour_n", 0) + 1
        if st["detour_n"] > 2 * self.DETOUR_TRIES:      # round and round, never free: no way on
            st["hopeless"] = True
            return ex, ey
        eyes = getattr(self, "world", None) is not None and t >= st.get("blind_until", -1e9)
        ang = self._look(st, ex, ey) if eyes else None
        if ang:
            st["detour"], st["detour_ok"], st["feel_ref"] = (t + self.LOOK_S, ang, x, y, True), None, None
            st["look_n"], st["squeeze_until"] = 0, t + 6.0
            self.detours += 1
            return _turn(ex, ey, ang)
        if ang is None and eyes and self._shut_in(st, ex, ey):       # it sees that there is no way on: no blind tries
            st["hopeless"] = True
            return ex, ey
        if ok is not None and t - (st.get("detour_end") or -1e9) < 3.0:
            ang = ok
        else:
            i = st.get("detour_i", 0)
            if i >= min(self.DETOUR_TRIES, len(self.DETOUR_DEG)):   # no way on: it turns back or stands (_steer)
                st["hopeless"] = True
                return ex, ey
            ang = self.DETOUR_DEG[i] * (-1.0 if self.keep_left else 1.0)
            st["detour_i"] = i + 1
        st["detour"], st["detour_ok"], st["feel_ref"] = (t + self.DETOUR_S, ang, x, y), None, None
        st["squeeze_until"] = t + 6.0      # its group falls in behind it (in its way beside it at a corner, a wall)
        self.detours += 1
        self._held_spot(st, ex, ey)
        return _turn(ex, ey, ang)

    def _look(self, st, ex, ey, side=0.0):
        """The smallest turn off (ex, ey) that is free where walker st stands (geo.free_turn), None without one."""
        from . import geo
        world, z = getattr(self, "world", None), st.get("z")
        if world is None or z is None or not hasattr(world, "cast_ray"):
            return None
        ground = geo.floor_under(world, *st["pos"], z - self.HALF_M)
        if ground is None:
            return None
        try:
            right = geo.bends_right(st["pos"], ex, ey, st["route"][st["leg"]][1][st["pt"]:])
        except (KeyError, IndexError, TypeError):
            right = None
        return geo.free_turn(world, *st["pos"], ex, ey, ground, not self.keep_left if right is None else right, side)

    def _shut_in(self, st, ex, ey):
        """Whether walker st sees something right in its way (with _look None: and no way round it)."""
        from . import geo
        world, z = getattr(self, "world", None), st.get("z")
        if world is None or z is None or not hasattr(world, "cast_ray"):
            return False
        try:
            return not geo.way_free(world, *st["pos"], ex, ey, z - self.HALF_M)
        except (AttributeError, RuntimeError):
            return False

    def _edge(self, st, ex, ey, t):
        """Whether what holds walker st on its way (ex, ey) is only a kerb's lip or something without a picture
        (geo.lip_between, geo.nothing_between): then it steps over it (_over_edge, from the next step on). A crossing's
        crowd does the same (scramble._lip); no detour gets round what runs along the whole kerb."""
        from . import geo
        world, z = self.world, st.get("z")
        if z is None or not hasattr(world, "cast_ray") or self._walker_ahead(st, *st["pos"]):
            return False
        p, half = st["pos"], self.HALF_M
        za = geo.floor_under(world, *p, z - half)
        to, zb = geo.step_to(world, *p, ex, ey, za, self.EDGE_M) if za is not None else (p, None)
        if za is None or zb is None or abs(za - zb) > self.EDGE_KERB_M or \
                not (geo.lip_between(world, p, to, za, zb) or geo.nothing_between(world, p, to, za, zb)):
            return False
        st["edge"] = {"t": t, "from": p, "to": to, "z": (z, zb + half + 0.02)}
        st["detour"], st["feel_ref"] = None, None
        return True

    def _over_edge(self, k, actor, st, t):
        """Walker k's step over an edge (_edge): without physics, at EDGE_MPS, then with it again."""
        carla, e = self.carla, st["edge"]
        L = math.hypot(e["to"][0] - e["from"][0], e["to"][1] - e["from"][1])
        q = min(1.0, max(0.0, t - e["t"]) * self.EDGE_MPS / max(L, 1e-6))
        x, y = (a + (b - a) * q for a, b in zip(e["from"], e["to"]))
        z = e["z"][0] + (e["z"][1] - e["z"][0]) * min(1.0, 2.0 * q)          # up first, then on
        if not e.get("off"):
            e["off"] = True
            actor.set_simulate_physics(False)
            self.events.append(("crowd_edge", f"{actor.id} {st['tag']} steps over a kerb's edge at {x:.1f}, {y:.1f}"))
        actor.set_transform(carla.Transform(carla.Location(x=x, y=y, z=z), actor.get_transform().rotation))
        st["pos"] = (x, y)
        if q >= 1.0:
            actor.set_simulate_physics(True)
            st["edge"] = st["feel_ref"] = None

    def _walker_ahead(self, st, x, y, reach=1.5):
        """Whether another walker (or a participant on foot) is within reach m ahead of walker st along its way."""
        d = st.get("dir")
        if not d:
            return False
        for o in self._others(crossings=True):
            if o[4] in walkerspace.THINGS:            # held spots and the scenery's props are obstacles like a wall
                continue
            ox, oy = o[0] - x, o[1] - y
            r = math.hypot(ox, oy)
            if 0.05 < r < reach and ox * d[0] + oy * d[1] > 0.3 * r:
                return True
        return False

    def _turn_back(self, k, actor, st):
        """Walker k found no way on (_feel): it turns back, once, along the route points it passed (TURN_BACK_M at
        most; 3 m back the way it came when it passed none), then goes once nobody sees it. True when it turned. A
        group member stays with its leader."""
        if st.get("turned") or st["follow"] is not None:
            return False
        back, x, y, walked = [], st["pos"][0], st["pos"][1], 0.0
        for li in range(min(st["leg"], len(st["route"]) - 1), -1, -1):
            kind, pts, _w, _m = st["route"][li]
            if kind == "cross":                  # not back across a road
                break
            if kind not in ("walk", "stop"):
                continue
            n = st["pt"] if li == st["leg"] else len(pts)
            for j in range(n - 1, -1, -1):
                if (li, j) in st.get("gave_up", ()):
                    # one it gave up, never reached: back to it it walked into the same wall (twin_salamanca
                    # 2026-12-16, 8089: in a pocket of the facade 11 s more after turning back)
                    continue
                px, py = pts[j]
                walked += math.hypot(px - x, py - y)
                if walked > self.TURN_BACK_M:
                    break
                back.append((px, py))
                x, y = px, py
            if walked > self.TURN_BACK_M:
                break
        if not back:
            hx, hy = st["heading"]
            back = [(st["pos"][0] - 3.0 * hx, st["pos"][1] - 3.0 * hy)]
        st["route"] = [("walk", back, 0.0, False), ("vanish", [], None, "turned")]
        st["gave_up"] = set()
        st["leg"], st["pt"], st["crossing"], st["best"] = 0, 0, False, None
        st["turned"], st["hopeless"], st["detour"], st["detour_i"], st["detour_n"] = True, False, None, 0, 0
        st["feel_ref"], st["detour_ok"] = None, None
        self.events.append(("crowd_turns", f"{actor.id} {st['tag']} found no way on at {st['pos'][0]:.1f}, "
                                           f"{st['pos'][1]:.1f}: turns back"))
        return True

    def _held_spot(self, st, ex, ey):
        """Remembers where walker st was held (just ahead of it, where whatever holds it stands); a spot HELD_N walkers
        were held at becomes a body every walker steers round (_others) and route points near it are given up."""
        x, y = st["pos"][0] + 0.4 * ex, st["pos"][1] + 0.4 * ey
        for sp in self.held_spots:
            if math.hypot(sp[0] - x, sp[1] - y) < self.HELD_R:
                if id(st) not in sp[2]:
                    sp[2].add(id(st))
                    if len(sp[2]) == self.HELD_N:
                        self.events.append(("crowd_held_spot", f"{len(sp[2])} walkers held at {sp[0]:.1f}, "
                                                               f"{sp[1]:.1f}: everyone keeps off it from now on"))
                return
        self.held_spots.append([x, y, {id(st)}])

    def _known_spots(self):
        return [(sp[0], sp[1]) for sp in self.held_spots if len(sp[2]) >= self.HELD_N]

    def _near_spot(self, x, y):
        """Whether a route point at x, y is to be given up: near a spot that held walkers (_held_spot), or on a
        piece of the scenery (scenery_props: within PROP_SKIP_M of its edge)."""
        if any(math.hypot(sx - x, sy - y) < self.HELD_SKIP_M for sx, sy in self._known_spots()):
            return True
        return bool(getattr(self, "props", None)) and any(math.hypot(px - x, py - y) < r + self.PROP_SKIP_M
                                                          for px, py, r in self._props_near([(x, y)], 1.5))

    PROP_CELL_M = 4.0
    PROP_NEAR_M = 4.0      # the scenery's props within this of a walker are bodies in its avoidance (_others)
    PROP_SKIP_M = 0.4      # a route point this close to a prop's edge is given up (_near_spot)

    def set_props(self, discs):
        """The scenery's props (scenery_props' [(x, y, r)]) the crowd walks round."""
        g = self.PROP_CELL_M
        self.props = {}
        for d in discs or ():
            self.props.setdefault((int(d[0] // g), int(d[1] // g)), []).append(tuple(d))

    def _props_near(self, pts, reach):
        """[(x, y, r)] of the props within reach (plus the cell) of any of the points pts [(x, y)]."""
        if not self.props:
            return []
        g = self.PROP_CELL_M
        k = int(math.ceil(reach / g))
        cells = {(int(x // g) + i, int(y // g) + j) for x, y in pts for i in range(-k, k + 1) for j in range(-k, k + 1)}
        return [d for c in cells for d in self.props.get(c, ())]

    def _passed(self, st, kind, pts, loc, d, t):
        """Whether a walker should give up its next route point: it got no closer for STALL_S within STALL_NEAR_M
        of it (another walker stands on it, a post, a facade: 2026-12-12, four walkers of two groups pushed into a
        shop front at a kerb end for the whole twin_shibuya trial), or it went past it (the point is behind it and
        the one after nearer). Never a crossing's far kerb, nor a stop's spot."""
        if self._stalled(st, kind, pts, d, t):
            return "stall"
        if kind == "cross" or (kind == "stop" and st["pt"] >= len(pts) - 1):
            return False
        if st["pt"] + 1 < len(pts):
            nx, ny = pts[st["pt"] + 1]
            if math.hypot(nx - loc.x, ny - loc.y) < d and d < 2.5:
                ax, ay = pts[st["pt"]]
                vx, vy = nx - ax, ny - ay          # the point lies behind it along the way to the next one
                if (loc.x - ax) * vx + (loc.y - ay) * vy > 0:
                    return "past"
        return False

    def _stalled(self, st, kind, pts, d, t):
        """_passed's first rule: walker st got no closer to its next route point (d m away) for STALL_S within
        STALL_NEAR_M of it (or 2 x STALL_S farther): given up (crowd_skip; never walked back to). Never a crossing's
        far kerb, nor a stop's spot."""
        if kind == "cross" or (kind == "stop" and st["pt"] >= len(pts) - 1):
            return False
        best = st.get("best")
        if best is None or best[2] != (st["leg"], st["pt"]) or d < best[0] - 0.3:
            st["best"] = (d, t, (st["leg"], st["pt"]))
            best = st["best"]
        if (d < self.STALL_NEAR_M and t - best[1] > self.STALL_S) or t - best[1] > 2 * self.STALL_S:
            self.events.append(("crowd_skip", f"{self.actors[self.state.index(st)].id} gave up a route point "
                                              f"{d:.1f} m away after {t - best[1]:.0f} s"))
            st.setdefault("gave_up", set()).add((st["leg"], st["pt"]))      # never walked back to (_turn_back)
            return True
        return False

    def _cuts(self, st, kind, pts, loc):
        """Whether the straight walk from where walker st is (loc) on to the point after its next one passes a
        building closer than CUT_M (the building wall's footprints): a walker counting the corner point of a walk
        round a block as reached 0.8 m before it cut the corner and pressed into the building (twin_salamanca
        2026-12-19: three walkers 3-6 s at one corner, the next kerb point 0.1 m off the line past the corner).
        Never when it stands in a footprint (an arcade) or the point after is at a building (a door)."""
        if self.walls is None or kind == "cross":
            return False
        nxt = None
        if st["pt"] + 1 < len(pts):
            nxt = pts[st["pt"] + 1]
        elif st["leg"] + 1 < len(st["route"]):
            k2, p2, _w, _m = st["route"][st["leg"] + 1]
            if k2 in ("walk", "stop") and p2:
                nxt = p2[0]
        if nxt is None:
            return False
        L = math.hypot(nxt[0] - loc.x, nxt[1] - loc.y)
        if L < 0.8:
            return False
        n = max(2, int(L / 0.25))
        line = [(loc.x + (nxt[0] - loc.x) * j / n, loc.y + (nxt[1] - loc.y) * j / n) for j in range(n + 1)]
        try:
            dist = self.walls.distance(line)[:, 0]
        except Exception:  # noqa: BLE001 - a refinement: walked on as before
            return False
        if dist[0] <= 1e-9 or dist[-1] < self.DOOR_M:
            return False
        return bool((dist[1:-1] < self.CUT_M).any())

    def _participant_xy(self):
        """[(x, y, vx, vy)] of the participants on foot now."""
        out = []
        for a in self.participants or ():
            try:
                loc, v = a.get_location(), a.get_velocity()
            except (RuntimeError, AttributeError):
                continue
            out.append((loc.x, loc.y, v.x, v.y))
        return out

    def _others(self, crossings=True):
        """[(x, y, vx, vy, group, radius)] of every walker on the street: the crowd's, its crossing crowds' and the
        participants on foot (a wide body: PARTICIPANT_RADIUS)."""
        out = [(st["pos"][0], st["pos"][1], st["vel"][0], st["vel"][1], self._gid(k, st), st["radius"])
               for k, st in enumerate(self.state) if st["alive"]]
        out += [(x, y, vx, vy, -2, self.PARTICIPANT_RADIUS) for x, y, vx, vy in self._participant_xy()]
        out += [(x, y, 0.0, 0.0, -3, self.HELD_BODY) for x, y in self._known_spots()]
        if self.props:          # the scenery's furniture, posts and trunks near the walkers: standing bodies
            out += [(x, y, 0.0, 0.0, -4, r) for x, y, r in
                    self._props_near([st["pos"] for st in self.state if st["alive"]], self.PROP_NEAR_M)]
        if not crossings:
            return out
        cc = self.crossings
        if cc is not None:
            for p in cc.model.peds:
                if p.state != "gone":
                    g = (p.lead.i if p.lead is not None else (p.i if cc.model.members.get(p.i) else -1))
                    out.append((p.pos[0], p.pos[1], p.vel[0], p.vel[1], 100000 + g if g >= 0 else -1, 0.25))
        return out

    def _steer(self, t, send):
        """The step's wanted walks (_want), steered among all walkers (walkerspace.avoid: personal space,
        anticipation, keep side, following), smoothed (walkerspace.smooth: turn rate, acceleration), sent."""
        carla = self.carla
        dt = 0.08 if self._step_t is None else max(1e-3, t - self._step_t)
        for st in self.state:                     # velocities from the positions (CARLA reads a walk's command)
            if st["alive"]:
                prev = st.get("pos_prev")
                if prev is not None:
                    v = ((st["pos"][0] - prev[0]) / dt, (st["pos"][1] - prev[1]) / dt)
                    st["vel"] = v if math.hypot(*v) < 6.0 else (0.0, 0.0)
                st["pos_prev"] = st["pos"]
        self._step_t = t
        self._leaders = {st["follow"][0] for st in self.state if st["alive"] and st["follow"] is not None}
        wants, self._wants = self._wants, []
        wants = [(k, a, *self._feel(self.state[k], ex, ey, sp, t), sp) for k, a, ex, ey, sp in wants]
        for k, a, *_ in wants:
            if self.state[k].get("hopeless") and self.state[k]["alive"] and self._turn_back(k, a, self.state[k]):
                continue
            if self.state[k].get("hopeless") and self.state[k]["alive"] and self.state[k].get("leaving") is None:
                self.events.append(("crowd_blocked", f"{a.id} {self.state[k]['tag']} found no way on at "
                                                     f"{self.state[k]['pos'][0]:.1f}, {self.state[k]['pos'][1]:.1f}: "
                                                     f"stands, leaves once unseen"))
                self._stand(k, a, self.state[k], "blocked", send)
                self.remove(k, "blocked")
        wants = [w for w in wants if not self.state[w[0]].get("hopeless")]
        if wants:
            others = self._others()
            wants = self._round_things(wants, others, t)
            reqs = [(self.state[k]["pos"][0], self.state[k]["pos"][1], ex, ey, sp, self._gid(k, self.state[k]),
                     self.state[k]["radius"], None) for k, _a, ex, ey, sp in wants]
            sides, free = self._facades(wants)
            try:
                out = walkerspace.avoid(reqs, others, keep_left=self.keep_left, walls=sides)
            except Exception:  # noqa: BLE001 - numpy missing or a bad value: walked as wanted
                out = [((ex, ey), sp) for _k, _a, ex, ey, sp in wants]
            out = self._off_facade(out, wants, free)
            if self.road is not None:     # off the carriageway unless crossing (walkerspace.RoadWall)
                try:
                    out = self.road.wall(out, [self.state[k]["pos"] for k, *_ in wants],
                                         [self._wall_free(self.state[k]) for k, *_ in wants],
                                         margin=self.KERB_WALL_M, others=walkerspace.people(others))
                except Exception:  # noqa: BLE001 - a refinement: never stop the crowd for it
                    pass
            if self.walls is not None and free is not None:   # nor into a facade: turned along it (RoadWall.wall)
                try:
                    out = self.walls.wall(out, [self.state[k]["pos"] for k, *_ in wants], free,
                                          margin=self.FACADE_M, others=walkerspace.people(others))
                except Exception:  # noqa: BLE001 - a refinement: never stop the crowd for it
                    pass
            for (k, actor, ex, ey, sp), ((dx, dy), speed) in zip(wants, out):
                st = self.state[k]
                if sp > 0.3 and st["follow"] is None and (st.get("plan") or {}).get("group"):
                    q = 1.0 if t < st.get("squeeze_until", -1.0) or self._narrow(*st["pos"]) else walkerspace.crowding(
                        st["pos"][0], st["pos"][1], ex, ey, others, self._gid(k, st))
                    st["squeeze"] += (q - st["squeeze"]) * min(1.0, dt / walkerspace.SQUEEZE_S)
                (dx, dy), speed = walkerspace.smooth(st.get("dir"), st["cmd"], (dx, dy), speed, dt)
                st["dir"], st["heading"], st["cmd"] = (dx, dy), (dx, dy), speed
                try:
                    send(actor, carla.WalkerControl(direction=carla.Vector3D(dx, dy, 0.0), speed=speed))
                except RuntimeError:
                    pass
        if self._intents is not None and t - self._intent_t >= 0.5:
            self._intent_t = t
            w = self._intents
            for actor, st in zip(self.actors, self.state):
                if st["alive"]:
                    w.write(f"{t:.2f};{actor.id};{max(0.0, st['cmd']):.2f};crowd\n")
            cc = self.crossings
            if cc is not None:
                for aid, sp in (getattr(cc, "last_cmds", None) or {}).items():
                    w.write(f"{t:.2f};{aid};{sp:.2f};crossing\n")

    def _round_things(self, wants, others, t):
        """The wanted walks of _steer turned round the standing things in their way (walkerspace.round_things), kept
        off the carriageway and the buildings as _steer keeps them. One feeling its way (_feel) goes on doing so."""
        things = [(o[0], o[1], o[5]) for o in others if o[4] in walkerspace.THINGS]
        if not things:
            return wants
        try:
            st_ = [self.state[k] for k, *_ in wants]
            limits = []
            if self.road is not None:
                limits.append((self.road.distance, self.KERB_WALL_M, [self._wall_free(st) for st in st_]))
            if self.walls is not None:
                limits.append((self.walls.distance, self.FACADE_M, None))
            walks = []
            for (k, _a, ex, ey, _sp), st in zip(wants, st_):
                tg = st.get("target") if st["follow"] is None else None
                side, when = st.get("round") or (0, -1e9)
                walks.append((*st["pos"], ex, ey, math.dist(tg, st["pos"]) if tg is not None else 2.0,
                              side if t - when < 2.0 else 0))
            res = walkerspace.round_things(walks, things, limits, self.keep_left)
        except Exception:  # noqa: BLE001 - a refinement: walked as wanted
            return wants
        out = []
        for w, st, (dx, dy, side) in zip(wants, st_, res):
            if st.get("detour") is None and (dx, dy) != (w[2], w[3]):
                st["round"] = (side, t)
                w = (w[0], w[1], dx, dy, w[4])
            out.append(w)
        return out

    def _facades(self, wants):
        """(sides, free) for the wanted walks of _steer: per walker the unit way to a facade within FACADE_SIDE_M or,
        nearer to its wall, the carriageway within KERB_SIDE_M (walkerspace.avoid passes nobody on that side), or
        None; and whether it may walk up to a building (inside a footprint already: an arcade, a passage, a doorway;
        or bound for a point at one: a door), None without the building wall."""
        if not wants:
            return None, None
        pos = [self.state[k]["pos"] for k, *_ in wants]
        kerb = [None] * len(wants)
        if getattr(self, "road", None) is not None:
            try:
                kerb = [None if d <= 1e-9 or d >= self.KERB_SIDE_M or self._wall_free(self.state[w[0]])
                        else (float(d) - self.KERB_WALL_M, -float(nx), -float(ny))
                        for w, (d, nx, ny) in zip(wants, self.road.distance(pos))]
            except Exception:  # noqa: BLE001 - a refinement: the crowd as before
                pass
        sides = [None if e is None else e[1:] for e in kerb]
        if self.walls is None:
            return sides, None
        try:
            dist = self.walls.distance(pos)
            tg = [self.state[k].get("target") or self.state[k]["pos"] for k, *_ in wants]
            dt = self.walls.distance(tg)
        except Exception:  # noqa: BLE001 - a refinement: the crowd as before
            return sides, None
        free = []
        for i, ((d, nx, ny), (td, _tx, _ty), p, q) in enumerate(zip(dist, dt, pos, tg)):
            inside = d <= 1e-9
            if not inside and d < self.FACADE_SIDE_M and (kerb[i] is None or d - self.FACADE_M <= kerb[i][0]):
                sides[i] = (-float(nx), -float(ny))
            free.append(bool(inside or (td < self.DOOR_M and math.hypot(q[0] - p[0], q[1] - p[1]) < 3.0)))
        return sides, free

    def _off_facade(self, out, wants, free):
        """The walks of _steer with those along a facade closer than FACADE_M drawn away from it, to the middle of
        the pavement at most: RoadWall.wall only keeps a walker from coming closer, so one whose way lay against the
        houses brushed them all along the street until a doorstep or a facade's corner held it (delft_canal
        2026-12-23: 20 s at 0.18 m off, on 1.6 m of pavement, then on the spot)."""
        if self.walls is None or free is None:
            return out
        try:
            pos = [self.state[k]["pos"] for k, *_ in wants]
            dw = self.walls.distance(pos)
            dr = self.road.distance(pos)[:, 0] if self.road is not None else None
        except Exception:  # noqa: BLE001 - a refinement: walked as before
            return out
        skip = [free[i] or self._wall_free(self.state[w[0]]) for i, w in enumerate(wants)]
        return walkerspace.off_facade(out, dw, dr, skip, self.FACADE_M, self.FACADE_OUT)

    @staticmethod
    def _wall_free(st):
        """Whether walker st may walk onto the vehicle lanes: crossing, or in its last 4 m to a point on or by one of
        them (a car's door, a stop at the road's edge)."""
        if st["crossing"]:
            return True
        tg = st.get("target")
        return bool(st.get("tgt_road")) and tg is not None and math.hypot(tg[0] - st["pos"][0],
                                                                          tg[1] - st["pos"][1]) < 4.0

    def _dead(self, k, actor, st):
        """Walker k was killed by a vehicle: it goes once nobody sees it go. Logged once, not on every tick it waits
        (a dead walker in a camera's view logged 2,644 crowd_dead lines in one replay trial, 2026-12-04)."""
        if not st.get("dead"):
            st["dead"] = True
            self.events.append(("crowd_dead", f"{actor.id} {st['tag']} killed by a vehicle: removed once unseen"))
        self.remove(k, "dead")

    def _kills(self, t):
        """Walkers CARLA killed (scramble.kill_suspects: its own rule; CARLA 1.0 answers a dead walker's controls
        Success, so dead_ids never had them): a suspect out of sight is dead at once, one in view once it stands
        still for DEAD_STILL_S told to walk; moving, it was missed. The dead join dead_ids (removed once unseen)."""
        from .scramble import DEAD_MOVE_MPS, DEAD_STILL_MPS, DEAD_STILL_S, PIN_MPS, kill_suspects
        last = getattr(self, "_kill_t", None)
        self._kill_t = t
        sus, still = self.__dict__.setdefault("_suspect", {}), self.__dict__.setdefault("_still", {})
        wants = {w[0]: w[4] for w in (getattr(self, "_wants", None) or ())}
        pos = {k: st["pos"] for k, st in enumerate(self.state) if st["alive"] and st.get("pos") is not None}
        for k, (vid, d, sp) in kill_suspects(pos, self.poses, (t - last) if last is not None else 0.05).items():
            sus.setdefault(k, (t, vid, d, sp))
        for k in list(sus):
            st, actor = self.state[k], self.actors[k]
            aid = getattr(actor, "id", None)
            if not st["alive"] or aid is None or aid in self.dead_ids:
                sus.pop(k, None)
                still.pop(k, None)
                continue
            x, y = st["pos"]
            try:
                dead = self.hidden is not None and bool(self.hidden(x, y, None))
            except Exception:  # noqa: BLE001 - not known: by its stillness below
                dead = False
            if not dead:
                try:
                    v = actor.get_velocity()
                    moving = math.hypot(v.x, v.y)
                except (RuntimeError, AttributeError):
                    continue
                if moving > DEAD_MOVE_MPS:
                    sus.pop(k, None)
                    still.pop(k, None)
                    continue
                if moving < DEAD_STILL_MPS and wants.get(k, 0.0) >= PIN_MPS:
                    dead = t - still.setdefault(k, t) >= DEAD_STILL_S
                else:
                    still.pop(k, None)
            if dead:
                t0, vid, d, sp = sus.pop(k)
                still.pop(k, None)
                self.dead_ids.add(aid)
                self.events.append(("crowd_killed", f"{aid} {st['tag']} at {x:.1f}, {y:.1f}: vehicle {vid} passed "
                                                    f"{d:.2f} m from it at {sp:.1f} m/s at {t0:.1f} s"))

    def step(self, t):
        carla = self.carla
        send = self.send or (lambda actor, ctl: actor.apply_control(ctl))
        vehicles = None
        if self.poses is not None:
            self._kills(t)
        self._wants = []
        for k, (actor, st) in enumerate(zip(self.actors, self.state)):
            if not st["alive"]:
                continue
            try:
                if getattr(actor, "id", None) in self.dead_ids:   # killed by a vehicle (its death animation): it goes
                    self._dead(k, actor, st)                        # once nobody sees it go (remove waits for that)
                    continue
                get_tf = getattr(actor, "get_transform", None)
                fix = upright(get_tf(), self._z, k) if get_tf is not None else None
                if fix is not None:              # tipped over: stood up again at once (see upright)
                    last, n_re = st.get("upr") or (None, 0)
                    n_re = n_re + 1 if last is not None and t - last < DEAD_RETIP_S else 0
                    st["upr"] = (t, n_re)
                    if n_re >= 2:                # it does not stay up: killed by a vehicle; it goes once unseen
                        self._dead(k, actor, st)
                        continue
                    actor.set_transform(carla.Transform(carla.Location(x=fix[0], y=fix[1], z=fix[2]),
                                                        carla.Rotation(yaw=fix[3])))
                    self.uprighted += 1
                if st.get("leaving") is not None:      # waits, standing, until it can go unseen
                    self._stand(k, actor, st, "leaving", send)
                    self.remove(k, *st["leaving"])
                    continue
                if st.get("edge"):
                    self._over_edge(k, actor, st, t)
                    continue
                if st["follow"] is not None:
                    self._follow(k, actor, st, t, send)
                    continue
                if st["leg"] >= len(st["route"]):
                    self._stand(k, actor, st, "end", send)
                    continue
                kind, pts, width, marked = st["route"][st["leg"]]
                if kind == "vanish":
                    self.remove(k, marked, width)
                    continue
                if kind == "wait":
                    if st["released"]:
                        st["released"] = False
                        st["leg"], st["pt"] = st["leg"] + 1, 0
                    else:
                        self._stand(k, actor, st, "wait", send)
                    continue
                loc = self._where(actor, st)
                st["pos"] = (loc.x, loc.y)
                if kind == "stop" and st["pt"] >= len(pts):
                    if st["stop_until"] is None:
                        st["stop_until"] = t + width
                    if t < st["stop_until"]:
                        self._stand(k, actor, st, "stop", send, face=marked)
                        continue
                    st["stop_until"], st["face"] = None, None
                    st["leg"], st["pt"] = st["leg"] + 1, 0
                    continue
                if kind != "stop" and st["pt"] >= len(pts):
                    # an empty leg: every kerb point of a walk along a side was moved off the vehicle lanes
                    # (kerb_off), and twin_shibuya crashed 2 s in on pts[0] (2026-12-15)
                    st["leg"], st["pt"], st["crossing"] = st["leg"] + 1, 0, False
                    continue
                if t < st["back_until"]:          # a step back from the kerb (reactions.py)
                    hx, hy = st["heading"]
                    send(actor, carla.WalkerControl(direction=carla.Vector3D(-hx, -hy, 0.0), speed=0.8))
                    continue
                if kind == "cross" and st["pt"] == 0:
                    # at the kerb: wait for a gap
                    if st["wait_from"] is None:
                        st["wait_from"] = t
                    if st["phone"] and t < st["next_check"]:     # looking at the phone, not at the road
                        self._stand(k, actor, st, "kerb", send)
                        continue
                    if vehicles is None:
                        vehicles = self._vehicles()
                    t_c = critical_gap(width, st["speed"], t - st["wait_from"])
                    light = self.signals.may_cross(pts[0], pts[1], need_s=width / max(0.5, st["speed"]) + 2.0) \
                        if self.signals is not None else None
                    if light is False or not (gap_ok(pts[0], pts[1], vehicles, t_c, marked) if self.decider is None
                                              else self.decider.decide(actor.id, t, pts[0], pts[1], t_c, vehicles,
                                                                       self._ids, marked)):
                        if st["phone"]:
                            st["next_check"] = t + self.PHONE_RECHECK_S
                        self._stand(k, actor, st, "kerb", send)
                        continue
                    seen = self.decider.last if self.decider is not None else {}
                    self.events.append(("crowd_crosses", f"{actor.id} {'marked' if marked else 'mid-block'} "
                                        f"{width:.1f} m after {t - st['wait_from']:.1f} s"
                                        f"{' on its light' if light else ''}"
                                        f"{' (phone)' if st['phone'] else ''}" + (
                                            f"; believed gap {_fmt(seen.get('believed_gap'))} s, true "
                                            f"{_fmt(seen.get('true_gap'))} s, {seen.get('looks', 0)} looks"
                                            if seen else "")))
                    st["pt"], st["crossing"], st["wait_from"] = 1, True, None
                tx, ty = pts[st["pt"]]
                dx, dy = tx - loc.x, ty - loc.y
                d = math.hypot(dx, dy)
                reach = d < 0.8 or (kind not in ("cross", "stop") and (self.held_spots or self.props)
                                    and self._near_spot(tx, ty))
                gone = False if reach else self._passed(st, kind, pts, loc, d, t)
                if (reach or gone == "past") and d > 0.3 and self._cuts(st, kind, pts, loc):
                    # on to this point first: the way on from here cuts a building's corner (unless it stalls)
                    reach, gone = False, self._stalled(st, kind, pts, d, t)
                if reach or gone:
                    st["pt"] += 1
                    st["best"] = None
                    if kind == "walk":            # a walk across a road (_across) is over at its point
                        st["crossing"] = False
                    if st["pt"] >= len(pts) and kind != "stop":
                        st["leg"], st["pt"], st["crossing"] = st["leg"] + 1, 0, False
                    continue
                if kind == "walk" and not st["crossing"] and self.road is not None:
                    if vehicles is None:
                        vehicles = self._vehicles()
                    if not self._across(k, actor, st, t, loc, tx, ty, d, vehicles, send):
                        continue
                if self.road is not None and st.get("target") != (tx, ty):
                    st["target"] = (tx, ty)          # going onto a lane on purpose (a car's door): no wall (_steer)
                    try:
                        st["tgt_road"] = self.road.on(tx, ty, 1.0)
                    except Exception:  # noqa: BLE001
                        st["tgt_road"] = False
                hit = blocker(loc.x + 0.7 * dx / d, loc.y + 0.7 * dy / d, self.poses, margin=CAR_KEEP_M)
                if hit is not None and not blocked(loc.x, loc.y, self.poses, margin=0.0):
                    way = self._round(st, hit, loc, tx, ty, t)
                    if way is None:
                        self._stand(k, actor, st, "blocked", send)     # a vehicle in the way: wait for it ...
                        continue
                    self._walking(k, actor, st)                       # ... or round it, if it stands
                    self._want(k, actor, st, way[0], way[1], min(st["speed"], 1.1))
                    continue
                st["blk_t"] = None
                # (a vehicle that drove onto the walker: it walks on out of it, not stand inside it: Tokyo clip, a
                # walker stood inside a bus for 2.6 s)
                self._walking(k, actor, st)
                self._check_stuck(k, actor, st, t, loc)
                speed = st["speed"] * (st["hurry"] if t < st["hurry_until"] else 1.0)
                if d < 1.5 and kind == "stop" or (st["pt"] >= len(pts) - 1 and st["leg"] >= len(st["route"]) - 1):
                    speed = min(speed, 0.3 + 0.7 * d)      # slowing down into a stop, not braking at it
                self._want(k, actor, st, dx / d, dy / d, speed)
            except RuntimeError:
                pass
        self._steer(t, send)
        if self.crossings is not None:          # the crossing crowds, with the same batch and the same eyes
            cc = self.crossings
            cc.send, cc.hidden, cc.poses, cc.dead_ids = send, self.hidden, self.poses, self.dead_ids
            cc.model.extra_others = self._others(crossings=False)
            cc.step(t)
            self.events.extend(cc.events)
            cc.events.clear()


def _fmt(x):
    return "-" if x is None else f"{x:.1f}"


UPRIGHT_DEG = 8.0       # a walker tipped further than this is stood up again (upright)
CAR_KEEP_M = 0.9        # walkers keep this far off a vehicle's side (CARLA 1.0 kills a walker a moving car comes
                        # within its capsule + 50 cm of: scramble.CAR_KEEP_M)
ROUND_AFTER_S = 1.5     # a walker kept this long by a standing vehicle in its way walks round it (round_way) ...
ROUND_MPS = 0.3         # ... a vehicle slower than this (one still moving is waited for)
DEAD_RETIP_S = 3.0      # tipped over again this soon after being stood up, twice: dead (killed by a car), removed


def upright(tf, zmem, key, limit=UPRIGHT_DEG):
    """(x, y, z, yaw) to stand a walker up again when its actor tipped over (pitch or roll beyond limit), else None
    (and its height is remembered in zmem[key]). CARLA 1.0's walker capsules tip over when pushed (people pressing
    in a waiting crowd, a pushed bicycle, a car): 104 of 463 walkers lay flat on the road in the Shibuya scramble
    clip (2026-11-29). Turning walkers by teleport had hidden it, as every teleport set them upright."""
    r = tf.rotation
    if abs(r.pitch) <= limit and abs(r.roll) <= limit:
        zmem[key] = tf.location.z
        return None
    return tf.location.x, tf.location.y, zmem.get(key, tf.location.z + 0.5), r.yaw


def blocker(x, y, poses, margin=0.3):
    """The pose (x, y, yaw, speed, half length, half width) of the SUMO vehicle whose box grown by margin holds (x, y),
    or None (blocked)."""
    for pose in (poses or {}).values():
        vx, vy, yaw, _sp, hl, hw = pose[:6]
        if (x - vx) ** 2 + (y - vy) ** 2 > (hl + margin + 1.0) ** 2:
            continue
        c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        f, l = (x - vx) * c + (y - vy) * s, -(x - vx) * s + (y - vy) * c
        if abs(f) <= hl + margin and abs(l) <= hw + margin:
            return pose
    return None


def round_way(px, py, tx, ty, pose, margin=CAR_KEEP_M):
    """(dx, dy): the way round a standing vehicle (pose as blocker's) from (px, py) towards (tx, ty): to the corner
    point beyond whichever end of it gives the shorter walk, on the walker's side of it, margin + 0.4 m off its side.
    A walker crossing in front of a car that stood for it walks round it instead of waiting for it (it waits for
    them: twin_shibuya 2026-12-13, a car stopped on Shibuya's east crossing for a walker crossing on red and stood
    there 80 s, the crowd walkers in front of it waiting for it to go)."""
    vx, vy, yaw, _sp, hl, hw = pose[:6]
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    side = 1.0 if -(px - vx) * s + (py - vy) * c >= 0.0 else -1.0
    off = side * (hw + margin + 0.4)
    best = None
    for sg in (1.0, -1.0):
        ex = vx + sg * c * (hl + margin + 0.6) - s * off
        ey = vy + sg * s * (hl + margin + 0.6) + c * off
        cost = math.hypot(ex - px, ey - py) + math.hypot(tx - ex, ty - ey)
        if best is None or cost < best[0]:
            best = (cost, ex, ey)
    dx, dy = best[1] - px, best[2] - py
    n = math.hypot(dx, dy)
    if n < 0.3:                  # at the corner point: on towards the goal
        dx, dy = tx - px, ty - py
        n = math.hypot(dx, dy) or 1.0
    return dx / n, dy / n


def blocked(x, y, poses, margin=0.3):
    """Whether (x, y) lies within a SUMO vehicle's box (poses: the bridge's {id: (x, y, yaw, speed, half length,
    half width)}) grown by margin: a walker on the road does not walk into a car standing on its crossing."""
    for vx, vy, yaw, _sp, hl, hw in (poses or {}).values():
        if (x - vx) ** 2 + (y - vy) ** 2 > (hl + margin + 1.0) ** 2:
            continue
        c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        f, l = (x - vx) * c + (y - vy) * s, -(x - vx) * s + (y - vy) * c
        if abs(f) <= hl + margin and abs(l) <= hw + margin:
            return True
    return False


def make_crowd(world, geo, tc, mdir, centres, night, duration_s, log=_log, parts=None, on_foot=()):
    """The trial's crowd: None without walkers, ai.Crowd (beside the roads, never crossing) with behaviour off, else
    a CrowdSim planned by prepare(). parts (run.py's participants): with traffic.walkers.window on and a driving
    participant, the walkers are planned in the drivers' windows and kept there (crowdwindow.py, sim.window).
    on_foot: the actors of participants on foot (and scripted walkers): every walker keeps its distance from them and
    none spawns on them."""
    wc = {**DEFAULTS, **(tc["traffic"].get("walkers") or {})}
    count = wc.get("count", 0)
    if count != "auto" and int(count or 0) <= 0:
        return None
    def legacy():
        from .ai import Crowd
        return Crowd(world, centres, int(count) if count != "auto" else 30, float(wc.get("radius_m", 120)),
                     int(wc.get("seed", 1)), log=log)
    if wc["behaviour"] in ("off", False, None):
        return legacy()
    centres_xy = [(c.x, -c.y) for c in centres]
    xodr_x = None
    if not (Path(mdir) / "map.osm").exists() and (Path(mdir) / "map.xodr").exists():
        try:        # a baked level has no map.osm: its OpenDRIVE's crosswalks and pedestrian signals instead
            from .parking import _xodr_points
            xp = _xodr_points(Path(mdir) / "map.xodr", world.get_map())
            xodr_x = [(c.centroid.x, -c.centroid.y) for c in xp["crossing"]]       # CARLA -> geo.net
        except Exception as err:  # noqa: BLE001 - then junction and mid-block crossings only, as before
            log(f"crowd: no OpenDRIVE crossings ({type(err).__name__}: {err})")
    from . import crowdwindow
    wcfg, region, starts = crowdwindow.settings(tc), None, ([], [])
    radius = float(wc.get("radius_m", 120))
    if wcfg["enabled"] and parts:
        starts = crowdwindow.anchors_at_start(parts, wcfg)
        if starts[0]:
            region = lambda segs: crowdwindow.initial_mask(segs, starts[0], starts[1], wcfg, radius)  # noqa: E731
    extend = {}
    try:
        params, segs, walkers, stats, att = prepare(tc, mdir, geo.net, centres_xy, duration_s, night, log,
                                                    crossings_xy=xodr_x, want_att=True, region=region,
                                                    extend=extend)
    except Exception as err:  # noqa: BLE001 - a map the planner cannot read: the crowd of before
        log(f"crowd: CROWD behaviour failed ({err!r}); walkers beside the roads instead")
        return legacy()
    living = None
    from . import livingcity    # groups, children, phones, wheelchairs, shop stops, doors (living_city on)
    lc = livingcity.settings(tc)
    if lc["enabled"]:
        try:
            info, outs, doors = livingcity.dress_plan(tc, lc, mdir, geo, segs, att, params, walkers, duration_s,
                                                      world, log)
            living = {"info": info, "outs": outs, "doors": doors, "att": att}
        except Exception as err:  # noqa: BLE001 - the crowd as planned rather than none
            log(f"living city: the crowd was not dressed ({type(err).__name__}: {err})")
    if (tc.get("map") or {}).get("carla_town"):     # a CARLA town: kerbs onto its pavements (walls, sunken roads)
        from . import towns
        towns.snap_kerbs(world.get_map(), segs, log)
    from . import walkerlooks      # who they are: walkers that look like the people of the place
    looks = walkerlooks.for_library(world.get_blueprint_library(), int(wc.get("seed", 1)), log)
    if looks is not None:
        looks.dress(walkers)
    clear = []
    for a in on_foot or ():
        try:
            loc = a.get_location()
            clear.append((loc.x, loc.y))
        except (RuntimeError, AttributeError):
            pass
    road = drive = None
    try:          # walkers off a crossing never step onto CARLA's vehicle lanes (walkerspace.RoadWall)
        road, drive = lane_walls(mdir)
    except Exception as err:  # noqa: BLE001 - a refinement: the crowd without it rather than none
        log(f"crowd: no road wall ({type(err).__name__}: {err})")
    walls = None
    try:          # ... nor push into a facade (walkerspace.RoadWall of the footprints), nor spawn behind one (add)
        walls = building_walls(mdir)
    except Exception as err:  # noqa: BLE001 - a refinement: the crowd without it rather than none
        log(f"crowd: no building wall ({type(err).__name__}: {err})")
    sim = CrowdSim(world, geo, segs, walkers, params, int(wc.get("seed", 1)), log, keep_clear=clear,
                   kerb_off=stats.get("kerb_off", ()), walls=walls, road=road)
    sim.participants = list(on_foot or ())
    sim.keep_left = bool((tc.get("map") or {}).get("lefthand"))
    sim.road, sim.drive = road, drive
    try:          # ... nor into the furniture
        sim.set_props(scenery_props(mdir, world, log))
    except Exception as err:  # noqa: BLE001 - a refinement: the crowd without it rather than none
        log(f"crowd: no scenery props ({type(err).__name__}: {err})")
    walkerlooks.report(sim.actors, log)
    sim.stats = stats
    sim.extend = extend
    sim.living = living
    sim.window = None
    if region is not None and stats.get("walkers_per_kerb_km"):
        used = dict(params, crossings_per_km=stats["rate_used"], jaywalk_share=stats["jaywalk_used"])
        sim.window = crowdwindow.make(sim, segs, att, used, parts, wcfg, radius, stats["walkers_per_kerb_km"],
                                      duration_s, log, int(wc.get("seed", 1)), extend=extend)
        if sim.window is not None:
            log(f"crowd: rolling window around {len(sim.window.anchors)} driving participant(s): "
                f"{wcfg['ahead_m']:.0f} m of route ahead (+-{wcfg['band_m']:.0f} m), {wcfg['behind_m']:.0f} m "
                f"behind, else {radius:.0f} m around; walkers left behind reappear ahead")
    from . import embodiedped      # traffic.walkers.perception: crossings from what each walker sees (embodied-human)
    sim.decider = embodiedped.make(tc, sim.events, log)
    if sim.decider is not None:
        log("crowd: crossing decisions from what each walker sees (embodied-human eyes, vision, response)")
    return sim
