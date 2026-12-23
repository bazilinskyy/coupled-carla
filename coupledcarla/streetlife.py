"""Street life that makes a street read as Dutch (CARLA 1.0, the CoupledCarla content): clinker roads, grime and
litter, parked bikes everywhere, advertising columns, shop signs.

What made an "authentically Amsterdam" street read as Dutch: brick clinker road paving on residential streets,
woonerven and canal streets; dirt in the gutters, litter and stains; bicycles parked everywhere (against facades,
railings and lamp posts, not only in racks, a blue front tyre on about 1 in 8 of them: the subscription bikes); advertising
columns and shop signs. This module places those, from open data only, as static.prop.mesh scenery (meshes of
tools/street_props.py in /Game/CoupledCarla/Street; a server without them spawns nothing or CARLA's own prop):

- clinker roads: the BGT's carriageways of "open verharding" (Dutch roads of bricks or concrete pavers) and OSM
  roads tagged surface=paving_stones/bricks/clinker (in the Netherlands) get red-brown clay clinkers in herringbone;
  surface=sett/cobblestone/unhewn_cobblestone (anywhere) grey granite setts. One strip across the carriageway (2,
  3, 4, 6, 8 or 12 m meshes at about scale 1, so the stones keep their 200 x 100 mm) every 1.9 widths along the
  road, 9 mm above it.
- grime and litter: a dirt band in the gutter along the kerb (more on shopping streets), litter (cigarette butts,
  paper, cans) and chewing-gum stains near bins, benches, cafes, snack bars and stations, puddles in the gutters
  shown only when the trial's road is wet (Scenery: weather wetness or rain).
- parked bikes: city bikes (step-through and diamond frames in five colours; in the Netherlands BIKE_BLUETYRE of
  them subscription bikes with a blue front tyre: 12 %; a share of CARLA 1.0's own e-bike and road bike, more of them
  where city bikes are rarer) in the bike stands (occupancy by context), in OSM's bike parks to their capacity
  (indoor ones, a "fietsenstalling" in a building or underground, left out), in rows against facades near shops,
  cafes and stations (parallel, angled or nose-in), a few against lamp posts; by the country's profile
  (BIKE_PROFILES: the Netherlands everywhere, Japan in the station bike parks and in front of shops and homes but
  not loose near stations, elsewhere fewer) and the place's cycling (bike_share). Never in a crosswalk, a door
  (OSM entrances, the facade nearest each shop), a cycle track or a drive lane, and only where a walkway of
  WALKWAY_CLEAR m stays free beside them.
- advertising columns where OSM maps advertising=column (three poster sets; any country).
- shop signs: signage.py's generated fascias in the country's language (invented shop names; Japan: lit kanban,
  banners, billboards); without those props on the server, a board with the trade's Dutch word (BAKKERIJ, CAFÉ,
  APOTHEEK, ...: generic words, no brand) on the facade nearest each OSM shop, cafe or restaurant, at 3.2 m; on
  baked twins only by default (their buildings are the real ones; CARLA's building meshes on OSM maps do not reach
  the footprint's walls).
All placements are repeatable (hashes of positions), and fail soft without data.
"""
import json
import math
import zlib
from pathlib import Path
from .compat import left_lane, right_lane

BIKE_COLOURS = ("Black", "Navy", "Grey", "Green", "Red")
BIKE_COLOUR_SHARE = (0.46, 0.18, 0.14, 0.12, 0.10)     # black dominates Dutch city bikes
BIKE_BLUETYRE = 0.12       # subscription bikes (blue front tyre) among bikes in Dutch cities (about 1 in 8)
BIKE_MEN = 0.4             # diamond ("opafiets") frames; the rest step-through
BIKE_EBIKE = 0.18          # city e-bikes among our Dutch bikes: about 4.2 million of the Netherlands' about 23 million
                           # bikes in 2024 (government estimate; over half of new bikes sold since 2021 are e-bikes)
EBIKE_COLOURS = ("Black", "Grey", "Navy")      # tools/street_props.EBIKE_COLOURS
EBIKE_COLOUR_SHARE = (0.5, 0.3, 0.2)
BIKES_AT = {               # (cluster chance per facade stretch, bikes per cluster min, max)
    "station": (0.95, 5, 14), "campus": (0.7, 4, 16), "shop": (0.6, 2, 7), "cafe": (0.6, 2, 6), "home": (0.12, 1, 3)}
STAND_OCCUPANCY = {"station": 0.95, "campus": 0.85, "shop": 0.75, "home": 0.5}
# an OSM bicycle_parking's capacity filled to this share by its context (stations and campuses nearly full by day:
# NS station bike parks run 80-95 % on weekdays; elsewhere stands half full), x the place's cycling (bike_share)
RACK_OCCUPANCY = {"station": 0.9, "campus": 0.8, "shop": 0.6, "cafe": 0.6, "home": 0.45}
RACK_DEFAULT_CAPACITY = 10
STANDS_SHARE, PARKS_SHARE = 0.45, 0.35     # of a map's max_bikes at most in the stands and in OSM's bike parks
# (stands 0.3 until 2026-12-12: with the BGT's stands one by one, Eindhoven's centre has 2,000 hoops and its stands were
# thinned to a third full where photos show them nearly full; registered stands come before inferred facade bikes)
RACK_MAX_BIKES = 150       # per bike park (Utrecht's has 12,500 places; a twin's camera sees a few rows of it, and
                           # a station's park of thousands must not take the whole map's budget)
NL_BIKES_PER_MOTOR = 0.2   # bike_share 1.0 at this CROWD bicycles-per-motor-vehicle rate (Dutch cities: 0.2-0.6)
LAMP_BIKE = 0.05           # share of lamp posts near shops with a bike leaning against them
# Where a country's loose bikes stand and what they are (bike_profile): "at" replaces BIKES_AT, "lamp" LAMP_BIKE;
# "full" lists the contexts whose bike parks are filled regardless of the place's cycling (bike_share); "styles"
# the shares of facade rows parked parallel to the wall, angled (front wheel to the wall) and nose-in; "carla" the
# share of CARLA 1.0's own e-bike (parked_bike_meshes.json; its road bike shows a maker's name: branded_props.json).
#   NL: bikes everywhere, against facades, railings and lamp posts (the module's survey above).
#   JP: around stations a no-parking zone (放置禁止区域, designated by the city under the bicycle parking law,
#       自転車の安全利用の促進及び自転車駐車場の整備に関する法律, 1980; Shibuya's covers the whole station area): the
#       bikes are in the station's bike parks (駐輪場, nearly full), not loose; loose ones in front of shops and
#       homes, in neat nose-in rows; mostly step-through "mamachari" in silver and black; none on lamp posts.
#   others: fewer loose bikes, more sport and e-bikes; bike_share thins it all by the place's cycling (Spain ~0.1).
BIKE_PROFILES = {
    "NL": {"at": BIKES_AT, "lamp": LAMP_BIKE, "full": (), "men": BIKE_MEN, "bluetyre": BIKE_BLUETYRE,
           "colours": BIKE_COLOUR_SHARE, "styles": (0.7, 0.2, 0.1), "carla": 0.06, "ebike": BIKE_EBIKE},
    "JP": {"at": {"station": (0.06, 1, 3), "campus": (0.5, 3, 10), "shop": (0.35, 2, 6), "cafe": (0.2, 1, 4),
                  "home": (0.25, 1, 4)},
           "lamp": 0.0, "full": ("station",), "men": 0.15, "bluetyre": 0.0,
           "colours": (0.32, 0.12, 0.38, 0.08, 0.10), "styles": (0.25, 0.15, 0.6), "carla": 0.1, "ebike": 0.1},
    "other": {"at": {"station": (0.5, 2, 8), "campus": (0.5, 2, 10), "shop": (0.35, 1, 4), "cafe": (0.3, 1, 3),
                     "home": (0.06, 1, 2)},
              "lamp": 0.03, "full": (), "men": 0.55, "bluetyre": 0.0,
              "colours": (0.36, 0.16, 0.2, 0.14, 0.14), "styles": (0.6, 0.25, 0.15), "carla": 0.35, "ebike": 0.0},
}
BLUETYRE_ABROAD = {"BEL": 0.03, "DEU": 0.02, "DNK": 0.02, "FRA": 0.01, "GBR": 0.01}    # the subscription bikes' other countries: few
WALKWAY_CLEAR = 0.9        # m of pavement left free beside a bike parked against a facade (a wheelchair's passage;
                           # an angled or nose-in row that would leave less is parked parallel, else not at all)
# How parked bikes stand together. Dutch practice (CROW, Fietsparkeren, 2010, sheets V1-V4 after the Fietsparkeur
# requirements): bikes at one level stand 0.65 m apart centre to centre (a bike park's marked bay too: at least 65 cm
# a bike), more by supermarkets for bags and crates; only a high/low rack, which lifts every other bike so that its
# bars pass over its neighbours' saddles, packs them 0.375 m apart; a 5.5 m wide bike park holds a row on either side
# of the aisle (about 1.8 m). Ours cannot lift a bike: a bike park's row has one every RACK_PITCH m (until 2026-12-20
# 0.5 m with every other bike 0.35 m forward: the bars wove into each other in the stills), each a little forward or
# back (ROW_JITTER, as pushed in by hand), rows in pairs nose to nose (RACK_NOSE_GAP between front tyres) with
# RACK_AISLE behind them; every bike, wherever it stands, is checked against the bikes and bike stands already there
# and the buildings (BikeSpace: no two parts, BIKE_PARTS, may meet).
RACK_PITCH = 0.70
ROW_JITTER = 0.06
RACK_NOSE_GAP = 0.25
RACK_AISLE = 1.8
RACK_ROW = 12             # bikes a row
STAND_SHIFTS = (0.0, -0.6, 0.72)    # m a stand's bike moves back or forward when its pedals would meet those of the
# bike in the same gap between two hoops: past them and past its own hoop's leg
BIKE_GAP = 0.02           # m kept between two bikes' parts
# A parked NL bike (tools/street_props.dutch_bike: on its kickstand, leaning to its left, Unreal -y) as boxes (u0, u1,
# v0, v1, z0, z1): u forward, v to the bike's right (the mesh's Unreal +y, i.e. CARLA's yaw + 90 degrees; its lean
# side is -v), z up, metres from its foot centre; bars 0.60 m wide (CROW: a touring bike's 50-60 cm; 0.70 m until
# 2026-12-20). tests/test_streetlife.py checks that every variant's mesh stays inside them.
BIKE_PARTS = (
    (-0.95, 0.94, -0.15, 0.07, 0.0, 0.75),      # wheels, mudguards, chain guard, the frame's low tubes, a battery
    (-0.30, 0.17, -0.26, 0.19, 0.0, 0.35),      # cranks, pedals, kickstand
    (-0.80, 0.41, -0.20, -0.01, 0.75, 0.94),    # rack, top tube, head tube
    (-0.40, -0.10, -0.20, -0.02, 0.88, 1.02),   # saddle
    (0.04, 0.33, -0.43, 0.17, 0.93, 1.12))      # handlebars
LEAN_REACH = -min(p[2] for p in BIKE_PARTS)      # m from the foot centre to the bike's furthest point on its lean side
# A bike stand's hoop (tools/street_props.nietjes: an inverted U of 48 mm tube, 0.75 m high, 0.70 m long) as boxes in
# the stand's frame (u along the row, v along the hoop): its two legs and its top, the corners inside the top's box
HOOP_PARTS = (
    (-0.024, 0.024, -0.374, -0.326, 0.0, 0.75),
    (-0.024, 0.024, 0.326, 0.374, 0.0, 0.75),
    (-0.024, 0.024, -0.374, 0.374, 0.606, 0.774))
HOOP_PITCH = 0.9          # m between a stand's hoops (street_props.nietjes)
GROUND_MARGIN = 3.0       # m inside the map's box a bike keeps (a twin's ground tiles end at its box)
SUPPORT_CELL = 25.0       # m: a bike needs the map's other scenery (any item or a building) in its cell or the next
# (2026-12-07: landuse.json is fetched 0.003 degrees around the box, and 627 of TU/e's 5,128 bikes stood outside it,
# a full bike park on the untextured plain past the twin's south-west edge)
DOOR_R = 1.2               # m kept free around a door (an OSM entrance, the facade point nearest a shop)
CROSSING_BUFFER = 1.5      # m kept free around a crosswalk (its kerb ramps and the people waiting)
CYCLE_TRACK_BUFFER = 1.4   # m either side of a cycle track's centre line
INDOOR_PARKING = {"building", "underground", "lockers", "floor"}    # OSM bicycle_parking types seen from no street
# (a bike park "floor" is a room for bikes in a building; "lockers" are boxes: no bike shows)
CLINKER_OSM = {"paving_stones", "bricks", "brick", "clinker", "paved:bricks"}
SETT_OSM = {"sett", "cobblestone", "unhewn_cobblestone", "cobblestone:flattened"}
SURFACE_WIDTHS = (2, 3, 4, 6, 8, 12)
NOT_CARRIAGEWAY = {"footway", "path", "cycleway", "steps", "bridleway", "corridor"}    # their surface paves no road
SIGN_OF = {   # (OSM key, value) -> sign key (tools/street_props.SIGN_WORDS)
    ("shop", "bakery"): "bakkerij", ("amenity", "cafe"): "cafe", ("amenity", "bar"): "cafe",
    ("amenity", "pub"): "cafe", ("amenity", "restaurant"): "restaurant", ("shop", "hairdresser"): "kapper",
    ("amenity", "pharmacy"): "apotheek", ("shop", "chemist"): "apotheek", ("shop", "clothes"): "mode",
    ("shop", "fashion"): "mode", ("shop", "boutique"): "mode", ("shop", "bicycle"): "fietsen",
    ("shop", "florist"): "bloemen", ("shop", "supermarket"): "supermarkt", ("shop", "convenience"): "supermarkt",
    ("shop", "butcher"): "slagerij", ("shop", "optician"): "optiek", ("amenity", "fast_food"): "snackbar",
    ("shop", "books"): "boeken", ("shop", "shoes"): "schoenen", ("amenity", "ice_cream"): "lunchroom",
    ("shop", "deli"): "lunchroom"}


def _rng(*parts):
    return zlib.crc32("|".join(str(p) for p in parts).encode()) / 2 ** 32


def _on(sc, key, default="auto"):
    return sc.get(key, default) not in (False, "off", "false", None)


# --- data ------------------------------------------------------------------------------------------------------------

def osm_streetlife(bbox, path):
    """OSM shops, cafes and stations (nodes and building centres) and roads with a stone surface, cached."""
    if path.exists():
        return json.loads(path.read_text())
    from . import realworld as rw
    s, w, n, e = bbox
    b = f"({s},{w},{n},{e})"
    data = rw.overpass_json(
        f'[out:json][timeout:120];('
        f'nwr["shop"]{b};nwr["amenity"~"^(cafe|restaurant|bar|pub|fast_food|pharmacy|ice_cream)$"]{b};'
        f'nwr["railway"~"^(station|halt)$"]{b};nwr["public_transport"="station"]{b};'
        f'way["highway"]["surface"~"^(paving_stones|bricks|brick|clinker|sett|cobblestone|unhewn_cobblestone|'
        f'cobblestone:flattened)$"]{b};);out center geom tags;')
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, separators=(",", ":")))
    return data


def pois(data, geo):
    """[(x, y, kind, tags)] with kind "station", "cafe" (cafes, bars, restaurants, snack bars) or "shop"."""
    out = []
    for el in data.get("elements", []):
        t = el.get("tags", {})
        if "lat" in el:
            lat, lon = el["lat"], el["lon"]
        elif el.get("center"):
            lat, lon = el["center"]["lat"], el["center"]["lon"]
        else:
            continue
        if t.get("railway") in ("station", "halt") or t.get("public_transport") == "station":
            kind = "station"
        elif t.get("amenity") in ("cafe", "restaurant", "bar", "pub", "fast_food", "ice_cream"):
            kind = "cafe"
        elif t.get("shop") or t.get("amenity") == "pharmacy":
            kind = "shop"
        else:
            continue
        x, y = geo.to_carla(lat, lon)
        out.append((x, y, kind, t))
    return out


class Near:
    """Points by kind on a grid, for 'is there a station within r m' questions."""

    def __init__(self, pts, cell=50.0):
        self.cell, self.grid = cell, {}
        for x, y, kind, *_ in pts:
            self.grid.setdefault((int(x // cell), int(y // cell)), []).append((x, y, kind))

    def kinds(self, x, y, r):
        out = set()
        k = int(math.ceil(r / self.cell))
        cx, cy = int(x // self.cell), int(y // self.cell)
        for i in range(-k, k + 1):
            for j in range(-k, k + 1):
                for px, py, kind in self.grid.get((cx + i, cy + j), ()):
                    if math.hypot(px - x, py - y) <= r:
                        out.add(kind)
        return out

    campus = None          # (x, y) -> bool: inside a university or college area (landuse.py's OSM polygons)

    def context(self, x, y):
        """"station" within 150 m, else "campus" inside one, else "cafe" or "shop" within 30 m, else "home"."""
        if "station" in self.kinds(x, y, 150.0):
            return "station"
        if self.campus is not None and self.campus(x, y):
            return "campus"
        k = self.kinds(x, y, 30.0)
        return "cafe" if "cafe" in k else "shop" if "shop" in k else "home"


def bike_share(iso3, bbox):
    """How much of a Dutch city's parked bikes a place gets: CROWD's bicycles per motor vehicle of the place / a
    Dutch city's, in [0.03, 1] (1 in the Netherlands, ~0.1 in Spain)."""
    try:
        from . import crowdtraffic
        p = crowdtraffic.plan_for(iso3, (bbox[0] + bbox[2]) / 2, (bbox[1] + bbox[3]) / 2)
        return max(0.03, min(1.0, p["bikes_per_motor"] / NL_BIKES_PER_MOTOR))
    except Exception:  # noqa: BLE001 - no CROWD table: a little
        return 0.1


def indoor(info):
    """An OSM bicycle parking no street sees: in a building (a Dutch "fietsenstalling"), underground, lockers."""
    info = info or {}
    if info.get("bicycle_parking") in INDOOR_PARKING or info.get("location") in ("underground", "indoor"):
        return True
    try:
        return float(str(info.get("layer", "0")).split(";")[0]) < 0
    except ValueError:
        return False


def bike_racks(landuse_data, geo, skipped=None):
    """[(x, y, capacity or None, yaw of the parking area's long side or None, OSM type or None)] of OSM's bicycle
    parking seen from the street (indoor() ones left out, counted in skipped["indoor"])."""
    out = []
    for row in (landuse_data or {}).get("bike_parking", []):
        lat, lon, cap, ring = row[:4]
        info = row[4] if len(row) > 4 else {}
        if indoor(info):
            if skipped is not None:
                skipped["indoor"] = skipped.get("indoor", 0) + 1
            continue
        x, y = geo.to_carla(lat, lon)
        yaw = None
        if ring:
            pts = [geo.to_carla(a, b) for a, b in ring]
            best = max(zip(pts, pts[1:]), key=lambda ab: math.hypot(ab[1][0] - ab[0][0], ab[1][1] - ab[0][1]))
            yaw = math.degrees(math.atan2(best[1][1] - best[0][1], best[1][0] - best[0][0]))
        out.append((x, y, cap, yaw, (info or {}).get("bicycle_parking")))
    return out


def campus_test(landuse_data, geo):
    """(x, y) -> inside an OSM university/college area, or None without one."""
    rings = [pg["ring"] for pg in (landuse_data or {}).get("polygons", []) if pg.get("kind") == "campus"]
    if not rings:
        return None
    from shapely.geometry import Point, Polygon
    from shapely.prepared import prep
    polys = []
    for r in rings:
        try:
            g = Polygon([geo.to_carla(a, b) for a, b in r])
            polys.append(prep(g if g.is_valid else g.buffer(0)))
        except ValueError:
            continue
    return lambda x, y: any(g.contains(Point(x, y)) for g in polys)


class Taken:
    """Positions already used by props (centre, radius), so bikes and litter do not stand in a bench or a tree."""

    def __init__(self, pl, cell=2.0):
        self.cell, self.grid = cell, {}
        skip = {"ground", "water", "surface", "wear", "marking", "leaves", "building", "landmark", "roof"}
        for it in pl.items:
            if it[6] not in skip:
                self.add(it[1], it[2], 0.5 if it[6] != "tree" else 0.8)

    def add(self, x, y, r):
        self.grid.setdefault((int(x // self.cell), int(y // self.cell)), []).append((x, y, r))

    def free(self, x, y, r):
        cx, cy = int(x // self.cell), int(y // self.cell)
        return not any(math.hypot(px - x, py - y) < pr + r for i in (-1, 0, 1) for j in (-1, 0, 1)
                       for px, py, pr in self.grid.get((cx + i, cy + j), ()))


# --- clinker and sett roads -----------------------------------------------------------------------------------------

def level_paving(xodr):
    """The paving styles a baked level has in its own road surface: carla-digitaltwins tools/road_paving.py marks
    the OpenDRIVE header with <userData code="twinPaving" value="clinker,sett"/>. Empty set: none."""
    import re
    head = Path(xodr).read_text(encoding="utf-8", errors="replace")[:20000]
    m = re.search(r'<userData\s+code="twinPaving"\s+value="([^"]*)"', head)
    return {s for s in (m.group(1).split(",") if m else []) if s}


def strip_mesh(kind, width, cat):
    """(mesh, scale) of the clinker or sett strip whose width is nearest `width` (scale within 0.8-1.25), or None."""
    pre = "SM_CC_NL_Clinker_W" if kind == "clinker" else "SM_CC_Any_Sett_W"
    have = [w for w in SURFACE_WIDTHS if f"{pre}{w}" in cat]
    if not have:
        return None
    w = min(have, key=lambda v: abs(math.log(max(0.5, width) / v)))
    return f"{pre}{w}", round(max(0.8, min(1.25, width / w)), 3)


def bgt_open_paving(bgt_data, to_carla):
    """The Dutch BGT's carriageways, home zones and parking bays of open paving (bricks, pavers) as shapely polygons in
    CARLA x, y, 0.5 m wider."""
    from shapely.geometry import Polygon
    out = []
    for srf in (bgt_data or {}).get("surfaces", []):
        f = srf.get("f") or ""
        if srf.get("c") == "wegdeel" and (f.startswith("rijbaan") or f in ("woonerf", "erf", "parkeervlak")) \
                and srf.get("v") == "open verharding":
            for ring in srf.get("r", [])[:1]:
                try:
                    poly = Polygon([to_carla(lat, lon) for lon, lat in ring]).buffer(0.5)
                except Exception:  # noqa: BLE001
                    continue
                if not poly.is_empty:
                    out.append(poly)
    return out


def stone_roads(pl, cat, cmap, carla, geo, xodr, bgt_data, ways, region):
    """Clinker/sett strips on the driving and parking lanes of roads paved with bricks or setts: the BGT's
    carriageways of open paving (NL) and OSM ways with such a surface tag. Returns {kind: strips}."""
    from shapely.geometry import LineString, Point
    from shapely.strtree import STRtree
    from .streetlook import xodr_lanes
    shapes, kinds, lines = [], [], []      # lines: an OSM way's line (its direction), None for a BGT surface
    if region == "NL" and bgt_data:
        shapes = bgt_open_paving(bgt_data, geo.to_carla)
        kinds, lines = ["clinker"] * len(shapes), [None] * len(shapes)
    for w in ways:
        tags = w.get("tags") or {}
        surf = tags.get("surface", "")
        kind = "sett" if surf in SETT_OSM else "clinker" if (surf in CLINKER_OSM and region == "NL") else None
        if kind is None or len(w.get("geometry") or []) < 2 or tags.get("highway") in NOT_CARRIAGEWAY:
            continue
        line = LineString([geo.to_carla(g["lat"], g["lon"]) for g in w["geometry"]])
        shapes.append(line.buffer(4.0))
        kinds.append(kind)
        lines.append(line)
    if not shapes:
        return {}
    tree = STRtree(shapes)

    def along_way(i, pt, yaw):
        """The way runs within 30 degrees of yaw near pt (a path ending on the road does not pave it)."""
        if yaw is None or lines[i] is None:
            return True
        d = lines[i].project(pt)
        a, b = lines[i].interpolate(max(0.0, d - 1.0)), lines[i].interpolate(min(lines[i].length, d + 1.0))
        if a.distance(b) < 0.1:
            return True
        ang = math.degrees(math.atan2(b.y - a.y, b.x - a.x))
        return abs((ang - yaw + 90) % 180 - 90) <= 30

    def kind_at(x, y, yaw=None):
        pt = Point(x, y)
        hit = [kinds[i] for i in tree.query(pt) if shapes[i].contains(pt) and along_way(i, pt, yaw)]
        return ("sett" if "sett" in hit else "clinker") if hit else None
    # one strip across the whole carriageway (all its driving, parking and bidirectional lanes) per step along the
    # road's first right lane (else its first left one): a quarter of the actors of one strip per lane
    allowed = (carla.LaneType.Driving, carla.LaneType.Parking, carla.LaneType.Bidirectional)
    lanes = xodr_lanes(xodr, ("driving", "parking", "bidirectional"))
    firsts = {}
    for rid, lid, s0, s1 in lanes:
        if abs(lid) == 1:
            k = (rid, s0)
            if k not in firsts or lid == -1:
                firsts[k] = (rid, lid, s0, s1)
    out = {}

    def width_of(wp):
        tf = wp.transform
        r = tf.get_right_vector()
        o = tf.location
        lo, hi = [], []
        for start, step_ in ((wp, "get_right_lane"), (wp, "get_left_lane")):
            w, seen = start, 0
            while w is not None and seen < 8 and w.lane_type in allowed:
                c, half = w.transform.location, w.lane_width / 2
                d = (c.x - o.x) * r.x + (c.y - o.y) * r.y
                lo.append(d - half)
                hi.append(d + half)
                w = getattr(w, step_)()
                seen += 1
        return (min(lo), max(hi)) if lo else (-wp.lane_width / 2, wp.lane_width / 2)

    def wp_at(rid, lid, s):
        try:
            return cmap.get_waypoint_xodr(rid, lid, s)
        except RuntimeError:
            return None
    runs = {}       # per road its lane sections in order: one run of strips over all of them (a run per section
    for rid, lid, s0, s1 in firsts.values():        # began again at each section: strips 0.1 m apart, z-fighting)
        runs.setdefault(rid, []).append((s0, s1, lid))
    n_strip = 0
    for rid, secs in runs.items():
        secs.sort()
        s_lo, s_hi = secs[0][0], secs[-1][1]

        def lid_at(s, secs=secs):
            return next((lid for a, b, lid in secs if a - 1e-6 <= s <= b + 1e-6), secs[-1][2])
        first = wp_at(rid, secs[0][2], min(secs[0][1], s_lo + 0.05))
        if first is None or first.is_junction:      # junctions: one even paving of their own (junction_paving)
            continue
        sw = min(s_hi - 0.05, s_lo + 0.5)
        wp = wp_at(rid, lid_at(sw), sw)
        if wp is None:
            continue
        a, b = width_of(wp)
        got = strip_mesh(kind_at(*_offset(wp, (a + b) / 2), wp.transform.rotation.yaw) or "clinker", b - a, cat)
        if got is None:
            continue
        # evenly spaced, the first from the road's start, the last to its end (none reaches into a junction), each
        # overlapping the next by at least a twentieth (a strip is two widths long, street_props)
        L = 2 * float(got[0].rsplit("_W", 1)[1]) * got[1]
        length = s_hi - s_lo
        n = 1 if length <= L else 1 + math.ceil((length - L) / (0.95 * L))
        for k in range(n):
            c = (s_lo + s_hi) / 2 if n == 1 else s_lo + L / 2 + k * (length - L) / (n - 1)
            if strip_at(pl, cat, kind_at, wp_at, width_of, out, rid, lid_at, c, L, s_lo, s_hi, n_strip % 2):
                n_strip += 1
    for k, v in junction_paving(pl, cat, cmap, carla, kind_at, width_of, allowed).items():
        out[k] = out.get(k, 0) + v
    return out


LIFT = 0.015        # strips stand this far over the OpenDRIVE road: a baked twin's road mesh lies a centimetre or so off
JUNCTION_LIFT = 0.035       # junction tiles over both heights of the strips they meet (placements keep whole cm)


def _offset(wp, d):
    """(x, y) d metres right of a waypoint."""
    loc, r = wp.transform.location, wp.transform.get_right_vector()
    return loc.x + r.x * d, loc.y + r.y * d


def strip_at(pl, cat, kind_at, wp_at, width_of, out, rid, lid_at, c, L, s0, s1, odd=0):
    """One strip L m long centred at s = c on road rid (lid_at(s): its lane there): across the carriageway, pitched
    with the road between its ends and lifted so that neither end sinks under it (flat 14 m strips at their middle's
    height went under the road wherever it climbed: grey gaps between them); every other one 1 cm higher, so the
    overlap of two strips does not z-fight. False where the road is not paved with stones there."""
    wp = wp_at(rid, lid_at(c), c)
    if wp is None:
        return False
    a, b = width_of(wp)
    cx, cy = _offset(wp, (a + b) / 2)
    kind = kind_at(cx, cy, wp.transform.rotation.yaw)
    if kind is None:
        return False
    got = strip_mesh(kind, b - a, cat)
    if got is None:
        return False
    sa, sb = max(s0 + 0.02, c - L / 2), min(s1 - 0.02, c + L / 2)
    wa, wb = wp_at(rid, lid_at(sa), sa), wp_at(rid, lid_at(sb), sb)
    pitch, z = 0.0, wp.transform.location.z
    if wa is not None and wb is not None:
        pa, pb = wa.transform.location, wb.transform.location
        f = wp.transform.get_forward_vector()
        dx, dy = pb.x - pa.x, pb.y - pa.y
        dist = math.hypot(dx, dy)
        if dist > 0.5:
            sign = 1.0 if dx * f.x + dy * f.y >= 0 else -1.0
            pitch = math.degrees(math.atan2(sign * (pb.z - pa.z), dist))
        z = max(z, (pa.z + pb.z) / 2)
    pl.add("surface", got[0], cx, cy, wp.transform.rotation.yaw, got[1], z=z + LIFT + 0.01 * odd,
           tilt=(round(pitch, 2), 0.0) if abs(pitch) >= 0.05 else None)
    out[kind] = out.get(kind, 0) + 1
    return True


def junction_paving(pl, cat, cmap, carla, kind_at, width_of, allowed, min_share=0.3):
    """Junctions of stone-paved roads, paved evenly: tiles of the narrowest strip (2 x 4 m) on one grid aligned with
    the junction's main road (its widest straight-through lane), starting where that road enters, over the
    junction's paved area (its lanes' union, placement.junction_area); a tile where at least min_share of it lies
    on that area. Strips laid along each lane through a junction crossed each other at all angles over a grey middle.
    Returns {kind: tiles}."""
    from shapely.geometry import Polygon
    from .placement import junction_area
    out = {}
    pre = {"clinker": "SM_CC_NL_Clinker_W", "sett": "SM_CC_Any_Sett_W"}
    seen = set()
    for wp0 in cmap.generate_waypoints(4.0):
        if not wp0.is_junction or wp0.junction_id in seen:
            continue
        seen.add(wp0.junction_id)
        j = wp0.get_junction()
        if j is None:
            continue
        strips, through = [], []
        for t in allowed:
            for a, _b in j.get_waypoints(t):
                pts = [a] + [w for w in a.next_until_lane_end(1.0) if w.is_junction]
                strips.append([(w.transform.location.x, w.transform.location.y, w.lane_width / 2) for w in pts])
                turn = abs((pts[-1].transform.rotation.yaw - a.transform.rotation.yaw + 180) % 360 - 180)
                if turn < 20 and t == carla.LaneType.Driving:
                    lo, hi = width_of(a)
                    through.append((hi - lo, len(pts), a))
        area = junction_area(strips, pad=0.1)
        if area is None or area.is_empty:
            continue
        c = area.centroid
        kind = kind_at(c.x, c.y)
        if kind is None:
            continue
        have = [w for w in SURFACE_WIDTHS if f"{pre[kind]}{w}" in cat]
        if not have:
            continue
        tw = min(have)
        mesh, tl = f"{pre[kind]}{tw}", 2.0 * tw
        if through:
            a = max(through, key=lambda x: (round(x[0], 1), x[1]))[2]
            yaw = a.transform.rotation.yaw
            lo, hi = width_of(a)
            ox, oy = _offset(a, (lo + hi) / 2)
            z0 = a.transform.location.z
        else:       # the long side of the area's smallest enclosing rectangle
            ring = list(area.minimum_rotated_rectangle.exterior.coords)
            e = max(((ring[k], ring[k + 1]) for k in range(4)), key=lambda e: math.dist(*e))
            yaw = math.degrees(math.atan2(e[1][1] - e[0][1], e[1][0] - e[0][0]))
            ox, oy, z0 = c.x, c.y, wp0.transform.location.z
        r = math.radians(yaw)
        ux, uy, vx, vy = math.cos(r), math.sin(r), -math.sin(r), math.cos(r)
        us, vs = [], []
        for x, y in area.exterior.coords if area.geom_type == "Polygon" else \
                (p for g in area.geoms for p in g.exterior.coords):
            us.append((x - ox) * ux + (y - oy) * uy)
            vs.append((x - ox) * vx + (y - oy) * vy)
        n = 0
        for i in range(math.floor(min(us) / tl), math.ceil(max(us) / tl)):
            for k in range(math.floor(min(vs) / tw - 0.5), math.ceil(max(vs) / tw + 0.5)):
                u, v = (i + 0.5) * tl, k * tw      # rows centred on the main road's middle
                tx, ty = ox + u * ux + v * vx, oy + u * uy + v * vy
                corners = [(tx + p * tl / 2 * ux + q * tw / 2 * vx, ty + p * tl / 2 * uy + q * tw / 2 * vy)
                           for p, q in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
                tile = Polygon(corners)
                if tile.intersection(area).area < min_share * tile.area:
                    continue
                zs = []
                for x, y in corners + [(tx, ty)]:
                    w = cmap.get_waypoint(carla.Location(x=x, y=y, z=z0), project_to_road=True,
                                          lane_type=carla.LaneType.Driving)
                    if w is not None and abs(w.transform.location.z - z0) < 2.0:
                        zs.append(w.transform.location.z)
                pl.add("surface", mesh, tx, ty, yaw, 1.0, z=(max(zs) if zs else z0) + JUNCTION_LIFT)
                n += 1
        if n:
            out[kind] = out.get(kind, 0) + n
    return out


# --- grime, litter, puddles -------------------------------------------------------------------------------------

OPEN_ROAD = ("Parking", "Biking", "Bidirectional", "Restricted", "Driving", "Stop", "Tram", "Rail")


def at_kerb(side):
    """Whether the lane beside a driving lane (None: nothing) means that its edge is a kerb with a gutter: not where
    more road lies beyond it. twin_tue_campus 2026-12-23: gutter grime lay as dark strips along the white line between
    the driving lane and the parking lane."""
    return side is None or str(side.lane_type).rsplit(".", 1)[-1] not in OPEN_ROAD


def misplaced_wear(items, meshes, lane_at, stone=None, lefthand=False):
    """The indices of the asphalt-only overlays (streetlook.ASPHALT_ONLY) lying on brick or setts (stone(x, y)), and
    of the gutter grime and puddles where the driving lane's edge is no kerb (at_kerb). lane_at(x, y): the driving
    waypoint there, or None."""
    from .streetlook import ASPHALT_ONLY
    name = {i: str(m).rsplit("/", 1)[-1].split(".")[0] for i, m in enumerate(meshes)}
    wear = {i: n for i, n in name.items() if n in ASPHALT_ONLY}
    out = []
    for j, it in enumerate(items):
        n = wear.get(it[0]) if isinstance(it, list) and len(it) > 6 else None
        if n is None:
            continue
        x, y = float(it[1]), float(it[2])
        if stone is not None and stone(x, y):
            out.append(j)
        elif n in ("SM_CC_Any_Grime_A", "SM_CC_Any_Puddle_A"):
            wp = lane_at(x, y)
            if wp is not None and not at_kerb(left_lane(wp) if lefthand else right_lane(wp)):
                out.append(j)
    return out


def grime_and_litter(pl, cat, cmap, carla, near, taken, lefthand=False, step=6.0, skip=None):
    """Gutter grime (and puddles) along the kerb of the outermost driving lanes (at_kerb), litter and stains beside
    them on busier streets and around bins, benches, cafes and stations. skip(x, y): no grime or puddle there
    (streetlook.stone_paved). Returns {kind: count}."""
    have = {k: m for k, m in (("grime", "SM_CC_Any_Grime_A"), ("puddle", "SM_CC_Any_Puddle_A"),
                              ("litter", "SM_CC_Any_Litter_A"), ("stains", "SM_CC_Any_Stains_A")) if m in cat}
    out = {}
    if not have:
        return out

    def put(kind, x, y, yaw, z=None, s=1.0, what="wear"):
        if kind in have:
            pl.add(what, have[kind], x, y, yaw, s, z=z)
            out[kind] = out.get(kind, 0) + 1
    for wp in cmap.generate_waypoints(step):
        if wp.lane_type != carla.LaneType.Driving or wp.is_junction:
            continue
        side = left_lane(wp) if lefthand else right_lane(wp)
        if side is not None and side.lane_type == carla.LaneType.Driving and side.lane_id * wp.lane_id > 0:
            continue        # not the kerb lane
        tf, loc = wp.transform, wp.transform.location
        r = tf.get_right_vector()
        k = -1.0 if lefthand else 1.0
        ctx = near.context(loc.x, loc.y)
        key = (wp.road_id, wp.lane_id, round(wp.s))
        busy = ctx in ("shop", "cafe", "station")
        gutter = at_kerb(side) and not (skip is not None and skip(loc.x, loc.y))
        if gutter and _rng(key, "grime") < (0.8 if busy else 0.45):
            off = k * (wp.lane_width / 2 - 0.3)
            # the band's dark edge (mesh -y in Unreal) towards the kerb
            put("grime", loc.x + r.x * off, loc.y + r.y * off, tf.rotation.yaw + (180.0 if not lefthand else 0.0),
                z=loc.z)
        if gutter and _rng(key, "puddle") < 0.12:
            off = k * (wp.lane_width / 2 - 0.55)
            put("puddle", loc.x + r.x * off, loc.y + r.y * off, _rng(key, "py") * 360, z=loc.z,
                s=0.7 + 0.6 * _rng(key, "ps"), what="puddle")
        if busy and _rng(key, "litter") < 0.35:        # on the pavement beyond the kerb
            off = k * (wp.lane_width / 2 + 1.0 + 1.5 * _rng(key, "lo"))
            x, y = loc.x + r.x * off, loc.y + r.y * off
            if not pl.on_lane(x, y, loc.z):
                put("litter" if _rng(key, "lk") < 0.6 else "stains", x, y, _rng(key, "ly") * 360)
    # around bins, benches and bus stops, and at cafes and stations
    for it in list(pl.items):
        name = pl_name(pl, it[0])
        if it[6] != "furniture" or not any(s in name for s in ("Bin", "TrashCan", "trashCan", "Bench", "BusStop")):
            continue
        for i in range(1 + int(_rng(it[1], it[2]) < 0.4)):
            a = _rng(it[1], it[2], i) * 2 * math.pi
            d = 0.8 + 1.2 * _rng(it[2], it[1], i)
            x, y = it[1] + math.cos(a) * d, it[2] + math.sin(a) * d
            if not pl.on_lane(x, y, it[3]):
                put("litter" if i == 0 else "stains", x, y, a * 57.3)
    for x0, y0, kind in near.points(("cafe", "station")):
        for i in range(2 if kind == "cafe" else 6):
            a = _rng(x0, y0, i) * 2 * math.pi
            d = 1.5 + (2.0 if kind == "cafe" else 12.0) * _rng(y0, x0, i)
            x, y = x0 + math.cos(a) * d, y0 + math.sin(a) * d
            if not pl.on_lane(x, y, 0.0):
                put("stains" if _rng(x, y) < 0.5 else "litter", x, y, a * 57.3)
    return out


def pl_name(pl, idx):
    if not hasattr(pl, "_names") or len(pl._names) != len(pl.mesh_index):
        pl._names = {i: m for m, i in pl.mesh_index.items()}
    return pl._names.get(idx, "")


# --- parked bikes ---------------------------------------------------------------------------------------------------

def bike_profile(iso3=None, region=None):
    """The BIKE_PROFILES entry of a place (a copy, with blue-tyre subscription bikes where they are rented) and its name."""
    iso3 = (iso3 or "").upper()
    name = "NL" if (region == "NL" or iso3 == "NLD") else "JP" if iso3 == "JPN" else "other"
    prof = dict(BIKE_PROFILES[name], name=name)
    if name == "other":
        prof["bluetyre"] = BLUETYRE_ABROAD.get(iso3, 0.0)
    return prof


CARLA_BIKES = Path(__file__).resolve().parent / "data" / "parked_bike_meshes.json"


def carla_bikes(cat):
    """CARLA's own bikes in the catalogue under names of their own ("parked/SM_Ebike"): their sizes from
    parked_bike_meshes.json (measured on the generation's server; meshes_1.0.json leaves them out so the shared
    bikes of gbfs.py keep their choice). Returns the names added (none for a generation without sizes)."""
    try:
        data = json.loads(CARLA_BIKES.read_text())
    except (OSError, ValueError):
        return []
    from . import brandprops
    gen = "0.9" if str(getattr(cat, "version", "0.9")).startswith("0.") else "1.0"
    out = []
    for mesh, m in data.get("meshes", {}).items():
        size = m.get(gen)
        if not size or brandprops.blocked(m.get("path") or mesh):     # SM_RoadBike: a maker's name on its crank
            continue
        name = "parked/" + mesh
        cat.by_name.setdefault(name, (m["path"], {"cat": "furniture", **size}))
        out.append(name)
    return out


class KeepOut:
    """Where no bike stands: crosswalks, doors and cycle tracks (shapely geometries, by kind)."""

    def __init__(self, parts):
        from shapely.strtree import STRtree
        self.geoms = [g for g, _ in parts if g is not None and not g.is_empty]
        self.kinds = {}
        for g, k in parts:
            self.kinds[k] = self.kinds.get(k, 0) + 1
        self.tree = STRtree(self.geoms) if self.geoms else None
        self.hits = 0

    def __call__(self, x, y):
        if self.tree is None:
            return False
        from shapely.geometry import Point
        p = Point(x, y)
        if any(self.geoms[i].contains(p) for i in self.tree.query(p)):
            self.hits += 1
            return True
        return False


def door_points(blds, pts, reach=15.0):
    """[(x, y)] on the facade nearest each shop, cafe and station (its door, as far as open data tell)."""
    if not blds:
        return []
    from shapely.geometry import Point
    from shapely.strtree import STRtree
    rings = [b["poly"].exterior for b in blds]
    tree = STRtree(rings)
    out = []
    for x, y, kind, *_ in pts:
        if kind not in ("shop", "cafe", "station"):
            continue
        p = Point(x, y)
        near = [rings[i] for i in tree.query(p.buffer(reach))]
        if not near:
            continue
        ring = min(near, key=lambda r: r.distance(p))
        if ring.distance(p) > reach:
            continue
        q = ring.interpolate(ring.project(p))
        out.append((q.x, q.y))
    return out


def keep_outs(mdir, geo, pts, blds, lu, log=print):
    """KeepOut of a map: its crosswalks (stoplines.crossings, buffered CROSSING_BUFFER), OSM building entrances and
    the facade points nearest shops (DOOR_R) and OSM's cycle tracks (real/cycletracks.json, CYCLE_TRACK_BUFFER)."""
    from shapely.geometry import LineString, Point, Polygon
    parts = []
    mdir = Path(mdir)
    try:
        from . import stoplines
        for poly in stoplines.crossings(mdir, log=lambda m: None) if (mdir / "map.xodr").exists() else []:
            try:
                g = Polygon([(px, -py) for px, py in poly])     # OpenDRIVE y -> CARLA y
                parts.append(((g if g.is_valid else g.buffer(0)).buffer(CROSSING_BUFFER), "crossings"))
            except ValueError:
                continue
    except Exception as err:  # noqa: BLE001 - without crosswalks: only doors and cycle tracks
        log(f"scenery: parked bikes: crosswalks not read ({type(err).__name__}: {err})")
    for lat, lon in (lu or {}).get("entrances", []):
        parts.append((Point(*geo.to_carla(lat, lon)).buffer(DOOR_R), "doors"))
    for x, y in door_points(blds, pts):
        parts.append((Point(x, y).buffer(DOOR_R), "doors"))
    ct = mdir / "real" / "cycletracks.json"
    if ct.exists():
        try:
            from . import cycletracks
            for line, _two in cycletracks.lines_of(json.loads(ct.read_text())["ways"], geo.to_carla):
                if len(line) >= 2:
                    parts.append((LineString(line).buffer(CYCLE_TRACK_BUFFER), "cycle tracks"))
        except (OSError, ValueError, KeyError) as err:
            log(f"scenery: parked bikes: cycle tracks not read ({err})")
    return KeepOut(parts)


def bike_mesh(cat, *key, profile=None):
    """A city bike for a spot (repeatable), by the country's profile (default the Netherlands): a share of CARLA's
    own bikes (carla_bikes, when the catalogue has them), else its share of city e-bikes (step-through; a catalogue
    without them gives an ordinary bike), its blue-tyre (subscription bike) share, its share of diamond frames, colour by its shares.
    None when the catalogue lacks them."""
    prof = profile or BIKE_PROFILES["NL"]
    u = _rng(*key, "carla")
    if prof.get("carla") and u < prof["carla"]:
        own = sorted(n for n in getattr(cat, "by_name", {}) if n.startswith("parked/"))
        if own:     # which one from the same draw (a second crc32 of the key would follow the first: CRC is linear)
            return own[min(len(own) - 1, int(u / prof["carla"] * len(own)))]
    e = _rng(*key, "ebike")
    if e < prof.get("ebike", 0.0):
        u, acc, col = e / prof["ebike"], 0.0, EBIKE_COLOURS[0]
        for c, share in zip(EBIKE_COLOURS, EBIKE_COLOUR_SHARE):
            acc += share
            if u < acc:
                col = c
                break
        if "SM_CC_NL_Bike_E_" + col in cat:
            return "SM_CC_NL_Bike_E_" + col
    men = _rng(*key, "frame") < prof.get("men", BIKE_MEN)
    pre = "SM_CC_NL_BikeMen_" if men else "SM_CC_NL_Bike_"
    if _rng(*key, "swap") < prof.get("bluetyre", BIKE_BLUETYRE):      # the draw's key stays: same bikes as before
        name = pre + "BlueTyre"
    else:
        u, acc, col = _rng(*key, "colour"), 0.0, BIKE_COLOURS[0]
        for c, share in zip(BIKE_COLOURS, prof.get("colours", BIKE_COLOUR_SHARE)):
            acc += share
            if u < acc:
                col = c
                break
        name = pre + col
    return name if name in cat else None


def bike_fits(pl, taken, free, x, y, yaw, z, keep=None):
    """A parked bike (1.9 x 0.7 m) fits here: off the lanes and buildings, clear of other props, out of the
    keep-outs (KeepOut: crosswalks, doors, cycle tracks). Other bikes: BikeSpace."""
    r = math.radians(yaw)
    ux, uy = math.cos(r), math.sin(r)
    pts = [(x + ux * t, y + uy * t) for t in (-0.75, 0.0, 0.75)]
    return all(free(px, py, 0.2) and taken.free(px, py, 0.3) and not (keep and keep(px, py)) for px, py in pts)


def bike_parts(cat, name, pivot=False):
    """The parts (BIKE_PARTS boxes) of a parked bike mesh: our NL bikes by their measured boxes, CARLA's own and any
    other by their bounding box (the catalogue's ext and off) from the ground up. In the frame scenery places a bike
    by (scenery.Catalog.place: the bounding box's centre at the given point); pivot=True: about the mesh's pivot,
    where a scenery.json item stands."""
    entry = getattr(cat, "by_name", {}).get(name) if name else None
    if name is None or "_NL_Bike" in name or entry is None:
        parts = BIKE_PARTS
        off = ((min(p[0] for p in parts) + max(p[1] for p in parts)) / 2,
               (min(p[2] for p in parts) + max(p[3] for p in parts)) / 2)
    else:
        e, o = entry[1]["ext"], entry[1]["off"]
        parts, off = ((o[0] - e[0], o[0] + e[0], o[1] - e[1], o[1] + e[1], 0.0, o[2] + e[2]),), o
    if pivot:
        return parts
    return tuple((u0 - off[0], u1 - off[0], v0 - off[1], v1 - off[1], z0, z1) for u0, u1, v0, v1, z0, z1 in parts)


def _rects_meet(a, b, gap=0.0):
    """Two rectangles (four corners each, in order) come closer than gap (separating axes)."""
    for poly in (a, b):
        for k in (0, 1):
            ex, ey = poly[k + 1][0] - poly[k][0], poly[k + 1][1] - poly[k][1]
            L = math.hypot(ex, ey) or 1.0
            nx, ny = -ey / L, ex / L
            pa = [px * nx + py * ny for px, py in a]
            pb = [px * nx + py * ny for px, py in b]
            if max(pa) + gap <= min(pb) or max(pb) + gap <= min(pa):
                return False
    return True


class BikeSpace:
    """The parked bikes placed so far, each as its parts (bike_parts) turned to its yaw, so that a new bike goes only
    where none of its parts comes within BIKE_GAP of another bike's part at the same height (a handlebar may reach
    over a neighbour's wheel, not into its saddle or bars), nor of a bike stand's hoop (add_fixed: HOOP_PARTS), nor
    into a building (walls: footprints, shapely polygons); cover(x, y) says where bikes may stand at all
    (ground_cover; None: anywhere)."""

    def __init__(self, cover=None, cell=2.5, walls=None):
        self.cover, self.cell, self.grid, self.bikes = cover, cell, {}, 0
        self.walls = self.wall_tree = None
        if walls:
            try:
                from shapely.strtree import STRtree
                self.walls = [w for w in walls if w is not None and not w.is_empty]
                self.wall_tree = STRtree(self.walls) if self.walls else None
            except ImportError:
                pass

    @staticmethod
    def shape(parts, x, y, yaw, z=0.0):
        """[(four corners, z0, z1)] of the parts of a bike at (x, y) on ground z, turned yaw degrees (CARLA: v at
        yaw + 90)."""
        r = math.radians(yaw)
        c, s = math.cos(r), math.sin(r)
        return [([(x + c * u - s * v, y + s * u + c * v) for u, v in ((u0, v0), (u1, v0), (u1, v1), (u0, v1))],
                 z + z0, z + z1) for u0, u1, v0, v1, z0, z1 in parts]

    @staticmethod
    def reach(parts):
        return max(math.hypot(max(abs(p[0]), abs(p[1])), max(abs(p[2]), abs(p[3]))) for p in parts)

    def clashes(self, parts, x, y, yaw, z=0.0, gap=BIKE_GAP):
        mine, R = self.shape(parts, x, y, yaw, z), self.reach(parts)
        cx, cy = int(x // self.cell), int(y // self.cell)
        for i in (-1, 0, 1):
            for j in (-1, 0, 1):
                for ox, oy, oR, other in self.grid.get((cx + i, cy + j), ()):
                    if math.hypot(ox - x, oy - y) > R + oR + gap:
                        continue
                    for a, az0, az1 in mine:
                        for b, bz0, bz1 in other:
                            if az0 < bz1 and bz0 < az1 and _rects_meet(a, b, gap):
                                return True
        return self.in_wall(mine)

    def in_wall(self, shape):
        """A part of a bike (BikeSpace.shape) reaches into a building's footprint (more than 1 cm: a bike may touch
        the wall it leans on)."""
        if self.wall_tree is None:
            return False
        from shapely.geometry import Polygon
        for corners, _z0, _z1 in shape:
            g = Polygon(corners)
            for k in self.wall_tree.query(g):
                w = self.walls[k]
                if w.intersects(g) and w.intersection(g).area > 5e-4:
                    return True
        return False

    def add(self, parts, x, y, yaw, z=0.0):
        self.grid.setdefault((int(x // self.cell), int(y // self.cell)), []).append(
            (x, y, self.reach(parts), self.shape(parts, x, y, yaw, z)))
        self.bikes += 1

    def add_fixed(self, parts, x, y, yaw, z=0.0):
        """Something bikes keep off but which is no bike (a bike stand's hoop)."""
        self.grid.setdefault((int(x // self.cell), int(y // self.cell)), []).append(
            (x, y, self.reach(parts), self.shape(parts, x, y, yaw, z)))

    def __len__(self):
        return self.bikes


def ground_cover(pl, geo, bbox, blds=(), margin=GROUND_MARGIN, cell=SUPPORT_CELL):
    """(x, y) -> a parked bike may stand there: inside the map's box (bbox [south, west, north, east], margin m in:
    a twin's ground tiles and a generated map's ground grid end there) and within a SUPPORT_CELL of the map's other
    scenery (an item placed before the bikes, or a building), so that none stands on a plain the map left bare.
    None without a box."""
    if not bbox or geo is None:
        return None
    corners = [geo.to_carla(la, lo) for la, lo in ((bbox[0], bbox[1]), (bbox[0], bbox[3]), (bbox[2], bbox[3]),
                                                   (bbox[2], bbox[1]))]
    xs, ys = [c[0] for c in corners], [c[1] for c in corners]
    try:
        from shapely.geometry import Point, Polygon
        from shapely.prepared import prep
        box = Polygon(corners).buffer(-margin)
        g = prep(box) if not box.is_empty else None

        def in_box(x, y):
            return g is not None and g.contains(Point(x, y))
    except ImportError:         # the box's bounds then (the map's box is nearly square to CARLA's axes)
        def in_box(x, y):
            return min(xs) + margin <= x <= max(xs) - margin and min(ys) + margin <= y <= max(ys) - margin
    support = set()
    for it in pl.items:
        if it is not None:
            support.add((int(it[1] // cell), int(it[2] // cell)))
    for b in blds or ():
        x0, y0, x1, y1 = b["poly"].bounds
        for kx in range(int(x0 // cell), int(x1 // cell) + 1):
            for ky in range(int(y0 // cell), int(y1 // cell) + 1):
                support.add((kx, ky))

    def cover(x, y):
        if not in_box(x, y):
            return False
        kx, ky = int(x // cell), int(y // cell)
        return any((kx + i, ky + j) in support for i in (-1, 0, 1) for j in (-1, 0, 1))
    return cover


def bike_walls(mdir, blds):
    """The footprints no parked bike may reach into: the buildings the scenery places (blds) and, on a baked twin, its
    own (twin_buildings.json, passages under buildings cut out: clipcheck.load_buildings), which can differ from
    them (2026-12-20: 149 of TU/e's bikes reached into a twin wall)."""
    walls = [b["poly"] for b in blds or () if b.get("poly") is not None]
    try:
        from shapely.geometry import Polygon
        from . import clipcheck, inbuildings
        fp = inbuildings.footprints_path(mdir) if mdir else None
        if fp is not None and fp.name == "twin_buildings.json":
            for *_bounds, ring in clipcheck.load_buildings(fp):
                g = Polygon(ring)
                walls.append(g if g.is_valid else g.buffer(0))
    except (ImportError, OSError, ValueError):
        pass
    return walls


def wheel_shift(cat, name):
    """How far (m, along yaw + 90) a bike's bounding-box centre lies from where an NL bike's would be with its wheels
    in the same plane: spots are an NL bike's box centre (0.12 m to its lean side of its wheels), so a CARLA bike,
    upright with its box centred on its wheels, moves by the difference, and stands in a row at the row's pitch
    (before 2026-12-20 its wheels stood 0.58 m from an NL neighbour's in a row of 0.70 m)."""
    if name is None or "_NL_Bike" in name:
        return 0.0
    parts = bike_parts(cat, name, pivot=True)
    return (min(p[2] for p in parts) + max(p[3] for p in parts)) / 2 - _NL_OFF_V


_NL_OFF_V = (min(p[2] for p in BIKE_PARTS) + max(p[3] for p in BIKE_PARTS)) / 2


def _shifted(spot, dv):
    x, y, yaw, z = spot
    r = math.radians(yaw + 90.0)
    return x + math.cos(r) * dv, y + math.sin(r) * dv, yaw, z


def place_bike(pl, cat, taken, x, y, yaw, z, key, out, where, profile=None, space=None, tries=(), avoid=None):
    """A parked bike at (x, y, yaw, z), or at the first of tries [(x, y, yaw, z)] where it fits: on the map's ground
    (space.cover) and clear of the bikes there (space: BikeSpace; a CARLA bike that does not fit gives way to an NL
    one). The mesh is chosen by key; avoid: a mesh the row already has twice in a row (drawn again, once: owners'
    bikes are mixed, and a third black omafiets in a row is chance, a fourth looks copied). Returns whether one was
    placed."""
    mesh = bike_mesh(cat, *key, profile=profile)
    if mesh is not None and mesh == avoid:
        mesh = bike_mesh(cat, *key, "again", profile=profile) or mesh
    if mesh is None:
        return False
    spots = [(x, y, yaw, z)] + list(tries)
    if space is not None:
        if space.cover is not None and not space.cover(x, y):
            out["no_ground"] = out.get("no_ground", 0) + 1
            return False
        meshes = [mesh] + ([n for n in [bike_mesh(cat, *key, profile=dict(profile or BIKE_PROFILES["NL"], carla=0.0))]
                            if n and n != mesh] if mesh.startswith("parked/") else [])
        for m_ in meshes:
            parts = bike_parts(cat, m_)
            dv = wheel_shift(cat, m_)
            spot = next((sp for sp in (_shifted(s_, dv) for s_ in spots)
                         if not space.clashes(parts, sp[0], sp[1], sp[2], sp[3] or 0.0)), None)
            if spot is not None:
                mesh, (x, y, yaw, z) = m_, spot
                space.add(parts, x, y, yaw, z or 0.0)
                break
        else:
            out["clash"] = out.get("clash", 0) + 1
            return False
    else:
        x, y, yaw, z = _shifted((x, y, yaw, z), wheel_shift(cat, mesh))
    pl.add("furniture", mesh, x, y, yaw, 1.0, z=z, prov=("generated", "parked_bikes"))
    if space is None:       # without a BikeSpace the bikes keep each other off by these circles
        r = math.radians(yaw)
        for t in (-0.6, 0.0, 0.6):
            taken.add(x + math.cos(r) * t, y + math.sin(r) * t, 0.3)
    out[where] = out.get(where, 0) + 1
    if "BlueTyre" in mesh:
        out["bluetyre"] = out.get("bluetyre", 0) + 1
    if mesh.startswith("parked/"):
        out["carla_bikes"] = out.get("carla_bikes", 0) + 1
    return True


def _along(x, y, yaw, d):
    r = math.radians(yaw)
    return x + math.cos(r) * d, y + math.sin(r) * d


def rack_rows(pl, cat, taken, free, racks, near, share, out, budget, profile=None, keep=None, space=None):
    """The bikes of OSM's bicycle parking: capacity (default 10, at most RACK_MAX_BIKES) x RACK_OCCUPANCY of its
    context x share (1 in the profile's "full" contexts), in pairs of rows of RACK_ROW nose to nose along the parking
    area's long side (else the nearest stand's hoops, else east-west): a bike every RACK_PITCH m, each up to
    ROW_JITTER m forward or back, RACK_NOSE_GAP between the two rows' front tyres, RACK_AISLE behind each pair; pairs
    on alternating sides of the park's point. Returns the bikes placed."""
    full = (profile or {}).get("full", ())
    space = space if space is not None else BikeSpace()

    def wanted(x0, y0, cap):
        ctx = near.context(x0, y0)
        return min(cap or RACK_DEFAULT_CAPACITY, RACK_MAX_BIKES) * RACK_OCCUPANCY.get(ctx, 0.5) * \
            (1.0 if ctx in full else share)
    # more wanted than the budget: every park thinned alike (not the first ones full and the rest empty)
    scale = min(1.0, budget / max(1e-9, sum(wanted(r[0], r[1], r[2]) for r in racks)))
    placed = 0
    stands = [(it[1], it[2], it[4]) for it in pl.items
              if pl_name(pl, it[0]).startswith(("SM_CC_NL_Nietje", "SM_BikeParking"))]
    half = (1.88 + 2 * ROW_JITTER + RACK_NOSE_GAP) / 2      # a row's bike centres from its pair's rack line
    pair = 2 * (half + 0.94) + RACK_AISLE
    for rack in racks:
        x0, y0, cap, yaw0 = rack[:4]
        if placed >= budget:
            break
        n = int(round(wanted(x0, y0, cap) * scale))
        n -= sum(1 for it in pl.items if (it[6] == "furniture" and math.hypot(it[1] - x0, it[2] - y0) <= 4.0
                                          and "Bike" in pl_name(pl, it[0]) and "Parking" not in pl_name(pl, it[0])))
        if n <= 0:
            continue
        if yaw0 is None:
            near_stand = min(stands, key=lambda s: (s[0] - x0) ** 2 + (s[1] - y0) ** 2, default=None)
            yaw0 = near_stand[2] if near_stand and math.hypot(near_stand[0] - x0, near_stand[1] - y0) < 4.0 else 0.0
        r = math.radians(yaw0)
        ux, uy, vx, vy = math.cos(r), math.sin(r), -math.sin(r), math.cos(r)
        k, j = 0, 0
        while k < n and j < 20 and placed < budget:
            off = ((j + 1) // 2) * pair * (1 if j % 2 else -1)
            for side in (1, -1):        # +1: the row facing +v (yaw0 + 90), behind the rack line; -1 the other
                row = []
                for i in range(RACK_ROW):
                    if k >= n or placed >= budget:
                        break
                    t = (i - (RACK_ROW - 1) / 2) * RACK_PITCH
                    fwd = 2 * ROW_JITTER * _rng(round(x0, 1), round(y0, 1), j, side, i, "fwd")   # pushed in by hand
                    d = off - side * (half - fwd)
                    x, y = x0 + ux * t + vx * d, y0 + uy * t + vy * d
                    yaw = yaw0 + 90.0 * side
                    z = pl.ground(x, y)
                    if pl.on_lane(x, y, z) or not bike_fits(pl, taken, free, x, y, yaw, z, keep):
                        continue
                    if place_bike(pl, cat, taken, x, y, yaw + (_rng(x, y, "a") - 0.5) * 4, z,
                                  (round(x, 1), round(y, 1)), out, "bike parks", profile, space,
                                  tries=[(x, y, yaw, z)], avoid=_twice(row)):
                        k += 1
                        placed += 1
                        row.append(pl_name(pl, pl.items[-1][0]))
                    else:
                        row.append(None)
            j += 1
    return placed


FACADE_STYLES = (       # (name, angle to the wall deg, spacing along it m, centre's distance from the wall m)
    ("parallel", 0.0, 2.0, LEAN_REACH + 0.05),          # leaning towards the wall on its kickstand, bars clear of it
    ("angled", 40.0, 0.9, 0.2 + 0.95 * math.sin(math.radians(40.0))),
    ("nose-in", 85.0, 0.75, 0.15 + 0.95))         # nose-in closer than 0.75 m: the handlebars clip (BIKE_PARTS)
WALL_STEPS = (0.1, 0.2, 0.3)    # m further out from the wall for a facade bike whose parts would reach into it
STAND_REST = tuple(round(0.12 + 0.02 * k, 2) for k in range(15))    # m from its hoop a stand's bike tries, nearest
# first: it leans onto the hoop (its kickstand side towards it) and stands at the first distance where no part goes
# into the hoop or a neighbour, as it is or moved by STAND_SHIFTS (2026-12-20: 39 of TU/e's stand bikes went into
# their hoop)


def _twice(row):
    """The mesh of a row's last two bikes when they are the same (place_bike's avoid), else None."""
    return row[-1] if len(row) >= 2 and row[-1] is not None and row[-1] == row[-2] else None


def facade_style(key, styles):
    """(name, angle, spacing, distance) of a facade row, by the profile's shares (parallel, angled, nose-in)."""
    u, acc = _rng(key, "style"), 0.0
    for st, share in zip(FACADE_STYLES, styles):
        acc += share
        if u < acc:
            return st
    return FACADE_STYLES[0]


def walkway_free(free, x, y, nx, ny, depth):
    """A walkway of WALKWAY_CLEAR m stays beside a bike reaching depth m out from the wall at (x, y) on the wall
    (outward normal nx, ny): its far edge is off the lanes and buildings."""
    d = depth + WALKWAY_CLEAR
    return free(x + nx * d, y + ny * d, 0.2) and free(x + nx * (depth + WALKWAY_CLEAR / 2),
                                                      y + ny * (depth + WALKWAY_CLEAR / 2), 0.2)


NOT_PLACES = ("bluetyre", "carla_bikes", "no_walkway", "no_ground", "clash")    # parked_bikes counts, not places


def parked_bikes(pl, cat, blds, near, taken, free, max_bikes=6000, share=1.0, racks=(), profile=None, keep=None,
                 space=None):
    """Bikes in the bike stands (by the stands' context: stations nearly full), in OSM's bike parks to their
    capacity (rack_rows), in rows against facades near stations, campus buildings, shops and cafes (and a few at
    homes: the profile's "at"; parallel, angled or nose-in by its "styles", each only where a walkway stays free),
    and against some lamp posts near shops; share (bike_share) thins all of it where few people cycle; profile
    (bike_profile, default the Netherlands) sets where and what; keep (KeepOut) where none stands; space (BikeSpace,
    with the map's ground_cover) keeps every bike off its neighbours and on the map's ground.
    Returns {where: count} (and "no_ground", "clash": spots left empty for those reasons)."""
    out = {}
    prof = profile or BIKE_PROFILES["NL"]
    space = space if space is not None else BikeSpace()
    at = prof.get("at", BIKES_AT)
    if bike_mesh(cat, 0, profile=prof) is None and bike_mesh(cat, 0) is None:
        return out
    total = 0
    # 1. in the stands: on both sides of each hoop of our nietjes (the row runs along the stand's x); stands and bike
    # parks get at most STANDS_SHARE and PARKS_SHARE of max_bikes (thinned alike), so facades keep the rest
    stands = []
    for it in list(pl.items):
        name = pl_name(pl, it[0])
        if name.startswith("SM_CC_NL_Nietje_x"):
            ctx = near.context(it[1], it[2])
            stands.append((it, int(name.rsplit("x", 1)[1]), (1.0 if ctx in prof.get("full", ()) else share)
                           * STAND_OCCUPANCY.get("shop" if ctx == "cafe" else ctx, 0.5)))
    f_st = min(1.0, STANDS_SHARE * max_bikes / max(1e-9, sum(2 * n * occ for _, n, occ in stands)))
    for it in pl.items:         # every stand's hoops first: no bike of any kind goes into one
        name = pl_name(pl, it[0]) if it is not None else ""
        if name.startswith("SM_CC_NL_Nietje_x"):
            r = math.radians(it[4])
            n = int(name.rsplit("x", 1)[1])
            for k in range(n):
                off = (k - (n - 1) / 2) * HOOP_PITCH
                space.add_fixed(HOOP_PARTS, it[1] + math.cos(r) * off, it[2] + math.sin(r) * off, it[4], it[3])
    for it, n, occ in stands:
        occ *= f_st
        r = math.radians(it[4])
        ux, uy = math.cos(r), math.sin(r)
        for k in range(n):
            off = (k - (n - 1) / 2) * HOOP_PITCH
            hx, hy = it[1] + ux * off, it[2] + uy * off
            for side in (-1, 1):
                if _rng(it[1], it[2], k, side * 0.2) >= occ or total >= max_bikes:
                    continue
                # on this side of the hoop, its kickstand side (left, yaw - 90) towards the hoop: the two bikes of a
                # hoop face opposite ways, each leaning onto it
                yaw = it[4] + 90.0 + (180.0 if side > 0 else 0.0)
                spots = [(*_along(hx + ux * side * d, hy + uy * side * d, yaw, du), yaw, it[3])
                         for d in STAND_REST for du in STAND_SHIFTS]
                x, y = spots[0][0], spots[0][1]
                total += place_bike(pl, cat, taken, x, y, yaw, it[3], (round(x, 1), round(y, 1)), out,
                                    "stands", prof, space, spots[1:])
    # 1b. OSM's bike parks to their capacity
    total += rack_rows(pl, cat, taken, free, racks, near, share, out,
                       min(int(PARKS_SHARE * max_bikes), max_bikes - total), prof, keep, space)
    # 2. against facades: walk each building edge that faces a pavement (in a repeatable random order: a map with
    # more than max_bikes has them thinned everywhere, not only in its last buildings)
    order = sorted(range(len(blds)), key=lambda i: _rng(round(blds[i]["poly"].centroid.x),
                                                        round(blds[i]["poly"].centroid.y), "order"))
    for b in (blds[i] for i in order):
        if total >= max_bikes:
            break
        poly = b["poly"]
        ring = list(poly.exterior.coords)
        if poly.exterior.is_ccw is False:
            ring = ring[::-1]
        for (ax, ay), (bx, by) in zip(ring, ring[1:]):
            L = math.hypot(bx - ax, by - ay)
            if L < 3.0:
                continue
            ex, ey = (bx - ax) / L, (by - ay) / L
            nx, ny = ey, -ex           # outward normal of a counter-clockwise ring
            mx, my = (ax + bx) / 2 + nx * 0.5, (ay + by) / 2 + ny * 0.5
            ctx = near.context(mx, my)
            chance, lo, hi = at.get(ctx, BIKES_AT[ctx])
            key = (round(mx), round(my))
            if _rng(key, "cluster") >= chance * share:
                continue
            style, angle, step, dist = facade_style(key, prof.get("styles", (1.0, 0.0, 0.0)))
            k = lo + int(_rng(key, "n") * (hi - lo + 1))
            depth = dist + 0.95 * math.sin(math.radians(angle)) + 0.35 * math.cos(math.radians(angle))
            mx0, my0 = (ax + bx) / 2, (ay + by) / 2
            if angle and not walkway_free(free, mx0, my0, nx, ny, depth):      # too narrow for this row: parallel
                style, angle, step, dist = FACADE_STYLES[0]
                depth = dist + 0.35
            span = (k - 1) * step + 1.9 * math.cos(math.radians(angle)) + 0.7
            start = _rng(key, "start") * max(0.0, L - span)
            yaw = math.degrees(math.atan2(-ny, -nx)) + 90.0 - angle   # the wall on the bike's left (kickstand side)
            row = []
            for i in range(k):
                t = start + 0.35 + 0.95 * math.cos(math.radians(angle)) + i * step
                if t > L - 0.3 or total >= max_bikes:
                    break
                wx, wy = ax + ex * t, ay + ey * t
                x, y = wx + nx * dist, wy + ny * dist
                z = pl.ground(x, y)
                if not walkway_free(free, wx, wy, nx, ny, depth):
                    out["no_walkway"] = out.get("no_walkway", 0) + 1
                    continue
                if not bike_fits(pl, taken, free, x, y, yaw, z, keep):
                    continue
                got = place_bike(pl, cat, taken, x, y, yaw + (_rng(key, i, "a") - 0.5) * 10, z,
                                 (round(x, 1), round(y, 1)), out, "facades", prof, space,
                                 [(x, y, yaw, z)] + [(x + nx * s_, y + ny * s_, yaw, z) for s_ in WALL_STEPS],
                                 avoid=_twice(row))
                total += got
                row.append(pl_name(pl, pl.items[-1][0]) if got else None)
    # 3. against lamp posts near shops and cafes
    for it in list(pl.items):
        if it[6] != "lamp" or total >= max_bikes or near.context(it[1], it[2]) not in ("shop", "cafe"):
            continue
        if _rng(it[1], it[2], "lampbike") >= prof.get("lamp", LAMP_BIKE) * 4 * share:
            continue
        yaw = _rng(it[2], it[1]) * 360
        r = math.radians(yaw + 90)
        x, y = it[1] + math.cos(r) * 0.45, it[2] + math.sin(r) * 0.45
        if bike_fits(pl, taken, free, x, y, yaw, it[3], keep):
            total += place_bike(pl, cat, taken, x, y, yaw, it[3], (round(x, 1), round(y, 1)), out, "lamp posts",
                                prof, space)
    return out


# --- shop signs -----------------------------------------------------------------------------------------------------

def shop_signs(pl, cat, blds, pts, height=3.2, reach=10.0):
    """A fascia sign on the facade nearest each shop / cafe POI (within reach m), facing out, at `height` above the
    ground; one per building edge. Returns the count."""
    from shapely.geometry import Point
    from shapely.strtree import STRtree
    if not blds or not any(f"SM_CC_NL_ShopSign_{k}" in cat for k in ("cafe", "winkel")):
        return 0
    polys = [b["poly"] for b in blds]
    tree = STRtree(polys)
    used, n = set(), 0
    for x, y, kind, tags in pts:
        if kind == "station":
            continue
        key = next((k for (tk, tv), k in SIGN_OF.items() if tags.get(tk) == tv), "winkel")
        mesh = f"SM_CC_NL_ShopSign_{key}"
        if mesh not in cat:
            continue
        p = Point(x, y)
        cand = [i for i in tree.query(p.buffer(reach))]
        if not cand:
            continue
        i = min(cand, key=lambda j: polys[j].exterior.distance(p))
        poly = polys[i]
        if poly.exterior.distance(p) > reach:
            continue
        ring = list(poly.exterior.coords)
        if poly.exterior.is_ccw is False:
            ring = ring[::-1]
        best = min(range(len(ring) - 1), key=lambda k: _seg_dist(ring[k], ring[k + 1], (x, y)))
        if (i, best) in used:
            continue
        (ax, ay), (bx, by) = ring[best], ring[best + 1]
        L = math.hypot(bx - ax, by - ay)
        if L < 3.2:
            continue
        used.add((i, best))
        ex, ey = (bx - ax) / L, (by - ay) / L
        nx, ny = ey, -ex
        t = max(1.6, min(L - 1.6, (x - ax) * ex + (y - ay) * ey))
        sx, sy = ax + ex * t + nx * 0.02, ay + ey * t + ny * 0.02
        yaw = math.degrees(math.atan2(ny, nx)) + 90.0       # the face (mesh Unreal -y) out of the wall
        pl.add("furniture", mesh, sx, sy, yaw, 1.0, z=pl.ground(sx, sy) + height - 0.3,
               prov=("inferred", "shop_signs"))
        n += 1
    return n


def _seg_dist(a, b, p):
    ax, ay = a
    bx, by = b
    px, py = p
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy or 1e-9
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
    return math.hypot(ax + t * dx - px, ay + t * dy - py)


# --- the hook ---------------------------------------------------------------------------------------------------

def add_to_scenery(pl, cat, cmap, carla, geo, mc, sc, mdir, blds, region, bgt_data, free, log=print, iso3=None):
    """streetlook.add_to_scenery calls this: stone roads, grime and litter, parked bikes, shop signs, screens and the
    generated signage of the country iso3 (signage.py)."""
    said = []
    rdir = Path(mdir) / "real"
    try:
        data = osm_streetlife(mc["bbox"], rdir / "osm_streetlife.json")
    except Exception as err:  # noqa: BLE001 - without POIs: no shop context, no signs, no OSM stone roads
        log(f"scenery: OSM shops and paved roads not read ({type(err).__name__}: {err})")
        data = {"elements": []}
    pts = pois(data, geo)
    near = Near(pts)
    near.points = lambda kinds: [(x, y, k) for x, y, k, _ in pts if k in kinds]
    ways = [e for e in data.get("elements", []) if e.get("type") == "way" and (e.get("tags") or {}).get("surface")]
    xodr = Path(mdir) / "map.xodr"
    built_in = level_paving(xodr) if xodr.exists() else set()
    if built_in:        # a twin baked with its brick and sett roads in the road surface: no overlays on top
        said.append("stone roads in the level itself (" + ", ".join(sorted(built_in)) + ")")
    elif _on(sc, "stone_roads") and xodr.exists():
        got = stone_roads(pl, cat, cmap, carla, geo, xodr, bgt_data, ways, region)
        for k, v in got.items():
            pl.counts[f"surface_{k}"] = v
        if got:
            said.append("stone roads " + ", ".join(f"{k} {v} strips" for k, v in sorted(got.items())))
    taken = Taken(pl)
    if _on(sc, "grime"):
        try:
            from .streetlook import stone_paved
            stone = stone_paved(mdir, geo.to_carla)
        except Exception as err:  # noqa: BLE001 - without it, grime on every kerb as before
            log(f"scenery: stone-paved roads not read for the grime ({type(err).__name__}: {err})")
            stone = None
        got = grime_and_litter(pl, cat, cmap, carla, near, taken, bool(mc.get("lefthand")), skip=stone)
        for k, v in got.items():
            pl.counts[f"grime_{k}"] = v
        if got:
            said.append("grime " + ", ".join(f"{k} {v}" for k, v in sorted(got.items())))
    bikes = sc.get("parked_bikes", "auto")
    if bikes not in (False, "off", None):
        lu = None
        try:        # OSM's bike parks and campus areas (landuse.py's cache; the trial fetches it before the scenery)
            from . import landuse
            lp = rdir / "landuse.json"
            lu = json.loads(lp.read_text()) if lp.exists() else None
        except (OSError, ValueError):
            lu = None
        near.campus = campus_test(lu, geo)
        share = 1.0 if (bikes is True or region == "NL") else bike_share(iso3, mc["bbox"])
        prof = bike_profile(iso3, region)
        own = carla_bikes(cat)
        try:
            keep = keep_outs(mdir, geo, pts, blds, lu, log)
        except ImportError:         # no shapely: no keep-outs (the lanes and buildings still hold)
            keep = None
        skipped = {}
        space = BikeSpace(ground_cover(pl, geo, mc.get("bbox"), blds), walls=bike_walls(mdir, blds))
        racks = bike_racks(lu, geo, skipped)
        if space.cover is not None:     # landuse.json reaches past the map's box: its bike parks there stay empty
            inside = [r for r in racks if space.cover(r[0], r[1])]
            if len(inside) < len(racks):
                skipped["outside"] = len(racks) - len(inside)
            racks = inside
        got = parked_bikes(pl, cat, blds, near, taken, free, share=share, racks=racks, profile=prof, keep=keep,
                           space=space)
        for k, v in got.items():
            pl.counts[f"bikes_{k.replace(' ', '_')}"] = v
        if got:
            notes = [f"profile {prof['name']}", f"cycling x{share:.2f}"]
            if own:
                notes.append("CARLA bikes " + ", ".join(n.split("/", 1)[1] for n in own))
            if skipped.get("indoor"):
                notes.append(f"{skipped['indoor']} indoor bike parks left out")
            if skipped.get("outside"):
                notes.append(f"{skipped['outside']} bike parks off the map's ground left out")
            if keep is not None and keep.kinds:
                notes.append("kept out of " + ", ".join(f"{v} {k}" for k, v in sorted(keep.kinds.items())))
            said.append(f"{sum(v for k, v in got.items() if k not in NOT_PLACES)} "
                        "parked bikes (" + ", ".join(f"{k} {v}" for k, v in sorted(got.items())) + "; "
                        + "; ".join(notes) + ")")
    from . import screens, signage   # big screens and vertical shop signs; generated signage in the local language
    loc, used = signage.locale(iso3), {}
    said += screens.add_to_scenery(pl, cat, blds, pts, region, mc, sc, mdir, geo, log, loc=loc, used=used)
    got, fascias = signage.add_to_scenery(pl, cat, blds, pts, iso3, mc, sc, geo, used, log)
    said += got
    signs = sc.get("shop_signs", "auto")
    if region == "NL" and not fascias and (signs is True or (signs == "auto" and mc.get("carla_level"))):
        n = shop_signs(pl, cat, blds, pts)      # the older generic boards (a server without the round-4 props)
        pl.counts["shop_signs"] = n
        said.append(f"{n} shop signs on the facades of {len(pts)} shops, cafes and stations")
    if said:
        log("scenery: street life: " + "; ".join(said))
