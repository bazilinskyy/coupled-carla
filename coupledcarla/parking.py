"""Parked cars along the kerbs and on car parks, as real streets have them.

Where cars park (map build time, `build()`, called by scenery.build; writes parked.json):

- Kerbs. Every road of the OpenDRIVE has a kerb on each side: the outer edge of its outermost lane (driving, cycle or
  parking lane; a side whose outer lane is a bus lane gets none). A side has parked cars where
  1. OSM tags the street's side: `parking:left/right/both` = lane | street_side | on_kerb | half_on_kerb | yes |
     separate (the 2022 scheme) or `parking:lane:<side>` = parallel | diagonal | perpendicular | marked (the old
     one), with `...:orientation`; `no`, `no_parking`, `no_stopping` (also as `:restriction` or `parking:condition`)
     mean none;
  2. else a parking area lies at that kerb: a BGT wegdeel "parkeervlak" in the Netherlands, or an OSM
     amenity=parking with parking=street_side/lane/layby; its depth across the road gives the orientation (under
     3.2 m parallel, under 4.3 m diagonal, else perpendicular);
  3. else a default by road class and region (DEFAULT_SIDE): the share of street sides with kerb parking, drawn per
     road side. Residential streets in Europe, North America and Oceania usually have parallel parking on one or
     both sides (0.8), unclassified streets 0.5, tertiary 0.4, secondary 0.15; primary roads and above none unless
     tagged; none on sides with two or more lanes in one direction; none in Japan (the Garage Act requires an
     off-street space for every car and forbids overnight kerb parking). In the Netherlands, where the BGT maps the
     parking strips, an untagged side without one keeps 0.3 of the default (parking on the carriageway itself).
  Never within 5 m of an intersection (Dutch RVV art. 24 and most European codes), 5 m of a pedestrian crossing or
  a fire hydrant, across a driveway (12 m of a service way from each end), 10 m of traffic signals or 12 m of a bus
  stop (OSM's bus_stop nodes, and on every map the stops the trial's buses
  use, transit.json: `bus_stop_zones`); never on a lane CARLA drives, rides or walks on (checked against
  the CARLA map, as all scenery), clear of trees, lamps, furniture, signs and buildings. An OpenDRIVE parking lane
  on a side is where its cars stand (centred in it; under 3.2 m wide parallel, under 4.3 m diagonal, else
  perpendicular).
- Baked levels (map.carla_level, e.g. the Eindhoven twin): the level's OpenDRIVE has its real lanes out to the kerb
  and its pavements as sidewalk lanes, so a car beside the outermost driving lane would stand on the pavement or
  block the lane SUMO drives. There kerb cars stand only in the OpenDRIVE's parking lanes (the twin has 10.7 km of
  them, mostly 2.5 m wide between the driving lane and the pavement), on shoulders 2.1-3.4 m wide where OSM tags
  parking or the region's default has it (BAKED_SHOULDER_M), and in lay-bys beyond the kerb (BGT/OSM street-side
  parking areas) with the whole car off every lane; crossings and traffic signals come from its crosswalk objects and
  dynamic signals. There is no map.osm: the parking tags, bus stops, hydrants and driveways come from Overpass
  (osm_streets, real/osm_streets.json). A tagged `no` empties a parking lane; in a region without default kerb
  parking (Japan) an untagged parking lane of the twin stays empty. A car parallel in a parking lane keeps
  TRAFFIC_MARGIN from the traffic side and may reach over the kerb by its mirror (kerb_fit); a wider car gives way to
  one that fits (Chooser.fit). Sides with no room are counted (side_no_room_*) for the twin's export to fix. Heights
  are the OpenDRIVE's (car parks: the terrain model's); tools/snap_scenery.py then stands the cars on the level's own
  ground, as it does the scenery (tools/rebuild_parked.py rebuilds only parked.json).
- Car parks: OSM amenity=parking areas (parking=surface or untagged; not multi-storey, underground or rooftop) and
  BGT parking surfaces at least 4.6 m wide away from the kerbs are filled with rows of perpendicular stalls
  (2.5 x 5 m, 6 m aisles).

How many (trial time, `scenery()`): every stall carries a random number u; it is occupied when u is below the
occupancy of its zone at the trial's local hour and day type (simulation.time; 08:00 on a weekday when unset), so the
same stalls fill first in every trial. The zone is the use of the buildings within 60 m (residential, centre or
mixed). Occupancy = PEAK[zone] x PRESENCE[zone][day][hour]: the share of a zone's peak parking demand present at that
hour, after CROW's presence percentages (aanwezigheidspercentages, CROW publication 381 "Toekomstbestendig
parkeren"): residents are all home at night and about half of them in the working day; shops and offices fill the
centre in the day and empty it at night. An assumption, not a measurement: `simulation.parked.occupancy` overrides it.

Cars: CARLA's static car meshes (data/parked_cars.json, measured per CARLA version by tools/parked_catalog.py),
spawned as static.prop.mesh scenery in cells around the participants like the rest (scenery.Scenery). A static mesh
has the paint it was made with, so the body type of each car is drawn from the register's fleet (fleet.py) and,
within a body type, the mesh whose paint matches the register's colour shares is preferred. CARLA 1.0's paints are
read from the meshes' materials (parked_cars.json "paint"); most of its parked cars keep their windows in a second
mesh with the same pivot ("glass"), placed with the body as a companion slot.

Plain cars with real plates (film80, 2026-12-23; simulation.parked.cars): on CARLA 1.0 most of these meshes
show their maker's emblem and all their plates read "CARLA" (California's design), and static.prop.mesh can change
neither. So in a trial that films, where the server mounts number plates (plates.py), the parked cars are vehicle actors standing still without
physics (ParkedCars): the plain models, the register's colours, the country's plates. Elsewhere, as in a live trial (the actors cost 20 ms a tick), a stall whose mesh has
an emblem gets a plain mesh (plain_stalls; data/vehicle_liveries.json "parked").
"""
import json
import math
import zlib
from collections import defaultdict
from pathlib import Path

from .geo import nearest_waypoint

DATA = Path(__file__).parent / "data"
VERSION = 2             # 2 (2026-12-22): car parks' stall grid LOT_MARGIN in from the lot's edges (lot_stalls)
# where a stall came from (parked.json slot index 7)
SOURCES = ("osm_tag", "bgt", "osm_area", "default", "lot_osm", "lot_bgt", "parking_lane")
LOT_SOURCES = ("lot_osm", "lot_bgt")
LOT_MARGIN = 0.2         # m: a car park's stalls lie this far inside its outline (parking.lot_stalls)

# static car meshes: name -> (body type as fleet.BODY_BLUEPRINTS, paint colour as fleet.COLORS, blueprints it stands
# for). CARLA 0.9.16's "parked" meshes (Town10's parked layer) and the whole-car meshes of the older models.
CARS_09 = {
    "SM_NissanPatrol2021_parked": ("suv", "maroon", ["vehicle.nissan.patrol_2021"]),
    "SM_TeslaM3_parked": ("sedan", "black", ["vehicle.tesla.model3"]),
    "SM_Mini2021_parked": ("hatchback", "red", ["vehicle.mini.cooper_s_2021"]),
    "SM_VolkswagenT2_2021_Parked": ("van", "blue", ["vehicle.volkswagen.t2_2021", "vehicle.volkswagen.t2"]),
    "SM_LincolnParked": ("sedan", "black", ["vehicle.lincoln.mkz_2020"]),
    "SM_MercedesCCC_Parked": ("coupe", "red", ["vehicle.mercedes.coupe_2020"]),
    "SM_FordCrown_parked": ("taxi", "taxi_yellow", ["vehicle.ford.crown"]),
    "SM_ChargerParked": ("us_sedan", "red", ["vehicle.dodge.charger_2020"]),
    "SM_AudiA2": ("hatchback", "blue", ["vehicle.audi.a2"]),
    "SM_VolkswagenBeetle": ("hatchback", "brown", []),
    "SM_BMWGrandTourer": ("mpv", "blue", ["vehicle.bmw.grandtourer"]),
    "SM_ChevroletImpala": ("us_sedan", "maroon", ["vehicle.chevrolet.impala"]),
    "SM_Citroen_C3": ("hatchback", "green", ["vehicle.citroen.c3"]),
    "SM_Cybertruck": ("pickup", "grey", ["vehicle.tesla.cybertruck"]),
    "SM_JeepWranglerRubicon": ("suv", "white", ["vehicle.jeep.wrangler_rubicon"]),
    "SM_SeatLeon": ("hatchback", "gold", ["vehicle.seat.leon"]),
    "SM_LincolnMkz2017_prop": ("sedan", "grey", ["vehicle.lincoln.mkz_2017"]),
    "SM_MercedesBenzCoupeC": ("coupe", "beige", ["vehicle.mercedes.coupe"]),
    "SM_MiniCooperS": ("hatchback", "silver", ["vehicle.mini.cooper_s"]),
    "SM_Mustang_prop": ("coupe", "red", ["vehicle.ford.mustang"]),
    "SM_NissanMicra": ("hatchback", "blue", ["vehicle.nissan.micra"]),
    "SM_NissanPatrolST": ("suv", "beige", ["vehicle.nissan.patrol"]),
    "SM_Tesla": ("sedan", "grey", ["vehicle.tesla.model3"]),
}
# CARLA 1.0's Parked/ folder per model. The paint (None here) is read from each mesh's material by
# tools/parked_catalog.py into data/parked_cars.json ("paint"), with the sizes and the separate window glass. Left out:
# the police Charger, the fire truck, ambulance, lorries, the Fuso bus and the 1950s BMW Isetta.
CARS_10 = {
    "SM_AudiA2": ("hatchback", None, ["vehicle.audi.a2"]),
    "SM_BMWGranTourer_parked": ("mpv", None, ["vehicle.bmw.grandtourer"]),
    "SM_ChevroletImpala_Parked": ("us_sedan", None, ["vehicle.chevrolet.impala"]),
    "SM_FordCrown02_Parked": ("taxi", None, ["vehicle.ford.crown"]),
    "SM_Mustang_Parked": ("coupe", None, ["vehicle.ford.mustang"]),
    "SM_DodgeCharger_Parked": ("us_sedan", None, ["vehicle.dodge.charger_2020"]),
    "SM_JeepWranglerRubicon_Parked": ("suv", None, ["vehicle.jeep.wrangler_rubicon"]),
    "SM_AudiTT_Parked": ("coupe", None, ["vehicle.audi.tt"]),
    "SM_CitroenC3_Parked": ("hatchback", None, ["vehicle.citroen.c3"]),
    "SM_SeatLeon_Parked": ("hatchback", None, ["vehicle.seat.leon"]),
    "SM_TeslaM3_parked": ("sedan", None, ["vehicle.tesla.model3"]),
    "SM_NissanPatrol_Parked": ("suv", None, ["vehicle.nissan.patrol_2021"]),
    "SM_MiniCooper_Parked": ("hatchback", None, ["vehicle.mini.cooper_s_2021"]),
    "SM_ToyotaPrius_Parked": ("hatchback", None, ["vehicle.toyota.prius"]),
    "SM_Cybertruck_Parked": ("pickup", None, ["vehicle.tesla.cybertruck"]),
    "SM_MercedesCCC_Parked": ("coupe", None, ["vehicle.mercedes.coupe_2020"]),
    "SM_EtronParked": ("suv", None, ["vehicle.audi.etron"]),
    "SM_LincolnMKZ_Parked": ("sedan", None, ["vehicle.lincoln.mkz_2020"]),
    "SM_VolkswagenT2_Parked": ("van", None, ["vehicle.volkswagen.t2_2021"]),
    "SM_MercedesSprinter_Parked": ("van", None, ["vehicle.mercedes.sprinter"]),
    "SM_FordCrown01_Parked": ("taxi", None, ["vehicle.ford.crown"]),
    "SM_MiniCooper_Old_Parked": ("hatchback", None, ["vehicle.mini.cooper_s"]),
    "SM_NissanPatrol_Old_Parked": ("suv", None, ["vehicle.nissan.patrol"]),
}
# a body type without a mesh of its own borrows the next one
MAX_SHARE = 0.15            # no car model takes more than this share of the parked cars
BODY_FALLBACK = {"estate": "mpv", "mpv": "hatchback", "car": "hatchback", "us_sedan": "sedan", "taxi": "sedan",
                 "pickup": "suv", "van": "mpv", "coupe": "sedan", "suv": "mpv", "sedan": "hatchback"}

# --- where -----------------------------------------------------------------------------------------------------

NONE_VALUES = {"no", "none", "no_parking", "no_stopping", "fire_lane", "no_standing", "prohibited"}
POSITIONS = {"lane", "street_side", "on_kerb", "half_on_kerb", "shoulder", "yes", "separate", "marked", "on_street",
             "lay_by", "layby", "painted_area_only", "parallel", "diagonal", "perpendicular"}
ORIENTATIONS = {"parallel", "diagonal", "perpendicular"}


def side_tags(tags, side):
    """OSM street-parking tags of one side ("left"/"right") of a way -> None (untagged), False (no parking) or
    {"orientation": parallel|diagonal|perpendicular, "position": ...}. Both the 2022 scheme (parking:<side>=lane,
    parking:<side>:orientation) and the older parking:lane:<side>=parallel are read; <side> also "both"."""
    def get(*keys):
        for k in keys:
            for s in (side, "both"):
                v = tags.get(k.format(s))
                if v:
                    return v.split(";")[0].strip().lower()
        return None
    restriction = get("parking:{}:restriction", "parking:condition:{}", "parking:lane:{}:condition")
    new = get("parking:{}")
    old = get("parking:lane:{}")
    value = new or old
    if value is None:
        return None
    if value in NONE_VALUES or restriction in NONE_VALUES:
        return False
    if value not in POSITIONS:
        return None
    orient = get("parking:{}:orientation") or (old if old in ORIENTATIONS else None) or \
        (value if value in ORIENTATIONS else None) or "parallel"
    position = get("parking:lane:{}:" + (old or "")) if old in ORIENTATIONS else value
    return {"orientation": orient if orient in ORIENTATIONS else "parallel", "position": position or "lane"}


# share of street sides with kerb parking where nothing is tagged, by region and OSM highway class (see the
# module docstring; primary and above: none unless tagged)
DEFAULT_SIDE = {
    "europe": {"residential": 0.8, "living_street": 0.5, "unclassified": 0.5, "tertiary": 0.4, "secondary": 0.15},
    "americas_oceania": {"residential": 0.8, "living_street": 0.5, "unclassified": 0.5, "tertiary": 0.4,
                         "secondary": 0.15},
    "japan": {},
    "other": {"residential": 0.6, "living_street": 0.4, "unclassified": 0.4, "tertiary": 0.3, "secondary": 0.1},
}
BGT_WITHOUT_STRIP = 0.3     # NL: an untagged side without a BGT parking strip keeps this share of the default


def region(bbox):
    lat, lon = (bbox[0] + bbox[2]) / 2, (bbox[1] + bbox[3]) / 2
    if 24 <= lat <= 46 and 123 <= lon <= 146:
        return "japan"
    if 35 <= lat <= 72 and -25 <= lon <= 45:
        return "europe"
    if (lon < -50 and lat > 15) or (lat < -10 and lon > 110):
        return "americas_oceania"      # USA, Canada, Australia, New Zealand (and the Pacific)
    return "other"


def default_share(highway, reg, lanes_one_way, bgt_covered=False, bgt_strip=False, scale=1.0):
    """Share of a street side with kerb parking where nothing is mapped; scale (map.scenery.parked_default_scale,
    the realism pilot's lever) multiplies the region's table, capped at 1."""
    p = min(1.0, scale * DEFAULT_SIDE.get(reg, DEFAULT_SIDE["other"]).get(highway or "", 0.0))
    if lanes_one_way >= 2:
        p = 0.0
    if bgt_covered and not bgt_strip:
        p *= BGT_WITHOUT_STRIP
    return p


# stall geometry (m): along-kerb pitch per orientation and the gap between the lane edge and the car
PITCH = {"parallel": 6.0, "diagonal": 3.0, "perpendicular": 2.6}
DIAGONAL_DEG = 60.0
GAP = 0.25
# a car parallel in a parking lane: its box (mirrors included) stays TRAFFIC_MARGIN inside the lane's edge on the
# traffic side, so no SUMO car (the sublane model lets one drive along its lane's edge) touches it; a car wider than
# the lane less that margin stands closer to the kerb and its kerb-side mirror reaches over the kerb by up to
# KERB_OVERHANG (at mirror height, over the pavement: the wheels stay on the lane). Wider cars give way to one that
# fits (Chooser.fit): Salamanca's parking lanes are 2.0 m, CARLA 1.0's car boxes 1.8-2.5 m.
TRAFFIC_MARGIN = 0.1
KERB_OVERHANG = 0.2


def kerb_fit(lane_w, box_w):
    """A car (box width box_w) parallel in a parking lane lane_w wide: (shift of its centre from the lane's centre
    towards the kerb, a, b), a..b the part of its box across the lane (from its centre, + towards the kerb) that must
    lie on the parking lane alone; None when it does not fit (TRAFFIC_MARGIN, KERB_OVERHANG)."""
    if box_w > lane_w - TRAFFIC_MARGIN + KERB_OVERHANG + 1e-9:
        return None
    shift = max(0.0, box_w / 2 - lane_w / 2 + TRAFFIC_MARGIN)
    return shift, -box_w / 2 - 0.02, min(box_w / 2 + 0.02, lane_w / 2 - shift - 0.03)


ORDER = {"parallel": 0, "diagonal": 1, "perpendicular": 2}
BAKED_SHOULDER_M = (2.1, 3.4)   # a baked level's shoulder this wide is a parking strip where OSM/the region says so
STALL_W, STALL_L, AISLE = 2.5, 5.0, 6.0
BUFFER = {"intersection": 5.0, "crossing": 5.0, "signals": 10.0, "bus_stop": 12.0, "hydrant": 5.0,
          "driveway": 2.0}     # driveway: either side of its centre line, where it crosses the kerb
STOP_ALONG = 12.0      # m: no parking this far before and after a bus stop's SUMO stop zone (BUFFER["bus_stop"])
STOP_SIDE = 3.5        # m: ... out to this far beyond its lane's edges (a kerb stall's centre is ~1.2 m past the edge)


def _net_offset(path):
    import re
    with open(path, encoding="utf-8", errors="replace") as fh:
        head = fh.read(20000)
    m = re.search(r'netOffset="([^"]+)"', head)
    return tuple(float(v) for v in m.group(1).split(",")[:2]) if m else (0.0, 0.0)


def bus_stop_zones(mdir):
    """Where nothing may park because buses stop there: each transit.json stop's zone on its SUMO lane (map.net.xml),
    STOP_ALONG longer at both ends and out to STOP_SIDE beyond the lane's edges, as shapely polygons in CARLA x, y
    (CARLA = SUMO - (map.net's netOffset - geo.net's), y flipped, as run.py's bridge). [] without transit.json.

    Baked twins have no map.osm, so the kerb stalls of parked.json knew no bus stops: on 2026-12-06 a delivery van
    parked in a stall at Shibuya's stop11 and the 渋 bus that served the stop drove through it."""
    import xml.etree.ElementTree as ET
    from shapely.geometry import LineString
    from shapely.ops import substring
    mdir = Path(mdir)
    tj, net = mdir / "transit.json", mdir / "map.net.xml"
    if not tj.exists() or not net.exists():
        return []
    stops = json.loads(tj.read_text()).get("stops") or []
    if not stops:
        return []
    want = {st["lane"] for st in stops}
    lanes = {}
    for _, el in ET.iterparse(net):
        if el.tag == "lane" and el.get("id") in want:
            pts = [tuple(float(v) for v in p.split(",")[:2]) for p in el.get("shape", "").split()]
            lanes[el.get("id")] = (pts, float(el.get("width", 3.2)))
        el.clear() if el.tag == "edge" else None
    mo = _net_offset(net)
    go = _net_offset(mdir / "geo.net.xml") if (mdir / "geo.net.xml").exists() else (0.0, 0.0)
    off = (mo[0] - go[0], mo[1] - go[1])
    zones = []
    for st in stops:
        lane = lanes.get(st["lane"])
        if not lane or len(lane[0]) < 2:
            continue
        line = LineString([(x - off[0], -(y - off[1])) for x, y in lane[0]])
        a = max(0.0, float(st.get("start", 0.0)) - STOP_ALONG)
        b = min(line.length, float(st.get("end", line.length)) + STOP_ALONG)
        piece = substring(line, a, b) if b > a else line
        if piece.length > 0:
            zones.append(piece.buffer(lane[1] / 2 + STOP_SIDE, cap_style=2))
    return zones


def off_bus_stops(slots, zones):
    """The parked.json slots outside the bus stop zones, and how many stalls that left empty (a car's glass slot,
    longer than 8, goes with its car)."""
    if not zones:
        return list(slots), 0
    from shapely.geometry import Point
    from shapely.strtree import STRtree
    tree = STRtree(zones)

    def inside(x, y):
        pt = Point(x, y)
        hits = tree.query(pt)        # shapely 2: indices; 1.8: geometries
        return any((zones[int(h)] if not hasattr(h, "contains") else h).contains(pt) for h in hits)
    kept = [s for s in slots if not inside(s[1], s[2])]
    return kept, sum(1 for s in slots if len(s) <= 8) - sum(1 for s in kept if len(s) <= 8)
ZONE_R = 60.0
RES_CLS = {"house", "detached", "semidetached_house", "terrace", "residential", "apartments", "bungalow",
           "dormitory", "farm", "cabin"}
CENTRE_CLS = {"commercial", "retail", "office", "supermarket", "hotel", "civic", "public", "government",
              "train_station", "transportation", "university", "school", "hospital", "church", "cathedral"}

# --- how many ---------------------------------------------------------------------------------------------------

ZONES = ["residential", "centre", "mixed"]
PEAK = {"residential": 0.92, "centre": 0.90, "mixed": 0.85}
_RES_WD = [1.0] * 7 + [0.85, 0.65] + [0.55] * 8 + [0.7, 0.8, 0.9, 0.9, 0.9, 0.95, 0.95]
_RES_WE = [1.0] * 8 + [0.9, 0.8] + [0.7] * 7 + [0.75, 0.8, 0.85, 0.9, 0.9, 0.95, 0.95]
_CEN_WD = [0.25] * 7 + [0.35, 0.55, 0.75] + [0.95] * 3 + [1.0] * 3 + [0.95, 0.85, 0.7, 0.6, 0.6, 0.5, 0.4, 0.3]
_CEN_SA = [0.25] * 8 + [0.4, 0.6] + [0.9] * 2 + [1.0] * 5 + [0.85, 0.7, 0.6, 0.6, 0.5, 0.4, 0.3]
_CEN_SU = [0.25] * 10 + [0.4, 0.5] + [0.6] * 5 + [0.55, 0.5, 0.45, 0.4, 0.35, 0.3, 0.3]
PRESENCE = {
    "residential": {"weekday": _RES_WD, "saturday": _RES_WE, "sunday": _RES_WE},
    "centre": {"weekday": _CEN_WD, "saturday": _CEN_SA, "sunday": _CEN_SU},
}
PRESENCE["mixed"] = {d: [(a + b) / 2 for a, b in zip(PRESENCE["residential"][d], PRESENCE["centre"][d])]
                     for d in ("weekday", "saturday", "sunday")}


def occupancy(zone, day, hour):
    """Share of a zone's stalls taken at that local hour of that day type (weekday, saturday, sunday)."""
    return PEAK[zone] * PRESENCE[zone][day][int(hour) % 24]


def _u(*parts):
    return (zlib.crc32("|".join(str(p) for p in parts).encode()) % 100000) / 100000.0


# --- the car meshes --------------------------------------------------------------------------------------------

def car_meshes(cat):
    """{mesh name: (body, colour, blueprints)} of the cars this catalogue's CARLA version has, with their sizes added
    to the catalogue (data/parked_cars.json). Empty when that version's cars are not measured. A colour the table
    leaves open (CARLA 1.0) is the measured paint; a car whose windows are a separate mesh has it in cat.glass_of
    (body name -> glass name, also in the catalogue)."""
    from .scenery import major
    table = CARS_09 if major(cat.version) == 0 else CARS_10
    try:
        sizes = json.loads((DATA / "parked_cars.json").read_text()).get(cat.version, {})
    except (OSError, ValueError):
        sizes = {}
    out, glass = {}, {}
    for path, m in sizes.items():
        name = path.rsplit(".", 1)[-1]
        if name in table and 0 < m["ext"][0] < 100 and all(math.isfinite(v) for v in m["ext"] + m["off"]):
            cat.by_name.setdefault(name, (path, m))
            body, colour, bps = table[name]
            out[name] = (body, colour or m.get("paint"), bps)
            if m.get("glass") and m.get("glass_box"):
                g = m["glass"].rsplit(".", 1)[-1]
                cat.by_name.setdefault(g, (m["glass"], m["glass_box"]))
                glass[name] = g
    try:
        cat.glass_of = glass
    except AttributeError:
        pass
    return out


class Chooser:
    """Draws a car mesh for a stall. The body types come from the fleet's body shares (the register's, else
    traffic.car_types mapped to body types); within a body type the meshes are weighted by how common their paint is
    in the register. A body type CARLA has fewer than three meshes for lends the rest of its share to the next body
    type (BODY_FALLBACK), so no one model fills a street: CARLA has one MPV, and the Dutch register's 22 % MPVs would
    otherwise all be the same blue BMW."""

    def __init__(self, cars, reg=None, car_types=None):
        from . import fleet
        self.cars = cars
        pools = defaultdict(list)
        for name, (body, _, bps) in cars.items():
            pools[body].append(name)
            for b, bb in fleet.BODY_BLUEPRINTS.items():
                if b != body and set(bps) & set(bb) and name not in pools[b]:
                    pools[b].append(name)
        share = {}
        if reg and reg.get("body"):
            share = {b: float(n) for b, n in reg["body"].items() if n}
        else:
            bp_body = {}
            for body, bps in fleet.BODY_BLUEPRINTS.items():
                for bp in bps:
                    bp_body.setdefault(bp, body)
            own = {bp: body for body, _, bps in cars.values() for bp in bps}
            for bp, w in (car_types or {}).items():
                body = own.get(bp) or bp_body.get(bp)
                if body:
                    share[body] = share.get(body, 0.0) + float(w)
        colors = (reg or {}).get("colors") or fleet.WORLD_COLORS
        tot = sum(colors.values()) or 1.0
        col = {k: v / tot for k, v in colors.items()}
        col.setdefault("maroon", col.get("red", 0.0) * 0.3)
        col.setdefault("gold", col.get("beige", 0.0) + col.get("yellow", 0.0))
        col.setdefault("silver", col.get("grey", 0.0) * 0.5)
        taxis = bool(reg and reg.get("body", {}).get("taxi"))

        def paint(m):
            c = cars[m][1]
            if c == "taxi_yellow":
                return 0.02 if taxis else 0.0
            return 0.05 if c is None else col.get(c, 0.0) + 0.02

        self.weights = defaultdict(float)

        def spread(body, w, depth=0):
            pool = pools.get(body, [])
            nxt = BODY_FALLBACK.get(body)
            own = min(1.0, len(pool) / 3.0) if nxt and depth < 6 else (1.0 if pool else 0.0)
            ps = [paint(m) for m in pool]
            if pool and sum(ps) <= 0:      # only yellow cabs, and the register has no cabs: the next body type
                if nxt and depth < 6:
                    spread(nxt, w, depth + 1)
                    return
                ps = [1.0] * len(pool)
            for m, p in zip(pool, ps):
                self.weights[m] += w * own * p / sum(ps)
            if own < 1.0 and nxt and depth < 6:
                spread(nxt, w * (1.0 - own), depth + 1)

        for body, w in (share or {"hatchback": 1.0}).items():
            spread(body, w)
        if not self.weights:
            self.weights.update({m: 1.0 for m in cars})
        for _ in range(8 if len(self.weights) * MAX_SHARE >= 1.2 else 0):
            # and no model above MAX_SHARE of all parked cars (its excess shared by the others)
            tot = sum(self.weights.values())
            over = {m: w - MAX_SHARE * tot for m, w in self.weights.items() if w > MAX_SHARE * tot * 1.001}
            rest = {m: w for m, w in self.weights.items() if m not in over and w > 0}
            if not over or not rest:
                break
            extra, rtot = sum(over.values()), sum(rest.values())
            for m in over:
                self.weights[m] -= over[m]
            for m, w in rest.items():
                self.weights[m] += extra * w / rtot
        self.names = sorted(self.weights)

    def __call__(self, u1, u2=None):
        return _pick(self.names, [self.weights[m] for m in self.names], u1)

    def fit(self, u, max_w, cat):
        """A mesh no wider than max_w (its box), drawn by the same weights among those; None if none is."""
        names = [m for m in self.names if cat.size(m)[1] <= max_w]
        return _pick(names, [self.weights[m] for m in names], u) if names else None


def _pick(items, weights, u):
    tot = sum(weights)
    if tot <= 0:
        return items[int(u * len(items)) % len(items)]
    acc = 0.0
    for it, w in zip(items, weights):
        acc += w / tot
        if u < acc:
            return it
    return items[-1]


# --- map build ---------------------------------------------------------------------------------------------------

NO_PARK_NODES = {"crossing": 'node["highway"="crossing"]', "crossing2": 'node["crossing"]',
                 "signals": 'node["highway"="traffic_signals"]', "bus_stop": 'node["highway"="bus_stop"]',
                 "hydrant": 'node["emergency"="fire_hydrant"]'}


def osm_streets(bbox, path, log=print):
    """The streets of the box with all their tags (parking:*), and the points nothing parks at (crossings, signals,
    bus stops, fire hydrants), as Overpass JSON (cached in path); {} when it fails. A baked level has no map.osm:
    without this its kerbs knew no OSM parking tags, no crossings but the OpenDRIVE's and no driveways."""
    from . import realworld as rw
    if path.exists():
        return json.loads(path.read_text())
    s, w, n, e = bbox
    b = f"({s},{w},{n},{e})"
    q = (f'[out:json][timeout:180];(way["highway"]{b};' + "".join(f"{v}{b};" for v in NO_PARK_NODES.values())
         + ");out tags geom;")
    try:
        data = rw.overpass_json(q, timeout=200)
    except Exception as err:  # noqa: BLE001 - offline: the OpenDRIVE's own parking lanes and the defaults
        log(f"parked: OSM streets not fetched ({err})")
        return {}
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, separators=(",", ":")))
    return data


def _node_kind(tags):
    """What a tagged OSM node means for parking: "bus_stop", "signals", "crossing", "hydrant", or None."""
    hw = tags.get("highway")
    if hw == "bus_stop":
        return "bus_stop"
    if hw == "traffic_signals":
        return "signals"
    if hw == "crossing" or tags.get("crossing"):
        return "crossing"
    if tags.get("emergency") == "fire_hydrant":
        return "hydrant"
    return None


DRIVEWAY = {"driveway", "parking_aisle", "drive-through", "alley"}
DRIVEWAY_REACH = 12.0       # m of a driveway from each of its ends kept clear (where it crosses the kerb)


def _end_pieces(pts, reach=DRIVEWAY_REACH):
    """The first and last `reach` metres of a polyline (a driveway: one of its ends meets the street)."""
    def piece(seq):
        out, d = [seq[0]], 0.0
        for a, b in zip(seq, seq[1:]):
            step = math.hypot(b[0] - a[0], b[1] - a[1])
            if d + step >= reach:
                t = (reach - d) / step if step else 0.0
                out.append((a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t))
                return out
            out.append(b)
            d += step
        return out
    return [piece(list(pts)), piece(list(pts)[::-1])]


def _street_ways(data, geo, road_types):
    """_osm_ways from osm_streets' Overpass JSON: the car roads, the no-parking points, and the driveways' ends (where
    a service way meets a street, cars must get in and out)."""
    ways, points = [], defaultdict(list)
    for el in data.get("elements", []):
        tags = el.get("tags") or {}
        if el.get("type") == "node":
            k = _node_kind(tags)
            if k:
                points[k].append(geo.to_carla(el["lat"], el["lon"]))
            continue
        if el.get("type") != "way" or not el.get("geometry"):
            continue
        g = [q for q in el["geometry"] if q]
        if len(g) < 2:
            continue
        pts = [geo.to_carla(q["lat"], q["lon"]) for q in g]
        hw = tags.get("highway")
        if hw == "service" and (tags.get("service") in DRIVEWAY or not tags.get("service")):
            points["driveway"] += _end_pieces(pts)
        if hw in road_types:
            ways.append((tags, pts))
    return ways, dict(points)


def _osm_ways(mdir, geo, road_types, streets=None):
    """Highway ways of the map's OSM extract in CARLA coordinates: [(tags, [(x, y), ...])], and the points nothing
    parks at ({kind: [(x, y)]}). Without map.osm (a baked level) from osm_streets' data (streets)."""
    import xml.etree.ElementTree as ET
    f = mdir / "map.osm"
    if not f.exists():
        return _street_ways(streets, geo, road_types) if streets else ([], {})
    root = ET.parse(f).getroot()
    nodes, points, drives = {}, {}, []
    for n in root.iter("node"):
        nodes[n.get("id")] = (float(n.get("lat")), float(n.get("lon")))
        tags = {t.get("k"): t.get("v") for t in n.findall("tag")}
        kind = _node_kind(tags) if tags else None
        if kind:
            points.setdefault(kind, []).append(nodes[n.get("id")])
    ways = []
    for w in root.iter("way"):
        tags = {t.get("k"): t.get("v") for t in w.findall("tag")}
        hw = tags.get("highway")
        if hw == "service" and (tags.get("service") in DRIVEWAY or not tags.get("service")):
            line = [geo.to_carla(*nodes[r.get("ref")]) for r in w.findall("nd") if r.get("ref") in nodes]
            if len(line) >= 2:
                drives += _end_pieces(line)
        if hw not in road_types:
            continue
        pts = [geo.to_carla(*nodes[r.get("ref")]) for r in w.findall("nd") if r.get("ref") in nodes]
        if len(pts) >= 2:
            ways.append((tags, pts))
    pts_xy = {k: [geo.to_carla(lat, lon) for lat, lon in v] for k, v in points.items()}
    if drives:
        pts_xy["driveway"] = drives
    return ways, pts_xy


def _xodr_points(xodr, cmap):
    """Crossings and traffic signals of an OpenDRIVE in CARLA coordinates, for a map without map.osm (a baked
    level's own OpenDRIVE): {"crossing": [polygon], "signals": [(x, y)]}. Crosswalk objects give their outline;
    pedestrian signals (1000002) count as crossings, vehicle signals (1000001) as signals."""
    import xml.etree.ElementTree as ET
    from shapely.geometry import Point, Polygon
    out = {"crossing": [], "signals": []}
    try:
        root = ET.fromstring(Path(xodr).read_text(encoding="utf-8"))
    except (OSError, ET.ParseError):
        return out

    def frame(road, s):
        """Reference-line point, direction and left normal of a road at s, from its innermost lane."""
        for lid in (-1, 1, -2, 2):
            try:
                w = cmap.get_waypoint_xodr(road, lid, s)
            except RuntimeError:
                w = None
            if w is None:
                continue
            r = w.transform.get_right_vector()
            f = w.transform.get_forward_vector()
            # lane -1 runs along s with its right side away from the reference line; lane 1 runs against s, its
            # right side away from it too
            ref = (w.transform.location.x - r.x * w.lane_width / 2, w.transform.location.y - r.y * w.lane_width / 2)
            d = (f.x, f.y) if lid < 0 else (-f.x, -f.y)
            left = (-r.x, -r.y) if lid < 0 else (r.x, r.y)
            return ref, d, left
        return None

    for road in root.iter("road"):
        rid = int(road.get("id"))
        for o in road.iter("object"):
            if o.get("type") != "crosswalk":
                continue
            fr = frame(rid, float(o.get("s", 0)))
            if fr is None:
                continue
            (rx, ry), (dx, dy), (lx, ly) = fr
            t, h = float(o.get("t", 0)), float(o.get("hdg", 0))
            px, py = rx + lx * t, ry + ly * t
            ux, uy = dx * math.cos(h) + lx * math.sin(h), dy * math.cos(h) + ly * math.sin(h)
            vx, vy = -dx * math.sin(h) + lx * math.cos(h), -dy * math.sin(h) + ly * math.cos(h)
            corners = [(float(c.get("u")), float(c.get("v"))) for c in o.iter("cornerLocal")]
            if len(corners) < 3:
                hl, hw = float(o.get("length", 4)) / 2, float(o.get("width", 4)) / 2
                corners = [(-hl, -hw), (hl, -hw), (hl, hw), (-hl, hw)]
            poly = Polygon([(px + u * ux + v * vx, py + u * uy + v * vy) for u, v in corners])
            out["crossing"].append(poly if poly.is_valid and poly.area > 0.5 else Point(px, py).buffer(2.0))
        for sg in road.iter("signal"):
            if sg.get("dynamic") != "yes":
                continue
            fr = frame(rid, float(sg.get("s", 0)))
            if fr is None:
                continue
            (rx, ry), _, (lx, ly) = fr
            t = float(sg.get("t", 0))
            pt = (rx + lx * t, ry + ly * t)
            if sg.get("type") == "1000002":
                out["crossing"].append(Point(pt).buffer(1.0))
            else:
                out["signals"].append(pt)
    return out


def osm_parking(bbox, path, log=print):
    """OSM amenity=parking areas in the box (Overpass JSON with geometry and tags, cached); {} when it fails."""
    from . import realworld as rw
    if path.exists():
        return json.loads(path.read_text())
    s, w, n, e = bbox
    q = (f'[out:json][timeout:120];(way["amenity"="parking"]({s},{w},{n},{e});'
         f'relation["amenity"="parking"]({s},{w},{n},{e}););out geom tags;')
    try:
        data = rw.overpass_json(q)
    except Exception as err:  # noqa: BLE001 - offline: kerbs from tags, BGT and defaults only
        log(f"parked: OSM parking areas not fetched ({err})")
        return {}
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, separators=(",", ":")))
    return data


def _areas(osm, bgt_data, geo):
    """Parking areas in CARLA coordinates: [(polygon, kind, source)], kind "street" (beside a road) or "lot"."""
    from shapely.geometry import Polygon
    out = []
    for el in osm.get("elements", []):
        t = el.get("tags", {})
        if el["type"] == "relation":
            rings = [m.get("geometry") for m in el.get("members", []) if m.get("role") == "outer" and m.get("geometry")]
        else:
            rings = [el.get("geometry")] if el.get("geometry") else []
        p = (t.get("parking") or "surface").lower()
        if p in ("multi-storey", "underground", "rooftop", "garage_boxes", "carports", "garages") or \
                t.get("location") in ("underground", "rooftop") or t.get("building") or \
                str(t.get("layer", "0")).strip().startswith("-") or (t.get("level") or "0").strip() not in ("0", ""):
            continue
        kind = "street" if p in ("street_side", "lane", "layby", "on_kerb", "half_on_kerb") else "lot"
        for g in rings:
            if not g or len(g) < 4:
                continue
            try:
                poly = Polygon([geo.to_carla(q["lat"], q["lon"]) for q in g])
            except (ValueError, KeyError, TypeError):
                continue
            poly = poly if poly.is_valid else poly.buffer(0)
            if not poly.is_empty and poly.area > 8:
                out.append((poly, kind, "osm"))
    if bgt_data:
        from .bgt import _xy_many
        for s in bgt_data.get("surfaces", []):
            if s.get("c") != "wegdeel" or s.get("f") != "parkeervlak":
                continue
            rings = [_xy_many(geo, r) for r in s["r"] if len(r) >= 4]
            if not rings:
                continue
            poly = Polygon(rings[0], rings[1:])
            poly = poly if poly.is_valid else poly.buffer(0)
            if not poly.is_empty and poly.area > 8:
                out.append((poly, "any", "bgt"))
    return out


def _depth(poly, cx, cy, nx, ny, reach=8.0):
    """Length of the line across the road (normal n through (cx, cy)) inside the polygon."""
    from shapely.geometry import LineString
    line = LineString([(cx - nx * reach, cy - ny * reach), (cx + nx * reach, cy + ny * reach)])
    return poly.intersection(line).length


def _rect(cx, cy, length, width, yaw_deg):
    from shapely.geometry import Polygon
    r = math.radians(yaw_deg)
    ux, uy, vx, vy = math.cos(r), math.sin(r), -math.sin(r), math.cos(r)
    hl, hw = length / 2, width / 2
    return Polygon([(cx + a * hl * ux + b * hw * vx, cy + a * hl * uy + b * hw * vy)
                    for a, b in ((1, 1), (1, -1), (-1, -1), (-1, 1))])


def lot_stalls(poly, one_row_facing=None, version=VERSION):
    """The stalls of a car park (a lot polygon in CARLA coordinates): rows of perpendicular STALL_W x STALL_L stalls
    along the lot's long axis, two rows nose to nose between AISLE m aisles, laid LOT_MARGIN in from the edges of the
    lot's rectangle and kept where the whole stall lies LOT_MARGIN inside the lot. Yields (row, k, x, y, yaw0, facing,
    (cx0, cy0)): the stall's centre, the lot's long axis (deg; the stall's long side runs at yaw0 + 90), facing +1
    when its aisle is on the +v side, and the lot's centre (the parked cars' random key). one_row_facing(cx0, cy0, vx,
    vy) -> +1 / -1 / None picks the aisle side of a lot with one row (the road beside it; None keeps +1). Used for the
    parked cars and for the stall lines (stalllines.py). version 1: the grid of parked.json files before version 2
    (it started on the lot's edges, so its first row and each row's first stall were never kept)."""
    from .scenery import _rect_of
    cx0, cy0, L0, W0, yaw0 = _rect_of(poly)
    if W0 < 4.6 or poly.area < 30:
        return
    inner = poly.buffer(-LOT_MARGIN)
    if inner.is_empty:
        return
    r = math.radians(yaw0)
    ux, uy, vx, vy = math.cos(r), math.sin(r), -math.sin(r), math.cos(r)
    # the grid starts LOT_MARGIN in from the lot's edges, as the stalls kept (version 1 started it on the edge: the
    # first row and each row's first stall were never kept, a one-row lot had no stalls)
    m = LOT_MARGIN + 0.01 if version >= 2 else 0.0      # a hair more: a stall on the inset's line is kept
    rows, v, facing = [], -W0 / 2 + m + STALL_L / 2, 1     # facing +1: the aisle on the +v side
    while v + STALL_L / 2 <= W0 / 2 - m + (1e-6 if version >= 2 else 0.01):
        rows.append((v, facing))
        v, facing = (v + STALL_L + AISLE, -1) if facing == 1 else (v + STALL_L, 1)
    if len(rows) == 1 and one_row_facing is not None:
        f = one_row_facing(cx0, cy0, vx, vy)
        if f is not None:
            rows = [(rows[0][0], f)]
    if version >= 2:
        n = int((L0 - 2 * m + 1e-6) // STALL_W)        # stalls along a row, the run centred on the lot
        a0 = -n * STALL_W / 2 + STALL_W / 2
    else:
        a0, n, a = -L0 / 2 + STALL_W / 2, 0, -L0 / 2 + STALL_W / 2
        while a <= L0 / 2 - STALL_W / 2:                # (summed as version 1 did)
            n, a = n + 1, a + STALL_W
    for ri, (v, facing) in enumerate(rows):
        a, k = a0, 0
        while k < n:
            k += 1
            sx, sy = cx0 + ux * a + vx * v, cy0 + uy * a + vy * v
            a += STALL_W
            if inner.contains(_rect(sx, sy, STALL_L, STALL_W, yaw0 + 90.0)):
                yield ri, k, sx, sy, yaw0, facing, (cx0, cy0)


class _Grid:
    """Points (with a radius) and polygons to keep clear of, looked up by a box."""

    def __init__(self, cell=20.0):
        self.cell, self.cells = cell, defaultdict(list)

    def add(self, geom):
        x0, y0, x1, y1 = geom.bounds
        for i in range(int(x0 // self.cell), int(x1 // self.cell) + 1):
            for j in range(int(y0 // self.cell), int(y1 // self.cell) + 1):
                self.cells[(i, j)].append(geom)

    def hits(self, geom):
        x0, y0, x1, y1 = geom.bounds
        seen = set()
        for i in range(int(x0 // self.cell), int(x1 // self.cell) + 1):
            for j in range(int(y0 // self.cell), int(y1 // self.cell) + 1):
                for g in self.cells.get((i, j), ()):
                    if id(g) not in seen:
                        seen.add(id(g))
                        if g.intersects(geom):
                            return True
        return False


CAR_ROADS = ["motorway", "motorway_link", "trunk", "trunk_link", "primary", "primary_link", "secondary",
             "secondary_link", "tertiary", "tertiary_link", "unclassified", "residential", "living_street", "busway"]
OBSTACLE_R = {"tree": 0.6, "lamp": 0.35, "sign": 0.3, "furniture": 0.4, "bush": 0.8}


def median_side(lefthand):
    """The side ("left"/"right" of a road's lanes) at the inner edge of a carriageway, towards the other direction.
    netconvert writes each direction as a road with its lanes right of the reference line, which runs along the
    centre of the street in right-hand traffic and along the kerb in left-hand traffic (London: all 200 "left" sides
    once skipped as a median had no lane within 8 m beyond them)."""
    return "right" if lefthand else "left"


def place_fleet(cfg, bbox, mdir, log=print):
    """Where no open register is read: the body mix of the place's region (data/place_vehicles.json, as the trial's
    traffic uses it: traffic.py), or None offline."""
    from . import crowdpeds, crowdtraffic, fleet
    try:
        iso3 = crowdpeds.locate(cfg, bbox, Path(mdir) / "real" / "crowdpeds_country.json")[0]
        pv = crowdtraffic.place_vehicles(iso3, (bbox[0] + bbox[2]) / 2, (bbox[1] + bbox[3]) / 2)
        return fleet.prior(pv) if pv.get("body") else None
    except Exception as err:  # noqa: BLE001 - offline: traffic.car_types
        log(f"parked: the place's vehicle mix not found ({type(err).__name__}: {err})")
        return None


def build(mdir, cfg, geo, cat, cmap, ground, placer, blds, log=print):
    """parked.json: every stall (kerb and car park) with its car, zone and draw; returns counts for meta.json."""
    import carla
    default_scale = float(((cfg.get("map") or {}).get("scenery") or {}).get("parked_default_scale", 1.0))
    from shapely.geometry import LineString, Point
    from . import fleet
    from . import realworld as rw
    mdir = Path(mdir)
    mc = cfg["map"]
    sc = mc.get("scenery") or {}
    (mdir / "parked.json").unlink(missing_ok=True)      # never leave one for another catalogue behind
    baked = bool(mc.get("carla_level"))
    median = median_side(mc.get("lefthand"))
    cars = car_meshes(cat)
    glass_of = getattr(cat, "glass_of", {}) or {}
    if not cars:
        log(f"parked: no measured car meshes for CARLA {cat.version} (data/parked_cars.json); none placed")
        return {}
    bbox = mc["bbox"]
    reg_name = region(bbox)
    tc = cfg.get("traffic") or {}
    reg = fleet.registry(bbox) if tc.get("fleet", "auto") == "auto" else None
    if reg is None and tc.get("fleet", "auto") == "auto":
        reg = place_fleet(cfg, bbox, mdir, log)
    choose = Chooser(cars, reg, tc.get("car_types"))
    LT = carla.LaneType
    passable = {LT.Driving, LT.Biking, LT.Parking, LT.Bidirectional, LT.Restricted}
    # shoulders of this width are parking strips (the CARLA towns' kerb shoulders, map.scenery.park_shoulders_m)
    shoulder_m = sc.get("park_shoulders_m")
    if shoulder_m:
        passable.add(LT.Shoulder)

    def parks(w):
        return w.lane_type == LT.Parking or bool(shoulder_m) and w.lane_type == LT.Shoulder and \
            shoulder_m[0] <= w.lane_width <= shoulder_m[1]

    # only the types the map has: a query for a type it lacks costs ~0.5 ms (CARLA searches every lane), 100 times
    # one that finds a lane; Bidirectional and Sidewalk on OSM maps were 64 of Eindhoven's 70 s of parking
    from .scenery import lane_types
    have = lane_types(mdir / "map.xodr")
    blocking_types = [t for t, name in ((LT.Driving, "driving"), (LT.Biking, "biking"),
                                        (LT.Bidirectional, "bidirectional"), (LT.Sidewalk, "sidewalk"),
                                        (LT.Restricted, "restricted")) if have is None or name in have]

    def on_lane(x, y, z, roads_only=False):
        # one query per lane type: with the types OR-ed into one query, a point in a parking lane that another
        # road's driving lane overlaps (the twin has such overlaps) comes back as on no blocking lane
        loc = carla.Location(x=x, y=y, z=z)
        return any(cmap.get_waypoint(loc, project_to_road=False, lane_type=t) is not None for t in blocking_types
                   if not roads_only or t in (LT.Driving, LT.Biking, LT.Bidirectional))

    # what to keep clear of: scenery objects, buildings, and the stalls already placed
    names = {i: m for m, i in placer.mesh_index.items()}
    clear = _Grid()
    for it in placer.items:
        r = OBSTACLE_R.get(it[6])
        if r is not None:
            cx, cy = it[8] if len(it) > 8 else it[1:3]
            if it[6] == "furniture":
                L, W, _ = cat.size(names[it[0]])
                r = max(0.3, min(1.5, 0.5 * max(L, W) * it[5]))
            clear.add(Point(cx, cy).buffer(r, 6))
    for b in blds:
        clear.add(b["poly"])
    cars_grid = _Grid()
    counts = defaultdict(int)
    streets = None
    if not (mdir / "map.osm").exists() and not mc.get("carla_town"):
        # a baked level has no map.osm: the streets' parking tags, bus stops, hydrants and driveways from Overpass
        streets = osm_streets(bbox, mdir / "real" / "osm_streets.json", log)
    ways, pts = _osm_ways(mdir, geo, set(mc.get("road_types") or CAR_ROADS) | {"living_street"}, streets)
    counts["osm_ways"] = len(ways)
    wseg = _Grid(30.0)
    for wi, (tags, line) in enumerate(ways):
        for a, b in zip(line, line[1:]):
            seg = _Seg(LineString([a, b]), wi, (b[0] - a[0], b[1] - a[1]))
            wseg.add(seg)
    no_park = _Grid()
    xp = _xodr_points(mdir / "map.xodr", cmap) if baked else {"crossing": [], "signals": []}
    for kind, r in BUFFER.items():
        if kind == "intersection" or baked and kind in ("crossing", "signals") and (xp["crossing"] or xp["signals"]):
            continue        # (a baked level: its OpenDRIVE's crosswalks and signals are where the level has them)
        for p in pts.get(kind, ()):
            if kind == "driveway":
                no_park.add(LineString(p).buffer(r, 4))
            else:
                no_park.add(Point(p).buffer(r, 8))
        if pts.get(kind):
            counts["osm_" + kind] = len(pts[kind])
    for poly in bus_stop_zones(mdir):        # the stops the trial's buses serve (transit.json), on every map
        no_park.add(poly)
    if baked:        # a baked level: its OpenDRIVE's crosswalks and signals
        for poly in xp["crossing"]:
            no_park.add(poly.buffer(BUFFER["crossing"], 8))
        for x, y in xp["signals"]:
            no_park.add(Point(x, y).buffer(BUFFER["signals"], 8))
        counts["xodr_crossings"], counts["xodr_signals"] = len(xp["crossing"]), len(xp["signals"])
    bgt_data = None
    if sc.get("bgt", "auto") not in (False, "off", "false") and rw.in_netherlands(bbox):
        f = mdir / "real" / "bgt.json"
        bgt_data = json.loads(f.read_text()) if f.exists() else None
    # (a CARLA town has no real place: no OSM parking areas)
    areas = _areas({} if mc.get("carla_town") else osm_parking(bbox, mdir / "real" / "osm_parking.json", log),
                   bgt_data, geo)
    street_areas, area_src = _Grid(), {}
    for poly, kind, src in areas:
        if kind in ("street", "any"):
            street_areas.add(poly)
            area_src[id(poly)] = src

    # zones by the buildings around
    bgrid = defaultdict(list)
    for b in blds:
        c = b["poly"].centroid
        k = "res" if b["cls"] in RES_CLS else "cen" if b["cls"] in CENTRE_CLS else None
        if k:
            bgrid[(int(c.x // ZONE_R), int(c.y // ZONE_R))].append((c.x, c.y, k, b["poly"].area))

    def zone(x, y, highway):
        res = cen = 0.0
        gx, gy = int(x // ZONE_R), int(y // ZONE_R)
        for i in (-1, 0, 1):
            for j in (-1, 0, 1):
                for bx, by, k, a in bgrid.get((gx + i, gy + j), ()):
                    if (bx - x) ** 2 + (by - y) ** 2 < ZONE_R ** 2:
                        if k == "res":
                            res += a
                        else:
                            cen += a
        if res + cen > 200:
            if res >= 0.65 * (res + cen):
                return 0
            if cen >= 0.5 * (res + cen):
                return 1
            return 2
        return 0 if highway in ("residential", "living_street") else 2

    def osm_side(x, y, yaw_deg):
        """(tags, side, highway) of the OSM way along this point (its side of the way), or (None, None, None)."""
        p = Point(x, y).buffer(14.0)
        best = None
        ux, uy = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
        x0, y0, x1, y1 = p.bounds
        cand = set()
        for i in range(int(x0 // wseg.cell), int(x1 // wseg.cell) + 1):
            for j in range(int(y0 // wseg.cell), int(y1 // wseg.cell) + 1):
                cand.update(wseg.cells.get((i, j), ()))
        for seg in cand:
            d = seg.line.distance(Point(x, y))
            if d > 14.0:
                continue
            dx, dy = seg.dir
            n = math.hypot(dx, dy) or 1.0
            if abs(dx / n * ux + dy / n * uy) < 0.8:        # not along the road (over 37 degrees)
                continue
            if best is None or d < best[0]:
                best = (d, seg)
        if best is None:
            return None, None, None
        seg = best[1]
        tags = ways[seg.way][0]
        (ax, ay), (bx, by) = seg.line.coords[0], seg.line.coords[1]
        # CARLA's y points south (left-handed): left of the way's direction is a negative cross product
        cross = (bx - ax) * (y - ay) - (by - ay) * (x - ax)
        return tags, ("left" if cross < 0 else "right"), tags.get("highway")

    junction_kind = {}

    def is_intersection(j):
        if j.id not in junction_kind:
            bins = set()
            for a, _ in j.get_waypoints(LT.Driving):
                bins.add(int(((a.transform.rotation.yaw % 360) + 22.5) // 45) % 8)
            junction_kind[j.id] = len(bins) >= 3
        return junction_kind[j.id]

    def near_intersection(wp, reach):
        for f in (wp.next, wp.previous):
            try:
                for w in f(reach):
                    if w.is_junction and is_intersection(w.get_junction()):
                        return True
            except RuntimeError:
                pass
        return False

    # kerb lines: per road section and side, the outermost lane at each s
    wps = cmap.generate_waypoints(1.0)
    sections = defaultdict(list)
    for w in wps:
        if not w.is_junction and w.lane_type == LT.Driving:     # roads for cars (not cycle paths)
            sections[(w.road_id, w.section_id)].append(w)
    slots = []
    mesh_index = {}
    src_names = list(SOURCES)

    def lane_at(road, lid, s):
        try:
            return cmap.get_waypoint_xodr(road, lid, s)
        except RuntimeError:
            return None

    n_stalls = [0]

    surface = getattr(placer, "surface", None)     # the ground tiles' top (placement.GroundSurface)
    from .placement import paved
    road = paved(carla)

    def on_ground(cx, cy, L, W, yaw, z):
        """The height a car off the lanes stands at: the highest of the ground tiles' top and the road's surface under
        its corners and centre (the tiles lie 0.15 m or more under the roads: at the road's height, the cars at the
        kerb floated over them); z where there are no tiles."""
        if surface is None:
            return z
        best = None
        for px, py in list(_rect(cx, cy, L * 0.9, W * 0.9, yaw).exterior.coords)[:4] + [(cx, cy)]:
            loc = carla.Location(x=px, y=py, z=z)
            wp = cmap.get_waypoint(loc, project_to_road=False, lane_type=road)
            v = wp.transform.location.z if wp is not None else surface.z(px, py)
            if v is not None:
                best = v if best is None else max(best, v)
        return z if best is None else best

    def place(mesh, cx, cy, z, yaw, zi, u, src):
        x, y, zz, yaw = cat.place(mesh, cx, cy, z, yaw, 1.0)
        mi = mesh_index.setdefault(mesh, len(mesh_index))
        slot = [mi, round(x, 2), round(y, 2), round(zz, 2), round(yaw % 360, 1), zi, round(u, 4), src_names.index(src)]
        slots.append(slot)
        if mesh in glass_of:     # the windows (CARLA 1.0): the same transform, flagged as the slot before's companion
            gi = mesh_index.setdefault(glass_of[mesh], len(mesh_index))
            slots.append([gi] + slot[1:] + [1])
        counts[src] += 1
        n_stalls[0] += 1

    for (road, sec), lst in sections.items():
        ids = sorted({w.lane_id for w in lst})
        if not ids:
            continue
        smin, smax = min(w.s for w in lst), max(w.s for w in lst)
        length = smax - smin
        if length < 6.0:
            continue
        n_drive = len(ids)
        for side in ("right", "left"):
            smid = (smin + smax) / 2
            inner = ids[0] if side == "right" else ids[-1]     # the driving lane nearest this side's edge
            step = -1 if side == "right" else 1
            # the outermost lane on this side: driving, cycle, parking or bus lane
            outer, lid = lane_at(road, inner, smid), inner
            if outer is None:
                continue
            park = None
            while True:
                nxt = lid + step if lid + step != 0 else lid + 2 * step
                w = lane_at(road, nxt, smid)
                if w is None or w.lane_type not in passable or w.lane_width < 0.5 or \
                        (w.lane_type == LT.Shoulder and not parks(w)):      # a narrow or hard shoulder: the edge
                    break
                outer, lid = w, nxt
                if parks(w):
                    park = (w, nxt)
            if park is not None:        # a parking lane on this side (also inside a cycle lane): the cars stand in it
                outer, lid = park
            on_parking_lane = parks(outer)
            on_shoulder = False
            if baked and not on_parking_lane:
                # the twin's lanes reach the real kerb: cars only on a shoulder wide enough for one, and only where
                # OSM tags parking on that side or the region's default has it (below); else no room
                nxt = lid + step if lid + step != 0 else lid + 2 * step
                w = lane_at(road, nxt, smid)
                if w is not None and w.lane_type == LT.Shoulder and \
                        BAKED_SHOULDER_M[0] <= w.lane_width <= BAKED_SHOULDER_M[1]:
                    outer, lid, on_parking_lane, on_shoulder = w, nxt, True, True
            on_bay = False
            if baked and not on_parking_lane:
                ex, ey = _edge_point(outer, road, lid, smid, smin, smax, side, lane_at)
                bx, by = _ref_dir(road, lid, smid, smin, smax, lane_at)
                nx, ny = (-by, bx) if side == "right" else (by, -bx)
                probe = Point(ex + nx * 2.0, ey + ny * 2.0).buffer(1.5)
                if any(g.intersects(probe) for g in _cands(street_areas, probe)):
                    on_bay = True     # a lay-by beyond the kerb (BGT parkeervlak, OSM parking=street_side area)
                else:
                    tags, wside, _ = osm_side(ex, ey, math.degrees(math.atan2(by, bx)))
                    t = side_tags(tags, wside) if tags else None
                    counts["side_no_parking_lane"] += 1
                    counts["side_no_room_" + ("tagged_parking" if t else "tagged_no" if t is False else
                                              "untagged")] += 1
                    continue
            if outer.lane_type == LT.Restricted:
                counts["side_bus_lane"] += 1
                continue
            ux, uy = _ref_dir(road, lid, smid, smin, smax, lane_at)
            nx, ny = (-uy, ux) if side == "right" else (uy, -ux)
            tf = outer.transform
            ex = tf.location.x + nx * outer.lane_width / 2
            ey = tf.location.y + ny * outer.lane_width / 2
            # another road's lane just beyond (the other half of a two-way street: netconvert writes each
            # direction as its own road) means this edge is not a kerb
            if (not on_parking_lane or on_shoulder) and \
                    on_lane(ex + nx * 0.7, ey + ny * 0.7, tf.location.z, roads_only=on_bay):
                counts["side_beside_road"] += 1
                continue
            tags, wside, highway = osm_side(ex, ey, math.degrees(math.atan2(uy, ux)))
            if tags is not None and (tags.get("junction") in ("roundabout", "circular")
                                     or tags.get("highway", "").endswith("_link")):
                counts["side_roundabout_or_link"] += 1
                continue
            if side == median and not baked and not on_parking_lane and (tags is None or tags.get("oneway") not in
                                                           ("yes", "true", "1", "-1")):
                counts["side_median"] += 1      # the inner edge of a carriageway that is not a one-way street
                continue
            tagged = side_tags(tags, wside) if tags else None
            if tagged is False:
                counts["side_tagged_no"] += 1
                continue
            position = "lane"
            if on_shoulder:     # a baked level's shoulder: a parking strip only where OSM or the region says so
                if tagged or _u(road, sec, side, "side") < default_share(highway, reg_name, n_drive,
                                                                          scale=default_scale):
                    src, orient = ("osm_tag" if tagged else "default"), "parallel"
                else:
                    counts["side_shoulder_none"] += 1
                    continue
            elif tagged and on_parking_lane:    # the lane's width says which orientations fit; the tag picks among them
                d = outer.lane_width
                fits = "parallel" if d < 3.2 else "diagonal" if d < 4.3 else "perpendicular"
                orient = tagged["orientation"] if ORDER[tagged["orientation"]] <= ORDER[fits] else fits
                src = "osm_tag"
            elif tagged:
                src, orient, position = "osm_tag", tagged["orientation"], tagged["position"]
            elif on_parking_lane and baked and not DEFAULT_SIDE.get(reg_name, DEFAULT_SIDE["other"]):
                # a region without kerb parking unless signed (Japan): the twin's untagged parking lane (its export
                # makes them from a street canyon's leftover width) stays empty
                counts["side_untagged_lane_region_none"] += 1
                continue
            elif on_parking_lane and baked:     # the twin's own parking lane: its width tells the orientation
                d = outer.lane_width
                src, orient = "parking_lane", "parallel" if d < 3.2 else "diagonal" if d < 4.3 else "perpendicular"
            else:
                src = orient = None
                probe = Point(ex + nx * 2.0, ey + ny * 2.0).buffer(3.0)
                hit = [g for g in _cands(street_areas, probe) if g.intersects(probe)]
                if hit:
                    poly = max(hit, key=lambda g: g.intersection(probe).area)
                    d = _depth(poly, ex + nx * 2.0, ey + ny * 2.0, nx, ny)
                    orient = "parallel" if d < 3.2 else "diagonal" if d < 4.3 else "perpendicular"
                    src = "bgt" if area_src[id(poly)] == "bgt" else "osm_area"
                elif on_parking_lane:       # its width tells the orientation, as for parking areas
                    d = outer.lane_width
                    src, orient = "parking_lane", "parallel" if d < 3.2 else "diagonal" if d < 4.3 else "perpendicular"
                elif _u(road, sec, side, "side") < default_share(highway, reg_name, n_drive, bgt_data is not None,
                                                                   scale=default_scale):
                    src, orient = "default", "parallel"
            if src is None:
                counts["side_none"] += 1
                continue
            counts["side_" + src] += 1
            # the kerb's direction of travel: that of the nearest driving lane on this side
            drive_lid = lid
            while drive_lid != inner and (lane_at(road, drive_lid, smid) is None or
                                          lane_at(road, drive_lid, smid).lane_type != LT.Driving):
                drive_lid = drive_lid - step if drive_lid - step != 0 else drive_lid - 2 * step
            pitch = PITCH[orient]
            s, k = smin + 1.0, 0
            while s + pitch <= smax - 1.0:
                sc_ = s + pitch / 2
                s += pitch
                k += 1
                w = lane_at(road, lid, sc_)
                if w is None or w.lane_type != outer.lane_type:
                    continue
                u = _u(road, sec, side, k)
                mesh = choose(_u(road, sec, side, k, "body"), _u(road, sec, side, k, "mesh"))
                L, W, H = cat.size(mesh)
                max_w = w.lane_width - TRAFFIC_MARGIN + KERB_OVERHANG
                if on_parking_lane and orient == "parallel" and kerb_fit(w.lane_width, W) is None:
                    # too wide for this lane: one that fits, by the same weights
                    mesh = choose.fit(_u(road, sec, side, k, "fit"), max_w, cat)
                    if mesh is None:
                        counts["skip_narrow_lane"] += 1     # the lane narrows (its start or end)
                        continue
                    counts["refit_narrower"] += 1
                    L, W, H = cat.size(mesh)
                ux, uy = _ref_dir(road, lid, sc_, smin, smax, lane_at)
                nx, ny = (-uy, ux) if side == "right" else (uy, -ux)
                tf = w.transform
                dw = lane_at(road, drive_lid, sc_) or w
                dr = math.radians(dw.transform.rotation.yaw)
                dx, dy = math.cos(dr), math.sin(dr)
                jitter = _u(road, sec, side, k, "j") - 0.5
                if orient == "parallel":
                    depth, yaw, along = W, dw.transform.rotation.yaw + 2.0 * jitter, 0.4 * jitter
                elif orient == "perpendicular":      # mostly nose in, as people drive in forwards
                    depth, along = L, 0.15 * jitter
                    nose_in = _u(road, sec, side, k, "nose") < 0.8
                    yaw = math.degrees(math.atan2(ny, nx)) + (0.0 if nose_in else 180.0) + 3.0 * jitter
                else:                                 # angled forwards, into the kerb
                    a = math.radians(DIAGONAL_DEG)
                    depth, along = L * math.sin(a) + W * math.cos(a), 0.1 * jitter
                    yaw = math.degrees(math.atan2(math.cos(a) * dy + math.sin(a) * ny,
                                                  math.cos(a) * dx + math.sin(a) * nx)) + 2.0 * jitter
                shift = 0.0     # towards the kerb (parallel in a parking lane)
                if on_parking_lane:
                    if orient != "parallel" and w.lane_width < 0.8 * depth - 0.15:
                        counts["skip_narrow_lane"] += 1     # the lane narrows (its start or end)
                        continue
                    shift = kerb_fit(w.lane_width, W)[0] if orient == "parallel" else 0.0
                    cx = tf.location.x + ux * along + nx * shift
                    cy = tf.location.y + uy * along + ny * shift
                else:
                    lat = GAP + {"on_kerb": 1.0, "half_on_kerb": 0.5}.get(position, 0.0) + depth / 2
                    cx = tf.location.x + nx * (w.lane_width / 2 + lat) + ux * along
                    cy = tf.location.y + ny * (w.lane_width / 2 + lat) + uy * along
                z = tf.location.z if on_parking_lane else on_ground(cx, cy, L, W, yaw, tf.location.z)
                if near_intersection(w, pitch / 2 + BUFFER["intersection"]):
                    counts["skip_intersection"] += 1
                    continue
                fp = _rect(cx, cy, L + 0.1, W + 0.1, yaw)
                if no_park.hits(fp):
                    counts["skip_crossing_stop_signals"] += 1
                    continue
                # in a parking lane the car fills its lane: its own footprint (2 cm out, for the rounding of the
                # stored transform) must stay off the lanes beside, not one 5 cm bigger all round
                # (on the kerb side only up to 3 cm short of the kerb: the mirror may reach over it)
                if on_parking_lane:
                    a, b = kerb_fit(w.lane_width, W)[1:] if orient == "parallel" else (-W / 2 - 0.02, W / 2 + 0.02)
                    body = _rect(cx + nx * (a + b) / 2, cy + ny * (a + b) / 2, L + 0.04, b - a, yaw)
                else:
                    body = fp
                if any(on_lane(px, py, z) for px, py in list(body.exterior.coords)[:4] + _edge_mids(body) + [(cx, cy)]):
                    counts["skip_lane"] += 1
                    continue
                if clear.hits(fp) or cars_grid.hits(fp):
                    counts["skip_obstacle"] += 1
                    continue
                cars_grid.add(_rect(cx, cy, L + 0.4, W + 0.3, yaw))
                place(mesh, cx, cy, z, yaw, zone(cx, cy, highway), u, src)
    n_kerb = n_stalls[0]

    # car parks: rows of perpendicular stalls in OSM parking lots and wide BGT parking surfaces
    def one_row_facing(cx0, cy0, vx, vy):
        """One row (a strip along a street): the aisle is the road on its nearer side."""
        wp = nearest_waypoint(cmap, cx0, cy0, LT.Driving)
        if wp is None:
            return None
        d = (wp.transform.location.x - cx0) * vx + (wp.transform.location.y - cy0) * vy
        return 1 if d > 0 else -1
    for ai, (poly, kind, src) in enumerate(areas):
        if kind == "street":
            continue
        for ri, k, sx, sy, yaw0, facing, (cx0, cy0) in lot_stalls(poly, one_row_facing):
            key = ("lot", round(cx0), round(cy0), ri, k)
            mesh = choose(_u(*key, "body"), _u(*key, "mesh"))
            L, W, H = cat.size(mesh)
            nose_in = _u(*key, "nose") < 0.8
            yaw = yaw0 - 90.0 * facing + (0.0 if nose_in else 180.0) + 3.0 * (_u(*key, "j") - 0.5)
            z = on_ground(sx, sy, L, W, yaw, ground(sx, sy) - 0.05)
            fp = _rect(sx, sy, L + 0.1, W + 0.1, yaw)
            if any(on_lane(px, py, z) for px, py in list(fp.exterior.coords)[:4] + [(sx, sy)]):
                counts["skip_lane"] += 1
                continue
            if clear.hits(fp) or cars_grid.hits(fp):
                counts["skip_obstacle"] += 1
                continue
            cars_grid.add(_rect(sx, sy, L + 0.3, W + 0.3, yaw))
            place(mesh, sx, sy, z, yaw, zone(sx, sy, None), _u(*key), "lot_" + src)
    meshes = sorted(mesh_index, key=mesh_index.get)
    # the last word: the OpenDRIVE's own lanes (CARLA's waypoint queries miss a car on a folded or overlapping road)
    if (mdir / "map.xodr").exists() and slots:
        sizes = {cat.path(m): cat.by_name[m][1] for m in meshes}
        lots = {src_names.index(k) for k in LOT_SOURCES}
        bad = lane_conflicts({"slots": slots, "meshes": [cat.path(m) for m in meshes], "sources": src_names},
                             sizes, mdir / "map.xodr")
        for i, why in bad.items():
            counts["skip_xodr_" + why] += 1
            if slots[i][7] in lots:
                n_stalls[0] -= 1
            else:
                n_kerb -= 1
                n_stalls[0] -= 1
        slots[:] = drop_slots(slots, bad)
        # ... and the real cycle paths, footways and crossings, which a twin's OpenDRIVE may have turned into parking
        # lanes or left out (separate OSM cycle tracks, BGT fietspaden)
        bad = path_conflicts({"slots": slots, "meshes": [cat.path(m) for m in meshes], "sources": src_names}, sizes,
                             mdir, geo)
        for i, why in bad.items():
            counts["skip_path_" + why] += 1
            n_stalls[0] -= 1
            if slots[i][7] not in lots:
                n_kerb -= 1
        slots[:] = drop_slots(slots, bad)
    counts["kerb_stalls"], counts["lot_stalls"] = n_kerb, n_stalls[0] - n_kerb
    out = {"version": VERSION, "catalog": cat.version, "cell_m": 100.0, "meshes": [cat.path(m) for m in meshes],
           "zones": ZONES, "sources": src_names, "region": reg_name, "fleet": (reg or {}).get("source"),
           "slots": slots, "counts": dict(counts), **({"level": mc["carla_level"]} if baked else {})}
    (mdir / "parked.json").write_text(json.dumps(out, separators=(",", ":")))
    zc = defaultdict(int)
    for sl in slots:
        if len(sl) <= 8:
            zc[ZONES[sl[5]]] += 1
    log(f"parked: {n_kerb} kerb stalls ({', '.join(f'{k[5:]} {v}' for k, v in sorted(counts.items()) if k.startswith('side_'))} "
        f"road sides), {n_stalls[0] - n_kerb} in car parks ({len(areas)} parking areas); zones "
        f"{', '.join(f'{k} {v}' for k, v in sorted(zc.items()))}; skipped {counts['skip_lane']} on lanes, "
        f"{counts['skip_obstacle']} at objects, {counts['skip_intersection']} at intersections, "
        f"{counts['skip_crossing_stop_signals']} at crossings/stops/signals, {counts['skip_xodr_lane']} in a lane "
        f"and {counts['skip_xodr_kink'] + counts['skip_xodr_angle']} askew or on a folded road by the OpenDRIVE "
        f"; {counts['skip_path_cycle']} on cycle paths, {counts['skip_path_foot']} on footways and "
        f"{counts['skip_path_crossing']} on crossings (OSM/BGT/OpenDRIVE) -> {mdir / 'parked.json'}")
    return {"parked_" + k: v for k, v in counts.items() if not k.startswith("skip")}


class _Seg:
    """A segment of an OSM way, with the way's index and direction (shapely geometries take no attributes)."""

    def __init__(self, line, way, d):
        self.line, self.way, self.dir, self.bounds = line, way, d, line.bounds

    def intersects(self, geom):
        return self.line.intersects(geom)


def _cands(grid, geom):
    x0, y0, x1, y1 = geom.bounds
    out = set()
    for i in range(int(x0 // grid.cell), int(x1 // grid.cell) + 1):
        for j in range(int(y0 // grid.cell), int(y1 // grid.cell) + 1):
            out.update(grid.cells.get((i, j), ()))
    return out


def _edge_mids(poly):
    c = list(poly.exterior.coords)[:4]
    return [((c[i][0] + c[(i + 1) % 4][0]) / 2, (c[i][1] + c[(i + 1) % 4][1]) / 2) for i in range(4)]


def _edge_point(w, road, lid, s, smin, smax, side, lane_at):
    """The outer edge of lane w (lane lid of road at s) on that side, in CARLA x, y."""
    ux, uy = _ref_dir(road, lid, s, smin, smax, lane_at)
    nx, ny = (-uy, ux) if side == "right" else (uy, -ux)
    return w.transform.location.x + nx * w.lane_width / 2, w.transform.location.y + ny * w.lane_width / 2


def _ref_dir(road, lid, s, smin, smax, lane_at):
    """Unit vector along the road's reference line (increasing s) at s, from two points of the lane."""
    a, b = max(smin, s - 1.0), min(smax, s + 1.0)
    wa, wb = lane_at(road, lid, a), lane_at(road, lid, b)
    if wa is None or wb is None or b - a < 0.2:
        w = wa or wb
        r = math.radians(w.transform.rotation.yaw)
        return math.cos(r), math.sin(r)
    dx = wb.transform.location.x - wa.transform.location.x
    dy = wb.transform.location.y - wa.transform.location.y
    n = math.hypot(dx, dy) or 1.0
    return dx / n, dy / n


# --- checks against the map's own lane geometry (no CARLA needed) ---------------------------------------------------

# lanes a car must not stand in: everything that moves along a road (a car's box may reach INTRUDE_M into one: the
# rounding of the stored transform, a mirror over the lane line)
TRAFFIC_LANES = {"driving", "bidirectional", "biking", "bus", "taxi", "hov", "tram", "entry", "exit", "onRamp",
                 "offRamp", "connectingRamp", "slipLane"}
INTRUDE_M = 0.10
KINK_DEG = 15.0         # the road turns by more than this under one kerb car: a fold or a sharp bend, no kerb stall
ANGLE_TOL = 12.0        # a kerb car stands parallel, diagonal (DIAGONAL_DEG) or perpendicular to its road, +- this
REF_REACH = 15.0        # m: the road a kerb car belongs to has its reference line this close


def _turn(a, b):
    """Smallest angle (degrees) between two directions given in degrees."""
    d = (a - b) % 360.0
    return min(d, 360.0 - d)


def _car_box(slot, m):
    """The footprint of a parked.json car slot (catalogue entry m: ext, off) as a shapely polygon, and its length."""
    yaw = math.radians(slot[4])
    ux, uy, vx, vy = math.cos(yaw), math.sin(yaw), -math.sin(yaw), math.cos(yaw)
    ox, oy = m["off"][0], m["off"][1]
    cx, cy = slot[1] + ox * ux + oy * vx, slot[2] + ox * uy + oy * vy     # the box centre (the actor is its pivot)
    hl, hw = m["ext"][0], m["ext"][1]
    from shapely.geometry import Polygon
    return Polygon([(cx + a * hl * ux + b * hw * vx, cy + a * hl * uy + b * hw * vy)
                    for a, b in ((1, 1), (1, -1), (-1, -1), (-1, 1))]), 2 * hl


def lane_conflicts(data, sizes, xodr):
    """Kerb and car-park cars of a parked.json (data) that stand where no car may, checked against the OpenDRIVE's own
    lane geometry (odroutline: no CARLA): {slot index: reason}. sizes: mesh path -> catalogue entry (ext, off).

    - "lane": the car's box reaches more than INTRUDE_M into a lane traffic uses (driving, cycle, bus, ...);
    - "kink": a kerb car where its road's reference line turns by more than KINK_DEG over the car's length (the twin
      export's folded reference lines: Eindhoven's road 477 runs at 150 deg, -56 deg and 98 deg within 20 m, and the
      cars placed along it stood 26-38 deg to the kerb, one of them 0.4 m into the driving lane, r73k);
    - "angle": a kerb car neither parallel, diagonal nor perpendicular to the road nearest it (within ANGLE_TOL).
    The planning in build() checks lanes through CARLA's waypoint queries, which a twin's overlapping or folded
    roads can fool; this is the last word on every map."""
    from shapely.geometry import LineString, Polygon
    from shapely.strtree import STRtree
    from . import odroutline as od
    roads, _ = od.parse(xodr)
    polys = []
    for r in roads:
        for ring in od.lane_outlines(r, TRAFFIC_LANES, 1.0):
            g = Polygon([(x, -y) for x, y in ring])        # OpenDRIVE y north -> CARLA y south
            g = g if g.is_valid else g.buffer(0)
            if not g.is_empty and g.area > 0.5:
                polys.append(g)
    segs, seg_at = [], []
    for ri, r in enumerate(roads):
        if r.junction != "-1" or r.length < 1.0:
            continue
        n = max(1, int(math.ceil(r.length)))
        pts = [r.ref(r.length * k / n) for k in range(n + 1)]
        for k, (a, b) in enumerate(zip(pts, pts[1:])):
            segs.append(LineString([(a[0], -a[1]), (b[0], -b[1])]))
            seg_at.append((ri, r.length * k / n, r.length / n))
    ptree, stree = STRtree(polys) if polys else None, STRtree(segs) if segs else None
    lots = {i for i, s in enumerate(data.get("sources", SOURCES)) if s in LOT_SOURCES}

    def hits(tree, geom):
        return [int(i) for i in tree.query(geom)] if tree is not None else []

    def heading(r, s):
        return -math.degrees(r.ref(min(r.length, max(0.0, s)))[2])      # CARLA yaw of the reference line

    out = {}
    from shapely.geometry import Point
    for i, sl in enumerate(data["slots"]):
        if len(sl) > 8:
            continue        # a car's window glass: goes with its car
        m = sizes.get(data["meshes"][sl[0]])
        if not m:
            continue
        box, length = _car_box(sl, m)
        depth = 0.0
        for k in hits(ptree, box):
            g = polys[k]
            if not g.intersects(box):
                continue
            c = list(box.exterior.coords)[:4]
            probes = c + [((a[0] + b[0]) / 2, (a[1] + b[1]) / 2) for a, b in zip(c, c[1:] + c[:1])] + \
                [(box.centroid.x, box.centroid.y)]
            for p in probes:
                pt = Point(p)
                if g.contains(pt):
                    depth = max(depth, g.exterior.distance(pt))
        if depth > INTRUDE_M:
            out[i] = "lane"
            continue
        if len(sl) > 7 and sl[7] in lots or stree is None:
            continue
        c = box.centroid
        near = hits(stree, c.buffer(REF_REACH))
        if not near:
            continue
        k = min(near, key=lambda j: segs[j].distance(c))
        if segs[k].distance(c) > REF_REACH:
            continue
        ri, s0, ds = seg_at[k]
        r = roads[ri]
        s = s0 + segs[k].project(c) / max(segs[k].length, 1e-9) * ds
        hs = [heading(r, s + d) for d in (-length / 2, 0.0, length / 2)]
        if max(_turn(hs[0], hs[1]), _turn(hs[1], hs[2]), _turn(hs[0], hs[2])) > KINK_DEG:
            out[i] = "kink"
            continue
        dev = _turn(sl[4], hs[1])
        dev = min(dev, 180.0 - dev)        # either way along the road
        if not (dev <= ANGLE_TOL or abs(dev - DIAGONAL_DEG) <= ANGLE_TOL or dev >= 90.0 - ANGLE_TOL):
            out[i] = "angle"
    return out


def drop_slots(slots, bad):
    """parked.json slots without the cars at the indices in bad and their window glass (the slots right after a car
    that are longer than 8)."""
    out, skip = [], False
    for i, sl in enumerate(slots):
        if len(sl) <= 8:
            skip = i in bad
        if not skip:
            out.append(sl)
    return out


# --- real cycle paths, footways and crossings under the cars (no CARLA needed) --------------------------------------

# How much of a car's footprint may lie on each: a car with more stands on it. A cycle path or a crossing: a quarter
# (a car beside a cycle track whose drawn line passes 1 m off its door keeps its place); a footway: half (a mirror or
# a kerb overhang, half_on_kerb parking and a pavement drawn a little wide stay)
PATH_SHARE = {"cycle": 0.25, "crossing": 0.05, "foot": 0.5}
PATH_WIDTH = {"cycle": 2.0, "foot": 1.5, "crossing": 4.0}    # m: a way's width when OSM does not tag it
FOOT_WAYS = {"footway", "pedestrian", "path", "steps", "bridleway", "corridor", "platform"}
BGT_PATHS = {"fietspad": "cycle", "voetpad": "foot", "voetgangersgebied": "foot", "voetpad op trap": "foot"}


class _XodrGeo:
    """lat/lon -> CARLA x, y through an OpenDRIVE's own geoReference (pyproj; a map folder without geo.net.xml or
    without sumolib, e.g. tools/check_parked.py on a machine with no SUMO)."""

    def __init__(self, xodr):
        import re
        from pyproj import Transformer
        from . import odroutline as od
        _, georef = od.parse(xodr)
        georef = re.sub(r"\s*\+geoidgrids=\S+|\s*\+vunits=\S+", "", georef or "")
        if "+proj" not in georef:
            raise ValueError(f"{xodr}: no geoReference")
        self._t = Transformer.from_crs("EPSG:4326", georef, always_xy=True)

    def to_carla(self, lat, lon):
        x, y = self._t.transform(lon, lat)
        return x, -y


def offline_geo(mdir):
    """The map's Geo (geo.net.xml through sumolib) where it can be had, else its OpenDRIVE's geoReference, else None."""
    mdir = Path(mdir)
    if (mdir / "geo.net.xml").exists():
        try:
            from .geo import Geo
            return Geo(mdir / "geo.net.xml")
        except Exception:  # noqa: BLE001 - no sumolib here: the OpenDRIVE's projection is the same one
            pass
    try:
        return _XodrGeo(mdir / "map.xodr")
    except Exception:  # noqa: BLE001 - no geoReference (a CARLA town) or no pyproj
        return None


def _path_ways(mdir):
    """[(tags, [(lat, lon), ...])] of the map's OSM ways that are not car roads' carriageways (cycle and foot ways,
    crossings): map.osm (maps from OSM), else real/osm_streets.json (a baked level's Overpass cache), and the cycle
    ways of real/osm_cycling.json (cycling.py's cache; maps built before osm_streets.json have it)."""
    mdir = Path(mdir)
    out = []
    if (mdir / "map.osm").exists():
        import xml.etree.ElementTree as ET
        root = ET.parse(mdir / "map.osm").getroot()
        nodes = {n.get("id"): (float(n.get("lat")), float(n.get("lon"))) for n in root.iter("node")}
        for w in root.iter("way"):
            tags = {t.get("k"): t.get("v") for t in w.findall("tag")}
            if tags.get("highway") or tags.get("area:highway"):
                out.append((tags, [nodes[r.get("ref")] for r in w.findall("nd") if r.get("ref") in nodes]))
    seen = set()
    for name in (("osm_cycling.json",) if out else ("osm_streets.json", "osm_cycling.json")):
        f = mdir / "real" / name
        try:
            data = json.loads(f.read_text()) if f.exists() else {}
        except ValueError:
            data = {}
        for el in data.get("elements", []):
            wid = el.get("id")
            if el.get("type") == "way" and el.get("geometry") and (wid is None or wid not in seen):
                seen.add(wid)
                out.append((el.get("tags") or {}, [(q["lat"], q["lon"]) for q in el["geometry"] if q]))
    return out


def _way_kind(tags):
    """"cycle", "foot", "crossing" or None for an OSM way. Sidewalks drawn as their own footway=sidewalk lines are
    left out: they run along the kerb a metre or two off the twin's (Salamanca: 38 cars in the twin's own parking lanes
    under such a line), and the OpenDRIVE's sidewalk lanes stand for them."""
    hw = tags.get("highway") or tags.get("area:highway")
    if "crossing" in (tags.get("footway"), tags.get("cycleway"), tags.get("path")):
        return "crossing"
    if hw == "cycleway" or hw in ("path", "footway", "bridleway") and tags.get("bicycle") == "designated":
        return "cycle"
    if hw in FOOT_WAYS and tags.get("footway") != "sidewalk":
        return "foot"
    return None


def path_areas(mdir, geo=None):
    """{"cycle" | "foot" | "crossing": [shapely polygons in CARLA x, y]}: the real cycle paths, footways and crossings
    of a map, from every source it has:

    - its OpenDRIVE: biking lanes (cycle), sidewalk and walking lanes (foot), crosswalk objects (crossing);
    - OSM (map.osm or real/osm_streets.json): highway=cycleway and designated cycle paths, footways, paths, steps and
      pedestrian areas, footway/cycleway=crossing ways, as wide as their width tag (else PATH_WIDTH);
    - the Netherlands' BGT (real/bgt.json): wegdeel fietspad (cycle), voetpad, voetgangersgebied and voetpad op trap
      (kind "foot_bgt": path_conflicts holds lane cars only to the OpenDRIVE's and OSM's footways, see there).

    A twin's export draws its roads from OSM's centre lines and its street canyons; where OSM maps the cycle track as a
    way of its own beside the road, the canyon's leftover between the carriageway and the pavement became a parking lane
    on top of it (EhvCentre: 132 cars of its parking lanes over the BGT's fietspaden, r74k). These are the real paths
    whatever the OpenDRIVE says."""
    from shapely.geometry import LineString, Point, Polygon
    from . import odroutline as od
    mdir = Path(mdir)
    out = defaultdict(list)

    def add(kind, g):
        g = g if g.is_valid else g.buffer(0)
        if not g.is_empty and g.area > 0.3:
            out[kind].append(g)
    xodr = mdir / "map.xodr"
    if xodr.exists():
        roads, _ = od.parse(xodr)
        for r in roads:
            for kind, types in (("cycle", {"biking"}), ("foot", {"sidewalk", "walking"})):
                for ring in od.lane_outlines(r, types, 1.0):
                    add(kind, Polygon([(x, -y) for x, y in ring]))
        from .stoplines import xodr_crosswalks
        for ring in xodr_crosswalks(xodr):
            add("crossing", Polygon([(x, -y) for x, y in ring]))
    geo = geo or offline_geo(mdir)
    if geo is None:
        return dict(out)
    for tags, ll in _path_ways(mdir):
        kind = _way_kind(tags)
        if kind is None or len(ll) < 2:
            continue
        pts = [geo.to_carla(lat, lon) for lat, lon in ll]
        try:
            w = float(str(tags.get("width", "")).replace(",", ".").rstrip(" m"))
        except ValueError:
            w = 0.0
        w = w if 0.8 <= w <= 10.0 else PATH_WIDTH[kind]
        closed = len(pts) > 3 and pts[0] == pts[-1]
        if closed and (tags.get("area") == "yes" or tags.get("area:highway") or tags.get("highway") == "pedestrian"):
            add(kind, Polygon(pts))
        else:
            add(kind, LineString(pts).buffer(w / 2, cap_style=2))
    f = mdir / "real" / "bgt.json"
    if f.exists():
        from .bgt import _xy_many
        try:
            bgt = json.loads(f.read_text())
        except ValueError:
            bgt = {}
        for s in bgt.get("surfaces", []):
            kind = BGT_PATHS.get(s.get("f")) if s.get("c") == "wegdeel" else None
            rings = [_xy_many(geo, r) for r in s.get("r", []) if len(r) >= 4] if kind else []
            if rings:
                add("foot_bgt" if kind == "foot" else kind, Polygon(rings[0], rings[1:]))
    return dict(out)


def path_conflicts(data, sizes, mdir, geo=None, areas=None):
    """Cars of a parked.json (data) that stand on a real cycle path, footway or crossing (path_areas): {slot index:
    "cycle" | "crossing" | "foot"}, when more than PATH_SHARE of the car's footprint lies on one (the first of cycle,
    crossing, foot that it meets). Kerb, lay-by and car-park cars alike, on every map; no CARLA needed. A car whose
    side OSM tags with parking (source osm_tag) may stand on a footway: the tag may say on_kerb or half_on_kerb, and
    where the twin's carriageway is wider than the BGT's the tagged lane lies on its pavement (TUe campus). Lane cars
    (osm_tag, parking_lane) are not held to the BGT's footways either: the level's street is the twin's cross section,
    drawn from OSM's centre lines up to 2-3 m beside the BGT's (EhvCity: 8,066 of its 31,468 lane cars stand half on a
    BGT voetpad and in their own parking lane, beside the BGT's parkeervlak), so a lane car on a footway is one on the
    OpenDRIVE's own sidewalk or an OSM footway; car-park and lay-by cars are held to all three."""
    from shapely.ops import unary_union
    from shapely.strtree import STRtree
    areas = path_areas(mdir, geo) if areas is None else areas
    trees = {k: (STRtree(v), v) for k, v in areas.items() if v}
    srcs = data.get("sources", SOURCES)
    tagged = srcs.index("osm_tag") if "osm_tag" in srcs else None
    lane_src = {srcs.index(n) for n in ("osm_tag", "parking_lane") if n in srcs}
    out = {}
    for i, sl in enumerate(data["slots"]):
        if len(sl) > 8:
            continue        # a car's window glass: goes with its car
        m = sizes.get(data["meshes"][sl[0]])
        if not m:
            continue
        box, _ = _car_box(sl, m)
        a = box.area or 1.0
        src = sl[7] if len(sl) > 7 else None
        for kind in ("cycle", "crossing", "foot", "foot_bgt"):
            if (kind not in trees or kind == "foot" and tagged is not None and src == tagged
                    or kind == "foot_bgt" and src in lane_src):
                continue
            tree, geoms = trees[kind]
            near = [geoms[int(j)] for j in tree.query(box)]
            if not near:
                continue
            hit = [g.intersection(box) for g in near if g.intersects(box)]
            on = unary_union(hit).area if len(hit) > 1 else (hit[0].area if hit else 0.0)
            if on / a > PATH_SHARE[kind.replace("_bgt", "")]:
                out[i] = kind.replace("_bgt", "")
                break
    return out


def catalogue_sizes(version):
    """mesh path -> {ext, off} of the parked-car catalogue (data/parked_cars.json) for a CARLA version."""
    try:
        return json.loads((DATA / "parked_cars.json").read_text()).get(version, {})
    except (OSError, ValueError):
        return {}


def photo_on(tc):
    """map.photoreal is on for this trial (Google's photo mesh over a baked level)."""
    v = (tc.get("map") or {}).get("photoreal")
    return v not in (None, False, "", "off", "none", "false")


# --- trial time ----------------------------------------------------------------------------------------------------

def trial_data(mdir, tc, log=print):
    """scenery.json-like data of the stalls taken at the trial's local time ({meshes, items, cell_m}), or None."""
    pc = (tc.get("simulation") or {}).get("parked") or {}
    f = Path(mdir) / "parked.json"
    if not pc.get("enabled", True) or not ((tc.get("map") or {}).get("scenery") or {}).get("parked", True) \
            or not f.exists():
        return None
    data = json.loads(f.read_text())
    from datetime import datetime
    from . import transit
    bb = tc["map"]["bbox"]
    text = str((tc.get("simulation") or {}).get("time") or "").strip()
    when = None
    for fmt in ("%Y-%m-%d %H:%M", "%Y-%m-%dT%H:%M"):     # a full date and time needs no clock of the place
        try:
            when = datetime.strptime(text, fmt)
        except ValueError:
            pass
    if when is None:
        try:
            when = transit.trial_time(text or None, ((bb[0] + bb[2]) / 2, (bb[1] + bb[3]) / 2), Path(mdir) / "real")
        except Exception:  # noqa: BLE001 - offline: 08:00 on a weekday
            when = transit.trial_time(None)
    day, hour = transit.day_type(when), when.hour
    fixed = pc.get("occupancy", "auto")
    occ = {z: (float(fixed) if fixed not in (None, "auto") else occupancy(z, day, hour)) for z in ZONES}
    slots = data["slots"]
    if photo_on(tc):
        # Google's photo mesh (map.photoreal) has the real car parks with their photographed cars; its cut (photoreal
        # cut_mask) removes the photo mesh only over the twin's lanes, parking lanes included. So CARLA's cars stand
        # in the parking lanes (where the photographed ones were cut away) and none on the car parks
        lots = {SOURCES.index(k) for k in LOT_SOURCES}
        kept = [s for s in slots if len(s) < 8 or s[7] not in lots]
        if len(kept) < len(slots):
            log(f"parked: {sum(1 for s in slots if len(s) <= 8) - sum(1 for s in kept if len(s) <= 8)} car park "
                f"stalls left to the photo mesh's own cars (map.photoreal)")
        slots = kept
    slots, dropped = off_bus_stops(slots, bus_stop_zones(mdir))
    if dropped:
        log(f"parked: {dropped} stalls at bus stops left empty (transit.json)")
    items = [[s[0], s[1], s[2], s[3], s[4], 1.0, "parked"] for s in slots if s[6] < occ[ZONES[s[5]]]]
    n = sum(1 for s in slots if len(s) <= 8)        # (a car's window glass is a slot of its own)
    taken = sum(1 for s in slots if len(s) <= 8 and s[6] < occ[ZONES[s[5]]])
    log(f"parked: {taken} of {n} stalls taken at {when:%a %H:%M} ({day}; occupancy "
        f"{', '.join(f'{z} {occ[z]:.2f}' for z in ZONES)})")
    if (tc.get("map") or {}).get("carla_level") and "snapped" not in data:
        log("parked: at OpenDRIVE heights; tools/snap_scenery.py stands the cars on the level's own ground")
    return {"meshes": data["meshes"], "items": items, "cell_m": data.get("cell_m", 100.0), "catalog": data["catalog"]}


PARKED_ROLE = "parked"      # role_name of the parked cars that are vehicle actors
PLAIN_CARS = (("vehicle.kia.niro", 0.55), ("vehicle.ue4.bmw.grandtourer", 0.45))    # the plain 1.0 cars that fit a
# stall (4.5 and 4.6 m; the stalls lie 4.9 m apart or more) and their shares: a compact crossover and a people carrier
# more of them on a server whose content has them without emblems (liveries.see; 4.2 to 4.7 m): a small hatchback, two
# saloons and a coupe
FREED_CARS = (("vehicle.mini.cooper", 0.4), ("vehicle.tesla.model3", 0.2), ("vehicle.ue4.mercedes.ccc", 0.15),
              ("vehicle.ue4.audi.tt", 0.1))
VAN_MESHES, PLAIN_VAN = {"SM_MercedesSprinter_Parked"}, "vehicle.sprinter.mercedes"     # (5.9 m: stalls that got a van)
BLANK_PLATES = {"SM_TeslaM3_parked"}        # plain meshes with a blank plate: they stay, one more model in the street
SPAWN_UP_M = 200.0
ACTOR_M = 60.0              # vehicle actors stand within this of the participants' routes; the cars farther off stay
# static meshes, their emblems and plates too small to read (an emblem 3 pixels wide in a 1080p film): 430 actors within
# 250 m of a drive ran a 32 GB card out of memory in a film, 199 within 60 m of its route do not
_actors = set()             # ids of the parked cars that are vehicle actors (not traffic: crowdpeds._vehicles)


def is_parked_actor(actor_id):
    return actor_id in _actors


def plain_stalls(data, tc, log=print):
    """trial_data without makers' emblems: a stall whose static mesh has one (data/vehicle_liveries.json "parked")
    gets a plain car's mesh, the same one every time, with that car's window glass. traffic.liveries: allow keeps
    CARLA's cars."""
    from . import liveries
    names = [m.rsplit(".", 1)[-1] for m in data["meshes"]]
    bad = {i for i, n in enumerate(names) if n in liveries.parked_blocked()}
    if not bad or liveries.allowed(tc):
        return data
    cat = catalogue_sizes(data["catalog"])
    by_name = {p.rsplit(".", 1)[-1]: p for p in cat}
    plain = [by_name[n] for n in liveries.parked_plain() if n in by_name]
    meshes, at, items, n = list(data["meshes"]), {}, [], 0

    def index(path):
        if path not in at:
            if path not in meshes:
                meshes.append(path)
            at[path] = meshes.index(path)
        return at[path]
    gone = {(it[1], it[2]) for it in data["items"] if it[0] in bad}
    for it in data["items"]:
        if (it[1], it[2]) not in gone:
            items.append(it)
        elif it[0] in bad:          # (else the window glass of a car that goes)
            n += 1
            if plain:
                p = plain[int(_u("plain", it[1], it[2]) * len(plain)) % len(plain)]
                items.append([index(p)] + list(it[1:]))
                if cat[p].get("glass"):
                    items.append([index(cat[p]["glass"])] + list(it[1:]))
    log(f"parked: {n} cars whose mesh shows a maker's emblem are plain ones (data/vehicle_liveries.json)"
        if plain else f"parked: {n} cars whose mesh shows a maker's emblem left out: no plain mesh for this server")
    return dict(data, meshes=meshes, items=items)


def _glass_meshes(catalog):
    return {c["glass"] for c in catalogue_sizes(catalog).values() if c.get("glass")}


def _parked_cars(base):
    class ParkedCars(base):
        """The parked cars as vehicle actors that stand still (no physics): plain cars (PLAIN_CARS) in the register's
        colours with the country's number plates. CARLA's static car meshes cannot take either: static.prop.mesh has
        no material or plate attribute, and their plates read "CARLA". The bridge, the crowd and the logs know them
        as parked cars, not traffic (on_spawn, is_parked_actor)."""

        def __init__(self, client, world, mdir, sc, log=print, on_spawn=None, data=None, paths=None):
            from . import fleet, liveries
            self.paths = [[(p[0], p[1]) for p in path] for path in paths or [] if path]
            self._near = {}
            self.names = [m.rsplit(".", 1)[-1] for m in data["meshes"]]
            seen, items = {}, []
            for it in data["items"]:            # one car per stall: a mesh's window glass is an item of its own
                car = seen.setdefault((it[1], it[2]), it)
                if car is it or self.names[car[0]] in BLANK_PLATES or not self.near(it):
                    items.append(it)
            self.lib = world.get_blueprint_library()
            bps = {b.id: b for b in self.lib.filter("vehicle.*")}
            ids = set(bps)
            free = liveries.freed("blocked")
            self.cars = [(b, w) for b, w in PLAIN_CARS if b in ids]
            self.cars += [(b, w) for b, w in FREED_CARS if b in free and b in ids
                          and bps[b].has_attribute("license_plate")]
            self.van = PLAIN_VAN if PLAIN_VAN in ids else None
            self.stays = {i for i, m in enumerate(data["meshes"])
                          if self.names[i] in BLANK_PLATES or m in _glass_meshes(data["catalog"])}
            n = sum(1 for it in items if not self.static(it))
            log(f"parked: {n} plain cars with the country's number plates (vehicle actors standing still)"
                + (f" within {ACTOR_M:.0f} m of the routes, static meshes farther off" if self.paths else ""))
            self.painter = fleet.Painter({"colors": sc["colors"]} if sc.get("colors") else None)

            def spawned(new):
                _actors.update(new)
                if on_spawn:
                    on_spawn(new)
            _actors.clear()
            super().__init__(client, world, mdir, sc, log, on_spawn=spawned, data=dict(data, items=items))

        def near(self, it):
            """The stall is within ACTOR_M of a participant's route (no route known: every stall is)."""
            xy = (it[1], it[2])
            if xy not in self._near:
                self._near[xy] = not self.paths or any(
                    _seg_dist(xy, a, b) <= ACTOR_M for path in self.paths for a, b in zip(path, path[1:] or path))
            return self._near[xy]

        def static(self, it):
            return it[0] in self.stays or not self.near(it)

        def car_of(self, it):
            """(blueprint id, colour) of a stall's car: the same on every run and as the camera comes back."""
            import random
            if self.van and self.names[it[0]] in VAN_MESHES:
                bp_id = self.van
            else:
                bp_id = _pick([b for b, _ in self.cars], [w for _, w in self.cars], _u("car", it[1], it[2]))
            self.painter.rng = random.Random(int(1e5 * _u("paint", it[1], it[2])))
            return bp_id, self.painter(bp_id)

        def car_at(self, x, y, reach=0.6):
            """car_of the stall at (x, y), or None (none there, or a static mesh): livingcity.py's leaving car."""
            it = next((i for i in self.prov_data["items"] if abs(i[1] - x) <= reach and abs(i[2] - y) <= reach
                       and not self.static(i)), None)
            return self.car_of(it) if it is not None else None

        def _mesh_cmd(self, it, tf):
            import carla
            from . import plates
            if self.static(it):
                return super()._mesh_cmd(it, tf)
            bp_id, colour = self.car_of(it)
            bp = self.lib.find(bp_id)
            bp.set_attribute("role_name", PARKED_ROLE)
            if bp.has_attribute("color"):
                bp.set_attribute("color", colour)
            plates.tag(bp)
            # spawned above the roofs and moved down: a vehicle's spawn is refused where its box touches the kerb, a
            # bollard or the next car (63 of 493 on the TU/e campus), a move is not
            up = carla.Transform(carla.Location(x=tf.location.x, y=tf.location.y, z=tf.location.z + SPAWN_UP_M),
                                 tf.rotation)
            me = carla.command.FutureActor
            return carla.command.SpawnActor(bp, up).then(carla.command.SetSimulatePhysics(me, False)).then(
                carla.command.ApplyTransform(me, tf))
    return ParkedCars


def as_actors(world, tc):
    """Whether this trial's parked cars are vehicle actors: simulation.parked.cars "vehicle", or "auto" in a trial
    that films (430 of them cost the server about 20 ms a tick, no matter for a film, too much for a live trial),
    where the server mounts the country's number plates and has a plain car, unless traffic.liveries lets CARLA's own
    cars through."""
    from . import liveries, plates
    pc = (tc.get("simulation") or {}).get("parked") or {}
    film = tc.get("film") or {}
    films = bool(film.get("camera") or film.get("cameras"))
    how = pc.get("cars", "auto")
    if how == "mesh" or how != "vehicle" and not films or liveries.allowed(tc) or not plates.value_for(""):
        return False
    bps = [b for b in world.get_blueprint_library().filter("vehicle.*") if b.id in dict(PLAIN_CARS)]
    return bool(bps) and all(b.has_attribute("license_plate") for b in bps)


def _seg_dist(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    d2 = dx * dx + dy * dy
    t = max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / d2)) if d2 else 0.0
    return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)


WALK_CLEAR_M = 0.7          # a parked car keeps this far from the line somebody of the trial walks: a walker's width and a bit


def off_walks(data, walks, log=print):
    """trial_data without the cars that stand in the way of the trial's own people: walks, the lines they walk or cross
    along ([[(x, y), ...], ...] in CARLA x, y). At eindhoven_crossing.yaml's kerb a parked car stood across the bot's
    way: it stepped off, met the car and stood there for the rest of the trial (CARLA, 2026-12-27)."""
    walks = [[(float(p[0]), float(p[1])) for p in w] for w in walks or [] if w]
    if not walks:
        return data
    cat, gone = catalogue_sizes(data["catalog"]), set()
    for it in data["items"]:
        size = cat.get(data["meshes"][it[0]])
        if size is None:                 # (a car's window glass goes with its car)
            continue
        hx, hy = size["ext"][0] + WALK_CLEAR_M, size["ext"][1] + WALK_CLEAR_M
        c, s = math.cos(math.radians(it[4])), math.sin(math.radians(it[4]))
        for w in walks:
            own = [((x - it[1]) * c + (y - it[2]) * s, -(x - it[1]) * s + (y - it[2]) * c) for x, y in w]
            if any(_meets_box(a, b, hx, hy) for a, b in zip(own, own[1:] or own)):
                gone.add((it[1], it[2]))
                break
    if not gone:
        return data
    log(f"parked: {len(gone)} stalls left empty where the trial's own people walk")
    return dict(data, items=[it for it in data["items"] if (it[1], it[2]) not in gone])


def _meets_box(a, b, hx, hy):
    """Whether the segment a-b meets the box |x| <= hx, |y| <= hy."""
    lo, hi = 0.0, 1.0
    for p, q, h in ((a[0], b[0], hx), (a[1], b[1], hy)):
        d = q - p
        if abs(d) < 1e-9:
            if abs(p) > h:
                return False
            continue
        t0, t1 = sorted(((-h - p) / d, (h - p) / d))
        lo, hi = max(lo, t0), min(hi, t1)
        if lo > hi:
            return False
    return True


def scenery(client, world, mdir, tc, log=print, on_spawn=None, paths=None, walks=None):
    """A scenery.Scenery streaming the parked cars of this trial around the participants, or None. paths: the
    participants' routes ([[(x, y), ...], ...]) that ParkedCars puts its vehicle actors along. walks: off_walks."""
    from .scenery import Scenery
    data = trial_data(mdir, tc, log)
    if not data or not data["items"]:
        return None
    data = off_walks(data, walks, log)
    pc = (tc.get("simulation") or {}).get("parked") or {}
    if as_actors(world, tc):
        if any(len(p) < 2 for p in paths or []):      # somebody may go anywhere: no emblem on the static cars either
            data = plain_stalls(data, tc, log)
        return _parked_cars(Scenery)(client, world, mdir, {"radius_m": float(pc.get("radius_m", 250.0)),
                                                           "kinds": ["parked"], "colors": (tc.get("traffic") or {}).get("_car_colors")}, log,
                                     on_spawn=on_spawn, data=data, paths=paths)
    data = plain_stalls(data, tc, log)
    if not data["items"]:
        return None
    return Scenery(client, world, mdir, {"radius_m": float(pc.get("radius_m", 250.0)), "kinds": ["parked"]}, log,
                   on_spawn=on_spawn, data=data)
