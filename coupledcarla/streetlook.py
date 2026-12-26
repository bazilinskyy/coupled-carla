"""Street furniture that looks like the place: regional prop sets, road wear and rooftop clutter (CARLA 1.0).

CARLA's own props are generic (US and Spanish lamp posts, benches, bins). On CARLA 1.0 with the CoupledCarla content
cooked into the server (/Game/CoupledCarla/Street, made by tools/street_props.py and tools/ue_street_props.py from
real dimensions; data/street_props.json lists them), scenery.py places a region's own instead:

- the Netherlands (map in NLD): lamp posts by the street-light register's mast type and height where the city has
  one (Eindhoven: type_drager_mast "AL 3,5 CONISCH" -> a 4 m post-top lamp, "AL 6 NEDAL" -> a 6 m mast with a top
  LED luminaire, "ST 9 STANDAARD" with an arm -> a 9 m steel mast with a 1.5 m arm, "DUBBEL" -> a double-arm mast,
  "GY 3,5" cast iron -> a lantern; lights that are not on a pole of their own are left out by nightlights.mount),
  else by height and distance to the road; at night with lamp lights, a lamp spawns as its own lit blueprint
  (tools/ue_lamp_lights.py: CARLA's lit lamp with our mesh and luminaire), or as CARLA's lit lamp in its place
  where the server lacks that blueprint (scenery.Scenery); the "Model
  Eindhoven" bench in the register's colour (zitbanken0), round or square bins in its colour (afvalbakken0),
  steel bollards (the red-brown "Amsterdammertje" in Amsterdam), rows of bike stands ("nietjes") by capacity,
  shark-teeth give-way lines at the register's B6 signs and OSM's give-way points, red asphalt on cycle lanes;
- the UK and Japan: their lamp columns and (UK) litter bins; elsewhere (and the US, which CARLA's own props are
  modelled on) CARLA's props as before;
- anywhere: road wear (cracks, repair patches, potholes where OSM maps a bad smoothness, oil spots in parking
  lanes and car parks, autumn leaves under deciduous street trees in autumn) and rooftop clutter (air-conditioning
  units, stair bulkheads, vents) inside flat roofs of buildings with measured heights (3DBAG, PLATEAU, ...).

Every mesh of the set has a stock CARLA fallback (scenery.json "fallbacks", as the Dutch sign faces have), so a
server without the content spawns CARLA's prop in its place; markings, decals and roof clutter have none and are
simply missing there. CARLA 0.9.16 cannot load new meshes without a source build (lin4080 has none): its catalogue
does not list them and it keeps CARLA's props. Ideas for road wear, rooftop clutter and furniture by country
standard come from BeamNG.Earth (github.com/TecnaGamer/BeamNG.Earth, MIT, TecnaGamer); no code was ported.
"""
import json
import math
import re
import zlib
from functools import lru_cache
from pathlib import Path
from .compat import left_lane, right_lane
from .geo import nearest_waypoint

DATA = Path(__file__).resolve().parent / "data" / "street_props.json"
REGION_OF = {"NLD": "NL", "GBR": "UK", "JPN": "JP"}
AMSTERDAM = (52.27, 4.72, 52.43, 5.08)       # s, w, n, e: the municipality, where the Amsterdammertje stands
LAMP_MESH = {"post_top": "SM_CC_NL_LampPostTop4", "top_led": "SM_CC_NL_LampTopLed6", "arm9": "SM_CC_NL_LampArm9",
             "arm12": "SM_CC_NL_LampArm12", "double": "SM_CC_NL_LampDouble10",
             "heritage": "SM_CC_NL_LampHeritage4"}
LAMP_H = {"post_top": 4.0, "top_led": 6.0, "arm9": 9.0, "arm12": 12.0, "double": 10.0, "heritage": 3.6}
SCALE_LIMITS = (0.75, 1.35)         # a mesh stands in for masts this much lower or higher (the luminaire scales too)


@lru_cache(maxsize=1)
def props():
    """{mesh name: spec} of data/street_props.json ({} without it)."""
    try:
        return json.loads(DATA.read_text())["meshes"]
    except (FileNotFoundError, KeyError, ValueError):
        return {}


def region(iso3, bbox=None):
    """The prop set for a country (ISO 3166 alpha-3): "NL", "UK", "JP" or None (CARLA's props)."""
    return REGION_OF.get((iso3 or "").upper())


_AREAS = None


def area_model(key, value, lat, lon):
    """The mesh a place's own furniture uses for an OSM (key, value) at (lat, lon), or None."""
    global _AREAS
    if _AREAS is None:
        import json
        from pathlib import Path
        from shapely.geometry import Polygon
        p = Path(__file__).with_name("data") / "furniture_areas.json"
        rows = json.loads(p.read_text()).get("areas", []) if p.exists() else []
        _AREAS = [(Polygon([(lo, la) for la, lo in a["polygon"]]), a["models"]) for a in rows]
    want = f"{key}={value}"
    from shapely.geometry import Point
    for poly, models in _AREAS:
        if want in models and poly.contains(Point(lon, lat)):
            return models[want]
    return None


def in_amsterdam(bbox):
    if not bbox:
        return False
    lat, lon = (bbox[0] + bbox[2]) / 2, (bbox[1] + bbox[3]) / 2
    s, w, n, e = AMSTERDAM
    return s <= lat <= n and w <= lon <= e


def fallbacks(names, cat):
    """{our mesh path: stock CARLA mesh path} for our meshes among `names` that have a stock stand-in."""
    out = {}
    for n in names:
        spec = props().get(n)
        if spec and spec.get("fallback") and n in cat and spec["fallback"] in cat:
            out[cat.path(n)] = cat.path(spec["fallback"])
    return out


def _num(text):
    m = re.search(r"\d+(?:[.,]\d+)?", str(text or ""))
    return float(m.group(0).replace(",", ".")) if m else None


def parse_mast(mast, arm=None):
    """The register's mast and arm types -> (material, height m or None, arm kind, arm length m).
    material: AL aluminium, ST steel, GY cast iron, BB built-in (wall, ceiling, pavement: no mast), TRAP a
    floodlight mast with a ladder; arm kind: None, "single", "double", "top" (a short spigot), "wall"."""
    s = str(mast or "").upper().strip()
    mat = None
    if "TRAP" in s:
        mat = "TRAP"
    else:
        mm = re.match(r"(AL|ST|GY|BB|HO|BE|GI|PO)\b", s)
        mat = mm.group(1) if mm else None
    h = None
    mh = re.match(r"[A-Z]+\s+(\d+(?:[.,]\d+)?)", s)
    if mh and mat not in ("BB", None):
        h = float(mh.group(1).replace(",", "."))
        if h > 30:
            h = None
    a = str(arm or "").upper()
    kind, length = None, 0.0
    if "WAND" in a:
        kind = "wall"
    elif "DUB" in a:
        kind, length = "double", _num(a.split("DUB", 1)[1]) or 1.5
    elif "ENKEL" in a or re.search(r"\bUE\d", a):
        kind, length = "single", _num(a.split("ENKEL", 1)[-1]) or 1.0
        if length > 5:          # a size code (100 X 162) rather than the arm's length
            length = 1.5 if "1,5" in a or "1.5" in a else 1.0
    elif "OPZET" in a or "AU." in a or "ZETBEUGEL" in a or re.search(r"0[,.][1-4]", a):
        kind, length = "top", 0.2
    return mat, h, kind, length


class Chooser:
    """The regional mesh for a lamp or a piece of furniture, given a catalogue (only meshes it lists are used)."""

    def __init__(self, cat, iso3=None, bbox=None, enabled=True):
        self.cat = cat
        self.region = region(iso3, bbox) if enabled else None
        self.iso3 = (iso3 or "").upper() if enabled else None     # signage.py's locale (generated local ads)
        self.amsterdam = in_amsterdam(bbox)
        self.counts = {}

    def _have(self, name):
        return name is not None and name in self.cat

    def _count(self, key):
        self.counts[key] = self.counts.get(key, 0) + 1

    def street_lamp(self, tags, near_road):
        """(mesh, scale, has_arm) for a street lamp on a pole of its own (scenery.py leaves the others out by
        nightlights.mount), or None to keep CARLA's choice. Register tags: support:register (type_drager_mast),
        lamp_arm (type_drager_uithouder), height (the light point's)."""
        if self.region is None:
            return None
        mat, h, kind, length = parse_mast(tags.get("support:register"), tags.get("lamp_arm"))
        if h is None:
            h = _num(tags.get("height")) if tags.get("height") else None
        if self.region in ("UK", "JP"):
            if not near_road:
                return None
            self._count("lamp_column" if self.region == "UK" else "lamp_gooseneck")
            mesh = "SM_CC_UK_LampColumn8" if self.region == "UK" else "SM_CC_JP_LampGooseneck8"
            return self._scaled(mesh, 8.0, h, True)
        if mat == "TRAP":
            style = "arm12"
            h = h or 15.0
        elif mat == "GY":
            style = "heritage"
        elif kind == "double":
            style = "double"
        elif h is None:
            style = "top_led" if near_road else "post_top"
        elif h <= 4.5:
            style = "top_led" if kind == "single" and length >= 1.0 else "post_top"
        elif h <= 7.5:
            style = "arm9" if kind == "single" and length >= 1.0 and h >= 7.0 else "top_led"
        elif h <= 10.5:
            style = "arm9"
        else:
            style = "arm12"
        got = self._scaled(LAMP_MESH[style], LAMP_H[style], h, style not in ("post_top", "heritage"))
        if got:
            self._count("lamp_" + style)
        return got

    def _scaled(self, mesh, mesh_h, h, arm):
        if not self._have(mesh):
            return None
        s = 1.0 if not h else max(SCALE_LIMITS[0], min(SCALE_LIMITS[1], h / mesh_h))
        return mesh, round(s, 3), arm

    def furniture(self, key, value, tags, uid=0, latlon=None):
        """The regional mesh for an OSM-style (key, value) feature, or None (CARLA's). A place with its own
        furniture (data/furniture_areas.json: the TU/e campus's bins) wins inside its polygon."""
        if latlon is not None:
            own = area_model(key, value, *latlon)
            if own and self._have(own):
                self._count(own)
                return own
        if (key, value) == ("man_made", "flagpole"):         # any country
            name = "SM_CC_Any_Flagpole8"
            if self._have(name):
                self._count("flagpole")
                return name
        if (key, value) == ("amenity", "post_box"):     # any country: our plain post box (SM_MailBox has an emblem)
            if self._have("SM_CC_Any_PostBox"):
                self._count("SM_CC_Any_PostBox")
                return "SM_CC_Any_PostBox"
            return None
        if (key, value) == ("amenity", "vending_machine"):      # any country: our neutral machines, no brand
            sells = str(tags.get("vending") or "").split(";")
            name = "SM_CC_Any_ParkingMeter" if "parking_tickets" in sells else "SM_CC_Any_VendingMachine"
            if self._have(name):
                self._count(name)
                return name
            return None     # not CARLA's SM_CarlaCola (data/branded_props.json): none on a server without ours
        if key == "advertising" and value in ("column", "poster_box", "board", "billboard"):
            # the mapped ones keep their place; what they show is generated in the local language (signage.py)
            from . import signage
            loc = signage.locale(self.iso3)
            fam = {"column": "AdColumn", "poster_box": "Mupi", "board": "Mupi", "billboard": "BillboardStand"}[value]
            name = signage.pick(signage.variants(self.cat, loc, fam), uid) if loc else None
            if name is None and value == "column":      # a Morris column in any country (three poster sets)
                name = f"SM_CC_Any_AdColumn_{'ABC'[zlib.crc32(str(uid).encode()) % 3]}"
            if self._have(name):
                self._count("ad_" + value)
                return name
        if self.region is None:
            return None
        kv = (key, value)
        name = None
        model = str(tags.get("ehv:model") or "").lower()
        colour = str(tags.get("colour") or "").lower()
        if self.region == "NL":
            if kv == ("amenity", "bench"):
                if "picknick" in model:
                    return None
                light = "licht" in colour or colour in ("light_brown", "tan", "beige")
                name = "SM_CC_NL_BenchEindhoven_" + ("LightBrown" if light else "DarkBrown")
            elif kv == ("amenity", "waste_basket"):
                if "constructo" in model or "beton" in model:
                    name = "SM_CC_NL_BinSquare_Grey"
                else:
                    grey = "grijs" in colour or "grey" in colour or "gray" in colour
                    if not colour and not model:        # OSM bins without data: the register's mix (62 % green)
                        grey = zlib.crc32(str(uid).encode()) % 100 < 38
                    name = "SM_CC_NL_BinRound_" + ("Grey" if grey else "Green")
            elif kv == ("barrier", "bollard"):
                name = "SM_CC_NL_Amsterdammertje" if self.amsterdam else "SM_CC_NL_Bollard"
            elif kv == ("amenity", "bicycle_parking"):
                cap = _num(tags.get("capacity")) or 6
                name = "SM_CC_NL_Nietje_x1" if cap <= 2 else "SM_CC_NL_Nietje_x3" if cap <= 8 else \
                    "SM_CC_NL_Nietje_x6"
        elif self.region == "UK":
            if kv == ("amenity", "waste_basket"):
                name = "SM_CC_UK_BinCast"
        if not self._have(name):
            return None
        self._count(name)
        return name


# --- ground: Dutch pavers -----------------------------------------------------------------------------------------

def ground_mesh(kind, size, cat, region):
    """Our paving square for a ground square of `size` m (40, 20 or 10: scale 1, so the pavers keep their size) of
    kind "open" (BGT open verharding: bricks, pavers, tiles) in the Netherlands, or None (CARLA's: on 1.0 its
    sidewalk cube stretched over the whole square, which reads as smooth concrete)."""
    if region != "NL" or kind != "open":
        return None
    name = f"SM_CC_NL_Paving_{int(round(size))}"
    return name if name in cat else None


# --- signs: one design, many countries -----------------------------------------------------------------------------

# Countries whose give-way sign is not the plain red-bordered inverted triangle (text in it, or none at all) and
# whose speed limits are not the red roundel with the number (rectangular SPEED LIMIT plates)
from .localsigns import GIVE_WAY_OTHER, SPEED_RECT  # noqa: E402 - one table for scenery and the stock signs


def osm_face(kind, value, iso3, cat):
    """A Dutch RVV face (data/nl_sign_faces.json, CARLA 1.0) that is also this country's design: the Vienna
    Convention's B6 give-way triangle (UA 2.1, DE 205, FR AB3, ...) and the A1 speed roundel (UA 3.29, DE 274,
    UK and Japan's red ring too), or None. CARLA's own plates are US designs (placement.sign_fits)."""
    if not iso3:
        return None
    from . import ndwsigns
    faces = ndwsigns.faces()
    key = None
    if kind == "give_way" and iso3 not in GIVE_WAY_OTHER:
        key = "B6"
    elif kind == "speed" and value and iso3 not in SPEED_RECT:
        key = f"A1-{int(value)}"
    f = faces.get(key) if key else None
    return f["mesh"] if f and f["mesh"] in cat else None


# --- markings, road surface, wear, roofs ------------------------------------------------------------------------

def _lane_end(wp, step=1.0, max_m=60.0):
    """The last waypoint of wp's lane before the junction it leads into (None if none within max_m)."""
    last, d = wp, 0.0
    while d < max_m:
        nxt = last.next(step)
        if not nxt:
            return None
        if nxt[0].is_junction:
            return last
        last, d = nxt[0], d + step
    return None


GIVE_WAY_DEDUP_M = 8.0     # an OSM give-way node this close to a register B6 is the same give-way (ndwsigns.DEDUP_M)
GIVE_WAY_REACH_M = 25.0    # a give-way point farther than this from its lane governs a road the map leaves out
CYCLE_REACH_M = 6.0        # a register B6 with no driving lane of its direction, but a cycle path this close: the
                           # cycle path gives way (the small B6 at a fietspad's end), teeth across the cycle path


def give_way_points(els, ndw, to_xy):
    """[(x, y, traffic yaw or None, source)] of the map's give-way points: the national register's B6 signs (NDW,
    with the bearing of the traffic that reads them: compass -> CARLA yaw) and OSM's highway=give_way nodes and
    nodes with a B6 traffic_sign, an OSM point within GIVE_WAY_DEDUP_M of a register B6 left out (the same one).
    Register signs carry their code in "c" (ndwsigns.fetch); "rvv_code"/"code" are read too."""
    from .ndwsigns import parse
    out = []
    for s_ in ndw or []:
        if parse(s_.get("c") or s_.get("rvv_code") or s_.get("code")) != ("B", 6, ""):
            continue
        x, y = to_xy(s_["lat"], s_["lon"])
        b = s_.get("b")
        out.append((x, y, (float(b) - 90.0) % 360.0 if b is not None else None, "ndw"))
    reg = [(x, y) for x, y, _, _ in out]
    for e in els or []:
        t = e.get("tags", {})
        if e.get("type") != "node" or not (t.get("highway") == "give_way"
                                           or re.search(r"(^|[:;])B6\b", t.get("traffic_sign", ""))):
            continue
        x, y = to_xy(e["lat"], e["lon"])
        if any(math.hypot(x - rx, y - ry) < GIVE_WAY_DEDUP_M for rx, ry in reg):
            continue
        out.append((x, y, None, "osm"))
    return out


def _yaw_diff(a, b):
    return abs((a - b + 180.0) % 360.0 - 180.0)


def _give_way_lane(cmap, carla, x, y, yaw, lane_type, lefthand=False, reach=GIVE_WAY_REACH_M):
    """The lane (waypoint) a give-way point at (x, y) governs: with the traffic's yaw (a register sign's bearing),
    the nearest lane of lane_type on the traffic's side whose direction is within 60 degrees of it (probes from the
    sign towards its lane, as ndwsigns.Roads.governed finds a sign's lane), else None; without a yaw the nearest
    lane of lane_type. Lanes through a junction count as the lane leading in. None: none within reach."""
    from .placement import approach
    if yaw is None:
        wp = nearest_waypoint(cmap, x, y, lane_type, carla=carla)
        if wp is None or math.hypot(wp.transform.location.x - x, wp.transform.location.y - y) > reach:
            return None
        return approach(wp)
    r = math.radians(yaw + (90.0 if lefthand else -90.0))      # from the sign towards its traffic's lane
    for d in (2.5, 5.0, 0.0, 8.0, 12.0):
        wp = nearest_waypoint(cmap, x + d * math.cos(r), y + d * math.sin(r), lane_type, carla=carla)
        if wp is None:
            continue
        wp = approach(wp)
        loc = wp.transform.location
        if math.hypot(loc.x - x, loc.y - y) > reach:
            continue
        if _yaw_diff(wp.transform.rotation.yaw, yaw) <= 60.0:
            return wp
    return None


def shark_teeth(pl, cat, cmap, carla, points, lefthand=False, log=print):
    """Give-way triangles (haaientanden, RVV 1990 art. 80 / BABW) across every lane of the approach at each give-way
    point: at the lane's end before the junction, the tips towards the driver. points: give_way_points' tuples
    (x, y, traffic yaw or None, source), or plain (x, y). A register B6 is matched to the lane of its traffic's
    direction (a sign on a corner then marks its own street, not the crossing one); where a cycle path of its
    direction lies within CYCLE_REACH_M and nearer than that car lane, the cycle path's end gets them (CARLA lane
    type Biking: the small B6 where a fietspad meets a road). Each lane
    gets one row whatever the number of points on it. Provenance: register (NDW B6) or inferred (OSM node).
    Returns how many rows; pl.counts gets marking_shark_teeth_cycle and _unmatched."""
    from . import placement
    names = {n: f"SM_CC_NL_SharkTeeth_{n}" for n in (3, 4, 5)}
    names = {n: m for n, m in names.items() if m in cat}
    if not names:
        return 0
    done, rows, cycle, unmatched = set(), 0, 0, 0
    biking = getattr(carla.LaneType, "Biking", None)
    for pt in points:
        pt = tuple(pt)
        x, y = pt[0], pt[1]
        yaw = pt[2] if len(pt) > 2 else None
        src = pt[3] if len(pt) > 3 else "osm"
        cands = []
        for lt, reach in ((carla.LaneType.Driving, GIVE_WAY_REACH_M), (biking, CYCLE_REACH_M)):
            if lt is None or (lt is biking and yaw is None):
                continue        # an OSM node without a direction: the carriageway (as before)
            wp = _give_way_lane(cmap, carla, x, y, yaw, lt, lefthand, reach)
            if wp is not None:
                loc = wp.transform.location
                cands.append((math.hypot(loc.x - x, loc.y - y), lt, wp))
        lanes = []
        for _, lt, wp in sorted(cands, key=lambda c: c[0]):     # the nearer of the car lane and the cycle path
            end = _lane_end(placement.approach(wp))
            if end is None:
                continue
            lane = end
            while lane is not None and lane.lane_type == lt and lane.lane_id * end.lane_id > 0:
                lanes.append(lane)      # this direction's lanes, from the kerb lane inwards
                lane = left_lane(lane) if not lefthand else right_lane(lane)
            break
        if not lanes:
            unmatched += 1
            continue
        prov = ("register", "ndw_b6") if src == "ndw" else ("inferred", "osm_give_way")
        for ln in lanes:
            key = (ln.road_id, ln.section_id, ln.lane_id)
            if key in done:
                continue
            done.add(key)
            n = min(names, key=lambda k: abs((k * 0.75 - 0.25) - (ln.lane_width - 0.3)))
            tf = ln.transform
            fw = tf.get_forward_vector()
            cx, cy = tf.location.x - fw.x * 0.4, tf.location.y - fw.y * 0.4
            pl.add("marking", names[n], cx, cy, tf.rotation.yaw + 180.0, 1.0, z=tf.location.z, prov=prov)
            rows += 1
            cycle += ln.lane_type != carla.LaneType.Driving
    pl.counts["marking_shark_teeth_cycle"] = cycle
    pl.counts["marking_shark_teeth_unmatched"] = unmatched
    return rows


def xodr_lanes(xodr, types=("biking",)):
    """[(road id, lane id, s start, s end)] of the lanes of these OpenDRIVE types (generate_waypoints covers driving
    lanes only, and a separate cycle path is a road without one)."""
    import xml.etree.ElementTree as ET
    out = []
    root = ET.parse(str(xodr)).getroot()
    for road in root.iter("road"):
        rid, length = int(road.get("id")), float(road.get("length"))
        secs = road.findall("./lanes/laneSection")
        for k, sec in enumerate(secs):
            s0 = float(sec.get("s"))
            s1 = float(secs[k + 1].get("s")) if k + 1 < len(secs) else length
            for lane in sec.iter("lane"):
                if lane.get("type") in types and int(lane.get("id")) != 0:
                    out.append((rid, int(lane.get("id")), s0, s1))
    return out


def along(cmap, lanes, step):
    """Waypoints every `step` metres along xodr_lanes' lanes (step may be a function of the lane width)."""
    for rid, lid, s0, s1 in lanes:
        s = s0 + 0.05
        while s < s1 - 0.05:
            try:
                wp = cmap.get_waypoint_xodr(rid, lid, s)
            except RuntimeError:
                wp = None
            if wp is None:
                break
            yield wp
            s += step(wp) if callable(step) else step


BEND_DEG = 8.0     # a red strip on a cycle lane may follow a bend this much over its length; more: narrower strips


RED_MESH = "SM_CC_NL_RedAsphalt"     # a flat strip, 1 x 6 m at scale 1
RED_LIFT_M = 0.005     # a red strip lies this far over the highest road under it: CARLA's own lane lines are 1.5 cm over
                       # the road (AOpenDriveGenerator.DecalZOffset) and must stay on top
RED_SAG_M = 0.008      # a road that bends more than this from the strip's plane (a ramp's foot or top): shorter strips
RED_LAP_M = 0.15        # strips side by side lie this much over each other: no grey slit between them where a path bends
RED_ON = 0.88           # a strip lies at least this share on its path, else smaller ones take its place
RIM_M = 0.6             # the road's cycle lane is red this far past the registered path's edge
RED_MIN_W = 0.5        # but none narrower than this
LANE_RIM_M = 2.5        # on a generated map the road's own cycle lane this near a registered path is that path (OSM's line
                        # of a path lies a metre or two off the register's): red_cycle_lanes leaves it to the path
RED_OFF = 0.03          # there a strip lies at most this share beside the generated roads (over grass) ...
RED_OFF_LAST = 0.04     # ... and one of the narrowest this: a grey notch in the road shows less than red on the grass
RED_MIN_ROAD_W = 0.3    # there the smallest strip: with 0.5 m a bend kept a fifth of its asphalt grey
RED_POKE_M = 0.12       # and no corner of it reaches further over the grass: 3 % of a 3 m x 18 m strip on a bend is a
                        # 1.6 m2 spike, and a row of them made the path's edge a saw blade (2026-12-26)
LANE_TURN_DEG = 20.0    # a long bit of a path that lies more than this askew on a cycle lane crosses it: it keeps its own way
RED_END_M2 = 40.0       # red that runs into a carriageway and stops there, up to this much, ends at its edge instead


def _plane(us, zs):
    """(height at u = 0, slope, sag) of the straight line that lies on the heights zs at us and under none of them;
    sag: how far the lowest of them is under it."""
    n = len(us)
    mu, mz = sum(us) / n, sum(zs) / n
    var = sum((u - mu) ** 2 for u in us)
    b = sum((u - mu) * (z - mz) for u, z in zip(us, zs)) / var if var > 0 else 0.0
    res = [z - mz - b * (u - mu) for u, z in zip(us, zs)]
    return mz - b * mu + max(res), b, max(res) - min(res)


def lay_red(pl, height, x, y, z, yaw, w, prov):
    """One red strip (w wide, 6 w long, along yaw) on the road, with the road's slope: height(x, y, z) -> the road's
    height near z there, or None. The strips lay level at their middle's height until 2026-12-24, so on any slope
    the road came up through one half of each: a grey rectangle across the red every 12 m on Eindhoven's Vestdijk.
    Where the road is no plane (RED_SAG_M), four strips of half the size take its place. Returns the strips laid."""
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    us, zs = [], []
    for k in range(-6, 7):
        u = k / 6.0 * 3.0 * w
        h = z if k == 0 else height(x + c * u, y + s * u, z)
        if h is not None and abs(h - z) < 0.12 * abs(u) + 0.15:        # else another level (a bridge's road)
            us.append(u)
            zs.append(h)
    z0, slope, sag = _plane(us, zs)
    if sag > RED_SAG_M and w / 2 >= RED_MIN_W:
        n = 0
        for a in (-1.5 * w, 1.5 * w):
            for b in (-0.25 * w + 0.01, 0.25 * w - 0.01):      # (2 cm over each other: positions are in whole cm)
                px, py = x + c * a - s * b, y + s * a + c * b
                h = height(px, py, z + slope * a)
                n += lay_red(pl, height, px, py, z0 + slope * a if h is None else h, yaw, w / 2 + 0.02, prov)
        return n
    pitch = math.degrees(math.atan(slope))
    pl.add("surface", RED_MESH, x, y, yaw, w, z=z0 + RED_LIFT_M, tilt=(pitch, 0.0) if abs(pitch) >= 0.01 else None,
           prov=prov)
    return 1


ON_RED = {"marking", "wear", "leaves", "puddle"}      # flat things that lie on a red strip, not under it
OVER_RED_M = 0.006


def over_red(items, meshes, cat, reach=0.6):
    """(items, how many moved): the flat things (ON_RED) that a red cycle strip covers, moved up to OVER_RED_M over
    it (a marking and a strip each lie on the road by their own reckoning, and a third of eindhoven_centre's block
    markings on cycle paths were under the red). Up to `reach`: a junction's roads cross at
    heights up to half a metre apart; deeper is another level."""
    names = [m.rsplit(".", 1)[-1] for m in meshes]
    red = {i for i, m in enumerate(names) if m == RED_MESH}
    if not red or RED_MESH not in cat:
        return items, 0
    m = cat.by_name[RED_MESH][1]
    low = m["off"][2] - m["ext"][2]
    grid = {}
    for it in items:
        if it is None or it[0] not in red:
            continue
        c, s = math.cos(math.radians(it[4])), math.sin(math.radians(it[4]))
        strip = (it[1], it[2], it[3] + low * it[5], c, s, it[5],
                 math.tan(math.radians(it[7][0])) if len(it) > 7 and it[7] else 0.0)
        for cell in {(int((it[1] + a / 4 * 3 * it[5] * c) // 4), int((it[2] + a / 4 * 3 * it[5] * s) // 4))
                     for a in range(-4, 5)}:
            grid.setdefault(cell, []).append(strip)
    out, n = list(items), 0
    for k, it in enumerate(items):
        if it is None or it[6] not in ON_RED or names[it[0]] not in cat:
            continue
        i, j = int(it[1] // 4), int(it[2] // 4)
        top = None
        for x, y, z, c, s, w, slope in {q for a in (-1, 0, 1) for b in (-1, 0, 1) for q in grid.get((i + a, j + b), ())}:
            u, v = (it[1] - x) * c + (it[2] - y) * s, (it[2] - y) * c - (it[1] - x) * s
            if abs(u) <= 3.0 * w + 0.2 and abs(v) <= w / 2 + 0.2:
                h = z + u * slope
                top = h if top is None or h > top else top
        if top is None:
            continue
        b = cat.by_name[names[it[0]]][1]
        up = top + OVER_RED_M - (it[3] + it[5] * (b["off"][2] - b["ext"][2]))
        if 0.0 < up < reach:
            out[k] = it[:3] + [round(it[3] + up, 3)] + it[4:]
            n += 1
    return out, n


def _road_height(cmap, carla):
    """height(x, y, z) for lay_red from the map's lanes."""
    def height(x, y, z):
        wp = cmap.get_waypoint(carla.Location(x=x, y=y, z=z), project_to_road=False, lane_type=carla.LaneType.Any)
        return wp.transform.location.z if wp is not None else None
    return height


def red_cycle_lanes(pl, cat, cmap, xodr, skip=(), carla=None, on_roads=False):
    """Red asphalt strips along the map's cycle lanes (OpenDRIVE lane type biking), as Dutch fietspaden are: one
    strip of the lane's width and six widths long every 5.7 widths (a little overlap on curves). Where six widths
    do not fit, on a bend (the lane turns more than BEND_DEG over the strip) or at the lane's end, the strips are
    narrower and lie side by side across the lane (round 3: on a junction's curved cycle connection one 3 m x 18 m
    strip lay as a wedge across the verge). Each lies on the road's slope (lay_red). on_roads (a generated map): a strip
    that sticks out over the grass, at a bend or a lane's end, gives way to smaller ones on the road."""
    if RED_MESH not in cat:
        return 0
    n = 0
    height = _road_height(cmap, carla) if carla is not None else lambda x, y, z: None
    tree = None
    if skip:
        from shapely.geometry import Point
        from shapely.strtree import STRtree
        skip = [p.buffer(2.5) for p in skip]      # OSM's line of the same path lies a metre or two off the BGT's
        tree = STRtree(skip)

    on_road = _on_road(_beside_the_register(_road_outlines(xodr), _biking_outlines(xodr), _car_outlines(xodr), skip)) \
        if on_roads else None

    def wp_at(rid, lid, s):
        try:
            return cmap.get_waypoint_xodr(rid, lid, s)
        except RuntimeError:
            return None
    for rid, lid, s0, s1 in xodr_lanes(xodr, ("biking",)):
        s = s0 + 0.05
        while s < s1 - 0.05:
            wp = wp_at(rid, lid, s)
            if wp is None:
                break
            lw = max(0.8, wp.lane_width)
            w = lw
            while w > 0.6:              # the strip runs from s, 6 w along the lane: does it stay on it?
                ahead = wp_at(rid, lid, min(s + 6.0 * w, s1 - 0.05))
                turn = abs((ahead.transform.rotation.yaw - wp.transform.rotation.yaw + 180.0) % 360.0 - 180.0) \
                    if ahead is not None else 0.0
                if s + 6.0 * w <= s1 + 0.5 * w and turn <= BEND_DEG:
                    break
                w = max(0.6, w * 0.7)
            mid = wp_at(rid, lid, min(s + 3.0 * w, s1 - 0.05)) or wp
            tf = mid.transform
            rows = max(1, math.ceil(lw / w - 0.15))
            if rows > 1:        # side by side they are as wide as the lane, not wider
                w = (lw + (rows - 1) * RED_LAP_M) / rows
            yaw = math.radians(tf.rotation.yaw)
            rx, ry = -math.sin(yaw), math.cos(yaw)          # across the lane (CARLA: y to the right)
            for j in range(rows):
                off = w / 2 + j * (w - RED_LAP_M) - lw / 2 if rows > 1 else 0.0
                x, y = tf.location.x + rx * off, tf.location.y + ry * off
                if tree is not None:
                    p = Point(x, y)
                    if any(skip[i].contains(p) for i in tree.query(p)):
                        continue        # a BGT cycle path already covered
                for px, py, pw in on_road(x, y, tf.rotation.yaw, w if rows > 1 else lw) if on_road else \
                        [(x, y, w if rows > 1 else lw)]:
                    h = tf.location.z if (px, py) == (x, y) else height(px, py, tf.location.z)
                    n += lay_red(pl, height, px, py, tf.location.z if h is None else h, tf.rotation.yaw, pw,
                                 ("inferred", "cycle_lane"))
            s += 5.7 * w
    return n


def _beside_the_register(roads, lanes, cars, near):
    """The road outlines without the places where a cycle lane crosses a carriageway beside a registered cycle path
    (near: those paths, widened): there the register says whether the crossing is red. The lane's own strips, which
    keep off the path, would redden the middle of it, or one of two lanes."""
    from shapely.ops import unary_union
    from shapely.strtree import STRtree
    if not near or not cars or not lanes:
        return roads
    tree = STRtree(near)
    over = unary_union(lanes).intersection(unary_union(cars)).buffer(-0.02).buffer(0.02)
    gaps = [g for g in getattr(over, "geoms", [over]) if g.geom_type == "Polygon" and not g.is_empty
            and any(near[int(k)].intersects(g) for k in tree.query(g))]
    if not gaps:
        return roads
    tree, out = STRtree(gaps), []
    for road in roads:
        cut = [gaps[int(k)] for k in tree.query(road)]
        left = road.difference(unary_union(cut)) if cut else road
        out += [g for g in getattr(left, "geoms", [left]) if g.geom_type == "Polygon" and not g.is_empty]
    return out


def _on_road(roads):
    """fit(x, y, yaw, w) -> [(x, y, w)]: a red strip (w wide, 6 w long), or where more than RED_OFF of it lies beside the
    generated roads [outlines], or a corner over RED_POKE_M beside them, four of half the size, down to RED_MIN_ROAD_W; of
    the narrowest those at most RED_OFF_LAST off."""
    from shapely import affinity
    from shapely.geometry import box
    from shapely.ops import unary_union
    from shapely.strtree import STRtree
    tree = STRtree(roads) if roads else None

    def fit(x, y, yaw, w):
        strip = affinity.rotate(box(x - 3.0 * w, y - w / 2, x + 3.0 * w, y + w / 2), yaw, origin=(x, y))
        near = [roads[int(k)] for k in tree.query(strip)] if tree is not None else []
        road = unary_union(near)
        off = strip.difference(road.buffer(0.05)).area / strip.area if near else 1.0
        flush = off < 1.0 and strip.difference(road.buffer(RED_POKE_M)).area < 1e-3
        if flush and off <= RED_OFF:
            return [(x, y, w)]
        if off >= 1.0 or w / 2 < RED_MIN_ROAD_W:
            return [(x, y, w)] if flush and off <= RED_OFF_LAST else []
        c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        return [q for a in (-1.5 * w, 1.5 * w) for b in (-0.25 * w + 0.01, 0.25 * w - 0.01)
                for q in fit(x + c * a - s * b, y + s * a + c * b, yaw, w / 2 + 0.02)]
    return fit


def _dead_ends(red, cars, most=RED_END_M2):
    """The parts [polygon] of the red area `red` that lie on the carriageway `cars` (its driving lanes) and
    stop there: they meet its edge at one place only. A path that crosses it meets the edge on both sides and stays.
    The register's path ends at the kerb where the street really is, a metre or two into the generated one (the side
    road at eindhoven_centre's Kennedylaan junction: two red tongues of different length on the asphalt)."""
    on = red.intersection(cars).buffer(-0.02).buffer(0.02)
    edge = cars.boundary
    out = []
    for k in getattr(on, "geoms", [on]):
        if k.geom_type != "Polygon" or k.is_empty or k.area > most:
            continue
        meets = edge.intersection(k.buffer(0.1)).buffer(0.25)       # (joins what a small notch in the edge parts)
        if len([g for g in getattr(meets, "geoms", [meets]) if not g.is_empty]) == 1:
            out.append(k)
    return out


def _rect_pieces(geom, main_dir, min_len=3.0, fill=0.8, depth=0):
    """geom cut across its main direction into pieces that are each nearly a rectangle (at least `fill` of their
    minimum rotated rectangle) or shorter than min_len: a curved or forked cycle path in short straight bits."""
    from shapely.geometry import box
    from shapely import affinity
    if geom.is_empty or geom.area < 0.5:
        return []
    rect = geom.minimum_rotated_rectangle
    if depth >= 10 or geom.area >= fill * rect.area:
        return [geom]
    ang = main_dir(geom)
    c = geom.centroid
    flat_ = affinity.rotate(geom, -ang, origin=c)
    minx, miny, maxx, maxy = flat_.bounds
    if maxx - minx < min_len:
        return [geom]
    xm = (minx + maxx) / 2
    out = []
    for lo, hi in ((minx - 1, xm), (xm, maxx + 1)):
        cut = flat_.intersection(box(lo, miny - 1, hi, maxy + 1))
        for part in getattr(cut, "geoms", [cut]):
            if part.geom_type == "Polygon" and part.area >= 0.5:
                out += _rect_pieces(affinity.rotate(part, ang, origin=c), main_dir, min_len, fill, depth + 1)
    return out


def red_cycle_paths(pl, cat, cmap, carla, geo, bgt_data, seg_m=12.0, max_w=3.0, min_inside=0.75, xodr=None,
                    on_roads=False):
    """Red asphalt over the BGT's cycle paths (wegdeel fietspad, gesloten verharding: Dutch cycle paths are red
    asphalt) as overlay strips, for levels and servers without red in their road surface (a baked twin's own
    cycle paths come from carla-digitaltwins tools/cycle_paths.py, a generated map's from road_surfaces.py: then
    the scenery leaves these out). Each polygon is cut into pieces about seg_m long along its main direction; each
    piece is covered by strips turned to the piece's own direction (until 2026-11-29 to the whole polygon's: an L-
    or S-shaped path got slabs at wrong angles across the road), at most max_w wide (the 1 x 6 m strip scaled to the
    width, one per 5.7 widths), and a strip that would lie less than RED_ON on the path gives way
    to smaller ones. A
    piece that is no rectangle (a bend, the crossing piece over a verge) is cut further into straight bits
    (_rect_pieces); a bit shorter than six path widths gets narrower strips side by side, so the red follows the
    BGT's shape (round 3: one 3 m x 18 m strip lay as a wedge across the verge at the Nachtegaallaan zebra). At the
    surface's height and slope (lay_red; the lane there, else the ground). xodr: the map's OpenDRIVE, whose cycle
    lanes along a path are red to their own edge (RIM_M past the path's), not grey beside it. on_roads (a map generated
    from that OpenDRIVE): only where the map has a road surface. The register's path goes its own way at corners and
    islands, over the generated map's grass: 18 % of eindhoven_centre's red lay there as loose rectangles with a dark
    gap under their edges, over 2 m2 at 231 of its 479 junctions (2026-12-26). The part of a path that is on no lane
    gets no red, and the map's own cycle lane beside it (LANE_RIM_M) gets it instead. Red that would stop in the middle
    of a carriageway stops at its edge (_dead_ends). Returns (strips, the cycle path
    polygons)."""
    from shapely.geometry import Polygon, box
    from shapely import affinity
    from shapely.ops import unary_union
    from shapely.strtree import STRtree
    if RED_MESH not in cat or not bgt_data:
        return 0, []
    n, polys = 0, []
    any_lane = carla.LaneType.Any

    near = _road_height(cmap, carla)

    def height(x, y):
        wp = cmap.get_waypoint(carla.Location(x=x, y=y), project_to_road=False, lane_type=any_lane)
        return wp.transform.location.z if wp is not None else pl.ground(x, y)

    def height_at(x, y, z):
        h = near(x, y, z)
        return h if h is not None else pl.ground(x, y)

    lanes = _biking_outlines(xodr) if xodr else []
    lane_tree = STRtree(lanes) if lanes else None
    roads = _road_outlines(xodr) if xodr and on_roads else []
    cars = _car_outlines(xodr) if roads else []
    road_tree = STRtree(roads) if roads else None
    done = []           # the cycle lanes' parts that a path before took

    def on_surface(poly):
        """([the path's parts that lie on the generated roads, with their cycle lanes beside it], those roads)."""
        rim = poly.buffer(LANE_RIM_M, join_style=2)
        near_ = [roads[int(k)] for k in road_tree.query(rim.buffer(20.0))]
        if not near_:
            return [], None
        surface = unary_union(near_).buffer(0.05).buffer(-0.05)       # no hairlines between lanes that touch
        beside = [lanes[int(k)].intersection(rim) for k in lane_tree.query(rim)] if lane_tree is not None else []
        beside = unary_union([g for g in beside if g.area > 0.0])
        for g in done:
            if g.intersects(beside):
                beside = beside.difference(g)
        done.append(beside)
        got = unary_union([poly.intersection(surface), beside]).buffer(0.02).buffer(-0.02).simplify(0.01).buffer(0)
        return [g for g in getattr(got, "geoms", [got]) if g.geom_type == "Polygon" and g.area >= 1.0], surface

    def with_lanes(poly):
        """The path with the part of the road's cycle lanes that runs along its edge."""
        if lane_tree is None:
            return poly
        rim = poly.buffer(RIM_M, join_style=2)
        got = [lanes[int(k)].intersection(rim) for k in lane_tree.query(rim)]
        got = unary_union([poly] + [g for g in got if g.area > 0.0]).buffer(0)
        return max(getattr(got, "geoms", [got]), key=lambda g: g.area)

    def main_dir(geom):
        rect = list(geom.minimum_rotated_rectangle.exterior.coords)
        e = max(((rect[i], rect[i + 1]) for i in range(4)), key=lambda p: math.dist(*p))
        return math.degrees(math.atan2(e[1][1] - e[0][1], e[1][0] - e[0][0]))

    def lane_dir(geom):
        """The direction of a bit of a path: along the generated map's own cycle lane under its middle. Its shape says
        it only where it is long: a stub cut off at a carriageway's edge got strips askew, and strips 10 deg off the
        lane made its end and its edges ragged (eindhoven_centre's Kennedylaan junction, 2026-12-26)."""
        own = main_dir(geom)
        p = geom.representative_point()
        wp = cmap.get_waypoint(carla.Location(x=p.x, y=p.y), project_to_road=False, lane_type=carla.LaneType.Biking)
        if wp is None:
            return own
        yaw = wp.transform.rotation.yaw
        off = abs((yaw - own + 90.0) % 180.0 - 90.0)
        rect = list(geom.minimum_rotated_rectangle.exterior.coords)
        sides = sorted(math.dist(rect[i], rect[i + 1]) for i in range(2))
        return own if off > LANE_TURN_DEG and sides[1] > 2.0 * sides[0] else yaw
    todo = []           # [(the path's parts, the roads they may lie on)]
    for srf in bgt_data.get("surfaces", []):
        if srf.get("c") != "wegdeel" or srf.get("f") != "fietspad" or srf.get("v") != "gesloten verharding":
            continue
        for ring in srf.get("r", [])[:1]:
            try:
                poly = Polygon([geo.to_carla(lat, lon) for lon, lat in ring]).buffer(0)
            except Exception:  # noqa: BLE001
                continue
            if poly.is_empty or poly.area < 4:
                continue
            polys.append(poly)
            todo.append(on_surface(poly) if road_tree is not None else ([with_lanes(poly)], None))
    if cars:            # all paths together: one may end on the carriageway where the next goes on
        ends = _dead_ends(unary_union([g for parts, _ in todo for g in parts]), unary_union(cars))
        end_tree = STRtree(ends) if ends else None
        for i, (parts, surface) in enumerate(todo if ends else ()):
            cut = [ends[int(k)] for g in parts for k in end_tree.query(g)]
            if cut:
                cut = unary_union(cut).buffer(0.02)
                left = [q for g in parts for q in getattr(g.difference(cut), "geoms", [g.difference(cut)])]
                todo[i] = ([q for q in left if q.geom_type == "Polygon" and q.area >= 1.0], surface.difference(cut))
    for parts, surface in todo:
        for poly in parts:
            ang = main_dir(poly)
            c = poly.centroid
            flat_ = affinity.rotate(poly, -ang, origin=c)        # main direction along x
            minx, miny, maxx, maxy = flat_.bounds
            x0 = minx
            while x0 < maxx - 0.3:
                cut = flat_.intersection(box(x0, miny - 1, min(maxx, x0 + seg_m), maxy + 1))
                x0 += seg_m
                if cut.is_empty or cut.area < 1.0:
                    continue
                bits = []
                for part in getattr(cut, "geoms", [cut]):
                    if part.area >= 1.0:    # back to the map; straight bits of it, each in its own direction
                        bits += _rect_pieces(affinity.rotate(part, ang, origin=c), main_dir)
                for part in bits:
                    pa = main_dir(part) if surface is None else lane_dir(part)
                    pc = part.centroid
                    pf = affinity.rotate(part, -pa, origin=pc)
                    whole = affinity.rotate(poly, -pa, origin=pc)    # a strip may run on into the next bit
                    ground = None if surface is None else affinity.rotate(
                        surface.intersection(part.buffer(12.0)), -pa, origin=pc)
                    reach = None if ground is None else ground.buffer(RED_POKE_M)
                    least = RED_MIN_W if ground is None else RED_MIN_ROAD_W
                    px0, py0, px1, py1 = pf.bounds
                    length = max(0.5, px1 - px0)
                    width = part.area / length

                    def across(x):
                        """(y0, y1) of the bit at x, or None."""
                        mid = pf.intersection(box(x - 0.05, py0 - 1, x + 0.05, py1 + 1))
                        return None if mid.is_empty else (mid.bounds[1], mid.bounds[3])

                    def share(x, y, w):
                        strip = box(x - 3.0 * w, y - 0.5 * w, x + 3.0 * w, y + 0.5 * w)
                        on = strip.intersection(whole).area / strip.area
                        if ground is None or on <= 0:
                            return on
                        off = 1.0 - strip.intersection(ground).area / strip.area     # over the grass beside the road
                        flush = off <= (RED_OFF if w / 2 >= least else RED_OFF_LAST) and \
                            strip.difference(reach).area < 1e-3
                        return on if flush else min(on, 0.01)

                    def put(x, y, w):
                        """[(x, y, w)]: this strip, or where it would stick out over the road or the pavement four of
                        half the size, down to `least`; one that small slides back along the path from its end."""
                        on = share(x, y, w)
                        if on >= RED_ON:
                            return [(x, y, w)]
                        if on <= 0:
                            return []
                        if w / 2 < least:
                            back = [(x + k * w, y, w) for j in range(1, 8) for k in (-0.75 * j, 0.75 * j)]
                            return [(x, y, w)] if on >= min_inside else \
                                [q for q in back if share(*q) >= RED_ON][:1]
                        return [q for a in (-1.5 * w, 1.5 * w) for b in (-0.25 * w + 0.01, 0.25 * w - 0.01)
                                for q in put(x + a, y + b, w / 2 + 0.02)]

                    def lay(w):
                        """[(x, y, w)] of strips about w wide after each other, side by side where the bit is wider.
                        Each as wide as the path is there: the path's mean width left grey slits between them and
                        along its edge (Vestdijk 2026-12-24)."""
                        spots, k = [], max(1, math.ceil(length / (6.0 * w) - 0.05))
                        for i in range(k):
                            cx_ = px0 + (i + 0.5) * length / k
                            at = across(cx_)
                            if at is None:
                                continue
                            half = 0.4 * length / k
                            ends = [q for q in (across(cx_ - half), across(cx_ + half)) if q] + [at]
                            my0 = max(at[0] - RED_LAP_M, min(q[0] for q in ends))
                            my1 = min(at[1] + RED_LAP_M, max(q[1] for q in ends))
                            rows = max(1, math.ceil((my1 - my0) / w - 0.15))
                            sw = max(0.5, (my1 - my0 + (rows - 1) * RED_LAP_M) / rows)
                            m = max(1, math.ceil(length / k / (6.0 * sw) - 0.05))      # narrower here: shorter, more
                            for q in range(m):
                                sx = cx_ + ((q + 0.5) / m - 0.5) * length / k
                                for j in range(rows):
                                    cy_ = my0 + sw / 2 + j * (sw - RED_LAP_M) if rows > 1 else (my0 + my1) / 2
                                    spots += put(sx, cy_, sw)
                        return spots
                    w = max(0.8, min(max_w, width))
                    for cx_, cy_, w in lay(w):
                        p = affinity.rotate(Point_(cx_, cy_), pa, origin=pc)
                        n += lay_red(pl, height_at, p.x, p.y, height(p.x, p.y), pa, w, ("register", "bgt_fietspad"))
    return n, polys


ROAD_LANES = {"driving", "biking", "restricted", "shoulder", "parking", "bus", "taxi", "entry", "exit", "onRamp",
              "offRamp", "bidirectional", "stop", "border"}


def _biking_outlines(xodr):
    """The outlines [shapely polygon] (CARLA x, y) of an OpenDRIVE text's cycle lanes."""
    from shapely.geometry import Polygon
    from . import odroutline
    got = [Polygon([(x, -y) for x, y in o]).buffer(0) for r in odroutline.parse(str(xodr))[0]
           for o in odroutline.lane_outlines(r, {"biking"})]
    return [g for g in got if not g.is_empty]


def _road_outlines(xodr, types=ROAD_LANES):
    """The outlines [shapely polygon] (CARLA x, y) of every lane a generated map has a surface for (or of `types`)."""
    from shapely.geometry import Polygon
    from . import odroutline
    got = [Polygon([(x, -y) for x, y in o]).buffer(0) for r in odroutline.parse(str(xodr))[0]
           for o in odroutline.lane_outlines(r, types)]
    return [g for g in got if not g.is_empty]


def _car_outlines(xodr):
    """The outlines of the carriageways' lanes: neither cycle lanes nor restricted ones (shared paths, bus lanes)."""
    return _road_outlines(xodr, ROAD_LANES - {"biking", "restricted"})


def Point_(x, y):
    from shapely.geometry import Point
    return Point(x, y)


def _rng(*parts):
    return zlib.crc32("|".join(str(p) for p in parts).encode()) / 2 ** 32


WEAR = {    # mesh -> (per lane metre at "normal" wear, kind); the smoothness factor multiplies the potholes
    "SM_CC_Any_Crack_A": (1 / 45.0, "crack"),
    "SM_CC_Any_Patch_A": (1 / 90.0, "patch"),
    "SM_CC_Any_Pothole_A": (1 / 600.0, "pothole"),
}
SMOOTHNESS = {"excellent": 0.2, "good": 0.6, "intermediate": 1.5, "bad": 4.0, "very_bad": 8.0, "horrible": 12.0,
              "very_horrible": 16.0, "impassable": 20.0}


ASPHALT_ONLY = ("SM_CC_Any_Crack_A", "SM_CC_Any_Patch_A", "SM_CC_Any_Pothole_A", "SM_CC_Any_Oil_A",
                "SM_CC_Any_Grime_A", "SM_CC_Any_Puddle_A")     # the dark overlays that belong on asphalt or concrete


def stone_paved(mdir, to_carla):
    """(x, y) -> True on a carriageway of bricks, paving stones or setts, where asphalt's cracks, patches, oil, gutter
    grime and puddles (ASPHALT_ONLY) do not belong: OSM's surface tags (the street-life extract,
    streetlife.osm_streetlife) and the Dutch BGT's roads and parking bays of open paving (real/bgt.json, the source
    of the twins' own brick). to_carla: (lat, lon) -> CARLA x, y. None without either."""
    from .streetlife import CLINKER_OSM, NOT_CARRIAGEWAY, SETT_OSM, bgt_open_paving
    from shapely.geometry import LineString, Point
    from shapely.strtree import STRtree
    real = Path(mdir) / "real"
    f, b = real / "osm_streetlife.json", real / "bgt.json"
    shapes = bgt_open_paving(json.loads(b.read_text()), to_carla) if b.exists() else []
    for e in (json.loads(f.read_text()).get("elements", []) if f.exists() else ()):
        tg = e.get("tags") or {}
        if e.get("type") != "way" or tg.get("highway") in NOT_CARRIAGEWAY or len(e.get("geometry") or []) < 2:
            continue
        if tg.get("surface") in CLINKER_OSM | SETT_OSM:
            shapes.append(LineString([to_carla(g["lat"], g["lon"]) for g in e["geometry"]]).buffer(4.0))
    if not shapes:
        return None
    tree = STRtree(shapes)
    return lambda x, y: any(shapes[i].contains(Point(x, y)) for i in tree.query(Point(x, y)))


def road_wear(pl, cat, cmap, carla, level=1.0, rough=None, step=6.0, skip=None):
    """Cracks, repair patches and potholes on the driving lanes, deterministic per spot. rough: {road id: factor}
    from OSM smoothness (bad roads get more of everything, potholes most); skip(x, y): no wear there (stone-paved
    roads). Returns {kind: count}."""
    have = {m: v for m, v in WEAR.items() if m in cat}
    out = {}
    if not have or level <= 0:
        return out
    for wp in cmap.generate_waypoints(step):
        if wp.lane_type != carla.LaneType.Driving or wp.is_junction:
            continue
        f = (rough or {}).get(wp.road_id, 1.0)
        for mesh, (rate, kind) in have.items():
            p = rate * step * level * (f if kind != "pothole" else f * f)
            u = _rng(wp.road_id, wp.lane_id, round(wp.s, 1), kind)
            if u >= p:
                continue
            tf = wp.transform
            r = tf.get_right_vector()
            lat = (_rng(wp.road_id, wp.s, kind, "lat") - 0.5) * max(0.0, wp.lane_width - 1.6)
            if kind == "pothole":      # in the wheel tracks
                lat = (0.9 if _rng(wp.s, "side") < 0.5 else -0.9)
            x, y = tf.location.x + r.x * lat, tf.location.y + r.y * lat
            if skip is not None and skip(x, y):
                continue
            yaw = tf.rotation.yaw + (0.0 if kind == "patch" else _rng(wp.s, kind, "yaw") * 360.0)
            pl.add("wear", mesh, x, y, yaw, 0.8 + 0.4 * _rng(wp.s, kind, "s"), z=tf.location.z)
            out[kind] = out.get(kind, 0) + 1
    return out


def oil_spots(pl, cat, cmap, xodr, parking_areas=(), step=5.5, skip=None):
    """Oil stains in parking lanes (one in seven stalls) and on car parks (polygons in CARLA metres); skip(x, y): none
    there (stone_paved: on clinkers the stain read as a ragged patch of asphalt, delft_canal 2026-12-23)."""
    name = "SM_CC_Any_Oil_A"
    if name not in cat:
        return 0
    n = 0
    for wp in along(cmap, xodr_lanes(xodr, ("parking",)), step):
        if _rng(wp.road_id, wp.lane_id, round(wp.s)) > 0.15:
            continue
        tf = wp.transform
        if skip is not None and skip(tf.location.x, tf.location.y):
            continue
        pl.add("wear", name, tf.location.x, tf.location.y, tf.rotation.yaw, 1.0, z=tf.location.z)
        n += 1
    for poly in parking_areas:
        minx, miny, maxx, maxy = poly.bounds
        from shapely.geometry import Point
        gx = minx + 1.5
        while gx < maxx:
            gy = miny + 1.5
            while gy < maxy:
                if _rng(round(gx), round(gy), "oil") < 0.06 and poly.contains(Point(gx, gy)) and \
                        not (skip is not None and skip(gx, gy)):
                    pl.add("wear", name, gx, gy, _rng(gx, gy) * 360.0, 0.8 + 0.4 * _rng(gy, gx))
                    n += 1
                gy += 2.6
            gx += 5.0
    return n


def leaf_litter(pl, cat, trees, roads_near, step=1.0):
    """Leaf litter around deciduous street trees near a road or pavement (trees: [(x, y, crown radius)]); placed
    only for trials in autumn (scenery.json kind "leaves": the run time drops them otherwise)."""
    name = "SM_CC_Any_Leaves_A"
    if name not in cat:
        return 0
    n = 0
    for x, y, r in trees:
        if not roads_near(x, y):
            continue
        k = 1 + int(r > 3.5)
        for i in range(k):
            a = _rng(x, y, i) * 2 * math.pi
            d = r * 0.6 * _rng(y, x, i)
            pl.add("leaves", name, x + math.cos(a) * d, y + math.sin(a) * d, _rng(x, i) * 360.0,
                   0.8 + 0.6 * _rng(i, x, y))
            n += 1
    return n


# Grass blades on generated maps' verges (realism round 78, look77; Pavlo: the lawn is "a flat green carpet"):
# tools/street_props.py's grass mats (2 x 2 m of single blades, Nanite), on the green ground squares within
# GRASS_BAND_M of a carriageway (where a camera on the road sees blades; farther in, the ground texture is enough),
# never on a lane or pavement; loaded within the Scenery's near_radius_m only. The dry-summer mat (straw and olive
# blades among the green) where the map lies in a dry-summer or arid climate (DRY_BOXES, as carla-digitaltwins'
# twin_materials.DRY_CLIMATES for the twins' lawns), else the temperate one. Option map.scenery.grass_blades.
GRASS_BAND_M = 8.0
GRASS_MAT_M = 2.0
DRY_BOXES = ((30.0, -10.0, 45.5, 42.0), (32.0, -124.5, 42.0, -117.0), (-38.0, -73.5, -30.0, -70.0),
             (-35.0, 17.5, -31.0, 21.0), (-36.0, 114.0, -30.0, 119.0), (-36.0, 136.0, -33.0, 140.0),
             (15.0, -17.0, 32.0, 60.0), (30.0, -117.0, 37.5, -103.0), (-32.0, 118.0, -20.0, 145.0))


def dry_summer(lat, lon):
    return any(s <= lat <= n and w <= lon <= e for s, w, n, e in DRY_BOXES)


def grass_mats(pl, cat, squares, road_near, bbox=None, band=GRASS_BAND_M, size=GRASS_MAT_M, ways=None):
    """Grass mats on the green squares [(x, y, T, z, zx, zy, tilt)] within band m of a carriageway (road_near(x, y):
    (N, 3) points across the lanes near there) and off every lane; ways: pathground.LaneSurface of all lanes (bus lanes
    and footways, which on_lane does not ask for). Returns (mats, mesh name)."""
    dry = bbox is not None and dry_summer((bbox[0] + bbox[2]) / 2, (bbox[1] + bbox[3]) / 2)
    name = "SM_CC_Any_GrassMat_" + ("D" if dry else "T")
    if name not in cat:
        return 0, name
    import numpy as np
    n = 0
    for x, y, T, z, zx, zy, tilt in squares:
        k = int(round(T / size))
        for i in range(k):
            for j in range(k):
                cx, cy = x - T / 2 + (i + 0.5) * size, y - T / 2 + (j + 0.5) * size
                pts = road_near(cx, cy)
                if not len(pts):
                    continue
                d = float(np.min(np.hypot(pts[:, 0] - cx, pts[:, 1] - cy)))
                if d > band:
                    continue
                zc = z + zx * (cx - x) + zy * (cy - y)
                h = size * 0.45
                if any(pl.on_lane(cx + a, cy + b, zc) for a, b in ((0, 0), (-h, -h), (-h, h), (h, -h), (h, h))):
                    continue
                if ways is not None and len(ways.near(cx, cy, max(h, 1.05))):    # (its points lie up to 2 m apart)
                    continue
                pl.add("grass", name, cx, cy, _rng(round(cx), round(cy), "grass") * 360.0, 1.0, z=zc + 0.005,
                       tilt=tilt, prov=("generated", "grass_blades"))
                n += 1
    return n, name


ROOF = {"ac": "SM_CC_Any_RoofAC", "ac_large": "SM_CC_Any_RoofACLarge", "bulkhead": "SM_CC_Any_RoofBulkhead",
        "vent": "SM_CC_Any_RoofVent"}
FLAT_ROOFS = {None, "flat", "unknown"}
EVERGREEN = ("Pine", "Cypress", "Palm", "Conifer", "Fir")
HOUSE_CLASSES = {"house", "detached", "semidetached_house", "terrace", "residential_house", "bungalow", "farm"}


def roof_clutter(pl, cat, buildings, min_area=60.0, margin=1.2, ground=None):
    """Rooftop clutter on flat roofs of buildings with measured heights (records of scenery.building_records with a
    national source): AC units (one per 120 m2, large condensers on roofs over 600 m2), a stair bulkhead on roofs
    over 250 m2 of buildings of 3 storeys and more, vents; inside the roof outline less a margin, at the roof's
    height (ground(x, y) at the roof's middle plus the building's height; without it the record's z). The big
    pieces are placed first. Returns {kind: count}."""
    from shapely.geometry import Point
    have = {k: m for k, m in ROOF.items() if m in cat}
    out = {}
    if not have:
        return out
    for b in buildings:
        poly, h = b["poly"], b["h"]
        if b.get("src") in (None, "osm", "overture") or b.get("roof") not in FLAT_ROOFS or h < 5.0:
            continue
        if (b.get("cls") or "") in HOUSE_CLASSES or poly.area < min_area:
            continue
        inner = poly.buffer(-margin)
        if inner.is_empty:
            continue
        c = poly.representative_point()
        z = (ground(c.x, c.y) if ground else b["z"]) + h
        minx, miny, maxx, maxy = inner.bounds
        key = (round(poly.centroid.x), round(poly.centroid.y))
        # the roof's main direction: the longest edge of its minimum rotated rectangle
        rect = list(poly.minimum_rotated_rectangle.exterior.coords)
        e = max(((rect[i], rect[i + 1]) for i in range(4)), key=lambda p: math.dist(*p))
        yaw = math.degrees(math.atan2(e[1][1] - e[0][1], e[1][0] - e[0][0]))
        want = []
        if "bulkhead" in have and poly.area > 250 and h >= 9.0:
            want.append("bulkhead")
        if "ac_large" in have and poly.area > 600:
            want += ["ac_large"] * (1 + int(poly.area > 2000))
        n_ac = max(1 if poly.area > 80 else 0, round(poly.area / 120.0 * (0.5 + _rng(key, "ac"))))
        want += ["ac"] * min(n_ac, 12)
        want += ["vent"] * min(4, int(poly.area / 150.0 * _rng(key, "vent")))
        placed = []
        for i, kind in enumerate(want):
            if kind not in have:
                continue
            L, W, _ = cat.size(have[kind])
            rad = math.hypot(L, W) / 2
            for t in range(12):
                px = minx + (maxx - minx) * _rng(key, kind, i, t, "x")
                py = miny + (maxy - miny) * _rng(key, kind, i, t, "y")
                if not inner.buffer(-rad * 0.7).contains(Point(px, py)):
                    continue
                if any(math.hypot(px - qx, py - qy) < rad + qr + 0.5 for qx, qy, qr in placed):
                    continue
                placed.append((px, py, rad))
                pl.add("roof", have[kind], px, py, yaw + (90.0 if _rng(key, i) < 0.5 else 0.0), 1.0, z=z)
                out[kind] = out.get(kind, 0) + 1
                break
    return out


def osm_wear(bbox, path):
    """OSM roads with a smoothness tag and surface car parks in the box (Overpass JSON with geometry), cached."""
    if path.exists():
        return json.loads(path.read_text())
    from . import realworld as rw
    s, w, n, e = bbox
    b = f"({s},{w},{n},{e})"
    data = rw.overpass_json(f'[out:json][timeout:120];(way["highway"]["smoothness"]{b};'
                            f'way["amenity"="parking"]["parking"!~"underground|multi-storey|rooftop"]{b};);'
                            f'out geom tags;')
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, separators=(",", ":")))
    return data


def smoothness_by_road(cmap, carla, geo, ways):
    """{OpenDRIVE road id: factor} from OSM ways with a smoothness tag (Overpass JSON with geometry): each way's
    points vote for the road under them."""
    out = {}
    for w in ways:
        f = SMOOTHNESS.get((w.get("tags") or {}).get("smoothness"))
        if f is None:
            continue
        for g in (w.get("geometry") or [])[::2]:
            x, y = geo.to_carla(g["lat"], g["lon"])
            wp = nearest_waypoint(cmap, x, y, carla=carla)
            if wp is not None and math.hypot(wp.transform.location.x - x, wp.transform.location.y - y) < 6:
                out[wp.road_id] = max(out.get(wp.road_id, 0.0), f)
    return out


# --- the scenery hook ---------------------------------------------------------------------------------------------

def _on(sc, key):
    return sc.get(key, "auto") not in (False, "off", "false", None)


def add_to_scenery(pl, cat, cmap, carla, geo, mc, sc, mdir, els, blds, look, log=print, ndw=None, bgt_data=None,
                   free=None):
    """scenery.build's hook: markings and red cycle lanes (the Dutch set), road wear, oil spots, leaf litter and
    rooftop clutter (any region), each where the catalogue has the meshes (CARLA 1.0) and its option is on."""
    from shapely.geometry import Polygon
    xodr = Path(mdir) / "map.xodr"
    lefthand = bool(mc.get("lefthand"))
    said = []
    if look.region == "NL" and _on(sc, "shark_teeth"):
        pts = give_way_points(els, ndw, geo.to_carla)
        n = shark_teeth(pl, cat, cmap, carla, pts, lefthand, log)
        pl.counts["marking_shark_teeth"] = n
        said.append(f"{n} shark-teeth rows at {len(pts)} give-way points")
    if _on(sc, "road_markings"):
        # stop lines, lane arrows, block crossings from the map's own traffic data (roadmarks.py)
        from . import roadmarks
        try:
            roadmarks.fetch_osm_lanes(mdir, mc["bbox"], log)
        except Exception as err:  # noqa: BLE001 - offline or Overpass down: arrows from the SUMO net
            log(f"scenery: OSM turn:lanes not fetched ({type(err).__name__}: {err})")
        try:
            got = roadmarks.add_to_scenery(pl, cat, cmap, carla, geo, mc, mdir, getattr(look, "iso3", None), log,
                                           baked_crossings=bool(mc.get("carla_level")))
            pl.counts.update(got)
            if any(got.values()):
                said.append(f"{got['marking_stop_line']} stop lines, {got['marking_arrow']} lane arrows")
        except Exception as err:  # noqa: BLE001 - a map whose net cannot be read keeps its other scenery
            log(f"scenery: road markings skipped ({type(err).__name__}: {err})")
    if _on(sc, "stall_lines") and mc.get("carla_level"):
        # bay lines on the twin's plain car parks (its own parking surfaces; stalllines.py)
        from . import stalllines
        try:
            from . import parking         # a build that places the parked cars writes today's stall grid
            got = stalllines.add_to_scenery(pl, cat, geo, mc, mdir, bgt_data, log,
                                            parking.VERSION if sc.get("parked", True) else None)
            pl.counts.update(got)
            if got["marking_stall_line"]:
                said.append(f"{got['marking_stall_line']} stall lines")
        except Exception as err:  # noqa: BLE001 - the car parks stay plain
            log(f"scenery: stall lines skipped ({type(err).__name__}: {err})")
    built_in = set()
    if xodr.exists():
        from .streetlife import level_paving
        built_in = level_paving(xodr)
    if look.region == "NL" and _on(sc, "red_cycle") and "red_asphalt" in built_in:
        # a twin baked with its red cycle paths in its own surface (carla-digitaltwins tools/cycle_paths.py): no
        # overlay strips on top (2026-11-29: on EhvCentre they lay as big slabs at wrong angles)
        pl.counts["surface_red_cycle"] = 0
        said.append("red cycle paths in the level itself")
    elif look.region == "NL" and _on(sc, "red_cycle"):
        m, polys = red_cycle_paths(pl, cat, cmap, carla, geo, bgt_data, xodr=xodr if xodr.exists() else None,
                                   on_roads=not mc.get("carla_level"))
        n = red_cycle_lanes(pl, cat, cmap, xodr, polys, carla, on_roads=not mc.get("carla_level")) \
            if xodr.exists() else 0
        pl.counts["surface_red_cycle"] = n + m
        said.append(f"red asphalt: {m} strips on {len(polys)} BGT cycle paths, {n} on the map's other cycle lanes")
    wear = sc.get("road_wear", "auto")
    if _on(sc, "road_wear"):
        level = 1.0 if wear in ("auto", True) else float(wear)
        rough = None
        extra = {}
        try:
            extra = osm_wear(mc["bbox"], Path(mdir) / "real" / "osm_streetlook.json")
            rough = smoothness_by_road(cmap, carla, geo, [e for e in extra.get("elements", [])
                                                          if e.get("tags", {}).get("smoothness")])
        except Exception as err:  # noqa: BLE001 - no smoothness: the same wear everywhere
            log(f"scenery: OSM smoothness and car parks not read ({type(err).__name__}: {err})")
        try:
            skip = stone_paved(mdir, geo.to_carla)
        except Exception as err:  # noqa: BLE001 - without it, wear everywhere as before
            log(f"scenery: stone-paved roads not read for the wear ({type(err).__name__}: {err})")
            skip = None
        got = road_wear(pl, cat, cmap, carla, level, rough, skip=skip)
        areas = []
        for e in list(els) + extra.get("elements", []):
            t = e.get("tags", {})
            if t.get("amenity") == "parking" and t.get("parking", "surface") == "surface" and e.get("geometry") \
                    and len(e["geometry"]) >= 4:
                try:
                    poly = Polygon([geo.to_carla(g["lat"], g["lon"]) for g in e["geometry"]])
                    if poly.is_valid and 30 < poly.area < 20000:
                        areas.append(poly)
                except Exception:  # noqa: BLE001
                    pass
        if xodr.exists():
            got["oil"] = oil_spots(pl, cat, cmap, xodr, areas, skip=skip)
        for k, v in got.items():
            pl.counts[f"wear_{k}"] = v
        if got:
            said.append("road wear " + ", ".join(f"{k} {v}" for k, v in sorted(got.items()))
                        + (f" ({len(rough)} roads with OSM smoothness)" if rough else ""))
    if _on(sc, "leaf_litter") and "SM_CC_Any_Leaves_A" in cat:
        names = {i: m for m, i in pl.mesh_index.items()}
        trees = [(base[0], base[1], 2.0 + 2.0 * min(2.0, it[5])) for it, base in zip(pl.items, pl.bases)
                 if it[6] == "tree" and not any(k in names.get(it[0], "") for k in EVERGREEN)]

        def near(x, y):
            return any(pl.on_lane(x + dx, y + dy, 0.0) for dx, dy in ((2.5, 0), (-2.5, 0), (0, 2.5), (0, -2.5)))
        n = leaf_litter(pl, cat, trees[:4000], near)
        pl.counts["leaves"] = n
        said.append(f"{n} leaf litter patches under {len(trees)} deciduous trees (shown in autumn)")
    roofs = sc.get("roof_clutter", "auto")
    if blds and (roofs is True or (roofs == "auto" and mc.get("carla_level"))):
        # only where the buildings are the measured ones (a baked twin): CARLA's building meshes stretched over a
        # footprint have their own roofs, which AC units at the record's height would float over or sink into
        got = roof_clutter(pl, cat, blds, ground=pl.ground)
        for k, v in got.items():
            pl.counts[f"roof_{k}"] = v
        if got:
            said.append("rooftop " + ", ".join(f"{k} {v}" for k, v in sorted(got.items())))
    if said:
        log("scenery: " + "; ".join(said))
    if free is not None:      # clinker roads, grime and litter, parked bikes, shop signs (streetlife.py)
        from . import streetlife
        streetlife.add_to_scenery(pl, cat, cmap, carla, geo, mc, sc, mdir, blds, look.region, bgt_data, free, log,
                                  iso3=getattr(look, "iso3", None))


# --- night: CARLA's lit lamp in place of ours ----------------------------------------------------------------------

def night_stand_in(pl, cat, item, stock, x, y, yaw):
    """Record CARLA's own lamp `stock` (the one scenery would have placed, which carries a light on CARLA 1.0) as
    the night stand-in of our lamp `item`, placed at (x, y) as it would have been; relative to the item so that
    placement.settle's height changes carry over. Returns the stand-in as an item-like list (its position for
    nightlights' lamp specs), or None when the catalogue lacks the stock lamp."""
    if stock not in cat:
        return None
    sx, sy, sz, syaw = cat.place(stock, x, y, _item_ground(pl, item), yaw, 1.0)
    idx = pl.mesh_index.setdefault(stock, len(pl.mesh_index))
    if not hasattr(pl, "night_lamps"):
        pl.night_lamps = []
    pl.night_lamps.append((item, [idx, round(sx - item[1], 2), round(sy - item[2], 2), round(sz - item[3], 2),
                                  round(syaw % 360, 1)]))
    return [idx, round(sx, 2), round(sy, 2), round(sz, 2), round(syaw % 360, 1), 1.0, "lamp"]


def _item_ground(pl, item):
    """The ground height the item stands on (its base), else the placer's ground under it."""
    for it, base in zip(reversed(pl.items), reversed(pl.bases)):
        if it is item and base is not None:
            return base[2]
    return pl.ground(item[1], item[2])


def night_rows(pl):
    """scenery.json "lamp_night": [item index, stock mesh index, dx, dy, dz, yaw] per regional lamp."""
    pairs = getattr(pl, "night_lamps", None) or []
    if not pairs:
        return []
    index = {id(it): k for k, it in enumerate(pl.items)}
    return [[index[id(it)]] + alt for it, alt in pairs if id(it) in index]
