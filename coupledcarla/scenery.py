"""Scenery for OSM maps from real-world data: buildings, trees, street furniture and ground.

CARLA builds only the roads of an OpenDRIVE map. At map build time `build()` turns the real-world data of
realworld.py into placements of CARLA's own meshes (scenery.json); at run time `Scenery` spawns them as
static.prop.mesh actors around the participants and removes them behind, in 100 m cells, as the SUMO traffic is.

- Buildings: every footprint (3DBAG, Overture or OSM) is split into rectangles, and each rectangle gets the
  CARLA building whose proportions, height and kind (house, apartment block, tower, industrial) fit it best,
  turned to the footprint and scaled to it, standing on the terrain. The shapes and facades are CARLA's; the
  positions, footprints and heights are the real ones.
- Trees: OSM street trees with their genus, leaf type and height pick a matching mesh and size; tree rows get
  a tree every 8 m, and parks, gardens and woods are planted at a density for their kind. Trees without a mapped
  height take the canopy height of Meta/WRI's 1 m map at their spot (canopy.py) where it sees a tree.
- Road signs: OSM stop, give-way and speed-limit signs on a post at the edge of the lane they govern, facing
  its traffic. In the Netherlands every sign of the national register (NDW, ndwsigns.py) at its own position,
  CARLA's mesh where CARLA has that sign, else (CARLA 1.0) a blank plate of its shape; it replaces OSM's duplicates.
- Street furniture: OSM lamps, benches, bins, bus shelters, bollards, post boxes, bicycle racks, hydrants,
  fountains and ad columns at their mapped positions; where OSM maps few lamps, lamps line the roads.
- Ground: 40 m tiles (20 m on hilly maps), grass in green areas, water on rivers and lakes, paving elsewhere, tilted to the terrain.
  In the Netherlands the BGT (bgt.py) says what covers the ground beside the roads: grass, bricks or tiles,
  asphalt or concrete, gravel or sand; mixed tiles are split in four. Its street furniture replaces OSM's nearby.

Nothing is placed on a lane CARLA can drive, ride or walk on (on a baked level's full-width pavements it may be).

The meshes are CARLA's own, measured per CARLA version (data/meshes_0.9.16.json, data/meshes_1.0.json, made by
tools/mesh_catalog.py); CARLA 1.0 renamed most of them, so its choices are in meshes10.py. On a baked level
(map.carla_level) only trees, bushes, lamps, furniture and signs are added, at the terrain model's absolute heights.
"""
import json
import math
import random
import re
import time
import zlib
from collections import defaultdict
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from . import nightlights, pathground, provenance, treeclimate, treeregisters
from .treeclones import CLONE_NEAR_M
from .compat import left_lane, right_lane
from .geo import nearest_waypoint

DATA = Path(__file__).parent / "data"
CELL = 100.0          # streaming cell size (m)
TILE_M = 40.0         # ground tile size (m); 20 m on maps with more than 40 m of relief

# whole CARLA buildings by kind (file names in Content/Carla/Static/Building)
BUILDINGS = {
    "house": ["SM_House01", "SM_House02", "SM_House03", "SM_House04", "SM_House05", "SM_House06", "SM_House10",
              "SM_House11", "SM_House12_1", "SM_House_13", "SM_TerracedHouse_1", "SM_TerracedHouse02_1",
              "SM_TerracedHouse02_2", "SM_Mansion01", "SM_Mansion02", "SM_Mansion03", "SM_Mansion04",
              "SM_Apartment01_1", "SM_Apartment02_1"],
    "apartments": ["SM_Apartment04_v01_Merged", "SM_Apartment04_v02_Merged", "SM_Apartment04_v03_Merged",
                   "SM_Apartment04_v04_Merged", "SM_Apartment04_v05_Merged", "SM_Apartment04_v06_Merged",
                   "SM_Apartment04_v07_Merged", "SM_Apartment04_v08_Merged", "SM_Apartment03_v01_merged",
                   "SM_Apartment03_v02_merged", "SM_Block12_v02_merged", "SM_Block12_v03_merged",
                   "SM_Block12_v04_merged", "SM_Block13NY_v01_Merged", "SM_Block13NY_v02_Merged",
                   "SM_Block13NY_v03_Merged", "SM_Block13NY_v04_Merged", "SM_Block13NY_v05_Merged",
                   "SM_Block01_fixed", "SM_Block07_1_fixed", "SM_Block07_2_fixed", "SM_Block08", "SM_Bloc04",
                   "SM_Block04_fixed", "SM_Block05"],
    "commercial": ["SM_Hotel_v01_merged", "SM_Hotel_v02_merged", "SM_Hotel_v03_merged", "SM_Mall02", "SM_Mall03",
                   "SM_Block13NY_v04_Merged", "SM_Block12_v03_merged", "SM_Apartment04_v07_Merged",
                   "SM_Skyscraper_05_v03_merged", "SM_Skyscraper_04_v02_Merged", "SM_Skyscraper_04_v01_Merged"],
    "tower": ["SM_Skycraper01", "SM_Skycraper02", "SM_Skycraper03", "SM_Skycraper05", "SM_Skycraper06",
              "SM_Skycraper04_1", "SM_Skycraper04_2", "SM_Skyscraper_01_v01_Merged", "SM_Skyscraper_01_v02_Merged",
              "SM_Skyscraper_02_v01_Merged", "SM_Skyscraper_02_v02_Merged", "SM_Skyscraper_02_v03_Merged",
              "SM_Skyscraper_02_v04_Merged", "SM_Skyscraper_03_v01_Merged", "SM_Skyscraper_v01_Merged",
              "SM_Skyscraper_v02_Merged", "SM_Skyscraper_v03_Merged", "SM_Skyscraper_v04_Merged",
              "SM_Skyscraper_05_v01_merged", "SM_Skyscraper_05_v02_merged", "SM_Skyscraper_05_v05_merged",
              "SM_SkyScraperNY_1_merged", "SM_SkyscraperNY_02_v01_merged", "SM_SkyscraperNY_02_v02_merged",
              "SM_SkyscraperNY_02_v03_merged", "SM_SkyscraperPoly_merged"],
    "industrial": ["SM_Factory_v01_Merged", "SM_Factory_v02_Merged", "SM_Factory_v03_Merged",
                   "SM_Parking_v01_merged", "SM_ParkingRamp_v01_merged", "SM_Garage01"],
    "church": ["SM_Church01"],
}
# left out after a contact sheet of all of them: untextured boxes and open shells / single facades
BROKEN = {"SM_Block04_fixed", "SM_Block07_1_fixed", "SM_Block07_2_fixed", "SM_Block08",
          "SM_SkyscraperNY_02_v01_merged", "SM_SkyscraperNY_02_v02_merged", "SM_SkyscraperNY_02_v03_merged",
          "SM_Skyscraper_04_v01_Merged", "SM_Skyscraper_04_v02_Merged", "SM_Skyscraper_05_v01_merged",
          "SM_Skyscraper_05_v02_merged", "SM_Skyscraper_05_v03_merged", "SM_Skyscraper_05_v05_merged",
          "SM_Skyscraper_v02_Merged", "SM_Skyscraper_v03_Merged", "SM_Skyscraper_v04_Merged",
          "SM_ParkingRamp_v01_merged"}
# Overture/OSM building class -> kinds to choose from (first preferred)
KIND_OF = {
    "house": ["house"], "detached": ["house"], "semidetached_house": ["house"], "terrace": ["house", "apartments"],
    "bungalow": ["house"], "farm": ["house"], "cabin": ["house"], "residential": ["apartments", "house"],
    "apartments": ["apartments"], "dormitory": ["apartments"], "hotel": ["commercial", "apartments"],
    "commercial": ["commercial", "apartments"], "retail": ["commercial", "apartments"],
    "office": ["commercial", "apartments", "tower"], "supermarket": ["commercial", "industrial"],
    "industrial": ["industrial"], "warehouse": ["industrial"], "manufacture": ["industrial"],
    "garage": ["industrial"], "garages": ["industrial"], "parking": ["industrial"], "service": ["industrial"],
    "church": ["church", "apartments"], "cathedral": ["church", "apartments"], "chapel": ["church"],
    "school": ["apartments", "commercial"], "university": ["apartments", "commercial"],
    "hospital": ["apartments", "commercial"], "civic": ["commercial", "apartments"],
    "public": ["commercial", "apartments"], "government": ["commercial", "apartments"],
    "train_station": ["commercial"], "transportation": ["commercial", "industrial"],
}
DEFAULT_HEIGHT = {"house": 7.5, "apartments": 13.0, "commercial": 13.0, "industrial": 8.0, "church": 18.0,
                  "tower": 60.0, None: 10.0}

TREES = {   # family -> meshes in leaf, roughly small to large
    "maple": ["SM_Maple_S_v4", "SM_Maple_M_v1", "SM_Maple_M_v4", "SM_Maple_M_v5", "SM_Maple_L_v1", "SM_Maple_L_v4",
              "SM_Maple_L_v5"],
    "oak": ["SM_Oak_S_v1", "SM_Oak_S_v4", "SM_Oak_M_v1", "SM_Oak_M_v4", "SM_Oak_L_v1", "SM_Oak_L_v4"],
    "pine": ["SM_Pine_S_v4", "SM_Pine_M_v4", "SM_Pine_M_v5", "SM_Pine_L_v4", "SM_Pine_L_v5", "SM_TreePine_1",
             "SM_TreePine_2"],
    "ash": ["SM_Ash_01", "SM_Ash_02"],
    "beech": ["SM_Beech"],
    "walnut": ["SM_Wallnut_01"],
    "cypress": ["SM_Cypress_Small", "SM_Cypress"],
    "palm": ["SM_FanPalm_01", "SM_FanPalm_02", "SM_FanPalm_03", "SM_CoconutPalm_01", "SM_CoconutPalm_02"],
    "ornamental": ["SM_Acer_Red_01", "SM_Acer_02", "SM_Japanese_Maple_01", "SM_Japanese_Maple_03"],
    "sassafras": ["SM_Sassafras_01", "SM_Sassafras_02", "SM_Sassafras_03"],
    "tropical": ["SM_Aporosa"],
}
# Leafless trees: CARLA's maples and oaks "v6" have bark materials only (seen bare in a render, lin4080 2026-11-15),
# so they are no street tree in leaf; season.py uses them for bare trees (BARE_SCALE stand-ins where a family has none)
BARE = {"maple": ["SM_Maple_S_v6", "SM_Maple_M_v6", "SM_Maple_L_v6"],
        "oak": ["SM_Oak_S_v6", "SM_Oak_M_v6", "SM_Oak_L_v6"]}
GENUS = {
    "acer": "maple", "platanus": "maple", "aesculus": "maple", "liquidambar": "maple", "liriodendron": "maple",
    "quercus": "oak", "ulmus": "oak", "zelkova": "oak", "castanea": "oak", "celtis": "oak",
    "pinus": "pine", "picea": "pine", "abies": "pine", "larix": "pine", "taxus": "cypress", "pseudotsuga": "pine",
    "cedrus": "pine", "metasequoia": "pine", "sequoia": "pine", "araucaria": "pine",
    "fraxinus": "ash", "gleditsia": "ash", "robinia": "ash", "sophora": "ash", "styphnolobium": "ash",
    "eucalyptus": "ash", "ailanthus": "ash", "sorbus": "ash",
    "fagus": "beech", "carpinus": "beech", "tilia": "beech", "alnus": "beech", "corylus": "beech",
    "juglans": "walnut", "pterocarya": "walnut",
    "cupressus": "cypress", "thuja": "cypress", "chamaecyparis": "cypress", "juniperus": "cypress",
    "phoenix": "palm", "washingtonia": "palm", "cocos": "palm", "trachycarpus": "palm", "roystonea": "palm",
    "archontophoenix": "palm", "syagrus": "palm", "livistona": "palm", "butia": "palm", "chamaerops": "palm",
    "prunus": "ornamental", "malus": "ornamental", "pyrus": "ornamental", "magnolia": "ornamental",
    "cercis": "ornamental", "lagerstroemia": "ornamental", "crataegus": "ornamental", "amelanchier": "ornamental",
    "betula": "sassafras", "populus": "sassafras", "ginkgo": "sassafras", "salix": "sassafras",
    "ficus": "tropical", "jacaranda": "tropical", "tabebuia": "tropical", "handroanthus": "tropical",
    "delonix": "tropical", "tipuana": "tropical", "mangifera": "tropical", "terminalia": "tropical",
    "spathodea": "tropical", "cassia": "tropical", "pongamia": "tropical", "melia": "tropical",
}
TREE_NUDGE_STEPS = (0.5, 1.0, 1.5)      # m: a mapped tree on a lane moves this far at most to a free spot
# m: a tree's trunk stands at least this far from the water: its root flare reaches about 1 m round the trunk, and a
# tree on the quay's edge hung its roots over the canal (DelftCentre's Oude Delft, film80, 2026-12-23); one closer
# moves inland by TREE_NUDGE_STEPS like a tree on a lane; a mapped tree with no such spot (a narrow quay) stays where
# it really stands, a canopy tree (its place inferred) is left out
TREE_WATER_M = 1.2
FURNITURE_NUDGE_STEPS = TREE_NUDGE_STEPS + (2.0, 2.5, 3.0)   # m: a mapped bench, bin or flagpole (smaller than a crown:
# a bin beside a path the twin models 2-3 m wider than it is stays at the path, not left out: TU/e campus 4 of 64)
BUSHES = ["SM_Bush_M_v1", "SM_Bush_M_v3", "SM_Bush_L_v1", "SM_Bush_L_v3", "SM_oldBush_01", "SM_longLeavesBush_01"]

FURNITURE = {   # (OSM key, value) -> meshes
    ("amenity", "bench"): ["SM_StreetBench", "SM_Bench01"],
    ("leisure", "picnic_table"): ["SM_Bench02"],
    ("amenity", "waste_basket"): ["SM_TrashCan1", "SM_TrashCan2", "SM_TrashCan04", "SM_trashCanV3"],
    ("amenity", "waste_disposal"): ["SM_Dumpster_Opt"],
    ("amenity", "recycling"): ["SM_Container_Opt", "SM_Dumpster_Opt"],
    ("amenity", "post_box"): [],            # ours (streetlook.furniture); CARLA's SM_MailBox: data/branded_props.json
    ("amenity", "bicycle_parking"): ["SM_BikeParking"],
    ("amenity", "fountain"): ["SM_fountainSmall", "SM_Fountain_02"],
    ("amenity", "drinking_water"): ["SM_StreetFountain"],
    ("amenity", "vending_machine"): [],     # ours (streetlook.furniture); CARLA's SM_CarlaCola: data/branded_props.json
    ("amenity", "atm"): ["SM_Atm"],
    ("amenity", "telephone"): ["SM_LightBox1"],
    ("amenity", "shelter"): ["SM_BusStop"],
    ("barrier", "bollard"): ["SM_Bollard01"],
    ("barrier", "planter"): ["SM_PlantpotM2", "SM_PlantPot06"],
    ("emergency", "fire_hydrant"): ["SM_FireHdrant"],
    ("advertising", "column"): [],          # ours (SM_CC_Any_AdColumn_*); SM_Billboard1: data/branded_props.json
    ("advertising", "billboard"): ["SM_StreetAD01"],
    ("advertising", "board"): ["SM_StreetAD02", "SM_StreetAD03"],
    ("advertising", "poster_box"): ["SM_LightBox2"],
    ("man_made", "street_cabinet"): ["SM_StreetCounter"],
    ("information", "board"): ["SM_MapTable"],
    ("playground", "swing"): ["SM_Swing"],
    ("playground", "slide"): ["SM_Slide"],
    ("man_made", "flagpole"): [],          # only our own flagpole (streetlook.py): CARLA has none
}
LAMP, PARK_LAMP = "SM_Streetlight3_group3", "SM_parkLightV2"     # arm towards +x; a park lamp
POST = "SM_RoadSigns01"          # a 2.3 m sign post; the sign plates have their face towards +y
SPEEDS = [30, 40, 50, 60, 70, 80, 90, 100, 110, 120]
GRASS, PAVING, WATER = "SM_Square_60", "SideWalkCube", "SM_TileLake"
CONCRETE, DIRT = "SM_Square_61", "SM_Square_131"     # M_Concrete_04; M_Ground01 (grass worn to earth)
# ground kind (OSM fallback or bgt.surface_kind) -> mesh; bricks and tiles get CARLA's sidewalk paving (no
# brick ground mesh in the 0.9.16 catalogue)
GROUND_MESH = {"green": GRASS, "open": PAVING, "closed": CONCRETE, "unpaved": DIRT, "water": WATER}
LAMP_MIN_M = 1.5        # lamps closer than this are one lamp mapped twice
WATER_LEVEL_PCT = 20     # a water body's flat level: this percentile of the terrain model inside it
WATER_BIG_TILE_M = 160.0 # water away from the roads: squares this big where they lie wholly on water
WATER_NEAR_M = 80.0      # a water tile outside the water bodies takes the level of one this close (else lies flat)
WATER_REACH_M = 1500.0   # water reaching the map's edge goes on this far beyond it (the sea OSM has no area for)
WATER_FAR_TILE_M = 320.0 # ... in squares this big
LOWER_MAX, TILE_MIN = 0.3, 10.0    # a ground square sinks at most this under the terrain for a road, else it splits
ROAD_CLEAR_M = 0.15   # the ground tiles' top lies this far under the road surface
CORNER_GRADE = 0.1    # past the corners of the squares a road crosses, the ground under it rises back at this grade
SPLIT_SHARE = 0.6     # a BGT tile whose main kind covers less than this of its ground is split in four
GREEN_LANDUSE = {"grass", "forest", "meadow", "village_green", "recreation_ground", "cemetery", "allotments",
                 "farmland", "orchard", "flowerbed"}
GREEN_LEISURE = {"park", "garden", "pitch", "playground", "dog_park", "common"}
GREEN_NATURAL = {"wood", "scrub", "grassland", "heath"}
PLANT_SPACING = {"wood": 7.0, "forest": 7.0, "orchard": 6.0, "park": 16.0, "garden": 14.0, "cemetery": 14.0,
                 "common": 20.0, "village_green": 22.0, "recreation_ground": 30.0, "scrub": 9.0}
ROOF_OF = {"house": "pitched", "church": "pitched"}     # the other CARLA building kinds have flat roofs

# The tables above name CARLA 0.9.16's meshes. CARLA 1.0 (Unreal Engine 5.8) moved and renamed most of them; its
# choices are in meshes10.py. A Catalog carries the set of its CARLA version as `cat.m`.
MESHES_09 = SimpleNamespace(
    BUILDINGS=BUILDINGS, BROKEN=BROKEN, ROOF_OF=ROOF_OF, TREES=TREES, BARE=BARE, GENUS=GENUS, BUSHES=BUSHES,
    FURNITURE=FURNITURE, SHELTER=["SM_BusStop"], LAMP=LAMP, PARK_LAMP=PARK_LAMP, POST=POST, STOP="SM_stopSign",
    GIVE_WAY="SM_yield_", SPEED="SM_SpeedSign{}", SPEEDS=SPEEDS, SIGN_YAW=0.0, LAMP_YAW=0.0, COMPANIONS={},
    GROUND_PIVOT=False, GROUND_MESH=GROUND_MESH, PAVING=PAVING)


def major(version):
    """0 for CARLA 0.9.x catalogues and servers, 1 for CARLA 1.0."""
    try:
        return int(str(version).split("-")[0].split(".")[0])
    except ValueError:
        return 0


def mesh_set(version):
    """The mesh choices for a catalogue's CARLA version."""
    if major(version) == 0:
        return MESHES_09
    from . import meshes10
    return meshes10.MESHES


def _ms(cat):
    return getattr(cat, "m", None) or MESHES_09


def catalog_version(want="auto", server_major=None):
    """The catalogue (data/meshes_<version>.json) for map.scenery.catalog: that version, or for "auto" the one of
    the server's major version, or (no server at hand, as at map build time) of the installed carla client, which
    has to match the server's anyway. None when there is no catalogue for that CARLA version."""
    if want not in (None, "auto"):
        return str(want)
    if server_major is None:
        try:
            from importlib.metadata import version
            server_major = major(version("carla"))
        except Exception:  # noqa: BLE001 - no carla wheel installed (tests): CARLA 0.9
            server_major = 0
    have = sorted(p.stem[len("meshes_"):] for p in DATA.glob("meshes_*.json"))
    same = [v for v in have if major(v) == server_major]
    return same[-1] if same else None


# --- the mesh catalogue --------------------------------------------------------------------------------------

class Catalog:
    """Mesh sizes measured by tools/mesh_catalog.py on a CARLA version, looked up by file name."""

    def __init__(self, version="0.9.16"):
        d = json.loads((DATA / f"meshes_{version}.json").read_text())
        self.version = d["carla"]
        self.m = mesh_set(self.version)
        self.by_name = {}
        from . import brandprops
        # CARLA meshes that show a real brand are not offered at all (data/branded_props.json)
        d["meshes"] = {p: m for p, m in d["meshes"].items() if not brandprops.blocked(p)}
        for path, m in d["meshes"].items():
            self.by_name.setdefault(path.rsplit(".", 1)[-1], (path, m))
        if major(self.version) > 0:     # CARLA 1.0 has some names twice: the path under Static tells them apart
            for path, m in d["meshes"].items():
                self.by_name.setdefault(path.rsplit(".", 1)[0].split("/Carla/Static/", 1)[-1], (path, m))

    def __contains__(self, name):
        return name in self.by_name

    def optimised(self, name):
        """CARLA's optimised (_Opt, fewer triangles, LODs) version of a mesh if it has one, else the mesh.
        The full Town buildings halve the real-time factor (919 of them: 0.70 -> 0.39 in Stellenbosch)."""
        if not hasattr(self, "_opt"):
            self._opt = {key_of(n): n for n in self.by_name if n.lower().endswith("opt") and "/" not in n}
        return self._opt.get(key_of(name), name)

    def path(self, name):
        return self.by_name[name][0]

    def size(self, name):
        """(length x, width y, height z) at scale 1."""
        e = self.by_name[name][1]["ext"]
        return 2 * e[0], 2 * e[1], 2 * e[2]

    def place(self, name, cx, cy, z, yaw, scale, sink=0.0, pitch=0.0, roll=0.0, anchor="bottom"):
        """Actor transform (x, y, z, yaw) that puts the bottom (or top) centre of the mesh's bounding box at
        (cx, cy, z) for a rotation of (pitch, yaw, roll) in degrees (Unreal's rotation order). anchor "ground":
        the bottom, or the pivot's height for a mesh whose foundation reaches 0.3 to 2 m below its pivot (CARLA
        1.0's towns stand those with the pivot on the ground: SM_Apt32_A to SM_Apt35_A 1.6 m deep, measured)."""
        m = self.by_name[name][1]
        ox, oy, oz = (scale * v for v in m["off"])
        ez = scale * m["ext"][2]
        if anchor == "ground":
            below = m["ext"][2] - m["off"][2]       # how far the bounding box reaches below the pivot (scale 1)
            anchor = "pivot" if 0.3 < below < 2.0 else "bottom"
        lx, ly, lz = ox, oy, (oz - ez if anchor == "bottom" else 0.0 if anchor == "pivot" else oz + ez)
        X, Y, Z = _axes(pitch, yaw, roll)
        wx = lx * X[0] + ly * Y[0] + lz * Z[0]
        wy = lx * X[1] + ly * Y[1] + lz * Z[1]
        wz = lx * X[2] + ly * Y[2] + lz * Z[2]
        return cx - wx, cy - wy, z - wz - sink, yaw


def _wet_road(world):
    """The trial's road is wet: CARLA weather with wetness, puddles or rain (False when it cannot be read)."""
    try:
        w = world.get_weather()
        return max(w.wetness, w.precipitation, getattr(w, "precipitation_deposits", 0.0)) >= 20.0
    except Exception:  # noqa: BLE001 - a stand-in world (tests)
        return False


def _axes(pitch, yaw, roll):
    """The local x, y, z axes in world coordinates for an Unreal FRotator (degrees)."""
    p, y, r = (math.radians(v) for v in (pitch, yaw, roll))
    sp, cp, sy, cy, sr, cr = math.sin(p), math.cos(p), math.sin(y), math.cos(y), math.sin(r), math.cos(r)
    return ((cp * cy, cp * sy, sp),
            (sr * sp * cy - cr * sy, sr * sp * sy + cr * cy, -sr * cp),
            (-(cr * sp * cy + sr * sy), cy * sr - cr * sp * sy, cr * cp))


def key_of(name):
    return name.lower().replace("_merged", "").replace("_opt", "").replace("opt", "")


def _h(*parts):
    return zlib.crc32("|".join(str(p) for p in parts).encode())


# --- geometry helpers ----------------------------------------------------------------------------------------

def _rect_of(poly):
    """Minimum rotated rectangle of a polygon -> (cx, cy, length, width, yaw of the length axis in degrees)."""
    r = poly.minimum_rotated_rectangle
    xs, ys = r.exterior.coords.xy
    p = list(zip(xs, ys))[:4]
    e1 = (p[1][0] - p[0][0], p[1][1] - p[0][1])
    e2 = (p[2][0] - p[1][0], p[2][1] - p[1][1])
    l1, l2 = math.hypot(*e1), math.hypot(*e2)
    if l1 >= l2:
        length, width, yaw = l1, l2, math.degrees(math.atan2(e1[1], e1[0]))
    else:
        length, width, yaw = l2, l1, math.degrees(math.atan2(e2[1], e2[0]))
    c = r.centroid
    return c.x, c.y, length, width, yaw


def split_footprint(poly, depth=0, max_width=60.0):
    """Rectangles (cx, cy, l, w, yaw) covering a footprint: halve the bounding rectangle until it fits well."""
    from shapely.affinity import rotate
    from shapely.geometry import box
    if poly.is_empty or poly.area < 1.0:
        return []
    cx, cy, l, w, yaw = _rect_of(poly)
    fill = poly.area / max(l * w, 1e-6)
    if depth < 4 and poly.area > 150 and (fill < 0.75 or w > max_width or l > 2.5 * max_width):
        # cut across the long axis through the centre
        half = box(cx - l, cy - w * 2, cx, cy + w * 2)
        other = box(cx, cy - w * 2, cx + l, cy + w * 2)
        out = []
        for b in (half, other):
            piece = poly.intersection(rotate(b, yaw, origin=(cx, cy)))
            for g in getattr(piece, "geoms", [piece]):
                if g.geom_type == "Polygon" and g.area > 8:
                    out += split_footprint(g, depth + 1, max_width)
        return out
    return [(cx, cy, l, w, yaw)]


PITCHED = {"gabled", "hipped", "half-hipped", "gambrel", "mansard", "saltbox", "pyramidal", "skillion", "round",
           "dome", "onion", "cone", "side_hipped"}


def _roof(value):
    """A roof description (3DBAG b3_dak_type, OSM roof:shape) -> "pitched", "flat" or None."""
    v = (value or "").lower()
    if v in ("slanted",) or v in PITCHED:
        return "pitched"
    if "horizontal" in v or v == "flat":
        return "flat"
    return None


def fit_building(cat, rect, height, kinds, key, roof=None):
    """Best (mesh, n, scale, yaw_extra) for a rectangle: the mesh repeated n times along its length. A known roof
    shape (pitched or flat, from 3DBAG or OSM) steers the choice between pitched (house, church) and flat kinds."""
    cx, cy, l, w, yaw = rect
    best = []
    ms = _ms(cat)
    kinds = kinds or ["apartments", "house", "commercial"]
    if height > 45 and "tower" not in kinds:
        kinds = ["tower"] + kinds
    pool = [(k, cat.optimised(m)) for k in ms.BUILDINGS for m in ms.BUILDINGS[k] if m in cat and m not in ms.BROKEN]
    for kind, mesh in pool:
        L, W, H = cat.size(mesh)
        turn = 0.0
        if W > L:
            L, W, turn = W, L, 90.0
        if kind == "church" and "church" not in kinds:
            continue        # a church only where the data says church (else big pitched roofs become churches)
        penalty = 0.0 if kind in kinds[:1] else 0.35 if kind in kinds else 1.0
        if roof and ms.ROOF_OF.get(kind, "flat") != roof:
            penalty += 0.3
        for n in range(1, 9):
            pl = l / n
            if pl < 0.4 * w and n > 1:
                break
            s = min(pl / L, w / W)
            s = max(0.6, min(1.5, s))
            if s * L > pl * 1.2 or s * W > w * 1.2:
                continue
            cover = (s * L * s * W) / (pl * w)
            score = (1 - cover) + 0.9 * abs(math.log(s * H / max(height, 2.5))) + 0.25 * abs(math.log(s)) \
                + penalty + 0.04 * (n - 1)
            best.append((score, mesh, n, s, turn))
    if not best:
        return None
    best.sort()
    near = [b for b in best[:6] if b[0] <= best[0][0] + 0.06]
    return near[_h(key) % len(near)][1:]


_CLIMATE = [None]      # treeclimate.Climate of the map being built (build sets it): no palms where none grow


def _tree_family(tags, lat, genera=None):
    return treeclimate.family(_tree_family_raw(tags, lat, genera), _CLIMATE[0])


def _tree_family_raw(tags, lat, genera=None):
    genus = (tags.get("genus") or tags.get("species") or tags.get("taxon") or "").split(" ")[0].lower()
    fam = (genera or GENUS).get(genus)
    if fam:
        return fam
    if tags.get("leaf_type") == "needleleaved":
        return "pine"
    if abs(lat) < 24:
        return ["palm", "tropical", "maple", "oak"]
    if abs(lat) < 35:
        return ["oak", "maple", "ash", "palm", "cypress"]
    return ["maple", "oak", "ash", "beech", "sassafras"]


TREE_SCALE = (0.5, 1.6)
# How much a misfit of the crown width counts against one of the height in the mesh choice (_tree). Off (0): at 0.6
# the registers' crowns (measured, or the genus's ratio fitted on Lyon's pruned street trees) chose narrower meshes,
# the register trees seen from the Eindhoven photo spots shrank 18 % and the renders' vegetation share fell from
# 0.141 to 0.130 against the photos' 0.176 (rounds r77u/r77v, trees77); CARLA's crowns are sparser than real ones.
CROWN_WEIGHT = 0.0
# A row of one family and height took one mesh at one size: cloned trees (published clips, December 2026). Meshes whose
# height is at most this much farther from the wanted one (log of the height ratio) than the best's are as good: the
# tree is scaled to its height all the same, and 20 % covers a size class's variants (maples of 8.8 to 16.7 m for a
# 12 m tree) without stretching a sapling's mesh into a grown tree's place
MESH_FIT_SLACK = math.log(1.2)
MEASURED_VARY = 0.03        # share: a mapped or register height is kept, within what nobody can tell from the data
GUESSED_VARY = 0.12         # share: trees of a default or canopy-map height (r = 0.34) differ as grown trees do


def _default_height(key):
    """A usual street tree's height (7 to 14 m) where nothing gives one."""
    return 7.0 + (_h(key, "h") % 70) / 10.0


def _tree(cat, fam, height, key, crown=None, vary=0.0, avoid=(), at=None):
    """(mesh, scale) of a family for the height (m), or a usual street-tree size when not given: by the key's hash one
    of the meshes about as near to it (MESH_FIT_SLACK), at the height give or take vary (a share). avoid: the meshes the
    neighbours show, nearest first (shown_mesh at=(x, y)): none of them where another will do, else at least not the
    nearest ones'. With a crown
    diameter (m, measured or from the genus's form: treeregisters.size) the mesh is the one whose width at the
    height's scale fits the crown best (a pollarded plane 8 m tall and 4 m wide is not a round maple of 8 m); the
    height stays the register's (a compromise scale cost the Eindhoven twin's register trees 2.4 m of height)."""
    if isinstance(fam, list):
        fam = fam[_h(key, "fam") % len(fam)]
    trees = _ms(cat).TREES
    meshes = [m for m in treeclimate.meshes(fam, trees.get(fam, ()), _CLIMATE[0]) if m in cat]
    if not meshes and fam in treeclimate.BROADLEAF + ("beech",):    # a family with no mesh left (1.0's plane, beech):
        meshes = [m for f in treeclimate.BROADLEAF                    # another broadleaf of its height, as
                  for m in treeclimate.meshes(f, trees.get(f, ()), _CLIMATE[0]) if m in cat]   # tree_climate swaps
        if meshes:      # ... and one of them only, the nearest in height's: a row of planes is not a mix of species
            want = height or _default_height(key)
            first = min(meshes, key=lambda m: abs(math.log(cat.size(m)[2] / want)))
            meshes = next([m for m in meshes if m in trees[f]] for f in treeclimate.BROADLEAF if first in trees[f])
    meshes = meshes or [m for m in trees["maple"] if m in cat]
    target = height or _default_height(key)
    lo, hi = TREE_SCALE
    if not crown or not height or not CROWN_WEIGHT:      # CROWN_WEIGHT 0: by height alone
        grown = target * (1.0 + vary * ((_h(key, "size") % 2001) / 1000.0 - 1.0))

        def scale(m):
            return max(lo, min(hi, grown / cat.size(m)[2]))
        off = {m: abs(math.log(cat.size(m)[2] / target)) for m in meshes}
        miss = {m: abs(math.log(max(lo, min(hi, target / cat.size(m)[2])) * cat.size(m)[2] / target)) for m in meshes}
        near = [m for m in meshes if off[m] <= min(off.values()) + MESH_FIT_SLACK
                and miss[m] <= min(miss.values()) + 0.01] or [min(meshes, key=off.get)]    # (never a clamped height)
        shown = {m: shown_mesh(cat, m, scale(m), *at) for m in near} if avoid else {}
        for n in range(len(avoid), -1, -1):     # the farthest neighbour's mesh is allowed again first
            free = [m for m in near if shown.get(m) not in avoid[:n]]
            if free:
                break
        mesh = free[_h(key, "mesh") % len(free)]
        return mesh, scale(mesh)
    w = CROWN_WEIGHT

    def fit(m):
        L, W, H = cat.size(m)
        width = max(0.5, (L + W) / 2)
        s = max(lo, min(hi, target / H))
        return abs(math.log(s * H / target)) + w * abs(math.log(s * width / crown)) + (_h(key, m) % 10) / 100.0, s
    mesh = min(meshes, key=lambda m: fit(m)[0])
    return mesh, fit(mesh)[1]


class TreePicker:
    """_tree for trees placed one after another: not the meshes the placed trees within CLONE_NEAR_M show, where the
    family has others (a grid of that size, so maps with tens of thousands of trees stay quick)."""

    def __init__(self, cat):
        self.cat, self.cells = cat, defaultdict(list)

    def around(self, x, y):
        """The meshes shown within CLONE_NEAR_M, nearest first."""
        cx, cy = int(x // CLONE_NEAR_M), int(y // CLONE_NEAR_M)
        near = sorted((math.hypot(px - x, py - y), m) for i in (-1, 0, 1) for j in (-1, 0, 1)
                      for px, py, m in self.cells.get((cx + i, cy + j), ()))
        return [m for d, m in near if d <= CLONE_NEAR_M]

    def pick(self, fam, height, key, x, y, vary, crown=None):
        """(mesh, scale) of the tree at CARLA x, y, noted for the trees after it."""
        mesh, s = _tree(self.cat, fam, height, key, crown, vary, self.around(x, y), (x, y))
        self.cells[(int(x // CLONE_NEAR_M), int(y // CLONE_NEAR_M))].append(
            (x, y, shown_mesh(self.cat, mesh, s, x, y)))
        return mesh, s


REGISTER_SAME_M = 3.0   # m: an OSM tree this close to a register tree is that tree, whatever its genus
REGISTER_NEAR_M = 5.0   # m: and this close when the genus agrees or one of them gives none
ROW_GAP_M = 5.0         # m: a point of an OSM tree row this close to a register tree is that tree
REGISTER_PLANTS = 0.5   # a park or wood with register trees at this share of its fill density gets no fill trees


class RegisterTrees:
    """The register's trees [((x, y), genus)], for "is this OSM tree one of them", "is a register tree near" and
    "does the register plant this park"."""

    def __init__(self, trees, cell=REGISTER_NEAR_M):
        self.cell, self.cells = float(cell), defaultdict(list)
        for (x, y), g in trees:
            self.cells[(int(x // self.cell), int(y // self.cell))].append((x, y, (g or "").split(" ")[0].lower()))

    def _around(self, x, y):
        cx, cy = int(x // self.cell), int(y // self.cell)
        for i in (-1, 0, 1):
            for j in (-1, 0, 1):
                yield from self.cells.get((cx + i, cy + j), ())

    def near(self, x, y, r):
        return any(math.hypot(px - x, py - y) < r for px, py, _ in self._around(x, y))

    def same(self, xy, genus=None):
        x, y = xy
        g = (genus or "").split(" ")[0].lower()
        for px, py, pg in self._around(x, y):
            d = math.hypot(px - x, py - y)
            if d < REGISTER_SAME_M or (d < REGISTER_NEAR_M and (not g or not pg or g == pg)):
                return True
        return False

    def inside(self, poly):
        from shapely.geometry import Point
        from shapely.prepared import prep
        x0, y0, x1, y1 = poly.bounds
        g = prep(poly)
        return sum(1 for (cx, cy), pts in self.cells.items()
                   if x0 - self.cell <= cx * self.cell <= x1 and y0 - self.cell <= cy * self.cell <= y1
                   for px, py, _ in pts if g.contains(Point(px, py)))

    def plants(self, poly, spacing, share=REGISTER_PLANTS):
        """True when the register lists at least share of the trees the fill would plant in poly."""
        return self.inside(poly) >= share * poly.area / (spacing * spacing)


CANOPY_GAP_M = 6.0      # a crown of the canopy map gets a tree when no tree stands within this (canopy_trees)


class _PointHash:
    """Points on a grid of cell metres, for "is there one within r" (r <= cell)."""

    def __init__(self, cell, pts=()):
        self.cell, self.cells = float(cell), defaultdict(list)
        for x, y in pts:
            self.add(x, y)

    def add(self, x, y):
        self.cells[(int(x // self.cell), int(y // self.cell))].append((x, y))

    def any_within(self, x, y, r):
        cx, cy = int(x // self.cell), int(y // self.cell)
        return any(math.hypot(px - x, py - y) < r for i in (-1, 0, 1) for j in (-1, 0, 1)
                   for px, py in self.cells.get((cx + i, cy + j), ()))


def canopy_family(height, lat):
    """Tree families for an unmapped tree by its height: the big ones (oak, beech, ash) over 18 m, small garden trees
    (maple, sassafras: the small meshes) under 10 m, the place's usual mix between."""
    if abs(lat) < 35:
        return _tree_family({}, lat)
    if height >= 18.0:
        return ["oak", "beech", "ash"]
    if height < 10.0:
        return ["maple", "sassafras", "maple", "oak"]
    return _tree_family({}, lat)


def canopy_cover(can, bbox, geo, trees, inside_building, sample=20000, radius=5.0):
    """% of the canopy over 3 m outside buildings with a tree within radius m (trees: a _PointHash), from a sample of
    its pixels; None without canopy there."""
    import numpy as np
    from . import canopy as canopy_mod
    pts = canopy_mod.crowns(can, bbox, block_m=1.0)
    if not pts:
        return None
    rng = np.random.default_rng(7)
    pick = rng.choice(len(pts), size=min(sample, len(pts)), replace=False)
    seen = hit = 0
    for i in pick:
        x, y = geo.to_carla(pts[i][0], pts[i][1])
        if inside_building(x, y):
            continue
        seen += 1
        hit += trees.any_within(x, y, radius)
    return round(100.0 * hit / seen, 1) if seen else None


def _number(text):
    import re
    m = re.match(r"\s*([0-9]+(?:\.[0-9]+)?)", str(text or ""))
    return float(m.group(1)) if m else None


# --- build ---------------------------------------------------------------------------------------------------

def lane_types(xodr):
    """The lane types (lower case) of an OpenDRIVE file, or None when it cannot be read. carla.Map.get_waypoint for
    a lane type the map lacks costs ~0.5 ms (it searches every lane), 100 times a query that finds one."""
    import re
    try:
        text = Path(xodr).read_text(encoding="utf-8", errors="ignore")
    except OSError:
        return None
    return {t.lower() for t in re.findall(r'<lane\b[^>]*?\btype="([^"]+)"', text)}


class Placer:
    def __init__(self, cat, cmap, ground, carla, sidewalks_free=False, lanes=None, junctions=None):
        self.cat, self.cmap, self.ground, self.carla = cat, cmap, ground, carla
        self.junctions = junctions      # placement.JunctionAreas: a generated map's paved junctions count as lanes
        self.lane_points = None         # placement.LanePoints of the blocking lanes, for footprints
        self.items, self.counts = [], defaultdict(int)
        self.prov_of = {}          # id(item) -> (tag, source): provenance.py
        self.lamp_specs = []      # (lamp item, nightlights.lamp_spec) per placed lamp
        self.bases = []          # per item (x, y, z) of the ground it was placed on (placement.settle)
        self.surface = None      # placement.GroundSurface once the ground tiles are laid
        self.mesh_index = {}
        lt = carla.LaneType
        self.blocking = lt.Driving | lt.Parking | lt.Bidirectional
        if not sidewalks_free:
            self.blocking = self.blocking | lt.Sidewalk
        # Biking asked for apart: in one mask with Driving, get_waypoint picks the nearest bike lane and then
        # finds the point outside it, so a point on a driving lane beside a cycle lane read as free (eindhoven_centre);
        # not at all on a map without bike lanes (lanes: lane_types of its OpenDRIVE), where it only cost time
        self.masks = (self.blocking, lt.Biking) if lanes is None or "biking" in lanes else (self.blocking,)
        # street trees on a baked level may stand in its parking lanes: the city's trees stand in pits between the
        # bays (Eindhoven twin: 134 register trees in parking lanes), and parking.py keeps the stalls clear of them
        self.tree_masks = self.masks
        if sidewalks_free:
            keep = lt.Driving | lt.Bidirectional
            self.tree_masks = (keep, lt.Biking) if len(self.masks) > 1 else (keep,)

    def on_lane(self, x, y, z=0.0, masks=None):
        loc = self.carla.Location(x=x, y=y, z=z)
        if any(self.cmap.get_waypoint(loc, project_to_road=False, lane_type=m) is not None
               for m in (masks or self.masks)):
            return True
        return self.junctions is not None and self.junctions.contains(x, y)

    def footprint_clear(self, cx, cy, l, w, yaw, z):
        if self.lane_points is not None:        # the whole rectangle, not only nine points of it (placement.py)
            from .placement import rect
            if self.lane_points.hits(rect(cx, cy, l, w, yaw), margin=0.3):
                return False
        r = math.radians(yaw)
        ux, uy, vx, vy = math.cos(r), math.sin(r), -math.sin(r), math.cos(r)
        for a in (-0.5, 0.0, 0.5):
            for b in (-0.5, 0.0, 0.5):
                if self.on_lane(cx + a * l * ux + b * w * vx, cy + a * l * uy + b * w * vy, z):
                    return False
        return True

    def add(self, kind, mesh, cx, cy, yaw, scale, sink=0.0, tilt=None, z=None, anchor="bottom", centre=False,
            base=None, prov=None):
        """base: (x, y, z) of the ground this item stands on when that is not (cx, cy, z) (a sign's plate: its
        post's), so placement.settle moves it with what it stands on. prov: (tag, source), provenance.py (default:
        its kind's)."""
        g = self.ground(cx, cy) if z is None else z
        x, y, zz, yaw = self.cat.place(mesh, cx, cy, g, yaw, scale, sink, *(tilt or (0.0, 0.0)), anchor=anchor)
        idx = self.mesh_index.setdefault(mesh, len(self.mesh_index))
        # (a road surface to the millimetre: CARLA's lane lines on it are 1.5 cm over the road, streetlook.lay_red)
        item = [idx, round(x, 2), round(y, 2), round(zz, 3 if kind == "surface" else 2), round(yaw % 360, 1),
                round(scale, 3), kind]
        if tilt or centre:
            item.append([round(tilt[0], 2), round(tilt[1], 2)] if tilt else [0.0, 0.0])
        if centre:      # where the mesh is (Town03 ground meshes have their pivot 100-400 m away): its cell
            item.append([round(cx, 1), round(cy, 1)])
        self.items.append(item)
        self.bases.append(base or (x, y, g))     # (the pivot: a lamp's pole, not the middle of its arm)
        self.counts[kind] += 1
        if prov is not None:
            self.prov_of[id(item)] = tuple(prov)
        return item

    def companion(self, item, mesh):
        """The same transform with another mesh (a building's separate window glass on CARLA 1.0)."""
        idx = self.mesh_index.setdefault(mesh, len(self.mesh_index))
        self.items.append([idx] + item[1:])
        if id(item) in self.prov_of:
            self.prov_of[id(self.items[-1])] = self.prov_of[id(item)]
        k = next((i for i in range(len(self.items) - 2, -1, -1) if self.items[i] is item), None)
        self.bases.append(self.bases[k] if k is not None else None)


def water_beyond_edge(polys, x0, y0, x1, y1, reach=WATER_REACH_M, size=WATER_FAR_TILE_M):
    """[(x, y, k)]: centres of size x size squares beyond the map's box (x0..x1, y0..y1), within reach of it, that
    carry water body k (polys[k]) on outward: the square's centre lies in it, or the nearest point of the box does
    (a river or the sea reaching the map's edge goes on straight out). Squares on a grid from (x0, y0), so the first
    row and column abut the box; those overlapping its far edges are laid under the map's own water tiles. Before,
    the water stopped in steps at the map's edge and the grey ground slab showed beyond (Hoek van Holland, from
    the air, 2026-11-30)."""
    from shapely.geometry import Point
    out = []
    nx0, nx1 = math.floor(-reach / size), math.ceil((x1 - x0 + reach) / size)
    ny0, ny1 = math.floor(-reach / size), math.ceil((y1 - y0 + reach) / size)
    for i in range(nx0, nx1):
        for j in range(ny0, ny1):
            x, y = x0 + (i + 0.5) * size, y0 + (j + 0.5) * size
            if x0 <= x <= x1 and y0 <= y <= y1:
                continue
            ex, ey = min(max(x, x0 + 1.0), x1 - 1.0), min(max(y, y0 + 1.0), y1 - 1.0)
            if math.hypot(x - ex, y - ey) > reach:
                continue
            for p in (Point(x, y), Point(ex, ey)):
                k = next((k for k, poly in enumerate(polys) if poly.contains(p)), None)
                if k is not None:
                    out.append((x, y, k))
                    break
    return out


NEAR_KINDS = ("grass",)  # Scenery: loaded within near_radius_m (NEAR_RADIUS_M), not radius_m
NEAR_RADIUS_M = 80.0
PORT_REACH_M = 3000.0     # map.scenery.port_tile: the port tile's water and land are laid this far past the map's edge
PORT_SQUARE_M = 320.0    # ... in squares this big, split in four along the banks down to PORT_TILE_MIN_M
PORT_TILE_MIN_M = 40.0      # (the dams narrower than that have their own blocks: place_port_structures)
# Kind "harbour" (the port tile's dams, piers, tanks, cranes, stacks and lights: seen from afar) stays loaded all
# trial; kind "harbour_near" (the rubble flanks' rocks and the fairway buoys: a few metres each, 6,785 rocks at Hoek
# van Holland) streams by cell within the scenery's radius_m of the cameras and participants like the street things:
# all of them all trial made the traffic clip's trial 12 % slower (2026-12-04) for rocks no camera could make out
HARBOUR_NEAR = "harbour_near"
PORT_BLOCK = "SideWalkCube"     # the unit cube the harbour structures are built of (CARLA 1.0 and 0.9.x)
PORT_PIER_REACH_M = 1500.0      # piers and jetties only this far past the map's edge (small from further; Europoort's
                                # 340 jetties 3 km out were 6,000 blocks)


PORT_SEA_MARGIN_M = 500.0     # a world port tile's water is the map's own water this far past the map's box


def port_tile_water(sc, mc, geo, Polygon, log=print):
    """([polygons in CARLA metres], sea level m) of a world port tile's navigable water (worldport.py's
    water_map.geojson: the sea from OSM's coastline, rivers, harbours, docks) within PORT_SEA_MARGIN_M of the map's
    box, for the map's own water: OSM maps no polygon for the sea, so a generated map's harbour was land without it.
    ([], None) without map.scenery.port_tile or for a Dutch tile (no such file: those maps keep their OSM water)."""
    if not sc.get("port_tile") or not mc.get("bbox"):
        return [], None
    from shapely.geometry import box
    from .porttile import _features
    feats = _features(Path(sc["port_tile"]).expanduser() / "water_map.geojson")
    if not feats:
        return [], None
    s_, w_, n_, e_ = mc["bbox"]
    xs, ys = zip(*(geo.to_carla(la, lo) for la in (s_, n_) for lo in (w_, e_)))
    m = PORT_SEA_MARGIN_M
    area = box(min(xs) - m, min(ys) - m, max(xs) + m, max(ys) + m)
    out, level = [], None
    for f in feats:
        g = f.get("geometry") or {}
        level = float((f.get("properties") or {}).get("level_m", 0.0))
        polys = [g["coordinates"]] if g.get("type") == "Polygon" else g.get("coordinates", []) \
            if g.get("type") == "MultiPolygon" else []
        for rings in polys:
            if not rings or len(rings[0]) < 4:
                continue
            try:
                p = Polygon(_ring_xy(geo, rings[0]), [_ring_xy(geo, r) for r in rings[1:] if len(r) >= 4])
            except ValueError:
                continue
            p = (p if p.is_valid else p.buffer(0)).intersection(area)
            out += [q for q in getattr(p, "geoms", [p]) if q.geom_type == "Polygon" and q.area > 1.0]
    if out:
        log(f"scenery: port tile water: {len(out)} polygons ({sum(p.area for p in out) / 1e6:.2f} km2 near the map) "
            f"at the sea's level {level:+.1f} m")
    return out, level


def steep_square(zx, zy):
    """((pitch, roll) in degrees, scale) of a square lying on the plane with slopes zx, zy: rolled after it is pitched, its
    roll is less than atan(zy), and tilted it covers less ground than flat, so it is scaled up to meet its neighbours."""
    pitch = math.atan(zx)
    return (math.degrees(pitch), -math.degrees(math.atan(zy * math.cos(pitch)))), math.sqrt(1.0 + zx * zx + zy * zy)


def on_slope(flat, zx, zy):
    """Meshes [((dx, dy), size, yaw)] that cover a flat square, on the plane with slopes zx, zy: [((dx, dy), size, yaw,
    (pitch, roll))], the slope along each one's own axes and its size on it. At its flat size a 20 m square covers 14 m
    of a 45 degree hillside, and the rows stood apart (Juneau, 2026-12-31)."""
    out = []
    for at, size, yaw in flat:
        c, n = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        tilt, grow = steep_square(zx * c + zy * n, zy * c - zx * n)
        out.append((at, size * grow, yaw, tilt))
    return out


UNPAVED_SLOPE = 0.3         # ground steeper than this is grass unless a register says otherwise (a steep street is 0.2)
UNPAVED_OFF_ROAD = 0.15     # ... and off the roads already from here: single paved squares stood out on Bergen's hills


def unpaved(slope, by_road):
    """Whether ground of this slope that no map or register describes is grass; by_road: a road runs on or beside it."""
    return slope > (UNPAVED_SLOPE if by_road else UNPAVED_OFF_ROAD)


NOTCHED = "SM_Square_60"    # CARLA's grass square has a curved notch cut out of its corner towards +x +y, 0.51 of its side
NOTCH_DEPTH = 0.25          # long and 0.23 deep (seen from above, CARLA 1.0, 2026-12-30): a hole in every lawn


def whole_square(T, land=None, up=None, reach=(0.0, 0.0)):
    """[((dx, dy), size, yaw)] of the NOTCHED mesh that cover a T x T square without its hole. land(x0, y0, x1, y1) (from
    the square's middle): whether that ground may be covered too. Where two sides that meet have such ground, one copy
    does: larger, its notch beyond them. Else two copies, the second turned half round. On a slope (up: the signs of its
    slopes) the notch points uphill, and the second copy lies reach (m along x, y) further up (uphill_reach)."""
    s = T / (1.0 - NOTCH_DEPTH)
    h, far = T / 2, s - T / 2
    turns = [(0, (1, 1)), (90, (-1, 1)), (180, (-1, -1)), (270, (1, -1))]
    if up is not None:
        turns.sort(key=lambda t: -(t[1][0] * up[0] + t[1][1] * up[1]))
    for yaw, (a, b) in turns if land is not None else ():
        x0, x1 = sorted((-a * h, a * far))
        y0, y1 = sorted((-b * h, b * far))
        if land(x0, y0, x1, y1):
            return [((a * (s - T) / 2, b * (s - T) / 2), s, float(yaw))]
    yaw = float(turns[0][0])
    return [((0.0, 0.0), T, yaw), (tuple(reach), T, (yaw + 180.0) % 360.0)]


REACH_SLOPE = 0.1           # ground steeper than this reaches under its uphill neighbours (uphill_reach)
REACH_MAX = 0.45            # ... by at most this share of its side: the second copy still covers the first one's notch
REACH_OVER_M = 0.05         # ... and nowhere rises more than this over them (a road lies 0.15 m over its squares)


def uphill_reach(top, x, y, T, z, zx, zy):
    """How far (m along x, y) a grass square reaches uphill under its neighbours, where they lie higher at the shared
    edge: the grass has no thickness, so from below one looked in under them (Bergen's hills, 2026-12-31). top(x, y):
    the ground's height, None where there is none."""
    def over(dx, dy):               # the square's plane over the ground there; no ground: not to be covered
        t = top(x + dx, y + dy)
        return math.inf if t is None else z + zx * dx + zy * dy - t

    out, along = [0.0, 0.0], [T * f for f in (-0.48, -0.24, 0.0, 0.24, 0.48)]
    for k, slope in enumerate((zx, zy)):
        if abs(slope) < REACH_SLOPE / 2:
            continue
        side, n = math.copysign(1.0, slope), 9

        def row(e):
            d = side * (T / 2 + e)
            return [over(d, a) if k == 0 else over(a, d) for a in along]
        first = row(0.3)
        if max(first) > REACH_OVER_M or -min(first) < 0.1:
            continue
        want = min(REACH_MAX * T, 2.0 * -min(first) / abs(slope))
        for i in range(1, n + 1):   # as far as it stays under them
            e = max(0.3, want * i / n)
            if max(row(e)) > REACH_OVER_M:
                break
            out[k] = side * want * i / n
    if out[0] and out[1]:           # the corner between the two: under the ground there too, or only the longer one
        cx, cy = (math.copysign(T / 2, v) for v in out)
        if max(over(cx + out[0] * f, cy + out[1] * g) for f in (0.1, 0.5, 1.0) for g in (0.1, 0.5, 1.0)) > REACH_OVER_M:
            out[0 if abs(out[0]) < abs(out[1]) else 1] = 0.0
    return tuple(out)


def lay_port_tile(tile, geo, lay, water_polys, body_level, base, map_box, grid_box, reach, T_grid, log=print,
                  surface=None):
    """Lay the water and the land around the roads' grid from a port twin tile (porttile.py): squares of
    PORT_SQUARE_M over the map's box and reach metres around it, outside the grid (the grid has its own tiles), split
    in four along the banks; water at its nearest water body's level, land on a plane fitted to the tile's smoothed AHN, both loaded
    all trial ("far_ground", like the water). Returns ({water body: [squares]} for the terrain patch, water squares,
    land squares)."""
    from shapely.geometry import Point, box
    mx0, my0, mx1, my1 = map_box
    gx0, gy0, gx1, gy1 = grid_box
    # the grid's tiles run from (gx0, gy0) in steps of T_grid past (gx1, gy1): the squares start on that lattice and
    # meet the grid's last tiles exactly (else a strip up to a tile wide stayed bare along its far edges)
    gx1 = gx0 + len(np.arange(gx0 + T_grid / 2, gx1, T_grid)) * T_grid
    gy1 = gy0 + len(np.arange(gy0 + T_grid / 2, gy1, T_grid)) * T_grid
    tile.bind(geo.to_latlon, (mx0 - reach, my0 - reach, mx1 + reach, my1 + reach))
    big = PORT_SQUARE_M
    main = max(range(len(water_polys)), key=lambda k: water_polys[k].area)
    far_sq, n_w, n_l = defaultdict(list), 0, 0

    def nearest_body(x, y):
        p = Point(x, y)
        for k, poly in enumerate(water_polys):
            if poly.contains(p):
                return k
        d = [(poly.distance(p), k) for k, poly in enumerate(water_polys)]
        return min(d)[1] if d and min(d)[0] < 2 * WATER_NEAR_M else main

    def in_grid(x, y, T):
        return x + T / 2 > gx0 and x - T / 2 < gx1 and y + T / 2 > gy0 and y - T / 2 < gy1

    todo = []
    sx0 = gx0 - math.ceil((gx0 - (mx0 - reach)) / big) * big
    sy0 = gy0 - math.ceil((gy0 - (my0 - reach)) / big) * big
    for bx in np.arange(sx0 + big / 2, mx1 + reach, big):
        for by in np.arange(sy0 + big / 2, my1 + reach, big):
            if not in_grid(bx, by, big):
                todo.append((bx, by, big))
                continue
            n = int(round(big / T_grid))        # next to the grid: its own tile size, outside it only
            for i in range(n):
                for j in range(n):
                    x, y = bx - big / 2 + (i + 0.5) * T_grid, by - big / 2 + (j + 0.5) * T_grid
                    if not in_grid(x, y, T_grid - 1e-6):
                        todo.append((x, y, T_grid))
    from .porttile import PLANE_MISS_M, EdgeBlend, edge_steps, squares
    land = []
    blend = None
    if surface is not None and surface.planes:
        def map_land(x, y):
            """The map's own ground top (m NAP) just inside its grid at (x, y), None on water (flat tiles)."""
            px, py = min(max(x, gx0 + 1.0), gx1 - 1.0), min(max(y, gy0 + 1.0), gy1 - 1.0)
            for k in surface.grid.get((int(px // surface.CELL), int(py // surface.CELL)), ()):
                cx, cy, T, z, zx, zy = surface.planes[k]
                if abs(px - cx) <= T / 2 and abs(py - cy) <= T / 2 and (zx or zy):
                    return z + zx * (x - cx) + zy * (y - cy) + 0.05 + base
            return None
        blend = EdgeBlend((gx0, gy0, gx1, gy1), tile, map_land)

    def land_planes(x, y, T):
        """A land square as planes on the tile's smoothed land (porttile.land_plane), split in four while a plane
        misses the land along its edge by more than PLANE_MISS_M (so neighbours meet without steps)."""
        p = tile.land_plane(x, y, T, adjust=blend if blend is not None and blend.near(x, y, T) else None)
        if p is None:
            return [(x, y, T, body_level(main, x, y) + 1.0 + base, 0.0, 0.0)]
        if p[3] > PLANE_MISS_M and T / 2 >= PORT_TILE_MIN_M:
            return [q for a in (-T / 4, T / 4) for b in (-T / 4, T / 4) for q in land_planes(x + a, y + b, T / 2)]
        return [(x, y, T) + tuple(p[:3])]
    parts = [q for bx, by, T0 in todo for q in squares(bx, by, T0, tile.classify, PORT_TILE_MIN_M)]
    key = lambda x, y: (int(math.floor((x - sx0) / T_grid)), int(math.floor((y - sy0) / T_grid)))  # noqa: E731
    dry = {(i, j) for x, y, T, kind in parts if kind != "water"
           for i in range(key(x - T / 2 + 0.1, 0)[0], key(x + T / 2 - 0.1, 0)[0] + 1)
           for j in range(key(0, y - T / 2 + 0.1)[1], key(0, y + T / 2 - 0.1)[1] + 1)}

    def on_land(x, y):
        """land() of whole_square for the square at (x, y): the land squares laid here (not the water, not the grid)."""
        def land(x0, y0, x1, y1):
            (i0, j0), (i1, j1) = key(x + x0 + 0.1, y + y0 + 0.1), key(x + x1 - 0.1, y + y1 - 0.1)
            return all((i, j) in dry for i in range(i0, i1 + 1) for j in range(j0, j1 + 1))
        return land
    for x, y, T, kind in parts:
        if kind == "water":
            k = nearest_body(x, y)
            lev = body_level(k, x, y)
            lay("water", x, y, T, level=lev)
            h = T / 2
            far_sq[k].append(box(x - h, y - h, x + h, y + h))
            n_w += 1
        else:
            for p in land_planes(x, y, T):
                lay("green", p[0], p[1], p[2], top=p[3] - base, slope=p[4:6], keep=on_land(p[0], p[1]))
                land.append(p[:6])
                n_l += 1
    log(f"scenery: port tile {tile.folder.name}: {n_w} water and {n_l} land squares ({PORT_TILE_MIN_M:.0f}-{big:.0f} m) "
        f"around the roads, {reach:.0f} m past the map's edge")
    st = edge_steps(land, PORT_TILE_MIN_M)
    if st.size:
        log(f"scenery: port tile land steps between neighbours: median {np.median(st):.2f} m, 95 % "
            f"{np.percentile(st, 95):.2f} m, max {st.max():.2f} m ({st.size} edge points)")
    return far_sq, n_w, n_l


def place_port_objects(tile, pl, cat, water_level, base, box_xy, log=print):
    """The port tile's objects (tools/port_objects.py, meshes from tools/port_mesh.py imported by
    tools/ue_port_assets.py as /Game/CoupledCarla/Port): fairway buoys on the water, storage tanks, cranes, container
    stacks and the fixed light structures with their lights, within box_xy (x0, y0, x1, y1, CARLA metres). Each mesh
    stands on its origin (the waterline for buoys, the ground for the rest): the ground from the catalogue (tanks),
    else AHN under it, else the water level (a quay). Kind "harbour", loaded all trial; buoys HARBOUR_NEAR (by cell).
    Needs port_objects.json and
    port_meshes.json in the tile's folder and the meshes measured into the catalogue (tools/mesh_catalog.py);
    whatever is missing is counted and left out."""
    folder = tile.folder
    try:
        objs = json.loads((folder / "port_objects.json").read_text())
        meshes = json.loads((folder / "port_meshes.json").read_text())
    except (OSError, ValueError):
        log("scenery: port objects: no port_objects.json / port_meshes.json in the tile")
        return {}
    x0, y0, x1, y1 = box_xy
    # the yaw of RD north in the map (the affine's rotation): a compass bearing b is this + b
    nx, ny = tile.carla(np.array([0.0, 0.0]) + 65000.0, np.array([440000.0, 440001.0]))
    north = math.degrees(math.atan2(ny[1] - ny[0], nx[1] - nx[0]))
    n = defaultdict(int)

    def put(what, mesh, X, Y, bearing, scale, z_nap=None, above=0.0, buoy=False):
        x, y = (float(v) for v in tile.carla(X, Y))
        if not (x0 <= x <= x1 and y0 <= y <= y1):
            return
        if mesh not in cat:
            n[f"{what}_no_mesh"] += 1
            return
        if buoy:
            z = water_level
        else:
            g = z_nap if z_nap is not None else tile.land_height(x, y, 10.0)
            z = (g - base) if g is not None else water_level + 3.0
        pl.add(HARBOUR_NEAR if buoy else "harbour", mesh, x, y, (north + float(bearing or 0.0)) % 360.0,
               float(scale), z=z + above, anchor="pivot")
        n[what] += 1

    for mk in objs.get("marks", []):
        name = meshes.get("uses", {}).get(mk["id"])
        if name and mk.get("kind") == "buoy":
            put("buoy", name, mk["x"], mk["y"], 0.0, 1.0, buoy=True)
    for t in meshes.get("tank_placements", []):
        put("tank", t["mesh"], t["x"], t["y"], 0.0, t["scale"], z_nap=t.get("ground_m_nap"))
    for c in meshes.get("crane_placements", []):
        put("crane", c["mesh"], c["x"], c["y"], c["yaw_deg"], c["scale"])
    for st in meshes.get("stack_placements", []):
        put("stack", st["mesh"], st["x"], st["y"], st["yaw_deg"], 1.0)
    for li in meshes.get("light_placements", []):
        put("light", li["mesh"], li["x"], li["y"], li["yaw_deg"], li["scale"], above=float(li.get("z") or 0.0))
    if n:
        log("scenery: port objects from the tile: " + ", ".join(f"{k} {v}" for k, v in sorted(n.items())))
    return dict(n)


PORT_LEVEL_REACH_M = 150.0    # map.scenery.port_tile on a baked level: its rocks and objects this far past the map's box


def place_port_on_level(mdir, sc, mc, geo, pl, cat, ms, base, log=print):
    """map.scenery.port_tile on a baked level (map.carla_level, a carla-digitaltwins twin): the level has its own
    water and the dams in its terrain (TwinModel's water step, AHN), but none of the port's harbour things, which the
    ground scenery of a generated map brings: the dams' rubble flanks (place_port_structures without the cubes) and
    the buoys, tanks, cranes, container stacks and fixed lights (place_port_objects), within the map's box and
    PORT_LEVEL_REACH_M around it, at the level's water level (the largest body's, from its OpenDRIVE: levelwater).
    Returns the counts, {} without a tile."""
    from . import levelwater, porttile
    try:
        tile = porttile.PortTile(sc["port_tile"])
    except Exception as err:  # noqa: BLE001 - the level stands without them
        log(f"scenery: map.scenery.port_tile {sc['port_tile']}: {err}; no harbour things on the level")
        return {}
    s_, w_, n_, e_ = mc["bbox"]
    corners = [geo.to_carla(a, b) for a, b in ((s_, w_), (s_, e_), (n_, w_), (n_, e_))]
    mx0, mx1 = min(c[0] for c in corners), max(c[0] for c in corners)
    my0, my1 = min(c[1] for c in corners), max(c[1] for c in corners)
    r = float(sc.get("port_level_reach_m", PORT_LEVEL_REACH_M))
    box_xy = (mx0 - r, my0 - r, mx1 + r, my1 + r)
    tile.bind(geo.to_latlon, box_xy)
    bodies = levelwater.of_mapdir(mdir)

    def area(b):
        return sum(abs(sum(x0 * y1 - x1 * y0 for (x0, y0), (x1, y1) in zip(rg, rg[1:] + rg[:1]))) / 2
                   for rg in b["rings"])
    level = (max(bodies, key=area)["level"] - base) if bodies else -base
    counts = {}
    if sc.get("port_structures", True) and sc.get("port_rocks", True):
        counts.update(place_port_structures(tile, geo, pl, cat, ms, level, base, box_xy, (mx0, my0, mx1, my1), log,
                                            blocks=False))
    if sc.get("port_objects", True):
        counts.update(place_port_objects(tile, pl, cat, level, base, box_xy, log))
    log(f"scenery: port tile on the baked level: water level {level + base:.2f} m, {r:.0f} m round the map's box")
    return counts


def place_port_structures(tile, geo, pl, cat, ms, water_level, base, box_xy, map_box=None, log=print,
                          sc_rocks=True, land=None, blocks=True):
    """The port tile's breakwaters, groynes and piers (porttile.py) as rows of cubes (PORT_BLOCK, uniformly scaled:
    CARLA scales a static mesh prop uniformly) as wide as each piece of the structure, their tops at its crest (AHN,
    else CREST_ABOVE_WATER_M of its kind over the water), reaching down under the water; with a concrete square on
    top (breakwaters and groynes) and, once CARLA's rocks are in the catalogue, a rubble flank of rocks along both
    sides (porttile.rock_flank; sc_rocks=False leaves them out). Cubes standing on a lane are left out; piers only
    within PORT_PIER_REACH_M of the map's box (x0, y0, x1, y1). Kind "harbour": loaded all trial; the rocks
    HARBOUR_NEAR (by cell). land: [(x, y, T)] the land squares laid (the map's grid and the tile's): a rock that falls
    on one is moved out to its edge (porttile.push_out), or left out if it stays on land ROCK_PUSH_M out.
    blocks=False: the rocks only (a baked level has the dams in its own terrain: place_port_on_level)."""
    import random
    from shapely.geometry import box as shp_box
    from .porttile import (CREST_ABOVE_WATER_M, ROCK_H_M, ROCK_OVER_CREST, block_row, push_out, rock_flank,
                           structure_rects)
    land_cells = defaultdict(list)
    for lx, ly, lT in land or ():
        h_ = lT / 2
        for i in range(int((lx - h_) // 40.0), int((lx + h_) // 40.0) + 1):
            for j in range(int((ly - h_) // 40.0), int((ly + h_) // 40.0) + 1):
                land_cells[(i, j)].append((lx, ly, h_))

    def on_land(x, y):
        return any(abs(x - lx) < h_ and abs(y - ly) < h_ for lx, ly, h_ in land_cells.get((int(x // 40.0), int(y // 40.0)), ()))
    # rubble flanks for breakwaters and groynes: CARLA's rocks (SM_Rock01-04, measured by tools/mesh_catalog.py)
    rocks = sorted(n_ for n_ in cat.by_name if n_.startswith("SM_Rock0") and "/" not in n_ and "Group" not in n_) \
        if hasattr(cat, "by_name") else []
    block = PORT_BLOCK if PORT_BLOCK in cat else ms.PAVING
    if block not in cat:
        log("scenery: no cube mesh for the harbour structures")
        return {}
    top_mesh = ms.GROUND_MESH.get("closed")
    top_mesh = top_mesh if top_mesh in cat else None
    water_nap = water_level + base
    n = defaultdict(int)
    near = shp_box(*map_box).buffer(PORT_PIER_REACH_M) if map_box else None
    for st in tile.structures(geo.to_carla, box_xy):
        kind = st["kind"]
        if kind == "pier" and near is not None and not near.intersects(st["poly"]):
            n["pier_far"] += 1
            continue
        crest = tile.crest(st["poly"], water_nap)
        n[f"{kind}_{'ahn' if crest is not None else 'assumed'}"] += 1
        z_top = (crest - base) if crest is not None else water_level + CREST_ABOVE_WATER_M[kind]
        for rect in structure_rects(st["poly"]):
            for x, y, e, yaw in (block_row(rect) if blocks else ()):
                if pl.on_lane(x, y, z_top) or pl.on_lane(x, y, 0.0):
                    n["blocks_on_lane"] += 1
                    continue
                pl.add("harbour", block, x, y, yaw, e / max(cat.size(block)[:2]), z=z_top, anchor="top",
                       prov=("register", st["src"]))
                n["blocks"] += 1
                if top_mesh is not None and kind != "pier":
                    pl.add("harbour", top_mesh, x, y, yaw, e / max(cat.size(top_mesh)[:2]), z=z_top + 0.02,
                           anchor="top", prov=("register", st["src"]))
            if rocks and kind != "pier" and sc_rocks:
                h = min(ROCK_H_M[1], max(ROCK_H_M[0], ROCK_OVER_CREST * (z_top - water_level)))
                rng = random.Random(f"{rect[0]:.0f},{rect[1]:.0f}")
                for x, y, nx_, ny_ in rock_flank(rect, h, normals=True):
                    q = push_out(x, y, nx_, ny_, on_land)
                    if q is None:
                        n["rocks_inland"] += 1
                        continue
                    n["rocks_pushed"] += q != (x, y)
                    x, y = q
                    if pl.on_lane(x, y, water_level):
                        continue
                    m = rng.choice(rocks)
                    s_ = h / max(cat.size(m)[2], 0.1) * rng.uniform(0.85, 1.15)
                    pl.add(HARBOUR_NEAR, m, x, y, rng.uniform(0.0, 360.0), s_, z=water_level - 0.45 * h,
                           prov=("register", st["src"]))
                    n["rocks"] += 1
    if n:
        log("scenery: harbour structures from the port tile: " + ", ".join(f"{k} {v}" for k, v in sorted(n.items())))
    return dict(n)


def tile_cover(size, T):
    """[((dx, dy), scale)]: copies of a flat mesh of size (L, W) at yaw 0, uniformly scaled, that cover a T x T
    square: its long side spans the square, copies side by side along the short one (overlapping a little)."""
    L, W = size[0], size[1]
    s = T / max(L, W)
    a = min(L, W) * s
    n = max(1, math.ceil(T / a - 1e-6))
    offs = [0.0] if n == 1 else [-T / 2 + a / 2 + i * (T - a) / (n - 1) for i in range(n)]
    return [(((o, 0.0) if L < W else (0.0, o)), s) for o in offs]


def tile_grid(size, T):
    """[((dx, dy), scale)]: a grid of copies of a flat mesh of size (L, W) at yaw 0 that covers a T x T square at
    close to the mesh's own scale (uniform scale T / (n * max(L, W)), n copies a side, at most 6)."""
    L, W = size[0], size[1]
    n = max(1, min(6, round(T / max(L, W))))
    s = T / (n * max(L, W))
    step = T / n
    offs = [-T / 2 + step / 2 + i * step for i in range(n)]
    return [((a, b), s) for a in offs for b in offs]


def kerb_lamp(wp, lefthand, carla):
    """(outermost lane, x, y, yaw) of a lamp 1 m beyond the outermost lane on the kerb side of a driving lane's
    waypoint, its arm (+x) over the road; None when the waypoint is not on the outermost driving lane. The kerb is
    right of the lanes in right-hand traffic and left of them, along netconvert's reference line, in left-hand
    traffic (London's guessed lamps once lined the centre line, 78 of them between the two directions)."""
    kerb = -1.0 if lefthand else 1.0
    edge = wp
    for _ in range(8):
        nxt = left_lane(edge) if lefthand else right_lane(edge)
        if nxt is None or nxt.lane_type in (carla.LaneType.NONE,):
            break
        if nxt.lane_id * edge.lane_id < 0:
            break
        edge = nxt
    if edge.lane_id != wp.lane_id and edge.lane_type == carla.LaneType.Driving:
        return None
    tf = edge.transform
    right = tf.get_right_vector()
    off = kerb * (edge.lane_width / 2 + 1.0)
    return (edge, tf.location.x + right.x * off, tf.location.y + right.y * off,
            tf.rotation.yaw + 90.0 + (180.0 if not lefthand else 0.0))


def _bgt(mc, sc, rdir, log):
    """The BGT for a map in the Netherlands (bgt.py), or None: off, elsewhere, or the service failed."""
    from . import bgt
    from . import realworld as rw
    want = sc.get("bgt", "auto")
    if want in (False, "off", "false", None) or not rw.in_netherlands(mc["bbox"]):
        return None
    try:
        return bgt.fetch(mc["bbox"], rdir / "bgt.json", rw.UA, log)
    except Exception as err:  # noqa: BLE001 - PDOK down or offline: OSM ground and furniture as before
        log(f"scenery: BGT failed ({err}); OSM ground and furniture only")
        return None


def _ndw(mc, sc, rdir, log):
    """The NDW traffic sign register's signs for a map in the Netherlands (ndwsigns.py), or None: off, elsewhere,
    or the service failed."""
    from . import ndwsigns
    from . import realworld as rw
    want = sc.get("ndw_signs", "auto")
    if want in (False, "off", "false", None) or not rw.in_netherlands(mc["bbox"]):
        return None
    try:
        return ndwsigns.fetch(mc["bbox"], rdir / "ndw_signs.json", rw.UA, log)["signs"]
    except Exception as err:  # noqa: BLE001 - NDW down or offline: OSM's signs as before
        log(f"scenery: NDW traffic signs failed ({err}); OSM signs only")
        return None


def _ring_xy(geo, ring):
    pts = []
    for lon, lat in ring:
        x, y = geo.net.convertLonLat2XY(lon, lat)
        pts.append((x, -y))
    return pts


def _without_open_towers(recs, bbox, rdir, log=print):
    """Drops footprints that hold an OSM lattice tower or mast (open structures, not solid buildings)."""
    from shapely.geometry import Point, Polygon
    from . import realworld as rw
    try:
        data = rw.osm_towers(bbox, rdir / "osm_towers.json")
    except Exception as err:  # noqa: BLE001 - Overpass down: keep every footprint
        log(f"OSM towers failed ({err}); open towers may stand as solid blocks")
        return recs
    pts = []
    for el in data.get("elements", []):
        if not rw.open_structure(el.get("tags", {})):
            continue
        c = el.get("center") or el
        if "lat" in c and "lon" in c:
            pts.append(Point(c["lon"], c["lat"]))
    if not pts:
        return recs
    keep, dropped = [], 0
    for r in recs:
        try:
            poly = Polygon(r["ring"])
        except (ValueError, TypeError):
            keep.append(r)
            continue
        if any(poly.buffer(0.00005).contains(p) for p in pts):
            dropped += 1
            continue
        keep.append(r)
    if dropped:
        log(f"{dropped} footprint(s) of lattice towers or masts left out (open structures, not solid buildings)")
    return keep


NEIGHBOUR_R = 120.0      # m: buildings with a known height this close stand in for one without
NEIGHBOUR_MIN = 6        # known heights needed for their median to count


def _neighbour_heights(recs, geo, log=print):
    """A function (x, y) -> the median known height (OSM height or levels, Overture, national data) of the
    buildings within NEIGHBOUR_R m, or None when fewer than NEIGHBOUR_MIN are known: a building with no height in
    the data gets its street's height, not a fixed default (old towns of 4-5 storeys read as 2-storey streets
    otherwise). None when no record has a height."""
    import numpy as np
    pts, hs = [], []
    for r in recs:
        if r.get("h") and r["h"] > 1.0:
            ring = r["ring"]
            x, y = geo.to_carla(sum(p[1] for p in ring) / len(ring), sum(p[0] for p in ring) / len(ring))
            pts.append((x, y))
            hs.append(float(r["h"]))
    if len(hs) < NEIGHBOUR_MIN:
        return None
    P, H = np.asarray(pts), np.asarray(hs)
    cell = NEIGHBOUR_R
    grid = {}
    for i, (x, y) in enumerate(P):
        grid.setdefault((int(x // cell), int(y // cell)), []).append(i)

    def near(x, y):
        cx, cy = int(x // cell), int(y // cell)
        idx = [i for dx in (-1, 0, 1) for dy in (-1, 0, 1) for i in grid.get((cx + dx, cy + dy), ())]
        if len(idx) < NEIGHBOUR_MIN:
            return None
        d = np.hypot(P[idx, 0] - x, P[idx, 1] - y)
        sel = H[idx][d <= NEIGHBOUR_R]
        return float(np.median(sel)) if len(sel) >= NEIGHBOUR_MIN else None
    log(f"scenery: {len(hs)} of {len(recs)} buildings have a height; the others take their neighbours' median "
        f"within {NEIGHBOUR_R:.0f} m where {NEIGHBOUR_MIN} or more are known")
    return near


DENSITY_R = 60.0        # m: the built share around a building is measured within this radius


def density_factor(share):
    """Height factor for a building of unknown height from the share of the ground built within DENSITY_R:
    detached and sparse (under 0.15) 0.6, dense blocks (over 0.45) 1.4, linear between."""
    if share is None:
        return 1.0
    return 0.6 + 0.8 * min(1.0, max(0.0, (share - 0.15) / 0.30))


def _built_density(recs, geo, log=print):
    """A function (x, y) -> share of the ground covered by footprints within DENSITY_R m (a 10 m raster)."""
    import numpy as np
    from shapely.geometry import Polygon
    polys = []
    for r in recs:
        pts = _ring_xy(geo, r["ring"])
        if len(pts) >= 3:
            g = Polygon(pts)
            polys.append(g if g.is_valid else g.buffer(0))
    if not polys:
        return None
    xs = [c for g in polys for c in (g.bounds[0], g.bounds[2])]
    ys = [c for g in polys for c in (g.bounds[1], g.bounds[3])]
    cell = 10.0
    x0, y0 = min(xs) - DENSITY_R, min(ys) - DENSITY_R
    nx, ny = int((max(xs) - x0 + DENSITY_R) // cell) + 1, int((max(ys) - y0 + DENSITY_R) // cell) + 1
    grid = np.zeros((nx, ny))
    for g in polys:     # each footprint's area spread over the cells its bounds touch
        b = g.bounds
        i0, i1 = int((b[0] - x0) // cell), int((b[2] - x0) // cell)
        j0, j1 = int((b[1] - y0) // cell), int((b[3] - y0) // cell)
        grid[i0:i1 + 1, j0:j1 + 1] += g.area / ((i1 - i0 + 1) * (j1 - j0 + 1))
    k = int(DENSITY_R // cell)
    area = (2 * k + 1) ** 2 * cell * cell

    def share(x, y):
        i, j = int((x - x0) // cell), int((y - y0) // cell)
        return float(min(1.0, grid[max(0, i - k):i + k + 1, max(0, j - k):j + k + 1].sum() / area))
    log(f"scenery: unknown building heights scaled by the built share within {DENSITY_R:.0f} m "
        f"(0.6 below 15 %, 1.4 above 45 %)")
    return share


def building_records(mc, rdir, geo, dem, base, size_class=None, log=print):
    """Footprints in CARLA coordinates with height, kind and source: national data (3DBAG, BD TOPO, NYC,
    PLATEAU) > Overture > OSM."""
    from shapely.geometry import Polygon
    from . import realworld as rw
    bbox = mc["bbox"]
    src_used = []
    national, nat_src = [], None
    if mc.get("national_buildings", True):
        for name, fetch in (("3dbag", rw.threedbag_buildings), ("bdtopo", rw.bdtopo_buildings),
                            ("nyc", rw.nyc_buildings), ("plateau", rw.plateau_buildings)):
            try:
                national = fetch(bbox, rdir / f"{name}.json")
            except Exception as err:  # noqa: BLE001 - a national service down: Overture/OSM heights instead
                log(f"{name} failed ({err})")
                national = []
            if national:
                nat_src = name
                break
    ovt = rw.overture_buildings(bbox, rdir / "overture_buildings.json") if mc.get("overture", True) else None
    recs = []
    if national:
        src_used.append(nat_src)
        for b in national:
            recs.append({"ring": b["ring"], "h": b["height"], "cls": b.get("cls"), "src": nat_src,
                         "roof": _roof(b.get("roof"))})
        if ovt:     # kinds from Overture (OSM tags) by centroid, where the national data has none
            from shapely.strtree import STRtree
            polys = [Polygon(o["ring"]) for o in ovt]
            tree = STRtree(polys)
            for r in recs:
                if r["cls"]:
                    continue
                c = Polygon(r["ring"]).centroid
                for i in tree.query(c):
                    if polys[i].contains(c):
                        r["cls"] = ovt[i]["cls"]
                        break
            src_used.append("overture")
    elif ovt:
        src_used.append("overture")
        for o in ovt:
            h = o["height"] or ((o["floors"] * 3.2 + 1.5) if o["floors"] else None)
            recs.append({"ring": o["ring"], "h": h, "cls": o["cls"], "src": (o["src"] or "overture")})
    else:
        src_used.append("osm")
        data = rw.osm_buildings(bbox, rdir / "osm_buildings.json")
        for el in data.get("elements", []):
            geom, tags = el.get("geometry"), el.get("tags", {})
            if not geom or len(geom) < 3:
                continue
            h = _number(tags.get("height"))
            if h is None and _number(tags.get("building:levels")) is not None:
                h = 3.2 * _number(tags.get("building:levels")) + 1.5
            if rw.open_structure(tags):
                continue
            recs.append({"ring": [[g["lon"], g["lat"]] for g in geom], "h": h, "cls": tags.get("building"),
                         "src": "osm", "roof": _roof(tags.get("roof:shape"))})
    recs = _without_open_towers(recs, bbox, rdir, log)
    near_h = None
    if (mc.get("scenery") or {}).get("height_from_neighbours", False):     # the realism pilot's round 1 candidate
        near_h = _neighbour_heights(recs, geo, log)
    dens = None
    if (mc.get("scenery") or {}).get("height_by_density", False):          # the realism pilot's round 11 candidate
        dens = _built_density(recs, geo, log)
    out = []
    for r in recs:
        pts = _ring_xy(geo, r["ring"])
        if len(pts) < 3:
            continue
        poly = Polygon(pts)
        if not poly.is_valid:
            poly = poly.buffer(0)
        if poly.is_empty or poly.area < 12:
            continue
        kinds = KIND_OF.get(r["cls"] or "", None)
        h = r["h"]
        if (h is None or h <= 1.0) and near_h is not None:   # the street's own heights where some are known
            h = near_h(poly.centroid.x, poly.centroid.y)
        if h is None or h <= 1.0:
            k = kinds[0] if kinds else None
            h = DEFAULT_HEIGHT[k]
            if k is None:    # unknown use: by footprint size
                h = 4.0 if poly.area < 50 else 7.5 if poly.area < 160 else 11.0
            if size_class == "large" and h >= 10:
                h *= 1.5
            if dens is not None:        # unknown height: low where the town is sparse, taller in dense blocks
                h *= density_factor(dens(poly.centroid.x, poly.centroid.y))
        lat = sum(p[1] for p in r["ring"]) / len(r["ring"])
        lon = sum(p[0] for p in r["ring"]) / len(r["ring"])
        zs = [dem.sample(p[1], p[0]) - base for p in r["ring"]] if dem is not None else [0.0]
        out.append({"poly": poly, "h": round(float(h), 1), "cls": r["cls"], "kinds": kinds, "src": r["src"],
                    "z": round(float(min(zs)), 2), "lat": lat, "lon": lon, "roof": r.get("roof")})
    return out, src_used


DEM_LEVEL_TOL_M = 1.0    # median |terrain model - road| above which a baked level's ground is not that terrain model


def dem_fits_level(dem, base, geo, cmap, log=print, step=25.0, tol=DEM_LEVEL_TOL_M):
    """Whether the map's terrain model is the baked level's ground: the median difference to the level's own road
    heights (its OpenDRIVE) at most `tol`. A Dutch twin's level is built on AHN, as is its terrain model (TU/e campus:
    0.1 m); a twin elsewhere may stand on another terrain than the global one the map build fetched (Salamanca: its
    scenery planned 4-30 m above or below the level's plaza, and snap_scenery leaves moves over 4 m alone)."""
    import numpy as np
    d = []
    for wp in cmap.generate_waypoints(step):
        loc = wp.transform.location
        lat, lon = geo.to_latlon(loc.x, loc.y)
        z = dem.sample(lat, lon)
        if z is not None and np.isfinite(z):
            d.append(abs(z - base - loc.z))
    if not d:
        return True
    med = float(np.median(d))
    ok = med <= tol
    log(f"scenery: terrain model vs the level's roads: median {med:.2f} m over {len(d)} points -> "
        f"{'terrain model' if ok else 'the roads heights (the terrain model is not this level)'}")
    return ok


def corner_plane(h, x, y, T):
    """(top at the centre, dz/dx, dz/dy) of a ground square of side T at (x, y) from the heights h(x, y) at its four
    corners: their mean and mean slopes (the least-squares plane). Squares that share corners then meet along their
    edges up to the corners' twist; a plane from each square's own centre and edge midpoints (before 2026-12-12) met
    its neighbours with steps and wedge-shaped gaps through which the slab under the map showed ("holes in the
    ground with another layer under", eindhoven_rush_hour)."""
    h2 = T / 2
    a, b, c, d = h(x - h2, y - h2), h(x + h2, y - h2), h(x - h2, y + h2), h(x + h2, y + h2)
    return (a + b + c + d) / 4.0, ((b + d) - (a + c)) / (2.0 * T), ((c + d) - (a + b)) / (2.0 * T)


def road_floor(px, py, pts, reach, clear=ROAD_CLEAR_M, grade=CORNER_GRADE):
    """The highest the ground may lie at (px, py) for the road points pts (n, 3) near it: ``clear`` under each
    within ``reach`` m (a corner of any square the point lies in), rising at ``grade`` beyond; inf when none."""
    if pts is None or not len(pts):
        return math.inf
    d = np.hypot(pts[:, 0] - px, pts[:, 1] - py)
    return float(np.min(pts[:, 2] - clear + grade * np.maximum(d - reach, 0.0)))


def tree_spot(x, y, free):
    """Where a mapped tree can stand: its own spot, or the nearest free one within TREE_NUDGE_STEPS (the map's lanes
    are wider than the street where they come from lane counts: 281 of Eindhoven's register trees fell on a driving
    lane of the twin), off the bank (TREE_WATER_M) where there is room, else on it: a real tree on a narrow quay is
    not left out for its roots. None: no spot. free(x, y, bank): whether a trunk can stand there."""
    for bank in (True, False):
        if free(x, y, bank):
            return x, y
        for r in TREE_NUDGE_STEPS:
            for k in range(8):
                a = k * math.pi / 4
                if free(x + r * math.cos(a), y + r * math.sin(a), bank):
                    return x + r * math.cos(a), y + r * math.sin(a)
    return None


def bank_zone(water_u, r=TREE_WATER_M):
    """The water and the bank r m round it (prepared, for contains()): no tree trunk stands in it. None: no water."""
    if water_u is None or water_u.is_empty:
        return None
    from shapely.prepared import prep
    return prep(water_u.buffer(r))


def build(mdir, cfg, geo, dem=None, base=0.0, cmap=None, log=print, server_major=None):
    """Write scenery.json (placements) and buildings.json (footprints for the viewer) for a built map."""
    import carla
    from shapely.geometry import LineString, Point, Polygon, box
    from shapely.ops import unary_union
    from shapely.strtree import STRtree
    from . import realworld as rw
    from . import season

    mc = cfg["map"]
    sc = mc.get("scenery") or {}
    rdir = mdir / "real"
    version = catalog_version(sc.get("catalog", "auto"), server_major)
    if version is None:
        raise ValueError(f"no mesh catalogue for CARLA {server_major}.x in {DATA} (tools/mesh_catalog.py makes one)")
    cat = Catalog(version)
    ms = cat.m
    if cmap is None:
        cmap = carla.Map(mc["name"], (mdir / "map.xodr").read_text(encoding="utf-8"))
    lat0 = (mc["bbox"][0] + mc["bbox"][2]) / 2
    # the place's winter decides palms, umbrella pines and tropical trees (treeclimate.py)
    _CLIMATE[0] = treeclimate.for_place(lat0, (mc["bbox"][1] + mc["bbox"][3]) / 2, mdir / "real" / "climate.json")
    log(f"trees: coldest month {_CLIMATE[0].coldest_c} C ({_CLIMATE[0].source}): palms "
        f"{'yes' if _CLIMATE[0].palms else 'no'}, umbrella pines {'yes' if _CLIMATE[0].stone_pines else 'no'}")

    if dem is not None and mc.get("carla_level") and not dem_fits_level(dem, base, geo, cmap, log=log):
        dem = None      # the terrain model is not the level's ground: the level's own road heights instead
    if dem is not None:
        def ground(x, y):
            lat, lon = geo.to_latlon(x, y)
            return dem.sample(lat, lon) - base
    elif mc.get("carla_level"):     # a baked level without a (matching) terrain model: its nearest road's height
        def ground(x, y):
            wp = nearest_waypoint(cmap, x, y)
            return wp.transform.location.z if wp is not None else 0.0
    else:
        def ground(x, y):
            return 0.0

    # a baked level's OpenDRIVE has its real, full-width pavements as sidewalk lanes: street trees, lamps and
    # furniture stand on them (on OSM maps a sidewalk lane is only the walking strip)
    # on a generated map a junction is paved all over (no islands): nothing stands in it (placement.py)
    from . import placement
    pl = Placer(cat, cmap, ground, carla, sidewalks_free=bool(mc.get("carla_level")),
                lanes=lane_types(mdir / "map.xodr"),
                junctions=None if mc.get("carla_level") else placement.JunctionAreas.of_map(cmap, carla, log=log))
    lt_ = carla.LaneType
    pl.lane_points = placement.LanePoints.of_map(cmap, {lt_.Driving, lt_.Parking, lt_.Bidirectional, lt_.Biking} | (
        set() if mc.get("carla_level") else {lt_.Sidewalk}))
    rng = random.Random(42)
    sources = {"osm"}

    # buildings
    blds, bsrc = building_records(mc, rdir, geo, dem, base, (cfg.get("city") or {}).get("size"), log)
    sources.update(bsrc)
    (mdir / "buildings.json").write_text(json.dumps(
        [{"h": b["h"], "z": b["z"], "k": b["cls"], "s": b["src"],
          "p": [[round(x, 2), round(y, 2)] for x, y in b["poly"].exterior.coords]} for b in blds],
        separators=(",", ":")))
    occupied = [b["poly"] for b in blds]
    if sc.get("buildings", True):
        for bi, b in enumerate(blds):
            for ri, rect in enumerate(split_footprint(b["poly"])):
                if rect[2] < 3.0 or rect[3] < 2.5:
                    continue
                fit = fit_building(cat, rect, b["h"], b["kinds"], (bi, ri), b.get("roof"))
                if fit is None:
                    continue
                mesh, n, s, turn = fit
                cx, cy, l, w, yaw = rect
                r = math.radians(yaw)
                L, W, H = cat.size(mesh)
                if turn:
                    L, W = W, L
                for k in range(n):
                    off = (k + 0.5) * l / n - l / 2
                    px, py = cx + off * math.cos(r), cy + off * math.sin(r)
                    ss = s
                    for _ in range(3):
                        if pl.footprint_clear(px, py, ss * L, ss * W, yaw, b["z"]):
                            break
                        ss *= 0.85
                    else:
                        pl.counts["building_dropped"] += 1
                        continue
                    # tall buildings stay loaded all trial (the skyline); others stream with their cell
                    it = pl.add("landmark" if b["h"] > 40 else "building", mesh, px, py, yaw + turn, ss, sink=0.3,
                                z=b["z"], anchor="ground" if ms.GROUND_PIVOT else "bottom",
                                base=(px, py, b["z"], ss * L, ss * W, yaw), prov=provenance.building(b.get("src")))
                    for extra in ms.COMPANIONS.get(mesh, ()):
                        if extra in cat:
                            pl.companion(it, extra)
        log(f"scenery: {pl.counts['building'] + pl.counts['landmark']} building meshes for {len(blds)} footprints ({'+'.join(bsrc)})")

    # OSM features
    try:
        osm = rw.osm_scenery(mc["bbox"], rdir / "osm_scenery.json")
    except Exception as err:  # noqa: BLE001 - Overpass down: the buildings above still count (Sydney and Ushuaia,
        # 2026-12-22: the whole scenery, buildings included, was lost); nothing cached, so a rebuild fetches them
        log(f"scenery: OSM trees, green areas and street furniture not fetched ({type(err).__name__}: {err}); "
            f"buildings kept; redo with --scenery when Overpass answers")
        osm = {}
    els = osm.get("elements", [])
    # the city's own tree and street-light registers (fuller than OSM where they exist): they replace OSM's
    # trees within 3 m of one of theirs, and all OSM and guessed lamps
    muni = rw.municipal_scenery(mc["bbox"], rdir / "municipal.json") if sc.get("municipal", True) else {}
    m_els = muni.get("elements", [])
    for el in els:
        el.setdefault("_src", "osm")
    for el in m_els:
        el.setdefault("_src", "municipal")
    # opt-in (map.scenery.tree_registers): the cities' full tree registers (treeregisters.py) instead of
    # MUNICIPAL's trees, with the register rules below (README, "Tree registers": off by default since r77t-r77w)
    registers = sc.get("tree_registers") is True
    if registers:
        reg = treeregisters.cached(mc["bbox"], rdir / "tree_registers.json", log=log)
        r_els = [dict(e, _src=e.get("_src") or "municipal") for e in reg.get("elements", [])
                 if e["tags"].get("natural") == "tree"]
        if r_els:
            m_els = [e for e in m_els if e["tags"].get("natural") != "tree"] + r_els
            sources.update(reg["sources"])
    m_trees = [e for e in m_els if e["tags"].get("natural") == "tree"]
    m_lamps = any(e["tags"].get("highway") == "street_lamp" for e in m_els)
    reg_trees = None        # the register's trees (RegisterTrees), for the rows and fill below (opt-in)
    if m_trees and not registers:
        tpts = [Point(geo.to_carla(e["lat"], e["lon"])) for e in m_trees]
        ttree = STRtree(tpts)

        def dup(el):
            p = Point(geo.to_carla(el["lat"], el["lon"]))
            return any(tpts[i].distance(p) < 3.0 for i in ttree.query(p.buffer(3.0)))
        els = [el for el in els if not (el["type"] == "node" and el.get("tags", {}).get("natural") == "tree"
                                        and dup(el))]
    elif m_trees:
        # an OSM tree is the register's tree when one stands within REGISTER_SAME_M, or within REGISTER_NEAR_M with
        # the same genus or a genus either does not give (treeregisters.py; the twin of Eindhoven: 59 OSM trees 3-6
        # m from a register tree, all but one without a genus)
        reg_trees = RegisterTrees([(geo.to_carla(e["lat"], e["lon"]), e["tags"].get("genus")) for e in m_trees])
        n0 = len(els)
        els = [el for el in els if not (el["type"] == "node" and el.get("tags", {}).get("natural") == "tree"
                                        and reg_trees.same(geo.to_carla(el["lat"], el["lon"]),
                                                           el.get("tags", {}).get("genus")
                                                           or el.get("tags", {}).get("species")))]
        pl.counts["tree_osm_in_register"] = n0 - len(els)
    if m_lamps:
        els = [el for el in els if el.get("tags", {}).get("highway") != "street_lamp"]
    # the register's benches and bins (Eindhoven) replace OSM's within 4 m (streetlook.py dresses them by model)
    m_furn = {k: [Point(geo.to_carla(e["lat"], e["lon"])) for e in m_els if e["tags"].get("amenity") == k]
              for k in ("bench", "waste_basket")}
    m_furn = {k: (STRtree(v), v) for k, v in m_furn.items() if v}
    if m_furn:
        def furn_dup(el):
            k = el.get("tags", {}).get("amenity")
            if el["type"] != "node" or k not in m_furn:
                return False
            tree_, pts_ = m_furn[k]
            p = Point(geo.to_carla(el["lat"], el["lon"]))
            return any(pts_[i].distance(p) < 4.0 for i in tree_.query(p.buffer(4.0)))
        els = [el for el in els if not furn_dup(el)]
    els = els + m_els
    for src in muni.get("sources", []):
        sources.add(src)
    # the Dutch BGT (bgt.py): what covers the ground beside the roads, and the municipalities' street furniture
    surf, bgt_data = None, _bgt(mc, sc, rdir, log)
    if bgt_data:
        from . import bgt
        n_osm = len(els)
        els, st = bgt.merge(els, bgt_data, geo, skip_lamps=m_lamps, skip_trees=bool(m_trees),
                            skip_kinds=tuple(f"amenity={k}" for k in m_furn))
        surf = bgt.Surfaces(bgt_data, geo)
        sources.add("bgt")
        pl.counts["bgt_surfaces"], pl.counts["bgt_objects"] = len(surf), st["bgt_objects"]
        pl.counts["bgt_added"], pl.counts["bgt_replaced"] = sum(st["added"].values()), sum(st["replaced"].values())
        log(f"scenery: BGT {len(surf)} ground surfaces; {st['bgt_objects']} plus objects -> "
            f"{pl.counts['bgt_added']} added ({', '.join(f'{k} {v}' for k, v in sorted(st['added'].items()))}), "
            f"replacing {pl.counts['bgt_replaced']} of {n_osm} OSM/register features "
            f"({', '.join(f'{k} {v}' for k, v in sorted(st['replaced'].items()))}); "
            f"{st['skipped_register']} left to the city's register")
    green, water, tunnels = [], [], []
    for el in els:
        t = el.get("tags", {})
        geom = el.get("geometry")
        if el["type"] == "relation":
            parts = [m.get("geometry") for m in el.get("members", []) if m.get("role") == "outer" and m.get("geometry")]
        elif geom:
            parts = [geom]
        else:
            continue
        for g in parts:
            if len(g) < 4 or g[0] != g[-1] and el["type"] != "relation":
                continue
            try:
                poly = Polygon(_ring_xy(geo, [[p["lon"], p["lat"]] for p in g]))
            except ValueError:
                continue
            if not poly.is_valid:
                poly = poly.buffer(0)
            if poly.is_empty:
                continue
            nat, lu, le = t.get("natural"), t.get("landuse"), t.get("leisure")
            if nat == "water" or lu in ("basin", "reservoir") or t.get("waterway") == "riverbank":
                water.append(poly)
            elif nat in GREEN_NATURAL or lu in GREEN_LANDUSE or le in GREEN_LEISURE:
                green.append((poly, nat or lu or le))
    port_sea, port_sea_level = port_tile_water(sc, mc, geo, Polygon, log)
    water += port_sea
    port_sea = unary_union(port_sea) if port_sea else None
    if surf is not None and surf.wood:     # BGT woods and shrubs that OSM does not map: planted like OSM's
        osm_green = unary_union([g for g, _ in green]) if green else None
        for poly, kind in surf.wood:
            extra = poly.difference(osm_green) if osm_green is not None else poly
            green += [(g, kind) for g in getattr(extra, "geoms", [extra]) if g.geom_type == "Polygon"]
    water_u = unary_union(water) if water else None
    water_near = bank_zone(water_u)      # trees keep off the banks
    green_u = unary_union([g for g, _ in green]) if green else None
    occ_tree = STRtree(occupied) if occupied else None

    def inside_building(x, y):
        if occ_tree is None:
            return False
        p = Point(x, y)
        return any(occupied[i].contains(p) for i in occ_tree.query(p))

    def free(x, y, r=0.6, masks=None, bank=False):
        if pl.on_lane(x, y, ground(x, y), masks) or inside_building(x, y):
            return False
        if water_u is not None and (water_near if bank and water_near is not None else water_u).contains(Point(x, y)):
            return False
        return all(not pl.on_lane(x + dx, y + dy, 0.0, masks) for dx, dy in ((r, 0), (-r, 0), (0, r), (0, -r)))

    def spot_of_tree(x, y):
        got = tree_spot(x, y, lambda a, b, bank: free(a, b, 0.4, pl.tree_masks, bank=bank))
        if got is not None and got != (x, y):
            pl.counts["tree_moved"] += 1
        return got

    def furniture_spot(x, y):
        """Where a mapped bench, bin or flagpole can stand: its own spot, or the nearest free one within
        FURNITURE_NUDGE_STEPS (the twin's path lanes are wider than the paths: 11 of the TU/e campus's 64 OSM bins fell
        on one and were left out at 1.5 m, 4 still at 1.5 m), else None."""
        if free(x, y, 0.2):
            return x, y
        for r in FURNITURE_NUDGE_STEPS:
            for k in range(8):
                a = k * math.pi / 4
                if free(x + r * math.cos(a), y + r * math.sin(a), 0.2):
                    pl.counts["furniture_moved"] += 1
                    return x + r * math.cos(a), y + r * math.sin(a)
        pl.counts["furniture_no_spot"] += 1
        return None

    tree_pts = []
    can = None   # Meta/WRI 1 m canopy heights: the size of trees whose height OSM does not give (canopy.py)
    if sc.get("trees", True) and sc.get("canopy", True):
        from . import canopy as canopy_mod
        can = canopy_mod.canopy(mc["bbox"], rdir / "canopy.npz")
        if can is not None and can.z.size:
            sources.add("canopy")

    def canopy_h(x, y):
        """A tree's height at a CARLA position from the canopy map, or None where it sees no tree."""
        h = can.tree_height(*geo.to_latlon(x, y)) if can is not None else None
        if h is not None:
            pl.counts["tree_canopy"] += 1
        return h

    if sc.get("trees", True):
        picker = TreePicker(cat)
        for el in els:
            t = el.get("tags", {})
            if el["type"] == "node" and t.get("natural") == "tree":
                spot = spot_of_tree(*geo.to_carla(el["lat"], el["lon"]))
                if spot is None:
                    pl.counts["tree_dropped"] += 1
                    continue
                x, y = spot
                # measured height and crown where the register or OSM gives them, else from the genus's form
                # (height from trunk or age, crown from height: treeregisters.size), else the canopy map's height
                if registers:
                    h, crown, _how = treeregisters.size(t)
                    h = h or canopy_h(x, y)
                    if crown is None and h and el.get("_src", "osm") != "osm":
                        crown = treeregisters.crown_from_height(t.get("genus"), h)
                else:
                    h, crown = _number(t.get("height")) or canopy_h(x, y), None
                fam = _tree_family(t, el["lat"], ms.GENUS)
                vary = MEASURED_VARY if _number(t.get("height")) else GUESSED_VARY
                mesh, s = picker.pick(fam, h, el["id"], x, y, vary, crown)
                pl.add("tree", mesh, x, y, _h(el["id"]) % 360, s, sink=0.1, prov=provenance.element(el))
                season.record(pl, cat, t, fam, mesh, s, el["id"], x, y)
                tree_pts.append((x, y))
                pl.counts["tree_osm"] += 1
            elif el["type"] == "way" and t.get("natural") == "tree_row" and el.get("geometry"):
                line = LineString(_ring_xy(geo, [[p["lon"], p["lat"]] for p in el["geometry"]]))
                fam = _tree_family(t, lat0, ms.GENUS)
                if isinstance(fam, list):       # a row is one species and one size; its meshes and turns differ
                    fam = fam[_h((el["id"], 0), "fam") % len(fam)]
                for i, d in enumerate(np.arange(2.0, line.length, 8.0)):
                    p = line.interpolate(d)
                    if not free(p.x, p.y, 0.4):
                        continue
                    if reg_trees is not None and reg_trees.near(p.x, p.y, ROW_GAP_M):
                        pl.counts["tree_row_in_register"] += 1      # the row's tree is in the register
                        continue
                    mapped = _number(t.get("height"))
                    h = mapped or canopy_h(p.x, p.y) or _default_height((el["id"], 0))
                    mesh, s = picker.pick(fam, h, (el["id"], i), p.x, p.y, MEASURED_VARY if mapped else GUESSED_VARY)
                    pl.add("tree", mesh, p.x, p.y, _h(el["id"], i) % 360, s, sink=0.1,
                           prov=("inferred", "osm_tree_row"))
                    season.record(pl, cat, t, fam, mesh, s, (el["id"], i), p.x, p.y)
                    tree_pts.append((p.x, p.y))
                    pl.counts["tree_row"] += 1
        # parks, gardens and woods
        pts_tree = STRtree([Point(p) for p in tree_pts]) if tree_pts else None
        planted = 0
        for poly, kind in green:
            spacing = PLANT_SPACING.get(kind)
            if not spacing or poly.area < 200:
                continue
            if reg_trees is not None and reg_trees.plants(poly, spacing):
                pl.counts["fill_left_to_register"] += 1     # the register lists this park's trees: no guessed ones
                continue
            x0, y0, x1, y1 = poly.bounds
            fam = _tree_family({}, lat0, ms.GENUS)
            for gx in np.arange(x0 + spacing / 2, x1, spacing):
                for gy in np.arange(y0 + spacing / 2, y1, spacing):
                    x = gx + rng.uniform(-0.35, 0.35) * spacing
                    y = gy + rng.uniform(-0.35, 0.35) * spacing
                    p = Point(x, y)
                    if not poly.contains(p) or not free(x, y, 1.0):
                        continue
                    if pts_tree is not None and any(Point(tree_pts[i]).distance(p) < 4.0
                                                   for i in pts_tree.query(p.buffer(4.0))):
                        continue
                    if kind == "scrub" or (kind in ("park", "garden") and rng.random() < 0.25):
                        mesh = ms.BUSHES[_h(x, y) % len(ms.BUSHES)]
                        if mesh in cat:
                            pl.add("bush", mesh, x, y, rng.uniform(0, 360), rng.uniform(0.7, 1.2),
                                   prov=("generated", f"fill_{kind}"))
                        continue
                    mesh, s = picker.pick(fam, canopy_h(x, y), (round(x), round(y)), x, y, GUESSED_VARY)
                    pl.add("tree", mesh, x, y, rng.uniform(0, 360), s, sink=0.1, prov=("generated", f"fill_{kind}"))
                    season.record(pl, cat, {}, fam, mesh, s, (round(x), round(y)), x, y)
                    planted += 1
        pl.counts["tree_planted"] = planted
        if can is not None and can.z.size and sc.get("canopy_trees", True):
            # trees nobody maps (gardens, courtyards, private ground): one at each crown of the canopy map with no
            # tree within canopy_tree_gap_m (canopy.py)
            from . import canopy as canopy_mod
            gap = float(sc.get("canopy_tree_gap_m", CANOPY_GAP_M))
            # clearance of a crown-filling tree from the lanes (pavements included where they are lanes): the canopy
            # map is a few metres off and dated, and its trees on the pavement read as trees where the photo has none
            clear = float(sc.get("canopy_tree_clear_m", 0.6))
            near = _PointHash(gap, [(it[1], it[2]) for it in pl.items if it[6] == "tree"])
            cover0 = canopy_cover(can, mc["bbox"], geo, near, inside_building)
            added = 0
            for lat, lon, c in canopy_mod.crowns(can, mc["bbox"]):
                x, y = geo.to_carla(lat, lon)
                if near.any_within(x, y, gap) or not free(x, y, clear, pl.tree_masks, bank=True):
                    continue
                h = min(canopy_mod.MAX_M, canopy_mod.CALIBRATION[0] + canopy_mod.CALIBRATION[1] * c)
                fam = canopy_family(h, lat0)
                key = (round(x), round(y), "canopy")
                mesh, s_ = picker.pick(fam, h, key, x, y, GUESSED_VARY)
                pl.add("tree", mesh, x, y, _h(key) % 360, s_, sink=0.1, prov=("inferred", "canopy_map"))
                season.record(pl, cat, {}, fam, mesh, s_, key, x, y)
                near.add(x, y)
                added += 1
            pl.counts["tree_canopy_planted"] = added
            cover1 = canopy_cover(can, mc["bbox"], geo, near, inside_building)
            if cover0 is not None:
                pl.counts["canopy_cover_pct_before"], pl.counts["canopy_cover_pct"] = cover0, cover1
            log(f"scenery: {added} trees where the canopy map sees a crown and nothing is mapped (no tree within "
                f"{gap:.0f} m)" + (f"; canopy over 3 m outside buildings with a tree within 5 m: {cover0} % -> "
                                    f"{cover1} %" if cover0 is not None else ""))
        log(f"scenery: {pl.counts['tree']} trees ({pl.counts['tree_osm']} street trees (OSM and registers), "
            f"{pl.counts['tree_row']} in rows, {planted} planted in parks and woods), {pl.counts['bush']} bushes"
            + (f"; {pl.counts['tree_canopy']} sized by the canopy height map" if can is not None else "")
            + f"; {pl.counts['tree_moved']} mapped trees moved off a lane, {pl.counts['tree_dropped']} left out")

    # the country (placement.sign_fits for signs CARLA has only in another country's design; streetlook.py's
    # regional props)
    try:
        from . import crowdpeds
        iso3 = crowdpeds.locate(cfg, mc["bbox"], rdir / "crowdpeds_country.json")[0]
    except Exception:  # noqa: BLE001 - unknown: CARLA's give-way plate (US YIELD) is left out, CARLA's props
        iso3 = None
    from . import streetlook
    look = streetlook.Chooser(cat, iso3, mc["bbox"], sc.get("street_props", "auto") not in (False, "off", None))

    # street furniture and lamps
    if sc.get("furniture", True):
        def road_yaw(x, y):
            wp = nearest_waypoint(cmap, x, y)
            if wp is None:
                return 0.0, None
            loc = wp.transform.location
            return wp.transform.rotation.yaw, math.degrees(math.atan2(loc.y - y, loc.x - x))

        lamps = 0
        lamp_at = {}        # 2 m cells -> lamps placed: a lamp mapped twice (two lights of one mast) stands once

        def lamp_twin(x, y):
            return any(math.hypot(x - a, y - b) < LAMP_MIN_M for i in (-1, 0, 1) for j in (-1, 0, 1)
                       for a, b in lamp_at.get((int(x // 2) + i, int(y // 2) + j), ()))
        for el in els:
            if el["type"] != "node":
                continue
            t = el.get("tags", {})
            x, y = geo.to_carla(el["lat"], el["lon"])
            if t.get("highway") == "street_lamp":
                spec = nightlights.lamp_spec(t)
                if spec["mount"] != "pole":     # on a wall, under a canopy, on a wire, in the paving: no pole
                    pl.counts["lamp_not_pole"] += 1
                    continue
                if not free(x, y, 0.3):
                    continue
                if lamp_twin(x, y):
                    pl.counts["lamp_twin"] += 1
                    continue
                lamp_at.setdefault((int(x // 2), int(y // 2)), []).append((x, y))
                _, towards = road_yaw(x, y)
                wp = nearest_waypoint(cmap, x, y)
                # in plan: a distance to a point at z = 0 put every lamp of a twin far above sea level (Salamanca,
                # about 790 m) more than 9 m from its road, so all of them got the park mast
                far = wp is None or math.hypot(wp.transform.location.x - x, wp.transform.location.y - y) > 9
                far = far or (_number(t.get("height")) or 99) <= 4.5      # a low mast (register): a park lamp
                own = look.street_lamp(t, not far)     # the region's mast for the register's type (streetlook.py)
                stock, syaw = ms.PARK_LAMP if far else ms.LAMP, 0.0 if far or towards is None else towards + ms.LAMP_YAW
                if own:
                    item = pl.add("lamp", own[0], x, y, (towards or 0.0) if own[2] else _h(el["id"]) % 360, own[1],
                                  prov=provenance.element(el))
                    pl.lamp_specs.append((item, spec))      # lit as itself (its blueprint, ue_lamp_lights.py)
                    # else at night CARLA's lamp with its light stands in for it
                    item = streetlook.night_stand_in(pl, cat, item, stock, x, y, syaw) or item
                else:
                    item = pl.add("lamp", stock, x, y, syaw, 1.0, prov=provenance.element(el))
                pl.lamp_specs.append((item, spec))      # its colour and flux for CARLA 1.0's lights
                lamps += 1
                continue
            meshes = None
            if t.get("highway") == "bus_stop" or (t.get("public_transport") == "platform" and t.get("bus") == "yes"):
                meshes = ms.SHELTER if t.get("shelter", "yes" if t.get("highway") != "bus_stop" else "no") \
                    in ("yes", "true") else None
            for (k, v), fm in ms.FURNITURE.items():
                if t.get(k) == v:
                    own = look.furniture(k, v, t, el["id"], (el["lat"], el["lon"]))
                    meshes = [own] if own else fm
            if not meshes:
                continue
            meshes = [m for m in meshes if m in cat]
            if not meshes:
                continue
            spot = furniture_spot(x, y)
            if spot is None:
                continue
            x, y = spot
            ryaw, towards = road_yaw(x, y)
            yaw = ryaw if towards is None else towards + 90.0     # backs to the buildings, parallel to the road
            if t.get("cc:row_yaw"):         # a BGT bike stand in a row: along its row (bgt.row_yaws)
                yaw = float(t["cc:row_yaw"])
            pl.add("furniture", meshes[_h(el["id"]) % len(meshes)], x, y, yaw, 1.0, prov=provenance.element(el))
        # lamps along the roads where OSM maps few
        lane_km = sum(1 for w in cmap.generate_waypoints(10.0) if w.lane_type == carla.LaneType.Driving) / 100.0
        if sc.get("guess_lamps", True) and lamps < 8 * lane_km and not m_lamps:
            spacing = 32.0
            done = 0
            seen = set()
            for wp in cmap.generate_waypoints(spacing):
                if wp.lane_type != carla.LaneType.Driving or wp.is_junction:
                    continue
                spot = kerb_lamp(wp, bool(mc.get("lefthand")), carla)
                if spot is None:
                    continue          # an inner lane: its outer lane gets the lamp
                edge, x, y, yaw = spot
                key = (edge.road_id, edge.section_id, edge.lane_id, round(edge.s / spacing))
                if key in seen:
                    continue
                seen.add(key)
                if not free(x, y, 0.3):
                    continue
                own = look.street_lamp({}, True)
                if own:
                    streetlook.night_stand_in(pl, cat, pl.add("lamp", own[0], x, y, yaw, own[1],
                                                              prov=("inferred", "lamp_spacing")), ms.LAMP, x, y,
                                              yaw + ms.LAMP_YAW)
                else:
                    pl.add("lamp", ms.LAMP, x, y, yaw + ms.LAMP_YAW, 1.0,   # arm over road
                           prov=("inferred", "lamp_spacing"))
                done += 1
            log(f"scenery: OSM maps {lamps} street lamps; {done} more along the roads")
        elif m_lamps:
            log(f"scenery: {lamps} street lamps from the city's register")
        if pl.counts["lamp_not_pole"]:
            log(f"scenery: {pl.counts['lamp_not_pole']} lamps left out that are not on a pole of their own (on "
                "walls, under canopies, on span wires, in the paving)")
        if pl.counts["lamp_twin"]:
            log(f"scenery: {pl.counts['lamp_twin']} lamps left out within {LAMP_MIN_M} m of another (mapped twice)")
        log(f"scenery: {pl.counts['furniture']} pieces of street furniture, {pl.counts['lamp']} lamps")

    # shared bikes and scooters where GBFS feeds put them (gbfs.py)
    if sc.get("shared", True):
        try:
            from . import gbfs
            if gbfs.add_to_scenery(pl, cfg, mdir, geo, cmap, log):
                sources.add("gbfs")
        except Exception as err:  # noqa: BLE001 - the scenery stands without them
            log(f"scenery: no shared bikes ({type(err).__name__}: {err})")

    # road signs
    ndw = None
    if sc.get("signs", True) and ms.POST in cat:
        import re
        lefthand = bool(mc.get("lefthand"))
        ndw, ndw_placed = _ndw(mc, sc, rdir, log), []
        if ndw:     # the national register's signs first; OSM's stop/give-way/speed signs near them are dropped
            from . import ndwsigns
            ndw_placed = ndwsigns.place(pl, cat, ndw, lambda s_: geo.to_carla(s_["lat"], s_["lon"]),
                                        ndwsigns.Roads(cmap, carla, lefthand), log, sc.get("ndw_faces", True))
            sources.add("ndw")
            c_ = pl.counts
            log(f"scenery: NDW register {len(ndw)} signs -> {c_['sign_ndw']} plates on {c_['sign_ndw_posts']} posts "
                f"({c_['sign_ndw_real']} CARLA's own sign, {c_['sign_ndw_face']} Dutch faces, "
                f"{c_['sign_ndw_generic']} blank plates of its shape); "
                f"{c_['sign_ndw_offroad']} of them on streets without a lane in the map; {c_['sign_ndw_skipped']} "
                f"without a mesh, {c_['sign_ndw_far']} far from the map's roads, {c_['sign_ndw_unplaced']} without "
                f"a free spot")
        speed_re = re.compile(r"(?:maxspeed|A1|274|B14|C43|R2-1|C14|R5|3\.29)\D{0,3}(\d{2,3})", re.I)
        for el in els:
            if el["type"] != "node":
                continue
            t = el.get("tags", {})
            sign, v = None, None
            ts = t.get("traffic_sign", "")
            # NL B7 / DE 206 / FR AB4 / US R1-1: stop; NL B6 / DE 205 / FR AB3 / US R1-2: give way
            if t.get("highway") == "stop" or re.search(r"stop|R1-1|:B7\b|:206\b|AB4|UA:2\.2\b", ts, re.I):
                sign = ms.STOP
            elif t.get("highway") == "give_way" or re.search(r"give_way|R1-2|:B6\b|:205\b|AB3|UA:2\.1\b", ts,
                                                             re.I):
                sign = ms.GIVE_WAY
            else:
                m = speed_re.search(ts) or (re.match(r"(\d{2,3})", t.get("maxspeed", "")) if ts else None)
                if m:
                    v = int(m.group(1))
                    sign = ms.SPEED.format(min(ms.SPEEDS, key=lambda s_: abs(s_ - v)))
            if sign is None or sign not in cat:
                continue
            kind_ = "stop" if sign == ms.STOP else "give_way" if sign == ms.GIVE_WAY else "speed"
            # CARLA 1.0 with the Dutch faces: the Vienna Convention's give-way triangle and speed roundel, the same
            # design in most countries, instead of CARLA's US plates (streetlook.osm_face)
            face = streetlook.osm_face(kind_, v, iso3, cat) if sc.get("ndw_faces", True) else None
            if face is None and not placement.sign_fits(kind_, iso3):
                pl.counts["sign_osm_wrong_country"] += 1
                continue
            x, y = geo.to_carla(el["lat"], el["lon"])
            if ndw_placed and ndwsigns.near_same(ndw_placed, x, y, ndwsigns.osm_kind(sign, ms)):
                pl.counts["sign_osm_replaced"] += 1
                continue
            if face:
                sign = face
            wp = nearest_waypoint(cmap, x, y, carla.LaneType.Driving)
            if wp is None or wp.transform.location.distance(carla.Location(x=x, y=y, z=wp.transform.location.z)) > 25:
                continue
            wp = placement.approach(wp)     # a sign mapped in a junction belongs at the kerb of the lane into it
            if t.get("direction") == "backward" or t.get("traffic_sign:direction") == "backward":
                other = left_lane(wp)
                while other is not None and other.lane_id * wp.lane_id > 0:
                    other = left_lane(other)
                if other is not None and other.lane_type == carla.LaneType.Driving:
                    wp = other
            edge = wp
            for _ in range(8):     # the outermost lane on the traffic side
                nxt = left_lane(edge) if lefthand else right_lane(edge)
                if nxt is None or nxt.lane_id * edge.lane_id < 0 or nxt.lane_type != carla.LaneType.Driving:
                    break
                edge = nxt
            tf = edge.transform
            side = tf.get_right_vector()
            k = (-1 if lefthand else 1) * (edge.lane_width / 2 + 0.8)
            px, py = tf.location.x + side.x * k, tf.location.y + side.y * k
            if pl.on_lane(px, py, tf.location.z):
                continue
            face = tf.rotation.yaw + 90.0     # plate face (+y) towards the oncoming traffic (checked in a render)
            gz = tf.location.z
            pl.add("sign", ms.POST, px, py, face, 1.0, z=gz)
            L, W, H = cat.size(sign)
            pl.add("sign", sign, px, py, face + ms.SIGN_YAW, 1.0,
                   z=gz + cat.size(ms.POST)[2] - H - 0.05, base=(px, py, gz))
            pl.counts["sign_osm"] += 1
            pl.counts["sign_osm_face"] += bool(face)
        if pl.counts["sign_osm_wrong_country"]:
            log(f"scenery: {pl.counts['sign_osm_wrong_country']} OSM stop/give-way signs left out: CARLA has them only "
                f"in another country's design ({iso3 or 'country unknown'})")
        log(f"scenery: {pl.counts['sign_osm']} road signs from OSM"
            + (f" ({pl.counts['sign_osm_face']} with the Vienna Convention face instead of CARLA's US plate)"
               if pl.counts["sign_osm_face"] else "")
            + (f"; {pl.counts['sign_osm_replaced']} left out near a register sign of the same kind" if ndw_placed
               else ""))

    # markings, red cycle lanes, road wear and rooftop clutter (streetlook.py; CARLA 1.0 with our content)
    try:
        streetlook.add_to_scenery(pl, cat, cmap, carla, geo, mc, sc, mdir, els, blds, look, log,
                                  ndw=ndw, bgt_data=bgt_data, free=free)
    except Exception as err:  # noqa: BLE001 - the scenery stands without them
        log(f"scenery: street look extras failed ({type(err).__name__}: {err})")
    if look.counts:
        log("scenery: regional props: " + ", ".join(f"{k} {v}" for k, v in sorted(look.counts.items())))

    # ground tiles: tilted to the terrain, and always below the road surface (which follows the terrain
    # model only at the road nodes) and below the pavements
    water_out = []          # the water bodies' outlines and levels (scenery.json "water": ships.py, the OpenDRIVE)
    if sc.get("ground", True):
        pts = [w.transform.location for w in cmap.generate_waypoints(40.0)]
        xs, ys = [p.x for p in pts], [p.y for p in pts]
        TILE = TILE_M
        if dem is not None:     # hilly maps: 20 m tiles, so the terraces between tiles stay low
            heights = [p.z for p in pts]
            if max(heights) - min(heights) > 40:
                TILE = TILE_M / 2
        ways = pathground.lane_points(mdir / "map.xodr", version=cat.version)     # every lane: cycle paths, bus lanes and footways too
        road = defaultdict(list)        # the driving lanes only (generate_waypoints): the corners' heights, the verges
        for wp in cmap.generate_waypoints(2.0):
            tf = wp.transform
            r = tf.get_right_vector()
            for k in (-0.5, 0.0, 0.5):
                x = tf.location.x + r.x * wp.lane_width * k
                y = tf.location.y + r.y * wp.lane_width * k
                road[(int(x // TILE), int(y // TILE))].append((x, y, tf.location.z))
        pad = 160.0
        gx0, gy0 = math.floor((min(xs) - pad) / TILE) * TILE, math.floor((min(ys) - pad) / TILE) * TILE
        gx1, gy1 = max(xs) + pad, max(ys) + pad
        tiles = lowered = deep = 0
        lowered_ways = [0]
        surface = placement.GroundSurface()
        # map.scenery.ground_meshes {kind: mesh}: another mesh for a ground kind (the realism pilot's candidates),
        # laid as a grid at about its own scale so that its pavers or tiles keep their size
        ground_over = dict(sc.get("ground_meshes") or {})
        # map.scenery.paving_everywhere: the paving squares (pavers at their own size) for open ground in every
        # region, not only the Netherlands (the realism pilot's round 32 candidate: render pavements read as road)
        paving_all = bool(sc.get("paving_everywhere", False))
        bgt_tiles, changed, split, kinds, moves = 0, 0, 0, defaultdict(int), defaultdict(int)
        water_polys = list(getattr(water_u, "geoms", [water_u])) if water_u is not None else []
        water_levels = {}
        if port_sea is not None and port_sea_level is not None:     # the sea and its harbours lie at the sea's level
            for k, poly in enumerate(water_polys):                   # (the terrain tiles under them are its bed)
                if poly.intersection(port_sea).area > 0.5 * poly.area:
                    water_levels[k] = port_sea_level - base

        def water_level(x, y):
            """The flat level of the water body under (x, y), or None: a low percentile (WATER_LEVEL_PCT) of the
            terrain inside it. Water lies flat: the terrain model over a river is its surface on the day it was
            flown, but tilting 40 m tiles to the slope next to a bank lifted them metres above it (Hoek van Holland:
            +1.3 m mid-channel over AHN's -0.4 m)."""
            p = Point(x, y)
            for k, poly in enumerate(water_polys):
                if poly.contains(p):
                    return body_level(k, x, y)
            return None

        def body_level(k, x, y):
            if k not in water_levels:
                poly = water_polys[k]
                x0, y0, x1, y1 = poly.bounds
                step = max(5.0, math.sqrt(poly.area / 400.0))
                zs = [ground(a, b) for a in np.arange(x0, x1, step) for b in np.arange(y0, y1, step)
                      if poly.contains(Point(a, b))]
                water_levels[k] = float(np.percentile(zs, WATER_LEVEL_PCT)) if zs else ground(x, y)
            return water_levels[k]

        def loose_water_level(x, y, T):
            """The level of a water tile outside OSM's water bodies (the BGT's water along their banks, ditches,
            ponds): the nearest body's level within WATER_NEAR_M, else the lowest terrain at the tile's corners and
            centre. Tilted to the terrain these stood up to 4.6 m over the river as slanted plates (Hoek van
            Holland, 24 tiles)."""
            p = Point(x, y)
            near = [(poly.distance(p), k) for k, poly in enumerate(water_polys)]
            near = [(d, k) for d, k in near if d <= WATER_NEAR_M]
            if near:
                return body_level(min(near)[1], x, y)
            h = T / 2
            return min(ground(x + a, y + b) for a, b in ((0, 0), (-h, -h), (-h, h), (h, -h), (h, h)))

        steep_sq = []       # lay_mesh()'s arguments of the grass on slopes
        land_sq = []        # [(x, y, T)] every ground square but water laid by lay()
        green_sq = []       # [(x, y, T, z, zx, zy, tilt)] the green ones (grass on the verges)
        road_np, corner_z = {}, {}

        def road_near(cx_, cy_):
            k = (int(cx_ // TILE), int(cy_ // TILE))
            if k not in road_np:
                q = [p for i in (-1, 0, 1) for j in (-1, 0, 1) for p in road.get((k[0] + i, k[1] + j), [])]
                road_np[k] = np.array(q, float).reshape(-1, 3)
            return road_np[k]

        def lattice_z(i, j):
            if (i, j) not in corner_z:
                cx_, cy_ = gx0 + i * TILE, gy0 + j * TILE
                # a road in a cutting or on a ramp then lies in a slope of ground squares, not in a pit of 10 m
                # squares with 3 m open walls (beside Eindhoven station)
                corner_z[(i, j)] = min(ground(cx_, cy_) - 0.05, road_floor(cx_, cy_, road_near(cx_, cy_), TILE))
            return corner_z[(i, j)]

        def sunk(cx_, cy_):
            """The ground at a square's corner: the terrain, under the roads near it, at the corners of the tile
            grid, and bilinear between them (a smaller square's corners lie on its bigger neighbour's edges), so
            every square shares its corners' heights with its neighbours whatever their sizes."""
            u, v = (cx_ - gx0) / TILE, (cy_ - gy0) / TILE
            i, j = math.floor(u + 1e-6), math.floor(v + 1e-6)
            fu, fv = u - i, v - j
            fu, fv = (0.0 if fu < 1e-6 else fu), (0.0 if fv < 1e-6 else fv)
            z00 = lattice_z(i, j)
            if fu == 0.0 and fv == 0.0:
                return z00
            z10 = lattice_z(i + 1, j) if fu else z00
            z01 = lattice_z(i, j + 1) if fv else z00
            z11 = lattice_z(i + 1, j + 1) if fu and fv else (z10 if fu else z01)
            return (z00 * (1 - fu) + z10 * fu) * (1 - fv) + (z01 * (1 - fu) + z11 * fu) * fv

        def lay(kind, x, y, T, level=None, top=None, keep=False, slope=None):
            """One square of ground: tilted to the terrain, under the road surface, covered by its mesh. A square
            that would have to sink more than LOWER_MAX under the terrain for a road crossing it is split in four
            (down to TILE_MIN): a whole 40 m tile lowered for one low road left pits beside the other roads on it,
            up to 1.4 m deep in Eindhoven, and everything standing in them. Its tilt comes from the heights at its
            corners (sunk: the terrain, under the roads near them), which its neighbours share, so squares meet
            without steps or wedge-shaped gaps (corner_plane)."""
            nonlocal lowered, deep
            if kind != "water":
                land_sq.append((x, y, T))       # the rubble flanks' rocks stay off these (place_port_structures)
            if kind == "water":     # flat (its level below when it has one)
                z, zx, zy = ground(x, y) - 0.05, 0.0, 0.0
            else:                   # the plane through its corners' heights (under the roads near them)
                z, zx, zy = corner_plane(sunk, x, y, T)
            if kind == "water" and level is not None:    # beyond the map's edge: given, a little under the map's own
                z, zx, zy = level - 0.03 + 0.5, 0.0, 0.0
            elif top is not None:       # land beyond the map's edge: the port tile's land plane (porttile.py)
                z, (zx, zy) = top - 0.05, (slope if slope is not None else (0.0, 0.0))
            elif kind == "water" and dem is not None:    # flat, at its water body's level (the tile's top)
                wl = water_level(x, y)
                if wl is None:
                    wl = loose_water_level(x, y, T)
                z, zx, zy = wl + 0.5, 0.0, 0.0
            key = (int(x // TILE), int(y // TILE))
            near = [q for i in (-1, 0, 1) for j in (-1, 0, 1) for q in road.get((key[0] + i, key[1] + j), [])
                    if abs(q[0] - x) <= T / 2 + 1 and abs(q[1] - y) <= T / 2 + 1]
            if near:
                gap = min(q[2] - (z + zx * (q[0] - x) + zy * (q[1] - y)) for q in near)
                if gap < ROAD_CLEAR_M:
                    if ROAD_CLEAR_M - gap > LOWER_MAX and T / 2 >= TILE_MIN:
                        deep += 1
                        for a in (-T / 4, T / 4):
                            for b in (-T / 4, T / 4):
                                lay(kind, x + a, y + b, T / 2)
                        return
                    z += gap - ROAD_CLEAR_M
                    lowered += 1
            # ... and under the cycle paths, bus lanes and footways, which `road` does not know (pathground.py)
            parts = [(x, y, T, z)] if kind == "water" or keep else pathground.under(x, y, T, z, zx, zy, ways)
            lowered_ways[0] += len(parts) > 1 or parts[0][3] < z
            for x, y, T, z in parts:
                lay_square(kind, x, y, T, z, zx, zy, keep)

        def lay_square(kind, x, y, T, z, zx, zy, keep):
            """The square's mesh, its plane and, when green, its place for grass."""
            i, j = int(x // TILE), int(y // TILE)
            if kind == "open" and surf is None and unpaved(math.hypot(zx, zy), any(
                    (i + a, j + b) in road for a in (-1, 0, 1) for b in (-1, 0, 1))):
                kind = "green"      # nothing says this hillside is paved
            tilt = steep_square(zx, zy)[0]
            mesh = (ground_over.get(kind) if ground_over.get(kind) in cat else None) or \
                streetlook.ground_mesh(kind, T, cat, "NL" if paving_all else look.region) or \
                ms.GROUND_MESH.get(kind, ms.PAVING)
            if mesh not in cat:
                mesh, kind = ms.PAVING, "open"
            dz = {"water": -0.5, "open": -0.02}.get(kind, 0.0)
            surface.add(x, y, T, z + dz, zx, zy)
            if kind == "green" and not keep:        # grass blades on the verges (streetlook.grass_mats)
                green_sq.append((x, y, T, z + dz, zx, zy, tilt))
            kinds[kind] += 1
            if mesh == NOTCHED and math.hypot(zx, zy) > REACH_SLOPE:
                steep_sq.append((kind, mesh, x, y, T, z, dz, zx, zy, keep))     # laid when its neighbours are known
            else:
                lay_mesh(kind, mesh, x, y, T, z, dz, zx, zy, keep)

        def lay_mesh(kind, mesh, x, y, T, z, dz, zx, zy, keep, up=None, reach=(0.0, 0.0)):
            """The meshes of one square of ground."""
            cover = tile_grid if mesh == ground_over.get(kind) and sc.get("ground_grid", True) else tile_cover
            if mesh == NOTCHED:
                whole = whole_square(T, keep or None, up, reach)
                flat = [(d, s, yaw) for (dx, dy), Q, yaw in whole for (ex, ey), s in cover(cat.size(mesh), Q)
                        for d in ((dx + ex, dy + ey),)]
            else:
                flat = [(d, s, 0.0) for d, s in cover(cat.size(mesh), T)]
            for i, ((dx, dy), s, yaw, lean) in enumerate(on_slope(flat, zx, zy)):
                pl.add("water" if kind == "water" else "far_ground" if keep else "ground", mesh, x + dx, y + dy, yaw, s,
                       z=z + zx * dx + zy * dy + dz - 0.01 * i, tilt=lean, anchor="top", centre=True,
                       prov=("register", "bgt") if surf is not None else None)

        def lay_steep():
            """The grass on slopes, now that every square is known: each one's edge under its uphill neighbours."""
            n = 0
            for kind, mesh, x, y, T, z, dz, zx, zy, keep in steep_sq:
                reach = uphill_reach(surface.z, x, y, T, z + dz, zx, zy)
                n += any(reach)
                lay_mesh(kind, mesh, x, y, T, z, dz, zx, zy, keep, (zx, zy), reach)
            if steep_sq:
                log(f"scenery: {len(steep_sq)} grass squares on slopes, {n} reach under their uphill neighbours")
            steep_sq.clear()

        for x in np.arange(gx0 + TILE / 2, gx1, TILE):
            for y in np.arange(gy0 + TILE / 2, gy1, TILE):
                p = Point(x, y)
                if water_u is not None and water_u.contains(p):
                    osm_kind = "water"
                elif green_u is not None and green_u.contains(p):
                    osm_kind = "green"
                else:
                    osm_kind = "open"
                parts = [(x, y, TILE, osm_kind)]
                if surf is not None and osm_kind != "water":
                    kind, share = surf.classify(x, y, TILE)
                    if kind is not None:
                        bgt_tiles += 1
                        parts = [(x, y, TILE, kind)]
                        if share < SPLIT_SHARE and kind != "water":
                            q = TILE / 4
                            parts = [(x + a, y + b, TILE / 2, surf.classify(x + a, y + b, TILE / 2)[0] or kind)
                                     for a in (-q, q) for b in (-q, q)]
                            split += 1
                        changed += any(k != osm_kind for *_, k in parts)
                        for *_, k in parts:
                            if k != osm_kind:
                                moves[f"{osm_kind}->{k}"] += 1
                for px, py, T, kind in parts:
                    lay(kind, px, py, T)
                tiles += 1
        # the land beyond that grid but inside the map: ground there too, so nothing stands on the grey slab beyond
        # the tiles (Hoek van Holland, 2026-12-02: the Rozenburg land tongue south of the channel, far from any road,
        # was grey from the air). 160 m squares (TILE on hilly maps) where a square lies wholly on land outside the
        # grid, TILE tiles along the banks and next to the grid; the water is laid below.
        s_, w_, n_, e_ = mc["bbox"]
        corners = [geo.to_carla(a, b) for a, b in ((s_, w_), (s_, e_), (n_, w_), (n_, e_))]
        mx0, mx1 = min(c[0] for c in corners), max(c[0] for c in corners)
        my0, my1 = min(c[1] for c in corners), max(c[1] for c in corners)

        def land_kind(x, y, T):
            if surf is not None:
                kind = surf.classify(x, y, T)[0]
                if kind is not None:
                    return kind
            return "green" if green_u is not None and green_u.contains(Point(x, y)) else "open"

        # map.scenery.port_tile: a port twin tile's water mask, land heights and harbour structures (porttile.py) lay
        # the water and the land beyond the roads' grid out to port_reach_m past the map's edge instead of the loops
        # below (which carry the water straight on from the map's edge and leave the land beyond it to the slab)
        tile = None
        if sc.get("port_tile"):
            from . import porttile
            try:
                tile = porttile.PortTile(sc["port_tile"])
            except (OSError, KeyError, ValueError) as err:
                log(f"scenery: map.scenery.port_tile {sc['port_tile']}: {err}; the water beyond the map as before")
        big = WATER_BIG_TILE_M if TILE >= TILE_M else TILE
        land_big = land_small = 0
        for bx in (np.arange(math.floor(mx0 / big) * big + big / 2, mx1, big) if tile is None else ()):
            for by in np.arange(math.floor(my0 / big) * big + big / 2, my1, big):
                sq = box(bx - big / 2, by - big / 2, bx + big / 2, by + big / 2)
                clear = bx + big / 2 <= gx0 or bx - big / 2 >= gx1 or by + big / 2 <= gy0 or by - big / 2 >= gy1
                if clear and (water_u is None or not water_u.intersects(sq)):
                    lay(land_kind(bx, by, big), bx, by, big)
                    land_big += 1
                    continue
                n = int(round(big / TILE))
                for i in range(n):
                    for j in range(n):
                        x = bx - big / 2 + (i + 0.5) * TILE
                        y = by - big / 2 + (j + 0.5) * TILE
                        if gx0 <= x < gx1 and gy0 <= y < gy1:
                            continue
                        if water_u is not None and water_u.contains(Point(x, y)):
                            continue
                        lay(land_kind(x, y, TILE), x, y, TILE)
                        land_small += 1
        if land_big or land_small:
            log(f"scenery: land beyond the roads' reach: {land_big} squares of {big:.0f} m and {land_small} tiles of "
                f"{TILE:.0f} m")
        # the water beyond that grid but inside the map: a river or harbour reaches out of the roads' reach (Hoek
        # van Holland: the middle of the 600 m Nieuwe Waterweg is more than 160 m from any road)
        if water_polys:
            # 160 m squares where the square lies wholly on water and outside the roads' grid (a tile costs about
            # three meshes whatever its size: 1,133 meshes at Hoek van Holland in 40 m tiles), 40 m tiles along the
            # banks and next to that grid, so no water spills onto the land
            big, extra, big_n = WATER_BIG_TILE_M, 0, 0
            for bx in (np.arange(math.floor(mx0 / big) * big + big / 2, mx1, big) if tile is None else ()):
                for by in np.arange(math.floor(my0 / big) * big + big / 2, my1, big):
                    sq = box(bx - big / 2, by - big / 2, bx + big / 2, by + big / 2)
                    if not water_u.intersects(sq):
                        continue
                    clear = bx + big / 2 <= gx0 or bx - big / 2 >= gx1 or by + big / 2 <= gy0 or by - big / 2 >= gy1
                    if clear and water_u.contains(sq):
                        lay("water", bx, by, big)
                        big_n += 1
                        continue
                    n = int(round(big / TILE))
                    for i in range(n):
                        for j in range(n):
                            x = bx - big / 2 + (i + 0.5) * TILE
                            y = by - big / 2 + (j + 0.5) * TILE
                            if gx0 <= x < gx1 and gy0 <= y < gy1:
                                continue
                            if water_u.contains(Point(x, y)):
                                lay("water", x, y, TILE)
                                extra += 1
            if extra or big_n:
                log(f"scenery: water beyond the roads' reach: {big_n} squares of {big:.0f} m and {extra} tiles of "
                    f"{TILE:.0f} m")
            far = water_beyond_edge(water_polys, mx0, my0, mx1, my1) if tile is None else []
            far_sq = defaultdict(list)
            if tile is not None:
                reach_m = float(sc.get("port_reach_m", PORT_REACH_M))
                far_sq, n_w, n_l = lay_port_tile(tile, geo, lay, water_polys, body_level, base,
                                                 (mx0, my0, mx1, my1), (gx0, gy0, gx1, gy1), reach_m, TILE, log,
                                                 surface=surface)
            for x, y, k in far:
                lay("water", x, y, WATER_FAR_TILE_M, level=body_level(k, x, y))
                h = WATER_FAR_TILE_M / 2
                far_sq[k].append(box(x - h, y - h, x + h, y + h))
            if far:
                log(f"scenery: water on beyond the map's edge: {len(far)} squares of {WATER_FAR_TILE_M:.0f} m, up to "
                    f"{WATER_REACH_M:.0f} m out")
            reach = WATER_REACH_M + WATER_FAR_TILE_M if tile is None else reach_m + WATER_BIG_TILE_M
            box_xy = box(mx0 - reach, my0 - reach, mx1 + reach, my1 + reach)
            for k, poly in enumerate(water_polys):
                if k not in water_levels:
                    continue
                if far_sq.get(k):       # the terrain is lowered under the water beyond the edge too (the patch)
                    poly = unary_union([poly] + far_sq[k])
                part = poly.intersection(box_xy).simplify(1.0)
                rings = []
                for g in getattr(part, "geoms", [part]):
                    if g.geom_type != "Polygon" or g.is_empty:
                        continue
                    for r in [g.exterior] + list(g.interiors):
                        rings.append([[round(px, 1), round(py, 1)] for px, py in r.coords])
                if rings:
                    water_out.append({"level": round(water_levels[k], 3), "rings": rings})
            lay_steep()
            if tile is not None and sc.get("port_structures", True):
                main_k = max(range(len(water_polys)), key=lambda k: water_polys[k].area)
                pl.counts.update({f"port_{k}": v for k, v in place_port_structures(
                    tile, geo, pl, cat, ms, body_level(main_k, 0.0, 0.0), base, box_xy.bounds,
                    (mx0, my0, mx1, my1), log, sc_rocks=sc.get("port_rocks", True), land=land_sq).items()})
            if tile is not None and sc.get("port_objects", True):
                main_k = max(range(len(water_polys)), key=lambda k: water_polys[k].area)
                pl.counts.update({f"port_{k}": v for k, v in place_port_objects(
                    tile, pl, cat, body_level(main_k, 0.0, 0.0), base, box_xy.bounds, log).items()})
        lay_steep()         # (a map without water)
        if surf is not None:
            log(f"scenery: BGT chose {bgt_tiles} of {tiles} tiles ({changed} changed from OSM, {split} split in four)"
                f": {', '.join(f'{k} {v}' for k, v in sorted(kinds.items()))}; squares changed "
                f"{', '.join(f'{k} {v}' for k, v in sorted(moves.items(), key=lambda kv: -kv[1]))}")
            pl.counts["ground_bgt"], pl.counts["ground_changed"], pl.counts["ground_split"] = bgt_tiles, changed, split
        log(f"scenery: {tiles} ground tiles of {TILE:.0f} m ({lowered} lowered under the road surface, {lowered_ways[0]} under a cycle path, bus lane or footway, {deep} split "
            f"where they would have sunk more than {LOWER_MAX} m)")
        if water_levels:
            log("scenery: water lies flat at " + ", ".join(f"{z:.2f} m" for z in sorted(water_levels.values())))
        if green_sq and streetlook._on(sc, "grass_blades"):
            try:
                n, mesh = streetlook.grass_mats(pl, cat, green_sq, road_near, mc.get("bbox"), ways=ways)
                if n:
                    log(f"scenery: {n} grass mats ({mesh}) on the green squares' verges")
            except Exception as err:  # noqa: BLE001 - the ground stands without them
                log(f"scenery: grass mats failed ({type(err).__name__}: {err})")
        # everything standing beside the roads onto the tiles' top (they are lowered under the roads)
        road = placement.paved(carla)
        pl.surface = surface
        moved, total = placement.settle(pl.items, pl.bases, surface, lambda x, y, z: cmap.get_waypoint(
            carla.Location(x=x, y=y, z=z), project_to_road=False, lane_type=road) is not None)
        pl.counts["settled"] = moved
        log(f"scenery: {moved} objects stood on the ground tiles (mean shift {total / max(1, moved):.2f} m)")

    if mc.get("carla_level") and sc.get("port_tile"):    # the port's harbour things on a baked twin's water
        pl.counts.update({f"port_{k}": v for k, v in place_port_on_level(mdir, sc, mc, geo, pl, cat, ms, base,
                                                                         log).items()})
    if sc.get("parked", True):      # parked cars at the kerbs and on car parks (parking.py, parked.json)
        from . import parking
        try:
            pl.counts.update(parking.build(mdir, cfg, geo, cat, cmap, ground, pl, blds, log))
        except Exception as err:  # noqa: BLE001 - a map without parked cars still drives
            log(f"parked: failed ({err}); no parked cars")
    leaf = season.finish(pl)        # deciduous trees' autumn and bare stand-ins (meshes after the placed ones)
    meshes = sorted(pl.mesh_index, key=pl.mesh_index.get)
    out = {"version": 1, "catalog": cat.version, "cell_m": CELL, "meshes": [cat.path(m) for m in meshes],
           "items": pl.items, "counts": dict(pl.counts), "sources": sorted(sources), "leaf": leaf,
           "prov": provenance.encode(pl.items, pl.prov_of)}
    # what this build had: a trial brings an older file up to date (sceneryfeatures.ensure, map.stale_scenery)
    from . import sceneryfeatures
    out["features"], out["place"] = sceneryfeatures.stamp(), {"iso3": iso3}
    if not registers:       # the opt-in tree re-plant was not done: a map that opts in later gets it
        out["features"]["trees"] = 0
    out["built"] = time.strftime("%Y-%m-%d %H:%M")
    specs = nightlights.spec_rows([it for it, _ in pl.lamp_specs], [sp for _, sp in pl.lamp_specs])
    if specs:           # register lamps' colour temperature and lumens (nightlights.py), by position
        out["lamp_specs"] = specs
    if pl.surface is not None and len(pl.surface):      # the ground's top, for signals.py's poles
        out["ground_planes"] = pl.surface.to_list()
    out["tree_climate"] = (dict(_CLIMATE[0].as_dict(), palm_like="none", sparse_plane="none")
                           if _CLIMATE[0] is not None else None)
    if water_out:       # the water bodies (CARLA x, y; level = the water tiles' top): ships.py, placement.carla_xodr
        out["water"] = water_out
    from .ndwsigns import fallbacks
    night = streetlook.night_rows(pl)
    if night:       # regional lamps -> CARLA's lit lamp for trials with lamp lights (Scenery)
        out["lamp_night"] = night
    fb = dict(fallbacks(meshes, cat), **streetlook.fallbacks(meshes, cat))
    fb.update(sceneryfeatures.renamed_fallbacks([cat.path(n) for n in meshes if n in cat]))     # older packages
    if fb:      # Dutch sign faces and regional props: CARLA's mesh where the server lacks our content
        out["fallbacks"] = fb
    from . import odroutline, shelters
    log("scenery: " + shelters.phrase(shelters.fix_items(out, cat, odroutline.parse(str(mdir / "map.xodr"))[0],
                                                         shelters.cycle_paths(mdir),
                                                         shelters.bus_lanes(mdir))))
    # furniture by its whole footprint, at its level: none reaching into a lane of cars or buses (clear_lanes)
    n_lane, lane_names = sceneryfeatures.clear_lanes(out, cat, sceneryfeatures.drive_lanes(mdir))
    if n_lane:
        log(f"scenery: {n_lane} furniture items reaching into a lane of cars or buses left out "
            f"({', '.join(f'{k} {v}' for k, v in lane_names.items())})")
    # street items on the map's own ground only: OSM's parks and woods are fetched a little beyond the box
    n_off, off_kinds = sceneryfeatures.clear_off_map(out, geo.to_carla, mc["bbox"])
    if n_off:
        log(f"scenery: {n_off} street items outside the map's box left out "
            f"({', '.join(f'{k} {v}' for k, v in off_kinds.items())})")
    # road signs beside the carriageway they face, not out in the walking width (signkerb.py)
    from . import signkerb
    n_kerb = signkerb.fix_items(out, *signkerb.carla_lookups(cmap, carla), iso3=iso3,
                                on_cycle=signkerb.cycle_lookup(mdir, log))
    if n_kerb:
        log(f"scenery: {n_kerb} sign posts moved from the walking width to the kerb strip")
    try:        # lamp posts and trees a register put on the edge of a cycle path: beside it (trackside.py; not in a
        # rebuild for another layer, sceneryfeatures._rebuild: it takes a minute and its poles are not used)
        if sceneryfeatures.POLES_IN_BUILD[0]:
            from . import trackside
            log(f"scenery: lamp posts and trees on the cycle paths: {trackside.fix_items(out, mdir)}")
    except Exception as err:  # noqa: BLE001 - they stay, and an older-file check tries again
        out["features"]["poles_off_cycle_paths"] = 0
        log(f"scenery: lamp posts and trees on the cycle paths not checked ({type(err).__name__}: {err})")
    (mdir / "scenery.json").write_text(json.dumps(out, separators=(",", ":")))
    log(f"scenery: {len(out['items'])} placements -> {mdir / 'scenery.json'}")
    return out


# --- run time ------------------------------------------------------------------------------------------------

REDIRECTS_10 = json.loads((Path(__file__).resolve().parent / "data" / "carla10_redirects.json").read_text())["redirects"]
_TREES_10 = "/Game/Carla/Static/Vegetation/00_LegacyAssets/Trees/"
# CARLA 1.0 meshes that render broken, spawned as a stand-in of about their size (also from scenery.json files built
# before): the sugar maple SM_Acer01_B (11.6 m) shows a crown of grey-white, brown and orange shards instead of
# leaves from about 6 m to 30 m away, in leaf and as the autumn stand-in of 40-80 % of a twin's deciduous trees (rounds
# r73a/r73j: Shibuya map_1421502014866373, Eindhoven map_919222835532568, TU/e map_1927560948214900 and the other
# October views; realism round 75); SM_Sassafras01_C (12.8 m) renders right in the same rounds
BROKEN_10 = {_TREES_10 + "SM_Acer01_B.SM_Acer01_B": _TREES_10 + "SM_Sassafras01_C.SM_Sassafras01_C"}
# CARLA 1.0's maples and oaks (SM_Maple01, SM_Oak01) stand half bare in summer, with neon-green (maple) or pale yellow-
# green (oak) leaves in the sun: the same at 12, 25 and 50 m, so the mesh and its leaf material, not a LOD (TU/e campus
# film, 2026-12-23: 3,212 maples and 1,594 oaks of its 8,476 trees). They spawn as broadleaves of CARLA 1.0 with a full,
# natural green crown, at the tree's own height (value: ((mesh, scale), ...): the heights of data/meshes_1.0.json; the
# red oaks are 31-37 m trees at half size). The walnuts (SM_Wallnut01) have black-brown leaves on pkg55, in June, and go
# the same way. An oak stays an oak; where a tree has several stand-ins, every tree of a block of CROWN_BLOCK_M takes
# the same one (full_crown), as streets are planted, and the next block may differ. Kept in meshes10.TREES, so a rebuilt map has the same trees at the same places
CROWN_BLOCK_M = 80.0
THIN_10 = {_TREES_10 + f"{thin}.{thin}": tuple((_TREES_10 + f"{full}.{full}", scale) for full, scale in to)
           for thin, to in {
    "SM_Maple01_L_A": (("SM_Sassafras01_A", 1.27), ("SM_QuercusRubra01_A", 0.45)),
    "SM_Maple01_L_D": (("SM_Sassafras01_B", 1.26), ("SM_QuercusRubra01_A", 0.445)),
    "SM_Maple01_L_E": (("SM_Sassafras01_C", 1.25), ("SM_QuercusRubra01_A", 0.43)),
    "SM_Maple01_M_A": (("SM_Sassafras01_B", 0.67), ("SM_QuercusRubra01_A", 0.237)),
    "SM_Maple01_M_D": (("SM_Sassafras01_C", 0.71), ("SM_QuercusRubra01_D", 0.287)),
    "SM_Maple01_M_E": (("SM_Sassafras01_A", 0.67), ("SM_QuercusRubra01_B", 0.271)),
    "SM_Maple01_S_D": (("SM_Sassafras01_A", 0.33),),
    "SM_Oak01_L_A": (("SM_QuercusRubra01_B", 0.525),),
    "SM_Oak01_L_D": (("SM_QuercusRubra01_D", 0.48),),
    "SM_Oak01_M_A": (("SM_QuercusRubra01_B", 0.285),),
    "SM_Oak01_M_D": (("SM_QuercusRubra01_D", 0.30),),
    "SM_Oak01_S_A": (("SM_Sassafras01_C", 0.40),),
    "SM_Oak01_S_D": (("SM_Sassafras01_B", 0.365),),
    "SM_Wallnut01_A": (("SM_Sassafras01_B", 0.71),),
    "SM_Wallnut01_B": (("SM_Sassafras01_C", 0.73),)}.items()}


def full_crown(mesh, x, y):
    """(mesh, scale) of the full-crowned stand-in of a THIN_10 mesh for the tree at CARLA x, y; None for another
    mesh. One choice per species and block of CROWN_BLOCK_M (an avenue is one species, a town is not)."""
    to = THIN_10.get(mesh)
    if not to:
        return None
    species = mesh.rsplit(".", 1)[-1].split("_")[1]
    block = (math.floor(float(x) / CROWN_BLOCK_M), math.floor(float(y) / CROWN_BLOCK_M))
    return to[_h(species, *block, "crown") % len(to)]


def full_crowns(meshes, items):
    """(meshes, items) with every THIN_10 tree as its stand-in (full_crown): new meshes come after the old ones, and a
    replaced item keeps its place, turn and height."""
    thin = {i for i, m in enumerate(meshes) if m in THIN_10}
    if not thin:
        return meshes, items
    meshes, out = list(meshes), []
    index = {m: i for i, m in reversed(list(enumerate(meshes)))}
    for it in items:
        if it is not None and it[0] in thin:
            mesh, scale = full_crown(meshes[it[0]], it[1], it[2])
            if mesh not in index:
                index[mesh] = len(meshes)
                meshes.append(mesh)
            it = [index[mesh]] + list(it[1:5]) + [round(it[5] * scale, 3)] + list(it[6:])
        out.append(it)
    return meshes, out


# CARLA 1.0 trees whose collision at a walker's height is their crown's, not their trunk's (data/tree_collision_1.0.json,
# measured by tools/ue_tree_collision.py): a hull of 5 x 3 m to each side on SM_QuercusRubra01_D, 7 m on SM_Ash01_B. As
# stand-ins of the half-bare oaks they put an invisible wall 2-3 m round every third tree of a street: walkers pressed
# into thin air on Salamanca's pavements for 20 s, and lanes were blocked too (2026-12-23). A tree that would reach over
# TRUNK_MAX_M spawns as the same species' slim-bodied mesh at the same height, until a package has the fixed assets
TRUNK_MAX_M = 1.0
SLIM_10 = {_TREES_10 + f"{a}.{a}": (_TREES_10 + f"{b}.{b}", scale) for a, b, scale in (
    ("SM_QuercusRubra01_D", "SM_QuercusRubra01_A", 0.842), ("SM_QuercusRubra01_B", "SM_QuercusRubra01_A", 0.876),
    ("SM_Ash01_B", "SM_Ash01_A", 0.983))}
_TREE_COLLISION = None


def tree_body(mesh, scale=1.0, height_m=1.85):
    """(cx, cy, r): the middle (m from the pivot, along the mesh's own x and y) and radius of what a tree's collision
    covers up to a walker's height, at this scale; None for a mesh without a measure."""
    global _TREE_COLLISION
    if _TREE_COLLISION is None:
        try:
            _TREE_COLLISION = json.loads((Path(__file__).parent / "data" / "tree_collision_1.0.json").read_text())["meshes"]
        except (OSError, ValueError, KeyError):
            _TREE_COLLISION = {}
    rows = _TREE_COLLISION.get(mesh)
    if not rows or scale <= 0:
        return None
    z = height_m / scale                    # that height on the mesh itself: a crown's hull is wider farther up
    row = next((r for r in rows if r[0] >= z - 1e-6), rows[-1])
    _z, cx, cy, hx, hy = row
    return cx * scale, cy * scale, max(hx, hy, 1.128 * math.sqrt(hx * hy)) * scale      # (a square's: of its area)


_PROBED = set()
PROBE_UP_M = 600.0      # the trees are measured this far over the map's highest item: nothing else is there
PROBE_TICKS, PROBE_WAIT_S = 40, 20.0
PROBE_FROM_M = 18.0     # rays start this far from the pivot
PROBE_AT_M = (0.15, 0.3, 0.6, 0.9, 1.2, 1.5, 1.85, 3.0, 4.5, 7.0)      # heights: old palms are wide at the foot and slim at 1.85 m
PROBE_OFF_M = tuple(k * 0.25 for k in range(-8, 9)) + tuple(q * k for k in (2.5, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0)
                                                          for q in (-1, 1))      # ... and pass it at these distances


def _ray_box(world, x0, z):
    """(cx, cy, hx, hy): the box round what is solid at height z of what stands at (x0, 0), from rays from four sides
    (world.cast_ray meets the simple collision, as a walker's capsule does); None when nothing is hit."""
    import carla
    xs, ys = [], []
    for sx, sy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        for off in PROBE_OFF_M:
            a = (x0 - sx * PROBE_FROM_M + sy * off, -sy * PROBE_FROM_M + sx * off)
            b = (x0 + sx * PROBE_FROM_M + sy * off, sy * PROBE_FROM_M + sx * off)
            hits = world.cast_ray(carla.Location(x=a[0], y=a[1], z=z), carla.Location(x=b[0], y=b[1], z=z))
            if hits:
                q = min(hits, key=lambda h: (h.location.x - a[0]) ** 2 + (h.location.y - a[1]) ** 2).location
                xs.append(float(q.x) - x0)
                ys.append(float(q.y))
    if len(xs) < 4:
        return None
    return (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2, (max(xs) - min(xs)) / 2, (max(ys) - min(ys)) / 2


def _ray_rows(world, x0, z0):
    """tree_collision_1.0.json's rows for the tree that stands at (x0, 0, z0); [] when no ray meets it."""
    rows, sides = [], None
    for z in PROBE_AT_M:            # what stands out anywhere from the ground up to z, as in the table
        box = _ray_box(world, x0, z0 + z)
        if box is not None:
            b = (box[0] - box[2], box[0] + box[2], box[1] - box[3], box[1] + box[3])
            sides = b if sides is None else tuple(f(p, q) for f, p, q in zip((min, max, min, max), sides, b))
        if sides is not None and z >= 1.85:
            rows.append([z] + [round(v, 2) for v in ((sides[0] + sides[1]) / 2, (sides[2] + sides[3]) / 2,
                                                     (sides[1] - sides[0]) / 2, (sides[3] - sides[2]) / 2)])
    return rows


def measure_trees(world, meshes, log=None, top=0.0):
    """The real size of these trees' bodies on the server that runs, in place of data/tree_collision_1.0.json's, for
    those the table has wider than TRUNK_MAX_M: packages from pkg56 on carry trunk-sized ones
    (tools/ue_tree_collision.py), older ones and the official CARLA 1.0 a crown's. Each such tree is put up high over
    the map (top: its highest item, m: Kigali lies at 1500) once per process and measured with rays (_ray_box). A walker spawned beside it tells nothing: CARLA moves
    it out of a solid instead of refusing it (lin5080-2 2026-12-23: let in at the trunk of SM_Ash01_B, 3.4 m lower).
    An editor (-game) builds a mesh it loads for the first time beside the game, and until then the tree has no body
    at all (0 of 8 measured on SalamancaPlaza): the world is ticked until each answers, PROBE_TICKS at most. Without an
    answer (a test double, a mesh the server lacks, a slow build) the table's wide body stands."""
    todo = []
    for m in meshes:
        if m not in _PROBED and "/Trees/" in m:
            _PROBED.add(m)
            body = tree_body(m, 1.0)
            if body is not None and math.hypot(body[0], body[1]) + body[2] > TRUNK_MAX_M:
                todo.append(m)
    if not todo:
        return
    try:
        import carla
        prop = world.get_blueprint_library().find("static.prop.mesh")
    except Exception:  # noqa: BLE001 - no such server: the table
        return
    slim, trees, wait, ticks, t_end, up = [], {}, [], 0, time.time() + PROBE_WAIT_S, top + PROBE_UP_M
    try:
        for k, m in enumerate(todo):
            try:
                prop.set_attribute("mesh_path", m)
                prop.set_attribute("scale", "1.0")
                a = world.try_spawn_actor(prop, carla.Transform(carla.Location(x=60.0 * k, y=0.0, z=up)))
            except Exception:  # noqa: BLE001 - a refinement: the table
                a = None
            if a is not None:
                trees[m] = (60.0 * k, a)
        wait = list(trees)
        while wait:
            for m in list(wait):
                rows = _ray_rows(world, trees[m][0], up)
                if rows:
                    wait.remove(m)
                    _TREE_COLLISION[m] = rows
                    body = tree_body(m, 1.0)
                    if math.hypot(body[0], body[1]) + body[2] <= TRUNK_MAX_M:
                        slim.append(m.rsplit(".", 1)[-1])
            if not wait or ticks >= PROBE_TICKS or time.time() > t_end:
                break
            time.sleep(0.02 if ticks < 5 else 0.5)
            if world.get_settings().synchronous_mode:
                world.tick()
            else:
                world.wait_for_tick(5.0)
            ticks += 1
    except Exception as err:  # noqa: BLE001 - a refinement: the table for the rest
        if log is not None:
            log(f"scenery: measuring the trees' bodies ended early: {err}")
    finally:
        for _x, a in trees.values():
            try:
                a.destroy()
            except RuntimeError:
                pass
    n = len(trees) - len(wait)
    if log is not None:
        log(f"scenery: bodies of {n} of {len(todo)} wide tree meshes measured on this server: {len(slim)} have a "
            f"trunk's" + (f" ({', '.join(slim[:8])})" if slim else "") + (f"; {ticks} ticks" if ticks else "")
            + (f"; no answer, taken as wide: {', '.join(m.rsplit('.', 1)[-1] for m in wait)}" if wait else ""))


def trial_trees(meshes, items, world=None, log=None, mdir=None):
    """(meshes, items) as CARLA 1.0 shows the trees: full crowns, slim stand-ins for those with an invisible wall
    round them on this server (measure_trees; without a world by the table), and over the roads and paths of the map in
    mdir crowns that clear them (treecrowns.py)."""
    meshes, items = full_crowns(meshes, items)
    if world is not None:
        used = {it[0] for it in items if it is not None and it[6] == "tree"}
        measure_trees(world, list(dict.fromkeys([m for i, m in enumerate(meshes) if i in used]
                                                + (stand_ins(meshes, used) if mdir is not None else []))), log,
                      max((it[3] for it in items if it is not None), default=0.0))
    meshes, items = slim_trunks(meshes, items)
    return clear_crowns(meshes, items, mdir, log) if mdir is not None else (meshes, items)


def stand_ins(meshes, used):
    """The meshes clear_crowns may put up for these trees (treecrowns.KINDS)."""
    from . import treecrowns
    kinds = {treecrowns.kind_of(meshes[i].rsplit(".", 1)[-1]) for i in used if meshes[i].startswith(_TREES_10)}
    return [treecrowns.crowns()[n][0] for k in sorted(kinds - {None}) for n in treecrowns.KINDS[k]
            if n in treecrowns.crowns()]


def _slim_at(name, height):
    """Whether this tree mesh has a trunk's body, not an invisible wall, at this height (tree_body)."""
    from . import treecrowns
    path, h, _reach = treecrowns.crowns()[name]
    body = tree_body(path, height / h)
    return body is None or math.hypot(body[0], body[1]) + body[2] <= TRUNK_MAX_M


def clear_crowns(meshes, items, mdir, log=None):
    """(meshes, items) with crowns that clear the map's roads and paths (treecrowns.clear)."""
    try:
        from . import treecrowns
        st = {}
        meshes, items = treecrowns.clear(meshes, items, treecrowns.of_mapdir(mdir, log), _slim_at, st,
                                         treecrowns.genera(mdir, log))
        if log is not None and st["low"]:
            log(f"scenery: {st['low']} of {st['trees']} trees hung under {treecrowns.ROAD_CLEAR_M:g} m over a road or "
                f"{treecrowns.WAY_CLEAR_M:g} m over a path: {st['turned']} turned, {st['same_species']} as another "
                f"tree of their species, {st['same_genus']} of their genus, {st['other_species']} as another species; "
                f"{st['still_low']} still do")
    except Exception as err:  # noqa: BLE001 - a refinement: the trees as they are
        if log is not None:
            log(f"scenery: low branches left as they are ({type(err).__name__}: {err})")
    return meshes, items


def _slim_of(mesh, scale):
    """(mesh, scale factor) of the slim stand-in for a tree of SLIM_10 whose collision reaches over TRUNK_MAX_M."""
    if mesh in SLIM_10:
        body = tree_body(mesh, scale)
        if body is not None and math.hypot(body[0], body[1]) + body[2] > TRUNK_MAX_M:
            return SLIM_10[mesh]
    return None


def shown_mesh(cat, mesh, scale, x, y):
    """The path of the mesh a trial puts up for a tree of this mesh and scale at CARLA x, y (full_crowns,
    slim_trunks): two meshes of the catalogue can show as one."""
    path = cat.path(mesh)
    crown = full_crown(path, x, y)
    if crown is not None:
        path, scale = crown[0], scale * crown[1]
    slim = _slim_of(path, scale)
    return slim[0] if slim is not None else path


def slim_trunks(meshes, items):
    """(meshes, items) with every tree of SLIM_10 whose collision reaches over TRUNK_MAX_M as its slim stand-in."""
    wide = {i for i, m in enumerate(meshes) if m in SLIM_10}
    if not wide:
        return meshes, items
    meshes, out = list(meshes), []
    index = {m: i for i, m in reversed(list(enumerate(meshes)))}
    for it in items:
        if it is not None and it[0] in wide:
            slim = _slim_of(meshes[it[0]], float(it[5]))
            if slim is not None:
                mesh, scale = slim
                if mesh not in index:
                    index[mesh] = len(meshes)
                    meshes.append(mesh)
                it = [index[mesh]] + list(it[1:5]) + [round(it[5] * scale, 3)] + list(it[6:])
        out.append(it)
    return meshes, out


def _server_major(client):
    try:
        from .compat import server_major
        return server_major(client)
    except Exception:  # noqa: BLE001 - a test double without a version
        return 0


def red_in_surface(world) -> bool:
    """The level paints its cycle paths red in its own road surface: its OpenDRIVE header lists red_asphalt in
    twinPaving (a twin baked with carla-digitaltwins tools/cycle_paths.py), or the server built red_asphalt road
    sections (a generated map, road_surfaces.py; actors RoadSurface_red_asphalt)."""
    try:
        head = world.get_map().to_opendrive()[:20000]
        m = re.search(r'<userData\s+code="twinPaving"\s+value="([^"]*)"', head)
        if m and "red_asphalt" in m.group(1).split(","):
            return True
    except Exception:  # noqa: BLE001 - a stub world, an older server
        pass
    try:
        return any(n.startswith("RoadSurface_red_asphalt") for n in world.get_names_of_all_objects())
    except Exception:  # noqa: BLE001
        return False


NO_BODY = frozenset(("marking", "surface", "wear", "leaves", "puddle"))     # flat overlays: nothing drives into them


class Scenery:
    """Spawns scenery.json's placements in cells around focus points and removes them behind.

    season (season.for_trial): deciduous trees in autumn colour, bare stand-ins or left out by the trial's date,
    and on CARLA 1.0 at night lamps spawned as the street-light blueprints that carry a light, in the cells within
    lights_radius_m of a participant."""
    said_bodies = False
    lawn_raised = None      # the world (its id: another after each load) the raised lawn was made in

    def _raise_lawn(self, meshes, check=None):
        """CARLA's lawn level with the paving round it (forecourts.lawn_meshes): made once a world, it stays. check(world) first."""
        make = getattr(self.world, "spawn_custom_mesh", None)
        if not meshes or make is None or Scenery.lawn_raised == self.world.id:
            return
        Scenery.lawn_raised = self.world.id
        if check is not None:
            check(self.world)       # before a mesh of ours lies over it
        for vertices, triangles in meshes:
            make(vertices, triangles, "grass")
        self.log(f"scenery: CARLA's lawn raised to the paving round it ({len(meshes)} meshes, forecourts.py)")

    def __init__(self, client, world, mdir, sc, log=print, on_spawn=None, season=None, data=None):
        self.client, self.world, self.log, self.on_spawn = client, world, log, on_spawn
        self.sc = sc
        data = data or json.loads((Path(mdir) / "scenery.json").read_text())   # data: e.g. parking.trial_data
        self.meshes = data["meshes"]
        self.prov_data = {"items": data["items"], "prov": data.get("prov")}     # provenance(): the trial's log
        on_10 = any(m in REDIRECTS_10 or m in BROKEN_10 or m.startswith(_TREES_10) for m in self.meshes) and \
            _server_major(client) >= 1
        if on_10:
            # a map built before the catalogue fix names meshes that CARLA 1.0 moved (a redirector in the source tree,
            # which a cooked server does not follow), or meshes that render broken there
            self.meshes = [BROKEN_10.get(REDIRECTS_10.get(m, m), REDIRECTS_10.get(m, m)) for m in self.meshes]
        kinds = set(sc.get("kinds") or ["building", "tree", "bush", "lamp", "furniture", "sign", "ground", "water",
                                        "shared"])
        if kinds & {"furniture", "ground"}:     # streetlook.py's markings, surfaces, wear and roofs come with them
            kinds |= {"marking", "surface", "wear", "roof", "facade"}     # (facade: screens.py)
        if "ground" in kinds:
            kinds.add("grass")          # grass mats on the verges (streetlook.grass_mats), within near_radius_m
        if (season or {}).get("state") == "autumn" and "tree" in kinds:
            kinds.add("leaves")         # leaf litter under deciduous trees only in autumn
        if "ground" in kinds and _wet_road(world):
            kinds.add("puddle")         # puddles in the gutters only on a wet road (streetlife.py)
        self.radius = float(sc.get("radius_m", 400.0))
        # kinds seen only up close (grass blades): their own cells, loaded within near_radius_m, so their cost stays
        # bounded however much verge the map has
        self.near_radius = float(sc.get("near_radius_m", NEAR_RADIUS_M))
        self.cell = float(data.get("cell_m", CELL))
        self.cells = defaultdict(list)
        self.always = []
        items = data["items"]
        # CARLA meshes that show a real brand (data/branded_props.json): ours instead, or left out
        from . import brandprops
        self.meshes, items, fb_clean, n_brand = brandprops.scrub(self.meshes, items, data.get("fallbacks"))
        if n_brand:
            log(f"scenery: CARLA props with a real brand replaced or left out (data/branded_props.json): "
                f"{', '.join(f'{k} {v}' for k, v in sorted(n_brand.items()))}")
        # stone-road overlays (streetlife.stone_roads) where the server builds the paved lanes in their own material
        # (road_surfaces.py: a generated map whose OpenDRIVE lanes carry <material surface>)
        strips = {i for i, m in enumerate(self.meshes) if "_Clinker_W" in m or "_Sett_W" in m}
        if strips:
            from .road_surfaces import server_paints_surfaces
            if server_paints_surfaces(world):
                n = sum(1 for it in items if it is not None and it[0] in strips)
                items = [None if it is not None and it[0] in strips else it for it in items]
                log(f"scenery: {n} stone-road overlays left out: the server paves those lanes itself")
        # red cycle-path strips (streetlook.red_cycle_*) where the level or the server has the red in the road
        # surface itself: a twin baked with carla-digitaltwins tools/cycle_paths.py (its OpenDRIVE says
        # twinPaving red_asphalt) or a generated map whose biking lanes carry <material surface="red_asphalt">
        # (road_surfaces.py). A scenery.json built before the re-bake still lists them (EhvCentre 2026-11-29: slabs)
        red = {i for i, m in enumerate(self.meshes) if "_RedAsphalt" in m}
        if red and red_in_surface(world):
            n = sum(1 for it in items if it is not None and it[0] in red)
            items = [None if it is not None and it[0] in red else it for it in items]
            log(f"scenery: {n} red cycle-path strips left out: the level has its red cycle paths in the road surface")
        elif red and on_10:
            from .streetlook import over_red
            items, n = over_red(items, self.meshes, Catalog(data.get("catalog", "1.0")))
            if n:
                log(f"scenery: {n} markings, leaves and puddles lifted onto the red cycle paths under them")
        season = season or {}
        if season.get("state", "leaf") != "leaf":
            from . import season as season_mod
            items = season_mod.apply(items, data.get("leaf"), season, log)
        if on_10:               # half-bare trees as full-crowned ones (after the season's leaf states)
            self.meshes, items = trial_trees(self.meshes, items, world, log, mdir)
        # lamps that carry a light (CARLA 1.0 at night): mesh index -> blueprint id
        by_name = {path.rsplit(".", 1)[-1]: i for i, path in enumerate(self.meshes)}
        self.light_bp = {by_name[m]: bp for m, bp in (season.get("lights") or {}).items() if m in by_name}
        self.lights_radius = float(season.get("lights_radius_m", 200.0))
        self.lit, self.lamps, self.n_lights = set(), {}, 0
        # register lamps' colour and lumens (scenery.json "lamp_specs"), given to their lights at a lit spawn
        self.lamp_index = nightlights.SpecIndex(data.get("lamp_specs")) if self.light_bp else None
        self.lamp_scale = float(season.get("lamp_lumen_scale", 1.0))
        self.lamp_colours = bool(season.get("lamp_colours", True))
        self.n_lamp_specs = 0
        # regional lamps light at any placed scale: the blueprint stands at its mesh's size (within streetlook's
        # SCALE_LIMITS of the mast it stands for)
        self.light_any_scale = {i for i in self.light_bp if self.meshes[i].rsplit(".", 1)[-1].startswith("SM_CC_")}
        if self.light_bp:
            lib = world.get_blueprint_library()
            self.light_bp = {i: lib.find(bp) for i, bp in self.light_bp.items()}
            if data.get("lamp_night"):     # regional lamps (streetlook.py) without a lit blueprint of their own
                items = list(items)        # on this server: CARLA's lit lamp instead
                swapped = own = 0
                for i, m, dx, dy, dz, yaw in data["lamp_night"]:
                    it = items[i]
                    if it is None:
                        continue
                    if it[0] in self.light_bp:      # the regional lamp's own lit blueprint (ue_lamp_lights.py)
                        own += 1
                        continue
                    items[i] = [m, round(it[1] + dx, 2), round(it[2] + dy, 2), round(it[3] + dz, 2), yaw,
                                1.0] + it[6:]
                    swapped += 1
                log(f"scenery: regional lamps tonight: {own} lit as themselves, {swapped} as CARLA's lit lamps")
        try:        # pavements laid on a generated map at load (pavements.py): what stood on the ground there stands on them
            from . import pavements
            lift = pavements.lift_for(mdir)
            if lift is not None:
                items = [list(it) if it is not None else None for it in items]
                n_up = lift([it for it in items if it is not None], self.meshes, data.get("ground_planes"))
                if n_up:
                    log(f"scenery: {n_up} items lifted onto the pavements laid on this map (pavements.py)")
            sqs = pavements.forecourts_of(mdir)     # the paving between them and the buildings (forecourts.py)
            if sqs:
                from . import forecourts
                if forecourts.MESH not in self.meshes:
                    self.meshes = list(self.meshes) + [forecourts.MESH]
                items = list(items) + forecourts.items(sqs, self.meshes.index(forecourts.MESH))
                if "ground" in kinds:
                    self._raise_lawn(pavements.lawn_meshes_of(mdir), lambda w: pavements.check_lawn(w, mdir, log))
        except Exception as err:  # noqa: BLE001 - they stay at the ground's height
            log(f"scenery: items not lifted onto the pavements ({type(err).__name__}: {err})")
        try:        # grime, puddles, arrows and other flat things on a climbing street
            if (Path(mdir) / "map.xodr").exists():
                from . import onslope
                from .crowdpeds import mesh_dims
                items, dims = [list(it) if it is not None else None for it in items], mesh_dims()
                n_flat = onslope.lay(items, Path(mdir) / "map.xodr", lambda k: dims.get(self.meshes[k]))
                if n_flat:
                    log(f"scenery: {n_flat} flat things given their road's slope (onslope.py)")
        except Exception as err:  # noqa: BLE001 - they stay level
            log(f"scenery: flat things not laid on their road's slope ({type(err).__name__}: {err})")
        around = any(it is not None and it[6] == "far_ground" for it in items)      # the land round a port map
        for it in items:
            if it is None:
                continue
            if it[6] == "landmark" and "building" in kinds or it[6] == "water" and "water" in kinds or \
                    (it[6] in ("far_ground", "harbour") or around and it[6] == "ground") and "ground" in kinds:
                # (far_ground, harbour: the land and the structures around a port map, porttile.py, seen from afar)
                # (... and the map's own ground between: without it Bergen's hills hung in the air, 2026-12-30)
                # tall buildings (the skyline) and the water stay loaded all trial: water streamed by cell left
                # the river beyond radius_m bare (Hoek van Holland 2026-11-30: ships sailed over the grey ground
                # slab); a few hundred flat tiles
                self.always.append(it)
            elif it[6] not in kinds and not (it[6] == HARBOUR_NEAR and "ground" in kinds):
                continue
            else:
                cx, cy = it[8] if len(it) > 8 else it[1:3]      # the mesh's centre where its pivot is far off
                key = (int(cx // self.cell), int(cy // self.cell))
                self.cells[key + ("near",) if it[6] in NEAR_KINDS else key].append(it)
        self.loaded = {}
        self.actor_of = {}
        self.fallbacks = dict(fb_clean)     # mesh path -> spawned instead when it fails (none with a brand)
        self.bp = world.get_blueprint_library().find("static.prop.mesh")
        self.n = 0
        # placements the server refused, by mesh path and by reason (a mesh the server lacks: "invalid actor
        # description"; on the official CARLA 1.0 package without the CARLA meshes most trees are such)
        import collections
        self.n_failed, self.failed, self.fail_reasons = 0, collections.Counter(), collections.Counter()
        self.refused = {}       # mesh path -> placements the server refused (a mesh not cooked into its package)
        if self.always:
            self._spawn(("always",), self.always)

    def _spawn(self, key, items, lit=False):
        import carla
        cmds, lamp, lights = [], [], {}
        for it in items:
            pitch, roll = (it[7] if len(it) > 7 else (0.0, 0.0))
            tf = carla.Transform(carla.Location(x=it[1], y=it[2], z=it[3]),
                                 carla.Rotation(pitch=pitch, yaw=it[4], roll=roll))
            light = lit and it[6] == "lamp" and it[0] in self.light_bp and (abs(it[5] - 1.0) < 0.01
                                                                          or it[0] in self.light_any_scale)
            if light:       # the street-light blueprint: the same mesh and pivot, plus its light (no scale)
                # spawned where it stands: its root mesh is Static, so it cannot be moved after the spawn
                # (a lamp spawned 100 m up and moved down stayed up there, light and all)
                lights[len(cmds)] = (it, tf)
                cmds.append(carla.command.SpawnActor(self.light_bp[it[0]], tf))
            else:
                cmds.append(self._mesh_cmd(it, tf))
            lamp.append(it[6] == "lamp" and it[0] in self.light_bp)
        res = self.client.apply_batch_sync(cmds, False)
        refused = [i for i in lights if res[i].error]
        if refused:     # a lamp without its light rather than no lamp
            why = res[refused[0]].error
            again = self.client.apply_batch_sync([self._mesh_cmd(*lights[i]) for i in refused], False)
            for i, r in zip(refused, again):
                res[i], lamp[i] = r, False
            self.log(f"scenery: {len(refused)} lamp light blueprints refused ({why}); those lamps stand without "
                     f"light")
        if self.fallbacks:
            res = self._fall_back(items, res)
        self._note_refused(items, res)
        for it, r in zip(items, res):        # which actor stands for which item (take_at: a parked car leaving)
            if not r.error:
                self.actor_of[id(it)] = r.actor_id
            else:
                self.n_failed += 1
                self.failed[self.meshes[it[0]]] += 1
                self.fail_reasons[r.error.split(" because ")[-1].replace("of ", "", 1)[:60]] += 1
        ids = [r.actor_id for r in res if not r.error]
        if self.light_bp:
            self.lamps[key] = [r.actor_id for r, is_lamp in zip(res, lamp) if is_lamp and not r.error]
            if lit:
                self.lit.add(key)
                self.n_lights += len(self.lamps[key])
                if self.lamps[key]:
                    # the server switches street lights on when the sun goes down, and (ue58-dev) gives a lamp
                    # spawned after that the night state on the next tick; switched on here as well
                    try:
                        lm = self.world.get_lightmanager()
                        lm.turn_on(lm.get_all_lights(carla.LightGroup.Street))
                    except Exception as err:  # noqa: BLE001 - lamps without light still stand
                        self.log(f"scenery: street lights not switched on ({err})")
                    if self.lamp_index is not None:     # also without register specs: kind defaults
                        self.n_lamp_specs += nightlights.apply_lamp_lights(
                            self.world, self.lamps[key], self.lamp_index, self.lamp_scale, self.lamp_colours,
                            self.log)
        self._no_bodies([r.actor_id for it, r in zip(items, res) if not r.error and it[6] in NO_BODY])
        self.loaded.setdefault(key, []).extend(ids)
        self.n += len(ids)
        if self.on_spawn:
            self.on_spawn(ids)

    def _no_bodies(self, ids):
        """Flat things on the road have no body: a car near the participant drives on CARLA's physics, and its wheels
        climb litter and strips (measured on Vestdijk, 2026-12-24: about 1 cm of lift). The road under them carries
        everybody. Cost with 6,260 of them: at most 12-14 ms in one tick, no longer ticks than without."""
        if not ids:
            return
        try:
            for a in self.world.get_actors(ids):
                a.set_collisions(False)
        except (AttributeError, RuntimeError) as err:       # an older server: they stay as they were
            if not self.said_bodies:
                self.log(f"scenery: flat things on the road keep their collision ({err})")
            self.said_bodies = True

    def _note_refused(self, items, res):
        """Logs each mesh the server refuses, the first time: static.prop.mesh fails silently for a mesh the
        package lacks, and a missing ground square shows the lawn under it (win5090's 2026-11-20 package lacked
        SideWalkCube and 380 more catalogue meshes; tools/cook_catalog_dirs.py)."""
        bad = defaultdict(int)
        for it, r in zip(items, res):
            if r.error:
                bad[self.meshes[it[0]]] += 1
        new = [m for m in bad if m not in self.refused]
        for m, k in bad.items():
            self.refused[m] = self.refused.get(m, 0) + k
        if new:
            names = ", ".join(m.rsplit(".", 1)[-1] for m in new[:6]) + (", ..." if len(new) > 6 else "")
            self.log(f"scenery: the server refused {sum(bad[m] for m in new)} placements of {len(new)} meshes "
                     f"(not in this server's content?): {names}")

    def _mesh_cmd(self, it, tf):
        import carla
        self.bp.set_attribute("mesh_path", self.meshes[it[0]])
        self.bp.set_attribute("scale", str(it[5]))
        return carla.command.SpawnActor(self.bp, tf)

    def _fall_back(self, items, res):
        """A failed mesh that has a fallback (a Dutch sign face on a server without the CoupledCarla content): that
        mesh is swapped for its fallback (the same blank plate) from then on, and the failed placements are spawned
        again; faces the server has keep showing. items and res are aligned (one spawn per item)."""
        import carla
        redo = [k for k, r in enumerate(res) if r.error and self.meshes[items[k][0]] in self.fallbacks]
        if not redo:
            return res
        # only the meshes the server refused: one face missing from a package must not blank every other face
        failed = {self.meshes[items[k][0]] for k in redo}
        self.meshes = [self.fallbacks[m] if m in failed else m for m in self.meshes]
        for m in failed:
            self.fallbacks.pop(m, None)
        names = ", ".join(sorted(m.rsplit(".", 1)[-1] for m in failed)[:6]) + (", ..." if len(failed) > 6 else "")
        self.log(f"scenery: the server lacks {len(failed)} CoupledCarla meshes (sign faces, regional props): they "
                 f"spawn as CARLA's own (blank plates, stock props): {names}")
        res = list(res)
        again = []
        for k in redo:
            it = items[k]
            pitch, roll = (it[7] if len(it) > 7 else (0.0, 0.0))
            tf = carla.Transform(carla.Location(x=it[1], y=it[2], z=it[3]),
                                 carla.Rotation(pitch=pitch, yaw=it[4], roll=roll))
            self.bp.set_attribute("mesh_path", self.meshes[it[0]])
            self.bp.set_attribute("scale", str(it[5]))
            again.append(carla.command.SpawnActor(self.bp, tf))
        for k, r in zip(redo, self.client.apply_batch_sync(again, False)):
            res[k] = r
        return res

    def _relight(self, key):
        """A loaded cell that came within lights_radius_m: its lamps again as light blueprints."""
        import carla
        old = self.lamps.get(key) or []
        if old:
            self.client.apply_batch_sync([carla.command.DestroyActor(i) for i in old], False)
            gone = set(old)
            self.loaded[key] = [i for i in self.loaded[key] if i not in gone]
            self.n -= len(old)
        self._spawn(key, [it for it in self.cells[key] if it[6] == "lamp" and it[0] in self.light_bp], lit=True)

    def provenance(self, near=None, radius=50.0):
        """Counts of the placements per provenance tag (provenance.py), and within radius of the points near."""
        return provenance.summary(self.prov_data, near, radius)

    def update(self, points):
        """Load the cells within radius_m of any point, unload those beyond radius + one cell."""
        import carla
        if self.radius <= 0:
            want = set(self.cells)
        else:
            want, keep = set(), set()
            r = self.radius
            for p in points:
                cx, cy = p.x // self.cell, p.y // self.cell
                k = int(r // self.cell) + 1
                for i in range(int(cx) - k, int(cx) + k + 1):
                    for j in range(int(cy) - k, int(cy) + k + 1):
                        dx = max(0.0, abs((i + 0.5) * self.cell - p.x) - self.cell / 2)
                        dy = max(0.0, abs((j + 0.5) * self.cell - p.y) - self.cell / 2)
                        d = math.hypot(dx, dy)
                        if d <= r:
                            want.add((i, j))
                        if d <= r + self.cell:
                            keep.add((i, j))
                        if d <= self.near_radius:
                            want.add((i, j, "near"))
                        if d <= self.near_radius + self.cell:
                            keep.add((i, j, "near"))
            for key in [k for k in self.loaded if k != ("always",) and k not in keep]:
                ids = self.loaded.pop(key)
                self.client.apply_batch([carla.command.DestroyActor(i) for i in ids])
                self.n -= len(ids)
                if key in self.lit:
                    self.lit.discard(key)
                    self.n_lights -= len(self.lamps.get(key) or [])
                self.lamps.pop(key, None)
        lit = self._lit_cells(points) if self.light_bp else set()
        new = [k for k in want if k in self.cells and k not in self.loaded]
        for key in new:
            self._spawn(key, self.cells[key], lit=key in lit)
        for key in [k for k in lit if k in self.loaded and k not in self.lit and self.lamps.get(k)]:
            self._relight(key)
        return len(new)

    def adopt(self, old):
        """Load all of this scenery's cells (radius_m 0) taking over the actors of `old`, a Scenery of the same map
        with everything loaded (another leaf state, say), for the placements both have; spawn only the rest and
        destroy old's other actors. A leaf-state change then replaces the deciduous trees and autumn's leaf litter
        (EhvCentre: up to 9,000 of 33,000 placements) instead of destroying and spawning every actor: the realism
        renders of 2026-12-08 spawned and destroyed 220,000 props per place run, and the server timed out or hung
        in 4 of 16 runs. Returns (kept, spawned, destroyed). Lamps with lights (night) are not adopted: a full
        respawn then."""
        import carla
        if self.light_bp or old.light_bp or self.radius > 0 or old.radius > 0:
            ids = [i for key in old.loaded for i in old.loaded[key]]
            self.client.apply_batch_sync([carla.command.DestroyActor(i) for i in ids], False)
            old.loaded = {}
            n0 = self.n
            self.update([])
            return 0, self.n - n0, len(ids)

        def key(sc, it):
            pr = it[7] if len(it) > 7 else (0.0, 0.0)
            return (sc.meshes[it[0]], round(it[1], 2), round(it[2], 2), round(it[3], 2), round(it[4], 1),
                    round(it[5], 3), round(pr[0], 1), round(pr[1], 1))
        pool = defaultdict(list)
        for its in old.cells.values():
            for it in its:
                aid = old.actor_of.get(id(it))
                if aid is not None:
                    pool[key(old, it)].append(aid)
        used, n0 = set(), self.n
        for ck, its in self.cells.items():
            if ck in self.loaded:
                continue
            ids, rest = [], []
            for it in its:
                lst = pool.get(key(self, it))
                if lst:
                    aid = lst.pop()
                    ids.append(aid)
                    used.add(aid)
                    self.actor_of[id(it)] = aid
                else:
                    rest.append(it)
            self.loaded[ck] = ids
            self.n += len(ids)
            if rest:
                self._spawn(ck, rest)
        spawned = self.n - n0 - len(used)
        drop = [i for ids in old.loaded.values() for i in ids if i not in used]
        if drop:
            self.client.apply_batch_sync([carla.command.DestroyActor(i) for i in drop], False)
        old.loaded, old.actor_of = {}, {}
        return len(used), spawned, len(drop)

    def take_at(self, x, y, reach=0.6):
        """Removes the item standing at (x, y) for good (its actor, if spawned, and from its cell): a parked car that
        drives away (livingcity.py). True when there was one."""
        import carla
        key = (int(x // self.cell), int(y // self.cell))
        for k in [key] + [(key[0] + i, key[1] + j) for i in (-1, 0, 1) for j in (-1, 0, 1) if i or j]:
            for it in self.cells.get(k, ()):
                if abs(it[1] - x) <= reach and abs(it[2] - y) <= reach:
                    self.cells[k] = [o for o in self.cells[k] if o is not it]
                    aid = self.actor_of.pop(id(it), None)
                    if aid is not None:
                        self.client.apply_batch([carla.command.DestroyActor(aid)])
                        for ids in self.loaded.values():
                            if aid in ids:
                                ids.remove(aid)
                                self.n -= 1
                                break
                    return True
        return False

    def _lit_cells(self, points):
        """Cells whose nearest part is within lights_radius_m of a point (all cells for radius_m 0)."""
        if self.radius <= 0 or self.lights_radius <= 0:
            return set(self.cells)
        out, r, c = set(), self.lights_radius, self.cell
        for p in points:
            k = int(r // c) + 1
            for i in range(int(p.x // c) - k, int(p.x // c) + k + 1):
                for j in range(int(p.y // c) - k, int(p.y // c) + k + 1):
                    if math.hypot(max(0.0, abs((i + 0.5) * c - p.x) - c / 2),
                                  max(0.0, abs((j + 0.5) * c - p.y) - c / 2)) <= r:
                        out.add((i, j))
        return out

    def failed_summary(self, top=5):
        """"" when nothing failed, else "; F failed (K meshes: the most refused ...; reasons ...)"."""
        if not self.n_failed:
            return ""
        worst = ", ".join(f"{p.rsplit('.', 1)[-1]} {n}" for p, n in self.failed.most_common(top))
        why = ", ".join(f"{r} {n}" for r, n in self.fail_reasons.most_common(2))
        return f"; {self.n_failed} refused ({len(self.failed)} meshes: {worst}; {why})"

    def destroy(self):
        import carla
        ids = [i for v in self.loaded.values() for i in v]
        if ids:
            self.client.apply_batch_sync([carla.command.DestroyActor(i) for i in ids], False)
        self.loaded, self.n = {}, 0
        self.lit, self.lamps, self.n_lights = set(), {}, 0
