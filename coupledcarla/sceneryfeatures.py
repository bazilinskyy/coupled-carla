"""Which scenery features a map's scenery.json was built with, and bringing an older one up to date before a trial.

scenery.json is written once, at map build time (`mapbuild --scenery`), and copied between machines with the map.
Placement code that came later never reaches it unless someone rebuilds it: on 2026-11-29 the re-filmed Shibuya,
Salamanca and Eindhoven twins showed plain facades although 162 generated signs had been cooked into the package
the night before, because their scenery.json files dated from 24 Nov, four days before generated signage
(signage.py, 2026-11-28). Nothing said so.

Now every scenery build stamps the features it ran (scenery.json "features": {name: version}, FEATURES below) and the
map's country ("place"), and before each trial `ensure()` (via mapbuild.scenery_for_server) compares the stamp with
the code's FEATURES. A file built before stamps existed is judged by what it holds (a feature's `infer`). A feature
the map lacks and would get (its `applies`) is, by `map.stale_scenery`:

- "rebuild" (default): added in place from an offline rebuild of the scenery (no network: only the map's cached
  real-world data in real/; a layer whose data is not cached is left out with a warning). A *layer* feature (items
  added by one build step, told apart by their provenance source) takes the rebuild's items of that layer only and
  keeps the rest of the old file as it is (snapped heights, the tree-climate swap, realism_check corrections, parked
  cars); the new items take the height offset their unchanged neighbours were snapped by (as tools/snap_scenery.py
  moves facade items), so tools/snap_scenery.py is needed again only for exact heights of pavement items and
  rooftop billboards (checked on three twins: within 0.9 m of a full rebuild snapped on the export, 95 %). An
  *in-place* feature (the tree climate) fixes the old items where they stand. The old file is kept as
  scenery.json.before-<features>.
- "warn": a WARNING line and the trial goes on with what the file has.
- "stop": the run stops and names the fix (`mapbuild --scenery`, then tools/snap_scenery.py on a baked level).

`python tools/scenery_features.py maps/*` (or experiment files) lists every map's missing features without CARLA;
`--fix` adds them as the trial would.

When a change to the scenery code needs every built map to get it (new placements, not a tweak), add or bump its
entry in FEATURES: name, version, since (the date of the change), what (one line for the log), how to tell its items
(sources: provenance sources, provenance.py; replaces: the older items it takes the place of), the cached data it
needs offline (needs), where it applies and how to recognise it in a file built before stamps (infer).
"""
from __future__ import annotations

import json
import statistics
import time
from contextlib import contextmanager
from pathlib import Path

LOCAL = 30.0        # m: unchanged items this close give a new item its height offset (as tools/snap_scenery.py)
AREA = 100.0        # m: else the median of its AREA m square
FLAT = ("wear", "puddle", "leaves", "marking", "surface", "grass")     # flat things have their own offsets (snap_scenery)
STANDING = ("tree", "bush", "lamp", "furniture")    # stood on the ground by snap_scenery: their shift is the ground's
# (not rooftop units, which go onto roofs, nor signs, which stay on the OpenDRIVE's heights)


def _on(sc, key):
    return sc.get(key, "auto") not in (False, "off", "false", None)


def _signage_applies(mc, sc, place):
    """Generated signage, screens and vertical signs: on baked twins (map.carla_level) unless both are off, or
    anywhere one of them is true."""
    if sc.get("signage") is True or sc.get("screens") is True:
        return True
    return bool(mc.get("carla_level")) and (_on(sc, "signage") or _on(sc, "screens"))


def _signage_infer(data, sources):
    """1 when a file built before stamps has generated signage (counts signage_*, or items of source signage)."""
    if any(str(k).startswith("signage_") for k in data.get("counts") or {}):
        return 1
    return 1 if "signage" in sources else 0


def _tree_infer(data, sources):
    """The tree climate version of a file built before stamps: 2 when its record says the palm-like broadleaves are
    out (built or fixed since 2026-11-29), 1 when it records the climate only, 0 when it does not; files with no trees
    to get wrong are up to date."""
    rec = data.get("tree_climate")
    if rec is not None:
        if isinstance(rec, dict) and rec.get("palm_like") == "none":
            return 3 if rec.get("sparse_plane") == "none" else 2
        return 1
    if any(isinstance(it, list) and len(it) > 6 and it[6] == "tree" for it in data.get("items") or ()):
        return 0
    return FEATURES["tree_climate"]["version"]


def _bikes_applies(mc, sc, place):
    """Parked bikes: wherever the scenery's parked_bikes is not off (thinned by the place's cycling outside NL)."""
    return sc.get("parked_bikes", "auto") not in (False, "off", None)


def _bikes_infer(data, sources):
    """1 when a file built before stamps has parked bikes (stands, facades, lamp posts: the first version); a
    CARLA 0.9.16 catalogue has no bike meshes: nothing to add there."""
    if str(data.get("catalog", "")).startswith("0.9"):
        return FEATURES["parked_bikes"]["version"]
    if any(str(k).startswith("bikes_") for k in data.get("counts") or {}):
        return 1
    return 1 if "parked_bikes" in sources else 0


def _lanes_infer(data, sources):
    """0 when a file built before stamps has furniture (never checked against the driving lanes), else up to date."""
    if any(isinstance(it, list) and len(it) > 6 and it[6] in LANE_KINDS for it in data.get("items") or ()):
        return 0
    return FEATURES["furniture_off_lanes"]["version"]


def _shelters_infer(data, sources):
    """0 when a file built before the stamp has a bus shelter, else up to date."""
    ids = {i for i, m in enumerate(data.get("meshes") or ()) if m.rsplit(".", 1)[-1] == "SM_BusStop"}
    if ids and any(isinstance(it, list) and it and it[0] in ids for it in data.get("items") or ()):
        return 0
    return FEATURES["shelters_along_kerb"]["version"]


def _kerb_infer(data, sources):
    """0 when a file built before stamps has road signs (never moved to the kerb), else up to date."""
    if any(isinstance(it, list) and len(it) > 6 and it[6] == "sign" for it in data.get("items") or ()):
        return 0
    return FEATURES["signs_at_kerb"]["version"]


def _ways_infer(data, sources):
    """Nothing to lower in a file without ground squares."""
    return 0 if data.get("ground_planes") else FEATURES["ground_under_ways"]["version"]


def _poles_infer(data, sources):
    """0 when a file built before stamps has lamps or trees (never checked against the cycle paths)."""
    if any(isinstance(it, list) and len(it) > 6 and it[6] in ("lamp", "tree") for it in data.get("items") or ()):
        return 0
    return FEATURES["poles_off_cycle_paths"]["version"]


def _on_map_applies(mc, sc, place):
    """Items off the map: wherever the map has a box and its projection (geo.net.xml, every built map)."""
    return bool(mc.get("bbox")) and (Path(mc.get("_mdir") or ".") / "geo.net.xml").exists()


def _on_map_infer(data, sources):
    """0 when a file built before stamps has street items (never checked against the map's box), else up to date."""
    if any(isinstance(it, list) and len(it) > 6 and it[6] in ON_MAP_KINDS for it in data.get("items") or ()):
        return 0
    return FEATURES["on_map"]["version"]


RENAMES = Path(__file__).parent / "data" / "asset_renames.json"


def renamed_names():
    """({old asset name: new asset name}, {old counts word: new}) of data/asset_renames.json: our own assets renamed
    to neutral names (no real brands, also not in asset names; Pavlo 2026-12-20)."""
    d = json.loads(RENAMES.read_text())
    names = {o.rsplit("/", 1)[-1]: n.rsplit("/", 1)[-1] for o, n in d["renamed"].items()}
    return names, dict(d.get("count_words") or {})


def renamed_fallbacks(meshes):
    """{new mesh path: old mesh path} for the renamed meshes among `meshes` (scenery.json "fallbacks"): a package
    cooked before the rename has them under the old name only (the spawner swaps a refused mesh for its fallback).
    Drop this once no package from before 2026-12-22 is in use."""
    d = json.loads(RENAMES.read_text())["renamed"]
    back = {n + "." + n.rsplit("/", 1)[-1]: o + "." + o.rsplit("/", 1)[-1] for o, n in d.items()}
    return {m: back[m] for m in meshes if m in back}


def _rename_str(s, names):
    for old, new in names.items():
        if old in s:
            s = s.replace(old, new)
    return s


def rename_assets(data):
    """Renames the renamed assets everywhere in a scenery.json's data (mesh paths, fallbacks, provenance) and the
    counts named after them, in place. Returns how many strings changed."""
    names, words = renamed_names()
    n = 0

    def walk(v):
        nonlocal n
        if isinstance(v, str):
            r = _rename_str(v, names)
            n += r != v
            return r
        if isinstance(v, list):
            return [walk(x) for x in v]
        if isinstance(v, dict):
            return {walk(k): walk(x) for k, x in v.items()}
        return v
    for k in list(data):
        if k not in ("counts", "fallbacks"):     # fallbacks: new name -> old name on purpose (renamed_fallbacks)
            data[k] = walk(data[k])
    counts = data.get("counts")
    if isinstance(counts, dict):
        new = {}
        for k, v in counts.items():
            r = _rename_str(_rename_str(k, names), words)
            n += r != k
            new[r] = new.get(r, 0) + v if isinstance(v, (int, float)) and r in new else v
        data["counts"] = new
    if n:       # a package from before the rename has the old names only: spawned under those there
        data["fallbacks"] = dict(data.get("fallbacks") or {}, **renamed_fallbacks(data.get("meshes") or ()))
    return n


def _wear_infer(data, sources):
    """0 when a file has asphalt's dark overlays (never checked against the surface under them), else up to date."""
    from .streetlook import ASPHALT_ONLY
    if any(str(m).rsplit("/", 1)[-1].split(".")[0] in ASPHALT_ONLY for m in data.get("meshes") or ()):
        return 0
    return FEATURES["wear_by_surface"]["version"]


def _names_infer(data, sources):
    """0 when a file holds an asset name that was renamed since (or a count named after one), else up to date."""
    names, words = renamed_names()
    text = json.dumps([data.get("meshes"), list(data.get("counts") or {})])     # not fallbacks: old names on purpose
    return 0 if any(o in text for o in list(names) + list(words)) else FEATURES["neutral_names"]["version"]


def _nl_applies(key):
    """A Dutch street detail (option key of map.scenery): on maps in the Netherlands unless that option is off."""
    return lambda mc, sc, place: (place or {}).get("iso3") == "NLD" and _on(sc, key)


def _shark_infer(data, sources):
    """1 when a file built before stamps has shark teeth (the first version: OSM give-way nodes only), else up to
    date (nothing of the kind to replace: a map outside the Netherlands, or a catalogue without the meshes)."""
    if "marking_shark_teeth" in (data.get("counts") or {}) or "lanes" in sources:
        return 1
    return FEATURES["shark_teeth"]["version"]


def _stands_infer(data, sources):
    """0 when a file built before stamps has BGT bike stands of the old kind (three hoops per 4 m), else up to
    date."""
    if "bgt-straatmeubilair" in sources and any("SM_CC_NL_Nietje_x" in m for m in data.get("meshes") or ()):
        return 0
    return FEATURES["bike_stands"]["version"]


def _trees_infer(data, sources):
    """0 when a file built before stamps has trees (planted before the register rules), else up to date."""
    if any(isinstance(it, list) and len(it) > 6 and it[6] == "tree" for it in data.get("items") or ()):
        return 0
    return FEATURES["trees"]["version"]


def _tree_layer(kind, tag):
    """The trees layer: every tree, and the bushes the park and wood fill planted with them."""
    src = tag[1] if len(tag) > 1 else ""
    return kind == "tree" or (kind == "bush" and str(src).startswith("fill_"))


def _grass_infer(data, sources):
    """0 when a file built before stamps has ground squares (no grass mats then), else up to date."""
    if any(isinstance(it, list) and len(it) > 6 and it[6] == "ground" for it in data.get("items") or ()):
        return 0
    return FEATURES["grass_blades"]["version"]


ROAD_MARKING_SOURCES = ("sumo_signals", "osm_turn_lanes", "lane_connections", "osm_crossing")


def _red_applies(mc, sc, place):
    """Red cycle-path strips (streetlook.red_cycle_*): generated maps in the Netherlands unless red_cycle is off (a
    twin has its red in the level or keeps its strips until it is re-baked)."""
    return (place or {}).get("iso3") == "NLD" and _on(sc, "red_cycle") and not mc.get("carla_level")


def _red_infer(data, sources):
    """0 when a file built before stamps has red strips (laid before they followed the path's shape), else up to
    date."""
    if any("_RedAsphalt" in str(m) for m in data.get("meshes") or ()):
        return 0
    return FEATURES["red_cycle_shape"]["version"]


def _marks_applies(mc, sc, place):
    """Stop lines, lane arrows, block crossings (roadmarks.py): every built map with a SUMO net, unless the scenery's
    road_markings option is off (props only where the catalogue has the meshes: CARLA 1.0)."""
    return _on(sc, "road_markings") and (Path(mc.get("_mdir") or ".") / "map.net.xml").exists()


def _marks_infer(data, sources):
    """Up to date when a file built before stamps has any road-marking item, else 0 (missing)."""
    return FEATURES["road_markings"]["version"] if set(ROAD_MARKING_SOURCES) & set(sources) else 0


def _stalls_applies(mc, sc, place):
    """Stall lines (stalllines.py): baked twins whose map folder has the twin's parking surfaces, unless the
    scenery's stall_lines option is off."""
    return bool(mc.get("carla_level")) and _on(sc, "stall_lines") and \
        (Path(mc.get("_mdir") or ".") / "twin_parking.json").exists()


def _stalls_infer(data, sources):
    """A file built before stamps has them when it holds items of source stall_grid."""
    return FEATURES["stall_lines"]["version"] if "stall_grid" in sources else 0


def ground_tops(data, cat):
    """The map's ground pieces as [(cx, cy, half_x, half_y, yaw, top_z, zx, zy, green)]: the top of each square at its
    centre and its slope (scenery.lay's plane), whether it is the grass mesh."""
    import math
    from .scenery import _axes, GRASS
    out = []
    for it in data.get("items") or ():
        if not it or len(it) < 7 or it[6] != "ground":
            continue
        entry = cat.by_name.get(_name(data, it))
        if entry is None:
            continue
        m, s, yaw = entry[1], float(it[5]), float(it[4])
        pitch, roll = (it[7] if len(it) > 7 and it[7] else (0.0, 0.0))
        X, Y, Z = _axes(pitch, yaw, roll)
        lx, ly, lz = s * m["off"][0], s * m["off"][1], s * (m["off"][2] + m["ext"][2])
        cx = float(it[1]) + lx * X[0] + ly * Y[0] + lz * Z[0]
        cy = float(it[2]) + lx * X[1] + ly * Y[1] + lz * Z[1]
        top = float(it[3]) + lx * X[2] + ly * Y[2] + lz * Z[2]
        out.append((cx, cy, s * m["ext"][0], s * m["ext"][1], math.radians(yaw), top,
                    math.tan(math.radians(pitch)), -math.tan(math.radians(roll)), _name(data, it) == GRASS))
    return out


GRASS_LIFT_M = 0.005    # a grass mat's base above the ground piece it lies on


def fit_grass(data, cat):
    """Grass mats (kind "grass") onto the file's own ground: each mat takes the height of the highest ground piece
    under its centre, and goes when that piece is not grass or there is none. A layer merged from an offline
    rebuild lays the mats on the rebuild's green squares, which need not be the old file's (other register data,
    snapped heights: eindhoven_centre 2026-12-13 had them 0.37 m under its lawn). Returns (kept, moved, dropped)."""
    import math
    tops = ground_tops(data, cat)
    cell = 20.0
    grid = {}
    for k, (cx, cy, hx, hy, *_r) in enumerate(tops):
        r = math.hypot(hx, hy)
        for i in range(int((cx - r) // cell), int((cx + r) // cell) + 1):
            for j in range(int((cy - r) // cell), int((cy + r) // cell) + 1):
                grid.setdefault((i, j), []).append(k)
    drop, kept, moved = [], 0, 0
    for n, it in enumerate(data.get("items") or ()):
        if not it or len(it) < 7 or it[6] != "grass":
            continue
        x, y = float(it[1]), float(it[2])
        best = None
        for k in grid.get((int(x // cell), int(y // cell)), ()):
            cx, cy, hx, hy, a, top, zx, zy, green = tops[k]
            u = (x - cx) * math.cos(a) + (y - cy) * math.sin(a)
            v = -(x - cx) * math.sin(a) + (y - cy) * math.cos(a)
            if abs(u) <= hx and abs(v) <= hy:
                z = top + zx * (x - cx) + zy * (y - cy)
                if best is None or z > best[0]:
                    best = (z, green)
        if best is None or not best[1]:
            drop.append(n)
            continue
        z = round(best[0] + GRASS_LIFT_M, 3)
        if abs(z - float(it[3])) > 0.01:
            moved += 1
        it[3] = z
        kept += 1
    if drop:
        drop_items(data, drop)
        data.setdefault("counts", {})["grass"] = kept
    return kept, moved, len(drop)


FEATURES = {
    "road_markings": {
        "version": 1, "since": "2026-12-12", "kind": "layer",
        "what": "stop lines at signals and stop signs, lane arrows from OSM turn:lanes (else the lane's SUMO "
                "connections, at signals) and block/dash crossings on maps without baked ones, in the country's "
                "marking style (roadmarks.py)",
        "sources": ROAD_MARKING_SOURCES, "replaces": (),
        "counts": ("marking_stop_line", "marking_arrow", "marking_crossing_blocks"),
        "needs": (),
        "applies": _marks_applies, "infer": _marks_infer,
    },
    "stall_lines": {
        "version": 1, "since": "2026-12-22", "kind": "layer",
        "what": "white side lines on every stall of a baked twin's plain car parks (the twin's own parking surfaces, "
                "twin_parking.json; the parked cars' stall grid; stalllines.py)",
        "sources": ("stall_grid",), "replaces": (),
        "counts": ("marking_stall_line",),
        "needs": ("real/osm_parking.json", "twin_parking.json"),
        "applies": _stalls_applies, "infer": _stalls_infer,
    },
    "red_cycle_shape": {
        "version": 2, "since": "2026-12-24", "kind": "layer",
        "what": "red cycle-path strips that follow the path: a BGT cycle path's bends, forks and crossing pieces in "
                "straight bits with narrower strips side by side, and narrower strips on a cycle lane's bends (no "
                "wedges over verges; streetlook.red_cycle_paths, red_cycle_lanes), each with the road's slope (2: level "
                "strips let the road through as grey rectangles; streetlook.lay_red)",
        "sources": ("bgt_fietspad", "cycle_lane"), "replaces": (),
        "replaces_items": (("streetlook", "_RedAsphalt"),),
        "counts": ("surface_red_cycle",),
        "needs": ("real/bgt.json",),
        "applies": _red_applies, "infer": _red_infer,
    },
    "grass_blades": {
        "version": 1, "since": "2026-12-13", "kind": "layer",
        "what": "grass blades on the verges: tools/street_props.py's grass mats on the green ground squares within "
                "streetlook.GRASS_BAND_M of a carriageway, off every lane, loaded within near_radius_m "
                "(streetlook.grass_mats; CARLA 1.0 with the CoupledCarla content)",
        "sources": ("grass_blades",), "replaces": (),
        "counts": ("grass",),
        "needs": ("real/osm_scenery.json",),
        "applies": lambda mc, sc, place: not mc.get("carla_level") and sc.get("ground", True) is not False
        and _on(sc, "grass_blades"),
        "infer": _grass_infer, "fit": fit_grass,
    },
    "shark_teeth": {
        "version": 2, "since": "2026-12-12", "kind": "layer",
        # 1: OSM give-way nodes only (the NDW register's B6 signs were never read: their code is in "c")
        "what": "shark teeth at every give-way point: the NDW register's B6 signs on the lane of their traffic's "
                "direction (cycle paths too) and OSM's give-way nodes (streetlook.shark_teeth)",
        "sources": ("ndw_b6", "osm_give_way"), "replaces": ("lanes",),
        "counts": ("marking_shark",),
        "needs": ("real/osm_scenery.json",),
        "applies": _nl_applies("shark_teeth"), "infer": _shark_infer,
    },
    "bike_stands": {
        "version": 1, "since": "2026-12-12", "kind": "layer",
        "what": "the BGT's bike stands in rows one by one where the municipality registered them, turned along the row "
                "(bgt.row_yaws), not one three-hoop stand per 4 m turned to the road",
        "sources": ("bgt-fietsenrek",), "replaces": (),
        "replaces_items": (("bgt-straatmeubilair", "SM_CC_NL_Nietje_x"),),
        "counts": (),
        "needs": ("real/bgt.json",),
        "applies": _nl_applies("furniture"), "infer": _stands_infer,
    },
    "signage": {
        "version": 1, "since": "2026-11-28", "kind": "layer",
        "what": "generated shop signage and advertising (signage.py), screens and vertical signs (screens.py)",
        "sources": ("signage", "screens"), "replaces": ("shop_signs",),
        "counts": ("signage_", "screens_", "signs_vertical", "shop_signs"),
        "needs": ("real/osm_streetlife.json",),
        "applies": _signage_applies, "infer": _signage_infer,
    },
    "parked_bikes": {
        "version": 7, "since": "2026-12-20", "kind": "layer",   # 3: a bike park's share of the bikes capped
        # 4: country profiles (Japan: in the station bike parks, not loose near stations), CARLA's e-bike and road
        # bike, no indoor bike parks, none in crosswalks, doors or cycle tracks, a walkway left free, angled rows
        # 5: no two bikes clip (racks a bike every 0.5 m, every other one staggered, rows nose to nose with aisles;
        # BikeSpace), none off the map's ground (outside its box or away from its other scenery: ground_cover)
        # 6: in the BGT's bike stands where they stand (bike_stands)
        # 7: rows a bike every 0.70 m (CROW: 0.65 m at one level), stand bikes resting on their hoop (never in it),
        # none reaching into a building (the twin's own footprints too), city e-bikes (18 %), no three alike in a row
        "what": "parked bikes: OSM bike parks filled to their capacity, campus buildings' racks, every place by its "
                "country's profile and cycling, out of crosswalks, doors and cycle tracks, never clipping each other "
                "or off the map's ground (streetlife.parked_bikes; "
                "version 1: Dutch stands, facades and lamp posts only)",
        "sources": ("parked_bikes",), "replaces": (),
        "counts": ("bikes_",),
        "needs": ("real/osm_streetlife.json", "real/landuse.json"),
        "applies": _bikes_applies, "infer": _bikes_infer,
    },
    "trees": {
        "version": 1, "since": "2026-12-12", "kind": "layer",
        "what": "trees from the city's tree register where it has one (treeregisters.py: Eindhoven, Amsterdam, NYC, "
                "Helsinki, Lyon, Tokyo), sized by its height, crown and trunk or the genus's form; OSM trees, tree rows "
                "and park fill that are the register's trees left out. Opt-in: map.scenery.tree_registers: true "
                "(after tools/tree_registers.py fetch); off by default since rounds r77t-r77w (README)",
        "sources": (), "select": _tree_layer, "replaces": (),
        "counts": ("tree", "canopy_cover", "fill_left_to_register"),
        "needs": ("real/osm_scenery.json", "real/tree_registers.json"),
        "applies": lambda mc, sc, place: sc.get("tree_registers") is True and sc.get("trees", True) is not False,
        "infer": _trees_infer,
    },
    "tree_climate": {
        "version": 3, "since": "2026-11-28", "kind": "in_place",      # 2 (2026-11-29): no palm-like broadleaves;
        # 3 (2026-12-12): nor the sparse, yellow-brown SM_PlatanusBase01_C (treeclimate.PALM_LIKE)
        "what": "trees that fit the climate: no palms or umbrella pines where winters are cold, and no broadleaves "
                "that read as palms from a drone (treeclimate.py)",
        "applies": lambda mc, sc, place: True, "infer": _tree_infer,
    },
    "shelters_along_kerb": {
        "version": 1, "since": "2026-12-24", "kind": "in_place",
        "what": "bus shelters stand along the kerb, open to the road: CARLA 1.0's SM_BusStop is turned by 90 degrees "
                "against 0.9.16's, so they stood across the pavement (shelters.py)",
        "applies": lambda mc, sc, place: True, "infer": _shelters_infer,
    },
    "furniture_off_lanes": {
        "version": 2, "since": "2026-12-24", "kind": "in_place",
        "what": "no furniture in a lane cars or buses drive on: benches, bins, containers, bus shelters, parked bikes, "
                "A-boards and banners whose footprint reaches more than LANE_MARGIN into one are taken out "
                "(clear_lanes; bus lanes, OpenDRIVE's \"restricted\", since version 2)",
        "applies": lambda mc, sc, place: True, "infer": _lanes_infer,
    },
    "signs_at_kerb": {
        "version": 1, "since": "2026-12-12", "kind": "in_place",
        "what": "road signs beside the carriageway they face: a post more than signkerb.STRIP_M past its "
                "carriageway's (or cycle path's) edge, out in the walking width, or on a cycle path, moves to the "
                "kerb strip (signkerb.fix_items)",
        "applies": lambda mc, sc, place: True, "infer": _kerb_infer,
    },
    "ground_under_ways": {
        "version": 1, "since": "2026-12-24", "kind": "in_place",
        "what": "the ground squares lie under every lane of the map: until now only under the driving lanes, so cycle "
                "paths, bus lanes and footways ran under grass or paving (pathground.py); what stands on a lowered "
                "square goes down with it",
        "applies": lambda mc, sc, place: not mc.get("carla_level") and sc.get("ground", True) is not False,
        "infer": _ways_infer,
    },
    "poles_off_cycle_paths": {
        "version": 2, "since": "2026-12-24", "kind": "in_place",
        "what": "lamp posts and trees beside the cycle path: one a register put on its edge moves up to "
                "trackside.MOVE_M off it (2: one standing on the path itself up to ON_MOVE_M), never onto a carriageway, a "
                "walking line or into a building, nor within 0.5 m of a crossing or a door "
                "(trackside.fix_items)",
        "applies": lambda mc, sc, place: True, "infer": _poles_infer,
    },
    "wear_by_surface": {
        "version": 1, "since": "2026-12-23", "kind": "in_place",
        "what": "asphalt's cracks, patches, oil, gutter grime and puddles on asphalt only, never on bricks or setts "
                "(OSM surface, the BGT's open paving), and gutter grime at a kerb only, not on the line of a parking "
                "or cycle lane (streetlife.misplaced_wear)",
        "applies": lambda mc, sc, place: True, "infer": _wear_infer,
    },
    "neutral_names": {
        "version": 1, "since": "2026-12-22", "kind": "in_place",
        "what": "our own assets renamed to neutral names (data/asset_renames.json: no real brand in an asset name), "
                "mesh paths and counts renamed to them (rename_assets)",
        "applies": lambda mc, sc, place: True, "infer": _names_infer,
    },
    "on_map": {
        "version": 2, "since": "2026-12-20", "kind": "in_place",     # 2: shared bikes too (a GBFS dock 90 m south
        # of the Amsterdam twin's box stood 20 bikes on the bare plain: gbfs.MARGIN_DEG keeps docks just outside it)
        "what": "no street item off the map's ground: trees, bushes, lamps, furniture, signs, shared bikes and ground decals "
                "outside the map's box (ON_MAP_MARGIN m in) are taken out; OSM's parks and woods are fetched a "
                "little beyond it and their fill trees stood on the bare plain past a twin's edge (clear_off_map)",
        "applies": _on_map_applies, "infer": _on_map_infer,
    },
}


def stamp():
    """scenery.json "features" of a build with this code."""
    return {k: f["version"] for k, f in FEATURES.items()}


def _sources(data):
    from . import provenance
    return {t[1] for t in provenance.of_items(data) if t and len(t) > 1}


def have(data):
    """{feature: version} a scenery.json has: its stamp, else what its contents show (files built before stamps)."""
    if isinstance(data.get("features"), dict):
        return {k: int(v) for k, v in data["features"].items()}
    src = _sources(data)
    return {k: f["infer"](data, src) for k, f in FEATURES.items()}


def place_of(data, mc, mdir):
    """{"iso3": ...} of the map, offline: the build's stamp, else the cached country lookup, else the nearest CROWD
    locality within 150 km (crowdpeds.locate without its network step)."""
    if isinstance(data.get("place"), dict):
        return data["place"]
    try:
        from . import crowdpeds
        named = crowdpeds.country_code(((mc.get("_cfg") or {}).get("city") or {}).get("country"))
        if named:
            return {"iso3": named}
        cache = Path(mdir) / "real" / "crowdpeds_country.json"
        if cache.exists():
            iso2 = json.loads(cache.read_text()).get("iso2")
            if iso2 and crowdpeds.country_code(iso2):
                return {"iso3": crowdpeds.country_code(iso2)}
        bbox = mc.get("bbox")
        if bbox:
            iso3, km = crowdpeds.nearest_place((bbox[0] + bbox[2]) / 2, (bbox[1] + bbox[3]) / 2)
            if iso3 and km <= 150:
                return {"iso3": iso3}
    except Exception:  # noqa: BLE001 - unknown country: the features that need one say so
        pass
    return {"iso3": None}


def status(data, mc, mdir):
    """[(feature, have, want)] of the features the file lacks (or has in an older version) that would apply to the
    map."""
    sc = mc.get("scenery") or {}
    got = have(data)
    place = place_of(data, mc, mdir)
    out = []
    for k, f in FEATURES.items():
        if got.get(k, 0) >= f["version"]:
            continue
        try:
            applies = f["applies"](mc, sc, place)
        except Exception:  # noqa: BLE001
            applies = True
        if applies:
            out.append((k, got.get(k, 0), f["version"]))
    return out


def describe(missing, data):
    built = data.get("built") or "before feature stamps (2026-11-29)"
    parts = [f"{k} (since {FEATURES[k]['since']}: {FEATURES[k]['what']})" for k, _h, _w in missing]
    return f"scenery.json (built {built}) lacks " + "; ".join(parts)


@contextmanager
def no_network():
    """requests and urllib refuse to connect inside: a rebuild at trial start uses only the cached data."""
    import urllib.request
    orig_open = urllib.request.urlopen

    def refuse(*a, **k):
        raise OSError("offline: no downloads while bringing the scenery up to date before a trial")
    urllib.request.urlopen = refuse
    try:
        import requests
    except ImportError:     # pragma: no cover - requests is a dependency
        requests = None
    orig_req = requests.Session.request if requests is not None else None
    if requests is not None:
        def refuse_req(self, method, url, *a, **k):
            raise requests.ConnectionError(f"offline: {method} {url} not fetched while bringing the scenery up "
                                           f"to date before a trial")
        requests.Session.request = refuse_req
    try:
        yield
    finally:
        urllib.request.urlopen = orig_open
        if requests is not None:
            requests.Session.request = orig_req


# --- merging a layer -------------------------------------------------------------------------------------------

def drop_items(data, drop):
    """Take items out of scenery.json and renumber what points at them: lamp_night and leaf rows start with an
    item index, prov["items"] has one entry per item."""
    drop = set(drop)
    if not drop:
        return
    new = {}
    for i in range(len(data["items"])):
        if i not in drop:
            new[i] = len(new)
    data["items"] = [it for i, it in enumerate(data["items"]) if i not in drop]
    for key in ("lamp_night", "leaf"):
        if data.get(key):
            data[key] = [[new[r[0]]] + list(r[1:]) for r in data[key] if r[0] in new]
    pv = data.get("prov")
    if isinstance(pv, dict) and isinstance(pv.get("items"), list):
        pv["items"] = [v for i, v in enumerate(pv["items"]) if i not in drop]


def _name(data, it):
    return data["meshes"][it[0]].rsplit(".", 1)[-1]


def _key(data, it):
    return (it[6], _name(data, it), round(float(it[1]), 1), round(float(it[2]), 1))


def height_offsets(old, new, skip):
    """Where the old file's items were moved in height after the build (tools/snap_scenery.py on a baked level):
    old z - rebuilt z of the items both have (same kind, mesh and spot) that stand or lie on the ground,
    [(x, y, dz, flat)]. skip: sources of the layers being replaced (not compared)."""
    from . import provenance
    otags, ntags = provenance.of_items(old), provenance.of_items(new)
    z_of = {}
    skipped = skip if callable(skip) else (lambda it, t: len(t) > 1 and t[1] in skip)
    for it, t in zip(old["items"], otags):
        if it is not None and not skipped(it, t):
            z_of.setdefault(_key(old, it), float(it[3]))
    out = []
    for it, t in zip(new["items"], ntags):
        if it is None or skipped(it, t) or it[6] not in STANDING + FLAT:
            continue
        z = z_of.get(_key(new, it))
        if z is not None:
            out.append((float(it[1]), float(it[2]), z - float(it[3]), it[6] in FLAT))
    return out


class Offsets:
    """The height offset at a point: the median of the compared items within LOCAL m (same flat group), else of its
    AREA m square, else of all, else 0."""

    def __init__(self, pts):
        self.local, self.area, self.all = {}, {}, {}
        for x, y, d, flat in pts:
            self.local.setdefault((flat, int(x // LOCAL), int(y // LOCAL)), []).append((x, y, d))
            self.area.setdefault((flat, int(x // AREA), int(y // AREA)), []).append(d)
            self.all.setdefault(flat, []).append(d)
        self.area = {k: statistics.median(v) for k, v in self.area.items()}
        self.all = {k: statistics.median(v) for k, v in self.all.items()}

    def at(self, x, y, flat=False):
        kx, ky = int(x // LOCAL), int(y // LOCAL)
        ds = [d for dx in (-1, 0, 1) for dy in (-1, 0, 1) for px, py, d in self.local.get((flat, kx + dx, ky + dy), ())
              if (px - x) ** 2 + (py - y) ** 2 <= LOCAL ** 2]
        if ds:
            return statistics.median(ds)
        a = self.area.get((flat, int(x // AREA), int(y // AREA)))
        if a is not None:
            return a
        return self.all.get(flat, self.all.get(not flat, 0.0))


ROW_LINK = 1.2      # m: new items this close stand in one row (a bike rack, a row against a facade) and share an offset


def row_offsets(pts):
    """The height offsets [(x, y, offset, flat)] -> one per item, the items of a row sharing their median: each item's
    own offset (Offsets.at, a median over 30 m) can jump between neighbours where the compared items are on two
    levels, and in the TU/e twin's rebuild (2026-12-07) 35 parked bikes stood 0.2-0.5 m above or below a bike within
    1 m of them (5 in the rebuild itself, on steps), two pairs clipping. A row is a chain of items ROW_LINK apart (same
    flat group) no more than LOCAL across; a longer chain keeps its own offsets."""
    n = len(pts)
    parent = list(range(n))

    def root(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i
    grid = {}
    for i, (x, y, _d, flat) in enumerate(pts):
        grid.setdefault((flat, int(x // ROW_LINK), int(y // ROW_LINK)), []).append(i)
    for i, (x, y, _d, flat) in enumerate(pts):
        kx, ky = int(x // ROW_LINK), int(y // ROW_LINK)
        for a in (-1, 0, 1):
            for b in (-1, 0, 1):
                for j in grid.get((flat, kx + a, ky + b), ()):
                    if j > i and (pts[j][0] - x) ** 2 + (pts[j][1] - y) ** 2 <= ROW_LINK ** 2:
                        parent[root(j)] = root(i)
    rows = {}
    for i in range(n):
        rows.setdefault(root(i), []).append(i)
    out = [p[2] for p in pts]
    for members in rows.values():
        if len(members) < 2:
            continue
        xs, ys = [pts[i][0] for i in members], [pts[i][1] for i in members]
        if max(xs) - min(xs) > LOCAL or max(ys) - min(ys) > LOCAL:
            continue
        d = statistics.median(pts[i][2] for i in members)
        for i in members:
            out[i] = d
    return out


def merge_layer(old, new, feature):
    """Put the rebuilt file's items of a layer feature into the old file (in place): the old items of that layer
    and the ones it replaces go, the rebuilt ones come with the height offset of their unchanged neighbours.
    Returns a summary {added, removed, by_mesh_family, offset_median_m, compared}."""
    from . import provenance
    f = FEATURES[feature]
    layer, gone = set(f["sources"]), set(f["sources"]) | set(f.get("replaces", ()))
    sel = f.get("select")       # a layer told by kind and provenance (the trees), not by its sources alone
    if sel is not None:
        def in_layer(it, t):
            return it is not None and len(it) > 6 and sel(it[6], t)
        in_gone = in_layer
    else:
        def in_layer(it, t):
            return len(t) > 1 and t[1] in layer

        def in_gone(it, t):
            return len(t) > 1 and t[1] in gone
    otags = provenance.of_items(old)
    if not isinstance(old.get("prov"), dict) or len(old["prov"].get("items", [])) != len(old["items"]):
        old["prov"] = provenance.encode(old["items"], {id(it): tuple(t) for it, t in zip(old["items"], otags)})
    by_mesh = tuple(f.get("replaces_items", ()))     # (source, mesh name part): older items of a shared source
    drop = [i for i, (it, t) in enumerate(zip(old["items"], otags)) if in_gone(it, t) or (len(t) > 1 and any(
        t[1] == src and it is not None and part in old["meshes"][it[0]] for src, part in by_mesh))]
    removed_kinds = {}
    for i in drop:
        it = old["items"][i]
        if it is not None:
            removed_kinds[it[6]] = removed_kinds.get(it[6], 0) + 1
    drop_items(old, drop)
    offs = Offsets(height_offsets(old, new, in_gone if sel is not None else gone))
    keys = [tuple(k) for k in old["prov"]["keys"]]
    path_index = {p: i for i, p in enumerate(old["meshes"])}
    ntags = provenance.of_items(new)
    added, families, shifts = 0, {}, []
    counts = old.setdefault("counts", {})
    mine = [(i, it, t) for i, (it, t) in enumerate(zip(new["items"], ntags)) if it is not None and in_layer(it, t)]
    new_leaf = {r[0]: r for r in new.get("leaf") or ()}       # the deciduous trees' autumn and bare stand-ins
    ds = row_offsets([(float(it[1]), float(it[2]), offs.at(float(it[1]), float(it[2]), it[6] in FLAT), it[6] in FLAT)
                      for _i, it, _t in mine])

    def mesh_of(path):
        if path not in path_index:
            path_index[path] = len(old["meshes"])
            old["meshes"].append(path)
        return path_index[path]
    for (ni, it, t), d in zip(mine, ds):
        path = new["meshes"][it[0]]
        item = [mesh_of(path)] + list(it[1:])
        # (to the millimetre, as scenery.Placer.add: whole centimetres ate a red strip's 5 mm over the road, so grey
        # rectangles of it showed through on Vestdijk, 2026-12-24)
        item[3] = round(float(it[3]) + d, 3)
        old["items"].append(item)
        if ni in new_leaf:      # [item, autumn mesh (-1 none), scale, dx, dy, dz, bare mesh, scale, dx, dy, dz]
            r = list(new_leaf[ni])
            r[0] = len(old["items"]) - 1
            for j in (1, 6):
                r[j] = -1 if r[j] < 0 else mesh_of(new["meshes"][r[j]])
            if not isinstance(old.get("leaf"), list):
                old["leaf"] = []
            old["leaf"].append(r)
        tag = tuple(t)
        if tag not in keys:
            keys.append(tag)
        old["prov"]["items"].append(keys.index(tag))
        counts[it[6]] = counts.get(it[6], 0) + 1
        fam = "_".join(path.rsplit(".", 1)[-1].split("_")[:4])
        families[fam] = families.get(fam, 0) + 1
        shifts.append(d)
        added += 1
    old["prov"]["keys"] = [list(k) for k in keys]
    for kind, n in removed_kinds.items():
        counts[kind] = max(0, counts.get(kind, 0) - n)
    for k in [k for k in counts if any(str(k).startswith(p) for p in f.get("counts", ()))]:
        del counts[k]
    for k, v in (new.get("counts") or {}).items():
        if any(str(k).startswith(p) for p in f.get("counts", ())):
            counts[k] = v
    fb = dict(old.get("fallbacks") or {})
    for path, alt in (new.get("fallbacks") or {}).items():
        if path in path_index and path not in fb:
            fb[path] = alt
    if fb:
        old["fallbacks"] = fb
    return {"added": added, "removed": len(drop), "families": dict(sorted(families.items(), key=lambda kv: -kv[1])),
            "offset_median_m": round(statistics.median(shifts), 2) if shifts else 0.0,
            "compared": sum(len(v) for v in offs.local.values())}


# --- furniture off the driving lanes ---------------------------------------------------------------------------
# Furniture was placed where its spot (a point and four points 0.2 m around it) was off the lanes, whatever its size:
# twin_salamanca's re-film (2026-12-05) had a turning BMW drive up a 1.8 m glass container standing on its lane
# (SM_RecycleGlass, 18 m/s2 swerve, QA blocked the clip). The four twins had 63-264 furniture items each reaching
# more than 0.1 m into a driving lane, bus shelters and banners over its middle. Now each item's whole footprint
# (its mesh's bounding box, turned) is tested against the lanes at its own level, at build time and on older files.

ON_MAP_KINDS = ("tree", "bush", "lamp", "furniture", "sign", "wear", "puddle", "leaves", "marking", "shared")
# street items: they stand on the map's own ground, which ends at its box (a twin's ground tiles, a generated map's
# ground grid); water, quays, port structures and the far ring reach past it on purpose and are not in this list
ON_MAP_MARGIN = 1.0     # m inside the map's box a street item's spot keeps


def box_inside(to_carla, bbox, margin=ON_MAP_MARGIN):
    """(x, y) -> True inside the map's box (bbox [south, west, north, east]; to_carla: (lat, lon) -> CARLA (x, y),
    geo.Geo.to_carla) shrunk by margin m."""
    corners = [to_carla(la, lo) for la, lo in ((bbox[0], bbox[1]), (bbox[0], bbox[3]), (bbox[2], bbox[3]),
                                               (bbox[2], bbox[1]))]
    try:
        from shapely.geometry import Point, Polygon
        from shapely.prepared import prep
        poly = Polygon(corners).buffer(-margin)
        g = prep(poly) if not poly.is_empty else None

        def inside(x, y):
            return g is not None and g.contains(Point(x, y))
    except ImportError:         # the box's bounds (the map's box is nearly square to CARLA's axes)
        xs, ys = [c[0] for c in corners], [c[1] for c in corners]

        def inside(x, y):
            return min(xs) + margin <= x <= max(xs) - margin and min(ys) + margin <= y <= max(ys) - margin
    return inside


def off_map(data, to_carla, bbox, margin=ON_MAP_MARGIN, kinds=ON_MAP_KINDS):
    """Indices of the street items (kinds) standing outside the map's box (bbox [south, west, north, east]; to_carla:
    (lat, lon) -> CARLA (x, y), geo.Geo.to_carla) shrunk by margin m."""
    inside = box_inside(to_carla, bbox, margin)
    return [i for i, it in enumerate(data.get("items") or ())
            if isinstance(it, list) and len(it) > 6 and it[6] in kinds and not inside(it[1], it[2])]


def clear_off_map(data, to_carla, bbox, margin=ON_MAP_MARGIN):
    """Takes the street items off the map's ground out of scenery.json (in place) and counts them (counts "off_map").
    Returns (taken out, {kind: n})."""
    hit = off_map(data, to_carla, bbox, margin)
    kinds = {}
    for i in hit:
        k = data["items"][i][6]
        kinds[k] = kinds.get(k, 0) + 1
    drop_items(data, hit)
    counts = data.setdefault("counts", {})
    for k in kinds:
        if k in counts:
            counts[k] = sum(1 for it in data["items"] if isinstance(it, list) and len(it) > 6 and it[6] == k)
    if hit:
        counts["off_map"] = counts.get("off_map", 0) + len(hit)
    return len(hit), dict(sorted(kinds.items(), key=lambda kv: -kv[1]))


LANE_KINDS = ("furniture",)     # free-standing street things; trees and lamps have canopies and arms over the road
LANE_MARGIN = 0.3               # m into a lane that is still a kerb's overhang (as buildings: scenery.footprint_clear)


def footprint(cat, data, it):
    """The shapely rectangle an item's mesh covers (bounding box at its scale and yaw, tilt ignored), or None when
    the catalogue lacks the mesh."""
    import math
    from .placement import rect
    entry = cat.by_name.get(_name(data, it))
    if entry is None:
        return None
    m, s, r = entry[1], float(it[5]), math.radians(float(it[4]))
    ox, oy = s * m["off"][0], s * m["off"][1]
    cx = float(it[1]) + ox * math.cos(r) - oy * math.sin(r)
    cy = float(it[2]) + ox * math.sin(r) + oy * math.cos(r)
    return rect(cx, cy, 2 * s * m["ext"][0], 2 * s * m["ext"][1], float(it[4]))


def in_lanes(data, cat, lanes, margin=LANE_MARGIN, kinds=LANE_KINDS):
    """[(index, depth m)] of the items of `kinds` whose footprint a lane of `lanes` (placement.LanePoints, with
    heights) reaches into by more than margin."""
    out = []
    for i, it in enumerate(data["items"]):
        if not isinstance(it, list) or len(it) < 7 or it[6] not in kinds:
            continue
        poly = footprint(cat, data, it)
        if poly is None:
            continue
        d = lanes.depth(poly, z=float(it[3]))
        if d > margin:
            out.append((i, round(d, 2)))
    return out


def clear_lanes(data, cat, lanes, margin=LANE_MARGIN):
    """Takes the furniture standing in a lane out of scenery.json (in place) and counts it (counts
    "furniture_in_lane"). Returns (taken out, {mesh: n} of the five commonest)."""
    hit = in_lanes(data, cat, lanes, margin)
    names = {}
    for i, _d in hit:
        n = _name(data, data["items"][i])
        names[n] = names.get(n, 0) + 1
    drop_items(data, [i for i, _d in hit])
    counts = data.setdefault("counts", {})
    for k in LANE_KINDS:
        counts[k] = sum(1 for it in data["items"] if isinstance(it, list) and len(it) > 6 and it[6] == k)
    if hit:
        counts["furniture_in_lane"] = counts.get("furniture_in_lane", 0) + len(hit)
    return len(hit), dict(sorted(names.items(), key=lambda kv: -kv[1])[:5])


def drive_lanes(mdir, name=None):
    """placement.LanePoints of the lanes cars and buses drive on (shelters.drives), with heights, from the map's
    OpenDRIVE itself: carla.Map.generate_waypoints knows driving lanes only, so a bus lane had no furniture rule."""
    from . import shelters
    from .placement import LanePoints
    return LanePoints([q[:4] for q in shelters.lanes_of(str(Path(mdir) / "map.xodr"),
                                                          buses=shelters.bus_lanes(mdir))])


def kerb_lookups(mdir, name=None):
    """signkerb.fix_items' nearest_lane, on_lane (the map's OpenDRIVE, carla.Map offline: no server) and on_cycle
    (its cycle paths the OpenDRIVE lacks, or None)."""
    import carla
    from . import signkerb
    xodr = Path(mdir) / "map.xodr"
    lanes = signkerb.carla_lookups(carla.Map(name or Path(mdir).name, xodr.read_text(encoding="utf-8")), carla)
    return (*lanes, signkerb.cycle_lookup(mdir))


def map_projection(mdir):
    """(lat, lon) -> CARLA (x, y) of the built map (its geo.net.xml, geo.Geo)."""
    from .geo import Geo
    return Geo(Path(mdir) / "geo.net.xml").to_carla


def fix_in_place(feature, data, mc, mdir, log=print):
    """An in-place feature on the old items. Returns a log phrase."""
    if feature == "tree_climate":
        from . import scenery, treeclimate
        bbox = mc.get("bbox")
        if not bbox:
            raise ValueError("the map has no bbox (meta.json)")
        lat, lon = (bbox[0] + bbox[2]) / 2, (bbox[1] + bbox[3]) / 2
        clim = treeclimate.for_place(lat, lon, Path(mdir) / "real" / "climate.json", fetch=False)
        n = treeclimate.fix_items(data, scenery.Catalog(data["catalog"]), clim)
        data["tree_climate"] = dict(clim.as_dict(), palm_like="none", sparse_plane="none")
        return f"tree climate ({clim.coldest_c} C, {clim.source}): {n} trees swapped"
    if feature == "shelters_along_kerb":
        from . import odroutline, scenery, shelters
        return shelters.phrase(shelters.fix_items(data, scenery.Catalog(data["catalog"]), odroutline.parse(
            str(Path(mdir) / "map.xodr"))[0], shelters.cycle_paths(mdir), shelters.bus_lanes(mdir)))
    if feature == "furniture_off_lanes":
        from . import scenery
        n, names = clear_lanes(data, scenery.Catalog(data["catalog"]), drive_lanes(mdir, mc.get("name")))
        return (f"furniture off the lanes of cars and buses: {n} items reaching more than {LANE_MARGIN} m into one taken out"
                + (f" ({', '.join(f'{k} {v}' for k, v in names.items())})" if names else ""))
    if feature == "signs_at_kerb":
        from . import signkerb
        if not any(isinstance(it, list) and len(it) > 6 and it[6] == "sign" for it in data.get("items") or ()):
            return "road signs at the kerb: no road signs"
        nearest, on_lane, *rest = kerb_lookups(mdir, mc.get("name"))
        n = signkerb.fix_items(data, nearest, on_lane, iso3=(data.get("place") or {}).get("iso3"),
                               on_cycle=rest[0] if rest else None)
        return f"road signs at the kerb: {n} posts moved from the walking width to the kerb strip"
    if feature == "ground_under_ways":
        from . import pathground, scenery
        n = pathground.fix_items(data, scenery.Catalog(data["catalog"]), pathground.lane_points(
            Path(mdir) / "map.xodr", version=data["catalog"]))
        return (f"ground under every way: {n['lowered']} squares lowered and {n['split']} split under cycle paths, bus "
                f"lanes and footways, {n['moved']} things on them moved down")
    if feature == "poles_off_cycle_paths":
        from . import trackside
        return f"lamp posts and trees on the cycle paths: {trackside.fix_items(data, mdir)}"
    if feature == "wear_by_surface":
        import carla
        from .streetlife import misplaced_wear
        from .streetlook import stone_paved
        cmap = carla.Map(mc.get("name") or Path(mdir).name, (Path(mdir) / "map.xodr").read_text(encoding="utf-8"))

        def lane_at(x, y):
            return cmap.get_waypoint(carla.Location(x=x, y=y), project_to_road=False, lane_type=carla.LaneType.Driving)
        bad = misplaced_wear(data["items"], data["meshes"], lane_at, stone_paved(mdir, map_projection(mdir)),
                             bool(mc.get("lefthand")))
        names = {}
        for i in bad:
            n = _name(data, data["items"][i])
            names[n] = names.get(n, 0) + 1
        drop_items(data, bad)
        data.setdefault("counts", {})["wear_misplaced"] = len(bad)
        return (f"road wear by surface: {len(bad)} asphalt overlays on brick or beside a parking lane taken out"
                + (f" ({', '.join(f'{k} {v}' for k, v in sorted(names.items()))})" if names else ""))
    if feature == "on_map":
        bbox = mc.get("bbox")
        if not bbox:
            raise ValueError("the map has no bbox (meta.json)")
        n, kinds = clear_off_map(data, map_projection(mdir), bbox)
        return (f"street items off the map's ground: {n} outside its box taken out"
                + (f" ({', '.join(f'{k} {v}' for k, v in kinds.items())})" if kinds else ""))
    if feature == "neutral_names":
        return f"neutral asset names: {rename_assets(data)} names renamed (data/asset_renames.json)"
    raise ValueError(f"no in-place fix for {feature}")


POLES_IN_BUILD = [True]


def _rebuild(cfg, mdir, server_major, log, trees=True):
    """A fresh scenery build (scenery.build, offline, no parked cars) of the map; returns its data and puts the old
    scenery.json back (the caller writes the merged one). trees: its trees are wanted (else trackside.py's minute for
    the poles beside cycle paths is saved)."""
    from . import mapbuild
    mdir = Path(mdir)
    f, b = mdir / "scenery.json", mdir / "buildings.json"
    keep, keep_b = f.read_bytes(), (b.read_bytes() if b.exists() else None)
    mc = cfg["map"]
    cfg2 = dict(cfg, map=dict(mc, scenery=dict(mc.get("scenery") or {}, parked=False)))
    meta = json.loads((mdir / "meta.json").read_text()) if (mdir / "meta.json").exists() else {}
    if server_major is None:        # no server at hand (tools/scenery_features.py --fix): the file's own catalogue
        from . import scenery
        server_major = scenery.major(json.loads(keep).get("catalog", "0.9.16"))

    def quiet(s):       # the rebuild's own lines only when something in it failed
        if "failed" in s or "not read" in s or "WARNING" in s:
            log(f"scenery rebuild: {s}")
    try:
        POLES_IN_BUILD[0] = trees
        with no_network():
            mapbuild.build_scenery(cfg2, mdir, dict(meta), server_major=server_major, log=quiet)
        return json.loads(f.read_text())
    finally:
        POLES_IN_BUILD[0] = True
        f.write_bytes(keep)
        if keep_b is not None:
            b.write_bytes(keep_b)


def update(cfg, mdir, missing, server_major=None, log=print, rebuild=None):
    """Adds the missing features to the map's scenery.json in place (see the module doc). rebuild(cfg, mdir) -> the
    data of a fresh offline build (default: _rebuild; tests pass their own). Returns (added features, log
    phrases)."""
    mdir = Path(mdir)
    p = mdir / "scenery.json"
    data = json.loads(p.read_text())
    got = have(data)        # what the file had (a merged layer comes from today's code: its items have the rest)
    mc = map_cfg(cfg, mdir)
    done, said = [], []
    layers = [k for k, _h, _w in missing if FEATURES[k]["kind"] == "layer"]
    ready = []
    for k in layers:
        lack = [n for n in FEATURES[k].get("needs", ()) if not (mdir / n).exists()]
        if lack:
            said.append(f"{k} not added: its data is not cached ({', '.join(lack)}); rebuild with network: python -m "
                        f"coupledcarla.mapbuild {cfg.get('_path', '<experiment>')} --scenery")
        else:
            ready.append(k)
    if ready:
        t0 = time.time()
        new = (rebuild or (lambda c, m: _rebuild(c, m, server_major, log,
                                                    any(q[0] == "trees" for q in missing))))(cfg, mdir)
        for k in ready:
            r = merge_layer(data, new, k)
            done.append(k)
            if FEATURES[k].get("fit"):      # the merged items onto the old file's own ground (fit_grass)
                from .scenery import Catalog
                kept, moved, gone = FEATURES[k]["fit"](data, Catalog(data.get("catalog", "1.0")))
                said.append(f"{k}: {kept} kept on the map's own ground ({moved} moved to its height, {gone} not on "
                            f"its grass taken out)")
            fams = ", ".join(f"{n} {fam.split('_', 2)[-1]}" for fam, n in list(r["families"].items())[:8])
            said.append(f"{k}: {r['added']} items added from an offline rebuild ({time.time() - t0:.0f} s)"
                        + (f" ({fams})" if fams else "") + (f", {r['removed']} older ones taken out" if r["removed"]
                                                            else "")
                        + (f"; heights follow {r['compared']} unchanged neighbours (median shift "
                           f"{r['offset_median_m']:+.2f} m)" if data.get("snapped") else ""))
    for k, _h, _w in missing:
        if FEATURES[k]["kind"] == "in_place":
            try:
                said.append(fix_in_place(k, data, mc, mdir, log))
                done.append(k)
            except Exception as err:  # noqa: BLE001 - the file stays as it was for this feature
                said.append(f"{k} not fixed ({type(err).__name__}: {err})")
    if not done:
        return [], said
    got.update({k: FEATURES[k]["version"] for k in done})
    data["features"] = got
    data["features_updated"] = time.strftime("%Y-%m-%d %H:%M")
    data.setdefault("place", place_of(data, mc, mdir))
    if data.get("snapped") and ready:
        data["snapped"] = dict(data["snapped"], layers_added={k: time.strftime("%Y-%m-%d %H:%M") for k in ready
                                                              if k in done})
    bak = mdir / ("scenery.json.before-" + "-".join(sorted(done)))
    if not bak.exists():
        bak.write_bytes(p.read_bytes())
    p.write_text(json.dumps(data, separators=(",", ":")))
    return done, said


def ensure(cfg, mdir, server_major=None, log=print, rebuild=None):
    """Before a trial: the map's scenery.json must have the code's scenery features (see the module doc).
    map.stale_scenery: "rebuild" (default), "warn", "stop". Returns "ok", "updated", "partly" or "stale"."""
    mdir = Path(mdir)
    p = mdir / "scenery.json"
    if not p.exists():
        return "ok"
    data = json.loads(p.read_text())
    if data.get("town"):        # a CARLA town has its own signs, markings and racks (towns.py: an empty scenery.json)
        return "ok"
    missing = status(data, map_cfg(cfg, mdir), mdir)
    if not missing:
        return "ok"
    mode = cfg["map"].get("stale_scenery", "rebuild")
    msg = describe(missing, data)
    fix = (f"python -m coupledcarla.mapbuild {cfg.get('_path', '<experiment>')} --scenery"
           + (" and tools/snap_scenery.py" if cfg["map"].get("carla_level") else ""))
    if mode == "stop":
        raise SystemExit(f"{msg}. Fix: {fix}")
    log(f"WARNING {msg}")
    if mode == "warn":
        log(f"WARNING the trial runs without them (map.stale_scenery: warn); fix: {fix}")
        return "stale"
    try:
        done, said = update(cfg, mdir, missing, server_major, log, rebuild)
    except Exception as err:  # noqa: BLE001 - the trial still runs, with the old scenery
        log(f"WARNING scenery not brought up to date ({type(err).__name__}: {err}); the trial runs without "
            f"{', '.join(k for k, _h, _w in missing)}; fix: {fix}")
        return "stale"
    for s in said:
        log(f"scenery: {s}")
    if not done:
        log(f"WARNING the trial runs without {', '.join(k for k, _h, _w in missing)}; fix: {fix}")
        return "stale"
    if len(done) < len(missing):
        return "partly"
    return "updated"


def map_cfg(cfg, mdir):
    """The experiment's map section with the built map's box (meta.json) when it names none (a twin's experiment),
    and the whole configuration under "_cfg" (city.country)."""
    mc = dict(cfg["map"], _cfg=cfg, _mdir=str(mdir))
    if not mc.get("bbox"):
        try:
            mc["bbox"] = json.loads((Path(mdir) / "meta.json").read_text()).get("bbox")
        except (OSError, ValueError):
            pass
    return mc


def check_dir(mdir, cfg=None):
    """(missing, data) of a map folder: cfg the experiment's (else a minimal one from meta.json)."""
    mdir = Path(mdir)
    data = json.loads((mdir / "scenery.json").read_text())
    if cfg is None:
        meta = json.loads((mdir / "meta.json").read_text()) if (mdir / "meta.json").exists() else {}
        cfg = {"map": {"name": mdir.name, "carla_level": meta.get("carla_level"), "bbox": meta.get("bbox")}}
    return status(data, map_cfg(cfg, mdir), mdir), data
