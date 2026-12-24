"""Street trees whose crown clears the traffic under it (CARLA 1.0's meshes; film82, 2026-12-24).

A city prunes its street trees up: over a carriageway the crown is free up to ROAD_CLEAR_M, over a footway, a cycle path
or a parking bay up to WAY_CLEAR_M (Dutch practice). CARLA's trees are park trees, their branches hang to a tenth to a
third of their height, and a sassafras or red oak of 8 m stood with its leaves in the walkers' faces and in the vans'
windscreens on every twin. clear() changes a tree whose crown hangs too low over a road or path as little as clears it,
at its own height and place: it is turned with its high side to the way, else another mesh of its species, else of its
genus, else another species of its kind (in leaf, in autumn colour, bare, conifer). A tree whose genus a city's register or
OSM gives (genera) changes genus only where its leaves hang in the way of people or cars themselves (HARD). Next to a tree
of the same mesh it takes another mesh or turn, unless the real row is one genus. A tree free in grass keeps its
branches, and so does everything where no better one exists.

data/tree_crowns_1.0.json (tools/ue_tree_crowns.py): per mesh its height and, per hundredth of it, how far (m) leaves and
branches reach in 24 directions. The ground: the OpenDRIVE's lanes, the cycle paths and BGT footways (cyclepaths.py)
and the OSM net's footways, on a grid. Runs on the scenery as it is spawned, so maps built before get it too.
"""
import json
import math
from pathlib import Path

ROAD_CLEAR_M = 4.5
WAY_CLEAR_M = 2.5
GRID_M = 0.5                # the ground's grid, and the step along a crown's radius
TRUNK_M = 0.75              # nobody passes this close to the trunk: twigs there may be lower
LOW_AREA_M2 = 0.5           # so much of a crown (seen from above) may hang under the clearance: a twig, not a branch
WIDER = 1.5                 # a stand-in's crown is at most so much wider than the tree's
HOUSE_M2 = 1.0              # ... and reaches at most so much farther into the houses beside it (seen from above)
ROW_M = 20.0                # trees this near each other are seen as a row: not one mesh again and again
SPREAD = 0.4                # ... though the other one leaves up to this share of the tree's low area more
GENUS_M = 3.5               # a register's or OSM's tree this near a placed one is it (a tree on a lane is moved a little)
HARD = {4.5: 4.0, 2.5: 2.2}     # clearance wanted -> under this the leaves are in the way of a van or a walker
GAIN = 0.7                  # a tree that no mesh clears changes only for one with at most this share of its low area
REACH_M = 12.0              # no crown reaches farther
TURNS = 24
ROAD = {"driving", "bidirectional", "bus", "taxi", "hov", "entry", "exit", "onRamp", "offRamp", "connectingRamp",
        "slipLane", "special1", "special2", "special3", "roadWorks", "tram"}
WAY = {"biking", "parking", "shoulder", "sidewalk", "walking"}
# The meshes that stand in for each other: full green crowns (scenery.THIN_10's half-bare maples and oaks are out, and the
# palm-like ones of treeclimate), autumn colours, bare ones, conifers. Only meshes the scenery uses anyway: a cooked
# server has no others.
KINDS = {
    "leaf": ("SM_WhiteAsh02_A", "SM_WhiteAsh01_A", "SM_Sassafras01_A", "SM_Sassafras01_B", "SM_Sassafras01_C",
             "SM_QuercusRubra01_A", "SM_QuercusRubra01_B", "SM_QuercusRubra01_D", "SM_Acer01_A", "SM_Acer02_A",
             "SM_Ash01_A", "SM_Ash01_B"),
    "autumn": ("SM_JapaneseMaple01_A", "SM_JapaneseMaple01_B", "SM_JapaneseMaple01_C", "SM_JapaneseMaple01_D"),
    "bare": ("SM_Maple01_S_F", "SM_Maple01_M_F", "SM_Maple01_L_F", "SM_Oak01_S_F", "SM_Oak01_M_F", "SM_Oak01_L_F",
             "SM_WhiteAsh01_B", "SM_WhiteAsh02_B"),
    "conifer": ("SM_Pine01_S_D", "SM_Pine01_M_D", "SM_Pine01_M_E", "SM_Pine01_L_D", "SM_Pine01_L_E",
                "SM_TreePine01_Lod1", "SM_TreePine02_Lod1"),
}
# swapped for a leaf tree where it must clear a way, never put up as one: a bush-like oak with branches to the ground
ONLY_FROM = {"SM_QuercusRubra01_C": "leaf"}
GENUS_OF = {"Acer": "acer", "JapaneseMaple": "acer", "Maple": "acer", "QuercusRubra": "quercus", "Oak": "quercus",
            "Ash": "fraxinus", "WhiteAsh": "fraxinus", "Sassafras": "sassafras", "Pine": "pinus", "TreePine": "pinus"}
_CROWNS = None
_TURNED = {}
_GROUND = {}
_GENERA = {}


def _name(mesh):
    return mesh.rsplit(".", 1)[-1]


def species(name):
    """The species part of a mesh's name: WhiteAsh of SM_WhiteAsh02_A."""
    return (name.split("_") + ["", ""])[1].rstrip("0123456789")


def crowns():
    """{mesh name: (path, height, reach [share of height][direction] in m)} of data/tree_crowns_1.0.json."""
    global _CROWNS
    if _CROWNS is None:
        import numpy as np
        try:
            d = json.loads((Path(__file__).parent / "data" / "tree_crowns_1.0.json").read_text())["meshes"]
        except (OSError, ValueError, KeyError):
            d = {}
        _CROWNS = {_name(k): (k, float(v["h"]), np.array(v["reach"], float)) for k, v in d.items()}
    return _CROWNS


def kind_of(name):
    return next((k for k, v in KINDS.items() if name in v), ONLY_FROM.get(name))


def low_profile(name, height):
    """[direction][ring]: how low (m) the crown of the mesh hangs at this height of the tree, at GRID_M steps from the
    trunk (TRUNK_M out); inf where it does not reach. None for a mesh without a measure."""
    import numpy as np
    c = crowns().get(name)
    if c is None or height <= 0:
        return None
    _path, h, reach = c
    s = height / h
    rings = np.arange(TRUNK_M, REACH_M, GRID_M)
    hit = reach[:, :, None] * s >= rings[None, None, :]            # [level][direction][ring]
    first = np.argmax(hit, axis=0)
    return np.where(hit.any(axis=0), first * height / 100.0, np.inf)


class Ground:
    """The clearance wanted over each GRID_M square of a map (0: none), in CARLA x, y; house: where a building stands."""

    def __init__(self, grid, x0, y0, house=None):
        self.grid, self.x0, self.y0, self.house = grid, x0, y0, house

    def need(self, x, y):
        return self._at(self.grid, x, y)

    def built(self, x, y):
        """Whether these points are in a building."""
        import numpy as np
        return np.zeros(np.shape(x), bool) if self.house is None else self._at(self.house, x, y) > 0

    def _at(self, grid, x, y):
        import numpy as np
        i = np.floor((np.asarray(y) - self.y0) / GRID_M).astype(int)
        j = np.floor((np.asarray(x) - self.x0) / GRID_M).astype(int)
        ok = (i >= 0) & (j >= 0) & (i < grid.shape[0]) & (j < grid.shape[1])
        return np.where(ok, grid[np.where(ok, i, 0), np.where(ok, j, 0)], 0)


def paint(roads, ways, houses=(), margin=REACH_M):
    """A Ground from polygons [[(x, y), ...]] (CARLA x, y): roads over ways, and the
    houses apart. None without a road or path."""
    import numpy as np
    from PIL import Image, ImageDraw
    pts = [p for poly in list(roads) + list(ways) for p in poly]
    if not pts:
        return None
    x0, y0 = min(p[0] for p in pts) - margin, min(p[1] for p in pts) - margin
    w = int((max(p[0] for p in pts) + margin - x0) / GRID_M) + 1
    h = int((max(p[1] for p in pts) + margin - y0) / GRID_M) + 1

    def drawn(layers):
        im = Image.new("L", (w, h), 0)
        dr = ImageDraw.Draw(im)
        for polys, v in layers:
            for poly in polys:
                if len(poly) >= 3:
                    dr.polygon([((p[0] - x0) / GRID_M - 0.5, (p[1] - y0) / GRID_M - 0.5) for p in poly], fill=v)
        return np.array(im)
    return Ground(np.array([0.0, WAY_CLEAR_M, ROAD_CLEAR_M])[drawn(((ways, 1), (roads, 2)))], x0, y0,
                  drawn(((houses, 1),)) if houses else None)


def lanes_of(parsed):
    """(roads, ways): the outlines [[(x, y), ...]] (CARLA x, y) of an OpenDRIVE's lanes for cars, vans and buses, and
    of those for people and bikes. netconvert writes "restricted" for a bus lane and for a narrow footway alike."""
    from .odroutline import _eval_records, lane_outlines
    from .pavements import BUS_MIN_M
    roads, ways = [], []
    for r in parsed:
        bus = any(typ == "restricted" and _eval_records(w, 0.0) >= BUS_MIN_M
                  for _s0, _s1, sides in r.sections for lanes in sides.values() for _i, typ, w in lanes)
        for out, types in ((roads, ROAD | ({"restricted"} if bus else set())),
                           (ways, WAY | (set() if bus else {"restricted"}))):
            out += [[(q[0], -q[1]) for q in p] for p in lane_outlines(r, types)]
    return roads, ways


def of_mapdir(mdir, log=None):
    """The map's Ground, read once per map; None without a readable map.xodr."""
    key = str(mdir)
    if key not in _GROUND:
        _GROUND[key] = None
        mdir = Path(mdir)
        try:
            from . import cyclepaths, inbuildings, odroutline
            roads, ways = lanes_of(odroutline.parse(str(mdir / "map.xodr"))[0])
            net = None
            if (mdir / "geo.net.xml").exists():
                import sumolib
                net = sumolib.net.readNet(str(mdir / "geo.net.xml"))
                ways += _footways(net)
            s = cyclepaths.of_mapdir(mdir, net)
            for q in (s.cycle + s.walk) if s is not None else ():
                for g in getattr(q, "geoms", [q]):
                    ways.append([(a, -b) for a, b in g.exterior.coords])
            fp = inbuildings.footprints_path(mdir)
            houses = [b[4] for b in (inbuildings.load_footprints(fp) if fp else [])]
            _GROUND[key] = paint(roads, ways, houses)
        except Exception as err:  # noqa: BLE001 - a refinement: the trees as they are
            if log:
                log(f"tree crowns: the ground under them not read ({type(err).__name__}: {err}): left as they are")
    return _GROUND[key]


def _footways(net):
    """[[(x, y), ...]] (CARLA x, y) of the OSM net's lanes for people or bikes only."""
    from shapely.geometry import LineString
    out = []
    for e in net.getEdges():
        for ln in e.getLanes():
            if ln.allows("passenger") or not (ln.allows("pedestrian") or ln.allows("bicycle")):
                continue
            pts = [(p[0], -p[1]) for p in ln.getShape()]
            if len(pts) >= 2:
                b = LineString(pts).buffer(max(1.0, ln.getWidth() / 2.0), cap_style=2)
                out += [list(g.exterior.coords) for g in getattr(b, "geoms", [b])]
    return out


def _around(ground, x, y):
    """[direction][ring] of the clearance wanted, and of where a house stands, round a trunk (TURNS directions,
    CARLA's yaw)."""
    import numpy as np
    r = np.arange(TRUNK_M, REACH_M, GRID_M)
    a = (np.arange(TURNS) + 0.5) * 2 * math.pi / TURNS
    px, py = x + np.cos(a)[:, None] * r[None, :], y + np.sin(a)[:, None] * r[None, :]
    return ground.need(px, py), ground.built(px, py)


def low_area(low, need):
    """m2 of a crown (low_profile, in the world's directions) that hang under the clearance wanted there."""
    import numpy as np
    r = np.arange(TRUNK_M, REACH_M, GRID_M)
    return float((((low < need - 0.05) * r[None, :]).sum()) * GRID_M * 2 * math.pi / TURNS)


def house_area(low, house):
    """m2 of a crown (as in low_area) that are in a house, seen from above."""
    import numpy as np
    r = np.arange(TRUNK_M, REACH_M, GRID_M)
    return float(((np.isfinite(low) & house) * r[None, :]).sum() * GRID_M * 2 * math.pi / TURNS)


def _turned(low, yaw):
    import numpy as np
    return np.roll(low, int(round((yaw % 360.0) / (360.0 / TURNS))), axis=0)


def _width(name):
    _p, h, reach = crowns()[name]
    return max(0.05, float(reach.max(axis=0).mean()) * 2 / h)


def genera(mdir, log=None):
    """{(cell x, cell y): [(x, y, genus), ...]} (CARLA x, y) of the trees whose genus the map's city register or OSM gives
    (real/municipal.json, tree_registers.json, osm_scenery.json: scenery.json does not keep it), read once per map."""
    key = str(mdir)
    if key not in _GENERA:
        out = _GENERA[key] = {}
        mdir = Path(mdir)
        try:
            files = [f for f in (mdir / "real" / n for n in ("municipal.json", "tree_registers.json", "osm_scenery.json"))
                     if f.exists()]
            if files and (mdir / "geo.net.xml").exists():
                import sumolib
                to_xy = sumolib.net.readNet(str(mdir / "geo.net.xml")).convertLonLat2XY
                for f in files:
                    for el in json.loads(f.read_text()).get("elements") or []:
                        t = el.get("tags") or {}
                        g = (t.get("genus") or t.get("species") or t.get("taxon") or "").split(" ")[0].lower()
                        if t.get("natural") == "tree" and g and "lat" in el:
                            x, y = to_xy(el["lon"], el["lat"])
                            out.setdefault((int(x // GENUS_M), int(-y // GENUS_M)), []).append((x, -y, g))
        except Exception as err:  # noqa: BLE001 - a refinement: no tree's genus known
            if log:
                log(f"tree crowns: the registers' genera not read ({type(err).__name__}: {err})")
    return _GENERA[key]


def genus_at(known, x, y):
    """The genus of the register's tree at (x, y), or None."""
    cx, cy = int(x // GENUS_M), int(y // GENUS_M)
    near = [(math.hypot(px - x, py - y), g) for i in (-1, 0, 1) for j in (-1, 0, 1)
            for px, py, g in (known or {}).get((cx + i, cy + j), ())]
    d, g = min(near, default=(math.inf, None))
    return g if d <= GENUS_M else None


def _all_turns(name, height):
    """[turn][direction][ring] of low_profile at each of the TURNS turns."""
    import numpy as np
    key = (name, round(height, 1))
    if key not in _TURNED:
        low = low_profile(name, height)
        _TURNED[key] = np.stack([_turned(low, k * 360.0 / TURNS) for k in range(TURNS)])
    return _TURNED[key]


def choose(name, height, yaw, need, house, fits=None, genus=None, row=()):
    """(name, yaw, low area before, after) of the tree that clears `need` with the least change (need, house: _around):
    turned, another mesh of its species, of its genus, another species; a farther step only when the ones before do not
    clear it and it leaves at most GAIN of their low area. None where it clears it already or nothing is better.
    fits(name, height): whether a mesh may be used (its collision, scenery.trial_trees). genus: the tree's real one,
    where known: another genus then only for leaves under HARD. row: [(mesh name, yaw, genus), ...] of the trees within
    ROW_M, the nearest first: of the meshes that do, not one of the two next to it, and turned unlike it; one real genus
    keeps one mesh."""
    import numpy as np
    low = low_profile(name, height)
    if low is None:
        return None
    was = low_area(_turned(low, yaw), need)
    if was <= LOW_AREA_M2:
        return None
    room = house_area(_turned(low, yaw), house) + HOUSE_M2
    w = np.arange(TRUNK_M, REACH_M, GRID_M) * GRID_M * 2 * math.pi / TURNS
    shown = GENUS_OF.get(species(name))

    def step(m):
        g = GENUS_OF.get(species(m))
        return 0 if m == name else 1 if species(m) == species(name) else 2 if g is not None and g in (genus, shown) else 3
    pool = {m for m in KINDS.get(kind_of(name), ()) if m in crowns() and _width(m) <= WIDER * _width(name)
            and (m == name or fits is None or fits(m, height))} | {name}
    alike = [n for n, _y, g in row if genus is not None and g == genus]
    beside = [n for n, _y, _g in row[:2]]

    def turn_from(m, k):        # how far this turn is from those of the same mesh beside it (degrees)
        t = k * 360.0 / TURNS
        return min((abs((t - y + 180) % 360 - 180) for n, y, _g in row if n == m), default=180.0)
    best = None                 # (mesh, turn, low area)
    for st in range(4):
        if st == 3 and genus is not None:
            hard = np.zeros_like(need)
            for soft, h in HARD.items():
                hard[np.isclose(need, soft)] = h
            now = _turned(low, yaw) if best is None else _all_turns(best[0], height)[best[1]]
            if low_area(now, hard) <= LOW_AREA_M2:
                break
        found = []
        for m in sorted(m for m in pool if step(m) == st):
            p = _all_turns(m, height)
            area = ((p < need - 0.05) * w).sum(axis=(1, 2))
            ok = (((np.isfinite(p) & house) * w).sum(axis=(1, 2)) <= room) if house.any() else np.ones(TURNS, bool)
            if ok.any():
                a = float(area[ok].min())
                ks = [k for k in range(TURNS) if ok[k] and area[k] <= max(LOW_AREA_M2, a + 0.1 * was * (a > LOW_AREA_M2))]
                found.append((a, m, ks, area))
        if not found:
            continue
        least = min(f[0] for f in found)
        if best is not None and least > LOW_AREA_M2 and least > GAIN * best[2]:
            continue
        good = [f for f in found if f[0] <= max(LOW_AREA_M2, least + SPREAD * was)]
        _a, m, ks, area = min(good, key=lambda f: (-alike.count(f[1]) if alike else beside.count(f[1]),
                                                   max(f[0], LOW_AREA_M2), abs(math.log(_width(f[1]) / _width(name))),
                                                   f[1]))
        k = max(ks, key=lambda k: (min(turn_from(m, k), 60.0), -abs((k * 360.0 / TURNS - yaw + 180) % 360 - 180)))
        best = (m, k, float(area[k]))
        if best[2] <= LOW_AREA_M2:
            break
    if best is None or best[2] > LOW_AREA_M2 and best[2] > GAIN * was:
        return None
    return best[0], best[1] * 360.0 / TURNS, was, best[2]


def clear(meshes, items, ground, fits=None, stats=None, known=None):
    """(meshes, items) with the trees whose crown hangs too low over a road or a path as better ones (choose): the
    height and the place stay. known: genera(mdir). stats: a dict that gets the counts."""
    st = stats if stats is not None else {}
    for k in ("trees", "low", "turned", "same_species", "same_genus", "other_species", "still_low"):
        st.setdefault(k, 0)
    if ground is None:
        return meshes, items
    names = [_name(m) if _name(m) in crowns() and crowns()[_name(m)][0] == m else None for m in meshes]
    meshes, out = list(meshes), list(items)
    index = {m: i for i, m in reversed(list(enumerate(meshes)))}
    trees = [i for i, it in enumerate(items) if it is not None and it[6] == "tree" and names[it[0]] is not None]
    cells, stands = {}, {}
    for i in trees:                 # what stands where now: (mesh name, yaw, real genus)
        it = items[i]
        cells.setdefault((int(it[1] // ROW_M), int(it[2] // ROW_M)), []).append(i)
        stands[i] = (names[it[0]], float(it[4]), genus_at(known, float(it[1]), float(it[2])))
    for i in trees:
        it = items[i]
        st["trees"] += 1
        name, yaw0, genus = stands[i]
        height, x, y = crowns()[name][1] * float(it[5]), float(it[1]), float(it[2])
        need, house = _around(ground, x, y)
        if not need.any() or low_area(_turned(low_profile(name, height), yaw0), need) <= LOW_AREA_M2:
            continue
        st["low"] += 1
        cx, cy = int(x // ROW_M), int(y // ROW_M)
        row = sorted((math.hypot(items[j][1] - x, items[j][2] - y), j) for a in (-1, 0, 1) for b in (-1, 0, 1)
                     for j in cells.get((cx + a, cy + b), ()) if j != i)
        row = [stands[j] for d, j in row if d <= ROW_M]
        got = choose(name, height, yaw0, need, house, fits, genus, row)
        if got is None:
            st["still_low"] += 1
            continue
        m, yaw, _was, after = got
        st["still_low"] += after > LOW_AREA_M2
        g = GENUS_OF.get(species(m))
        st["turned" if m == name else "same_species" if species(m) == species(name) else
           "same_genus" if g is not None and g in (genus, GENUS_OF.get(species(name))) else "other_species"] += 1
        stands[i] = (m, yaw, genus)
        path = crowns()[m][0] if m != name else meshes[it[0]]
        if path not in index:
            index[path] = len(meshes)
            meshes.append(path)
        out[i] = [index[path]] + list(it[1:4]) + [yaw, round(height / crowns()[m][1], 3)] + list(it[6:])
    return meshes, out
