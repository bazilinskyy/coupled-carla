"""Street trees whose crown clears the traffic under it (CARLA 1.0's meshes; film82, 2026-12-24).

A city prunes its street trees up: over a carriageway the crown is free up to ROAD_CLEAR_M, over a footway, a cycle path
or a parking bay up to WAY_CLEAR_M (Dutch practice). CARLA's trees are park trees, their branches hang to a tenth to a
third of their height, and a sassafras or red oak of 8 m stood with its leaves in the walkers' faces and in the vans'
windscreens on every twin. clear() gives each tree whose crown hangs too low over a road or path the mesh of its own
species that clears it at the tree's height, else the one nearest in width of the same kind (in leaf, in autumn colour,
bare, conifer), else the least low one, and turns it with its high side to the road. A tree free in grass keeps its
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
BLOCK_M = 80.0              # trees of one species within such a block take the same stand-in where it clears them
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
_CROWNS = None
_GROUND = {}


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


def of_mapdir(mdir, log=None):
    """The map's Ground, read once per map; None without a readable map.xodr."""
    key = str(mdir)
    if key not in _GROUND:
        _GROUND[key] = None
        mdir = Path(mdir)
        try:
            from . import cyclepaths, inbuildings, odroutline
            x = str(mdir / "map.xodr")
            flip = [[[(q[0], -q[1]) for q in p] for p in odroutline.outlines(x, t)[0]] for t in (ROAD, WAY)]
            roads, ways = flip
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


def choose(name, height, yaw, need, house, fits=None, prefer=()):
    """(name, yaw, low area before, after) of the tree that clears `need` best (need, house: _around): the same mesh turned, then its
    own species, then the nearest width of its kind; None where it clears it already or nothing is better. fits(name,
    height): whether a mesh may be used (its collision, scenery.trial_trees); prefer: meshes to try before the other
    species (what stands beside it in the street)."""
    low = low_profile(name, height)
    kind = kind_of(name)
    if low is None:
        return None
    was = low_area(_turned(low, yaw), need)
    if was <= LOW_AREA_M2:
        return None
    in_house = house_area(_turned(low, yaw), house)

    def rank(m):
        return (m != name, species(m) != species(name), prefer.index(m) if m in prefer else len(prefer),
                abs(math.log(_width(m) / _width(name))))
    pool = [m for m in KINDS.get(kind, ()) if m in crowns() and _width(m) <= WIDER * _width(name)
            and (m == name or fits is None or fits(m, height))]
    best = None
    for m in sorted(set(pool) | {name}, key=rank):
        p = low if m == name else low_profile(m, height)
        turned = [_turned(p, k * 360.0 / TURNS) for k in range(TURNS)]
        areas = [(low_area(q, need), k) for k, q in enumerate(turned) if not house.any()
                 or house_area(q, house) <= in_house + HOUSE_M2]
        if not areas:
            continue
        a, k = min(areas)
        if best is None or a < best[2] - 1e-9:
            best = (m, k * 360.0 / TURNS, a)
        if a <= LOW_AREA_M2:
            break
    if best is None:
        return None
    m, turn, a = best
    if a > LOW_AREA_M2 and a > GAIN * was:
        return None
    return m, turn, was, a


def clear(meshes, items, ground, fits=None, stats=None):
    """(meshes, items) with the trees whose crown hangs too low over a road or a path as better ones (choose): the
    height and the place stay. stats: a dict that gets the counts."""
    st = stats if stats is not None else {}
    for k in ("trees", "low", "turned", "same_species", "other_species", "still_low"):
        st.setdefault(k, 0)
    if ground is None:
        return meshes, items
    names = [_name(m) if _name(m) in crowns() and crowns()[_name(m)][0] == m else None for m in meshes]
    beside = {}             # (species, block) -> the stand-ins taken there
    meshes, out = list(meshes), []
    index = {m: i for i, m in reversed(list(enumerate(meshes)))}
    for it in items:
        if it is not None and it[6] == "tree" and names[it[0]] is not None:
            st["trees"] += 1
            name = names[it[0]]
            height = crowns()[name][1] * float(it[5])
            need, house = _around(ground, float(it[1]), float(it[2]))
            if need.any():
                low = low_area(_turned(low_profile(name, height), float(it[4])), need) > LOW_AREA_M2
                there = beside.setdefault((species(name), int(it[1] // BLOCK_M), int(it[2] // BLOCK_M)), [])
                got = choose(name, height, float(it[4]), need, house, fits, there) if low else None
                st["low"] += low
                if got is not None:
                    m, yaw, _was, after = got
                    if m != name and m not in there:
                        there.append(m)
                    st["turned" if m == name else "same_species" if species(m) == species(name) else
                       "other_species"] += 1
                    path = crowns()[m][0] if m != name else meshes[it[0]]
                    if path not in index:
                        index[path] = len(meshes)
                        meshes.append(path)
                    it = [index[path]] + list(it[1:4]) + [yaw, round(height / crowns()[m][1], 3)] + list(it[6:])
                    st["still_low"] += after > LOW_AREA_M2
                else:
                    st["still_low"] += low
        out.append(it)
    return meshes, out
