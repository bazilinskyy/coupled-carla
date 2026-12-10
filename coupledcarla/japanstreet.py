"""The Japanese street look (streetlook region "JP": any map in Japan): street-tree rows, shrub planting strips and
pedestrian guard fences along the main roads, concrete utility poles with overhead wires along the side streets,
drinks vending machines against the building fronts.

Shibuya's renders had bare pavements: vegetation 0.7 % of the frame against 11 % in the photos, poles, lamps and
signs 0-0.6 % against 2-9 % (round 72). OSM maps few of Tokyo's street trees and none of its utility poles, guard
fences or vending machines, so they are placed by rule where a Japanese street has them:

- **street trees** (ginkgo, zelkova, cherry, plane, sweetgum by their usual shares) every TREE_SPACING m in the
  pavement of trunk, primary, secondary and tertiary roads whose pavement is TREE_MIN_PAVEMENT m or wider, about
  TREE_KERB m from the kerb, where no tree stands within TREE_GAP m (OSM's and the registers' trees are kept);
- along those roads each kerb (one road section's side) gets one **kerb treatment**: a low **shrub planting strip**
  (azalea-like hedge pieces, SHRUB_KERB m from the kerb, on pavements of SHRUB_MIN_PAVEMENT m), a white
  **pedestrian guard fence** (2 m panels FENCE_KERB m from the kerb, rows of 6-15 panels with access gaps, a post
  at each row's end) or none, by the road's class (P_SHRUB, P_FENCE);
- **utility poles** ("denchu", 10.5 m concrete, a one-sided crossarm away from the road, one in four with a
  transformer) every 22-34 m on one side of each side street (any road that is not a main road in OSM: residential,
  unclassified, service), at the kerb or the road's edge, with **overhead wires** (high and low voltage, telecom)
  from pole to pole; main roads have theirs underground;
- **drinks vending machines** (alone or in pairs, some with a recycling bin) with their backs to a building front
  on side streets and tertiary roads.

Nothing stands in a driving, parking or cycle lane (each footprint is tested against the lanes, as
sceneryfeatures.clear_lanes does later), in a building, on water, within CROSSING_GAP m of a crosswalk, in a door
(streetlife.keep_outs), on another prop (streetlife.Taken), near a junction (JUNCTION_GAP) or on an elevated road
(a lane DECK_DZ m or more lower below it). Main roads come from OSM (real/osm_roads.json: motorway to tertiary,
cached by counts.osm_road_edges); without it nothing of this is placed. On a baked twin the pavement is the
OpenDRIVE's sidewalk lane (its real width); on a generated map the free ground beyond the sidewalk strip up to the
buildings (measured in steps of 0.5 m).

Meshes: tools/street_props.py makes the poles, wires, fences and vending machines (SM_CC_JP_*; imported with
tools/ue_street_props.py); a server without them spawns CARLA's SM_CarlaCola for a vending machine and nothing for
the others (street_props.json "fallback"). Trees are CARLA's (scenery TREES by genus, the climate's rules), hedges
CARLA's long low SM_Bush04 pieces. Scenery feature "japan_street" (sceneryfeatures.py) adds this layer to older
scenery.json files of maps in Japan before a trial; other countries are not touched.
"""
from __future__ import annotations

import json
import math
import zlib
from collections import namedtuple
from pathlib import Path

ARTERIAL = {"trunk", "primary", "secondary"}
TREE_ROADS = ARTERIAL | {"tertiary"}
NO_STREET = {"motorway", "motorway_link"}       # expressway decks: no pavement furniture
CLASS_REACH_M = 18.0        # m: a kerb lane this close to an OSM main road (and running along it) is that road
CLASS_ANGLE = 30.0          # deg between the lane and the OSM way at most

TREE_SPACING = 9.0          # m between street trees (Tokyo's arterials: 8-10 m)
TREE_MIN_PAVEMENT = 3.0     # m of pavement a street tree needs (the pit and a walkway beside it)
TREE_KERB = 0.9             # m from the kerb to the trunk
TREE_GAP = 6.0              # m: no new tree this close to any other tree (OSM's and the registers' stay)
TREE_GENERA = (("ginkgo", 0.28), ("zelkova", 0.25), ("prunus", 0.14), ("platanus", 0.11),
               ("liquidambar", 0.10), ("quercus", 0.12))    # Tokyo's street trees, roughly by count
SHRUB_MIN_PAVEMENT = 2.5    # m: a planting strip leaves at least 1.5 m of walkway
SHRUB_KERB = 0.6            # m from the kerb to the strip's middle
SHRUB_MESHES = ("SM_Bush04_A", "SM_Bush04_B", "SM_Bush04_C")    # CARLA 1.0's long low hedge pieces (2.2 x 0.6 m)
SHRUB_SCALE = 1.55          # -> 3.3 x 0.9 x 0.6 m, a clipped azalea strip
SHRUB_STEP = 3.0            # m between pieces (they overlap a little)
FENCE_MIN_PAVEMENT = 1.5
FENCE_KERB = 0.3            # m from the kerb to the fence line
FENCE_PANEL, FENCE_POST = "SM_CC_JP_GuardFence2", "SM_CC_JP_GuardFencePost"
FENCE_ROW = (6, 15)         # panels in a row between access gaps
FENCE_GAP = 2               # panels left out between rows (a 4 m opening)
P_SHRUB = {"trunk": 0.40, "primary": 0.40, "secondary": 0.40, "tertiary": 0.30}
P_FENCE = {"trunk": 0.45, "primary": 0.45, "secondary": 0.40, "tertiary": 0.25}
POLES = ("SM_CC_JP_UtilityPole", "SM_CC_JP_UtilityPoleTransformer")
POLE_SPANS = (14, 18, 22, 26, 30, 34)        # m: the wire meshes SM_CC_JP_Wires<span>
POLE_SPAN_TOL = 0.07        # a span between two poles takes the wire mesh within this share of its length
POLE_KERB = 0.35            # m from the kerb (or the road's edge) to the pole's axis
TRANSFORMER_SHARE = 0.25
VENDING = ("SM_CC_JP_Vending_Red", "SM_CC_JP_Vending_White", "SM_CC_JP_Vending_Blue", "SM_CC_JP_Vending_WhiteBin")
VENDING_EVERY = 15.0        # m of kerb per chance of a vending machine
P_VENDING = {None: 0.2, "tertiary": 0.1}     # Tokyo: a machine every 50-150 m of side street
P_VENDING_PAIR = 0.35
VENDING_REACH = 6.0         # m from the pavement's edge to the facade at most
JUNCTION_GAP = 4.0          # m kept free before and after a junction
CROSSING_GAP = 1.5          # m beyond a crosswalk's own keep-out (streetlife.CROSSING_BUFFER)
DECK_DZ = 4.0               # m: a lane this far below a kerb lane makes that lane a deck (no street furniture)

# s: along the lane (m); (x, y, z): the kerb, i.e. where the pavement starts (or the road's edge without one);
# (hx, hy): the lane's direction; (ox, oy): outwards, away from the road; pave: the pavement's width (m, 0: none);
# cls: the OSM main-road class or None (a side street); junction: within JUNCTION_GAP of a junction
Station = namedtuple("Station", "s x y z hx hy ox oy pave cls junction")


def _rng(*parts):
    return zlib.crc32("|".join(str(p) for p in parts).encode()) / 2 ** 32


def _on(sc, key):
    return sc.get(key, "auto") not in (False, "off", "false", None)


def applies(region, sc):
    """The layer is built for maps in Japan unless map.scenery.jp_street is off."""
    return region == "JP" and _on(sc or {}, "jp_street")


# --- the main roads ------------------------------------------------------------------------------------------------

def main_roads(mdir, bbox=None, log=print):
    """OSM's motorway-to-tertiary ways of the map, [(highway, [(lat, lon), ...])]: real/osm_roads.json (cached by
    counts.osm_road_edges), fetched once with the same query when missing; None when unknown (offline)."""
    path = Path(mdir) / "real" / "osm_roads.json"
    if not path.exists() and bbox:
        try:
            from . import realworld as rw
            s, w, n, e = bbox
            data = rw.overpass_json(f'[out:json][timeout:60];way["highway"~"^(motorway|trunk|primary|secondary|'
                                    f'tertiary)(_link)?$"]({s},{w},{n},{e});out geom;')
            ways = [{"id": el["id"], "highway": el["tags"]["highway"], "name": el["tags"].get("name"),
                     "ref": el["tags"].get("ref"), "oneway": el["tags"].get("oneway") in ("yes", "1", "true"),
                     "geom": [[g["lat"], g["lon"]] for g in el["geometry"]]}
                    for el in data.get("elements", []) if el.get("type") == "way" and el.get("geometry")]
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(json.dumps({"source": "OpenStreetMap via Overpass (ODbL)", "ways": ways}))
        except Exception as err:  # noqa: BLE001 - offline: no road classes, no layer
            log(f"scenery: Japanese street look: OSM main roads not read ({type(err).__name__}: {err})")
            return None
    if not path.exists():
        return None
    try:
        return [(w["highway"], [tuple(p) for p in w["geom"]]) for w in json.loads(path.read_text())["ways"]
                if len(w.get("geom") or ()) >= 2]
    except (OSError, ValueError, KeyError):
        return None


class RoadClass:
    """The OSM main-road class of a point on a lane running in direction (hx, hy): the nearest main road within
    CLASS_REACH_M that runs along it (within CLASS_ANGLE), else None (a side street)."""

    def __init__(self, roads, to_carla):
        from shapely.geometry import LineString
        from shapely.strtree import STRtree
        self.lines, self.cls = [], []
        for hw, geom in roads or ():
            pts = [to_carla(la, lo) for la, lo in geom]
            if len(pts) >= 2:
                self.lines.append(LineString(pts))
                self.cls.append(hw.replace("_link", "") if hw != "motorway_link" else hw)
        self.tree = STRtree(self.lines) if self.lines else None

    def __call__(self, x, y, hx, hy):
        if self.tree is None:
            return None
        from shapely.geometry import Point
        p = Point(x, y)
        best, best_d = None, CLASS_REACH_M
        for i in self.tree.query(p.buffer(CLASS_REACH_M)):
            line = self.lines[i]
            d = line.distance(p)
            if d > best_d:
                continue
            t = line.project(p)
            a, b = line.interpolate(max(0.0, t - 2.0)), line.interpolate(min(line.length, t + 2.0))
            dx, dy = b.x - a.x, b.y - a.y
            n = math.hypot(dx, dy)
            if n < 1e-6:
                continue
            cos = abs(dx * hx + dy * hy) / n
            if cos < math.cos(math.radians(CLASS_ANGLE)):
                continue
            best, best_d = self.cls[i], d
        return best


# --- the kerbs of a map (CARLA) --------------------------------------------------------------------------------

def kerb_runs(cmap, carla, lefthand, road_class, step=1.0, twin=True):
    """{(road, section, lane): [Station, ...] in order of s} for the kerb-side driving lane of every road section
    (outside junctions), with the pavement beyond it (through shoulders, parking and border lanes) and its width."""
    from .compat import left_lane, right_lane
    from .geo import nearest_waypoint
    lt = carla.LaneType
    out = {}
    deck = {}
    k = -1.0 if lefthand else 1.0
    for wp in cmap.generate_waypoints(step):
        if wp.lane_type != lt.Driving or wp.is_junction:
            continue
        side = left_lane(wp) if lefthand else right_lane(wp)
        if side is not None and side.lane_type == lt.Driving and side.lane_id * wp.lane_id > 0:
            continue            # not the kerb lane
        walk, beyond, pave = wp, 0.0, None
        for _ in range(5):
            n = left_lane(walk) if lefthand else right_lane(walk)
            if n is None or n.lane_id * walk.lane_id <= 0:
                break
            if n.lane_type == lt.Sidewalk:
                pave = n
                break
            if n.lane_type in (lt.Driving, lt.Biking, lt.Bidirectional):
                beyond = None       # another carriageway or a cycle track: its own kerb, not ours
                break
            beyond += n.lane_width
            walk = n
        if beyond is None:
            continue
        key = (wp.road_id, wp.section_id, wp.lane_id)
        tf = wp.transform
        loc, r, f = tf.location, tf.get_right_vector(), tf.get_forward_vector()
        ox, oy = k * r.x, k * r.y
        n_ = math.hypot(ox, oy) or 1.0
        ox, oy = ox / n_, oy / n_
        hn = math.hypot(f.x, f.y) or 1.0
        hx, hy = f.x / hn, f.y / hn
        off = wp.lane_width / 2 + beyond
        x, y = loc.x + ox * off, loc.y + oy * off
        z = pave.transform.location.z if pave is not None else loc.z
        if key not in deck:     # an elevated road: a lane well below it within a few metres in plan
            low = nearest_waypoint(cmap, loc.x, loc.y, z=loc.z - 10.0, carla=carla)
            deck[key] = bool(low is not None and low.transform.location.z < loc.z - DECK_DZ
                             and math.hypot(low.transform.location.x - loc.x, low.transform.location.y - loc.y) < 12)
        if deck[key]:
            continue
        near_j = any(w.is_junction for d in (JUNCTION_GAP,) for w in (wp.next(d) or []) + (wp.previous(d) or []))
        out.setdefault(key, []).append(Station(wp.s, x, y, z, hx, hy, ox, oy,
                                               pave.lane_width if pave is not None else 0.0,
                                               road_class(loc.x, loc.y, hx, hy), near_j))
    for key in out:
        out[key].sort(key=lambda st: st.s)
    return out


# --- placing ---------------------------------------------------------------------------------------------------

class Space:
    """What a placement must keep clear of, as callbacks: free(x, y, r) (scenery.build's: off the blocking lanes,
    outside buildings, not on water), lanes(poly, z) (a footprint reaching into a lane, placement.LanePoints),
    building(x, y), keep(x, y) (crosswalks and doors), taken (streetlife.Taken), trees (points of trees)."""

    def __init__(self, pl, free, lanes=None, building=None, keep=None, taken=None, trees=()):
        self.pl, self._free = pl, free
        self.lanes = lanes or (lambda poly, z=None: False)
        self.building = building or (lambda x, y: False)
        self.keep = keep or (lambda x, y: False)
        self.taken = taken
        self.cell = 10.0
        self.trees = {}
        for x, y in trees:
            self.add_tree(x, y)

    def free(self, x, y, r=0.2):
        return self._free(x, y, r)

    def add_tree(self, x, y):
        self.trees.setdefault((int(x // self.cell), int(y // self.cell)), []).append((x, y))

    def tree_near(self, x, y, d):
        cx, cy = int(x // self.cell), int(y // self.cell)
        k = int(math.ceil(d / self.cell))
        return any(math.hypot(px - x, py - y) < d for i in range(-k, k + 1) for j in range(-k, k + 1)
                   for px, py in self.trees.get((cx + i, cy + j), ()))

    def clear(self, x, y, r):
        return self.taken is None or self.taken.free(x, y, r)

    def take(self, x, y, r):
        if self.taken is not None:
            self.taken.add(x, y, r)

    def footprint_ok(self, cx, cy, length, width, yaw, z=None, corners_out=True):
        """The rectangle reaches into no lane and (corners_out) none of its corners is in a building."""
        from .placement import rect
        poly = rect(cx, cy, length, width, yaw)
        if self.lanes(poly, z):
            return False
        if corners_out:
            for px, py in list(poly.exterior.coords)[:4]:
                if self.building(px, py):
                    return False
        return True


def _at(st, d):
    """The point d m outwards from a station's kerb."""
    return st.x + st.ox * d, st.y + st.oy * d


def _yaw(hx, hy):
    return math.degrees(math.atan2(hy, hx))


def centre_for_pivot(cat, mesh, x, y, yaw, scale=1.0):
    """(cx, cy) to pass to Placer.add (scenery.Catalog.place centres the mesh's bounding box there) so that the
    mesh's pivot (a pole's axis, the first pole of a wire span) stands at (x, y); and the footprint there as
    (cx, cy, length, width) of the bounding box."""
    return centre_for_pivot3(cat, mesh, x, y, 0.0, yaw, scale)[0:2] + centre_for_pivot3(cat, mesh, x, y, 0.0, yaw,
                                                                                         scale)[3:5]


def centre_for_pivot3(cat, mesh, x, y, z, yaw, scale=1.0, pitch=0.0):
    """centre_for_pivot for a pitched mesh placed with anchor "pivot": (cx, cy, cz, length, width)."""
    from .scenery import _axes
    m = cat.by_name[mesh][1]
    ox, oy = scale * m["off"][0], scale * m["off"][1]
    X, Y, _Z = _axes(pitch, yaw, 0.0)
    return (x + ox * X[0] + oy * Y[0], y + ox * X[1] + oy * Y[1], z + ox * X[2] + oy * Y[2],
            2 * scale * m["ext"][0], 2 * scale * m["ext"][1])


def width_of(st, space, twin):
    """The pavement's width at a station: the sidewalk lane's on a twin; on a generated map the free ground beyond
    the kerb (stepped in 0.5 m up to 4 m, until a lane or a building)."""
    if twin:
        return st.pave
    w = 0.0
    while w < 4.0:
        x, y = _at(st, w + 0.5)
        if space.building(x, y) or not space.free(x, y, 0.1):
            break
        w += 0.5
    return max(w, st.pave if st.pave and space.free(*_at(st, st.pave / 2), 0.1) else 0.0)


def street_trees(pl, cat, runs, space, lat, twin=True, log=print):
    """Street-tree rows in the pavements of the main roads (see the module doc). Returns the number placed."""
    from . import scenery, season
    ms = cat.m
    genera = [g for g, _ in TREE_GENERA]
    weights = [w for _, w in TREE_GENERA]
    n = 0
    for key, sts in runs.items():
        if not sts or sts[0].cls not in TREE_ROADS:
            continue
        start = sts[0].s + 2.0 + _rng(key, "t0") * TREE_SPACING
        nxt = start
        for st in sts:
            if st.s < nxt:
                continue
            if st.cls not in TREE_ROADS or st.junction or space.keep(*_at(st, TREE_KERB)):
                continue
            w = width_of(st, space, twin)
            if w < TREE_MIN_PAVEMENT:
                continue
            x, y = _at(st, TREE_KERB)
            if space.tree_near(x, y, TREE_GAP) or not space.free(x, y, 0.4) or not space.clear(x, y, 0.6):
                continue
            if not space.footprint_ok(x, y, 0.8, 0.8, _yaw(st.hx, st.hy), st.z):
                continue
            u = _rng(key, round(st.s), "genus")
            acc, genus = 0.0, genera[-1]
            for g, wt in zip(genera, weights):
                acc += wt / sum(weights)
                if u < acc:
                    genus = g
                    break
            tags = {"genus": genus}
            fam = scenery._tree_family(tags, lat, ms.GENUS)
            tkey = (key, round(st.s), "jp")
            h = 7.0 + 4.5 * _rng(tkey, "h")         # pruned street trees, 7-11.5 m
            mesh, s = scenery._tree(cat, fam, h, tkey)
            pl.add("tree", mesh, x, y, _rng(tkey, "yaw") * 360, s, sink=0.1, z=st.z,
                   prov=("inferred", "jp_street_trees"))
            season.record(pl, cat, tags, fam, mesh, s, tkey, x, y)
            space.add_tree(x, y)
            space.take(x, y, 0.8)
            n += 1
            nxt = st.s + TREE_SPACING
    return n


def treatment(key, cls):
    """"shrub", "fence" or None for one kerb of a main road (by its class, the same on every build)."""
    if cls not in TREE_ROADS:
        return None
    u = _rng(key, "kerb")
    if u < P_SHRUB[cls]:
        return "shrub"
    if u < P_SHRUB[cls] + P_FENCE[cls]:
        return "fence"
    return None


def _point_on(sts, s):
    """The station nearest s along a run (stations are about 1 m apart)."""
    return min(sts, key=lambda st: abs(st.s - s))


def planting(pl, cat, runs, space, twin=True):
    """Shrub strips at the kerb of the main roads whose kerb treatment is "shrub". Returns the pieces placed."""
    meshes = [m for m in SHRUB_MESHES if m in cat]
    if not meshes:
        return 0
    n = 0
    for key, sts in runs.items():
        if not sts or treatment(key, sts[0].cls) != "shrub":
            continue
        s = sts[0].s + 1.0
        while s < sts[-1].s - 1.0:
            st = _point_on(sts, s)
            s += SHRUB_STEP
            if st.junction or st.cls not in TREE_ROADS or width_of(st, space, twin) < SHRUB_MIN_PAVEMENT:
                continue
            mesh = meshes[int(_rng(key, round(st.s), "m") * len(meshes))]
            L, W, _H = (v * SHRUB_SCALE for v in cat.size(mesh))
            x, y = _at(st, max(SHRUB_KERB, W / 2 + 0.1))
            yaw = _yaw(st.hx, st.hy) + (180.0 if _rng(key, round(st.s), "flip") < 0.5 else 0.0)
            if space.keep(x, y) or not space.free(x, y, 0.3) or not space.clear(x, y, 0.4):
                continue
            if not space.footprint_ok(x, y, L, W, yaw, st.z):
                continue
            pl.add("bush", mesh, x, y, yaw, SHRUB_SCALE, z=st.z, prov=("generated", "jp_planting"))
            n += 1
    return n


def guard_fences(pl, cat, runs, space, twin=True):
    """Pedestrian guard fence rows along the main roads whose kerb treatment is "fence". Returns (panels, posts)."""
    if FENCE_PANEL not in cat:
        return 0, 0
    panels = posts = 0
    for key, sts in runs.items():
        if not sts or treatment(key, sts[0].cls) != "fence":
            continue
        row, row_len = 0, FENCE_ROW[0] + int(_rng(key, "row", 0) * (FENCE_ROW[1] - FENCE_ROW[0] + 1))
        gap, last = 0, None
        s = sts[0].s + 0.5
        k = 0
        while s + 2.0 <= sts[-1].s:
            a, b = _point_on(sts, s), _point_on(sts, s + 2.0)
            s += 2.0
            k += 1
            ok = gap == 0
            if gap:
                gap -= 1
            ax, ay = _at(a, FENCE_KERB)
            bx, by = _at(b, FENCE_KERB)
            d = math.hypot(bx - ax, by - ay)
            ok = ok and not a.junction and not b.junction and 1.6 < d < 2.4 and a.cls in TREE_ROADS
            ok = ok and min(width_of(a, space, twin), width_of(b, space, twin)) >= FENCE_MIN_PAVEMENT
            mx, my = (ax + bx) / 2, (ay + by) / 2
            yaw = math.degrees(math.atan2(by - ay, bx - ax))
            ok = ok and not any(space.keep(px, py) for px, py in ((ax, ay), (mx, my), (bx, by)))
            qa, qb = ((3 * ax + bx) / 4, (3 * ay + by) / 4), ((ax + 3 * bx) / 4, (ay + 3 * by) / 4)
            ok = ok and all(space.clear(px, py, 0.1) for px, py in (qa, (mx, my), qb))
            ok = ok and space.free(mx, my, 0.1) and space.footprint_ok(mx, my, d, 0.1, yaw, a.z)
            if not ok:
                if last is not None:        # the row ends: its last post
                    pl.add("furniture", FENCE_POST, last[0], last[1], last[2], 1.0, z=last[3],
                           prov=("inferred", "jp_guard_fence"))
                    posts += 1
                    last = None
                row = 0
                continue
            # the panel's post stands at a; the panel reaches to b (scaled to the chord within 5 %)
            pl.add("furniture", FENCE_PANEL, mx, my, yaw, max(0.95, min(1.05, d / 2.0)), z=a.z,
                   prov=("inferred", "jp_guard_fence"))
            for px, py in (qa, (mx, my), qb):
                space.take(px, py, 0.1)
            panels += 1
            row += 1
            last = (bx, by, yaw, b.z)
            if row >= row_len:      # an access gap (driveways, entrances)
                pl.add("furniture", FENCE_POST, bx, by, yaw, 1.0, z=b.z, prov=("inferred", "jp_guard_fence"))
                posts += 1
                last, row, gap = None, 0, FENCE_GAP
                row_len = FENCE_ROW[0] + int(_rng(key, "row", k) * (FENCE_ROW[1] - FENCE_ROW[0] + 1))
        if last is not None:
            pl.add("furniture", FENCE_POST, last[0], last[1], last[2], 1.0, z=last[3],
                   prov=("inferred", "jp_guard_fence"))
            posts += 1
    return panels, posts


def pole_side(key):
    """Side streets carry their poles on one side: the lanes of one sign of the road's lane ids."""
    road, _section, lane = key
    return (lane > 0) == (_rng(road, "pole_side") < 0.5)


def span_mesh(d, cat):
    """(wire mesh, scale) for two poles d m apart, or None when no span mesh is within POLE_SPAN_TOL."""
    best = None
    for L in POLE_SPANS:
        name = f"SM_CC_JP_Wires{L}"
        if name not in cat:
            continue
        sc = d / L
        if abs(sc - 1.0) <= POLE_SPAN_TOL and (best is None or abs(sc - 1.0) < abs(best[1] - 1.0)):
            best = (name, sc)
    return best


def pole_plan(s0, s1, key, spans=POLE_SPANS):
    """Where along a side street's kerb (s0 to s1, the stretch away from junctions) its poles stand: evenly, a span
    of the wire meshes apart (22-34 m preferred, 14-18 m on short stretches), the stretch's ends left about equal."""
    length = s1 - s0
    if length < min(spans) * 0.5:
        return [s0 + length / 2] if length >= 4.0 else []
    best = None
    for L in spans:
        n = int(length // L)
        if n < 1:
            continue
        cover = n * L
        pref = 0.0 if 22 <= L <= 34 else 6.0        # long spans read as Japanese wiring; short ones only to fit
        score = (length - cover) + pref + 0.5 * abs(L - 30)
        if best is None or score < best[0]:
            best = (score, L, n)
    if best is None:
        return [s0 + length / 2]
    _score, L, n = best
    first = s0 + (length - n * L) / 2
    return [first + i * L for i in range(n + 1)]


def utility_poles(pl, cat, runs, space, twin=True):
    """Concrete utility poles along one side of the side streets and the wires between them. Returns (poles,
    wire spans)."""
    have = [p for p in POLES if p in cat]
    if not have:
        return 0, 0
    poles = spans = 0
    for key, sts in runs.items():
        if not sts or sts[0].cls is not None or not pole_side(key):
            continue
        ok = [st.s for st in sts if not st.junction and st.cls is None]
        if not ok:
            continue
        plan = pole_plan(ok[0], ok[-1], key)
        prev = None
        for s in plan:
            placed = None
            for ds in (0.0, 1.0, -1.0, 2.0, -2.0, 3.0):
                st = _point_on(sts, s + ds)
                if st.junction or st.cls is not None:
                    continue
                d0 = POLE_KERB if (st.pave or not twin) else POLE_KERB + 0.1
                x, y = _at(st, d0)
                yaw = _yaw(st.ox, st.oy) - 90.0        # the crossarm (Unreal +y) away from the road
                mesh = have[-1] if len(have) > 1 and _rng(key, round(st.s), "tr") < TRANSFORMER_SHARE else have[0]
                if space.keep(x, y) or not space.free(x, y, 0.15) or not space.clear(x, y, 0.4):
                    continue
                cx, cy, bl, bw = centre_for_pivot(cat, mesh, x, y, yaw)
                if space.building(x, y) or not space.footprint_ok(cx, cy, bl, bw, yaw, st.z, corners_out=False):
                    continue
                placed = (st, x, y, yaw, mesh, cx, cy)
                break
            if placed is None:
                prev = None             # no pole here: the line breaks (no span over the gap)
                continue
            st, x, y, yaw, mesh, cx, cy = placed
            pl.add("furniture", mesh, cx, cy, yaw, 1.0, z=st.z, prov=("inferred", "jp_utility_poles"))
            space.take(x, y, 0.4)
            poles += 1
            if prev is not None:
                px, py, pz, pox, poy = prev
                d = math.hypot(x - px, y - py)
                got = span_mesh(d, cat)
                if got:
                    name, scale = got
                    hx, hy = (x - px) / d, (y - py) / d
                    # the wires' crossarm side (Unreal +y, left of +x turned by the yaw) must face outwards: from
                    # the pole whose side that is
                    out_x, out_y = (pox + st.ox) / 2, (poy + st.oy) / 2
                    if -hy * out_x + hx * out_y > 0:     # Unreal +y of yaw atan2(hy, hx) is (-hy, hx)
                        ax, ay, az, bz, yw = px, py, pz, st.z, _yaw(hx, hy)
                    else:
                        ax, ay, az, bz, yw = x, y, st.z, pz, _yaw(-hx, -hy)
                    pitch = math.degrees(math.atan2(bz - az, d))
                    pitch = pitch if abs(pitch) > 0.05 else 0.0
                    cx, cy, cz, _l, _w = centre_for_pivot3(cat, name, ax, ay, az, yw, scale, pitch)
                    pl.add("sign", name, cx, cy, yw, scale, z=cz, anchor="pivot",
                           tilt=(pitch, 0.0) if pitch else None, prov=("inferred", "jp_utility_poles"))
                    spans += 1
            prev = (x, y, st.z, st.ox, st.oy)
    return poles, spans


def vending_machines(pl, cat, runs, space, twin=True):
    """Drinks vending machines with their backs to a building front along side streets and tertiary roads.
    Returns the number placed."""
    have = [m for m in VENDING if m in cat] or (["SM_CarlaCola"] if "SM_CarlaCola" in cat else [])
    if not have:
        return 0
    n = 0
    for key, sts in runs.items():
        if not sts:
            continue
        s = sts[0].s + _rng(key, "v0") * VENDING_EVERY
        while s < sts[-1].s:
            st = _point_on(sts, s)
            s += VENDING_EVERY
            p = P_VENDING.get(st.cls, 0.0)
            if st.junction or _rng(key, round(st.s), "vend") >= p:
                continue
            mesh = have[int(_rng(key, round(st.s), "vm") * len(have))]
            L, W, _H = cat.size(mesh)
            # walk out from the pavement's far edge to the first building
            d = (st.pave if twin else 0.0) + 0.25
            front = None
            while d < (st.pave if twin else 0.0) + VENDING_REACH:
                if space.building(*_at(st, d)):
                    front = d
                    break
                d += 0.25
            if front is None:
                continue
            yaw = _yaw(st.ox, st.oy) - 90.0       # the front (Unreal -y) towards the road
            for i in range(2 if _rng(key, round(st.s), "pair") < P_VENDING_PAIR else 1):
                along = i * (L + 0.05)
                x, y = _at(st, front - 0.3 - W / 2)
                x, y = x + st.hx * along, y + st.hy * along
                if space.keep(x, y) or not space.free(x, y, 0.3) or not space.clear(x, y, 0.6):
                    break
                if not space.footprint_ok(x, y, L, W, yaw, st.z):
                    break
                pl.add("furniture", mesh if i == 0 else have[int(_rng(key, round(st.s), i) * len(have))], x, y,
                       yaw, 1.0, z=st.z, prov=("generated", "jp_vending"))
                space.take(x, y, 0.7)
                n += 1
    return n


def add_to_scenery(pl, cat, cmap, carla, geo, mc, sc, mdir, blds, free, log=print):
    """streetlook.add_to_scenery calls this for a map in Japan: the layer described in the module doc. Counts go to
    pl.counts jp_*; returns the log phrase (or None)."""
    from . import streetlife
    rdir = Path(mdir) / "real"
    pts, lu = [], None
    try:        # shops and stations (their doors), OSM entrances: the caches streetlife.py reads
        if (rdir / "osm_streetlife.json").exists():
            pts = streetlife.pois(json.loads((rdir / "osm_streetlife.json").read_text()), geo)
        if (rdir / "landuse.json").exists():
            lu = json.loads((rdir / "landuse.json").read_text())
    except (OSError, ValueError):
        pass
    roads = main_roads(mdir, mc.get("bbox"), log)
    if roads is None:
        log("scenery: Japanese street look left out: no OSM main roads (real/osm_roads.json)")
        return None
    twin = bool(mc.get("carla_level"))
    cls = RoadClass(roads, geo.to_carla)
    runs = kerb_runs(cmap, carla, bool(mc.get("lefthand")), cls, twin=twin)
    space = make_space(pl, free, blds, mdir, geo, pts, lu, log)
    lat = (mc["bbox"][0] + mc["bbox"][2]) / 2 if mc.get("bbox") else 35.0
    got = {}
    got["trees"] = street_trees(pl, cat, runs, space, lat, twin, log)
    got["planting"] = planting(pl, cat, runs, space, twin)
    got["fence_panels"], got["fence_posts"] = guard_fences(pl, cat, runs, space, twin)
    got["poles"], got["wire_spans"] = utility_poles(pl, cat, runs, space, twin)
    got["vending"] = vending_machines(pl, cat, runs, space, twin)
    for k, v in got.items():
        pl.counts[f"jp_{k}"] = v
    by = {}
    for sts in runs.values():
        if sts:
            c = sts[0].cls or "side street"
            by[c] = by.get(c, 0) + 1
    return ("Japanese street look: " + ", ".join(f"{k.replace('_', ' ')} {v}" for k, v in got.items())
            + " (kerbs: " + ", ".join(f"{k} {v}" for k, v in sorted(by.items())) + ")")


def make_space(pl, free, blds, mdir, geo, pts=(), lu=None, log=print):
    """The Space of a map being built: its lanes (pl.lane_points), buildings, crosswalks and doors, props and trees
    already placed."""
    from . import streetlife
    bpolys = [b["poly"] for b in (blds or ()) if b.get("poly") is not None]
    building = None
    if bpolys:
        from shapely.geometry import Point
        from shapely.strtree import STRtree
        tree = STRtree(bpolys)

        def building(x, y):
            p = Point(x, y)
            return any(bpolys[i].contains(p) for i in tree.query(p))
    keep = None
    try:
        ko = streetlife.keep_outs(mdir, geo, list(pts), blds, lu, log)
        if ko.tree is not None:
            from shapely.geometry import Point
            ko.geoms = [g.buffer(CROSSING_GAP) if n_ == "crossings" else g
                        for g, n_ in zip(ko.geoms, _kinds_of(ko))]
            from shapely.strtree import STRtree
            ko.tree = STRtree(ko.geoms)
        keep = ko
    except Exception as err:  # noqa: BLE001 - without them: lanes, buildings and props still hold
        log(f"scenery: Japanese street look: crosswalks and doors not read ({type(err).__name__}: {err})")
    lp = getattr(pl, "lane_points", None)
    lanes = (lambda poly, z=None: lp.hits(poly, margin=0.05, z=z)) if lp is not None else None
    trees = [(it[1], it[2]) for it in pl.items if it[6] == "tree"]
    return Space(pl, free, lanes, building, keep, streetlife.Taken(pl), trees)


def _kinds_of(ko):
    """The kind of each of a KeepOut's geometries (it keeps counts only): crossings come first (keep_outs)."""
    n = ko.kinds.get("crossings", 0)
    return ["crossings"] * n + ["other"] * (len(ko.geoms) - n)
