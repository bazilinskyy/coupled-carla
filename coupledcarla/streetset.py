"""A street-level view set for the realism score: views taken on the pavement or at the kerb, close to facades, parked
cars and street props, so the score, the object score and the pick pages can see what those changes do.

The photo-framed set (`realism_score.py freeze`, views.csv) is drawn evenly over the box from every photo, and most
photos are dashcams and car-roof panoramas in the middle of the road looking along it: the facades are 15-40 m away
at the sides, parked cars and props a few pixels (round 73: parking, Japanese props and facade detail scored flat;
12 of 14 facade picks "can't tell"). This set picks, from the same photo sources (Panoramax, KartaView, Mapillary,
Commons), the photos and panorama cuts whose camera stands where a pedestrian does and looks at something close:

1. candidates: every photo in the box (realism.select, thinned to one per `spacing` m, source and heading sector);
   each panorama gives eight cuts (every 45 deg), so a panorama on the road also gives the side views at its kerb;
2. geometry, from the map the views are rendered in (a baked twin's own OpenDRIVE lanes, footprints, parked.json
   slots and scenery.json props; generated maps the same): where the camera stands (pavement, open square, road
   near the kerb, road; inside a footprint or over the map's water off the lanes is dropped), how far the kerb and the nearest facade are, the share of the
   view's rays that meet a facade within NEAR_M, the parked cars and props inside the view within NEAR_M, and the
   building share the frame should have (rays against the footprints' heights): a frame that would be mostly wall
   (wall_mid over MAX_WALL_MID) is dropped, as the score cannot align it (realism_check's pose_suspect);
3. content, from the photo's own segmentation (the scorer's Cityscapes model, cached with the photos): the frame must
   show pavement or cars, a building or cars, not be mostly road (a road-centre dashcam) or sky, be a street view
   (realism_check.not_street), and its building share must agree with the geometry's (a GPS position 10 m off in a
   canyon shows another street);
4. the set: the best `n` by score, spread over the box (farthest-point order, as the frozen set).

Everything here is pure (numpy, shapely, pyproj): the geometry is read from the map folder's files, never from a
running CARLA server. tools/realism_score.py `freeze-street` drives it.
"""
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

NEAR_M = 25.0           # "close": a facade, a parked car or a prop this near the camera fills a fair part of a view
FAR_M = 80.0            # rays end here
RAYS = 15               # rays across a view's width
KERB_M = 2.5            # a camera on the carriageway this close to its edge stands at the kerb
MIN_FACADE_M = 0.5      # a camera nearer a footprint than this is in or against the wall
MAX_WALL_MID = 0.7      # predicted building share of the middle of the frame (realism_check's wall_share is 0.8)
PROP_KINDS = ("furniture", "lamp", "sign", "facade", "bush", "pole", "vending", "fence")
SPACING_M = 10.0
PANO_OFFSETS = (0.0, 45.0, 90.0, 135.0, 180.0, 225.0, 270.0, 315.0)
WHERE_BONUS = {"pavement": 0.3, "open": 0.2, "kerb": 0.2, "road": 0.0}
ROAD_WEIGHT = 0.6       # a camera in the middle of the road (a side view from a panorama) counts this much
# the photo's own segmentation (groups of coupledcarla.realism): what a street-level frame must show
CONTENT = {"max_road": 0.45, "min_walk_or_car": 0.03, "min_building_or_car": 0.10, "max_sky": 0.6,
           "max_building_gap": 0.4, "max_own_vehicle": 0.15}
MAX_SPEED_KMH = 10.0    # a photo sequence moving faster than this was shot from a car or a bike: left out
MAX_IGNORED = 0.25      # people, riders and two-wheelers (ignored by the score) filling this much of a frame
OWN_ROWS = 0.12         # the bottom of a frame: a car roof, a bonnet, a helmet or handlebars of the camera's own
PANO_PITCH = 10.0       # panorama cuts look this much up: more facade, less road and less of the camera's mount


class LonLat:
    """WGS84 -> CARLA x, y from a SUMO net's <location> (netOffset + projParameter; CARLA y = -net y), without
    sumolib: geo.Geo's conversion for the maps this pipeline builds (projected nets)."""

    def __init__(self, net_xml):
        loc = None
        with open(net_xml, encoding="utf-8") as f:
            for _, el in ET.iterparse(f, events=("start",)):
                if el.tag == "location":
                    loc = el.attrib
                    break
        if loc is None:
            raise ValueError(f"{net_xml}: no <location>")
        self.offset = tuple(float(v) for v in loc.get("netOffset", "0,0").split(",")[:2])
        proj = loc.get("projParameter", "!")
        self.proj = None
        if proj != "!":
            from pyproj import Proj
            self.proj = Proj(proj)

    def __call__(self, lat, lon):
        if self.proj is None:
            x, y = lon, lat
        else:
            x, y = self.proj(lon, lat)
        return x + self.offset[0], -(y + self.offset[1])

    def inverse(self, x, y):
        """CARLA x, y -> (lat, lon)."""
        nx, ny = x - self.offset[0], -y - self.offset[1]
        if self.proj is None:
            return ny, nx
        lon, lat = self.proj(nx, ny, inverse=True)
        return lat, lon


def view_rays(yaw, hfov, n=RAYS):
    """The rays' CARLA yaws (deg) across a view's width, edge to edge."""
    if n == 1:
        return np.array([yaw], float)
    return yaw + np.linspace(-hfov / 2.0, hfov / 2.0, n)


def vfov_of(hfov, width, height):
    return math.degrees(2 * math.atan(math.tan(math.radians(hfov) / 2) * height / width))


def building_cover(dist, height, cam_h, lo, hi):
    """Share of the vertical angle range [lo, hi] (deg above the horizon) a building of `height` at `dist` covers
    from a camera cam_h above the ground (flat ground; nothing behind it seen). dist = inf: none."""
    if not math.isfinite(dist) or dist <= 0 or hi <= lo:
        return 0.0
    top = math.degrees(math.atan2(height - cam_h, dist))
    base = math.degrees(math.atan2(-cam_h, dist))
    return max(0.0, min(top, hi) - max(base, lo)) / (hi - lo)


def in_view(xy, cam, yaw, hfov, near=1.0, far=NEAR_M):
    """Mask of the points (CARLA x, y) inside a view (CARLA yaw, hfov) from near to far metres."""
    xy = np.asarray(xy, float).reshape(-1, 2)
    if not len(xy):
        return np.zeros(0, bool)
    d = xy - np.asarray(cam, float)
    dist = np.hypot(d[:, 0], d[:, 1])
    ang = (np.degrees(np.arctan2(d[:, 1], d[:, 0])) - yaw + 180.0) % 360.0 - 180.0
    return (dist >= near) & (dist <= far) & (np.abs(ang) <= hfov / 2.0)


class Scene:
    """A map's street geometry in CARLA x, y: footprints (with heights), carriageway and pavement lanes, parked-car
    slots and props. Queries: where a camera stands, kerb and facade distances, what a view sees close by."""

    def __init__(self, footprints, roads=(), walks=(), parked=(), props=(), water=None):
        """footprints: [(ring [(x, y)], height m)]; roads, walks: [ring]; parked: [(x, y)]; props: [(x, y, kind)];
        water: the map's water bodies (waterguard.Water, or a [{level, rings}] list; None: no water)."""
        from shapely import STRtree
        from shapely.geometry import Polygon
        self.fp, self.fh = [], []
        for ring, h in footprints:
            if len(ring) < 3:
                continue
            p = Polygon(ring)
            if not p.is_valid:
                p = p.buffer(0)
            if p.is_empty or p.area < 1.0:
                continue
            self.fp.append(p)
            self.fh.append(float(h or 10.0))
        self.fp_tree = STRtree(self.fp)

        def polys(rings):
            out = []
            for r in rings:
                if len(r) < 3:
                    continue
                p = Polygon(r)
                if not p.is_valid:
                    p = p.buffer(0)
                if not p.is_empty:
                    out.append(p)
            return out
        self.roads, self.walks = polys(roads), polys(walks)
        self.road_tree, self.walk_tree = STRtree(self.roads), STRtree(self.walks)
        self.parked = np.asarray([(x, y) for x, y in parked], float).reshape(-1, 2)
        self.props = np.asarray([(x, y) for x, y, _ in props], float).reshape(-1, 2)
        self.prop_kinds = [k for _, _, k in props]
        if water is not None and not hasattr(water, "level_at"):
            from .waterguard import Water
            water = Water(water)
        self.water = water if water is not None and len(water) else None

    # ------------------------------------------------------------ loading a map folder

    @classmethod
    def from_map(cls, mdir, log=print):
        """The scene of a map folder: twin_buildings.json (a twin's footprints after its road clearance cut) or
        buildings.json, map.xodr's carriageway and sidewalk lanes, parked.json's car slots, scenery.json's props,
        the water bodies (scenery.json "water", else map.xodr's twinWater: waterguard.of_mapdir)."""
        from . import odroutline as od
        mdir = Path(mdir)
        fpf = next((mdir / n for n in ("twin_buildings.json", "buildings.json") if (mdir / n).exists()), None)
        fps = []
        if fpf is not None:
            for b in json.loads(fpf.read_text()):
                p = b.get("p") if isinstance(b, dict) else None
                if p:
                    fps.append(([(float(q[0]), float(q[1])) for q in p], b.get("h") or 10.0))
        roads, walks = [], []
        if (mdir / "map.xodr").exists():
            flip = (lambda rings: [[(x, -y) for x, y in r] for r in rings])     # OpenDRIVE y north -> CARLA y
            roads = flip(od.outlines(str(mdir / "map.xodr"), od.CARRIAGEWAY)[0])
            walks = flip(od.outlines(str(mdir / "map.xodr"), od.SIDEWALK)[0])
        parked, props = [], []
        if (mdir / "parked.json").exists():     # a car's glass is a slot of its own (9 fields): the car only
            parked = [(s[1], s[2]) for s in json.loads((mdir / "parked.json").read_text()).get("slots", [])
                      if len(s) <= 8]
        if (mdir / "scenery.json").exists():
            props = [(it[1], it[2], it[6]) for it in json.loads((mdir / "scenery.json").read_text()).get("items", [])
                     if len(it) > 6 and it[6] in PROP_KINDS]
        from . import waterguard
        water = waterguard.of_mapdir(mdir)
        log(f"{mdir.name}: {len(fps)} footprints ({fpf.name if fpf else 'none'}), {len(roads)} carriageway and "
            f"{len(walks)} pavement lane runs, {len(parked)} parked-car slots, {len(props)} props, "
            f"{len(water) if water is not None else 0} water bodies")
        return cls(fps, roads, walks, parked, props, water)

    # ------------------------------------------------------------ point queries

    def _inside(self, tree, geoms, pt):
        return any(geoms[i].contains(pt) for i in tree.query(pt))

    def where(self, x, y):
        """'building', 'pavement' (a sidewalk lane), 'kerb' (the carriageway within KERB_M of its edge), 'road',
        'water' (in a water body's outline off the lanes: a photo whose GPS fell into the canal beside a quay; a lane
        on a bridge or along the quay edge stays a lane) or 'open' (none of them: a square, a pedestrian street, a
        park)."""
        from shapely.geometry import Point
        pt = Point(x, y)
        if self._inside(self.fp_tree, self.fp, pt):
            return "building"
        if self._inside(self.walk_tree, self.walks, pt):
            return "pavement"
        if self._inside(self.road_tree, self.roads, pt):
            return "kerb" if self.kerb_m(x, y) <= KERB_M else "road"
        if self.water is not None and self.water.level_at(x, y) is not None:
            return "water"
        return "open"

    def kerb_m(self, x, y, reach=30.0):
        """Distance to the carriageway's edge (inside it: to its boundary; outside: to it); inf when none is within
        reach."""
        from shapely import unary_union
        from shapely.geometry import Point
        pt = Point(x, y)
        near = [self.roads[i] for i in self.road_tree.query(pt.buffer(reach))]
        if not near:
            return math.inf
        u = unary_union(near)
        d = u.boundary.distance(pt) if u.contains(pt) else u.distance(pt)
        return float(d) if d <= reach else math.inf

    def facade_m(self, x, y, reach=60.0):
        """Distance to the nearest footprint (inf beyond reach)."""
        from shapely.geometry import Point
        pt = Point(x, y)
        idx = self.fp_tree.query(pt.buffer(reach))
        if not len(idx):
            return math.inf
        d = min(self.fp[i].distance(pt) for i in idx)
        return float(d) if d <= reach else math.inf

    def ray(self, x, y, yaw, far=FAR_M):
        """(distance, height) of the first footprint a horizontal ray from (x, y) along CARLA yaw meets (inf, 0)."""
        from shapely.geometry import LineString, Point
        a = math.radians(yaw)
        line = LineString([(x, y), (x + far * math.cos(a), y + far * math.sin(a))])
        pt = Point(x, y)
        best, h = math.inf, 0.0
        for i in self.fp_tree.query(line):
            inter = self.fp[i].boundary.intersection(line)
            if inter.is_empty:
                continue
            d = inter.distance(pt)
            if d < best:
                best, h = float(d), self.fh[i]
        return best, h

    # ------------------------------------------------------------ a view

    def features(self, x, y, yaw, hfov, width, height, cam_h=1.5, pitch=0.0):
        """What a camera at (x, y), cam_h up, looking along CARLA yaw with hfov sees close by (the geometry part of
        the street set's selection): where it stands, kerb and facade distances, the share of its rays meeting a
        facade within NEAR_M, the median ray distance, the building share of the whole frame and of its middle half
        (wall_mid, realism_check's wall_share), parked cars and props in view within NEAR_M."""
        w = self.where(x, y)
        out = {"where": w, "kerb_m": self.kerb_m(x, y), "facade_m": self.facade_m(x, y)}
        if w in ("building", "water"):
            return out
        vfov = vfov_of(hfov, width, height)
        yaws = view_rays(yaw, hfov)
        hits = [self.ray(x, y, a) for a in yaws]
        dist = np.array([d for d, _ in hits])
        mid = np.abs(yaws - yaw) <= hfov / 4.0 + 1e-6
        full = [building_cover(d, h, cam_h, pitch - vfov / 2, pitch + vfov / 2) for d, h in hits]
        half = [building_cover(d, h, cam_h, pitch - vfov / 4, pitch + vfov / 4) for (d, h), m in zip(hits, mid) if m]
        out.update(near_share=round(float((dist <= NEAR_M).mean()), 3),
                   ray_median_m=round(float(np.median(np.minimum(dist, FAR_M))), 1),
                   building_pred=round(float(np.mean(full)), 3),
                   wall_mid=round(float(np.mean(half)) if half else 0.0, 3),
                   parked=int(in_view(self.parked, (x, y), yaw, hfov).sum()),
                   props=int(in_view(self.props, (x, y), yaw, hfov, far=20.0).sum()))
        return out


def geometry_ok(f):
    """Why a candidate's geometry rules it out of the street set ("" = kept)."""
    if f.get("where") == "building":
        return "camera inside a footprint"
    if f.get("where") == "water":
        return "camera over water"
    if f.get("facade_m", math.inf) < MIN_FACADE_M:
        return "camera against a wall"
    if f.get("wall_mid", 0.0) > MAX_WALL_MID:
        return "frame mostly wall"
    if f.get("where") == "road" and f.get("near_share", 0) < 0.4 and f.get("parked", 0) < 2:
        return "road centre, nothing close at the side"
    if f.get("near_share", 0) < 0.15 and f.get("parked", 0) < 1 and f.get("props", 0) < 3:
        return "nothing close in view"
    return ""


def geometry_score(f):
    """How much close street a candidate's view holds: facades within NEAR_M, parked cars, props, and where the
    camera stands (pavement first)."""
    s = (f.get("near_share", 0.0) + 0.5 * min(f.get("parked", 0), 4) / 4 + 0.4 * min(f.get("props", 0), 6) / 6
         + WHERE_BONUS.get(f.get("where"), 0.0))
    return s * (ROAD_WEIGHT if f.get("where") == "road" else 1.0)


def sequence_speeds(records, min_steps=3):
    """{(source, sequence): median speed in km/h} of the photo sequences: from consecutive captures 0.3-30 s apart.
    A camera on a car or a bike shows its mount in the frame (a bonnet, a dashboard, a roof, a helmet, handlebars),
    which no render has, and the segmentation does not see it (it calls a glossy roof or a dashboard "road"): the
    street set keeps the sequences walked (median speed up to MAX_SPEED_KMH) and single photos. Sequences with fewer
    than min_steps such steps are unknown (not in the result, kept)."""
    from .realism import metres, utc_time
    by = {}
    for r in records:
        if r.get("sequence") and r.get("time"):
            t = utc_time(r["time"], r["lon"], r.get("lat"))
            if t is not None:
                by.setdefault((r["source"], r["sequence"]), []).append((t, r["lat"], r["lon"]))
    out = {}
    for key, pts in by.items():
        pts.sort()
        v = []
        for (t1, la1, lo1), (t2, la2, lo2) in zip(pts, pts[1:]):
            dt = (t2 - t1).total_seconds()
            if 0.3 <= dt <= 30.0:
                v.append(metres(la1, lo1, la2, lo2) / dt * 3.6)
        if len(v) >= min_steps:
            out[key] = float(np.median(v))
    return out


def own_vehicle(groups, rows=OWN_ROWS):
    """Share of the frame's bottom rows that is vehicle, rider or bicycle (realism groups; the last two are the
    score's ignored class): the camera's own car roof, bonnet, helmet or handlebars, which no render has."""
    from .realism import GROUPS, IGNORE
    h = groups.shape[0]
    bottom = groups[max(0, h - max(1, int(round(h * rows)))):]
    return float(np.isin(bottom, (GROUPS.index("vehicle"), IGNORE)).mean())


def content_ok(fr, building_pred=None, limits=CONTENT, own=0.0, ignored=0.0):
    """Why a photo's own segmentation (realism.fractions of its groups at the view's pose) rules it out ("" =
    kept); building_pred: the geometry's building share, which the photo's must not differ from by more than
    max_building_gap (a position off by a street); own: own_vehicle() of the frame; ignored: the share of the frame
    the score ignores (people, riders, two-wheelers)."""
    walk, car, bld = fr.get("sidewalk", 0.0), fr.get("vehicle", 0.0), fr.get("building", 0.0)
    if own > limits["max_own_vehicle"]:
        return "the camera's own car or bike in the frame"
    if ignored > MAX_IGNORED:
        return "people or bikes fill the frame"
    if fr.get("road", 0.0) > limits["max_road"]:
        return "mostly road (a road-centre view)"
    if fr.get("sky", 0.0) > limits["max_sky"]:
        return "mostly sky"
    if walk + car < limits["min_walk_or_car"]:
        return "no pavement and no cars"
    if bld + car < limits["min_building_or_car"]:
        return "no building and no cars"
    if building_pred is not None and abs(bld - building_pred) > limits["max_building_gap"]:
        return f"building share {bld:.2f} where the map has {building_pred:.2f} (position off?)"
    return ""


def content_score(fr):
    return fr.get("sidewalk", 0.0) + fr.get("vehicle", 0.0) + 0.5 * fr.get("building", 0.0)


def street_class(f):
    """The view's kind in the report: pavement / open / kerb / side (a road-centre panorama's side view)."""
    return {"road": "side"}.get(f.get("where"), f.get("where", "?"))


# ---------------------------------------------------------------- views sampled from the map (no photo)

SAMPLE_HFOV = 75.0
SAMPLE_SIZE = (768, 576)
SAMPLE_CAM_H = 1.6
SAMPLE_TURNS = (0.0, 180.0, 25.0, -25.0, 155.0, -155.0)     # along the pavement either way, and a little off it


def _axis(poly):
    """The direction (deg, CARLA yaw) of a lane run's long side (its minimum rotated rectangle)."""
    r = list(poly.minimum_rotated_rectangle.exterior.coords)
    best, ang = 0.0, 0.0
    for (x0, y0), (x1, y1) in zip(r, r[1:]):
        d = math.hypot(x1 - x0, y1 - y0)
        if d > best:
            best, ang = d, math.degrees(math.atan2(y1 - y0, x1 - x0))
    return ang


def sample_views(scene, n, seed=17, inside=None, tries=40, spacing=25.0):
    """Up to n camera poses on the map's pavements (its sidewalk lanes; the carriageway's edge where it has none),
    each looking along the pavement or a little off it, the best of SAMPLE_TURNS by geometry_score among those
    geometry_ok keeps, at least `spacing` m apart: [(x, y, yaw, features)]. inside(x, y): only points it accepts
    (the box). For the pick pages (two renders, no photo); they have no realism index."""
    import random
    rng = random.Random(seed)
    polys = scene.walks or scene.roads
    if not polys:
        return []
    areas = np.array([p.area for p in polys], float)
    if areas.sum() <= 0:
        return []
    cum = np.cumsum(areas / areas.sum())
    out = []
    w, h = SAMPLE_SIZE
    for _ in range(n * tries):
        if len(out) >= n:
            break
        poly = polys[min(int(np.searchsorted(cum, rng.random())), len(polys) - 1)]
        x0, y0, x1, y1 = poly.bounds
        from shapely.geometry import Point
        pt = None
        for _ in range(20):
            q = Point(rng.uniform(x0, x1), rng.uniform(y0, y1))
            if poly.contains(q):
                pt = q
                break
        if pt is None or (inside is not None and not inside(pt.x, pt.y)):
            continue
        if any(math.hypot(pt.x - o[0], pt.y - o[1]) < spacing for o in out):
            continue
        axis = _axis(poly)
        best = None
        for turn in SAMPLE_TURNS:
            yaw = (axis + turn) % 360.0
            f = scene.features(pt.x, pt.y, yaw, SAMPLE_HFOV, w, h, SAMPLE_CAM_H)
            if geometry_ok(f):
                continue
            sc = geometry_score(f)
            if best is None or sc > best[3]:
                best = (pt.x, pt.y, yaw, sc, f)
        if best is not None:
            out.append((best[0], best[1], best[2], best[4]))
    return out


def sampled_view(k, lat, lon, yaw, local_time):
    """A views.csv row for a pose sampled from the map (source "twin": no photo)."""
    w, h = SAMPLE_SIZE
    heading = (yaw + 90.0) % 360.0          # CARLA yaw -> compass heading (geo.heading_to_yaw's inverse)
    return {"id": f"twin_{k:03d}", "source": "twin", "src_id": f"twin_{k:03d}", "kind": "sampled",
            "lat": round(lat, 7), "lon": round(lon, 7), "heading": round(heading, 2), "pitch": 0.0, "roll": 0.0,
            "hfov": SAMPLE_HFOV, "width": w, "height": h, "height_m": SAMPLE_CAM_H, "projection": "pinhole",
            "src_heading": round(heading, 2), "utc": "", "local_time": local_time, "sun_alt": "", "url": "",
            "url_sd": "", "page": "", "licence": "", "author": "", "camera": "", "sequence": "", "accuracy_m": ""}
