"""People in a still: the pedestrians and cyclists a trial would have around one camera, for the realism renders
(tools/realism_check.py render --people).

A street photo has people in it (round 72's photos: 2-4 people and up to 1.4 riders per view on every place, 1-3 %
of the pixels), and the renders had none. This module puts them in the way the simulator itself populates a place,
from the place's own data and never from the photo being compared:

  how many      walkers: the crowd's walkers per km of kerb (crowdpeds.behaviour: 14 at CROWD's world pedestrian
                rate x the place's CROWD pedestrians per minute, x its night/day ratio at night) x the place type
                around the camera (landuse.py: campus, pedestrian zone, station, shopping, ... persons factor);
                cyclists: the bike window's floor of bikes per km of route (traffic.py: 2 kerbs x 14 walkers per km x
                CROWD's bicycles per person of the place x the place type's bicycles factor), at least CROWD's bicycles
                per motor vehicle x the moving cars of the view (bikewindow.target); day or night from the photo's
                local time (crowdtraffic.is_night); counted only on the kerb and lanes the camera sees past the
                map's buildings (visible: of r73p's kerb in the field of view 30 % was hidden in Salamanca,
                49 % in Shibuya), and times the people calibration (peoplecal.py, data/people_calibration.json:
                the factor that makes the objects score's detector count as many people in the renders as in the
                place's photos; its place's, else its place type's: round 76, TU/e x0.55 walkers, Salamanca x4.8)
  where         walkers on the crowd's own kerb lines (crowdpeds.kerb_segments: off the lanes, out of buildings and
                out of the water), weighted by the crowd's attraction (shops, food, stations, bus stops, pedestrian
                counts: crowdpeds.attraction), so a view expects walkers per km x the kerb in it x its relative
                attraction; in clusters (plan_walkers: centres at doors, crosswalks and stops, hotspots), off the
                kerb samples' grid; cyclists on the lanes bikes may use (cycle tracks `TRACK_WEIGHT` x as likely),
                at the outer edge of a shared lane, riding its way
  who           walker blueprints of the place's street mix (walkerlooks.py), in groups of 1-5 (livingcity
                .group_sizes, Moussaid et al. 2010), `STAND_SHARE` of the units standing, the others walking along
                the kerb at the place's CROWD walking speed (mid-stride in the still); dressed per view
                (walkerlooks.Looks.dress_view): no outfit twice while the place's pool has another, colours and
                bodies spread, women and men balanced, warmth by the season; bikes of traffic.bike_types, alike
                likely and none twice in a view, their riders (bikeriders.py) counted as people of the view
  the view      inside the camera's field of view (+ `MARGIN_DEG`), from `NEAR_M` (nobody blocks the lens) to `FAR_M`;
                a Poisson draw around the expected number, seeded by the view's id (A/B rounds see the same people)

Positions stand on the level's own ground (geo.level_ground: a vertical ray, never a waypoint looked up at z = 0).
Everything that fails skips the person (a refused spawn: a parked car or a tree there) or the view's people, never
the view. The pure parts (sites, zone, counts, plans) need no server (tests/test_stillpeople.py).
"""
import math
import random

import numpy as np

NEAR_M = 3.0          # nobody nearer the camera than this (blocking the view)
FAR_M = 60.0          # nor further (a walker there is a few pixels)
MARGIN_DEG = 8.0      # beyond the render's (wide) field of view each side: an arm or a wheel at the edge
STEP_M = 2.5          # m between kerb samples (crowdpeds.kerb_segments' step)
BIKE_STEP_M = 5.0     # m between bike lane samples
UNIT_GAP_M = 2.0      # walking units at least this far apart
BIKE_GAP_M = 6.0      # bikes at least this far apart
STAND_SHARE = 0.3     # walking units standing (talking, waiting, looking at a phone or a window): an assumption
TRACK_WEIGHT = 3.0    # a lane for bikes only against a shared one (bikewindow.DEFAULTS["track_weight"])
EDGE_GAP_M = 0.7      # a cyclist on a shared lane rides this far inside its outer edge
MAX_WALKERS = 40      # per view, at most (a dense crossing: the server's cost)
MAX_BIKES = 12
WALKERS_PER_KM = 14.0  # crowdpeds.DEFAULTS["walkers_per_km"]: the floor of bikes per km uses the same 14
# where in the view (round 76, crowd76): r73p's walkers stood on the kerb samples' 2.5 m grid, spread evenly over the
# kerb in view (rows of small walkers along far pavements), many of them behind buildings
CLUSTER_UNITS = 3.0    # walking units per cluster on average (people gather at a door, a crossing, a stop: assumed)
CLUSTER_SIGMA_M = 5.0  # a cluster's spread around its centre
HOT_SIGMA_M = 10.0     # a door, a crosswalk or a stop draws cluster centres from about this far
HOT_BOOST = 4.0        # a kerb sample at one is 1 + this times as likely a centre
ALONG_JITTER_M = STEP_M / 2   # off the kerb samples' grid
AWAY_JITTER_M = 0.6    # and a little further onto the pavement
SIGHT_END_M = 1.0      # the last metre of the line of sight to a walker is not checked (it stands at a facade)
# a CARLA bicycle comes with its rider, who wears a walker's outfit (bikeriders.rider_of), so a view with an omafiets
# does not also get walker 0048 walking past in the same red jacket; on a server without more riders (bikeriders.py)
# the stills draw the three bikes alike (each is a person, not a share of the fleet), no bike twice in a view


# --- pure: the places people can be -------------------------------------------------------------------------------

def walker_sites(segments, att):
    """Kerb samples of the crowd's segments as arrays (CARLA x, y; heading along the kerb, CARLA yaw; unit vector
    away from the road; weight). The weight is the sample's attraction over the mean of the map's walkable samples:
    a view expects walkers_per_km x STEP_M / 1000 x weight at each sample (1 on an average kerb)."""
    xy, yaw, away, w = [], [], [], []
    for s, sides in zip(segments, att):
        walk = getattr(s, "walkable", (True, True))
        for k in (0, 1):
            if not walk[k]:
                continue
            pts, other = s.sides[k], s.sides[1 - k]
            for i, (x, y) in enumerate(pts):
                (x0, y0), (x1, y1) = pts[max(0, i - 1)], pts[min(len(pts) - 1, i + 1)]
                ox, oy = other[i]
                d = math.hypot(x - ox, y - oy) or 1.0
                xy.append((x, -y))                                       # geo.net -> CARLA
                yaw.append(math.degrees(math.atan2(-(y1 - y0), x1 - x0)))
                away.append(((x - ox) / d, -(y - oy) / d))
                w.append(float(sides[k][i]))
    w = np.asarray(w, float)
    pos = w[w > 0]
    if len(pos):
        w = w / pos.mean()
    return {"xy": np.asarray(xy, float).reshape(-1, 2), "yaw": np.asarray(yaw, float), "away": np.asarray(
        away, float).reshape(-1, 2), "w": w}


def _outer_sign(shape, others):
    """+1 when the polyline's right side faces away from the points `others` (the rest of the road), else -1."""
    if not others:
        return 1.0
    (ax, ay), (bx, by) = shape[0][:2], shape[-1][:2]
    mx, my = (ax + bx) / 2, (ay + by) / 2
    rx, ry = by - ay, -(bx - ax)          # the right normal (net x, y)
    ox = sum(p[0] for p in others) / len(others)
    oy = sum(p[1] for p in others) / len(others)
    return 1.0 if rx * (mx - ox) + ry * (my - oy) >= 0 else -1.0


def bike_sites(net, step=BIKE_STEP_M, offset=(0.0, 0.0)):
    """Where a cyclist rides, as arrays (CARLA x, y; CARLA yaw of the lane's way; road: the edge carries cars too;
    only: a lane for bikes only). One lane per edge (each way of a road): its outermost lane bikes may use, at
    EDGE_GAP_M inside its outer edge when it is shared (a cyclist keeps to the kerb), on its middle when bikes only.
    net: the SUMO net the trial's bikes ride (map.net.xml, with its cycle tracks); offset: map.net's netOffset minus
    geo.net's (run.py's BridgeHelper.offset): CARLA x = x - off x, CARLA y = -(y - off y)."""
    ox_, oy_ = offset
    xy, yaw, road, only = [], [], [], []
    edges = {e.getID(): e for e in net.getEdges() if getattr(e, "getFunction", lambda: "")() != "internal"}
    from . import crowdpeds
    other = crowdpeds.opposites(edges)
    for eid, e in sorted(edges.items()):
        lanes = [ln for ln in e.getLanes() if ln.allows("bicycle")]
        if not lanes:
            continue
        lane = min(lanes, key=lambda ln: ln.getIndex())
        bikes_only = not lane.allows("passenger") and not lane.allows("bus")
        cars = any(ln.allows("passenger") for ln in e.getLanes())
        shape = [tuple(p[:2]) for p in lane.getShape()]
        if len(shape) < 2:
            continue
        off = 0.0
        if not bikes_only:
            def pts(lns):
                return [tuple(p[:2]) for ln in lns for p in ln.getShape()]
            inner = [ln for ln in e.getLanes() if ln.getIndex() > lane.getIndex()]
            outer = [ln for ln in e.getLanes() if ln.getIndex() < lane.getIndex()]    # a sidewalk lane
            opp = other.get(eid)
            if inner:
                sign = _outer_sign(shape, pts(inner))
            elif opp is not None:
                sign = _outer_sign(shape, pts(opp.getLanes()))
            elif outer:
                sign = -_outer_sign(shape, pts(outer))
            else:
                sign = 1.0
            off = sign * max(0.0, lane.getWidth() / 2 - EDGE_GAP_M)
        for (x0, y0), (x1, y1) in zip(shape, shape[1:]):
            seg = math.hypot(x1 - x0, y1 - y0)
            if seg < 1e-6:
                continue
            ux, uy = (x1 - x0) / seg, (y1 - y0) / seg
            n = max(1, int(seg // step))
            for j in range(n):
                t = (j + 0.5) * seg / n
                x, y = x0 + ux * t + uy * off, y0 + uy * t - ux * off     # right normal (uy, -ux) x off
                xy.append((x - ox_, -(y - oy_)))
                yaw.append(math.degrees(math.atan2(-uy, ux)))
                road.append(cars)
                only.append(bikes_only)
    return {"xy": np.asarray(xy, float).reshape(-1, 2), "yaw": np.asarray(yaw, float),
            "road": np.asarray(road, bool), "only": np.asarray(only, bool)}


def in_view(xy, cam_xy, yaw, hfov, near=NEAR_M, far=FAR_M, margin=MARGIN_DEG):
    """Mask of the points (CARLA x, y) a camera at cam_xy looking along CARLA yaw with horizontal fov hfov sees,
    from near to far metres."""
    if not len(xy):
        return np.zeros(0, bool)
    d = xy - np.asarray(cam_xy, float)
    dist = np.hypot(d[:, 0], d[:, 1])
    ang = (np.degrees(np.arctan2(d[:, 1], d[:, 0])) - yaw + 180.0) % 360.0 - 180.0
    return (dist >= near) & (dist <= far) & (np.abs(ang) <= hfov / 2.0 + margin)


def sight_of(items):
    """The building walls that block a camera's sight: {"e": (n, 4) wall segments x0 y0 x1 y1, "owner": (n,) their
    footprint, "items": the footprints} from inbuildings.load_footprints items (CARLA x, y); None without any."""
    e, owner = [], []
    for k, it in enumerate(items or ()):
        ring = list(it[4])
        if len(ring) > 1 and ring[0] == ring[-1]:
            ring = ring[:-1]
        for a, b in zip(ring, ring[1:] + ring[:1]):
            e.append((a[0], a[1], b[0], b[1]))
            owner.append(k)
    if not e:
        return None
    return {"e": np.asarray(e, float), "owner": np.asarray(owner, int), "items": list(items)}


def sight_for_map(mdir, log=print):
    """sight_of the map's footprints (a twin's cut footprints, else buildings.json); None without them."""
    from . import inbuildings
    try:
        fp = inbuildings.footprints_path(mdir)
        return sight_of(inbuildings.load_footprints(fp)) if fp else None
    except Exception as err:  # noqa: BLE001 - without walls every kerb in the field of view counts
        log(f"people: no building walls ({type(err).__name__}: {err}); people behind buildings too")
        return None


def visible(xy, cam_xy, sight, far=FAR_M, end=SIGHT_END_M, chunk=256):
    """Mask of the points (CARLA x, y) a camera at cam_xy sees past the buildings: the line of sight, but for its
    last `end` m, crosses no wall of sight (sight_of). The footprint the camera stands in (an arcade, a passage)
    does not block. All True without walls."""
    xy = np.asarray(xy, float).reshape(-1, 2)
    ok = np.ones(len(xy), bool)
    if sight is None or not len(xy):
        return ok
    cx, cy = float(cam_xy[0]), float(cam_xy[1])
    e = sight["e"]
    reach = far + end
    near = (np.minimum(e[:, 0], e[:, 2]) <= cx + reach) & (np.maximum(e[:, 0], e[:, 2]) >= cx - reach) & (
        np.minimum(e[:, 1], e[:, 3]) <= cy + reach) & (np.maximum(e[:, 1], e[:, 3]) >= cy - reach)
    if not near.any():
        return ok
    from .inbuildings import point_in_ring
    inside = []
    for k in set(sight["owner"][near].tolist()):
        b = sight["items"][k]
        if b[0] <= cx <= b[2] and b[1] <= cy <= b[3] and point_in_ring(cx, cy, b[4]):
            inside.append(k)
    if inside:
        near &= ~np.isin(sight["owner"], inside)
    E = e[near]
    a, s = E[:, :2], E[:, 2:] - E[:, :2]
    d = xy - (cx, cy)
    L = np.hypot(d[:, 0], d[:, 1])
    r = d * (np.maximum(0.0, L - end) / np.maximum(L, 1e-9))[:, None]
    ac = a - (cx, cy)
    for i in range(0, len(xy), chunk):
        rr = r[i:i + chunk]
        den = rr[:, None, 0] * s[None, :, 1] - rr[:, None, 1] * s[None, :, 0]
        with np.errstate(divide="ignore", invalid="ignore"):
            t = (ac[None, :, 0] * s[None, :, 1] - ac[None, :, 1] * s[None, :, 0]) / den
            u = (ac[None, :, 0] * rr[:, None, 1] - ac[None, :, 1] * rr[:, None, 0]) / den
        hit = (np.abs(den) > 1e-12) & (t >= 0) & (t <= 1) & (u >= 0) & (u <= 1)
        ok[i:i + chunk] = ~hit.any(axis=1)
    return ok


def hot_weights(xy, hot_xy, sigma=HOT_SIGMA_M, boost=HOT_BOOST, chunk=32):
    """1 + boost x exp(-d^2 / 2 sigma^2) per point (CARLA x, y), d its distance to the nearest hotspot (a building
    entrance, a crosswalk, a stop): where clusters of people form. Ones without hotspots."""
    xy = np.asarray(xy, float).reshape(-1, 2)
    h = np.ones(len(xy))
    hot = np.asarray(hot_xy if hot_xy is not None else [], float).reshape(-1, 2)
    if not len(hot) or not len(xy):
        return h
    d2 = np.full(len(xy), np.inf)
    for i in range(0, len(hot), chunk):
        d2 = np.minimum(d2, ((xy[:, None, :] - hot[None, i:i + chunk, :]) ** 2).sum(-1).min(1))
    return 1.0 + boost * np.exp(-d2 / (2.0 * sigma ** 2))


# --- pure: how many ------------------------------------------------------------------------------------------------

def poisson(lam, rng):
    """A Poisson draw (Knuth; lam is a few dozen at most here)."""
    if lam <= 0:
        return 0
    if lam > 60:
        return max(0, int(round(rng.gauss(lam, math.sqrt(lam)))))
    limit, k, p = math.exp(-lam), 0, 1.0
    while True:
        p *= rng.random()
        if p <= limit:
            return k
        k += 1


def expected_walkers(sites, mask, walkers_per_km, local=1.0):
    """Walkers a view expects: walkers per km of kerb x the kerb in view x its relative attraction x the place type."""
    if not mask.any():
        return 0.0
    return float(walkers_per_km) * STEP_M / 1000.0 * float(sites["w"][mask].sum()) * float(local)


def bikes_per_km(bicycles_per_min, world_persons_per_min, bicycles_factor=1.0):
    """The bike window's floor of bikes per km of route, as traffic.py sets traffic._bikes_per_route_km: the crowd's
    walkers per km on 2 kerbs at CROWD's bicycles per person of the place, x the place type's bicycles."""
    wp = world_persons_per_min or 17.2
    return 2 * WALKERS_PER_KM * float(bicycles_per_min) / wp * float(bicycles_factor)


def expected_bikes(sites, mask, per_km, ratio=0.0, motors=0):
    """Bikes a view expects: per_km per km of road (both ways: half per km of each way's lane) in view, at least
    `ratio` bikes per motor vehicle in it (bikewindow.target, without its rounding). A view without a car road
    counts its bike-only tracks instead."""
    if not mask.any():
        return 0.0
    on_road = mask & sites["road"]
    n = on_road.sum() if on_road.any() else (mask & sites["only"]).sum()
    km = n * BIKE_STEP_M / 1000.0
    return max(float(per_km) / 2.0 * km, float(ratio or 0.0) * float(motors or 0))


# --- pure: who stands where -----------------------------------------------------------------------------------------

def _pick(idx, weights, rng, taken, gap, xy, tries=25):
    """An index of idx (weighted) at least gap m from the points taken; None after `tries` misses."""
    if not len(idx):
        return None
    w = np.maximum(np.asarray(weights, float), 0.0)
    if w.sum() <= 0:
        w = np.ones(len(idx))
    cum = np.cumsum(w)
    for _ in range(tries):
        j = int(idx[min(len(idx) - 1, int(np.searchsorted(cum, rng.random() * cum[-1], side="right")))])
        if all(math.hypot(xy[j][0] - tx, xy[j][1] - ty) >= gap for tx, ty in taken):
            return j
    return None


MEMBER_OFFSETS = [(0.75, 0.0), (0.0, 1.0), (0.75, 1.0), (0.0, 2.0)]   # (away from the road, back) of members 2-5


def plan_walkers(sites, mask, n_people, rng, speed=(1.35, 0.2), density=1.0, cam_xy=None, near=NEAR_M,
                 clustered=True):
    """[{x, y, yaw, speed, unit}] of n_people walkers in groups (livingcity.group_sizes) at kerb samples in mask: a
    walking unit heads along the kerb (either way) at the place's speed (a group slower), a standing one
    (STAND_SHARE) faces any way. Members stand beside (away from the road) and behind their leader. cam_xy: members
    nearer than `near` to the camera are left out.

    clustered (default): the units gather as people do, in clusters (a Thomas process on the kerb): about one
    cluster per CLUSTER_UNITS units, its centre a kerb sample drawn by attraction x hot_weights (sites["hot"]:
    doors, crosswalks, stops), each unit within about CLUSTER_SIGMA_M of its cluster's centre, off the samples' grid
    (ALONG_JITTER_M along the kerb, up to AWAY_JITTER_M onto the pavement). Without: each unit on its own by
    attraction (round 73)."""
    from .livingcity import group_sizes, group_speed_factor
    idx = np.nonzero(mask)[0]
    if n_people <= 0 or not len(idx):
        return []
    sizes = group_sizes(int(n_people), density, rng)
    w = np.maximum(np.asarray(sites["w"], float)[idx], 0.0)
    centres = []
    if clustered:
        hot = np.asarray(sites.get("hot", np.ones(len(sites["xy"]))), float)[idx]
        n_cl = max(1, min(len(sizes), 1 + poisson(max(0.0, len(sizes) / CLUSTER_UNITS - 1.0), rng)))
        ctaken = []
        for _ in range(n_cl):
            j = _pick(idx, w * hot, rng, ctaken, 2.0 * CLUSTER_SIGMA_M, sites["xy"])
            if j is None:
                break
            ctaken.append(tuple(sites["xy"][j]))
            centres.append(sites["xy"][j])
    pts = sites["xy"][idx]
    out, taken = [], []
    for u, k in enumerate(sizes):
        if centres:
            c = centres[u] if u < len(centres) else centres[rng.randrange(len(centres))]
            d2 = ((pts - c) ** 2).sum(1)
            wu = w * np.exp(-d2 / (2.0 * CLUSTER_SIGMA_M ** 2))
            if wu.sum() <= 0:
                wu = w
        else:
            wu = w
        j = _pick(idx, wu, rng, taken, UNIT_GAP_M, sites["xy"])
        if j is None and centres:      # the cluster is full: anywhere in view
            j = _pick(idx, w, rng, taken, UNIT_GAP_M, sites["xy"])
        if j is None:
            break
        x, y = (float(v) for v in sites["xy"][j])
        ax, ay = sites["away"][j]
        if clustered:          # off the 2.5 m grid of kerb samples: no evenly spaced rows (still UNIT_GAP_M apart)
            ka = math.radians(float(sites["yaw"][j]))
            al, aw = rng.uniform(-ALONG_JITTER_M, ALONG_JITTER_M), rng.uniform(0.0, AWAY_JITTER_M)
            jx, jy = x + math.cos(ka) * al + ax * aw, y + math.sin(ka) * al + ay * aw
            if all(math.hypot(jx - tx, jy - ty) >= UNIT_GAP_M for tx, ty in taken):
                x, y = jx, jy
        taken.append((x, y))
        standing = rng.random() < STAND_SHARE
        head = float(sites["yaw"][j]) + (180.0 if rng.random() < 0.5 else 0.0)
        if standing:
            head = rng.uniform(-180.0, 180.0)
            v = 0.0
        else:
            v = max(0.6, min(2.2, rng.gauss(*speed))) * group_speed_factor(k, density)
        fx, fy = math.cos(math.radians(head)), math.sin(math.radians(head))
        for m, (px, py, yaw) in enumerate(member_spots(x, y, (ax, ay), (fx, fy), head, k, standing, rng)):
            if cam_xy is not None and math.hypot(px - cam_xy[0], py - cam_xy[1]) < near:
                continue
            if any(math.hypot(px - o["x"], py - o["y"]) < PERSON_GAP_M for o in out if o["unit"] != u):
                continue       # on another group's person: left out (bodies never overlap in a still)
            out.append({"x": px, "y": py, "yaw": (yaw + 180.0) % 360.0 - 180.0, "speed": round(v, 2), "unit": u})
    return out


PERSON_GAP_M = 0.7      # people of different groups at least this far apart, centre to centre (walkerspace.BODY)
CIRCLE_M = {2: 0.42, 3: 0.5, 4: 0.58, 5: 0.65}   # a standing group's circle radius (Kendon's F-formation o-space)


def member_spots(x, y, away, fwd, head, k, standing, rng):
    """[(x, y, yaw)] of a group of k: walking, in walkerspace.FORMATION's abreast/V/line offsets (the lateral one away
    from the road, ~0.75 m apart: Moussaid et al. 2010), facing its way; standing, on a small circle facing its
    centre (an F-formation, Kendon 1990: people talking face each other) that starts at the leader's spot."""
    from .walkerspace import formation_offset
    ax, ay = away
    fx, fy = fwd
    if standing and k > 1:
        r = CIRCLE_M.get(k, 0.65)
        cx, cy = x + ax * r, y + ay * r                       # the circle's centre, away from the road
        a0 = math.atan2(y - cy, x - cx)
        out = []
        for m in range(k):
            a = a0 + 2.0 * math.pi * m / k + rng.uniform(-0.15, 0.15)
            px, py = cx + r * math.cos(a), cy + r * math.sin(a)
            out.append((px, py, math.degrees(math.atan2(cy - py, cx - px)) + rng.uniform(-12.0, 12.0)))
        return out
    squeeze = 0.0 if k <= 3 else 0.5
    offs = [(0.0, 0.0)] + [formation_offset(k, m, squeeze) for m in range(1, k)]
    low = min(o[0] for o in offs)      # the leader keeps the kerb side: the others spread onto the pavement
    out = []
    for right, back in offs:
        lat = right - low
        out.append((x + ax * lat - fx * back, y + ay * lat - fy * back, head + rng.uniform(-6.0, 6.0)))
    return out


def plan_bikes(sites, mask, n_bikes, rng):
    """[{x, y, yaw}] of n_bikes cyclists on bike lane samples in mask (bike-only lanes TRACK_WEIGHT x as likely),
    BIKE_GAP_M apart, riding the lane's way."""
    idx = np.nonzero(mask)[0]
    if n_bikes <= 0 or not len(idx):
        return []
    w = np.where(sites["only"][idx], TRACK_WEIGHT, 1.0)
    out, taken = [], []
    for _ in range(int(n_bikes)):
        j = _pick(idx, w, rng, taken, BIKE_GAP_M, sites["xy"])
        if j is None:
            break
        x, y = sites["xy"][j]
        taken.append((x, y))
        out.append({"x": float(x), "y": float(y), "yaw": float(sites["yaw"][j]) + rng.uniform(-3.0, 3.0)})
    return out


def view_rng(seed, vid):
    """The view's own random generator: the same people in every round rendered with the same seed."""
    return random.Random(f"{seed}:{vid}:people")


# --- the place's rates ----------------------------------------------------------------------------------------------

class Rates:
    """The place's walkers per km of kerb, walking speed, bikes per km of route and bikes per motor vehicle, by day
    and night, and the place type's factors around a view (landuse.classify_point on real/landuse.json)."""

    def __init__(self, tc, mdir, bbox, log=print, fetch_landuse=True):
        self.tc, self.mdir, self.bbox, self.log = tc, mdir, bbox, log
        self._cache = {}
        self.osm = None
        try:
            from . import landuse
            if landuse.settings(tc).get("enabled", True):
                lt = landuse.settings(tc).get("type", "auto")
                if lt != "auto":
                    self.fixed = landuse.factors(lt)
                elif fetch_landuse or (mdir / "real" / "landuse.json").exists():
                    self.osm = landuse.fetch(mdir, bbox)
        except Exception as err:  # noqa: BLE001 - no place types: the city's rates everywhere
            log(f"people: no place types ({type(err).__name__}: {err}); the city's rates everywhere")
            self.osm = None

    fixed = None

    def at(self, night):
        if night not in self._cache:
            from . import crowdpeds, crowdtraffic
            wc = {**crowdpeds.DEFAULTS, **((self.tc.get("traffic") or {}).get("walkers") or {})}
            wc.pop("_local_persons", None)
            p = crowdpeds.behaviour(wc, self.tc, self.bbox, night, self.mdir / "real" / "crowdpeds_country.json")
            out = {"walkers_per_km": p["walkers_per_km"], "speed": (p["speed_median"], p["speed_sd"]),
                   "country": p["country"], "bicycles_per_min": 0.0, "bikes_per_motor": 0.0,
                   "world_persons": 17.2}
            try:
                s = crowdtraffic.settings(self.tc)
                lat, lon = (self.bbox[0] + self.bbox[2]) / 2, (self.bbox[1] + self.bbox[3]) / 2
                ct = crowdtraffic.plan_for(p["country"], lat, lon, None, dict(s, night=bool(night)))
                out.update(bicycles_per_min=ct["rates"]["bicycles"], bikes_per_motor=ct["bikes_per_motor"],
                           world_persons=crowdtraffic.table()["world"]["per_min"]["persons"] or 17.2)
            except Exception as err:  # noqa: BLE001 - no bike rates: no cyclists
                self.log(f"people: no bike rates ({type(err).__name__}: {err})")
            self._cache[night] = out
        return self._cache[night]

    def place_type(self, lat, lon):
        """(type, {persons, bicycles, ...}) around a view."""
        from . import landuse
        if self.fixed is not None:
            return "fixed", self.fixed
        if self.osm is None or lat is None:
            return "urban", landuse.factors("urban")
        try:
            t, _ = landuse.classify_point(lat, lon, self.osm)
        except Exception:  # noqa: BLE001
            t = "urban"
        return t, landuse.factors(t)


def is_night(local_time):
    """Whether a view's local time ("YYYY-MM-DD HH:MM") is night for CROWD's rates (crowdtraffic.is_night)."""
    try:
        h = int(str(local_time)[11:13])
    except ValueError:
        return False
    return h >= 20 or h < 6


def plan_view(walk, bikes, rates, vid, cam_xy, yaw, hfov, local_time="", lat=None, lon=None, motors=0, seed=1,
              scale=1.0, bike_scale=1.0, sight=None, cal=None, clustered=True):
    """Everything about one view's people that needs no server: ({walkers, bikes, expected_walkers, expected_bikes,
    place_type, people_factor, bike_factor, calibration, visible_share}). walk/bikes: walker_sites / bike_sites
    (None: none); rates: a Rates; sight: sight_of the map's buildings (None: everything in the field of view is
    seen); cal: a people calibration (peoplecal.load(); None: none); scale: times the expected walkers and cyclists,
    bike_scale: times the cyclists again. The expected numbers count only kerb and lane the camera sees past the
    buildings, times the calibration's factor of the view (its place's, else its place type's)."""
    from . import peoplecal
    rng = view_rng(seed, vid)
    r = rates.at(is_night(local_time))
    ptype, f = rates.place_type(lat, lon)
    fk, src = peoplecal.lookup(cal, lat, lon, ptype) if cal else ({"walkers": 1.0, "cyclists": 1.0}, "none")
    pf, bf = fk["walkers"] * float(scale), fk["cyclists"] * float(scale) * float(bike_scale)
    out = {"walkers": [], "bikes": [], "expected_walkers": 0.0, "expected_bikes": 0.0, "place_type": ptype,
           "people_factor": pf, "bike_factor": bf, "calibration": src, "visible_share": 1.0}
    if walk is not None and len(walk["xy"]):
        m = in_view(walk["xy"], cam_xy, yaw, hfov)
        if sight is not None and m.any():
            seen = m.copy()
            seen[m] = visible(walk["xy"][m], cam_xy, sight)
            out["visible_share"] = float(seen.sum()) / float(m.sum())
            m = seen
        e = expected_walkers(walk, m, r["walkers_per_km"], f["persons"]) * pf
        out["expected_walkers"] = e
        n = min(MAX_WALKERS, poisson(e, rng))
        dens = r["walkers_per_km"] * f["persons"] / WALKERS_PER_KM
        out["walkers"] = plan_walkers(walk, m, n, rng, r["speed"], dens, cam_xy, clustered=clustered)[:MAX_WALKERS]
    if bikes is not None and len(bikes["xy"]):
        m = in_view(bikes["xy"], cam_xy, yaw, hfov)
        if sight is not None and m.any():
            m[m] = visible(bikes["xy"][m], cam_xy, sight)
        pk = bikes_per_km(r["bicycles_per_min"], r["world_persons"], f["bicycles"])
        e = expected_bikes(bikes, m, pk, r["bikes_per_motor"] * f["bicycles"], motors) * bf
        out["expected_bikes"] = e
        brng = random.Random(f"{seed}:{vid}:people-bikes")     # its own draw: a change to the walkers keeps the bikes
        out["bikes"] = plan_bikes(bikes, m, min(MAX_BIKES, poisson(e, brng)), brng)
    return out


def pick_bikes(n, bike_ids, rng):
    """n bike blueprint ids of bike_ids for one view, all alike likely, none twice while one is left (a bike brings
    its rider: bikeriders.rider_of)."""
    out, pool = [], []
    for _ in range(int(n)):
        if not pool:
            pool = list(bike_ids)
            if not pool:
                break
        b = pool.pop(rng.randrange(len(pool)))
        out.append(b)
    return out


def dress(walkers, bike_ids, looks, rng, local_time="", lat=None):
    """Blueprint ids for a view's walkers (plan_walkers' dicts, grouped by "unit"), by looks.dress_view (no outfit
    twice in the view while the place's pool has another, colours and bodies spread, warmth by the season) with the
    view's bike riders (bikeriders.rider_of) already in it. Returns ([bp id or None per walker], the view's InView)."""
    from . import bikeriders
    from . import walkerlooks as WL
    view = WL.InView()
    for b in bike_ids:
        rid = bikeriders.rider_of(b)
        e = next((x for x in looks.entries if x["id"] == rid), None) if rid else None
        if e is not None and getattr(looks, "version", "1.0") == "1.0":
            view.add(e)
    order, units = [], {}
    for i, w in enumerate(walkers):
        if w["unit"] not in units:
            units[w["unit"]] = []
            order.append(w["unit"])
        units[w["unit"]].append(i)
    ids = looks.dress_view([[(walkers[i]["x"], walkers[i]["y"]) for i in units[u]] for u in order], rng,
                           WL.season(local_time, lat), view)
    out = [None] * len(walkers)
    for u, got in zip(order, ids):
        for i, b in zip(units[u], got):
            out[i] = b
    return out, view


def hotspots(mdir, net, log=print):
    """[(x, y)] CARLA x, y of the places people gather at on a map: building entrances (real/landuse.json, OSM),
    crosswalks (stoplines.crossings: map.xodr's, else OSM's; their centres) and bus / tram stops (osm_scenery)."""
    import json
    from pathlib import Path
    mdir = Path(mdir)
    out = []
    to_xy = net.convertLonLat2XY
    try:
        lu = mdir / "real" / "landuse.json"
        pts = json.loads(lu.read_text()).get("entrances", []) if lu.exists() else []
        from . import crowdpeds
        pts = list(pts) + [s[:2] for s in crowdpeds.transit_stops(mdir / "real")]
        for lat, lon in pts:
            x, y = to_xy(float(lon), float(lat))
            out.append((x, -y))
    except Exception as err:  # noqa: BLE001 - no doors or stops: clusters by attraction alone
        log(f"people: no doors or stops ({type(err).__name__}: {err})")
    try:
        if (mdir / "map.xodr").exists() or (mdir / "crossings.json").exists():
            from . import stoplines
            for poly in stoplines.crossings(mdir, log=lambda m: None):
                if poly:
                    out.append((sum(p[0] for p in poly) / len(poly), -sum(p[1] for p in poly) / len(poly)))
    except Exception as err:  # noqa: BLE001
        log(f"people: no crosswalks ({type(err).__name__}: {err})")
    return out


def sites_for_map(tc, mdir, net, log=print):
    """(walker sites, bike sites) of a map: the crowd's kerbs (crowdpeds.kerb_segments with the map's buildings and
    water) and attraction (its cached places, transit stops and pedestrian counts; nothing fetched), and its bike
    lanes. Either is None when it fails."""
    from . import crowdpeds
    walk = bikes = None
    try:
        wc = {**crowdpeds.DEFAULTS, **((tc.get("traffic") or {}).get("walkers") or {})}
        segs = crowdpeds.kerb_segments(net, step=STEP_M, walls=crowdpeds.walls_of(mdir),
                                       water=crowdpeds.water_of(mdir),
                                       cycle=crowdpeds.cycle_of(mdir, net, log) if wc.get("off_cycle_paths", True)
                                       else None)
        real = mdir / "real"
        pois, counts = [], []
        if wc.get("places") not in (False, "off", None):
            bbox = tc["map"]["bbox"]
            got = None
            if (real / "overture_places.json").exists():
                got = crowdpeds.overture_places(bbox, real / "overture_places.json")
            if got is None and (real / "osm_places.json").exists():
                got = crowdpeds.osm_places(bbox, real / "osm_places.json")
            pois = (got or []) + crowdpeds.transit_stops(real)
            if (real / "ped_counts.json").exists():
                counts = crowdpeds.ped_counts(bbox, real / "ped_counts.json").get("counts") or []
        to_xy = net.convertLonLat2XY
        att = crowdpeds.attraction(segs, [(*to_xy(lon, lat), w) for lat, lon, w, _ in pois],
                                   [(*to_xy(c["lon"], c["lat"]), c["count"]) for c in counts])
        walk = walker_sites(segs, att)
        hot = hotspots(mdir, net, log)
        walk["hot"] = hot_weights(walk["xy"], hot)
        log(f"people: {len(walk['xy'])} kerb samples on {len(segs)} streets, {len(pois)} places, "
            f"{len(counts)} count sites, {len(hot)} doors, crosswalks and stops")
    except Exception as err:  # noqa: BLE001 - no kerbs: no walkers
        log(f"people: no kerbs ({type(err).__name__}: {err}); no walkers")
    try:
        bnet, off = net, (0.0, 0.0)
        if (mdir / "map.net.xml").exists():     # the net SUMO's bikes ride, cycle tracks included (cycletracks.py)
            import sumolib
            bnet = sumolib.net.readNet(str(mdir / "map.net.xml"), withInternal=False,
                                       withPedestrianConnections=False)
            mo, go = bnet.getLocationOffset(), net.getLocationOffset()
            off = (mo[0] - go[0], mo[1] - go[1])
        bikes = bike_sites(bnet, offset=off)
        log(f"people: {len(bikes['xy'])} bike lane samples ({int(bikes['only'].sum())} on lanes for bikes only)")
    except Exception as err:  # noqa: BLE001
        log(f"people: no bike lanes ({type(err).__name__}: {err}); no cyclists")
    return walk, bikes


# --- the CARLA side -------------------------------------------------------------------------------------------------

def bike_blueprints(lib, tc):
    """[(blueprint, weight)] of the experiment's traffic.bike_types the server has, else its two-wheeled bicycles."""
    from . import liveries
    out = []
    for bid, w in liveries.spread((tc.get("traffic") or {}).get("bike_types")).items():
        try:
            got = list(lib.filter(bid))
        except RuntimeError:
            got = []
        if got:
            out.append((got[0], float(w)))
    if out:
        return out
    for bp in lib.filter("vehicle.*"):
        try:
            two = bp.has_attribute("number_of_wheels") and bp.get_attribute("number_of_wheels").as_int() == 2
            kind = bp.get_attribute("base_type").as_str().lower() if bp.has_attribute("base_type") else ""
        except (RuntimeError, ValueError):
            continue
        if two and (kind == "bicycle" or any(k in bp.id for k in ("bike", "bh.", "gazelle", "diamondback"))):
            out.append((bp, 1.0))
    return out


class StillPeople:
    """Spawns a view's walkers and cyclists (plan_view) and removes them before the next view. loaded: actor ids
    (realism_check's clean-up destroys them on the way out)."""

    def __init__(self, client, world, tc, mdir, net, bbox, seed=1, scale=1.0, log=print, sites=None, rates=None,
                 bike_scale=1.0, calibration="auto", sight="auto", clustered=True):
        import carla
        self.client, self.world, self.carla, self.log = client, world, carla, log
        self.tc, self.seed, self.scale = dict(tc, map=dict(tc.get("map") or {}, bbox=bbox)), seed, float(scale)
        self.bike_scale = float(bike_scale)
        self.cmap = world.get_map()
        self.lib = world.get_blueprint_library()
        self.walk, self.bikes = sites if sites is not None else sites_for_map(self.tc, mdir, net, log)
        self.rates = rates if rates is not None else Rates(self.tc, mdir, bbox, log)
        from . import peoplecal
        # calibration: "auto" data/people_calibration.json, a path, or None / "off" (the model's rates as they are)
        self.cal = (peoplecal.load() if calibration == "auto" else None if calibration in (None, "off", False)
                    else peoplecal.load(calibration))
        self.sight = sight_for_map(mdir, log) if sight == "auto" else sight
        self.clustered = bool(clustered)
        from . import bikeriders, liveries, walkerlooks
        self.looks = walkerlooks
        liveries.see(self.lib)
        try:
            walkerlooks.setup(self.tc, mdir, log)
            bikeriders.setup(self.tc)
            bikeriders.count(self.tc, walkerlooks.country(), log)
        except Exception as err:  # noqa: BLE001 - every walker equally likely
            log(f"people: no walker looks ({type(err).__name__}: {err})")
        self.walker_bps = walkerlooks.allowed(sorted(self.lib.filter("walker.pedestrian.*"), key=lambda b: b.id))
        self.bike_bps = bike_blueprints(self.lib, self.tc)
        self.loaded = {"walkers": [], "bikes": []}
        self.last = {}
        fit = (self.cal or {}).get("fitted") or {}
        log(f"people: {len(self.walker_bps)} walker and {len(self.bike_bps)} bike blueprints, scale {self.scale}"
            + (f", cyclists x{self.bike_scale}" if self.bike_scale != 1.0 else "")
            + (f"; calibrated on {fit.get('views')} views of {', '.join(fit.get('rounds') or [])}" if self.cal else
               "; not calibrated")
            + (f"; {len(self.sight['e'])} building walls block the view" if self.sight else "; no building walls"))

    def _ground(self, x, y):
        from .geo import level_ground
        try:
            return level_ground(self.world, self.cmap, x, y)[0]
        except Exception:  # noqa: BLE001 - no ground there: nobody
            return None

    def place(self, vid, cam, yaw, hfov, local_time="", lat=None, lon=None, motors=0):
        """The people of one view (cam: the camera's carla.Location; yaw: CARLA yaw). Returns (walkers, bikes)
        spawned; (0, 0) when anything fails."""
        self.clear()
        try:
            p = plan_view(self.walk, self.bikes, self.rates, vid, (cam.x, cam.y), yaw, hfov, local_time, lat, lon,
                          motors, self.seed, self.scale, self.bike_scale, self.sight, self.cal, self.clustered)
            p["bike_bps"] = self._pick_bikes(len(p["bikes"]), random.Random(f"{self.seed}:{vid}:bikes"))
        except Exception as err:  # noqa: BLE001 - the view without people
            self.log(f"{vid}: no people ({type(err).__name__}: {err})")
            return 0, 0
        self.last = p
        try:
            self._spawn_walkers(vid, p["walkers"], p["bike_bps"], local_time, lat)
        except Exception as err:  # noqa: BLE001
            self.log(f"{vid}: walkers left out ({type(err).__name__}: {err})")
        try:
            self._spawn_bikes(vid, p["bikes"], p["bike_bps"])
        except Exception as err:  # noqa: BLE001
            self.log(f"{vid}: cyclists left out ({type(err).__name__}: {err})")
        return len(self.loaded["walkers"]), len(self.loaded["bikes"])

    def _pick_bikes(self, n, rng):
        """n bike blueprint ids for a view: with bikeriders' riders on the server the kinds by their weights and a
        rider of the place on each, none twice; else pick_bikes."""
        from . import bikeriders
        if not bikeriders.active() or not self.bike_bps:
            return pick_bikes(n, [b.id for b, _ in self.bike_bps], rng)
        out = []
        for _ in range(int(n)):
            kind = rng.choices([b.id for b, _ in self.bike_bps], [w for _, w in self.bike_bps])[0]
            out.append(bikeriders.draw(kind, self.lib, rng, avoid=tuple(out)))
        return out

    def _blueprints(self, vid, plan, bike_ids, local_time="", lat=None):
        """A walker blueprint per walker of the plan: the trial's looks dressed for the view (dress), else the
        allowed walkers, none twice while one is left."""
        rng = random.Random(f"{self.seed}:{vid}:walker-looks")
        lk = self.looks.for_library(self.lib)
        if lk is not None:
            ids, view = dress(plan, bike_ids, lk, rng, local_time, lat)
            self.last["outfit_repeats"] = view.repeats()
            out = []
            for bid in ids:
                try:
                    out.append(self.lib.find(bid) if bid else None)
                except (RuntimeError, IndexError):
                    out.append(None)
            return [b if b is not None else self.looks.choose_blueprint(self.lib, rng, self.walker_bps) for b in out]
        out, pool = [], []
        for _ in plan:
            if not pool:
                pool = list(self.walker_bps)
            out.append(pool.pop(rng.randrange(len(pool))))
        self.last["outfit_repeats"] = max(0, len(plan) - len(self.walker_bps))
        return out

    def _spawn_walkers(self, vid, plan, bike_ids=(), local_time="", lat=None):
        carla = self.carla
        if not plan or not self.walker_bps:
            return
        bps = self._blueprints(vid, plan, bike_ids, local_time, lat)
        cmds, moves = [], []
        zs = {}
        for w, bp in zip(plan, bps):
            key = w["unit"]
            if key not in zs:          # one ground height per group (they stand within 2 m)
                zs[key] = self._ground(w["x"], w["y"])
            z = zs[key]
            if z is None:
                continue
            if bp.has_attribute("role_name"):
                bp.set_attribute("role_name", "still")
            tf = carla.Transform(carla.Location(x=w["x"], y=w["y"], z=z + 1.0), carla.Rotation(yaw=w["yaw"]))
            cmds.append(carla.command.SpawnActor(bp, tf))
            moves.append(w)
        if not cmds:
            return
        res = self.client.apply_batch_sync(cmds, False)
        ctl = []
        for r, w in zip(res, moves):
            if r.error:
                continue
            self.loaded["walkers"].append(r.actor_id)
            if w["speed"] > 0:     # mid-stride along the kerb during the settle ticks
                a = math.radians(w["yaw"])
                ctl.append(carla.command.ApplyWalkerControl(r.actor_id, carla.WalkerControl(
                    carla.Vector3D(math.cos(a), math.sin(a), 0.0), w["speed"])))
        if ctl:
            self.client.apply_batch_sync(ctl, False)

    def _spawn_bikes(self, vid, plan, bike_ids=None):
        from . import bikeriders
        carla = self.carla
        if not plan or not self.bike_bps:
            return
        rng = random.Random(f"{self.seed}:{vid}:bike-colours")
        by_id = {b.id: b for b, _ in self.bike_bps}
        ids = list(bike_ids) if bike_ids else pick_bikes(len(plan), list(by_id), rng)
        cmds = []
        for b, bid in zip(plan, ids):
            z = self._ground(b["x"], b["y"])
            if z is None:
                continue
            bp = by_id.get(bid) or (self.lib.find(bid) if bid in bikeriders.types() else self.bike_bps[0][0])
            if bp.has_attribute("color"):
                vals = bp.get_attribute("color").recommended_values
                if vals:
                    bp.set_attribute("color", rng.choice(vals))
            if bp.has_attribute("role_name"):
                bp.set_attribute("role_name", "still")
            tf = carla.Transform(carla.Location(x=b["x"], y=b["y"], z=z + 0.05), carla.Rotation(yaw=b["yaw"]))
            cmds.append(carla.command.SpawnActor(bp, tf).then(carla.command.SetSimulatePhysics(
                carla.command.FutureActor, False)))
        if cmds:
            res = self.client.apply_batch_sync(cmds, False)
            self.loaded["bikes"] = [r.actor_id for r in res if not r.error]

    def clear(self):
        ids = self.loaded["walkers"] + self.loaded["bikes"]
        self.loaded = {"walkers": [], "bikes": []}
        if ids:
            try:
                self.client.apply_batch_sync([self.carla.command.DestroyActor(i) for i in ids], False)
            except Exception as err:  # noqa: BLE001 - a server that stopped answering: the clean-up tries again
                self.log(f"people: not removed ({type(err).__name__}: {err})")
                self.loaded["walkers"] = ids
