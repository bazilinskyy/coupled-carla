"""WGS84 <-> CARLA coordinates for a built map.

geo.net.xml (the pruned OSM net) was written to OpenDRIVE without moving anything, so OpenDRIVE (x, y) equals
its net (x, y), and CARLA, being left-handed, flips y: CARLA (x, y) = (net x, -net y).
"""
import math


class Geo:
    def __init__(self, geo_net_path):
        import sumolib      # here, not at the top: the lane and ground helpers below need no SUMO
        self.net = sumolib.net.readNet(str(geo_net_path), withInternal=False, withPedestrianConnections=False)

    def to_carla(self, lat, lon):
        x, y = self.net.convertLonLat2XY(lon, lat)
        return x, -y

    def to_latlon(self, x, y):
        lon, lat = self.net.convertXY2LonLat(x, -y)
        return lat, lon


def nearest_waypoint(cmap, x, y, lane_type=None, z=None, carla=None):
    """The waypoint of the lane nearest (x, y), looked up at the road's own height: CARLA measures the distance in 3D,
    so asking at z = 0 on a map hundreds of metres above sea level (Zurich, about 400 m) can pick a lane on another
    road or the wrong side. Without z the first answer's height is used for a second lookup. carla: the module to
    use (callers that hold one of their own, e.g. a stand-in in tests)."""
    if carla is None:
        import carla
    lane_type = carla.LaneType.Driving if lane_type is None else lane_type
    wp = cmap.get_waypoint(carla.Location(x=x, y=y, z=z or 0.0), project_to_road=True, lane_type=lane_type)
    for _ in range(2 if z is None else 0):
        if wp is None:
            break
        z0 = wp.transform.location.z
        again = cmap.get_waypoint(carla.Location(x=x, y=y, z=z0), project_to_road=True, lane_type=lane_type)
        if again is None:
            break
        wp = again
        if abs(again.transform.location.z - z0) < 0.5:
            break
    return wp


def ground(cmap, x, y):
    """carla.Location at (x, y) on the nearest lane's surface (roads have real heights with map.elevation)."""
    import carla
    wp = nearest_waypoint(cmap, x, y, carla.LaneType.Any)
    return carla.Location(x=x, y=y, z=wp.transform.location.z if wp is not None else 0.0)


# CityObjectLabel names (lower case) of the surfaces one stands on: a baked level's roads, pavements and terrain
GROUND_LABELS = frozenset({"roads", "sidewalks", "ground", "terrain", "roadlines"})
LAYER_GAP = 2.0         # m: ground hits further apart than this on one vertical are separate surfaces (a bridge)
GROUND_REACH = 60.0     # m above and below the lane height that level_ground searches


def hit_label(hit):
    """A cast_ray hit's CityObjectLabel as a lower-case name ("CityObjectLabel.Roads" -> "roads")."""
    return str(hit.label).split(".")[-1].lower()


def pick_ground(hits, z_ref, gap=LAYER_GAP):
    """The height of the ground surface under a point from the hits of a vertical ray, [(z, label), ...]: the ground
    hits grouped into surfaces (a gap of more than `gap` m starts a new one), each at its top (a kerb stands on the
    road); with one surface that one, however far from z_ref; with several (a bridge, a deck, a tunnel roof) the one
    nearest z_ref (the lane height there). None when no hit is ground."""
    zs = sorted(z for z, label in hits if label in GROUND_LABELS)
    if not zs:
        return None
    tops = [a for a, b in zip(zs, zs[1:]) if b - a > gap] + [zs[-1]]
    return min(tops, key=lambda t: abs(t - z_ref))


def level_ground(world, cmap, x, y, reach=GROUND_REACH):
    """(z, source, lane z) of the ground at (x, y) on the loaded map: the level's own surfaces under the point (a
    vertical World.cast_ray, pick_ground near the nearest lane's height; source "ray"), else what ground_projection
    finds just under the lane height ("projection"), else that lane height ("lane"). A baked level's pavements,
    squares and sloping old towns lie off its OpenDRIVE lanes: on SalamancaPlaza (about 790 m up, hilly) the realism
    pilot's street cameras stood 2-9 m under the level's ground at 21 of 39 photo points (round 41b), placed on the
    lane that a lookup at z = 0 returned, up to 150 m away on a lower street."""
    import carla
    wp = nearest_waypoint(cmap, x, y, carla.LaneType.Any)
    z0 = wp.transform.location.z if wp is not None else 0.0
    try:
        hits = world.cast_ray(carla.Location(x=x, y=y, z=z0 + reach), carla.Location(x=x, y=y, z=z0 - reach))
    except (AttributeError, RuntimeError):      # an older server without cast_ray
        hits = None
    if hits:
        z = pick_ground([(h.location.z, hit_label(h)) for h in hits], z0)
        if z is not None:
            return z, "ray", z0
    try:
        gp = world.ground_projection(carla.Location(x=x, y=y, z=z0 + 1.5), 6.0)
        if gp is not None:
            return gp.location.z, "projection", z0
    except (AttributeError, RuntimeError):
        pass
    return z0, "lane", z0


# CityObjectLabel names a fixture check (prop_near) passes: the ground and what moves on it (road users, people)
PROP_PASS = GROUND_LABELS | frozenset({"pedestrians", "rider", "car", "truck", "bus", "train", "motorcycle", "bicycle",
                                       "vehicles", "sky", "water", "none", "any"})
PROP_HEIGHTS = (0.4, 1.0)   # m over the ground: a bollard's or bench's height and a walker's chest
PROP_DIRS = 8               # rays across the disc (22.5 degrees apart: a 0.1 m pole 0.4 m out is crossed by one)


def prop_near(world, x, y, z, r, heights=PROP_HEIGHTS, dirs=PROP_DIRS):
    """Whether a fixture (a pole, sign, bollard, bench, wall: any cast_ray hit that is neither ground nor a road user,
    PROP_PASS) stands within r of (x, y) at a walker's height over the ground at z: rays across the disc through its
    centre in `dirs` directions, alternately from either side (a ray that starts inside a mesh misses it), at each
    of `heights` over z. False without cast_ray. A Shibuya waiting spot lay 0.24 m from a traffic light's pole: the
    walker queued there was pressed against it and stood through the whole walk, slid back and wedged again
    (twin_shibuya 2026-12-17, three runs)."""
    import carla
    for h in heights:
        for k in range(dirs):
            a = math.pi * k / dirs
            ux, uy = math.cos(a) * r, math.sin(a) * r
            if k % 2:
                ux, uy = -ux, -uy
            try:
                hits = world.cast_ray(carla.Location(x=x - ux, y=y - uy, z=z + h),
                                      carla.Location(x=x + ux, y=y + uy, z=z + h))
            except (AttributeError, RuntimeError):      # an older server without cast_ray
                return False
            if any(hit_label(q) not in PROP_PASS for q in hits or ()):
                return True
    return False


WALLED_H_M = 1.0            # walled(): m over the ground
WALLED_SIDE_M = 0.35       # ... and this far to either side: a pole on the way is walked round, a wall is not


def walled(world, a, b, za, zb, h=WALLED_H_M, side=WALLED_SIDE_M):
    """Whether something a walker cannot pass or step round (a facade, a fence, a wall: not ground, road users or a
    pole) stands between a and b (x, y) at h over the ground at za and zb: the straight line and one to either side of
    it are all blocked, seen from a or from b (a ray that starts inside a mesh misses it). False without cast_ray."""
    import carla
    L = math.hypot(b[0] - a[0], b[1] - a[1])
    if L < 1e-3:
        return False
    nx, ny = -(b[1] - a[1]) / L, (b[0] - a[0]) / L
    for o in (0.0, side, -side):
        p = carla.Location(x=a[0] + nx * o, y=a[1] + ny * o, z=za + h)
        q = carla.Location(x=b[0] + nx * o, y=b[1] + ny * o, z=zb + h)
        try:
            if not any(hit_label(k) not in PROP_PASS for u, v in ((p, q), (q, p)) for k in world.cast_ray(u, v) or ()):
                return False
        except (AttributeError, RuntimeError):      # an older server without cast_ray
            return False
    return True


LIP_M = (0.03, 0.06, 0.1)   # m over the higher ground: where a lip is looked for ...
LIP_OVER_M = (0.3, 0.6, 1.0)   # ... and what must be free over it


def lip_between(world, a, b, za, zb):
    """Whether only a low lip keeps a walker's feet from getting from a to b (x, y), the ground at za and zb: a face
    that ends LIP_M over the higher ground, nothing above it. A twin's kerb faces can stand a few centimetres past the
    pavement they belong to (Shibuya's north-west corner: 2-8 cm): a vertical ray sees none of it, and a walker's
    capsule stays on its edge. Walkers and vehicles do not count. False without cast_ray."""
    import carla
    z = max(za, zb)

    def met(h):
        p, q = carla.Location(x=a[0], y=a[1], z=z + h), carla.Location(x=b[0], y=b[1], z=z + h)
        return {hit_label(k) for u, v in ((p, q), (q, p)) for k in world.cast_ray(u, v) or ()}
    try:
        return any(met(h) & GROUND_LABELS for h in LIP_M) and \
            not any(met(h) - (PROP_PASS - GROUND_LABELS) for h in LIP_OVER_M)
    except (AttributeError, RuntimeError):      # an older server without cast_ray
        return False


def floor_under(world, x, y, z, up=1.5, down=2.0):
    """The height of the ground at (x, y) nearest a walker's feet at z (a vertical ray, pick_ground), or None."""
    import carla
    try:
        hits = world.cast_ray(carla.Location(x=x, y=y, z=z + up), carla.Location(x=x, y=y, z=z - down))
    except (AttributeError, RuntimeError):
        return None
    return pick_ground([(h.location.z, hit_label(h)) for h in hits or ()], z)


UNSEEN_M = (0.1, 0.3, 0.6, 1.0, 1.4)   # m over the higher ground, UNSEEN_SIDE_M to either side too: all free
UNSEEN_SIDE_M = 0.25


PEOPLE_LABELS = PROP_PASS - GROUND_LABELS      # walkers, vehicles, sky, water; "none": shapes round the walkers themselves


def seen(world, p, q):
    """Whether something stands on the ray p-q that is no walker or vehicle; one that p lies in does not count. A shape
    without a label is a walker's own (it ends 1.9 m over the ground wherever walkers are): taken for a thing, every
    walker stood in its own way (Town10, 2026-12-25)."""
    return any(hit_label(k) not in PEOPLE_LABELS and
               math.hypot(k.location.x - p.x, k.location.y - p.y) > 0.02 for k in world.cast_ray(p, q) or ())


STEP_FAR_M = (0.0, 0.3, 0.6, 0.9)
STEP_UP_M = 0.04             # another height: a kerb, not the road's fall


def step_to(world, x, y, ex, ey, z, step):
    """((x, y), ground there) of the step (ex, ey), at least `step` m long, off the ground z at (x, y): as far as the
    ground is another height (up a kerb, down it), up to STEP_FAR_M more: a collision without a picture can reach
    0.9 m out from its kerb, and a walker put down in it is pushed back out (Town10 at (-28.5, 144.3), 2026-12-25).
    None there: `step` m."""
    first = None
    for more in STEP_FAR_M:
        to = (x + ex * (step + more), y + ey * (step + more))
        g = floor_under(world, *to, z)
        if first is None:
            first = (to, g)
        if g is not None and STEP_UP_M < abs(g - z) <= 0.3:
            return to, g
    return first


def nothing_between(world, a, b, za, zb):
    """Whether nothing a camera would show stands between a and b (x, y) over a walker's width and height, the ground at
    za and zb (walkers and vehicles do not count): what holds a walker there is a collision without a picture (both
    kerbs of a Town10 crossing at (-28, 126) and (-28, 144.6): no walker ever got up them, 2026-12-24). False without
    cast_ray."""
    import carla
    L = math.hypot(b[0] - a[0], b[1] - a[1])
    if L < 1e-3:
        return False
    nx, ny, z = -(b[1] - a[1]) / L, (b[0] - a[0]) / L, max(za, zb)
    try:
        for o in (0.0, UNSEEN_SIDE_M, -UNSEEN_SIDE_M):
            for h in UNSEEN_M:
                p = carla.Location(x=a[0] + nx * o, y=a[1] + ny * o, z=z + h)
                q = carla.Location(x=b[0] + nx * o, y=b[1] + ny * o, z=z + h)
                if seen(world, p, q) or seen(world, q, p):
                    return False
    except (AttributeError, RuntimeError):      # an older server without cast_ray
        return False
    return True


TURNS_DEG = (30.0, 50.0, 70.0, 90.0, 110.0)     # free_turn: the turns off its way a held walker looks at, each side
TURN_REACH_M, TURN_SIDE_M, TURN_HEIGHTS = 1.2, 0.3, (0.3, 1.0)      # ... this far, over a walker's width, at these m


def way_free(world, x, y, ex, ey, z, reach=TURN_REACH_M):
    """Whether nothing a camera would show (walkers and vehicles do not count) stands within reach m of (x, y) along
    (ex, ey), over a walker's width, at TURN_HEIGHTS over ground z."""
    import carla
    for o in (0.0, TURN_SIDE_M, -TURN_SIDE_M):
        for h in TURN_HEIGHTS:
            p = carla.Location(x=x - ey * o, y=y + ex * o, z=z + h)
            q = carla.Location(x=p.x + ex * reach, y=p.y + ey * reach, z=z + h)
            if seen(world, p, q):
                return False
    return True


AHEAD_M = 6.0


def bends_right(xy, ex, ey, points):
    """Whether the way through points, from xy, goes on to the right (True) or left (False) of (ex, ey), by its point
    AHEAD_M on; None when straight on or unknown: the side to go round something on. At a house corner standing out over
    its pavement a walker went round it backwards, twice (Lyon, 2026-12-25)."""
    for k, p in enumerate(points):
        fx, fy = p[0] - xy[0], p[1] - xy[1]
        n = math.hypot(fx, fy)
        if n >= AHEAD_M or k == len(points) - 1:
            c = (ex * fy - ey * fx) / max(1e-6, n * math.hypot(ex, ey))
            return None if abs(c) < 0.17 else bool(c > 0.0)
    return None


def free_turn(world, x, y, ex, ey, z, right_first=True, side=0.0):
    """The smallest turn (deg, 0.0: straight on) off (ex, ey) by which a walker held at (x, y) on ground z gets past
    what stands there: the way free (way_free), on ground no more than a kerb higher or lower, and not from a pavement
    onto the road; side (> 0 right, < 0 left): already going round it that way, so every turn there first. None: no
    such way, or no cast_ray. The crowds tried fixed angles blindly, each for a second or
    more, and pushed into the wall again after each (Lyon and Town10, 2026-12-25)."""
    import carla
    n = math.hypot(ex, ey)
    if n < 1e-6 or not hasattr(world, "cast_ray"):
        return None
    ex, ey = ex / n, ey / n

    def ground(px, py):
        hits = world.cast_ray(carla.Location(x=px, y=py, z=z + 1.5), carla.Location(x=px, y=py, z=z - 2.0)) or ()
        g = [(abs(h.location.z - z), hit_label(h)) for h in hits if hit_label(h) in GROUND_LABELS]
        return min(g) if g else (None, None)
    try:
        road = ground(x, y)[1] in ("roads", "roadlines")
        turns = [s * d for d in TURNS_DEG for s in ((1.0, -1.0) if right_first else (-1.0, 1.0))]
        if side:
            turns.sort(key=lambda d: d * side < 0)
        for deg in [0.0] + turns:
            a = math.radians(deg)
            ux, uy = ex * math.cos(a) - ey * math.sin(a), ex * math.sin(a) + ey * math.cos(a)
            dz, label = ground(x + ux * TURN_REACH_M, y + uy * TURN_REACH_M)
            if dz is None or dz > 0.3 or (label in ("roads", "roadlines") and not road):
                continue
            if way_free(world, x, y, ux, uy, z):
                return deg
    except (AttributeError, RuntimeError):
        return None
    return None


FIXTURE_STEP_M = 0.1       # scan lines this far apart (fixtures()): Shibuya's NE traffic light pole is 0.14 by 0.1 m,
                           # and lines 0.25 m apart went past it
FIXTURE_HEIGHTS = (0.6,)   # m over the ground: a bollard's height; poles, signs and trunks reach it too
FIXTURE_MAX_M = 1.2        # a cluster of hits wider than this is a facade, fence or hedge, not something to walk round


def fixtures(world, x0, y0, x1, y1, z, step=FIXTURE_STEP_M, heights=FIXTURE_HEIGHTS, max_m=FIXTURE_MAX_M):
    """[(x, y, radius)]: the poles, signs, bollards, trunks and other small fixtures in the box (x0, y0)-(x1, y1) at a
    walker's height over ground z, from horizontal cast_ray lines across the box every `step` m in all four
    directions (a ray hits a mesh only where it enters it, so the four sides of a pole are found; it stops at its
    first blocking hit: trace() goes on past each); hits that are
    not ground nor a road user (PROP_PASS), clustered (cells 1.2 step wide), each cluster no wider than max_m. [] without
    cast_ray. Walkers steered round vehicles and each other only walked into Shibuya's traffic light poles at the
    corners and stood against them (twin_shibuya 2026-12-17, the SE and NE corners, every run)."""
    import carla
    pts = []
    nx, ny = int((x1 - x0) / step) + 1, int((y1 - y0) / step) + 1

    def trace(ax, ay, bx, by, zz):
        """All hits from (ax, ay) to (bx, by): a ray ends at its first blocking hit (a facade, a pole), so the next
        one starts just past it (from inside a mesh a ray does not hit it)."""
        L = math.hypot(bx - ax, by - ay)
        ux, uy = (bx - ax) / L, (by - ay) / L
        s0 = 0.0
        for _ in range(200):
            hits = world.cast_ray(carla.Location(x=ax + ux * s0, y=ay + uy * s0, z=zz),
                                  carla.Location(x=bx, y=by, z=zz)) or ()
            far = s0
            for q in hits:
                far = max(far, (q.location.x - ax) * ux + (q.location.y - ay) * uy)
                if hit_label(q) not in PROP_PASS:
                    pts.append((q.location.x, q.location.y))
            if not hits or far + 0.02 >= L:
                return
            s0 = far + 0.02
    try:
        for h in heights:
            zz = z + h
            for k in range(ny):
                y = y0 + k * step
                trace(x0, y, x1, y, zz)
                trace(x1, y, x0, y, zz)
            for k in range(nx):
                x = x0 + k * step
                trace(x, y0, x, y1, zz)
                trace(x, y1, x, y0, zz)
    except (AttributeError, RuntimeError):      # an older server without cast_ray
        return []
    cell = step * 1.2           # wider than the scan step: a facade's hits line up in touching cells
    cells = {}
    for p in pts:
        cells.setdefault((int(math.floor(p[0] / cell)), int(math.floor(p[1] / cell))), []).append(p)
    seen, out = set(), []
    for c0 in cells:
        if c0 in seen:
            continue
        group, todo = [], [c0]
        seen.add(c0)
        while todo:
            c = todo.pop()
            group += cells[c]
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    n = (c[0] + dx, c[1] + dy)
                    if n in cells and n not in seen:
                        seen.add(n)
                        todo.append(n)
        xs, ys = [p[0] for p in group], [p[1] for p in group]
        if max(xs) - min(xs) > max_m or max(ys) - min(ys) > max_m:
            continue
        cx, cy = (max(xs) + min(xs)) / 2.0, (max(ys) + min(ys)) / 2.0
        r = max(math.hypot(p[0] - cx, p[1] - cy) for p in group)
        out.append((cx, cy, max(r, 0.05) + 0.06))      # the hits lie short of the widest point between scan lines
    return out


DROP_M = 0.35              # a fall in the ground this deep or deeper is one a CARLA walker does not climb back out of
                           # (twin_shibuya 2026-12-17: one stepped 0.48 m down off the S corner's pavement into a
                           # sunken patch of bare terrain and pushed against its side for 7 s)
DROP_STEP_M = 0.25         # drops() samples the ground this far apart
DROP_REACH_M = 3.0         # ... and looks for it this far above and below the site's height (none: a hole)


def ground_tops(world, cells, x0, y0, step, z, reach=DROP_REACH_M):
    """{(i, j): z of the ground surface at (x0 + i step, y0 + j step) nearest z (pick_ground), or None (no ground
    within reach: a hole)} for the grid cells given, from vertical cast_rays."""
    import carla
    out = {}
    for i, j in cells:
        x, y = x0 + i * step, y0 + j * step
        hits = world.cast_ray(carla.Location(x=x, y=y, z=z + reach), carla.Location(x=x, y=y, z=z - reach)) or ()
        out[(i, j)] = pick_ground([(h.location.z, hit_label(h)) for h in hits], z)
    return out


def drops(world, pts, z, around=3.0, step=DROP_STEP_M, drop=DROP_M, reach=DROP_REACH_M):
    """[(x, y)]: ground points within `around` m of pts [(x, y)] that lie `drop` m or more below a neighbouring
    point (4 ways, `step` apart) and as far below the walking level (the median ground under pts): the low side of a
    fall a walker steps down and cannot climb back up (a sunken patch, a stairwell, a hole in a baked pavement; no
    ground within reach counts as a hole). The pavement at the foot of a raised planter, step or wall is no fall
    (twin_shibuya 2026-12-18: the W corner's pavement round a raised planter was fenced off as one, and four walkers
    stood stuck there). [] without cast_ray."""
    if not pts:
        return []
    x0 = min(p[0] for p in pts) - around - step
    y0 = min(p[1] for p in pts) - around - step
    n = int(math.ceil(around / step))
    near = set()
    for px, py in pts:
        ci, cj = int(round((px - x0) / step)), int(round((py - y0) / step))
        for di in range(-n, n + 1):
            for dj in range(-n, n + 1):
                if (di * di + dj * dj) * step * step <= around * around:
                    near.add((ci + di, cj + dj))
    want = set(near)
    for i, j in near:
        want.update(((i + 1, j), (i - 1, j), (i, j + 1), (i, j - 1)))
    try:
        top = ground_tops(world, sorted(want), x0, y0, step, z, reach)
    except (AttributeError, RuntimeError):      # an older server without cast_ray
        return []
    under = sorted(t for t in (top.get((int(round((px - x0) / step)), int(round((py - y0) / step))))
                               for px, py in pts) if t is not None)
    level = under[len(under) // 2] if under else z
    out = []
    for i, j in sorted(near):
        lo = top.get((i, j))
        lo = z - reach if lo is None else lo
        if level - lo >= drop and any(top.get(c) is not None and top[c] - lo >= drop
               for c in ((i + 1, j), (i - 1, j), (i, j + 1), (i, j - 1))):
            out.append((x0 + i * step, y0 + j * step))
    return out


def drop_near(world, x, y, z, r, drop=DROP_M, dirs=8, reach=DROP_REACH_M):
    """Whether the ground within r of (x, y) (its centre and `dirs` points on the circle) lies `drop` m or more below
    z, or is missing: a waiting spot at the edge of a fall. False without cast_ray."""
    import carla
    for k in range(dirs + 1):
        a = 2.0 * math.pi * k / dirs
        px, py = (x, y) if k == dirs else (x + r * math.cos(a), y + r * math.sin(a))
        try:
            hits = world.cast_ray(carla.Location(x=px, y=py, z=z + reach), carla.Location(x=px, y=py, z=z - reach))
        except (AttributeError, RuntimeError):
            return False
        g = pick_ground([(h.location.z, hit_label(h)) for h in hits or ()], z)
        if g is None or z - g >= drop:
            return True
    return False


OVERHEAD_REACH = 30.0     # m above the ground that overhead() looks for a surface over the camera
# labels of the things that may hang over a street camera without hiding it (crowns, lamp arms, signs, wires)
OVERHEAD_IGNORE = frozenset({"vegetation", "poles", "pole", "trafficsigns", "trafficsign", "trafficlight",
                             "trafficlights", "sky"})


def overhead_from(zs, cam_z, ground_z, clear=0.3):
    """Height (m) of the lowest surface over the ground under a camera, relative to the camera (negative: the
    surface lies between the ground and the camera, which then looks out from under it), from the hit heights of a
    vertical ray; None when nothing is there. Hits within `clear` of the ground are the ground itself (a kerb, a
    marking)."""
    above = [z for z in zs if z > ground_z + clear]
    return round(min(above) - cam_z, 2) if above else None


def overhead(world, x, y, ground_z, cam_z, reach=OVERHEAD_REACH):
    """overhead_from() on the loaded level: a vertical World.cast_ray from `reach` m over the ground down to it. A
    camera with a surface less than a few metres over it stands inside a mesh or under a slab that hides sun and sky
    (Shibuya round 73: the twin's ground slab pulled up to an expressway deck, the renders' lower half black).
    None when the server cannot cast rays or nothing is over the ground."""
    import carla
    try:
        hits = world.cast_ray(carla.Location(x=x, y=y, z=ground_z + reach), carla.Location(x=x, y=y, z=ground_z))
    except (AttributeError, RuntimeError):
        return None
    return overhead_from([h.location.z for h in hits or [] if hit_label(h) not in OVERHEAD_IGNORE], cam_z, ground_z)


def heading_to_yaw(heading_deg):
    """Compass heading (0 = north, 90 = east) -> CARLA yaw (0 = +x = east, 90 = +y = south)."""
    return (heading_deg - 90.0) % 360.0


def distance(a, b):
    return math.hypot(a.x - b.x, a.y - b.y)
