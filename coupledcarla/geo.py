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
