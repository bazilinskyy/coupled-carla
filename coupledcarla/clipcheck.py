"""Clip QA: does a demo clip's trial show anything that looks wrong on screen? (tools/clip_check.py, make_videos.py)

Everything comes from the trial's logs, so it runs without CARLA or SUMO, and the measures are unit-tested:
frames.csv (every actor near the participants, every tick), the film camera's camera.csv (its pose every tick),
events.csv (spawns with their SUMO ids), sumo/sumo.log (teleports) and sumo/sumo_collisions.xml (SUMO's collisions,
written by trials since this module), and the map's buildings.json.

Checks, each reported with its times (trial time) and whether it falls into the camera window (start_s ..
start_s + duration_s) and into view (the film camera's frustum within VIEW_M, or within VIEW_M of a viewed
participant for station clips):
  overlap     two vehicle bodies overlap (oriented boxes from data/blueprint_sizes_*.json, shrunk by OVERLAP_SHRINK
              for boxes that are larger than the body; a bus's box with mirrors is capped at its body width) or a
              walker stands inside a vehicle
  building    a vehicle inside a building footprint (twin_buildings.json with the twin's passages cut out, else
              buildings.json; inbuildings.footprint_records)
  swerve      a participant's car, or a vehicle in view, with lateral acceleration beyond human driving
              (LAT_ACC m/s^2, from positions over 0.2 s at speed; a vehicle in view blocks from TRAFFIC_LAT_ACC) or a
              heading jump (HEADING_JUMP deg in 0.1 s)
  jump        an actor moving farther in one tick than its speed allows (JUMP_MARGIN m), a vehicle (not a
              participant) rising or sinking more than Z_JUMP_M in one tick beyond a MAX_GRADE slope at its speed (set
              up and dropped onto its wheels when it got physics: it bounces), or appearing / vanishing in view closer
              than POP_M (a SUMO teleport, a level-of-detail spawn in plain sight)
  teleport    SUMO teleported a vehicle ("waited too long", jam, wrong lane), from sumo.log
  sumo_collision  SUMO's own collision output
  jitter      the camera shakes: its pose minus a smooth fit over 7 frames (Savitzky-Golay, order 2) beyond
              JITTER_M in position or JITTER_DEG in yaw or pitch, at the clip's frame times
  conflict    two road users in a real conflict (interactions()): a car, bus or bike passing another road user with
              less body clearance than PASS_GAP for the pair at a relative speed over PASS_REL (a car brushing past a
              cyclist, a bike past a walker), or closing in on it with a time to collision under TTC_MIN at under
              TTC_GAP_M (the bodies moved on at their velocities touch: road users meeting in their own lanes close
              in fast without a collision course; not a walker closing on a vehicle that stands still, whose contact
              is an overlap); queues and slow passing (relative speed under PASS_REL) are normal. 2026-11-29: a SUMO car
              merged past a cyclist at 30 km/h with 0.2 m to spare in the published twin_tue_campus clip
  ego         the filmed participant's car (the camera's target; station clips: the viewers' cars) is underground
              (more than UNDER_M below the vehicles and people around it, drones and birds left out, or below its
              own road height in the trial: the SUMO driver's hidden spawn 30 m down), never moves (under STILL_MIN_M
              in the window), stands still for more than max_still_share of the window (STILL_SPEED from its
              positions: a placed car reports no velocity; standing within TL_STOP_M of a red or amber light it is
              waiting, not stranded), or left its road (the runner's left_road, reset_to_lane, respawn events). 2026-11-29:
              twin_eindhoven passed QA with its car 29 m under the road for the whole clip
  kerb        a moving car's body (the followed car: always) outside the map's driving lanes by more than KERB_M
              for KERB_MIN_S: a corner over the pavement, measured offline against map.xodr with carla.Map
              (lane_probe; not checked without the carla package). The followed car blocks, others in view are
              reported. 2026-12-05: twin_shibuya's taxi cut a sharp left turn 1.2-1.5 m over the corner pavement
              and passed QA
  lens        another road user at the camera: a walker's body (a vertical capsule of WALKER_R around its
              axis, from its feet to above its head) or a vehicle's box within LENS_M of the film camera (or of a
              walking viewer's eyes in a station clip), or in view in front of it closer than FILL_M (its body then
              fills a large part of the frame). Always blocks in the window. The camera's own walker and the car
              it rides in are left out. 2026-12-12: in eindhoven_pedestrian_ehmi a crowd walker walked through the
              participant's eye camera at 4 s and its clothes filled the whole picture
  walker_wall a walker told to walk that keeps pressing into a building or anything else it cannot pass (it faces
              it and gets under walkerspace.PRESS_SHARE of its walk's way for PRESS_S: sliding along a facade, or
              standing at a vending machine), blocking in view from WALL_BLOCK_S (walkerspace.pressing); with
              walker_stuck (told to walk, going nowhere) and walker_overlap (bodies through each other)
  walker_dead a walker that a vehicle killed (the crowd's crowd_dead / crowd_killed and the scramble's crossing_dead /
              crossing_killed events): where and when, by which vehicle and how far that was from the walker. CARLA
              kills without contact (WalkerBase.cpp: anything over 0.5 m/s near its capsule) and the body lies there
              until nobody sees it. Blocks when the body is in the picture in the shown time (from the walker's death
              until its body is removed; what stands in front of it is not known; within VIEW_M of the participant
              when the film camera's log is gone), else a note; the deaths of the
              whole trial are counted in metrics["dead_walkers"]. 2026-12-27: eindhoven_cyclist passed QA with a
              mother and child falling dead 5 m in front of the camera at 17.7 s
Metrics: the participants' max lateral acceleration and yaw rate in the window, the closest road user to the camera
(lens: metres from the lens to the nearest body, when and who), the minimum clearance between a bus
and another vehicle body, the camera jitter (RMS and max residual), counts per check.

What the renderer did between frames (pops, flicker, exposure jumps, frozen frames) is judged from the frames
themselves by clipframes.py (make_videos.py runs both; clip_check.py --frames).

A problem blocks encoding (make_videos.py, unless --force) when it is in the window and, for overlap, building, jump
and teleport, in view; swerves of a participant, the followed car over the kerb and camera jitter always count;
SUMO collisions are reported (their visible part is an overlap).
"""
import bisect
import csv
import json
import math
import re
from pathlib import Path

from . import drivecheck

LAT_ACC = 4.0           # m/s^2: urban drivers stay under ~3-4 (e.g. Xu et al. 2015, comfort in curves): reported
TRAFFIC_LAT_ACC = 6.0   # m/s^2: a vehicle in view (not a participant) blocks a clip from here (a sharp turn shows)
BUILDING_VIEW_M = 50.0  # a vehicle inside a building blocks a clip when in view this close
HEADING_JUMP = 45.0     # deg within 0.1 s
SWERVE_MIN_SPEED = 2.0  # m/s: slower than this, turning on the spot is normal
JUMP_MARGIN = 0.3       # m beyond speed * dt in one tick
Z_JUMP_M = 0.06         # m: a vehicle's height changing more than this in one tick beyond its speed x MAX_GRADE: set
MAX_GRADE = 0.15        # up (or down) and dropped onto its wheels (2026-12-12, eindhoven_rush_hour: buses lifted
#                         0.15 m when they got physics bounced on their suspension in view; 0.15 is a steep ramp)
POP_M = 40.0            # appearing / vanishing closer than this in view (a car's length; longer vehicles from
POP_REF_LEN = 4.5       # proportionally farther, as they look as big there: a minibus spawning 61 m from the camera
#                         in main51's twin_shibuya_scramble was plain on screen and missed; up to VIEW_M)
VIEW_M = 80.0           # what lies farther than this is not counted as seen
OVERLAP_SHRINK = 0.15
BODY_WIDTH = {"vehicle.mitsubishi.fusorosa": 2.55}     # boxes with mirrors -> body width (m); others: drivers.MAX_WIDTH
JITTER_M = 0.02         # camera position residual (m)
JITTER_DEG = 0.15       # camera yaw / pitch residual (deg)
# a drone's own camera (FPV, rigid on the frame) turns with the drone: the onset of a turn is a yaw acceleration of
# ~600 deg/s^2 for 0.1 s in the drone model, 0.19 deg off a 7-frame quadratic (Eindhoven drones clip, 9.6 s); that
# is the drone turning, not shaking, so drone cameras are held to 0.3 deg
JITTER_DEG_DRONE = 0.3
SG7 = (-2.0, 3.0, 6.0, 7.0, 6.0, 3.0, -2.0)            # Savitzky-Golay, 7 points, order 2 (/21)
BLOCKING = ("overlap", "building", "jump", "teleport", "conflict")    # sumo_collision: reported; what of it shows is an overlap
# conflicts between road users (interactions): body clearance below PASS_GAP (m) for the pair of classes while they
# pass at a relative speed over PASS_REL (m/s); or a time to collision under TTC_MIN (s) at a clearance under
# TTC_GAP_M. The Dutch guidance for passing a cyclist at 30 km/h is about 1 m (CROW, Ontwerpwijzer fietsverkeer
# 2016: 0.85-1.0 m at 30 km/h); drivers pass closer, and what looks wrong on screen is a pass of half a metre or less
PASS_GAP = {("bike", "car"): 0.5, ("car", "walker"): 0.4, ("car", "car"): 0.3, ("bike", "walker"): 0.3,
            ("bike", "bike"): 0.2}
# ... past one of them standing (a bike passing a car queued at a light, a car past a walker waiting at the kerb)
PASS_GAP_STANDING = {("bike", "car"): 0.15, ("car", "walker"): 0.25, ("car", "car"): 0.15, ("bike", "walker"): 0.15,
                     ("bike", "bike"): 0.1}
PASS_REL = 2.5
TTC_MIN = 0.7
TTC_GAP_M = 2.0
CONFLICT_SAMPLE_S = 0.04
# velocities from the positions VEL_BASE_S apart: a walker's animation moves its root in steps (a walker shifting its
# feet beside a standing Mini at Shibuya jumped 0.12 m in one 0.02 s tick, "21 km/h", logged speed 2.3 km/h)
VEL_BASE_S = 0.2
LENS_M = 0.5            # another road user's body this close to the camera's lens: it is in the lens
FILL_M = 1.0            # ... or in view in front of it this close: its body fills much of the frame
WALKER_R = 0.3          # a walker's body (clothed, Fruin's ellipse ~0.6 m wide) as a capsule radius
WALKER_FEET_DZ = -1.0   # a CARLA walker's feet and the top of its head relative to its actor origin (m)
WALKER_HEAD_DZ = 0.95
EYE_DZ = 0.72           # a walking viewer's eyes above its actor origin (station clips; film eye cameras log theirs)
LEVEL_DZ_M = 3.0         # road users further apart in height are on different levels
UNDER_M = 5.0           # the ego this far below what is around it is underground
STILL_MIN_M = 5.0       # the ego covering less than this in the window never moves
STILL_SPEED = 0.3       # m/s from positions over 0.5 s: standing still
MAX_STILL_SHARE = 0.5   # standing still longer than this share of the window blocks (a clip of a car waiting at red)
STOP_LIGHT = set("rRyYus")  # the participant's next light (frames' next_tl_state, SUMO's state char) says stop:
TL_STOP_M = 60.0        # standing within this of it is waiting, not stranded (2026-12-13 audit77, town10_four_views:
#                         the driver station waited 15.5 s at its red, light 468 11 m ahead, and read as "stands still")
STILL_AT_LIGHT_SHARE = 0.8  # a car this much of the window at a stop light is waiting there, not "never moving"
GROUND_TYPES = ("vehicle.", "walker.")  # the actors whose height says where the road is: never drones or birds
#                         (2026-12-13 audit77, crossing_four_views: av1 and the pilot's drone 26.6 m up were the only
#                         two within 40 m, the median took the drone and the driver read "22 m underground")
OFF_ROAD_EVENTS = ("left_road", "reset_to_lane", "respawn")
DEAD_EVENTS = {"crowd_dead": "crowd", "crowd_killed": "crowd", "crossing_dead": "crossing", "crossing_killed": "crossing"}
DEAD_BY_S = 3.0         # a dead walker's vehicle: the nearest one moving over DEAD_BY_MPS in this long before its death was
DEAD_BY_MPS = 0.5       # logged (CARLA's WalkerBase.cpp VehicleKillSpeed), when the event does not name it
DEAD_BY_M = 3.0         # ... and passing it this near
DEAD_SEEN_S = 0.1       # a body logged for less than this was taken away as it died, which the crowd does only where no
#                         camera sees it (2026-12-26, the published eindhoven_cyclist: three, all behind the camera)
DEAD_BODY_M = 1.0       # a body reaches this far to the side of its logged place (it fell): in the picture from there
KERB_M = 0.5            # a moving car's body corner this far outside the map's driving lanes is over the kerb
KERB_SHRINK = 0.15      # m off the body box (mirrors, a box larger than the body)
KERB_MIN_S = 0.3        # lasting at least this long
KERB_EVERY_S = 0.1      # sampled this often
KERB_VIEW_M = 40.0      # vehicles in view this close are checked (the followed car always)
KERB_MIN_SPEED = 0.5    # m/s: parked and waiting cars are not checked
KERB_BLOCKS_OTHERS = False  # the followed car over the kerb blocks; other cars are reported. 2026-12-05, 33 trials
# of the CARLA 1.0 clips: the followed car flagged 4 times, each real (Shibuya's taxi over the corner pavement and
# into a passage, the TU/e campus car on a plaza); other cars 7 times, some at junctions whose paving is wider
# than the OpenDRIVE lanes (a Kia leaving a side street on the TU/e campus)


# -- reading ----------------------------------------------------------------------------------------------------------

def read_frames(path, t0, t1, every=1):
    """{trial time: {actor id: row}} for t0 <= t <= t1 (rows: kind, role, type, x, y, z, yaw, pitch, vx, vy, speed),
    every n-th logged frame."""
    out = {}
    with open(path, newline="") as f:
        for r in csv.DictReader(f, delimiter=";"):
            t = float(r["timestamp"])
            if t < t0 or t > t1:
                continue
            if every > 1 and int(r["frame"]) % every:
                continue
            vx, vy = float(r["vel_x"] or 0), float(r["vel_y"] or 0)
            try:
                tl_m = float(r.get("next_tl_dist") or "nan")
            except ValueError:
                tl_m = float("nan")
            out.setdefault(round(t, 3), {})[r["actor_id"]] = {
                "kind": r["kind"], "role": r["role"], "type": r["type_id"], "x": float(r["pos_x"]),
                "y": float(r["pos_y"]), "z": float(r["pos_z"]), "yaw": float(r["rot_yaw"]),
                "speed": math.hypot(vx, vy), "vx": vx, "vy": vy,
                "tl": (r.get("next_tl_state") or "").strip(), "tl_m": tl_m}
    return out


def read_camera(path):
    """[(t, x, y, z, yaw, pitch)] from a film camera.csv."""
    with open(path, newline="") as f:
        return [tuple(float(r[k]) for k in ("t", "x", "y", "z", "yaw", "pitch"))
                for r in csv.DictReader(f, delimiter=";")]


def sumo_ids(events_csv):
    """{SUMO vehicle id: CARLA actor id} from the spawn events."""
    out = {}
    try:
        with open(events_csv, newline="") as f:
            for r in csv.DictReader(f, delimiter=";"):
                if r["event"] == "spawn" and "sumo:" in r["detail"]:
                    out[r["detail"].split("sumo:")[-1].strip()] = r["actor_id"]
    except OSError:
        pass
    return out


TELEPORT = re.compile(r"Teleporting vehicle '([^']+)'; ([^,]+), lane='([^']*)', time=([0-9]+(?:\.[0-9]+)?)")


def sumo_teleports(log_text):
    """[(time, vehicle, reason, lane)] from SUMO's log."""
    return [(float(m.group(4)), m.group(1), m.group(2), m.group(3)) for m in TELEPORT.finditer(log_text)]


def load_buildings(path):
    """[(xmin, ymin, xmax, ymax, polygon)] of buildings.json (CARLA x, y), [] when missing; a twin's footprints
    (twin_buildings.json) with the passages through them cut out (inbuildings.footprint_records)."""
    from . import inbuildings
    raw = inbuildings.footprint_records(path)
    out = []
    for b in raw:
        p = b.get("p") if isinstance(b, dict) else None
        if not p or len(p) < 3:
            continue
        xs, ys = [q[0] for q in p], [q[1] for q in p]
        out.append((min(xs), min(ys), max(xs), max(ys), [(q[0], q[1]) for q in p]))
    return out


def placed_only(blds, scenery_json):
    """The footprints that the scenery shows as a building mesh (an item of kind "building" inside or within 3 m of
    the footprint); a footprint the scenery dropped (over a road or a cycle path: Eindhoven's Fellenoord, a 43 m
    3DBAG building whose outline covers the cycle path) is not there to be driven into. All of them without a
    scenery.json."""
    try:
        items = json.loads(Path(scenery_json).read_text()).get("items") or []
    except (OSError, ValueError, AttributeError):
        return blds
    pts = [(o[1], o[2]) for o in items if len(o) > 6 and o[6] == "building"]
    if not pts:
        return blds
    grid = {}
    for x, y in pts:
        grid.setdefault((int(x // 20), int(y // 20)), []).append((x, y))
    out = []
    for b in blds:
        x0, y0, x1, y1, poly = b
        found = False
        for gx in range(int((x0 - 3) // 20), int((x1 + 3) // 20) + 1):
            for gy in range(int((y0 - 3) // 20), int((y1 + 3) // 20) + 1):
                for x, y in grid.get((gx, gy), ()):
                    if x0 - 3 <= x <= x1 + 3 and y0 - 3 <= y <= y1 + 3 and \
                            (point_in_polygon(x, y, poly) or min(math.dist((x, y), q) for q in poly) < 3.0):
                        found = True
                        break
                if found:
                    break
            if found:
                break
        if found:
            out.append(b)
    return out


# -- geometry -----------------------------------------------------------------------------------------------------

def point_in_polygon(x, y, poly):
    inside = False
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
            inside = not inside
    return inside


def _seg_dist(p, a, b):
    ax, ay = b[0] - a[0], b[1] - a[1]
    L = ax * ax + ay * ay
    u = 0.0 if L == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * ax + (p[1] - a[1]) * ay) / L))
    return math.hypot(p[0] - a[0] - u * ax, p[1] - a[1] - u * ay)


def box_clearance(a, b):
    """Distance between two oriented boxes (x, y, yaw, hx, hy); 0 when they overlap."""
    if drivecheck.obb_overlap(a, b):
        return 0.0
    pa, pb = drivecheck.obb_corners(*a), drivecheck.obb_corners(*b)
    d = min(_seg_dist(p, pb[i], pb[(i + 1) % 4]) for p in pa for i in range(4))
    return min(d, min(_seg_dist(p, pa[i], pa[(i + 1) % 4]) for p in pb for i in range(4)))


def side_by_side(a, b):
    """Whether box b lies beside box a (their extents along a's axis overlap): a lateral, not a nose-to-tail gap."""
    ux, uy = math.cos(math.radians(a[2])), math.sin(math.radians(a[2]))
    proj = [(px - a[0]) * ux + (py - a[1]) * uy for px, py in drivecheck.obb_corners(*b)]
    return min(proj) < a[3] and max(proj) > -a[3]


def pop_distance(row, sizes):
    """How close to the camera an actor appearing or vanishing shows: POP_M for a car or smaller, proportionally
    farther for a longer vehicle (up to VIEW_M)."""
    s = sizes.get(row["type"]) if row["kind"] not in ("walker", "participant") else None
    length = float(s["length"]) if s and s.get("length") else POP_REF_LEN
    return min(VIEW_M, POP_M * max(1.0, length / POP_REF_LEN))


ASPECT = 16.0 / 9.0       # the clips' frames
V_MARGIN_DEG = 3.0        # beyond the frame's top or bottom edge by more than this: out of the picture
BODY_TOP_M = 2.0          # a body's top above its logged z (a walker, a bike, a car): seen while that is in the frame


def in_view(cam, x, y, fov_deg, view_m=VIEW_M, margin_deg=10.0, z=None):
    """Whether (x, y) lies within the camera's horizontal field of view and view_m. cam: (t, x, y, z, yaw, pitch).
    z (the body's logged height): also within the frame vertically, its top (z + BODY_TOP_M) not under the bottom
    edge and its foot not over the top one (V_MARGIN_DEG): a camera 18 m up and 3.4 deg down sees the ground only from
    about 38 m out, and walkers and bikes leaving the traffic 23 m from its foot blocked the Hoek van Holland station
    clip as "vanishing in view" (2026-12-14)."""
    dx, dy = x - cam[1], y - cam[2]
    d = math.hypot(dx, dy)
    if d > view_m:
        return False
    if d < 3.0:
        return True
    off = abs((math.degrees(math.atan2(dy, dx)) - cam[4] + 180.0) % 360.0 - 180.0)
    if off > fov_deg / 2.0 + margin_deg:
        return False
    if z is None or len(cam) < 6:
        return True
    half_v = math.degrees(math.atan(math.tan(math.radians(fov_deg / 2.0)) / ASPECT))
    top = math.degrees(math.atan2(z + BODY_TOP_M - cam[3], d))
    foot = math.degrees(math.atan2(z - cam[3], d))
    return top >= cam[5] - half_v - V_MARGIN_DEG and foot <= cam[5] + half_v + V_MARGIN_DEG


def savgol_residual(values):
    """values minus their 7-point Savitzky-Golay (order 2) fit; the three samples at each end are 0."""
    n = len(values)
    out = [0.0] * n
    for i in range(3, n - 3):
        fit = sum(c * values[i + k - 3] for k, c in enumerate(SG7)) / 21.0
        out[i] = values[i] - fit
    return out


def unwrap(degs):
    out, off = [], 0.0
    for i, a in enumerate(degs):
        if i:
            d = a + off - out[-1]
            off -= 360.0 * round(d / 360.0)
        out.append(a + off)
    return out


# -- checks -------------------------------------------------------------------------------------------------------

def box_of(row, sizes, max_width):
    s = sizes.get(row["type"])
    if not s:
        return None
    w = BODY_WIDTH.get(row["type"], min(s["width"], max_width.get(_vclass(row), s["width"])))
    # the box's centre lies centre_x in front of the actor's origin (measured with the sizes)
    cx = s.get("centre_x", 0.0)
    c, sn = math.cos(math.radians(row["yaw"])), math.sin(math.radians(row["yaw"]))
    return (row["x"] + c * cx, row["y"] + sn * cx, row["yaw"], s["length"] / 2.0, w / 2.0)


CLASS_SIZE = {"car": (4.5, 1.9), "bike": (1.8, 0.7)}     # length, width (m) of a vehicle without a measured size


def body_of(row, sizes, max_width):
    """box_of, with its class's size for a vehicle that has none (CARLA 1.0's citybikes)."""
    b = box_of(row, sizes, max_width)
    if b is None:
        length, width = CLASS_SIZE["bike" if road_class(row) == "bike" else "car"]
        b = (row["x"], row["y"], row["yaw"], length / 2.0, width / 2.0)
    return b


_PROBES = {}


def lane_probe(xodr):
    """outside(x, y, z) -> metres a CARLA point lies outside the driving lanes of an OpenDRIVE map (0 on one), read
    offline with carla.Map (no server); None without the carla package or the file. Cached per file."""
    xodr = Path(xodr)
    key = str(xodr.resolve()) if xodr.exists() else None
    if key is None:
        return None
    if key in _PROBES:
        return _PROBES[key]
    try:
        import carla
        cmap = carla.Map(xodr.parent.name or "map", xodr.read_text())
    except Exception:  # noqa: BLE001 - no carla package, or a map it cannot read
        _PROBES[key] = None
        return None
    lt = carla.LaneType
    drive = {lt.Driving, lt.Bidirectional, lt.Parking, lt.Shoulder, lt.Biking, lt.Restricted, lt.Stop, lt.Entry,
             lt.Exit, lt.OnRamp, lt.OffRamp}

    def outside(x, y, z):
        loc = carla.Location(x, y, z)
        on = cmap.get_waypoint(loc, project_to_road=False, lane_type=lt.Any)
        if on is not None and on.lane_type in drive:
            return 0.0
        wp = cmap.get_waypoint(loc, project_to_road=True, lane_type=lt.Driving)
        if wp is None:
            return 0.0      # no driving lane at all (off the map): nothing to measure against
        c, h = wp.transform.location, math.radians(wp.transform.rotation.yaw)
        lat = abs(-(x - c.x) * math.sin(h) + (y - c.y) * math.cos(h))
        return max(0.0, lat - 0.5 * wp.lane_width)
    _PROBES[key] = outside
    return outside


def kerb_depth(box, z, outside, shrink=KERB_SHRINK):
    """(metres, corner index) the deepest corner of a body box (box_of) lies outside the driving lanes."""
    cs = drivecheck.obb_corners(box[0], box[1], box[2], max(0.0, box[3] - shrink), max(0.0, box[4] - shrink))
    ds = [outside(px, py, z) for px, py in cs]
    i = max(range(len(ds)), key=ds.__getitem__)
    return ds[i], i


def _vclass(row):
    return {"bus": "bus", "bike": "bicycle"}.get(row["kind"], "passenger")


def is_large(row, sizes):
    s = sizes.get(row["type"])
    return row["kind"] == "bus" or bool(s and s["length"] > 7.0)


def dynamics(series):
    """Lateral acceleration (m/s^2), yaw rate (deg/s) and speed per sample of one actor: series [(t, x, y, yaw)] at
    an even step; velocity and acceleration from positions 0.1 s either side. [(t, lat_acc, yaw_rate, speed)]."""
    if len(series) < 3:
        return []
    dt = (series[-1][0] - series[0][0]) / (len(series) - 1) or 0.02
    k = max(1, int(round(0.1 / dt)))
    yaws = unwrap([s[3] for s in series])
    out = []
    for i in range(2 * k, len(series) - 2 * k):
        def vel(j):
            return ((series[j + k][1] - series[j - k][1]) / (2 * k * dt),
                    (series[j + k][2] - series[j - k][2]) / (2 * k * dt))
        v0, v1, v2 = vel(i - k), vel(i), vel(i + k)
        ax, ay = (v2[0] - v0[0]) / (2 * k * dt), (v2[1] - v0[1]) / (2 * k * dt)
        sp = math.hypot(*v1)
        lat = abs(v1[0] * ay - v1[1] * ax) / sp if sp > 0.5 else 0.0
        yr = (yaws[i + k] - yaws[i - k]) / (2 * k * dt)
        out.append((series[i][0], lat, yr, sp))
    return out


def _episodes(items, gap, severity=None):
    """[(t, key, detail)] -> [(t_first, t_last, key, detail)] grouped per key with gaps <= gap; the detail kept is
    the worst by severity(detail) (default: the first)."""
    out, open_ = [], {}
    for t, key, detail in sorted(items, key=lambda x: (str(x[1]), x[0])):
        cur = open_.get(key)
        if cur is not None and t - cur[1] <= gap:
            cur[1] = t
            if severity is not None and severity(detail) > severity(cur[3]):
                cur[3] = detail
        else:
            cur = open_[key] = [t, t, key, detail]
            out.append(cur)
    return [tuple(e) for e in sorted(out)]


class Report:
    def __init__(self, t0, t1):
        self.t0, self.t1 = t0, t1
        self.problems = []
        self.metrics = {}

    def add(self, check, t, t_end, what, detail="", visible=True, blocking=None):
        in_window = t_end >= self.t0 and t <= self.t1
        block = in_window and (visible if blocking is None else blocking)
        self.problems.append({"check": check, "t": round(t, 2), "t_end": round(t_end, 2), "what": what,
                              "detail": detail, "in_window": in_window, "in_view": bool(visible),
                              "blocking": bool(block)})

    def blocking(self):
        return [p for p in self.problems if p["blocking"]]

    def as_dict(self):
        counts = {}
        for p in self.problems:
            if p["in_window"]:
                counts[p["check"]] = counts.get(p["check"], 0) + 1
        return {"window": [self.t0, self.t1], "ok": not self.blocking(), "blocking": len(self.blocking()),
                "counts_in_window": counts, "metrics": self.metrics, "problems": self.problems}


def road_class(row):
    """car (cars, vans, lorries, buses, participants' and agents' cars), bike or walker for a frames.csv row."""
    t = row["type"]
    if t.startswith("walker."):
        return "walker"
    if row["kind"] == "bike" or any(k in t for k in ("gazelle", "omafiets", "bh.crossbike", "diamondback", "century",
                                                    "bicycle", "bike")):
        return "bike"
    return "car"


def interactions(samples, sizes, max_width, pass_gap=None, pass_rel=PASS_REL, ttc_min=TTC_MIN, ttc_gap=TTC_GAP_M,
                 vel_base=VEL_BASE_S):
    """Conflicts between road users in frames.csv samples [(t, {id: row})] (rows with kind, type, x, y, yaw, z):
    [(t, (id, id), detail)] with detail {"why": "pass" | "ttc", "classes", "gap", "rel", "ttc", "x", "y"}. Velocities
    from the positions about vel_base s before (a car placed by the bridge reports none; VEL_BASE_S); bodies as
    oriented boxes (sizes, else a class default), walkers as 0.25 m circles; hidden actors (below -10 m) left out."""
    pass_gap = PASS_GAP if pass_gap is None else pass_gap
    out = []
    hist = {}               # id -> [(t, x, y)] of the last vel_base s and one before
    for t, rows in samples:
        objs = {}
        for aid, r in rows.items():
            if r["z"] < -10.0 or not (r["type"].startswith("vehicle.") or r["type"].startswith("walker.")):
                continue
            cls = road_class(r)
            if cls == "walker":
                box = (r["x"], r["y"], 0.0, 0.25, 0.25)
            else:
                box = body_of(r, sizes, max_width)
            h = hist.setdefault(aid, [])
            while len(h) > 1 and h[1][0] <= t - vel_base + 1e-6:
                del h[0]
            p = h[0] if h and t - h[0][0] >= 0.5 * vel_base else None
            v = ((r["x"] - p[1]) / (t - p[0]), (r["y"] - p[2]) / (t - p[0])) if p else (0.0, 0.0)
            h.append((t, r["x"], r["y"]))
            objs[aid] = (cls, box, v, r["z"])
        for aid in [a for a in hist if a not in rows]:
            del hist[aid]
        grid = {}
        for aid, (_c, b, _v, _z) in objs.items():
            grid.setdefault((int(b[0] // 10), int(b[1] // 10)), []).append(aid)
        for aid, (ca, ba, va, za) in objs.items():
            gx, gy = int(ba[0] // 10), int(ba[1] // 10)
            for ox in (-1, 0, 1):
                for oy in (-1, 0, 1):
                    for bid in grid.get((gx + ox, gy + oy), ()):
                        if str(bid) <= str(aid):
                            continue
                        cb, bb, vb, zb = objs[bid]
                        if ca == "walker" and cb == "walker":
                            continue
                        if abs(za - zb) > LEVEL_DZ_M:
                            continue            # one above the other (an expressway over the street, Shibuya)
                        dx, dy = bb[0] - ba[0], bb[1] - ba[1]
                        dist = math.hypot(dx, dy)
                        if dist > 9.0:
                            continue
                        rvx, rvy = vb[0] - va[0], vb[1] - va[1]
                        rel = math.hypot(rvx, rvy)
                        if rel < 1.5:
                            continue            # standing together, a queue, walking side by side
                        gap = box_clearance(ba, bb)
                        if gap <= 0.0:
                            continue            # bodies overlapping: the overlap check's
                        classes = tuple(sorted((ca, cb)))
                        # time to collision: the bodies moved on at their velocities to their closest approach (two
                        # cars meeting in their own lanes close in fast but pass each other: no collision course)
                        ttc = None
                        tc = -(dx * rvx + dy * rvy) / (rel * rel)
                        if 0.0 < tc <= ttc_min and gap < ttc_gap:
                            fa = (ba[0] + va[0] * tc, ba[1] + va[1] * tc) + tuple(ba[2:])
                            fb = (bb[0] + vb[0] * tc, bb[1] + vb[1] * tc) + tuple(bb[2:])
                            if box_clearance(fa, fb) <= 0.05:
                                ttc = tc
                        if ttc is not None and "walker" in classes and \
                                math.hypot(*(vb if ca == "walker" else va)) < 0.5:
                            ttc = None      # a walker stepping past a standing vehicle (if it touches: the overlap
                            # check's); 2026-12-06: a walker weaving through Shibuya's scramble crowd 0.7 m past a
                            # car waiting at its red read as "0.55 s to collision"
                        moving = min(math.hypot(*va), math.hypot(*vb)) >= 0.5
                        limit = pass_gap.get(classes, 0.3) if moving else PASS_GAP_STANDING.get(classes, 0.15)
                        why = None
                        if ttc is not None:
                            why = "ttc"
                        elif gap < limit and rel >= pass_rel:
                            why = "pass"
                        if why:
                            out.append((t, (aid, bid), {"why": why, "classes": classes, "gap": round(gap, 2),
                                                        "rel": round(rel, 1), "ttc": None if ttc is None else
                                                        round(ttc, 2), "x": (ba[0] + bb[0]) / 2,
                                                        "y": (ba[1] + bb[1]) / 2}))
    return out


def ego_problems(series, t0, t1, around=None, z_road=None, max_still_share=MAX_STILL_SHARE, events=(), spans=None):
    """[(check t, t_end, what)] for one filmed participant car: series [(t, row)] (rows with x, y, z); around(t) ->
    the heights of the other vehicles and people within 40 m at t (or []); z_road: its height when on its road in
    the trial (the highest quarter of its logged heights), for when nobody is around; events [(t, name)] of its
    runner events; spans [(t0, t1)]: a clip with jump cuts shows only these (standing and moving are judged there)."""
    s = [(t, r) for t, r in series if t0 - 1e-6 <= t <= t1 + 1e-6]
    if spans:
        s = [(t, r) for t, r in s if any(a - 1e-6 <= t <= b + 1e-6 for a, b in spans)]
        t1 = t0 + sum(b - a for a, b in spans)        # the shown seconds (for the messages)
    out = []
    if not s:
        return out
    role = s[0][1].get("role") or s[0][1]["kind"]

    def at_light(r):
        return r.get("tl", "") in STOP_LIGHT and r.get("tl_m", float("nan")) <= TL_STOP_M
    waiting = sum(at_light(r) for _, r in s) / len(s)
    under = []
    for t, r in s:
        zs = around(t) if around is not None else []
        ref = sorted(zs)[len(zs) // 2] if len(zs) >= 2 else z_road
        if ref is not None and r["z"] < ref - UNDER_M:
            under.append((t, r["z"] - ref))
    if under:
        out.append((under[0][0], under[-1][0], f"{role}: underground ({-min(d for _, d in under):.0f} m below the road) "
                                               f"for {len(under) / len(s) * (t1 - t0):.1f} s of the window"))
    path = sum(math.hypot(b[1]["x"] - a[1]["x"], b[1]["y"] - a[1]["y"]) for a, b in zip(s, s[1:]))
    if path < STILL_MIN_M:
        if waiting < STILL_AT_LIGHT_SHARE:
            out.append((s[0][0], s[-1][0], f"{role}: never moves ({path:.1f} m in the window)"))
    else:
        dt = (s[-1][0] - s[0][0]) / max(1, len(s) - 1) or 0.02
        k = max(1, int(round(0.25 / dt)))
        still = [s[i][0] for i in range(k, len(s) - k)
                 if s[i + k][0] - s[i - k][0] < 2 * k * dt + 0.5       # not across a cut
                 and math.hypot(s[i + k][1]["x"] - s[i - k][1]["x"], s[i + k][1]["y"] - s[i - k][1]["y"])
                 < STILL_SPEED * 2 * k * dt and not at_light(s[i][1])]
        share = len(still) / max(1, len(s) - 2 * k)
        if still and share > max_still_share:
            out.append((still[0], still[-1], f"{role}: stands still for {share * (t1 - t0):.1f} s of the "
                                             f"{t1 - t0:.0f} s window"))
    for t, name in events:
        if t0 <= t <= t1 and name in OFF_ROAD_EVENTS:
            out.append((t, t, f"{role}: {name.replace('_', ' ')}"))
    return out


def check_trial(trial, t0, t1, camera="main", fov=None, map_dir=None, viewers=(), sizes=None, every=2,
                margin_s=1.0, max_still_share=MAX_STILL_SHARE, lanes=None, spans=None):
    """The QA report (Report.as_dict()) of one trial's camera window t0..t1 (trial time).

    camera: the film camera's name (film/<camera>/camera.csv) or None (stations: viewers are the participants' roles
    whose surroundings are seen); fov: the camera's horizontal fov (default: from config.yaml); map_dir: for
    buildings.json and map.xodr (default: maps/<name> next to the trial's repo); every: check bodies on every n-th
    tick; lanes: outside(x, y, z) for the kerb check (default: lane_probe() of map_dir's map.xodr); spans: the
    shown parts of a clip with jump cuts (the participant's standing share is judged on them)."""
    from . import drivers
    trial = Path(trial)
    if sizes is None:       # CARLA 1.0's blueprints too (ue4.bmw.grandtourer, kia.niro ...): before, a 1.0 clip's
        sizes = dict(drivers.sizes("1.0"))     # vehicles had no box and their overlaps were never checked
        sizes.update(drivers.sizes())
    rep = Report(t0, t1)
    cfg = {}
    try:
        import yaml
        cfg = yaml.safe_load((trial / "config.yaml").read_text()) or {}
    except (OSError, ImportError, ValueError):
        pass
    step = float((cfg.get("simulation") or {}).get("step", 0.02))
    film = cfg.get("film") or {}
    if fov is None:
        cams = ([film["camera"]] if film.get("camera") else []) + list(film.get("cameras") or [])
        c0 = next((c for c in cams if c.get("name", "main") == camera), cams[0] if cams else {})
        fov = float(c0.get("fov", film.get("fov", 90.0)))
    eye_role = None        # the walker a first-person follow camera rides on (offset within 1.5 m)
    for c in ([film["camera"]] if film.get("camera") else []) + list(film.get("cameras") or []):
        off = c.get("offset") or [0, 0, 0]
        if c.get("name", "main") == camera and c.get("kind") == "follow" and \
                sum(float(v) ** 2 for v in off) ** 0.5 <= 1.5:
            eye_role = c.get("target")
    lo, hi = t0 - margin_s, t1 + margin_s
    frames = read_frames(trial / "frames.csv", lo, hi)
    times = sorted(frames)
    if not times or times[-1] < t1 - 0.5:
        # a trial that ended before the window did (it crashed 2 s in) passed with nothing to judge (2026-12-15)
        rep.add("trial", times[-1] if times else t0, t1,
                f"the trial's log ends at {times[-1]:.1f} s, before the window's end" if times else
                "the trial logged nothing in the window", blocking=True)
    cam_rows = []
    cam_path = trial / "film" / (camera or "main") / "camera.csv"
    if camera and cam_path.exists():
        cam_rows = read_camera(cam_path)
    cam_t = [c[0] for c in cam_rows]

    def cam_at(t):
        if not cam_rows:
            return None
        i = min(max(0, bisect.bisect_left(cam_t, t)), len(cam_rows) - 1)
        return cam_rows[i] if abs(cam_rows[i][0] - t) < 0.1 else None

    def visible(t, x, y, z=None):
        c = cam_at(t)
        if c is not None:
            return in_view(c, x, y, fov, z=z)
        if camera and cam_rows:
            return False       # outside the camera's recorded span
        rows = frames.get(t) or {}
        eyes = [r for r in rows.values() if r["kind"] == "participant" and (not viewers or r["role"] in viewers)]
        return any(math.hypot(r["x"] - x, r["y"] - y) <= VIEW_M for r in eyes)

    # bodies: overlaps, walker contacts, bus clearance, buildings
    from . import inbuildings      # a twin's footprints with its passages under buildings cut out, else buildings.json
    fp = inbuildings.footprints_path(map_dir) if map_dir else None
    blds = load_buildings(fp) if fp else []
    if blds and fp is not None and fp.name == "buildings.json":
        blds = placed_only(blds, Path(map_dir) / "scenery.json")
    bgrid = {}
    for i, b in enumerate(blds):
        for gx in range(int(b[0] // 20), int(b[2] // 20) + 1):
            for gy in range(int(b[1] // 20), int(b[3] // 20) + 1):
                bgrid.setdefault((gx, gy), []).append(i)
    over, contact, inside = [], [], []
    clear = {"min_m": None}
    tick = 0
    for t in times:
        tick += 1
        if every > 1 and tick % every:
            continue
        rows = frames[t]
        veh, walk = {}, {}
        for aid, r in rows.items():
            if r["type"].startswith("walker.") and r["z"] > -50:
                walk[aid] = (r["x"], r["y"])
            elif r["type"].startswith("vehicle.") and r["z"] > -10.0:      # a held car waits 30 m below the road
                b = box_of(r, sizes, drivers.MAX_WIDTH)
                if b:
                    veh[aid] = b
        pairs, hits = drivecheck.frame_conflicts(veh, walk, shrink=OVERLAP_SHRINK)

        def level(a, b):    # one above the other: Shibuya's expressway over the street (2026-12-06: a bus up there
            return abs(rows[a]["z"] - rows[b]["z"]) <= LEVEL_DZ_M      # read as "0.05 m" from a van below)
        for a, b in pairs:
            if not level(a, b):
                continue
            ra, rb = rows[a], rows[b]
            over.append((t, (a, b), f"{ra['kind']} {a} ({ra['type']}) and {rb['kind']} {b} ({rb['type']})"))
        for v, w in hits:
            if not level(v, w):
                continue
            contact.append((t, (v, w), f"walker {w} inside {rows[v]['kind']} {v} ({rows[v]['type']})"))
        for aid, r in rows.items():          # large vehicles: the closest body beside them
            if aid not in veh or not is_large(r, sizes):
                continue
            for o, ob in veh.items():
                if o == aid or o in walk or not level(aid, o):
                    continue
                if (ob[0] - veh[aid][0]) ** 2 + (ob[1] - veh[aid][1]) ** 2 > 225:
                    continue
                if max(r["speed"], rows[o]["speed"]) < 0.5 or not side_by_side(veh[aid], ob):
                    continue        # standing still, or nose to tail in a queue: not a lateral gap
                d = box_clearance(veh[aid], ob)
                if t0 <= t <= t1 and (clear["min_m"] is None or d < clear["min_m"]):
                    clear.update(min_m=round(d, 2), t=t, pair=[aid, o], kinds=[r["kind"], rows[o]["kind"]])
        if bgrid:
            for aid, b in veh.items():
                cs = drivecheck.obb_corners(b[0], b[1], b[2], max(0.0, b[3] - 0.3), max(0.0, b[4] - 0.3))
                for gi in bgrid.get((int(b[0] // 20), int(b[1] // 20)), ()):
                    bx = blds[gi]
                    if not (bx[0] <= b[0] <= bx[2] and bx[1] <= b[1] <= bx[3]):
                        continue
                    if sum(point_in_polygon(px, py, bx[4]) for px, py in cs) >= 2:
                        inside.append((t, aid, f"{rows[aid]['kind']} {aid} ({rows[aid]['type']}) inside a building"))
                        break
    gap = 0.5
    for t, t_e, key, what in _episodes(over, gap):
        r = frames[t][key[0]]
        rep.add("overlap", t, t_e, what, visible=visible(t, r["x"], r["y"], r.get("z")))
    for t, t_e, key, what in _episodes(contact, gap):
        r = frames[t][key[0]]
        rep.add("overlap", t, t_e, what, visible=visible(t, r["x"], r["y"], r.get("z")))
    for t, t_e, key, what in _episodes(inside, gap):
        r = frames[t][key]
        c = cam_at(t)
        near = c is None or math.hypot(r["x"] - c[1], r["y"] - c[2]) <= BUILDING_VIEW_M
        rep.add("building", t, t_e, what, visible=visible(t, r["x"], r["y"]) and near)
    rep.metrics["large_vehicle_min_clearance"] = clear

    # the lens: another road user at the camera (or filling the frame right in front of it)
    lens_hits, nearest = lens_intrusions(frames, times, cam_at, fov, eye_role, every, viewers if camera is None
                                         else (), sizes, t0, t1, targets=_rides_in(film, camera))
    for t, t_e, aid, (d, front, what) in _episodes(lens_hits, 0.3, lambda q: -q[0]):
        how = (f"{d:.2f} m from the lens" if not front or d < LENS_M else f"{d:.2f} m in front of the lens, "
               "filling the frame")
        rep.add("lens", t, t_e, f"{what} {how}", visible=True, blocking=True)
    rep.metrics["lens"] = nearest

    # motion: swerves, heading and position jumps, pop-ins
    series = {}
    for t in times:
        for aid, r in frames[t].items():
            series.setdefault(aid, []).append((t, r))
    swerves, jumps, pops, zjumps = [], [], [], []
    parts = {}
    for aid, s in series.items():
        r0 = s[0][1]
        is_part = r0["kind"] in ("participant", "agent") and r0["type"].startswith("vehicle.")
        if r0["type"].startswith("vehicle."):
            pts = [(t, r["x"], r["y"], r["yaw"]) for t, r in s if r["z"] > -10.0]
            # one contiguous run per actor (gaps: out of logging range, or held)
            runs, cur = [], []
            for p in pts:
                if cur and p[0] - cur[-1][0] > 1.5 * step:
                    runs.append(cur)
                    cur = []
                cur.append(p)
            if cur:
                runs.append(cur)
            for run in runs:
                dyn = dynamics(run)
                if is_part:
                    w = [d for d in dyn if t0 <= d[0] <= t1 and d[3] > SWERVE_MIN_SPEED]
                    pm = parts.setdefault(r0["role"] or aid, {"max_lat_acc": 0.0, "max_yaw_rate": 0.0})
                    for d in w:
                        if d[1] > pm["max_lat_acc"]:
                            pm.update(max_lat_acc=round(d[1], 2), t_lat=d[0])
                        if abs(d[2]) > pm["max_yaw_rate"]:
                            pm.update(max_yaw_rate=round(abs(d[2]), 1), t_yaw=d[0])
                for d in dyn:
                    if d[3] > SWERVE_MIN_SPEED and d[1] > LAT_ACC:
                        x, y = _xy_at(s, d[0])
                        swerves.append((d[0], aid, (is_part, x, y, d[1], d[3])))
                k = max(1, int(round(0.1 / step)))
                ys = unwrap([p[3] for p in run])
                for i in range(k, len(run)):
                    if abs(ys[i] - ys[i - k]) > HEADING_JUMP and _speed_at(s, run[i][0]) > 0.5:
                        swerves.append((run[i][0], aid, (is_part, run[i][1], run[i][2], None, ys[i] - ys[i - k])))
        # position jumps (vehicles and walkers); a first-person camera's own walker is not seen: what its jumps do
        # to the picture is the camera's jitter
        if r0["role"] and r0["role"] == eye_role:
            continue
        for (ta, ra), (tb, rb) in zip(s, s[1:]):
            dt = tb - ta
            if dt > 1.5 * step or ra["z"] < -10.0 or rb["z"] < -10.0:
                continue
            d = math.hypot(rb["x"] - ra["x"], rb["y"] - ra["y"])
            allowed = max(ra["speed"], rb["speed"]) * dt + JUMP_MARGIN
            if d > allowed:
                jumps.append((tb, aid, (rb["x"], rb["y"], d, allowed - JUMP_MARGIN, r0["kind"], r0["type"])))
            elif r0["type"].startswith("vehicle.") and not is_part:
                dz, dxy = rb["z"] - ra["z"], max(d, max(ra["speed"], rb["speed"]) * dt)
                if abs(dz) > Z_JUMP_M + MAX_GRADE * dxy:
                    zjumps.append((tb, aid, (rb["x"], rb["y"], dz, r0["kind"], r0["type"])))
        # appearing / vanishing in view
        if r0["kind"] in ("participant",):
            continue
        first, last = s[0], s[-1]
        pop_m = pop_distance(r0, sizes)
        if first[0] > lo + step and math.hypot(first[1]["x"] - _cam_xy(cam_at(first[0]), frames, first[0])[0],
                                                first[1]["y"] - _cam_xy(cam_at(first[0]), frames, first[0])[1]) < pop_m:
            pops.append((first[0], aid, ("appears", first[1], pop_m)))
        if last[0] < times[-1] - step and math.hypot(last[1]["x"] - _cam_xy(cam_at(last[0]), frames, last[0])[0],
                                                      last[1]["y"] - _cam_xy(cam_at(last[0]), frames, last[0])[1]) < pop_m:
            pops.append((last[0], aid, ("vanishes", last[1], pop_m)))
    for t, t_e, aid, (is_part, x, y, lat, extra) in _episodes(swerves, 0.5, lambda d: 99.0 if d[3] is None else d[3]):
        r = series[aid][0][1]
        what = (f"{r['role'] or r['kind']} {aid} ({r['type']}): lateral acceleration {lat:.1f} m/s^2 at "
                f"{extra * 3.6:.0f} km/h" if lat is not None else
                f"{r['role'] or r['kind']} {aid} ({r['type']}): heading jumped {extra:.0f} deg in 0.1 s")
        vis = visible(t, x, y)
        hard = lat is None or lat > TRAFFIC_LAT_ACC
        rep.add("swerve", t, t_e, what, visible=vis or is_part, blocking=(is_part or (vis and hard)))
    for t, t_e, aid, (x, y, d, sp, kind, typ) in _episodes(jumps, 0.3, lambda d: d[2]):
        rep.add("jump", t, t_e, f"{kind} {aid} ({typ}) moved {d:.2f} m in one tick (speed allows {sp:.2f} m)",
                visible=visible(t, x, y))
    for t, t_e, aid, (x, y, dz, kind, typ) in _episodes(zjumps, 0.3, lambda d: abs(d[2])):
        rep.add("jump", t, t_e, f"{kind} {aid} ({typ}) {'rose' if dz > 0 else 'sank'} {abs(dz):.2f} m in one tick "
                f"(set {'up and dropped onto' if dz > 0 else 'down onto'} its wheels: it bounces)",
                visible=visible(t, x, y))
    for t, aid, (how, r, pop_m) in pops:
        rep.add("jump", t, t, f"{r['kind']} {aid} ({r['type']}) {how} {pop_m:.0f} m or closer to the camera",
                visible=visible(t, r["x"], r["y"], r.get("z")))
    rep.metrics["participants"] = parts

    # conflicts between road users (near misses), sampled every CONFLICT_SAMPLE_S
    k_s = max(1, int(round(CONFLICT_SAMPLE_S / step)))
    samples = [(t, frames[t]) for i, t in enumerate(times) if i % k_s == 0]
    conf = interactions(samples, sizes, drivers.MAX_WIDTH)
    n_conf = 0
    for t, t_e, key, d in _episodes(conf, 0.5, lambda d: -d["gap"]):
        vis = visible(t, d["x"], d["y"])
        ra, rb = frames[t].get(key[0]) or {}, frames[t].get(key[1]) or {}
        what = (f"{ra.get('kind', '?')} {key[0]} ({ra.get('type', '?')}) and {rb.get('kind', '?')} {key[1]} "
                f"({rb.get('type', '?')}): " + (f"passed with {d['gap']:.2f} m at {d['rel'] * 3.6:.0f} km/h relative"
                                                 if d["why"] == "pass" else
                                                 f"{d['ttc']:.2f} s to collision at {d['gap']:.2f} m, closing"))
        rep.add("conflict", t, t_e, what, detail=d, visible=vis)
        n_conf += t0 <= t <= t1
    rep.metrics["conflicts_in_window"] = n_conf

    # the filmed participant's car: underground (the hidden spawn), never moving, standing still, off its road
    targets = set()
    for c in ([film["camera"]] if film.get("camera") else []) + list(film.get("cameras") or []):
        if c.get("name", "main") == camera and c.get("kind") in ("follow", "attach") and c.get("target"):
            targets.add(c["target"])
    if camera is None:
        targets |= set(viewers)
    ev = {}
    try:
        with open(trial / "events.csv", newline="") as f:
            for r in csv.DictReader(f, delimiter=";"):
                if r["event"] in OFF_ROAD_EVENTS:
                    ev.setdefault(str(r["actor_id"]), []).append((float(r["timestamp"]), r["event"]))
    except (OSError, KeyError, ValueError):
        pass
    for aid, s_ in series.items():
        r0 = s_[0][1]
        if r0["kind"] != "participant" or not r0["type"].startswith("vehicle.") or r0["role"] not in targets:
            continue
        zs = sorted(r["z"] for _, r in s_)
        z_road = zs[int(0.75 * (len(zs) - 1))] if zs else None

        def around(t, aid=aid):
            me = frames.get(t, {}).get(aid)
            if me is None:
                return []
            return [r["z"] for o, r in frames[t].items() if o != aid and r["kind"] != "participant"
                    and r["type"].startswith(GROUND_TYPES) and abs(r["x"] - me["x"]) < 40 and abs(r["y"] - me["y"]) < 40 and r["z"] > -1000]
        for t, t_e, what in ego_problems(s_, t0, t1, around, z_road, max_still_share, ev.get(str(aid), ()),
                                         spans):
            rep.add("ego", t, t_e, what, visible=True, blocking=True)

    # over the kerb: a moving car's body outside the map's driving lanes (the followed car; others in view)
    if lanes is None and map_dir:
        lanes = lane_probe(Path(map_dir) / "map.xodr")
    if lanes is None:
        rep.metrics["kerb"] = {"checked": False}
    else:
        k_s = max(1, int(round(KERB_EVERY_S / step)))
        kerb, worst = [], {}
        for i, t in enumerate(times):
            if i % k_s or not t0 - KERB_EVERY_S <= t <= t1 + KERB_EVERY_S:
                continue
            c = cam_at(t)
            for aid, r in frames[t].items():
                if not r["type"].startswith("vehicle.") or r["z"] < -10.0 or road_class(r) != "car" \
                        or r["speed"] < KERB_MIN_SPEED and r["kind"] != "participant":
                    continue
                followed = r["kind"] == "participant" and r["role"] in targets
                if not followed and (not visible(t, r["x"], r["y"]) or
                                     c is not None and math.hypot(r["x"] - c[1], r["y"] - c[2]) > KERB_VIEW_M):
                    continue
                b = box_of(r, sizes, drivers.MAX_WIDTH)
                if not b:
                    continue
                d, corner = kerb_depth(b, r["z"] + 0.5, lanes)
                if t0 <= t <= t1 and d >= worst.get(aid, (0.0,))[0]:
                    worst[aid] = (round(d, 2), t)
                if d > KERB_M:
                    kerb.append((t, aid, (followed, r["x"], r["y"], d, ("front right", "front left", "rear left",
                                                                        "rear right")[corner])))
        for t, t_e, aid, (followed, x, y, d, corner) in _episodes(kerb, 2 * KERB_EVERY_S, lambda q: q[3]):
            if t_e - t < KERB_MIN_S - 1e-6:
                continue
            r = series[aid][0][1]
            what = (f"{r['role'] or r['kind']} {aid} ({r['type']}): its {corner} corner {d:.1f} m outside the "
                    f"driving lanes (over the kerb) for {t_e - t:.1f} s")
            vis = followed or visible(t, x, y)
            rep.add("kerb", t, t_e, what, visible=vis, blocking=followed or (KERB_BLOCKS_OTHERS and vis))
        foll = {a: v for a, v in worst.items() if series[a][0][1]["kind"] == "participant"
                and series[a][0][1]["role"] in targets}
        rep.metrics["kerb"] = {"checked": True, "followed_max_m": max((v[0] for v in foll.values()), default=None),
                               "max_m": max((v[0] for v in worst.values()), default=None)}

    # SUMO: teleports and collisions
    ids = sumo_ids(trial / "events.csv")
    log = trial / "sumo" / "sumo.log"
    tele = sumo_teleports(log.read_text(errors="replace")) if log.exists() else []
    n_tele_win = 0
    for t, vid, why, lane in tele:
        aid = ids.get(vid)
        pos = _pos_of(series.get(aid), t) if aid else None
        vis = pos is not None and visible(_near_time(times, t), *pos)
        if lo <= t <= hi:
            n_tele_win += 1
        rep.add("teleport", t, t, f"SUMO teleported {vid} ({why}) from lane {lane}"
                + (f", CARLA actor {aid}" if aid else ""), visible=vis)
    coll = trial / "sumo" / "sumo_collisions.xml"
    n_coll = 0
    if coll.exists():
        try:
            rows = drivecheck.collisions(coll)["rows"]
        except Exception:  # noqa: BLE001 - a run that ended early leaves an unclosed file
            rows = []
        for t, a, b, kind in rows:
            n_coll += 1
            aid = ids.get(a) or ids.get(b)
            pos = _pos_of(series.get(aid), t) if aid else None
            vis = pos is not None and visible(_near_time(times, t), *pos)
            # SUMO's collision test touches boxes with no gap; what a viewer sees of it is the bodies' overlap,
            # which the overlap check blocks on (a bike grazing a bike in SUMO blocked the rush-hour clip)
            rep.add("sumo_collision", t, t, f"SUMO collision ({kind}) {a} with {b}", visible=vis, blocking=False)
    rep.metrics["sumo"] = {"teleports_total": len(tele), "teleports_near_window": n_tele_win,
                           "collisions_total": n_coll if coll.exists() else None}

    # walkers: stuck (told to walk, going nowhere: a wall, a knot of walkers), pressing into a wall, and walking
    # through each other
    try:
        walker_check(rep, trial, lo, hi, cam_rows, fov, visible,
                     inbuildings.Footprints(inbuildings.load_footprints(fp)) if fp else None)
    except Exception as err:  # noqa: BLE001 - the clip's other checks stand
        rep.metrics["walkers"] = {"error": f"{type(err).__name__}: {err}"}

    # walkers killed by a vehicle, whose bodies lie there until nobody sees them
    def body_seen(t, x, y, z=None):
        c = cam_at(t)
        if c is None:
            return visible(t, x, y, z)
        side = math.degrees(math.atan2(DEAD_BODY_M, max(0.5, math.hypot(x - c[1], y - c[2]))))
        ahead = (x - c[1]) * math.cos(math.radians(c[4])) + (y - c[2]) * math.sin(math.radians(c[4]))
        return ahead > -DEAD_BODY_M and in_view(c, x, y, fov, margin_deg=side, z=z)
    try:
        dead_check(rep, trial, spans or [(t0, t1)], body_seen, sizes, drivers.MAX_WIDTH,
                   "in the picture" if cam_rows else f"within {VIEW_M:.0f} m of the participant (no camera log)")
    except Exception as err:  # noqa: BLE001 - a check that failed must not read as "nobody died"
        rep.add("walker_dead", t0, t1, f"not checked: {type(err).__name__}: {err}", visible=True, blocking=True)

    # CARLA's own US lamps, trees and banners among the scenery of a generated map (run.load_world, multigpu.furniture_left)
    try:
        said = json.loads((trial / "summary.json").read_text()).get("carla_street_furniture")
    except (OSError, ValueError, AttributeError):
        said = None
    if said:
        rep.add("carla_furniture", t0, t1, "CARLA's own street furniture stands among the scenery: "
                + (", ".join(f"{n} {k}" for k, n in said.items()) if isinstance(said, dict) else str(said)),
                visible=True, blocking=True)

    # a drone whose camera is filmed and that never leaves the ground shows the pavement (or the car it stands on)
    try:
        filmed = set(viewers) | {c.get("target") for c in ([film["camera"]] if film.get("camera") else [])
                                 + list(film.get("cameras") or []) if c.get("name", "main") == camera}
        for role in grounded_drones(trial / "drones.csv", t0, t1):
            if role in filmed:
                rep.add("drone_grounded", t0, t1, f"{role}'s drone, whose view is filmed, stays on the ground for the "
                                                  f"whole clip", visible=True, blocking=True)
    except Exception as err:  # noqa: BLE001 - the clip's other checks stand
        rep.metrics["drones"] = {"error": f"{type(err).__name__}: {err}"}

    # camera jitter at the clip's frame times
    if cam_rows:
        fps = float(film.get("fps", 25.0))
        grid = [c for c in cam_rows if t0 - 1e-6 <= c[0] <= t1 + 1e-6 and
                abs((c[0] - t0) * fps - round((c[0] - t0) * fps)) < 0.25]
        # a clip with jump cuts: each shown stretch is smoothed on its own (a cut is no shake)
        pieces = ([[g for g in grid if a - 1e-6 <= g[0] <= b + 1e-6] for a, b in spans] if spans else [grid])
        pieces = [pc for pc in pieces if len(pc) >= 9]
        grid = [g for pc in pieces for g in pc]
        if len(grid) >= 9:
            res = {k: [] for k in ("x", "y", "z", "yaw", "pitch")}
            core_k = []
            for pc in pieces:
                core_k += list(range(len(res["x"]) + 3, len(res["x"]) + len(pc) - 3))
                for i, name in ((1, "x"), (2, "y"), (3, "z"), (4, "yaw"), (5, "pitch")):
                    vals = unwrap([g[i] for g in pc]) if i >= 4 else [g[i] for g in pc]
                    res[name] += list(savgol_residual(vals))
            pos_r = [math.sqrt(res["x"][k] ** 2 + res["y"][k] ** 2 + res["z"][k] ** 2) for k in range(len(grid))]
            ang_r = [max(abs(res["yaw"][k]), abs(res["pitch"][k])) for k in range(len(grid))]
            core = core_k
            rms = lambda v: math.sqrt(sum(x * x for x in v) / len(v)) if v else 0.0   # noqa: E731
            pos_c, ang_c = [pos_r[k] for k in core], [ang_r[k] for k in core]
            rep.metrics["camera_jitter"] = {
                "frames": len(grid), "pos_rms_cm": round(100 * rms(pos_c), 2),
                "pos_max_cm": round(100 * max(pos_c, default=0.0), 2), "ang_rms_deg": round(rms(ang_c), 3),
                "ang_max_deg": round(max(ang_c, default=0.0), 3),
                "frames_over": sum(1 for p, a in zip(pos_r, ang_r) if p > JITTER_M or a > JITTER_DEG)}  # at 0.15
            kinds = {c.get("name", "main"): c.get("kind") for c in
                     ([film["camera"]] if film.get("camera") else []) + list(film.get("cameras") or [])}
            ang_lim = JITTER_DEG_DRONE if kinds.get(camera) == "drone" else JITTER_DEG
            rep.metrics["camera_jitter"]["ang_limit_deg"] = ang_lim
            bad = [(grid[k][0], "camera", (pos_r[k], ang_r[k])) for k in range(len(grid))
                   if pos_r[k] > JITTER_M or ang_r[k] > ang_lim]
            for t, t_e, _, (p, a) in _episodes(bad, 0.2):
                rep.add("jitter", t, t_e, f"camera shakes: {100 * p:.1f} cm, {a:.2f} deg off a smooth path",
                        visible=True)
    return rep.as_dict()


def _rides_in(film, camera):
    """Roles whose vehicle the camera rides in or on (attach cameras, and follow cameras within 1.5 m of their
    target): their own box is not an intrusion."""
    out = set()
    for c in ([film["camera"]] if film.get("camera") else []) + list(film.get("cameras") or []):
        off = c.get("offset") or [0, 0, 0]
        if c.get("name", "main") == camera and c.get("target") and (
                c.get("kind") == "attach" or sum(float(v) ** 2 for v in off) ** 0.5 <= 1.5):
            out.add(c["target"])
    return out


def point_box_distance(px, py, box):
    """Horizontal distance from (px, py) to an oriented box (x, y, yaw, half length, half width); 0 inside."""
    x, y, yaw, hx, hy = box
    c, s_ = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    dx, dy = px - x, py - y
    u, v = dx * c + dy * s_, -dx * s_ + dy * c
    return math.hypot(max(0.0, abs(u) - hx), max(0.0, abs(v) - hy))


def lens_intrusions(frames, times, cam_at, fov, eye_role=None, every=1, viewers=(), sizes=None, t0=None, t1=None,
                    targets=()):
    """[(t, actor id, (distance m, in front, what))] for road users at a camera (see the `lens` check) and the
    nearest approach in the window {"min_m", "t", "actor", "type"}. Cameras: the film camera's pose (cam_at(t) ->
    (t, x, y, z, yaw, pitch)), else the eyes of the walking viewers (station clips)."""
    sizes = sizes or {}
    from . import drivers
    hits, nearest = [], {"min_m": None}
    for i, t in enumerate(times):
        if every > 1 and i % every:
            continue
        rows = frames[t]
        cams = []
        c = cam_at(t)
        if c is not None:
            cams.append((c[1], c[2], c[3], c[4], None))
        else:
            for aid, r in rows.items():
                if r["kind"] == "participant" and r["role"] in viewers and r["type"].startswith("walker."):
                    cams.append((r["x"], r["y"], r["z"] + EYE_DZ, r["yaw"], aid))
        for cx, cy, cz, cyaw, own in cams:
            for aid, r in rows.items():
                if aid == own or r["role"] and (r["role"] == eye_role or r["role"] in targets) or r["z"] < -10.0:
                    continue
                if abs(r["x"] - cx) > 6 or abs(r["y"] - cy) > 6:
                    continue
                if r["type"].startswith("walker."):
                    if not r["z"] + WALKER_FEET_DZ - WALKER_R <= cz <= r["z"] + WALKER_HEAD_DZ + WALKER_R:
                        continue
                    d = max(0.0, math.hypot(r["x"] - cx, r["y"] - cy) - WALKER_R)
                elif r["type"].startswith("vehicle."):
                    b = box_of(r, sizes, drivers.MAX_WIDTH)
                    if b is None or not r["z"] - 0.5 <= cz <= r["z"] + 2.5:
                        continue
                    d = point_box_distance(cx, cy, b)
                else:
                    continue
                dx, dy = r["x"] - cx, r["y"] - cy
                off = abs((math.degrees(math.atan2(dy, dx)) - cyaw + 180.0) % 360.0 - 180.0)
                reach = math.degrees(math.atan2(WALKER_R, max(0.05, math.hypot(dx, dy))))   # its body's half width
                front = off <= fov / 2.0 + reach
                if (t0 is None or t0 <= t <= t1) and (nearest["min_m"] is None or d < nearest["min_m"]):
                    nearest = {"min_m": round(d, 2), "t": t, "actor": aid, "type": r["type"]}
                if d < LENS_M or (front and d < FILL_M):
                    hits.append((t, aid, (d, front, f"{r['role'] or r['kind']} {aid} ({r['type']})")))
    return hits, nearest


STUCK_BLOCK_S = 6.0        # a walker stuck this long in view blocks a clip ...
STUCK_BLOCK_N = 3          # ... and so do this many stuck in view at all
OVERLAP_BLOCK_N = 2        # walkers' bodies interpenetrating in view this often (episodes) block a clip
WALL_BLOCK_S = 3.0         # a walker pressing into a building (or anything it cannot pass) this long in view blocks
#                            (2026-12-19 twin_salamanca: a walker pushed face first into a facade 6 s in view, and
#                            QA passed the clip: stuck() saw her slide along it)
PRESS_WHAT = {"building": "a building", "arcade": "something in a building's footprint (an arcade's column?)"}


def grounded_drones(path, t0, t1):
    """The roles of the pilots' drones that fly at no row of drones.csv between t0 and t1 (trial time): landed,
    crashed (its phase while it falls or lies there) or both. A drone switched off on the ground logs "landed"."""
    import csv
    path, seen = Path(path), {}
    if not path.exists():
        return []
    with open(path, newline="") as f:
        for r in csv.DictReader(f, delimiter=";"):
            if r.get("kind") == "drone" and t0 <= float(r["timestamp"]) <= t1:
                seen.setdefault(r["role"], set()).add(r["phase"])
    return sorted(role for role, phases in seen.items() if "flying" not in phases)


def walker_check(rep, trial, lo, hi, cam_rows, fov, visible, footprints=None):
    """Clip QA of the walkers (walkerspace.py): "walker_stuck" for a walker told to walk that gets nowhere for
    walkerspace.STUCK_S (its command from walker_intents.csv, else CARLA's reported velocity), blocking when one in
    view lasts STUCK_BLOCK_S or STUCK_BLOCK_N are in view; "walker_wall" for a walker told to walk that keeps pressing
    into a building or something else it cannot pass (walkerspace.pressing: it faces it and gets little of its way,
    sliding along a facade or standing), blocking in view from WALL_BLOCK_S (footprints: inbuildings.Footprints of the
    map, to name a building); "walker_overlap" for two walkers' bodies interpenetrating (body ellipses), blocking from
    OVERLAP_BLOCK_N episodes in view. Metrics under rep.metrics["walkers"]."""
    from . import walkerspace as ws
    samples = ws.read_walkers(Path(trial) / "frames.csv", lo, hi)
    if not samples:
        return
    cam = list(cam_rows) or None
    intents = ws.read_intents(Path(trial) / "walker_intents.csv")
    st = ws.stuck(samples, cam=cam, fov=fov, intents=intents)
    m = ws.measure(samples, cam=cam, fov=fov)
    seen_stuck = [r for r in st["stuck_list"] if r[5]]
    for t0_, dur, aid, x, y, seen in st["stuck_list"]:
        vis = bool(seen) if cam else visible(t0_, x, y)
        rep.add("walker_stuck", t0_, t0_ + dur, f"walker {aid} told to walk but stuck at {x:.1f}, {y:.1f} for "
                f"{dur:.1f} s", visible=vis,
                blocking=vis and (dur >= STUCK_BLOCK_S or len(seen_stuck) >= STUCK_BLOCK_N))
    pr = ws.pressing(samples, intents, walls=ws.building_ahead(footprints) if footprints else None, cam=cam, fov=fov)
    for t0_, dur, aid, x, y, seen, what in pr["press_list"]:
        vis = bool(seen) if cam else visible(t0_, x, y)
        rep.add("walker_wall", t0_, t0_ + dur, f"walker {aid} told to walk but pressing into "
                f"{PRESS_WHAT.get(what, 'something it cannot pass')} at {x:.1f}, {y:.1f} for "
                f"{dur:.1f} s", visible=vis, blocking=vis and dur >= WALL_BLOCK_S)
    over_view = m.get("view_overlap_episodes", 0) if cam else 0
    for t0_, dur, a, b in m["worst_overlaps"]:
        rep.add("walker_overlap", t0_, t0_ + dur, f"walkers {a} and {b} walk through each other ({dur:.1f} s)",
                visible=over_view > 0, blocking=over_view >= OVERLAP_BLOCK_N)
    rep.metrics["walkers"] = {k: m.get(k) for k in (
        "walker_min", "view_walker_min", "overlap_episodes", "view_overlap_episodes", "contact_s_per_walker_min",
        "nn_moving_p05", "group_pair_d_p50", "slide_share", "sudden_turns_per_walker_min", "uturns")}
    rep.metrics["walkers"].update({k: st[k] for k in ("stuck_walkers", "view_stuck_walkers", "stuck_s")})
    rep.metrics["walkers"].update({k: pr[k] for k in ("pressing_walkers", "pressing_s")})


_KILLED = re.compile(r"^(?:walker )?(\d+)\b.*? at (-?[\d.]+), (-?[\d.]+): vehicle (\S+) passed ([\d.]+) m from it at "
                     r"([\d.]+) m/s at ([\d.]+) s")
_DEAD_AT = re.compile(r" at (-?[\d.]+), (-?[\d.]+)")


def dead_events(events_csv):
    """[{kind, walker, t, x, y, vehicle, gap_m, mps}] by time, one per walker that a vehicle killed. kind "crowd": walker
    is its actor id; "crossing": the scramble's own number (it has no actor id in the events; a number killed again
    after its walker was replaced is another death). x .. mps are None where the events do not say."""
    out, open_ = [], {}
    try:
        with open(events_csv, newline="") as f:
            for r in csv.DictReader(f, delimiter=";"):
                kind = DEAD_EVENTS.get(r["event"])
                if kind is None:
                    continue
                m = re.search(r"\d+", r["detail"] or "")
                w = r["actor_id"] or (m.group(0) if m else "")
                d = open_.get((kind, w))
                if d is None:
                    d = open_[(kind, w)] = {"kind": kind, "walker": w, "t": float(r["timestamp"]), "x": None, "y": None,
                                            "vehicle": None, "gap_m": None, "mps": None}
                    out.append(d)
                k = _KILLED.search(r["detail"] or "")
                if k:
                    d.update(x=float(k.group(2)), y=float(k.group(3)), vehicle=k.group(4), gap_m=float(k.group(5)),
                             mps=float(k.group(6)), t=min(d["t"], float(k.group(7))))
                elif d["x"] is None and _DEAD_AT.search(r["detail"] or ""):
                    x, y = _DEAD_AT.search(r["detail"]).groups()
                    d.update(x=float(x), y=float(y))
                if r["event"] == "crossing_dead":       # replaced: its body is gone, the number lives on
                    d["gone"] = float(r["timestamp"])
                    open_.pop((kind, w), None)
    except (OSError, KeyError, ValueError):
        pass
    return sorted(out, key=lambda d: d["t"])


def dead_check(rep, trial, spans, seen, sizes, max_width, place="in the picture"):
    """Clip QA "walker_dead" (see the module's text): one problem per killed walker. spans: the shown times [(a, b)];
    seen(t, x, y, z): whether a body lying there is in the picture. Reads frames.csv once more, only when a walker died
    (a death before the window leaves its body in it)."""
    trial = Path(trial)
    dead = dead_events(trial / "events.csv")
    rep.metrics["dead_walkers"] = {"trial": len(dead), "window": 0, "seen": 0}
    if not dead:
        return
    actors = {d["walker"] for d in dead if d["kind"] == "crowd"}
    crossing = [d for d in dead if d["kind"] == "crossing"]
    want = [(d["t"] - DEAD_BY_S, d["t"] + 0.5) for d in dead]
    track, veh, near, moved = {}, {}, {}, {}
    t_last = None
    with open(trial / "frames.csv", newline="") as f:
        rd = csv.reader(f, delimiter=";")
        col = {k: i for i, k in enumerate(next(rd))}
        c_t, c_id, c_ty, c_x, c_y, c_z = (col[k] for k in ("timestamp", "actor_id", "type_id", "pos_x", "pos_y", "pos_z"))
        c_yaw, c_vx, c_vy, c_kind = col["rot_yaw"], col["vel_x"], col["vel_y"], col["kind"]
        for r in rd:
            try:
                t = float(r[c_t])
                if r[c_ty].startswith("walker."):
                    if r[c_id] in actors:
                        track.setdefault(r[c_id], []).append((t, float(r[c_x]), float(r[c_y]), float(r[c_z])))
                    elif crossing:
                        for d in crossing:              # its actor: the walker nearest to its place as it died
                            if d["x"] is not None and abs(t - d["t"]) <= 0.1:
                                g = math.hypot(float(r[c_x]) - d["x"], float(r[c_y]) - d["y"])
                                if g < 1.0 and g < near.get(id(d), (9e9,))[0]:
                                    near[id(d)] = (g, float(r[c_z]))
                elif r[c_ty].startswith("vehicle.") and any(a <= t <= b for a, b in want):
                    row = {"type": r[c_ty], "kind": r[c_kind], "x": float(r[c_x]), "y": float(r[c_y]),
                           "yaw": float(r[c_yaw])}
                    h = moved.setdefault(r[c_id], [])       # speed from its places: the bridge's vehicles log none
                    while len(h) > 1 and h[1][0] <= t - VEL_BASE_S + 1e-6:
                        del h[0]
                    v = math.hypot(row["x"] - h[0][1], row["y"] - h[0][2]) / (t - h[0][0]) if h and t > h[0][0] else 0.0
                    h.append((t, row["x"], row["y"]))
                    row["speed"] = max(v, math.hypot(float(r[c_vx] or 0), float(r[c_vy] or 0)))
                    veh.setdefault(t, []).append((r[c_id], row, float(r[c_z])))
                t_last = t
            except (ValueError, IndexError):     # a run that ended early leaves half a line
                continue
    for d in dead:
        if d["kind"] == "crowd":
            body = [q for q in track.get(d["walker"], ()) if q[0] >= d["t"] - 1e-6]
            if body and d["x"] is None:
                d["x"], d["y"] = round(body[0][1], 1), round(body[0][2], 1)
        else:                       # its rows carry no number of the scramble's: it lies where it died until replaced
            z = near.get(id(d), (0.0, None))[1]
            end = d.get("gone", t_last if t_last is not None else d["t"])
            n = max(1, int(math.ceil((end - d["t"]) / 0.1)))
            body = ([(d["t"] + (end - d["t"]) * k / n, d["x"], d["y"], z) for k in range(n + 1)]
                    if d["x"] is not None else [])
        if d["vehicle"] is None and d["x"] is not None:
            best = None
            for t, rows in veh.items():
                if not d["t"] - DEAD_BY_S <= t <= d["t"] + 0.1:
                    continue
                at = min(track.get(d["walker"], ()) if d["kind"] == "crowd" else (), key=lambda q: abs(q[0] - t),
                         default=(t, d["x"], d["y"], None))
                for vid, row, z in rows:
                    if row["speed"] < DEAD_BY_MPS:
                        continue
                    b = body_of(row, sizes, max_width)
                    if at[3] is not None and abs(z - at[3]) > LEVEL_DZ_M:
                        continue
                    g = point_box_distance(at[1], at[2], b)
                    if g <= DEAD_BY_M and (best is None or g < best[0]):
                        best = (g, vid, row["speed"], t)
            if best:
                d.update(gap_m=round(best[0], 2), vehicle=best[1], mps=round(best[2], 1), passed_t=round(best[3], 2))
        gone_at_once = not body or body[-1][0] - body[0][0] < DEAD_SEEN_S and body[-1][0] < (t_last or 0.0) - DEAD_SEEN_S
        shown = [] if gone_at_once else [q[0] for q in body if any(a <= q[0] <= b for a, b in spans) and seen(*q)]
        by = (f"vehicle {d['vehicle']} passed {d['gap_m']:.2f} m from it at {d['mps'] * 3.6:.0f} km/h" if d["vehicle"]
              else "no vehicle near it in the log")
        where = f" at {d['x']:.1f}, {d['y']:.1f}" if d["x"] is not None else ""
        what = f"{d['kind']} walker {d['walker']} killed{where} at {d['t']:.1f} s: {by}"
        if shown:
            what += f"; its body is {place} for {shown[-1] - shown[0]:.1f} s"
        t0_, t1_ = (shown[0], shown[-1]) if shown else (d["t"], d["t"])
        rep.add("walker_dead", t0_, t1_, what, detail={k: v for k, v in d.items()}, visible=bool(shown))
        rep.metrics["dead_walkers"]["window"] += any(a <= d["t"] <= b for a, b in spans)
        rep.metrics["dead_walkers"]["seen"] += bool(shown)


def _xy_at(s, t):
    for tt, r in s:
        if tt >= t:
            return r["x"], r["y"]
    return s[-1][1]["x"], s[-1][1]["y"]


def _speed_at(s, t):
    for tt, r in s:
        if tt >= t:
            return r["speed"]
    return s[-1][1]["speed"]


def _pos_of(s, t):
    if not s:
        return None
    best = min(s, key=lambda p: abs(p[0] - t))
    return (best[1]["x"], best[1]["y"]) if abs(best[0] - t) < 1.0 else None


def _near_time(times, t):
    if not times:
        return t
    i = min(max(0, bisect.bisect_left(times, t)), len(times) - 1)
    return times[i]


def _cam_xy(cam, frames, t):
    if cam is not None:
        return cam[1], cam[2]
    rows = frames.get(t) or {}
    eyes = [r for r in rows.values() if r["kind"] == "participant" and r["z"] > -10]
    if eyes:
        return eyes[0]["x"], eyes[0]["y"]
    return 1e9, 1e9


def summary_lines(name, rep):
    """A short text report of one clip."""
    m = rep["metrics"]
    head = f"{name}: {'OK' if rep['ok'] else 'PROBLEMS'} (window {rep['window'][0]:g}-{rep['window'][1]:g} s; " \
           f"{rep['blocking']} blocking)"
    lines = [head]
    for role, p in (m.get("participants") or {}).items():
        lines.append(f"  {role}: max lateral acceleration {p['max_lat_acc']:.1f} m/s^2, max yaw rate "
                     f"{p['max_yaw_rate']:.0f} deg/s")
    c = m.get("large_vehicle_min_clearance") or {}
    if c.get("min_m") is not None:
        lines.append(f"  large vehicle min clearance {c['min_m']:.2f} m at {c['t']:.1f} s ({'-'.join(c['kinds'])})")
    j = m.get("camera_jitter")
    if j:
        lines.append(f"  camera jitter: position rms {j['pos_rms_cm']:.2f} cm, max {j['pos_max_cm']:.1f} cm; angle rms "
                     f"{j['ang_rms_deg']:.3f} deg, max {j['ang_max_deg']:.2f} deg; {j['frames_over']} frames over")
    k = m.get("kerb") or {}
    if k.get("checked"):
        f_, a_ = k.get("followed_max_m"), k.get("max_m")
        lines.append("  kerb: followed car up to " + ("-" if f_ is None else f"{f_:.2f} m") + " outside the driving "
                     "lanes, any car in view " + ("-" if a_ is None else f"{a_:.2f} m"))
    ln = m.get("lens") or {}
    if ln.get("min_m") is not None:
        lines.append(f"  lens: nearest road user {ln['min_m']:.2f} m from the camera at {ln['t']:.1f} s ({ln['type']})")
    s = m.get("sumo") or {}
    lines.append(f"  SUMO: {s.get('teleports_total', 0)} teleports ({s.get('teleports_near_window', 0)} near the window), "
                 f"collisions {s.get('collisions_total')}")
    dw = m.get("dead_walkers") or {}
    if dw.get("trial"):
        lines.append(f"  walkers killed by a vehicle: {dw['trial']} in the whole trial, {dw['window']} in the shown time, "
                     f"{dw['seen']} with the body in the picture")
    for p in rep["problems"]:
        if p["in_window"]:
            flag = "BLOCK" if p["blocking"] else ("view " if p["in_view"] else "     ")
            span = f"{p['t']:.2f}" + (f"-{p['t_end']:.2f}" if p["t_end"] > p["t"] else "")
            fr = f" (frame {p['frame']})" if "frame" in p else ""
            lines.append(f"  [{flag}] {p['check']:14s} {span:>13s} s{fr}  {p['what']}")
    return lines
