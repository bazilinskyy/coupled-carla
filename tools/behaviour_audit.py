"""Behaviour audit of a demo clip's trial: everything the clip QA checks plus what it does not (audit77, 2026-12-13).

    python tools/behaviour_audit.py --clip twin_shibuya --trial logs/x/2026..._trial0 [--json out.json]
    python tools/behaviour_audit.py --trial T --start 30 --duration 25 [--camera main] [--map-dir maps/shibuya_twin]

Reads the logs only (frames.csv, events.csv, crossings.csv, film/<camera>/camera.csv, config.yaml); the map's
OpenDRIVE is read offline with carla.Map when the carla package is there. Checks, each with trial times, actor ids,
whether in the camera window and in view, and a severity (blocking: in the window and in view and over the limit):

  clipcheck   the clip QA (coupledcarla/clipcheck.py): overlap (vehicles, walkers inside vehicles), building, swerve,
              jump, teleport, conflict (close passes), kerb, ego, sumo_collision, jitter
  walkers     walker_stuck / walker_overlap (coupledcarla/walkerspace.py, branch peds77) when that module is found
  walker_road a walker on a driving or cycle lane of map.xodr for WALK_ROAD_S that is not on a logged crossing
              (crossings.csv), a crosswalk of the map or a door/delivery event: "along" (walking along the lane),
              "standing", "across" (an unlogged crossing away from any crosswalk)
  walker_z    a walker's height against the lane surface under it: "below" (feet more than BELOW_M under it),
              "floating" (more than FLOAT_M above), "falling" (dropping FALL_M within a second)
  bounce      a vehicle's body bobbing: the height and pitch around their 1 s running mean, peak to peak over
              BOUNCE_Z_M or BOUNCE_PITCH_DEG with at least BOUNCE_CYCLES swings (buses: Pavlo 2026-12-12)
  stranded    a vehicle (not parked, not the participant) standing STRANDED_S or longer with nothing in front of it
              within QUEUE_M and no junction ahead (a red light), or held by walkers; queued vehicles count for the
              vehicle at their head
"""
import argparse
import bisect
import csv
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))

from coupledcarla import clipcheck  # noqa: E402

WALK_ROAD_S = 2.0
CROSSWALK_PAD_M = 1.5
CROSSING_PAD_S = 2.0
DOOR_PAD_S = 12.0
BELOW_M = 0.45
FLOAT_M = 1.0
FALL_M = 1.5
LEVEL_M = 3.0
BOUNCE_Z_M = 0.06
BOUNCE_PITCH_DEG = 1.2
BOUNCE_CYCLES = 2
STRANDED_S = 30.0
STRANDED_BUS_S = 60.0
STRANDED_ANY_S = 120.0
QUEUE_M = 14.0
HELD_WALKER_M = 9.0
STOP_MPS = 0.3
VIEW_M = 80.0
CONTEXT_S = 90.0          # stranded: how long before the window a stop may have begun


def read_rows(path, lo, hi, veh_dt=0.04, walk_dt=0.2, ctx_lo=None, ctx_dt=0.5, walk_lo=None):
    """{t: {id: row}} for vehicles every veh_dt and walkers every walk_dt in lo..hi; plus vehicles every ctx_dt from
    ctx_lo (the stranded context) in a second dict."""
    veh, walk, ctx = {}, {}, {}
    nv = nw = nc = None
    walk_lo = lo if walk_lo is None else walk_lo
    lo_all = min(lo, walk_lo, ctx_lo if ctx_lo is not None else lo)
    with open(path, newline="") as f:
        rd = csv.reader(f, delimiter=";")
        head = next(rd)
        ix = {k: i for i, k in enumerate(head)}
        g = lambda r, k: r[ix[k]] if k in ix else ""  # noqa: E731
        cur_t = None
        take_v = take_w = take_c = False
        for r in rd:
            t = float(r[0])
            if t < lo_all:
                continue
            if t > hi:
                break
            if t != cur_t:
                cur_t = t
                take_v = lo <= t and (nv is None or t >= nv - 1e-6)
                take_w = walk_lo <= t and (nw is None or t >= nw - 1e-6)
                take_c = ctx_lo is not None and (nc is None or t >= nc - 1e-6)
                if take_v:
                    nv = t + veh_dt
                if take_w:
                    nw = t + walk_dt
                if take_c:
                    nc = t + ctx_dt
            ty = r[ix["type_id"]]
            isw = ty.startswith("walker.")
            if not ((isw and take_w) or (not isw and (take_v or take_c))):
                continue
            row = {"kind": r[ix["kind"]], "role": r[ix["role"]], "type": ty, "x": float(r[ix["pos_x"]]),
                   "y": float(r[ix["pos_y"]]), "z": float(r[ix["pos_z"]]), "yaw": float(r[ix["rot_yaw"]]),
                   "pitch": float(r[ix["rot_pitch"]] or 0), "vx": float(r[ix["vel_x"]] or 0),
                   "vy": float(r[ix["vel_y"]] or 0), "vz": float(r[ix["vel_z"]] or 0),
                   "tl": g(r, "next_tl_state"), "tld": g(r, "next_tl_dist")}
            row["speed"] = math.hypot(row["vx"], row["vy"])
            key = round(t, 3)
            if isw:
                walk.setdefault(key, {})[r[ix["actor_id"]]] = row
            else:
                if take_v:
                    veh.setdefault(key, {})[r[ix["actor_id"]]] = row
                if take_c:
                    ctx.setdefault(key, {})[r[ix["actor_id"]]] = row
    return veh, walk, ctx


class View:
    def __init__(self, cam_rows, fov, eyes=None):
        self.cam, self.fov = cam_rows, fov
        self.ct = [c[0] for c in cam_rows]
        self.eyes = eyes      # stations: {t: [(x, y)]}

    def at(self, t):
        if not self.cam:
            return None
        i = min(max(0, bisect.bisect_left(self.ct, t)), len(self.cam) - 1)
        return self.cam[i] if abs(self.cam[i][0] - t) < 0.25 else None

    def seen(self, t, x, y, view_m=VIEW_M):
        c = self.at(t)
        if c is not None:
            return clipcheck.in_view(c, x, y, self.fov, view_m=view_m)
        if self.eyes is not None:
            ts = sorted(self.eyes)
            if not ts:
                return False
            i = min(max(0, bisect.bisect_left(ts, t)), len(ts) - 1)
            return any(math.hypot(ex - x, ey - y) <= view_m for ex, ey in self.eyes[ts[i]])
        return False


class Lanes:
    """Offline OpenDRIVE queries (carla.Map): lane type and surface height under a point, crosswalks."""
    ROAD = ("Driving", "Bidirectional", "Biking", "Parking", "Shoulder", "Restricted", "Stop", "Entry", "Exit",
            "OnRamp", "OffRamp")

    def __init__(self, xodr):
        import carla
        self.carla = carla
        self.m = carla.Map(Path(xodr).parent.name or "map", Path(xodr).read_text())
        self.walks = []
        pts = self.m.get_crosswalks()
        cur = []
        for p in pts:
            q = (p.x, p.y, p.z)
            if cur and math.hypot(q[0] - cur[0][0], q[1] - cur[0][1]) < 1e-3 and len(cur) > 2:
                self.walks.append(cur)
                cur = []
            else:
                cur.append(q)
        self.grid = {}
        for i, poly in enumerate(self.walks):
            xs, ys = [p[0] for p in poly], [p[1] for p in poly]
            for gx in range(int((min(xs) - 3) // 10), int((max(xs) + 3) // 10) + 1):
                for gy in range(int((min(ys) - 3) // 10), int((max(ys) + 3) // 10) + 1):
                    self.grid.setdefault((gx, gy), []).append(i)

    def on(self, x, y, z):
        """(lane type name, surface z, lane heading deg, in junction) of the lane under the point (within its
        width, at this level), or None."""
        lt = self.carla.LaneType
        wp = self.m.get_waypoint(self.carla.Location(x, y, z), project_to_road=False, lane_type=lt.Any)
        if wp is None:
            return None
        c = wp.transform.location
        if abs(c.z - z) > LEVEL_M:
            return None
        return str(wp.lane_type), c.z, wp.transform.rotation.yaw, wp.is_junction

    def near_road(self, x, y, z):
        """(surface z, lateral distance beyond the lane's half width) of the nearest lane of any type."""
        lt = self.carla.LaneType
        wp = self.m.get_waypoint(self.carla.Location(x, y, z), project_to_road=True, lane_type=lt.Any)
        if wp is None:
            return None
        c, h = wp.transform.location, math.radians(wp.transform.rotation.yaw)
        lat = abs(-(x - c.x) * math.sin(h) + (y - c.y) * math.cos(h))
        return c.z, max(0.0, lat - 0.5 * wp.lane_width)

    def junction_ahead(self, x, y, z, yaw, dist=35.0):
        lt = self.carla.LaneType
        wp = self.m.get_waypoint(self.carla.Location(x, y, z), project_to_road=True,
                                 lane_type=lt.Driving | lt.Biking)
        if wp is None:
            return False
        if wp.is_junction:
            return True
        d = 0.0
        while d < dist:
            nxt = wp.next(5.0)
            if not nxt:
                return True       # a road end: the edge of the map
            wp = nxt[0]
            d += 5.0
            if wp.is_junction:
                return True
        return False

    def in_crosswalk(self, x, y, pad=CROSSWALK_PAD_M):
        for i in self.grid.get((int(x // 10), int(y // 10)), ()):
            poly = self.walks[i]
            p2 = [(p[0], p[1]) for p in poly]
            if clipcheck.point_in_polygon(x, y, p2):
                return True
            for a, b in zip(p2, p2[1:] + p2[:1]):
                if clipcheck._seg_dist((x, y), a, b) <= pad:
                    return True
        return False


def episodes(items, gap):
    """[(t0, t1, key, payload of the first)] from [(t, key, payload)]."""
    by = {}
    for t, key, pay in sorted(items, key=lambda i: i[0]):
        eps = by.setdefault(key, [])
        if eps and t - eps[-1][1] <= gap:
            eps[-1][1] = t
            eps[-1][3].append(pay)
        else:
            eps.append([t, t, key, [pay]])
    return [e for v in by.values() for e in v]


def crossings_of(trial):
    out = {}
    p = Path(trial) / "crossings.csv"
    if p.exists():
        with open(p, newline="") as f:
            for r in csv.DictReader(f):
                try:
                    out.setdefault(str(r["walker"]), []).append((float(r["t_start"]), float(r["t_end"])))
                except (KeyError, ValueError):
                    pass
    return out


def door_events(trial):
    out = {}
    p = Path(trial) / "events.csv"
    if p.exists():
        with open(p, newline="") as f:
            for r in csv.DictReader(f, delimiter=";"):
                if r["event"] in ("lc_door_out", "lc_door_in", "lc_delivery", "door", "lc_bus", "lc_stop_wait") \
                        and r["actor_id"]:
                    out.setdefault(r["actor_id"], []).append((float(r["timestamp"]), r["event"]))
    return out


def walker_events(trial):
    """{actor id: [(t, event, detail)]} of the events naming a walker (crowd_stuck, crowd_blocked ...)."""
    out = {}
    p = Path(trial) / "events.csv"
    if p.exists():
        with open(p, newline="") as f:
            for r in csv.DictReader(f, delimiter=";"):
                if r["actor_id"]:
                    out.setdefault(r["actor_id"], []).append((float(r["timestamp"]), r["event"], r["detail"][:120]))
    return out


def yield_events(trial):
    """{carla actor id: [t]} of the yielding events (sumo_yields, sumo_creeps: a SUMO vehicle held for walkers)."""
    import re
    out = {}
    p = Path(trial) / "events.csv"
    if p.exists():
        with open(p, newline="") as f:
            for r in csv.DictReader(f, delimiter=";"):
                if r["event"] in ("sumo_yields", "sumo_creeps"):
                    m = re.search(r"\(carla (\d+)\)", r["detail"])
                    if m:
                        out.setdefault(m.group(1), []).append(float(r["timestamp"]))
    return out


def walker_kinds(trial):
    """{actor id: kind} from walker_intents.csv (crowd / crossing; branches peds77, scramble77) and
    {actor id: [(t, state)]} from walker_states.csv (scramble: approach, queue, cross, leave ...)."""
    kinds, states = {}, {}
    p = Path(trial) / "walker_intents.csv"
    if p.exists():
        with open(p, newline="") as f:
            for r in csv.DictReader(f, delimiter=";"):
                kinds.setdefault(r["actor_id"], r.get("kind") or "")
    p = Path(trial) / "walker_states.csv"
    if p.exists():
        with open(p, newline="") as f:
            for r in csv.DictReader(f, delimiter=";"):
                h = states.setdefault(r["actor_id"], [])
                if not h or h[-1][1] != r["state"]:
                    h.append((float(r["t"]), r["state"]))
    return kinds, states


def audit(trial, t0, t1, camera="main", map_dir=None, viewers=(), fov=None):
    trial = Path(trial)
    probs = []

    def add(check, sub, ta, tb, ids, what, in_view, blocking):
        inw = ta <= t1 and tb >= t0
        probs.append({"check": check, "sub": sub, "t": round(ta, 2), "t_end": round(tb, 2), "ids": list(ids),
                      "what": what, "in_window": inw, "in_view": bool(in_view),
                      "blocking": bool(blocking and inw and in_view)})

    # 1. the clip QA
    rep = clipcheck.check_trial(trial, t0, t1, camera=camera, map_dir=map_dir, viewers=viewers, fov=fov)
    for p in rep["problems"]:
        sub = p.get("check")
        what = p.get("what", "")
        if sub == "overlap":
            sub = "walker_in_vehicle" if "inside" in what else ("walker" if what.count("walker") >= 2 else "vehicle")
        elif sub == "conflict":
            sub = " ".join(sorted({k for k in ("bike", "car", "walker", "bus") if k in what})) or "conflict"
        if sub == "walker_dead":
            d = p.get("detail") or {}
            sub, ids = d.get("kind", ""), [i for i in (d.get("walker"), d.get("vehicle")) if i]
        else:
            ids = []
        add("clip:" + p["check"], sub, p["t"], p.get("t_end", p["t"]), ids, what, p.get("in_view", False),
            p.get("blocking", False))
    metrics = {"clipcheck": rep.get("metrics", {})}

    import yaml
    cfg = yaml.safe_load((trial / "config.yaml").read_text()) or {}
    film = cfg.get("film") or {}
    if fov is None:
        cams = ([film["camera"]] if film.get("camera") else []) + list(film.get("cameras") or [])
        c0 = next((c for c in cams if c.get("name", "main") == camera), cams[0] if cams else {})
        fov = float(c0.get("fov", film.get("fov", 90.0)))
    cam_rows = []
    cp = trial / "film" / (camera or "main") / "camera.csv"
    if camera and cp.exists():
        cam_rows = clipcheck.read_camera(cp)

    veh, walk, ctx = read_rows(trial / "frames.csv", t0 - 1.0, t1 + 1.0, ctx_lo=t0 - CONTEXT_S, walk_lo=t0 - 20.0)
    walk_all = walk
    walk = {t: rows for t, rows in walk_all.items() if t >= t0 - 1.0}
    scr = []
    pp = trial / "crossing_phases.csv"
    if pp.exists():
        with open(pp, newline="") as f:
            for r in csv.DictReader(f):
                if r.get("kind") == "scramble":
                    scr.append((float(r["t_start"]), float(r["t_end"])))
    eyes = None
    if not cam_rows:
        eyes = {t: [(r["x"], r["y"]) for r in rows.values() if r["kind"] == "participant" and
                    (not viewers or r["role"] in viewers)] for t, rows in veh.items()}
        for t, rows in walk.items():
            eyes.setdefault(t, []).extend((r["x"], r["y"]) for r in rows.values() if r["kind"] == "participant" and
                                          (not viewers or r["role"] in viewers))
    view = View(cam_rows, fov, eyes)

    # 2. walkers stuck / overlapping (peds77's walkerspace)
    try:
        try:
            from coupledcarla import walkerspace as ws
        except ImportError:
            sys.path.insert(0, str(Path(__file__).resolve().parent))
            import walkerspace as ws          # a copy beside this tool
        samples = ws.read_walkers(trial / "frames.csv", t0 - 1.0, t1 + 1.0)
        intents = ws.read_intents(trial / "walker_intents.csv")
        st = ws.stuck(samples, cam=cam_rows or None, fov=fov, intents=intents)
        m = ws.measure(samples, cam=cam_rows or None, fov=fov)
        nseen = len([r for r in st["stuck_list"] if r[5]])
        for ta, dur, aid, x, y, seen in st["stuck_list"]:
            vis = bool(seen) if cam_rows else view.seen(ta, x, y)
            add("walker_stuck", "", ta, ta + dur, [aid], f"walker {aid} moving under 0.2 m/s while told to walk "
                f"at ({x:.1f}, {y:.1f}) for {dur:.1f} s", vis, dur >= 6.0 or nseen >= 3)
        ov = m.get("view_overlap_episodes", 0) if cam_rows else 0
        for ta, dur, a, b in m["worst_overlaps"]:
            add("walker_overlap", "", ta, ta + dur, [a, b], f"walkers {a} and {b} walk through each other "
                f"({dur:.1f} s)", ov > 0, ov >= 2)
        metrics["walkers"] = {k: m.get(k) for k in ("walker_min", "view_walker_min", "overlap_episodes",
                                                     "view_overlap_episodes", "nn_moving_p05", "slide_share",
                                                     "sudden_turns_per_walker_min", "uturns")}
        metrics["walkers"].update({k: st[k] for k in ("stuck_walkers", "view_stuck_walkers", "stuck_s")})
        metrics["walkers"]["intents_logged"] = intents is not None
    except Exception as err:  # noqa: BLE001
        metrics["walkers"] = {"error": f"{type(err).__name__}: {err}"}

    # 3. the map
    lanes = None
    xodr = Path(map_dir) / "map.xodr" if map_dir else None
    if xodr is not None and xodr.exists():
        try:
            lanes = Lanes(xodr)
        except Exception as err:  # noqa: BLE001
            metrics["lanes_error"] = f"{type(err).__name__}: {err}"
    metrics["crosswalks"] = len(lanes.walks) if lanes else None

    # 4. walkers on the road, walker heights
    cross = crossings_of(trial)
    wkinds, wstates = walker_kinds(trial)
    doors = door_events(trial)
    wev = walker_events(trial)
    if lanes is not None:
        road_items, dz_all, zs = [], {}, []
        in_junction = {}     # t -> walkers on a junction's carriageway (an all-walk phase shows as a crowd there)
        state = {}           # id -> [(t, on road, x, y)]
        for t in sorted(walk_all):
            for aid, r in walk_all[t].items():
                if r["z"] < -50:
                    continue
                on = lanes.on(r["x"], r["y"], r["z"] - 0.9)
                pre_win = t < t0 - 1.0      # before the window: on the road or not (crossings, durations)
                if pre_win:
                    pass
                elif on is not None:
                    dz_all.setdefault(r["type"], []).append(r["z"] - on[1])
                    zs.append((t, aid, r, on[1], on[0]))
                elif not pre_win:
                    nr = lanes.near_road(r["x"], r["y"], r["z"] - 0.9)
                    if nr is not None and nr[1] < 0.3 and abs(r["z"] - nr[0]) < LEVEL_M:
                        dz_all.setdefault(r["type"], []).append(r["z"] - nr[0])
                        zs.append((t, aid, r, nr[0], "near"))
                road = on is not None and on[0] in Lanes.ROAD
                state.setdefault(aid, []).append((t, road, r["x"], r["y"]))
                if road and on[3]:
                    in_junction[round(t, 1)] = in_junction.get(round(t, 1), 0) + 1
                if not road:
                    continue
                if any(a - CROSSING_PAD_S <= t <= b + CROSSING_PAD_S for a, b in cross.get(aid, ())):
                    continue
                if lanes.in_crosswalk(r["x"], r["y"]):
                    continue
                door = any(abs(t - te) <= DOOR_PAD_S for te, _ in doors.get(aid, ()))
                road_items.append((t, aid, (r["x"], r["y"], r["yaw"], r["speed"], on[0], on[2], on[3], door,
                                            r["kind"], r["role"])))
        # all-walk phases seen in the data (crossing_phases.csv logs a phase only once it has ended)
        if in_junction:
            peak = max(in_junction.values())
            logged_end = max((b for a, b in scr), default=None)
            if peak >= 15 and logged_end is not None:      # only where the trial ran an all-walk junction
                act = sorted(t for t, n in in_junction.items() if n >= 0.4 * peak)
                cur, found = None, []
                for t in act:
                    if cur and t - cur[1] <= 3.0:
                        cur[1] = t
                    else:
                        if cur:
                            found.append(tuple(cur))
                        cur = [t, t]
                if cur:
                    found.append(tuple(cur))
                # a new all-walk phase comes a cycle (60 s or more) after the logged one; a crowd on the junction
                # sooner is walkers left on the carriageway, not a phase
                scr.extend((a, b) for a, b in found if a > logged_end + 60.0 and b - a > 3.0)
            metrics["junction_walkers_peak"] = peak
        metrics["all_walk_phases"] = [(round(a, 1), round(b, 1)) for a, b in scr]
        for ta, tb, aid, pays in episodes(road_items, 0.6):
            if tb - ta < WALK_ROAD_S or tb < t0 - 0.5:
                continue
            x0, y0 = pays[0][0], pays[0][1]
            x1, y1 = pays[-1][0], pays[-1][1]
            moved = math.hypot(x1 - x0, y1 - y0)
            lane_h = pays[len(pays) // 2][5]
            mean_speed = sum(p[3] for p in pays) / len(pays)
            # off the road just before and just after, somewhere else: a crossing (marked or not), not a fault
            hs = state.get(aid, [])
            tt = [q[0] for q in hs]
            i0, i1 = bisect.bisect_left(tt, ta) - 1, bisect.bisect_right(tt, tb)
            pre = hs[i0] if 0 <= i0 < len(hs) and ta - hs[i0][0] < 1.0 else None
            post = hs[i1] if 0 <= i1 < len(hs) and hs[i1][0] - tb < 1.0 else None
            crossed = pre is not None and post is not None and not pre[1] and not post[1] and \
                math.hypot(post[2] - pre[2], post[3] - pre[3]) > 3.0
            if moved > 1.0:
                ang = abs((math.degrees(math.atan2(y1 - y0, x1 - x0)) - lane_h + 180.0) % 180.0)
                ang = min(ang, 180.0 - ang)
                sub = "along" if ang < 35.0 else ("across" if ang > 55.0 else "diagonal")
            else:
                sub = "standing" if mean_speed < STOP_MPS else "shuffling"
            in_j = any(p[6] for p in pays)
            ph = [b for a, b in scr if in_j and a - 2 <= ta <= b + 2]
            late = (tb - ph[0]) if ph else None        # on the carriageway this long after the all-walk phase
            in_j_most = sum(1 for p in pays if p[6]) > 0.5 * len(pays)
            if ph and late <= 10.0:
                sub = "crossing"
            elif ph:
                sub = "late_scramble"
            elif crossed and (sub in ("across", "diagonal") or in_j_most or tb - ta < 12.0 and sub == "along"):
                sub = "crossing"
            elif in_j_most and sub in ("along", "across", "diagonal"):
                sub = "junction"      # lane directions mean little in a junction: judged by time on it
            elif ta <= t0 - 0.9 or tb >= t1 + 0.9:
                sub += " (cut by window)" if sub in ("across", "diagonal") else ""
            types = sorted({p[4] for p in pays})
            junction = any(p[6] for p in pays)
            door = any(p[7] for p in pays)
            if door:
                sub += " (door/stop event)"
            blocking = (not door) and (sub.split()[0] in ("along", "standing", "shuffling") and tb - ta >= 3.0 or
                                       sub == "late_scramble" and late > 15.0 or sub == "junction" and tb - ta >= 8.0)
            if late is not None and sub == "late_scramble":
                what_late = f" ({late:.0f} s after the all-walk phase ended)"
            else:
                what_late = ""
            vis = any(view.seen(ta + k * (tb - ta) / 4, p[0], p[1]) for k, p in
                      enumerate([pays[0], pays[len(pays) // 3], pays[2 * len(pays) // 3], pays[-1]]))
            ev = [e for e in wev.get(aid, ()) if ta - 5 <= e[0] <= tb + 5][:2]
            who = pays[0][8] + (f"/{pays[0][9]}" if pays[0][9] else "")
            if aid in wkinds:
                who += f" ({wkinds[aid]}"
                stt = [st for tt_, st in wstates.get(aid, ()) if tt_ <= tb]
                who += (f", {'>'.join(stt[-3:])})" if stt else ")")
            what = (f"{who} {aid} on a {'/'.join(types)} lane{' in a junction' if junction else ''} {sub} "
                    f"for {tb - ta:.1f} s, {moved:.1f} m from ({x0:.1f}, {y0:.1f})" + what_late
                    + (f"; events {ev}" if ev else ""))
            if types == ["Shoulder"]:     # the strip along the kerb (CARLA towns): reported, never blocking
                blocking = False
            add("walker_road", sub.split()[0] + ("/bike-lane" if types == ["Biking"] else "/shoulder" if
                                                 types == ["Shoulder"] else ""), ta, tb, [aid],
                what, vis, blocking)
        if dz_all:
            every = sorted(v for vs in dz_all.values() for v in vs)
            med = every[len(every) // 2]
            meds = {k: sorted(v)[len(v) // 2] for k, v in dz_all.items() if len(v) >= 50}
            metrics["walker_dz"] = {"median": round(med, 2), "p05": round(every[len(every) // 20], 2),
                                    "p95": round(every[19 * len(every) // 20], 2), "n": len(every),
                                    "by_type": {k: round(v, 2) for k, v in sorted(meds.items())}}
            items = []
            for t, aid, r, sz, lt in zs:
                d = r["z"] - sz - meds.get(r["type"], med)
                if d < -BELOW_M:
                    items.append((t, (aid, "below"), (r["x"], r["y"], d, lt)))
                elif d > FLOAT_M:
                    items.append((t, (aid, "floating"), (r["x"], r["y"], d, lt)))
            for ta, tb, key, pays in episodes(items, 0.6):
                if tb - ta < 0.6:
                    continue
                aid, sub = key
                worst = min(pays, key=lambda p: p[2]) if sub == "below" else max(pays, key=lambda p: p[2])
                vis = view.seen(ta, worst[0], worst[1], view_m=40.0)
                add("walker_z", sub, ta, tb, [aid], f"walker {aid} {sub} the lane surface ({worst[3]}) by "
                    f"{abs(worst[2]):.2f} m beyond the usual offset at ({worst[0]:.1f}, {worst[1]:.1f}) for "
                    f"{tb - ta:.1f} s", vis, abs(worst[2]) >= (0.6 if sub == "below" else 1.5))
    # falling (no map needed)
    hist = {}
    for t in sorted(walk):
        for aid, r in walk[t].items():
            hist.setdefault(aid, []).append((t, r["z"], r["x"], r["y"]))
    for aid, h in hist.items():
        j = 0
        for i in range(len(h)):
            while h[i][0] - h[j][0] > 1.0:
                j += 1
            dz = h[j][1] - h[i][1]
            if FALL_M <= dz < 20.0 and h[i][1] > -50:
                add("walker_z", "falling", h[j][0], h[i][0], [aid], f"walker {aid} dropped {dz:.1f} m within "
                    f"{h[i][0] - h[j][0]:.1f} s at ({h[i][2]:.1f}, {h[i][3]:.1f})", view.seen(h[i][0], h[i][2], h[i][3]),
                    True)
                break

    # 5. bouncing bodies
    series = {}
    for t in sorted(veh):
        for aid, r in veh[t].items():
            if r["z"] < -10 or r["kind"] == "participant" and r["type"].startswith("walker."):
                continue
            series.setdefault(aid, []).append((t, r["z"], r["pitch"], r["speed"], r["x"], r["y"], r["kind"],
                                               r["type"]))
    bstat = {}
    for aid, s in series.items():
        if len(s) < 40 or not s[0][7].startswith("vehicle."):
            continue
        n = len(s)
        half = max(1, int(round(0.5 / 0.04)))
        zh, ph = [], []
        for i in range(half, n - half):
            seg = s[i - half:i + half + 1]
            zh.append(s[i][1] - sum(q[1] for q in seg) / len(seg))
            ph.append(s[i][2] - sum(q[2] for q in seg) / len(seg))
        if not zh:
            continue
        win = int(round(1.5 / 0.04))
        worst = (0.0, 0.0, 0, 0)
        for i in range(0, max(1, len(zh) - win), 5):
            zz, pp = zh[i:i + win], ph[i:i + win]
            zpp, ppp = max(zz) - min(zz), max(pp) - min(pp)
            sw = sum(1 for a, b in zip(zz, zz[1:]) if a * b < 0 and abs(a - b) > 0.01)
            if zpp + ppp / 20.0 > worst[0] + worst[1] / 20.0:
                worst = (zpp, ppp, sw, i + half)
        kind = s[0][6]
        bstat.setdefault("bus" if kind == "bus" else kind, []).append(worst[0])
        zpp, ppp, sw, i = worst
        if (zpp >= BOUNCE_Z_M or ppp >= BOUNCE_PITCH_DEG) and sw >= 2 * BOUNCE_CYCLES:
            q = s[i]
            vis = view.seen(q[0], q[4], q[5])
            add("bounce", "bus" if kind == "bus" else kind, q[0] - 0.75, q[0] + 0.75, [aid],
                f"{kind} {aid} ({q[7]}) bobs {zpp:.2f} m / {ppp:.1f} deg peak to peak ({sw // 2} swings in 1.5 s) "
                f"at {q[3]:.1f} m/s", vis, zpp >= 2 * BOUNCE_Z_M or ppp >= 2 * BOUNCE_PITCH_DEG)
    metrics["bounce_z_p95"] = {k: round(sorted(v)[int(0.95 * (len(v) - 1))], 3) for k, v in bstat.items() if v}

    # 6. stranded vehicles
    yields = yield_events(trial)
    ts = sorted(ctx)
    stops = {}
    for t in ts:
        for aid, r in ctx[t].items():
            if r["kind"] in ("participant", "parked") or r["z"] < -10 or not r["type"].startswith("vehicle."):
                continue
            stops.setdefault(aid, []).append((t, r["speed"] < STOP_MPS, r))
    for aid, s in stops.items():
        runs, cur = [], None
        for t, still, r in s:
            if still:
                cur = cur or [t, t, r]
                cur[1] = t
            elif cur:
                runs.append(cur)
                cur = None
        if cur:
            runs.append(cur)
        for ta, tb, r in runs:
            dur = tb - ta
            kind = r["kind"]
            lim = STRANDED_BUS_S if kind == "bus" else STRANDED_S
            if dur < lim or tb < t0:
                continue
            tm = min(max(ta, t0), t1)
            i = min(max(0, bisect.bisect_left(ts, tm)), len(ts) - 1)
            rows = ctx[ts[i]]
            me = rows.get(aid) or r
            h = math.radians(me["yaw"])
            ux, uy = math.cos(h), math.sin(h)
            ahead, walkers = None, 0
            for o, ro in rows.items():
                if o == aid or ro["z"] < -10:
                    continue
                dx, dy = ro["x"] - me["x"], ro["y"] - me["y"]
                fwd, lat = dx * ux + dy * uy, abs(-dx * uy + dy * ux)
                if 0.5 < fwd < QUEUE_M and lat < 2.0 and abs(ro["z"] - me["z"]) < LEVEL_M:
                    if ahead is None or fwd < ahead[1]:
                        ahead = (o, fwd, ro["kind"])
            wi = min(max(0, bisect.bisect_left(sorted(walk), tm)), max(0, len(walk) - 1))
            wrows = walk[sorted(walk)[wi]] if walk else {}
            for o, ro in wrows.items():
                dx, dy = ro["x"] - me["x"], ro["y"] - me["y"]
                fwd, lat = dx * ux + dy * uy, abs(-dx * uy + dy * ux)
                if 0.0 < fwd < HELD_WALKER_M and lat < 2.5 and abs(ro["z"] - me["z"]) < LEVEL_M:
                    walkers += 1
            if ahead is not None:
                continue          # queued: counted at the head of the queue
            junction = lanes.junction_ahead(me["x"], me["y"], me["z"], me["yaw"]) if lanes else None
            try:            # its next light says stop (frames' next_tl_state: SUMO's char; participants and agents)
                light = (me["tl"] or "") in clipcheck.STOP_LIGHT and float(me["tld"]) <= clipcheck.TL_STOP_M
            except (TypeError, ValueError):
                light = False
            near = None           # the nearest road user ahead within 25 m and 30 deg (what it may wait for)
            for o, ro in list(rows.items()) + list(wrows.items()):
                if o == aid or ro["z"] < -10:
                    continue
                dx, dy = ro["x"] - me["x"], ro["y"] - me["y"]
                fwd, lat = dx * ux + dy * uy, -dx * uy + dy * ux
                if 0.5 < fwd < 25.0 and abs(lat) < fwd * 0.58 and (near is None or fwd < near[1]):
                    near = (o, round(fwd, 1), round(lat, 1), ro["kind"], round(ro["speed"], 1))
            ny = [ty for ty in yields.get(aid, ()) if ta - 3 <= ty <= tb]
            if light and dur < STRANDED_ANY_S:
                continue          # waiting at its red (walkers crossing in front of it are right to)
            if ny and ny[-1] >= min(tb, t1) - 15.0:      # still held for walkers late in the stop
                sub = "yielding to walkers"
            elif walkers:
                sub = "held by walkers"
            elif light or junction:
                if dur < STRANDED_ANY_S:
                    continue      # at a light (or the edge of the map)
                sub = "at junction too long"
            else:
                sub = "no reason"
            vis = any(view.seen(t, rr["x"], rr["y"]) for t, still, rr in s if still and t0 <= t <= t1 and
                      ta <= t <= tb)
            add("stranded", sub, ta, tb, [aid], f"{kind} {aid} ({r['type']}) stands {dur:.0f} s at "
                f"({me['x']:.1f}, {me['y']:.1f}), {sub}" + (f" ({walkers} walkers within {HELD_WALKER_M:g} m "
                                                            f"ahead)" if walkers else "")
                + (f"; nearest ahead {near[3]} {near[0]} {near[1]} m ({near[2]:+} m to the side, {near[4]} m/s)"
                   if near else "; nothing ahead within 25 m") + (f"; light {me['tl']}" if me["tl"] else "")
                + (f"; {len(ny)} yield/creep events, last at {ny[-1]:.1f} s" if ny else ""),
                vis, dur >= 20.0)
    ev = {}
    pe = trial / "events.csv"
    if pe.exists():
        with open(pe, newline="") as f:
            for r in csv.DictReader(f, delimiter=";"):
                if r["event"].startswith(("crowd_", "sumo_", "near_miss", "box_", "lc_yield")):
                    k = r["event"] + (" (window)" if t0 <= float(r["timestamp"]) <= t1 else "")
                    ev[k] = ev.get(k, 0) + 1
    metrics["events"] = ev
    order = {True: 0, False: 1}
    probs.sort(key=lambda p: (order[p["blocking"]], not p["in_window"], not p["in_view"], p["t"]))
    counts = {}
    for p in probs:
        if not p["in_window"]:
            continue
        k = p["check"] + (":" + p["sub"] if p["sub"] else "")
        c = counts.setdefault(k, [0, 0, 0])
        c[0 if p["blocking"] else (1 if p["in_view"] else 2)] += 1
    return {"trial": str(trial), "window": [t0, t1], "camera": camera, "map_dir": str(map_dir) if map_dir else None,
            "counts": counts, "problems": probs, "metrics": metrics, "clipcheck_ok": rep.get("ok"),
            "clipcheck_blocking": rep.get("blocking")}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0], epilog=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--trial", required=True)
    ap.add_argument("--clip", help="a clip of clips.yaml: window, camera, viewers from it")
    ap.add_argument("--file", default=str(ROOT / "experiments" / "videos" / "clips.yaml"))
    ap.add_argument("--start", type=float), ap.add_argument("--duration", type=float)
    ap.add_argument("--camera", default="main")
    ap.add_argument("--map-dir")
    ap.add_argument("--json")
    a = ap.parse_args(argv)
    import clip_check
    viewers, camera = (), a.camera or None
    start, dur = a.start, a.duration
    if a.clip:
        import make_videos
        clip = make_videos.find_clip(make_videos.load_clips(a.file), a.clip)
        args = clip_check.clip_args(clip)
        camera, viewers = args.get("camera"), args.get("viewers", ())
        if start is None:
            start = clip_check.film_start(a.trial, clip["start_s"]) if clip["kind"] == "film" \
                else float(clip["start_s"])
        dur = dur or float(clip["duration_s"])
    if start is None:
        ap.error("--start or --clip")
    md = Path(a.map_dir) if a.map_dir else clip_check.map_dir_of(a.trial)
    rep = audit(a.trial, start, start + (dur or 20.0), camera=camera, map_dir=md, viewers=viewers)
    rep["clip"] = a.clip
    if a.json:
        Path(a.json).write_text(json.dumps(rep, indent=1, default=str))
    print(f"{a.clip or a.trial}: window {start:.1f}-{start + (dur or 20):.1f} s")
    dw = rep["metrics"]["clipcheck"].get("dead_walkers") or {}
    print(f"  walkers killed by a vehicle: {dw.get('trial', 0)} in the whole trial, {dw.get('window', 0)} in the window, "
          f"{dw.get('seen', 0)} with the body in the picture")
    for k, (b, v, o) in sorted(rep["counts"].items()):
        print(f"  {k:40s} blocking {b:3d}  in view {v:3d}  off view {o:3d}")
    for p in [p for p in rep["problems"] if p["in_window"]][:12]:
        print(f"  {'BLOCK' if p['blocking'] else ('view ' if p['in_view'] else '     ')} {p['t']:7.2f}-{p['t_end']:7.2f}"
              f" {p['check']}:{p['sub']} {p['what'][:160]}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
