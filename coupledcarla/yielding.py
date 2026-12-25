"""SUMO vehicles brake for the CARLA walkers in their path (participants, scripted walkers, the crowd).

SUMO does not know the walkers (it has no sidewalks or crossings here), so the runner checks every SUMO vehicle near a
walker each few ticks and commands its speed through TraCI. Before (ai.SumoYield) the check read the vehicle's speed
from CARLA, where a SUMO vehicle placed with physics off reads 0 m/s: its look-ahead was always the 6 m of a standing
car, and a car at 50 km/h, told to stop 6 m before a pedestrian with SUMO's 4.5 m/s^2, hit the pedestrian (the Tokyo
clip). Now:

- poses and speeds come from SUMO (the bridge's poses), walkers' positions and velocities from CARLA;
- the vehicle's path is an arc at its current turn rate, or below SLOW_PATH_MPS its SUMO lanes ahead (a standing
  vehicle's arc is a straight line: a bus halfway along a curved path through Shibuya's junction "saw" the crowd
  waiting on the kerb 15 m straight ahead and stood there for 200 s, 2026-12-01); a walker conflicts when it stands in the path's corridor
  (half the vehicle's width + CORRIDOR_M) within the look-ahead, or will be there when the vehicle arrives (walker
  moving at its velocity, up to PREDICT_S ahead; the velocity smoothed over VELOCITY_S, so that walkers stepping
  aside for each other on the pavement are not taken for walkers stepping out: walker_velocity);
- the vehicle brakes to stop STOP_GAP_M before the walker: at the deceleration that needs, at least COMFORT and,
  if that is more than the vehicle's planned deceleration, as hard as needed up to its emergency deceleration
  (SUMO's speed mode then lets it brake harder than decel; logged as sumo_emergency_stop);
- a slow or standing vehicle whose walker is further than STOP_GAP_M + CREEP_ROOM_M ahead edges up at walking pace
  (creep_speed) instead of standing, as drivers roll through the last walkers of a crossing;
- it waits until its path has been clear for CLEAR_S (a walker leaving the look-ahead for a moment did not start
  it again: the stop/go flicker of README's lessons) and then drives on;
- with the carriageway known (SumoYield.on_carriageway: map.xodr's), only walkers on it, or on it within ONTO_S at
  their velocity, count, and the corridor beyond the vehicle's own sweep ends at its edge: a walker on the pavement,
  walking along it or standing at the kerb, holds no car unless the vehicle itself would pass over it (2026-12-13
  twin_shibuya: the taxi's corridor reached 0.6-0.9 m onto the pavement beside its kerb lane, and people walking along
  the kerb held it through its whole green).
"""
import math

import traci

CORRIDOR_M = 0.9       # beyond the vehicle's half width, each side
BODY_M = 0.3           # ... of which this much (its own sweep) counts off the carriageway too (first_conflict)
STOP_GAP_M = 2.5       # stop this far before the walker
COMFORT = 2.0          # m/s^2: the gentlest deceleration used for a walker ahead
EMERGENCY = 8.0        # m/s^2: the hardest (cars; SUMO's own emergencyDecel caps it per type)
PREDICT_S = 4.0        # how far ahead a walker's motion is extrapolated
CLEAR_S = 1.0          # the path must be clear this long before the vehicle drives on
NEAR_M = 70.0          # vehicles farther than this from every walker are not checked
SLOW_PATH_MPS = 2.0    # a vehicle slower than this checks along its SUMO lanes ahead instead of an arc
STANDOFF_S = 5.0       # a vehicle standing this long for walkers in its path asks them out of it (keepout)
STANDOFF_LOG_S = 20.0  # ... and one standing this long is logged with who holds it (sumo_standoff)
CREEP_MPS = 1.5        # a vehicle held for walkers further ahead than STOP_GAP_M + CREEP_ROOM_M edges up at this ...
PARTICIPANT_PREFIX = "ego_"   # SUMO ids of the participants' cars (sumodriver.SumoDriver.attach: ego_<role>)
CREEP_ROOM_M = 1.5     # ... (drivers roll forward through the last walkers of a crossing; a dead stop 10 m short
                       # left the walkers and the vehicle waiting for each other, 2026-12-03)
MOVING_WALKER = 0.5    # m/s: a walker slower than this is where it is (no extrapolation: a waiting crowd shuffles)
ONTO_S = 1.0           # a walker off the carriageway that will not be on it within this long at its velocity is in
                       # no car's way, moving or standing (SumoYield.on_carriageway; 2026-12-13 twin_shibuya: the taxi,
                       # released on its green, stood to the clip's end for the crowd on the kerb beside its turn)
ONROAD_CELL_M = 0.2    # on_road() answers per cell this wide
VELOCITY_S = 1.0       # a walker's velocity is extrapolated smoothed over this long (walker_velocity; 2026-12-12
                       # twin_shibuya: two pairs passing on the pavement sidestepped at 1.3 m/s towards the road, the
                       # taxi beside them predicted them in its lane 4 s on and stood 8 s for them)


def walker_velocity(prev, v, dt, tau=VELOCITY_S):
    """A walker's velocity smoothed (exponentially over tau s) from prev (or None) and this step's v, both (vx, vy):
    a sidestep of half a second towards the road moves it a third of the way; a walker heading out keeps it."""
    if prev is None:
        return v
    k = min(1.0, dt / tau)
    return prev[0] + (v[0] - prev[0]) * k, prev[1] + (v[1] - prev[1]) * k


def look_ahead(speed, decel=COMFORT):
    """Metres ahead of the front a vehicle at speed checks: 1 s of reaction plus a stop at decel, plus 8 m."""
    return 8.0 + speed * 1.0 + speed * speed / (2.0 * decel)


def path_points(x, y, yaw_deg, yaw_rate_deg, speed, front, length, step=1.0):
    """[(s, px, py)]: points along the vehicle's path from its front bumper (s = 0) to `length` m, on an arc at its
    current turn rate (straight when standing)."""
    pts = []
    yaw = math.radians(yaw_deg)
    k = math.radians(yaw_rate_deg) / speed if speed > 1.0 else 0.0      # curvature 1/m
    k = max(-0.2, min(0.2, k))                                          # no tighter than a 5 m radius
    px, py = x + front * math.cos(yaw), y + front * math.sin(yaw)
    s = 0.0
    while s <= length + 1e-9:
        pts.append((s, px, py))
        px += step * math.cos(yaw)
        py += step * math.sin(yaw)
        yaw += k * step
        s += step
    return pts


def along(polylines, pos, length, step=1.0):
    """[(s, x, y)]: points every step m along consecutive polylines [[(x, y), ...], ...] from pos m along the first
    (s = 0 there) for length m."""
    pts, target, walked = [], 0.0, -max(0.0, pos)      # walked: s at the current segment's start
    for line in polylines:
        for (ax, ay), (bx, by) in zip(line, line[1:]):
            seg = math.hypot(bx - ax, by - ay)
            if seg < 1e-9:
                continue
            while target <= walked + seg + 1e-9:
                f = (target - walked) / seg
                pts.append((round(target, 6), ax + f * (bx - ax), ay + f * (by - ay)))
                target += step
                if target > length + 1e-9:
                    return pts
            walked += seg
    return pts


FIT_MAX_M = 2.5        # a lane path whose start lies farther than this from the vehicle's front is left as it is


def fit_path(path, x, y, yaw_deg, half_length):
    """path ([(s, x, y)] along the lane's centre line from the front bumper) moved to start at the vehicle's own front
    bumper: SUMO's sublane model keeps a bike to its lane's right, 0.9 m off the centre line on Shibuya's 3.25 m
    junction lane :1465_10_0, so a walker queued at the corner 0.4 m from the bike's own line was 1.5 m from that
    centre line, out of its sweep, and the bike rode into it and stood there 9 s (crowd78 twin_shibuya 2026-12-15)."""
    fx = x + half_length * math.cos(math.radians(yaw_deg))
    fy = y + half_length * math.sin(math.radians(yaw_deg))
    dx, dy = fx - path[0][1], fy - path[0][2]
    if dx * dx + dy * dy > FIT_MAX_M * FIT_MAX_M or dx * dx + dy * dy < 1e-6:
        return path
    return [(s, px + dx, py + dy) for s, px, py in path]


def first_conflict(pose, yaw_rate_deg, walkers, path=None, on_road=None):
    """Distance (m, from the front bumper) to the first walker in the vehicle's path, or None.

    pose: (x, y, yaw_deg, speed, half_length, half_width) in CARLA coordinates; walkers: [(x, y, vx, vy)];
    path: [(s, x, y)] from the front bumper (its lanes ahead, along()), else an arc at the turn rate.
    on_road: (x, y) -> whether on the carriageway, or None: the corridor beyond the vehicle's own sweep (half its
    width + BODY_M) ends at the carriageway's edge, and only walkers on it or stepping onto it within ONTO_S are
    extrapolated (their way across the corridor counts wherever it ends). A walker in the vehicle's own sweep counts
    wherever it stands: a car cutting a corner passes over the kerb (2026-12-13 twin_shibuya: a car turning at the
    north-west corner drove into a walker standing 0.4 m off the carriageway).
    """
    x, y, yaw, speed, hl, hw = pose
    reach = look_ahead(speed)
    near = [w for w in walkers if (w[0] - x) ** 2 + (w[1] - y) ** 2 <= (reach + hl + 6.0) ** 2]
    if not near:
        return None
    half, body = hw + CORRIDOR_M, hw + BODY_M
    if on_road is not None:      # (x, y, vx, vy, on the carriageway, on it or stepping onto it within ONTO_S)
        near = [(wx, wy, vx, vy, r, r or on_road(wx + vx * ONTO_S, wy + vy * ONTO_S))
                for wx, wy, vx, vy in near for r in (on_road(wx, wy),)]
    else:
        near = [(wx, wy, vx, vy, True, True) for wx, wy, vx, vy in near]
    pts = [p for p in path if p[0] <= reach + 1e-9] if path else path_points(x, y, yaw, yaw_rate_deg, speed, hl, reach)
    for s, px, py in pts:
        t = s / max(speed, 1.0)
        for wx, wy, vx, vy, on, onto in near:
            d2 = (wx - px) ** 2 + (wy - py) ** 2
            if d2 <= body * body or on and d2 <= (half - 0.3) ** 2:
                return s                                                  # in the corridor now
            if not onto:
                continue                                                  # on the pavement, not stepping off it
            tp = min(t, PREDICT_S)
            qx, qy = wx + vx * tp, wy + vy * tp
            if (qx - px) ** 2 + (qy - py) ** 2 <= half * half and math.hypot(vx, vy) > MOVING_WALKER:
                return s                                                  # there when the vehicle arrives
    return None


GRID_M = 20.0


def unplaced(loc):
    """A walker CARLA reports at exactly the world origin (0, 0, 0): spawned, but its transform never took (2026-12-01,
    Shibuya: a bus-stop waiter of the living city stood there all trial). On a twin the origin is the map's centre
    (Shibuya: inside the scramble box, under the road), so it held the cars driving over it for minutes."""
    return abs(loc.x) < 1e-3 and abs(loc.y) < 1e-3 and abs(getattr(loc, "z", 1.0)) < 1e-3


def near_walkers(grid, x, y, reach):
    """The walkers of grid {(cell x, cell y): [(x, y, vx, vy)]} (GRID_M cells) within reach m of (x, y)."""
    r2, n = reach * reach, int(reach // GRID_M) + 1
    gx, gy = int(x // GRID_M), int(y // GRID_M)
    return [w for dx in range(-n, n + 1) for dy in range(-n, n + 1) for w in grid.get((gx + dx, gy + dy), ())
            if (w[0] - x) ** 2 + (w[1] - y) ** 2 <= r2]


def creep_speed(speed, dist):
    """The speed a slow or standing vehicle may edge up at towards a walker dist m ahead of its front (stopping
    STOP_GAP_M short of it at COMFORT), or None when the walker is too close for that (it stays)."""
    room = dist - STOP_GAP_M
    if speed > CREEP_MPS + 0.5 or room <= CREEP_ROOM_M:
        return None
    return min(CREEP_MPS, math.sqrt(2.0 * COMFORT * (room - CREEP_ROOM_M)))


def braking(speed, dist, decel=3.4, emergency=EMERGENCY):
    """(deceleration to use m/s^2, emergency?) to stop STOP_GAP_M before a walker dist m ahead of the front, or
    (0, False) when it can wait: further than a comfortable stop needs."""
    room = dist - STOP_GAP_M
    if speed < 0.1:
        return COMFORT, False                     # standing: stay
    if room <= 0.05:
        return emergency, True
    need = speed * speed / (2.0 * room)
    if need < 0.6 * COMFORT:
        return 0.0, False
    a = max(COMFORT, need)
    return min(a, emergency), a > decel


LIGHT_HOLD_M = 30.0   # a vehicle whose next light, this near, is red or amber waits for it: the walkers in its path
                      # are asked out of it only when it turns green (its standoff clock runs meanwhile)


def held_by_light(traci, sid, reach=LIGHT_HOLD_M):
    """Whether SUMO vehicle sid stands for a red or amber light within reach: then the walkers in its path are not
    asked out of it yet (keepout). The ego at Shibuya's red, 6 m before the line, sent the
    corner's waiting crowd stepping out of its path into each other for 13 s (crowd78 twin_shibuya 2026-12-16)."""
    try:
        for tl in traci.vehicle.getNextTLS(sid)[:1]:
            return float(tl[2]) <= reach and str(tl[3]) in "rRyYu"
    except Exception:  # noqa: BLE001 - TraCI's error, or a stand-in without lights
        return False
    return False


class SumoYield:
    """Runner hook: step(sync, world, walkers) every tick; events [(name, detail)] for the log."""

    def __init__(self, every=2):
        self.every, self._tick = every, 0
        self.held = {}             # sumo id -> time the path was last blocked
        self.creeping = set()      # sumo ids edging up to walkers (creep_speed)
        self.keep = set()          # sumo ids another hook holds (boxguard.py): never released here
        self.hard = set()          # sumo ids with the max-decel check off (speed mode 27)
        self.events = []
        self.t = 0.0
        self._yaw = {}
        self._paths = {}           # sumo id -> ((lane, position), path along its lanes): a standing vehicle's stays
        self._block = {}           # sumo id -> (since, path points, half width): standing for walkers in its path
        self._block_cid = {}       # sumo id -> its CARLA id (waiting())
        self._at_light = set()     # sumo ids among them held by a red or amber light now (held_by_light): not asked out
        self._told = set()         # sumo ids whose stand has been logged (sumo_standoff)
        self._wvel = {}            # walker id -> its smoothed velocity (walker_velocity)
        self._onroad = {}          # (x, y) in ONROAD_CELL_M cells -> on the carriageway there (on_road())
        self.on_carriageway = None   # (x, y) CARLA -> whether on a carriageway (run.py: map.xodr's); None: everywhere

    def on_road(self, x, y):
        """Whether CARLA (x, y) lies on the carriageway (on_carriageway, remembered per ONROAD_CELL_M cell; no answer:
        on it)."""
        key = (int(math.floor(x / ONROAD_CELL_M)), int(math.floor(y / ONROAD_CELL_M)))
        hit = self._onroad.get(key)
        if hit is None:
            if len(self._onroad) > 400000:
                self._onroad.clear()
            c = ONROAD_CELL_M
            try:
                hit = bool(self.on_carriageway((key[0] + 0.5) * c, (key[1] + 0.5) * c))
            except Exception:  # noqa: BLE001 - no answer: counted as on the road
                hit = True
            self._onroad[key] = hit
        return hit

    def step(self, sync, world, walkers, dt=0.02):
        self._tick += 1
        self.t += dt
        if self._tick % self.every:
            return
        wl, wvel = [], {}
        on_road = self.on_road if self.on_carriageway is not None else None
        for w in walkers:
            try:
                loc, vel = w.get_location(), w.get_velocity()
            except RuntimeError:
                continue
            if unplaced(loc):
                continue
            key = getattr(w, "id", None)
            vx, vy = vel.x, vel.y
            if key is not None:
                vx, vy = wvel[key] = walker_velocity(self._wvel.get(key), (vx, vy), dt * self.every)
            wl.append((loc.x, loc.y, vx, vy))
        self._wvel = wvel
        poses = getattr(sync, "poses", {})
        grid = {}                  # walkers by 20 m cell: a crowd of hundreds (scramble.py) checked only near a car
        for w in wl:
            grid.setdefault((int(w[0] // GRID_M), int(w[1] // GRID_M)), []).append(w)
        ids = {cid: sid for sid, cid in sync.sumo2carla_ids.items()}
        for sid in [s for s in self.held if s not in sync.sumo2carla_ids]:   # gone from CARLA (or SUMO)
            self._release(sid)
        for cid, pose in poses.items():
            sid = ids.get(cid)
            if sid is None:
                continue
            x, y, yaw, speed = pose[:4]
            prev = self._yaw.get(cid, yaw)
            self._yaw[cid] = yaw
            rate = ((yaw - prev + 180.0) % 360.0 - 180.0) / (dt * self.every)
            near = near_walkers(grid, x, y, NEAR_M)
            if not near:
                if sid in self.held:
                    self._release(sid)
                continue
            path = self._lane_path(sid, look_ahead(speed)) if speed < SLOW_PATH_MPS else None
            if path:
                path = fit_path(path, x, y, yaw, pose[4])
            d = first_conflict(pose, rate, near, path, on_road)
            if d is not None and (speed < 0.1 or sid in self.held):
                # held (creeping, slowing) counts as standing: a truck edging up and stopping by turns restarted
                # the clock each time, so the walkers in its path were never asked out of it and it took 48 s
                # through Shibuya's junction, into the walk (2026-12-03)
                pts = path or path_points(x, y, yaw, rate, speed, pose[4], look_ahead(speed))
                since = self._block.get(sid, (self.t,))[0]
                self._block[sid] = (since, pts, pose[5] + CORRIDOR_M)
                self._block_cid[sid] = cid
                # at its red the clock runs (the walkers are asked out the moment it turns green: a clock started
                # then left the ego standing through the whole cut), but nobody is asked out yet (held_by_light)
                if held_by_light(traci, sid):
                    self._at_light.add(sid)
                else:
                    self._at_light.discard(sid)
                if self.t - since >= STANDOFF_LOG_S and sid not in self._told:
                    self._told.add(sid)            # once per stand: who holds it, and whether it is asked out
                    self.events.append(("sumo_standoff", self._standoff_note(sid, cid, since, d, pts, near)))
            else:
                self._block.pop(sid, None)
                self._at_light.discard(sid)
                self._told.discard(sid)
            if d is None:
                if sid in self.held:
                    if self.t - self.held[sid] >= CLEAR_S:
                        self._release(sid)
                    else:       # not clear for long enough: keep slowing (a SUMO speed command stays until changed)
                        self._command(sid, speed, COMFORT, dt * self.every)
                continue
            creep = creep_speed(speed, d) if sid not in self.keep else None
            if creep is not None and creep > 0.2:
                try:                     # roll up to the walkers, as drivers do (creep_speed)
                    if sid not in self.creeping:
                        self.events.append(("sumo_creeps", f"{sid} (carla {cid}) walker {d:.1f} m"))
                        self.creeping.add(sid)
                    traci.vehicle.setSpeed(sid, creep)
                    self.held[sid] = self.t
                except traci.TraCIException:
                    self.held.pop(sid, None)
                continue
            self.creeping.discard(sid)
            a, emergency = braking(speed, d)
            if a <= 0.0 and sid not in self.held:
                continue
            a = a or COMFORT
            try:
                if sid not in self.held:
                    self.events.append(("sumo_yields", f"{sid} (carla {cid}) {speed:.1f} m/s, walker {d:.1f} m"))
                if emergency and sid not in self.hard:
                    traci.vehicle.setSpeedMode(sid, 27)          # may brake harder than its decel
                    self.hard.add(sid)
                    self.events.append(("sumo_emergency_stop", f"{sid} {a:.1f} m/s^2, walker {d:.1f} m"))
                self._command(sid, speed, a, dt * self.every)
                self.held[sid] = self.t
            except traci.TraCIException:
                self.held.pop(sid, None)
        self._yaw = {c: v for c, v in self._yaw.items() if c in poses}
        if len(self._paths) > 2 * len(poses) + 50:
            live = set(sync.sumo2carla_ids)
            self._paths = {k: v for k, v in self._paths.items() if k in live}

    def _lane_path(self, sid, length):
        """[(s, x, y)] (CARLA) from the vehicle's front along its SUMO lanes ahead (its lane, the lanes of its next
        links) for length m, or None (along())."""
        try:
            lane = traci.vehicle.getLaneID(sid)
            pos = traci.vehicle.getLanePosition(sid)
            key = (lane, round(pos, 1))
            hit = self._paths.get(sid)
            if hit is not None and hit[0] == key:
                return hit[1]
            lanes = [lane]
            if lane.startswith(":"):                 # an internal lane leads to one lane
                links = traci.lane.getLinks(lane)
                if links:
                    lanes.append(links[0][0])
            for lk in traci.vehicle.getNextLinks(sid):
                # (lane, hasPrio, isOpen, hasFoe, approachedInternal, ...): the junction's internal lane, then the
                # lane after it (lk[1] was read as the internal lane: SUMO was asked for lane 'True' and the path
                # fell back to the straight arc, 1,174 TraCI errors in a 250 s Shibuya drive, 2026-12-02)
                for ln in ((lk[4] if len(lk) > 4 else None), lk[0]):
                    if isinstance(ln, str) and ln and ln not in lanes:
                        lanes.append(ln)
                if len(lanes) > 6:
                    break
            shapes, total = [], -pos
            for ln in lanes:
                shapes.append(traci.lane.getShape(ln))
                total += traci.lane.getLength(ln)
                if total >= length:
                    break
        except Exception:  # noqa: BLE001 - lanes not readable (gone, a TraCI without them): the arc
            return None
        from .bridge.sumo_integration.bridge_helper import BridgeHelper
        off = BridgeHelper.offset
        path = along([[(x - off[0], -(y - off[1])) for x, y in sh] for sh in shapes], pos, length) or None
        self._paths[sid] = (key, path)
        return path

    def _command(self, sid, speed, decel, period):
        """Slows from speed at decel over the period until the next check (slowDown spreads it over the steps; a
        setSpeed would take the whole drop in the first step: 16 m/s^2 for 8 every two ticks); standing: holds.
        From SUMO's own speed when lower: a participant's CARLA car drives a smoothed copy of its SUMO car
        (sumodriver.py) and lags it, so a target below the CARLA speed lay above SUMO's and the car hardly slowed
        (crowd79 twin_shibuya 2026-12-17: the ego at 21 km/h slowed 0.25 m/s^2 for two walkers standing in its path
        and drove into them at 14 km/h). Participants only (sumodriver's ids, ego_<role>): SUMO's own cars, whose
        CARLA copies follow them, braked on a stricter target each check; a van emergency-stopped inside Shibuya's
        box at the walk and stood there through it (crowd78 c86 2026-12-17)."""
        try:
            if str(sid).startswith(PARTICIPANT_PREFIX):
                try:
                    speed = min(speed, float(traci.vehicle.getSpeed(sid)))
                except (traci.TraCIException, AttributeError, TypeError, ValueError):
                    pass
            target = max(0.0, speed - decel * period)
            if speed < 0.1 or target <= 0.0:
                traci.vehicle.setSpeed(sid, 0.0)
            else:
                traci.vehicle.slowDown(sid, target, period)
        except traci.TraCIException:
            self.held.pop(sid, None)

    def _release(self, sid):
        try:
            if sid not in self.keep:
                traci.vehicle.setSpeed(sid, -1)
            if sid in self.hard:
                traci.vehicle.setSpeedMode(sid, 31)
        except traci.TraCIException:
            pass
        self.held.pop(sid, None)
        self.hard.discard(sid)
        self.creeping.discard(sid)
        self._block.pop(sid, None)
        self._at_light.discard(sid)
        self._told.discard(sid)

    def _standoff_note(self, sid, cid, since, d, pts, near):
        """The sumo_standoff event's text: how long the vehicle has stood, the walker nearest its path where it is
        held (d m ahead), whether it is held by its light (then nobody is asked out) and its lane."""
        px, py = min(pts, key=lambda q: abs(q[0] - d))[1:] if pts else (0.0, 0.0)
        w = min(near, key=lambda q: (q[0] - px) ** 2 + (q[1] - py) ** 2) if near else None
        try:
            lane = traci.vehicle.getLaneID(sid)
        except Exception:  # noqa: BLE001 - only a note
            lane = "?"
        who = f"walker at {w[0]:.1f}, {w[1]:.1f} ({math.hypot(w[0] - px, w[1] - py):.1f} m off its path)" \
            if w is not None else "no walker"
        return (f"{sid} (carla {cid}) on {lane} stood {self.t - since:.0f} s for {who} {d:.1f} m ahead; "
                f"at its light: {sid in self._at_light}")

    def waiting(self):
        """CARLA ids of the vehicles that have stood STANDOFF_S or longer for walkers in their path (keepout): the
        crossings' crowd goes round their rear (scramble.car_discs)."""
        return {self._block_cid[sid] for sid, (since, _p, _h) in self._block.items()
                if self.t - since >= STANDOFF_S and sid in self._block_cid and sid not in self._at_light
                and sid not in self.keep}

    def keepout(self):
        """[(path points [(s, x, y)], half width)] ahead of the vehicles that have stood STANDOFF_S or longer for walkers
        in their path: the crossings' crowd steps out of them (scramble.keep_out_step). Walkers waiting at a kerb
        that SUMO's path across a junction cuts held a bus for 200 s at Shibuya, waiting while it waited for them
        (2026-12-01). Each zone is as wide as what holds the vehicle (first_conflict): half its width + CORRIDOR_M -
        0.3 on the carriageway, + BODY_M off it, with on_road (or None: everywhere on it) to tell which: the corner's
        waiting crowd 1.7-1.9 m off a crossbike's line through the junction was sent stepping into itself for 10 s
        while one walker 0.8 m off it held the bike (crowd79 twin_shibuya 2026-12-17). A vehicle another hook holds
        (keep: boxguard's) asks nobody out: it would not drive (a car held on Shibuya's west crossing sent a walker to
        and fro behind it for 17 s, 2026-12-25)."""
        on = self.on_road if self.on_carriageway is not None else None
        return [(pts, half - 0.3, half - CORRIDOR_M + BODY_M, on) for sid, (since, pts, half) in self._block.items()
                if self.t - since >= STANDOFF_S and sid not in self._at_light and sid not in self.keep]
