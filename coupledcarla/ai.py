"""AI participants (coupled-sim's AI cars and AI pedestrians), eHMI drawing, and pedestrian yielding in SUMO.

ScriptedCar   follows a route through lat/lon points (planned on the lanes with SafeGlobalRoutePlanner) with
              CARLA's BasicAgent, at a speed profile set by triggers along the route, like coupled-sim's
              SpeedSettings on waypoints: speed_kmh, accel (m/s2), yield_s (stop and wait), blinker, ehmi.
              It stops for SUMO red/yellow lights and, with yield_to_pedestrians, for pedestrians in its path
              (human or AI). It can carry an eHMI, set by its triggers, by an AV-passenger station, or `auto`
              (yielding while it brakes for a pedestrian, driving otherwise).
ScriptedWalker walks a path of lat/lon points with CARLA WalkerControl (no navigation mesh needed): start_s,
              speed, loop. The same path follower drives a pedestrian station's bot.
draw_ehmi()   the eHMI as a light bar across the front of the car and a text above it, from world.debug, so it
              shows in every station's camera.
SumoYield     makes SUMO vehicles stop for pedestrians in their path (SUMO itself only yields to persons on
              crossings, and CARLA pedestrians are not in SUMO).
"""
import math
import random
import time
import zlib

import carla
import traci

from . import compat, look
from .geo import ground
# A stroke font (polylines on a 4 x 6 grid): CARLA draws debug *text* only in the spectator view, not in camera
# sensors, so eHMI text is drawn with debug *lines*, which every station's camera sees.
from .strokefont import GLYPHS

DEFAULT_EHMI = {
    "off": {"text": "", "color": [0, 0, 0]},
    "driving": {"text": "DRIVING", "color": [255, 170, 0]},
    "yielding": {"text": "I'M STOPPING", "color": [0, 190, 255]},
    "go": {"text": "GO AHEAD", "color": [0, 230, 120]},
    "making_way": {"text": "MAKING WAY", "color": [90, 140, 255]},     # for an emergency vehicle (make_way: true)
}


def _rel(tf, loc):
    """(forward, right) of loc in the frame of transform tf."""
    yaw = math.radians(tf.rotation.yaw)
    dx, dy = loc.x - tf.location.x, loc.y - tf.location.y
    return dx * math.cos(yaw) + dy * math.sin(yaw), -dx * math.sin(yaw) + dy * math.cos(yaw)


def stroke_text(debug, centre, along, up, text, height, colour, life, thickness=0.03):
    """Draws text with lines, centred on `centre`, letters advancing along `along` (unit vectors)."""
    unit = height / 6.0
    advance = 5.5 * unit
    width = advance * len(text) - 1.5 * unit
    origin = centre - along * (width / 2) - up * (height / 2)
    for i, ch in enumerate(text.upper()):
        base = origin + along * (i * advance)
        for stroke in GLYPHS.get(ch, []):
            pts = [base + along * (x * unit) + up * (y * unit) for x, y in stroke]
            for a, b in zip(pts, pts[1:]):
                debug.draw_line(a, b, thickness=thickness, color=colour, life_time=life)


SLOTS = ("front", "rear", "roof", "road", "eyes")


def _facing(d):
    """Letters advance to the right of a reader looking along d (CARLA's yaw turns clockwise seen from above)."""
    return carla.Location(-d.y, d.x, 0.0)


def draw_ehmi(debug, vehicle, state, states, life, slots=("front",), look_at=None, text_slots=None):
    """Draws the eHMI of `vehicle` in its current state on the chosen slots:

    front  light bar across the front, the state's text above it (read by someone in front of the car)
    rear   the same on the back (read by a cyclist or driver behind)
    roof   a light ring round the roof and the text on all four sides of it (read from anywhere)
    road   the text projected on the road 3 m ahead, readable from in front
    eyes   two eyes on the front whose pupils follow `look_at` (a location: the nearest pedestrian), coloured
           by the state: the "eyes on a car" concept for eye contact with an automated vehicle

    text_slots: the slots whose text is drawn (None: all); the others draw their light bars only (an occupied car's
    front and roof text is drawn by the stations instead, ehmi_inside.py).
    """
    spec = states.get(state) or {}
    rgb = spec.get("color", [0, 0, 0])
    if not state or state == "off" or rgb == [0, 0, 0]:
        return
    tf = vehicle.get_transform()
    ext = vehicle.bounding_box.extent
    fwd, right = tf.get_forward_vector(), tf.get_right_vector()
    fwd, right = carla.Location(fwd.x, fwd.y, 0.0), carla.Location(right.x, right.y, 0.0)
    up = carla.Location(z=1.0)
    # CARLA 0.9.16 saturates debug colours from a channel value of 3 (look.debug_colour): mapped, the bar stays
    # its colour without a bloom halo and the text a step dimmer
    colour = carla.Color(*look.debug_colour(rgb))
    dim = carla.Color(*look.debug_colour([int(c * 0.55) for c in rgb]))
    text = spec.get("text", "")

    def bar(a, b, thick=0.12):
        debug.draw_line(a, b, thickness=thick, color=colour, life_time=life)

    for slot in slots:
        if slot in ("front", "rear"):
            d = fwd if slot == "front" else fwd * -1.0
            c = tf.location + d * (ext.x + 0.06) + carla.Location(z=ext.z * 1.05)
            bar(c - right * (ext.y * 0.8), c + right * (ext.y * 0.8))
            if text and (text_slots is None or slot in text_slots):
                stroke_text(debug, c + up * 0.42 - d * 0.05, _facing(d * -1.0), up, text, height=0.32,
                            colour=dim, life=life, thickness=0.035)
        elif slot == "roof":
            z = carla.Location(z=2 * ext.z + 0.08)
            corners = [tf.location + fwd * (sx * ext.x * 0.45) + right * (sy * ext.y * 0.85) + z
                       for sx, sy in ((1, 1), (1, -1), (-1, -1), (-1, 1))]
            for a, b in zip(corners, corners[1:] + corners[:1]):
                bar(a, b, 0.08)
            if text and (text_slots is None or slot in text_slots):
                for d, half in ((fwd, ext.x * 0.45), (fwd * -1.0, ext.x * 0.45),
                                (right, ext.y * 0.85), (right * -1.0, ext.y * 0.85)):
                    stroke_text(debug, tf.location + z + up * 0.22 + d * (half + 0.02), _facing(d * -1.0), up,
                                text, height=0.22, colour=dim, life=life, thickness=0.03)
        elif slot == "road" and text:
            c = tf.location + fwd * (ext.x + 3.0) + carla.Location(z=0.06)    # a vehicle's origin is at road level
            # read by someone in front looking back along -fwd: the top of the letters is towards the car
            stroke_text(debug, c, _facing(fwd * -1.0), fwd * -1.0, text, height=0.55, colour=dim, life=life,
                        thickness=0.035)
        elif slot == "eyes":
            c = tf.location + fwd * (ext.x + 0.05) + carla.Location(z=ext.z * 1.0)
            target = None
            if look_at is not None:
                target = carla.Location(look_at.x - c.x, look_at.y - c.y, look_at.z - c.z)
                n = math.sqrt(target.x ** 2 + target.y ** 2 + target.z ** 2)
                target = target * (1.0 / n) if n > 1e-6 else None
            for side in (-1, 1):
                eye = c + right * (side * ext.y * 0.45)
                r = 0.16
                pts = [eye + right * (r * math.cos(a)) + up * (r * math.sin(a))
                       for a in (2 * math.pi * k / 16 for k in range(17))]
                for a, b in zip(pts, pts[1:]):
                    bar(a, b, 0.04)
                # pupil: shifted inside the eye towards the target (or straight ahead)
                dx = (target.x * right.x + target.y * right.y) if target else 0.0
                dz = target.z if target else 0.0
                pupil = eye + right * (0.08 * dx) + up * (0.08 * dz) + fwd * 0.02
                debug.draw_point(pupil, size=0.09, color=carla.Color(*look.debug_colour((20, 20, 20))), life_time=life)
                debug.draw_point(pupil + fwd * 0.01, size=0.05, color=colour, life_time=life)


class MutualGaze:
    """Logs eye contact between pedestrians and vehicles: both face each other within `angle_deg` and closer than
    `distance_m`. A pedestrian faces where its station's camera looks (the station sends its yaw), else where the
    walker faces; a vehicle faces along its heading (no head tracking yet). Events eye_contact_start / _end with
    the pair, the distance and both angles."""

    def __init__(self, logger, angle_deg=20.0, distance_m=30.0):
        self.logger, self.angle, self.dist = logger, float(angle_deg), float(distance_m)
        self.on = {}

    @staticmethod
    def _off(yaw, a, b):
        want = math.degrees(math.atan2(b.y - a.y, b.x - a.x))
        return abs((want - yaw + 180) % 360 - 180)

    def update(self, t, frame, parts, agents, station_gaze):
        peds = [(p.role, p.actor, station_gaze.get(p.role)) for p in parts if p.kind == "pedestrian"]
        if not peds:
            return
        cars = [(a.id, a.vehicle) for a in agents if isinstance(a, ScriptedCar)]
        cars += [(p.role, p.actor) for p in parts if p.actor.type_id.startswith("vehicle.")]
        seen, unique = set(), []
        for name, actor in cars:          # an AV passenger's actor is the AV agent's car: count it once
            if actor.id not in seen:
                seen.add(actor.id)
                unique.append((name, actor))
        cars = unique
        for prole, pact, pyaw in peds:
            try:
                ptf = pact.get_transform()
            except RuntimeError:
                continue
            pyaw = ptf.rotation.yaw if pyaw is None else pyaw
            for crole, cact in cars:
                try:
                    ctf = cact.get_transform()
                except RuntimeError:
                    continue
                d = ptf.location.distance(ctf.location)
                a_p = self._off(pyaw, ptf.location, ctf.location)
                a_c = self._off(ctf.rotation.yaw, ctf.location, ptf.location)
                now = d < self.dist and a_p < self.angle and a_c < self.angle
                key = (prole, crole)
                if now != self.on.get(key, False):
                    self.on[key] = now
                    self.logger.event(t, frame, "eye_contact_start" if now else "eye_contact_end", "",
                                      f"{prole}<->{crole} {d:.1f} m, pedestrian {a_p:.0f} deg, vehicle {a_c:.0f} deg")


# how much later than its speed ramp says a released car reaches a point: 0.05-0.07 s for every car of two trials
# in CARLA 1.0 (14 cars, tesla.model3 to 30 km/h at 2 m/s2 over 80-130 m, eindhoven_centre, 2026-12-27)
RAMP_LAG_S = 0.06


def plan_cut(plan, start_m=0.0, end_before_m=0.0):
    """A route plan ([(waypoint, option)]) from `start_m` along it to `end_before_m` before its end. Cars with one
    route can so stand one behind the other at its start (start_at_m) and come to rest one behind the other at its
    end (end_before_m). ValueError when the route is too short for both."""
    if not plan or (start_m <= 0 and end_before_m <= 0):
        return plan
    at = [0.0]
    for a, b in zip(plan, plan[1:]):
        at.append(at[-1] + a[0].transform.location.distance(b[0].transform.location))
    if start_m + end_before_m > at[-1] - 1.0:
        raise ValueError(f"the route is {at[-1]:.0f} m long: too short for start_at_m {start_m:g} + end_before_m "
                         f"{end_before_m:g}")
    # 5 cm of slack: the summed steps of a 2 m plan come out as 31.9996 or 40.0003, and two cars 8 m apart on paper
    # stood 6 m apart (gap study, CARLA, 2026-12-27)
    first = next(i for i, d in enumerate(at) if d >= start_m - 0.05)
    last = max(i for i, d in enumerate(at) if d <= at[-1] - end_before_m + 0.05)
    return plan[first:max(last, first + 1) + 1]


class ScriptedCar:
    kind = "agent"
    start_s = 0.0             # holds at its start with the brake on until this trial time (cfg start_s)
    held = False
    follow_from = None        # plan index from which a follow_vehicles: false car follows again (past its arrive point)

    def __init__(self, world, geo, cfg, planner=None):
        from .routing import SafeGlobalRoutePlanner   # needs CARLA's PythonAPI (agents); stations do not
        import agents.navigation.basic_agent as basic_agent
        self.cfg, self.id = cfg, cfg["id"]
        self.world, cmap = world, world.get_map()
        self._cmap = cmap
        pts = [carla.Location(*geo.to_carla(lat, lon)) for lat, lon in cfg["route"]]
        start = cmap.get_waypoint(pts[0], project_to_road=True, lane_type=carla.LaneType.Driving)
        bp = compat.find(world, cfg.get("vehicle", "vehicle.tesla.model3"), "passenger")
        bp.set_attribute("role_name", self.id)
        from . import plates
        plates.tag(bp)
        if bp.has_attribute("color") and cfg.get("color"):
            bp.set_attribute("color", cfg["color"])
        self.planner = planner or SafeGlobalRoutePlanner(cmap, 2.0)
        plan = []
        for a, b in zip([start.transform.location] + pts[1:-1], pts[1:]):
            seg = self.planner.trace_route(a, b)
            # a leg ends within two steps before its point and the next starts at the lane point nearest to it:
            # drop that one only when it is the leg's last point again (else the plan has a 6 m hole there)
            again = plan and seg and plan[-1][0].transform.location.distance(seg[0][0].transform.location) < 0.5
            plan += seg[1:] if again else seg
        # start_at_m / end_before_m: this car's part of a route that several cars share (a stream released one
        # by one, gaptask.py): it stands start_at_m along the route and stops end_before_m before its end
        start_m, end_m = float(cfg.get("start_at_m") or 0.0), float(cfg.get("end_before_m") or 0.0)
        try:
            plan = plan_cut(plan, start_m, end_m)
        except ValueError as e:
            raise ValueError(f"agent {self.id}: {e}") from None
        self.plan = plan
        tf = plan[0][0].transform if start_m > 0 and plan else start.transform
        tf.location.z += 0.5
        self.vehicle = world.spawn_actor(bp, tf)
        self.apply = self.vehicle.apply_control   # the runner sends it with the tick's batch instead (run.py)
        self.base_speed = float(cfg.get("speed_kmh", 40))
        opts = {"max_brake": 0.8}
        if not cfg.get("follow_vehicles", True):        # a car of a timed stream keeps its speed whatever is ahead
            opts["ignore_vehicles"] = True
        self.agent = basic_agent.BasicAgent(self.vehicle, target_speed=self.base_speed,
                                            opt_dict=opts, map_inst=cmap, grp_inst=self.planner)
        self.agent.ignore_traffic_lights(True)          # lights come from SUMO (signals.py)
        self.agent.set_global_plan(plan, stop_waypoint_creation=True, clean_queue=True)
        self.target = 0.0
        self.desired = self.base_speed
        self.accel = float(cfg.get("accel", 2.0))
        self.start_s = float(cfg.get("start_s") or 0.0)
        if cfg.get("arrive") and plan:
            self.start_s = self._start_for(cfg["arrive"], geo)
        self.held = self.start_s > 0
        # a car that keeps its speed whatever is ahead (follow_vehicles: false) does so up to its `arrive` point,
        # where its gap is measured; once its rear is past it, it follows the car ahead like any other, so the cars
        # of a stream queue at a red light or at the route's end instead of driving into each other
        self.follow_from = None
        if cfg.get("arrive") and plan and not cfg.get("follow_vehicles", True):
            self.follow_from = self._past(cfg["arrive"], geo)
        self.yield_until = None
        self.light = None
        self.ehmi_mode = cfg.get("ehmi", "off")         # off | auto | manual (a passenger sets it)
        self.ehmi = "driving" if self.ehmi_mode == "auto" else "off"
        # ehmi_strategy (ehmilink.py): an auto eHMI says "go" only once the other lanes allow it; the runner's LinkWorld
        # sets link_state while the car yields
        self.link, self.link_state = None, None
        if cfg.get("ehmi_strategy"):
            from .ehmilink import make
            self.link = make(cfg["ehmi_strategy"])
        self.braking_for = None
        self.clear_since = None
        self.triggers = []
        for trg in cfg.get("triggers", []):
            if "at" in trg:
                loc = carla.Location(*geo.to_carla(*trg["at"]))
                idx = min(range(len(plan)), key=lambda i: plan[i][0].transform.location.distance(loc)) if plan else 0
            else:
                idx = self._index_at_m(trg.get("at_m", 0.0))
            self.triggers.append([idx, dict(trg), False])
        self.progress = 0
        self.events = []                                 # (name, detail) for the log, drained by the runner
        # pedestrians waiting at the kerb to cross (gated bots, crossgate.py): the runner sets them each tick; with
        # yield_to_waiting (default on with yield_to_pedestrians) the car yields to one beside its route ahead, as
        # at a zebra, before it steps off (it steps off once the car shows it yields)
        self.waiting = []
        # make_way (emergency.py): to the side and stop for an emergency vehicle; the runner sets self.sirens
        self.sirens, self.make_way = {}, None
        if cfg.get("make_way"):
            from .emergency import MakeWay
            self.make_way = MakeWay(cfg["make_way"], width_m=2 * self.vehicle.bounding_box.extent.y)

    def _start_for(self, arrive, geo):
        """When to release the car for `arrive` ({at: [lat, lon], at_s: T}): its FRONT passes the point of its route
        abreast of `at` at trial time T, by this route's real length to there and its speed ramp (gaptask.py)."""
        from .gaptask import ramp_time
        ahead = self._metres_abreast(carla.Location(*geo.to_carla(*arrive["at"]))) - self.vehicle.bounding_box.extent.x
        need = ramp_time(ahead, self.base_speed, self.accel) + RAMP_LAG_S
        if need > float(arrive["at_s"]):
            raise ValueError(f"agent {self.id}: cannot arrive at {float(arrive['at_s']):g} s, the {ahead:.0f} m to "
                             f"there take {need:.1f} s from a standing start: give it a later at_s or a start nearer by")
        return float(arrive["at_s"]) - need

    def _past(self, arrive, geo):
        """The plan index at which the car's rear is 2 m past its `arrive` point (its centre a car length + 2 m)."""
        at = self._metres_abreast(carla.Location(*geo.to_carla(*arrive["at"])))
        return self._index_at_m(at + 2 * self.vehicle.bounding_box.extent.x + 2.0)

    def _metres_abreast(self, loc):
        """Metres along the plan to the point of it abreast of `loc`: its foot on the plan's line in plan view. The
        nearest plan POINT is up to a step off (2 m: 0.24 s at 30 km/h, which a gap study measured as cars 0.24 s
        early, 2026-12-27)."""
        best, acc = None, 0.0
        for (a, _), (b, _) in zip(self.plan, self.plan[1:]):
            pa, pb = a.transform.location, b.transform.location
            dx, dy = pb.x - pa.x, pb.y - pa.y
            seg2 = dx * dx + dy * dy
            k = 0.0 if seg2 < 1e-9 else max(0.0, min(1.0, ((loc.x - pa.x) * dx + (loc.y - pa.y) * dy) / seg2))
            d = math.hypot(pa.x + k * dx - loc.x, pa.y + k * dy - loc.y)
            step = pa.distance(pb)
            if best is None or d < best[0]:
                best = (d, acc + k * step)
            acc += step
        return best[1] if best else 0.0

    def _index_near(self, loc):
        return min(range(len(self.plan)), key=lambda i: self.plan[i][0].transform.location.distance(loc))

    def _metres_to(self, index):
        return sum(self.plan[i - 1][0].transform.location.distance(self.plan[i][0].transform.location)
                   for i in range(1, index + 1))

    def _index_at_m(self, metres):
        acc = 0.0
        for i in range(1, len(self.plan)):
            acc += self.plan[i - 1][0].transform.location.distance(self.plan[i][0].transform.location)
            if acc >= metres:
                return i
        return len(self.plan) - 1

    def route_length(self):
        from .routing import route_length
        return route_length(self.plan)

    def step(self, t, dt, walkers=()):
        if t < self.start_s:                       # not released yet: stands with the brake on
            ctl = carla.VehicleControl(throttle=0.0, brake=1.0, steer=0.0)
            self.apply(ctl)
            return ctl
        if self.held:
            self.held = False
            self.events.append(("agent_starts", f"{self.id} at {t:.2f} s"))
        v = self.vehicle.get_velocity()
        speed = math.hypot(v.x, v.y)
        loc = self.vehicle.get_location()
        # progress along the plan (search a little ahead of the last index)
        best = min(range(self.progress, min(len(self.plan), self.progress + 40)),
                   key=lambda i: self.plan[i][0].transform.location.distance(loc), default=self.progress)
        self.progress = best
        if self.follow_from is not None and self.progress >= self.follow_from:
            self.agent.ignore_vehicles(False)
            self.follow_from = None
        for trg in self.triggers:
            idx, spec, fired = trg
            if not fired and self.progress >= idx:
                trg[2] = True
                self.events.append(("trigger", f"{self.id} {spec}"))
                if "speed_kmh" in spec:
                    self.desired = float(spec["speed_kmh"])
                if "accel" in spec:
                    self.accel = float(spec["accel"])
                if spec.get("yield_s"):
                    self.yield_until = t + float(spec["yield_s"])
                if "blinker" in spec:
                    LS = carla.VehicleLightState
                    both = int(LS.LeftBlinker) | int(LS.RightBlinker)
                    ls = {"left": int(LS.LeftBlinker), "right": int(LS.RightBlinker), "hazard": both}
                    keep = int(self.vehicle.get_light_state()) & ~both      # headlights stay on at night
                    self.vehicle.set_light_state(LS(keep | ls.get(spec["blinker"], 0)))
                if "ehmi" in spec:
                    self.set_ehmi(spec["ehmi"], "trigger")
        # speed profile: ramp the target speed at the configured acceleration
        step_kmh = self.accel * 3.6 * dt
        self.target += max(-step_kmh * 2, min(step_kmh, self.desired - self.target))
        # never faster than the bends ahead allow (the steering is held to STEER_LAT_ACC): at the trigger's 18 km/h
        # the AV could not make the right turn into Nachtegaallaan and ran 9 m wide over the pavement (2026-12-13)
        bends = curve_speed(self.plan, self.progress)
        way = self._way(t, dt, loc, v) if getattr(self, "make_way", None) is not None else None
        if way is not None:
            bends = min(bends, way["limit_kmh"] / 3.6)
        self.agent.set_target_speed(max(0.0, min(self.target, 3.6 * bends)))
        ctl = self.agent.run_step()
        ctl.steer = self._human_steer(ctl.steer, speed, dt)
        stop, reason = False, None
        ext_x = self.vehicle.bounding_box.extent.x
        stop_gap = None
        if self.yield_until is not None:
            if t < self.yield_until:
                stop, reason = True, "yield_s"
            else:
                self.yield_until = None
        # pedestrians in the path; once stopped for one, hold until the (wider) path has been clear for 0.8 s
        if self.cfg.get("yield_to_pedestrians", True):
            tf = self.vehicle.get_transform()
            holding = (self.braking_for or "").startswith("pedestrian")
            reach = 6.0 + speed * 1.2 + speed ** 2 / (2 * 3.5) + (8.0 if holding else 0.0)
            width = 3.3 if holding else 2.6
            seen, seen_fwd = None, None
            for w in walkers:
                fwd, side = _rel(tf, w.get_location())
                if 0.5 < fwd < reach and abs(side) < width and (seen_fwd is None or fwd < seen_fwd) \
                        and not self._standing_off_road(w):
                    seen, seen_fwd = w, fwd
            if seen is None and self.waiting and self.cfg.get("yield_to_waiting", True):
                # once yielding to a waiting pedestrian, keep to it while it waits beside the route ahead: the reach
                # shrinks with speed, and the car lost the pedestrian as it slowed and drove on (stop-go every
                # second, eindhoven_pedestrian_ehmi 2026-12-12)
                wait = self._waiting_ahead(speed, hold=(self.braking_for or "").startswith("pedestrian waiting"))
                if wait is not None:
                    seen, seen_fwd = wait
                    self.clear_since = None
                    stop, reason = True, f"pedestrian waiting {seen.id}"
                    stop_gap = seen_fwd - ext_x - WAIT_STOP_M     # the front a little short of the crossing line
                    seen = None
            if seen is not None:
                self.clear_since = None
                stop, reason = True, f"pedestrian {seen.id}"
                stop_gap = seen_fwd - ext_x - 4.0     # come to rest about 4 m short of the pedestrian
            elif holding:
                self.clear_since = t if self.clear_since is None else self.clear_since
                if t - self.clear_since < 0.8:
                    stop, reason = True, self.braking_for
        # SUMO traffic light ahead
        if self.light and self.light[2] in "rRyYs":
            # once braking for it, until it changes or is passed: the distance needed shrinks with the speed, and the car
            # let go and braked again five times a second (eindhoven_emergency in CARLA, 2026-12-27)
            if self.light[1] < 4.0 + speed * 1.0 + speed ** 2 / (2 * 3.5) or \
                    (self.braking_for or "").startswith(f"light {self.light[0]} "):
                gap = self.light[1] - LIGHT_STOP_M
                stop_gap = gap if not stop else 0.0 if stop_gap is None else min(gap, stop_gap)
                stop, reason = True, f"light {self.light[0]} {self.light[2]}"
        if way is not None and way["stop"] and not stop:      # an emergency vehicle (_way)
            if way["gap"] is None or speed ** 2 / (2 * max(0.5, way["gap"])) > 1.0 or way["gap"] < 3.0:
                stop, reason, stop_gap = True, f"emergency {self.make_way.who}", way["gap"]
        if stop:
            if stop_gap is not None and (reason or "").startswith(("pedestrian waiting", "light ")):
                # a steady, visible slow-down to rest at the line (a pedestrian reads yielding from it too)
                th, br = approach_control(speed, stop_gap, ceiling=bends)
                ctl = carla.VehicleControl(throttle=th, brake=br, steer=ctl.steer)   # it may be in its turn
            elif stop_gap is not None and speed > 0.3:
                # brake just enough to stop at the gap (comfortable), harder when it gets short
                # at or past the gap: brake now; the clamp to 0.5 m made the need look small at walking pace and the
                # AV coasted at 3 km/h for 8 s onto the zebra its pedestrian waited at (crossing_four_views 2026-12-13)
                need = speed ** 2 / (2 * max(0.5, stop_gap))
                brake = (min(1.0, 0.3 + speed / 6.0) if stop_gap < 0.5 else
                         0.0 if need < 0.8 else min(1.0, 0.08 + need / 7.0))
                ctl = carla.VehicleControl(throttle=0.0, brake=brake, steer=ctl.steer)
            else:
                # keep steering: a car braking in a turn went straight on past it (no steer in the control, 2026-12-12)
                ctl = carla.VehicleControl(throttle=0.0, brake=min(1.0, 0.25 + speed / 12.0) if speed > 0.3 else 1.0,
                                           steer=ctl.steer if speed > 0.3 else 0.0)
            self.target = min(self.target, speed * 3.6)
        if reason != self.braking_for:
            if reason:
                self.events.append(("agent_stops", f"{self.id} for {reason}"))
            elif self.braking_for:
                self.events.append(("agent_goes", f"{self.id}"))
            self.braking_for = reason
        if self.ehmi_mode == "auto":
            yielding = (reason or "").startswith("pedestrian")
            state = "yielding" if yielding else "driving"
            if way is not None and not yielding:
                state = self.make_way.s["state"]
            if getattr(self, "link", None) is not None and yielding:
                state = self.link_state or "yielding"
            elif yielding and speed < 0.3 and self.cfg.get("ehmi_when_stopped"):
                state = self.cfg["ehmi_when_stopped"]     # e.g. go: standing for the pedestrian (crossgate.py)
            self.set_ehmi(state, "auto")
        if self.agent.done() and self.cfg.get("at_end", "stop") == "stop":
            ctl = carla.VehicleControl(throttle=0.0, brake=1.0)
        self.apply(ctl)
        return ctl

    def _way(self, t, dt, loc, v):
        """emergency.MakeWay for this tick, and the lane offset it asks for: the planner follows the line that far
        beside the lane's middle. None: nothing to make way for."""
        wp = self.plan[min(self.progress, len(self.plan) - 1)][0]
        me = (loc.x, loc.y, self.vehicle.get_transform().rotation.yaw, v.x, v.y)
        way = self.make_way.step(t, dt, me, self.sirens, bool(wp.is_junction), wp.lane_width)
        self.events += [(name, f"{self.id} {detail}") for name, detail in self.make_way.events]
        self.make_way.events.clear()
        planner = getattr(self.agent, "_local_planner", None)
        if hasattr(planner, "set_offset"):       # CARLA 0.9.14 and later
            planner.set_offset(self.make_way.offset)
        return way

    def _standing_off_road(self, walker):
        """A walker standing still on no driving lane (a pavement, a crossing's landing) is not in the car's path:
        the AV yielding round a corner held for its pedestrian standing on the far landing after crossing, 3.2 m
        beside its angled bonnet, to the end of the trial (2026-12-13). A waiting crosser is in self.waiting."""
        cmap = getattr(self, "_cmap", None)
        if cmap is None:
            return False
        try:
            v = walker.get_velocity()
            if math.hypot(v.x, v.y) > 0.3:
                return False
            return cmap.get_waypoint(walker.get_location(), project_to_road=False,
                                     lane_type=carla.LaneType.Driving) is None
        except RuntimeError:
            return False

    def _waiting_ahead(self, speed, hold=False):
        """(walker, metres along the route to it) for the nearest waiting pedestrian beside the route ahead, or None.
        Measured along the planned route, not straight ahead, so that a pedestrian at a zebra just round a corner is
        seen before the car has turned (Nachtegaallaan's zebra lies 13 m into the street from Parklaan). Reach: a
        comfortable stop (WAIT_DECEL) from this speed plus WAIT_REACH_M; beside: within WAIT_SIDE_M of the route
        (the car's `yield_side_m`: more for somebody at the far kerb of a wide road)."""
        beside = float(getattr(self, "cfg", {}).get("yield_side_m", WAIT_SIDE_M))
        reach = WAIT_REACH_M + speed * 1.0 + speed ** 2 / (2 * WAIT_DECEL) + (WAIT_HOLD_M if hold else 0.0)
        loc = self.vehicle.get_location()
        best = None
        for w in self.waiting:
            try:
                wl = w.get_location()
            except RuntimeError:
                continue
            along, prev, near = 0.0, loc, None
            for i in range(self.progress, len(self.plan)):
                p = self.plan[i][0].transform.location
                along += math.hypot(p.x - prev.x, p.y - prev.y)
                prev = p
                if along > reach + beside:
                    break
                side = math.hypot(wl.x - p.x, wl.y - p.y)
                if side < beside and (near is None or side < near[0]):
                    near = (side, along)          # the route's point abreast of the pedestrian
                elif near is not None and side > near[0] + 1.0:
                    break
            if near is not None and 1.0 < near[1] <= reach and (best is None or near[1] < best[1]):
                best = (w, near[1])
        return best

    def _human_steer(self, steer, speed, dt):
        """The planner's steering within what a driver does: a front-wheel angle for at most STEER_LAT_ACC lateral
        acceleration at this speed, turned at most STEER_RATE per second (the New York clip's automated car
        changed lanes at 6 m/s^2)."""
        wheelbase, max_deg = 2.9, 70.0          # CARLA cars: ~2.9 m, steer 1.0 = ~70 deg at the front wheels
        if speed > 3.0:
            delta = math.atan(STEER_LAT_ACC * wheelbase / (speed * speed))
            lim = min(1.0, math.degrees(delta) / max_deg)
            steer = max(-lim, min(lim, steer))
        prev = getattr(self, "_steer", None)
        if prev is not None and dt > 0:
            steer = max(prev - STEER_RATE * dt, min(prev + STEER_RATE * dt, steer))
        self._steer = steer
        return steer

    def set_ehmi(self, state, by):
        if state != self.ehmi:
            self.ehmi = state
            self.events.append(("ehmi", f"{self.id} {state} (by {by})"))


class PathWalker:
    """Follows a list of carla.Locations with WalkerControl; used by ScriptedWalker and pedestrian bots."""

    def __init__(self, walker, points, speed=1.4, start_s=0.0, loop=False, gate=None, watch=None):
        self.walker, self.points, self.speed = walker, points, speed
        self.apply = walker.apply_control   # the runner sends it with the tick's batch instead (run.py)
        self.start_s, self.loop, self.i, self.done = start_s, loop, 0, False
        # gate (crossgate.CrossingGate): the walker waits at the kerb until the vehicle it watches yields (its eHMI
        # and motion) plus a reaction time, instead of starting at start_s; watch() -> (eHMI state, speed m/s)
        self.gate, self.watch = gate, watch

    @property
    def waiting(self):
        """Standing at the kerb, wanting to cross (a gated bot before its start): cars that yield to waiting
        pedestrians (ScriptedCar yield_to_waiting) stop for it."""
        return self.gate is not None and self.gate.waiting and not self.done

    @property
    def at_crossing(self):
        """Waiting at the kerb or crossing after its gate opened, until it reaches the end of its path: a car that
        yielded to it keeps yielding while it crosses (a pedestrian on a zebra round the corner is not straight
        ahead of a car still on the road before it; the AV drove on 0.8 s after the pedestrian stepped off)."""
        return self.gate is not None and not self.done and (self.gate.waiting or self.gate.open)

    def step(self, t):
        if self.gate is not None and not self.gate.open:
            state, speed = self.watch() if self.watch is not None else (None, None)
            if not self.gate.update(t, state, speed):
                self.apply(carla.WalkerControl(speed=0.0))
                self._hist = None
                return
            self.start_s = min(self.start_s, t)
        if self.done or t < self.start_s or not self.points:
            self.apply(carla.WalkerControl(speed=0.0))
            self._hist = None
            return
        climb = getattr(self, "_climb", None)
        if climb is not None:                     # on the way up a high kerb (_step_up)
            t0, tf0, dest = climb
            u = min(1.0, (t - t0) / CLIMB_S)
            a = tf0.location
            lift = min(1.0, 2.0 * u)              # up first, then forward
            loc = carla.Location(a.x + (dest.x - a.x) * u, a.y + (dest.y - a.y) * u, a.z + (dest.z - a.z) * lift)
            self.walker.set_transform(carla.Transform(loc, tf0.rotation))
            if u >= 1.0:
                self._climb = None
                self._hist = None
                self.walker.set_simulate_physics(True)
            return
        loc = self.walker.get_location()
        target = self.points[self.i]
        dx, dy = target.x - loc.x, target.y - loc.y
        d = math.hypot(dx, dy)
        if d < 0.8:
            self.i += 1
            if self.i >= len(self.points):
                if self.loop:
                    self.i = 0
                else:
                    self.done = True
                    self.apply(carla.WalkerControl(speed=0.0))
                    return
            return
        self.apply(carla.WalkerControl(direction=carla.Vector3D(dx / d, dy / d, 0.0),
                                                      speed=self.speed))
        self._step_up(t, loc, dx / d, dy / d)

    def _step_up(self, t, loc, ux, uy):
        """A walker that pushes against a kerb higher than it can step (CARLA's walkers climb ~0.45 m; the road
        of an OSM map can lie 0.5 m above the ground tiles beside it: Eindhoven pedestrian clip, the walker
        bounced in place for 14 s and the head camera shook) is lifted onto it, as a person steps up: only when
        it made no headway for STUCK_S and the road surface just ahead (OpenDRIVE) is above its feet by less than
        STEP_MAX_M."""
        hist = getattr(self, "_hist", None)
        if hist is None or t < hist[0]:
            self._hist = (t, loc.x, loc.y)
            return
        if math.hypot(loc.x - hist[1], loc.y - hist[2]) > 0.25:
            self._hist = (t, loc.x, loc.y)
            return
        if t - hist[0] < STUCK_S:
            return
        self._hist = (t, loc.x, loc.y)
        try:
            cmap = getattr(self, "_cmap", None) or self.walker.get_world().get_map()
            self._cmap = cmap
            feet = loc.z - self.walker.bounding_box.extent.z
            wp = ahead = None
            for d in (0.4, 0.7, 1.0, 1.3):        # the road's edge within a step or two
                ahead = carla.Location(loc.x + d * ux, loc.y + d * uy, loc.z)
                wp = cmap.get_waypoint(ahead, project_to_road=False, lane_type=carla.LaneType.Any)
                if wp is not None:
                    break
            if wp is None or not 0.1 < wp.transform.location.z - feet < STEP_MAX_M:
                return
            tf = self.walker.get_transform()
            # stepped up over CLIMB_S as a person climbs a kerb (one jump of a metre showed in the other views)
            self._climb = (t, tf, carla.Location(ahead.x, ahead.y,
                                                 wp.transform.location.z + self.walker.bounding_box.extent.z + 0.05))
            self.walker.set_simulate_physics(False)
            self.steps_up = getattr(self, "steps_up", 0) + 1
        except RuntimeError:
            pass


STEER_LAT_ACC = 3.5  # ScriptedCar: m/s^2 of lateral acceleration its steering allows at speed ...
STEER_RATE = 0.8     # ... and steer units per second it turns the wheel (about 55 deg/s at the front wheels)
CURVE_LAT_ACC = 2.6   # m/s^2: a scripted car takes bends at most this hard (below STEER_LAT_ACC, so it can steer them)
CURVE_DECEL = 2.0     # m/s^2: ... slowing for them this gently beforehand
CURVE_AHEAD_M = 40.0  # ... looking this far along its route
CURVE_SPAN_M = 6.0    # ... measuring each bend's heading change over this length


def curve_speed(plan, start, lat_acc=CURVE_LAT_ACC, decel=CURVE_DECEL, ahead=CURVE_AHEAD_M, span=CURVE_SPAN_M):
    """The highest speed (m/s) a car at plan[start] may have so that it can slow down (decel) to take every bend in the
    next `ahead` metres at most `lat_acc` sideways: per point, the curvature from the heading change over `span` m
    of route, v = sqrt(lat_acc / curvature), plus what slowing over the distance to it allows. inf on straight road."""
    locs = [w.transform.location for w, _ in plan[start:]]
    if len(locs) < 3:
        return math.inf
    try:
        yaws = [w.transform.rotation.yaw for w, _ in plan[start:]]
    except AttributeError:      # a plan of bare locations (tests' stand-ins): the heading of each step
        yaws = [math.degrees(math.atan2(b.y - a.y, b.x - a.x)) for a, b in zip(locs, locs[1:])]
        yaws.append(yaws[-1])
    pts = [(p.x, p.y, yaw) for p, yaw in zip(locs, yaws)]
    dist = [0.0]
    for a, b in zip(pts, pts[1:]):
        dist.append(dist[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
    best, j = math.inf, 0
    for i in range(len(pts)):
        if dist[i] > ahead:
            break
        while j < len(pts) - 1 and dist[j] - dist[i] < span:
            j += 1
        ds = dist[j] - dist[i]
        if ds < 1.0:
            break
        dyaw = abs((pts[j][2] - pts[i][2] + 180.0) % 360.0 - 180.0)
        k = math.radians(dyaw) / ds
        if k > 1e-4:
            best = min(best, math.sqrt(lat_acc / k + 2.0 * decel * dist[i]))
    return best


WAIT_REACH_M = 10.0  # ScriptedCar: a waiting pedestrian is yielded to within a comfortable stop + this ...
WAIT_DECEL = 2.0     # ... at this deceleration (m/s^2) along its route ...
WAIT_SIDE_M = 5.5    # ... when it stands this close to the route (a kerb beside one or two lanes)
WAIT_STOP_M = 2.5    # the car's front comes to rest this far short of the line the pedestrian will cross on
STUCK_S = 0.6        # PathWalker: no headway for this long while walking ...
STEP_MAX_M = 0.8     # ... and a road surface ahead at most this much above its feet: lifted onto it ...
CLIMB_S = 0.6        # ... over this long
WAIT_HOLD_M = 25.0   # while yielding to it, the reach grows by this (it shrinks with speed)
APPROACH_DECEL = 1.5  # m/s^2: the speed profile a car yielding to a waiting pedestrian follows to its stop line
LIGHT_STOP_M = 1.0    # its front stops this far before a red light's line
APPROACH_CREEP = 2.0  # m/s: a car that came to rest short of its line creeps up to it at most this fast


def approach_control(speed, gap, decel=APPROACH_DECEL, creep=APPROACH_CREEP, ceiling=math.inf):
    """(throttle, brake) that bring a car at `speed` (m/s) to rest `gap` metres ahead along a steady slow-down at
    `decel`: above the reference speed sqrt(2 decel gap) braked by what a stop in the gap needs, on it braked lightly
    (it follows the profile down), below it rolling on (no throttle, no brake) until the profile meets it, or crept
    towards the line (at most `creep`) when it came to rest short of it; held still at the line. Coasting whenever
    the need was under 0.8 m/s^2 (before 2026-12-12) made the car crawl, stop metres short and slow too weakly for a
    pedestrian to read (crossgate's deceleration cue). ceiling (m/s): never faster than this (the bends ahead,
    curve_speed): a car yielding to a pedestrian at a zebra round a corner rolled into the turn at 15 km/h and ran
    wide, as the slow-down to the line alone let it keep its speed (2026-12-13)."""
    gap = max(0.0, gap)
    if speed < 0.3 and gap < 0.5:
        return 0.0, 1.0
    ref = math.sqrt(2.0 * decel * gap)
    if speed > ceiling + 0.2 and ceiling < ref:
        return 0.0, min(0.6, 0.25 + 0.2 * (speed - ceiling))
    ref = min(ref, ceiling)
    if speed > ref + 0.2:
        need = speed * speed / (2.0 * max(0.1, gap))
        return 0.0, min(1.0, 0.1 + need / 7.0)
    if speed >= ref - 0.4:
        return 0.0, 0.1 + 0.15 * (speed - ref + 0.4) / 0.6
    if speed < min(creep, ref) - 0.4:
        return 0.3, 0.0
    return 0.0, 0.0


class ScriptedWalker:
    kind = "walker"

    def __init__(self, world, geo, cfg, log=print):
        self.cfg, self.id = cfg, cfg["id"]
        cmap = world.get_map()
        xy = [geo.to_carla(lat, lon) for lat, lon in cfg["path"]]
        if len(xy) >= 2 and cfg.get("crossing", "auto") is not False:
            # a first leg across a street goes on its placed crosswalk and landings, not the OSM node (crosswalks.py)
            from . import crosswalks
            try:
                marks = cmap.get_crosswalks()
            except (RuntimeError, AttributeError):
                marks = []
            spawn, _, rest = crosswalks.snap(marks, xy[0], xy[1:], cfg.get("crossing", "auto"), log=log, who=self.id)
            if spawn is not None:
                xy = [spawn[:2]] + list(rest)
        self.points = pts = [ground(cmap, x, y) for x, y in xy]
        want = cfg.get("blueprint", "walker.pedestrian.*")
        bps = sorted(world.get_blueprint_library().filter(want), key=lambda b: b.id) if "*" in want else []
        if bps and want == "walker.pedestrian.*":      # the place's look (walkerlooks.py), fixed by the walker's id
            from . import walkerlooks
            bp = walkerlooks.choose_blueprint(world.get_blueprint_library(), None, bps, key=self.id)
        else:
            bp = bps[zlib.crc32(self.id.encode()) % len(bps)] if bps else compat.find(world, want)
        bp.set_attribute("role_name", self.id)
        if bp.has_attribute("is_invincible"):
            bp.set_attribute("is_invincible", "false")
        self.walker = world.spawn_actor(bp, carla.Transform(pts[0] + carla.Location(z=1.2)))
        self.follow = PathWalker(self.walker, pts[1:], float(cfg.get("speed", 1.3)), float(cfg.get("start_s", 0)),
                                 bool(cfg.get("loop", False)))
        self.events = []

    def step(self, t, dt, walkers=()):
        self.follow.step(t)


class Crowd:
    """Background pedestrians walking up and down beside the roads near the participants: on the sidewalk lanes
    when the OpenDRIVE has them, else 1.5 m beyond the outermost lane (on the ground plane, where the
    participants' pedestrians walk too). They never step onto the road, so neither SUMO nor the scripted cars
    yield to them, and SUMO does not know them.

    Not CARLA's walker AI: CARLA 0.9.16 never serves a navigation mesh for an OpenDRIVE world (it writes
    OpenDriveMap.bin, but get_random_location_from_navigation() stays None, even after reloading the world), and
    walkers fall through its generated sidewalk meshes. So each follows a path with PathWalker, out and back.

    traffic.walkers: {count: 0, radius_m: 120, seed: 1}
    """

    def __init__(self, world, centres, count, radius_m=120.0, seed=1, log=print, path_m=150.0, kerb_m=1.5):
        rng = random.Random(seed)
        self.walkers, self.follow, self.events = [], [], []
        if count <= 0:
            return
        cmap = world.get_map()

        def outer(w):
            """The kerbside lane of w's side of the road, and whether it is a sidewalk."""
            side = w
            for _ in range(6):
                nxt = compat.right_lane(side)
                if nxt is None or nxt.lane_id * w.lane_id <= 0 or nxt.lane_type in (
                        carla.LaneType.NONE, carla.LaneType.Border, carla.LaneType.Median):
                    return side, False
                side = nxt
                if side.lane_type == carla.LaneType.Sidewalk:
                    return side, True
            return side, False

        def spot(w, sidewalk):
            if sidewalk:
                return w.transform.location
            r = w.transform.get_right_vector()
            off = w.lane_width / 2 + kerb_m
            return w.transform.location + carla.Location(r.x * off, r.y * off, 0.0)

        starts = []
        for w in cmap.generate_waypoints(8.0):
            if w.lane_type != carla.LaneType.Driving or w.is_junction:
                continue
            if centres and min(w.transform.location.distance(c) for c in centres) > radius_m:
                continue
            starts.append(outer(w))
        rng.shuffle(starts)
        from . import walkerlooks
        lib = world.get_blueprint_library()
        bps = walkerlooks.allowed(sorted(lib.filter("walker.pedestrian.*"), key=lambda b: b.id))
        on_sidewalks = 0
        for start, sidewalk in starts:
            if len(self.walkers) >= count:
                break
            pts, w = [spot(start, sidewalk)], start
            for _ in range(int(path_m / 2.5)):
                nxt = [n for n in w.next(2.5) if n.lane_type == start.lane_type and not n.is_junction]
                if not nxt:
                    break
                w = nxt[0]
                pts.append(spot(w, sidewalk))
            if len(pts) < 8:
                continue
            bp = walkerlooks.choose_blueprint(lib, rng, bps)      # the place's look, else uniform
            if bp.has_attribute("is_invincible"):
                bp.set_attribute("is_invincible", "false")
            bp.set_attribute("role_name", "crowd")
            i0 = rng.randrange(len(pts) // 2)
            walker = world.try_spawn_actor(bp, carla.Transform(pts[i0] + carla.Location(z=1.0)))
            if walker is None:
                continue
            path = pts[i0 + 1:] + pts[::-1] + pts[1:i0 + 1]      # on to the end, back, and round again
            self.walkers.append(walker)
            self.follow.append(PathWalker(walker, path, rng.uniform(1.0, 1.6), rng.uniform(0, 3), loop=True))
            on_sidewalks += sidewalk
        log(f"crowd: {len(self.walkers)} walkers beside the roads within {radius_m:.0f} m "
            f"({on_sidewalks} on sidewalk lanes)")
        walkerlooks.report(self.walkers, log)

    def on_road(self):
        return []                      # never on the road

    def step(self, t):
        for f in self.follow:
            try:
                f.step(t)
            except RuntimeError:
                pass


from .yielding import SumoYield  # noqa: E402,F401  (SUMO vehicles braking for walkers, moved to yielding.py)
