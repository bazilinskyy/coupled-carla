"""A ship that sails a route by herself: her place along it, the triggers on the way, giving way to others (colregs.py).
Used by the AI ships that have `triggers` or `colregs` (ships.py) and by a participant's ship with `automation`, which
follows her route until a take-over request hands her over (takeover.py, as for the car).

A trigger, once: a condition (all that are given must hold) and what happens then:

    triggers:
    - {at_m: 800, speed_kn: 5}                     # 800 m along the route: the engine for 5 kn
    - {at: [51.9738, 4.1240], course_deg: 310}     # beside this point: steers 310 deg, off her route
    - {at_s: 120, resume: true}                    # back to the route
    - {cpa_m: 200, tcpa_s: 300, ship: inbound, takeover: true}   # that ship (any, without `ship`) would pass within
                                                   # 200 m in less than 300 s: a take-over request (automation only)
    - {at_s: 200, stop: true}                      # the engine stopped, the heading held
"""
import copy
import math
from types import SimpleNamespace

from . import shipmodel as sm
from .colregs import GiveWay, closest_approach

WHEN = ("at_m", "at", "at_s", "cpa_m", "tcpa_s", "ship")
DO = ("speed_kn", "course_deg", "stop", "resume", "takeover")
TRIGGER_KEYS = set(WHEN) | set(DO)
WATCH_S = 1.0                     # how often she looks at the other ships
AHEAD_S = 900.0                   # foresee() looks at most this far ahead, ...
FORESEE_DT = 2.0                  # ... in steps of this (s)


class Track:
    """The place along a route [(north, east), ...]: metres from its start (m), kept up by at(x, y)."""

    def __init__(self, points):
        self.points = [tuple(map(float, p)) for p in points]
        self.cum = [0.0]
        for a, b in zip(self.points, self.points[1:]):
            self.cum.append(self.cum[-1] + math.dist(a, b))
        self.m = 0.0
        self.off = 0.0                           # how far beside the route at() last found her (m)
        self.last = None

    @property
    def length(self):
        return self.cum[-1]

    def nearest(self, x, y, lo=0.0, hi=math.inf):
        """Metres along the route of its point nearest to (x, y), between lo and hi."""
        best = (math.inf, lo)
        for a, b, m in zip(self.points, self.points[1:], self.cum):
            d = math.dist(a, b)
            if m > hi or m + d < lo or d < 1e-9:
                continue
            ux, uy = (b[0] - a[0]) / d, (b[1] - a[1]) / d
            s = min(max((x - a[0]) * ux + (y - a[1]) * uy, max(0.0, lo - m)), min(d, hi - m))
            off = math.hypot(a[0] + s * ux - x, a[1] + s * uy - y)
            if off < best[0] - 1e-9:
                best = (off, m + s)
        self.off = best[0]
        return best[1]

    def at(self, x, y):
        """Her progress: never back, and not across to another part of the route that passes close by."""
        moved = math.dist(self.last, (x, y)) if self.last else 0.0
        self.last = (x, y)
        self.m = self.nearest(x, y, self.m, self.m + 5.0 * moved + 50.0)
        return self.m

    def pose(self, m):
        """(north, east, heading rad) at m metres."""
        k = next((i for i, c in enumerate(self.cum[1:]) if c > m), len(self.points) - 2)
        a, b = self.points[k], self.points[k + 1]
        psi = math.atan2(b[1] - a[1], b[0] - a[0])
        return a[0] + (m - self.cum[k]) * math.cos(psi), a[1] + (m - self.cum[k]) * math.sin(psi), psi

    def ahead(self, m=None):
        """The route's points beyond m metres (default: her place); its last point at least."""
        m = self.m if m is None else m
        return [p for p, c in zip(self.points, self.cum) if c > m + 1e-6] or [self.points[-1]]


def seen(s):
    """What the others see of a ship (an AIShip): her place, heading, velocity and hull."""
    return SimpleNamespace(name=s.name, hull=s.hull, x=s.ship.x, y=s.ship.y, psi=s.ship.psi, vel=s.ship.velocity_ne())


class Voyage:
    """Sails a ship along her route: step() each tick sets `pilot` (the Autopilot to steer by) and orders the engine.
    requests: how many triggers asked for a take-over in this step; events: (name, detail) for the log."""

    def __init__(self, name, hull, route, speed_kn, triggers=(), colregs=None, to_ne=None, room=None):
        """room(hull, [(north, east, heading rad), ...]): the least water (m) beside her outline at each of these poses,
        0 or less on land (shippilot.Shore.room); None: no land known."""
        self.name, self.hull, self.speed_kn = name, hull, float(speed_kn)
        self.track = Track(route)
        self.reach = 0.5 * hull.lpp
        self.course = None                       # a trigger's course, off the route
        self.way = GiveWay(colregs) if colregs else None
        self.room, self.beside = room, None      # beside: the water beside her when she last was on her own way
        self.triggers = []
        for trg in triggers or ():
            trg = dict(trg)
            if "at" in trg:
                trg["_m"] = self.track.nearest(*to_ne(trg["at"]))
            elif "at_m" in trg:
                trg["_m"] = float(trg["at_m"])
            self.triggers.append([trg, False])
        self.arrived = False
        self.pilot = None
        self.requests = 0
        self.events = []
        self._watch = -1e9
        self._ordered = None
        self.follow(route[1:])

    def follow(self, points):
        self.route_pilot = self.pilot = sm.Autopilot(waypoints=[tuple(p) for p in points], reach_m=self.reach)

    def resume(self, ship):
        """Takes the route up again from its point nearest to the ship; triggers behind it count as done."""
        self.track.m = self.track.nearest(ship.x, ship.y)
        self.track.last = (ship.x, ship.y)
        self.course = None
        for trg in self.triggers:
            if trg[0].get("_m", math.inf) < self.track.m:
                trg[1] = True
        self.follow(self.track.ahead())
        self._ordered = None
        if self.way:
            self.way.met, self.way.alter, self.way.factor = {}, 0.0, 1.0

    def _holds(self, trg, t, ship, others):
        if "_m" in trg and self.track.m < min(trg["_m"], self.track.length - 1.0):
            return False
        if "at_s" in trg and t < float(trg["at_s"]):
            return False
        if "cpa_m" not in trg:
            return True
        v = ship.velocity_ne()
        for o in others():
            if trg.get("ship") in (None, o.name):
                cpa, tcpa = closest_approach((ship.x, ship.y), v, (o.x, o.y), o.vel)
                if cpa < float(trg["cpa_m"]) and 0.0 < tcpa < float(trg.get("tcpa_s", math.inf)):
                    return True
        return False

    def _fire(self, trg, ship):
        self.events.append(("trigger", f"{self.name} {({k: v for k, v in trg.items() if k != '_m'})}"))
        if "speed_kn" in trg:
            self.speed_kn = float(trg["speed_kn"])
        if trg.get("stop"):
            self.speed_kn, self.course = 0.0, ship.psi
        if "course_deg" in trg:
            self.course = math.radians(float(trg["course_deg"]))
        if trg.get("resume"):
            self.course = None
            self.follow(self.track.ahead(self.track.m + self.reach))
        if trg.get("takeover"):
            self.requests += 1

    def step(self, t, ship, others=lambda: (), current=(0.0, 0.0)):
        """others(): the ships around her (seen()), asked for only when they matter."""
        self.requests = 0
        self.track.at(ship.x, ship.y)
        watch = t - self._watch >= WATCH_S - 1e-9
        for trg in self.triggers:
            if not trg[1] and ("cpa_m" not in trg[0] or watch) and self._holds(trg[0], t, ship, others):
                trg[1] = True
                self._fire(trg[0], ship)
        if watch:
            self._watch = t
        if self.course is None and not self.arrived and (self.route_pilot.done or
                                                         self.track.m >= self.track.length - 1.0):
            self.arrived = True                  # the caller ends the voyage (at_end)
        factor = self.way.factor if self.way else 1.0
        if self.way and watch and not self.arrived and (ship.u > 0.5 or not self.way.factor):
            if self.room is not None and not self.way.alter:
                self.beside = float(self.room(self.hull, [(ship.x, ship.y, ship.psi)])[0])
            alter, factor = self.way.decide(
                SimpleNamespace(name=self.name, hull=self.hull, x=ship.x, y=ship.y, psi=ship.psi,
                                vel=ship.velocity_ne()), self._intended(ship), others(), current,
                None if self.room is None else lambda *a: self.foresee(ship, *a), self.speed_kn * sm.KNOT)
            self.events += self.way.events
            self.way.events = []
            if alter:
                self._steer(self._intended(ship) + math.radians(alter))
            elif self.course is None and self.pilot is not self.route_pilot:
                self.follow(self.track.ahead(self.track.m + self.reach))
        if self.course is not None and not (self.way and self.way.alter):
            self._steer(self.course)
        kn = 0.0 if self.arrived else self.speed_kn * factor
        if kn != self._ordered:
            self._ordered = kn
            ship.order_speed(kn)

    def foresee(self, ship, course, share, hold_s):
        """Sails a copy of the ship ahead: this course (rad) at this share of her speed for hold_s, then back to her route
        until she is on it (share 0: until she lies still). The least water beside her on the way over what she wants
        (`colregs.shore_m`, or what she had on her own way when that was less); 0: on land."""
        s = copy.copy(ship)
        s.log, s.wave_every_s = [], math.inf             # the waves as they are now
        s._wave_t = s.t
        s.autopilot = sm.Autopilot(heading=sm.wrap(course))
        s.order_speed(self.speed_kn * share)
        track, t0, back, poses, least = copy.copy(self.track), s.t, None, [], math.inf
        while s.t - t0 < AHEAD_S:
            if back is None and share and s.t - t0 >= hold_s:
                back = s.t
                s.order_speed(self.speed_kn)
                s.autopilot = sm.Autopilot(heading=self.course) if self.course is not None else sm.Autopilot(
                    waypoints=track.ahead(track.m + self.reach), reach_m=self.reach)
            s.step(FORESEE_DT)
            track.at(s.x, s.y)
            poses.append((s.x, s.y, s.psi))
            if len(poses) == 15:
                least, poses = min(least, self.room(self.hull, poses).min()), []
                if least <= 0.0:
                    return 0.0
            if back is None:
                if not share and s.speed < 0.3:
                    break
            elif self.course is not None:
                if s.t - back > 3.0 * self.hull.lpp / max(s.speed, 0.5):
                    break
            elif s.autopilot.done or (track.off < 0.5 * self.hull.beam and
                                      abs(sm.wrap(s.autopilot.heading - s.psi)) < math.radians(5.0)):
                break
        want = float(self.way.sp["shore_m"])
        if self.beside is not None:                      # 0.9: she need not be nearer to the land than she was
            want = max(1.0, min(want, 0.9 * self.beside))
        if poses:
            least = min(least, self.room(self.hull, poses).min())
        return max(0.0, float(least)) / want

    def _intended(self, ship):
        """The course she would steer with nobody about."""
        if self.course is not None:
            return self.course
        ahead = self.track.ahead(self.track.m + self.reach)[0]
        return math.atan2(ahead[1] - ship.y, ahead[0] - ship.x)

    def _steer(self, heading):
        if self.pilot is self.route_pilot:
            self.pilot = sm.Autopilot(heading=heading)
        self.pilot.heading = sm.wrap(heading)


class AutomatedShip:
    """A participant's ship under `automation` (studytools.HostStudy): sailed by a Voyage until she is handed over."""

    def __init__(self, s, voyage, sp, others, current=(0.0, 0.0)):
        self.s, self.voyage, self.sp = s, voyage, sp
        self.others, self.current = others, current
        self.active = True                       # the automation has her (orders from the helm are not taken)
        self.events = []
        self.stopped = False
        self._arrived = False

    def where(self):
        """(speed in km/h, x, y in CARLA metres) for takeover.csv."""
        x, y, _, v = self.s.map_pose()
        return 3.6 * v, x, y

    def step(self, t, stopping):
        """Before the ships' step of this tick. stopping: nobody took over; `no_reaction` says what happens."""
        s, sh = self.s, self.s.ship
        requests = 0
        if stopping:
            if s.pilot is not None and s.pilot.waypoints:
                s.pilot = sm.Autopilot(heading=sh.psi)             # holds her heading while she has steerage way
            how = str(self.sp["takeover"]["no_reaction"]).lower()
            self.stopped = self.stopped or how == "stop" or sh.u <= 0.1
            sh.n_cmd = 0.0 if self.stopped else s.steps[self.sp["takeover"]["stop_step"]]
        else:
            self.voyage.step(t, sh, self.others, self.current)
            self.events += self.voyage.events
            self.voyage.events = []
            requests = self.voyage.requests
            if self.voyage.arrived and not self._arrived:
                self._arrived = True
                self.events.append(("ship_arrived", f"{s.name} at the end of her route, stop"))
                self.voyage.course = sh.psi
            s.pilot = self.voyage.pilot
        s.telegraph, s.rung = s.nearest_step(sh.n_cmd), False
        return requests

    def hand_over(self):
        """The person has her now: the rudder and the engine stand where the automation left them."""
        self.active, self.stopped = False, False
        s = self.s
        s.pilot = None
        s.helm = type(s.helm)(rudder_deg=math.degrees(s.ship.rudder_cmd))
        s.telegraph, s.rung = s.nearest_step(s.ship.n_cmd), False

    def resume(self):
        """The automation has her back: from the point of the route nearest to her."""
        self.active, self.stopped = True, False
        self._arrived = self.voyage.arrived = False
        self.voyage.resume(self.s.ship)


# -- config checks (validate.py) ---------------------------------------------------------------------------------

def check_triggers(triggers, where, error, points, takeover=False):
    """Problems in a ship's triggers."""
    if not isinstance(triggers, (list, tuple)):
        error(f"{where} triggers", "needs a list")
        return
    for k, trg in enumerate(triggers):
        w = f"{where} trigger {k + 1}"
        if not isinstance(trg, dict):
            error(w, "needs a mapping")
            continue
        for key in sorted(set(trg) - TRIGGER_KEYS):
            error(w, f"unknown key {key!r} ({', '.join(WHEN + DO)})")
        if not set(trg) & {"at_m", "at", "at_s", "cpa_m"}:
            error(w, "needs a condition: at_m, at, at_s or cpa_m")
        if not set(trg) & set(DO):
            error(w, f"does nothing ({', '.join(DO)})")
        if trg.get("takeover") and not takeover:
            error(w, "takeover is for a participant's ship with automation")
        for key in ("at_m", "at_s", "cpa_m", "tcpa_s", "speed_kn", "course_deg"):
            v = trg.get(key)
            if v is not None and (isinstance(v, bool) or not isinstance(v, (int, float)) or v < 0):
                error(w, f"{key} must be a number, 0 or more")
        if ("tcpa_s" in trg or "ship" in trg) and "cpa_m" not in trg:
            error(w, "tcpa_s and ship go with cpa_m")
        at = trg.get("at")
        if at is not None:
            if isinstance(at, (list, tuple)) and len(at) == 2:
                points(f"{w} at", [list(at)], "any")
            else:
                error(w, "at needs [lat, lon]")
