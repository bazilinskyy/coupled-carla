"""Ferries on a timetable: a ship of the fleet that lies at a berth, leaves on time, sails, comes alongside and waits.

    ships:
      whistle: true                  # one prolonged blast when she leaves a berth
      fleet:
      - id: ferry
        hull: ropax                  # any hull of the fleet's, {estimate: {...}}, or a small craft but the yacht
        speed_kn: 12                 # her service speed: the most she makes up time with
        timetable:
          berths:                    # two or more, called at in this order and round again
          - {name: north, at: [51.9756, 4.1222], heading_deg: 292, via: [[51.9745, 4.1230]]}
          - {name: south, at: [51.9708, 4.1262], heading_deg: 112}
          interval_s: 1800           # from one departure of hers to the next (at the other berth)
          first_s: 30                # the first one, s after the trial's start
          # departures: ["08:05", "08:20", ...]   instead: s of the trial, or the clock of simulation.time
          dwell_s: 120               # at the berth before the next departure
          double_ended: false        # true: she sails either way and never turns

at is where her middle lies when she is alongside, heading_deg her heading there; via the way from this berth to the
next (the way back to a berth without its own is the same way reversed, with two berths). Per berth `side`: the side
of hers that touches the quay, port or starboard (auto: the one away from the way out), or bow for a ramp she runs up
to.

Three ways of moving, each stated in the log:
- between the berths she is a ship like any other: the manoeuvring model (shipmodel.py, all_quadrants: she gathers way
  from rest by her own engine) steered along her route by shiproute.Voyage, giving way by colregs.py when that is on;
- her engine order follows the timetable: every few seconds the speed that brings her to the berth on time, between
  `min_kn` and speed_kn, and never more than what she can still take off in the water left (slowdown(): her own model
  run with the engine at BRAKE of full astern);
- at the berths she is ASSISTED. The model has no thrusters and no tugs, and a ship cannot be brought alongside with a
  propeller and a rudder at no speed; so from `assist_m` before the berth, and until she lies clear of it on leaving, a
  simple control moves her: sideways, along and round, with bounded accelerations and speeds (ASSIST), to a point clear
  of the quay, then square to it onto the berth, touching at about 0.1 m/s. Wind and current do not move her
  meanwhile: her thrusters are taken to hold her. She is alongside within ALONGSIDE_M and ALONGSIDE_DEG of the berth,
  and the log says how far off and how fast she was.

A departure waits while another ship is about to pass close to the berth (`ferry_waits`), and until she has lain there
`min_dwell_s`. ferries.csv has every arrival and departure with its delay; events.csv the same as ferry_arrived and
ferry_departed.

The prolonged blast on leaving a berth is rule 34(g) of the US inland rules (33 CFR 83.34(g)); the international rules
have none there, and many harbours do without: it follows `ships.whistle`.

ASSUMED (our choices): the numbers of ASSIST and DEFAULTS. LEFT OUT: the road side (cars that queue at the slip,
drive on and off), passengers on the gangway, mooring lines, ramps and doors that move; giving way while
she is assisted.
"""
import csv
import math
from pathlib import Path
from types import SimpleNamespace

from . import shipmodel as sm
from . import shiproute, smallcraft

DEFAULTS = {"interval_s": None, "departures": None, "first_s": 0.0, "dwell_s": 120.0, "min_dwell_s": None,
            "double_ended": False, "min_kn": 3.0, "assist_kn": 4.0, "assist_m": None, "clear_m": None}
KEYS = set(DEFAULTS) | {"berths"}
BERTH_KEYS = {"name", "at", "heading_deg", "via", "side"}
SIDES = ("auto", "port", "starboard", "bow")
ASSIST = {"accel": 0.05,            # m/s^2: along and sideways
          "side_mps": 0.6,          # m/s: from the point clear of the quay to the berth and back
          "touch_mps": 0.1,         # m/s: over the last TOUCH_M
          "turn_dps": 1.0,          # deg/s: round, on the spot, ...
          "end_mps": 0.5,           # m/s: ... her ends no faster than this
          "turn_s": 20.0}           # s: to that rate from rest
CRAFT_ASSIST = {"accel": 0.3, "side_mps": 0.6, "touch_mps": 0.1, "turn_dps": 12.0, "end_mps": 1.0, "turn_s": 3.0}
                                    # ... of a small craft (smallcraft.py): a boatman's hand on engine and helm
TOUCH_M = 2.0
ALONGSIDE_M, ALONGSIDE_DEG = 0.3, 1.0
CLEAR_M, CLEAR_DEG = 4.0, 4.0       # the point clear of the quay is reached when this near
BRAKE = 0.8                         # of full astern: how she takes her way off
PLAN_S, CRAFT_PLAN_S = 2.0, 0.5                        # s: how often the speed for the timetable is worked out
BERTHS_S, CRAFT_BERTHS_S = 240.0, 60.0                    # s: at least what leaving, gathering way and berthing add (for the config check)
EARLY_S = 30.0                      # s: she aims to be alongside this much early (gathering and losing way cost time)
WAIT_LOOK_S = 240.0                 # s: another ship that will pass this soon ...
CSV = ["t_s", "ship", "berth", "what", "planned_s", "delay_s", "off_m", "speed_mps"]


# -- the timetable -------------------------------------------------------------------------------------------------

def clock_s(v):
    """"HH:MM" or "HH:MM:SS" -> s of the day; None: not a clock time."""
    parts = str(v).split(":")
    if len(parts) not in (2, 3):
        return None
    try:
        n = [int(p) for p in parts]
    except ValueError:
        return None
    return 3600 * n[0] + 60 * n[1] + (n[2] if len(n) == 3 else 0) if n[0] < 24 and all(0 <= k < 60 for k in n[1:]) \
        else None


def start_clock(when):
    """The s of the day of the trial's start from simulation.time ("now", "HH:MM" or a date and time); None: unset."""
    text = str(when or "").strip()
    if text == "now":
        import time
        n = time.localtime()
        return 3600 * n.tm_hour + 60 * n.tm_min + n.tm_sec
    return clock_s(text.replace("T", " ").split(" ")[-1]) if text else None


class Timetable:
    """departure(k), arrival(k): when her k-th departure and the arrival after it are due (s); None: no more."""

    def __init__(self, spec, start=None):
        o = {**DEFAULTS, **spec}
        self.dwell = float(o["dwell_s"])
        self.min_dwell = 0.5 * self.dwell if o["min_dwell_s"] is None else float(o["min_dwell_s"])
        self.first, self.interval = float(o["first_s"] or 0.0), o["interval_s"]
        self.list = None
        if o["departures"] is not None:
            self.list = []
            for v in o["departures"]:
                c = clock_s(v) if isinstance(v, str) else None
                if c is None:
                    self.list.append(float(v))
                    continue
                if start is None:
                    raise ValueError(f"departure {v!r} is a clock time: set simulation.time")
                d = c - start
                self.list.append(float(d if d > -43200 else d + 86400))      # past midnight
            self.list = [d for d in self.list if d >= 0]

    def departure(self, k):
        if self.list is not None:
            return self.list[k] if k < len(self.list) else None
        return self.first + k * float(self.interval)

    def arrival(self, k):
        d = self.departure(k + 1)
        return None if d is None else d - self.dwell


# -- speed ---------------------------------------------------------------------------------------------------------

def full_astern(hull):
    return getattr(hull, "astern", None) or sm.astern_revolutions(hull)


def slowdown(hull, fast_kn, slow_kn, dt=1.0, max_s=1800.0):
    """[(m to go, speed m/s)]: her speed with the engine at BRAKE of full astern (a small craft: stopped), from fast to slow, in calm water."""
    s = getattr(hull, "ship_class", sm.Ship).at_speed(hull, fast_kn, all_quadrants=True)     # a ship or a small craft
    s.autopilot = sm.Autopilot(heading=0.0)
    s.n_cmd = 0.0 if smallcraft.is_craft(hull) else BRAKE * full_astern(hull)        # a boat only throttles back
    run = [(0.0, s.speed)]
    while s.speed > slow_kn * sm.KNOT and s.t < max_s:
        s.step(dt)
        run.append((s.x, s.speed))
    end = run[-1][0]
    return [(end - x, v) for x, v in run][::-1]


def allowed(profile, to_go):
    """The most speed (m/s) with to_go m left until she must be slow."""
    if to_go <= profile[0][0]:
        return profile[0][1]
    for (d0, v0), (d1, v1) in zip(profile, profile[1:]):
        if to_go <= d1:
            return v0 + (v1 - v0) * (to_go - d0) / max(1e-9, d1 - d0)
    return profile[-1][1]


def time_for(profile, to_go, v, step=20.0):
    """s over to_go m at v m/s, slower where the profile says so."""
    n = max(1, int(math.ceil(to_go / step)))
    h = to_go / n
    return sum(h / max(0.1, min(v, allowed(profile, (i + 0.5) * h))) for i in range(n))


def speed_for(profile, to_go, left_s, lo, hi):
    """The speed (m/s, between lo and hi) that covers to_go m in left_s."""
    if to_go <= 0 or left_s <= 0 or time_for(profile, to_go, hi) >= left_s:
        return hi
    if time_for(profile, to_go, lo) <= left_s:
        return lo
    a, b = lo, hi
    for _ in range(20):
        m = 0.5 * (a + b)
        a, b = (m, b) if time_for(profile, to_go, m) > left_s else (a, m)
    return 0.5 * (a + b)


# -- the assisted control ------------------------------------------------------------------------------------------

def _towards(v, want, most):
    """v moved towards want by at most `most` (vectors)."""
    d = (want[0] - v[0], want[1] - v[1])
    n = math.hypot(*d)
    return want if n <= most else (v[0] + d[0] * most / n, v[1] + d[1] * most / n)


def handling(hull):
    """The assisted control's numbers for her."""
    return CRAFT_ASSIST if smallcraft.is_craft(hull) else ASSIST


def turn_rate(lpp, how=ASSIST):
    """The yaw rate (rad/s) at most of a ship of this length under the assisted control."""
    return min(math.radians(how["turn_dps"]), how["end_mps"] / (0.5 * lpp))


def assist(pose, vel, rate, target, dt, top, most, touch=False, how=ASSIST):
    """One step of the assisted control: ((north, east, heading), (vn, ve), yaw rate rad/s) from the same, towards the
    target pose. top: m/s at most; most: rad/s at most; touch: a berth, the last TOUCH_M at touch_mps."""
    n, e, psi = pose
    dn, de = target[0] - n, target[1] - e
    d = math.hypot(dn, de)
    a = how["accel"]
    if touch:
        v = how["touch_mps"] + math.sqrt(1.2 * a * max(0.0, d - TOUCH_M)) if d > 0.02 else 0.0
    else:
        v = math.sqrt(1.2 * a * d)
    v = min(top, v, d / dt)
    want = (dn / d * v, de / d * v) if d > 1e-6 else (0.0, 0.0)
    vel = _towards(vel, want, a * dt)
    err = sm.wrap(target[2] - psi)
    acc = most / how["turn_s"]
    r = math.copysign(min(most, math.sqrt(1.2 * acc * abs(err)), abs(err) / dt), err)
    rate += max(-acc * dt, min(acc * dt, r - rate))
    return (n + vel[0] * dt, e + vel[1] * dt, sm.wrap(psi + rate * dt)), vel, rate


def near(pose, target, m, deg):
    return math.hypot(pose[0] - target[0], pose[1] - target[1]) <= m and \
        abs(sm.wrap(pose[2] - target[2])) <= math.radians(deg)


# -- the berths ----------------------------------------------------------------------------------------------------

class Berth:
    def __init__(self, name, n, e, psi, side, via):
        self.name, self.n, self.e, self.psi, self.side, self.via = name, n, e, psi, side, via

    def clear(self, clear_m, lpp):
        """The point clear of the quay: square off the side that touches, or straight astern of a ramp."""
        c, s = math.cos(self.psi), math.sin(self.psi)
        if self.side == "bow":
            d = 0.5 * lpp + clear_m
            return self.n - d * c, self.e - d * s
        k = clear_m if self.side == "port" else -clear_m           # port alongside: off to starboard
        return self.n - k * s, self.e + k * c


def berths(spec, to_ne):
    """[Berth], the sides and the ways between them settled. to_ne([lat, lon]) -> (north, east)."""
    rows = spec["berths"]
    out = []
    for i, b in enumerate(rows):
        n, e = to_ne(b["at"])
        out.append(Berth(str(b.get("name") or f"berth {i + 1}"), n, e, math.radians(float(b["heading_deg"])),
                         b.get("side", "auto"), [to_ne(p) for p in b.get("via") or []]))
    if len(out) == 2:
        a, b = out
        if "via" not in rows[1] or rows[1]["via"] is None:
            b.via = a.via[::-1]
        elif "via" not in rows[0] or rows[0]["via"] is None:
            a.via = b.via[::-1]
    for i, b in enumerate(out):
        if b.side == "auto":                    # the way out lies to starboard of her heading: her port side touches
            nxt = out[(i + 1) % len(out)]
            n, e = b.via[0] if b.via else (nxt.n, nxt.e)
            b.side = "port" if -(n - b.n) * math.sin(b.psi) + (e - b.e) * math.cos(b.psi) >= 0 else "starboard"
    return out


# -- the ferry -----------------------------------------------------------------------------------------------------

class Ferry:
    """The timetable of one ship of the fleet (ships.AIShip.ferry). step() each tick: True when she was moved here
    (moored or assisted), False when she sails by her voyage and the manoeuvring model."""

    def __init__(self, spec, hull, speed_kn, to_ne, start=None):
        o = {**DEFAULTS, **spec}
        self.hull, self.speed_kn, self.double = hull, float(speed_kn), bool(o["double_ended"])
        self.table = Timetable(spec, start)
        # a ship that turns there needs half her length of water, one that never turns only room to get under way
        turns = 0.0 if self.double else 0.5 * (hull.lpp - hull.beam) + 10.0
        self.clear_m = float(o["clear_m"] or max(15.0, hull.beam, turns))
        self.assist_m = float(o["assist_m"] or (40.0 if smallcraft.is_craft(hull) else max(100.0, 1.5 * hull.lpp)))
        self.assist_kn = min(float(o["assist_kn"]), self.speed_kn)
        self.min_kn = min(float(o["min_kn"]), self.speed_kn)
        self.berths = berths(spec, to_ne)
        self.how, self.small = handling(hull), smallcraft.is_craft(hull)
        self.turn = turn_rate(hull.lpp, self.how)
        self.psi0 = 0.0                         # her heading at the berth she leaves
        self.braking = False
        self.k, self.at = 0, 0                  # her k-th departure, from berth `at`
        self.state = "moored"                   # moored | leaving | sailing | approaching | berthing
        self.since = 0.0                        # when she came alongside
        self.vel, self.rate = (0.0, 0.0), 0.0
        self.flipped = False                    # a double-ended ship under way with her other end first
        self.profile = slowdown(hull, self.speed_kn, self.assist_kn)
        self.calls = []                         # rows of ferries.csv not yet written
        self.count, self.delays = {"departed": 0, "arrived": 0}, []
        self.waiting = False
        self._plan, self._berthing_s = -1e9, 0.0
        self._f = None

    # -- the way
    def here(self):
        return self.berths[self.at % len(self.berths)]

    def there(self):
        return self.berths[(self.at + 1) % len(self.berths)]

    def leg(self):
        """[(north, east)] from clear of this berth to clear of the next."""
        a, b = self.here(), self.there()
        L = self.hull.lpp
        return [a.clear(self.clear_m, L), *a.via, b.clear(self.clear_m, L)]

    def pose(self):
        b = self.here()
        return b.n, b.e, b.psi

    def _course(self, pts, k):
        return math.atan2(pts[k + 1][1] - pts[k][1], pts[k + 1][0] - pts[k][0])

    def _heading(self, psi, now):
        """The heading she takes for a berth's or a course's psi: a double-ended ship the nearer of the two."""
        return sm.wrap(psi + math.pi) if self.double and abs(sm.wrap(psi - now)) > math.pi / 2 else psi

    def berthing_s(self):
        """How long the assisted part of this leg's end takes: a dry run of it."""
        pts, b = self.leg(), self.there()
        psi = self._course(pts, len(pts) - 2)
        end = pts[-1]
        pose = (end[0] - self.assist_m * math.cos(psi), end[1] - self.assist_m * math.sin(psi), psi)
        v = self.assist_kn * sm.KNOT
        vel, rate, t = (v * math.cos(psi), v * math.sin(psi)), 0.0, 0.0
        hb = self._heading(b.psi, psi)
        stage, dt = 0, 0.5
        while t < 3600.0:
            target = (*end, hb) if stage == 0 else (b.n, b.e, hb)
            pose, vel, rate = assist(pose, vel, rate, target, dt, v if stage == 0 else self.how["side_mps"],
                                     self.turn, stage == 1, self.how)
            t += dt
            if stage == 0 and near(pose, target, CLEAR_M, CLEAR_DEG):
                stage = 1
            elif stage == 1 and near(pose, target, ALONGSIDE_M, ALONGSIDE_DEG):
                break
        return t

    # -- each tick
    def _put(self, ship, pose, dt, current):
        """The assisted control's motion as the ship's state: her velocity through the water carries the current off."""
        ship.x, ship.y, ship.psi = pose
        ship.u, ship.vm = sm.to_body(self.vel[0] - current[0], self.vel[1] - current[1], ship.psi)
        ship.r = self.rate
        ship.rudder_cmd = ship.delta = 0.0
        ship.n_cmd = 0.0
        ship.n *= math.exp(-dt / max(1.0, getattr(ship.hull, "rpm_lag_s", 0.0) or 1.0))
        ship.t += dt

    def _call(self, t, s, berth, what, planned, off=None, speed=None):
        delay = None if planned is None else t - planned
        self.count[what] += 1
        if what == "arrived" and delay is not None:
            self.delays.append(delay)
        self.calls.append([f"{t:.1f}", s.name, berth.name, what, "" if planned is None else f"{planned:.1f}",
                           "" if delay is None else f"{delay:.1f}", "" if off is None else f"{off:.2f}",
                           "" if speed is None else f"{speed:.2f}"])
        text = f"{s.name} {'at' if what == 'arrived' else 'from'} {berth.name}"
        if delay is not None:
            text += f", {delay:+.0f} s"
        if off is not None:
            text += f", {off:.2f} m off at {speed:.2f} m/s"
        return (f"ferry_{what}", text)

    def blocked(self, s, others):
        """The name of a ship that will soon pass close to the water she leaves into, or None."""
        n, e = self.here().clear(self.clear_m, self.hull.lpp)
        me = SimpleNamespace(x=n, y=e)
        for o in others:
            reach = 0.75 * self.hull.lpp + 0.5 * o.hull.lpp
            if math.hypot(*o.vel) < 0.3:
                continue
            cpa, tcpa = shiproute.closest_approach((me.x, me.y), (0.0, 0.0), (o.x, o.y), o.vel)
            if cpa < reach and tcpa < WAIT_LOOK_S and (tcpa > 0 or math.hypot(o.x - n, o.y - e) < reach):
                return o.name
        return None

    def step(self, world, s, t, dt):
        """world: ships.ShipWorld, for her voyage, the other ships, the whistle, the events."""
        ship, cur = s.ship, world.env.current_ne() if world.env is not None else (0.0, 0.0)
        tell = lambda ev: world.events.append((ev[0], world._aid(s), ev[1]))      # noqa: E731
        if self.state == "moored":
            self.vel, self.rate = (0.0, 0.0), 0.0
            self._put(ship, (ship.x, ship.y, ship.psi), dt, cur)
            due = self.table.departure(self.k)
            if due is None or t < due or (self.k and t < self.since + self.table.min_dwell):
                return True
            who = self.blocked(s, world.seen_by(s))
            if who:
                if not self.waiting:
                    self.waiting = True
                    tell(("ferry_waits", f"{s.name} at {self.here().name} for {who}"))
                return True
            self.waiting, self.state, self.psi0 = False, "leaving", ship.psi
            tell(self._call(t, s, self.here(), "departed", due))
            if world.cfg.get("whistle"):
                world.whistle(s, "long")
            return True
        if self.state == "leaving":
            pts = self.leg()
            psi = self._heading(self._course(pts, 0), ship.psi)
            clear = pts[0]
            # off the quay, and round only as far as her ends stay off it
            b, half = self.here(), 0.5 * self.hull.lpp
            off = math.hypot(ship.x - b.n, ship.y - b.e)
            most = 0.0 if b.side == "bow" and off < half else math.asin(min(1.0, 0.7 * off / half))
            swing = sm.wrap(psi - self.psi0)
            free = math.hypot(ship.x - clear[0], ship.y - clear[1]) <= CLEAR_M
            target = (*clear, psi if abs(swing) <= most or free else self.psi0 + math.copysign(most, swing))
            pose, self.vel, self.rate = assist((ship.x, ship.y, ship.psi), self.vel, self.rate, target, dt,
                                               self.how["side_mps"] if self.here().side != "bow" else 1.0, self.turn,
                                               how=self.how)
            self._put(ship, pose, dt, cur)
            if near(pose, (*clear, psi), CLEAR_M, CLEAR_DEG):
                self._cast_off(world, s, t)
            return True
        if self.state == "sailing":
            v = s.voyage
            to_go = v.track.length - v.track.m - self.assist_m
            if v.arrived or to_go <= 0.0:
                self.state = "approaching"
                self.vel, self.rate = ship.velocity_ne(), ship.r
            else:
                if t - self._plan >= (CRAFT_PLAN_S if self.small else PLAN_S):
                    self._plan = t
                    self._order(s, t, to_go, cur)
                if self.braking:                # the voyage orders ahead only
                    ship.n_cmd = BRAKE * full_astern(self.hull)
                return False
        b, L = self.there(), self.hull.lpp
        now = (ship.x, ship.y, ship.psi)
        psi = self._heading(b.psi, ship.psi)
        clear = b.clear(self.clear_m, L)
        if self.state == "approaching":
            pose, self.vel, self.rate = assist(now, self.vel, self.rate, (*clear, psi), dt, self.assist_kn * sm.KNOT,
                                               self.turn, how=self.how)
            if near(pose, (*clear, psi), CLEAR_M, CLEAR_DEG):
                self.state = "berthing"
        else:
            pose, self.vel, self.rate = assist(now, self.vel, self.rate, (b.n, b.e, psi), dt,
                                               self.how["side_mps"] if b.side != "bow" else 1.0, self.turn, True, self.how)
            if near(pose, (b.n, b.e, psi), ALONGSIDE_M, ALONGSIDE_DEG):
                off, speed = math.hypot(pose[0] - b.n, pose[1] - b.e), math.hypot(*self.vel)
                tell(self._call(t, s, b, "arrived", self.table.arrival(self.k), off, speed))
                self.state, self.since, self.vel, self.rate = "moored", t, (0.0, 0.0), 0.0
                self.k, self.at = self.k + 1, self.at + 1
        self._put(ship, pose, dt, cur)
        return True

    def _cast_off(self, world, s, t):
        """Clear of the berth: her voyage to the next one, by the manoeuvring model from here."""
        ship, pts = s.ship, self.leg()
        if self.double and abs(sm.wrap(self._course(pts, 0) - ship.psi)) > math.pi / 2:   # her other end is ahead
            ship.psi, ship.u, ship.vm = sm.wrap(ship.psi + math.pi), -ship.u, -ship.vm
            self.flipped = not self.flipped
        s.route, s.speed_kn = pts, self.speed_kn
        rules = s.spec.get("colregs", world.cfg.get("colregs", False))
        s.voyage = world.voyage(s, pts, self.speed_kn, {"colregs": rules})
        ship.autopilot = s.voyage.pilot
        self._berthing_s, self._plan, self.state = self.berthing_s(), -1e9, "sailing"

    def _order(self, s, t, to_go, current):
        """Her engine order: on time, and slow enough for the water left before the berth."""
        v, ship = s.voyage, s.ship
        most = allowed(self.profile, 0.9 * to_go)
        due = self.table.arrival(self.k)
        lo, hi = self.min_kn * sm.KNOT, self.speed_kn * sm.KNOT
        want = hi if due is None else speed_for(self.profile, to_go, due - EARLY_S - t - self._berthing_s, lo, hi)
        psi = v.track.pose(v.track.m)[2]
        along = current[0] * math.cos(psi) + current[1] * math.sin(psi)       # the current helps or hinders
        want = max(0.5 * lo, min(hi, want - along))
        want = min(want, most)
        self.braking = ship.u > max(most, want + 0.5)
        if self.braking:                        # below what she makes, so that the order changes when she stops braking
            want = sm.KNOT
        v.speed_kn = round(want / sm.KNOT, 1)

    # -- logs
    @property
    def assisted(self):
        """Whether the control here moves or holds her, not the manoeuvring model."""
        return self.state != "sailing"

    def totals(self):
        mean = round(sum(self.delays) / len(self.delays), 1) if self.delays else None
        return {**self.count, "mean_arrival_delay_s": mean}

    def write(self, out):
        """ferries.csv: every arrival and departure since the last call."""
        if not self.calls:
            return
        path = Path(out) / "ferries.csv"
        new = not path.exists()
        with open(path, "a", newline="", encoding="utf-8") as f:
            w = csv.writer(f, delimiter=";")
            if new:
                w.writerow(CSV)
            w.writerows(self.calls)
        self.calls = []


# -- config checks (ships.check_config) ----------------------------------------------------------------------------

def check(spec, where, error, warn, points, when=None):
    """The `timetable` of a fleet entry."""
    tt, w = spec["timetable"], f"{where} timetable"
    if not isinstance(tt, dict):
        error(w, "needs a mapping")
        return
    if smallcraft.mine(spec.get("hull")):
        try:
            sails = smallcraft.make(spec["hull"]).propulsion == "sail"
        except (KeyError, TypeError, ValueError):
            sails = False                                # named by smallcraft.check_fleet
        if sails:
            error(w, "a yacht goes where the wind lets her: no timetable")
    for k in sorted(set(tt) - KEYS):
        error(w, f"unknown key {k!r} ({', '.join(sorted(KEYS))})")
    for k in ("route", "track", "triggers", "advance_s", "start_s", "at_end"):
        if spec.get(k):
            error(where, f"{k} does not go with a timetable: she sails between its berths")
    kn = spec.get("speed_kn")
    if kn is not None and (isinstance(kn, bool) or not isinstance(kn, (int, float)) or not 1.0 <= kn <= 50.0):
        error(f"{where} speed_kn", f"{kn!r}: a number from 1 to 50 (her service speed)")
    bs = tt.get("berths")
    if not isinstance(bs, list) or len(bs) < 2:
        error(f"{w} berths", "needs at least two berths")
        bs = []
    ok = bool(bs)
    for i, b in enumerate(bs):
        wb = f"{w} berths[{i}]"
        if not isinstance(b, dict):
            error(wb, "needs a mapping")
            ok = False
            continue
        for k in sorted(set(b) - BERTH_KEYS):
            error(wb, f"unknown key {k!r} ({', '.join(sorted(BERTH_KEYS))})")
        at = b.get("at")
        if not isinstance(at, (list, tuple)) or len(at) != 2 or not all(isinstance(v, (int, float)) for v in at):
            error(f"{wb} at", "needs [lat, lon]: where her middle lies when she is alongside")
            ok = False
        else:
            points(f"{wb} at", [at], "any")
        if not isinstance(b.get("heading_deg"), (int, float)):
            error(f"{wb} heading_deg", "needs her heading alongside (deg)")
        if b.get("side", "auto") not in SIDES:
            error(f"{wb} side", f"{b.get('side')!r} is not {', '.join(SIDES)}")
        if b.get("via"):
            points(f"{wb} via", b["via"], "any")
    names = [str(b.get("name")) for b in bs if isinstance(b, dict) and b.get("name")]
    if len(set(names)) < len(names):
        error(f"{w} berths", "two berths have the same name")
    for k, lo in (("interval_s", 1.0), ("first_s", 0.0), ("dwell_s", 0.0), ("min_dwell_s", 0.0), ("min_kn", 0.5),
                  ("assist_kn", 1.0), ("assist_m", 20.0), ("clear_m", 5.0)):
        v = tt.get(k)
        if v is not None and (isinstance(v, bool) or not isinstance(v, (int, float)) or v < lo):
            error(f"{w} {k}", f"{v!r}: a number of at least {lo:g}")
            ok = False
    if not isinstance(tt.get("double_ended", False), bool):
        error(f"{w} double_ended", "true or false")
    dep = tt.get("departures")
    if (dep is None) == (tt.get("interval_s") is None):
        error(w, "needs interval_s or departures (one of the two)")
        return
    if dep is not None and (not isinstance(dep, list) or not dep):
        error(f"{w} departures", 'needs a list: s of the trial, or clock times "HH:MM"')
        return
    if not ok:
        return
    try:
        table = Timetable(tt, start_clock(when))
    except (TypeError, ValueError) as err:
        error(f"{w} departures", str(err))
        return
    if table.list is not None and any(b <= a for a, b in zip(table.list, table.list[1:])):
        error(f"{w} departures", "must be in time order")
        return
    # is there time enough? the straight way between the berths at her service speed against the timetable's
    kn = spec.get("speed_kn")
    due, left = table.arrival(0), table.departure(0)
    if due is None or left is None or not isinstance(kn, (int, float)):
        return
    for i, b in enumerate(bs):
        c = bs[(i + 1) % len(bs)]
        try:
            way = [b["at"], *(b.get("via") or []), c["at"]]
            m = sum(math.hypot((q[0] - p[0]) * 111320.0, (q[1] - p[1]) * 111320.0 * math.cos(math.radians(p[0])))
                    for p, q in zip(way, way[1:]))
        except (TypeError, IndexError):
            continue
        need = m / (kn * sm.KNOT) + (CRAFT_BERTHS_S if smallcraft.mine(spec.get("hull")) else BERTHS_S)
        if need > due - left:
            warn(w, f"{b.get('name', i)} to {c.get('name', i + 1)} is {m:.0f} m: at {kn:g} kn and with the time "
                    f"to leave, gather way and berth at least {need:.0f} s, and the timetable leaves "
                    f"{due - left:.0f} s: she will be late")
