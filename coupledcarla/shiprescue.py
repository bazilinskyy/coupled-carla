"""Rescue craft on the water: a lifeboat, a police boat or a fire boat that is called out, goes at speed with a blue
light and siren to a place or to a ship (a participant's too, e.g. once she has run aground), slows down and keeps
station beside her; and AI ships that give such a craft room. (On the road: emergency.py.)

    ships:
      make_way: true                 # the AI ships with a route of their own give her room (or per ship: make_way)
      fleet:
      - id: lifeboat
        hull: lifeboat               # lifeboat | police_boat | fire_boat (shipmodel.py), or any other hull
        route: [[51.9790, 4.1230], [51.9780, 4.1225]]     # her berth, and a point ahead of her as she lies there
        mission: {to_ship: helm, when: aground, delay_s: 20}

`mission` (Mission; DEFAULTS): `to: [lat, lon]` or `to_ship`: a ship's id or a participant's role. She is called at
`start_s`, or with `when` once that ship is `aground`, in `contact` with another, or either (`trouble`), and leaves her
berth `delay_s` later. She sails at `speed_kn` on a way over the water of the map (water_way: A* over a grid, clear of
the shore and of the ship she goes to), planned again as the ship moves, slows down so as to arrive at rest beside her
(`slow_mps2`), and lies `beside_m` from her side, on the side with water enough that is nearer, until `stay_s` later
(null: to the end), when she goes home. With other ships in her way she alters course by colregs.py, with the small
distances of `colregs` below: she is small and turns within two or three lengths.

`light: true` shows a blue flashing light all round her on the pictures from ships (shiplights.py), `siren: true`
sounds one while she is under way with it (soundscape.py), and she blows one long blast as she leaves. Radars on
participants' ships ring her in blue and name her (shipdisplay.py).

`make_way` (MAKE_WAY): a ship that sails a route and sees a craft with her blue light on under way that would pass close
moves to the starboard side of her route by `aside_m`, as far as there is water, and keeps `slow` of her speed until the
craft is past and clear. What colregs.py makes her do comes first. Without the setting nothing changes.

Logged: events rescue_called, rescue_under_way, rescue_slows, rescue_on_station, rescue_leaves, rescue_home,
rescue_no_way, ship_makes_way, ship_way_made; her track in ships.csv. analyse() makes analysis/rescues.csv.

ASSUMED (our choices): the particulars of the three hulls (generic craft, no particular class) and every number below.
The hulls' coefficients are shipmodel.estimate_hull's, for displacement ships: a planing boat's lift, trim and spray
are not in it, so their speeds stay at 14 to 22 knots, below what such boats reach. Beside the ship the model of one
screw and rudder cannot hold her: there she is moved like a craft with thrusters or water jets, at most `creep_mps` over
the ship's own velocity with `creep_mps2`, against wind and current (_hold). Left out: lines, towing off, taking
people on board, fire monitors, waves on a small boat, talk on the radio.
"""
import csv
import heapq
import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from . import colregs, smallcraft
from . import shipmodel as sm
from .colregs import closest_approach
from .shiproute import Track, Voyage

WHEN = ("start", "aground", "contact", "trouble")
DEFAULTS = {
    "to": None, "to_ship": None,
    "when": "start",             # what calls her: start (at start_s) | aground | contact | trouble (either)
    "start_s": 0.0,              # not before this trial time
    "delay_s": 20.0,             # from the call to leaving the berth
    "speed_kn": None,            # None: the hull's service speed
    "beside_m": 6.0,             # between the two hulls' sides
    "slow_mps2": 0.15,           # how she slows down for the ship: speed = sqrt(2 x this x the distance to go)
    "stay_s": None,              # on station for so long, then home; None: to the end
    "light": True, "siren": True,
    "colregs": {"cpa_m": 60.0, "tcpa_s": 45.0, "stand_on_s": 45.0, "shore_m": 8.0},     # towards other ships
}
CLEAR_M = 8.0                    # water between her side and the shore on the way, where there is that much
CREEP_MPS, CREEP_MPS2, TURN_DPS = 1.5, 0.3, 6.0       # on station: over the ship's velocity; how fast she turns
STUCK_S = 12.0                   # this long without way though she wants it: against the shore
TURN_KN = 6.0                    # while she has to turn by more than 60 deg
PLAN_S = 5.0                     # looks at her way again this often
GOOD_M = 20.0                    # the side with this much water, when only one has
CELL_M = 15.0                    # water_way's grid
REACH = 20000                    # ... at most so many cells looked at

AIM_L = 3.0                      # making way, she steers for a point this many lengths on

MAKE_WAY = {
    "within_m": 1500.0,          # reacts to a craft nearer than this ...
    "cpa_m": 150.0,              # ... that would pass within this,
    "tcpa_s": 180.0,             # ... within this time
    "aside_m": "auto",           # to starboard of her route: auto = two of her beams, at least 20 m
    "slow": 0.6,                 # of her speed
    "clear_m": 200.0,            # goes back once the craft is past and this far off
}


def mission_settings(m):
    return {**DEFAULTS, **(m or {}), "colregs": {**DEFAULTS["colregs"], **((m or {}).get("colregs") or {})}}


def make_way_settings(value):
    if not value:
        return None
    return {**MAKE_WAY, **(value if isinstance(value, dict) else {})}


# -- the way over the water ------------------------------------------------------------------------------------------

def _boxed(points, ship):
    """How far each point (north, east) lies outside the ship's box (m, below 0: inside)."""
    c, s = math.cos(ship.psi), math.sin(ship.psi)
    d = points - np.array([ship.x, ship.y])
    a, b = np.abs(d[:, 0] * c + d[:, 1] * s), np.abs(-d[:, 0] * s + d[:, 1] * c)
    return np.maximum(a - ship.hull.lpp / 2, b - ship.hull.beam / 2)


def water_way(water, start, goal, need, cell=CELL_M):
    """[(north, east), ...] from start (left out) to goal over water: water(points) -> metres of water at each, and
    `need` of it wanted. A* over a grid, the corners it does not need taken out. None: there is no way. Off the map
    (water inf) nothing is known: she keeps to the map."""
    start, goal = np.asarray(start, float), np.asarray(goal, float)

    def free(points):
        w = np.asarray(water(points), float)
        return (w >= need) & np.isfinite(w)

    def straight(a, b):
        n = max(2, int(math.dist(a, b) / (cell / 3.0)) + 1)
        way = a + (b - a) * np.linspace(0.0, 1.0, n)[:, None]
        # near the ends she may have less water than she wants, but no land
        w = np.asarray(water(way), float)
        ends = np.minimum(np.hypot(*(way - start).T), np.hypot(*(way - goal).T)) < 2.5 * cell
        return bool(np.all((w >= need) | (ends & (w > 0.0))))
    if straight(start, goal):
        return [tuple(map(float, goal))]
    known, came, cost = {}, {}, {(0, 0): 0.0}
    end = tuple(int(round(v)) for v in (goal - start) / cell)
    heap, looked = [(math.hypot(*end), (0, 0))], 0
    around = [(i, j) for i in (-1, 0, 1) for j in (-1, 0, 1) if i or j]
    while heap and looked < REACH:
        _, at = heapq.heappop(heap)
        if at == end:
            break
        looked += 1
        new = [q for q in ((at[0] + i, at[1] + j) for i, j in around) if q not in known]
        if new:
            p = start + np.array(new, float) * cell
            w = np.asarray(water(p), float)
            near = np.minimum(np.hypot(*(p - start).T), np.hypot(*(p - goal).T)) < 2.5 * cell
            known.update(zip(new, ((w >= need) & np.isfinite(w)) | (near & (w > 0.0))))
        for i, j in around:
            q = (at[0] + i, at[1] + j)
            c = cost[at] + math.hypot(i, j)
            if (known[q] or q == end) and c < cost.get(q, math.inf) - 1e-9:
                cost[q], came[q] = c, at
                heapq.heappush(heap, (c + math.hypot(q[0] - end[0], q[1] - end[1]), q))
    if end not in came:
        return None
    cells = [end]
    while cells[-1] in came:
        cells.append(came[cells[-1]])
    way = [start] + [start + np.array(q, float) * cell for q in reversed(cells[1:-1])] + [goal]
    out, k = [], 0
    while k < len(way) - 1:                              # as far ahead as she can go straight
        n = next((n for n in range(len(way) - 1, k + 1, -1) if straight(way[k], way[n])), k + 1)
        out.append(tuple(map(float, way[n])))
        k = n
    return out


def berth_beside(hull, target, beside_m, at, water=None):
    """(north, east, heading) of a place alongside the ship `target` (x, y, psi, hull), beside_m from her side, for a
    hull that comes from `at`: on the nearer side with water for her, amidships, else towards the bow or the stern;
    None: there is no water beside her."""
    off = (target.hull.beam + hull.beam) / 2.0 + beside_m
    c, s = math.cos(target.psi), math.sin(target.psi)
    best = None
    for along in (0.0, 0.3, -0.3, 0.45, -0.45):
        for side in (1.0, -1.0):
            a, b = along * target.hull.lpp, side * off
            n, e = target.x + a * c - b * s, target.y + a * s + b * c
            wet = 1e3 if water is None else float(min(water(np.array(
                [[n + q * hull.lpp / 2 * c, e + q * hull.lpp / 2 * s] for q in (-1.0, 0.0, 1.0)]))))
            wet = 1e3 if math.isinf(wet) else wet
            if wet < hull.beam / 2 + 2.0:
                continue
            value = math.dist((n, e), at) + abs(a) + (100.0 if wet < GOOD_M else 0.0)
            if best is None or value < best[0]:
                best = (value, n, e)
        if best is not None:
            break
    return None if best is None else (best[1], best[2], target.psi)


# -- the mission -------------------------------------------------------------------------------------------------------

class Mission(Voyage):
    """A Voyage (ships.ShipWorld sails her by it) that waits for the call, goes, keeps station and comes home.
    find(name) -> the AIShip or PilotShip of that name or None; water(points) -> metres of water at (north, east), or
    None where the map knows none; goal: the place (north, east) of `to`."""

    def __init__(self, name, hull, route, sp, goal=None, find=lambda name: None, water=None):
        self.sp = mission_settings(sp)
        self.full = float(self.sp["speed_kn"] or hull.service_speed_kn)
        super().__init__(name, hull, route, self.full, (), colregs.settings(self.sp["colregs"]),
                         room=None if water is None else self._least)
        self.goal, self.find, self.water = goal, find, water
        self.stuck, self.back = None, -1e9               # against the shore since; goes astern until
        self.reach = hull.lpp
        self.astern = getattr(hull, "astern", None) or sm.astern_revolutions(hull)       # below 0; a small craft has her own
        (n0, e0), (n1, e1) = route[0], route[1]
        self.berth = (n0, e0, math.atan2(e1 - e0, n1 - n0))
        self.phase = "ready"             # ready | called | going | on station | home
        self.called = self.left = self.arrived_at = None
        self.near = False                # slowing down for the place she goes to
        self.homeward = False
        self.place = self.berth          # where she is to lie: (north, east, heading)
        self.held = False                # close enough to be moved by _hold
        self._planned = self._t = None
        self._env = None
        self.no_way = False
        self.pilot = sm.Autopilot(heading=self.berth[2])

    def _least(self, hull, poses):
        return np.asarray(self.water(np.array([p[:2] for p in poses], float)), float) - hull.beam / 2

    def foresee(self, ship, course, share, hold_s):
        """The water on a course for colregs.GiveWay: straight on for up to 20 s, as she turns within a few lengths."""
        d = np.linspace(0.0, max(2.0 * self.hull.lpp, self.speed_kn * sm.KNOT * share * min(20.0, hold_s)), 12)
        least = self._least(self.hull, np.column_stack([ship.x + d * math.cos(course), ship.y + d * math.sin(course)]))
        want = float(self.way.sp["shore_m"])
        if self.beside is not None:
            want = max(1.0, min(want, 0.9 * self.beside))
        return max(0.0, min(float(least.min()), 1e3)) / want

    # what the others see
    @property
    def blue(self):
        return bool(self.sp["light"]) and not self.homeward and self.phase in ("going", "on station")

    @property
    def siren(self):
        return self.blue and bool(self.sp["siren"]) and self.phase == "going" and not self.held

    @property
    def tells(self):
        """Whether she sends her track (shipintent.py): only on her way, not at a berth or beside the ship."""
        return self.phase == "going" and not self.held

    @property
    def signals(self):
        """Others give her room: under way with her blue light on."""
        return self.blue and self.phase == "going"

    def resume(self, ship):
        """She lies at her berth, where ShipWorld put her."""
        self.berth = self.place = (ship.x, ship.y, ship.psi)
        ship.u = ship.vm = ship.r = ship.n = ship.n_cmd = ship.delta = ship.rudder_cmd = 0.0
        ship.all_quadrants = True

    def _target(self):
        name = self.sp["to_ship"]
        return self.find(str(name)) if name else None

    def _call(self, t):
        if t < float(self.sp["start_s"]):
            return False
        when, o = self.sp["when"], self._target()
        if when == "start":
            return True
        if o is None:
            return False
        aground, contact = bool(getattr(o, "aground", False)), bool(getattr(o, "touching", None))
        return aground if when == "aground" else contact if when == "contact" else aground or contact

    def step(self, t, ship, others=lambda: (), current=(0.0, 0.0)):
        dt = 0.0 if self._t is None else max(0.0, t - self._t)
        self._t = t
        if self.phase == "ready" and self._call(t):
            self.phase, self.called = "called", t
            who = self.sp["to_ship"] or "a place"
            self.events.append(("rescue_called", f"{self.name} to {who} ({self.sp['when']})"))
        if self.phase == "called" and t >= self.called + float(self.sp["delay_s"]):
            self.phase, self.left = "going", t
            self._planned = None
            self._moor(ship, False)
            self.events.append(("rescue_under_way", f"{self.name} {self.full:.0f} kn"))
        if self.phase in ("ready", "called", "home"):
            self._moor(ship, True)
            return
        o = None if self.homeward else self._target()
        lost = bool(self.sp["to_ship"]) and not self.homeward and o is None
        if self._planned is None or (t - self._planned >= PLAN_S and (o is not None or lost or self.track.off > CLEAR_M)):
            self._plan_way(t, ship, o, lost)
        vel = o.ship.velocity_ne() if o is not None else (0.0, 0.0)
        if o is not None:                                # her place moves with the ship
            self.place = self._beside(ship, o) or self.place
        togo = math.dist((ship.x, ship.y), self.place[:2])
        if not self.held and togo < 2.5 * self.hull.lpp and \
                math.dist(ship.velocity_ne(), vel) < CREEP_MPS + 1.0:
            self.held = True
        if self.held and togo > 6.0 * self.hull.lpp:     # the ship drew away: after her
            self.held, self._planned = False, None
        if self.held:
            self._hold(t, dt, ship, vel, current, togo)
            return
        self._go(t, ship, others, current, vel, togo, o)

    def _go(self, t, ship, others, current, vel, togo, o):
        along = max(0.0, vel[0] * math.cos(ship.psi) + vel[1] * math.sin(ship.psi))
        left = togo if len(self.track.ahead()) < 2 else max(togo, self.track.length - self.track.m)
        want = along + math.sqrt(2.0 * float(self.sp["slow_mps2"]) * max(0.0, left - 1.5 * self.hull.lpp)) + 0.5
        self.speed_kn = min(self.full, want / sm.KNOT)
        if abs(sm.wrap(self._intended(ship) - ship.psi)) > math.radians(60.0):
            self.speed_kn = min(self.speed_kn, TURN_KN)
        if not self.near and self.speed_kn < 0.95 * self.full and left < 0.5 * self.track.length + 400.0:
            self.near = True
            if not self.homeward:
                self.events.append(("rescue_slows", f"{self.name} {left:.0f} m to go"))
        name = o.name if o is not None else None
        super().step(t, ship, lambda: [q for q in others() if q.name != name], current)
        if self.arrived:                                 # the end of the way: her place is near, or moved
            self.arrived, self._ordered = False, None
            self._steer(math.atan2(self.place[1] - ship.y, self.place[0] - ship.x))
        kn = self.speed_kn * (self.way.factor if self.way else 1.0)
        if ship.speed > 0.5 or kn < 1.0 or t < self.back:          # against the shore: astern, then her way anew
            self.stuck = None
        elif self.stuck is None:
            self.stuck = t
        elif t - self.stuck > STUCK_S:
            self.back, self.stuck, self._planned = t + 8.0, None, None
        if t < self.back:
            ship.n_cmd = 0.5 * self.astern
            return
        over = ship.u - kn * sm.KNOT                     # faster than she wants: less, then astern
        ship.n_cmd = max(self.astern, self.hull.revolutions_for(kn * sm.KNOT) + 0.5 * self.astern * max(0.0, over))

    def _intended(self, ship):
        if self.arrived:
            return math.atan2(self.place[1] - ship.y, self.place[0] - ship.x)
        return super()._intended(ship)

    def _clear(self, target):
        """water() with the ship she goes to in the way, as land: no nearer than 2 m between the sides."""

        def water(points):
            points = np.asarray(points, float).reshape(-1, 2)
            w = self.water(points) if self.water is not None else np.full(len(points), 1e3)
            w = np.asarray(w, float)
            if target is None:
                return w
            off = _boxed(points, target)
            return np.minimum(w, np.where(off > self.hull.beam / 2 + min(2.0, 0.5 * float(self.sp["beside_m"])),
                                          off, -1.0))
        return water

    def _beside(self, ship, o):
        t = SimpleNamespace(x=o.ship.x, y=o.ship.y, psi=o.ship.psi, hull=o.hull)
        at = self.place[:2] if self.held else (ship.x, ship.y)       # once there she keeps to her side
        return berth_beside(self.hull, t, float(self.sp["beside_m"]), at, self.water)

    def _plan_way(self, t, ship, o, lost):
        self._planned = t
        here, target = (ship.x, ship.y), None
        if self.homeward:
            self.place = self.berth
        elif o is not None:
            v = o.ship.velocity_ne()
            lead = min(600.0, math.dist(here, (o.ship.x, o.ship.y)) / max(1.0, self.full * sm.KNOT))
            target = SimpleNamespace(x=o.ship.x + v[0] * lead, y=o.ship.y + v[1] * lead, psi=o.ship.psi, hull=o.hull)
            place = berth_beside(self.hull, target, float(self.sp["beside_m"]), here, self.water)
            if place is None:                            # no water beside her: as near as there is some
                place = self._nearest_water(target, here)
            self.place = place
        elif lost:                                       # the ship is not there (yet): she lies where she is
            self.place = (*here, ship.psi)
        else:
            self.place = (*self.goal, math.atan2(self.goal[1] - here[1], self.goal[0] - here[0]))
        need = self.hull.beam / 2 + CLEAR_M
        water, way = self._clear(target), None
        for share in (1.0, 0.5):
            way = way or water_way(water, here, self.place[:2], share * need)
        if way is None:
            if not self.no_way:
                self.events.append(("rescue_no_way", f"{self.name}: no way over the map's water, straight on"))
            self.no_way, way = True, [self.place[:2]]
        self.track = Track([here, *way])
        self.track.last = here
        self.arrived = False
        if not (self.way and self.way.alter):
            self.follow(way)

    def _nearest_water(self, target, here):
        c = math.dist((target.x, target.y), here) or 1.0
        for d in np.arange(target.hull.beam / 2 + self.hull.beam, c, 5.0):
            p = (target.x + (here[0] - target.x) * d / c, target.y + (here[1] - target.y) * d / c)
            if float(self._clear(target)(np.array([p]))[0]) > self.hull.beam / 2 + 2.0:
                return (*p, target.psi)
        return (*here, target.psi)

    def _moor(self, ship, on):
        """At her berth (or home): held there, no wind or current."""
        if on:
            if self._env is None:
                self._env, ship.env = (ship.env,), None
            ship.x, ship.y, ship.psi = self.place if self.phase == "home" else self.berth
            ship.u = ship.vm = ship.r = ship.n = ship.n_cmd = ship.delta = ship.rudder_cmd = 0.0
        elif self._env is not None:
            ship.env, self._env = self._env[0], None

    def _hold(self, t, dt, ship, vel, current, togo):
        """Beside the ship: her velocity is set, not the model's (see ASSUMED)."""
        n, e, psi = self.place
        k = min(CREEP_MPS, 0.25 * togo) / max(togo, 1e-6)
        want = (vel[0] + k * (n - ship.x) - current[0], vel[1] + k * (e - ship.y) - current[1])
        c, s = math.cos(ship.psi), math.sin(ship.psi)
        now = (ship.u * c - ship.vm * s, ship.u * s + ship.vm * c)
        dv = (want[0] - now[0], want[1] - now[1])
        f = min(1.0, CREEP_MPS2 * dt / max(math.hypot(*dv), 1e-9))
        now = (now[0] + f * dv[0], now[1] + f * dv[1])
        turn = sm.wrap(psi - ship.psi)
        if abs(turn) > math.pi / 2 and not self.homeward:          # either way round is as good
            turn = sm.wrap(turn + math.pi)
        far = togo > 1.5 * self.hull.lpp
        ship.r = 0.0 if far else math.radians(max(-TURN_DPS, min(TURN_DPS, 0.4 * math.degrees(turn))))
        ship.u, ship.vm = now[0] * c + now[1] * s, -now[0] * s + now[1] * c
        ship.n = ship.n_cmd = ship.delta = ship.rudder_cmd = 0.0
        self.pilot = sm.Autopilot(heading=ship.psi)
        self._ordered = None
        if togo < 3.0 and abs(turn) < math.radians(10.0) and self.phase == "going":
            if self.homeward:
                self.phase = "home"
                self.events.append(("rescue_home", self.name))
                return
            self.phase, self.arrived_at = "on station", t
            who = self.sp["to_ship"] or "her place"
            self.events.append(("rescue_on_station", f"{self.name} at {who}, {t - self.called:.0f} s after the call"))
        if self.phase == "on station" and self.sp["stay_s"] is not None and \
                t - self.arrived_at >= float(self.sp["stay_s"]):
            self.phase, self.homeward, self.held, self.near, self._planned = "going", True, False, False, None
            self.events.append(("rescue_leaves", f"{self.name} home"))


# -- the others make way -----------------------------------------------------------------------------------------------

class MakeWay:
    """An AI ship's Voyage gives rescue craft room: step() before the voyage's own. room: shiproute.Voyage's."""

    def __init__(self, value, room=None):
        self.sp, self.room = make_way_settings(value), room
        self.who, self.pilot, self.aside = None, None, 0.0
        self.last = -1e9

    def _risk(self, ship, r):
        d = math.dist((ship.x, ship.y), (r.x, r.y))
        cpa, tcpa = closest_approach((ship.x, ship.y), ship.velocity_ne(), (r.x, r.y), r.vel)
        return d, cpa, tcpa

    def step(self, t, voyage, ship, craft):
        """craft: the rescue craft that signal (shiproute.seen), without one that comes to this ship."""
        if t - self.last < 1.0 or voyage.arrived:
            return
        self.last = t
        sp, near = self.sp, None
        for r in craft:
            d, cpa, tcpa = self._risk(ship, r)
            coming = d < float(sp["within_m"]) and cpa < float(sp["cpa_m"]) and 0.0 < tcpa < float(sp["tcpa_s"])
            staying = self.who == r.name and (tcpa > 0.0 or d < float(sp["clear_m"]))
            if (coming or staying) and (near is None or d < near[0]):
                near = (d, r.name)
        if near is None:
            if self.who is not None:
                voyage.events.append(("ship_way_made", f"{voyage.name} for {self.who}"))
                voyage.share, self.who, self.aside = 1.0, None, 0.0
            if self.pilot is not None:
                self._steer(voyage, ship)
            return
        if self.who is None:
            self.aside = self._aside(voyage)
            voyage.events.append(("ship_makes_way", f"{voyage.name} for {near[1]} at {near[0]:.0f} m: "
                                                    f"{self.aside:.0f} m to starboard, {sp['slow']:g} of her speed"))
        self.who = near[1]
        voyage.share = float(sp["slow"])
        if self.aside or self.pilot is not None:
            self._steer(voyage, ship)

    def _steer(self, voyage, ship):
        """For the point AIM_L lengths on, `aside` m to starboard of her route: she comes to that line without swinging
        about it. Back on her route she has her own waypoints again. colregs.py and a trigger's course come first."""
        if voyage.course is not None or (voyage.way and voyage.way.alter):
            return
        tr, L = voyage.track, voyage.hull.lpp
        n, e, psi = tr.pose(min(tr.length, tr.m + AIM_L * L))
        on = self.who is None and tr.off < 0.5 * voyage.hull.beam and \
            abs(sm.wrap(tr.pose(tr.m)[2] - ship.psi)) < math.radians(3.0)
        if on or tr.m + AIM_L * L >= tr.length:
            voyage.follow(tr.ahead(tr.m + voyage.reach))
            if self.who is None:
                self.pilot = None
            return
        aim = (n - self.aside * math.sin(psi), e + self.aside * math.cos(psi))
        if self.pilot is None or voyage.pilot is not self.pilot:
            voyage.follow([aim])
            self.pilot = voyage.pilot
        else:
            self.pilot.waypoints[0], self.pilot.origin = aim, (ship.x, ship.y)

    def _aside(self, voyage):
        a = self.sp["aside_m"]
        want = max(20.0, 2.0 * voyage.hull.beam) if a == "auto" else float(a)
        if self.room is None:
            return want
        tr, L = voyage.track, voyage.hull.lpp
        at = [m for m in np.arange(tr.m, min(tr.length, tr.m + max(800.0, 6.0 * L)), max(20.0, L / 3))]
        now = min(self.room(voyage.hull, [tr.pose(m) for m in at]))
        for share in (1.0, 0.75, 0.5, 0.25):
            poses = []
            for m in at:
                n, e, psi = tr.pose(m)
                poses.append((n - share * want * math.sin(psi), e + share * want * math.cos(psi), psi))
            if min(self.room(voyage.hull, poses)) >= min(15.0, now):
                return share * want
        return 0.0


# -- hooks of ships.ShipWorld ------------------------------------------------------------------------------------------

def mission_for(world, s):
    """The Mission of a fleet entry with one."""
    from .ships import route_points
    sp = s.spec["mission"]
    goal = route_points(world.geo, [sp["to"]])[0] if sp.get("to") else None

    def find(name):
        return next((o for o in world.ships if o is not s and o.state not in ("waiting", "removed")
                     and (o.name == name or getattr(o, "role", None) == name)), None)
    m = Mission(s.name, s.hull, s.route, sp, goal, find, world.water_at)
    m.intent_s = 60.0 * world.intent["minutes"] if world.shares(s) else None
    return m


def signalling(world, s):
    """The rescue craft that s should give room (shiproute.seen): not those coming to her."""
    from .shiproute import seen
    return [seen(o) for o in world.ships if o is not s and o.state == "sailing" and
            isinstance(getattr(o, "voyage", None), Mission) and o.voyage.signals and
            str(o.voyage.sp["to_ship"]) != s.name]


def blue(o):
    """Whether a ship shows her blue light."""
    return bool(getattr(getattr(o, "voyage", None), "blue", False))


def siren(o):
    return bool(getattr(getattr(o, "voyage", None), "siren", False))


# -- analysis (analysis.py) --------------------------------------------------------------------------------------------

FIELDS = ["trial", "craft", "to", "t_called", "t_under_way", "t_slows", "t_on_station", "called_to_station_s",
          "sailed_m", "max_speed_kn", "made_way"]            # made_way: how many times ships gave her room


def analyse(trial_dir, events, out, trial=""):
    """rescues.csv: one row per call; returns the lines to print."""
    names = {"rescue_called": "t_called", "rescue_under_way": "t_under_way", "rescue_slows": "t_slows",
             "rescue_on_station": "t_on_station"}
    rows = {}
    for t, _, name, _, detail in events:
        if name in names:
            who = detail.split()[0]
            r = rows.setdefault(who, {"trial": trial, "craft": who, "made_way": 0})
            r.setdefault(names[name], round(float(t), 2))
            if name == "rescue_called":
                r["to"] = detail.split(" to ", 1)[1].rsplit(" (", 1)[0]
        elif name == "ship_makes_way":
            who = detail.split(" for ", 1)[1].split(" at ")[0]
            if who in rows:
                rows[who]["made_way"] += 1
    if not rows:
        return []
    track = {}
    try:
        with open(Path(trial_dir) / "ships.csv", newline="") as f:
            for q in csv.DictReader(f, delimiter=";"):
                if q["ship"] in rows:
                    track.setdefault(q["ship"], []).append((float(q["timestamp"]), float(q["pos_x"]),
                                                            float(q["pos_y"]), float(q["sog_kn"])))
    except OSError:
        pass
    lines = []
    for who, r in rows.items():
        t0, t1 = r.get("t_under_way", math.inf), r.get("t_on_station", math.inf)
        way = [q for q in track.get(who, []) if t0 <= q[0] <= t1]
        r["sailed_m"] = round(sum(math.dist(a[1:3], b[1:3]) for a, b in zip(way, way[1:])), 1)
        r["max_speed_kn"] = round(max((q[3] for q in way), default=0.0), 1)
        if "t_on_station" in r and "t_called" in r:
            r["called_to_station_s"] = round(r["t_on_station"] - r["t_called"], 1)
        lines.append(f"{who} to {r.get('to')}: " + (f"on station {r['called_to_station_s']} s after the call"
                                                    if "called_to_station_s" in r else "not on station by the end")
                     + f", {r['sailed_m']} m, at most {r['max_speed_kn']} kn")
    with open(Path(out) / "rescues.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=FIELDS, delimiter=";")
        w.writeheader()
        for r in rows.values():
            w.writerow({k: r.get(k, "") for k in FIELDS})
    return lines


# -- config checks (ships.check_config) ------------------------------------------------------------------------------

def _above(v, zero=False):
    return isinstance(v, (int, float)) and not isinstance(v, bool) and (v >= 0 if zero else v > 0)


def check_make_way(value, where, error):
    if value in (None, False, True):
        return
    if not isinstance(value, dict):
        error(where, "is true, false or a mapping")
        return
    for k in sorted(set(value) - set(MAKE_WAY)):
        error(where, f"unknown key {k!r} ({', '.join(MAKE_WAY)})")
    for k, v in value.items():
        if k in MAKE_WAY and not (k == "aside_m" and v == "auto") and not _above(v, zero=k == "aside_m"):
            error(f"{where} {k}", "must be a number above 0")
    if _above(value.get("slow", 1)) and value.get("slow", 1) > 1:
        error(f"{where} slow", "is a share of her speed, at most 1")


def check_mission(spec, where, ships, error, points):
    """ships: the ids and roles `to_ship` may name."""
    m, w = spec.get("mission"), f"{where} mission"
    if m is None:
        return
    if not isinstance(m, dict):
        error(w, "needs a mapping")
        return
    for k in sorted(set(m) - set(DEFAULTS)):
        error(w, f"unknown key {k!r} ({', '.join(DEFAULTS)})")
    if spec.get("timetable") is not None:
        error(w, "goes without a timetable: she is a ferry or a rescue craft")
    if smallcraft.mine(spec.get("hull")) and smallcraft.make(spec["hull"]).propulsion != "power":
        error(w, "needs a craft with an engine")
    for k in ("triggers", "colregs", "track", "advance_s"):
        if spec.get(k):
            error(w, f"goes without {k}" + (" (mission has its own)" if k == "colregs" else ""))
    if spec.get("at_end", "stop") != "stop":
        error(w, "goes without at_end")
    if bool(m.get("to")) == bool(m.get("to_ship")):
        error(w, "needs to ([lat, lon]) or to_ship, one of them")
    elif m.get("to"):
        if isinstance(m["to"], (list, tuple)) and len(m["to"]) == 2:
            points(f"{w} to", [list(m["to"])], "any")
        else:
            error(f"{w} to", "needs [lat, lon]")
    elif str(m["to_ship"]) not in ships or str(m["to_ship"]) == str(spec.get("id")):
        error(f"{w} to_ship", f"{m['to_ship']!r} is no other ship of this trial ({', '.join(sorted(ships))})")
    if m.get("when", "start") not in WHEN:
        error(f"{w} when", f"{m['when']!r} is not {', '.join(WHEN)}")
    elif m.get("when", "start") != "start" and not m.get("to_ship"):
        error(f"{w} when", f"{m['when']} needs to_ship")
    for k in ("start_s", "delay_s", "beside_m", "stay_s", "speed_kn", "slow_mps2"):
        if m.get(k) is not None and not _above(m[k], zero=k not in ("speed_kn", "slow_mps2")):
            error(f"{w} {k}", "must be above 0" if k in ("speed_kn", "slow_mps2") else "must be a number, 0 or more")
    for k in ("light", "siren"):
        if k in m and not isinstance(m[k], bool):
            error(f"{w} {k}", "is true or false")
    if m.get("colregs") is not None:
        if not isinstance(m["colregs"], dict):
            error(f"{w} colregs", "needs a mapping")
        else:
            colregs.check(m["colregs"], f"{w} colregs", error)
