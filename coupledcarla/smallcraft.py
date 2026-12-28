"""Small craft on the water: a water taxi, a RIB, a private motor yacht, a sailing yacht, a rowing boat and an uncrewed workboat, sailed among
the ships of a trial. They are entries of the ships' fleet, so routes, triggers, COLREGs, contacts, the radar, the
sound and the logs of ships.py and shippilot.py work for them as for a ship:

    ships:
      colregs: true
      environment: {wind_mps: 7, wind_from_deg: 240}
      fleet:
      - {id: taxi, hull: water_taxi, speed_kn: 22, route: [[lat, lon], ...]}        # or rib, motor_yacht, workboat
      - {id: sail, hull: yacht, route: [...]}                                       # beats where the wind is ahead
      - {id: dinghy, hull: {craft: {type: rowing_boat, lpp: 4.2}}, route: [...]}    # a type with other particulars

A participant can steer the powered ones (`hull: rib` for a participant of kind ship), not the yacht or the rowing boat.

Why not the ship model. shipmodel.py (MMG) was fitted to ships: its cross-flow terms hold for L/B 4.8 to 6.9 and L/d 10
to 22, and its resistance is friction only. A boat of 5 to 10 m has L/B near 3, runs at a Froude number where waves (or
the lift of a planing hull) decide the resistance, and may have no propeller at all. CraftShip is therefore a
first-order model, the simplest that behaves plausibly from the shore, NOT a validated prediction for any boat:
- speed: goes to the ordered speed with one time constant, twice as long over the hump between displacement speed and
  planing; a hull that does not plane stays below its hull speed 2.43 sqrt(L) kn (the wave as long as the hull);
- turning: the yaw rate goes to a share (rudder / full rudder) of the tightest turn, which is a radius of so many
  lengths, limited by a sideways acceleration; near rest a boat with an engine or oars can turn on the spot, slowly;
- the wind pushes her sideways and along by a share of its speed; the current carries her;
- a yacht's speed is a polar: a share of the wind by the angle to it, up to her hull speed; nothing within 30 deg of the
  wind, and she does not steer nearer to it than NO_GO_DEG.
Every particular and every constant below is OUR CHOICE, in the range of such boats, not data of a real one, except
where a source is named. Left out: waves (she neither slows nor pitches in them), wash, squat, heel, the apparent wind,
reefing, spinnakers, a yacht's engine, and the loss of speed in a turn.

Tacking. Where the course she wants lies within NO_GO_DEG of the wind she sails close-hauled and tacks: when she is
`tack_m` beside the line of her leg, when the land ahead comes near (in a trial that knows the shore), and for good when
she can lay the next point. Every tack is in events.csv (craft_tack).

COLREGs. conduct() adds to colregs.py what depends on the kind of vessel, and leaves two power-driven ships as they are:
- rule 18(a)(iv): a power-driven vessel keeps out of the way of a sailing vessel; not while the sailing vessel
  overtakes (rule 13 comes first);
- rule 12 between two sailing vessels: the wind on different sides: the one with it on the port side; on the same side:
  the one to windward;
- a boat under oars: the rules do not rank it. OUR CHOICE: power gives way to it as to a sailing vessel;
- `colregs: {narrow_channel: true}` (off by default), after rule 9(b): a vessel under 20 m or a sailing vessel shall not
  impede one that can only sail in the channel. Here simply: small craft give way to the power-driven ships of 20 m and
  more, whatever the bearings, and those stand on. That goes further than the rules when a ship overtakes a small craft
  (rule 13 would have the ship keep clear). Set it where ships fill a fairway. For the whole map, not by place.
Small craft have their own, smaller colregs defaults (COLREGS), as 300 m of water round a rowing boat is no port's
practice; a key under `colregs` still wins.

Lights (shiplights.py draws them): rule 23(d) for power under 12 m, an all-round white light and sidelights; rule 25(a)
for sail, side and stern lights only; rule 25(d) lets a rowing boat show a white lantern, here all the time. The
workboat also has an all-round status light (STATUS): its colours are our choice, not a rule's.

Looks: always `shapes` (there are no meshes for them): cubes of the engine for the hull, with mast and sail, oars, a
console and the workboat's status text drawn as debug lines (run.py's drawer). They are recognisable, not models.

Sound: the level at 25 m of a powered craft is the limit of Directive 2013/53/EU (Annex I, part C) for its engine's
power, a limit and no measurement; an electric workboat, a sail and oars have no engine noise here, only the water's.

Logs: ships.csv, frames.csv and events.csv like every ship, and smallcraft.csv (LOG_COLUMNS) for what only they have.
"""
import csv
import dataclasses
import math
from dataclasses import dataclass, field

from .shipmodel import KNOT, wrap

G = 9.81
HULL_SPEED_KN = 2.43            # kn per sqrt(m): sqrt(g L / 2 pi), the speed of a wave as long as the hull
NO_GO_DEG = 45.0                # the nearest to the true wind that the yacht steers (our choice)
LAY_DEG = 2.0                   # she takes the direct course again only this far outside it (no hunting)
STALL_DEG = 30.0                # no drive nearer to the wind than this
POLAR = [(STALL_DEG, 0.0), (45.0, 0.42), (60.0, 0.52), (90.0, 0.62), (120.0, 0.60), (150.0, 0.48), (180.0, 0.40)]
MIN_TACK_S = 12.0               # between two tacks at least
IRONS_DPS = 6.0                 # within the no-go angle, even stopped, she turns at this at least (backs her jib)
TURN_PER_S = 0.4                # her helmsman's gain: the turn (1/s) for each unit of heading error
LOOK_EVERY_S = 2.0              # how often a beating yacht looks at the land ahead ...
LOOK_S = (6.0, 12.0, 18.0)      # ... where she will be this much later
SUB_S = 0.25                    # the model's longest step (s): the exponentials are exact, the autopilot is sampled
PLANING_FN = 1.0                # planing from this Froude number on the length (our threshold)
SMALL_M = 20.0                  # rule 9(b)'s length
EITHER_SIDE = {"sail", "oars", "channel"}      # kinds of encounter in which the one that keeps clear may turn either way
COLREGS = {"cpa_m": 60.0, "tcpa_s": 120.0, "stand_on_s": 45.0, "shore_m": 6.0}
SAIL_COLREGS = {"cpa_m": 40.0, "tcpa_s": 90.0, "stand_on_s": 35.0, "shore_m": 6.0}
STATUS = {                      # the workboat's status light and text (our choice): state -> (text, rgb)
    "transit": ("UNCREWED", (0, 220, 220)),
    "giving_way": ("GIVING WAY", (255, 170, 0)),
    "standing_on": ("KEEPING COURSE", (0, 220, 220)),
    "holding": ("HOLDING", (170, 90, 255)),
    "arrived": ("ARRIVED", (170, 90, 255)),
    "manual": ("REMOTE CONTROL", (255, 255, 255)),
}
CUBE = "/Engine/BasicShapes/Cube.Cube"
WHITE, RED, GREEN = (255, 248, 225), (255, 40, 30), (40, 255, 90)          # as in shiplights.py
LOG_COLUMNS = ["timestamp", "frame", "ship", "craft", "propulsion", "status", "speed_kn", "froude", "planing",
               "wind_kn", "wind_angle_deg", "tack", "tacks", "wanted_heading_deg", "heading_deg", "actor_id"]


@dataclass(frozen=True)
class Craft:
    """A small craft's particulars, with the names shipmodel.Hull uses where others read them (contacts, radar,
    displays). wind_angle_deg in the log is the true wind's angle off the bow, + to starboard."""
    name: str
    craft: str
    lpp: float                      # m, the waterline
    beam: float
    draught: float
    mass_t: float                   # with people and fuel
    freeboard: float
    service_speed_kn: float
    propulsion: str = "power"       # power | sail | oars
    planing: bool = False
    tau_s: float = 4.0              # time constant of the speed
    turn_lengths: float = 3.0       # radius of the tightest turn at full rudder
    lateral_g: float = 0.35         # ... but never more than this sideways
    spin_dps: float = 10.0          # turning on the spot, engine or oars working
    drift: float = 0.03             # share of the wind's speed that she drifts at
    rpm: float = 1500.0             # propeller at the service speed; a rowing boat: strokes a minute
    engine_kw: float = 0.0          # 0: none that is heard
    eye: tuple = (0.0, 1.8)         # the helmsman's eye: forward of amidships, above the water
    uncrewed: bool = False
    tack_m: float = 60.0            # a beating yacht keeps within this of the line of her leg
    # read by others from a shipmodel.Hull
    rudder_max_deg: float = 35.0
    rudder_rate_deg: float = 25.0
    rho: float = 1000.0
    x_g: float = 0.0
    gyration: float = 0.25
    windage: object = None

    @property
    def mass(self):
        return 1000.0 * self.mass_t

    @property
    def volume(self):
        return self.mass / self.rho

    @property
    def cb(self):
        return self.volume / (self.lpp * self.beam * self.draught)

    @property
    def _scale(self):
        return 0.5 * self.rho * self.lpp ** 2 * self.draught

    # added mass and inertia, made dimensionless as in the MMG model: 5 %, 60 % and 50 % of her own (our choice)
    @property
    def mx(self):
        return 0.05 * self.mass / self._scale

    @property
    def my(self):
        return 0.6 * self.mass / self._scale

    @property
    def jz(self):
        return 0.5 * self.mass * (self.gyration * self.lpp) ** 2 / (self._scale * self.lpp ** 2)

    @property
    def hull_speed_kn(self):
        return HULL_SPEED_KN * math.sqrt(self.lpp)

    @property
    def top_kn(self):
        """The most she can be ordered to: planing boats 1.2 times the service speed (our choice)."""
        return 1.2 * self.service_speed_kn if self.planing else self.hull_speed_kn

    @property
    def reach_m(self):
        """How near she comes to a route's point before she goes for the next: a turn's radius, at least her length."""
        return max(self.lpp, self.turn_radius(self.service_speed_kn * KNOT))

    def turn_radius(self, u):
        return max(self.turn_lengths * self.lpp, u * u / (self.lateral_g * G))

    @property
    def colregs(self):
        return SAIL_COLREGS if self.propulsion != "power" else COLREGS

    @property
    def ship_class(self):
        return CraftShip

    def revolutions_for(self, speed):
        """rev/s of the propeller (strokes/s of the oars), in proportion to the speed. For a yacht a mere number that
        carries the order: her speed is the wind's."""
        return self.rpm / 60.0 * speed / (self.service_speed_kn * KNOT)

    @property
    def astern(self):
        """Full astern: as for 40 % of the service speed (our choice)."""
        return -0.4 * self.revolutions_for(self.service_speed_kn * KNOT)

    def shapes(self):
        """ships.shape_parts' rows: the hull as cubes a beam wide that get narrower to the bow, then the house (or
        console, or the crew) and one thing on top, so that the last but one is where the eye stands."""
        L, B, fb = self.lpp, self.beam, self.freeboard
        n = max(2, math.ceil(L / B))
        parts = []
        for k in range(n):
            w = B * (1.0 if k < n - 1 else 0.7)
            x = -L / 2 + B / 2 + k * (L - B) / (n - 1) + (0.0 if k < n - 1 else 0.5 * (B - w))
            parts.append((CUBE, w, x, 0.0, fb - w / 2))
        size, x, top = {"water_taxi": (1.7, -0.05 * L, 0.3), "rib": (0.8, -0.1 * L, 0.25),
                        "motor_yacht": (2.4, -0.08 * L, 0.5), "yacht": (1.0, 0.02 * L, 0.3),
                        "rowing_boat": (0.45, 0.0, 0.25), "workboat": (0.9, -0.2 * L, 0.35)}[self.craft]
        # the crew of a rowing boat sits low; everything else stands on the deck, a little sunk into it
        z = fb + size / 2 - (0.1 if self.propulsion == "oars" else 0.2 * size)
        return parts + [(CUBE, size, x, 0.0, z), (CUBE, top, x, 0.0, z + size / 2 + top / 2)]


CRAFT = {c.craft: c for c in (
    Craft("WATER_TAXI", "water_taxi", 9.0, 2.9, 0.6, 4.0, 0.95, 24.0, planing=True, tau_s=4.0, turn_lengths=2.5,
          rpm=1700.0, engine_kw=200.0, eye=(0.6, 2.1)),
    Craft("RIB", "rib", 7.0, 2.6, 0.5, 1.7, 0.75, 28.0, planing=True, tau_s=3.0, turn_lengths=2.0, lateral_g=0.5,
          rpm=2500.0, engine_kw=150.0, eye=(0.0, 1.9)),
    Craft("MOTOR_YACHT", "motor_yacht", 13.0, 4.3, 1.1, 18.0, 1.5, 20.0, planing=True, tau_s=7.0, turn_lengths=3.0,
          lateral_g=0.25, spin_dps=8.0, rpm=1400.0, engine_kw=700.0, eye=(-0.4, 4.3)),
    Craft("YACHT", "yacht", 9.5, 3.3, 1.8, 5.5, 1.1, 6.0, "sail", tau_s=8.0, turn_lengths=1.5, spin_dps=0.0, drift=0.02,
          rpm=60.0, eye=(-2.5, 2.4)),
    Craft("ROWING_BOAT", "rowing_boat", 5.0, 1.5, 0.25, 0.4, 0.4, 2.8, "oars", tau_s=4.0, turn_lengths=1.0,
          spin_dps=12.0, drift=0.03, rpm=24.0, eye=(0.0, 1.0)),
    Craft("WORKBOAT", "workboat", 8.0, 2.8, 0.7, 6.0, 0.8, 5.5, tau_s=6.0, turn_lengths=1.5, spin_dps=8.0, rpm=900.0,
          engine_kw=0.0, eye=(1.0, 2.0), uncrewed=True),
)}
LIMITS = {"lpp": (3.0, 15.0), "beam": (1.0, 5.0), "draught": (0.1, 3.0), "mass_t": (0.1, 40.0), "freeboard": (0.2, 3.0),
          "service_speed_kn": (0.5, 45.0), "turn_lengths": (0.5, 10.0), "tau_s": (0.5, 60.0), "engine_kw": (0.0, 1000.0),
          "tack_m": (15.0, 1000.0)}


def is_craft(hull):
    return isinstance(hull, Craft)


def mine(h):
    """Whether a `hull` setting names a small craft."""
    if isinstance(h, dict):
        return "craft" in h
    return isinstance(h, str) and h.lower() in CRAFT


def make(h, name=None):
    """The Craft of a `hull` setting: a type's name or {craft: {type, ...particulars}}; one with its own particulars has
    a name of its own, as others keep looks and outlines by the hull's name."""
    if not isinstance(h, dict):
        return CRAFT[h.lower()]
    spec = dict(h["craft"])
    base = CRAFT[str(spec.pop("type")).lower()]
    if not spec:
        return base
    return dataclasses.replace(base, name=f"{base.name}_{name or 'own'}".upper(), **{k: float(v) for k, v in spec.items()})


# -- the wind and the sail -------------------------------------------------------------------------------------------

def polar(wind, angle_deg):
    """A yacht's speed in the unlimited polar (m/s) in a true wind (m/s) at an angle to it."""
    a = abs((angle_deg + 180.0) % 360.0 - 180.0)
    if a <= POLAR[0][0]:
        return 0.0
    for (a0, f0), (a1, f1) in zip(POLAR, POLAR[1:]):
        if a <= a1:
            return wind * (f0 + (f1 - f0) * (a - a0) / (a1 - a0))
    return wind * POLAR[-1][1]


def sail_speed(hull, wind, angle_deg):
    """... and with her hull speed as the limit, approached smoothly."""
    top = hull.hull_speed_kn * KNOT
    return top * math.tanh(polar(wind, angle_deg) / top)


def water_wind(ship):
    """(speed m/s, where it comes from, rad) of the wind over the water: what a sail on a drifting boat feels as true
    wind."""
    if ship.env is None:
        return 0.0, 0.0
    (wn, we), (cn, ce) = ship.env.wind_ne(ship.t), ship.env.current_ne()
    n, e = wn - cn, we - ce
    return math.hypot(n, e), math.atan2(-e, -n)


@dataclass
class CraftShip:
    """A small craft's state with shipmodel.Ship's names, so that the voyage, the contacts, the helm and the logs take it
    for one. n_cmd is the order (rev/s, revolutions_for); a yacht sails as fast as the wind lets her up to it, and with
    n_cmd 0 her sails are down. All state is plain, so copy.copy() makes one to look ahead with."""
    hull: Craft
    x: float = 0.0
    y: float = 0.0
    psi: float = 0.0
    u: float = 0.0
    vm: float = 0.0
    r: float = 0.0
    delta: float = 0.0
    n: float = 0.0
    rudder_cmd: float = 0.0
    n_cmd: float = 0.0
    autopilot: object = None
    env: object = None
    t: float = 0.0
    all_quadrants: bool = False
    wave_every_s: float = 0.0
    wave_force: tuple = (0.0, 0.0, 0.0)       # always 0: waves are left out
    _wave_t: float = field(default=-1e9, repr=False)
    log: list = field(default_factory=list, repr=False)
    room: object = None                       # (hull, [(north, east, heading)]) -> water beside her, or None
    tack: int = 0                             # the side the wind is on: +1 starboard, -1 port; 0: no sail
    tacks: int = 0
    beating: bool = False
    wanted: float = 0.0                       # the heading asked for, before the wind had its say
    _tack_t: float = -1e9
    _look_t: float = -1e9
    _leg: tuple = None                        # (heading, x, y): where a course without points began

    @classmethod
    def at_speed(cls, hull, speed_kn=None, x=0.0, y=0.0, psi=0.0, lag_revolutions=True, **kw):
        kn = min(hull.service_speed_kn if speed_kn is None else speed_kn, hull.top_kn)
        s = cls(hull, x=x, y=y, psi=psi, u=kn * KNOT, wanted=psi, **kw)
        s.order_speed(kn)
        s.n = s.n_cmd
        if hull.propulsion == "sail":
            wind, w = water_wind(s)
            s._side(w)
            s.u = min(s.u, sail_speed(hull, wind, math.degrees(wrap(w - psi))))
        return s

    @property
    def speed(self):
        return math.hypot(self.u, self.vm)

    def velocity_ne(self):
        c, s = math.cos(self.psi), math.sin(self.psi)
        cn, ce = self.env.current_ne() if self.env else (0.0, 0.0)
        return self.u * c - self.vm * s + cn, self.u * s + self.vm * c + ce

    @property
    def speed_over_ground(self):
        return math.hypot(*self.velocity_ne())

    @property
    def course(self):
        n, e = self.velocity_ne()
        return math.atan2(e, n)

    @property
    def froude(self):
        return self.speed / math.sqrt(G * self.hull.lpp)

    @property
    def planing(self):
        return self.hull.planing and self.froude > PLANING_FN

    @property
    def wind_from(self):
        """For rule 12: where the wind comes from (rad); None for a craft without sails."""
        return water_wind(self)[1] if self.hull.propulsion == "sail" else None

    def order_speed(self, speed_kn):
        self.n_cmd = self.hull.revolutions_for(min(max(0.0, speed_kn), self.hull.top_kn) * KNOT)

    # -- the yacht's helmsman
    def _side(self, w):
        rel = wrap(w - self.psi)
        if abs(math.sin(rel)) > 0.02 or not self.tack:
            self.tack = 1 if rel > 0.0 else -1

    def _close_hauled(self, w, tack):
        """The heading close to the wind with it on that side (+1 starboard)."""
        return wrap(w - tack * math.radians(NO_GO_DEG))

    def can_head(self, course):
        """Whether she can sail this course (rad)."""
        if self.hull.propulsion != "sail":
            return True
        wind, w = water_wind(self)
        return wind <= 0.0 or abs(wrap(course - w)) >= math.radians(NO_GO_DEG - 1.0)

    def sails_to(self, course):
        """The heading she takes when she wants to go there: the course, or close-hauled on her tack."""
        if self.can_head(course):
            return course
        w = water_wind(self)[1]
        return self._close_hauled(w, self.tack or (1 if wrap(w - course) > 0.0 else -1))

    def makes(self, v):
        """The speed she makes (m/s) when she is ordered to v and keeps her course."""
        if self.hull.propulsion != "sail":
            return min(v, self.hull.top_kn * KNOT)
        wind, w = water_wind(self)
        return min(v, sail_speed(self.hull, wind, math.degrees(wrap(w - self.sails_to(self.wanted)))))

    def _beside(self, course):
        """How far she is to starboard of the line of her leg (m)."""
        ap = self.autopilot
        if ap is not None and ap.waypoints and ap.index < len(ap.waypoints):
            x0, y0 = ap.waypoints[ap.index - 1] if ap.index else ap.origin or (self.x, self.y)
            x1, y1 = ap.waypoints[ap.index]
            a = math.atan2(y1 - y0, x1 - x0)
        else:                                 # a course only: from where she began it
            if self._leg is None or abs(wrap(self._leg[0] - course)) > 0.02:
                self._leg = (course, self.x, self.y)
            a, x0, y0 = self._leg
        return -(self.x - x0) * math.sin(a) + (self.y - y0) * math.cos(a)

    def _land_ahead(self, heading):
        """Whether close-hauled on this heading she would be too near the land in the next LOOK_S."""
        v = max(self.u, 1.0)
        cn, ce = self.env.current_ne()
        at = [(self.x + (v * math.cos(heading) + cn) * s, self.y + (v * math.sin(heading) + ce) * s, heading)
              for s in LOOK_S]
        return float(min(self.room(self.hull, at))) < self.hull.lpp

    def _sail_heading(self, course):
        """The heading to steer for this course: itself, or the tack she is beating on."""
        wind, w = water_wind(self)
        off = abs(wrap(course - w))
        self.wanted = course
        if wind <= 0.0 or off >= math.radians(NO_GO_DEG + (LAY_DEG if self.beating else 0.0)):
            self.beating = False
            return course
        if not self.beating:
            self.beating = True
            side = 1 if wrap(w - self.psi) > 0.0 else -1
            # goes on with the wind on the side where it is, unless the other tack is the one nearer to the course
            better = 1 if wrap(w - course) > 0.0 else -1
            self._go(better if off > math.radians(10.0) else side)
        elif self.t - self._tack_t >= MIN_TACK_S:
            # a heading close-hauled on starboard tack (+1) leads to port of the course, on port tack to starboard
            beside = self._beside(course)
            if beside * self.tack < -self.hull.tack_m:
                self._go(-self.tack)
            elif self.room is not None and self.env is not None and self.t - self._look_t >= LOOK_EVERY_S:
                self._look_t = self.t
                if self._land_ahead(self._close_hauled(w, self.tack)) and \
                        not self._land_ahead(self._close_hauled(w, -self.tack)):
                    self._go(-self.tack)
        return self._close_hauled(w, self._to)

    _to: int = 0                              # the tack she steers for (tack follows once she is through the wind)

    def _go(self, tack):
        self._to, self._tack_t = tack, self.t

    # -- the motion
    def step(self, dt):
        n = max(1, math.ceil(dt / SUB_S - 1e-9))
        for _ in range(n):
            self._sub(dt / n)

    def _sub(self, dt):
        h, sail = self.hull, self.hull.propulsion == "sail"
        lim = math.radians(h.rudder_max_deg)
        wind, w = water_wind(self)
        rel = wrap(w - self.psi)                                  # + from starboard
        order = self.n_cmd if self.all_quadrants else max(0.0, self.n_cmd)
        v = abs(self.u)
        most = v / h.turn_radius(v)                               # the yaw rate at full rudder
        if order:
            irons = sail and abs(math.degrees(rel)) < NO_GO_DEG
            most = max(most, math.radians(IRONS_DPS if irons else h.spin_dps))
        if self.autopilot is not None:
            self.rudder_cmd = self.autopilot.rudder(self, dt)
            if sail:                                              # the turn she wants, over the most she can
                want = TURN_PER_S * wrap(self._sail_heading(self.autopilot.heading) - self.psi)
                self.rudder_cmd = lim * max(-1.0, min(1.0, want / most)) if most > 0.0 else 0.0
        cmd, rate = max(-lim, min(lim, self.rudder_cmd)), math.radians(h.rudder_rate_deg) * dt
        self.delta += max(-rate, min(rate, cmd - self.delta))
        # speed
        full = h.revolutions_for(h.service_speed_kn * KNOT)
        target = order / full * h.service_speed_kn * KNOT
        target = max(-0.4 * h.service_speed_kn * KNOT, min(h.top_kn * KNOT, target))
        if sail:
            target = min(target, sail_speed(h, wind, math.degrees(rel))) if target > 0.0 else 0.0
        along = -h.drift * wind * math.cos(rel)
        target += along if not sail or target <= 0.0 else 0.0
        kn = abs(self.u) / KNOT
        hump = h.planing and h.hull_speed_kn < kn < 1.6 * h.hull_speed_kn and target > self.u
        self.u += (target - self.u) * (1.0 - math.exp(-dt / (h.tau_s * (2.0 if hump else 1.0))))
        self.vm += (-h.drift * wind * math.sin(rel) - self.vm) * (1.0 - math.exp(-dt / h.tau_s))
        self.n = order if not sail else 0.0
        # turning
        r = most * self.delta / lim * (-1.0 if self.u < -0.05 and not sail else 1.0)
        yaw_tau = min(3.0, max(0.4, 0.5 * h.lpp / max(v, 0.5)))
        self.r += (r - self.r) * (1.0 - math.exp(-dt / yaw_tau))
        psi = self.psi + 0.5 * self.r * dt
        c, s = math.cos(psi), math.sin(psi)
        cn, ce = self.env.current_ne() if self.env else (0.0, 0.0)
        self.x += (self.u * c - self.vm * s + cn) * dt
        self.y += (self.u * s + self.vm * c + ce) * dt
        self.psi = wrap(self.psi + self.r * dt)
        self.t += dt
        if sail:
            was = self.tack
            self._side(water_wind(self)[1])
            self.tacks += bool(was) and self.tack != was


# -- who gives way ---------------------------------------------------------------------------------------------------

def _propulsion(o):
    return getattr(o.hull, "propulsion", "power")


def conduct(met, me, o, sp):
    """colregs.encounter's (kind, gives way) for me, corrected for the kinds of the two vessels. me, o: shiproute.seen()'s
    objects; sp: my colregs settings. Unchanged for two power-driven ships without narrow_channel."""
    kind, gives = met
    a, b = _propulsion(me), _propulsion(o)
    if kind == "stopped":                           # whoever moves keeps clear of the one that lies still
        return met
    if sp.get("narrow_channel"):
        small = [h.lpp < SMALL_M or p == "sail" for h, p in ((me.hull, a), (o.hull, b))]
        if small[0] != small[1]:
            return "channel", small[0]
    if kind not in ("head_on", "crossing"):         # rule 13 comes before 12 and 18
        return met
    if a == b == "sail":
        ta, tb, w = getattr(me, "tack", 0), getattr(o, "tack", 0), getattr(me, "wind_from", None)
        if not ta or not tb or w is None:
            return met
        if ta != tb:
            return "sail", ta < 0                   # the wind on the port side: keeps clear
        windward = (me.x - o.x) * math.cos(w) + (me.y - o.y) * math.sin(w) > 0.0
        return "sail", windward
    if a != b and "power" in (a, b):
        return ("sail" if "sail" in (a, b) else "oars"), a == "power"
    return met


def patience(o, sp):
    """How long before the CPA the one that stands on acts (s): for a small craft her time, which is shorter, as she
    also begins to keep clear later than a ship."""
    return min(sp["stand_on_s"], o.hull.colregs["stand_on_s"]) if is_craft(o.hull) else sp["stand_on_s"]


# -- lights and sound ------------------------------------------------------------------------------------------------

def lights(hull, status=None):
    """shiplights.fit's rows for a small craft."""
    L, B, fb = hull.lpp, hull.beam, hull.freeboard
    if L >= 12.0 and hull.propulsion == "power":
        from .shiplights import fit
        out = fit(L, B, fb, *hull.eye)
    else:
        side_nm, white_nm = (1.0, 2.0) if L < 12.0 else (2.0, 2.0)
        up = fb + 0.5
        sides = [("green", 0.35 * L, 0.3 * B, up, GREEN, -2.0, 112.5, side_nm),
                 ("red", 0.35 * L, -0.3 * B, up, RED, -112.5, 2.0, side_nm)]
        if hull.propulsion == "power":
            # rule 23(d); Annex I 2(d): the white light at least 1 m above the sidelights
            out = [("all-round", hull.eye[0], 0.0, max(up + 1.0, hull.eye[1] + 0.9), WHITE, -180.0, 180.0, white_nm)] + sides
        elif hull.propulsion == "sail":
            out = sides + [("stern", -0.5 * L, 0.0, up, WHITE, 112.5, 247.5, white_nm)]
        else:
            out = [("lantern", 0.0, 0.0, fb + 0.6, WHITE, -180.0, 180.0, white_nm)]
    if hull.uncrewed and status:
        out.append(("status", hull.eye[0], 0.0, hull.eye[1] + 0.5, STATUS[status][1], -180.0, 180.0, 1.0))
    return out


def noise(hull):
    """What soundscape._ships takes instead of its levels for ships: db under way and still_db lying still, at 25 m
    (None: no engine is heard), wave_db of the bow wave at 25 m and 10 kn (18 dB under a ship's: our choice)."""
    kw = hull.engine_kw
    if not kw:
        return {"db": None, "still_db": None, "wave_db": 32.0}
    limit = 67.0 if kw <= 10.0 else 72.0 if kw <= 40.0 else 75.0       # 2013/53/EU, Annex I, part C
    return {"db": limit, "still_db": 50.0, "wave_db": 32.0}            # idling: our choice


# -- what they show and log ------------------------------------------------------------------------------------------

def status_of(s):
    """What an AI craft or a participant's is doing: a key of STATUS."""
    if getattr(s, "part", None) is not None:
        a = getattr(s, "automation", None)
        if a is None or not a.active:
            return "manual"
        way = a.voyage.way
    else:
        way = s.voyage.way if s.voyage is not None else None
    if s.state in ("stopping", "removed"):
        return "arrived"
    if way is not None and (way.alter or way.factor < 1.0):
        return "giving_way"
    if s.ship.speed < 0.3 and not getattr(s.ship, "n_cmd", 0.0):
        return "holding"
    if way is not None and any(not gives for _, gives in way.met.values()):
        return "standing_on"
    return "transit"


def lines(hull, ship, t, status="transit"):
    """[(point, point, rgb, thickness)] in m (forward, starboard, up from amidships on the waterline) of what cubes cannot
    show: mast and sails, oars, a flag staff with the status lamp."""
    L, B, fb = hull.lpp, hull.beam, hull.freeboard
    wood, cloth = (150, 110, 70), (240, 240, 235)
    out = []
    if hull.propulsion == "sail":
        mast, x, foot = 1.35 * L, 0.08 * L, fb + 1.2
        out.append(((x, 0.0, fb), (x, 0.0, mast), (200, 200, 200), 0.10))
        if getattr(ship, "n_cmd", 1.0):                      # the sails are up
            wind, w = water_wind(ship) if hasattr(ship, "env") else (0.0, 0.0)
            rel = wrap(w - ship.psi)
            out_deg = min(80.0, max(8.0, (abs(math.degrees(rel)) - 35.0) * 0.6))       # the boom, to leeward
            side = -1.0 if rel > 0.0 else 1.0
            c, s = math.cos(math.radians(out_deg)), side * math.sin(math.radians(out_deg))
            boom = 0.38 * L
            clew = (x - boom * c, boom * s, foot)
            tack, head = (x, 0.0, foot), (x, 0.0, mast - 0.2)
            out += [(tack, clew, cloth, 0.08), (clew, head, cloth, 0.05)]
            for f in (0.2, 0.4, 0.6, 0.8):                   # cloths across it, so that it reads as a surface
                a = tuple(p + f * (q - p) for p, q in zip(tack, head))
                b = tuple(p + f * (q - p) for p, q in zip(clew, head))
                out.append((a, b, cloth, 0.05))
            jib = (x - 0.05 * L * c, 0.12 * L * s, foot)
            bow = (0.48 * L, 0.0, fb + 0.1)
            out += [(bow, (x, 0.0, 0.85 * mast), cloth, 0.04), (bow, jib, cloth, 0.05),
                    (jib, (x, 0.0, 0.85 * mast), cloth, 0.04)]
    elif hull.propulsion == "oars":
        ph = 2.0 * math.pi * t * abs(getattr(ship, "n", 0.0))
        reach, dip = 0.6 * math.cos(ph), 0.12 if math.sin(ph) > 0.0 else -0.15      # forward in the air, back in it
        for side in (-1.0, 1.0):
            lock = (0.0, side * B / 2, fb + 0.1)
            out.append(((0.25 - 0.3 * reach, side * 0.15, fb + 0.25), lock, wood, 0.04))
            out.append((lock, (reach, side * (B / 2 + 1.4), dip), wood, 0.05))
    if hull.uncrewed:
        x, z = hull.eye[0], hull.eye[1] + 0.5
        out.append(((x, 0.0, fb), (x, 0.0, z), (120, 120, 120), 0.05))
        out.append(((x, 0.0, z), (x, 0.0, z + 0.25), STATUS[status][1], 0.25))
    return out


def world_point(p, x, y, z, yaw_deg):
    """(forward, starboard, up) of a craft at CARLA x, y, z heading yaw -> CARLA coordinates."""
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return x + p[0] * c - p[1] * s, y + p[0] * s + p[1] * c, z + p[2]


class Extras:
    """What the small craft of a ShipWorld do besides the ships' own: lines drawn into the picture, events, a log."""

    DRAW_EVERY = 2                  # ticks, as the eHMIs of the cars

    def __init__(self, sw, craft):
        self.sw, self.craft = sw, craft
        self.was = {}
        self.ticks = 0
        self.f = open(sw.out / "smallcraft.csv", "w", newline="")
        self.w = csv.writer(self.f, delimiter=";")
        self.w.writerow(LOG_COLUMNS)

    def _live(self):
        return [s for s in self.craft if s.state not in ("waiting", "removed")]

    def step(self, t, dt):
        for s in self._live():
            now = (status_of(s), getattr(s.ship, "tack", 0))
            was = self.was.get(s.name)
            self.was[s.name] = now
            if was is None:
                continue
            aid = self.sw._aid(s)
            if s.hull.uncrewed and now[0] != was[0]:
                self.sw.events.append(("craft_status", aid, f"{s.name} {now[0]}"))
            if now[1] != was[1] and was[1]:
                side = "starboard" if now[1] > 0 else "port"
                how = "tacks" if abs(wrap(water_wind(s.ship)[1] - s.ship.psi)) < math.pi / 2 else "gybes"
                self.sw.events.append(("craft_tack", aid, f"{s.name} {how} to {side} tack"))
        debug = getattr(self.sw, "debug", None)
        if debug is not None and self.sw.cfg.get("visual", "auto") not in ("none", None, False) \
                and self.ticks % self.DRAW_EVERY == 0:
            self._draw(debug, t, 3.0 * dt)
        self.ticks += 1

    def _draw(self, debug, t, life):
        from . import look
        from .shipmodel import to_carla
        carla = self.sw.carla
        for s in self._live():
            x, y, yaw = to_carla(s.ship.x, s.ship.y, s.ship.psi)
            status = self.was[s.name][0]
            for a, b, rgb, thick in lines(s.hull, s.ship, t, status):
                debug.draw_line(*(carla.Location(*world_point(p, x, y, s.z, yaw)) for p in (a, b)), thickness=thick,
                                color=carla.Color(*look.debug_colour(rgb)), life_time=life)
            if s.hull.uncrewed:                              # its text, to be read from either side
                from .ai import stroke_text
                text, rgb = STATUS[status]
                c, sn = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
                for side in (1.0, -1.0):
                    at = carla.Location(*world_point((0.0, side * (s.hull.beam / 2 + 0.05), s.hull.freeboard + 0.4), x, y,
                                                     s.z, yaw))
                    # read from starboard her bow is to the right
                    stroke_text(debug, at, carla.Location(side * c, side * sn, 0.0), carla.Location(0.0, 0.0, 1.0), text,
                                height=0.5, colour=carla.Color(*look.debug_colour(rgb)), life=life, thickness=0.05)

    def log_frame(self, t, frame):
        for s in self._live():
            sh = s.ship
            wind, w = water_wind(sh) if hasattr(sh, "env") else (0.0, 0.0)
            fn = sh.speed / math.sqrt(G * s.hull.lpp)
            tack = {1: "starboard", -1: "port"}.get(getattr(sh, "tack", 0), "")
            ap = sh.autopilot
            wanted = getattr(ap, "heading", None)
            self.w.writerow([
                f"{t:.3f}", frame, s.name, s.hull.craft, s.hull.propulsion, status_of(s), f"{sh.speed / KNOT:.2f}",
                f"{fn:.2f}", int(s.hull.planing and fn > PLANING_FN), f"{wind / KNOT:.1f}",
                f"{math.degrees(wrap(w - sh.psi)):.1f}", tack, getattr(sh, "tacks", 0),
                "" if wanted is None else f"{math.degrees(wanted) % 360:.1f}", f"{math.degrees(sh.psi) % 360:.1f}",
                self.sw._aid(s)])

    def close(self):
        self.f.close()


def extras(sw):
    """The Extras of a ShipWorld, or None without small craft."""
    craft = [s for s in sw.ships if is_craft(s.hull)]
    return Extras(sw, craft) if craft else None


# -- config checks (validate.py) -------------------------------------------------------------------------------------

def check_hull(h, where, error):
    """Problems in a `hull` that mine() claims; the Craft when there are none."""
    if isinstance(h, dict):
        spec = h.get("craft")
        if set(h) != {"craft"} or not isinstance(spec, dict) or str(spec.get("type", "")).lower() not in CRAFT:
            error(where, f"craft needs {{type: {' | '.join(CRAFT)}, ...}}")
            return None
        ok = True
        for k, v in spec.items():
            if k == "type":
                continue
            if k not in LIMITS:
                error(where, f"unknown key {k!r} of craft (type, {', '.join(LIMITS)})")
            elif isinstance(v, bool) or not isinstance(v, (int, float)) or not LIMITS[k][0] <= v <= LIMITS[k][1]:
                error(where, f"craft {k} must be {LIMITS[k][0]:g} to {LIMITS[k][1]:g}")
            else:
                continue
            ok = False
        if not ok:
            return None
    return make(h)


def check_fleet(spec, env, where, error, warn):
    """Problems in a fleet entry with a small craft's hull."""
    hull = check_hull(spec.get("hull"), f"{where} hull", error)
    if hull is None:
        return
    kn = spec.get("speed_kn")
    if isinstance(kn, (int, float)) and kn > hull.top_kn + 0.05:
        warn(f"{where} speed_kn", f"a {hull.craft} of {hull.lpp:g} m makes at most {hull.top_kn:.1f} kn here "
                                  + ("(1.2 times its service speed)" if hull.planing else "(its hull speed)"))
    wind = (env or {}).get("wind_mps", "auto")
    if hull.propulsion == "sail" and not spec.get("track") and isinstance(wind, (int, float)) and wind < 2.0:
        warn(f"{where} hull", f"a yacht in {wind:g} m/s of wind hardly moves (ships.environment.wind_mps)")


def check_pilot(p, hull, where, error):
    """Problems of a participant who steers a small craft."""
    if hull.propulsion != "power":
        error(f"{where} hull", f"a participant cannot steer a {hull.craft}: "
                               f"{', '.join(c for c, h in CRAFT.items() if h.propulsion == 'power')} or a ship")
    if p.get("water_depth_m") is not None:
        error(f"{where} water_depth_m", "is of the ship model; small craft have no shallow-water corrections")
