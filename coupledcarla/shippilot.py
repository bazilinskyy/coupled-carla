"""A participant who steers a ship from her bridge (kind `ship`), among the AI ships of ships.py. The host steps the
ship with the same MMG model (shipmodel.py, there with stopping and astern: Ship.all_quadrants, an approximation) and
moves her actors and the participant's camera every tick; the station or the host's window only sends orders
(shipinput.py) and shows the picture with a conning display.

    participants:
    - {role: helm, kind: ship, hull: feeder, spawn: {lat: 51.97, lon: 4.12, heading: 300}, speed_kn: 8,
       input: keyboard, view: bridge}

Watched every tick: the range, the closest point of approach (CPA) and the hull-to-hull gap to every other ship, and
the distance from her outline to the shore and the quays (the water bodies of the map's scenery.json). Touching the
shore stops her (event ship_aground); touching another ship is logged (ship_contact) and pushes both (shipcontact.py).
A passenger (kind `ship_passenger`, shiprider.py) stands on one of the ships.

At the host's own window the conning panel, the radar and the ships' lights are drawn over the picture as at a station
(ShipView); `displays: {cluster: false}` gives the lines of text back.

Limits: the AI ships keep their routes; with `ships.colregs` they give way (colregs.py). The shore is the water's edge
of the map: there is no bathymetry, so a deep ship "grounds" only there. One depth for the whole map, if any
(water_depth_m).
"""
import csv
import json
import math
import time
from pathlib import Path

import numpy as np

from . import cockpit, colregs, config, look, shipcontact, shipintent, shiplights, shiprescue, shiprider, shiproute, \
    smallcraft, takeover
from . import shipmodel as sm
from .colregs import closest_approach
from .drones import DroneView
from .shipinput import MAX_STEP, SHARES, STOP, VIEWS, BotHelm, Helm, order_index, order_name
from .ships import AIShip, ShipVisual, ShipWorld, TrackPlayer, available_mode, earth_from_carla, fleet_of, hull_of, \
    route_points, shape_parts, spawn_visual

PILOT_KEYS = {"hull", "speed_kn", "telegraph", "water_depth_m", "wing", "axes", "buttons", "joystick", "deadband"}
PILOT_INPUTS = {"keyboard", "gamepad", "wheel", "bot", "autopilot"}
BOT_KEYS = {"path", "engine", "rudder", "start_s", "from_takeover"}
EYE_M = 1.8                      # the eye above the wheelhouse floor (a standing person and the floor's covering)
CELL_M = 4.0                     # Shore.room: the cells of its map of distances
NEAR_M = 500.0                   # hull-to-hull gaps are worked out for ships within this much of touching

LOG_COLUMNS = ["timestamp", "frame", "role", "hull", "pos_x", "pos_y", "pos_z", "lat", "lon", "heading_deg",
               "yaw_rate_dpm", "speed_kn", "surge_kn", "sway_kn", "sog_kn", "cog_deg", "drift_deg", "autopilot",
               "heading_order_deg", "rudder_order_deg", "rudder_deg", "telegraph", "telegraph_step",
               "revolutions_order_rpm", "revolutions_rpm", "view", "shore_m", "aground", "nearest_ship",
               "nearest_range_m", "nearest_gap_m", "cpa_ship", "cpa_m", "tcpa_s"]
CPA_COLUMNS = ["timestamp", "frame", "role", "ship", "range_m", "bearing_deg", "relative_bearing_deg", "gap_m",
               "cpa_m", "tcpa_s"]


# -- geometry ----------------------------------------------------------------------------------------------------

def outline(hull, n=20):
    """The waterline's outline in the body frame, [[forward, starboard], ...] (a closed ring): parallel sides, a bow
    that comes to a point over the last fifth, a stern a little narrower (a plain shape, not the hull's lines)."""
    x = np.linspace(-0.5, 0.5, n)
    half = np.where(x > 0.3, 1.0 - ((x - 0.3) / 0.2) ** 2, np.where(x < -0.4, 1.0 - 0.3 * ((-0.4 - x) / 0.1) ** 2, 1.0))
    x, half = x * hull.lpp, half * hull.beam / 2.0
    return np.vstack([np.column_stack([x, half]), np.column_stack([x, -half])[::-1]])


def placed(ring, x, y, yaw_deg):
    """A body-frame ring at a CARLA pose (forward along the yaw, starboard to its right, y south)."""
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return np.column_stack([x + ring[:, 0] * c - ring[:, 1] * s, y + ring[:, 0] * s + ring[:, 1] * c])


def edges(ring):
    r = np.asarray(ring, dtype=float)[:, :2]
    return np.hstack([r, np.roll(r, -1, axis=0)])


def distances(points, segs):
    """The distance from each point to the nearest of the segments [[x0, y0, x1, y1], ...]."""
    p, a = points[:, None, :], segs[None, :, :2]
    d = segs[None, :, 2:] - a
    t = np.clip(((p - a) * d).sum(-1) / np.maximum((d * d).sum(-1), 1e-12), 0.0, 1.0)
    return np.sqrt((((a + t[..., None] * d) - p) ** 2).sum(-1).min(axis=1))


def inside(points, segs):
    """Whether each point is inside the rings the segments make (even-odd: a ring in a ring is an island)."""
    x, y = points[:, 0][:, None], points[:, 1][:, None]
    x0, y0, x1, y1 = segs.T
    cross = (y0 > y) != (y1 > y)
    with np.errstate(divide="ignore", invalid="ignore"):
        at = x0 + (y - y0) * (x1 - x0) / (y1 - y0)
    return (np.count_nonzero(cross & (x < at), axis=1) % 2).astype(bool)


def gap(ring_a, ring_b):
    """The distance between two outlines (0: they touch or overlap)."""
    a, b = edges(ring_a), edges(ring_b)
    if inside(ring_a, b).any() or inside(ring_b, a).any():
        return 0.0
    return float(min(distances(ring_a, b).min(), distances(ring_b, a).min()))


class Shore:
    """The water a ship can be on: the bodies of scenery.json at her water level, their edges the shore and quays.
    Outside the map's box (box: ((x0, y0), (x1, y1)) in CARLA coordinates; None: no box) nothing is known, and an edge
    of the water there is where the map ends, not a shore."""

    def __init__(self, bodies, level, box=None):
        self.lo, self.hi = np.array(box if box is not None else ((-np.inf, -np.inf), (np.inf, np.inf)), dtype=float)
        self.bodies, self.rings = [], []
        for b in bodies or []:
            rings = [r for r in b.get("rings") or [] if len(r) >= 3]
            if rings and abs(float(b.get("level", 0.0)) - level) < 1.0:
                self.bodies.append(np.vstack([edges(r) for r in rings]))
                self.rings += [[[round(float(p[0]), 1), round(float(p[1]), 1)] for p in r] for r in rings]
        self.known = bool(self.bodies)
        if self.known:
            segs = np.vstack(self.bodies)
            a, b = segs[:, :2], segs[:, 2:]
            cut = (((a < self.lo) & (b < self.lo)) | ((a > self.hi) & (b > self.hi))).any(axis=1)
            self.shore = segs[~cut]
            lo = np.where(np.isfinite(self.lo), self.lo, a.min(axis=0) - 10.0)
            hi = np.where(np.isfinite(self.hi), self.hi, a.max(axis=0) + 10.0)
            self.corner = lo
            self.cells = np.full(np.maximum(1, np.ceil((hi - lo) / CELL_M)).astype(int), np.nan)

    @classmethod
    def load(cls, mdir, level, box=None):
        try:
            return cls(json.loads((Path(mdir) / "scenery.json").read_text()).get("water"), level, box)
        except (OSError, ValueError):
            return cls([], level, box)

    def on_land(self, points):
        """How many of the points are on land."""
        if not self.known:
            return 0
        p = points[((points > self.lo) & (points < self.hi)).all(axis=1)]
        if not len(p):
            return 0
        wet = np.zeros(len(p), dtype=bool)
        for segs in self.bodies:
            wet |= inside(p, segs)
        return int(np.count_nonzero(~wet))

    def room(self, points):
        """The water between each point and the shore (m), below 0 on land, inf off the map: from a map of CELL_M cells
        filled in as it is asked, so up to 3 m too little, and quick enough for looking ahead."""
        p = np.asarray(points, dtype=float).reshape(-1, 2)
        out = np.full(len(p), np.inf)
        if not self.known or not len(self.shore):
            return out
        ij = np.floor((p - self.corner) / CELL_M).astype(int)
        on = ((ij >= 0) & (ij < self.cells.shape)).all(axis=1)
        ij = ij[on]
        new = np.unique(ij[np.isnan(self.cells[ij[:, 0], ij[:, 1]])], axis=0)
        for k in range(0, len(new), 200):
            part = new[k:k + 200]
            at = self.corner + (part + 0.5) * CELL_M
            wet = np.zeros(len(at), dtype=bool)
            for segs in self.bodies:
                wet |= inside(at, segs)
            self.cells[part[:, 0], part[:, 1]] = np.where(wet, 1.0, -1.0) * distances(at, self.shore)
        out[on] = self.cells[ij[:, 0], ij[:, 1]] - 0.71 * CELL_M
        return out

    def distance(self, points):
        """From the nearest of the points to the shore (m); None when the map has none."""
        if not self.known or not len(self.shore):
            return None
        return float(distances(points, self.shore).min())


def clear_start(shore, hull, track, step_m=5.0):
    """The first place (m) along a route (shiproute.Track) where her outline is clear of the land; None: nowhere."""
    ring = outline(hull)
    for k in range(int(track.length / step_m) + 1):
        if not shore.on_land(placed(ring, *sm.to_carla(*track.pose(k * step_m)))):
            return k * step_m
    return None


def bridge_eye(hull, mode="mesh"):
    """(forward, up, half breadth of the wings) of the eye on the bridge, in m from amidships on the waterline: just
    ahead of the wheelhouse's front window, as the meshes are solid. From tools/ship_mesh.py's superstructures (its
    formulas per hull); the `shapes` look: the front of its deckhouse, near the top."""
    L, fb, x_ap = hull.lpp, hull.freeboard, -0.512 * hull.lpp
    wing = 0.49 * hull.beam
    if smallcraft.is_craft(hull):
        return (*hull.eye, wing)
    if mode != "mesh":
        _, house, hx, _, hz = shape_parts(hull)[-2]
        return hx + house / 2 + 0.5, hz + 0.4 * house, wing
    name = hull.name.upper()
    if name == "ROPAX":
        x, floor = x_ap + 0.74 * L, fb + 5 * 2.8
    elif name == "CRUISE":                       # the front of the top deck, which stands ahead of the bridge's
        x, floor = x_ap + 0.76 * L, fb + 10 * 2.9
    elif name == "BARGE":
        x, floor = x_ap + 0.12 * L - 0.4, fb + 4.0
    elif name in ("TUG", "LIFEBOAT", "POLICE_BOAT", "FIRE_BOAT"):
        x, floor = 0.2 * L, fb + 2.8
    else:                                        # tanker and container ship: accommodation aft, 5 or 7 decks
        x, floor = x_ap + 0.1 * L, fb + 2.9 * (7 if name == "KCS" else 5)
    return x + 0.5, floor + EYE_M, wing


# -- the participant's ship ----------------------------------------------------------------------------------------

class PilotShip(AIShip):
    """The participant's ship: stepped, shown and logged by ShipWorld like the others, ordered by her helm."""

    def __init__(self, part, hull, ship, z, mode):
        cfg = part.cfg
        super().__init__({"id": part.role, "speed_kn": cfg.get("speed_kn") or None}, hull, [], ship, z)
        self.part, self.role, self.mode = part, part.role, mode
        self.state = "sailing"
        self.helm = Helm()
        self.input = None                    # the host's PygameHelm or BotHelm
        self.camera_id = None                # a station's camera
        self.view = cfg.get("view") if cfg.get("view") in VIEWS else "bridge"
        self.wing = -1 if cfg.get("wing") == "port" else 1
        self.look = 0.0
        self.quit = False
        shares = tuple(cfg.get("telegraph") or SHARES)
        full, astern = hull.revolutions_for(hull.service_speed_kn * sm.KNOT), getattr(hull, "astern", None) or sm.astern_revolutions(hull)
        self.steps = [astern * s for s in reversed(shares)] + [0.0] + [full * s for s in shares]
        # the telegraph stands at the step nearest to the revolutions she starts with
        self.telegraph = self.nearest_step(ship.n)
        self.rung = False                    # an order was given (until then the starting revolutions hold)
        self.pilot = None                    # the heading autopilot while it is on
        self.ring = outline(hull)
        self.eye = bridge_eye(hull, mode)
        self.others = []                     # per other ship: a dict of the CPA_COLUMNS
        self.nearest_gap = {}                # ship -> [least gap, at t]
        self.shore_m = None
        self.shore_t = -1e9
        self.aground = self.ashore = False
        self.ground_at = (0.0, 0.0)
        self.touching = set()
        self.hits = {}                       # ship -> what shipcontact.resolve() said this tick
        self.counts = {"aground": 0, "contacts": 0}
        self.automation = None               # shiproute.AutomatedShip (studytools.add_ship)

    def nearest_step(self, revolutions):
        """The telegraph's step for these revolutions (rev/s)."""
        return min(range(len(self.steps)), key=lambda k: abs(self.steps[k] - revolutions)) - STOP

    @property
    def automated(self):
        return self.automation is not None and self.automation.active

    def pose(self):
        """CARLA x, y, yaw."""
        return sm.to_carla(self.ship.x, self.ship.y, self.ship.psi)

    def map_pose(self):
        """x, y, yaw and speed over the ground (m/s), for the session page's map (livemap.py)."""
        return (*self.pose(), self.ship.speed_over_ground)

    def order(self, helm):
        """New standing orders: the events for the log. While she is automated only the view and the look count."""
        out, sh = [], self.ship
        if self.automated:
            helm = Helm(look=helm.look, events=[e for e in helm.events if e not in ("port", "starboard")])
            self._look(helm, out)
            self.helm = helm
            return out
        helm.rudder_deg = max(-self.hull.rudder_max_deg, min(self.hull.rudder_max_deg, helm.rudder_deg))
        if helm.telegraph is not None and (helm.telegraph != self.telegraph or not self.rung):
            changed = helm.telegraph != self.telegraph
            self.telegraph, self.rung = helm.telegraph, True
            sh.n_cmd = self.steps[helm.telegraph + STOP]
            if changed:
                out.append(("ship_telegraph", order_name(self.telegraph)))
        if helm.autopilot and self.pilot is None:
            self.pilot = sm.Autopilot(heading=sh.psi)
            out.append(("ship_autopilot", f"on {math.degrees(sh.psi) % 360:.1f}"))
        elif not helm.autopilot and self.pilot is not None:
            self.pilot = None
            out.append(("ship_autopilot", "off"))
        self._look(helm, out)
        if self.pilot is None and abs(helm.rudder_deg - self.helm.rudder_deg) >= 0.5 and not self.part.station \
                and isinstance(self.input, BotHelm):
            out.append(("ship_rudder", f"{helm.rudder_deg:+.0f}"))
        self.helm = helm
        return out

    def _look(self, helm, out):
        for e in helm.events:
            if e == "view":
                self.view = VIEWS[(VIEWS.index(self.view) + 1) % len(VIEWS)]
                out.append(("ship_view", self.view))
            elif e == "wing":
                self.wing = -self.wing
            elif e in ("port", "starboard") and self.pilot is not None:
                self.pilot.heading = sm.wrap(self.pilot.heading + math.radians(1.0 if e == "starboard" else -1.0))
            elif e == "look_ahead":
                self.look = 0.0
            elif e in ("blast", "long_blast"):
                out.append(("ship_whistle", "short" if e == "blast" else "long"))
            elif e == "quit":
                self.quit = True
        helm.events = []

    def steer(self, dt):
        """The rudder's order for this tick: the wheel's, or the autopilot's while she makes headway (going astern
        the rudder works the other way round and hardly at all: midships)."""
        sh = self.ship
        self.look = (self.look + self.helm.look * dt + 180.0) % 360.0 - 180.0
        if self.pilot is None:
            sh.autopilot, sh.rudder_cmd = None, math.radians(self.helm.rudder_deg)
        elif sh.u > 0.1:
            sh.autopilot = self.pilot
        else:
            sh.autopilot, sh.rudder_cmd = None, 0.0

    def cpa(self):
        """The ship with the least CPA among those still closing, else None."""
        near = [o for o in self.others if o["tcpa_s"] > 0.0]
        return min(near, key=lambda o: o["cpa_m"]) if near else None

    def instruments(self):
        """(values, conditions) for a conning panel's design (data/incar/conning.json, incar.py)."""
        sh, kn, o = self.ship, 1.0 / sm.KNOT, self.cpa()
        return ({"heading": f"{math.degrees(sh.psi) % 360:05.1f}", "cog": f"{math.degrees(sh.course) % 360:05.1f}",
                 "rot": f"{60 * math.degrees(sh.r):+.1f}", "stw": f"{sh.u * kn:.1f}",
                 "sog": f"{sh.speed_over_ground * kn:.1f}", "rudder": f"{math.degrees(sh.delta):+.0f}",
                 "rudder_order": f"{math.degrees(sh.rudder_cmd):+.0f}", "engine": order_name(self.telegraph).upper(),
                 "rpm": f"{60 * sh.n:.0f}", "rpm_order": f"{60 * sh.n_cmd:.0f}",
                 "cpa": f"{o['cpa_m']:.0f}" if o else "", "tcpa": f"{o['tcpa_s'] / 60:.1f}" if o else "",
                 "cpa_ship": o["ship"] if o else "", "shore": f"{self.shore_m:.0f}" if self.shore_m is not None else ""},
                {"cpa": o is not None, "cpa_alarm": o is not None and o["cpa_m"] < 200.0 and o["tcpa_s"] < 600.0,
                 "shore": self.shore_m is not None, "aground": self.aground,
                 "contact": bool(self.touching) and not self.aground,
                 "autopilot": self.pilot is not None})

    def conning(self):
        """The conning display's lines."""
        sh, kn = self.ship, 1.0 / sm.KNOT

        def side(deg):
            return f"{abs(deg):.0f} {'STBD' if deg > 0 else 'PORT'}" if abs(deg) >= 0.5 else "MIDSHIPS"

        def scale(deg, order, half=14):
            """Port to starboard: the rudder (#) and its order (^) on one scale."""
            row = ["-"] * (2 * half + 1)
            row[half] = "|"
            lim = self.hull.rudder_max_deg
            row[half + round(half * max(-1.0, min(1.0, order / lim)))] = "^"
            row[half + round(half * max(-1.0, min(1.0, deg / lim)))] = "#"
            return "P[" + "".join(row) + "]S"
        order = math.degrees(sh.rudder_cmd)
        now = math.degrees(sh.delta)
        lines = [f"HDG {math.degrees(sh.psi) % 360:5.1f}   COG {math.degrees(sh.course) % 360:5.1f}   "
                 f"ROT {60 * math.degrees(sh.r):+5.1f} deg/min",
                 f"SPEED {sh.u * kn:+5.1f} kn ahead  {sh.vm * kn:+4.1f} kn stbd   SOG {sh.speed_over_ground * kn:4.1f} kn",
                 f"RUDDER {scale(now, order)}  {side(now)} (order {side(order)})",
                 f"ENGINE {order_name(self.telegraph).upper()}   {60 * sh.n:+.0f} rpm (order {60 * sh.n_cmd:+.0f})"
                 + ("   AUTOMATED" if self.automated else "")
                 + (f"   AUTOPILOT {math.degrees(self.pilot.heading) % 360:.1f}" if self.pilot else "   HAND STEERING")]
        o = self.cpa()
        if o is not None:
            lines.append(f"CPA {o['cpa_m']:.0f} m in {o['tcpa_s'] / 60:.1f} min  {o['ship']}  "
                         f"{o['bearing_deg']:03.0f} deg  {o['range_m']:.0f} m")
        if self.shore_m is not None:
            lines.append(f"SHORE {self.shore_m:.0f} m   {self.view.upper().replace('_', ' ')}")
        warn = [w for w, on in (("AGROUND", self.aground), ("CONTACT " + ", ".join(sorted(self.touching)),
                                                           self.touching)) if on]
        return lines + (["  ".join(warn)] if warn else [])


class BridgeWorld(ShipWorld):
    """ShipWorld with participants: their ships, orders, watch-keeping, cameras and logs. The run loop calls add_pilot()
    while spawning participants, then start(), step() and log_frame() as for the AI ships alone."""

    view = None                 # the host window's or frame saver's camera (ShipView)
    bridge_f = None
    chart_for = frozenset()     # roles whose station has just come up: they get the map's water once (broadcast)
    riders = ()                 # the passengers on board (shiprider.Rider)
    tors = {}                   # role -> take-over state (studytools.HostStudy.tor)
    intercept = None            # studytools.HostStudy.intercept: whether the automation has the host window's ship

    def prepare(self):
        """The environment, the water level and the shore: needed before the first participant's ship is placed."""
        if self.env is None:
            super().prepare()
            self.chart_for, self.riders, self.boarded = set(), [], {}
            self.shining, self.k, self.weather_t = False, shiplights.K_CLEAR, -1e9
            self.contact = self.cfg.get("contact", "participants")
            self.on_land, self.land_t = set(), -1e9
            self.on_board = bool(self.pilot_parts() or shiprider.riders(self.tc))
            self.touch = set()               # pairs of AI ships in contact
            box = (self.tc.get("map") or {}).get("bbox")
            if box:                              # [south, west, north, east]: CARLA's y is south
                (x0, y1), (x1, y0) = self.geo.to_carla(box[0], box[1]), self.geo.to_carla(box[2], box[3])
                box = ((x0, y0), (x1, y1))
            self.shore = Shore.load(self.mdir, self.level, box)
            if self.pilot_parts() and not self.shore.known:
                self.log("ships: the map has no water bodies at this level (scenery.json): no shore, nobody grounds")

    def pilot_parts(self):
        return [p for p in self.tc.get("participants") or [] if isinstance(p, dict) and p.get("kind") == "ship"]

    def level_points(self):
        """The points the water level is taken at: the participants' ships' too."""
        out = super().level_points()
        for p in self.pilot_parts():
            sp = p.get("spawn") or {}
            pts = ([[sp["lat"], sp["lon"]]] if "lat" in sp else []) + list((p.get("bot") or {}).get("path") or []) + \
                list((p.get("automation") or {}).get("route") or [])
            out += [(e, -n) for n, e in route_points(self.geo, pts)]
        return out

    def start(self):
        super().start()
        if self.riders:
            self.rider_f = open(self.out / "ship_passenger.csv", "w", newline="")
            self.rider_w = csv.writer(self.rider_f, delimiter=";")
            self.rider_w.writerow(shiprider.LOG_COLUMNS)
        if not self.pilots:
            return
        self.bridge_f = open(self.out / "ship_bridge.csv", "w", newline="")
        self.bridge_w = csv.writer(self.bridge_f, delimiter=";")
        self.bridge_w.writerow(LOG_COLUMNS)
        self.cpa_f = open(self.out / "ship_cpa.csv", "w", newline="")
        self.cpa_w = csv.writer(self.cpa_f, delimiter=";")
        self.cpa_w.writerow(CPA_COLUMNS)

    @property
    def pilots(self):
        return [s for s in self.ships if isinstance(s, PilotShip)]

    @property
    def quit(self):
        return any(s.quit for s in [*self.pilots, *self.riders])

    def _add(self, spec):
        if spec.get("id") is None or str(spec["id"]) not in self.boarded:     # a passenger's ship is there already
            super()._add(spec)
            self._off_the_land(self.ships[-1])

    def _off_the_land(self, s):
        """An AI ship whose hull would lie on land at the start of her route starts at the first place along it that is
        clear, in a trial with somebody on a ship (self.on_board; the other trials stay as they were)."""
        x, y, yaw = sm.to_carla(s.ship.x, s.ship.y, s.ship.psi)
        if s.ferry is not None:                   # at her berth, beside the quay
            return
        if isinstance(s.ship, TrackPlayer) or not self.shore.on_land(placed(self._ring(s.hull), x, y, yaw)):
            return
        track = shiproute.Track(s.route)
        m = clear_start(self.shore, s.hull, track) if self.on_board and not s.spec.get("advance_s") else None
        if m is None:
            s.ashore = True
            self.log(f"ships: {s.name} starts with her hull on land")
            return
        sh = s.ship
        sh.x, sh.y, sh.psi = track.pose(m)
        sh.autopilot = sm.Autopilot(waypoints=track.ahead(m), reach_m=shiproute.reach(s.hull))
        self._sails(s)
        self.events.append(("ship_start_moved", "", f"{s.name} {m:.0f} m along her route, clear of the land"))
        self.log(f"ships: {s.name} would start on land: {m:.0f} m along her route instead")

    def _look_at_the_land(self, t):
        """Without anybody on a ship the AI ships do not ground; the log says when one's hull is on land (once a second)."""
        if self.on_board or not self.shore.known or t - self.land_t < 1.0:
            return
        self.land_t = t
        for s in self.ships:
            if isinstance(s, PilotShip) or s.state in ("waiting", "removed") or (s.ferry and s.ferry.assisted):
                continue
            ring = placed(self._ring(s.hull), *sm.to_carla(s.ship.x, s.ship.y, s.ship.psi))
            on = self.shore.room(ring).min() < 1.0 and self.shore.on_land(ring) > 0
            if on and s.name not in self.on_land:
                self.events.append(("ship_on_land", self._aid(s), f"{s.name} at {ring[:, 0].mean():.0f},"
                                                                  f"{ring[:, 1].mean():.0f}"))
            (self.on_land.add if on else self.on_land.discard)(s.name)

    def _spawn(self, s):
        if s.visual is None:
            super()._spawn(s)

    def add_rider(self, part):
        """The passenger, on board a ship of the fleet (sailed from now on) or of a participant; returns her actor."""
        self.prepare()
        want = part.cfg.get("ship")
        s = next((s for s in self.ships if s.name == str(want)), None)
        if s is None:
            spec = next((q for q in fleet_of(self.cfg) if str(q.get("id")) == str(want)), None)
            if spec is None:
                raise ValueError(f"{part.role}: no ship {want!r} in ships.fleet or among the participants before them")
            super()._add(spec)
            s = self.ships[-1]
            self._off_the_land(s)
            self.boarded[str(want)] = s
            self._spawn(s)
            if s.visual.actor is None:           # the run loop needs an actor
                self.modes[s.hull.name], s.visual = "shapes", None
                self._spawn(s)
        r = shiprider.Rider(part, s, bridge_eye(s.hull, s.visual.mode))
        self.riders.append(r)
        part.ship, part.rider = s, r
        self.events.append(("ship_boarded", self._aid(s), f"{r.role} on {s.name}, {r.view}"))
        return s.visual.actor

    def add_pilot(self, part):
        """The participant's ship at her spawn point; returns her actor."""
        self.prepare()
        cfg = part.cfg
        hull = hull_of({"hull": cfg.get("hull", "feeder"), "id": part.role})
        if cfg.get("water_depth_m"):
            hull = sm.shallow_hull(hull, float(cfg["water_depth_m"]))
        auto = takeover.spec(cfg.get("automation"), "ship")
        if auto:                                 # she starts on her route, as an automated car does
            if len(auto.get("route") or []) < 2:
                raise ValueError(f"{part.role}: automation needs a route of at least two [lat, lon] points")
            (n, e), (n1, e1) = route_points(self.geo, auto["route"])[:2]
            psi, kn = math.atan2(e1 - e, n1 - n), auto["speed_kn"]
            kn = float(cfg.get("speed_kn") or hull.service_speed_kn) if kn is None else float(kn)
        else:
            sp = cfg["spawn"]
            n, e = earth_from_carla(*self.geo.to_carla(sp["lat"], sp["lon"]))
            psi, kn = math.radians(float(sp.get("heading", 0.0))), float(cfg.get("speed_kn", 0.0))
        ship = getattr(hull, "ship_class", sm.Ship).at_speed(hull, kn, x=n, y=e, psi=psi, env=self.env, wave_every_s=1.0,
                                                             all_quadrants=True)
        mode = available_mode(self.world, self.cfg.get("visual", "auto"), hull.name, self.log)
        x, y, yaw = sm.to_carla(ship.x, ship.y, ship.psi)
        visual = spawn_visual(self.world, mode, hull, (x, y, self.level), yaw, part.role, self.log) \
            if mode != "none" else ShipVisual("none", [])
        if visual.actor is None and mode != "shapes":     # the run loop needs an actor for a participant
            mode = "shapes"
            visual = spawn_visual(self.world, mode, hull, (x, y, self.level), yaw, part.role, self.log)
        self.modes[hull.name] = mode
        s = PilotShip(part, hull, ship, self.level, mode)
        s.visual = visual
        part.ship = s
        self.ships.append(s)
        if not part.station and cfg.get("input", "keyboard") in ("bot", "autopilot"):
            s.input = self._bot_helm(cfg)
        s.ashore = self.shore.on_land(placed(s.ring, x, y, yaw)) > 0
        if s.ashore:
            self.log(f"ships: {part.role} does not lie clear of the shore at her spawn point")
        self.events.append(("ship_spawn", self._aid(s), f"{s.name} {hull.name} {mode} at {x:.1f},{y:.1f},{s.z:.1f} "
                                                        f"{ship.speed / sm.KNOT:.1f} kn (participant)"))
        return visual.actor

    def automate(self, s, sp):
        """Her automation (studytools.HostStudy.add_ship): sp is her `automation` over takeover.SHIP_DEFAULTS."""
        sp["takeover"]["stop_step"] = order_index(sp["takeover"]["stop_order"]) + STOP
        kn = s.ship.speed / sm.KNOT if sp["speed_kn"] is None else sp["speed_kn"]
        voyage = self.voyage(s, route_points(self.geo, sp["route"]), kn, sp)
        s.pilot = voyage.pilot
        return shiproute.AutomatedShip(s, voyage, sp, lambda: self.seen_by(s), self.env.current_ne())

    @property
    def room_beside(self):
        """For shiproute.Voyage: the least water beside a hull at poses (north, east, heading) of the model's frame."""
        if not self.shore.known:
            return None

        def room(hull, poses):
            ring = self._ring(hull)[::3]
            rings = np.vstack([placed(ring, *sm.to_carla(*p)) for p in poses])
            return self.shore.room(rings).reshape(len(poses), -1).min(axis=1)
        return room

    @property
    def water_at(self):
        """For shiprescue.py: the water at places (north, east) of the model's frame."""
        if not self.shore.known:
            return None
        return lambda points: self.shore.room(np.column_stack([points[:, 1], -points[:, 0]]))

    def _bot_helm(self, cfg):
        bot = cfg.get("bot") or {}
        return BotHelm(route_points(self.geo, bot.get("path") or []), bot.get("engine"), bot.get("rudder"),
                       bot.get("start_s", 0.0), bot.get("from_takeover", False))

    def local_input(self, s, window):
        """A keyboard or gamepad at the host's window, or without one (--headless) her bot."""
        if s.input is not None:
            return
        cfg = s.part.cfg
        if isinstance(s, shiprider.Rider):
            if window:
                from .shipinput import PygameHelm
                s.input = PygameHelm(cfg.get("input", "keyboard"), cfg)
            return
        if window:
            from .shipinput import PygameHelm
            s.input = PygameHelm(cfg.get("input", "keyboard"), cfg, s.telegraph, s.hull.rudder_max_deg)
        else:
            s.input = self._bot_helm(cfg)
            self.log(f"ships: {s.role} steered by her bot (no window)" if cfg.get("bot") else
                     f"ships: {s.role} has no window and no bot: she holds her heading and revolutions")

    def on_message(self, msg):
        """A station's orders (ship_input) or its camera (ship_camera). True if handled."""
        kind = msg.get("type")
        if kind not in ("ship_input", "ship_camera"):
            return False
        s = next((s for s in [*self.pilots, *self.riders] if s.role == msg.get("role")), None)
        if s is None:
            return True
        if isinstance(s, shiprider.Rider) and kind == "ship_input":
            if msg.get("bot"):
                s.start_bot()
            else:
                try:
                    s.heed(Helm.from_message(msg))
                except (TypeError, ValueError):
                    pass
            return True
        if kind == "ship_camera":
            s.camera_id = msg.get("camera_id")
            self.chart_for.add(s.role)
        elif msg.get("bot"):
            s.input = s.input or self._bot_helm(s.part.cfg)
        elif s.input is None:
            try:
                helm = Helm.from_message(msg, s.hull.rudder_max_deg)
            except (TypeError, ValueError):
                return True
            self._ordered(s, helm)
        return True

    def _ordered(self, s, helm):
        for name, detail in s.order(helm):
            self.events.append((name, self._aid(s), f"{s.role} {detail}"))
            if name == "ship_whistle":
                self.whistle(s, detail)

    def _command(self, s, t, dt, events):
        """This tick's orders, before the model's step."""
        if isinstance(s.input, BotHelm):
            bot = s.input
            if s.automated and (self.intercept is None or self.intercept(s.part, None, t, events)
                                if not s.part.station else True):
                s.steer(dt)
                return
            if s.automation is not None and not bot.path:       # took over: the rest of the route by herself
                bot.path = s.automation.voyage.track.ahead(s.automation.voyage.track.m + 0.5 * s.hull.lpp)
            had = s.pilot
            if t >= bot.start_s:
                self._ordered(s, bot.orders(t))
                if s.pilot is None and had is not None:
                    bot.path = bot.path[had.index:]          # by hand for a while: the rest of the way afterwards
                elif s.pilot is not None and had is None and bot.path:
                    s.pilot.waypoints, s.pilot.reach_m = bot.path, 0.5 * s.hull.lpp
        elif s.input is not None:
            if s.automated:
                s.input.follow(math.degrees(s.ship.rudder_cmd), s.telegraph)
            helm = s.input.poll(events)
            if s.automation is not None and self.intercept is not None:
                self.intercept(s.part, helm, t, events)
            self._ordered(s, helm)
        s.steer(dt)

    def _sail(self, s, dt):
        """The model's step; against the shore she stops where she touched and can only leave it the other way."""
        sh = s.ship
        before = (sh.x, sh.y, sh.psi)
        sh.step(dt)
        x, y, yaw = s.pose()
        moved = (sh.speed_over_ground + abs(sh.r) * s.hull.lpp) * (sh.t - s.shore_t)
        if s.shore_m is not None and s.shore_m > 5.0 + 2.0 * moved:
            return                               # far from any shore
        if not self.shore.on_land(placed(s.ring, x, y, yaw)):
            s.ashore = False
            if s.aground and math.hypot(sh.x - s.ground_at[0], sh.y - s.ground_at[1]) > 0.5:
                s.aground = False                # off again, not only nudged by her own propeller
            return
        if s.ashore:                             # placed on the shore by her spawn point: let her get off it
            return
        if not s.aground:
            s.counts["aground"] += 1
            self.events.append(("ship_aground", self._aid(s), f"{s.role} at {sh.speed_over_ground / sm.KNOT:.1f} kn"))
            s.ground_at = before[:2]
        s.aground = True
        sh.x, sh.y, sh.psi = before
        sh.u = sh.vm = sh.r = 0.0

    def _grounds(self, s, before):
        """An AI ship against the shore stops where she touched, as the participants' do (_sail)."""
        ring = placed(self._ring(s.hull), *sm.to_carla(s.ship.x, s.ship.y, s.ship.psi))
        if self.shore.room(ring).min() > 1.0 or not self.shore.on_land(ring):
            s.ashore = s.aground = False
            return
        if getattr(s, "ashore", False):              # her start could not be moved clear
            return
        if not getattr(s, "aground", False):
            self.events.append(("ship_aground", self._aid(s), f"{s.name} at {s.ship.speed_over_ground / sm.KNOT:.1f} kn"))
        s.aground = True
        s.ship.x, s.ship.y, s.ship.psi = before
        s.ship.u = s.ship.vm = s.ship.r = 0.0

    def _watch(self, s, t):
        """The other ships' CPAs and gaps, the shore's distance (twice a second), the contacts."""
        sh = s.ship
        x, y, yaw = s.pose()
        me, v = (sh.x, sh.y), sh.velocity_ne()
        mine = placed(s.ring, x, y, yaw)
        s.others = []
        touching = set()
        for o in self.ships:
            if o is s or o.state in ("waiting", "removed"):
                continue
            oh = o.ship
            dist = math.hypot(oh.x - sh.x, oh.y - sh.y)
            cpa, tcpa = closest_approach(me, v, (oh.x, oh.y), oh.velocity_ne())
            bearing = math.degrees(math.atan2(oh.y - sh.y, oh.x - sh.x)) % 360.0
            between = None
            if dist < (s.hull.lpp + o.hull.lpp) / 2.0 + NEAR_M:
                between = gap(mine, placed(getattr(o, "ring", None) if isinstance(o, PilotShip) else
                                           self._ring(o.hull), *sm.to_carla(oh.x, oh.y, oh.psi)))
                least = s.nearest_gap.get(o.name)
                if least is None or between < least[0]:
                    s.nearest_gap[o.name] = [between, t]
                if between <= 0.0 or o.name in s.hits or (self.contact and o.name in s.touching
                                                          and between < shipcontact.APART_M):
                    touching.add(o.name)
            s.others.append({"ship": o.name, "range_m": dist, "bearing_deg": bearing,
                             "relative_bearing_deg": math.degrees(sm.wrap(math.radians(bearing) - sh.psi)),
                             "gap_m": between, "cpa_m": cpa, "tcpa_s": tcpa})
        for name in sorted(touching - s.touching):
            s.counts["contacts"] += 1
            hit = s.hits.get(name)
            self.events.append(("ship_contact", self._aid(s), f"{s.role} with {name} at "
                                f"{(hit['speed_mps'] if hit else sh.speed_over_ground) / sm.KNOT:.1f} kn"
                                + self._blow(hit)))
        s.touching = touching
        if sh.t - s.shore_t >= 0.5:
            s.shore_m, s.shore_t = self.shore.distance(mine), sh.t

    @staticmethod
    def _blow(hit):
        return f", closing {hit['closing_mps']:.2f} m/s, {hit['energy_j'] / 1e6:.2f} MJ" if hit else ""

    def _contacts(self, t):
        """Ships that touch push each other away (shipcontact.py), after everyone's step and before the pictures."""
        for s in self.pilots:
            s.hits = {}
        if not self.contact:
            return
        out = [s for s in self.ships if s.state not in ("waiting", "removed")]
        touch = set()
        for i, a in enumerate(out):
            for b in out[i + 1:]:
                if self.contact != "all" and not (isinstance(a, PilotShip) or isinstance(b, PilotShip)):
                    continue
                if math.hypot(a.ship.x - b.ship.x, a.ship.y - b.ship.y) > \
                        (math.hypot(a.hull.lpp, a.hull.beam) + math.hypot(b.hull.lpp, b.hull.beam)) / 2:
                    continue
                rings = [self._ring_ne(s) for s in (a, b)]
                speed = {q.name: q.ship.speed_over_ground for q in (a, b)}
                hit = shipcontact.resolve(*(shipcontact.Body(s.ship, s.hull, isinstance(s.ship, TrackPlayer)
                                                             or getattr(s, "aground", False)) for s in (a, b)),
                                          *rings, free=self._may_lie)
                pair = (a.name, b.name)
                if hit is None:
                    if pair in self.touch and gap(*rings) < shipcontact.APART_M:
                        touch.add(pair)
                    continue
                touch.add(pair)
                for me, other in ((a, b), (b, a)):
                    if isinstance(me, PilotShip):
                        me.hits[other.name] = dict(hit, speed_mps=speed[me.name])
                if pair not in self.touch and not (isinstance(a, PilotShip) or isinstance(b, PilotShip)):
                    self.events.append(("ship_contact", self._aid(a), f"{a.name} with {b.name} at "
                                        f"{speed[a.name] / sm.KNOT:.1f} kn" + self._blow(hit)))
        self.touch = touch

    def _ring_ne(self, s):
        """Her waterline in the model's frame (north, east)."""
        ring = placed(self._ring(s.hull), *sm.to_carla(s.ship.x, s.ship.y, s.ship.psi))
        return np.column_stack([-ring[:, 1], ring[:, 0]])

    def _may_lie(self, body, north, east):
        """Whether a ship pushed there stays off the land."""
        s = next(q for q in self.ships if q.ship is body.ship)
        if getattr(s, "ashore", False):
            return True
        return not self.shore.on_land(placed(self._ring(s.hull), *sm.to_carla(north, east, s.ship.psi)))

    def _ring(self, hull):
        rings = self.__dict__.setdefault("_rings", {})
        if hull.name not in rings:
            rings[hull.name] = outline(hull)
        return rings[hull.name]

    def _advance(self, s, t, dt, events):
        if not isinstance(s, PilotShip):
            before = (s.ship.x, s.ship.y, s.ship.psi)
            super()._advance(s, t, dt, events)
            if self.on_board and not isinstance(s.ship, TrackPlayer) and s.state != "removed" and not (
                    s.ferry and s.ferry.assisted):
                self._grounds(s, before)
            return
        self._command(s, t, dt, events)
        x0, y0 = s.ship.x, s.ship.y
        self._sail(s, dt)
        s.sailed_m += math.hypot(s.ship.x - x0, s.ship.y - y0)

    def step(self, t, dt, events=()):
        super().step(t, dt, events)
        t0 = time.perf_counter()
        self.t = t
        for s in self.pilots:
            self._watch(s, t)
        self._look_at_the_land(t)
        for r in self.riders:
            if r.input is not None:
                r.heed(r.input.poll(events))
            r.step(t, dt)
        if (self.pilots or self.riders) and t - self.weather_t >= 5.0:
            self._look_at_the_weather(t)
        if self.view is not None and events:
            self.view.keys(events)
        if self.queue is not None:
            self._cameras(dt)
        self.cost += time.perf_counter() - t0

    def _look_at_the_weather(self, t):
        """Whether the ships show their lights, and how far those reach (every 5 s: the dashboard can change it)."""
        self.weather_t = t
        try:
            on, visibility = shiplights.lit(self.world.get_weather(), self.cfg.get("lights", "auto"))
        except (RuntimeError, AttributeError):
            return
        self.k = shiplights.transmissivity(visibility)
        if on != self.shining:
            self.shining = on
            self.events.append(("ship_lights", "", ("on" if on else "off") + (
                f", visibility {visibility:.0f} m" if visibility is not None else "")))

    # -- the picture and the stations -----------------------------------------------------------------------------
    def camera_transform(self, s, dt=0.0):
        """The bridge: just ahead of the wheelhouse's windows; the wing: at its outer end, looking a little down along
        the side; chase: behind and above. The look turns the first two."""
        carla = self.carla
        if isinstance(s, shiprider.Rider):
            sh = s.on.ship
            x, y, yaw = sm.to_carla(sh.x, sh.y, sh.psi)
            z = s.on.z
            fwd, side, up, look, pitch = s.stand()
        else:
            x, y, yaw = s.pose()
            z = s.z
            fwd, side, up, look, pitch = self._stand(s)
        c, sn = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        return carla.Transform(carla.Location(x=x + fwd * c - side * sn, y=y + fwd * sn + side * c, z=z + up),
                               carla.Rotation(pitch=pitch, yaw=yaw + look))

    @staticmethod
    def _stand(s):
        """(forward, starboard, up, look, pitch) of the helmsman's eye."""
        fwd, up, wing = s.eye
        side, look, pitch = 0.0, s.look, -2.0
        L = s.hull.lpp
        if s.view == "chase":
            fwd, up, look, pitch = -1.1 * L, 0.35 * L + 10.0, 0.0, -15.0
            if L < 20.0:                              # a small craft: further off in lengths, lower, or she is below the picture
                fwd, up, pitch = -2.2 * L, 0.35 * L + 2.0, -8.0
        elif s.view == "bridge_wing":
            fwd, side, pitch = fwd - 2.0, s.wing * (wing + 0.6), -8.0
        return fwd, side, up, look, pitch

    def _cameras(self, dt):
        for s in [*self.pilots, *self.riders]:
            cam = s.camera_id if s.part.station else (self.view.camera.id if self.view is not None and
                                                      self.view.pilot is s and self.view.camera else None)
            if cam is not None:
                self.queue(self.carla.command.ApplyTransform(cam, self.camera_transform(s, dt)))

    def hud(self, s):
        return s.lines() if isinstance(s, shiprider.Rider) else s.conning()

    def hud_message(self, s):
        """What the screen and the loudspeakers around a participant on a ship need (`ears`: where they stand)."""
        at = self.camera_transform(s).location
        own = s.on if isinstance(s, shiprider.Rider) else s
        out = {"type": "ship_hud", "lines": self.hud(s), "ears": [at.x, at.y, at.z],
               "kmh": round(3.6 * own.ship.speed_over_ground, 1),
               "engine": {"rpm": round(60 * own.ship.n, 1), "inside": s.view == "bridge",
                          "above_water": round(at.z - own.z, 1),
                          "service_rpm": round(60 * own.hull.revolutions_for(own.hull.service_speed_kn * sm.KNOT), 1)},
               "lights": self.lights(own) if self.shining or any(map(shiprescue.blue, self._under_way())) else None,
               "sources": self.sources(own)}
        if own is s:
            out.update(telegraph=s.telegraph, max_rudder=s.hull.rudder_max_deg,
                       rudder=round(math.degrees(s.ship.rudder_cmd), 1), values=s.instruments(), radar=self.radar(s))
        else:
            sh = own.ship
            out["values"] = ({"heading": f"{math.degrees(sh.psi) % 360:05.1f}",
                              "rot": f"{60 * math.degrees(sh.r):+.1f}",
                              "sog": f"{sh.speed_over_ground / sm.KNOT:.1f}"}, {})
        return out

    def _under_way(self):
        return [o for o in self.ships if o.state not in ("waiting", "removed")]

    def lights(self, own):
        """Every ship's navigation lights for shiplights.Overlay, in CARLA coordinates."""
        fits, rows = self.__dict__.setdefault("_fits", {}), []
        for o in self._under_way():
            h = o.hull
            lies = getattr(o, "lies", None)
            if lies:
                fits.setdefault(h.name + lies, shiplights.lying(h.lpp, h.beam, h.freeboard, lies))
            elif smallcraft.is_craft(h):             # a status lamp changes: not kept
                fits[h.name] = smallcraft.lights(h, smallcraft.status_of(o))
            elif h.name not in fits:
                fwd, up, _ = bridge_eye(h)
                fits[h.name] = [(*(v if isinstance(v, (str, tuple)) else round(v, 2) for v in row),)
                                for row in shiplights.fit(h.lpp, h.beam, h.freeboard, fwd, up)]
            x, y, yaw = sm.to_carla(o.ship.x, o.ship.y, o.ship.psi)
            vn, ve = o.ship.velocity_ne()
            rows.append({"id": o.name, "x": round(x, 2), "y": round(y, 2), "z": round(o.z, 2), "yaw": round(yaw, 2),
                         "vx": round(float(ve), 2), "vy": round(float(-vn), 2), "l": h.lpp, "b": h.beam,
                         "fb": round(h.freeboard, 2), "lights": (fits[h.name + (lies or "")] if self.shining else []) + (
                             [shiplights.blue(h.lpp, h.freeboard, *bridge_eye(h)[:2], self.shining)]
                             if shiprescue.blue(o) else [])})
        return {"k": self.k, "own": own.name, "ships": rows}

    def sources(self, own=None):
        """The other ships as sources of sound (soundscape.py), in CARLA coordinates."""
        out = []
        for k, o in enumerate(self.ships):
            if o is own or o.state in ("waiting", "removed"):
                continue
            x, y, yaw = sm.to_carla(o.ship.x, o.ship.y, o.ship.psi)
            vn, ve = o.ship.velocity_ne()
            service = o.hull.revolutions_for(o.hull.service_speed_kn * sm.KNOT)
            # a replayed ship has no engine: the revolutions that hold her speed
            n = o.hull.revolutions_for(o.ship.speed) if isinstance(o.ship, TrackPlayer) else abs(o.ship.n)
            out.append({"id": k, "x": round(x, 1), "y": round(y, 1), "z": round(o.z, 1), "yaw": round(yaw, 1),
                        "vx": round(float(ve), 2), "vy": round(float(-vn), 2), "l": o.hull.lpp, "b": o.hull.beam,
                        "fb": round(o.hull.freeboard, 1), "rpm": round(60 * n, 1), "share": round(n / service, 3),
                        "stw": round(o.ship.speed, 2), **(smallcraft.noise(o.hull) if smallcraft.is_craft(o.hull) else {}),
                        **({"siren": True} if shiprescue.siren(o) else {})})
        return out

    def broadcast(self, control, ticks):
        """Every 5th tick: to each station on a ship what its screen and sound need, and to all stations the ships'
        noise when `sound.ships` is true (auto: only on ships)."""
        if control is None or ticks % 5:
            return
        for role in sorted(self.chart_for):
            control.send(role, self.chart())
        self.chart_for.clear()
        for s in [*self.pilots, *self.riders]:
            if s.part.station:
                control.send(s.role, self.hud_message(s))
        if (self.tc.get("sound") or {}).get("ships") is True:
            control.broadcast({"type": "ship_sounds", "sources": self.sources()})

    def chart(self):
        """The map's water for the radar, and the map's edges: nothing is known beyond them."""
        box = [*self.shore.lo, *self.shore.hi]
        return {"type": "ship_chart", "water": self.shore.rings,
                "box": [round(float(v), 1) for v in box] if np.isfinite(box).all() else None}

    def radar(self, s):
        """The other ships and her own for the station's radar (shipdisplay.py), in CARLA coordinates."""
        def row(o):
            vn, ve = o.ship.velocity_ne()
            return [*(round(v, 1) for v in sm.to_carla(o.ship.x, o.ship.y, o.ship.psi)), round(float(ve), 2),
                    round(float(-vn), 2), round(o.hull.lpp, 1), round(o.hull.beam, 1)]
        near = {o["ship"]: o for o in s.others}
        return {"own": row(s), "ships": [
            {"id": o.name, **dict(zip(("x", "y", "yaw", "vx", "vy", "l", "b"), row(o))),
             "cpa": round(near[o.name]["cpa_m"], 1), "tcpa": round(near[o.name]["tcpa_s"], 1), **self.sent_to(s, o),
             **({"rescue": True} if shiprescue.blue(o) else {})}
            for o in self.ships if o.name in near and o is not s]}

    def sent_to(self, s, o):
        """What ship o tells ship s (shipintent.py): her track and what she is doing, for the radar."""
        if not (self.shares(s) and self.shares(o)):
            return {}
        track = self.told(o)[0]
        return {**({"track": shipintent.to_carla(track)} if track is not None else {}),
                "says": shipintent.says(self.voyage_of(o))}

    def speed_kmh(self, part):
        s = getattr(part, "ship", None)
        return 3.6 * s.ship.speed_over_ground if s is not None else None

    # -- logs -----------------------------------------------------------------------------------------------------
    def kind_of(self, s):
        return "ship" if isinstance(s, PilotShip) else super().kind_of(s)

    def log_frame(self, logger, t, frame):
        """Besides ShipWorld's: ship_bridge.csv, the orders and the ship every tick; ship_cpa.csv, every other ship
        every log_every_s."""
        super().log_frame(logger, t, frame)
        for r in self.riders:
            self._log_rider(r, t, frame)
        if self.bridge_f is None:
            return
        every = self.ticks % self.log_every == 0
        kn = 1.0 / sm.KNOT

        def num(v, d=1):
            return "" if v is None else f"{v:.{d}f}"
        for s in self.pilots:
            sh = s.ship
            x, y, _ = s.pose()
            lat, lon = self.geo.to_latlon(x, y)
            near = min(s.others, key=lambda o: o["range_m"]) if s.others else {}
            cpa = s.cpa() or {}
            self.bridge_w.writerow([
                f"{t:.3f}", frame, s.role, s.hull.name, f"{x:.3f}", f"{y:.3f}", f"{s.z:.2f}", f"{lat:.7f}",
                f"{lon:.7f}", f"{math.degrees(sh.psi) % 360:.3f}", f"{60 * math.degrees(sh.r):.3f}",
                f"{sh.speed * kn:.3f}", f"{sh.u * kn:.3f}", f"{sh.vm * kn:.3f}", f"{sh.speed_over_ground * kn:.3f}",
                f"{math.degrees(sh.course) % 360:.2f}",
                f"{math.degrees(math.atan2(-sh.vm, sh.u)) if sh.speed > 0.01 else 0.0:.2f}", int(s.pilot is not None),
                f"{math.degrees(s.pilot.heading) % 360:.2f}" if s.pilot else "", f"{math.degrees(sh.rudder_cmd):.2f}",
                f"{math.degrees(sh.delta):.2f}", order_name(s.telegraph), s.telegraph, f"{60 * sh.n_cmd:.2f}",
                f"{60 * sh.n:.2f}", s.view, num(s.shore_m), int(s.aground), near.get("ship", ""),
                num(near.get("range_m")), num(near.get("gap_m")), cpa.get("ship", ""), num(cpa.get("cpa_m")),
                num(cpa.get("tcpa_s"))])
            if every:
                for o in s.others:
                    self.cpa_w.writerow([f"{t:.3f}", frame, s.role, o["ship"]] + [num(o[c]) for c in CPA_COLUMNS[4:]])

    def _log_rider(self, r, t, frame):
        sh = r.on.ship
        at = self.camera_transform(r)
        others = [(math.hypot(o.ship.x - sh.x, o.ship.y - sh.y), o.name) for o in self._under_way() if o is not r.on]
        near = min(others, default=("", ""))
        self.rider_w.writerow([
            f"{t:.3f}", frame, r.role, r.on.name, r.view, f"{at.location.x:.2f}", f"{at.location.y:.2f}",
            f"{at.location.z:.2f}", f"{r.look:.1f}", f"{(at.rotation.yaw + 90.0) % 360:.1f}",
            f"{math.degrees(sh.psi) % 360:.2f}", f"{60 * math.degrees(sh.r):.2f}",
            f"{sh.speed_over_ground / sm.KNOT:.2f}", near[1], f"{near[0]:.1f}" if near[1] else ""])

    def summary(self):
        out = super().summary()
        if self.riders:
            out["passengers"] = {r.role: {"ship": r.on.name, "view": r.view} for r in self.riders}
        out["participants"] = {
            s.role: {"hull": s.hull.name, "look": s.mode, "sailed_m": round(s.sailed_m, 1), **s.counts,
                         "least_gap": {k: {"m": round(g, 1), "t": round(at, 1)}
                                       for k, (g, at) in sorted(s.nearest_gap.items())}} for s in self.pilots}
        return out

    def close(self):
        if self.bridge_f is not None:
            self.bridge_f.close()
            self.cpa_f.close()
            self.bridge_f = None
        if getattr(self, "rider_f", None) is not None:
            self.rider_f.close()
            self.rider_f = None
        super().close()


def window_displays(displays, kind, window):
    """A helmsman's displays on the host: at a window the conning panel and the radar unless the trial says otherwise
    (`cluster: false`, `radar: false`); without one only what it asks for."""
    out = dict(displays or {})
    if window and kind == "ship":
        for k in ("cluster", "radar"):
            out[k] = True if out.get(k) is None else out[k]
    return out


class ShipView(DroneView):
    """The camera of a participant on a ship at the host (moved by BridgeWorld every tick), in a pygame window or saved
    every frames_every_s. Over the picture what their station would draw (stationux.StationUX): the conning panel, the
    radar, messages and the ships' lights; at a window also the sound, when the trial has it."""
    label = "ship"

    def __init__(self, ship_world, pilot, window=True, trial=None, **kw):
        from . import stationux
        self.ux, self.images, self.warn, self.snap = None, [], None, False
        part, tc = pilot.part, ship_world.tc
        fov = part.cfg.get("fov") or (cockpit.hfov_for(part.cfg["screens"]) if part.cfg.get("screens") else 84)
        self.fov = float(fov)
        super().__init__(ship_world, pilot, window=window, fov=self.fov, **kw)
        base = Path(tc["_path"]).parent if tc.get("_path") else None
        merged = config._merge(tc.get("displays") or {}, part.cfg.get("displays") or {})
        welcome = {"kind": part.kind, **stationux.welcome_extras(
            {**tc, "displays": window_displays(merged, part.kind, window)}, {**part.cfg, "displays": None}, part.kind, base,
            ship_world.log)}
        if not window:                           # the trial's own recording is soundrec.HostAudio's
            welcome.pop("sound", None)
        welcome.pop("haptics", None)
        self.ux = stationux.StationUX(welcome, part.role, Path(ship_world.out) / f"host_{part.role}", self.out_size,
                                      headless=not window, log=ship_world.log)
        self.ux.start(ship_world.world, part.actor, self.camera, trial)
        self.ux.on_message(ship_world.chart())
        self.n = 0
        auto = takeover.spec(part.cfg.get("automation"), part.kind) if part.kind == "ship" else None
        if auto:                                 # the warning a station draws and sounds (takeover.py)
            self.warn = takeover.StationTakeOver(auto, lambda msg: None)

    def keys(self, events):
        """The window's keys that are the displays' (R: the radar, F3: the calibration tone)."""
        if self.window:
            self.ux.keys(events)

    def _on_image(self, image):
        """In the camera's thread: only kept; render() draws and saves."""
        if self.window:
            super()._on_image(image)
            self.at = image.transform
            return
        if not self.save_dir:
            return
        if self.keep_every:
            if self._kept is not None and image.timestamp - self._kept < self.keep_every - 1e-6 and not self.snap:
                return
            self.snap = False
            self._kept = image.timestamp
        self.images.append((image.frame, look.to_rgb(image).copy(), image.transform))

    @staticmethod
    def _cam(tf):
        return tf.location.x, tf.location.y, tf.location.z, tf.rotation.pitch, tf.rotation.yaw, tf.rotation.roll

    def _update(self):
        """The newest state for the displays: as often as a station gets it, every 5th tick."""
        w, t = self.drones, getattr(self.drones, "t", 0.0)
        if self.n % 5 == 0:
            self.ux.on_message(w.hud_message(self.pilot))
        self.n += 1
        self.ux.tick(w.world.get_snapshot() if self.ux.scape is not None else None, t,
                     tor=w.tors.get(self.pilot.role))
        tor = w.tors.get(self.pilot.role)
        if self.warn is not None and tor is not None:
            if tor.state == takeover.REQUESTED != self.warn.state:
                self.snap = True                 # a picture of the warning among the saved ones
            self.warn.on_message(tor.message())
            if self.window:
                self.warn.beep()

    def _draw(self, surface, cam):
        """What lies over the picture: the displays, and the take-over warning on top."""
        self.ux.draw(surface, self.fov, cam)
        if self.warn is not None:
            import pygame
            if not hasattr(self, "big"):
                pygame.font.init()
                self.big = pygame.font.SysFont("monospace", 56, bold=True)
                self.small = pygame.font.SysFont("monospace", 20, bold=True)
            self.warn.draw(surface, self.big, self.small, getattr(self.drones, "t", 0.0))

    def sound(self, event):
        """A whistle (the run loop hands them on)."""
        self.ux.on_message({"type": "sound_event", **event})

    def render(self, hud_lines=()):
        self._update()
        if not self.window:
            self._save()
            return
        if self.latest is None:
            return
        import pygame
        self.screen.blit(pygame.surfarray.make_surface(self.latest.swapaxes(0, 1)), (0, 0))
        self._draw(self.screen, self._cam(self.at))
        panel = self.ux.incar is not None and "cluster" in self.ux.incar.displays
        lines = ([] if panel else self.drones.hud(self.pilot)) + [x for x in [*hud_lines[1:2], *hud_lines[3:]] if x]
        for k, line in enumerate(lines):
            self.screen.blit(self.font.render(line, True, (255, 255, 255)), (16, 12 + 24 * k))
        pygame.display.flip()

    def _save(self):
        while self.images:
            frame, rgb, tf = self.images.pop(0)
            rgb = look.downscale(rgb, self.out_size)
            if self.ux.wants_frames() or self.warn is not None:
                import pygame
                surface = pygame.surfarray.make_surface(rgb.swapaxes(0, 1))
                self._draw(surface, self._cam(tf))
                rgb = pygame.surfarray.array3d(surface).swapaxes(0, 1)
            look.save_frame(rgb, Path(self.save_dir) / f"{self.label}_{self.pilot.role}_{frame:08d}.jpg", self.out_size)

    def destroy(self):
        try:
            self.camera.stop()
        except RuntimeError:
            pass
        if not self.window:
            self._save()
        if self.warn is not None:
            self.warn.on_message({"type": "takeover", "state": takeover.MANUAL})
            self.warn.beep()                     # silent
        self.ux.stop()
        super().destroy()


# -- config checks (validate.py) ---------------------------------------------------------------------------------

def check_config(tc, where, duration, error, warn, points):
    """Problems in a trial's participants of kind ship."""
    for p in tc.get("participants") or []:
        if not isinstance(p, dict) or p.get("kind") != "ship":
            continue
        w = f"{where} participant {p.get('role')}"
        if p.get("input") is not None and p["input"] not in PILOT_INPUTS:
            error(w, f"input {p['input']!r} is not one of {', '.join(sorted(PILOT_INPUTS - {'autopilot'}))}")
        if p.get("view") not in (None, "vr", *VIEWS):
            error(w, f"view {p['view']!r} is not one of {', '.join(VIEWS)}")
        if p.get("wing", "starboard") not in ("port", "starboard"):
            error(w, f"wing {p['wing']!r} is not port or starboard")
        if not p.get("automation") and not (isinstance(p.get("spawn"), dict) and "lat" in p["spawn"]
                                            and "lon" in p["spawn"]):
            error(w, "a ship needs spawn: {lat, lon, heading} on the water")
        hull = None
        try:
            if smallcraft.mine(p.get("hull")) and smallcraft.check_hull(p["hull"], f"{w} hull", error) is None:
                continue
            hull = hull_of({"hull": p.get("hull", "feeder"), "id": p.get("role")})
        except (TypeError, ValueError) as err:
            error(f"{w} hull", str(err))
        if smallcraft.is_craft(hull):
            smallcraft.check_pilot(p, hull, w, error)
            hull = None
        kn = p.get("speed_kn", 0.0)
        if isinstance(kn, bool) or not isinstance(kn, (int, float)) or kn < 0:
            error(f"{w} speed_kn", "must be 0 or more (she starts ahead or stopped)")
        depth = p.get("water_depth_m")
        if depth is not None and hull is not None:
            try:
                sm.shallow_hull(hull, float(depth))
                if hull.cb > 0.85:
                    warn(f"{w} water_depth_m", f"the shallow-water method is for block coefficients up to 0.85; "
                                               f"{hull.name} has {hull.cb:.2f}")
            except (TypeError, ValueError) as err:
                error(f"{w} water_depth_m", str(err))
        shares = p.get("telegraph")
        if shares is not None and not (
                isinstance(shares, (list, tuple)) and len(shares) == MAX_STEP
                and all(isinstance(v, (int, float)) and 0 < v <= 1 for v in shares) and list(shares) == sorted(shares)):
            error(f"{w} telegraph", f"needs {MAX_STEP} rising shares of full revolutions (dead slow, slow, half, "
                                    f"full), such as {list(SHARES)}")
        bot = p.get("bot")
        if not isinstance(bot, dict):
            if p.get("input") == "bot":
                warn(f"{w} bot", "input bot without a bot: she holds her heading and revolutions")
            continue
        for k in sorted(set(bot) - BOT_KEYS):
            error(f"{w} bot", f"unknown key {k!r} for a ship ({', '.join(sorted(BOT_KEYS))})")
        path = bot.get("path")
        if path:
            if not isinstance(path, list) or not all(isinstance(q, (list, tuple)) and len(q) == 2 for q in path):
                error(f"{w} bot path", "needs [lat, lon] points")
            else:
                points(f"{w} bot path", path, "any")
        if bot.get("from_takeover") and not p.get("automation"):
            error(f"{w} bot from_takeover", "is for a ship with automation")
        for key in ("engine", "rudder"):
            for row in bot.get(key) or []:
                try:
                    at, what = row
                    at = float(at)
                    if key == "engine":
                        order_index(what)
                    elif what != "auto" and abs(float(what)) > (hull.rudder_max_deg if hull else 35.0):
                        raise ValueError(f"{what} deg is beyond the rudder's limit")
                except (TypeError, ValueError) as err:
                    error(f"{w} bot {key}", f"{row!r}: {err}")
                    continue
                if duration and at >= duration:
                    warn(f"{w} bot {key}", f"an order at {at:g} s, after the trial's end")


def check_automation(a, tk, where, error, points):
    """Problems in a ship's `automation` beyond the car's checks (validate.py); tk: its takeover over the defaults."""
    kn = a.get("speed_kn")
    if kn is not None and (isinstance(kn, bool) or not isinstance(kn, (int, float)) or kn <= 0):
        error(f"{where} speed_kn", "must be above 0")
    colregs.check(a.get("colregs"), f"{where} colregs", error)
    shiproute.check_triggers(a.get("triggers") or [], where, error, points, takeover=True)
    try:
        if order_index(tk["stop_order"]) >= 0:
            error(f"{where} takeover stop_order", "must be astern")
    except (TypeError, ValueError) as err:
        error(f"{where} takeover stop_order", str(err))
    if tk.get("explain", "none") not in ("none", "situation", "rule"):
        error(f"{where} takeover explain", f"{tk['explain']!r} is not none, situation or rule")
    lim = tk.get("rudder_threshold_deg")
    if isinstance(lim, bool) or not isinstance(lim, (int, float)) or not 0 < lim < 5:
        error(f"{where} takeover rudder_threshold_deg", "must be above 0 and below 5 (one key press orders 5 deg)")
