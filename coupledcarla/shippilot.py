"""A participant who steers a ship from her bridge (kind `ship`), among the AI ships of ships.py. The host steps the
ship with the same MMG model (shipmodel.py, there with stopping and astern: Ship.all_quadrants, an approximation) and
moves her actors and the participant's camera every tick; the station or the host's window only sends orders
(shipinput.py) and shows the picture with a conning display.

    participants:
    - {role: helm, kind: ship, hull: feeder, spawn: {lat: 51.97, lon: 4.12, heading: 300}, speed_kn: 8,
       input: keyboard, view: bridge}

Watched every tick: the range, the closest point of approach (CPA) and the hull-to-hull gap to every other ship, and
the distance from her outline to the shore and the quays (the water bodies of the map's scenery.json). Touching the
shore stops her (event ship_aground); touching another ship is logged (ship_contact) but moves neither.

Limits: the AI ships keep their routes and do not give way. The shore is the water's edge of the map: there is no
bathymetry, so a deep ship "grounds" only there. One depth for the whole map, if any (water_depth_m).
"""
import csv
import json
import math
import time
from pathlib import Path

import numpy as np

from . import shipmodel as sm
from .drones import DroneView
from .shipinput import MAX_STEP, SHARES, STOP, VIEWS, BotHelm, Helm, order_index, order_name
from .ships import AIShip, ShipVisual, ShipWorld, available_mode, earth_from_carla, hull_of, route_points, shape_parts, \
    spawn_visual

PILOT_KEYS = {"hull", "speed_kn", "telegraph", "water_depth_m", "wing", "axes", "buttons", "joystick", "deadband"}
PILOT_INPUTS = {"keyboard", "gamepad", "bot", "autopilot"}
BOT_KEYS = {"path", "engine", "rudder", "start_s"}
EYE_M = 1.8                      # the eye above the wheelhouse floor (a standing person and the floor's covering)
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


def closest_approach(p, v, q, w):
    """(CPA in m, time to it in s) of two ships at p and q sailing on at v and w; the time is 0 when they already draw
    apart (the CPA is then the range now)."""
    dx, dy, du, dv = q[0] - p[0], q[1] - p[1], w[0] - v[0], w[1] - v[1]
    s2 = du * du + dv * dv
    t = max(0.0, -(dx * du + dy * dv) / s2) if s2 > 1e-9 else 0.0
    return math.hypot(dx + du * t, dy + dv * t), t


class Shore:
    """The water a ship can be on: the bodies of scenery.json at her water level, their edges the shore and quays.
    Outside the map's box (box: ((x0, y0), (x1, y1)) in CARLA coordinates; None: no box) nothing is known, and an edge
    of the water there is where the map ends, not a shore."""

    def __init__(self, bodies, level, box=None):
        self.lo, self.hi = np.array(box if box is not None else ((-np.inf, -np.inf), (np.inf, np.inf)), dtype=float)
        self.bodies = []
        for b in bodies or []:
            rings = [r for r in b.get("rings") or [] if len(r) >= 3]
            if rings and abs(float(b.get("level", 0.0)) - level) < 1.0:
                self.bodies.append(np.vstack([edges(r) for r in rings]))
        self.known = bool(self.bodies)
        if self.known:
            segs = np.vstack(self.bodies)
            a, b = segs[:, :2], segs[:, 2:]
            cut = (((a < self.lo) & (b < self.lo)) | ((a > self.hi) & (b > self.hi))).any(axis=1)
            self.shore = segs[~cut]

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

    def distance(self, points):
        """From the nearest of the points to the shore (m); None when the map has none."""
        if not self.known or not len(self.shore):
            return None
        return float(distances(points, self.shore).min())


def bridge_eye(hull, mode="mesh"):
    """(forward, up, half breadth of the wings) of the eye on the bridge, in m from amidships on the waterline: just
    ahead of the wheelhouse's front window, as the meshes are solid. From tools/ship_mesh.py's superstructures (its
    formulas per hull); the `shapes` look: the front of its deckhouse, near the top."""
    L, fb, x_ap = hull.lpp, hull.freeboard, -0.512 * hull.lpp
    wing = 0.49 * hull.beam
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
    elif name == "TUG":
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
        full, astern = hull.revolutions_for(hull.service_speed_kn * sm.KNOT), sm.astern_revolutions(hull)
        self.steps = [astern * s for s in reversed(shares)] + [0.0] + [full * s for s in shares]
        # the telegraph stands at the step nearest to the revolutions she starts with
        self.telegraph = min(range(len(self.steps)), key=lambda k: abs(self.steps[k] - ship.n)) - STOP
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
        self.counts = {"aground": 0, "contacts": 0}

    def pose(self):
        """CARLA x, y, yaw."""
        return sm.to_carla(self.ship.x, self.ship.y, self.ship.psi)

    def map_pose(self):
        """x, y, yaw and speed over the ground (m/s), for the session page's map (livemap.py)."""
        return (*self.pose(), self.ship.speed_over_ground)

    def order(self, helm):
        """New standing orders: the events for the log."""
        out, sh = [], self.ship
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
            elif e == "quit":
                self.quit = True
        if self.pilot is None and abs(helm.rudder_deg - self.helm.rudder_deg) >= 0.5 and not self.part.station \
                and isinstance(self.input, BotHelm):
            out.append(("ship_rudder", f"{helm.rudder_deg:+.0f}"))
        self.helm = helm
        helm.events = []
        return out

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

    def prepare(self):
        """The environment, the water level and the shore: needed before the first participant's ship is placed."""
        if self.env is None:
            super().prepare()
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
            pts = ([[sp["lat"], sp["lon"]]] if "lat" in sp else []) + list((p.get("bot") or {}).get("path") or [])
            out += [(e, -n) for n, e in route_points(self.geo, pts)]
        return out

    def start(self):
        super().start()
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
        return any(s.quit for s in self.pilots)

    def add_pilot(self, part):
        """The participant's ship at her spawn point; returns her actor."""
        self.prepare()
        cfg = part.cfg
        hull = hull_of({"hull": cfg.get("hull", "feeder"), "id": part.role})
        if cfg.get("water_depth_m"):
            hull = sm.shallow_hull(hull, float(cfg["water_depth_m"]))
        sp = cfg["spawn"]
        n, e = earth_from_carla(*self.geo.to_carla(sp["lat"], sp["lon"]))
        ship = sm.Ship.at_speed(hull, float(cfg.get("speed_kn", 0.0)), x=n, y=e,
                                psi=math.radians(float(sp.get("heading", 0.0))), env=self.env, wave_every_s=1.0,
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

    def _bot_helm(self, cfg):
        bot = cfg.get("bot") or {}
        return BotHelm(route_points(self.geo, bot.get("path") or []), bot.get("engine"), bot.get("rudder"),
                       bot.get("start_s", 0.0))

    def local_input(self, s, window):
        """A keyboard or gamepad at the host's window, or without one (--headless) her bot."""
        if s.input is not None:
            return
        cfg = s.part.cfg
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
        s = next((s for s in self.pilots if s.role == msg.get("role")), None)
        if s is None:
            return True
        if kind == "ship_camera":
            s.camera_id = msg.get("camera_id")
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
        self.events += [(name, self._aid(s), f"{s.role} {detail}") for name, detail in s.order(helm)]

    def _command(self, s, t, dt, events):
        """This tick's orders, before the model's step."""
        if isinstance(s.input, BotHelm):
            bot, had = s.input, s.pilot
            if t >= bot.start_s:
                self._ordered(s, bot.orders(t))
                if s.pilot is None and had is not None:
                    bot.path = bot.path[had.index:]          # by hand for a while: the rest of the way afterwards
                elif s.pilot is not None and had is None and bot.path:
                    s.pilot.waypoints, s.pilot.reach_m = bot.path, 0.5 * s.hull.lpp
        elif s.input is not None:
            self._ordered(s, s.input.poll(events))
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
                if between <= 0.0:
                    touching.add(o.name)
            s.others.append({"ship": o.name, "range_m": dist, "bearing_deg": bearing,
                             "relative_bearing_deg": math.degrees(sm.wrap(math.radians(bearing) - sh.psi)),
                             "gap_m": between, "cpa_m": cpa, "tcpa_s": tcpa})
        for name in sorted(touching - s.touching):
            s.counts["contacts"] += 1
            self.events.append(("ship_contact", self._aid(s), f"{s.role} with {name} at "
                                                              f"{sh.speed_over_ground / sm.KNOT:.1f} kn"))
        s.touching = touching
        if sh.t - s.shore_t >= 0.5:
            s.shore_m, s.shore_t = self.shore.distance(mine), sh.t

    def _ring(self, hull):
        rings = self.__dict__.setdefault("_rings", {})
        if hull.name not in rings:
            rings[hull.name] = outline(hull)
        return rings[hull.name]

    def _advance(self, s, t, dt, events):
        if not isinstance(s, PilotShip):
            return super()._advance(s, t, dt, events)
        self._command(s, t, dt, events)
        x0, y0 = s.ship.x, s.ship.y
        self._sail(s, dt)
        s.sailed_m += math.hypot(s.ship.x - x0, s.ship.y - y0)

    def step(self, t, dt, events=()):
        super().step(t, dt, events)
        t0 = time.perf_counter()
        for s in self.pilots:
            self._watch(s, t)
        if self.queue is not None:
            self._cameras(dt)
        self.cost += time.perf_counter() - t0

    # -- the picture and the stations -----------------------------------------------------------------------------
    def camera_transform(self, s, dt=0.0):
        """The bridge: just ahead of the wheelhouse's windows; the wing: at its outer end, looking a little down along
        the side; chase: behind and above. The look turns the first two."""
        carla = self.carla
        x, y, yaw = s.pose()
        fwd, up, wing = s.eye
        side, look, pitch = 0.0, s.look, -2.0
        L = s.hull.lpp
        if s.view == "chase":
            fwd, up, look, pitch = -1.1 * L, 0.35 * L + 10.0, 0.0, -15.0
        elif s.view == "bridge_wing":
            fwd, side, pitch = fwd - 2.0, s.wing * (wing + 0.6), -8.0
        c, sn = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        return carla.Transform(carla.Location(x=x + fwd * c - side * sn, y=y + fwd * sn + side * c, z=s.z + up),
                               carla.Rotation(pitch=pitch, yaw=yaw + look))

    def _cameras(self, dt):
        for s in self.pilots:
            cam = s.camera_id if s.part.station else (self.view.camera.id if self.view is not None and
                                                      self.view.pilot is s and self.view.camera else None)
            if cam is not None:
                self.queue(self.carla.command.ApplyTransform(cam, self.camera_transform(s, dt)))

    def hud(self, s):
        return s.conning()

    def broadcast(self, control, ticks):
        """Every 5th tick: the conning display to each participant's station (`ears`: where they stand)."""
        if control is None or ticks % 5:
            return
        for s in self.pilots:
            if s.part.station:
                at = self.camera_transform(s).location
                control.send(s.role, {"type": "ship_hud", "lines": self.hud(s), "ears": [at.x, at.y, at.z],
                                      "telegraph": s.telegraph, "max_rudder": s.hull.rudder_max_deg})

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

    def summary(self):
        out = super().summary()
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
        super().close()


class ShipView(DroneView):
    """A host-local helmsman's camera (moved by ShipWorld every tick) in a pygame window with the conning display, or
    saved every frames_every_s."""
    label = "ship"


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
        if not (isinstance(p.get("spawn"), dict) and "lat" in p["spawn"] and "lon" in p["spawn"]):
            error(w, "a ship needs spawn: {lat, lon, heading} on the water")
        hull = None
        try:
            hull = hull_of({"hull": p.get("hull", "feeder"), "id": p.get("role")})
        except (TypeError, ValueError) as err:
            error(f"{w} hull", str(err))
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
