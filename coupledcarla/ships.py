"""AI ships in a coupled-carla trial (the `ships` section), sailed by the MMG model of shipmodel.py and integrated on
the host, like the drones (drones.py): the host steps every ship each tick and sends its pose to CARLA in the tick's
batch (ApplyTransform), so the picture, the logs and the other actors all see the same state of the same tick.

First use: ships seen from the shore (docs/ships.md). A ship follows a route of (lat, lon) points with the model's
autopilot at an ordered speed; current, wind and waves come from `ships.environment` (wind "auto": the trial's real
weather, as for the drones). The water stays flat in CARLA: the waves act on the ship's course and speed only.

Looks (`ships.visual`):
- `mesh`: the hull from tools/ship_mesh.py (SM_CCShip_<Hull>, imported by tools/ue_ship_assets.py into
  /Game/CoupledCarla/Ships) as a static.prop.mesh with a mass (Movable), physics and collisions then switched off so
  ApplyTransform moves it. Its origin is amidships on the waterline.
- `shapes` (any server, e.g. CARLA 0.9.16): the hull as a row of boxes from /Engine/BasicShapes (only uniform scale
  is possible, so the boxes are a beam wide and reach below the water), the deckhouse as a box and the funnel as a
  cylinder, moved as one.
- `auto`: mesh if the server has it, else shapes. `none`: no actors (logs only).

Replay (`track` instead of `route`): a real ship's recorded AIS track, [[t_s, lat, lon, heading_deg, sog_kn], ...]
with t_s in trial time, played as it happened (TrackPlayer: positions interpolated between the fixes, the heading
from AIS or else from the motion), no model; tools/ais_tracks.py writes such entries from the AIS recording. The ship
appears at its first fix and at its last does what `at_end` says (stop: stays; remove: goes).
"""
import csv
import json
import math
import time
from pathlib import Path

from . import colregs, ferry, shipcontact, shipintent, shiprescue, shiproute, smallcraft
from . import shipmodel as sm

MESH_PATH = "/Game/CoupledCarla/Ships/SM_CCShip_{0}.SM_CCShip_{0}"
CUBE = "/Engine/BasicShapes/Cube.Cube"
CYLINDER = "/Engine/BasicShapes/Cylinder.Cylinder"
SHIP_KEYS = {"id", "hull", "route", "speed_kn", "start_s", "advance_s", "at_end", "track", "mmsi", "name", "triggers",
             "colregs", "intent", "timetable", "mission", "make_way", "lies"}
ENV_KEYS = {"current_mps", "current_to_deg", "wind_mps", "wind_from_deg", "wave_hs", "wave_tp", "wave_from_deg",
            "gusts", "gust_seed", "gust_ti"}
AT_END = {"stop", "loop", "remove"}
LIES = {"anchored", "moored"}      # `lies: {at: [lat, lon], heading_deg, how}`: she stays there all trial
ESTIMATE_KEYS = {"name", "lpp", "beam", "draught", "cb", "service_speed_kn", "d_prop", "a_rudder", "h_rudder", "x_g",
                 "depth"}
ESTIMATE_NEEDS = {"lpp", "beam", "draught", "cb", "service_speed_kn", "d_prop", "a_rudder"}


def hull_of(spec):
    """A fleet entry's hull: a preset's name (shipmodel.PRESETS), or {estimate: {lpp, beam, draught, cb,
    service_speed_kn, d_prop, a_rudder, [h_rudder, x_g, depth, name]}}: estimated from its particulars
    (shipmodel.estimate_hull), e.g. a ship whose MMG coefficients are not published. Small craft: smallcraft.py."""
    h = spec.get("hull", "kvlcc2")
    if smallcraft.mine(h):
        return smallcraft.make(h, spec.get("id"))
    if isinstance(h, dict):
        est = dict(h.get("estimate") or {})
        name = str(est.pop("name", None) or spec.get("id") or "estimated")
        return sm.estimate_hull(name, **{k: float(v) for k, v in est.items()})
    return sm.preset(h)
LOG_COLUMNS = ["timestamp", "frame", "ship", "hull", "pos_x", "pos_y", "pos_z", "lat", "lon", "heading_deg",
               "speed_kn", "sog_kn", "cog_deg", "drift_deg", "yaw_rate_dps", "rudder_deg", "revolutions_rpm",
               "air_u_kn", "air_v_kn", "wave_fx_kN", "wave_fy_kN", "waypoint", "state", "actor_id"]


# -- frames ------------------------------------------------------------------------------------------------------

def earth_from_carla(x, y):
    """CARLA (x east, y south) -> the model's earth frame (x north, y east), same origin."""
    return -float(y), float(x)


def route_points(geo, route):
    """[[lat, lon], ...] -> [(north, east), ...] in the model's earth frame (metres from CARLA's origin)."""
    out = []
    for p in route:
        x, y = geo.to_carla(float(p[0]), float(p[1]))
        out.append(earth_from_carla(x, y))
    return out


def point_in_ring(x, y, ring):
    """Whether (x, y) is inside the closed ring [[x, y], ...] (even-odd)."""
    inside = False
    j = len(ring) - 1
    for i in range(len(ring)):
        xi, yi = ring[i]
        xj, yj = ring[j]
        if (yi > y) != (yj > y) and x < (xj - xi) * (y - yi) / (yj - yi) + xi:
            inside = not inside
        j = i
    return inside


# -- looks -------------------------------------------------------------------------------------------------------

def shape_parts(hull):
    """The `shapes` look: (mesh path, uniform scale in m, dx forward, dy starboard, dz up) per part, from amidships on
    the waterline. Boxes a beam wide along the hull (their tops at the deck), a deckhouse over the stern and a funnel
    behind it."""
    if smallcraft.is_craft(hull):
        return hull.shapes()
    L, B, fb = hull.lpp, hull.beam, hull.freeboard
    n = max(2, math.ceil(L / B))
    span = L - B
    parts = [(CUBE, B, -span / 2 + k * span / (n - 1), 0.0, fb - B / 2) for k in range(n)]
    house = min(0.45 * B, 0.09 * L)                       # deckhouse: a cube, about 4 decks high on a VLCC
    hx = -L / 2 + 0.06 * L + house / 2
    parts.append((CUBE, house, hx, 0.0, fb + house / 2))
    funnel = 0.4 * house
    parts.append((CYLINDER, funnel, hx - house / 2 - funnel / 2, 0.0, fb + house + funnel / 2 - 0.3 * funnel))
    return parts


class ShipVisual:
    """The actors that show one ship and their per-tick transforms."""

    def __init__(self, mode, actors, parts=None):
        self.mode, self.actors, self.parts = mode, actors, parts or []

    @property
    def actor(self):
        return self.actors[0] if self.actors else None

    def commands(self, carla, x, y, z, yaw_deg):
        out = []
        if not self.actors:
            return out
        rot = carla.Rotation(yaw=yaw_deg)
        if self.mode == "shapes":
            cy, sy = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
            for actor, (_, _, dx, dy, dz) in zip(self.actors, self.parts):
                out.append(carla.command.ApplyTransform(actor.id, carla.Transform(
                    carla.Location(x=x + dx * cy - dy * sy, y=y + dx * sy + dy * cy, z=z + dz), rot)))
            return out
        out.append(carla.command.ApplyTransform(self.actors[0].id, carla.Transform(carla.Location(x=x, y=y, z=z), rot)))
        return out

    def destroy(self, carla, client):
        ids = [a.id for a in self.actors]
        if ids and client is not None:
            try:
                client.apply_batch_sync([carla.command.DestroyActor(i) for i in ids], False)
            except RuntimeError:
                pass
        self.actors = []


def _mesh_exists(world, path):
    """Spawns the mesh once far below; an actor without a cooked mesh has no extent."""
    import carla
    try:
        bp = world.get_blueprint_library().find("static.prop.mesh")
        bp.set_attribute("mesh_path", path)
    except (IndexError, RuntimeError):
        return False
    a = world.try_spawn_actor(bp, carla.Transform(carla.Location(z=-2000.0)))
    if a is None:
        return False
    try:
        e = a.bounding_box.extent
        return e.x > 0.01 or e.y > 0.01
    finally:
        a.destroy()


def available_mode(world, wanted, hull_name, log=print):
    if wanted in ("none", None, False):
        return "none"
    if wanted in ("auto", "mesh"):
        if _mesh_exists(world, MESH_PATH.format(hull_name)):
            return "mesh"
        if wanted == "mesh":
            log(f"ships: no SM_CCShip_{hull_name} on this server (tools/ship_mesh.py, tools/ue_ship_assets.py and "
                "the content pack); using shapes")
    try:
        world.get_blueprint_library().find("static.prop.mesh")
    except (IndexError, RuntimeError):
        return "none"
    return "shapes"


def spawn_visual(world, mode, hull, at, yaw_deg, role, log=print):
    import carla
    lib = world.get_blueprint_library()
    x, y, z = at

    def kinematic(actor):
        actor.set_simulate_physics(False)
        actor.set_collisions(False)
        return actor
    try:
        if mode == "mesh":
            bp = lib.find("static.prop.mesh")
            bp.set_attribute("mesh_path", MESH_PATH.format(hull.name))
            bp.set_attribute("mass", "1.0")
            if bp.has_attribute("role_name"):
                bp.set_attribute("role_name", role)
            return ShipVisual(mode, [kinematic(world.spawn_actor(
                bp, carla.Transform(carla.Location(x=x, y=y, z=z), carla.Rotation(yaw=yaw_deg))))])
        if mode == "shapes":
            parts, actors = shape_parts(hull), []
            cy, sy = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
            for mesh, scale, dx, dy, dz in parts:
                bp = lib.find("static.prop.mesh")
                bp.set_attribute("mesh_path", mesh)
                bp.set_attribute("scale", f"{scale:.3f}")
                bp.set_attribute("mass", "1.0")
                actors.append(kinematic(world.spawn_actor(bp, carla.Transform(
                    carla.Location(x=x + dx * cy - dy * sy, y=y + dx * sy + dy * cy, z=z + dz),
                    carla.Rotation(yaw=yaw_deg)))))
            return ShipVisual(mode, actors, parts)
    except (RuntimeError, IndexError) as err:
        log(f"ships: {mode} look for {role} failed ({err}); no actor")
    return ShipVisual("none", [])


# -- the ships ---------------------------------------------------------------------------------------------------

class _TrackPilot:
    """What the run loop reads of an autopilot: done once the track has ended; index of the next fix."""

    def __init__(self):
        self.done, self.index = False, 0


class TrackPlayer:
    """A recorded track played back in the model's earth frame (x north, y east, metres), with the attributes of a
    shipmodel.Ship that ShipWorld reads (pose, speeds, course, the controls at rest). fixes: [(t, north, east,
    heading rad or None, sog m/s or None), ...] sorted by t; the player's clock starts at the first fix."""

    def __init__(self, fixes):
        if len(fixes) < 2:
            raise ValueError("a track needs at least two fixes")
        self.fixes = fixes
        self.t = fixes[0][0]
        self.x, self.y = fixes[0][1], fixes[0][2]
        self.psi = self._heading(0, 0.0)
        self.vn = self.ve = 0.0
        self.u = self.vm = self.r = self.delta = self.n = self.rudder_cmd = 0.0
        self.wave_force = (0.0, 0.0, 0.0)
        self.autopilot = _TrackPilot()
        self._k = 0

    def _course(self, k):
        (t0, n0, e0, *_), (t1, n1, e1, *_) = self.fixes[k], self.fixes[k + 1]
        return math.atan2(e1 - e0, n1 - n0) if math.hypot(e1 - e0, n1 - n0) > 0.5 else None

    def _heading(self, k, f):
        h0, h1 = self.fixes[k][3], self.fixes[min(k + 1, len(self.fixes) - 1)][3]
        if h0 is None or h1 is None:
            c = self._course(min(k, len(self.fixes) - 2))
            return c if c is not None else getattr(self, "psi", 0.0)
        d = (h1 - h0 + math.pi) % (2 * math.pi) - math.pi          # the short way round
        return h0 + f * d

    def step(self, dt):
        self.t += dt
        fx = self.fixes
        while self._k < len(fx) - 2 and self.t >= fx[self._k + 1][0]:
            self._k += 1
        k = self._k
        (t0, n0, e0, *_), (t1, n1, e1, *_) = fx[k], fx[k + 1]
        if self.t >= fx[-1][0]:
            self.autopilot.done = True
            f, (n, e) = 1.0, (fx[-1][1], fx[-1][2])
        else:
            f = min(1.0, max(0.0, (self.t - t0) / max(t1 - t0, 1e-6)))
            n, e = n0 + f * (n1 - n0), e0 + f * (e1 - e0)
        if dt > 0:
            self.vn, self.ve = (n - self.x) / dt, (e - self.y) / dt
        self.x, self.y = n, e
        self.psi = self._heading(k, f)
        self.autopilot.index = k + 1
        c, s = math.cos(self.psi), math.sin(self.psi)
        self.u, self.vm = self.vn * c + self.ve * s, -self.vn * s + self.ve * c

    def velocity_ne(self):
        return self.vn, self.ve

    @property
    def speed(self):
        return math.hypot(self.u, self.vm)

    @property
    def speed_over_ground(self):
        return math.hypot(self.vn, self.ve)

    @property
    def course(self):
        return math.atan2(self.ve, self.vn) if self.speed_over_ground > 0.05 else self.psi

    def order_speed(self, kn):          # a replayed ship cannot be ordered: it does what it did
        pass


class LyingShip(TrackPlayer):
    """A ship at anchor or alongside: her pose never changes (no swinging on her cable: a trial is minutes long)."""

    def __init__(self, north, east, psi):
        super().__init__([(0.0, north, east, psi, 0.0), (1.0, north, east, psi, 0.0)])

    def step(self, dt):
        self.t += dt


def has_ships(tc):
    """Whether a trial sails ships: a `fleet`, a `fleet_file` or a participant's (run.py starts ShipWorld on this)."""
    cfg = tc.get("ships") or {}
    return bool(cfg.get("fleet") or cfg.get("fleet_file")) or \
        any(isinstance(p, dict) and p.get("kind") in ("ship", "ship_passenger") for p in tc.get("participants") or [])


def fleet_of(cfg):
    """The trial's ships: `fleet` plus the `ships.fleet` of `fleet_file` (a YAML file, relative to the current folder,
    e.g. tools/ais_tracks.py's replay of the AIS recording, which stays out of git)."""
    fleet = list(cfg.get("fleet") or [])
    path = cfg.get("fleet_file")
    if path:
        import yaml
        doc = yaml.safe_load(Path(path).expanduser().read_text()) or {}
        fleet += list(((doc.get("ships") or {}).get("fleet")) or doc.get("fleet") or [])
    return fleet


def ferry_points(spec):
    """The berths of a ship with a timetable, as [lat, lon]."""
    return [b["at"] for b in (spec.get("timetable") or {}).get("berths") or [] if b.get("at")]


def track_fixes(geo, track):
    """[[t_s, lat, lon, heading_deg, sog_kn], ...] -> TrackPlayer fixes in the model's earth frame."""
    out = []
    for row in sorted(track, key=lambda r: float(r[0])):
        t, lat, lon = float(row[0]), float(row[1]), float(row[2])
        hdg = row[3] if len(row) > 3 else None
        sog = row[4] if len(row) > 4 else None
        x, y = geo.to_carla(lat, lon)
        n, e = earth_from_carla(x, y)
        out.append((t, n, e, None if hdg is None or not 0 <= float(hdg) < 360 else math.radians(float(hdg)),
                    None if sog is None else float(sog) * sm.KNOT))
    return out


class AIShip:
    def __init__(self, spec, hull, route, ship, z):
        self.spec, self.hull, self.route, self.ship, self.z = spec, hull, route, ship, z
        self.name = str(spec.get("id") or hull.name.lower())
        self.start_s = float(spec.get("start_s", 0.0))
        self.at_end = spec.get("at_end", "stop")
        self.speed_kn = float(spec.get("speed_kn") or hull.service_speed_kn)
        self.visual = None
        self.voyage = None              # shiproute.Voyage: with triggers, colregs, a mission or make_way
        self.ferry = None               # ferry.Ferry: with a timetable
        self.way = None                 # shiprescue.MakeWay: gives rescue craft room
        self.lies = (spec.get("lies") or {}).get("how", "anchored") if spec.get("lies") else None
        self.state = "waiting"          # waiting | sailing | stopping | removed; anchored or moored (lies)
        self.sailed_m = 0.0


class ShipWorld:
    """AI ships of the trial's `ships.fleet`: the model stepping them, their looks and logs. The run loop calls
    start() after the first tick, step() every tick before the CARLA tick and log_frame() after the frame's logging."""

    def __init__(self, world, client, geo, tc, mdir, out, log=print):
        import carla
        self.carla, self.world, self.client, self.geo, self.tc = carla, world, client, geo, tc
        self.cfg = tc.get("ships") or {}
        self.mdir, self.out, self.log = Path(mdir), Path(out), log
        self.ships = []
        self.queue = None
        self.events = []
        self.sound_events = []          # whistles, for the stations' soundscapes (the runner drains them)
        self.env = None                 # with the water level: prepare()
        self.level = 0.0
        self.modes = {}
        self.log_f = None
        self.extras, self.debug = None, None     # smallcraft.Extras; the debug drawer (run.py) for its lines
        self.log_every = max(1, round(float(self.cfg.get("log_every_s", 0.5)) / tc["simulation"]["step"]))
        self.ticks, self.cost = 0, 0.0
        self.intent, self._told = shipintent.settings(self.cfg.get("intent")), {}

    # -- set-up -----------------------------------------------------------------------------------------------
    def environment(self):
        e = dict(self.cfg.get("environment") or {})
        wind, wind_from = e.get("wind_mps", "auto"), e.get("wind_from_deg", 270.0)
        if not isinstance(wind, (int, float)):
            wind, wind_from = self._weather_wind(wind_from)
        return sm.Environment(current_mps=float(e.get("current_mps", 0.0)),
                              current_to_deg=float(e.get("current_to_deg", 0.0)),
                              wind_mps=float(wind), wind_from_deg=float(wind_from),
                              wave_hs=float(e.get("wave_hs", 0.0)), wave_tp=float(e.get("wave_tp", 0.0)),
                              wave_from_deg=float(e.get("wave_from_deg", wind_from)),
                              gusts=bool(e.get("gusts", False)), gust_seed=int(e.get("gust_seed", 0)),
                              gust_ti=None if e.get("gust_ti") is None else float(e["gust_ti"]))

    def _weather_wind(self, wind_from):
        """Open-Meteo's wind of the trial (weather.json, weather real), else CARLA's wind_intensity / 10."""
        try:
            rec = json.loads((self.out / "weather.json").read_text()).get("open_meteo") or {}
            if rec.get("wind_speed_10m") is not None:
                return float(rec["wind_speed_10m"]) / 3.6, float(rec.get("wind_direction_10m", wind_from))
        except (OSError, ValueError):
            pass
        try:
            return float(self.world.get_weather().wind_intensity) / 10.0, wind_from
        except (RuntimeError, AttributeError):
            return 0.0, wind_from

    def _probe(self, x, y):
        """What a ray from 500 m down to -200 m hits at CARLA (x, y): [(label, z), ...]."""
        carla = self.carla
        try:
            hits = self.world.cast_ray(carla.Location(x=x, y=y, z=500.0), carla.Location(x=x, y=y, z=-200.0)) or []
        except (RuntimeError, AttributeError):
            hits = []
        return [(str(h.label).split(".")[-1], h.location.z) for h in hits]

    def scenery_level(self, points):
        """The level of the scenery's water body (scenery.json "water", the flat water tiles' top) under the routes'
        points: the median over the points that lie in one, else None."""
        try:
            bodies = json.loads((self.mdir / "scenery.json").read_text()).get("water") or []
        except (OSError, ValueError):
            return None
        levels = []
        for x, y in points:
            for b in bodies:
                inside = sum(1 for ring in b.get("rings") or [] if len(ring) >= 3 and point_in_ring(x, y, ring))
                if inside % 2:
                    levels.append(float(b["level"]))
                    break
        return float(sorted(levels)[len(levels) // 2]) if levels else None

    def water_level(self, points):
        """One waterline height for the map (CARLA z): `ships.water_z` if set, else the level of the scenery's water
        under the routes (its flat tiles), else the median of the Water hits of rays there, else the median of the
        highest hits, else 0. One level for every ship: a single probe can hit a quay, a buoy or a bank (2026-11-27,
        Hoek van Holland: +1.32 and -0.45 m under two ships)."""
        z = self.cfg.get("water_z", "auto")
        if isinstance(z, (int, float)):
            return float(z)
        lv = self.scenery_level(points)
        if lv is not None:
            self.log(f"ships: water level {lv:.2f} m (the scenery's water under the routes)")
            return lv
        water, top, seen = [], [], {}
        for x, y in points:
            hits = self._probe(x, y)
            for label, hz in hits:
                seen[label] = seen.get(label, 0) + 1
            water += [hz for label, hz in hits if label == "Water"]
            if hits:
                top.append(max(hz for _, hz in hits))
        pick = water or top
        level = float(sorted(pick)[len(pick) // 2]) if pick else 0.0
        self.log(f"ships: water level {level:.2f} m from {len(water)} Water hits of {len(points)} points "
                 f"(labels hit: {', '.join(f'{k} {v}' for k, v in sorted(seen.items())) or 'none'})")
        return level

    def level_points(self):
        """CARLA (x, y) of the routes' points: where the water level is taken."""
        pts = []
        for spec in fleet_of(self.cfg):
            try:
                if spec.get("lies"):
                    pts += [(e, -n) for n, e in route_points(self.geo, [spec["lies"]["at"]])]
                    continue
                pts += [(e, -n) for n, e in route_points(self.geo, spec.get("route") or ferry_points(spec) or
                                                         [r[1:3] for r in (spec.get("track") or [])[::10]])]
            except (TypeError, ValueError, IndexError):
                pass
        return pts

    def prepare(self):
        """The environment and the water level (once)."""
        if self.env is None:
            self.env = self.environment()
            self.level = self.water_level(self.level_points())

    def start(self):
        t0 = time.time()
        self.prepare()
        for spec in fleet_of(self.cfg):
            try:
                self._add(spec)
            except Exception as err:  # noqa: BLE001 - one bad ship must not stop the trial
                self.log(f"ships: {spec.get('id', spec.get('hull'))} not sailed ({type(err).__name__}: {err})")
                self.events.append(("ship_failed", "", f"{spec.get('id', spec.get('hull'))}: {err}"))
        e = self.env
        self.log(f"ships: {len(self.ships)} ({', '.join(sorted(set(self.modes.values()))) or 'no look'}); wind "
                 f"{e.wind_mps:.1f} m/s from {e.wind_from_deg:.0f} deg, current {e.current_mps:.1f} m/s to "
                 f"{e.current_to_deg:.0f} deg, waves Hs {e.wave_hs:.1f} m Tp {e.wave_tp:.1f} s "
                 f"({time.time() - t0:.1f} s)")
        self.log_f = open(self.out / "ships.csv", "w", newline="")
        self.log_w = csv.writer(self.log_f, delimiter=";")
        self.log_w.writerow(LOG_COLUMNS)
        self.extras = smallcraft.extras(self)

    def _add(self, spec):
        hull = hull_of(spec)
        if spec.get("lies"):
            (n, e), = route_points(self.geo, [spec["lies"]["at"]])
            s = AIShip(spec, hull, [(n, e)], LyingShip(n, e, math.radians(float(spec["lies"].get("heading_deg", 0.0)))),
                       self.level)
            s.speed_kn = 0.0
            if hull.name not in self.modes:
                self.modes[hull.name] = available_mode(self.world, self.cfg.get("visual", "auto"), hull.name, self.log)
            self.ships.append(s)
            return
        if spec.get("track"):                     # a replayed AIS track: no model, no route
            player = TrackPlayer(track_fixes(self.geo, spec["track"]))
            s = AIShip({**spec, "start_s": player.fixes[0][0],
                        "speed_kn": (spec.get("speed_kn") or hull.service_speed_kn)},
                       hull, [(f[1], f[2]) for f in player.fixes], player, self.level)
            if hull.name not in self.modes:
                self.modes[hull.name] = available_mode(self.world, self.cfg.get("visual", "auto"), hull.name, self.log)
            self.ships.append(s)
            return
        fer = None
        if spec.get("timetable"):
            fer = ferry.Ferry(spec["timetable"], hull, spec.get("speed_kn") or hull.service_speed_kn,
                              lambda p: route_points(self.geo, [p])[0],
                              ferry.start_clock((self.tc.get("simulation") or {}).get("time")))
        route = fer.leg() if fer else route_points(self.geo, spec["route"])
        if len(route) < 2:
            raise ValueError("a route needs at least two points")
        (n0, e0), (n1, e1) = route[0], route[1]
        psi = math.atan2(e1 - e0, n1 - n0)
        ship = getattr(hull, "ship_class", sm.Ship).at_speed(
            hull, float(spec.get("speed_kn") or hull.service_speed_kn), x=n0, y=e0, psi=psi, env=self.env, wave_every_s=1.0)
        if smallcraft.is_craft(hull):
            ship.room = self.room_beside         # a beating yacht tacks off the shore
        ship.autopilot = sm.Autopilot(waypoints=route[1:], reach_m=shiproute.reach(hull))
        s = AIShip(spec, hull, route, ship, self.level)
        adv = float(spec.get("advance_s", 0.0))
        while ship.t < adv and not ship.autopilot.done:          # already under way when the trial starts
            ship.step(1.0)
        ship.t = 0.0
        self._sails(s)
        if fer:                                   # she starts alongside her first berth
            s.ferry, ship.autopilot, ship.n = fer, None, 0.0
            ship.x, ship.y, ship.psi = fer.pose()
            ship.all_quadrants = True             # she gathers way from rest
        if hull.name not in self.modes:
            self.modes[hull.name] = available_mode(self.world, self.cfg.get("visual", "auto"), hull.name, self.log)
        self.ships.append(s)

    def _sails(self, s):
        """An AI ship with triggers or colregs (hers, else `ships.colregs`) sails by a Voyage; the others as ever, by
        the autopilot alone."""
        s.voyage = None
        if s.spec.get("mission"):       # a rescue craft (shiprescue.py)
            s.voyage = shiprescue.mission_for(self, s)
            s.voyage.resume(s.ship)
            s.ship.autopilot = s.voyage.pilot
            return
        rules = s.spec.get("colregs", self.cfg.get("colregs", False))
        way = s.spec.get("make_way", self.cfg.get("make_way", False))
        s.way = shiprescue.MakeWay(way, self.room_beside) if way else None
        if rules or way or s.spec.get("triggers"):
            s.voyage = self.voyage(s, s.route, s.speed_kn, {"triggers": s.spec.get("triggers"), "colregs": rules})
            s.voyage.resume(s.ship)
            s.ship.autopilot = s.voyage.pilot

    def voyage(self, s, route, speed_kn, sp):
        v = shiproute.Voyage(s.name, s.hull, route, speed_kn, sp.get("triggers"),
                             colregs.settings(sp.get("colregs"), s.hull),
                             to_ne=lambda p: route_points(self.geo, [p])[0], room=self.room_beside)
        v.intent_s = 60.0 * self.intent["minutes"] if self.shares(s) else None
        return v

    room_beside = None                  # shippilot.BridgeWorld knows the shore
    water_at = None                     # ... and the water at places (north, east) (shiprescue.py)

    def seen_by(self, s):
        """The ships around s (shiproute.seen), with the tracks that reach her (shipintent.py)."""
        hears = self.shares(s)
        return [shiproute.seen(o, *(self.told(o) if hears else ())) for o in self.ships
                if o is not s and o.state not in ("waiting", "removed")]

    def shares(self, s):
        """Whether ship s sends and receives tracks."""
        return shipintent.equipped(s.name, self.intent, s.spec.get("intent"))

    @staticmethod
    def voyage_of(s):
        """The voyage that decides where s goes: an AI ship's, or that of a participant's automation; None for a ferry
        at her berth (ferry.py moves or holds her)."""
        if s.ferry is not None and s.ferry.assisted:
            return None
        auto = getattr(s, "automation", None)
        return s.voyage or (auto.voyage if auto is not None and auto.active else None)

    def told(self, o):
        """(track or None, whether she asks the others to act too) that ship o tells, worked out once a second. A ferry at
        her berth tells none: the others see her lie there, or come and go slowly."""
        if not self.shares(o) or o.ferry is not None and o.ferry.assisted or not getattr(o.voyage, "tells", True):
            return None, False
        key = int(o.ship.t)
        if self._told.get(o.name, (None,))[0] != key:
            v, pilot = self.voyage_of(o), getattr(o.ship, "autopilot", None)
            points = pilot.waypoints[pilot.index:] if getattr(pilot, "waypoints", None) else None
            self._told[o.name] = key, (
                shipintent.of_ship(o.ship, 60.0 * self.intent["minutes"], v, points),
                bool(self.intent["strategy"] == "agree" and v is not None and v.way is not None and v.way.short))
        return self._told[o.name][1]

    def _spawn(self, s):
        x, y, yaw = sm.to_carla(s.ship.x, s.ship.y, s.ship.psi)
        mode = self.modes.get(s.hull.name, "none")
        s.visual = spawn_visual(self.world, mode, s.hull, (x, y, s.z), yaw, s.name, self.log) \
            if mode != "none" else ShipVisual("none", [])
        s.state = s.lies or "sailing"
        self.events.append(("ship_spawn", self._aid(s),
                            f"{s.name} {s.hull.name} {s.visual.mode} at {x:.1f},{y:.1f},{s.z:.1f} "
                            f"{s.speed_kn:.1f} kn"))

    # -- per tick ---------------------------------------------------------------------------------------------
    def _advance(self, s, t, dt, events):
        """One tick of a ship under way (`events`: the host window's, for a participant's ship)."""
        x0, y0 = s.ship.x, s.ship.y
        if s.ferry is not None and s.ferry.step(self, s, t, dt):      # at a berth: held or brought alongside
            s.sailed_m += math.hypot(s.ship.x - x0, s.ship.y - y0)
            s.ferry.write(self.out)
            return
        v = s.voyage if s.state == "sailing" else None
        if v is not None:
            if s.way is not None:
                s.way.step(t, v, s.ship, shiprescue.signalling(self, s))
            v.step(t, s.ship, lambda: self.seen_by(s), self.env.current_ne())
            s.ship.autopilot = v.pilot
            events_of, v.events = v.events, []
            for name, detail in events_of:
                self.events.append((name, self._aid(s), detail))
                if name == "rescue_under_way":
                    self.whistle(s, "long")
                if name == "ship_gives_way" and self.cfg.get("whistle") and v.way.alter:
                    self.whistle(s, "short" if v.way.alter > 0 else "double")
        s.ship.step(dt)
        s.sailed_m += math.hypot(s.ship.x - x0, s.ship.y - y0)
        if s.ferry is None and s.state == "sailing" and (v.arrived if v is not None else s.ship.autopilot.done):
            self._route_end(s, t)

    def step(self, t, dt, events=()):
        t0 = time.perf_counter()
        for s in self.ships:
            if s.state == "waiting":
                if t < s.start_s:
                    continue
                self._spawn(s)
            if s.state == "removed":
                continue
            self._advance(s, t, dt, events)
        self._contacts(t)
        if self.extras is not None:
            self.extras.step(t, dt)
        if self.queue is not None:
            carla = self.carla
            for s in self.ships:
                if s.visual is not None and s.state != "removed":
                    x, y, yaw = sm.to_carla(s.ship.x, s.ship.y, s.ship.psi)
                    if s.ferry is not None and s.ferry.flipped:       # her other end first: her picture stays as it was
                        yaw += 180.0
                    for c in s.visual.commands(carla, x, y, s.z, yaw):
                        self.queue(c)
        self.ticks += 1
        self.cost += time.perf_counter() - t0

    def _contacts(self, t):
        """Ships that touch (shippilot.BridgeWorld)."""

    def whistle(self, s, kind):
        """Her whistle: from ahead of the bridge, 15 m above the deck (our choice of place)."""
        x, y, yaw = sm.to_carla(s.ship.x, s.ship.y, s.ship.psi)
        f = 0.3 * s.hull.lpp
        self.sound_events.append({"name": "whistle", "actor_id": self._aid(s), "kind": kind, "length": s.hull.lpp,
                                  "x": round(x + f * math.cos(math.radians(yaw)), 1),
                                  "y": round(y + f * math.sin(math.radians(yaw)), 1),
                                  "z": round(s.z + s.hull.freeboard + 15.0, 1)})

    def _route_end(self, s, t):
        self.events.append(("ship_arrived", self._aid(s), f"{s.name} after {s.sailed_m:.0f} m, {s.at_end}"))
        if s.at_end == "loop":
            (n0, e0), (n1, e1) = s.route[0], s.route[1]
            sh = s.ship
            sh.x, sh.y, sh.psi = n0, e0, math.atan2(e1 - e0, n1 - n0)
            sh.u, sh.vm, sh.r, sh.delta, sh.rudder_cmd = s.speed_kn * sm.KNOT, 0.0, 0.0, 0.0, 0.0
            sh.autopilot = sm.Autopilot(waypoints=s.route[1:], reach_m=shiproute.reach(s.hull))
            if s.voyage is not None:
                done = [trg[1] and "_m" not in trg[0] for trg in s.voyage.triggers]    # those by time: once
                sh.order_speed(s.speed_kn)
                self._sails(s)
                for trg, was in zip(s.voyage.triggers, done):
                    trg[1] = was
        elif isinstance(s.ship, TrackPlayer):     # a replayed ship: stays at her last fix, or goes
            if s.at_end == "remove":
                s.visual.destroy(self.carla, self.client)
                s.state = "removed"
            else:
                s.state = "stopping"
        elif s.at_end == "remove":
            s.visual.destroy(self.carla, self.client)
            s.state = "removed"
        else:                           # stop: engine stopped, the last heading held while she slows down
            s.ship.order_speed(0.0)
            s.ship.autopilot = sm.Autopilot(heading=s.ship.psi)
            s.state = "stopping"

    def _aid(self, s):
        a = s.visual.actor if s.visual is not None else None
        return a.id if a is not None else ""

    # -- logs -------------------------------------------------------------------------------------------------
    def kind_of(self, s):
        return "ship_ai"

    def records(self):
        """frames.csv rows: (role, kind, type id, actor id, transform, velocity, acceleration) per ship on show."""
        carla = self.carla
        out = []
        for k, s in enumerate(self.ships):
            if s.state in ("waiting", "removed"):
                continue
            x, y, yaw = sm.to_carla(s.ship.x, s.ship.y, s.ship.psi)
            vn, ve = s.ship.velocity_ne()
            out.append((s.name, self.kind_of(s), f"ship.{s.hull.name.lower()}", self._aid(s) or -1000 - k,
                        carla.Transform(carla.Location(x=x, y=y, z=s.z), carla.Rotation(yaw=yaw)),
                        carla.Vector3D(float(ve), float(-vn), 0.0), carla.Vector3D(0.0, 0.0, 0.0)))
        return out

    def log_frame(self, logger, t, frame):
        for name, aid, detail in self.events:
            logger.event(t, frame, name, aid, detail)
        self.events.clear()
        if self.log_f is None or not self.ships:
            return
        logger.drone_rows(t, frame, self.records())
        if self.ticks % self.log_every:
            return
        if self.extras is not None:
            self.extras.log_frame(t, frame)
        kn = 1.0 / sm.KNOT
        for s in self.ships:
            if s.state in ("waiting", "removed"):
                continue
            sh = s.ship
            x, y, yaw = sm.to_carla(sh.x, sh.y, sh.psi)
            lat, lon = self.geo.to_latlon(x, y)
            vn, ve = sh.velocity_ne()
            au, av = sm.to_body(*self.env.wind_ne(sh.t), sh.psi)  # the air's velocity in the body frame
            self.log_w.writerow([
                f"{t:.3f}", frame, s.name, s.hull.name, f"{x:.2f}", f"{y:.2f}", f"{s.z:.2f}", f"{lat:.7f}",
                f"{lon:.7f}", f"{math.degrees(sh.psi) % 360:.2f}", f"{sh.speed * kn:.2f}",
                f"{sh.speed_over_ground * kn:.2f}", f"{math.degrees(sh.course) % 360:.2f}",
                f"{math.degrees(math.atan2(-sh.vm, sh.u)) if sh.u > 0.01 else 0.0:.2f}",
                f"{math.degrees(sh.r):.3f}", f"{math.degrees(sh.delta):.2f}", f"{60 * sh.n:.1f}",
                f"{au * kn:.2f}", f"{av * kn:.2f}", f"{sh.wave_force[0] / 1e3:.1f}",
                f"{sh.wave_force[1] / 1e3:.1f}", sh.autopilot.index if sh.autopilot else "", s.state, self._aid(s)])

    def summary(self):
        fer = {s.name: s.ferry.totals() for s in self.ships if s.ferry is not None}
        return {"ships": len(self.ships), "looks": dict(self.modes), **({"ferries": fer} if fer else {}),
                "sailed_m": {s.name: round(s.sailed_m, 1) for s in self.ships},
                "arrived": [s.name for s in self.ships if s.state in ("stopping", "removed")],
                "ms_per_tick": round(1000 * self.cost / max(1, self.ticks), 3)}

    def close(self):
        if self.log_f is not None:
            self.log_f.close()
            self.log_f = None
        if self.extras is not None:
            self.extras.close()
        for s in self.ships:
            if s.visual is not None:
                s.visual.destroy(self.carla, self.client)


# -- config checks (validate.py) ---------------------------------------------------------------------------------

def check_lies(spec, ws, error, points):
    at = spec["lies"]
    if not isinstance(at, dict) or not at.get("at"):
        error(f"{ws} lies", "needs {at: [lat, lon], heading_deg, how: anchored or moored}")
        return
    for k in sorted(set(at) - {"at", "heading_deg", "how"}):
        error(f"{ws} lies", f"unknown key {k!r} (at, heading_deg, how)")
    points(f"{ws} lies at", [at["at"]], "berth")
    if at.get("how", "anchored") not in LIES:
        error(f"{ws} lies how", f"{at['how']!r} is not {' or '.join(sorted(LIES))}")
    if not isinstance(at.get("heading_deg", 0.0), (int, float)):
        error(f"{ws} lies heading_deg", "is a number of degrees (0 north, 90 east)")
    for k in sorted({"route", "track", "timetable", "mission", "triggers", "advance_s"} & set(spec)):
        error(ws, f"she lies still (lies), so no {k}")


def check_config(tc, where, error, warn, points):
    cfg = tc.get("ships") or {}
    if not cfg:
        return
    w = f"{where} ships"
    if cfg.get("visual", "auto") not in ("auto", "mesh", "shapes", "none"):
        error(f"{w} visual", f"{cfg.get('visual')!r} is not auto, mesh, shapes or none")
    colregs.check(cfg.get("colregs"), f"{w} colregs", error)
    shipintent.check(cfg.get("intent"), f"{w} intent", error)
    if cfg.get("intent") and not (cfg.get("colregs") or any(isinstance(s, dict) and s.get("colregs") for s in
                                                            cfg.get("fleet") or [])):
        warn(f"{w} intent", "no ship has colregs: the tracks only show on a participant's radar")
    shiprescue.check_make_way(cfg.get("make_way"), f"{w} make_way", error)
    if cfg.get("contact", "participants") not in (*shipcontact.MODES, False, None):
        error(f"{w} contact", f"{cfg['contact']!r} is not {', '.join(shipcontact.MODES)} or false")
    if cfg.get("lights", "auto") not in ("auto", True, False, None):
        error(f"{w} lights", f"{cfg['lights']!r} is not auto, true or false")
    for k in set(cfg.get("environment") or {}) - ENV_KEYS:
        error(f"{w} environment", f"unknown key {k!r} ({', '.join(sorted(ENV_KEYS))})")
    fleet = list(cfg.get("fleet") or [])
    if cfg.get("fleet_file"):
        try:
            fleet = fleet_of(cfg)
        except (OSError, ValueError) as err:
            warn(f"{w} fleet_file", f"cannot read {cfg['fleet_file']} ({err}); make it with tools/ais_tracks.py")
    names = {str(q.get("id")) for q in fleet if isinstance(q, dict) and q.get("id")} | {
        str(p.get("role")) for p in tc.get("participants") or [] if isinstance(p, dict) and p.get("kind") == "ship"}
    for i, spec in enumerate(fleet):
        ws = f"{w} fleet[{i}]"
        if not isinstance(spec, dict):
            error(ws, "needs a mapping")
            continue
        for k in set(spec) - SHIP_KEYS:
            error(ws, f"unknown key {k!r} ({', '.join(sorted(SHIP_KEYS))})")
        h = spec.get("hull", "kvlcc2")
        if smallcraft.mine(h):
            smallcraft.check_fleet(spec, cfg.get("environment"), ws, error, warn)
        elif isinstance(h, dict):
            est = h.get("estimate")
            if set(h) != {"estimate"} or not isinstance(est, dict):
                error(f"{ws} hull", "a preset's name or {estimate: {lpp, beam, draught, cb, service_speed_kn, "
                                    "d_prop, a_rudder, ...}}")
            else:
                for k in set(est) - ESTIMATE_KEYS:
                    error(f"{ws} hull estimate", f"unknown key {k!r} ({', '.join(sorted(ESTIMATE_KEYS))})")
                for k in sorted(ESTIMATE_NEEDS - set(est)):
                    error(f"{ws} hull estimate", f"needs {k}")
        else:
            try:
                sm.preset(h)
            except ValueError as err:
                error(f"{ws} hull", str(err))
        if spec.get("lies") is not None:
            check_lies(spec, ws, error, points)
            continue
        if spec.get("timetable") is not None:
            colregs.check(spec.get("colregs"), f"{ws} colregs", error)
            ferry.check(spec, ws, error, warn, points, (tc.get("simulation") or {}).get("time"))
            shiprescue.check_mission(spec, ws, names, error, points)
            shiprescue.check_make_way(spec.get("make_way"), f"{ws} make_way", error)
            continue
        route = spec.get("route") or []
        track = spec.get("track") or []
        colregs.check(spec.get("colregs"), f"{ws} colregs", error)
        if "intent" in spec and not isinstance(spec["intent"], bool):
            error(f"{ws} intent", "is true or false (whether she sends and receives tracks)")
        shiprescue.check_mission(spec, ws, names, error, points)
        shiprescue.check_make_way(spec.get("make_way"), f"{ws} make_way", error)
        if spec.get("triggers"):
            shiproute.check_triggers(spec["triggers"], ws, error, points)
        if track:
            if spec.get("triggers") or spec.get("colregs"):
                error(ws, "a replayed track does what the ship did: no triggers, no colregs")
            if route:
                error(ws, "a route or a track, not both")
            if len(track) < 2 or any(not isinstance(r, (list, tuple)) or len(r) < 3 for r in track):
                error(f"{ws} track", "needs at least two [t_s, lat, lon(, heading_deg, sog_kn)] fixes")
            elif any(float(b[0]) < float(a[0]) for a, b in zip(track, track[1:])):
                error(f"{ws} track", "fixes must be in time order")
            if spec.get("at_end", "stop") == "loop":
                error(f"{ws} at_end", "a replayed track cannot loop (stop or remove)")
        elif len(route) < 2:
            error(f"{ws} route", "needs at least two [lat, lon] points")
        else:
            points(f"{ws} route", route, "any")     # on water: only the map box is checked
        if spec.get("at_end", "stop") not in AT_END:
            error(f"{ws} at_end", f"{spec.get('at_end')!r} is not {', '.join(sorted(AT_END))}")
        if float(spec.get("speed_kn", 1.0)) <= 0:
            error(f"{ws} speed_kn", "must be above 0")
