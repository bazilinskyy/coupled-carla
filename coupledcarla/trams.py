"""Trams in a trial: their timetable in SUMO, their shape, sound and manners in CARLA (map.trams, traffic.trams).

    map:
      trams: auto                 # tracks and lines from open data (tramnet.py); false: none (default)
    traffic:
      trams:
        dwell_s: 20               # at every stop, as buses
        default_headway_min: 10   # lines without a timetable
        length_m: 30.0
        sections: 5
        priority: false           # signal priority (trampriority.py)

routes() writes each line's trams for the trial's hour (GTFS trips an hour, else OSM's interval, else the default),
spread along the line at t = 0 as the buses are (transit.routes), with a stop of dwell_s at every stop. SUMO drives them
(vClass tram, on the lanes tramnet.py opened): cars and cyclists follow and give way to them as SUMO's rules at each
junction say, and a tram on its own track has the higher priority where no light decides.

TramWorld shows them in CARLA. There is no tram model: a tram is `sections` stiff boxes built from the engine's cubes,
as the ships' `shapes`, each with both ends on the line the tram's front has run along, so that it bends in curves.
Its sections stand in the bridge's vehicle poses, so the crowd walks round them and waits for them; a tram brakes for
walkers on its track (it cannot steer: earlier and softer than a car), rings its bell at them and when it leaves a stop.
frames.csv gets a row per shown tram with kind "tram", trams.csv every tram of the map twice a second.

ASSUMED (our choices): the tram's size, 1.0 m/s^2 up, 1.2 m/s^2 service brake and 2.5 m/s^2 emergency brake, 50 km/h;
the corridor a walker holds a tram in; when the bell rings. LEFT OUT: passengers getting on and off (the buses have
none either); doors, colours, windows (cubes have no paint); rails and overhead wires in the picture (the CARLA level
has none, and the street content has no mesh for them); collisions with a participant's car (the boxes are not solid;
SUMO's tram does brake for the participant's car as for any other); reversing at a terminus: a tram ends where
its line does.
"""
import csv
import json
import math
import random
from pathlib import Path

from . import tramnet

TYPE = "tram"
PREFIX = "pt_tram_"          # "pt": the warm-up leaves timetables alone (warmup.prefill)
CUBE = "/Engine/BasicShapes/Cube.Cube"
DEFAULTS = {
    "enabled": True, "dwell_s": 20, "default_headway_min": 10, "length_m": 30.0, "width_m": 2.65, "height_m": 3.4,
    "sections": 5, "max_speed_kmh": 50.0, "priority": False, "visual": "shapes", "max_shown": 6, "show_m": 300.0,
    "yield_to_walkers": True, "bell": True,
}
ACCEL, SERVICE, EMERGENCY = 1.0, 1.2, 2.5      # m/s^2
FLOOR_M = 0.3            # m: the boxes' underside above the rails
GAP_M = 0.4              # m: between two sections (the bellows)
SIDE_M = 0.5             # m: a walker this near a tram's side is in its way
STOP_SHORT_M = 2.0       # m: it stops this far before a walker
WALKER_AHEAD_S = 4.0     # s: where walkers will be, at most this far ahead
BELL_EVERY_S = 3.0       # s: between two rings at walkers
HIDE_Z = -500.0          # m: where the boxes of a tram that is not shown are kept
LOG_EVERY_S = 0.5
CSV = ["t", "tram", "line", "x", "y", "z", "yaw", "speed_kmh", "at_stop", "stops_left", "held_by_walker", "shown"]


def options(cfg):
    """traffic.trams over DEFAULTS."""
    v = (cfg.get("traffic") or {}).get("trams")
    return {**DEFAULTS, **(v if isinstance(v, dict) else {} if v is None else {"enabled": bool(v)})}


def enabled(cfg, map_dir=None):
    """Trams run in this experiment: map.trams is on, traffic.trams not off (and the map has lines)."""
    return bool(tramnet.wanted(cfg.get("map"))) and bool(options(cfg)["enabled"]) and (
        map_dir is None or (Path(map_dir) / tramnet.FILE).exists())


def check_config(cfg):
    """[message] of what is wrong with map.trams and traffic.trams."""
    from . import trampriority
    out = []
    w = (cfg.get("map") or {}).get("trams", False)
    if w not in (None, True, False, "auto", "osm", "gtfs", "off", "true", "false", "none"):
        out.append(f"map.trams is {w!r}: false, auto, osm or gtfs")
    t = (cfg.get("traffic") or {}).get("trams")
    if t is None or isinstance(t, bool):
        return out
    if not isinstance(t, dict):
        return out + ["traffic.trams must be a mapping (or false)"]
    for k in sorted(set(t) - set(DEFAULTS)):
        out.append(f"traffic.trams.{k} is not a setting (known: {', '.join(DEFAULTS)})")
    o = options(cfg)

    def number(name, lo, hi, d=o, at="traffic.trams"):
        v = d[name]
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not lo <= v <= hi:
            out.append(f"{at}.{name} is {v!r}: a number from {lo:g} to {hi:g}")
    for name, lo, hi in (("dwell_s", 0, 600), ("default_headway_min", 0.5, 240), ("length_m", 8, 80),
                         ("width_m", 2, 3.2), ("height_m", 2.5, 4.5), ("max_speed_kmh", 5, 120), ("show_m", 20, 5000),
                         ("max_shown", 0, 50), ("sections", 1, 12)):
        number(name, lo, hi)
    for name in ("sections", "max_shown"):
        if not isinstance(o[name], int):
            out.append(f"traffic.trams.{name} is {o[name]!r}: a whole number")
    if o["visual"] not in ("shapes", "none"):
        out.append(f"traffic.trams.visual is {o['visual']!r}: shapes or none (there is no tram mesh)")
    p = o["priority"]
    if not isinstance(p, (bool, dict)):
        out.append("traffic.trams.priority is true, false or a mapping")
    elif isinstance(p, dict):
        for k in sorted(set(p) - set(trampriority.DEFAULTS)):
            out.append(f"traffic.trams.priority.{k} is not a setting (known: {', '.join(trampriority.DEFAULTS)})")
        q = trampriority.settings(p)
        for name, lo, hi in (("extend_s", 0, 60), ("ahead_m", 10, 1000), ("min_green_s", 4, 60), ("clear_s", 4, 60),
                             ("approach_mps", 1, 30), ("margin_s", 0, 20), ("recover_share", 0, 1)):
            number(name, lo, hi, q, "traffic.trams.priority")
    return out


# -- SUMO: the timetable -----------------------------------------------------------------------------------------

def vtype(o):
    return (f'<vType id="{TYPE}" vClass="tram" length="{o["length_m"]}" width="{o["width_m"]}" '
            f'height="{o["height_m"]}" accel="{ACCEL}" decel="{SERVICE}" emergencyDecel="{EMERGENCY}" sigma="0" '
            f'speedDev="0" minGap="3.0" maxSpeed="{o["max_speed_kmh"] / 3.6:.2f}" guiShape="rail/railcar"/>')


def headway_s(line, gtfs, day, hour, default_min):
    """Seconds between the trams of a line in that hour; None: none then."""
    if line.get("hourly"):
        n = line["hourly"][day][hour]
        return 3600.0 / n if n > 0 else None
    from . import transit
    return transit.headway_s(line, gtfs, day, hour, default_min)


def departures(line, lengths, stops, headway, end_s, rng):
    """[(depart, first edge's index, position, [stop ids])]: the trams on the line at t = 0, a headway apart, and those
    that enter it until end_s. lengths: of its edges; stops: [(edge index, position, id)]."""
    from .transit import V_LINE
    cum, acc = [], 0.0
    for n in lengths:
        cum.append(acc)
        acc += n
    phase, out, k = rng.uniform(0, headway), [], 0
    while True:
        at = (k * headway + headway - phase) * V_LINE
        if at >= acc - 60:
            break
        i = max(j for j, c in enumerate(cum) if c <= at)
        pos = min(at - cum[i], lengths[i] - 1)
        out.append((0.0, i, max(0.0, pos), [s for j, p, s in stops if j > i or (j == i and p > pos + 5)]))
        k += 1
    t = phase
    while t < end_s:
        out.append((t, 0, 0.0, [s for _, _, s in stops]))
        t += headway
    return out


def routes(map_dir, work, end_s, o, when, seed, net, stops_file=None, log=print):
    """Writes trams.rou.xml, and the tram stops into the trial's stops file (made when there is none). Returns
    (route file, stops file, summary) or None."""
    from . import transit
    path = Path(map_dir) / tramnet.FILE
    if not path.exists():
        return None
    data, work = json.loads(path.read_text()), Path(work)
    day, hour = transit.day_type(when), when.hour
    rng = random.Random(f"trams{seed}")
    known = {e.getID(): e.getLength() for e in net.getEdges()}
    stop = {s["id"]: s for s in data["stops"] if s["lane"].rsplit("_", 1)[0] in known}
    L, rows, running, used = o["length_m"], [], 0, set()
    for li, line in enumerate(data["lines"]):
        if not all(e in known for e in line["edges"]):
            log(f"trams: line {line['ref'] or line['name']} names edges this SUMO net lacks: left out (rebuild it: "
                f"python -m coupledcarla.mapbuild <experiment> --sumo-net)")
            continue
        h = headway_s(line, data.get("gtfs") or {}, day, hour, o["default_headway_min"])
        if not h:
            continue
        running += 1
        at = {e: i for i, e in enumerate(line["edges"])}
        stops = [(at[stop[s]["lane"].rsplit("_", 1)[0]], stop[s]["pos"], s) for s in line["stops"]
                 if s in stop and stop[s]["lane"].rsplit("_", 1)[0] in at]
        for k, (t, i, pos, ids) in enumerate(departures(line, [known[e] for e in line["edges"]], stops, h, end_s, rng)):
            used.update(ids)
            name = transit._x(line["ref"] or line["name"] or f"osm{line['osm_id']}")
            rows.append((t, f'  <vehicle id="{PREFIX}{li}_{k}" type="{TYPE}" depart="{t:.1f}" departLane="best" '
                            f'departPos="{pos:.1f}" departSpeed="0" color="{transit._line_rgb(line)}" line="{name}">\n'
                            f'    <route edges="{" ".join(line["edges"][i:])}"/>\n' +
                            "".join(f'    <stop busStop="{s}" duration="{o["dwell_s"]}"/>\n' for s in ids) +
                            "  </vehicle>"))
    if not rows:
        return None
    rows.sort(key=lambda r: r[0])
    (work / "trams.rou.xml").write_text(
        "<routes>\n  " + vtype(o) + "\n" + "\n".join(r for _, r in rows) + "\n</routes>\n")
    add = []
    for sid in sorted(used):                      # the tram's middle at the stop's point where the lane lets it
        s = stop[sid]
        b = min(s["len"], s["pos"] + L / 2)
        lines = ",".join(s["lines"])
        attr = f' lines="{transit._x(lines)}"' if lines else ""
        add.append(f'  <busStop id="{sid}" lane="{s["lane"]}" startPos="{max(0.0, b - L):.1f}" '
                   f'endPos="{max(b, 1.0):.1f}"{attr} friendlyPos="true"/>')
    name = stops_file or "stops.add.xml"
    f = work / name
    text = f.read_text() if stops_file and f.exists() else "<additional>\n</additional>\n"
    f.write_text(text.replace("</additional>", "\n".join(add) + "\n</additional>"))
    return "trams.rou.xml", name, {"lines_running": running, "lines": len(data["lines"]), "trams": len(rows),
                                   "day": day, "hour": hour}


# -- the tram's body ---------------------------------------------------------------------------------------------

def behind(trail, front, d):
    """The point d m behind the front along the trail ([(x, y, z)], oldest first); before its start: straight on."""
    a, left = front, d
    direction = None
    for b in reversed(trail):
        L = math.hypot(a[0] - b[0], a[1] - b[1])
        if L < 1e-6:
            continue
        direction = ((b[0] - a[0]) / L, (b[1] - a[1]) / L)
        if L >= left:
            f = left / L
            return tuple(p + f * (q - p) for p, q in zip(a, b))
        left -= L
        a = b
    if direction is None:
        return front
    return (a[0] + left * direction[0], a[1] + left * direction[1], a[2])


def section_poses(trail, front, length, sections):
    """[(x, y, z, yaw deg)] of the sections' middles, front to rear: each a stiff body with both ends on the trail."""
    pts = [behind(trail, front, k * length / sections) for k in range(sections + 1)]
    out = []
    for a, b in zip(pts, pts[1:]):
        out.append(((a[0] + b[0]) / 2, (a[1] + b[1]) / 2, (a[2] + b[2]) / 2,
                    math.degrees(math.atan2(a[1] - b[1], a[0] - b[0]))))
    return out


def section_parts(o):
    """[[(mesh, uniform scale, forward, up)] per section]: cubes as wide as the tram in a row, a smaller one on the roof
    of every second section. Up: from the rails."""
    n, W, H = o["sections"], o["width_m"], o["height_m"]
    body = o["length_m"] / n - (GAP_M if n > 1 else 0.0)
    size = min(W, body)
    k = max(1, math.ceil(body / size - 1e-9))
    top = max(size, H - FLOOR_M)
    out = []
    for s in range(n):
        parts = []
        for i in range(k):
            at = 0.0 if k == 1 else -(body - size) / 2 + i * (body - size) / (k - 1)
            parts.append((CUBE, size, at, FLOOR_M + size / 2))
        if s % 2 == 0:
            r = min(1.2, body)
            parts.append((CUBE, r, 0.0, FLOOR_M + top + 0.15 - r / 2))
        out.append(parts)
    return out


def walker_ahead(path, walkers, speed, half):
    """The distance along the path ([(s, x, y)] from the tram's front) to the nearest walker on it now, or on it when
    the tram gets there (at most WALKER_AHEAD_S on). walkers: [(x, y, vx, vy)]."""
    best = None
    for x, y, vx, vy in walkers:
        for s, px, py in path:
            if best is not None and s >= best:
                break
            t = min(WALKER_AHEAD_S, s / speed) if speed > 0.5 else 0.0
            if math.hypot(x - px, y - py) <= half or math.hypot(x + t * vx - px, y + t * vy - py) <= half:
                best = s
                break
    return best


def brake(speed, d, held=False):
    """(deceleration for a walker d m ahead or 0: none yet, emergency). It starts when its service brake would just do;
    held: it brakes already, on as hard as it still needs."""
    need = speed * speed / (2.0 * max(0.5, d - STOP_SHORT_M))
    if speed < 0.1:
        return SERVICE, False
    if need < 0.8 * SERVICE:
        return need if held else 0.0, False
    return min(EMERGENCY, max(need, SERVICE)), need > SERVICE


class Tram:
    def __init__(self, vid, line, trail, front, yaw):
        self.id, self.line = vid, line
        self.trail, self.prev, self.cur = trail, front, front
        self.yaw, self.speed, self.last_speed, self.accel = yaw, 0.0, 0.0, 0.0
        self.at_stop, self.stops_left = False, 0
        self.held, self.hard, self.rung = False, False, -1e9
        self.slot, self.sections = None, []

    def move(self, p, length):
        """SUMO's new front position."""
        jump = math.hypot(p[0] - self.cur[0], p[1] - self.cur[1])
        if jump > 30.0:                         # SUMO's teleport: a new trail, straight behind it
            c, s = math.cos(math.radians(self.yaw)), math.sin(math.radians(self.yaw))
            self.trail, self.cur = [(p[0] - length * c, p[1] - length * s, p[2])], p
        if not self.trail or math.hypot(self.cur[0] - self.trail[-1][0], self.cur[1] - self.trail[-1][1]) > 0.2:
            self.trail.append(self.cur)
        self.prev, self.cur = self.cur, p
        if len(self.trail) > 4000:
            del self.trail[:2000]

    def front(self, f):
        """The front between SUMO's last two steps."""
        return tuple(a + f * (b - a) for a, b in zip(self.prev, self.cur))


class TramWorld:
    """The trams of a trial (run.py): read() when SUMO may be asked, step() before CARLA's tick, share() after it."""

    def __init__(self, world, client, tc, out, ratio=1, log=print, offset=(0.0, 0.0), traci=None):
        if traci is None:
            import traci
        from . import trampriority
        self.world, self.client, self.tc, self.log, self.traci = world, client, tc, log, traci
        self.o, self.offset, self.ratio = options(tc), offset, max(1, int(ratio))
        self.trams, self.queue, self.walkers, self.focus = {}, None, [], None
        self.events, self.sound_events = [], []
        self.slots, self.parts = [], section_parts(self.o)
        self.t, self._since, self._next_log, self._last_t = 0.0, 0, 0.0, None
        self.n_seen, self.n_stops, self.n_yields, self._seen = 0, 0, 0, set()
        p = trampriority.settings(self.o["priority"])
        self.priority = trampriority.TramPriority(p) if p["enabled"] else None
        self._paths = None
        self.f = open(Path(out) / "trams.csv", "w", newline="", encoding="utf-8") if out else None
        self.w = csv.writer(self.f) if self.f else None
        if self.w:
            self.w.writerow(CSV)

    # -- CARLA's side
    def start(self):
        """The boxes of `max_shown` trams, kept under the map until a tram is near (nothing is spawned mid-trial)."""
        if self.o["visual"] == "none" or self.world is None:
            return
        import carla
        try:
            bp = self.world.get_blueprint_library().find("static.prop.mesh")
            for k in range(self.o["max_shown"]):
                slot = []
                for s, parts in enumerate(self.parts):
                    for i, (mesh, scale, _, _) in enumerate(parts):
                        bp.set_attribute("mesh_path", mesh)
                        bp.set_attribute("scale", f"{scale:.3f}")
                        bp.set_attribute("mass", "1.0")
                        a = self.world.spawn_actor(bp, carla.Transform(carla.Location(
                            x=60.0 * k, y=10.0 * s + 3.0 * i, z=HIDE_Z)))
                        slot.append(a)
                        a.set_simulate_physics(False)
                        a.set_collisions(False)
                self.slots.append(slot)
        except (RuntimeError, IndexError) as err:
            self.log(f"trams: not shown ({err}); they run in SUMO only")
            self.close_actors()
        self.log(f"trams: boxes for {len(self.slots)} trams ({sum(map(len, self.slots))} parts)")

    def _carla(self, p):
        return p[0] - self.offset[0], -(p[1] - self.offset[1]), (p[2] if len(p) > 2 else 0.0)

    # -- SUMO's side
    def read(self):
        """The trams' positions from SUMO, their brakes for walkers, their signal priority. Once per SUMO step."""
        v = self.traci.vehicle
        now = float(self.traci.simulation.getTime())
        dt = max(1e-3, now - self._last_t) if self._last_t is not None else 1.0
        self._last_t, self._since = now, 0
        ids = [i for i in v.getIDList() if i.startswith(PREFIX)]
        for gone in set(self.trams) - set(ids):
            self._free(self.trams.pop(gone))
        for vid in ids:
            p = self._carla(v.getPosition3D(vid))
            yaw = v.getAngle(vid) - 90.0
            tr = self.trams.get(vid)
            if tr is None:
                tr = self.trams[vid] = Tram(vid, v.getLine(vid), self._first_trail(vid, p, yaw), p, yaw)
                if vid not in self._seen:
                    self._seen.add(vid)
                    self.n_seen += 1
            else:
                tr.move(p, self.o["length_m"])
            tr.yaw, tr.last_speed, tr.speed = yaw, tr.speed, v.getSpeed(vid)
            tr.accel = (tr.speed - tr.last_speed) / dt
            stopped = bool(v.isStopped(vid))
            if stopped != tr.at_stop:
                tr.at_stop = stopped
                self.n_stops += stopped
                self.events.append(("tram_arrives" if stopped else "tram_departs", f"{vid} line {tr.line}"))
                if not stopped and self.o["bell"]:
                    self._ring(tr, "single")
            tr.stops_left = len(v.getStops(vid))
            if self.o["yield_to_walkers"]:
                self._yield(tr, dt)
        if self.priority is not None:
            self.priority.step(now, self.traci, list(self.trams))

    def _first_trail(self, vid, p, yaw):
        """Behind a tram seen for the first time: its lane back to the start, then straight."""
        try:
            pos = self.traci.vehicle.getLanePosition(vid)
            shape = [self._carla(q) for q in self.traci.lane.getShape(self.traci.vehicle.getLaneID(vid))]
            back = tramnet.cut([q[:2] for q in shape], 0.0, max(0.0, pos))
            if pos > 1.0:
                return [(x, y, p[2]) for x, y in back[:-1]]
        except Exception:  # noqa: BLE001 - not on a lane yet: straight
            pass
        c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        return [(p[0] - self.o["length_m"] * c, p[1] - self.o["length_m"] * s, p[2])]

    def _yield(self, tr, dt):
        """Brakes for a walker on the track ahead and lets go when it is clear."""
        v = self.traci.vehicle
        reach = STOP_SHORT_M + 5.0 + tr.speed ** 2 / (2 * SERVICE) + tr.speed
        x, y, _ = tr.cur
        near = [w for w in self.walkers if math.hypot(w[0] - x, w[1] - y) < reach + 10.0]
        d = None
        if near and not tr.at_stop:
            if self._paths is None:
                from .yielding import SumoYield
                self._paths = SumoYield()
            path = self._paths._lane_path(tr.id, reach)
            d = walker_ahead(path, near, tr.speed, self.o["width_m"] / 2 + SIDE_M) if path else None
        try:
            if d is None:
                if tr.held:
                    v.setSpeed(tr.id, -1)
                    if tr.hard:
                        v.setSpeedMode(tr.id, 31)
                    tr.held = tr.hard = False
                return
            if self.o["bell"] and tr.speed > 0.5:
                self._ring(tr, "double")
            a, hard = brake(tr.speed, d, tr.held)
            if a <= 0.0 and not tr.held:
                return
            if not tr.held:
                self.n_yields += 1
                self.events.append(("tram_yields", f"{tr.id} {tr.speed:.1f} m/s, walker {d:.1f} m"))
            if hard and not tr.hard:
                v.setSpeedMode(tr.id, 27)             # may brake harder than its service brake
                tr.hard = True
            tr.held = True
            v.setSpeed(tr.id, max(0.0, tr.speed - (a or SERVICE) * dt))
        except self.traci.TraCIException:
            tr.held = False

    def _ring(self, tr, kind):
        if self.t - tr.rung < BELL_EVERY_S:
            return
        tr.rung = self.t
        x, y, z = tr.cur
        self.sound_events.append({"name": "tram_bell", "kind": kind, "actor_id": None, "x": round(x, 2),
                                  "y": round(y, 2), "z": round(z + 1.0, 2)})

    # -- every tick
    def _near_walkers(self, actors):
        """[(x, y, vx, vy)] of the walkers (CARLA actors) within 60 m of a tram's front."""
        at, out = [tr.cur for tr in self.trams.values() if not tr.at_stop], []
        for a in actors if at else ():
            try:
                p = a.get_location()
                if any(abs(p.x - q[0]) < 60.0 and abs(p.y - q[1]) < 60.0 for q in at):
                    u = a.get_velocity()
                    out.append((p.x, p.y, u.x, u.y))
            except RuntimeError:
                continue
        return out

    def step(self, t, dt, walkers=()):
        """The trams' boxes for this tick; walkers: the CARLA actors they brake for at the next read()."""
        self.t = t
        self._since += 1
        if self._since >= self.ratio and self.o["yield_to_walkers"]:
            self.walkers = self._near_walkers(walkers)
        f = min(1.0, self._since / self.ratio)
        for tr in self.trams.values():
            tr.sections = section_poses(tr.trail, tr.front(f), self.o["length_m"], self.o["sections"])
        self._assign()
        if self.queue is not None:
            for tr in self.trams.values():
                if tr.slot is not None:
                    self._place(tr)
        if self.w and t >= self._next_log:
            self._next_log = t + LOG_EVERY_S
            for vid, tr in sorted(self.trams.items()):
                x, y, z, yaw = tr.sections[0]
                self.w.writerow([f"{t:.2f}", vid, tr.line, f"{x:.2f}", f"{y:.2f}", f"{z:.2f}", f"{yaw:.1f}",
                                 f"{3.6 * tr.speed:.1f}", int(tr.at_stop), tr.stops_left, int(tr.held),
                                 int(tr.slot is not None)])

    def _assign(self):
        """The nearest trams to the participants get the boxes."""
        if not self.slots:
            return
        at = [(p.x, p.y) for p in self.focus()] if self.focus else []

        def far(tr):
            return min((math.hypot(tr.cur[0] - x, tr.cur[1] - y) for x, y in at), default=0.0)
        order = sorted(self.trams.values(), key=lambda tr: far(tr) - (20.0 if tr.slot is not None else 0.0))
        show = [tr for tr in order if far(tr) <= self.o["show_m"]][:len(self.slots)]
        for tr in self.trams.values():
            if tr.slot is not None and tr not in show:
                self._free(tr)
        used = {tr.slot for tr in self.trams.values()}
        free = [k for k in range(len(self.slots)) if k not in used]
        for tr in show:
            if tr.slot is None and free:
                tr.slot = free.pop(0)

    def _place(self, tr):
        import carla
        k = 0
        for (x, y, z, yaw), parts in zip(tr.sections, self.parts):
            c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
            for _, _, dx, dz in parts:
                self.queue(carla.command.ApplyTransform(self.slots[tr.slot][k].id, carla.Transform(
                    carla.Location(x=x + dx * c, y=y + dx * s, z=z + dz), carla.Rotation(yaw=yaw))))
                k += 1

    def _free(self, tr):
        if tr.slot is not None and self.queue is not None:
            import carla
            for i, a in enumerate(self.slots[tr.slot]):
                self.queue(carla.command.ApplyTransform(a.id, carla.Transform(
                    carla.Location(x=60.0 * tr.slot, y=3.0 * i, z=HIDE_Z))))
        tr.slot = None

    def _ids(self, tr):
        """The CARLA actor that stands for each section; none shown: none."""
        if tr.slot is None:
            return []
        out, k = [], 0
        for parts in self.parts:
            out.append(self.slots[tr.slot][k].id)
            k += len(parts)
        return out

    def share(self, poses, velocity):
        """The shown trams' sections among the bridge's vehicle poses (it clears them every tick), for the crowd."""
        from .scramble import NOT_KILLING
        hl, hw = self.o["length_m"] / self.o["sections"] / 2, self.o["width_m"] / 2
        NOT_KILLING.clear()             # props: CARLA kills no walker they pass (portland_trams, 2026-12-27)
        for tr in self.trams.values():
            for cid, (x, y, _, yaw) in zip(self._ids(tr), tr.sections):
                NOT_KILLING.add(cid)
                poses[cid] = (x, y, yaw, tr.speed, hl, hw)
                velocity[cid] = (tr.speed * math.cos(math.radians(yaw)), tr.speed * math.sin(math.radians(yaw)))

    def vehicles(self):
        """[(id, (x, y, vx, vy))] for the walkers' gap acceptance: every section of every tram."""
        out = []
        for tr in self.trams.values():
            ids = self._ids(tr) or [None] * len(tr.sections)
            for cid, (x, y, _, yaw) in zip(ids, tr.sections):
                r = math.radians(yaw)
                out.append((cid, (x, y, tr.speed * math.cos(r), tr.speed * math.sin(r))))
        return out

    def sources(self):
        """What the stations hear of the trams: the middle, the velocity, the length."""
        out = []
        for vid, tr in sorted(self.trams.items()):
            if tr.sections:
                x, y, z, yaw = tr.sections[len(tr.sections) // 2]
                r = math.radians(yaw)
                out.append({"id": vid, "x": round(x, 2), "y": round(y, 2), "z": round(z, 2), "l": self.o["length_m"],
                            "vx": round(tr.speed * math.cos(r), 2), "vy": round(tr.speed * math.sin(r), 2)})
        return out

    def broadcast(self, control, ticks, host_audio=None):
        """The trams' noise every 5th tick, the bells at once: to the stations and to the host's recording."""
        for se in self.sound_events:
            if control is not None:
                control.broadcast({"type": "sound_event", **se})
            if hasattr(host_audio, "sound_event"):
                host_audio.sound_event(se)
        self.sound_events.clear()
        if ticks % 5 == 0:
            src = self.sources()
            if control is not None:
                control.broadcast({"type": "tram_sounds", "sources": src})
            if host_audio is not None and getattr(host_audio, "scape", None) is not None:
                host_audio.scape.trams = src

    def log_frame(self, logger, t, frame):
        import carla
        rows = []
        for vid, tr in sorted(self.trams.items()):
            ids = self._ids(tr)
            if not ids or not tr.sections:
                continue
            x, y, z, yaw = tr.sections[0]
            c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
            rows.append((vid, "tram", TYPE, ids[0],
                         carla.Transform(carla.Location(x=x, y=y, z=z), carla.Rotation(yaw=yaw)),
                         carla.Vector3D(tr.speed * c, tr.speed * s, 0.0),
                         carla.Vector3D(tr.accel * c, tr.accel * s, 0.0)))
        logger.drone_rows(t, frame, rows)
        for name, detail in self.events:
            logger.event(t, frame, name, "", detail)
        self.events.clear()

    def summary(self):
        out = {"trams": self.n_seen, "stops_made": self.n_stops, "yields_to_walkers": self.n_yields}
        if self.priority is not None:
            out["priority"] = self.priority.summary()
        return out

    def close_actors(self):
        ids = [a.id for slot in self.slots for a in slot]
        self.slots = []
        if ids and self.client is not None:
            import carla
            try:
                self.client.apply_batch_sync([carla.command.DestroyActor(i) for i in ids], False)
            except RuntimeError:
                pass

    def close(self):
        for tr in self.trams.values():
            tr.slot = None
        self.close_actors()
        if self.f:
            self.f.close()
            self.f = None
