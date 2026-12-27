"""Emergency vehicles in a trial (the `emergency` section): an ambulance, a police car or a fire engine that drives
through SUMO's traffic with blue lights and siren, the traffic making way for it. (On the water: shiprescue.py.)

    emergency:
      vehicles:
      - {id: ambulance1, kind: ambulance, start_s: 60, from: [51.4447, 5.4712], to: [51.4391, 5.4853]}
      - {id: engine1, kind: fire, start_s: 90, route: [[...], [...], [...]], siren: false, priority: true}

    agents:
    - {id: av1, route: [...], ehmi: auto, make_way: true}      # a scripted car that makes way (MakeWay)

In SUMO each is a vehicle of class `emergency` with a type of its own (vtype_xml). `lights: true` gives it SUMO's
bluelight device (Bieker-Walz, Behrisch & Junghans 2018, "Analysis of the traffic behavior of emergency vehicles in a
microscopic traffic simulation", SUMO User Conference): vehicles ahead of it within `reaction_m` move to the sides of
their lanes and form a rescue lane (`reaction_m: 0`: nobody does), and it drives on through red lights at `red_kmh`
after looking for others (SUMO's jmDriveAfterRedTime, jmDriveRedSpeed). `lights: false`: the same vehicle as an
ordinary road user.

`priority`: the lights on its way turn green for it (SignalPriority). Nothing is skipped: the phases of the light's own
programme are cut short to `min_green_s`, its ambers and clearance phases run in full, and the green for the vehicle
is held until it has passed. The programme goes on from there, so it leaves its coordination with its neighbours.

In CARLA the bridge shows it as any SUMO vehicle, with CARLA's special lights: Special1 stays on, Special2 flashes. The
soundscape sounds the siren of a vehicle by its Special1 light, with Doppler, buildings and the cabin (two-tone, or a
wail in North America, Australia and New Zealand: soundscape.py); `siren: false` silences it.

People of the crowd (crowdpeds.py) do not step off the kerb for one that would be there within `walkers_wait_s`.

Logged: emergency.csv (every vehicle every `log_every_s`, with its distance and the siren's level at each participant)
and events: emergency_starts, emergency_arrives (or emergency_removed: SUMO took it out of a jam), siren_audible,
emergency_near, emergency_closest, emergency_priority. analyse() makes emergency_reactions.csv of them and of
frames.csv after the trial.

ASSUMED (our choices): `speed_factor` over the limit, `red_kmh`, `reaction_m`, the flash rate, every number of MakeWay
and SignalPriority. The siren counts as heard from `audible_db` dB(A) at the ear: the level comes from the soundscape's
source level, the distance, the buildings between and, in a car, its cabin, without the noise around the listener.
Left out: driving on the other side of the road beyond what SUMO's lane changing does, stopping at a scene (the vehicle
goes at the end of its route), walkers already on the road hurrying off it, and SUMO's cyclists dismounting.
"""
import csv
import math
from pathlib import Path
from xml.sax.saxutils import quoteattr

KINDS = {"ambulance": "vehicle.ford.ambulance", "police": "vehicle.dodge.charger_police_2020",
         "fire": "vehicle.carlamotors.firetruck"}         # compat.py turns them into CARLA 1.0's
COLORS = {"ambulance": "236,236,234", "police": "236,236,234", "fire": "170,20,20"}
PREFIX = "emergency_"            # the SUMO id: PREFIX + id (the bridge never hides its departure)
SUFFIX = "#"                     # its SUMO type: blueprint + SUFFIX + SUMO id (the bridge strips "#...")
DEFAULTS = {
    "vehicles": [], "reaction_m": 40.0, "speed_factor": 1.4, "red_kmh": 20.0,
    "priority": {"enabled": False, "ahead_s": 25.0, "min_green_s": 5.0, "max_hold_s": 60.0},
    "walkers_wait_s": 8.0, "audible_db": 45.0, "near_m": 50.0, "log_every_s": 0.2,
}
VEHICLE_KEYS = {"id", "kind", "vehicle", "start_s", "from", "to", "route", "lights", "siren", "priority", "color"}
SPECIAL1, SPECIAL2 = 512, 1024   # carla.VehicleLightState bits
FLASH_HZ = 2.0                   # Special2, half of the time on
LOG = ["timestamp", "frame", "vehicle", "kind", "actor_id", "pos_x", "pos_y", "yaw_deg", "speed_kmh", "lights", "siren",
       "edge", "next_light", "next_light_m", "participant", "distance_m", "siren_dba"]


def settings(tc):
    e = tc.get("emergency") or {}
    out = {**DEFAULTS, **e}
    out["priority"] = {**DEFAULTS["priority"], **(e.get("priority") or {})}
    out["vehicles"] = list(e.get("vehicles") or [])
    return out


def points_of(v):
    """The [lat, lon] points a vehicle passes: its route, or from and to."""
    return list(v.get("route") or [p for p in (v.get("from"), v.get("to")) if p])


# -- SUMO: the vehicle and its way ---------------------------------------------------------------------------------

def vtype_xml(v, s, cf="EIDM", major=0):
    """(SUMO type id, its vType): the body's size and following of its kind (drivers.py), faster than the limit and
    through red lights when its blue lights are on."""
    from . import crowdtraffic, drivers
    kind = v.get("kind", "ambulance")
    bp = crowdtraffic.for_server(v.get("vehicle") or KINDS[kind], major)
    on = v.get("lights", True)
    params = dict(drivers.LORRY if kind == "fire" else drivers.CAR)
    tid = f"{bp}{SUFFIX}{PREFIX}{v['id']}"
    extra = {"speedFactor": f"{float(s['speed_factor']):.2f}" if on else "1.00", "speedDev": "0"}
    if on:
        extra.update(jmDriveAfterRedTime="1000", jmDriveRedSpeed=f"{float(s['red_kmh']) / 3.6:.2f}", minGapLat="0.3",
                     latAlignment="arbitrary", lcSpeedGain="5", lcStrategic="1")
    dev = "" if not on or not float(s["reaction_m"]) else '<param key="has.bluelight.device" value="true"/>' \
          f'<param key="device.bluelight.reactiondist" value="{float(s["reaction_m"]):g}"/>'
    return tid, (f'<vType id="{tid}" vClass="emergency" guiShape="emergency" carFollowModel="{cf}" '
                 f'{drivers.attrs(params)} {drivers.attrs(extra)} {drivers.size_attrs(bp, "emergency")}>{dev}</vType>')


def route_edges(net, points, reach=60.0):
    """The edges of the fastest way through the points [(lat, lon), ...] for class emergency; ValueError when a point
    has no road within reach (m) or there is no way."""
    best = None
    ends = []
    for lat, lon in points:
        x, y = net.convertLonLat2XY(lon, lat)
        near = sorted(((d, e.getID()) for e, d in net.getNeighboringEdges(x, y, reach)
                       if e.allows("emergency") and e.allows("passenger") and e.getLength() > 5.0))
        if not near:
            raise ValueError(f"no road for cars within {reach:g} m of {lat:.5f}, {lon:.5f}")
        ends.append([net.getEdge(i) for _, i in near[:6]])
    # both directions of a street lie equally near: the pair of edges with the quickest way between them
    for first in ends[0]:
        edges, cost, at = [first], 0.0, first
        for cands in ends[1:]:
            legs = [(c, p) for p, c in (net.getOptimalPath(at, e, fastest=True, vClass="emergency") for e in cands[:4])
                    if p]
            if not legs:
                break
            c, p = min(legs, key=lambda q: q[0])
            edges, cost, at = edges + list(p[1:]), cost + c, p[-1]
        else:
            if len(edges) > 1 and (best is None or cost < best[0]):
                best = cost, edges
    if best is None:
        raise ValueError("no way for an emergency vehicle between its points")
    return [e.getID() for e in best[1]]


def prepare(tc, net_file, work, log=print):
    """traffic.prepare's hook: writes work/emergency.add.xml (a type and a route each) and returns its name, or None
    without vehicles; EmergencyRun puts them on the road at their start_s of trial time. A vehicle that finds no way
    stops the trial: the experiment is about it."""
    s = settings(tc)
    if not s["vehicles"]:
        return None
    import sumolib
    from . import fleet
    net = sumolib.net.readNet(str(net_file), withInternal=False, withPedestrianConnections=False)
    rows = []
    for v in sorted(s["vehicles"], key=lambda q: float(q.get("start_s", 0.0))):
        try:
            edges = route_edges(net, points_of(v))
        except ValueError as err:
            raise ValueError(f"emergency vehicle {v['id']}: {err}") from None
        tid, xml = vtype_xml(v, s, tc["traffic"].get("car_following", "EIDM"), fleet.carla_major())
        color = v.get("color") or COLORS.get(v.get("kind", "ambulance"))
        sid = PREFIX + str(v["id"])
        rows += ["  " + xml.replace("<vType ", f'<vType color="{color}" ', 1),
                 f'  <route id={quoteattr(sid)} edges="{" ".join(edges)}"/>']
        log(f"emergency: {v['id']} ({v.get('kind', 'ambulance')}) at {float(v.get('start_s', 0.0)):g} s, "
            f"{sum(net.getEdge(e).getLength() for e in edges):.0f} m"
            f"{', blue lights' if v.get('lights', True) else ', no blue lights'}")
    (Path(work) / "emergency.add.xml").write_text("<additional>\n" + "\n".join(rows) + "\n</additional>\n")
    return "emergency.add.xml"


# -- traffic lights ------------------------------------------------------------------------------------------------

def is_green(ch):
    return ch in "Gg"


def priority_step(phases, k, spent, left, link, s, held_s=0.0):
    """What to do with a light's running phase for a vehicle on link index `link`: phases [(duration, state), ...], k
    the running one, spent and left its seconds so far and to go, held_s how long this green was held already.
    Returns the seconds the phase shall still run, or None to leave it alone. A phase with an amber, or without any
    green (clearance), always runs in full; so does one that goes from it straight to another green phase (the
    programme changes streams there without an amber: only links are added)."""
    if not 0 <= k < len(phases):
        return None
    state = phases[k][1]
    if link < len(state) and is_green(state[link]):
        if left < 2.0 and held_s < float(s["max_hold_s"]):
            return 2.0                                   # a little at a time: it ends 2 s after the vehicle passed
        return None
    if any(c in "yYuU" for c in state) or not any(is_green(c) for c in state):
        return None
    if not any(is_green(st[link]) for _, st in phases if link < len(st)):
        return None                                      # it never gets a green here
    rest = max(0.0, float(s["min_green_s"]) - spent)
    return rest if rest < left - 0.05 else None


class SignalPriority:
    """Green ahead for emergency vehicles, through TraCI. step(now, vehicles) about twice a second."""

    def __init__(self, s, log=print):
        self.s, self.log = s, log
        self.logic = {}                # tls -> (programme id, phases)
        self.served = {}               # vehicle -> tls it is served at now
        self.held = {}                 # tls -> seconds this green was held
        self.events = []
        self.skipped = set()

    def _phases(self, traci, tls):
        prog = traci.trafficlight.getProgram(tls)
        got = self.logic.get(tls)
        if got is None or got[0] != prog:
            lg = next((q for q in traci.trafficlight.getAllProgramLogics(tls) if q.programID == prog), None)
            got = self.logic[tls] = (prog, [(p.duration, p.state) for p in lg.phases] if lg is not None else [])
        return got[1]

    def step(self, traci, now, vehicles):
        for sid in vehicles:
            try:
                ahead = traci.vehicle.getNextTLS(sid)
                speed = max(traci.vehicle.getSpeed(sid), 5.0)
            except traci.TraCIException:
                self.served.pop(sid, None)
                continue
            if not ahead or ahead[0][2] / speed > float(self.s["ahead_s"]):
                self.served.pop(sid, None)
                continue
            tls, link, dist = ahead[0][0], int(ahead[0][1]), float(ahead[0][2])
            if any(q != sid and t == tls for q, t in self.served.items()):
                continue                                 # another one is served here first
            phases = self._phases(traci, tls)
            if len(phases) < 2:                          # recorded or live states set one by one (signaldata.py)
                if tls not in self.skipped:
                    self.skipped.add(tls)
                    self.log(f"emergency: no priority at {tls}, its states come from real data")
                continue
            if self.served.get(sid) != tls:
                self.served[sid], self.held[tls] = tls, 0.0
                self.events.append(("emergency_priority", sid, f"{sid[len(PREFIX):]} at {tls}, {dist:.0f} m ahead"))
            left = traci.trafficlight.getNextSwitch(tls) - now
            spent = traci.trafficlight.getSpentDuration(tls)
            to = priority_step(phases, traci.trafficlight.getPhase(tls), spent, left, link, self.s, self.held[tls])
            if to is not None:
                if to > left:
                    self.held[tls] += to - left
                traci.trafficlight.setPhaseDuration(tls, to)


# -- making way ----------------------------------------------------------------------------------------------------

MAKE_WAY = {
    "hear_m": 120.0,             # reacts to one coming up from behind within this, ...
    "stop_m": 45.0,              # ... stands once it is this near (or as far aside as she gets), ...
    "slow_kmh": 20.0,            # ... at most this fast on the way to the side
    "offset_m": "auto",          # how far to the side: auto = to EDGE_M from the lane's edge
    "clear_m": 12.0,             # goes on once it is this far ahead ...
    "wait_s": 1.5,               # ... for this long
    "cross_s": 7.0,              # stops for one that crosses its way ahead within this
    "give_up_s": 25.0,           # goes on when the emergency vehicle has stood still behind it this long
    "state": "making_way",       # the eHMI state while it does (`ehmi: auto`)
}
EDGE_M = 0.1
OFFSET_RATE = 0.6                # m/s sideways
SIDE_M = 7.0                     # behind: at most this far to the side of the car's line (its road's lanes)


def make_way_settings(value):
    if not value:
        return None
    return {**MAKE_WAY, **(value if isinstance(value, dict) else {})}


def meets(me, ev, s):
    """How the emergency vehicle ev meets the car me (x, y, yaw in deg, vx, vy; CARLA): ("behind", m behind), ("passed",
    m ahead: it went by), ("crossing", m to where it crosses the car's line) or None."""
    c, si = math.cos(math.radians(me[2])), math.sin(math.radians(me[2]))
    dx, dy = ev[0] - me[0], ev[1] - me[1]
    fwd, side = dx * c + dy * si, -dx * si + dy * c
    turn = (ev[2] - me[2] + 180.0) % 360.0 - 180.0
    v_ev = math.hypot(ev[3], ev[4])
    if abs(turn) < 50.0:
        if fwd < 0.0 and -fwd < s["hear_m"] and abs(side) < SIDE_M + 0.15 * -fwd:       # wider far back: a bend
            return "behind", -fwd
        if 0.0 <= fwd < s["hear_m"] and abs(side) < SIDE_M:
            return "passed", fwd
        return None
    if abs(turn) > 130.0 or v_ev < 1.0:
        return None                                      # oncoming, or standing
    # its line meets the car's `ahead` m ahead, `far` m from it on its own way
    s_turn = math.sin(math.radians(turn))
    far = -side / s_turn
    ahead = fwd + far * math.cos(math.radians(turn))
    v_me = max(math.hypot(me[3], me[4]), 3.0)
    if far > -8.0 and far / v_ev < s["cross_s"] and 0.0 < ahead and ahead / v_me < s["cross_s"] + 2.0:
        return "crossing", ahead
    return None


class MakeWay:
    """What a scripted car does for emergency vehicles: step() each tick returns None (drive on) or {"stop": bool,
    "gap": metres to stop within or None, "limit_kmh", "offset": m aside (+ right)}; `offset` runs back to 0 after."""

    def __init__(self, value, lane_m=3.25, width_m=1.9, lefthand=False):
        self.s = make_way_settings(value)
        room = max(0.0, (lane_m - width_m) / 2.0 - EDGE_M)
        want = room if self.s["offset_m"] == "auto" else float(self.s["offset_m"])
        self.width, self.sign = width_m, -1.0 if lefthand else 1.0
        self.aside = self.sign * want
        self.offset = 0.0
        self.why = None                                  # behind | crossing, while it makes way
        self.who = None
        self.since_clear = None
        self.stood = {}                                  # vehicle -> since when it stands behind the car
        self.given_up = set()
        self.events = []

    def step(self, t, dt, me, sirens, in_junction=False, lane_m=None):
        """sirens: {id: (x, y, yaw, vx, vy)} of the emergency vehicles with their lights on; lane_m: the width of the
        car's lane here."""
        s, found = self.s, None
        if lane_m and self.s["offset_m"] == "auto":
            self.aside = math.copysign(max(0.0, (lane_m - self.width) / 2.0 - EDGE_M), self.sign)
        for vid, ev in sirens.items():
            hit = meets(me, ev, s)
            if hit is None or vid in self.given_up:
                continue
            kind, d = hit
            if kind == "behind":
                if math.hypot(ev[3], ev[4]) < 0.5 and d < s["stop_m"]:
                    since = self.stood.setdefault(vid, t)
                    if t - since > s["give_up_s"]:       # it stands there itself: no use in standing before it
                        self.given_up.add(vid)
                        self.events.append(("agent_drives_on", f"{vid} stands behind it"))
                        continue
                else:
                    self.stood.pop(vid, None)
            if kind == "passed" and not (self.why and vid == self.who and d < s["clear_m"]):
                continue
            if found is None or d < found[1]:
                found = (kind, d, vid)
        if found is not None:
            kind, d, vid = found
            if self.why is None:
                self.events.append(("agent_makes_way", f"for {vid}, {kind} {d:.0f} m"))
            self.why, self.who, self.since_clear = ("behind" if kind == "passed" else kind), vid, None
        elif self.why is not None:
            self.since_clear = t if self.since_clear is None else self.since_clear
            if t - self.since_clear >= s["wait_s"]:
                self.events.append(("agent_way_made", f"{self.who} has passed"))
                self.why = self.who = self.since_clear = None
        moving = math.hypot(me[3], me[4]) > 0.3
        goal = self.aside if self.why == "behind" and not in_junction else 0.0
        if moving:                                       # a standing car does not move sideways
            self.offset += max(-OFFSET_RATE * dt, min(OFFSET_RATE * dt, goal - self.offset))
        if self.why is None:
            return None
        if self.why == "crossing":
            d = found[1] if found else None
            gap = max(0.0, d - 8.0) if d is not None else 0.0      # short of its line, half a lane and a car's front
            return {"stop": not in_junction, "gap": gap, "limit_kmh": s["slow_kmh"], "offset": self.offset}
        near = found is None or found[0] == "passed" or found[1] < s["stop_m"]
        aside = abs(self.offset - self.aside) < 0.1
        stop = not in_junction and near and (aside or found is None or found[0] == "passed" or found[1] < 15.0)
        return {"stop": stop, "gap": None, "limit_kmh": s["slow_kmh"], "offset": self.offset}


def walker_waits(a, b, sirens, wait_s):
    """Whether a walker at a stays there instead of stepping out towards b: an emergency vehicle would be there within
    wait_s, or stands within 6 m of the way across."""
    mx, my = (a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0
    half = math.dist(a, b) / 2.0
    for ev in sirens.values():
        dx, dy = mx - ev[0], my - ev[1]
        d, v = math.hypot(dx, dy), math.hypot(ev[3], ev[4])
        if d < half + 6.0:
            return True
        if v < 1.0 or d > wait_s * v + half:
            continue
        if (dx * ev[3] + dy * ev[4]) / (d * v) > 0.5:    # it comes this way, give or take 60 deg: streets bend
            return True
    return False


# -- hearing it ----------------------------------------------------------------------------------------------------

def siren_level(ev, ear, buildings=None, in_car=False, lw_dba=125.0):
    """The siren's level (dB(A)) at an ear (x, y, z): the soundscape's sound power (`sound.siren_lw_dba`) at 1 kHz,
    where most of its A-weighted sound is, over the distance, behind buildings (soundgeo) and in a car's cabin."""
    from . import acoustics as ac
    src = (ev[0], ev[1], ear[2] + 1.0)
    d = max(1.0, math.dist(src, ear))
    level = lw_dba - 11.0 - 20.0 * math.log10(d) - 0.005 * d      # about 5 dB/km of air absorption at 1 kHz
    if buildings is not None:
        try:
            level -= float(buildings.occlusion(src, ear)[0][4])
        except Exception:  # noqa: BLE001 - a refinement
            pass
    return level - (float(ac.CABIN_IL[4]) if in_car else 0.0)


# -- in a trial ----------------------------------------------------------------------------------------------------

def ears(parts):
    """[(role, (x, y, z), in a car)] of the participants on the road (not drone pilots and ships' crews)."""
    out = []
    for p in parts:
        if p.kind in ("driver", "pedestrian", "av_passenger"):
            loc = p.actor.get_location()
            out.append((p.role, (loc.x, loc.y, loc.z + 1.2), p.kind != "pedestrian"))
    return out


class EmergencyRun:
    """run.py's hook: sumo_step() where TraCI may be called, then step() each tick."""

    def __init__(self, tc, mdir, out, log=print):
        self.s, self.log = settings(tc), log
        self.specs = {PREFIX + str(v["id"]): v for v in self.s["vehicles"]}
        self.lw = float((tc.get("sound") or {}).get("siren_lw_dba", 125.0))
        pri = [sid for sid, v in self.specs.items() if v.get("priority", self.s["priority"]["enabled"])
               and v.get("lights", True)]
        self.priority, self.pri = SignalPriority(self.s["priority"], log) if pri else None, set(pri)
        self.buildings = None
        try:
            from .soundgeo import Buildings
            self.buildings = Buildings.from_map(Path(mdir), log=lambda m: None)
        except Exception as err:  # noqa: BLE001 - levels without buildings
            log(f"emergency: siren levels without buildings ({type(err).__name__}: {err})")
        self.sirens = {}               # sumo id -> (x, y, yaw, vx, vy): with their lights on, for whoever makes way
        self.now = {}                  # sumo id -> what TraCI said last
        self.pending = sorted((float(v.get("start_s", 0.0)), sid) for sid, v in self.specs.items())
        self.seen, self.gone = {}, set()                 # sumo id -> CARLA id once shown; off the road
        self.away = {}                                   # sumo id -> (since when, edge): SUMO may only teleport it
        self.ends, self.arrived = {}, set()              # sumo id -> its route's last edge; those that got there
        self.silent = {}               # CARLA id -> when the stations were told that its siren is off
        self.heard, self.near, self.least, self.done = set(), set(), {}, set()
        self.events = []
        self.n = 0
        self._tr = -1e9
        self._log_t = -1e9
        self.f = open(Path(out) / "emergency.csv", "w", newline="")
        self.w = csv.writer(self.f, delimiter=";")
        self.w.writerow(LOG)

    def _depart(self, traci, t):
        while self.pending and t >= self.pending[0][0]:
            _, sid = self.pending.pop(0)
            tid = next(q for q in traci.vehicletype.getIDList() if q.endswith(SUFFIX + sid))
            traci.vehicle.add(sid, sid, typeID=tid, departLane="best", departSpeed="max")

    def sumo_step(self, t):
        """TraCI: the vehicles due at trial time t depart, what the others do, and the lights for them."""
        import traci
        now = traci.simulation.getTime()
        self._depart(traci, t)
        if now - self._tr < 0.2 - 1e-6:
            return
        self._tr = now
        there = set(traci.vehicle.getIDList()) & set(self.specs)
        for sid in list(self.now):
            if sid not in there:
                self.away[sid] = now, self.now.pop(sid)[3]
        for sid, (since, edge) in list(self.away.items()):
            if sid in there:
                del self.away[sid]
            elif edge == self.ends[sid] or now - since > 60.0:
                del self.away[sid]
                self.gone.add(sid)
                if edge == self.ends[sid]:
                    self.arrived.add(sid)
                    self.events.append(("emergency_arrives", sid, sid[len(PREFIX):]))
                else:                                    # SUMO took it off: stuck in a jam for too long
                    self.events.append(("emergency_removed", sid, f"{sid[len(PREFIX):]} by SUMO on {edge}"))
        for sid in there:
            if sid not in self.ends:
                self.ends[sid] = traci.vehicle.getRoute(sid)[-1]
                self.events.append(("emergency_starts", sid, f"{sid[len(PREFIX):]} "
                                                             f"{self.specs[sid].get('kind', 'ambulance')}"))
            tls = traci.vehicle.getNextTLS(sid)
            self.now[sid] = (traci.vehicle.getPosition(sid), traci.vehicle.getAngle(sid), traci.vehicle.getSpeed(sid),
                             traci.vehicle.getRoadID(sid), tls[0] if tls else None, traci.vehicle.getLength(sid))
        if self.priority is not None:
            self.priority.step(traci, now, sorted(self.pri & there))
            self.events += self.priority.events
            self.priority.events = []

    def poses(self, offset):
        """{sumo id: (x, y, yaw, vx, vy)} in CARLA's frame, the body's middle."""
        out = {}
        for sid, ((x, y), angle, v, _edge, _tls, length) in self.now.items():
            yaw = angle - 90.0                           # SUMO: clockwise from north, at the front bumper
            c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
            out[sid] = (x - offset[0] - c * length / 2, -(y - offset[1]) - s * length / 2,
                        (yaw + 180.0) % 360.0 - 180.0, v * c, v * s)
        return out

    def holds_walker(self, a, b):
        """crowdpeds.CrowdSim.sirens."""
        return bool(self.sirens) and walker_waits(a, b, self.sirens, float(self.s["walkers_wait_s"]))

    def step(self, t, frame, offset, sumo2carla, carla_sim, parts, logger, send_sound=lambda se: None):
        """After the tick: the flashing lights, who hears and sees it, the log. parts: [(role, (x, y, z), in a car)]."""
        poses = self.poses(offset)
        self.sirens = {k: p for k, p in poses.items() if self.specs[k].get("lights", True)}
        self.n += 1
        for sid in poses:
            cid = sumo2carla.get(sid)
            if cid is None:
                continue
            if self.seen.get(sid) != cid:
                self.seen[sid] = cid
                self.silent.pop(cid, None)
            if self.specs[sid].get("lights", True):
                self._flash(carla_sim, cid, t)
            siren = bool(self.specs[sid].get("siren", True)) and self.specs[sid].get("lights", True)
            if t - self.silent.get(cid, -1e9) >= 5.0:    # again and again: a station may have joined late
                self.silent[cid] = t
                send_sound({"name": "siren", "actor_id": cid, "kind": "on" if siren else "off"})
        rows = []
        for sid, p in poses.items():
            siren = bool(self.specs[sid].get("siren", True)) and self.specs[sid].get("lights", True)
            for role, ear, in_car in parts or [("", None, False)]:
                d = lv = None
                if ear is not None:
                    d = math.hypot(p[0] - ear[0], p[1] - ear[1])
                    if siren and (self.n % 10 == 1 or t - self._log_t >= float(self.s["log_every_s"])):
                        lv = siren_level(p, ear, self.buildings, in_car, self.lw)
                    self._meets(sid, role, d, lv)
                rows.append((sid, p, siren, role, d, lv))
        if t - self._log_t >= float(self.s["log_every_s"]) - 1e-6:
            self._log_t = t
            for sid, p, siren, role, d, lv in rows:
                v = self.specs[sid]
                _, _, speed, edge, tls, _ = self.now[sid]
                self.w.writerow([f"{t:.3f}", frame, v["id"], v.get("kind", "ambulance"), sumo2carla.get(sid, ""),
                                 f"{p[0]:.2f}", f"{p[1]:.2f}", f"{p[2]:.1f}", f"{3.6 * speed:.1f}",
                                 int(v.get("lights", True)), int(siren), edge, tls[3] if tls else "",
                                 f"{tls[2]:.1f}" if tls else "", role, "" if d is None else f"{d:.1f}",
                                 "" if lv is None else f"{lv:.1f}"])
        for name, sid, detail in self.events:
            logger.event(t, frame, name, self.seen.get(sid, ""), detail)
        self.events.clear()

    def _meets(self, sid, role, d, lv):
        key, name = (sid, role), sid[len(PREFIX):]
        if lv is not None and lv >= float(self.s["audible_db"]) and key not in self.heard:
            self.heard.add(key)
            self.events.append(("siren_audible", sid, f"{role} {name} {lv:.0f} dB(A) at {d:.0f} m"))
        if d < float(self.s["near_m"]) and key not in self.near:
            self.near.add(key)
            self.events.append(("emergency_near", sid, f"{role} {name} {d:.0f} m"))
        if key not in self.near or key in self.done:
            return
        self.least[key] = min(d, self.least.get(key, math.inf))
        if d > self.least[key] + 5.0:
            self.done.add(key)
            self.events.append(("emergency_closest", sid, f"{role} {name} {self.least[key]:.1f} m, going away"))

    @staticmethod
    def _flash(carla_sim, cid, t):
        """Special1 steady (the soundscape's siren follows it), Special2 flashing; the bridge keeps both bits."""
        old = int(carla_sim.current_lights(cid))
        new = (old | SPECIAL1) & ~SPECIAL2
        if (t * FLASH_HZ) % 1.0 < 0.5:
            new |= SPECIAL2
        if new != old:
            import carla
            state = carla.VehicleLightState(new)
            carla_sim._lights[cid] = state
            carla_sim.queue(carla.command.SetVehicleLightState(cid, state))

    def close(self):
        self.f.close()


def make(tc, mdir, out, log=print):
    return EmergencyRun(tc, mdir, out, log) if settings(tc)["vehicles"] else None


# -- analysis (analysis.py) ------------------------------------------------------------------------------------------

REACTION = ["trial", "participant", "vehicle", "kind", "siren", "t_audible", "t_near", "t_closest", "min_distance_m",
            "from_behind",                               # it was behind the participant when first near
            "speed_before_kmh", "min_speed_kmh", "speed_reduction_kmh",      # 3 s before the reaction window; within it
            "t_first_brake", "brake_after_audible_s", "brake_at_distance_m",
            "lateral_move_m"]                            # largest move to the right (+) or left of the line they had
#                                                          when it was near; empty when the road or the walk turned
WINDOW_S = 5.0                   # the reaction is looked for until this long after the closest moment
BRAKE_PEDAL, BRAKE_DECEL = 0.05, 1.0      # a pedal pressed further, or slowing harder than this (m/s^2)


def reaction(tr, ev_t, ev_xy, t_audible=None, near_m=50.0, brake=None):
    """The reaction of one participant (an analysis.Track) to one emergency vehicle at ev_xy (n x 2) at times ev_t;
    brake: the pedal at tr.t, if there is one. None when it never came within near_m."""
    import numpy as np
    if len(ev_t) < 2 or len(tr.t) < 2:
        return None
    on = (tr.t >= ev_t[0]) & (tr.t <= ev_t[-1])
    if on.sum() < 2:
        return None
    t = tr.t[on]
    ex, ey = np.interp(t, ev_t, ev_xy[:, 0]), np.interp(t, ev_t, ev_xy[:, 1])
    d = np.hypot(ex - tr.x[on], ey - tr.y[on])
    near = np.flatnonzero(d < near_m)
    if not len(near):
        return None
    i0, ic = near[0], int(np.argmin(d))
    t_near, t_c = float(t[i0]), float(t[ic])
    t0 = min(t_near, t_audible) if t_audible is not None else t_near
    win = (tr.t >= t0) & (tr.t <= t_c + WINDOW_S)
    before = (tr.t >= t0 - 3.0) & (tr.t < t0)
    v0 = float(tr.speed[before].mean()) if before.any() else float(tr.speed[win][0])
    vmin = float(tr.speed[win].min())
    out = {"t_audible": t_audible, "t_near": round(t_near, 2), "t_closest": round(t_c, 2),
           "min_distance_m": round(float(d[ic]), 1), "speed_before_kmh": round(3.6 * v0, 1),
           "min_speed_kmh": round(3.6 * vmin, 1), "speed_reduction_kmh": round(3.6 * max(0.0, v0 - vmin), 1)}
    j = int(np.searchsorted(tr.t, t_near))
    c, s = math.cos(tr.yaw[j]), math.sin(tr.yaw[j])
    out["from_behind"] = int((ex[i0] - tr.x[j]) * c + (ey[i0] - tr.y[j]) * s < 0.0)
    k = np.flatnonzero(win)
    if brake is not None:
        pressed = k[np.nan_to_num(brake[k]) > BRAKE_PEDAL]
    else:                                                # the speed's fall over half a second
        back = np.searchsorted(tr.t, tr.t[k] - 0.5).clip(0)
        fall = (tr.speed[back] - tr.speed[k]) / np.maximum(tr.t[k] - tr.t[back], 1e-3)
        pressed = k[fall > BRAKE_DECEL]
    if len(pressed) and v0 > 0.5:
        tb = float(tr.t[pressed[0]])
        out.update(t_first_brake=round(tb, 2), brake_at_distance_m=round(float(np.interp(tb, t, d)), 1),
                   brake_after_audible_s=None if t_audible is None else round(tb - t_audible, 2))
    m = (tr.t >= t_near) & (tr.t <= t_c + 1.0)
    turn = np.abs(np.degrees(np.angle(np.exp(1j * (tr.yaw[m] - tr.yaw[j])))))
    if turn.max(initial=0.0) < 15.0:
        side = -(tr.x[m] - tr.x[j]) * s + (tr.y[m] - tr.y[j]) * c
        out["lateral_move_m"] = round(float(side[int(np.argmax(np.abs(side)))]), 2)
    return out


def _pedals(trial_dir, roles):
    """role -> {time: brake} from frames.csv, for the participants with a pedal."""
    out = {}
    with open(Path(trial_dir) / "frames.csv", newline="") as f:
        for r in csv.DictReader(f, delimiter=";"):
            if r.get("role") in roles and r.get("brake") not in (None, ""):
                out.setdefault(r["role"], {})[int(r["frame"])] = float(r["brake"])
    return out


def analyse(trial_dir, tracks, events, out, trial=""):
    """analysis.py's hook: emergency_reactions.csv, one row per participant and emergency vehicle that came near;
    returns the lines to print."""
    import numpy as np
    path = Path(trial_dir) / "emergency.csv"
    if not path.exists():
        return []
    ways, info = {}, {}
    with open(path, newline="") as f:
        for r in csv.DictReader(f, delimiter=";"):
            ways.setdefault(r["vehicle"], {})[float(r["timestamp"])] = (float(r["pos_x"]), float(r["pos_y"]))
            info[r["vehicle"]] = r["kind"], int(r["siren"])
    parts = [tr for tr in tracks.values() if tr.kind == "participant" or tr.role and tr.kind in
             ("driver", "pedestrian", "cyclist")]
    pedal = _pedals(trial_dir, {p.role for p in parts})
    heard = {}
    for t, _, name, _, detail in events:
        if name == "siren_audible":
            role, vid = detail.split()[:2]
            heard.setdefault((role, vid), t)
    rows, lines = [], []
    for vid, way in ways.items():
        ts = np.array(sorted(way))
        xy = np.array([way[q] for q in ts])
        for p in parts:
            b = pedal.get(p.role)
            brake = np.array([b.get(int(k), math.nan) for k in p.frame]) if b else None
            r = reaction(p, ts, xy, heard.get((p.role, vid)), brake=brake)
            if r is None:
                continue
            rows.append({"trial": trial, "participant": p.role, "vehicle": vid, "kind": info[vid][0],
                         "siren": info[vid][1], **r})
            lines.append(f"{p.role} and {vid}: closest {r['min_distance_m']} m, "
                         f"{r['speed_before_kmh']} -> {r['min_speed_kmh']} km/h"
                         + (f", first brake {r['brake_after_audible_s']} s after the siren was heard"
                            if r.get("brake_after_audible_s") is not None else ""))
    with open(Path(out) / "emergency_reactions.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=REACTION, delimiter=";", extrasaction="ignore")
        w.writeheader()
        for r in rows:
            w.writerow({k: "" if r.get(k) is None else r[k] for k in REACTION})
    return lines


# -- config checks (validate.py) -------------------------------------------------------------------------------------

def _number(v, lo=0.0, above=False):
    return isinstance(v, (int, float)) and not isinstance(v, bool) and (v > lo if above else v >= lo)


def check_config(tc, where, duration, error, warn, points):
    e = tc.get("emergency") or {}
    s = settings(tc)
    w = f"{where} emergency"
    if e and not isinstance(e.get("vehicles") or [], list):
        error(f"{w} vehicles", "needs a list")
        return
    for k in ("reaction_m", "red_kmh", "walkers_wait_s", "near_m", "log_every_s"):
        if not _number(s[k], above=k in ("near_m", "log_every_s")):
            error(f"{w} {k}", f"{s[k]!r} is not a number above 0")
    if not _number(s["speed_factor"], 0.99) or s["speed_factor"] > 2.0:
        error(f"{w} speed_factor", "must be from 1 (the limit) to 2")
    if not _number(s["audible_db"]):
        error(f"{w} audible_db", "must be dB(A)")
    for k in ("ahead_s", "min_green_s", "max_hold_s"):
        if not _number(s["priority"][k], above=True):
            error(f"{w} priority {k}", "must be above 0")
    if _number(s["priority"]["min_green_s"]) and s["priority"]["min_green_s"] < 4.0:
        warn(f"{w} priority min_green_s", "under 4 s a stream that has just got its green sees amber at once")
    ids = []
    for i, v in enumerate(s["vehicles"]):
        wv = f"{w} vehicles[{i}]"
        if not isinstance(v, dict):
            error(wv, "needs a mapping")
            continue
        for k in sorted(set(v) - VEHICLE_KEYS):
            error(wv, f"unknown key {k!r} ({', '.join(sorted(VEHICLE_KEYS))})")
        vid = str(v.get("id") or "")
        if not vid or not all(ch.isalnum() or ch in "_-" for ch in vid):
            error(wv, "needs an id of letters, digits, _ and -")
        ids.append(vid)
        if v.get("kind", "ambulance") not in KINDS:
            error(f"{wv} kind", f"{v['kind']!r} is not {', '.join(KINDS)}")
        if not _number(v.get("start_s", 0.0)):
            error(f"{wv} start_s", "must be 0 or more")
        elif duration and v.get("start_s", 0.0) >= duration:
            warn(f"{wv} start_s", "after the trial's end")
        if v.get("route") and (v.get("from") or v.get("to")):
            error(wv, "a route, or from and to, not both")
        if len(points_of(v)) < 2:
            error(wv, "needs from and to, or a route of at least two [lat, lon] points")
        else:
            points(f"{wv} route", points_of(v), "car")
        for k in ("lights", "siren", "priority"):
            if k in v and not isinstance(v[k], bool):
                error(f"{wv} {k}", "is true or false")
        if v.get("siren") is True and v.get("lights") is False:
            error(wv, "a siren goes with blue lights (lights: true)")
        if v.get("priority") is True and v.get("lights") is False:
            error(wv, "priority goes with blue lights (lights: true)")
    if len(set(ids)) != len(ids):
        error(f"{w} vehicles", "ids are not unique")
    states = (tc.get("ehmi") or {}).get("states")
    for a in tc.get("agents") or []:
        if not isinstance(a, dict) or not a.get("make_way"):
            continue
        wa = f"{where} agent {a.get('id')} make_way"
        if a.get("kind", "car") != "car":
            error(wa, "is for a car")
        if a["make_way"] is not True and not isinstance(a["make_way"], dict):
            error(wa, "is true or a mapping")
            continue
        m = make_way_settings(a["make_way"])
        for k in sorted(set(m) - set(MAKE_WAY)):
            error(wa, f"unknown key {k!r} ({', '.join(MAKE_WAY)})")
        for k in MAKE_WAY:
            if k == "state" or k == "offset_m" and m[k] == "auto":
                continue
            if not _number(m[k], above=k != "offset_m"):
                error(f"{wa} {k}", "must be a number above 0")
        if a.get("ehmi") == "auto" and states and m["state"] not in states:
            error(wa, f"shows the eHMI state {m['state']!r}, which ehmi.states does not define")
        if not s["vehicles"]:
            warn(wa, "no emergency.vehicles in this trial")
