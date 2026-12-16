"""The SUMO driver: a participant's car on autopilot driven by SUMO, mirrored into CARLA like SUMO's own traffic.

The test autopilot (CARLA's BasicAgent on random lanes, inputs.Autopilot) steers by CARLA's waypoints with its own
controller and checks only vehicles and (SUMO's) lights. On the OSM-derived junctions it cut diagonally across
(BasicAgent picks a random junction path and its local planner cuts the corner of the first waypoint it has passed),
ran over islands into scenery (a YIELD sign on the Eindhoven rush-hour clip) and stood there until the runner put it
back on a lane; SUMO's vehicles knew it only through moveToXY (no route, so no right of way at junctions: a bus
crossed close in front). Driven by SUMO instead it follows SUMO's lanes and junction paths with the same car-following
(EIDM), junction, signal and lane-change rules as the traffic (drivers.py), yields to the CARLA walkers like it
(yielding.py), and the bridge moves its CARLA car with physics on (bridge/animate.py), so its wheels turn and steer.

Pace: participant `speed_kmh` caps the car's (or bike's) speed, e.g. a cyclist at the place's measured cycling speed.

Route: participant `route: [[lat, lon], ...]` (via points, in order: SUMO's shortest path through the nearest edge
of each) or `destination: {lat, lon}`; without them a random destination 600-1500 m away, and when a route nears its
end a new random destination (the car never arrives, so it never leaves CARLA). `hold` (film.py): the car is put into
SUMO only when the hold ends, at its spawn lane (the traffic built up meanwhile does not queue behind a parked car);
until then the CARLA car waits below the road. SUMO inserts a car only where it fits, so the driver clears the
insertion spot of SUMO's own vehicles first and, while SUMO still keeps it pending, clears a longer stretch, then lets
SUMO pick a free place on the lane, then any lane of the edge (egostart.py; 2026-11-29: a bike standing on the spot
kept the twin_eindhoven ego 29 m under the road for a whole clip). `ready` says when SUMO drives it.
A hold can instead name a moment at the car's next signal: `{arrive: red, after_s: 3}` releases the car so that it
reaches the first signalised link on its route that many seconds after its light turns red (egostart.arrival_release:
the programme SUMO runs, read ahead from its current phase, and the drive there from standstill at the vehicle type's
acceleration and comfortable deceleration up to the lanes' speed): it drives up, gets the red, stops at the stop line
at the head of the queue (the green before cleared it) and waits there until its green, as at any light (standing
still: egostart.stop_hold ends SUMO's creep to the line). `not_before_s`
keeps the release from coming earlier (traffic builds up first); without a signal on the route the hold ends then.

The CARLA car does not copy SUMO's pose: it drives a smoothed copy of it (bridge/animate.PathSmoother, the gentle
participant limits: 3 m/s^2 lateral, a slow steering rate, up to 8 m off SUMO's path for a moment), so a kink or a
sideways jump in a SUMO junction lane (Eindhoven rush hour: 8 m across in an 8.8 m junction, 22 m/s^2) is driven as
a curve; the nets avoid such lanes too (netsmooth.py).

Keyboard and wheel participants are unchanged. simulation.autopilot: sumo (default) | carla picks this or BasicAgent
for `input: autopilot`; a participant's own `autopilot:` wins.
"""
import math
import random

import carla
import traci

from . import egostart, levels
from .egostart import arrival_release, drive_time, red_onsets, stop_hold
from .drivers import ego_width, vehicle_class  # noqa: F401 - vehicle_class: also sumodriver.vehicle_class

STUCK_S = 10.0      # standing this long where its route cannot go on from its lane: take another road


def sumo_xy(offset, x, y):
    """CARLA (x, y) -> SUMO net (x, y) (bridge_helper: CARLA = SUMO - offset, y flipped)."""
    return x + offset[0], offset[1] - y


def lane_heading(lane, pos):
    """SUMO heading (deg, CARLA convention: 0 = +x, clockwise positive as y points south) of a lane at pos."""
    shape = lane.getShape()
    acc = 0.0
    for (x0, y0), (x1, y1) in zip(shape, shape[1:]):
        seg = math.hypot(x1 - x0, y1 - y0)
        if acc + seg >= pos or (x1, y1) == shape[-1]:
            return math.degrees(math.atan2(-(y1 - y0), x1 - x0))
        acc += seg
    return 0.0


def pick_lane(net, x, y, yaw=None, vclass="passenger", radius=25.0, z=None):
    """(lane, position) of the SUMO lane nearest to SUMO (x, y) that `vclass` may use and (yaw given) runs within
    60 deg of the CARLA yaw, or None. z given (the car's height, or the level of the route so far): lanes higher or
    lower than the nearest-in-height one cost their extra height as distance (levels.py), so on a stacked road the
    car's own level wins; nets without heights rank as before."""
    cands = []
    for lane, dist in net.getNeighboringLanes(x, y, radius):
        if not lane.allows(vclass) or lane.getEdge().getFunction() == "internal":
            continue
        pos, _ = lane.getClosestLanePosAndDist((x, y))
        diff = abs((lane_heading(lane, pos) - yaw + 180.0) % 360.0 - 180.0) if yaw is not None else 0.0
        if diff > 60.0:
            continue
        cands.append((dist + diff / 30.0, lane, pos, levels.lane_z(lane, pos)))
    if not cands:
        return None
    keys = levels.level_keys([(c[0], c[3]) for c in cands], z)
    best = min(range(len(cands)), key=lambda i: keys[i])
    return cands[best][1], cands[best][2]


def first_signal(net, route, lane, pos):
    """(tls id, link indices, distance m from lane/pos to the stop line) of the first signalised connection along
    route (edge ids, starting with lane's edge), or None. The link indices are those of every lane of that edge
    towards the next route edge (the car may take any)."""
    dist = lane.getLength() - pos
    for k, eid in enumerate(route):
        edge = net.getEdge(eid)
        if k:
            dist += edge.getLength()
        if k + 1 >= len(route):
            return None
        nxt = net.getEdge(route[k + 1])
        links, tls = [], None
        for conn in edge.getConnections(nxt) if hasattr(edge, "getConnections") else []:
            if conn.getTLSID():
                tls = tls or conn.getTLSID()
                if conn.getTLSID() == tls and conn.getTLLinkIndex() >= 0:
                    links.append(conn.getTLLinkIndex())
        if tls and links:
            return tls, sorted(set(links)), dist
    return None


def plan_route(net, start_edge, vias, vclass="passenger"):
    """Edge ids from start_edge through the via edges in order (SUMO's shortest paths), or None when one leg has
    no path."""
    edges, here = [start_edge.getID()], start_edge
    for via in vias:
        if via.getID() == here.getID():
            continue
        path, _ = net.getShortestPath(here, via, vClass=vclass)
        if not path:
            return None
        edges += [e.getID() for e in path[1:]]
        here = via
    return edges


def drivable_lane(net, x, y, rng, yaw=None, vclass="passenger", radius=80.0, z=None):
    """(lane, position, route) of the nearest lane within radius of SUMO (x, y) from which a random destination
    can be reached, or None: a spawn lane can be a dead end (Salamanca's Plaza Mayor: a 16 m edge with no way
    out, so the car arrived at once and stood still). Lanes within 60 deg of yaw first, then any heading."""
    cands = []
    for lane, dist in net.getNeighboringLanes(x, y, radius):
        if not lane.allows(vclass) or lane.getEdge().getFunction() == "internal":
            continue
        pos, _ = lane.getClosestLanePosAndDist((x, y))
        diff = abs((lane_heading(lane, pos) - yaw + 180.0) % 360.0 - 180.0) if yaw is not None else 0.0
        cands.append((diff > 60.0, dist + (abs(levels.lane_z(lane, pos) - z) if z is not None else 0.0), lane, pos))
    seen = set()
    for _, _, lane, pos in sorted(cands, key=lambda c: (c[0], c[1])):
        edge = lane.getEdge()
        if edge.getID() in seen:
            continue
        seen.add(edge.getID())
        route = random_destination(net, edge, rng, vclass, tries=12)
        if route:
            return lane, pos, route
    return None


def start_lane(net, x, y, yaw, rng, vclass="passenger", z=None):
    """(lane, position, moved) of the SUMO driver's start: the lane nearest SUMO (x, y) running within 60 deg of the
    spawn's yaw (25 m, then 60 m), or else (moved True) the nearest lane within 60 m the car may use, any heading,
    that leads somewhere: CARLA's spawn lane may run a way SUMO's cars may not go (a contraflow bus lane, a one-way
    street's other side), and CARLA's BasicAgent, left to drive there, went 1.7 m over the kerb for 6 s past a
    walker (lyon_night_rain 2026-12-13). None: no lane at all."""
    got = (pick_lane(net, x, y, yaw, vclass=vclass, z=z)
           or pick_lane(net, x, y, yaw, vclass=vclass, radius=60.0, z=z))
    if got is not None:
        return got[0], got[1], False
    alt = drivable_lane(net, x, y, rng, None, vclass=vclass, radius=60.0, z=z)
    return (alt[0], alt[1], True) if alt is not None else None


def has_u_turn(path):
    """Whether a path (sumolib edges) turns back onto the road it came on (an edge followed by the edge between the
    same two junctions the other way): at a dead end SUMO's turnaround lane swings round beyond the road's surface
    (Zurich HB twin: the participant's car turned through a building for 4 s at -231 -> 231)."""
    try:
        return any(b.getFromNode() == a.getToNode() and b.getToNode() == a.getFromNode()
                   for a, b in zip(path, path[1:]))
    except AttributeError:          # edges without their junctions (tests' stand-ins): none found
        return False


def random_destination(net, start_edge, rng, vclass="passenger", lo=600.0, hi=1500.0, tries=60):
    """A route (edge ids) from start_edge to a random edge lo-hi m away (straight line) without a U-turn, or None
    (with a U-turn only when no destination can be reached without one)."""
    sx, sy = start_edge.getToNode().getCoord()
    edges = [e for e in net.getEdges() if e.allows(vclass) and e.getFunction() != "internal"]
    far = [e for e in edges if lo <= math.hypot(e.getToNode().getCoord()[0] - sx,
                                               e.getToNode().getCoord()[1] - sy) <= hi] or edges
    fallback = None
    for _ in range(tries):
        dest = rng.choice(far)
        path, _ = net.getShortestPath(start_edge, dest, vClass=vclass)
        if path and len(path) > 2:
            if not has_u_turn(path):
                return [e.getID() for e in path]
            fallback = fallback or [e.getID() for e in path]
    return fallback


class SumoDriver:
    """inputs.make("sumo", vehicle): control() returns None (the bridge moves the car); attach() before the first
    bridge tick."""
    needs_display = False

    def __init__(self, vehicle, seed=1):
        self.vehicle = vehicle
        self.light, self.quit, self.stuck = None, False, False
        self.sid = None
        self.rng = random.Random(seed)
        self.hold_until = None
        self.inserted = False
        self.in_sumo = False    # SUMO has the car on the network (inserted, not pending): film.py starts after it
        self.events = []        # (name, detail) for the trial log
        self._planned = None
        self._pending_since, self._escalated = None, set()
        self.vclass = "passenger"     # "bicycle" for a bike (vehicle_class): its lanes, routes and SUMO type

    @property
    def ready(self):
        """Whether SUMO drives the car now (it is on its road, not waiting below it or pending)."""
        return bool(self.inserted and self.in_sumo)

    def hold(self, until):
        """film.py: stand still (out of SUMO) until simulation time `until`, or {arrive: red, after_s, not_before_s}:
        until the release that brings the car to its next signal after_s after it turns red (arrival_release)."""
        if isinstance(until, dict):
            self.arrive = dict(until)
            until = float(until.get("not_before_s", 0.0) or 0.0)
            self.arrive_done = False
        self.hold_until = float(until)
        if self.inserted and traci.simulation.getTime() < self.hold_until:   # added before the hold was known
            try:
                traci.vehicle.remove(self.sid)
            except traci.TraCIException:
                pass
            self.inserted = self.in_sumo = False
            self._hide()

    def route_xy(self, max_m):
        """The planned route ahead of the car in CARLA x, y, up to max_m (crowdpeds covers it with walkers). Once
        SUMO drives the car: its live route from the start of the edge it is on (new destinations included; the
        crowd's window, crowdwindow.py, finds the car on it)."""
        from .crowdpeds import driver_route_xy
        return driver_route_xy(getattr(self, "net", None), getattr(self, "offset", (0.0, 0.0)),
                               getattr(self, "route", None), getattr(self, "pos", 0.0),
                               getattr(self, "_live", None) if self.inserted else None, max_m)

    def _hide(self):
        tf = self.vehicle.get_transform()
        self.vehicle.set_simulate_physics(False)
        self.vehicle.set_transform(carla.Transform(tf.location - carla.Location(z=30.0), tf.rotation))

    def attach(self, sync, net, geo, p, offset, log=print):
        """Plans the route from the car's spawn lane; adds the SUMO vehicle now or when the hold ends."""
        self.sync, self.net, self.offset, self.log = sync, net, offset, log
        self.cfg = p
        self.sid = f"ego_{p['role']}"
        tf = self.vehicle.get_transform()
        x, y = sumo_xy(offset, tf.location.x, tf.location.y)
        z = tf.location.z         # SUMO's heights are CARLA's (same OpenDRIVE); a net without heights ranks as before
        self.vclass = vehicle_class(self.vehicle.type_id)
        vc = self.vclass
        got = start_lane(net, x, y, tf.rotation.yaw, self.rng, vclass=vc, z=z)
        if got is None:
            raise RuntimeError(f"{p['role']}: no SUMO lane near the spawn for the SUMO driver")
        self.lane, self.pos, moved = got
        if moved:
            log(f"{p['role']}: no SUMO lane runs the spawn lane's way; starting on {self.lane.getID()} instead")
            self._place_on_lane(offset)
        vias, legs = [], [(tf.location.x, tf.location.y)]
        for lat, lon in (p.get("route") or []) + ([[p["destination"]["lat"], p["destination"]["lon"]]]
                                                   if p.get("destination") else []):
            cx, cy = geo.to_carla(lat, lon)
            # a via point has no height: it keeps the level of the route so far (on a stacked road, the street
            # under the expressway stays the street), and the next point goes on from this lane's height
            near = pick_lane(net, *sumo_xy(offset, cx, cy), vclass=vc, radius=40.0, z=z)
            if near is None:
                log(f"{p['role']}: route point {lat:.5f},{lon:.5f} has no lane within 40 m; skipped")
                continue
            vias.append(near[0].getEdge())
            legs.append((cx, cy))
            z = levels.lane_z(near[0], near[1])
        start = self.lane.getEdge()
        route = plan_route(net, start, vias, vc) if vias else None
        if vias and route is None:
            log(f"{p['role']}: no SUMO route through the given points; a random destination instead")
        self._planned = bool(route)
        route = route or random_destination(net, start, self.rng, vc)
        if not route:           # a dead end: start from the nearest lane that leads somewhere
            alt = drivable_lane(net, x, y, self.rng, tf.rotation.yaw, vclass=vc, z=z)
            if alt is not None:
                lane, pos, route = alt
                log(f"{p['role']}: no way on from lane {self.lane.getID()}; starting on {lane.getID()} instead")
                self.lane, self.pos = lane, pos
                self._place_on_lane(offset)
        route = route or [self.lane.getEdge().getID()]
        self.route = route
        self.vtype = self._vtype()
        length = sum(net.getEdge(e).getLength() for e in route)
        straight = sum(math.hypot(bx - ax, by - ay) for (ax, ay), (bx, by) in zip(legs, legs[1:]))
        if self._planned and length > 2.0 * straight + 100.0:
            # a point on the wrong lane (the opposite direction) makes SUMO drive a loop to reach it
            log(f"{p['role']}: WARNING the planned route is {length:.0f} m for {straight:.0f} m between its points: "
                f"a route point on a lane of the other direction, or a SUMO net built from another OpenDRIVE "
                f"(mapbuild.net_status; python -m coupledcarla.mapbuild <experiment> --sumo-net)? SUMO drives a "
                f"detour to reach it")
            self.detour = (round(length), round(straight))
        log(f"{p['role']}: SUMO driver, route of {len(route)} edges ({length:.0f} m"
            f"{', planned' if self._planned else ', random destination'}), from lane {self.lane.getID()}")
        sync.adopt(self.sid, self.vehicle.id)      # no SUMO twin for this car, now or while it waits
        if getattr(sync, "pipelined", False):      # SUMO steps less often or in a thread: drive at its steps
            sync.hooks.append(lambda: self._drive(self.vehicle))
        if self.hold_until is None:
            self._insert()
        else:   # out of the way until the hold ends (below the road, no physics)
            self._hide()

    def _plan_arrival(self, now):
        """The hold's end for {arrive: red, after_s}: read the first signal on the route and its programme once."""
        self.arrive_done = True
        spec = self.arrive
        if str(spec.get("arrive", "red")) != "red":
            self.log(f"{self.sid}: hold arrive {spec.get('arrive')!r} unknown (only 'red'); the hold ends at "
                     f"{self.hold_until:g} s")
            return
        sig = first_signal(self.net, self.route, self.lane, self.pos)
        if sig is None:
            self.log(f"{self.sid}: no signal on the route; the hold ends at {self.hold_until:g} s")
            return
        tls, links, dist = sig
        try:
            prog = traci.trafficlight.getProgram(tls)
            logic = next((lg for lg in traci.trafficlight.getAllProgramLogics(tls) if lg.programID == prog), None)
            phases = [(float(ph.duration), ph.state) for ph in logic.phases] if logic is not None else []
            onsets = red_onsets(phases, traci.trafficlight.getPhase(tls), traci.trafficlight.getNextSwitch(tls), now,
                                links)
        except (traci.TraCIException, AttributeError) as err:
            self.log(f"{self.sid}: cannot read signal {tls} ({err}); the hold ends at {self.hold_until:g} s")
            return
        vt = self.vtype
        speeds = []
        d = 0.0
        for eid in self.route:          # the lanes' speed up to the signal
            e = self.net.getEdge(eid)
            speeds.append(e.getSpeed())
            d += e.getLength()
            if d >= dist:
                break
        vmax = min(speeds) if speeds else 13.9
        try:
            vmax = min(vmax, traci.vehicletype.getMaxSpeed(vt))
            accel, decel = traci.vehicletype.getAccel(vt), traci.vehicletype.getDecel(vt)
        except traci.TraCIException:
            accel, decel = 2.6, 3.4
        travel = drive_time(dist, vmax, accel, decel)
        after = float(spec.get("after_s", 3.0))
        got = arrival_release(onsets, travel, after, max(now, self.hold_until))
        if got is None:
            self.log(f"{self.sid}: signal {tls} never turns red ahead; the hold ends at {self.hold_until:g} s")
            return
        self.hold_until, t_red = got
        self.arrival = {"tls": tls, "links": links, "distance_m": round(dist, 1), "travel_s": round(travel, 1),
                        "red_at": round(t_red, 1), "release": round(self.hold_until, 2),
                        "arrive_at": round(self.hold_until + travel, 1)}
        msg = (f"{self.sid}: released at {self.hold_until:.1f} s to reach signal {tls} ({dist:.0f} m, about "
               f"{travel:.1f} s up to {vmax:.1f} m/s) at {self.hold_until + travel:.1f} s, {after:g} s after it turns "
               f"red at {t_red:.1f} s")
        self.log(msg)
        self.events.append(("sumo_driver", msg))

    def _stop_at_red(self):
        """Stopped at a red light's stop line: it stands still there until the light changes (egostart.stop_hold);
        without this SUMO's car-following rolls it on at walking pace for a few seconds."""
        try:
            tls = traci.vehicle.getNextTLS(self.sid)
            state, dist = (tls[0][3], tls[0][2]) if tls else (None, None)
            held = getattr(self, "_red_hold", False)
            lead = traci.vehicle.getLeader(self.sid, dist) if dist is not None and not held else None
            what = stop_hold(state, dist, traci.vehicle.getSpeed(self.sid), held,
                             leader=bool(lead and lead[0] and lead[1] < dist))
            if what == "hold" or (held and what is None):      # again each step: yielding.py may release it
                traci.vehicle.setSpeed(self.sid, 0.0)
                self._red_hold = True
                if what == "hold":
                    self.events.append(("sumo_driver", f"{self.sid} stopped at {tls[0][0]}'s red, {dist:.1f} m "
                                                       f"before it: held until it changes"))
            elif what == "release":
                traci.vehicle.setSpeed(self.sid, -1.0)
                self._red_hold = False
                self.events.append(("sumo_driver", f"{self.sid} released: its light shows {state!r}"))
        except traci.TraCIException:
            pass

    def _place_on_lane(self, offset):
        """Moves the CARLA car to its SUMO start (self.lane at self.pos), facing along the lane."""
        sx, sy = self.lane.getShape()[0]
        try:
            import sumolib.geomhelper as gh
            sx, sy = gh.positionAtShapeOffset(self.lane.getShape(), self.pos)
        except ImportError:
            pass
        lz = levels.lane_z(self.lane, self.pos)     # SUMO's heights are CARLA's; 0 for a net without heights
        loc = carla.Location(x=sx - offset[0], y=offset[1] - sy,
                             z=(lz if lz else self.vehicle.get_transform().location.z) + 0.5)
        self.vehicle.set_transform(carla.Transform(loc, carla.Rotation(yaw=lane_heading(self.lane, self.pos))))

    def _vtype(self):
        vid = "ego:" + self.vehicle.type_id
        if vid in traci.vehicletype.getIDList():
            return vid
        types = traci.vehicletype.getIDList()
        same = [t for t in types if t.startswith("vehicle.") and traci.vehicletype.getVehicleClass(t) == self.vclass]
        # a bike rides as the traffic's cyclists of its own blueprint (their speed, acceleration, red-light rules)
        base = self.vehicle.type_id if self.vehicle.type_id in same else (same[0] if same else
                                                                           ("DEFAULT_BIKETYPE" if self.vclass == "bicycle"
                                                                            else "DEFAULT_VEHTYPE"))
        traci.vehicletype.copy(base, vid)
        if traci.vehicletype.getVehicleClass(vid) != self.vclass:
            traci.vehicletype.setVehicleClass(vid, self.vclass)
        ext = self.vehicle.bounding_box.extent
        traci.vehicletype.setLength(vid, 2.0 * ext.x)
        traci.vehicletype.setWidth(vid, ego_width(self.vclass, 2.0 * ext.y))
        traci.vehicletype.setSpeedFactor(vid, 1.0)
        traci.vehicletype.setSpeedDeviation(vid, 0.0)
        kmh = (getattr(self, "cfg", None) or {}).get("speed_kmh")
        if kmh:     # a participant's own pace (a cyclist at the place's measured speed): never above the lane's limit
            traci.vehicletype.setMaxSpeed(vid, float(kmh) / 3.6)
        return vid

    def _insert(self, lane="index", pos="spot"):
        """Adds the car to SUMO at its start (lane index / pos), after clearing that spot of SUMO's own vehicles;
        lane "free" / pos "free": SUMO picks a free lane of the edge / a free place on the lane."""
        self._red_hold = False
        if pos == "spot":
            self._clear_spot()
        rid = f"{self.sid}_r{self.rng.randrange(10 ** 6)}"
        traci.route.add(rid, self.route)
        depart_pos = f"{max(0.0, min(self.pos, self.lane.getLength() - 0.5)):.1f}" if pos == "spot" else pos
        traci.vehicle.add(self.sid, rid, typeID=self.vtype, depart="now",
                          departLane=str(self.lane.getIndex()) if lane == "index" else lane,
                          departPos=depart_pos, departSpeed="0")
        self.inserted, self.in_sumo = True, False
        self._pending_since = None
        self.events.append(("sumo_driver", f"{self.sid} into SUMO on {self.lane.getID()}"
                                           + ("" if (lane, pos) == ("index", "spot") else f" (lane {lane}, pos {pos})")))

    def _clear_spot(self, scale=1.0):
        """Removes SUMO's own vehicles whose bodies stand on the insertion stretch of the car's start lane (never a
        participant's car); returns how many."""
        keep = set(getattr(self.sync, "adopted", {}) or {}) | {self.sid}
        try:
            rows = [(v, traci.vehicle.getLanePosition(v), traci.vehicle.getLength(v))
                    for v in traci.lane.getLastStepVehicleIDs(self.lane.getID())]
        except traci.TraCIException:
            return 0
        length = 2.0 * self.vehicle.bounding_box.extent.x
        gone = egostart.spot_blockers(rows, min(self.pos, self.lane.getLength() - 0.5), length,
                                      egostart.GAP_BEHIND_M * scale, egostart.GAP_AHEAD_M * scale, keep)
        for v in gone:
            try:
                traci.vehicle.remove(v)
            except traci.TraCIException:
                pass
        if gone:
            self.events.append(("sumo_driver", f"{self.sid}: {len(gone)} SUMO vehicle(s) taken off its insertion "
                                               f"spot on {self.lane.getID()} ({', '.join(gone[:5])})"))
        return len(gone)

    def _still_pending(self, now):
        """SUMO has not inserted the car yet (its spot is taken): escalate (egostart.ESCALATION)."""
        if self._pending_since is None:
            self._pending_since = now
        step = egostart.escalate(now - self._pending_since, self._escalated)
        if step is None:
            return
        self._escalated.add(step)
        self.events.append(("sumo_driver", f"{self.sid} still not inserted after {now - self._pending_since:.1f} s: "
                                           f"{step}"))
        if step == "clear_wide":
            self._clear_spot(scale=2.0)
            return
        try:
            traci.vehicle.remove(self.sid)
        except traci.TraCIException:
            pass
        since = self._pending_since
        self._insert(lane="index" if step == "free_pos" else "free", pos="free")
        self._pending_since = since

    def _unblock(self, route, idx, now):
        """Stuck for STUCK_S at the end of a lane from which its route's next edge cannot be reached (it waited for
        a lane change that the queue beside it never allowed, Eindhoven rush hour: 100 s at a green light): it
        takes a road that this lane leads to and a new destination from there, as a driver who missed the turn."""
        try:
            speed = traci.vehicle.getSpeed(self.sid)
            lane_id = traci.vehicle.getLaneID(self.sid)
        except traci.TraCIException:
            return
        if speed > 0.1:
            self._still_since = None
            return
        self._still_since = getattr(self, "_still_since", None) or now
        if now - self._still_since < STUCK_S or lane_id.startswith(":") or idx < 0 or idx + 1 >= len(route):
            return
        try:
            lane = self.net.getLane(lane_id)
        except KeyError:
            return
        reach = [c.getTo() for c in lane.getOutgoing() if c.getTo().allows(self.vclass)]
        if not reach or route[idx + 1] in {e.getID() for e in reach}:
            return
        nxt = self.rng.choice(reach)
        tail = random_destination(self.net, nxt, self.rng, self.vclass) or [nxt.getID()]
        try:
            traci.vehicle.setRoute(self.sid, [route[idx]] + tail)
            self.events.append(("sumo_driver", f"{self.sid} rerouted via {nxt.getID()}: could not change lanes "
                                               f"for {now - self._still_since:.0f} s"))
            self._still_since = None
        except traci.TraCIException:
            pass

    def control(self, vehicle, events=()):
        if self.sid is None or getattr(getattr(self, "sync", None), "pipelined", False):
            return None     # the pipelined bridge calls _drive at each SUMO step (a TraCI call here would wait)
        return self._drive(vehicle)

    def _drive(self, vehicle):
        """Inserts, re-inserts, unblocks and extends the SUMO vehicle's route (TraCI); once per SUMO step."""
        if self.sid is None:
            return None
        now = traci.simulation.getTime()
        if not self.inserted:
            if getattr(self, "arrive", None) and not getattr(self, "arrive_done", True):
                self._plan_arrival(now)
            if self.hold_until is not None and now >= self.hold_until:
                self._insert()
            return None
        if self.sid in self.sync.arrived_adopted:          # arrived anyway (or was removed): again from here
            tf = vehicle.get_transform()
            got = pick_lane(self.net, *sumo_xy(self.offset, tf.location.x, tf.location.y), tf.rotation.yaw,
                            vclass=self.vclass, z=tf.location.z)
            if got:
                self.lane, self.pos = got
                self.route = (random_destination(self.net, self.lane.getEdge(), self.rng, self.vclass)
                              or [self.lane.getEdge().getID()])
                self._insert()
            return None
        try:
            route = traci.vehicle.getRoute(self.sid)
            idx = traci.vehicle.getRouteIndex(self.sid)
            if idx < 0:
                raise traci.TraCIException("pending")
        except traci.TraCIException:
            self.in_sumo = False
            self._still_pending(now)                        # not inserted yet (its spot was taken)
            return None
        if not self.in_sumo:
            self.in_sumo = True
            if self._pending_since is not None:
                self.events.append(("sumo_driver", f"{self.sid} inserted after "
                                                   f"{now - self._pending_since:.1f} s pending"))
            self._pending_since, self._escalated = None, set()
        self._live = (tuple(route), idx)                   # route_xy: the crowd's window follows it
        self._stop_at_red()
        self._unblock(route, idx, now)
        if idx >= 0 and len(route) - idx <= 3:                # near the end: drive on to a new destination
            nxt = random_destination(self.net, self.net.getEdge(route[-1]), self.rng, self.vclass)
            if nxt:
                try:
                    traci.vehicle.setRoute(self.sid, list(route[idx:]) + nxt[1:])
                    self.events.append(("sumo_driver", f"{self.sid} new destination {nxt[-1]}"))
                except traci.TraCIException:
                    pass
        return None
