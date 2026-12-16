"""Vehicles do not enter a scramble crossing's box they cannot leave.

SUMO keeps a junction clear (connections' keepClear) only within one node, and the twins' nets cut a big junction
into several: at Shibuya the south approach passes nodes 9.380 and 382.333 before 1465, and 1465's own stop line for
it lies on the south crosswalk (2026-11-29: a car waited there through a whole walk, its exit jammed by a bus). Here
the box is everything between a scramble light's entry stop lines and its exits (pedsignals.py names the light
scramble<k>): a vehicle within APPROACH_M of an entry stop line whose route leaves the box on an exit edge without
room for it (the free length at the exit's start, over its lanes, under EXIT_CLEAR_M + twice its own length + GAP_M, or the exit's whole length when shorter) is brought to a stop
at the line (slowDown, comfortable deceleration) and released when room appears or its light turns red (then the
light holds it anyway). So is a vehicle on its green that could not leave the box before that green and the amber
after it end (too_late: don't block the box; it would stand there through the walk), until its next green. yielding.SumoYield leaves a held vehicle's speed alone (its keep set).
"""
import math

APPROACH_M = 40.0     # vehicles this close to an entry stop line are checked
RED_HOLD_M = 8.0      # a vehicle this close to the line on red is held until green
GAP_M = 1.5           # room beyond the vehicle's length that its exit must have
DECEL = 3.0           # m/s^2: the deceleration a hold may ask for (else the vehicle is past stopping: let it go)
CHAIN_M = 40.0        # lanes this far beyond a link still belong to the box when they lead to another of its links
LATE_MARGIN_S = 1.0   # a vehicle enters the box only when it can leave it this long before its green and amber end


def box_lanes(net, tls_ids):
    """(entry lanes, exit edges) of the box of these lights in a sumolib net: entry lanes feed a light's link and are
    not reached from another link of the same lights within CHAIN_M; exit edges are where a link's lane leads
    when it reaches no other link of the lights within CHAIN_M."""
    ins, outs = set(), set()
    for tl in net.getTrafficLights():
        if tl.getID() not in tls_ids:
            continue
        for in_lane, out_lane, _i in tl.getConnections():
            ins.add(in_lane.getID())
            outs.add(out_lane)
    reached, exits, through = set(), set(), set()
    for lane in outs:
        hit, frontier, seen = False, [(lane, 0.0)], set()
        while frontier:
            ln, d = frontier.pop()
            if ln.getID() in seen:
                continue
            seen.add(ln.getID())
            if ln.getID() in ins:
                reached.add(ln.getID())
                hit = True
                continue
            d2 = d + ln.getLength()
            if d2 > CHAIN_M:
                continue
            frontier += [(c.getToLane(), d2) for c in ln.getOutgoing()]
        (through if hit else exits).add(lane.getEdge().getID())
    # an edge one of whose lanes leads on to another link is inside (its other lanes may end there: Shibuya's 380_1)
    return sorted(ins - reached), sorted(exits - through)


def feeder_lanes(net, entries, reach=APPROACH_M):
    """{lane id: metres from its end to its entry lane's stop line} for the lanes (internal ones of other junctions
    included) within reach upstream of entry lanes shorter than reach. Shibuya's -272_1 is about 1 m long behind a
    27 m internal lane of the junction before it: a car crept along that lane, unseen by the guard (it looked at
    the entry lanes only), into the box 7 s before the walk and stood there through it (2026-12-13, scramble77
    film 9, car153#1)."""
    out, entry_ids = {}, set(entries)
    for eid in entries:
        try:
            todo = [(net.getLane(eid), 0.0)]
        except (KeyError, AttributeError):
            continue
        while todo:
            lane, off = todo.pop()
            start = off + lane.getLength()                 # its start's distance from the stop line
            if start >= reach:
                continue
            for src in lane.getIncoming():
                if src.getID() in entry_ids:
                    continue
                for c in src.getOutgoing():
                    if c.getToLane().getID() != lane.getID():
                        continue
                    via = c.getViaLaneID()
                    o = start
                    if via:
                        try:
                            n = net.getLane(via).getLength()
                        except (KeyError, AttributeError):
                            # a net read without internal lanes (the runner's: sumolib's default): the gap the
                            # internal lane spans. Until 2026-12-16 such a lane was dropped and the guard never saw
                            # car6977 crawl along Shibuya's :1466_3_0 and enter the box on amber (crowd78 drive)
                            n = _gap(src, lane)
                        if via not in out or out[via] > o:
                            out[via] = o
                        o += n
                    if o >= reach:
                        continue
                    if src.getID() not in out or out[src.getID()] > o:
                        out[src.getID()] = o
                        todo.append((src, o))
    return out


def _gap(src, to):
    """The straight distance from lane src's end to lane to's start (0 when their shapes are not known)."""
    try:
        a, b = src.getShape()[-1], to.getShape()[0]
        return math.hypot(b[0] - a[0], b[1] - a[1])
    except (AttributeError, IndexError, TypeError):
        return 0.0


def box_via_lanes(net, tls_ids):
    """The internal (via) lanes of the lights' links: the box's own lanes, where a vehicle that has passed the line
    drives to its exit."""
    vias = set()
    for tl in net.getTrafficLights():
        if tl.getID() not in tls_ids:
            continue
        for in_lane, out_lane, _i in tl.getConnections():
            for c in in_lane.getOutgoing():
                if c.getToLane() is out_lane or c.getToLane().getID() == out_lane.getID():
                    via = c.getViaLaneID()
                    if via:
                        vias.add(via)
    return sorted(vias)


def box_inner_edges(net, tls_ids):
    """Edges wholly inside the box: the edges of the lights' in-lanes that are reached from another of their links
    (box_lanes), e.g. Shibuya's 380 and 333 between nodes 9.380, 382.333 and 1465."""
    entries, _exits = box_lanes(net, tls_ids)
    ins = set()
    for tl in net.getTrafficLights():
        if tl.getID() in tls_ids:
            ins.update(c[0].getID() for c in tl.getConnections())
    inner = {ln.rsplit("_", 1)[0] for ln in ins - set(entries)}
    for tl in net.getTrafficLights():      # and the edges between a light's link and an inner edge (no choice)
        if tl.getID() not in tls_ids:
            continue
        for _in, out_lane, _i in tl.getConnections():
            ln, d, path = out_lane, 0.0, []
            while d <= CHAIN_M:
                e = ln.getEdge().getID()
                if e in inner:
                    inner.update(path)
                    break
                path.append(e)
                d += ln.getLength()
                nxt = ln.getOutgoing()
                if len(nxt) != 1:
                    break
                ln = nxt[0].getToLane()
    return inner


def exit_room(lane_vehicles, lane_length):
    """Free metres at the start of a lane: the rear of its last vehicle (lane_vehicles [(position, length)])."""
    if not lane_vehicles:
        return lane_length
    pos, length = min(lane_vehicles)
    return max(0.0, pos - length)


def must_wait(room, own_length, gap=GAP_M):
    return room < own_length + gap


def time_to_cover(d, speed, accel, vmax):
    """Seconds to drive d m from speed, accelerating at accel up to vmax."""
    speed, vmax, accel = max(0.0, speed), max(0.5, vmax), max(0.1, accel)
    if speed >= vmax:
        return d / vmax
    d_acc = (vmax * vmax - speed * speed) / (2.0 * accel)
    if d <= d_acc:
        return (math.sqrt(speed * speed + 2.0 * accel * d) - speed) / accel
    return (vmax - speed) / accel + (d - d_acc) / vmax


def green_left(states, durations, phase, left, link):
    """(seconds of green left for link, seconds of amber after it) in a light's programme: states, durations its
    phases, phase the current one with left seconds to go. A link not green now has 0 green left; on its amber, the
    amber left."""
    n = len(states)
    if not n or link >= len(states[phase]):
        return 0.0, 0.0
    if states[phase][link] in "yY":
        amber, k = max(0.0, left), (phase + 1) % n
        for _ in range(n - 1):
            if link >= len(states[k]) or states[k][link] not in "yY":
                break
            amber += durations[k]
            k = (k + 1) % n
        return 0.0, amber
    if states[phase][link] not in "Gg":
        return 0.0, 0.0
    green, k = max(0.0, left), phase
    for _ in range(n - 1):
        k = (k + 1) % n
        st = states[k][link] if link < len(states[k]) else "r"
        if st not in "Gg":
            amber = 0.0
            while st in "yY":
                amber += durations[k]
                k = (k + 1) % n
                st = states[k][link] if link < len(states[k]) else "r"
            return green, amber
        green += durations[k]
    return 1e9, 0.0                                   # green all round


def too_late(dist_out, speed, accel, vmax, green, amber, margin=LATE_MARGIN_S):
    """A vehicle dist_out m from leaving the box (past its exit's start, its own length included) that cannot do
    so before its green and amber end (with margin): it would stand in the box when the walk begins (2026-12-02,
    Shibuya: car5859 drove in at 3.8 m/s 1.3 s before the walk and stood there all of it)."""
    return time_to_cover(dist_out, speed, accel, vmax) + margin > green + amber


def keep_held(dist, speed):
    """How to keep a held vehicle dist m before the line at speed: None to stand (setSpeed 0: slow already, or at the
    line), else the seconds of a slowDown to 0 that ends at the line. A single slowDown ran out while a bus still
    rolled at 0.4 m/s behind a crawling queue; SUMO drove it on over the line, out of the guard's sight, and it
    reached the box's far crosswalk as the walk began and stood there 80 s (2026-12-03, Shibuya, pt30_0)."""
    if speed < 0.1 or dist < 1.0:
        return None
    return max(0.5, 2.0 * max(0.0, dist - 0.5) / max(speed, 0.5))


def stopping_ok(dist, speed, decel=DECEL):
    """Whether a vehicle dist m before the line at speed can still stop at it comfortably."""
    return speed * speed / (2.0 * decel) <= max(0.0, dist - 0.5)


class BoxGuard:
    """Runner hook: step() every few ticks with TraCI; events [(name, detail)] for the log."""

    def __init__(self, entries, exits, keep=None, log=print, inner=(), feeders=None):
        self.entries, self.exits = list(entries), set(exits)
        self.feeders = dict(feeders or {})   # feeder_lanes: lanes before short entry lanes, watched too
        self.inner = list(inner)         # the box's internal lanes (box_via_lanes): who is still crossing it
        self.held = {}                   # vehicle -> exit edge it waits for
        self.keep = keep if keep is not None else set()      # yielding.SumoYield.keep: do not release these
        self.events, self.log = [], log
        self._progs = {}                 # (light, programme) -> (phase states, durations)

    @classmethod
    def from_net(cls, net, keep=None, log=print):
        ids = [tl.getID() for tl in net.getTrafficLights() if tl.getID().startswith("scramble")]
        if not ids:
            return None
        entries, exits = box_lanes(net, ids)
        if not entries or not exits:
            return None
        inner = box_via_lanes(net, ids)
        feeders = feeder_lanes(net, entries)
        log(f"box guard: {len(entries)} entry lanes, {len(exits)} exits, {len(inner)} inner lanes of the scramble box, "
            f"{len(feeders)} lanes before short entries ({', '.join(ids)})")
        return cls(entries, exits, keep, log, inner, feeders)

    def _room(self, traci, edge, lane=None):
        """The free metres at the exit's start: on `lane` (the exit lane the vehicle's link leads to, _exit_lane),
        else on its fullest lane that cars use (the safe side; a footway or bike lane is skipped)."""
        if lane is not None:
            try:
                vs = [(traci.vehicle.getLanePosition(v), traci.vehicle.getLength(v))
                      for v in traci.lane.getLastStepVehicleIDs(lane)]
                return exit_room(vs, traci.lane.getLength(lane))
            except traci.TraCIException:
                pass
        least = None
        for i in range(traci.edge.getLaneNumber(edge)):
            ln = f"{edge}_{i}"
            if "passenger" not in (traci.lane.getAllowed(ln) or ["passenger"]):
                continue
            vs = [(traci.vehicle.getLanePosition(v), traci.vehicle.getLength(v))
                  for v in traci.lane.getLastStepVehicleIDs(ln)]
            r = exit_room(vs, traci.lane.getLength(ln))
            least = r if least is None else min(least, r)
        return least if least is not None else 1e9

    @staticmethod
    def _exit_lane(traci, v, ex):
        """The lane of exit ex that vehicle v's links lead to (its current lane's link through the box), or None. A
        taxi turning left from Shibuya's east approach was held through its green for a queue on exit 3's straight-on
        lane, its own left-turn lane empty (2026-12-13, scramble77 film 9)."""
        try:
            for lk in traci.vehicle.getNextLinks(v)[:3]:
                ln = lk[0]
                if isinstance(ln, str) and ln.rsplit("_", 1)[0] == ex:
                    return ln
        except (traci.TraCIException, AttributeError, TypeError, IndexError):
            pass
        return None

    def _crossing(self, traci):
        """{exit: metres} the vehicles still inside the box (on its internal lanes) will take on each exit: their
        lengths + GAP_M; also keyed by the exit lane their internal lane leads to where known. A bus let in behind
        another still crossing the box found 'room' on an empty exit, and both stood in the box through the walk when
        the first stopped for walkers (2026-12-04, Shibuya: pt32_0, pt30_0)."""
        out = {}
        for ln in self.inner:
            try:
                vids = traci.lane.getLastStepVehicleIDs(ln)
            except traci.TraCIException:
                continue
            to = None
            if vids:
                try:
                    links = traci.lane.getLinks(ln)
                    to = links[0][0] if links else None
                except (traci.TraCIException, AttributeError, IndexError):
                    to = None
            for v in vids:
                try:
                    route, idx = traci.vehicle.getRoute(v), traci.vehicle.getRouteIndex(v)
                    ex = next((e for e in route[idx + 1:idx + 6] if e in self.exits), None)
                    if ex is not None:
                        m = traci.vehicle.getLength(v) + GAP_M
                        out[ex] = out.get(ex, 0.0) + m
                        lane = to if isinstance(to, str) and to.rsplit("_", 1)[0] == ex else (ex, None)
                        out[lane] = out.get(lane, 0.0) + m
                except traci.TraCIException:
                    continue
        return out

    def step(self):
        import traci
        seen = set()
        rooms = {}
        crossing = self._crossing(traci) if self.inner else {}
        for lane in self.entries + list(self.feeders):
            feeder = lane in self.feeders
            try:
                L = traci.lane.getLength(lane)
                vids = traci.lane.getLastStepVehicleIDs(lane)
            except traci.TraCIException:
                continue
            for v in vids:
                if v in seen:
                    continue
                try:
                    stop = L - traci.vehicle.getLanePosition(v)     # to where it can stand: its lane's end
                    dist = stop + self.feeders.get(lane, 0.0)       # to the box's stop line
                    if dist > APPROACH_M:
                        continue
                    route, idx = traci.vehicle.getRoute(v), traci.vehicle.getRouteIndex(v)
                    ex = next((e for e in route[idx + 1:idx + 6] if e in self.exits), None)
                    if ex is None:
                        continue
                    # where it stands when held: before another junction at that one's line (its lane's end), else
                    # (on that junction's internal lane, or on the entry) at the box's line
                    hold_d = stop if feeder and not lane.startswith(":") else dist
                    xl = self._exit_lane(traci, v, ex)
                    key = xl or ex            # the room on its own exit lane when known, else the exit's fullest
                    if key not in rooms:
                        taken = crossing.get(ex, 0.0) if xl is None else \
                            crossing.get(xl, 0.0) + crossing.get((ex, None), 0.0)
                        rooms[key] = max(0.0, self._room(traci, ex, xl) - taken)
                    if ex + "#len" not in rooms:
                        rooms[ex + "#len"] = traci.lane.getLength(f"{ex}_0")
                    seen.add(v)
                    tls = traci.vehicle.getNextTLS(v)
                    if feeder:                          # the box's light, not the junction's before it
                        tls = [x for x in tls if str(x[0]).startswith("scramble")][:1]
                        if not tls or float(tls[0][2]) > APPROACH_M:
                            seen.discard(v)
                            continue
                        dist = float(tls[0][2])         # TraCI's own distance to it, whichever entry it takes
                        hold_d = stop if not lane.startswith(":") else dist
                    light = tls[0][3] if tls else "G"
                    if light in "rRs" and (dist < RED_HOLD_M or v in self.held):
                        # a car standing at the stop line (SUMO's stopOffset, stoplines.py) drove into the box on
                        # red now and then after waiting (2026-11-29, Shibuya's west approach in the walk): held
                        speed = traci.vehicle.getSpeed(v)
                        if v in self.held:
                            # one held already (its exit full, or stopped on amber) keeps braking to the line, however
                            # far back: left alone on red, its slowDown ran out and it crept past SUMO's set-back line,
                            # where SUMO let it through on red into the walk (2026-12-04, Shibuya, pt30_0 at 0.5 m/s)
                            how = keep_held(hold_d, speed)
                            if how is None:
                                traci.vehicle.setSpeed(v, 0.0)
                            else:
                                traci.vehicle.slowDown(v, 0.0, how)
                        elif speed < 0.5:
                            traci.vehicle.setSpeed(v, 0.0)
                            self.held[v] = "red"
                            self.keep.add(v)
                        continue
                    # room for itself and one more car beyond the crosswalk: a queue that is still moving closes up
                    # (2026-11-29: a car that entered behind a crawling queue stood 6 m into the exit)
                    need = min(EXIT_CLEAR_M + 2.0 * (traci.vehicle.getLength(v) + GAP_M), rooms[ex + "#len"] - 0.5)
                    # on its amber too: car6977 reached Shibuya's box 0.4 s before its red at 4.6 m/s (5 m to stop
                    # at 2 m/s^2), needed 4.6 s across it and drove on 1.2 s into the walk (crowd78, 250 s drive)
                    late = light in "GgyY" and self._late(traci, v, ex, tls[0] if tls else None)
                    if rooms[key] < need or late:
                        speed = traci.vehicle.getSpeed(v)
                        if v in self.held:
                            how = keep_held(hold_d, speed)
                            if how is None:
                                traci.vehicle.setSpeed(v, 0.0)
                            else:
                                traci.vehicle.slowDown(v, 0.0, how)
                            continue
                        # on its green or amber when it can stop comfortably; held through the red that follows
                        # (above) and let go only on green: a vehicle stopped by us on amber and released on red kept
                        # SUMO's go-ahead and drove on through it (2026-11-29)
                        if light in "GgyY" and stopping_ok(hold_d, speed):
                            traci.vehicle.slowDown(v, 0.0, max(0.5, 2.0 * max(0.0, hold_d - 0.5) / max(speed, 0.5)))
                            self.held[v] = ex
                            self.keep.add(v)
                            self.events.append(("box_hold", f"{v} {dist:.1f} m before the box, "
                                                + ("too late to clear it before its light ends" if late else
                                                   f"exit {key} full ({rooms[key]:.1f} m free)")))
                    elif v in self.held and light in "Gg":     # released on a green only (see above)
                        self._release(traci, v, f"room on {key}")
                except traci.TraCIException:
                    self.held.pop(v, None)
                    self.keep.discard(v)
        for v in [v for v in self.held if v not in seen]:       # gone (or past the line: it may not be)
            self._release(traci, v, "gone")

    def _programme(self, traci, tl):
        """(phase states, durations) of a light's current programme, cached per programme."""
        key = (tl, traci.trafficlight.getProgram(tl))
        if key not in self._progs:
            logic = next((lg for lg in traci.trafficlight.getAllProgramLogics(tl) if lg.programID == key[1]), None)
            self._progs[key] = ([ph.state for ph in logic.phases], [ph.duration for ph in logic.phases]) \
                if logic is not None else ([], [])
        return self._progs[key]

    def _late(self, traci, v, ex, tls):
        """Whether v, on its green, cannot leave the box (reach ex and its own length beyond) before that green and
        the amber after it end (too_late)."""
        if tls is None:
            return False
        try:
            states, durations = self._programme(traci, tls[0])
            now = traci.simulation.getTime()
            green, amber = green_left(states, durations, traci.trafficlight.getPhase(tls[0]),
                                      traci.trafficlight.getNextSwitch(tls[0]) - now, tls[1])
            if green >= 1e8:
                return False
            d = traci.vehicle.getDrivingDistance(v, ex, 0.0)
            if d is None or d < 0 or d > 1e6:          # INVALID_DOUBLE_VALUE: not on its route
                return False
            return too_late(d + traci.vehicle.getLength(v), traci.vehicle.getSpeed(v), traci.vehicle.getAccel(v),
                            traci.vehicle.getAllowedSpeed(v), green, amber)
        except (traci.TraCIException, AttributeError, IndexError):
            return False

    def _release(self, traci, v, why=""):
        try:
            traci.vehicle.setSpeed(v, -1)
        except traci.TraCIException:
            pass
        self.held.pop(v, None)
        self.keep.discard(v)
        self.events.append(("box_release", f"{v} ({why})"))


EXIT_CLEAR_M = 12.0   # a vehicle that would depart at the start of a box exit departs this far along it instead


def clear_departures(route_files, net_file, log=print):
    """Vehicles, trips and flows that would depart at the start of a scramble box's exit (inside the box: Shibuya's
    east exit starts on the crosswalk; a bus appeared there during the walk, 2026-11-29) depart EXIT_CLEAR_M along it.
    Changes the route files in place; returns how many."""
    import xml.etree.ElementTree as ET
    import sumolib
    net = sumolib.net.readNet(str(net_file))
    ids = [tl.getID() for tl in net.getTrafficLights() if tl.getID().startswith("scramble")]
    if not ids:
        return 0
    _entries, exits = box_lanes(net, ids)
    length = {e: net.getEdge(e).getLength() for e in exits}
    inner = box_inner_edges(net, ids)
    n = 0
    for f in route_files:
        try:
            tree = ET.parse(str(f))
        except (OSError, ET.ParseError):
            continue
        changed = False
        root = tree.getroot()
        routes = {r.get("id"): (r.get("edges") or "").split() for r in root.findall("route")}
        for el in list(root.iter()):
            if el.tag not in ("vehicle", "trip", "flow"):
                continue
            r = el.find("route")
            edges = (r.get("edges") or "").split() if r is not None else routes.get(el.get("route"), [])
            try:      # the warm-up (warmup.py) places a vehicle further along its route: departEdge
                de = int(el.get("departEdge") or 0)
            except ValueError:
                de = 0
            de = de if 0 <= de < len(edges) else 0
            first = el.get("from") or (edges[de] if edges else None)
            if first in inner and r is not None and len(edges) > 1:    # departs inside the box: from its exit on
                k = next((i for i, e in enumerate(edges) if i >= de and e not in inner), None)
                if k is None:
                    continue
                if de == 0:       # the route starts in the box: it starts at the box's exit
                    r.set("edges", " ".join(edges[k:]))
                    edges, de = edges[k:], 0
                    el.attrib.pop("departEdge", None)
                else:             # the warm-up put it inside the box: the edge after it (its route stays whole:
                    el.set("departEdge", str(k))    # cutting it left departEdge past its end, SUMO quit, 2026-11-29)
                    de = k
                el.set("departLane", "best")
                first, changed, n = edges[de], True, n + 1
            if first not in length or length[first] < EXIT_CLEAR_M + 3.0:
                continue
            try:
                pos = float(el.get("departPos", "0") or 0)
            except ValueError:
                continue      # "random", "free", ...: SUMO's own choice
            if pos < EXIT_CLEAR_M:
                el.set("departPos", f"{EXIT_CLEAR_M:g}")
                changed, n = True, n + 1
        if changed:
            tree.write(str(f), encoding="UTF-8", xml_declaration=True)
    if n:
        log(f"box guard: {n} departures moved {EXIT_CLEAR_M:g} m along a scramble box's exit")
    return n
