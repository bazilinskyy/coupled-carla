"""Vehicles do not enter a scramble crossing's box they cannot leave.

SUMO keeps a junction clear (connections' keepClear) only within one node, and the twins' nets cut a big junction
into several: at Shibuya the south approach passes nodes 9.380 and 382.333 before 1465, and 1465's own stop line for
it lies on the south crosswalk (2026-11-29: a car waited there through a whole walk, its exit jammed by a bus). Here
the box is everything between a scramble light's entry stop lines and its exits (pedsignals.py names the light
scramble<k>): a vehicle within APPROACH_M of an entry stop line whose route leaves the box on an exit edge without
room for it (the free length at the exit's start, over its lanes, under EXIT_CLEAR_M + twice its own length + GAP_M, or the exit's whole length when shorter) is brought to a stop
at the line (slowDown, comfortable deceleration) and released when room appears or its light turns red (then the
light holds it anyway). yielding.SumoYield leaves a held vehicle's speed alone (its keep set).
"""
import math

APPROACH_M = 40.0     # vehicles this close to an entry stop line are checked
RED_HOLD_M = 8.0      # a vehicle this close to the line on red is held until green
GAP_M = 1.5           # room beyond the vehicle's length that its exit must have
DECEL = 3.0           # m/s^2: the deceleration a hold may ask for (else the vehicle is past stopping: let it go)
CHAIN_M = 40.0        # lanes this far beyond a link still belong to the box when they lead to another of its links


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


def stopping_ok(dist, speed, decel=DECEL):
    """Whether a vehicle dist m before the line at speed can still stop at it comfortably."""
    return speed * speed / (2.0 * decel) <= max(0.0, dist - 0.5)


class BoxGuard:
    """Runner hook: step() every few ticks with TraCI; events [(name, detail)] for the log."""

    def __init__(self, entries, exits, keep=None, log=print):
        self.entries, self.exits = list(entries), set(exits)
        self.held = {}                   # vehicle -> exit edge it waits for
        self.keep = keep if keep is not None else set()      # yielding.SumoYield.keep: do not release these
        self.events, self.log = [], log

    @classmethod
    def from_net(cls, net, keep=None, log=print):
        ids = [tl.getID() for tl in net.getTrafficLights() if tl.getID().startswith("scramble")]
        if not ids:
            return None
        entries, exits = box_lanes(net, ids)
        if not entries or not exits:
            return None
        log(f"box guard: {len(entries)} entry lanes, {len(exits)} exits of the scramble box ({', '.join(ids)})")
        return cls(entries, exits, keep, log)

    def _room(self, traci, edge):
        """The free metres at the exit's start on its fullest lane that cars use (which lane a car's link leads to
        is not known here: the safe side; a footway or bike lane is skipped)."""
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

    def step(self):
        import traci
        seen = set()
        rooms = {}
        for lane in self.entries:
            try:
                L = traci.lane.getLength(lane)
                vids = traci.lane.getLastStepVehicleIDs(lane)
            except traci.TraCIException:
                continue
            for v in vids:
                try:
                    dist = L - traci.vehicle.getLanePosition(v)
                    if dist > APPROACH_M:
                        continue
                    route, idx = traci.vehicle.getRoute(v), traci.vehicle.getRouteIndex(v)
                    ex = next((e for e in route[idx + 1:idx + 6] if e in self.exits), None)
                    if ex is None:
                        continue
                    if ex not in rooms:
                        rooms[ex] = self._room(traci, ex)
                        rooms[ex + "#len"] = traci.lane.getLength(f"{ex}_0")
                    seen.add(v)
                    tls = traci.vehicle.getNextTLS(v)
                    light = tls[0][3] if tls else "G"
                    if light in "rRs" and dist < RED_HOLD_M:
                        # a car standing at the stop line (SUMO's stopOffset, stoplines.py) drove into the box on
                        # red now and then after waiting (2026-11-29, Shibuya's west approach in the walk): held
                        if v not in self.held and traci.vehicle.getSpeed(v) < 0.5:
                            traci.vehicle.setSpeed(v, 0.0)
                            self.held[v] = "red"
                            self.keep.add(v)
                        continue
                    # room for itself and one more car beyond the crosswalk: a queue that is still moving closes up
                    # (2026-11-29: a car that entered behind a crawling queue stood 6 m into the exit)
                    need = min(EXIT_CLEAR_M + 2.0 * (traci.vehicle.getLength(v) + GAP_M), rooms[ex + "#len"] - 0.5)
                    if rooms[ex] < need:
                        speed = traci.vehicle.getSpeed(v)
                        if v in self.held:
                            if speed < 0.1:
                                traci.vehicle.setSpeed(v, 0.0)
                            continue
                        # only on its green: a vehicle stopped by us on amber kept SUMO's go-ahead and drove on
                        # through the red when released (2026-11-29)
                        if light in "Gg" and stopping_ok(dist, speed):
                            traci.vehicle.slowDown(v, 0.0, max(0.5, 2.0 * max(0.0, dist - 0.5) / max(speed, 0.5)))
                            self.held[v] = ex
                            self.keep.add(v)
                            self.events.append(("box_hold", f"{v} {dist:.1f} m before the box, exit {ex} full "
                                                            f"({rooms[ex]:.1f} m free)"))
                    elif v in self.held and light in "Gg":     # released on a green only (see above)
                        self._release(traci, v, f"room on {ex}")
                except traci.TraCIException:
                    self.held.pop(v, None)
                    self.keep.discard(v)
        for v in [v for v in self.held if v not in seen]:       # gone (or past the line: it may not be)
            self._release(traci, v, "gone")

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
