"""Vehicles do not enter a scramble crossing's box they cannot leave.

SUMO keeps a junction clear (connections' keepClear) only within one node, and the twins' nets cut a big junction
into several: at Shibuya the south approach passes nodes 9.380 and 382.333 before 1465, and 1465's own stop line for
it lies on the south crosswalk (2026-11-29: a car waited there through a whole walk, its exit jammed by a bus). Here
the box is everything between a scramble light's entry stop lines and its exits (pedsignals.py names the light
scramble<k>): a vehicle within APPROACH_M of an entry stop line whose route leaves the box on an exit edge without
room for it (the free length at the exit's start, over its lanes, under its own length + GAP_M) is brought to a stop
at the line (slowDown, comfortable deceleration) and released when room appears or its light turns red (then the
light holds it anyway). yielding.SumoYield leaves a held vehicle's speed alone (its keep set).
"""
import math

APPROACH_M = 40.0     # vehicles this close to an entry stop line are checked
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
    reached, exits = set(), set()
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
        if not hit:
            exits.add(lane.getEdge().getID())
    return sorted(ins - reached), sorted(exits)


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
        best = 0.0
        for i in range(traci.edge.getLaneNumber(edge)):
            ln = f"{edge}_{i}"
            vs = [(traci.vehicle.getLanePosition(v), traci.vehicle.getLength(v))
                  for v in traci.lane.getLastStepVehicleIDs(ln)]
            best = max(best, exit_room(vs, traci.lane.getLength(ln)))
        return best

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
                    seen.add(v)
                    if must_wait(rooms[ex], traci.vehicle.getLength(v)):
                        speed = traci.vehicle.getSpeed(v)
                        if v in self.held:
                            if speed < 0.1:
                                traci.vehicle.setSpeed(v, 0.0)
                            continue
                        if stopping_ok(dist, speed):
                            traci.vehicle.slowDown(v, 0.0, max(0.5, 2.0 * max(0.0, dist - 0.5) / max(speed, 0.5)))
                            self.held[v] = ex
                            self.keep.add(v)
                            self.events.append(("box_hold", f"{v} {dist:.1f} m before the box, exit {ex} full "
                                                            f"({rooms[ex]:.1f} m free)"))
                    elif v in self.held:
                        self._release(traci, v)
                except traci.TraCIException:
                    self.held.pop(v, None)
                    self.keep.discard(v)
        for v in [v for v in self.held if v not in seen]:       # passed (it may not) or gone
            self._release(traci, v)

    def _release(self, traci, v):
        try:
            traci.vehicle.setSpeed(v, -1)
        except traci.TraCIException:
            pass
        self.held.pop(v, None)
        self.keep.discard(v)
