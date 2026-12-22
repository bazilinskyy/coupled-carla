"""Vehicles that reach their traffic light's lane past its stop line still stop for red.

SUMO lets a vehicle that is past its lane's stop line (the lane's <stopOffset>, stoplines.py) go on through a red
light: it counts as already in the junction. A vehicle that needs another lane for its turn and enters a short
approach on the wrong one plans to that lane's end, not to the light of the lane it needs (that link is not its own
yet); when it changes over past the stop line, SUMO counts it as past the line and drives it on through red, often
speeding up. 2026-12-22, TUeCampus, Dominee Theodor Fliednerstraat: a 17.7 m approach whose stop line stands 12.1 m
back (before the signalised crosswalk), right turners entering on the left lane from the junction before it: 10-17
cars per 10 minutes into the junction 10-50 s after their light turned red, with speed mode 31 (nobody had switched
SUMO's red-light check off) and no gap-acceptance release; how many depended only on how many routes turned right
there.

Here, every look: a vehicle on an approach with a stop line whose next traffic light (TraCI's getNextTLS: the link
of the lane it needs) is red, closer to that light than the stop line, and *late* -- past the line on a lane its link
does not leave, or changed lanes past the line -- is brought to a stop at the end of its lane, where it can still
stop at a comfortable DECEL; held until its light is not red. Everyone else keeps SUMO's own rule, so no vehicle that
may legally go on is held: one that reached the line on its own lane (amber, or before the switch, a right turner on
its own turn lane included; also one first seen past the line on its own lane, as on an approach shorter than its
stop offset), one already in the junction (internal lanes are not looked at), one that cannot stop in time, and
emergency vehicles (vClass emergency / authority). Vehicles in `keep` (yielding.py's walkers, boxguard.py's holds)
are left to their owner.
"""

DECEL = 3.0           # m/s^2: the deceleration a hold may ask for (else the vehicle goes on: it cannot stop in time)
RED = ("r", "R")
EXEMPT = ("emergency", "authority")   # SUMO vClasses that may go on through red (blue lights)
MARGIN_M = 0.5        # stop this far before the lane's end


def stopping_ok(dist, speed, decel=DECEL):
    """Whether a vehicle dist m before where it must stand, at speed, can stop there comfortably."""
    return speed * speed / (2.0 * decel) <= max(0.0, dist - MARGIN_M)


def hold_seconds(dist, speed):
    """The seconds of a slowDown to 0 that ends dist m ahead (None: stand now, slow already or at the end)."""
    if speed < 0.1 or dist < 1.0:
        return None
    return max(0.5, 2.0 * max(0.0, dist - MARGIN_M) / max(speed, 0.5))


def link_lanes(net, stop_offsets):
    """{(tls id, link index): (stop offset, {lanes the link leaves})} for the signal links whose lane has a stop
    line (stop_offsets: {lane id: m}, stoplines.read_offsets); a sumolib net."""
    out = {}
    for tl in net.getTrafficLights():
        for in_lane, _out_lane, index in tl.getConnections():
            off = stop_offsets.get(in_lane.getID(), 0.0)
            if off > 0.0:
                key = (tl.getID(), int(index))
                old_off, lanes = out.get(key, (0.0, set()))
                out[key] = (max(off, old_off), lanes | {in_lane.getID()})
    return out


class RedHold:
    """The guard. step() every few simulation steps (it reads only vehicles on the approaches with a stop line)."""

    def __init__(self, links, edges, keep=None, log=print):
        self.links = links                  # (tls, index) -> (stop offset, lanes the link leaves)
        self.edges = sorted(edges)          # edges whose lanes have a stop line before a light
        self.keep = keep if keep is not None else set()
        self.log = log
        self.held = set()
        self.committed = set()              # reached the stop line on their link's lane, or past stopping: SUMO's rule
        self.late = set()                   # past the stop line on another lane, or changed lanes past it
        self.exempt = {}                    # vehicle -> whether its vClass may go through red
        self.last = {}                      # vehicle -> (lane, distance to its light) at the last look
        self.count = 0
        self.events = []

    @classmethod
    def from_net(cls, net, stop_offsets, keep=None, log=print):
        links = link_lanes(net, stop_offsets or {})
        if not links:
            return None
        edges = set()
        for tl in net.getTrafficLights():
            for in_lane, _o, index in tl.getConnections():
                if (tl.getID(), int(index)) in links:
                    edges.add(in_lane.getEdge().getID())
        log(f"red hold: {len(links)} signal links behind a stop line on {len(edges)} approaches")
        return cls(links, edges, keep, log)

    def _release(self, traci, v):
        if v in self.held:
            self.held.discard(v)
            try:
                traci.vehicle.setSpeed(v, -1)
            except traci.TraCIException:
                pass

    def _exempt(self, traci, v):
        if v not in self.exempt:
            try:
                self.exempt[v] = traci.vehicle.getVehicleClass(v) in EXEMPT
            except traci.TraCIException:
                self.exempt[v] = False
        return self.exempt[v]

    def step(self):
        import traci
        seen = set()
        for edge in self.edges:
            try:
                vids = traci.edge.getLastStepVehicleIDs(edge)
            except traci.TraCIException:
                continue
            for v in vids:
                if v in self.keep:
                    continue
                seen.add(v)
                try:
                    tls = traci.vehicle.getNextTLS(v)
                    lane = traci.vehicle.getLaneID(v)
                except traci.TraCIException:
                    continue
                if not tls:
                    self._release(traci, v)
                    continue
                tl_id, index, dist, state = tls[0][0], int(tls[0][1]), float(tls[0][2]), tls[0][3]
                link = self.links.get((tl_id, index))
                prev = self.last.get(v)
                self.last[v] = (lane, dist)
                if link is None:
                    self._release(traci, v)
                    continue
                off, own = link
                if dist >= off:                       # before the stop line: SUMO's own rule
                    self.committed.discard(v)
                    self.late.discard(v)
                    self._release(traci, v)
                    continue
                if v not in self.committed and v not in self.late:
                    if lane not in own or (prev is not None and prev[0] != lane):
                        self.late.add(v)              # on the wrong lane past the line, or changed lanes past it
                    else:
                        self.committed.add(v)         # reached the line on its link's lane: in the junction
                if v in self.committed or state not in RED or self._exempt(traci, v):
                    self._release(traci, v)
                    continue
                speed = traci.vehicle.getSpeed(v)
                if v not in self.held:
                    if not stopping_ok(dist, speed):
                        self.committed.add(v)         # past stopping: SUMO drives it on
                        continue
                    self.held.add(v)
                    self.count += 1
                    self.events.append(("red_hold", f"{v} on {lane} {dist:.1f} m before {tl_id}:{index}"))
                how = hold_seconds(dist, speed)
                try:
                    if how is None:
                        traci.vehicle.setSpeed(v, 0.0)
                    else:
                        traci.vehicle.slowDown(v, 0.0, how)
                except traci.TraCIException:
                    pass
        for v in list(self.last):
            if v not in seen:
                del self.last[v]
                self.committed.discard(v)
                self.late.discard(v)
                self.exempt.pop(v, None)
                if v in self.held:
                    self._release(traci, v)
