"""Give-way junctions: a vehicle judges its gap at the points where its path crosses the others', as drivers do.

The twins' SUMO nets have no internal junctions (mapbuild.NO_INTERNAL_JUNCTIONS), so a vehicle at a minor link (give
way "m", stop sign "s") enters only when no vehicle it must yield to reaches the junction before it would have left
the whole junction plus jmTimegapMinor. SUMO estimates that leave time as (junction lane length + its own length) / the
mean of its arrival and leave speeds (MSLink::getLeaveTime). On the twins' big junctions (OpenDRIVE junction areas,
OSM nodes netconvert joined) a turning lane is 30-45 m long with a curve speed of 4-5 m/s, so a car starting at the
line asks for a 20 s gap and a cyclist for 25-30 s. 2026-12-05, twin_tue_campus, junction 1202 (De Zaale x De
Lampendriessen, 57 m long): in a SUMO-only replay a car turning left stood 48 s and a cyclist 45 s at the line while
gaps of 10-15 s with nobody in the junction went by (with right of way ignored the car went at once); in the clip the
followed car stood 14 s behind that cyclist (clip QA: "stands still 13.5 s"). The same nets before 0f231b8 (shorter
junction lanes) held them as long.

Drivers judge the gap where the paths cross: the Highway Capacity Manual's critical headway for a car turning left
from a minor road across a two-lane road is 7.1 s (two-way stop-controlled intersections: HCM 2010 Exhibit 19-10,
HCM 2016 Exhibit 20-11), which is what the rule below gives such a car (start-up 1 s, 20 m to clear the far lane at
2.6 m/s^2 up to a 4.9 m/s curve speed, then jmTimegapMinor 1 s).

GapAcceptance looks at each SUMO vehicle that has stood STAND_S at the end of a lane before a minor link. With SUMO's
own conflict geometry (traci.vehicle.getJunctionFoes: for every vehicle approaching the junction, both distances to
the entry and exit of their conflict area and who must yield) it lets the vehicle go when every vehicle it must yield
to has passed their conflict area or reaches it at least TIMEGAP_S (SUMO's default jmTimegapMinor) after this one has
left it (one that will pass first is waited for). Own times: from standstill after START_S, at its acceleration up
to the junction lane's speed (its speed factor, its maximum speed); the other's: the shortest, from its speed at its
acceleration up to its allowed speed. A vehicle let go ignores the right of way of approaching vehicles only (speed
mode bit 3 off): vehicles already in the junction, car following, red lights and the walkers' speed commands
(yielding.py) still hold it. It is checked again every look until it is in the junction (a new vehicle that leaves no
gap hands it back to SUMO's rule before the line, while it can still stop gently) and gets SUMO's rule back once it
is off the junction. Who yields to
whom stays SUMO's (the junction's priorities and its left-turn rules); only the length of the gap changes.
"""
import math

STAND_S = 1.0          # s: standing at the line this long before the gap is judged here (a driver stops and looks)
STOP_ZONE_M = 3.0      # m: within this of the lane's end is "at the line"
STAND_MPS = 0.3        # m/s: standing
START_S = 1.0          # s: start-up from standstill (EIDM drive-off: a car at the line made 0.7 m/s after 1 s, 3 m/s
                       # after 2 s in the TU/e replay; constant acceleration from t=0 would make 2.6 and 5.2)
TIMEGAP_S = 1.0        # s: SUMO's default jmTimegapMinor, the margin it keeps (drivers.py keeps the default)
LOOK_M = 250.0         # m: vehicles approaching the junction this far from their conflict are looked at
EVERY = 5              # calls of step() between looks (0.1 s at the bridge's 0.02 s step)
SCAN_EVERY = 25        # calls between scans for new standing vehicles (0.5 s)
MAX_RELEASE_S = 30.0   # s: SUMO's rule comes back after this whatever happens
MINOR = ("m", "s")     # link states: give way, stop sign
WITHDRAW_DECEL = 2.0   # m/s^2: a vehicle let go is stopped again only when it can stop this gently
ROW_BIT = 8            # speed mode bit 3: regard the right of way of approaching vehicles


def travel_time(dist, v0, accel, vmax, start=0.0):
    """Seconds to cover dist (m) from speed v0 at accel (m/s^2) up to vmax (m/s), after a start-up of `start` s."""
    if dist <= 0.0:
        return 0.0
    vmax = max(vmax, v0, 0.1)
    accel = max(accel, 0.1)
    t_acc = (vmax - v0) / accel
    d_acc = (v0 + vmax) / 2.0 * t_acc
    if d_acc >= dist:
        return start + (-v0 + math.sqrt(v0 * v0 + 2.0 * accel * dist)) / accel
    return start + t_acc + (dist - d_acc) / vmax


def gap_ok(me, foes, timegap=TIMEGAP_S, start=START_S):
    """True when the vehicle `me` can cross now: me = {length, speed, accel, vmax}; foes = [{ego_exit, foe_dist,
    foe_exit, length, speed, accel, vmax}] for the vehicles it must yield to (distances along each one's path to the
    entry and exit of their conflict area, as traci.vehicle.getJunctionFoes gives them). Every such vehicle has to
    have passed its conflict area, or reach it at least `timegap` after `me` has left it. A vehicle that will pass
    first is waited for (going behind it is SUMO's rule again once it has passed): a later look with `me` already
    rolling then never finds a gap smaller than the one it went into."""
    st = start if me["speed"] < STAND_MPS else 0.0
    for f in foes:
        if f["foe_exit"] + f["length"] <= 0.0:
            continue                                     # its rear has left the conflict area
        if f["foe_dist"] <= 0.0:
            return False                                 # it is in the conflict area
        me_out = travel_time(f["ego_exit"] + me["length"], me["speed"], me["accel"], me["vmax"], st)
        foe_in = travel_time(f["foe_dist"], f["speed"], f["accel"], f["vmax"])
        if foe_in < me_out + timegap:
            return False
    return True


class GapAcceptance:
    """Lets vehicles standing at a minor link go into gaps judged at the conflict points (module doc). step() once a
    tick; net: the sumolib net SUMO runs (its junction logic says whom a link yields to); keep: vehicles another
    guard holds (boxguard, yielding), never let go here."""

    def __init__(self, net, traci_mod=None, keep=None, every=EVERY, scan_every=SCAN_EVERY, log=print):
        if traci_mod is None:
            import traci as traci_mod
        self.traci = traci_mod
        self.net = net          # sumolib net with the junctions' logic (the bridge's sumo.net)
        self._links, self._ups = {}, {}
        self.keep = keep if keep is not None else set()
        self.every, self.scan_every = every, scan_every
        self.log = log
        self.calls = 0
        self.standing = {}      # vid -> (lane, since)
        self.released = {}      # vid -> {"lane", "since"}
        self.events = []        # (name, detail) for the trial's events
        self.count = 0
        self._types = {}

    # -- TraCI reads ----------------------------------------------------------------------------------------------
    def _type(self, vid):
        tr = self.traci
        tid = tr.vehicle.getTypeID(vid)
        if tid not in self._types:
            self._types[tid] = (tr.vehicletype.getAccel(tid), tr.vehicletype.getMaxSpeed(tid),
                                tr.vehicletype.getLength(tid))
        return self._types[tid]

    def _me(self, vid, via):
        tr = self.traci
        accel, vtype_max, length = self._type(vid)
        try:
            lane_v = tr.lane.getMaxSpeed(via) * tr.vehicle.getSpeedFactor(vid)
        except Exception:  # noqa: BLE001 - no junction lane (a link without one): the road's speed
            lane_v = tr.vehicle.getAllowedSpeed(vid)
        return {"length": length, "speed": tr.vehicle.getSpeed(vid), "accel": accel, "vmax": min(lane_v, vtype_max)}

    def _foe_links(self, lane, via):
        """[(foe's incoming lane id, foe's junction lane id)] of the links the link lane -> via must yield to (the
        junction's response bits in the net), cached; None when the net does not know the link."""
        key = (lane, via)
        if key not in self._links:
            self._links[key] = None
            try:
                ln = self.net.getLane(lane)
            except Exception:  # noqa: BLE001 - no net or an internal lane
                return None
            mine = [c for c in ln.getOutgoing() if c.getViaLaneID() == via]
            if mine:
                node = ln.getEdge().getToNode()
                conns = [c for e in node.getIncoming() for li in e.getLanes() for c in li.getOutgoing()]
                self._links[key] = [(c.getFromLane().getID(), c.getViaLaneID()) for c in conns
                                    if c is not mine[0] and node.forbids(c, mine[0])]
        return self._links[key]

    def _upstream(self, lane):
        """[(lane id, metres from that lane's end to the link)] of `lane` and the lanes leading to it, LOOK_M back."""
        if lane not in self._ups:
            out, todo = [], [(lane, 0.0)]
            seen = set()
            while todo:
                lid, off = todo.pop()
                if lid in seen or off > LOOK_M:
                    continue
                seen.add(lid)
                out.append((lid, off))
                try:
                    ln = self.net.getLane(lid)
                except Exception:  # noqa: BLE001
                    continue
                todo += [(up.getID(), off + ln.getLength()) for up in ln.getIncoming()]
            self._ups[lane] = out
        return self._ups[lane]

    def _foe_row(self, fid, ego_exit, foe_dist, foe_exit):
        tr = self.traci
        accel, vtype_max, length = self._type(fid)
        speed = tr.vehicle.getSpeed(fid)
        return {"id": fid, "ego_exit": ego_exit, "foe_dist": foe_dist, "foe_exit": foe_exit, "length": length,
                "speed": speed, "accel": accel, "vmax": min(vtype_max, max(tr.vehicle.getAllowedSpeed(fid), speed))}

    def _foes(self, vid, lane, via):
        """The vehicles `vid` must yield to at its next link, as gap_ok takes them; None: not judged here. Those that
        SUMO gives a crossing for (getJunctionFoes) get its conflict area; any other vehicle on or approaching a link
        this one must yield to (a merge, or one SUMO has not seen yet) is taken as using the whole junction: it must
        reach the junction after this one has left it (SUMO's own rule, with this module's times)."""
        tr = self.traci
        out, seen = [], set()
        for row in tr.vehicle.getJunctionFoes(vid, LOOK_M):
            fid, _ed, foe_dist, ego_exit, foe_exit, ego_lane, _fl, ego_response = row[:8]
            if ego_lane != via:
                continue                    # a later junction on its route
            seen.add(fid)
            if ego_response:                # else it yields to this one (or neither must): SUMO's business
                out.append(self._foe_row(fid, ego_exit, foe_dist, foe_exit))
        links = self._foe_links(lane, via)
        if links is None:
            return None
        whole = tr.lane.getLength(via) if via.startswith(":") else 0.0
        seen.add(vid)
        for foe_in, foe_via in links:
            for fid in (tr.lane.getLastStepVehicleIDs(foe_via) if foe_via else ()):
                if fid not in seen:
                    seen.add(fid)
                    out.append(self._foe_row(fid, whole, -1.0, 1.0))      # in the junction: wait for it
            for lid, off in self._upstream(foe_in):
                length = tr.lane.getLength(lid)
                for fid in tr.lane.getLastStepVehicleIDs(lid):
                    if fid in seen or foe_via not in {k[4] for k in tr.vehicle.getNextLinks(fid)}:
                        continue                                          # not bound for that link
                    seen.add(fid)
                    d = length - tr.vehicle.getLanePosition(fid) + off
                    out.append(self._foe_row(fid, whole, d, d + 0.1))
        return out

    def _minor_link(self, vid):
        """(via lane, state) of the vehicle's next link when it is a minor one it must yield at, else None."""
        links = self.traci.vehicle.getNextLinks(vid)
        if not links:
            return None
        lane, has_prio, _open, _foe, via, state = links[0][:6]
        if has_prio or state not in MINOR:
            return None
        return via or lane, state

    def _stoppable(self, vid, lane):
        """The vehicle can still stop before the line at a comfortable WITHDRAW_DECEL (else it goes on: a hard stop
        just after starting is worse than crossing in the gap it was let into)."""
        tr = self.traci
        v = tr.vehicle.getSpeed(vid)
        return v * v / (2.0 * WITHDRAW_DECEL) < tr.lane.getLength(lane) - tr.vehicle.getLanePosition(vid) - 0.2

    def _set_row(self, vid, regard):
        tr = self.traci
        mode = tr.vehicle.getSpeedMode(vid)
        tr.vehicle.setSpeedMode(vid, (mode | ROW_BIT) if regard else (mode & ~ROW_BIT))

    # -- the look ------------------------------------------------------------------------------------------------
    def _judge(self, vid):
        link = self._minor_link(vid)
        if link is None:
            return None
        foes = self._foes(vid, self.traci.vehicle.getLaneID(vid), link[0])
        if foes is None:
            return None
        return gap_ok(self._me(vid, link[0]), foes)

    def step(self, now=None):
        self.calls += 1
        if self.calls % self.every:
            return
        tr = self.traci
        now = tr.simulation.getTime() if now is None else now
        alive = set(tr.vehicle.getIDList())
        for vid in list(self.released):
            r = self.released[vid]
            if vid not in alive:
                del self.released[vid]
                continue
            lane = tr.vehicle.getLaneID(vid)
            done = (now - r["since"] > MAX_RELEASE_S or vid in self.keep
                    or (lane != r["lane"] and not lane.startswith(":")))
            if not done and lane == r["lane"] and self._stoppable(vid, lane) and self._judge(vid) is False:
                done = True                 # a vehicle came that leaves no gap: SUMO's rule before the line
                self.events.append(("gap_withdrawn", f"{vid} at {lane}"))
            if done:
                try:
                    self._set_row(vid, True)
                except Exception:  # noqa: BLE001 - gone in between
                    pass
                del self.released[vid]
        if self.calls % self.scan_every:
            return
        for vid in alive:
            if vid in self.released or vid in self.keep:
                continue
            try:
                if tr.vehicle.getSpeed(vid) >= STAND_MPS:
                    self.standing.pop(vid, None)
                    continue
                lane = tr.vehicle.getLaneID(vid)
                if not lane or lane.startswith(":") or \
                        tr.lane.getLength(lane) - tr.vehicle.getLanePosition(vid) > STOP_ZONE_M:
                    self.standing.pop(vid, None)
                    continue
                prev = self.standing.get(vid)
                if prev is None or prev[0] != lane:
                    self.standing[vid] = (lane, now)
                    continue
                if now - prev[1] < STAND_S or not self._judge(vid):
                    continue
                self._set_row(vid, False)
            except Exception:  # noqa: BLE001 - a vehicle leaving or teleported between two reads
                continue
            self.released[vid] = {"lane": lane, "since": now}
            self.standing.pop(vid, None)
            self.count += 1
            self.events.append(("gap_accepted", f"{vid} at {lane} after {now - prev[1]:.1f} s"))
        for vid in list(self.standing):
            if vid not in alive:
                del self.standing[vid]
