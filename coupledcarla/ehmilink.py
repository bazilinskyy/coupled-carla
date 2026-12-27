"""When may a yielding automated vehicle (AV) say more than "I am yielding"? Its eHMI invites the pedestrian to cross
("go") only once the other lanes allow it, by one of these strategies:

  now        the message comes as soon as the AV brakes, whatever the other vehicles do (what most eHMI studies show)
  sense      the AV waits until its own sensors see no other vehicle that would reach the crossing line while the
             pedestrian is on the road. They reach RANGE_M and do not look through other vehicles.
  connect    the same, and connected vehicles tell it where they are, also those that it cannot see
  cooperate  the same, and connected vehicles that can stop comfortably are asked to yield as well

`share` is the part of the other vehicles that is connected; the rest are seen or not seen. Until the message comes, and
again when a vehicle turns up later, the eHMI says what is true in any case: that the AV yields.

One rule for the SUMO experiment (tools/place_crossings.py) and for the AV in CARLA (Link, used by run.py): positions
and speeds in metres in any plane, no CARLA and no SUMO in here.

ASSUMED: perfect positions and speeds, no radio delay or loss, asked vehicles always agree, and vehicles keep their
speed (one that stands still and then drives off is noticed when it moves). Buildings do not hide anybody.
"""
import math
import zlib

STRATEGIES = ("now", "sense", "connect", "cooperate")
RANGE_M = 100.0        # of the AV's own sensors
RADIO_M = 300.0        # of the connection
WALK_MPS = 1.2         # the walking speed the AV allows for (slower than the median pedestrian: 1.34 m/s) ...
START_S = 2.0          # ... after the time to read the message and set off
STEADY_S = 0.4         # the way must have been free this long: no flicker from one look to the next
ASK_DECEL = 2.5        # m/s2: a connected vehicle is asked to yield when this stops it ...
STOP_SHORT_M = 4.0     # ... this far before the crossing line
SAME_LANE_M = 1.5      # vehicles reaching the line this close to each other drive one behind the other
KEYS = {"strategy", "share", "range_m", "walk_mps", "start_s"}


class Car:
    """A vehicle as others know it: front (x, y), velocity, length, width."""
    __slots__ = ("id", "x", "y", "vx", "vy", "length", "width", "hx", "hy", "radio", "asks")

    def __init__(self, id, x, y, vx, vy, length=4.5, width=1.8, heading=None, radio=True):
        self.asks = True                         # False: cannot be asked to yield (only SUMO's vehicles can)
        self.radio = radio                       # False: never a connected one (a bicycle)
        self.id, self.x, self.y, self.vx, self.vy, self.length, self.width = id, x, y, vx, vy, length, width
        if heading is None:                      # a unit vector; from the velocity when it is not given
            v = math.hypot(vx, vy)
            heading = (vx / v, vy / v) if v > 0.1 else (1.0, 0.0)
        self.hx, self.hy = heading

    def corners(self):
        nx, ny, w = -self.hy, self.hx, self.width / 2
        rx, ry = self.x - self.hx * self.length, self.y - self.hy * self.length
        return ((self.x + nx * w, self.y + ny * w), (self.x - nx * w, self.y - ny * w),
                (rx - nx * w, ry - ny * w), (rx + nx * w, ry + ny * w))

    def centre(self):
        return self.x - self.hx * self.length / 2, self.y - self.hy * self.length / 2


def connected(vid, share):
    """Whether this vehicle is a connected one: fixed per vehicle, and who is connected at a small share also is at a
    larger one, so that shares can be compared in the same traffic."""
    return zlib.crc32(str(vid).encode()) / 2 ** 32 < share


def to_line(a, b, car):
    """(metres the car's front still has to the crossing line a-b along its way, seconds at its speed, metres from a
    where it crosses) or None when it does not come across. A car over the line now: (0, 0, where)."""
    ux, uy = b[0] - a[0], b[1] - a[1]
    w = math.hypot(ux, uy) or 1.0
    ux, uy = ux / w, uy / w
    off = -(car.x - a[0]) * uy + (car.y - a[1]) * ux
    rate = -car.hx * uy + car.hy * ux                 # metres nearer to (or further past) the line per metre driven
    if abs(rate) < 0.2:                               # drives along the crossing, not over it
        return None
    ahead = -off / rate
    if ahead < -car.length:
        return None
    ahead = max(0.0, ahead)
    at = (car.x - a[0]) * ux + (car.y - a[1]) * uy + ahead * (car.hx * ux + car.hy * uy)
    if not -3.0 <= at <= w + 3.0:
        return None
    speed = math.hypot(car.vx, car.vy)
    return ahead, 0.0 if ahead == 0.0 else (ahead / speed if speed > 0.3 else math.inf), at


def _crosses(p, q, r, s):
    def side(a, b, c):
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
    return side(p, q, r) * side(p, q, s) < 0 and side(r, s, p) * side(r, s, q) < 0


def sees(eye, car, others, range_m=RANGE_M):
    """Whether a sensor at eye sees the car: its middle or a front corner is in range and in no other vehicle's shade."""
    if math.hypot(car.x - eye[0], car.y - eye[1]) > range_m:
        return False
    quads = [o.corners() for o in others if o.id != car.id]
    for p in (car.centre(), *car.corners()[:2]):
        if not any(_crosses(eye, p, q[i], q[(i + 1) % 4]) for q in quads for i in range(4)):
            return True
    return False


class Link:
    """The message of one AV for one pedestrian. step() each time the scene is looked at; `asked` holds the vehicles
    that have agreed to yield too: id -> the deceleration that stops them before the line."""

    def __init__(self, strategy="now", share=1.0, range_m=RANGE_M, walk_mps=WALK_MPS, start_s=START_S):
        if strategy not in STRATEGIES:
            raise ValueError(f"eHMI strategy {strategy!r} is not one of {', '.join(STRATEGIES)}")
        if not 0.0 <= float(share) <= 1.0:
            raise ValueError(f"share {share!r} is not between 0 and 1")
        self.strategy, self.share, self.range_m = strategy, float(share), float(range_m)
        self.walk_mps, self.start_s = float(walk_mps), float(start_s)
        self.asked = {}
        self.state, self.withdrawn, self._free_since = "yielding", 0, None

    def need_s(self, width):
        return self.start_s + width / self.walk_mps

    def known(self, me, others):
        """The vehicles the AV knows of: seen, or connected and within radio reach."""
        if self.strategy == "sense":
            radio = set()
        else:
            radio = {o.id for o in others if o.radio and connected(o.id, self.share)
                     and math.hypot(o.x - me.x, o.y - me.y) <= RADIO_M}
        eye = me.centre()
        return [o for o in others if o.id in radio or sees(eye, o, others, self.range_m)]

    def step(self, t, a, b, me, others):
        """The eHMI state now, "yielding" or "go". a, b: the crossing line, kerb to kerb; me, others: Car."""
        if self.strategy == "now":
            self.state = "go"
            return self.state
        need = self.need_s(math.hypot(b[0] - a[0], b[1] - a[1]))
        way = {o.id: to_line(a, b, o) for o in others}
        here = {o.id for o in others}
        for vid in [v for v in self.asked if v not in here or way[v] is None]:
            del self.asked[vid]                                    # gone, or turned off before the line
        coming = [(way[o.id], o) for o in self.known(me, others) if way[o.id] is not None and way[o.id][1] < need]
        if self.strategy == "cooperate":
            for (ahead, _tta, _at), o in coming:
                v = math.hypot(o.vx, o.vy)
                room = ahead - STOP_SHORT_M
                if o.id not in self.asked and o.radio and o.asks and connected(o.id, self.share) \
                        and room > 0.5 \
                        and v * v / (2 * room) <= ASK_DECEL:
                    self.asked[o.id] = v * v / (2 * room)
        # standing or stopping before the line: the AV and the asked ones; whoever follows them stops as well
        stops = [w for w in [to_line(a, b, me)] + [way[v] for v in self.asked] if w is not None]
        free = not any(o.id not in self.asked and not any(abs(w[2] - s[2]) < SAME_LANE_M and w[0] > s[0] for s in stops)
                       for w, o in coming)
        if not free:
            self._free_since = None
            if self.state == "go":
                self.withdrawn += 1
            self.state = "yielding"
        else:
            self._free_since = t if self._free_since is None else self._free_since
            if t - self._free_since >= STEADY_S - 1e-6:
                self.state = "go"
        return self.state


def braking_speed(decel, ahead):
    """The speed at which an asked vehicle (Link.asked) passes `ahead` metres before the line."""
    return math.sqrt(max(0.0, 2.0 * decel * (ahead - STOP_SHORT_M)))


def from_pose(vid, pose):
    """A Car from (x, y of its middle, yaw in degrees, speed, half its length, half its width)."""
    x, y, yaw, speed, half, side = pose[:6]
    hx, hy = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    return Car(vid, x + hx * half, y + hy * half, hx * speed, hy * speed, 2 * half, 2 * side, (hx, hy),
               radio=side >= 0.5)                # nothing as narrow as a bicycle has a radio


def line_of(start, points, least=3.0):
    """The crossing line from where somebody stands to the first of their path's points at least 3 m on, or None."""
    for q in points or ():
        if math.hypot(q[0] - start[0], q[1] - start[1]) >= least:
            return tuple(start[:2]), tuple(q[:2])
    return None


def line_across(me, at, least=7.0):
    """A crossing line for somebody whose goal is not known: from where they stand straight over the AV's way, as far
    beyond it as they stand beside it (least 7 m in all)."""
    side = -(at[0] - me.x) * me.hy + (at[1] - me.y) * me.hx         # + to the left of its way
    n = max(least, 2 * abs(side)) * (-1.0 if side > 0 else 1.0)
    return tuple(at[:2]), (at[0] - me.hy * n, at[1] + me.hx * n)


class LinkWorld:
    """What run.py does with the agents that have an `ehmi_strategy`, every few ticks: step() gives each its message
    (agent.link_state) and lets the SUMO vehicles that agreed to yield brake. vehicle: traci.vehicle; keep: the SUMO ids
    that other hooks must not release (yielding.SumoYield.keep)."""

    def __init__(self, vehicle, keep=None, error=Exception):
        self.vehicle, self.keep, self.error = vehicle, keep if keep is not None else set(), error
        self.held = {}                   # sumo id -> id of the agent that asked it
        self.lines = {}                  # agent id -> (the pedestrian's id, crossing line)
        self.events = []

    def _free(self, vid):
        self.held.pop(vid, None)
        self.keep.discard(vid)
        try:
            self.vehicle.setSpeed(vid, -1)
        except self.error:
            pass                         # it has left

    def step(self, t, agents, cars, crossers):
        """agents: [(agent, its Car)] with agent.id, .link, .braking_for ("pedestrian ..." while it yields); cars: every
        other motor vehicle; crossers: {str(actor id): ((x, y), crossing line or None)}."""
        wanted = {}
        for ag, me in agents:
            why = ag.braking_for or ""
            if not why.startswith("pedestrian"):
                if ag.id in self.lines:
                    del self.lines[ag.id]
                    ag.link.asked, ag.link.state, ag.link._free_since = {}, "yielding", None
                ag.link_state = None
                continue
            who = why.split()[-1]
            if who in crossers and self.lines.get(ag.id, (None,))[0] != who:
                at, line = crossers[who]
                self.lines[ag.id] = (who, line or line_across(me, at))
            if ag.id not in self.lines:
                ag.link_state = "yielding"
                continue
            a, b = self.lines[ag.id][1]
            others = [c for c in cars if c.id not in (ag.id, me.id)]
            known, before = set(ag.link.asked), ag.link.withdrawn
            ag.link_state = ag.link.step(t, a, b, me, others)
            if ag.link.withdrawn > before:
                self.events.append(("ehmi_withdrawn", f"{ag.id}: another vehicle is coming"))
            where = {c.id: c for c in others}
            for vid, decel in ag.link.asked.items():
                way = to_line(a, b, where[vid])
                wanted[vid] = min(wanted.get(vid, math.inf), braking_speed(decel, way[0]))
                if vid not in known:
                    self.held[vid] = ag.id
                    self.events.append(("yield_asked", f"{ag.id} asked {vid} {way[0]:.0f} m before the crossing"))
        for vid in [v for v in self.held if v not in wanted]:
            self._free(vid)
        for vid, speed in wanted.items():
            self.keep.add(vid)
            try:
                self.vehicle.setSpeed(vid, speed)
            except self.error:
                self.held.pop(vid, None)


def check(spec):
    """What is wrong with an agent's `ehmi_strategy` (a name or a dict of KEYS), or None."""
    spec = {"strategy": spec} if isinstance(spec, str) else spec
    if not isinstance(spec, dict):
        return "takes a strategy's name or {strategy, share, range_m, walk_mps, start_s}"
    unknown = sorted(set(spec) - KEYS)
    if unknown:
        return f"does not take {', '.join(unknown)}"
    try:
        link = Link(**spec)
    except (TypeError, ValueError) as e:
        return str(e)
    if link.range_m <= 0 or link.walk_mps <= 0 or link.start_s < 0:
        return "range_m and walk_mps are more than 0, start_s is not negative"
    return None


def make(spec):
    return Link(**({"strategy": spec} if isinstance(spec, str) else spec))
