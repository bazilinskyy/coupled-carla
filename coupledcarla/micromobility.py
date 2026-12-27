"""Small road users besides cars, bikes and people: delivery robots on the pavement and e-scooters among the cyclists.
Off by default; an experiment without the section runs as before.

    micromobility:
      visual: auto                    # robots: auto | shapes (built from the engine's own shapes) | none (log only)
      robots:
        fleet:
        - {id: r1, route: [[lat, lon], ...], speed_kmh: 5, start_s: 10, at_end: return}      # stop | return | remove
        count: 4                      # and this many on random ways over the pavements within radius_m of the
        radius_m: 150                 # participants, drawn with seed
      scooters:
        share: 0.15                   # of SUMO's bicycle traffic
        speed_kmh: 25
        fleet:
        - {id: s1, route: [[lat, lon], ...], start_s: 20, triggers: [{at_m: 120, speed_kmh: 10}]}

Delivery robots. A box on six wheels, ROBOT_L x ROBOT_W x ROBOT_H m with a flag, at most MAX_ROBOT_KMH. It keeps to its
route. Where the route lies on the carriageway (the yielding's own test, run.py: map.xodr's lanes) it is a crossing:
- waiting: it stops before the kerb, looks for LOOK_S at least, and crosses when a signal there gives pedestrians the
  time to get across, or without a signal when no vehicle arrives within the critical gap of crowdpeds.critical_gap
  (HCM's pedestrian gap at the robot's speed); unlike a walker it does not accept smaller gaps the longer it waits;
- crossing: it goes on at its speed; it holds only where going on would put it under a vehicle and holding would not;
- driving: people it would run into it passes at a slower speed, by up to MAX_SIDE_M beside its route where that is
  pavement; it follows people who walk its way about as fast; for somebody who crosses its way or stands in front of it, it stops (after_you), and when they stay there it
  feels its way round after AFTER_YOU_S if there is room, else it goes on waiting.
Its display (a light bar and a word above the box, to the front and the rear) shows these states: STATES. It is drawn
with debug lines as the cars' eHMI is.
Cars: SUMO's vehicles and the scripted cars yield to a robot on the carriageway as to a pedestrian there; they do not
stop for one that waits at the kerb. Walkers of the crowd walk round it (crowdpeds: `bodies`).

E-scooters. SUMO's cyclists' network and rules (cycle paths, cycle lanes, else the road's right edge) with a type of
their own: their top speed, SCOOTER's acceleration and braking, a shorter and narrower body. `share` of the bicycles are
scooters; `fleet` adds scripted ones, which SUMO drives along the route from start_s, so that they stop at lights and
give way; `triggers` change their speed. They do not run red lights (drivermix.py's share of red-running cyclists is
measured for cyclists only).
WHAT THEY LOOK LIKE: CARLA has no kick scooter and no standing rider. They are shown as the bicycle `blueprint` with its
seated rider. Only their speed, acceleration, size in SUMO and their kind in the logs are a scooter's. An experiment
that is about how people see scooters needs a mesh first; `blueprint` then names it.

ASSUMED, our choice where no source is named: every constant below. The robot's size and speed are those asked for in
the design (about 0.7 x 0.6 x 0.6 m, up to 6 km/h), not a product's. Left out: kerb heights (a robot crosses where its
route does, whether the kerb is dropped or not), stairs, slopes, the robots' own sensors and mistakes, falls and
collisions (a robot has no collision body; one that a vehicle touches is an event, robot_hit), riders' lane-splitting,
scooters on the pavement.

Logs: robots in frames.csv with kind `robot`, type robot.delivery and the display's state in `ehmi`; scooters with kind
`scooter`. events.csv: robot_spawn, robot_waits, robot_crosses, robot_crossed, robot_after_you, robot_passes,
robot_holds, robot_hit, robot_arrived, scooter_start, scooter_speed, scooter_arrived, micro_failed.
"""
import math
import random
import re

from .crowdpeds import critical_gap, gap_ok

ROBOT_L, ROBOT_W, ROBOT_H = 0.7, 0.6, 0.6
MAX_ROBOT_KMH = 6.0
ACCEL, BRAKE, HARD_BRAKE = 0.8, 1.2, 2.5      # m/s^2
KERB_M = 0.35                   # it waits with its front this far before the carriageway
LOOK_S = 1.0                    # and at least this long
ISLAND_M = 1.5                  # a refuge narrower than this is no place to wait: one crossing
MAX_CROSS_M = 30.0              # a longer way on the carriageway is no crossing: the route is refused
RANDOM_CROSS_M = 10.0           # the random ones cross nothing wider: without a signal a busy wide road leaves no gap
PED_R = 0.25                    # a person's half width
CLEAR_M = ROBOT_W / 2 + PED_R + 0.3       # between its middle and a person's when it passes
STOP_M = 1.0                    # nobody nearer in front of it than this
AFTER_YOU_S = 3.0               # then it feels its way round somebody who stays
MAX_SIDE_M = 1.5                # beside its route at most
SIDE_MPS = 0.4                  # how fast it moves over
PASS_SHARE = 0.6                # of its speed while it passes somebody
FOLLOW_M = 2.0                  # behind somebody who walks its way too fast to be passed at that speed
SEE_M = 8.0                     # people farther away do not matter
HOLD_S = 3.0                    # it looks this far ahead for vehicles while it crosses
TURN_DPS = 150.0                # it turns on the spot
STATES = {                      # display: (word, rgb)
    "driving": ("", (0, 200, 220)),
    "waiting": ("WAITING", (255, 170, 0)),
    "crossing": ("CROSSING", (0, 220, 90)),
    "after_you": ("AFTER YOU", (255, 255, 255)),
    "arrived": ("ARRIVED", (0, 200, 220)),
}
ROBOT_KEYS = {"id", "route", "speed_kmh", "start_s", "at_end"}
AT_END = ("stop", "return", "remove")

SCOOTER_TAG = "#scooter"        # suffix of a bicycle's SUMO type: "<blueprint>#scooter25", 25 km/h
SCOOTER = {"accel": 1.5, "decel": 3.0, "emergencyDecel": 5.0, "apparentDecel": 3.0}
SCOOTER_SIZE = (1.2, 0.6, 1.8)  # length, width, height with its rider standing (m)
SCOOTER_SPREAD = (0.92, 0.07, 0.6)       # riders' own top speeds as a share of speed_kmh: mean, sd, least; at most 1
MAX_SCOOTER_KMH = 45.0
SCOOTER_KEYS = {"id", "route", "speed_kmh", "start_s", "triggers"}
SID = "scooter_"                # SUMO ids of the scripted ones
KIND = {"robot", "scooter"}


# -- the robot's way ---------------------------------------------------------------------------------------------

class Way:
    """A polyline [(x, y)] in CARLA metres; at(s): the point there, the unit vector along it."""

    def __init__(self, points):
        self.pts = [tuple(map(float, points[0]))]
        for p in points[1:]:
            if math.dist(p, self.pts[-1]) > 0.05:
                self.pts.append(tuple(map(float, p)))
        if len(self.pts) < 2:
            raise ValueError("a route needs at least two points apart")
        self.cum = [0.0]
        for a, b in zip(self.pts, self.pts[1:]):
            self.cum.append(self.cum[-1] + math.dist(a, b))

    @property
    def length(self):
        return self.cum[-1]

    def at(self, s):
        s = min(max(s, 0.0), self.length)
        k = next((i for i, c in enumerate(self.cum[1:]) if c >= s), len(self.pts) - 2)
        (ax, ay), (bx, by), d = self.pts[k], self.pts[k + 1], self.cum[k + 1] - self.cum[k]
        ux, uy = (bx - ax) / d, (by - ay) / d
        return ax + (s - self.cum[k]) * ux, ay + (s - self.cum[k]) * uy, ux, uy

    def beside(self, s, o):
        """The point o metres to the right of the way at s (CARLA: x east, y south, so right is (-uy, ux))."""
        x, y, ux, uy = self.at(s)
        return x - o * uy, y + o * ux


def crossings(way, on_road, step=0.25):
    """[(s0, s1)] along the way that lie on the carriageway; refuges narrower than ISLAND_M are part of a crossing.
    ValueError for a way that starts or ends on it, or runs along it."""
    n = max(1, math.ceil(way.length / step))
    on = [bool(on_road(*way.at(way.length * k / n)[:2])) for k in range(n + 1)]
    if on[0] or on[-1]:
        raise ValueError(f"the route {'starts' if on[0] else 'ends'} on the carriageway")
    out, k = [], 0
    while k <= n:
        if on[k]:
            j = k
            while on[j + 1]:
                j += 1
            s0, s1 = way.length * (k - 0.5) / n, way.length * (j + 0.5) / n
            if out and s0 - out[-1][1] < ISLAND_M:
                s0 = out.pop()[0]
            out.append((s0, s1))
            k = j
        k += 1
    for s0, s1 in out:
        if s1 - s0 > MAX_CROSS_M:
            raise ValueError(f"the route runs {s1 - s0:.0f} m along the carriageway from {s0:.0f} m on")
    return out


def box_hits(px, py, box, t, r):
    """Whether a disc of radius r at (px, py) touches the vehicle box (x, y, yaw deg, speed, half length, half width,
    vx, vy) t seconds on."""
    x, y, yaw, _, hl, hw, vx, vy = box
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    dx, dy = px - x - vx * t, py - y - vy * t
    return abs(dx * c + dy * s) < hl + r and abs(-dx * s + dy * c) < hw + r


class Robot:
    """One delivery robot. step() with the people [(x, y, vx, vy)] and the vehicles' boxes (box_hits) around it."""

    def __init__(self, rid, points, speed_kmh=MAX_ROBOT_KMH, start_s=0.0, at_end="stop", on_road=lambda x, y: False,
                 free=lambda x, y: True, signal=lambda a, b, need: None):
        """free(x, y): whether there is room for it beside its route; signal(a, b, need_s): True: pedestrians have the
        time to cross from a to b now, False: they have not, None: no signal there."""
        self.id, self.start_s, self.at_end = str(rid), float(start_s), at_end
        self.cruise = min(float(speed_kmh), MAX_ROBOT_KMH) / 3.6
        self.on_road, self.free, self.signal = on_road, free, signal
        self.state = "driving"
        self.v = self.o = 0.0
        self.sailed = 0.0
        self.done = False
        self.events = []
        self.crossed = 0
        self._way(Way(points))
        self.yaw = self._heading()

    def _way(self, way):
        self.way, self.crosses = way, crossings(way, self.on_road)
        self.s, self.k = 0.0, 0              # k: the next crossing, or the one it is on (self.go)
        self.go = False
        self.waited = self.stood = 0.0
        self.passing = self.holding = False
        self.vo = 0.0

    def _heading(self):
        _, _, ux, uy = self.way.at(self.s)
        return math.degrees(math.atan2(uy, ux))

    @property
    def pos(self):
        return self.way.beside(self.s, self.o)

    @property
    def vel(self):
        _, _, ux, uy = self.way.at(self.s)
        return self.v * ux - self.vo * uy, self.v * uy + self.vo * ux

    @property
    def on_carriageway(self):
        """On a crossing: the cars yield to it."""
        return self.go

    def _ev(self, name, detail=""):
        self.events.append((name, f"{self.id} {detail}".rstrip()))

    def _show(self, state, name=None, detail=""):
        if state != self.state:
            self.state = state
            if name:
                self._ev(name, detail)

    # -- people
    def _around(self, people):
        """[(ahead of its front, to the right of its route, their speed along, to the right)] of the people near it."""
        x, y, ux, uy = self.way.at(self.s)
        out = []
        for px, py, vx, vy in people:
            dx, dy = px - x, py - y
            if dx * dx + dy * dy < SEE_M * SEE_M:
                out.append((dx * ux + dy * uy - ROBOT_L / 2, -dx * uy + dy * ux, vx * ux + vy * uy, -vx * uy + vy * ux))
        return out

    def _comes_across(self, near):
        """Whether somebody is about to walk across its way."""
        pace = max(self.v, 0.5 * self.cruise)
        for f, d, vf, vd in near:
            if abs(vd) < 0.4 or abs(d - self.o) < CLEAR_M:
                continue
            t = (self.o - d) / vd
            if 0.0 < t < 3.0 and -ROBOT_L - 0.4 < f + (vf - pace) * t < STOP_M:
                return True
        return False

    def _side(self, ahead, near):
        """How far beside its route it can pass the people ahead (m, + right), nearest to where it is; None: no room."""
        far = max(f for f, *_ in ahead) + ROBOT_L + 0.5
        there = [q for q in near if -ROBOT_L - 0.3 < q[0] < far]
        ways = [0.0] + [d + side * (CLEAR_M + 0.05) for _, d, *_ in there for side in (1.0, -1.0)]
        for o in sorted(ways, key=lambda o: (round(abs(o - self.o), 2), -o)):       # as near to the right first
            if abs(o) > MAX_SIDE_M or any(abs(d - o) < CLEAR_M for _, d, *_ in there):
                continue
            n = max(1, math.ceil((far + ROBOT_L) / 0.5))
            pts = [self.way.beside(self.s + (far + ROBOT_L / 2) * k / n, o + e) for k in range(n + 1)
                   for e in (-ROBOT_W / 2, ROBOT_W / 2)]
            if all(self.free(*p) and not self.on_road(*p) for p in pts):
                return o
        return None

    # -- vehicles
    def _may_go(self, c, vehicles):
        """Whether it may start over the crossing (s0, s1) now."""
        a, b = self.way.at(c[0] - KERB_M)[:2], self.way.at(c[1] + KERB_M)[:2]
        width = c[1] - c[0] + ROBOT_L + 2 * KERB_M        # until it is off the road again
        n = max(1, math.ceil(width / 0.25))
        way = [self.way.beside(self.s + (width + KERB_M) * k / n, self.o) for k in range(n + 1)]
        if any(v[3] < 1.0 and box_hits(*p, v, 0.0, ROBOT_W / 2 + 0.2) for v in vehicles for p in way):
            return False                                  # a bus or a queue stands across its way
        light = self.signal(a, b, width / self.cruise + 1.0)
        if light is not None:
            return bool(light)
        return gap_ok(a, b, [(v[0], v[1], v[6], v[7]) for v in vehicles], critical_gap(width, self.cruise))

    def _must_hold(self, vehicles):
        """Whether going on would put it under a vehicle within HOLD_S and holding would not."""
        near = [v for v in vehicles if math.hypot(v[0] - self.pos[0], v[1] - self.pos[1]) < 40.0]
        if not near:
            return False
        # with some room; and without it, for a vehicle that stopped right beside it
        radii = (math.hypot(ROBOT_L, ROBOT_W) / 2 + 0.3, ROBOT_W / 2 + 0.05)
        steps = [0.25 * k for k in range(1, int(HOLD_S / 0.25) + 1)]
        x, y = self.pos
        for box in near:
            for r in radii:
                on = any(box_hits(*self.way.beside(self.s + self.cruise * t, self.o), box, t, r) for t in steps)
                if on and not any(box_hits(x, y, box, t, r) for t in [0.0] + steps):
                    return True
        return False

    def step(self, t, dt, people=(), vehicles=()):
        if t < self.start_s or self.done:
            self.v = self.vo = 0.0
            return
        limit, brake, side = self.cruise, BRAKE, 0.0
        near = self._around(people)
        # the crossing
        c = self.crosses[self.k] if self.k < len(self.crosses) else None
        if self.go and self.s - ROBOT_L / 2 > c[1]:
            self.go, self.k, self.waited = False, self.k + 1, 0.0
            self.crossed += 1
            self._show("driving", "robot_crossed", f"{c[1] - c[0]:.1f} m")
            c = self.crosses[self.k] if self.k < len(self.crosses) else None
        at_kerb = False
        if c is not None and not self.go:
            room = c[0] - KERB_M - ROBOT_L / 2 - self.s
            limit = min(limit, math.sqrt(2.0 * 0.8 * BRAKE * max(0.0, room - 0.02)))
            if room < 0.12:
                at_kerb, limit = True, 0.0
                self._show("waiting", "robot_waits", f"at the kerb, {c[1] - c[0]:.1f} m to cross")
                self.waited += dt
                clear = not any(-0.5 < f < c[1] - c[0] and abs(d - self.o) < CLEAR_M and vf < 0.2 for f, d, vf, _ in near)
                if self.waited >= LOOK_S and clear and self._may_go(c, vehicles):
                    self.go, at_kerb, limit = True, False, self.cruise
                    self._show("crossing", "robot_crosses", f"{c[1] - c[0]:.1f} m after {self.waited:.1f} s")
        # people
        # the same distance at any speed: else it slows for somebody, sees them no more, speeds up and sees them again
        look = 1.0 + STOP_M + self.cruise * 1.5 + self.cruise ** 2 / (2 * BRAKE)
        ahead = [q for q in near if -0.25 < q[0] < look and abs(q[1] - self.o) < CLEAR_M - 0.02]
        nearest = min((q[0] for q in ahead), default=math.inf)
        target, stop = 0.0, False
        if self.go:                                          # on the road: no way round, and no dallying
            target, stop = self.o, nearest < 0.5
        elif not at_kerb:
            to = self._side(ahead, near) if ahead else 0.0
            still = all(math.hypot(q[2], q[3]) < 0.3 for q in ahead)
            if self._comes_across(near):
                target, stop = self.o, True
            elif ahead and not self.passing and nearest >= STOP_M and \
                    min(q[2] for q in ahead) > PASS_SHARE * self.cruise - 0.2:
                target = self.o                              # they walk its way as fast as it would pass: it follows
                limit = min(limit, max(0.0, min(q[2] + 0.6 * (q[0] - FOLLOW_M) for q in ahead)))
            elif ahead:
                if nearest < STOP_M and not (self.passing or (self.stood >= AFTER_YOU_S and still and to is not None)):
                    target, stop = self.o, True
                elif to is None:
                    target = self.o
                    limit = min(limit, math.sqrt(2.0 * 0.8 * BRAKE * max(0.0, nearest - 0.8 * STOP_M)))
                    stop = nearest < STOP_M
                else:                                        # over first, then past
                    if not self.passing:
                        self._ev("robot_passes", f"{abs(to):.1f} m to the {'right' if to > 0 else 'left'}")
                    self.passing, target = True, to
                    need = abs(to - self.o) / SIDE_MPS
                    limit = min(limit, PASS_SHARE * self.cruise, max(0.05, (nearest - 0.35) / max(need, 0.1)))
            else:
                beside = [q for q in near if -ROBOT_L - 0.4 < q[0] < look and abs(q[1]) < CLEAR_M]
                target = self.o if beside else 0.0           # back to its route when nobody is there
                if beside:
                    limit = min(limit, PASS_SHARE * self.cruise)
                elif abs(self.o) < 0.05:
                    self.passing = False
        if stop:
            limit, brake, self.passing = 0.0, HARD_BRAKE, False
            self.stood += dt
            if not self.go:
                self._show("after_you", "robot_after_you", "stops for somebody")
        else:
            self.stood = 0.0
            if self.state == "after_you":
                self._show("driving")
        if self.go:
            hold = self._must_hold(vehicles)
            if hold and not self.holding:
                self._ev("robot_holds", "for a vehicle on the crossing")
            self.holding = hold
            if hold:
                limit, brake = 0.0, HARD_BRAKE
        # the end of the route
        left = self.way.length - self.s
        limit = min(limit, math.sqrt(2.0 * 0.8 * BRAKE * max(0.0, left)) + (0.02 if left > 0.0 else 0.0))
        # move
        self.v = min(self.cruise, max(0.0, self.v + max(-brake * dt, min(ACCEL * dt, limit - self.v))))
        if limit == 0.0 and self.v < 0.02:
            self.v = 0.0
        if self.v > 0.0:
            side = max(-SIDE_MPS * dt, min(SIDE_MPS * dt, target - self.o))
        self.o, self.vo = self.o + side, side / dt
        self.s += self.v * dt
        self.sailed += self.v * dt
        want = self._heading() + (math.degrees(math.atan2(self.vo, max(self.v, 0.3))) if self.v > 0.0 else 0.0)
        turn = (want - self.yaw + 180.0) % 360.0 - 180.0
        self.yaw += max(-TURN_DPS * dt, min(TURN_DPS * dt, turn))
        if self.way.length - self.s < 0.01:
            self._end()

    def _end(self):
        if self.at_end == "return":
            self._ev("robot_arrived", "turns back")
            o = self.o
            self._way(Way(self.way.pts[::-1]))
            self.o, self.v = -o, 0.0
            return
        self.v = self.vo = 0.0
        self.done = True
        self._show("arrived", "robot_arrived", f"after {self.sailed:.0f} m, {self.at_end}")


def route_of_plan(plan, segments):
    """The points (CARLA x, y) of a walker planned by crowdpeds.plan_from on kerb segments (in the net's x, y)."""
    pts = [segments[plan["seg"]].sides[plan["side"]][plan["i"]]]
    pts = [(pts[0][0], -pts[0][1])]
    for leg in plan["legs"]:
        if leg[0] == "walk":
            _, k, side, i, j = leg
            d = 1 if j >= i else -1
            pts += [(p[0], -p[1]) for p in (segments[k].sides[side][q] for q in range(i, j + d, d))]
        elif leg[0] == "cross":
            p = segments[leg[1]].sides[1 - leg[2]][leg[3]]
            pts.append((p[0], -p[1]))
        elif leg[0] == "to":
            pts += [tuple(p) for p in leg[1]]
    return pts


def without_backtracks(pts):
    """The points up to where the way first turns straight back on itself, or comes back to where it was before."""
    out, run = [pts[0]], [0.0]
    for p in pts[1:]:
        if math.dist(p, out[-1]) < 0.05:
            continue
        if len(out) > 1:
            a, b = out[-2], out[-1]
            ux, uy, wx, wy = b[0] - a[0], b[1] - a[1], p[0] - b[0], p[1] - b[1]
            if (ux * wx + uy * wy) < -0.95 * math.hypot(ux, uy) * math.hypot(wx, wy):
                break
        run.append(run[-1] + math.dist(p, out[-1]))
        if any(run[-1] - m > 6.0 and math.dist(p, q) < 2.0 for q, m in zip(out, run)):
            break
        out.append(p)
    return out


def random_routes(segments, centres, radius, count, seed, metres, on_road, min_m=40.0, tries=60):
    """`count` ways over the pavements that start within radius m of one of the centres (CARLA x, y), at most `metres`
    long, with crossings at the marked places and junctions of the kerb segments only (the crowd's own planner), none
    wider than RANDOM_CROSS_M."""
    from .crowdpeds import plan_from
    rng = random.Random(int(seed))
    starts = [(k, side, i) for k, s in enumerate(segments) for side in (0, 1)
              if getattr(s, "walkable", (True, True))[side] for i, (x, y) in enumerate(s.sides[side])
              if any((x - cx) ** 2 + (-y - cy) ** 2 <= radius * radius for cx, cy in centres)]
    params = {"crossings_per_km": 6.0, "jaywalk_share": 0.0, "speed_median": 1.4, "speed_sd": 0.0}
    out = []
    for _ in range(tries * count):
        if not starts or len(out) >= count:
            break
        k, side, i = rng.choice(starts)
        plan = plan_from(segments, params, k, side, i, metres / 1.4, rng)
        pts, run, cut = without_backtracks(route_of_plan(plan, segments)), 0.0, []
        for p in pts:
            run += math.dist(p, cut[-1]) if cut else 0.0
            if run > metres:
                break
            cut.append(p)
        while len(cut) > 1 and on_road(*cut[-1]):
            cut.pop()
        try:
            way = Way(cut) if len(cut) > 1 else None
            if way is not None and way.length >= min_m and \
                    all(s1 - s0 <= RANDOM_CROSS_M for s0, s1 in crossings(way, on_road)):
                out.append(cut)
        except ValueError:                            # along a road, or a start on it: another
            continue
    return out


# -- the robot's look ----------------------------------------------------------------------------------------------

CUBE, CYLINDER = "/Engine/BasicShapes/Cube.Cube", "/Engine/BasicShapes/Cylinder.Cylinder"
WHEEL_M = 0.2


def robot_parts():
    """[(mesh, size m, forward, right, up, roll deg)] from the ground under its middle: four cubes and a lid, on six
    wheels (the engine's shapes only scale evenly)."""
    c = 0.36
    out = [(CUBE, c, sx * (ROBOT_L - c) / 2, sy * (ROBOT_W - c) / 2, WHEEL_M / 2 + c / 2, 0.0)
           for sx in (-1, 1) for sy in (-1, 1)]
    lid = ROBOT_H - WHEEL_M / 2 - c + 0.2
    out.append((CUBE, lid, 0.0, 0.0, ROBOT_H - lid / 2, 0.0))
    return out + [(CYLINDER, WHEEL_M, x, side * (ROBOT_W - 0.8 * WHEEL_M) / 2, WHEEL_M / 2, 90.0)
                  for x in (-0.25, 0.0, 0.25) for side in (-1, 1)]


# -- e-scooters ------------------------------------------------------------------------------------------------------

def is_scooter(type_id):
    return SCOOTER_TAG in str(type_id or "")


def kind(type_id):
    """"scooter" for a SUMO vehicle of a scooter's type, else None (compat.traffic_kind says it)."""
    return "scooter" if is_scooter(type_id) else None


def scooter_type(bp, speed_kmh):
    return f"{bp}{SCOOTER_TAG}{float(speed_kmh):g}"


def scooter_kmh(type_id):
    return float(re.search(re.escape(SCOOTER_TAG) + r"([\d.]+)", type_id).group(1))


def scooter_vtype(bp, cf, probability):
    """The SUMO vType (drivers.bike's, with a scooter's numbers). Its width has the cyclists' space at each side."""
    from .drivers import BIKE, BIKE_SIDE_M, attrs
    length, width, height = SCOOTER_SIZE
    return (f'<vType id="{bp}" vClass="bicycle" probability="{probability}" carFollowModel="{cf}" '
            f'maxSpeed="{scooter_kmh(bp) / 3.6:.3f}" speedFactor="1.5" latAlignment="right" minGapLat="0.4" '
            f'{attrs({**BIKE, **SCOOTER})} length="{length:.2f}" width="{width + 2 * BIKE_SIDE_M:.2f}" '
            f'height="{height:.2f}"/>')


def scooter_draw(type_id, p, rng):
    """drivermix.draw's bike parameters p, made a scooter rider's: the type's acceleration, an own top speed, no red
    lights."""
    mean, sd, least = SCOOTER_SPREAD
    out = {k: v for k, v in p.items() if k not in ("accel", "ebike")}
    share = min(1.0, max(least, rng.gauss(mean, sd)))
    return {**out, "max_speed": round(share * scooter_kmh(type_id) / 3.6, 3), "red_runner": False}


def _blueprint(sc, bikes):
    """The scooters' blueprint: the setting, else the most frequent kind of bicycle."""
    bp = sc.get("blueprint", "auto")
    if bp not in (None, "auto"):
        return str(bp)
    own = {b: w for b, w in (bikes or {}).items() if not is_scooter(b)}
    return max(own, key=lambda b: own[b]).split("#")[0] if own else "vehicle.bh.crossbike"


def add_scooters(tc, log=None):
    """`share` of the bicycle traffic as scooters: a type of their own among traffic.bike_types."""
    sc = (tc.get("micromobility") or {}).get("scooters") or {}
    share, bikes = float(sc.get("share") or 0.0), tc["traffic"].get("bike_types") or {}
    if share <= 0.0 or any(is_scooter(b) for b in bikes):
        return
    kmh = float(sc.get("speed_kmh", 25.0))
    total = sum(float(w) for w in bikes.values()) or 1.0
    rest = 1.0 - min(1.0, share)
    out = {b: float(w) * rest for b, w in bikes.items()} if rest > 0.0 else {}
    out[scooter_type(_blueprint(sc, bikes), kmh)] = total * min(1.0, share)
    tc["traffic"]["bike_types"] = out
    if log:
        log(f"e-scooters: {100 * min(1.0, share):.0f} % of the bicycle traffic, up to {kmh:g} km/h, shown as "
            f"{_blueprint(sc, bikes)} (no scooter mesh)")


def best_route(candidates, link):
    """The cheapest chain over one candidate edge per route point: candidates [[edge, ...], ...]; link(a, b) -> (cost,
    [edges from a to b]) or None. Returns the edges, or None when nothing connects them."""
    best = {e: (0.0, [e]) for e in candidates[0]}
    for nxt in candidates[1:]:
        new = {}
        for b in nxt:
            for a, (cost, edges) in best.items():
                got = (0.0, [a]) if a == b else link(a, b)
                if got is not None and got[1] and (b not in new or cost + got[0] < new[b][0]):
                    new[b] = (cost + got[0], edges + list(got[1])[1:])
        best = new
        if not best:
            return None
    return min(best.values(), key=lambda q: q[0])[1]


class Scooters:
    """The scripted scooters: SUMO vehicles along a route of their own. step() while SUMO does not step."""

    def __init__(self, cfg, tc, to_sumo, net, log=print, traci_mod=None):
        """to_sumo(lat, lon) -> x, y in SUMO's net; net: its sumolib net."""
        self.fleet = [dict(s, _state="waiting", _done=set()) for s in cfg.get("fleet") or []]
        self.kmh = float(cfg.get("speed_kmh", 25.0))
        self.bikes = tc["traffic"].get("bike_types") or {}
        self.bp = _blueprint(cfg, self.bikes)
        self.to_sumo, self.net, self.log = to_sumo, net, log
        self.events = []
        self.traci = traci_mod

    def _near(self, x, y):
        """The edges for bicycles near a point, the nearest first: [(edge id, metres along it)]."""
        for r in (8.0, 20.0, 50.0):
            got = {}
            for lane, d in self.net.getNeighboringLanes(x, y, r):
                e = lane.getEdge()
                if lane.allows("bicycle") and not e.getID().startswith(":") and d < got.get(e.getID(), (1e9,))[0]:
                    pos = lane.getClosestLanePosAndDist((x, y))[0]
                    got[e.getID()] = (d, min(max(pos, 1.0), max(1.0, lane.getLength() - 0.5)))
            if got:
                return [(e, p) for e, (_, p) in sorted(got.items(), key=lambda q: q[1][0])[:4]]
        raise ValueError("no road or path for bicycles within 50 m of a route point")

    def _type(self):
        """The scooters' type: the traffic's, else a copy of its bicycle's with a scooter's numbers."""
        tr, tid = self.traci, scooter_type(self.bp, self.kmh)
        have = tr.vehicletype.getIDList()
        if tid in have:
            return tid
        from .drivers import BIKE_SIDE_M
        base = next((b for b in self.bikes if b in have), "DEFAULT_BIKETYPE")
        vt = tr.vehicletype
        vt.copy(base, tid)
        vt.setMaxSpeed(tid, self.kmh / 3.6)
        vt.setSpeedFactor(tid, 1.5)
        vt.setAccel(tid, SCOOTER["accel"])
        vt.setDecel(tid, SCOOTER["decel"])
        vt.setLength(tid, SCOOTER_SIZE[0])
        vt.setWidth(tid, SCOOTER_SIZE[1] + 2 * BIKE_SIDE_M)
        return tid

    def _start(self, s):
        tr, tid, sid = self.traci, self._type(), SID + str(s["id"])
        near = [self._near(*self.to_sumo(*p)) for p in s["route"]]

        def link(a, b):
            # with the shared type only: findRoute deletes a vehicle's own copy (type@vid) with its test vehicle, and
            # SUMO then reads freed memory
            r = tr.simulation.findRoute(a, b, tid)
            return (r.length, list(r.edges)) if r.edges else None
        edges = best_route([[e for e, _ in q] for q in near], link)
        if not edges:
            raise ValueError("no way for bicycles along its route")
        first, last = dict(near[0]).get(edges[0], 0.0), dict(near[-1]).get(edges[-1])
        tr.route.add(sid, edges)
        tr.vehicle.add(sid, sid, typeID=tid, departPos=f"{first:.1f}", departLane="best", departSpeed="0",
                       arrivalPos=f"{last:.1f}" if last is not None and (len(edges) > 1 or last > first + 5.0) else "max")
        self.events.append(("scooter_start", f"{s['id']} {len(edges)} edges, {self._own(s):g} km/h sumo:{sid}"))

    def _own(self, s):
        return float(s.get("speed_kmh") or self.kmh)

    def step(self, t):
        if self.traci is None:
            import traci
            self.traci = traci
        tr = self.traci
        due = [s for s in self.fleet if s["_state"] == "waiting" and t >= float(s.get("start_s", 0.0))]
        riding = [s for s in self.fleet if s["_state"] in ("added", "riding")]
        if not due and not riding:
            return
        for s in due:
            try:
                self._start(s)
                s["_state"] = "added"
            except Exception as err:  # noqa: BLE001 - one bad route must not stop the trial
                s["_state"] = "failed"
                self.log(f"e-scooter {s['id']}: not started ({type(err).__name__}: {err})")
                self.events.append(("micro_failed", f"{s['id']} {err}"))
        there = set(tr.vehicle.getIDList()) if riding else set()
        for s in riding:
            sid = SID + str(s["id"])
            if sid not in there:
                if s["_state"] == "riding":
                    s["_state"] = "arrived"
                    self.events.append(("scooter_arrived", str(s["id"])))
                continue
            if s["_state"] == "added":               # after the bridge gave it a rider of the traffic's (drivermix)
                s["_state"] = "riding"
                tr.vehicle.setMaxSpeed(sid, self._own(s) / 3.6)
            for k, trg in enumerate(s.get("triggers") or []):
                if k in s["_done"] or t < float(trg.get("at_s", 0.0)) or \
                        ("at_m" in trg and tr.vehicle.getDistance(sid) < float(trg["at_m"])):
                    continue
                s["_done"].add(k)
                tr.vehicle.setMaxSpeed(sid, max(0.1, float(trg["speed_kmh"]) / 3.6))
                self.events.append(("scooter_speed", f"{s['id']} {float(trg['speed_kmh']):g} km/h"))


# -- in a trial ------------------------------------------------------------------------------------------------------

class _Body:
    """A robot as the yielding, the scripted cars and the logs see an actor."""

    type_id = "robot.delivery"
    is_alive = True

    def __init__(self, carla, robot, aid):
        self.carla, self.robot, self.id, self.z = carla, robot, aid, 0.0

    def get_location(self):
        return self.carla.Location(*self.robot.pos, self.z)

    def get_velocity(self):
        vx, vy = self.robot.vel
        return self.carla.Vector3D(vx, vy, 0.0)

    def get_transform(self):
        return self.carla.Transform(self.get_location(), self.carla.Rotation(yaw=self.robot.yaw))


class Micro:
    """The robots and scripted scooters of a trial (run.py). step() before the CARLA tick, scooters.step() while SUMO
    stands still."""

    PEOPLE_EVERY = 4                # ticks between looks at the people
    DRAW_EVERY = 2

    def __init__(self, world, geo, cfg, scooters, on_road, free, signal, centres, segments, duration, debug=None,
                 queue=None, client=None, ground=None, log=print):
        """segments(): crowdpeds' kerb segments, asked for only when random robots are wanted; ground(x, y): z."""
        import carla
        self.carla, self.world, self.client, self.log = carla, world, client, log
        self.debug, self.queue, self.ground = debug, queue, ground or (lambda x, y: 0.0)
        self.scooters = scooters
        self.events = []                      # (name, actor id, detail)
        self.robots, self.looks, self.touching = [], {}, set()
        self.ticks, self._people = 0, []
        self.visual = cfg.get("visual", "auto")
        rc = cfg.get("robots") or {}
        self.display = bool(rc.get("display", True))
        kmh = float(rc.get("speed_kmh", MAX_ROBOT_KMH))
        specs = [dict(s, _pts=[geo.to_carla(*p) for p in s["route"]]) for s in rc.get("fleet") or []]
        n = int(rc.get("count") or 0)
        if n > 0:
            metres = max(60.0, kmh / 3.6 * float(duration))
            ways = random_routes(segments(), centres, float(rc.get("radius_m", 150.0)), n, int(rc.get("seed", 1)),
                                 min(600.0, metres), on_road)
            if len(ways) < n:
                log(f"delivery robots: {len(ways)} of {n} random ones found a way over the pavements here")
            specs += [{"id": f"robot{k + 1}", "_pts": w, "at_end": "return"} for k, w in enumerate(ways)]
        for s in specs:
            try:
                r = Robot(s["id"], s["_pts"], s.get("speed_kmh") or kmh, s.get("start_s", 0.0), s.get("at_end", "stop"),
                          on_road, free, signal)
            except ValueError as err:
                log(f"delivery robot {s['id']}: left out, {err}")
                self.events.append(("micro_failed", "", f"{s['id']} {err}"))
                continue
            self.robots.append(_Body(carla, r, -2000 - len(self.robots)))
        if self.robots:
            log(f"delivery robots: {len(self.robots)}, {sum(len(b.robot.crosses) for b in self.robots)} crossings on their "
                f"ways")

    # -- who is where
    def _live(self):
        return [b for b in self.robots if b.id in self.looks and not (b.robot.done and b.robot.at_end == "remove")]

    @property
    def walkers(self):
        """The robots as walkers, for SumoYield: it decides itself who is on the road."""
        return self._live()

    def on_road(self):
        """The robots on a crossing, for the scripted cars and the automated ones."""
        return [b for b in self._live() if b.robot.on_carriageway]

    def bodies(self):
        """[(x, y, vx, vy, radius)] for the crowd, which walks round them."""
        return [(*b.robot.pos, *b.robot.vel, 0.45) for b in self._live()]

    def _height(self, r):
        """The ground under the robot, from points 2 m apart that are asked once each, ahead of it."""
        k, out = int(r.s // 2.0), []
        known = r.way.__dict__.setdefault("heights", {})
        for j in (k, k + 1):
            if j not in known:
                z = float(self.ground(*r.way.at(2.0 * j)[:2]))
                before = known.get(j - 1)
                # a jump of more than half a metre in 2 m is something else than pavement (an awning, a car's roof)
                known[j] = before if before is not None and abs(z - before) > 0.5 else z
            out.append(known[j])
        f = r.s / 2.0 - k
        return out[0] + f * (out[1] - out[0])

    # -- the look
    def _spawn(self, b):
        carla, actors = self.carla, []
        r = b.robot
        b.z = self._height(r)
        if self.visual not in ("none", None, False):
            try:
                lib = self.world.get_blueprint_library()
                for mesh, size, *_ in robot_parts():
                    bp = lib.find("static.prop.mesh")
                    bp.set_attribute("mesh_path", mesh)
                    bp.set_attribute("scale", f"{size:.3f}")
                    bp.set_attribute("mass", "1.0")              # Movable; then held by us, as the ships' shapes
                    a = self.world.spawn_actor(bp, carla.Transform(carla.Location(*r.pos, b.z + 0.5 + 0.4 * len(actors))))
                    a.set_simulate_physics(False)
                    a.set_collisions(False)
                    actors.append(a)
            except (RuntimeError, IndexError) as err:
                self.log(f"delivery robots: no shapes on this server ({err}); drawn with lines")
                for a in actors:
                    a.destroy()
                actors = []
        if actors:
            b.id = actors[0].id
        self.looks[b.id] = actors
        x, y = r.pos
        self.events.append(("robot_spawn", b.id, f"{r.id} at {x:.1f},{y:.1f},{b.z:.1f} {3.6 * r.cruise:.1f} km/h "
                                                 f"{'shapes' if actors else 'no actor'}"))

    def _move(self, b):
        carla, r = self.carla, b.robot
        x, y = r.pos
        c, s = math.cos(math.radians(r.yaw)), math.sin(math.radians(r.yaw))
        for a, (_, _, f, d, up, roll) in zip(self.looks[b.id], robot_parts()):
            self.queue(carla.command.ApplyTransform(a.id, carla.Transform(
                carla.Location(x + f * c - d * s, y + f * s + d * c, b.z + up), carla.Rotation(yaw=r.yaw, roll=roll))))

    def _draw(self, b, life):
        from . import look
        from .ai import stroke_text
        carla, r = self.carla, b.robot
        L, col = carla.Location, lambda rgb: carla.Color(*look.debug_colour(rgb))
        x, y = r.pos
        c, s = math.cos(math.radians(r.yaw)), math.sin(math.radians(r.yaw))

        def at(f, d, up):
            return L(x + f * c - d * s, y + f * s + d * c, b.z + up)

        def line(p, q, rgb, thick):
            self.debug.draw_line(at(*p), at(*q), thickness=thick, color=col(rgb), life_time=life)
        hl, hw = ROBOT_L / 2, ROBOT_W / 2
        if not self.looks[b.id]:                             # no shapes: the box's edges
            for z in (WHEEL_M / 2, ROBOT_H):
                ring = [(hl, hw, z), (hl, -hw, z), (-hl, -hw, z), (-hl, hw, z)]
                for p, q in zip(ring, ring[1:] + ring[:1]):
                    line(p, q, (230, 230, 230), 0.03)
        line((-hl + 0.05, hw - 0.05, ROBOT_H), (-hl + 0.05, hw - 0.05, 1.3), (200, 200, 200), 0.015)      # the flag
        for k in range(3):
            line((-hl + 0.05, hw - 0.05, 1.3 - 0.05 * k), (-hl - 0.2, hw - 0.05, 1.27 - 0.05 * k), (255, 110, 0), 0.04)
        if not self.display:
            return
        word, rgb = STATES[r.state]
        for side in (1.0, -1.0):
            line((side * (hl + 0.03), -0.8 * hw, 0.42), (side * (hl + 0.03), 0.8 * hw, 0.42), rgb, 0.04)
            if word:
                # read by somebody in front of that end: letters run to the reader's right
                stroke_text(self.debug, at(side * hl, 0.0, 0.85), L(side * s, -side * c, 0.0), L(0.0, 0.0, 1.0), word,
                            height=0.16, colour=col(rgb), life=life, thickness=0.02)

    # -- per tick
    def step(self, t, dt, people=(), vehicles=lambda: ()):
        """people: the actors on foot; vehicles(): box_hits' rows of the vehicles, asked for only with robots."""
        if not self.robots:
            return
        if self.ticks % self.PEOPLE_EVERY == 0:
            self._people = []
            for w in people:
                try:
                    p, v = w.get_location(), w.get_velocity()
                    self._people.append((p.x, p.y, v.x, v.y))
                except RuntimeError:
                    pass
        cars = list(vehicles())
        for b in self.robots:
            r = b.robot
            if b.id not in self.looks:
                if t < r.start_s:
                    continue
                self._spawn(b)
            elif r.done and r.at_end == "remove":
                self._remove(b)
                continue
            r.step(t, dt, self._people + [(*o.robot.pos, *o.robot.vel) for o in self._live() if o is not b], cars)
            b.z = self._height(r)
            self.events += [(name, b.id, detail) for name, detail in r.events]
            r.events.clear()
            hit = any(box_hits(*r.pos, box, 0.0, ROBOT_W / 2) for box in cars)
            if hit and b.id not in self.touching:
                self.events.append(("robot_hit", b.id, f"{r.id} touched by a vehicle"))
            (self.touching.add if hit else self.touching.discard)(b.id)
            if self.queue is not None:
                self._move(b)
            if self.debug is not None and self.visual not in ("none", None, False) and self.ticks % self.DRAW_EVERY == 0:
                self._draw(b, 3.0 * dt)
        self.ticks += 1

    def records(self):
        """logger.drone_rows' records, with the display's state."""
        zero = self.carla.Vector3D(0.0, 0.0, 0.0)
        return [(b.robot.id, "robot", b.type_id, b.id, b.get_transform(), b.get_velocity(), zero, b.robot.state)
                for b in self._live()]

    def log_frame(self, logger, t, frame):
        for name, aid, detail in self.events:
            logger.event(t, frame, name, aid, detail)
        self.events.clear()
        if self.scooters is not None:
            for name, detail in self.scooters.events:
                logger.event(t, frame, name, "", detail)
            self.scooters.events.clear()
        if self.robots:
            logger.drone_rows(t, frame, self.records())

    def summary(self):
        return {"robots": len(self.robots), "driven_m": {b.robot.id: round(b.robot.sailed, 1) for b in self.robots},
                "crossings": {b.robot.id: b.robot.crossed for b in self.robots},
                "scooters": {str(s["id"]): s["_state"] for s in (self.scooters.fleet if self.scooters else [])}}

    def _remove(self, b):
        for a in self.looks.get(b.id) or []:
            try:
                a.destroy()
            except RuntimeError:
                pass
        if b.id in self.looks:
            self.looks[b.id] = []

    def close(self):
        for b in self.robots:
            self._remove(b)


def wanted(tc):
    """Whether the trial has robots or scripted scooters (a share of the bicycles alone needs no Micro)."""
    mc = tc.get("micromobility") or {}
    rc = mc.get("robots") or {}
    return bool(rc.get("fleet") or int(rc.get("count") or 0) > 0 or (mc.get("scooters") or {}).get("fleet"))


def boxes(sync, actors=()):
    """box_hits' rows of SUMO's vehicles (the bridge's poses) and of CARLA's own (participants' and scripted cars)."""
    out, seen = [], set()
    for cid, (x, y, yaw, speed, hl, hw) in list((getattr(sync, "poses", None) or {}).items()):
        a = math.radians(yaw)
        out.append((x, y, yaw, speed, hl, hw, speed * math.cos(a), speed * math.sin(a)))
        seen.add(cid)
    for v in actors:
        if v is None or v.id in seen:
            continue
        try:
            tf, u, e = v.get_transform(), v.get_velocity(), v.bounding_box.extent
        except RuntimeError:
            continue
        out.append((tf.location.x, tf.location.y, tf.rotation.yaw, math.hypot(u.x, u.y), e.x, e.y, u.x, u.y))
    return out


def make(tc, world, client, geo, mdir, sumo_net, offset, on_road, crowd, centres, duration, debug, queue, log=print):
    """The trial's Micro, or None. Called by run.py once the crowd and the yielding stand."""
    if not wanted(tc):
        return None
    cfg = tc["micromobility"]
    from . import crowdpeds
    from .geo import level_ground
    from .pedsignals import PedSignals
    signals = getattr(crowd, "signals", None)
    if signals is None:
        signals = PedSignals.from_sumo(sumo_net, offset)
    cmap = world.get_map()
    walls = getattr(crowd, "walls", None)
    if walls is None:
        try:
            walls = crowdpeds.building_walls(mdir)
        except Exception as err:  # noqa: BLE001 - a refinement: robots that do not know the facades
            log(f"delivery robots: no building walls ({type(err).__name__}: {err})")

    def free(x, y):
        return walls is None or not walls(x, y, 0.1)

    def segments():
        return getattr(crowd, "segments", None) or crowdpeds.kerb_segments(geo.net)

    def to_sumo(lat, lon):
        x, y = geo.to_carla(lat, lon)
        return x + offset[0], offset[1] - y
    sc = cfg.get("scooters") or {}
    scooters = Scooters(sc, tc, to_sumo, sumo_net, log) if sc.get("fleet") else None
    return Micro(world, geo, cfg, scooters, on_road or (lambda x, y: False), free,
                 lambda a, b, need: signals.may_cross(a, b, need_s=need), centres, segments, duration, debug, queue, client,
                 lambda x, y: level_ground(world, cmap, x, y)[0], log)


# -- config checks (validate.py) -------------------------------------------------------------------------------------

def _number(v, lo, hi):
    return isinstance(v, (int, float)) and not isinstance(v, bool) and lo <= v <= hi


def check_config(tc, where, duration, error, warn, points):
    mc = tc.get("micromobility") or {}
    if not mc:
        return
    w = f"{where} micromobility"
    if not isinstance(mc, dict):
        error(w, "needs a mapping (visual, robots, scooters)")
        return
    if mc.get("visual", "auto") not in ("auto", "shapes", "none"):
        error(f"{w} visual", f"{mc['visual']!r} is not auto, shapes or none")
    rc, sc = mc.get("robots") or {}, mc.get("scooters") or {}
    for name, sec in (("robots", rc), ("scooters", sc)):
        if not isinstance(sec, dict):
            error(f"{w} {name}", "needs a mapping")
            return
    if not isinstance(rc.get("count", 0), int) or isinstance(rc.get("count"), bool) or not 0 <= rc.get("count", 0) <= 30:
        error(f"{w} robots count", "must be a whole number, 0 to 30 (each robot is 11 actors)")
    if not _number(rc.get("radius_m", 150), 20, 2000):
        error(f"{w} robots radius_m", "must be 20 to 2000 m")
    if not isinstance(rc.get("seed", 1), int):
        error(f"{w} robots seed", "must be a whole number")
    if not isinstance(rc.get("display", True), bool):
        error(f"{w} robots display", "is true or false")
    if not _number(sc.get("share", 0.0), 0, 1):
        error(f"{w} scooters share", "is a share of the bicycle traffic: 0 to 1")
    elif sc.get("share") and (tc.get("traffic") or {}).get("bikes_per_hour") == 0:
        warn(f"{w} scooters share", "traffic.bikes_per_hour is 0: a share of no bicycles")
    bp = sc.get("blueprint", "auto")
    if bp not in ("auto", None) and not (isinstance(bp, str) and bp.startswith("vehicle.") and "#" not in bp):
        error(f"{w} scooters blueprint", f"{bp!r} is not auto or a vehicle's blueprint id")
    ids = {str(a.get("id")) for a in tc.get("agents") or [] if isinstance(a, dict)}
    ids |= {str(p.get("role")) for p in tc.get("participants") or [] if isinstance(p, dict)}
    for name, sec, keys, top in (("robots", rc, ROBOT_KEYS, MAX_ROBOT_KMH), ("scooters", sc, SCOOTER_KEYS,
                                                                            MAX_SCOOTER_KMH)):
        if not _number(sec.get("speed_kmh", 1.0), 0.5, top):
            error(f"{w} {name} speed_kmh", f"must be 0.5 to {top:g} km/h")
        fleet = sec.get("fleet") or []
        if not isinstance(fleet, (list, tuple)):
            error(f"{w} {name} fleet", "needs a list")
            continue
        for i, s in enumerate(fleet):
            ws = f"{w} {name} fleet[{i}]"
            if not isinstance(s, dict):
                error(ws, "needs a mapping")
                continue
            for k in sorted(set(s) - keys):
                error(ws, f"unknown key {k!r} ({', '.join(sorted(keys))})")
            if s.get("id") in (None, ""):
                error(ws, "needs an id")
            elif str(s["id"]) in ids:
                error(ws, f"id {s['id']!r} is taken")
            elif not re.fullmatch(r"[\w.-]+", str(s["id"])):
                error(ws, "id: letters, digits, _ . - only")
            ids.add(str(s.get("id")))
            route = s.get("route")
            if not isinstance(route, (list, tuple)) or len(route) < 2:
                error(f"{ws} route", "needs at least two [lat, lon] points")
            else:
                points(f"{ws} route", route, "any")
            if s.get("speed_kmh") is not None and not _number(s["speed_kmh"], 0.5, top):
                error(f"{ws} speed_kmh", f"must be 0.5 to {top:g} km/h")
            if not _number(s.get("start_s", 0.0), 0, 1e6):
                error(f"{ws} start_s", "must be 0 or more")
            elif duration and s.get("start_s", 0.0) >= duration:
                warn(f"{ws} start_s", "after the trial's end")
            if s.get("at_end", "stop") not in AT_END:
                error(f"{ws} at_end", f"{s.get('at_end')!r} is not {', '.join(AT_END)}")
            triggers = s.get("triggers") or []
            if not isinstance(triggers, (list, tuple)):
                error(f"{ws} triggers", "needs a list")
                continue
            for k, trg in enumerate(triggers):
                if not isinstance(trg, dict) or set(trg) - {"at_m", "at_s", "speed_kmh"} or "speed_kmh" not in trg or \
                        not set(trg) & {"at_m", "at_s"}:
                    error(f"{ws} trigger {k + 1}", "needs {at_m or at_s, speed_kmh}")
                elif not _number(trg["speed_kmh"], 0, top) or not all(_number(trg.get(q, 0), 0, 1e6)
                                                                      for q in ("at_m", "at_s")):
                    error(f"{ws} trigger {k + 1}", f"speed_kmh 0 to {top:g}, at_m and at_s 0 or more")
