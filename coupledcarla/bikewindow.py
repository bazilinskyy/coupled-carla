"""Cyclists where the driver will see them: a rolling window that keeps the place's share of bikes in the traffic
around each driving participant.

SUMO's bikes ride the whole map (cycling.py: 70 % along the cycle network), so the place's bike rate (CROWD's
bicycles per motor vehicle, crowdtraffic.py) holds over the map but not in a driver's few hundred metres: the
Eindhoven twin clip (2026-11-28, 4,600 cars and 1,040 bikes an hour, bikes 20 % of the vehicles on the map) had no
cyclist in the chase camera's 20 s. The window, like the crowd's (crowdwindow.py):

- covers, for a driver with a planned route (the SUMO driver: route_xy), the bike lanes within `band_m` of its
  route from `behind_m` behind it to `ahead_m` ahead; for any other driving participant, those within `radius_m`;
- every `check_s` counts the SUMO vehicles in it; when the bikes fall short of the place's bikes per motor vehicle
  times the motor vehicles there, it adds SUMO bikes on its far part (`spawn_min_m` .. `ahead_m` ahead, never
  nearer than `spawn_min_m` to a participant or camera), on cycle tracks first (lanes for bikes only, `track_weight`
  times as likely), each with a route to a bike edge 300-1500 m away;
- sends `oncoming_share` of those far bikes the other way: on a lane running against the route (on the driver's own
  street when it has one: a contraflow lane), routed back along it to a bike lane `back_m` behind the driver, so they ride towards the camera and past it (the Delft canal take,
  2026-12-12: 12 bikes in the window, every one on a random trip, and none came down the canal street in 20 s);
- takes its own bikes off again once they are `drop_m` from every participant (out of sight), and keeps at most
  `max_bikes` of them.

So cyclists appear where they are seen at the place's rate, on every map: nothing here knows a place. Settings:
traffic.cycling.window (config.py). The pure parts (bike_lanes, target, candidates) need no SUMO or CARLA.
"""
import math
import random

DEFAULTS = {
    "enabled": "auto",       # "auto": on when a participant drives and the place's bike rate is known (CROWD)
    "ahead_m": 250.0,        # m of a driver's route ahead that the window covers
    "behind_m": 30.0,        # m around the car that stay in it
    "band_m": 40.0,          # m either side of the route (cycle tracks beside the road, side streets)
    "radius_m": 150.0,       # without a route: around the car
    "spawn_min_m": 70.0,     # new bikes at least this far from any participant or camera (the bridge hides 60 m)
    "check_s": 2.0,          # s of simulation between checks
    "max_bikes": 40,         # the window's own bikes at once
    "drop_m": 320.0,         # its bikes are taken off this far from every participant
    "track_weight": 3.0,     # how much likelier a lane for bikes only (a cycle track) is than a shared one
    "ratio": "auto",         # bikes per motor vehicle in the window, or "auto": the place's (crowdtraffic.py, x the
                             # place type's bikes / motor vehicles, landuse.py)
    "per_km": "auto",        # at least this many bikes per km of window, or "auto": traffic._bikes_per_route_km (the
                             # crowd's walkers per km x CROWD's bicycles per person x the place type's bikes)
    "near_m": 20.0,          # with a camera-aware hidden() (the living city's): new bikes from this far, wherever no
                             # participant or film camera sees them (frustum to 110 m)
    "oncoming_share": 0.5,   # share of the new bikes (far, and near-field ones where a lane on the driver's own street
                             # runs against the route) that ride against the route, back past the driver
    "back_m": 150.0,         # ... to a bike lane this far behind the driver (past the camera before they end)
    "field_m": 120.0,        # the near field: behind_m behind .. field_m ahead; it is filled to per_km first, with
                             # bikes on lanes running along the route, out of sight (beside or behind the camera),
                             # routed on along it, so they ride past the camera into its picture
}
ANCHOR_KINDS = ("driver", "av_passenger")


def settings(tc):
    """traffic.cycling.window over DEFAULTS with "enabled" resolved for the trial (and the ratio it keeps)."""
    tr = tc.get("traffic") or {}
    cfg = {**DEFAULTS, **((tr.get("cycling") or {}).get("window") or {})}
    ratio = cfg["ratio"] if cfg["ratio"] != "auto" else tr.get("_bikes_per_motor")
    cfg["ratio"] = float(ratio) if ratio is not None else None
    per_km = cfg["per_km"] if cfg["per_km"] != "auto" else tr.get("_bikes_per_route_km")
    cfg["per_km"] = float(per_km) if per_km else 0.0
    en = cfg["enabled"]
    if en == "auto":
        kinds = [p.get("kind", "driver") for p in (tc.get("participants") or []) if isinstance(p, dict)]
        en = any(k in ANCHOR_KINDS for k in kinds) and bool(cfg["ratio"]) and bool(tr.get("bikes_per_hour"))
    cfg["enabled"] = bool(en) and en not in ("off", "false") and bool(cfg["ratio"])
    return cfg


def target(ratio, motors, per_km=0.0, km=0.0):
    """Bikes the window should hold: `ratio` bikes per motor vehicle for `motors` in it, at least per_km x km."""
    by_ratio = int(math.floor(ratio * motors + 0.5)) if ratio and motors > 0 else 0
    return max(by_ratio, int(math.floor((per_km or 0.0) * (km or 0.0) + 0.5)))


def window_km(anchor, cfg):
    """km of route (or of the circle's diameter) one anchor's window covers."""
    ri = anchor.get("ri")
    if ri is not None and ri.length > 0:
        return (min(cfg["ahead_m"], max(0.0, ri.length - anchor.get("s", 0.0))) + cfg["behind_m"]) / 1000.0
    return 2.0 * cfg["radius_m"] / 1000.0


def bike_lanes(net, offset, min_len=15.0, sample_m=20.0):
    """[(lane id, edge id, lane index, length, CARLA x, CARLA y, bikes only, CARLA heading, [(lane pos, CARLA x,
    CARLA y)] every sample_m)] of the net's lanes bikes may ride (sumolib net; offset: BridgeHelper.offset, CARLA x
    = SUMO x - off x, CARLA y = -(SUMO y - off y)); x, y: the lane's middle."""
    out = []
    for e in net.getEdges():
        if e.getFunction() == "internal":
            continue
        for lane in e.getLanes():
            if not lane.allows("bicycle") or lane.getLength() < min_len:
                continue
            shape = lane.getShape()
            sx, sy = shape[len(shape) // 2]
            only = not lane.allows("passenger")
            (ax, ay), (bx, by) = shape[0][:2], shape[-1][:2]
            heading = math.degrees(math.atan2(-(by - ay), bx - ax))     # CARLA yaw of the lane's direction
            out.append((lane.getID(), e.getID(), lane.getIndex(), lane.getLength(), sx - offset[0],
                        -(sy - offset[1]), only, heading,
                        [(s, x - offset[0], -(y - offset[1])) for s, x, y in _along(shape, sample_m)]))
    return out


def _along(shape, step):
    """(distance along, x, y) every `step` m along a polyline, from step / 2."""
    out, s, carry = [], 0.0, step / 2.0
    for (x0, y0, *_), (x1, y1, *_) in zip(shape, shape[1:]):
        L = math.hypot(x1 - x0, y1 - y0)
        while carry <= L and L > 0:
            out.append((s + carry, x0 + (x1 - x0) * carry / L, y0 + (y1 - y0) * carry / L))
            carry += step
        s += L
        carry -= L
    return out


def in_field(x, y, anchor, cfg):
    """Whether CARLA (x, y) is in the anchor's near field (behind_m .. field_m ahead along its route, or within
    field_m of it)."""
    ri = anchor.get("ri")
    if ri is not None and ri.length > 0:
        s0 = anchor.get("s", 0.0)
        return math.hypot(x - anchor["x"], y - anchor["y"]) <= cfg["behind_m"] or \
            ri.inside(x, y, s0 - cfg["behind_m"], s0 + cfg.get("field_m", 120.0), cfg["band_m"])
    return math.hypot(x - anchor["x"], y - anchor["y"]) <= min(cfg["radius_m"], cfg.get("field_m", 120.0))


def route_heading(anchor, x, y):
    """CARLA yaw of the anchor's route where (x, y) projects onto it (its own yaw without a route)."""
    ri = anchor.get("ri")
    if ri is None or ri.length <= 0:
        return anchor.get("yaw", 0.0)
    got = ri.project(x, y, 200.0)
    s = got[0] if got else anchor.get("s", 0.0)
    pts = ri.pts
    i = min(range(len(pts)), key=lambda k: abs(pts[k][2] - s))
    j = min(len(pts) - 1, i + 1)
    i = j - 1 if j > 0 else i
    return math.degrees(math.atan2(pts[j][1] - pts[i][1], pts[j][0] - pts[i][0])) if j != i else anchor.get("yaw", 0.0)


def against_route(lane, anchor, tol=40.0):
    """Whether a bike lane (bike_lanes' tuple) runs against the anchor's route where it lies (within tol deg of the
    opposite direction): a bike on it rides towards the driver."""
    if len(lane) < 8:          # a lane without its heading: not known to run against it
        return False
    d = abs((lane[7] - route_heading(anchor, lane[4], lane[5]) + 180.0) % 360.0 - 180.0)
    return d >= 180.0 - tol


def on_own_street(lanes, anchor, street_m=12.0):
    """Of the lanes (bike_lanes' tuples), those whose middle lies within street_m of the anchor's route (the driver's
    own street: a contraflow bike lane on it, not the street across a canal 20 m away), or all of them when none
    does."""
    ri = anchor.get("ri")
    if ri is None or ri.length <= 0:
        return list(lanes)
    own = [l for l in lanes if ri.project(l[4], l[5], street_m) is not None]
    return own or list(lanes)


def point_behind(anchor, back_m):
    """CARLA (x, y) on the anchor's route back_m behind it (before the route's start: on along its first leg), or
    None without a route."""
    ri = anchor.get("ri")
    if ri is None or ri.length <= 0 or len(ri.pts) < 2:
        return None
    s = anchor.get("s", 0.0) - back_m
    pts = ri.pts
    if s <= pts[0][2]:
        (x0, y0, s0), (x1, y1, s1) = pts[0], pts[1]
        k = (s - s0) / max(s1 - s0, 1e-9)
        return x0 + (x1 - x0) * k, y0 + (y1 - y0) * k
    for (x0, y0, s0), (x1, y1, s1) in zip(pts, pts[1:]):
        if s0 <= s <= s1:
            k = (s - s0) / max(s1 - s0, 1e-9)
            return x0 + (x1 - x0) * k, y0 + (y1 - y0) * k
    return pts[-1][0], pts[-1][1]


def in_zone(x, y, anchor, cfg, spawn=False, near=None):
    """Whether CARLA (x, y) lies in an anchor's window ({"x", "y", "yaw", "ri", "s"}); spawn: in its far part (from
    near, default spawn_min_m)."""
    ri = anchor.get("ri")
    d = math.hypot(x - anchor["x"], y - anchor["y"])
    lo = cfg["spawn_min_m"] if near is None else near
    if ri is not None and ri.length > 0:
        s0 = anchor.get("s", 0.0)
        if spawn:
            return d >= lo and ri.inside(x, y, s0 + lo, s0 + cfg["ahead_m"], cfg["band_m"])
        return d <= cfg["behind_m"] or ri.inside(x, y, s0, s0 + cfg["ahead_m"], cfg["band_m"])
    if d > cfg["radius_m"]:
        return False
    if not spawn:
        return True
    a = math.radians(anchor.get("yaw", 0.0))
    return d >= lo and (x - anchor["x"]) * math.cos(a) + (y - anchor["y"]) * math.sin(a) >= 0.0


def candidates(lanes, anchor, cfg, viewers=(), hidden=None):
    """Indices of the bike lanes in the anchor's spawn zone where a new bike appears unseen: with hidden (x, y) ->
    bool (the living city's: participants and film cameras' frustums), from near_m and wherever hidden says so;
    without, not within spawn_min_m of any viewer (x, y)."""
    out = []
    for i, ln in enumerate(lanes):
        x, y = ln[4], ln[5]
        if hidden is not None:
            if not in_zone(x, y, anchor, cfg, spawn=True, near=cfg.get("near_m", 20.0)):
                continue
            try:
                if not hidden(x, y):
                    continue
            except Exception:  # noqa: BLE001 - when in doubt, not here
                continue
        else:
            if not in_zone(x, y, anchor, cfg, spawn=True):
                continue
            if any(math.hypot(x - vx, y - vy) < cfg["spawn_min_m"] for vx, vy in viewers):
                continue
        out.append(i)
    return out


class BikeWindow:
    """Keeps the place's share of SUMO bikes around the driving participants (see the module doc). anchors:
    [{"actor", "route": callable() -> CARLA polyline or None}]; viewers: callable() -> [(x, y)] of everyone who looks
    (participants, film cameras); poses: the bridge's {carla id: (x, y, ...)}; ids: callable() -> {carla id: SUMO id}.
    """

    def __init__(self, anchors, lanes, cfg, bike_types, viewers, poses, ids, log=print, seed=1, traci=None,
                 offset=(0.0, 0.0), hidden=None):
        self.anchors, self.lanes, self.cfg = anchors, lanes, cfg
        self.offset = offset            # BridgeHelper.offset: CARLA x = SUMO x - off x, y = -(SUMO y - off y)
        self.hidden = hidden            # (x, y) -> True where nobody sees a bike appear (livingcity.hidden)
        self.bike_types = list(bike_types.items()) if isinstance(bike_types, dict) else [(b, 1) for b in bike_types]
        self.viewers, self.poses, self.ids = viewers, poses, ids
        self.log, self.rng = log, random.Random(seed + 211)
        self.traci = traci
        self.last, self.last_log, self.n = None, 0.0, 0
        self.mine = set()
        self.broken = False
        self.pending = {}       # own bikes added, not shown in CARLA yet: {SUMO id: t added}
        self.near_pending = set()       # ... of them added in the near field
        self.added_near = 0
        self.added_oncoming = 0         # far bikes sent against the route, back past the driver
        self._t = 0.0
        self.added = self.dropped = self.failed = 0
        self.seen = []          # (t, bikes, motors, target) per check
        self._routes = {}
        self.by_edge = {}
        self._spot = {}         # lane index -> where on it an oncoming near-field bike starts (_field_candidates)
        for ln in lanes:
            self.by_edge.setdefault(ln[1], ln)

    def _tr(self):
        if self.traci is None:
            import traci
            self.traci = traci
        return self.traci

    def _anchor(self, n, a):
        from .crowdwindow import RouteIndex
        try:
            tf = a["actor"].get_transform()
        except RuntimeError:
            return None
        x, y = tf.location.x, tf.location.y
        ri = None
        if a.get("route") is not None:
            try:
                poly = a["route"]() or []
            except Exception:  # noqa: BLE001 - no route: the radius
                poly = []
            if len(poly) >= 2:
                key = (len(poly), tuple(poly[0]), tuple(poly[-1]))
                got = self._routes.get(n)
                if got is None or got[0] != key:
                    got = (key, RouteIndex(poly))
                    self._routes[n] = got
                ri = got[1]
        return {"x": x, "y": y, "yaw": tf.rotation.yaw, "ri": ri, "s": ri.locate(x, y) if ri is not None else 0.0}

    def step(self, t):
        """Checks the windows every check_s; never fails the trial (an error is logged once and the window stops)."""
        if self.broken:
            return
        try:
            self._step(t)
        except Exception as err:  # noqa: BLE001 - a refinement: the trial goes on without it
            self.broken = True
            self.log(f"bike window: stopped ({type(err).__name__}: {err})")

    def _step(self, t):
        if self.last is not None and t - self.last < self.cfg["check_s"]:
            return
        self.last = self._t = t
        anchors = [an for an in (self._anchor(n, a) for n, a in enumerate(self.anchors)) if an is not None]
        if not anchors:
            return
        ids = self.ids()
        bikes = motors = 0
        for cid, p in list(self.poses.items()):
            sid = ids.get(cid, "")
            if sid.startswith("ego_") or not any(in_zone(p[0], p[1], an, self.cfg) for an in anchors):
                continue
            if sid.startswith("bike"):
                bikes += 1
            else:
                motors += 1
        shown = set(ids.values())       # bikes added in the last 20 s that CARLA does not show yet count too
        self.pending = {v: t0 for v, t0 in self.pending.items() if v not in shown and t - t0 < 20.0}
        near = sum(1 for cid, p in list(self.poses.items()) if ids.get(cid, "").startswith("bike")
                   and any(in_field(p[0], p[1], an, self.cfg) for an in anchors))
        near += sum(1 for v in self.pending if v in self.near_pending)
        bikes += len(self.pending)
        km = sum(window_km(an, self.cfg) for an in anchors)
        want = target(self.cfg["ratio"], motors, self.cfg.get("per_km", 0.0), km)
        self.seen.append((round(t, 1), bikes, motors, want))
        self._drop(anchors)
        viewers = [(an["x"], an["y"]) for an in anchors] + list(self.viewers() or [])
        field_km = sum((self.cfg["behind_m"] + self.cfg.get("field_m", 120.0)) / 1000.0 for _ in anchors)
        want_near = int(math.floor(self.cfg.get("per_km", 0.0) * field_km + 0.5))
        added_near = 0
        if self.hidden is not None and want_near > near and len(self.mine) < int(self.cfg["max_bikes"]):
            for _ in range(min(want_near - near, int(self.cfg["max_bikes"]) - len(self.mine), 3)):
                if self._add(self.rng.choice(anchors), viewers, near=True):
                    added_near += 1
        if want > bikes + added_near and len(self.mine) < int(self.cfg["max_bikes"]):
            for _ in range(min(want - bikes - added_near, int(self.cfg["max_bikes"]) - len(self.mine), 4)):
                an = self.rng.choice(anchors)
                self._add(an, viewers)
        if t - self.last_log >= 30.0:
            self.last_log = t
            self.log(f"bike window: t {t:.0f} s, {bikes} bikes for {motors} motor vehicles in the drivers' windows "
                     f"(the place's {self.cfg['ratio']:.3f} per motor vehicle and {self.cfg.get('per_km', 0.0):.1f} per "
                     f"km want {want}); {self.added} added, "
                     f"{self.dropped} taken off" + (f", {self.failed} not placed" if self.failed else ""))

    def _drop(self, anchors):
        tr = self._tr()
        try:
            live = set(tr.vehicle.getIDList())
        except Exception:  # noqa: BLE001
            return
        self.pending = {v: t0 for v, t0 in self.pending.items() if v in live or self._t - t0 < 20.0}
        self.mine = {v for v in self.mine if v in live or v in self.pending}    # not inserted yet: still ours
        for vid in list(self.mine):
            if vid not in live:
                continue
            try:
                sx, sy = tr.vehicle.getPosition(vid)
            except Exception:  # noqa: BLE001
                continue
            off = self.offset
            x, y = sx - off[0], -(sy - off[1])
            if all(math.hypot(x - an["x"], y - an["y"]) > self.cfg["drop_m"] for an in anchors):
                try:
                    tr.vehicle.remove(vid)
                    self.mine.discard(vid)
                    self.pending.pop(vid, None)
                    self.dropped += 1
                except Exception:  # noqa: BLE001
                    pass

    def _field_candidates(self, anchor, against=False):
        """Bike lanes in the near field where nobody sees a bike appear, running along the route (within 40 deg of
        its direction), so the bike rides on past the camera; against: running against it (within 40 deg of the
        opposite direction: a contraflow lane on the driver's own street, contraflow.py), so the bike rides
        towards the camera and past it."""
        out = []
        for i, ln in enumerate(self.lanes):
            if against:      # a long lane counts where a piece of it lies in the field (the bike starts there)
                if not against_route(ln, anchor):
                    continue
                spot = None
                for s, x, y in (ln[8] if len(ln) > 8 else [(ln[3] / 2.0, ln[4], ln[5])]):
                    try:
                        if in_field(x, y, anchor, self.cfg) and (self.hidden is None or self.hidden(x, y)):
                            spot = s
                            break
                    except Exception:  # noqa: BLE001
                        continue
                if spot is not None:
                    self._spot[i] = spot
                    out.append(i)
                continue
            if not in_field(ln[4], ln[5], anchor, self.cfg):
                continue
            elif abs((ln[7] - route_heading(anchor, ln[4], ln[5]) + 180.0) % 360.0 - 180.0) > 40.0:
                continue
            try:
                if not self.hidden(ln[4], ln[5]):
                    continue
            except Exception:  # noqa: BLE001
                continue
            out.append(i)
        return out

    def _ahead_destination(self, anchor):
        """A bike lane near the route 250-450 m ahead of the anchor (the bike rides along it), else None."""
        ri = anchor.get("ri")
        if ri is None or ri.length <= 0:
            return None
        s0 = anchor.get("s", 0.0)
        pts = [p for p in ri.pts if s0 + 250.0 <= p[2] <= s0 + 450.0] or [ri.pts[-1]]
        x, y, _ = pts[len(pts) // 2]
        near = [l for l in self.lanes if math.hypot(l[4] - x, l[5] - y) <= 60.0]
        return self.rng.choice(near)[1] if near else None

    def _behind_destination(self, anchor):
        """A bike lane near the route back_m behind the anchor, running against the route if there is one (an
        oncoming bike's destination: it ends its trip out of the camera's sight), else None."""
        back = float(self.cfg.get("back_m", 150.0))
        near = []
        for d in (back, back / 2.0, 40.0):     # nearer when nothing lies that far behind (a route starting at a bridge)
            xy = point_behind(anchor, d)
            if xy is None:
                return None
            near = [l for l in self.lanes if math.hypot(l[4] - xy[0], l[5] - xy[1]) <= 60.0]
            if near:
                break
        opp = [l for l in near if against_route(l, anchor)]
        return self.rng.choice(on_own_street(opp or near, anchor))[1] if near else None

    def _add(self, anchor, viewers, tries=6, near=False):
        cand = self._field_candidates(anchor) if near else \
            candidates(self.lanes, anchor, self.cfg, viewers, self.hidden)
        back = None
        if near and anchor.get("ri") is not None and \
                self.rng.random() < float(self.cfg.get("oncoming_share", 0.0)):
            # the near field too gets its share of bikes riding towards the camera, on a lane against the route on
            # the driver's own street (a contraflow street's bike edge): the Delft canal street's near field was
            # filled with bikes riding along the route only
            opp = self._field_candidates(anchor, against=True)
            opp = [i for i in opp if id(self.lanes[i]) in
                   {id(l) for l in on_own_street([self.lanes[j] for j in opp], anchor)}]
            back = self._behind_destination(anchor) if opp else None
            if back is not None:
                cand = opp
        if not cand:
            self.failed += 1
            return False
        if not near and anchor.get("ri") is not None and \
                self.rng.random() < float(self.cfg.get("oncoming_share", 0.0)):
            opp = [i for i in cand if against_route(self.lanes[i], anchor)]
            own = {id(l) for l in on_own_street([self.lanes[i] for i in opp], anchor)}
            opp = [i for i in opp if id(self.lanes[i]) in own]
            back = self._behind_destination(anchor) if opp else None
            if back is not None:
                cand = opp
        w = [self.cfg["track_weight"] if self.lanes[i][6] else 1.0 for i in cand]
        tr = self._tr()
        for _ in range(tries):
            ln = self.lanes[self.rng.choices(cand, w)[0]]
            bp = self.rng.choices([b for b, _ in self.bike_types], [float(v) for _, v in self.bike_types])[0]
            try:
                first = back if back is not None else self._ahead_destination(anchor) if near else None
                route = self._route(tr, ln, bp, first=first)
                if not route:
                    continue        # no way on from here: a bike on its lane alone vanished at the lane's end
                self.n += 1
                vid, rid = f"bikewin{self.n}", f"bikewin_r{self.n}"
                tr.route.add(rid, route)
                i_ln = self.lanes.index(ln)
                pos = min(max(2.0, self._spot[i_ln]), max(2.5, ln[3] - 2.0)) if near and back is not None and \
                    i_ln in self._spot else self.rng.uniform(2.0, max(2.5, ln[3] - 2.0))
                tr.vehicle.add(vid, rid, typeID=bp, departLane=str(ln[2]), departPos=f"{pos:.1f}", departSpeed="max")
                tr.vehicle.setColor(vid, self._colour())
                self.mine.add(vid)
                self.pending[vid] = self._t
                if near:
                    self.near_pending.add(vid)
                    self.added_near += 1
                if back is not None:
                    self.added_oncoming += 1
                self.added += 1
                return True
            except Exception:  # noqa: BLE001 - SUMO would not take it there: another lane
                continue
        self.failed += 1
        return False

    def _route(self, tr, ln, bp, dests=4, first=None):
        """A route from lane ln's edge to `first` (the near field's lane ahead on the driver's route) or a bike edge
        300-1500 m away (up to `dests` destinations tried), or None.
        Never the lane's edge alone: SUMO takes a bike off at the end of its route, and the window's bikes start
        ahead of the driver, so the TU/e take (2026-11-29) showed one vanish at the junction 30 m in front of the
        car after its 69 m one-edge route."""
        for k in range(dests):
            dest = first if (k == 0 and first) else self._destination(ln)
            if not dest:
                return None
            try:
                edges = list(tr.simulation.findRoute(ln[1], dest, bp).edges)
            except Exception:  # noqa: BLE001 - not reachable from here
                continue
            if len(edges) >= 2 and edges[0] == ln[1]:
                return edges
        return None

    def _destination(self, ln):
        x, y = ln[4], ln[5]
        far = [l for l in self.lanes if 300.0 <= math.hypot(l[4] - x, l[5] - y) <= 1500.0]
        return self.rng.choice(far)[1] if far else None

    def _colour(self):
        from .fleet import BIKE_COLORS, COLORS
        names = [k for k in BIKE_COLORS if k in COLORS]
        r, g, b = COLORS[self.rng.choices(names, [BIKE_COLORS[k] for k in names])[0]]
        return (int(r), int(g), int(b), 255)

    def summary(self):
        s = self.seen
        n = len(s) or 1
        return {"broken": self.broken, "added": self.added, "added_near": self.added_near,
                "added_oncoming": self.added_oncoming, "dropped": self.dropped, "failed": self.failed, "checks": len(s),
                "bikes_mean": round(sum(x[1] for x in s) / n, 2), "motors_mean": round(sum(x[2] for x in s) / n, 2),
                "target_mean": round(sum(x[3] for x in s) / n, 2), "ratio": self.cfg["ratio"]}


def make(tc, parts, sync, net, offset, viewers, log=print, hidden=None):
    """A BikeWindow for the trial's driving participants (run.py), or None (off, nobody drives, no bike rate)."""
    cfg = settings(tc)
    if not cfg["enabled"]:
        return None
    anchors = []
    for p in parts:
        if p.kind not in ANCHOR_KINDS or getattr(p, "actor", None) is None:
            continue
        route = getattr(getattr(p, "input", None), "route_xy", None)
        anchors.append({"actor": p.actor, "route": (lambda f=route: f(1000.0)) if callable(route) else None})
    if not anchors:
        return None
    lanes = bike_lanes(net, offset)
    if not lanes:
        return None

    def ids():
        return {cid: sid for sid, cid in sync.sumo2carla_ids.items()}
    w = BikeWindow(anchors, lanes, cfg, (tc.get("traffic") or {}).get("bike_types") or {}, viewers, sync.poses,
                   ids, log, int((tc.get("traffic") or {}).get("seed", 1)), offset=offset, hidden=hidden)
    log(f"bike window: around {len(anchors)} driving participant(s), {len(lanes)} bike lanes "
        f"({sum(1 for ln in lanes if ln[6])} for bikes only), {cfg['ratio']:.3f} bikes per motor vehicle, at least "
        f"{cfg.get('per_km', 0.0):.1f} per km of window" + ("; new bikes wherever no camera sees them" if hidden else ""))
    return w
