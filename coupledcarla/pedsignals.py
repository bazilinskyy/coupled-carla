"""Walkers cross at signals with their light, and scramble crossings get their all-pedestrian phase.

SUMO's net has no pedestrian crossings here (no sidewalks, see README), so its signal programmes have no pedestrian
phases and the crowd (crowdpeds.py) crossed at junctions on gap acceptance alone, also where the cars had green.
Now:

- PedSignals: a crowd walker about to cross near a signalised junction may start only when every signalised vehicle
  stream that crosses its path there shows red: the SUMO links whose stop line lies within NEAR_M of the crossing
  and whose lane runs across the crossing line. Gap acceptance still applies on top (turning vehicles), and SUMO
  vehicles still yield to walkers on the road (yielding.py). A crossing with no such stream is unsignalised.
  red_remaining() also says how long those streams stay red (the programme's phases ahead): scramble.py's walkers
  start only while the walk signal shows, run when it runs out and wait through the flashing.
- crossing_heads: where the pedestrian signal heads of those crossings stand (both ends, on the kerb, facing across);
  signals.py spawns and lights them by the same rule (walk while every crossing stream is red);
- Scramble crossings (scramble.py's model, README "Busy and scramble crossings"): junctions with a scramble
  crossing in OSM (`crossing:scramble=yes`, Shibuya's; a twin without map.osm asks Overpass once and caches
  real/osm_crossings.json) get an all-pedestrian phase: every vehicle stream of every light of the junction red for
  lead + walk + flashing + clearance seconds, in step across the junction's lights (one cycle, offset 0).
- Junction controllers where SUMO's lights cannot give pedestrians a phase: the SUMO net made from the OpenDRIVE has
  one light per OpenDRIVE signal, all green together (42 s green, 3 s amber, 3 s red), so a crossing at a
  signalised junction outside the Netherlands never saw its cars stopped for more than 3 s, and at Shibuya only 5 of
  the junction's links had a light at all. With traffic.walkers.crossings.busy_lights (auto: when the trial runs
  SUMO's lights) the signalised junctions get signalplan.py's controllers (one light per junction, stages from the
  conflicts; static, cycle from the stages), and a scramble junction's nodes a controller even where OSM put no
  signal on them.
"""
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

NEAR_M = 20.0          # stop lines this close to a crossing control it
AMBER_S = 3           # amber for streams still green when the all-pedestrian phase starts
SCRAMBLE_REACH_M = 60  # a scramble tag this close to a traffic light's junction belongs to it
SCRAMBLE_CLUSTER_M = 60.0   # scramble-tagged OSM points this close to each other are one junction
SCRAMBLE_NODE_M = 32.0      # SUMO nodes this close to a scramble junction's centre are part of it
MIN_PED_RED_S = 10.0   # a light whose links are never red together this long gives walkers no time to cross
LOOKAHEAD_S = 300.0    # red_remaining looks this far ahead in a programme


def _seg_dist(px, py, a, b):
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    u = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2)) if L2 > 0 else 0.0
    return math.hypot(px - ax - u * dx, py - ay - u * dy)


def crossing_links(links, a, b, near=NEAR_M):
    """The (tls, index) of links that control a crossing a-b (CARLA x, y): stop line within `near` m of the crossing,
    lane direction across it (more than 45 deg from the crossing line). links: [(tls, index, (x, y) stop point,
    (dx, dy) lane direction)] in CARLA coordinates."""
    ux, uy = b[0] - a[0], b[1] - a[1]
    L = math.hypot(ux, uy) or 1.0
    ux, uy = ux / L, uy / L
    out = []
    for tls, idx, (x, y), (dx, dy) in links:
        if _seg_dist(x, y, a, b) > near:
            continue
        n = math.hypot(dx, dy) or 1.0
        if abs((dx * ux + dy * uy) / n) > math.cos(math.radians(45.0)):
            continue                                  # runs along the crossing, not across it
        out.append((tls, idx))
    return out


OUT_NEAR_M = 8.0      # a link's outgoing lane starting this close to a crossing crosses it too (turning traffic)


def leaving_links(out_links, a, b, near=OUT_NEAR_M):
    """The (tls, index) of links whose vehicles leave the junction across the crossing a-b: their outgoing lane starts
    within `near` m of it, running across it. The stop-line rule (crossing_links) misses them: at the Shibuya scramble
    walkers crossed the west arm on the south approach's green, whose turning cars drive out over that crosswalk, and
    a taxi turning into the east arm met walkers on its green (refilm46, 2026-11-29). out_links: as net_links' but with
    the outgoing lane's first point and direction."""
    return crossing_links(out_links, a, b, near)


def exclusive(ctl, links):
    """ctl with every link of its scramble lights (pedsignals names them scramble<k>): a scramble crossing has an
    exclusive pedestrian phase, and people cross its crosswalks only in that all-pedestrian walk, not on a parallel
    green. The crowd crossed Shibuya's east crosswalk whenever its own streams were red, also while the other
    approaches drove and a bus that had entered on its green was still leaving the box over that crosswalk: the bus
    stood there for them into the walk (2026-12-05, pt32_0). links: [(tls, index, ...)] (net_links)."""
    sc = {t for t, _ in ctl if str(t).startswith("scramble")}
    if not sc:
        return ctl
    return sorted(set(ctl) | {(t, i) for t, i, *_ in links if t in sc})


def all_red(states, controlling):
    """Whether every controlling link shows red in states {tls: state string}."""
    return all(states.get(tls, "")[idx:idx + 1] in ("r", "R") for tls, idx in controlling)


def net_links(net, offset, leaving=False):
    """[(tls, index, (x, y), (dx, dy))] of every signalised link of a sumolib net, in CARLA coordinates (the bridge's
    offset: CARLA = (x - off_x, off_y - y)): the incoming lane's stop point and direction, or with leaving the
    outgoing lane's first point and direction."""
    out = []
    for tls in net.getTrafficLights():
        for in_lane, out_lane, idx in tls.getConnections():
            shape = (out_lane if leaving else in_lane).getShape()
            if len(shape) < 2:
                continue
            (x0, y0), (x1, y1) = (shape[0], shape[1]) if leaving else (shape[-2], shape[-1])
            px, py = (x0, y0) if leaving else (x1, y1)
            out.append((tls.getID(), idx, (px - offset[0], offset[1] - py), (x1 - x0, -(y1 - y0))))
    return out


def red_ahead(phases, i, left, idxs, horizon=LOOKAHEAD_S):
    """Seconds the links idxs stay red from now: phases [(duration, state, ...)] of the running programme, i the
    current phase, left the seconds left in it; 0 when one of them is not red now."""
    if not phases or not 0 <= i < len(phases):
        return 0.0
    red = (lambda st: all(st[k:k + 1] in ("r", "R") for k in idxs))
    if not red(phases[i][1]):
        return 0.0
    r, j = max(0.0, float(left)), i
    for _ in range(len(phases)):
        j = (j + 1) % len(phases)
        if j == i or not red(phases[j][1]):
            return min(r, horizon) if j != i else horizon
        r += float(phases[j][0])
        if r >= horizon:
            return horizon
    return min(r, horizon)


def red_behind(phases, i, left, idxs, horizon=LOOKAHEAD_S):
    """Seconds the links idxs have been red up to now (the programme's phases behind; red_ahead's mirror); 0 when
    one of them is not red now."""
    if not phases or not 0 <= i < len(phases):
        return 0.0
    red = (lambda st: all(st[k:k + 1] in ("r", "R") for k in idxs))
    if not red(phases[i][1]):
        return 0.0
    r, j = max(0.0, float(phases[i][0]) - float(left)), i
    for _ in range(len(phases) - 1):
        j = (j - 1) % len(phases)
        if not red(phases[j][1]):
            break
        r += float(phases[j][0])
        if r >= horizon:
            return horizon
    return min(r, horizon)


ASPECT_ORDER = ("walk", "flash", "clear", "dont")    # the most restrictive of several lights wins


def aspect(phases, i, left, idxs, timing):
    """What a pedestrian signal over a crossing shows, and how long its streams stay red: ("walk" | "flash" |
    "clear" | "dont", seconds). A programme with declared pedestrian phases (signalprogrammes: walk, walk-flash,
    walk-clear) shows them by name and "dont" in every other phase; any other programme by scramble.stage() on its
    phases ahead and behind (walk once the streams have been red lead_s, flashing in the last flash_s before the
    clearance), the rule the crowd's walkers follow."""
    from .signalprogrammes import PED_PHASES, ped_timing
    if not phases or not 0 <= i < len(phases):
        return "dont", 0.0
    if not all(phases[i][1][k:k + 1] in ("r", "R") for k in idxs):
        return "dont", 0.0
    rem = red_ahead(phases, i, left, idxs)
    name = phases[i][2] if len(phases[i]) > 2 else ""
    if name in PED_PHASES:
        return PED_PHASES[name], rem
    if ped_timing(phases):
        return "dont", rem
    from .scramble import stage
    return stage(True, rem, red_behind(phases, i, left, idxs), timing), rem


def wait_ahead(phases, i, left, idxs, timing):
    """(seconds until the walk starts, the whole wait's length) at a crossing over links idxs of one light: a
    declared programme's (signalprogrammes) until its phase named walk, any other's until every stream is red, plus
    lead_s. The whole wait is the cycle less the walk and its flashing. (0, 0) when the programme never walks.
    Japan's wait bars count it down (signals.py)."""
    from .signalprogrammes import PED_PHASES
    n = len(phases or ())
    if not n or not 0 <= i < n:
        return 0.0, 0.0
    declared = any(len(p) > 2 and p[2] in PED_PHASES for p in phases)

    def walks(k):
        if declared:
            return PED_PHASES.get(phases[k][2] if len(phases[k]) > 2 else "") == "walk"
        return all(phases[k][1][j:j + 1] in ("r", "R") for j in idxs)
    if walks(i):
        return 0.0, 0.0
    t, k = max(0.0, float(left)), i
    for _ in range(n):
        k = (k + 1) % n
        if walks(k):
            break
        t += float(phases[k][0])
    else:
        return 0.0, 0.0
    cycle = sum(float(p[0]) for p in phases)
    if declared:
        walk = sum(float(p[0]) for p in phases if len(p) > 2 and PED_PHASES.get(p[2]) in ("walk", "flash"))
    else:
        t += float(timing.get("lead_s", 0.0))
        walk = float(timing.get("walk_s", 0.0)) + float(timing.get("flash_s", 0.0))
    return t, max(t, cycle - walk)


def links_wait(ctl, logic_of, timing):
    """wait_ahead over controlling links [(tls, index)]: the longest wait of the lights (the walk starts when all of
    them allow it), with its whole length."""
    by = {}
    for tls, k in ctl:
        by.setdefault(tls, []).append(k)
    best = (0.0, 0.0)
    for tls, idxs in by.items():
        phases, i, left = logic_of(tls)
        w = wait_ahead(phases, i, left, idxs, timing)
        if w[0] > best[0]:
            best = w
    return best


def head_row(aspect_, now):
    """The lit row of a pedestrian head showing aspect_ at time now: the walking figure (row 2) on "walk", the walking
    figure flashing at 1 Hz on "flash" (lit in the first half of each second, None while dark), the standing figure
    (row 0) on "clear" and "dont"."""
    if aspect_ == "walk":
        return 2
    if aspect_ == "flash":
        return 2 if (now % 1.0) < 0.5 else None
    return 0


def sumo_logic():
    """logic_of(tls) -> (phases [(duration, state, name)], phase index, seconds left) through TraCI, the programmes
    read once per light and programme."""
    import traci
    progs = {}

    def logic_of(tls):
        pid = traci.trafficlight.getProgram(tls)
        if (tls, pid) not in progs:
            ph = []
            for lg in traci.trafficlight.getAllProgramLogics(tls):
                if lg.programID == pid:
                    ph = [(float(p.duration), p.state, getattr(p, "name", "") or "") for p in lg.phases]
            progs[(tls, pid)] = ph
        left = traci.trafficlight.getNextSwitch(tls) - traci.simulation.getTime()
        return progs[(tls, pid)], traci.trafficlight.getPhase(tls), left
    return logic_of


def links_aspect(ctl, logic_of, timing):
    """aspect() over controlling links [(tls, index)] of one or more lights: the most restrictive, the shortest red.
    A light running a declared programme with pedestrian stages (signalprogrammes.py) rules alone where it controls
    the crossing: its all-pedestrian stage is the junction's, as for the crowd's walkers (a scramble site follows its
    first leg), so a feeder light's stream over the same crosswalk (Shibuya's tls1466, a stop line 3.6 m before the
    junction) does not hold the head at "don't walk" through the walk."""
    from .signalprogrammes import PED_PHASES
    by = {}
    for tls, k in ctl:
        by.setdefault(tls, []).append(k)
    logic = {tls: logic_of(tls) for tls in by}
    declared = [t for t in by if any(len(p) > 2 and p[2] in PED_PHASES for p in logic[t][0] or ())]
    if declared:
        by = {t: by[t] for t in declared}
    worst, rem = "walk", LOOKAHEAD_S
    for tls, idxs in by.items():
        phases, i, left = logic[tls]
        a, r = aspect(phases, i, left, idxs, timing)
        if ASPECT_ORDER.index(a) > ASPECT_ORDER.index(worst):
            worst = a
        rem = min(rem, r)
    return (worst, rem) if by else ("dont", 0.0)


HEAD_BEYOND_M = 0.6     # a pedestrian head's pole this far beyond the road's edge at the crossing's end
HEAD_REACH_M = 25.0     # a crossing's end is looked for at most this far from its middle
HEAD_APART_M = 1.5      # two heads facing the same way closer than this are one
END_SLACK_M = 3.0       # ... and at most this far past the crosswalk's own end: a head stands at the kerb where its
                        # crosswalk lands, never across a junction or down the street
CYCLE_PAST_M = 4.0      # a head on a cycle path moves past it along the walking line, at most this far
ASIDE_M = 0.3           # the pole stands this far beside the crosswalk's edge, not in the walkers' landing
ISLAND_M = 1.5          # a strip off the road narrower than this (a gap between carriageways, a painted median) is
                        # passed over: a head stands on a kerb or a refuge island at least this wide


def _axes(poly, links_near):
    """Candidate directions (unit (x, y)) of a crossing's walking line: the crosswalk's own sides (an OpenDRIVE
    crosswalk is a rectangle, an OSM crossing a strip across its road) and across the nearest signalised stream's
    lane. The lane alone was wrong at junctions: the nearest stop line there is often the cross street's, so at the
    mouth of a side street the line ran down that street, and the heads stood 6-20 m away on the pavement facing
    along it (Shibuya, 2026-12-12)."""
    out = []

    def add(dx, dy):
        L = math.hypot(dx, dy)
        if L < 1e-6:
            return
        dx, dy = dx / L, dy / L
        if any(abs(dx * ox + dy * oy) > math.cos(math.radians(10.0)) for ox, oy in out):
            return
        out.append((dx, dy))
    for i in range(len(poly)):
        (x0, y0), (x1, y1) = poly[i], poly[(i + 1) % len(poly)]
        if math.hypot(x1 - x0, y1 - y0) > 0.5:
            add(x1 - x0, y1 - y0)
    if links_near:
        dx, dy = links_near[0][3]
        add(-dy, dx)
    return out


def _extent(poly, cx, cy, ux, uy):
    """How far the crosswalk reaches from (cx, cy) along (ux, uy)."""
    return max(0.0, max((x - cx) * ux + (y - cy) * uy for x, y in poly))


def crossing_heads(polygons, links, on_road, near=NEAR_M, step=0.25, on_cycle=None):
    """Where the pedestrian heads of the signalised crossings stand: [(x, y, travel yaw (deg), [(tls, index)])] in
    CARLA coordinates, two per crossing, one at each end of the crosswalk: on the kerb (HEAD_BEYOND_M past where the
    walking line leaves the road for a strip at least ISLAND_M wide: a narrow median or gap is passed over), beside
    the crosswalk (ASIDE_M past its edge, on the side of its approach's stop line where that is off the road and
    the kerb is still within HEAD_BEYOND_M + 0.6 m: not round a corner into the pavement), each
    facing along the crossing towards the people waiting at the other end, as the far-side heads of Dutch, British,
    Japanese, Spanish and US crossings do (travel yaw: the direction the head's lenses face away from,
    signals.regional_points' convention). The walking line is the candidate direction (_axes) along which the road
    is narrowest from the crosswalk's middle, both ends within END_SLACK_M of the crosswalk's own ends; an end that
    does not reach a kerb there gets no head. A crossing (a polygon [(x, y)] in CARLA coordinates: the map's
    crosswalks, stoplines.crossings with y flipped) is signalised when a signalised link (net_links) controls it
    (crossing_links). on_road(x, y): a carriageway lane of the map is there; on_cycle(x, y) (optional): a cycle
    path the map's lanes lack is there (cyclepaths.Surfaces): a head that would stand on one moves on along the
    walking line past it (Dutch heads stand on the island between, or beyond the cycle path, never on it)."""
    out = []
    for poly in polygons:
        if len(poly) < 3:
            continue
        cx = sum(p[0] for p in poly) / len(poly)
        cy = sum(p[1] for p in poly) / len(poly)
        cand = sorted(((math.hypot(x - cx, y - cy), (tls, i, (x, y), d)) for tls, i, (x, y), d in links
                       if math.hypot(x - cx, y - cy) <= near), key=lambda t: t[0])
        if not cand:
            continue
        if not on_road(cx, cy):                       # the crossing's middle is not on a road: not a road crossing
            continue

        def off(nx, ny, t, sgn):
            return not on_road(cx + sgn * nx * t, cy + sgn * ny * t)

        def kerb(nx, ny, sgn):
            """Metres from the middle to the first strip off the road wide enough for the pole, or None."""
            limit = min(HEAD_REACH_M, _extent(poly, cx, cy, sgn * nx, sgn * ny) + END_SLACK_M)
            t = step
            while t <= limit:
                if all(off(nx, ny, t + k * step, sgn) for k in range(int(round(ISLAND_M / step)) + 1)):
                    return t
                t += step
            return None
        best = None
        for nx, ny in _axes(poly, [c[1] for c in cand]):
            ends = {sgn: kerb(nx, ny, sgn) for sgn in (1.0, -1.0)}
            found = [e for e in ends.values() if e is not None]
            if not found:
                continue
            score = (-len(found), sum(found))          # both ends at a kerb first, then the narrowest road
            if best is None or score < best[0]:
                best = (score, nx, ny, ends)
        if best is None:
            continue
        _score, nx, ny, ends = best
        a = (cx - nx * HEAD_REACH_M, cy - ny * HEAD_REACH_M)
        b = (cx + nx * HEAD_REACH_M, cy + ny * HEAD_REACH_M)
        ctl = crossing_links([c[1] for c in cand], a, b, near)
        if not ctl:
            continue
        mx, my = -ny, nx                              # along the road (across the walking line)
        sx, sy = next(((x, y) for _d, (t, i, (x, y), _dd) in cand if (t, i) in set(ctl)), cand[0][1][2])
        first = 1.0 if (sx - cx) * mx + (sy - cy) * my >= 0 else -1.0    # the approach's side of the crosswalk
        for sgn in (1.0, -1.0):
            edge = ends[sgn]
            if edge is None:                          # never reaches a kerb near the crosswalk's end
                continue
            hx, hy = cx + sgn * nx * (edge + HEAD_BEYOND_M), cy + sgn * ny * (edge + HEAD_BEYOND_M)
            back = HEAD_BEYOND_M + 0.6
            for side in (first, -first):              # beside the crosswalk, off the road, still at its kerb
                w = _extent(poly, cx, cy, side * mx, side * my) + ASIDE_M
                px, py = hx + side * mx * w, hy + side * my * w
                if not on_road(px, py) and on_road(px - sgn * nx * back, py - sgn * ny * back):
                    hx, hy = px, py
                    break
            if on_cycle is not None and on_cycle(hx, hy):           # not on a cycle path: past it, else before it
                def free(t):
                    px, py = hx + sgn * nx * t, hy + sgn * ny * t
                    return not on_cycle(px, py) and not on_road(px, py)
                t = step
                while t <= CYCLE_PAST_M and not (free(t) and free(t + ASIDE_M)):
                    t += step
                if t > CYCLE_PAST_M:            # a cycle path along the walking line or a wide one: the strip
                    t = -step                   # between it and the kerb, when there is one
                    while t >= -HEAD_BEYOND_M and not free(t):
                        t -= step
                    t = t if t >= -HEAD_BEYOND_M else None
                else:
                    t += ASIDE_M
                if t is not None:
                    hx, hy = hx + sgn * nx * t, hy + sgn * ny * t
            yaw = math.degrees(math.atan2(sgn * ny, sgn * nx))      # lenses face back across (-sgn * axis)
            if any(math.hypot(hx - x, hy - y) < HEAD_APART_M and abs((yaw - w_ + 180) % 360 - 180) < 45
                   for x, y, w_, _ in out):
                continue
            out.append((hx, hy, yaw, exclusive(sorted(set(ctl)), links)))
    return out


class PedSignals:
    """crowdpeds.CrowdSim asks may_cross(a, b): True (the streams crossing it are red), False (one is not) or None
    (no signal controls it); scramble.py asks red_remaining(controlling links) as well."""

    def __init__(self, links, state_of, logic_of=None, out_links=None):
        self.links, self.state_of = links, state_of     # state_of(tls) -> SUMO state string
        self.out_links = out_links or []                # net_links(leaving=True): traffic leaving across a crossing
        # logic_of(tls) -> (phases [(duration, state, name)], current phase index, seconds left in it)
        self.logic_of = logic_of
        self._cache = {}

    @classmethod
    def from_sumo(cls, net, offset):
        import traci
        return cls(net_links(net, offset), traci.trafficlight.getRedYellowGreenState, sumo_logic(),
                   net_links(net, offset, leaving=True))

    def controlling(self, a, b):
        key = (round(a[0], 1), round(a[1], 1), round(b[0], 1), round(b[1], 1))
        ctl = self._cache.get(key)
        if ctl is None:
            ctl = crossing_links(self.links, a, b)
            if ctl:        # a signalised crossing: the links leaving across it count as well
                ctl = exclusive(sorted(set(ctl) | set(leaving_links(self.out_links, a, b))), self.links)
            self._cache[key] = ctl
        return ctl

    def may_cross(self, a, b, need_s=0.0):
        """True when every stream crossing a-b is red now (and, given need_s, stays red that long: who cannot get
        across before the cars' green waits), False when one is not, None when no signal controls it."""
        ctl = self.controlling(a, b)
        if not ctl:
            return None
        try:
            states = {tls: self.state_of(tls) for tls in {t for t, _ in ctl}}
        except Exception:  # noqa: BLE001 - SUMO gone at the end of a trial: let gap acceptance decide
            return None
        if not all_red(states, ctl):
            return False
        if self.logic_of is not None:
            red, left, name = self.red_remaining(ctl)
            if name == "box-clear":      # all red at the approaches, the box still emptying (box_clear phases)
                return False
            if need_s > 0:
                return bool(red and left >= need_s)
        return True

    def red_remaining(self, ctl):
        """(red now, seconds they stay red, name of the phase now) for controlling links [(tls, index)]: every one red
        now, and how long until the first of them turns amber or green (the programme's phases ahead)."""
        by = {}
        for tls, k in ctl:
            by.setdefault(tls, []).append(k)
        best, name = LOOKAHEAD_S, ""
        try:
            for tls, idxs in by.items():
                if not all(self.state_of(tls)[k:k + 1] in ("r", "R") for k in idxs):
                    return False, 0.0, ""
                if self.logic_of is None:
                    best = min(best, 0.0)
                    continue
                phases, i, left = self.logic_of(tls)
                if 0 <= i < len(phases) and len(phases[i]) > 2 and phases[i][2]:
                    name = phases[i][2]
                best = min(best, red_ahead(phases, i, left, idxs))
        except Exception:  # noqa: BLE001 - SUMO gone at the end of a trial
            return False, 0.0, ""
        return True, best, name

    def aspect(self, ctl, timing):
        """(walk | flash | clear | dont, seconds red left) of the crossing these links control (links_aspect)."""
        if self.logic_of is None or not ctl:
            return "dont", 0.0
        try:
            return links_aspect(ctl, self.logic_of, timing)
        except Exception:  # noqa: BLE001 - SUMO gone at the end of a trial
            return "dont", 0.0

    def tls_links(self, tls_ids):
        """[(tls, index)] of every link of these lights."""
        ids = set(tls_ids)
        return sorted({(t, k) for t, k, _p, _d in self.links if t in ids})


def scramble_points(osm_path):
    """(lat, lon) of OSM nodes tagged crossing:scramble=yes, and of the nodes of ways tagged so."""
    pts, nodes, ways = [], {}, []
    try:
        for _, el in ET.iterparse(str(osm_path)):
            if el.tag == "node":
                nodes[el.get("id")] = (float(el.get("lat")), float(el.get("lon")))
                if any(t.get("k") == "crossing:scramble" and t.get("v") == "yes" for t in el.iter("tag")):
                    pts.append(nodes[el.get("id")])
            elif el.tag == "way":
                if any(t.get("k") == "crossing:scramble" and t.get("v") == "yes" for t in el.iter("tag")):
                    ways.append([nd.get("ref") for nd in el.iter("nd")])
                el.clear()
    except (OSError, ET.ParseError):
        return []
    for refs in ways:
        pts += [nodes[r] for r in refs if r in nodes]
    return pts


def scramble_tls(net, xy_points, reach=SCRAMBLE_REACH_M):
    """Ids of the traffic lights whose junction is the nearest within `reach` m of any of the points (net x, y)."""
    centres = {}
    for tls in net.getTrafficLights():
        xs, ys = [], []
        for in_lane, _o, _i in tls.getConnections():
            x, y = in_lane.getShape()[-1]
            xs.append(x)
            ys.append(y)
        if xs:
            centres[tls.getID()] = (sum(xs) / len(xs), sum(ys) / len(ys))
    out = set()
    for px, py in xy_points:
        best = min(centres.items(), key=lambda kv: math.hypot(kv[1][0] - px, kv[1][1] - py), default=None)
        if best and math.hypot(best[1][0] - px, best[1][1] - py) <= reach:
            out.add(best[0])
    return sorted(out)


def tls_programs(net_file):
    """{tls id: {programID: [(duration, state)]}} of a SUMO net, read as XML. (sumolib's readNet(withPrograms=True)
    failed on our nets: a <param> outside a tlLogic hit its parser before any programme, AttributeError
    '_currentProgram', so scramble crossings were silently off.)"""
    out = {}
    for _, el in ET.iterparse(str(net_file), events=("end",)):
        if el.tag == "tlLogic":
            out.setdefault(el.get("id"), {})[el.get("programID", "0")] = [
                (float(p.get("duration")), p.get("state")) for p in el.findall("phase")]
            el.clear()
        elif el.tag in ("edge", "junction", "connection"):
            el.clear()
    return out


def _scramble_seconds():
    from . import scramble
    t = scramble.DEFAULTS
    return t["lead_s"] + t["walk_s"] + t["flash_s"] + t["clear_s"]


def scramble_programs(programs, tls_ids, path, seconds=None, cycle=None):
    """Writes an additional file with each programme of the given traffic lights plus an all-red phase at its end
    (SUMO runs the programme loaded last); returns the number of programmes written. programs: tls_programs().
    cycle: the greens are scaled so that every programme lasts exactly this long (lights of one junction then stay
    in step: their all-pedestrian phases at the same time)."""
    seconds = _scramble_seconds() if seconds is None else seconds
    rows, n = ["<additional>"], 0
    for tid in tls_ids:
        for pid, phases in (programs.get(tid) or {}).items():
            if not phases:
                continue
            last = phases[-1][1]
            extra = (AMBER_S if any(c in "Gg" for c in last) else 0.0) + seconds
            if cycle:
                phases = scale_greens(phases, cycle - extra)
            size = len(phases[0][1])
            rows.append(f'  <tlLogic id="{tid}" type="static" programID="{pid}_scramble" offset="0">')
            for d, st in phases:
                rows.append(f'    <phase duration="{d:g}" state="{st}"/>')
            if any(c in "Gg" for c in last):       # streams still green: amber before the all-red phase
                amber = "".join("y" if c in "Gg" else c for c in last)
                rows.append(f'    <phase duration="{AMBER_S:g}" state="{amber}"/>')
            rows.append(f'    <phase duration="{seconds:g}" state="{"r" * size}" name="scramble"/>')
            rows.append("  </tlLogic>")
            n += 1
    rows.append("</additional>")
    Path(path).write_text("\n".join(rows) + "\n")
    return n


def declared_walks(net_file):
    """Ids of the lights in a net whose programme has a declared pedestrian stage (a phase named walk)."""
    out = set()
    for _, el in ET.iterparse(str(net_file), events=("end",)):
        if el.tag == "tlLogic":
            if any(ph.get("name") == "walk" for ph in el.findall("phase")):
                out.add(el.get("id"))
            el.clear()
        elif el.tag in ("edge", "junction", "connection"):
            el.clear()
    return out


def scale_greens(phases, total):
    """[(duration, state)] with the green phases (some link green, none amber) scaled so that all of them last
    `total` s (ambers and all-reds kept); each green at least 5 s."""
    def is_green(st):
        return any(c in "Gg" for c in st) and not any(c in "yY" for c in st)
    fixed = sum(d for d, st in phases if not is_green(st))
    green = sum(d for d, st in phases if is_green(st))
    if green <= 0:
        return list(phases)
    f = max(0.1, (total - fixed) / green)
    out = [(max(5.0, round(d * f, 1)) if is_green(st) else d, st) for d, st in phases]
    k = max(range(len(out)), key=lambda i: out[i][0] if is_green(out[i][1]) else -1)
    rest = total - sum(d for d, _ in out)                 # rounding: the longest green takes the remainder
    out[k] = (max(5.0, round(out[k][0] + rest, 1)), out[k][1])
    return out


# --- where the scramble crossings are -------------------------------------------------------------------------------

OVERPASS_CROSSINGS = """[out:json][timeout:90];
(node["highway"="crossing"]({s},{w},{n},{e});
 way["footway"="crossing"]({s},{w},{n},{e});
 nwr["crossing:scramble"]({s},{w},{n},{e}););
out tags geom;"""


def crossing_marked(tags):
    """Whether an OSM crossing's tags say it is painted (crossing:markings other than no; without that tag
    crossing=zebra/marked/traffic_signals/uncontrolled counts as painted), None when not a crossing."""
    if tags.get("footway") != "crossing" and tags.get("highway") != "crossing" and "crossing" not in tags:
        return None
    mk = tags.get("crossing:markings")
    if mk is not None:
        return mk not in ("no", "none")
    return tags.get("crossing") in ("zebra", "marked", "traffic_signals", "uncontrolled")


def osm_crossings_json(path):
    """{"scramble": [(lat, lon)], "signals": [(lat, lon)], "ways": [([(lat, lon)], marked)]} from a cached Overpass
    answer (real/osm_crossings.json); ways: the crossing ways (footway=crossing) and whether they are painted."""
    data = json.loads(Path(path).read_text())
    out = {"scramble": [], "signals": [], "ways": []}
    for el in data.get("elements", []):
        t = el.get("tags") or {}
        if el.get("type") == "node":
            pts = [(el["lat"], el["lon"])] if "lat" in el else []
        else:
            pts = [(g["lat"], g["lon"]) for g in el.get("geometry") or [] if g]
        if t.get("crossing:scramble") == "yes":
            out["scramble"] += pts
        if t.get("crossing") == "traffic_signals" and el.get("type") == "node":
            out["signals"] += pts
        if el.get("type") == "way" and t.get("footway") == "crossing" and len(pts) >= 2:
            out["ways"].append((pts, bool(crossing_marked(t))))
    return out


def osm_crossing_ways(osm_path):
    """[([(lat, lon)], marked)] of the footway=crossing ways in an .osm file."""
    nodes, ways = {}, []
    try:
        for _, el in ET.iterparse(str(osm_path)):
            if el.tag == "node":
                nodes[el.get("id")] = (float(el.get("lat")), float(el.get("lon")))
            elif el.tag == "way":
                tags = {t.get("k"): t.get("v") for t in el.iter("tag")}
                if tags.get("footway") == "crossing":
                    ways.append(([nd.get("ref") for nd in el.iter("nd")], bool(crossing_marked(tags))))
                el.clear()
    except (OSError, ET.ParseError):
        return []
    return [([nodes[r] for r in refs if r in nodes], mk) for refs, mk in ways if sum(r in nodes for r in refs) >= 2]


def osm_crossings(map_dir, bbox=None, fetch=True, log=print):
    """The map's scramble-tagged points and signalised crossings (lat, lon): from map.osm, else (a twin's map has no
    map.osm) real/osm_crossings.json, fetched from Overpass once when fetch."""
    osm = Path(map_dir) / "map.osm"
    if osm.exists():
        from .crowdpeds import osm_crossings as xings
        return {"scramble": scramble_points(osm), "signals": [(la, lo) for la, lo, sig in xings(osm) if sig],
                "ways": osm_crossing_ways(osm)}
    cache = Path(map_dir) / "real" / "osm_crossings.json"
    if not cache.exists():
        if not fetch or not bbox:
            return {"scramble": [], "signals": [], "ways": []}
        try:
            from .realworld import overpass_json
            s, w, n, e = bbox
            data = overpass_json(OVERPASS_CROSSINGS.format(s=s, w=w, n=n, e=e))
        except Exception as err:  # noqa: BLE001 - offline: no scramble crossings, not cached (tried again next time)
            log(f"scramble crossings: no OSM crossings ({type(err).__name__}: {err})")
            return {"scramble": [], "signals": [], "ways": []}
        cache.parent.mkdir(parents=True, exist_ok=True)
        cache.write_text(json.dumps(data))
    try:
        return osm_crossings_json(cache)
    except (OSError, ValueError, KeyError) as err:
        log(f"scramble crossings: {cache} unreadable ({err})")
        return {"scramble": [], "signals": [], "ways": []}


def clusters(points, reach=SCRAMBLE_CLUSTER_M):
    """Single-linkage groups of points (x, y) within reach of each other: [(cx, cy, n)], largest first."""
    pts = list(points)
    parent = list(range(len(pts)))

    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i
    for i in range(len(pts)):
        for j in range(i + 1, len(pts)):
            if math.hypot(pts[i][0] - pts[j][0], pts[i][1] - pts[j][1]) <= reach:
                parent[find(i)] = find(j)
    groups = {}
    for i, p in enumerate(pts):
        groups.setdefault(find(i), []).append(p)
    out = [(sum(p[0] for p in g) / len(g), sum(p[1] for p in g) / len(g), len(g)) for g in groups.values()]
    return sorted(out, key=lambda c: -c[2])


def scramble_centres(map_dir, bbox, to_xy, fetch=True, log=print):
    """[(x, y, lat, lon, n)]: the centres of the map's scramble junctions (OSM points clustered), x, y = to_xy(lat,
    lon)."""
    pts = osm_crossings(map_dir, bbox, fetch, log)["scramble"]
    if not pts:
        return []
    out = []
    for la, lo, n in clusters(pts, reach=SCRAMBLE_CLUSTER_M / 111000.0):      # in degrees: about 60 m
        x, y = to_xy(la, lo)
        out.append((x, y, la, lo, n))
    return out


# --- junction controllers and the scramble phase ---------------------------------------------------------------------

def uncoordinated(net):
    """Whether the net's lights are SUMO's per-signal ones that never give a crossing time: a signalised node with
    links of more than one light, or a light none of whose links is ever red for MIN_PED_RED_S (junctions.Net)."""
    by_node = {}
    for c in net.conns:
        if c.get("tl") and not c["from"].startswith(":"):
            e = net.edges.get(c["from"]) or {}
            by_node.setdefault(e.get("to"), set()).add(c["tl"])
    if any(len(t) > 1 for t in by_node.values()):
        return True
    for tid, states in net.tls.items():
        if not states:
            continue
        durs = net.tls_durations.get(tid) if hasattr(net, "tls_durations") else None
        if not durs:
            return True            # unknown durations: treat as SUMO's 42/3/3
        reds = [d for d, st in zip(durs, states) if st and all(ch in "rRs" for ch in st)]
        if max(reds, default=0.0) < MIN_PED_RED_S and not any(
                any(ch in "rR" for ch in st) and any(ch in "Gg" for ch in st) for st in states):
            return True
    return False


FIXED_PHASES = ("amber", "all-red", "inner-clear", "box-clear", "scramble")
BOX_EXIT_MPS = 6.0          # a vehicle leaving the scramble box (turning, after its amber)


def box_clear_s(prog):
    """Seconds a vehicle that entered the junction at the end of its amber needs to leave the whole box: the
    longest distance between two of the controller's stop lines (its links' first points) plus a car length, at
    BOX_EXIT_MPS; 3-12 s."""
    pts = [lk["shape"][0] for lk in prog.get("links") or [] if lk.get("shape")]
    span = max((math.hypot(a[0] - b[0], a[1] - b[1]) for a in pts for b in pts), default=0.0)
    return float(min(12.0, max(3.0, math.ceil((span + 6.0) / BOX_EXIT_MPS))))


def scramble_programme(prog, timing, cycle):
    """A signalplan.design() controller's programme as a static one with an all-pedestrian phase at its end: the
    stages' greens scaled so that the programme lasts `cycle` s (the junction's controllers in step), then amber for
    streams still green, then "box-clear" (every approach red, the streams inside a multi-node junction green: a
    vehicle still in the box leaves it, box_clear_s), then all red for lead + walk + flashing + clearance (phase
    "scramble"). Shibuya 2026-11-29: minibuses stood in the box through the walk."""
    named = [(float(p["duration"]), p["state"], p.get("name") or "stage") for p in prog["phases"]]
    sec = timing["lead_s"] + timing["walk_s"] + timing["flash_s"] + timing["clear_s"]
    box = box_clear_s(prog)
    last = named[-1][1]
    inner = {lk["k"] for lk in prog.get("links") or [] if lk.get("internal_from")}
    extra = (AMBER_S if any(c in "Gg" for c in last) else 0.0) + box + sec
    fixed = sum(d for d, _st, n in named if n in FIXED_PHASES)
    green = sum(d for d, _st, n in named if n not in FIXED_PHASES) or 1.0
    f = max(0.2, (cycle - extra - fixed) / green)
    out = [{"duration": d if n in FIXED_PHASES else max(5.0, round(d * f, 1)), "state": st, "name": n}
           for d, st, n in named]
    k = max((i for i, p in enumerate(out) if p["name"] not in FIXED_PHASES), key=lambda i: out[i]["duration"],
            default=None)
    if k is not None:          # rounding: the longest green takes the remainder
        out[k]["duration"] = max(5.0, round(out[k]["duration"] + cycle - extra - sum(p["duration"] for p in out), 1))
    if any(c in "Gg" for c in last):     # streams still green end now (an amber already shown goes red)
        out.append({"duration": float(AMBER_S), "state": "".join("y" if c in "Gg" else "r" if c in "yY" else c
                                                                  for c in last), "name": "amber"})
    out.append({"duration": box, "state": "".join("g" if i in inner else "r" for i in range(len(last))),
                "name": "box-clear"})
    out.append({"duration": float(sec), "state": "r" * len(last), "name": "scramble"})
    return {**prog, "type": "static", "offset": 0.0, "cycle": round(sum(p["duration"] for p in out), 1),
            "phases": [{**p, "minDur": None, "maxDur": None} for p in out]}


COORD_M = 200.0             # a light whose streams reach a scramble junction (or come from it) within this, with no
                            # other light between, is coordinated
COORD_STEP_S = 0.5          # the offsets tried and the time grid of the scoring
COORD_SPEED = 0.8           # platoons travel at this share of the lanes' speed limit ...
COORD_START_S = 2.0
COORD_MIN_SHARE = 0.9   # a coordinated light keeps at least this share of its own cycle (capacity)         # ... after this start-up time
COORD_QUEUE_M = 60.0    # a stream out of the scramble onto a link this short (to the next light's stop line) ...
COORD_CAR_M = 7.0       # ... holds a queue of one car per this many metres, ...
COORD_HEADWAY_S = 2.0   # ... which leaves at this headway once its light turns green


def rescale(prog, total):
    """A static programme's vehicle greens (phases not in FIXED_PHASES, nor its pedestrian phase: walkers need their
    crossing time) scaled so that it lasts `total` s, each at least 5 s; None when the rest does not fit."""
    ph = prog["phases"]
    keep = FIXED_PHASES + ("pedestrians",)
    fixed = sum(float(p["duration"]) for p in ph if (p.get("name") or "stage") in keep)
    greens = [i for i, p in enumerate(ph) if (p.get("name") or "stage") not in keep]
    if not greens or fixed + 5.0 * len(greens) > total + 1e-6:
        return None
    green = sum(float(ph[i]["duration"]) for i in greens) or 1.0
    f = (total - fixed) / green
    out = [dict(p) for p in ph]
    for i in greens:
        out[i]["duration"] = max(5.0, round(float(ph[i]["duration"]) * f, 1))
    k = max(greens, key=lambda i: out[i]["duration"])
    out[k]["duration"] = max(5.0, round(out[k]["duration"] + total - sum(p["duration"] for p in out), 1))
    if abs(sum(p["duration"] for p in out) - total) > 0.05:
        return None
    return {**prog, "phases": [{**q, "minDur": None, "maxDur": None} for q in out], "type": "static",
            "cycle": round(total, 1)}


def _green_at(prog, k, step=COORD_STEP_S):
    """[bool] per step over one cycle: link k of the programme green ('G' or 'g') at programme time i * step."""
    out = []
    for p in prog["phases"]:
        n = int(round(float(p["duration"]) / step))
        g = k < len(p["state"]) and p["state"][k] in "Gg"
        out += [g] * n
    return out or [False]


def _reach(net, start, goals, stops=(), limit=COORD_M):
    """{goal lane: metres from the start of lane `start` to the end of that lane} along the net's connections
    (normal lanes, within limit m); the goals are lanes that end at a stop line, and the search ends at the stops
    (other lights' stop lines: only neighbours count)."""
    succ = {}
    for c in net.conns:
        if c.get("from", "").startswith(":"):
            continue
        succ.setdefault(f"{c['from']}_{c['fromLane']}", set()).add(f"{c['to']}_{c['toLane']}")
    best, todo = {}, [(0.0, start)]
    seen = {}
    import heapq
    while todo:
        d, ln = heapq.heappop(todo)
        if ln in seen and seen[ln] <= d:
            continue
        seen[ln] = d
        d2 = d + (net.lanes.get(ln) or {}).get("length", 0.0)
        if d2 > limit:
            continue
        if ln in goals:          # the start itself when the two junctions are next to each other
            best[ln] = min(best.get(ln, 1e9), d2)
            continue
        if ln in stops:
            continue
        for nx in succ.get(ln, ()):
            heapq.heappush(todo, (d2, nx))
    return best


def coordinate(progs, n_scr, net, log=print):
    """The lights around each scramble junction in step with it (Shibuya 2026-11-30: the light 70 m before the
    scramble ran a 78 s cycle beside its 131.5 s, so a car it let go met the scramble's red or its walk at random).
    A controller of progs[n_scr:] with a stream that reaches a scramble controller's stop line within COORD_M (in)
    or that a scramble stream reaches (out) gets the scramble's cycle divided by 1, 2 or 3 (the shortest of those that
    fit its fixed phases and 5 s greens and keep COORD_MIN_SHARE of its own cycle, else the longest) and the offset that lets the most of those streams through on green:
    in, a platoon its green lets go meets the scramble's green; out, a platoon the scramble lets go meets its green
    (a queue at its red backs up into the box); travel at COORD_SPEED of the speed limit after COORD_START_S.
    Changes progs in place; returns how many were coordinated."""
    n = 0
    stops = {lk["from"] for p in progs for lk in p.get("links") or []}
    for si in range(n_scr):
        S = progs[si]
        C = float(S["cycle"])
        s_in = {lk["from"]: lk["k"] for lk in S.get("links") or [] if not lk.get("internal_from")}
        s_out = {}
        for lk in S.get("links") or []:
            s_out.setdefault(lk["to"], lk["k"])
        sg = {k: _green_at(S, k) for k in set(s_in.values()) | set(s_out.values())}
        if not sg:
            continue
        for pi in range(n_scr, len(progs)):
            P = progs[pi]
            if P.get("declared"):        # a declared programme keeps its own cycle and offset
                continue
            p_from = {lk["from"]: lk["k"] for lk in P.get("links") or []}
            pairs = []                # (direction, P link, S link, travel s)
            for lk in P.get("links") or []:
                for goal, d in _reach(net, lk["to"], s_in, stops).items():
                    pairs.append(("in", lk["k"], s_in[goal], d / max(1.0, COORD_SPEED * lk.get("speed", 13.89))
                                  + COORD_START_S))
            short = []                # (P link, S link, travel s, metres) of out-streams onto short links
            for to_lane, k in s_out.items():
                for goal, d in _reach(net, to_lane, p_from, stops).items():
                    sp = (net.lanes.get(to_lane) or {}).get("speed", 13.89)
                    tt = d / max(1.0, COORD_SPEED * sp) + COORD_START_S
                    pairs.append(("out", p_from[goal], k, tt))
                    if d <= COORD_QUEUE_M:
                        short.append((p_from[goal], k, tt, d))
            if not pairs:
                continue
            own = float(P.get("cycle") or sum(float(p["duration"]) for p in P["phases"]))
            options = [q for q in (rescale(P, C / div) for div in (1, 2, 3)) if q is not None]
            if not options:
                continue
            # the shortest that keeps COORD_MIN_SHARE of its own cycle (else its longest): a cycle cut from 88.5 to
            # 60 s left a stream out of the scramble 8.6 s of green a minute, its queue filled the exit and the box
            # guard held the scramble's own green traffic (2026-12-01, Shibuya tls1479)
            keep = [q for q in options if q["cycle"] >= COORD_MIN_SHARE * own]
            Q = min(keep, key=lambda q: q["cycle"]) if keep else max(options, key=lambda q: q["cycle"])
            T, st = Q["cycle"], COORD_STEP_S
            pg = {k: _green_at(Q, k) for k in {p[1] for p in pairs}}
            nC, nT = len(next(iter(sg.values()))), len(next(iter(pg.values())))

            def score(off_steps):
                hit = tot = 0
                for dirn, a, b, tt in pairs:
                    lag = int(round(tt / st))
                    if dirn == "in":       # P green at P time u -> absolute t = off + u -> at S at t + lag
                        for t in range(nC):
                            if pg[a][(t - off_steps) % nT]:
                                tot += 1
                                hit += sg[b][(t + lag) % nC]
                    else:                  # S green at t -> at P at t + lag
                        for t in range(nC):
                            if sg[b][t]:
                                tot += 1
                                hit += pg[a][(t + lag - off_steps) % nT]
                return hit / tot if tot else 0.0
            onsets = {b: [t for t in range(nC) if sg[b][t] and not sg[b][t - 1]] for _a, b, _t, _d in short}

            def clears(off_steps):
                """The share of the scramble's green onsets at which each short out-link's light has been green long
                enough to empty the queue left on it (one car per COORD_CAR_M at COORD_HEADWAY_S) before the
                scramble's platoon arrives. Scored on platoons alone, Shibuya's tls1479 turned green for exit 3's
                straight-on lane 8 s after the scramble's east-west green: the queue left on the 34 m exit stood
                there and the box guard held the scramble's green traffic (2026-12-13, scramble77 film 9)."""
                hit = tot = 0
                for a, b, tt, d in short:
                    lag = int(round(tt / st))
                    need = int(round(d / COORD_CAR_M * COORD_HEADWAY_S / st))
                    for t0 in onsets[b]:
                        tot += 1
                        hit += all(pg[a][(t0 + lag - j - off_steps) % nT] for j in range(need + 1))
                return hit / tot if tot else 1.0
            before = score(0) if abs(T - own) < 0.05 else None
            best = max(range(nT), key=lambda o: (round(clears(o), 3), score(o)))
            Q["offset"] = round(best * st, 1)
            progs[pi] = Q
            n += 1
            log(f"signals: {P['id']} in step with {S['id']}: cycle {own:g} -> {T:g} s, offset {Q['offset']:g} s, "
                f"{len(pairs)} streams, {100 * score(best):.0f} % on green"
                + (f", {len(short)} short exit link(s) cleared at {100 * clears(best):.0f} % of the greens"
                   if short else "")
                + (f" (was {100 * before:.0f} %)" if before is not None else ""))
    return n


def teleport_after(net_file, base=120, cycles=2.5, with_scramble=False):
    """SUMO's time-to-teleport for a net: base, or cycles x its longest signal cycle when that is longer; with
    with_scramble also whether the net has a scramble light (pedsignals' scramble<k>)."""
    longest, scramble = 0.0, False
    for _, el in ET.iterparse(str(net_file), events=("end",)):
        if el.tag == "tlLogic":
            longest = max(longest, sum(float(ph.get("duration") or 0) for ph in el.findall("phase")))
            scramble = scramble or (el.get("id") or "").startswith("scramble")
            el.clear()
        elif el.tag in ("edge", "junction", "connection"):
            el.clear()
    t = int(max(base, round(cycles * longest)))
    return (t, scramble) if with_scramble else t


def site_cycle(progs, timing):
    """One cycle (s) for a scramble junction's controllers: timing's cycle_s, longer when a controller's fixed
    phases and half its greens do not fit."""
    sec = timing["lead_s"] + timing["walk_s"] + timing["flash_s"] + timing["clear_s"] + AMBER_S
    need = [sum(p["duration"] * (1.0 if (p.get("name") or "stage") in FIXED_PHASES else 0.5) for p in pr["phases"])
            + sec + box_clear_s(pr) for pr in progs]
    return max([float(timing["cycle_s"])] + need)


def controller_programmes(map_dir, net_file, centres_xy, timing, busy=True, log=print, declared=None):
    """(programmes, scramble ids, summary): signalplan.py's controllers of the net's signalised junctions (busy, or
    only those of scramble junctions), the scramble junctions' nodes (within SCRAMBLE_NODE_M of a centre, net x, y)
    each in one controller with the all-pedestrian phase, in step. declared: [(declaration, (x, y))]
    (signalprogrammes.at_xy): a controller a declaration matches runs the declared stages and timings instead
    (its own all-pedestrian stage included; not rescaled by the coordination)."""
    from . import junctions as J
    from . import signalplan as SP
    net = J.read_net(net_file)
    info = SP.node_info(net)
    locs, owner = [], {}
    for k, (x, y) in enumerate(centres_xy):           # a scramble junction is one listed junction
        locs.append({"id": f"scramble{k}", "name": f"scramble crossing {k}", "xy": (x, y)})
        for n, d in info.items():
            # a signalised node in the crossing counts even with two edges (a mid-block light inside the scramble's
            # area, e.g. Shibuya's node 9.380, 2026-11-29: it ran its own programme beside the all-pedestrian phase)
            if math.hypot(d["xy"][0] - x, d["xy"][1] - y) <= SCRAMBLE_NODE_M and \
                    (len(d["in_edges"] | d["out_edges"]) >= 3 or d["signalised"]) and d["in_edges"]:
                owner.setdefault(n, f"scramble{k}")
    groups = {}
    for n, sid in owner.items():
        groups.setdefault(sid, []).append(n)
    progs, scramble_ids = [], []
    for sid, nodes in sorted(groups.items()):
        p = SP.design(net, sorted(nodes), sid, log=log, strict=True)
        if p is not None:
            progs.append(p)
            scramble_ids.append(sid)
    n_scr = len(progs)
    if busy:      # every other signalised junction: one controller each (signalplan's grouping and design)
        for c in SP.controllers(net, [], None, log):
            nodes = [n for n in c["nodes"] if n not in owner]     # a scramble node stays in its own controller
            p = SP.design(net, nodes, c["id"], log=log, strict=True) if nodes else None
            if p is not None:
                progs.append(p)
    from . import signalprogrammes as SPG
    node_xy = {n: d["xy"] for n, d in info.items()}
    n_decl = SPG.apply(progs, net, declared or [], node_xy, log)
    if scramble_ids:
        free = [p for p in progs[:n_scr] if not p.get("declared")]
        cyc = site_cycle(free, timing) if free else None
        progs[:n_scr] = [p if p.get("declared") else scramble_programme(p, timing, cyc) for p in progs[:n_scr]]
    for p in progs[n_scr:]:          # static: walkers read the phases ahead (actuated greens would not be known)
        p["type"] = "static"
    n_coord = coordinate(progs, n_scr, net, log) if scramble_ids and timing.get("coordinate", True) else 0
    summary = {"scramble_controllers": n_scr, "scramble_nodes": sum(len(p["nodes"]) for p in progs[:n_scr]),
               "busy_controllers": len(progs) - n_scr, "old_lights": len(net.tls), "coordinated": n_coord,
               "declared": {p["id"]: p["declared"] for p in progs if p.get("declared")}}
    return progs, scramble_ids, summary


def _key(*parts):
    import hashlib
    return hashlib.sha1(json.dumps(parts, sort_keys=True, default=str).encode()).hexdigest()[:12]


def prepare(map_dir, net_file, work, log=print, cfg=None):
    """traffic.prepare's hook: (net file to run instead or None, additional file or None).
    - SUMO's per-signal lights (net_file is map.net.xml and uncoordinated()): a net with signalplan's controllers
      (traffic.walkers.crossings.busy_lights) and the scramble junctions' controllers with their all-pedestrian
      phase, cached in map_dir/signals/scramble_<key>.net.xml;
    - lights already one per junction (signalplan's dutch/real nets, OSM maps): the scramble junctions' programmes
      plus the all-pedestrian phase, in step (scramble.add.xml in work)."""
    from . import scramble
    cfg = cfg or {}
    sc = scramble.settings(cfg)
    if not sc["enabled"]:
        return None, None
    map_dir, work = Path(map_dir), Path(work)
    bbox = None
    try:
        bbox = json.loads((map_dir / "meta.json").read_text())["bbox"]
    except (OSError, ValueError, KeyError):
        pass
    import sumolib
    net = sumolib.net.readNet(str(net_file))
    to_xy = (lambda la, lo: net.convertLonLat2XY(lo, la))
    centres = scramble_centres(map_dir, bbox, to_xy, fetch=sc["fetch"], log=log) if sc["scramble"] else []
    from . import junctions as J
    plain = Path(net_file).resolve() == (map_dir / "map.net.xml").resolve()
    jn = J.read_net(net_file)
    durs = {}
    for _, el in ET.iterparse(str(net_file), events=("end",)):
        if el.tag == "tlLogic":
            durs.setdefault(el.get("id"), [float(ph.get("duration")) for ph in el.findall("phase")])
            el.clear()
    jn.tls_durations = durs
    busy = sc["busy_lights"]
    if busy == "auto":
        busy = plain and uncoordinated(jn)
    from . import signalprogrammes as SPG
    declared = SPG.at_xy(SPG.inside(SPG.load(map_dir, cfg), bbox), to_xy)   # real programmes of this place's junctions
    if plain and (busy or centres) and uncoordinated(jn):
        key = _key(SCRAMBLE_VERSION, str(net_file), Path(net_file).stat().st_size, int(Path(net_file).stat().st_mtime),
                   [(round(x, 1), round(y, 1)) for x, y, *_ in centres], bool(busy),
                   {k: sc[k] for k in ("lead_s", "walk_s", "flash_s", "clear_s", "cycle_s", "coordinate")},
                   SPG.key([d for d, _ in declared]) if declared else None)
        out = map_dir / "signals" / f"scramble_{key}.net.xml"
        if not out.exists():
            from . import signalplan as SP
            import os
            progs, ids, summ = controller_programmes(map_dir, net_file, [(x, y) for x, y, *_ in centres], sc,
                                                     busy=bool(busy), log=log, declared=declared)
            if not progs:
                return None, None
            if not busy:    # only the scramble junctions changed: the other lights stay SUMO's
                log("scramble crossings: busy_lights off, other junctions keep SUMO's lights")
                progs = progs + _keep_sumo_lights(jn, {n for p in progs for n in p["nodes"]})
            tmp = out.with_name(f".{out.name}.{os.getpid()}")
            SP.write_net(net_file, tmp, progs)
            os.replace(tmp, out)
            (out.with_suffix(".json")).write_text(json.dumps({"summary": summ, "scramble": ids,
                                                              "centres": centres}, indent=1, default=str))
        summ = json.loads(out.with_suffix(".json").read_text())["summary"]
        for cid, did in (summ.get("declared") or {}).items():
            log(f"signal programme: {cid} runs the declared {did} (signalprogrammes.py)")
        own = [c for c in (summ.get("declared") or {}) if c.startswith("scramble")]
        log(f"crossings: {summ['busy_controllers']} junction controllers in place of {summ['old_lights']} per-signal "
            f"lights" + (f"; {len(centres)} scramble junction(s), {len(own)} with a declared programme"
                         if own and len(own) >= len(centres) else "")
            + (f"; {len(centres)} scramble junction(s) ({summ['scramble_nodes']} nodes): all-pedestrian "
                         f"phase {sc['walk_s']:g} s walk + {sc['flash_s']:g} s flashing (+ {sc['lead_s']:g} s lead, "
                         f"{sc['clear_s']:g} s clearance), cycle {sc['cycle_s']:g} s"
                         if centres and len(own) < len(centres) else ""))
        return out, None
    if not centres:
        return None, None
    tls = scramble_tls(net, [(x, y) for x, y, *_ in centres])
    walks = declared_walks(net_file)      # signalplan ran a declared programme with its own pedestrian stage there
    tls = [t for t in tls if t not in walks]
    if not tls:
        log(f"scramble crossings: {len(centres)} junction(s) in OSM, no traffic light near them")
        return None, None
    progs = tls_programs(net_file)
    cyc = max([float(sc["cycle_s"])] + [sum(d for d, _ in ph) * 0.6 + _scramble_seconds() + AMBER_S
                                        for t in tls for ph in (progs.get(t) or {}).values()])
    n = scramble_programs(progs, tls, work / "scramble.add.xml", cycle=cyc)
    log(f"scramble crossings: {len(centres)} junction(s) -> all-pedestrian phase of {_scramble_seconds():g} s at "
        f"{len(tls)} traffic lights ({n} programmes, cycle {cyc:.0f} s, in step)")
    return None, "scramble.add.xml"


SCRAMBLE_VERSION = 7       # 2: signalised two-edge nodes in the crossing join its controller (2026-11-29)
                           # 3: strict stages, inner-clear, box-clear before the all-pedestrian phase (2026-11-29)
                           # 4: the lights around a scramble junction in step with it (coordinate, 2026-12-01)
                           # 5: ... keeping at least COORD_MIN_SHARE of their own cycle (2026-12-01)
                           # 6: ... and short exit links emptied before the scramble's platoon (2026-12-15)
                           # 7: unregulated junctions stay unregulated (signalplan.write_net, 2026-12-23)
                           # declared programmes (signalprogrammes.py, 2026-12-05) are in the key by their hash


def _keep_sumo_lights(net, skip_nodes):
    """SUMO's lights of the nodes not in skip_nodes as write_net programmes (busy_lights off)."""
    by_tl = {}
    for c in net.conns:
        if c.get("tl") and not c["from"].startswith(":"):
            node = (net.edges.get(c["from"]) or {}).get("to")
            if node in skip_nodes:
                continue
            by_tl.setdefault(c["tl"], []).append((int(c["linkIndex"]), c, node))
    out = []
    for tid, lks in by_tl.items():
        lks.sort(key=lambda x: x[0])
        states = net.tls.get(tid) or []
        durs = net.tls_durations.get(tid) or [42.0] * len(states)
        out.append({"id": tid, "nodes": sorted({n for _, _, n in lks}), "type": "static", "offset": 0.0,
                    "links": [{"k": k, "from": f"{c['from']}_{c['fromLane']}", "to": f"{c['to']}_{c['toLane']}"}
                              for k, c, _ in lks],
                    "phases": [{"duration": d, "state": st} for d, st in zip(durs, states)]})
    return out
