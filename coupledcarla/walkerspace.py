"""Personal space between walkers: the shared numbers, the avoidance step every walker kind uses, and the measures
of a trial (tools/walker_spacing.py).

Pavlo on the twin_salamanca clip (2026-12-12): "pedestrians bump into each other, make it more realistic in all
cases". Walkers of the kerb crowd (crowdpeds.CrowdSim) walked straight at their next kerb sample, and group members
(livingcity.dress_groups) at a spot beside their leader, with no regard for the walkers around them: CARLA's walker
capsules then pushed through one another. This module gives them what real pedestrians do, from published
pedestrian dynamics:

  bodies        an adult's body is an ellipse of half shoulder breadth 0.23 m and half chest depth 0.14 m (ANSUR II
                bideltoid breadth ~0.46-0.50 m, chest depth ~0.25-0.28 m, Gordon et al. 2014); a child's 0.16 x 0.10.
                Two walkers whose ellipses overlap interpenetrate ("overlap"); whose clothed ellipses (Fruin's 1971
                body ellipse, 0.61 x 0.46 m: half 0.30 x 0.23) overlap touch ("contact").
  personal      strangers keep about 0.7-1.2 m centre to centre when they can (Helbing & Molnar 1995's social force,
  space         range ~0.3 m beyond the bodies; Moussaid et al. 2009, Proc. R. Soc. B 276: interaction strength and
                anisotropy fitted on tracked pedestrians: people react mostly to what is in front of them)
  avoidance     a walker looks ahead (time to closest approach, Karamouzas et al. 2014, PRL 113: the anticipatory
                power law, horizon ~3 s) and turns early and a little rather than late and hard; it slows behind a
                slower walker and overtakes when there is room beside it; walkers meeting head-on pass on the
                country's keep side (right, left in left-hand countries)
  groups        members walk abreast at low density (a line, 0.7-0.8 m apart centre to centre: Moussaid et al. 2010,
                PLoS ONE 5: e10047; Zanlungo et al. 2014, PRE 89: 012811: dyads ~0.75 m abreast), and turn into a V
                (the middle walker back) and then a river-like line when it gets dense or there is no room beside
  turning       a walker turns at most TURN_DEG_S (people turn their walking direction at ~90-120 deg/s at walking
                speed; Hicheur et al. 2005) and its speed changes at most ACCEL m/s2 (no sudden turns, no sliding)

The step is plain numpy over all walkers at once (one call per crowd step): neighbours within NEAR_M on a grid, so
the cost grows with the walkers and their neighbours, not their square (420 walkers: about 2 ms).
Measures (measure()): pairwise distances per frame between walker centres against the body ellipses, from a trial's
frames.csv (tools/walker_spacing.py prints them per trial and in a camera's view).
"""
import csv
import math
from pathlib import Path

BODY = {"adult": (0.23, 0.14), "child": (0.16, 0.10)}      # half shoulder breadth, half chest depth (m)
CLOTHED = {"adult": (0.30, 0.23), "child": (0.21, 0.16)}   # Fruin's body ellipse (with clothing, a little slack)
NEAR_M = 3.0                # neighbours farther than this are left out of a walker's step
LEVEL_DZ_M = 1.5            # two walkers more than this apart in height are on different levels (a bridge, stairs)


def _children():
    """Blueprint ids of CARLA's child walkers (walker_looks.csv carla_age child)."""
    out = set()
    p = Path(__file__).resolve().parent / "data" / "walker_looks.csv"
    try:
        with open(p, newline="", encoding="utf-8") as f:
            rows = csv.DictReader(line for line in f if not line.startswith("#"))
            for r in rows:
                if (r.get("carla_age") or "").strip() == "child":
                    out.add(r["blueprint"].strip())
    except OSError:
        pass
    return out


CHILDREN = _children()


def body_of(type_id, clothed=False):
    """(half breadth, half depth) of a walker blueprint's body ellipse."""
    t = CLOTHED if clothed else BODY
    return t["child" if type_id in CHILDREN else "adult"]


def radius_towards(half_breadth, half_depth, heading, ux, uy):
    """The distance from a body ellipse's centre to its edge in the direction (ux, uy) (unit), heading (unit) the way
    the body faces: 1 / sqrt(cos^2 / depth^2 + sin^2 / breadth^2)."""
    c = ux * heading[0] + uy * heading[1]
    s2 = max(0.0, 1.0 - c * c)
    return 1.0 / math.sqrt(c * c / (half_depth * half_depth) + s2 / (half_breadth * half_breadth))


def gap(a, b, clothed=False):
    """Edge-to-edge gap (m, negative: overlap) between two walkers a, b = (x, y, heading (hx, hy), type id): the
    centre distance minus both ellipses' radii along the line between them."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    d = math.hypot(dx, dy)
    if d < 1e-6:
        return -sum(body_of(a[3], clothed))
    ux, uy = dx / d, dy / d
    ra = radius_towards(*body_of(a[3], clothed), a[2], ux, uy)
    rb = radius_towards(*body_of(b[3], clothed), b[2], -ux, -uy)
    return d - ra - rb


# --- the avoidance step ----------------------------------------------------------------------------------------

RADIUS = {"adult": 0.25, "child": 0.18}     # a walker's body as a disc for steering (CARLA 1.0's walker capsule ~0.25)
PERSONAL_M = 0.35           # strangers keep this much beyond their bodies when they can (centre to centre ~0.85 m)
MEMBER_M = 0.1              # members of one group push each other off only closer than ~0.6 m (abreast 0.75 m)
REPEL, REACH = 0.9, 0.3     # personal space: REPEL m/s x exp((R - d) / REACH) (Helbing & Molnar 1995's form; the
                            # crossing crowd's own values before it shared this step: 0.6 and 0.25 let a dense
                            # crowd's walkers into one another, 2026-12-13 kexp: 2.3x main's pairs under 0.3 m)
PUSH_MAX = 4.0              # m/s: the push of one neighbour at most (2.5 was too weak to keep bodies apart)
MEMBER_REACH = 0.15
ANISO = 0.3                 # weight of what is behind against what is in front (Helbing et al. 2000's lambda)
HORIZON_S = 3.0             # anticipation horizon (Karamouzas et al. 2014: ~3 s)
ANTICIPATE = 1.4            # m/s at a time to contact of 0, falling to 0 at HORIZON_S (squared)
KEEP_SIDE = 0.45            # m/s to the keep side when someone comes the other way within KEEP_SIDE_M
KEEP_SIDE_M = 4.0
FOLLOW_M = 0.6              # a walker this close behind another (beyond their bodies) in its lane walks at its pace
FOLLOW_GAP_M = 0.15         # ... it closes up to this far beyond the bodies (never nearer) ...
FOLLOW_HEADWAY_S = 0.5      # ... at its pace + the gap left over this (scramble77, 2026-12-12)
THINGS = (-3, -4)           # the groups of the standing things in avoid's others (crowdpeds._others: what held walkers,
#                             the scenery's posts, bins, trunks): no people. They push nobody (round_things walks
#                             round them): beside a kerb the pushes of a post, the kerb and the way on cancelled out,
#                             and 19 of 56 walkers stood 12 s (2026-12-23 eindhoven_centre)
ROUND_TRIES = ((0.42, 1.6, 75.0), (0.42, 0.8, 105.0), (0.33, 0.8, 105.0), (0.33, 0.45, 140.0))    # round_things: a
#                             walker's centre this far off a thing's edge, looking this far, turning this much at most
ROUND_DEG = (0.0, 10.0, 20.0, 30.0, 40.0, 50.0, 60.0, 75.0, 90.0, 105.0, 120.0, 140.0)
ROUND_WIDE_M = 0.5          # a thing wider than this, or several no walker fits between: one piece (_past_wide)
ROUND_REACH_M = 8.0         # ... of the pieces within this of the walker
ROUND_SWAP_M = 2.0          # ... the other end than a moment ago only for a way this much shorter
ROUND_SWAP_DEG = 40.0       # ... the other side than a moment ago only for a way this much straighter
CONTACT_M = 0.05            # bodies (radii) this close count as touching: avoid lets a walker close on one no faster
                            # than it moves off
LOOK_M = 7.0                # neighbours farther than this are left out of a walker's step
TURN_DEG_S = 120.0          # the walking direction turns at most this fast (Hicheur et al. 2005: ~90-120 deg/s)
ACCEL, DECEL = 1.2, 2.0     # m/s2: speeding up, slowing down (a stop for a car or another walker is quicker)
FREE_TURN_MPS = 0.3         # slower than this a walker turns on the spot (no limit)
WALL_SIDE_COS = 0.3         # a side whose way leads this much towards a wall beside the walker is not passed on


def radius_of(type_id):
    return RADIUS["child" if type_id in CHILDREN else "adult"]


def people(others):
    """[(x, y)] of avoid's others that are people: RoadWall.wall has a walk along an edge wait for someone in it, who
    moves on; one waiting for a lamp post waits for good (2026-12-23 eindhoven_centre)."""
    return [o[:2] for o in others if len(o) < 5 or int(o[4]) not in THINGS]


def _past_wide(walk, T, limits, i, keep_left, keep):
    """The way past the wide obstacle straight ahead of a walk (round_things), as (ex, ey, side), or None: no wide one
    there, or no room at either end. The things a walker (keep off each) does not fit between are one obstacle; the way
    leads past its end with room beside the edges (limits), the shorter one. Looking 1.6 m ahead, walkers in front of
    a 3.9 m bus shelter standing across the pavement with one end at the kerb turned to the kerb, found no room there,
    turned back and so on, for 18 s until the trial's end (twin_salamanca 2026-12-24)."""
    import numpy as np
    x, y, ex, ey, reach, last = walk
    V = T[:, :2] - (x, y)
    D = np.hypot(V[:, 0], V[:, 1])
    near = np.nonzero(D - T[:, 2] < ROUND_REACH_M)[0]
    T, V, D = T[near], V[near], D[near]
    u = np.clip(V[:, 0] * ex + V[:, 1] * ey, 0.0, min(ROUND_TRIES[0][1], reach))
    ahead = V[:, 0] * ex + V[:, 1] * ey > 0
    hit = np.nonzero((np.hypot(V[:, 0] - u * ex, V[:, 1] - u * ey) < T[:, 2] + keep) & ahead)[0]
    if not len(hit):
        return None
    piece, todo = np.zeros(len(T), bool), [int(hit[np.argmin(D[hit] - T[hit, 2])])]
    piece[todo] = True
    while todo:
        k = todo.pop()
        new = np.nonzero(~piece & (np.hypot(T[:, 0] - T[k, 0], T[:, 1] - T[k, 1]) - T[:, 2] - T[k, 2] < 2 * keep))[0]
        piece[new] = True
        todo += [int(j) for j in new]
    T, V, D = T[piece], V[piece], D[piece]
    if len(T) == 1 and T[0, 2] < ROUND_WIDE_M:
        return None
    gx, gy = x + ex * reach, y + ey * reach
    if (np.hypot(T[:, 0] - gx, T[:, 1] - gy) < T[:, 2] + keep).any():        # it goes to a place at the obstacle
        return None
    R, best = T[:, 2] + keep, None
    off = np.degrees(np.arctan2(ex * V[:, 1] - ey * V[:, 0], ex * V[:, 0] + ey * V[:, 1]))        # > 0: to its right
    half = np.degrees(np.arcsin(np.minimum(1.0, R / np.maximum(D, 1e-6))))
    for sg in (1, -1):
        turn = sg * off + half
        k = int(np.argmax(turn))
        if not 0.0 < turn[k] < 170.0:
            continue
        a = math.radians(float(turn[k]) * sg)
        dx, dy = ex * math.cos(a) - ey * math.sin(a), ex * math.sin(a) + ey * math.cos(a)
        qx, qy = T[k, 0] - dy * sg * R[k], T[k, 1] + dx * sg * R[k]                       # beside its end
        room = True
        for dist, margin, free in limits:
            if free is not None and free[i]:
                continue
            d = [float(v[0]) for v in dist([(x, y), ((x + qx) / 2, (y + qy) / 2), (qx, qy)])]
            if d[0] > 1e-9 and min(d[1:]) < min(margin, d[0]) - 0.02:
                room = False
                break
        if not room:
            continue
        way = math.hypot(qx - x, qy - y) + math.hypot(gx - qx, gy - qy) + \
            (ROUND_SWAP_M if last and sg != last else 0.0) + (0.1 if (sg < 0) != keep_left else 0.0)
        if best is None or way < best[0]:
            best = (way, float(dx), float(dy), sg)
    return None if best is None else best[1:]


def round_things(walks, things, limits=(), keep_left=False):
    """The ways round the standing things (posts, bins, trunks) for walks [(x, y, ex, ey, reach, side)]: a walker's
    position, the unit direction it wants to walk, how far it still goes that way, and the side it went round last (-1
    left, 1 right, 0 none). things [(x, y, radius)]. Returns [(ex, ey, side)]: the smallest turn off its way whose
    next metres pass every thing (ROUND_TRIES) and come no nearer to an edge than its margin, or than it is now.
    limits [(distance, margin, free)]: distance(points) -> [(d, ...)] (RoadWall.distance: the carriageway, the
    buildings), free: per walk, whether that edge does not count for it. No such way: as it was. A wide obstacle or a
    row without gaps is passed at its end with room (_past_wide)."""
    import numpy as np
    out = [(w[2], w[3], 0) for w in walks]
    T = np.array(things, float).reshape(-1, 3)
    if not len(T) or not len(out):
        return out
    P = np.array([w[:2] for w in walks], float)
    D = np.hypot(P[:, :1] - T[None, :, 0], P[:, 1:2] - T[None, :, 1]) - T[None, :, 2]
    for i in np.nonzero((D < ROUND_TRIES[0][0] + ROUND_TRIES[0][1]).any(axis=1))[0]:
        x, y, ex, ey, reach, last = walks[i]
        n = math.hypot(ex, ey)
        if n < 1e-6:
            continue
        ex, ey = ex / n, ey / n
        t = T[D[i] < ROUND_TRIES[0][0] + ROUND_TRIES[0][1]]
        vx, vy, gap = t[:, 0] - x, t[:, 1] - y, D[i][D[i] < ROUND_TRIES[0][0] + ROUND_TRIES[0][1]]
        turns = []
        for a in ROUND_DEG:
            for sg in ((1,) if a == 0.0 else (1, -1)):
                cost = a + (ROUND_SWAP_DEG if last and sg != last and a else 0.0) + \
                    (3.0 if (sg < 0) != keep_left and a else 0.0)             # else the side people pass on
                r = math.radians(a * sg)
                c, s_ = math.cos(r), math.sin(r)
                turns.append((cost, a, sg if a else 0, ex * c - ey * s_, ex * s_ + ey * c))
        turns.sort()
        now = [None] * len(limits)
        done = False
        for keep in (ROUND_TRIES[0][0], ROUND_TRIES[-1][0]):
            w = _past_wide((x, y, ex, ey, reach, last), T, limits, i, keep_left, keep)
            if w is not None:
                break
        if w is not None:
            out[i] = w
            continue
        for keep, look, most in ROUND_TRIES:
            far = max(0.3, min(look, reach + 0.2))
            for _c, a, sg, dx, dy in turns:
                if a > most:
                    continue
                along = vx * dx + vy * dy
                u = np.clip(along, 0.0, far)
                off = np.hypot(vx - u * dx, vy - u * dy) - t[:, 2]
                if ((off < keep) & (off < gap - 1e-3)).any():      # (one it stands closer to: away from it)
                    continue
                if a:                                  # its own way: the walls' rules hold for it as ever
                    bad = False
                    for j, (dist, margin, free) in enumerate(limits):
                        if free is not None and free[i]:
                            continue
                        if now[j] is None:
                            now[j] = float(dist([(x, y)])[0][0])
                        q = dist([(x + dx * f, y + dy * f) for f in (0.35 * far, 0.7 * far, far)])
                        if now[j] > 1e-9 and min(float(v[0]) for v in q) < min(margin, now[j]) - 0.02:
                            bad = True
                            break
                    if bad:
                        continue
                out[i] = (float(dx), float(dy), sg or last)
                done = True
                break
            if done:
                break
    return out


def off_facade(walks, dist, road, skip, facade_m, share):
    """walks [((dx, dy), speed)] with those of walkers closer than facade_m to a building drawn away from it, by at
    most share of the walk, to the middle of the pavement at most. dist: RoadWall.distance of the walkers to the
    buildings; road: their distances to the carriageway, or None; skip: per walker, left as it is. RoadWall.wall only
    keeps a walker from coming closer; one whose way lies against the houses brushed them all along the street."""
    res = list(walks)
    for i, (((dx, dy), sp), (d, nx, ny)) in enumerate(zip(walks, dist)):
        if skip[i] or sp <= 0.3 or d <= 1e-9:
            continue
        gap = (facade_m if road is None else min(facade_m, (float(d) + float(road[i])) / 2)) - float(d)
        if gap <= 0.03:
            continue
        want = min(share, 1.5 * gap)                    # the share of its walk that leads off the facade
        a = dx * nx + dy * ny
        if a >= want:
            continue
        lx, ly = dx - a * nx, dy - a * ny
        lr = math.hypot(lx, ly)
        f = math.sqrt(1.0 - want * want) / lr if lr > 1e-6 else 0.0
        ux, uy = lx * f + want * nx, ly * f + want * ny
        r = math.hypot(ux, uy)
        res[i] = ((float(ux / r), float(uy / r)), sp)
    return res


def avoid(reqs, others, keep_left=False, progress=0.0, horizon_s=HORIZON_S, blocked_out=None,
          member_touch=False, member_block=None, walls=None):
    """One avoidance step for many walkers at once (numpy). reqs [(x, y, ex, ey, v0, group, radius, personal)]: a
    walker's position, the unit direction it wants to walk, its speed, its group id (-1: alone), its body radius and
    the personal space it keeps beyond the bodies (None: PERSONAL_M); others [(x, y, vx, vy, group, radius)]: every
    walker on the street, the requesters among them (skipped at distance 0). Returns [((dx, dy), speed)].

    The wanted velocity is changed by: personal space (exponential, weaker behind), anticipation (a walker whose
    time to contact with another is under horizon_s moves to the side the two would pass on, earlier and gentler
    the further off the contact; Karamouzas et al. 2014), the keep side when someone comes the other way (right;
    left when keep_left), and walking at the pace of a slower walker straight ahead too close to pass. Group members
    keep MEMBER_M beyond their bodies from each other and do not anticipate each other. progress: share of v0 kept
    towards the goal whatever the others do (0: a walker may stop; the scramble's dense crowds keep a little), except
    against a standing or oncoming body right in front (touching it: no pushing into it, only round it; 2026-12-12
    twin_shibuya: crossers walking to their waiting spots pushed into the walkers standing there and stood inside
    them for 15 s). blocked_out: a list, filled with whether each walker is so blocked. member_touch: that holds for
    a body of the walker's own group too (the crossing crowd: a follower whose place swung round its leader walked
    through it, pushed on by progress; 2026-12-13 kexp: half its pairs under 0.3 m were group members). Not for the
    kerb crowd: its leaders and followers then hold each other up (4-13% gave up in the offline check).
    member_block: per walker, whether a touching body of its own group right in front stops it (default:
    member_touch); False for a group's leader, which goes round its followers instead (it never closes on them: the
    contact rule holds): a leader stood mid-crossing 75 s against its follower standing beside it, each waiting for
    the other (crowd79 2026-12-17, test_model_waves_on_the_scramble_phase_only's seeds: 12 of 24 had a crosser 4-50 s
    past the cars' green).
    walls: per walker, the unit way to a wall within reach of it (a facade beside a narrow pavement), or None: the
    side it passes someone on and the keep side are never the wall's (twin_salamanca 2026-12-19: a walker passed a
    walker standing on its line on the facade's side, where there was no room, and pressed into the facade 6 s)."""
    import numpy as np
    if not reqs:
        return []
    R_ = np.array([r[:7] for r in reqs], float)
    pers = np.array([PERSONAL_M if r[7] is None else float(r[7]) for r in reqs], float) if len(reqs[0]) > 7 \
        else np.full(len(reqs), PERSONAL_M)
    P, E, v0, gid, rad = R_[:, 0:2], R_[:, 2:4], R_[:, 4], R_[:, 5].astype(int), R_[:, 6]
    n = np.hypot(E[:, 0], E[:, 1])
    still = n < 1e-6
    E = E / np.where(still, 1.0, n)[:, None]
    U = E * v0[:, None]
    F = U.copy()
    slow = v0.copy()
    blocked = np.zeros(len(P), bool)
    W = np.zeros((len(P), 2))
    for i, w in enumerate(walls or ()):
        if w is not None and i < len(P):
            W[i] = w
    O = np.array(others, float).reshape(-1, 6)
    if len(O):
        dx = P[:, 0:1] - O[None, :, 0]
        dy = P[:, 1:2] - O[None, :, 1]
        r2 = dx * dx + dy * dy
        k, m = np.nonzero((r2 > 1e-6) & (r2 < LOOK_M * LOOK_M))
        if len(k):
            x, y = dx[k, m], dy[k, m]
            d = np.sqrt(r2[k, m])
            ex, ey = E[k, 0], E[k, 1]
            member = (gid[k] >= 0) & (O[m, 4].astype(int) == gid[k])
            Rb = rad[k] + O[m, 5]
            thing = np.isin(O[m, 4].astype(int), THINGS)
            R = Rb + np.where(member, MEMBER_M, pers[k])
            cosf = -(x * ex + y * ey) / d                   # > 0: the other is in front
            w = ANISO + (1.0 - ANISO) * (1.0 + cosf) / 2.0
            mag = np.minimum(PUSH_MAX, REPEL * np.exp((R - d) / np.where(member, MEMBER_REACH, REACH)) * w)
            mag = np.where((member & (d > R)) | thing, 0.0, mag)  # members keep their formation (followers steer to it)
            F[:, 0] += np.bincount(k, mag * x / d, minlength=len(P))
            F[:, 1] += np.bincount(k, mag * y / d, minlength=len(P))
            # anticipation: time to contact with the bodies + 0.1 m, from my wanted and the other's velocity
            vx, vy = U[k, 0] - O[m, 2], U[k, 1] - O[m, 3]
            a = vx * vx + vy * vy
            b = x * vx + y * vy
            Rc = Rb + 0.1
            c = d * d - Rc * Rc
            disc = b * b - a * c
            ok = (~member) & (~thing) & (a > 1e-6) & (b < 0) & (c > 0) & (disc > 0)
            tau = np.where(ok, (-b - np.sqrt(np.maximum(disc, 0.0))) / np.maximum(a, 1e-9), np.inf)
            ok &= tau < horizon_s
            if ok.any():
                kk = k[ok]
                sx, sy = x[ok] + vx[ok] * tau[ok], y[ok] + vy[ok] * tau[ok]      # apart at the moment of contact
                ekx, eky = E[kk, 0], E[kk, 1]
                rx, ry = -eky, ekx                       # to the walker's right (CARLA's x, y are left-handed)
                lat = sx * rx + sy * ry                  # > 0: at contact it would be to the other's right
                lon = sx * ekx + sy * eky
                keep = -1.0 if keep_left else 1.0
                side = np.where(np.abs(lat) < 0.25, keep, np.sign(lat))    # nearly head on: the keep side
                # not the wall's, passing one standing or going its way; one coming the other way keeps its side,
                # as the wall walker does not (keep side below): both sidestepping off the wall met again
                # (twin_salamanca 2026-12-19)
                towards = (O[m[ok], 2] * ekx + O[m[ok], 3] * eky) < -0.2
                side = np.where(~towards & (side * (rx * W[kk, 0] + ry * W[kk, 1]) > WALL_SIDE_COS), -side, side)
                closing = np.minimum(1.0, np.sqrt(a[ok]) / 1.0)            # a slow approach: a gentle answer
                am = ANTICIPATE * ((horizon_s - tau[ok]) / horizon_s) ** 2 * closing
                br = 0.35 * am * np.clip(-lon / np.maximum(np.hypot(sx, sy), 1e-6), 0.0, 1.0)
                F[:, 0] += np.bincount(kk, am * side * rx - br * ekx, minlength=len(P))
                F[:, 1] += np.bincount(kk, am * side * ry - br * eky, minlength=len(P))
            # someone coming the other way ahead: the keep side
            along_o = O[m, 2] * ex + O[m, 3] * ey
            onc = (~member) & (cosf > 0.5) & (d < KEEP_SIDE_M) & (along_o < -0.2)
            if onc.any():
                ko = k[onc]
                lx, ly = (E[ko, 1], -E[ko, 0]) if keep_left else (-E[ko, 1], E[ko, 0])
                ks = KEEP_SIDE * (1.0 - d[onc] / KEEP_SIDE_M)
                ks = np.where(lx * W[ko, 0] + ly * W[ko, 1] > WALL_SIDE_COS, 0.0, ks)      # the wall is there
                F[:, 0] += np.bincount(ko, ks * lx, minlength=len(P))
                F[:, 1] += np.bincount(ko, ks * ly, minlength=len(P))
            # a slower walker straight ahead, too close to pass: its pace (it is overtaken once there is room beside)
            side_off = np.abs(x * ey - y * ex)
            front = (cosf > 0.0) & (side_off < Rb) & (d * cosf < R + FOLLOW_M) & (along_o > 0.1)
            # (someone standing in the way is walked round: personal space and anticipation, not a stop behind it)
            if front.any():          # its pace, closing up to FOLLOW_GAP_M beyond the bodies over FOLLOW_HEADWAY_S
                # (a hard pace match chained through a dense counter-flow: a scramble's crowd crept at 0.65 m/s)
                gap_f = d[front] * cosf[front] - Rb[front] - FOLLOW_GAP_M
                np.minimum.at(slow, k[front], np.maximum(0.0, along_o[front] + gap_f / FOLLOW_HEADWAY_S))
            # touching a standing (or oncoming) body right in front: no pushing on into it
            mb = member_touch if member_block is None else np.asarray(member_block, bool)[k]
            touch = (mb | ~member) & (cosf > 0.6) & (side_off < Rb) & (d * cosf < Rb + 0.25) & (along_o < 0.3)
            blocked[k[touch]] = True
            near = (member_touch | ~member) & (d < Rb + CONTACT_M)
            kc, nx, ny = k[near], -x[near] / d[near], -y[near] / d[near]       # unit vectors towards the bodies
            away = np.maximum(0.0, O[m[near], 2] * nx + O[m[near], 3] * ny)     # how fast each moves off
    fwd = F[:, 0] * E[:, 0] + F[:, 1] * E[:, 1]
    if progress > 0:
        F += E * np.maximum(0.0, np.where(blocked, 0.0, progress) * v0 - fwd)[:, None]
    else:                        # no walking backwards from a crowd: sideways or a stop instead
        F -= E * np.minimum(0.0, fwd)[:, None]
    fwd = F[:, 0] * E[:, 0] + F[:, 1] * E[:, 1]
    F -= E * np.where(blocked, np.maximum(0.0, fwd), 0.0)[:, None]
    if len(O) and len(k) and len(kc):
        # at a body (CONTACT_M off it): never closing on it faster than it moves off, whichever way it lies. The
        # block above holds only one right in front; at an angle, the push round it and progress walked walkers
        # into bodies standing without physics (crowd78 twin_shibuya 2026-12-15: four pairs 0.22-0.39 m apart)
        for _ in range(2):
            for j in range(len(kc)):
                i = kc[j]
                over = F[i, 0] * nx[j] + F[i, 1] * ny[j] - away[j]
                if over > 0.0:
                    F[i, 0] -= over * nx[j]
                    F[i, 1] -= over * ny[j]
    if blocked_out is not None:
        blocked_out[:] = [bool(b_) for b_ in blocked]
    nF = np.hypot(F[:, 0], F[:, 1])
    okF = (nF > 1e-6) & ~still
    dirs = np.where(okF[:, None], F / np.where(okF, nF, 1.0)[:, None], E)
    speed = np.where(okF, np.minimum(np.minimum(nF, np.maximum(slow, 0.0)), v0 * 1.3), 0.0)
    speed = np.where(slow < v0 * 0.999, np.minimum(speed, np.maximum(slow, 0.0)), speed)
    return [((float(a_), float(b_)), float(s_)) for (a_, b_), s_ in zip(dirs, speed)]


WALL_M = 0.3                # walkers off a crossing keep their centre this far off CARLA's carriageway (RoadWall)
WALL_LOOK_M = 0.5           # ... judged at the point this far ahead of them
WALL_WAIT = 0.2             # what is left of a walk along the wall below this share of it: the walker waits
WALL_ROOM_M = 0.5           # ... and one turned along it waits rather than come closer than this to another walker
WALL_DEEP_M = 0.5           # ... when it is at least this far onto it (one at the kerb's edge walks as it was)
WALL_OFF = 0.6              # a walker on the carriageway (not crossing) walks at least this share of its walk off it
OUT_M = 30.0                # how far the way out of a junction's whole carriageway is looked for (RoadWall._out)
WALL_CAR_M = 4.0            # ... one at the kerb's edge too, when a vehicle's body is this close (it needs the lane's edge)


class RoadWall:
    """CARLA's carriageway (map.xodr's lane outlines: scramble.carriageway) as a wall for walkers who are not on a
    crossing: their walks are turned along its edge WALL_M off it, or stopped, never out onto it (2026-12-13
    twin_shibuya: walkers going round a corner's waiting crowd to their spots stepped 0.5-2 m out onto the road,
    and the taxi released on its green stood for them to the clip's end). shapes: shapely polygons in OpenDRIVE
    x, y (CARLA x, -y) when flip, else in CARLA x, y. near(x, y, margin) and push(x, y, margin) take the shapes'
    coordinates; wall() takes CARLA's."""

    def __init__(self, shapes, flip=True):
        import shapely
        self.shapes = list(shapes)
        self.tree = shapely.STRtree(self.shapes)
        self.flip = flip

    def __call__(self, x, y, margin=0.0):
        return self.near(x, y, margin)

    def near(self, x, y, margin=0.0):
        from shapely.geometry import Point
        return len(self.tree.query(Point(x, y), predicate="dwithin", distance=margin)) > 0

    def push(self, x, y, margin=0.0, tries=4):
        """(x, y) moved off the carriageway to margin m beyond its edge, the nearest way out (unchanged when
        farther already). Out of the shapes it touches first, a few times over; still on the carriageway then (the
        middle of a junction's many lanes: from one onto the next and back), out of all of it (_out). Three friends
        who had crossed Shibuya's diagonal circled 80 s round such a seam 4 m out on the road, a bus standing for
        them through its green, then in the box through the next walk (2026-12-24)."""
        from shapely.geometry import Point
        from shapely.ops import nearest_points, unary_union
        x0, y0 = x, y
        for _ in range(tries):
            p = Point(x, y)
            hit = self.tree.query(p, predicate="dwithin", distance=margin)
            if len(hit) == 0:
                break
            g = unary_union([self.shapes[i] for i in hit])
            inside = g.contains(p)
            q = nearest_points(g.boundary if inside else g, p)[0]
            dx, dy = (q.x - x, q.y - y) if inside else (x - q.x, y - q.y)
            n = math.hypot(dx, dy)
            if n < 1e-6:
                break
            x, y = q.x + dx / n * (margin + 1e-3), q.y + dy / n * (margin + 1e-3)
        if self.near(x, y, max(0.0, margin - 0.01)):
            return self._out(x0, y0, margin) or (x, y)
        return x, y

    def _out(self, x, y, margin):
        """The nearest point margin m off every shape (in their coordinates), slits narrower than twice that (0.2 m
        at least) between them counted as carriageway; None within OUT_M of none."""
        from shapely.geometry import Point, box
        from shapely.ops import nearest_points, unary_union
        cache = self.__dict__.setdefault("_whole", {})
        key = (int(x // 10), int(y // 10), round(margin, 2))
        g = cache.get(key)
        if g is None:
            cell = box(key[0] * 10 - OUT_M, key[1] * 10 - OUT_M, key[0] * 10 + 10 + OUT_M, key[1] * 10 + 10 + OUT_M)
            grown = unary_union([self.shapes[i].buffer(max(margin, 0.1) + 1e-3) for i in self.tree.query(cell)])
            g = cache[key] = grown if margin >= 0.1 else grown.buffer(margin - 0.1)
        p = Point(x, y)
        if not g.contains(p):
            return x, y
        q = nearest_points(g.boundary, p)[0]
        return (q.x, q.y) if math.hypot(q.x - x, q.y - y) <= OUT_M else None

    def on(self, x, y, margin=0.0):
        """Whether CARLA x, y lies on, or within margin m of, the carriageway."""
        return self.near(x, -y if self.flip else y, margin)

    def off(self, x, y, margin=0.0):
        """CARLA x, y moved off the carriageway to margin m beyond its edge (push), in CARLA x, y."""
        qx, qy = self.push(x, -y if self.flip else y, margin)
        return qx, (-qy if self.flip else qy)

    def crossed(self, a, b):
        """Metres of the straight line from CARLA a to b that lie on the carriageway."""
        from shapely.geometry import LineString
        from shapely.ops import unary_union
        f = -1.0 if self.flip else 1.0
        ln = LineString([(a[0], a[1] * f), (b[0], b[1] * f)])
        hit = self.tree.query(ln, predicate="intersects")
        if len(hit) == 0:
            return 0.0
        return float(ln.intersection(unary_union([self.shapes[i] for i in hit])).length)

    def distance(self, xy):
        """[(d, nx, ny)] for CARLA points xy: the distance to the carriageway (0 on it) and the unit way from its
        nearest point to the point (0, 0 on it)."""
        import numpy as np
        import shapely
        P = np.asarray(xy, float).reshape(-1, 2)
        if self.flip:
            P = P * np.array([1.0, -1.0])
        pts = shapely.points(P)
        (_i, idx), dist = self.tree.query_nearest(pts, return_distance=True, all_matches=False)
        out = np.zeros((len(P), 3))
        out[_i, 0] = dist
        far = dist > 1e-9
        if far.any():
            ln = shapely.shortest_line(shapely.points(P[_i[far]]), np.asarray(self.shapes, object)[idx[far]])
            c = shapely.get_coordinates(ln).reshape(-1, 2, 2)
            v = c[:, 0, :] - c[:, 1, :]
            n = np.maximum(np.hypot(v[:, 0], v[:, 1]), 1e-9)
            out[_i[far], 1] = v[:, 0] / n
            out[_i[far], 2] = v[:, 1] / n
        if self.flip:
            out[:, 2] = -out[:, 2]
        return out

    def wall(self, walks, pos, exempt=(), margin=WALL_M, look=WALL_LOOK_M, others=None, cars=None):
        """walks [((dx, dy), speed)] of walkers at pos [(x, y)] (CARLA), with those exempt (on a crossing) left as
        they are: a walk that would bring a walker within margin m of the carriageway, closer than it is, turned
        along the edge (what heads in taken out), slowed by as much, or stopped below WALL_WAIT of its speed.
        others [(x, y)]: everyone's positions (the walker itself among them); a walk turned along the edge that
        would bring its walker within WALL_ROOM_M of one of them, closer than now, waits instead: the wall took
        away the sidestep the avoidance had found (2026-12-13 twin_shibuya: five walkers slid along the edge into
        one pocket and stood 0.1-0.3 m apart, centre to centre, for 10 s).
        A walker already on the carriageway heads for the nearest point WALL_M off it, at least WALL_OFF of its walk
        that way, the avoidance's sidestep kept (2026-12-13 twin_shibuya: a group member walked 16 m along the road to its leader, the wall
        letting it, and held the taxi on its green). One at the kerb's edge (under WALL_DEEP_M onto it) walks as it
        was, unless a vehicle's body is within WALL_CAR_M of it: cars [(x, y, radius)] (car_discs; CARLA). Two friends
        landing from the diagonal walked 10 m along the kerb lane's edge, 0.4 m out, to their spots past the taxi
        standing at the stop line, and held it from its green to the clip's end (crowd78 twin_shibuya 2026-12-17)."""
        import numpy as np
        if not walks:
            return walks
        ex = np.zeros(len(walks), bool)
        ex[:len(exempt)] = np.asarray(exempt, bool)[:len(walks)]
        D = np.array([w[0] for w in walks], float).reshape(-1, 2)
        S = np.array([w[1] for w in walks], float)
        P = np.asarray(pos, float).reshape(-1, 2)
        go = ~ex & (S > 1e-6)
        if not go.any():
            return walks
        k = np.nonzero(go)[0]
        dp = self.distance(P[k])
        q = P[k] + D[k] * look
        dq = self.distance(q)
        hit = (dq[:, 0] < margin) & (dq[:, 0] < dp[:, 0] - 1e-3) & (dp[:, 0] > 1e-9)
        inside = dp[:, 0] <= 1e-9
        if not hit.any() and not inside.any():
            return walks
        out = list(walks)
        C = None if cars is None or not len(cars) else np.asarray([c[:3] for c in cars], float).reshape(-1, 3)
        for j in np.nonzero(inside)[0]:         # on the road: off it the nearest way first
            i = k[j]
            try:
                ox, oy = self.off(P[i, 0], P[i, 1], margin)
            except Exception:  # noqa: BLE001 - no way out found: as it was
                continue
            ex, ey = ox - P[i, 0], oy - P[i, 1]
            r = math.hypot(ex, ey)
            if r - margin < WALL_DEEP_M and not (C is not None and (np.hypot(C[:, 0] - P[i, 0], C[:, 1] - P[i, 1])
                                                                 - C[:, 2] < WALL_CAR_M).any()):
                continue                        # at the kerb's edge: as it was (the crowd waits there), no car by it
            nx, ny = ex / r, ey / r
            dx, dy = D[i]
            a = dx * nx + dy * ny
            if a >= WALL_OFF:
                continue                        # heading off it already
            lx, ly = dx - a * nx, dy - a * ny   # the avoidance's sidestep kept, the way off at least WALL_OFF of it
            lr = math.hypot(lx, ly)
            if lr < 1e-6:
                out[i] = ((float(nx), float(ny)), float(S[i]))
                continue
            f = math.sqrt(1.0 - WALL_OFF * WALL_OFF) / lr
            out[i] = ((float(lx * f + WALL_OFF * nx), float(ly * f + WALL_OFF * ny)), float(S[i]))
        O = None if others is None or not len(others) else np.asarray(others, float).reshape(-1, 2)
        for j in np.nonzero(hit)[0]:
            i = k[j]
            nx, ny = dp[j, 1], dp[j, 2]
            dx, dy = D[i]
            inn = dx * nx + dy * ny
            if inn < 0.0:
                dx, dy = dx - inn * nx, dy - inn * ny
            r = math.hypot(dx, dy)
            if r >= WALL_WAIT and O is not None:
                now = np.hypot(O[:, 0] - P[i, 0], O[:, 1] - P[i, 1])
                nxt = np.hypot(O[:, 0] - P[i, 0] - dx * look, O[:, 1] - P[i, 1] - dy * look)
                if ((now > 1e-6) & (nxt < WALL_ROOM_M) & (nxt < now - 1e-3)).any():
                    r = 0.0                     # no room along the edge: waits
            if r < WALL_WAIT:
                out[i] = ((float(D[i, 0]), float(D[i, 1])), 0.0)
            else:
                out[i] = ((float(dx / r), float(dy / r)), float(S[i] * r))
        return out


def smooth(prev_dir, prev_speed, new_dir, new_speed, dt, turn_deg_s=TURN_DEG_S, accel=ACCEL, decel=DECEL):
    """((dx, dy), speed) from the last command towards the new one, turning at most turn_deg_s and changing speed at
    most accel/decel (no sudden turns, no sliding); a walker slower than FREE_TURN_MPS turns at once."""
    dt = max(1e-3, float(dt))
    sp = float(new_speed)
    ps = float(prev_speed or 0.0)
    sp = min(sp, ps + accel * dt) if sp > ps else max(sp, ps - decel * dt)
    if prev_dir is None or ps < FREE_TURN_MPS or sp < 1e-3:
        return new_dir, sp
    a0 = math.atan2(prev_dir[1], prev_dir[0])
    a1 = math.atan2(new_dir[1], new_dir[0])
    da = (a1 - a0 + math.pi) % (2 * math.pi) - math.pi
    lim = math.radians(turn_deg_s) * dt
    if abs(da) > lim:
        a = a0 + math.copysign(lim, da)
        if abs(da) > math.radians(100.0):       # turning round: slow down while turning (people stop to turn back)
            sp = min(sp, max(0.0, ps - decel * dt))
        return (math.cos(a), math.sin(a)), sp
    return new_dir, sp


# formations of a walking group (offsets right, back of the leader, m): abreast at low density (Moussaid et al.
# 2010: dyads and triads walk side by side, ~0.75 m apart), a V and then a line (river-like) when it gets dense or
# narrow (groups of 4-5: two by two); FORMATION[k] = (abreast offsets, file offsets) for the k - 1 members
FORMATION = {
    2: ([(0.75, 0.0)], [(0.15, 1.0)]),
    3: ([(0.75, 0.0), (-0.75, 0.0)], [(0.15, 1.0), (-0.1, 2.0)]),
    4: ([(0.75, 0.0), (-0.75, 0.0), (0.0, 1.1)], [(0.65, 0.0), (0.0, 1.1), (0.65, 1.1)]),
    5: ([(0.75, 0.0), (-0.75, 0.0), (0.4, 1.1), (-0.4, 1.1)], [(0.65, 0.0), (0.0, 1.1), (0.65, 1.1), (0.3, 2.2)]),
}
SQUEEZE_S = 1.5             # a group changes formation over about this long


def formation_offset(size, rank, squeeze, child=False):
    """(right, back) of member rank (1..size-1) of a group of size at squeeze 0 (abreast) .. 1 (in a line)."""
    size = max(2, min(5, int(size)))
    ab, fi = FORMATION[size]
    r = (rank - 1) % len(ab)
    (ra, ba), (rf, bf) = ab[r], fi[r]
    q = max(0.0, min(1.0, float(squeeze)))
    right, back = ra + (rf - ra) * q, ba + (bf - ba) * q
    if child:                    # a child walks close beside its adult
        right *= 0.8
    return right, back


def crowding(x, y, hx, hy, others, own_group=-1, reach=2.5):
    """How crowded it is around a walker heading (hx, hy): 0 (free) .. 1 (strangers close beside or coming the other
    way in its lane) from others [(x, y, vx, vy, group, radius)]: a group squeezes into a line with it."""
    score = 0.0
    for ox, oy, vx, vy, g, _r in others:
        if own_group >= 0 and int(g) == own_group:
            continue
        dx, dy = ox - x, oy - y
        d = math.hypot(dx, dy)
        if d < 1e-3 or d > reach:
            continue
        ahead = (dx * hx + dy * hy) / d
        lateral = abs(dx * hy - dy * hx)
        if ahead > 0.3 and lateral < 1.6 and (vx * hx + vy * hy) < 0.2:   # in its lane ahead, coming or standing
            score += 0.6 * (1.0 - d / reach) + 0.2
        elif lateral < 1.6:
            score += 0.25 * (1.0 - d / reach)
    return min(1.0, score)


# --- measures of a trial ---------------------------------------------------------------------------------------

SAMPLE_S = 0.2              # frames.csv sampled this often
VEL_S = 0.4                 # a walker's velocity from its positions this far apart (an animation steps its root)
MOVING = 0.4                # m/s: a walker faster than this walks
TURN_WINDOW_S = 0.4         # a sudden turn: the walking direction changes more than SUDDEN_DEG within this
SUDDEN_DEG = 70.0
UTURN_DEG, UTURN_S = 150.0, 3.0     # a U-turn: the walking direction reverses (> UTURN_DEG) within UTURN_S
SLIDE_DEG = 50.0            # sliding: facing more than this off the way it moves while walking
GROUP_M, GROUP_S = 2.0, 6.0  # two walkers within GROUP_M for GROUP_S, moving alike: a walking group
EPISODE_GAP_S = 0.6


def read_walkers(frames_csv, t0=None, t1=None, sample_s=SAMPLE_S):
    """[(t, {actor id: (x, y, z, yaw, type id, vx, vy)})] of the walkers (vx, vy: CARLA's reported velocity: the
    walk it is told to do, also while a wall or another walker holds it back) in a trial's frames.csv every sample_s (hidden
    walkers, 50 m or more under the ground, left out)."""
    out, cur, ct, next_t = [], None, None, None
    with open(frames_csv, newline="") as f:
        rd = csv.reader(f, delimiter=";")
        head = next(rd)
        ix = {k: i for i, k in enumerate(head)}
        it, ik, ity = ix["timestamp"], ix["kind"], ix["type_id"]
        iid, ixx, iy, iz, iyaw = ix["actor_id"], ix["pos_x"], ix["pos_y"], ix["pos_z"], ix["rot_yaw"]
        ivx, ivy = ix["vel_x"], ix["vel_y"]
        for r in rd:
            ty = r[ity]
            if not ty.startswith("walker."):
                continue
            t = float(r[it])
            if (t0 is not None and t < t0) or (t1 is not None and t > t1):
                continue
            if t != ct:
                if next_t is not None and t < next_t - 1e-6:
                    continue
                cur, ct = {}, t
                out.append((t, cur))
                next_t = t + sample_s
            z = float(r[iz])
            if z < -50.0:
                continue
            cur[r[iid]] = (float(r[ixx]), float(r[iy]), z, float(r[iyaw]), ty, float(r[ivx] or 0.0),
                           float(r[ivy] or 0.0))
    return out


def read_camera(path):
    with open(path, newline="") as f:
        return [tuple(float(r[k]) for k in ("t", "x", "y", "z", "yaw", "pitch"))
                for r in csv.DictReader(f, delimiter=";")]


def in_view(cam, x, y, fov_deg, view_m=60.0):
    dx, dy = x - cam[1], y - cam[2]
    d = math.hypot(dx, dy)
    if d > view_m:
        return False
    if d < 2.0:
        return True
    off = abs((math.degrees(math.atan2(dy, dx)) - cam[4] + 180.0) % 360.0 - 180.0)
    return off <= fov_deg / 2.0


def _velocities(samples, vel_s=VEL_S):
    """{t index: {id: (vx, vy)}} from positions vel_s apart (centred)."""
    k = max(1, int(round(vel_s / 2 / SAMPLE_S)))
    out = []
    for i, (t, rows) in enumerate(samples):
        a, b = samples[max(0, i - k)], samples[min(len(samples) - 1, i + k)]
        dt = b[0] - a[0]
        v = {}
        for aid in rows:
            pa, pb = a[1].get(aid), b[1].get(aid)
            if pa is None or pb is None or dt <= 0:
                v[aid] = (0.0, 0.0)
            else:
                v[aid] = ((pb[0] - pa[0]) / dt, (pb[1] - pa[1]) / dt)
        out.append(v)
    return out


def _episodes(times_by_key, gap_s=EPISODE_GAP_S):
    """{key: [(t start, t end)]} from {key: sorted times}."""
    out = {}
    for key, ts in times_by_key.items():
        eps = []
        for t in ts:
            if eps and t - eps[-1][1] <= gap_s:
                eps[-1][1] = t
            else:
                eps.append([t, t])
        out[key] = [tuple(e) for e in eps]
    return out


def measure(samples, cam=None, fov=90.0, view_m=60.0, obstacles=()):
    """Spacing and motion measures of walkers (read_walkers' samples). cam: a film camera.csv's rows (then the "view"
    measures count walkers in its field of view within view_m); obstacles: [(x, y, yaw, half length, half width)]
    (parked bicycles and cars) walkers should not walk into. Returns a dict (see tools/walker_spacing.py)."""
    import bisect
    vel = _velocities(samples)
    cam_t = [c[0] for c in cam] if cam else []

    def cam_at(t):
        if not cam:
            return None
        i = min(max(0, bisect.bisect_left(cam_t, t)), len(cam) - 1)
        return cam[i] if abs(cam[i][0] - t) < 0.2 else None

    walker_s = view_walker_s = 0.0
    over, touch, near_nn = {}, {}, []
    over_v, touch_v = {}, {}
    rel_at = {}
    together = {}            # pair -> [(t, d, same velocity)]
    slide = moving = slide_v = moving_v = 0
    inside_obs = {}
    for i, (t, rows) in enumerate(samples):
        c = cam_at(t)
        seen = {aid for aid, r in rows.items() if c is not None and in_view(c, r[0], r[1], fov, view_m)}
        walker_s += SAMPLE_S * len(rows)
        view_walker_s += SAMPLE_S * len(seen)
        v = vel[i]
        heads = {}
        for aid, r in rows.items():
            vx, vy = v.get(aid, (0.0, 0.0))
            sp = math.hypot(vx, vy)
            yaw = math.radians(r[3])
            fx, fy = math.cos(yaw), math.sin(yaw)
            heads[aid] = (fx, fy)
            if sp > MOVING:
                moving += 1
                cosd = (vx * fx + vy * fy) / sp
                sl = cosd < math.cos(math.radians(SLIDE_DEG))
                slide += sl
                if aid in seen:
                    moving_v += 1
                    slide_v += sl
        grid = {}
        for aid, r in rows.items():
            grid.setdefault((int(r[0] // 3), int(r[1] // 3)), []).append(aid)
        nn = {}
        for aid, r in rows.items():
            gx, gy = int(r[0] // 3), int(r[1] // 3)
            for ox in (-1, 0, 1):
                for oy in (-1, 0, 1):
                    for bid in grid.get((gx + ox, gy + oy), ()):
                        if bid == aid:
                            continue
                        q = rows[bid]
                        if abs(q[2] - r[2]) > LEVEL_DZ_M:
                            continue
                        d = math.hypot(q[0] - r[0], q[1] - r[1])
                        if d < nn.get(aid, 9e9):
                            nn[aid] = d
                        if bid < aid:
                            continue
                        if d > GROUP_M:
                            continue
                        key = (aid, bid)
                        va, vb = v.get(aid, (0, 0)), v.get(bid, (0, 0))
                        rel = math.hypot(va[0] - vb[0], va[1] - vb[1])
                        alike = math.hypot(*va) > MOVING and math.hypot(*vb) > MOVING and rel < 0.35
                        together.setdefault(key, []).append((t, d, alike))
                        A = (r[0], r[1], heads[aid], r[4])
                        B = (q[0], q[1], heads[bid], q[4])
                        if gap(A, B) < 0.0:
                            over.setdefault(key, []).append(t)
                            rel_at.setdefault(key, []).append(rel)
                            if aid in seen or bid in seen:
                                over_v.setdefault(key, []).append(t)
                        if gap(A, B, clothed=True) < 0.0:
                            touch.setdefault(key, []).append(t)
                            if aid in seen or bid in seen:
                                touch_v.setdefault(key, []).append(t)
        for aid, d in nn.items():
            if math.hypot(*v.get(aid, (0, 0))) > MOVING:
                near_nn.append(d)
        for ob in obstacles:
            ox_, oy_, oyaw, hl, hw = ob
            cs, sn = math.cos(math.radians(oyaw)), math.sin(math.radians(oyaw))
            gx0, gy0 = int(ox_ // 3), int(oy_ // 3)
            for aid in [a for dx in (-1, 0, 1) for dy in (-1, 0, 1) for a in grid.get((gx0 + dx, gy0 + dy), ())]:
                r = rows[aid]
                f = (r[0] - ox_) * cs + (r[1] - oy_) * sn
                lat = -(r[0] - ox_) * sn + (r[1] - oy_) * cs
                if abs(f) < hl + 0.1 and abs(lat) < hw + 0.1:       # its centre inside the box (+ a body's edge)
                    inside_obs.setdefault((aid, ob[:2]), []).append(t)
    eps_over = _episodes(over)
    eps_touch = _episodes(touch)
    through = 0
    for key, eps in eps_over.items():
        if max(rel_at.get(key, [0.0])) > 0.5:
            through += len(eps)
    groups = []
    for key, rows in together.items():
        alike = [d for _t, d, a in rows if a]
        if len(alike) * SAMPLE_S >= GROUP_S:
            groups.extend(alike)
    walker_min = walker_s / 60.0 or 1.0
    view_min = view_walker_s / 60.0 or 1.0

    def pct(xs, q):
        if not xs:
            return None
        xs = sorted(xs)
        return round(xs[min(len(xs) - 1, int(q * len(xs)))], 2)
    over_s = sum(len(ts) for ts in over.values()) * SAMPLE_S
    touch_s = sum(len(ts) for ts in touch.values()) * SAMPLE_S
    over_vs = sum(len(ts) for ts in over_v.values()) * SAMPLE_S
    touch_vs = sum(len(ts) for ts in touch_v.values()) * SAMPLE_S
    turns = motion(samples, vel)
    return {
        "walker_min": round(walker_s / 60.0, 1), "view_walker_min": round(view_walker_s / 60.0, 1),
        "overlap_pair_s": round(over_s, 1), "overlap_episodes": sum(len(e) for e in eps_over.values()),
        "overlap_s_per_walker_min": round(over_s / walker_min, 3),
        "through_episodes": through,
        "contact_pair_s": round(touch_s, 1), "contact_episodes": sum(len(e) for e in eps_touch.values()),
        "contact_s_per_walker_min": round(touch_s / walker_min, 3),
        "view_overlap_pair_s": round(over_vs, 1), "view_contact_pair_s": round(touch_vs, 1),
        "view_overlap_s_per_walker_min": round(over_vs / view_min, 3) if view_walker_s else None,
        "view_overlap_episodes": sum(len(e) for e in _episodes(over_v).values()),
        "nn_moving_p05": pct(near_nn, 0.05), "nn_moving_p50": pct(near_nn, 0.5),
        "group_pair_d_p10": pct(groups, 0.1), "group_pair_d_p50": pct(groups, 0.5),
        "group_pair_under_0_5": round(sum(1 for d in groups if d < 0.5) / len(groups), 3) if groups else None,
        "slide_share": round(slide / moving, 3) if moving else None,
        "view_slide_share": round(slide_v / moving_v, 3) if moving_v else None,
        "sudden_turns_per_walker_min": round(turns["sudden"] / walker_min, 3),
        "uturns": turns["uturns"], "uturns_per_walker_min": round(turns["uturns"] / walker_min, 3),
        "inside_obstacle_episodes": sum(len(e) for e in _episodes(inside_obs).values()),
        "inside_obstacle_s": round(sum(len(ts) for ts in inside_obs.values()) * SAMPLE_S, 1),
        "worst_overlaps": sorted(((round(e[0], 1), round(e[1] - e[0] + SAMPLE_S, 1), k[0], k[1])
                                  for k, es in eps_over.items() for e in es), key=lambda r: -r[1])[:8],
        "uturn_list": turns["uturn_list"][:12],
    }


def motion(samples, vel=None):
    """Sudden turns and U-turns of walking walkers: {"sudden": n, "uturns": n, "uturn_list": [(t, id, x, y)]}."""
    vel = vel or _velocities(samples)
    hist = {}                # id -> [(t, angle)] while moving
    sudden = uturns = 0
    ulist = []
    last_u = {}
    for i, (t, rows) in enumerate(samples):
        for aid, r in rows.items():
            vx, vy = vel[i].get(aid, (0.0, 0.0))
            h = hist.setdefault(aid, [])
            if math.hypot(vx, vy) <= MOVING:
                continue
            a = math.degrees(math.atan2(vy, vx))
            for tb, ab in reversed(h):
                if t - tb > UTURN_S:
                    break
                dd = abs((a - ab + 180.0) % 360.0 - 180.0)
                if t - tb <= TURN_WINDOW_S + 1e-6 and dd > SUDDEN_DEG:
                    sudden += 1
                    break
            for tb, ab in h:
                if t - tb <= UTURN_S and abs((a - ab + 180.0) % 360.0 - 180.0) > UTURN_DEG:
                    if t - last_u.get(aid, -99.0) > UTURN_S * 2:
                        uturns += 1
                        ulist.append((round(t, 1), aid, round(r[0], 1), round(r[1], 1)))
                    last_u[aid] = t
                    break
            h.append((t, a))
            while h and t - h[0][0] > UTURN_S:
                del h[0]
    return {"sudden": sudden, "uturns": uturns, "uturn_list": ulist}


# --- stuck walkers -------------------------------------------------------------------------------------------------

STUCK_S = 4.0               # told to walk but moving slower than STUCK_MPS for this long: stuck
STUCK_MPS = 0.2
INTENT_MPS = 0.3            # told to walk: the walker's command (walker_intents.csv), else CARLA's reported velocity


def read_intents(path):
    """{actor id: [(t, commanded speed)]} from a trial's walker_intents.csv (crowdpeds/scramble write it), or None."""
    p = Path(path)
    if not p.exists():
        return None
    out = {}
    with open(p, newline="") as f:
        for r in csv.DictReader(f, delimiter=";"):
            out.setdefault(r["actor_id"], []).append((float(r["t"]), float(r["cmd"])))
    return out


def stuck(samples, cam=None, fov=90.0, view_m=60.0, intents=None, stuck_s=STUCK_S):
    """Walkers that are told to walk but do not get anywhere (a wall, a post, a knot of walkers pushing into each
    other): {"stuck_walkers": n, "view_stuck_walkers": n in the camera's view, "stuck_s": walker-seconds,
    "stuck_list": [(t start, seconds, id, x, y, in view)]}. Told to walk: the walker's command in intents (read_intents)
    when the trial logged them, else CARLA's reported velocity (which keeps the commanded walk while something holds
    the walker back)."""
    import bisect
    cam_t = [c[0] for c in cam] if cam else []

    def cam_at(t):
        if not cam:
            return None
        i = min(max(0, bisect.bisect_left(cam_t, t)), len(cam) - 1)
        return cam[i] if abs(cam[i][0] - t) < 0.2 else None

    def told(aid, t, r):
        if intents is not None:
            xs = intents.get(aid)
            if not xs:
                return False
            i = bisect.bisect_right([x[0] for x in xs], t) - 1
            return i >= 0 and xs[i][1] > INTENT_MPS and t - xs[i][0] < 2.0
        return math.hypot(r[5], r[6]) > INTENT_MPS

    track = {}               # id -> [(t, x, y, told)]
    runs = {}                # id -> start t of the current stuck run
    out = []
    total = 0.0
    k = int(round(stuck_s / SAMPLE_S))
    for t, rows in samples:
        c = cam_at(t)
        for aid, r in rows.items():
            h = track.setdefault(aid, [])
            h.append((t, r[0], r[1], told(aid, t, r)))
            if len(h) > k + 1:
                del h[0]
            ok = len(h) > k and h[-1][0] - h[0][0] >= stuck_s - 1e-6 and all(x[3] for x in h) and \
                sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(h, h[1:])) < STUCK_MPS * stuck_s
            if ok:
                total += SAMPLE_S
                if aid not in runs:
                    runs[aid] = [h[0][0], t, r[0], r[1], False]
                runs[aid][1] = t
                if c is not None and in_view(c, r[0], r[1], fov, view_m):
                    runs[aid][4] = True
            elif aid in runs:
                s0, s1, x, y, seen = runs.pop(aid)
                out.append((round(s0, 1), round(s1 - s0, 1), aid, round(x, 1), round(y, 1), seen))
    for aid, (s0, s1, x, y, seen) in runs.items():
        out.append((round(s0, 1), round(s1 - s0, 1), aid, round(x, 1), round(y, 1), seen))
    out.sort(key=lambda r: -r[1])
    return {"stuck_walkers": len({r[2] for r in out}), "view_stuck_walkers": len({r[2] for r in out if r[5]}),
            "stuck_s": round(total, 1), "stuck_list": out[:20]}


# --- walkers pressing into a wall ----------------------------------------------------------------------------------

PRESS_WIN_S = 1.0           # a walker's headway is judged over this long ...
PRESS_SHARE = 0.35          # ... told to walk, it made less than this share of its walk's way where it faces
PRESS_S = 2.0               # ... for at least this long: it presses into something (pressing)
PRESS_AHEAD_M = 1.0         # another walker this close in front (centre to centre) holds it: a knot, not a wall
PRESS_WALL_M = 1.0          # a building footprint this close ahead along its facing: it presses into the building


def pressing(samples, intents, walls=None, cam=None, fov=90.0, view_m=60.0, press_s=PRESS_S):
    """Walkers told to walk that keep pressing into something they cannot pass (a facade, a wall, a vending
    machine): over PRESS_WIN_S each made less than PRESS_SHARE of its commands' way in the direction it faces
    (CARLA turns a walker's body to its walk; a held walker faces the wall it pushes into and slides along it or
    stands), with no other walker within PRESS_AHEAD_M in front of it (a knot of walkers is walker_stuck's and
    walker_overlap's), for press_s or longer. A sliding walker gets somewhere, so stuck() missed it (twin_salamanca
    2026-12-19: a walker walked face first into a facade and slid along it 6 s, others bunching beside her).
    intents: read_intents' {id: [(t, commanded speed)]} (required: CARLA's velocity is the walk it got, not the one
    it was told); walls(x, y, ux, uy) -> metres to a building ahead along (ux, uy), or None (none within
    PRESS_WALL_M; negative: the walker stands in a footprint). {"pressing_walkers": n, "pressing_s": walker-seconds,
    "press_list": [(t start, seconds, id, x, y, in view, "building", "arcade" (inside a footprint: an arcade's
    columns, a passage) or "something")]}."""
    import bisect
    if not intents:
        return {"pressing_walkers": 0, "pressing_s": 0.0, "press_list": []}
    cam_t = [c[0] for c in cam] if cam else []
    it = {a: ([x[0] for x in xs], xs) for a, xs in intents.items()}

    def cam_at(t):
        if not cam:
            return None
        i = min(max(0, bisect.bisect_left(cam_t, t)), len(cam) - 1)
        return cam[i] if abs(cam[i][0] - t) < 0.2 else None

    def told(aid, t):
        got = it.get(aid)
        if not got:
            return 0.0
        i = bisect.bisect_right(got[0], t) - 1
        return got[1][i][1] if i >= 0 and t - got[1][i][0] < 2.0 else 0.0

    def way(aid, h):
        """Metres its commands would have taken it over the window h, and since when it was told to walk in it: one
        standing until 0.4 s ago was measured against a second's walk (twin_shibuya_scramble, 2026-12-25)."""
        m, since = 0.0, None
        for a, b in zip(h, h[1:]):
            n = max(1, int(round((b[0] - a[0]) / 0.1)))
            for k in range(n):
                v = told(aid, a[0] + (b[0] - a[0]) * (k + 0.5) / n)
                m += v * (b[0] - a[0]) / n
                since = (a[0] + (b[0] - a[0]) * k / n if since is None else since) if v > INTENT_MPS else None
        return m, since

    hist, runs, out = {}, {}, []
    for t, rows in samples:
        c = cam_at(t)
        pts = [(a, r[0], r[1], r[2]) for a, r in rows.items()]
        for aid, r in rows.items():
            h = hist.setdefault(aid, [])
            h.append((t, r[0], r[1]))
            while len(h) > 1 and t - h[1][0] >= PRESS_WIN_S - 1e-6:
                del h[0]
            ok = False
            cmd = told(aid, t)
            if cmd > INTENT_MPS and PRESS_WIN_S - 1e-6 <= t - h[0][0] <= PRESS_WIN_S + 0.5:
                yaw = math.radians(r[3])
                ux, uy = math.cos(yaw), math.sin(yaw)
                asked, since = way(aid, h)
                if asked > INTENT_MPS * PRESS_WIN_S and since is not None and \
                        (r[0] - h[0][1]) * ux + (r[1] - h[0][2]) * uy < PRESS_SHARE * asked:
                    ok = not any(o != aid and abs(oz - r[2]) < LEVEL_DZ_M and
                                 math.hypot(ox - r[0], oy - r[1]) < PRESS_AHEAD_M and
                                 (ox - r[0]) * ux + (oy - r[1]) * uy > 0.5 * math.hypot(ox - r[0], oy - r[1])
                                 for o, ox, oy, oz in pts)
            if ok:
                if aid not in runs:
                    runs[aid] = [max(t - PRESS_WIN_S, since), t, r[0], r[1], False, False]
                run = runs[aid]
                run[1] = t
                if c is not None and in_view(c, r[0], r[1], fov, view_m):
                    run[4] = True
                if walls is not None and run[5] != "building":
                    try:
                        got = walls(r[0], r[1], ux, uy)
                    except Exception:  # noqa: BLE001 - unnamed then
                        got = None
                    if got is not None:
                        run[5] = "arcade" if got < 0 else "building"
            elif aid in runs:
                s0, s1, x, y, seen, bld = runs.pop(aid)
                if s1 - s0 >= press_s - 1e-6:
                    out.append((round(s0, 1), round(s1 - s0, 1), aid, round(x, 1), round(y, 1), seen,
                                bld or "something"))
    for aid, (s0, s1, x, y, seen, bld) in runs.items():
        if s1 - s0 >= press_s - 1e-6:
            out.append((round(s0, 1), round(s1 - s0, 1), aid, round(x, 1), round(y, 1), seen,
                        bld or "something"))
    out.sort(key=lambda r: -r[1])
    return {"pressing_walkers": len({r[2] for r in out}), "pressing_s": round(sum(r[1] for r in out), 1),
            "press_list": out[:20]}


def building_ahead(footprints, reach=PRESS_WALL_M, step=0.2):
    """walls(x, y, ux, uy) for pressing(): metres to the first of the footprints (inbuildings.Footprints) along
    (ux, uy) within reach, else None; -1 for a walker standing in a footprint (an arcade, a passage, a doorway: what
    holds it there is no footprint's edge)."""
    def ahead(x, y, ux, uy):
        if footprints.containing(x, y):
            return -1.0
        for j in range(1, int(round(reach / step)) + 1):
            if footprints.containing(x + j * step * ux, y + j * step * uy):
                return j * step
        return None
    return ahead
