"""Where far-side signal heads hang: Japan's overhanging arms and the US's mast arms (no CARLA, no SUMO here).

signals.plan_heads puts every head at its approach's stop line, the near-side kerb pole of the Netherlands, the UK and
most of Europe (CROW, Vienna Convention art. 23). In Japan and the US the primary heads are on the far side of the
junction, over the lanes:

- Japan (信号機設置の指針; 日本の信号機): the head on the far side, on an arm overhanging the road from a pole at the
  far-side kerb, 2.0 m standard and 3.5 m long, head bottom at least 5.1 m above the road. Each signal group's
  horizontal head on the arm over its lanes, side by side where they fit, else one under the other;
- the US (MUTCD 11th ed. 4D.13-4D.15): at least two primary faces 40-180 ft past the stop line, overhead faces
  preferred, one centred over each lane; a mast arm from a pole at the far-side kerb (NYC: M-2A poles with 20 ft or
  40 ft arms), housing bottom at least 15 ft above the road.

Coordinates are a plane (x, y) with the approach's travel direction u and the kerb side k (the right of travel on
right-hand maps): plan_far works in whatever frame it is given (signals.plan_mounts passes SUMO's). The poles are
checked against the map's carriageway by the caller (free(x, y)).
"""
import math

FAR_PAST_M = 1.0        # the far-side pole this far past where the approach's kerb line leaves the junction
FAR_STEPS = (0.0, 1.0, 2.0, 3.0, 4.0, 6.0)   # ... and further on until it stands off the carriageway
OUT_STEPS = (0.0, 0.5, 1.0, 1.5, 2.0, 3.0)   # ... or further out from the kerb line
KERB_OUT_M = 0.6        # the pole's axis this far past the kerb line (as signals.HEAD_BEYOND_KERB_M)
DEFAULT_ACROSS_M = 14.0  # the junction's depth along the approach where its shape says nothing
MAX_ACROSS_M = 80.0     # the junction's far edge is looked for this far along the approach
MAX_FAR_M = 55.0        # a far edge further than this (merged junctions, a plaza): the kerb head stays (MUTCD's
                        # 180 ft = 55 m limit from the stop line, less the far-side steps)
JP_HEAD_W = 0.99        # a Japanese 250 mm horizontal head's width (street_props SM_CC_JP_SignalCar250)
JP_GAP_M = 0.12         # between two heads side by side on one arm
JP_ROW_DZ = 0.45        # a head that does not fit beside the others hangs this far under the one before
END_KEEP_M = 0.15       # a head's edge this far inside the arm's end


def ray_exit(px, py, ux, uy, poly, reach=MAX_ACROSS_M):
    """How far along the ray from (px, py) in direction (ux, uy) it last crosses the polygon's outline within reach
    (the junction's far edge), or None when it crosses nothing."""
    best = None
    n = len(poly)
    for k in range(n):
        ax, ay = poly[k]
        bx, by = poly[(k + 1) % n]
        ex, ey = bx - ax, by - ay
        den = ux * ey - uy * ex
        if abs(den) < 1e-12:
            continue
        t = ((ax - px) * ey - (ay - py) * ex) / den        # along the ray
        s = ((ax - px) * uy - (ay - py) * ux) / den        # along the edge
        if 0.0 <= s <= 1.0 and 0.0 < t <= reach and (best is None or t > best):
            best = t
    return best


def far_pole(kx, ky, ux, uy, sx, sy, across, free):
    """The far-side pole: from the approach's kerb line point (kx, ky) at the stop line, along travel (ux, uy) past
    the junction's far edge `across` m away (+ FAR_PAST_M), on the kerb side (sx, sy unit vector) KERB_OUT_M out;
    then further on or out until free(x, y). Returns (x, y, along, out) or None."""
    for out in OUT_STEPS:
        for step in FAR_STEPS:
            d = across + FAR_PAST_M + step
            o = KERB_OUT_M + out
            x, y = kx + ux * d + sx * o, ky + uy * d + sy * o
            if free(x, y):
                return x, y, d, o
    return None


def pick_arm(need, arms):
    """The shortest arm (length, ...) of `arms` (sorted by length) at least `need` m long, else the longest."""
    if not arms:
        return None
    for a in arms:
        if a[0] >= need:
            return a
    return arms[-1]


def jp_heads(dists, arm_len, head_w=JP_HEAD_W):
    """Positions of Japanese horizontal heads along an arm of arm_len: [(distance from the pole, rows down)] for each
    group, wanted over its lanes' middle (dists, the groups from the kerb outwards). As many as fit side by side
    (each a head's width + JP_GAP_M from the next, the last no further than the arm allows, the others moved
    towards the pole as needed); the rest hang under them, row by row."""
    lo, hi = head_w / 2 + 0.25, arm_len - head_w / 2 - END_KEEP_M
    pitch = head_w + JP_GAP_M
    per_row = max(1, int((hi - lo) / pitch + 1e-9) + 1)
    first = [min(max(d, lo), hi) for d in dists[:per_row]]
    cols = [0.0] * len(first)
    for k in range(len(first) - 1, -1, -1):
        cols[k] = first[k] if k == len(first) - 1 else min(first[k], cols[k + 1] - pitch)
    if cols and cols[0] < lo:           # pushed past the pole's end: from the pole outwards instead
        cols = [lo + k * pitch for k in range(len(first))]
    return [(cols[k % per_row], k // per_row) for k in range(len(dists))]


def us_heads(dists, arm_len):
    """US heads over each lane's centre: the lanes' distances from the pole that the arm reaches (a head's housing
    half width + END_KEEP_M inside its end), as [(lane k, distance)]."""
    return [(k, max(0.6, d)) for k, d in enumerate(dists) if d <= arm_len - 0.21 - END_KEEP_M + 1e-9]
