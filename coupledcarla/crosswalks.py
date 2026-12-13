"""Scenario crossers on the placed crosswalk, not on the raw OSM node.

A pedestrian bot that crosses a street (spawn on one kerb, its path's first point on the other) crosses on the
crosswalk object the map placed there (roadmarks.crosswalk_objects on generated maps, the level's own crosswalks on
CARLA towns and twins), from the landing at its near end to the landing at its far end. The OSM crossing node is
where a mapper clicked: on Nachtegaallaan (eindhoven_centre) it lies 1.4 m inside netconvert's Parklaan junction,
so the zebra went 3.5 m south to the start of the street, with raised landings at both ends, while the pedestrian
spawned and walked at the node, in a junction corner with no pavement (its feet 0.07 m under the road, 2026-12-13).

The crosswalks come from carla.Map.get_crosswalks() (each outline a closed ring of points, the first repeated at
its end). A crosswalk matches a crossing when its across direction lies within ALIGN_DEG of the walker's walk line
and it lies within SNAP_M of the walker's spawn (at its near end) and of the walk's first point (at its far end); the
nearest match wins. The walker then waits
LANDING_IN_M beyond the near end (on the landing), and its first path point goes LANDING_OUT_M beyond the far end.

bot `crossing`: auto (default) snaps when a crosswalk matches; true also warns when none does; false keeps the
raw points.
"""
import math

SNAP_M = 6.0          # a crosswalk this close to the walker's spawn (to its centre line) can be its crossing
ALIGN_DEG = 35.0      # ... when its across direction is within this of the walk line
LANDING_IN_M = 0.8    # the walker waits this far beyond the crosswalk's near end: on the landing, off the road
LANDING_OUT_M = 1.0   # and walks to this far beyond its far end


def _same(a, b, eps=0.01):
    return abs(a[0] - b[0]) < eps and abs(a[1] - b[1]) < eps


def rings(points):
    """carla.Map.get_crosswalks()' flat point list ([(x, y, z)] or carla.Locations) -> [[(x, y, z)]] outlines."""
    out, cur = [], []
    for p in points:
        p = (p.x, p.y, p.z) if hasattr(p, "x") else tuple(p)
        if len(cur) > 2 and _same(p, cur[0]):
            out.append(cur)
            cur = []
        else:
            cur.append(p)
    if len(cur) > 2:
        out.append(cur)
    return out


def rect(ring):
    """{"c": (x, y, z), "u": (ux, uy) across the road, "half": half its length across, "depth": along the road} of
    a crosswalk outline: across is the direction of its longest edge (layout77 keeps the longest edge across, as
    CARLA lays the bars along it), its extent the outline's projection on it."""
    best, u = -1.0, (1.0, 0.0)
    n = len(ring)
    for i in range(n):
        a, b = ring[i], ring[(i + 1) % n]
        d = math.hypot(b[0] - a[0], b[1] - a[1])
        if d > best:
            best, u = d, ((b[0] - a[0]) / d, (b[1] - a[1]) / d) if d > 0 else (1.0, 0.0)
    nx, ny = -u[1], u[0]
    along = [p[0] * u[0] + p[1] * u[1] for p in ring]
    side = [p[0] * nx + p[1] * ny for p in ring]
    a0, a1, s0, s1 = min(along), max(along), min(side), max(side)
    am, sm = (a0 + a1) / 2, (s0 + s1) / 2
    z = sum(p[2] for p in ring) / n
    return {"c": (am * u[0] + sm * nx, am * u[1] + sm * ny, z), "u": u, "half": (a1 - a0) / 2, "depth": s1 - s0}


def match(rects, start, end, reach=SNAP_M, align=ALIGN_DEG):
    """(rect, +1/-1: the walk goes along +u / -u, distance) of the crosswalk a walk from start to end (x, y) crosses
    on, or None."""
    wx, wy = end[0] - start[0], end[1] - start[1]
    wl = math.hypot(wx, wy)
    if wl < 0.5:
        return None
    wx, wy = wx / wl, wy / wl
    cos_min = math.cos(math.radians(align))
    best = None
    for r in rects:
        ux, uy = r["u"]
        dot = wx * ux + wy * uy
        if abs(dot) < cos_min:
            continue
        sgn = 1 if dot > 0 else -1
        cx, cy = r["c"][0], r["c"][1]
        a = (start[0] - cx) * ux + (start[1] - cy) * uy             # along the crossing from its centre
        b = (start[0] - cx) * -uy + (start[1] - cy) * ux            # along the road
        over = max(0.0, abs(a) - r["half"] - LANDING_IN_M - 1.0)    # beyond the near landing
        d = math.hypot(over, max(0.0, abs(b) - r["depth"] / 2))
        if a * sgn > r["half"]:          # the spawn is past the far end: this walk does not cross it
            continue
        # and the walk's first point lies at its far end: a crossing, not a long walk past it (along a street,
        # over the mouth of a side street whose zebra runs the same way)
        ae = (end[0] - cx) * ux + (end[1] - cy) * uy
        be = (end[0] - cx) * -uy + (end[1] - cy) * ux
        de = math.hypot(max(0.0, ae * sgn - r["half"] - LANDING_OUT_M - 1.0), max(0.0, abs(be) - r["depth"] / 2))
        if ae * sgn < r["half"] - 1.0 or de > reach:
            continue
        if d <= reach and (best is None or d < best[2]):
            best = (r, sgn, d)
    return best


def line(r, sgn, landing_in=LANDING_IN_M, landing_out=LANDING_OUT_M):
    """(wait (x, y, z), finish (x, y, z), yaw deg) of a crossing on crosswalk r walked along sgn * u: the waiting
    spot on the near landing, the first path point on the far landing, the heading across."""
    (cx, cy, cz), (ux, uy), h = r["c"], r["u"], r["half"]
    ux, uy = ux * sgn, uy * sgn
    wait = (cx - ux * (h + landing_in), cy - uy * (h + landing_in), cz)
    finish = (cx + ux * (h + landing_out), cy + uy * (h + landing_out), cz)
    return wait, finish, math.degrees(math.atan2(uy, ux))


def snap(crosswalk_points, start, path, mode="auto", reach=SNAP_M, log=print, who="pedestrian"):
    """(spawn (x, y, z) or None, yaw or None, path [(x, y)]) of a crosser: on the matching placed crosswalk (spawn
    on its near landing, the path's first point on its far landing, the rest kept), else the raw points. mode: auto,
    true (warns when none matches) or false."""
    if mode is False or mode in ("false", "off", "no") or not path:
        return None, None, path
    rects = [rect(rg) for rg in rings(crosswalk_points)]
    m = match(rects, start, path[0], reach=reach)
    if m is None:
        if mode is True or mode in ("true", "on", "yes", "required"):
            log(f"{who}: crossing: no placed crosswalk within {reach:.0f} m along its walk line "
                f"({len(rects)} on the map); walking the raw points")
        return None, None, path
    r, sgn, d = m
    wait, finish, yaw = line(r, sgn)
    log(f"{who}: crossing: on the placed crosswalk at {r['c'][0]:.1f},{r['c'][1]:.1f} "
        f"({2 * r['half']:.1f} m across, {r['depth']:.1f} m deep; spawn moved "
        f"{math.hypot(wait[0] - start[0], wait[1] - start[1]):.1f} m to its near landing)")
    return wait, yaw, [(finish[0], finish[1])] + [tuple(p) for p in path[1:]]
