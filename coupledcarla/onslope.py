"""Flat things on a road (grime, oil, patches, cracks, puddles, leaves, arrows, stop lines) lie on its slope.

streetlook.py and streetlife.py give them a place, a height and a turn, but no tilt: on New York's street climbing 2 % one
end of a 5 m strip of gutter grime stood 4 cm up from the road like a plank and the other lay 6 cm in it (2026-12-26).
Scenery gives them the slope of the road's OpenDRIVE at load, so built maps need no new build.
"""
import functools
import math

KINDS = {"wear", "puddle", "leaves", "marking"}     # (the red and stone strips, kind surface, have their road's slope)
GRADE_MIN = 0.002       # a street flatter than this: 0.5 cm at the end of a 5 m strip
STEP_M = 2.0            # the roads are looked at this often
NEAR_Z_M = 0.6          # a thing further than this from a road's height lies on another one, a bridge or beside it
GRADE_MAX = 0.25        # steeper: a fault in the map's heights


@functools.lru_cache(maxsize=2)
def _columns(path, mtime_ns):
    """Every STEP_M of the map's sloping roads: (x, y, dir x, dir y, t from, t to, z, grade), OpenDRIVE x, y."""
    import numpy as np
    from pathlib import Path
    from .odroutline import _eval_records, parse
    cols = []
    for r in parse(Path(path).read_text(encoding="utf-8"))[0]:
        for s0, s1, sides in r.sections:
            for s in np.arange(s0, s1 + STEP_M / 2, STEP_M):
                s = float(min(s, s1 - 1e-3, r.length))
                a, b = max(0.0, s - STEP_M / 2), min(r.length, s + STEP_M / 2)
                grade = (r.z(b) - r.z(a)) / (b - a) if b - a > 0.1 else 0.0
                if not GRADE_MIN <= abs(grade) <= GRADE_MAX:
                    continue
                off = _eval_records(r.offsets, s)
                wide = {sign: sum(max(0.0, _eval_records(w, s - s0)) for _, _, w in lanes) for sign, lanes in sides.items()}
                x, y, h = r.ref(s)
                cols.append((x, y, math.cos(h), math.sin(h), off - wide.get(-1, 0.0), off + wide.get(1, 0.0), r.z(s), grade))
    return np.array(cols).reshape(-1, 8)


def lay(items, xodr, dims=None):
    """Tilts scenery.json items (CARLA x, y; changed in place) of KINDS that have no tilt to the slope of the road of
    the OpenDRIVE file xodr they lie on. dims: a mesh index -> its box (crowdpeds.mesh_dims' "off"), for one whose own
    zero is not its middle. Returns how many."""
    import numpy as np
    from pathlib import Path
    from shapely import STRtree, points
    flat = [it for it in items if it is not None and len(it) > 6 and it[6] in KINDS and not (len(it) > 7 and any(it[7]))]
    if not flat:
        return 0
    c = _columns(str(xodr), Path(xodr).stat().st_mtime_ns)
    if not len(c):
        return 0
    mid = c[:, 0] - c[:, 3] * (c[:, 4] + c[:, 5]) / 2, c[:, 1] + c[:, 2] * (c[:, 4] + c[:, 5]) / 2
    at = np.array([it[1:4] for it in flat], dtype=float)
    reach = float((c[:, 5] - c[:, 4]).max()) / 2 + STEP_M
    k, j = STRtree(points(*mid)).query(points(at[:, 0], -at[:, 1]), predicate="dwithin", distance=reach)
    ds = (at[k, 0] - c[j, 0]) * c[j, 2] + (-at[k, 1] - c[j, 1]) * c[j, 3]
    dt = -(at[k, 0] - c[j, 0]) * c[j, 3] + (-at[k, 1] - c[j, 1]) * c[j, 2]
    dz = np.abs(at[k, 2] - c[j, 6] - ds * c[j, 7])
    on = (np.abs(ds) <= STEP_M * 0.75) & (dt >= c[j, 4] - 0.3) & (dt <= c[j, 5] + 0.3) & (dz <= NEAR_Z_M)
    best = {}
    for a, b, far in zip(k[on].tolist(), j[on].tolist(), (dz + np.abs(ds) / 100)[on].tolist()):
        if a not in best or far < best[a][0]:
            best[a] = (far, b)
    for a, (_, b) in best.items():
        it = flat[a]
        zx, zy, yaw = c[b, 7] * c[b, 2], -c[b, 7] * c[b, 3], math.radians(it[4])
        fwd, right = zx * math.cos(yaw) + zy * math.sin(yaw), zy * math.cos(yaw) - zx * math.sin(yaw)
        tilt = [round(math.degrees(math.atan(fwd)), 2), round(-math.degrees(math.atan(right)), 2)]
        off = (dims(it[0]) or {}).get("off") if dims else None
        if off:         # its middle stays at its height
            it[3] = round(it[3] - (off[0] * fwd + off[1] * right) * it[5], 3)
        it[7:8] = [tilt]
    return len(best)
