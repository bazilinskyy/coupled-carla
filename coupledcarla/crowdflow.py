"""How fast a crossing crowd walks at each density, against the relation it is meant to follow.

A crowd on a busy or scramble crossing (scramble.py) slows each walker by Weidmann (1993)'s speed-density relation.
What the crowd then DOES is something else: walkers also step aside for each other, wait behind a knot, hurry at the
end of the walk. Until now that was measured by hand, once (README "Busy and scramble crossings": 0.82-0.88 m/s where
the relation gives about 1.1). This module measures it the same way every time, so that a change to the crowd can be
judged by a number:

  sample      every `every_s` a walker that is crossing now and was crossing `window_s` ago gives one sample: its
              speed over that window (path length / time), its own free walking speed, and the density around it.
  density     the other persons per m2 in a circle of `radius` m around the walker. The walker itself is not
              counted: around a person of a crowd standing at random, the others are as dense as the crowd is, so
              this is what a fixed measuring area would give, and counting the walker would add 0.14 per m2 to every
              sample. "strangers" also leaves out the walker's own group: that is the number the model itself slows
              a walker by (CrossingModel.density).
  reference   a walker's free speed times the relation's share at the sample's density: Weidmann's curve by default,
              or a table of measured (density, speed) points (`reference_table`), e.g. from a published experiment.
  pace ratio  speed / reference: 1.0 is walking as the relation says, 0.8 a fifth slower. Given per density band and
              over all samples of walkers that are not hurrying.
  hurrying    a walker the model has told to go faster than 1.25 times its own pace at some point of this crossing
              (the walk is ending, or the cars have green: scramble.Ped.ran). Its samples from then on are left out
              of the pace ratio, as it aims above its free speed on purpose, and are counted: their share says how
              much of the crowd cannot get across in the walk at its own pace. A trial's logs do not hold this, so
              there every sample counts as not hurrying.
  stopped     the share of samples slower than `STOPPED_MPS`: walkers standing on the road.

Two sources of tracks: the model run on its own (`run_kinematic`, a four-way junction, no simulator: positions move
exactly as commanded, so this is what the model intends), and a trial's logs (`from_trial`: frames.csv and
walker_states.csv, what the simulator's walkers really did, with physics and other road users).

Limits. Weidmann's curve sums up measurements of mostly one-way flow on level ground; a crossing is two or four
flows through each other, where measured speeds at the same density are lower. So a pace ratio a little under 1 is
expected, and the curve is a ceiling more than a target; a measured two-way table is the better reference where one
is at hand. The circle's density is local and noisy at a crowd's edge. A trial's logs do not hold a walker's free
speed: `from_trial` takes the given one for all.
"""
import csv
import math
import random
import statistics
from pathlib import Path

RADIUS_M = 1.5               # the circle a sample's density is counted in (scramble.DENSITY_R_M: the model's own)
WINDOW_S = 1.0               # a sample's speed is the path walked over this long
EVERY_S = 0.25               # one sample per walker this often
STOPPED_MPS = 0.2            # slower than this over the window: standing (walkerspace.STUCK_MPS)
BANDS = (0.0, 0.25, 0.5, 0.75, 1.0, 1.5, 2.0, 3.0, 5.4)     # persons per m2; 5.4 is Weidmann's jam density
MIN_SAMPLES = 30             # a band with fewer samples is listed but not judged
FIELDS = ("t", "walker", "x", "y", "free_mps", "speed_mps", "density", "strangers", "hurried", "crowd")


def weidmann(density):
    """The share of the free walking speed at a density (persons per m2): scramble.weidmann, the model's own curve."""
    from . import scramble
    return scramble.weidmann(density)


def reference_table(points):
    """A measured speed-density relation as a function density -> share of free speed, from [(density, share)]
    points (linear between them, flat outside). For a table of speeds in m/s divide by its free speed first."""
    pts = sorted((float(d), float(s)) for d, s in points)
    if len(pts) < 2:
        raise ValueError("a reference table needs at least two (density, share) points")

    def share(density):
        if density <= pts[0][0]:
            return pts[0][1]
        for (d0, s0), (d1, s1) in zip(pts, pts[1:]):
            if density <= d1:
                return s0 + (s1 - s0) * (density - d0) / (d1 - d0) if d1 > d0 else s1
        return pts[-1][1]
    return share


def read_reference(path):
    """A reference table from a csv file with the columns density (persons per m2) and share (of the free speed),
    or density and speed_mps (then the share is speed over the speed at the lowest density)."""
    with open(path, newline="") as f:
        rows = [r for r in csv.DictReader(line for line in f if not line.startswith("#"))]
    if not rows or "density" not in rows[0]:
        raise ValueError(f"{path}: needs a column 'density' and one of 'share', 'speed_mps'")
    if "share" in rows[0]:
        return reference_table((r["density"], r["share"]) for r in rows)
    if "speed_mps" not in rows[0]:
        raise ValueError(f"{path}: needs a column 'share' or 'speed_mps'")
    pts = sorted((float(r["density"]), float(r["speed_mps"])) for r in rows)
    free = pts[0][1]
    if free <= 0:
        raise ValueError(f"{path}: the speed at the lowest density must be above 0")
    return reference_table((d, v / free) for d, v in pts)


class _Cells:
    """Points in square cells of the radius' size, so that a circle's count looks at nine cells, not at everyone."""

    def __init__(self, pts, size):
        self.size, self.cells = size, {}
        for key, (x, y) in pts.items():
            self.cells.setdefault((math.floor(x / size), math.floor(y / size)), []).append((x, y, key))

    def near(self, x, y):
        cx, cy = math.floor(x / self.size), math.floor(y / self.size)
        for i in (cx - 1, cx, cx + 1):
            for j in (cy - 1, cy, cy + 1):
                yield from self.cells.get((i, j), ())


def densities(pts, groups=None, radius=RADIUS_M):
    """{walker: (density, strangers)} for the positions {walker: (x, y)} of one moment: the other persons per m2 in
    the circle around each walker, and those of them outside its own group (groups: {walker: group id}; a walker
    without one is alone)."""
    groups = groups or {}
    cells, area, r2 = _Cells(pts, radius), math.pi * radius * radius, radius * radius
    out = {}
    for key, (x, y) in pts.items():
        g = groups.get(key)
        n = strangers = 0
        for qx, qy, other in cells.near(x, y):
            if other == key or (qx - x) ** 2 + (qy - y) ** 2 > r2:
                continue
            n += 1
            if g is None or groups.get(other) != g:
                strangers += 1
        out[key] = (n / area, strangers / area)
    return out


def samples(frames, free, groups=None, hurried=None, crowd="", radius=RADIUS_M, window_s=WINDOW_S,
            every_s=EVERY_S):
    """The samples of a run. frames: [(t, {walker: (x, y, crossing)})] in time order, every walker that stands or
    walks near the crossing in it (those not crossing count for the density only). free: {walker: free speed, m/s} or
    one speed for all. hurried: {walker: [(t0, t1)]} when a walker ran on purpose, or a function (walker, t)."""
    if not frames:
        return []
    if not callable(hurried):
        spans = hurried or {}

        def hurried(w, t, spans=spans):
            return any(a <= t <= b for a, b in spans.get(w, ()))
    v0 = free if callable(free) else (lambda w: free[w]) if isinstance(free, dict) else (lambda w: float(free))
    out, next_t, back = [], frames[0][0] + window_s, 0
    for k, (t, now) in enumerate(frames):
        if t + 1e-9 < next_t:
            continue
        while next_t <= t + 1e-9:                                  # on a fixed clock: frame times do not shift it
            next_t += every_s
        while back + 1 < k and frames[back + 1][0] <= t - window_s + 1e-9:
            back += 1
        t0 = frames[back][0]
        if not (0.5 * window_s <= t - t0 <= 1.5 * window_s):       # a hole in the log: no speed across it
            continue
        dens = None
        for w, (x, y, crossing) in now.items():
            if not crossing:
                continue
            path, ok, last = 0.0, True, None
            for j in range(back, k + 1):                           # the path walked, not the straight line
                p = frames[j][1].get(w)
                if p is None or not p[2]:
                    ok = False
                    break
                if last is not None:
                    path += math.hypot(p[0] - last[0], p[1] - last[1])
                last = p
            if not ok:
                continue
            if dens is None:
                dens = densities({q: p[:2] for q, p in now.items()}, groups, radius)
            d, s = dens[w]
            out.append({"t": round(t, 2), "walker": w, "x": round(x, 2), "y": round(y, 2),
                        "free_mps": round(v0(w), 3), "speed_mps": round(path / (t - t0), 3),
                        "density": round(d, 3), "strangers": round(s, 3), "hurried": bool(hurried(w, t)),
                        "crowd": crowd})
    return out


def _mean_ci(part, value):
    """The mean of value(row) over the samples, and the half-width of its 95 % interval taken over WALKERS (the
    samples of one walker follow each other and are not independent; the walkers' own means are the units)."""
    vals = [value(r) for r in part]
    m = sum(vals) / len(vals)
    per = {}
    for r, v in zip(part, vals):
        per.setdefault((r["crowd"], r["walker"]), []).append(v)
    means = [sum(v) / len(v) for v in per.values()]
    if len(means) < 2:
        return m, None
    return m, 1.96 * statistics.stdev(means) / math.sqrt(len(means))


def summary(rows, reference=None, bands=BANDS, min_samples=MIN_SAMPLES, stopped_mps=STOPPED_MPS):
    """What the samples say: per density band and over all, for walkers that do not hurry."""
    reference = reference or weidmann
    calm = [r for r in rows if not r["hurried"]]

    def one(part):
        if not part:
            return None
        judged = [r for r in part if reference(r["density"]) > 0.05]      # at the jam density there is no pace
        share = [r["speed_mps"] / r["free_mps"] for r in part]
        m, ci = _mean_ci(judged, lambda r: r["speed_mps"] / (r["free_mps"] * reference(r["density"]))) \
            if judged else (None, None)
        dens = sum(r["density"] for r in part) / len(part)
        return {"samples": len(part), "walkers": len({(r["crowd"], r["walker"]) for r in part}),
                "density": round(dens, 3),
                "speed_mps": round(statistics.median(r["speed_mps"] for r in part), 3),
                "share_of_free": round(statistics.median(share), 3),
                "reference_share": round(reference(dens), 3),
                "pace_ratio": None if m is None else round(m, 3),
                "pace_ratio_ci": None if ci is None else round(ci, 3),
                "stopped": round(sum(1 for r in part if r["speed_mps"] < stopped_mps) / len(part), 4),
                "flow_per_m_s": round(dens * sum(r["speed_mps"] for r in part) / len(part), 3)}

    table = []
    for lo, hi in zip(bands, bands[1:]):
        part = [r for r in calm if lo <= r["density"] < hi]
        row = one(part) or {"samples": 0}
        row.update({"from": lo, "to": hi, "judged": len(part) >= min_samples})
        table.append(row)
    fast = [r for r in rows if r["hurried"]]
    return {"samples": len(rows), "hurried": len(fast),
            "hurried_share": round(len(fast) / len(rows), 4) if rows else None,
            "hurried_share_of_free": round(statistics.median(r["speed_mps"] / r["free_mps"] for r in fast), 3)
            if fast else None,
            "all": one(calm), "bands": table, "radius_m": RADIUS_M, "stopped_under_mps": stopped_mps}


def text(s, title="crossing crowd"):
    """The summary as a table a person reads."""
    out = [f"{title}: {s['samples']} samples"]
    if s["hurried"]:
        out.append(f"hurrying: {100 * s['hurried_share']:.0f} % of the samples are of walkers told to hurry (left out "
                   f"below); they walk at {s['hurried_share_of_free']:.2f} of their own free speed (median)")
    a = s["all"]
    if not a:
        return out[0] + "\nno samples of walkers crossing at their own pace"
    out.append("persons/m2    samples walkers  speed m/s  share of free  relation  pace ratio  standing")
    for b in s["bands"]:
        if not b["samples"]:
            continue
        ratio = "      -" if b["pace_ratio"] is None else f"{b['pace_ratio']:7.2f}"
        out.append(f"{b['from']:4.2f}-{b['to']:4.2f}  {b['samples']:8d} {b['walkers']:7d}  {b['speed_mps']:9.2f}  "
                   f"{b['share_of_free']:13.2f}  {b['reference_share']:8.2f}  {ratio}     {100 * b['stopped']:5.1f} %"
                   + ("" if b["judged"] else "  (few samples)"))
    ci = "" if a["pace_ratio_ci"] is None else f" +-{a['pace_ratio_ci']:.3f}"
    out.append(f"all: pace ratio {a['pace_ratio']:.2f}{ci} (1.00 = as the relation says), median speed "
               f"{a['speed_mps']:.2f} m/s at {a['density']:.2f} persons/m2 on average, standing "
               f"{100 * a['stopped']:.1f} % of the samples")
    return "\n".join(out)


# --- the model on its own --------------------------------------------------------------------------------------------

TIMING = {"lead_s": 2.0, "walk_s": 35.0, "flash_s": 7.0, "clear_s": 3.0, "cycle_s": 120.0}


def _junction(half_m, start=8.0, end=60.0, step=2.5):
    """A four-way junction at (0, 0): each road's two kerbs half_m either side (as tests/test_scramble.py's)."""
    from .crowdpeds import Segment
    roads = []
    for sid, heading in (("E", 0), ("N", 90), ("W", 180), ("S", 270)):
        hx, hy = math.cos(math.radians(heading)), math.sin(math.radians(heading))
        nx, ny = -hy, hx
        n = int((end - start) / step) + 1
        a = [(hx * (start + i * step) + nx * half_m, hy * (start + i * step) + ny * half_m) for i in range(n)]
        b = [(hx * (start + i * step) - nx * half_m, hy * (start + i * step) - ny * half_m) for i in range(n)]
        roads.append(Segment(sid, a, b, step, junction=(True, True)))
    return roads


def run_kinematic(walkers=360, seed=2, seconds=250.0, road_m=16.0, kind="scramble", dt=0.12, speed_median=1.3,
                  speed_sd=0.16, keep_left=True, red_from=73.0):
    """The crossing model on a four-way junction without a simulator, as the README's measurement of 2026-12-12:
    walkers move exactly as told. -> (frames for samples(), free speeds, groups, hurried(walker, t), the model)."""
    from . import scramble as S
    site = S.make_site(kind, _junction(road_m / 2.0), (0.0, 0.0), carla=False)
    sc = S.settings({})
    units = S.draw_units(walkers, random.Random(seed), sc, kind,
                         {"speed_median": speed_median, "speed_sd": speed_sd},
                         {"stopped_pct": 3.78, "with_others_pct": 80.0})
    cycle = TIMING["cycle_s"]

    def signal(t):
        c = t % cycle
        return (c >= red_from), (cycle - c if c >= red_from else 0.0)

    model = S.CrossingModel([site], [units], {**sc, **TIMING}, {"jaywalk_share": 0.0}, seed=seed,
                            keep_left=keep_left, log=lambda msg: None)
    pos = {p.i: p.pos for p in model.peds}
    frames, ran, t = [], {}, 0.0
    while t < seconds:
        cmds = model.step(t, dict(pos), lambda s, lg: signal(t), vehicles=lambda: [], hidden=None,
                          viewers=[(-40.0, 0.0, 0.0)], dt=dt)
        for i, c in cmds.items():
            if c[0] == "walk":
                (dx, dy), v = c[1], c[2]
                pos[i] = (pos[i][0] + dx * v * dt, pos[i][1] + dy * v * dt)
            elif c[0] == "teleport":
                pos[i] = (c[1], c[2])
        now = {}
        for p in model.peds:
            if p.state == "gone" or p.i not in pos:
                continue
            crossing = p.state == "cross" and p.kerb_t is not None
            now[p.i] = (pos[p.i][0], pos[p.i][1], crossing)
            if crossing and p.ran:
                ran.setdefault(p.i, set()).add(round(t, 2))
        frames.append((round(t, 4), now))
        t += dt
    free = {p.i: p.v0 for p in model.peds}
    groups = {p.i: (p.lead.i if p.lead is not None else p.i) for p in model.peds
              if p.lead is not None or model.members.get(p.i)}
    return frames, free, groups, (lambda w, t: round(t, 2) in ran.get(w, ())), model


# --- a trial's logs ---------------------------------------------------------------------------------------------------

WALKER_KINDS = ("pedestrian", "walker")


def from_trial(trial, every_s=EVERY_S):
    """frames for samples() from a trial folder: every logged walker's position (frames.csv, thinned to every_s / 2)
    and whether the crossing crowd had it crossing then (walker_states.csv, written once a second: a walker crosses
    from a "cross" line until its next line says otherwise). Walkers of the kerb crowd count for the density."""
    trial = Path(trial)
    states = {}
    with open(trial / "walker_states.csv", newline="") as f:
        for r in csv.DictReader(f, delimiter=";"):
            states.setdefault(r["actor_id"], []).append((float(r["t"]), r["state"] == "cross"))
    for v in states.values():
        v.sort()

    def crossing(aid, t):
        last = False
        for ts, c in states.get(aid, ()):
            if ts > t + 1e-9:
                break
            last = c if t - ts <= 1.5 else False
        return last

    step, frames, cur, cur_t, last_kept = every_s / 2.0, [], {}, None, -1e9
    with open(trial / "frames.csv", newline="") as f:
        for r in csv.DictReader(f, delimiter=";"):
            if not any(k in (r.get("kind") or "") for k in WALKER_KINDS):
                continue
            t = float(r["timestamp"])
            if cur_t is None or t > cur_t + 1e-9:
                if cur and cur_t - last_kept >= step - 1e-9:
                    frames.append((cur_t, cur))
                    last_kept = cur_t
                cur, cur_t = {}, t
            aid = r["actor_id"]
            cur[aid] = (float(r["pos_x"]), float(r["pos_y"]), crossing(aid, t))
    if cur and cur_t - last_kept >= step - 1e-9:
        frames.append((cur_t, cur))
    return frames


def read_samples(path):
    """The rows write_samples wrote (to judge the same run against another reference without running it again)."""
    num = ("t", "x", "y", "free_mps", "speed_mps", "density", "strangers")
    with open(path, newline="") as f:
        return [{**r, **{k: float(r[k]) for k in num}, "hurried": r["hurried"] == "True"}
                for r in csv.DictReader(f, delimiter=";")]


def write_samples(path, rows):
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=FIELDS, delimiter=";")
        w.writeheader()
        w.writerows(rows)
