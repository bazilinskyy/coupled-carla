"""Do ships that send each other their tracks (coupledcarla/shipintent.py) manoeuvre better? The ship model and the
give-way rules on model waterways, no CARLA.

    python tools/ship_intent.py run --out DIR [--trials 300] [--jobs 12]
    python tools/ship_intent.py report DIR          # intent.csv, intent.json and the figure ship_intent (.png, .pdf)

Each trial draws a waterway with two bends of 15 to 60 degrees, two ships that meet on it, each on her own starboard
side, and in half of the trials a ferry that crosses it; hulls, speeds and the place where they meet are random. The same
trials are sailed under every condition:

  none      nobody gives way, nobody sends: what would have happened, by which a manoeuvre is judged
  rules     the collision rules alone: ships see each other's course and speed (colregs.py)
  share25, share50, share    a quarter, half or all of the ships also send their tracks
  agree     all send them, and a ship without room asks the other to act too

Per trial and condition: the least water between two hulls, contacts, manoeuvres (ship_gives_way in the
log: each new course or engine order), needless ones (in a trial in which nobody would have come within the wanted
distance), and how much later the ships arrive. Confidence intervals resample the trials.

ASSUMED: the waterways, the traffic on them and the wanted distance (CPA_M); the land beside the channel is left out, so
a ship may leave it. These are not the waterways of a place.
"""
import argparse
import csv
import json
import math
import random
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from types import SimpleNamespace as NS

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

CONDITIONS = {"none": None, "rules": (None, 0.0), "share25": ("share", 0.25), "share50": ("share", 0.5),
              "share": ("share", 1.0), "agree": ("agree", 1.0)}
CPA_M = 150.0                 # wanted between the ships' middles, or half their lengths and breadths when that is more
BENDS_DEG = (15.0, 60.0)
LEG_M = (900.0, 1800.0)
APART_M = (90.0, 170.0)       # each lane from the middle of the channel
SPEED_KN = (7.0, 12.0)
HULLS = ("feeder", "barge", "tug", "kcs")
FERRY_KN = 9.0
SECONDS, DT = 1500.0, 0.5


def waterway(rng):
    """The channel's middle line: four points [(north, east), ...] with two bends."""
    a, p, out = rng.uniform(0, 2 * math.pi), (0.0, 0.0), [(0.0, 0.0)]
    for k in range(3):
        if k:
            a += math.radians(rng.uniform(*BENDS_DEG)) * rng.choice((-1, 1))
        d = rng.uniform(*LEG_M) * (1.0 if k == 1 else 1.6)
        p = (p[0] + d * math.cos(a), p[1] + d * math.sin(a))
        out.append(p)
    return out


def beside(line, off):
    """The line moved off metres to starboard, its corners where the moved legs meet."""
    dirs = [math.atan2(b[1] - a[1], b[0] - a[0]) for a, b in zip(line, line[1:])]
    out = []
    for k, (n, e) in enumerate(line):
        before, after = dirs[max(0, k - 1)], dirs[min(k, len(dirs) - 1)]
        mid, half = (before + after) / 2, (after - before) / 2
        if abs(half) > math.pi / 2:                      # the short way round
            mid, half = mid + math.pi, abs(half) - math.pi
        r = off / math.cos(half)
        out.append((n - r * math.sin(mid), e + r * math.cos(mid)))
    return out


def cut(route, start_m):
    """The route from start_m metres on."""
    from coupledcarla.shiproute import Track
    t = Track(route)
    n, e, _ = t.pose(start_m)
    return [(n, e), *t.ahead(start_m)]


def traffic(seed):
    """The ships of a trial: [(name, hull's name, speed kn, route)]."""
    from coupledcarla.shiproute import Track
    rng = random.Random(seed)
    line, off = waterway(rng), rng.uniform(*APART_M)
    ways = [beside(line, off), beside(line[::-1], off)]
    speeds = [rng.uniform(*SPEED_KN) for _ in ways]
    long = min(Track(w).length for w in ways)
    # they meet somewhere in the middle half of the channel: both start so that they are abreast there at the same time
    at, t = rng.uniform(0.3, 0.7) * long, rng.uniform(260.0, 420.0)
    ships = []
    for k, (way, kn, m) in enumerate(zip(ways, speeds, (at, long - at))):
        ships.append((f"{'in' if k else 'out'}{seed}", rng.choice(HULLS), kn, cut(way, max(0.0, m - kn * 0.5144 * t))))
    if rng.random() < 0.5:                               # a ferry over the channel, there at about the same time
        n, e, psi = Track(line).pose(min(0.9 * long, max(0.1 * long, at + rng.uniform(-400.0, 400.0))))
        side, half = rng.choice((-1, 1)), 0.5144 * FERRY_KN * (t + rng.uniform(-60.0, 60.0))
        a = psi + side * math.pi / 2
        ships.append((f"ferry{seed}", "tug", FERRY_KN, [(n - half * math.cos(a), e - half * math.sin(a)),
                                                        (n + 1200 * math.cos(a), e + 1200 * math.sin(a))]))
    return ships


def sail(seed, condition):
    from coupledcarla import colregs, shipintent, shipmodel as sm, shippilot, shiproute
    rules = CONDITIONS[condition]
    sp = shipintent.settings({"strategy": rules[0], "share": rules[1]}) if rules and rules[0] else None
    ships, count, short, asked = [], 0, 0, 0
    for name, hull, kn, route in traffic(seed):
        h = sm.preset(hull)
        s = NS(name=name, hull=h, ship=sm.Ship.at_speed(h, kn, x=route[0][0], y=route[0][1], psi=math.atan2(
            route[1][1] - route[0][1], route[1][0] - route[0][0])), done=None, kn=kn, ring=shippilot.outline(h))
        s.voyage = shiproute.Voyage(name, h, route, kn, colregs=colregs.settings({"cpa_m": CPA_M}) if rules else None)
        s.voyage.intent_s = 60.0 * sp["minutes"] if shipintent.equipped(name, sp) else None
        ships.append(s)
    told, gap, middle = {}, math.inf, math.inf

    def around(me):
        out = []
        for o in ships:
            if o is me or o.done is not None:
                continue
            hears = me.voyage.intent_s is not None and o.voyage.intent_s is not None
            if hears and told.get(o.name, (None,))[0] != int(o.ship.t):
                told[o.name] = int(o.ship.t), o.voyage.sent(o.ship)
            out.append(shiproute.seen(o, told[o.name][1], sp["strategy"] == "agree" and o.voyage.way.short)
                       if hears else shiproute.seen(o))
        return out
    for i in range(int(SECONDS / DT)):
        for s in ships:
            if s.done is None:
                s.voyage.step(i * DT, s.ship, lambda s=s: around(s))
                s.ship.autopilot = s.voyage.pilot
                count += sum(n == "ship_gives_way" for n, _ in s.voyage.events)
                short += sum(n == "ship_no_room" for n, _ in s.voyage.events)
                asked += sum(n == "ship_agrees" for n, _ in s.voyage.events)
                s.voyage.events = []
                if s.voyage.arrived:
                    s.done = i * DT
        live = [s for s in ships if s.done is None]
        for s in live:
            s.ship.step(DT)
        if i % 4 == 0:
            for k, a in enumerate(live):
                for b in live[k + 1:]:
                    d = math.hypot(a.ship.x - b.ship.x, a.ship.y - b.ship.y)
                    middle = min(middle, d - max(0.0, max(CPA_M, (a.hull.lpp + a.hull.beam + b.hull.lpp + b.hull.beam) / 2)))
                    if d < (a.hull.lpp + b.hull.lpp) / 2 + 300.0:
                        gap = min(gap, shippilot.gap(*(shippilot.placed(s.ring, *sm.to_carla(s.ship.x, s.ship.y, s.ship.psi))
                                                       for s in (a, b))))
        if len(live) < 2:
            break
    late = []
    for s in ships:                                      # how far each still has to sail, as time at her speed
        left = 0.0 if s.done is not None else s.voyage.track.length - s.voyage.track.m
        late.append((s.done if s.done is not None else (i + 1) * DT) + left / (s.kn * 0.5144))
    return {"seed": seed, "condition": condition, "ships": len(ships), "gap_m": None if gap == math.inf else round(gap, 1),
            "spare_m": round(middle, 1), "contact": int(gap <= 0.0), "manoeuvres": count, "no_room": short,
            "asked": asked, "time_s": round(sum(late) / len(late), 1)}


def one(seed):
    return [sail(seed, c) for c in CONDITIONS]


def cmd_run(a):
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    rows = []
    with ProcessPoolExecutor(a.jobs) as pool:
        for k, r in enumerate(pool.map(one, range(a.first, a.first + a.trials)), 1):
            rows += r
            if k % 25 == 0:
                print(f"{k}/{a.trials}", flush=True)
    (out / "trials.json").write_text(json.dumps(rows))
    return cmd_report(a)


def summarise(rows, n=2000):
    """Per condition the means with 95 % intervals over resampled trials."""
    by = {}
    for r in rows:
        by.setdefault(r["seed"], {})[r["condition"]] = r
    trials = [t for _, t in sorted(by.items())]
    clear = [t for t in trials if t["none"]["spare_m"] >= 0.0]
    near = [t for t in trials if t["none"]["spare_m"] < 0.0]
    risky = [t for t in trials if t["none"]["contact"]]

    def mean(ts, c, f):
        return sum(f(t[c], t) for t in ts) / len(ts) if ts else None

    def ci(ts, c, f):
        rng, m = random.Random(1), mean(ts, c, f)
        if not ts:
            return None
        v = [f(t[c], t) for t in ts]
        s = sorted(sum(rng.choices(v, k=len(v))) / len(v) for _ in range(n))
        return [round(m, 4), round(s[int(0.025 * n)], 4), round(s[int(0.975 * n) - 1], 4)]
    out = {"trials": len(trials), "clear without rules": len(clear), "too near without rules": len(near),
           "contact without rules": len(risky)}
    for c in CONDITIONS:
        out[c] = {"contacts": ci(trials, c, lambda r, t: r["contact"]),
                  "kept the wanted distance": ci(near, c, lambda r, t: float(r["spare_m"] >= -0.05 * CPA_M)),
                  "manoeuvres": ci(trials, c, lambda r, t: r["manoeuvres"]),
                  "trials with a needless manoeuvre": ci(clear, c, lambda r, t: float(r["manoeuvres"] > 0)),
                  "needless manoeuvres": ci(clear, c, lambda r, t: r["manoeuvres"]),
                  "no room": ci(trials, c, lambda r, t: float(r["no_room"] > 0)),
                  "delay_s": ci(trials, c, lambda r, t: r["time_s"] - t["none"]["time_s"])}
    return out


def cmd_report(a):
    out = Path(a.out)
    rows = json.loads((out / "trials.json").read_text())
    with open(out / "intent.csv", "w", newline="") as f:
        w = csv.DictWriter(f, list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    res = summarise(rows)
    (out / "intent.json").write_text(json.dumps(res, indent=1))
    print("Ships that meet on a model waterway:", {k: v for k, v in res.items() if k not in CONDITIONS})
    names = list(res["rules"])
    print("| Condition | " + " | ".join(names) + " |\n|" + "---|" * (len(names) + 1))
    for c in CONDITIONS:
        print(f"| {c} | " + " | ".join("-" if v is None else f"{v[0]:.3g} [{v[1]:.3g}, {v[2]:.3g}]" for v in res[c].values())
              + " |")
    figure(out, res)
    return 0


NAMES = {"rules": "Rules only", "share25": "25% send tracks", "share50": "50% send tracks", "share": "All send tracks",
         "agree": "All, and help when asked"}


def figure(out, res):
    import dotpanels

    def column(key, f):
        return [res[c][key] and [f * v for v in res[c][key]] for c in NAMES]
    dotpanels.save(out, "ship_intent", list(NAMES.values()), [
        ("Needless manoeuvre (% of meetings)", True, column("trials with a needless manoeuvre", 100)),
        ("Kept the wanted distance (%)", True, column("kept the wanted distance", 100)),
        ("Delay per ship (s)", True, column("delay_s", 1))])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(required=True)
    r = sub.add_parser("run")
    r.add_argument("--out", required=True)
    r.add_argument("--trials", type=int, default=300)
    r.add_argument("--first", type=int, default=1001, help="the first waterway's number (1-1000 were used to set "
                                                          "shipintent.py's constants)")
    r.add_argument("--jobs", type=int, default=4)
    r.set_defaults(func=cmd_run)
    p = sub.add_parser("report")
    p.add_argument("out")
    p.set_defaults(func=cmd_report)
    a = ap.parse_args()
    return a.func(a)


if __name__ == "__main__":
    sys.exit(main())
