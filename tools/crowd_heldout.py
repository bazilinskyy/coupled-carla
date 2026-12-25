"""Does the simulator predict a place whose own dashcam footage it has never seen? CROWD with the place held out.

    python tools/crowd_heldout.py tables [--min-minutes 60] [--out DIR]
    python tools/crowd_heldout.py dashcam experiments/eindhoven_centre.yaml experiments/cities/*.yaml --out DIR
    python tools/crowd_heldout.py report DIR

The crowd and the traffic are set from CROWD's rates (crowdpeds.py, crowdtraffic.py), so comparing them with the same
rates shows nothing. Here a locality's footage is first taken out of every level (its own entry, its country's, its
continent's and the world's rates), the simulator's own rules then set the place from what is left, and the result is
compared with the footage that was taken out.

  tables    every CROWD locality with enough footage: the rates the rules give (crowdtraffic.rates: neighbours within
            25 km, country, continent, world), against the locality's own; beside it the world's rates as a baseline
  dashcam   the twins: SUMO's traffic and the planned walkers around virtual dashcams (cars of the traffic), what they
            see per minute (unique road users within RANGE_M and +-HALF_DEG, crowd_seen.py's cone; no occlusion)
            against the city's own daytime footage. Per city with its footage held out and as normally used.

The place type around the participants' routes (landuse.py) scales the walkers. These experiments give no route, so one
point, the map's centre, sets it for the whole map (x0.5 to x3). The variant held_out_no_place_type leaves it out; it
was added on 2026-12-24 after the first result, to find what weakens it, so it is a diagnosis and not a second test.

Limits: CROWD counts parked vehicles too, SUMO has none, so vehicle counts compare across cities (rank correlation),
not in absolute numbers. YOLO misses distant and hidden people; the cone does not.
"""
import argparse
import copy
import json
import math
import random
import statistics
import sys
import time
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))

RANGE_M, HALF_DEG = 40.0, 60.0
CAMERAS = 12
VARIANTS = ("held_out", "as_used", "held_out_no_place_type")


def _minus(entry, loc):
    """A level's entry without one locality's footage (minutes and rates, all / day / night)."""
    out = dict(entry)
    for part in (None, "day", "night"):
        e, l_ = (entry, loc) if part is None else (entry.get(part), loc.get(part))
        if not e or not l_:
            continue
        m = e["minutes"] - l_["minutes"]
        if m < 1.0:
            m, pm = 0.0, dict(e["per_min"])
        else:
            pm = {k: max(0.0, (e["per_min"][k] * e["minutes"] - l_["per_min"].get(k, 0.0) * l_["minutes"]) / m)
                  for k in e["per_min"]}
        if part is None:
            out.update(minutes=m, per_min=pm)
        else:
            out[part] = {**e, "minutes": m, "per_min": pm}
    return out


def without(t, loc):
    """crowd_traffic.json without a locality, at every level."""
    c = t["countries"][loc["iso3"]]
    out = dict(t)
    out["localities"] = [x for x in t["localities"] if x is not loc]
    out["countries"] = {**t["countries"], loc["iso3"]: _minus(c, loc)}
    out["continents"] = {**t["continents"], c["continent"]: _minus(t["continents"][c["continent"]], loc)}
    out["world"] = _minus(t["world"], loc)
    return out


def without_peds(t, lat, lon, iso3, km=25.0):
    """crowd_pedestrians.json without the localities within km: (table, names taken out)."""
    from coupledcarla import crowdpeds
    gone = [x for x in t["localities"] if x["iso3"] == iso3 and crowdpeds._km(lat, lon, x["lat"], x["lon"]) <= km]
    out = copy.copy(t)
    out["localities"] = [x for x in t["localities"] if x not in gone]
    c = t["countries"][iso3]
    levels = [("countries", iso3, c), ("continents", c["continent"], t["continents"][c["continent"]])]

    def less(e):
        e = dict(e)
        for x in gone:
            h = e.get("hours", 0) - x.get("hours", 0)
            if h < 0.1:
                e["hours"] = 0.0
                return e
            e["persons_per_min"] = max(0.0, (e["persons_per_min"] * e["hours"] - x["persons_per_min"] * x["hours"]) / h)
            e["hours"] = h
        return e
    for group, key, e in levels:
        out[group] = {**out[group], key: less(e)}
    out["world"] = less(t["world"])
    return out, [x["name"] for x in gone]


# --- statistics -----------------------------------------------------------------------------------------------------

def ranks(v):
    order = sorted(range(len(v)), key=lambda i: v[i])
    r, i = [0.0] * len(v), 0
    while i < len(order):
        j = i
        while j + 1 < len(order) and v[order[j + 1]] == v[order[i]]:
            j += 1
        for k in range(i, j + 1):
            r[order[k]] = (i + j) / 2
        i = j + 1
    return r


def pearson(x, y):
    mx, my = sum(x) / len(x), sum(y) / len(y)
    sx, sy = math.sqrt(sum((a - mx) ** 2 for a in x)), math.sqrt(sum((b - my) ** 2 for b in y))
    return sum((a - mx) * (b - my) for a, b in zip(x, y)) / (sx * sy) if sx and sy else None


def spearman(x, y):
    return pearson(ranks(x), ranks(y))


def factor(pred, own):
    """Median factor between prediction and own rate (1 = exact), over the places where both are above 0."""
    v = [abs(math.log(p / o)) for p, o in zip(pred, own) if p > 0 and o > 0]
    return math.exp(statistics.median(v)) if v else None


def boot(pairs, stat, n=1000, seed=1):
    rng, vals = random.Random(seed), []
    if len(pairs) < 5:
        return [float("nan")] * 3
    for _ in range(n):
        s = rng.choices(pairs, k=len(pairs))
        v = stat([p[0] for p in s], [p[1] for p in s])
        if v is not None:
            vals.append(v)
    vals.sort()
    return [round(x, 3) for x in (stat(*map(list, zip(*pairs))), vals[int(0.025 * len(vals))],
                                  vals[int(0.975 * len(vals)) - 1])]


# --- every locality -------------------------------------------------------------------------------------------------

def cmd_tables(a):
    from coupledcarla import crowdtraffic as ct
    t = ct.table()
    pairs = {k: [] for k in ct.CLASSES}
    base = {k: [] for k in ct.CLASSES}
    n = 0
    for loc in t["localities"]:
        if loc["minutes"] < a.min_minutes:
            continue
        n += 1
        h = without(t, loc)
        r, _ = ct.rates(ct.levels(loc["iso3"], loc["lat"], loc["lon"], h))
        for k in ct.CLASSES:
            pairs[k].append((r[k], loc["per_min"][k]))
            base[k].append((h["world"]["per_min"][k], loc["per_min"][k]))
    print(f"CROWD held out: {n} localities with {a.min_minutes:g} minutes of footage or more, each predicted without "
          "its own")
    print("| Tracks per minute | Spearman, predicted / own [95 % interval] | Median factor off, simulator's rules | "
          "Median factor off, world rate for every place |\n|---|---|---|---|")
    res = {"localities": n, "min_minutes": a.min_minutes, "classes": {}}
    for k in ct.CLASSES:
        s, f, fw = boot(pairs[k], spearman), boot(pairs[k], factor), boot(base[k], factor)
        res["classes"][k] = {"spearman": s, "factor": f, "factor_world": fw}
        print(f"| {k} | {s[0]:.2f} [{s[1]:.2f}, {s[2]:.2f}] | {f[0]:.2f} [{f[1]:.2f}, {f[2]:.2f}] | "
              f"{fw[0]:.2f} [{fw[1]:.2f}, {fw[2]:.2f}] |")
    if a.out:
        Path(a.out).mkdir(parents=True, exist_ok=True)
        (Path(a.out) / "heldout_tables.json").write_text(json.dumps(res, indent=1))
    return 0


# --- the twins ------------------------------------------------------------------------------------------------------

def timeline(w, segments, to_run):
    """A planned walker as [(t0, t1, [points in the run's net])], walking its legs without waiting at the kerb."""
    from coupledcarla import crowdpeds
    t, out, v, last = 0.0, [], w["speed"], None
    for leg in w["legs"]:
        if leg[0] == "walk":
            _k, seg, side, i0, i1 = leg[:5]
            s = segments[seg]
            d = 1 if i1 >= i0 else -1
            pts = [to_run(*s.sides[side][i]) for i in range(i0, i1 + d, d)]
            d = abs(i1 - i0) * s.step / v
        elif leg[0] == "cross":
            _k, seg, side, i = leg[:4]
            s = segments[seg]
            pts = [to_run(*s.sides[side][i]), to_run(*s.sides[1 - side][i])]
            d = s.width(i) / v
        else:
            pts, d = [last] if last else [], crowdpeds._leg_s(leg, v)
        if pts:
            out.append((t, t + d, pts))
            last = pts[-1]
        t += d
    return out


def at(line, t):
    for t0, t1, pts in line:
        if t <= t1:
            f = (t - t0) / (t1 - t0) * (len(pts) - 1) if t1 > t0 else 0.0
            i = min(len(pts) - 1, max(0, int(f)))
            j = min(len(pts) - 1, i + 1)
            return tuple(p + (q - p) * (f - i) for p, q in zip(pts[i], pts[j]))
    return None


def dashcam(exp, out, variant, seed, duration, when):
    import place_crossings as pc
    import sumolib
    from coupledcarla import config, crowdpeds
    from coupledcarla import crowdtraffic as ct
    name = Path(exp).stem
    done = out / "dashcam" / f"{name}_{variant}_{seed}.json"
    if done.exists():
        return "kept"
    t0 = time.time()
    cfg0 = config.load(exp)
    s, w, n, e = cfg0["map"]["bbox"]
    lat, lon = (s + n) / 2, (w + e) / 2
    iso3, _ = crowdpeds.locate(cfg0, cfg0["map"]["bbox"], config.map_dir(cfg0) / "real" / "crowdpeds_country.json")
    full = ct.table()
    own, km = ct.nearest_locality(lat, lon, iso3)
    held = []
    if variant.startswith("held_out"):
        t = full
        while True:       # every CROWD place within 25 km: a suburb's footage is the city's too
            loc, _ = ct.nearest_locality(lat, lon, iso3, t=t)
            if loc is None:
                break
            held.append(loc["name"])
            t = without(t, loc)
        ct.table = lambda: t
        peds, _names = without_peds(crowdpeds.table(), lat, lon, iso3)
        crowdpeds.table = lambda: peds
    sumocfg, net, cfg, mdir = pc.setup(exp, out / "work" / f"{name}_dashcam_{variant}_{seed}", duration, seed, when,
                                       local=variant != "held_out_no_place_type")
    rates = ct.plan_for(iso3, lat, lon, None)["rates"]
    cfg["traffic"].setdefault("walkers", {}).update(count="auto", max_count=1000000, seed=seed)
    geo = sumolib.net.readNet(str(mdir / "geo.net.xml"), withInternal=False, withPedestrianConnections=False)
    params, segs, walkers, stats = crowdpeds.prepare(cfg, mdir, geo, [], duration, log=lambda m: None, fetch=False)
    lines = [timeline(x, segs, lambda x_, y_: net.convertLonLat2XY(*geo.convertXY2LonLat(x_, y_))) for x in walkers]
    sumo = pc.start(sumocfg, seed)
    rng = random.Random(f"{name}/{seed}")
    cams, seen, minutes = [None] * CAMERAS, [], 0.0
    cos_half = math.cos(math.radians(HALF_DEG))
    for k in range(int(duration / pc.STEP)):
        sumo.simulationStep()
        if k % 5:
            continue
        now = k * pc.STEP
        cars = {v: (*sumo.vehicle.getPosition(v), math.radians(sumo.vehicle.getAngle(v)))
                for v in sumo.vehicle.getIDList()}
        cars = {v: c for v, c in cars.items() if math.isfinite(c[0]) and math.isfinite(c[1])}    # one being teleported
        cls = {v: sumo.vehicle.getVehicleClass(v) for v in cars}
        people = [(i, p) for i, line in enumerate(lines) for p in (at(line, now),) if p]
        cells = {}
        for kind, items in (("v", [(v, c[:2]) for v, c in cars.items()]), ("p", people)):
            for i, p in items:
                cells.setdefault((int(p[0] // RANGE_M), int(p[1] // RANGE_M)), []).append((kind, i, p))
        free = [v for v in cars if cls[v] == "passenger"]
        for j in range(CAMERAS):
            if cams[j] not in cars:
                if not free:
                    continue
                cams[j] = rng.choice(free)
                seen.append({})
                cams_seen[j] = seen[-1]
            x, y, a = cars[cams[j]]
            fx, fy, minutes = math.sin(a), math.cos(a), minutes + 0.5 / 60
            cx, cy = int(x // RANGE_M), int(y // RANGE_M)
            for gx in (cx - 1, cx, cx + 1):
                for gy in (cy - 1, cy, cy + 1):
                    for kind, i, (px, py) in cells.get((gx, gy), ()):
                        d = math.hypot(px - x, py - y)
                        if 0.5 < d <= RANGE_M and i != cams[j] and ((px - x) * fx + (py - y) * fy) / d >= cos_half:
                            cams_seen[j][(kind, i)] = "persons" if kind == "p" else cls[i]
    sumo.close()
    got = {}
    for c in seen:
        for kind in c.values():
            got[kind] = got.get(kind, 0) + 1
    groups = {"persons": ("persons",), "bicycles": ("bicycle",), "motorcycles": ("motorcycle", "moped"),
              "motor": tuple(k for k in got if k not in ("persons", "bicycle"))}
    day = (own or {}).get("day") or own
    res = {"place": name, "variant": variant, "seed": seed, "held_out": held, "camera_minutes": round(minutes, 1),
           "seen_per_min": {g: round(sum(got.get(k, 0) for k in ks) / max(minutes, 1e-9), 3)
                            for g, ks in groups.items()},
           "own": None if own is None else {
               "locality": own["name"], "km": round(km, 1), "minutes": day["minutes"],
               "per_min": {**{k: day["per_min"][k] for k in ("persons", "bicycles", "motorcycles")},
                           "motor": sum(day["per_min"][k] for k in ct.MOTOR)}},
           "rates_used": rates, "persons_per_min_used": params["persons_per_min"],
           "persons_from": params["persons_per_min_from"], "walkers": len(walkers), "kerb_km": stats["kerb_km"],
           "wall_s": round(time.time() - t0, 1)}
    done.parent.mkdir(parents=True, exist_ok=True)
    done.write_text(json.dumps(res, indent=1))
    return f"{minutes:.0f} camera minutes, {len(walkers)} walkers, seen {res['seen_per_min']}, {res['wall_s']:.0f} s"


cams_seen = {}


def cmd_dashcam(a):
    import place_crossings as pc
    out = Path(a.out).resolve()
    tasks = [(str(Path(e).resolve()), str(out), v, s, a.duration, a.time)
             for s in range(1, a.seeds + 1) for e in a.experiments for v in a.variants]
    bad = 0
    with ProcessPoolExecutor(a.jobs) as pool:
        futs = {pool.submit(pc.worker, t, __file__): t for t in tasks}
        for n, f in enumerate(as_completed(futs), 1):
            r, t = f.result(), futs[f]
            bad += bool(r.returncode)
            last = ((r.stderr if r.returncode else r.stdout).strip().splitlines() or ["?"])[-1]
            print(f"[{n}/{len(tasks)}] {Path(t[0]).stem} {t[2]} {t[3]}: {'FAILED: ' if r.returncode else ''}{last}",
                  flush=True)
    return 1 if bad else 0


def cmd_task(a):
    exp, out, variant, seed, duration, when = json.loads(a.args)
    print(dashcam(exp, Path(out), variant, seed, duration, when))
    return 0


def cmd_report(a):
    rows = [json.loads(p.read_text()) for p in sorted((Path(a.out) / "dashcam").glob("*.json"))]
    groups = ("persons", "motor", "bicycles", "motorcycles")
    by = {}
    for r in rows:
        if r["own"] and r["own"]["minutes"] >= a.min_minutes:
            by.setdefault((r["variant"], r["place"]), []).append(r)
    without_own = sorted({r["place"] for r in rows} - {p for _v, p in by})
    print(f"Virtual dashcam against the city's own daytime footage: {len({p for _v, p in by})} cities with "
          f"{a.min_minutes:g} minutes or more" + (f" (not: {', '.join(without_own)})" if without_own else ""))
    val = (lambda v, p, g: statistics.mean(r["seen_per_min"][g] for r in by[(v, p)]))
    print("| City | CROWD place | Persons/min CROWD | held out | as used | Motor vehicles/min CROWD | held out | "
          "as used |\n|" + "---|" * 8)
    for v, p in sorted(by):
        if v == "held_out" and ("as_used", p) in by:
            o = by[(v, p)][0]["own"]
            print(f"| {p} | {o['locality']} ({o['minutes'] / 60:.1f} h) | " + " | ".join(
                f"{o['per_min'][g]:.1f} | {val('held_out', p, g):.1f} | {val('as_used', p, g):.1f}"
                for g in ("persons", "motor")) + " |")
    res = {}
    print("| Seen per minute | Set-up | Cities | Spearman [95 % interval] | Median factor off |\n|---|---|---|---|---|")
    for g in groups:
        res[g] = {}
        for v in VARIANTS:
            pairs = [(val(v, p, g), rs[0]["own"]["per_min"][g]) for (vv, p), rs in by.items() if vv == v]
            if not pairs:
                continue
            x = res[g][v] = {"n": len(pairs), "spearman": boot(pairs, spearman), "factor": boot(pairs, factor)}
            print(f"| {g} | {v.replace('_', ' ')} | {len(pairs)} | " + " | ".join(
                f"{c[0]:.2f} [{c[1]:.2f}, {c[2]:.2f}]" for c in (x["spearman"], x["factor"])) + " |")
    (Path(a.out) / "heldout_dashcam.json").write_text(json.dumps(res, indent=1))
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(required=True)
    t = sub.add_parser("tables")
    t.add_argument("--min-minutes", type=float, default=60.0)
    t.add_argument("--out")
    t.set_defaults(func=cmd_tables)
    d = sub.add_parser("dashcam")
    d.add_argument("experiments", nargs="+")
    d.add_argument("--out", required=True)
    d.add_argument("--seeds", type=int, default=2)
    d.add_argument("--duration", type=float, default=600.0)
    d.add_argument("--time", default="2026-11-17 12:00")
    d.add_argument("--variants", nargs="+", default=list(VARIANTS), choices=VARIANTS)
    d.add_argument("--jobs", type=int, default=4)
    d.set_defaults(func=cmd_dashcam)
    r = sub.add_parser("report")
    r.add_argument("out")
    r.add_argument("--min-minutes", type=float, default=60.0)
    r.set_defaults(func=cmd_report)
    k = sub.add_parser("_task")
    k.add_argument("args")
    k.set_defaults(func=cmd_task)
    a = ap.parse_args()
    return a.func(a)


if __name__ == "__main__":
    sys.exit(main())
