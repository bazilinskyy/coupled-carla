"""How varied a crowd looks: the share of the most common outfit among the walkers in view.

An outfit is data/walker_looks.csv's `outfit` key: CARLA 1.0 numbers near-copies as separate walkers (0036, 0037 and
0038 are one man in one checked shirt with braces), so blueprints undercount the clones a viewer sees.

    python tools/outfit_share.py logs/<exp>/<stamp>_trial0 --start 159 --duration 30 [--role driver]
        a trial's frames.csv: every --every s the walkers inside a chase camera's frustum (--back/--up behind
        --role, as clips.yaml's follow camera; --fov, nearer than --max-m), the share of the most common outfit
        among them (samples with at least --min-walkers), its mean and worst over the window, the pooled share
        (top outfit's walkers / all walkers seen, per sample), and the realised appearance mix
    python tools/outfit_share.py --place tokyo_shibuya [--hold none] [--n 400] [--view 25] [--seed 1]
        offline, no server: a crowd of --n walkers dressed as the crowd is (walkerlooks.Looks.dress, walking
        units of 1-3), then 2000 random views of --view walkers from it (walkers mix on a street)

--json writes the numbers. Fair share for comparison: 1 / the number of adult outfits on offer.
"""
import argparse
import collections
import csv
import json
import math
import random
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from coupledcarla import walkerlooks as wl  # noqa: E402


def outfit_table(carla="1.0"):
    """{blueprint id: (outfit key, group, presentation, child)} for a CARLA version's walkers plus imported ones."""
    out = {}
    for r in wl.catalogue():
        if r["carla"] == carla or r["carla"] not in ("1.0", "0.9.16"):
            out.setdefault(r["blueprint"], (r.get("outfit") or r["blueprint"], r["group"], r["presentation"],
                                            r["age_group"] == "child"))
    return out


def top_share(keys):
    """(share of the most common key, that key, n)."""
    c = collections.Counter(keys)
    if not c:
        return 0.0, None, 0
    k, m = c.most_common(1)[0]
    return m / len(keys), k, len(keys)


def summarise(samples, table, min_walkers=5):
    """samples: [[blueprint id of each walker in view]]. Returns the numbers (see the module doc)."""
    use = [s for s in samples if len(s) >= min_walkers]
    tops = [top_share([table.get(b, (b,))[0] for b in s]) for s in use]
    pooled_top = sum(t[0] * t[2] for t in tops)
    pooled_n = sum(t[2] for t in tops)
    every = [b for s in use for b in s]
    seen = collections.Counter(table.get(b, (b,))[0] for b in every)
    groups = collections.Counter(table.get(b, (b, "mixed_unclear"))[1] for b in every)
    female = sum(1 for b in every if table.get(b, (b, "", ""))[2] == "female")
    return {
        "samples": len(use), "walkers_in_view_mean": (pooled_n / len(use)) if use else 0.0,
        "top_outfit_share_mean": (sum(t[0] for t in tops) / len(tops)) if tops else 0.0,
        "top_outfit_share_max": max((t[0] for t in tops), default=0.0),
        "top_outfit_share_pooled": (pooled_top / pooled_n) if pooled_n else 0.0,
        "most_common_overall": [(k, round(v / len(every), 3)) for k, v in seen.most_common(5)] if every else [],
        "distinct_outfits_seen": len(seen),
        "groups": {g: round(v / len(every), 3) for g, v in groups.most_common()} if every else {},
        "female_share": round(female / len(every), 3) if every else 0.0,
    }


# --- a trial ------------------------------------------------------------------------------------------------------

def in_view(cam, pt, fov_deg=90.0, aspect=16 / 9, max_m=60.0):
    """Whether pt (x, y, z) is inside the frustum of cam (x, y, z, yaw deg, pitch deg), nearer than max_m
    (tools/traffic_seen.py's test)."""
    x, y, z, yaw, pitch = cam
    dx, dy, dz = pt[0] - x, pt[1] - y, pt[2] - z
    d = math.sqrt(dx * dx + dy * dy + dz * dz)
    if d < 1.0 or d > max_m:
        return False
    cy, sy = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    cp, sp = math.cos(math.radians(pitch)), math.sin(math.radians(pitch))
    f = dx * cp * cy + dy * cp * sy + dz * sp
    if f <= 0:
        return False
    r = -dx * sy + dy * cy
    u = -dx * sp * cy - dy * sp * sy + dz * cp
    th = math.tan(math.radians(fov_deg / 2))
    return abs(r / f) <= th and abs(u / f) <= th / aspect


def trial_samples(folder, windows, every=1.0, role="driver", back=8.5, up=3.4, look_up=1.5, fov=90.0, max_m=60.0):
    """[[walker blueprint ids in view]] every `every` s of the windows [(start, end)] (frames.csv, streamed)."""
    lo, hi = min(w[0] for w in windows), max(w[1] for w in windows)
    cams, walkers = {}, collections.defaultdict(list)
    with open(Path(folder) / "frames.csv", newline="") as f:
        for r in csv.DictReader(f, delimiter=";"):
            t = round(float(r["timestamp"]), 2)
            if t < lo - 1 or t > hi + 1:
                continue
            if r.get("role") == role and r.get("kind") in ("participant", "vehicle", "walker"):
                yaw = float(r["rot_yaw"])
                cams[t] = (float(r["pos_x"]) - back * math.cos(math.radians(yaw)),
                           float(r["pos_y"]) - back * math.sin(math.radians(yaw)),
                           float(r["pos_z"]) + up, yaw, -math.degrees(math.atan2(up - look_up, back + 12.0)))
            elif r.get("kind") == "walker" and r["type_id"].startswith("walker."):
                walkers[t].append((r["type_id"], float(r["pos_x"]), float(r["pos_y"]), float(r["pos_z"]) + 0.9))
    out, next_t, ct = [], None, sorted(cams)
    for t in sorted(walkers):
        if not any(s <= t <= e for s, e in windows) or (next_t is not None and t < next_t) or not ct:
            continue
        next_t = t + every
        cam = cams[min(ct, key=lambda c: abs(c - t))]
        out.append([b for b, x, y, z in walkers[t] if in_view(cam, (x, y, z), fov, max_m=max_m)])
    return out


# --- offline ------------------------------------------------------------------------------------------------------

def offline_crowd(place, n=400, seed=1, carla="1.0", hold="auto", cfg=None):
    """The blueprint ids of a crowd of n walkers dressed as crowdpeds dresses one (no server)."""
    st = wl.street(place) if place in wl.demographics()["places"] or place == "generic" or ":" in place else \
        wl.street(f"country:{place.upper()}")
    held = wl.held_ids({"traffic": {"walkers": {"hold": hold}}})
    rows = [r for r in wl.catalogue() if (r["carla"] == carla or r["carla"] not in ("1.0", "0.9.16"))
            and not wl.is_held(r["blueprint"], held)]
    walkers = [{"id": r["blueprint"], "age": r["carla_age"], "gender": r["carla_gender"] or r["presentation"],
                "wheelchair": r["wheelchair"] == "true"} for r in rows]
    entries, _, _ = wl.entries_for(walkers)
    lk = wl.Looks(entries, st, cfg, seed=seed)
    rng = random.Random(seed)
    plans = []
    while len(plans) < n:          # walking units of 1-3, a child now and then (tools/walker_looks_check.py)
        size = rng.choices((1, 2, 3), weights=(46, 37, 17))[0]
        lead = len(plans)
        plans.append({"legs": []})
        for _ in range(size - 1):
            plans.append({"legs": [], "follow": (lead, 0.75, 0.0), **({"child": True} if rng.random() < 0.15 else {})})
    lk.dress(plans[:n])
    return [p["bp"] for p in plans[:n] if p.get("bp")], st, lk


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("trial", nargs="?")
    ap.add_argument("--start", type=float, default=0.0)
    ap.add_argument("--duration", type=float, default=30.0)
    ap.add_argument("--windows", help="instead of --start/--duration: a film's segments, e.g. 91-101,129-137")
    ap.add_argument("--every", type=float, default=1.0)
    ap.add_argument("--role", default="driver")
    ap.add_argument("--back", type=float, default=8.5)
    ap.add_argument("--up", type=float, default=3.4)
    ap.add_argument("--fov", type=float, default=90.0)
    ap.add_argument("--max-m", type=float, default=60.0)
    ap.add_argument("--min-walkers", type=int, default=5)
    ap.add_argument("--carla", default="1.0", choices=("1.0", "0.9.16"))
    ap.add_argument("--place")
    ap.add_argument("--hold", default="auto", help="walker holds for --place and the fair share (auto: "
                    "data/walker_holds.json, none)")
    ap.add_argument("--share-max", default="default",
                    help="--place: traffic.walkers.looks.outfit_share_max (a number, none = off, default)")
    ap.add_argument("--n", type=int, default=400)
    ap.add_argument("--view", type=int, default=25)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--json")
    a = ap.parse_args(argv)
    table = outfit_table(a.carla)
    if a.place:
        cfg = None
        if a.share_max != "default":
            cfg = {"outfit_share_max": None if a.share_max in ("none", "off") else float(a.share_max)}
        crowd, st, lk = offline_crowd(a.place, a.n, a.seed, a.carla, a.hold, cfg)
        rng = random.Random(a.seed + 1)
        samples = [rng.sample(crowd, min(a.view, len(crowd))) for _ in range(2000)]
        res = summarise(samples, table, a.min_walkers)
        res["crowd_top_outfit_share"] = round(top_share([table.get(b, (b,))[0] for b in crowd])[0], 3)
        res["target_mix"] = {g: round(v, 3) for g, v in (st.get("mix") or {}).items() if v >= 0.005}
        res["what"] = f"offline {st['name']}, {len(crowd)} walkers, views of {a.view}, hold {a.hold}"
    elif a.trial:
        wins = [tuple(float(x) for x in w.split("-")) for w in a.windows.split(",")] if a.windows else \
            [(a.start, a.start + a.duration)]
        samples = trial_samples(a.trial, wins, a.every, a.role, a.back, a.up, fov=a.fov, max_m=a.max_m)
        res = summarise(samples, table, a.min_walkers)
        res["what"] = (f"{a.trial} {', '.join(f'{s:g}-{e:g}' for s, e in wins)} s, follow camera behind {a.role}, "
                       f"walkers nearer than {a.max_m:g} m")
    else:
        ap.print_help()
        return None
    held = wl.held_ids({"traffic": {"walkers": {"hold": a.hold}}})
    adults = {v[0] for b, v in table.items() if not v[3] and not wl.is_held(b, held)}
    res["fair_share"] = round(1.0 / max(1, len(adults)), 3)
    print(res["what"])
    for k, v in res.items():
        if k != "what":
            print(f"  {k}: {v}")
    if a.json:
        Path(a.json).write_text(json.dumps(res, indent=1))
    return res


if __name__ == "__main__":
    main()
