#!/usr/bin/env python3
"""The people a realism round would put in each view, without a server (coupledcarla/stillpeople.py plan_view and
dress): how many, how they are spread and how they are dressed, the round-73 way against the current one, over the
views and camera poses of a rendered round. For checking a change to the people before a GPU round:

  python tools/people_plan_check.py --root ~/cc-tuner10/logs/pilot --round r73p --places tue_campus,ehv_centre \\
      [--maps ~/cc-real73/maps] [--json out.json]

Per place it prints, per view on average: expected and planned walkers and cyclists, the share of the kerb in the
field of view the camera sees past the buildings, the walkers wearing an outfit another walker (or a bike's rider)
of the view wears, the largest share of one outfit colour, the share of women among adults, and the spread of the
walking units: nearest-neighbour distance between units (its coefficient of variation: about 0.5 for evenly spaced
rows, above 1 for clusters), and the share of units with another unit within CLUSTER_M.
"""
import argparse
import csv
import json
import math
import random
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))
from coupledcarla import peoplecal  # noqa: E402
from coupledcarla import stillpeople as SP  # noqa: E402
from coupledcarla import walkerlooks as WL  # noqa: E402

CLUSTER_M = 6.0
CLOSE_M = 15.0


def units_xy(walkers):
    """[(x, y)] of each walking unit's first member."""
    seen, out = set(), []
    for w in walkers:
        if w["unit"] not in seen:
            seen.add(w["unit"])
            out.append((w["x"], w["y"]))
    return out


def spread(xy):
    """(nearest-neighbour distances, share with a neighbour within CLUSTER_M) of unit positions (2+ units)."""
    a = np.asarray(xy, float).reshape(-1, 2)
    if len(a) < 2:
        return [], None
    d = np.hypot(*(a[:, None, :] - a[None, :, :]).transpose(2, 0, 1))
    np.fill_diagonal(d, np.inf)
    nn = d.min(1)
    return nn.tolist(), float(np.mean(nn <= CLUSTER_M))


def clark_evans(ux, walk, mask, rng, reps=20):
    """Mean nearest-neighbour distance of the units over that of as many units drawn at random (by attraction, no
    gap) on the same kerb samples: about 1 random, above 1 evenly spaced, below 1 clustered."""
    idx = np.nonzero(mask)[0]
    if len(idx) < len(ux) or len(ux) < 2:
        return None
    w = np.maximum(walk["w"][idx], 1e-9)
    w = w / w.sum()
    nr = np.random.default_rng(rng.randrange(1 << 30))
    base = []
    for _ in range(reps):
        pick = nr.choice(idx, size=len(ux), replace=False, p=w) if len(idx) >= len(ux) else idx
        nn, _ = spread(walk["xy"][pick])
        base.append(np.mean(nn))
    nn, _ = spread(ux)
    return float(np.mean(nn) / np.mean(base)) if base and np.mean(base) > 0 else None


def close_repeats(ids, walkers, within=CLOSE_M):
    """Walkers of a view with another walker in the same outfit within `within` m (the clones one notices)."""
    n = 0
    for i, (a, wa) in enumerate(zip(ids, walkers)):
        if a and any(b == a and j != i and math.hypot(wa["x"] - wb["x"], wa["y"] - wb["y"]) <= within
                     for j, (b, wb) in enumerate(zip(ids, walkers))):
            n += 1
    return n


def old_dress(looks, walkers, rng):
    """Round 73: each walker on its own (Looks.pick, as choose_blueprint did)."""
    return [looks.pick(rng=rng) for _ in walkers]


def outfit_stats(ids, looks, riders=()):
    """(repeats, largest colour share, women share among adults, red share) of a view's blueprint ids (+ riders)."""
    ent = {e["id"]: e for e in looks.entries}
    es = [ent[b] for b in list(ids) + list(riders) if b in ent]
    if not es:
        return 0, None, None, None
    n = {}
    for e in es:
        n[e["id"]] = n.get(e["id"], 0) + 1
    cols = {}
    for e in es:
        if e.get("colour"):
            cols[e["colour"]] = cols.get(e["colour"], 0) + 1
    adults = [e for e in es if not e["child"]]
    women = sum(1 for e in adults if e.get("presentation") == "female") / len(adults) if adults else None
    return (sum(k - 1 for k in n.values() if k > 1), max(cols.values()) / len(es) if cols else None, women,
            cols.get("red", 0) / len(es))


def check_place(args, p, rnd_dir, mdir, log=print):
    from coupledcarla import bikeriders, config
    from coupledcarla.geo import Geo
    tc = config.load(str(ROOT / p["twin"]))
    bbox = json.loads((mdir / "meta.json").read_text())["bbox"]
    tc = dict(tc, map=dict(tc.get("map") or {}, bbox=bbox))
    net = Geo(mdir / "geo.net.xml").net
    walk, bikes = SP.sites_for_map(tc, mdir, net, log)
    rates = SP.Rates(tc, mdir, bbox, log, fetch_landuse=False)
    sight = SP.sight_for_map(mdir, log)
    cal = peoplecal.load(args.calibration) if args.calibration != "off" else None
    WL.setup(tc, mdir, log=lambda m: None)
    rows = list(csv.DictReader((rnd_dir / "renders.csv").open()))
    views = {}
    with (rnd_dir / "views.csv").open() as f:
        for v in csv.DictReader(f):
            views[v["id"]] = v
    entries = [e for e in WL.entries_for([{"id": r["blueprint"], "age": r["carla_age"], "gender": r["carla_gender"],
                                           "wheelchair": r["wheelchair"] == "true"}
                                          for r in WL.catalogue() if r["carla"] in ("1.0", "cc")])[0]
               if args.hold == "none" or not WL.is_held(e["id"])]
    street = WL.street_for(tc, mdir, log=lambda m: None)
    res = {"old": [], "new": [], "spread_only": []}
    bike_ids = sorted(bikeriders.STOCK_RIDER)
    for r in rows:
        v = views.get(r["id"])
        if v is None:
            continue
        cam, yaw, hfov = (float(r["x"]), float(r["y"])), float(r["yaw"]), float(r["wide_hfov"])
        motors = int(float(r.get("moving_cars") or 0))
        for mode in ("old", "new", "spread_only"):
            new = mode != "old"         # spread_only: clusters and dress at round 73's numbers (no walls, no factor)
            full = mode == "new"
            pl = SP.plan_view(walk, bikes, rates, r["id"], cam, yaw, hfov, v.get("local_time", ""), float(v["lat"]),
                              float(v["lon"]), motors, args.seed, 1.0, args.old_bike_scale if not new else 1.0,
                              sight if full else None, cal if full else None, clustered=new)
            looks = WL.Looks(entries, street, seed=1)
            rng = random.Random(f"{args.seed}:{r['id']}:walker-looks")
            if new:
                bids = SP.pick_bikes(len(pl["bikes"]), bike_ids, random.Random(f"{args.seed}:{r['id']}:bikes"))
                ids, _ = SP.dress(pl["walkers"], bids, looks, rng, v.get("local_time", ""), float(v["lat"]))
            else:
                brng = random.Random(f"{args.seed}:{r['id']}:bikes")
                bids = [brng.choices(["vehicle.gazelle.omafiets", "vehicle.bh.crossbike",
                                      "vehicle.diamondback.century"], [4, 1, 1])[0] for _ in pl["bikes"]]
                ids = old_dress(looks, pl["walkers"], rng)
            riders = [bikeriders.rider_of(b) for b in bids if bikeriders.rider_of(b)]
            rep, colmax, women, red = outfit_stats(ids, looks, riders)
            close = close_repeats(ids, pl["walkers"])
            top = max(street["mix"], key=street["mix"].get) if street.get("mix") else None
            grp = [looks.group_of(b) for b in ids if b]
            main = (sum(g == top for g in grp), len(grp)) if top else (0, 0)
            ux = units_xy(pl["walkers"])
            nn, clustered = spread(ux)
            ce = None
            if len(ux) >= 4:        # Clark-Evans on the kerb: nn against units drawn at random on the same kerb
                mk = SP.in_view(walk["xy"], cam, yaw, hfov)
                if full and sight is not None and mk.any():
                    mk[mk] = SP.visible(walk["xy"][mk], cam, sight)
                ce = clark_evans(ux, walk, mk, random.Random(f"ce:{r['id']}"))
            far = [math.hypot(x - cam[0], y - cam[1]) > 40.0 for x, y in ux]
            res[mode].append({"id": r["id"], "type": pl["place_type"], "ew": pl["expected_walkers"],
                              "eb": pl["expected_bikes"], "w": len(pl["walkers"]), "b": len(pl["bikes"]),
                              "vis": pl["visible_share"], "rep": rep, "close": close, "main": main,
                              "main_target": street["mix"][top] if top else None, "colmax": colmax,
                              "women": women, "red": red,
                              "nn": nn, "clu": clustered, "ce": ce, "far": (sum(far) / len(far)) if far else None,
                              "people": len(pl["walkers"]) + len(pl["bikes"]), "pf": pl["people_factor"],
                              "bf": pl["bike_factor"], "cal": pl["calibration"]})
    return res


def summary(rs):
    def m(key, filt=None):
        xs = [r[key] for r in rs if r[key] is not None and (filt is None or filt(r))]
        return float(np.mean(xs)) if xs else float("nan")
    nn = [d for r in rs for d in r["nn"]]
    return {"views": len(rs), "expected_walkers": m("ew"), "walkers": m("w"), "expected_cyclists": m("eb"),
            "cyclists": m("b"), "kerb_visible": m("vis"), "repeats": m("rep"), "close_repeats": m("close"),
            "views_with_close_repeats": float(np.mean([r["close"] > 0 for r in rs])) if rs else float("nan"),
            "views_with_repeats":
            float(np.mean([r["rep"] > 0 for r in rs])) if rs else float("nan"),
            "main_group_share": (sum(r["main"][0] for r in rs) / max(1, sum(r["main"][1] for r in rs))),
            "main_group_target": rs[0]["main_target"] if rs and rs[0]["main_target"] is not None else float("nan"),
            "colour_max": m("colmax", lambda r: r["people"] >= 3), "red_share": m("red", lambda r: r["people"] >= 1),
            "women": m("women"), "nn_mean_m": float(np.mean(nn)) if nn else float("nan"),
            "nn_cv": float(np.std(nn) / np.mean(nn)) if nn else float("nan"), "clustered_units": m("clu"),
            "units_beyond_40m": m("far"), "repeats_in_views_8plus": m("rep", lambda r: r["w"] >= 8),
            "nn_cv_views_6plus_units": _cv([d for r in rs if len(r["nn"]) >= 6 for d in r["nn"]]),
            "clustered_units_6plus": m("clu", lambda r: len(r["nn"]) >= 6),
            "clark_evans_median": float(np.median([r["ce"] for r in rs if r["ce"] is not None]))
            if any(r["ce"] is not None for r in rs) else float("nan"),
            "views_evenly_spaced": float(np.mean([r["ce"] > 1.2 for r in rs if r["ce"] is not None]))
            if any(r["ce"] is not None for r in rs) else float("nan")}


def _cv(xs):
    return float(np.std(xs) / np.mean(xs)) if xs else float("nan")


def main(argv=None):
    import realism_score as RS
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--root", default=str(ROOT / "logs" / "pilot"))
    ap.add_argument("--round", required=True, help="a rendered round (its renders.csv gives the camera poses)")
    ap.add_argument("--places", default=None)
    ap.add_argument("--pilot", default=str(RS.PILOT))
    ap.add_argument("--maps", default=None, help="a folder holding the twins' map folders (by name)")
    ap.add_argument("--calibration", default=str(peoplecal.DATA), help="a calibration file, or off")
    ap.add_argument("--old-bike-scale", type=float, default=1.0, help="the round-73 way's --bike-scale (r74q: 0.25)")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--hold", default="auto", help="auto: leave out data/walker_holds.json's walkers (as the renders "
                    "do by default); none: the server has the fixed imported walkers (traffic.walkers.hold none)")
    ap.add_argument("--json", default=None, help="write the per-view numbers here")
    args = ap.parse_args(argv)
    from coupledcarla import bikeriders, config
    cfg = RS.load(args.pilot)
    allres = {}
    for p in RS.places(cfg, args.places):
        if not p.get("twin"):
            continue
        rnd_dir = Path(args.root) / "rounds" / args.round / p["name"]
        if not (rnd_dir / "renders.csv").exists():
            continue
        mdir = config.map_dir(config.load(str(ROOT / p["twin"])))
        if args.maps:
            mdir = Path(args.maps) / mdir.name
        res = check_place(args, p, rnd_dir, mdir, log=lambda m: None)
        allres[p["name"]] = res
        print(f"== {p['name']} ({len(res['new'])} views)")
        so, sn, ss = summary(res["old"]), summary(res["new"]), summary(res["spread_only"])
        print(f"  {'':26s} {'round 73':>9s} {'now':>9s} {'clusters+dress at r73 numbers':>30s}")
        for k in so:
            print(f"  {k:26s} {so[k]:9.3f} {sn[k]:9.3f} {ss[k]:30.3f}")
    if args.json:
        Path(args.json).write_text(json.dumps(allres))
    return 0


if __name__ == "__main__":
    sys.exit(main())
