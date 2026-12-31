"""Ships at a strait's or canal's real rate: an experiment with ships of the types and numbers that pass there.

    python -m coupledcarla.passages istanbul_bosphorus --year 2025 --minutes 60 --seed 1
        # writes experiments/ports/istanbul_bosphorus_traffic.yaml
    python -m coupledcarla.passages --fetch        # the counts again: coupledcarla/data/passages.json

Sources: Kpler; UN Global Platform; IMF PortWatch (portwatch.imf.org).

The counts are the mean transits per day by ship type of IMF PortWatch (portwatch.imf.org), which counts ships from AIS
at 28 straits and canals; `passage` in experiments/ports.yaml names a place's, where all of its ships pass through the
map: the Bosphorus and the Suez and Panama canals. PortWatch counts cargo ships and tankers
only: no ferries, fishing boats or yachts. Two years are kept, as the numbers changed a lot: Suez had 52 ships a day in
2019 and 38 in 2025.

Arrivals are random (a Poisson process at the mean rate of the day, the same at every hour, half of them each way), or
all one way on a `one_way` canal. A ship that would come too close behind another one on her lane waits until that one is
clear (ports.clear_gap_s). Ships that set off before the trial are on their way when it starts. A type sails as the
nearest hull we have (HULLS: a bulk carrier as the tanker) or, where the water or the lane is too small for that, as the
next smaller one. Where two ships have no room to meet (ports.room_to_meet) all sail the same way. The hulls are those
of our ship models, not the sizes of the real ships.
"""
import argparse
import json
import math
import random
import sys
import time
import urllib.parse
import urllib.request
from pathlib import Path

import yaml

from . import cities, ports

DATA = Path(__file__).resolve().parent / "data" / "passages.json"
API = ("https://services9.arcgis.com/weJ1QsnbMYJlCHdG/ArcGIS/rest/services/Daily_Chokepoints_Data/FeatureServer/0/"
       "query?")
YEARS = (2019, 2025)
HULLS = {"container": "kcs", "dry_bulk": "tanker", "general_cargo": "feeder", "roro": "ropax", "tanker": "tanker"}


def fetch(years=YEARS):
    """{passage: {year: {type: ships per day, "days": n}}} from PortWatch: one query for each year."""
    stats = [{"statisticType": "avg", "onStatisticField": f"n_{k}", "outStatisticFieldName": f"a_{k}"} for k in HULLS]
    stats.append({"statisticType": "count", "onStatisticField": "n_total", "outStatisticFieldName": "days"})
    out = {}
    for y in years:
        q = {"where": f"year = {int(y)}", "groupByFieldsForStatistics": "portname", "outStatistics": json.dumps(stats),
             "f": "json", "returnGeometry": "false"}
        with urllib.request.urlopen(API + urllib.parse.urlencode(q), timeout=60) as r:
            got = json.load(r)
        if "features" not in got:
            raise ValueError(f"PortWatch: {got.get('error')}")
        for f in got["features"]:
            a = f["attributes"]
            out.setdefault(a["portname"], {})[str(y)] = {**{k: round(float(a[f"a_{k}"]), 2) for k in HULLS},
                                                         "days": int(a["days"])}
    return out


def per_day(passage, year):
    """{type: ships per day} of a passage in a year (data/passages.json)."""
    d = json.loads(DATA.read_text())["passages"]
    if passage not in d:
        raise ValueError(f"no counts of {passage!r} (there are: {', '.join(sorted(d))})")
    if str(year) not in d[passage]:
        raise ValueError(f"no counts of {passage} in {year} (there are: {', '.join(sorted(d[passage]))})")
    return {k: v for k, v in d[passage][str(year)].items() if k in HULLS}


def hull_for(kind, fw):
    """The hull of a ship type on this fairway: HULLS', or the next smaller one that its depth and length allow."""
    from . import shipmodel
    k = ports.SMALLER.index(HULLS[kind])
    for n in ports.SMALLER[k:]:
        if ports.DEPTH_MARGIN * shipmodel.preset(n).draught <= fw["min_depth_m"] and \
                ports.hull_length(n) * ports.FIT_LENGTHS <= fw["length_m"]:
            return n
    return "tug"


def arrivals(rates, seconds, before_s, rng):
    """[(t, type)] of a Poisson process at the types' daily rates from before_s before the trial to its end."""
    total = sum(rates.values())
    out, t = [], -before_s
    while total > 0:
        t += rng.expovariate(total / 86400.0)
        if t >= seconds:
            break
        out.append((t, rng.choices(list(rates), weights=list(rates.values()))[0]))
    return out


def fleet(p, fw, rates, seconds, seed, place=None):
    """The ships of a trial: [{id, hull, speed_kn, start_s | advance_s, at_end: remove, route}]. place(hull, route,
    speed_kn) -> (route, speed_kn) fits a lane to a hull (None: this hull does not fit it); default: the lane as it is."""
    from . import shipmodel
    rng = random.Random(seed)
    kn = ports.speed_kn(p)
    crossing = fw["length_m"] / (kn * shipmodel.KNOT)
    hulls = {k: hull_for(k, fw) for k, v in rates.items() if v > 0}
    widest = max(hulls.values(), key=lambda n: shipmodel.preset(n).beam)
    two_way = not p.get("one_way") and ports.room_to_meet(widest, widest, fw["offset_m"])
    only = rng.choice(["a_to_b", "b_to_a"])
    last, out = {}, []
    for t, kind in arrivals(rates, seconds, crossing, rng):
        way, hull = (rng.choice(["a_to_b", "b_to_a"]) if two_way else only), hulls[kind]
        route, speed = fw[way], kn
        if place:
            for hull in ports.SMALLER[ports.SMALLER.index(hull):]:
                got = place(hull, route, kn)
                if got:
                    route, speed = got
                    break
            else:
                continue
        if way in last:
            before, t0, v0 = last[way]
            # clear of the one ahead when she sets off, and still so when that one is at the lane's end
            t = max(t, t0 + ports.clear_gap_s(before, hull, min(v0, speed)) + crossing * max(0.0, speed / v0 - 1.0))
        if t >= seconds:
            continue
        last[way] = (hull, t, speed)
        s = {"id": f"{kind}_{len(out) + 1}", "hull": hull, "speed_kn": speed, "at_end": "remove", "route": route}
        if t >= 0:
            s["start_s"] = float(round(t))
        elif -t * speed * shipmodel.KNOT < fw["length_m"] - ports.hull_length(hull):
            s["advance_s"] = float(round(-t))
        else:
            continue                                    # already past
        out.append(s)
    return out


def experiment(p, cat, year, minutes, seed):
    from . import shipmodel, worldport
    from .shippilot import outline
    folder = Path(ports.tile_dir(p, cat)).expanduser()
    fw, _ = (ports.channel_fairway if p.get("channel_m") else ports.deep_fairway)(p, cat, folder)
    if fw is None:
        raise ValueError(f"{p['slug']}: no fairway deep enough")

    def place(hull, route, kn):
        v = kn * shipmodel.KNOT
        got = worldport.lane_in_water(folder, route, outline(shipmodel.preset(hull)), v, fw["length_m"] / v,
                                      ports.SHIP_MIN_KN * shipmodel.KNOT)
        return got and (got[0], kn if got[1] == v else math.floor(got[1] / shipmodel.KNOT * 10.0) / 10.0)
    rates = per_day(p["passage"], year)
    e = ports.experiment(p, cat)
    e["name"] = f"{p['slug']}_traffic"
    e["traffic"] = dict(e["traffic"], cars_per_hour=min(e["traffic"]["cars_per_hour"], 600))
    e["trials"] = [{"duration_s": int(minutes * 60)}]
    sailing = fleet(p, fw, rates, minutes * 60, seed, place)
    e["ships"] = {"visual": "auto", "environment": {"wind_mps": "auto"},
                  "fleet": sailing + ports.still(p, cat, fw, sailing)}
    return e, rates


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("places", nargs="*", help="places of experiments/ports.yaml with a passage (default: all of them)")
    ap.add_argument("--year", type=int, default=YEARS[-1])
    ap.add_argument("--minutes", type=float, default=60)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--fetch", action="store_true", help="get the counts from PortWatch again")
    args = ap.parse_args(argv)
    if args.fetch:
        DATA.write_text(json.dumps({"source": "IMF PortWatch, Daily Chokepoint Transit Calls (portwatch.imf.org)",
                                    "unit": "mean ships per day", "fetched": time.strftime("%Y-%m-%d"),
                                    "passages": fetch()}, indent=1, sort_keys=True) + "\n")
        print(f"wrote {DATA}")
        return 0
    cat = yaml.safe_load((ports.ROOT / "experiments" / "ports.yaml").read_text())
    known = {p["slug"]: p for p in cat["ports"] if p.get("passage")}
    for s in args.places:
        if s not in known:
            ap.error(f"{s} has no passage in experiments/ports.yaml (these have: {', '.join(known)})")
    for s in args.places or known:
        p = known[s]
        e, rates = experiment(p, cat, args.year, args.minutes, args.seed)
        ports.write(ports.OUT / f"{s}_traffic.yaml",
                    f"# {p['name']}, {p['country']}: ships at the real rate of the {p['passage']}, "
                    f"{sum(rates.values()):.1f} a day in {args.year} (IMF PortWatch), seed {args.seed}. Generated by "
                    f"coupledcarla/passages.py.\n", e)
        print(f"{s:20s} {sum(rates.values()):6.1f} ships a day, {len(e['ships']['fleet'])} in {args.minutes:.0f} min and lying: "
              f"{', '.join(f['id'] + ' (' + f['hull'] + ')' for f in e['ships']['fleet']) or 'none'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
