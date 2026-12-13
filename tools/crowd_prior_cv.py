"""How many minutes of footage the next level's rate should count as in coupledcarla/crowdtraffic.py (prior_min), per
class, by leave-one-video-out cross-validation over CROWD's localities with two or more videos: each held-out
video's tracks are predicted from the locality's other videos shrunk towards its country's rate (without the held-out
video), and the Poisson deviance is summed over all of them.

    python -m tools.crowd_prior_cv --mapping .../mapping.csv --detections .../detection_counts.csv.gz

2026-12-13 (crowd-dataset/crowd mapping of that day, 76,557 held-out videos): the deviance is lowest at 5 minutes for
bicycles, 10 for persons and buses, 20 for cars and motorcycles and about 60 for trucks; 120 (the old prior for every
class) was worse for every class. Limits: a held-out video shares its locality's channels and routes, so this
measures how well a place's footage predicts more footage of it, not its streets' true traffic.
"""
import argparse
import csv
import gzip
import math
from collections import defaultdict

try:
    from tools.crowd_table import _nested, _processed_s
except ImportError:          # run as python tools/crowd_prior_cv.py
    from crowd_table import _nested, _processed_s

COLUMNS = ("Persons", "Cars", "Bicycles", "Motorcycles", "Buses", "Trucks")
PRIORS = (0, 1, 2, 5, 10, 20, 30, 60, 120, 240)


def videos(mapping, detections):
    """{(iso3, locality id): [[minutes, tracks per class...] per video]}."""
    det = {}
    with gzip.open(detections, "rt") as f:
        for r in csv.DictReader(f):
            det[(r["video"], int(r["start"]))] = [int(r.get(c) or 0) for c in COLUMNS]
    per = defaultdict(lambda: [0.0] + [0] * len(COLUMNS))
    with open(mapping, encoding="utf-8") as f:
        for row in csv.DictReader(f):
            vids, starts, ends = _nested(row["videos"]), _nested(row["start_time"]), _nested(row["end_time"])
            for i, v in enumerate(vids):
                for s, e in zip(starts[i] if i < len(starts) else [], ends[i] if i < len(ends) else []):
                    c = det.get((v, int(s)))
                    m = _processed_s(int(s), int(e)) / 60.0
                    if c is None or m <= 0:
                        continue
                    x = per[(row["iso3"], row["id"], v)]
                    x[0] += m
                    for j, n in enumerate(c):
                        x[j + 1] += n
    out = defaultdict(list)
    for (iso, lid, _), x in per.items():
        out[(iso, lid)].append(x)
    return out


def _dev(y, mu):
    mu = max(mu, 1e-9)
    return 2.0 * ((y * math.log(y / mu) if y > 0 else 0.0) - (y - mu))


def deviance(locs, priors=PRIORS, min_minutes=2.0):
    """({prior: [deviance per class]}, held-out videos)."""
    country = defaultdict(lambda: [0.0] + [0] * len(COLUMNS))
    for (iso, _), vs in locs.items():
        for x in vs:
            for j, v in enumerate(x):
                country[iso][j] += v
    res = {p: [0.0] * len(COLUMNS) for p in priors}
    n = 0
    for (iso, _), vs in locs.items():
        if len(vs) < 2:
            continue
        for h, held in enumerate(vs):
            if held[0] < min_minutes:
                continue
            rest = [x for i, x in enumerate(vs) if i != h]
            m = sum(x[0] for x in rest)
            cn = [country[iso][j] - held[j] for j in range(len(COLUMNS) + 1)]
            if cn[0] <= 0:
                continue
            n += 1
            for p in priors:
                for j in range(len(COLUMNS)):
                    r = (sum(x[j + 1] for x in rest) + p * cn[j + 1] / cn[0]) / (m + p)
                    res[p][j] += _dev(held[j + 1], r * held[0])
    return res, n


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--mapping", required=True)
    ap.add_argument("--detections", required=True)
    a = ap.parse_args()
    res, n = deviance(videos(a.mapping, a.detections))
    print(f"held-out videos: {n}")
    for p, d in res.items():
        print(f"prior_min {p:4d}: " + "  ".join(f"{c} {v:,.0f}" for c, v in zip(COLUMNS, d)))
    print("best: " + ", ".join(f"{c} {min(res, key=lambda p: res[p][j])}" for j, c in enumerate(COLUMNS)))


if __name__ == "__main__":
    main()
