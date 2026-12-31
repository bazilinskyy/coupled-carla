"""Boats in CROWD's dashcam footage, city by city: coupledcarla/data/crowd_boats.json (canals.py reads it).

    python tools/crowd_boats.py --bbox DIR --mapping mapping.csv

DIR holds the detections of the CROWD dataset, a CSV for each stretch of a video (VIDEO_START_FPS.csv; columns class,
..., track id as the 6th, confidence as the 7th), mapping.csv the cities with their videos. For each city of PLACES a random sample
of the stretches filmed within 20 km of its centre is read (--files at most, for --seconds in all). A tracked boat (COCO's
class 8) counts when it was seen for half a second or longer at a confidence of 0.7 or more. That is how many boats a
driver there comes to see in an hour, moored ones too, not how many sail past a bridge: CROWD does not tell the two apart.
"""
import argparse
import ast
import collections
import csv
import json
import math
import random
import re
import time
from pathlib import Path

OUT = Path(__file__).resolve().parent.parent / "coupledcarla" / "data" / "crowd_boats.json"
BOAT, CONFIDENCE, NEAR_KM, LEAST_S = "8", 0.7, 20.0, 60
PLACES = {
    "Rotterdam": (51.92, 4.48), "Delft": (52.01, 4.36), "Amsterdam": (52.37, 4.9), "Singapore": (1.27, 103.83),
    "Hong Kong": (22.3, 114.17), "Istanbul": (41.02, 28.97), "Venice": (45.44, 12.33), "Genoa": (44.41, 8.93),
    "Barcelona": (41.36, 2.17), "Marseille": (43.3, 5.37), "Southampton": (50.9, -1.4), "Gothenburg": (57.7, 11.95),
    "Copenhagen": (55.69, 12.6), "Oslo": (59.9, 10.74), "Bergen": (60.39, 5.32), "Stockholm": (59.32, 18.07),
    "Helsinki": (60.16, 24.95), "Piraeus": (37.94, 23.64), "Lisbon": (38.7, -9.15), "Yokohama": (35.45, 139.64),
    "Kobe": (34.68, 135.2), "Vancouver": (49.29, -123.11), "Seattle": (47.6, -122.34), "San Francisco": (37.8, -122.4),
    "New York": (40.69, -74.02), "New Orleans": (29.95, -90.06), "Miami": (25.77, -80.17), "Rio de Janeiro": (-22.89, -43.18),
    "Buenos Aires": (-34.6, -58.36), "Cape Town": (-33.9, 18.43), "Alexandria": (31.2, 29.88), "Dubai": (25.27, 55.3),
    "Mumbai": (18.94, 72.84), "Bangkok": (13.7, 100.57), "Ho Chi Minh": (10.77, 106.71), "Manila": (14.59, 120.96),
    "Melbourne": (-37.83, 144.92), "Wellington": (-41.28, 174.78), "Hamburg": (53.54, 9.97), "Antwerp": (51.23, 4.4),
    "Busan": (35.10, 129.05), "Shanghai": (31.24, 121.49), "Durban": (-29.87, 31.03), "Valparaiso": (-33.04, -71.63),
    "Halifax": (44.65, -63.57), "Auckland": (-36.84, 174.78), "Juneau": (58.3, -134.41), "Santos": (-23.93, -46.32),
    "Valletta": (35.89, 14.52),
    # far from the sea and without canals: what the detector makes of other things
    "Madrid": (40.42, -3.7), "Munich": (48.14, 11.58), "Denver": (39.74, -104.99), "Eindhoven": (51.44, 5.48)}


def boats_in(path, fps):
    """How many tracked boats a file of detections shows for half a second or longer."""
    seen = collections.Counter()
    with open(path) as f:
        for line in f:
            if line.startswith(BOAT + ","):
                p = line.split(",")
                if float(p[6]) >= CONFIDENCE:
                    seen[p[5]] += 1
    return sum(n >= fps / 2 for n in seen.values())


def stretches(mapping, folder):
    """{place: [(file, hours, fps)]} of the footage within NEAR_KM of each place."""
    files = collections.defaultdict(list)
    for f in sorted(Path(folder).iterdir()):
        m = re.match(r"(.+)_(\d+)_(\d+)\.csv$", f.name)
        if m:
            files[m[1]].append((int(m[2]), float(m[3]), f))
    out = collections.defaultdict(list)
    csv.field_size_limit(10 ** 9)
    with open(mapping) as fh:
        for r in csv.DictReader(fh):
            try:
                lat, lon = float(r["lat"]), float(r["lon"])
                starts, ends = ast.literal_eval(r["start_time"]), ast.literal_eval(r["end_time"])
            except (ValueError, SyntaxError):
                continue
            for place, (x, y) in PLACES.items():
                if math.hypot((lat - x) * 110.6, (lon - y) * 111.3 * math.cos(math.radians(x))) >= NEAR_KM:
                    continue
                for video, ss, ee in zip(r["videos"].strip("[]").split(","), starts, ends):
                    for s, e in zip(ss, ee):
                        out[place] += [(f, (e - s) / 3600.0, fps) for t, fps, f in files.get(video.strip(), ())
                                       if t == s and e - s > LEAST_S]
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--bbox", required=True, help="the folder of CROWD's detections")
    ap.add_argument("--mapping", required=True, help="CROWD's mapping.csv")
    ap.add_argument("--files", type=int, default=40, help="at most so many files of a city")
    ap.add_argument("--seconds", type=float, default=85.0, help="stop reading after this long")
    ap.add_argument("--seed", type=int, default=2)
    args = ap.parse_args(argv)
    rng, t0 = random.Random(args.seed), time.time()
    found = stretches(args.mapping, args.bbox)
    got = {n: {"footage_h": round(sum(w[1] for w in found[n]), 1), "files": 0, "hours": 0.0, "boats": 0,
               "files_with_boats": 0} for n in PLACES}
    for n in found:
        rng.shuffle(found[n])
    for i in range(args.files):                 # a file of every city in turn: all get their share of the time
        for n in PLACES:
            if i < len(found[n]) and time.time() - t0 < args.seconds and found[n][i][0].stat().st_size < 80e6:
                path, hours, fps = found[n][i]
                boats, g = boats_in(path, fps), got[n]
                g["files"], g["hours"], g["boats"] = g["files"] + 1, g["hours"] + hours, g["boats"] + boats
                g["files_with_boats"] += boats > 0
    for g in got.values():
        g["hours"] = round(g["hours"], 1)
    OUT.write_text(json.dumps({
        "source": "CROWD dashcam dataset (detections of COCO class 8, boat), a random sample of its files within 20 km of "
                  f"each city's centre; tools/crowd_boats.py, seed {args.seed}", "counted": time.strftime("%Y-%m-%d"),
        "rule": "a tracked boat counts when seen for half a second or longer with confidence 0.7 or more",
        "places": dict(sorted(got.items()))}, indent=1, ensure_ascii=False) + "\n")
    for n, g in sorted(got.items(), key=lambda kv: -kv[1]["boats"] / max(kv[1]["hours"], 0.01)):
        print(f"{n:15s} {g['boats']:4d} boats in {g['hours']:5.1f} h = {g['boats'] / max(g['hours'], 0.01):4.1f} an hour "
              f"({g['files_with_boats']} of {g['files']} files)")


if __name__ == "__main__":
    main()
