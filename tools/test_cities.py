"""Smoke-test every city: a short headless autopilot trial each, results as a Markdown table.

    python tools/test_cities.py [--duration 40] [--only lyon] [--host "lin5080-2, RTX 5080"] > docs/city_tests.md
    python tools/test_cities.py --report-only > docs/city_tests.md    # the table from the trials already in logs/

A city whose map is not built (maps/<slug>/meta.json) gets a row "no map" and the others go on.
A view is saved every 10 s with --light-frames (its own size, rendered only then): the default capture camera
(2x at 10 Hz) costs ~60 ms per tick on these maps, so the real-time factor would measure the camera.
"""
import argparse
import json
import os
import platform
import signal
import subprocess
import sys
import time
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from coupledcarla.cities import flag  # noqa: E402


def run_one(exp, log_path, duration):
    with open(log_path, "w") as log_file:   # a file, not a pipe: an orphaned server cannot block us
        proc = subprocess.Popen([sys.executable, "-m", "coupledcarla.run", str(exp), "--trial", "0", "--input",
                                 "autopilot", "--headless", "--view", "chase", "--duration",
                                 str(duration), "--frames-every", "10", "--light-frames"], cwd=ROOT, stdout=log_file,
                                stderr=subprocess.STDOUT, start_new_session=True)
        try:
            proc.wait(timeout=duration * 5 + 240)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)
            proc.wait()
            log_file.write("\nTIMEOUT\n")
        # the CARLA server runs in its own process group
        subprocess.call(["pkill", "-9", "-f", "(CarlaUE4|CarlaUnreal)-Linux-Shipping.*carla-rpc-port=2000"])
        time.sleep(5)
    return proc


def height_source(meta):
    """Where a map's building heights come from: its national source (scenery.building_records), else Overture, else
    OSM."""
    return next((k for k in ("3dbag", "bdtopo", "nyc", "plateau", "overture", "osm") if k in meta.get("sources", {})),
                "osm")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--duration", type=float, default=40)
    ap.add_argument("--only", action="append")
    ap.add_argument("--host", default=platform.node(), help="the machine named in the table's heading")
    ap.add_argument("--report-only", action="store_true", help="no trials: the table from the latest ones in logs/")
    args = ap.parse_args()
    cat = yaml.safe_load((ROOT / "experiments" / "cities.yaml").read_text())
    exps = [("eindhoven_centre", ROOT / "experiments" / "eindhoven_centre.yaml", f"{flag('Netherlands')}&nbsp;Eindhoven",
             "Europe", "medium", "right")]
    for c in cat["cities"]:
        exps.append((c["slug"], ROOT / "experiments" / "cities" / f"{c['slug']}.yaml",
                     (f"{flag(c.get('country'))} {c['name']}".strip()).replace(" ", "&nbsp;"), c["continent"], c["size"], c["drive"]))
    rows = []
    for slug, exp, name, continent, size, drive in exps:
        if args.only and slug not in args.only:
            continue
        t0 = time.time()
        log_path = ROOT / "logs" / f"test_{slug}.log"
        log_path.parent.mkdir(exist_ok=True)
        if not (ROOT / "maps" / slug / "meta.json").exists():
            rows.append([name, continent, size, drive] + ["–"] * 12 + ["no map"])
            print(f"{slug}: no map (maps/{slug}/meta.json)", file=sys.stderr, flush=True)
            continue
        returncode = None
        if not args.report_only:
            for attempt in range(2):   # CARLA 0.9.16 now and then segfaults while starting: try once more
                proc = run_one(exp, log_path, args.duration)
                if "waiting for the simulator" not in log_path.read_text(errors="replace"):
                    break
                print(f"{slug}: the CARLA server crashed at start, retrying", file=sys.stderr, flush=True)
            returncode = proc.returncode
        out = log_path.read_text(errors="replace") if log_path.exists() else ""
        trials = sorted((ROOT / "logs" / slug).glob("*_trial0"))
        sfile = trials[-1] / "summary.json" if trials else None
        summary = json.loads(sfile.read_text()) if sfile and sfile.exists() else {}
        meta = json.loads((ROOT / "maps" / slug / "meta.json").read_text())
        events = (trials[-1] / "events.csv").read_text() if trials and (trials[-1] / "events.csv").exists() else ""
        ok = returncode in (0, None) and summary.get("sim_s", 0) >= args.duration - 0.5 and "TIMEOUT" not in out
        elev = meta.get("elevation") or {}
        relief = f"{elev['max_m'] - elev['min_m']:.0f}" if elev else "–"
        heights = height_source(meta)
        scen = sum(v for k, v in (meta.get("scenery") or {}).items()
                   if k in ("building", "landmark", "tree", "bush", "lamp", "furniture", "sign", "ground", "water"))
        tr = meta.get("transit") or {}
        bus = f"{tr['refs']} ({tr['with_timetable']})" if tr.get("refs") else "–"
        rows.append([name, continent, size, drive, meta["xodr"]["lane_links"], meta.get("buildings", 0), heights,
                     relief, scen, bus,
                     summary.get("sumo_vehicles_spawned", "–"), summary.get("rtf", "–"),
                     events.count(";left_road;"), events.count(";stuck;"),
                     events.count(";reset_to_lane;") + events.count(";respawn;"),
                     summary.get("collisions", "–"),
                     "ok" if ok else "FAILED"])
        print(f"{slug}: {rows[-1][-1]} in {time.time() - t0:.0f}s", file=sys.stderr, flush=True)
        if not ok:
            print(out[-2500:], file=sys.stderr)
    print(f"Smoke test, {time.strftime('%Y-%m-%d')}: {args.duration:.0f} s headless autopilot trial per map, "
          f"CARLA 0.9.16 at Epic, 50 Hz, on {args.host}, with the real-world "
          "scenery, terrain and bus lines; a view saved every 10 s by a light camera (--light-frames).\n")
    print("| Map | Continent | Size | Traffic | Lane links | Buildings | Building heights | Relief (m) "
          "| Scenery meshes | Bus lines (with timetable) | SUMO vehicles shown | Real-time factor | Left road | Stuck | Put back on lane "
          "| Collisions | Result |")
    print("|" + "---|" * 17)
    for r in rows:
        print("| " + " | ".join(str(x) for x in r) + " |")


if __name__ == "__main__":
    main()
