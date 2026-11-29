"""Near misses between road users in trial logs: cars, buses, bikes and walkers passing too close at speed or closing
in with a short time to collision (coupledcarla/clipcheck.interactions; the clip QA blocks a clip with one in view).

    python tools/interaction_check.py logs/video_twin_tue_campus/20261129-021825_trial0        # one trial
    python tools/interaction_check.py --logs ~/cc58/main45/logs ~/cc58/main46d/logs           # every trial under them
    python tools/interaction_check.py <trial> --all-times      # the whole trial, not only the film's window (+-1 s)
    python tools/interaction_check.py <trial> --json out.json

Per trial: the film's window (film/film.json; the whole trial without a film or with --all-times), the conflicts
as episodes (pair, classes, closest clearance, relative speed, time to collision) and whether the film camera saw
them (its frustum within 80 m, film/<camera>/camera.csv). Reads frames.csv as it goes (the busy twins log 2-3 million
rows). No CARLA, no SUMO.
"""
import argparse
import bisect
import csv
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from coupledcarla import clipcheck, drivers  # noqa: E402


def film_window(trial):
    """(start, end, camera name, fov) of the trial's film, or None."""
    try:
        f = json.loads((Path(trial) / "film" / "film.json").read_text())
        cam = next(iter(f.get("cameras") or {"main": {}}))
        return float(f["start_s"]), float(f["start_s"]) + float(f["frames"]) / float(f["fps"]), cam, 90.0
    except (OSError, ValueError, KeyError, StopIteration):
        return None


def samples(frames_csv, t0, t1, every_s=clipcheck.CONFLICT_SAMPLE_S):
    """(t, {id: row}) every every_s of trial time between t0 and t1, streamed from frames.csv."""
    cur_t, rows, last = None, {}, -1e9
    with open(frames_csv, newline="") as f:
        for r in csv.DictReader(f, delimiter=";"):
            t = float(r["timestamp"])
            if t < t0:
                continue
            if t > t1:
                break
            if cur_t is not None and t != cur_t:
                if cur_t - last >= every_s - 1e-6:
                    yield cur_t, rows
                    last = cur_t
                rows = {}
            cur_t = t
            rows[r["actor_id"]] = {"kind": r["kind"], "role": r["role"], "type": r["type_id"], "x": float(r["pos_x"]),
                                   "y": float(r["pos_y"]), "z": float(r["pos_z"]), "yaw": float(r["rot_yaw"])}
    if cur_t is not None and rows:
        yield cur_t, rows


def check(trial, all_times=False):
    trial = Path(trial)
    win = film_window(trial)
    t0, t1 = (-1.0, 1e9) if (all_times or win is None) else (win[0] - 1.0, win[1] + 1.0)
    sizes = dict(drivers.sizes("1.0"))
    sizes.update(drivers.sizes())
    found = clipcheck.interactions(samples(trial / "frames.csv", t0, t1), sizes, drivers.MAX_WIDTH)
    cam = []
    if win is not None and (trial / "film" / win[2] / "camera.csv").exists():
        cam = clipcheck.read_camera(trial / "film" / win[2] / "camera.csv")
    cam_t = [c[0] for c in cam]

    def seen(t, x, y):
        if not cam:
            return None
        i = min(max(0, bisect.bisect_left(cam_t, t)), len(cam) - 1)
        return abs(cam[i][0] - t) < 0.1 and clipcheck.in_view(cam[i], x, y, win[3])
    eps = []
    for t, t_e, key, d in clipcheck._episodes(found, 0.5, lambda d: -d["gap"]):
        in_win = win is not None and win[0] <= t_e and t <= win[1]
        eps.append({"t": round(t, 2), "t_end": round(t_e, 2), "pair": list(key), "classes": list(d["classes"]),
                    "why": d["why"], "gap": d["gap"], "rel_kmh": round(d["rel"] * 3.6), "ttc": d["ttc"],
                    "in_window": in_win, "in_view": seen(t, d["x"], d["y"]), "x": round(d["x"], 1),
                    "y": round(d["y"], 1)})
    return {"trial": str(trial), "window": None if win is None else [win[0], win[1]], "conflicts": eps}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0], epilog=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("trials", nargs="*")
    ap.add_argument("--logs", nargs="*", default=[], help="folders searched for */*_trial* with a frames.csv")
    ap.add_argument("--all-times", action="store_true")
    ap.add_argument("--json")
    a = ap.parse_args(argv)
    trials = [Path(t) for t in a.trials]
    for d in a.logs:
        trials += sorted(p.parent for p in Path(d).expanduser().glob("*/*_trial*/frames.csv"))
    reports, bad = [], 0
    for tr in trials:
        rep = check(tr, a.all_times)
        reports.append(rep)
        seen = [e for e in rep["conflicts"] if e["in_window"] and e["in_view"] is not False]
        bad += bool(seen)
        print(f"{tr}: window {rep['window']}, {len(rep['conflicts'])} conflicts, {len(seen)} in the window and view")
        for e in rep["conflicts"]:
            flag = "VIEW" if e["in_window"] and e["in_view"] else ("win " if e["in_window"] else "    ")
            how = (f"passed with {e['gap']:.2f} m at {e['rel_kmh']} km/h" if e["why"] == "pass" else
                   f"TTC {e['ttc']:.2f} s at {e['gap']:.2f} m ({e['rel_kmh']} km/h)")
            print(f"  [{flag}] {e['t']:7.2f}-{e['t_end']:<7.2f} {'-'.join(e['classes']):12s} {e['pair'][0]:>6s} "
                  f"{e['pair'][1]:>6s}  {how}  at ({e['x']}, {e['y']})", flush=True)
    if a.json:
        Path(a.json).write_text(json.dumps(reports, indent=1))
    return 1 if bad else 0


if __name__ == "__main__":
    raise SystemExit(main())
