"""How walkers keep their distance in a trial: bodies overlapping, touching, walking through each other, groups'
spacing, sudden turns, U-turns, sliding and walkers inside parked bicycles or cars (coupledcarla/walkerspace.py).

  python -m tools.walker_spacing logs/video_twin_salamanca/<trial> [more trials] [--camera main] [--film-only]
         [--json out.json]

With a film camera (film/<camera>/camera.csv) the "view_" measures count walkers in its field of view; --film-only
measures the filmed window only. No CARLA needed.
"""
import argparse
import csv
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from coupledcarla import walkerspace  # noqa: E402

PARKED = {"bicycle": (0.9, 0.3), "car": (2.2, 0.9)}      # half length, half width of a parked bicycle / car


def obstacles(trial):
    p = Path(trial) / "parked.csv"
    out = []
    if not p.exists():
        return out
    with open(p, newline="") as f:
        for r in csv.DictReader(f, delimiter=";"):
            hl, hw = PARKED.get(r.get("kind"), PARKED["car"])
            out.append((float(r["x"]), float(r["y"]), float(r["yaw"]), hl, hw))
    return out


def film_window(trial):
    p = Path(trial) / "film" / "film.json"
    try:
        f = json.loads(p.read_text())
        if f.get("segments"):           # a clip with jump cuts (film.py segments): its first to its last second
            return float(f["segments"][0][0]), float(f["segments"][-1][1])
        t0 = float(f.get("start_s", 0.0))
        return t0, t0 + float(f.get("frames", 0)) / float(f.get("fps", 25.0))
    except (OSError, ValueError):
        return None, None


def fov_of(trial, camera):
    try:
        import yaml
        cfg = yaml.safe_load((Path(trial) / "config.yaml").read_text()) or {}
    except Exception:  # noqa: BLE001
        return 90.0
    film = cfg.get("film") or {}
    cams = ([film["camera"]] if film.get("camera") else []) + list(film.get("cameras") or [])
    c0 = next((c for c in cams if c.get("name", "main") == camera), cams[0] if cams else {})
    return float(c0.get("fov", film.get("fov", 90.0)))


def run(trial, camera="main", film_only=False):
    trial = Path(trial)
    t0 = t1 = None
    if film_only:
        t0, t1 = film_window(trial)
    samples = walkerspace.read_walkers(trial / "frames.csv", t0, t1)
    cam_p = trial / "film" / camera / "camera.csv"
    cam = walkerspace.read_camera(cam_p) if cam_p.exists() else None
    m = walkerspace.measure(samples, cam=cam, fov=fov_of(trial, camera), obstacles=obstacles(trial))
    m.update(walkerspace.stuck(samples, cam=cam, fov=fov_of(trial, camera),
                               intents=walkerspace.read_intents(trial / "walker_intents.csv")))
    m["trial"] = str(trial)
    return m


KEYS = ["walker_min", "view_walker_min", "overlap_s_per_walker_min", "overlap_episodes", "through_episodes",
        "contact_s_per_walker_min", "view_overlap_pair_s", "view_overlap_episodes", "nn_moving_p05",
        "nn_moving_p50", "group_pair_d_p10", "group_pair_d_p50", "group_pair_under_0_5", "slide_share",
        "sudden_turns_per_walker_min", "uturns", "inside_obstacle_episodes", "stuck_walkers", "view_stuck_walkers",
        "stuck_s"]


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("trials", nargs="+")
    ap.add_argument("--camera", default="main")
    ap.add_argument("--film-only", action="store_true")
    ap.add_argument("--json")
    a = ap.parse_args(argv)
    out = []
    for t in a.trials:
        m = run(t, a.camera, a.film_only)
        out.append(m)
        print(m["trial"])
        for k in KEYS:
            print(f"  {k:30s} {m.get(k)}")
        for row in m.get("worst_overlaps", [])[:5]:
            print(f"  overlap t={row[0]} for {row[1]} s: {row[2]} / {row[3]}")
        for row in m.get("stuck_list", [])[:6]:
            print(f"  stuck {row}")
        for row in m.get("uturn_list", [])[:6]:
            print(f"  U-turn {row}")
    if a.json:
        Path(a.json).write_text(json.dumps(out, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
