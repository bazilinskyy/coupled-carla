"""Which side jumped: SUMO or the step into CARLA? For a SUMO-driven vehicle, its pose in CARLA (frames.csv) beside
SUMO's own (sumo/sumo_fcd.xml.gz, every 0.1 s, with lat/lon) around a moment, from a trial's logs; no CARLA.

    python tools/pose_jump.py logs/<experiment>/<trial> --actor 65310 --at 125.5        # by CARLA actor id
    python tools/pose_jump.py logs/<experiment>/<trial> --sumo car171 --at 125.5        # by SUMO vehicle id
    python tools/pose_jump.py logs/<experiment>/<trial> --jumps                         # every clip-QA jump

Each 0.1 s step: how far the car moved in CARLA and in SUMO, and the heading each logged. A step where CARLA moved
far more than SUMO (or turned where SUMO did not) is the bridge's or CARLA's doing; one where SUMO moved too is
SUMO's (a teleport, a lane change at a junction, a reinsertion). SUMO's position is the front bumper and CARLA's
the car's centre, so the two tracks are about half a car apart: the steps are compared, not the positions.
"""
import argparse
import csv
import gzip
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from coupledcarla import clipcheck  # noqa: E402

STEP_S = 0.1            # SUMO's fcd period (traffic.py device.fcd.period)
FAR_M = 1.0             # a step this much longer in one than in the other is that one's jump
TURN_DEG = 30.0         # a heading change this much larger in one than in the other


def metres(lat, lon, lat0, lon0):
    """(east, north) m of (lat, lon) from (lat0, lon0) (local flat earth: fine over a few hundred metres)."""
    k = 111_320.0
    return (lon - lon0) * k * math.cos(math.radians(lat0)), (lat - lat0) * k


def read_fcd(path, vid, t0, t1):
    """[(t, lat, lon, heading deg from north)] of SUMO vehicle vid for t0 <= t <= t1."""
    out, t = [], None
    with gzip.open(path, "rt") as f:
        for ev, el in ET.iterparse(f, events=("start", "end")):
            if ev == "start" and el.tag == "timestep":
                t = float(el.get("time"))
            elif ev == "end" and el.tag == "vehicle" and t is not None and t0 <= t <= t1 and el.get("id") == vid:
                out.append((t, float(el.get("y")), float(el.get("x")), float(el.get("angle"))))
            elif ev == "end" and el.tag == "timestep":
                el.clear()
                if t is not None and t > t1:
                    break
    return out


def read_carla(path, aid, t0, t1):
    """[(t, lat, lon, heading deg from north)] of CARLA actor aid for t0 <= t <= t1 (CARLA yaw: from x = east,
    clockwise seen from above, y south: heading = yaw + 90)."""
    out = []
    with open(path, newline="") as f:
        for r in csv.DictReader(f, delimiter=";"):
            if r["actor_id"] != aid:
                continue
            t = float(r["timestamp"])
            if t0 <= t <= t1:
                out.append((t, float(r["lat"]), float(r["lon"]), (float(r["rot_yaw"]) + 90.0) % 360.0))
    return out


def turn(a, b):
    return abs((b - a + 180.0) % 360.0 - 180.0)


def compare(carla_track, sumo_track, step=STEP_S):
    """[(t, carla step m, sumo step m, carla turn deg, sumo turn deg, verdict)] on SUMO's 0.1 s grid: CARLA sampled
    at its tick nearest each SUMO time (within half a step). verdict: "" | "carla" | "sumo" | "both"."""
    if not carla_track or not sumo_track:
        return []
    lat0, lon0 = sumo_track[0][1], sumo_track[0][2]
    out, prev = [], None
    j = 0
    for t, la, lo, hd in sumo_track:
        while j + 1 < len(carla_track) and abs(carla_track[j + 1][0] - t) <= abs(carla_track[j][0] - t):
            j += 1
        c = carla_track[j]
        if abs(c[0] - t) > step / 2:
            prev = None
            continue
        s_xy, c_xy = metres(la, lo, lat0, lon0), metres(c[1], c[2], lat0, lon0)
        if prev is not None:
            ps, pc, phs, phc = prev
            ds, dc = math.dist(s_xy, ps), math.dist(c_xy, pc)
            ts, tc = turn(phs, hd), turn(phc, c[3])
            c_odd = dc - ds > FAR_M or tc - ts > TURN_DEG
            s_odd = ds > FAR_M + 30.0 * step or ts > TURN_DEG       # SUMO itself: farther than 30 m/s allows
            verdict = "both" if c_odd and s_odd else "carla" if c_odd else "sumo" if s_odd else ""
            out.append((t, dc, ds, tc, ts, verdict))
        prev = (s_xy, c_xy, hd, c[3])
    return out


def report(trial, aid, vid, at, window, out=print):
    t0, t1 = at - window, at + window
    rows = compare(read_carla(trial / "frames.csv", aid, t0, t1), read_fcd(trial / "sumo" / "sumo_fcd.xml.gz", vid,
                                                                           t0, t1))
    if not rows:
        out(f"actor {aid} / SUMO {vid}: no poses in both logs between {t0:.1f} and {t1:.1f} s")
        return []
    out(f"actor {aid} = SUMO {vid}, {t0:.1f}-{t1:.1f} s: step m (CARLA / SUMO), turn deg (CARLA / SUMO)")
    for t, dc, ds, tc, ts, v in rows:
        out(f"  {t:8.2f}  {dc:6.2f} / {ds:6.2f}   {tc:6.1f} / {ts:6.1f}  {('<- ' + v) if v else ''}")
    odd = {v for *_, v in rows if v}
    out("  verdict: " + (", ".join(sorted(odd)) if odd else "no jump in either: both tracks move smoothly"))
    return rows


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("trial", type=Path)
    ap.add_argument("--actor", help="CARLA actor id")
    ap.add_argument("--sumo", help="SUMO vehicle id")
    ap.add_argument("--at", type=float, help="trial time, s")
    ap.add_argument("--window", type=float, default=1.5, help="seconds either side (default 1.5)")
    ap.add_argument("--jumps", action="store_true", help="every jump clip QA finds in the trial's frames")
    a = ap.parse_args(argv)
    ids = clipcheck.sumo_ids(a.trial / "events.csv")          # {sumo id: actor id}
    back = {v: k for k, v in ids.items()}
    todo = []
    if a.jumps:
        frames = clipcheck.read_frames(a.trial / "frames.csv", 0.0, 1e9)
        prev = {}
        for t in sorted(frames):
            for aid, r in frames[t].items():
                p = prev.get(aid)
                if p and aid in back:
                    dt = t - p[0]
                    d = math.hypot(r["x"] - p[1]["x"], r["y"] - p[1]["y"])
                    if 0 < dt <= 0.2 and d > max(r["speed"], p[1]["speed"]) * dt + clipcheck.JUMP_MARGIN:
                        todo.append((aid, back[aid], t))
                prev[aid] = (t, r)
        if not todo:
            print("no jump of a SUMO-driven vehicle in the trial's frames")
    else:
        if a.at is None or not (a.actor or a.sumo):
            ap.error("give --at and --actor or --sumo, or --jumps")
        aid = a.actor or ids.get(a.sumo)
        vid = a.sumo or back.get(a.actor)
        if aid is None or vid is None:
            ap.error(f"no spawn event links {a.actor or a.sumo} to a {'SUMO vehicle' if a.actor else 'CARLA actor'}")
        todo.append((aid, vid, a.at))
    for aid, vid, t in todo:
        report(a.trial, aid, vid, t, a.window)
    return 0


if __name__ == "__main__":
    sys.exit(main())
