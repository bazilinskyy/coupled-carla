"""QA of demo clips before they are published: what in a clip's trial would look wrong on screen (coupledcarla/clipcheck.py).

    python tools/clip_check.py eindhoven_rush_hour [more clips]   # the trials of videos/work/<clip>/run.json
    python tools/clip_check.py --all                              # every clip of clips.yaml with a work dir
    python tools/clip_check.py --trial logs/x/2026..._trial0 --start 100 --duration 20 [--camera main]
    python tools/clip_check.py ... --json qa.json                 # the full reports as well
    python tools/clip_check.py twin_shibuya --frames [--sheets DIR]   # + the frame QA of the kept frames

Per clip: overlapping vehicle or walker bodies, vehicles inside buildings, swerves (lateral acceleration beyond human
driving, heading jumps), position jumps and pop-ins in view, SUMO teleports and collisions, camera jitter, with the
trial times of each and whether they fall into the camera window and view. Exit status 1 when a clip has a blocking
problem (make_videos.py refuses to encode it without --force). Station clips are checked around their views'
participants. No CARLA, no SUMO: reads the logs only. Each problem in the window also gets the clip's frame
number. --frames adds the frame QA (coupledcarla/clipframes.py) on the clip's kept frames: pops (objects, levels of
detail, teleports), flicker and shimmer, exposure jumps, frozen frames, with a contact sheet per problem (--sheets).
"""
import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))

from coupledcarla import clipcheck  # noqa: E402


def clip_args(clip):
    """check_trial keyword arguments of a clip spec (make_videos.load_clips); a clip's `qa: {max_still_share}` lets
    a clip about waiting (a car at a red light) stand longer."""
    extra = {k: float(v) for k, v in (clip.get("qa") or {}).items() if k in ("max_still_share",)}
    if clip["kind"] == "film":
        cam = clip.get("camera") or clip["cameras"][0]
        return {"camera": cam.get("name", "main"), **extra}
    return {"camera": None, "viewers": tuple(v["role"] for v in clip["stations"]["views"]), **extra}


def film_start(trial, default):
    """The trial time the film's first frame was kept at (film.json: later than start_s when the camera waited for
    its vehicle to get onto its road), else default."""
    try:
        return float(json.loads((Path(trial) / "film" / "film.json").read_text())["start_s"])
    except (OSError, ValueError, KeyError, TypeError):
        return float(default)


def map_dir_of(trial, root=ROOT):
    try:
        import yaml
        cfg = yaml.safe_load((Path(trial) / "config.yaml").read_text()) or {}
        name = (cfg.get("map") or {}).get("name")
        if name:
            for base in (root, Path(trial).resolve().parents[2]):
                if (base / "maps" / name).is_dir():
                    return base / "maps" / name
    except (OSError, ValueError, IndexError):
        pass
    return None


def add_frame_numbers(rep, t0, fps):
    """Each problem in the window gets the clip frame it starts at (frame 0 = t0)."""
    for p in rep.get("problems") or []:
        if p.get("in_window"):
            p["frame"] = max(0, int(round((max(p["t"], t0) - t0) * fps)))
    return rep


def frames_dir_of(clip, work, trial):
    """The folder of the frames the encoder reads (film: the first camera's, or the cut; stations: the grid)."""
    wd = Path(work) / clip["name"]
    if clip["kind"] != "film":
        return wd / "composite"
    if clip.get("edit") == "cut" and len(clip.get("cameras") or []) > 1 and not clip.get("camera"):
        return wd / "cut"
    cam = clip.get("camera") or clip["cameras"][0]
    return Path(trial) / "film" / cam.get("name", "main")


def ignore_regions(clip):
    """The clip's frame_qa: ignore_regions as boxes (x0, y0, x1, y1) in fractions of the whole frame: where frame QA
    does not judge pops and flicker (clipframes.ignore_mask). Each entry is a box of the whole frame, or
    {view: ROLE, box: [x0, y0, x1, y1]} with the box in fractions of that station view, placed by the clip's
    stations layout (the views fill the grid row by row, as make_videos.compose_grid): a box in the passenger's view
    stays right when the layout changes. Views fixed to a car suit it: the eHMI drawn on the car's roof sits at one
    place in its passenger's picture. A dict entry may add t: [t0, t1] (trial seconds) to ignore its box only then:
    the eHMI in a walker's view while the car stands in front of her; the box comes back as (x0, y0, x1, y1, t0, t1)."""
    out = []
    st = clip.get("stations") or {}
    cols, rows = st.get("layout") or [1, 1]
    roles = [v.get("role") for v in st.get("views") or []]
    for e in (clip.get("frame_qa") or {}).get("ignore_regions") or []:
        if isinstance(e, dict):
            if e.get("view") not in roles:
                raise ValueError(f"{clip['name']}: frame_qa ignore_regions names view {e.get('view')!r}, "
                                 f"not one of {roles}")
            i = roles.index(e["view"])
            cx, cy = i % cols, i // cols
            x0, y0, x1, y1 = (float(v) for v in e["box"])
            out.append([(cx + x0) / cols, (cy + y0) / rows, (cx + x1) / cols, (cy + y1) / rows])
        else:
            out.append([float(v) for v in e])
        if isinstance(e, dict) and e.get("t") is not None:
            t = [float(v) for v in e["t"]]
            if len(t) != 2 or t[0] >= t[1]:
                raise ValueError(f"{clip['name']}: frame_qa ignore_regions t {e['t']} is not [t0, t1] with t0 < t1")
            out[-1] += t
    for b in out:
        if len(b) not in (4, 6) or not (0 <= b[0] < b[2] <= 1 and 0 <= b[1] < b[3] <= 1):
            raise ValueError(f"{clip['name']}: frame_qa ignore_regions box {b[:4]} is not x0 < x1, y0 < y1 "
                             f"within 0..1")
    return out


def frame_qa(clip, frames_dir, sheets=None, log=None):
    """The frame QA (clipframes.check_frames) of a clip's frames, with trial times from the clip's start, leaving out
    the clip's ignore_regions; contact sheets of the problems into `sheets` (blocking ones first)."""
    from coupledcarla import clipframes
    n = int(round(float(clip["duration_s"]) * float(clip["fps"])))
    cams = [] if clip.get("camera") else (clip.get("cameras") or [])
    cuts = clipframes.cut_starts(n, len(cams)) if clip.get("edit") == "cut" and len(cams) > 1 else None
    rep = clipframes.check_frames(frames_dir, n=n, fps=float(clip["fps"]), t0=float(clip["start_s"]), cuts=cuts,
                                  ignore=ignore_regions(clip))
    for line in clipframes.summary_lines(clip["name"], rep):
        (log or print)(line)
    if sheets and rep["problems"]:
        rep["sheets"] = clipframes.contact_sheets(frames_dir, rep, sheets, n=n)
    return rep


def check_clip(clip, work, root=ROOT):
    """(report, trial dir) of a clip from its run.json, or (None, reason)."""
    run = Path(work) / clip["name"] / "run.json"
    if not run.exists():
        return None, f"no {run}"
    rec = json.loads(run.read_text())
    trial = Path(rec["trial_dir"])
    if not (trial / "frames.csv").exists():
        return None, f"no frames.csv in {trial}"
    t0 = film_start(trial, clip["start_s"]) if clip["kind"] == "film" else float(clip["start_s"])
    dur = float(clip["duration_s"])
    cams = [] if clip.get("camera") else (clip.get("cameras") or [])
    if clip["kind"] == "film" and clip.get("edit") == "cut" and len(cams) > 1:
        # a clip cut between cameras: each camera over the share of the window it is on screen (make_videos'
        # cut_frames). Checked by the first camera alone, two bikes and a walker that left the road traffic 21 m
        # under the station camera at 81-84 s blocked the Hoek van Holland traffic clip while the crane was showing
        # (2026-12-14)
        args = clip_args(clip)
        parts = []
        for i, cam in enumerate(cams):
            a, b = t0 + dur * i / len(cams), t0 + dur * (i + 1) / len(cams)
            r = clipcheck.check_trial(trial, a, b, map_dir=map_dir_of(trial, root),
                                      **dict(args, camera=cam.get("name", "main")))
            for q in r["problems"]:
                q.setdefault("camera", cam.get("name", "main"))
            parts.append(r)
        counts = {}
        for r in parts:
            for k, v in (r.get("counts_in_window") or {}).items():
                counts[k] = counts.get(k, 0) + v
        rep = {"window": [t0, t0 + dur], "ok": all(r["ok"] for r in parts),
               "blocking": sum(r["blocking"] for r in parts), "counts_in_window": counts,
               "metrics": dict(parts[0]["metrics"],
                               by_camera={c.get("name", "main"): r["metrics"] for c, r in zip(cams, parts)}),
               "problems": sorted((q for r in parts for q in r["problems"]), key=lambda q: q.get("t", 0.0)),
               "cameras": [c.get("name", "main") for c in cams]}
    else:
        rep = clipcheck.check_trial(trial, t0, t0 + dur, map_dir=map_dir_of(trial, root), **clip_args(clip))
    rep["trial"] = str(trial)
    add_frame_numbers(rep, t0, float(clip.get("fps", 25)))
    return rep, trial


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0], epilog=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("clips", nargs="*")
    ap.add_argument("--all", action="store_true")
    ap.add_argument("--file", default=str(ROOT / "experiments" / "videos" / "clips.yaml"))
    ap.add_argument("--work", default=str(ROOT / "videos" / "work"))
    ap.add_argument("--trial", help="a trial folder instead of a clip")
    ap.add_argument("--start", type=float), ap.add_argument("--duration", type=float, default=20.0)
    ap.add_argument("--camera", default="main", help="--trial: the film camera's name ('' for none)")
    ap.add_argument("--json", help="write the reports here")
    ap.add_argument("--frames", action="store_true", help="also the frame QA of the clip's kept frames")
    ap.add_argument("--sheets", help="--frames: contact sheets of the frame problems into DIR/<clip>")
    a = ap.parse_args(argv)
    reports, bad = {}, []
    if a.trial:
        if a.start is None:
            ap.error("--trial needs --start")
        rep = clipcheck.check_trial(a.trial, a.start, a.start + a.duration, camera=a.camera or None,
                                    map_dir=map_dir_of(a.trial))
        reports[a.trial] = rep
        print("\n".join(clipcheck.summary_lines(a.trial, rep)))
        bad += [] if rep["ok"] else [a.trial]
    else:
        import make_videos
        clips = make_videos.load_clips(a.file)
        chosen = clips if a.all else [make_videos.find_clip(clips, n) for n in a.clips]
        for c in chosen:
            rep, trial = check_clip(c, a.work)
            if rep is None:
                if not a.all:
                    print(f"{c['name']}: skipped ({trial})")
                continue
            reports[c["name"]] = rep
            print("\n".join(clipcheck.summary_lines(c["name"], rep)), flush=True)
            bad += [] if rep["ok"] else [c["name"]]
            if a.frames:
                fdir = frames_dir_of(c, a.work, trial)
                if not (fdir / "000000.jpg").exists():
                    print(f"{c['name']}: no frames in {fdir}")
                    continue
                c = dict(c, start_s=film_start(trial, c["start_s"]) if c["kind"] == "film" else c["start_s"])
                fr = frame_qa(c, fdir, Path(a.sheets) / c["name"] if a.sheets else None)
                rep["frames"] = fr
                bad += [] if fr["ok"] or c["name"] in bad else [c["name"]]
    if a.json:
        Path(a.json).write_text(json.dumps(reports, indent=1, default=str))
    if bad:
        print(f"blocking problems: {', '.join(bad)}")
    return 1 if bad else 0


if __name__ == "__main__":
    raise SystemExit(main())
