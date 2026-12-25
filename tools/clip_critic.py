"""Clip critic: a vision model looks at demo clips the way a viewer does (coupledcarla/clipcritic.py).

    python tools/clip_critic.py review eindhoven_rush_hour [more clips]      # videos/out/<clip>.mp4 of clips.yaml
    python tools/clip_critic.py review take.mp4 --no-confirm                 # any mp4, one screening model only
    python tools/clip_critic.py review tokyo_crowd --reference photo.jpg     # with real photos of the place
    python tools/clip_critic.py review tokyo_crowd --frames-only             # frames and prompts, no model calls
    python tools/clip_critic.py calibrate labels.yaml --reports videos/critic
    python tools/clip_critic.py pick pick/r73a_vs_r73p --out picks_model.csv [--human picks_pavlo.csv]
    python tools/clip_critic.py scorecard videos/critic --picks model=picks_model.csv pavlo=picks_pavlo.csv

review writes frames/, report.json and report.md into videos/critic/<name> (--out DIR: into DIR, with several clips
into DIR/<name>), prints one line per clip and exits 1 when a clip is blocking, 2 when a review could not be made.
It needs ffmpeg and the Claude Code CLI (`claude`; COUPLED_FFMPEG, COUPLED_CLAUDE name other binaries), no CARLA.

calibrate compares DIR/<clip>/report.json with labelled defects (labels: [{clip, class, t, note, accept}], clean:
[clips without defects]) and prints recall, per class, the misses and the false positives on the clean clips.

pick asks the model the pick page's question (tools/realism_pick.py page: which of two renders of a spot looks more
like a real street?) on every view, in both left/right orders, and writes its picks as the page's CSV for
`realism_pick.py tally`; with --human (a person's CSVs of the same page) it prints how often the two agree
(coupledcarla/pickjudge.py).

scorecard puts the numbers of a round on one page (DIR/scorecard.json and .md): critic defects per minute per clip
and over all, the blocked clips, the classes found most, the blind-pick rate per judge (--picks NAME=CSV ...) and
the frame rate (--fps FILE: {view: fps} or the rows of tools/vr_bench.py --out); --before OLD.json adds the change.
"""
import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))      # make_videos (the clip specs)

import yaml  # noqa: E402

from coupledcarla import clipcritic, pickjudge  # noqa: E402

CLIPS = ROOT / "experiments" / "videos" / "clips.yaml"
MP4_DIR = ROOT / "videos" / "out"           # make_videos.py's --out
CRITIC_DIR = ROOT / "videos" / "critic"     # reports, one folder per clip


def clip_and_mp4(arg, clips, mp4_dir):
    """(clip spec, mp4 path) of a clip name or an mp4 path; an mp4 without a spec gets a minimal one."""
    import make_videos
    by_name = {c["name"]: c for c in clips}
    if arg.lower().endswith(".mp4"):
        mp4 = Path(arg)
        return by_name.get(mp4.stem) or {"name": mp4.stem, "title": "unknown", "place": "unknown"}, mp4
    clip = make_videos.find_clip(clips, arg)
    return clip, Path(mp4_dir) / f"{clip['name']}.mp4"


def frames_only(clip, mp4, out_dir, a):
    """The frames and the prompts of the first pass, without a model call."""
    checklist = clipcritic.load_checklist()
    out_dir.mkdir(parents=True, exist_ok=True)
    _dur, stills, strips = clipcritic.prepare(mp4, out_dir, a.every, a.max_frames, a.strips)
    number = {}
    for kind, images in clipcritic.review_calls(stills, strips):
        tag = "still" if kind == "still" else "strip"
        number[tag] = number.get(tag, 0) + 1
        text = clipcritic.build_prompt(clip, checklist, images, kind, a.reference)
        (out_dir / f"prompt_{tag}_{number[tag]}.txt").write_text(text + "\n")
    print(f"{clip['name']}: {len(stills)} stills, {len(strips)} strips and {sum(number.values())} prompts in {out_dir}")


def verdict_line(report):
    s = report["summary"]
    realism = "-" if s["realism_mean"] is None else f"{s['realism_mean']:.1f}"
    top = s["giveaways"][0] if s["giveaways"] else "-"
    return (f"{report['clip']}: {'BLOCKING' if s['blocking'] else 'ok'}, {s['defects_per_min']:.1f} defects/min, "
            f"realism {realism}, gives it away: {top}")


def review(a, ap):
    import make_videos
    clips = make_videos.load_clips(a.clips)
    try:
        chosen = [clip_and_mp4(x, clips, a.mp4_dir) for x in a.what]
    except (KeyError, ValueError, SystemExit) as err:
        ap.error(str(err))
    blocking, failed = False, False
    for clip, mp4 in chosen:
        name = clip["name"]
        if a.out:
            out_dir = Path(a.out) / name if len(chosen) > 1 else Path(a.out)
        else:
            out_dir = CRITIC_DIR / name
        try:
            if not mp4.is_file():
                raise clipcritic.CriticError(f"no mp4 {mp4}")
            if a.frames_only:
                frames_only(clip, mp4, out_dir, a)
                continue
            rep = clipcritic.review_clip(
                mp4, clip, out_dir, screen_model=a.screen_model, confirm_model=a.confirm_model, every_s=a.every,
                max_frames=a.max_frames, n_strips=a.strips, confirm_findings=not a.no_confirm,
                references=a.reference, runner=clipcritic.claude_cli,
                log=lambda m: print(m, file=sys.stderr, flush=True))
        except clipcritic.CriticError as err:
            print(f"{name}: not reviewed: {err}", flush=True)
            failed = True
            continue
        print(verdict_line(rep), flush=True)
        blocking = blocking or rep["summary"]["blocking"]
    return 1 if blocking else 2 if failed else 0


def calibrate(a):
    labels = yaml.safe_load(Path(a.labels).read_text()) or {}
    if isinstance(labels, list):
        labels = {"labels": labels}
    names = {x["clip"] for x in labels.get("labels") or []} | set(labels.get("clean") or [])
    reports = {}
    for name in names:
        path = Path(a.reports) / name / "report.json"
        if path.is_file():
            reports[name] = json.loads(path.read_text())
    res = clipcritic.calibrate(labels, reports)
    if res["recall"] is None:
        print("no labels")
    else:
        print(f"recall {res['solid_recall']:.0%}: {res['solid_hits']} of {res['labels']} labelled defects matched by a "
              f"confirmed finding of their class; {res['recall']:.0%} ({res['hits']}) with weak findings")
    for cls, c in sorted(res["per_class"].items()):
        print(f"  {cls}: {c['solid']}/{c['labels']}" + (f" (+{c['hits'] - c['solid']} weak)" if c["hits"] > c["solid"] else ""))
    if res["matches"]:
        print("matched (read the pairs: the same class is not always the same defect):")
        for m in res["matches"]:
            f = m["finding"]
            print(f"  {m['label']['clip']}: {m['label'].get('note', m['label']['class'])}\n"
                  f"      <- {'solid' if m['solid'] else 'weak'}, {f['class']} at {f['time_s']:.1f} s: {f.get('what', '')}")
    if res["misses"]:
        print("missed:")
        for m in res["misses"]:
            at = "" if m.get("t") is None else f" at {float(m['t']):.1f} s"
            print(f"  {m['clip']}: {m['class']}{at}: {m.get('note', '')}")
    if res["clean"]:
        print("false positives on clean clips: "
              + ", ".join(f"{k} {v}" for k, v in sorted(res["clean"].items())))
        print(f"clean clips wrongly blocked: {', '.join(res['clean_blocking']) or 'none'}")
    if res["no_report"]:
        print(f"no report: {', '.join(res['no_report'])}")
    return 0


def pick(a):
    """The model's picks on a pick page; 0, or 2 when calls failed."""
    import realism_pick
    rows = pickjudge.judge_page(a.page, model=a.model, runner=clipcritic.claude_cli, both_orders=not a.one_order,
                               workers=a.workers)
    out = pickjudge.write_csv(rows, a.out or Path(a.page) / f"picks_{a.model}.csv")
    done = [r for r in rows if r.get("choice")]
    for place, t in realism_pick.tally(done).items() if done else ():
        print(f"{place:14s} {t['b']} wins {t['b_wins']}, loses {t['a_wins']}, same {t['same']}: "
              f"rate {t['rate']:.2f} [{t['ci95'][0]:.2f}, {t['ci95'][1]:.2f}], sign p {t['p']:.3g}")
    print(f"picks -> {out}")
    if a.human:
        ag = pickjudge.agreement(done, realism_pick.read_picks(a.human))
        rate = "n/a" if ag["rate"] is None else f"{ag['rate']:.2f}"
        print(f"against the person's picks: {ag['views']} views in common, the person decided {ag['human_decided']}; "
              f"both decided {ag['both_decided']}, same render {ag['agree']} (rate {rate}); the model could not tell "
              f"{ag['model_same']}; it picked where the person saw no difference {ag['model_decided_human_same']}")
        for d in ag["disagree"]:
            print(f"  differ: {d['place']} {d['view']}: person {d['human']}, model {d['model']}")
    return 2 if len(done) < len(rows) else 0


def scorecard(a):
    import realism_pick
    reports = {p.parent.name: json.loads(p.read_text()) for p in sorted(Path(a.reports).glob("*/report.json"))}
    if not reports:
        print(f"no reports in {a.reports}", file=sys.stderr)
        return 2
    picks = {}
    for item in a.picks:
        who, _, path = item.partition("=")
        rows = [r for r in realism_pick.read_picks([path]) if r.get("choice")]
        pages = sorted({r["page"] for r in rows})
        for page in pages:                      # a person's file may hold the picks of several pages
            name = who if len(pages) == 1 else f"{who}, {page}"
            picks[name] = realism_pick.tally([r for r in rows if r["page"] == page])["all"]
    fps = None
    if a.fps:
        data = json.loads(Path(a.fps).read_text())
        fps = data if isinstance(data, dict) else {str(r.get("size", i)): r["fps"] for i, r in enumerate(data)}
    before = json.loads(Path(a.before).read_text()) if a.before else None
    card = clipcritic.scorecard(reports, picks, fps, before)
    out = Path(a.out or a.reports)
    out.mkdir(parents=True, exist_ok=True)
    (out / "scorecard.json").write_text(json.dumps(card, indent=1))
    text = clipcritic.scorecard_markdown(card)
    (out / "scorecard.md").write_text(text)
    print(text, end="")
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0], epilog=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="command", required=True)
    r = sub.add_parser("review", help="review clips")
    r.add_argument("what", nargs="+", metavar="CLIP_OR_MP4")
    r.add_argument("--clips", default=str(CLIPS), help="clip list (default experiments/videos/clips.yaml)")
    r.add_argument("--mp4-dir", default=str(MP4_DIR), help="where <clip>.mp4 is (default videos/out)")
    r.add_argument("--out", help="report folder (default videos/critic/<name>)")
    r.add_argument("--screen-model", default="sonnet")
    r.add_argument("--confirm-model", default="opus")
    r.add_argument("--no-confirm", action="store_true", help="no second model for the serious findings")
    r.add_argument("--every", type=float, default=2.0, help="seconds between stills")
    r.add_argument("--max-frames", type=int, default=12, help="most stills of a clip")
    r.add_argument("--strips", type=int, default=None, help="motion strips of a clip (default: one per 3 s, at least 4)")
    r.add_argument("--reference", nargs="+", default=[], metavar="IMG", help="real photos of the place")
    r.add_argument("--frames-only", action="store_true", help="write frames and prompts, call no model")
    c = sub.add_parser("calibrate", help="compare reports with labelled defects")
    c.add_argument("labels")
    c.add_argument("--reports", default=str(CRITIC_DIR), help="folder of <clip>/report.json")
    k = sub.add_parser("pick", help="the model's picks on a realism pick page")
    k.add_argument("page", help="page folder of tools/realism_pick.py page (key.json, img/)")
    k.add_argument("--model", default="sonnet")
    k.add_argument("--out", help="CSV (default <page>/picks_<model>.csv)")
    k.add_argument("--human", nargs="+", default=[], metavar="CSV", help="a person's picks of this page, to compare")
    k.add_argument("--one-order", action="store_true", help="ask each view once, not in both left/right orders")
    k.add_argument("--workers", type=int, default=pickjudge.WORKERS, help="model calls at a time")
    sc = sub.add_parser("scorecard", help="the numbers of a round on one page")
    sc.add_argument("reports", help="folder of <clip>/report.json")
    sc.add_argument("--picks", nargs="+", default=[], metavar="NAME=CSV", help="pick CSVs per judge")
    sc.add_argument("--fps", help="JSON of frame rates: {view: fps} or the rows of vr_bench.py --out")
    sc.add_argument("--before", help="an earlier scorecard.json, to show the change")
    sc.add_argument("--out", help="folder for scorecard.json and scorecard.md (default: the reports folder)")
    a = ap.parse_args(argv)
    if a.command == "scorecard":
        return scorecard(a)
    if a.command == "calibrate":
        return calibrate(a)
    if a.command == "pick":
        return pick(a)
    if a.every <= 0:
        ap.error("--every must be positive")
    return review(a, ap)


if __name__ == "__main__":
    raise SystemExit(main())
