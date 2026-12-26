"""An online study "photo or simulation?" with many participants (coupledcarla/realismstudy.py has the logic and
says how participants are planned; the README's "Study tools" says what it measures).

    # the page to host (out/site) and the answer key (out/private, never hosted), from pick pages
    python tools/realism_study.py build pick/r73a_r73p pick/r73p_r74q --out ~/studies/s1
    # try the analysis, and see how many participants are needed, before recruiting
    python tools/realism_study.py simulate --site ~/studies/s1/site --n 50 --out ~/studies/s1/sim
    python tools/realism_study.py plan --site ~/studies/s1/site --n 30 60 120
    # the answers of real participants
    python tools/realism_study.py analyse answers/ --key ~/studies/s1/private/key.json --out results/

Nothing is served, recruited or sent by this tool.
"""
import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from coupledcarla import realismstudy as RS  # noqa: E402


def aspect(text):
    """"3:2", "16:9" or a number."""
    w, _, h = text.partition(":")
    return float(w) / float(h or 1)


def preference(text):
    name, eq, p = text.partition("=")
    if not eq or not 0 <= float(p) <= 1:
        raise argparse.ArgumentTypeError("ROUND=SHARE, SHARE from 0 to 1")
    return name, float(p)


def cmd_build(args):
    if not args.folders and not args.items:
        raise ValueError("give pick-page folders or --items")
    s = RS.build(args.out, args.folders, args.items, args.exclude, args.config, args.seed, args.width, args.aspect,
                 args.crop_bottom, allow_in_repo=args.allow_in_repo)
    q = s["quota"]
    print(f"{s['views']} views, rounds {', '.join(s['rounds'])}; left out: {s['skipped']['excluded']} excluded, "
          f"{s['skipped']['no_photo']} without a photo")
    print(f"{s['lists']} lists, per participant: {q['practice']} practice, {q['block1']} + {q['instructed']} "
          f"instructed in part 1, {q['block2']} + {q['degraded']} degraded in part 2; {s['images']} image files")
    print("views with " + ", ".join(f"{k} round{'s' if k > 1 else ''}: {v}" for k, v in s["views_by_rounds"].items()))
    print(f"build {s['build_id']}, seed {s['seed']}")
    for w in s["warnings"]:
        print(f"warning: {w}")
    print("images shown in part 1, by number of lists:")
    for n, shown in s["shown"].items():
        print(f"  {n:2d} lists: {shown} / {s['single_images']}{'  <- used' if n == s['lists'] else ''}")
    print(f"host: {Path(args.out) / 'site'}\nkeep private: {Path(args.out) / 'private'}")


def cmd_simulate(args):
    study, key = RS.load_site(args.site, args.key)
    res = RS.simulate_answers(study, key, args.n, args.dprime, dict(args.prefer), args.careless, args.seed)
    RS.write_answers(res, args.out)
    print(f"{len(res)} simulated participants -> {args.out}")


def cmd_analyse(args):
    import json
    key = json.loads(Path(args.key).read_text(encoding="utf-8"))
    answers = RS.read_answers(args.results)
    if not answers:
        raise ValueError(f"no answers in {args.results}")
    rules = {"median_rt_ms": args.min_median_rt, "max_failed_degraded": args.max_failed_degraded}
    res = RS.analyse(answers, key, rules, args.draws, args.seed)
    RS.write_results(res, args.out)
    print(RS.summary_md(res))
    print(f"-> {args.out}")


def cmd_plan(args):
    study, key = RS.load_site(args.site, args.key)
    rows = RS.plan_widths(study, key, args.n, args.dprime, dict(args.prefer), args.careless, args.reps, seed=args.seed)
    print(f"Expected width of the 95 % interval (simulated, d' {args.dprime}, {args.reps} studies each):")
    print("| participants | number | width (percentage points) |\n|---|---|---|")
    for r in rows:
        print(f"| {r['n']} | {r['what']} | {100 * r['width']:.1f} |")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("build", help="the static page and its private answer key")
    p.add_argument("folders", nargs="*", help="pick-page folders (tools/realism_pick.py page)")
    p.add_argument("--items", help="JSON list of views with renders: {round: path}")
    p.add_argument("--out", required=True)
    p.add_argument("--exclude", help="file of place/view ids to leave out")
    p.add_argument("--config", help="your settings and texts over coupledcarla/data/realism_study.yaml")
    p.add_argument("--seed", type=int, default=None, help="the same build again (default: random)")
    p.add_argument("--width", type=int, default=960, help="width of every image (px)")
    p.add_argument("--aspect", type=aspect, default=1.5, help="width:height of every image (default 3:2)")
    p.add_argument("--crop-bottom", type=float, default=0.0, help="fraction cut off the bottom of every image")
    p.add_argument("--allow-in-repo", action="store_true", help="allow --out inside the repository")

    def simulation(p):
        p.add_argument("--site", required=True, help="the build's site/ folder")
        p.add_argument("--key", help="answer key (default: ../private/key.json of the site)")
        p.add_argument("--dprime", type=float, default=1.0, help="how well photos are told from renders")
        p.add_argument("--prefer", type=preference, action="append", default=[],
                       help="ROUND=SHARE of choices in part 2 (repeatable)")
        p.add_argument("--careless", type=float, default=0.0, help="share of participants who press at random")
        p.add_argument("--seed", type=int, default=1)

    p = sub.add_parser("simulate", help="answer files of simulated participants")
    simulation(p)
    p.add_argument("--n", type=int, default=50)
    p.add_argument("--out", required=True)
    p = sub.add_parser("plan", help="interval widths for numbers of participants")
    simulation(p)
    p.add_argument("--n", type=int, nargs="+", default=[30, 60, 120])
    p.add_argument("--reps", type=int, default=20)
    p = sub.add_parser("analyse", help="tables and a summary from the answer files")
    p.add_argument("results", help="folder of answer files, or a JSON-lines file")
    p.add_argument("--key", required=True)
    p.add_argument("--out", required=True)
    p.add_argument("--draws", type=int, default=2000, help="bootstrap draws")
    p.add_argument("--seed", type=int, default=1)
    p.add_argument("--min-median-rt", type=float, default=None, help="ms (default: from the key)")
    p.add_argument("--max-failed-degraded", type=int, default=None)
    args = ap.parse_args(argv)
    try:
        {"build": cmd_build, "simulate": cmd_simulate, "analyse": cmd_analyse, "plan": cmd_plan}[args.cmd](args)
    except (ValueError, FileNotFoundError) as e:
        ap.error(str(e))


if __name__ == "__main__":
    main()
