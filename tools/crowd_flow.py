"""How fast a crossing crowd walks at each density, against the speed-density relation it is meant to follow
(coupledcarla/crowdflow.py explains the measure and its limits).

    # the model on its own (no simulator): crowds of several sizes on a four-way junction, two seeds each
    python tools/crowd_flow.py model --walkers 120 240 360 480 --seeds 2 7 --out DIR

    # what the simulator's walkers did in a trial (frames.csv and walker_states.csv)
    python tools/crowd_flow.py trial logs/twin_shibuya/<stamp>_trial0 --free-speed 1.3 --out DIR

    # against a measured table instead of Weidmann's curve (csv: density, share  or  density, speed_mps)
    python tools/crowd_flow.py model --reference two_way.csv

    # the samples of an earlier run again, e.g. against another reference
    python tools/crowd_flow.py table DIR/samples.csv --reference two_way.csv

Prints a table per density band (speed, share of the walkers' free speed, the relation's share, pace ratio, share of
samples standing) and writes summary.json and samples.csv into --out. Exit code 1 with --min-ratio R when the pace
ratio over all samples is under R.
"""
import argparse
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from coupledcarla import crowdflow  # noqa: E402


def _finish(args, rows, title, extra=None):
    reference = crowdflow.read_reference(args.reference) if args.reference else None
    s = crowdflow.summary(rows, reference)
    s["reference"] = str(args.reference) if args.reference else "Weidmann (1993), as scramble.weidmann"
    s.update(extra or {})
    print(crowdflow.text(s, title))
    if args.out:
        out = Path(args.out)
        out.mkdir(parents=True, exist_ok=True)
        (out / "summary.json").write_text(json.dumps(s, indent=1) + "\n")
        crowdflow.write_samples(out / "samples.csv", rows)
        print(f"written: {out / 'summary.json'}, {out / 'samples.csv'}")
    ratio = (s.get("all") or {}).get("pace_ratio")
    if args.min_ratio is not None and (ratio is None or ratio < args.min_ratio):
        print(f"pace ratio {ratio} is under {args.min_ratio}")
        return 1
    return 0


def model(args):
    rows, runs, t0 = [], [], time.time()
    for n in args.walkers:
        for seed in args.seeds:
            frames, free, groups, hurried, m = crowdflow.run_kinematic(
                walkers=n, seed=seed, seconds=args.seconds, road_m=args.road, kind=args.kind)
            part = crowdflow.samples(frames, free, groups, hurried, crowd=f"{n}/{seed}")
            one = crowdflow.summary(part).get("all") or {}
            runs.append({"walkers": n, "seed": seed, "crossings": len(m.crossings), "samples": len(part),
                         "crossings_hurried": sum(1 for c in m.crossings if c["ran"]),
                         "pace_ratio": one.get("pace_ratio"), "speed_mps": one.get("speed_mps"),
                         "density": one.get("density"), "stopped": one.get("stopped")})
            print(f"{n} walkers, seed {seed}: {len(m.crossings)} crossings, {len(part)} samples, pace ratio "
                  f"{one.get('pace_ratio')}, median {one.get('speed_mps')} m/s  ({time.time() - t0:.0f} s)",
                  flush=True)
            rows += part
    title = f"the model on its own ({args.kind} crossing, roads {args.road:g} m wide, {args.seconds:g} s)"
    return _finish(args, rows, title, {"runs": runs, "source": "model"})


def trial(args):
    rows = []
    for tr in args.trials:
        frames = crowdflow.from_trial(tr)
        rows += crowdflow.samples(frames, args.free_speed, crowd=Path(tr).name)
    return _finish(args, rows, f"{len(args.trials)} trial(s), free speed {args.free_speed:g} m/s for every walker",
                   {"source": "trial", "trials": [str(t) for t in args.trials], "free_speed_mps": args.free_speed})


def table(args):
    return _finish(args, crowdflow.read_samples(args.samples), f"samples of {args.samples}", {"source": "samples"})


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    common = argparse.ArgumentParser(add_help=False)
    common.add_argument("--out", help="folder for summary.json and samples.csv")
    common.add_argument("--reference", help="csv of a measured relation: density, share (or density, speed_mps)")
    common.add_argument("--min-ratio", type=float, help="exit 1 when the pace ratio over all samples is under this")
    m = sub.add_parser("model", parents=[common], help="the crossing model on its own, no simulator")
    m.add_argument("--walkers", type=int, nargs="+", default=[120, 240, 360])
    m.add_argument("--seeds", type=int, nargs="+", default=[2, 7])
    m.add_argument("--seconds", type=float, default=250.0, help="two walk phases of the 120 s cycle")
    m.add_argument("--road", type=float, default=16.0, help="width of the four roads, m")
    m.add_argument("--kind", choices=["scramble", "busy"], default="scramble")
    m.set_defaults(fn=model)
    t = sub.add_parser("trial", parents=[common], help="a trial's logs")
    t.add_argument("trials", nargs="+")
    t.add_argument("--free-speed", type=float, default=1.3,
                   help="free walking speed taken for every walker, m/s (the logs do not hold each walker's own)")
    t.set_defaults(fn=trial)
    r = sub.add_parser("table", parents=[common], help="the samples.csv of an earlier run again")
    r.add_argument("samples")
    r.set_defaults(fn=table)
    args = ap.parse_args(argv)
    return args.fn(args)


if __name__ == "__main__":
    sys.exit(main())
