"""Gap acceptance: plan a stream of cars, measure the gaps a participant was offered and estimate the critical gap.

    python tools/gap_report.py schedule --gaps 2 3 4 5 6 8 --repeats 3 --speed 30 --seed 1
    python tools/gap_report.py experiment --gaps 2 3 4 5 6 8 --speed 30 --route LAT LON LAT LON ... --at LAT LON \\
        --line-m 165 [--orders 6] [--out FILE.yaml]
    python tools/gap_report.py analyse LOGDIR... --out DIR [--decision step|button] [--line X1 Y1 X2 Y2]
    python tools/gap_report.py simulate --n 20 --critical 4.5 --spread 0.8 --seed 1 --out DIR

`schedule` prints when each car has to pass the participant's crossing line. `experiment` writes the `conditions`
and `design` of an experiment file: one condition per order of the gaps, each a stream of scripted cars released one
by one (README "Gap acceptance"). `analyse` finds the trials under the folders and writes
gaps.csv, critical_gap.csv, participants.csv and summary.md. `simulate` writes synthetic trial logs to try it on.
See coupledcarla/gaptask.py and README "Gap acceptance".
"""
import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))   # run as python tools/gap_report.py

from coupledcarla import gaptask  # noqa: E402


def schedule(a):
    cars = gaptask.gap_schedule(a.gaps, a.repeats, a.speed, a.seed, a.order, a.lead, a.length, a.min_gap,
                                spread_large=not a.no_spread)
    print(f"{'car':>4} {'release_s':>10} {'start_m':>8} {'arrival_s':>10} {'gap_s':>6} {'headway_s':>10}")
    for c, r in zip(cars, gaptask.release_plan(cars, a.approach)):
        gap, head = ("lag", "") if c["gap_s"] is None else (f"{c['gap_s']:.2f}", f"{c['headway_s']:.2f}")
        print(f"{c['car']:>4} {r['release_s']:>10.2f} {r['start_m']:>8.1f} {c['arrival_s']:>10.2f} {gap:>6} "
              f"{head:>10}")
    print(f"{len(cars)} cars at {a.speed:g} km/h; the last one reaches the line at {cars[-1]['arrival_s']:.1f} s")
    return 0


def experiment(a):
    if len(a.route) < 4 or len(a.route) % 2:
        raise ValueError("--route takes pairs LAT LON, at least two of them")
    route = [[a.route[i], a.route[i + 1]] for i in range(0, len(a.route), 2)]
    conditions, design, plans = gaptask.stream_conditions(
        a.gaps, a.orders or len(a.gaps), route, a.at, seed=a.seed, name=a.name, speed_kmh=a.speed, line_m=a.line_m,
        accel=a.accel, spacing_m=a.spacing, vehicle=a.vehicle, vehicle_length_m=a.length, min_gap_s=a.min_gap,
        tail_s=a.tail)
    notes = gaptask.stream_notes(plans, design, route, a.at, a.speed)
    for note in notes:
        print(f"warning: {note}", file=sys.stderr)
    text = gaptask.stream_yaml(conditions, design, plans, "python tools/gap_report.py " + " ".join(a.argv), notes)
    if a.out:
        Path(a.out).write_text(text, encoding="utf-8")
        print(f"written: {a.out} ({len(conditions)} conditions of {len(a.gaps) + 1} cars, trials of "
              f"{design['trial']['duration_s']} s)")
    else:
        print(text, end="")
    return 0


def analyse(a):
    folders = gaptask.find_trials(a.logs)
    if not folders:
        print("no trials (no frames.csv) under " + ", ".join(a.logs), file=sys.stderr)
        return 1
    rows, skipped, done, practice = [], [], 0, 0
    for f in folders:
        try:
            if not a.include_practice and gaptask.is_practice(gaptask.read_config(f)):
                practice += 1
                continue
            rows += gaptask.trial_gaps(f, line=a.line, across=a.across, width=a.width, role=a.role,
                                       decision=a.decision, participant=a.participant, condition=a.condition,
                                       threshold_m=a.threshold, brake_kmh=a.brake)
            done += 1
        except (ValueError, OSError, KeyError, StopIteration) as err:      # one broken log must not lose the rest
            skipped.append((f.name, f"{type(err).__name__}: {err}"))
            print(f"left out {f}: {err}", file=sys.stderr)
    if not done:
        print("no trial could be read", file=sys.stderr)
        return 1
    gaptask.report(rows, a.out, done, skipped, a.include_lags, a.draws, a.seed, practice)
    print((Path(a.out) / "summary.md").read_text(encoding="utf-8"))
    print(f"written: {a.out}/gaps.csv, critical_gap.csv, participants.csv, summary.md")
    return 0


def simulate(a):
    folders = gaptask.simulate(a.out, a.n, a.critical, a.spread, a.seed, a.trials, speed_kmh=a.speed)
    print(f"{len(folders)} synthetic trials of {a.n} participants in {a.out}")
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("schedule", help="when each car must pass the crossing line")
    s.add_argument("--gaps", type=float, nargs="+", required=True, help="rear-to-front time gaps in s")
    s.add_argument("--repeats", type=int, default=1, help="how often each gap occurs")
    s.add_argument("--speed", type=float, default=30.0, help="km/h, constant")
    s.add_argument("--seed", type=int, default=1)
    s.add_argument("--order", choices=gaptask.SPEED_ORDERS, default="random")
    s.add_argument("--lead", type=float, default=5.0, help="s until the first car (the lag)")
    s.add_argument("--length", type=float, default=4.5, help="vehicle length in m")
    s.add_argument("--min-gap", type=float, help="shortest gap accepted, s (default: by the speed)")
    s.add_argument("--no-spread", action="store_true", help="allow all the largest gaps in the first half")
    s.add_argument("--approach", type=float, default=100.0, help="start distance before the line, m")
    s.set_defaults(func=schedule)
    e = sub.add_parser("experiment", help="conditions and design for an experiment file: cars released by time")
    e.add_argument("--gaps", type=float, nargs="+", required=True, help="rear-to-front time gaps in s, each once")
    e.add_argument("--orders", type=int, help="how many orders of the gaps (default: as many as gaps)")
    e.add_argument("--speed", type=float, default=30.0, help="km/h, constant")
    e.add_argument("--route", type=float, nargs="+", required=True, metavar="LATLON",
                   help="the cars' route as LAT LON pairs, from well before the crossing to well past it")
    e.add_argument("--at", type=float, nargs=2, required=True, metavar=("LAT", "LON"), help="the crossing")
    e.add_argument("--line-m", type=float, required=True, help="about how far along the route the crossing is, m")
    e.add_argument("--accel", type=float, default=2.0, help="m/s2 from standstill")
    e.add_argument("--spacing", type=float, default=gaptask.QUEUE_M, help="start points this far apart, m")
    e.add_argument("--vehicle", help="blueprint of the cars (default: the scripted car's)")
    e.add_argument("--length", type=float, help="vehicle length in m (default: the blueprint's)")
    e.add_argument("--min-gap", type=float, help="shortest gap accepted, s (default: by the speed)")
    e.add_argument("--tail", type=float, default=gaptask.TAIL_S, help="trial time after the last car, s")
    e.add_argument("--name", default="gaps", help="conditions are NAME_1, NAME_2 ...")
    e.add_argument("--seed", type=int, default=1)
    e.add_argument("--out", help="write the YAML here instead of printing it")
    e.set_defaults(func=experiment)
    a = sub.add_parser("analyse", help="gaps and critical gap from trial logs")
    a.add_argument("logs", nargs="+", help="trial folders, or folders above them")
    a.add_argument("--out", required=True)
    a.add_argument("--decision", choices=("step", "button"), default="step")
    a.add_argument("--line", type=float, nargs=4, metavar=("X1", "Y1", "X2", "Y2"),
                   help="crossing line in CARLA m, the participant's kerb first")
    a.add_argument("--across", type=float, help="compass direction across the road from the start position")
    a.add_argument("--width", type=float, default=gaptask.WIDTH_M, help="carriageway width in m (with --across)")
    a.add_argument("--role", help="the participant's role (default: the config's pedestrian)")
    a.add_argument("--participant", help="name the participant of all these trials")
    a.add_argument("--condition", help="name the condition of all these trials")
    a.add_argument("--threshold", type=float, default=gaptask.THRESHOLD_M, help="step decision, m over the kerb")
    a.add_argument("--brake", type=float, default=gaptask.BRAKE_KMH, help="speed lost that counts as braking, km/h")
    a.add_argument("--include-practice", action="store_true", help="keep the practice trials")
    a.add_argument("--include-lags", action="store_true", help="count the lag as a gap")
    a.add_argument("--draws", type=int, default=2000, help="bootstrap draws")
    a.add_argument("--seed", type=int, default=1, help="bootstrap seed")
    a.set_defaults(func=analyse)
    m = sub.add_parser("simulate", help="write synthetic trial logs")
    m.add_argument("--n", type=int, default=20, help="participants")
    m.add_argument("--critical", type=float, default=4.5, help="their mean critical gap, s")
    m.add_argument("--spread", type=float, default=0.8, help="standard deviation between participants, s")
    m.add_argument("--trials", type=int, default=8, help="trials per participant")
    m.add_argument("--speed", type=float, default=30.0)
    m.add_argument("--seed", type=int, default=1)
    m.add_argument("--out", required=True)
    m.set_defaults(func=simulate)
    args = ap.parse_args(argv)
    args.argv = list(sys.argv[1:] if argv is None else argv)
    try:
        return args.func(args)
    except ValueError as err:
        print(f"error: {err}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
