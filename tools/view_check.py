"""View check: render the fixed street views of twin levels on an Unreal editor -game server, before and after a
change, and make a page to pick between the two (coupledcarla/viewcheck.py; views: coupledcarla/data/fixed_views.json).

    # the levels and their views
    python tools/view_check.py list
    # a fresh editor server per level (no packaged build): start, wait, render, stop
    export CARLA_EDITOR=~/UnrealEngine5_carla/Engine/Binaries/Linux/UnrealEditor
    export CARLA_UPROJECT=~/carla/Unreal/CarlaUnreal/CarlaUnreal.uproject
    python tools/view_check.py run --level DelftCentre EhvCentre --out ~/views/before
    #   ... change the levels, then the same again with --out ~/views/after
    # the same on a server that is already running, with the road markings trials show
    python tools/view_check.py render --level DelftCentre --port 2000 --out ~/views/after \\
        --markings DelftCentre=maps/delft/scenery.json
    # the page of the pictures that differ, then a model's picks (or open pick/index.html and pick by hand)
    python tools/view_check.py page ~/views/before ~/views/after --out pick
    python tools/clip_critic.py pick pick

With --scenery LEVEL=maps/<name> the views also show what a trial spawns from that built map's scenery.json (trees,
lamps, street furniture, signs, markings); without it they show the bare level.

A set is OUT/<level>/<view>_<chase|walk|top>.jpg with views.json (poses, cameras, steady or not, server version,
and with --content the level's fingerprint). `run` also leaves OUT/<level>/server.log. A level that fails is reported
and the others still run; the exit status is then 1.
"""
import argparse
import os
import signal
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from coupledcarla import viewcheck as VC  # noqa: E402


def _markings(entries):
    out = {}
    for e in entries or []:
        level, sep, path = e.partition("=")
        if not sep or not Path(path).is_file():
            raise SystemExit(f"--markings {e}: want LEVEL=scenery.json (an existing file)")
        out[level] = path
    return out


def _scenery(entries):
    out = {}
    for e in entries or []:
        level, sep, path = e.partition("=")
        if not sep or not (Path(path) / "scenery.json").is_file():
            raise SystemExit(f"--scenery {e}: want LEVEL=<built map folder with scenery.json>")
        out[level] = path
    return out


def _each_level(levels, one):
    """one(level) for every level; -> 1 if any failed."""
    failed = []
    for level in levels:
        try:
            meta = one(level)
            unsteady = sum(1 for p in meta["pictures"] if not p["steady"])
            print(f"{level}: {len(meta['pictures'])} stills" + (f", {unsteady} NOT steady" if unsteady else ""),
                  flush=True)
        except Exception as err:        # one level must not stop the others
            failed.append(level)
            print(f"{level}: FAILED: {type(err).__name__}: {err}", file=sys.stderr, flush=True)
    if failed:
        print(f"failed: {', '.join(failed)}", file=sys.stderr)
    return 1 if failed else 0


def _views(args):
    """The views per level; with --views-of every level asked for gets that level's views (a variant of it: the same
    place baked another way under another name)."""
    views = VC.load_views(args.views)
    if args.views_of:
        if args.views_of not in views:
            raise SystemExit(f"--views-of {args.views_of}: no such level in the views")
        views = dict(views, **{level: views[args.views_of] for level in args.level})
    return views


def cmd_render(args):
    views, marks, scene = _views(args), _markings(args.markings), _scenery(args.scenery)

    def one(level):
        client = VC._carla_client(args.host, args.port)
        client.set_timeout(600.0)
        return VC.render_level(client, level, views, args.out, profile=args.profile, markings=marks.get(level),
                               scenery=scene.get(level))

    return _each_level(args.level, one)


def cmd_run(args):
    if not args.editor or not args.uproject:
        raise SystemExit("run: give --editor and --uproject, or set CARLA_EDITOR and CARLA_UPROJECT")
    views, scene = _views(args), _scenery(args.scenery)

    def one(level):
        if level not in views:          # before a server that takes many minutes to start
            raise VC.ViewCheckError(f"no views for {level}")
        server = VC.EditorServer(level, args.port, args.editor, args.uproject,
                                 Path(args.out) / level / "server.log", args.quality)
        def server_died(code):            # from the guard's thread, with the main one stuck in a client call
            print(f"{level}: the server died (exit {code}) while it was in use: "
                  f"{server.fatal_line() or 'no Fatal line, see ' + str(server.log_path)}", file=sys.stderr, flush=True)
            server.stop()
            os._exit(3)

        with VC.MemoryGuard(server, args.min_avail_gb) as guard, VC.DeadServerGuard(server, server_died):
            try:
                server.start()
                client = server.wait_ready(args.ready_timeout)
                client.set_timeout(600.0)
                return VC.render_level(client, level, views, args.out, profile=args.profile,
                                       content_dir=args.content, scenery=scene.get(level))
            except Exception as err:
                if guard.tripped is not None:
                    raise VC.ViewCheckError(f"{level}: server stopped with {guard.tripped:.1f} GB of memory left "
                                            f"(--min-avail-gb {args.min_avail_gb:g})") from err
                raise
            finally:
                server.stop()

    # the server is in its own session: a killed or hung-up tool has to stop it itself
    def interrupted(signum, frame):
        raise KeyboardInterrupt

    old = {s: signal.signal(s, interrupted) for s in (signal.SIGTERM, getattr(signal, "SIGHUP", signal.SIGTERM))}
    try:
        return _each_level(args.level, one)
    finally:
        for s, handler in old.items():
            signal.signal(s, handler)


def cmd_page(args):
    other = dict(e.split("=", 1) for e in args.pair)
    levels = args.levels or sorted(set(other) | {p.name for p in Path(args.before).iterdir()
                                                 if p.is_dir() and (Path(args.after) / p.name).is_dir()})
    by_level, unchanged, pairs = {}, 0, 0
    for level in levels:
        after_level = other.get(level, level)
        items, skipped = VC.pair_items(args.before, args.after, level, args.a, args.b, after_level=after_level)
        a = {p.name for p in (Path(args.before) / level).glob("*.jpg")}
        b = {p.name for p in (Path(args.after) / after_level).glob("*.jpg")}
        lone = len(a ^ b)
        print(f"{level}: {len(items)} pairs, {len(skipped)} unchanged" +
              (f", {lone} pictures in one set only" if lone else ""))
        by_level[level] = items
        pairs += len(items)
        unchanged += len(skipped)
    if not pairs:
        print(f"0 pairs, {unchanged} skipped as unchanged: no page written")
        return 0 if unchanged else 1
    VC.write_page(args.out, by_level, args.a, args.b, args.title or f"{args.a} vs {args.b}")
    print(f"{pairs} pairs, {unchanged} skipped as unchanged -> {Path(args.out) / 'index.html'}")
    print(f"next: python tools/clip_critic.py pick {args.out}")
    return 0


def cmd_list(args):
    for level, poses in VC.load_views(args.views).items():
        print(f"{level} ({len(poses)} views)")
        for i, p in enumerate(poses):
            print(f"  {VC.view_id(p, i):50} {p.get('name', '')}" + (" [top]" if p.get("top") else ""))
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("render", help="stills on a running server")
    r.add_argument("--port", type=int, required=True)
    r.add_argument("--host", default="127.0.0.1")
    r.add_argument("--markings", nargs="+", metavar="LEVEL=scenery.json")
    u = sub.add_parser("run", help="stills, each level on a fresh editor server")
    u.add_argument("--port", type=int, default=2986)
    u.add_argument("--editor", default=os.environ.get("CARLA_EDITOR"))
    u.add_argument("--uproject", default=os.environ.get("CARLA_UPROJECT"))
    u.add_argument("--quality", default="Epic")
    u.add_argument("--ready-timeout", type=float, default=2400)
    u.add_argument("--content", default=None, help="the project's Content folder, for the level fingerprint")
    u.add_argument("--min-avail-gb", type=float, default=4.0,
                   help="stop the server when less memory than this is available (0: never)")
    for p in (r, u):
        p.add_argument("--level", nargs="+", required=True)
        p.add_argument("--out", required=True)
        p.add_argument("--scenery", nargs="+", metavar="LEVEL=MAPDIR",
                       help="spawn what a trial spawns from the built map's scenery.json (trees, lamps, furniture, "
                            "signs, markings) around the views")
        p.add_argument("--profile", default="CoupledReal", help="the camera look (coupledcarla/look.py)")
        p.add_argument("--views-of", metavar="LEVEL", help="use this level's views (for a variant under another name)")
    g = sub.add_parser("page", help="the pick page of two sets")
    g.add_argument("before")
    g.add_argument("after")
    g.add_argument("--out", required=True)
    g.add_argument("--a", default="before")
    g.add_argument("--b", default="after")
    g.add_argument("--levels", nargs="+")
    g.add_argument("--pair", nargs="+", metavar="BEFORE=AFTER", default=[],
                   help="compare two levels of different names (a variant): TUeCampus=TUeCampusWin")
    g.add_argument("--title", default=None)
    ls = sub.add_parser("list", help="levels and their views")
    for p in (r, u, ls):
        p.add_argument("--views", default=None, help="a views file (default: the packaged fixed views)")
    args = ap.parse_args(argv)
    return {"render": cmd_render, "run": cmd_run, "page": cmd_page, "list": cmd_list}[args.cmd](args)


if __name__ == "__main__":
    sys.exit(main())
