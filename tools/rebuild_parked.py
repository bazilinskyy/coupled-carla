"""Rebuild only a built map's parked cars (parked.json), leaving its scenery.json (snapped heights included) as it is.

    python tools/rebuild_parked.py experiments/salamanca_twin.yaml [--map-dir maps/salamanca_twin] [--dry-run]

`mapbuild --scenery` rebuilds scenery.json and parked.json together, and a baked level's scenery.json then needs
tools/snap_scenery.py again (a server). This builds the scenery in a scratch copy of the map folder (CPU only, no
server: the OpenDRIVE is read with carla.Map), takes its parked.json and keeps the old one as
parked.json.before-<date>. The stalls are planned around the fresh build's trees, lamps and furniture, which stand at
the same plan positions as the snapped ones. Then stand the cars on the level's ground (a server with the level):

    python tools/snap_scenery.py <experiment> --parked-only

Undo: move parked.json.before-<date> back to parked.json.
"""
import argparse
import json
import shutil
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from coupledcarla import config, mapbuild  # noqa: E402

KEEP = ("scenery.json", "parked.json")      # the scratch copy needs neither (both are rebuilt there)


def stall_counts(path):
    """(kerb stalls, car-park stalls) of a parked.json (a car's window glass is a slot of its own)."""
    d = json.loads(Path(path).read_text())
    lots = {i for i, s in enumerate(d.get("sources", [])) if s.startswith("lot_")}
    cars = [s for s in d["slots"] if len(s) <= 8]
    n_lot = sum(1 for s in cars if len(s) > 7 and s[7] in lots)
    return len(cars) - n_lot, n_lot


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("experiment")
    ap.add_argument("--map-dir", type=Path, default=None, help="the map folder (default: the experiment's)")
    ap.add_argument("--dry-run", action="store_true", help="build and report, keep the old parked.json")
    args = ap.parse_args()
    cfg = config.load(args.experiment)
    mdir = (args.map_dir or config.map_dir(cfg)).resolve()
    meta = json.loads((mdir / "meta.json").read_text())
    tmp = mdir.parent / f".{mdir.name}.parked-rebuild"
    shutil.rmtree(tmp, ignore_errors=True)
    shutil.copytree(mdir, tmp, ignore=lambda d, names: [n for n in names if Path(d) == mdir and
                                                         (n in KEEP or n.startswith(KEEP))])
    try:
        mapbuild.build_scenery(cfg, tmp, dict(meta))
        new = tmp / "parked.json"
        if not new.exists():
            sys.exit("no parked.json was built (see the log above)")
        # the street cache fetched in the scratch copy belongs to the map
        for f in ("osm_streets.json",):
            if (tmp / "real" / f).exists() and not (mdir / "real" / f).exists():
                shutil.copy2(tmp / "real" / f, mdir / "real" / f)
        old = mdir / "parked.json"
        before = stall_counts(old) if old.exists() else (0, 0)
        after = stall_counts(new)
        print(f"parked: kerb {before[0]} -> {after[0]}, car parks {before[1]} -> {after[1]} ({mdir.name})")
        if args.dry_run:
            print("dry run: parked.json left as it was")
            return
        if old.exists():
            keep = mdir / f"parked.json.before-{time.strftime('%Y%m%d-%H%M')}"
            shutil.copy2(old, keep)
            print(f"old parked.json kept as {keep.name}")
        shutil.copy2(new, old)
        if meta.get("carla_level") or cfg["map"].get("carla_level"):
            print(f"next, on a server with the level: python tools/snap_scenery.py {args.experiment} --parked-only")
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


if __name__ == "__main__":
    main()
