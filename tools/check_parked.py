"""Check a built map's parked cars against its OpenDRIVE's lanes; with --drop, take out those that stand in a lane,
askew or on a folded road.

    python tools/check_parked.py maps/eindhoven_twin [maps/salamanca_twin ...] [--drop]

No server and no CARLA client: the lanes are read from map.xodr (odroutline), the car sizes from the parked-car
catalogue (data/parked_cars.json), so it runs anywhere. The checks are parking.lane_conflicts' (the same that
mapbuild --scenery and tools/rebuild_parked.py now apply when they build parked.json): a car's box more than
parking.INTRUDE_M (0.1 m) inside a lane traffic uses, a kerb car where its road's reference line turns by more than
parking.KINK_DEG (15 deg) over the car's length, or a kerb car neither parallel, diagonal nor perpendicular to its road.

--drop rewrites parked.json without those cars (and their window glass), keeping everything else as it is (snapped
heights included: no new snap needed) and the old file as parked.json.before-check-<date>. Undo: move that back.
Exit status 1 when a map has such cars and --drop was not given.
"""
import argparse
import json
import shutil
import sys
import time
from collections import Counter
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from coupledcarla import parking  # noqa: E402


def check(mdir, drop=False, show=5, log=print):
    """Conflicts of one map folder ({slot index: reason}); with drop, parked.json without them."""
    mdir = Path(mdir)
    f, xodr = mdir / "parked.json", mdir / "map.xodr"
    if not f.exists() or not xodr.exists():
        log(f"{mdir.name}: no parked.json or map.xodr, nothing to check")
        return {}
    data = json.loads(f.read_text())
    bad = parking.lane_conflicts(data, parking.catalogue_sizes(data.get("catalog", "1.0")), xodr)
    cars = sum(1 for s in data["slots"] if len(s) <= 8)
    why = Counter(bad.values())
    log(f"{mdir.name}: {len(bad)} of {cars} parked cars in conflict with the OpenDRIVE's lanes"
        + (f" ({', '.join(f'{k} {v}' for k, v in sorted(why.items()))})" if bad else ""))
    for i in list(bad)[:show]:
        s = data["slots"][i]
        src = data["sources"][s[7]] if len(s) > 7 else "?"
        log(f"  {bad[i]}: {data['meshes'][s[0]].rsplit('.', 1)[-1]} at x {s[1]}, y {s[2]}, yaw {s[4]} ({src})")
    if drop and bad:
        keep = mdir / f"parked.json.before-check-{time.strftime('%Y%m%d-%H%M')}"
        shutil.copy2(f, keep)
        data["slots"] = parking.drop_slots(data["slots"], bad)
        counts = data.setdefault("counts", {})
        for k, v in why.items():
            counts["skip_xodr_" + k] = counts.get("skip_xodr_" + k, 0) + v
        data["checked"] = {"dropped": len(bad), **{k: v for k, v in why.items()},
                           "when": time.strftime("%Y-%m-%d %H:%M")}
        f.write_text(json.dumps(data, separators=(",", ":")))
        log(f"  dropped {len(bad)} cars; the old file is {keep.name}")
    return bad


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("maps", nargs="+", type=Path, help="map folders (with parked.json and map.xodr)")
    ap.add_argument("--drop", action="store_true", help="rewrite parked.json without the cars in conflict")
    ap.add_argument("--show", type=int, default=5, help="list this many conflicts per map")
    args = ap.parse_args()
    found = 0
    for m in args.maps:
        found += len(check(m, args.drop, args.show))
    sys.exit(1 if found and not args.drop else 0)


if __name__ == "__main__":
    main()
