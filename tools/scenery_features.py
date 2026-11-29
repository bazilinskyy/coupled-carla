"""Which built maps' scenery.json lack scenery features the code has (coupledcarla/sceneryfeatures.py).

    python tools/scenery_features.py maps/*                      # one line per map; exit 1 when one lacks a feature
    python tools/scenery_features.py experiments/shibuya_twin.yaml --map-dir ~/copy/maps/shibuya_twin
    python tools/scenery_features.py maps/* --fix                # add them as a trial would (needs the carla wheel)

A map folder is judged with a minimal configuration from its meta.json (its CARLA level and box, default scenery
options); an experiment file gives its own options (map.scenery.signage: false, ...). Without CARLA and without
network: the stamp in scenery.json ("features"), else what the file holds. ``--fix`` brings each map up to date the
way a trial does with map.stale_scenery: rebuild (an offline rebuild of the scenery; only the missing layers are
taken from it, snapped heights and later in-place fixes are kept; the old file stays as
scenery.json.before-<features>). For exact heights of the added pavement items on a baked level, run
tools/snap_scenery.py afterwards.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from coupledcarla import config, sceneryfeatures  # noqa: E402


def targets(args):
    """[(map folder, cfg or None)] of the arguments."""
    out = []
    for a in args.maps:
        p = Path(a)
        if p.suffix in (".yaml", ".yml"):
            cfg = config.load(str(p))
            out.append((args.map_dir or config.map_dir(cfg), cfg))
        elif (p / "scenery.json").exists():
            out.append((p, None))
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("maps", nargs="+", help="map folders (maps/*) or experiment files")
    ap.add_argument("--map-dir", type=Path, default=None, help="the map folder of a single experiment file")
    ap.add_argument("--fix", action="store_true", help="add the missing features as a trial would")
    ap.add_argument("--json")
    a = ap.parse_args(argv)
    rc, rows = 0, []
    for mdir, cfg in targets(a):
        mdir = Path(mdir)
        if not (mdir / "scenery.json").exists():
            print(f"--  {mdir.name}: no scenery.json")
            continue
        missing, data = sceneryfeatures.check_dir(mdir, cfg)
        got = sceneryfeatures.have(data)
        stamped = isinstance(data.get("features"), dict)
        row = {"map": mdir.name, "path": str(mdir), "stamped": stamped, "built": data.get("built"), "have": got,
               "missing": [k for k, _h, _w in missing]}
        print(f"{'ok ' if not missing else 'OLD'} {mdir.name:28s} "
              + (f"built {data.get('built')}" if data.get("built") else "built before stamps")
              + (f", features added {data['features_updated']}" if data.get("features_updated") else "")
              + ("" if stamped else " (judged by contents)")
              + (f"  missing: {', '.join(row['missing'])}" if missing else ""))
        if missing and a.fix:
            c = cfg or {"map": {"name": mdir.name, **{k: v for k, v in json.loads(
                (mdir / "meta.json").read_text()).items() if k in ("carla_level", "bbox", "lefthand")}}}
            c = dict(c, map=dict(c["map"], stale_scenery="rebuild"))
            got = sceneryfeatures.ensure(c, mdir, None, lambda s: print("    " + s))
            missing, data = sceneryfeatures.check_dir(mdir, cfg)
            row["fixed"], row["missing"] = got, [k for k, _h, _w in missing]
        rc |= 1 if row["missing"] else 0
        rows.append(row)
    if a.json:
        Path(a.json).write_text(json.dumps(rows, indent=1))
    return rc


if __name__ == "__main__":
    sys.exit(main())
