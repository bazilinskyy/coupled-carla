"""Check built maps' trees against the place's climate (coupledcarla/treeclimate.py): palms, umbrella pines and
tropical trees where they do not grow, and the broadleaves that read as palms from a drone anywhere.

    python tools/tree_check.py maps/*                 # one line per map; exit 1 when a map breaks the rule
    python tools/tree_check.py maps/* --json out.json

``--clones`` prints instead the share of trees with a neighbour of the same mesh, size and turn
(coupledcarla/treeclones.py).

``--fix`` swaps the offending trees in place, keeping each tree's spot, height (scale) and turn: an umbrella pine
becomes one of the catalogue's other pines, a palm or tropical tree a small ornamental tree, a palm-like broadleaf
another broadleaf of its height (the old file is kept as
scenery.json.before-treeclimate). That keeps a twin's snapped heights; a full rebuild
(``python -m coupledcarla.mapbuild <experiment> --scenery``) does the same through the scenery's own rules. The
climate comes from real/climate.json (written by the scenery build), else the Open-Meteo archive, else the latitude
rule.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from coupledcarla import treeclimate  # noqa: E402

PALMS, TROPICAL = treeclimate.PALMS, treeclimate.TROPICAL


def check(mdir: Path, fetch: bool = True) -> dict:
    sc = json.loads((mdir / "scenery.json").read_text())
    meta = json.loads((mdir / "meta.json").read_text()) if (mdir / "meta.json").exists() else {}
    bbox = meta.get("bbox")
    if not bbox:
        return {"map": mdir.name, "error": "no bbox"}
    lat, lon = (bbox[0] + bbox[2]) / 2, (bbox[1] + bbox[3]) / 2
    clim = treeclimate.for_place(lat, lon, mdir / "real" / "climate.json", fetch=fetch)
    names = [m.rsplit("/", 1)[-1].split(".")[0] for m in sc["meshes"]]
    n = {"trees": 0, "palms": 0, "stone_pines": 0, "tropical": 0, "palm_like": 0}
    for it in sc["items"]:
        if not isinstance(it, list) or len(it) < 7 or it[6] != "tree":
            continue
        name = names[it[0]]
        n["trees"] += 1
        n["palms"] += any(p in name for p in PALMS)
        n["stone_pines"] += name in treeclimate.STONE_PINES
        n["tropical"] += any(p in name for p in TROPICAL)
        n["palm_like"] += treeclimate.is_palm_like(name)
    bad = (n["palms"] and not clim.palms) or (n["stone_pines"] and not clim.stone_pines) or \
        (n["tropical"] and not clim.tropical) or n["palm_like"] > 0
    return {"map": mdir.name, "lat": round(lat, 3), "climate": clim.as_dict(), "counts": n, "ok": not bad,
            "rule_in_scenery": "tree_climate" in sc}


def clones(mdir: Path) -> str:
    """The share of the map's trees that look like a copy of a neighbour (coupledcarla/treeclones.py), as shown."""
    from coupledcarla import treeclones
    trees = treeclones.trees_of(json.loads((mdir / "scenery.json").read_text()), mdir)
    return f"{mdir.name}: {100 * treeclones.clone_share(trees):.1f} % of {len(trees)} trees have a clone near them"


def fix(mdir: Path, clim) -> int:
    """Replace the trees the climate rules out (see the module doc; treeclimate.fix_items); returns how many
    changed."""
    from coupledcarla import scenery
    p = mdir / "scenery.json"
    sc = json.loads(p.read_text())
    changed = treeclimate.fix_items(sc, scenery.Catalog(sc["catalog"]), clim)
    if changed:
        bak = mdir / "scenery.json.before-treeclimate"
        if not bak.exists():
            bak.write_text(p.read_text())
        sc["tree_climate"] = dict(clim.as_dict(), palm_like="none")
        if isinstance(sc.get("features"), dict):        # the stamp says so too (sceneryfeatures: no second fix)
            from coupledcarla import sceneryfeatures
            sc["features"]["tree_climate"] = sceneryfeatures.FEATURES["tree_climate"]["version"]
        p.write_text(json.dumps(sc, separators=(",", ":")))
    return changed


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("maps", nargs="+")
    ap.add_argument("--json")
    ap.add_argument("--offline", action="store_true")
    ap.add_argument("--fix", action="store_true", help="swap the offending trees in place (see the module doc)")
    ap.add_argument("--clones", action="store_true", help="only print the share of cloned-looking trees per map")
    a = ap.parse_args(argv)
    if a.clones:
        for m in a.maps:
            print(clones(Path(m)) if (Path(m) / "scenery.json").exists() else f"{m}: no scenery.json")
        return 0
    out, rc = [], 0
    for m in a.maps:
        p = Path(m)
        if not (p / "scenery.json").exists():
            continue
        r = check(p, fetch=not a.offline)
        out.append(r)
        if "error" in r:
            print(f"{r['map']}: {r['error']}")
            continue
        c, k = r["climate"], r["counts"]
        print(f"{'ok ' if r['ok'] else 'BAD'} {r['map']:28s} coldest {c['coldest_month_c']} C  palms {k['palms']:4d}"
              f" (allowed {c['palms']!s:5s})  umbrella pines {k['stone_pines']:4d} (allowed {c['stone_pines']!s:5s})"
              f"  tropical {k['tropical']:3d}  palm-like {k['palm_like']:4d}  of {k['trees']} trees")
        if a.fix and not r["ok"]:
            clim = treeclimate.Climate(c["coldest_month_c"], r["lat"], c["source"])
            print(f"    fixed {fix(p, clim)} trees")
            r = check(p, fetch=False)
            out[-1] = r
        rc |= 0 if r["ok"] else 1
    if a.json:
        Path(a.json).write_text(json.dumps(out, indent=1))
    return rc


if __name__ == "__main__":
    sys.exit(main())
