"""Municipal tree registers (coupledcarla/treeregisters.py): list them, refresh a map's copy, audit a map's trees.

    python tools/tree_registers.py list                          # the registers, their boxes and licences
    python tools/tree_registers.py fetch maps/eindhoven_twin     # refresh real/tree_registers.json (network)
    python tools/tree_registers.py audit maps/eindhoven_twin [--json out.json]
    python tools/tree_registers.py allometry lyon.csv            # FORM from a register with height, crown, trunk

``audit`` (offline) counts the map's trees per provenance, says how many of the register's trees stand in the map,
how many OSM trees and tree rows stand within 5 m of a register tree (duplicates), what share of each kind stands
under the canopy map's crowns (Meta/WRI, >= 3 m within 3 m), and the crown cover: the share of the canopy map's
crown pixels outside buildings that a placed crown (its mesh's width at its scale) covers, and the share of placed
crown area over canopy (both 1 m pixels; the canopy map sees urban trees low, so read changes, not levels).
The re-plant is opt-in (off by default: README, "Tree registers"): after ``fetch``, set map.scenery.tree_registers:
true in the experiment and run ``python tools/scenery_features.py <experiment.yaml> --fix`` (or start a trial) to
re-plant the map's trees (feature "trees").
"""
from __future__ import annotations

import argparse
import collections
import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from coupledcarla import treeregisters as T  # noqa: E402


def cmd_list(args):
    print("| Register | Box (s, w, n, e) | Protocol | Fields | Licence |")
    print("|---|---|---|---|---|")
    for r in T.REGISTERS:
        print(f"| {r['name']} | {r['area']} | {r['protocol']} | {', '.join(r['fields'])} | {r['licence']} |")
    return 0


def _meta(mdir):
    return json.loads((Path(mdir) / "meta.json").read_text())


def cmd_fetch(args):
    rc = 0
    for m in args.maps:
        mdir = Path(m)
        bbox = _meta(mdir)["bbox"]
        p = mdir / "real" / "tree_registers.json"
        before = json.loads(p.read_text()) if p.exists() else None
        data = T.cached(bbox, p, refresh=True)
        trees = [e for e in data["elements"] if e["tags"].get("natural") == "tree"]
        old = sum(1 for e in (before or {}).get("elements", []) if e["tags"].get("natural") == "tree")
        print(f"{mdir.name}: registers {data.get('sources')}, {len(trees)} register trees (before {old})"
              + ("" if p.exists() else ", not cached: a register did not answer"))
        if not p.exists():
            rc = 1
    return rc


def _crowns(sc, cat):
    """[(x, y, radius m, kind, (tag, source))] of the placed trees."""
    from coupledcarla import provenance
    out = []
    for it, t in zip(sc["items"], provenance.of_items(sc)):
        if not isinstance(it, list) or len(it) < 7 or it[6] != "tree":
            continue
        name = sc["meshes"][it[0]].rsplit(".", 1)[-1]
        try:
            L, W, _H = cat.size(name)
        except KeyError:
            L = W = 6.0
        out.append((float(it[1]), float(it[2]), float(it[5]) * (L + W) / 4, tuple(t)))
    return out


def audit(mdir):
    """The audit of one map (see the module doc) as a dict."""
    import numpy as np
    from coupledcarla import canopy as C
    from coupledcarla import scenery
    from coupledcarla.geo import Geo
    mdir = Path(mdir)
    sc = json.loads((mdir / "scenery.json").read_text())
    meta = _meta(mdir)
    geo = Geo(mdir / "geo.net.xml")
    cat = scenery.Catalog(sc["catalog"])
    crowns = _crowns(sc, cat)
    mu = {"elements": [], "sources": []}
    for name in ("tree_registers.json", "municipal.json"):    # the opted-in registers, else MUNICIPAL's trees
        mu_p = mdir / "real" / name
        if mu_p.exists() and any(e["tags"].get("natural") == "tree" for e in json.loads(mu_p.read_text())["elements"]):
            mu = json.loads(mu_p.read_text())
            break
    reg = [e for e in mu["elements"] if e["tags"].get("natural") == "tree"]
    reg_xy = [geo.to_carla(e["lat"], e["lon"]) for e in reg]
    rt = scenery.RegisterTrees([(xy, e["tags"].get("genus")) for xy, e in zip(reg_xy, reg)])
    placed = scenery._PointHash(2.0, [(x, y) for x, y, _r, _t in crowns])
    can = C.Canopy.load(mdir / "real" / "canopy.npz") if (mdir / "real" / "canopy.npz").exists() else None
    by = collections.defaultdict(lambda: {"n": 0, "under_canopy": 0, "near_register": 0})
    reg_sources = {r["name"] for r in T.REGISTERS} | {"municipal"}
    for x, y, _r, t in crowns:
        k = "/".join(t)
        by[k]["n"] += 1
        if can is not None:
            c = can.at(*geo.to_latlon(x, y), 3.0)
            by[k]["under_canopy"] += bool(c is not None and c >= C.SEEN_M)
        if reg and t[1] not in reg_sources:
            by[k]["near_register"] += rt.near(x, y, scenery.REGISTER_NEAR_M)
    out = {"map": mdir.name, "registers": mu.get("sources"), "register_version": mu.get("version"),
           "register_trees": len(reg), "trees": len(crowns), "features": (sc.get("features") or {}).get("trees"),
           "by_provenance": {k: dict(v, under_canopy=round(v["under_canopy"] / v["n"], 3)) for k, v in
                             sorted(by.items(), key=lambda kv: -kv[1]["n"])}}
    if reg:
        out["register_placed_within_1m"] = round(sum(placed.any_within(x, y, 1.0) for x, y in reg_xy) / len(reg), 3)
        hs = [T.size(e["tags"]) for e in reg]
        out["register_sizes"] = {"height_known": sum(1 for h, _c, _w in hs if h), "crown_known": sum(
            1 for e in reg if e["tags"].get("diameter_crown")), "median_height_m": round(float(np.median(
                [h for h, _c, _w in hs if h])), 1) if any(h for h, _c, _w in hs) else None}
    # crown cover against the canopy map (1 m pixels over the map's box, buildings out)
    if can is not None and can.z.size:
        s, w, n, e = meta["bbox"]
        x0, y0 = geo.to_carla(s, w)
        x1, y1 = geo.to_carla(n, e)
        xs = np.arange(min(x0, x1), max(x0, x1), 1.0)
        ys = np.arange(min(y0, y1), max(y0, y1), 1.0)
        blds = mdir / "buildings.json"
        inside = None
        if blds.exists():
            from shapely.geometry import Polygon
            from shapely import contains_xy, union_all
            polys = [Polygon(b["p"]) for b in json.loads(blds.read_text()) if len(b.get("p", ())) >= 3]
            polys = [p if p.is_valid else p.buffer(0) for p in polys]
            inside = union_all(polys) if polys else None
        X, Y = np.meshgrid(xs, ys)
        lat_lon = [geo.to_latlon(float(X[0, j]), float(Y[i, 0])) for i in (0, -1) for j in (0, -1)]
        # canopy at each pixel (bilinear-free: the grid's nearest pixel)
        la = np.interp(Y, [Y[0, 0], Y[-1, 0]], [lat_lon[0][0], lat_lon[2][0]])
        lo = np.interp(X, [X[0, 0], X[0, -1]], [lat_lon[0][1], lat_lon[1][1]])
        mx, my = C.R * np.radians(lo), C.R * np.log(np.tan(np.pi / 4 + np.radians(la) / 2))
        ci = ((mx - can.left) / can.res).astype(int)
        ri = ((can.top - my) / can.res).astype(int)
        ok = (ci >= 0) & (ci < can.z.shape[1]) & (ri >= 0) & (ri < can.z.shape[0])
        ref = np.zeros(X.shape, bool)
        ref[ok] = can.z[ri[ok], ci[ok]] >= C.SEEN_M
        free = np.ones(X.shape, bool)
        if inside is not None:
            from shapely import contains_xy
            free = ~contains_xy(inside, X, Y)
        cov = np.zeros(X.shape, bool)
        for x, y, r, _t in crowns:
            j0, j1 = int(max(0, x - r - xs[0])), int(min(len(xs), x + r - xs[0] + 1))
            i0, i1 = int(max(0, y - r - ys[0])), int(min(len(ys), y + r - ys[0] + 1))
            if j1 <= j0 or i1 <= i0:
                continue
            sub = (X[i0:i1, j0:j1] - x) ** 2 + (Y[i0:i1, j0:j1] - y) ** 2 <= r * r
            cov[i0:i1, j0:j1] |= sub
        refn, covn = int((ref & free).sum()), int((cov & free).sum())
        both = int((ref & cov & free).sum())
        out["crown_cover"] = {"canopy_px": int(refn), "crown_px": int(covn),
                              "canopy_covered": round(both / refn, 3) if refn else None,
                              "crowns_over_canopy": round(both / covn, 3) if covn else None,
                              "iou": round(both / (refn + covn - both), 3) if refn + covn else None}
    return out


def cmd_audit(args):
    res = [audit(m) for m in args.maps]
    for r in res:
        print(f"\n{r['map']}: {r['trees']} trees; registers {r['registers']} (v{r['register_version']}, "
              f"{r['register_trees']} trees, {r.get('register_placed_within_1m')} placed within 1 m); trees feature "
              f"{r['features']}")
        for k, v in r["by_provenance"].items():
            print(f"  {k:32s} {v['n']:6d}  under canopy {v['under_canopy']:.0%}  within "
                  f"5 m of a register tree {v['near_register']}")
        if r.get("crown_cover"):
            print(f"  crown cover vs canopy map: {r['crown_cover']}")
    if args.json:
        Path(args.json).write_text(json.dumps(res, indent=1))
    return 0


def cmd_allometry(args):
    """FORM rows from a CSV with genus, height (m), crown (m) and circumference (cm) columns (Lyon's names by
    default): median crown/height and a log-log fit of height on trunk diameter per genus with >= --min trees."""
    import csv
    import numpy as np
    rows = collections.defaultdict(list)
    for r in csv.DictReader(open(args.csv, encoding="utf-8")):
        try:
            h, c, circ = float(r[args.height]), float(r[args.crown]), float(r[args.circumference])
        except (KeyError, ValueError, TypeError):
            continue
        if h > 1.5 and c > 0.5 and circ > 5:
            rows[(r.get(args.genus) or "").strip().lower()].append((h, c, circ / math.pi))
    allv = np.array([v for vs in rows.values() for v in vs])
    for g, vs in [("(all)", allv)] + sorted(((g, np.array(v)) for g, v in rows.items() if len(v) >= args.min),
                                            key=lambda kv: -len(kv[1])):
        b, a = np.polyfit(np.log(vs[:, 2]), np.log(vs[:, 0]), 1)
        print(f'    "{g}": ({np.median(vs[:, 1] / vs[:, 0]):.2f}, {math.exp(a):.2f}, {b:.2f}),   # n={len(vs)}')
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("list")
    p = sub.add_parser("fetch")
    p.add_argument("maps", nargs="+")
    p = sub.add_parser("audit")
    p.add_argument("maps", nargs="+")
    p.add_argument("--json")
    p = sub.add_parser("allometry")
    p.add_argument("csv")
    p.add_argument("--genus", default="genre")
    p.add_argument("--height", default="hauteurtotale_m")
    p.add_argument("--crown", default="diametrecouronne_m")
    p.add_argument("--circumference", default="circonference_cm")
    p.add_argument("--min", type=int, default=500)
    a = ap.parse_args(argv)
    return {"list": cmd_list, "fetch": cmd_fetch, "audit": cmd_audit, "allometry": cmd_allometry}[a.cmd](a)


if __name__ == "__main__":
    sys.exit(main())
