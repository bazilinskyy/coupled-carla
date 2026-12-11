#!/usr/bin/env python3
"""Fits how many walkers and cyclists the realism renders put in a view (coupledcarla/peoplecal.py) to the street
photos, from rounds rendered with --people and scored with `realism_score.py objects`, and writes
coupledcarla/data/people_calibration.json (or --out). Run on the machine holding the rounds (lin4080), with the maps
the round was rendered on (for each view's place type when renders.csv does not name it):

  python tools/people_calibrate.py --root ~/cc-tuner10/logs/pilot --rounds r73p --maps ~/cc-real73/maps

  --rounds    round[:people=F+bikes=G],...: rounds with people; F and G the factors a round was rendered with when
              its renders.csv has no people_factor / bike_factor column (r73p: 1 and 1; r74q: --bike-scale 0.25 gave
              bikes=0.25, written r74q:bikes=0.25). A view counted in several rounds counts once per round.
  --report    also prints, per place and type, the counted photo and render people per view.

Reads per place: views.csv (lat, lon), renders.csv, objects_dets.json (the photo's and the render's raw boxes) and
the spot size the objects score used (realism_check.compared). Writes the factors with what they rest on.
"""
import argparse
import csv
import datetime as dt
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))
from coupledcarla import peoplecal as PC  # noqa: E402


def round_spec(text):
    """'r74q:people=1,bikes=0.25' -> ('r74q', {'people': 1.0, 'bikes': 0.25})."""
    name, _, rest = text.partition(":")
    out = {}
    for part in filter(None, rest.split("+")):
        k, _, v = part.partition("=")
        out[k.strip()] = float(v)
    return name.strip(), out


def split_rounds(text):
    """'r73p,r74q:people=1+bikes=0.25' -> specs (',' between rounds, '+' between a round's factors)."""
    return [round_spec(t) for t in text.split(",") if t.strip()]


def _rows(path):
    if not path.exists():
        return {}
    with path.open(newline="") as f:
        return {r["id"]: r for r in csv.DictReader(f)}


def _f(x, default=None):
    try:
        return float(x)
    except (TypeError, ValueError):
        return default


def place_types(views, mdir, log=print):
    """{view id: place type} from the map's real/landuse.json (landuse.classify_point); {} without it."""
    from coupledcarla import landuse
    p = Path(mdir) / "real" / "landuse.json"
    if not p.exists():
        log(f"  no {p}: place types unknown (urban)")
        return {}
    osm = json.loads(p.read_text())
    return {vid: landuse.classify_point(float(v["lat"]), float(v["lon"]), osm)[0] for vid, v in views.items()}


def view_rows(out, place, mdir, factors, min_box, log=print):
    """The calibration rows of one place folder of a round (see peoplecal.fit)."""
    import realism_check as RC
    from coupledcarla import realism as R
    dets_f = out / "objects_dets.json"
    if not dets_f.exists():
        log(f"  {out}: no objects_dets.json (run realism_score.py objects first)")
        return []
    dets = json.loads(dets_f.read_text())
    views = {v["id"]: v for v in R.read_views(out / "views.csv")}
    rend = _rows(out / "renders.csv")
    need = [vid for vid in dets if vid in views and not (rend.get(vid) or {}).get("place_type")]
    types = place_types({k: views[k] for k in need}, mdir, log) if need and mdir else {}
    rows = []
    for vid, d in dets.items():
        v, r = views.get(vid), rend.get(vid) or {}
        if v is None or "photo" not in d or "render" not in d:
            continue
        cv = RC.compared(v, out)
        w, h = int(cv["width"]), int(cv["height"])
        ph, rn = PC.counted(d["photo"], w, h, min_box), PC.counted(d["render"], w, h, min_box)
        rows.append({"place": place, "id": vid, "lat": float(v["lat"]), "lon": float(v["lon"]),
                     "type": r.get("place_type") or types.get(vid) or "urban",
                     "photo_person": ph["person"], "photo_cyclist": ph["cyclist"],
                     "render_person": rn["person"], "render_cyclist": rn["cyclist"],
                     "people_factor": _f(r.get("people_factor"), factors.get("people", 1.0)),
                     "bike_factor": _f(r.get("bike_factor"), factors.get("bikes", 1.0))})
    return rows


def report(rows, cal, log=print):
    log("place / type: views, counted people per view photo | render (as rendered), cyclists photo | render; "
        "factor walkers, cyclists")
    groups = {}
    for v in rows:
        groups.setdefault((v["place"], "*"), []).append(v)
        groups.setdefault(("all", v["type"]), []).append(v)
    for (p, t), vs in sorted(groups.items()):
        n = len(vs)
        e = cal["places"].get(p) if t == "*" else cal["types"].get(t)
        fk = f"{e['walkers']['factor']:.2f}, {e['cyclists']['factor']:.2f}" if e else ""
        log(f"  {p:12s} {t:16s} {n:4d}  people {sum(v['photo_person'] for v in vs) / n:.2f} | "
            f"{sum(v['render_person'] for v in vs) / n:.2f}   cyclists {sum(v['photo_cyclist'] for v in vs) / n:.2f}"
            f" | {sum(v['render_cyclist'] for v in vs) / n:.2f}   {fk}")


def main(argv=None):
    import realism_score as RS
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--root", default=str(ROOT / "logs" / "pilot"), help="the pilot's logs (rounds/, frozen/)")
    ap.add_argument("--rounds", required=True, help="round[:people=F+bikes=G],... (see the module doc)")
    ap.add_argument("--pilot", default=str(RS.PILOT))
    ap.add_argument("--places", default=None, help="only these places (comma list)")
    ap.add_argument("--maps", default=None, help="a folder holding the twins' map folders (by name), for place types")
    ap.add_argument("--min-box", type=float, default=PC.MIN_BOX)
    ap.add_argument("--pseudo", type=float, default=PC.PSEUDO)
    ap.add_argument("--out", default=str(PC.DATA))
    ap.add_argument("--dry-run", action="store_true", help="print, do not write")
    args = ap.parse_args(argv)
    cfg = RS.load(args.pilot)
    rows, used = [], []
    for rnd, factors in split_rounds(args.rounds):
        for p in RS.places(cfg, args.places):
            out = Path(args.root) / "rounds" / rnd / p["name"]
            if not out.exists():
                continue
            mdir = None
            if p.get("twin"):
                from coupledcarla import config
                try:
                    mdir = config.map_dir(config.load(str(ROOT / p["twin"])))
                except Exception as err:  # noqa: BLE001 - without the map: place types unknown
                    print(f"  {p['name']}: twin map not resolved ({type(err).__name__}: {err})")
                if args.maps and mdir is not None:
                    mdir = Path(args.maps) / Path(mdir).name
            got = view_rows(out, p["name"], mdir, factors, args.min_box)
            print(f"{rnd} {p['name']}: {len(got)} views")
            rows += got
            if got:
                used.append(f"{rnd}/{p['name']}")
    if not rows:
        print("no views with objects found")
        return 1
    cal = PC.fit(rows, pseudo=args.pseudo)
    cal = {"about": "People per view for the realism renders (coupledcarla/peoplecal.py, stillpeople.py): factors on "
                    "the model's expected walkers and cyclists, fitted so the objects score's detector counts as many "
                    "people in a render as in its photo. Written by tools/people_calibrate.py; refit after a round "
                    "with people (renders.csv people_factor / bike_factor say what each view was rendered with).",
           "fitted": {"date": dt.date.today().isoformat(), "rounds": used, "views": len(rows),
                      "min_box": args.min_box, "pseudo": args.pseudo, "clamp": list(PC.CLAMP),
                      "detector": "realism_score.py objects (objects_dets.json, objectscore.keep_boxes)"},
           **cal}
    report(rows, cal)
    if args.dry_run:
        print(json.dumps({k: cal[k] for k in ("global", "types")}, indent=1))
        return 0
    Path(args.out).write_text(json.dumps(cal, indent=1) + "\n")
    print(f"wrote {args.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
