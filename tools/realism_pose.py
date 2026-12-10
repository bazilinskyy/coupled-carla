"""Better photo poses for the realism score (pose75; coupledcarla/posefit.py).

Many photo-framed views are unusable because the photo's GPS position or compass heading is off: the render shows
another scene than the photo (Shibuya: 13 of 26 views in round 73). This tool refines the pose of each view:

    # 1. heading/pitch inside the existing wide renders (no CARLA): pose.csv + pose_align.csv per place
    python tools/realism_pose.py refine r73a --places shibuya,salamanca [--no-perceptual]
    # 2. score the rounds with that turn (both rounds of an A/B the same; realism_check's own --align-from)
    python tools/realism_check.py compare --out ROUND/PLACE --align-from r73a/PLACE/pose_align.csv ...
    # 3. how many views show the same scene now, per place
    python tools/realism_pose.py usable r73a --places ... --after ROOT2
    # 4. position candidates for the views still mismatched (shifted lat/lon, heading/pitch turned by step 1, ids
    #    <id>~<offset>) as frozen view sets, rendered as one round per place with a wider margin on the CARLA host
    python tools/realism_pose.py candidates r73a --places shibuya --out OUT
    # 5. after rendering: one round per offset, compared; then the pose to keep per view and a corrected views.csv
    python tools/realism_pose.py score r73a --name r75pose --places shibuya
    python tools/realism_pose.py pick r73a --name r75pose --places shibuya

Rounds live in ROOT/rounds/<round>/<place>/ (views.csv, renders.csv, compare.csv, renders/, run.json), as made by
tools/realism_score.py.
"""
import argparse
import csv
import json
import math
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))
from coupledcarla import posefit as PF  # noqa: E402
from coupledcarla import realism as R  # noqa: E402

DEFAULT_ROOT = ROOT / "logs" / "pilot"
WIDE_YAW, WIDE_PITCH = 20.0, 8.0       # candidate renders: wider than a round's 12 / 6 (a heading off by more)


def _rows(path):
    path = Path(path)
    if not path.exists():
        return {}
    with path.open(newline="") as f:
        return {r["id"]: r for r in csv.DictReader(f)}


def _write(path, rows, fields=None):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    fields = fields or list(dict.fromkeys(k for r in rows for k in r))
    with path.open("w", newline="") as f:
        wr = csv.DictWriter(f, fields, extrasaction="ignore")
        wr.writeheader()
        wr.writerows(rows)


def _round(args, rnd, place, root=None):
    return Path(root or args.root) / "rounds" / rnd / place


def _places(args, rnd):
    if args.places:
        return args.places.split(",")
    d = Path(args.root) / "rounds" / rnd
    return sorted(p.name for p in d.iterdir() if (p / "views.csv").exists()) if d.exists() else []


def cmd_refine(args):
    import numpy as np
    from PIL import Image

    import realism_check as RC
    perc = None
    if args.perceptual:
        from coupledcarla.streetphotos import Perceptual
        perc = Perceptual(args.dino_model, args.device)
    for place in _places(args, args.round):
        out = _round(args, args.round, place)
        views = {v["id"]: v for v in R.read_views(out / "views.csv")}
        renders = _rows(out / "renders.csv")
        old = _rows(out / "compare.csv")
        listed = RC.load_exclusions(args.exclude)
        labels = RC.Labels(out, args.model, args.device)
        others = []         # --with: other rounds' renders of the same views, fitted together (no round favoured)
        for w in (args.with_rounds.split(",") if getattr(args, "with_rounds", None) else []):
            d = _round(args, w, place)
            others.append((d, _rows(d / "renders.csv"), RC.Labels(d, args.model, args.device)))
        rows, t0 = [], time.time()
        for k, (vid, rr) in enumerate(renders.items()):
            v, rp = views.get(vid), out / "renders" / f"{vid}.png"
            if v is None or not rp.exists():
                continue
            o = old.get(vid, {})
            if o and RC.not_street({"id": vid, **o}, listed):
                continue
            v = RC.compared(v, out)     # the photo as the round compared it (lens rule of its summary.json)
            try:
                real = RC.real_spec(v, out, labels, False)
            except Exception as err:  # noqa: BLE001
                print(f"{vid}: no real image ({err})", flush=True)
                continue
            wide_rgb = np.asarray(Image.open(rp).convert("RGB"))
            cut = PF.Cutter(v, real, wide_rgb, R.groups_of(labels(f"render_{vid}", wide_rgb)), float(rr["wide_hfov"]))
            if others:
                cuts = [cut]
                for d, orr, olab in others:
                    op = d / "renders" / f"{vid}.png"
                    if vid in orr and op.exists():
                        orgb = np.asarray(Image.open(op).convert("RGB"))
                        cuts.append(PF.Cutter(v, real, orgb, R.groups_of(olab(f"render_{vid}", orgb)),
                                              float(orr[vid]["wide_hfov"])))
                if len(cuts) < len(others) + 1:
                    continue        # a view another round lacks: no joint turn
                cut = cuts
            kind = cut[0].kind if isinstance(cut, list) else cut.kind
            yr = args.pano_yaw if kind == "pano" else args.yaw_margin
            he0, pe0 = PF._num(o.get("heading_error")), PF._num(o.get("pitch_error"))
            res = PF.refine(cut, yr, args.pitch_margin, perc, args.step, prior=args.prior,
                            keep=[(0.0, 0.0), (he0, pe0)])
            old_edge = (he0 is not None and abs(he0) >= yr - PF.EDGE) or (pe0 is not None and
                                                                       abs(pe0) >= args.pitch_margin - PF.EDGE)
            rows.append({"id": vid, "kind": kind, "heading_error": round(res["heading_error"], 2),
                         "pitch_error": round(res["pitch_error"], 2), "old_heading_error": he0,
                         "old_pitch_error": pe0, "at_edge": res["at_edge"], "old_at_edge": int(bool(old_edge)),
                         "score": round(res["score"], 4), "layout": round(res["layout"], 4),
                         "dino_patch": None if res["dino_patch"] is None else round(res["dino_patch"], 4),
                         "old_mismatch": ",".join(PF.mismatched(o, max_wall=args.max_wall))})
            if (k + 1) % 10 == 0:
                print(f"{place}: {k + 1}/{len(renders)} ({(time.time() - t0) / (k + 1):.1f} s each)", flush=True)
        tag = "_with_" + "_".join(args.with_rounds.split(",")) if getattr(args, "with_rounds", None) else ""
        _write(out / f"pose{tag}.csv", rows)
        _write(out / f"pose_align{tag}.csv", rows, ["id", "heading_error", "pitch_error"])
        n = len(rows)
        e0, e1 = sum(r["old_at_edge"] for r in rows), sum(r["at_edge"] for r in rows)
        print(f"{place}: {n} views refined; at the search edge {e0} -> {e1}; {out / f'pose_align{tag}.csv'}",
              flush=True)


def usable_counts(rows, listed=None, max_wall=PF.MATCH["max_wall"]):
    """(street views, same-scene views, {reason: n}) of a compare.csv's rows."""
    import realism_check as RC
    n, ok, why = 0, 0, {}
    for vid, r in rows.items():
        if RC.not_street({"id": vid, **r}, listed):
            continue
        n += 1
        w = PF.mismatched(r, max_wall=max_wall)
        ok += not w
        for x in w:
            why[x] = why.get(x, 0) + 1
    return n, ok, why


def cmd_usable(args):
    import realism_check as RC
    listed = RC.load_exclusions(args.exclude)
    print("| round | place | views | same scene before | after | before: why not | after: why not |")
    print("|---|---|---|---|---|---|---|")
    res = {}
    for place in _places(args, args.round):
        a = _rows(_round(args, args.round, place) / "compare.csv")
        b = _rows(_round(args, args.round, place, args.after) / "compare.csv") if args.after else {}
        if not a:
            continue
        na, oka, wa = usable_counts(a, listed, args.max_wall)
        nb, okb, wb = usable_counts(b, listed, args.max_wall) if b else (0, None, {})
        res[place] = {"views": na, "before": oka, "after": okb, "why_before": wa, "why_after": wb}
        print(f"| {args.round} | {place} | {na} | {oka} | {okb if okb is not None else ''} | "
              f"{', '.join(f'{k} {v}' for k, v in sorted(wa.items()))} | "
              f"{', '.join(f'{k} {v}' for k, v in sorted(wb.items()))} |")
    if args.json:
        Path(args.json).write_text(json.dumps(res, indent=1))


SEP = "~"       # candidate view id: <view id>~<offset> (one combined round per place, one server start)


def cmd_candidates(args):
    """The views still mismatched, moved by each offset (and c0: the stated position with the refined turn), as one
    frozen-style view set per place (ids <id>~<offset>) that tools/realism_score.py render takes from
    <code>/logs/pilot/frozen/<place>/ like any round: no top-down tiles (an empty top/views.csv)."""
    import shutil
    offsets = args.offsets.split(",")
    dest = Path(args.out)
    total = 0
    for place in _places(args, args.round):
        base = _round(args, args.round, place)
        cmp_ = _rows(Path(args.compare_root or args.root) / "rounds" / args.round / place / "compare.csv")
        pose = _rows(base / "pose.csv")
        views = R.read_views(base / "views.csv")
        ids = {vid for vid, r in cmp_.items() if PF.mismatched(r, max_wall=args.max_wall) and not r.get("excluded")}
        if args.edge:      # also the views whose turn still ends at the search edge
            ids |= {vid for vid, r in pose.items() if str(r.get("at_edge")) == "1"}
        turn = {vid: (float(r["heading_error"]), float(r["pitch_error"])) for vid, r in pose.items()} if pose else None
        sets = PF.candidate_views(views, ids, offsets, turn)
        sets["c0"] = PF.candidate_views(views, ids, [(0.0, 0.0)], turn)["f0r0"]    # stated position, wider margin
        rows = [dict(v, id=f"{v['id']}{SEP}{off}") for off in sorted(sets) for v in sets[off]]
        fz = dest / "frozen" / place
        R.write_views(fz / "views.csv", rows)
        R.write_views(fz / "top" / "views.csv", [])
        for f in ("run.json", "ATTRIBUTION.csv", "pairs_summary.json"):
            if (base / f).exists():
                shutil.copy(base / f, fz / f)
        shutil.copy(base / "run.json", fz / "top" / "run.json")
        total += len(rows)
        print(f"{place}: {len(ids)} views x {len(sets)} candidates ({', '.join(sorted(sets))}) = {len(rows)} renders "
              f"in {fz}", flush=True)
    print(f"{total} renders; render as a round with --render-args '--yaw-margin {WIDE_YAW:g} --pitch-margin "
          f"{WIDE_PITCH:g} ...' from a code folder whose logs/pilot/frozen holds these sets", flush=True)


def cmd_score(args):
    """Splits a rendered candidate round <name>/<place> into one round per offset (<name>_<offset>/<place>, the
    views' own ids, renders linked) and compares each with the photos (realism_check compare, the wide margin
    searched)."""
    import os
    import subprocess
    for place in _places(args, args.name):
        src = _round(args, args.name, place)
        base = _round(args, args.round, place)
        if not (src / "renders.csv").exists():
            print(f"{place}: no renders in {src}", flush=True)
            continue
        views, rends = R.read_views(src / "views.csv"), _rows(src / "renders.csv")
        offs = sorted({v["id"].split(SEP)[1] for v in views if SEP in v["id"]})
        for off in offs:
            d = _round(args, f"{args.name}_{off}", place)
            (d / "renders").mkdir(parents=True, exist_ok=True)
            vs = [dict(v, id=v["id"].split(SEP)[0]) for v in views if v["id"].endswith(SEP + off)]
            R.write_views(d / "views.csv", vs)
            rr = [dict(rends[v["id"] + SEP + off], id=v["id"]) for v in vs if v["id"] + SEP + off in rends]
            if not rr:
                continue
            _write(d / "renders.csv", rr)
            for r in rr:
                for suf in ("", "_sem"):
                    f, link = src / "renders" / f"{r['id']}{SEP}{off}{suf}.png", d / "renders" / f"{r['id']}{suf}.png"
                    if f.exists() and not link.exists():
                        os.symlink(os.path.relpath(f, link.parent), link)
            for f in ("run.json", "pairs_summary.json", "ATTRIBUTION.csv"):      # the photos as the base round has them
                if (base / f).exists():
                    (d / f).write_bytes((base / f).read_bytes())
            cmd = [sys.executable, str(ROOT / "tools" / "realism_check.py"), "compare", "--out", str(d), "--exclude",
                   args.exclude, "--yaw-margin", str(WIDE_YAW), "--pitch-margin", str(WIDE_PITCH)]
            subprocess.run(cmd + (["--device", args.device] if args.device else []), check=False)
            print(f"{place} {off}: {len(rr)} views compared in {d}", flush=True)


def cmd_pick(args):
    offsets = args.offsets.split(",") + ["c0"]
    for place in _places(args, args.round):
        base = _round(args, args.round, place)
        b = _rows(base / "compare.csv")
        cands, renders, views = {}, {}, {}
        for off in offsets:
            d = _round(args, f"{args.name}_{off}", place)
            if (d / "compare.csv").exists():
                cands[off] = _rows(d / "compare.csv")
                renders[off] = _rows(d / "renders.csv")
                views[off] = {v["id"]: v for v in R.read_views(d / "views.csv")}
        if not cands:
            print(f"{place}: no compared candidate rounds {args.name}_*", flush=True)
            continue
        ids = set().union(*[set(c) for c in cands.values()])
        res = PF.pick({i: b.get(i, {}) for i in ids}, cands, renders, args.min_gain, control="c0")
        rows = [{"id": i, "offset": off or "", "spot_score": s, "why": why} for i, (off, s, why) in sorted(res.items())]
        _write(base / "pose_pick.csv", rows)
        fixed = []
        for v in R.read_views(base / "views.csv"):
            off = (res.get(v["id"]) or (None,))[0]
            fixed.append(views[off][v["id"]] if off else v)
        R.write_views(base / "views_posefit.csv", fixed)
        won = sum(1 for r in rows if r["offset"])
        print(f"{place}: {won} of {len(rows)} candidate views moved; {base / 'pose_pick.csv'}, corrected views in "
              f"{base / 'views_posefit.csv'}", flush=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    common = argparse.ArgumentParser(add_help=False)
    common.add_argument("round")
    common.add_argument("--root", default=str(DEFAULT_ROOT), help="folder with rounds/<round>/<place>/")
    common.add_argument("--places", default=None, help="comma separated (default: all of the round)")
    common.add_argument("--exclude", default=str(ROOT / "experiments" / "pilot" / "excluded_views.yaml"))
    common.add_argument("--max-wall", type=float, default=PF.MATCH["max_wall"])
    p = sub.add_parser("refine", parents=[common], help="heading/pitch inside the wide renders")
    p.add_argument("--yaw-margin", type=float, default=12.0, help="the round's render margin (deg each side)")
    p.add_argument("--pitch-margin", type=float, default=6.0)
    p.add_argument("--pano-yaw", type=float, default=30.0)
    p.add_argument("--step", type=float, default=PF.STEP)
    p.add_argument("--no-prior", dest="prior", action="store_false", help="no pose prior (the old search, finer)")
    p.add_argument("--with", dest="with_rounds", default=None,
                   help="other rounds (comma separated) whose renders of the same views are fitted together with this "
                        "round's: one turn for an A/B that favours neither (pose_align_with_<B>.csv); a turn fitted "
                        "on A alone favours A")
    p.add_argument("--no-perceptual", dest="perceptual", action="store_false")
    p.add_argument("--model", default="nvidia/segformer-b2-finetuned-cityscapes-1024-1024")
    p.add_argument("--dino-model", default="facebook/dinov2-base")
    p.add_argument("--device", default=None)
    p = sub.add_parser("usable", parents=[common], help="views whose photo and render show the same scene")
    p.add_argument("--after", default=None, help="another root with the same round compared again (e.g. refined)")
    p.add_argument("--json", default=None)
    p = sub.add_parser("candidates", parents=[common], help="position candidate rounds for the mismatched views")
    p.add_argument("--name", default="r75pose", help="candidate rounds are <name>_<offset>")
    p.add_argument("--offsets", default=",".join(PF.DEFAULT_OFFSETS), help=f"of {','.join(PF.OFFSETS)}")
    p.add_argument("--compare-root", default=None, help="root whose compare.csv says which views are mismatched")
    p.add_argument("--edge", action="store_true", help="also views whose refined turn ends at the search edge")
    p.add_argument("--out", default=str(ROOT / "logs" / "pose75"), help="writes OUT/frozen/<place>/ (to render)")
    p = sub.add_parser("score", parents=[common], help="split a rendered candidate round per offset and compare")
    p.add_argument("--name", default="r75pose")
    p.add_argument("--device", default=None)
    p = sub.add_parser("pick", parents=[common], help="the pose to keep per view from compared candidate rounds")
    p.add_argument("--name", default="r75pose")
    p.add_argument("--offsets", default=",".join(PF.DEFAULT_OFFSETS))
    p.add_argument("--min-gain", type=float, default=PF.MIN_GAIN)
    args = ap.parse_args()
    {"refine": cmd_refine, "usable": cmd_usable, "candidates": cmd_candidates, "score": cmd_score,
     "pick": cmd_pick}[args.cmd](args)


if __name__ == "__main__":
    main()
