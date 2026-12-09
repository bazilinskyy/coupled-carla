"""A human check of an A/B realism round: a static page that shows, per view, the real photo and the two rounds'
renders side by side in random left/right order; the viewer clicks the render that looks more like a real street
(or "can't tell"). The choices stay in the browser (localStorage) and are downloaded as a CSV; `tally` turns one or
more CSVs into the win rate of round B with a 95 % interval.

    # the page (a folder: index.html and img/; send it as a zip, nothing is served)
    python tools/realism_pick.py page r73a r73p --places ehv_centre,salamanca,tue_campus --out pick/r73a_r73p
    # the same on the street-level set (pavement and kerb views close to facades, parked cars and props)
    python tools/realism_pick.py page r73a r73p --places shibuya --set street --out pick/r73a_r73p_street
    # the result
    python tools/realism_pick.py tally picks_*.csv

The images are cut from the rounds' spots/<id>.jpg (tools/realism_check.py compare): the photo and each round's
render aligned to it at the photo's framing, the same crop the realism score sees. Views whose two renders are the
same (no pixel changed by more than a few levels: realism_score.changed_views) tell nothing and are left out unless
--all. Views that are not street views (excluded_views.yaml, photos with no ground and no sky) are left out, and so
are views whose photo and renders show different scenes (`mismatched`: a suspect pose, low DINO similarity or layout
overlap, a render that is mostly wall; --keep-mismatch keeps them): a viewer cannot judge those. The page also has a
"photo doesn't match" button for the ones that slip through; tally counts them apart. Each photo's credit (ATTRIBUTION.csv) is shown under it, and the page names the sources and licences.
"""
import argparse
import csv
import html
import json
import math
import random
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))

EXCLUDE = ROOT / "experiments" / "pilot" / "excluded_views.yaml"
CREDIT = ("Photos: their authors via Panoramax, KartaView, Wikimedia Commons and Mapillary, under CC BY-SA 4.0, "
          "CC BY 4.0 or the licence named under each photo (per-photo credits in each round's ATTRIBUTION.csv). "
          "Renders: coupled-carla (CARLA digital twins). For internal review only; not for publication.")
CHOICES = ("left", "right", "same", "mismatch")
MATCH = {"min_dino": 0.12, "min_miou": 0.25, "max_wall": 0.7}     # mismatched(): thresholds, from round 73's pages
NO_PHOTO = "No photo here: a view sampled on the twin's pavement. Pick the render that looks more like a real street."



def _rows(path):
    if not Path(path).exists():
        return None
    with Path(path).open(newline="") as f:
        return {r["id"]: r for r in csv.DictReader(f)}


def _num(v):
    try:
        x = float(v)
    except (TypeError, ValueError):
        return None
    return None if math.isnan(x) else x


def mismatched(row, min_dino=MATCH["min_dino"], min_miou=MATCH["min_miou"], max_wall=MATCH["max_wall"]):
    """Why a view's photo and render show different scenes, from its compare.csv row ([] = they match): the pose
    is suspect, the DINO similarity (dino_global) or the aligned layout overlap (al_miou_coarse) is low, or the
    render is mostly wall (wall_share). A missing column counts as a match."""
    if not row:
        return []
    why = []
    if str(row.get("pose_suspect", "")).strip().lower() in ("1", "true", "yes"):
        why.append("pose")
    d, m, w = _num(row.get("dino_global")), _num(row.get("al_miou_coarse")), _num(row.get("wall_share"))
    if d is not None and d < min_dino:
        why.append("dino")
    if m is not None and m < min_miou:
        why.append("layout")
    if w is not None and w > max_wall:
        why.append("wall")
    return why


def credit_line(att):
    """A photo's credit from its ATTRIBUTION.csv row."""
    if not att:
        return "Photo: credit in ATTRIBUTION.csv"
    who = att.get("author") or "unknown author"
    return f"Photo: {who}, {att.get('licence') or 'licence per file'}, via {att.get('source') or '?'}"


def pick_views(cmp_a, cmp_b, excluded, changed=None, max_n=None, seed=74):
    """The view ids a page shows: in both rounds, not excluded, (changed only when `changed` is given), at most
    max_n drawn at random (fixed seed), in a random order."""
    ids = sorted(i for i in set(cmp_a) & set(cmp_b) if i not in excluded)
    if changed is not None:
        ids = [i for i in ids if i in set(changed)]
    rng = random.Random(seed)
    if max_n and len(ids) > max_n:
        ids = sorted(rng.sample(ids, max_n))
    rng.shuffle(ids)
    return ids


def sides(n, seed=74):
    """n left/right assignments: True = round A on the left. Balanced (half each, odd one random), random order."""
    rng = random.Random(seed + 1)
    s = [True] * (n // 2) + [False] * (n // 2) + ([rng.random() < 0.5] if n % 2 else [])
    rng.shuffle(s)
    return s


def render_view(d, v, rows):
    """A round's render of a view at the view's own framing (the wide render cut to it, as realism_check compare
    cuts it before the alignment), or None: for the views without a photo (source "twin"), which have no spots/."""
    from PIL import Image
    from coupledcarla import realism as R
    rp, r = Path(d) / "renders" / f"{v['id']}.png", rows.get(v["id"])
    if not rp.exists() or r is None:
        return None
    wide = np.asarray(Image.open(rp).convert("RGB"))
    return R.reproject(wide, "pinhole", int(v["width"]), int(v["height"]), float(v["hfov"]),
                       src_hfov=float(r["wide_hfov"]))


def render_changed(ra, rb, level=40, share=0.001):
    """Whether two renders of a view differ (realism_score.changed_views' rule, on the renders themselves)."""
    ga, gb = ra.astype(np.int16).mean(2), rb.astype(np.int16).mean(2)
    return ga.shape == gb.shape and float((np.abs(ga - gb) > level).mean()) > share


def build_items(a, b, places, root, excluded_fn, only_changed=True, max_per_place=40, seed=74, img_dir=None,
                width=560, match=MATCH, view_set=None):
    """The page's items [{place, view, photo, left, right, left_round, right_round, credit, page}] and what was
    left out per place. img_dir: where the jpgs go (None: no images written, for tests of the selection).
    match: mismatched()'s thresholds (None: keep the views whose photo and renders differ). view_set: a further
    street-level set of the rounds (rounds/<round>/<place>/<set>/, e.g. "street": realism_score.py freeze-street)
    instead of the street views."""
    import realism_check as RC
    import realism_score as RS
    from coupledcarla import realism as R
    items, left_out = [], {}
    rr = Path(root) / "rounds"
    for place in places:
        da, db = rr / a / place, rr / b / place
        if view_set:
            da, db = da / view_set, db / view_set
        ca, cb = _rows(da / "compare.csv"), _rows(db / "compare.csv")
        if ca is None or cb is None:
            left_out[place] = "not in both rounds"
            continue
        ex = {i for i in set(ca) | set(cb) if excluded_fn(ca.get(i)) or excluded_fn(cb.get(i))}
        mis = set() if match is None else {i for i in (set(ca) | set(cb)) - ex
                                           if mismatched(ca.get(i), **match) or mismatched(cb.get(i), **match)}
        ex |= mis
        views = {v["id"]: v for v in R.read_views(da / "views.csv")}
        att = _rows(da / "ATTRIBUTION.csv") or {}
        both = sorted(i for i in set(ca) & set(cb) if i not in ex and i in views
                      and (da / "spots" / f"{i}.jpg").exists() and (db / "spots" / f"{i}.jpg").exists())
        changed = RS.changed_views(da, db, both, views) if only_changed else None
        # views sampled on the map without a photo (freeze-street): the two renders side by side, no photo
        ra_rows, rb_rows = _rows(da / "renders.csv") or {}, _rows(db / "renders.csv") or {}
        twin, twin_img = [], {}
        for i in sorted(i for i, v in views.items() if v.get("source") == "twin"):
            ra, rb = render_view(da, views[i], ra_rows), render_view(db, views[i], rb_rows)
            if ra is None or rb is None or (only_changed and not render_changed(ra, rb)):
                continue
            twin.append(i)
            twin_img[i] = (ra, rb)
        ids = pick_views(both, both, set(), changed, max_per_place, seed) + pick_views(twin, twin, set(), None,
                                                                                         max_per_place, seed)
        left_out[place] = {"views": len(both), "excluded": len(ex - mis), "mismatch": len(mis),
                           "shown": len(ids) - len(twin), "unchanged": (len(both) - len(changed)) if changed is not None
                           else 0, "without_photo": len(twin)}
        for i, a_left in zip(ids, sides(len(ids), seed + len(items))):
            v = views[i]
            w, h = int(v["width"]), int(v["height"])
            names = {k: f"{place}_{view_set + '_' if view_set else ''}{i}_{k}.jpg" for k in ("p", "a", "b")}
            if i in twin_img:
                names.pop("p")
            if img_dir is not None:
                from PIL import Image
                if i in twin_img:
                    pairs = (("a", twin_img[i][0]), ("b", twin_img[i][1]))
                else:
                    pa, ra = RC._spot_pair(da / "spots" / f"{i}.jpg", w, h)
                    _, rb = RC._spot_pair(db / "spots" / f"{i}.jpg", w, h)
                    pairs = (("p", pa), ("a", ra), ("b", rb))
                for k, im in pairs:
                    pil = Image.fromarray(im)
                    if pil.width > width:
                        pil = pil.resize((width, int(round(pil.height * width / pil.width))), Image.LANCZOS)
                    pil.save(Path(img_dir) / names[k], quality=88)
            lr = ("a", "b") if a_left else ("b", "a")
            rnd = {"a": a, "b": b}
            items.append({"place": place, "view": i, **({"set": view_set} if view_set else {}),
                          "photo": f"img/{names['p']}" if "p" in names else "", "left": f"img/{names[lr[0]]}",
                          "right": f"img/{names[lr[1]]}", "left_round": rnd[lr[0]], "right_round": rnd[lr[1]],
                          "credit": credit_line(att.get(i)) if "p" in names else NO_PHOTO,
                          "page": (att.get(i) or {}).get("page", "")})
    rng = random.Random(seed + 2)        # places mixed
    rng.shuffle(items)
    return items, left_out


PAGE = """<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><title>Which render looks real? __TITLE__</title>
<meta name="viewport" content="width=device-width, initial-scale=1">
<style>
body{font-family:system-ui,-apple-system,Segoe UI,sans-serif;margin:0;background:#f4f4f2;color:#222}
header{padding:10px 16px;background:#fff;border-bottom:1px solid #ddd;display:flex;gap:16px;align-items:center;flex-wrap:wrap}
header h1{font-size:17px;margin:0;font-weight:600}
#progress{color:#555}
main{padding:12px 16px}
.row{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:10px}
figure{margin:0}
figure img{display:block;width:100%;height:auto;border:3px solid transparent;border-radius:4px}
figure.pick img{cursor:pointer}
figure.pick img:hover{border-color:#7aa7d9}
figure.chosen img{border-color:#2c7a2c}
figcaption{font-size:13px;color:#444;margin-top:4px;text-align:center}
.photo figcaption{font-size:11px;color:#666;overflow-wrap:anywhere}
.bar{display:flex;gap:10px;justify-content:center;flex-wrap:wrap;margin:14px 0}
button{font-size:15px;min-height:44px;padding:6px 14px;border-radius:5px;border:1px solid #aaa;background:#fff;cursor:pointer}
button.on{background:#2c5d8f;color:#fff}
@media(max-width:700px){.row{grid-template-columns:1fr 1fr}.photo{grid-column:1/-1}}
button.primary{background:#2c5d8f;color:#fff;border-color:#2c5d8f}
footer{font-size:12px;color:#555;padding:10px 16px 24px;border-top:1px solid #ddd;background:#fff}
.help{font-size:13px;color:#555;text-align:center}
</style></head><body>
<header><h1>Which render looks more like a real street?</h1><span id="progress"></span>
<button onclick="download()" class="primary">Download CSV</button><button onclick="resetAll()">Clear my choices</button></header>
<main>
<p class="help">The photo on the left is real. Click the render (middle or right) that looks more like a real photo
of a street: light, materials, people, cars, trees, clutter; whether it matches the photo's exact layout matters
less. If the photo shows another scene than the renders, click "photo doesn't match". Keys: <b>1</b> middle,
<b>2</b> right, <b>0</b> can't tell, <b>9</b> photo doesn't match, <b>&larr;/&rarr;</b> back/next.</p>
<div class="row">
<figure class="photo"><img id="photo" alt="real photo"><figcaption id="credit"></figcaption></figure>
<figure class="pick" id="fl"><img id="left" alt="render 1" onclick="choose('left')"><figcaption>render 1</figcaption></figure>
<figure class="pick" id="fr"><img id="right" alt="render 2" onclick="choose('right')"><figcaption>render 2</figcaption></figure>
</div>
<div class="bar"><button onclick="go(-1)">&larr; back</button><button id="bs" onclick="choose('same')">can't tell</button>
<button id="bm" onclick="choose('mismatch')">photo doesn't match</button>
<button onclick="go(1)">next &rarr;</button></div>
</main>
<footer>__CREDIT__<br>Page __PAGEID__, __N__ views. Your choices are kept in this browser only until you download
them.</footer>
<script>
const ITEMS = __ITEMS__;
const PAGE = "__PAGEID__";
const KEY = "realism_pick_" + PAGE;
let state = JSON.parse(localStorage.getItem(KEY) || "{}");
let k = Math.min(Object.keys(state.choices || {}).length, ITEMS.length - 1);
state.choices = state.choices || {};
function save(){ localStorage.setItem(KEY, JSON.stringify(state)); }
function show(){
  const it = ITEMS[k];
  const ph = document.getElementById("photo");
  ph.style.visibility = it.photo ? "visible" : "hidden";
  if (it.photo) { ph.src = it.photo; } else { ph.removeAttribute("src"); }
  document.getElementById("left").src = it.left;
  document.getElementById("right").src = it.right;
  const c = document.getElementById("credit");
  c.textContent = it.credit;
  if (it.page) { c.appendChild(document.createTextNode(" ")); const a = document.createElement("a");
    a.href = it.page; a.textContent = "(source)"; a.target = "_blank"; a.rel = "noopener"; c.appendChild(a); }
  const ch = state.choices[it.place + "/" + it.view];
  document.getElementById("fl").classList.toggle("chosen", !!ch && ch.choice === "left");
  document.getElementById("fr").classList.toggle("chosen", !!ch && ch.choice === "right");
  document.getElementById("bs").classList.toggle("on", !!ch && ch.choice === "same");
  document.getElementById("bm").classList.toggle("on", !!ch && ch.choice === "mismatch");
  document.getElementById("progress").textContent = "view " + (k + 1) + " of " + ITEMS.length + ", " +
    Object.keys(state.choices).length + " answered";
}
function choose(side){
  const it = ITEMS[k];
  const picked = side === "left" ? it.left_round : side === "right" ? it.right_round : "";
  state.choices[it.place + "/" + it.view] = {choice: side, picked: picked, time: new Date().toISOString()};
  save();
  if (k < ITEMS.length - 1) { k++; } show();
}
function go(d){ k = Math.max(0, Math.min(ITEMS.length - 1, k + d)); show(); }
function resetAll(){ if (confirm("Clear all your choices on this page?")) { state = {choices: {}}; save(); k = 0; show(); } }
function download(){
  const rows = [["page","place","view","left_round","right_round","choice","picked_round","time_utc"]];
  for (const it of ITEMS) { const ch = state.choices[it.place + "/" + it.view]; if (!ch) continue;
    rows.push([PAGE, it.place, it.view, it.left_round, it.right_round, ch.choice, ch.picked, ch.time]); }
  const csv = rows.map(r => r.map(x => '"' + String(x).replace(/"/g, '""') + '"').join(",")).join("\\n") + "\\n";
  const a = document.createElement("a");
  a.href = URL.createObjectURL(new Blob([csv], {type: "text/csv"}));
  a.download = "picks_" + PAGE + ".csv"; a.click();
}
document.addEventListener("keydown", e => {
  if (e.key === "1") choose("left"); else if (e.key === "2") choose("right"); else if (e.key === "0") choose("same");
  else if (e.key === "9") choose("mismatch"); else if (e.key === "ArrowLeft") go(-1); else if (e.key === "ArrowRight") go(1);
});
show();
</script></body></html>
"""


def page_html(items, page_id, title):
    return (PAGE.replace("__ITEMS__", json.dumps(items).replace("</", "<\\/"))
            .replace("__PAGEID__", html.escape(page_id)).replace("__TITLE__", html.escape(title))
            .replace("__N__", str(len(items))).replace("__CREDIT__", html.escape(CREDIT)))


def cmd_page(args):
    import realism_check as RC
    listed = RC.load_exclusions(args.exclude)
    out = Path(args.out or f"pick_{args.a}_{args.b}")
    (out / "img").mkdir(parents=True, exist_ok=True)
    page_id = args.page_id or f"{args.a}_vs_{args.b}"       # tally reads round B from the page id's "_vs_" part
    items, left_out = build_items(args.a, args.b, args.places.split(","), args.root,
                                  lambda r: bool(r) and bool(RC.not_street(r, listed)), not args.all,
                                  args.max_per_place, args.seed, out / "img", args.width,
                                  None if args.keep_mismatch else {"min_dino": args.min_dino,
                                                                   "min_miou": args.min_miou,
                                                                   "max_wall": args.max_wall}, args.set)
    title = f"{args.a} vs {args.b}" + (f", {args.set} views" if args.set else "")
    (out / "index.html").write_text(page_html(items, page_id, title))
    (out / "key.json").write_text(json.dumps({"page": page_id, "a": args.a, "b": args.b, "set": args.set,
                                              "places": left_out, "items": items}, indent=1))
    for place, s in left_out.items():
        print(f"{place}: {s}")
    print(f"{len(items)} views -> {out / 'index.html'}")


# ---------------------------------------------------------------- tally

def wilson(k, n, z=1.96):
    """Wilson score interval of a proportion k/n."""
    if n == 0:
        return None, None, None
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return p, max(0.0, c - h), min(1.0, c + h)


def sign_test(k, n):
    """Two-sided exact binomial p-value of k of n against 1/2."""
    if n == 0:
        return None
    tail = sum(math.comb(n, i) for i in range(0, min(k, n - k) + 1)) / 2 ** n
    return min(1.0, 2 * tail)


def read_picks(paths):
    """The rows of the CSVs; per file and view the last choice counts (a viewer who went back and changed it)."""
    rows = {}
    for p in paths:
        with Path(p).open(newline="") as f:
            for r in csv.DictReader(f):
                rows[(str(p), r["page"], r["place"], r["view"])] = r
    return list(rows.values())


def tally(rows, b=None):
    """{place: {n, b_wins, a_wins, same, mismatch, rate, ci95, p}} and "all": round B's win rate over the decided
    views ("can't tell" and "photo doesn't match" left out), with its Wilson interval and a sign test. b: round B's name (default: from the page
    id "A_vs_B")."""
    out = {}
    for key in sorted({r["place"] for r in rows}) + ["all"]:
        sel = [r for r in rows if key == "all" or r["place"] == key]
        if not sel:
            continue
        bb = b or sel[0]["page"].split("_vs_")[-1]
        same = sum(1 for r in sel if r["choice"] == "same")
        mis = sum(1 for r in sel if r["choice"] == "mismatch")
        dec = [r for r in sel if r["choice"] in ("left", "right")]
        wins = sum(1 for r in dec if r["picked_round"] == bb)
        p, lo, hi = wilson(wins, len(dec))
        out[key] = {"n": len(dec), "b": bb, "b_wins": wins, "a_wins": len(dec) - wins, "same": same, "mismatch": mis, "rate": p,
                    "ci95": [lo, hi], "p": sign_test(wins, len(dec))}
    return out


def cmd_tally(args):
    rows = read_picks(args.csv)
    res = tally(rows, args.b)
    print("| place | decided | B wins | A wins | can't tell | photo doesn't match | B win rate [95 % Wilson] "
          "| sign test p |")
    print("|---|---|---|---|---|---|---|---|")
    for k, s in res.items():
        rate = "n/a" if s["rate"] is None else f"{s['rate']:.2f} [{s['ci95'][0]:.2f}, {s['ci95'][1]:.2f}]"
        pv = "n/a" if s["p"] is None else f"{s['p']:.3f}"
        print(f"| {k} | {s['n']} | {s['b_wins']} | {s['a_wins']} | {s['same']} | {s['mismatch']} | {rate} | {pv} |")
    if res:
        print(f"\nB = {next(iter(res.values()))['b']}")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("page", help="the pick page of rounds A and B")
    p.add_argument("a")
    p.add_argument("b")
    p.add_argument("--places", required=True)
    p.add_argument("--root", default="logs/pilot")
    p.add_argument("--out", default=None)
    p.add_argument("--page-id", default=None)
    p.add_argument("--exclude", default=str(EXCLUDE))
    p.add_argument("--max-per-place", type=int, default=40)
    p.add_argument("--seed", type=int, default=74)
    p.add_argument("--width", type=int, default=560, help="images at most this wide (px)")
    p.add_argument("--all", action="store_true", help="also the views whose two renders are the same")
    p.add_argument("--keep-mismatch", action="store_true", help="also the views whose photo and renders differ")
    p.add_argument("--set", default=None, help="a further street-level set of the rounds (e.g. street: pavement "
                                               "and kerb views, realism_score.py freeze-street), not the street views")
    p.add_argument("--min-dino", type=float, default=MATCH["min_dino"], help="photo-render DINO similarity floor")
    p.add_argument("--min-miou", type=float, default=MATCH["min_miou"], help="aligned layout overlap floor")
    p.add_argument("--max-wall", type=float, default=MATCH["max_wall"], help="render wall share ceiling")
    p = sub.add_parser("tally", help="win rate of round B from the downloaded CSVs")
    p.add_argument("csv", nargs="+")
    p.add_argument("--b", default=None, help="round B (default: from the page id A_vs_B)")
    args = ap.parse_args(argv)
    {"page": cmd_page, "tally": cmd_tally}[args.cmd](args)


if __name__ == "__main__":
    main()
