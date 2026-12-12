"""Held-out street photos for the realism score: other photos of the spots the rounds render, which no tuning step saw.

Every decision of the realism pilot rests on the spot score of one photo per view (realism_score.py freeze, and the
street-level set of freeze-street). A change that fits those photos' accidents (their date, camera, parked cars, the
GPS error of that one ride) rather than the street would score better there and nowhere else. This set gives each
rendered view a second photo of the same spot, from another ride:

- within MAX_M of the camera the rounds render (the view's own position in the baseline's views.csv);
- another sequence and another day than the view's own photo, and no photo of any frozen set (all places, all sets:
  the tuned photo views, the street-level set, the held-out set of another place) nor of their sequences when
  strict_sequences is set (the default keeps other photos of a ride whose one photo is frozen elsewhere: that photo
  was scored at another spot only);
- daylight (realism.MIN_SUN), no handlebar action cam, no fisheye;
- a panorama is cut at the render's own heading (the photo heading cannot be off); a framed photo must look within
  MAX_DHEAD of the render's heading, and the wide render must cover MIN_COVER of its width (after the lens crop) at
  that turn (the rest is left out of the labels' scores, the same in every round). The turn goes into the view as
  yaw_offset: realism_check compare searches its alignment around it.

The set is drawn once (tools/realism_score.py freeze-heldout) and frozen in frozen/<place>/heldout/ with its own
photo folder, so no other set's tools fetch or label its photos. It has no renders of its own: `score-heldout ROUND`
builds rounds/<round>/<place>/heldout/ from links to the round's renders of each photo's view (for_view), and
compare A B --set heldout reports an A/B on it. Pure (no network, no model): the records come from the photo
caches realism.fetch and streetphotos.Mapillary already keep.
"""
import csv
import math
import os
from pathlib import Path

MAX_M = 8.0             # metres from the rendered camera: GPS of street photos is 2-5 m off, so closer is not better
MAX_DHEAD = 20.0        # a framed photo looking further off than this shows another part of the street
PER_VIEW = 3            # held-out photos per view, each from another ride (compare averages them per view)
MIN_COVER = 0.75        # share of a framed photo's width the wide render must cover at the photo's turn
FIELDS_EXTRA = ["for_view", "yaw_offset", "dist_m", "dheading", "own_dist_m"]


def metres(lat1, lon1, lat2, lon2):
    k = 111320.0 * math.cos(math.radians((lat1 + lat2) / 2.0))
    return math.hypot((lon2 - lon1) * k, (lat2 - lat1) * 110540.0)


def turn(a, b):
    """Signed a - b in degrees, in (-180, 180]."""
    return (float(a) - float(b) + 180.0) % 360.0 - 180.0


def cover(hfov, off, wide_hfov):
    """Share of a photo's horizontal field (hfov, turned off degrees) inside a render's (wide_hfov, straight on)."""
    lo, hi = max(off - hfov / 2.0, -wide_hfov / 2.0), min(off + hfov / 2.0, wide_hfov / 2.0)
    return max(0.0, hi - lo) / hfov if hfov > 0 else 0.0


def used_ids(frozen_root):
    """src_ids and sequences of every photo in any frozen set under frozen_root (frozen/<place>/[<set>/]views.csv),
    the held-out sets (heldout*) themselves not: they are drawn anew together."""
    ids, seqs = set(), set()
    for f in sorted(Path(frozen_root).glob("*/views.csv")) + sorted(Path(frozen_root).glob("*/*/views.csv")):
        if f.parent.name.startswith("heldout"):
            continue
        with f.open(newline="") as fh:
            for r in csv.DictReader(fh):
                if r.get("source") in ("twin", "aerial"):
                    continue
                ids.add(str(r.get("src_id") or ""))
                if r.get("sequence"):
                    seqs.add(str(r["sequence"]))
    ids.discard("")
    return ids, seqs


def _day(text):
    return str(text or "")[:10]


def _view_of(r, v, size, offset, sun, utc, local):
    """A realism.select-style view of record r, framed for view v (a panorama cut at v's heading)."""
    from . import realism as R
    pano = r["projection"] == "equirect"
    if pano:
        head, hfov, wpx, hpx = float(v["heading"]), float(v["hfov"]), int(v["width"]), int(v["height"])
    else:
        head = float(r["heading"]) % 360.0
        hfov = float(r.get("fov") or R.DEFAULT_FOV.get(r["kind"], 60.0))
        ar = (r["height"] / r["width"]) if r.get("width") and r.get("height") else 0.75
        wpx, hpx = size, int(round(size * ar))
    vid = f"ho_{r['source'][:3]}_{str(r['src_id'])[:18]}".replace("-", "")
    return {
        "id": vid, "source": r["source"], "src_id": r["src_id"], "kind": r["kind"],
        "lat": round(r["lat"], 7), "lon": round(r["lon"], 7), "heading": round(head, 2),
        "pitch": round(r.get("pitch") or 0.0, 2), "roll": round(r.get("roll") or 0.0, 2),
        "hfov": round(hfov, 2), "width": wpx, "height": hpx, "height_m": R.HEIGHTS.get(r["kind"], 1.6),
        "projection": r["projection"], "src_heading": round(float(r["heading"]), 2),
        "utc": utc.strftime("%Y-%m-%dT%H:%M:%SZ"), "local_time": local, "sun_alt": round(sun, 1),
        "url": r.get("url") or "", "url_sd": r.get("url_sd") or "", "page": r.get("page") or "",
        "licence": r.get("licence") or "", "author": r.get("author") or "", "camera": r.get("camera") or "",
        "sequence": r.get("sequence") or "", "accuracy_m": r.get("accuracy_m") or "",
        **{k: ("" if r.get(k) is None else r.get(k)) for k in R.LENS_FIELDS},
        "yaw_offset": round(offset, 2),
    }


def candidates(views, records, wide_hfov=None, used=(), used_seqs=(), max_m=MAX_M, max_dhead=MAX_DHEAD,
               min_sun=None, size=768, lens_rule=None):
    """Held-out candidates per view id: [(dist_m, view dict)] nearest first. views: the rendered views (realism
    views.csv rows: id, lat, lon, heading, hfov, width, height, sequence, utc; source "twin" for poses without a
    photo). records: photo records (realism.fetch / streetphotos.Mapillary.images). wide_hfov: {view id: the wide
    render's hfov} (renders.csv); it must cover MIN_COVER of a framed photo's width at the photo's turn."""
    from . import lens as L
    from . import realism as R
    from .realworld import sun_position
    min_sun = R.MIN_SUN if min_sun is None else min_sun
    used, used_seqs = set(used), set(used_seqs)
    lat0 = sum(float(v["lat"]) for v in views) / max(1, len(views))
    kx, ky = 111320.0 * math.cos(math.radians(lat0)), 110540.0
    cell = max(max_m, 1.0)
    grid = {}
    for r in records:
        if not r or str(r["src_id"]) in used or r.get("kind") == "action" or r.get("sequence") in used_seqs:
            continue
        grid.setdefault((int(r["lon"] * kx // cell), int(r["lat"] * ky // cell)), []).append(r)
    out = {}
    for v in views:
        vlat, vlon = float(v["lat"]), float(v["lon"])
        gx, gy = int(vlon * kx // cell), int(vlat * ky // cell)
        own_day, own_seq = _day(v.get("utc")), str(v.get("sequence") or "")
        found = []
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                for r in grid.get((gx + dx, gy + dy), ()):
                    d = math.hypot((r["lon"] - vlon) * kx, (r["lat"] - vlat) * ky)
                    if d > max_m or (own_seq and str(r.get("sequence") or "") == own_seq):
                        continue
                    utc = R.utc_time(r.get("time"), r["lon"])
                    if utc is None or (own_day and utc.strftime("%Y-%m-%d") == own_day):
                        continue
                    sun = sun_position(r["lat"], r["lon"], utc)[0]
                    if sun < min_sun:
                        continue
                    pano = r["projection"] == "equirect"
                    off = 0.0 if pano else turn(r["heading"], v["heading"])
                    if abs(off) > max_dhead:
                        continue
                    hv = _view_of(r, v, size, off, sun, utc, R.local_time(utc, r["lon"]).strftime("%Y-%m-%d %H:%M"))
                    if not pano and wide_hfov and v["id"] in wide_hfov:
                        cv = L.compare_view(dict(hv, width=int(hv["width"]), height=int(hv["height"])), lens_rule)
                        if cover(float(cv["hfov"]), off, float(wide_hfov[v["id"]])) < MIN_COVER:
                            continue
                    hv.update(for_view=v["id"], dist_m=round(d, 2), dheading=round(off, 2))
                    found.append((d, hv))
        found.sort(key=lambda t: (t[0], t[1]["src_id"]))
        if found:
            out[v["id"]] = found
    return out


def pick(cands, per_view=PER_VIEW):
    """per_view photos per view, nearest first, at most one per sequence and no photo twice in the set."""
    taken, out = set(), []
    for vid in sorted(cands):
        seqs, n = set(), 0
        for d, hv in cands[vid]:
            if n >= per_view:
                break
            if hv["src_id"] in taken or (hv["sequence"] and hv["sequence"] in seqs):
                continue
            taken.add(hv["src_id"])
            seqs.add(hv["sequence"])
            out.append(hv)
            n += 1
    for k, hv in enumerate(out):        # one photo can serve one view only: ids stay unique
        if sum(1 for x in out if x["id"] == hv["id"]) > 1:
            hv["id"] = f"{hv['id']}_{k}"
    return out


def write_views(path, views):
    from . import realism as R
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="") as f:
        wr = csv.DictWriter(f, R.VIEW_FIELDS + FIELDS_EXTRA, extrasaction="ignore")
        wr.writeheader()
        wr.writerows(views)


def read_views(path):
    from . import realism as R
    vs = R.read_views(path)
    for v in vs:
        for k in ("yaw_offset", "dist_m", "dheading"):
            v[k] = float(v.get(k) or 0.0)
    return vs


def link_round(held_dir, place_dir, out):
    """rounds/<round>/<place>/heldout/ (out) for realism_check compare: views.csv and the photo folder from the frozen
    held-out set (held_dir), renders.csv rows and links to the round's renders (place_dir/renders/<for_view>.png,
    _sem.png) and render labels (seg/render_<for_view>.png) under the held-out ids. Returns the number of views
    with a render. Rebuilt each time (links only: nothing of the round is copied or changed)."""
    import json
    held_dir, place_dir, out = Path(held_dir), Path(place_dir), Path(out)
    views = read_views(held_dir / "views.csv")
    rows = {}
    with (place_dir / "renders.csv").open(newline="") as f:
        rd = csv.DictReader(f)
        fields = rd.fieldnames
        for r in rd:
            rows[r["id"]] = r
    for sub in ("renders", "seg"):
        (out / sub).mkdir(parents=True, exist_ok=True)
        for p in (out / sub).iterdir():
            if p.is_symlink():
                p.unlink()
    kept = []
    for v in views:
        src = place_dir / "renders" / f"{v['for_view']}.png"
        if v["for_view"] not in rows or not src.exists():
            continue
        for a, b in ((src, out / "renders" / f"{v['id']}.png"),
                     (place_dir / "renders" / f"{v['for_view']}_sem.png", out / "renders" / f"{v['id']}_sem.png"),
                     (place_dir / "seg" / f"render_{v['for_view']}.png", out / "seg" / f"render_{v['id']}.png")):
            if a.exists():
                os.symlink(os.path.relpath(a.resolve(), b.parent.resolve()), b)
        kept.append(dict(rows[v["for_view"]], id=v["id"]))
    with (out / "renders.csv").open("w", newline="") as f:
        wr = csv.DictWriter(f, fields)
        wr.writeheader()
        wr.writerows(kept)
    write_views(out / "views.csv", views)
    run = json.loads((held_dir / "run.json").read_text())
    (out / "run.json").write_text(json.dumps(run, indent=1))
    for f in ("ATTRIBUTION.csv",):
        if (held_dir / f).exists():
            (out / f).write_bytes((held_dir / f).read_bytes())
    return len(kept)
