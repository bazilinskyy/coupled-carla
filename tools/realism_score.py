"""The realism pilot's score: one table per round over a frozen set of places, views and top-down tiles.

    # once: draw the views (street photos) and top-down tiles (open aerial photos) and fix them
    python tools/realism_score.py freeze [--places a,b]
    # each round: renders (a running CARLA server with the maps; GPU) ...
    python tools/realism_score.py render r0 --port 2500 [--places a,b]
    # ... then the comparison (CPU or GPU) and the table
    python tools/realism_score.py score r0
    python tools/realism_score.py table r0 [r1 ...]
    # an A/B pair of rounds: B keeps A's alignment, then the same views compared with a bootstrap interval
    python tools/realism_score.py score r1 --align-from r0
    python tools/realism_score.py compare r0 r1 [--places a,b]
    # each place's own random photo pairs (made by score when missing; the zero of its index)
    python tools/realism_score.py random-pairs [--places a,b] [--round r0]

Street level is tools/realism_check.py on the frozen views (realism index: 0 = like a photo of a random place in the
box, 1 = like a second real photo of the same street; docs/street_photos.md). A place without enough panorama pairs
of its own takes Eindhoven's scale with its zero moved by the place's own random photo pairs against Eindhoven's
(place_scale: some places' photos are harder to match); score.json and the table give that index, the one on
Eindhoven's unmoved scale as reported before round 73, and both for the mean view next to the median. From above, a
200 m square rendered straight down from 600 m is compared with the open aerial photo of the same square
(coupledcarla/aerial.py): vegetation cover IoU, colour histogram, DINOv2 similarity; its baselines are the aerial
photo of another tile in the box ("random") and, in the Netherlands, an earlier year's photo of the same tile
("same").
Places, roles (train / held_out) and counts: experiments/pilot/realism_pilot.yaml. Outputs under --root
(default logs/pilot): frozen/<place>/ and rounds/<round>/<place>/; table.md per round.

A/B rounds. The reported index is a median over 30-80 views: it moves by about 0.05 between two rounds of the same
world, and each round picks each view's alignment (heading and pitch offsets, realism_check compare) anew, so a
re-picked alignment can pass for a change of the world (round 41). `score --align-from A` keeps round A's alignment
for every view, and `compare A B` reports the mean change of spot_score over the views both rounds share with a 95 %
bootstrap interval, separately for the views whose alignment is the same in both. Reference photos that are not
street views (experiments/pilot/excluded_views.yaml, and photos with no ground and no sky) are left out of both.

Street-level set. The frozen views are framed on the photos, mostly from the middle of the road, so parked cars, props
and facade detail are small in them. `freeze-street` adds a set of views from the pavement or the kerb, close to
facades, parked cars and props, with their photos (coupledcarla/streetset.py): frozen/<place>/street/. `render
--top-sets top,top150,street` renders it as the street views are (same --render-args), `score` scores it beside them
(score.json "street"), and `compare --set street`, `objects --set street`, realism_pick.py `--set street` work on it.
Where the photos fall short it adds poses on the twin's pavements without a photo (source twin): pick pages only.

    python tools/realism_score.py freeze-street [--places a,b] [--n 40]
    python tools/realism_score.py render r1 --twins --top-sets top,top150,street --render-args "--profile Dashcam"
    python tools/realism_score.py compare r0 r1 --set street

Street objects. The index hardly sees objects (round 73: trees, poles, parked cars and people all moved it by less
than 0.005). `objects ROUND` counts people, cyclists, bicycles, cars, trees, poles, traffic lights, signs and furniture
in each photo and its aligned render (spots/, an open-vocabulary detector) with their area shares, and scores how
close the render's counts are to the photo's against random photo pairs of the same place
(coupledcarla/objectscore.py; objects.csv, objects_summary.json). `compare` adds the object part when both rounds
were counted:

    python tools/realism_score.py objects r1 [--places a,b]      # GPU (about 2 GB), or slowly on the CPU

Held-out photos and a second measure (round 77). `freeze-heldout` gives each rendered view up to three more photos of
the same spot from other rides (coupledcarla/heldout.py; frozen/<place>/heldout/ and heldout_street/), which no tuning
step uses; `score-heldout ROUND [--align-from A]` scores a round's renders against them and `compare A B --set heldout`
reports the A/B. `embed ROUND [--set ...]` is a measure on another model family (SigLIP 2, coupledcarla/embedscore.py:
photo-render cosine on a floor..ceiling scale, KID against the photos); compare adds its change when both rounds have it:

    python tools/realism_score.py freeze-heldout --base r76b          # once
    python tools/realism_score.py score-heldout r1 --align-from r0     # each round, after score
    python tools/realism_score.py embed r1 [--set heldout]             # CPU is fine
    python tools/realism_score.py compare r0 r1 --set heldout

Broken renders (coupledcarla/renderdefects.py: the camera under or inside a mesh, a black ground under a lit sky,
one flat colour, a label image that is a picture) are listed by `score` (and by `defects ROUND`) in
<round>/<place>/defects.csv; pick pages leave them out:

    python tools/realism_score.py defects r1 [--places a,b]
"""
import argparse
import csv
import json
import math
import random
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))
from coupledcarla import aerial  # noqa: E402
from coupledcarla import realism as R  # noqa: E402
from coupledcarla.provenance import MEASURED_BUILDINGS as MEASURED  # noqa: E402

PILOT = ROOT / "experiments" / "pilot" / "realism_pilot.yaml"
EXCLUDE = ROOT / "experiments" / "pilot" / "excluded_views.yaml"     # reference photos that are not street views
CHECK = [sys.executable, str(ROOT / "tools" / "realism_check.py")]
SERVER_LOST = 75        # realism_check render: the server stopped answering (restart it and run again to resume)
STREET_KEYS = ("spot_score", "al_miou_coarse", "boundary_f", "dino_patch", "dino_global", "al_skyline_mae_deg",
               "colour_hist_sim")
TOP_KEYS = ("veg_iou", "dino_patch", "dino_global", "colour_hist_sim", "bld_iou", "bld_iou_measured", "veg_recall",
            "green_excess_render", "green_excess_photo")
CAM_H = 600.0
MIN_PAIRS = 30          # a place's own real-vs-real scale needs this many neighbour and random pairs
MIN_RANDOM = 30         # a place's own random photo pairs (place_random_pairs) needed to set its index's zero
RANDOM_PER_VIEW = 3     # random partners per photo
SHIFT_KEYS = ("al_miou_coarse", "boundary_f", "dino_patch", "dino_global", "spot_score")
INDEX_KEYS = ("al_miou_coarse", "al_pix_acc_coarse", "al_miou", "al_layout_tv", "al_skyline_mae_deg",
              "colour_hist_sim", "boundary_f", "dino_global", "dino_patch", "spot_score")


def load(path=PILOT):
    return yaml.safe_load(Path(path).read_text())


def places(cfg, only=None):
    want = set(only.split(",")) if only else None
    return [p for p in cfg["places"] if want is None or p["name"] in want]


def _map(p):
    import realism_check as RC
    cfg, mdir, bbox = RC._map(str(ROOT / p["experiment"]))
    box = p.get("box") or bbox      # a part of the map, never beyond it (nothing to render there)
    return cfg, mdir, [max(box[0], bbox[0]), max(box[1], bbox[1]), min(box[2], bbox[2]), min(box[3], bbox[3])]


def spread(views, n, seed):
    """n views spread over the box: farthest-point order from a seeded start, all sources mixed."""
    if len(views) <= n:
        return list(views)
    rng = random.Random(seed)
    lat0 = sum(v["lat"] for v in views) / len(views)
    xy = np.array([[v["lon"] * 111320 * math.cos(math.radians(lat0)), v["lat"] * 110540] for v in views])
    first = rng.randrange(len(views))
    chosen = [first]
    d = np.hypot(*(xy - xy[first]).T)
    while len(chosen) < n:
        k = int(np.argmax(d))
        chosen.append(k)
        d = np.minimum(d, np.hypot(*(xy - xy[k]).T))
    return [views[k] for k in sorted(chosen)]


def tile_views(p, mdir, box, n, tile_m):
    """Top-down 'views': n tile centres on a grid inside the box (each tile wholly inside), camera 600 m up."""
    from coupledcarla.geo import Geo
    geo = Geo(mdir / "geo.net.xml")
    s, w, nn, e = box
    x0, y0 = geo.to_carla(s, w)
    x1, y1 = geo.to_carla(nn, e)
    xs, ys = sorted((x0, x1)), sorted((y0, y1))
    half = tile_m / 2
    k = max(1, math.ceil(math.sqrt(n)))
    cx = np.linspace(xs[0] + half, xs[1] - half, k) if xs[1] - xs[0] > tile_m else [sum(xs) / 2]
    cy = np.linspace(ys[0] + half, ys[1] - half, k) if ys[1] - ys[0] > tile_m else [sum(ys) / 2]
    hfov = math.degrees(2 * math.atan(half / CAM_H))
    out = []
    for i, x in enumerate(cx):
        for j, y in enumerate(cy):
            if len(out) >= n:
                break
            lat, lon = geo.to_latlon(float(x), float(y))
            corners = [geo.to_latlon(float(x) + dx, float(y) + dy) for dx in (-half, half) for dy in (-half, half)]
            out.append({"id": f"top_{i}{j}", "source": "aerial", "src_id": f"{p['name']}_{i}{j}", "kind": "topdown",
                        "lat": round(lat, 7), "lon": round(lon, 7), "heading": 0.0, "pitch": -90.0, "roll": 0.0,
                        "hfov": round(hfov, 3), "width": 512, "height": 512, "height_m": CAM_H,
                        "projection": "pinhole", "src_heading": 0.0, "utc": "2024-06-21T11:00:00Z",
                        "local_time": "2024-06-21 13:00", "sun_alt": "", "url": "", "url_sd": "", "page": "",
                        "licence": aerial.CREDIT.get(p.get("country"), ""), "author": "", "camera": "", "sequence": "",
                        "accuracy_m": "", "_bbox": [min(c[0] for c in corners), min(c[1] for c in corners),
                                                    max(c[0] for c in corners), max(c[1] for c in corners)]})
    return out


def cmd_freeze(args):
    import realism_check as RC
    cfg = load(args.pilot)
    root = Path(args.root)
    for p in places(cfg, args.places):
        out = root / "frozen" / p["name"]
        out.mkdir(parents=True, exist_ok=True)
        ecfg, mdir, box = _map(p)
        print(f"== {p['name']} ({p['role']}): {mdir.name}, box {box}", flush=True)
        RC.set_photos_dir(out, mdir)
        if not (out / "views.csv").exists() or args.again:
            recs = R.fetch(mdir, json.loads((mdir / "meta.json").read_text())["bbox"],
                           sources=p.get("sources", "panoramax,kartaview,commons").split(","))
            allv = R.select(recs, box, spacing_m=20.0, size=768)
            allv = off_water(allv, mdir)
            views = R.route_order(spread(allv, int(cfg["views"]), cfg["seed"]))
            R.write_views(out / "views.csv", views)
            print(f"{len(views)} of {len(allv)} views frozen", flush=True)
        views = R.read_views(out / "views.csv")
        RC.fetch_images(views, out, 4, False)
        for v in [v for v in views if v["projection"] == "equirect"]:
            try:
                RC.pano_image(v, out, False)
            except Exception as err:  # noqa: BLE001
                print(f"{v['id']}: panorama not fetched ({err})", flush=True)
        RC.write_attribution(views, out / "ATTRIBUTION.csv")
        if args.labels:
            labels = RC.Labels(out, args.model, args.device)
            for v in views:
                try:
                    RC.real_spec(v, out, labels, False)
                except Exception as err:  # noqa: BLE001
                    print(f"{v['id']}: not labelled ({err})", flush=True)
        # top-down tiles and their aerial photos
        tiles = tile_views(p, mdir, box, int(cfg["tiles"]), float(cfg["tile_m"]))
        top = out / "top"
        top.mkdir(exist_ok=True)
        R.write_views(top / "views.csv", tiles)
        (top / "tiles.json").write_text(json.dumps({t["id"]: t["_bbox"] for t in tiles}, indent=1))
        shutil.copy(out / "run.json", top / "run.json")
        c = p.get("country", "none")
        for t in tiles:
            for cc, sub in ((c, "aerial"), (aerial.PREVIOUS.get(c), "aerial_prev")):
                if cc and aerial.available(cc):
                    try:
                        aerial.ortho(cc, *t["_bbox"], 512, cache=top / sub / f"{t['id']}.jpg")
                    except Exception as err:  # noqa: BLE001
                        print(f"{t['id']}: {sub} not fetched ({err})", flush=True)
        if p.get("pairs", False) and not (out / "pairs_summary.json").exists():
            if any(v["projection"] == "equirect" for v in views):
                subprocess.run(CHECK + ["pairs", str(ROOT / p["experiment"]), "--out", str(out)], check=False)
        print(f"{p['name']}: {len(views)} views, {len(tiles)} tiles"
              + (f", aerial {c}" if aerial.available(c) else ", no open aerial photo"), flush=True)


def cmd_freeze_top(args):
    """A further frozen top-down set: the same squares (and aerial photos) as "top", the camera at another height
    with the field of view that still covers the square (lower: less sky-atmosphere haze, more building lean)."""
    cfg = load(args.pilot)
    for p in places(cfg, args.places):
        fz = Path(args.root) / "frozen" / p["name"]
        src = fz / "top"
        if not (src / "views.csv").exists():
            continue
        dst = fz / args.name
        dst.mkdir(exist_ok=True)
        vs = R.read_views(src / "views.csv")
        half = float(cfg["tile_m"]) / 2
        for v in vs:
            v["height_m"] = args.height
            v["hfov"] = round(math.degrees(2 * math.atan(half / args.height)), 3)
        R.write_views(dst / "views.csv", vs)
        shutil.copy(src / "run.json", dst / "run.json")
        print(f"{p['name']}: {len(vs)} squares at {args.height:.0f} m ({vs[0]['hfov'] if vs else '-'} deg) in {dst}")


def street_candidates(recs, box, size=768, spacing=None, offsets=None, log=print):
    """Every photo of the box as a street-set candidate view (realism.select: daytime, thinned to one per spacing m,
    source and heading sector); a panorama gives one cut per offset (all round: its kerb-side views too), pitched
    up by streetset.PANO_PITCH."""
    from coupledcarla import streetset as S
    views = R.select(recs, box, spacing_m=spacing or S.SPACING_M, pano_offsets=offsets or S.PANO_OFFSETS,
                     size=size, log=log)
    for v in views:     # panorama cuts look a little up (streetset.PANO_PITCH): facades in, the camera car's roof out
        if v["projection"] == "equirect":
            v["pitch"] = round(float(v.get("pitch") or 0.0) + S.PANO_PITCH, 2)
    return views


def _host_answers(host, timeout=4.0):
    """Whether a photo host takes a connection on port 443 (once per host and run)."""
    import socket
    seen = _host_answers.__dict__.setdefault("seen", {})
    if host not in seen:
        try:
            socket.create_connection((host.split(":")[0], 443), timeout=timeout).close()
            seen[host] = True
        except OSError:
            seen[host] = False
    return seen[host]


def street_photo_groups(v, out, labels, dead_hosts=None):
    """The groups of a candidate's own frame (a panorama cut at the view, or the photo), segmented at the frame's
    width under its own cache name (sel_<id>): quicker than the scorer's whole-panorama labels at 2048 px, and
    never mixed with them. dead_hosts: hosts whose photo URL failed once; their photos are fetched from the
    source's second URL first (KartaView's old storage hosts no longer answer, its CDN does), and a failing host
    is added to it."""
    import realism_check as RC
    from urllib.parse import urlparse
    from PIL import Image
    host = urlparse(v.get("url") or "").netloc
    dead = dead_hosts if dead_hosts is not None else set()
    if host and v.get("url_sd") and host not in dead and not _host_answers(host):
        dead.add(host)          # a photo from it would wait minutes for each URL's time-out before the second URL
    sd = host in dead and bool(v.get("url_sd"))
    try:
        if v["projection"] == "equirect":      # the cut at the view's heading and pitch, as the scorer cuts it
            pano = np.asarray(Image.open(RC.pano_image(v, out, sd)).convert("RGB"))
            p0 = float(v.get("pitch") or 0.0)
            rgb = R.reproject(pano, "equirect", v["width"], v["height"], v["hfov"], pitch=p0,
                              src_yaw=float(v["src_heading"]) - float(v["heading"]))
            name = f"sel_{v['id']}_p{p0:+.0f}"
        else:
            rgb = np.asarray(Image.open(RC.real_image(v, out, sd)).convert("RGB"))
            name = f"sel_{v['id']}"
    except Exception:
        if host:
            dead.add(host)
        raise
    return R.groups_of(labels(name, rgb, rgb.shape[1]))


def off_water(views, mdir, log=None):
    """The views without those whose camera stands over the map's water off its lanes (streetset.Scene.where
    "water"): a photo taken on a quay whose GPS fell a few metres into the canal is rendered from the canal bed,
    looking at the quay wall from below (Delft, round r77x: 6 of 80 frozen views and 5 of 50 street views, spot
    score 0.20 and 0.19 against 0.34 and 0.38 for the rest). A map without water, or without geo.net.xml for the
    photos' positions, keeps every view."""
    from coupledcarla import streetset as S
    log = log or (lambda m: print(m, flush=True))
    mdir = Path(mdir)
    if not (mdir / "geo.net.xml").exists():
        return views
    scene = S.Scene.from_map(mdir, log=lambda m: None)
    if scene.water is None:
        return views
    to_xy = S.LonLat(mdir / "geo.net.xml")
    kept = [v for v in views if scene.where(*to_xy(float(v["lat"]), float(v["lon"]))) != "water"]
    if len(kept) < len(views):
        log(f"{mdir.name}: {len(views) - len(kept)} of {len(views)} candidate views stand over the water "
            f"(the photo's position off the quay): left out")
    return kept


def street_geometry(cands, scene, to_xy):
    """The geometry part of the street set's selection: (kept [(view, features, score)], dropped {reason: n})."""
    from coupledcarla import streetset as S
    from coupledcarla.geo import heading_to_yaw
    kept, dropped = [], {}
    for v in cands:
        x, y = to_xy(v["lat"], v["lon"])
        f = scene.features(x, y, heading_to_yaw(v["heading"]), v["hfov"], v["width"], v["height"],
                           float(v["height_m"]), float(v.get("pitch") or 0.0))
        why = S.geometry_ok(f)
        if why:
            dropped[why] = dropped.get(why, 0) + 1
            continue
        kept.append((v, f, S.geometry_score(f)))
    return kept, dropped


def street_pick(scored, n, seed):
    """The set: the best 2n by score, then n of them spread over the box (spread: farthest-point order); one view
    per photo (a panorama's best cut)."""
    best, seen = [], set()
    for v, f, sc in sorted(scored, key=lambda t: -t[2]):
        if v["src_id"] in seen:
            continue
        seen.add(v["src_id"])
        best.append(dict(v, _f=f, _score=sc))
        if len(best) >= 2 * n:
            break
    return R.route_order(spread(best, n, seed))


STREET_FIELDS = ("street_class", "where", "kerb_m", "facade_m", "near_share", "ray_median_m", "building_pred",
                 "wall_mid", "parked", "props", "geometry_score", "photo_road", "photo_sidewalk", "photo_building",
                 "photo_vehicle", "photo_sky", "content_score", "score")


def cmd_freeze_street(args):
    """A street-level view set (coupledcarla/streetset.py) in frozen/<place>/<name>/: views.csv, run.json (the
    photos' cache, as the place's frozen views), ATTRIBUTION.csv and street.csv (each view's geometry and content);
    selection.json counts what each step kept."""
    import realism_check as RC
    from coupledcarla import config
    from coupledcarla import streetset as S
    cfg = load(args.pilot)
    listed = RC.load_exclusions(str(EXCLUDE))
    n = args.n or int(cfg.get("street_views", 40))
    for p in places(cfg, args.places):
        fz = Path(args.root) / "frozen" / p["name"]
        out = fz / args.name
        out.mkdir(parents=True, exist_ok=True)
        _, mdir, box = _map(p)
        gexp = p.get("twin") if p.get("twin") and not args.no_twin else p["experiment"]
        gcfg = config.load(str(ROOT / gexp))
        gdir = config.map_dir(gcfg)
        if args.maps:       # the maps' folders somewhere else (a machine without the repo's maps/)
            mdir, gdir = Path(args.maps) / mdir.name, Path(args.maps) / gdir.name
        gbox = json.loads((gdir / "meta.json").read_text())["bbox"]
        box = [max(box[0], gbox[0]), max(box[1], gbox[1]), min(box[2], gbox[2]), min(box[3], gbox[3])]
        print(f"== {p['name']}: photos of {mdir.name}, geometry of {gdir.name}, box {box}", flush=True)
        if (fz / "run.json").exists() and not args.photos_here:
            shutil.copy(fz / "run.json", out / "run.json")       # the same photo cache as the street views
        else:
            RC.set_photos_dir(out, mdir)
        recs = R.fetch(mdir, json.loads((mdir / "meta.json").read_text())["bbox"],
                       sources=p.get("sources", "panoramax,kartaview,commons").split(","))
        cands = street_candidates(recs, box, size=args.size)
        cands = [v for v in cands if str(v["id"]) not in listed and str(v["src_id"]) not in listed]
        speeds = S.sequence_speeds(recs)        # sequences from cars and bikes out: their mount is in every frame
        by_vehicle = [v for v in cands if speeds.get((v["source"], v.get("sequence")), 0.0) > S.MAX_SPEED_KMH]
        cands = [v for v in cands if speeds.get((v["source"], v.get("sequence")), 0.0) <= S.MAX_SPEED_KMH]
        print(f"{p['name']}: {len(by_vehicle)} candidate views from sequences faster than {S.MAX_SPEED_KMH:.0f} km/h "
              f"(a camera on a car or a bike) left out", flush=True)
        scene = S.Scene.from_map(gdir)
        to_xy = S.LonLat(gdir / "geo.net.xml")
        geo_kept, geo_dropped = street_geometry(cands, scene, to_xy)
        print(f"{p['name']}: {len(cands)} candidate views, {len(geo_kept)} pass the geometry; left out: "
              + ", ".join(f"{k} {v}" for k, v in sorted(geo_dropped.items(), key=lambda kv: -kv[1])), flush=True)
        # the photos' own content, best geometry first, until n views are kept (at most args.check photos looked at)
        labels = RC.Labels(out, args.model, args.device)
        geo_kept.sort(key=lambda t: -t[2])
        kept, content_dropped, looked, seen, dead = [], {}, 0, set(), set()
        for v, f, gs in geo_kept:
            if looked >= args.check or len(kept) >= args.pool:
                break
            if v["src_id"] in seen and v["projection"] != "equirect":
                continue
            looked += 1
            try:
                g = street_photo_groups(v, out, labels, dead)
            except Exception as err:  # noqa: BLE001 - a photo that cannot be had is left out
                content_dropped["no photo"] = content_dropped.get("no photo", 0) + 1
                print(f"{v['id']}: no photo ({type(err).__name__}: {str(err)[:80]})", flush=True)
                continue
            fr = R.fractions(g)
            why = street_photo(g, v["id"], listed) or S.content_ok(fr, f.get("building_pred"), own=S.own_vehicle(g),
                                                                   ignored=float((g == R.IGNORE).mean()))
            if why:
                key = "building share off the map's" if why.startswith("building share") else why.split(" (")[0]
                content_dropped[key] = content_dropped.get(key, 0) + 1
                continue
            seen.add(v["src_id"])
            cs = S.content_score(fr)
            f = dict(f, street_class=S.street_class(f), geometry_score=round(gs, 3),
                     **{f"photo_{k}": round(float(fr.get(k, 0.0)), 3) for k in ("road", "sidewalk", "building",
                                                                                 "vehicle", "sky")},
                     content_score=round(cs, 3))
            kept.append((v, f, gs + cs))
            if looked % 25 == 0:
                print(f"{p['name']}: {looked} photos looked at, {len(kept)} kept", flush=True)
        chosen = street_pick(kept, n, cfg["seed"])
        for v in chosen:
            v["_f"]["score"] = round(v["_score"], 3)
        # poses sampled on the map's pavements, without a photo (the pick pages: render beside render; no index):
        # at least args.sample, and as many as the photos fell short of n
        k_s = max(args.sample, n - len(chosen)) if args.sample >= 0 else 0
        times = sorted(v["local_time"] for v in R.read_views(fz / "views.csv")) if (fz / "views.csv").exists() else []
        times = [t for t in times if t]
        local = times[len(times) // 2] if times else "2024-06-21 13:00"
        s_, w_, n_, e_ = box
        sampled = S.sample_views(scene, k_s, cfg["seed"],
                                 inside=lambda x, y: s_ <= to_xy.inverse(x, y)[0] <= n_
                                 and w_ <= to_xy.inverse(x, y)[1] <= e_) if k_s else []
        twin = []
        for k, (x, y, yaw, f) in enumerate(sampled):
            lat, lon = to_xy.inverse(x, y)
            twin.append(dict(S.sampled_view(k, lat, lon, yaw, local),
                             _f=dict(f, street_class="sampled", geometry_score=round(S.geometry_score(f), 3),
                                     score=round(S.geometry_score(f), 3))))
        chosen = chosen + R.route_order(twin)
        R.write_views(out / "views.csv", chosen)
        RC.write_attribution([v for v in chosen if v["source"] != "twin"], out / "ATTRIBUTION.csv")
        with (out / "street.csv").open("w", newline="") as fh:
            wr = csv.DictWriter(fh, ["id"] + list(STREET_FIELDS), extrasaction="ignore")
            wr.writeheader()
            for v in chosen:
                wr.writerow({"id": v["id"], **{k: (round(x, 2) if isinstance(x, float) else x)
                                               for k, x in v["_f"].items()}})
        classes = {}
        for v in chosen:
            classes[v["_f"]["street_class"]] = classes.get(v["_f"]["street_class"], 0) + 1
        sel = {"place": p["name"], "photos_of": mdir.name, "geometry_of": gdir.name, "box": box,
               "candidates": len(cands), "from_vehicles": len(by_vehicle), "geometry_kept": len(geo_kept),
               "geometry_dropped": geo_dropped,
               "photos_looked_at": looked, "content_kept": len(kept), "content_dropped": content_dropped,
               "chosen": len(chosen), "with_photo": len(chosen) - len(twin), "sampled_without_photo": len(twin),
               "local_time_of_sampled": local, "classes": classes, "n": n, "seed": cfg["seed"],
               "by_source": {s_: sum(1 for v in chosen if v["source"] == s_) for s_ in sorted({v["source"]
                                                                                             for v in chosen})},
               "parked_in_view": sum(v["_f"].get("parked", 0) for v in chosen),
               "props_in_view": sum(v["_f"].get("props", 0) for v in chosen)}
        (out / "selection.json").write_text(json.dumps(sel, indent=1))
        print(f"{p['name']}: {len(chosen)} street-level views ({', '.join(f'{k} {v}' for k, v in classes.items())}): "
              f"{len(chosen) - len(twin)} with a photo, from {len(kept)} that pass the photo check of {looked} looked "
              f"at, and {len(twin)} sampled on the map without one; {out}", flush=True)


def _round_dir(args, rnd, name):
    return Path(args.root) / "rounds" / rnd / name


def _set_dir(args, rnd, name):
    """A place's folder of a round for compare / objects: the street views, or a further set (--set street)."""
    d = _round_dir(args, rnd, name)
    return d / args.set if getattr(args, "set", None) else d


PEOPLE_FLAGS = ("--people", "--no-people", "--people-rows")
PEOPLE_VALUED = ("--people-scale", "--bike-scale", "--people-calibration", "--walker-hold")


def street_only(extra):
    """The render options without the people's (--people, --no-people, --people-rows, --people-scale X,
    --bike-scale X, --people-calibration X): the top-down tiles stay without pedestrians and cyclists, whatever the
    street views get."""
    out, skip = [], False
    for a in extra:
        if skip:
            skip = False
            continue
        if a in PEOPLE_FLAGS or a.startswith(tuple(f"{v}=" for v in PEOPLE_VALUED)):
            continue
        if a in PEOPLE_VALUED:
            skip = True
            continue
        out.append(a)
    return out


def is_street_set(d):
    """Whether a view set's folder (frozen/<place>/<set> or a round's) holds street-level views (freeze-street: rendered
    and scored as the street views are) rather than top-down squares (freeze-top: kind "topdown")."""
    f = Path(d) / "views.csv"
    if not f.exists():
        return False
    with f.open(newline="") as fh:
        kinds = {r.get("kind") for r in csv.DictReader(fh)}
    return bool(kinds) and kinds != {"topdown"}


def cmd_render(args):
    """Renders each place's views and sets (a realism_check render each); exits 1 when one of them failed (a server
    time-out ends it early), so a job script that retries sees it: up to round 75 it exited 0 whatever happened."""
    cfg = load(args.pilot)
    failed = []

    def run(name, cmd):
        rc = subprocess.run(cmd, check=False).returncode
        if rc == SERVER_LOST:
            # the server stopped answering: the other sets would each wait for its time-out (r73k EhvCentre:
            # 10 min on a level load after the server had crashed, then 1 min per set); the caller restarts it
            print(f"{name}: the server stopped answering; the rest left for the next run", flush=True)
            sys.exit(SERVER_LOST)
        if rc != 0:
            failed.append(f"{name} (exit {rc})")
    for p in places(cfg, args.places):
        if args.twins and not p.get("twin"):
            continue
        fz = Path(args.root) / "frozen" / p["name"]
        out = _round_dir(args, args.round, p["name"])
        (out / "top").mkdir(parents=True, exist_ok=True)
        for f in ("views.csv", "run.json", "pairs_summary.json", "ATTRIBUTION.csv"):
            if (fz / f).exists():
                shutil.copy(fz / f, out / f)
        for f in ("views.csv", "run.json"):
            shutil.copy(fz / "top" / f, out / "top" / f)
        extra_sets = [t for t in args.top_sets.split(",")[1:] if (fz / t / "views.csv").exists()]
        for t in extra_sets:
            (out / t).mkdir(parents=True, exist_ok=True)
            for f in ("views.csv", "run.json", "ATTRIBUTION.csv"):
                if (fz / t / f).exists():
                    shutil.copy(fz / t / f, out / t / f)
        exp = str(ROOT / (p["twin"] if args.twins else p["experiment"]))
        if args.twins:      # the twin's box is smaller than the 0.9.16 map's: only the views and squares inside it
            import realism_check as RC
            _, tdir, tb = RC._map(exp)
            for f in [out / "views.csv", out / "top" / "views.csv"] + [out / t / "views.csv" for t in extra_sets]:
                vs = [v for v in R.read_views(f) if tb[0] <= v["lat"] <= tb[2] and tb[1] <= v["lon"] <= tb[3]]
                R.write_views(f, vs)
                print(f"{p['name']}: {len(vs)} views in the twin's box ({f.parent.name})", flush=True)
        print(f"== {p['name']}: street views", flush=True)
        run(f"{p['name']} street views", CHECK + ["render", exp, "--out", str(out), "--port", str(args.port),
                                                  "--budget-min", str(args.budget_min)] + args.extra)
        print(f"== {p['name']}: top-down tiles", flush=True)
        run(f"{p['name']} top", CHECK + ["render", exp, "--out", str(out / "top"), "--port", str(args.port),
                                         "--yaw-margin", "0", "--pitch-margin", "0", "--weather", "ClearNoon",
                                         "--moving-cars", "0", "--first-settle", "80", "--settle", "20",
                                         "--no-people"] + street_only(args.extra))
        for t in extra_sets:
            if is_street_set(out / t):      # a street-level set (freeze-street): rendered as the street views are
                print(f"== {p['name']}: street-level set {t}", flush=True)
                run(f"{p['name']} {t}", CHECK + ["render", exp, "--out", str(out / t), "--port", str(args.port),
                                                 "--budget-min", str(args.budget_min)] + args.extra)
                continue
            print(f"== {p['name']}: top-down set {t}", flush=True)
            run(f"{p['name']} {t}", CHECK + ["render", exp, "--out", str(out / t), "--port", str(args.port),
                                             "--yaw-margin", "0", "--pitch-margin", "0", "--weather", "ClearNoon",
                                             "--moving-cars", "0", "--first-settle", "80", "--settle", "20",
                                             "--no-people"] + street_only(args.extra))
    if failed:
        print("render failed: " + ", ".join(failed), flush=True)
        sys.exit(1)


def footprint_iou(mdir, render_row, sem):
    """IoU of the render's building pixels (CARLA's labels) with the map's building footprints (buildings.json:
    3DBAG / national data where measured, else OSM / Overture) rasterised in the same frame (north up, ground scale);
    also the IoU restricted to measured footprints. Tests where the generator put buildings, not how they look."""
    from PIL import Image, ImageDraw
    b = getattr(footprint_iou, "_cache", {}).get(str(mdir))
    if b is None:
        f = Path(mdir) / "buildings.json"
        b = json.loads(f.read_text()) if f.exists() else []
        footprint_iou._cache = {str(mdir): b}
    if not b:
        return {}
    W = sem.shape[1]
    cx, cy = float(render_row["x"]), float(render_row["y"])
    dz = float(render_row["cam_z"]) - float(render_row["ground_z"])
    half = dz * math.tan(math.radians(float(render_row["wide_hfov"])) / 2)
    k = W / (2 * half)
    out = {}
    for name, keep in (("bld_iou", lambda r: True), ("bld_iou_measured", lambda r: r.get("s") in MEASURED)):
        im = Image.new("L", (W, sem.shape[0]), 0)
        d = ImageDraw.Draw(im)
        n = 0
        for r in b:
            if not keep(r):
                continue
            pts = [((x - cx) * k + W / 2, (y - cy) * k + sem.shape[0] / 2) for x, y in r["p"]]
            if any(0 <= px < W and 0 <= py < sem.shape[0] for px, py in pts):
                d.polygon(pts, fill=1)
                n += 1
        if not n:
            continue
        fp = np.asarray(im) > 0
        bl = np.isin(sem, (3, 4))       # CARLA 0.9.14+ labels: building, wall
        union = (fp | bl).sum()
        out[name] = round(float((fp & bl).sum() / union), 4) if union else None
    return out


def _top_scores(p, fz, out, perc, sub="top"):
    from PIL import Image
    _, mdir, _ = _map(p)
    rinfo = {}
    if (out / sub / "renders.csv").exists():
        with (out / sub / "renders.csv").open(newline="") as f:
            rinfo = {r["id"]: r for r in csv.DictReader(f)}
    rows = []
    tiles = R.read_views(fz / sub / "views.csv")
    a_dir, prev_dir = fz / "top" / "aerial", fz / "top" / "aerial_prev"
    with_photo = [t["id"] for t in tiles if (a_dir / f"{t['id']}.jpg").exists()]
    ids = with_photo or [t["id"] for t in tiles]       # no open aerial photo: the footprint check only
    for k, tid in enumerate(ids):
        row = {"id": tid}
        rp = out / sub / "renders" / f"{tid}.png"
        if not with_photo:
            sp = out / sub / "renders" / f"{tid}_sem.png"
            if sp.exists() and tid in rinfo:
                row.update({f"render_{m}": v for m, v in footprint_iou(mdir, rinfo[tid],
                                                                         np.asarray(Image.open(sp))).items()})
            rows.append(row)
            continue
        real = np.asarray(Image.open(a_dir / f"{tid}.jpg").convert("RGB"))
        if rp.exists():
            row.update({f"render_{m}": v for m, v in aerial.topdown_metrics(real, np.asarray(
                Image.open(rp).convert("RGB")), perc).items()})
            sp = out / sub / "renders" / f"{tid}_sem.png"
            if sp.exists() and tid in rinfo:
                row.update({f"render_{m}": v for m, v in footprint_iou(mdir, rinfo[tid],
                                                                         np.asarray(Image.open(sp))).items()})
        other = ids[(k + 1) % len(ids)]       # another tile of the box: the "random place" baseline
        if other != tid:
            o = np.asarray(Image.open(a_dir / f"{other}.jpg").convert("RGB"))
            row.update({f"random_{m}": v for m, v in aerial.topdown_metrics(real, o, perc).items()})
        if (prev_dir / f"{tid}.jpg").exists():
            o = np.asarray(Image.open(prev_dir / f"{tid}.jpg").convert("RGB"))
            row.update({f"same_{m}": v for m, v in aerial.topdown_metrics(real, o, perc).items()})
        rows.append(row)
    if not rows:
        return {}
    with (out / sub / "topdown.csv").open("w", newline="") as f:
        keys = sorted({k for r in rows for k in r})
        wr = csv.DictWriter(f, fieldnames=keys)
        wr.writeheader()
        wr.writerows(rows)
    summ = {}
    for kind in ("render", "random", "same"):
        for m in TOP_KEYS:
            xs = [r[f"{kind}_{m}"] for r in rows if f"{kind}_{m}" in r]
            if xs:
                summ[f"{kind}_{m}"] = round(float(np.median(xs)), 4)
    summ["tiles"] = sum(1 for r in rows if "render_veg_iou" in r or "render_bld_iou" in r)
    for m in TOP_KEYS:      # index where an earlier photo of the same place exists, else the lift over random
        r_, lo, hi = summ.get(f"render_{m}"), summ.get(f"random_{m}"), summ.get(f"same_{m}")
        if r_ is not None and lo is not None:
            summ[f"lift_{m}"] = round(r_ - lo, 4)
            if hi is not None and abs(hi - lo) > 1e-6:
                summ[f"index_{m}"] = round((r_ - lo) / (hi - lo), 3)
    return summ


# ---------------------------------------------------------------- the place's own scale (random photo pairs)

def photo_at_view(v, fz, labels):
    """(rgb, groups) of a frozen view's real photo at the view's size and stated pose: a pinhole photo scaled, a
    panorama cut at the view's heading and pitch (its labels cut the same way)."""
    import realism_check as RC
    from PIL import Image
    w, h, hfov = int(v["width"]), int(v["height"]), float(v["hfov"])
    spec = RC.real_spec(v, fz, labels)
    if spec[0] == "pano":
        _, prgb, pl, src_yaw = spec
        p0 = float(v.get("pitch") or 0.0)
        g = R.reproject(R.groups_of(pl), "equirect", w, h, hfov, pitch=p0, src_yaw=src_yaw, nearest=True)
        return R.reproject(prgb, "equirect", w, h, hfov, pitch=p0, src_yaw=src_yaw), g
    _, rgb, lab = spec
    g = R.groups_of(lab)
    if g.shape[:2] != (h, w):
        g = np.asarray(Image.fromarray(g).resize((w, h), Image.NEAREST))
    if rgb.shape[:2] != (h, w):
        rgb = np.asarray(Image.fromarray(rgb).resize((w, h), Image.BILINEAR))
    return rgb, g


def street_photo(g, vid, listed=None):
    """Why a photo (its groups at the stated pose) is not a street view, or "" (realism_check.not_street's rule)."""
    import realism_check as RC
    if listed and str(vid) in listed:
        return listed[str(vid)]
    fr = R.fractions(g)
    return RC.not_street({"id": vid, "nom_real_road": fr["road"], "nom_real_sidewalk": fr["sidewalk"],
                          "nom_real_sky": fr["sky"]})


def pair_metrics(a, b, hfov, perc=None):
    """The spot score's parts for photo a against photo b (each (rgb, groups); b scaled to a's size), with no
    alignment: what two photos of different places in the same box score."""
    from PIL import Image
    from coupledcarla import streetphotos as SP
    (ra, ga), (rb, gb) = a, b
    h, w = ga.shape[:2]
    if gb.shape[:2] != (h, w):
        gb = np.asarray(Image.fromarray(gb).resize((w, h), Image.NEAREST))
        rb = np.asarray(Image.fromarray(rb).resize((w, h), Image.BILINEAR))
    m = {"al_miou_coarse": R.compare_labels(ga, gb, hfov)["miou_coarse"],
         "boundary_f": SP.boundary_f(R.COARSE[ga], R.COARSE[gb])}
    if perc is not None:
        m.update({k: v for k, v in perc(ra, rb).items() if k in ("dino_patch", "dino_global")})
    m["spot_score"] = SP.spot_score(m)
    return m


def random_pairs(photos, metric, per=RANDOM_PER_VIEW, seed=1):
    """photos: [(id, photo)] of one place's street views; each against `per` others drawn at random (fixed seed).
    metric(a, b) -> dict. Returns the rows (id, other, metrics)."""
    rng = random.Random(seed)
    rows = []
    for k, (vid, ph) in enumerate(photos):
        others = [i for i in range(len(photos)) if i != k]
        for j in rng.sample(others, min(per, len(others))):
            rows.append({"id": vid, "other": photos[j][0], **metric(ph, photos[j][1])})
    return rows


def summarise_pairs(rows):
    """{n, mean: {key: mean}, median: {key: median}} over the rows (NaN left out per key)."""
    out = {"n": len(rows), "mean": {}, "median": {}}
    for k in SHIFT_KEYS:
        xs = [_f(r.get(k)) for r in rows]
        xs = [x for x in xs if x is not None]
        if xs:
            out["mean"][k] = round(float(np.mean(xs)), 4)
            out["median"][k] = round(float(np.median(xs)), 4)
    return out


def pairs_file(fz, ids):
    """frozen/<place>/random_pairs_<n>_<hash>.json: the random photo pairs of one set of the place's views (all its
    frozen views, or the ones a round of its twin rendered: the twin's box can be smaller)."""
    import hashlib
    ids = sorted(str(i) for i in ids)
    return Path(fz) / f"random_pairs_{len(ids)}_{hashlib.sha1(','.join(ids).encode()).hexdigest()[:8]}.json"


def place_random_pairs(p, root, perc, labels_model, device=None, listed=None, again=False, views_csv=None):
    """The place's own random photo pairs: each of its street photos against RANDOM_PER_VIEW others drawn at random,
    no alignment (views_csv: the views of a round, else all the place's frozen views). Needs no panoramas, so every
    place has them. Cached in the frozen folder (pairs_file; the photo labels come from the scorer's cache); made
    again with again=True."""
    import realism_check as RC
    fz = Path(root) / "frozen" / p["name"]
    src = Path(views_csv) if views_csv else fz / "views.csv"
    if not src.exists():
        return None
    views = R.read_views(src)
    dest = pairs_file(fz, [v["id"] for v in views])
    if dest.exists() and not again:
        return json.loads(dest.read_text())
    labels = RC.Labels(fz, labels_model, device)
    photos, skipped = [], {}
    for v in views:
        try:
            ph = photo_at_view(v, fz, labels)
        except Exception as err:  # noqa: BLE001 - a photo that cannot be had is left out
            skipped[v["id"]] = f"no photo ({err})"
            continue
        why = street_photo(ph[1], v["id"], listed)
        if why:
            skipped[v["id"]] = why
            continue
        photos.append((v["id"], ph, float(v["hfov"])))
    rows = random_pairs([(i, (ph, hf)) for i, ph, hf in photos],
                        lambda a, b: pair_metrics(a[0], b[0], a[1], perc))
    res = {"place": p["name"], "views": len(photos), "per_view": RANDOM_PER_VIEW, "skipped": skipped,
           "views_from": str(src),
           "method": "each street photo against random others of the same place, scaled to its size, no alignment; "
                     "coarse IoU, boundary F, DINOv2 patch (and global) similarity; spot = their mean",
           **summarise_pairs(rows)}
    dest.write_text(json.dumps(res, indent=1))
    with dest.with_suffix(".csv").open("w", newline="") as f:
        keys = list(dict.fromkeys(k for r in rows for k in r))
        wr = csv.DictWriter(f, fieldnames=keys)
        wr.writeheader()
        wr.writerows([{k: (round(x, 4) if isinstance(x, float) else x) for k, x in r.items()} for r in rows])
    return res


def place_scale(rr, own_panos, own_random=None, ref_random=None, ref="ehv_centre"):
    """The real-vs-real scale of a place's index: (scale, about).

    - Its own panorama pairs (own_panos: at least MIN_PAIRS neighbour and random pairs): rr as it is.
    - Else rr is the reference place's scale. With MIN_RANDOM random photo pairs of its own and of the reference
      place (place_random_pairs, same method), the zero moves by the difference of their mean (place - reference)
      for the parts the pairs measure, and so does the same-street end: the reference's span is kept, as there are
      too few neighbour pairs here to measure one. The reference place itself is unchanged.
    - Else the reference's scale unchanged (as before round 73)."""
    if own_panos:
        return rr, {"kind": "own panoramas"}
    ok = all(x and x.get("n", 0) >= MIN_RANDOM and x.get("mean") for x in (own_random, ref_random))
    if not ok or not rr or "random" not in rr:
        return rr, {"kind": f"{ref} (too few random photo pairs of its own)" if not ok else ref}
    shift = {k: own_random["mean"][k] - ref_random["mean"][k] for k in SHIFT_KEYS
             if k in own_random["mean"] and k in ref_random["mean"]}
    out = json.loads(json.dumps(rr))
    for kind in ("random", "neighbour", "same"):
        for k, d in shift.items():
            if kind in out and out[kind].get(k) is not None:
                out[kind][k] = out[kind][k] + d
    return out, {"kind": f"own random photo pairs, {ref}'s same-street span", "ref": ref,
                 "shift": {k: round(v, 4) for k, v in shift.items()},
                 "random_pairs": {"own": own_random["n"], "ref": ref_random["n"],
                                  "own_spot": own_random["mean"].get("spot_score"),
                                  "ref_spot": ref_random["mean"].get("spot_score")}}


def kept_means(out, summ):
    """Means over the kept views (compare.csv minus the excluded ones) of the index's measures."""
    rows = _rows(out / "compare.csv") or {}
    ex = set((summ or {}).get("excluded", {}))
    kept = [r for i, r in rows.items() if i not in ex and not r.get("excluded")]
    res = {"n": len(kept)}
    for k in INDEX_KEYS:
        xs = [_f(r.get(k)) for r in kept]
        xs = [x for x in xs if x is not None]
        if xs:
            res[k] = round(float(np.mean(xs)), 4)
    return res


def cmd_random_pairs(args):
    """Each place's own random photo pairs (place_random_pairs: all its frozen views, or --round's), the zero of its
    index (place_scale)."""
    import realism_check as RC
    from coupledcarla.streetphotos import Perceptual
    cfg = load(args.pilot)
    listed = RC.load_exclusions(args.exclude)
    perc = Perceptual(args.dino_model, args.device)
    for p in places(cfg, args.places):
        vc = _round_dir(args, args.round, p["name"]) / "views.csv" if args.round else None
        if vc is not None and not vc.exists():
            continue
        res = place_random_pairs(p, args.root, perc, args.model, args.device, listed, again=args.again, views_csv=vc)
        if res:
            print(f"{p['name']}: {res['n']} random photo pairs over {res['views']} street photos; mean "
                  + ", ".join(f"{k} {v:.3f}" for k, v in res["mean"].items()), flush=True)


def _street_part(p, args, fz, out, own_ok, perc, listed, align, lens=None):
    """realism_check compare on a folder of street renders (the street views, or a street-level set) and its parts
    of score.json: street (medians), street_mean, the index on the place's own scale and on the reference's, scale,
    map_score, differences. align: an earlier round's compare.csv for that folder (or None)."""
    import realism_check as RC
    if (out / "renders.csv").exists() and (args.again or align is not None or not (out / "summary.json").exists()):
        cmd = CHECK + ["compare", "--out", str(out), "--exclude", str(EXCLUDE)]
        if align is not None:
            cmd += ["--align-from", str(align)]
            if getattr(args, "pair", True) and (align.parent / "renders.csv").exists():
                cmd += ["--pair-with", str(align.parent)]       # A/B over shared pixels too (pair_* columns)
        if lens is not None:
            cmd += ["--lens", lens]
        if not args.perceptual:
            cmd.append("--no-perceptual")
        subprocess.run(cmd + (["--device", args.device] if args.device else []), check=False)
        if not (out / "summary.json").exists() and args.device != "cpu":
            # the GPU is shared (another helper's CARLA server can take most of it): again on the CPU
            print(f"{p['name']}: compare failed on the GPU; again on the CPU", flush=True)
            subprocess.run(cmd + ["--device", "cpu"], check=False)
    score = {}
    if not (out / "summary.json").exists():
        if (out / "renders.csv").exists():
            print(f"{p['name']}: NOT SCORED: compare gave nothing for the renders in {out}", flush=True)
            args.unscored = getattr(args, "unscored", []) + [str(out)]
        return score
    s = json.loads((out / "summary.json").read_text())
    allv = s["views"]["all"]
    means = kept_means(out, s)
    score["street"] = {k: allv.get(k) for k in ("n",) + STREET_KEYS}
    score["street"]["spot_score_mean"] = means.get("spot_score")
    score["street_mean"] = means
    rr = s.get("real_vs_real")
    own_r = ref_r = None
    if not own_ok and rr:
        own_r, ref_r = (_random_base(p, args, perc, listed, out / "views.csv"),
                        _random_base({"name": args.pairs_ref}, args, perc, listed))
    scale, about = place_scale(rr, own_ok, own_r, None if p["name"] == args.pairs_ref else ref_r, args.pairs_ref)
    if p["name"] == args.pairs_ref and not own_ok:
        about = {"kind": args.pairs_ref}
    # the headline index on the place's own scale; the one on the reference scale as reported before (round 73), so
    # earlier rounds stay comparable; both also for the mean view
    score["street_index"] = RC.realism_index(allv, scale) if scale else s.get("realism_index", {})
    score["street_index_ref"] = s.get("realism_index", {})
    score["street_index_mean"] = RC.realism_index(means, scale) if scale else {}
    score["street_index_ref_mean"] = RC.realism_index(means, rr) if rr else {}
    score["scale"] = about
    if scale is not rr and scale:
        (out / "pairs_place.json").write_text(json.dumps(scale, indent=1))
    score["map_score"] = s["map"]["score"]
    score["differences"] = dict(list(s["map"].get("differences", {}).items())[:8])
    score["pairs_scale"] = "own" if own_ok else args.pairs_ref
    return score


def own_photos(fz, out):
    """A round rendered on another machine names that machine's photo cache (run.json): when that folder is not here,
    the one of the frozen set on this machine. (score81, 2026-12: no round had its photo views scored.)"""
    src, run = fz / "run.json", out / "run.json"
    if not src.exists() or not run.exists():
        return
    here, there = json.loads(src.read_text()), json.loads(run.read_text())
    if there.get("photos") and not Path(there["photos"]).is_dir() and Path(here.get("photos") or "").is_dir():
        run.write_text(json.dumps({**there, "photos": here["photos"], "map": here.get("map", there.get("map"))}, indent=1))


def score_lens(args, align):
    """realism_check compare --lens for a round: --lens when given; else the rule of the --align-from round (an A/B
    compares both rounds' photos the same way: a round scored before round 76 had none, "off"); else the default."""
    import realism_check as RC
    if getattr(args, "lens", None):
        return str(args.lens)
    if align is not None:
        r = RC.round_lens(Path(align).parent)
        return "off" if r is None else f"{r['max_hfov']:g}"
    return RC.DEFAULT_LENS


def mapillary_cache(photos):
    """Mapillary graph records cached in a photo folder (its image search per box and per-image details), by id."""
    recs = {}
    d = Path(photos) / "mapillary"
    for sub in ("search", "images"):
        for f in sorted((d / sub).glob("*.json")) if (d / sub).exists() else []:
            try:
                data = json.loads(f.read_text())
            except ValueError:
                continue
            for x in data if isinstance(data, list) else [data]:
                if isinstance(x, dict) and "id" in x:
                    recs[str(x["id"])] = x
    return recs


def fill_lens(views, photos, fetch=False, log=print):
    """Puts the photo's camera model (coupledcarla.lens LENS_FIELDS) into view rows that lack it: Mapillary's from
    the photo folder's cache, and with fetch from the graph API (cached there); other sources keep blank fields
    (pinhole at their hfov). Returns how many rows got a model."""
    from coupledcarla import lens as L
    todo = [v for v in views if v.get("source") == "mapillary" and v.get("projection") == "pinhole"
            and not str(v.get("focal") or "").strip()]
    recs = mapillary_cache(photos) if todo else {}
    missing = [v["src_id"] for v in todo if v["src_id"] not in recs or "camera_parameters" not in recs[v["src_id"]]]
    if missing and fetch:
        from coupledcarla.streetphotos import Mapillary
        recs.update(Mapillary(photos, log=log).details(missing))
    n = 0
    for v in views:
        for k in L.LENS_FIELDS:
            v.setdefault(k, "")
    for v in todo:
        x = recs.get(v["src_id"])
        if x and x.get("camera_parameters"):
            v.update(L.from_mapillary(x))
            n += 1
    if len(todo) > n:
        log(f"{len(todo) - n} Mapillary photos without camera parameters in {photos} (--fetch asks the graph API)")
    return n


def cmd_lens(args):
    """The photos' camera models in views.csv (frozen sets, or a round's copies), and how each photo is compared
    under --lens: which views lens.compare_view undistorts or crops, and how far their borders were off."""
    import realism_check as RC
    from coupledcarla import lens as L
    cfg = load(args.pilot)
    rule = L.rule(args.lens)
    rows = []
    for p in places(cfg, args.places):
        base = Path(args.root) / ("frozen" if not args.round else f"rounds/{args.round}") / p["name"]
        for d in [base] + [base / t for t in args.sets.split(",") if t and (base / t / "views.csv").exists()]:
            vp = d / "views.csv"
            if not vp.exists():
                continue
            views = R.read_views(vp)
            n = fill_lens(views, RC.photos_dir(d), args.fetch)
            for v in views:
                cv = L.compare_view(v, rule)
                if cv is v:
                    continue
                rows.append({"place": p["name"], "set": d.name if d != base else "", "id": v["id"],
                             "camera": v.get("camera", ""), "camera_type": v.get("camera_type", ""),
                             "hfov": v["hfov"], "border_shift_px": round(L.border_shift(v), 1),
                             "compared": f"{cv['width']}x{cv['height']}", "compared_hfov": cv["hfov"]})
            print(f"{p['name']}{'/' + d.name if d != base else ''}: {len(views)} views, {n} lens models filled, "
                  f"{sum(r['place'] == p['name'] for r in rows)} compared otherwise under lens {L.rule_text(rule)}",
                  flush=True)
            if args.write and n:
                bak = vp.with_name("views.csv.before-lens")
                if not bak.exists():
                    shutil.copy(vp, bak)
                R.write_views(vp, views)
    for r in rows:
        print("  " + "  ".join(f"{k}={v}" for k, v in r.items()), flush=True)
    if args.csv:
        Path(args.csv).parent.mkdir(parents=True, exist_ok=True)
        with open(args.csv, "w", newline="") as f:
            wr = csv.DictWriter(f, list(rows[0]) if rows else ["place"])
            wr.writeheader()
            wr.writerows(rows)


def cmd_score(args):
    import realism_check as RC
    cfg = load(args.pilot)
    ref_pairs = Path(args.root) / "frozen" / args.pairs_ref / "pairs_scale.json"
    listed = RC.load_exclusions(str(EXCLUDE))
    perc = None
    if args.perceptual:
        from coupledcarla.streetphotos import Perceptual
        perc = Perceptual(args.dino_model, args.device)
    for p in places(cfg, args.places):
        fz = Path(args.root) / "frozen" / p["name"]
        out = _round_dir(args, args.round, p["name"])
        if not out.exists():
            print(f"{p['name']}: no renders in {out}", flush=True)
            continue
        _defects_place(out, p["name"])
        own = fz / "pairs_summary.json"
        own_ok = own.exists() and min(json.loads(own.read_text()).get(k, {}).get("n", 0)
                                      for k in ("neighbour", "random")) >= MIN_PAIRS
        street_sets = [t for t in args.top_sets.split(",")[1:] if is_street_set(out / t)]
        for d in [out] + [out / t for t in street_sets]:
            if own_ok:
                shutil.copy(own, d / "pairs_summary.json")
            elif ref_pairs.exists():      # too few panoramas here: Eindhoven's real-vs-real scale (100 pairs)
                shutil.copy(ref_pairs, d / "pairs_summary.json")
        own_photos(fz, out)
        for t in street_sets:      # the scoring machine's photo cache, as for the street views (frozen run.json)
            if (fz / t / "run.json").exists():
                shutil.copy(fz / t / "run.json", out / t / "run.json")
        align = None
        if args.align_from:
            align = _round_dir(args, args.align_from, p["name"]) / getattr(args, "align_csv", "compare.csv")
            if not align.exists():
                print(f"{p['name']}: no {align}: alignment searched as usual", flush=True)
                align = None
        lens = score_lens(args, align)
        score = {"place": p["name"], "role": p["role"], "round": args.round, "lens": lens}
        score.update(_street_part(p, args, fz, out, own_ok, perc, listed, align, lens))
        score["top"] = _top_scores(p, fz, out, perc)
        for sub in args.top_sets.split(",")[1:]:        # further sets: top-down (top150) or street-level (street)
            if not (out / sub).exists():
                continue
            if sub in street_sets:
                if all(v.get("source") == "twin" for v in R.read_views(out / sub / "views.csv")):
                    score[sub] = {"views_without_photo": len(R.read_views(out / sub / "views.csv"))}
                    print(f"{p['name']}: {sub} (street level): no view with a photo (pick pages only)", flush=True)
                    continue
                al = None
                if align is not None and (align.parent / sub / "compare.csv").exists():
                    al = align.parent / sub / "compare.csv"
                score[sub] = _street_part(p, args, fz, out / sub, own_ok, perc, listed, al, lens)
                si = score[sub].get("street_index", {})
                print(f"{p['name']}: {sub} (street level): index {si.get('spot_score')} over "
                      f"{score[sub].get('street', {}).get('n')} views", flush=True)
            else:
                score[sub] = _top_scores(p, fz, out, perc, sub)
        (out / "score.json").write_text(json.dumps(score, indent=1))
        si, sr = score.get("street_index", {}), score.get("street_index_ref", {})
        print(f"{p['name']}: street index {si.get('spot_score')} (mean view "
              f"{score.get('street_index_mean', {}).get('spot_score')}; on {args.pairs_ref}'s scale "
              f"{sr.get('spot_score')}; scale: {score.get('scale', {}).get('kind')}), top veg IoU "
              f"{score['top'].get('render_veg_iou')} (random {score['top'].get('random_veg_iou')})", flush=True)
    if getattr(args, "unscored", None):       # not a round without photos: renders that could not be compared
        raise SystemExit(f"{len(args.unscored)} set(s) of renders NOT SCORED: " + ", ".join(args.unscored))


def _random_base(p, args, perc, listed, views_csv=None):
    """A place's random photo pairs (place_random_pairs) over views_csv (default: all its frozen views): from the
    cache, else made now when DINOv2 is on (without it the pairs would lack a part of the spot score). None when
    there are none."""
    fz = Path(args.root) / "frozen" / p["name"]
    src = Path(views_csv) if views_csv else fz / "views.csv"
    if not src.exists():
        return None
    with src.open(newline="") as fh:
        f = pairs_file(fz, [r["id"] for r in csv.DictReader(fh)])
    if f.exists():
        return json.loads(f.read_text())
    if perc is None or not getattr(args, "random_pairs", True):
        return None
    try:
        return place_random_pairs(p, args.root, perc, args.model, args.device, listed, views_csv=src)
    except Exception as err:  # noqa: BLE001 - without them the reference scale is used, as before
        print(f"{p['name']}: no random photo pairs ({err})", flush=True)
        return None


COMPARE_KEYS = ("al_miou_coarse", "al_layout_tv", "dino_patch", "dino_global", "al_skyline_mae_deg", "colour_hist_sim",
                "boundary_f", "render_people_share")
PAIRED_PARTS = ("al_miou_coarse", "boundary_f", "dino_patch")
PAIR_MAX_MASKED = 0.5       # a view whose people (and their fringe) cover more of the frame is left out of the paired
                            # change: what is left of it says little about the scene (a cyclist filling the photo)
AREA_KEYS = tuple(f"al_render_{k}" for k in ("road", "sidewalk", "building", "pole_sign", "vegetation", "sky", "vehicle"))
SAME_ALIGN_DEG = 0.5


def _rows(path):
    if not path.exists():
        return None
    with path.open(newline="") as f:
        return {r["id"]: r for r in csv.DictReader(f)}


def _f(x):
    try:
        v = float(x)
    except (TypeError, ValueError):
        return None
    return None if math.isnan(v) else v


def _boot(d, n=4000, seed=0):
    """Mean of d with its 95 % bootstrap interval (fixed seed: the same numbers every time)."""
    if not d:
        return None, None, None
    rng = random.Random(seed)
    means = sorted(sum(rng.choice(d) for _ in d) / len(d) for _ in range(n))
    return sum(d) / len(d), means[int(0.025 * n)], means[int(0.975 * n) - 1]


def _cluster_means(ids, d, clusters):
    """Per-view changes d (in ids' order) averaged per cluster (clusters: id -> key, e.g. the held-out photos of
    one rendered view), so the bootstrap draws rendered views, not photos; no clusters: d unchanged."""
    if not clusters:
        return d
    g = {}
    for i, x in zip(ids, d):
        g.setdefault(clusters.get(i, i), []).append(x)
    return [sum(v) / len(v) for _, v in sorted(g.items())]


def compare_rounds(a_rows, b_rows, listed=None, scale=None, same_scene=False, clusters=None):
    """A/B on the views both rounds share, minus the reference photos that are not street views. scale: the place's
    real-vs-real spread of spot_score (neighbour - random), to give the change in index points too. same_scene: also
    minus the views whose photo and render show different scenes in round A (posefit.mismatched: the pick page's
    rule; a change of the twin cannot show there). clusters: id -> rendered view (held-out photos: several photos
    of one render count as one view in the interval; n is then the number of rendered views)."""
    import realism_check as RC
    from coupledcarla.posefit import mismatched
    ids = sorted(set(a_rows) & set(b_rows))
    out_ex = {}
    for i in ids:
        why = RC.not_street(a_rows[i], listed) or RC.not_street(b_rows[i], listed)
        if not why and same_scene and mismatched(a_rows[i]):
            why = "photo and render show different scenes: " + ",".join(mismatched(a_rows[i]))
        if why:
            out_ex[i] = why
    ids = [i for i in ids if i not in out_ex and _f(a_rows[i].get("spot_score")) is not None
           and _f(b_rows[i].get("spot_score")) is not None]

    def same(i):
        ha, hb = _f(a_rows[i].get("heading_error")), _f(b_rows[i].get("heading_error"))
        pa, pb = _f(a_rows[i].get("pitch_error")), _f(b_rows[i].get("pitch_error"))
        return None not in (ha, hb, pa, pb) and abs(ha - hb) < SAME_ALIGN_DEG and abs(pa - pb) < SAME_ALIGN_DEG

    def block(sel):
        d = _cluster_means(sel, [_f(b_rows[i]["spot_score"]) - _f(a_rows[i]["spot_score"]) for i in sel], clusters)
        m, lo, hi = _boot(d)
        res = {"n": len(d), "mean": m, "ci95": [lo, hi]}
        if clusters:
            res["photos"] = len(sel)
        if scale and m is not None:
            res["index_points"] = {"mean": m / scale, "ci95": [lo / scale, hi / scale]}
        return res
    aligned = [i for i in ids if same(i)]
    comps = {}
    for k in COMPARE_KEYS + AREA_KEYS:
        d = [_f(b_rows[i].get(k)) - _f(a_rows[i].get(k)) for i in ids
             if _f(a_rows[i].get(k)) is not None and _f(b_rows[i].get(k)) is not None]
        comps[k] = sum(d) / len(d) if d else None
    moved = sorted(ids, key=lambda i: _f(b_rows[i]["spot_score"]) - _f(a_rows[i]["spot_score"]))
    paired = None
    pids = [i for i in ids if _f(b_rows[i].get("pair_spot_score")) is not None
            and _f(b_rows[i].get("pair_a_spot_score")) is not None]
    crowded = [i for i in pids if (_f(b_rows[i].get("pair_masked")) or 0.0) > PAIR_MAX_MASKED]
    pids = [i for i in pids if i not in crowded]
    if pids:        # B scored with --pair-with A: both rounds over the pixels where neither shows people
        d = _cluster_means(pids, [_f(b_rows[i]["pair_spot_score"]) - _f(b_rows[i]["pair_a_spot_score"]) for i in pids],
                           clusters)
        m, lo, hi = _boot(d)
        paired = {"n": len(d), "mean": m, "ci95": [lo, hi], "components": {}, "crowded": crowded}
        if scale and m is not None:
            paired["index_points"] = {"mean": m / scale, "ci95": [lo / scale, hi / scale]}
        for k in PAIRED_PARTS:
            dk = [_f(b_rows[i].get(f"pair_{k}")) - _f(b_rows[i].get(f"pair_a_{k}")) for i in pids
                  if _f(b_rows[i].get(f"pair_{k}")) is not None and _f(b_rows[i].get(f"pair_a_{k}")) is not None]
            paired["components"][k] = sum(dk) / len(dk) if dk else None
    return {"views": block(ids), "same_alignment": block(aligned), "realigned": len(ids) - len(aligned),
            "paired": paired, "components": comps, "excluded": out_ex,
            "biggest_drops": [[i, round(_f(b_rows[i]["spot_score"]) - _f(a_rows[i]["spot_score"]), 4)] for i in moved[:5]],
            "biggest_gains": [[i, round(_f(b_rows[i]["spot_score"]) - _f(a_rows[i]["spot_score"]), 4)]
                              for i in moved[::-1][:5]]}


def held_clusters(d):
    """id -> rendered view of a held-out set's folder (views.csv for_view), or None for any other set."""
    f = Path(d) / "views.csv"
    if not f.exists():
        return None
    with f.open(newline="") as fh:
        rows = list(csv.DictReader(fh))
    if not rows or "for_view" not in rows[0]:
        return None
    return {r["id"]: r["for_view"] for r in rows}


def _scale(out):
    try:
        rr = json.loads((out / "pairs_summary.json").read_text())
        s = rr["neighbour"]["spot_score"] - rr["random"]["spot_score"]
        return s if abs(s) > 1e-6 else None
    except (OSError, KeyError, TypeError, ValueError):
        return None


# ---------------------------------------------------------------- street objects (coupledcarla/objectscore.py)

OBJ_CSV = "objects.csv"


def _slug(name):
    return "".join(ch if ch.isalnum() else "_" for ch in name)


def _excluded(cmp_rows, listed):
    """The views compare_rounds leaves out: reference photos that are not street views."""
    import realism_check as RC
    return {i for i, r in (cmp_rows or {}).items() if RC.not_street(r, listed)}


def objects_rows(out, views, cmp_rows, detect, segment, photo_cache, old=None):
    """objects.csv rows of one place of a round: per view, the classes' counts and area shares in the photo and in
    the render, both cut from spots/<id>.jpg (realism_check compare: the photo and the aligned render at the photo's
    size). detect(rgb) -> raw detections, segment(rgb) -> Cityscapes ids or None. The photo's raw detections and
    areas are cached in photo_cache under (view, alignment): another round with the same alignment (score
    --align-from) reuses them, so the photo side of an A/B is the same. old: rows kept from an earlier run."""
    import realism_check as RC
    from coupledcarla import objectscore as O
    old = old or {}
    rows, dets = [], {}
    for vid, c in cmp_rows.items():
        v = views.get(vid)
        sp = out / "spots" / f"{vid}.jpg"
        if v is None or not sp.exists():
            continue
        if vid in old:
            rows.append(old[vid])
            continue
        cv = RC.compared(v, out)        # the spot is at the size the photo was compared at
        w, h = int(cv["width"]), int(cv["height"])
        photo, render = RC._spot_pair(sp, w, h)
        key = f"{vid}|{_f(c.get('heading_error')) or 0:.2f}|{_f(c.get('pitch_error')) or 0:.2f}"
        row = {"id": vid}
        for side, im in (("photo", photo), ("render", render)):
            if side == "photo" and key in photo_cache:
                raw, ar = photo_cache[key]["dets"], photo_cache[key]["areas"]
            else:
                raw = [[d[0], round(d[1], 4), [round(x, 1) for x in d[2]]] for d in detect(im)]
                lab = segment(im)
                ar = O.areas(lab) if lab is not None else {}
                if side == "photo":
                    photo_cache[key] = {"dets": raw, "areas": ar}
            kept = O.keep_boxes([(d[0], d[1], d[2]) for d in raw], im.shape[1], im.shape[0])
            for cls, n in O.count(kept).items():
                row[f"{side}_n_{cls}"] = n
            for cls, a in ar.items():
                row[f"{side}_area_{cls}"] = round(a, 5)
            dets.setdefault(vid, {})[side] = raw
        rows.append(row)
    return rows, dets


def cmd_objects(args):
    """Street objects per view of a round (counts and area shares, photo against render) and the place's object
    score against its random photo pairs: rounds/<round>/<place>/objects.csv, objects_summary.json."""
    import realism_check as RC
    from coupledcarla import objectscore as O
    cfg = load(args.pilot)
    listed = RC.load_exclusions(args.exclude)
    det, seg = None, None
    for p in places(cfg, args.places):
        out = _set_dir(args, args.round, p["name"])
        cmp_rows = _rows(out / "compare.csv")
        if cmp_rows is None or not (out / "spots").exists():
            continue
        views = {v["id"]: v for v in R.read_views(out / "views.csv")}
        old = {} if args.again else (_rows(out / OBJ_CSV) or {})
        if det is None:
            det = O.Detector(args.detector, args.device)
            if args.areas:
                seg = R.Segmenter(args.model, args.device)
        cache_f = Path(args.root) / "frozen" / p["name"] / f"objects_photo_{_slug(args.detector)}_{O.prompts_id()}.json"
        cache = json.loads(cache_f.read_text()) if cache_f.exists() else {}    # valid for this prompt set
        rows, dets = objects_rows(out, views, cmp_rows, det, (lambda im: seg(im)) if seg else (lambda im: None),
                                  cache, old)
        if cache_f.parent.exists():
            cache_f.write_text(json.dumps(cache))
        keys = ["id"] + sorted({k for r in rows for k in r} - {"id"})
        with (out / OBJ_CSV).open("w", newline="") as f:
            wr = csv.DictWriter(f, fieldnames=keys)
            wr.writeheader()
            wr.writerows(rows)
        if dets:
            df = out / "objects_dets.json"
            alld = json.loads(df.read_text()) if df.exists() and not args.again else {}
            alld.update(dets)
            df.write_text(json.dumps(alld))
        summ = O.summarise(rows, _excluded(cmp_rows, listed))
        summ.update(detector=args.detector, classes={c: {"prompts": pr, "min_score": t}
                                                     for c, (pr, t) in O.CLASSES.items()})
        (out / "objects_summary.json").write_text(json.dumps(summ, indent=1))
        print(objects_line(p["name"], summ), flush=True)


def _ci(m, ci, nd=3, sign=True):
    f = f"{{:{'+' if sign else ''}.{nd}f}}"
    return "n/a" if m is None else f"{f.format(m)} [{f.format(ci[0])}, {f.format(ci[1])}]"


def objects_line(name, s):
    """One place's object score in lines: the per-view index and the density index [95 %], then per class the
    render / photo counts per view and the density bias."""
    if not s.get("n"):
        return f"{name}: no views counted"
    dn = s.get("density", {})
    pcd = dn.get("per_class", {})
    pc = "; ".join(f"{c} {e['render']:.2f}/{e['photo']:.2f}" + (f" ({pcd[c]['bias']:+.2f})" if c in pcd else "")
                   for c, e in s.get("per_class", {}).items())
    return (f"{name}: {s['n']} views; per view: object index {_ci(s.get('index'), s.get('index_ci95'), 2)} "
            f"(distance {s['distance']:.3f}, random photos {s['random']['distance']:.3f}); density index "
            f"{_ci(dn.get('index'), dn.get('index_ci95'), 2)} (gap {_ci(dn.get('gap'), dn.get('gap_ci95'), 3, False)})"
            f"\n    per view, render/photo (density bias, > 0 too many): {pc}")


def compare_objects(args, place, listed):
    """compare's object part for one place: None when either round has no objects.csv."""
    from coupledcarla import objectscore as O
    a = _rows(_set_dir(args, args.a, place) / OBJ_CSV)
    b = _rows(_set_dir(args, args.b, place) / OBJ_CSV)
    if a is None or b is None:
        return None
    da, db = _set_dir(args, args.a, place), _set_dir(args, args.b, place)
    ex = _excluded(_rows(da / "compare.csv"), listed) | _excluded(_rows(db / "compare.csv"), listed)
    res = O.compare(list(a.values()), list(b.values()), ex)
    if res.get("n"):        # the views whose scored render changed at all: what the A/B can show
        views = {v["id"]: v for v in R.read_views(da / "views.csv")}
        ch = changed_views(da, db, [i for i in sorted(set(a) & set(b)) if i not in ex], views)
        res["changed"] = {"n": len(ch), "ids": ch}
        if ch:
            res["changed"].update(O.compare([a[i] for i in ch], [b[i] for i in ch]))
    return res


CHANGED_LEVEL, CHANGED_SHARE = 40, 0.001     # a small person in the distance is about 0.1 % of the pixels


def changed_views(da, db, ids, views):
    """The views whose aligned render (spots/<id>.jpg's render panel) differs between two rounds: more than
    CHANGED_SHARE of the pixels by more than CHANGED_LEVEL grey levels."""
    from PIL import Image

    import realism_check as RC
    out = []
    for i in ids:
        pa, pb, v = da / "spots" / f"{i}.jpg", db / "spots" / f"{i}.jpg", views.get(i)
        if v is None or not pa.exists() or not pb.exists():
            continue
        v = RC.compared(v, da)          # the spots are at the size the photo was compared at
        w, h = int(v["width"]), int(v["height"])
        ga = np.asarray(Image.open(pa).convert("L"), np.int16)[:h, w + 4:2 * w + 4]
        gb = np.asarray(Image.open(pb).convert("L"), np.int16)[:h, w + 4:2 * w + 4]
        if ga.shape == gb.shape and (np.abs(ga - gb) > CHANGED_LEVEL).mean() > CHANGED_SHARE:
            out.append(i)
    return out


def objects_table(res):
    """The object part of compare as markdown: per place the change of the per-view count distance (< 0: closer to
    the photos) in object-index points, the change of the density gap in density-index points (> 0: B closer), and
    the classes whose density moved (|bias| A -> B, its change's interval)."""
    lines = ["| place | views (changed) | per view: object index points [95 %] | density index points [95 %] | "
             "classes (density bias A -> B, change of abs bias [95 %]; render counts per view A -> B, photo) | "
             "changed views only: render counts A -> B (photo) |", "|---|---|---|---|---|---|"]
    for place, o in res.items():
        if not o or not o.get("n"):
            continue
        ip, dn = o.get("index_points") or {}, o.get("density", {})
        moved = []
        for c, e in o["per_class"].items():
            d = dn.get("per_class", {}).get(c)
            if abs(e["render_b"] - e["render_a"]) < 0.05 or d is None:
                continue
            moved.append(f"{c} {d['bias_a']:+.2f} -> {d['bias_b']:+.2f}, {_ci(d['abs_change'], d['abs_change_ci95'], 2)}"
                         f"; {e['render_a']:.2f} -> {e['render_b']:.2f} ({e['photo']:.2f})")
        chg = o.get("changed", {})
        cmoved = [f"{c} {e['render_a']:.2f} -> {e['render_b']:.2f} ({e['photo']:.2f})"
                  for c, e in chg.get("per_class", {}).items() if abs(e["render_b"] - e["render_a"]) >= 0.05]
        lines.append(f"| {place} | {o['n']} ({chg.get('n', '?')}) | {_ci(ip.get('mean'), ip.get('ci95'))} | "
                     f"{_ci(dn.get('index_change'), dn.get('index_change_ci95'))} | " + ("<br>".join(moved) or "none")
                     + " | " + ("; ".join(cmoved) or "none") + " |")
    return "\n".join(lines)


def cmd_compare(args):
    import realism_check as RC
    cfg = load(args.pilot)
    listed = RC.load_exclusions(args.exclude)
    res, lines = {}, []
    for p in places(cfg, args.places):
        a = _rows(_set_dir(args, args.a, p["name"]) / "compare.csv")
        b = _rows(_set_dir(args, args.b, p["name"]) / "compare.csv")
        if a is None or b is None:
            continue
        la, lb = (RC.round_lens(_set_dir(args, x, p["name"])) for x in (args.a, args.b))
        if la != lb:
            print(f"WARNING {p['name']}: {args.a} compared its photos with lens {RC.L.rule_text(la)}, {args.b} with "
                  f"{RC.L.rule_text(lb)}: the views lens.compare_view changes are not comparable (score {args.b} "
                  f"--align-from {args.a}, or both with the same --lens)", flush=True)
        r = compare_rounds(a, b, listed, _scale(_set_dir(args, args.b, p["name"])),
                           getattr(args, "same_scene", False), held_clusters(_set_dir(args, args.b, p["name"])))
        res[p["name"]] = r
        obj = compare_objects(args, p["name"], listed)      # both rounds counted (realism_score.py objects)
        if obj is not None:
            r["objects"] = obj
        emb = compare_embed(args, p["name"])        # both rounds embedded (realism_score.py embed)
        if emb is not None:
            r["embed"] = emb
        v, s = r["views"], r["same_alignment"]

        def ci(x):
            return "n/a" if x["mean"] is None else f"{x['mean']:+.4f} [{x['ci95'][0]:+.4f}, {x['ci95'][1]:+.4f}]"
        idx = f"{v['index_points']['mean']:+.3f}" if v.get("index_points") else ""
        pr = r.get("paired")
        lines.append(f"| {p['name']} | {v['n']} | {ci(v)} | {idx} | {r['realigned']} | {ci(s)} | "
                     f"{ci(pr) if pr else '-'} | {len(r['excluded'])} |")
    st = getattr(args, "set", None)
    print(f"{args.a} -> {args.b}{f' (set {st})' if st else ''}: mean change of spot_score on the same "
          f"views [95 % bootstrap]\n")
    print("| place | views | change | index points | realigned | change, same alignment only | change, shared pixels "
          "(paired) | excluded |")
    print("|---|---|---|---|---|---|---|---|")
    print("\n".join(lines))
    objs = {k: v["objects"] for k, v in res.items() if v.get("objects")}
    if objs:
        print(f"\n{args.a} -> {args.b}: street objects (objectscore), B against A on the same views [95 % bootstrap]; "
              "index points > 0: B closer to the photos (per view: over random photo pairs of the place; density: "
              "over renders with none of the objects)\n")
        print(objects_table(objs))
    embs = {k: v["embed"] for k, v in res.items() if v.get("embed")}
    if embs:
        print(f"\n{args.a} -> {args.b}: second measure (coupledcarla/embedscore.py, SigLIP 2, stated pose): change of the "
              "photo-render cosine and of KID against the photos on the same views [95 % bootstrap]; cosine up and "
              "KID down: B nearer the photos\n")
        print("| place | views | cosine change | index points | KID change x 1000 |")
        print("|---|---|---|---|---|")
        for k, e in embs.items():
            ip, kd = e.get("index_points"), e["kid"]
            print(f"| {k} | {e['n']} | {e['cos']['mean']:+.4f} [{e['cos']['ci95'][0]:+.4f}, {e['cos']['ci95'][1]:+.4f}] | "
                  + (f"{ip['mean']:+.3f}" if ip else "") + f" | {1e3 * kd['change']:+.3f} [{1e3 * kd['ci95'][0]:+.3f}, "
                  f"{1e3 * kd['ci95'][1]:+.3f}] |")
    dest = Path(args.out) if args.out else _round_dir(args, args.b, "") / (
        f"compare_{args.a}" + (f"_{st}" if st else "") + ".json")
    dest.parent.mkdir(parents=True, exist_ok=True)
    dest.write_text(json.dumps({"a": args.a, "b": args.b, "places": res}, indent=1))
    print(f"\n{dest}")


def _fmt(x, nd=2):
    return "–" if x is None else f"{x:.{nd}f}" if isinstance(x, (int, float)) else str(x)


def _indices(s):
    """(index on the place's own scale, index on the reference scale, index of the mean view) of a score.json. A
    score.json from before round 73 has only the reference one (its street_index): the others are unknown until the
    round is scored again (score ROUND, no --again: the comparison is kept)."""
    if "street_index_ref" in s:
        return s.get("street_index") or {}, s.get("street_index_ref") or {}, s.get("street_index_mean") or {}
    return {}, s.get("street_index") or {}, {}


def table_md(root, rounds, cfg):
    lines = []
    cols = ["place", "role", "views", "street index", "index, Eindhoven scale", "index of the mean view",
            "spot median / mean", "IoU idx", "edges idx", "DINO patch idx", "skyline °", "map score", "top tiles",
            "veg IoU (random, same)", "top DINO patch (random)", "top colour (random)", "footprint IoU (measured)"]
    for rnd in rounds:
        lines += [f"### Round {rnd}", "", "| " + " | ".join(cols) + " |", "|" + "---|" * len(cols)]
        agg = {"train": [], "held_out": []}
        agg_ref = {"train": [], "held_out": []}
        for p in cfg["places"]:
            f = Path(root) / "rounds" / rnd / p["name"] / "score.json"
            if not f.exists():
                lines.append(f"| {p['name']} | {p['role']} | not scored |" + " |" * (len(cols) - 3))
                continue
            s = json.loads(f.read_text())
            si, sr, sm = _indices(s)
            st, t = s.get("street", {}), s.get("top", {})
            agg[p["role"]].append(si.get("spot_score"))
            agg_ref[p["role"]].append(sr.get("spot_score"))
            lines.append("| " + " | ".join([
                p["name"], p["role"], _fmt(st.get("n"), 0), _fmt(si.get("spot_score")), _fmt(sr.get("spot_score")),
                _fmt(sm.get("spot_score")), f"{_fmt(st.get('spot_score'), 3)} / {_fmt(st.get('spot_score_mean'), 3)}",
                _fmt(si.get("al_miou_coarse")),
                _fmt(si.get("boundary_f")), _fmt(si.get("dino_patch")), _fmt(st.get("al_skyline_mae_deg"), 1),
                _fmt(s.get("map_score"), 1), _fmt(t.get("tiles"), 0),
                f"{_fmt(t.get('render_veg_iou'))} ({_fmt(t.get('random_veg_iou'))}, {_fmt(t.get('same_veg_iou'))})",
                f"{_fmt(t.get('render_dino_patch'))} ({_fmt(t.get('random_dino_patch'))})",
                f"{_fmt(t.get('render_colour_hist_sim'))} ({_fmt(t.get('random_colour_hist_sim'))})",
                f"{_fmt(t.get('render_bld_iou'))} ({_fmt(t.get('render_bld_iou_measured'))})"]) + " |")
        for role, xs in agg.items():
            xs = [x for x in xs if x is not None]
            xr = [x for x in agg_ref[role] if x is not None]
            mean = _fmt(sum(xs) / len(xs)) if xs else "–"
            mean_r = _fmt(sum(xr) / len(xr)) if xr else "–"
            lines.append(f"| **mean {role}** | | | **{mean}** | **{mean_r}** |" + " |" * (len(cols) - 5))
        lines.append("")
        scales = []
        for p in cfg["places"]:
            f = Path(root) / "rounds" / rnd / p["name"] / "score.json"
            sc = json.loads(f.read_text()).get("scale") if f.exists() else None
            if sc and sc.get("shift"):
                scales.append(f"{p['name']} {sc['shift'].get('spot_score', 0):+.3f} "
                              f"({sc['random_pairs']['own']} pairs)")
        if scales:
            lines += ["Street index on each place's own scale: its zero moved by its random photo pairs against "
                      "Eindhoven's (spot score): " + "; ".join(scales) + ".", ""]
        lines += ["Most frequent differences per place (street level, mentions over the views):", ""]
        for p in cfg["places"]:
            f = Path(root) / "rounds" / rnd / p["name"] / "score.json"
            if f.exists():
                d = json.loads(f.read_text()).get("differences", {})
                lines.append(f"- {p['name']}: " + "; ".join(f"{k} {v}" for k, v in list(d.items())[:5]))
        lines.append("")
    return "\n".join(lines)


def cmd_table(args):
    cfg = load(args.pilot)
    md = table_md(args.root, args.rounds, cfg)
    print(md)
    (Path(args.root) / f"table_{'_'.join(args.rounds)}.md").write_text(md)


def _defects_place(out, name):
    """<out>/defects.csv (coupledcarla/renderdefects.py) and one line per flagged view; fails soft."""
    from coupledcarla import renderdefects as RD
    try:
        res = RD.place_defects(out)
    except Exception as err:  # noqa: BLE001 - the score without the defect list rather than none
        print(f"{name}: render defects not checked ({type(err).__name__}: {err})", flush=True)
        return {}
    bad = {i: fl for i, (fl, _) in res.items() if RD.blocking(fl)}
    wide = sum(1 for fl, _ in res.values() if "wide_fov" in fl)
    print(f"{name}: render defects in {len(bad)} of {len(res)} views" + (f" ({wide} wider than "
          f"{RD.WIDE_FOV_DEG:.0f} deg)" if wide else "") + "".join(f"\n  {i}: {', '.join(fl)}"
                                                                  for i, fl in sorted(bad.items())), flush=True)
    return bad


def cmd_defects(args):
    cfg = load(args.pilot)
    for p in places(cfg, args.places):
        out = _round_dir(args, args.round, p["name"])
        if (out / "renders").is_dir():
            _defects_place(out, p["name"])


# ---------------------------------------------------------------- held-out photos and the second measure (round 77)

HELD_SETS = {"heldout": "", "heldout_street": "street"}     # held-out set -> the set whose views it serves


def heldout_records(p, mdir):
    """Every photo record of a place's map the caches have: realism.fetch's per source (Mapillary thinned to one per
    8 m of a sequence) plus Mapillary's image search unthinned (its 30-day cache; the token only when it expired)."""
    from coupledcarla import streetphotos as SP
    bbox = json.loads((mdir / "meta.json").read_text())["bbox"]
    srcs = p.get("sources", "panoramax,kartaview,commons").split(",")
    recs = R.fetch(mdir, bbox, sources=srcs)
    if "mapillary" in srcs:
        try:
            recs += SP.Mapillary(mdir / "real" / "streetphotos").images(bbox, spacing_m=0.0)
        except Exception as err:  # noqa: BLE001 - no token or offline: the thinned records only
            print(f"{p['name']}: Mapillary search not read ({err}); thinned records only", flush=True)
    seen, out = set(), []
    for r in recs:
        k = (r["source"], str(r["src_id"]))
        if r and k not in seen:
            seen.add(k)
            out.append(r)
    return out


def cmd_freeze_heldout(args):
    """frozen/<place>/heldout[_street]/: one more photo per rendered view from another ride (coupledcarla.heldout),
    with its own photo folder. Drawn once; --again draws it anew (changes the held-out evaluation)."""
    import realism_check as RC
    from coupledcarla import heldout as H
    cfg = load(args.pilot)
    root = Path(args.root)
    used, seqs = H.used_ids(root / "frozen")
    for p in places(cfg, args.places):
        fz = root / "frozen" / p["name"]
        base = _round_dir(args, args.base, p["name"]) if args.base else fz
        if not (base / "views.csv").exists():
            continue
        run = json.loads((fz / "run.json").read_text()) if (fz / "run.json").exists() else {}
        mdir = Path(run["map"]) if run.get("map") and Path(run["map"]).exists() else _map(p)[1]     # its photo caches
        recs = None
        for name, sub in HELD_SETS.items():
            if sub not in args.sets.split(",") and not (sub == "" and "photo" in args.sets.split(",")):
                continue
            out = fz / name
            src = base / sub if sub else base
            if not (src / "views.csv").exists():
                continue
            if (out / "views.csv").exists() and not args.again:
                print(f"{p['name']} {name}: frozen already ({out / 'views.csv'}); --again to draw it anew", flush=True)
                continue
            recs = recs if recs is not None else heldout_records(p, mdir)
            views = R.read_views(src / "views.csv")
            wide = {}
            if (src / "renders.csv").exists():
                with (src / "renders.csv").open(newline="") as f:
                    wide = {r["id"]: float(r["wide_hfov"]) for r in csv.DictReader(f) if r.get("wide_hfov")}
            cands = H.candidates(views, recs, wide or None, used, seqs if args.strict_sequences else (), args.max_m,
                                 args.max_dhead,
                                 lens_rule=RC.L.rule(RC.DEFAULT_LENS))
            held = H.pick(cands, args.per_view)
            for v in held:      # own photos: no other set's tools fetch or label them
                used.add(str(v["src_id"]))
            out.mkdir(parents=True, exist_ok=True)
            (out / "run.json").write_text(json.dumps({"photos": str(out.resolve()), "map": str(mdir.resolve())},
                                                     indent=1))
            H.write_views(out / "views.csv", held)
            for v in held:      # a panorama the map's cache has already: copied, not fetched again
                if v["projection"] == "equirect":
                    a = mdir / "real" / "streetphotos" / "panos" / f"{v['src_id']}.jpg"
                    b = out / "panos" / f"{v['src_id']}.jpg"
                    if a.exists() and not b.exists():
                        b.parent.mkdir(parents=True, exist_ok=True)
                        shutil.copy(a, b)
            RC.fetch_images(held, out, 4, False)
            ok = [v for v in held if (out / "real" / f"{v['id']}.jpg").exists()]
            if len(ok) < len(held):
                print(f"{p['name']} {name}: {len(held) - len(ok)} photos not fetched: left out", flush=True)
                H.write_views(out / "views.csv", ok)
            RC.write_attribution(ok, out / "ATTRIBUTION.csv")
            dist = sorted(v["dist_m"] for v in ok)
            sel = {"base": args.base or "frozen", "views": len(views), "with_candidate": len(cands), "held": len(ok),
                   "max_m": args.max_m, "max_dhead": args.max_dhead, "per_view": args.per_view,
                   "median_dist_m": dist[len(dist) // 2] if dist else None,
                   "sources": {s: sum(1 for v in ok if v["source"] == s) for s in sorted({v["source"] for v in ok})},
                   "panoramas": sum(1 for v in ok if v["projection"] == "equirect")}
            (out / "selection.json").write_text(json.dumps(sel, indent=1))
            print(f"{p['name']} {name}: {len(ok)} held-out photos for {len(views)} views ({json.dumps(sel)})",
                  flush=True)


def cmd_score_heldout(args):
    """Scores a round on the held-out photos: rounds/<round>/<place>/heldout[_street]/ links the round's renders
    of each photo's view, then realism_check compare (with --align-from: A's held-out alignment and the paired
    columns, as score does). compare A B --set heldout then gives the A/B."""
    import realism_check as RC
    from coupledcarla import heldout as H
    cfg = load(args.pilot)
    for p in places(cfg, args.places):
        fz = Path(args.root) / "frozen" / p["name"]
        for name, sub in HELD_SETS.items():
            held = fz / name
            place_dir = _round_dir(args, args.round, p["name"])
            place_dir = place_dir / sub if sub else place_dir
            if not (held / "views.csv").exists() or not (place_dir / "renders.csv").exists():
                continue
            out = _round_dir(args, args.round, p["name"]) / name
            n = H.link_round(held, place_dir, out)
            if not n:
                continue
            cmd = CHECK + ["compare", "--out", str(out), "--exclude", str(EXCLUDE), "--lens", RC.DEFAULT_LENS]
            if args.align_from:
                al = _round_dir(args, args.align_from, p["name"]) / name / "compare.csv"
                if al.exists():
                    cmd += ["--align-from", str(al)]
                    if args.pair:
                        cmd += ["--pair-with", str(al.parent)]
                else:
                    print(f"{p['name']} {name}: no {al}: alignment searched as usual", flush=True)
            if not args.perceptual:
                cmd.append("--no-perceptual")
            if args.device:
                cmd += ["--device", args.device]
            print(f"== {p['name']} {name}: {n} held-out photos", flush=True)
            subprocess.run(cmd, check=False)


def embed_pair(v, photo_out, wide_path, wide_hfov, lens_rule):
    """embedscore's images of a view: the photo as compared (lens rule, a panorama cut at the view's heading) and
    the render cut at the view's stated pose (yaw_offset for a held-out photo), no alignment. Either may be None."""
    import realism_check as RC
    from PIL import Image
    cv = RC.L.compare_view(v, lens_rule)
    w, h, hfov = int(cv["width"]), int(cv["height"]), float(cv["hfov"])
    photo = render = None
    if v.get("source") not in ("twin", "aerial") and photo_out is not None:
        try:
            if v["projection"] == "equirect":
                pano = RC._load(RC.pano_image(v, photo_out))
                photo = R.reproject(pano, "equirect", w, h, hfov, pitch=float(v.get("pitch") or 0.0),
                                    src_yaw=float(v["src_heading"]) - float(v["heading"]))
            elif "photo_width" in cv:
                photo = RC.L.rectify(RC._load(RC.real_image(RC.photo_view(cv), photo_out)), cv)
            else:
                photo = RC._load(RC.real_image(v, photo_out))
            if photo.shape[:2] != (h, w):
                photo = np.asarray(Image.fromarray(photo).resize((w, h), Image.BILINEAR))
        except Exception as err:  # noqa: BLE001
            print(f"{v['id']}: no photo ({err})", flush=True)
    if wide_path is not None and Path(wide_path).exists():
        off = float(v.get("yaw_offset") or 0.0) if v["projection"] != "equirect" else 0.0
        render = R.reproject(RC._load(wide_path), "pinhole", w, h, hfov, yaw=off, src_hfov=float(wide_hfov))
    return photo, render


def _slug_model(m):
    return m.split("/")[-1].replace(".", "_")


def _embed_photos(emb, views, photo_out, path, lens_rule, model):
    """{id: embedding} of a set's photos, cached in path (new views added)."""
    from coupledcarla import embedscore as E
    have = E.load(path, model)
    todo = [v for v in views if v["id"] not in have and v.get("source") not in ("twin", "aerial")]
    if todo:
        ids, imgs = [], []
        for v in todo:
            ph, _ = embed_pair(v, photo_out, None, None, lens_rule)
            if ph is not None:
                ids.append(v["id"])
                imgs.append(ph)
        if imgs:
            e = emb()(imgs)
            have.update(dict(zip(ids, e)))
            E.save(path, list(have), np.stack(list(have.values())), model)
    return have


def cmd_embed(args):
    """The second measure (coupledcarla/embedscore.py) of a round: SigLIP 2 embeddings of each view's photo and
    render at the stated pose; embed.csv (per view: cosine, floor) and embed_summary.json (index on the place's
    floor..ceiling scale, KID and its reference points) in the round's place folder (or --set's)."""
    from coupledcarla import embedscore as E
    from coupledcarla import heldout as H
    import realism_check as RC
    cfg = load(args.pilot)
    rule = RC.L.rule(RC.DEFAULT_LENS)
    slug = _slug_model(args.model)
    box = {}

    def emb():
        if "e" not in box:
            box["e"] = E.Embedder(args.model, args.device)
        return box["e"]
    st = args.set or ""
    held_name = "heldout" if st in ("", "heldout") else ("heldout_street" if st in ("street", "heldout_street") else None)
    # every place's photos of the set (the KID floor uses the other places')
    photos_all = {}
    for p in cfg["places"]:
        fz = Path(args.root) / "frozen" / p["name"]
        fset = fz / st if st else fz
        if (fset / "views.csv").exists():
            vs = H.read_views(fset / "views.csv") if st.startswith("heldout") else R.read_views(fset / "views.csv")
            photos_all[p["name"]] = _embed_photos(emb, vs, fset, fset / f"embed_photos_{slug}.npz", rule, args.model)
    held_all = {}
    for p in cfg["places"]:
        hd = Path(args.root) / "frozen" / p["name"] / held_name if held_name else None
        if hd is not None and (hd / "views.csv").exists():
            hv = H.read_views(hd / "views.csv")
            e = _embed_photos(emb, hv, hd, hd / f"embed_photos_{slug}.npz", rule, args.model)
            held_all[p["name"]] = {v["for_view"]: e[v["id"]] for v in hv if v["id"] in e}
    pooled = []
    for name, ph in photos_all.items():
        hs = held_all.get(name, {})
        if st.startswith("heldout"):        # the held-out set's own photos: their ceiling is the frozen photos'
            continue
        pooled += [float(np.dot(ph[i], hs[i])) for i in set(ph) & set(hs)]
    pooled_ceiling = float(np.mean(pooled)) if len(pooled) >= E.MIN_CEILING else None
    for p in places(cfg, args.places):
        d = _set_dir(args, args.round, p["name"])
        if not (d / "renders.csv").exists() or p["name"] not in photos_all:
            continue
        fz = Path(args.root) / "frozen" / p["name"]
        fset = fz / st if st else fz
        vs = H.read_views(d / "views.csv") if st.startswith("heldout") else R.read_views(d / "views.csv")
        with (d / "renders.csv").open(newline="") as f:
            rr = {r["id"]: r for r in csv.DictReader(f)}
        rpath = d / f"embed_renders_{slug}.npz"
        rem = E.load(rpath, args.model) if not args.again else {}
        todo = [v for v in vs if v["id"] in rr and v["id"] not in rem]
        ids, imgs = [], []
        for v in todo:
            _, ren = embed_pair(v, None, d / "renders" / f"{v['id']}.png", rr[v["id"]]["wide_hfov"], rule)
            if ren is not None:
                ids.append(v["id"])
                imgs.append(ren)
        if imgs:
            rem.update(dict(zip(ids, emb()(imgs))))
            E.save(rpath, list(rem), np.stack(list(rem.values())), args.model)
        ph = photos_all[p["name"]]
        if st.startswith("heldout"):        # ceiling of a held-out photo: its view's frozen photo
            base = Path(args.root) / "frozen" / p["name"] / HELD_SETS[st]
            fe = _embed_photos(emb, R.read_views(base / "views.csv"), base,
                               base / f"embed_photos_{slug}.npz", rule, args.model)
            held = {v["id"]: fe[v["for_view"]] for v in vs if v["for_view"] in fe}
        else:
            held = held_all.get(p["name"], {})
        others = [e for n, x in photos_all.items() if n != p["name"] for e in x.values()]
        s = E.summary(ph, rem, held, others, pooled_ceiling)
        s.update(model=args.model, set=st or "photo", round=args.round, place=p["name"])
        cos, flo = E.cosines(ph, rem), E.floor_cosines(ph, rem)
        with (d / "embed.csv").open("w", newline="") as f:
            wr = csv.writer(f)
            wr.writerow(["id", "cos", "floor", "ceiling"])
            for i in sorted(cos):
                wr.writerow([i, round(cos[i], 5), round(flo.get(i, float("nan")), 5),
                             round(float(np.dot(ph[i], held[i])), 5) if i in held else ""])
        E.write_json(d / "embed_summary.json", s)
        if not s["n"]:
            print(f"{args.round} {p['name']} {st or 'photo'}: no view has both a photo and a render "
                  "(e.g. street views sampled from the twin, without photos)", flush=True)
            continue
        print(f"{args.round} {p['name']} {st or 'photo'}: cos {s['cos_mean']:.4f} (floor {s['floor']:.4f}, ceiling "
              f"{s['ceiling'] if s['ceiling'] is None else round(s['ceiling'], 4)} [{s['ceiling_from']}, "
              f"{s['ceiling_n']} own]) index {s['index'] if s['index'] is None else round(s['index'], 3)}; KID "
              f"{s.get('kid', float('nan')):.4f} (photos vs held-out {s.get('kid_ceiling', float('nan')):.4f}, vs "
              f"other places {s.get('kid_floor', float('nan')):.4f})", flush=True)


def compare_embed(args, place):
    """The second measure's A/B on one place: mean change of the photo-render cosine on the same views and the
    change of KID against the photos, with 95 % bootstrap intervals; None unless both rounds were embedded."""
    from coupledcarla import embedscore as E
    slug = _slug_model(getattr(args, "embed_model", E.MODEL))
    da, db = _set_dir(args, args.a, place), _set_dir(args, args.b, place)
    fz = Path(args.root) / "frozen" / place
    st = getattr(args, "set", None) or ""
    fset = fz / st if st else fz
    ea, eb = E.load(da / f"embed_renders_{slug}.npz"), E.load(db / f"embed_renders_{slug}.npz")
    ph = E.load(fset / f"embed_photos_{slug}.npz")
    ids = sorted(set(ea) & set(eb) & set(ph))
    if len(ids) < 4:
        return None
    d = _cluster_means(ids, [float(np.dot(ph[i], eb[i]) - np.dot(ph[i], ea[i])) for i in ids], held_clusters(db))
    m, lo, hi = _boot(d)
    k, klo, khi = E.kid_change([ea[i] for i in ids], [eb[i] for i in ids], [ph[i] for i in ids])
    out = {"n": len(d), "photos": len(ids), "cos": {"mean": m, "ci95": [lo, hi]},
           "kid": {"change": k, "ci95": [klo, khi]}}
    sb = db / "embed_summary.json"
    if sb.exists():
        s = json.loads(sb.read_text())
        if s.get("ceiling") is not None and s.get("floor") is not None and s["ceiling"] > s["floor"]:
            span = s["ceiling"] - s["floor"]
            out["index_points"] = {"mean": m / span, "ci95": [lo / span, hi / span]}
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--pilot", default=str(PILOT))
    ap.add_argument("--root", default="logs/pilot")
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("freeze")
    p.add_argument("--places", default=None)
    p.add_argument("--again", action="store_true", help="draw the views again (changes the evaluation!)")
    p.add_argument("--labels", action="store_true", help="segment the real photos now")
    p.add_argument("--model", default="nvidia/segformer-b2-finetuned-cityscapes-1024-1024")
    p.add_argument("--device", default=None)
    p = sub.add_parser("freeze-top", help="a further top-down set from the frozen squares at another height")
    p.add_argument("name")
    p.add_argument("height", type=float)
    p.add_argument("--places", default=None)
    p = sub.add_parser("freeze-street", help="a street-level view set: pavement / kerb cameras close to facades, "
                                             "parked cars and props, with their photos (coupledcarla/streetset.py)")
    p.add_argument("--name", default="street")
    p.add_argument("--places", default=None)
    p.add_argument("--n", type=int, default=0, help="views per place (default: street_views of the pilot, 40)")
    p.add_argument("--sample", type=int, default=10,
                   help="views sampled on the map's pavements without a photo (pick pages only): at least "
                        "this many, more where the photos fall short of --n; -1: none")
    p.add_argument("--pool", type=int, default=120, help="stop the photo check when this many views passed it")
    p.add_argument("--check", type=int, default=400, help="look at most at this many photos per place")
    p.add_argument("--size", type=int, default=768)
    p.add_argument("--no-twin", action="store_true", help="the geometry of the place's map, not of its twin")
    p.add_argument("--maps", default=None, help="a folder with the map folders (default: the repo's maps/)")
    p.add_argument("--photos-here", action="store_true",
                   help="cache the photos under the map (not where the place's frozen views have theirs)")
    p.add_argument("--model", default="nvidia/segformer-b2-finetuned-cityscapes-1024-1024")
    p.add_argument("--device", default=None)
    p = sub.add_parser("render")
    p.add_argument("round")
    p.add_argument("--places", default=None)
    p.add_argument("--port", type=int, default=2500)
    p.add_argument("--budget-min", type=float, default=30.0)
    p.add_argument("--top-sets", default="top", help="further sets to render, e.g. top,top150,street (a street-level "
                                                     "set is rendered as the street views, with --render-args)")
    p.add_argument("--twins", action="store_true", help="the places' CARLA 1.0 twins (map 'twin'), not the 0.9.16 maps")
    p.add_argument("--render-args", default="", help="more realism_check render options, e.g. '--profile Dashcam'")
    p = sub.add_parser("score")
    p.add_argument("round")
    p.add_argument("--places", default=None)
    p.add_argument("--pairs-ref", default="ehv_centre", help="real-vs-real scale for places without panoramas")
    p.add_argument("--top-sets", default="top,top150,street",
                   help="further sets to score (the first is score['top']; a set the round lacks is skipped): top-down "
                        "squares (top150) or street-level views (street, freeze-street)")
    p.add_argument("--no-perceptual", dest="perceptual", action="store_false")
    p.add_argument("--dino-model", default="facebook/dinov2-base")
    p.add_argument("--device", default=None)
    p.add_argument("--again", action="store_true")
    p.add_argument("--align-from", default=None,
                   help="a round whose per-view alignment this round keeps (A/B: no re-picked heading or pitch)")
    p.add_argument("--align-csv", default="compare.csv",
                   help="the --align-from round's file with the alignment: compare.csv (its own search) or "
                        "pose_align.csv (tools/realism_pose.py refine: the refined turn)")
    p.add_argument("--no-pair", dest="pair", action="store_false",
                   help="with --align-from: do not also score both rounds over shared pixels (realism_check compare "
                        "--pair-with the --align-from round; the 'paired' column of compare)")
    p.add_argument("--lens", default=None,
                   help="realism_check compare --lens: 'on', a max hfov (deg) or 'off'; default: the --align-from "
                        "round's (off for rounds scored before round 76), else realism_check's default (on)")
    p.add_argument("--model", default="nvidia/segformer-b2-finetuned-cityscapes-1024-1024",
                   help="segmentation of the photos for the random photo pairs (cached with the photos)")
    p.add_argument("--no-random-pairs", dest="random_pairs", action="store_false",
                   help="do not make a place's random photo pairs when missing (its index then keeps the reference "
                        "scale)")
    p = sub.add_parser("random-pairs", help="each place's own random photo pairs: the zero of its index")
    p.add_argument("--places", default=None)
    p.add_argument("--round", default=None, help="over the views of this round (a twin's box), not all frozen views")
    p.add_argument("--exclude", default=str(EXCLUDE))
    p.add_argument("--model", default="nvidia/segformer-b2-finetuned-cityscapes-1024-1024")
    p.add_argument("--dino-model", default="facebook/dinov2-base")
    p.add_argument("--device", default=None)
    p.add_argument("--again", action="store_true")
    p = sub.add_parser("compare", help="A/B: mean change per place on the same views, with a bootstrap interval")
    p.add_argument("a")
    p.add_argument("b")
    p.add_argument("--places", default=None)
    p.add_argument("--exclude", default=str(EXCLUDE))
    p.add_argument("--out", default=None, help="the JSON (default rounds/<b>/compare_<a>[_<set>].json)")
    p.add_argument("--set", default=None, help="a further street-level set of the rounds (e.g. street), not the "
                                               "street views")
    p.add_argument("--same-scene", action="store_true",
                   help="only views whose photo and render show the same scene in round A (posefit.mismatched)")
    p = sub.add_parser("freeze-heldout", help="held-out photos: one more photo per rendered view from another ride, "
                                              "never used by a tuning round (coupledcarla/heldout.py)")
    p.add_argument("--places", default=None)
    p.add_argument("--base", default=None, help="the round whose views (positions) and renders (wide hfov) the set "
                                                "serves (default: the frozen views)")
    p.add_argument("--sets", default="photo,street", help="photo (the street views) and/or street (the street-level set)")
    p.add_argument("--max-m", type=float, default=8.0)
    p.add_argument("--max-dhead", type=float, default=20.0)
    p.add_argument("--per-view", type=int, default=3)
    p.add_argument("--strict-sequences", action="store_true",
                   help="also leave out every photo of a ride that has a photo in any frozen set")
    p.add_argument("--again", action="store_true", help="draw the set anew (changes the held-out evaluation!)")
    p = sub.add_parser("score-heldout", help="a round on the held-out photos: rounds/<round>/<place>/heldout[_street]/")
    p.add_argument("round")
    p.add_argument("--places", default=None)
    p.add_argument("--align-from", default=None, help="an A round scored on the held-out photos: its alignment, and "
                                                      "the paired columns")
    p.add_argument("--no-pair", dest="pair", action="store_false")
    p.add_argument("--no-perceptual", dest="perceptual", action="store_false")
    p.add_argument("--device", default=None)
    p = sub.add_parser("embed", help="the second measure: SigLIP 2 photo-render similarity and KID per place "
                                     "(coupledcarla/embedscore.py)")
    p.add_argument("round")
    p.add_argument("--places", default=None)
    p.add_argument("--set", default=None, help="street, heldout or heldout_street instead of the street views")
    p.add_argument("--model", default="google/siglip2-base-patch16-256")
    p.add_argument("--device", default=None)
    p.add_argument("--again", action="store_true", help="embed the renders again")
    p = sub.add_parser("defects", help="broken renders (camera under or inside a mesh, black ground, a grey label "
                                       "image): <round>/<place>/defects.csv (coupledcarla/renderdefects.py)")
    p.add_argument("round")
    p.add_argument("--places", default=None)
    p = sub.add_parser("lens", help="the photos' camera models (Mapillary k1/k2, fisheye) into views.csv, and the "
                                     "views compare --lens undistorts or crops (coupledcarla/lens.py)")
    p.add_argument("--round", default=None, help="a round's views.csv copies instead of the frozen sets")
    p.add_argument("--places", default=None)
    p.add_argument("--sets", default="street", help="further view sets of each place (comma separated)")
    p.add_argument("--lens", default="on", help="the rule to report: 'on', a max hfov (deg) or 'off'")
    p.add_argument("--fetch", action="store_true", help="ask Mapillary's graph API for parameters not cached")
    p.add_argument("--write", action="store_true", help="write the models into views.csv (views.csv.before-lens kept)")
    p.add_argument("--csv", default=None, help="also write the list of changed views here")
    p = sub.add_parser("table")
    p.add_argument("rounds", nargs="+")
    p = sub.add_parser("objects", help="street objects (people, cars, trees, poles, ...) per view, render against "
                                       "photo, and each place's object score (coupledcarla/objectscore.py)")
    p.add_argument("round")
    p.add_argument("--places", default=None)
    p.add_argument("--exclude", default=str(EXCLUDE))
    p.add_argument("--detector", default="google/owlv2-base-patch16-ensemble")
    p.add_argument("--model", default="nvidia/segformer-b2-finetuned-cityscapes-1024-1024",
                   help="segmentation for the area shares")
    p.add_argument("--no-areas", dest="areas", action="store_false", help="counts only (no segmentation)")
    p.add_argument("--device", default=None)
    p.add_argument("--again", action="store_true",
                   help="count every view again (the photos' detections still come from the cache in frozen/<place>/)")
    p.add_argument("--set", default=None, help="a further street-level set of the round (e.g. street)")
    args = ap.parse_args()
    args.extra = getattr(args, "render_args", "").split()
    {"freeze": cmd_freeze, "freeze-top": cmd_freeze_top, "freeze-street": cmd_freeze_street, "render": cmd_render,
     "score": cmd_score, "random-pairs": cmd_random_pairs, "compare": cmd_compare, "table": cmd_table,
     "objects": cmd_objects, "defects": cmd_defects, "lens": cmd_lens, "freeze-heldout": cmd_freeze_heldout,
     "score-heldout": cmd_score_heldout, "embed": cmd_embed}[args.cmd](args)


if __name__ == "__main__":
    main()
