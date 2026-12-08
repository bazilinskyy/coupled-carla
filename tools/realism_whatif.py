"""What-if rounds for the realism pilot: how far the street score would move if the renders differed in one respect.

    # a round B made from round A's renders, changed in one way (A's renders are kept; nothing is rendered)
    python tools/realism_whatif.py grade A B --fit view|place|all [--parts y,c] [--places a,b]
    python tools/realism_whatif.py ground A B [--amp 1.0] [--tags 10] [--places a,b]
    python tools/realism_whatif.py ground A B --base A0 --surface place=world.npz[,place=...] [--places a,b]
    python tools/realism_whatif.py facade A B [--amp 1.0] [--tags 3] [--places a,b]
    # then scored with A's alignment and compared view by view (bootstrap interval), as any A/B pair
    python tools/realism_score.py score B --align-from A --places a,b
    python tools/realism_score.py compare A B --places a,b

Ranks the gaps between the twins and the real photos by measured effect before any of them is fixed, so the GPU
goes to the fix that moves the score (round 72, pilot/tuner/round-72.md). Three edits:

- grade: the light and colour of each render mapped onto the real photos' (YCbCr: the luma by its distribution,
  Cb/Cr by mean and spread). --fit view: each render onto its own photo (an upper bound: no camera profile can know
  the photo); place: one mapping per place from all its renders onto all its photos (what a profile per place can
  do); all: one mapping for every place given (what one profile for every map can do). --parts y (tone only),
  c (colour only) or y,c. Applied to the top-down renders too (their colour from above is part of the score).
- ground: the ground CARLA labels terrain (tag 10: a twin's aerial-photo ground and lawns, Static/Terrain/Twins)
  gets street-scale detail: a generated clinker paving (20 x 10 cm bricks, stretcher bond, dark joints, a tone per
  brick) projected onto a flat ground under the camera (its height and pitch from renders.csv / views.csv) and
  multiplied into the luma, so the aerial colour stays and only the detail is added; faded where a brick is
  smaller than a pixel (no aliasing). Street views only: from 600 m the detail is far below a pixel.
  With --surface and --base (round 73): a surface swap instead. A has ground detail everywhere (r72g's pavers), A0
  is the same views without it (r72a); where the ground point of a terrain pixel (the flat ground turned by the
  view's yaw and moved to its x, y from renders.csv) is asphalt in the place's world surface raster
  (carla-digitaltwins tools/ground_surface.py --world: cls 0 unknown, 1 asphalt, 2 units; x0, y1, res in the
  twin's model frame, row 0 north; model x = CARLA x, model y = -CARLA y), the pixel is A0's times a fine asphalt
  grain in the luma (1 cm chippings, a faint 1-2 m mottling; faded below a pixel); every other pixel stays A's.
  Only pixels that are terrain in both A and A0 change (moving cars differ between rounds).
- facade: the buildings (tag 3) get a generic window grid (3.2 m storeys, 2.6 m bays, a shop window on the ground
  floor, each pane its own darkness, light frames), scaled per image column from the distance of the column's
  lowest building pixel on a flat ground (a facade facing the camera), multiplied into the luma with the facade's
  mean kept. A rough stand-in for "facades with windows instead of flat or repeated textures".

Nothing here is a camera or a material: these are counterfactual images, scored by the unchanged scorer.
"""
import argparse
import csv
import json
import math
import shutil
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))

COPY = ("views.csv", "run.json", "pairs_summary.json", "ATTRIBUTION.csv", "renders.csv")


# ---------------------------------------------------------------- colour (YCbCr, BT.601 full range)

def to_ycc(rgb):
    a = np.asarray(rgb, np.float32)
    r, g, b = a[..., 0], a[..., 1], a[..., 2]
    y = 0.299 * r + 0.587 * g + 0.114 * b
    cb = 128.0 - 0.168736 * r - 0.331264 * g + 0.5 * b
    cr = 128.0 + 0.5 * r - 0.418688 * g - 0.081312 * b
    return np.stack([y, cb, cr], -1)


def to_rgb(ycc):
    y, cb, cr = ycc[..., 0], ycc[..., 1] - 128.0, ycc[..., 2] - 128.0
    r = y + 1.402 * cr
    g = y - 0.344136 * cb - 0.714136 * cr
    b = y + 1.772 * cb
    return np.clip(np.stack([r, g, b], -1) + 0.5, 0, 255).astype(np.uint8)


class Stats:
    """Pooled statistics of a set of images: the luma histogram (256 bins) and the Cb/Cr sums for mean and spread."""

    def __init__(self):
        self.hist = np.zeros(256, np.float64)
        self.n = 0.0
        self.s = np.zeros(2, np.float64)
        self.s2 = np.zeros(2, np.float64)

    def add(self, rgb, weight=1.0):
        ycc = to_ycc(rgb).reshape(-1, 3)
        w = float(weight) / len(ycc)        # every image counts the same, whatever its size
        self.hist += np.bincount(np.clip(ycc[:, 0], 0, 255).astype(np.int64), minlength=256) * w
        self.n += float(weight)
        self.s += ycc[:, 1:].sum(0) * w
        self.s2 += (ycc[:, 1:] ** 2).sum(0) * w
        return self

    def mean_sd(self):
        m = self.s / max(self.n, 1e-9)
        return m, np.sqrt(np.maximum(self.s2 / max(self.n, 1e-9) - m * m, 1e-6))


def luma_lut(src, dst):
    """256-entry map that gives src's luma distribution dst's (histogram matching, monotone). Each bin at the middle
    of its share of the distribution: a map of a distribution onto itself is the identity (with the bins' ends, the
    brightest occupied bin went to 255 and the darkest occupied one stayed one bin low)."""
    cs = (np.cumsum(src.hist) - 0.5 * src.hist) / max(src.hist.sum(), 1e-9)
    cd = (np.cumsum(dst.hist) - 0.5 * dst.hist) / max(dst.hist.sum(), 1e-9)
    return np.interp(cs, cd, np.arange(256, dtype=np.float64))


def grade(rgb, src, dst, parts=("y", "c")):
    """rgb (from the population src) mapped so that it has dst's statistics: luma by histogram, chroma affine."""
    ycc = to_ycc(rgb)
    if "y" in parts:
        lut = luma_lut(src, dst)
        y = np.clip(ycc[..., 0], 0, 255)
        lo = np.floor(y).astype(np.int64).clip(0, 255)
        hi = np.minimum(lo + 1, 255)
        f = y - lo
        ycc[..., 0] = lut[lo] * (1 - f) + lut[hi] * f
    if "c" in parts:
        (ms, ss), (md, sd) = src.mean_sd(), dst.mean_sd()
        k = np.clip(sd / ss, 0.5, 2.0)
        ycc[..., 1:] = (ycc[..., 1:] - ms) * k + md
    return to_rgb(ycc)


# ---------------------------------------------------------------- ground detail

BRICK_L, BRICK_W, JOINT = 0.20, 0.10, 0.006     # m: a Dutch street clinker (waalformaat on edge) and its joint


def paving(x, y, rng_seed=7, amp=1.0):
    """Luma factor (mean about 1) of a stretcher-bond clinker paving at ground coordinates x, y (m)."""
    row = np.floor(y / BRICK_W)
    xs = x + (row % 2) * (BRICK_L / 2)      # every other row shifted half a brick
    col = np.floor(xs / BRICK_L)
    fx, fy = xs - col * BRICK_L, y - row * BRICK_W
    joint = (fx < JOINT) | (fy < JOINT)
    h = (np.sin(col * 12.9898 + row * 78.233 + rng_seed) * 43758.5453) % 1.0        # a tone per brick
    tone = 1.0 + 0.16 * (h - 0.5)
    edge = np.minimum(np.minimum(fx, BRICK_L - fx), np.minimum(fy, BRICK_W - fy))
    bevel = 1.0 - 0.06 * np.exp(-edge / 0.012)                                    # rounded, darker brick edges
    f = np.where(joint, 0.62, tone * bevel)
    return 1.0 + amp * (f - 1.0)


def ground_xy(w, h, hfov, pitch_deg, cam_h):
    """Ground coordinates (m, camera frame: x ahead, y right) of every pixel of a w x h pinhole camera at cam_h over
    a flat ground, and the pixel's footprint (m); NaN above the horizon."""
    f = (w / 2.0) / math.tan(math.radians(hfov) / 2.0)
    u = (np.arange(w) + 0.5 - w / 2.0) / f
    v = (np.arange(h) + 0.5 - h / 2.0) / f
    uu, vv = np.meshgrid(u, v)
    p = math.radians(pitch_deg)       # CARLA: negative pitch looks down
    # camera ray (forward, right, up) = (1, u, -v), pitched about the right axis
    dx = math.cos(p) * 1.0 - math.sin(p) * (-vv)
    dz = math.sin(p) * 1.0 + math.cos(p) * (-vv)
    with np.errstate(divide="ignore", invalid="ignore"):
        t = np.where(dz < -1e-4, -cam_h / dz, np.nan)
    x, y = t * dx, t * uu
    rng = t * np.sqrt(1 + uu * uu + vv * vv)
    foot = rng / f / np.maximum(-dz / np.sqrt(1 + uu * uu + vv * vv), 0.05)     # stretched along the ground
    return x, y, foot


def add_detail(rgb, sem, hfov, pitch, cam_h, tags=(10,), amp=1.0, ss=2):
    """rgb with clinker detail multiplied into the luma where sem has one of tags."""
    h, w = sem.shape
    mask = np.isin(sem, list(tags))
    if not mask.any() or cam_h <= 0.2:
        return rgb, 0.0
    x, y, _ = ground_xy(w * ss, h * ss, hfov, pitch, cam_h)      # supersampled: the bricks averaged over a pixel
    fac = np.nan_to_num(paving(x, y, amp=amp), nan=1.0).reshape(h, ss, w, ss).mean(axis=(1, 3))
    _, _, foot = ground_xy(w, h, hfov, pitch, cam_h)
    fade = np.clip(1.0 - (np.nan_to_num(foot, nan=1.0) - 0.5 * BRICK_W) / BRICK_W, 0.0, 1.0)   # sub-pixel bricks: flat
    fac = 1.0 + (fac - 1.0) * fade
    fac = fac / max(float(fac[mask].mean()), 1e-3)      # detail only: the ground's mean brightness stays
    fac = np.where(mask, fac, 1.0)
    out = np.clip(np.asarray(rgb, np.float32) * fac[..., None], 0, 255).astype(np.uint8)
    return out, float(mask.mean())


GRAIN_M = 0.01      # m: an asphalt's chippings, as one cell of value noise


def asphalt(x, y, amp=1.0):
    """Luma factor (mean about 1) of a fine asphalt grain at world ground coordinates x, y (m)."""
    cx, cy = np.floor(x / GRAIN_M), np.floor(y / GRAIN_M)
    h = (np.sin(cx * 12.9898 + cy * 78.233 + 3.1) * 43758.5453) % 1.0           # a tone per chipping
    f = (1.0 + 0.25 * (h - 0.5)) * (1.0 + 0.03 * np.sin(x / 1.3) * np.sin(y / 1.7 + 1.0))
    return 1.0 + amp * (f - 1.0)


def load_surface(path):
    """A world surface raster (tools/ground_surface.py --world): (cls, x0, y1, res)."""
    z = np.load(path)
    return z["cls"], float(z["x0"]), float(z["y1"]), float(z["res"])


def surface_swap(rgb, sem, base_rgb, base_sem, hfov, pitch, cam_h, cam_x, cam_y, yaw, surface, tags=(10,),
                 amp=1.0, cls=1, ss=2):
    """rgb with the base round's pixels times an asphalt grain where the ground point of a tagged pixel (tagged in
    both renders) has surface class ``cls``; returns (image, share of the frame changed)."""
    h, w = sem.shape
    raster, x0, y1, res = surface
    mask = np.isin(sem, list(tags)) & np.isin(base_sem, list(tags))
    if not mask.any() or cam_h <= 0.2:
        return rgb, 0.0
    gx, gy, foot = ground_xy(w, h, hfov, pitch, cam_h)
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    wx = cam_x + gx * c - gy * s            # CARLA: yaw turns +x towards +y (right)
    wy = cam_y + gx * s + gy * c
    j = np.floor((wx - x0) / res)
    i = np.floor((y1 + wy) / res)           # model y = -CARLA y; row 0 at y1
    ok = np.isfinite(j) & np.isfinite(i) & (j >= 0) & (i >= 0) & (j < raster.shape[1]) & (i < raster.shape[0])
    hit = np.zeros((h, w), bool)
    hit[ok] = raster[i[ok].astype(np.int64), j[ok].astype(np.int64)] == cls
    mask &= hit
    if not mask.any():
        return rgb, 0.0
    sx, sy, _ = ground_xy(w * ss, h * ss, hfov, pitch, cam_h)
    swx, swy = cam_x + sx * c - sy * s, cam_y + sx * s + sy * c
    fac = np.nan_to_num(asphalt(swx, -swy, amp), nan=1.0).reshape(h, ss, w, ss).mean(axis=(1, 3))
    fade = np.clip(1.0 - (np.nan_to_num(foot, nan=1.0) - 0.5 * GRAIN_M) / GRAIN_M, 0.0, 1.0)
    fac = 1.0 + (fac - 1.0) * fade
    fac = fac / max(float(fac[mask].mean()), 1e-3)
    out = np.asarray(rgb, np.float32).copy()
    out[mask] = np.asarray(base_rgb, np.float32)[mask] * fac[mask][:, None]
    return np.clip(out, 0, 255).astype(np.uint8), float(mask.mean())


FLOOR_M, BAY_M = 3.2, 2.6        # m: storey height and window bay of a generic city facade


def facade(um, vm, rng_seed=11, amp=1.0):
    """Luma factor of a window grid at facade coordinates um (along, m) and vm (above the base, m): a shop window
    on the ground floor, punched windows above, each pane its own darkness, light frames around them."""
    bay = np.floor(um / BAY_M)
    fl = np.floor(vm / FLOOR_M)
    fu, fv = um - bay * BAY_M, vm - fl * FLOOR_M
    ground = fl < 1
    u0, u1 = np.where(ground, 0.2, 0.5), np.where(ground, 2.4, 2.1)
    v0, v1 = np.where(ground, 0.3, 0.9), np.where(ground, 2.9, 2.5)
    pane = (fu > u0) & (fu < u1) & (fv > v0) & (fv < v1)
    d = np.minimum(np.minimum(fu - u0, u1 - fu), np.minimum(fv - v0, v1 - fv))
    frame = (~pane) & (d > -0.08)
    h = (np.sin(bay * 12.9898 + fl * 78.233 + rng_seed) * 43758.5453) % 1.0
    glass = 0.38 + 0.4 * h                          # dark panes, a few lighter (reflections, blinds)
    f = np.where(pane, glass, np.where(frame, 1.15, 1.0))
    return 1.0 + amp * (f - 1.0)


def add_facade(rgb, sem, hfov, pitch, cam_h, tags=(3,), amp=1.0, ss=2):
    """rgb with a window grid multiplied into the luma where sem has one of tags. Each column's scale (px per m)
    comes from the distance of its lowest building pixel on a flat ground (a facade facing the camera); columns
    whose base is above the horizon or out of frame keep their pixels."""
    h, w = sem.shape
    mask = np.isin(sem, list(tags))
    if not mask.any() or cam_h <= 0.2:
        return rgb, 0.0
    f = (w / 2.0) / math.tan(math.radians(hfov) / 2.0)
    x, y, _ = ground_xy(w, h, hfov, pitch, cam_h)
    rows = np.arange(h)[:, None]
    has = mask.any(axis=0)
    base = np.where(has, (h - 1) - np.argmax(mask[::-1], axis=0), 0)                 # lowest building row
    dist = np.where(has, np.hypot(x[base, np.arange(w)], y[base, np.arange(w)]), np.nan)
    s = f / np.where(np.isfinite(dist) & (dist > 1.0), dist, np.nan)                  # px per m, NaN: no scale
    ok = np.isfinite(s)
    s_f = np.where(ok, s, 1.0)
    um_c = np.cumsum(np.where(ok, 1.0 / s_f, 0.0))                                    # m along the facades
    sub = (np.arange(ss) + 0.5) / ss - 0.5
    fac = np.zeros((h, w), np.float32)
    for dy in sub:
        for dx in sub:
            vm = (base[None, :] - (rows + dy)) / s_f[None, :]
            um = um_c[None, :] + dx / s_f[None, :]
            fac += facade(um, vm, amp=amp)
    fac /= ss * ss
    fade = np.clip((s_f - 1.5) / 3.0, 0.0, 1.0)[None, :]       # windows under a few pixels: flat
    use = mask & ok[None, :]
    fac = np.where(use, 1.0 + (fac - 1.0) * fade, 1.0)
    if use.any():
        fac = np.where(use, fac / max(float(fac[use].mean()), 1e-3), 1.0)
    out = np.clip(np.asarray(rgb, np.float32) * fac[..., None], 0, 255).astype(np.uint8)
    return out, float(use.mean())


# ---------------------------------------------------------------- rounds

def _rows(path):
    with Path(path).open(newline="") as f:
        return list(csv.DictReader(f))


def _copy_meta(a, b, sub=""):
    (b / sub).mkdir(parents=True, exist_ok=True)
    for f in COPY:
        if (a / sub / f).exists():
            shutil.copy(a / sub / f, b / sub / f)
    (b / sub / "renders").mkdir(exist_ok=True)


def _places(args):
    import realism_score as RS
    cfg = RS.load(args.pilot)
    return [p["name"] for p in RS.places(cfg, args.places)]


def _photo(v, out):
    import realism_check as RC
    from PIL import Image
    try:
        return np.asarray(Image.open(RC.real_image(v, out)).convert("RGB"))
    except Exception as err:  # noqa: BLE001 - a view without its photo is graded by the place's mapping
        print(f"{v['id']}: no photo ({err})", flush=True)
        return None


def cmd_grade(args):
    from PIL import Image
    from coupledcarla import realism as R
    root = Path(args.root) / "rounds"
    parts = tuple(args.parts.split(","))
    names = [n for n in _places(args) if (root / args.a / n / "renders.csv").exists()]
    pooled_src, pooled_dst, per = Stats(), Stats(), {}
    for n in names:
        a = root / args.a / n
        views = {v["id"]: v for v in R.read_views(a / "views.csv")}
        src, dst, pairs = Stats(), Stats(), {}
        for r in _rows(a / "renders.csv"):
            v, rp = views.get(r["id"]), a / "renders" / f"{r['id']}.png"
            if v is None or not rp.exists():
                continue
            ph = _photo(v, a)
            if ph is None:
                continue
            ren = np.asarray(Image.open(rp).convert("RGB"))
            src.add(ren)
            dst.add(ph)
            pairs[r["id"]] = (Stats().add(ren), Stats().add(ph))
        per[n] = (src, dst, pairs)
        pooled_src.hist += src.hist
        pooled_src.n += src.n
        pooled_src.s += src.s
        pooled_src.s2 += src.s2
        pooled_dst.hist += dst.hist
        pooled_dst.n += dst.n
        pooled_dst.s += dst.s
        pooled_dst.s2 += dst.s2
        print(f"{n}: {len(pairs)} render/photo pairs", flush=True)
    report = {}
    for n in names:
        a, b = root / args.a / n, root / args.b / n
        _copy_meta(a, b)
        src, dst, pairs = per[n]
        if args.fit == "all":
            src, dst = pooled_src, pooled_dst
        k = 0
        for rp in sorted((a / "renders").glob("*.png")):
            if rp.stem.endswith("_sem"):
                shutil.copy(rp, b / "renders" / rp.name)
                continue
            s, d = (pairs[rp.stem] if args.fit == "view" and rp.stem in pairs else (src, dst))
            Image.fromarray(grade(np.asarray(Image.open(rp).convert("RGB")), s, d, parts)).save(b / "renders" / rp.name)
            k += 1
        for sub in ("top", "top150"):        # from above: the place's (or all places') street mapping
            if not (a / sub / "renders.csv").exists():
                continue
            _copy_meta(a, b, sub)
            for rp in sorted((a / sub / "renders").glob("*.png")):
                if rp.stem.endswith("_sem"):
                    shutil.copy(rp, b / sub / "renders" / rp.name)
                else:
                    Image.fromarray(grade(np.asarray(Image.open(rp).convert("RGB")), src, dst, parts)).save(
                        b / sub / "renders" / rp.name)
        (ms, ss), (md, sd) = src.mean_sd(), dst.mean_sd()
        lut = luma_lut(src, dst)
        report[n] = {"renders": k, "luma_lut_q": [round(float(lut[i]), 1) for i in (16, 64, 128, 192, 240)],
                     "cbcr_render": [round(float(x), 2) for x in (*ms, *ss)],
                     "cbcr_photo": [round(float(x), 2) for x in (*md, *sd)]}
        print(f"{n}: {k} renders graded ({args.fit}, {','.join(parts)}); luma at 16/64/128/192/240 -> "
              f"{report[n]['luma_lut_q']}", flush=True)
    (root / args.b).mkdir(parents=True, exist_ok=True)
    (root / args.b / "whatif.json").write_text(json.dumps({"from": args.a, "edit": "grade", "fit": args.fit,
                                                           "parts": parts, "places": report}, indent=1))


def cmd_ground(args):
    from PIL import Image
    from coupledcarla import realism as R
    root = Path(args.root) / "rounds"
    tags = tuple(int(t) for t in args.tags.split(","))
    surfaces = dict(kv.split("=", 1) for kv in (getattr(args, "surface", None) or "").split(",") if kv)
    base_root = root / args.base if getattr(args, "base", None) else None
    if surfaces and base_root is None:
        raise SystemExit("--surface needs --base (the same views without ground detail)")
    report = {}
    for n in _places(args):
        a, b = root / args.a / n, root / args.b / n
        if not (a / "renders.csv").exists():
            continue
        _copy_meta(a, b)
        views = {v["id"]: v for v in R.read_views(a / "views.csv")}
        shares, ground = [], []
        surface = load_surface(surfaces[n]) if n in surfaces else None
        if surfaces and surface is None:
            print(f"{n}: no surface raster: renders copied unchanged", flush=True)
        for r in _rows(a / "renders.csv"):
            rp, sp = a / "renders" / f"{r['id']}.png", a / "renders" / f"{r['id']}_sem.png"
            v = views.get(r["id"])
            if not rp.exists() or not sp.exists() or v is None:
                continue
            rgb = np.asarray(Image.open(rp).convert("RGB"))
            sem = np.asarray(Image.open(sp))
            cam_h = float(r["cam_z"]) - float(r["ground_z"])
            if surfaces:
                bp, bs = base_root / n / "renders" / rp.name, base_root / n / "renders" / sp.name
                out, share = rgb, 0.0
                if surface is not None and bp.exists() and bs.exists():
                    out, share = surface_swap(rgb, sem, np.asarray(Image.open(bp).convert("RGB")),
                                              np.asarray(Image.open(bs)), float(r["wide_hfov"]),
                                              float(v.get("pitch") or 0.0), cam_h, float(r["x"]), float(r["y"]),
                                              float(r["yaw"]), surface, tags, args.amp)
            else:
                edit = add_facade if args.cmd == "facade" else add_detail
                out, share = edit(rgb, sem, float(r["wide_hfov"]), float(v.get("pitch") or 0.0), cam_h, tags,
                                  args.amp)
            Image.fromarray(out).save(b / "renders" / rp.name)
            shutil.copy(sp, b / "renders" / sp.name)
            shares.append(share)
            ground.append(share / max(float(np.isin(sem, list(tags)).mean()), 1e-9))
        for sub in ("top", "top150"):        # unchanged from above
            if (a / sub).exists():
                shutil.copytree(a / sub, b / sub, dirs_exist_ok=True,
                                ignore=shutil.ignore_patterns("seg", "topdown.csv"))
        report[n] = {"renders": len(shares), "detail_share_mean": round(float(np.mean(shares)), 4) if shares else 0,
                     "of_tagged_mean": round(float(np.mean(ground)), 4) if ground else 0}
        print(f"{n}: {len(shares)} renders, {args.cmd} detail on {100 * report[n]['detail_share_mean']:.1f} % of the "
              f"frame on average", flush=True)
    (root / args.b).mkdir(parents=True, exist_ok=True)
    (root / args.b / "whatif.json").write_text(json.dumps({"from": args.a, "edit": args.cmd, "tags": tags,
                                                           "amp": args.amp, "base": getattr(args, "base", None),
                                                           "surface": surfaces or None, "places": report}, indent=1))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--pilot", default=str(ROOT / "experiments" / "pilot" / "realism_pilot.yaml"))
    ap.add_argument("--root", default="logs/pilot")
    sub = ap.add_subparsers(dest="cmd", required=True)
    g = sub.add_parser("grade")
    g.add_argument("a")
    g.add_argument("b")
    g.add_argument("--fit", choices=["view", "place", "all"], default="place")
    g.add_argument("--parts", default="y,c")
    g.add_argument("--places", default=None)
    d = sub.add_parser("ground")
    d.add_argument("a")
    d.add_argument("b")
    d.add_argument("--amp", type=float, default=1.0)
    d.add_argument("--tags", default="10")
    d.add_argument("--places", default=None)
    d.add_argument("--surface", default=None, help="place=world.npz,...: swap to asphalt where the raster says so")
    d.add_argument("--base", default=None, help="the round with the same views and no ground detail (--surface)")
    fa = sub.add_parser("facade")
    fa.add_argument("a")
    fa.add_argument("b")
    fa.add_argument("--amp", type=float, default=1.0)
    fa.add_argument("--tags", default="3")
    fa.add_argument("--places", default=None)
    args = ap.parse_args()
    {"grade": cmd_grade, "ground": cmd_ground, "facade": cmd_ground}[args.cmd](args)


if __name__ == "__main__":
    main()
