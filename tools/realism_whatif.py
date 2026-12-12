"""What-if rounds for the realism pilot: how far the street score would move if the renders differed in one respect.

    # a round B made from round A's renders, changed in one way (A's renders are kept; nothing is rendered)
    python tools/realism_whatif.py grade A B --fit view|place|all [--parts y,c] [--places a,b]
    python tools/realism_whatif.py ground A B [--amp 1.0] [--tags 10] [--places a,b]
    python tools/realism_whatif.py facade A B [--amp 1.0] [--tags 3] [--places a,b]
    python tools/realism_whatif.py shadows A B [--lift 12|fit] [--shape lift|gain] [--knee 64] [--places a,b]
    python tools/realism_whatif.py lawn A B --grass Grass004_2K_Color.jpg [--places a,b]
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
- facade: the buildings (tag 3) get a generic window grid (3.2 m storeys, 2.6 m bays, a shop window on the ground
  floor, each pane its own darkness, light frames), scaled per image column from the distance of the column's
  lowest building pixel on a flat ground (a facade facing the camera), multiplied into the luma with the facade's
  mean kept. A rough stand-in for "facades with windows instead of flat or repeated textures".
- shadows: only the darkest part of the luma brightened, fading to nothing at the --knee, colour kept: a toe lift
  (black up by --lift levels) or with --shape gain a shadow gain (the darks times up to 1 + --lift, black stays
  black, as more light into the shadows would give). One setting per place, as a camera profile could do: a fixed
  --lift for every place, or --lift fit, per place the smallest lift that brings its renders' near-black share (luma
  < 20) to its photos' (0 where the renders are not darker than the photos). Street and top-down renders alike. The
  canyon shadows of Shibuya (5.7 % near-black against 3.1 % in its photos, round 72).
- lawn: the twin ground (tag 10) where a register maps planted ground (the map's real/bgt.json: BGT
  begroeidterreindeel and planted verges; Dutch places only, others are copied unchanged) drawn as grass: the
  twins' own lawn texture (--grass, ambientCG Grass004, CC0; carla-digitaltwins tools/fetch_lawn_textures.py) laid
  on a flat ground under the camera at the lawn material's 1.6 m tiling, mip-mapped by the pixel's footprint, in the
  render's own light (its luma, blurred over the paving detail) at LAWN_ALBEDO of the ground's brightness. What
  carla-digitaltwins' ground_green (round 77) would change in the levels, before they are re-textured: the aerial
  photo misses most lawns under crowns and in leaf-off photos, and the paved-looking ground there reads as road.
  Main and street sets.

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


# ---------------------------------------------------------------- shadows (a toe lift of the luma)

NEAR_BLACK = 20.0       # luma under this is "near black" (twin-gap-analysis.md: L < 20)


def toe_curve(y, lift, knee, shape="lift"):
    """Luma y (0-255) with its darkest part brightened, unchanged from the knee up, meeting the identity there with
    the same slope (no band); t = 1 - y / knee below the knee.
    - "lift" (a toe lift): y + lift * t^2. Black rises by `lift` levels; the darks' contrast shrinks (slope
      1 - 2 lift / knee at black). Monotone while lift <= knee / 2.
    - "gain" (a shadow gain): y * (1 + lift * t^2). Black stays black, the darks open up (slope 1 + lift at black),
      as more light into the shadows would. Monotone while lift < 3."""
    y = np.asarray(y, np.float32)
    t = np.clip(1.0 - y / float(knee), 0.0, 1.0)
    if shape == "gain":
        return y * (1.0 + float(lift) * t * t)
    return y + float(lift) * t * t


def max_strength(knee, shape="lift"):
    """The strongest setting that keeps toe_curve monotone."""
    return 2.5 if shape == "gain" else knee / 2.0


def near_black_share(stats, lift=0.0, knee=64.0, shape="lift"):
    """Share of the pixels of a Stats population under NEAR_BLACK after toe_curve(lift, knee, shape)."""
    lifted = toe_curve(np.arange(256) + 0.5, lift, knee, shape)
    return float(stats.hist[lifted < NEAR_BLACK].sum() / max(stats.hist.sum(), 1e-9))


def fit_lift(src, dst, knee=64.0, max_lift=None, shape="lift"):
    """The one setting for a place: the smallest that brings its renders' (src) near-black share down to its
    photos' (dst). 0 where the renders have no more near-black pixels than the photos (shadows only brightened,
    never deepened); at most max_strength (the curve stays monotone)."""
    top = max_strength(knee, shape) if max_lift is None else min(max_lift, max_strength(knee, shape))
    want = near_black_share(dst, 0.0, knee)
    if near_black_share(src, 0.0, knee) <= want:
        return 0.0
    if near_black_share(src, top, knee, shape) > want:
        return float(top)
    lo, hi = 0.0, float(top)
    for _ in range(40):
        mid = 0.5 * (lo + hi)
        lo, hi = (mid, hi) if near_black_share(src, mid, knee, shape) > want else (lo, mid)
    return float(hi)


def lift_shadows(rgb, lift, knee=64.0, shape="lift"):
    """rgb with its luma's darkest part brightened (toe_curve), the colour (Cb, Cr) kept."""
    if lift <= 0:
        return np.asarray(rgb, np.uint8)
    ycc = to_ycc(rgb)
    ycc[..., 0] = toe_curve(ycc[..., 0], lift, knee, shape)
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

LAWN_TILE_M = 1.6        # m: the twins' lawn material tiles the grass texture this often (lawn_material.tile_m)
LAWN_ALBEDO = 0.7        # a lawn's brightness relative to the paved ground it replaces (same light)
GREEN_RES = 0.25         # m: the measured-green raster


def measured_green(mdir):
    """(raster bool, x0, y0, res) of the BGT's planted ground in CARLA x, y (a map folder's real/bgt.json; None when
    the map has none: outside the Netherlands)."""
    from PIL import Image, ImageDraw
    from coupledcarla.streetset import LonLat
    f = Path(mdir) / "real" / "bgt.json"
    if not f.exists() or not (Path(mdir) / "geo.net.xml").exists():
        return None
    to_xy = LonLat(Path(mdir) / "geo.net.xml")
    planted = ("groen", "gras", "struik", "bos", "heide", "riet")
    rings = []
    for srf in json.loads(f.read_text()).get("surfaces", []):
        c, v = srf.get("c"), str(srf.get("v") or "").lower()
        if c == "begroeidterreindeel" or (c == "ondersteunendwegdeel" and any(k in v for k in planted)):
            rings.append([[to_xy(lat, lon) for lon, lat in r] for r in srf["r"]])
    if not rings:
        return None
    pts = np.array([p for rr in rings for p in rr[0]])
    x0, y0 = pts.min(axis=0) - 1
    w, h = (np.ceil((pts.max(axis=0) + 1 - (x0, y0)) / GREEN_RES)).astype(int)
    im = Image.new("1", (int(w), int(h)), 0)
    d = ImageDraw.Draw(im)
    for rr in rings:
        d.polygon([((x - x0) / GREEN_RES, (y - y0) / GREEN_RES) for x, y in rr[0]], fill=1)
        for hole in rr[1:]:
            d.polygon([((x - x0) / GREEN_RES, (y - y0) / GREEN_RES) for x, y in hole], fill=0)
    return np.asarray(im, bool), float(x0), float(y0), GREEN_RES


def _pyramid(tex):
    """Box-filtered mip levels of a texture (float32 RGB), level 0 first."""
    out = [np.asarray(tex, np.float32)]
    while min(out[-1].shape[:2]) > 4:
        a = out[-1]
        h, w = a.shape[0] // 2 * 2, a.shape[1] // 2 * 2
        out.append(a[:h, :w].reshape(h // 2, 2, w // 2, 2, 3).mean(axis=(1, 3)))
    return out


def _box(a, r):
    """Mean over a (2r+1) square around each pixel (edges clamped), numpy only."""
    a = np.asarray(a, np.float64)
    for ax in (0, 1):
        p = np.pad(a, [(r + 1, r) if k == ax else (0, 0) for k in (0, 1)], mode="edge")
        c = np.cumsum(p, axis=ax)
        a = (np.take(c, range(2 * r + 1, c.shape[ax]), axis=ax) - np.take(c, range(0, c.shape[ax] - 2 * r - 1), axis=ax)) / (2 * r + 1)
    return a


def add_lawn(rgb, sem, hfov, pitch, cam_h, x, y, yaw, green, pyr, tags=(10,), far=80.0):
    """rgb with grass where sem has one of tags and the flat-ground point under the pixel is measured green.
    (x, y, yaw): the camera in CARLA's frame; green: measured_green(); pyr: _pyramid(grass texture)."""
    h, w = sem.shape
    gx, gy, foot = ground_xy(w, h, hfov, pitch, cam_h)
    a = math.radians(yaw)
    wx = x + gx * math.cos(a) - gy * math.sin(a)
    wy = y + gx * math.sin(a) + gy * math.cos(a)
    ras, x0, y0, res = green
    ok = np.isfinite(wx) & (np.hypot(gx, gy) <= far) & np.isin(sem, list(tags))
    ci = np.clip(np.nan_to_num((wx - x0) / res, nan=-1).astype(int), -1, ras.shape[1])
    ri = np.clip(np.nan_to_num((wy - y0) / res, nan=-1).astype(int), -1, ras.shape[0])
    inside = (ci >= 0) & (ci < ras.shape[1]) & (ri >= 0) & (ri < ras.shape[0])
    mask = ok & inside
    mask[mask] = ras[ri[mask], ci[mask]]
    if not mask.any():
        return rgb, 0.0
    texel = LAWN_TILE_M / pyr[0].shape[1]
    lev = np.clip(np.log2(np.maximum(np.nan_to_num(foot, nan=1.0) / texel, 1.0)), 0, len(pyr) - 1).astype(int)
    grass = np.zeros((h, w, 3), np.float32)
    for k in np.unique(lev[mask]):
        sel = mask & (lev == k)
        t = pyr[k]
        u = ((wx[sel] / LAWN_TILE_M) % 1.0) * t.shape[1]
        v = ((wy[sel] / LAWN_TILE_M) % 1.0) * t.shape[0]
        grass[sel] = t[np.clip(v.astype(int), 0, t.shape[0] - 1), np.clip(u.astype(int), 0, t.shape[1] - 1)]
    src = np.asarray(rgb, np.float32)
    lum = src.mean(axis=-1)
    light = _box(np.where(mask, lum, 0.0), 9) / np.maximum(_box(mask.astype(np.float32), 9), 1e-3)  # light, not pavers
    glum = np.maximum(grass.mean(axis=-1), 1.0)
    gain = LAWN_ALBEDO * light / float(np.mean(glum[mask]))
    out = src.copy()
    out[mask] = np.clip(grass[mask] * gain[mask][:, None], 0, 255)
    return out.astype(np.uint8), float(mask.mean())


def cmd_lawn(args):
    from PIL import Image
    import realism_check as RC
    import realism_score as RS
    from coupledcarla import realism as R
    root = Path(args.root) / "rounds"
    pyr = _pyramid(np.asarray(Image.open(args.grass).convert("RGB")))
    cfg = RS.load(args.pilot)
    report = {}
    for p in RS.places(cfg, args.places):
        n = p["name"]
        if not (root / args.a / n / "renders.csv").exists():
            continue
        green = None
        if p.get("twin"):
            green = measured_green(RC._map(str(ROOT / p["twin"]))[1])
        rep = {}
        for sub in ("", "street"):
            a, b = root / args.a / n / sub, root / args.b / n / sub
            if not (a / "renders.csv").exists():
                continue
            _copy_meta(root / args.a / n, root / args.b / n, sub)
            views = {v["id"]: v for v in R.read_views(a / "views.csv")}
            shares = []
            for r in _rows(a / "renders.csv"):
                rp, sp = a / "renders" / f"{r['id']}.png", a / "renders" / f"{r['id']}_sem.png"
                v = views.get(r["id"])
                if not rp.exists() or not sp.exists() or v is None:
                    continue
                if green is None:
                    shutil.copy(rp, b / "renders" / rp.name)
                else:
                    rgb = np.asarray(Image.open(rp).convert("RGB"))
                    sem = np.asarray(Image.open(sp))
                    out, share = add_lawn(rgb, sem, float(r["wide_hfov"]), float(v.get("pitch") or 0.0),
                                          float(r["cam_z"]) - float(r["ground_z"]), float(r["x"]), float(r["y"]),
                                          float(r["yaw"]), green, pyr)
                    Image.fromarray(out).save(b / "renders" / rp.name)
                    shares.append(share)
                shutil.copy(sp, b / "renders" / sp.name)
            if not sub:
                for t in ("top", "top150"):        # unchanged from above
                    if (a / t).exists():
                        shutil.copytree(a / t, b / t, dirs_exist_ok=True,
                                        ignore=shutil.ignore_patterns("seg", "topdown.csv"))
            rep[sub or "photo"] = {"renders": len(shares), "lawn_share_mean": round(float(np.mean(shares)), 4)
                                   if shares else 0.0}
        report[n] = {"measured_green": green is not None, **rep}
        print(f"{n}: {json.dumps(report[n])}", flush=True)
    (root / args.b).mkdir(parents=True, exist_ok=True)
    (root / args.b / "whatif.json").write_text(json.dumps({"from": args.a, "edit": "lawn", "grass": str(args.grass),
                                                           "places": report}, indent=1))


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


def cmd_shadows(args):
    """One toe lift per place (a camera profile per place can do that; one fitted per view could not): a fixed
    --lift for every place, or --lift fit: per place the lift that brings its renders' near-black share to its
    photos' (none where the renders are not darker). Street and top-down renders alike, as a profile would."""
    from PIL import Image
    from coupledcarla import realism as R
    root = Path(args.root) / "rounds"
    report = {}
    for n in _places(args):
        a, b = root / args.a / n, root / args.b / n
        if not (a / "renders.csv").exists():
            continue
        views = {v["id"]: v for v in R.read_views(a / "views.csv")}
        src, dst = Stats(), Stats()
        renders = [rp for rp in sorted((a / "renders").glob("*.png")) if not rp.stem.endswith("_sem")]
        for rp in renders:
            src.add(np.asarray(Image.open(rp).convert("RGB")))
            v = views.get(rp.stem)
            ph = _photo(v, a) if v is not None and args.lift == "fit" else None
            if ph is not None:
                dst.add(ph)
        if args.lift == "fit":
            lift = fit_lift(src, dst, args.knee, shape=args.shape) if dst.n else 0.0
        else:
            lift = min(float(args.lift), max_strength(args.knee, args.shape))
        _copy_meta(a, b)
        for rp in sorted((a / "renders").glob("*.png")):
            if rp.stem.endswith("_sem"):
                shutil.copy(rp, b / "renders" / rp.name)
            else:
                Image.fromarray(lift_shadows(np.asarray(Image.open(rp).convert("RGB")), lift, args.knee, args.shape)).save(
                    b / "renders" / rp.name)
        for sub in ("top", "top150"):
            if not (a / sub / "renders.csv").exists():
                continue
            _copy_meta(a, b, sub)
            for rp in sorted((a / sub / "renders").glob("*.png")):
                if rp.stem.endswith("_sem"):
                    shutil.copy(rp, b / sub / "renders" / rp.name)
                else:
                    Image.fromarray(lift_shadows(np.asarray(Image.open(rp).convert("RGB")), lift, args.knee, args.shape)).save(
                        b / sub / "renders" / rp.name)
        report[n] = {"renders": len(renders), "lift": round(lift, 3), "shape": args.shape, "knee": args.knee,
                     "near_black_render": round(near_black_share(src), 4),
                     "near_black_lifted": round(near_black_share(src, lift, args.knee, args.shape), 4)}
        if dst.n:
            report[n]["near_black_photo"] = round(near_black_share(dst), 4)
        print(f"{n}: {len(renders)} renders, shadows {args.shape} {lift:.2f} (knee {args.knee:.0f}); near-black "
              f"{100 * report[n]['near_black_render']:.1f} % -> {100 * report[n]['near_black_lifted']:.1f} %"
              + (f" (photos {100 * report[n]['near_black_photo']:.1f} %)" if dst.n else ""), flush=True)
    (root / args.b).mkdir(parents=True, exist_ok=True)
    (root / args.b / "whatif.json").write_text(json.dumps({"from": args.a, "edit": "shadows", "lift": args.lift, "shape": args.shape,
                                                           "knee": args.knee, "places": report}, indent=1))


def cmd_ground(args):
    from PIL import Image
    from coupledcarla import realism as R
    root = Path(args.root) / "rounds"
    tags = tuple(int(t) for t in args.tags.split(","))
    report = {}
    for n in _places(args):
        a, b = root / args.a / n, root / args.b / n
        if not (a / "renders.csv").exists():
            continue
        _copy_meta(a, b)
        views = {v["id"]: v for v in R.read_views(a / "views.csv")}
        shares = []
        for r in _rows(a / "renders.csv"):
            rp, sp = a / "renders" / f"{r['id']}.png", a / "renders" / f"{r['id']}_sem.png"
            v = views.get(r["id"])
            if not rp.exists() or not sp.exists() or v is None:
                continue
            rgb = np.asarray(Image.open(rp).convert("RGB"))
            sem = np.asarray(Image.open(sp))
            cam_h = float(r["cam_z"]) - float(r["ground_z"])
            edit = add_facade if args.cmd == "facade" else add_detail
            out, share = edit(rgb, sem, float(r["wide_hfov"]), float(v.get("pitch") or 0.0), cam_h, tags, args.amp)
            Image.fromarray(out).save(b / "renders" / rp.name)
            shutil.copy(sp, b / "renders" / sp.name)
            shares.append(share)
        for sub in ("top", "top150"):        # unchanged from above
            if (a / sub).exists():
                shutil.copytree(a / sub, b / sub, dirs_exist_ok=True,
                                ignore=shutil.ignore_patterns("seg", "topdown.csv"))
        report[n] = {"renders": len(shares), "detail_share_mean": round(float(np.mean(shares)), 4) if shares else 0}
        print(f"{n}: {len(shares)} renders, {args.cmd} detail on {100 * report[n]['detail_share_mean']:.1f} % of the "
              f"frame on average", flush=True)
    (root / args.b).mkdir(parents=True, exist_ok=True)
    (root / args.b / "whatif.json").write_text(json.dumps({"from": args.a, "edit": args.cmd, "tags": tags,
                                                           "amp": args.amp, "places": report}, indent=1))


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
    fa = sub.add_parser("facade")
    fa.add_argument("a")
    fa.add_argument("b")
    fa.add_argument("--amp", type=float, default=1.0)
    fa.add_argument("--tags", default="3")
    fa.add_argument("--places", default=None)
    sh = sub.add_parser("shadows")
    sh.add_argument("a")
    sh.add_argument("b")
    sh.add_argument("--lift", default="fit",
                    help="levels the black rises (one for every place), or 'fit': per place, to its photos' "
                         "near-black share")
    sh.add_argument("--knee", type=float, default=64.0, help="luma above which nothing changes")
    sh.add_argument("--shape", choices=["lift", "gain"], default="lift",
                    help="lift: black raised by --lift levels (flatter darks); gain: the darks multiplied by up to "
                         "1 + --lift (black stays black, the darks open up)")
    sh.add_argument("--places", default=None)
    lw = sub.add_parser("lawn")
    lw.add_argument("a")
    lw.add_argument("b")
    lw.add_argument("--grass", default=str(Path.home() / ".cache" / "twinmodel" / "lawn" / "Grass004_2K_Color.jpg"),
                    help="the grass texture (the twins' lawn albedo)")
    lw.add_argument("--places", default=None)
    args = ap.parse_args()
    {"grade": cmd_grade, "ground": cmd_ground, "facade": cmd_ground, "shadows": cmd_shadows,
     "lawn": cmd_lawn}[args.cmd](args)


if __name__ == "__main__":
    main()
