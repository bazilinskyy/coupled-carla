"""Which surfaces' textures lower a round's realism most: per Cityscapes class, how much of the frame it covers in
the renders and how far its texture statistics are from the same class in the photos (realism round 77, look77).

    python tools/texture_audit.py ROUND_DIR [--places p ...] [--out audit.json] [--crops DIR]

ROUND_DIR is a scored round (rounds/<round>/<place>/compare.csv + spots/<id>.jpg: the photo and the aligned render
side by side, as the spot score compared them). Both halves are segmented with the scorer's SegFormer (Cityscapes
ids), and per class region the script measures

  * share: the class's share of the render frame (what the eye sees of it);
  * fine detail: mean |Laplacian| of luminance over mean luminance at full size (blades, joints, grain);
  * macro variation: the region's luminance spread at 1/8 size over its mean (patches, wear, colour blotches);
  * saturation and hue (HSV, region mean; hue only for terrain and vegetation);
  * the photo's values for the same class in the same view.

"Wrongness" per class = mean over views where both have the class of |log fine ratio| + |log macro ratio| +
|saturation difference| / 0.15; "impact" = render share x wrongness. Plain numbers, no model judgement beyond
the segmentation; crops (--crops) of the worst views per class are for a person to look at.
"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

CLASSES = {0: "road", 1: "sidewalk", 2: "building", 3: "wall", 8: "vegetation", 9: "terrain"}
MIN_SHARE = 0.01       # a class smaller than this in either image is not compared in that view


def _hsv(rgb):
    f = rgb.astype(np.float32) / 255.0
    mx, mn = f.max(-1), f.min(-1)
    s = np.where(mx > 0, (mx - mn) / np.maximum(mx, 1e-6), 0.0)
    r, g, b = f[..., 0], f[..., 1], f[..., 2]
    d = np.maximum(mx - mn, 1e-6)
    h = np.where(mx == r, ((g - b) / d) % 6, np.where(mx == g, (b - r) / d + 2, (r - g) / d + 4)) * 60.0
    return h, s


def _lum(rgb):
    return rgb.astype(np.float32) @ np.array([0.2126, 0.7152, 0.0722], np.float32)


def _shifts(a):
    p = np.pad(a, 1, mode="edge")
    return p[:-2, 1:-1], p[2:, 1:-1], p[1:-1, :-2], p[1:-1, 2:]


def _erode(m, n):
    for _ in range(n):
        u, d, l, r = _shifts(m)
        m = m & u & d & l & r
    return m


def _blur3(y):
    u, d, l, r = _shifts(y)
    return (4 * y + u + d + l + r) / 8.0


def _laplace(y):
    u, d, l, r = _shifts(y)
    return u + d + l + r - 4 * y


def region_stats(rgb, mask):
    """Texture statistics of rgb inside mask (bool), None when the region is too small."""
    if mask.mean() < MIN_SHARE:
        return None
    y = _lum(rgb)
    inner = _erode(mask, 3)       # no class edges in the detail measure
    if inner.sum() < 200:
        return None
    lap = np.abs(_laplace(_blur3(y)))
    mu = float(y[mask].mean())
    fine = float(lap[inner].mean()) / max(mu, 1.0)
    k = 8
    hh, ww = (y.shape[0] // k) * k, (y.shape[1] // k) * k
    ys = y[:hh, :ww].reshape(hh // k, k, ww // k, k).mean((1, 3))
    ms = mask[:hh, :ww].reshape(hh // k, k, ww // k, k).mean((1, 3)) > 0.95
    macro = float(ys[ms].std()) / max(mu, 1.0) if ms.sum() >= 12 else None
    h, s = _hsv(rgb)
    hm = h[mask]
    hue = float(np.degrees(np.arctan2(np.sin(np.radians(hm)).mean(), np.cos(np.radians(hm)).mean())) % 360)
    return {"share": float(mask.mean()), "lum": mu, "fine": fine, "macro": macro, "sat": float(s[mask].mean()),
            "hue": hue}


def wrongness(r, p):
    w = abs(np.log(max(r["fine"], 1e-4) / max(p["fine"], 1e-4))) + abs(r["sat"] - p["sat"]) / 0.15
    if r["macro"] is not None and p["macro"] is not None:
        w += abs(np.log(max(r["macro"], 1e-4) / max(p["macro"], 1e-4)))
    return float(w)


def audit_place(pdir, segment, crops=None):
    from PIL import Image
    rows = list(csv.DictReader((pdir / "compare.csv").open(newline="")))
    per = {c: [] for c in CLASSES.values()}
    shares = {c: [] for c in CLASSES.values()}
    for r in rows:
        if r.get("excluded"):
            continue
        sp = pdir / "spots" / f"{r['id']}.jpg"
        if not sp.exists():
            continue
        w, h = int(float(r["cmp_width"])), int(float(r["cmp_height"]))
        a = np.asarray(Image.open(sp).convert("RGB"))
        photo, render = a[:h, :w], a[:h, w + 4:2 * w + 4]
        if render.shape != photo.shape:
            continue
        lp, lr = segment(photo), segment(render)
        for cid, name in CLASSES.items():
            mr, mp = lr == cid, lp == cid
            shares[name].append(float(mr.mean()))
            sr, spp = region_stats(render, mr), region_stats(photo, mp)
            if sr is None or spp is None:
                continue
            per[name].append({"id": r["id"], "render": sr, "photo": spp, "wrong": wrongness(sr, spp)})
    out = {}
    for name in CLASSES.values():
        v = per[name]
        sh = float(np.mean(shares[name])) if shares[name] else 0.0
        if not v:
            out[name] = {"share": sh, "n": 0}
            continue

        def m(side, key):
            xs = [x[side][key] for x in v if x[side][key] is not None]
            return float(np.median(xs)) if xs else None
        wr = float(np.mean([x["wrong"] for x in v]))
        out[name] = {"share": sh, "n": len(v), "wrong": wr, "impact": sh * wr,
                     **{f"{s}_{k}": m(s, k) for s in ("render", "photo") for k in ("fine", "macro", "sat", "lum",
                                                                                     "hue")},
                     "worst": [x["id"] for x in sorted(v, key=lambda x: -x["wrong"] * x["render"]["share"])[:4]]}
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("round_dir")
    ap.add_argument("--places", nargs="*")
    ap.add_argument("--out")
    ap.add_argument("--device")
    a = ap.parse_args(argv)
    from coupledcarla.realism import Segmenter
    seg = Segmenter(device=a.device)
    rd = Path(a.round_dir)
    places = a.places or sorted(p.name for p in rd.iterdir() if (p / "compare.csv").exists())
    res = {}
    for p in places:
        res[p] = audit_place(rd / p, seg)
        print(p)
        for name, s in sorted(res[p].items(), key=lambda kv: -kv[1].get("impact", 0)):
            if not s.get("n"):
                continue
            print("  %-10s share %.3f wrong %.2f impact %.3f | fine r/p %.3f/%.3f macro r/p %s/%s sat r/p %.2f/%.2f "
                  "hue r/p %.0f/%.0f n=%d" % (
                      name, s["share"], s["wrong"], s["impact"], s["render_fine"], s["photo_fine"],
                      "%.3f" % s["render_macro"] if s["render_macro"] is not None else "-",
                      "%.3f" % s["photo_macro"] if s["photo_macro"] is not None else "-",
                      s["render_sat"], s["photo_sat"], s["render_hue"], s["photo_hue"], s["n"]))
    if a.out:
        Path(a.out).write_text(json.dumps(res, indent=1))


if __name__ == "__main__":
    main()
