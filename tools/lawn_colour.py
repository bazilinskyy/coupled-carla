"""How a twin's lawns compare with the grass in real street photos of the same spots (realism round 78, grass78).

    python tools/lawn_colour.py ROUNDS_DIR ROUND --places salamanca,tue_campus [--json OUT]

Reads the round's spot sheets (``<round>/<place>/spots/<view>.jpg``, written by ``realism_score.py score``: the
photo and the render side by side on top, their SegFormer-B2 Cityscapes labels below) and measures, in each half,
the grass: pixels labelled *terrain* or *vegetation* (Cityscapes 9 and 8: SegFormer calls most street-side lawns
vegetation) in the lower 45 % of the frame, below the horizon of a level camera, where vegetation is ground cover
and hedges rather than crowns:

    rel_lum   median luminance of the grass over the median of the paved ground in the same image (road +
              sidewalk), so that the camera's exposure and the sun drop out (linear sRGB, Rec. 709 weights)
    chroma    median CIELAB C* of the grass pixels, hue its median hue angle (degrees; 90 yellow, 135 green)
    a, b      median CIELAB a* (green < 0) and b* (yellow > 0)
    detail    the grass's fine texture: the spread (MAD) of log luminance after a 3-pixel blur is taken out,
              i.e. blade-scale contrast; a flat tiled carpet has little of it

Per place it prints the photo and render medians and the paired differences over the views where both halves have
at least --min-share of grass, with a 95 % bootstrap interval, and what that means for the lawn master's look
parameters (twin_lawn_look.py ``--set``): Lawn Value from rel_lum, Lawn Saturation from chroma. No GPU, no model:
the labels are the sheet's own (nearest Cityscapes colour, as the sheet is a JPEG).
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

# Cityscapes palette (train ids 0..18) as the spot sheets draw it
PALETTE = np.array([
    (128, 64, 128), (244, 35, 232), (70, 70, 70), (102, 102, 156), (190, 153, 153), (153, 153, 153),
    (250, 170, 30), (220, 220, 0), (107, 142, 35), (152, 251, 152), (70, 130, 180), (220, 20, 60),
    (255, 0, 0), (0, 0, 142), (0, 0, 70), (0, 60, 100), (0, 80, 100), (0, 0, 230), (119, 11, 32)], dtype=np.float32)
ROAD, SIDEWALK, VEGETATION, TERRAIN = 0, 1, 8, 9
GAP = 3          # white gap between the sheet's panels (px)
LOWER = 0.45     # the part of the frame (from the bottom) whose vegetation counts as grass


def panels(sheet: np.ndarray):
    """(photo, render, photo labels, render labels) of a spot sheet (HxWx3 uint8): two columns split by a white
    gap, two rows (images, labels) split likewise, a caption below."""
    white = sheet.min(axis=2) > 240
    cols = np.nonzero(white[: sheet.shape[0] // 3].mean(axis=0) > 0.9)[0]
    rows = np.nonzero(white.mean(axis=1) > 0.9)[0]
    if not len(cols) or not len(rows):
        return None
    cx = int(cols[0])
    r0 = int(rows[0])
    rest = rows[rows > r0 + GAP + 10]
    if not len(rest):
        return None
    r1 = int(rest[0])
    x2 = int(cols[-1]) + 1
    top0, top1 = sheet[:r0, :cx], sheet[:r0, x2:]
    lab0, lab1 = sheet[r0 + GAP + 1:r1, :cx], sheet[r0 + GAP + 1:r1, x2:]
    h = min(top0.shape[0], lab0.shape[0])
    w = min(top0.shape[1], top1.shape[1], lab0.shape[1], lab1.shape[1])
    return top0[:h, :w], top1[:h, :w], labels(lab0[:h, :w]), labels(lab1[:h, :w])


def labels(rgb: np.ndarray) -> np.ndarray:
    """Train ids of a label panel: the nearest palette colour per pixel."""
    f = rgb.reshape(-1, 3).astype(np.float32)
    d = ((f[:, None, :] - PALETTE[None, :, :]) ** 2).sum(axis=2)
    return d.argmin(axis=1).reshape(rgb.shape[:2])


def linear(rgb: np.ndarray) -> np.ndarray:
    c = rgb.astype(np.float32) / 255.0
    return np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4)


def lab(lin: np.ndarray) -> np.ndarray:
    """CIELAB (D65) of linear sRGB, Nx3."""
    m = np.array([[0.4124, 0.3576, 0.1805], [0.2126, 0.7152, 0.0722], [0.0193, 0.1192, 0.9505]], np.float32)
    xyz = lin @ m.T / np.array([0.9505, 1.0, 1.089], np.float32)
    f = np.where(xyz > 0.008856, np.cbrt(xyz), 7.787 * xyz + 16.0 / 116.0)
    return np.stack([116.0 * f[:, 1] - 16.0, 500.0 * (f[:, 0] - f[:, 1]), 200.0 * (f[:, 1] - f[:, 2])], axis=1)


def _blur(a: np.ndarray, r: int = 3) -> np.ndarray:
    k = np.ones(2 * r + 1, np.float32) / (2 * r + 1)
    a = np.apply_along_axis(lambda v: np.convolve(np.pad(v, r, mode="edge"), k, mode="valid"), 0, a)
    return np.apply_along_axis(lambda v: np.convolve(np.pad(v, r, mode="edge"), k, mode="valid"), 1, a)


def measure(img: np.ndarray, lab_ids: np.ndarray, min_share: float):
    """The grass measures of one image, or None when it shows too little grass or no paved ground."""
    h = img.shape[0]
    cut = int(h * (1.0 - LOWER))
    ids = lab_ids[cut:]
    lin = linear(img[cut:])
    lum = lin @ np.array([0.2126, 0.7152, 0.0722], np.float32)
    grass = (ids == TERRAIN) | (ids == VEGETATION)
    if grass.mean() < min_share:
        return None
    paved = (ids == ROAD) | (ids == SIDEWALK)
    if paved.sum() < 200:
        return None
    # the grass core: two pixels in from its label edge (labels are coarse at the edges)
    core = grass & (_blur(grass.astype(np.float32), 2) > 0.99)
    if core.sum() < 100:
        core = grass
    L = lab(lin[core])
    ll = np.log(np.maximum(lum, 1e-4))
    hp = (ll - _blur(ll, 3))[core]
    hue = np.degrees(np.arctan2(np.median(L[:, 2]), np.median(L[:, 1]))) % 360.0
    return {"share": float(grass.mean()),
            "rel_lum": float(np.median(lum[core]) / max(np.median(lum[paved]), 1e-4)),
            "L": float(np.median(L[:, 0])), "a": float(np.median(L[:, 1])), "b": float(np.median(L[:, 2])),
            "chroma": float(np.median(np.hypot(L[:, 1], L[:, 2]))), "hue": float(hue),
            "detail": float(np.median(np.abs(hp - np.median(hp))) * 1.4826)}


def _boot(d, n=2000, seed=0):
    d = np.asarray(d, float)
    if len(d) < 2:
        return (float("nan"), float("nan"))
    r = np.random.default_rng(seed)
    m = [np.median(d[r.integers(0, len(d), len(d))]) for _ in range(n)]
    return float(np.percentile(m, 2.5)), float(np.percentile(m, 97.5))


KEYS = ("rel_lum", "chroma", "hue", "a", "b", "detail")


def place_stats(spots_dir: Path, min_share: float):
    from PIL import Image
    views = []
    for p in sorted(spots_dir.glob("*.jpg")):
        try:
            got = panels(np.asarray(Image.open(p).convert("RGB")))
        except Exception:  # noqa: BLE001
            got = None
        if got is None:
            continue
        photo, render, lp, lr = got
        views.append((p.stem, measure(photo, lp, min_share), measure(render, lr, min_share)))
    out = {"views": len(views), "photo_grass": sum(1 for _, a, _ in views if a),
           "render_grass": sum(1 for _, _, b in views if b), "both": [], "per_view": {}}
    for vid, a, b in views:
        if a or b:
            out["per_view"][vid] = {"photo": a, "render": b}
    for k in KEYS:
        pa = [a[k] for _, a, _ in views if a]
        pb = [b[k] for _, _, b in views if b]
        both = [(a[k], b[k]) for _, a, b in views if a and b]
        d = [y - x for x, y in both]
        out[k] = {"photo": float(np.median(pa)) if pa else None, "render": float(np.median(pb)) if pb else None,
                  "paired": len(both), "diff": float(np.median(d)) if d else None, "ci": _boot(d) if d else None}
    out["both"] = [vid for vid, a, b in views if a and b]
    return out


def advice(st):
    """The look parameters that would bring the render's lawn to the photos' (multipliers on the current ones),
    from all views with grass (photo set against render set: the paired views are few)."""
    r = {}
    if st["rel_lum"]["photo"] and st["rel_lum"]["render"]:
        r["lawn_value_x"] = round(st["rel_lum"]["photo"] / st["rel_lum"]["render"], 3)
    if st["chroma"]["photo"] and st["chroma"]["render"]:
        r["lawn_saturation_x"] = round(st["chroma"]["photo"] / st["chroma"]["render"], 3)
    if st["hue"]["photo"] is not None and st["hue"]["render"] is not None:
        r["hue_shift_deg"] = round(st["hue"]["photo"] - st["hue"]["render"], 1)
    if st["detail"]["photo"] and st["detail"]["render"]:
        r["detail_x"] = round(st["detail"]["photo"] / st["detail"]["render"], 3)
    return r


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("rounds", help="the rounds folder (logs/pilot/rounds)")
    ap.add_argument("round")
    ap.add_argument("--places", required=True)
    ap.add_argument("--set", default="", help="a view set inside the place folder (street, heldout_street)")
    ap.add_argument("--min-share", type=float, default=0.01, help="grass share of the lower frame to count a view")
    ap.add_argument("--json", default=None)
    o = ap.parse_args(argv)
    res = {}
    print("| place | views | photo grass | render grass | paired | measure | photo | render | paired diff [95 %] |")
    print("|---|---|---|---|---|---|---|---|---|")
    for place in o.places.split(","):
        d = Path(o.rounds) / o.round / place
        if o.set:
            d = d / o.set
        st = place_stats(d / "spots", o.min_share)
        st["advice"] = advice(st) if st["photo_grass"] and st["render_grass"] else {}
        res[place] = st
        for k in KEYS:
            s = st[k]
            f = (lambda v: "-" if v is None else "%.3f" % v)
            ci = "" if not s["ci"] else " [%.3f, %.3f]" % tuple(s["ci"])
            print("| %s | %d | %d | %d | %d | %s | %s | %s | %s%s |" % (
                place, st["views"], st["photo_grass"], st["render_grass"], s["paired"], k, f(s["photo"]),
                f(s["render"]), f(s["diff"]), ci))
        print("| %s | advice | %s |" % (place, json.dumps(st["advice"])))
    if o.json:
        Path(o.json).write_text(json.dumps(res, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
