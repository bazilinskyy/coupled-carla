"""Render defects of a realism round (realism round 75): views whose render is broken by the twin or the camera, not
by what the round tests, so that neither the score nor a pick page reads them as a look difference.

Each street render (<round>/<place>/renders/<id>.png, its labels <id>_sem.png and its renders.csv row) gets flags:

* ``dark_ground``: the lower part of the frame is mostly near-black while the sky part is lit. The camera stands
  under or inside a surface that hides the sun and the sky (Shibuya round 73: under the twin's ground slab that the
  export had pulled up to an expressway deck, map_1243153541192952 and map_1314103516759431).
* ``flat``: one flat colour fills most of the frame (the camera inside a vehicle, a wall or a smooth mesh).
* ``inside``: one semantic class other than road, pavement, terrain, vegetation or sky fills most of the labels
  (inside a car, a bus, a building).
* ``sem_invalid``: the label image is not a label image (more distinct values than CARLA has classes): the first
  frame of a semantic camera after the server started (one view per run in every round up to 74).
* ``under_surface``: renders.csv's ``overhead_m`` (an upward ray from the camera, realism_check render since round
  75) found a surface less than OVERHEAD_MIN_M above the camera: it stands inside a mesh.
* ``wide_fov``: the render's field of view exceeds WIDE_FOV_DEG; information only. A phone's ultra-wide photo
  (118-123 degrees, barrel-distorted) is rendered rectilinear and 24 degrees wider for the alignment search, so a
  crown a few metres from the camera near the frame's edge is stretched 4-13 times into a smear (TU/e
  map_1927560948214900: two autumn stand-in maples 3 and 9 m to the right, rendered 149 degrees wide).

``BLOCKING`` flags take a view out of pick pages (tools/realism_pick.py) and are listed by ``realism_score.py
defects``; ``wide_fov`` is reported but blocks nothing.
"""
import csv
from pathlib import Path

import numpy as np

DARK_LUMA = 28              # near-black, 0-255 luma
DARK_SHARE = 0.55           # of the lower DARK_ROWS of the frame
DARK_ROWS = 0.35            # the bottom share of the frame that is the ground in front of the camera
LIT_RATIO = 4.0             # ... while the top of the frame is this many times brighter on average
LIT_MIN = 60.0              # ... and lit (mean luma of the top 40 %): a night view is dark everywhere
FLAT_SHARE = 0.80           # one colour bin covers this share of the frame
INSIDE_SHARE = 0.85         # one semantic class covers this share of the labels and the picture is plain ...
INSIDE_STD = 15.0           # ... (luma standard deviation; a close facade photo is a real view: Lyon com_40521201)
INSIDE_ALL = 0.97           # ... or it covers this share, plain or not
OVERHEAD_MIN_M = 3.0        # a surface closer than this above the camera: it stands inside a mesh
WIDE_FOV_DEG = 130.0
MAX_LABELS = 40             # CARLA 1.0 has fewer semantic classes than this; more distinct values: not labels
# CARLA semantic tags a camera may legitimately be filled with (looking down a road, at a hedge, at the sky)
OPEN_TAGS = {0, 1, 2, 6, 9, 10, 11, 24, 25}
BLOCKING = ("dark_ground", "flat", "inside", "sem_invalid", "under_surface")


def luma(rgb):
    a = np.asarray(rgb, dtype=np.float32)
    return 0.299 * a[..., 0] + 0.587 * a[..., 1] + 0.114 * a[..., 2]


def image_stats(rgb, sem=None):
    """The numbers the flags are made from (dict of floats)."""
    rgb = np.asarray(rgb)
    y = luma(rgb[..., :3])
    h = y.shape[0]
    low, top = y[int(h * (1 - DARK_ROWS)):], y[: int(h * 0.4)]
    q = (rgb[..., :3].astype(np.int32) // 32).reshape(-1, 3)        # 8 levels per channel
    _, counts = np.unique(q[:, 0] * 64 + q[:, 1] * 8 + q[:, 2], return_counts=True)
    out = {"dark_low": float((low < DARK_LUMA).mean()), "luma_low": float(low.mean()), "luma_top": float(top.mean()),
           "flat_share": float(counts.max() / q.shape[0]), "luma_std": float(y.std())}
    if sem is not None:
        s = np.asarray(sem)
        if s.ndim == 3:
            s = s[..., 0]
        vals, cnt = np.unique(s, return_counts=True)
        out["sem_values"] = int(len(vals))
        out["sem_max"] = int(vals.max())
        k = int(np.argmax(cnt))
        out["sem_top"] = int(vals[k])
        out["sem_top_share"] = float(cnt[k] / s.size)
    return out


def flags_of(stats, row=None):
    """Flags (list of str) of one view from image_stats() and its renders.csv row (dict, may be None)."""
    f = []
    if (stats["dark_low"] > DARK_SHARE and stats["luma_top"] > LIT_MIN
            and stats["luma_top"] > LIT_RATIO * max(stats["luma_low"], 1.0)):
        f.append("dark_ground")
    if stats["flat_share"] > FLAT_SHARE:
        f.append("flat")
    sem_ok = "sem_values" in stats and stats["sem_values"] <= MAX_LABELS and stats["sem_max"] < 64
    if "sem_values" in stats and not sem_ok:
        f.append("sem_invalid")
    if (sem_ok and stats["sem_top"] not in OPEN_TAGS
            and (stats["sem_top_share"] > INSIDE_ALL or (stats["sem_top_share"] > INSIDE_SHARE
                                                        and stats["luma_std"] < INSIDE_STD))):
        f.append("inside")
    row = row or {}
    try:
        oh = float(row.get("overhead_m"))
    except (TypeError, ValueError):
        oh = None
    if oh is not None and oh < OVERHEAD_MIN_M:
        f.append("under_surface")
    try:
        if float(row.get("wide_hfov")) > WIDE_FOV_DEG:
            f.append("wide_fov")
    except (TypeError, ValueError):
        pass
    return f


def blocking(flags):
    return [x for x in flags if x in BLOCKING]


def _rows(path):
    p = Path(path)
    if not p.exists():
        return {}
    with p.open(newline="") as fh:
        return {r["id"]: r for r in csv.DictReader(fh)}


def place_defects(out, write=True):
    """{view id: (flags, stats)} for the street renders of one round's place folder; written to <out>/defects.csv
    (id, flags as "a;b", the stats) when write."""
    from PIL import Image
    out = Path(out)
    rows = _rows(out / "renders.csv")
    res = {}
    for p in sorted((out / "renders").glob("*.png")):
        if p.stem.endswith("_sem"):
            continue
        sp = p.with_name(p.stem + "_sem.png")
        rgb = np.asarray(Image.open(p).convert("RGB"))
        sem = np.asarray(Image.open(sp)) if sp.exists() else None
        st = image_stats(rgb, sem)
        res[p.stem] = (flags_of(st, rows.get(p.stem)), st)
    if write and res:
        keys = ["dark_low", "luma_low", "luma_top", "flat_share", "luma_std", "sem_values", "sem_max", "sem_top",
                "sem_top_share"]
        with (out / "defects.csv").open("w", newline="") as fh:
            w = csv.writer(fh)
            w.writerow(["id", "flags", "overhead_m", "wide_hfov"] + keys)
            for vid, (fl, st) in res.items():
                r = rows.get(vid) or {}
                w.writerow([vid, ";".join(fl), r.get("overhead_m", ""), r.get("wide_hfov", "")]
                           + [("%.3f" % st[k]) if isinstance(st.get(k), float) else st.get(k, "") for k in keys])
    return res


def read_defects(out):
    """{view id: [flags]} from <out>/defects.csv; computed (and written) when the file is missing but renders are
    there; {} without renders."""
    out = Path(out)
    rows = _rows(out / "defects.csv")
    if rows:
        return {i: [x for x in (r.get("flags") or "").split(";") if x] for i, r in rows.items()}
    if not (out / "renders").is_dir():
        return {}
    try:
        return {i: fl for i, (fl, _) in place_defects(out).items()}
    except OSError:
        return {i: fl for i, (fl, _) in place_defects(out, write=False).items()}
