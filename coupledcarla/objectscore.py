"""Street objects in a render against its photo: how many people, cyclists, bicycles, cars, trees, poles, traffic
lights, signs and pieces of street furniture each shows, and how close the render's counts are to the photo's.

The realism index (tools/realism_check.py, realism_score.py) compares layouts (coarse classes: ground, building,
vegetation, sky), DINOv2 features and boundaries; it leaves people and two-wheelers out of both images, and a tree,
a lamp post or a parked car is a few per cent of the pixels at most. Round 73 added street trees and poles (Shibuya),
parked cars and people, and the index moved by less than 0.005 either way. This score looks at the objects only.

Per view (the aligned photo | render pair that realism_check compare writes to spots/<id>.jpg):
- counts: an open-vocabulary detector (OWLv2, google/owlv2-base-patch16-ensemble) with a few text prompts per class
  (CLASSES), its boxes kept above a per-class score and merged per class (non-maximum suppression);
- areas: the scorer's Cityscapes segmentation (SegFormer) on the same two images, the share of each class's pixels
  (AREA_IDS; trees as vegetation, furniture has no Cityscapes class).

The distance of a pair of count vectors is the mean over the classes of |log((a + 1) / (b + 1))|, each term capped
at CAP (a render with 40 people where the photo has none costs no more than one with 12): 0 when the counts match,
log 2 = 0.69 for "one against none" or "twice as many". The reference is the same distance between random photos of
the same place (each photo against RANDOM_PER_VIEW others, fixed seed): the object index is
1 - mean distance (render, photo) / mean distance (photo, random photo of the place): 0 = the render's objects are as
far from its photo as a random photo of the place is, 1 = the same counts as its photo, below 0 = further off than a
random photo. The signed log ratio per class says which way a class is off (more cyclists, fewer trees, ...).

People, cyclists and moving cars are wherever they happen to be at the moment of the photo, so a view's own counts
say little about them; the place's do. density() compares the counts over all the views: per class the mean log
ratio (the bias), and the density index 1 - sum |bias| / the bias of renders with none of the objects (0 = as far
off as a world without them, 1 = the photos' density). compare() gives both for an A/B on the same views.

Nothing here imports torch or transformers at module level: the counting needs them (and a GPU, or patience), the
arithmetic does not (tests, CI).
"""
import json
import math
import random

import numpy as np

DETECTOR = "google/owlv2-base-patch16-ensemble"
# class: (text prompts, minimum score). The scores are OWLv2's (sigmoid of the query logit); the minimums were set
# by eye on photos and renders of the pilot's places (round 73): a person or a car in the middle distance passes,
# a facade window or a hedge does not pass as one.
CLASSES = {
    "person": (["a person", "a pedestrian"], 0.30),
    "cyclist": (["a cyclist", "a person riding a bicycle", "a person riding a motorcycle"], 0.30),
    "bicycle": (["a parked bicycle", "a bicycle", "a motorcycle", "a scooter"], 0.30),
    "car": (["a car", "a van", "a truck", "a bus"], 0.30),
    "tree": (["a tree", "a tree trunk"], 0.25),
    "pole": (["a street lamp", "a utility pole", "a lamp post"], 0.25),
    "traffic_light": (["a traffic light"], 0.30),
    "sign": (["a traffic sign", "a road sign"], 0.30),
    "furniture": (["a bench", "a bollard", "a trash can", "a vending machine", "a bicycle rack", "a planter"], 0.30),
}
NAMES = list(CLASSES)
# Cityscapes train ids (coupledcarla.realism.CITYSCAPES) per class for the area shares
AREA_IDS = {"person": (11,), "cyclist": (12,), "bicycle": (17, 18), "car": (13, 14, 15), "tree": (8,), "pole": (5,),
            "traffic_light": (6,), "sign": (7,)}


def prompts_id(classes=None):
    """A short hash of the classes and their prompts: the photo cache holds raw detections per prompt set (the
    minimum scores are applied when counting, so changing one needs no new detection)."""
    import hashlib
    pr = {c: list(p) for c, (p, _) in (classes or CLASSES).items()}
    return hashlib.sha1(json.dumps(pr, sort_keys=True).encode()).hexdigest()[:8]


CAP = math.log(11.0)        # one class's term at most: 10 against 0
RANDOM_PER_VIEW = 3
NMS_IOU = 0.5
HOOD_WIDTH = 0.4            # a car box this wide touching the bottom edge: the photo's own bonnet, not counted


# ---------------------------------------------------------------- arithmetic (no model)

def _num(x):
    try:
        v = float(x)
    except (TypeError, ValueError):
        return None
    return None if math.isnan(v) else v


def term(a, b, cap=CAP):
    """One class's distance: |log((a + 1) / (b + 1))|, capped."""
    return min(cap, abs(math.log((a + 1.0) / (b + 1.0))))


def log_ratio(a, b):
    """Signed: > 0 when a has more of the class than b."""
    return math.log((a + 1.0) / (b + 1.0))


def distance(a, b, names=None, cap=CAP):
    """Mean over the classes of term(a[c], b[c]); a, b: {class: count}. Classes missing in either are left out."""
    names = names or NAMES
    ts = [term(a[c], b[c], cap) for c in names if _num(a.get(c)) is not None and _num(b.get(c)) is not None]
    return sum(ts) / len(ts) if ts else None


def counts_of(row, side):
    """{class: count} of one side ("render" / "photo") of an objects.csv row."""
    out = {}
    for c in NAMES:
        v = _num(row.get(f"{side}_n_{c}"))
        if v is not None:
            out[c] = v
    return out


def random_pairs(photos, per=RANDOM_PER_VIEW, seed=1):
    """photos: [(id, counts)] of one place; each against `per` others drawn at random (fixed seed).
    Returns [(id, other id)]."""
    rng = random.Random(seed)
    out = []
    for k, (vid, _) in enumerate(photos):
        others = [i for i in range(len(photos)) if i != k]
        for j in rng.sample(others, min(per, len(others))):
            out.append((vid, photos[j][0]))
    return out


def random_reference(photo_counts, per=RANDOM_PER_VIEW, seed=1, names=None):
    """{"n", "distance" (mean), "per_class": {class: mean term}} over random pairs of the place's photos.
    photo_counts: {id: {class: count}}."""
    names = names or NAMES
    items = sorted(photo_counts.items())
    pairs = random_pairs(items, per, seed)
    ds, per_c = [], {c: [] for c in names}
    for a, b in pairs:
        ca, cb = photo_counts[a], photo_counts[b]
        d = distance(ca, cb, names)
        if d is not None:
            ds.append(d)
        for c in names:
            if c in ca and c in cb:
                per_c[c].append(term(ca[c], cb[c]))
    return {"n": len(ds), "distance": float(np.mean(ds)) if ds else None,
            "per_class": {c: float(np.mean(v)) for c, v in per_c.items() if v}}


def boot(d, n=4000, seed=0):
    """Mean of d with its 95 % bootstrap interval (fixed seed)."""
    d = [x for x in d if x is not None]
    if not d:
        return None, None, None
    rng = np.random.default_rng(seed)
    arr = np.asarray(d, float)
    means = np.sort(arr[rng.integers(0, len(arr), (n, len(arr)))].mean(1))
    return float(arr.mean()), float(means[int(0.025 * n)]), float(means[int(0.975 * n) - 1])


def view_rows_ok(rows, excluded=()):
    """The rows with both sides counted, minus the excluded views."""
    ex = set(excluded)
    return [r for r in rows if r["id"] not in ex and counts_of(r, "render") and counts_of(r, "photo")]


def _logs(rows, side, names):
    """(views, classes) array of log(1 + count); NaN where a count is missing."""
    return np.array([[math.log1p(_num(r.get(f"{side}_n_{c}"))) if _num(r.get(f"{side}_n_{c}")) is not None
                      else np.nan for c in names] for r in rows], float).reshape(len(rows), len(names))


def density(render_rows, photo_rows=None, names=None, n=4000, seed=0):
    """How many of each class a place's renders show against its photos, over all the views, not view by view
    (people, cyclists and moving cars are where they happen to be at the moment of the photo: a view's own counts
    say little, the place's do). Per class the bias b = mean over the views of log((1 + render) / (1 + photo))
    (> 0: too many) and none = mean log(1 + photo), what the bias would be with none of the class in the renders.
    The gap is the mean over the classes of |b|, the density index 1 - sum |b| / sum none: 0 = as far off as a
    world without these objects, 1 = the photos' density, < 0 = further off (e.g. too many cyclists). With a 95 %
    bootstrap interval over the views. photo_rows: the photo side if not render_rows' own (same order)."""
    names = names or NAMES
    photo_rows = photo_rows if photo_rows is not None else render_rows
    if not render_rows:
        return {"n": 0}
    d = _logs(render_rows, "render", names) - _logs(photo_rows, "photo", names)
    none = _logs(photo_rows, "photo", names)
    ok = ~np.isnan(d).any(0)
    d, none, cls = d[:, ok], none[:, ok], [c for c, k in zip(names, ok) if k]
    if not cls:
        return {"n": 0}
    rng = np.random.default_rng(seed)
    idx = rng.integers(0, len(d), (n, len(d)))
    bb = d[idx].mean(1)                                     # (n, classes)
    gaps = np.sort(np.abs(bb).mean(1))
    nn = none[idx].mean(1).sum(1)
    di = np.sort(1.0 - np.abs(bb).sum(1) / np.where(nn > 0, nn, np.nan))
    b, nb = d.mean(0), none.mean(0)
    out = {"n": len(d), "gap": float(np.abs(b).mean()), "gap_ci95": [float(gaps[int(0.025 * n)]),
                                                                    float(gaps[int(0.975 * n) - 1])],
           "per_class": {}}
    if nb.sum() > 0:
        out["index"] = float(1.0 - np.abs(b).sum() / nb.sum())
        di = di[~np.isnan(di)]
        if len(di):
            out["index_ci95"] = [float(di[int(0.025 * len(di))]), float(di[int(0.975 * len(di)) - 1])]
    for k, c in enumerate(cls):
        s = np.sort(bb[:, k])
        out["per_class"][c] = {"bias": float(b[k]), "bias_ci95": [float(s[int(0.025 * n)]), float(s[int(0.975 * n) - 1])],
                               "none": float(nb[k])}
    return out


def density_change(a_rows, b_rows, names=None, n=4000, seed=0):
    """A/B of density on the same views (paired bootstrap): the change of the gap (B - A; < 0: B's densities are
    closer to the photos') and of the index, and per class the change of |bias| with its interval."""
    names = names or NAMES
    da = _logs(a_rows, "render", names) - _logs(a_rows, "photo", names)
    db = _logs(b_rows, "render", names) - _logs(b_rows, "photo", names)
    none = _logs(a_rows, "photo", names)
    ok = ~(np.isnan(da).any(0) | np.isnan(db).any(0))
    da, db, none, cls = da[:, ok], db[:, ok], none[:, ok], [c for c, k in zip(names, ok) if k]
    if not len(da) or not cls:
        return {"n": 0}
    rng = np.random.default_rng(seed)
    idx = rng.integers(0, len(da), (n, len(da)))
    ba, bb = np.abs(da[idx].mean(1)), np.abs(db[idx].mean(1))             # (n, classes)
    ch = np.sort((bb - ba).mean(1))
    nn = none[idx].mean(1).sum(1)
    ich = np.sort(-(bb - ba).sum(1) / np.where(nn > 0, nn, np.nan))
    ich = ich[~np.isnan(ich)]
    ga, gb = np.abs(da.mean(0)), np.abs(db.mean(0))
    out = {"n": len(da), "gap_change": float((gb - ga).mean()),
           "gap_change_ci95": [float(ch[int(0.025 * n)]), float(ch[int(0.975 * n) - 1])], "per_class": {}}
    if none.mean(0).sum() > 0:
        out["index_change"] = float(-(gb - ga).sum() / none.mean(0).sum())
        if len(ich):
            out["index_change_ci95"] = [float(ich[int(0.025 * len(ich))]), float(ich[int(0.975 * len(ich)) - 1])]
    for k, c in enumerate(cls):
        s = np.sort(bb[:, k] - ba[:, k])
        out["per_class"][c] = {"bias_a": float(da[:, k].mean()), "bias_b": float(db[:, k].mean()),
                               "abs_change": float(gb[k] - ga[k]),
                               "abs_change_ci95": [float(s[int(0.025 * n)]), float(s[int(0.975 * n) - 1])]}
    return out


def summarise(rows, excluded=(), names=None):
    """A place's object score over its views: mean distance (render, photo) with its 95 % bootstrap interval, the
    random-photo reference, the object index (1 - render / random), and per class the mean counts on both sides,
    the mean signed log ratio (render vs photo), the mean term and the mean area shares."""
    names = names or NAMES
    rows = view_rows_ok(rows, excluded)
    if not rows:
        return {"n": 0}
    photo = {r["id"]: counts_of(r, "photo") for r in rows}
    ref = random_reference(photo, names=names)
    d = [distance(counts_of(r, "render"), counts_of(r, "photo"), names) for r in rows]
    m, lo, hi = boot(d)
    out = {"n": len(rows), "distance": m, "ci95": [lo, hi], "random": ref}
    rd = ref.get("distance")
    if rd and m is not None:
        out["index"] = 1.0 - m / rd
        out["index_ci95"] = [1.0 - hi / rd, 1.0 - lo / rd]
    pc = {}
    for c in names:
        rr = [(_num(r.get(f"render_n_{c}")), _num(r.get(f"photo_n_{c}"))) for r in rows]
        rr = [(a, b) for a, b in rr if a is not None and b is not None]
        if not rr:
            continue
        e = {"render": float(np.mean([a for a, _ in rr])), "photo": float(np.mean([b for _, b in rr])),
             "log_ratio": float(np.mean([log_ratio(a, b) for a, b in rr])),
             "term": float(np.mean([term(a, b) for a, b in rr])),
             "views_render": sum(1 for a, _ in rr if a > 0), "views_photo": sum(1 for _, b in rr if b > 0)}
        if c in ref["per_class"]:
            e["term_random"] = ref["per_class"][c]
        ar = [_num(r.get(f"render_area_{c}")) for r in rows]
        ap = [_num(r.get(f"photo_area_{c}")) for r in rows]
        if any(x is not None for x in ar) and any(x is not None for x in ap):
            e["area_render"] = float(np.mean([x for x in ar if x is not None]))
            e["area_photo"] = float(np.mean([x for x in ap if x is not None]))
        pc[c] = e
    out["per_class"] = pc
    out["density"] = density(rows, names=names)
    return out


def compare(a_rows, b_rows, excluded=(), names=None):
    """A/B on the views both rounds counted: the change of the distance (B - A; < 0: B's objects are closer to the
    photos) with its 95 % bootstrap interval, the same in object-index points (over A's random reference), and per
    class the mean change of the render's count and of the class's term."""
    names = names or NAMES
    a = {r["id"]: r for r in view_rows_ok(a_rows, excluded)}
    b = {r["id"]: r for r in view_rows_ok(b_rows, excluded)}
    ids = sorted(set(a) & set(b))
    if not ids:
        return {"n": 0}
    d = [distance(counts_of(b[i], "render"), counts_of(b[i], "photo"), names)
         - distance(counts_of(a[i], "render"), counts_of(a[i], "photo"), names) for i in ids]
    m, lo, hi = boot(d)
    ref = random_reference({i: counts_of(a[i], "photo") for i in ids}, names=names)
    out = {"n": len(ids), "change": m, "ci95": [lo, hi], "random": ref.get("distance")}
    if ref.get("distance"):
        rd = ref["distance"]
        out["index_points"] = {"mean": -m / rd, "ci95": [-hi / rd, -lo / rd]}
    pc = {}
    for c in names:
        xs = [(_num(a[i].get(f"render_n_{c}")), _num(b[i].get(f"render_n_{c}")), _num(a[i].get(f"photo_n_{c}")),
               _num(b[i].get(f"photo_n_{c}"))) for i in ids]
        xs = [x for x in xs if None not in x]
        if not xs:
            continue
        dc = [term(rb, pb) - term(ra, pa) for ra, rb, pa, pb in xs]
        cm, clo, chi = boot(dc)
        pc[c] = {"render_a": float(np.mean([x[0] for x in xs])), "render_b": float(np.mean([x[1] for x in xs])),
                 "photo": float(np.mean([x[2] for x in xs])), "term_change": cm, "term_ci95": [clo, chi]}
    out["per_class"] = pc
    out["density"] = density_change([a[i] for i in ids], [b[i] for i in ids], names)
    moved = sorted(zip(d, ids))
    out["biggest_gains"] = [[i, round(x, 3)] for x, i in moved[:5]]
    out["biggest_drops"] = [[i, round(x, 3)] for x, i in moved[::-1][:5]]
    return out


# ---------------------------------------------------------------- detection and areas (models)

def nms(boxes, scores, iou=NMS_IOU):
    """Greedy non-maximum suppression; boxes (n, 4) x0 y0 x1 y1. Returns the kept indices, best first."""
    boxes = np.asarray(boxes, float).reshape(-1, 4)
    order = list(np.argsort(-np.asarray(scores, float)))
    keep = []
    area = (boxes[:, 2] - boxes[:, 0]).clip(0) * (boxes[:, 3] - boxes[:, 1]).clip(0)
    while order:
        k = order.pop(0)
        keep.append(int(k))
        rest = []
        for j in order:
            x0, y0 = max(boxes[k, 0], boxes[j, 0]), max(boxes[k, 1], boxes[j, 1])
            x1, y1 = min(boxes[k, 2], boxes[j, 2]), min(boxes[k, 3], boxes[j, 3])
            inter = max(0.0, x1 - x0) * max(0.0, y1 - y0)
            u = area[k] + area[j] - inter
            if u <= 0 or inter / u <= iou:
                rest.append(j)
        order = rest
    return keep


def keep_boxes(dets, w, h, classes=None):
    """Detections [(class, score, box)] -> the kept ones: above the class's minimum score, merged per class (NMS),
    minus a car box touching the bottom edge over HOOD_WIDTH of the width (the photo's own bonnet)."""
    classes = classes or CLASSES
    out = []
    for c, (_, thr) in classes.items():
        ds = [d for d in dets if d[0] == c and d[1] >= thr]
        if c == "car":
            ds = [d for d in ds if not (d[2][3] >= h - 2 and (d[2][2] - d[2][0]) >= HOOD_WIDTH * w)]
        if not ds:
            continue
        for k in nms([d[2] for d in ds], [d[1] for d in ds]):
            out.append(ds[k])
    return out


def count(dets, names=None):
    names = names or NAMES
    n = {c: 0 for c in names}
    for c, _, _ in dets:
        if c in n:
            n[c] += 1
    return n


def areas(labels, names=None):
    """Area shares of the classes in a Cityscapes train-id label map (classes with no Cityscapes id left out)."""
    names = names or NAMES
    tot = max(1, labels.size)
    return {c: float(np.isin(labels, AREA_IDS[c]).sum()) / tot for c in names if c in AREA_IDS}


class Detector:
    """OWLv2 with CLASSES' prompts: __call__(rgb) -> [(class, score, (x0, y0, x1, y1))] before keep_boxes.
    Loads the model on first use (transformers; downloads it from the Hugging Face hub once)."""

    def __init__(self, model=DETECTOR, device=None, classes=None):
        self.model_name, self.device, self.classes = model, device, classes or CLASSES
        self.model = None
        self.queries, self.qclass = [], []
        for c, (prompts, _) in self.classes.items():
            for p in prompts:
                self.queries.append(p)
                self.qclass.append(c)

    def _load(self):
        import torch
        from transformers import Owlv2ForObjectDetection, Owlv2Processor
        self.torch = torch
        self.device = self.device or ("cuda" if torch.cuda.is_available() else "cpu")
        self.proc = Owlv2Processor.from_pretrained(self.model_name)
        self.model = Owlv2ForObjectDetection.from_pretrained(self.model_name).to(self.device).eval()
        if self.device != "cpu":
            self.model = self.model.half()

    def __call__(self, rgb, floor=0.1):
        from PIL import Image
        if self.model is None:
            self._load()
        torch = self.torch
        h, w = rgb.shape[:2]
        inp = self.proc(text=[self.queries], images=Image.fromarray(rgb), return_tensors="pt")
        inp = {k: (v.to(self.device).half() if v.dtype == torch.float32 and self.device != "cpu"
                   else v.to(self.device)) for k, v in inp.items()}
        with torch.no_grad():
            o = self.model(**inp)
        logits = o.logits[0].float().sigmoid().cpu().numpy()       # (boxes, queries)
        boxes = o.pred_boxes[0].float().cpu().numpy()               # cx cy w h, relative to the padded square
        side = max(w, h)                                            # OWLv2 pads the image to a square (bottom, right)
        q = logits.argmax(1)
        s = logits.max(1)
        out = []
        for k in np.nonzero(s >= floor)[0]:
            cx, cy, bw, bh = boxes[k] * side
            x0, y0, x1, y1 = max(0.0, cx - bw / 2), max(0.0, cy - bh / 2), min(w, cx + bw / 2), min(h, cy + bh / 2)
            if x1 - x0 < 2 or y1 - y0 < 2:
                continue
            out.append((self.qclass[q[k]], float(s[k]), (float(x0), float(y0), float(x1), float(y1))))
        return out
