"""A second realism measure that shares nothing with the spot score: image embeddings of another model family.

The spot score (coupledcarla/streetphotos.py) and its realism index rest on two models: SegFormer-B2 (Cityscapes
labels: coarse IoU, boundary F, and the alignment search that picks each view's turn) and DINOv2-base (patch
similarity); the object score adds OWLv2, whose image tower is a CLIP ViT. Tuning against one score can fit that
score's blind spots instead of the street. This measure uses SigLIP 2 (Google; sigmoid image-text training on WebLI,
Apache 2.0), not trained on Cityscapes, not self-distilled like DINOv2 and not a CLIP: a change that only pleases the
first models should not move it, a change that makes the renders look like the photos should.

It looks at the render cut at the view's stated pose (no alignment: the turn the spot score picks comes from the
SegFormer labels) and the photo as compared (lens-corrected, a panorama cut at the view's heading), both squashed to
the model's square input, and gives two numbers per place:

- pairwise: cosine similarity of photo and render embeddings, per view, put on a scale per place between a random
  render of the place (FLOOR: the photo against the renders of three other views) and a second photo of the same spot
  (CEILING: the photo against its held-out photo, coupledcarla.heldout). Index 0 = like a render of somewhere else in
  the place, 1 = like another photo of the spot. A/B: the mean change of the cosine over the same views, with a
  bootstrap interval, as realism_score.py compare does for the spot score.
- set level: the kernel inception distance (KID; Binkowski et al. 2018: unbiased squared MMD with the cubic
  polynomial kernel) between the place's renders and its photos in the same embedding space. KID rather than the
  Frechet distance: with 30-80 views per place and 768 dimensions the covariance FD needs is singular and FD is
  biased by the sample size; KID is unbiased at any n. Reference points: the photos against their held-out photos
  (the same spots, another ride: the ceiling) and against the photos of the other places (the floor).

Pure numpy apart from Embedder (torch + transformers; CPU is fine: about 0.1 s an image).
"""
import json
import random
from pathlib import Path

import numpy as np

MODEL = "google/siglip2-base-patch16-256"
FLOOR_PER_VIEW = 3      # random other renders per photo for the floor
MIN_CEILING = 8         # views with a held-out photo a place needs for its own ceiling (else all places pooled)


class Embedder:
    """L2-normalised image embeddings (pooled output of the vision tower), batched; on the CPU unless told."""

    def __init__(self, model=MODEL, device=None, batch=16):
        import torch
        from transformers import AutoImageProcessor, AutoModel
        self.torch = torch
        self.device = device or ("cuda" if torch.cuda.is_available() else "cpu")
        self.proc = AutoImageProcessor.from_pretrained(model)
        full = AutoModel.from_pretrained(model)
        self.model = getattr(full, "vision_model", full).to(self.device).eval()
        self.name, self.batch = model, batch

    def __call__(self, images):
        out = []
        for k in range(0, len(images), self.batch):
            chunk = [np.array(im)[..., :3] for im in images[k:k + self.batch]]     # writable copies
            inp = self.proc(images=chunk, return_tensors="pt")
            inp = {kk: vv.to(self.device) for kk, vv in inp.items()}
            with self.torch.no_grad():
                res = self.model(**inp)
            e = res.pooler_output if getattr(res, "pooler_output", None) is not None else res.last_hidden_state.mean(1)
            out.append(e.float().cpu().numpy())
        e = np.concatenate(out) if out else np.zeros((0, 1), np.float32)
        return e / np.maximum(np.linalg.norm(e, axis=1, keepdims=True), 1e-12)


def save(path, ids, emb, model):
    np.savez_compressed(path, ids=np.array(ids), emb=emb.astype(np.float32), model=np.array(model))


def load(path, model=None):
    """{id: embedding} of an embed file (empty when missing or made with another model)."""
    p = Path(path)
    if not p.exists():
        return {}
    d = np.load(p, allow_pickle=False)
    if model is not None and str(d["model"]) != model:
        return {}
    return {str(i): e for i, e in zip(d["ids"], d["emb"])}


# ---------------------------------------------------------------- pairwise

def cosines(photos, renders):
    """{id: cosine} over the ids both have."""
    return {i: float(np.dot(photos[i], renders[i])) for i in sorted(set(photos) & set(renders))}


def floor_cosines(photos, renders, per=FLOOR_PER_VIEW, seed=1):
    """{id: mean cosine of the photo against `per` renders of other views of the place} (seeded: fixed partners)."""
    ids = sorted(set(photos) & set(renders))
    rng = random.Random(seed)
    out = {}
    for i in ids:
        others = [j for j in ids if j != i]
        if not others:
            continue
        js = rng.sample(others, min(per, len(others)))
        out[i] = float(np.mean([np.dot(photos[i], renders[j]) for j in js]))
    return out


def scale_index(value, floor, ceiling):
    """(value - floor) / (ceiling - floor), or None when the scale is empty."""
    if value is None or floor is None or ceiling is None or ceiling - floor <= 1e-9:
        return None
    return (value - floor) / (ceiling - floor)


# ---------------------------------------------------------------- set level

def _poly(x, y):
    return (x @ y.T / x.shape[1] + 1.0) ** 3


def _mmd2(kxx, kyy, kxy):
    m, n = kxx.shape[0], kyy.shape[0]
    if m < 2 or n < 2:
        return float("nan")
    sx = (kxx.sum() - np.trace(kxx)) / (m * (m - 1))
    sy = (kyy.sum() - np.trace(kyy)) / (n * (n - 1))
    return float(sx + sy - 2.0 * kxy.mean())


def kid(x, y):
    """Unbiased squared MMD with the cubic polynomial kernel (KID) between two sets of embeddings (rows)."""
    x, y = np.asarray(x, np.float64), np.asarray(y, np.float64)
    return _mmd2(_poly(x, x), _poly(y, y), _poly(x, y))


def kid_change(a, b, photos, n=2000, seed=0):
    """KID(B, photos) - KID(A, photos) on paired rows (row k of a, b and photos: the same view), with a 95 %
    bootstrap interval over the views (resampled together). Negative: B nearer the photos."""
    a, b, p = (np.asarray(z, np.float64) for z in (a, b, photos))
    ka, kb, kp = _poly(a, a), _poly(b, b), _poly(p, p)
    kap, kbp = _poly(a, p), _poly(b, p)

    def at(idx):
        # a view drawn twice would pair with itself in the "different elements" sums: keep each once
        idx = np.unique(idx)
        s = np.ix_(idx, idx)
        return _mmd2(kb[s], kp[s], kbp[s]) - _mmd2(ka[s], kp[s], kap[s])
    full = at(np.arange(len(a)))
    rng = np.random.default_rng(seed)
    boots = sorted(at(rng.integers(0, len(a), len(a))) for _ in range(n))
    return full, boots[int(0.025 * n)], boots[int(0.975 * n) - 1]


def summary(photos, renders, held=None, others=None, ceiling=None):
    """A place's numbers: mean cosine, its floor and ceiling and index, KID of renders against photos and its
    reference points. photos / renders / held: {id: embedding} (held: the held-out photo of view id, keyed by the
    view). others: embeddings of the other places' photos (KID floor). ceiling: a pooled pairwise ceiling to use
    when this place has fewer than MIN_CEILING held-out photos."""
    cos = cosines(photos, renders)
    flo = floor_cosines(photos, renders)
    out = {"n": len(cos), "cos_mean": _mean(cos.values()), "floor": _mean(flo.values())}
    ceil_cos = cosines(photos, held) if held else {}
    out["ceiling_n"] = len(ceil_cos)
    out["ceiling_own"] = _mean(ceil_cos.values())
    out["ceiling"] = out["ceiling_own"] if len(ceil_cos) >= MIN_CEILING else ceiling
    out["ceiling_from"] = "own" if len(ceil_cos) >= MIN_CEILING else ("pooled" if ceiling is not None else None)
    out["index"] = scale_index(out["cos_mean"], out["floor"], out["ceiling"])
    ids = sorted(set(photos) & set(renders))
    if len(ids) >= 4:
        out["kid"] = kid([renders[i] for i in ids], [photos[i] for i in ids])
        hs = sorted(set(ids) & set(held or {}))
        if len(hs) >= 4:
            out["kid_ceiling"] = kid([held[i] for i in hs], [photos[i] for i in hs])
            out["kid_same_views"] = kid([renders[i] for i in hs], [photos[i] for i in hs])
            out["kid_ceiling_n"] = len(hs)
        if others is not None and len(others) >= 4:
            out["kid_floor"] = kid(np.asarray(others), [photos[i] for i in ids])
            if "kid_ceiling" in out:
                out["kid_index"] = scale_index(-out["kid"], -out["kid_floor"], -out["kid_ceiling"])
    return out


def _mean(xs):
    xs = [x for x in xs if x is not None]
    return float(np.mean(xs)) if xs else None


def write_json(path, data):
    Path(path).write_text(json.dumps(data, indent=1, default=float))
