"""Temporal clip QA from the frames themselves: what jumps, pops or flickers on screen between frames.

clipcheck.py judges a clip from its trial's logs (bodies, motion, SUMO). What the logs do not hold is what the
renderer did between frames: a prop or a building's level of detail popping in, a texture streaming in sharp, a
shadow that shimmers, a lamp that flickers, an auto-exposure jump, a frame the server delivered twice. This module
reads a clip's frames (NNNNNN.jpg, numpy + Pillow only, no CARLA) and finds such moments by motion-compensated
prediction:

  Every frame is cut into blocks (BLOCK px at an analysis width of WIDTH px; 32 x 18 blocks for 16:9). For each
  block, a coarse-to-fine block search finds where it is in the frames 1 and 2 before and after (zero-mean mean
  absolute difference, so a change of brightness does not stop a match). A block that is found nowhere is usual
  only where something moves in front of something else; where the motion around it is smooth (no occlusion edge),
  a block that cannot be found before frame k but is found from k on is something that appeared at k.

Checks (each with its frame numbers, the trial time and the place in the picture):
  pop       a region not in the frames before k but found in the frames from k on (appears), or found before k and
            not from k on (vanishes), where the motion around it is smooth: an object, a level of detail, a texture
            streaming in, a teleporting car or walker (it vanishes in one place and appears in another). Blocks along
            the edge of the picture are left out (things enter and leave the frame there); a block counts only when
            its neighbours move alike on the side it is found on (POP_EDGE_PX: uncovering the background behind a
            moving car is no pop) and when it is otherwise calm (POP_QUIET: a tree trunk or lamp post passing in
            front of a facade, a crowd keep changing). An object appearing over the background is also the
            background vanishing: both at one place and frame are one pop, "appears or vanishes".
  flicker   a region of frame k whose brightness differs from k-1 and from k+1 the same way while k-1 and k+1 agree
            (a one-frame spike: a shadow cascade or a lamp switching for one frame), where the motion around it is
            smooth and the block otherwise calm; spikes of alternating sign frame after frame in one place (SHIMMER_N
            sign changes within SHIMMER_S) are a shimmer. Texture-only spikes (the block's
            pattern differs from both neighbours, its brightness does not) are counted in the metrics but not
            reported: periodic facades, thin poles and near branches give them (twin_drones, twin_eindhoven).
  exposure  the whole picture's brightness changes in one frame (median over the matched blocks of the log ratio of
            their means) by more than EXPOSURE_JUMP while the frames around it change slowly: auto-exposure jumping
            instead of adapting.
  frozen    frames equal to the one before (render stall or a repeated frame) while the picture moves around them:
            on screen everything stops and then jumps. Blocking as make_videos' missing camera frames (over 1 % of
            the clip or three in a row); a pop in the frame after frozen frames is the freeze's, not blocking.

Every problem is reported; pops, flickers and frozen frames block above their scores (POP_BLOCK_SCORE,
FLICKER_BLOCK_SCORE, FROZEN_SHARE/RUN), shimmers and exposure jumps always.

Thresholds are calibrated on the CARLA 1.0 clips filmed on 2026-12-05 (twin_*, main59-main64; all looked at frame by
frame) and on pops, flicker, shimmer, exposure steps and frozen frames injected into 18 windows of them (a pasted
object moving with the background, a darker region, a brighter picture); see the constants. tests/test_clipframes.py
has synthetic clips of each case. Each problem carries `frame`, `t` (trial time), `box` (x0, y0, x1, y1 in the frame's pixels) and a score;
contact_sheets() writes before/at/after strips of each one.
Regions whose changes are intended (an eHMI light bar pulsing in an AV passenger's view) can be left out of the pop
and flicker checks: `ignore` boxes as fractions of the picture (ignore_mask); clips.yaml's frame_qa: ignore_regions
(tools/clip_check.py). Everything outside them, and exposure and frozen frames everywhere, are judged as before.
"""
import json
import warnings
from pathlib import Path

import numpy as np

WIDTH = 512             # analysis width (px); height follows the frames' aspect, a multiple of BLOCK
BLOCK = 16              # block size at the analysis width (40 px of a 1280 px frame)
LEVELS = 3              # coarse-to-fine levels (1/4, 1/2, 1 of the analysis size)
SEARCH0 = 6             # search radius at the coarsest level (px there): +-24 px at WIDTH = +-60 px at 1280
REFINE = 2              # refine radius at the finer levels
EDGE_BLOCKS = 1         # blocks this close to the picture's edge are not judged for pops
POP_EDGE_PX = 2.0       # a block whose neighbours' motion differs by more than this (px at WIDTH) is on an occlusion edge
POP_RES = 14.0          # grey levels: a block not found (zero-mean mean abs difference) ...
POP_KEEP_ABS = 6.0      # ... while found on the other side at under this many grey levels ...
POP_KEEP = 0.45         # ... plus this share of how far the first residual is over POP_RES
POP_QUIET = 8.0         # grey levels: the block's median residual in the frames around (not the 5 at the moment) is
#                         under this (a near tree trunk's edge or a crowd changes all the time: twin_salamanca frame 10)
QUIET_HALF = 8          # frames either side for that median
POP_MIN_BLOCKS = 2      # a pop covers at least this many touching blocks (or one block at POP_SINGLE)
POP_SINGLE = 30.0       # one block alone counts from this residual
POP_BLOCK_SCORE = 50.0  # summed residual over the region's blocks from this blocks the clip: on the 2026-12-05 takes
#                         the largest pop not after frozen frames was 44 (a lamp post passing a sign); an object of
#                         140 px in a 1080p frame scores 47-220, one of 80 px 28-72 (injected into those takes)
FLICKER_RES = 10.0      # grey levels: frame k differs from k-1 and k+1 by more than this ...
FLICKER_AGREE = 0.4     # ... while k-1 and k+1 agree at under this share of it
FLICKER_DMEAN = 4.0     # ... and the block's mean brightness moves this much (both ways the same sign)
FLICKER_MIN_BLOCKS = 2
FLICKER_BLOCK_SCORE = 30.0  # summed brightness step over the region's blocks from this blocks the clip (2026-12-05
#                         takes: at most 21, reflections on a car passing under a building; a region of 240 x 160 px
#                         10 % darker for one frame scores 49-128)
FLICKER_STANDOUT = 3.0  # the spike's brightness change is this many times the block's usual change around it
FLICKER_EDGE_PX = 3.0   # judged only where the motion around the block is smooth both ways (a pole or branches close
#                         to the camera move against the background behind them: not found either side, no flicker)
SHIMMER_N = 4           # sign changes of one-frame spikes frame after frame in one block within SHIMMER_S make a shimmer
SHIMMER_S = 1.0
EXPOSURE_JUMP = 0.035   # log brightness ratio of the whole picture in one frame (a 5-6 % step reads 0.04-0.05)
EXPOSURE_CALM = 0.02    # ... while the frames around it change less than this per frame (median)
FROZEN_DIFF = 0.25      # grey levels: mean abs difference to the frame before under this is a repeated frame ...
FROZEN_MOVING = 1.5     # ... when the frames around it differ by more than this
FROZEN_SHARE = 0.01     # repeated frames block beyond this share of the clip or ...
FROZEN_RUN = 3          # ... this many in a row (as make_videos.gap_verdict for camera frames that never came)


# -- frames -----------------------------------------------------------------------------------------------------------

def frame_paths(folder, n=None, pattern="{:06d}.jpg"):
    folder = Path(folder)
    if n is None:
        n = 0
        while (folder / pattern.format(n)).exists():
            n += 1
    return [folder / pattern.format(i) for i in range(n)]


def analysis_size(w, h, width=WIDTH, block=BLOCK):
    """(W, H) of the analysis picture: width WIDTH, height the frame's aspect rounded to a multiple of the block."""
    hh = max(block * 4, int(round(width * h / w / block)) * block)
    return width, hh


def load_gray(path, size):
    """A frame as float32 luma at size (W, H), area-averaged."""
    from PIL import Image
    with Image.open(path) as im:
        if im.format == "JPEG":
            im.draft("L", (size[0] * 2, size[1] * 2))      # decode at a reduced scale (fast), then resample
        g = im.convert("L").resize(size, Image.BOX)
    return np.asarray(g, dtype=np.float32)


def _down(a):
    h, w = a.shape[0] // 2 * 2, a.shape[1] // 2 * 2
    a = a[:h, :w]
    return 0.25 * (a[0::2, 0::2] + a[1::2, 0::2] + a[0::2, 1::2] + a[1::2, 1::2])


def pyramid(a, levels=LEVELS):
    out = [a]
    for _ in range(levels - 1):
        out.append(_down(out[-1]))
    return out          # fine .. coarse


# -- block matching ---------------------------------------------------------------------------------------------------

def _grid(shape, b):
    gy, gx = shape[0] // b, shape[1] // b
    ys, xs = np.meshgrid(np.arange(gy) * b, np.arange(gx) * b, indexing="ij")
    return ys.ravel(), xs.ravel(), (gy, gx)


def _gather(img, ys, xs, b):
    """Patches (..., b, b) of img at top-left corners ys, xs (any equal shapes), clipped at the borders."""
    o = np.arange(b)
    rows = np.clip(ys[..., None] + o, 0, img.shape[0] - 1)[..., :, None]
    cols = np.clip(xs[..., None] + o, 0, img.shape[1] - 1)[..., None, :]
    return img[rows, cols]


def _zmad(p, q):
    """Zero-mean mean absolute difference over the last two axes, and the signed difference of the means."""
    mp = p.mean(axis=(-1, -2), keepdims=True)
    mq = q.mean(axis=(-1, -2), keepdims=True)
    return np.abs((p - mp) - (q - mq)).mean(axis=(-1, -2)), (mp - mq)[..., 0, 0]


def _offsets(r):
    d = np.arange(-r, r + 1)
    oy, ox = np.meshgrid(d, d, indexing="ij")
    return np.stack([oy.ravel(), ox.ravel()], 1)


_OFF = {}


def _nbr_vectors(v, gshape):
    """Each block's 8 neighbours' vectors (N, 8, 2) (edges repeat the block's own) and their median (N, 2)."""
    gy, gx = gshape
    vv = np.pad(v.reshape(gy, gx, 2), ((1, 1), (1, 1), (0, 0)), mode="edge")
    nb = [vv[1 + dy:1 + dy + gy, 1 + dx:1 + dx + gx].reshape(-1, 2)
          for dy in (-1, 0, 1) for dx in (-1, 0, 1) if dy or dx]
    nb = np.stack(nb, 1)
    return nb, np.median(nb, axis=1)


def _search(a, b_img, ys, xs, blk, cand, win, prior=None, lam=0.0):
    """Best of the candidate vectors cand (N, C, 2) per block of a in b_img, judged on a window of win px centred on
    each block, plus lam grey levels per px of distance from prior (N, 2): (vectors (N, 2), residual (N,))."""
    pad = (win - blk) // 2
    pa = _gather(a, ys - pad, xs - pad, win)[:, None]                         # N, 1, w, w
    pb = _gather(b_img, ys[:, None] - pad + cand[..., 0], xs[:, None] - pad + cand[..., 1], win)
    res, _ = _zmad(pa, pb)
    if prior is not None and lam:
        res = res + lam * np.abs(cand - prior[:, None, :]).sum(axis=2)
    k = res.argmin(axis=1)
    i = np.arange(len(k))
    return cand[i, k], res[i, k]


LAMBDA = 0.25           # grey levels per px of a block's vector away from its neighbours' median (smooth motion)


def match(pa, pb, init=None, block=BLOCK, search0=SEARCH0, refine=REFINE):
    """Blocks of picture A (pyramid pa) found in picture B (pyramid pb), coarse to fine.

    Each level searches around the vector from the level above, its neighbours' vectors and their median (windows
    twice the block at the coarse levels, a small pull towards the neighbours' median: flat blocks follow their
    neighbours instead of matching noise). Returns vectors (N, 2) (dy, dx at the analysis size: block i of A is at
    its place + v in B), residual (N,) (zero-mean mean abs difference over the block, grey levels) and dmean (N,)
    (A's block mean minus the matched B mean)."""
    levels = len(pa)
    v = None
    for lev in range(levels - 1, -1, -1):
        blk = block >> lev
        ys, xs, gshape = _grid(pa[lev].shape, blk)
        win = blk if lev == 0 else 2 * blk
        if v is None:
            start = np.zeros((len(ys), 2), int) if init is None else \
                np.round(np.asarray(init) / (1 << lev)).astype(int)
            r = search0 if init is None else refine + 1
            off = _OFF.setdefault(r, _offsets(r))
            v, _ = _search(pa[lev], pb[lev], ys, xs, blk, start[:, None, :] + off[None], win)
        else:
            v = v * 2
        off = _OFF.setdefault(refine, _offsets(refine))      # refine around itself
        v, _ = _search(pa[lev], pb[lev], ys, xs, blk, v[:, None, :] + off[None], win)
        nb, med = _nbr_vectors(v, gshape)                     # then pull flat blocks to their neighbours
        one = _OFF.setdefault(1, _offsets(1))
        cand = np.concatenate([v[:, None, :] + one[None], nb, np.round(med).astype(int)[:, None, :]], axis=1)
        v, _ = _search(pa[lev], pb[lev], ys, xs, blk, cand, win, prior=med, lam=LAMBDA / (1 << lev))
    pa0 = _gather(pa[0], *_grid(pa[0].shape, block)[:2], block)
    ys, xs, _ = _grid(pa[0].shape, block)
    res, dm = _zmad(pa0, _gather(pb[0], ys + v[:, 0], xs + v[:, 1], block))
    return v, res, dm


def patch_at(img, v, block=BLOCK):
    ys, xs, _ = _grid(img.shape, block)
    return _gather(img, ys + v[:, 0], xs + v[:, 1], block)


# -- per-frame measures -----------------------------------------------------------------------------------------------

def edge_strength(v, gshape):
    """Per block, the largest difference (px) between its vector and its 8 neighbours' (occlusion edges)."""
    gy, gx = gshape
    vv = v.reshape(gy, gx, 2).astype(np.float32)
    pad = np.pad(vv, ((1, 1), (1, 1), (0, 0)), mode="edge")
    out = np.zeros((gy, gx), np.float32)
    for dy in (-1, 0, 1):
        for dx in (-1, 0, 1):
            if dy or dx:
                nb = pad[1 + dy:1 + dy + gy, 1 + dx:1 + dx + gx]
                out = np.maximum(out, np.abs(nb - vv).max(axis=2))
    return out.ravel()


def measure(paths, size=None, log=None, workers=1):
    """Per-frame block measures of a clip's frames (the expensive part; everything else works on its output).

    Returns a dict of arrays, frame k in row k (rows 0..1 and n-2..n-1 partly empty: no neighbours):
      res[d]  residual of frame k's blocks in frame k+d (d = -2, -1, 1, 2), dm[d] their mean differences,
      pn      residual between frame k-1 and k+1 at the places frame k's blocks were found in them,
      edge_p, edge_n  occlusion-edge strength of the k -> k-1 and k -> k+1 vectors,
      gain    median log ratio of frame k's matched block means over frame k-1's,
      diff    mean abs difference of frame k and k-1 (whole picture), mean  frame mean.
    workers > 1: frame ranges in that many processes (the same result)."""
    from PIL import Image
    paths = [str(p) for p in paths]
    n = len(paths)
    if size is None:
        with Image.open(paths[0]) as im:
            size = analysis_size(*im.size)
    size = tuple(size)
    workers = max(1, min(int(workers or 1), n // 20 or 1))
    if workers == 1:
        return _measure_rows(paths, size, 0, n, log)
    from concurrent.futures import ProcessPoolExecutor
    cuts = [round(i * n / workers) for i in range(workers + 1)]
    with ProcessPoolExecutor(workers) as ex:
        parts = list(ex.map(_measure_rows, [paths] * workers, [size] * workers, cuts[:-1], cuts[1:]))
    out = parts[0]
    for (k0, k1), part in zip(zip(cuts[1:-1], cuts[2:]), parts[1:]):
        for key in ("pn", "pn_dm", "edge_p", "edge_n", "gain", "diff", "mean"):
            out[key][k0:k1] = part[key][k0:k1]
        for d in (-2, -1, 1, 2):
            out["res"][d][k0:k1] = part["res"][d][k0:k1]
            out["dm"][d][k0:k1] = part["dm"][d][k0:k1]
    return out


def _measure_rows(paths, size, k0, k1, log=None):
    """measure() for the rows k0..k1-1 (the other rows stay NaN)."""
    n = len(paths)
    pyr = {}

    def get(k):
        if k not in pyr:
            pyr[k] = pyramid(load_gray(paths[k], size))
        return pyr[k]
    _, _, gshape = _grid((size[1], size[0]), BLOCK)
    nb = gshape[0] * gshape[1]
    nan = lambda: np.full((n, nb), np.nan, np.float32)      # noqa: E731
    out = {"size": size, "grid": gshape, "n": n, "res": {d: nan() for d in (-2, -1, 1, 2)},
           "dm": {d: nan() for d in (-2, -1, 1, 2)}, "pn": nan(), "pn_dm": nan(), "edge_p": nan(),
           "edge_n": nan(),
           "gain": np.full(n, np.nan, np.float32), "diff": np.full(n, np.nan, np.float32),
           "mean": np.full(n, np.nan, np.float32)}
    for k in range(k0, k1):
        for old in [j for j in pyr if j < k - 2]:
            del pyr[old]
        a = get(k)
        out["mean"][k] = float(a[0].mean())
        if k >= 1:
            out["diff"][k] = float(np.abs(a[0] - get(k - 1)[0]).mean())
        vecs = {}
        for d in (-1, 1, -2, 2):
            j = k + d
            if not 0 <= j < n:
                continue
            init = 2 * vecs[d // 2] if abs(d) == 2 and d // 2 in vecs else None
            v, res, dm = match(a, get(j), init=init)
            vecs[d] = v
            out["res"][d][k], out["dm"][d][k] = res, dm
        if -1 in vecs and 1 in vecs:
            p_prev = patch_at(get(k - 1)[0], vecs[-1])
            p_next = patch_at(get(k + 1)[0], vecs[1])
            r, dmm = _zmad(p_prev, p_next)
            out["pn"][k], out["pn_dm"][k] = r, dmm
        for d, key in ((-1, "edge_p"), (1, "edge_n")):
            if d in vecs:
                out[key][k] = edge_strength(vecs[d], gshape)
        if -1 in vecs:
            ys, xs, _ = _grid(a[0].shape, BLOCK)
            ma = _gather(a[0], ys, xs, BLOCK).mean(axis=(-1, -2))
            mb = patch_at(get(k - 1)[0], vecs[-1]).mean(axis=(-1, -2))
            ok = out["res"][-1][k] < np.nanpercentile(out["res"][-1][k], 60)
            lr = np.log((ma + 8.0) / (mb + 8.0))
            out["gain"][k] = float(np.median(lr[ok])) if ok.any() else float(np.median(lr))
        if log and k % 100 == 0:
            log(f"frames {k}/{n}")
    return out


# -- checks -----------------------------------------------------------------------------------------------------------

def _regions(mask, gshape):
    """Connected regions (8-neighbour) of a block mask: lists of block indices."""
    gy, gx = gshape
    m = mask.reshape(gy, gx).copy()
    out = []
    for start in zip(*np.nonzero(m)):
        if not m[start]:
            continue
        stack, reg = [start], []
        m[start] = False
        while stack:
            y, x = stack.pop()
            reg.append(y * gx + x)
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    yy, xx = y + dy, x + dx
                    if 0 <= yy < gy and 0 <= xx < gx and m[yy, xx]:
                        m[yy, xx] = False
                        stack.append((yy, xx))
        out.append(sorted(reg))
    return out


def _box(reg, gshape, scale):
    gx = gshape[1]
    ys = [i // gx for i in reg]
    xs = [i % gx for i in reg]
    b = BLOCK * scale
    return [int(min(xs) * b), int(min(ys) * b), int((max(xs) + 1) * b), int((max(ys) + 1) * b)]


def _inner(gshape, edge=EDGE_BLOCKS):
    gy, gx = gshape
    m = np.zeros((gy, gx), bool)
    m[edge:gy - edge, edge:gx - edge] = True
    return m.ravel()


def quiet(series, n, half=QUIET_HALF, gap=2):
    """Per frame k and block: the median of series (n, blocks) over frames k-half..k+half without k-gap..k+gap: how
    much a block changes around a moment (a pop or flicker stands out from a quiet block; an occlusion edge, near
    foliage or a crowd keep changing)."""
    out = np.full(series.shape, np.nan, np.float32)
    for k in range(n):
        idx = [j for j in range(max(0, k - half), min(n, k + half + 1)) if abs(j - k) > gap]
        if idx:
            with warnings.catch_warnings():          # all-NaN columns (the first and last frames)
                warnings.simplefilter("ignore", RuntimeWarning)
                out[k] = np.nanmedian(series[idx], axis=0)
    return out


def ignore_mask(boxes, gshape):
    """Blocks (flat bool array) that overlap any of `boxes`: (x0, y0, x1, y1) as fractions of the picture's width and
    height (0..1). Pops and flicker are not judged there: an on-screen element whose changes are intended, such as
    the eHMI light bar pulsing in an AV passenger's view (crossing_four_views, 2026-12-13). A box may carry a trial
    time window as two more values (x0, y0, x1, y1, t0, t1); ignore_mask leaves those out (find_problems applies
    them frame by frame)."""
    gy, gx = gshape
    m = np.zeros((gy, gx), bool)
    for b in boxes or ():
        x0, y0, x1, y1 = b[:4]
        c0, c1 = int(np.floor(max(0.0, x0) * gx)), int(np.ceil(min(1.0, x1) * gx))
        r0, r1 = int(np.floor(max(0.0, y0) * gy)), int(np.ceil(min(1.0, y1) * gy))
        m[r0:r1, c0:c1] = True
    return m.ravel()


def find_problems(meas, fps=25.0, t0=0.0, frame_w=None, ignore=None):
    """The problems (dicts) in a clip's measures (measure()). Times are trial times (t0 = the first frame's).
    ignore: boxes (ignore_mask) where pops and flicker are not judged, a box with a window (x0, y0, x1, y1, t0, t1)
    only between those trial times; exposure and frozen frames are judged everywhere."""
    n, gshape = meas["n"], meas["grid"]
    scale = (frame_w or meas["size"][0]) / meas["size"][0]
    base = _inner(gshape) & ~ignore_mask([b for b in ignore or () if len(b) == 4], gshape)
    timed = [(float(b[4]), float(b[5]), ignore_mask([b], gshape)) for b in ignore or () if len(b) == 6]
    res, pn = meas["res"], meas["pn"]
    probs = []

    def t_of(k):
        return round(t0 + k / fps, 3)

    def inner_at(k):
        """The blocks judged in frame k: the timed ignore boxes only while their window is open."""
        m = base
        for a, b, box in timed:
            if a <= t0 + k / fps <= b:
                m = m & ~box
        return m

    # pops: a block of frame k not found in k-1 and k-2 but found in k+1 and k+2 appeared at k; one found in k-1 and
    # k-2 but not in k+1 and k+2 vanished at k+1; judged only where the motion of the side it is found on is smooth
    # (not an occlusion edge: the background uncovered behind a moving car is found on one side only, too)
    q_res = quiet(res[-1], n)
    app = np.zeros((n + 1, len(base)), bool)
    van = np.zeros((n + 1, len(base)), bool)
    worst = np.zeros((n + 1, len(base)), np.float32)
    for k in range(2, n - 2):
        for before, after, edge, at, mask in (((-1, -2), (1, 2), meas["edge_n"][k], k, app),
                                              ((1, 2), (-1, -2), meas["edge_p"][k], k + 1, van)):
            r_not = np.minimum(res[before[0]][k], res[before[1]][k])
            r_keep = np.maximum(res[after[0]][k], res[after[1]][k])
            calm = np.nan_to_num(q_res[k], nan=99.0) < POP_QUIET
            hit = inner_at(at) & calm & (np.nan_to_num(edge, nan=99.0) <= POP_EDGE_PX) & (r_not > POP_RES) \
                & (r_keep < POP_KEEP_ABS + POP_KEEP * (r_not - POP_RES))
            hit = np.nan_to_num(hit, nan=False).astype(bool)
            mask[at] |= hit
            worst[at] = np.where(hit, np.maximum(worst[at], np.nan_to_num(r_not - r_keep)), worst[at])
    for f in range(n):
        both = app[f] | van[f]
        if not both.any():
            continue
        for reg in _regions(both, gshape):
            a, v = app[f][reg].any(), van[f][reg].any()
            score = float(np.sum(worst[f][reg]))
            if len(reg) < POP_MIN_BLOCKS and float(worst[f][reg].max()) < POP_SINGLE:
                continue
            probs.append({"check": "pop", "frame": f, "t": t_of(f),
                          "how": "appears or vanishes" if a and v else ("appears" if a else "vanishes"),
                          "blocks": len(reg), "box": _box(reg, gshape, scale), "score": round(score, 1),
                          "blocking": score >= POP_BLOCK_SCORE})
    # flicker: a one-frame spike (k's brightness differs from both neighbours the same way, the neighbours agree),
    # where the motion is smooth; one alone counts where the block is otherwise calm (FLICKER_STANDOUT, POP_QUIET);
    # spikes of alternating sign frame after frame in one place are a shimmer (on, off, on: each frame a spike)
    nbk = gshape[0] * gshape[1]
    sign = np.zeros((n, nbk), np.int8)
    n_tex = 0
    q_dm = quiet(np.abs(meas["dm"][-1]), n)
    q_r = quiet(res[-1], n)
    for k in range(1, n - 1):
        a, b = res[-1][k], res[1][k]
        lo = np.minimum(a, b)
        dm_p, dm_n = meas["dm"][-1][k], meas["dm"][1][k]
        small = np.minimum(np.abs(dm_p), np.abs(dm_n))
        smooth = (np.nan_to_num(meas["edge_p"][k], nan=99.0) <= FLICKER_EDGE_PX) & \
            (np.nan_to_num(meas["edge_n"][k], nan=99.0) <= FLICKER_EDGE_PX)
        inner = inner_at(k)
        raw = inner & smooth & (np.sign(dm_p) == np.sign(dm_n)) & (small > FLICKER_DMEAN) \
            & (np.abs(meas["pn_dm"][k]) < 0.5 * small)
        raw = np.nan_to_num(raw, nan=False).astype(bool)
        strict = raw & (small > FLICKER_STANDOUT * np.nan_to_num(q_dm[k], nan=99.0)) \
            & (np.nan_to_num(q_r[k], nan=99.0) < POP_QUIET)
        tex = (lo > FLICKER_RES) & (pn[k] < FLICKER_AGREE * lo)
        n_tex += int(np.nansum(inner & smooth & tex & ~raw))
        for reg in _regions(raw, gshape):
            if len(reg) >= FLICKER_MIN_BLOCKS:
                sign[k, reg] = np.sign(dm_p[reg]).astype(np.int8)
        for reg in _regions(strict, gshape):
            if len(reg) < FLICKER_MIN_BLOCKS:
                continue
            probs.append({"check": "flicker", "frame": k, "t": t_of(k), "how": "one-frame spike",
                          "blocks": len(reg), "box": _box(reg, gshape, scale),
                          "score": round(float(np.nansum(small[reg])), 1),
                          "dmean": round(float(np.nanmean(dm_p[reg])), 1),
                          "blocking": float(np.nansum(small[reg])) >= FLICKER_BLOCK_SCORE})
    alt = np.zeros((n, nbk), int)
    alt[1:] = (sign[1:].astype(int) * sign[:-1].astype(int)) < 0
    win = min(n, max(2, int(round(SHIMMER_S * fps))))
    cum = np.cumsum(np.vstack([np.zeros((1, nbk), int), alt]), axis=0)
    shim = np.zeros(nbk, bool)
    first = {}
    for k in range(win, n + 1):
        cnt = cum[k] - cum[k - win]
        new = (cnt >= SHIMMER_N) & ~shim
        for i in np.nonzero(new)[0]:
            first[i] = int(np.nonzero(alt[k - win:k, i])[0][0]) + k - win - 1
        shim |= cnt >= SHIMMER_N
    if shim.any():
        for reg in _regions(shim, gshape):
            k0 = min(first[i] for i in reg)
            probs.append({"check": "flicker", "frame": int(k0), "t": t_of(k0), "how": "shimmer",
                          "blocks": len(reg), "box": _box(reg, gshape, scale),
                          "score": int(max(int((cum[-1] - cum[0])[i]) for i in reg)), "blocking": True})
    meas["texture_spikes"] = n_tex          # reported only (judge() puts it in the metrics)
    # exposure: the whole picture's brightness in one frame
    g = meas["gain"]
    for k in range(1, n):
        if not np.isfinite(g[k]):
            continue
        around = [abs(g[j]) for j in range(max(1, k - 6), min(n, k + 7)) if j != k and np.isfinite(g[j])]
        calm = float(np.median(around)) if around else 0.0
        if abs(g[k]) > EXPOSURE_JUMP and calm < EXPOSURE_CALM:
            probs.append({"check": "exposure", "frame": k, "t": t_of(k), "how": "brighter" if g[k] > 0 else "darker",
                          "score": round(float(g[k]), 3), "calm": round(calm, 4), "blocking": True})
    # frozen: repeated frames in a moving picture (a run of frames equal to the one before them); blocking like
    # make_videos' missing camera frames: more than FROZEN_SHARE of the clip, or FROZEN_RUN in a row
    d = meas["diff"]
    runs, k = [], 1
    while k < n:
        if np.isfinite(d[k]) and d[k] < FROZEN_DIFF:
            j = k
            while j + 1 < n and np.isfinite(d[j + 1]) and d[j + 1] < FROZEN_DIFF:
                j += 1
            before = d[k - 1] if k >= 2 else np.nan
            after = d[j + 1] if j + 1 < n else np.nan
            if (np.isfinite(before) and before > FROZEN_MOVING) or (np.isfinite(after) and after > FROZEN_MOVING):
                runs.append((k, j))
            k = j + 1
        else:
            k += 1
    total = sum(j - k + 1 for k, j in runs)
    many = total > FROZEN_SHARE * n
    for k, j in runs:
        probs.append({"check": "frozen", "frame": k, "t": t_of(k),
                      "how": "repeats the frame before" if j == k else f"{j - k + 1} frames repeat the one before",
                      "frames": j - k + 1, "score": round(float(np.nanmax(d[k:j + 1])), 2),
                      "blocking": bool(many or j - k + 1 >= FROZEN_RUN)})
    for p in probs:         # what moved during frozen frames jumps in the frame after them: the freeze's, not a pop
        if p["check"] == "pop" and any(k <= p["frame"] <= j + 1 for k, j in runs):
            p.update(blocking=False, after_frozen=True)
    probs.sort(key=lambda p: (p["frame"], p["check"]))
    return probs


def metrics(meas):
    g = meas["gain"][np.isfinite(meas["gain"])]
    d = meas["diff"][np.isfinite(meas["diff"])]
    return {"frames": meas["n"], "analysis_size": list(meas["size"]),
            "gain_max_abs": round(float(np.abs(g).max()), 4) if len(g) else None,
            "gain_p99_abs": round(float(np.percentile(np.abs(g), 99)), 4) if len(g) else None,
            "diff_min": round(float(d.min()), 3) if len(d) else None,
            "mean_luma": round(float(np.nanmean(meas["mean"])), 1),
            "texture_spikes": int(meas.get("texture_spikes", 0))}


def default_workers():
    import os
    return max(1, min(8, (os.cpu_count() or 2) // 2))


def cut_starts(n, m):
    """The first frame of each camera after the first in a clip of n frames cut between m cameras (make_videos'
    cut_frames: frame k shows camera min(k * m // n, m - 1))."""
    return [-(-i * n // m) for i in range(1, m)]


def check_frames(folder, n=None, fps=25.0, t0=0.0, log=None, keep=None, workers=None, cuts=None, ignore=None,
                 segments=None):
    """The frame QA of one clip's frames: {"ok", "blocking", "counts", "metrics", "problems"} (problems as
    find_problems). keep: a path to save the measures (npz) for re-judging without decoding the frames again;
    workers: processes (default half the cores, at most 8); ignore: boxes where pops and flicker are not judged
    (ignore_mask). A clip edited from pieces is judged piece by piece, the problems keeping the clip's frame numbers:
    segments: [(first frame, frames, trial time of its first frame)] of a clip with jump cuts (film.segment_frames);
    cuts: the frames where another camera's shot begins (cut_starts), the time running on. Checked as one, every cut
    was a pop and an exposure step, and a calm shot (a distant ship over still water) between moving ones counted as
    frozen frames (the Hoek van Holland traffic and breakwater clips, 2026-12-14)."""
    paths = frame_paths(folder, n)
    if not segments:
        bounds = sorted({c for c in (cuts or []) if 0 < c < len(paths)})
        edges = [0] + bounds + [len(paths)]
        segments = [(a, b - a, t0 + a / fps) for a, b in zip(edges, edges[1:])]
    if len(segments) > 1:
        parts = []
        for k0, m, ts in segments:
            sub = _check_paths(paths[k0:k0 + m], fps=fps, t0=ts, log=log, workers=workers, ignore=ignore)
            for p in sub["problems"]:
                p["frame"] += k0
            parts.append(sub)
        probs = sorted((p for r in parts for p in r["problems"]), key=lambda p: (p["frame"], p["check"]))
        counts = {}
        for r in parts:
            for k, v in r["counts"].items():
                counts[k] = counts.get(k, 0) + v
        ms = [r["metrics"] for r in parts]
        met = {"frames": len(paths), "shots": len(parts), "segments": ms}
        for key in ("gain_max_abs", "gain_p99_abs"):
            vals = [m[key] for m in ms if m.get(key) is not None]
            met[key] = max(vals) if vals else None
        vals = [m["diff_min"] for m in ms if m.get("diff_min") is not None]
        met["diff_min"] = min(vals) if vals else None
        blocking = sum(r["blocking"] for r in parts)
        rep = {"ok": blocking == 0, "blocking": blocking, "counts": counts, "metrics": met, "problems": probs}
        if ignore:
            rep["ignored_regions"] = [list(b) for b in ignore]
        return rep
    return _check_paths(paths, fps=fps, t0=t0, log=log, keep=keep, workers=workers, ignore=ignore)


def _check_paths(paths, fps=25.0, t0=0.0, log=None, keep=None, workers=None, ignore=None):
    from PIL import Image
    if len(paths) < 5:
        return {"ok": True, "blocking": 0, "counts": {}, "metrics": {"frames": len(paths)}, "problems": [],
                "skipped": "fewer than 5 frames"}
    with Image.open(paths[0]) as im:
        fw = im.size[0]
    meas = measure(paths, log=log, workers=default_workers() if workers is None else workers)
    if keep:
        save_measures(meas, keep)
    return judge(meas, fps=fps, t0=t0, frame_w=fw, ignore=ignore)


def judge(meas, fps=25.0, t0=0.0, frame_w=None, ignore=None):
    probs = find_problems(meas, fps=fps, t0=t0, frame_w=frame_w, ignore=ignore)
    counts = {}
    for p in probs:
        key = p["check"] if p["check"] != "flicker" else ("shimmer" if p["how"] == "shimmer" else "flicker")
        counts[key] = counts.get(key, 0) + 1
    blocking = [p for p in probs if p["blocking"]]
    rep = {"ok": not blocking, "blocking": len(blocking), "counts": counts, "metrics": metrics(meas),
           "problems": probs}
    if ignore:
        rep["ignored_regions"] = [list(b) for b in ignore]
    return rep


def save_measures(meas, path):
    arr = {"size": np.array(meas["size"]), "grid": np.array(meas["grid"]), "n": np.array(meas["n"]),
           "pn": meas["pn"], "pn_dm": meas["pn_dm"], "edge_p": meas["edge_p"], "edge_n": meas["edge_n"], "gain": meas["gain"],
           "diff": meas["diff"], "mean": meas["mean"]}
    for d in (-2, -1, 1, 2):
        arr[f"res{d}"] = meas["res"][d]
        arr[f"dm{d}"] = meas["dm"][d]
    np.savez_compressed(path, **arr)


def load_measures(path):
    z = np.load(path)
    return {"size": tuple(int(x) for x in z["size"]), "grid": tuple(int(x) for x in z["grid"]), "n": int(z["n"]),
            "res": {d: z[f"res{d}"] for d in (-2, -1, 1, 2)}, "dm": {d: z[f"dm{d}"] for d in (-2, -1, 1, 2)},
            "pn": z["pn"], "pn_dm": z["pn_dm"], "edge_p": z["edge_p"], "edge_n": z["edge_n"], "gain": z["gain"], "diff": z["diff"],
            "mean": z["mean"]}


# -- report -----------------------------------------------------------------------------------------------------------

def summary_lines(name, rep, limit=30):
    m = rep.get("metrics") or {}
    lines = [f"{name}: frames {'OK' if rep['ok'] else 'PROBLEMS'} ({rep['blocking']} blocking; "
             f"{m.get('frames', 0)} frames; exposure step max {m.get('gain_max_abs')})"]
    for p in rep["problems"][:limit]:
        flag = "BLOCK" if p["blocking"] else "     "
        where = f" at {p['box']}" if p.get("box") else ""
        lines.append(f"  [{flag}] {p['check']:9s} frame {p['frame']:4d} ({p['t']:.2f} s) {p['how']}{where} "
                     f"score {p['score']}")
    if len(rep["problems"]) > limit:
        lines.append(f"  ... {len(rep['problems']) - limit} more")
    return lines


def contact_sheets(folder, rep, out_dir, n=None, only_blocking=False, width=480, limit=40):
    """One JPEG per problem: frames k-2 .. k+2 side by side (the region outlined) and a 3x crop of k-1, k, k+1."""
    from PIL import Image, ImageDraw
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    paths = frame_paths(folder, n)
    written = []
    if not paths:
        return written
    for p in [q for q in rep["problems"] if q["blocking"] or not only_blocking][:limit]:
        k = p["frame"]
        ks = [j for j in range(k - 2, k + 3) if 0 <= j < len(paths)]
        if not ks:
            continue
        ims = [Image.open(paths[j]).convert("RGB") for j in ks]
        fw, fh = ims[0].size
        s = width / fw
        th = int(fh * s)
        crop_row = []
        box = p.get("box")
        if box:
            cx, cy = (box[0] + box[2]) / 2, (box[1] + box[3]) / 2
            half = max(box[2] - box[0], box[3] - box[1], 120) * 0.9
            cb = [int(max(0, cx - half)), int(max(0, cy - half)), int(min(fw, cx + half)), int(min(fh, cy + half))]
            for j, im in zip(ks, ims):
                if abs(j - k) <= 1:
                    c = im.crop(cb).resize((th, th))
                    crop_row.append((j, c))
        sheet = Image.new("RGB", (width * len(ims), th + (th + 4 if crop_row else 0) + 18), (20, 20, 20))
        d = ImageDraw.Draw(sheet)
        for i, (j, im) in enumerate(zip(ks, ims)):
            sm = im.resize((width, th))
            if box:
                ImageDraw.Draw(sm).rectangle([box[0] * s, box[1] * s, box[2] * s, box[3] * s],
                                             outline=(255, 40, 40) if j == k else (255, 200, 0), width=2)
            sheet.paste(sm, (i * width, 18))
            d.text((i * width + 4, 3), f"frame {j}" + ("  <-" if j == k else ""), fill=(255, 255, 255))
        for i, (j, c) in enumerate(crop_row):
            sheet.paste(c, (i * (th + 4), th + 22))
        d.text((len(crop_row) * (th + 4) + 8, th + 26),
               f"{p['check']} {p['how']} frame {k} t {p['t']:.2f} s score {p['score']}", fill=(255, 255, 255))
        f = out_dir / f"{p['check']}_{k:04d}_{len(written):02d}.jpg"
        sheet.save(f, quality=88)
        written.append(str(f))
    return written


def main(argv=None):
    import argparse
    ap = argparse.ArgumentParser(description="frame QA of a folder of NNNNNN.jpg frames")
    ap.add_argument("folder")
    ap.add_argument("--fps", type=float, default=25.0)
    ap.add_argument("--t0", type=float, default=0.0)
    ap.add_argument("--json")
    ap.add_argument("--keep", help="save the measures here (npz)")
    ap.add_argument("--measures", help="judge saved measures instead of the frames")
    ap.add_argument("--sheets", help="write contact sheets here")
    ap.add_argument("--ignore", action="append", default=[], metavar="X0,Y0,X1,Y1[,T0,T1]",
                    help="a box (fractions of the picture) where pops and flicker are not judged, optionally only "
                         "between trial times T0 and T1; repeatable")
    a = ap.parse_args(argv)
    ignore = [[float(v) for v in b.split(",")] for b in a.ignore]
    if a.measures:
        from PIL import Image
        with Image.open(frame_paths(a.folder, 1)[0]) as im:
            fw = im.size[0]
        rep = judge(load_measures(a.measures), fps=a.fps, t0=a.t0, frame_w=fw, ignore=ignore)
    else:
        rep = check_frames(a.folder, fps=a.fps, t0=a.t0, log=print, keep=a.keep, ignore=ignore)
    print("\n".join(summary_lines(a.folder, rep)))
    if a.json:
        Path(a.json).write_text(json.dumps(rep, indent=1))
    if a.sheets:
        contact_sheets(a.folder, rep, a.sheets)
    return 0 if rep["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
