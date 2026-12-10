"""Photo pose refinement for the realism score (pose75).

A street photo's GPS position and compass heading are often off by metres and degrees; its pitch is not known at all.
The realism check (tools/realism_check.py compare) already searches heading and pitch inside the wider render
(realism.align: coarse layout mIoU, 3 deg steps, +-12 / +-6 deg). Round 73 showed that search ends at the edge of its
range for about half of all views (yaw 39-47 %, pitch 48-88 %): with nothing holding it near the stated pose, the
layout score lets the turn make up for differences of the twin (lower buildings: look up). Views whose photo and
render show different scenes stay so whatever the turn.

This module does two things, both generic (any twin or generated map, any photo source):

1. refine(): heading/pitch inside the existing wide render with a better objective: the spot score's own parts (coarse
   layout IoU, boundary F, optionally DINOv2 patch similarity on the best layout candidates) minus a pose prior
   (Gaussian, PRIOR_YAW / PRIOR_PITCH degrees: compass and dashcam tilt errors), at 1.5 deg steps. No new renders.
2. position candidates: views whose photo still shows another scene are offered shifted positions (a few metres along
   and across the stated heading) with a wider heading margin; each offset is one candidate round (same view ids, so
   the photo cache and its labels are shared) for the CARLA render step, and pick() keeps a shift only when it beats
   the stated position clearly (MIN_GAIN), so a corrected views.csv is made for later rounds.
"""

import math

import numpy as np

from coupledcarla import realism as R

PRIOR_YAW = 8.0        # deg, 1 sigma: compass headings of phones and dashcams (Mapillary's computed ones included)
PRIOR_PITCH = 4.0      # deg, 1 sigma: dashcam/phone tilt (the views are rendered level)
PRIOR_WEIGHT = 0.02    # objective lost per sigma^2 / 2 of turn: 1 sigma costs 0.01, the edge of the old search 0.045
STEP = 1.5             # deg, search grid
TOP_K = 6              # layout candidates DINOv2 re-ranks
MIN_SEP = 3.0          # deg between re-ranked candidates
EDGE = 0.75            # a turn within this of the search range's edge counts as "at the edge"
MIN_GAIN = 0.03        # a position shift must beat the stated position's spot score by this much (pick)
MAX_CAM_ABOVE_LANE = 3.0   # m: a candidate camera this far above the nearest lane stood on a roof (renders.csv)
MATCH = {"min_dino": 0.12, "min_miou": 0.25, "max_wall": 0.7}     # as tools/realism_pick.py: same scene or not

# candidate offsets (forward, right) in metres from the stated position, along / across the stated heading
OFFSETS = {"f4": (4.0, 0.0), "b4": (-4.0, 0.0), "l3": (0.0, -3.0), "r3": (0.0, 3.0), "f8": (8.0, 0.0),
           "b8": (-8.0, 0.0), "l6": (0.0, -6.0), "r6": (0.0, 6.0)}
DEFAULT_OFFSETS = ("f4", "b4", "l3", "r3", "f8", "b8")


def prior_cost(dy, dp, sy=PRIOR_YAW, sp=PRIOR_PITCH, w=PRIOR_WEIGHT):
    return w * 0.5 * ((dy / sy) ** 2 + (dp / sp) ** 2)


def _num(x):
    try:
        v = float(x)
    except (TypeError, ValueError):
        return None
    return None if math.isnan(v) else v


def layout_score(m, bf):
    """Mean of the coarse layout IoU and the boundary F-score (the spot score's parts without DINOv2)."""
    vals = [v for v in (m.get("miou_coarse"), bf) if v is not None and not math.isnan(v)]
    return float(np.mean(vals)) if vals else -1.0


class Cutter:
    """Cuts a view's photo/render pair at a turn (dy, dp) from the stated pose, as realism_check.view_metrics does:
    a pinhole photo keeps its frame and the render is cut from its wider frame; a panorama photo is cut at the turn
    and the render stays at the stated pose. A turn is given as compare.csv's (heading_error, pitch_error) for both
    kinds (a panorama is cut at the turn negated, as realism.align_pano reports it), so it can go to --align-from."""

    def __init__(self, v, real, wide_rgb, wide_g, wide_hfov):
        self.w, self.h, self.hfov = int(v["width"]), int(v["height"]), float(v["hfov"])
        self.tol = max(1, int(round(0.01 * float(v.get("photo_width") or v["width"]))))     # lens.edge_tol
        self.wide_rgb, self.wide_g, self.wide_hfov = wide_rgb, wide_g, float(wide_hfov)
        self.kind = real[0]
        if self.kind == "pano":
            _, self.pano_rgb, pano_lab, self.src_yaw = real
            self.pg = R.groups_of(pano_lab)
            self.p0 = float(v.get("pitch") or 0.0)
            self.ren_g = R.reproject(wide_g, "pinhole", self.w, self.h, self.hfov, src_hfov=self.wide_hfov,
                                     nearest=True, fill=R.IGNORE)
            self.ren_rgb = R.reproject(wide_rgb, "pinhole", self.w, self.h, self.hfov, src_hfov=self.wide_hfov)
        else:
            _, rgb, lab = real
            g = R.groups_of(lab)
            if g.shape[:2] != (self.h, self.w) or rgb.shape[:2] != (self.h, self.w):
                from PIL import Image
                g = np.asarray(Image.fromarray(g).resize((self.w, self.h), Image.NEAREST))
                rgb = np.asarray(Image.fromarray(rgb).resize((self.w, self.h), Image.BILINEAR))
            self.real_g, self.real_rgb = g, rgb

    def labels(self, dy, dp):
        """(photo groups, render groups) at the turn."""
        if self.kind == "pano":
            g = R.reproject(self.pg, "equirect", self.w, self.h, self.hfov, yaw=-dy, pitch=self.p0 - dp,
                            src_yaw=self.src_yaw, nearest=True)
            return g, self.ren_g
        g = R.reproject(self.wide_g, "pinhole", self.w, self.h, self.hfov, yaw=dy, pitch=dp, src_hfov=self.wide_hfov,
                        nearest=True, fill=R.IGNORE)
        return self.real_g, g

    def rgb(self, dy, dp):
        """(photo RGB, render RGB) at the turn."""
        if self.kind == "pano":
            p = R.reproject(self.pano_rgb, "equirect", self.w, self.h, self.hfov, yaw=-dy, pitch=self.p0 - dp,
                            src_yaw=self.src_yaw)
            return p, self.ren_rgb
        r = R.reproject(self.wide_rgb, "pinhole", self.w, self.h, self.hfov, yaw=dy, pitch=dp, src_hfov=self.wide_hfov)
        return self.real_rgb, r


def grid(yaw_range, pitch_range, step=STEP):
    ys = np.arange(-yaw_range, yaw_range + 1e-6, step)
    ps = np.arange(-pitch_range, pitch_range + 1e-6, step)
    return [(float(a), float(b)) for a in ys for b in ps]


def distinct(cands, k=TOP_K, sep=MIN_SEP):
    """The k best (score, dy, dp, ...) at least `sep` deg apart (best first)."""
    out = []
    for c in sorted(cands, key=lambda c: -c[0]):
        if all(max(abs(c[1] - o[1]), abs(c[2] - o[2])) >= sep for o in out):
            out.append(c)
        if len(out) >= k:
            break
    return out


def _layout(cuts, dy, dp):
    from coupledcarla import streetphotos as SP
    vals = []
    for c in cuts:
        rg, ag = c.labels(dy, dp)
        vals.append(layout_score(R.compare_labels(rg, ag, c.hfov), SP.boundary_f(R.COARSE[rg], R.COARSE[ag], c.tol)))
    return float(np.mean(vals))


def refine(cut, yaw_range, pitch_range, perc=None, step=STEP, k=TOP_K, prior=True, keep=()):
    """The turn (dy, dp) whose cut best matches the photo: layout score (coarse IoU + boundary F) minus the pose
    prior over the grid, then the k best (and `keep`: e.g. the stated pose and the old alignment) re-ranked with
    DINOv2's patch similarity when `perc` is given. Returns a dict: heading_error, pitch_error, score, layout,
    dino_patch (or None), at_edge, candidates (n).

    cut may be a list of Cutters of the same view (the same photo against several rounds' renders): the turn then
    maximises their mean, so it favours none of them. A turn fitted on one round's render alone favours that round
    in an A/B scored at it (round 76: r73p vs r73a on TU/e -0.0027 at r73a's turn, -0.0006 at r73p's own)."""
    cuts = list(cut) if isinstance(cut, (list, tuple)) else [cut]
    cands = []
    for dy, dp in grid(yaw_range, pitch_range, step):
        lay = _layout(cuts, dy, dp)
        cands.append((lay - (prior_cost(dy, dp) if prior else 0.0), dy, dp, lay))
    best = distinct(cands, k)
    for dy, dp in keep:
        if dy is None or dp is None or abs(dy) > yaw_range + 1e-6 or abs(dp) > pitch_range + 1e-6:
            continue
        if all(abs(dy - c[1]) > 1e-6 or abs(dp - c[2]) > 1e-6 for c in best):
            lay = _layout(cuts, dy, dp)
            best.append((lay - (prior_cost(dy, dp) if prior else 0.0), dy, dp, lay))
    scored = []
    for s, dy, dp, lay in best:
        dino = None
        if perc is not None:
            dino = float(np.mean([perc(*c.rgb(dy, dp))["dino_patch"] for c in cuts]))
            # the spot score's three parts (layout is the mean of two of them) minus the prior
            s = (2 * lay + dino) / 3 - (prior_cost(dy, dp) if prior else 0.0)
        scored.append((s, dy, dp, lay, dino))
    s, dy, dp, lay, dino = max(scored, key=lambda c: c[0])
    at_edge = abs(dy) >= yaw_range - EDGE or abs(dp) >= pitch_range - EDGE
    return {"heading_error": dy, "pitch_error": dp, "score": s, "layout": lay, "dino_patch": dino,
            "at_edge": int(bool(at_edge and (yaw_range > 0 or pitch_range > 0))), "candidates": len(cands)}


# ---------------------------------------------------------------- same scene or not

def mismatched(row, min_dino=MATCH["min_dino"], min_miou=MATCH["min_miou"], max_wall=MATCH["max_wall"]):
    """Why a view's photo and render show different scenes (compare.csv row; [] = they match). Same rule as the pick
    page (tools/realism_pick.py mismatched)."""
    if not row:
        return []
    why = []
    if str(row.get("pose_suspect", "")).strip().lower() in ("1", "true", "yes"):
        why.append("pose")
    d, m, w = _num(row.get("dino_global")), _num(row.get("al_miou_coarse")), _num(row.get("wall_share"))
    if d is not None and d < min_dino:
        why.append("dino")
    if m is not None and m < min_miou:
        why.append("layout")
    if w is not None and w > max_wall:
        why.append("wall")
    return why


# ---------------------------------------------------------------- position candidates

def shift(lat, lon, heading, forward, right):
    """(lat, lon) moved `forward` m along the heading (deg from north, clockwise) and `right` m across it."""
    h = math.radians(heading)
    north = forward * math.cos(h) - right * math.sin(h)
    east = forward * math.sin(h) + right * math.cos(h)
    return (lat + north / 111320.0, lon + east / (111320.0 * math.cos(math.radians(lat))))


def candidate_views(views, ids, offsets=DEFAULT_OFFSETS, turn=None):
    """{offset name: [views]}: the views in `ids` moved by each offset; `turn` {id: (dheading, dpitch)} adds the
    refined turn to the stated heading/pitch (so a wider search is centred on it). The ids stay the same: one
    candidate round per offset shares the photo cache and its labels with the base round."""
    out = {}
    for name in offsets:
        fwd, right = OFFSETS[name] if isinstance(name, str) else name
        key = name if isinstance(name, str) else f"f{fwd:g}r{right:g}"
        rows = []
        for v in views:
            if v["id"] not in ids:
                continue
            lat, lon = shift(float(v["lat"]), float(v["lon"]), float(v["heading"]), fwd, right)
            nv = dict(v, lat=round(lat, 7), lon=round(lon, 7))
            if turn and v["id"] in turn and v.get("projection") != "equirect":
                dh, dpi = turn[v["id"]]
                nv["heading"] = round((float(v["heading"]) + dh) % 360.0, 2)
                nv["pitch"] = round(float(v.get("pitch") or 0.0) + dpi, 2)
            rows.append(nv)
        out[key] = rows
    return out


def roof(render_row, limit=MAX_CAM_ABOVE_LANE):
    """True when the ground found under a render's camera stood well above the nearest lane (renders.csv ground_z /
    lane_z): the ground ray hit a roof or a bridge, so the candidate position is inside a building."""
    lz, gz = _num(render_row.get("lane_z")), _num(render_row.get("ground_z"))
    if lz is None or gz is None:
        return False
    return gz - lz > limit


def pick(base, cands, renders=None, min_gain=MIN_GAIN, control=None):
    """Per view the pose to keep: base {id: compare.csv row at the stated position}, cands {offset: {id: row}},
    renders {offset: {id: renders.csv row}}. A candidate counts when its photo and render show the same scene
    (mismatched() empty) and it did not stand on a roof; the best one is kept when its spot score beats the
    reference by min_gain. The reference is `control` when it has the view (c0: the stated position rendered in the
    same run, with the candidates' wider margin: the same content and search, only the position differs), else the
    base round's row. The control itself is never picked. Returns {id: (offset or None, spot score, why)}."""
    out = {}
    for vid, b in base.items():
        b_spot = _num(b.get("spot_score"))
        c_spot = _num(((cands.get(control) or {}).get(vid) or {}).get("spot_score")) if control else None
        ref, ref_name = (c_spot, "control") if c_spot is not None else (b_spot, "stated")
        best = (None, ref, f"no candidate beats the {ref_name} position")
        for off, rows in cands.items():
            r = rows.get(vid)
            s = _num((r or {}).get("spot_score"))
            if off == control or s is None or mismatched(r) or \
                    (renders and roof((renders.get(off) or {}).get(vid) or {})):
                continue
            if ref is not None and s >= ref + min_gain and (best[0] is None or s > best[1]):
                best = (off, s, f"{off}: spot {s:.3f} vs {ref_name} {ref:.3f}")
        out[vid] = best
    return out
