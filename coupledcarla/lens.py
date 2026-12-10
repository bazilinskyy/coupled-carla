"""Photo lenses: the camera model of a street photo and the pinhole view it is compared in.

The renders are pinhole (rectilinear) images. Many street photos are not: action cameras, dash cameras and some
phones' ultra-wide modes record with barrel distortion, and Mapillary's structure-from-motion gives each image its
camera model (OpenSfM's ``camera_type`` perspective / fisheye / spherical, and ``camera_parameters`` = focal length
as a fraction of the larger image side, k1, k2). A views.csv row keeps that model in four columns (LENS_FIELDS);
rows without them (older files, sources without a model) are plain pinhole photos with the row's hfov.

`compare_view` turns a row into the pinhole view the photo is compared in: the photo undistorted to a pinhole
camera with its own focal length (so its pixel density stays and the render is cut at the same density), cropped
to the largest centred rectangle the photo covers, and at most `max_hfov` wide and high (a rectilinear image
stretches its edges by 1/cos^2 of the angle: 4x at 60 deg off axis, where a 120 deg photo and its render spend
half their pixels on a few degrees next to the camera). A photo with negligible distortion that fits in max_hfov
keeps its row as it is, so its numbers do not change. `rectify` makes the photo (or its labels) in that view.

Models (normalised undistorted coordinates x = X/Z, y = Y/Z, r^2 = x^2 + y^2; pixel = centre + f * distorted):
  perspective  distorted = (x, y) * (1 + k1 r^2 + k2 r^4)                      (OpenSfM "perspective")
  fisheye      distorted = (x, y) * theta_d / r, theta = atan(r),
               theta_d = theta (1 + k1 theta^2 + k2 theta^4)                    (OpenSfM "fisheye"; k = 0:
                                                                                  equidistant)
numpy only.
"""

import functools
import math

import numpy as np

LENS_FIELDS = ("camera_type", "focal", "k1", "k2")
KINDS = ("perspective", "fisheye")
MAX_HFOV = 100.0            # default widest compared view (deg), horizontally and vertically
MAX_COMPARE = 150.0         # a wider max is taken as this (the renders are at most 150 deg wide)
MIN_SHIFT = 0.02            # distortion below this share of the photo width (at the border) is left alone:
                            # under the boundary F tolerance (1 %) over most of the frame and the 3 deg search step
RULE_OFF = "off"


def _num(x):
    try:
        x = float(x)
    except (TypeError, ValueError):
        return None
    return None if math.isnan(x) else x


def model(v):
    """(kind, f_px, k1, k2) of a view's photo at the view's size (width x height px). kind 'perspective' or
    'fisheye'; f_px from the row's focal (a fraction of the larger side, Mapillary's convention), else from its hfov
    (pinhole, or equidistant for a fisheye)."""
    w, h = float(v["width"]), float(v["height"])
    kind = str(v.get("camera_type") or "").strip().lower()
    kind = kind if kind in KINDS else "perspective"
    focal = _num(v.get("focal"))
    if focal and focal > 0:
        f = focal * max(w, h)
    elif kind == "fisheye":
        f = (w / 2.0) / math.radians(float(v["hfov"]) / 2.0)
    else:
        f = (w / 2.0) / math.tan(math.radians(float(v["hfov"])) / 2.0)
    return kind, f, _num(v.get("k1")) or 0.0, _num(v.get("k2")) or 0.0


def radial(r, kind, k1, k2):
    """Distorted radius (normalised) of undistorted radius r (array)."""
    r = np.asarray(r, float)
    if kind == "fisheye":
        t = np.arctan(r)
        return t * (1.0 + k1 * t ** 2 + k2 * t ** 4)
    return r * (1.0 + k1 * r ** 2 + k2 * r ** 4)


@functools.lru_cache(maxsize=256)
def fold_radius(kind, k1, k2, r_max=20.0, n=20000):
    """The undistorted radius where the model stops growing (rays beyond it fold back into the image: no valid
    pixel). r_max when it grows all the way."""
    r = np.linspace(0.0, r_max, n)
    d = np.diff(radial(r, kind, k1, k2))
    bad = np.nonzero(d <= 0)[0]
    return float(r[bad[0]]) if len(bad) else r_max


def distort(x, y, kind, k1, k2):
    """Normalised undistorted (x, y) -> distorted (x, y) (arrays)."""
    x, y = np.asarray(x, float), np.asarray(y, float)
    r = np.hypot(x, y)
    with np.errstate(divide="ignore", invalid="ignore"):
        s = np.where(r > 1e-12, radial(r, kind, k1, k2) / np.where(r > 1e-12, r, 1.0), 1.0)
    return x * s, y * s


def undistort_radius(rd, kind, k1, k2):
    """Undistorted radius of distorted radius rd, by bisection inside the fold radius. A scalar gives a float, or
    None when the model never reaches rd; an array gives an array with NaN there."""
    hi0 = fold_radius(kind, float(k1), float(k2))
    rd_a = np.asarray(rd, float)
    lo, hi = np.zeros_like(rd_a), np.full_like(rd_a, hi0)
    for _ in range(60):
        mid = (lo + hi) / 2.0
        below = radial(mid, kind, k1, k2) < rd_a
        lo, hi = np.where(below, mid, lo), np.where(below, hi, mid)
    out = np.where(radial(hi0, kind, k1, k2) < rd_a, np.nan, (lo + hi) / 2.0)
    if np.ndim(rd) == 0:
        return None if np.isnan(out) else float(out)
    return out


def _inside(x, y, w, h, f, kind, k1, k2, fold):
    xd, yd = distort(x, y, kind, k1, k2)
    return (np.hypot(x, y) < fold) & (np.abs(xd) * f <= w / 2.0 + 1e-6) & (np.abs(yd) * f <= h / 2.0 + 1e-6)


def valid_extent(w, h, f, kind, k1, k2, n=64):
    """(tx, ty): half width and height, in undistorted normalised units (tan of the half angles), of the largest
    centred rectangle whose every ray falls on the photo (w x h px, focal f px)."""
    fold = fold_radius(kind, float(k1), float(k2))
    tx = undistort_radius(w / 2.0 / f, kind, k1, k2) or fold
    ty = undistort_radius(h / 2.0 / f, kind, k1, k2) or fold
    tx, ty = min(tx, fold * 0.999), min(ty, fold * 0.999)
    s = np.linspace(-1.0, 1.0, n)
    one = np.ones(n)

    def ok(k):
        xs = np.concatenate([s * tx * k, s * tx * k, one * tx * k, -one * tx * k])
        ys = np.concatenate([one * ty * k, -one * ty * k, s * ty * k, s * ty * k])
        return bool(np.all(_inside(xs, ys, w, h, f, kind, k1, k2, fold)))
    if not ok(1.0):         # pincushion (or a fold): shrink both until the rectangle is covered
        lo, hi = 0.0, 1.0
        for _ in range(40):
            mid = (lo + hi) / 2.0
            lo, hi = (mid, hi) if ok(mid) else (lo, mid)
        tx, ty = tx * lo, ty * lo
    return tx, ty


def border_shift(v, n=64):
    """How far (px, at the view's size) the photo's border lies from where a pinhole camera with the same focal
    length would put it: the largest error of comparing the photo as if it were pinhole."""
    kind, f, k1, k2 = model(v)
    if kind == "perspective" and k1 == 0.0 and k2 == 0.0:
        return 0.0
    w, h = float(v["width"]), float(v["height"])
    s = np.linspace(-1.0, 1.0, n)
    one = np.ones(n)
    xd = np.concatenate([s * w / 2, s * w / 2, one * w / 2, -one * w / 2]) / f
    yd = np.concatenate([one * h / 2, -one * h / 2, s * h / 2, s * h / 2]) / f
    rd = np.hypot(xd, yd)
    ru = undistort_radius(rd, kind, k1, k2)
    if np.any(np.isnan(ru)):
        return float("inf")
    return float(np.max(np.abs(ru - rd)) * f)       # where a pinhole camera puts that ray vs where it is, px


def rule(value):
    """A lens rule from a CLI value or summary.json: None (off: every photo is pinhole as its row says) or
    {"max_hfov": deg}."""
    if value is None or value is False or str(value).strip().lower() in ("off", "none", "0", ""):
        return None
    if isinstance(value, dict):
        cap = float(value.get("max_hfov") or MAX_HFOV)
    else:
        s = str(value).strip().lower()
        cap = MAX_HFOV if s in ("on", "true", "1", "undistort") else float(s)
    return {"max_hfov": min(cap, MAX_COMPARE)}


def rule_text(r):
    return RULE_OFF if r is None else f"undistort, max {r['max_hfov']:g} deg"


def compare_view(v, lens_rule=None, min_shift=MIN_SHIFT):
    """The view as compared (a pinhole photo's row with width, height and hfov of its undistorted, cropped photo,
    and photo_width / photo_height / photo_hfov / lens_tag added), or v itself: lens rule off, a panorama, or a photo
    with negligible distortion (border_shift under min_shift of the width) that fits in max_hfov."""
    if lens_rule is None or v.get("projection") != "pinhole" or v.get("source") == "twin":
        return v
    w, h = int(v["width"]), int(v["height"])
    kind, f, k1, k2 = model(v)
    cap = math.tan(math.radians(float(lens_rule.get("max_hfov") or MAX_HFOV)) / 2.0)
    distorted = kind == "fisheye" or border_shift(v) > min_shift * w
    if distorted:
        tx, ty = valid_extent(w, h, f, kind, k1, k2)
    else:
        tx, ty = w / 2.0 / f, h / 2.0 / f
    if not distorted and tx <= cap + 1e-9 and ty <= cap + 1e-9:
        return v
    tx, ty = min(tx, cap), min(ty, cap)
    w2, h2 = max(16, int(math.floor(2 * f * tx / 2)) * 2), max(16, int(math.floor(2 * f * ty / 2)) * 2)
    out = dict(v, width=w2, height=h2, hfov=round(math.degrees(2 * math.atan(w2 / 2.0 / f)), 3),
               photo_width=w, photo_height=h, photo_hfov=float(v["hfov"]))
    out["lens_tag"] = f"lens{w2}x{h2}f{f:.1f}" + (f"{kind[0]}{k1:+.4f}{k2:+.4f}" if distorted else "")
    return out


def edge_tol(v):
    """Boundary F tolerance (px) of a view: 1 % of the photo's own width (streetphotos.boundary_f's default), also
    for a cropped view, which has the same focal length: the tolerance stays the same angle as without the crop."""
    return max(1, int(round(0.01 * float(v.get("photo_width") or v["width"]))))


def rectify(img, cv, nearest=False, fill=0):
    """The photo (or its label map) of the row cv came from, in the compared pinhole view cv (compare_view's
    output). img is the photo at any size with the row's aspect (scaled to photo_width first)."""
    from .realism import pinhole_rays, _sample
    if "photo_width" not in cv:
        return img
    pw, ph = int(cv["photo_width"]), int(cv["photo_height"])
    src = dict(cv, width=pw, height=ph, hfov=cv["photo_hfov"])
    kind, f, k1, k2 = model(src)
    sx, sy = img.shape[1] / float(pw), img.shape[0] / float(ph)
    d = pinhole_rays(int(cv["width"]), int(cv["height"]), float(cv["hfov"]))
    z = d[..., 2]
    x, y = d[..., 0] / z, d[..., 1] / z
    xd, yd = distort(x, y, kind, k1, k2)
    xs, ys = (pw / 2.0 + f * xd) * sx, (ph / 2.0 - f * yd) * sy
    ok = (np.hypot(x, y) < fold_radius(kind, float(k1), float(k2))) & (xs >= 0) & (xs < img.shape[1]) & (ys >= 0) & \
         (ys < img.shape[0])
    out = _sample(img, np.where(ok, xs, 0), np.where(ok, ys, 0), nearest)
    out = np.where(ok[..., None] if out.ndim == 3 else ok, out, fill)
    return out.astype(img.dtype) if nearest else np.clip(out, 0, 255).astype(np.uint8)


# ---------------------------------------------------------------- where the model comes from

def from_mapillary(x):
    """LENS_FIELDS of a Mapillary graph API image record (blank when it gives no parameters)."""
    ct = str(x.get("camera_type") or ("spherical" if x.get("is_pano") else "perspective")).lower()
    p = x.get("camera_parameters") or []
    out = {"camera_type": ct, "focal": "", "k1": "", "k2": ""}
    if ct in KINDS and p and _num(p[0]):
        out["focal"] = round(float(p[0]), 6)
        if len(p) >= 3:
            out["k1"], out["k2"] = round(float(p[1]), 6), round(float(p[2]), 6)
    return out


FISHEYE_WORDS = ("fisheye", "fish-eye", "fish eye")


def from_exif(lens_model=None, camera=None, hfov=None, width=None, height=None):
    """LENS_FIELDS from what EXIF-only sources give (Commons, Panoramax): a lens or camera named fisheye is an
    equidistant fisheye, its focal length taken from the hfov that the 35 mm focal length gave (realism.fov_from_f35
    computes it as if pinhole, which is right for the focal length in px); everything else is pinhole with unknown
    distortion (blank fields)."""
    text = " ".join(t for t in (lens_model, camera) if t).lower()
    if any(wd in text for wd in FISHEYE_WORDS):
        focal = ""
        if hfov and width and height:
            focal = round((float(width) / 2.0) / math.tan(math.radians(float(hfov)) / 2.0) / max(width, height), 6)
        return {"camera_type": "fisheye", "focal": focal, "k1": "", "k2": ""}
    return {"camera_type": "", "focal": "", "k1": "", "k2": ""}
