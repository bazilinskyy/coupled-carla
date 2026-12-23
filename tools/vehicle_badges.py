"""Check that no spawnable vehicle shows a maker's badge: a CARLA 1.0 content inventory against data/vehicle_badges.json.

    python tools/vehicle_badges.py check INV_DIR [--json]   # INV_DIR: tools/ue_vehicle_inventory.py's output
    python tools/vehicle_badges.py list                     # the table: every vehicle, its badges and fixes
    python tools/vehicle_badges.py names                    # blueprint id -> neutral display name
    python tools/vehicle_badges.py blank INV_DIR OUT_DIR      # the badge textures with their regions filled (PNG)
    python tools/vehicle_badges.py backup                    # the .uasset files a fix touches (Content-relative)

INV_DIR holds vehicle_inventory.json and tex/*.png (the textures, exported with --export all). The check flags
  UNCHECKED   a vehicle blueprint or parked-car mesh the table does not list (a new vehicle: look at it close up
              with tools/vehicle_closeups.py, then add it to the table, clean or with its badges)
  SUSPECT     a material, texture, mesh or component whose name says logo/badge/emblem/brand/decal/lettering and
              that the table does not account for
  SLOT        a badge slot the table says is neutralised that still shows its badge material
  TEXTURE     a badge region the table says is blanked whose pixels still vary (luma standard deviation over
              FLAT_STD: lettering or a roundel is still there), or whose texture was not exported
  HIDDEN      a badge part the table says is hidden that is visible in game
Exit 0 when nothing is flagged, 3 otherwise. Stdlib (+ PIL for TEXTURE checks).
"""
import argparse
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from coupledcarla import badges  # noqa: E402

SUSPECT = re.compile(r"(logo|badge|emblem|brand|decal|sticker|letter|lettering)", re.I)
MARK_CONTRAST = 40.0  # RGB distance between a mark's colour and the surface's (lettering is far above it)
MARKS_MAX = 0.03    # share of a region marks_mask may still find after the fix (inpainting leaves a few specks)
GREY_FROM = 12      # fill "grey": pixels whose channels differ by more have a colour to lose
FLAT_STD = 6.0      # luma standard deviation (0-255) of a blanked region; a badge or lettering is far above it


def leaf(path):
    return str(path or "").rsplit("/", 1)[-1].split(".")[0]


def effective_materials(comp):
    """The materials a mesh component draws, slot by slot (its overrides over the mesh's own)."""
    slots = [s.get("material") for s in comp.get("slots") or []]
    ov = comp.get("override_materials") or []
    return [ov[i] if i < len(ov) and ov[i] else m for i, m in enumerate(slots)]


def accounted(table_entry):
    """Asset leaves a table entry names (badge materials, textures, parts and their fixes)."""
    out = set()
    for b in table_entry.get("badges") or []:
        for k in ("asset", "material", "fix_material", "component", "mesh"):
            if b.get(k):
                out.add(leaf(b[k]))
    for a in table_entry.get("not_brand") or []:
        out.add(leaf(a))
    return out


def region_std(png, region):
    """Standard deviation of region (x0, y0, x1, y1 as fractions of the texture) of png, or None: of its luma, or of
    its alpha channel where that varies more (badges drawn in the alpha channel)."""
    try:
        from PIL import Image, ImageStat
    except ImportError:
        return None
    im = Image.open(png)
    w, h = im.size
    box = _box(region, w, h)
    sd = ImageStat.Stat(im.convert("L").crop(box)).stddev[0]
    if im.mode in ("RGBA", "LA"):
        sd = max(sd, ImageStat.Stat(im.getchannel("A").crop(box)).stddev[0])
    return sd


def region_left(png, region, fill="marks", marks_max=None):
    """Why region of png still shows a badge, or None: it varies (luma or alpha sd above FLAT_STD) and, with cv2 at
    hand (not for a "flat" fix), marks_mask still finds more than MARKS_MAX of it (a region that crosses UV
    islands varies but has no marks left)."""
    sd = region_std(png, region)
    if sd is None or sd <= FLAT_STD:
        return None
    if fill != "flat":
        left = marks_left(png, region)
        if left is not None:
            most = MARKS_MAX if marks_max is None else float(marks_max)
            return f"still has marks ({left:.0%} of it, luma sd {sd:.1f})" if left > most else None
    return f"still varies (luma sd {sd:.1f})"


def check(inv, tex_dir=None, table=None):
    """Problems [(code, vehicle, text)] of inventory `inv` (vehicle_inventory.json) against the badge table."""
    table = badges.vehicles() if table is None else table
    probs = []
    shared = table.get("_shared") or {}
    shared_ok = accounted(shared)
    names = {}
    for bid, e in sorted((inv.get("blueprints") or {}).items()):
        names[bid] = [c for c in e.get("components") or []]
    for mp, e in sorted((inv.get("parked") or {}).items()):
        names[mp] = [{"name": leaf(mp), "mesh": mp, "slots": e.get("slots") or [], "override_materials": []}]
    mats = inv.get("materials") or {}
    for vid, comps in names.items():
        entry = table.get(vid)
        if entry is None and "_Glass_Parked" in vid:
            entry = table.get(vid.replace("_Glass_Parked.", "_Parked.").replace("_Glass_Parked", "_Parked"))
        if entry is None:
            probs.append(("UNCHECKED", vid, "not in data/vehicle_badges.json: film it close up and list it"))
            continue
        ok = accounted(entry) | shared_ok
        drawn = set()
        for c in comps:
            for m in effective_materials(c):
                if m:
                    drawn.add(m)
            # a slot named after its badge ("BMWLogo") is accounted for when the table lists the badge's material
            ok |= {leaf(sl.get("slot")) for sl in c.get("slots") or [] if leaf(sl.get("material")) in ok}
            for thing in [c.get("name"), c.get("mesh")] + [s.get("slot") for s in c.get("slots") or []]:
                if thing and SUSPECT.search(leaf(thing)) and leaf(thing) not in ok:
                    probs.append(("SUSPECT", vid, f"{leaf(thing)} (component {c.get('name')})"))
        for m in sorted(drawn):
            info = mats.get(m) or {}
            texs = list((info.get("textures") or {}).values()) + list(info.get("used_textures") or [])
            for t in [m] + texs:
                if t and SUSPECT.search(leaf(t)) and leaf(t) not in ok:
                    probs.append(("SUSPECT", vid, f"{leaf(t)} (drawn through {leaf(m)})"))
        for b in entry.get("badges") or []:
            where, fix = b.get("where"), b.get("fix")
            if not fix or fix == "none":
                continue
            if where == "slot":
                bad = leaf(b.get("material"))
                for c in comps:
                    if b.get("component") and c.get("name") != b["component"]:
                        continue
                    for i, m in enumerate(effective_materials(c)):
                        if leaf(m) == bad and (b.get("slot") is None or b["slot"] in (i, (c.get("slots") or [{}])[i]
                                                                                       .get("slot"))):
                            probs.append(("SLOT", vid, f"{c.get('name')} slot {i} still draws {bad}"))
            elif where == "component":
                for c in comps:
                    if c.get("name") == b.get("component") and c.get("visible", True) and \
                            not c.get("hidden_in_game", False):
                        probs.append(("HIDDEN", vid, f"{c.get('name')} is still visible"))
            elif where == "texture" and tex_dir is not None:
                png = Path(tex_dir) / (leaf(b.get("asset")) + ".png")
                if not png.exists():
                    probs.append(("TEXTURE", vid, f"{png.name} not exported"))
                    continue
                for r in b.get("regions") or []:
                    why = region_left(png, r, b.get("fill", "marks"), b.get("marks_max"))
                    if why:
                        probs.append(("TEXTURE", vid, f"{png.name} region {r} {why}"))
    # a badge the shared entry lists (a texture several vehicles draw: wheel caps) is checked once
    for b in shared.get("badges") or []:
        if b.get("where") == "texture" and b.get("fix") not in (None, "none") and tex_dir is not None:
            png = Path(tex_dir) / (leaf(b.get("asset")) + ".png")
            for r in b.get("regions") or []:
                why = region_left(png, r, b.get("fill", "marks"), b.get("marks_max")) if png.exists() else None
                if why:
                    probs.append(("TEXTURE", "_shared", f"{png.name} region {r} {why}"))
    # problems once each, in order
    seen, out = set(), []
    for p in probs:
        if p not in seen:
            seen.add(p)
            out.append(p)
    return out


def fixes(table=None):
    """Every badge entry with a fix: [(vehicle, entry)] (the _shared entry's too)."""
    table = badges.vehicles() if table is None else table
    return [(vid, b) for vid, e in sorted(table.items()) for b in e.get("badges") or []
            if b.get("fix") and b.get("fix") != "none"]


def ring_fill(px, w, h, region, margin=0.35):
    """The fill colour of a region: per channel median of the ring round it (margin: its size times this)."""
    x0, y0, x1, y1 = (int(region[0] * w), int(region[1] * h), int(region[2] * w), int(region[3] * h))
    mx, my = max(2, int((x1 - x0) * margin)), max(2, int((y1 - y0) * margin))
    ring = []
    for y in range(max(0, y0 - my), min(h, y1 + my)):
        for x in range(max(0, x0 - mx), min(w, x1 + mx)):
            if not (x0 <= x < x1 and y0 <= y < y1):
                ring.append(px[x, y])
    if not ring:
        return None
    if isinstance(ring[0], int):
        return sorted(ring)[len(ring) // 2]
    return tuple(sorted(c[i] for c in ring)[len(ring) // 2] for i in range(len(ring[0])))


def region_median(px, w, h, region):
    """Per channel median of a region."""
    x0, y0, x1, y1 = _box(region, w, h)
    vals = [px[x, y] for y in range(y0, y1) for x in range(x0, x1)]
    if isinstance(vals[0], int):
        return sorted(vals)[len(vals) // 2]
    return tuple(sorted(c[i] for c in vals)[len(vals) // 2] for i in range(len(vals[0])))


def _box(r, w, h):
    return (int(r[0] * w), int(r[1] * h), max(int(r[0] * w) + 1, int(r[2] * w)), max(int(r[1] * h) + 1, int(r[3] * h)))


def marks_mask(a, box, k=4):
    """Mask (uint8, the box's size) of the marks inside box of image array a (all its channels, alpha too): the
    box's colours quantised to k,
    and every connected patch of one colour that does not touch the box's edge is a mark (letters, a roundel, a
    badge's plate), while the patches that reach the edge are the surface round it (the paint, a tyre, the next UV
    island). Needs cv2 and numpy."""
    import cv2
    import numpy as np
    x0, y0, x1, y1 = box
    sub = a[y0:y1, x0:x1]
    # all channels: some badges are drawn only in the alpha channel (the material blends a decal colour with it)
    sub = sub if sub.ndim == 3 else sub[..., None]
    hh, ww = sub.shape[:2]
    mask = np.zeros((hh, ww), np.uint8)
    if hh < 3 or ww < 3:
        return mask
    data = sub.reshape(-1, sub.shape[2]).astype(np.float32)
    k = max(2, min(k, len(np.unique(data, axis=0))))
    crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 20, 1.0)
    cv2.setRNGSeed(1)
    _c, labels, centres = cv2.kmeans(data, k, None, crit, 3, cv2.KMEANS_PP_CENTERS)
    # colours closer than MARK_CONTRAST are one colour (soft edges, inpainted gradients are not marks)
    group = list(range(k))
    for i in range(k):
        for j in range(i):
            if np.linalg.norm(centres[i] - centres[j]) < MARK_CONTRAST:
                gi, gj = group[i], group[j]
                group = [gj if g == gi else g for g in group]
    labels = np.array(group)[labels.reshape(hh, ww)]
    least = max(4, int(0.0005 * hh * ww))
    for lab in sorted(set(group)):
        n, comp, stats, _ = cv2.connectedComponentsWithStats((labels == lab).astype(np.uint8), connectivity=8)
        edge = set(np.unique(np.concatenate([comp[0], comp[-1], comp[:, 0], comp[:, -1]])).tolist())
        for c in range(1, n):
            if c not in edge and stats[c, cv2.CC_STAT_AREA] >= least:
                mask[comp == c] = 255
    return mask


def marks_left(png, region):
    """Share of region (fractions) of png that marks_mask still finds, or None without cv2."""
    try:
        import numpy as np
        from PIL import Image
    except ImportError:
        return None
    try:
        import cv2  # noqa: F401
    except ImportError:
        return None
    im = Image.open(png)
    a = np.array(im if im.mode in ("L", "RGB", "RGBA") else im.convert("RGBA"))
    h, w = a.shape[:2]
    m = marks_mask(a, _box(region, w, h))
    return float((m > 0).mean()) if m.size else 0.0


def clone(a, boxes, corner, rim=0.06):
    """Image array a with the piece of the same size at corner (x, y) laid over each box: its tones shifted by the
    difference of the two rims' medians, blended in over the outer rim (a share of the box's shorter side). In order: a later
    box may cover the seam between two before it."""
    import numpy as np
    out = a.astype(np.float32)
    out = out if out.ndim == 3 else out[..., None]
    src = out.copy()
    for (x0, y0, x1, y1) in boxes:
        hh, ww = y1 - y0, x1 - x0
        piece, under = src[corner[1]:corner[1] + hh, corner[0]:corner[0] + ww], out[y0:y1, x0:x1].copy()
        if piece.shape != under.shape:
            raise ValueError(f"the clean piece at {corner} runs off the texture ({ww}x{hh})")
        r = max(2, int(rim * min(hh, ww)))
        yy, xx = np.mgrid[0:hh, 0:ww]
        edge = np.minimum(np.minimum(yy, hh - 1 - yy), np.minimum(xx, ww - 1 - xx))
        ring = edge < r
        shift = np.median(under[ring], axis=0) - np.median(piece[ring], axis=0)
        k = np.clip((edge + 1) / r, 0, 1)[..., None]
        out[y0:y1, x0:x1] = under * (1 - k) + (piece + shift) * k
    out = np.clip(out + 0.5, 0, 255).astype(np.uint8)
    return out if a.ndim == 3 else out[..., 0]


def blank(src_png, regions, dst_png, margin=0.35, fill="marks", mask_png=None, sample=None):
    """src_png with the badges in each region (fractions x0, y0, x1, y1) painted over, with OpenCV's Telea
    inpainting carrying the surrounding colours in. fill "marks": only the marks inside the region (marks_mask,
    grown by 2 px), so UV islands that cross it stay as they are; "inpaint": the whole region; "flat" (also the
    fallback without cv2): the per-channel median of the ring round the region (margin times its size).
    mask_png: look for the marks in this image instead (a badge's base colour, for its normal and ORM maps, where
    the same letters stand out less). sample: a region whose median colour fills "flat" ones (a badge that touches
    another UV island, whose ring would not be the surface under it); for fill "clone" the top left corner of a
    clean piece of the same surface, which is laid over the region (tones matched at the rim, soft edge): large
    marks on a worn surface, where inpainting shows. fill "nearest": the marks take the nearest colour (a mark
    across the edge of two UV islands, which stays sharp). fill "grey": the region's coloured pixels lose their
    colour and keep their shade (a blank oval in a maker's blue)."""
    from PIL import Image
    im = Image.open(src_png)
    im.load()
    w, h = im.size
    boxes = [_box(r, w, h) for r in regions]
    cv2 = None
    if fill in ("marks", "inpaint", "nearest", "clone"):
        try:
            import cv2  # noqa: F811
            import numpy as np
        except ImportError:
            cv2 = None
    if fill == "grey":
        px = im.load()
        for (x0, y0, x1, y1) in boxes:
            for y in range(y0, y1):
                for x in range(x0, x1):
                    r, g, b = px[x, y][:3]
                    if max(r, g, b) - min(r, g, b) > GREY_FROM:
                        px[x, y] = (round(0.3 * r + 0.59 * g + 0.11 * b),) * 3 + tuple(px[x, y][3:])
    elif cv2 is not None and fill == "clone":
        im = Image.fromarray(clone(np.array(im if im.mode in ("L", "RGB", "RGBA") else im.convert("RGBA")), boxes,
                                   (int(sample[0] * w), int(sample[1] * h))))
    elif cv2 is not None:
        a = np.array(im if im.mode in ("L", "RGB", "RGBA") else im.convert("RGBA"))
        mask = np.zeros((h, w), np.uint8)
        look = a
        if mask_png and fill != "inpaint":
            base = Image.open(mask_png)
            look = np.array((base if base.mode in ("L", "RGB", "RGBA") else base.convert("RGBA")).resize((w, h)))
        for (x0, y0, x1, y1) in boxes:
            if fill != "inpaint":
                mask[y0:y1, x0:x1] |= marks_mask(look, (x0, y0, x1, y1))
            else:
                mask[y0:y1, x0:x1] = 255
        if fill != "inpaint":   # marks grown by 2 px (their soft edges), still inside their boxes
            inside = np.zeros_like(mask)
            for (x0, y0, x1, y1) in boxes:
                inside[y0:y1, x0:x1] = 255
            mask = cv2.dilate(mask, np.ones((5, 5), np.uint8)) & inside
        # at most 12 px: the time grows with its square (a 400 px bottle took minutes) and more shows no difference
        rad = min(12, max(3, int(0.08 * max(min(x1 - x0, y1 - y0) for x0, y0, x1, y1 in boxes))))
        if fill == "nearest":
            _d, near = cv2.distanceTransformWithLabels(mask, cv2.DIST_L2, 5, labelType=cv2.DIST_LABEL_PIXEL)
            at = np.zeros(int(near.max()) + 1, int)
            clean = np.flatnonzero(mask == 0)
            at[near.reshape(-1)[clean]] = clean
            out = a.reshape(h * w, -1)[at[near.reshape(-1)]].reshape(a.shape)
        elif a.ndim == 2:
            out = cv2.inpaint(a, mask, rad, cv2.INPAINT_TELEA)
        else:
            out = a.copy()
            out[..., :3] = cv2.inpaint(np.ascontiguousarray(a[..., :3]), mask, rad, cv2.INPAINT_TELEA)
            if a.shape[2] == 4:
                out[..., 3] = cv2.inpaint(np.ascontiguousarray(a[..., 3]), mask, rad, cv2.INPAINT_TELEA)
        im = Image.fromarray(out)
    else:
        px = im.load()
        for r, (x0, y0, x1, y1) in zip(regions, boxes):
            col = ring_fill(px, w, h, r, margin) if sample is None else region_median(px, w, h, sample)
            if col is None:
                continue
            for y in range(y0, y1):
                for x in range(x0, x1):
                    px[x, y] = col
    Path(dst_png).parent.mkdir(parents=True, exist_ok=True)
    im.save(dst_png)
    return dst_png


def content_file(game_path):
    """/Game/Carla/X/Y.Y -> Carla/X/Y.uasset (relative to the project's Content folder)."""
    p = str(game_path).split(".")[0]
    return p.replace("/Game/", "", 1) + ".uasset" if p.startswith("/Game/") else None


def touched(table=None):
    """The Content-relative .uasset files the fixes change (textures, blueprints, parked meshes)."""
    out = set()
    for vid, b in fixes(table):
        if b["where"] == "texture":
            out.update(content_file(t) for t in [b["asset"]] + list(b.get("maps") or []))
        elif b["where"] == "mesh":
            out.add(content_file(b["asset"]))
        elif b.get("blueprint"):
            out.add(content_file(b["blueprint"]))
        elif vid.startswith("/Game/"):
            out.add(content_file(vid))
    return sorted(x for x in out if x)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("check")
    c.add_argument("inv_dir")
    c.add_argument("--json", action="store_true")
    sub.add_parser("list")
    sub.add_parser("names")
    bl = sub.add_parser("blank")
    bl.add_argument("inv_dir")
    bl.add_argument("out_dir")
    sub.add_parser("backup")
    a = ap.parse_args(argv)
    if a.cmd == "backup":
        print("\n".join(touched()))
        return 0
    if a.cmd == "blank":
        # every texture once, from the inventory's export: a badge's base colour and its other maps (normal, ORM:
        # an embossed badge stays in the normal map otherwise), each region with its entry's ring
        work = {}
        for _vid, b in fixes():
            if b["where"] == "texture":
                how = (float(b.get("ring", 0.35)), b.get("fill", "marks"), tuple(b.get("sample") or ()),
                       b["asset"] if b.get("marks_of") == "asset" else "")
                for t in [b["asset"]] + list(b.get("maps") or []):
                    for r in b.get("regions") or []:
                        if (r, how) not in work.setdefault(leaf(t), []):
                            work[leaf(t)].append((r, how))
        for name, rs in sorted(work.items()):
            src = Path(a.inv_dir) / "tex" / f"{name}.png"
            if not src.exists():
                print(f"MISSING {src}")
                continue
            dst = Path(a.out_dir) / f"{name}.png"
            cur = src
            for how in dict.fromkeys(h for _r, h in rs):   # in the table's order
                ring, fill, sample, base = how
                cur = blank(cur, [r for r, h in rs if h == how], dst, ring, fill,
                            Path(a.inv_dir) / "tex" / f"{leaf(base)}.png" if base else None, sample or None)
            print(dst)
        return 0
    if a.cmd == "names":
        for vid in sorted(badges.vehicles()):
            if vid.startswith("vehicle."):
                print(f"{vid}\t{badges.display_name(vid)}")
        return 0
    if a.cmd == "list":
        for vid, e in sorted(badges.vehicles().items()):
            if vid.startswith("_"):
                continue
            bs = e.get("badges") or []
            print(f"{vid}  [{e.get('display', '')}]  " + ("clean" if not bs else f"{len(bs)} badge(s)"))
            for b in bs:
                print(f"    {b.get('where')}: {leaf(b.get('asset') or b.get('material') or b.get('component'))}"
                      f" - {b.get('what', '')} -> {b.get('fix', 'NOT FIXED')}")
        return 0
    d = Path(a.inv_dir)
    inv = json.loads((d / "vehicle_inventory.json").read_text(encoding="utf-8"))
    probs = check(inv, d / "tex")
    if a.json:
        print(json.dumps([{"code": p[0], "vehicle": p[1], "text": p[2]} for p in probs], indent=1))
    else:
        for p in probs:
            print("  ".join(p))
        n = len(inv.get("blueprints") or {}) + len(inv.get("parked") or {})
        print(f"{n} vehicles and parked meshes checked, {len(probs)} problem(s)")
    return 3 if probs else 0


if __name__ == "__main__":
    sys.exit(main())
