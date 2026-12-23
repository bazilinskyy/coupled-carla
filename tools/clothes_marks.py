"""Prints, emblems and embossed marks off the clothes of CARLA 1.0's walkers and riders (data/clothes_marks.json).

    python tools/clothes_marks.py list                        # the table: texture, mark, how it goes
    python tools/clothes_marks.py blank TEX_DIR OUT_DIR       # TEX_DIR/<name>.png (the editor's own export) painted
                                                              # over -> OUT_DIR/<name>.png and OUT_DIR/manifest.json
    python tools/clothes_marks.py check TEX_DIR               # exit 3 when a mark is still in an export of the content
    python tools/clothes_marks.py backup                      # the .uasset files it touches (Content-relative)

tools/ue_clothes_marks.py exports the textures (--export) and puts the painted ones back. Each mark is painted over in
the base colour and in the texture's other maps (normal, occlusion-roughness, mask): a logo taken out of the colour
alone stays in the cloth as an embossed shape. Fills are tools/vehicle_badges.blank's; "plain" gives one colour to
the inside of a polygon and draws the laces over it anew (a printed shoe becomes a plain one); "recolour" gives a
garment of one colour another one (a shirt that shows through a jacket).
"""
import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(1, str(ROOT / "tools"))
DATA = ROOT / "coupledcarla" / "data" / "clothes_marks.json"
SUFFIX = {"n": ("n",), "orm": ("orm", "orma", "orme")}     # a map's names in CARLA's texture sets
LEFT = 60.0       # sum of RGB differences that painting over a mark still makes on a pixel that shows it
LEFT_MAX = 0.02   # share of a mark's region that may change so once it is gone


def table():
    return json.loads(DATA.read_text(encoding="utf-8"))["textures"]


def leaf(asset):
    return asset.rsplit("/", 1)[-1].split(".")[0]


def maps_of(entry, names=None):
    """Asset paths of the entry's other maps. names: the texture names that exist (None: every candidate)."""
    folder, base = entry["asset"].rsplit("/", 1)[0], leaf(entry["asset"])
    out = []
    for m in entry.get("maps") or []:
        cands = [f"{base[:-2]}_{s}" for s in SUFFIX[m]] if m in SUFFIX else [m]
        out += [f"{folder}/{c}.{c}" for c in cands if names is None or c in names]
    return out


def work(names=None):
    """{asset: [(mark, is_base_colour)]} of everything to paint."""
    out = {}
    for e in table():
        maps = maps_of(e, names)
        for m in e["marks"]:
            if m.get("base", True):
                out.setdefault(e["asset"], []).append((m, True))
            for t in (maps if m.get("maps") is None else maps_of(dict(e, maps=m["maps"]), names)):
                out.setdefault(t, []).append((m, False))
    return out


def plain(png, m, dst):
    """The print within the mark's polygon in one colour, with the laces over it drawn anew."""
    from PIL import Image, ImageDraw
    im = Image.open(png)
    im.load()
    w, h = im.size
    alpha = im.getchannel("A") if im.mode == "RGBA" else None
    im = im.convert("RGB")
    d = ImageDraw.Draw(im)
    d.polygon([(x * w, y * h) for x, y in m["polygon"]], fill=tuple(m["colour"]))
    for x0, y0, x1, y1, wide in m["laces"]:
        d.line([(x0 * w, y0 * h), (x1 * w, y1 * h)], fill=tuple(m["lace_colour"]), width=round(wide * w))
    if alpha is not None:
        im.putalpha(alpha)
    im.save(dst)


def recolour(png, m, dst):
    """The region's pixels whose strongest channel is that of m["from"] in m["colour"], their light and dark kept."""
    import numpy as np
    from PIL import Image
    im = Image.open(png)
    im.load()
    alpha = im.getchannel("A") if im.mode == "RGBA" else None
    a = np.array(im.convert("RGB")).astype(float)
    h, w = a.shape[:2]
    x0, y0, x1, y1 = m["region"]
    box = a[int(y0 * h):int(y1 * h), int(x0 * w):int(x1 * w)]
    k = int(np.argmax(m["from"]))
    hit = box[..., k] > np.delete(box, k, axis=-1).max(-1) + 5
    if hit.any():
        light = box[..., k][hit]
        box[hit] = np.clip(light[:, None] / light.mean() * np.array(m["colour"], float), 0, 255)
    im = Image.fromarray(a.round().astype("uint8"))
    if alpha is not None:
        im.putalpha(alpha)
    im.save(dst)


def blank(tex_dir, out_dir):
    """Paints every mark; returns the manifest {asset: png name}."""
    from vehicle_badges import blank as paint
    tex, out = Path(tex_dir), Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    names = {p.stem for p in tex.glob("*.png")}
    done = {}
    for asset, marks in work(names).items():
        src = tex / f"{leaf(asset)}.png"
        if not src.exists():
            print(f"MISSING {src}")
            continue
        dst = out / src.name
        cur = src
        for m, base in marks:
            if m["fill"] == "plain":
                plain(cur, m, dst)
            elif m["fill"] == "recolour":
                recolour(cur, m, dst)
            elif not base and m.get("weave") and leaf(asset).endswith("_n"):
                paint(cur, [m["region"]], dst, fill="clone", sample=m["weave"])
            else:
                # the other maps hold the mark's outline only: the whole region is carried over from its rim
                paint(cur, [m["region"]], dst, fill=m["fill"] if base else "inpaint")
            cur = dst
        done[asset] = dst.name
        print(dst)
    (out / "manifest.json").write_text(json.dumps(done, indent=1) + "\n", encoding="utf-8")
    return done


def left(png, m):
    """Share of the mark's region that painting it over would still change by more than LEFT: what is left of it."""
    import tempfile
    import numpy as np
    from PIL import Image
    from vehicle_badges import blank as paint
    with tempfile.TemporaryDirectory() as tmp:
        dst = Path(tmp) / "after.png"
        if m["fill"] == "plain":
            plain(png, m, dst)
        elif m["fill"] == "recolour":
            recolour(png, m, dst)
        else:
            paint(png, [m["region"]], dst, fill="marks")
        a, b = (np.array(Image.open(p).convert("RGBA").convert("RGB")).astype(int) for p in (png, dst))
    h, w = a.shape[:2]
    x0, y0, x1, y1 = m["region"]
    box = np.s_[int(y0 * h):int(y1 * h), int(x0 * w):int(x1 * w)]
    return float((np.abs(a[box] - b[box]).sum(-1) > LEFT).mean())


def check(tex_dir):
    """[(texture, what, share still marked)] of the marks an export of the content still shows."""
    names = {p.stem for p in Path(tex_dir).glob("*.png")}
    out = []
    for asset, marks in work(names).items():
        png = Path(tex_dir) / f"{leaf(asset)}.png"
        for m, base in marks:
            if not png.exists():
                out.append((leaf(asset), m["what"], None))
            elif base:
                share = left(png, m)
                if share > LEFT_MAX:
                    out.append((leaf(asset), m["what"], round(share, 3)))
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("list")
    sub.add_parser("backup")
    b = sub.add_parser("blank")
    b.add_argument("tex_dir")
    b.add_argument("out_dir")
    c = sub.add_parser("check")
    c.add_argument("tex_dir")
    a = ap.parse_args(argv)
    if a.cmd == "list":
        for e in table():
            for m in e["marks"]:
                print(f"{leaf(e['asset'])}: {m['what']}{' [real]' if m['real'] else ''} -> {m['fill']}")
    elif a.cmd == "backup":
        print("\n".join(sorted(t.split(".")[0].replace("/Game/", "", 1) + ".uasset" for t in work())))
    elif a.cmd == "blank":
        blank(a.tex_dir, a.out_dir)
    else:
        bad = check(a.tex_dir)
        for name, what, share in bad:
            print(f"{name}: {what}: " + ("not exported" if share is None else f"{share:.0%} of the region still shows it"))
        print(f"{len(bad)} mark(s) left")
        return 3 if bad else 0
    return 0


if __name__ == "__main__":
    sys.exit(main())
