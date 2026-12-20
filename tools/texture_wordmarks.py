"""Find makers' word marks (FORD, KIA, NISSAN, SKYLINE ...) in exported vehicle textures with tesseract OCR.

    python tools/texture_wordmarks.py TEX_DIR [names ...] [--out wordmarks.json] [--jobs 16] [--size 2048]

Each texture (PNG, tools/ue_vehicle_inventory.py --export) is read in all eight orientations (UV islands are often
turned or mirrored) at --size px; every OCR word that is, or nearly is, one of MARKS is reported with its box as
fractions of the texture (x0, y0, x1, y1, unrotated), ready for data/vehicle_badges.json's "regions" (pad it a
little). Graphic badges without letters (ovals, roundels, wings) need eyes: tools/vehicle_closeups.py.
Needs the tesseract command and PIL.
"""
import argparse
import difflib
import json
import os
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

MARKS = ["FORD", "LINCOLN", "MKZ", "KIA", "NIRO", "MINI", "COOPER", "DODGE", "CHARGER", "NISSAN", "PATROL",
         "SKYLINE", "CARLA", "MERCEDES", "BENZ", "SPRINTER", "TESLA", "BMW", "AUDI", "CHEVROLET", "IMPALA",
         "MUSTANG", "FUSO", "MITSUBISHI", "ROSA", "HARLEY", "DAVIDSON", "KAWASAKI", "NINJA", "YAMAHA", "VESPA",
         "PIAGGIO", "GAZELLE", "DIAMONDBACK", "GOODYEAR", "MICHELIN", "PIRELLI", "BRIDGESTONE", "CONTINENTAL",
         "EAGLE", "TOYOTA", "PRIUS", "SEAT", "CITROEN", "VOLKSWAGEN", "ACTROS", "CARLACOLA", "COLA", "KAWA"]


def match(word):
    w = "".join(c for c in word.upper() if c.isalnum())
    if len(w) < 3:
        return None
    for m in MARKS:
        if w == m or (len(m) >= 5 and difflib.SequenceMatcher(None, w, m).ratio() >= 0.8) or \
                (len(w) >= 5 and m in w):
            return m
    return None


def orient(im, k):
    """Orientation k (0-7): rotations by 90 deg, then mirrored."""
    from PIL import Image
    out = im.transpose(Image.FLIP_LEFT_RIGHT) if k >= 4 else im
    return out.rotate(90 * (k % 4), expand=True)


def unmap(box, k, w, h):
    """A box in orientation k's image (w, h: the oriented size) back to fractions of the original texture."""
    x0, y0, x1, y1 = box
    pts = [(x0, y0), (x1, y1)]
    out = []
    for x, y in pts:
        # undo the counter-clockwise rotation by 90 * r
        ww, hh = w, h
        for _ in range(k % 4):
            x, y = hh - y, x          # inverse of PIL's rotate(90) (counter-clockwise), with the oriented size
            ww, hh = hh, ww
        if k >= 4:
            x = ww - x
        out.append((x / ww, y / hh))
    (ax, ay), (bx, by) = out
    return [round(min(ax, bx), 4), round(min(ay, by), 4), round(max(ax, bx), 4), round(max(ay, by), 4)]


def ocr(png, size):
    from PIL import Image
    im = Image.open(png).convert("L")
    im.thumbnail((size, size))
    hits = []
    with tempfile.TemporaryDirectory() as td:
        for k in range(8):
            o = orient(im, k)
            p = os.path.join(td, f"o{k}.png")
            o.save(p)
            r = subprocess.run(["tesseract", p, "-", "--psm", "11", "tsv"], capture_output=True, text=True)
            for line in r.stdout.splitlines()[1:]:
                f = line.split("\t")
                if len(f) < 12 or not f[11].strip():
                    continue
                m = match(f[11])
                if m and float(f[10]) >= 30:
                    x, y, bw, bh = (int(v) for v in f[6:10])
                    hits.append({"mark": m, "word": f[11], "conf": float(f[10]), "orient": k,
                                 "region": unmap((x, y, x + bw, y + bh), k, o.width, o.height)})
    return hits


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("tex_dir")
    ap.add_argument("names", nargs="*", help="texture names (default: every *_d.png)")
    ap.add_argument("--out", default="wordmarks.json")
    ap.add_argument("--jobs", type=int, default=16)
    ap.add_argument("--size", type=int, default=2048)
    a = ap.parse_args(argv)
    d = Path(a.tex_dir)
    pngs = [d / f"{n}.png" for n in a.names] if a.names else sorted(d.glob("*_d.png"))
    with ThreadPoolExecutor(a.jobs) as ex:
        res = dict(zip((p.stem for p in pngs), ex.map(lambda p: ocr(p, a.size), pngs)))
    res = {k: v for k, v in res.items() if v}
    Path(a.out).write_text(json.dumps(res, indent=1))
    for k, v in res.items():
        print(k, sorted({h["mark"] for h in v}))
    return 0


if __name__ == "__main__":
    sys.exit(main())
