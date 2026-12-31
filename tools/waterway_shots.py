"""Pictures of the places on the water (docs/waterways.md): a clip list with cameras at a ship of each, for make_videos.py.

    python tools/waterway_shots.py istanbul_bosphorus suez_canal canal:delft --out shots.yaml      # needs the built maps
    python tools/make_videos.py render --all --file shots.yaml --fps 1 --no-encode --no-launch --port 2000
    python tools/waterway_shots.py --sheet logs --out docs/img/waterways.jpg istanbul_bosphorus canal:delft

For each place: the first ship under way (a boat for canal:<slug>) at the time she is nearest the map's middle, and two
cameras near her that look at her with the most buildings behind, from two sides. --sheet puts a frame of each place
into one captioned picture (--pick istanbul_bosphorus=2 for the second camera's).
"""
import argparse
import json
import math
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
T_FIRST, T_LAST = 12.0, 60.0        # trial seconds: when the picture may be taken (LATE_S where nobody sails by then)
LATE_S = 600.0
KEEP = 0.7                          # share of a frame's width and height that --sheet shows
KNOT = 0.514444


def along(pts, d):
    """The point d metres along a line, None past its end."""
    for a, b in zip(pts, pts[1:]):
        s = math.dist(a, b)
        if d <= s:
            return tuple(p + (q - p) * d / max(s, 1e-6) for p, q in zip(a, b))
        d -= s
    return None


def files(item):
    slug = item.split(":")[-1]
    return slug, ROOT / ("experiments/canals" if item.startswith("canal:") else "experiments/ports") / \
        (f"{slug}_boats.yaml" if item.startswith("canal:") else f"{slug}_ships.yaml")


def moment(fleet, geo, mid, last=T_LAST):
    """(t, ship, where) with a ship under way nearest the middle of the map, by the trial second `last`."""
    best = None
    for s in fleet:
        if not s.get("route"):
            continue
        pts = [geo.to_carla(*p) for p in s["route"]]
        for k in range(int(last - T_FIRST) // 4 + 1):
            t = T_FIRST + 4.0 * k
            run = t - s.get("start_s", 0.0) + s.get("advance_s", 0.0)
            at = along(pts, run * s["speed_kn"] * KNOT) if run > 0 else None
            if at and (best is None or math.dist(at, mid) < best[0]):
                best = (math.dist(at, mid), t, s, at)
    return best and best[1:]


def cameras(at, length, houses, small):
    """[(x, y, height)]: two spots round the ship with the most buildings behind her in view."""
    far, up = (max(16.0, 3.0 * length), 4.5) if small else (max(130.0, 1.25 * length), max(28.0, 0.22 * length))
    got = []
    for k in range(36):
        a = 2 * math.pi * k / 36
        x, y = at[0] + far * math.cos(a), at[1] + far * math.sin(a)
        if any(math.dist((x, y), h) < (12 if small else 25) for h in houses):
            continue
        n = 0.0
        for h in houses:
            d = math.dist(h, (x, y))
            if far * 1.1 < d < (260 if small else 900):
                turn = abs((math.atan2(h[1] - y, h[0] - x) - a - math.pi + math.pi) % (2 * math.pi) - math.pi)
                n += (turn < math.radians(35)) * (1.0 - d / 1200.0)
        got.append((n, a, x, y))
    got.sort(reverse=True)
    out = got[:1] + [g for g in got[1:] if abs((g[1] - got[0][1] + math.pi) % (2 * math.pi) - math.pi) > 1.0][:1]
    return [(x, y, up) for _, _, x, y in out]


def clip(item):
    from coupledcarla import shipmodel, smallcraft
    from coupledcarla.geo import Geo
    slug, path = files(item)
    e = yaml.safe_load(path.read_text())
    mdir = ROOT / "maps" / slug
    geo = Geo(mdir / "geo.net.xml")
    s, w, n, east = e["map"]["bbox"]
    mid, last = geo.to_carla((s + n) / 2, (w + east) / 2), T_LAST
    got = moment(e["ships"]["fleet"], geo, mid)
    while got is None and last < LATE_S:
        last += 30.0
        got = moment(e["ships"]["fleet"], geo, mid, last)
    if got is None:
        raise SystemExit(f"{item}: no ship under way in the first {LATE_S:.0f} s")
    t, ship, at = got
    small = ship["hull"] in smallcraft.CRAFT
    length = float((smallcraft.CRAFT[ship["hull"]] if small else shipmodel.preset(ship["hull"])).lpp)
    houses = [tuple(sum(q[i] for q in b["p"]) / len(b["p"]) for i in (0, 1))
              for b in json.loads((mdir / "buildings.json").read_text()) if b.get("p")]
    cams = []
    for i, (x, y, up) in enumerate(cameras(at, length, houses, small)):
        lat, lon = geo.to_latlon(x, y)
        la, lo = geo.to_latlon(*at)
        cams.append({"name": f"side{i + 1}", "kind": "tripod",
                     "at": {"lat": round(lat, 6), "lon": round(lon, 6), "height_m": up},
                     "look": {"lat": round(la, 6), "lon": round(lo, 6), "height_m": 1.0 if small else 8.0}})
    return {"name": f"water_{slug}", "title": e["city"]["name"], "place": f"{e['city']['name']}, {e['city']['country']}",
            "role": "cameras near the ship", "when": "midday", "agents": f"{ship['hull']} at {ship['speed_kn']} knots",
            "experiment": str(path.relative_to(ROOT)), "start_s": t, "duration_s": 3, "edit": "cut", "cameras": cams}


def sheet(items, work, out, pick, wide=640, cols=3):
    from PIL import Image, ImageDraw, ImageFont
    cells = []
    for it in items:
        slug, path = files(it)
        k = int(pick.get(slug, 1))
        runs = sorted(q for q in Path(work).glob(f"video_water_{slug}/*") if list(q.glob(f"film/side{k}/*.jpg")))
        shots = sorted(runs[-1].glob(f"film/side{k}/*.jpg")) if runs else []        # the last run's
        if not shots:
            print(f"{slug}: no frame")
            continue
        im = Image.open(shots[len(shots) // 2]).convert("RGB")
        cut = [round(q * (1 - KEEP) / 2) for q in im.size]          # the middle, where the ship is
        im = im.crop((cut[0], cut[1], im.width - cut[0], im.height - cut[1]))
        cells.append((im.resize((wide, round(im.height * wide / im.width))),
                      yaml.safe_load(path.read_text())["city"]["name"]))
        print(f"{slug}: {shots[len(shots) // 2]}")
    h, g = cells[0][0].height, 8
    rows = math.ceil(len(cells) / cols)
    page = Image.new("RGB", (cols * wide + (cols - 1) * g, rows * h + (rows - 1) * g), "white")
    try:                            # Pillow's own font has no letters such as the ı of Hisarı
        font = ImageFont.truetype("DejaVuSans.ttf", 20)
    except OSError:
        font = ImageFont.load_default(size=22)
    for i, (im, name) in enumerate(cells):
        d = ImageDraw.Draw(im, "RGBA")
        box = d.textbbox((14, 10), name, font=font)
        d.rectangle((box[0] - 8, box[1] - 6, box[2] + 8, box[3] + 6), fill=(0, 0, 0, 150))
        d.text((14, 10), name, font=font, fill="white")
        page.paste(im, ((i % cols) * (wide + g), (i // cols) * (h + g)))
    page.save(out, quality=86)
    print(f"{out}: {len(cells)} places")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("places", nargs="+", help="slugs of experiments/ports.yaml, canal:<slug> of canals.yaml")
    ap.add_argument("--out", required=True)
    ap.add_argument("--sheet", help="the logs folder of the rendered clips: write the picture instead of the clip list")
    ap.add_argument("--pick", action="append", default=[], help="slug=2: the second camera")
    args = ap.parse_args()
    if args.sheet:
        return sheet(args.places, args.sheet, args.out, dict(p.split("=") for p in args.pick))
    head = yaml.safe_load((ROOT / "experiments" / "videos" / "ships.yaml").read_text())["defaults"]
    head.pop("set", None)
    Path(args.out).write_text(yaml.safe_dump({"defaults": {**head, "time": "2026-06-17 11:00"},
                                              "clips": [clip(p) for p in args.places]}, sort_keys=False, allow_unicode=True))


if __name__ == "__main__":
    main()
