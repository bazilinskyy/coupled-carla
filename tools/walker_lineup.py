"""Close-up check of walker blueprints on a running CARLA server: a contact sheet plus a dark-blob test on the head.

    python tools/walker_lineup.py --port 2000 --out OUT 0100 0101 ... 0015 0030 [--map Town10HD_Opt] [--ref 0015,0030]

Each walker.pedestrian.<id> is spawned standing on one walkable spot of the loaded level (navigation mesh), 3.5 m in
front of two cameras at eye height in daylight: a front view and a three-quarter back view (135 degrees round; hair
cards and grooms show best from behind). The spot is picked with World.cast_ray so nothing stands between the cameras
and the walker and nothing hangs over it. Every camera has a semantic twin, so the walker's own pixels are known
(tag 12, pedestrian, as the realism scoring sees them).

Head test (cheap, per view, from the walker's pixels and the empty spot rendered just before its spawn):
  head_width_m   widest row of the walker within 0.20 m of its top (a head with hair: about 0.16-0.26 m);
                 head_width_ratio: the same over the walker's bounding box height
  height_ratio   the walker's height in the image over its bounding box height (hair or a groom floating over the
                 head makes it taller)
  head_dark      share of very dark pixels (luma < 30) of the walker's top 0.25 m (reported only: black hair is dark
                 too; --ref names stock walkers whose largest value is reported beside it)
  loose_dark_cm2 dark pixels round the head that are NOT tagged pedestrian but went dark when the walker came (a groom
                 or card the segmentation misses; the walker's own shadow on a wall behind could count too)
  walker_tag     the commonest semantic tag of the walker's pixels (12 expected; CARLA tags a skeletal mesh by the
                 folder of its physics asset, so a walker without one is 0, unlabelled, in every semantic image)
Without pedestrian-tagged pixels the walker's pixels are what changed against the empty spot (its shadow included:
then no height_ratio and no loose_dark_cm2). A view is flagged when head_width_ratio > 0.155, height_ratio > 1.08,
loose_dark_cm2 > 100 or under half of its pixels are tagged pedestrian (LIMITS: calibrated on the pkg45 package, whose
imported walkers carry the donor's dark afro puffs above every head, against the fixed content). A flag means: look
at the sheet.

Writes OUT/<id>_front.jpg, OUT/<id>_back.jpg (+ _sem.png: the semantic tags), OUT/empty_front.png, OUT/empty_back.png,
OUT/lineup.json (spot, cameras, per walker metrics and flags) and OUT/lineup_sheet.jpg (one row per walker: front,
back, both heads enlarged). --rescore runs the head test again on OUT's saved frames without a server.
Restores the world's settings and weather afterwards. Exit 0: all spawned, none flagged; 3: flags; 2: spawn failures.
"""
import argparse
import json
import math
import queue
import sys
import time
from pathlib import Path

PEDESTRIAN = 12          # CARLA 0.9.14+ / 1.0 semantic tags
SKY = 11
DIST_M = 3.5             # camera to walker
CAM_Z = 1.5              # camera height over the walker's ground
AIM_Z = 1.0              # the camera looks at this height on the walker
BACK_DEG = 135.0         # the second camera, round the walker from the front one
FOV = 45.0
SIZE = (1200, 1600)      # w, h (portrait)
# calibrated 2026-12-12 on win5090 (Town10HD_Opt): fixed walkers (12 imported + 0015/0030/0048, editor and pkg49)
# head_width_ratio <= 0.142, loose_dark_cm2 <= 0.5; the pkg45 package's blob walkers (afro puffs of the donor's groom)
# head_width_ratio >= 0.173 (0107 the girl, 0105) in their worse view, 0101's untagged groom 148-226 cm2
LIMITS = {"head_width_ratio": 0.155, "height_ratio": 1.08, "loose_dark_cm2": 100.0, "tagged_share": 0.5}
DARK = 30                # luma of a "very dark" pixel
TOP_M = 0.25             # head region: the walker's top 0.25 m
WIDTH_TOP_M = 0.20


def luma(rgb):
    import numpy as np
    rgb = np.asarray(rgb, dtype=np.float32)
    return 0.299 * rgb[..., 0] + 0.587 * rgb[..., 1] + 0.114 * rgb[..., 2]


def m_per_px(width_px, fov_deg, dist_m):
    """Metres per pixel at dist_m along the view axis of a pinhole camera of horizontal fov fov_deg."""
    f = width_px / (2.0 * math.tan(math.radians(fov_deg) / 2.0))
    return dist_m / f


def walker_box(size=SIZE, fov=FOV, dist=DIST_M, cam_z=CAM_Z, aim_z=AIM_Z, half_w=0.6, z0=-0.1, z1=2.4):
    """(c0, r0, c1, r1): the pixels where a walker standing at dist can be (half_w m either side, z0 to z1 m over its
    ground, 0.5 m deep), for the lineup camera looking at aim_z."""
    w, h = size
    f = w / (2.0 * math.tan(math.radians(fov) / 2.0))
    p = -math.atan2(cam_z - aim_z, dist)
    cols, rows = [], []
    for d in (dist - 0.5, dist + 0.5):
        for z in (z0, z1):
            for x in (-half_w, half_w):
                depth = d * math.cos(p) + (z - cam_z) * math.sin(p)
                up = -d * math.sin(p) + (z - cam_z) * math.cos(p)
                cols.append(w / 2.0 + f * x / depth)
                rows.append(h / 2.0 - f * up / depth)
    return (max(0, int(min(cols))), max(0, int(min(rows))), min(w, int(math.ceil(max(cols)))),
            min(h, int(math.ceil(max(rows)))))


def walker_mask(tags, rgb, empty_rgb, empty_tags=None, box=None):
    """The walker's pixels of one view: (mask, source, walker_tag, tagged_share). source "semantic" when the
    semantic camera tags at least 50 pixels pedestrian, else "diff": what changed against the empty spot rendered just
    before the spawn (semantic tag or colour, sky left out; the walker plus its shadow, opened with a 5 px filter),
    within box (walker_box). walker_tag: the commonest semantic tag of the changed pixels in the upper half of the
    change (the shadow lies at the feet); tagged_share: the share of them tagged pedestrian."""
    import numpy as np
    from PIL import Image, ImageFilter
    diff = np.abs(np.asarray(rgb, np.int16) - np.asarray(empty_rgb, np.int16)).max(axis=2) > 40
    if tags is not None:
        tags = np.asarray(tags)
        if empty_tags is not None:
            diff |= tags != np.asarray(empty_tags)
        diff &= tags != SKY
    if box is not None:
        inside = np.zeros(diff.shape, bool)
        c0, r0, c1, r1 = box
        inside[r0:r1, c0:c1] = True
        diff &= inside
    im = Image.fromarray((diff * 255).astype(np.uint8)).filter(ImageFilter.MinFilter(5)).filter(ImageFilter.MaxFilter(5))
    diff = np.asarray(im) > 127
    if tags is None:
        return diff, "diff", None, None
    walker_tag, share = None, None
    rows = np.where(diff.any(axis=1))[0]
    if len(rows):
        upper = diff.copy()
        upper[rows[0] + (rows[-1] - rows[0]) // 2:] = False
        t = tags[upper]
        if t.size:
            vals, counts = np.unique(t, return_counts=True)
            walker_tag = int(vals[counts.argmax()])
            share = round(float((t == PEDESTRIAN).mean()), 3)
    sem = tags == PEDESTRIAN
    if box is not None:
        sem = sem & inside
    if sem.sum() >= 50:
        return sem, "semantic", walker_tag, share
    return diff, "diff", walker_tag, share


def head_metrics(mask, rgb, empty_rgb=None, mpp=0.005, bbox_h_m=None):
    """The head test of one view. mask: H x W bool (the walker's pixels), rgb / empty_rgb: H x W x 3 (with and
    without the walker), mpp: metres per pixel at the walker, bbox_h_m: its bounding box height. {} without pixels."""
    import numpy as np
    mask = np.asarray(mask, dtype=bool)
    if mask.sum() < 50:
        return {}
    rows = np.where(mask.any(axis=1))[0]
    top, bottom = int(rows[0]), int(rows[-1])
    out = {"top_px": top, "bottom_px": bottom, "height_m": round((bottom - top + 1) * mpp, 3)}
    if bbox_h_m:
        out["height_ratio"] = round(out["height_m"] / float(bbox_h_m), 3)
    n_top = max(1, int(round(TOP_M / mpp)))
    n_w = max(1, int(round(WIDTH_TOP_M / mpp)))
    widths = []
    for r in range(top, min(top + n_w, mask.shape[0])):
        cols = np.where(mask[r])[0]
        widths.append(int(cols[-1] - cols[0] + 1) if len(cols) else 0)
    out["head_width_m"] = round(max(widths) * mpp, 3)
    if bbox_h_m:
        out["head_width_ratio"] = round(out["head_width_m"] / float(bbox_h_m), 3)
    head = mask[top:top + n_top]
    cols = np.where(head.any(axis=0))[0]
    cx = int(round((cols[0] + cols[-1]) / 2.0))
    out["head_center_px"] = [cx, top + n_top // 2]
    y = luma(rgb)
    hy = y[top:top + n_top][head]
    out["head_dark"] = round(float((hy < DARK).mean()), 3) if hy.size else 0.0
    if empty_rgb is not None:
        half = int(round(0.35 / mpp))
        r0, r1 = max(0, top - int(round(0.30 / mpp))), min(mask.shape[0], top + n_top)
        c0, c1 = max(0, cx - half), min(mask.shape[1], cx + half)
        e = luma(empty_rgb)[r0:r1, c0:c1]
        w = y[r0:r1, c0:c1]
        loose = (~mask[r0:r1, c0:c1]) & (w < 50) & (e - w > 40)
        out["loose_dark_cm2"] = round(float(loose.sum()) * mpp * mpp * 1e4, 1)
    return out


def measure(tags, rgb, empty_rgb, mpp, bbox_h_m, empty_tags=None, box=None):
    """head_metrics on walker_mask's pixels, with the mask's source and the walker's semantic tag. A "diff" mask holds
    the walker's shadow too: no height ratio, no loose dark pixels then."""
    mask, src, tag, share = walker_mask(tags, rgb, empty_rgb, empty_tags, box)
    m = head_metrics(mask, rgb, empty_rgb if src == "semantic" else None, mpp, bbox_h_m)
    if m and src != "semantic":
        m.pop("height_ratio", None)           # the change holds the shadow at the feet
    if m:
        m.update(mpp=mpp, mask=src, walker_tag=tag, tagged_share=share)
    return m


def finish(meta, imgs, ref_ids, out):
    """Flags (head_dark against the reference walkers) and the contact sheet; imgs: {id: (front rgb, back rgb)}.
    Returns the exit code part: 3 when a view is flagged, else 0."""
    ref = [max(r["front"].get("head_dark", 0), r["back"].get("head_dark", 0)) for r in meta["walkers"]
           if r["id"] in ref_ids and r.get("front") is not None and "error" not in r]
    meta["ref_head_dark"] = max(ref) if ref else None
    rows, rc = [], 0
    for rec in meta["walkers"]:
        if rec["id"] not in imgs:
            continue
        rec["flags"] = {v: flags_of(rec[v], meta["ref_head_dark"]) for v in ("front", "back")}
        note = "; ".join(f"{v}: {', '.join(f)}" for v, f in rec["flags"].items() if f)
        if note:
            rc = 3
        label = f"{rec['id']} {rec.get('gender', '')} {rec.get('age', '')}"
        rows.append((label, *imgs[rec["id"]], rec["front"], rec["back"], note))
        print(json.dumps(rec), flush=True)
    sheet(rows, Path(out) / "lineup_sheet.jpg")
    return rc


def rescore(out, ref_ids):
    """The head test again from a run's saved frames (OUT/<id>_<view>.jpg, _sem.png, empty_<view>.png), no server."""
    import numpy as np
    from PIL import Image
    out = Path(out)
    meta = json.loads((out / "lineup.json").read_text())
    def load(name):
        p = out / name
        return np.asarray(Image.open(p)) if p.exists() else None
    mpp = m_per_px(meta["size"][0], meta["fov"], math.hypot(meta["dist_m"], meta["cam_z"] - AIM_Z))
    box = walker_box(tuple(meta["size"]), meta["fov"], meta["dist_m"], meta["cam_z"])
    imgs = {}
    for rec in meta["walkers"]:
        if "error" in rec:
            continue
        got = {}
        for v in ("front", "back"):
            rgb = load(f"{rec['id']}_{v}.jpg")
            tags = load(f"{rec['id']}_{v}_sem.png")      # None: a run without them (the head test on the change)
            empty = load(f"{rec['id']}_{v}_empty.jpg")
            if empty is None:                            # a run before the empty frame per walker
                empty = load(f"empty_{v}.png") if (out / f"empty_{v}.png").exists() else load(f"empty_{v}.jpg")
            rec[v] = measure(tags, rgb, empty, mpp, rec.get("bbox_h_m"), load(f"{rec['id']}_{v}_empty_sem.png"), box)
            got[v] = rgb
        imgs[rec["id"]] = (got["front"], got["back"])
    rc = finish(meta, imgs, ref_ids, out)
    (out / "lineup.json").write_text(json.dumps(meta, indent=1, default=str))
    return rc


def flags_of(m, ref_head_dark=None):
    """The reasons a view's metrics are flagged (empty: looks fine to the test). head_dark is reported, not flagged
    (black hair from behind is as dark as a blob: 0103 77 %); ref_head_dark only labels it."""
    out = []
    if not m:
        return ["walker not in the picture"]
    if m.get("tagged_share") is not None and m["tagged_share"] < LIMITS["tagged_share"]:
        out.append(f"semantic tag {m.get('walker_tag')}, not pedestrian ({PEDESTRIAN}): "
                   f"{m['tagged_share']:.0%} of its pixels")
    if m.get("head_width_ratio", 0) > LIMITS["head_width_ratio"]:
        out.append(f"head {m['head_width_m']:.2f} m wide ({m['head_width_ratio']:.3f} of its height)")
    if m.get("height_ratio", 0) > LIMITS["height_ratio"]:
        out.append(f"{m['height_ratio']:.2f} x its box high")
    if m.get("loose_dark_cm2", 0) > LIMITS["loose_dark_cm2"]:
        out.append(f"{m['loose_dark_cm2']:.0f} cm2 dark round the head, not tagged pedestrian")
    return out


def sheet(rows, out_path, tile_h=420):
    """rows: [(label, front_rgb, back_rgb, front_metrics, back_metrics, flag text)] -> one JPEG, one row per walker:
    front and back cropped to the walker (same scale for all), then both heads enlarged."""
    import numpy as np
    from PIL import Image, ImageDraw
    tiles = []
    for label, fr, bk, mf, mb, note in rows:
        cells = []
        for im, m in ((fr, mf), (bk, mb)):
            cells.append(_crop(im, m, 1.25, 2.3, tile_h))
        for im, m in ((fr, mf), (bk, mb)):
            cells.append(_crop(im, m, 0.6, 0.6, tile_h, head=True))
        row = Image.new("RGB", (sum(c.width for c in cells) + 8 * (len(cells) + 1), tile_h + 34), (24, 24, 24))
        x = 8
        for c in cells:
            row.paste(c, (x, 30))
            x += c.width + 8
        d = ImageDraw.Draw(row)
        d.text((8, 8), label, fill=(255, 255, 255))
        if note:
            d.text((260, 8), note, fill=(255, 120, 90))
        tiles.append(row)
    if not tiles:
        return None
    w = max(t.width for t in tiles)
    img = Image.new("RGB", (w, sum(t.height for t in tiles)), (24, 24, 24))
    y = 0
    for t in tiles:
        img.paste(t, (0, y))
        y += t.height
    img.save(str(out_path), quality=90)
    return out_path


def _crop(rgb, m, w_m, h_m, tile_h, head=False):
    import numpy as np
    from PIL import Image
    H, W = rgb.shape[:2]
    mpp = m.get("mpp", 0.005) if m else 0.005
    if m:
        cx = m["head_center_px"][0]
        if head:
            cy = m["top_px"] + int(round((h_m / 2 - 0.15) / mpp))
        else:
            cy = int(round((m["top_px"] + m["bottom_px"]) / 2))
    else:
        cx, cy = W // 2, H // 2
    hw, hh = int(round(w_m / mpp / 2)), int(round(h_m / mpp / 2))
    box = (cx - hw, cy - hh, cx + hw, cy + hh)
    im = Image.fromarray(np.ascontiguousarray(rgb)).crop(box)
    return im.resize((max(1, int(round(im.width * tile_h / im.height))), tile_h), Image.LANCZOS)


# --------------------------------------------------------------------------------------------------- server side
def _label(hit):
    return str(hit.label).split(".")[-1].lower()


def find_spot(world, carla, tries=400, seed=7):
    """A walkable point with clear lines of sight from both cameras and nothing overhead: (ground location, bearing
    of the front camera in degrees). None when the level has no navigation or no clear spot."""
    import random
    rng = random.Random(seed)
    for _ in range(tries):
        g = world.get_random_location_from_navigation()
        if g is None:
            continue
        # the ground under the nav point (nav points float a few cm)
        hits = world.cast_ray(carla.Location(x=g.x, y=g.y, z=g.z + 3.0), carla.Location(x=g.x, y=g.y, z=g.z - 2.0))
        if not hits:
            continue
        gz = hits[0].location.z
        if abs(gz - g.z) > 0.6 or _label(hits[0]) not in ("sidewalks", "roads", "terrain", "ground", "none", "other"):
            continue
        ground = carla.Location(x=g.x, y=g.y, z=gz)
        if world.cast_ray(carla.Location(x=g.x, y=g.y, z=gz + 0.3), carla.Location(x=g.x, y=g.y, z=gz + 8.0)):
            continue       # under a tree, canopy or bridge
        start = rng.uniform(0, 360)
        for k in range(12):
            bearing = (start + 30 * k) % 360
            if all(_clear(world, carla, ground, (bearing + d) % 360) for d in (0.0, BACK_DEG)):
                return ground, bearing
    return None


def _cam_loc(carla, ground, bearing):
    r = math.radians(bearing)
    return carla.Location(x=ground.x + DIST_M * math.cos(r), y=ground.y + DIST_M * math.sin(r), z=ground.z + CAM_Z)


def _clear(world, carla, ground, bearing):
    c = _cam_loc(carla, ground, bearing)
    for z in (0.3, 1.0, 1.7, 2.1):
        if world.cast_ray(c, carla.Location(x=ground.x, y=ground.y, z=ground.z + z)):
            return False
    if world.cast_ray(c, carla.Location(x=c.x, y=c.y, z=c.z + 6.0)):
        return False
    under = world.cast_ray(c, carla.Location(x=c.x, y=c.y, z=c.z - 3.0))
    return bool(under) and abs(under[0].location.z - ground.z) < 0.8


def cam_transform(carla, ground, bearing):
    c = _cam_loc(carla, ground, bearing)
    pitch = -math.degrees(math.atan2(CAM_Z - AIM_Z, DIST_M))
    return carla.Transform(c, carla.Rotation(pitch=pitch, yaw=(bearing + 180.0) % 360))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("ids", nargs="+", help="walker ids (0100) or blueprint ids")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=2000)
    ap.add_argument("--out", required=True)
    ap.add_argument("--map", help="load this level first (default: the loaded one)")
    ap.add_argument("--ref", default="", help="comma list of reference walkers (stock ones known to look right) for "
                                              "the head_dark test; default: none")
    ap.add_argument("--profile", default="", help="camera post_process_profile (CARLA 1.0), e.g. Dashcam")
    ap.add_argument("--sun-alt", type=float, default=45.0)
    ap.add_argument("--sun-az", type=float, default=None, help="default: the level's")
    ap.add_argument("--settle", type=int, default=50, help="ticks (0.05 s) after each spawn")
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--rescore", action="store_true", help="no server: the head test again from OUT's saved frames")
    a = ap.parse_args(argv)
    if a.rescore:
        return rescore(a.out, a.ref.split(","))
    import numpy as np
    import carla
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    client = carla.Client(a.host, a.port)
    client.set_timeout(600.0)
    world = client.get_world()
    if a.map and not world.get_map().name.endswith(a.map):
        world = client.load_world(a.map)
        time.sleep(5)
    client.set_timeout(120.0)
    settings0, weather0 = world.get_settings(), world.get_weather()
    s = world.get_settings()
    s.synchronous_mode, s.fixed_delta_seconds = True, 0.05
    world.apply_settings(s)
    wt = world.get_weather()
    wt.cloudiness, wt.precipitation, wt.precipitation_deposits, wt.wetness, wt.fog_density = 20.0, 0.0, 0.0, 0.0, 0.0
    wt.wind_intensity = 0.0
    wt.sun_altitude_angle = a.sun_alt
    if a.sun_az is not None:
        wt.sun_azimuth_angle = a.sun_az
    world.set_weather(wt)
    world.tick()
    meta = {"map": world.get_map().name, "ids": a.ids, "dist_m": DIST_M, "cam_z": CAM_Z, "fov": FOV, "size": SIZE,
            "back_deg": BACK_DEG, "profile": a.profile, "sun_alt": a.sun_alt, "limits": LIMITS, "walkers": []}
    actors = []
    rc = 0
    try:
        spot = find_spot(world, carla, seed=a.seed)
        if spot is None:
            print("no clear walkable spot found (no navigation mesh?)")
            return 2
        ground, bearing = spot
        meta["spot"] = [round(ground.x, 2), round(ground.y, 2), round(ground.z, 2), round(bearing, 1)]
        print(f"spot {meta['spot']} on {meta['map']}", flush=True)
        lib = world.get_blueprint_library()
        views = {}
        for name, d in (("front", 0.0), ("back", BACK_DEG)):
            tf = cam_transform(carla, ground, (bearing + d) % 360)
            qs = []
            for kind in ("sensor.camera.rgb", "sensor.camera.semantic_segmentation"):
                bp = lib.find(kind)
                for k, v in (("image_size_x", SIZE[0]), ("image_size_y", SIZE[1]), ("fov", FOV),
                             ("motion_blur_intensity", 0.0)):
                    if bp.has_attribute(k):
                        bp.set_attribute(k, str(v))
                if a.profile and bp.has_attribute("post_process_profile"):
                    bp.set_attribute("post_process_profile", a.profile)
                cam = world.spawn_actor(bp, tf)
                actors.append(cam)
                q = queue.Queue()
                cam.listen(q.put)
                qs.append(q)
            views[name] = qs
        world.get_spectator().set_transform(cam_transform(carla, ground, bearing))
        order = [q for name in ("front", "back") for q in views[name]]

        def tick(n):
            got = None
            for _ in range(n):
                frame = world.tick()
                got = []
                for q in order:
                    while True:
                        im = q.get(timeout=120)
                        if im.frame >= frame:
                            break
                    got.append(im)
            return dict(zip(("front_rgb", "front_sem", "back_rgb", "back_sem"), got))

        def arrays(ims):
            res = {}
            for k, im in ims.items():
                arr = np.frombuffer(im.raw_data, dtype=np.uint8).reshape(im.height, im.width, 4)
                res[k] = arr[:, :, 2].copy() if k.endswith("_sem") else arr[:, :, 2::-1].copy()
            return res

        empty = arrays(tick(80))
        from PIL import Image
        for v in ("front", "back"):
            Image.fromarray(empty[f"{v}_rgb"]).save(str(out / f"empty_{v}.png"))
        mpp = m_per_px(SIZE[0], FOV, math.hypot(DIST_M, CAM_Z - AIM_Z))
        box = walker_box()
        imgs = {}
        for wid in a.ids:
            bid = wid if wid.startswith("walker.") else f"walker.pedestrian.{wid}"
            short = bid.rsplit(".", 1)[-1]
            rec = {"id": short, "blueprint": bid}
            if not lib.filter(bid):
                rec["error"] = "not in the blueprint library"
                meta["walkers"].append(rec)
                print(json.dumps(rec), flush=True)
                rc = max(rc, 2)
                continue
            bp = lib.find(bid)
            for k in ("age", "gender"):
                if bp.has_attribute(k):
                    rec[k] = bp.get_attribute(k).as_str()
            if bp.has_attribute("is_invincible"):
                bp.set_attribute("is_invincible", "false")
            pre = arrays(tick(20))                                       # the empty spot just before
            tf = carla.Transform(carla.Location(x=ground.x, y=ground.y, z=ground.z + 1.0),
                                 carla.Rotation(yaw=bearing))       # facing the front camera
            w = world.try_spawn_actor(bp, tf)
            if w is None:
                rec["error"] = "did not spawn"
                meta["walkers"].append(rec)
                print(json.dumps(rec), flush=True)
                rc = max(rc, 2)
                continue
            try:
                got = arrays(tick(a.settle))
                bb = w.bounding_box.extent
                rec["bbox_h_m"] = round(2 * bb.z, 3)
                loc = w.get_location()
                rec["moved_m"] = round(math.hypot(loc.x - ground.x, loc.y - ground.y), 2)
            finally:
                w.destroy()
            for v in ("front", "back"):
                Image.fromarray(got[f"{v}_rgb"]).save(str(out / f"{short}_{v}.jpg"), quality=92)
                Image.fromarray(got[f"{v}_sem"]).save(str(out / f"{short}_{v}_sem.png"))
                Image.fromarray(pre[f"{v}_rgb"]).save(str(out / f"{short}_{v}_empty.jpg"), quality=95)
                Image.fromarray(pre[f"{v}_sem"]).save(str(out / f"{short}_{v}_empty_sem.png"))
                rec[v] = measure(got[f"{v}_sem"], got[f"{v}_rgb"], pre[f"{v}_rgb"], mpp, rec["bbox_h_m"],
                                 pre[f"{v}_sem"], box)
            imgs[short] = (got["front_rgb"], got["back_rgb"])
            meta["walkers"].append(rec)
            tick(5)
        rc = max(rc, finish(meta, imgs, a.ref.split(","), out))
    finally:
        for c in actors:
            try:
                c.stop()
                c.destroy()
            except Exception:  # noqa: BLE001
                pass
        try:
            world.apply_settings(settings0)
            world.set_weather(weather0)
        except Exception:  # noqa: BLE001
            pass
        (out / "lineup.json").write_text(json.dumps(meta, indent=1, default=str))
    return rc


if __name__ == "__main__":
    sys.exit(main())
