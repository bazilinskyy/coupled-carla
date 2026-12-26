"""An online study "photo or simulation?": build the static page for participants, simulate answers, analyse them.

The stimuli are the views of the pick pages (tools/realism_pick.py): a real street photo and, at its pose, renders of
one or more rounds. A build gives two folders: site/ (what is hosted: index.html, img/, study.json) and private/ (the
answer key and the photo credits, never hosted). Nothing in site/ says what an image is: names are salted hashes,
every image has the same size and no metadata, and views have only an opaque id.

The participant plan, the same in Python (participant_plan) and in the page's JavaScript (makePlan):

1. The build makes fixed lists (study.json "lists"; make_lists). A list has: practice and block1 images (at most one
   image per view), "instructed" images, block2 comparisons (top image and two lower ones) and "b2extra" comparisons
   with a degraded image. No view is in both block 1 and block 2 of a list, because block 2 shows which image of a view
   is the photograph. In every list `block1_photo_share` of block 1 (half) are photographs, so that d' and the area
   under the curve of one participant rest on both kinds and neither answer is the safer guess; the renders are spread
   equally over the rounds. Over all lists each photo is shown about equally often, and so is each render (a photo more
   often than a render when there are several rounds).
2. A participant takes list number `list` (URL) or a random one, and then, at random:
   practice in random order; block 1 in random order, with each instructed trial put at a random place after the
   third trial, and `repeats` images of the first half shown again at random places in the last quarter; block 2 and
   the degraded comparisons together in random order (a degraded one never first), each with random sides.

Pure functions; files are read and written only when a function is called with their paths. numpy and Pillow only.
"""
from __future__ import annotations

import copy
import hashlib
import html
import io
import itertools
import json
import math
import random
import re
import secrets
from collections import Counter
from datetime import datetime, timedelta, timezone
from pathlib import Path
from statistics import NormalDist

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parent.parent
CONFIG = Path(__file__).resolve().parent / "data" / "realism_study.yaml"
RATINGS = 6


# ---------------------------------------------------------------- settings and input

def _merge(base, new):
    """`new` over `base`, dictionaries key by key, so a researcher's file holds only what differs."""
    out = copy.deepcopy(base)
    for k, v in (new or {}).items():
        out[k] = _merge(out[k], v) if isinstance(v, dict) and isinstance(out.get(k), dict) else v
    return out


def load_config(path=None):
    cfg = yaml.safe_load(CONFIG.read_text(encoding="utf-8"))
    if path:
        new = yaml.safe_load(Path(path).read_text(encoding="utf-8")) or {}
        unknown = sorted(set(new) - set(cfg))
        if unknown:
            raise ValueError(f"unknown setting(s) in {path}: {', '.join(unknown)}")
        cfg = _merge(cfg, new)
    return cfg


def _source(folder, name):
    p = Path(name)
    return p if p.is_absolute() else Path(folder) / p


def read_inputs(folders=(), items_file=None):
    """[(folder, item with "renders": {round: path})] from pick-page folders (their key.json) and an --items file."""
    out = []
    for folder in folders:
        folder = Path(folder)
        for it in json.loads((folder / "key.json").read_text(encoding="utf-8"))["items"]:
            renders = {it["left_round"]: it["left"], it["right_round"]: it["right"]}
            out.append((folder, {**it, "renders": renders}))
    if items_file:
        data = json.loads(Path(items_file).read_text(encoding="utf-8"))
        for it in data["items"] if isinstance(data, dict) else data:
            out.append((Path(items_file).parent, it))
    return out


def read_exclusions(path):
    """The `place/view` ids of a file, one per line; # starts a comment."""
    if not path:
        return set()
    lines = (ln.split("#", 1)[0].strip() for ln in Path(path).read_text(encoding="utf-8").splitlines())
    return {ln for ln in lines if ln}


def merge_views(inputs, exclude=()):
    """One entry per view: {place, view, photo, renders: {round: path}, credit, page}, sorted by place and view; the
    same view of several inputs gives one photo and the renders of all rounds (the first one of a round counts). Views
    without a photo and excluded ones are left out. Returns (views, {"excluded": n, "no_photo": n})."""
    views, skipped = {}, {"excluded": set(), "no_photo": set()}
    for folder, it in inputs:
        key = (str(it["place"]), str(it["view"]))
        if f"{key[0]}/{key[1]}" in exclude:
            skipped["excluded"].add(key)
            continue
        if not it.get("photo"):
            skipped["no_photo"].add(key)
            continue
        v = views.setdefault(key, {"place": key[0], "view": key[1], "photo": _source(folder, it["photo"]),
                                   "renders": {}, "credit": it.get("credit", ""), "page": it.get("page", "")})
        for rnd, path in it["renders"].items():
            v["renders"].setdefault(str(rnd), _source(folder, path))
    out = [views[k] for k in sorted(views) if views[k]["renders"]]
    return out, {k: len(v) for k, v in skipped.items()}


# ---------------------------------------------------------------- images

def _load(path, crop_bottom, aspect):
    """The image without its bottom fraction, centre-cropped to the aspect ratio."""
    from PIL import Image, ImageOps
    with Image.open(path) as f:
        im = ImageOps.exif_transpose(f).convert("RGB")
    w, h = im.size
    h = max(1, int(round(h * (1 - crop_bottom))))
    cw, ch = (int(round(h * aspect)), h) if w / h > aspect else (w, int(round(w / aspect)))
    x, y = (w - cw) // 2, (h - ch) // 2
    return im.crop((x, y, x + cw, y + ch))


def view_images(v, width, aspect, crop_bottom):
    """{"photo" or round: image} of a view, all of one size. They are first brought to the smallest width among them,
    so that sharpness alone does not tell the photo from a render. Returns (images, smallest source width)."""
    from PIL import Image
    ims = {"photo": _load(v["photo"], crop_bottom, aspect)}
    ims.update({r: _load(p, crop_bottom, aspect) for r, p in v["renders"].items()})
    small = min(im.width for im in ims.values())
    size = (width, int(round(width / aspect)))
    low = (small, int(round(small / aspect)))
    for k, im in ims.items():
        if small < width:
            im = im.resize(low, Image.LANCZOS)
        ims[k] = im.resize(size, Image.LANCZOS)
    return ims, small


def degrade(im):
    """The obviously bad copy of the attention check: strong blur and few colour levels."""
    from PIL import ImageFilter, ImageOps
    return ImageOps.posterize(im.filter(ImageFilter.GaussianBlur(im.width / 80)), 3)


def _jpeg(im, quality):
    """JPEG bytes of the pixels alone: a new image, so no EXIF, ICC profile or comment of the source survives."""
    from PIL import Image
    buf = io.BytesIO()
    Image.fromarray(np.asarray(im)).save(buf, "JPEG", quality=quality)
    return buf.getvalue()


# ---------------------------------------------------------------- the lists

def _quota(cfg, n_views, n_multi):
    """How many views of each kind one list takes; scaled down when there are too few views."""
    att = cfg["attention"]
    prac = min(cfg["practice_trials"], n_views // 8)
    inst = min(att["instructed"], n_views // 4)
    deg = min(att["degraded"], n_multi // 4)
    rest = n_views - prac - inst - deg
    t1, t2 = cfg["block1_trials"], cfg["block2_trials"] if n_multi else 0
    n2 = min(t2, n_multi - deg, max(rest - t1, rest * t2 // max(1, t1 + t2)))
    return {"practice": prac, "instructed": inst, "degraded": deg, "block2": n2, "block1": min(t1, rest - n2)}


def _first_block(views, blocked, n_photos, n_renders, rng):
    """Block 1 of every list: [{view id: image}] with `n_photos` photographs and `n_renders` renders spread over the
    rounds, no view twice and none of the list's `blocked` ones.

    First any valid choice, then random small changes, kept when they do not make the images less evenly shown (the
    sum of the squared show counts does not rise): a list takes another view for one of its slots, or two of its views
    exchange their images. Neither changes how many photographs and renders of each round a list has."""
    images = {v["id"]: ["photo", *v["rounds"]] for v in views}
    rounds = sorted({r for v in views for r in v["rounds"]})
    count = {(v, k): 0 for v in images for k in images[v]}
    lists, pools, turn = [], [], 0
    for taken in blocked:
        free = [v for v in images if v not in taken]
        rng.shuffle(free)
        pools.append(list(free))
        kinds = [rounds[(turn + i) % len(rounds)] for i in range(n_renders)]    # the odd ones go round the lists
        turn += n_renders
        kinds.sort(key=lambda r: sum(r in images[v] for v in free))             # the rarest round chooses first
        chosen = {}
        for kind in kinds + ["photo"] * n_photos:
            fits = [v for v in free if kind in images[v]] or free
            if not fits:
                break
            v = min(fits, key=lambda x: count.get((x, kind), 0))
            k = kind if kind in images[v] else rng.choice(images[v][1:])       # too few views with that round
            chosen[v] = k
            count[v, k] += 1
            free.remove(v)
        lists.append(chosen)

    def even():
        for group in (["photo"], rounds):
            values = [n for (_, k), n in count.items() if k in group]
            if values and max(values) - min(values) > 1:
                return False
        return True

    for step in range(200_000):
        if step % 500 == 0 and even():
            break
        n = rng.randrange(len(lists))
        chosen = lists[n]
        if not chosen:
            continue
        a = rng.choice(list(chosen))
        k = chosen[a]
        b = rng.choice(pools[n])
        if b == a:
            continue
        if b not in chosen:                              # b takes a's place
            if k in images[b] and count[b, k] < count[a, k]:
                del chosen[a]
                chosen[b] = k
                count[a, k] -= 1
                count[b, k] += 1
        else:                                            # a and b exchange their images
            j = chosen[b]
            if j != k and j in images[a] and k in images[b] and \
                    count[a, j] + count[b, k] - count[a, k] - count[b, j] + 2 <= 0:
                chosen[a], chosen[b] = j, k
                for key, d in (((a, k), -1), ((b, j), -1), ((a, j), 1), ((b, k), 1)):
                    count[key] += d
    return lists


def make_lists(views, n_lists, quota, rng, photo_share=0.5):
    """`n_lists` lists over the views ({id, rounds: [...]}). An image is "photo" or a round name.

    Block 2 takes the views it has used least, with their least used round pair. Block 1 takes `photo_share` of its
    views as photographs (rounded down: with an odd number there is one more render) and the rest as renders, each
    round as often as the others (_first_block).

    When all views have the same number of rounds, over all lists the photos are shown equally often within one, and
    so are the renders. When they differ, each list still has its photo share and spreads its renders over the rounds,
    so a round that few views have shows each of its renders more often, and a view that is rarely free (in block 2 of
    most lists) is shown less; the counts can then differ by more than one."""
    used2 = {v["id"]: 0 for v in views}
    pairs_used = {(v["id"], p): 0 for v in views for p in itertools.combinations(sorted(v["rounds"]), 2)}
    multi = [v for v in views if len(v["rounds"]) > 1]

    chosen = []
    for _ in range(n_lists):
        block2 = sorted(multi, key=lambda v: (used2[v["id"]], rng.random()))[:quota["block2"]]
        for v in block2:
            used2[v["id"]] += 1
        chosen.append(block2)
    n_photos = int(quota["block1"] * photo_share)
    first = _first_block(views, [{v["id"] for v in b} for b in chosen], n_photos, quota["block1"] - n_photos, rng)

    lists = []
    for block2, block1 in zip(chosen, first):
        taken = {v["id"] for v in block2} | set(block1)
        free = [v for v in views if v["id"] not in taken]
        rng.shuffle(free)
        extra2 = [v for v in free if len(v["rounds"]) > 1][:quota["degraded"]]
        free = [v for v in free if v not in extra2]
        once = free[:quota["practice"] + quota["instructed"]]
        once = [(v["id"], rng.choice(["photo", *v["rounds"]])) for v in once]

        comparisons = []
        for v in block2:
            pair = min(itertools.combinations(sorted(v["rounds"]), 2),
                       key=lambda p: (pairs_used[v["id"], p], rng.random()))
            pairs_used[v["id"], pair] += 1
            comparisons.append((v["id"], pair))
        lists.append({"practice": once[quota["instructed"]:], "instructed": once[:quota["instructed"]],
                      "block1": list(block1.items()), "block2": comparisons,
                      "b2extra": [(v["id"], rng.choice(sorted(v["rounds"]))) for v in extra2]})
    return lists


AUTO_LISTS = range(2, 13, 2)


def choose_lists(views, setting, quota, seed, photo_share=0.5):
    """(lists, {number of lists: images shown in block 1}) for the setting `lists`: a number, or "auto" for the
    smallest of 2, 4 ... 12 whose lists show every image of every view (12 when none does)."""
    numbers = sorted(set(AUTO_LISTS) | ({setting} if setting != "auto" else set()))
    made = {n: make_lists(views, n, quota, random.Random(f"{seed}:{n}"), photo_share) for n in numbers}
    shown = {n: len({t for ls in made[n] for t in ls["block1"]}) for n in numbers}
    if setting == "auto":
        total = sum(1 + len(v["rounds"]) for v in views)
        setting = next((n for n in AUTO_LISTS if shown[n] == total), AUTO_LISTS[-1])
    return made[setting], shown


# ---------------------------------------------------------------- build

def inside_repo(path, root=ROOT):
    """Whether `path` (existing or not) lies in the repository: photos of others must never end up in it."""
    p = Path(path).resolve()
    return any(q.exists() and q.samefile(root) for q in [p, *p.parents])


def _check_config(cfg):
    if cfg["lists"] != "auto" and (not isinstance(cfg["lists"], int) or cfg["lists"] < 1):
        raise ValueError('lists must be "auto" or a number of at least 1')
    if not 0 <= cfg["block1_photo_share"] <= 1:
        raise ValueError("block1_photo_share is a share from 0 to 1")
    if len(cfg["texts"]["ratings"]) != RATINGS:
        raise ValueError(f"texts.ratings needs exactly {RATINGS} labels")


def build(out, folders=(), items_file=None, exclude=None, config=None, seed=None, width=960, aspect=1.5,
          crop_bottom=0.0, quality=88, allow_in_repo=False):
    """Make <out>/site and <out>/private; returns a summary with warnings."""
    out = Path(out)
    if inside_repo(out) and not allow_in_repo:
        raise ValueError(f"{out} is inside the repository: the photos are other people's work and must not get into "
                         "it (--allow-in-repo to do it anyway)")
    if not 0 <= crop_bottom < 1:
        raise ValueError("--crop-bottom is a fraction from 0 to below 1")
    cfg = load_config(config) if not isinstance(config, dict) else config
    _check_config(cfg)
    views, skipped = merge_views(read_inputs(folders, items_file), read_exclusions(exclude))
    if not views:
        raise ValueError("no views with a photo and a render in the input")
    seed = secrets.randbits(64) if seed is None else seed
    salt = hashlib.sha256(f"realism-study:{seed}".encode()).hexdigest()
    rng = random.Random(seed)

    def opaque(role, *parts):
        return hashlib.sha256("|".join([salt, role, *map(str, parts)]).encode()).hexdigest()[:12]

    by_id = {opaque("view", v["place"], v["view"]): v for v in views}
    abstract = [{"id": i, "rounds": sorted(v["renders"])} for i, v in sorted(by_id.items())]
    quota = _quota(cfg, len(abstract), sum(len(v["rounds"]) > 1 for v in abstract))
    lists, shown = choose_lists(abstract, cfg["lists"], quota, seed, cfg["block1_photo_share"])

    sources = [p for v in views for p in (v["photo"], *v["renders"].values())]
    narrow = sum(_load(p, crop_bottom, aspect).width < width for p in sources)

    images, wanted = {}, {}

    def name(vid, role, kind):
        """The file of an image in one role. Block 2 has its own copies: the file it labels "the photograph" must not
        be the file block 1 asks about."""
        v = by_id[vid]
        src = v["photo"] if kind == "photo" else v["renders"][kind]
        n = opaque(role, src, kind) + ".jpg"
        images[n] = {"kind": "degraded" if role == "extra" else "photo" if kind == "photo" else "render",
                     "round": "" if kind == "photo" else kind, "role": role, "place": v["place"],
                     "view": v["view"], "source": str(src)}
        wanted.setdefault(vid, {})[n] = (role, kind)
        return n

    study_lists = []
    for ls in lists:
        singles = {key: [{"view": vid, "img": name(vid, "single", k)} for vid, k in ls[key]]
                   for key in ("practice", "instructed", "block1")}
        two = [{"view": vid, "top": name(vid, "top", "photo"), "lower": [name(vid, "lower", r) for r in pair]}
               for vid, pair in ls["block2"]]
        extra = [{"view": vid, "top": name(vid, "top", "photo"),
                  "lower": [name(vid, "lower", r), name(vid, "extra", r)]} for vid, r in ls["b2extra"]]
        for t in two + extra:
            rng.shuffle(t["lower"])
        study_lists.append({**singles, "block2": two, "b2extra": extra})

    site, private = out / "site", out / "private"
    (site / "img").mkdir(parents=True, exist_ok=True)
    private.mkdir(parents=True, exist_ok=True)
    for old in (site / "img").iterdir():       # an earlier build's images must not stay on the server
        if re.fullmatch(r"[0-9a-f]{12}\.jpg", old.name):
            old.unlink()
    for vid, files in sorted(wanted.items()):
        ims, _ = view_images(by_id[vid], width, aspect, crop_bottom)
        for n, (role, kind) in sorted(files.items()):
            im = degrade(ims[kind]) if role == "extra" else ims[kind]
            (site / "img" / n).write_bytes(_jpeg(im, quality - (role in ("top", "lower"))))

    contact = str(cfg["contact"])
    texts = {k: v.replace("{contact}", contact) if isinstance(v, str) else v for k, v in cfg["texts"].items()}
    study = {"study_id": cfg["study_id"], "completion_code": cfg["completion_code"], "submit_url": cfg["submit_url"],
             "min_width": cfg["min_width"], "allow_cannot_tell": bool(cfg["allow_cannot_tell"]),
             "response_delay_ms": cfg["response_delay_ms"], "repeats": cfg["attention"]["repeats"],
             "credits_url": cfg["credits_url"], "image_size": [width, int(round(width / aspect))], "questions": cfg["questions"], "texts": texts,
             "lists": study_lists}
    study["build_id"] = hashlib.sha256((salt + json.dumps(study, sort_keys=True)).encode()).hexdigest()[:12]
    (site / "study.json").write_text(json.dumps(study, indent=1), encoding="utf-8")
    (site / "index.html").write_text(page_html(study), encoding="utf-8")

    rounds = sorted({r for v in views for r in v["renders"]})
    info = [{"id": i, "place": v["place"], "view": v["view"], "rounds": sorted(v["renders"]), "credit": v["credit"],
             "page": v["page"]} for i, v in sorted(by_id.items())]
    key = {"study_id": cfg["study_id"], "build_id": study["build_id"], "seed": seed, "rounds": rounds,
           "exclusion": cfg["exclusion"], "images": images, "views": info}
    (private / "key.json").write_text(json.dumps(key, indent=1), encoding="utf-8")
    (private / "credits.html").write_text(credits_html([v for v in info if v["id"] in wanted]), encoding="utf-8")

    single = sum(1 + len(v["rounds"]) for v in info)
    warnings = []
    if shown[len(lists)] < single:
        warnings.append(f"block 1 shows {shown[len(lists)]} of {single} images with {len(lists)} lists; set `lists` "
                        "higher to show all")
    if quota["block1"] < cfg["block1_trials"] or (quota["block2"] and quota["block2"] < cfg["block2_trials"]):
        warnings.append(f"too few views for the set trial numbers: block 1 has {quota['block1']}, block 2 "
                        f"{quota['block2']}")
    if narrow:
        warnings.append(f"{narrow} of {len(sources)} input images are narrower than {width} px: enlarged images look "
                        "soft, which can give renders or photos away (make the pick pages with --width at least that)")
    if "<" in contact or cfg["completion_code"] == "CHANGE-ME":
        warnings.append("fill in `contact`, `consent_text` and `completion_code` (--config) before recruiting")
    by_rounds = Counter(len(v["renders"]) for v in views)
    return {"views": len(views), "rounds": rounds, "images": len(images), "quota": quota, "lists": len(lists),
            "shown": shown, "single_images": single, "views_by_rounds": dict(sorted(by_rounds.items())),
            "skipped": skipped, "seed": seed, "build_id": study["build_id"], "warnings": warnings}


def credits_html(views):
    rows = []
    for v in views:
        link = str(v["page"])
        a = (f'<a href="{html.escape(link)}">{html.escape(link)}</a>' if re.match(r"https?://", link)
             else html.escape(link))
        rows.append(f"<tr><td>{html.escape(v['place'])}</td><td>{html.escape(v['view'])}</td>"
                    f"<td>{html.escape(str(v['credit']))}</td><td>{a}</td></tr>")
    return ('<!DOCTYPE html>\n<html lang="en"><head><meta charset="utf-8"><title>Photo credits</title></head><body>\n'
            "<h1>Photo credits</h1>\n<p>The photographs are the work of the people named below, under the licence named "
            "with each. They were cropped and resized.</p>\n<table border=\"1\">\n"
            "<tr><th>Place</th><th>View</th><th>Credit</th><th>Source</th></tr>\n" + "\n".join(rows)
            + "\n</table>\n</body></html>\n")


# ---------------------------------------------------------------- the participant plan

def participant_plan(study, list_no, rng):
    """One participant's trials {practice, block1, block2} from list `list_no` (the module docstring's algorithm;
    makePlan in the page does the same)."""
    ls = study["lists"][list_no % len(study["lists"])]

    def single(t, kind):
        return {"kind": kind, "view": t["view"], "img": t["img"]}

    practice = [single(t, "practice") for t in ls["practice"]]
    rng.shuffle(practice)
    block1 = [single(t, "main") for t in ls["block1"]]
    rng.shuffle(block1)
    first_half = block1[:len(block1) // 2]
    again = rng.sample(first_half, min(study["repeats"], len(first_half)))
    for t in ls["instructed"]:
        block1.insert(rng.randint(min(3, len(block1)), len(block1)), single(t, "instructed"))
    for t in again:
        start = len(block1) - len(block1) // 4
        block1.insert(rng.randint(start, len(block1)), {**t, "kind": "repeat"})
    pairs = [(t, "main") for t in ls["block2"]] + [(t, "degraded") for t in ls["b2extra"]]
    rng.shuffle(pairs)
    if pairs and pairs[0][1] == "degraded":
        swap = next((i for i, p in enumerate(pairs) if p[1] == "main"), 0)
        pairs[0], pairs[swap] = pairs[swap], pairs[0]
    block2 = []
    for t, kind in pairs:
        left, right = rng.sample(t["lower"], 2)
        block2.append({"kind": kind, "view": t["view"], "top": t["top"], "left": left, "right": right})
    return {"practice": practice, "block1": block1, "block2": block2}


# ---------------------------------------------------------------- the page

def page_html(study):
    """index.html with the study inside it (a page opened from file:// cannot fetch study.json)."""
    data = json.dumps(study).replace("</", "<\\/")
    return PAGE.replace("__TITLE__", html.escape(study["texts"]["title"])).replace("__STUDY__", data)


PAGE = r"""<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><title>__TITLE__</title>
<meta name="viewport" content="width=device-width, initial-scale=1">
<meta name="referrer" content="no-referrer"><meta name="robots" content="noindex">
<link rel="icon" href="data:,">
<style>
body{font-family:system-ui,-apple-system,Segoe UI,sans-serif;margin:0;background:#f4f4f2;color:#222;line-height:1.45}
main{max-width:1100px;margin:0 auto;padding:16px}
h1{font-size:22px}h2{font-size:18px;text-align:center;margin:6px 0 10px}
.text{max-width:680px;margin:0 auto}
.text p,.text label{font-size:16px}
.center{text-align:center}
figure{margin:0;text-align:center}
figure img{display:block;margin:0 auto;width:auto;height:auto;max-width:100%;border-radius:4px;background:#ddd}
figcaption{font-size:14px;color:#444}
.one img{max-height:65vh}
.top img{max-height:34vh}
.pair{display:grid;grid-template-columns:1fr 1fr;gap:12px;margin-top:8px}
.pair img{max-height:34vh}
.bar{display:flex;gap:8px;justify-content:center;flex-wrap:wrap;margin:12px 0}
button{font:inherit;min-height:44px;padding:8px 16px;border-radius:5px;border:1px solid #888;background:#fff;color:#222;
cursor:pointer}
button.primary{background:#2c5d8f;color:#fff;border-color:#2c5d8f}
button:disabled{opacity:.45;cursor:default}
.scale button{width:150px}
:focus-visible{outline:3px solid #d9730d;outline-offset:2px}
.progress{font-size:13px;color:#555;text-align:center;margin:0}
.code{font-size:26px;font-family:ui-monospace,Menlo,monospace;text-align:center;user-select:all}
fieldset{border:1px solid #ccc;border-radius:5px;margin:0 0 12px;background:#fff}
fieldset label{display:inline-block;margin:4px 12px 4px 0}
textarea{width:100%;box-sizing:border-box;font:inherit}
</style></head><body>
<main id="app"></main>
<noscript><p>This study needs JavaScript.</p></noscript>
<script>
const STUDY = __STUDY__;
// PLAN-BEGIN (the same algorithm as participant_plan in coupledcarla/realismstudy.py)
function shuffle(a, rnd) {
  for (let i = a.length - 1; i > 0; i--) { const j = Math.floor(rnd() * (i + 1)); [a[i], a[j]] = [a[j], a[i]]; }
  return a;
}
function between(lo, hi, rnd) { return lo + Math.floor(rnd() * (hi - lo + 1)); }
function makePlan(study, listNo, rnd) {
  const ls = study.lists[listNo % study.lists.length];
  const single = (t, kind) => ({kind: kind, view: t.view, img: t.img});
  const practice = shuffle(ls.practice.map(t => single(t, "practice")), rnd);
  const block1 = shuffle(ls.block1.map(t => single(t, "main")), rnd);
  const half = block1.slice(0, Math.floor(block1.length / 2));
  const again = shuffle(half.slice(), rnd).slice(0, study.repeats);
  for (const t of ls.instructed) {
    block1.splice(between(Math.min(3, block1.length), block1.length, rnd), 0, single(t, "instructed"));
  }
  for (const t of again) {
    const start = block1.length - Math.floor(block1.length / 4);
    block1.splice(between(start, block1.length, rnd), 0, Object.assign({}, t, {kind: "repeat"}));
  }
  const pairs = shuffle(ls.block2.map(t => [t, "main"]).concat(ls.b2extra.map(t => [t, "degraded"])), rnd);
  if (pairs.length && pairs[0][1] === "degraded") {
    const swap = Math.max(0, pairs.findIndex(p => p[1] === "main"));
    [pairs[0], pairs[swap]] = [pairs[swap], pairs[0]];
  }
  const block2 = pairs.map(([t, kind]) => {
    const lower = shuffle(t.lower.slice(), rnd);
    return {kind: kind, view: t.view, top: t.top, left: lower[0], right: lower[1]};
  });
  return {practice: practice, block1: block1, block2: block2};
}
// PLAN-END
const T = STUDY.texts;
const KEY = "study_" + STUDY.study_id + "_" + STUDY.build_id;
const app = document.getElementById("app");
const params = new URLSearchParams(location.search);
const urlPid = ["pid", "PROLIFIC_PID", "workerId", "worker_id"].map(k => params.get(k)).find(v => v);
let S = null;            // progress: kept in localStorage until the end
let onKey = null;        // the current screen's keyboard handler

function load() {
  try { const s = JSON.parse(localStorage.getItem(KEY)); return s && (!urlPid || s.pid === urlPid) ? s : null; }
  catch (e) { return null; }
}
function save() { try { localStorage.setItem(KEY, JSON.stringify(S)); } catch (e) {} }
function clearSaved() { try { localStorage.removeItem(KEY); } catch (e) {} }
function el(tag, attrs, ...kids) {
  const e = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs || {})) {
    if (k.startsWith("on")) e.addEventListener(k.slice(2), v); else if (v !== false) e.setAttribute(k, v === true ? "" : v);
  }
  for (const c of kids) if (c != null) e.append(c);
  return e;
}
function paragraphs(text) { return String(text).split(/\n+/).filter(s => s.trim()).map(s => el("p", null, s)); }
function screen(...kids) { onKey = null; app.replaceChildren(...kids); window.scrollTo(0, 0); }
function button(label, fn, cls) { return el("button", {type: "button", class: cls || false, onclick: fn}, label); }
function message(title, text, ...more) {
  screen(el("div", {class: "text"}, title ? el("h1", null, title) : null, ...paragraphs(text), ...more));
}
function newState() {
  const listParam = parseInt(params.get("list"), 10);
  const list = listParam >= 0 ? listParam % STUDY.lists.length : Math.floor(Math.random() * STUDY.lists.length);
  const bytes = crypto.getRandomValues(new Uint8Array(8));
  return {pid: urlPid || "r" + Array.from(bytes, b => b.toString(16).padStart(2, "0")).join(""), list: list,
          screen: "consent", index: 0, start: null, end: null, questions: {}, trials: [], comment: "",
          plan: makePlan(STUDY, list, Math.random)};
}
function go(name) { S.screen = name; S.index = 0; save(); render(); }

function consent() {
  const box = el("input", {type: "checkbox", id: "agree"});
  const start = button(T.start, () => { S.start = new Date().toISOString(); go("questions"); }, "primary");
  start.disabled = true;
  box.addEventListener("change", () => { start.disabled = !box.checked; });
  message(T.consent_title, T.consent_text, ...paragraphs(T.storage_note || ""),
          el("p", null, el("label", null, box, " " + T.consent_checkbox)),
          el("div", {class: "bar"}, start, button(T.decline, () => {
            clearSaved(); S = {screen: "declined"}; message(null, T.declined); })));
}
function questions() {
  const form = el("form", {class: "text"}, el("h1", null, T.questions_title));
  STUDY.questions.forEach(q => {
    const set = el("fieldset", null, el("legend", null, q.text));
    q.options.forEach(o => set.append(el("label", null,
      el("input", {type: "radio", name: q.id, value: o, required: true}), " " + o)));
    form.append(set);
  });
  form.append(el("div", {class: "bar"}, el("button", {type: "submit", class: "primary"}, T.continue)));
  form.addEventListener("submit", e => {
    e.preventDefault();
    const data = new FormData(form);
    STUDY.questions.forEach(q => { S.questions[q.id] = data.get(q.id); });
    go("instructions");
  });
  screen(form);
}
function between_screen(title, text, next) {
  message(title, text, el("div", {class: "bar"}, button(T.continue, next, "primary")));
}

// One trial: images, then the answer buttons, active `response_delay_ms` after the last image has loaded.
function trial(name, t, total) {
  const two = name === "block2";
  const [w, h] = STUDY.image_size;
  const imgs = (two ? [t.top, t.left, t.right] : [t.img]).map(() =>
    el("img", {alt: "street view", width: w, height: h}));
  const buttons = [];
  let shownAt = null, done = false;
  const answer = response => {
    if (done || shownAt === null || buttons[0].disabled) return;
    done = true;
    const rec = {block: name === "practice" ? "practice" : two ? "2" : "1", position: S.index + 1, kind: t.kind,
                 check: t.kind === "instructed" || t.kind === "degraded", view: t.view,
                 images: two ? [t.top, t.left, t.right] : [t.img], response: response,
                 rt_ms: Math.round(performance.now() - shownAt)};
    if (two) { rec.left = t.left; rec.right = t.right; }
    S.trials.push(rec); S.index++; save(); render();
  };
  const add = (label, response) => {
    const b = button(label, () => answer(response));
    b.disabled = true; buttons.push(b); return b;
  };
  const kids = [el("p", {class: "progress", "aria-live": "polite"}, (name === "practice" ? T.practice_label + ". " : "")
                   + T.progress.replace("{n}", S.index + 1).replace("{total}", total))];
  const bar = el("div", {class: two ? "bar" : "bar scale"});
  if (two) {
    bar.append(add(T.left, "left"), add(T.right, "right"));
    if (STUDY.allow_cannot_tell) bar.append(add(T.cannot_tell, "cannot"));
    kids.push(el("h2", null, T.question2),
              el("figure", {class: "top"}, imgs[0], el("figcaption", null, T.top_label)),
              el("div", {class: "pair"}, el("figure", null, imgs[1], el("figcaption", null, T.left)),
                 el("figure", null, imgs[2], el("figcaption", null, T.right))));
  } else {
    T.ratings.forEach((label, i) => bar.append(add((i + 1) + ". " + label, i + 1)));
    kids.push(el("h2", null, t.kind === "instructed" ? T.instructed : T.question1),
              el("figure", {class: "one"}, imgs[0]));
  }
  const error = el("div", {class: "center"});
  screen(...kids, bar, error);
  onKey = e => {
    if (two && e.key === "ArrowLeft") answer("left");
    else if (two && e.key === "ArrowRight") answer("right");
    else if (!two && /^[1-6]$/.test(e.key)) answer(Number(e.key));
    else return;
    e.preventDefault();
  };
  const files = two ? [t.top, t.left, t.right] : [t.img];
  let waiting = imgs.length;
  imgs.forEach((im, i) => {
    im.addEventListener("load", () => {
      if (--waiting) return;
      shownAt = performance.now();
      setTimeout(() => buttons.forEach(b => { b.disabled = false; }), STUDY.response_delay_ms);
    });
    im.addEventListener("error", () => error.replaceChildren(el("p", null, T.image_error),
      button(T.retry, () => render())));
    im.src = "img/" + files[i];
  });
}

function comment() {
  const area = el("textarea", {rows: 5, maxlength: 500, id: "comment"});
  area.value = S.comment;
  area.addEventListener("input", () => { S.comment = area.value; save(); });
  screen(el("div", {class: "text"}, el("h1", null, T.comment_title), el("label", {for: "comment"}, T.comment), area,
    el("div", {class: "bar"}, button(T.finish, () => {
      S.comment = area.value.slice(0, 500); S.end = new Date().toISOString(); go("send"); }, "primary"))));
}
function result() {
  const planned = S.plan.practice.length + S.plan.block1.length + S.plan.block2.length;
  return {study_id: STUDY.study_id, build_id: STUDY.build_id, pid: S.pid, list: S.list, start: S.start, end: S.end,
          viewport: {width: window.innerWidth, height: window.innerHeight}, dpr: window.devicePixelRatio,
          questions: S.questions, trials: S.trials, comment: S.comment, n_planned: planned,
          complete: S.trials.length === planned};
}
function done() {
  clearSaved();
  S.screen = "done";
  const credits = STUDY.credits_url ? el("p", {class: "center"},
    el("a", {href: STUDY.credits_url, target: "_blank", rel: "noopener noreferrer"}, T.credits_link)) : null;
  message(T.done_title, T.done, el("p", {class: "code"}, STUDY.completion_code), credits);
}
function offerDownload(text) {
  message(null, text, el("div", {class: "bar"}, button(T.download, () => {
    const blob = new Blob([JSON.stringify(result())], {type: "application/json"});
    const a = el("a", {href: URL.createObjectURL(blob), download: "answers_" + S.pid.replace(/[^\w-]/g, "_") + ".json"});
    document.body.append(a); a.click(); a.remove();
    done();
  }, "primary")));
}
async function send() {
  if (!STUDY.submit_url) { offerDownload(T.download_prompt); return; }
  message(null, T.sending);
  for (let attempt = 0; attempt < 3; attempt++) {
    try {
      const r = await fetch(STUDY.submit_url, {method: "POST", headers: {"Content-Type": "application/json"},
                                               body: JSON.stringify(result()), credentials: "omit"});
      if (r.ok) { done(); return; }
    } catch (e) {}
    await new Promise(ok => setTimeout(ok, 1000 * (attempt + 1)));
  }
  offerDownload(T.send_failed);
}

function render() {
  if (!["consent", "declined", "done"].includes(S.screen) && window.innerWidth < STUDY.min_width) {
    message(null, T.small_screen); return;
  }
  const s = S.screen;
  if (s === "consent") consent();
  else if (s === "questions") questions();
  else if (s === "instructions") between_screen(T.instructions_title, T.instructions, () => go("practice"));
  else if (s === "practice_done") between_screen(T.block1_start_title, T.block1_start, () => go("block1"));
  else if (s === "block2_intro") between_screen(T.block2_title, T.block2_instructions, () => go("block2"));
  else if (s === "comment") comment();
  else if (s === "send") send();
  else if (s === "practice" || s === "block1" || s === "block2") {
    const list = S.plan[s];
    if (S.index < list.length) {
      trial(s, list[S.index], list.length);
      const next = list[S.index + 1];
      if (next) (s === "block2" ? [next.top, next.left, next.right] : [next.img])
        .forEach(f => { new Image().src = "img/" + f; });
    } else {
      go(s === "practice" ? "practice_done" : s === "block1" ? (S.plan.block2.length ? "block2_intro" : "comment")
         : "comment");
    }
  }
}

document.addEventListener("keydown", e => {
  if (onKey && !e.repeat && !e.ctrlKey && !e.metaKey && !e.altKey) onKey(e);
});
let wasSmall = window.innerWidth < STUDY.min_width;
window.addEventListener("resize", () => {       // redraw only when the window crosses the limit: an answer in
  const small = window.innerWidth < STUDY.min_width;     // progress or a typed comment is not thrown away
  if (small !== wasSmall) { wasSmall = small; render(); }
});
S = load() || newState();
render();
</script></body></html>
"""


# ---------------------------------------------------------------- simulation

THRESHOLDS = (-1.2, -0.5, 0.0, 0.5, 1.2)


def simulate_answers(study, key, n=50, dprime=1.0, prefer=None, careless=0.0, seed=1):
    """`n` participants' answers as the page would write them. An attentive one sees evidence +d'/2 (photo) or -d'/2
    (render) plus unit noise, cut into the six ratings; in block 2 chooses round r over another with prefer[r] (0.5
    when neither is named). A careless one (share `careless`) presses at random and fast."""
    prefer = prefer or {}
    rng = random.Random(seed)
    images = key["images"]
    out = []
    n_careless = int(round(n * careless))
    lazy = set(rng.sample(range(n), n_careless))
    base = datetime(2030, 1, 1, tzinfo=timezone.utc)
    for i in range(n):
        list_no = i % len(study["lists"])
        plan = participant_plan(study, list_no, rng)
        trials = []
        for block in ("practice", "block1", "block2"):
            for pos, t in enumerate(plan[block]):
                two = block == "block2"
                if i in lazy:
                    rt = rng.uniform(200, 600)
                    response = rng.choice(["left", "right"]) if two else rng.randint(1, RATINGS)
                else:
                    rt = math.exp(rng.gauss(math.log(2200), 0.4))
                    if two:
                        a, b = images[t["left"]], images[t["right"]]
                        if t["kind"] == "degraded":
                            p_left = 0.01 if a["kind"] == "degraded" else 0.99
                        else:
                            pa = prefer.get(a["round"], 1 - prefer.get(b["round"], 0.5))
                            pb = prefer.get(b["round"], 1 - prefer.get(a["round"], 0.5))
                            p_left = pa / (pa + pb) if pa + pb else 0.5
                        response = "left" if rng.random() < p_left else "right"
                    elif t["kind"] == "instructed":
                        response = 1
                    else:
                        mean = dprime / 2 if images[t["img"]]["kind"] == "photo" else -dprime / 2
                        x = rng.gauss(mean, 1)
                        response = 1 + sum(x > c for c in THRESHOLDS)
                rec = {"block": "practice" if block == "practice" else "2" if two else "1", "position": pos + 1,
                       "kind": t["kind"], "check": t["kind"] in ("instructed", "degraded"), "view": t["view"],
                       "images": [t["top"], t["left"], t["right"]] if two else [t["img"]], "response": response,
                       "rt_ms": int(round(rt))}
                if two:
                    rec.update(left=t["left"], right=t["right"])
                trials.append(rec)
        start = base + timedelta(minutes=i)
        out.append({"study_id": study["study_id"], "build_id": study["build_id"], "pid": f"sim{seed}_{i:04d}",
                    "list": list_no, "start": start.isoformat(), "end": (start + timedelta(minutes=12)).isoformat(),
                    "viewport": {"width": 1440, "height": 800}, "dpr": 2, "questions": {}, "trials": trials,
                    "comment": "", "n_planned": len(trials), "complete": True, "simulated": True})
    return out


def write_answers(results, out):
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    for r in results:
        (out / f"answers_{r['pid']}.json").write_text(json.dumps(r), encoding="utf-8")


# ---------------------------------------------------------------- analysis

def wilson(k, n, z=1.96):
    """(share, low, high): the Wilson score interval of k of n."""
    if n == 0:
        return None, None, None
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return p, max(0.0, c - h), min(1.0, c + h)


def sign_test(k, n):
    """Two-sided exact binomial p-value of k of n against 1/2."""
    if n == 0:
        return None
    tail = sum(math.comb(n, i) for i in range(min(k, n - k) + 1)) / 2 ** n
    return min(1.0, 2 * tail)


def d_prime(hits, n_signal, false_alarms, n_noise):
    """d' with 0.5 added to each count (log-linear correction), so that shares of 0 or 1 stay finite."""
    if not n_signal or not n_noise:
        return None
    z = NormalDist().inv_cdf
    return z((hits + 0.5) / (n_signal + 1)) - z((false_alarms + 0.5) / (n_noise + 1))


def auc(signal, noise):
    """Area under the ROC curve: how often a photograph gets a higher rating than a render (ties count half)."""
    if not len(signal) or not len(noise):
        return None
    noise = np.sort(np.asarray(noise))
    s = np.asarray(signal)
    below = np.searchsorted(noise, s, "left")
    upto = np.searchsorted(noise, s, "right")
    return float((below + upto).sum() / 2 / (len(s) * len(noise)))


def read_answers(path):
    """Answer objects from a folder (*.json, *.jsonl), one .json file or a JSON-lines file."""
    path = Path(path)
    files = sorted([*path.glob("*.json"), *path.glob("*.jsonl")]) if path.is_dir() else [path]
    out = []
    for f in files:
        text = f.read_text(encoding="utf-8").strip()
        if not text:
            continue
        try:
            data = json.loads(text)
            out.extend(data if isinstance(data, list) else [data])
        except json.JSONDecodeError:
            out.extend(json.loads(line) for line in text.splitlines() if line.strip())
    return out


def exclusion_reason(a, key, rules):
    """Why a participant's answers are not used, or "" when they are."""
    if a.get("build_id") != key["build_id"]:
        return "other build"
    main = [t for t in a.get("trials", []) if t["block"] != "practice"]
    if not a.get("complete") or len(a.get("trials", [])) < a.get("n_planned", 1) or not main:
        return "incomplete"
    if any(t["kind"] == "instructed" and t["response"] != 1 for t in main):
        return "failed instructed trial"
    failed = 0
    for t in main:
        if t["kind"] == "degraded":
            chosen = t.get(t["response"]) if t["response"] in ("left", "right") else None
            failed += chosen is None or key["images"][chosen]["kind"] == "degraded"
    if failed > rules["max_failed_degraded"]:
        return "failed degraded-image checks"
    if np.median([t["rt_ms"] for t in main]) < rules["median_rt_ms"]:
        return "answered too fast"
    return ""


def _participant_counts(rows, pids, select):
    """[participants x 4]: photo judged photo, photos, renders judged photo, renders, of the rows `select` keeps."""
    index = {p: i for i, p in enumerate(pids)}
    m = np.zeros((len(pids), 4))
    for r in rows:
        if select(r):
            col = 0 if r["kind"] == "photo" else 2
            m[index[r["pid"]], col] += r["rating"] >= 4
            m[index[r["pid"]], col + 1] += 1
    return m


def _interval(values):
    values = values[np.isfinite(values)]
    if not len(values):
        return None, None
    return float(np.percentile(values, 2.5)), float(np.percentile(values, 97.5))


def round_stats(rows, pids, rounds, places, draws, seed):
    """Per render round and place (and "all"): share of renders judged a photograph, d' against the photos of the same
    places, and 95 % intervals from a bootstrap over participants."""
    rng = np.random.default_rng(seed)
    n = len(pids)
    weights = rng.multinomial(n, np.full(n, 1 / n), size=draws) if n else np.zeros((draws, 0))
    ppf = np.vectorize(NormalDist().inv_cdf, otypes=[float])
    out = []
    for rnd in rounds:
        for place in ["all", *places]:
            m = _participant_counts(rows, pids, lambda r: (place == "all" or r["place"] == place)
                                    and r["round"] in ("", rnd))
            h, ns, fa, nn = m.sum(0)
            if not nn:
                continue
            boot = weights @ m
            with np.errstate(invalid="ignore", divide="ignore"):
                share = np.where(boot[:, 3] > 0, boot[:, 2] / boot[:, 3], np.nan)
            ok = (boot[:, 1] > 0) & (boot[:, 3] > 0)
            dp = (ppf((boot[ok, 0] + 0.5) / (boot[ok, 1] + 1)) - ppf((boot[ok, 2] + 0.5) / (boot[ok, 3] + 1))
                  if ok.any() else np.array([]))
            lo, hi = _interval(share)
            dlo, dhi = _interval(np.asarray(dp, float))
            out.append({"round": rnd, "place": place, "n_renders": int(nn), "share_judged_photo": fa / nn,
                        "share_low": lo, "share_high": hi, "n_photos": int(ns), "dprime": d_prime(h, ns, fa, nn),
                        "dprime_low": dlo, "dprime_high": dhi})
    return out


def pair_stats(choices, pids, draws, seed):
    """Block 2: per view and round pair, and per round pair over all views (bootstrap over participants, sign test
    over views). `choices`: {pid, place, view, a, b, chose ("a"/"b"/"")}; a < b."""
    rng = np.random.default_rng(seed)
    n = len(pids)
    index = {p: i for i, p in enumerate(pids)}
    weights = rng.multinomial(n, np.full(n, 1 / n), size=draws) if n else np.zeros((draws, 0))
    views, overall = [], []
    for a, b in sorted({(c["a"], c["b"]) for c in choices}):
        sel = [c for c in choices if (c["a"], c["b"]) == (a, b)]
        wins_a = wins_b = 0
        for place, view in sorted({(c["place"], c["view"]) for c in sel}):
            here = [c for c in sel if (c["place"], c["view"]) == (place, view)]
            nb = sum(c["chose"] == "b" for c in here)
            na = sum(c["chose"] == "a" for c in here)
            share, lo, hi = wilson(nb, na + nb)
            _, alo, ahi = wilson(na, na + nb)
            views.append({"place": place, "view": view, "round_a": a, "round_b": b, "n": na + nb,
                          "cannot_tell": len(here) - na - nb, "share_a": None if share is None else 1 - share,
                          "a_low": alo, "a_high": ahi, "share_b": share, "b_low": lo, "b_high": hi, "p_sign": None})
            wins_a += na > nb
            wins_b += nb > na
        m = np.zeros((n, 2))
        for c in sel:
            if c["chose"]:
                m[index[c["pid"]], 0] += c["chose"] == "b"
                m[index[c["pid"]], 1] += 1
        kb, total = m.sum(0)
        boot = weights @ m
        with np.errstate(invalid="ignore", divide="ignore"):
            shares = np.where(boot[:, 1] > 0, boot[:, 0] / boot[:, 1], np.nan)
        lo, hi = _interval(shares)
        overall.append({"place": "all", "view": "all", "round_a": a, "round_b": b, "n": int(total),
                        "cannot_tell": len(sel) - int(total), "share_a": 1 - kb / total if total else None,
                        "a_low": None if hi is None else 1 - hi, "a_high": None if lo is None else 1 - lo,
                        "share_b": kb / total if total else None, "b_low": lo, "b_high": hi,
                        "views_a": wins_a, "views_b": wins_b, "p_sign": sign_test(wins_b, wins_a + wins_b)})
    return views, overall


def split_half(rows, pids, splits=200, seed=1):
    """Reliability of the per-image shares: correlation between two random halves of the participants over the images
    both halves rated, Spearman-Brown corrected, mean over `splits`. None when it cannot be computed."""
    if len(pids) < 2:
        return None
    images = sorted({r["img"] for r in rows})
    ii, pi = {m: i for i, m in enumerate(images)}, {p: i for i, p in enumerate(pids)}
    yes, cnt = np.zeros((len(pids), len(images))), np.zeros((len(pids), len(images)))
    for r in rows:
        yes[pi[r["pid"]], ii[r["img"]]] += r["rating"] >= 4
        cnt[pi[r["pid"]], ii[r["img"]]] += 1
    rng = np.random.default_rng(seed)
    out = []
    for _ in range(splits):
        order = rng.permutation(len(pids))
        h1, h2 = order[:len(pids) // 2], order[len(pids) // 2:]
        n1, n2 = cnt[h1].sum(0), cnt[h2].sum(0)
        both = (n1 > 0) & (n2 > 0)
        if both.sum() < 3:
            continue
        x, y = yes[h1].sum(0)[both] / n1[both], yes[h2].sum(0)[both] / n2[both]
        if x.std() == 0 or y.std() == 0:
            continue
        r = float(np.corrcoef(x, y)[0, 1])
        if r > -1:
            out.append(max(-1.0, 2 * r / (1 + r)))
    return float(np.mean(out)) if out else None


def analyse(answers, key, rules=None, draws=2000, seed=1, splits=200):
    """All tables from the answers: {participants, images, rounds, pairs, labels, reliability, n_in, n_out}."""
    rules = {**key["exclusion"], **{k: v for k, v in (rules or {}).items() if v is not None}}
    images = key["images"]
    participants, rows, choices, pids, seen = [], [], [], [], set()
    for a in answers:
        pid = str(a.get("pid"))
        reason = exclusion_reason(a, key, rules)
        if not reason and pid in seen:
            reason = "second submission"
        trials = a.get("trials", [])
        mine, pairs = [], []
        if reason != "other build":
            for t in trials:
                if t["block"] == "1" and t["kind"] == "main" and t["images"][0] in images:
                    im = images[t["images"][0]]
                    mine.append({"pid": pid, "img": t["images"][0], "kind": im["kind"], "round": im["round"],
                                 "place": im["place"], "view": im["view"], "rating": int(t["response"])})
                elif t["block"] == "2" and t["kind"] == "main" and t["left"] in images and t["right"] in images:
                    left, right = images[t["left"]], images[t["right"]]
                    first, second = sorted([left["round"], right["round"]])
                    picked = images[t[t["response"]]]["round"] if t["response"] in ("left", "right") else ""
                    pairs.append({"pid": pid, "place": left["place"], "view": left["view"], "a": first, "b": second,
                                  "chose": "a" if picked == first else "b" if picked == second else ""})
        photo = [r["rating"] for r in mine if r["kind"] == "photo"]
        render = [r["rating"] for r in mine if r["kind"] == "render"]
        rts = [t["rt_ms"] for t in trials if t["block"] != "practice"]
        repeats = [(t["images"][0], t["response"]) for t in trials if t["kind"] == "repeat"]
        first = {r["img"]: r["rating"] for r in mine}
        diffs = [abs(first[m] - v) for m, v in repeats if m in first]
        participants.append({
            "pid": pid, "included": int(not reason), "reason": reason, "list": a.get("list"),
            "n_photos": len(photo), "n_renders": len(render), "n_pairs": len(pairs),
            "median_rt_ms": float(np.median(rts)) if rts else None,
            "dprime": d_prime(sum(x >= 4 for x in photo), len(photo), sum(x >= 4 for x in render), len(render)),
            "auc": auc(photo, render),
            "renders_judged_photo": sum(x >= 4 for x in render) / len(render) if render else None,
            "repeat_mean_difference": float(np.mean(diffs)) if diffs else None})
        if not reason:
            seen.add(pid)
            pids.append(pid)
            rows.extend(mine)
            choices.extend(pairs)

    per_image = []
    for name, im in sorted(images.items(), key=lambda kv: (kv[1]["place"], kv[1]["view"], kv[1]["round"])):
        if im["role"] != "single":
            continue
        got = [r["rating"] for r in rows if r["img"] == name]
        share, lo, hi = wilson(sum(x >= 4 for x in got), len(got))
        per_image.append({"image": name, "kind": im["kind"], "round": im["round"], "place": im["place"],
                          "view": im["view"], "n": len(got), "share_judged_photo": share, "low": lo, "high": hi,
                          "mean_rating": float(np.mean(got)) if got else None})
    places = sorted({r["place"] for r in rows})
    pair_views, pair_all = pair_stats(choices, pids, draws, seed + 1)
    return {"participants": participants, "images": per_image,
            "rounds": round_stats(rows, pids, key["rounds"], places, draws, seed),
            "pairs": pair_views + pair_all,
            "labels": [{k: v[k] for k in ("place", "view", "round_a", "round_b", "n", "share_b")} for v in pair_views],
            "reliability": split_half(rows, pids, splits, seed), "n_in": len(pids),
            "n_out": len(participants) - len(pids)}


def _fmt(v):
    if v is None:
        return ""
    if isinstance(v, (float, np.floating)):
        return f"{v:.4g}"
    return v


def _write_csv(path, rows, fields):
    import csv
    with Path(path).open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fields, extrasaction="ignore")
        w.writeheader()
        w.writerows({k: _fmt(r.get(k)) for k in fields} for r in rows)


FIELDS = {
    "participants": ["pid", "included", "reason", "list", "n_photos", "n_renders", "n_pairs", "median_rt_ms",
                     "dprime", "auc", "renders_judged_photo", "repeat_mean_difference"],
    "images": ["image", "kind", "round", "place", "view", "n", "share_judged_photo", "low", "high", "mean_rating"],
    "rounds": ["round", "place", "n_renders", "share_judged_photo", "share_low", "share_high", "n_photos", "dprime",
               "dprime_low", "dprime_high"],
    "pairs": ["place", "view", "round_a", "round_b", "n", "cannot_tell", "share_a", "a_low", "a_high", "share_b",
              "b_low", "b_high", "views_a", "views_b", "p_sign"],
    "labels": ["place", "view", "round_a", "round_b", "n", "share_b"],
}


def summary_md(res):
    def pct(v):
        return "n/a" if v is None else f"{100 * v:.0f} %"

    def num(v):
        return "n/a" if v is None else f"{v:.2f}"

    used = [p for p in res["participants"] if p["included"]]
    reasons = {}
    for p in res["participants"]:
        if not p["included"]:
            reasons[p["reason"]] = reasons.get(p["reason"], 0) + 1
    lines = ["# Photo or simulation? Results", "",
             f"Participants used: {res['n_in']}. Left out: {res['n_out']}"
             + (" (" + ", ".join(f"{k}: {v}" for k, v in sorted(reasons.items())) + ")" if reasons else "") + "."]
    for field, label, chance in (("dprime", "d'", 0), ("auc", "Area under the ROC curve", 0.5)):
        values = [p[field] for p in used if p[field] is not None]
        if values:
            lines.append(f"{label} per participant, mean: {np.mean(values):.2f} ({chance} = they could not tell "
                         "photographs from simulations).")
    lines += ["", "## Part 1: share of renders judged to be a photograph", ""]
    for r in res["rounds"]:
        if r["place"] == "all":
            lines.append(f"- {r['round']}: {pct(r['share_judged_photo'])} (95 % interval {pct(r['share_low'])} to "
                         f"{pct(r['share_high'])}), d' {num(r['dprime'])} ({num(r['dprime_low'])} to "
                         f"{num(r['dprime_high'])})")
    overall = [p for p in res["pairs"] if p["place"] == "all"]
    if overall:
        lines += ["", "## Part 2: which render is closer to the photograph", ""]
        for p in overall:
            lines.append(f"- {p['round_b']} over {p['round_a']}: chosen in {pct(p['share_b'])} (95 % interval "
                         f"{pct(p['b_low'])} to {pct(p['b_high'])}) of {p['n']} comparisons; views where it is ahead: "
                         f"{p['views_b']}, behind: {p['views_a']}, sign test p = "
                         f"{'n/a' if p['p_sign'] is None else format(p['p_sign'], '.3g')}")
    lines += ["", f"Split-half reliability of the per-image shares (Spearman-Brown corrected): "
                  f"{num(res['reliability'])}.", "",
              "The intervals describe the variation between participants for these views; they do not say how the "
              "result would change with other views or places."]
    return "\n".join(lines) + "\n"


def write_results(res, out):
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    for name, fields in FIELDS.items():
        _write_csv(out / f"{name}.csv", res[name], fields)
    (out / "summary.md").write_text(summary_md(res), encoding="utf-8")


# ---------------------------------------------------------------- how many participants

def plan_widths(study, key, ns, dprime=1.0, prefer=None, careless=0.0, reps=20, draws=500, seed=1):
    """[{n, what, width}]: the mean width of the 95 % interval of each main number over `reps` simulated studies."""
    out = []
    for n in ns:
        widths = {}
        for rep in range(reps):
            answers = simulate_answers(study, key, n, dprime, prefer, careless, seed + 1000 * rep + n)
            res = analyse(answers, key, draws=draws, seed=seed + rep, splits=0)
            for r in res["rounds"]:
                if r["place"] == "all" and r["share_low"] is not None:
                    widths.setdefault(f"{r['round']}: share of renders judged a photograph", []).append(
                        r["share_high"] - r["share_low"])
            for p in res["pairs"]:
                if p["place"] == "all" and p["b_low"] is not None:
                    widths.setdefault(f"{p['round_b']} over {p['round_a']}: preference share", []).append(
                        p["b_high"] - p["b_low"])
        out.extend({"n": n, "what": k, "width": float(np.mean(v))} for k, v in widths.items())
    return out


def load_site(site, key=None):
    """(study, key) of a build: `site` is its site/ folder (or the build folder); the key is private/key.json."""
    site = Path(site)
    if not (site / "study.json").exists() and (site / "site" / "study.json").exists():
        site = site / "site"
    study = json.loads((site / "study.json").read_text(encoding="utf-8"))
    key = json.loads(Path(key or site.parent / "private" / "key.json").read_text(encoding="utf-8"))
    if key["build_id"] != study["build_id"]:
        raise ValueError("the key belongs to another build than the site")
    return study, key
