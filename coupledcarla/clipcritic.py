"""Clip critic: a reviewer that looks at the picture of a demo clip the way a person does.

clipcheck.py judges a clip from its trial's logs and clipframes.py from the differences between its frames. Neither
sees what a viewer reports first: a hole in the ground, a US sign in Eindhoven, a car without number plates, a crowd
walking on the spot. This module samples frames from the finished mp4, shows them to a vision model through the Claude
Code CLI in headless mode together with a checklist of defect classes (data/critic_checklist.yaml, each from a defect a
person reported) and what the real place has, and collects what it finds:

  stills    single frames every few seconds, judged for the checklist classes of kind `still`
  strips    short runs of frames dt apart composed into one picture, judged for the classes of kind `motion`
  confirm   the serious findings (blocking, major) go once more to a second, stronger model, one call per image,
            which looks itself and rejects what it cannot see there
  report    report.json and report.md in the output folder: verdict, defects per minute, realism 1-5, what most gives
            the picture away as a simulation, and every finding with its image, time and place in the picture

A clip blocks when a blocking finding is confirmed (without confirmation: when one is reported with confidence
UNCONFIRMED_BLOCK or more). calibrate() compares reports with defects a person labelled and with clips known to be
clean, so that models and checklist can be tuned against recall and false positives.

Every model call goes through `runner` (default claude_cli), which tests replace. Pillow is imported only where the
strips are composed. The CLI is tools/clip_critic.py.
"""
import hashlib
import json
import math
import os
import re
import shutil
import subprocess
import tempfile
from pathlib import Path

import yaml

CHECKLIST = Path(__file__).resolve().parent / "data" / "critic_checklist.yaml"
SEVERITIES = ("blocking", "major", "minor")             # worst first (the order of the report)
KINDS = ("still", "motion")                             # judged on single frames | on a strip of frames
FFMPEG_FALLBACK = "/Users/pavlo/micromamba/envs/crowd/bin/ffmpeg"   # this Mac has no ffmpeg on PATH
STILL_WIDTH = 1568          # px: about the largest width a vision model takes without scaling it down itself
TILE_WIDTH = 784            # px per tile of a strip: two columns make STILL_WIDTH
STRIP_GAP = 8               # px of black between a strip's tiles, so that no edge reads as part of the picture
MARGIN_S = 0.4              # no frame closer than this to the clip's start or end (fades, -ss past the last frame)
BATCH = 6                   # stills per reviewer call: more and the model looks at each one less carefully
STRIPS_PER_CALL = 2         # strips per reviewer call (each holds several frames)
TIMEOUT_S = 600             # one CLI call
CONFIRM_MIN_CONFIDENCE = 0.5    # major findings from this confidence go to the confirming model
CONFIRM_MIN_BLOCKING = 0.3      # blocking ones from this: the screening model hedges on what it sees small or briefly
                                # (a person lower than the road at 0.4, walkers stuck in a wall at 0.3), and a
                                # missed blocking defect costs more than one more image for the confirming model
UNCONFIRMED_BLOCK = 0.7     # without confirmation a blocking finding needs this confidence to block
COUNT_CONFIDENCE = 0.5      # findings never sent for confirmation are counted from this confidence
WEIGHTS = {"blocking": 3.0, "major": 1.0, "minor": 0.25}    # of one finding in defects_per_min
ID_BYTES = 1 << 20          # the report identifies its mp4 by the sha1 of the first MiB and the size
STRIP_EVERY_S = 3.0         # one motion strip per this many seconds of clip (at least MIN_STRIPS): with four strips
MIN_STRIPS = 4              # over 25 s a walker stuck for two seconds fell between them (twin_shibuya, 24 s)
SAME_DEFECT_S = 5.0         # findings of one class within this time are one defect in defects_per_min
CALIBRATE_WINDOW_S = 2.5    # a finding this close to a label's time counts as the same defect

# country (a `local` key of the checklist) -> names in a clip's place text that mean it
PLACE_ALIASES = {
    "Netherlands": ("Eindhoven", "TU/e", "Delft", "Hoek van Holland", "Amsterdam", "Rotterdam"),
    "Japan": ("Shibuya", "Tokyo"),
    "Spain": ("Salamanca",),
    "Switzerland": ("Zurich", "Zürich"),
    "United States": ("New York",),
    "France": ("Lyon",),
    "Finland": ("Helsinki",),
    "Ukraine": ("Chernihiv",),
    "Rwanda": ("Kigali",),
}

FINDINGS_SCHEMA = {
    "type": "object",
    "properties": {
        "findings": {"type": "array", "items": {
            "type": "object",
            "properties": {"class": {"type": "string"}, "image": {"type": "string"}, "time_s": {"type": "number"},
                           "where": {"type": "string"}, "what": {"type": "string"},
                           "confidence": {"type": "number", "minimum": 0, "maximum": 1}},
            "required": ["class", "image", "time_s", "where", "what", "confidence"]}},
        "giveaways": {"type": "array", "items": {"type": "string"}, "maxItems": 3},
        "realism": {"type": "integer", "minimum": 1, "maximum": 5},
    },
    "required": ["findings", "giveaways", "realism"],
}

CONFIRM_SCHEMA = {
    "type": "object",
    "properties": {"verdicts": {"type": "array", "items": {
        "type": "object",
        "properties": {"index": {"type": "integer"}, "confirmed": {"type": "boolean"}, "reason": {"type": "string"}},
        "required": ["index", "confirmed", "reason"]}}},
    "required": ["verdicts"],
}


class CriticError(RuntimeError):
    """A review that could not be made (no ffmpeg or claude, a failed call): never the same as a clean clip."""


# ---- checklist --------------------------------------------------------------------------------------------------

def load_checklist(path=None):
    """The checklist (default: the packaged one) as {"version", "classes", "local"}, checked."""
    path = Path(path or CHECKLIST)
    data = yaml.safe_load(path.read_text()) or {}
    classes = data.get("classes") or []
    if not classes:
        raise ValueError(f"{path}: no classes")
    seen = set()
    for c in classes:
        cid = c.get("id")
        if not cid or cid in seen:
            raise ValueError(f"{path}: class id {cid!r} is missing or used twice")
        seen.add(cid)
        if c.get("severity") not in SEVERITIES:
            raise ValueError(f"{path}: class {cid}: severity {c.get('severity')!r} is not one of {SEVERITIES}")
        if c.get("kind") not in KINDS:
            raise ValueError(f"{path}: class {cid}: kind {c.get('kind')!r} is not one of {KINDS}")
        if not c.get("look_for"):
            raise ValueError(f"{path}: class {cid}: no look_for")
    return {"version": data.get("version"), "classes": classes, "local": data.get("local") or {}}


def _named(name, text):
    return re.search(rf"(?<!\w){re.escape(name)}(?!\w)", text, re.IGNORECASE) is not None


def countries(checklist, clip):
    """The `local` keys that the clip's place text (or its `country`) names, directly or through PLACE_ALIASES."""
    text = f"{clip.get('place') or ''} | {clip.get('country') or ''}"
    return [k for k in checklist.get("local") or {}
            if any(_named(n, text) for n in (k,) + PLACE_ALIASES.get(k, ()))]


def local_facts(checklist, clip):
    """What the real place has, for the countries of the clip."""
    return [fact for k in countries(checklist, clip) for fact in checklist["local"][k] or []]


# ---- frames -----------------------------------------------------------------------------------------------------

def sample_times(duration_s, every_s=2.0, max_frames=12, margin_s=MARGIN_S):
    """Evenly spaced still times inside [margin, duration - margin], at most every_s apart unless that would take
    more than max_frames (then wider apart)."""
    duration_s = float(duration_s)
    usable = duration_s - 2 * margin_s
    n = min(int(max_frames), int(math.ceil(usable / every_s - 1e-9)) + 1) if usable > 0 else 1
    if n <= 1:
        return [round(duration_s / 2, 3)]
    return [round(margin_s + usable * i / (n - 1), 3) for i in range(n)]


def strip_times(duration_s, n_strips=4, frames=4, dt_s=0.5):
    """n_strips strips spread over the clip, each `frames` times dt_s apart. A clip too short for one strip gets one
    with a smaller dt; strips that would start at the same time are made once."""
    duration_s = float(duration_s)
    margin = min(MARGIN_S, duration_s / 4)
    usable = max(0.0, duration_s - 2 * margin)
    if frames > 1:
        dt_s = min(dt_s, usable / (frames - 1))
    room = max(0.0, usable - (frames - 1) * dt_s)
    if n_strips <= 1:
        starts = [margin + room / 2]
    else:
        starts = [margin + room * i / (n_strips - 1) for i in range(n_strips)]
    starts = sorted({round(s, 3) for s in starts}) if n_strips > 0 else []
    return [[round(s + k * dt_s, 3) for k in range(frames)] for s in starts]


def ffmpeg_bin():
    """$COUPLED_FFMPEG, else ffmpeg on PATH, else FFMPEG_FALLBACK."""
    found = os.environ.get("COUPLED_FFMPEG") or shutil.which("ffmpeg")
    if found:
        return found
    if Path(FFMPEG_FALLBACK).exists():
        return FFMPEG_FALLBACK
    raise CriticError("no ffmpeg: set COUPLED_FFMPEG or put ffmpeg on PATH")


def _run(argv):
    try:
        res = subprocess.run(argv, capture_output=True, text=True, stdin=subprocess.DEVNULL, timeout=TIMEOUT_S)
    except (OSError, subprocess.TimeoutExpired) as err:
        raise CriticError(f"{argv[0]}: {err}") from None
    if res.returncode:
        raise CriticError(f"{argv[0]} failed ({res.returncode}): {(res.stderr or res.stdout)[-500:]}")
    return res


def probe_duration(mp4):
    """The mp4's length in seconds (the ffprobe next to ffmpeg_bin())."""
    ffmpeg = Path(ffmpeg_bin())
    probe = ffmpeg.with_name(ffmpeg.name.replace("ffmpeg", "ffprobe"))
    res = _run([str(probe), "-v", "error", "-show_entries", "format=duration", "-of",
                "default=noprint_wrappers=1:nokey=1", str(mp4)])
    try:
        return float(res.stdout.strip())
    except ValueError:
        raise CriticError(f"no duration for {mp4}: {res.stdout[:200]!r}") from None


def extract_frame(mp4, t, out_path, width=STILL_WIDTH):
    """The frame at t seconds as a JPEG `width` px wide."""
    out_path = Path(out_path)
    out_path.unlink(missing_ok=True)        # ffmpeg exits 0 without a frame past the end: no stale file may stay
    _run([ffmpeg_bin(), "-nostdin", "-v", "error", "-y", "-ss", f"{t:.3f}", "-i", str(mp4), "-frames:v", "1",
          "-vf", f"scale={int(width)}:-2", "-q:v", "3", str(out_path)])
    if not out_path.exists():
        raise CriticError(f"no frame at {t:.2f} s of {mp4}")
    return out_path


def extract_stills(mp4, times, out_dir):
    """[{"t", "path"}] of the frames at `times`, as out_dir/still_012.5s.jpg."""
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    out = []
    for t in times:
        path = out_dir / f"still_{t:05.1f}s.jpg"
        extract_frame(mp4, t, path)
        out.append({"t": float(t), "path": str(path.resolve())})
    return out


def make_strip(mp4, times, out_path, tile_width=TILE_WIDTH):
    """The frames at `times` in one picture, two columns, left to right and top to bottom, each labelled with its
    time; -> {"t0", "times", "path"}."""
    from PIL import Image, ImageDraw, ImageFont

    out_path = Path(out_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    tiles = []
    with tempfile.TemporaryDirectory() as tmp:
        for i, t in enumerate(times):
            path = Path(tmp) / f"tile_{i}.jpg"
            extract_frame(mp4, t, path, width=tile_width)
            with Image.open(path) as im:
                tiles.append(im.convert("RGB"))
    w, h = tiles[0].size
    cols, rows = min(2, len(tiles)), (len(tiles) + 1) // 2
    sheet = Image.new("RGB", (w * cols + STRIP_GAP * (cols - 1), h * rows + STRIP_GAP * (rows - 1)))
    font = ImageFont.load_default()
    for i, (tile, t) in enumerate(zip(tiles, times)):
        text = f"{t:.1f} s"
        box = ImageDraw.Draw(tile).textbbox((0, 0), text, font=font)
        label = Image.new("RGB", (box[2] + 6, box[3] + 6))
        ImageDraw.Draw(label).text((3, 3), text, fill=(255, 255, 255), font=font)
        scale = max(1, round(tile_width / 390))         # the default font is small: enlarge the whole box
        tile.paste(label.resize((label.width * scale, label.height * scale), Image.NEAREST), (0, 0))
        sheet.paste(tile, ((i % 2) * (w + STRIP_GAP), (i // 2) * (h + STRIP_GAP)))
    sheet.save(out_path, quality=90)
    return {"t0": float(times[0]), "times": [float(t) for t in times], "path": str(out_path.resolve())}


def strips_for(duration_s):
    """How many motion strips a clip of this length gets when none is asked for."""
    return max(MIN_STRIPS, int(-(-float(duration_s) // STRIP_EVERY_S)))


def prepare(mp4, out_dir, every_s=2.0, max_frames=12, n_strips=None):
    """(duration, stills, strips) of the mp4, the pictures written to out_dir/frames. n_strips None: strips_for()."""
    duration = probe_duration(mp4)
    n_strips = strips_for(duration) if n_strips is None else n_strips
    frames = Path(out_dir) / "frames"
    frames.mkdir(parents=True, exist_ok=True)
    stills = extract_stills(mp4, sample_times(duration, every_s, max_frames), frames)
    strips = [make_strip(mp4, times, frames / f"strip_{times[0]:05.1f}s.jpg")
              for times in strip_times(duration, n_strips)]
    return duration, stills, strips


# ---- prompts and the model --------------------------------------------------------------------------------------

def _image_line(img):
    if "times" in img:
        return f"- {img['path']}  (strip; tiles in reading order at {', '.join(f'{t:.1f} s' for t in img['times'])})"
    return f"- {img['path']}  (at {img['t']:.1f} s)"


def _clip_lines(clip):
    return [f"- {key}: {' '.join(str(clip.get(key) or 'unknown').split())}"
            for key in ("title", "place", "role", "when", "agents", "notice")]


def build_prompt(clip, checklist, images, kind, references=()):
    """The text of one reviewer call over `images` (stills or strips) for the checklist classes of `kind`."""
    here = countries(checklist, clip)
    out = ["These are frames of a video clip from a driving simulator that is meant to look and behave like the real "
           "place named below. Review them like a critical viewer who knows that place. Report only what is visible "
           "in these frames. Do not report the rendering style in general, and do not invent problems: an empty list "
           "of findings is a valid answer.",
           "", "The clip:", *_clip_lines(clip)]
    facts = local_facts(checklist, clip)
    if facts:
        out += ["", "What the real place has:", *[f"- {f}" for f in facts]]
    out += ["", "Defect classes to look for (class id, severity, what it is):"]
    for c in checklist["classes"]:
        if c["kind"] != kind or c.get("where", "all") not in ("all", *here):
            continue
        out.append(f"- {c['id']} ({c['severity']}): {' '.join(c['look_for'].split())}")
        if c.get("seen"):
            out.append(f"  example of a past report: {c['seen']}")
    out += ["", "Open each of these images with the Read tool and look at it:", *[_image_line(i) for i in images]]
    if kind == "motion":
        out.append("Each image is a strip: frames of one moment in a two-column grid, read left to right and top to "
                   "bottom, each labelled with its time. Compare the tiles to judge what moves and how.")
    if references:
        out += ["", "Real photos of this place, not from the same viewpoint, for comparison only (report nothing "
                    "about the photos themselves):", *[f"- {os.path.abspath(r)}" for r in references]]
    out += ["", "Answer with:",
            "- findings: one entry per defect, each with class (a class id from the list above), image (the image's "
            "file name), time_s (seconds in the clip; in a strip, the time of the tile that shows it), where (where in "
            "the frame, in words, e.g. \"lower left, on the cycle path\"), what (what is wrong, one sentence) and "
            "confidence (0 to 1).",
            "- giveaways: up to three short phrases for what most gives the picture away as a simulation, the most "
            "obvious first.",
            "- realism: 1 to 5 (5 = could pass for dashcam or phone footage of the place)."]
    return "\n".join(out)


def build_confirm_prompt(clip, checklist, image, findings):
    """The text of one confirming call: the claims about one image, numbered from 0."""
    looks = {c["id"]: " ".join(c["look_for"].split()) for c in checklist["classes"]}
    out = ["A reviewer claims the defects below about a frame of a driving simulator clip that is meant to look and "
           "behave like a real place. Open the image with the Read tool and look at it yourself. For each claim say "
           "whether it is really visible and really a defect for this place. Be strict: when unsure, reject.",
           "", "The clip:", *_clip_lines(clip)]
    facts = local_facts(checklist, clip)
    if facts:
        out += ["", "What the real place has:", *[f"- {f}" for f in facts]]
    out += ["", "The image:", _image_line(image), "", "The claims:"]
    for i, f in enumerate(findings):
        out.append(f"{i}. {f['class']} at {f.get('time_s', 0):.1f} s, {f.get('where', '')}: {f.get('what', '')} "
                   f"(the class means: {looks.get(f['class'], '')})")
    out += ["", "Answer with verdicts: for every claim its index, confirmed (true or false) and reason (one "
                "sentence)."]
    return "\n".join(out)


def claude_cli(prompt, schema, model, timeout_s=TIMEOUT_S, add_dirs=()):
    """One headless Claude Code call that may only read files; the answer as a dict following `schema`."""
    binary = os.environ.get("COUPLED_CLAUDE") or shutil.which("claude")
    if not binary:
        raise CriticError("no claude CLI: set COUPLED_CLAUDE or put claude on PATH")
    argv = [binary, "-p", prompt, "--model", model, "--allowedTools", "Read", "--output-format", "json",
            "--json-schema", json.dumps(schema), "--setting-sources", "", "--strict-mcp-config"]
    for d in add_dirs:
        argv += ["--add-dir", str(d)]
    try:
        res = subprocess.run(argv, capture_output=True, text=True, stdin=subprocess.DEVNULL, timeout=timeout_s)
    except (OSError, subprocess.TimeoutExpired) as err:
        # not str(err): a timeout's message repeats the whole prompt
        raise CriticError(f"claude ({model}): {type(err).__name__} after at most {timeout_s} s") from None
    fail = f"claude ({model}) exit {res.returncode}: stdout {res.stdout[:500]!r} stderr {res.stderr[:500]!r}"
    if res.returncode:
        raise CriticError(fail)
    try:
        top = json.loads(res.stdout)
        if top.get("is_error"):
            raise CriticError(fail)
        answer = top.get("structured_output")
        if not isinstance(answer, dict):
            text = top["result"].strip()
            fence = re.search(r"```(?:json)?\s*(.*?)```", text, re.DOTALL)
            answer = json.loads(fence.group(1) if fence and not text.startswith("{") else text)
    except (ValueError, KeyError, TypeError, AttributeError):
        raise CriticError(fail) from None
    if not isinstance(answer, dict):
        raise CriticError(fail)
    return answer


def _dirs(paths):
    return sorted({os.path.dirname(os.path.abspath(p)) for p in paths})


def review_calls(stills, strips, batch=BATCH):
    """[(kind, images)] of the reviewer calls: `batch` stills or STRIPS_PER_CALL strips each."""
    return ([("still", stills[i:i + batch]) for i in range(0, len(stills), batch)]
            + [("motion", strips[i:i + STRIPS_PER_CALL]) for i in range(0, len(strips), STRIPS_PER_CALL)])


def _number(value, default=0.0):
    try:
        value = float(value)
    except (TypeError, ValueError):
        return default
    return value if math.isfinite(value) else default


def screen(clip, checklist, stills, strips, model, runner, batch=BATCH, references=()):
    """The first pass: {"findings", "giveaways" (a list per call), "realism" (one per call), "dropped", "calls"}.
    A finding of an unknown class, of a class of the other kind, or about an image that was not in its call is
    dropped. A still's finding gets that still's time; a strip's keeps the model's time when it lies in the strip."""
    by_id = {c["id"]: c for c in checklist["classes"]}
    out = {"findings": [], "giveaways": [], "realism": [], "dropped": 0, "calls": 0}
    for kind, images in review_calls(stills, strips, batch):
        answer = runner(build_prompt(clip, checklist, images, kind, references), FINDINGS_SCHEMA, model,
                        add_dirs=_dirs([i["path"] for i in images] + list(references)))
        out["calls"] += 1
        names = {os.path.basename(i["path"]): i for i in images}
        for raw in answer.get("findings") or []:
            cls = by_id.get(raw.get("class"))
            image = names.get(os.path.basename(str(raw.get("image"))))
            if cls is None or cls["kind"] != kind or image is None:
                out["dropped"] += 1
                continue
            t = _number(raw.get("time_s"), image.get("t", image.get("t0")))
            if "times" not in image:
                t = image["t"]
            elif not image["times"][0] - 0.05 <= t <= image["times"][-1] + 0.05:
                t = image["times"][0]
            out["findings"].append({
                "class": cls["id"], "kind": cls["kind"], "severity": cls["severity"],
                "image": os.path.basename(image["path"]), "path": image["path"], "time_s": round(float(t), 3),
                "where": str(raw.get("where") or ""), "what": str(raw.get("what") or ""),
                "confidence": min(1.0, max(0.0, _number(raw.get("confidence")))), "confirmed": None})
        out["giveaways"].append([str(g) for g in (answer.get("giveaways") or [])[:3]])
        realism = _number(answer.get("realism"))
        if 1 <= realism <= 5:
            out["realism"].append(int(round(realism)))
    return out


def confirm(clip, checklist, findings, model, runner, min_confidence=CONFIRM_MIN_CONFIDENCE,
            min_blocking=CONFIRM_MIN_BLOCKING):
    """Ask the stronger model about the major findings of confidence >= min_confidence and the blocking ones of
    confidence >= min_blocking, one call per image; sets their "confirmed" (True/False; a claim left unanswered is rejected) and "confirm_reason". The others
    keep confirmed None. Returns the number of calls."""
    by_image = {}
    for f in findings:
        f.setdefault("confirmed", None)
        if f["confidence"] >= {"blocking": min_blocking, "major": min_confidence}.get(f["severity"], 2.0):
            by_image.setdefault(f["path"], []).append(f)
    for path, claims in by_image.items():
        image = {"path": path, "t": claims[0]["time_s"]}
        stem = re.match(r"(still|strip)_([\d.]+)s", os.path.basename(path))
        if stem:        # the image's own times, not the first claim's
            t0 = float(stem.group(2))
            image = {"path": path, "t": t0}
            if stem.group(1) == "strip":
                image["times"] = sorted({t0, *[c["time_s"] for c in claims]})
        answer = runner(build_confirm_prompt(clip, checklist, image, claims), CONFIRM_SCHEMA, model,
                        add_dirs=_dirs([path]))
        verdicts = {v.get("index"): v for v in answer.get("verdicts") or []}
        for i, f in enumerate(claims):
            v = verdicts.get(i)
            f["confirmed"] = bool(v and v.get("confirmed") is True)
            f["confirm_reason"] = str(v.get("reason") or "") if v else "no verdict returned"
    return len(by_image)


# ---- verdict and report -----------------------------------------------------------------------------------------

def rank_giveaways(giveaways):
    """The phrases ranked by the number of calls that named them (case, spacing and a final full stop aside), ties
    in the order first named. `giveaways` is a list per call (a plain string counts as a call of its own)."""
    count, first = {}, {}
    for call in giveaways or []:
        keys = []
        for phrase in [call] if isinstance(call, str) else call:
            key = " ".join(str(phrase).lower().split()).rstrip(".")
            if key and key not in keys:
                keys.append(key)
                first.setdefault(key, " ".join(str(phrase).split()).rstrip("."))
        for key in keys:
            count[key] = count.get(key, 0) + 1
    return [first[k] for k in sorted(first, key=lambda k: -count[k])]


def summarise(findings, duration_s, giveaways, realism):
    """Verdict and numbers of a clip. A run counts as confirmed when any finding has a verdict. Then only confirmed
    blocking findings block and only confirmed serious findings count; minor ones are never sent for confirmation and
    count from COUNT_CONFIDENCE in either kind of run. defects_per_min counts findings of one class within
    SAME_DEFECT_S of clip time once (the same thing seen in several frames); the counts keep every finding."""
    confirmed_run = any(f.get("confirmed") is not None for f in findings)
    if confirmed_run:
        blocking = any(f["severity"] == "blocking" and f.get("confirmed") is True for f in findings)
    else:
        blocking = any(f["severity"] == "blocking" and f["confidence"] >= UNCONFIRMED_BLOCK for f in findings)
    per_class, per_severity, weighted, seen = {}, {s: 0 for s in SEVERITIES}, 0.0, set()
    for f in findings:
        if confirmed_run and f["severity"] != "minor":
            counted = f.get("confirmed") is True
        else:
            counted = f["confidence"] >= COUNT_CONFIDENCE
        if counted:
            per_class[f["class"]] = per_class.get(f["class"], 0) + 1
            per_severity[f["severity"]] += 1
            same = (f["class"], int(_number(f.get("time_s")) // SAME_DEFECT_S))   # one bus seen in three frames
            if same not in seen:
                seen.add(same)
                weighted += WEIGHTS[f["severity"]]
    realism = [float(r) for r in realism or []]
    return {"blocking": blocking, "counts": {"per_class": per_class, "per_severity": per_severity},
            "defects_per_min": round(weighted / (duration_s / 60.0), 2) if duration_s > 0 else 0.0,
            "realism_mean": round(sum(realism) / len(realism), 2) if realism else None,
            "giveaways": rank_giveaways(giveaways)}


def mp4_id(mp4):
    """Which file a report is about: sha1 of its first MiB and its size."""
    with open(mp4, "rb") as fh:
        head = fh.read(ID_BYTES)
    return f"{hashlib.sha1(head).hexdigest()}-{os.path.getsize(mp4)}"


def report_markdown(report):
    s = report["summary"]
    realism = "-" if s["realism_mean"] is None else f"{s['realism_mean']:.1f}"
    out = [f"# Clip critic: {report['clip']}", "",
           f"**{'BLOCKING' if s['blocking'] else 'not blocking'}**: {s['defects_per_min']:.1f} weighted defects per "
           f"minute, realism {realism} of 5, {report['duration_s']:.1f} s", "",
           f"Screened by {report['models']['screen']}"
           + (f", confirmed by {report['models']['confirm']}" if report["models"]["confirm"] else ", not confirmed")
           + f"; checklist version {report['checklist_version']}; {report['calls']} model calls.", "",
           "| severity | counted findings |", "| --- | --- |",
           *[f"| {sev} | {s['counts']['per_severity'][sev]} |" for sev in SEVERITIES], "",
           "| class | counted findings |", "| --- | --- |",
           *[f"| {c} | {n} |" for c, n in sorted(s["counts"]["per_class"].items(), key=lambda kv: (-kv[1], kv[0]))],
           "", "## Findings", ""]
    state = {True: "confirmed", False: "rejected", None: "unchecked"}
    for f in sorted(report["findings"], key=lambda f: (SEVERITIES.index(f["severity"]), f["time_s"])):
        out.append(f"- {f['severity']} {f['class']} at {f['time_s']:.1f} s ({f['image']}), {f['where']}: {f['what']} "
                   f"[{state[f.get('confirmed')]}, confidence {f['confidence']:.2f}"
                   + (f"; {f['confirm_reason']}" if f.get("confirm_reason") else "") + "]")
    if not report["findings"]:
        out.append("None.")
    out += ["", "## What gives it away", ""]
    out += [f"{i}. {g}" for i, g in enumerate(s["giveaways"], 1)] or ["Nothing named."]
    return "\n".join(out) + "\n"


def review_clip(mp4, clip, out_dir, screen_model="sonnet", confirm_model="opus", every_s=2.0, max_frames=12,
                n_strips=None, confirm_findings=True, references=(), runner=claude_cli, checklist=None, log=print):
    """Review one clip and write out_dir/frames/, report.json and report.md; returns the report."""
    mp4, out_dir = Path(mp4), Path(out_dir)
    if not mp4.is_file():
        raise CriticError(f"no mp4 {mp4}")
    checklist = checklist or load_checklist()
    name = clip.get("name") or mp4.stem
    references = [os.path.abspath(r) for r in references]
    out_dir.mkdir(parents=True, exist_ok=True)
    for old in ("report.json", "report.md"):        # a failed review must not leave the last take's verdict
        (out_dir / old).unlink(missing_ok=True)
    duration, stills, strips = prepare(mp4, out_dir, every_s, max_frames, n_strips)
    log(f"{name}: {len(stills)} stills and {len(strips)} strips to {screen_model}")
    first = screen(clip, checklist, stills, strips, screen_model, runner, references=references)
    findings, calls = first["findings"], first["calls"]
    if confirm_findings:
        n = confirm(clip, checklist, findings, confirm_model, runner)
        log(f"{name}: {len(findings)} findings, {n} images checked by {confirm_model}")
        calls += n
    report = {"clip": name, "mp4": str(mp4.resolve()), "id": mp4_id(mp4),
              "models": {"screen": screen_model, "confirm": confirm_model if confirm_findings else None},
              "checklist_version": checklist["version"], "duration_s": duration, "findings": findings,
              "dropped": first["dropped"],
              "summary": summarise(findings, duration, first["giveaways"], first["realism"]), "calls": calls}
    (out_dir / "report.json").write_text(json.dumps(report, indent=1))
    (out_dir / "report.md").write_text(report_markdown(report))
    return report


# ---- calibration ------------------------------------------------------------------------------------------------

def calibrate(labels, reports, window_s=CALIBRATE_WINDOW_S, clean=()):
    """Compare reports ({clip name: report}) with defects a person labelled ([{"clip", "class", "t"?, "note",
    "accept"?}], or the labels file's {"labels": [...], "clean": [names]}). A label is hit by a finding that was not
    rejected, of its class or an accepted one, within window_s of t when t is given; the hit is solid when that
    finding was confirmed or has a confidence of COUNT_CONFIDENCE or more. A class match is not proof that the
    finding names the labelled defect (two different faults of one class in one clip): "matches" pairs every hit
    label with its best finding, for a person to read. On clean clips, serious findings
    that were confirmed (or, unconfirmed, of confidence >= UNCONFIRMED_BLOCK) are false positives. A label of a clip
    without a report is a miss; all such clips are listed in "no_report"."""
    if isinstance(labels, dict):
        labels, clean = labels.get("labels") or [], list(clean) + list(labels.get("clean") or [])
    per_class, misses, matches, absent = {}, [], [], set()
    for lab in labels:
        wanted = {lab["class"], *(lab.get("accept") or [])}
        rep = reports.get(lab["clip"])
        if rep is None:
            absent.add(lab["clip"])
        found = [f for f in (rep or {}).get("findings") or []
                 if f["class"] in wanted and f.get("confirmed") is not False
                 and (lab.get("t") is None or abs(f["time_s"] - float(lab["t"])) <= window_s)]
        c = per_class.setdefault(lab["class"], {"labels": 0, "hits": 0, "solid": 0})
        c["labels"] += 1
        if not found:
            misses.append(lab)
            continue
        best = max(found, key=lambda f: (f.get("confirmed") is True, f["confidence"]))
        solid = best.get("confirmed") is True or best["confidence"] >= COUNT_CONFIDENCE
        c["hits"] += 1
        c["solid"] += int(solid)
        matches.append({"label": lab, "finding": best, "solid": solid})
    false, blocked = {}, []
    for name in clean:
        rep = reports.get(name)
        if rep is None:
            absent.add(name)
            continue
        false[name] = sum(
            1 for f in rep.get("findings") or [] if f["severity"] in ("blocking", "major")
            and (f.get("confirmed") is True
                 or (f.get("confirmed") is None and f["confidence"] >= UNCONFIRMED_BLOCK)))
        if (rep.get("summary") or {}).get("blocking"):
            blocked.append(name)
    hits, solid = len(matches), sum(1 for m in matches if m["solid"])
    return {"labels": len(labels), "hits": hits, "recall": round(hits / len(labels), 3) if labels else None,
            "solid_hits": solid, "solid_recall": round(solid / len(labels), 3) if labels else None,
            "per_class": per_class, "misses": misses, "matches": matches, "clean": false, "clean_blocking": blocked,
            "no_report": sorted(absent)}


# ---- the scorecard: one page of numbers for a round ----------------------------------------------------------------

def scorecard(reports, picks=None, fps=None, before=None):
    """The numbers a round is judged by, from critic reports ({clip: report}), pick tallies ({who: the "all" entry of
    tools/realism_pick.py tally}) and frame rates ({view: frames per second}):

      defects_per_min   weighted critic defects per minute over all clips (blocking 3, major 1, minor 0.25; one
                        defect seen in several frames counts once), the number to bring down
      blocked           the clips with a confirmed blocking defect: none may be published
      classes           confirmed findings per class over all clips, most frequent first: what to work on next
      picks             per judge, how often round B's render was picked over round A's
      fps               the slowest and the median view

    `before`: an earlier scorecard; then "change" holds defects_per_min now minus then, overall and per clip that is
    in both (negative is better)."""
    clips, classes, weighted, minutes = {}, {}, 0.0, 0.0
    for name, rep in sorted(reports.items()):
        summary, dur = rep.get("summary") or {}, float(rep.get("duration_s") or 0.0)
        clips[name] = {"defects_per_min": summary.get("defects_per_min"), "blocking": bool(summary.get("blocking")),
                       "realism": summary.get("realism_mean"), "duration_s": dur,
                       "giveaway": (summary.get("giveaways") or [None])[0], "id": rep.get("id")}
        weighted += float(summary.get("defects_per_min") or 0.0) * dur / 60.0
        minutes += dur / 60.0
        for cls, n in ((summary.get("counts") or {}).get("per_class") or {}).items():
            classes[cls] = classes.get(cls, 0) + n
    card = {"clips": clips, "defects_per_min": round(weighted / minutes, 2) if minutes else None,
            "blocked": sorted(n for n, c in clips.items() if c["blocking"]),
            "classes": dict(sorted(classes.items(), key=lambda kv: (-kv[1], kv[0]))),
            "picks": {who: {k: t[k] for k in ("b", "n", "b_wins", "a_wins", "same", "rate", "ci95", "p")}
                      for who, t in (picks or {}).items()},
            "fps": None}
    rates = sorted(float(v) for v in (fps or {}).values())
    if rates:
        card["fps"] = {"views": len(rates), "min": rates[0], "median": rates[len(rates) // 2]}
    if before:
        both = {n: round(c["defects_per_min"] - before["clips"][n]["defects_per_min"], 2) for n, c in clips.items()
                if n in before.get("clips", {}) and c["defects_per_min"] is not None
                and before["clips"][n].get("defects_per_min") is not None}
        card["change"] = {"clips": both,
                          "defects_per_min": None if None in (card["defects_per_min"], before.get("defects_per_min"))
                          else round(card["defects_per_min"] - before["defects_per_min"], 2)}
    return card


def scorecard_markdown(card):
    change = card.get("change") or {}

    def delta(v):
        return "" if v is None else f" ({v:+.2f})"

    out = ["# Realism scorecard", "",
           f"Critic defects per minute over {len(card['clips'])} clips: **{card['defects_per_min']}**"
           f"{delta(change.get('defects_per_min'))}; blocked clips: "
           f"{', '.join(card['blocked']) or 'none'}.", "",
           "| clip | defects/min | blocking | realism (1-5) | gives it away |", "|---|---|---|---|---|"]
    for name, c in card["clips"].items():
        out.append(f"| {name} | {c['defects_per_min']}{delta((change.get('clips') or {}).get(name))} | "
                   f"{'yes' if c['blocking'] else 'no'} | {c['realism']} | {c['giveaway'] or ''} |")
    if card["classes"]:
        out += ["", "Confirmed findings per class: " + ", ".join(f"{k} {v}" for k, v in card["classes"].items()) + "."]
    for who, t in card["picks"].items():
        out += ["", f"Blind pick, {who}: {t['b']} picked in {t['b_wins']} of {t['n']} decided views "
                    f"({t['rate']:.0%}, 95 % interval {t['ci95'][0]:.0%} to {t['ci95'][1]:.0%}; {t['same']} the same)."]
    if card["fps"]:
        out += ["", f"Frame rate over {card['fps']['views']} views: slowest {card['fps']['min']:g}, median "
                    f"{card['fps']['median']:g} frames per second."]
    return "\n".join(out) + "\n"
