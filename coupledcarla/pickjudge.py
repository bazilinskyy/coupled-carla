"""A model's blind pick on a realism pick page: which of two renders of one spot looks more like a real street?

tools/realism_pick.py makes a page per A/B round for a person: per view the real photo and the two rounds' renders
side by side in random left/right order. A person's picks are the measure that counts, and they are scarce (49 views
on 2026-12-09, none since). This module asks a vision model the same question on the same page (page folder:
key.json and img/), through the Claude Code CLI as coupledcarla/clipcritic.py does, and writes its picks in the
page's own CSV format, so `tools/realism_pick.py tally` reads them like a person's.

How far to trust it: on the round-73 people page (r73a against r73p, Eindhoven centre, TU/e campus, Salamanca) Pavlo
decided 39 views. Sonnet, asked in both orders, decided 27 of those and picked the same render on 26 (96 %); it said
"same" on 12 he decided and picked a side on 5 of the 9 he called the same. Asked in one order only it decided 33
and agreed on 29 (88 %). The spot score agreed with human picks on 46 % of views and SigLIP on 57 % (round 77,
scorecheck77; chance is 50 %). One page of one kind of change (people in the street) is a thin base: `agreement()`
repeats this measurement on every page that has a person's picks, and a round is decided by the model's picks only
for kinds of change on which that agreement has been measured.

Each view is asked twice, with the renders in both orders (`both_orders`): a model can prefer a position, and a pick
that changes with the order is no pick ("same").
"""
import concurrent.futures
import csv
import json
import time
from pathlib import Path

from coupledcarla import clipcritic

FIELDS = ("page", "place", "view", "left_round", "right_round", "choice", "picked_round", "time_utc")  # the page's CSV
CHOICES = ("left", "right", "same")
WORKERS = 4                 # CLI calls at a time
PICK_SCHEMA = {
    "type": "object",
    "properties": {"choice": {"type": "string", "enum": list(CHOICES)}, "reason": {"type": "string"}},
    "required": ["choice", "reason"],
    "additionalProperties": False,
}


def load_page(page_dir):
    """(page id, round A, round B, items) of a pick page folder; each item has place, view, photo, left, right (paths
    relative to the folder), left_round and right_round. `photo` may be missing (a view with no photo)."""
    key = json.loads((Path(page_dir) / "key.json").read_text(encoding="utf-8"))
    return key["page"], key["a"], key["b"], list(key["items"])


def build_prompt(page_dir, item, swapped=False):
    """The question for one view. `swapped`: the page's right render is shown as LEFT (the caller maps the answer
    back)."""
    page_dir = Path(page_dir).resolve()
    first, second = (item["right"], item["left"]) if swapped else (item["left"], item["right"])
    photo = item.get("photo")
    lines = ["Open these images with the Read tool."]
    if photo:
        lines.append(f"PHOTO: {page_dir / photo} is a real photograph of a street.")
    lines += [f"LEFT: {page_dir / first} and RIGHT: {page_dir / second} are two computer renders of the same spot from "
              "the same camera, made with different settings.",
              "Which render looks more like a real street, as a person glancing at both would judge: left, right, or "
              "same when you cannot tell them apart or neither is better? Judge the renders against each other" +
              ("; the photo only shows what the real place is like." if photo else "."),
              "Give the choice and one sentence with the reason."]
    return " ".join(lines)


def _unswap(choice):
    return {"left": "right", "right": "left"}.get(choice, choice)


def judge_view(page_dir, item, model, runner, both_orders=True):
    """{"choice": left|right|same (in the page's own left/right), "reason", "orders": [the raw answers]}."""
    answers = []
    for swapped in ((False, True) if both_orders else (False,)):
        ans = runner(build_prompt(page_dir, item, swapped), PICK_SCHEMA, model, add_dirs=[str(Path(page_dir).resolve())])
        choice = ans.get("choice")
        if choice not in CHOICES:
            raise clipcritic.CriticError(f"pick: no choice in {ans!r}")
        answers.append({"choice": _unswap(choice) if swapped else choice, "reason": str(ans.get("reason", ""))})
    choices = {a["choice"] for a in answers}
    choice = answers[0]["choice"] if len(choices) == 1 else "same"      # a pick that changes with the order is none
    return {"choice": choice, "reason": answers[0]["reason"], "orders": answers}


def judge_page(page_dir, model="sonnet", runner=clipcritic.claude_cli, both_orders=True, workers=WORKERS, log=print):
    """The model's picks on every view of the page, as rows in the page's CSV format (plus `reason`, `orders` and
    `error` for the views whose call failed; those have no choice and tally leaves them out)."""
    page, _a, _b, items = load_page(page_dir)

    def one(item):
        row = {"page": page, "place": item["place"], "view": item["view"], "left_round": item["left_round"],
               "right_round": item["right_round"], "choice": "", "picked_round": "",
               "time_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())}
        try:
            got = judge_view(page_dir, item, model, runner, both_orders)
        except clipcritic.CriticError as err:
            return {**row, "error": str(err)[:300]}
        picked = {"left": item["left_round"], "right": item["right_round"]}.get(got["choice"], "")
        return {**row, "choice": got["choice"], "picked_round": picked, "reason": got["reason"], "orders": got["orders"]}

    with concurrent.futures.ThreadPoolExecutor(max(1, workers)) as pool:
        rows = list(pool.map(one, items))
    failed = sum(1 for r in rows if r.get("error"))
    log(f"pick {page}: {len(rows)} views, {failed} failed calls, model {model}" +
        (", both orders" if both_orders else ""))
    return rows


def write_csv(rows, path):
    """The rows with a choice, in the page's CSV format (tools/realism_pick.py tally reads it)."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=FIELDS, extrasaction="ignore")
        w.writeheader()
        w.writerows(r for r in rows if r.get("choice"))
    return path


def agreement(model_rows, human_rows):
    """How the model's picks compare with a person's on the same views (matched on page, place, view; picks compared
    as rounds, so the two may have seen different left/right orders): `both_decided` views where each picked a
    render and `agree` of those with the same render (`rate`); `human_decided`; `model_same` (the person picked, the
    model could not tell); `model_decided_human_same`; `disagree`: the views where they picked different renders."""
    def key(r):
        return (r["page"], r["place"], r["view"])

    def pick(r):
        if r["choice"] in ("left", "right"):
            return r.get("picked_round") or {"left": r["left_round"], "right": r["right_round"]}[r["choice"]]
        return r["choice"]

    human = {key(r): pick(r) for r in human_rows if r.get("choice")}
    out = {"views": 0, "human_decided": 0, "both_decided": 0, "agree": 0, "model_same": 0,
           "model_decided_human_same": 0, "disagree": []}
    for r in model_rows:
        if not r.get("choice") or key(r) not in human:
            continue
        h, m = human[key(r)], pick(r)
        if h == "mismatch":
            continue
        out["views"] += 1
        h_dec, m_dec = h != "same", m != "same"
        out["human_decided"] += h_dec
        if h_dec and m_dec:
            out["both_decided"] += 1
            if h == m:
                out["agree"] += 1
            else:
                out["disagree"].append({"place": r["place"], "view": r["view"], "human": h, "model": m})
        elif h_dec:
            out["model_same"] += 1
        elif m_dec:
            out["model_decided_human_same"] += 1
    out["rate"] = round(out["agree"] / out["both_decided"], 3) if out["both_decided"] else None
    return out
