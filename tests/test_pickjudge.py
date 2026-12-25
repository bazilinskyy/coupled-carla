"""The model's picks on a realism pick page (coupledcarla/pickjudge.py): no model, no network; a fake runner."""
import csv
import json
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))

from coupledcarla import clipcritic, pickjudge as pj  # noqa: E402


def make_page(tmp_path, n=4, photo=True):
    page = tmp_path / "rA_vs_rB"
    (page / "img").mkdir(parents=True)
    items = []
    for i in range(n):
        b_left = i % 2 == 0                         # round B is the left render on even views
        it = {"place": "ehv" if i < 3 else "tue", "view": f"v{i}", "left": f"img/v{i}_l.jpg",
              "right": f"img/v{i}_r.jpg", "left_round": "rB" if b_left else "rA",
              "right_round": "rA" if b_left else "rB"}
        if photo:
            it["photo"] = f"img/v{i}_p.jpg"
        items.append(it)
    (page / "key.json").write_text(json.dumps({"page": "rA_vs_rB", "a": "rA", "b": "rB", "items": items}))
    return page, items


def prefers_b(prompt, schema, model, add_dirs=()):
    """A judge that always finds round B: it reads which file is LEFT from the prompt (B is `_l` on even views)."""
    left = prompt.split("LEFT: ")[1].split(" ")[0]
    view = int(Path(left).name[1])
    b_is_l = view % 2 == 0
    shown_l = left.endswith("_l.jpg")
    return {"choice": "left" if shown_l == b_is_l else "right", "reason": "more people"}


def prefers_left(prompt, schema, model, add_dirs=()):
    return {"choice": "left", "reason": "the first one"}


def test_prompt_names_the_files_and_swaps(tmp_path):
    page, items = make_page(tmp_path)
    p = pj.build_prompt(page, items[0])
    assert f"PHOTO: {page.resolve() / 'img/v0_p.jpg'}" in p
    assert p.index("v0_l.jpg") < p.index("v0_r.jpg") and "LEFT:" in p and "RIGHT:" in p
    s = pj.build_prompt(page, items[0], swapped=True)
    assert s.index("v0_r.jpg") < s.index("v0_l.jpg")
    page2, items2 = make_page(tmp_path / "x", photo=False)
    assert "PHOTO" not in pj.build_prompt(page2, items2[0])


def test_a_consistent_judge_picks_b_in_both_orders(tmp_path):
    page, _ = make_page(tmp_path)
    rows = pj.judge_page(page, runner=prefers_b, log=lambda *_: None)
    assert [r["picked_round"] for r in rows] == ["rB"] * 4
    assert [r["choice"] for r in rows] == ["left", "right", "left", "right"]
    assert all(len(r["orders"]) == 2 for r in rows)


def test_a_judge_that_prefers_a_position_picks_nothing(tmp_path):
    page, _ = make_page(tmp_path)
    rows = pj.judge_page(page, runner=prefers_left, log=lambda *_: None)
    assert {r["choice"] for r in rows} == {"same"} and {r["picked_round"] for r in rows} == {""}
    one = pj.judge_page(page, runner=prefers_left, both_orders=False, log=lambda *_: None)
    assert {r["choice"] for r in one} == {"left"}            # asked once, the bias shows as picks


def test_failed_calls_and_bad_answers_leave_no_choice(tmp_path):
    page, _ = make_page(tmp_path)

    def broken(prompt, schema, model, add_dirs=()):
        if "v1_" in prompt:
            raise clipcritic.CriticError("claude exit 1")
        if "v2_" in prompt:
            return {"choice": "middle", "reason": ""}
        return prefers_b(prompt, schema, model)
    rows = pj.judge_page(page, runner=broken, log=lambda *_: None)
    assert [bool(r.get("error")) for r in rows] == [False, True, True, False]
    out = pj.write_csv(rows, tmp_path / "picks.csv")
    with open(out, newline="") as f:
        got = list(csv.DictReader(f))
    assert [r["view"] for r in got] == ["v0", "v3"] and tuple(got[0]) == pj.FIELDS


def test_csv_is_read_by_the_pick_tools_tally(tmp_path):
    pytest.importorskip("numpy")
    import realism_pick
    page, _ = make_page(tmp_path)
    out = pj.write_csv(pj.judge_page(page, runner=prefers_b, log=lambda *_: None), tmp_path / "m.csv")
    t = realism_pick.tally(realism_pick.read_picks([out]))
    assert t["all"]["b_wins"] == 4 and t["all"]["a_wins"] == 0 and t["ehv"]["n"] == 3


def test_agreement_compares_rounds_not_sides(tmp_path):
    page, items = make_page(tmp_path, n=6)
    model = pj.judge_page(page, runner=prefers_b, log=lambda *_: None)
    model[4].update(choice="same", picked_round="")
    base = {"page": "rA_vs_rB", "left_round": "", "right_round": "", "time_utc": ""}
    human = [
        {**base, "place": "ehv", "view": "v0", "choice": "right", "picked_round": "rB"},   # other order, same render
        {**base, "place": "ehv", "view": "v1", "choice": "left", "picked_round": "rA"},    # differs
        {**base, "place": "ehv", "view": "v2", "choice": "same", "picked_round": ""},
        {**base, "place": "tue", "view": "v3", "choice": "mismatch", "picked_round": ""},  # left out
        {**base, "place": "tue", "view": "v4", "choice": "left", "picked_round": "rB"},    # the model could not tell
    ]
    ag = pj.agreement(model, human)
    assert ag["views"] == 4 and ag["human_decided"] == 3 and ag["both_decided"] == 2 and ag["agree"] == 1
    assert ag["rate"] == 0.5 and ag["model_same"] == 1 and ag["model_decided_human_same"] == 1
    assert ag["disagree"] == [{"place": "ehv", "view": "v1", "human": "rA", "model": "rB"}]
    assert pj.agreement(model, [])["rate"] is None


def test_cli_pick(tmp_path, monkeypatch, capsys):
    pytest.importorskip("numpy")
    import clip_critic
    page, _ = make_page(tmp_path)
    monkeypatch.setattr(clipcritic, "claude_cli", prefers_b)
    human = tmp_path / "h.csv"
    with open(human, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=pj.FIELDS)
        w.writeheader()
        w.writerow({"page": "rA_vs_rB", "place": "ehv", "view": "v0", "left_round": "rB", "right_round": "rA",
                    "choice": "left", "picked_round": "rB", "time_utc": ""})
    assert clip_critic.main(["pick", str(page), "--out", str(tmp_path / "o.csv"), "--human", str(human)]) == 0
    said = capsys.readouterr().out
    assert "rB wins 4" in said and "same render 1" in said and (tmp_path / "o.csv").is_file()
