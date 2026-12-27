"""tools/place_crossings.py and tools/crowd_heldout.py: their geometry and statistics (no SUMO run, no CARLA)."""
import json
import math
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))

import crowd_heldout as ch  # noqa: E402
import place_crossings as pc  # noqa: E402

from coupledcarla import crowdtraffic as ct  # noqa: E402


def test_arrival_time_and_place():
    a, b = (0.0, 0.0), (0.0, 10.0)                       # a crossing 10 m long
    tta, at = pc.arrival(a, b, (-20.0, 4.0, 10.0, 0.0))  # 20 m away at 10 m/s, 4 m from a
    assert tta == pytest.approx(2.0) and at == pytest.approx(4.0)
    assert pc.arrival(a, b, (20.0, 4.0, 10.0, 0.0)) is None        # driving away
    assert pc.arrival(a, b, (-20.0, 40.0, 10.0, 0.0)) is None      # another street


def test_ehmi_saves_leaves_out_who_crossed_at_once():
    def row(c, w, once=0):
        return {"place": "x", "site": "s", "seed": 1, "condition": c, "wait_s": w, "at_once": once}
    rows = [row("yield", 10), row("yield", 6), row("yield", 0, 1), row("ehmi", 3), row("ehmi", 5)]
    assert pc.saved(rows) == pytest.approx(4.0)
    assert pc.saved([row("yield", 10)]) is None


def test_between_share():
    def rows(means):
        return [{"place": p, "site": f"{p}{s}", "wait_s": m + 0.1 * s} for p, m in means.items() for s in range(4)]
    assert pc.between_share(rows({"a": 1, "b": 9, "c": 20}), "wait_s", lambda r: True) > 0.95
    assert pc.between_share(rows({"a": 5, "b": 5, "c": 5}), "wait_s", lambda r: True) == 0


def test_without_takes_the_footage_out_of_every_level():
    t = ct.table()
    loc = max(t["localities"], key=lambda x: x["minutes"])
    h = ch.without(t, loc)
    assert loc not in h["localities"] and len(h["localities"]) == len(t["localities"]) - 1
    c0, c1 = t["countries"][loc["iso3"]], h["countries"][loc["iso3"]]
    assert c1["minutes"] == pytest.approx(c0["minutes"] - loc["minutes"], abs=0.2)
    back = (c1["per_min"]["cars"] * c1["minutes"] + loc["per_min"]["cars"] * loc["minutes"]) / c0["minutes"]
    assert back == pytest.approx(c0["per_min"]["cars"], rel=1e-3)
    assert h["world"]["minutes"] < t["world"]["minutes"]
    assert loc in t["localities"]                        # the table itself is not changed


def test_only_locality_of_a_country_falls_back():
    t = ct.table()
    one = [k for k, c in t["countries"].items() if sum(x["iso3"] == k for x in t["localities"]) == 1]
    loc = next(x for x in t["localities"] if x["iso3"] in one and
               abs(x["minutes"] - t["countries"][x["iso3"]]["minutes"]) < 1)
    r, used = ct.rates(ct.levels(loc["iso3"], loc["lat"], loc["lon"], ch.without(t, loc)))
    assert [u[0].split()[0] for u in used] == ["continent", "world"] and all(v >= 0 for v in r.values())


def test_statistics():
    assert ch.spearman([1, 2, 3, 4], [10, 20, 30, 400]) == pytest.approx(1.0)
    assert ch.ranks([5, 1, 5]) == [1.5, 0.0, 1.5]
    assert ch.factor([2, 1, 8], [1, 2, 8]) == pytest.approx(2.0)
    assert math.isnan(ch.boot([(1, 2)], ch.spearman)[0])


def test_walker_position_along_its_timeline():
    line = [(0.0, 10.0, [(0, 0), (5, 0), (10, 0)]), (10.0, 12.0, [(10, 0)])]
    assert ch.at(line, 2.5) == pytest.approx((2.5, 0))
    assert ch.at(line, 11.0) == (10, 0) and ch.at(line, 13.0) is None


def test_conflict_depends_on_the_walking_speed():
    row = {"other_tta_s": 7.0, "width_m": 9.0}
    assert pc.conflict_at(row, 1.0) == 1 and pc.conflict_at(row, 1.5) == 0
    assert pc.conflict_at({**row, "other_tta_s": None}, 1.0) == 0


def test_the_sites_table_and_what_lanes_explain():
    rows, sites = [], {}
    for p in "ab":
        for i, lanes in enumerate((1, 1, 2, 4)):
            sites[p, str(i)] = {"lanes": {f"e{k % 2}_{k}": 1.0 for k in range(lanes)}}
            rows += [{"place": p, "site": str(i), "lanes": lanes, "width_m": 9.0, "flow_vph": 100 + i,
                      "trust_conflict": int(k < lanes), "trust_collision": 0} for k in range(4)]
    rows.append({"place": "a", "site": "9"})                                  # no cue: not in the table
    table = pc.site_table(rows, sites)
    assert len(table) == 8 and [d["lane_class"] for d in table[:4]] == ["1", "1", "2", "3 or more"]
    assert [d["two_way"] for d in table[:4]] == [0, 0, 1, 1]
    r2, left = pc.explained(table, ["lane_class"])
    assert abs(r2["r2"] - 1) < 1e-9 and max(map(abs, left)) < 1e-9            # here the lanes explain everything
    assert pc.explained(table, ["place"])[0]["r2"] < 1e-9


def test_strategies_compare_the_messages(tmp_path, capsys):
    from types import SimpleNamespace as NS
    base = {"place": "p", "seed": 1, "lanes": 2, "t": 20.0, "wait_s": 5.0, "at_once": 0, "av_yields": 1, "av_gave_up": 0,
            "av_delay_s": 9.0, "trust_collision": 0}
    rows = []
    for k in range(8):
        rows += [{**base, "site": f"s{k}", "condition": "ehmi", "trust_conflict": int(k < 4)},
                 {**base, "site": f"s{k}", "condition": "coop", "asked": 2, "withdrawn": 0, "message_s": 1.0, "wait_s": 4.0,
                  "trust_conflict": None if k == 0 else 0}]
    (tmp_path / "runs").mkdir()
    (tmp_path / "runs" / "p_1.json").write_text(json.dumps({"rows": rows, "teleports": {}}))
    pytest.importorskip("matplotlib")
    pc.cmd_strategies(NS(out=tmp_path, until=math.inf, samples=50))
    got = json.loads((tmp_path / "strategies.json").read_text())["strategies"]
    assert got["ehmi"]["conflict"][0] == 0.5 and got["ehmi"]["conflict"][1] < 0.5 < got["ehmi"]["conflict"][2]
    assert got["coop"]["conflict"][0] == 0 and got["coop"]["invited"][0] == 0.875 and got["coop"]["asked"][0] == 2
    assert got["coop"]["wait_s"][0] == 4.0 and got["ehmi"]["message_s"][0] == 0
    assert "Asks others: all connected" in capsys.readouterr().out
    assert (tmp_path / "strategies.png").stat().st_size > 5000 and len((tmp_path / "strategies.csv").read_text().splitlines()) == 3
