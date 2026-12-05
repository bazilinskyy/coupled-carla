"""Declared signal programmes (coupledcarla/signalprogrammes.py): the real stage sequence of a junction, run by SUMO,
shown by the pedestrian heads and obeyed by the crowd's walkers."""
import json
import math

import pytest

from coupledcarla import pedsignals, scramble, signalplan, signalprogrammes as SPG

DECL = {
    "id": "cross", "at": [0.0, 0.0], "reach_m": 30, "pedestrians": "scramble",
    "approaches": {"W": {"bearing": 270}, "E": {"bearing": 90}, "N": {"bearing": 0}, "S": {"bearing": 180}},
    "stages": [
        {"name": "peds", "walk_s": 30, "flash_s": 8, "clear_s": 4},
        {"name": "ew", "green": {"W": ["s", "l"], "E": "all"}, "yield": {"W": ["r"]}, "green_s": 40, "amber_s": 3,
         "all_red_s": 2},
        {"name": "ns", "green": {"N": "all", "S": "all"}, "green_s": 30, "amber_s": 3, "all_red_s": 2},
    ],
    "offset_s": 10,
}


class _Net:
    """Lanes starting 50 m out on each approach (CARLA-less, SUMO-less)."""
    def __init__(self):
        self.lanes = {f"{a}_0": {"shape": [xy, (0.0, 0.0)]}
                      for a, xy in {"W": (-50.0, 0.0), "E": (50.0, 0.0), "N": (0.0, 50.0), "S": (0.0, -50.0)}.items()}


def _prog():
    links = []
    for a in ("W", "E", "N", "S"):
        for d in ("s", "l", "r"):
            links.append({"k": len(links), "from": f"{a}_0", "to": "x", "dir": d})
    return {"id": "tl1", "nodes": ["n1"], "links": links, "phases": [{"duration": 30, "state": "G" * 12}]}


@pytest.fixture
def no_inner(monkeypatch):
    monkeypatch.setattr(signalplan, "links_ahead", lambda net, links: {})


def test_shipped_declarations_are_usable_and_cited():
    decls = SPG.load()
    shib = {d["id"]: d for d in decls}["shibuya_scramble"]
    assert SPG.problems(shib) == []
    assert all(s.get("url", "").startswith("https://") for s in shib["sources"])
    walk = shib["stages"][0]
    assert (walk["walk_s"], walk["flash_s"], walk["clear_s"]) == (37, 10, 4)
    cycle = sum(s.get("walk_s", 0) + s.get("flash_s", 0) + s.get("clear_s", 0) + s.get("green_s", 0)
                + s.get("amber_s", 0) + s.get("all_red_s", 0) for s in shib["stages"])
    assert cycle == 140


def test_map_declarations_add_and_replace(tmp_path):
    (tmp_path / "signal_programmes.json").write_text(json.dumps({"programmes": [
        {**DECL, "id": "shibuya_scramble", "offset_s": 3}, DECL]}))
    got = {d["id"]: d for d in SPG.load(tmp_path)}
    assert got["shibuya_scramble"]["offset_s"] == 3 and "cross" in got
    assert SPG.load(tmp_path, {"traffic": {"signal_programmes": False}}) == []
    assert [d["id"] for d in SPG.inside(SPG.load(), (35.6, 139.6, 35.7, 139.8))] == ["shibuya_scramble"]
    assert SPG.inside(SPG.load(), (51.4, 5.4, 51.5, 5.5)) == []


def test_problems_name_what_is_wrong():
    bad = {**DECL, "stages": [{"name": "x", "green": {"Q": "all"}, "green_s": 0}]}
    msg = " ".join(SPG.problems(bad))
    assert "Q" in msg and "green_s" in msg
    assert SPG.problems({**DECL, "approaches": {}})


def test_build_runs_the_declared_stages(no_inner):
    logs = []
    p = SPG.build(_prog(), DECL, _Net(), (0.0, 0.0), logs.append)
    assert p is not None and p["declared"] == "cross" and p["offset"] == 10
    names = [ph["name"] for ph in p["phases"]]
    assert names == [SPG.WALK, SPG.FLASH, SPG.CLEAR, "ew", "amber", "all-red", "ns", "amber", "all-red"]
    assert p["cycle"] == 30 + 8 + 4 + 45 + 35 == 122
    st = {ph["name"]: ph["state"] for ph in p["phases"] if ph["name"] not in ("amber", "all-red")}
    assert set(st[SPG.WALK]) == {"r"}                         # every vehicle link red while people walk
    ew, ns = st["ew"], st["ns"]
    # W: s, l green, r yields; E all green; N, S red
    assert ew[0:3] == "GGg" and ew[3:6] == "GGG" and set(ew[6:]) == {"r"}
    assert set(ns[0:6]) == {"r"} and set(ns[6:]) == {"G"}
    for a, b in zip(ew, ns):                                 # never two conflicting approaches green together
        assert not (a in "Gg" and b in "Gg")
    assert any("cycle 122 s" in m for m in logs)


def test_build_refuses_a_junction_the_declaration_does_not_fit(no_inner):
    d = {**DECL, "tol_deg": 10, "approaches": {**DECL["approaches"], "N": {"bearing": 30}}}   # no road from 30 deg
    logs = []
    assert SPG.build(_prog(), d, _Net(), (0.0, 0.0), logs.append) is None
    assert "no declared approach" in logs[0]


def test_apply_replaces_one_controller_the_nearest(no_inner):
    a, b = _prog(), {**_prog(), "id": "tl2", "nodes": ["n2"]}
    progs = [a, b]
    done = SPG.apply(progs, _Net(), [(DECL, (0.0, 0.0))], {"n1": (20.0, 0.0), "n2": (5.0, 0.0)}, log=lambda m: None)
    assert done == ["tl2"] and progs[1]["declared"] == "cross" and "declared" not in progs[0]


def test_ped_timing_reads_the_lead_walk_flash_clear():
    ph = [(30, "rrr", SPG.WALK), (8, "rrr", SPG.FLASH), (4, "rrr", SPG.CLEAR), (40, "GGr", "ew"), (3, "yyr", "amber"),
          (2, "rrr", "all-red")]
    assert SPG.ped_timing(ph) == {"lead_s": 2, "walk_s": 30, "flash_s": 8, "clear_s": 4, "cycle_s": 87}
    assert SPG.ped_timing([(30, "GGr", ""), (30, "rrG", "")]) is None


def test_heads_show_the_declared_stage_by_name():
    ph = [(30, "rrr", SPG.WALK), (8, "rrr", SPG.FLASH), (4, "rrr", SPG.CLEAR), (40, "GGr", "ew"), (2, "rrr", "all-red")]
    tim = {k: float(v) for k, v in scramble.DEFAULTS.items() if k.endswith("_s")}
    assert pedsignals.aspect(ph, 0, 12.0, [0, 1, 2], tim)[0] == "walk"
    assert pedsignals.aspect(ph, 1, 4.0, [0, 1, 2], tim)[0] == "flash"
    assert pedsignals.aspect(ph, 2, 2.0, [0, 1, 2], tim)[0] == "clear"
    # the all-red before the walk is red for every link, yet nobody may start: a declared programme says don't
    assert pedsignals.aspect(ph, 4, 1.0, [0, 1, 2], tim)[0] == "dont"
    assert pedsignals.aspect(ph, 3, 10.0, [2], tim)[0] == "dont"


def test_red_behind_counts_back_through_red_phases():
    ph = [(10, "Gr", ""), (5, "yr", ""), (20, "rG", ""), (3, "ry", "")]
    assert pedsignals.red_behind(ph, 2, 15.0, [0]) == pytest.approx(5.0)       # 20 - 15 into this phase
    assert pedsignals.red_behind(ph, 3, 1.0, [0]) == pytest.approx(22.0)
    assert pedsignals.red_behind(ph, 0, 5.0, [0]) == 0.0


def test_walkers_act_on_the_declared_stage():
    m = scramble.CrossingModel.__new__(scramble.CrossingModel)
    site = type("S", (), {"timing": {"walk_s": 30.0, "flash_s": 8.0, "clear_s": 4.0}, "kind": "scramble"})()
    m.sites, m.timing, m.red_since = [site], dict(scramble.DEFAULTS), {}
    m.key = lambda k, lg: (k,)
    assert m.signal_of(0, None, lambda s, lg: (True, 10.0, SPG.WALK), 0.0)[0] == "walk"
    assert m.signal_of(0, None, lambda s, lg: (True, 5.0, SPG.FLASH), 1.0)[0] == "flash"
    assert m.signal_of(0, None, lambda s, lg: (True, 50.0, "all-red"), 2.0)[0] == "dont"
    assert m.signal_of(0, None, lambda s, lg: (False, 0.0, "ew"), 3.0)[0] == "dont"


def test_ped_head_flashes_at_one_hertz_in_the_flash_stage():
    ph = [(30, "rr", SPG.WALK), (8, "rr", SPG.FLASH), (4, "rr", SPG.CLEAR), (40, "GG", "ew")]
    tim = dict(scramble.DEFAULTS)
    for i, want in ((0, "walk"), (1, "flash"), (2, "clear"), (3, "dont")):
        assert pedsignals.links_aspect([("tl", 0), ("tl", 1)], lambda tls, i=i: (ph, i, 3.0), tim)[0] == want
    assert pedsignals.head_row("flash", 100.2) == 2
    assert pedsignals.head_row("flash", 100.7) is None                         # dark half of the second
    assert pedsignals.head_row("walk", 100.7) == 2
    assert pedsignals.head_row("clear", 100.2) == 0 and pedsignals.head_row("dont", 1.0) == 0


def test_tl_logic_xml_marks_a_declared_programme():
    p = {"id": "tl1", "type": "static", "offset": 10, "declared": "cross",
         "phases": [{"duration": 30, "state": "rr", "name": SPG.WALK}, {"duration": 30, "state": "GG", "name": "ew"}]}
    import xml.etree.ElementTree as ET
    xml = ET.tostring(signalplan.tl_logic_xml(p), encoding="unicode")
    assert '<param key="declared" value="cross"' in xml and 'name="walk"' in xml


def test_a_declared_light_rules_the_head_over_a_feeder_light():
    decl = [(30, "rr", SPG.WALK), (8, "rr", SPG.FLASH), (4, "rr", SPG.CLEAR), (40, "GG", "ew")]
    feeder = [(35, "G", ""), (35, "r", "")]                 # a coordinated light whose stream crosses the crosswalk
    lg = {"scr": (decl, 0, 12.0), "feed": (feeder, 0, 20.0)}
    tim = dict(scramble.DEFAULTS)
    ctl = [("scr", 0), ("scr", 1), ("feed", 0)]
    assert pedsignals.links_aspect(ctl, lambda t: lg[t], tim)[0] == "walk"      # was "dont" all through the walk
    lg["scr"] = (decl, 3, 10.0)
    assert pedsignals.links_aspect(ctl, lambda t: lg[t], tim)[0] == "dont"
    # without a declared light the most restrictive still wins
    plain = [(30, "rr", ""), (30, "GG", "")]
    lg = {"a": (plain, 0, 20.0), "feed": (feeder, 0, 20.0)}
    assert pedsignals.links_aspect([("a", 0), ("feed", 0)], lambda t: lg[t], tim)[0] == "dont"
