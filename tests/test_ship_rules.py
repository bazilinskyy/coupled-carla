"""Take-over requests that know the encounter (takeover.explain, triggers with meets and gives_way), a private motor yacht,
and the analysis of what the person did against the collision regulations. No CARLA, no network."""
import math
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

from coupledcarla import colregs, shipanalysis, smallcraft, takeover, validate
from coupledcarla import shipinput as si
from coupledcarla import shiproute as sr
from test_shipconduct import LINE, study, table
from test_shippilot import north_east
from test_ships import carla_mod  # noqa: F401

YACHT = smallcraft.CRAFT["motor_yacht"]


def boat(name, x, y, course_deg, kn, hull=YACHT):
    """At (x north, y east) in metres."""
    psi, v = math.radians(course_deg), kn * 0.5144
    return NS(name=name, hull=hull, x=x, y=y, psi=psi, vel=(v * math.cos(psi), v * math.sin(psi)))


ME = boat("me", 0, 0, 0, 10)
CASES = [(boat("s", 250, 250, 270, 10), "crossing", True, 15, "to starboard", "Give way, do not cross ahead of her (rule 15)"),
         (boat("p", 250, -250, 90, 10), "crossing", False, 17, "to port", "Keep your course and speed (rule 17)"),
         (boat("h", 500, 0, 180, 10), "head_on", True, 14, "opposite course", "Alter course to starboard (rule 14)"),
         (boat("o", 150, 0, 0, 4), "overtaking", True, 13, "Slower vessel ahead", "Keep clear of her (rule 13)"),
         (boat("f", -150, 0, 0, 16), "overtaken", False, 17, "astern", "Keep your course and speed (rule 17)")]


@pytest.mark.parametrize("other, kind, gives, rule, where, duty", CASES)
def test_the_encounter_and_what_the_person_is_told(other, kind, gives, rule, where, duty):
    m = colregs.meeting(ME, [boat("far", 3000, 3000, 0, 5), other])
    assert (m["ship"], m["kind"], m["gives_way"], m["rule"]) == (other.name, kind, gives, rule)
    assert colregs.says(m, "none") == [] and len(colregs.says(m, "situation")) == 1
    first, second = colregs.says(m, "rule")
    assert where in first and first.endswith(" min") and second == duty


def test_a_sailing_vessel_and_no_ship_at_all():
    m = colregs.meeting(ME, [boat("sail", 200, 100, 270, 5, smallcraft.CRAFT["yacht"])])
    assert m["kind"] == "sail" and m["rule"] == 18 and colregs.says(m)[1] == "Give way to sail (rule 18)"
    assert colregs.meeting(ME, []) is None and colregs.says(None) == []
    assert colregs.rule("stopped", True) is None and colregs.rule("oars", True) is None


@pytest.mark.parametrize("extra, fires", [({}, True), ({"meets": "crossing"}, True), ({"meets": "head_on"}, False),
                                          ({"gives_way": True}, True), ({"gives_way": False}, False)])
def test_a_trigger_for_one_kind_of_encounter(tmp_path, carla_mod, extra, fires):  # noqa: F811
    # she heads east; a barge comes from the south (her starboard side) and would meet her 480 m on
    lane = [north_east(-250, 480), north_east(250, 480)]
    x = study(tmp_path, carla_mod, {"speed_kn": 10, "triggers": [{"cpa_m": 80, "tcpa_s": 70, "takeover": True, **extra}],
                                    "takeover": {"bot_reaction_s": 3, "explain": "rule"}},
              [{"id": "ai", "hull": "motor_yacht", "speed_kn": 5.2, "route": lane}], hull="motor_yacht")
    shown = []
    for t in range(60):
        x.run(t, t + 1)
        shown += x.tor.message().get("lines") or []
    assert bool(x.tor.records) == fires
    if fires:
        rec = x.tor.records[0]
        assert rec["meeting"]["ship"] == "ai" and rec["meeting"]["rule"] == 15 and rec["explain"] == "rule"
        assert "Give way, do not cross ahead of her (rule 15)" in shown
        assert any("kind=crossing gives_way=1 rule=15" in str(r) for r in x.log.rows)
        assert table(tmp_path)[0]["event"] == "request"


def test_without_explain_the_log_has_the_encounter_and_the_screen_does_not(tmp_path, carla_mod):  # noqa: F811
    lane = [north_east(-250, 480), north_east(250, 480)]
    x = study(tmp_path, carla_mod, {"speed_kn": 10, "takeover": {"at_s": 20, "budget_s": 30}},
              [{"id": "ai", "hull": "motor_yacht", "speed_kn": 5.2, "route": lane}], hull="motor_yacht", station=True,
              input="keyboard")
    x.run(0, 22)
    assert x.tor.state == takeover.REQUESTED and x.tor.message()["lines"] == []
    assert x.tor.records[0]["meeting"]["kind"] == "crossing" and x.tor.records[0]["explain"] == "none"


def test_the_station_shows_the_lines():
    st = takeover.StationTakeOver(takeover.spec({"route": LINE, "takeover": {"explain": "rule"}}, "ship"), lambda m: None)
    st.on_message({"type": "takeover", "state": takeover.REQUESTED, "lines": ["a", "b", "c", "d" * 200]})
    assert st.lines == ["a", "b", "c"]
    st.on_message({"type": "takeover", "state": takeover.MANUAL})
    assert st.lines == []


def test_a_bot_may_count_from_the_take_over():
    bot = si.BotHelm(rudder=[[0, 20], [6, 0], [9, "auto"]], from_takeover=True)
    assert [bot.orders(t).rudder_deg for t in (30, 33, 36.5)] == [20, 20, 0] and bot.orders(40).autopilot


def judged(kind, gives, turn_at=None, deg=20.0, slow_at=None, ahead=False, contact=False, side=60.0):
    """judge() for 60 s to the CPA; the turn and the slowing begin that long before it."""
    tcpa = np.arange(60.0, 0.0, -1.0)
    turn = np.where(tcpa <= turn_at, deg, 0.0) if turn_at else np.zeros(60)
    slowed = np.where(tcpa <= slow_at, 0.5, 0.0) if slow_at else np.zeros(60)
    return shipanalysis.judge(kind, gives, turn, slowed, tcpa, 20.0, 45.0, ahead, contact, side)[0]


@pytest.mark.parametrize("args, what", [
    (("crossing", True, 50), "kept"), (("crossing", True), "no action"), (("crossing", True, 10), "late"),
    (("crossing", True, None, 0, 40), "kept"), (("crossing", True, 50, -20, None, True), "crossed ahead"),
    (("crossing", True, None, 0, None, False, True), "contact"),
    (("head_on", True, 50), "kept"), (("head_on", True, 50, -20), "turned to port"),
    (("overtaking", True, 50, -7), "kept"), (("head_on", True, 50, 7), "no action"),
    (("crossing", False, None, 0, None, False, False, -60), "kept"),
    (("crossing", False, 50, 20, None, False, False, -60), "did not stand on"),
    (("crossing", False, 30, 20, None, False, False, -60), "kept"),            # rule 17(a)(ii): at last she may act
    (("crossing", False, 30, -20, None, False, False, -60), "turned to port")])  # ... but not to port, 17(c)
def test_what_she_did_against_the_rules(args, what):
    assert judged(*args) == what


def test_the_analysis_judges_from_the_take_over_on(tmp_path):
    ev = [(10.0, 0, "takeover_request", 1, "helm source=trigger ship=ai kind=crossing gives_way=1 rule=15"),
          (14.0, 0, "takeover", 1, "helm bot; reaction 4.000 s")]
    asked = shipanalysis._asked
    assert asked("helm", "ai", [], 99) == (None, None)                         # no automation
    assert asked("helm", "ai", ev[:1], 99) == (-1.0, {"kind": "crossing", "gives_way": True})     # nobody took over
    assert asked("helm", "ai", ev, 99) == (14.0, {"kind": "crossing", "gives_way": True})
    assert asked("helm", "other", ev, 99) == (14.0, None)
    assert asked("helm", "ai", [*ev, (30.0, 0, "automation_engaged", 1, "helm")], 99)[0] == -1.0


def test_the_motor_yacht_is_a_craft_a_person_can_steer():
    assert YACHT.lpp == 13.0 and smallcraft.is_craft(YACHT)
    s = YACHT.ship_class.at_speed(YACHT, 18.0)
    for _ in range(300):
        s.step(0.1)
    assert s.speed / 0.5144 == pytest.approx(18.0, abs=1.0)


def test_the_example_and_wrong_settings():
    root = Path(__file__).parents[1] / "experiments"
    raw, cfg = validate.load(root / "hoek_van_holland_yacht_takeover.yaml")
    assert validate.check(raw, cfg, roads=False)[0].errors == []
    assert {t["name"] for t in cfg["trials"]} == {"crossing_from_starboard", "head_on", "crossing_from_port", "overtaking"}
    cfg["participants"][0]["automation"]["takeover"]["explain"] = "everything"
    cfg["participants"][0]["automation"]["triggers"] = [{"at_s": 3, "meets": "crossing", "takeover": True},
                                                        {"cpa_m": 3, "meets": "ramming", "gives_way": 1, "takeover": True}]
    said = " ".join(map(str, validate.check(cfg, cfg, roads=False)[0].errors))
    assert "everything" in said and "go with cpa_m" in said and "ramming" in said and "gives_way must be" in said
    assert set(sr.KINDS) >= {k for _, k, *_ in CASES}
