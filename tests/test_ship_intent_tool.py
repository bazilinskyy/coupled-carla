"""tools/ship_intent.py: the ships of a trial, one short voyage, and the summary (no CARLA)."""
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "tools"))
import ship_intent as si  # noqa: E402


def test_the_same_number_gives_the_same_waterway():
    assert si.traffic(7) == si.traffic(7) and si.traffic(7) != si.traffic(8)
    assert {len(si.traffic(k)) for k in range(12)} == {2, 3}


def test_a_line_beside_another_keeps_its_distance():
    line = [(0, 0), (1000, 0), (1600, 600)]
    out = si.beside(line, 100)
    assert out[0] == pytest.approx((0, 100)) and out[1][1] == pytest.approx(100)          # east is to starboard going north
    ux, uy = math.sqrt(0.5), math.sqrt(0.5)
    assert (out[2][0] - 1600) * -uy + (out[2][1] - 600) * ux == pytest.approx(100)


def test_sent_tracks_save_manoeuvres_in_a_bend():
    seed = next(k for k in range(1, 40) if si.sail(k, "none")["spare_m"] > 0 and si.sail(k, "rules")["manoeuvres"] > 0)
    assert si.sail(seed, "share")["manoeuvres"] < si.sail(seed, "rules")["manoeuvres"]


def test_the_summary_and_the_figure(tmp_path):
    rows = []
    for k in range(6):
        for c in si.CONDITIONS:
            rows.append({"seed": k, "condition": c, "ships": 2, "gap_m": 50.0, "spare_m": 20.0 if k < 3 or c != "none" else -80.0,
                         "contact": 0, "manoeuvres": 0 if c in ("none", "share", "agree") else 2, "no_room": 0, "asked": 0,
                         "time_s": 100.0 + (0 if c == "none" else 10)})
    got = si.summarise(rows, 50)
    assert got["clear without rules"] == 3 and got["too near without rules"] == 3
    assert got["rules"]["trials with a needless manoeuvre"][0] == 1 and got["share"]["needless manoeuvres"][0] == 0
    assert got["rules"]["delay_s"] == [10, 10, 10]
    pytest.importorskip("matplotlib")
    si.figure(tmp_path, got)
    assert (tmp_path / "ship_intent.png").stat().st_size > 5000
