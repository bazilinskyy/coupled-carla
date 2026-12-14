"""Generated ship traffic from the AIS recording: tools/ais_traffic.py's model (gate passages, hourly rates) and the
fleets drawn from it (no CARLA, no recording: synthetic tracks)."""
import importlib.util
import math
import random
import sys
from datetime import datetime, timedelta, timezone
from pathlib import Path

import pytest

from coupledcarla import ships

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
spec = importlib.util.spec_from_file_location("ais_traffic", ROOT / "tools" / "ais_traffic.py")
tr = importlib.util.module_from_spec(spec)
spec.loader.exec_module(tr)

T0 = datetime(2026, 12, 3, 0, 0, tzinfo=timezone.utc)
GATE_LON = 4.1250                                # tools/ais_stats.py's nieuwe_waterweg gate, 51.9705-51.9772 N


def straight(t_start, lat, lon0, lon1, kn, hull="feeder", every_s=30.0):
    """A ship sailing east (lon0 < lon1) or west along a parallel at `kn`."""
    m_per_deg = 111320.0 * math.cos(math.radians(lat))
    dist = abs(lon1 - lon0) * m_per_deg
    n = int(dist / (kn * tr.KNOT) / every_s) + 1
    fixes = [[t_start + k * every_s, lat, lon0 + (lon1 - lon0) * k / n, None, kn] for k in range(n + 1)]
    for k, f in enumerate(fixes):
        f[0] = t_start + k * dist / n / (kn * tr.KNOT)
    return {"mmsi": 1, "name": "x", "hull": hull, "length": 100, "type": 70, "track": fixes}


def test_passages_keep_the_path_through_the_gate():
    ts = [straight(0, 51.974, 4.10, 4.15, 10), straight(600, 51.9725, 4.15, 4.10, 8, hull="ropax")]
    ps = tr.passages(ts, tr.st.GATES["nieuwe_waterweg"], T0)
    assert [p["direction"] for p in ps] == ["in", "out"]
    p = ps[0]
    assert p["path"][p["gate_at"]][1] == pytest.approx(GATE_LON, abs=1e-6)
    assert len(p["path"]) == 3                   # a straight track simplifies to its ends and the gate point
    assert p["sog_kn"] == pytest.approx(10, rel=0.02)
    assert ps[1]["hull"] == "ropax" and ps[1]["sog_kn"] == pytest.approx(8, rel=0.02)


def test_hourly_rates_follow_the_hours_and_shrink_where_thin():
    t1 = T0 + timedelta(hours=48)
    times = [T0 + timedelta(hours=h, minutes=m) for h in (10, 34) for m in (5, 25, 45)]    # 3 an hour at 10 UTC
    rates, exp, n = tr.hourly_rates(times, T0, t1, prior_h=0.0)
    assert exp == [2.0] * 24 and n[10] == 6
    assert rates[10] == pytest.approx(3.0) and rates[3] == 0.0
    shrunk, _, _ = tr.hourly_rates(times, T0, t1, prior_h=2.0)
    mean = 6 / 48
    assert shrunk[3] == pytest.approx(2 * mean / 4) and mean < shrunk[10] < 3.0


def test_arrivals_match_the_rate_and_keep_the_headway():
    rng = random.Random(4)
    rates = [2.0] * 24
    n = [len(tr.arrivals(rates, 0.0, 0.0, 3600.0, rng)) for _ in range(2000)]
    assert sum(n) / len(n) == pytest.approx(2.0, rel=0.06)
    ts = tr.arrivals([30.0] * 24, 0.0, 0.0, 3600.0, rng, headway_s=300.0)
    assert all(b - a >= 300.0 - 1e-9 for a, b in zip(ts, ts[1:]))
    assert tr.arrivals([0.0] * 24, 0.0, 0.0, 3600.0, rng) == []


def test_clip_through_keeps_the_part_through_the_gate():
    path = [[51.974, 4.10], [51.974, 4.12], [51.974, GATE_LON], [51.974, 4.13], [51.974, 4.16]]
    box = [51.969, 4.115, 51.982, 4.135]
    out, g = tr.clip_through(path, 2, box)
    assert out[g] == [51.974, GATE_LON]
    assert out[0][1] == pytest.approx(4.115, abs=1e-6) and out[-1][1] == pytest.approx(4.135, abs=1e-6)
    assert all(box[1] - 1e-9 <= p[1] <= box[3] + 1e-9 for p in out)
    assert tr.clip_through(path, 0, box) is None          # the gate point itself outside the box


def model_of(ts, hours=24):
    return tr.fit(ts, "nieuwe_waterweg", T0, T0 + timedelta(hours=hours))


def test_a_fleet_is_valid_timed_at_the_gate_and_on_the_map():
    ts = [straight(h * 1800.0, 51.974, 4.10, 4.15, 10) for h in range(48)] + \
         [straight(h * 1800.0 + 900, 51.9725, 4.15, 4.10, 12, hull="ropax") for h in range(48)]
    model = model_of(ts)
    assert model["directions"]["in"]["crossings"] == 48 and len(model["directions"]["out"]["passages"]) == 48
    box = [51.969, 4.115, 51.982, 4.135]
    fl = tr.fleet(model, 14.0, 1800.0, seed=3, bbox=box, scale=3.0)
    assert fl, "a busy hour gives ships"
    errs = []
    ships.check_config({"ships": {"fleet": [tr.public(e) for e in fl]}}, "trial", lambda w, m: errs.append(f"{w}: {m}"),
                       lambda w, m: None, lambda w, pts, kind: None)
    assert errs == []
    assert len({e["id"] for e in fl}) == len(fl)
    for e in fl:
        assert all(box[0] - 1e-9 <= p[0] <= box[2] + 1e-9 and box[1] - 1e-9 <= p[1] <= box[3] + 1e-9
                   for p in e["route"])
        assert e["at_end"] == "remove" and e["hull"] in ("feeder", "ropax")
        # sailing at speed_kn from route[0] (after advance_s), the ship reaches the gate at its drawn time
        v = e["speed_kn"] * tr.KNOT
        k = next(i for i, p in enumerate(e["route"]) if abs(p[1] - GATE_LON) < 1e-6)
        t_gate = e["start_s"] - e.get("advance_s", 0.0) + tr.path_length(e["route"][:k + 1]) / v
        assert t_gate == pytest.approx(e["_cross_s"], abs=1.0)
        assert t_gate + tr.path_length(e["route"][k:]) / v > 0 and e["start_s"] < 1800.0
    assert any("advance_s" in e for e in fl)          # some ships are already under way at the start
    assert tr.fleet(model, 14.0, 1800.0, seed=3, bbox=box, scale=3.0) == fl          # a seed gives the same fleet


def test_port_gates_count_crossings_into_the_port_as_in():
    """The corridor recording's gates (2026-12-14): every gate's `in` is towards the port: east on the river
    (Maassluis, Vlaardingen), south into the Beerkanaal; a place name for each figure's title."""
    st = tr.st
    for name, (lat, lon_w, lon_e) in {"maassluis": (51.912, 4.245, 4.255), "vlaardingen": (51.894, 4.335, 4.345)}.items():
        track = [[0.0, lat, lon_w, None, 10.0], [60.0, lat, lon_e, None, 10.0]]
        assert [p[2] for p in st.gate_passes(track, st.GATES[name])] == ["in"], name
    track = [[0.0, 51.955, 4.075, None, 8.0], [60.0, 51.945, 4.075, None, 8.0]]   # sailing south down the Beerkanaal
    assert [p[2] for p in st.gate_passes(track, st.GATES["beerkanaal"])] == ["in"]
    assert all(g in st.PLACES for g in st.GATES)
