"""Replaying real ships from the AIS recording: coupledcarla/ships.py's TrackPlayer and fleet_file, and
tools/ais_tracks.py (no CARLA)."""
import gzip
import importlib.util
import json
import math
from datetime import datetime, timezone
from pathlib import Path

import pytest

from coupledcarla import ships, shipmodel as sm

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("ais_tracks", ROOT / "tools" / "ais_tracks.py")
at = importlib.util.module_from_spec(spec)
spec.loader.exec_module(at)


def play(fixes, until, dt=0.5):
    p = ships.TrackPlayer(fixes)
    while p.t < until - 1e-9:
        p.step(dt)
    return p


def test_track_player_moves_along_the_fixes_and_ends():
    fixes = [(0.0, 0.0, 0.0, math.radians(0), 10 * sm.KNOT), (10.0, 100.0, 0.0, math.radians(0), None),
             (20.0, 100.0, 100.0, math.radians(90), None)]
    p = play(fixes, 5.0)
    assert p.x == pytest.approx(50.0, abs=1e-6) and p.y == pytest.approx(0.0, abs=1e-6)
    assert p.speed_over_ground == pytest.approx(10.0, rel=1e-3)          # 100 m in 10 s
    assert not p.autopilot.done
    p = play(fixes, 15.0)
    assert (p.x, p.y) == pytest.approx((100.0, 50.0), abs=1e-6)
    assert math.degrees(p.psi) == pytest.approx(45.0, abs=1e-6)          # heading halfway from 0 to 90
    p = play(fixes, 25.0)
    assert p.autopilot.done and (p.x, p.y) == pytest.approx((100.0, 100.0))


def test_track_player_heading_the_short_way_and_from_motion():
    p = play([(0.0, 0.0, 0.0, math.radians(350), None), (10.0, 10.0, 0.0, math.radians(10), None)], 5.0)
    assert math.degrees(p.psi) % 360 == pytest.approx(0.0, abs=1e-6)   # through north, not round the south
    p = play([(0.0, 0.0, 0.0, None, None), (10.0, 0.0, 50.0, None, None)], 5.0)
    assert math.degrees(p.psi) == pytest.approx(90.0)                  # no AIS heading: the course, east
    with pytest.raises(ValueError):
        ships.TrackPlayer([(0.0, 0.0, 0.0, None, None)])


def check(spec):
    errs = []
    ships.check_config({"ships": {"fleet": [spec]}}, "trial", lambda w, m: errs.append(m), lambda w, m: None,
                       lambda w, pts, kind: None)
    return errs


def test_track_entries_are_checked():
    track = [[0, 51.97, 4.12, 90, 8], [10, 51.97, 4.121, 90, 8]]
    assert check({"id": "a", "hull": "feeder", "track": track}) == []
    assert any("not both" in e for e in check({"hull": "feeder", "track": track, "route": [[51.9, 4.1], [51.9, 4.2]]}))
    assert any("time order" in e for e in check({"hull": "feeder", "track": track[::-1]}))
    assert any("cannot loop" in e for e in check({"hull": "feeder", "track": track, "at_end": "loop"}))
    assert any("two" in e for e in check({"hull": "feeder", "track": track[:1]}))


def test_fleet_file_adds_its_ships(tmp_path):
    f = tmp_path / "replay.yaml"
    f.write_text("ships:\n  fleet:\n  - {id: r, hull: tug, track: [[0, 51.97, 4.12], [10, 51.97, 4.121]]}\n")
    cfg = {"fleet": [{"id": "own", "hull": "kcs", "route": [[51.9, 4.1], [51.9, 4.2]]}], "fleet_file": str(f)}
    assert [s["id"] for s in ships.fleet_of(cfg)] == ["own", "r"]


def test_ais_tracks_from_a_recording(tmp_path):
    t0 = datetime(2026, 12, 3, 12, 0, tzinfo=timezone.utc)

    def ev(sec, mmsi, mt, msg, lat=51.97, lon=4.12):
        return {"time": f"2026-12-03T12:{sec // 60:02d}:{sec % 60:02d}.123456789Z", "mmsi": mmsi, "msg_type": mt,
                "lat": lat, "lon": lon, "message": msg}
    lines = [ev(0, 1, "ShipStaticData", {"Name": "FERRY@@", "Type": 60, "Dimension": {"A": 150, "B": 60, "C": 15, "D": 15}}),
             ev(1, 2, "StaticDataReport", {"ReportA": {"Valid": True, "Name": "TUGGY"},
                                           "ReportB": {"Valid": False}})]
    for k in range(10):                                   # ship 1 sails east at ~10 kn; ship 2 moored
        lines.append(ev(10 + 30 * k, 1, "PositionReport", {"TrueHeading": 90, "Sog": 10.0},
                        lon=4.12 + k * 30 * 5.14 / (111320 * math.cos(math.radians(51.97)))))
        lines.append(ev(12 + 30 * k, 2, "PositionReport", {"TrueHeading": 511, "Sog": 0.0}))
    lines.append(ev(320, 1, "PositionReport", {"TrueHeading": 90, "Sog": 10.0}, lon=4.30))   # a bad jump
    lines.append(ev(330, 1, "PositionReport", {"TrueHeading": 90, "Sog": 10.0}, lon=4.1201))  # too soon after: thinned
    with gzip.open(tmp_path / "2026-12-03.jsonl.gz", "wt") as fh:
        fh.write("\n".join(json.dumps(e) for e in lines) + "\n")
    ts = {s["mmsi"]: s for s in at.tracks(tmp_path, t0, t0.replace(minute=10), (51.9, 4.0, 52.0, 4.2))}
    assert ts[1]["name"] == "FERRY" and ts[1]["hull"] == "ropax" and ts[1]["length"] == 210
    assert len(ts[1]["track"]) == 10 and ts[1]["track"][0][0] == pytest.approx(10.1, abs=0.01)
    assert ts[1]["track"][0][3] == 90.0 and ts[1]["moved_m"] > 1300
    assert ts[2]["name"] == "TUGGY" and ts[2]["track"][0][3] is None and ts[2]["moved_m"] < 1
    assert at.pick_hull(70, 300, 48) == "kvlcc2" and at.pick_hull(80, 120, 11) == "barge"
    assert at.pick_hull(52, 30, 10) == "tug" and at.pick_hull(70, 230, 32) == "kcs"
    assert at.pick_hull(80, 135, 22) == "tanker" and at.pick_hull(80, 330, 60) == "kvlcc2"
    assert at.parse_time("2026-12-03T12:00:00.123456789Z").microsecond == 123456


def test_gate_crossings_direction_place_and_speed():
    spec2 = importlib.util.spec_from_file_location("ais_stats", ROOT / "tools" / "ais_stats.py")
    st = importlib.util.module_from_spec(spec2)
    spec2.loader.exec_module(st)
    gate = ((51.9772, 4.1250), (51.9705, 4.1250))             # north bank to the south dam
    m = 1 / (111320 * math.cos(math.radians(51.974)))
    t0 = datetime(2026, 12, 3, 12, 0, tzinfo=timezone.utc)
    inbound = {"mmsi": 1, "name": "IN", "hull": "feeder", "track": [[0, 51.972, 4.1250 - 200 * m], [60, 51.972, 4.1250 + 100 * m]]}
    outbound = {"mmsi": 2, "name": "OUT", "hull": "kcs", "track": [[0, 51.976, 4.1250 + 150 * m], [30, 51.976, 4.1250 - 150 * m]]}
    beside = {"mmsi": 3, "name": "PAST", "hull": "tug", "track": [[0, 51.980, 4.124], [60, 51.980, 4.126]]}   # north of the gate
    cx = st.crossings([inbound, outbound, beside], gate, t0)
    assert [(c["name"], c["direction"]) for c in cx] == [("OUT", "out"), ("IN", "in")]
    c_in = cx[1]
    assert c_in["lateral_m"] == pytest.approx((51.9772 - 51.972) * 111320, abs=2)    # from the north bank
    assert c_in["sog_kn"] == pytest.approx(300 / 60 / 0.514444, rel=0.01)
    assert c_in["time"].startswith("2026-12-03T12:00:40")
    s = st.summarise(cx, 1.0)
    assert s["in"]["crossings"] == 1 and s["out"]["looks"] == {"kcs": 1}


def test_a_fleet_file_alone_starts_the_ships():
    """run.py starts the ships on has_ships: a replay experiment has only a fleet_file (2026-12-03: the first replay
    render sailed no ships because run.py looked at `fleet` only)."""
    assert ships.has_ships({"ships": {"fleet_file": "ais/replay.yaml"}})
    assert ships.has_ships({"ships": {"fleet": [{"id": "a"}]}})
    assert not ships.has_ships({"ships": {"fleet": []}}) and not ships.has_ships({})
    src = (ROOT / "coupledcarla" / "run.py").read_text()
    assert "if ships_has(tc):" in src and 'get("ships") or {}).get("fleet"):' not in src


def test_track_pieces_are_joined_across_gaps_on_water_only():
    a = {"mmsi": 7, "name": "x", "hull": "feeder", "track": [[0, 51.97, 4.10, None, 8], [30, 51.97, 4.101, None, 8]]}
    b = {"mmsi": 7, "name": "x", "hull": "feeder", "track": [[300, 51.97, 4.112, None, 8], [330, 51.97, 4.113, None, 8]]}
    far = {"mmsi": 7, "name": "x", "hull": "feeder", "track": [[3000, 51.97, 4.20, None, 8], [3030, 51.97, 4.201, None, 8]]}
    other = {"mmsi": 8, "name": "y", "hull": "tug", "track": [[310, 51.96, 4.11, None, 5], [340, 51.96, 4.111, None, 5]]}
    joined = at.join_pieces([a, b, far, other], lambda lat, lon: True)
    assert sorted(len(s["track"]) for s in joined) == [2, 2, 4]          # a + b; far is 45 min later; other ship
    land = lambda lat, lon: not 4.105 < lon < 4.108                      # noqa: E731 - a quay across the gap
    assert len(at.join_pieces([a, b], land)) == 2
    assert at.join_pieces([a, b], None) == [a, b]                        # no water layer: nothing joined
