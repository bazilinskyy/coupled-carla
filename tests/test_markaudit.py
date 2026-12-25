"""Road markings: how complete they are (markaudit.py), and the rules the audit found broken (roadmarks.py): short
approaches, left-hand traffic, cycle lanes without a signal, zebras beside a cycle track."""
import pytest

from coupledcarla import markaudit as M
from coupledcarla import roadmarks as R
from coupledcarla import stoplines as sl
from tests.test_roadmarks import _road, _xodr, _zones


def _net(lanes, connections, lefthand=False):
    """A SUMO net: lanes [(edge, from, to, index, allow or None, [(x, y)])], connections [(from, to, fromLane,
    toLane, tl or None, state, dir)]."""
    edges = {}
    for e, a, b, i, allow, shape in lanes:
        length = sum(((x1 - x0) ** 2 + (y1 - y0) ** 2) ** 0.5 for (x0, y0), (x1, y1) in zip(shape, shape[1:]))
        pts = " ".join(f"{x:.2f},{y:.2f}" for x, y in shape)
        extra = f' allow="{allow}"' if allow else ""
        edges.setdefault((e, a, b), []).append(
            f'<lane id="{e}_{i}" index="{i}" speed="13.9" length="{length:.2f}" width="3.20" shape="{pts}"{extra}/>')
    head = '<net version="1.20" lefthand="true">' if lefthand else '<net version="1.20">'
    out = [head, '<location netOffset="0.00,0.00" convBoundary="0,0,1,1" origBoundary="0,0,1,1" projParameter="!"/>']
    out += [f'<edge id="{e}" from="{a}" to="{b}">{"".join(ls)}</edge>' for (e, a, b), ls in edges.items()]
    out += [f'<junction id="{j}" type="priority" x="0" y="0"/>' for j in sorted({x for k in edges for x in k[1:]})]
    for f, t, fl, tl_, tls, state, d in connections:
        light = f' tl="{tls}" linkIndex="0"' if tls else ""
        out.append(f'<connection from="{f}" to="{t}" fromLane="{fl}" toLane="{tl_}" dir="{d}" state="{state}"{light}/>')
    return "".join(out) + "</net>"


def _short_approach(tmp_path, lefthand=False):
    """A street cut in two edges, the last 1 m before a signal: 'in' (to x 60, bending in from y -10) then 'stub'."""
    y = 1.6 if lefthand else -1.6
    shape = [(0.0, y - 10.0), (20.0, y), (60.0, y)]
    other = [(x, v + (3.2 if lefthand else -3.2)) for x, v in shape]
    lanes = [("in", "a", "b", 0, None, other), ("in", "a", "b", 1, None, shape),
             ("stub", "b", "j", 0, None, [(60.0, other[-1][1]), (61.0, other[-1][1])]),
             ("stub", "b", "j", 1, None, [(60.0, y), (61.0, y)]),
             ("out", "j", "c", 0, None, [(75.0, y), (120.0, y)])]
    conns = [("in", "stub", 0, 0, None, "M", "s"), ("in", "stub", 1, 1, None, "M", "s"),
             ("stub", "out", 0, 0, "j", "o", "r" if not lefthand else "l"),
             ("stub", "out", 1, 0, "j", "o", "s")]
    (tmp_path / "map.net.xml").write_text(_net(lanes, conns, lefthand))
    return tmp_path


def test_short_approach_gets_arrows_and_its_stop_line_follows_the_bend(tmp_path):
    mdir = _short_approach(tmp_path)
    p = R.plan(mdir, "DEU", offsets={"stub_0": 51.0}, log=lambda *a: None)
    s = next(s for s in p["stop_lines"] if s["lane"] == "stub_0")
    # 51 m back from x 61: 1 m stub, 40 m of 'in', then 10 m along the bend, not straight on to y -4.8
    assert s["x"] < 20.0 and s["y"] < -6.0 and s["yaw"] > 20.0
    p = R.plan(mdir, "DEU", offsets={}, log=lambda *a: None)
    first = {a["lane"]: a for a in p["arrows"] if a["n"] == 0}
    assert set(first) == {"stub_0", "stub_1"}                   # the stub's arrows, none of 'in's own
    st = R.style("DEU")
    assert first["stub_0"]["x"] == pytest.approx(61.0 - st.arrow_gap_m - st.arrow_m / 2, abs=0.01)


def test_arrows_do_not_cross_a_fork(tmp_path):
    mdir = _short_approach(tmp_path)
    text = (mdir / "map.net.xml").read_text().replace(
        "</net>", '<connection from="in" to="out" fromLane="0" toLane="0" dir="r" state="M"/></net>')
    (mdir / "map.net.xml").write_text(text)
    p = R.plan(mdir, "DEU", offsets={}, log=lambda *a: None)
    assert not any(a["lane"] == "stub_0" for a in p["arrows"])


def test_left_hand_net_orders_the_lanes_without_being_told(tmp_path):
    mdir = _short_approach(tmp_path, lefthand=True)
    assert sl.net_lefthand(mdir / "map.net.xml")
    # left to right in the direction of travel: the kerb lane (index 0) is the leftmost on the left
    ways = [([(0.0, 3.0), (20.0, 3.0), (61.0, 3.0)], ["left", "through"], None)]
    p = R.plan(mdir, "JPN", offsets={}, osm_ways=ways, log=lambda *a: None)
    assert {a["lane"]: a["kind"] for a in p["arrows"] if a["n"] == 0} == {"stub_0": "Left", "stub_1": "Through"}
    s = next(s for s in p["stop_lines"] if s["lane"] == "stub_0")
    assert s["y"] == pytest.approx(4.8) and s["x"] == pytest.approx(61.0) and abs(s["yaw"]) < 0.1


def test_cycle_lane_has_a_stop_line_only_at_a_light(tmp_path):
    lanes = [("in", "a", "j", 0, "bicycle", [(0.0, -4.0), (50.0, -4.0)]),
             ("in", "a", "j", 1, None, [(0.0, -1.6), (50.0, -1.6)]),
             ("out", "j", "c", 0, None, [(60.0, -1.6), (90.0, -1.6)])]
    for tls, expected in ((None, {"in_1"}), ("j", {"in_0", "in_1"})):
        conns = [("in", "out", 0, 0, tls, "s", "s"), ("in", "out", 1, 0, tls, "s", "s")]
        (tmp_path / "map.net.xml").write_text(_net(lanes, conns))
        p = R.plan(tmp_path, "NLD", offsets={}, log=lambda *a: None)
        assert {s["lane"] for s in p["stop_lines"]} == expected
        if tls:     # and the audit expects a line there only then (below, a light on the car lane only)
            (tmp_path / "map.net.xml").write_text(_net(lanes, [("in", "out", 0, 0, None, "M", "s"), conns[1]]))
            r = M.audit(tmp_path, "NLD", offsets={}, log=lambda *a: None)
            assert r["signal_approach_lanes"] == 1 and r["gaps"]["no_stop_line"] == 0


def test_audit_counts_and_examples(tmp_path):
    mdir = _short_approach(tmp_path, lefthand=True)
    # the road ends at x 58; past it the junction's connecting road
    connecting = _road("2", 58, 1.6, 0.0, 17, right=(), left=("driving",)).replace('junction="-1"', 'junction="5"')
    road = _road("1", 0, 0, 0.0, 58, right=(), left=("driving", "driving"))
    (mdir / "map.xodr").write_text(_xodr(road, connecting))
    r = M.audit(mdir, "JPN", log=lambda *a: None)
    assert r["lefthand"] and r["signal_approach_lanes"] == 2 and r["with_stop_line"] == 2
    assert r["arrow_lanes"] == 2 and r["with_arrow"] == 2 and r["gaps"]["no_stop_line"] == 0
    assert r["gaps"]["in_junction"] >= 1                       # the lines at x 61, past the road's end
    e = r["examples"]["in_junction"][0]
    assert e["road"] == "stub" and e["marking"] == "stop" and e["x"] == pytest.approx(61.0)
    assert "signal lanes" in M.table([r])


def test_audit_finds_a_lane_without_a_stop_line(tmp_path, monkeypatch):
    mdir = _short_approach(tmp_path)
    plan = R.plan

    def lose_one(*a, **k):
        p = plan(*a, **k)
        p["stop_lines"] = [s for s in p["stop_lines"] if s["lane"] != "stub_1"]
        return p
    monkeypatch.setattr(R, "plan", lose_one)
    r = M.audit(mdir, "DEU", log=lambda *a: None)
    assert r["gaps"]["no_stop_line"] == 1 and r["examples"]["no_stop_line"][0]["sumo_lane"] == "stub_1"


def test_zebra_stops_at_a_cycle_track_of_its_own():
    # a two-lane street (y -6.4..0) and a cycle track touching it (y -8.4..-6.4), a road of its own
    text = _xodr(_road("1", 0, 0, 0.0, 100, right=("driving", "driving")),
                 _road("2", 0, -6.4, 0.0, 100, right=("biking",), width=2.0))
    street = {"x": 50.0, "y": -3.2, "dir": (1.0, 0.0), "width": 4.0, "paint": "zebra", "id": "7"}
    out, n = R.crosswalk_objects(text, [street])
    (rid, _, _, v0, v1, _), = _zones(out)
    assert n == 1 and rid == "1" and v1 - v0 == pytest.approx(6.4)
    track = dict(street, y=-7.4, id="8")       # OSM maps the crossing on the track too: the track is painted
    out, n = R.crosswalk_objects(text, [street, track])
    zones = {z[0]: z[4] - z[3] for z in _zones(out)}
    assert n == 2 and zones == pytest.approx({"1": 6.4, "2": 2.0})


def test_zebra_crosses_the_cycle_lane_of_its_street():
    text = _xodr(_road("1", 0, 0, 0.0, 100, right=("driving", "biking")))
    xs = [{"x": 50.0, "y": -1.6, "dir": (1.0, 0.0), "width": 4.0, "paint": "zebra", "id": "7"}]
    (_, _, _, v0, v1, _), = _zones(R.crosswalk_objects(text, xs)[0])
    assert v1 - v0 == pytest.approx(6.4)
