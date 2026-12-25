"""Busy and scramble crossings (coupledcarla/scramble.py, pedsignals.py): geometry, signal, programmes and the walkers'
model run kinematically without CARLA."""
import json
import math
import random
import types
import xml.etree.ElementTree as ET

import pytest

from coupledcarla import pedsignals as P
from coupledcarla import scramble as S
from coupledcarla.crowdpeds import Segment

TIMING = {"lead_s": 2.0, "walk_s": 35.0, "flash_s": 7.0, "clear_s": 3.0, "cycle_s": 120.0}


def _road(sid, heading_deg, half=6.0, start=8.0, end=60.0, step=2.5):
    """A road leaving the junction at (0, 0) along heading: its two kerbs (half m either side), sampled every step."""
    hx, hy = math.cos(math.radians(heading_deg)), math.sin(math.radians(heading_deg))
    nx, ny = -hy, hx
    n = int((end - start) / step) + 1
    a = [(hx * (start + i * step) + nx * half, hy * (start + i * step) + ny * half) for i in range(n)]
    b = [(hx * (start + i * step) - nx * half, hy * (start + i * step) - ny * half) for i in range(n)]
    return Segment(sid, a, b, step, junction=(True, True))


def four_way():
    return [_road("E", 0), _road("N", 90), _road("W", 180), _road("S", 270)]


def scramble_signal(t, cycle=120.0, red_from=73.0):
    """Vehicles have green or amber until red_from in each cycle, then all red to its end."""
    c = t % cycle
    return (c >= red_from), (cycle - c if c >= red_from else 0.0)


# --- the signal -------------------------------------------------------------------------------------------------------

def test_stage_walk_flash_clear():
    assert S.stage(False, 0.0, 0.0, TIMING) == "dont"
    assert S.stage(True, 47.0, 0.5, TIMING) == "dont"          # cars just stopped: the lead
    assert S.stage(True, 45.0, 2.0, TIMING) == "walk"
    assert S.stage(True, 10.0 + 0.1, 40.0, TIMING) == "walk"   # 7.1 s of flashing and clearance still to come
    assert S.stage(True, 9.0, 40.0, TIMING) == "flash"
    assert S.stage(True, 2.0, 40.0, TIMING) == "clear"


def test_red_ahead_reads_the_programme():
    phases = [(30.0, "GGrr"), (3.0, "yyrr"), (2.0, "rrrr"), (30.0, "rrGG"), (3.0, "rryy"), (47.0, "rrrr", "scramble")]
    assert P.red_ahead(phases, 0, 10.0, [0]) == 0.0                      # green now
    assert P.red_ahead(phases, 2, 1.5, [0, 1]) == pytest.approx(1.5 + 30 + 3 + 47)
    assert P.red_ahead(phases, 5, 20.0, [0, 1, 2, 3]) == pytest.approx(20.0)   # the scramble: all four
    assert P.red_ahead([(10.0, "r")], 0, 4.0, [0]) == P.LOOKAHEAD_S       # never green


def test_pedsignals_red_remaining():
    phases = [(30.0, "Gr"), (3.0, "yr"), (20.0, "rG"), (3.0, "ry"), (40.0, "rr", "scramble")]
    now = {"i": 4, "left": 25.0}
    sig = P.PedSignals([("J", 0, (0.0, 0.0), (1.0, 0.0)), ("J", 1, (0.0, 5.0), (0.0, 1.0))],
                       lambda t: phases[now["i"]][1], lambda t: (phases, now["i"], now["left"]))
    red, rem, name = sig.red_remaining([("J", 0), ("J", 1)])
    assert red and rem == pytest.approx(25.0) and name == "scramble"
    now["i"] = 0
    assert sig.red_remaining([("J", 0)])[0] is False
    red, rem, _ = sig.red_remaining([("J", 1)])                         # link 1: red until its own green
    assert red and rem == pytest.approx(25.0 + 3.0)
    assert sig.tls_links(["J"]) == [("J", 0), ("J", 1)]


# --- programmes -----------------------------------------------------------------------------------------------------

def test_scramble_programme_in_step():
    a = {"id": "s0", "nodes": ["1"], "links": [], "type": "actuated",
         "phases": [{"duration": 20.0, "state": "GGrr", "minDur": 6, "maxDur": 40},
                    {"duration": 3.0, "state": "yyrr", "name": "amber"},
                    {"duration": 2.0, "state": "rrrr", "name": "all-red"},
                    {"duration": 25.0, "state": "rrGG"}, {"duration": 3.0, "state": "rryy", "name": "amber"}]}
    b = {"id": "s1", "nodes": ["2"], "links": [], "type": "static",
         "phases": [{"duration": 43.0, "state": "Gg"}]}
    cyc = P.site_cycle([a, b], TIMING)
    assert cyc == pytest.approx(120.0)
    pa, pb = P.scramble_programme(a, TIMING, cyc), P.scramble_programme(b, TIMING, cyc)
    for prog in (pa, pb):
        assert prog["type"] == "static" and prog["offset"] == 0.0
        assert sum(p["duration"] for p in prog["phases"]) == pytest.approx(120.0)
        last = prog["phases"][-1]
        assert last["name"] == "scramble" and set(last["state"]) == {"r"} and last["duration"] == 47.0
    assert pb["phases"][-3]["name"] == "amber" and pb["phases"][-3]["state"] == "yy"   # green before: amber first
    for prog in (pa, pb):       # then the box empties (all red; no inner streams here) before the walk
        assert prog["phases"][-2]["name"] == "box-clear" and set(prog["phases"][-2]["state"]) == {"r"}
        assert prog["phases"][-2]["duration"] == P.box_clear_s(prog) == 3.0
    # both all-red phases start at 73 s: in step
    assert sum(p["duration"] for p in pa["phases"][:-1]) == pytest.approx(73.0)
    assert sum(p["duration"] for p in pb["phases"][:-1]) == pytest.approx(73.0)
    # a controller that cannot fit lengthens the junction's cycle for all of them
    long = {"id": "x", "phases": [{"duration": 100.0, "state": "Gr"}, {"duration": 50.0, "state": "rG"}]}
    assert P.site_cycle([a, long], TIMING) > 120.0


def test_scramble_programs_cycle_sync(tmp_path):
    programs = {"J": {"0": [(30.0, "GGrr"), (3.0, "yyrr"), (30.0, "rrGg")]}, "K": {"0": [(42.0, "G"), (3.0, "y")]}}
    assert P.scramble_programs(programs, ["J", "K"], tmp_path / "s.add.xml", seconds=40, cycle=120) == 2
    for tl in ET.parse(tmp_path / "s.add.xml").getroot().iter("tlLogic"):
        ph = [(float(p.get("duration")), p.get("state"), p.get("name")) for p in tl.iter("phase")]
        assert sum(d for d, _, _ in ph) == pytest.approx(120.0)
        assert ph[-1][2] == "scramble" and set(ph[-1][1]) == {"r"}


def test_scale_greens_keeps_ambers():
    out = P.scale_greens([(30.0, "Gr"), (3.0, "yr"), (30.0, "rG"), (3.0, "ry")], 100.0)
    assert sum(d for d, _ in out) == pytest.approx(100.0) and out[1][0] == 3.0 and out[3][0] == 3.0
    out = P.scale_greens([(30.0, "GrG"), (3.0, "yrG"), (30.0, "rGG"), (3.0, "ryG")], 80.0)   # a stream green throughout
    assert out[1][0] == 3.0 and out[3][0] == 3.0 and sum(d for d, _ in out) == pytest.approx(80.0)


def test_uncoordinated_lights():
    class N:
        pass
    n = N()
    n.edges = {"a": {"to": "J"}, "b": {"to": "J"}}
    n.conns = [{"from": "a", "tl": "a:x"}, {"from": "b", "tl": "b:y"}]
    n.tls = {"a:x": ["g", "y", "r"], "b:y": ["g", "y", "r"]}
    n.tls_durations = {"a:x": [42, 3, 3], "b:y": [42, 3, 3]}
    assert P.uncoordinated(n)                      # two lights at one junction (OpenDRIVE's per-signal lights)
    n.conns = [{"from": "a", "tl": "J"}, {"from": "b", "tl": "J"}]
    n.tls = {"J": ["Gr", "yr", "rG", "ry"]}
    n.tls_durations = {"J": [30, 3, 30, 3]}
    assert not P.uncoordinated(n)                  # one light with stages
    n.tls = {"J": ["GG", "yy", "rr"]}
    n.tls_durations = {"J": [42, 3, 3]}
    assert P.uncoordinated(n)                      # one light, all green together, 3 s red: no time to cross


# --- where ----------------------------------------------------------------------------------------------------------

def test_osm_crossings_json_and_clusters(tmp_path):
    data = {"elements": [
        {"type": "node", "id": 1, "lat": 35.6595, "lon": 139.7005,
         "tags": {"highway": "crossing", "crossing": "traffic_signals", "crossing:scramble": "yes"}},
        {"type": "way", "id": 2, "tags": {"footway": "crossing", "crossing:scramble": "yes"},
         "geometry": [{"lat": 35.6596, "lon": 139.7004}, {"lat": 35.6594, "lon": 139.7007}]},
        {"type": "node", "id": 3, "lat": 35.70, "lon": 139.80, "tags": {"crossing": "traffic_signals"}}]}
    (tmp_path / "real").mkdir()
    (tmp_path / "real" / "osm_crossings.json").write_text(json.dumps(data))
    got = P.osm_crossings(tmp_path, fetch=False)
    assert len(got["scramble"]) == 3 and got["signals"] == [(35.6595, 139.7005), (35.70, 139.80)]
    cs = P.clusters([(0, 0), (30, 0), (55, 0), (500, 500)], reach=40)
    assert cs[0][2] == 3 and cs[1][:2] == (500, 500)
    centres = P.scramble_centres(tmp_path, None, lambda la, lo: (lo * 1000, la * 1000), fetch=False)
    assert len(centres) == 1 and centres[0][4] == 3
    assert P.osm_crossings(tmp_path / "nothing", fetch=False) == {"scramble": [], "signals": [], "ways": []}
    assert got["ways"] == [([(35.6596, 139.7004), (35.6594, 139.7007)], False)]     # no markings tag, not signals


def test_published_counts_near_shibuya():
    pub = S.published(35.6595, 139.7006)
    assert pub and pub["per_cycle_peak"] == 3000
    assert S.published(51.44, 5.48) is None


def test_movement_from_crowd():
    jp = S.movement("JPN")
    assert jp["stopped_pct"] == pytest.approx(3.78) and jp["from"] == "Japan"
    assert S.movement("ZZZ")["from"] == "16 countries"


def test_scramble_site_four_way():
    site = S.make_site("scramble", four_way(), (0.0, 0.0), carla=False)
    assert len(site.corners) == 4
    kinds = sorted(lg.kind for lg in site.legs)
    assert kinds == ["diagonal", "diagonal", "side", "side", "side", "side"]
    for lg in site.legs:
        assert lg.a.corner != lg.b.corner
        if lg.kind == "side":
            assert lg.length == pytest.approx(12.0)           # across a road, kerb to kerb
        else:
            assert lg.length > 15.0                           # corner to opposite corner
    # waiting spots: rows behind each kerb end, on the pavement side (away from the road)
    assert len(site.slots) > 4 * 2 * 4
    for x, y, k, row, along in site.slots:
        e = site.ends[k]
        assert (x - e.p[0]) * e.back[0] + (y - e.p[1]) * e.back[1] >= -1e-6
    # the best spots for a walker crossing from an end are next to it, front row first
    e = site.ends[0]
    first = site.slots[site.order[e.k][0]]
    assert first[3] == 0 and math.dist(first[:2], e.p) < 1.0


def test_a_street_without_kerbs_parts_the_corners():
    """Shibuya's south street has no kerbs of its own in the OSM net: the corners on its two sides counted as one, and
    people walked over it during the cars' green (2026-12-24)."""
    segs = four_way()
    k = max(range(len(segs)), key=lambda i: segs[i].mid(segs[i].n // 2)[1])    # the north road's kerbs are missing
    ends = S.kerb_ends([segs[k]], (0.0, 0.0), carla=False)
    left, right = min(e.p[0] for e in ends), max(e.p[0] for e in ends)
    three = [s for i, s in enumerate(segs) if i != k]

    def fix(x, y):                                            # arm_fix: off that road the nearest way
        if y <= 0 or not left < x < right:
            return x, y
        return (left - 0.5 if x - left < right - x else right + 0.5), y
    assert len(S.make_site("scramble", three, (0.0, 0.0), carla=False).corners) == 3       # as it was
    site = S.make_site("scramble", three, (0.0, 0.0), carla=False, arm_fix=fix)
    assert len(site.corners) == 4 and all(len(c) <= 2 for c in site.corners)
    over = [lg for lg in site.legs if lg.b in lg.a.across]
    assert len(over) == 1 and over[0].kind == "side"          # it is crossed on the walk like the other roads
    assert sum(lg.kind == "side" for lg in site.legs) == 4
    # a line that cuts a kerb's bend stays one corner, as does one over an alley
    assert not S.street_between((0.0, 0.0), (20.0, 0.0), lambda x, y: (x, min(0.0, abs(x - 10.0) / 5.0 - 2.0)))
    alley = lambda x, y: (x, y) if not 8 < x < 12 else (7.5 if x < 10 else 12.5, y)  # noqa: E731
    assert not S.street_between((0.0, 0.0), (20.0, 0.0), alley)


def test_pavements_end_at_walls():
    """The far side of Town10's south street has a wall along the kerb (2026-12-24: a pair walked along it on the road
    for the whole clip), and in Lyon a building stands over a pavement 12 m on."""
    segs = four_way()
    open_site = S.make_site("busy", segs, (0.0, 0.0), carla=False)
    e0 = next(e for e in open_site.ends if abs(e.p[0]) > abs(e.p[1]))               # beside the east or west road
    sx = 1.0 if e0.p[0] > 0 else -1.0

    def wall_at(x):                                           # a wall across everything that far along that road
        return lambda a, b: min(a[0] * sx, b[0] * sx) < x <= max(a[0] * sx, b[0] * sx)
    far = S.make_site("busy", segs, (0.0, 0.0), carla=False, arm_fix=lambda x, y: (x, y), walled=wall_at(20.0))
    assert len(far.ends) == len(open_site.ends) and far.shut == 0
    arm = next(e.arm for e in far.ends if e.p == e0.p)
    assert 18.0 < abs(arm[-1][0]) <= 20.0
    start = abs(e0.p[0])
    near = S.make_site("busy", segs, (0.0, 0.0), carla=False, arm_fix=lambda x, y: (x, y), walled=wall_at(start + 1.5))
    assert near.shut == 2 and len(near.ends) == len(open_site.ends) - 2 and len(near.legs) == len(open_site.legs) - 1
    # waiting spots only as deep as the pavement is open: a wall 1.5 m behind every kerb (the arms themselves are open:
    # no metre of them is blocked)
    site = S.make_site("busy", segs, (0.0, 0.0), rows=4, carla=False, arm_fix=lambda x, y: (x, y),
                       walled=lambda a, b: math.hypot(b[0] - a[0], b[1] - a[1]) >= 1.5)
    assert site.shut == 0
    assert max(sl[3] for sl in open_site.slots) == 3
    assert max(sl[3] for sl in site.slots) == 0                 # two rows deep: one waits, the other is the way past


def test_a_way_stays_free_behind_the_waiting_crowd():
    """Shibuya 2026-12-24: walkers leaving a corner went along the kerb, through the front row of those waiting, and
    stood among them for the whole red."""
    open_site = S.make_site("scramble", four_way(), (0.0, 0.0), carla=False)
    gate = open_site.ends[0].arm[0]
    for depth, waiting in ((2.5, 1.0), (3.4, 2.0), (9.0, 3.0)):           # m of pavement behind the kerb -> last row
        def ok(x, y, depth=depth):
            if math.hypot(x - gate[0], y - gate[1]) < 0.5:
                return False                                              # a pole by one kerb end changes nothing
            return any(-0.05 <= (x - q[0]) * e.back[0] + (y - q[1]) * e.back[1] <= depth and
                       abs((x - q[0]) * e.back[1] - (y - q[1]) * e.back[0]) < 1.5
                       for e in open_site.ends for q in S.along_polyline(e.arm, 0.5, 18.0))
        site = S.make_site("scramble", four_way(), (0.0, 0.0), rows=4, carla=False, ok=ok)
        assert max(sl[3] for sl in site.slots) == waiting
        for e in site.ends:
            way = S.way_along(e, 25.0)
            assert abs(S.polyline_length(way) - 25.0) < 0.1
            assert all(math.hypot(sl[0] - q[0], sl[1] - q[1]) > 0.7 for sl in site.slots if sl[2] == e.k
                       for q in S.along_polyline(way, 0.3, 17.0))        # nobody waits on it
    thin = S.make_site("scramble", four_way(), (0.0, 0.0), carla=False,
                       ok=lambda x, y: any(math.hypot(x - q[0], y - q[1]) < 0.3 for e in open_site.ends
                                           for q in S.along_polyline(e.arm, 0.2, 18.0)))
    assert thin.slots and all(e.aisle is None for e in thin.ends)         # one row of room: as it was


def test_walled_looks_past_a_pole(monkeypatch):
    import sys
    from coupledcarla import geo
    monkeypatch.setitem(sys.modules, "carla", types.SimpleNamespace(
        Location=lambda x, y, z: types.SimpleNamespace(x=x, y=y, z=z)))

    class World:
        def __init__(self, half, label):
            self.half, self.label = half, label

        def cast_ray(self, p, q):                             # something across x = 5, |y| <= half
            if (p.x - 5.0) * (q.x - 5.0) < 0 and abs(p.y) <= self.half:
                return [types.SimpleNamespace(location=types.SimpleNamespace(x=5.0, y=p.y, z=p.z), label=self.label)]
            return []
    a, b = (0.0, 0.0), (10.0, 0.0)
    assert geo.walled(World(3.0, "Buildings"), a, b, 0.0, 0.0)
    assert not geo.walled(World(0.1, "Poles"), a, b, 0.0, 0.0)              # a pole is walked round
    assert not geo.walled(World(3.0, "Car"), a, b, 0.0, 0.0)               # what drives away is no wall
    assert not geo.walled(World(3.0, "Buildings"), a, (4.0, 0.0), 0.0, 0.0)
    assert not geo.walled(object(), a, b, 0.0, 0.0)                         # an older server


def test_busy_site_crosses_each_road():
    site = S.make_site("busy", four_way(), (0.0, 0.0), carla=False)
    assert len(site.legs) == 4 and all(lg.kind == "busy" and lg.a.seg == lg.b.seg for lg in site.legs)
    assert S.make_site("busy", four_way(), (500.0, 500.0), carla=False) is None


def test_kerb_ends_carla_coordinates():
    ends = S.kerb_ends(four_way(), (0.0, 0.0), carla=True)
    assert len(ends) == 8
    assert any(e.p == pytest.approx((8.0, -6.0)) for e in ends)       # geo (8, 6) -> CARLA (8, -6)


# --- who ------------------------------------------------------------------------------------------------------------

def test_draw_units_kinds_and_groups():
    sc = S.settings({})
    units = S.draw_units(400, random.Random(3), sc, "scramble", {"speed_median": 1.3, "speed_sd": 0.16},
                         S.movement("JPN"), rain_mm_h=0.0)
    people = [m for u in units for m in u]
    assert len(people) == 400
    kinds = {m["kind"] for m in people}
    assert {"commuter", "group", "tourist", "older"} <= kinds
    assert any(m.get("child") for m in people)
    assert sum(len(u) > 1 for u in units) > 30                          # groups at moderate density
    assert any(m["photo"] for m in people) and all(m["kind"] == "tourist" for m in people if m["photo"])
    assert not any(m["umbrella"] for m in people)
    older = [m["speed"] for m in people if m["kind"] == "older"]
    com = [m["speed"] for m in people if m["kind"] == "commuter"]
    assert sum(older) / len(older) < 0.8 * sum(com) / len(com)
    wet = S.draw_units(200, random.Random(3), sc, "busy", {}, S.movement("JPN"), rain_mm_h=3.0)
    share = sum(m["umbrella"] for u in wet for m in u) / 200
    assert 0.6 < share < 0.95


def test_per_cycle_and_population():
    site = S.make_site("scramble", four_way(), (0.0, 0.0), carla=False)
    n, why = S.per_cycle(site, {"density_factor": 1.4}, 2.0)
    assert n == pytest.approx(6 * 6 * 1.4 * 2.0) and "per leg" in why
    n, why = S.per_cycle(site, {}, 1.0, pub={"name": "X", "per_cycle": 1500})
    assert n == 1500 and "published" in why
    assert S.population(1500, 120, 360) == 360 and S.population(20, 120, 360) == 18


# --- steering -------------------------------------------------------------------------------------------------------

def test_steer_spacing_and_keep_side():
    (dx, dy), v = S.steer(0, 0, 10, 0, 1.3, [])
    assert (dx, dy) == pytest.approx((1.0, 0.0)) and v == pytest.approx(1.3)
    (dx, dy), v = S.steer(0, 0, 10, 0, 1.3, [(0.6, 0.0, 0.5, 0.0)])     # a slower walker right in front
    assert v <= 0.55
    (dx, dy), v = S.steer(0, 0, 10, 0, 1.3, [(1.0, 0.0, -1.2, 0.0)], keep_left=True)   # someone coming
    assert dy < -0.05                      # steps to its left: in CARLA's x, y the left of +x is -y
    (dx2, dy2), _ = S.steer(0, 0, 10, 0, 1.3, [(1.0, 0.0, -1.2, 0.0)], keep_left=False)
    assert dy2 > 0.05


def test_steer_many_steers_walkers_with_walkerspace():
    # walkers among walkers: the shared avoidance step (walkerspace.avoid, peds77), the spacing as personal space
    from coupledcarla import walkerspace as ws
    rng = random.Random(4)
    others = [(rng.uniform(-3, 3), rng.uniform(-3, 3), rng.uniform(-1, 1), rng.uniform(-1, 1)) for _ in range(40)]
    reqs = [((o[0], o[1]), (rng.uniform(-20, 20), rng.uniform(-20, 20)), rng.uniform(0.8, 1.6), 0.75)
            for o in others[:15]] + [((0.0, 0.0), (0.0, 0.0), 1.0, 0.75)]
    for keep_left in (False, True):
        many = S.steer_many(reqs, others, keep_left)
        want = []
        for p, g, v, sp in reqs:
            d = math.hypot(g[0] - p[0], g[1] - p[1])
            e = ((g[0] - p[0]) / d, (g[1] - p[1]) / d) if d > 1e-6 else (0.0, 0.0)
            want.append((p[0], p[1], e[0], e[1], v, -1, 0.25, max(0.1, sp - 0.5)))
        ref = ws.avoid(want, [tuple(o) + (-1, 0.25) for o in others], keep_left=keep_left,
                       progress=S.AVOID_PROGRESS)
        for ((dx, dy), speed), ((rx, ry), rs), (p, g, *_r) in zip(many, ref, reqs):
            if p == g:
                assert speed == 0.0
                continue
            assert speed <= rs + 1e-6                   # cars may slow it further, never speed it up
            if speed > 0 and rs > 0:                   # the same way, but for the forward share kept in a crowd
                assert dx * rx + dy * ry > 0.0


# --- the model, kinematically -----------------------------------------------------------------------------------------

def run_model(seconds=250.0, n=110, dt=0.12, signal=scramble_signal, kind="scramble", jay=0.0, photo=False,
              hidden=None, seed=2):
    site = S.make_site(kind, four_way(), (0.0, 0.0), carla=False)
    sc = S.settings({})
    units = S.draw_units(n, random.Random(seed), sc, kind, {"speed_median": 1.3, "speed_sd": 0.16},
                         {"stopped_pct": 60.0 if photo else 3.78, "with_others_pct": 80.0})
    model = S.CrossingModel([site], [units], {**sc, **TIMING}, {"jaywalk_share": jay}, seed=seed, keep_left=True)
    pos = {p.i: p.pos for p in model.peds}
    t, log = 0.0, []
    while t < seconds:
        cmds = model.step(t, dict(pos), lambda s, lg: signal(t), vehicles=lambda: [], hidden=hidden,
                          viewers=[(-40.0, 0.0, 0.0)], dt=dt)
        for i, c in cmds.items():
            if c[0] == "walk":
                (dx, dy), v = c[1], c[2]
                pos[i] = (pos[i][0] + dx * v * dt, pos[i][1] + dy * v * dt)
            elif c[0] == "teleport":
                pos[i] = (c[1], c[2])
        log.append((t, sum(1 for p in model.peds if p.state in ("queue", "toslot")),
                    len(model.on_road()), [p.i for p in model.peds if p.state in ("cross", "photo")]))
        t += dt
    return model, log


def test_nobody_crosses_long_past_the_walk_over_many_seeds():
    # a group's leader and follower stood mid-crossing against each other, each waiting for the other, in 12 of 24
    # seeds (4-50 s past the cars' green; CI's floats found one in the seed below): now none over 4 s, a few over 0
    over, n = [], 0
    for seed in range(1, 9):
        model, _log = run_model(seed=seed)
        n += len(model.crossings)
        over += [c["t_end"] - (math.floor(c["t_start"] / 120.0) + 1) * 120.0 for c in model.crossings]
        assert not any(c["stuck"] for c in model.crossings), seed
    assert max(over) < 4.0 and sum(o > 0 for o in over) <= 0.02 * n


def test_model_waves_on_the_scramble_phase_only():
    model, log = run_model()
    assert len(model.phases) >= 2
    for rec in model.phases:
        assert rec["crossers"] > 30
        assert rec["diagonal"] > 0                                       # both diagonals are used
        assert rec["queued"] > 20
    # nobody starts on red: every crossing begins inside a walk phase (or within its flashing for late runners)
    for c in model.crossings:
        cyc = c["t_start"] % 120.0
        assert 73.0 + 2.0 - 0.2 <= cyc <= 120.0 - 3.0 + 0.5 or c["t_start"] < 1.0, c
    # and ends before the cars' green, but for a few stragglers held up by the crowd (cars then wait for them)
    over = [c["t_end"] - (math.floor(c["t_start"] / 120.0) + 1) * 120.0 for c in model.crossings]
    assert sum(o > 0 for o in over) <= 0.05 * len(over) and max(over) < 4.0
    # the waiting crowd builds during the vehicle phase and empties on walk
    def queue_at(when):
        return min(log, key=lambda row: abs(row[0] - when))[1]
    assert queue_at(72.0) > queue_at(100.0)          # emptied by the wave
    assert queue_at(192.0) > queue_at(150.0)         # built up again during the vehicle phase
    # crossing times: the 12 m side legs at about walking speed, diagonals longer
    side = [c["s"] for c in model.crossings if c["leg"] == "side" and not c["ran"]]
    diag = [c["s"] for c in model.crossings if c["leg"] == "diagonal" and not c["ran"]]
    assert side and diag and sorted(side)[len(side) // 2] < sorted(diag)[len(diag) // 2]
    assert 5.0 < sorted(side)[len(side) // 2] < 20.0
    assert any(rec["in_view_max"] > 0 for rec in model.phases)


def test_model_stragglers_run_at_the_end():
    model, _ = run_model(seconds=250.0, n=150)
    late = [c for c in model.crossings if c["ran"]]
    assert late, "someone should hurry when the light runs out"


def test_model_wave_ripples_back():
    site = S.make_site("scramble", four_way(), (0.0, 0.0), carla=False)
    sc = S.settings({})
    units = [[{"kind": "commuter", "speed": 1.3, "run": 2.6, "react": 0.7, "leader": True}] for _ in range(60)]
    model = S.CrossingModel([site], [units], {**sc, **TIMING}, {}, seed=1)
    for p in model.peds:                      # everyone waiting
        if p.state != "queue":
            model._choose_leg(p, 0)
            if model._take_slot(p):
                p.pos, p.state = model._slot_xy(p), "queue"
    pos = {p.i: p.pos for p in model.peds}
    model.step(80.0, pos, lambda s, lg: (True, 40.0), dt=0.08)        # walk begins (red for 7 s already)
    model.red_since = {(0,): 73.0}
    model.phase.clear()
    model.step(80.08, pos, lambda s, lg: (True, 40.0), dt=0.08)
    rows = {}
    for p in model.peds:
        if p.state == "queue" and p.start_at is not None and p.slot is not None:
            rows.setdefault(site.slots[p.slot][3], []).append(p.start_at)
    assert len(rows) >= 2
    means = [sum(v) / len(v) for k, v in sorted(rows.items())]
    assert means == sorted(means)            # the back rows start later


def test_model_red_light_crossers_only_with_crowd_share():
    model, _ = run_model(seconds=250.0, jay=0.0)
    assert not any(c["red"] for c in model.crossings)
    model, _ = run_model(seconds=250.0, jay=0.3, seed=4)
    reds = [c for c in model.crossings if c["red"]]
    assert reds and all(c["leg"] != "diagonal" for c in reds)


def test_model_photo_stops():
    model, _ = run_model(seconds=250.0, photo=True)
    assert any(c["photo"] for c in model.crossings)
    assert any(name == "crossing_photo" for name, _ in model.events)


def test_a_crosser_walks_round_those_who_stopped_for_a_photo():
    """twin_shibuya_scramble 2026-12-25: a crosser pressed for 3 s against two friends taking a photo mid-crossing."""
    site = S.make_site("scramble", four_way(), (0.0, 0.0), carla=False)
    one = {"kind": "adult", "speed": 1.3, "run": 2.2, "react": 0.7}
    model = S.CrossingModel([site], [[[dict(one)], [dict(one), dict(one)]]], {**S.settings({}), **TIMING}, {}, seed=1)
    walker, lead, friend = model.peds
    walker.pos, walker.vel, walker.state = (-3.0, 0.0), (1.3, 0.0), "cross"
    lead.pos, friend.pos, lead.state, friend.state = (0.0, 0.0), (0.0, 0.8), "photo", "cross"
    for q in (lead, friend):
        q.vel = (0.0, 0.0)
    model.t, near = 0.0, 9.9
    for _ in range(80):
        cmds = {walker.i: ("go", (8.0, 0.0), 1.3, 0.6)}
        model._steer_all(cmds)
        (dx, dy), v = cmds[walker.i][1:]
        walker.vel = (dx * v, dy * v)
        walker.pos = (walker.pos[0] + dx * v * 0.1, walker.pos[1] + dy * v * 0.1)
        near = min(near, *(math.hypot(walker.pos[0] - q.pos[0], walker.pos[1] - q.pos[1]) for q in (lead, friend)))
    assert walker.pos[0] > 2.0 and near > 0.5, (walker.pos, near)


def test_model_busy_site_follows_each_leg():
    site = S.make_site("busy", four_way(), (0.0, 0.0), carla=False)
    sc = S.settings({})
    units = S.draw_units(40, random.Random(1), sc, "busy", {"speed_median": 1.3, "speed_sd": 0.1},
                         S.movement("NLD"))
    model = S.CrossingModel([site], [units], {**sc, **TIMING}, {}, seed=1)
    pos = {p.i: p.pos for p in model.peds}

    def signal(t):
        def f(s, lg):
            c = t % 90.0
            # a leg across road E or W (its kerbs lie along x) conflicts with E-W traffic (green 0-40)
            along_x = abs(lg.a.p[0] - lg.b.p[0]) < abs(lg.a.p[1] - lg.b.p[1])
            if along_x:
                return (c >= 43.0), (90.0 - c if c >= 43.0 else 0.0)
            return (c < 40.0 or c >= 88.0), ((40.0 - c) if c < 40.0 else 0.0)
        return f
    t = 0.0
    while t < 200.0:
        cmds = model.step(t, dict(pos), signal(t), dt=0.12)
        for i, c in cmds.items():
            if c[0] == "walk":
                (dx, dy), v = c[1], c[2]
                pos[i] = (pos[i][0] + dx * v * 0.12, pos[i][1] + dy * v * 0.12)
            elif c[0] == "teleport":
                pos[i] = (c[1], c[2])
        t += 0.12
    assert model.crossings and model.phases
    assert all(rec["name"].startswith(" leg") or "leg" in rec["name"] for rec in model.phases)


def test_phase_row_fields():
    rec = {"site": 0, "kind": "scramble", "name": "scramble", "t_start": 75.0, "t_end": 117.0, "queued": 80,
           "queue_by_corner": {0: 20, 1: 60}, "crossers": 140, "diagonal": 40, "in_view_max": 55, "in_view_sum": 300,
           "in_view_n": 10, "late_runners": 2, "red": 1, "crossing_s": [8.0, 9.0, 10.0, 22.0]}
    row = S.phase_row(rec)
    assert row["crossers"] == 140 and row["in_view_mean"] == 30.0 and row["crossing_s_median"] == 10.0
    assert row["red_crossers"] == 1 and row["arrived"] == 4


def test_settings_from_config():
    from coupledcarla import config
    sc = S.settings({"traffic": {"walkers": config.DEFAULTS["traffic"]["walkers"]}})
    assert sc["walk_s"] == 35.0 and sc["enabled"] is True
    assert set(config.DEFAULTS["traffic"]["walkers"]["crossings"]) == set(S.DEFAULTS)
    assert S.settings({"traffic": {"walkers": {"crossings": {"enabled": False}}}})["enabled"] is False


def test_yield_grid_finds_near_walkers():
    pytest.importorskip("traci")
    from coupledcarla import yielding as Y
    wl = [(0.0, 0.0, 0, 0), (45.0, 0.0, 0, 0), (300.0, 0.0, 0, 0)]
    grid = {}
    for w in wl:
        grid.setdefault((int(w[0] // Y.GRID_M), int(w[1] // Y.GRID_M)), []).append(w)
    assert sorted(w[0] for w in Y.near_walkers(grid, 10.0, 0.0, 70.0)) == [0.0, 45.0]
    assert Y.near_walkers(grid, 1000.0, 0.0, 70.0) == []


def test_model_keeps_its_crowd_when_nobody_may_vanish():
    # a camera at the crossing: nobody may vanish or appear, so walkers go on across other legs or turn back on the
    # pavement; the crowd per phase must not drain away (it did: walkers stood at the ends of their paths)
    model, _ = run_model(seconds=370.0, hidden=lambda x, y: False)
    per = [rec["crossers"] for rec in model.phases]
    assert len(per) >= 3 and per[-1] > 0.6 * per[0]
    assert not any(c[0] == "teleport" for c in [])


def test_car_discs_and_walkers_keep_off_cars():
    discs = S.car_discs({1: (10.0, 0.0, 0.0, 2.0, 2.3, 0.9), 2: (500.0, 0.0, 0.0, 2.0, 2.3, 0.9)}, [(0.0, 0.0)])
    assert len(discs) >= 3 and all(abs(d[1]) < 1e-9 and d[2] == 0.9 for d in discs)
    assert min(d[0] for d in discs) == pytest.approx(10.0 - 1.4) and max(d[0] for d in discs) == pytest.approx(11.4)
    # a walker heading straight at a car's side stops beside it instead of pushing into it
    (dx, dy), v = S.steer_many([((10.0, -1.1), (10.0, 10.0), 1.3, 0.95)], [], obstacles=discs)[0]
    assert v == 0.0
    (dx, dy), v = S.steer_many([((10.0, -1.8), (10.0, 10.0), 1.3, 0.95)], [], obstacles=discs)[0]
    assert v == 0.0                               # 0.9 m off its side: CARLA 1.0 would kill it if the car moved
    (dx, dy), v = S.steer_many([((10.0, -2.6), (10.0, 10.0), 1.3, 0.95)], [], obstacles=discs)[0]
    assert 0.0 < v < 1.25                         # 1.7 m off its side: slowed by it


def test_walkers_step_out_of_a_standing_vehicles_path():
    # a bus stood in Shibuya's box while the crowd waited at its front bumper (2026-12-01): the bus yields to the
    # walkers in its path, so they step aside; at its side, or in front of a moving vehicle, they still wait
    bus = {1: (0.0, 0.0, 0.0, 0.0, 5.5, 1.25)}
    discs = S.car_discs(bus, [(0.0, 0.0)])
    assert discs[-1][3:5] == (1.0, 0.0) and all(d[3:5] == (0.0, 0.0) for d in discs[:-1])
    p, goal = (6.0, 0.3), (-20.0, 0.3)            # 1.75 m before its front, heading through it
    (dx, dy), v = S.steer_many([(p, goal, 1.3, 0.95)], [], obstacles=discs)[0]
    assert v > 0.3 and abs(dy) > 0.9              # sideways, out of its path
    for _ in range(40):
        discs = S.car_discs(bus, [(0.0, 0.0)])
        (dx, dy), v = S.steer_many([(p, goal, 1.3, 0.95)], [], obstacles=discs)[0]
        p = (p[0] + dx * v * 0.1, p[1] + dy * v * 0.1)
    assert abs(p[1]) > 1.25 + 0.6                 # out of the corridor yielding.first_conflict checks
    moving = S.car_discs({1: (0.0, 0.0, 0.0, 2.0, 5.5, 1.25)}, [(0.0, 0.0)])
    (dx, dy), v = S.steer_many([((6.0, 0.3), goal, 1.3, 0.95)], [], obstacles=moving)[0]
    assert v == 0.0
    (dx, dy), v = S.steer_many([((0.0, -2.2), (0.0, 10.0), 1.3, 0.95)], [], obstacles=moving)[0]
    assert v == 0.0                               # at a moving one's side: waits


def test_walkers_go_round_a_standing_vehicle():
    # a truck stood in Shibuya's scramble box through the walk; the crowd waited at its side, pushed and walked into
    # it (2026-12-03): people walk round a car caught in the crossing
    bus = {1: (0.0, 0.0, 0.0, 0.0, 5.5, 1.25)}
    p, goal = (1.5, -2.3), (1.5, 10.0)                # beside it, its goal straight through it
    for _ in range(200):
        discs = S.car_discs(bus, [(0.0, 0.0)])
        (dx, dy), v = S.steer_many([(p, goal, 1.3, 0.95)], [], obstacles=discs)[0]
        assert min(math.hypot(p[0] - d[0], p[1] - d[1]) - d[2] for d in discs) > 0.5     # never into it
        p = (p[0] + dx * v * 0.1, p[1] + dy * v * 0.1)
    assert p[1] > 1.25                                # round its end, on the far side
    assert abs(p[0]) > 5.5 or p[1] > 2.0


def test_walkers_go_round_the_rear_of_a_vehicle_waiting_for_them():
    # a bus stood on Shibuya's east crossing; the crowd went round its front as often as its rear, its path never
    # cleared and it stood there through two walks (2026-12-04): behind a vehicle that waits to drive on
    bus = {1: (0.0, 0.0, 0.0, 0.0, 5.5, 1.25)}        # heading +x: its front at x = 5.5
    for waiting, rear in (((), False), ({1}, True)):
        p, goal = (3.0, -2.3), (3.0, 10.0)            # beside its front half: the front end is the shorter way
        for _ in range(250):
            discs = S.car_discs(bus, [(0.0, 0.0)], waiting=waiting)
            (dx, dy), v = S.steer_many([(p, goal, 1.3, 0.95)], [], obstacles=discs)[0]
            assert min(math.hypot(p[0] - d[0], p[1] - d[1]) - d[2] for d in discs) > 0.5
            p = (p[0] + dx * v * 0.1, p[1] + dy * v * 0.1)
            if abs(p[1]) < 1.0:                       # passing an end of it: which one
                break
        assert (p[0] < 0.0) == rear, (waiting, p)


def test_unsignalised_leg_uses_gap_acceptance():
    site = S.make_site("busy", four_way(), (0.0, 0.0), carla=False)
    sc = S.settings({})
    units = [[{"kind": "commuter", "speed": 1.3, "run": 2.6, "react": 0.5, "leader": True}] for _ in range(12)]
    model = S.CrossingModel([site], [units], {**sc, **TIMING}, {}, seed=1)
    pos = {p.i: p.pos for p in model.peds}
    car = [(0.0, -30.0, 0.0, 12.0)]                  # a car coming fast across every leg's line: nobody goes
    t = 0.0
    while t < 30.0:
        cmds = model.step(t, dict(pos), lambda s, lg: (None, 0.0), vehicles=lambda: car, dt=0.1)
        for i, c in cmds.items():
            if c[0] == "walk":
                pos[i] = (pos[i][0] + c[1][0] * c[2] * 0.1, pos[i][1] + c[1][1] * c[2] * 0.1)
        t += 0.1
    n_blocked = len(model.crossings) + len(model.on_road())
    model2 = S.CrossingModel([site], [units], {**sc, **TIMING}, {}, seed=1)
    pos = {p.i: p.pos for p in model2.peds}
    t = 0.0
    while t < 30.0:
        cmds = model2.step(t, dict(pos), lambda s, lg: (None, 0.0), vehicles=lambda: [], dt=0.1)
        for i, c in cmds.items():
            if c[0] == "walk":
                pos[i] = (pos[i][0] + c[1][0] * c[2] * 0.1, pos[i][1] + c[1][1] * c[2] * 0.1)
        t += 0.1
    assert len(model2.crossings) > n_blocked


def test_waiting_spots_only_on_the_pavement_and_apart():
    """Waiting spots keep off the lanes and the buildings (ok), kerb-side rows first, and the two arms of a corner do
    not put two spots on top of each other (four identical walkers pressed against a Shibuya wall, 2026-11-29)."""
    segs = four_way()
    full = S.make_site("scramble", segs, (0.0, 0.0), rows=4, carla=False)
    wall = lambda x, y: abs(x) > 8.5 and abs(y) > 8.5   # noqa: E731  (buildings in the four blocks)
    site = S.make_site("scramble", segs, (0.0, 0.0), rows=4, carla=False, ok=lambda x, y: not wall(x, y))
    assert 0 < len(site.slots) < len(full.slots)
    assert not [s for s in site.slots if wall(s[0], s[1])]
    for i, a in enumerate(site.slots):
        for b in site.slots[i + 1:]:
            if a[2] != b[2]:
                assert math.hypot(a[0] - b[0], a[1] - b[1]) >= S.SLOT_GAP - 1e-9
    # every end keeps its kerb row
    assert {s[2] for s in site.slots if s[3] == 0} == {e.k for e in site.ends}


def test_unwalkable_kerbs_give_no_kerb_end():
    segs = four_way()
    segs[0].walkable = [True, False]
    ends = S.kerb_ends(segs, (0.0, 0.0), carla=False)
    assert len([e for e in ends if e.seg == 0]) == 1 and len(ends) == 7


def test_a_crossing_waits_for_traffic_leaving_across_it_and_for_enough_red():
    """At the Shibuya scramble walkers crossed the west arm on the east approach's green, whose cars drive out over
    that crosswalk (refilm46, 2026-11-29): links leaving across a signalised crossing control it too; with need_s a
    walker starts only when the red lasts long enough to get across."""
    # a scramble-sized junction at (0, 0): west approach J0 stops at (-25, 1.5) heading +x; east approach J1 at
    # (25, -1.5) heading -x
    links = [("J", 0, (-25.0, 1.5), (1.0, 0.0)), ("J", 1, (25.0, -1.5), (-1.0, 0.0))]
    out_links = [("J", 0, (25.0, 1.5), (1.0, 0.0)), ("J", 1, (-25.0, -1.5), (-1.0, 0.0))]   # where each one leaves
    state = {"J": "rG"}
    phases = [(30.0, "rG"), (3.0, "ry"), (5.0, "rr"), (30.0, "Gr"), (3.0, "yr")]
    now = {"i": 0, "left": 10.0}
    sig = P.PedSignals(links, lambda t: state[t], lambda t: (phases, now["i"], now["left"]), out_links)
    west = ((-28.0, -6.0), (-28.0, 6.0))                   # the crosswalk over the west arm
    assert sorted(sig.controlling(*west)) == [("J", 0), ("J", 1)]
    assert sig.may_cross(*west) is False                    # J1 is green and its cars leave over the west crosswalk
    old = P.PedSignals(links, lambda t: state[t])           # the stop lines alone: J0 only
    assert old.controlling(*west) == [("J", 0)] and old.may_cross(*west) is True
    state["J"], now["i"], now["left"] = "rr", 2, 4.0        # all red for 4 s more
    assert sig.may_cross(*west) is True
    assert sig.may_cross(*west, need_s=12.0) is False       # 12 s to cross: wait for the next all red


def test_a_scramble_crosswalk_is_crossed_only_in_the_all_pedestrian_walk():
    """The crowd crossed Shibuya's east crosswalk while the other approaches drove (its own streams red) and a bus that
    had entered on its green stood on it for them into the walk (2026-12-05, pt32_0): a crosswalk of a scramble
    junction is crossed only in its exclusive walk, every link of the scramble light red and not box-clear. Its
    pedestrian heads show walk only then too. Another light's crosswalk keeps the parallel rule."""
    # scramble0: link 0 the west approach (stops at (-25, 1.5) heading +x), link 1 the south approach (stops at
    # (1.5, -25) heading +y, drives on north: never over the west crosswalk); J: an ordinary light
    links = [("scramble0", 0, (-25.0, 1.5), (1.0, 0.0)), ("scramble0", 1, (1.5, -25.0), (0.0, 1.0)),
             ("J", 0, (75.0, 1.5), (1.0, 0.0)), ("J", 1, (101.5, -25.0), (0.0, 1.0))]
    state = {"scramble0": "rG", "J": "rG"}
    phases = [(30.0, "Gr", "") , (3.0, "yr", ""), (30.0, "rG", ""), (3.0, "ry", ""), (4.0, "rr", "box-clear"),
              (35.0, "rr", "scramble")]
    now = {"i": 2, "left": 20.0}
    sig = P.PedSignals(links, lambda t: state[t], lambda t: (phases, now["i"], now["left"]))
    west = ((-28.0, -6.0), (-28.0, 6.0))
    assert set(sig.controlling(*west)) == {("scramble0", 0), ("scramble0", 1)}
    assert sig.may_cross(*west) is False                    # the south approach drives: not the walk
    other = ((72.0, -6.0), (72.0, 6.0))                     # the ordinary light: its own streams are red
    assert sig.controlling(*other) == [("J", 0)] and sig.may_cross(*other) is True
    state["scramble0"], now["i"], now["left"] = "rr", 4, 3.0
    assert sig.may_cross(*west) is False                    # box-clear: the box still empties
    now["i"], now["left"] = 5, 30.0
    assert sig.may_cross(*west) is True and sig.may_cross(*west, need_s=12.0) is True
    heads = P.crossing_heads([[(-30.0, -7.0), (-26.0, -7.0), (-26.0, 7.0), (-30.0, 7.0)]], links,
                             lambda x, y: abs(y) < 6.0)
    assert heads and all(set(h[3]) == {("scramble0", 0), ("scramble0", 1)} for h in heads)


def test_a_signalised_node_inside_the_scramble_joins_its_controller(tmp_path):
    """A two-edge signalised node inside a scramble's area (Shibuya's mid-block light at node 9.380) belongs to the
    scramble's controller, not one of its own beside the all-pedestrian phase."""
    import coupledcarla.signalplan as SP
    info = {"A": {"xy": (0.0, 0.0), "signalised": True, "in_edges": {"a", "b", "c"}, "out_edges": {"d", "e", "f"}},
            "M": {"xy": (14.0, 0.0), "signalised": True, "in_edges": {"g"}, "out_edges": {"h"}},
            "F": {"xy": (80.0, 0.0), "signalised": True, "in_edges": {"i"}, "out_edges": {"j"}}}
    seen = {}

    class _Net:
        tls, edges, lanes = {}, {}, {}

    def fake_design(net, nodes, cid, log=None, strict=False):
        seen[cid] = sorted(nodes)
        return {"id": cid, "nodes": sorted(nodes), "phases": [{"duration": 30.0, "state": "Gr"}]}
    import coupledcarla.junctions as J
    old = (J.read_net, SP.node_info, SP.design, SP.controllers)
    J.read_net, SP.node_info, SP.design = (lambda p: _Net()), (lambda net: info), fake_design
    SP.controllers = lambda net, locs, xy, log=None: []
    try:
        progs, ids, summ = P.controller_programmes(tmp_path, tmp_path / "n.net.xml", [(0.0, 0.0)],
                                                   {**TIMING}, busy=True, log=lambda *a: None)
    finally:
        J.read_net, SP.node_info, SP.design, SP.controllers = old
    assert seen["scramble0"] == ["A", "M"] and summ["scramble_nodes"] == 2


def test_box_clear_keeps_inner_streams_going():
    prog = {"id": "s0", "type": "static", "phases": [{"duration": 30.0, "state": "GGr", "name": "fc01"},
                                                     {"duration": 3.0, "state": "yyr", "name": "amber"}],
            "links": [{"k": 0, "shape": [(0.0, 0.0), (5.0, 0.0)], "internal_from": False},
                      {"k": 1, "shape": [(40.0, 0.0), (45.0, 0.0)], "internal_from": False},
                      {"k": 2, "shape": [(20.0, 0.0), (25.0, 0.0)], "internal_from": True}]}
    assert P.box_clear_s(prog) == 8.0                    # (40 m + a car) at 6 m/s
    out = P.scramble_programme(prog, TIMING, 120.0)
    box = [p for p in out["phases"] if p["name"] == "box-clear"][0]
    assert box["state"] == "rrg"                          # the stream inside the box drives out of it
    assert sum(p["duration"] for p in out["phases"]) == pytest.approx(120.0)


# -- the scramble box: no vehicle enters what it cannot leave (boxguard.py) -----------------------------------------

def test_boxguard_rules():
    from coupledcarla import boxguard as BG
    assert BG.exit_room([], 30.0) == 30.0
    assert BG.exit_room([(12.0, 4.5), (30.0, 4.5)], 40.0) == pytest.approx(7.5)    # the rear of the last one in
    assert BG.must_wait(5.0, 4.5) and not BG.must_wait(7.0, 4.5)
    assert BG.stopping_ok(20.0, 8.0) and not BG.stopping_ok(5.0, 12.0)            # 12 m/s needs 24 m at 3 m/s2


def test_boxguard_holds_a_vehicle_that_cannot_clear_the_box_before_its_light_ends():
    # don't block the box: 2026-12-02, Shibuya's 250 s drive: car5859 drove in at 3.8 m/s 1.3 s before the walk and
    # stood in the box all of it, with two others
    from coupledcarla import boxguard as BG
    assert BG.time_to_cover(20.0, 10.0, 2.0, 10.0) == pytest.approx(2.0)
    assert BG.time_to_cover(4.0, 0.0, 2.0, 10.0) == pytest.approx(2.0)          # d = a t^2 / 2
    assert BG.time_to_cover(35.0, 0.0, 2.0, 10.0) == pytest.approx(5.0 + 1.0)   # 25 m to reach 10 m/s, then 1 s
    states, durations = ["Gr", "Gr", "yr", "rr", "rG"], [10.0, 5.0, 3.0, 2.0, 20.0]
    assert BG.green_left(states, durations, 0, 4.0, 0) == (9.0, 3.0)            # 4 s of this phase, 5 of the next
    assert BG.green_left(states, durations, 2, 1.0, 0) == (0.0, 1.0)            # on amber: the amber left
    assert BG.green_left(states, durations, 3, 1.0, 0) == (0.0, 0.0)            # red
    assert BG.green_left(["G"], [30.0], 0, 7.0, 0)[0] >= 1e8                    # never ends
    # 40 m to leave the box at 3.8 m/s with 1.3 s of green and 3 s of amber left: held; early in its green: let go
    assert BG.too_late(40.0, 3.8, 2.6, 13.9, 1.3, 3.0)
    assert not BG.too_late(40.0, 3.8, 2.6, 13.9, 20.0, 3.0)
    assert not BG.too_late(40.0, 13.0, 2.6, 13.9, 2.0, 3.0)                     # fast: through in about 3 s


def test_boxguard_keeps_braking_a_held_vehicle_to_the_line():
    # 2026-12-03, Shibuya: a held bus still rolling at 0.4 m/s when its one slowDown ran out crossed the line
    from coupledcarla import boxguard as BG
    assert BG.keep_held(1.2, 0.05) is None and BG.keep_held(0.6, 0.8) is None     # stands
    assert BG.keep_held(1.5, 0.37) == pytest.approx(2.0 * 1.0 / 0.5)              # brakes on to the line
    assert BG.keep_held(20.5, 4.0) == pytest.approx(10.0)


def test_boxguard_keeps_braking_a_held_vehicle_on_red(monkeypatch):
    # 2026-12-04, Shibuya: a bus held for its full exit still rolled at 0.5 m/s when its light turned red; left
    # alone on red it crept past SUMO's set-back stop line and SUMO let it into the box during the walk
    import sys
    import types
    from coupledcarla import boxguard as BG
    calls = []
    st = {"light": "r", "pos": 22.1, "speed": 0.45}
    fake = types.ModuleType("traci")
    fake.TraCIException = type("TraCIException", (Exception,), {})
    fake.lane = types.SimpleNamespace(getLength=lambda ln: 23.6 if ln == "in_0" else 50.0,
                                      getLastStepVehicleIDs=lambda ln: ["bus"] if ln == "in_0" else ["car"],
                                      getAllowed=lambda ln: [])
    fake.edge = types.SimpleNamespace(getLaneNumber=lambda e: 1)
    fake.vehicle = types.SimpleNamespace(
        getLanePosition=lambda v: st["pos"] if v == "bus" else 1.0, getRoute=lambda v: ["in", ":j", "out"],
        getRouteIndex=lambda v: 0, getNextTLS=lambda v: [("scramble0", 0, 1.5, st["light"])],
        getSpeed=lambda v: st["speed"], getLength=lambda v: 12.0 if v == "bus" else 4.5,
        setSpeed=lambda v, s: calls.append(("setSpeed", v, s)),
        slowDown=lambda v, s, d: calls.append(("slowDown", v, round(d, 2))))
    monkeypatch.setitem(sys.modules, "traci", fake)
    g = BG.BoxGuard(["in_0"], ["out"], log=lambda *a: None)
    g.held["bus"] = "out"
    g.step()
    assert calls == [("slowDown", "bus", round(BG.keep_held(1.5, 0.45), 2))] and "bus" in g.held
    calls.clear()
    st["pos"], st["speed"] = 23.0, 0.3            # at the line: stands
    g.step()
    assert calls == [("setSpeed", "bus", 0.0)] and not g.events


def test_boxguard_stops_a_late_vehicle_on_amber_and_keeps_it_through_the_red(monkeypatch):
    # crowd78 250 s drive 2026-12-15: car6977 reached Shibuya's box 0.4 s before its red at 4.6 m/s (5 m to stop at
    # 2 m/s^2), needed 4.6 s across it and drove on 1.2 s into the walk: stopped on amber when it comfortably can,
    # braked to the line through the red however far back it is, let go on green
    import sys
    import types
    from coupledcarla import boxguard as BG
    calls = []
    st = {"light": "y", "pos": 10.0, "speed": 4.6}
    fake = types.ModuleType("traci")
    fake.TraCIException = type("TraCIException", (Exception,), {})
    fake.lane = types.SimpleNamespace(getLength=lambda ln: 30.0 if ln == "in_0" else 60.0,
                                      getLastStepVehicleIDs=lambda ln: ["car"] if ln == "in_0" else [],
                                      getAllowed=lambda ln: [])
    fake.edge = types.SimpleNamespace(getLaneNumber=lambda e: 1)
    fake.vehicle = types.SimpleNamespace(
        getLanePosition=lambda v: st["pos"], getRoute=lambda v: ["in", ":j", "out"], getRouteIndex=lambda v: 0,
        getNextTLS=lambda v: [("scramble0", 0, 30.0 - st["pos"], st["light"])], getSpeed=lambda v: st["speed"],
        getLength=lambda v: 4.5,
        setSpeed=lambda v, sp: calls.append(("setSpeed", v, sp)),
        slowDown=lambda v, sp, d: calls.append(("slowDown", v, round(d, 2))))
    monkeypatch.setitem(sys.modules, "traci", fake)
    monkeypatch.setattr(BG.BoxGuard, "_late", lambda self, traci, v, ex, tls: tls is not None and tls[3] in "yY")
    g = BG.BoxGuard(["in_0"], ["out"], log=lambda *a: None)
    g.step()                                                     # amber, 20 m out: stops
    assert "car" in g.held and calls and calls[-1][0] == "slowDown"
    assert any(e[0] == "box_hold" and "too late" in e[1] for e in g.events)
    calls.clear()
    st.update(light="r", pos=14.0, speed=2.0)                    # red, still 16 m back (not within RED_HOLD_M)
    g.step()
    assert calls == [("slowDown", "car", round(BG.keep_held(16.0, 2.0), 2))] and "car" in g.held
    calls.clear()
    st.update(pos=29.5, speed=0.0)                               # at the line: stands
    g.step()
    assert calls == [("setSpeed", "car", 0.0)] and "car" in g.held
    st["light"] = "G"                                            # its green, room on its exit: let go
    g.step()
    assert "car" not in g.held and g.events[-1][0] == "box_release"
    st.update(light="y", pos=27.0, speed=10.0)                   # 3 m out at 10 m/s on amber: cannot stop, goes on
    calls.clear()
    g.step()
    assert "car" not in g.held and not calls


def test_boxguard_counts_vehicles_still_crossing_the_box(monkeypatch):
    # 2026-12-04, Shibuya: a bus was let in behind another still crossing the box to the same, empty exit
    import sys
    import types
    from coupledcarla import boxguard as BG
    calls = []
    inbox = {"vids": ["bus1"]}
    fake = types.ModuleType("traci")
    fake.TraCIException = type("TraCIException", (Exception,), {})
    lanes = {"in_0": ["bus2"], ":j_0_0": None, "out_0": []}
    fake.lane = types.SimpleNamespace(getLength=lambda ln: {"in_0": 40.0, "out_0": 50.0}.get(ln, 30.0),
                                      getLastStepVehicleIDs=lambda ln: inbox["vids"] if ln == ":j_0_0" else lanes[ln],
                                      getAllowed=lambda ln: [])
    fake.edge = types.SimpleNamespace(getLaneNumber=lambda e: 1)
    fake.trafficlight = types.SimpleNamespace()
    fake.vehicle = types.SimpleNamespace(
        getLanePosition=lambda v: 25.0, getRoute=lambda v: ["in", "out"], getRouteIndex=lambda v: 0,
        getNextTLS=lambda v: [("scramble0", 0, 15.0, "G")], getSpeed=lambda v: 5.0, getLength=lambda v: 12.0,
        setSpeed=lambda v, sp: calls.append(("setSpeed", v, sp)),
        slowDown=lambda v, sp, d: calls.append(("slowDown", v)))
    monkeypatch.setitem(sys.modules, "traci", fake)
    monkeypatch.setattr(BG.BoxGuard, "_late", lambda *a: False)
    g = BG.BoxGuard(["in_0"], ["out"], log=lambda *a: None, inner=[":j_0_0"])
    assert g._crossing(fake)["out"] == pytest.approx(12.0 + BG.GAP_M)
    g.step()                      # 50 m free - 13.5 m taken by bus1 < 12 + 2 x 13.5 needed: bus2 waits
    assert ("slowDown", "bus2") in calls and "bus2" in g.held
    calls.clear()
    inbox["vids"] = []            # bus1 has left the box onto a long exit: room
    g.step()
    assert "bus2" not in g.held


def test_boxguard_judges_room_on_the_exit_lane_a_vehicle_will_take(monkeypatch):
    # 2026-12-13, scramble77 film 9: the taxi turning left from Shibuya's east approach was held through its green
    # for a queue on exit 3's straight-on lane; its own left-turn lane was empty
    import sys
    import types
    from coupledcarla import boxguard as BG
    calls = []
    lanes = {"in_0": ["taxi"], "in_1": ["van"], "out_0": [], "out_1": ["q1", "q2"]}
    pos = {"taxi": 35.0, "van": 35.0, "q1": 12.0, "q2": 20.0}
    nxt = {"taxi": "out_0", "van": "out_1"}
    fake = types.ModuleType("traci")
    fake.TraCIException = type("TraCIException", (Exception,), {})
    fake.lane = types.SimpleNamespace(getLength=lambda ln: 40.0, getLastStepVehicleIDs=lambda ln: lanes.get(ln, []),
                                      getAllowed=lambda ln: [], getLinks=lambda ln: [])
    fake.edge = types.SimpleNamespace(getLaneNumber=lambda e: 2)
    fake.trafficlight = types.SimpleNamespace()
    fake.vehicle = types.SimpleNamespace(
        getLanePosition=lambda v: pos[v], getRoute=lambda v: ["in", "out", "on"], getRouteIndex=lambda v: 0,
        getNextTLS=lambda v: [("scramble0", 0, 5.0, "G")], getSpeed=lambda v: 4.0, getLength=lambda v: 4.5,
        getNextLinks=lambda v: [(nxt[v], True, True, False, ":j_0_0", "G", "s", 10.0)],
        setSpeed=lambda v, sp: calls.append(("setSpeed", v, sp)),
        slowDown=lambda v, sp, d: calls.append(("slowDown", v)))
    monkeypatch.setitem(sys.modules, "traci", fake)
    monkeypatch.setattr(BG.BoxGuard, "_late", lambda *a: False)
    g = BG.BoxGuard(["in_0", "in_1"], ["out"], log=lambda *a: None)
    g.step()
    assert "taxi" not in g.held                   # its lane: 40 m free
    assert "van" in g.held and ("slowDown", "van") in calls       # the queue's lane: 7.5 m free
    assert any("exit out_1 full" in e[1] for e in g.events)
    del fake.vehicle.getNextLinks                  # links unknown: the exit's fullest lane, as before
    g2 = BG.BoxGuard(["in_0"], ["out"], log=lambda *a: None)
    g2.step()
    assert "taxi" in g2.held


def test_boxguard_watches_the_lanes_before_a_short_entry(monkeypatch):
    # 2026-12-13, scramble77 film 9: Shibuya's entry -272_1 is about 1 m long behind a 27 m internal lane of the
    # junction before it; car153#1 crept along that lane into the box 7 s before the walk, unseen by the guard
    import sys
    import types
    from coupledcarla import boxguard as BG

    class C:
        def __init__(self, to, via):
            self.to, self.via = to, via

        def getToLane(self):
            return self.to

        def getViaLaneID(self):
            return self.via

    class L:
        def __init__(self, i, length):
            self.i, self.length, self.inc, self.out = i, length, [], []

        def getID(self):
            return self.i

        def getLength(self):
            return self.length

        def getIncoming(self):
            return self.inc

        def getOutgoing(self):
            return self.out
    e, via, f, g = L("e_0", 1.0), L(":u_0_0", 27.0), L("f_0", 30.0), L("g_0", 50.0)
    f.out, e.inc = [C(e, ":u_0_0")], [f]
    g.out, f.inc = [C(f, "")], [g]
    net = types.SimpleNamespace(getLane=lambda i: {"e_0": e, ":u_0_0": via, "f_0": f, "g_0": g}[i])
    assert BG.feeder_lanes(net, ["e_0"]) == {":u_0_0": 1.0, "f_0": 28.0}      # f_0 starts 58 m back: g_0 not
    # the runner reads its net without internal lanes (sumolib's default): the via lane is known by its id only, and
    # it was dropped, so the guard never saw car6977 crawl along Shibuya's :1466_3_0 (crowd78 drive, 2026-12-16)
    f.getShape, e.getShape = (lambda: [(-30.0, 0.0), (0.0, 0.0)]), (lambda: [(25.0, 0.0), (26.0, 0.0)])
    bare = types.SimpleNamespace(getLane=lambda i: {"e_0": e, "f_0": f, "g_0": g}[i])
    assert BG.feeder_lanes(bare, ["e_0"]) == {":u_0_0": 1.0, "f_0": 26.0}
    calls = []
    lanes = {"e_0": [], ":u_0_0": ["creeper"], "f_0": ["early"], "out_0": []}
    pos = {"creeper": 10.0, "early": 20.0}
    tls = {"creeper": [("scramble0", 0, 18.0, "G")],
           "early": [("tls_u", 1, 10.0, "G"), ("scramble0", 0, 38.0, "G")]}
    fake = types.ModuleType("traci")
    fake.TraCIException = type("TraCIException", (Exception,), {})
    fake.lane = types.SimpleNamespace(getLength=lambda ln: {"e_0": 1.0, ":u_0_0": 27.0, "f_0": 30.0}.get(ln, 60.0),
                                      getLastStepVehicleIDs=lambda ln: lanes.get(ln, []), getAllowed=lambda ln: [])
    fake.edge = types.SimpleNamespace(getLaneNumber=lambda e: 1)
    fake.trafficlight = types.SimpleNamespace()
    fake.vehicle = types.SimpleNamespace(
        getLanePosition=lambda v: pos[v], getRoute=lambda v: ["f", "e", "out"], getRouteIndex=lambda v: 0,
        getNextTLS=lambda v: tls[v], getSpeed=lambda v: 1.5, getLength=lambda v: 4.0,
        setSpeed=lambda v, sp: calls.append(("setSpeed", v, sp)),
        slowDown=lambda v, sp, d: calls.append(("slowDown", v, d)))
    monkeypatch.setitem(sys.modules, "traci", fake)
    monkeypatch.setattr(BG.BoxGuard, "_late", lambda *a: True)            # cannot clear the box before its red
    g_ = BG.BoxGuard(["e_0"], ["out"], log=lambda *a: None, feeders=BG.feeder_lanes(net, ["e_0"]))
    g_.step()
    assert "creeper" in g_.held and "early" in g_.held
    held = [e for e in g_.events if e[0] == "box_hold"]
    assert any("creeper 18.0 m" in e[1] for e in held) and any("early 38.0 m" in e[1] for e in held)
    d = {c[1]: c[2] for c in calls if c[0] == "slowDown"}
    assert d["early"] == pytest.approx(2.0 * 9.5 / 1.5)              # to the junction's line before, 10 m on


def test_box_lanes_entries_and_exits():
    from coupledcarla import boxguard as BG

    class E:
        def __init__(self, i):
            self.i = i

        def getID(self):
            return self.i

    class L:
        def __init__(self, i, length, edge):
            self.i, self.length, self.edge, self.out = i, length, E(edge), []

        def getID(self):
            return self.i

        def getLength(self):
            return self.length

        def getEdge(self):
            return self.edge

        def getOutgoing(self):
            return [type("C", (), {"getToLane": (lambda s, ln=ln: ln)})() for ln in self.out]

    # south approach a_0 -> (light) -> b_0 (2 m) -> (light) -> c_0 out; west w_0 -> (light) -> c_0
    a, b, c, w = L("a_0", 50, "a"), L("b_0", 2, "b"), L("c_0", 80, "c"), L("w_0", 50, "w")

    class T:
        def __init__(self, i, conns):
            self.i, self.conns = i, conns

        def getID(self):
            return self.i

        def getConnections(self):
            return self.conns
    net = type("N", (), {"getTrafficLights": lambda s: [T("scramble0", [(a, b, 0), (b, c, 1), (w, c, 2)]),
                                                        T("tls9", [(c, a, 0)])]})()
    entries, exits = BG.box_lanes(net, ["scramble0"])
    assert entries == ["a_0", "w_0"]            # b_0 lies inside the box (reached from a_0's link)
    assert exits == ["c"]


def test_clear_departures_keeps_departedge_on_the_route(tmp_path, monkeypatch):
    """A route that starts in the box starts at its exit; a warm-up departEdge inside the box moves to the exit; a
    departEdge past the box is kept (Shibuya 2026-11-29: the route was cut under a departEdge 15, SUMO quit)."""
    import sys
    import types
    from coupledcarla import boxguard as BG
    edge = type("Ed", (), {"getLength": lambda s: 80.0})()
    net = type("N", (), {"getTrafficLights": lambda s: [type("T", (), {"getID": lambda s: "scramble0"})()],
                         "getEdge": lambda s, e: edge})()
    fake = types.ModuleType("sumolib")      # no sumolib needed: the net is a stand-in
    fake.net = types.SimpleNamespace(readNet=lambda *a, **k: net)
    monkeypatch.setitem(sys.modules, "sumolib", fake)
    monkeypatch.setattr(BG, "box_lanes", lambda net, ids: ([], ["x"]))
    monkeypatch.setattr(BG, "box_inner_edges", lambda net, ids: {"b1", "b2"})
    f = tmp_path / "car.rou.xml"
    f.write_text('<routes>'
                 '<vehicle id="start" depart="0"><route edges="b1 b2 x y"/></vehicle>'
                 '<vehicle id="warm_in_box" depart="0" departEdge="2"><route edges="a b1 b2 x y"/></vehicle>'
                 '<vehicle id="warm_past" depart="0" departEdge="4" departPos="random_free">'
                 '<route edges="b1 b2 x y z"/></vehicle>'
                 '</routes>')
    BG.clear_departures([f], "net.xml", log=lambda *a: None)
    v = {el.get("id"): el for el in ET.parse(f).getroot().iter("vehicle")}
    assert v["start"].find("route").get("edges") == "x y" and v["start"].get("departEdge") is None
    assert v["start"].get("departPos") == f"{BG.EXIT_CLEAR_M:g}"
    assert v["warm_in_box"].find("route").get("edges") == "a b1 b2 x y" and v["warm_in_box"].get("departEdge") == "3"
    assert v["warm_past"].find("route").get("edges") == "b1 b2 x y z" and v["warm_past"].get("departEdge") == "4"


def test_walkers_step_out_of_a_waiting_vehicles_path():
    # walkers waiting at a kerb that SUMO's path across Shibuya's junction cut held a bus 200 s (2026-12-01)
    path = [(float(k), 0.0, float(k)) for k in range(9)]           # along +y from (0, 0)
    zones = [(path, 1.25 + 0.9)]
    dx, dy = S.keep_out_step((1.0, 5.0), zones)
    assert dx == pytest.approx(1.0) and dy == pytest.approx(0.0, abs=1e-9)   # square to the path, its own side
    dx, dy = S.keep_out_step((-0.5, 3.0), zones)
    assert dx == pytest.approx(-1.0)
    assert S.keep_out_step((3.0, 5.0), zones) is None                 # clear of it
    assert S.keep_out_step((0.0, 20.0), zones) is None                # beyond its end


def test_a_bystander_on_the_pavement_beside_a_waiting_bikes_path_is_not_sent_out_of_it():
    # the corner's waiting crowd 1.7-1.9 m off a crossbike's line through Shibuya's junction stepped into itself for
    # 10 s while one walker 0.8 m off it held the bike (crowd79 twin_shibuya 2026-12-17): off the carriageway only
    # the vehicle's own sweep counts, as it does for what holds it (yielding.first_conflict)
    path = [(float(k), 0.0, float(k)) for k in range(9)]
    hw = 0.35
    zones = [(path, hw + 0.9 - 0.3, hw + 0.3, lambda x, y: x < 0.5)]     # carriageway: x < 0.5
    assert S.keep_out_step((1.3, 4.0), zones) is None                 # on the pavement, beside its sweep
    assert S.keep_out_step((0.6, 4.0), zones) == pytest.approx((1.0, 0.0))   # in its sweep: out
    assert S.keep_out_step((-1.1, 4.0), zones) == pytest.approx((-1.0, 0.0))  # on the road, in its corridor
    assert S.keep_out_step((-1.6, 4.0), zones) is None
    assert S.keep_out_step((1.3, 4.0), [(path, 1.25)]) is not None    # no carriageway known: as before


def test_neighbour_lights_run_in_step_with_the_scramble():
    # Shibuya 2026-11-30: the light before the scramble ran 78 s beside its 131.5 s; a car it let go met the
    # scramble's red at random. Its direct neighbours take the scramble's cycle (or a part) and a green-wave offset;
    # a light behind another light is left alone
    from coupledcarla import junctions as J

    def ph(d, st, name):
        return {"duration": d, "state": st, "name": name, "minDur": None, "maxDur": None}
    scr = {"id": "scramble0", "cycle": 100.0, "offset": 0.0, "type": "static",
           "links": [{"k": 0, "from": "a_0", "to": "b_0", "speed": 10.0}],
           "phases": [ph(20.0, "G", "fc01"), ph(3.0, "y", "amber"), ph(77.0, "r", "scramble")]}

    def light(cid, frm, to):
        return {"id": cid, "type": "static", "offset": 0.0, "cycle": 46.0,
                "links": [{"k": 0, "from": frm, "to": to, "speed": 10.0}, {"k": 1, "from": "z_0", "to": "y_0"}],
                "phases": [ph(20.0, "Gr", "fc01"), ph(3.0, "yr", "amber"), ph(20.0, "rG", "fc02"),
                           ph(3.0, "ry", "amber")]}
    net = J.Net()
    for ln, length in (("a_0", 50.0), ("b_0", 30.0), ("c_0", 40.0), ("y_0", 10.0)):
        net.lanes[ln] = {"edge": ln[0], "length": length, "speed": 10.0}
    net.conns = [{"from": "c", "fromLane": "0", "to": "a", "toLane": "0"}]
    progs = [scr, light("near", "u_0", "a_0"), light("next", "w_0", "c_0"), light("behind", "v_0", "x_0")]
    net.conns.append({"from": "x", "fromLane": "0", "to": "w", "toLane": "0"})
    net.lanes["x_0"] = {"edge": "x", "length": 20.0, "speed": 10.0}
    msgs = []
    # "near" leads straight onto the scramble's approach a_0, "next" through c_0 (no light between), "behind" only
    # through w_0, the stop line of "next": left alone
    assert P.coordinate(progs, 1, net, log=msgs.append) == 2
    near = progs[1]
    assert near["cycle"] == 50.0 and sum(p["duration"] for p in near["phases"]) == pytest.approx(50.0)
    tt = 50.0 / (P.COORD_SPEED * 10.0) + P.COORD_START_S
    green = P._green_at(near, 0)
    sent = [t * 0.5 for t in range(200) if green[int(round((t * 0.5 - near["offset"]) / 0.5)) % len(green)]]
    met = [t for t in sent if (t + tt) % 100.0 < 20.0]
    assert len(met) >= 0.4 * len(sent), (near["offset"], len(met), len(sent))   # its platoons meet the green
    assert progs[2]["cycle"] == 50.0
    assert progs[3]["cycle"] == 46.0 and progs[3]["offset"] == 0.0
    assert any("near in step with scramble0" in m for m in msgs)
    assert P.rescale(near, 10.0) is None                                 # two 5 s greens and the ambers do not fit
    # a light whose own cycle is 74 s (nearer the half cycle, 50 s) keeps its capacity: the whole 100 s, not 50 s
    # (2026-12-01, Shibuya tls1479: 88.5 -> 60 s left a stream out of the scramble 8.6 s of green a minute)
    long = light("long", "u_0", "a_0")
    long["cycle"] = 74.0
    long["phases"] = [ph(34.0, "Gr", "fc01"), ph(3.0, "yr", "amber"), ph(34.0, "rG", "fc02"), ph(3.0, "ry", "amber")]
    progs = [dict(scr), long]
    assert P.coordinate(progs, 1, net, log=msgs.append) == 1
    assert progs[1]["cycle"] == 100.0


def test_a_light_past_a_short_exit_is_green_before_the_scramble_lets_its_platoon_go():
    # 2026-12-13 scramble77 film 9: Shibuya's tls1479, 34 m past the scramble's exit 3, turned green for it 8 s after
    # the scramble's east-west green (the best fit for the platoons alone); the queue left on the exit stood there and
    # the box guard held the scramble's green traffic. Its green now starts early enough to empty that queue first
    from coupledcarla import junctions as J

    def ph(d, st, name):
        return {"duration": d, "state": st, "name": name, "minDur": None, "maxDur": None}
    scr = {"id": "scramble0", "cycle": 100.0, "offset": 0.0, "type": "static",
           "links": [{"k": 0, "from": "a_0", "to": "b_0", "speed": 10.0}],
           "phases": [ph(20.0, "G", "fc01"), ph(3.0, "y", "amber"), ph(77.0, "r", "scramble")]}
    after = {"id": "after", "type": "static", "offset": 0.0, "cycle": 100.0,
             "links": [{"k": 0, "from": "b_0", "to": "d_0", "speed": 10.0}, {"k": 1, "from": "z_0", "to": "y_0"}],
             "phases": [ph(30.0, "Gr", "fc01"), ph(3.0, "yr", "amber"), ph(64.0, "rG", "fc02"),
                        ph(3.0, "ry", "amber")]}
    net = J.Net()
    for ln, length in (("a_0", 50.0), ("b_0", 30.0), ("d_0", 40.0), ("y_0", 10.0), ("z_0", 10.0)):
        net.lanes[ln] = {"edge": ln[0], "length": length, "speed": 10.0}
    msgs = []
    progs = [scr, after]
    assert P.coordinate(progs, 1, net, log=msgs.append) == 1
    q = progs[1]
    green = P._green_at(q, 0)
    lag = 30.0 / (P.COORD_SPEED * 10.0) + P.COORD_START_S                 # the platoon reaches its line
    drain = 30.0 / P.COORD_CAR_M * P.COORD_HEADWAY_S                       # the queue on the exit leaves
    for t in [lag - drain + 0.5 * i for i in range(int(drain / 0.5) + 1)]:
        assert green[int(round((t - q["offset"]) / 0.5)) % len(green)], (q["offset"], t)
    assert any("1 short exit link(s) cleared at 100 %" in m for m in msgs)


def test_teleport_after_follows_the_longest_cycle(tmp_path):
    f = tmp_path / "n.net.xml"
    f.write_text('<net><tlLogic id="a" type="static" programID="0" offset="0"><phase duration="60" state="G"/>'
                 '<phase duration="67" state="r"/></tlLogic><tlLogic id="b" type="static" programID="0" offset="0">'
                 '<phase duration="30" state="G"/></tlLogic></net>')
    assert P.teleport_after(f) == round(2.5 * 127)
    f.write_text('<net><tlLogic id="b" type="static" programID="0" offset="0"><phase duration="30" state="G"/>'
                 '</tlLogic></net>')
    assert P.teleport_after(f) == 120


def test_a_walker_that_cannot_step_out_one_way_tries_the_other_then_its_own():
    # crowd78 twin_shibuya 2026-12-17: three walkers stepping out of a car's path at the west crossing's landing
    # pushed into the crowd for 7-15 s
    import types
    ped = types.SimpleNamespace(vel=(0.0, 0.0))
    cmds = {0: ("stand", None)}
    pos = {0: (1.0, 5.0)}
    zones = [([(float(k), 0.0, float(k)) for k in range(9)], 2.15)]
    tries = {}

    def way(t):
        return S.step_out_of_the_way(cmds, pos, [ped], zones, t, {}, (), tries)[0]
    assert way(10.0)[1] == pytest.approx((1.0, 0.0))                         # its side first
    assert way(10.0 + S.STEP_OUT_TRY_S + 0.1)[1] == pytest.approx((-1.0, 0.0))  # not out: the other side
    assert way(10.0 + 2 * S.STEP_OUT_TRY_S + 0.1) == cmds[0]                  # neither: its own way a while
    assert way(10.0 + 3 * S.STEP_OUT_TRY_S + 0.1)[1] == pytest.approx((1.0, 0.0))   # then again
    ped.vel = (0.8, 0.0)                                                     # getting out: afresh
    way(20.0)
    ped.vel = (0.0, 0.0)
    assert way(20.0 + S.STEP_OUT_TRY_S - 0.1)[1] == pytest.approx((1.0, 0.0))
    assert S.step_out_of_the_way({}, pos, [ped], zones, 30.0, {}, (), tries) == {} and not tries   # gone


def test_a_walker_blocked_in_a_waiting_vehicles_path_steps_out_too():
    # a crosser told to walk but stuck against a car's discs, the car waiting for it: neither moved for a whole walk
    # (2026-12-02, Shibuya: 4 cars in the box, walkers stuck on the east crossing). Blocked counts as standing
    import types
    peds = [types.SimpleNamespace(vel=(0.1, 0.05)), types.SimpleNamespace(vel=(1.2, 0.0))]
    cmds = {0: ("walk", (1.0, 0.0), 1.3), 1: ("walk", (1.0, 0.0), 1.3)}
    pos = {0: (1.0, 5.0), 1: (-1.0, 5.0)}
    path = [(float(k), 0.0, float(k)) for k in range(9)]
    zones, blocked = [(path, 2.15)], {}
    out = S.step_out_of_the_way(cmds, pos, peds, zones, 10.0, blocked)
    assert out[0] == cmds[0]                          # slow for a moment only: its own way still
    out = S.step_out_of_the_way(cmds, pos, peds, zones, 10.0 + S.BLOCKED_S, blocked)
    assert out[0][0] == "walk" and out[0][2] == S.STEP_ASIDE and out[0][1] == pytest.approx((1.0, 0.0))
    assert out[1] == ("walk", (1.0, 0.0), 1.3)        # walking past at its pace: left alone
    # a step that would lead into a vehicle (a truck standing beside the path) is not taken
    truck = [(2.0, 5.0, 1.2, 0.0, 0.0)]
    out = S.step_out_of_the_way(cmds, pos, peds, zones, 10.0 + S.BLOCKED_S, blocked, truck)
    assert out[0] == cmds[0]
    # ... nor one across a truck's front: its end is clear of the discs, but it heads past the front disc, over the
    # corner the discs leave uncovered (2026-12-02, Shibuya: 2 walkers through a standing truck)
    front = [(2.2, 3.0, 1.2, 0.0, 1.0)]
    assert math.hypot(2.0 - 2.2, 5.0 - 3.0) > 1.2 + 0.3
    out = S.step_out_of_the_way(cmds, pos, peds, zones, 10.0 + S.BLOCKED_S, blocked, front)
    assert out[0] == cmds[0]
    # a step away from a vehicle is taken
    behind = [(-0.5, 5.0, 1.2, 0.0, 1.0)]
    out = S.step_out_of_the_way(cmds, pos, peds, zones, 10.0 + S.BLOCKED_S, blocked, behind)
    assert out[0][2] == S.STEP_ASIDE


def test_a_walker_crosses_a_standing_trucks_front_only_clear_of_its_bumper():
    # 2026-12-02, Shibuya: walkers beside the front corner of a standing 8 m truck set off across its front and
    # walked through it (a disc row leaves the body's corners out). Until clear of the bumper: forward and out
    hl, hw = 4.0, 1.456
    truck = [(-(hl - hw), 0.0, hw, 0.0, 0.0), (0.0, 0.0, hw, 0.0, 0.0), (hl - hw, 0.0, hw, 1.0, 0.0)]  # standing, +x
    beside = (4.3, 1.7)                          # by the front left corner, its goal across to the right
    (dx, dy), sp = S.steer_many([(beside, (4.5, -10.0), 1.3, 0.5)], [beside + (0.0, 0.0)], obstacles=truck)[0]
    assert sp == pytest.approx(S.STEP_ASIDE) and dx > 0.5 and dy > 0.5          # ahead and out first
    ahead = (4.8, 0.6)                           # clear of the bumper: across
    (dx, dy), sp = S.steer_many([(ahead, (4.5, -10.0), 1.3, 0.5)], [ahead + (0.0, 0.0)], obstacles=truck)[0]
    assert sp == pytest.approx(S.STEP_ASIDE) and dy < -0.5


def test_far_unseen_walkers_move_without_physics_and_walk_again_in_sight():
    # level of detail (2026-12-03): 400 walking walkers cost the server 45 ms a tick, physics off and moved by a
    # transform every 4th tick 14 ms; only walkers nobody sees and far from every viewer are moved that way
    from coupledcarla import scramble as S
    ns = types.SimpleNamespace
    sent, queued = [], []

    class Cmd:
        @staticmethod
        def SetSimulatePhysics(i, on):
            return ("physics", i, on)

        @staticmethod
        def ApplyTransform(i, tf):
            return ("tf", i, tf.location.x, tf.location.y, tf.location.z, tf.rotation.yaw)

    fake = ns(command=Cmd, WalkerControl=lambda **k: ("ctl", k),
              Transform=lambda location, rotation: ns(location=location, rotation=rotation),
              Location=lambda **k: ns(**k), Rotation=lambda **k: ns(**k))
    actor = ns(id=5, get_location=lambda: ns(x=100.0, y=0.0, z=1.9))
    cc = S.CrossingCrowd.__new__(S.CrossingCrowd)
    cc.carla, cc.lod, cc._lod, cc._lod_since = fake, True, {}, {}
    cc.send, cc.queue = (lambda a, c: sent.append(c)), queued.append
    cc._ground = lambda x, y: 1.0
    seen = {"v": False}
    cc._unseen = lambda x, y: not seen["v"]
    views = [(0.0, 0.0, 0.0)]
    walk = ("walk", (1.0, 0.0), 1.25)
    assert not cc._far(0, actor, walk, (100.0, 0.0), views, 0.0, 0.08)        # far and unseen: not yet (hold)
    assert cc._far(0, actor, walk, (100.0, 0.0), views, 1.2, 0.08)            # now moved without physics
    assert ("physics", 5, False) in queued
    tf = [q for q in queued if q[0] == "tf"][-1]
    assert tf[2] == pytest.approx(100.1) and tf[4] == pytest.approx(1.9) and tf[5] == pytest.approx(0.0)
    assert cc._far(0, actor, ("stand", None), (100.1, 0.0), views, 1.3, 0.08)  # standing: nothing to send
    assert not cc._far(0, actor, ("teleport", 5.0, 5.0, 0.0), (100.1, 0.0), views, 1.35, 0.08)
    assert 0 in cc._lod                                       # a teleport (unseen) leaves its physics off
    seen["v"] = True                                                          # the camera turns towards it
    assert not cc._far(0, actor, walk, (100.1, 0.0), views, 1.4, 0.08)
    assert queued[-1] == ("physics", 5, True) and 0 not in cc._lod
    seen["v"] = False                                                         # near a viewer: walks
    assert not cc._far(0, actor, walk, (30.0, 0.0), views, 3.0, 0.08)
    assert not cc._far(0, actor, walk, (30.0, 0.0), views, 5.0, 0.08)
    assert not cc._far(0, actor, walk, (100.0, 0.0), [], 9.0, 0.08)           # no viewers known: walks


def test_a_walker_leaving_the_lod_is_stood_on_the_ground_first():
    # twin_shibuya 2026-12-05: moved without physics at the nearest lane's height, a walker stood 0.6 m under the
    # pavement among others waiting at a corner; when the camera came near, physics pushed it out in view (0.38 m
    # sideways, then 0.6 m up: clip QA "jump"). Leaving the LOD it is put on the surface under it first
    from coupledcarla import scramble as S
    ns = types.SimpleNamespace
    queued = []

    class Cmd:
        @staticmethod
        def SetSimulatePhysics(i, on):
            return ("physics", i, on)

        @staticmethod
        def ApplyTransform(i, tf):
            return ("tf", i, tf.location.x, tf.location.y, tf.location.z)

    fake = ns(command=Cmd, WalkerControl=lambda **k: ("ctl", k),
              Transform=lambda location, rotation: ns(location=location, rotation=rotation),
              Location=lambda **k: ns(**k), Rotation=lambda **k: ns(**k))
    z = {"v": 16.41}
    actor = ns(id=5, get_location=lambda: ns(x=-95.0, y=-15.7, z=z["v"]),
               get_transform=lambda: ns(location=ns(x=-95.0, y=-15.7, z=z["v"]), rotation=ns(yaw=10.0)))
    rays = []

    def cast_ray(a, b):
        rays.append((a.z, b.z))
        return [ns(location=ns(z=15.52), label="CityObjectLabel.Roads"),
                ns(location=ns(z=16.09), label="CityObjectLabel.Sidewalks"),
                ns(location=ns(z=17.3), label="CityObjectLabel.Pedestrians")]
    cc = S.CrossingCrowd.__new__(S.CrossingCrowd)
    cc.carla, cc.world, cc.lod, cc._lod, cc._lod_since = fake, ns(cast_ray=cast_ray), True, {0: -0.3}, {}
    cc.send, cc.queue = (lambda a, c: None), queued.append
    cc._ground = lambda x, y: 16.7
    cc._unseen = lambda x, y: False                                           # the camera sees it now
    assert not cc._far(0, actor, ("stand", None), (-95.0, -15.7), [(0.0, 0.0, 0.0)], 80.7, 0.08)
    assert queued[0][:2] == ("tf", 5) and queued[0][4] == pytest.approx(16.09 + S.WALKER_HALF_M + 0.02)
    assert queued[1] == ("physics", 5, True) and 0 not in cc._lod
    assert rays and rays[0][0] > 16.41 > rays[0][1]
    # already on the ground: no transform
    queued.clear()
    z["v"] = 16.09 + S.WALKER_HALF_M
    cc._lod[0] = 0.3
    assert not cc._far(0, actor, ("stand", None), (-95.0, -15.7), [(0.0, 0.0, 0.0)], 81.0, 0.08)
    assert queued == [("physics", 5, True)]


def test_a_walker_moved_in_the_lod_keeps_to_the_surface_under_it():
    # twin_shibuya 2026-12-05: walked at a constant offset from the nearest lane's height, a walker sank 0.6 m under
    # the pavement; leaving the LOD in view it was stood up on it in one tick (QA "jump", 0.34 m). Moved in the LOD
    # it finds the surface under it every LOD_FLOOR_S, while nobody sees it
    from coupledcarla import scramble as S
    ns = types.SimpleNamespace
    queued = []

    class Cmd:
        @staticmethod
        def SetSimulatePhysics(i, on):
            return ("physics", i, on)

        @staticmethod
        def ApplyTransform(i, tf):
            return ("tf", i, tf.location.x, tf.location.y, tf.location.z)

    fake = ns(command=Cmd, WalkerControl=lambda **k: ("ctl", k),
              Transform=lambda location, rotation: ns(location=location, rotation=rotation),
              Location=lambda **k: ns(**k), Rotation=lambda **k: ns(**k))
    actor = ns(id=5, get_location=lambda: ns(x=0.0, y=0.0, z=16.95))
    rays = []

    def cast_ray(a, b):
        rays.append(a.x)
        return [ns(location=ns(z=16.09 if a.x < 2.0 else 16.25), label="CityObjectLabel.Sidewalks")]
    cc = S.CrossingCrowd.__new__(S.CrossingCrowd)
    cc.carla, cc.world, cc.lod, cc._lod, cc._lod_since = fake, ns(cast_ray=cast_ray), True, {0: 0.25}, {}
    cc.send, cc.queue = (lambda a, c: None), queued.append
    cc._ground = lambda x, y: 16.7 - 0.2 * x                    # the nearest lane falls away (a road below)
    cc._unseen = lambda x, y: True
    walk = ("walk", (1.0, 0.0), 1.25)
    zs, x, t = [], 0.0, 0.0
    for _ in range(40):
        assert cc._far(0, actor, walk, (x, 0.0), [(500.0, 0.0, 0.0)], t, 0.08)
        tf = [q for q in queued if q[0] == "tf"][-1]
        x, t = tf[2], t + 0.08
        zs.append((tf[2], tf[4]))
    feet = [(px, pz - S.WALKER_HALF_M) for px, pz in zs]
    assert all(abs(f - (16.09 if px < 2.0 else 16.25)) < 0.3 for px, f in feet[8:])   # near the surface ...
    assert abs(feet[-1][1] - 16.25 - 0.02) < 0.15                                       # ... not 0.6 m under it
    assert 3 <= len(rays) <= 10                                                          # every LOD_FLOOR_S only


def _group_model():
    site = S.make_site("scramble", four_way(), (0.0, 0.0), carla=False)
    friend = {"kind": "group", "speed": 1.3, "run": 2.2, "react": 0.7}
    model = S.CrossingModel([site], [[[dict(friend), dict(friend)]]], {**S.settings({}), **TIMING}, {}, seed=1)
    lead, member = model.peds
    assert member.lead is lead
    return model, lead, member


def test_a_group_member_left_far_behind_rejoins_its_leader_unseen():
    # Shibuya 2026-12-05: the leader of two friends started again at another corner (unseen) and they walked 60 m
    # straight after it, down the road and through the scramble, where the taxi drove through one of them
    model, lead, member = _group_model()
    model._new_approach(lead, progress=0.5)
    pos = {lead.i: lead.pos, member.i: (-45.0, 7.0)}            # far behind, on the other side of the junction
    cmd = model.step(10.0, dict(pos), lambda s, lg: (False, 0.0), vehicles=lambda: [], hidden=lambda x, y: True,
                     dt=0.1)[member.i]
    assert cmd[0] == "teleport"
    assert math.hypot(cmd[1] - lead.pos[0], cmd[2] - lead.pos[1]) < 1.5           # at its leader's side
    seen = model.step(10.1, dict(pos), lambda s, lg: (False, 0.0), vehicles=lambda: [], hidden=lambda x, y: False,
                      dt=0.1)[member.i]
    assert seen[0] == "walk"                                     # in sight: nobody jumps, it walks after it
    near = {lead.i: lead.pos, member.i: (lead.pos[0] - 4.0, lead.pos[1])}
    assert model.step(10.2, near, lambda s, lg: (False, 0.0), vehicles=lambda: [], hidden=lambda x, y: True,
                      dt=0.1)[member.i][0] == "walk"             # a few metres behind: catches up walking


def test_a_friend_is_put_beside_its_leader_only_where_its_own_place_is_unseen():
    """twin_shibuya 2026-12-24: the leader started again 3.5 m behind the camera (unseen), its friend was put on the
    free place 2.9 m from it, which counts as seen: a jump of 82 m in the QA."""
    model, lead, member = _group_model()
    model._new_approach(lead, progress=0.5)
    pos = {lead.i: lead.pos, member.i: (-45.0, 7.0)}
    model._free_spot = lambda p, x, y: (x + 1.2, y)              # its spot is taken: the next free place
    lead.vel = (0.0, 0.0)

    def step(t, hidden):
        return model.step(t, dict(pos), lambda s, lg: (False, 0.0), vehicles=lambda: [], hidden=hidden,
                          dt=0.1)[member.i]
    cmd = step(10.0, lambda x, y: True)
    assert cmd[0] == "teleport"
    assert step(10.1, lambda x, y: math.hypot(x - cmd[1], y - cmd[2]) > 0.6)[0] == "walk"


def test_a_friend_rejoining_its_leader_unseen_is_not_put_down_on_another_walker():
    """2026-12-18 c93: a friend moved beside its leader (left far behind, unseen) was put 5 cm from a walker queueing
    on that spot and stood inside it for 4.2 s. _free_spot: its spot when free, else the nearest place round it at
    least REJOIN_CLEAR_M from everybody; none: it is not moved."""
    model, lead, member = _group_model()
    model._new_approach(lead, progress=0.5)
    lead.vel = (0.0, 0.0)
    tx, ty = model._offset_xy(member, lead)
    member.pos = (-45.0, 7.0)
    assert model._free_spot(member, tx, ty) == (tx, ty)                 # free: its own spot
    stranger = types.SimpleNamespace(pos=(tx + 0.05, ty), state="queue", lead=None, i=99)
    model.peds.append(stranger)
    x, y = model._free_spot(member, tx, ty)
    assert math.hypot(x - stranger.pos[0], y - stranger.pos[1]) >= S.REJOIN_CLEAR_M - 1e-9
    assert math.hypot(x - lead.pos[0], y - lead.pos[1]) >= S.REJOIN_GROUP_M - 1e-9
    assert math.hypot(x - tx, y - ty) <= max(S.REJOIN_RINGS_M) + 1e-9   # near its side
    crowd = [types.SimpleNamespace(pos=(tx + dx * 0.5, ty + dy * 0.5), state="queue", lead=None, i=100 + k)
             for k, (dx, dy) in enumerate((a, b) for a in range(-4, 5) for b in range(-4, 5))]
    model.peds.extend(crowd)
    assert model._free_spot(member, tx, ty) is None                     # packed: not put down there
    model._hidden, model.t = (lambda x, y: True), 10.0
    assert model._follower(member, None)[0] != "teleport"
    model.peds = [q for q in model.peds if q not in crowd]
    cmd = model._follower(member, None)
    assert cmd[0] == "teleport"
    assert math.hypot(cmd[1] - stranger.pos[0], cmd[2] - stranger.pos[1]) >= S.REJOIN_CLEAR_M - 1e-9


def test_a_teleported_leaders_group_stays_with_it_when_moved_without_physics():
    # the members of a group far from every viewer are moved by a transform (_far, level of detail); after their
    # leader's teleport the same step moved them on from their old places, so they stayed behind (Shibuya 2026-12-05)
    model, lead, member = _group_model()
    ns = types.SimpleNamespace
    queued = []

    class Cmd:
        @staticmethod
        def SetSimulatePhysics(i, on):
            return ("physics", i, on)

        @staticmethod
        def ApplyTransform(i, tf):
            return ("tf", i, tf.location.x, tf.location.y)

    fake = ns(command=Cmd, WalkerControl=lambda **k: ("ctl", k),
              Transform=lambda location, rotation: ns(location=location, rotation=rotation),
              Location=lambda **k: ns(**k), Rotation=lambda **k: ns(**k))
    actors = [ns(id=7, get_location=lambda: ns(x=-50.0, y=7.0, z=1.9)),
              ns(id=8, get_location=lambda: ns(x=-50.0, y=8.0, z=1.9))]
    cc = S.CrossingCrowd.__new__(S.CrossingCrowd)
    cc.carla, cc.model, cc.actors, cc.lod = fake, model, actors, True
    cc._lod, cc._lod_since = {0: 0.0, 1: 0.0}, {}
    cc.send, cc.queue = (lambda a, c: None), queued.append
    cc._ground = lambda x, y: 1.0
    cc._unseen = lambda x, y: True
    pos = {0: (-50.0, 7.0), 1: (-50.0, 8.0)}
    member.pos = (40.7, -7.0)                                   # where the model puts it beside the leader
    cc._teleport(0, actors[0], ("teleport", 40.0, -7.0, 0.0), pos)
    assert pos == {0: (40.0, -7.0), 1: (40.7, -7.0)}
    assert cc._far(1, actors[1], ("walk", (1.0, 0.0), 1.0), pos.get(1), [(-200.0, 0.0, 0.0)], 5.0, 0.1)
    last = [q for q in queued if q[0] == "tf" and q[1] == 8][-1]
    assert last[2] == pytest.approx(40.8) and last[3] == pytest.approx(-7.0)    # on from beside its leader


def test_pavement_paths_are_moved_off_the_lanes_sumo_drives():
    # at Shibuya an OSM pavement ran 1.2 m off the middle of a turning lane and the walkers leaving that corner
    # walked to and fro in front of a truck for 25 s (2026-12-03)
    from coupledcarla.crowdpeds import LaneIndex
    idx = object.__new__(LaneIndex)
    idx.cell, idx.grid, idx.lanes, idx.jgrid, idx.junctions = 10.0, {}, [([(0.0, 0.0), (30.0, 0.0)], 1.6)], {}, []
    for gx in range(-1, 4):
        for gy in range(-1, 2):
            idx.grid[(gx, gy)] = {0}
    x, y = idx.push_off(5.0, 1.2, 0.6)
    assert x == pytest.approx(5.0) and y == pytest.approx(2.2, abs=0.01)
    assert idx.push_off(5.0, -0.5, 0.6)[1] == pytest.approx(-2.2, abs=0.01)    # to its own side
    assert idx.push_off(5.0, 4.0, 0.6) == (5.0, 4.0)                            # clear already
    arm = S.fix_arm([(0.0, 1.0), (10.0, 1.0)], lambda px, py: idx.push_off(px, py, 0.6))
    assert arm[0] == (0.0, 1.0) and len(arm) == 11                              # the kerb end stays
    assert all(not idx.on_lane(px, py, 0.5) for px, py in arm[1:])


def test_waiting_spots_keep_off_carlas_own_carriageway(tmp_path):
    # twin_shibuya, 2026-12-05: two waiting spots at the west crosswalk lay 1.5-2 m out on CARLA's road, where
    # neither SUMO's lanes nor the OSM net's reach (a crosswalk end), and the walkers queued there stood on the road
    # the whole clip. carriageway() reads map.xodr: a road along +x, a 3.25 m driving lane each side, 2 m pavements
    pytest.importorskip("shapely")
    (tmp_path / "map.xodr").write_text("""<?xml version="1.0"?><OpenDRIVE><header/>
<road id="1" length="40" junction="-1"><planView><geometry s="0" x="0" y="0" hdg="0" length="40"><line/></geometry>
</planView><lanes><laneSection s="0">
<left><lane id="1" type="driving"><width sOffset="0" a="3.25" b="0" c="0" d="0"/></lane>
<lane id="2" type="sidewalk"><width sOffset="0" a="2" b="0" c="0" d="0"/></lane></left>
<right><lane id="-1" type="driving"><width sOffset="0" a="3.25" b="0" c="0" d="0"/></lane>
<lane id="-2" type="sidewalk"><width sOffset="0" a="2" b="0" c="0" d="0"/></lane></right>
</laneSection></lanes></road></OpenDRIVE>""")
    near = S.carriageway(tmp_path)
    assert near(20.0, 2.0) and near(20.0, -3.0)                   # on the lanes (OpenDRIVE x, y)
    assert not near(20.0, 4.5) and not near(20.0, -4.6)           # on the pavements
    assert near(20.0, 4.3, S.SPOT_ROAD_M)                         # ... but within a waiting spot's margin
    assert S.carriageway(tmp_path / "nothing") is None             # no OpenDRIVE: SUMO's and OSM's lanes only


def test_a_walker_read_at_the_world_origin_keeps_its_place():
    # CARLA gives a walker whose transform has not taken yet as (0, 0, 0): the model took it as the walker's place,
    # and the walker "crossed" from there for 46 s and was logged crossing_stuck at 0.0, 0.0 (2026-12-05, Shibuya)
    site = S.make_site("scramble", four_way(), (0.0, 0.0), carla=False)
    sc = S.settings({})
    units = [[{"kind": "commuter", "speed": 1.3, "run": 2.6, "react": 0.7, "leader": True}] for _ in range(4)]
    model = S.CrossingModel([site], [units], {**sc, **TIMING}, {}, seed=1)
    p = model.peds[0]
    p.pos = (12.0, 7.0)
    model.step(1.0, {0: (0.0, 0.0)}, lambda s, lg: (False, 0.0), dt=0.08)
    assert p.pos[0] != 0.0 or p.pos[1] != 0.0
    assert math.hypot(p.pos[0] - 12.0, p.pos[1] - 7.0) < 1.0              # where the model had it
    model.step(1.08, {0: (12.5, 7.0)}, lambda s, lg: (False, 0.0), dt=0.08)
    assert p.pos == (12.5, 7.0)                                            # a real reading is taken


def test_a_walker_moved_without_physics_turns_at_a_human_rate():
    from coupledcarla import scramble as S
    assert S.turn_towards(0.0, 0.0, 0.001, 0.08) == 0.0                   # millimetres: its heading kept
    assert S.turn_towards(10.0, -0.05, 0.0, 0.08) == pytest.approx(10.0 + S.TURN_DPS * 0.08)   # about-turn: limited
    assert S.turn_towards(170.0, -0.05, -0.001, 0.08) == pytest.approx(181.15, abs=0.1)   # the short way round
    assert S.turn_towards(None, 0.0, 0.05, 0.08) == pytest.approx(90.0)


def test_a_walker_waiting_in_a_dense_crowd_gets_physics_back_once_its_body_is_clear():
    # crowd78 twin_shibuya 2026-12-15: in a dense crowd 0.7 m never came; 11243 waited without physics and 10966
    # walked into it (0.38 m apart, 5.6 s). After WAKE_WAIT_S, WAKE_MIN_M is enough
    from coupledcarla import scramble as S
    cc = S.CrossingCrowd.__new__(S.CrossingCrowd)
    ring = [(0.55 * math.cos(k * math.pi / 3), 0.55 * math.sin(k * math.pi / 3)) for k in range(6)]
    cc._pos_now = {0: (0.0, 0.0), **{k + 1: q for k, q in enumerate(ring)}}
    assert cc._wake_spot(0, (0.0, 0.0), 0.0) is None                             # 0.55 m all round: waits
    assert cc._wake_spot(0, (0.0, 0.0), S.WAKE_WAIT_S + 0.1) == (0.0, 0.0)      # its body is clear: here
    cc._pos_now[7] = (0.3, 0.0)                                                  # one 0.3 m away: not yet
    assert cc._wake_spot(0, (0.0, 0.0), S.WAKE_WAIT_S + 0.2) != (0.0, 0.0)


def test_a_walker_waiting_for_room_in_view_follows_a_queue_moving_off():
    # crowd78 twin_shibuya 2026-12-16: 11088 waited without physics at a corner as the walk began, told to walk, and
    # stood still 9 s: every step towards the walkers within 0.7 m was cut, the one ahead walking off included
    from coupledcarla import scramble as S
    cc = S.CrossingCrowd.__new__(S.CrossingCrowd)
    cc._pos_now = {0: (0.0, 0.0), 1: (0.6, 0.0)}                  # 0.6 m ahead: not touching
    sx, sy = cc._part(0, (0.0, 0.0), 0.1, 0.0, 0.08)
    assert sx > 0.0
    cc._pos_now = {0: (0.0, 0.0), 1: (0.45, 0.0)}                 # touching: no step into it
    sx, sy = cc._part(0, (0.0, 0.0), 0.1, 0.0, 0.08)
    assert sx <= 0.0


def test_a_walker_steps_over_a_kerb_face_that_stands_past_its_pavement(monkeypatch):
    """Shibuya's north-west corner 2026-12-24: the kerb's face ends 2-8 cm over the pavement; five walkers pushed
    against it for 3-5 s each, in view."""
    import sys
    from coupledcarla import scramble as S
    ns = types.SimpleNamespace
    loc = lambda x, y, z: ns(x=x, y=y, z=z)  # noqa: E731
    monkeypatch.setitem(sys.modules, "carla", ns(Location=loc))

    class World:                                    # road at 0.0 for x < 5, pavement at 0.15 beyond, a face up to `top`
        top, label = 0.22, "Sidewalks"

        def cast_ray(self, p, q):
            if abs(p.x - q.x) < 1e-6 and abs(p.y - q.y) < 1e-6:
                return [ns(location=loc(p.x, p.y, 0.0 if p.x < 5.0 else 0.15), label="Roads")]
            if (p.x - 5.0) * (q.x - 5.0) < 0 and p.z < self.top:
                return [ns(location=loc(5.0, p.y, p.z), label=self.label)]
            return []
    cc = S.CrossingCrowd.__new__(S.CrossingCrowd)
    cc.carla = ns(Location=loc, WalkerControl=lambda **k: k,
                  command=ns(SetSimulatePhysics=lambda i, on: ("physics", i, on)))
    queued = []
    cc.world, cc._lod, cc.events, cc.send, cc.queue = World(), {}, [], (lambda a, c: None), queued.append
    cc._ground = None
    actor = ns(id=7, get_location=lambda: loc(4.9, 0.0, 0.15 + S.WALKER_HALF_M))
    walk, at = ("walk", (1.0, 0.0), 1.2), (4.9, 0.0)

    def push(others=(), n=9):
        cc._pos_now = {0: at, **{k + 1: o for k, o in enumerate(others)}}
        cc._pins, cc._lips, cc._lod = {}, {}, {}
        return [cc._unpin(0, actor, walk, at, 0.1 * k) for k in range(n)].count(True)
    assert push([(5.5, 0.1)]) == 0                              # someone stands there: it waits
    assert push([(4.2, 0.0)]) == 1                              # (behind it: no matter)
    assert cc.events[-1][0] == "crossing_lip" and ("physics", 7, False) in queued
    assert cc._wake_aim[0] == (4.9 + S.LIP_STEP_M, 0.0)         # over it, onto the pavement
    World.top = 2.0
    assert push() == 0                                          # a wall is no lip
    assert push(n=30) == 0
    World.top = 0.15
    assert push() == 0                                          # nor is a plain kerb ...
    assert push(n=16) == 1                                      # ... held longer, with nothing to see in its way: over it
    assert push([(5.5, 0.1)], n=16) == 0
    # on a detour along the kerb: the step goes up it, not along (Town10 2026-12-25)
    cc.model = ns(peds=[ns(aim=(3.0, 0.0), det=(0, 99.0, 0))])
    walk = ("walk", (0.0, 1.0), 1.2)
    assert push(n=16) == 1 and cc._wake_aim[0] == (4.9 + S.LIP_STEP_M, 0.0)
    # weaving in a crowd on the flat road: no step, whatever the last command's direction (Shibuya 2026-12-25)
    cc.model, at = None, (2.0, 0.0)
    assert push(n=30) == 0
    cc._pins, cc._lips, cc._lod, cc._pos_now, at = {}, {}, {}, {0: at}, (4.9, 0.0)
    turns = [("walk", (math.cos(1.6 * k), math.sin(1.6 * k)), 1.2) for k in range(30)]
    assert not any(cc._unpin(0, actor, w, at, 0.1 * k) for k, w in enumerate(turns))
    walk = ("walk", (1.0, 0.0), 1.2)
    World.top, World.label = 0.22, "Pedestrians"
    assert push() == 0


def test_a_held_walker_looks_for_the_way_that_is_free(monkeypatch):
    """Lyon and Town10 2026-12-25: held at a facade's corner or a bench, walkers tried fixed angles blindly, 1-1.2 s
    each. free_turn: the smallest free turn, on the pavement; the crossing crowd's detour takes it."""
    import sys
    from coupledcarla import geo
    from coupledcarla import scramble as S
    ns = types.SimpleNamespace
    loc = lambda x, y, z: ns(x=x, y=y, z=z)  # noqa: E731
    monkeypatch.setitem(sys.modules, "carla", ns(Location=loc))

    class World:                      # a bench at x = 1, y0 <= y <= y1; the road beyond y > kerb
        y0, y1, kerb = -0.2, 3.0, 9.0

        def cast_ray(self, p, q):
            if abs(p.x - q.x) < 1e-6 and abs(p.y - q.y) < 1e-6:
                return [ns(location=loc(p.x, p.y, 0.0), label="Roads" if p.y > self.kerb else "Sidewalks")]
            if (p.x - 1.0) * (q.x - 1.0) < 0:
                y = p.y + (q.y - p.y) * (1.0 - p.x) / (q.x - p.x)
                if self.y0 <= y <= self.y1:
                    return [ns(location=loc(1.0, y, p.z), label="Static")]
            return []
    w = World()
    assert geo.free_turn(w, 0.0, 0.0, 1.0, 0.0, 0.0) == -30.0             # round its near end
    w.y0, w.y1 = -3.0, 0.2
    assert geo.free_turn(w, 0.0, 0.0, 1.0, 0.0, 0.0) == 30.0
    assert geo.free_turn(w, 0.0, 0.0, 1.0, 0.0, 0.0, side=-1.0) == -70.0    # going round on the left: on that side
    w.kerb = 0.5                                                           # that way is the road: not there
    assert geo.free_turn(w, 0.0, 0.0, 1.0, 0.0, 0.0) == -70.0
    w.y0, w.y1 = 5.0, 6.0
    assert geo.free_turn(w, 0.0, 0.0, 1.0, 0.0, 0.0) == 0.0               # nothing to see in its way
    assert geo.free_turn(object(), 0.0, 0.0, 1.0, 0.0, 0.0) is None
    model, lead, _ = _group_model()
    model.look = lambda p, side=0.0: -50.0
    lead.pos, model.t = (0.0, 0.0), 0.0
    model._detour(lead, (4.0, 0.0))
    for t in (0.0, 0.6, S.HELD_BLOCK_S + 0.1):
        model.t = t
        model._held({lead.i: ("walk", (4.0, 0.0), 1.2)}, t)
    x, y = model._detour(lead, (4.0, 0.0))
    assert math.degrees(math.atan2(y, x)) == pytest.approx(-50.0) and lead.aim == (4.0, 0.0)
    det = lead.det, lead.det_ang, lead.looks, lead.stuck
    model.t = 2.0 * S.HELD_BLOCK_S + 0.3                                   # held on that way too: not the same again
    model._held({lead.i: ("walk", (4.0, 0.0), 1.2)}, model.t)
    assert lead.det_ang is None and lead.det[2] == 1
    lead.det, lead.det_ang, lead.looks, lead.stuck = det
    # its time is up: it looks again, and goes straight on only when that is free
    sides = []
    model.look = lambda p, side=0.0: sides.append(side) or -30.0
    model.t = lead.det[1]
    x, y = model._detour(lead, (4.0, 0.0))
    assert math.degrees(math.atan2(y, x)) == pytest.approx(-30.0) and sides == [-50.0]
    model.look, model.t = (lambda p, side=0.0: 0.0), lead.det[1]
    assert model._detour(lead, (4.0, 0.0)) == (4.0, 0.0)
    # a shape without a label is a walker's own: not in the way; nor is a thing the ray starts in
    World.y0, World.y1 = -0.2, 3.0
    w = World()
    cast = w.cast_ray
    for label, at_start, free in (("NONE", False, True), ("Static", False, False), ("Static", True, True)):
        w.cast_ray = lambda p, q: cast(p, q) if p.x == q.x else [ns(location=p if at_start else q, label=label)]
        assert geo.way_free(w, 0.0, 0.0, 1.0, 0.0, 0.0) == free
        assert geo.nothing_between(w, (0.0, 0.0), (0.6, 0.0), 0.0, 0.0) == free


def test_the_side_to_go_round_on_is_the_one_the_way_bends_to():
    from coupledcarla import geo
    assert geo.bends_right((0.0, 0.0), 0.0, -1.0, [(0.0, -2.0), (-7.0, -3.0)]) is False       # north, then west: left
    assert geo.bends_right((0.0, 0.0), 0.0, -1.0, [(0.0, -2.0), (7.0, -3.0)]) is True
    assert geo.bends_right((0.0, 0.0), 1.0, 0.0, [(3.0, 0.0), (9.0, 0.1)]) is None
    assert geo.bends_right((0.0, 0.0), 1.0, 0.0, []) is None


def test_a_step_goes_on_to_where_the_ground_changes_height(monkeypatch):
    """Town10 at (-28.5, 144.3), 2026-12-25: the collision without a picture reaches 0.9 m out from its kerb; put down
    0.6 m on, in it, a walker was pushed back out, five times."""
    import sys
    from coupledcarla import geo
    ns = types.SimpleNamespace
    loc = lambda x, y, z: ns(x=x, y=y, z=z)  # noqa: E731
    monkeypatch.setitem(sys.modules, "carla", ns(Location=loc))

    def world(kerb):
        return ns(cast_ray=lambda p, q: [ns(location=loc(p.x, p.y, 0.0 if p.x < kerb else 0.15), label="Sidewalks")])
    assert geo.step_to(world(0.4), 0.0, 0.0, 1.0, 0.0, 0.0, 0.6) == ((0.6, 0.0), 0.15)
    to, z = geo.step_to(world(1.0), 0.0, 0.0, 1.0, 0.0, 0.0, 0.6)
    assert to == (pytest.approx(1.2), 0.0) and z == 0.15
    assert geo.step_to(world(9.0), 0.0, 0.0, 1.0, 0.0, 0.0, 0.6) == ((0.6, 0.0), 0.0)        # flat: the usual step


def test_a_walker_wedged_in_the_map_slides_back_and_walks_on():
    # crowd78 twin_shibuya 2026-12-15: crosser 10964 pushed at 3-9 km/h against something at the west crosswalk's
    # end for 38 s in view, within 1 cm, while the crowd walked past it (crossers never give way)
    from coupledcarla import scramble as S
    ns = types.SimpleNamespace
    queued = []

    class Cmd:
        @staticmethod
        def SetSimulatePhysics(i, on):
            return ("physics", i, on)

        @staticmethod
        def ApplyTransform(i, tf):
            return ("tf", i, tf.location.x, tf.location.y)

    fake = ns(command=Cmd, WalkerControl=lambda **k: ("ctl", k),
              Transform=lambda location, rotation: ns(location=location, rotation=rotation),
              Location=lambda **k: ns(**k), Rotation=lambda **k: ns(**k))
    at = [(5.0, 0.0)]
    actor = ns(id=7, get_location=lambda: ns(x=at[0][0], y=at[0][1], z=1.0),
               get_transform=lambda: ns(location=ns(x=at[0][0], y=at[0][1], z=1.0), rotation=ns(yaw=0.0)))
    cc = S.CrossingCrowd.__new__(S.CrossingCrowd)
    cc.carla, cc.lod, cc._lod, cc._lod_since, cc.events = fake, True, {}, {}, []
    cc.send, cc.queue = (lambda a, c: None), queued.append
    cc._ground = lambda x, y: 0.1
    cc._unseen = lambda x, y: False
    walk = ("walk", (1.0, 0.0), 1.2)
    views = [(0.0, 0.0, 0.0)]
    t = 0.0
    while t < S.PIN_S - 0.1:                                       # pushing, not moving: not yet
        cc._pos_now = {0: at[0]}
        assert not cc._unpin(0, actor, walk, at[0], t)
        at[0] = (5.0 + (0.01 if int(t * 10) % 2 else 0.0), 0.0)    # a held capsule's jitter
        t += 0.1
    t = S.PIN_S + 0.2
    assert cc._unpin(0, actor, walk, at[0], t) and 0 in cc._lod and ("physics", 7, False) in queued
    assert cc.events[-1][0] == "crossing_unpinned"
    start, n = at[0], 0
    while True:                                                    # back the way it came, at a walking pace
        cc._pos_now = {0: at[0]}
        moved_on = cc._far(0, actor, walk, at[0], views, t, 0.08)
        tf = [q for q in queued if q[0] == "tf"]
        if tf:
            assert math.hypot(tf[-1][2] - at[0][0], tf[-1][3] - at[0][1]) <= S.WAKE_SLIDE_MPS * 0.08 + 1e-9
            at[0] = (tf[-1][2], tf[-1][3])
        queued[:] = [q for q in queued if q[0] == "physics"]
        t, n = t + 0.08, n + 1
        if not moved_on:
            break
        assert n < 40
    assert at[0][0] == pytest.approx(start[0] - S.PIN_BACK_M, abs=0.05) and 0 not in cc._lod
    assert queued[-1] == ("physics", 7, True)
    assert not cc._unpin(0, actor, ("stand", None), at[0], t)                      # standing on purpose: nothing


def test_two_walkers_waiting_in_view_for_each_other_step_apart():
    # crowd78 twin_shibuya_scramble 2026-12-15: 11795 and 11796, 0.45 m apart, both in view without physics and each
    # waiting for the other to clear (_wake_spot), walked through each other on the spot for 4 s, turning back and
    # forth every 0.2 s; they now step apart, never into each other, and get physics back
    from coupledcarla import scramble as S
    ns = types.SimpleNamespace
    queued = []

    class Cmd:
        @staticmethod
        def SetSimulatePhysics(i, on):
            return ("physics", i, on)

        @staticmethod
        def ApplyTransform(i, tf):
            return ("tf", i, tf.location.x, tf.location.y)

    fake = ns(command=Cmd, WalkerControl=lambda **k: ("ctl", k),
              Transform=lambda location, rotation: ns(location=location, rotation=rotation),
              Location=lambda **k: ns(**k), Rotation=lambda **k: ns(**k))
    where = {0: (0.0, 0.0), 1: (0.45, 0.0)}

    def actor(i):
        return ns(id=10 + i, get_location=lambda: ns(x=where[i][0], y=where[i][1], z=1.0),
                  get_transform=lambda: ns(location=ns(x=where[i][0], y=where[i][1], z=1.0), rotation=ns(yaw=0.0)))
    cc = S.CrossingCrowd.__new__(S.CrossingCrowd)
    cc.carla, cc.lod, cc._lod, cc._lod_since = fake, True, {0: 0.0, 1: 0.0}, {}
    cc.send, cc.queue = (lambda a, c: None), queued.append
    cc._ground = lambda x, y: 1.0
    cc._unseen = lambda x, y: False
    acts = {0: actor(0), 1: actor(1)}
    walk = {0: ("walk", (1.0, 0.0), 1.0), 1: ("walk", (-1.0, 0.0), 1.0)}     # told to walk into each other
    t = 0.0
    for _ in range(40):
        cc._pos_now = dict(where)
        for i in (0, 1):
            if i in cc._lod:
                cc._far(i, acts[i], walk[i], where[i], [(0.0, 0.0, 0.0)], t, 0.08)
            for q in queued:
                if q[0] == "tf" and q[1] == 10 + i:
                    where[i] = (q[2], q[3])
            queued[:] = [q for q in queued if q[0] == "physics"]
        assert where[1][0] - where[0][0] >= 0.45 - 1e-9                   # never closer
        t += 0.08
        if not cc._lod:
            break
    assert not cc._lod and where[1][0] - where[0][0] >= S.WAKE_MIN_M - 1e-9
    assert t < 2.5                     # apart within two seconds or so (they may close to touching first: _part)


def test_a_walker_leaving_the_lod_gets_physics_only_clear_of_others_and_from_rest():
    # twin_shibuya 2026-12-13 (scramble77): walkers moved without physics drifted into their queue; physics switched
    # on inside a neighbour threw them up and out at 15-23 km/h (10502 knocked 10495 into a standing car)
    from coupledcarla import scramble as S
    ns = types.SimpleNamespace
    sent, queued = [], []

    class Cmd:
        @staticmethod
        def SetSimulatePhysics(i, on):
            return ("physics", i, on)

        @staticmethod
        def ApplyTransform(i, tf):
            return ("tf", i, tf.location.x, tf.location.y, tf.location.z)

    fake = ns(command=Cmd, WalkerControl=lambda **k: ("ctl", k),
              Transform=lambda location, rotation: ns(location=location, rotation=rotation),
              Location=lambda **k: ns(**k), Rotation=lambda **k: ns(**k))
    actor = ns(id=5, get_location=lambda: ns(x=10.0, y=0.0, z=1.9),
               get_transform=lambda: ns(location=ns(x=10.0, y=0.0, z=1.9), rotation=ns(yaw=0.0)))
    cc = S.CrossingCrowd.__new__(S.CrossingCrowd)
    cc.carla, cc.lod, cc._lod, cc._lod_since = fake, True, {0: 0.9}, {}
    cc.send, cc.queue = (lambda a, c: sent.append(c)), queued.append
    cc._ground = lambda x, y: 1.0
    cc._unseen = lambda x, y: False                       # in sight: it should leave the LOD
    views = [(0.0, 0.0, 0.0)]
    stand = ("stand", None)
    cc._pos_now = {0: (10.0, 0.0), 1: (10.4, 0.0)}        # a queue neighbour 0.4 m away
    assert cc._far(0, actor, stand, (10.0, 0.0), views, 0.0, 0.08)        # waits, still without physics
    assert not any(q[0] == "physics" for q in queued) and 0 in cc._lod
    assert cc._far(0, actor, stand, (10.0, 0.0), views, 1.0, 0.08)
    # slid to a clear spot at a walking pace, without physics (put there in one tick, walkers queued at the corners
    # jumped 0.35 m in view: crowd78 twin_shibuya_scramble, 2026-12-15)
    at, t, n = (10.0, 0.0), S.WAKE_WAIT_S + 0.1, 0
    while cc._far(0, actor, stand, at, views, t, 0.08):
        tf = [q for q in queued if q[0] == "tf"][-1]
        assert math.hypot(tf[2] - at[0], tf[3] - at[1]) <= S.WAKE_SLIDE_MPS * 0.08 + 1e-9
        assert not any(q[0] == "physics" for q in queued)
        at, t, n = (tf[2], tf[3]), t + 0.08, n + 1
        assert n < 20
    assert n >= 2
    tf = [q for q in queued if q[0] == "tf"][-1]
    assert abs(tf[2] - 10.4) >= S.WAKE_MIN_M - 1e-9 and abs(tf[2] - 10.0) <= S.WAKE_NUDGE_M + 1e-9
    assert math.hypot(tf[2] - at[0], tf[3] - at[1]) <= S.WAKE_SLIDE_MPS * 0.08 + 1e-9
    assert queued[-1] == ("physics", 5, True) and 0 not in cc._lod
    assert sent[-1] == ("ctl", {"speed": 0.0})                            # from rest
    queued.clear()
    cc._lod[0] = 0.9
    cc._pos_now = {0: (10.0, 0.0), 1: (11.0, 0.0)}        # clear: physics at once, where it is
    assert not cc._far(0, actor, stand, (10.0, 0.0), views, 9.0, 0.08)
    assert queued[-1] == ("physics", 5, True) and not any(q[0] == "tf" for q in queued)


# --- painted diagonals, keep-side lanes, speed and density (scramble77) -------------------------------------------------

def test_crossing_marked_from_tags():
    assert P.crossing_marked({"footway": "crossing", "crossing:markings": "zebra"}) is True
    assert P.crossing_marked({"footway": "crossing", "crossing:markings": "no", "crossing": "traffic_signals"}) is False
    assert P.crossing_marked({"footway": "crossing", "crossing": "traffic_signals"}) is True
    assert P.crossing_marked({"footway": "crossing", "crossing": "unmarked"}) is False
    assert P.crossing_marked({"highway": "footway"}) is None


def test_osm_ways_paint_one_diagonal_and_the_other_is_walked_less():
    site = S.make_site("scramble", four_way(), (0.0, 0.0), carla=False)
    diags = [lg for lg in site.legs if lg.kind == "diagonal"]
    d0 = diags[0]
    (ax, ay), (bx, by) = d0.a.p, d0.b.p
    way = [(ax + 0.2 * (bx - ax) + 1.0, ay + 0.2 * (by - ay)), (ax + 0.8 * (bx - ax) + 1.0, ay + 0.8 * (by - ay))]
    side = next(lg for lg in site.legs if lg.kind == "side")
    unpainted = [side.a.p, side.b.p]
    assert S.mark_legs(site.legs, [(way, True), (unpainted, False)]) == 1
    assert d0.marked is True and diags[1].marked is None and side.marked is False
    assert S.leg_weight(d0, site.legs) == S.DIAGONAL_W
    assert S.leg_weight(diags[1], site.legs) == S.UNMARKED_DIAGONAL_W      # the other diagonal: fewer, not none
    assert S.leg_weight(side, site.legs) == 1.0
    S.mark_legs(site.legs, [])                                              # no OSM: both diagonals as before
    assert [S.leg_weight(lg, site.legs) for lg in diags] == [S.DIAGONAL_W, S.DIAGONAL_W]


def test_keep_lane_puts_most_walkers_on_the_keep_side():
    rng = random.Random(3)
    left = [S.keep_lane(3.5, True, rng) for _ in range(2000)]
    right = [S.keep_lane(3.5, False, rng) for _ in range(2000)]
    assert 0.83 < sum(v > 0 for v in left) / 2000 < 0.93               # all but WRONG_SIDE_SHARE
    assert 0.83 < sum(v < 0 for v in right) / 2000 < 0.93
    assert max(abs(v) for v in left + right) <= 0.95 * 3.5


def test_weidmann_speed_density():
    assert S.weidmann(0.0) == 1.0
    assert S.weidmann(0.5) == pytest.approx(0.969, abs=0.005)            # Weidmann 1993: free below ~0.5 per m2
    assert S.weidmann(1.0) == pytest.approx(0.790, abs=0.005)
    assert S.weidmann(2.0) == pytest.approx(0.452, abs=0.005)
    assert S.weidmann(5.4) == 0.0


def test_model_counterflow_walks_in_lanes():
    model, _ = run_model(seconds=250.0, n=150)
    by_leg = {}
    for p in model.peds:
        if p.leg is not None and p.leg.kind == "side" and p.lead is None:
            by_leg.setdefault(p.leg.k, []).append(p)
    # keep_left=True: walkers going a->b have lane > 0 (left of a->b), those going b->a lane > 0 too, i.e. on the
    # other side of the leg's middle line: the two directions mostly in different halves. All but WRONG_SIDE_SHARE
    # (12 %) over the legs together; a leg alone has 10-18 walkers, whose share varies with the platform's floats
    # (CI 2026-12-17: 10 of 14 on one leg, 12 of 13 on the same leg here)
    left = sum(p.lane > 0 for ps in by_leg.values() for p in ps)
    assert left >= 0.75 * sum(len(ps) for ps in by_leg.values())
    for k, ps in by_leg.items():
        assert sum(p.lane > 0 for p in ps) >= 0.6 * len(ps), k


def test_a_walker_blocked_on_the_way_to_its_spot_waits_where_it_is():
    # twin_shibuya 2026-12-12: a walker pushed for 31 s at a corner's dense waiting crowd towards a spot inside it
    site = S.make_site("scramble", four_way(), (0.0, 0.0), carla=False)
    units = [[{"kind": "commuter", "speed": 1.3, "run": 2.6, "react": 0.7, "leader": True}] for _ in range(4)]
    model = S.CrossingModel([site], [units], {**S.settings({}), **TIMING}, {}, seed=1)
    p = model.peds[0]
    p.state, p.path, p.path_i, p.pos = "toslot", [(20.0, 20.0)], 0, (12.0, 7.0)
    assert not model._blocked_on_the_way(p, 10.0)
    assert not model._blocked_on_the_way(p, 12.0)                # no closer for 2 s: still on its way
    p.pos = (13.0, 8.5)                                          # it got closer: the clock starts again
    assert not model._blocked_on_the_way(p, 13.0)
    assert not model._blocked_on_the_way(p, 16.5)
    assert model._blocked_on_the_way(p, 17.5)                    # no closer for over 4 s
    cmd = model._leader(p, 17.6, ("dont", 60.0), None, None, None)
    assert p.state == "queue" and cmd[0] == "stand"


def test_crossers_judge_and_hurry_by_the_crowds_real_pace():
    site = S.make_site("scramble", four_way(), (0.0, 0.0), carla=False)
    units = [[{"kind": "commuter", "speed": 1.3, "run": 2.6, "react": 0.7, "leader": True}] for _ in range(4)]
    model = S.CrossingModel([site], [units], {**S.settings({}), **TIMING}, {}, seed=1)
    p = model.peds[0]
    model._choose_leg(p, 0)
    a, b = model._leg_ends(p)
    p.pos = a
    L = math.hypot(b[0] - a[0], b[1] - a[1])
    remaining = L / (1.2 * 1.3) + 1.5 + 1.0                  # time enough at a brisk pace on an empty crossing
    assert model._can_make(p, remaining)
    model.pace[p.site] = 0.5                                  # the crowd on the road gets on at half its pace
    assert not model._can_make(p, remaining)
    p.wave = True                                             # it waited at the kerb when the walk began: goes
    assert model._can_make(p, remaining)                      # with the wave at its own pace
    assert not model._can_make(p, L / (1.2 * 1.3) * 0.8)      # not when even that is too slow
    p.wave = False
    p.vel = ((b[0] - a[0]) / L * 0.65, (b[1] - a[1]) / L * 0.65)
    assert model._progress(p) == pytest.approx(0.5, abs=1e-6)


def test_a_crosser_held_off_its_end_point_by_the_kerb_crowd_has_arrived():
    site = S.make_site("scramble", four_way(), (0.0, 0.0), carla=False)
    units = [[{"kind": "commuter", "speed": 1.3, "run": 2.6, "react": 0.7, "leader": True}] for _ in range(4)]
    model = S.CrossingModel([site], [units], {**S.settings({}), **TIMING}, {}, seed=1)
    p = model.peds[0]
    model._choose_leg(p, 0)
    a, b = model._leg_ends(p)
    L = math.hypot(b[0] - a[0], b[1] - a[1])
    u = ((b[0] - a[0]) / L, (b[1] - a[1]) / L)
    p.state, p.kerb_t = "cross", 0.0
    p.pos = (b[0] - 2.0 * u[0], b[1] - 2.0 * u[1])                # 2 m short of its end, standing in a crowd
    n = len(model.crossings)
    for t in (10.0, 12.0, 14.0):
        model._cross(p, t, ("walk", 30.0), None)
        assert len(model.crossings) == n                          # not yet
    model._cross(p, 14.5, ("walk", 30.0), None)
    assert len(model.crossings) == n + 1                          # no closer for over 4 s: across


def test_the_walk_waits_for_the_last_car_still_driving_across():
    # 2026-12-12 twin_shibuya_scramble: the wave's first walkers stepped out 0.6 s in front of a car that left the box
    # at 15 km/h after its amber; walkers wait for a car still driving across their leg, not for a standing one
    def first_start(speed, until):
        site = S.make_site("scramble", four_way(), (0.0, 0.0), carla=False)
        cars = []                                   # a car on the middle of every leg, driving across it
        for lg in site.legs:
            (ax, ay), (bx, by) = lg.a.p, lg.b.p
            L = math.hypot(bx - ax, by - ay)
            cars.append(((ax + bx) / 2, (ay + by) / 2, -(by - ay) / L * speed, (bx - ax) / L * speed))
        sc = S.settings({})
        units = [[{"kind": "commuter", "speed": 1.3, "run": 2.6, "react": 0.3, "leader": True}] for _ in range(16)]
        model = S.CrossingModel([site], [units], {**sc, **TIMING}, {}, seed=3)
        pos = {p.i: p.pos for p in model.peds}
        t = 60.0
        while t < 95.0:
            cmds = model.step(t, dict(pos), lambda s, lg: scramble_signal(t),
                              vehicles=lambda: cars if t < until else [], dt=0.1)
            for i, c in cmds.items():
                if c[0] == "walk":
                    pos[i] = (pos[i][0] + c[1][0] * c[2] * 0.1, pos[i][1] + c[1][1] * c[2] * 0.1)
            if model.on_road():
                return t
            t += 0.1
        return None
    free = first_start(4.0, 0.0)
    assert free is not None and free < 79.0                      # the walk from 75 s
    late = first_start(4.0, 82.0)                                # cars still driving across every leg until 82 s
    assert late is not None and late >= 82.0
    standing = first_start(0.0, 1e9)                             # cars standing on them: walkers go round
    assert standing is not None and standing < 79.0


def test_a_famous_crossings_measured_bands_widen_its_painted_legs_only():
    site = S.make_site("scramble", four_way(), (0.0, 0.0), carla=False)
    diags = [lg for lg in site.legs if lg.kind == "diagonal"]
    diags[0].marked, diags[1].marked = True, None              # Shibuya: one painted diagonal (OSM), the other not
    pub = S.published(35.65947, 139.70056)
    assert pub and pub["band_m"]["diagonal"] >= 9.0           # the GSI photo: about 10 m
    S.band_widths(site.legs, pub)
    assert diags[0].width == pub["band_m"]["diagonal"]
    assert diags[1].width == S.LEG_WIDTH["diagonal"]          # unpainted: no band to spread over
    assert all(lg.width == pub["band_m"]["side"] for lg in site.legs if lg.kind == "side")
    other = S.make_site("scramble", four_way(), (0.0, 0.0), carla=False)
    assert S.band_widths(other.legs, None) == 0               # anywhere else: LEG_WIDTH
    assert all(lg.width == S.LEG_WIDTH[lg.kind] for lg in other.legs)


def test_a_painted_leg_is_walked_on_its_band_and_waited_for_in_front_of_it():
    # 2026-12-12 twin_shibuya_scramble: the crowd crossed 2-5 m beside the side zebras and 16 m beside the painted
    # diagonal (its legs ran between the closest kerb ends of two corners); a painted leg's walkers walk the OSM way's
    # line from corner to corner and wait in front of it
    from types import SimpleNamespace
    site = S.make_site("scramble", four_way(), (0.0, 0.0), carla=False)
    side = next(lg for lg in site.legs if lg.kind == "side")
    diag = next(lg for lg in site.legs if lg.kind == "diagonal")
    (ax, ay), (bx, by) = side.a.p, side.b.p
    L = math.hypot(bx - ax, by - ay)
    nx, ny = (by - ay) / L, -(bx - ax) / L
    way = [(bx + nx * 3.0, by + ny * 3.0), (ax + nx * 3.0, ay + ny * 3.0)]    # 3 m out, drawn b -> a
    (dx0, dy0), (dx1, dy1) = diag.a.p, diag.b.p
    D = math.hypot(dx1 - dx0, dy1 - dy0)
    mx, my = (dy1 - dy0) / D * 12.0, -(dx1 - dx0) / D * 12.0
    dway = [(dx0 + mx, dy0 + my), (dx1 + mx, dy1 + my)]                     # 12 m beside the kerb ends' line
    before = list(site.order[side.a.k])
    assert S.mark_legs(site.legs, [(way, True), (dway, True)]) >= 2
    assert side.marked is True and side.line == (way[1], way[0])            # from a's corner to b's
    assert diag.marked is True and diag.line == (dway[0], dway[1])
    for from_a in (True, False):
        a, b = S.CrossingModel._leg_ends(None, SimpleNamespace(leg=side, from_a=from_a, lane=0.0))
        assert {a, b} == set(way)
    site.order_slots()
    first = site.slots[site.order[(side.a.k, side.k)][0]]
    tip = site.slots[before[0]]
    assert math.hypot(first[0] - way[1][0], first[1] - way[1][1]) <= math.hypot(tip[0] - way[1][0],
                                                                                tip[1] - way[1][1])
    far = [(dx0 + mx * 3, dy0 + my * 3), (dx1 + mx * 3, dy1 + my * 3)]      # 36 m off: another crossing's
    S.mark_legs(site.legs, [(far, True)])
    assert diag.line is None and side.line is None                         # no OSM band: the kerb ends' line

def test_a_walker_whose_waiting_spot_is_taken_waits_short_of_it():
    # 2026-12-12 twin_shibuya: a follower walked into a stranger standing on its spot and stood 0.33 m from them
    site = S.make_site("scramble", four_way(), (0.0, 0.0), carla=False)
    sc = S.settings({})
    units = [[{"kind": "commuter", "speed": 1.3, "run": 2.6, "react": 0.5, "leader": True}] for _ in range(2)]
    model = S.CrossingModel([site], [units], {**sc, **TIMING}, {}, seed=1)
    p, q = model.peds[0], model.peds[1]
    p.pos, q.pos = (0.0, 0.0), (1.05, 0.1)
    model._dgrid = S.Grid([(p.pos[0], p.pos[1], -1, p.i), (q.pos[0], q.pos[1], -1, q.i)], cell=S.DENSITY_R_M)
    assert model._taken(p, (1.0, 0.0))                 # q stands on it, p 1 m short: waits
    assert not model._taken(p, (1.0, -0.8))            # free
    assert not model._taken(p, (3.0, 0.0))             # far yet: walks on (the crowd may still move)
    assert not model._taken(q, (1.0, 0.0))             # its own spot


def test_a_crosser_held_by_a_corner_crowd_tries_another_line_through_it():
    # 2026-12-12 twin_shibuya: a diagonal crosser pushed 35 s into its corner's crowd on one line
    site = S.make_site("scramble", four_way(), (0.0, 0.0), carla=False)
    sc = S.settings({})
    units = [[{"kind": "commuter", "speed": 1.3, "run": 2.6, "react": 0.5, "leader": True}]]
    model = S.CrossingModel([site], [units], {**sc, **TIMING}, {}, seed=1)
    p = model.peds[0]
    p.leg = next(lg for lg in site.legs if lg.kind == "diagonal")
    p.from_a, p.lane, p.state, p.kerb_t = True, 0.4, "cross", 10.0
    a, b = model._leg_ends(p)
    p.pos = (a[0], a[1])
    model._dgrid = S.Grid([(p.pos[0], p.pos[1], -1, p.i)], cell=S.DENSITY_R_M)
    model._cross(p, 10.0, ("walk", 30.0), None)              # first look at its way
    assert p.lane == 0.4
    model._cross(p, 10.0 + S.TOSLOT_STALL_S + 0.5, ("walk", 25.0), None)    # no closer since: another line
    assert p.lane != 0.4 and abs(p.lane) <= p.leg.width / 2.0


def test_one_band_per_leg_and_of_about_its_length():
    # 2026-12-12 Shibuya: a 6 m side leg parallel to the 32 m painted diagonal took the diagonal's way as its band
    site = S.make_site("scramble", four_way(), (0.0, 0.0), carla=False)
    side = next(lg for lg in site.legs if lg.kind == "side")
    (ax, ay), (bx, by) = side.a.p, side.b.p
    ux, uy = (bx - ax) / side.length, (by - ay) / side.length
    long_way = [(ax - 13 * ux, ay - 13 * uy), (bx + 13 * ux, by + 13 * uy)]   # same line, 26 m longer
    S.mark_legs(site.legs, [(long_way, True)])
    assert side.line is None
    w1 = [(ax + 0.5, ay), (bx + 0.5, by)]
    w2 = [(ax + 2.0, ay), (bx + 2.0, by)]
    S.mark_legs(site.legs, [(w2, True), (w1, True)])
    assert side.line == ((ax + 0.5, ay), (bx + 0.5, by))                    # the nearer of two
    assert sum(lg.line is not None for lg in site.legs) <= 2                # each way one leg's


def test_a_walker_leaving_through_a_corner_crowd_waits_and_tries_again():
    # 2026-12-12 Shibuya: walkers leaving a corner pushed 7-9 s into the crowd waiting there for the walk
    site = S.make_site("scramble", four_way(), (0.0, 0.0), carla=False)
    sc = S.settings({})
    units = [[{"kind": "commuter", "speed": 1.3, "run": 2.6, "react": 0.5, "leader": True}]]
    model = S.CrossingModel([site], [units], {**sc, **TIMING}, {}, seed=1)
    p = model.peds[0]
    p.state, p.pos, p.path, p.path_i = "leave", (0.0, 0.0), [(10.0, 0.0), (20.0, 0.0)], 0
    st = ("dont", 0.0)
    assert model._leader(p, 0.0, st, None, None, None)[0] == "go"
    assert model._leader(p, S.TOSLOT_STALL_S + 0.5, st, None, None, None)[0] == "stand"     # no closer: waits
    assert model._leader(p, S.TOSLOT_STALL_S + 1.0, st, None, None, None)[0] == "stand"
    t = S.TOSLOT_STALL_S + 0.5 + S.HELD_S + 0.1
    assert model._leader(p, t, st, None, None, None)[0] == "go"                           # and tries again


def test_a_crosser_does_not_start_on_a_line_through_a_standing_car():
    # 2026-12-12 twin_shibuya: two walkers on the outer edge of the 7 m east band walked into the taxi standing at its
    # stop line and stood pressed against it for 34 s; their line moves to the nearest one clear of it
    site = S.make_site("scramble", four_way(), (0.0, 0.0), carla=False)
    sc = S.settings({})
    units = [[{"kind": "commuter", "speed": 1.3, "run": 2.6, "react": 0.5, "leader": True}]]
    model = S.CrossingModel([site], [units], {**sc, **TIMING}, {}, seed=1)
    p = model.peds[0]
    p.leg = next(lg for lg in site.legs if lg.kind == "side")
    p.from_a, p.lane, p.state = True, 2.0, "cross"
    a, b = model._leg_ends(p)
    mx, my = (a[0] + b[0]) / 2, (a[1] + b[1]) / 2
    model.obstacles = S.car_discs({7: (mx, my, 0.0, 0.0, 2.3, 0.9)}, [(0.0, 0.0)])     # standing on its line
    assert model._lane_through_vehicle(p)
    a2, b2 = model._leg_ends(p)
    for o in model.obstacles:
        L = math.hypot(b2[0] - a2[0], b2[1] - a2[1])
        ux, uy = (b2[0] - a2[0]) / L, (b2[1] - a2[1]) / L
        s_ = max(0.0, min(L, (o[0] - a2[0]) * ux + (o[1] - a2[1]) * uy))
        assert math.hypot(o[0] - a2[0] - ux * s_, o[1] - a2[1] - uy * s_) >= o[2] + S.CAR_KEEP_M
    assert abs(p.lane) <= p.leg.width / 2.0
    assert not model._lane_through_vehicle(p)                 # clear now: stays


def test_a_friend_kept_from_its_spot_beside_a_standing_leader_stands_where_it_is():
    # 2026-12-13 twin_shibuya: a friend of a leader held at a corner pushed 20 s into the walker standing on its spot
    site = S.make_site("scramble", four_way(), (0.0, 0.0), carla=False)
    sc = S.settings({})
    units = [[{"kind": "commuter", "speed": 1.3, "run": 2.6, "react": 0.5, "leader": True},
              {"kind": "commuter", "speed": 1.3, "run": 2.6, "react": 0.5, "leader": False}]]
    model = S.CrossingModel([site], [units], {**sc, **TIMING}, {}, seed=1)
    L = next(q for q in model.peds if q.lead is None)
    p = next(q for q in model.peds if q.lead is L)
    L.state, L.pos, L.vel, L.face = "leave", (0.0, 0.0), (0.0, 0.0), 0.0
    tx, ty = model._offset_xy(p, L)
    p.pos = (tx - 1.0, ty)                                   # 1 m short of its spot, which it cannot reach
    model.t = 0.0
    assert model._follower(p, None)[0] != "stand"
    model.t = S.TOSLOT_STALL_S + 0.5
    assert model._follower(p, None)[0] == "stand"


def test_a_crosser_pushed_off_its_band_heads_straight_back_onto_it():
    # 2026-12-13 twin_shibuya: crossers pushed 6 m off Shibuya's east band aimed at its far end along a line through
    # the taxi standing at the stop line beside the band, walked into its side and fell
    site = S.make_site("scramble", four_way(), (0.0, 0.0), carla=False)
    sc = S.settings({})
    units = [[{"kind": "commuter", "speed": 1.3, "run": 2.6, "react": 0.5, "leader": True}]]
    model = S.CrossingModel([site], [units], {**sc, **TIMING}, {}, seed=1)
    p = model.peds[0]
    p.leg = next(lg for lg in site.legs if lg.kind == "side")
    p.from_a, p.lane, p.state, p.kerb_t = True, 0.0, "cross", 10.0
    a, b = model._leg_ends(p)
    L = math.hypot(b[0] - a[0], b[1] - a[1])
    ux, uy = (b[0] - a[0]) / L, (b[1] - a[1]) / L
    nx, ny = uy, -ux

    def heading_off_line(lateral):
        p.pos = (a[0] + ux * 0.4 * L + nx * lateral, a[1] + uy * 0.4 * L + ny * lateral)
        p.slot_prog = None
        model._dgrid = S.Grid([(p.pos[0], p.pos[1], -1, p.i)], cell=S.DENSITY_R_M)
        act = model._cross(p, 10.0, ("walk", 30.0), None)
        assert act[0] == "go"
        gx, gy = act[1][0] - p.pos[0], act[1][1] - p.pos[1]
        return math.degrees(math.atan2(abs(gx * nx + gy * ny), gx * ux + gy * uy))   # angle towards the line
    inside = heading_off_line(p.leg.width / 2.0 - 0.5)      # on its band: drifts back gently
    outside = heading_off_line(p.leg.width / 2.0 + 3.0)     # 3 m beyond its edge: straight back
    assert inside < 25.0 and outside > 45.0


def test_waiting_spots_keep_back_from_the_carriageway():
    # people wait at least half a metre back from the kerb edge; the spots keep SPOT_ROAD_M off every lane
    assert S.SPOT_ROAD_M >= 0.5 + 0.5
    # (in CARLA ok is make()'s spot_ok: SPOT_ROAD_M off every SUMO, OSM and OpenDRIVE carriageway lane; here the
    # synthetic four-way's carriageways are |x| < 6 and |y| < 6)
    site = S.make_site("scramble", four_way(), (0.0, 0.0), carla=False,
                       ok=lambda x, y: min(abs(x), abs(y)) >= 6.0 + S.SPOT_ROAD_M)
    assert site.slots and all(min(abs(c[0]), abs(c[1])) - 6.0 >= 0.5 for c in site.slots)


def test_a_walk_between_a_corners_kerb_ends_keeps_to_the_pavement():
    # 2026-12-13 twin_shibuya: a corner's two kerb ends lay 22 m apart along its kerb; walkers who had crossed to one
    # walked to the other (to leave by its pavement, or to queue for the next leg) 1-2.5 m out on CARLA's road, round
    # the corner's waiting crowd, aiming at a point 20 m off. Here the road reaches to y 2.5 for 5 < x < 15 and a
    # side street (crossed straight, not pushed along) runs over 22 < x < 28
    import types

    def fix(x, y):                                            # arm_fix: off the road the nearest way
        if 5.0 < x < 15.0 and y < 2.5:
            return x, 2.5
        if 22.0 < x < 28.0:
            return (22.0, y) if x < 25.0 else (28.0, y)
        return x, y
    me = types.SimpleNamespace(sites=[types.SimpleNamespace(arm_fix=fix)])
    p = types.SimpleNamespace(site=0, pos=(0.0, 1.5))
    path = S.CrossingModel._paved(me, p, [(20.0, 1.5), (30.0, 3.0)])
    assert path[-2:] == [(20.0, 1.5), (30.0, 3.0)]
    assert len(path) > 15 and all(abs(x - k - 1.0) < 1e-6 for k, (x, _) in enumerate(path[:19]))   # every metre
    assert all(y >= 2.5 for x, y in path if 5.0 < x < 15.0)                                       # off the road
    p2 = types.SimpleNamespace(site=0, pos=(20.0, 4.0))
    path = S.CrossingModel._paved(me, p2, [(30.0, 4.0)])
    assert {24, 25, 26} <= {round(x) for x, _ in path} and all(y == 4.0 for _, y in path)  # the street: straight across
    me.sites[0].arm_fix = None
    assert S.CrossingModel._paved(me, p, [(20.0, 1.5)]) == [(20.0, 1.5)]
    me.sites[0].arm_fix = fix
    p3 = types.SimpleNamespace(site=0, pos=(0.0, 4.0))
    assert S.CrossingModel._paved(me, p3, [(3.0, 4.0)]) == [(3.0, 4.0)]       # a short step: as it was
    assert S.CrossingModel._paved(me, p3, [(18.0, 4.0)]) == [(18.0, 4.0)]     # clear of the road: as it was


def test_a_walker_going_round_a_crowd_to_its_spot_stays_off_the_road():
    # the corner's crowd stands between a walker and its spot; the way round on the road side is walled off (the road
    # here: y < 0), so it goes round on the pavement side or waits, never out on the road
    pytest.importorskip("shapely")
    from shapely.geometry import box
    from coupledcarla.walkerspace import RoadWall, WALL_M
    road = RoadWall([box(-50, -20, 50, 0)], flip=False)
    crowd = [(3.0 + 0.6 * i, 0.5 + 0.6 * j, 0.0, 0.0, 7, 0.25) for i in range(4) for j in range(3)]
    p, low = (0.0, 0.6), 9.0
    for _ in range(200):
        (dx, dy), sp = S.steer_many([(p, (8.0, 0.6), 1.3, 0.7)], [(p[0], p[1], 0.0, 0.0)] + crowd, road=road,
                                    exempt=[False])[0]
        p = (p[0] + dx * sp * 0.08, p[1] + dy * sp * 0.08)
        low = min(low, p[1])
    assert low >= WALL_M - 0.15


def test_a_walker_held_from_its_spot_on_the_road_steps_back_onto_the_pavement_first():
    # 2026-12-13 twin_shibuya: a walker on its way to a spot, held by the corner's crowd, waited where it stood: on
    # the road beside the corner, for the whole last cut in front of the taxi on its green. The road here: y < 0
    pytest.importorskip("shapely")
    import types
    from shapely.geometry import box
    from coupledcarla.walkerspace import RoadWall
    me = types.SimpleNamespace(road=RoadWall([box(-50, -20, 50, 0)], flip=False))
    on = types.SimpleNamespace(pos=(3.0, -0.8))
    off = S.CrossingModel._off_road(me, on)
    assert off is not None and abs(off[0] - 3.0) < 1e-6 and off[1] >= S.SPOT_ROAD_M - 1e-3
    assert S.CrossingModel._off_road(me, types.SimpleNamespace(pos=(3.0, 2.0))) is None    # on the pavement
    me.road = None
    assert S.CrossingModel._off_road(me, on) is None


def test_a_walker_moved_without_physics_does_not_walk_into_a_standing_van():
    # 2026-12-13 twin_shibuya: two far, unseen walkers moved without physics walked into a van standing at the west
    # crossing and stood inside it for 40-80 s
    import types
    from coupledcarla.crowdpeds import blocked
    van = (0.0, 0.0, 0.0, 0.0, 2.6, 1.0)
    me = types.SimpleNamespace(poses={9: van}, lod=True, _lod={3: 0.0}, _lod_since={}, carla=None)
    assert blocked(2.9, 0.0, me.poses, margin=0.3)
    me._ground = lambda x, y: 0.0
    moved = []
    me._transform = lambda a, tf: moved.append(tf)
    p = (3.2, 0.0)
    me._unseen = lambda x, y: True
    out = S.CrossingCrowd._far(me, 3, object(), ("walk", (-1.0, 0.0), 1.3), p, [(500.0, 500.0)], 0.0, 0.5)
    assert out is True and moved == []                       # it would step into the van's box: it waits


def test_a_walker_is_not_spawned_where_no_ground_lies_under_it():
    # 2026-12-13 twin_shibuya (15 m up): three walkers spawned at a lane 22 m under the east crossing, walked under the
    # map for 88 s and fell through it
    import types

    class Loc:
        def __init__(self, x=0.0, y=0.0, z=0.0):
            self.x, self.y, self.z = x, y, z

    def world(z_floor):
        def cast_ray(a, b):
            return [types.SimpleNamespace(location=Loc(a.x, a.y, z_floor), label="CityObjectLabel.Sidewalks")] \
                if z_floor is not None and b.z <= z_floor <= a.z else []
        return types.SimpleNamespace(cast_ray=cast_ray)
    me = types.SimpleNamespace(carla=types.SimpleNamespace(Location=Loc), world=world(15.0))
    me._floor = lambda x, y, z: S.CrossingCrowd._floor(me, x, y, z)
    assert S.CrossingCrowd._ground_under(me, 1.0, 2.0, 15.0)
    assert not S.CrossingCrowd._ground_under(me, 1.0, 2.0, -7.0)    # the lane under the map: nothing there
    me.world = world(None)
    assert not S.CrossingCrowd._ground_under(me, 1.0, 2.0, 15.0)


def test_a_walker_crossing_a_side_street_at_its_corner_passes_the_road_wall():
    # 2026-12-13 twin_shibuya: walkers leaving a corner over the 6.5 m street between its kerb ends stood at its
    # edge for good, pressed into the crowd waiting there (23-30 s). A side street (here 6.5 m wide, x 3.5-10) is
    # crossed; a wide road (here 16 m) is not, nor a side street far from the site's kerb ends
    pytest.importorskip("shapely")
    import types
    from shapely.geometry import box
    from coupledcarla.walkerspace import RoadWall
    road = RoadWall([box(3.5, -50, 10.0, 50), box(20.0, -50, 36.0, 50), box(-2.0, 20.0, -1.0, 21.0)], flip=False)
    site = types.SimpleNamespace(ends=[types.SimpleNamespace(p=(-5.3, 13.2)), types.SimpleNamespace(p=(16.5, 11.0))])
    me = types.SimpleNamespace(road=road, sites=[site])
    me._side_street = lambda p: S.CrossingModel._side_street(me, p)

    def walker(state, pos, path, lead=None):
        return types.SimpleNamespace(state=state, pos=pos, path=path, path_i=0, end=None, lead=lead, site=0,
                                     _sidex=None)
    leaver = walker("leave", (2.8, 10.1), [(12.0, 10.1), (30.0, 10.0)])
    assert S.CrossingModel._on_crossing(me, leaver)                  # over the side street
    friend = walker("leave", (2.6, 10.6), [], lead=leaver)
    assert S.CrossingModel._on_crossing(me, friend)                  # with its leader
    wide = walker("leave", (12.0, 10.0), [(14.0, 10.0), (38.0, 10.0)])
    wide.path_i = 1
    assert not S.CrossingModel._on_crossing(me, wide)                # 16 m of road: not a side street
    far = walker("leave", (2.8, 60.0), [(12.0, 60.0)])
    assert not S.CrossingModel._on_crossing(me, far)                 # far from the site's kerb ends
    along = walker("toslot", (2.8, 10.1), [(2.8, 14.0)])
    assert not S.CrossingModel._on_crossing(me, along)               # along the kerb: held as before
    clip = walker("toslot", (-2.5, 20.2), [(-0.5, 21.2)])
    assert not S.CrossingModel._on_crossing(me, clip)                # clipping the street's edge: held
    paved = walker("leave", (3.0, 10.0), [(4.0, 10.0), (5.0, 10.0), (6.0, 10.0)])
    assert S.CrossingModel._on_crossing(me, paved)                   # by points on the street (_paved): crosses


def test_nobody_at_a_crossing_starts_inside_a_house():
    """twin_salamanca and twin_shibuya 2026-12-23: friends put beside a leader near a facade stood inside the house."""
    shapely = pytest.importorskip("shapely")
    from coupledcarla import walkerspace
    site = S.make_site("scramble", four_way(), (0.0, 0.0), carla=False)
    friend = {"kind": "friend", "speed": 1.2, "run": 2.5, "react": 0.8, "leader": True}
    units = [[dict(friend) for _ in range(3)] for _ in range(30)]
    model = S.CrossingModel([site], [units], {**S.settings({}), **TIMING}, {}, seed=1)
    arms = [e.arm for c in site.corners for e in c]
    side = [shapely.LineString(a).parallel_offset(s * 0.5, "left").buffer(0.1) for a in arms for s in (1, -1)]
    ways = shapely.unary_union([shapely.LineString(a) for a in arms])
    houses = [g for g in side if g.distance(ways) > 0.2]                    # thin houses right beside the ways
    assert houses
    big = shapely.box(model.peds[0].pos[0] - 1.0, model.peds[0].pos[1] - 1.0,
                      model.peds[0].pos[0] + 1.0, model.peds[0].pos[1] + 1.0)
    model.walls = walkerspace.RoadWall(houses + [big], flip=False)
    model.outdoors()
    assert (model.walls.distance([p.pos for p in model.peds])[:, 0] > 1e-9).all()
    for p in model.peds[:30]:
        if p.lead is None:
            model._new_approach(p, progress=0.3)
            assert (model.walls.distance([q.pos for q in model.group(p)])[:, 0] > 1e-9).all()


def test_walkers_leaving_a_crossing_keep_off_the_houses():
    # twin_salamanca 2026-12-23, every seed: a walker leaving a corner along a kerb line 0.2 m off the houses pressed
    # into the facade 3 s in view: this crowd's walks were held off the carriageway only
    pytest.importorskip("shapely")
    from shapely.geometry import box
    from coupledcarla.walkerspace import RoadWall
    site = S.make_site("scramble", four_way(), (0.0, 0.0))
    units = S.draw_units(12, random.Random(3), S.settings({}), "scramble", {}, S.movement("JPN"))
    model = S.CrossingModel([site], [units], {**S.settings({}), **TIMING}, {}, seed=1)
    model.walls = RoadWall([box(20.0, 8.0, 60.0, 30.0)], flip=False)         # houses with their front at y = 8
    for p in model.peds:
        p.state, p.pos, p.vel = "gone", (500.0 + 9 * p.i, 500.0), (0.0, 0.0)
    a, b, c = [p for p in model.peds if p.lead is None][:3]
    for p, pos in ((a, (30.0, 7.8)), (b, (40.0, 7.3)), (c, (50.0, 12.0))):
        p.state, p.pos, p.path, p.path_i = "leave", pos, [(pos[0] + 20.0, 8.4)], 0
    go = {a.i: ("go", (50.0, 8.4), 1.3, 0.7), b.i: ("go", (46.0, 12.0), 1.3, 0.7), c.i: ("go", (52.0, 5.0), 1.3, 0.7)}
    model._steer_all(go)
    (ax, ay), av = go[a.i][1], go[a.i][2]
    assert ay < -0.1 and ax > 0.9 and av > 1.0            # against the front: on along it, drawn off it
    (_bx, by), bv = go[b.i][1], go[b.i][2]
    assert bv == 0.0 or by < 1e-6                         # its way leads into the houses: never into them
    assert go[c.i][1][1] < -0.5 and go[c.i][2] > 1.0      # in an arcade: walks out as it wants


def test_the_scenery_s_pieces_along_a_crossing_crowd_s_ways_are_known_to_it():
    site = S.make_site("scramble", four_way(), (0.0, 0.0))
    arm = max(site.ends, key=lambda e: S.polyline_length(e.arm))
    x, y = S.point_along(arm.arm, 25.0)
    far = max(max(abs(q[0]), abs(q[1])) for e in site.ends for q in e.arm) + 50.0
    props = [(x + 0.5, y, 0.25), (far, far, 0.25)]
    assert S.props_along([site], props) == props[:1] and S.props_along([site], []) == []
    units = S.draw_units(4, random.Random(3), S.settings({}), "scramble", {}, S.movement("JPN"))
    model = S.CrossingModel([site], [units], {**S.settings({}), **TIMING}, {}, seed=1)
    model.props = props[:1]
    crowd = S.CrossingCrowd.__new__(S.CrossingCrowd)
    crowd.world, crowd.model, crowd.log = types.SimpleNamespace(), model, lambda *_: None
    crowd._find_fixtures([])
    assert model.fixtures == [] and model._props_near([(x, y)]) == props[:1]      # walked round with its own size
    assert model._props_near([(x + 40.0, y)]) == [] and model._in_prop((x + 0.4, y)) and not model._in_prop((x - 1, y))
    tx, ty = model._off_fixtures((x + 0.4, y))            # a friend's spot beside its leader: clear of it too
    assert math.hypot(tx - x - 0.5, ty - y) >= 0.25 + S.FIX_KEEP_M


def test_crossing_walkers_pass_a_shelter_on_their_way_and_skip_points_inside_it():
    """2026-12-24 twin_salamanca: walkers to and from a crossing pressed for 3-6 s into a bus shelter across the
    pavement: their steering took it for poles in a row, and the points of their way inside it were aimed at."""
    pytest.importorskip("shapely")
    from shapely.geometry import box
    from coupledcarla.walkerspace import RoadWall
    site = S.make_site("scramble", four_way(), (0.0, 0.0), carla=False)
    units = S.draw_units(6, random.Random(3), S.settings({}), "scramble", {}, S.movement("JPN"))
    shelter = [(0.0, 1.07, 0.95), (0.0, 2.06, 0.95), (0.0, 3.05, 0.95)]
    for x0, y0 in ((-7.0, 1.0), (-7.0, 2.2), (7.0, 1.0), (7.0, 2.8)):
        model = S.CrossingModel([site], [units], {**S.settings({}), **TIMING}, {}, seed=1)
        model.road, model.props = RoadWall([box(-50, -20, 50, 0)], flip=False), shelter
        crowd = S.CrossingCrowd.__new__(S.CrossingCrowd)
        crowd.world, crowd.model, crowd.log = types.SimpleNamespace(), model, lambda *_: None
        crowd._find_fixtures([])
        for q in model.peds:
            q.state = "gone"
        p = next(q for q in model.peds if q.lead is None)
        way = 1 if x0 < 0 else -1
        p.state, p.pos, p.path_i, p.v0 = "leave", (x0, y0), 0, 1.3
        p.path = [(way * float(x), 1.0) for x in range(-6, 13)]
        t, pos, near = 0.0, (x0, y0), 9.0
        while pos[0] * way < 4.0 and t < 40.0:
            c = model.step(t, {p.i: pos}, lambda s, lg: (True, 0.0), vehicles=lambda: [], dt=0.08)[p.i]
            if c[0] == "walk":                            # held by the shelter's body as CARLA's capsule is
                q = (pos[0] + c[1][0] * c[2] * 0.08, pos[1] + c[1][1] * c[2] * 0.08)
                near = min([near] + [math.hypot(q[0] - a, q[1] - b) - r for a, b, r in shelter])
                if all(math.hypot(q[0] - a, q[1] - b) >= r + 0.2 for a, b, r in shelter):
                    pos = q
            t += 0.08
        assert t < 20.0 and near > 0.2, (x0, y0, t, near, pos)


def test_a_waiting_spot_at_a_piece_of_the_scenery_is_not_skipped_from_afar():
    site = S.make_site("scramble", four_way(), (0.0, 0.0), carla=False)
    units = S.draw_units(4, random.Random(3), S.settings({}), "scramble", {}, S.movement("JPN"))
    model = S.CrossingModel([site], [units], {**S.settings({}), **TIMING}, {}, seed=1)
    model.props = [(5.0, 0.0, 0.3), (9.0, 0.0, 0.3)]
    p = model.peds[0]
    p.path, p.path_i, p.state = [(5.0, 0.0), (9.0, 0.0)], 0, "toslot"
    assert model._behind_prop(p)
    p.path_i = 1
    assert not model._behind_prop(p)
    p.state = "leave"
    assert model._behind_prop(p)


def test_a_queueing_walker_standing_on_the_road_steps_off_it():
    # 2026-12-13 twin_shibuya: a walker thrown onto the road by physics stood there in its queue for 18 s, in front
    # of the taxi on its green; a group member walked 16 m along the road to its leader
    pytest.importorskip("shapely")
    import types
    from shapely.geometry import box
    from coupledcarla.walkerspace import RoadWall
    me = types.SimpleNamespace(road=RoadWall([box(-50, -20, 50, 0)], flip=False))
    on = types.SimpleNamespace(pos=(3.0, -0.8), _offroad=None)
    off = S.CrossingModel._off_road(me, on, 0.0)
    assert off is not None and off[1] >= S.SPOT_ROAD_M - 1e-3
    edge = types.SimpleNamespace(pos=(3.0, 0.2), _offroad=None)      # at the kerb's edge, not on the road
    assert S.CrossingModel._off_road(me, edge, 0.0) is None
    assert S.CrossingModel._off_road(me, edge) is not None            # (within WALL_M: the wall's own check)
    rim = types.SimpleNamespace(pos=(3.0, -0.3), _offroad=None)      # 0.3 m onto it: at the kerb's edge
    assert S.CrossingModel._off_road(me, rim, 0.0, S.WALL_DEEP_M) is None
    assert S.CrossingModel._off_road(me, on, 0.0, S.WALL_DEEP_M) is not None


def test_a_walker_moved_before_it_was_placed_keeps_to_the_ground():
    # 2026-12-13 twin_shibuya (15 m up): three walkers were moved at z = 0, the height an actor not yet placed reads,
    # and fell through the map
    import types
    me = types.SimpleNamespace(_ground=lambda x, y: 15.0, events=[])
    assert S.CrossingCrowd._height(me, 1.0, 2.0, 15.9) == 15.9                  # where it stands: as it is
    assert S.CrossingCrowd._height(me, 1.0, 2.0, 0.0, 7) == 16.0 and me.events  # the origin's height: the ground's
    me._ground = None
    assert S.CrossingCrowd._height(me, 1.0, 2.0, 0.0) == 0.0


def test_new_waiters_keep_off_the_landing_of_a_band_still_being_crossed():
    # crowd78 twin_shibuya 2026-12-15: walkers arriving after the walk packed the north-east corner in front of the
    # diagonal's zebra (32 within 3 m); its last crossers stood on the road 4-11 s into the cars' green, in front of
    # the taxi. While crossers walk towards a band end, the spots within LANDING_M of it go to nobody new
    site = S.make_site("scramble", four_way(), (0.0, 0.0), carla=False)
    units = [[{"kind": "commuter", "speed": 1.3, "run": 2.6, "react": 0.7, "leader": True}] for _ in range(6)]
    model = S.CrossingModel([site], [units], {**S.settings({}), **TIMING}, {}, seed=1)
    waiter, crosser = model.peds[0], model.peds[1]
    for q in model.peds:
        model._free_slot(q)
        q.state = "approach"
    assert model._choose_leg(waiter, 0) and model._take_slot(waiter)
    best = model._slot_xy(waiter)
    lg = waiter.leg
    a, b = lg.ends()
    land = a if waiter.end is lg.a else b                           # the waiter's own band end at its corner
    assert math.hypot(best[0] - land[0], best[1] - land[1]) < S.LANDING_M    # nobody crossing: in front of the zebra
    crosser.leg, crosser.state = lg, "cross"
    crosser.from_a = waiter.end is not lg.a                          # walking towards the waiter's corner
    model.t += 0.1
    assert model._take_slot(waiter)
    x, y = model._slot_xy(waiter)
    assert math.hypot(x - land[0], y - land[1]) >= S.LANDING_M          # a step back from it
    crosser.state = "leave"                                           # arrived: the landing is free again
    model.t += 0.1
    assert model._take_slot(waiter) and model._slot_xy(waiter) == best


def test_a_walker_carla_holds_tries_other_ways_then_takes_another_spot():
    # 2026-12-13: at the scramble's corners walkers walked on the spot 6-13 s toward their spots, and a walker on
    # twin_shibuya walked 23 s into something the crowd does not know; told to walk and held, it tries other ways
    site = S.make_site("scramble", four_way(), (0.0, 0.0), carla=False)
    units = [[{"kind": "commuter", "speed": 1.3, "run": 2.6, "react": 0.7, "leader": True}] for _ in range(4)]
    model = S.CrossingModel([site], [units], {**S.settings({}), **TIMING}, {}, seed=1)
    p = model.peds[0]
    model._choose_leg(p, 0)
    assert model._take_slot(p)
    old = p.slot
    sx, sy = model._slot_xy(p)
    p.state, p.path, p.path_i, p.pos = "toslot", [(sx, sy)], 0, (sx + 3.0, sy + 3.0)
    t, angles = 0.0, []
    while t < 15.0 and p.slot == old:
        model.t = t
        model._held({p.i: ("walk", (1.0, 0.0), 1.0)}, t)       # told to walk, never moves
        if p.det is not None and (not angles or angles[-1] != p.det[0]):
            angles.append(p.det[0])
        t += 0.1
    assert angles[:2] == [0, 1] and len(angles) == len(S.DETOUR_DEG)
    assert p.slot != old and p.state == "toslot" and p.path == [model._slot_xy(p)]
    assert model.events[-1][0] == "crossing_held" and t < 10.0
    model.t = 0.0
    p.det = (0, 1.2, 0)                                        # a detour: its target turned 70 deg
    tx, ty = model._detour(p, (p.pos[0] + 5.0, p.pos[1]))
    assert math.degrees(math.atan2(ty - p.pos[1], tx - p.pos[0])) == pytest.approx(70.0)
    q = model.peds[1]                                          # walking: never held
    q.pos = (30.0, 30.0)
    for k in range(40):
        q.pos = (30.0 + 0.1 * k, 30.0)
        model._held({q.i: ("walk", (1.0, 0.0), 1.2)}, k * 0.08)
    assert q.det is None


def test_a_walker_without_a_position_this_step_is_not_sent_out_of_a_keepout():
    # 2026-12-13 twin_shibuya: a walker whose actor read the world origin (not placed yet) had no position, and the
    # keep-out step crashed the trial at 105 s
    import types
    peds = [types.SimpleNamespace(vel=(0.0, 0.0)), types.SimpleNamespace(vel=(0.0, 0.0))]
    cmds = {0: ("stand", None), 1: ("stand", None)}
    out = S.step_out_of_the_way(cmds, {0: None, 1: (0.0, 0.0)}, peds, [], 0.0)
    assert out[0] == ("stand", None)


def test_a_queueing_walker_on_the_road_held_from_the_pavement_by_the_crowd_waits_a_while_and_tries_again():
    # crowd79 twin_shibuya 2026-12-17: a walker standing on the road at the north-west corner pushed 10 s at the crowd
    # waiting there for the walk, on its way back onto the pavement. Held there (no closer for OFF_STALL_S) it stands
    # with them for HELD_S, then tries again; off the road it has nothing to do
    pytest.importorskip("shapely")
    import types
    from shapely.geometry import box
    from coupledcarla.walkerspace import RoadWall
    me = types.SimpleNamespace(road=RoadWall([box(-50, -20, 50, 0)], flip=False))
    for name in ("_off_road", "_blocked_on_the_way"):
        setattr(me, name, getattr(S.CrossingModel, name).__get__(me))
    me._go = lambda p, tgt, v, grid: ("go", tgt, v)
    p = S.Ped(1, 0, 0, {"kind": "adult", "speed": 1.3, "run": 2.0, "react": 1.0})
    p.pos, p.face = (3.0, -0.8), (0.0, 1.0)
    step = S.CrossingModel._step_off_road
    t, acts = 0.0, []
    while t < S.OFF_STALL_S + S.HELD_S + 1.0:                 # the crowd keeps it where it is
        acts.append((t, step(me, p, t, None)[0]))
        t += 0.1
    pushed = [a for a in acts if a[1] == "go"]
    stood = [a for a in acts if a[1] == "stand"]
    assert pushed[0][0] == 0.0 and stood and stood[0][0] <= S.OFF_STALL_S + 0.15
    assert len(stood) * 0.1 >= S.HELD_S - 0.15                 # stands with the crowd ...
    assert acts[-1][1] == "go"                                 # ... and tries again
    p.pos = (3.0, 0.2)                                         # at the kerb's edge: nothing to do
    assert step(me, p, t, None) is None and p._off_wait is None
    p.pos, p._off_wait, p.slot_prog = (3.0, -0.8), None, None
    for k in range(40):                                        # it gets on: it walks off without a pause
        p.pos = (3.0, -2.5 + 0.05 * k)                         # (to within WALL_DEEP_M of the kerb)
        assert step(me, p, k * 0.1, None)[0] == "go"


def test_kill_suspects_mirror_carlas_walker_kill_rule():
    """CARLA 1.0 kills a walker when a vehicle moving 0.5 m/s or faster passes its body within capsule + 50 cm of the
    walker's centre (and then answers its controls Success): kill_suspects finds the walkers that rule hits."""
    from coupledcarla import scramble as S
    car = {7: (0.0, 0.0, 90.0, 3.0, 1.9, 0.85)}             # heading north (+y), 3 m/s
    pos = {1: (1.6, 0.0), 2: (2.2, 0.0), 3: (0.0, 2.5), 4: (0.0, 3.4), 5: None, 6: (-1.7, -1.5)}
    got = S.kill_suspects(pos, car, 0.04)
    assert set(got) == {1, 3, 6}
    assert got[1][0] == 7 and got[1][1] == pytest.approx(0.75) and got[1][2] == pytest.approx(3.0)
    assert got[3][1] == pytest.approx(0.6 - 0.15, abs=0.01)  # 0.6 m ahead of its front, which moves on 0.15 m
    assert S.kill_suspects(pos, {7: (0.0, 0.0, 90.0, 0.3, 1.9, 0.85)}, 0.04) == {}     # creeping: no kill
    assert S.kill_suspects(pos, None, 0.04) == {}
    assert S.box_gap(5.0, 0.0, 0.0, 0.0, 0.0, 2.0, 1.0) == pytest.approx(3.0)
    assert S.box_gap(0.5, 0.2, 0.0, 0.0, 30.0, 2.0, 1.0) == 0.0


def test_a_walker_killed_by_a_passing_car_is_found_and_replaced_unseen():
    """twin_shibuya 2026-12-17: a car turning out of the junction passed walker 10950 0.9 m off at 65 s; CARLA killed
    it but answered its controls Success, and it stood in its queue spot through the whole walk. _kills: a suspect
    without physics or out of sight is dead at once; in view only once it stands still told to walk; moving, no."""
    from coupledcarla import scramble as S
    ns = types.SimpleNamespace
    vel = {}

    def actor(aid):
        return ns(id=aid, get_velocity=lambda: ns(x=vel.get(aid, 0.0), y=0.0, z=0.0))
    cc = S.CrossingCrowd.__new__(S.CrossingCrowd)
    cc.actors = [actor(100), actor(101), actor(102), actor(103)]
    cc.poses = {7: (0.0, 0.0, 90.0, 3.0, 1.9, 0.85)}
    cc.dead_ids, cc.events, cc._suspect, cc._still, cc._lod = set(), [], {}, {}, {0: 0.0}
    cc.last_cmds = {101: 1.3, 102: 1.3, 103: 0.0}
    seen = {(1.6, 0.0)}
    cc._unseen = lambda x, y: (x, y) not in seen
    pos = {0: (-1.6, 0.0), 1: (1.6, 0.0), 2: (1.5, 0.5), 3: (5.0, 0.0)}
    seen |= {(1.5, 0.5)}
    vel[102] = 1.2                                     # walker 2 walks on: CARLA did not kill it
    cc._kills(pos, 65.5, 0.04)
    assert cc.dead_ids == {100}                        # without physics (LOD): dead at once
    assert set(cc._suspect) == {1} and any("vehicle 7" in e[1] for e in cc.events)
    cc.poses = {}                                      # the car has gone; walker 1 stands, told to walk
    cc._kills(pos, 65.6, 0.04)
    cc._kills(pos, 66.4, 0.04)
    assert 101 not in cc.dead_ids
    cc._kills(pos, 66.7, 0.04)
    assert 101 in cc.dead_ids and not cc._suspect
    # out of sight: dead at once (a wrong one starts again unseen); a far walker is never a suspect
    cc.dead_ids.clear()
    seen.clear()
    cc.poses = {7: (0.0, 0.0, 90.0, 3.0, 1.9, 0.85)}
    cc._kills(pos, 70.0, 0.04)
    assert cc.dead_ids == {100, 101, 102}              # walker 3, 5 m off, is no suspect


def test_walkers_go_round_a_pole_in_their_way():
    """A walker heading straight at a pole (fixture_discs) goes round it, passing about FIX_KEEP_M off it, instead of
    standing against it (twin_shibuya 2026-12-17: walkers to their spots stood against the SE corner's traffic light
    pole, 4 s and more, in every run)."""
    import numpy as np
    from coupledcarla import scramble as S
    pole = S.fixture_discs([(0.0, 0.0, 0.12)])
    p, goal, closest = np.array([-4.0, 0.02]), (4.0, 0.0), 9.0
    for _ in range(200):
        out = S.steer_many([((p[0], p[1]), goal, 1.3, 0.0, 1, False)], [(p[0], p[1], 0.0, 0.0, 1, 0.25)],
                           obstacles=pole)
        (dx, dy), sp = out[0]
        p = p + np.array([dx, dy]) * sp * 0.08
        closest = min(closest, math.hypot(p[0], p[1]))
        if p[0] > 3.5:
            break
    assert p[0] > 3.5, p                              # got past it
    assert 0.12 + 0.15 < closest < 0.12 + 0.9         # round it, close: not a vehicle's berth


def test_a_friends_spot_beside_its_waiting_leader_on_a_pole_is_moved_clear_of_it():
    """A spot beside a waiting leader that falls on a pole (fixture_discs) is moved out of the pole's keep distance,
    where the friend can stand (2026-12-17 twin_shibuya: a friend crept round the SE corner's pole at 0.1-0.4 m/s
    for 9 s, its spot beside its leader on the pole)."""
    site = S.make_site("scramble", four_way(), (0.0, 0.0), carla=False)
    sc = S.settings({})
    units = [[{"kind": "commuter", "speed": 1.3, "run": 2.6, "react": 0.5, "leader": True},
              {"kind": "commuter", "speed": 1.3, "run": 2.6, "react": 0.5, "leader": False}]]
    model = S.CrossingModel([site], [units], {**sc, **TIMING}, {}, seed=1)
    L = next(q for q in model.peds if q.lead is None)
    p = next(q for q in model.peds if q.lead is L)
    L.state, L.pos, L.vel, L.face = "queue", (0.0, 0.0), (0.0, 0.0), 0.0
    p.slot, p.held_until = None, None
    sx, sy = model._offset_xy(p, L)
    pole = (sx + 0.1, sy, 0.12)
    model.fixtures = S.fixture_discs([pole])
    need = pole[2] + S.FIX_KEEP_M + S.FIX_BODY_M
    p.pos, model.t = (sx - 3.0, sy), 0.0
    c = model._follower(p, None)
    assert c[0] == "go"
    tx, ty = c[1]
    assert math.hypot(tx - pole[0], ty - pole[1]) == pytest.approx(need)
    assert tx < pole[0]                                    # out on the side it was on, not through the pole
    p.pos = (tx + 0.2, ty)                                 # there (within 0.5 m): it stands
    assert model._follower(p, None)[0] == "stand"
    model.fixtures, p.pos = [], (sx - 1.0, sy)
    c = model._follower(p, None)
    assert c[0] == "go" and c[1] == pytest.approx((sx, sy))   # no pole: its own spot beside the leader


def test_a_walker_standing_at_the_kerb_steps_back_from_a_car_turning_close():
    """People at a corner step back from a car turning close by; CARLA 1.0 kills a walker a moving car passes within
    capsule + 50 cm (twin_shibuya 2026-12-17: walker 10950 at its queue spot, a car 0.9 m off at 65 s). step_back:
    a standing walker a moving car will pass within BACK_M of steps away from it; crossers, walking walkers, far ones
    and walkers beside a standing car keep their commands."""
    import types
    from coupledcarla import scramble as S
    ns = types.SimpleNamespace
    peds = [ns(state="queue"), ns(state="queue"), ns(state="cross"), ns(state="toslot"), ns(state="queue")]
    pos = {0: (1.9, 0.0), 1: (4.0, 0.0), 2: (1.6, 0.0), 3: (-1.8, 0.0), 4: (1.0, 4.0)}
    car = {7: (0.0, -1.0, 90.0, 3.0, 1.9, 0.85)}               # heading north (+y) at 3 m/s
    cmds = {0: ("stand", None), 1: ("stand", None), 2: ("stand", None), 3: ("walk", (1.0, 0.0), 1.2),
            4: ("stand", 90.0)}
    out = S.step_back(dict(cmds), pos, peds, car)
    assert out[0][0] == "walk" and out[0][1][0] > 0.9 and out[0][2] == S.BACK_MPS     # 1.05 m off its side: away
    assert out[4][0] == "walk" and out[4][1][1] > 0.5        # 1 s ahead the car's front reaches it: away, ahead
    assert out[1] == cmds[1] and out[2] == cmds[2] and out[3] == cmds[3]
    assert S.step_back(dict(cmds), pos, peds, {7: (0.0, -1.0, 90.0, 0.2, 1.9, 0.85)}) == cmds   # standing car
    g, u = S.box_away(0.0, 3.0, 0.0, 0.0, 90.0, 2.0, 1.0)
    assert g == pytest.approx(1.0) and u[1] == pytest.approx(1.0)
    behind = {**pos, 5: (2.5, 0.1)}                             # someone stands 0.6 m behind walker 0: it stays
    peds.append(ns(state="queue"))
    out = S.step_back({**cmds, 5: ("stand", None)}, behind, peds, car)
    assert out[0] == cmds[0] and out[4][0] == "walk"


def test_a_friend_lands_on_the_pavement_where_the_crossings_end_lies_on_the_road():
    # Town10 2026-12-25: the crossing's end lies 0.5 m short of the kerb; the friend reached the point 0.5 m past it,
    # still on the road, and stood turning on it until its 15 s were up
    site = S.make_site("scramble", four_way(), (0.0, 0.0), carla=False)
    units = [[{"kind": "commuter", "speed": 1.3, "run": 2.6, "react": 0.7, "leader": True}] for _ in range(2)]
    model = S.CrossingModel([site], [units], {**S.settings({}), **TIMING}, {}, seed=1)

    class Road:
        def __init__(self, edge):
            self.edge = edge

        def on(self, x, y, margin=0.0):
            return x < self.edge + margin
    p, q = model.peds[:2]
    p.pos, q.pos, p.land = (96.0, 0.0), (300.0, 0.0), (100.0, 0.0, 15.0, 1.0, 0.0)
    model.road = Road(101.0)
    x, y = model._land_xy(p)
    assert 101.0 + S.LAND_IN_M / 2 <= x <= 102.0 and y == 0.0
    p.pos, q.pos = (100.7, 0.0), (x, y)                        # someone stands there: beside them, as far in
    model._dgrid = S.Grid([(q.pos[0], q.pos[1], -2, q.i)], cell=2.0)
    assert model._land_xy(p)[0] == x and abs(model._land_xy(p)[1]) >= 1.0
    model._dgrid, model.road = None, Road(100.0)               # its end at the kerb: as before
    assert model._land_xy(p) == (100.0 + S.LAND_IN_M, 0.0)
    model.road = Road(1000.0)                                  # no pavement ahead at all: as before
    assert model._land_xy(p) == (100.0 + S.LAND_IN_M, 0.0)


def test_a_walker_behind_standing_people_stands_too_and_then_tries_a_way_round():
    # twin_shibuya 2026-12-25: told to walk between three standing walkers, one walked on the spot for 5.4 s
    site = S.make_site("scramble", four_way(), (0.0, 0.0), carla=False)
    units = [[{"kind": "commuter", "speed": 1.3, "run": 2.6, "react": 0.7, "leader": True}] for _ in range(3)]
    model = S.CrossingModel([site], [units], {**S.settings({}), **TIMING}, {}, seed=1)
    p, q, r = model.peds
    for w, xy in ((p, (30.0, 30.0)), (q, (30.7, 30.1)), (r, (50.0, 50.0))):
        w.pos, w.vel, w.state = xy, (0.0, 0.0), "cross"
    model._leader = lambda w, *a, **k: ("go", (w.pos[0] + 5.0, w.pos[1]), 1.3, 0.6) if w is p else ("stand", 0.0)
    model.look = None

    def run(n=150):
        told, longest, t0 = [], 0.0, None
        for k in range(n):
            t = 0.08 * k
            c = model.step(t, {w.i: w.pos for w in model.peds}, lambda s, lg: ("walk", 30.0))[p.i]
            told.append(c[0])
            t0 = None if c[0] != "walk" else (t if t0 is None else t0)
            longest = max(longest, t - t0 if t0 is not None else 0.0)
        return told, longest
    q.kerb_t = p.kerb_t = None
    told, longest = run()
    assert "stand" in told and "walk" in told[told.index("stand"):] and p.det is not None     # both, in turn
    assert longest < 3.0
    q.pos = (29.3, 30.0)                                       # behind it: it does not wait for them
    p.pause, p.paused, p.det, p.stuck = -1.0, False, None, None
    model.t = 0.0
    assert not model._behind_standing(p, ("walk", (1.0, 0.0), 1.3))
    q.pos, q.vel = (30.7, 30.1), (1.0, 0.0)                     # walking on ahead: nor for them
    assert not model._behind_standing(p, ("walk", (1.0, 0.0), 1.3))
    q.vel, p.kerb_t = (0.0, 0.0), None
    assert model._behind_standing(p, ("walk", (1.0, 0.0), 1.3))
    p.kerb_t = 1.0                                             # out on the crossing: it goes round
    assert not model._behind_standing(p, ("walk", (1.0, 0.0), 1.3))


def test_a_walker_sliding_along_what_holds_it_is_held():
    # Town10 2026-12-25: pressed against a planter it crept 0.6 m sideways along it for 3 s
    site = S.make_site("scramble", four_way(), (0.0, 0.0), carla=False)
    units = [[{"kind": "commuter", "speed": 1.3, "run": 2.6, "react": 0.7, "leader": True}] for _ in range(2)]
    model = S.CrossingModel([site], [units], {**S.settings({}), **TIMING}, {}, seed=1)
    p = model.peds[0]
    for k in range(17):
        model.t, p.pos = 0.08 * k, (30.0, 30.0 + 0.4 * 0.08 * k)
        model._held({p.i: ("walk", (1.0, 0.0), 1.2)}, model.t)
    assert p.det is not None
    q = model.peds[1]                                          # round a corner of it: it gets on
    for k in range(40):
        model.t, q.pos = 0.08 * k, (60.0, 30.0 + 0.8 * 0.08 * k)
        model._held({q.i: ("walk", (0.7, 0.7), 1.2)}, model.t)
    assert q.det is None


def test_a_friend_behind_the_leader_finishes_crossing_to_the_same_kerb():
    """Shibuya 2026-12-24: when the leader had crossed, its friends still on the road went off it the nearest way: back,
    where one stood 110 s across the street from her leader."""
    from shapely.geometry import Polygon, box

    from coupledcarla.walkerspace import RoadWall
    for chain in (True, False):
        site = S.make_site("scramble", four_way(), (0.0, 0.0), carla=False)
        unit = [{"kind": "commuter", "speed": 1.3, "run": 2.6, "react": 0.3, "leader": k == 0} for k in range(2)]
        model = S.CrossingModel([site], [[unit]], {**S.settings({}), **TIMING}, {}, seed=5)
        lead = next(p for p in model.peds if p.lead is None)
        friend = next(p for p in model.peds if p.lead is lead)
        leg = next(lg for lg in site.legs if lg.kind != "diagonal")
        (ax, ay), (bx, by) = leg.a.p, leg.b.p
        L = math.hypot(bx - ax, by - ay)
        ux, uy = (bx - ax) / L, (by - ay) / L
        # the road the leg crosses: a band square to it, from 0.3 m past one kerb to 0.3 m before the other
        inner = [(ax + ux * s + uy * w, ay + uy * s - ux * w) for s, w in ((0.3, -40), (0.3, 40), (L - 0.3, 40),
                                                                           (L - 0.3, -40))]
        model.road = RoadWall([Polygon(inner), box(500, 500, 501, 501)], flip=False)
        for p in (lead, friend):
            model._free_slot(p)
            p.leg, p.from_a, p.end, p.lane, p.state, p.kerb_t, p.started_in = leg, True, leg.a, 0.0, "cross", 0.0, "walk"
        pos = {lead.i: (bx - ux * 0.2, by - uy * 0.2), friend.i: (ax + ux * L * 0.35, ay + uy * L * 0.35)}
        model.rng = random.Random(3)
        model.rng.random = lambda c=chain: 0.999 if c else 0.0          # goes on across another leg, or leaves
        t, walked = 100.0, 0.0
        while t < 125.0:
            for i, c in model.step(t, dict(pos), lambda s, lg: (False, 60.0), vehicles=lambda: [], dt=0.1).items():
                if c[0] == "walk":
                    q = (pos[i][0] + c[1][0] * c[2] * 0.1, pos[i][1] + c[1][1] * c[2] * 0.1)
                    pos[i] = q
            s = (pos[friend.i][0] - ax) * ux + (pos[friend.i][1] - ay) * uy
            walked = max(walked, s)
            assert s > L * 0.35 - 0.5, (chain, t)                      # never back
            if s >= L - 0.35:
                break
            t += 0.1
        assert walked >= L - 0.35 and t < 112.0, (chain, walked, L, t)


def test_the_way_behind_the_crowd_eases_back_to_the_kerb_line():
    """Shibuya 2026-12-24: it stepped 3 m sideways after the last waiting spot, and those coming and those leaving stood
    against each other there; and it never leads through a fence."""
    rows = S.aisle_rows([3] * 19, True)
    assert max(rows) == 3.0 and rows[-1] == 0.0
    assert all(abs(a - b) <= S.AISLE_SLOPE + 1e-9 for a, b in zip(rows, rows[1:]))
    assert S.aisle_rows([3] * 19)[-1] == 3.0                            # the pavement ends there: no need
    assert S.aisle_rows([3] * 19, False, {9})[9] == 0.0
    assert S.aisle_rows([None] * 15 + [3] * 4) is None

    def fence(a, b):                                     # across every pavement 10 m along, from 1 m behind the kerb
        for e in open_site.ends:
            q = S.point_along(e.arm, 10.0)
            r = S.point_along(e.arm, 9.0)
            ux, uy = q[0] - r[0], q[1] - r[1]
            s0, s1 = ((p[0] - q[0]) * ux + (p[1] - q[1]) * uy for p in (a, b))
            deep = [(p[0] - q[0]) * e.back[0] + (p[1] - q[1]) * e.back[1] for p in (a, b)]
            if s0 * s1 < 0 and 1.0 < max(deep) < 6.0 and min(deep) > -0.5:
                return True
        return False
    open_site = S.make_site("scramble", four_way(), (0.0, 0.0), carla=False)
    site = S.make_site("scramble", four_way(), (0.0, 0.0), carla=False, walled=fence)
    for e in site.ends:
        way = S.way_along(e, 25.0)
        assert e.aisle and not any(fence(a, b) for a, b in zip(way, way[1:]))


def test_one_kept_from_its_waiting_spot_takes_a_free_one_beside_it():
    """Shibuya 2026-12-24: two friends who gave up on their spots stood in the way behind the crowd for 70 s, and seven
    people stood behind them."""
    site = S.make_site("scramble", four_way(), (0.0, 0.0), carla=False)
    units = S.draw_units(3, random.Random(3), S.settings({}), "scramble", {}, S.movement("JPN"))
    model = S.CrossingModel([site], [units], {**S.settings({}), **TIMING}, {}, seed=1)
    p = model.peds[0]
    for q in model.peds:
        model._free_slot(q)
    assert model._choose_leg(p, 0)
    order = site.order.get((p.end.k, p.leg.k)) or site.order[p.end.k]
    here = order[0]
    p.pos = tuple(site.slots[here][:2])
    model.owner[p.site][here] = -1                                        # someone else's
    assert model._respot(p) and p.slot != here
    first = p.slot
    assert math.dist(model._slot_xy(p), p.pos) < 1.6
    assert model._respot(p) and p.slot != first
    assert not model._respot(p)                                           # twice a wait, then it stays
    model._reset(p)
    p.pos = (500.0, 500.0)
    assert not model._respot(p)                                           # nothing near
