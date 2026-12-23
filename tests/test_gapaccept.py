"""Give-way gaps judged at the conflict points (coupledcarla/gapaccept.py): the rule's numbers, the guard's steps on a
fake TraCI, and SUMO itself on a big junction (skipped without SUMO)."""
import shutil
import subprocess
import types

import pytest

from coupledcarla import gapaccept as ga

CAR = {"length": 4.45, "speed": 0.0, "accel": 2.6, "vmax": 4.85}


def _foe(foe_dist, speed=13.9, ego_exit=15.85, foe_exit=None, length=4.5):
    return {"ego_exit": ego_exit, "foe_dist": foe_dist, "foe_exit": foe_dist + 3.8 if foe_exit is None else foe_exit,
            "length": length, "speed": speed, "accel": 2.6, "vmax": speed}


def test_travel_time():
    assert ga.travel_time(0.0, 0.0, 2.6, 5.0) == 0.0
    assert ga.travel_time(5.2, 0.0, 2.6, 10.0) == pytest.approx(2.0)          # 0.5 a t^2
    assert ga.travel_time(20.0, 5.0, 2.6, 5.0) == pytest.approx(4.0)          # cruising
    assert ga.travel_time(20.0, 5.0, 2.6, 5.0, start=1.0) == pytest.approx(5.0)


def test_a_left_turn_from_the_line_needs_hcms_critical_gap():
    """TU/e junction 1202: a car turning left (45 m junction lane, 4.85 m/s curve speed) crosses the opposing lane
    10.8-15.9 m in. SUMO asked for (44.7 + 4.45) / (4.85 / 2) = 20 s; here it is the HCM's 7.1 s."""
    need = ga.travel_time(15.85 + 4.45, 0.0, 2.6, 4.85, start=ga.START_S) + ga.TIMEGAP_S
    assert need == pytest.approx(7.1, abs=0.1)
    assert not ga.gap_ok(CAR, [_foe(13.9 * 7.0)])                  # 7.0 s away: waits
    assert ga.gap_ok(CAR, [_foe(13.9 * 7.3)])                      # 7.3 s away: goes
    assert ga.gap_ok(CAR, [])


def test_vehicles_in_or_past_the_conflict_area():
    assert not ga.gap_ok(CAR, [_foe(-1.0, foe_exit=2.0)])         # in it: waits
    assert ga.gap_ok(CAR, [_foe(-9.0, foe_exit=-5.0, length=4.5)])     # its rear has left: ignored
    assert not ga.gap_ok(CAR, [dict(_foe(30.0, speed=0.0), vmax=13.9)])     # standing near its own line: may go first


def test_a_rolling_vehicle_never_finds_a_smaller_gap():
    """Once let go, a later look (it is rolling: no start-up) accepts what the first look accepted."""
    foe = _foe(13.9 * 7.3)
    assert ga.gap_ok(CAR, [foe])
    for v in (0.3, 1.0, 2.0, 4.0):
        moved = dict(foe, foe_dist=foe["foe_dist"] - 13.9 * v / 2.6)    # the foe came closer meanwhile
        assert ga.gap_ok(dict(CAR, speed=v), [dict(moved, foe_exit=moved["foe_dist"] + 3.8)])


# -- the guard on a fake TraCI ---------------------------------------------------------------------------------------
class _Conn:
    def __init__(self, frm, via, to=None):
        self.frm, self.via, self.to = frm, via, to

    def getToLane(self):
        return types.SimpleNamespace(getID=lambda: self.to)

    def getViaLaneID(self):
        return self.via

    def getFromLane(self):
        return self.frm


class _Lane:
    def __init__(self, lid, length, node=None):
        self.lid, self.length, self.node, self.out, self.inc = lid, length, node, [], []

    def getID(self):
        return self.lid

    def getLength(self):
        return self.length

    def getOutgoing(self):
        return self.out

    def getIncoming(self):
        return self.inc

    def getEdge(self):
        return types.SimpleNamespace(getToNode=lambda: self.node, getLanes=lambda: [self])


class _Node:
    def __init__(self):
        self.lanes, self.prohibits = [], set()     # (prohibitor via, prohibited via)

    def getIncoming(self):
        return [ln.getEdge() for ln in self.lanes]

    def forbids(self, c, mine):
        return (c.via, mine.via) in self.prohibits


def _junction():
    """A minor approach "w" (left turn via ":j_l") yields to the major lane "n" (via ":j_s", a crossing) and merges
    with "s" (via ":j_m", same target): SUMO gives a conflict area only for the crossing (getJunctionFoes)."""
    node = _Node()
    lanes = {k: _Lane(k, 80.0, node) for k in ("w", "n", "s")}
    lanes["s_up"] = _Lane("s_up", 200.0)
    lanes["s"].inc = [lanes["s_up"]]
    for k, via, to in (("w", ":j_l", "n_out"), ("n", ":j_s", "s_out"), ("s", ":j_m", "n_out")):
        lanes[k].out = [_Conn(lanes[k], via, to)]
        node.lanes.append(lanes[k])
    node.prohibits = {(":j_s", ":j_l"), (":j_m", ":j_l")}
    net = types.SimpleNamespace(getLane=lambda lid: lanes[lid])
    return net


class _Traci:
    def __init__(self):
        self.t = 0.0
        self.veh = {}           # vid -> dict(lane, pos, speed, mode, links)
        self.rows = {}          # vid -> getJunctionFoes rows
        self.lanes = {"w": 80.0, "n": 80.0, "s": 80.0, "s_up": 200.0, ":j_l": 45.0, ":j_s": 20.0, ":j_m": 40.0}
        self.shapes = {}        # junction lane shapes (getShape); without them the guard uses getJunctionFoes
        tr = self
        self.simulation = types.SimpleNamespace(getTime=lambda: tr.t)
        self.vehicletype = types.SimpleNamespace(getAccel=lambda t: 2.6, getMaxSpeed=lambda t: 50.0,
                                                 getLength=lambda t: 4.5)
        self.lane = types.SimpleNamespace(
            getLength=lambda lid: tr.lanes[lid], getMaxSpeed=lambda lid: 4.85,
            getShape=lambda lid: tr.shapes[lid], getWidth=lambda lid: 3.2,
            getLastStepVehicleIDs=lambda lid: [v for v, d in tr.veh.items() if d["lane"] == lid])
        self.vehicle = types.SimpleNamespace(
            getIDList=lambda: list(tr.veh), getSpeed=lambda v: tr.veh[v]["speed"],
            getLaneID=lambda v: tr.veh[v]["lane"], getLanePosition=lambda v: tr.veh[v]["pos"],
            getTypeID=lambda v: "car", getSpeedFactor=lambda v: 1.0, getAllowedSpeed=lambda v: 13.9,
            getNextLinks=lambda v: tr.veh[v]["links"], getJunctionFoes=lambda v, d: tr.rows.get(v, []),
            getSpeedMode=lambda v: tr.veh[v]["mode"], setSpeedMode=lambda v, m: tr.veh[v].update(mode=m))

    def add(self, vid, lane, pos, speed=0.0, links=()):
        self.veh[vid] = {"lane": lane, "pos": pos, "speed": speed, "mode": 31, "links": list(links)}


def _left_turner(tr):
    tr.add("ego", "w", 79.5, links=[("n_out", False, False, True, ":j_l", "m", "l", 45.0)])


def _run(g, tr, seconds):
    for _ in range(int(seconds / 0.02)):
        tr.t += 0.02
        g.step(tr.t)


def test_the_guard_lets_a_standing_car_go_into_a_gap_and_hands_it_back():
    tr = _Traci()
    _left_turner(tr)
    tr.add("far", "n", 0.0, speed=13.9, links=[("s_out", True, True, False, ":j_s", "M", "s", 20.0)])
    tr.rows["ego"] = [("far", 10.8, 80.0 + 30.0, 15.9, 80.0 + 33.8, ":j_l", ":j_s", True, False)]   # 7.9 s away
    g = ga.GapAcceptance(_junction(), tr)
    _run(g, tr, 0.6)
    assert tr.veh["ego"]["mode"] == 31                          # it has not stood STAND_S yet
    _run(g, tr, 1.0)
    assert tr.veh["ego"]["mode"] == 31 & ~ga.ROW_BIT and "ego" in g.released
    assert any(n == "gap_accepted" for n, _ in g.events)
    tr.veh["ego"].update(lane=":j_l", pos=5.0, speed=3.0)
    _run(g, tr, 0.2)
    assert "ego" in g.released                                  # in the junction: let go
    tr.veh["ego"].update(lane="n_out", pos=2.0)
    _run(g, tr, 0.2)
    assert tr.veh["ego"]["mode"] == 31 and "ego" not in g.released


def test_the_guard_waits_for_a_crossing_vehicle_near():
    tr = _Traci()
    _left_turner(tr)
    tr.add("near", "n", 40.0, speed=13.9, links=[("s_out", True, True, False, ":j_s", "M", "s", 20.0)])
    tr.rows["ego"] = [("near", 10.8, 40.0 + 30.0, 15.9, 40.0 + 33.8, ":j_l", ":j_s", True, False)]   # 5 s away
    g = ga.GapAcceptance(_junction(), tr)
    _run(g, tr, 3.0)
    assert tr.veh["ego"]["mode"] == 31 and not g.released


def test_the_guard_counts_a_merging_vehicle_sumo_gives_no_conflict_area_for():
    """TU/e junction 1246 (2026-12-05): getJunctionFoes listed only a later junction's foes for a car merging into
    the major road; let go, it made a car on that road brake at 8 m/s^2. Such a vehicle (on the foe link's lane or
    the lanes before it, bound for that link) must reach the junction after this one has left all of it."""
    tr = _Traci()
    _left_turner(tr)
    tr.rows["ego"] = [("x", 82.0, 600.0, 85.5, 604.0, ":k_5", ":k_3", False, False)]      # another junction's
    tr.add("merger", "s_up", 100.0, speed=13.9, links=[("s", True, True, False, "", "M", "s", 0.0),
                                                       ("n_out", True, True, False, ":j_m", "M", "s", 40.0)])
    g = ga.GapAcceptance(_junction(), tr)
    _run(g, tr, 3.0)                                             # 180 m away: 12.9 s; it needs 1 + 1.9 + 9.3 + 1 s
    assert tr.veh["ego"]["mode"] == 31 and not g.released
    tr.veh["merger"]["links"] = [("s", True, True, False, "", "M", "s", 0.0),            # turning off: no foe
                                 ("e_out", True, True, False, ":j_r", "M", "r", 10.0)]
    _run(g, tr, 1.0)
    assert "ego" in g.released


def test_junction_foes_are_asked_only_through_the_next_junction_and_never_at_an_unregulated_one():
    """Sydney (2026-12-23): SUMO 1.29 segfaulted on getJunctionFoes(v, 250) reaching a traffic_light_unregulated
    junction (48 <request>s for 255 links)."""
    asked = []
    for kind in ("priority", "traffic_light_unregulated"):
        tr = _Traci()
        _left_turner(tr)
        tr.add("near", "n", 40.0, speed=13.9, links=[("s_out", True, True, False, ":j_s", "M", "s", 20.0)])
        tr.vehicle.getJunctionFoes = lambda v, d, kind=kind: asked.append((kind, d)) or []
        net = _junction()
        net.getLane("w").node.getType = lambda kind=kind: kind
        g = ga.GapAcceptance(net, tr)
        _run(g, tr, 3.0)
        assert tr.veh["ego"]["mode"] == 31 and not g.released   # waits for "near" by the whole-junction rule too
    assert asked and {k for k, _ in asked} == {"priority"}
    assert max(d for _, d in asked) == pytest.approx(0.5 + 45.0 + 1.0)      # 0.5 m to the junction, 45 m through it
    asked.clear()                                               # a bicycle: never asked (SUMO 1.29 segfault)
    tr = _Traci()
    _left_turner(tr)
    tr.vehicle.getJunctionFoes = lambda v, d: asked.append(d) or []
    tr.vehicletype.getVehicleClass = lambda t: "bicycle"
    g = ga.GapAcceptance(_junction(), tr)
    _run(g, tr, 3.0)
    assert asked == [] and "ego" in g.released                  # nothing near: it goes


def test_conflict_zones_of_a_crossing_and_a_merge():
    """Where two junction lanes' paths overlap (centre lines closer than the lanes' mean width), along each."""
    m0, m1, f0, f1 = ga.conflict_zone([(0, 0), (40, 0)], [(20, -20), (20, 20)], 3.0)
    assert (m0, m1, f0, f1) == pytest.approx((17.0, 23.0, 17.0, 23.0), abs=0.6)
    m0, m1, f0, f1 = ga.conflict_zone([(0, 0), (40, 0)], [(10, -10), (20, 0), (40, 0)], 3.0)
    assert m0 == pytest.approx(20.0 - 3.0 * 2 ** 0.5, abs=0.6) and m1 == pytest.approx(40.0)
    assert f0 == pytest.approx(7.0 * 2 ** 0.5, abs=0.6)
    assert ga.conflict_zone([(0, 0), (40, 0)], [(0, 10), (40, 10)], 3.0) is None


def _merge_shapes(tr):
    """The left turn ":j_l" and ":j_m" lead into the same lane: their paths meet 16 m into ":j_l", 9.9 m into ":j_m"."""
    tr.shapes = {":j_l": [(0, 0), (45, 0)], ":j_m": [(10, -10), (20, 0), (45.9, 0)]}


def test_a_merging_vehicle_ahead_in_the_shared_lane_is_followed_not_waited_for():
    """TU/e junction 1202 (2026-12-05, refilm60): a cyclist turning right into the same road crawled 14 s through the
    25 m the left turn shares with it, and the cyclist turning left behind it waited 36 s (the followed car with it).
    Once the merging vehicle is past the point where the paths meet it is ahead in the shared lane: car following."""
    tr = _Traci()
    _merge_shapes(tr)
    _left_turner(tr)
    tr.add("slow", ":j_m", 20.0, speed=1.7, links=[("n_out", True, True, False, "", "M", "s", 0.0)])
    g = ga.GapAcceptance(_junction(), tr)
    _run(g, tr, 2.0)
    assert "ego" in g.released


def test_a_vehicle_about_to_merge_in_front_is_waited_for():
    tr = _Traci()
    _merge_shapes(tr)
    _left_turner(tr)
    tr.add("slow", ":j_m", 2.0, speed=1.7, links=[("n_out", True, True, False, "", "M", "s", 0.0)])
    g = ga.GapAcceptance(_junction(), tr)
    _run(g, tr, 2.0)
    assert not g.released and tr.veh["ego"]["mode"] == 31


def test_the_opposite_lane_beside_a_turn_is_no_conflict():
    """TU/e junction 1202: with the lanes' 3.2 m width as the conflict distance the straight on the opposite lane
    of the road a left turn goes into counted as crossing it over 40 m. Centre lines 2.8 m apart: two bodies never
    touch there (BODY_M), so a vehicle on it is not waited for."""
    tr = _Traci()
    tr.shapes = {":j_l": [(0, 0), (45, 0)], ":j_s": [(45, 2.8), (25, 2.8)]}
    _left_turner(tr)
    tr.add("beside", ":j_s", 5.0, speed=8.0, links=[("s_out", True, True, False, "", "M", "s", 0.0)])
    g = ga.GapAcceptance(_junction(), tr)
    _run(g, tr, 2.0)
    assert "ego" in g.released
    m0, m1, _, _ = ga.conflict_zone(tr.shapes[":j_l"], tr.shapes[":j_s"], 3.2)
    assert m1 - m0 > 15.0                          # what the lane width alone made of it


def test_the_guard_leaves_held_and_major_vehicles_alone():
    tr = _Traci()
    tr.add("major", "n", 79.5, links=[("s_out", True, True, False, ":j_s", "M", "s", 20.0)])
    _left_turner(tr)
    g = ga.GapAcceptance(_junction(), tr, keep={"ego"})
    _run(g, tr, 3.0)
    assert not g.released and tr.veh["ego"]["mode"] == 31 and tr.veh["major"]["mode"] == 31


# -- SUMO on a big junction ------------------------------------------------------------------------------------------
def _sumo_bins():
    sumolib = pytest.importorskip("sumolib")
    pytest.importorskip("traci")
    try:
        return sumolib.checkBinary("netconvert"), sumolib.checkBinary("sumo")
    except Exception:  # noqa: BLE001
        pytest.skip("no SUMO binaries")


def _big_junction(tmp_path):
    """A 4-arm priority junction 40 m across (OpenDRIVE- or joined-node-sized), north-south the major road, built
    like the twins' nets: no internal junctions, the twins' turn speeds."""
    netconvert, _ = _sumo_bins()
    (tmp_path / "n.nod.xml").write_text(
        '<nodes><node id="C" x="0" y="0" type="priority" radius="20"/><node id="W" x="-200" y="0"/>'
        '<node id="E" x="200" y="0"/><node id="N" x="0" y="300"/><node id="S" x="0" y="-300"/></nodes>')
    edges = "".join(f'<edge id="{a}{b}" from="{a}" to="{b}" numLanes="1" speed="{v}" priority="{p}"/>'
                    for a, b, v, p in (("W", "C", 8.33, 1), ("C", "W", 8.33, 1), ("E", "C", 8.33, 1),
                                       ("C", "E", 8.33, 1), ("N", "C", 13.9, 2), ("C", "N", 13.9, 2),
                                       ("S", "C", 13.9, 2), ("C", "S", 13.9, 2)))
    (tmp_path / "n.edg.xml").write_text(f"<edges>{edges}</edges>")
    from coupledcarla import mapbuild, netsmooth
    subprocess.run([netconvert, "-n", str(tmp_path / "n.nod.xml"), "-e", str(tmp_path / "n.edg.xml"),
                    "-o", str(tmp_path / "n.net.xml"), "--no-turnarounds", *mapbuild.NO_INTERNAL_JUNCTIONS,
                    *netsmooth.NET_ARGS], check=True, capture_output=True)
    # the left turner, and a southbound stream every 11 s on the major road
    cars = [(1 + 11 * i, f'<vehicle id="s{i}" type="car" depart="{1 + 11 * i}" departSpeed="max" departPos="0">'
                         f'<route edges="NC CS"/></vehicle>') for i in range(12)]
    cars.append((20, '<vehicle id="ego" type="car" depart="20" departPos="150" departSpeed="0">'
                     '<route edges="WC CN"/></vehicle>'))
    flows = "".join(x for _, x in sorted(cars))
    (tmp_path / "r.rou.xml").write_text(
        '<routes><vType id="car" accel="2.6" decel="3.4" emergencyDecel="8" length="4.5" carFollowModel="EIDM" '
        'tau="1.2" minGap="2" speedDev="0" jmIgnoreFoeProb="0" impatience="0"/>'
        f'{flows}</routes>')
    return tmp_path / "n.net.xml", tmp_path / "r.rou.xml"


def _run_sumo(tmp_path, use):
    net, rou = _big_junction(tmp_path)
    import sumolib
    import traci
    _, sumo = _sumo_bins()
    log = tmp_path / f"sumo{int(use)}.log"
    traci.start([sumo, "-n", str(net), "-r", str(rou), "--step-length", "0.1", "--no-step-log",
                 "--collision.check-junctions", "--collision.action", "warn", "--log", str(log)],
                label=f"gap{int(use)}")
    g = ga.GapAcceptance(sumolib.net.readNet(str(net)), traci) if use else None
    entered = None
    try:
        while traci.simulation.getTime() < 90.0:
            traci.simulationStep()
            if g is not None:
                g.step()
            if entered is None and "ego" in traci.vehicle.getIDList() and \
                    traci.vehicle.getLaneID("ego").startswith(":"):
                entered = traci.simulation.getTime()
    finally:
        traci.close()
    return entered, log.read_text()


@pytest.mark.skipif(shutil.which("sumo") is None and not __import__("os").environ.get("SUMO_HOME"),
                    reason="no SUMO")
def test_sumo_left_turn_on_a_big_junction(tmp_path):
    """SUMO's rule keeps the left turner at the line through the 11 s headways on the major road (from standstill it
    asks for (junction lane + length) / (curve speed / 2) + 1 s, about 12.5 s); judged at the crossing it goes in one
    of the first gaps, with nobody braking hard."""
    entered0, _ = _run_sumo(tmp_path, False)
    entered1, log1 = _run_sumo(tmp_path, True)
    assert entered0 is None or entered0 > 75.0
    assert entered1 is not None and entered1 < 50.0
    assert "collision" not in log1 and "emergency braking" not in log1
