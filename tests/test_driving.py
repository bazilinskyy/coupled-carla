"""Driving realism: SUMO driver parameters (drivers.py), the measures (drivecheck.py), the physics follow of SUMO
vehicles in CARLA (bridge/animate.py), SUMO vehicles braking for walkers (yielding.py) and the SUMO driver's route
helpers (sumodriver.py). No SUMO binary, no CARLA."""
import math
import sys
import types
import xml.etree.ElementTree as ET

import pytest

from coupledcarla import drivecheck, drivers


# -- drivers.py ------------------------------------------------------------------------------------------------------

def test_vtypes_sizes_and_models():
    from coupledcarla import config, traffic
    tc = dict(config.DEFAULTS["traffic"])
    root = ET.fromstring(traffic._vtypes(tc))
    types_ = {t.get("id"): t for t in root.iter("vType")}
    a2 = types_["vehicle.audi.a2"]
    assert a2.get("carFollowModel") == "EIDM" and a2.get("decel") == "3.4" and a2.get("impatience") == "0"
    assert float(a2.get("length")) == pytest.approx(3.71, abs=0.01)       # the CARLA body, not SUMO's 5 m
    bike = types_["vehicle.gazelle.omafiets"]
    assert bike.get("carFollowModel") == "EIDM"           # not Krauss: no random dawdling 50 times a second
    assert float(bike.get("length")) == pytest.approx(1.84, abs=0.01)
    bus = types_[tc["bus_type"]]
    # CARLA's bus is wider than a real one: SUMO gets its body width (drivers.BODY_WIDTH), so bodies keep apart
    assert float(bus.get("width")) == drivers.BODY_WIDTH.get(tc["bus_type"], 2.55) and bus.get("decel") == "2.0"


def test_size_attrs_unknown_blueprint():
    assert drivers.size_attrs("vehicle.nope.none", "passenger") == ""


# -- drivecheck.py -------------------------------------------------------------------------------------------------

def test_pct_and_summary():
    assert drivecheck.pct([1, 2, 3, 4], 50) == 2.5
    assert drivecheck.pct([], 50) is None
    s = drivecheck.summary([1.0, 2.0, 3.0])
    assert s["n"] == 3 and s["mean"] == 2.0 and s["max"] == 3.0


def test_fcd_stats_gap_jerk_free_speed_junction():
    st = drivecheck.FcdStats({"e_0": 13.89, ":j_0_0": 10.0}, lambda t: "bike" if "bike" in t else "car")
    for i in range(10):
        t = i * 0.1
        st.add(t, {"id": "a", "type": "car", "speed": "10", "lane": "e_0", "acceleration": str(0.1 * i),
                   "leaderID": "b", "leaderGap": "15"})
        st.add(t, {"id": "f", "type": "car", "speed": "13.89", "lane": "e_0", "acceleration": "0"})
    for i in range(70):        # 7 s standing inside a junction
        st.add(1.0 + i * 0.1, {"id": "j", "type": "car", "speed": "0", "lane": ":j_0_0"})
    st.add(8.0, {"id": "j", "type": "car", "speed": "3", "lane": "e_0"})
    r = st.result()
    assert r["car"]["time_gap_s"]["p50"] == 1.5                       # 15 m at 10 m/s
    assert r["car"]["abs_jerk"]["max"] == pytest.approx(1.0, abs=1e-6)  # 0.1 m/s^2 per 0.1 s
    assert r["car"]["free_speed_over_limit"]["p50"] == pytest.approx(1.0, abs=1e-3)
    assert r["junction_stops_over_5s"] == 1


def test_sumo_statistics_and_collisions(tmp_path):
    (tmp_path / "s.xml").write_text(
        '<statistics><vehicles loaded="10" inserted="9" running="3" waiting="0"/>'
        '<teleports total="2" jam="1" yield="1" wrongLane="0"/>'
        '<safety collisions="3" emergencyStops="0" emergencyBraking="4"/></statistics>')
    s = drivecheck.sumo_statistics(tmp_path / "s.xml")
    assert s["teleports"] == 2 and s["teleports_yield"] == 1 and s["collisions"] == 3 and s["vehicles_inserted"] == 9
    (tmp_path / "c.xml").write_text('<collisions><collision time="1.0" type="junction" collider="a" victim="b"/>'
                                    '<collision time="2.0" type="frontal" collider="c" victim="d"/></collisions>')
    c = drivecheck.collisions(tmp_path / "c.xml")
    assert c["n"] == 2 and c["by_type"] == {"junction": 1, "frontal": 1}


def test_red_light_summary_tells_late_entries_from_runners_and_faults():
    reds = [{"from": "a_0", "via": ":J_0_0", "tls": "J", "index": 0, "since_red": 0.3, "red_runner": False},
            {"from": "a_0", "via": ":J_0_0", "tls": "J", "index": 0, "since_red": 12.0, "red_runner": True},
            {"from": "a_0", "via": ":J_0_0", "tls": "J", "index": 0, "since_red": 8.0, "red_runner": False},
            {"from": "b_0", "via": ":J_1_0", "tls": "J", "index": 3, "since_red": None, "red_runner": False}]
    s = drivecheck.red_light_summary(reds)
    assert (s["n"], s["late"], s["runner"], s["other"]) == (4, 1, 1, 2)
    top = s["by_link"][0]
    assert (top["from"], top["n"], top["late"], top["runner"], top["other"]) == ("a_0", 3, 1, 1, 1)
    assert top["since_red_median"] == 8.0 and s["by_link"][1]["since_red_median"] is None


def test_collision_places_and_lane_place(tmp_path):
    p = tmp_path / "c.xml"
    p.write_text('<collisions><collision time="70.5" type="collision" lane=":J7_2_0" pos="3.2" collider="c1" '
                 'colliderType="car" victim="b1" victimType="bike"/>'
                 '<collision time="80" type="frontal" lane="e5_1" pos="10" collider="c2" victim="c3"/></collisions>')

    class Lane:
        def interpolateLanePosition(self, pos):
            return (pos * 2, 1.0)

    class Node:
        def getCoord(self):
            return (5.0, 6.0)

    class Net:
        def getLane(self, lid):
            if lid == "e5_1":
                return Lane()
            raise KeyError(lid)

        def getNode(self, nid):
            if nid == "J7":
                return Node()
            raise KeyError(nid)

    rows = drivecheck.collision_places(p, Net())
    assert rows[0]["junction"] and (rows[0]["x"], rows[0]["y"]) == (5.0, 6.0) and rows[0]["victim_type"] == "bike"
    assert (rows[1]["x"], rows[1]["y"], rows[1]["junction"]) == (20.0, 1.0, False)
    assert drivecheck.lane_place(":J7_2_0") == "J7" and drivecheck.lane_place("-12#3_1") == "-12#3"
    assert drivecheck.lane_place(":cluster_1_2_12_0") == "cluster_1_2"


def test_collision_incidents_count_a_stuck_vehicle_once():
    row = lambda t, lane, a, b: {"time": t, "lane": lane, "collider": a, "victim": b}
    rows = [row(264.1, ":J_4_0", "car1", "bike57"), row(270.6, ":J_4_0", "car2", "bike57"),
            row(322.1, ":J_4_0", "car3", "bike57"),          # 51.5 s after the one before: same incident
            row(500.0, ":J_4_0", "car4", "bike57"),          # over a minute later: a new one
            row(270.0, "e1_0", "car9", "car8")]              # elsewhere
    inc = drivecheck.collision_incidents(rows)
    assert [(i["place"], i["n"]) for i in inc] == [("J", 3), ("e1", 1), ("J", 1)]
    assert inc[0]["vehicles"] == ["bike57", "car1", "car2", "car3"]


def test_link_state_on_entry():
    links = [("out_0", True, True, False, ":j_0_0", "G", "s", 10.0), ("out2_0", False, False, True, ":j_1_0", "r",
                                                                         "l", 12.0)]
    assert drivecheck.link_state_on_entry(links, ":j_1_0") == "r" and drivecheck.is_red("r")
    assert drivecheck.link_state_on_entry(links, ":x") is None
    assert "M" not in drivecheck.TLS_STATES and "r" in drivecheck.TLS_STATES


def test_obb_overlap_and_point():
    a = (0.0, 0.0, 0.0, 2.0, 1.0)
    assert drivecheck.obb_overlap(a, (3.5, 0.0, 0.0, 2.0, 1.0))
    assert not drivecheck.obb_overlap(a, (4.5, 0.0, 0.0, 2.0, 1.0))
    assert not drivecheck.obb_overlap(a, (3.9, 0.0, 0.0, 2.0, 1.0), shrink=0.1)
    assert drivecheck.point_in_obb(1.9, 0.9, a) and not drivecheck.point_in_obb(0.0, 1.5, a)
    turned = (0.0, 0.0, 90.0, 2.0, 1.0)            # long along y
    assert drivecheck.point_in_obb(0.0, 1.9, turned) and not drivecheck.point_in_obb(1.9, 0.0, turned)


def test_frame_conflicts_and_episodes():
    veh = {"1": (0.0, 0.0, 0.0, 2.0, 1.0), "2": (3.0, 0.0, 0.0, 2.0, 1.0), "3": (50.0, 0.0, 0.0, 2.0, 1.0)}
    pairs, hits = drivecheck.frame_conflicts(veh, {"w": (50.5, 0.2)})
    assert pairs == {("1", "2")} and hits == {("3", "w")}
    assert drivecheck.episodes([(0, "a"), (5, "a"), (100, "a"), (5, "b")], gap_frames=25) == 3


def test_series_jerk_constant_accel():
    times = [i * 0.02 for i in range(200)]
    vel = [(1.0 * t, 0.0) for t in times]          # 1 m/s^2
    acc, jerk = drivecheck.series_jerk(times, vel)
    assert drivecheck.pct(acc, 50) == pytest.approx(1.0, abs=1e-6) and max(jerk) < 1e-6


# -- bridge/animate.py -----------------------------------------------------------------------------------------------

def test_follow_on_track_and_teleport():
    from coupledcarla.bridge import animate
    f = animate.follow((10.0, 0.0, 0.0), (10.0, 0.0, 0.0), 5.0, 0.0, 2.7)
    assert not f["teleport"] and f["velocity"][0] == pytest.approx(5.0) and f["velocity"][1] == pytest.approx(0.0)
    assert f["throttle"] > 0 and f["steer"] == 0.0 and f["brake"] == 0.0
    f = animate.follow((10.0, 0.3, 0.0), (10.0, 0.0, 0.0), 5.0, 0.0, 2.7)     # 0.3 m to the right (+y)
    assert f["velocity"][1] == pytest.approx(1.0) and not f["teleport"]
    f = animate.follow((10.0, 5.0, 0.0), (10.0, 0.0, 0.0), 5.0, 0.0, 2.7)
    assert f["teleport"] and math.hypot(f["velocity"][0] - 5.0, f["velocity"][1]) <= animate.MAX_CORRECTION + 1e-9
    f = animate.follow((0.0, 0.0, 40.0), (0.0, 0.0, 0.0), 5.0, 0.0, 2.7)
    assert f["teleport"]
    f = animate.follow((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 0.0, 0.0, 2.7)
    assert f["throttle"] == 0.0 and f["brake"] == 1.0


def test_follow_steers_into_turns():
    from coupledcarla.bridge import animate
    # 5 m/s on a 10 m radius: yaw rate 0.5 rad/s, wheelbase 2.7 m -> about 15 deg of front wheel
    f = animate.follow((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 5.0, math.degrees(0.5), 2.7)
    assert f["steer"] == pytest.approx(math.degrees(math.atan(0.27)) / animate.MAX_STEER_DEG, rel=1e-3)
    assert animate.yaw_rate(359.0, 1.0, 0.02) == pytest.approx(100.0)
    vx, vy = animate.velocity(2.0, 90.0)
    assert vx == pytest.approx(0.0, abs=1e-9) and vy == pytest.approx(2.0)


# -- yielding.py -----------------------------------------------------------------------------------------------------

@pytest.fixture()
def yielding(monkeypatch):
    calls = {"speed": {}, "mode": {}}
    fake = types.SimpleNamespace(
        vehicle=types.SimpleNamespace(setSpeed=lambda s, v: calls["speed"].__setitem__(s, v),
                                      slowDown=lambda s, v, d: calls["speed"].__setitem__(s, v),
                                      setSpeedMode=lambda s, m: calls["mode"].__setitem__(s, m)),
        TraCIException=RuntimeError)
    monkeypatch.setitem(sys.modules, "traci", fake)
    sys.modules.pop("coupledcarla.yielding", None)
    import coupledcarla.yielding as Y
    Y.calls = calls
    yield Y
    sys.modules.pop("coupledcarla.yielding", None)


def test_first_conflict_ahead_and_beside(yielding):
    pose = (0.0, 0.0, 0.0, 10.0, 2.2, 0.9)          # 10 m/s along +x
    assert yielding.first_conflict(pose, 0.0, [(20.0, 0.0, 0.0, 0.0)]) == pytest.approx(18.0, abs=1.0)
    assert yielding.first_conflict(pose, 0.0, [(20.0, 4.0, 0.0, 0.0)]) is None      # on the kerb, standing
    # stepping out from the kerb at 1.4 m/s towards the lane: there when the car arrives
    assert yielding.first_conflict(pose, 0.0, [(25.0, 4.0, 0.0, -1.4)]) is not None
    assert yielding.first_conflict(pose, 0.0, [(-10.0, 0.0, 0.0, 0.0)]) is None     # behind


def test_a_standing_vehicle_checks_along_its_lanes(yielding):
    # a bus halfway along a curved path through Shibuya's junction stood 200 s for the crowd waiting on the kerb
    # straight ahead of it (2026-12-01): standing, its arc is a straight line; its lanes turn away from the kerb
    pose = (0.0, 0.0, 0.0, 0.0, 5.5, 1.25)                       # standing, facing +x, front at x = 5.5
    kerb = [(13.0, 0.5, 0.0, 0.0)]                                # 7.5 m before its front, straight ahead
    assert yielding.first_conflict(pose, 0.0, kerb) is not None
    bend = yielding.along([[(5.5, 0.0), (8.0, 0.0), (10.0, 6.0)]], 0.0, 12.0)    # its lanes turn left at once
    assert bend[0][1:] == (5.5, 0.0) and bend[-1][0] == pytest.approx(8.0)       # stops where the lanes end
    assert yielding.first_conflict(pose, 0.0, kerb, path=bend) is None
    assert yielding.first_conflict(pose, 0.0, [(9.0, 3.0, 0.0, 0.0)], path=bend) is not None   # on its way


def test_a_bike_off_its_lanes_centre_checks_its_own_line(yielding):
    # crowd78 twin_shibuya 2026-12-15: SUMO's sublane model kept bike11 0.9 m right of its junction lane's centre
    # line; a walker queued 0.4 m from the bike's own line was 1.5 m from that centre line: out of the path, ridden into
    pose = (0.0, -0.9, 0.0, 1.0, 0.9, 0.35)                        # 1 m/s along +x, 0.9 m right of the centre line
    centre = yielding.along([[(0.9, 0.0), (20.0, 0.0)]], 0.0, 6.0)
    walker = [(3.0, -1.3, 0.0, 0.0)]                               # 0.4 m right of the bike's own line, standing
    assert yielding.first_conflict(pose, 0.0, walker, path=centre) is None          # the centre line misses it
    fitted = yielding.fit_path(centre, *pose[:3], pose[4])
    assert fitted[0][1:] == pytest.approx((0.9, -0.9)) and [p[0] for p in fitted] == [p[0] for p in centre]
    assert yielding.first_conflict(pose, 0.0, walker, path=fitted) is not None
    far = yielding.fit_path(centre, 0.0, -5.0, 0.0, 0.9)                            # lanes not read right: as is
    assert far == centre


def test_keepout_after_a_standoff(yielding):
    sy = yielding.SumoYield()
    pts = [(0.0, 0.0, 0.0), (1.0, 1.0, 0.0)]
    sy._block["bus"] = (0.0, pts, 2.15)
    sy.t = 3.0
    assert sy.keepout() == []                                         # not long enough yet
    sy.t = yielding.STANDOFF_S + 0.1
    assert sy.keepout() == [(pts, pytest.approx(1.85), pytest.approx(1.55), None)]   # as wide as what holds it
    sy.on_carriageway = lambda x, y: y < 0.5
    (z,) = sy.keepout()
    assert z[3] is not None and z[3](0.0, 0.0) and not z[3](0.0, 1.0)
    sy._release("bus")
    assert sy.keepout() == []


def test_creeping_by_turns_keeps_the_standoff_clock(yielding):
    # a truck edging up and stopping again by turns restarted the standoff clock each time: the walkers in its path
    # were never asked out of it and it took 48 s through Shibuya's junction, into the walk (2026-12-03)
    sync = types.SimpleNamespace(sumo2carla_ids={"truck": 70}, poses={70: (0.0, 0.0, 0.0, 0.0, 2.2, 0.9)})
    y = yielding.SumoYield(every=1)
    t = 0.0
    while t < yielding.STANDOFF_S + 1.0:
        creeping = int(t) % 2 == 0
        sync.poses = {70: (0.0, 0.0, 0.0, 0.8 if creeping else 0.0, 2.2, 0.9)}
        y.step(sync, None, [_walker(9.2 if creeping else 5.5, 0.0)])
        t += 0.02
    assert "truck" in y.held and y.keepout()


def test_a_vehicle_standing_at_its_red_asks_the_walkers_out_of_its_path_only_on_its_green(yielding):
    # the ego at Shibuya's red, 6 m before the line, sent the corner's waiting crowd stepping out of its path into
    # each other for 13 s (crowd78 twin_shibuya 2026-12-16): it waits for its light; a clock started only on its
    # green left the ego standing through the whole cut
    light = {"state": "r"}
    yielding.traci.vehicle.getNextTLS = lambda sid: [("scramble0", 3, 6.0, light["state"])]
    sync = types.SimpleNamespace(sumo2carla_ids={"ego": 70}, poses={70: (0.0, 0.0, 0.0, 0.0, 2.2, 0.9)})
    y = yielding.SumoYield(every=1)
    t = 0.0
    while t < yielding.STANDOFF_S + 1.0:
        y.step(sync, None, [_walker(5.5, 0.0)])
        t += 0.02
    assert not y.keepout() and not y.waiting()
    light["state"] = "G"               # its green, the walkers still there: asked out at once (its clock ran on)
    y.step(sync, None, [_walker(5.5, 0.0)])
    assert y.keepout() and y.waiting() == {70}
    y.keep.add("ego")                   # held by another hook (boxguard): it would not drive, nobody is asked out
    assert not y.keepout() and not y.waiting()
    y.keep.discard("ego")
    assert y.keepout() and y.waiting() == {70}


def test_a_vehicle_standing_long_for_walkers_is_logged_with_who_holds_it(yielding):
    # crowd79 twin_shibuya 2026-12-17: a bike stood 34-56 s in Shibuya's junction for two walkers waiting on its path,
    # who were never asked out of it; the log could not say why. At STANDOFF_LOG_S it is logged once per stand
    yielding.traci.vehicle.getNextTLS = lambda sid: []
    yielding.traci.vehicle.getLaneID = lambda sid: ":1465_10_0"
    sync = types.SimpleNamespace(sumo2carla_ids={"bike11": 70}, poses={70: (0.0, 0.0, 0.0, 0.0, 0.9, 0.35)})
    y = yielding.SumoYield(every=1)
    t = 0.0
    while t < yielding.STANDOFF_LOG_S + 0.5:
        y.step(sync, None, [_walker(2.5, 0.2)])
        t += 0.02
    notes = [m for n, m in y.events if n == "sumo_standoff"]
    assert len(notes) == 1 and "bike11" in notes[0] and ":1465_10_0" in notes[0] and "2.5, 0.2" in notes[0]
    assert "at its light: False" in notes[0]
    y.step(sync, None, [_walker(2.5, 9.0)])                  # it goes: the next stand is logged again
    assert "bike11" not in y._told


def test_a_participant_lagging_its_sumo_car_is_slowed_from_sumos_speed(yielding):
    # crowd79 twin_shibuya 2026-12-17: the ego's CARLA car (a smoothed copy of its SUMO car) ran 0.1 m/s faster than
    # SUMO's; each slow-down from the CARLA speed lay above SUMO's and the ego slowed 0.25 m/s^2 into two walkers
    y = yielding.SumoYield(every=2)
    yielding.traci.vehicle.getSpeed = lambda sid: 5.81
    y._command("ego_driver", 5.9, yielding.COMFORT, 0.04)
    assert yielding.calls["speed"]["ego_driver"] == pytest.approx(5.81 - yielding.COMFORT * 0.04)
    yielding.traci.vehicle.getSpeed = lambda sid: 7.0                 # SUMO's faster: from the CARLA speed as before
    y._command("ego_driver", 5.9, yielding.COMFORT, 0.04)
    assert yielding.calls["speed"]["ego_driver"] == pytest.approx(5.9 - yielding.COMFORT * 0.04)
    yielding.traci.vehicle.getSpeed = lambda sid: 5.81                # SUMO's own car: from the speed given, as before
    y._command("car6197", 5.9, yielding.COMFORT, 0.04)
    assert yielding.calls["speed"]["car6197"] == pytest.approx(5.9 - yielding.COMFORT * 0.04)


def test_creep_speed(yielding):
    # drivers roll forward through the last walkers of a crossing; a dead stop 10 m short left the walkers and the
    # vehicle waiting for each other (2026-12-03, Shibuya)
    assert yielding.creep_speed(0.0, 20.0) == yielding.CREEP_MPS
    assert yielding.creep_speed(0.0, yielding.STOP_GAP_M + yielding.CREEP_ROOM_M) is None     # close: stays
    assert 0.0 < yielding.creep_speed(1.0, yielding.STOP_GAP_M + yielding.CREEP_ROOM_M + 0.3) < 1.2
    assert yielding.creep_speed(10.0, 20.0) is None                                          # driving: brakes
    # a waiting crowd that shuffles in place is where it is: not extrapolated into the path
    pose = (0.0, 0.0, 0.0, 0.0, 2.2, 0.9)
    assert yielding.first_conflict(pose, 0.0, [(8.0, 2.6, 0.0, -0.35)]) is None


def test_braking_levels(yielding):
    a, em = yielding.braking(10.0, 50.0)
    assert (a, em) == (0.0, False)                                # far: no need yet
    a, em = yielding.braking(10.0, 25.0)
    assert 2.0 <= a <= 3.4 and not em                              # 100 / (2 * 22.5) = 2.2
    a, em = yielding.braking(14.0, 12.0)
    assert em and a == pytest.approx(min(8.0, 196 / 19.0), rel=1e-6)
    assert yielding.braking(14.0, 2.0) == (yielding.EMERGENCY, True)


class _Loc(types.SimpleNamespace):
    pass


def _walker(x, y, vx=0.0, vy=0.0):
    return types.SimpleNamespace(get_location=lambda: _Loc(x=x, y=y), get_velocity=lambda: _Loc(x=vx, y=vy))


def test_sumo_yield_brakes_holds_and_releases(yielding):
    sync = types.SimpleNamespace(sumo2carla_ids={"veh7": 70}, poses={70: (0.0, 0.0, 0.0, 12.0, 2.2, 0.9)})
    y = yielding.SumoYield(every=1)
    y.step(sync, None, [_walker(20.0, 0.0)])
    assert yielding.calls["speed"]["veh7"] < 12.0 and "veh7" in y.held
    assert yielding.calls["mode"].get("veh7") == 27                 # 144 / (2 * 15.3) = 4.7 > 3.4: emergency
    assert any(n == "sumo_emergency_stop" for n, _ in y.events)
    sync.poses = {70: (0.0, 0.0, 0.0, 0.0, 2.2, 0.9)}                # stopped; walker 7 m ahead of its front
    y.step(sync, None, [_walker(9.2, 0.0)])
    assert yielding.calls["speed"]["veh7"] == yielding.CREEP_MPS     # edges up towards it, as drivers do
    assert any(n == "sumo_creeps" for n, _ in y.events) and "veh7" in y.held
    y.step(sync, None, [_walker(5.5, 0.0)])                          # 3.3 m ahead of its front: stays
    assert yielding.calls["speed"]["veh7"] == 0.0
    for _ in range(int(yielding.CLEAR_S / 0.02) + 2):              # walker gone: released after CLEAR_S
        y.step(sync, None, [_walker(20.0, 30.0)])
    assert yielding.calls["speed"]["veh7"] == -1 and yielding.calls["mode"]["veh7"] == 31 and not y.held


def test_sumo_yield_ignores_a_walker_never_placed(yielding):
    """A walker CARLA reports at exactly (0, 0, 0) (its transform never took; on a twin the origin is the map's
    centre: Shibuya's scramble box) holds no car driving over it."""
    sync = types.SimpleNamespace(sumo2carla_ids={"veh7": 70}, poses={70: (-6.0, 0.0, 0.0, 0.0, 2.2, 0.9)})
    y = yielding.SumoYield(every=1)
    origin = types.SimpleNamespace(get_location=lambda: _Loc(x=0.0, y=0.0, z=0.0),
                                   get_velocity=lambda: _Loc(x=0.0, y=0.0))
    y.step(sync, None, [origin])
    assert "veh7" not in y.held
    y.step(sync, None, [_walker(0.0, 0.0)])       # a walker there (with a height) still holds it
    assert "veh7" in y.held


def test_sumo_yield_releases_cars_that_leave_carla(yielding):
    sync = types.SimpleNamespace(sumo2carla_ids={"veh7": 70}, poses={70: (0.0, 0.0, 0.0, 5.0, 2.2, 0.9)})
    y = yielding.SumoYield(every=1)
    y.step(sync, None, [_walker(8.0, 0.3)])
    assert "veh7" in y.held
    sync.sumo2carla_ids, sync.poses = {}, {}
    y.step(sync, None, [_walker(8.0, 0.3)])
    assert yielding.calls["speed"]["veh7"] == -1 and not y.held


# -- sumodriver.py ---------------------------------------------------------------------------------------------------

class _Edge:
    def __init__(self, eid, length=100.0, to=(0.0, 0.0)):
        self.eid, self.length, self.to = eid, length, to

    def getID(self):
        return self.eid

    def getLength(self):
        return self.length

    def getFunction(self):
        return ""

    def allows(self, vclass):
        return True

    def getToNode(self):
        return types.SimpleNamespace(getCoord=lambda: self.to)


class _Lane:
    def __init__(self, edge, shape, allow=True):
        self.edge, self.shape, self.allow = edge, shape, allow

    def getShape(self):
        return self.shape

    def getEdge(self):
        return self.edge

    def allows(self, vclass):
        return self.allow

    def getClosestLanePosAndDist(self, p):
        (x0, y0), (x1, y1) = self.shape[0], self.shape[-1]
        L = math.hypot(x1 - x0, y1 - y0)
        u = max(0.0, min(L, ((p[0] - x0) * (x1 - x0) + (p[1] - y0) * (y1 - y0)) / L))
        return u, 0.0


def test_lane_heading_and_pick_lane(monkeypatch):
    sd = pytest.importorskip("coupledcarla.sumodriver")
    east = _Lane(_Edge("e"), [(0.0, 0.0), (100.0, 0.0)])
    west = _Lane(_Edge("-e"), [(100.0, 3.0), (0.0, 3.0)])
    north = _Lane(_Edge("n"), [(0.0, 0.0), (0.0, 100.0)])     # SUMO north = CARLA yaw -90
    assert sd.lane_heading(east, 10.0) == pytest.approx(0.0)
    assert abs(sd.lane_heading(west, 10.0)) == pytest.approx(180.0)
    assert sd.lane_heading(north, 10.0) == pytest.approx(-90.0)
    net = types.SimpleNamespace(getNeighboringLanes=lambda x, y, r: [(west, 1.0), (east, 2.0), (north, 5.0)])
    lane, pos = sd.pick_lane(net, 50.0, 1.0, yaw=0.0)
    assert lane is east and pos == pytest.approx(50.0)
    assert sd.pick_lane(net, 50.0, 1.0, yaw=180.0)[0] is west
    assert sd.pick_lane(net, 50.0, 1.0)[0] is west               # no heading: the nearest
    assert sd.sumo_xy((10.0, 20.0), 1.0, 2.0) == (11.0, 18.0)


def test_plan_route_and_random_destination():
    sd = pytest.importorskip("coupledcarla.sumodriver")
    import random
    a, b, c = _Edge("a", to=(0, 0)), _Edge("b", to=(800, 0)), _Edge("c", to=(900, 0))
    paths = {("a", "b"): [a, b], ("b", "c"): [b, c], ("a", "c"): [a, b, c]}
    net = types.SimpleNamespace(getShortestPath=lambda f, t, vClass=None: (paths.get((f.getID(), t.getID())), 1.0),
                                getEdges=lambda: [a, b, c])
    assert sd.plan_route(net, a, [b, c]) == ["a", "b", "c"]
    assert sd.plan_route(net, b, [a]) is None
    assert sd.random_destination(net, a, random.Random(1)) == ["a", "b", "c"]


def test_drivable_lane_skips_a_dead_end():
    sd = pytest.importorskip("coupledcarla.sumodriver")
    import random
    dead, a, b, c = _Edge("dead", to=(0, 0)), _Edge("a", to=(0, 0)), _Edge("b", to=(800, 0)), _Edge("c", to=(900, 0))
    paths = {("a", "b"): [a, b], ("a", "c"): [a, b, c], ("b", "c"): [b, c]}
    net = types.SimpleNamespace(getShortestPath=lambda f, t, vClass=None: (paths.get((f.getID(), t.getID())), 1.0),
                                getEdges=lambda: [dead, a, b, c])
    near = _Lane(dead, [(0.0, 0.0), (16.0, 0.0)])          # nearest, but no way on from it
    far = _Lane(a, [(0.0, 30.0), (100.0, 30.0)])
    net.getNeighboringLanes = lambda x, y, r: [(near, 1.0), (far, 30.0)]
    assert sd.random_destination(net, dead, random.Random(1)) is None
    lane, pos, route = sd.drivable_lane(net, 5.0, 1.0, random.Random(1), yaw=0.0)
    assert lane is far and route == ["a", "b", "c"]
    net.getNeighboringLanes = lambda x, y, r: [(near, 1.0)]
    assert sd.drivable_lane(net, 5.0, 1.0, random.Random(1)) is None

def test_a_bike_participant_rides_as_a_sumo_cyclist():
    """A participant on a bicycle blueprint gets SUMO's bicycle class: its start lane, via lanes and routes are the
    ones bikes may use (the contraflow bike lane of a one-way canal street, not the car lane), a car keeps passenger."""
    from coupledcarla import drivers as dv
    for bp in ("vehicle.gazelle.omafiets", "vehicle.bh.crossbike", "vehicle.diamondback.century"):
        assert dv.vehicle_class(bp) == "bicycle"
    for bp in ("vehicle.tesla.model3", "vehicle.yamaha.yzf", "vehicle.vespa.zx125", "vehicle.kawasaki.ninja", ""):
        assert dv.vehicle_class(bp) == "passenger"
    sd = pytest.importorskip("coupledcarla.sumodriver")     # its lane picking (the module needs carla)

    class Lane(_Lane):
        def __init__(self, edge, shape, classes):
            super().__init__(edge, shape)
            self.classes = classes

        def allows(self, vclass):
            return vclass in self.classes

    cars = Lane(_Edge("e"), [(0.0, 0.0), (100.0, 0.0)], {"passenger", "bicycle"})
    contra = Lane(_Edge("-e"), [(100.0, 3.0), (0.0, 3.0)], {"bicycle"})     # bikes only, the other way
    net = types.SimpleNamespace(getNeighboringLanes=lambda x, y, r: [(contra, 1.0), (cars, 2.0)])
    assert sd.pick_lane(net, 50.0, 2.0, yaw=180.0) is None                  # a car has no lane that way
    assert sd.pick_lane(net, 50.0, 2.0, yaw=180.0, vclass="bicycle")[0] is contra


# -- pedsignals.py ---------------------------------------------------------------------------------------------------

def test_crossing_links_and_all_red():
    from coupledcarla import pedsignals as P
    # a crossing along y at x = 0 (from (0, -5) to (0, 5)); traffic along +x stops at (-3, 2); traffic along y
    # (parallel to the crossing) stops at (2, -8); a far stop line at (60, 0)
    links = [("J", 0, (-3.0, 2.0), (1.0, 0.0)), ("J", 1, (2.0, -8.0), (0.0, 1.0)), ("K", 0, (60.0, 0.0), (1.0, 0.0))]
    ctl = P.crossing_links(links, (0.0, -5.0), (0.0, 5.0))
    assert ctl == [("J", 0)]
    assert P.all_red({"J": "rG"}, ctl) and not P.all_red({"J": "Gr"}, ctl) and not P.all_red({"J": "yr"}, ctl)
    sig = P.PedSignals(links, lambda tls: {"J": "rG"}[tls])
    assert sig.may_cross((0.0, -5.0), (0.0, 5.0)) is True
    assert sig.may_cross((100.0, -5.0), (100.0, 5.0)) is None          # no signal near


def test_scramble_programs(tmp_path):
    from coupledcarla import pedsignals as P
    programs = {"J": {"0": [(30.0, "GGrr"), (3.0, "yyrr"), (30.0, "rrGg")]}}
    assert P.scramble_programs(programs, ["J"], tmp_path / "s.add.xml", seconds=25) == 1
    root = ET.parse(tmp_path / "s.add.xml").getroot()
    states = [(p.get("duration"), p.get("state")) for p in root.iter("phase")]
    assert states[-1] == ("25", "rrrr") and root.find("tlLogic").get("id") == "J"
    assert states[-2] == ("3", "rryy") and len(states) == 5            # amber first for the streams still green


def test_tls_programs_read_a_net_sumolib_failed_on(tmp_path):
    # a <param> before the first tlLogic (our nets have them on edges) made sumolib's readNet(withPrograms=True)
    # raise AttributeError '_currentProgram': scramble crossings were off
    from coupledcarla import pedsignals as P
    net = tmp_path / "n.net.xml"
    net.write_text('<net><edge id="a" from="A" to="J"><param key="origId" value="7"/>'
                   '<lane id="a_0" index="0" length="10" shape="0,0 10,0"/></edge>'
                   '<tlLogic id="J" type="static" programID="0" offset="0"><param key="x" value="y"/>'
                   '<phase duration="30" state="Gr"/><phase duration="3" state="yr"/></tlLogic>'
                   '<tlLogic id="J" type="static" programID="night" offset="0"><phase duration="60" state="rG"/>'
                   '</tlLogic><junction id="J" type="traffic_light" x="10" y="0" incLanes="a_0" intLanes=""/></net>')
    progs = P.tls_programs(net)
    assert progs == {"J": {"0": [(30.0, "Gr"), (3.0, "yr")], "night": [(60.0, "rG")]}}
    assert P.scramble_programs(progs, ["J", "K"], tmp_path / "s.add.xml", seconds=20) == 2
    ids = [(t.get("id"), t.get("programID")) for t in ET.parse(tmp_path / "s.add.xml").getroot().iter("tlLogic")]
    assert ids == [("J", "0_scramble"), ("J", "night_scramble")]


def test_scramble_points(tmp_path):
    from coupledcarla import pedsignals as P
    (tmp_path / "map.osm").write_text(
        '<osm><node id="1" lat="35.0" lon="139.0"><tag k="crossing:scramble" v="yes"/></node>'
        '<node id="2" lat="35.1" lon="139.1"/><node id="3" lat="35.2" lon="139.2"/>'
        '<way id="9"><nd ref="2"/><nd ref="3"/><tag k="crossing:scramble" v="yes"/></way></osm>')
    assert sorted(P.scramble_points(tmp_path / "map.osm")) == [(35.0, 139.0), (35.1, 139.1), (35.2, 139.2)]
    assert P.scramble_points(tmp_path / "missing.osm") == []


def test_crowd_walker_blocked_by_standing_car():
    from coupledcarla import crowdpeds
    poses = {1: (10.0, 0.0, 0.0, 0.0, 2.3, 0.9)}       # a car along +x centred at x = 10
    assert crowdpeds.blocked(12.4, 0.0, poses)           # just ahead of its bumper (within the margin)
    assert not crowdpeds.blocked(13.0, 0.0, poses) and not crowdpeds.blocked(10.0, 1.5, poses)
    assert not crowdpeds.blocked(0.0, 0.0, None)


# -- film.py: the follow camera's colliding boom ---------------------------------------------------------------------

def test_boom_share_pulls_in_at_once_and_out_smoothly():
    film = pytest.importorskip("coupledcarla.film")
    full = 9.0
    assert film.boom_share(None, [], full, 0.02, 0.6) == 1.0
    k = film.boom_share(1.0, [5.0], full, 0.02, 0.6)                   # a bus 5 m from the pivot
    assert k == pytest.approx((5.0 - film.BOOM_MARGIN) / full)
    assert film.boom_share(k, [1.9], full, 0.02, 0.6) == pytest.approx(film.BOOM_MIN / full)   # not shorter ...
    # ... where it fits in front of the hit; else just in front of it, never in it (a minibus beside the taxi)
    assert film.boom_share(k, [0.5], full, 0.02, 0.6) * full == pytest.approx(0.5 - film.BOOM_NEAR)
    assert film.boom_share(k, [0.2], full, 0.02, 0.6) == 0.0
    k2 = film.boom_share(k, [], full, 0.02, 0.6)                        # clear again: lets out gradually
    assert k < k2 < 1.0


def test_steady_yaw_hides_flips():
    from coupledcarla.bridge import animate
    assert animate.steady_yaw(None, 90.0, 5.0) == 90.0
    assert animate.steady_yaw(57.0, -144.0, 8.0) == 57.0        # flipped round: keep the heading
    assert animate.steady_yaw(57.0, 60.0, 8.0) == 60.0          # a turn
    assert animate.steady_yaw(57.0, -144.0, 0.0) == -144.0      # standing: SUMO's (it may just have been placed)


def test_lane_path_follows_sumos_next_links(yielding, monkeypatch):
    # getNextLinks gives (lane, hasPrio, isOpen, hasFoe, approachedInternal, state, direction, length): lk[1] read as
    # the internal lane asked SUMO for lane 'True' and the path fell back to the straight arc (2026-12-02)
    import sys
    import types
    helper = types.ModuleType("bridge_helper")         # the real one needs carla
    helper.BridgeHelper = types.SimpleNamespace(offset=(0.0, 0.0))
    monkeypatch.setitem(sys.modules, "coupledcarla.bridge.sumo_integration.bridge_helper", helper)
    shapes = {"a_0": [(0.0, 0.0), (10.0, 0.0)], ":j_0_0": [(10.0, 0.0), (14.0, 4.0)], "b_0": [(14.0, 4.0), (14.0, 30.0)]}
    asked = []

    def shape(ln):
        asked.append(ln)
        return shapes[ln]
    yielding.traci.vehicle.getLaneID = lambda s: "a_0"
    yielding.traci.vehicle.getLanePosition = lambda s: 2.0
    yielding.traci.vehicle.getNextLinks = lambda s: [("b_0", True, True, False, ":j_0_0", "G", "l", 4.0)]
    yielding.traci.lane = types.SimpleNamespace(getShape=shape, getLength=lambda ln: {"a_0": 10.0, ":j_0_0": 5.7, "b_0": 26.0}[ln],
                                                getLinks=lambda ln: [])
    sy = yielding.SumoYield()
    path = sy._lane_path("v1", 20.0)
    assert asked == ["a_0", ":j_0_0", "b_0"]
    assert path is not None and path[-1][2] < -1.0          # turned with the lanes (CARLA y = -SUMO y)


def test_a_standing_vehicle_is_shown_along_its_lane():
    # SUMO keeps a stopped vehicle's last heading: a van that finished a lane change sideways while standing kept the
    # change's angle, 27 deg across its lane, and a car in the next lane drove into its nose (2026-12-03, Shibuya)
    from coupledcarla.bridge import animate as A
    east = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0)]          # SUMO: east 10 m, then north
    assert A.lane_yaw(east, 4.0) == pytest.approx(0.0)
    assert A.lane_yaw(east, 15.0) == pytest.approx(-90.0)   # north in SUMO is -y in CARLA
    assert A.lane_yaw(east, 99.0) == pytest.approx(-90.0)   # past the end: its last piece
    assert A.lane_yaw([(1.0, 1.0)], 0.0) is None
    assert A.STANDING_YAW_DEG < 27.0 < A.STANDING_YAW_MAX


def test_a_standing_vehicle_on_a_junction_lane_keeps_sumos_heading():
    # SUMO heads a vehicle along its body's chord (front to back over its lanes); the lane's heading at the front of a
    # bus standing on a curved junction lane was 23 deg off that and turned the bus about its front bumper each time it
    # stopped, its rear sweeping the waiting crowd (2026-12-05, Shibuya, :1466_3_0: 13 walkers tipped over)
    from coupledcarla.bridge import animate as A
    assert A.standing_lane_yaw(-61.0, ":1466_3_0", -38.0) is None              # SUMO's own heading stays
    assert A.standing_lane_yaw(27.0, "e_1", 0.0) == pytest.approx(0.0)          # the sideways lane change: along it
    assert A.standing_lane_yaw(1.0, "e_1", 0.0) is None                          # close enough already
    assert A.standing_lane_yaw(90.0, "e_1", 0.0) is None                         # a U-turn on the spot: SUMO's
    # on a curved normal lane the chord under the body, not the heading at the front
    assert A.standing_lane_yaw(-61.0, "e_1", -38.0, chord=-60.0) is None
    assert A.standing_lane_yaw(-30.0, "e_1", -38.0, chord=-60.0) == pytest.approx(-60.0)
    assert A.standing_lane_yaw(5.0, None, 0.0) is None


def test_arrival_release_times_a_car_to_its_red():
    from coupledcarla import egostart as sd
    # 105 m from standstill at 2.6 / 3.4 m/s2 up to 13.9 m/s: 5.3 s up, 28.4 m braking 4.1 s, the rest cruising
    t = sd.drive_time(105.0, 13.9, 2.6, 3.4)
    assert t == pytest.approx(13.9 / 2.6 + (105 - 13.9 ** 2 / 5.2 - 13.9 ** 2 / 6.8) / 13.9 + 13.9 / 3.4)
    short = sd.drive_time(10.0, 13.9, 2.6, 3.4)            # never reaches the lanes' speed
    vp = math.sqrt(2 * 10.0 * 2.6 * 3.4 / 6.0)
    assert short == pytest.approx(vp / 2.6 + vp / 3.4)
    assert sd.drive_time(0.0, 13.9, 2.6, 3.4) == 0.0
    # Shibuya's declared programme (link 0 on the east-west stage): walk 37, flash 10, clear 4, EW 44 + 3 amber + 3,
    # NS 33 + 3 + 3; at t = 0 the walk has run 11 s (offset 129: it ends at 26 s)
    phases = [(37, "r"), (10, "r"), (4, "r"), (44, "G"), (3, "y"), (3, "r"), (33, "r"), (3, "r"), (3, "r")]
    on = sd.red_onsets(phases, 0, 26.0, 0.0, [0], horizon=300)
    assert on == [87.0, 227.0]                              # after the amber of each east-west green
    assert sd.red_onsets(phases, 0, 26.0, 0.0, [], horizon=300) == []
    rel = sd.arrival_release(on, t, 3.0, 0.0)
    assert rel[1] == 87.0 and rel[0] == pytest.approx(90.0 - t)
    assert sd.arrival_release(on, t, 3.0, 80.0)[1] == 227.0     # too late for the first: the next red
    assert sd.arrival_release(on, t, 3.0, 1000.0) is None


def test_stop_hold_keeps_a_car_still_at_its_red():
    from coupledcarla import egostart as sd
    # SUMO rolled the Shibuya taxi on at 0.13 m/s for 3.5 s after its stop (2026-12-12): held from the stop instead
    assert sd.stop_hold("r", 0.5, 0.13, False) == "hold"
    assert sd.stop_hold("r", 0.5, 0.13, True) is None          # held: stays held while red
    assert sd.stop_hold("y", 1.0, 0.0, False) == "hold"
    assert sd.stop_hold("G", 0.2, 0.0, True) == "release"      # its green: drives on
    assert sd.stop_hold("g", 0.2, 0.0, False) is None
    assert sd.stop_hold("r", 5.8, 0.14, False) == "hold"       # SUMO's stop before the light's position
    assert sd.stop_hold("r", 5.8, 0.14, False, leader=True) is None   # in a queue: closes up
    assert sd.stop_hold("r", 12.0, 0.0, False) is None         # stopped further back: car-following
    assert sd.stop_hold("r", 0.5, 4.0, False) is None          # still braking towards the line
    assert sd.stop_hold(None, None, 0.0, True) == "release"    # past the light (or none ahead)


def test_walkers_sidestepping_on_the_pavement_do_not_stop_a_car(yielding):
    # 2026-12-12 twin_shibuya: two pairs passing on the pavement sidestepped at 1.3 m/s towards the road; the taxi
    # beside them predicted them 4 s on in its lane and stood 8 s. Their velocity is smoothed over VELOCITY_S
    sync = types.SimpleNamespace(sumo2carla_ids={"taxi": 70}, poses={70: (0.0, 0.0, 0.0, 6.0, 2.3, 0.9)})

    def walker(i, x, y, vx, vy):
        w = _walker(x, y, vx, vy)
        w.id = i
        return w
    y = yielding.SumoYield(every=1)
    t = 0.0
    while t < 4.0:                     # 3.6 m beside its lane, walking along it, then sidestepping 0.4 s each way
        vy = 0.0 if t < 1.0 else (-1.3 if int(t / 0.4) % 2 == 0 else 1.3)
        y.step(sync, None, [walker(5, 14.0, 3.6, 1.0, vy)])
        assert "taxi" not in y.held, t
        t += 0.02
    y2 = yielding.SumoYield(every=1)
    t = 0.0
    while t < 1.5 and "taxi" not in y2.held:    # one heading for the road at the same place: held within 1.5 s
        y2.step(sync, None, [walker(6, 14.0, 3.6, 0.0, -1.3)])
        t += 0.02
    assert "taxi" in y2.held
    assert yielding.walker_velocity(None, (1.0, 0.0), 0.04) == (1.0, 0.0)


def test_a_car_released_on_its_green_still_waits_for_walkers_in_its_path(yielding):
    # the driver's release at its green (setSpeed -1, sumodriver._stop_at_red) must not drive it into walkers still
    # finishing their crossing in its path: the yielding hook holds it again at its next look and lets it go only
    # once the path has been clear for CLEAR_S (2026-12-13 twin_shibuya, the taxi at Shibuya's east crossing)
    sync = types.SimpleNamespace(sumo2carla_ids={"ego": 70}, poses={70: (0.0, 0.0, 0.0, 0.0, 2.3, 0.9)})
    y = yielding.SumoYield(every=1)
    y.step(sync, None, [_walker(4.5, 0.0)])                        # a walker 2.2 m in front of its bumper
    assert "ego" in y.held and yielding.calls["speed"]["ego"] == 0.0
    yielding.calls["speed"]["ego"] = -1.0                           # its light turns green: the driver lets go
    y.step(sync, None, [_walker(4.5, 0.6)])                         # the walker still crossing in front of it
    assert yielding.calls["speed"]["ego"] == 0.0 and "ego" in y.held
    for _ in range(int(yielding.CLEAR_S / 0.02) - 5):              # walker across, but not clear for CLEAR_S yet
        y.step(sync, None, [_walker(4.5, 6.0)])
    assert yielding.calls["speed"]["ego"] != -1.0
    for _ in range(10):
        y.step(sync, None, [_walker(4.5, 6.0)])
    assert yielding.calls["speed"]["ego"] == -1 and not y.held


def test_walkers_standing_on_the_kerb_beside_a_turn_do_not_hold_a_car(yielding):
    # 2026-12-13 twin_shibuya: the taxi, released on its green, stood to the clip's end for the next walk's crowd
    # waiting on the kerb beside its left turn. Off the carriageway and not on it within ONTO_S: in no car's way;
    # on the carriageway, or stepping onto it, still in it
    sync = types.SimpleNamespace(sumo2carla_ids={"taxi": 70}, poses={70: (0.0, 0.0, 0.0, 0.0, 2.3, 0.9)})

    def walker(i, x, y, vx=0.0, vy=0.0):
        w = _walker(x, y, vx, vy)
        w.id = i
        return w
    kerb_y = 1.2                                               # the carriageway ends 1.2 m beside the car's centre
    y = yielding.SumoYield(every=1)
    y.on_carriageway = lambda x, yy: abs(yy) < kerb_y
    for _ in range(10):                                        # on the kerb, 1.4 m off its centre line, 6 m ahead
        y.step(sync, None, [walker(1, 8.5, 1.4)])
    assert "taxi" not in y.held
    y2 = yielding.SumoYield(every=1)
    y2.on_carriageway = lambda x, yy: abs(yy) < kerb_y
    for _ in range(10):                                        # the same, standing on the carriageway's edge
        y2.step(sync, None, [walker(2, 8.5, 1.0)])
    assert "taxi" in y2.held
    y3 = yielding.SumoYield(every=1)
    y3.on_carriageway = lambda x, yy: abs(yy) < kerb_y
    y3.step(sync, None, [walker(3, 8.5, 1.7, 0.0, -0.8)])       # stepping off the kerb towards its path
    assert "taxi" in y3.held
    y4 = yielding.SumoYield(every=1)                           # no carriageway known: every walker counts
    for _ in range(10):
        y4.step(sync, None, [walker(4, 8.5, 1.4)])
    assert "taxi" in y4.held


def test_walkers_walking_along_the_pavement_beside_a_car_do_not_hold_it(yielding):
    # 2026-12-13 twin_shibuya: the taxi's corridor (half its width + CORRIDOR_M) reached 0.6-0.9 m onto the
    # pavement beside its kerb lane; people walking along the kerb at 0.5-1.6 m/s held it through its whole green.
    # The corridor ends at the carriageway's edge
    sync = types.SimpleNamespace(sumo2carla_ids={"taxi": 70}, poses={70: (0.0, 0.0, 0.0, 0.0, 2.3, 0.9)})

    def walker(i, x, y, vx=0.0, vy=0.0):
        w = _walker(x, y, vx, vy)
        w.id = i
        return w
    kerb_y = 1.2
    y = yielding.SumoYield(every=1)
    y.on_carriageway = lambda x, yy: abs(yy) < kerb_y
    for k in range(60):                                        # along the kerb, 1.5 m off the car's centre line
        y.step(sync, None, [walker(1, 4.0 + 1.3 * 0.02 * k, 1.5, 1.3, -0.05), walker(2, 9.0, 1.35, -1.0, 0.0)])
    assert "taxi" not in y.held
    on = lambda x, yy: abs(yy) < kerb_y                        # first_conflict: the same walker, with and without
    assert yielding.first_conflict((0.0, 0.0, 0.0, 0.0, 2.3, 0.9), 0.0, [(6.0, 1.45, 0.3, 0.0)]) is not None
    assert yielding.first_conflict((0.0, 0.0, 0.0, 0.0, 2.3, 0.9), 0.0, [(6.0, 1.45, 0.3, 0.0)], on_road=on) is None
    assert yielding.first_conflict((0.0, 0.0, 0.0, 0.0, 2.3, 0.9), 0.0, [(6.0, 1.0, 0.0, 0.0)], on_road=on) is not None
    curb = lambda x, yy: abs(yy) < 1.0                         # a car cutting a corner: its own sweep over the kerb
    pose = (0.0, 0.0, 0.0, 0.0, 2.3, 0.9)
    assert yielding.first_conflict(pose, 0.0, [(6.0, 1.1, 0.0, 0.0)], on_road=curb) is not None


def test_a_bike_participant_keeps_the_cyclists_side_space_in_sumo():
    from coupledcarla.drivers import BIKE_SIDE_M, ego_width
    assert abs(ego_width("bicycle", 0.62) - (0.62 + 2 * BIKE_SIDE_M)) < 1e-9     # cars pass it at a distance
    assert abs(ego_width("passenger", 1.9) - 1.9) < 1e-9 and ego_width("passenger", 2.6) == 2.1


def test_the_sumo_driver_starts_on_a_lane_it_may_use_when_its_spawn_lane_runs_the_other_way():
    # lyon_night_rain 2026-12-13: CARLA's spawn lane ran against a one-way street (its other side a bus lane), no
    # SUMO lane went that way, and CARLA's BasicAgent drove instead, 1.7 m over the kerb
    sd = pytest.importorskip("coupledcarla.sumodriver")
    import random
    a, b, c = _Edge("a", to=(0, 0)), _Edge("b", to=(800, 0)), _Edge("c", to=(900, 0))    # a destination is at least
    paths = {("a", "b"): [a, b], ("a", "c"): [a, b, c]}                                  # two edges on
    net = types.SimpleNamespace(getShortestPath=lambda f, t, vClass=None: (paths.get((f.getID(), t.getID())), 1.0),
                                getEdges=lambda: [a, b, c])
    west = _Lane(a, [(100.0, 3.0), (0.0, 3.0)])                        # the only lane, westwards
    net.getNeighboringLanes = lambda x, y, r: [(west, 3.0)]
    lane, pos, moved = sd.start_lane(net, 50.0, 0.0, 0.0, random.Random(1))   # spawned facing east
    assert lane is west and moved
    lane, pos, moved = sd.start_lane(net, 50.0, 0.0, 180.0, random.Random(1))
    assert lane is west and not moved
    net.getNeighboringLanes = lambda x, y, r: []
    assert sd.start_lane(net, 50.0, 0.0, 0.0, random.Random(1)) is None


def test_body_stats_skip_a_vehicle_with_a_nan_angle():
    """net80: SUMO gives a vehicle on a 0.1-0.3 m stub edge a NaN angle; traffic_check stopped with a ValueError."""
    from coupledcarla import drivecheck
    stats = drivecheck.BodyStats(lambda t: (12.0, 2.5, True) if t == "bus" else (4.5, 1.8, False))
    stats.add_step(0.0, [{"id": "b", "type": "bus", "x": 0.0, "y": 0.0, "angle": 90.0, "speed": 5.0},
                         {"id": "c", "type": "car", "x": 3.0, "y": 3.0, "angle": float("nan"), "speed": 5.0}])
    assert "c" not in stats.series and "b" in stats.series
    g = drivecheck.Grid()
    g.add("x", float("nan"), 1.0)
    assert g.cells == {} and list(g.near(float("nan"), 0.0)) == []
