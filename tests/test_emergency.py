"""Emergency vehicles on the road (emergency.py): their way and type in SUMO, green ahead with the ambers kept, a
scripted car and walkers that make way, the siren's sound and level, the log and the table. One test runs SUMO."""
import csv
import math
import subprocess
import types
from types import SimpleNamespace as NS

import numpy as np
import pytest
from test_ai import VehicleLightState, ai, scripted_car  # noqa: F401
from test_crowdpeds import _fake_carla, _street, _World

from coupledcarla import config, crowdpeds, emergency, validate
from coupledcarla import soundscape as ss

AMB = {"id": "a1", "kind": "ambulance", "start_s": 2, "from": [51.0, 5.0], "to": [51.001, 5.001]}


def trial(**em):
    return {"emergency": {"vehicles": [dict(AMB)], **em}, "traffic": {}, "simulation": {"step": 0.05}}


# -- SUMO ------------------------------------------------------------------------------------------------------------

def test_the_type_has_the_device_only_with_lights_and_somebody_to_react():
    s = emergency.settings(trial())
    tid, on = emergency.vtype_xml(AMB, s)
    assert tid == "vehicle.ford.ambulance#emergency_a1" and tid.split("#")[0] == emergency.KINDS["ambulance"]
    assert 'vClass="emergency"' in on and "has.bluelight.device" in on and 'speedFactor="1.40"' in on
    assert 'jmDriveRedSpeed="5.56"' in on
    off = emergency.vtype_xml({**AMB, "lights": False}, s)[1]
    assert "bluelight" not in off and "jmDriveAfterRedTime" not in off and 'speedFactor="1.00"' in off
    alone = emergency.vtype_xml(AMB, {**s, "reaction_m": 0})[1]
    assert "bluelight" not in alone and "jmDriveAfterRedTime" in alone
    assert "vehicle.ambulance.ford" in emergency.vtype_xml(AMB, s, major=1)[0]          # CARLA 1.0's
    assert emergency.prepare({"emergency": {"vehicles": []}}, None, None) is None      # nothing asked, nothing written


def test_green_ahead_keeps_minimum_greens_and_ambers():
    s = emergency.DEFAULTS["priority"]
    phases = [(30, "Gr"), (3, "yr"), (2, "rr"), (30, "rG"), (3, "ry"), (2, "rr")]
    assert emergency.priority_step(phases, 0, 2.0, 28.0, 1, s) == 3.0       # another stream: 5 s of green in all
    assert emergency.priority_step(phases, 0, 12.0, 18.0, 1, s) == 0.0      # it had them: ends now
    for k in (1, 2, 4, 5):
        assert emergency.priority_step(phases, k, 1.0, 1.5, 1, s) is None   # amber and clearance as they are
    assert emergency.priority_step(phases, 3, 5.0, 25.0, 1, s) is None      # its green: long enough yet
    assert emergency.priority_step(phases, 3, 29.0, 1.0, 1, s) == 2.0       # ... held at its end
    assert emergency.priority_step(phases, 3, 29.0, 1.0, 1, s, held_s=60.0) is None        # ... not for ever
    assert emergency.priority_step([(30, "Gr"), (3, "yr")], 0, 12.0, 18.0, 1, s) is None    # it has no green here


class FakeTL:
    """One light, a programme of phases, time by step()."""

    def __init__(self, phases):
        self.phases, self.k, self.t, self.end, self.began = phases, 0, 0.0, phases[0][0], 0.0
        self.shown = []
        self.vehicle = NS(getNextTLS=lambda sid: [("J", 1, 100.0, "r")], getSpeed=lambda sid: 14.0)
        self.trafficlight = self
        self.TraCIException = RuntimeError

    getProgram = staticmethod(lambda tls: "0")

    def getAllProgramLogics(self, tls):
        return [NS(programID="0", phases=[NS(duration=d, state=q) for d, q in self.phases])]

    def getPhase(self, tls):
        return self.k

    def getNextSwitch(self, tls):
        return self.end

    def getSpentDuration(self, tls):
        return self.t - self.began

    def setPhaseDuration(self, tls, d):
        self.end = self.t + d

    def step(self, dt):
        self.t = round(self.t + dt, 3)
        if self.t >= self.end:
            self.shown.append((self.k, round(self.t - self.began, 2)))
            self.k, self.began = (self.k + 1) % len(self.phases), self.t
            self.end = self.t + self.phases[self.k][0]


def test_the_light_turns_through_its_own_phases_and_holds_the_green():
    tl = FakeTL([(30, "Gr"), (3, "yr"), (2, "rr"), (10, "rG"), (3, "ry"), (2, "rr")])
    pri = emergency.SignalPriority(emergency.DEFAULTS["priority"])
    for _ in range(int(40 / 0.5)):
        pri.step(tl, tl.t, ["emergency_a1"])
        tl.step(0.5)
    assert tl.shown == [(0, 5.0), (1, 3.0), (2, 2.0)] and tl.k == 3         # still green for it after 30 s, not 10
    assert [e[0] for e in pri.events] == ["emergency_priority"]
    for _ in range(200):                                                    # held at most max_hold_s
        pri.step(tl, tl.t, ["emergency_a1"])
        tl.step(0.5)
    k, green = tl.shown[3]
    assert k == 3 and 65.0 <= green <= 75.0


def _crossroads(tmp_path):
    sumolib = pytest.importorskip("sumolib")
    pytest.importorskip("traci")
    try:
        netconvert, sumo = sumolib.checkBinary("netconvert"), sumolib.checkBinary("sumo")
        subprocess.run([sumo, "--version"], check=True, capture_output=True)
    except Exception:  # noqa: BLE001
        pytest.skip("no SUMO binaries")
    xy = {"W": (0, 0, "priority"), "J": (400, 0, "traffic_light"), "E": (900, 0, "priority"),
          "N": (400, 200, "priority"), "S": (400, -200, "priority")}
    (tmp_path / "n.nod.xml").write_text("<nodes>" + "".join(
        f'<node id="{k}" x="{x}" y="{y}" type="{t}"/>' for k, (x, y, t) in xy.items()) + "</nodes>")
    (tmp_path / "n.edg.xml").write_text("<edges>" + "".join(
        f'<edge id="{a}{b}" from="{a}" to="{b}" numLanes="2" speed="13.9"/>' for a, b in
        ("WJ", "JE", "EJ", "JW", "NJ", "JS", "SJ", "JN")) + "</edges>")
    net = tmp_path / "n.net.xml"
    subprocess.run([netconvert, "-n", str(tmp_path / "n.nod.xml"), "-e", str(tmp_path / "n.edg.xml"), "-o", str(net),
                    "--proj.utm", "false", "--tls.default-type", "static"], check=True, capture_output=True)
    return sumo, net


def test_in_sumo_the_queue_makes_way_and_the_ambulance_arrives_sooner(tmp_path):
    sumo, net = _crossroads(tmp_path)
    import traci

    from coupledcarla import drivers
    cars = "".join(f'<vehicle id="c{i}" type="car" depart="{i}" departLane="{i % 2}"><route edges="WJ JE"/></vehicle>'
                   for i in range(30))
    took, aside = {}, {}
    for name, change in {"alone": {"reaction_m": 0}, "way": {}, "priority": {"priority": {"enabled": True}}}.items():
        work = tmp_path / name
        work.mkdir()
        tc = trial(**change)
        tc["emergency"]["vehicles"][0]["start_s"] = 25
        s = emergency.settings(tc)
        tid, xml = emergency.vtype_xml(AMB, s)
        (work / "em.add.xml").write_text(f'<additional>{xml}<route id="emergency_a1" edges="WJ JE"/></additional>')
        (work / "cars.rou.xml").write_text('<routes><vType id="car" carFollowModel="EIDM" '
                                           f'{drivers.attrs(drivers.CAR)} length="4.5" width="1.8"/>{cars}</routes>')
        traci.start([sumo, "-n", str(net), "-r", str(work / "cars.rou.xml"), "-a", str(work / "em.add.xml"),
                     "--step-length", "0.1", "--no-step-log", "true", "--no-warnings", "true", *drivers.SUMO_ARGS])
        em = emergency.EmergencyRun(tc, tmp_path, work, lambda m: None)
        lat = {}
        for k in range(3000):
            traci.simulationStep()
            em.sumo_step(0.1 * k)
            if "emergency_a1" in traci.vehicle.getIDList():
                x = traci.vehicle.getPosition("emergency_a1")[0]
                for v in traci.vehicle.getIDList():
                    if v[0] == "c" and 0 < traci.vehicle.getPosition(v)[0] - x < 35:
                        key = v, traci.vehicle.getLaneID(v)
                        lat.setdefault(key, []).append(traci.vehicle.getLateralLanePosition(v))
            if em.gone:
                break
        traci.close()
        em.close()
        assert em.gone == em.arrived == {"emergency_a1"}
        took[name], aside[name] = 0.1 * k - 25, sum(max(q) - min(q) > 0.3 for q in lat.values())
    assert took["way"] < took["alone"] - 5.0 and took["priority"] < took["alone"] - 5.0, took
    assert aside["way"] >= aside["alone"] + 3, aside              # cars that moved over within their lane


# -- a scripted car ----------------------------------------------------------------------------------------------------

def drive(way, seconds, ev_v=18.0, ev_x=-150.0, ev_y=0.0, v0=8.0, lane_m=3.5, dt=0.1):
    """A car east along y = 0 that does what MakeWay says, an emergency vehicle behind it; the rows of what happened."""
    x, v, rows = 0.0, v0, []
    for k in range(int(seconds / dt)):
        ev_x += ev_v * dt
        got = way.step(k * dt, dt, (x, way.offset, 0.0, v, 0.0), {"e": (ev_x, ev_y, 0.0, ev_v, 0.0)}, lane_m=lane_m)
        want = v0 if got is None else 0.0 if got["stop"] else min(v0, got["limit_kmh"] / 3.6)
        v += max(-3.0 * dt, min(1.5 * dt, want - v))
        x += v * dt
        rows.append((k * dt, x - ev_x, v, way.offset, got))
    return rows


def test_the_car_pulls_over_stops_and_goes_on():
    way = emergency.MakeWay(True, lane_m=3.5, width_m=1.9)
    rows = drive(way, 40)
    room = (3.5 - 1.9) / 2 - emergency.EDGE_M
    assert max(r[3] for r in rows) == pytest.approx(room) and min(r[2] for r in rows) == 0.0
    first = next(r for r in rows if r[4])
    assert 100 < first[1] < 121                                         # as soon as it is within hear_m
    at_pass = min(rows, key=lambda r: abs(r[1]))
    assert at_pass[2] == 0.0 and at_pass[3] == pytest.approx(room)     # stands at the side as it passes
    assert rows[-1][2] == pytest.approx(8.0) and rows[-1][3] == pytest.approx(0.0)      # back in its lane
    assert [e[0] for e in way.events] == ["agent_makes_way", "agent_way_made"]
    left = emergency.MakeWay(True, lefthand=True)
    assert min(r[3] for r in drive(left, 12)) < -0.5                   # to the left where they drive on the left


def test_who_the_car_does_not_make_way_for():
    s = emergency.make_way_settings(True)
    me = (0.0, 0.0, 0.0, 8.0, 0.0)
    assert emergency.meets(me, (-60, 0, 0, 15, 0), s) == ("behind", 60)
    assert emergency.meets(me, (-60, 30, 0, 15, 0), s) is None         # a parallel street
    assert emergency.meets(me, (60, -4, 180, -15, 0), s) is None       # oncoming
    kind, ahead = emergency.meets(me, (40, 60, -90, 0, -15), s)        # from the right over the crossroads
    assert kind == "crossing" and ahead == pytest.approx(40)
    assert emergency.meets(me, (40, -60, -90, 0, -15), s) is None      # it has crossed already
    way = emergency.MakeWay(True)
    assert way.step(0.0, 0.1, me, {"e": (60, 0, 0, 15, 0)}) is None    # one that is ahead already


def test_the_car_does_not_stand_for_ever_before_a_stuck_ambulance():
    way = emergency.MakeWay({"give_up_s": 10.0})
    rows = drive(way, 30, ev_v=0.0, ev_x=-12.0, v0=0.0)
    assert rows[50][4]["stop"] and rows[-1][4] is None
    assert "agent_drives_on" in [e[0] for e in way.events]


def test_a_scripted_car_shows_making_way(ai):  # noqa: F811
    car, _ = scripted_car(ai, [], VehicleLightState.NONE)
    offsets, speeds = [], []
    car.vehicle.get_transform = lambda: NS(rotation=NS(yaw=0.0))
    for wp, _ in car.plan:
        wp.is_junction, wp.lane_width = False, 3.5
    car.agent._local_planner = NS(set_offset=offsets.append)
    car.agent.set_target_speed = speeds.append
    car.ehmi_mode, car.ehmi = "auto", "driving"
    car.make_way, car.sirens = emergency.MakeWay(True), {}
    ctl = car.step(0.0, 0.1)
    assert car.ehmi == "driving" and ctl.throttle == 0.5
    car.sirens = {"e": (-30.0, 0.0, 0.0, 15.0, 0.0)}
    for k in range(1, 30):
        ctl = car.step(0.1 * k, 0.1)
    assert car.ehmi == "making_way" and ctl.throttle == 0.0 and ctl.brake > 0.2 and offsets[-1] > 0.5
    assert speeds[-1] <= 20.0 and car.braking_for == "emergency e"
    assert ai.DEFAULT_EHMI["making_way"]["text"] == "MAKING WAY"
    assert ("ehmi", "av1 making_way (by auto)") in car.events


# -- walkers --------------------------------------------------------------------------------------------------------

def test_walkers_stay_on_the_kerb(monkeypatch):
    a, b = (0.0, 0.0), (0.0, 8.0)
    near, away, far = (-60, 4, 0, 14, 0), (-60, 4, 180, -14, 0), (-300, 4, 0, 14, 0)
    assert emergency.walker_waits(a, b, {"e": near}, 8.0)
    assert not emergency.walker_waits(a, b, {"e": away}, 8.0) and not emergency.walker_waits(a, b, {"e": far}, 8.0)
    import sys
    monkeypatch.setitem(sys.modules, "carla", _fake_carla())
    for held in (True, False):
        plan = [{"seg": 0, "side": 0, "i": 4, "speed": 1.3, "legs": [("cross", 0, 0, 1, 4)]}]
        sim = crowdpeds.CrowdSim(_World(), None, [_street(n=9, width=8.0, crossings=(4,))], plan, {},
                                 log=lambda m: None)
        assert sim.sirens is None
        sim.sirens = lambda p, q: held
        for k in range(30):
            sim.step(0.1 * k)
        assert ("crowd_crosses" in [e[0] for e in sim.events]) != held


# -- the siren ------------------------------------------------------------------------------------------------------

def test_the_siren_event_sounds_without_the_lights():
    amb = ss.Body(9, "vehicle.ford.ambulance", "van", 20.0, 0.0, 0.5, -10.0, 0.0, 0.0, 180.0)
    sc = ss.Soundscape({"enabled": True, "environment": False}, log=lambda s: None)
    sc.update(0.0, (0, 0, 1.2, 0), [amb])
    assert not sc.voices_info()[9]["siren"]
    assert sc.event("siren", 9, "on")
    sc.update(0.1, (0, 0, 1.2, 0), [amb])
    assert sc.voices_info()[9]["siren"] and sc.mixer.get(("veh", 9, "siren")).rate > 1.0       # it comes nearer
    sc.event("siren", 9, "off")
    sc.update(0.2, (0, 0, 1.2, 0), [amb._replace(lights=ss.SPECIAL1)])
    assert not sc.voices_info()[9]["siren"]                                       # silent though it flashes


def test_the_siren_is_fainter_in_a_car_and_far_away():
    near, far = (emergency.siren_level((d, 0), (0, 0, 1.2)) for d in (10.0, 100.0))
    assert near - far == pytest.approx(20.45, abs=0.1) and 93 < near < 95          # 125 dB(A) of sound power
    assert near - emergency.siren_level((10.0, 0), (0, 0, 1.2), in_car=True) == 31.0


# -- the log and the table ------------------------------------------------------------------------------------------

class CarlaSim:
    def __init__(self):
        self._lights, self.sent = {}, []

    def current_lights(self, cid):
        return self._lights.get(cid, 2)

    def queue(self, cmd):
        self.sent.append(cmd)


def test_a_run_logs_lights_and_who_hears_it(tmp_path, monkeypatch):
    import sys
    fake = types.ModuleType("carla")
    fake.VehicleLightState = int
    fake.command = NS(SetVehicleLightState=lambda i, s: (i, int(s)))
    monkeypatch.setitem(sys.modules, "carla", fake)
    run = emergency.make(trial(), tmp_path, tmp_path, lambda m: None)
    sim, told, events = CarlaSim(), [], []
    logger = NS(event=lambda t, f, n, a, d: events.append((round(t, 2), n, a, d)))
    for k in range(1200):
        x = 100.0 + 0.7 * k                                # 14 m/s east in SUMO, past the participant at 500 m
        run.now = {"emergency_a1": ((x, -50.0), 90.0, 14.0, "e", ("J", 1, 80.0, "r"), 6.0)}
        run.step(0.05 * k, k, (10.0, 0.0), {"emergency_a1": 77}, sim, [("driver", (490.0, 45.0, 1.2), True)], logger,
                 told.append)
    run.close()
    assert run.sirens["emergency_a1"] == pytest.approx((x - 13.0, 50.0, 0.0, 14.0, 0.0))
    on = {s for _, s in sim.sent}
    assert on == {2 | 512, 2 | 512 | 1024} and 230 < len(sim.sent) < 250          # Special2 at 2 Hz for 60 s
    assert {(e["name"], e["actor_id"], e["kind"]) for e in told} == {("siren", 77, "on")} and len(told) == 12
    names = [e[1] for e in events]
    assert names == ["siren_audible", "emergency_near", "emergency_closest"] and events[0][2] == 77
    rows = list(csv.DictReader(open(tmp_path / "emergency.csv"), delimiter=";"))
    assert len(rows) == 300 and rows[0]["participant"] == "driver" and float(rows[0]["siren_dba"]) < 45
    assert emergency.make({"emergency": {}}, tmp_path, tmp_path) is None


def test_the_reactions_table(tmp_path):
    from coupledcarla.analysis import Track
    t = np.arange(0, 60, 0.1)
    v = np.where(t < 20, 10.0, np.maximum(2.0, 10.0 - 2.0 * (t - 20)))
    v = np.where(t > 32, 8.0, v)
    x, y = np.cumsum(v) * 0.1, np.clip((t - 22.5) * 0.5, 0.0, 0.9)
    rows = [(a, k, b, c, 0.0, d, 0.0, 0, 0) for k, (a, b, c, d) in enumerate(zip(t, x, y, v))]
    tr = Track(5, "driver", "driver", "vehicle.x", rows)
    ex = -180.0 + 16.0 * t
    with open(tmp_path / "emergency.csv", "w") as f:
        f.write(";".join(emergency.LOG) + "\n")
        for a, b in zip(t, ex):
            f.write(f"{a:.3f};0;a1;ambulance;77;{b:.2f};-3;0;57;1;1;e;;;driver;0;\n")
    with open(tmp_path / "frames.csv", "w") as f:
        f.write("frame;role;brake\n")
        for k, a in enumerate(t):
            f.write(f"{k};driver;{0.4 if 20.5 < a < 25 else 0}\n")
    ev = [(12.0, 0, "siren_audible", 77, "driver a1 60 dB(A) at 90 m")]
    lines = emergency.analyse(tmp_path, {5: tr}, ev, tmp_path, "0")
    r = next(csv.DictReader(open(tmp_path / "emergency_reactions.csv"), delimiter=";"))
    assert len(lines) == 1 and r["participant"] == "driver" and r["from_behind"] == "1"
    assert float(r["speed_before_kmh"]) == pytest.approx(36.0) and float(r["speed_reduction_kmh"]) > 10
    assert float(r["t_first_brake"]) == pytest.approx(20.6) and float(r["brake_after_audible_s"]) == pytest.approx(8.6)
    assert float(r["lateral_move_m"]) == pytest.approx(0.9)
    assert float(r["t_near"]) < float(r["t_closest"]) and float(r["min_distance_m"]) < 6
    assert emergency.analyse(tmp_path / "none", {}, [], tmp_path) == []


# -- the settings ---------------------------------------------------------------------------------------------------

def problems(tc):
    out = []
    emergency.check_config(tc, "trial 0", 100, lambda w, m: out.append(f"{w}: {m}"),
                           lambda w, m: out.append(f"W {w}: {m}"), lambda w, p, k: None)
    return " | ".join(out)


def test_the_settings_are_checked():
    assert problems(trial()) == "" == problems({})
    bad = trial(speed_factor=5, near_m=0)
    bad["emergency"]["vehicles"] += [{"id": "a1", "kind": "tank", "to": [1, 2], "colour": 1, "start_s": 200},
                                     {**AMB, "id": "b", "lights": False, "siren": True}]
    bad["agents"] = [{"id": "av", "make_way": {"stopm": 3}}, {"id": "w", "kind": "walker", "make_way": True}]
    text = problems(bad)
    for part in ("speed_factor", "near_m", "'tank' is not", "unknown key 'colour'", "needs from and to", "not unique",
                 "after the trial's end", "siren goes with blue lights", "unknown key 'stopm'", "is for a car"):
        assert part in text, part
    tc = {**trial(), "ehmi": {"states": {"driving": {}}}, "agents": [{"id": "av", "ehmi": "auto", "make_way": True}]}
    assert "'making_way', which ehmi.states does not define" in problems(tc)


def test_defaults_and_example_agree():
    assert config.DEFAULTS["emergency"] == emergency.DEFAULTS
    cfg = config.load(config.Path(__file__).parent.parent / "experiments" / "eindhoven_emergency.yaml")
    first, second = (config.trial_config(cfg, t) for t in cfg["trials"])
    assert first["emergency"]["priority"]["enabled"] and not second["emergency"]["priority"]["enabled"]
    assert first["emergency"]["vehicles"] == second["emergency"]["vehicles"] != []
    assert "emergency" in validate.OVERRIDES and math.isclose(first["emergency"]["reaction_m"], 40.0)
