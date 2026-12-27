"""coupledcarla.ai without CARLA: a stub carla module and a ScriptedCar built around stand-ins."""
import enum
import importlib
import sys
import types

import pytest

import coupledcarla


class VehicleLightState(enum.IntFlag):
    NONE = 0
    Position = 1
    LowBeam = 2
    HighBeam = 4
    Brake = 8
    RightBlinker = 16
    LeftBlinker = 32


@pytest.fixture
def ai(monkeypatch):
    fake = types.ModuleType("carla")
    fake.VehicleLightState = VehicleLightState
    fake.VehicleControl = lambda **kw: types.SimpleNamespace(**kw)
    monkeypatch.setitem(sys.modules, "carla", fake)
    traci = types.ModuleType("traci")
    traci.TraCIException = type("TraCIException", (Exception,), {})
    monkeypatch.setitem(sys.modules, "traci", traci)
    try:
        import sumolib  # noqa: F401
    except ImportError:
        monkeypatch.setitem(sys.modules, "sumolib", types.ModuleType("sumolib"))
        monkeypatch.delitem(sys.modules, "coupledcarla.geo", raising=False)
        monkeypatch.delattr(coupledcarla, "geo", raising=False)       # put back with it: else two copies stay about
    monkeypatch.delitem(sys.modules, "coupledcarla.ai", raising=False)
    monkeypatch.delattr(coupledcarla, "ai", raising=False)
    mod = importlib.import_module("coupledcarla.ai")
    yield mod
    sys.modules.pop("coupledcarla.ai", None)          # the next import gets the real carla again
    if getattr(coupledcarla, "ai", None) is mod:
        delattr(coupledcarla, "ai")


class Loc(types.SimpleNamespace):
    def distance(self, o):
        return ((self.x - o.x) ** 2 + (self.y - o.y) ** 2) ** 0.5


def scripted_car(ai, triggers, lights):
    car = object.__new__(ai.ScriptedCar)
    state = {"lights": int(lights)}
    car.vehicle = types.SimpleNamespace(
        get_velocity=lambda: Loc(x=5.0, y=0.0), get_location=lambda: Loc(x=0.0, y=0.0),
        bounding_box=types.SimpleNamespace(extent=Loc(x=2.3, y=0.9, z=0.7)),
        get_light_state=lambda: VehicleLightState(state["lights"]),
        set_light_state=lambda ls: state.update(lights=int(ls)))
    car.plan = [(types.SimpleNamespace(transform=types.SimpleNamespace(location=Loc(x=float(i), y=0.0))), None)
                for i in range(5)]
    car.agent = types.SimpleNamespace(set_target_speed=lambda v: None, done=lambda: False,
                                      run_step=lambda: types.SimpleNamespace(throttle=0.5, brake=0.0, steer=0.0))
    car.cfg, car.id = {"yield_to_pedestrians": False}, "av1"
    car.triggers = [[0, trg, False] for trg in triggers]
    car.progress, car.events, car.light = 0, [], None
    car.target = car.desired = 30.0
    car.accel, car.yield_until, car.braking_for = 2.0, None, None
    car.ehmi_mode, car.ehmi = "off", "off"
    car.apply = lambda ctl: None
    return car, state


def test_blinker_trigger_keeps_the_headlights(ai):
    """At night the runner turns on the agents' low beams; a blinker trigger must not switch them off."""
    night = VehicleLightState.LowBeam | VehicleLightState.Position
    car, state = scripted_car(ai, [{"at_m": 0, "blinker": "right"}], night)
    car.step(1.0, 0.02)
    assert state["lights"] == int(night | VehicleLightState.RightBlinker)
    car.triggers.append([0, {"at_m": 0, "blinker": "off"}, False])      # blinker off again: lights stay
    car.step(1.02, 0.02)
    assert state["lights"] == int(night)


# --- cars released by time (a stream with set gaps, gaptask.py) ---------------------------------------------------

def _plan(n, step=1.0):
    return [(types.SimpleNamespace(transform=types.SimpleNamespace(location=Loc(x=i * step, y=0.0))), None)
            for i in range(n)]


def test_plan_cut_gives_each_car_its_part_of_a_shared_route(ai):
    plan = _plan(101)                                         # 100 m
    assert ai.plan_cut(plan) is plan
    cut = ai.plan_cut(plan, start_m=16.0, end_before_m=24.0)
    assert cut[0][0].transform.location.x == 16.0 and cut[-1][0].transform.location.x == 76.0
    assert ai.plan_cut(plan, end_before_m=8.0)[0] is plan[0]
    uneven = [(types.SimpleNamespace(transform=types.SimpleNamespace(location=Loc(x=x, y=0.0))), None)
              for x in (0.0, 2.0, 3.9996, 6.0003, 8.0, 10.0)]              # summed steps are never exact
    assert [ai.plan_cut(uneven, start_m=m)[0][0].transform.location.x for m in (4.0, 6.0)] == [3.9996, 6.0003]
    with pytest.raises(ValueError, match="100 m long: too short for start_at_m 60 \\+ end_before_m 40"):
        ai.plan_cut(plan, 60.0, 40.0)


def test_a_car_with_a_start_time_stands_until_then(ai):
    car, _ = scripted_car(ai, [{"speed_kmh": 20}], VehicleLightState.NONE)
    sent = []
    car.apply = sent.append
    car.start_s, car.held = 10.0, True
    ctl = car.step(9.98, 0.02)
    assert (ctl.throttle, ctl.brake) == (0.0, 1.0) and sent == [ctl]
    assert not car.triggers[0][2] and car.events == []          # nothing of its script runs while it is held
    ctl = car.step(10.0, 0.02)
    assert ctl.throttle == 0.5 and car.held is False
    assert car.events[0] == ("agent_starts", "av1 at 10.00 s") and car.triggers[0][2]
    car.step(10.02, 0.02)
    assert [e for e in car.events if e[0] == "agent_starts"] == [car.events[0]]      # said once


def test_arrive_sets_the_release_from_the_routes_own_length(ai, monkeypatch):
    from coupledcarla import gaptask
    sys.modules["carla"].Location = lambda x, y, z=0.0: Loc(x=x, y=y)
    car, _ = scripted_car(ai, [], VehicleLightState.NONE)
    car.plan = _plan(201)                                     # 200 m, the crossing 150 m along it
    car.base_speed, car.accel = 30.0, 2.0
    geo = types.SimpleNamespace(to_carla=lambda lat, lon: (lat, lon, 0.0))
    start = car._start_for({"at": [150.0, 3.0], "at_s": 40.0}, geo)
    front = 150.0 - 2.3                                       # the front bumper is half a car ahead
    assert start == pytest.approx(40.0 - gaptask.ramp_time(front, 30.0, 2.0) - ai.RAMP_LAG_S)
    assert 0.0 <= ai.RAMP_LAG_S < 0.5                         # a measured lag of the ramp, not a design choice
    with pytest.raises(ValueError, match="av1: cannot arrive at 5 s"):
        car._start_for({"at": [150.0, 3.0], "at_s": 5.0}, geo)
    # between two plan points the distance is exact, not that of the nearer point (1 m steps here, 2 m in CARLA)
    assert car._metres_abreast(Loc(x=150.4, y=3.0)) == pytest.approx(150.4)
    assert car._metres_abreast(Loc(x=-5.0, y=0.0)) == 0.0 and car._metres_abreast(Loc(x=900.0, y=0.0)) == 200.0
    later = car._start_for({"at": [150.4, 3.0], "at_s": 40.0}, geo)
    assert later == pytest.approx(40.0 - gaptask.ramp_time(150.4 - 2.3, 30.0, 2.0) - ai.RAMP_LAG_S)


@pytest.mark.parametrize("kmh", [15.0, 30.0, 50.0])
def test_a_car_stops_once_at_a_red_light(ai, kmh):
    # it let go of the brake and took it again five times a second, as the distance it needs shrinks with its speed
    # (eindhoven_emergency in CARLA, 2026-12-27)
    car, _ = scripted_car(ai, [], VehicleLightState.NONE)
    car.plan, v, left = _plan(5), kmh / 3.6, 60.0
    car.vehicle.get_velocity = lambda: Loc(x=v, y=0.0)
    car.target = car.desired = kmh
    speeds = []
    for k in range(2000):
        car.light = ("vri1", left, "r")
        ctl = car.step(0.02 * k, 0.02)
        v = max(0.0, v + 0.02 * (3.0 * ctl.throttle * (v < kmh / 3.6) - 7.0 * ctl.brake - 0.1))
        left -= 0.02 * v
        speeds.append(v)
    assert [e[0] for e in car.events] == ["agent_stops"]
    assert v < 0.05 and 0.3 < left < 2.0
    hard = max(a - b for a, b in zip(speeds, speeds[1:]) if a > 0.5) / 0.02          # the brake holds it below that
    assert hard < 5.0
    car.light = ("vri1", left, "G")
    ctl = car.step(40.0, 0.02)
    assert car.events[-1][0] == "agent_goes" and ctl.throttle > 0.0


def test_a_stream_car_follows_again_once_past_its_arrival_point(ai):
    # follow_vehicles: false holds a gap up to the point it is measured at; after it the car must brake for the
    # car ahead, or a stream drives into its own queue at the next red light (gap study, CARLA, 2026-12-27)
    sys.modules["carla"].Location = lambda x, y, z=0.0: Loc(x=x, y=y)
    car, _ = scripted_car(ai, [], VehicleLightState.NONE)
    car.plan = _plan(201)
    geo = types.SimpleNamespace(to_carla=lambda lat, lon: (lat, lon, 0.0))
    car.follow_from = car._past({"at": [150.0, 3.0], "at_s": 40.0}, geo)
    assert car.follow_from == 157                             # 150 m + the 4.6 m car + 2 m, on a 1 m plan
    calls, where = [], {"x": 150.0}
    car.agent.ignore_vehicles = calls.append
    car.vehicle.get_location = lambda: Loc(x=where["x"], y=0.0)
    car.progress = 140
    car.step(1.0, 0.02)
    assert calls == [] and car.follow_from == 157             # abreast of the point: still keeps its speed
    where["x"] = 157.2
    car.step(2.0, 0.02)
    car.step(2.02, 0.02)
    assert calls == [False] and car.follow_from is None       # switched once


def test_a_route_ends_at_its_point_on_a_road_above_height_zero(monkeypatch):
    # CARLA's planner ends a route within 2 steps of the destination in 3D: a lat/lon point (height 0) on a road
    # 4.7 m up was never reached and the route ran to the road's end (eindhoven_centre, 2026-12-27)
    seen = []

    class GlobalRoutePlanner:
        def __init__(self, wmap, res):
            self._wmap = wmap

        def trace_route(self, origin, destination):
            seen.append((origin, destination))
            return ["route"]

    grp = types.ModuleType("agents.navigation.global_route_planner")
    grp.GlobalRoutePlanner = GlobalRoutePlanner
    for name in ("agents", "agents.navigation"):
        monkeypatch.setitem(sys.modules, name, types.ModuleType(name))
    monkeypatch.setitem(sys.modules, "agents.navigation.global_route_planner", grp)
    monkeypatch.setitem(sys.modules, "carla", types.ModuleType("carla"))
    monkeypatch.delitem(sys.modules, "coupledcarla.routing", raising=False)
    monkeypatch.delattr(coupledcarla, "routing", raising=False)
    routing = importlib.import_module("coupledcarla.routing")
    try:
        wmap = types.SimpleNamespace(get_waypoint=lambda loc: types.SimpleNamespace(
            transform=types.SimpleNamespace(location=Loc(x=round(loc.x), y=round(loc.y), z=4.7))))
        planner = routing.SafeGlobalRoutePlanner(wmap, 2.0)
        assert planner.trace_route(Loc(x=0.2, y=0.4, z=0.0), Loc(x=99.6, y=0.1, z=0.0)) == ["route"]
        (a, b), = seen
        assert (a.x, a.y, a.z) == (0, 0, 4.7) and (b.x, b.y, b.z) == (100, 0, 4.7)
        off_road = types.SimpleNamespace(get_waypoint=lambda loc: None)
        assert routing.on_lane(off_road, a) is a              # no lane near it: the point as given
    finally:
        sys.modules.pop("coupledcarla.routing", None)
        if getattr(coupledcarla, "routing", None) is routing:
            delattr(coupledcarla, "routing")
