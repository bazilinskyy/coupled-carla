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
    assert start == pytest.approx(40.0 - gaptask.ramp_time(front, 30.0, 2.0))
    with pytest.raises(ValueError, match="av1: cannot arrive at 5 s"):
        car._start_for({"at": [150.0, 3.0], "at_s": 5.0}, geo)
