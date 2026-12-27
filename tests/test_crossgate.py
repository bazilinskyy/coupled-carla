"""The pedestrian bot's event-driven crossing start (crossgate.py) and the car's yield to a waiting pedestrian."""
import math
import sys
import types
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from coupledcarla import crossgate  # noqa: E402


def run(gate, profile, dt=0.05, t_end=20.0):
    """Feed the gate a car (eHMI state, speed) from profile(t); the time it opens, or None."""
    t = 0.0
    while t <= t_end:
        state, speed = profile(t)
        if gate.update(t, state, speed):
            return t
        t += dt
    return None


def braking_car(t_ehmi=5.0, t_brake=5.0, v0=8.3, decel=2.0):
    def profile(t):
        v = v0 if t < t_brake else max(0.0, v0 - decel * (t - t_brake))
        return ("yielding" if t >= t_ehmi else "driving"), v
    return profile


def test_spec_defaults_to_look():
    assert crossgate.spec_of({"path": [], "start_s": 3}) is None
    s = crossgate.spec_of({"look": "av1", "start": True})
    assert s["of"] == "av1"
    s = crossgate.spec_of({"look": "av1", "start": {"of": "car2"}})
    assert s["of"] == "car2"
    with pytest.raises(ValueError):
        crossgate.spec_of({"start": "soon"})


def test_reaction_draw_is_clamped_and_repeatable():
    assert crossgate.draw_reaction(1.2) == 1.2
    a = crossgate.draw_reaction([1.5, 0.3], seed=4)
    assert a == crossgate.draw_reaction([1.5, 0.3], seed=4)
    lo, hi = crossgate.REACTION_RANGE_S
    draws = [crossgate.draw_reaction([1.5, 3.0], seed=s) for s in range(200)]
    assert min(draws) >= lo and max(draws) <= hi
    mean = sum(crossgate.draw_reaction([1.5, 0.3], seed=s) for s in range(400)) / 400
    assert 1.4 < mean < 1.6


def test_starts_only_after_ehmi_and_slowing_plus_reaction():
    gate = crossgate.CrossingGate({"of": "av1", "reaction_s": 1.5})
    t = run(gate, braking_car(t_ehmi=5.0, t_brake=5.0))
    # the deceleration is seen after ~0.2-0.5 s of braking, then 1.5 s of reaction
    assert t is not None and 6.6 <= t <= 7.2
    assert gate.cue_t >= 5.0 and gate.open_t == t
    names = [e[0] for e in gate.events]
    assert names == ["crossing_cue", "crossing_start"]


def test_ehmi_without_slowing_is_not_enough():
    gate = crossgate.CrossingGate({"of": "av1", "reaction_s": 1.0})
    assert run(gate, lambda t: ("yielding", 8.3)) is None        # says it stops, keeps going: wait
    gate = crossgate.CrossingGate({"of": "av1", "reaction_s": 1.0, "decelerating": False})
    t = run(gate, lambda t: ("yielding" if t > 3 else "driving", 8.3))
    assert t is not None and abs(t - 4.0) < 0.11


def test_slowing_without_ehmi_is_not_enough_unless_asked():
    gate = crossgate.CrossingGate({"of": "av1", "reaction_s": 1.0})
    assert run(gate, braking_car(t_ehmi=99.0, t_brake=2.0)) is None
    gate = crossgate.CrossingGate({"of": "av1", "reaction_s": 1.0, "ehmi": []})     # kinematics only
    t = run(gate, braking_car(t_ehmi=99.0, t_brake=2.0))
    assert t is not None and 3.1 <= t <= 3.7


def test_standing_car_with_go_counts():
    gate = crossgate.CrossingGate({"of": "av1", "reaction_s": 1.2})
    t = run(gate, lambda t: ("go" if t > 2 else "off", 0.0))
    assert t is not None and abs(t - 3.2) < 0.11


def test_cue_lost_before_reaction_resets():
    gate = crossgate.CrossingGate({"of": "av1", "reaction_s": 1.5, "decelerating": False})
    t = run(gate, lambda t: ("yielding" if 2 <= t < 2.5 or t >= 6 else "driving", 8.0))
    assert t is not None and abs(t - 7.5) < 0.11
    assert [e[0] for e in gate.events].count("crossing_cue_lost") == 1


def test_max_wait_and_min_s():
    gate = crossgate.CrossingGate({"of": "av1", "max_wait_s": 10})
    t = run(gate, lambda t: ("driving", 8.0))
    assert t is not None and abs(t - 10.0) < 0.11 and "no cue" in gate.reason
    gate = crossgate.CrossingGate({"of": "av1", "reaction_s": 0.5, "decelerating": False, "min_s": 4})
    t = run(gate, lambda t: ("yielding", 8.0))
    assert t is not None and abs(t - 4.0) < 0.11


def test_unknown_speed_is_not_slowing():
    gate = crossgate.CrossingGate({"of": "av1", "reaction_s": 0.5})
    assert run(gate, lambda t: ("yielding", None), t_end=5) is None
    assert gate.waiting


# --- ScriptedCar's yield to a waiting pedestrian, without CARLA ----------------------------------------------------

class Loc:
    def __init__(self, x, y, z=0.0):
        self.x, self.y, self.z = x, y, z


class WP:
    def __init__(self, x, y):
        self.transform = types.SimpleNamespace(location=Loc(x, y))


class Walker:
    def __init__(self, x, y, i=7):
        self._loc, self.id = Loc(x, y), i

    def get_location(self):
        return self._loc


def car_on_route(route, at):
    """A ScriptedCar shell with only what _waiting_ahead uses."""
    from coupledcarla.ai import ScriptedCar
    car = ScriptedCar.__new__(ScriptedCar)
    car.plan = [(WP(x, y), None) for x, y in route]
    car.progress = min(range(len(route)), key=lambda i: math.hypot(route[i][0] - at[0], route[i][1] - at[1]))
    car.vehicle = types.SimpleNamespace(get_location=lambda: Loc(*at))
    return car


def test_waiting_pedestrian_round_the_corner_is_seen_along_the_route():
    pytest.importorskip("carla")
    pytest.importorskip("traci")
    # east along y = 0 to x = 40, then turn south (+y in CARLA) down to y = 40: a zebra at y = 13 round the corner
    route = [(x, 0.0) for x in range(0, 41, 2)] + [(40.0, y) for y in range(2, 41, 2)]
    walker = Walker(44.5, 13.0)          # on the kerb east of the street, 4.5 m from the lane centre
    car = car_on_route(route, (20.0, 0.0))          # reach at 8 m/s: 10 + 8 + 16 = 34 m along the route
    car.waiting = [walker]
    hit = car._waiting_ahead(speed=8.0)
    assert hit is not None and hit[0] is walker
    assert abs(hit[1] - (20.0 + 13.0)) < 2.1        # metres along the route to the point abreast of it
    far = Walker(80.0, 13.0)                        # not beside the route
    car.waiting = [far]
    assert car._waiting_ahead(speed=8.0) is None


def test_yielding_car_keeps_the_waiting_pedestrian_while_it_slows():
    """The reach shrinks with speed: without the hold a car that slowed for a pedestrian lost it and drove on."""
    pytest.importorskip("carla")
    pytest.importorskip("traci")
    route = [(x, 0.0) for x in range(0, 201, 2)]
    car = car_on_route(route, (100.0, 0.0))
    car.waiting = [Walker(118.0, 4.0)]                 # 18 m ahead: beyond the 10 m reach of a standing car
    assert car._waiting_ahead(speed=0.5) is None
    assert car._waiting_ahead(speed=0.5, hold=True) is not None


def test_waiting_pedestrian_beyond_reach_is_not_yielded_to_yet():
    pytest.importorskip("carla")
    pytest.importorskip("traci")
    route = [(x, 0.0) for x in range(0, 201, 2)]
    car = car_on_route(route, (0.0, 0.0))
    car.waiting = [Walker(150.0, 4.0)]
    assert car._waiting_ahead(speed=8.3) is None     # reach at 30 km/h ~36 m
    car.vehicle = types.SimpleNamespace(get_location=lambda: Loc(120.0, 0.0))
    car.progress = 60
    assert car._waiting_ahead(speed=8.3) is not None


def test_approach_control_slows_steadily_to_the_line():
    """A car yielding to a waiting pedestrian (ai.approach_control) comes to rest at its line, braking all the way
    (a decelerating cue), not coasting and stopping metres short."""
    ai = pytest.importorskip("coupledcarla.ai")
    dt, x, v, line = 0.02, 0.0, 8.0, 30.0
    decels, t = [], 0.0
    while t < 30.0:
        th, br = ai.approach_control(v, line - x)
        a = 3.0 * th - 8.0 * br - 0.15      # a rough car: throttle, brakes, rolling resistance
        nv = max(0.0, v + a * dt)
        if v > 0.5:
            decels.append(-a)
        x += (v + nv) / 2 * dt
        v, t = nv, t + dt
        if v == 0.0 and line - x < 0.3:
            break
    assert abs(line - x) < 0.6, f"stopped {line - x:.2f} m from the line"
    assert x <= line + 0.3
    slow = [d for d in decels if d >= 0.4]
    assert len(slow) / len(decels) > 0.8           # visibly slowing for most of the approach
    assert max(decels) < 4.0                       # never an emergency stop


def test_approach_control_creeps_up_when_short():
    ai = pytest.importorskip("coupledcarla.ai")
    th, br = ai.approach_control(0.0, 4.0)
    assert th > 0 and br == 0
    assert ai.approach_control(0.0, 0.2) == (0.0, 1.0)


class YawWP:
    def __init__(self, x, y, yaw):
        self.transform = types.SimpleNamespace(location=Loc(x, y), rotation=types.SimpleNamespace(yaw=yaw))


def test_curve_speed_slows_a_car_for_a_tight_turn_ahead():
    """ai.curve_speed: a right turn of 6 m radius 20 m ahead allows ~4 m/s there, so the car slows before it; a
    straight road allows any speed."""
    ai = pytest.importorskip("coupledcarla.ai")
    plan = [(YawWP(x, 0.0, 0.0), None) for x in range(0, 21, 2)]
    r, cx, cy = 6.0, 20.0, 6.0                     # quarter circle round (20, 6) from (20, 0) to (26, 6)
    for k in range(1, 10):
        a = math.radians(-90 + 10 * k)
        plan.append((YawWP(cx + r * math.cos(a), cy + r * math.sin(a), 10 * k), None))
    plan += [(YawWP(26.0, 6.0 + y, 90.0), None) for y in range(2, 30, 2)]
    at_turn = ai.curve_speed(plan, 10)
    assert 3.0 < at_turn < 5.0
    far = ai.curve_speed(plan, 0)
    assert at_turn < far < at_turn + 10.0           # braking distance added
    straight = [(YawWP(x, 0.0, 0.0), None) for x in range(0, 100, 2)]
    assert ai.curve_speed(straight, 0) == math.inf


def test_approach_control_keeps_to_the_bends_ahead():
    """Yielding to a pedestrian at a zebra round a corner: the slow-down to the line alone would let the car roll
    into the turn at 15 km/h; the bends' speed (ceiling) brakes it to theirs."""
    ai = pytest.importorskip("coupledcarla.ai")
    th, br = ai.approach_control(4.2, 15.0, ceiling=3.0)
    assert th == 0.0 and br >= 0.25
    assert ai.approach_control(4.2, 15.0) == (0.0, 0.0)           # without the ceiling: rolling on
    th, br = ai.approach_control(2.0, 15.0, ceiling=3.0)            # under both: as before
    assert br < 0.25


def test_a_person_waiting_or_crossing_counts_until_across():
    from coupledcarla.crossgate import crossing
    line = ((0.0, 0.0), (8.0, 0.0))
    assert crossing((0, 0), *line) and crossing((-1, 2), *line) and crossing((4, -3), *line)
    assert not crossing((7.5, 0), *line) and not crossing((9, 0), *line)          # across
    assert not crossing((0, 20), *line) and not crossing((-9, 0), *line)          # walked away
    assert not crossing((0, 0), (1, 1), (1, 1))


def test_a_walker_that_stops_short_of_the_far_point_has_crossed():
    """Positions of the scene assistant's trial in CARLA (2026-12-27): the robot came to rest 0.96 m before the end."""
    from coupledcarla.crossgate import crossing
    start, rest = (599.240, -1272.626), (593.053, -1268.485)
    n = math.hypot(rest[0] - start[0], rest[1] - start[1])
    end = tuple(r + (r - s) / n * 0.96 for s, r in zip(start, rest))
    assert crossing(start, start, end) and crossing((595.771, -1270.316), start, end)      # at the kerb, on the road
    assert not crossing(rest, start, end)


def test_somebody_at_the_far_kerb_is_seen_with_yield_side_m():
    pytest.importorskip("carla")
    pytest.importorskip("traci")
    car = car_on_route([(x, 0.0) for x in range(0, 101, 2)], (0.0, 0.0))
    car.waiting, car.cfg = [Walker(20.0, 6.5)], {}
    assert car._waiting_ahead(speed=8.0) is None
    car.cfg = {"yield_side_m": 7.5}
    assert car._waiting_ahead(speed=8.0) is not None
