"""The autopilot input plans again when its plan is not at the car (a station that planned before the first tick)."""
import random
from types import SimpleNamespace as NS

import pytest

pytest.importorskip("carla")
from coupledcarla.inputs import Autopilot  # noqa: E402


class Loc:
    def __init__(self, x, y):
        self.x, self.y = x, y

    def distance(self, o):
        return ((self.x - o.x) ** 2 + (self.y - o.y) ** 2) ** 0.5


def pilot(first):
    a = Autopilot.__new__(Autopilot)
    queue = [(NS(transform=NS(location=Loc(*first))), None)] if first else []
    a.agent = NS(get_local_planner=lambda: NS(_waypoints_queue=queue))
    a.replanned, a.seed, a.rng = 0, 7, random.Random(7)
    a.rng.random()                     # the wrong plan's junction choices

    def replan(vehicle):
        a.replanned += 1
        return "again"
    a._replan = replan
    return a


CAR = NS(get_location=lambda: Loc(20.0, 130.5))


def test_plan_from_the_origin_is_made_again():
    a = pilot((2.0, 0.0))
    assert a._lost(CAR) and a.control(CAR) == "again" and a.replanned == 1
    assert a.rng.random() == random.Random(7).random()          # the same route as after a good start


def test_plan_at_the_car_stays():
    assert not pilot((8.0, 130.4))._lost(CAR)
    assert not pilot(None)._lost(CAR)          # an empty plan is the planner's own business
