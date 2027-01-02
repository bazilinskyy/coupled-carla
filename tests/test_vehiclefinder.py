"""The crowd finds the world's vehicles without listing every actor (coupledcarla/vehiclefinder.py)."""
from types import SimpleNamespace as NS

from coupledcarla.vehiclefinder import Finder


class World:
    def __init__(self, types):
        self.actors = {i: NS(id=i, type_id=t) for i, t in types.items()}
        self.late = set()       # in the snapshot, but not answered for yet
        self.asked = []

    def get_snapshot(self):
        return [NS(id=i) for i in self.actors]

    def get_actors(self, ids):
        self.asked.append(sorted(ids))
        return [self.actors[i] for i in ids if i in self.actors and i not in self.late]


def found(f):
    return [a.id for a in f()]


def test_finds_the_vehicles_and_asks_once_per_actor():
    w = World({5: "vehicle.a", 1: "static.prop.mesh", 3: "walker.pedestrian.0001", 2: "vehicle.b"})
    f = Finder(w)
    assert found(f) == [5, 2]                   # the snapshot's order
    assert found(f) == [5, 2] and w.asked == [[1, 2, 3, 5]]


def test_follows_spawned_and_destroyed_vehicles():
    w = World({1: "static.prop.mesh", 2: "vehicle.b"})
    f = Finder(w)
    f()
    w.actors[9] = NS(id=9, type_id="vehicle.c")
    assert found(f) == [2, 9] and w.asked[-1] == [9]
    del w.actors[2]
    assert found(f) == [9]
    # one goes and one comes between two calls: the numbers are equal, the gone one is still not returned
    del w.actors[9]
    w.actors[10] = NS(id=10, type_id="vehicle.d")
    assert found(f) == [10]


def test_an_actor_without_an_answer_is_asked_again():
    w = World({4: "vehicle.a"})
    w.late.add(4)
    f = Finder(w)
    assert found(f) == []
    w.late.clear()
    assert found(f) == [4]
