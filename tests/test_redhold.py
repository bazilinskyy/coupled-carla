"""redhold.py: a vehicle that changes onto its light's lane past the stop line still stops for red."""
import sys

import pytest

from coupledcarla import redhold


class _TraCIException(Exception):
    pass


class _FakeTraci:
    """Vehicles on edge "-317" with a light ("vri", 4) whose lane -317_1 has a 12 m stop line."""
    TraCIException = _TraCIException

    def __init__(self):
        self.lane = {}            # vehicle -> lane id
        self.dist = {}            # vehicle -> metres to its light
        self.v = {}               # vehicle -> speed
        self.state = "r"
        self.set_speed, self.slow = {}, {}
        t = self

        class _Edge:
            getLastStepVehicleIDs = staticmethod(lambda e: [v for v in t.lane if t.lane[v].startswith(e + "_")])

        class _Veh:
            getNextTLS = staticmethod(lambda v: [("vri", 4, t.dist[v], t.state)])
            getLaneID = staticmethod(lambda v: t.lane[v])
            getSpeed = staticmethod(lambda v: t.v[v])
            setSpeed = staticmethod(lambda v, s: t.set_speed.__setitem__(v, s))
            slowDown = staticmethod(lambda v, s, d: t.slow.__setitem__(v, d))
        self.edge, self.vehicle = _Edge, _Veh


def _guard():
    return redhold.RedHold({("vri", 4): (12.0, {"-317_1"})}, {"-317"}, log=lambda *a: None)


def test_link_lanes_keeps_the_links_behind_a_stop_line():
    class Lane:
        def __init__(self, lid):
            self.lid = lid

        def getID(self):
            return self.lid

    class TL:
        def getID(self):
            return "vri"

        def getConnections(self):
            return [(Lane("-317_1"), Lane("-100_0"), 4), (Lane("-317_2"), Lane("113_0"), 5), (Lane("-29_0"), None, 7)]

    class Net:
        def getTrafficLights(self):
            return [TL()]

    got = redhold.link_lanes(Net(), {"-317_1": 12.1, "-317_2": 11.9})
    assert got == {("vri", 4): (12.1, {"-317_1"}), ("vri", 5): (11.9, {"-317_2"})}


def test_a_late_lane_change_past_the_line_is_held_until_green(monkeypatch):
    fake = _FakeTraci()
    monkeypatch.setitem(sys.modules, "traci", fake)
    g = _guard()
    fake.lane["c1"], fake.dist["c1"], fake.v["c1"] = "-317_2", 16.0, 3.0      # wrong lane, before the line
    g.step()
    assert not g.held
    fake.lane["c1"], fake.dist["c1"] = "-317_1", 9.0                           # changed over past the line
    g.step()
    assert "c1" in g.held and fake.slow["c1"] == pytest.approx(2.0 * 8.5 / 3.0)
    assert g.events and g.events[0][0] == "red_hold" and g.count == 1
    fake.dist["c1"], fake.v["c1"] = 0.6, 0.05                                  # at the lane's end: stands
    g.step()
    assert fake.set_speed["c1"] == 0.0
    fake.state = "G"                                                           # green: SUMO's again
    g.step()
    assert fake.set_speed["c1"] == -1 and not g.held


def test_a_vehicle_that_crossed_the_line_on_its_lane_is_left_alone(monkeypatch):
    fake = _FakeTraci()
    monkeypatch.setitem(sys.modules, "traci", fake)
    g = _guard()
    fake.lane["c2"], fake.dist["c2"], fake.v["c2"] = "-317_1", 13.0, 4.0
    fake.state = "y"
    g.step()
    fake.dist["c2"], fake.state = 10.0, "r"                                    # over the line on amber, now red
    g.step()
    assert not g.held and "c2" in g.committed and "c2" not in fake.slow


def test_a_vehicle_that_cannot_stop_in_time_goes_on(monkeypatch):
    fake = _FakeTraci()
    monkeypatch.setitem(sys.modules, "traci", fake)
    g = _guard()
    fake.lane["c3"], fake.dist["c3"], fake.v["c3"] = "-317_2", 3.0, 8.0         # 3 m before the end at 8 m/s
    g.step()
    assert not g.held and "c3" in g.committed and "c3" not in fake.slow


def test_a_vehicle_in_keep_belongs_to_its_owner(monkeypatch):
    fake = _FakeTraci()
    monkeypatch.setitem(sys.modules, "traci", fake)
    g = _guard()
    g.keep.add("c4")
    fake.lane["c4"], fake.dist["c4"], fake.v["c4"] = "-317_1", 9.0, 3.0
    g.step()
    assert not g.held and not fake.slow
