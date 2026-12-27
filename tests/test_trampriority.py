"""Signal priority for trams (trampriority.py): greens held and cut, never the times between, with a fake SUMO."""
from types import SimpleNamespace as NS

import pytest

from coupledcarla import trampriority as tp

O = tp.settings(True)
# link 0: the tram's, link 1: the cross street's
PH = [(30.0, "Gr", None), (3.0, "yr", None), (2.0, "rr", None), (30.0, "rG", None), (3.0, "ry", None),
      (2.0, "rr", None)]


def test_settings():
    assert not tp.settings(False)["enabled"] and tp.settings({"extend_s": 5})["extend_s"] == 5
    assert tp.settings({})["enabled"]


def test_its_green_is_held_until_it_is_past_but_not_for_ever():
    assert tp.decide(PH, 0, 25.0, 5.0, 0, 8.0, O) == 10.0               # 8 s and a margin of 2
    assert tp.decide(PH, 0, 10.0, 20.0, 0, 8.0, O) is None              # in time anyway
    assert tp.decide(PH, 0, 25.0, 5.0, 0, 18.0, O) is None              # more than 10 s over: it waits


def test_the_others_green_ends_sooner_but_not_too_soon():
    assert tp.decide(PH, 3, 10.0, 20.0, 0, 15.0, O) == 10.0             # 5 s of amber and red between
    assert tp.decide(PH, 3, 10.0, 20.0, 0, 3.0, O) == O["clear_s"]
    assert tp.decide(PH, 3, 0.0, 30.0, 0, 0.0, O) == 8.0
    assert tp.decide([(30.0, "rG", 25.0), *PH[4:], *PH[:3]], 0, 5.0, 25.0, 0, 3.0, O) == 20.0      # its own minimum
    assert tp.decide(PH, 3, 10.0, 20.0, 0, 15.0, O, may_cut=False) is None


@pytest.mark.parametrize("i", [1, 2, 4, 5])
def test_intermediate_times_are_never_touched(i):
    assert tp.decide(PH, i, 0.5, 2.0, 0, 0.0, O) is None and tp.recover(PH, i, 0.5, 2.0, 20.0, O) is None


def test_a_light_that_never_gives_it_green_is_left_alone():
    assert tp.decide([(30.0, "rG", None), (3.0, "ry", None)], 0, 5.0, 25.0, 0, 5.0, O) is None


def test_it_falls_into_step_again():
    assert tp.recover(PH, 0, 0.0, 30.0, 10.0, O) == 24.0 and tp.recover(PH, 0, 0.0, 30.0, -10.0, O) == 36.0
    assert tp.recover(PH, 0, 0.0, 30.0, 0.5, O) is None
    assert tp.wrap(65.0, 70.0) == -5.0 and tp.wrap(-65.0, 70.0) == 5.0


class Sumo:
    """The programme PH running, a tram that comes every 97 s from 150 m away at 10 m/s and waits at red."""

    def __init__(self, kind=0):
        self.t, self.i, self.start, self.end = 0.0, 0, 0.0, PH[0][0]
        self.log, self.dist, self.waited = [], None, 0.0
        logic = NS(programID="0", type=kind, phases=[NS(duration=d, state=s, minDur=d) for d, s, _ in PH])
        self.trafficlight = NS(getProgram=lambda k: "0", getAllProgramLogics=lambda k: [logic],
                               getPhase=lambda k: self.i, getNextSwitch=lambda k: self.end,
                               getSpentDuration=lambda k: self.t - self.start, setPhaseDuration=self._set)
        self.vehicle = NS(getNextTLS=lambda v: [("L", 0, self.dist, "r")] if self.dist is not None else [],
                          getStops=lambda v, n: [], getSpeed=lambda v: 10.0)

    def _set(self, k, left):
        self.end = self.t + left

    def run(self, prio, until):
        while self.t < until:
            self.t += 1.0
            if self.t >= self.end - 1e-9:
                self.log.append((self.i, self.t - self.start))
                self.i, self.start = (self.i + 1) % len(PH), self.t
                self.end = self.t + PH[self.i][0]
            if self.t % 97 == 0:
                self.dist = 150.0
            if self.dist is not None:
                if self.dist > 0:
                    self.dist = max(0.0, self.dist - 10.0)
                if self.dist == 0.0:
                    if tp.shown(PH[self.i][1], 0):
                        self.dist = None
                    else:
                        self.waited += 1.0
            if prio:
                prio.step(self.t, self, ["pt_tram_0_0"])


def test_trams_wait_less_and_the_programme_stays_whole():
    plain, with_p = Sumo(), Sumo()
    p = tp.TramPriority(O)
    plain.run(None, 7000)
    with_p.run(p, 7000)
    assert with_p.waited < 0.6 * plain.waited
    assert [i for i, _ in with_p.log] == [k % 6 for k in range(len(with_p.log))]           # no stage skipped
    for i, d in with_p.log:
        if i in (0, 3):
            assert O["clear_s"] <= d <= PH[i][0] * 1.2 + O["extend_s"] + 1
        else:
            assert d == PH[i][0]
    s = p.summary()
    assert s["greens_held"] > 0 and s["greens_cut"] > 0 and s["lights"] == 1


def test_actuated_lights_are_left_alone_and_counted():
    a, p = Sumo(kind=3), tp.TramPriority(O)
    a.run(p, 1000)
    assert p.summary() == {"lights": 0, "greens_held": 0, "greens_cut": 0, "lights_not_fixed_time": 1}
    assert {d for i, d in a.log if i == 0} == {30.0}
