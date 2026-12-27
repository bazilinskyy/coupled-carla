"""coupledcarla/ehmilink.py: when a yielding AV may invite a pedestrian to cross (no CARLA, no SUMO)."""
import math

import pytest

from coupledcarla import ehmilink as el
from coupledcarla.ehmilink import Car, Link

A, B = (0.0, 0.0), (0.0, 7.0)          # the crossing line; the AV drives east in the lane at y = 1.75
AV = Car("av", -8.0, 1.75, 3.0, 0.0)


def oncoming(d, v=10.0, vid="x"):
    return Car(vid, d, 5.25, -v, 0.0)


def run(link, others, me=AV, n=6):
    return [link.step(0.2 * k, A, B, me, others) for k in range(n)][-1]


def test_distance_time_and_place_at_the_line():
    ahead, tta, at = el.to_line(A, B, oncoming(40.0))
    assert (ahead, tta, at) == pytest.approx((40.0, 4.0, 5.25))
    assert el.to_line(A, B, Car("x", 40.0, 5.25, 10.0, 0.0)) is None              # driving away
    assert el.to_line(A, B, Car("x", 2.0, 1.75, 5.0, 0.0))[:2] == (0.0, 0.0)      # its rear is still on the line
    assert el.to_line(A, B, Car("x", 6.0, 1.75, 5.0, 0.0)) is None                # past it
    assert el.to_line(A, B, Car("x", 0.0, 40.0, 10.0, 0.0)) is None               # another street
    assert el.to_line(A, B, Car("x", 20.0, 5.25, 0.0, 0.0, heading=(-1.0, 0.0)))[1] == math.inf


def test_now_invites_at_once_and_sense_waits():
    assert Link("now").step(0.0, A, B, AV, [oncoming(20.0)]) == "go"
    assert run(Link("sense"), [oncoming(40.0)]) == "yielding"
    assert run(Link("sense"), [oncoming(95.0)]) == "go"                           # 9.5 s: 7 m take 2 + 5.8 s


def test_the_invitation_needs_a_steady_free_way_and_is_taken_back():
    link = Link("sense")
    assert link.step(0.0, A, B, AV, []) == "yielding" and link.step(0.4, A, B, AV, []) == "go"
    assert link.step(0.6, A, B, AV, [oncoming(30.0)]) == "yielding" and link.withdrawn == 1


def test_a_hidden_car_is_known_only_by_radio():
    van = Car("van", -26.0, 5.0, 0.0, 0.0, 6.0, 2.5, heading=(1.0, 0.0))         # stands in the next lane
    fast = Car("fast", -36.0, 5.25, 12.0, 0.0)
    assert not el.sees(AV.centre(), fast, [van, fast]) and el.sees(AV.centre(), fast, [fast])
    # the van stands: it does not come; of the car behind it only the radio tells
    assert run(Link("sense"), [van, fast]) == "go"
    assert run(Link("connect", 1.0), [van, fast]) == "yielding"
    assert run(Link("connect", 0.0), [van, fast]) == "go"


def test_who_follows_the_av_does_not_count():
    assert run(Link("connect"), [Car("behind", -25.0, 1.75, 8.0, 0.0)]) == "go"


def test_cooperate_asks_who_can_stop_and_whoever_follows_them():
    link = Link("cooperate", 1.0)
    assert run(link, [oncoming(40.0), oncoming(60.0, vid="y")]) == "go"
    assert link.asked["x"] == pytest.approx(100.0 / (2 * 36.0))
    near = Link("cooperate", 1.0)
    assert run(near, [oncoming(15.0)]) == "yielding" and not near.asked           # would need 4.5 m/s2
    assert run(Link("cooperate", 0.0), [oncoming(40.0)]) == "yielding"
    link.step(9.0, A, B, AV, [])
    assert not link.asked                                                         # gone


def test_an_asked_car_stops_before_the_line():
    link, x, v = Link("cooperate"), 40.0, 10.0
    for k in range(200):
        link.step(0.05 * k, A, B, AV, [oncoming(x, v)])
        if "x" in link.asked:
            v = min(v, el.braking_speed(link.asked["x"], x))
        x -= v * 0.05
    assert x == pytest.approx(el.STOP_SHORT_M, abs=0.5) and link.state == "go"


def test_shares_are_nested_and_right_on_average():
    ids = [f"veh{i}" for i in range(4000)]
    some, more = ({i for i in ids if el.connected(i, s)} for s in (0.25, 0.5))
    assert some < more and len(some) / 4000 == pytest.approx(0.25, abs=0.03)
    assert not any(el.connected(i, 0.0) for i in ids) and all(el.connected(i, 1.0) for i in ids)


def test_check():
    assert el.check("sense") is None and el.check({"strategy": "cooperate", "share": 0.3}) is None
    assert "not one of" in el.check("psychic") and "does not take" in el.check({"strategy": "sense", "x": 1})
    assert "between 0 and 1" in el.check({"share": 2}) and el.check(3) and el.check({"range_m": 0})


class Traffic:
    """traci.vehicle's stand-in."""
    def __init__(self):
        self.speed = {}

    def setSpeed(self, vid, v):  # noqa: N802
        self.speed[vid] = v


def agent(**kw):
    import types
    return types.SimpleNamespace(id="av1", link=Link("cooperate"), braking_for="pedestrian waiting 7", link_state=None, **kw)


def test_the_runner_side_asks_holds_and_lets_go():
    api, keep, ag = Traffic(), {"other"}, agent()
    world = el.LinkWorld(api, keep)
    who = {"7": ((0.0, 0.0), (A, B))}
    for k in range(5):
        world.step(0.1 * k, [(ag, AV)], [AV, oncoming(40.0)], who)
    assert ag.link_state in ("yielding", "go") and 0 < api.speed["x"] <= 10.0 and keep == {"other", "x"}
    assert [e[0] for e in world.events] == ["yield_asked"]
    world.step(0.6, [(ag, AV)], [AV, oncoming(40.0)], who)
    assert ag.link_state == "go"
    ag.braking_for = None
    world.step(0.7, [(ag, AV)], [AV, oncoming(39.0)], who)
    assert ag.link_state is None and api.speed["x"] == -1 and keep == {"other"} and not world.held


def test_who_has_no_radio_or_no_will_of_its_own_is_not_asked():
    for flag in ("radio", "asks"):
        x, link = oncoming(40.0), Link("cooperate")
        setattr(x, flag, False)
        assert run(link, [x]) == "yielding" and not link.asked
    assert not el.from_pose("bike", (0, 0, 0, 4.0, 0.9, 0.3)).radio and el.from_pose("car", (0, 0, 0, 4.0, 2.2, 0.9)).radio


def test_poses_and_lines():
    c = el.from_pose("c", (10.0, 5.0, 180.0, 6.0, 2.0, 0.9))
    assert (c.x, c.y, c.vx, c.vy) == pytest.approx((8.0, 5.0, -6.0, 0.0), abs=1e-9)
    assert el.line_of((0, 0), [(1, 0), (0, 8)]) == ((0, 0), (0, 8)) and el.line_of((0, 0), [(1, 0)]) is None
    for side in (-3.0, 5.0):
        a, b = el.line_across(AV, (0.0, 1.75 + side))
        assert a == (0.0, 1.75 + side) and b[0] == pytest.approx(0.0) and (b[1] - 1.75) * side < 0
