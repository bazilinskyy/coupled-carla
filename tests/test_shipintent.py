"""coupledcarla/shipintent.py: ships that send each other their tracks (no CARLA)."""
import math
from types import SimpleNamespace as NS

import numpy as np
import pytest

from coupledcarla import colregs, shipdisplay, shipintent as si, shiproute
from coupledcarla import shipmodel as sm

F = sm.FEEDER
KN = sm.KNOT


def test_a_track_follows_the_route_and_ends_there():
    t = si.along((0, 0), [(100, 0), (100, 50)], 5.0, 60.0)
    assert len(t) == 7 and t[2] == pytest.approx((100, 0)) and t[3] == pytest.approx((100, 50))
    assert t[-1] == pytest.approx((100, 50))
    held = si.along((0, 0), [(1000, 0)], 5.0, 40.0, course=math.pi / 2, hold_s=20.0)
    assert held[2] == pytest.approx((0, 100), abs=1e-6) and held[4][0] > 90


def test_closest_approach_of_tracks_equals_the_formula_on_straight_courses():
    p, v, q, w = (0.0, 0.0), (5.0, 0.0), (1500.0, 400.0), (-3.0, -1.0)
    want = colregs.closest_approach(p, v, q, w)
    assert si.closest(si.straight(p, v, 60), si.straight(q, w, 60)) == pytest.approx(want, abs=0.2)
    o = NS(track=si.straight(q, w, 80))
    got = si.cpa((p[0] + 5.0 * 30, 0.0), v, o, after=30.0)
    assert got == pytest.approx((want[0], want[1] - 30.0), abs=0.5)


def test_a_replayed_ship_sends_what_she_did_next():
    ship = NS(fixes=[(0, 0.0, 0.0, None, None), (100, 500.0, 0.0, None, None), (200, 500.0, 500.0, None, None)], t=50.0)
    t = si.of_ship(ship, 100.0)
    assert t[0] == pytest.approx((250, 0)) and t[5] == pytest.approx((500, 0)) and t[-1] == pytest.approx((500, 250))


def test_who_is_equipped():
    sp = si.settings({"share": 0.4})
    n = sum(si.equipped(f"ship{i}", sp) for i in range(2000))
    assert n / 2000 == pytest.approx(0.4, abs=0.05)
    assert si.equipped("x", sp, own=True) and not si.equipped("x", si.settings("share"), own=False)
    assert not si.equipped("x", None) and si.settings("agree")["strategy"] == "agree" and si.settings(False) is None


def bend(intent, seconds=900, dt=0.5):
    """Two feeders that meet in a bend of a fairway, each on her own side 300 m from the other: on courses alone they
    look as if they would collide."""
    def side(o):
        return [(0 - o, 0), (0 - o, 1500 + 0.4 * o), (900 - 0.4 * o, 2700 + o), (2400, 2700 + o)]
    ships, events = [], []
    for k, r in enumerate((side(150), side(-150)[::-1])):
        psi = math.atan2(r[1][1] - r[0][1], r[1][0] - r[0][0])
        s = NS(name=f"s{k}", hull=F, ship=sm.Ship.at_speed(F, 9, x=r[0][0], y=r[0][1], psi=psi))
        s.voyage = shiproute.Voyage(s.name, F, r, 9, colregs=colregs.settings({"cpa_m": 120}))
        s.voyage.intent_s = 480.0 if intent else None
        ships.append(s)
    least = math.inf
    for i in range(int(seconds / dt)):
        for s in ships:
            s.voyage.step(i * dt, s.ship, lambda s=s: [
                shiproute.seen(o, o.voyage.sent(o.ship)) for o in ships if o is not s])
            s.ship.autopilot = s.voyage.pilot
            events += s.voyage.events
            s.voyage.events = []
        for s in ships:
            s.ship.step(dt)
        least = min(least, math.dist((ships[0].ship.x, ships[0].ship.y), (ships[1].ship.x, ships[1].ship.y)))
    return least, [n for n, _ in events]


def test_in_a_bend_tracks_save_a_needless_manoeuvre():
    blind, told = bend(False), bend(True)
    assert "ship_gives_way" in blind[1]
    assert "ship_gives_way" not in told[1] and told[0] > 200.0


def test_who_is_asked_acts_although_she_stands_on():
    me = NS(name="me", hull=F, x=0.0, y=0.0, psi=0.0, vel=(5.0, 0.0), track=None)

    def other(asks):
        track = si.straight((2100.0, -2100.0), (0.0, 5.0), 80)            # from port: she gives way, I stand on
        return NS(name="o", hull=F, x=2100.0, y=-2100.0, psi=math.pi / 2, vel=(0.0, 5.0), track=track, asks=asks)
    way = colregs.GiveWay(colregs.settings(True))
    assert way.decide(me, 0.0, [other(False)]) == (0.0, 1.0)
    assert way.decide(me, 0.0, [other(True)])[0] > 0.0
    assert [n for n, _ in way.events] == ["ship_meets", "ship_agrees", "ship_gives_way"]
    way.decide(me, 0.0, [other(True)])
    assert [n for n, _ in way.events].count("ship_agrees") == 1


def test_what_she_says():
    way = NS(alter=30.0, factor=0.5, to=math.radians(120), short=True)
    assert si.says(NS(way=way)) == "altering to starboard, course 120, slowing down, needs room"
    assert si.says(NS(way=NS(alter=0.0, factor=1.0, to=0, short=False))) == "" and si.says(None) == ""


def test_check():
    bad = []
    si.check({"strategy": "shout", "share": 2, "minutes": 0, "x": 1}, "w", lambda w, m: bad.append(m))
    assert len(bad) == 4
    for ok in (None, True, "agree", {"share": 0.3}):
        si.check(ok, "w", lambda w, m: pytest.fail(m))


def test_the_radar_draws_what_was_sent(monkeypatch):
    monkeypatch.setenv("SDL_VIDEODRIVER", "dummy")
    pygame = pytest.importorskip("pygame")
    pygame.init()
    radar = shipdisplay.Radar({"range_m": 1000, "rect": [0, 0, 1.0]}, (400, 400))
    ship = {"id": "t", "x": 300.0, "y": 0.0, "yaw": 0.0, "vx": 0.0, "vy": 0.0, "l": 100.0, "b": 20.0, "cpa": 500.0,
            "tcpa": 0.0}
    looks = []
    for extra in ({}, {"track": si.to_carla(np.array([[400.0, 100.0]] * 4)), "says": "stopping"}):
        radar.on_message({"radar": {"own": [0.0, 0.0, 0.0, 0.0, 0.0, 100.0, 20.0], "ships": [{**ship, **extra}]}})
        x, y = radar.screen(100.0, -400.0)
        looks.append(radar._render(pygame).get_at((int(x), int(y)))[:3])
    assert looks[1] == shipdisplay.SENT and looks[0] != shipdisplay.SENT
