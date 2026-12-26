"""The MMG ship model (shipmodel.py) against Yasukawa & Yoshimura (2015): the KVLCC2 7 m model's turning indices
(Table 4, calculated) and zig-zag overshoot angles (Table 5, calculated), the IMO manoeuvring criteria in full scale,
the actuators, autopilot and frames; then current, wind (Blendermann 1994) and wave drift (IMO MEPC.1/Circ.850/Rev.3)."""
import math
from dataclasses import replace

import numpy as np
import pytest

from coupledcarla import shipmodel as sm


def test_presets_and_scaling():
    h = sm.KVLCC2
    assert (h.lpp, h.beam, h.draught, h.volume) == (320.0, 58.0, 20.8, 312600.0)
    assert h.eta == pytest.approx(9.86 / 15.80)
    l7 = sm.preset("KVLCC2_L7")
    assert l7.lpp == 7.00 and l7.a_rudder == 0.0539 and l7.w_p0 == 0.40
    assert l7.rudder_rate_deg == pytest.approx(1.76 * math.sqrt(45.7))        # Froude-scaled time
    assert l7.service_speed_kn * math.sqrt(45.7) == pytest.approx(15.5)
    assert l7.yv == h.yv and l7.f_alpha == h.f_alpha                          # same coefficients
    with pytest.raises(ValueError):
        sm.preset("titanic")


@pytest.mark.parametrize("hull", [sm.KVLCC2, sm.KVLCC2_L7])
def test_holds_its_approach_speed_on_a_straight_course(hull):
    ship = sm.Ship.at_speed(hull)
    u0 = ship.u
    dt = 0.02 * hull.lpp / u0
    for _ in range(500):
        ship.step(dt)
    assert ship.u == pytest.approx(u0, rel=1e-3)
    assert abs(ship.vm) < 1e-6 and abs(ship.r) < 1e-9 and abs(ship.y) < 1e-6
    assert ship.x == pytest.approx(u0 * ship.t, rel=1e-3)


def test_full_scale_revolutions_are_plausible():
    n = sm.KVLCC2.revolutions_for(15.5 * sm.KNOT)
    assert 1.3 < n < 2.2            # rev/s: about 80-130 rpm for a VLCC's slow-speed engine


@pytest.mark.parametrize("rudder, advance, tactical", [(35, 3.31, 3.36), (-35, 3.26, 3.26)])
def test_turning_matches_the_paper_l7_model(rudder, advance, tactical):
    """Table 4, calculated (the same model and coefficients): within 10 % (the propeller position x_P' and the
    model-scale resistance are not printed in the paper)."""
    got = sm.turning_circle(sm.KVLCC2_L7, rudder)
    assert got["advance"] == pytest.approx(advance, rel=0.10)
    assert got["tactical_diameter"] == pytest.approx(tactical, rel=0.10)


def test_turning_is_asymmetric_like_the_paper():
    stb, port = sm.turning_circle(sm.KVLCC2_L7, 35), sm.turning_circle(sm.KVLCC2_L7, -35)
    assert stb["tactical_diameter"] != pytest.approx(port["tactical_diameter"], rel=1e-3)


@pytest.mark.parametrize("rudder, osa1, osa2", [(10, 5.2, 15.8), (20, 10.9, None), (-10, 7.6, 10.2),
                                                (-20, 14.5, None)])
def test_zigzag_overshoots_match_the_paper_l7_model(rudder, osa1, osa2):
    """Table 5, calculated: overshoot angles within 2 deg."""
    got = sm.zigzag(sm.KVLCC2_L7, rudder)
    assert got["osa1"] == pytest.approx(osa1, abs=2.0)
    if osa2 is not None:
        assert got["osa2"] == pytest.approx(osa2, abs=2.0)


def test_full_scale_meets_the_imo_criteria():
    """IMO MSC.137(76): advance < 4.5 L, tactical diameter < 5 L; 10/10 zig-zag overshoots below 20 and 40 deg for
    L/V of 30 s or more (KVLCC2: 320 m at 7.97 m/s, 40 s); 20/20 first overshoot below 25 deg."""
    for rudder in (35, -35):
        t = sm.turning_circle(sm.KVLCC2, rudder)
        assert t["advance"] < 4.5 and t["tactical_diameter"] < 5.0
    z = sm.zigzag(sm.KVLCC2, 10)
    assert z["osa1"] < 20.0 and z["osa2"] < 40.0
    assert sm.zigzag(sm.KVLCC2, 20)["osa1"] < 25.0


def test_rudder_turns_at_its_rate_and_stops_at_its_limit():
    ship = sm.Ship.at_speed(sm.KVLCC2)
    ship.rudder_cmd = math.radians(90)          # more than the limit
    ship.step(1.0)
    assert math.degrees(ship.delta) == pytest.approx(1.76)
    for _ in range(100):
        ship.step(1.0)
    assert math.degrees(ship.delta) == pytest.approx(35.0)
    assert ship.r > 0 and ship.psi > 0           # positive rudder: turning to starboard (heading increases)


def test_engine_orders_change_speed_through_the_lag():
    ship = sm.Ship.at_speed(sm.KVLCC2, 15.5)
    n0 = ship.n
    ship.order_speed(8.0)
    ship.step(1.0)
    assert ship.n_cmd < ship.n < n0              # still on its way down
    for _ in range(3000):
        ship.step(1.0)
    assert ship.speed / sm.KNOT == pytest.approx(8.0, abs=0.2)
    ship.order_speed(0.0)
    for _ in range(4000):
        ship.step(1.0)
    assert ship.n == pytest.approx(0.0, abs=1e-6) and ship.speed / sm.KNOT < 3.0    # coasting down, no crash


def test_a_stopped_ship_stays_put():
    ship = sm.Ship(sm.KVLCC2)
    ship.rudder_cmd = 0.5
    for _ in range(10):
        ship.step(1.0)
    assert (ship.x, ship.y, ship.u, ship.vm, ship.r) == (0.0, 0.0, 0.0, 0.0, 0.0)


def test_autopilot_takes_a_new_heading_without_much_overshoot():
    ship = sm.Ship.at_speed(sm.KVLCC2)
    ship.autopilot = sm.Autopilot(heading=math.radians(60))
    worst = 0.0
    for _ in range(1500):
        ship.step(1.0)
        worst = max(worst, math.degrees(ship.psi))
    assert math.degrees(ship.psi) == pytest.approx(60.0, abs=1.0)
    assert worst < 70.0


def test_autopilot_follows_waypoints():
    wps = [(3000.0, 0.0), (3000.0, 3000.0), (6000.0, 3000.0)]       # north, east, north (m)
    ship = sm.Ship.at_speed(sm.KVLCC2)
    ship.autopilot = sm.Autopilot(waypoints=wps)
    t_max = 6 * 3600
    while not ship.autopilot.done and ship.t < t_max:
        ship.step(1.0)
    assert ship.autopilot.done
    assert math.hypot(ship.x - 6000.0, ship.y - 3000.0) < 2 * ship.hull.lpp


@pytest.mark.parametrize("x, y, psi", [(0.0, 0.0, 0.0), (100.0, -50.0, 1.0), (-20.0, 7.0, -2.5)])
def test_carla_frames_round_trip(x, y, psi):
    cx, cy, yaw = sm.to_carla(x, y, psi)
    back = sm.from_carla(cx, cy, yaw)
    assert back == pytest.approx((x, y, psi))


def test_carla_directions():
    # heading north (psi 0): CARLA yaw -90 (towards -y, which is north in CARLA's x east, y south)
    assert sm.to_carla(10.0, 0.0, 0.0) == pytest.approx((0.0, -10.0, -90.0))
    # east (psi 90 deg): CARLA yaw 0, +x
    assert sm.to_carla(0.0, 10.0, math.pi / 2) == pytest.approx((10.0, 0.0, 0.0))


# --- current and wind --------------------------------------------------------------------------------------------

def test_environment_conventions():
    env = sm.Environment(current_mps=2.0, current_to_deg=90.0, wind_mps=10.0, wind_from_deg=0.0)
    assert env.current_ne() == pytest.approx((0.0, 2.0))         # sets towards the east
    assert env.wind_ne() == pytest.approx((-10.0, 0.0))          # a north wind blows towards the south
    assert sm.to_body(1.0, 0.0, math.pi / 2) == pytest.approx((0.0, -1.0))   # heading east, north is to port


def test_a_uniform_current_only_moves_the_track():
    """Through-water motion is the same as in still water; the track over the ground is shifted by current x time."""
    hull = replace(sm.KVLCC2, windage=None)                       # no air drag, so the comparison is exact
    still = sm.Ship.at_speed(hull)
    moving = sm.Ship.at_speed(hull, env=sm.Environment(current_mps=1.5, current_to_deg=60.0))
    for ship in (still, moving):
        ship.rudder_cmd = math.radians(35)
        for _ in range(600):
            ship.step(1.0)
    cn, ce = moving.env.current_ne()
    assert (moving.psi, moving.u, moving.vm, moving.r) == pytest.approx((still.psi, still.u, still.vm, still.r))
    assert (moving.x, moving.y) == pytest.approx((still.x + cn * 600, still.y + ce * 600))


def test_a_stopped_ship_drifts_with_the_current():
    ship = sm.Ship(replace(sm.KVLCC2, windage=None), env=sm.Environment(current_mps=1.0, current_to_deg=180.0))
    for _ in range(100):
        ship.step(1.0)
    assert (ship.x, ship.y) == pytest.approx((-100.0, 0.0))
    assert ship.speed == 0.0 and ship.speed_over_ground == pytest.approx(1.0)


def test_blendermann_coefficients():
    w = sm.KVLCC2.windage                       # loaded tanker: CD_t 0.70, CD_l_AF 0.90 (bow) / 0.55 (stern)
    assert sm.wind_coefficients(w, 0.0)[:2] == pytest.approx((-0.90, 0.0))
    assert sm.wind_coefficients(w, math.pi)[:2] == pytest.approx((0.55, 0.0))
    cx, cy, cn = sm.wind_coefficients(w, math.pi / 2)
    assert cx == pytest.approx(0.0, abs=1e-12) and cy == pytest.approx(0.70)
    assert cn == pytest.approx(w.s_l / w.loa * 0.70)


def test_a_wind_from_starboard_pushes_to_port():
    # a ship at rest, the air moving to port (wind from starboard): the ship moves to starboard relative to the air
    x, y, n = sm.wind_forces(sm.KVLCC2, 0.0, 20.0)
    assert y < 0 and abs(x) < 1e-6 * abs(y)
    assert n > 0              # superstructure aft: the stern is pushed to port, the bow turns to starboard
    assert sm.wind_forces(replace(sm.KVLCC2, windage=None), 0.0, 20.0) == (0.0, 0.0, 0.0)


def _sail(env, seconds=3600):
    ship = sm.Ship.at_speed(sm.KVLCC2, env=env)
    ship.autopilot = sm.Autopilot(heading=0.0)
    for _ in range(seconds):
        ship.step(1.0)
    return ship


def test_head_wind_slows_and_tail_wind_speeds_up():
    """Revolutions held; Beaufort 9 (22.7 m/s, as in Yasukawa et al. 2018, Table 8)."""
    calm = _sail(sm.Environment()).speed
    head = _sail(sm.Environment(wind_mps=22.7, wind_from_deg=0.0)).speed
    tail = _sail(sm.Environment(wind_mps=22.7, wind_from_deg=180.0)).speed
    assert head < calm < tail
    assert 0.2 < (calm - head) / sm.KNOT < 1.5


def test_beam_wind_drift_and_check_helm():
    ship = _sail(sm.Environment(wind_mps=22.7, wind_from_deg=90.0))          # from starboard
    assert ship.psi == pytest.approx(0.0, abs=math.radians(0.1))             # the autopilot's integral trims it out
    assert ship.vm < 0 and ship.course < 0                                    # drifting to port (leeward)
    assert -5.0 < math.degrees(ship.delta) < 0.0                              # a little port helm
    assert 0.1 < math.degrees(math.atan2(-ship.vm, ship.u)) < 3.0             # drift angle


def test_waypoints_in_cross_current_and_wind():
    wps = [(3000.0, 0.0), (3000.0, 3000.0), (6000.0, 3000.0)]
    env = sm.Environment(current_mps=1.0, current_to_deg=270.0, wind_mps=15.0, wind_from_deg=45.0)
    ship = sm.Ship.at_speed(sm.KVLCC2, env=env)
    ship.autopilot = sm.Autopilot(waypoints=wps)
    while not ship.autopilot.done and ship.t < 6 * 3600:
        ship.step(1.0)
    assert ship.autopilot.done


def test_windage_scales_with_the_model():
    w, w7 = sm.KVLCC2.windage, sm.KVLCC2_L7.windage
    assert w7.a_lateral == pytest.approx(w.a_lateral / 45.7 ** 2) and w7.loa == pytest.approx(w.loa / 45.7)


# --- waves -------------------------------------------------------------------------------------------------------

SEAS = [(4.0, 7.7), (5.5, 9.1), (7.0, 10.2)]        # Beaufort 7, 8, 9 (Yasukawa et al. 2018, Table 8)
U_SERVICE = 15.5 * sm.KNOT


def test_jonswap_has_the_right_area_and_peak():
    w = np.linspace(0.05, 6.0, 20000)
    s = sm.jonswap(w, 4.0, 8.0)
    assert np.trapezoid(s, w) == pytest.approx(4.0 ** 2 / 16, rel=1e-3)
    assert w[np.argmax(s)] == pytest.approx(2 * math.pi / 8.0, rel=0.01)


def _sigma(beta_deg, lam_over_l):
    h = sm.KVLCC2
    w = np.sqrt(2 * math.pi * sm.G / (np.asarray(lam_over_l) * h.lpp))
    return sm.added_resistance_rao(h, w, math.radians(beta_deg), U_SERVICE) / (h.rho * sm.G * h.beam ** 2 / h.lpp)


def test_head_sea_added_resistance_has_its_resonance_near_one_ship_length():
    lam = np.linspace(0.3, 2.4, 43)
    sig = _sigma(180, lam)
    assert 0.8 < lam[np.argmax(sig)] < 1.3
    assert 1.0 < sig[0] < 4.0                     # short waves: reflection, about 2 for KVLCC2 at Fn 0.14
    assert _sigma(180, [3.0])[0] < 0.1 * sig.max()    # long waves: the ship rides them


@pytest.mark.parametrize("hs, tp", SEAS)
def test_spectral_added_resistance_agrees_with_imos_simple_formula(hs, tp):
    """IMO 15.2 in long-crested head seas x 1.3 (its para 18) against IMO 15.1, 1336 (5.3 + U) (B d / L)^0.75 hs^2:
    two routes in the same guideline, within 20 %."""
    h = sm.KVLCC2
    x, y = sm.wave_drift(h, sm.Environment(wave_hs=hs, wave_tp=tp, wave_from_deg=0.0), 0.0, U_SERVICE)
    simple = 1336 * (5.3 + U_SERVICE) * (h.beam * h.draught / h.lpp) ** 0.75 * hs ** 2
    assert -1.3 * x == pytest.approx(simple, rel=0.20)
    assert y == pytest.approx(0.0, abs=1e-6 * abs(x))


def test_side_drift_reaches_full_reflection_in_short_beam_seas():
    h, hs = sm.KVLCC2, 2.0
    _, y = sm.wave_drift(h, sm.Environment(wave_hs=hs, wave_tp=5.0, wave_from_deg=90.0), 0.0, U_SERVICE)
    assert -y == pytest.approx(0.5 * h.rho * sm.G * h.lpp * hs ** 2 / 8, rel=0.05)   # 1/2 rho g (2 m0) L


def test_wave_directions():
    h = sm.KVLCC2
    def drift(frm):
        return sm.wave_drift(h, sm.Environment(wave_hs=4.0, wave_tp=8.0, wave_from_deg=frm), 0.0, U_SERVICE)
    head, stbd, port, follow = drift(0), drift(90), drift(-90), drift(180)
    assert head[0] < 0 and stbd[1] < 0 and port[1] > 0                  # pushed back, and away from the waves
    assert stbd[0] == pytest.approx(port[0]) and stbd[1] == pytest.approx(-port[1])
    assert abs(follow[0]) < 0.2 * abs(head[0])                          # following seas: small either way
    assert sm.wave_drift(h, sm.Environment(), 0.0, U_SERVICE) == (0.0, 0.0)


def test_head_seas_slow_the_ship_and_beam_seas_push_it_sideways():
    calm = _sail(sm.Environment()).speed
    head = _sail(sm.Environment(wave_hs=5.5, wave_tp=9.1, wave_from_deg=0.0))
    beam = _sail(sm.Environment(wave_hs=5.5, wave_tp=9.1, wave_from_deg=90.0))
    assert 0.5 < (calm - head.speed) / sm.KNOT < 3.0
    assert beam.psi == pytest.approx(0.0, abs=math.radians(0.2))       # the autopilot holds the heading
    assert beam.course < 0 and beam.vm < 0                               # drifting to port, away from the waves
    assert beam.speed < calm


def test_force_breakdown_adds_up():
    env = sm.Environment(wind_mps=15.0, wind_from_deg=40.0, wave_hs=3.0, wave_tp=8.0, wave_from_deg=30.0)
    ship = sm.Ship.at_speed(sm.KVLCC2, env=env)
    ship.rudder_cmd = math.radians(20)
    for _ in range(120):
        ship.step(1.0)
    p = ship.force_breakdown()
    assert set(p) == {"hull", "propeller", "rudder", "wind", "waves"}
    total = sm.forces(sm.KVLCC2, ship.u, ship.vm, ship.r, ship.delta, ship.n)
    for k in range(3):
        assert p["hull"][k] + p["propeller"][k] + p["rudder"][k] == pytest.approx(total[k])
    assert p["propeller"][0] > 0 and p["propeller"][1] == 0.0
    assert p["rudder"][1] < 0                  # starboard rudder: the rudder force points to port (stern swings out)
    straight = sm.Ship.at_speed(sm.KVLCC2).force_breakdown()
    assert straight["hull"][0] == pytest.approx(-straight["propeller"][0], rel=0.02)   # thrust balances resistance



# --- hulls estimated from their particulars ---------------------------------------------------------------------

def _kvlcc2_estimated():
    k = sm.KVLCC2
    return sm.estimate_hull("KVLCC2_est", k.lpp, k.beam, k.draught, k.cb, 15.5, k.d_prop, k.a_rudder,
                            h_rudder=k.h_rudder, x_g=k.x_g)


def test_the_estimate_against_kvlcc2():
    """estimate_hull on KVLCC2's particulars against KVLCC2's own coefficients (Yasukawa & Yoshimura 2015): the
    linear yaw terms within 10 %, the wake within 5 %; the 35 deg turn 10-35 % wider, the 20/20 overshoot within
    2 deg. This is what an estimated hull is worth (2026-11-27: tactical diameter +15 % / +31 %)."""
    k, e = sm.KVLCC2, _kvlcc2_estimated()
    assert e.cb == pytest.approx(k.cb) and e.volume == pytest.approx(k.volume)
    assert e.nv == pytest.approx(k.nv, rel=0.10) and e.nr == pytest.approx(k.nr, rel=0.10)
    assert e.yr == pytest.approx(k.yr, rel=0.15) and e.w_p0 == pytest.approx(k.w_p0, rel=0.05)
    assert e.my == pytest.approx(k.my, rel=0.15)
    for rudder in (35, -35):
        measured, est = sm.turning_circle(k, rudder), sm.turning_circle(e, rudder)
        ratio = est["tactical_diameter"] / measured["tactical_diameter"]
        assert 1.10 < ratio < 1.35
    assert sm.zigzag(e, 20)["osa1"] == pytest.approx(sm.zigzag(k, 20)["osa1"], abs=2.0)


def test_estimated_hulls_hold_their_speed_and_turn_the_right_way():
    for hull in (sm.KCS, _kvlcc2_estimated()):
        ship = sm.Ship.at_speed(hull)
        u0 = ship.u
        for _ in range(300):
            ship.step(1.0)
        assert ship.u == pytest.approx(u0, rel=2e-3) and abs(ship.psi) < 1e-9
        ship.rudder_cmd = math.radians(20)
        for _ in range(200):
            ship.step(1.0)
        assert ship.r > 0 and ship.psi > 0


def test_kcs_particulars():
    k = sm.KCS
    assert (k.lpp, k.beam, k.draught, k.d_prop, k.a_rudder) == (230.0, 32.2, 10.8, 7.9, 115.0)
    assert k.cb == pytest.approx(0.6505, abs=1e-4) and k.volume == pytest.approx(52030.0)
    assert "estimated" in k.source and k.kijima is not None
    assert sm.preset("KCS") is k


def test_generic_hulls_sail_and_turn():
    """The generic waterway ships (ferry, barge, tug, feeder, cruise ship): estimated, they hold their service speed
    on a straight course, answer the rudder the right way and finish a 35 deg turn; their windage is a ship type of
    Blendermann's and lies above the waterline."""
    for name in ("ropax", "barge", "tug", "feeder", "cruise", "tanker"):
        hull = sm.preset(name)
        assert hull.kijima is not None and hull.freeboard > 0 and hull.windage.kind in sm.BLENDERMANN
        assert 0 < hull.windage.s_h < hull.freeboard + 40 and hull.windage.a_lateral > hull.windage.a_front
        ship = sm.Ship.at_speed(hull)
        u0 = ship.u
        for _ in range(300):
            ship.step(0.5)
        assert ship.u == pytest.approx(u0, rel=2e-3) and abs(ship.psi) < 1e-9
        ship.rudder_cmd = math.radians(20)
        for _ in range(200):
            ship.step(0.5)
        assert ship.r > 0 and ship.psi > 0
        assert sm.turning_circle(hull)["tactical_diameter"] is not None


def test_ship_meshes_of_every_style():
    """tools/ship_mesh.py builds every preset ship, its style's parts in place: containers on the feeder, white
    topsides on the ferry and the cruise ship, hatch covers on the barge, no bulb on the barge and the tug."""
    import importlib
    smesh = importlib.import_module("tools.ship_mesh")
    for name, style in smesh.STYLES.items():
        m, f, info = smesh.build_ship(sm.preset(name))
        mats = set(m.parts)
        assert info["style"] == style and {"Antifouling", "Deck", "House", "Glass", "NavRed", "NavGreen"} <= mats
        v = np.concatenate([np.concatenate(p[0]) for p in m.parts.values()])
        assert v[:, 0].max() - v[:, 0].min() == pytest.approx(f.loa, rel=0.05)       # the length overall
        assert v[:, 2].min() >= -f.d - 0.5                                           # nothing below the keel
        if style in ("ropax", "cruise"):
            assert "HullWhite" in mats
        if style == "barge":
            assert "Hatch" in mats and v[:, 2].max() < f.fb + 8.0
    assert smesh.build_ship(sm.preset("FEEDER"))[2]["containers"] > 100


def _bend(hull, speed_kn, turn_deg, leg=800.0, max_s=3000.0):
    """Seconds an MMG ship takes through two 800 m legs with a bend of turn_deg under the autopilot (None: never)."""
    a = math.radians(turn_deg)
    wps = [(leg, 0.0), (leg + leg * math.cos(a), leg * math.sin(a))]
    ship = sm.Ship.at_speed(hull, speed_kn, x=0.0, y=0.0, psi=0.0)
    ship.autopilot = sm.Autopilot(waypoints=wps, reach_m=0.5 * hull.lpp)
    while not ship.autopilot.done:
        if ship.t > max_s:
            return None
        ship.step(1.0)
    return ship.t


@pytest.mark.parametrize("name", ["tug", "feeder", "ropax", "barge", "tanker", "kcs", "cruise"])
def test_every_preset_follows_a_bend_under_the_autopilot(name):
    """2026-12-04: the tug spun on the spot (C_b B/L beyond Kijima's range), and ships circled a waypoint that lay
    inside their turning circle; generated AIS traffic (tools/ais_traffic.py) sails such bends."""
    hull = sm.preset(name)
    for kn, turn in ((4, 60), (9, 110), (12, 20)):
        t = _bend(hull, kn, turn)
        assert t is not None and t < 2.5 * 1600 / (kn * sm.KNOT), (name, kn, turn, t)


def test_the_tug_turns_like_a_tug():
    t = sm.turning_circle(sm.TUG, speed_kn=10)
    assert 1.2 < t["tactical_diameter"] < 3.0 and t["advance"] < 4.5


def test_npd_gusts_have_the_spectrum_s_spread_and_vary_the_ship_s_heading():
    """The NPD (Frøya) spectrum, DNV-RP-C205: 320 (U0/10)^2 m^2/s^2/Hz at its low end, values by hand at 0.01 Hz;
    the sum of sinusoids keeps its variance, is seeded, and stays off unless asked."""
    assert sm.npd_spectrum(1e-9, 10.0) == pytest.approx(320.0, rel=0.02)
    # by hand at 0.01 Hz: f~ = 1.72 (10 m/s), 1.023 (20 m/s); S = 320 (U0/10)^2 / (1 + f~^0.468)^3.561
    assert sm.npd_spectrum(0.01, 10.0) == pytest.approx(16.76, rel=0.01)
    assert sm.npd_spectrum(0.01, 20.0) == pytest.approx(106.4, rel=0.01)
    g = sm.Gust(10.0, seed=3)
    v = np.array([g(t) for t in np.arange(0.0, 3600.0, 0.5)])
    assert v.std() == pytest.approx(g.std, rel=0.1) and 0.06 < g.std / 10.0 < 0.12      # turbulence intensity
    assert abs(v.mean()) < 0.2
    assert sm.Gust(10.0, seed=3)(100.0) == g(100.0) != sm.Gust(10.0, seed=4)(100.0)
    steady = sm.Environment(wind_mps=10.0, wind_from_deg=90.0)
    assert steady.wind_at(100.0) == 10.0 and steady.wind_ne(100.0) == steady.wind_ne()
    gusty = sm.Environment(wind_mps=10.0, wind_from_deg=90.0, gusts=True, gust_seed=3)
    assert gusty.wind_at(100.0) == pytest.approx(10.0 + g(100.0)) and gusty.wind_at() == 10.0
    assert sm.Environment(wind_mps=0.5, gusts=True).wind_at(50.0) >= 0.0
    # in a beam wind the gusts make the heading wander about the autopilot's course, where the steady wind holds it
    heads = {}
    for gusts in (False, True):
        env = sm.Environment(wind_mps=20.0, wind_from_deg=90.0, gusts=gusts, gust_seed=1)
        ship = sm.Ship.at_speed(sm.KVLCC2, env=env)
        ship.autopilot = sm.Autopilot(heading=0.0)
        psi = []
        while ship.t < 1800.0:
            ship.step(1.0)
            if ship.t > 900.0:
                psi.append(math.degrees(ship.psi))
        heads[gusts] = np.std(psi)
    assert heads[True] > heads[False] and heads[True] < 1.0


def test_gust_ti_scales_the_gust_to_the_measured_gust_factor():
    """KNMI 330 (Hoek van Holland): the hour's highest 3-s gust 1.40 times its mean at 10 m/s; NPD gives about 1.26.
    gust_ti scales the gust to a turbulence intensity, its spectrum's shape kept."""
    g0, g = sm.Gust(10.0, 3), sm.Gust(10.0, 3, ti=sm.GUST_TI_HOEK_VAN_HOLLAND)
    assert g.std == pytest.approx(1.34, abs=1e-6) and g0.std < 1.0
    assert np.allclose(g.a / g0.a, g.a[0] / g0.a[0])                      # the same shape
    t = np.arange(0.0, 3600.0, 0.25)
    w = 10.0 + np.array([g(x) for x in t])
    peak = np.convolve(w, np.ones(12) / 12, "valid").max() / w.mean()
    assert 1.3 < peak < 1.5
    env = sm.Environment(wind_mps=10.0, gusts=True, gust_seed=3, gust_ti=0.134)
    assert env.wind_at(100.0) == pytest.approx(10.0 + g(100.0))
    assert sm.Environment(wind_mps=10.0, gusts=True, gust_seed=3).wind_at(100.0) == pytest.approx(10.0 + g0(100.0))


# -- stopping, astern, very low speed, shallow water --------------------------------------------------------------

def test_the_four_quadrant_propeller_against_its_source():
    """Smogeli (2006), Table A.1: the B4-70's bollard coefficients ahead and astern."""
    assert sm.B4_70_KT0 == pytest.approx(0.445, abs=5e-4) and sm.B4_70_KT0R == pytest.approx(0.347, abs=5e-4)
    assert sm.b4_70(0, 1, 1, sm.B4_70_AQ, sm.B4_70_BQ) == pytest.approx(0.0666, abs=5e-5)
    assert sm.b4_70(0, -1, 1, sm.B4_70_AQ, sm.B4_70_BQ) == pytest.approx(-0.0628, abs=5e-5)


@pytest.mark.parametrize("name", ["kvlcc2", "kcs", "feeder", "tanker"])
def test_ahead_the_all_quadrant_model_is_the_mmg_model(name):
    h = sm.preset(name)
    for u, vm, r, delta in ((7.0, 0.0, 0.0, 0.0), (6.0, -0.8, 0.012 * 100 / h.lpp, 0.3), (3.0, 0.4, 0.0, -0.6)):
        args = (h, u, vm, r, delta, 1.4)
        assert sm.forces(*args, all_quadrants=True) == sm.forces(*args)


@pytest.mark.parametrize("name", ["kcs", "ropax", "feeder", "tanker", "cruise", "barge"])
def test_the_crash_stop_against_imo_s_estimate(name):
    """IMO MSC/Circ.1053, Appendix 3: S = A ln(1 + B) + C ship lengths, A = m' / R', B the resistance at the start over
    the astern thrust at rest, C half the way made while the engine reverses; and the criterion of 15 lengths."""
    h = sm.preset(name)
    v = h.service_speed_kn * sm.KNOT
    k = 0.5 * h.rho * h.lpp * h.draught
    a = (h.mass + h.mx * k * h.lpp) / (2.0 * k * h.lpp * h.r0)
    thrust = -sm.quadrant_thrust(h, 0.0, sm.astern_revolutions(h))
    b = k * h.r0 * v * v / thrust
    reverse_s = 3.0 * h.rpm_lag_s                       # 95 % of the revolutions
    s = a * math.log(1.0 + b) + 0.5 * v * reverse_s / h.lpp
    got = sm.crash_stop(h)["track_reach"]
    assert got == pytest.approx(s, rel=0.35) and got < 15.0
    assert 0.4 < b < 1.0                                # the circular: diesel ships 0.6-1.0


def test_she_goes_astern_and_turns_on_the_spot_without_running_away():
    for h in (sm.FEEDER, sm.KVLCC2, sm.TUG):
        s = sm.Ship(h, all_quadrants=True, n_cmd=sm.astern_revolutions(h), rudder_cmd=0.5)
        for _ in range(3600):
            s.step(1.0)
        assert -h.service_speed_kn * sm.KNOT < s.u < -1.0
        s = sm.Ship(h, all_quadrants=True, r=0.02, vm=0.5)       # adrift: the turning and drifting die out
        speeds = []
        for _ in range(3600):
            s.step(1.0)
            speeds.append(s.speed)
        assert abs(s.r) < 1e-3 and abs(s.vm) < 0.1 and speeds[-1] < 0.7 * max(speeds)
    s = sm.Ship.at_speed(sm.FEEDER, 8.0)                          # without all_quadrants: astern counts as stop
    s.n_cmd = -2.0
    s.step(1000.0)
    assert s.n >= 0.0


def test_the_rudder_works_the_other_way_going_astern():
    ahead = sm.force_parts(sm.FEEDER, 3.0, 0.0, 0.0, 0.3, 1.0)["rudder"]
    astern = sm.all_quadrant_parts(sm.FEEDER, -3.0, 0.0, 0.0, 0.3, -1.0)["rudder"]
    assert ahead[2] > 0 > astern[2] and abs(astern[2]) < abs(ahead[2])


def test_shallow_water_widens_the_turn():
    """The trend of Kim et al. (2017), Table 4 (KVLCC2, 35 deg, 7 kn): the tactical diameter grows from h/T 1.8 to 1.5 to
    1.2. Theirs grows more (4.65, 5.74 and 10.75 L against 3.83 L deep)."""
    td = [sm.turning_circle(sm.shallow_hull(sm.KVLCC2, x * sm.KVLCC2.draught), -35, 7.0)["tactical_diameter"]
          for x in (6.0, 1.8, 1.5, 1.2)]
    assert td == sorted(td) and td[-1] > 1.5 * td[0]
    assert sm.shallow_hull(sm.KVLCC2, 200.0) is sm.KVLCC2
    with pytest.raises(ValueError):
        sm.shallow_hull(sm.KVLCC2, 22.0)
