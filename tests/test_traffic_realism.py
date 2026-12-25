"""Smoothed SUMO paths (bridge/animate.py), smoother nets (netsmooth.py), the clip QA (clipcheck.py) and the steadied
follow camera (film.steady_step). No CARLA, no SUMO binary."""
import csv
import math

import pytest

from coupledcarla import clipcheck, film, netsmooth
from coupledcarla.bridge import animate


def kinked_path(v=10.0, dt=0.02, shift=6.0, at=40.0, over=6.0, length=4.9):
    """Body-centre poses of a car at v m/s along x whose lane jumps `shift` m sideways over `over` m at x = at."""
    out, x = [], 0.0
    while x < 120.0:
        u = min(1.0, max(0.0, (x - at) / over))
        y = shift * u
        slope = shift / over if 0.0 < u < 1.0 else 0.0
        out.append((x, y, math.degrees(math.atan(slope))))
        x += v * dt
    return out


def lateral_peak(poses, dt=0.02):
    series = [(i * dt, p[0], p[1], p[2]) for i, p in enumerate(poses)]
    return max((d[1] for d in clipcheck.dynamics(series) if d[3] > 2.0), default=0.0)


def test_participant_smoother_turns_a_lane_jump_into_a_curve():
    raw = kinked_path()
    sm = animate.PathSmoother.participant()
    out = [sm.step(p, 10.0, 4.9, 0.02)[:3] for p in raw]
    assert lateral_peak(raw) > 15.0
    assert lateral_peak(out) < 5.0
    assert sm.snaps == 0
    assert abs(out[-1][1] - raw[-1][1]) < 0.3          # back on SUMO's path afterwards


def test_traffic_smoother_stays_close_and_aims_ahead():
    raw = kinked_path(shift=1.5, over=3.0)
    shapes = [[(0.0, 0.0), (40.0, 0.0), (43.0, -1.5), (200.0, -1.5)]]     # SUMO coordinates (y up)
    sm = animate.PathSmoother()
    out = []
    for p in raw:
        q = animate.path_point(shapes, p[0] + 2.45, animate.look_ahead(10.0))
        out.append(sm.step(p, 10.0, 4.9, 0.02, aim=(q[0], -q[1]))[:3])
    dev = max(math.hypot(a[0] - b[0], a[1] - b[1]) for a, b in zip(raw, out))
    assert dev < 1.2
    assert lateral_peak(out) < lateral_peak(raw)


def test_slow_traffic_shows_sumo_pose():
    sm = animate.PathSmoother()
    assert sm.step((1.0, 2.0, 30.0), 0.5, 4.5, 0.02)[:3] == (1.0, 2.0, 30.0) or \
        math.isclose(sm.step((1.0, 2.0, 30.0), 0.5, 4.5, 0.02)[2], 30.0, abs_tol=1e-6)


def test_a_participant_stopping_off_sumos_path_does_not_slide_sideways():
    # twin_shibuya, 2026-12-03: the taxi braked hard mid-turn 1 m off SUMO's path; pulled onto SUMO's pose in 0.3 s it
    # slid sideways at 9 km/h (5.3 m/s^2)
    sm = animate.PathSmoother.participant()
    out, x, y, v = [], 0.0, 0.0, 3.0
    for i in range(300):
        vy = 0.75 if 60 <= i < 100 else 0.0                     # SUMO changes lane (the smoother lags it) ...
        if i >= 100:
            v = max(0.0, 2.2 - 2.0 * (i - 100) * 0.02)       # ... then brakes hard
        x, y = x + v * 0.02, y + vy * 0.02
        out.append(sm.step((x, y, math.degrees(math.atan2(vy, max(v, 0.1)))), v, 4.9, 0.02)[:3])
    series = [(i * 0.02, p[0], p[1], p[2]) for i, p in enumerate(out)]
    peak = max((d[1] for d in clipcheck.dynamics(series) if d[3] > 0.5 and d[0] > 1.9), default=0.0)
    assert peak < 2.0
    assert sm.snaps == 0


def test_path_point_follows_the_next_lanes_and_shifts_left():
    shapes = [[(0, 0), (10, 0)], [(10, 0), (10, 10)]]
    assert animate.path_point(shapes, 8.0, 4.0) == (10.0, 2.0)
    x, y = animate.path_point(shapes, 2.0, 1.0, lat=0.5)
    assert math.isclose(x, 3.0) and math.isclose(y, 0.5)
    assert animate.path_point([], 0, 1) is None


def test_trailer_cuts_inside_a_turn():
    tr = animate.Trailer()
    # the front drives a quarter circle of radius 10 m; a 10 m bus's rear axle must run inside it
    pts = [(10 * math.sin(a / 100.0 * math.pi / 2), 10 - 10 * math.cos(a / 100.0 * math.pi / 2)) for a in range(101)]
    tr.step((pts[0][0] - 0.1, 0.0), 0.0, 10.0)
    for p in pts:
        tr.step(p, 0.0, 10.0)
    r = math.hypot(tr.rx - 0.0, tr.ry - 10.0)
    assert r < 9.5


def test_trailer_straightens_after_a_lane_change_hop_while_crawling():
    """SUMO changes lanes in one step: a van crawling to a stop at 0.75 m/s hopped 3.25 m sideways and its dragged
    body stood 33 deg off the lane between the two lanes, across the next car, for the rest of the clip (Shibuya
    scramble 2026-12-01). The body starts again on the new lane along SUMO's heading."""
    tr = animate.Trailer()
    for i in range(40):                                  # crawling east along y = 0
        tr.step((0.03 * i, 0.0), 0.0, 5.9, speed=0.75)
    for _ in range(50):                                  # hopped onto the next lane (y = 3.25), standing
        x, y, yaw = tr.step((1.2, 3.25), 0.0, 5.9, speed=0.0)
    assert abs(yaw) < 1.0 and abs(y - 3.25) < 0.05
    tr2 = animate.Trailer()                              # a slow bend still drags the body as before
    for i in range(60):
        a = i / 59.0 * math.pi / 4
        tr2.step((8.0 * math.sin(a), 8.0 - 8.0 * math.cos(a)), 0.0, 5.9, speed=0.75)
    assert tr2.rx is not None


def test_lane_shapes_turn_lefthand_lateral_positions_round(tmp_path):
    """SUMO's lateral lane position is positive to the right in a left-hand net (Shibuya): the look-ahead must
    shift to the right then, or a car changing lanes runs off SUMO's path and swerves back (2026-12-04)."""
    for lh, want in (("true", -0.6), (None, 0.6)):
        f = tmp_path / f"n{lh}.net.xml"
        attr = f' lefthand="{lh}"' if lh else ""
        f.write_text(f'<net version="1.20"{attr}><edge id="e"><lane id="e_0" index="0" length="100" '
                     f'shape="0.00,0.00 100.00,0.00"/></edge></net>')
        ls = animate.LaneShapes(str(f))
        assert ls.lefthand == bool(lh) and ls.lat_left(0.6) == pytest.approx(want)
        q = animate.path_point([ls.shapes["e_0"]], 10.0, 5.0, ls.lat_left(0.6))
        assert q == pytest.approx((15.0, want))          # SUMO's y points north: left of +x is +y


def test_a_standing_body_turns_onto_its_lane():
    """A Sprinter changed lanes while slowing to a stop and stood 23 deg off its lane with its rear in the lane it
    left, where SUMO let a Kia drive up beside it (Shibuya scramble, 2026-12-03): standing, the body turns onto
    its lane about its front, no faster than STANDING_ALIGN_DEG_S."""
    tr = animate.Trailer()
    for i in range(60):                                   # drifting left (+y) onto the next lane while slowing
        tr.step((0.08 * i, 0.05 * i), 0.0, 5.9, speed=1.0)
    front = (0.08 * 59, 0.05 * 59)
    x, y, yaw = tr.step(front, 0.0, 5.9, speed=0.0)
    assert abs(yaw) > 15.0                                 # dragged round: its rear in the old lane
    dt, yaws = 0.05, []
    for _ in range(200):                                   # 10 s standing, the lane along yaw 0
        yaws.append(tr.step(front, 0.0, 5.9, speed=0.0, align=0.0, dt=dt)[2])
    assert all(abs(a - b) <= animate.STANDING_ALIGN_DEG_S * dt + 1e-6 for a, b in zip([yaw] + yaws, yaws))
    assert abs(yaws[-1]) < 0.5
    cx, cy, _ = tr.step(front, 0.0, 5.9, speed=0.0, align=0.0, dt=dt)
    assert math.isclose(cx + 0.5 * 5.9, front[0], abs_tol=1e-6) and math.isclose(cy, front[1], abs_tol=1e-6)
    tr2 = animate.Trailer()                                # no align (mid-turn, or moving): as before
    for i in range(60):
        tr2.step((0.08 * i, 0.05 * i), 0.0, 5.9, speed=1.0)
    before = tr2.step(front, 0.0, 5.9, speed=0.0)[2]
    assert tr2.step(front, 0.0, 5.9, speed=0.0, align=None, dt=dt)[2] == before


def test_lane_yaw_cap_keeps_the_rear_inside_sumos_rectangle():
    for length, width in ((4.55, 2.1), (5.92, 1.99), (10.27, 3.18)):
        cap = animate.lane_yaw_cap(length, width)
        r = math.radians(cap)
        assert 1.0 < cap < 8.0
        assert length * math.sin(r) + 0.5 * width * math.cos(r) == pytest.approx(0.5 * width + animate.FOOTPRINT_EXT_M)
    assert animate.capped_yaw(30.0, 0.0, 5.0) == 5.0 and animate.capped_yaw(-30.0, 0.0, 5.0) == -5.0
    assert animate.capped_yaw(3.0, 0.0, 5.0) == 3.0 and animate.capped_yaw(150.0, 0.0, 5.0) == 150.0
    assert animate.in_footprint((0.0, 0.0, 20.0), None, 4.5, 2.0) == (0.0, 0.0, 20.0)
    x, y, yaw = animate.in_footprint((0.0, 0.0, 20.0), 0.0, 4.5, 2.0)      # turned about the front bumper
    h0 = math.radians(20.0)
    assert yaw == pytest.approx(animate.lane_yaw_cap(4.5, 2.0))
    assert x + 2.25 * math.cos(math.radians(yaw)) == pytest.approx(2.25 * math.cos(h0))
    assert y + 2.25 * math.sin(math.radians(yaw)) == pytest.approx(2.25 * math.sin(h0))


def crab_change(smoother, lane=0.0, length=4.55, width=2.1, dt=0.02, lat=0.3, v_cross=0.1):
    """A Mini edging 3.25 m left onto the next lane at walking pace, as SUMO's sublane model did it
    (lcMaxSpeedLatStanding 0.3 m/s; twin_shibuya 2026-12-05: 3.25 m sideways in 1.3 m of travel), then standing:
    [(t, front (x, y), drawn (x, y, yaw))]. Lanes run along x (CARLA yaw 0), centres at y = 0 and 3.25."""
    out, fx, fy, t = [], 0.0, 0.0, 0.0
    while t < 16.0:
        v = 0.5 if t < 1.0 else v_cross if fy < 3.25 else 0.0
        fx += v * dt
        fy = min(3.25, fy + (lat * dt if t >= 1.0 else 0.0))
        sumo_yaw = math.degrees(math.atan2(lat, v)) if 0.0 < fy < 3.25 else (30.0 if fy >= 3.25 else 0.0)
        h = math.radians(sumo_yaw)
        centre = (fx - 0.5 * length * math.cos(h), fy - 0.5 * length * math.sin(h), sumo_yaw)
        x, y, yaw, _, _ = smoother.step(centre, v, length, dt, lane=lane, width=width)
        out.append((t, (fx, fy), (x, y, yaw)))
        t += dt
    return out


def test_a_car_edging_over_at_walking_pace_stays_in_its_sumo_rectangle():
    """SUMO's sublane model moved a Mini and a Sprinter 3.25 m sideways at 0.1 m/s and kept them 21-32 deg off their
    lane; drawn so (SUMO's angle, the dragged body) their noses stuck a metre into the lane they had left, and a Tesla
    that SUMO let pass there drove through both (twin_shibuya, 2026-12-05). The body now turns at most
    lane_yaw_cap() off its lane, so a car passing in the old lane at its centre keeps clear."""
    from coupledcarla.drivecheck import obb_overlap
    cap = animate.lane_yaw_cap(4.55, 2.1)
    run = crab_change(animate.PathSmoother())
    assert max(abs(p[2][2]) for p in run) <= cap + 1e-6
    for (_, _, a), (_, _, b) in zip(run, run[1:]):          # no jumps: the drawn centre moves smoothly
        assert math.dist(a[:2], b[:2]) < 0.05
    end = run[-1][2]
    assert abs(end[1] + 0.5 * 4.55 * math.sin(math.radians(end[2])) - 3.25) < 0.05    # the front where SUMO has it
    for x in range(-12, 12):                                # a Tesla passing along the old lane's centre
        assert not obb_overlap((end[0] + x * 0.5, 0.0, 0.0, 2.35, 1.05), (end[0], end[1], end[2], 2.28, 1.05), 0.0)
    quick = crab_change(animate.PathSmoother(), lat=0.7, v_cross=1.0)   # 0.7 m/s sideways (refilm57's Mini): the
    for _, (fx, fy), (x, y, yaw) in quick:                  # body keeps up with SUMO's rectangle, not 1.2 m behind
        h = math.radians(yaw)
        assert abs(y + 0.5 * 4.55 * math.sin(h) - fy) < 0.3
    old = crab_change(animate.PathSmoother(), lane=None)    # as before (no lane path known: on a junction)
    assert max(abs(p[2][2]) for p in old) > 15.0
    bus = animate.PathSmoother()                            # a bus is placed as SUMO has it, turned back too
    assert max(abs(p[2][2]) for p in crab_change(bus, length=10.27, width=3.18)) <= \
        animate.lane_yaw_cap(10.27, 3.18) + 1e-6
    fast = animate.PathSmoother()                           # faster than SLOW_MPS SUMO's angle is not touched
    fast.step((0.0, 0.0, 0.0), 8.0, 4.55, 0.02, lane=0.0)
    assert fast.trailer is not None


def test_a_sideways_glide_dies_away_past_walking_pace():
    """A Kia edging over at walking pace sped up past SLOW_MPS mid-change: the glide's sideways speed stopped in one
    tick and the QA saw 4.8 m/s^2 (twin_shibuya_scramble check, 2026-12-05). It now dies away over SLIDE_S."""
    for lat in (0.7, 1.0):
        sm, fx, fy, t, out, dt = animate.PathSmoother(), 0.0, 0.0, 0.0, [], 0.02
        while t < 8.0:
            v = min(4.0, 2.0 + 0.25 * t)                       # through SLOW_MPS at t = 2 s
            fx += v * dt
            moving = t >= 1.0 and fy < 3.25
            fy = min(3.25, fy + (lat * dt if moving else 0.0))
            yaw = math.degrees(math.atan2(lat, v)) if moving else 0.0
            h = math.radians(yaw)
            x, y, yw, _, _ = sm.step((fx - 2.225 * math.cos(h), fy - 2.225 * math.sin(h), yaw), v, 4.45, dt,
                                     lane=0.0, width=1.9)
            out.append((t, x, y, yw))
            t += dt
        assert max(abs(d[1]) for d in clipcheck.dynamics(out) if d[3] > 1.0) < 2.0


def test_lane_shapes_give_the_lane_path_under_the_body(tmp_path):
    """LaneShapes.body_yaw: the chord of the vehicle's path under its body, back onto the junction lane it came
    from; a lane change leaves the parallel lane out; None on a junction and while the body is still in a turn."""
    a = math.radians(10.0)
    f = tmp_path / "n.net.xml"
    f.write_text(f'<net version="1.20"><edge id=":j_0" function="internal"><lane id=":j_0_0" index="0" length="10" '
                 f'shape="{-10 * math.cos(a):.4f},{-10 * math.sin(a):.4f} 0.00,0.00"/><lane id=":j_0_1" index="1" '
                 f'length="10" shape="-7.07,-7.07 0.00,0.00"/></edge><edge id="e"><lane id="e_0" index="0" '
                 f'length="100" shape="0.00,0.00 100.00,0.00"/><lane id="e_1" index="1" length="100" '
                 f'shape="0.00,3.20 100.00,3.20"/></edge></net>')
    ls = animate.LaneShapes(str(f))
    assert ls.body_yaw("v", ":j_0_0", 5.0, 4.0) is None
    yaw = ls.body_yaw("v", "e_0", 2.0, 4.0)                 # the rear still on the junction lane, 10 deg off
    bx, by = -2.0 * math.cos(a), -2.0 * math.sin(a)
    assert yaw == pytest.approx(-math.degrees(math.atan2(0.0 - by, 2.0 - bx)), abs=1e-3)   # CARLA's y points south
    assert ls.body_yaw("v", "e_0", 20.0, 4.0) == pytest.approx(0.0)
    assert ls.body_yaw("v", "e_1", 2.5, 4.0) == pytest.approx(0.0)       # changed lanes: not back onto e_0
    ls.forget("v")
    assert "v" not in ls.behind
    assert ls.body_yaw("w", ":j_0_1", 5.0, 4.0) is None and ls.body_yaw("w", "e_0", 2.0, 4.0) is None  # in a 45 deg turn
    assert ls.body_yaw("w", "e_0", 6.0, 4.0) == pytest.approx(0.0)
    ls.body_yaw("u", ":j_0_0", 9.0, 4.0, want=False)         # through the junction too fast to want it: still noted
    assert ls.body_yaw("u", "e_0", 1.0, 4.0, want=False) is None and ls.behind["u"] == ("e_0", ":j_0_0")


def test_fillet_and_bezier_have_no_kinks():
    sh = [(0.0, 0.0), (20.0, 0.0), (20.0, 20.0)]
    f = netsmooth.fillet(sh)
    turns = [abs(math.degrees(netsmooth._heading(b, c) - netsmooth._heading(a, b))) for a, b, c in zip(f, f[1:], f[2:])]
    assert max(turns) < 20.0
    corner = min(math.dist(p, (20.0, 0.0)) for p in f)
    assert corner <= netsmooth.FILLET_MAX_M + 0.05
    assert min(math.dist(a, b) for a, b in zip(f, f[1:])) >= 0.05
    bz = netsmooth.bezier((0.0, 0.0), (1.0, 0.0), (10.0, 10.0), (0.0, 1.0))
    assert bz[0] == (0.0, 0.0) and math.dist(bz[-1], (10.0, 10.0)) < 1e-9
    assert netsmooth._angle(netsmooth._heading(bz[0], bz[1]), 0.0) < 10.0


def test_plan_drops_a_shift_with_a_straight_alternative_and_slows_one_without():
    base = {"from": "a", "to": "b", "fromLane": 1, "angle": 5.0, "speed": 13.9}
    conns = [dict(base, toLane=1, side=0.2, along=8.8), dict(base, toLane=3, side=6.3, along=7.8),
             dict(base, fromLane=0, toLane=0, side=3.0, along=8.0)]
    deletes, slowed = netsmooth.plan(conns)
    assert [c["toLane"] for c in deletes] == [3]
    assert len(slowed) == 1 and slowed[0]["new_speed"] < 13.9
    assert netsmooth.min_radius([(0, 0), (10, 0)]) is None
    r = netsmooth.min_radius([(10 * math.cos(a / 50), 10 * math.sin(a / 50)) for a in range(80)])
    assert 9.0 < r < 11.0
    assert netsmooth.curve_speed(10.0, 13.9) == round(math.sqrt(netsmooth.CURVE_ACC * 10.0), 2)


def test_steady_step_follows_a_steady_target_and_damps_jitter():
    p, v = (0.0, 0.0, 0.0), (1.4, 0.0, 0.0)
    worst = 0.0
    for i in range(1, 300):
        jitter = 0.1 if i % 7 == 0 else 0.0
        target = (1.4 * i * 0.02, jitter, 0.0)
        p, v = film.steady_step(p, v, target, (1.4, 0.0, 0.0), 0.02, 0.25)
        worst = max(worst, abs(p[1]))
    assert abs(p[0] - 1.4 * 299 * 0.02) < 0.05
    assert worst < 0.03


COLS = ["timestamp", "frame", "actor_id", "kind", "role", "type_id", "pos_x", "pos_y", "pos_z", "rot_pitch",
        "rot_yaw", "rot_roll", "lat", "lon", "vel_x", "vel_y", "vel_z", "speed_kmh"]


def write_trial(tmp_path, rows, cam=None, log=""):
    (tmp_path / "sumo").mkdir()
    (tmp_path / "sumo" / "sumo.log").write_text(log)
    (tmp_path / "events.csv").write_text("timestamp;frame;event;actor_id;detail\n0.0;0;spawn;7;car x sumo:car7\n")
    with open(tmp_path / "frames.csv", "w", newline="") as f:
        w = csv.writer(f, delimiter=";")
        w.writerow(COLS)
        for r in rows:
            w.writerow(r)
    if cam:
        (tmp_path / "film" / "main").mkdir(parents=True)
        with open(tmp_path / "film" / "main" / "camera.csv", "w") as f:
            f.write("t;x;y;z;yaw;pitch\n")
            for c in cam:
                f.write(";".join(str(v) for v in c) + "\n")


def row(t, aid, kind, typ, x, y, yaw, vx=0.0, vy=0.0, role=""):
    return [f"{t:.3f}", int(round(t / 0.02)), aid, kind, role, typ, x, y, 1.0, 0, yaw, 0, 0, 0, vx, vy, 0,
            3.6 * math.hypot(vx, vy)]


def test_clip_check_finds_an_overlap_a_swerve_a_jump_a_teleport_and_jitter(tmp_path):
    rows, cam = [], []
    for i in range(0, 300):
        t = i * 0.02
        # the ego swerves at t 2-2.5 s (2 m sideways in 0.5 s at 10 m/s)
        y = 0.0 if t < 2.0 else (2.0 if t > 2.5 else 4.0 * (t - 2.0))
        rows.append(row(t, "1", "participant", "vehicle.lincoln.mkz_2020", 10 * t, y, 0.0, 10.0, 0.0, "driver"))
        # two cars overlapping in view, one jumping 2 m at t = 4 s
        rows.append(row(t, "7", "car", "vehicle.audi.a2", 20.0, 10.0, 90.0))
        rows.append(row(t, "8", "car", "vehicle.audi.a2", 20.5 + (2.0 if t >= 4.0 else 0.0), 10.0, 90.0))
        cam.append((round(t, 2), 10 * t - 8.0, (0.15 if i % 10 == 0 else 0.0), 3.0, 0.0, -5.0))
    write_trial(tmp_path, rows, cam, "Warning: Teleporting vehicle 'car7'; waited too long (yield), lane='-1_0', "
                                     "time=3.00.\n")
    rep = clipcheck.check_trial(tmp_path, 1.0, 5.0, camera="main", fov=90.0, every=1)
    checks = {p["check"] for p in rep["problems"] if p["in_window"]}
    assert {"overlap", "swerve", "jump", "teleport", "jitter"} <= checks
    assert not rep["ok"]
    assert rep["metrics"]["participants"]["driver"]["max_lat_acc"] > 4.0
    assert rep["metrics"]["sumo"]["teleports_total"] == 1


def test_clip_check_is_quiet_on_smooth_traffic(tmp_path):
    rows, cam = [], []
    for i in range(0, 300):
        t = i * 0.02
        rows.append(row(t, "1", "participant", "vehicle.lincoln.mkz_2020", 10 * t, 0.0, 0.0, 10.0, 0.0, "driver"))
        rows.append(row(t, "7", "car", "vehicle.audi.a2", 10 * t + 15.0, 3.5, 0.0, 10.0, 0.0))
        cam.append((round(t, 2), 10 * t - 8.0, 0.0, 3.0, 0.0, -5.0))
    write_trial(tmp_path, rows, cam)
    rep = clipcheck.check_trial(tmp_path, 1.0, 5.0, camera="main", fov=90.0, every=1)
    assert rep["ok"], rep["problems"]


def test_clip_check_sees_a_vehicle_set_up_and_dropped_but_not_a_ramp(tmp_path):
    """2026-12-12, eindhoven_rush_hour: buses standing at the stops got physics as the filmed car came near, were set
    0.15 m up and bounced on their suspension in view; the position check saw nothing (they did not move sideways)."""
    rows, cam = [], []
    for i in range(0, 300):
        t = i * 0.02
        cam.append((round(t, 2), 0.0, 0.0, 3.0, 0.0, -5.0))
        z = 1.0 if t < 3.0 else 1.0 + max(0.0, 0.15 - 0.5 * (t - 3.0))          # lifted at 3 s, settles
        r = row(t, "31", "bus", "vehicle.mitsubishi.fusorosa", 30.0, 2.0, 90.0)
        r[8] = z
        rows.append(r)
        r = row(t, "32", "car", "vehicle.kia.niro", 10.0 + 10.0 * t, -3.0, 0.0, 10.0, 0.0)  # up a 12 % ramp at 36 km/h
        r[8] = 1.0 + 0.12 * 10.0 * t
        rows.append(r)
    write_trial(tmp_path, rows, cam)
    rep = clipcheck.check_trial(tmp_path, 1.0, 5.0, camera="main", fov=90.0, every=1)
    jumps = [p for p in rep["problems"] if p["check"] == "jump"]
    assert [p["what"].split()[1] for p in jumps] == ["31"] and jumps[0]["blocking"] and "rose 0.15 m" in jumps[0]["what"]


def test_clip_check_sees_a_bus_appear_farther_than_a_car(tmp_path):
    """A vehicle appearing in view counts out to POP_M for a car and proportionally farther for a longer one: a
    minibus spawned 61 m from an orbiting camera above the scramble (main51) was plain on screen and missed."""
    rows, cam = [], []
    for i in range(0, 300):
        t = i * 0.02
        cam.append((round(t, 2), 0.0, 0.0, 30.0, 0.0, -20.0))
        if t >= 3.0:
            rows.append(row(t, "21", "bus", "vehicle.fuso.mitsubishi", 60.0, 2.0, 90.0))
            rows.append(row(t, "22", "car", "vehicle.kia.niro", 55.0, -4.0, 90.0))
        rows.append(row(t, "23", "car", "vehicle.kia.niro", 30.0, 5.0, 90.0) if t < 6.0 else
                    row(t, "24", "walker", "walker.pedestrian.0001", 50.0, 0.0, 0.0))
    write_trial(tmp_path, rows, cam)
    rep = clipcheck.check_trial(tmp_path, 1.0, 5.0, camera="main", fov=90.0, every=1)
    pops = {p["what"].split()[1] for p in rep["problems"] if p["check"] == "jump"}
    assert "21" in pops and "22" not in pops and "24" not in pops
    sizes = {"vehicle.fuso.mitsubishi": {"length": 8.185}, "vehicle.kia.niro": {"length": 4.45}}
    assert clipcheck.pop_distance({"kind": "bus", "type": "vehicle.fuso.mitsubishi"}, sizes) == pytest.approx(72.8, abs=0.1)
    assert clipcheck.pop_distance({"kind": "car", "type": "vehicle.kia.niro"}, sizes) == clipcheck.POP_M
    assert clipcheck.pop_distance({"kind": "walker", "type": "walker.pedestrian.0001"}, sizes) == clipcheck.POP_M


def test_geometry_helpers():
    a = (0.0, 0.0, 0.0, 2.0, 1.0)
    assert clipcheck.box_clearance(a, (0.0, 3.0, 0.0, 2.0, 1.0)) == 1.0
    assert clipcheck.box_clearance(a, (0.5, 0.5, 0.0, 2.0, 1.0)) == 0.0
    assert clipcheck.side_by_side(a, (0.0, 3.0, 0.0, 2.0, 1.0))
    assert not clipcheck.side_by_side(a, (10.0, 0.0, 0.0, 2.0, 1.0))
    assert clipcheck.in_view((0, 0, 0, 2, 0, 0), 20.0, 1.0, 90.0)
    assert not clipcheck.in_view((0, 0, 0, 2, 0, 0), -20.0, 1.0, 90.0)
    assert clipcheck.point_in_polygon(1, 1, [(0, 0), (2, 0), (2, 2), (0, 2)])
    assert clipcheck.sumo_teleports("Teleporting vehicle 'b'; waited too long (jam), lane='x_0', time=5.50.")[0][0] == 5.5
    r = clipcheck.savgol_residual([0.0, 1.0, 4.0, 9.0, 16.0, 25.0, 36.0, 49.0])
    assert all(abs(v) < 1e-9 for v in r)


def test_driver_mix_draws_within_bounds_and_is_repeatable():
    from coupledcarla import drivermix
    a = drivermix.draw("car", drivermix.rng_for("car7", 42))
    assert a == drivermix.draw("car", drivermix.rng_for("car7", 42))
    for k, spec in drivermix.DRAWS["car"].items():
        assert spec[3] <= a[k] <= spec[4]
    bikes = [drivermix.draw("bike", drivermix.rng_for(f"b{i}", 1)) for i in range(2000)]
    share = sum(b["ebike"] for b in bikes) / len(bikes)
    reds = sum(b["red_runner"] for b in bikes) / len(bikes)
    assert abs(share - drivermix.EBIKE_SHARE) < 0.04 and abs(reds - drivermix.RED_RUNNER_SHARE) < 0.04
    e = [b["max_speed"] * 3.6 for b in bikes if b["ebike"]]
    n = [b["max_speed"] * 3.6 for b in bikes if not b["ebike"]]
    assert sum(e) / len(e) > sum(n) / len(n) + 1.0
    assert drivermix.kind_of("bus") == "bus" and drivermix.kind_of("pedestrian") is None


def test_red_runner_bike_type():
    from coupledcarla import drivers
    xml = drivers.bike_red_runner("vehicle.bh.crossbike", "EIDM")
    assert 'id="vehicle.bh.crossbike#red"' in xml and 'jmDriveAfterRedTime="300"' in xml and "probability" not in xml


def test_tomtom_answer_to_site():
    from coupledcarla import tomtomspeeds
    ans = {"flowSegmentData": {"frc": "FRC3", "currentSpeed": 22, "freeFlowSpeed": 31, "confidence": 0.9}}
    s = tomtomspeeds.parse(ans, 45.76, 4.83, 90.0, "Rue X")
    assert s["v50"] == 31.0 and s["heading"] == 90.0 and s["kind"] == "spot"
    assert tomtomspeeds.parse({"flowSegmentData": {"freeFlowSpeed": 30, "roadClosure": True}}, 0, 0, 0, "") is None


def test_bridge_subscribes_to_lane_variables_traci_has():
    import pytest
    traci = pytest.importorskip("traci")
    import re
    from pathlib import Path
    src = (Path(__file__).resolve().parent.parent / "coupledcarla" / "bridge" / "sumo_integration" /
           "sumo_simulation.py").read_text()
    for name in set(re.findall(r"traci\.constants\.(VAR_[A-Z0-9_]+)", src)):
        assert hasattr(traci.constants, name), name


def test_u_turns_are_found():
    import pytest
    pytest.importorskip("carla")
    pytest.importorskip("traci")         # sumodriver imports it
    from coupledcarla import sumodriver

    class N:
        def __init__(self, i):
            self.i = i

    class E:
        def __init__(self, a, b):
            self.a, self.b = a, b

        def getFromNode(self):
            return self.a

        def getToNode(self):
            return self.b
    a, b, c = N(1), N(2), N(3)
    assert sumodriver.has_u_turn([E(a, b), E(b, a)])
    assert not sumodriver.has_u_turn([E(a, b), E(b, c)])


def test_a_bus_pointing_backwards_is_turned_round():
    sm = animate.PathSmoother()
    out = None
    for i in range(100):           # the front drives +x at 3 m/s; SUMO says the bus points -x (yaw 180)
        fx = 0.06 * i
        out = sm.step((fx + 5.0, 0.0, 180.0), 3.0, 10.0, 0.02)     # centre half a length "ahead" of the front
    assert abs(animate.wrap_deg(out[2])) < 1.0 and out[0] < 0.06 * 99


def test_glide_slides_onto_the_target():
    g, xs, arrived = animate.Glide((0.0, 0.0, 0.0, 0.0), (1.2, 0.0, 0.0, 30.0)), [0.0], False
    while not arrived and len(xs) < 500:
        pose, arrived = g.step((1.2, 0.0, 0.0, 30.0))
        xs.append(pose[0])
    assert arrived and pose == (1.2, 0.0, 0.0, 30.0) and 1.0 < 0.02 * len(xs) < 8.0
    v = [(b - a) / 0.02 for a, b in zip(xs, xs[1:])]
    assert all(b >= a for a, b in zip(xs, xs[1:])) and max(v) < 1.0           # no overshoot, a walking pace at most
    assert max(abs(b - a) / 0.02 for a, b in zip([0.0] + v, v)) < 1.05 * animate.GLIDE_ACC   # and no jerk
    # the same way back beside a target that drives on: what is off dies away as it did, the drive is kept
    g = animate.Glide((0.0, 1.2, 0.0, 0.0), (0.0, 0.0, 0.0, 0.0))
    ys = [g.step((0.1 * k, 0.0, 0.0, 0.0))[0] for k in range(1, 200)]
    assert all(abs(p[0] - 0.1 * (k + 1)) < 1e-9 for k, p in enumerate(ys)) and abs(ys[-1][1]) < 0.05
    # a body that settled 6 cm above its pose with physics comes down over ticks, not in one (it showed as a bounce)
    still = (0.0, 0.0, 0.0, 0.0)
    g, zs = animate.Glide((0.0, 0.0, 0.06, 0.0), still), []
    for _ in range(20):
        pose, arrived = g.step(still)
        zs.append(pose[2])
    assert arrived and max(a - b for a, b in zip([0.06] + zs, zs)) <= animate.GLIDE_DZ_M + 1e-9
    pose, _ = animate.Glide((0.0, 0.0, 1.0, 0.0), still).step(still)          # a metre off: over CATCH_TICKS
    assert pose[2] == pytest.approx(1.0 - 1.0 / animate.CATCH_TICKS)
    pose, _ = animate.Glide((0.0, 0.0, 5.0, 0.0), still).step(still)          # another level: at once
    assert pose[2] == pytest.approx(0.0)


def test_a_glide_goes_on_at_the_cars_own_speed():
    """eindhoven_rush_hour 2026-12-25: a car braking behind a lane change, 1.2 m beside its pose, came from 9 km/h to 2
    km/h and 1.2 m/s sideways in one tick (8.1 m/s^2 in the QA)."""
    dt = 0.02
    for vel, go, off in (((2.5, -0.5, 0.0), (1.0, 0.0), (0.6, 1.1)), ((2.5, 0.0, 20.0), (0.0, 0.0), (0.3, -0.5)),
                         ((8.0, 1.0, 0.0), (8.0, 0.0), (-1.2, 0.0))):
        at = lambda k: (off[0] + go[0] * k * dt, off[1] + go[1] * k * dt, 0.0, 0.0)  # noqa: E731,B023
        g, ps = animate.Glide((0.0, 0.0, 0.0, 0.0), at(0), dt, vel=vel), [(-vel[0] * dt, -vel[1] * dt), (0.0, 0.0)]
        arrived, k = False, 0
        while not arrived and k < 1000:
            pose, arrived = g.step(at(k))
            ps.append(pose[:2])
            k += 1
        assert arrived and pose == at(k - 1)
        v = [((b[0] - a[0]) / dt, (b[1] - a[1]) / dt) for a, b in zip(ps, ps[1:])]
        assert max(math.hypot(b[0] - a[0], b[1] - a[1]) / dt for a, b in zip(v, v[1:])) < 3.0 * animate.GLIDE_ACC
    assert animate.velocity_of(object()) is None


def test_placed_only_drops_footprints_without_a_building_mesh(tmp_path):
    import json
    sq = [(0, 0), (10, 0), (10, 10), (0, 10)]
    far = [(100, 100), (110, 100), (110, 110), (100, 110)]
    blds = [(0, 0, 10, 10, sq), (100, 100, 110, 110, far)]
    (tmp_path / "scenery.json").write_text(json.dumps({"items": [[0, 5.0, 5.0, 0, 0, 1, "building"],
                                                                 [1, 50.0, 50.0, 0, 0, 1, "tree"]]}))
    kept = clipcheck.placed_only(blds, tmp_path / "scenery.json")
    assert [b[0] for b in kept] == [0]
    assert clipcheck.placed_only(blds, tmp_path / "missing.json") == blds


# -- the participant in a sharp turn (rail), junction lanes as arcs ---------------------------------------------------

def _turn_path(radius, deg, side, step=0.05):
    """A lane line along +x to the origin, a circular turn of `deg` to the left (side 1) or right (-1), straight on."""
    pts = [(-40.0 + i * step, 0.0) for i in range(int(40 / step))]
    n = int(radius * math.radians(deg) / step)
    for i in range(n + 1):
        a = i * step / radius
        pts.append((radius * math.sin(a), side * (radius - radius * math.cos(a))))
    a = math.radians(deg)
    ex, ey = pts[-1]
    pts += [(ex + math.cos(a) * i * step, ey + side * math.sin(a) * i * step) for i in range(1, int(40 / step))]
    return pts


def _drive_turn(radius, deg, side, aim, v=4.4, length=5.36, width=2.0):
    """SUMO's body (front bumper on the lane line, its angle the chord to where the front was a body length before)
    through the turn, and the participant's smoothed body after it. Returns (innermost distance of a body point
    from the turn's centre: SUMO's, the participant's; the participant's peak lateral acceleration)."""
    pts = _turn_path(radius, deg, side)

    def at(s):
        i = min(int(s / 0.05), len(pts) - 2)
        u = (s - i * 0.05) / 0.05
        return pts[i][0] + u * (pts[i + 1][0] - pts[i][0]), pts[i][1] + u * (pts[i + 1][1] - pts[i][1])

    centre = (0.0, side * radius)

    def inner(x, y, h):
        c, s = math.cos(h), math.sin(h)
        return min(math.dist(centre, (x + a * c - b * s, y + a * s + b * c))
                   for a in (-length / 2, 0.0, length / 2) for b in (-width / 2, width / 2))
    sm = animate.PathSmoother.participant()
    s, dt, sumo_in, part_in, alat = 10.0, 0.02, 1e9, 1e9, 0.0
    end = 0.05 * (len(pts) - 1) - 5.0
    while s < end:
        f, b = at(s), at(s - length)
        h = math.atan2(f[1] - b[1], f[0] - b[0])
        cx, cy = f[0] - 0.5 * length * math.cos(h), f[1] - 0.5 * length * math.sin(h)
        q = at(s + animate.look_ahead(v)) if aim else None        # the bridge's point ahead (None: pipelined)
        ox, oy, oh, wz, vs = sm.step((cx, cy, math.degrees(h)), v, length, dt, aim=q)
        if -15.0 < cx < 25.0:
            sumo_in = min(sumo_in, inner(cx, cy, h))
            part_in = min(part_in, inner(ox, oy, math.radians(oh)))
        alat = max(alat, abs(vs * math.radians(wz)))
        s += v * dt
    return sumo_in, part_in, alat


@pytest.mark.parametrize("side", [1, -1])
@pytest.mark.parametrize("radius,deg", [(7.0, 100.0), (6.0, 90.0), (12.0, 90.0)])
@pytest.mark.parametrize("aim", [True, False])
def test_the_participant_does_not_cut_a_sharp_turn(side, radius, deg, aim):
    # twin_shibuya, 2026-12-05: steered by pure pursuit at SUMO's path 7-9 m ahead of its rear axle, the taxi turned
    # 15-20 deg later than SUMO into a 100 deg left turn of radius 7 m and its rear cut the corner over the kerb
    # (0.5-0.6 m further in than SUMO's own body here); left- and right-hand turns alike
    sumo_in, part_in, alat = _drive_turn(radius, deg, side, aim)
    assert part_in > sumo_in - 0.2, (sumo_in, part_in)
    assert alat < clipcheck.LAT_ACC


def _tight_turn(keep, slow, radius=3.6, deg=101.0, v_slow=0.4, length=5.35, width=2.0, lane_w=3.5):
    """SUMO's chord body (front bumper on the lane line) at 4 m/s through a left turn of `deg` bending at `radius` m,
    braking to v_slow over the share `slow` of the arc, and the participant after it (keep: its keep_m hold).
    Returns (deepest body corner beyond the lane's edges: SUMO's, the participant's; its peak lateral acceleration
    over 2 m/s)."""
    step = 0.05
    pts = [(-30.0 + i * step, 0.0) for i in range(int(30 / step))]
    arc = radius * math.radians(deg)
    for i in range(int(arc / step) + 1):
        a = i * step / radius
        pts.append((radius * math.sin(a), radius - radius * math.cos(a)))
    a, (ex, ey) = math.radians(deg), pts[-1]
    pts += [(ex + math.cos(a) * i * step, ey + math.sin(a) * i * step) for i in range(1, int(30 / step))]

    def at(s):
        i = max(0, min(int(s / step), len(pts) - 2))
        u = (s - i * step) / step
        return pts[i][0] + u * (pts[i + 1][0] - pts[i][0]), pts[i][1] + u * (pts[i + 1][1] - pts[i][1])

    def beyond(x, y, h):
        c, sn = math.cos(h), math.sin(h)
        return max(min(math.hypot(x + da * c - db * sn - q[0], y + da * sn + db * c - q[1]) for q in pts[::4])
                   - lane_w / 2 for da in (-length / 2, length / 2) for db in (-width / 2, width / 2))
    sm = animate.PathSmoother.participant()
    if not keep:
        sm.keep_m = None
    s, dt, v, t, sumo_out, part_out, series = 8.0, 0.02, 4.0, 0.0, 0.0, 0.0, []
    while s < len(pts) * step - 8.0:
        target = v_slow if slow[0] < (s - 30.0) / arc < slow[1] else 4.0
        v = max(target, v - 3.0 * dt) if target < v else min(target, v + 1.5 * dt)
        f, b = at(s), at(s - length)
        h = math.atan2(f[1] - b[1], f[0] - b[0])
        cx, cy = f[0] - 0.5 * length * math.cos(h), f[1] - 0.5 * length * math.sin(h)
        ox, oy, oh, _, _ = sm.step((cx, cy, math.degrees(h)), v, length, dt)
        if -10.0 < cx < 20.0:
            sumo_out = max(sumo_out, beyond(cx, cy, h))
            part_out = max(part_out, beyond(ox, oy, math.radians(oh)))
        series.append((t, ox, oy, oh))
        s, t = s + v * dt, t + dt
    return sumo_out, part_out, max((d[1] for d in clipcheck.dynamics(series) if d[3] > 2.0), default=0.0)


@pytest.mark.parametrize("slow", [(0.35, 0.65), (0.2, 0.5), (0.5, 0.8)])
def test_the_participant_keeps_to_sumos_body_in_a_turn_tighter_than_it_turns(slow):
    # twin_shibuya, 2026-12-05: a junction lane (:1493_0_0, a 101 deg left turn) bends at 3.6 m, CARLA's lane as
    # tight; SUMO's body stays inside it, but the taxi, its curvature changing at a hand's pace, swung 0.7 m wide and,
    # steering back, put its front left corner 0.6 m over the kerb on the other side (QA blocked the clip)
    sumo_out, part_out, alat = _tight_turn(True, slow)
    assert sumo_out == 0.0
    assert part_out < clipcheck.KERB_M, part_out
    assert alat < clipcheck.LAT_ACC
    assert _tight_turn(False, slow)[1] > clipcheck.KERB_M          # what it did without the hold


def test_the_participant_rail_starts_again_after_a_sumo_teleport():
    sm = animate.PathSmoother.participant()
    x = 0.0
    for _ in range(200):
        x += 0.2
        sm.step((x, 0.0, 0.0), 10.0, 4.9, 0.02)
    assert len(sm._rpath) > 10
    out = sm.step((x + 30.0, 5.0, 0.0), 10.0, 4.9, 0.02)       # SUMO teleported it 30 m on
    assert len(sm._rpath) <= 1 and sm.snaps == 1
    for _ in range(100):
        x += 0.2
        out = sm.step((x + 30.0, 5.0, 0.0), 10.0, 4.9, 0.02)
    assert abs(out[1] - 5.0) < 0.05 and abs(out[2]) < 0.5


@pytest.mark.parametrize("deg", [90.0, 100.0, 120.0])
def test_a_redrawn_junction_lane_bends_like_an_arc(deg):
    # twin_shibuya, 2026-12-05: with handles of a third of the chord the redrawn 100 deg left turn ran 1.2 m inside
    # netconvert's own shape and CARLA's lane (its centre 0.7 m over the corner pavement)
    r, a = 10.0, math.radians(deg)
    p3, d1 = (r * math.sin(a), r - r * math.cos(a)), (math.cos(a), math.sin(a))
    arc = netsmooth.bezier((0.0, 0.0), (1.0, 0.0), p3, d1, step=0.2, handle=netsmooth.arc_handle((1.0, 0.0), d1))
    third = netsmooth.bezier((0.0, 0.0), (1.0, 0.0), p3, d1, step=0.2)
    assert all(abs(math.dist(p, (0.0, r)) - r) < 0.05 for p in arc)
    assert min(math.dist(p, (0.0, r)) for p in third) < r - 0.4          # the old curve's cut
    assert netsmooth.arc_handle((1.0, 0.0), (1.0, 0.0)) == pytest.approx(1.0 / 3.0)
    assert netsmooth.arc_handle((1.0, 0.0), (-1.0, 0.0)) == pytest.approx(netsmooth.ARC_HANDLE_MAX)


def test_every_junction_lane_gets_the_speed_of_its_tightest_bend(tmp_path):
    # twin_shibuya, 2026-12-05: junction lane :1479_7_0 (from the OpenDRIVE, 48 m, a 7.9 m bend in it) kept the road's
    # 11.1 m/s, and a car took the bend at 8 m/s^2 lateral (clip QA: swerve, 7.0 m/s^2 at 31 km/h)
    r = 8.0
    bend = [(-20.0 + i, 0.0) for i in range(20)] + [
        (r * math.sin(a), r - r * math.cos(a)) for a in [math.radians(d) for d in range(0, 91, 5)]] + [
        (r, r + i) for i in range(1, 20)]
    fmt = " ".join("%.2f,%.2f" % p for p in bend)
    net = tmp_path / "t.net.xml"
    net.write_text(f"""<?xml version="1.0" encoding="UTF-8"?>
<net version="1.20"><location netOffset="0,0"/>
<edge id=":j_0" function="internal"><lane id=":j_0_0" index="0" speed="11.11" length="48" shape="{fmt}"/></edge>
<edge id=":j_1" function="internal"><lane id=":j_1_0" index="0" speed="11.11" length="20"
 shape="0.00,-5.00 20.00,-5.00"/></edge>
<edge id=":c_0" function="crossing"><lane id=":c_0_0" index="0" speed="2.78" length="10" shape="{fmt}"/></edge>
</net>
""")
    assert netsmooth.slow_bends(net) == 1
    import xml.etree.ElementTree as ET
    speeds = {ln.get("id"): float(ln.get("speed")) for ln in ET.parse(net).getroot().iter("lane")}
    want = math.sqrt(netsmooth.TURN_ACC * netsmooth.min_radius(bend, window=netsmooth.JUNCTION_WINDOW))
    assert speeds[":j_0_0"] == pytest.approx(want, abs=0.01) and speeds[":j_0_0"] < 5.5      # ~3 m/s^2 in the bend
    assert speeds[":j_1_0"] == 11.11 and speeds[":c_0_0"] == 2.78         # straight / a crossing: as they were


def test_redraw_junction_lanes_draws_a_kinked_turn_as_an_arc(tmp_path):
    # a 90 deg turn of radius 10 m that netconvert drew as a straight chord: redrawn, it follows the arc
    net = tmp_path / "t.net.xml"
    net.write_text("""<?xml version="1.0" encoding="UTF-8"?>
<net version="1.20"><location netOffset="0,0"/>
<edge id=":j_0" function="internal"><lane id=":j_0_0" index="0" speed="13.9" length="14.1"
 shape="0.00,0.00 10.00,10.00"/></edge>
<edge id="a" from="n0" to="j"><lane id="a_0" index="0" speed="13.9" length="50" shape="-50.00,0.00 0.00,0.00"/></edge>
<edge id="b" from="j" to="n1"><lane id="b_0" index="0" speed="13.9" length="50" shape="10.00,10.00 10.00,60.00"/>
</edge>
<junction id="j" type="priority" x="5" y="5" shape="-5,-5 20,-5 20,20 -5,20"/>
<connection from="a" to="b" fromLane="0" toLane="0" via=":j_0_0"/>
<connection from=":j_0" to="b" fromLane="0" toLane="0"/>
</net>
""")
    assert netsmooth.redraw_junction_lanes(net, log=lambda *a: None) == 1
    import xml.etree.ElementTree as ET
    ln = [e for e in ET.parse(net).getroot().iter("lane") if e.get("id") == ":j_0_0"][0]
    pts = netsmooth._parse_shape(ln.get("shape"))
    assert all(abs(math.dist(p[:2], (0.0, 10.0)) - 10.0) < 0.1 for p in pts)
    assert float(ln.get("length")) == pytest.approx(10.0 * math.pi / 2, abs=0.2)


def _coarse_turn(step_deg=15.0, cut_m=3.0):
    """CARLA's connecting lane of a 90 deg left turn of radius 10 m from (0, 0) along +x, sampled every step_deg as
    netconvert imports it (--opendrive.internal-shapes), then a straight piece to where netconvert cut the
    outgoing road back for the junction (cut_m on)."""
    pts = [(10.0 * math.sin(math.radians(a)), 10.0 - 10.0 * math.cos(math.radians(a)))
           for a in [i * step_deg for i in range(int(90 / step_deg) + 1)]]
    return pts + [(10.0, 10.0 + cut_m)]


def test_ease_shape_keeps_carlas_lane_and_smooths_its_corners():
    pts = _coarse_turn()
    new = netsmooth.ease_shape(pts, (1.0, 0.0), (0.0, 1.0))
    assert new[0] == pts[0] and new[-1] == pts[-1]
    assert netsmooth._kink(new, 0.0, math.pi / 2) <= netsmooth.KINK_DEG < netsmooth._kink(pts, 0.0, math.pi / 2)
    # on the arc's polygon (its chords lie at most 0.09 m inside the circle) or the straight piece after it
    for x, y in new:
        d = abs(math.dist((x, y), (0.0, 10.0)) - 10.0) if y <= 10.0 else abs(x - 10.0)
        assert d < 0.25, (x, y)
    assert netsmooth.ease_shape([(0.0, 0.0), (1.0, 0.0)], (1.0, 0.0), (1.0, 0.0)) is None     # too short


def test_redraw_keeps_a_junction_lane_drawn_from_the_opendrive(tmp_path):
    # twin_shibuya, 2026-12-05: netconvert's own junction lane for the taxi's 100 deg left turn ran 1.6 m inside
    # CARLA's lane; with the OpenDRIVE's shape (connection shape=...) it lies on it, and the redraw must not swap it
    # for a curve between its ends
    shape = _coarse_turn()
    fmt = " ".join(f"{x:.2f},{y:.2f}" for x, y in shape)
    net = tmp_path / "t.net.xml"
    net.write_text(f"""<?xml version="1.0" encoding="UTF-8"?>
<net version="1.20"><location netOffset="0,0"/>
<edge id=":j_0" function="internal"><lane id=":j_0_0" index="0" speed="13.9" length="18.7" shape="{fmt}"/></edge>
<edge id="a" from="n0" to="j"><lane id="a_0" index="0" speed="13.9" length="50" shape="-50.00,0.00 0.00,0.00"/></edge>
<edge id="b" from="j" to="n1"><lane id="b_0" index="0" speed="13.9" length="47" shape="10.00,13.00 10.00,60.00"/>
</edge>
<junction id="j" type="priority" x="5" y="5" shape="-5,-5 20,-5 20,20 -5,20"/>
<connection from="a" to="b" fromLane="0" toLane="0" via=":j_0_0" shape="{fmt}"/>
<connection from=":j_0" to="b" fromLane="0" toLane="0"/>
</net>
""")
    assert netsmooth.redraw_junction_lanes(net, log=lambda *a: None) == 1
    import xml.etree.ElementTree as ET
    root = ET.parse(net).getroot()
    ln = [e for e in root.iter("lane") if e.get("id") == ":j_0_0"][0]
    pts = netsmooth._parse_shape(ln.get("shape"))
    mid = [p for p in pts if 3.0 < p[0] < 9.0]
    assert mid and all(abs(math.dist(p[:2], (0.0, 10.0)) - 10.0) < 0.25 for p in mid)
    conn = [c for c in root.iter("connection") if c.get("via") == ":j_0_0"][0]
    assert conn.get("shape") == ln.get("shape")                     # netconvert's later passes keep it
    assert float(ln.get("length")) == pytest.approx(10.0 * math.pi / 2 + 3.0, abs=0.3)


def _gap_net(tmp_path, via, a, b, xodr=None):
    """A net with one junction lane `via` from lane a_0 to lane b_0 (shapes as point lists; the connection carries
    the OpenDRIVE's shape, as --opendrive.internal-shapes writes it), and map.xodr beside it when given."""
    fmt = netsmooth._fmt_shape
    net = tmp_path / "map.net.xml"
    net.write_text(f"""<?xml version="1.0" encoding="UTF-8"?>
<net version="1.20"><location netOffset="0.00,0.00"/>
<edge id=":j_0" function="internal"><lane id=":j_0_0" index="0" speed="13.9" length="{netsmooth.polyline_length(via):.2f}"
 shape="{fmt(via)}"/></edge>
<edge id="-3" from="n0" to="j"><lane id="-3_0" index="0" speed="13.9" length="50" shape="{fmt(a)}"/></edge>
<edge id="-7" from="j" to="n1"><lane id="-7_0" index="0" speed="13.9" length="50" shape="{fmt(b)}"/></edge>
<junction id="j" type="priority" x="5" y="5" shape="-60,-60 90,-60 90,90 -60,90"/>
<connection from="-3" to="-7" fromLane="0" toLane="0" via=":j_0_0" shape="{fmt(via)}"/>
<connection from=":j_0" to="-7" fromLane="0" toLane="0"/>
</net>
""")
    if xodr:
        (tmp_path / "map.xodr").write_text(xodr)
    return net


def _joined(net):
    import xml.etree.ElementTree as ET
    root = ET.parse(net).getroot()
    ln = [e for e in root.iter("lane") if e.get("id") == ":j_0_0"][0]
    conn = [c for c in root.iter("connection") if c.get("via") == ":j_0_0"][0]
    return netsmooth._parse_shape(ln.get("shape")), float(ln.get("length")), conn.get("shape")


def test_a_junction_lane_that_ends_short_of_its_road_is_joined_to_it(tmp_path):
    # twin_shibuya, 2026-12-05: the OpenDRIVE's connecting road (:1466_3_0) ended where CARLA's road 272 begins,
    # but netconvert had cut its edge -272 back to 0.2 m at the scramble's outline, 15.1 m on: SUMO's bus jumped
    # 15 m in a tick and its CARLA body was slid after it through the crowd at the corner (41 walkers knocked over)
    net = _gap_net(tmp_path, [(0.0, 0.0), (10.0, 0.0)], [(-50.0, 0.0), (0.0, 0.0)], [(25.0, 0.0), (75.0, 0.0)])
    netsmooth.redraw_junction_lanes(net, log=lambda *a: None)
    pts, length, conn = _joined(net)
    assert pts[0] == pytest.approx((0.0, 0.0)) and pts[-1] == pytest.approx((25.0, 0.0))
    assert all(abs(p[1]) < 0.01 for p in pts)                    # straight on along the road
    assert length == pytest.approx(25.0, abs=0.1)                # SUMO drives the extra 15 m
    assert netsmooth._parse_shape(conn) == pts                   # netconvert's later passes keep it


def test_the_piece_that_joins_a_junction_lane_runs_on_carlas_lane(tmp_path):
    # the cut-back road bends (12 m straight, then an 8 m radius curve): the piece follows its lane, 1.5 m left of
    # the reference line, where an even curve between the two directions would cut the bend
    xodr = """<?xml version="1.0"?><OpenDRIVE><header/>
<road id="7" length="20" junction="-1"><planView>
<geometry s="0" x="10" y="-1.5" hdg="0" length="12"><line/></geometry>
<geometry s="12" x="22" y="-1.5" hdg="0" length="8"><arc curvature="0.125"/></geometry></planView>
<lanes><laneSection s="0"><left><lane id="1" type="driving"><width sOffset="0" a="3" b="0" c="0" d="0"/></lane>
</left></laneSection></lanes></road></OpenDRIVE>"""
    from coupledcarla import odroutline
    road = odroutline.parse(xodr)[0][0]

    def lane_pt(s):
        x, y, h = road.ref(s)
        return x - 1.5 * math.sin(h), y + 1.5 * math.cos(h)

    b0, b1 = lane_pt(19.0), lane_pt(20.0)
    net = _gap_net(tmp_path, [(0.0, 0.0), (10.0, 0.0)], [(-50.0, 0.0), (0.0, 0.0)], [b0, b1], xodr=xodr)
    netsmooth.redraw_junction_lanes(net, log=lambda *a: None)
    pts, _, _ = _joined(net)
    assert pts[-1] == pytest.approx(b0, abs=0.01)
    piece = [p for p in pts if p[0] > 10.5]
    assert len(piece) > 10
    assert all(abs(netsmooth._project(road, p, (0.0, 0.0))[1] - 1.5) < 0.1 for p in piece)
    # without the OpenDRIVE: an arc-like curve, which strays off the lane in the bend
    bez = netsmooth._bridge((9.0, 0.0), (10.0, 0.0), b0, b1)
    assert max(abs(netsmooth._project(road, p, (0.0, 0.0))[1] - 1.5) for p in bez) > 0.2


def test_a_junction_lane_is_trimmed_moved_or_redrawn_onto_the_lanes_it_joins(tmp_path):
    turn = [(0.0, 0.0), (15.0, 0.0), (20.0, 2.0), (25.0, 10.0)]
    out = [(25.0, 10.0), (25.0, 60.0)]
    # twin_shibuya's edge -344 ran on 53.8 m along the junction lane that began on it: trimmed where it ends
    net = _gap_net(tmp_path, turn, [(-50.0, 0.0), (10.0, 0.0)], out)
    netsmooth.redraw_junction_lanes(net, log=lambda *a: None)
    pts, length, _ = _joined(net)
    assert pts[0] == pytest.approx((10.0, 0.0)) and length < netsmooth.polyline_length(turn) - 9.0
    # a few decimetres to the side (most gaps in twin_eindhoven): its end moved onto the lane, its shape kept
    sub = tmp_path / "moved"
    sub.mkdir()
    net = _gap_net(sub, turn, [(-50.0, 0.8), (0.0, 0.8)], out)
    netsmooth.redraw_junction_lanes(net, log=lambda *a: None)
    pts, _, _ = _joined(net)
    assert pts[0] == pytest.approx((0.0, 0.8)) and pts[-1] == pytest.approx((25.0, 10.0))
    assert min(math.dist(p[:2], (20.0, 2.0)) for p in pts) < 0.5
    # 12 m to the side: a curve from the lane before to the lane after
    sub = tmp_path / "redrawn"
    sub.mkdir()
    net = _gap_net(sub, turn, [(-50.0, 12.0), (0.0, 12.0)], out)
    netsmooth.redraw_junction_lanes(net, log=lambda *a: None)
    pts, length, _ = _joined(net)
    assert pts[0] == pytest.approx((0.0, 12.0)) and pts[-1] == pytest.approx((25.0, 10.0))
    assert length == pytest.approx(netsmooth.polyline_length(pts), abs=0.05)
    assert max(math.dist(p[:2], q[:2]) for p, q in zip(pts, pts[1:])) < 2.0


def test_a_crawling_front_drifting_backwards_does_not_turn_the_body_round():
    """Just onto a junction lane at 0.1 m/s, SUMO's front drifted 0.06-0.2 m backwards against its heading every
    0.1 s (lane position +0.01 m) and the Trailer took that for its travel: the body was turned round, 150-170 deg
    in one tick (Hoek van Holland replay 2026-12-05: car192 at 96.0 s, bikewin33 at 138.9 s; tools/pose_jump.py)."""
    for length in (4.6, 1.8):
        tr = animate.Trailer()
        for i in range(50):                                  # driving east at 2 m/s, then slowing
            tr.step((0.04 * i, 0.0), 0.0, length, speed=2.0)
        x0 = 0.04 * 49
        yaws = []
        for i in range(50):                                  # 1 s: the front drifts west 0.15 m per 0.1 s
            yaws.append(tr.step((x0 - 0.03 * i, 0.0), 0.0, length, speed=0.1)[2])
        assert max(abs(animate.wrap_deg(y)) for y in yaws) < 1.0
    tr = animate.Trailer()                                    # moving: a front going the other way still turns it
    for i in range(50):
        tr.step((0.04 * i, 0.0), 0.0, 4.6, speed=2.0)
    for i in range(50):                                       # (above TRAILER_TRUST_MPS SUMO's heading wins again)
        y = tr.step((1.96 - 0.02 * i, 0.0), 0.0, 4.6, speed=1.0)[2]
    assert abs(animate.wrap_deg(y - 180.0)) < 1.0


def test_a_lane_that_runs_on_past_the_next_lanes_start_is_trimmed_back(tmp_path):
    """Hoek van Holland, 2026-12-06: netconvert ended edge -1323 1.15 m beyond the start of the 0.2 m edge -1350 at a
    plain join node (one way on), so the junction lane between them ran backwards and SUMO turned a scooter 180 deg
    and back in 0.6 s at 5 m/s; its smoothed CARLA body fell behind and snapped 3.4 m every 0.7 s (station clip QA).
    The lane before is trimmed back to the next lane's start: the junction lane goes forward."""
    import xml.etree.ElementTree as ET
    via = [(10.5, 0.3), (9.4, 0.1)]                                     # backwards, as netconvert + the join drew it
    net = _gap_net(tmp_path, via, [(-40.0, 0.0), (10.5, 0.0)], [(9.4, 0.1), (40.0, 0.1)])
    netsmooth.redraw_junction_lanes(net, log=lambda *a: None)
    root = ET.parse(net).getroot()
    lanes = {e.get("id"): e for e in root.iter("lane")}
    before = netsmooth._parse_shape(lanes["-3_0"].get("shape"))
    pts, length, _ = _joined(net)
    assert before[-1][0] == pytest.approx(8.4, abs=0.01) and float(lanes["-3_0"].get("length")) == pytest.approx(48.4, abs=0.01)
    assert netsmooth._angle(netsmooth._heading(pts[0], pts[-1]), 0.0) < 10.0       # across, keeping the heading
    assert pts[0] == pytest.approx(before[-1]) and pts[-1] == pytest.approx((9.4, 0.1))
    xs = [p[0] for p in before + pts]
    assert all(b >= a - 1e-6 for a, b in zip(xs, xs[1:]))               # forward all the way
    assert netsmooth.overshoot_cut([(0.0, 0.0), (10.0, 0.0)], [(12.0, 0.0), (20.0, 0.0)]) is None   # a gap ahead
    assert netsmooth.overshoot_cut([(0.0, 0.0), (10.0, 0.0)], [(9.0, 5.0), (9.0, 20.0)]) is None    # beside, turning


def test_a_lane_running_on_over_another_road_is_cut_back_to_its_edge_end(tmp_path):
    # 2026-12-12, eindhoven_rush_hour (CARLA 1.0): Eindhoven centre's -5933 ended at junction 168 (Kennedyplein) but its
    # lanes ran on 41.8 m over the start of -5662; SUMO's ego, waiting at the light at the end of -5933_3, stood on the
    # cars queued on -5662 (another road to SUMO), and in CARLA the autopilot car drove into them
    import xml.etree.ElementTree as ET
    fmt = netsmooth._fmt_shape
    a = [(-50.0, 0.0), (0.0, 0.0), (40.0, 0.0)]          # edge -3 ends at x = 0, its lane runs on to 40
    b = [(25.0, -8.0), (30.0, 0.0), (35.0, 10.0)]        # -7 leaves the junction across that run-on piece
    c = [(-50.0, 30.0), (-10.0, 30.0)]                   # -9's lane runs on past its end over nothing: kept
    via = [(40.0, 0.0), (30.0, -4.0), (25.0, -8.0)]      # the junction lane turned back in a hairpin
    net = tmp_path / "map.net.xml"
    net.write_text(f"""<?xml version="1.0" encoding="UTF-8"?>
<net version="1.20"><location netOffset="0.00,0.00"/>
<edge id=":j_0" function="internal"><lane id=":j_0_0" index="0" speed="13.9" length="20" shape="{fmt(via)}"/></edge>
<edge id="-3" from="n0" to="j" shape="-50.00,0.00 0.00,0.00"><lane id="-3_0" index="0" speed="13.9" length="90" shape="{fmt(a)}"/></edge>
<edge id="-7" from="j" to="n1"><lane id="-7_0" index="0" speed="13.9" length="20" shape="{fmt(b)}"/></edge>
<edge id="-9" from="n2" to="j" shape="-50.00,30.00 -20.00,30.00"><lane id="-9_0" index="0" speed="13.9" length="40" shape="{fmt(c)}"/></edge>
<junction id="j" type="priority" x="10" y="0" shape="0,-10 40,-10 40,10 0,10"/>
<connection from="-3" to="-7" fromLane="0" toLane="0" via=":j_0_0"/>
<connection from=":j_0" to="-7" fromLane="0" toLane="0"/>
</net>
""")
    netsmooth.redraw_junction_lanes(net, log=lambda *a: None)
    lanes = {e.get("id"): e for e in ET.parse(net).getroot().iter("lane")}
    cut = netsmooth._parse_shape(lanes["-3_0"].get("shape"))
    assert cut[-1] == pytest.approx((0.0, 0.0)) and float(lanes["-3_0"].get("length")) == pytest.approx(50.0, abs=0.01)
    assert netsmooth._parse_shape(lanes["-9_0"].get("shape"))[-1] == pytest.approx((-10.0, 30.0))   # over nothing
    pts = netsmooth._parse_shape(lanes[":j_0_0"].get("shape"))
    assert pts[0] == pytest.approx((0.0, 0.0)) and pts[-1] == pytest.approx((25.0, -8.0))
    xs = [p[0] for p in pts]
    assert all(q >= p - 1e-6 for p, q in zip(xs, xs[1:]))                 # forward, no hairpin


def test_bikes_get_the_turn_speed_of_junction_lanes():
    # 2026-12-13, twin_tue_campus: a bike with drivermix's speedFactor took junction 1202's 4.2 m/s left turn at
    # 5.6 m/s and its CARLA bike swerved; the bike class now gets the turn's speed / the factor on such junction lanes
    import xml.etree.ElementTree as ET
    from coupledcarla import drivermix
    arc = " ".join(f"{6 * math.sin(a / 10):.2f},{6 - 6 * math.cos(a / 10):.2f}" for a in range(0, 16))
    root = ET.fromstring(
        '<net><location/><edge id="a"><lane id="a_0" speed="8" shape="0,-10 0,0"/></edge>'
        f'<edge id=":j_0" function="internal"><lane id=":j_0_0" speed="8.33" shape="{arc}"/></edge>'
        '<edge id=":j_1" function="internal"><lane id=":j_1_0" speed="8.33" shape="0,0 0,10"/></edge>'
        f'<edge id=":j_2" function="internal"><lane id=":j_2_0" speed="8.33" allow="passenger" shape="{arc}"/></edge>'
        '</net>')
    assert netsmooth.bike_turn_speeds(root) == 1               # the turn; not the straight one, not a car-only one
    turn = root.find("edge[@id=':j_0']")
    (t,) = root.findall("type")
    v = float(t.find("restriction").get("speed"))
    assert t.get("id") == turn.get("type") and t.find("restriction").get("vClass") == "bicycle"
    assert v * drivermix.BIKE_SPEED_FACTOR == pytest.approx(math.sqrt(netsmooth.TURN_ACC * 6.0), abs=0.2)
    assert list(root).index(t) == 1                            # before the edges: SUMO builds lanes as it reads
    assert root.find("edge[@id=':j_1']").get("type") is None and root.find("edge[@id=':j_2']").get("type") is None
    assert netsmooth.bike_turn_speeds(root) == 0 and len(root.findall("type")) == 1      # once


def test_bezier_between_a_3d_and_a_2d_point():
    """DelftCentre (2026-12-13): a junction lane's shape mixed 3D and 2D points, bezier() subtracted None from a
    height, and the whole net went unsmoothed. An end without a height takes the other's."""
    from coupledcarla.netsmooth import bezier
    pts = bezier((0.0, 0.0, 1.5), (1.0, 0.0), (10.0, 5.0), (0.0, 1.0))
    assert all(len(p) == 3 and abs(p[2] - 1.5) < 1e-9 for p in pts)
    assert bezier((0.0, 0.0), (1.0, 0.0), (10.0, 5.0), (0.0, 1.0))[-1] == (10.0, 5.0)


def _hairpin_steps(sm, v=5.0, length=1.84, r=1.0, turn=270.0, dt=0.02):
    """Largest step of the shown body beyond SUMO's own, on a path that turns by `turn` deg at radius r (a bike lane
    round a corner of 0.2-0.4 m long edges; delft_centre_twin's 295/296/297, 2026-12-23)."""
    x, y, h, prev, worst = 0.0, 0.0, 0.0, None, 0.0
    left = math.radians(turn)
    for i in range(500):
        if i > 100 and left > 0.0:
            d = min(left, v * dt / r)
            h, left = h + d, left - d
        x, y = x + v * dt * math.cos(h), y + v * dt * math.sin(h)
        at = (x - length / 2 * math.cos(h), y - length / 2 * math.sin(h), math.degrees(h))
        p = sm.step(at, v, length, dt)
        if prev is not None:
            worst = max(worst, math.hypot(p[0] - prev[0], p[1] - prev[1]) - v * dt)
        prev = p
    assert math.hypot(prev[0] - at[0], prev[1] - at[1]) < 0.3          # back on SUMO's path in the end
    return worst


def test_a_bike_leaving_a_hairpin_glides_back_and_never_hops(monkeypatch):
    # delft_canal 2026-12-23: the shown bikes left the hairpin up to 3 m wide and hopped back up to 3.8 m in one tick
    sm = animate.PathSmoother()
    assert _hairpin_steps(sm) < 0.15
    monkeypatch.setattr(animate, "BIKE_M", 0.0)              # as before: a bike steered like a car ...
    sm = animate.PathSmoother()
    assert _hairpin_steps(sm) < 0.15 and sm.eased > 0        # ... has to restart, and glides over
    monkeypatch.setattr(animate, "EASE_MAX_M", 0.0)
    assert _hairpin_steps(animate.PathSmoother()) > 0.3      # the old hop


def test_a_vehicle_sumo_itself_moves_far_jumps_with_it():
    sm = animate.PathSmoother()
    for i in range(50):
        sm.step((0.1 * i, 0.0, 0.0), 5.0, 1.84, 0.02)
    p = sm.step((60.0, 40.0, 90.0), 5.0, 1.84, 0.02)         # a teleport in SUMO: no glide across the map
    assert math.hypot(p[0] - 60.0, p[1] - 40.0) < 0.3 and sm.eased == 0
