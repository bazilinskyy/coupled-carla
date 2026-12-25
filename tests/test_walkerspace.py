"""Personal space, avoidance, formations, corners and the walker measures (coupledcarla/walkerspace.py, peds77)."""
import math
import random

import pytest

np = pytest.importorskip("numpy")

from coupledcarla import crowdpeds as cp  # noqa: E402
from coupledcarla import walkerspace as ws  # noqa: E402


def _walk(starts, goals, speeds, steps=200, dt=0.08, keep_left=False, groups=None):
    """A kinematic run of avoid + smooth: [(x, y)] per walker per step."""
    pos = [list(p) for p in starts]
    vel = [[0.0, 0.0] for _ in starts]
    prev = [(None, 0.0) for _ in starts]
    groups = groups or [-1] * len(starts)
    track = []
    for _ in range(steps):
        reqs, others = [], []
        for i, (p, g, v) in enumerate(zip(pos, goals, speeds)):
            d = math.hypot(g[0] - p[0], g[1] - p[1])
            e = ((g[0] - p[0]) / d, (g[1] - p[1]) / d) if d > 0.3 else (0.0, 0.0)
            reqs.append((p[0], p[1], e[0], e[1], v if d > 0.3 else 0.0, groups[i], 0.25, None))
            others.append((p[0], p[1], vel[i][0], vel[i][1], groups[i], 0.25))
        out = ws.avoid(reqs, others, keep_left=keep_left)
        for i, ((dx, dy), sp) in enumerate(out):
            (dx, dy), sp = ws.smooth(prev[i][0], prev[i][1], (dx, dy), sp, dt)
            prev[i] = ((dx, dy), sp)
            vel[i] = [dx * sp, dy * sp]
            pos[i][0] += dx * sp * dt
            pos[i][1] += dy * sp * dt
        track.append([tuple(p) for p in pos])
    return track


def _min_gap(track, a, b):
    return min(math.hypot(f[a][0] - f[b][0], f[a][1] - f[b][1]) for f in track)


def test_head_on_walkers_pass_on_the_keep_side_without_touching():
    track = _walk([(0.0, 0.0), (12.0, 0.02)], [(12.0, 0.0), (0.0, 0.02)], [1.3, 1.3])
    assert _min_gap(track, 0, 1) > 0.6                   # bodies 0.5 m: they never touch
    mid = min(range(len(track)), key=lambda i: abs(track[i][0][0] - track[i][1][0]))
    assert track[mid][0][1] > track[mid][1][1]           # walker 0 (going +x) passed on its right (+y in CARLA)
    track = _walk([(0.0, 0.0), (12.0, 0.02)], [(12.0, 0.0), (0.0, 0.02)], [1.3, 1.3], keep_left=True)
    mid = min(range(len(track)), key=lambda i: abs(track[i][0][0] - track[i][1][0]))
    assert track[mid][0][1] < track[mid][1][1]           # Japan, UK: on the left
    assert all(f[0][0] > 11.0 and f[1][0] < 1.0 for f in track[-1:])     # both arrived


def test_a_faster_walker_overtakes_a_slower_one():
    track = _walk([(0.0, 0.0), (3.0, 0.0)], [(30.0, 0.0), (30.0, 0.0)], [1.6, 0.8], steps=250)
    assert _min_gap(track, 0, 1) > 0.55
    assert track[-1][0][0] > track[-1][1][0] + 1.0       # it got past


def test_a_follower_closes_up_to_the_walker_ahead_but_never_into_it():
    # straight behind a slower walker, too close to pass: it walks at that pace once close, and closes a gap first
    # (a hard pace match from 0.6 m beyond the bodies chained through the scramble's crowd: 0.65 m/s, scramble77)
    reqs = [(0.0, 0.0, 1.0, 0.0, 1.3, -1, 0.25, None)]
    far = ws.avoid(reqs, [(0.0, 0.0, 1.3, 0.0, -1, 0.25), (1.2, 0.0, 0.8, 0.0, -1, 0.25)])[0][1]
    near = ws.avoid(reqs, [(0.0, 0.0, 1.3, 0.0, -1, 0.25), (0.65, 0.0, 0.8, 0.0, -1, 0.25)])[0][1]
    assert far > 0.95                      # 0.7 m beyond the bodies: closes up faster than the 0.8 ahead
    assert near <= 0.8 + 1e-6              # 0.15 m: no faster than the walker ahead


def test_crossing_flows_keep_their_distance():
    rng = random.Random(3)
    starts, goals = [], []
    for i in range(12):                                  # two flows at right angles, 6 each
        starts.append((-8.0 - rng.random() * 3, -2.5 + i % 6))
        goals.append((12.0, -2.5 + i % 6))
    for i in range(12, 24):
        starts.append((-2.5 + i % 6, -8.0 - rng.random() * 3))
        goals.append((-2.5 + i % 6, 12.0))
    starts = [starts[i] for i in list(range(6)) + list(range(12, 18))]
    goals = [goals[i] for i in list(range(6)) + list(range(12, 18))]
    track = _walk(starts, goals, [1.3] * 12, steps=300)
    worst = min(_min_gap(track, a, b) for a in range(12) for b in range(a + 1, 12))
    assert worst > 0.45                                  # bodies may brush, not interpenetrate (2 x 0.23 m)


def test_group_members_walk_abreast_and_line_up_when_squeezed():
    assert ws.formation_offset(2, 1, 0.0) == (0.75, 0.0)
    r, b = ws.formation_offset(3, 2, 1.0)
    assert abs(r) < 0.2 and b > 1.5                       # in a line behind
    assert ws.crowding(0, 0, 1, 0, [(1.5, 0.2, -1.2, 0.0, -1, 0.25)]) > 0.3      # someone coming in its lane
    assert ws.crowding(0, 0, 1, 0, [(1.5, 0.2, -1.2, 0.0, 7, 0.25)], own_group=7) == 0.0


def test_smooth_limits_turn_rate_and_braking_into_a_turn():
    (dx, dy), sp = ws.smooth((1.0, 0.0), 1.3, (-1.0, 0.01), 1.3, 0.08)
    assert math.degrees(math.atan2(dy, dx)) == pytest.approx(ws.TURN_DEG_S * 0.08, abs=0.5)
    assert sp < 1.3
    assert ws.smooth((1.0, 0.0), 0.1, (-1.0, 0.0), 1.3, 0.08)[0] == (-1.0, 0.0)   # standing: turns on the spot


def test_gap_uses_body_ellipses():
    a = (0.0, 0.0, (1.0, 0.0), "walker.pedestrian.0030")
    side = (0.5, 0.0, (1.0, 0.0), "x")
    beside = (0.0, 0.4, (1.0, 0.0), "x")
    assert ws.gap(a, side) > 0 > ws.gap(a, beside)        # free in file at 0.5 m, overlapping abreast at 0.4 m


def test_measures_find_overlaps_stuck_walkers_and_u_turns():
    samples = []
    for i in range(60):
        t = i * ws.SAMPLE_S
        rows = {"1": (0.0, 0.0, 0.0, 0.0, "w", 1.0, 0.0),             # pushing (told 1 m/s) and going nowhere
                "2": (0.2, 0.0, 0.0, 180.0, "w", 0.0, 0.0),           # overlapping it, standing
                "3": (10.0 + (1.2 * t if t < 6 else 1.2 * (12 - t)), 5.0, 0.0, 0.0, "w", 1.2, 0.0)}  # U-turn at 6 s
        samples.append((t, rows))
    m = ws.measure(samples)
    assert m["overlap_episodes"] == 1 and m["overlap_pair_s"] > 10
    assert m["uturns"] == 1
    st = ws.stuck(samples)
    assert st["stuck_walkers"] == 1 and st["stuck_list"][0][2] == "1"


def _block():
    """Two roads meeting at a junction near (50, 0): an east-west road ending at x = 45 and a north-south road
    starting at y = 5 (kerbs 5 m either side of each centre line)."""
    ew = cp.Segment("ew", [(x, 5.0) for x in np.arange(0, 45.1, 2.5)], [(x, -5.0) for x in np.arange(0, 45.1, 2.5)],
                    2.5, (), (True, True))
    ns = cp.Segment("ns", [(55.0, y) for y in np.arange(10, 60.1, 2.5)], [(45.0, y) for y in np.arange(10, 60.1, 2.5)],
                    2.5, (), (True, True))
    return [ew, ns]


def test_a_walker_goes_round_the_corner_instead_of_turning_back():
    segs = _block()
    nxt = cp.corner_next(segs, 0, 0, segs[0].n - 1)      # the north kerb's east end (45, 5) -> ns's west kerb (45, 10)
    assert nxt is not None and nxt[0] == 1 and nxt[1] == 1 and nxt[2] == 0
    assert nxt[3][-1] == (45.0, -10.0)                    # CARLA y = -geo y
    assert cp.corner_next(segs, 0, 1, segs[0].n - 1) is None    # the south kerb: the corner across the road is not it
    w = cp.plan_from(segs, {"crossings_per_km": 0.0, "jaywalk_share": 0.0, "speed_median": 1.3, "speed_sd": 0.0},
                     0, 0, segs[0].n - 3, 120, random.Random(1))
    kinds = [leg[0] for leg in w["legs"]]
    assert "to" in kinds and w["legs"][kinds.index("to") + 1][1] == 1
    assert cp.plan_stats(segs, [w], 120)["km_walked"] > 0


def test_corners_go_on_along_the_road_and_never_through_a_building():
    # a road whose next piece is another edge (no junction between them): the walker walks on along it
    a = cp.Segment("a", [(x, 5.0) for x in np.arange(0, 40.1, 2.5)], [(x, -5.0) for x in np.arange(0, 40.1, 2.5)],
                   2.5, (), (False, False))
    b = cp.Segment("b", [(x, 5.0) for x in np.arange(44, 90.1, 2.5)], [(x, -5.0) for x in np.arange(44, 90.1, 2.5)],
                   2.5, (), (False, False))
    nxt = cp.corner_next([a, b], 0, 0, a.n - 1)
    assert nxt is not None and nxt[:3] == (1, 0, 0)
    w = cp.plan_from([a, b], {"crossings_per_km": 0.0, "jaywalk_share": 0.0, "speed_median": 1.3, "speed_sd": 0.0},
                     0, 0, a.n - 3, 60, random.Random(2))
    legs = w["legs"]
    j = next(j for j, leg in enumerate(legs) if leg[0] == "walk" and leg[1] == 0 and leg[4] == a.n - 1)
    assert legs[j + 1][0] == "to" and legs[j + 2][:2] == ("walk", 1)    # at a's east end: on along b, no turn back
    # a building on the block corner: the walk round it would cut through, so it does not go that way
    segs = _block()
    inside = lambda x, y: 44.0 <= x <= 46.0 and 6.0 <= y <= 9.0           # noqa: E731 - net x, y
    cp.link_corners(segs, None, inside)
    assert cp.corner_next(segs, 0, 0, segs[0].n - 1) is None
    segs = _block()
    cp.link_corners(segs, None, lambda x, y: x > 200)                     # nothing in the way: the corner as before
    assert cp.corner_next(segs, 0, 0, segs[0].n - 1)[:3] == (1, 1, 0)
    segs = _block()                                                       # a canal on the corner (delft_canal)
    cp.link_corners(segs, None, None, lambda x, y: 44.0 <= x <= 46.0 and 6.0 <= y <= 9.0)
    assert cp.corner_next(segs, 0, 0, segs[0].n - 1) is None
    crop = cp.crop(segs, [(40.0, 5.0), (50.0, 30.0)], 200.0)                  # the crowd's crop keeps the checks
    assert cp.corner_next(crop, 0, 0, crop[0].n - 1) is None


def test_a_walker_crosses_ahead_rather_than_turning_back():
    assert cp._ahead([2, 9], 5, 1, 2.5) == 9          # ahead 10 m, behind 7.5 m: on ahead
    assert cp._ahead([2, 9], 5, -1, 2.5) == 2
    assert cp._ahead([4, 60], 5, 1, 2.5) == 4         # ahead 137 m, behind 2.5 m: back to the one behind
    assert cp._ahead([2], 5, 1, 2.5) == 2             # nothing ahead


def test_a_blocked_walker_feels_its_way_round(monkeypatch):
    # twin_salamanca 2026-12-12: walkers pushed into a bench, an A-board, a building's corner for 20 s in view; the
    # crowd does not see those, CARLA holds the walker: it tries another way until it moves
    import types
    sim = types.SimpleNamespace(BLOCKED_S=cp.CrowdSim.BLOCKED_S, DETOUR_S=cp.CrowdSim.DETOUR_S,
                                DETOUR_DEG=cp.CrowdSim.DETOUR_DEG, keep_left=False, detours=0,
                                DETOUR_TRIES=cp.CrowdSim.DETOUR_TRIES, MOVED_M=cp.CrowdSim.MOVED_M,
                                _held_spot=lambda st, ex, ey: None,
                                _walker_ahead=lambda st, x, y: False)
    feel = lambda st, t: cp.CrowdSim._feel(sim, st, 1.0, 0.0, 1.3, t)      # noqa: E731
    st = {"pos": (0.0, 0.0), "cmd": 1.3}
    assert feel(st, 0.0) == (1.0, 0.0) and feel(st, 0.9) == (1.0, 0.0)      # not yet
    st["pos"] = (0.02, 0.01)                                                 # a held capsule's jitter: not moving
    d = feel(st, 1.1)                                                        # blocked: 70 deg off its way
    assert abs(math.degrees(math.atan2(d[1], d[0])) - 70.0) < 1e-6 and sim.detours == 1
    st["pos"] = (0.3, 0.8)                                                   # that way it moves
    feel(st, 1.8)
    assert feel(st, 2.2) == (1.0, 0.0)                                       # detour over: its own way again
    d = feel(st, 3.3)                                                        # blocked again soon: the same angle
    assert abs(math.degrees(math.atan2(d[1], d[0])) - 70.0) < 1e-6
    st2 = {"pos": (0.0, 0.0), "cmd": 1.3}
    for k in range(60):                                                      # walking freely: untouched
        st2["pos"] = (0.1 * k, 0.0)
        assert feel(st2, 0.1 * k) == (1.0, 0.0)


def test_a_walker_sliding_along_a_wall_or_told_to_walk_slowly_is_blocked():
    # walls79 2026-12-21, twin_drones: a walker told to walk at 0.12-0.45 m/s pushed 25 s into a gap between two tree
    # trunks (slow commands were never checked), others slid along facades they pressed into (they moved, so they
    # never felt blocked): blocked is also too little of the commanded way (walkerspace.PRESS_SHARE, as the clip QA)
    st = {"cmd": 1.3, "feel_exp": (1.3, 0.0)}                     # told east at 1.3 m/s for 1 s
    ref = (0.0, 0.0, 0.0)
    assert cp.got_on(st, 1.2, 0.1, ref, 0.3, 1.0)                 # walking on
    assert not cp.got_on(st, 0.1, 0.6, ref, 0.3, 1.0)             # slid 0.6 m north along a wall: blocked
    assert not cp.got_on(st, 0.02, 0.01, ref, 0.3, 1.0)           # held on the spot
    slow = {"cmd": 0.35, "feel_exp": (0.35, 0.0)}
    assert not cp.got_on(slow, 0.05, 0.0, ref, 0.3, 1.0)          # slow and held: blocked
    assert cp.got_on(slow, 0.28, 0.0, ref, 0.3, 1.0)              # slow in a squeeze but getting on
    import types
    sim = types.SimpleNamespace(BLOCKED_S=cp.CrowdSim.BLOCKED_S, DETOUR_S=cp.CrowdSim.DETOUR_S,
                                DETOUR_DEG=cp.CrowdSim.DETOUR_DEG, keep_left=False, detours=0,
                                DETOUR_TRIES=cp.CrowdSim.DETOUR_TRIES, MOVED_M=cp.CrowdSim.MOVED_M,
                                _held_spot=lambda st, ex, ey: None,
                                _walker_ahead=lambda st, x, y: False)
    st = {"pos": (0.0, 0.0), "cmd": 0.35, "dir": (1.0, 0.0)}
    t = 0.0
    while t < 1.5 and not sim.detours:
        cp.CrowdSim._feel(sim, st, 1.0, 0.0, 1.3, t)
        t += 0.08
    assert sim.detours == 1 and t < 1.3                           # it tries another way after about a second


def test_a_walker_slowed_by_the_crowd_ahead_takes_no_detour():
    # walls79 2026-12-21, twin_shibuya: judged by the share of its commanded way, walkers slowed by the scramble's
    # crowd took detours and walked through each other (walker_overlap 1 -> 5); the crowd ahead is the avoidance's
    import types
    sim = types.SimpleNamespace(BLOCKED_S=cp.CrowdSim.BLOCKED_S, DETOUR_S=cp.CrowdSim.DETOUR_S,
                                DETOUR_DEG=cp.CrowdSim.DETOUR_DEG, keep_left=False, detours=0,
                                DETOUR_TRIES=cp.CrowdSim.DETOUR_TRIES, MOVED_M=cp.CrowdSim.MOVED_M,
                                _held_spot=lambda st, ex, ey: None, _walker_ahead=lambda st, x, y: True)
    st = {"pos": (0.0, 0.0), "cmd": 1.3, "dir": (1.0, 0.0)}
    t = 0.0
    while t < 3.0:                                  # 0.4 m/s of its 1.3 m/s: a share of 0.3, behind others
        st["pos"] = (0.4 * t, 0.0)
        cp.CrowdSim._feel(sim, st, 1.0, 0.0, 1.3, t)
        t += 0.08
    assert sim.detours == 0
    sim._walker_ahead = lambda st, x, y: False      # nobody ahead: a wall it slides along or presses into
    st = {"pos": (0.0, 0.0), "cmd": 1.3, "dir": (1.0, 0.0)}
    t = 0.0
    while t < 3.0 and not sim.detours:
        st["pos"] = (0.0, 0.4 * t)                  # sliding sideways along it
        cp.CrowdSim._feel(sim, st, 1.0, 0.0, 1.3, t)
        t += 0.08
    assert sim.detours == 1


def test_a_walker_with_no_way_on_stands_instead_of_pushing():
    import types
    sim = types.SimpleNamespace(BLOCKED_S=cp.CrowdSim.BLOCKED_S, DETOUR_S=cp.CrowdSim.DETOUR_S,
                                DETOUR_DEG=cp.CrowdSim.DETOUR_DEG, keep_left=False, detours=0,
                                DETOUR_TRIES=cp.CrowdSim.DETOUR_TRIES, MOVED_M=cp.CrowdSim.MOVED_M,
                                _held_spot=lambda st, ex, ey: None,
                                _walker_ahead=lambda st, x, y: False)
    st = {"pos": (0.0, 0.0), "cmd": 1.3}
    t = 0.0
    while t < 60.0 and not st.get("hopeless"):
        cp.CrowdSim._feel(sim, st, 1.0, 0.0, 1.3, t)
        t += 0.1
    assert st.get("hopeless") and sim.detours == cp.CrowdSim.DETOUR_TRIES and t < 5.0


def test_no_pushing_into_someone_standing_even_in_a_dense_crowd():
    # twin_shibuya 2026-12-12: crossers walking to their waiting spots kept the dense crowd's progress share and
    # pushed into the walkers standing there (overlapping for 15 s); against a body right in front only round it
    held = []
    (d, sp), = ws.avoid([(0.0, 0.0, 1.0, 0.0, 1.3, -1, 0.25, 0.2)], [(0.55, 0.0, 0.0, 0.0, -1, 0.25)],
                         progress=0.3, blocked_out=held)
    assert held == [True] and d[0] * sp <= 1e-9            # no step forward into it
    held = []
    (d, sp), = ws.avoid([(0.0, 0.0, 1.0, 0.0, 1.3, -1, 0.25, 0.2)], [(0.55, 0.9, 0.0, 0.0, -1, 0.25)],
                         progress=0.3, blocked_out=held)
    assert held == [False] and d[0] * sp > 0.3              # beside, not in front: walks on


def test_walkers_off_a_crossing_never_step_onto_the_carriageway():
    # 2026-12-13 twin_shibuya: walkers going round a corner's waiting crowd to their spots stepped 0.5-2 m out on
    # the road, and the taxi released on its green stood for them to the clip's end. The road here: y < 0
    pytest.importorskip("shapely")
    from shapely.geometry import box
    road = ws.RoadWall([box(-50, -20, 50, 0)], flip=False)
    walks = [((0.0, -1.0), 1.3), ((0.7071, -0.7071), 1.3), ((0.0, -1.0), 1.3), ((0.0, -1.0), 1.3), ((1.0, 0.0), 1.3)]
    pos = [(0.0, 0.6), (10.0, 0.6), (20.0, 0.6), (30.0, 5.0), (40.0, 0.31)]
    out = road.wall(walks, pos, exempt=[False, False, True, False, False])
    assert out[0][1] == 0.0                                   # straight at the road: waits
    (dx, dy), sp = out[1]                                     # at a slant: along the edge, slower
    assert abs(dy) < 1e-6 and dx > 0.99 and abs(sp - 1.3 * 0.7071) < 1e-3
    assert out[2] == walks[2]                                 # crossing: as it was
    assert out[3] == walks[3] and out[4] == walks[4]          # far from it, or along it: as they were
    p = (0.0, 2.0)                                            # walked at it step by step: along it, off it
    for _ in range(100):
        (dx, dy), sp = road.wall([((0.3, -0.954), 1.3)], [p])[0]
        p = (p[0] + dx * sp * 0.08, p[1] + dy * sp * 0.08)
    assert ws.WALL_M <= p[1] <= ws.WALL_M + ws.WALL_LOOK_M and p[0] > 2.0
    flipped = ws.RoadWall([box(-50, 0, 50, 20)], flip=True)  # OpenDRIVE y = -CARLA y: the same road
    assert flipped.wall([((0.0, -1.0), 1.3)], [(0.0, 0.6)])[0][1] == 0.0
    assert flipped(0.0, 5.0) and not flipped(0.0, -5.0)


def test_a_walker_turned_along_the_carriageway_waits_rather_than_walk_into_someone():
    # 2026-12-13 twin_shibuya: the wall took away the sidestep walkers had found round each other, and five slid
    # along the edge into one pocket, 0.1-0.3 m apart, centre to centre, for 10 s
    pytest.importorskip("shapely")
    from shapely.geometry import box
    road = ws.RoadWall([box(-50, -20, 50, 0)], flip=False)
    walk, pos = [((0.7071, -0.7071), 1.3)], [(0.0, 0.6)]
    alone = road.wall(walk, pos, others=[(0.0, 0.6), (5.0, 0.6)])[0]
    assert alone[1] > 0.5                                     # room along the edge: walks on
    held = road.wall(walk, pos, others=[(0.0, 0.6), (0.7, 0.6)])[0]
    assert held[1] == 0.0                                     # someone 0.7 m along it: waits
    behind = road.wall(walk, pos, others=[(0.0, 0.6), (-0.4, 0.6)])[0]
    assert behind[1] > 0.5                                    # someone it walks away from: walks on
    p, q = (0.0, 2.0), (1.2, 0.65)                            # walked at the edge beside someone standing at it
    for _ in range(100):
        (dx, dy), sp = road.wall([((0.3, -0.954), 1.3)], [p], others=[p, q])[0]
        p = (p[0] + dx * sp * 0.08, p[1] + dy * sp * 0.08)
    assert math.hypot(p[0] - q[0], p[1] - q[1]) >= ws.WALL_ROOM_M - 0.05 and p[1] >= ws.WALL_M


def test_a_walker_off_a_crossing_already_on_the_road_walks_to_the_pavement():
    # 2026-12-13 twin_shibuya: a group member walked 16 m along the road to its leader (the wall left walkers on the
    # road alone) and held the taxi on its green
    pytest.importorskip("shapely")
    from shapely.geometry import box
    road = ws.RoadWall([box(-50, -20, 50, 0)], flip=False)
    (dx, dy), sp = road.wall([((1.0, 0.0), 1.2)], [(0.0, -1.0)])[0]
    assert dy >= ws.WALL_OFF - 1e-9 and dx > 0.0 and abs(sp - 1.2) < 1e-9   # along the road: off it, going on
    assert road.wall([((1.0, 0.0), 1.2)], [(0.0, -1.0)], exempt=[True])[0] == ((1.0, 0.0), 1.2)   # crossing
    two = road.wall([((1.0, 0.0), 1.2), ((-1.0, 0.0), 1.0), ((0.0, -1.0), 1.0)], [(0.0, -1.0), (5.0, -2.0), (9.0, 0.5)])
    assert all(w[0][1] >= ws.WALL_OFF - 1e-9 for w in two[:2])    # every walker on it (and one near it: waits)
    assert two[2][1] == 0.0
    p = (0.0, -3.0)
    for _ in range(60):
        (dx, dy), sp = road.wall([((1.0, 0.0), 1.2)], [p])[0]
        p = (p[0] + dx * sp * 0.08, p[1] + dy * sp * 0.08)
    assert p[1] >= -ws.WALL_DEEP_M - 0.05                           # off it (to the kerb's edge), then along it
    assert road.wall([((1.0, 0.0), 1.2)], [(0.0, -0.3)])[0] == ((1.0, 0.0), 1.2)   # at the edge: as it was
    assert abs(road.crossed((0.0, -5.0), (0.0, 5.0)) - 5.0) < 1e-6 and road.crossed((0.0, 1.0), (5.0, 1.0)) == 0.0


def test_a_walker_along_the_kerb_edge_beside_a_vehicle_walks_off_the_road():
    # crowd78 twin_shibuya 2026-12-17: two friends from the diagonal walked 10 m along the kerb lane's edge, 0.4 m out
    # (under WALL_DEEP_M: "at the kerb's edge", left alone), past the taxi at the stop line and held it from its green
    pytest.importorskip("shapely")
    from shapely.geometry import box
    road = ws.RoadWall([box(-50, -20, 50, 0)], flip=False)
    edge = [(0.0, -0.4)]
    assert road.wall([((1.0, 0.0), 1.2)], edge)[0] == ((1.0, 0.0), 1.2)                 # no car: as it was
    far = [(20.0, -1.6, 0.95)]
    assert road.wall([((1.0, 0.0), 1.2)], edge, cars=far)[0] == ((1.0, 0.0), 1.2)       # a car far off: as it was
    car = [(3.0, -1.6, 0.95)]                                                           # its front disc 3 m on
    (dx, dy), sp = road.wall([((1.0, 0.0), 1.2)], edge, cars=car)[0]
    assert dy >= ws.WALL_OFF - 1e-9 and dx > 0.0 and abs(sp - 1.2) < 1e-9               # off it, going on
    assert road.wall([((1.0, 0.0), 1.2)], edge, exempt=[True], cars=car)[0] == ((1.0, 0.0), 1.2)   # crossing
    assert road.wall([((1.0, 0.0), 0.0)], edge, cars=car)[0] == ((1.0, 0.0), 0.0)       # standing at the edge
    p = edge[0]
    for _ in range(40):
        (dx, dy), sp = road.wall([((1.0, 0.0), 1.2)], [p], cars=car)[0]
        p = (p[0] + dx * sp * 0.08, p[1] + dy * sp * 0.08)
    assert p[1] >= -1e-6                                                                # off the road


def test_group_members_do_not_push_into_each_other_in_the_crossing_crowd():
    # 2026-12-13 kexp: half the crossing crowd's pairs under 0.3 m were a follower pushed through its own leader by
    # the dense crowd's progress share; member_touch (steer_many) stops that, the kerb crowd keeps its formations
    me, mate = (0.0, 0.0, 1.0, 0.0, 1.3, 7, 0.25, 0.2), (0.45, 0.0, 0.0, 0.0, 7, 0.25)
    (d, sp), = ws.avoid([me], [mate], progress=0.3, member_touch=True)
    assert d[0] * sp <= 1e-9
    (d, sp), = ws.avoid([me], [mate], progress=0.3)
    assert d[0] * sp > 0.1


def test_a_group_leader_goes_round_its_follower_standing_against_it():
    # a leader stood mid-crossing 75 s against its follower standing beside it, each waiting for the other (crowd79
    # 2026-12-17): member_block False lets the leader go round it, never closing on its body
    me, mate = (0.0, 0.0, 1.0, 0.0, 1.3, 7, 0.25, 0.2), (0.5, 0.1, 0.0, 0.0, 7, 0.25)
    (d, sp), = ws.avoid([me], [mate], progress=0.3, member_touch=True)
    assert d[0] * sp <= 1e-9                                         # a follower (anyone of the group): no way on
    (d, sp), = ws.avoid([me], [mate], progress=0.3, member_touch=True, member_block=[False])
    assert d[0] * sp > 0.05 and d[1] < 0.0                           # the leader: on, round it
    assert d[0] * 0.5 + d[1] * 0.1 <= 1e-6                           # and not into its body


def test_close_bodies_push_hard_enough_to_stay_apart_in_a_dense_counterflow():
    # 2026-12-13 kexp: the push of 0.6 m/s capped at 2.5 let a dense crowd's bodies into each other (here: the closest
    # approach of 24 walkers in two flows through each other, median of five seeds 0.20 m before, 0.34 m now)
    worst = []
    for seed in range(5):
        rng = random.Random(seed)
        starts, goals = [], []
        for r in range(4):
            for c in range(3):
                y = -1.8 + r * 1.2 + rng.uniform(-0.1, 0.1)
                starts.append((-8.0 - c * 1.0, y)), goals.append((12.0, y + rng.uniform(-1, 1)))
                starts.append((8.0 + c * 1.0, y + 0.6)), goals.append((-12.0, y + 0.6 + rng.uniform(-1, 1)))
        track = _walk(starts, goals, [1.3] * len(starts), steps=250)
        worst.append(min(_min_gap(track, a, b) for a in range(len(starts)) for b in range(a + 1, len(starts))))
    assert sorted(worst)[2] > 0.3


def test_a_spot_where_walkers_were_held_is_kept_off_by_everyone():
    # 2026-12-13 twin_salamanca: three walkers held one after another at the same spot of a facade
    import types
    sim = types.SimpleNamespace(held_spots=[], events=[], HELD_R=cp.CrowdSim.HELD_R, HELD_N=cp.CrowdSim.HELD_N,
                                HELD_SKIP_M=cp.CrowdSim.HELD_SKIP_M)
    sim._known_spots = lambda: cp.CrowdSim._known_spots(sim)
    a, b = {"pos": (10.0, 5.0)}, {"pos": (10.3, 5.2)}
    cp.CrowdSim._held_spot(sim, a, 1.0, 0.0)
    cp.CrowdSim._held_spot(sim, a, 1.0, 0.0)                 # the same walker again: still one
    assert sim._known_spots() == [] and not cp.CrowdSim._near_spot(sim, 10.4, 5.0)
    cp.CrowdSim._held_spot(sim, b, 1.0, 0.0)                 # a second walker there: known
    (x, y), = sim._known_spots()
    assert abs(x - 10.4) < 1e-6 and cp.CrowdSim._near_spot(sim, 10.4, 5.5) and sim.events[0][0] == "crowd_held_spot"
    assert not cp.CrowdSim._near_spot(sim, 14.0, 5.0)


def _lanes(boxes):
    pytest.importorskip("shapely")
    from shapely.geometry import box
    return ws.RoadWall([box(*b) for b in boxes], flip=False)


def test_kerb_points_off_bike_lanes_and_lane_islands():
    # audit77 2026-12-13: kerb-crowd walkers walked along bike lanes (twin_drones, 41 s) and stood held on the pavement
    # strip between a cycle track and the road (eindhoven_rush_hour). Net y = -CARLA y: lanes here in CARLA x, y.
    # The road y 0..7, a strip y 7..8.5 (no lane), a cycle track y 8.5..11, the pavement beyond it
    lanes = _lanes([(-50, 0, 50, 7), (-50, 8.5, 50, 11)])
    drive = _lanes([(-50, 0, 50, 7)])
    seg = cp.Segment(0, [(0.0, -7.7), (2.5, -9.5), (5.0, -14.0)], [(0.0, -3.5), (2.5, -3.5), (5.0, -3.5)])
    stuck = cp.kerbs_off_lanes([seg], lanes, drive, None, log=lambda *a: None)
    (x0, y0), (x1, y1), (x2, y2) = seg.sides[0]
    assert -y0 >= 11.0 + cp.KERB_OFF_M - 1e-6 and -y0 < 11.0 + cp.KERB_OFF_M + 0.6   # off the strip, past the track
    assert -y1 >= 11.0 + cp.KERB_OFF_M - 1e-6                                          # off the cycle track
    assert (x2, y2) == (5.0, -14.0)                                                     # on the pavement: as it was
    assert stuck == {(0.0, -3.5), (2.5, -3.5), (5.0, -3.5)}  # in the road's middle: no way off across no driving lane
    assert seg.walkable == [True, False]                       # ... all of that side: no kerb


def test_fast_restricted_lanes_are_bus_lanes(tmp_path):
    from coupledcarla import odroutline
    lane = '<lane id="{}" type="{}" level="false"><width sOffset="0" a="{}" b="0" c="0" d="0"/>' \
           '<speed sOffset="0" max="{}"/></lane>'
    x = ('<OpenDRIVE><road id="7" length="30" junction="-1"><planView><geometry s="0" x="0" y="0" hdg="0" '
         'length="30"><line/></geometry></planView><lanes><laneSection s="0"><left>'
         + lane.format(1, "restricted", 3.2, 13.89) + '</left><right>' + lane.format(-1, "restricted", 2.0, 5.56)
         + '</right></laneSection></lanes></road></OpenDRIVE>')
    f = tmp_path / "map.xodr"
    f.write_text(x)
    roads, _ = odroutline.parse(str(f))
    assert cp.bus_lanes(roads, f) == 1
    assert [t for _l, t, _w in roads[0].sections[0][2][1]] == ["bus"]           # the 50 km/h one: a bus lane
    assert [t for _l, t, _w in roads[0].sections[0][2][-1]] == ["restricted"]   # the 20 km/h one: a shared path


def test_a_walker_with_no_way_on_turns_back_once():
    import types
    sim = types.SimpleNamespace(TURN_BACK_M=cp.CrowdSim.TURN_BACK_M, events=[])
    st = {"pos": (10.0, 0.0), "heading": (1.0, 0.0), "follow": None, "leg": 1, "pt": 2, "tag": "crowd",
          "route": [("cross", [(-10.0, -8.0), (-10.0, 0.0)], 8.0, True),
                    ("walk", [(-5.0, 0.0), (0.0, 0.0), (5.0, 0.0), (15.0, 0.0)], 0.0, False)],
          "crossing": False, "hopeless": True}
    actor = types.SimpleNamespace(id=7)
    assert cp.CrowdSim._turn_back(sim, 0, actor, st)
    assert st["route"][0][1] == [(0.0, 0.0), (-5.0, 0.0)] and st["route"][1][0] == "vanish"   # not back across
    assert not st["hopeless"] and sim.events[0][0] == "crowd_turns"
    assert not cp.CrowdSim._turn_back(sim, 0, actor, st)     # once only: then it stands and goes once unseen
    # the route points it gave up (never reached: a facade's pocket) are not walked back to (twin_salamanca
    # 2026-12-16, 8089 stood 11 s more after turning back)
    st.update(turned=False, leg=1, pt=3, gave_up={(1, 2)},
              route=[("walk", [(-5.0, 0.0), (0.0, 0.0), (5.0, 3.0), (15.0, 0.0)], 0.0, False)])
    st["route"].insert(0, ("cross", [(-10.0, -8.0), (-10.0, 0.0)], 8.0, True))
    assert cp.CrowdSim._turn_back(sim, 0, actor, st)
    assert st["route"][0][1] == [(0.0, 0.0), (-5.0, 0.0)]


def test_a_walk_over_a_lane_waits_for_a_gap_then_crosses():
    # audit77 2026-12-13: kerb walks led walkers across a junction's mouth and a corner of cycle tracks, and the wall
    # held them at the edge: a walk over a vehicle lane is a crossing now, after a gap
    import types
    lanes = _lanes([(-50, 0, 50, 7)])
    stands = []
    sim = types.SimpleNamespace(road=lanes, ACROSS_M=cp.CrowdSim.ACROSS_M, signals=None, events=[],
                                _stand=lambda k, a, st, kind, send: stands.append(kind))
    st = {"leg": 0, "pt": 1, "wait_from": None, "speed": 1.3, "crossing": False}
    loc = types.SimpleNamespace(x=0.0, y=-1.5)
    actor = types.SimpleNamespace(id=9)
    car = [(-30.0, 3.5, 10.0, 0.0)]                          # 3 s off, driving at the walk's line
    assert not cp.CrowdSim._across(sim, 0, actor, st, 0.0, loc, 0.0, 8.5, 10.0, car, None)
    assert stands == ["kerb"] and not st["crossing"]
    assert cp.CrowdSim._across(sim, 0, actor, st, 1.0, loc, 0.0, 8.5, 10.0, [], None)
    assert st["crossing"] and sim.events[-1][0] == "crowd_crosses"
    st2 = {"leg": 0, "pt": 1, "wait_from": None, "speed": 1.3, "crossing": False}
    assert cp.CrowdSim._across(sim, 0, actor, st2, 0.0, loc, 10.0, -1.4, 10.0, car, None)   # along the kerb: walks
    assert not st2["crossing"]


def test_a_walker_never_closes_on_a_body_it_touches_at_an_angle():
    # crowd78 twin_shibuya 2026-12-15: leavers pushed by the crowd into walkers standing without physics at an
    # angle (the block held only bodies right in front) stood 0.22-0.39 m from them
    import math
    from coupledcarla import walkerspace as ws
    me = (0.0, 0.0, 1.0, 0.0, 1.3, -1, 0.25, 0.35)
    for ang in (20.0, 35.0, 50.0, 70.0):                 # a standing body ahead at an angle, touching
        a = math.radians(ang)
        d = 0.5 + ws.CONTACT_M / 2
        ox, oy = d * math.cos(a), d * math.sin(a)
        for pusher in ((-0.55, -0.2), (-0.3, -0.5), (0.0, -0.56)):     # and one at its other side
            for prog in (0.0, 0.2, 0.35):
                (dx, dy), v = ws.avoid([me], [(0.0, 0.0, 0.0, 0.0, -1, 0.25), (ox, oy, 0.0, 0.0, -1, 0.25),
                                              (pusher[0], pusher[1], 0.0, 0.0, -1, 0.25)], progress=prog)[0]
                assert v * (dx * ox + dy * oy) / d <= 1e-9, (ang, pusher, prog)      # no step towards it
    # one walking off ahead is followed, touching or not
    (dx, dy), v = ws.avoid([me], [(0.0, 0.0, 0.0, 0.0, -1, 0.25), (0.52, 0.0, 1.3, 0.0, -1, 0.25)], progress=0.2)[0]
    assert v * dx > 0.1
    # nobody near: straight on at its pace
    (dx, dy), v = ws.avoid([me], [(0.0, 0.0, 0.0, 0.0, -1, 0.25)], progress=0.2)[0]
    assert dx == 1.0 and v == 1.3


def test_a_walker_passes_a_standing_walker_on_the_side_away_from_a_facade():
    """twin_salamanca 2026-12-19: a walker passed one standing on its line on the facade's side (its keep side),
    where there was no room, and pressed into the facade 6 s. With the facade given as its wall side it passes on
    the other side. (CARLA x, y are left-handed: walking along +x, the right is +y.)"""
    req = [(0.0, 0.0, 1.0, 0.0, 1.3, -1, 0.25, None)]
    others = [(0.0, 0.0, 1.3, 0.0, -1, 0.25), (1.5, -0.05, 0.0, 0.0, -1, 0.25)]
    (d_free, _), = ws.avoid(req, others)
    (d_wall, _), = ws.avoid(req, others, walls=[(0.0, 1.0)])
    assert d_free[1] > 0.05                  # no wall: the keep side (right), as before
    assert d_wall[1] < -0.05                 # the facade on its right: round the other side
    (d_none, _), = ws.avoid(req, others, walls=[None])
    assert d_none == d_free
    # one coming the other way: the walker keeps its side (the wall turns it along), not off the wall into the
    # oncoming walker's own sidestep (both met again, 2026-12-19)
    onc = [(0.0, 0.0, 1.3, 0.0, -1, 0.25), (2.5, -0.05, -1.3, 0.0, -1, 0.25)]
    (d_onc, _), = ws.avoid(req, onc, walls=[(0.0, 1.0)])
    assert d_onc[1] > 0.05


def test_pressing_finds_a_walker_sliding_into_a_facade_not_a_free_or_held_one():
    """walker_wall's measure: told to walk, facing the facade (y < 0 here) and sliding along it slowly; a free walker,
    one held by a walker standing right in front of it and one told to stand are not pressing."""
    samples, intents = [], {}
    for i in range(40):
        t = i * ws.SAMPLE_S
        rows = {"1": (0.25 * t, 0.65, 0.0, -80.0, "w", 0.25, 0.0),    # faces the wall, slides 0.25 m/s along it
                "2": (1.3 * t, 5.0, 0.0, 0.0, "w", 1.3, 0.0),            # walks freely
                "3": (20.0, 0.65, 0.0, 0.0, "w", 0.0, 0.0),              # held by "4" standing 0.6 m in front
                "4": (20.6, 0.65, 0.0, 180.0, "w", 0.0, 0.0),
                "5": (30.0, 0.65, 0.0, -90.0, "w", 0.0, 0.0)}            # told to stand, facing the wall
        samples.append((t, rows))
        for a, cmd in (("1", 1.3), ("2", 1.3), ("3", 1.3), ("4", 0.0), ("5", 0.0)):
            intents.setdefault(a, []).append((t, cmd))

    def walls(x, y, ux, uy):
        return 0.65 if uy < -0.5 and y < 1.5 else None

    pr = ws.pressing(samples, intents, walls=walls)
    assert [r[2] for r in pr["press_list"]] == ["1"]
    t0, dur, _aid, _x, _y, _seen, what = pr["press_list"][0]
    assert what == "building" and dur >= 6.0
    assert ws.pressing(samples, None)["press_list"] == []      # without the commands it cannot tell
    plain = ws.pressing(samples, intents)                        # without footprints: pressing into "something"
    assert plain["press_list"][0][6] == "something"
    inside = ws.pressing(samples, intents, walls=lambda x, y, ux, uy: -1.0)   # standing in a footprint: an arcade
    assert inside["press_list"][0][6] == "arcade"


def test_pressing_counts_from_the_command_to_walk_not_the_standing_before_it():
    # twin_shibuya_scramble 2026-12-25: a walker told to stand until 130.2 s was "pressing" from 129.6 s
    samples, intents = [], {"1": []}
    for i in range(60):
        t = round(i * ws.SAMPLE_S, 3)
        x = 0.0 if t < 6.0 else 0.1 * (t - 6.0)                                # told at 5 s, all but held from then on
        samples.append((t, {"1": (x, 0.0, 0.0, 0.0, "w", 0.0, 0.0)}))
        intents["1"].append((t, 1.4 if t >= 5.0 else 0.0))
    (t0, dur, *_), = ws.pressing(samples, intents)["press_list"]
    assert 4.9 <= t0 <= 5.2 and t0 + dur == pytest.approx(11.8, abs=0.1)
    # told to walk and walking off at once: nothing
    samples = [(t, {"1": (max(0.0, 1.3 * (t - 5.2)), 0.0, 0.0, 0.0, "w", 0.0, 0.0)}) for t, _r in samples]
    assert ws.pressing(samples, intents)["press_list"] == []


def test_a_walker_turned_round_a_post_takes_the_side_with_room():
    """2026-12-23 eindhoven_centre: walkers 0.7 m off the road stood in front of lamp posts: they went to pass on the
    keep side, the road's, and the road wall took that away. The smallest clear turn, never onto the road's edge."""
    pytest.importorskip("shapely")
    from shapely.geometry import box
    road = ws.RoadWall([box(-50, -20, 50, 0)], flip=False)
    limits = [(road.distance, 0.6, None)]
    ask = [(0.0, 0.7, 1.0, 0.0, 5.0, 0)]
    for post in ((1.0, 0.7, 0.1), (1.0, 0.85, 0.1), (1.2, 0.6, 0.3)):
        (dx, dy, side), = ws.round_things(ask, [post], limits)
        assert dy > 0.2 and dx > 0.2 and side == 1                  # away from the road (y < 0), on along the street
        off = abs((post[0]) * dy - (post[1] - 0.7) * dx) - post[2]
        assert off > 0.3                                            # and clear of it
    assert ws.round_things(ask, [(1.0, 2.0, 0.1)], limits)[0][:2] == (1.0, 0.0)       # beside the way: straight on
    assert ws.round_things(ask, [(-1.0, 0.7, 0.1)], limits)[0][:2] == (1.0, 0.0)      # behind
    assert ws.round_things(ask, [], limits)[0][:2] == (1.0, 0.0)
    shut = [(1.0, y / 10.0, 0.3) for y in range(0, 60, 3)]          # a closed row: as it was
    assert ws.round_things([(0.62, 0.7, 1.0, 0.0, 5.0, 0)], shut, [(road.distance, 0.6, None)])[0][0] <= 1.0
    (_dx, dy, side), = ws.round_things([(0.0, 5.0, 1.0, 0.0, 5.0, -1)], [(1.0, 5.05, 0.1)], limits)
    assert dy < 0 and side == -1                                    # the side it was on, not back and forth


def test_things_push_nobody_and_are_never_walked_into():
    req = [(0.0, 0.0, 1.0, 0.0, 1.3, -1, 0.25, None)]
    me = (0.0, 0.0, 1.3, 0.0, -1, 0.25)
    (d, sp), = ws.avoid(req, [me, (1.0, 0.45, 0.0, 0.0, -4, 0.12)])
    assert d == (1.0, 0.0) and sp == pytest.approx(1.3)             # a post beside the way: no sidestep
    (d, sp), = ws.avoid(req, [me, (0.38, 0.0, 0.0, 0.0, -4, 0.12)])
    assert sp * d[0] < 0.05                                         # touching it: not on into it
    assert ws.people([me, (1.0, 0.0, 0.0, 0.0, -4, 0.1), (2.0, 0.0, 0.0, 0.0, -3, 0.3)]) == [(0.0, 0.0)]


def test_walkers_pass_a_shelter_across_the_pavement_at_its_end_with_room():
    """2026-12-24 twin_salamanca: a bus shelter 3.9 m across the pavement, one end 0.1 m from the kerb. Walkers on the
    kerb line turned to the kerb, back, and so on in front of it, five of them until the trial's end."""
    pytest.importorskip("shapely")
    from shapely.geometry import box
    road = ws.RoadWall([box(-50, -20, 50, 0)], flip=False)
    shelter = [(0.0, 1.07, 0.95), (0.0, 2.06, 0.95), (0.0, 3.05, 0.95)]            # as crowdpeds.scenery_props has it
    limits = [(road.distance, 0.6, None)]
    for x, gx in ((-6.0, 8.0), (6.0, -8.0)):
        for y in (0.8, 1.5, 2.6):
            px, py, side, t = x, y, 0, 0.0
            while (gx - px) * (1 if gx > 0 else -1) > 2.0 and t < 40.0:
                d = math.hypot(gx - px, 1.0 - py)
                (dx, dy, side), = ws.round_things([(px, py, (gx - px) / d, (1.0 - py) / d, d, side)], shelter, limits)
                px, py, t = px + dx * 1.3 * 0.08, py + dy * 1.3 * 0.08, t + 0.08
                assert min(math.hypot(px - a, py - b) - r for a, b, r in shelter) > 0.25, (x, y, px, py)
                assert road.distance([(px, py)])[0][0] > 0.5
            assert t < 16.0, (x, y, t, px, py)
    # a row of parked bikes without a gap: past its end too, not into it and back; a single post: the small turn
    row = [(0.0, 0.5 * k, 0.3) for k in range(9)]
    (dx, dy, side), = ws.round_things([(-1.5, 3.0, 1.0, 0.0, 9.0, 0)], row)
    assert dy > 0.5 and side == 1
    (dx, dy, _s), = ws.round_things([(-1.5, 0.0, 1.0, 0.0, 9.0, 0)], [(0.0, 0.1, 0.15)])
    assert 0.0 < abs(dy) < 0.5


def test_the_way_off_a_junction_of_many_lanes_leads_off_all_of_them():
    """Shibuya 2026-12-24: three friends who had crossed circled 80 s round a seam between two lanes 4 m out on the
    road: the way off led from one lane onto the next (half the points on the scramble's carriageway)."""
    from shapely.geometry import box
    lanes = [box(-20, -14 + 3.5 * k, 20, -10.55 + 3.5 * k) for k in range(8)]          # 28 m wide, 5 cm seams
    lanes += [box(-14 + 3.5 * k, -30, -10.45 + 3.5 * k, 30) for k in range(8)]         # and as wide a road across it
    road, rng = ws.RoadWall(lanes, flip=False), random.Random(1)
    for m in (0.0, 0.3, 1.2):
        for _ in range(60):
            p = (rng.uniform(-13, 13), rng.uniform(-13, 13))
            q = road.off(*p, m)
            assert not road.on(*q, max(0.0, m - 0.02)), (p, q, m)
            least = min(math.dist(p, (sx * (14 + m), sy * (14 + m))) for sx in (-1, 1) for sy in (-1, 1))
            assert math.dist(p, q) <= least + 0.3                                      # to the nearest corner
    assert road.off(0.0, 40.0, 0.3) == (0.0, 40.0)
