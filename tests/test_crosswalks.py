"""Scenario crossers on the placed crosswalk and its landings (coupledcarla/crosswalks.py), no CARLA needed."""
import pytest

from coupledcarla import crosswalks as cw


def _ring(cx, cy, across, depth, along_x=True, z=4.84):
    """A crosswalk outline as carla.Map.get_crosswalks gives it: corners, the first repeated at the end."""
    a, d = across / 2, depth / 2
    pts = [(-a, -d), (a, -d), (a, d), (-a, d)] if along_x else [(-d, -a), (d, -a), (d, a), (-d, a)]
    pts = [(cx + x, cy + y, z) for x, y in pts]
    return pts + [pts[0]]


def test_rings_and_rect_of_a_crosswalk():
    flat = _ring(0, 0, 8, 4) + _ring(30, 0, 6, 3, along_x=False)
    rings = cw.rings(flat)
    assert len(rings) == 2 and all(len(r) == 4 for r in rings)
    r = cw.rect(rings[0])
    assert abs(r["u"][0]) == pytest.approx(1) and r["half"] == pytest.approx(4) and r["depth"] == pytest.approx(4)
    assert r["c"][:2] == pytest.approx((0, 0))
    r2 = cw.rect(rings[1])
    assert abs(r2["u"][1]) == pytest.approx(1) and r2["half"] == pytest.approx(3)


def test_crosser_at_the_raw_node_goes_to_the_zebra_and_its_landings():
    # Nachtegaallaan: the OSM node lies in the junction corner, the placed zebra 3.5 m further down the street
    logs = []
    spawn, yaw, path = cw.snap(_ring(0, -3.5, 8, 4), start=(5.0, 0.0), path=[(-5.0, 0.0), (-9.0, 0.0)],
                               log=logs.append)
    assert spawn[:2] == pytest.approx((4 + cw.LANDING_IN_M, -3.5))      # on the near landing, off the road
    assert path[0] == pytest.approx((-4 - cw.LANDING_OUT_M, -3.5))      # on the far landing
    assert path[1] == (-9.0, 0.0)                                         # the rest of its walk kept
    assert abs(yaw) == pytest.approx(180)
    assert logs and "placed crosswalk" in logs[0]


def test_only_a_crosswalk_across_the_walk_and_near_it_matches():
    start, path = (5.0, 0.0), [(-5.0, 0.0)]
    along = _ring(0, -3.5, 8, 4, along_x=False)            # lies along the walk line: a crossing of the other road
    assert cw.snap(along, start, path) == (None, None, path)
    far = _ring(0, -15, 8, 4)                              # 13 m down the street: another crossing
    assert cw.snap(far, start, path) == (None, None, path)
    near, nearer = _ring(0, -5.5, 8, 4), _ring(0, 2.0, 8, 4)
    spawn, _, _ = cw.snap(near + nearer, start, path)
    assert spawn[1] == pytest.approx(2.0)


def test_crossing_false_keeps_the_raw_points_and_true_warns_when_none_matches():
    start, path = (5.0, 0.0), [(-5.0, 0.0)]
    assert cw.snap(_ring(0, -3.5, 8, 4), start, path, mode=False) == (None, None, path)
    logs = []
    assert cw.snap([], start, path, mode=True, log=logs.append) == (None, None, path)
    assert logs and "no placed crosswalk" in logs[0]
    quiet = []
    cw.snap([], start, path, mode="auto", log=quiet.append)
    assert quiet == []


def test_a_walk_starting_past_the_far_end_does_not_use_it():
    # spawned beyond the crosswalk's west end and walking further west: it is not crossing on it
    assert cw.snap(_ring(0, -3.5, 8, 4), (-6.0, -3.5), [(-14.0, -3.5)]) == (None, None, [(-14.0, -3.5)])


def test_a_long_walk_past_a_side_street_zebra_is_not_moved():
    # walking 40 m along a pavement over the mouth of a side street: its zebra runs the same way but is no crossing
    path = [(-40.0, -3.5)]
    assert cw.snap(_ring(0, -3.5, 8, 4), (5.0, -3.5), path) == (None, None, path)
