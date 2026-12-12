"""Road signs at the kerb (signkerb.py) and the placement audit's rules (signalaudit.py): no CARLA, no SUMO."""
import math

import pytest

from coupledcarla import signalaudit as SA, signkerb as SK


def _road(x, y, z=0.0):
    """A two-way road along x (|y| <= 3.5) with a 2 m cycle track on its south side (3.5 < y <= 5.5)."""
    return abs(y) <= 3.5 or 3.5 < y <= 5.5


def _nearest(x, y, z=0.0):
    """The nearest lane: the eastbound lane (y 1.75, width 3.5), or the cycle track beyond it (y 4.5, width 2)."""
    return (x, 4.5, 0.0, 2.0) if y > 3.5 else (x, 1.75, 0.0, 3.5) if y > 0 else (x, -1.75, 180.0, 3.5)


def _sign(x, y, travel_yaw, z=0.0):
    """A post and its plate as ndwsigns places them: post yaw = travel yaw + 90, the plate 5 cm in front."""
    face = travel_yaw + 90.0
    r = math.radians(face + 90.0)
    return [[0, x, y, z, face, 1.0, "sign"], [1, x + 0.05 * math.cos(r), y + 0.05 * math.sin(r), z + 1.6, face, 1.0,
                                               "sign"]]


MESHES = ["/Game/Carla/Static/Pole/SM_Pole01.SM_Pole01", "/Game/CoupledCarla/Signs/NL/SM_NL_E1.SM_NL_E1"]


def test_a_sign_out_in_the_walkway_moves_to_the_kerb_strip_with_its_plate():
    """Eindhoven's E1 on the Parklaan (2026-12-12): 1.5 m into the walkway beyond the red cycle path (here 2 m)."""
    data = {"meshes": MESHES, "items": _sign(10.0, 7.5, 0.0), "place": {"iso3": "NLD"}}
    assert SK.fix_items(data, _nearest, _road) == 1
    post, plate = data["items"]
    assert post[1] == pytest.approx(10.0) and post[2] == pytest.approx(5.5 + SK.kerb_m("NLD"), abs=0.03)
    assert plate[2] == pytest.approx(post[2], abs=0.011) and plate[1] == pytest.approx(9.95)    # moved with it
    assert data["counts"]["sign_to_kerb"] == 1


def test_signs_in_the_kerb_strip_far_off_or_across_the_road_stay():
    near = _sign(10.0, 6.5, 0.0)                         # 1.0 m past the cycle track: in the strip
    far = _sign(30.0, 30.0, 0.0)                         # by a path of its own
    across = _sign(50.0, 9.0, 90.0)                      # turned across the road: a side street's sign
    data = {"meshes": MESHES, "items": near + far + across}
    before = [list(it) for it in data["items"]]
    assert SK.fix_items(data, _nearest, _road) == 0 and data["items"] == before


def test_no_entry_signs_facing_against_the_lane_move_too():
    data = {"meshes": MESHES, "items": _sign(10.0, 8.0, 180.0)}      # faces the eastbound lane's traffic head-on
    assert SK.fix_items(data, _nearest, _road) == 1


def test_target_passes_over_another_lane():
    def on_lane(x, y):
        return 5.5 < y < 6.6                               # a second strip right beyond the kerb spot
    to = SK.target(0.0, 9.0, (0.0, 4.5, 0.0, 2.0), 0.6, on_lane)
    assert to is not None and to[1] >= 6.6 and to[1] < 9.0


def test_audit_checks():
    zebra = [(48.0, -4.0), (52.0, -4.0), (52.0, 4.0), (48.0, 4.0)]
    ok = SA.ped_checks(47.7, 4.4, 90.0, zebra, 0.0, 0.6)           # beside the zebra's north end, facing south
    assert not any(ok.values())
    down_street = SA.ped_checks(55.0, 12.0, 0.0, zebra, 0.0, 0.6)   # 8 m away, facing along the road
    assert down_street["not_at_crossing"] and down_street["facing_off"]
    assert SA.ped_checks(47.7, 9.0, 90.0, zebra, 0.0, 5.0)["in_walk"]
    v = SA.vehicle_checks(1.0, 0.0, 5.0, 0.6)
    assert not any(v.values())
    assert SA.vehicle_checks(12.0, 0.0, 90.0, -0.1)["not_at_stop"] and SA.vehicle_checks(1.0, 0.0, 90.0, 0.6)[
        "facing_off"]
    s = SA.sign_checks(0.0, 4.5, 180.0, (0.0, 1.75, 0.0), 0.6, False)
    assert not any(s.values())                                      # right of eastbound traffic, facing it
    s = SA.sign_checks(0.0, -4.5, 180.0, (0.0, 1.75, 0.0), 0.6, False, opposite_between=True)
    assert s["wrong_side"]                                          # beyond the westbound lanes
    assert SA.sign_checks(0.0, -4.5, 180.0, (0.0, 1.75, 0.0), 0.6, True, opposite_between=True)["wrong_side"] \
        is False                                                    # left-hand roads: the left is the kerb side
    assert SA.stacked([(0.0, 0.0, 90.0), (0.1, 0.0, 92.0), (0.1, 0.0, 270.0), (5.0, 0.0, 90.0)]) == [1]


def test_moved_posts_do_not_stack():
    """Two signs of the same traffic in a line across the walkway would land on one kerb spot: the second goes beside."""
    data = {"meshes": MESHES, "items": _sign(10.0, 7.5, 0.0) + _sign(10.0, 9.5, 0.0)}
    assert SK.fix_items(data, _nearest, _road) == 2
    posts = [it for it in data["items"] if it[0] == 0]
    assert math.hypot(posts[0][1] - posts[1][1], posts[0][2] - posts[1][2]) >= SK.APART_M - 1e-6
    assert SA.stacked([(p[1], p[2], p[4]) for p in posts]) == []



def test_a_sign_beyond_a_cycle_path_stands_at_its_outer_edge_not_on_it():
    """The cycle path 3.5..5.5 is not in the OpenDRIVE (the Parklaan's BGT fietspad): only on_cycle knows it."""
    def road(x, y, z=0.0):
        return abs(y) <= 3.5

    def nearest(x, y, z=0.0):
        return (x, 1.75, 0.0, 3.5) if y > 0 else (x, -1.75, 180.0, 3.5)

    def on_cycle(x, y):
        return 3.5 <= y <= 5.5
    near = {"meshes": MESHES, "items": _sign(10.0, 5.8, 0.0)}           # 0.3 m past the cycle path: stays
    assert SK.fix_items(near, nearest, road, on_cycle=on_cycle) == 0
    far = {"meshes": MESHES, "items": _sign(20.0, 8.5, 0.0)}            # 3 m past it: to its edge + 0.6, not onto it
    assert SK.fix_items(far, nearest, road, on_cycle=on_cycle) == 1
    assert abs(far["items"][0][2] - 6.1) < 0.3 and not on_cycle(0, far["items"][0][2])
    on = {"meshes": MESHES, "items": _sign(30.0, 4.5, 0.0)}             # on the cycle path: off it, outwards
    assert SK.fix_items(on, nearest, road, on_cycle=on_cycle) == 1
    assert 5.5 < on["items"][0][2] < 6.5
    same = {"meshes": MESHES, "items": _sign(20.0, 8.5, 0.0)}           # without on_cycle it would go onto it
    SK.fix_items(same, nearest, road)
    assert on_cycle(0, same["items"][0][2])
