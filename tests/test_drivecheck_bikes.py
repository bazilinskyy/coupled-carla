"""drivecheck.BikeConflicts: cyclists riding through each other, cyclists waiting inside a junction."""
from coupledcarla import drivecheck


def _r(vid, x, y, angle, lane, speed=4.0):
    return {"id": vid, "x": str(x), "y": str(y), "angle": str(angle), "lane": lane, "speed": str(speed)}


def test_opposed_bikes_closer_than_30_cm_are_a_pass_and_followers_are_not():
    bc = drivecheck.BikeConflicts()
    for k in range(10):               # a rides north, b south on the same line: they meet at t = 0.5
        t = k * 0.1
        bc.add_step(t, [_r("a", 0, -2 + 4 * t, 0, ":134_13_0"), _r("b", 0.05, 2 - 4 * t, 180, ":134_1_0"),
                        _r("c", 10, -2 + 4 * t, 0, "x_0"), _r("d", 10, -2.2 + 4 * t, 0, "x_0")])   # d follows c 0.2 m
    res = bc.result()
    assert res["passes"] == 1 and res["passes_in_junctions"] == 1 and res["pass_places"] == [("134", 1)]


def test_a_bike_standing_in_a_junction_is_a_wait_and_one_at_the_stop_line_is_not():
    bc = drivecheck.BikeConflicts()
    for k in range(40):
        t = k * 0.1
        bc.add_step(t, [_r("q", 5, 5, 90, ":134_13_0", 0.0),            # stands 4 s inside junction 134
                        _r("s", 9, 5, 90, "-5375_0", 0.0)])              # stands on its edge before the line
    res = bc.result(4.0)
    assert res["bikes_waiting_in_junctions"] == 1 and res["wait_places"] == [("134", 1)]
    assert res["wait_s"] >= 3.9
