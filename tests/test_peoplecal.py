"""coupledcarla/peoplecal.py: people per view calibrated to the street photos (round 76), and the file it reads."""
import json

import pytest

from coupledcarla import peoplecal as PC


def _row(place, typ, lat, lon, pp, rp, pc=0, rc=0, pf=1.0, bf=1.0):
    return {"place": place, "type": typ, "lat": lat, "lon": lon, "photo_person": pp, "render_person": rp,
            "photo_cyclist": pc, "render_cyclist": rc, "people_factor": pf, "bike_factor": bf}


def test_counted_takes_the_scores_thresholds_nms_and_near_boxes_only():
    h = 400
    dets = [["person", 0.5, [10, 100, 30, 200]], ["person", 0.45, [11, 101, 31, 199]],   # one person, two prompts
            ["person", 0.2, [100, 100, 120, 200]],                                         # under the score
            ["person", 0.6, [200, 100, 205, 110]],                                         # 10 px: far, not counted
            ["cyclist", 0.4, [300, 50, 340, 150]], ["car", 0.9, [0, 0, 50, 50]]]
    assert PC.counted(dets, 600, h) == {"person": 1, "cyclist": 1}
    assert PC.counted(dets, 600, h, min_box=0.0)["person"] == 2


def test_shrunk_ratio_pulls_towards_the_prior():
    assert PC.shrunk(100, 50, 1.0) == pytest.approx(105 / 55)
    assert PC.shrunk(0, 0, 0.8) == pytest.approx(0.8)             # nothing counted: the prior
    assert PC.shrunk(4, 0, 1.0) == pytest.approx(9 / 5)            # people in the photos, none in the renders
    assert PC.shrunk(1000, 1, 1.0) == PC.CLAMP[1] and PC.shrunk(0, 1000, 1.0) == PC.CLAMP[0]


def test_fit_levels_and_the_render_factor():
    rows = ([_row("a", "campus", 51.0, 5.0, 1, 2) for _ in range(40)] +
            [_row("b", "pedestrian_zone", 40.0, -5.0, 3, 1) for _ in range(40)])
    cal = PC.fit(rows)
    assert cal["places"]["a"]["walkers"]["factor"] == pytest.approx(0.5, abs=0.05)
    assert cal["places"]["b"]["walkers"]["factor"] == pytest.approx(3.0, abs=0.2)
    assert cal["types"]["campus"]["walkers"]["factor"] == pytest.approx(0.5, abs=0.05)
    assert cal["global"]["walkers"]["factor"] == pytest.approx(160 / 120, abs=0.05)
    assert cal["places"]["a"]["radius_m"] == PC.PLACE_MARGIN_M and cal["places"]["a"]["views"] == 40
    # a round rendered at half the people found half as many: the same factor once divided by what it rendered with
    half = PC.fit([dict(r, render_person=r["render_person"] / 2, people_factor=0.5) for r in rows])
    assert half["places"]["a"]["walkers"]["factor"] == pytest.approx(cal["places"]["a"]["walkers"]["factor"])


def test_lookup_place_then_type_then_global():
    rows = [_row("a", "campus", 51.0, 5.0, 1, 2) for _ in range(20)] + \
           [_row("b", "shopping", 52.0, 5.0, 4, 1) for _ in range(20)]
    cal = PC.fit(rows)
    f, src = PC.lookup(cal, 51.001, 5.001, "shopping")
    assert src == "place a" and f["walkers"] == cal["places"]["a"]["walkers"]["factor"]
    f, src = PC.lookup(cal, 30.0, 5.0, "shopping")                    # elsewhere: its place type
    assert src == "type shopping" and f["walkers"] == cal["types"]["shopping"]["walkers"]["factor"]
    assert PC.lookup(cal, 30.0, 5.0, "industrial")[1] == "global"
    assert PC.lookup({}, 51.0, 5.0, "campus") == ({"walkers": 1.0, "cyclists": 1.0}, "none")


def test_the_shipped_calibration_is_complete():
    cal = json.loads(PC.DATA.read_text())
    assert cal["fitted"]["views"] > 0 and cal["fitted"]["rounds"]
    lo, hi = PC.CLAMP
    for level in [cal["global"]] + list(cal["types"].values()) + list(cal["places"].values()):
        for kind in PC.KINDS:
            assert lo <= level[kind]["factor"] <= hi
    for e in cal["places"].values():
        assert -90 <= e["lat"] <= 90 and e["radius_m"] > 0
    assert PC.load(PC.DATA) == cal


def test_tool_round_specs_and_render_columns():
    import sys
    from pathlib import Path
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "tools"))
    import people_calibrate as T
    import realism_check as RC
    assert T.split_rounds("r73p,r74q:bikes=0.25") == [("r73p", {}), ("r74q", {"bikes": 0.25})]
    assert T.split_rounds("r1:people=0.5+bikes=2") == [("r1", {"people": 0.5, "bikes": 2.0})]
    cols = RC.people_columns({"place_type": "campus", "people_factor": 0.55, "bike_factor": 0.46,
                              "calibration": "place tue_campus", "visible_share": 0.98, "outfit_repeats": 0})
    assert cols == {"place_type": "campus", "people_factor": 0.55, "bike_factor": 0.46,
                    "people_calibration": "place tue_campus", "kerb_visible": 0.98, "outfit_repeats": 0}
    assert RC.people_columns({}) == {}
