"""tools/walker_lineup.py's head test on synthetic views (no server)."""
import importlib.util
from pathlib import Path

import numpy as np

_spec = importlib.util.spec_from_file_location("walker_lineup", Path(__file__).resolve().parent.parent / "tools" / "walker_lineup.py")
wl = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(wl)

MPP = 0.005          # 5 mm a pixel: a 1.8 m walker is 360 px high


def _view(blob=False, tagged=True, dark_head=False):
    """A grey street, a walker 1.8 m high (head 0.22 m wide, brown hair) and optionally a dark blob 0.4 m wide over
    the head: in the walker's mask (tagged) or not."""
    H, W = 500, 300
    empty = np.full((H, W, 3), 140, np.uint8)
    rgb = empty.copy()
    mask = np.zeros((H, W), bool)
    top, cx = 100, 150
    mask[top:top + 360, cx - 22:cx + 22] = True                 # head, then body
    mask[top + 50:top + 360, cx - 50:cx + 50] = True            # shoulders down
    rgb[mask] = (90, 80, 120)
    rgb[top:top + 30, cx - 22:cx + 22] = (20, 20, 20) if dark_head else (80, 55, 35)
    if blob:
        b = np.zeros((H, W), bool)
        b[top - 40:top + 10, cx - 40:cx + 40] = True
        rgb[b] = (12, 10, 10)
        if tagged:
            mask |= b
    return mask, rgb, empty


def test_a_plain_walker_passes():
    mask, rgb, empty = _view()
    m = wl.head_metrics(mask, rgb, empty, MPP, 1.8)
    assert abs(m["height_m"] - 1.8) < 0.01 and abs(m["height_ratio"] - 1.0) < 0.01
    assert 0.2 < m["head_width_m"] < 0.25 and m["head_dark"] == 0 and m["loose_dark_cm2"] == 0
    assert m["head_width_ratio"] < wl.LIMITS["head_width_ratio"] and wl.flags_of(m, ref_head_dark=0.0) == []


def test_a_blob_over_the_head_is_flagged_tagged_or_not():
    mask, rgb, empty = _view(blob=True)
    f = wl.flags_of(wl.head_metrics(mask, rgb, empty, MPP, 1.8), ref_head_dark=0.1)
    assert any("wide" in x for x in f) and any("box high" in x for x in f)
    mask, rgb, empty = _view(blob=True, tagged=False)
    m = wl.head_metrics(mask, rgb, empty, MPP, 1.8)
    assert m["loose_dark_cm2"] > 150 and any("not tagged" in x for x in wl.flags_of(m))


def test_black_hair_is_reported_not_flagged():
    """0103's short black hair from behind is 77 % very dark, as dark as a blob: head_dark is no flag."""
    mask, rgb, empty = _view(dark_head=True)
    m = wl.head_metrics(mask, rgb, empty, MPP, 1.8)
    assert m["head_dark"] > 0.5                                  # 30 of the top 50 rows are black hair
    assert wl.flags_of(m) == [] and wl.flags_of(m, ref_head_dark=0.0) == []


def test_no_walker_pixels():
    assert wl.head_metrics(np.zeros((50, 50), bool), np.zeros((50, 50, 3), np.uint8)) == {}
    assert wl.flags_of({}) == ["walker not in the picture"]


def test_sheet_writes_one_row_per_walker(tmp_path):
    mask, rgb, empty = _view()
    m = wl.head_metrics(mask, rgb, empty, MPP, 1.8)
    m["mpp"] = MPP
    p = wl.sheet([("0100 female adult", rgb, rgb, m, m, ""), ("0101", rgb, rgb, m, {}, "back: x")], tmp_path / "s.jpg",
                 tile_h=120)
    from PIL import Image
    im = Image.open(p)
    assert im.height == 2 * (120 + 34) and im.width > 4 * 30


def test_an_untagged_walker_is_found_by_the_change_and_flagged():
    """A walker whose meshes carry no pedestrian tag (no physics asset: CARLA tags skeletal meshes by its folder) is
    found by what changed against the empty spot, sky and the outside of its box left out, and flagged."""
    mask, rgb, empty = _view()
    tags = np.full(mask.shape, 8, np.uint8)            # sidewalk
    tags[:60] = wl.SKY
    empty_tags = tags.copy()
    tags[mask] = 0                                      # the walker: unlabelled
    rgb[:60] = 250                                      # a cloud moved: sky, not the walker
    rgb[400:, :10] = 0                                  # something changed outside the walker's box
    m = wl.measure(tags, rgb, empty, MPP, 1.8, empty_tags, box=(30, 70, 270, 480))
    assert m["mask"] == "diff" and m["walker_tag"] == 0 and m["tagged_share"] == 0
    assert m["top_px"] == 100 and 0.2 < m["head_width_m"] < 0.25 and "height_ratio" not in m
    assert m["head_width_ratio"] < wl.LIMITS["head_width_ratio"]
    assert any("not pedestrian" in x for x in wl.flags_of(m))
    tags[mask] = wl.PEDESTRIAN                          # tagged: the semantic mask, nothing flagged
    m = wl.measure(tags, rgb, empty, MPP, 1.8, empty_tags, box=(30, 70, 270, 480))
    assert m["mask"] == "semantic" and m["tagged_share"] == 1.0 and wl.flags_of(m) == []


def test_the_walker_box_holds_a_walker_in_front_of_the_camera():
    c0, r0, c1, r1 = wl.walker_box()
    w, h = wl.SIZE
    assert c0 < w / 2 < c1 and 0 <= r0 < h / 3 and h / 2 < r1 <= h
