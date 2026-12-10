"""Photo lenses (coupledcarla/lens.py): the camera model kept in views.csv, the compared pinhole view, undistortion."""
import json
import math

import numpy as np
import pytest

from coupledcarla import lens as L
from coupledcarla import realism as R
from coupledcarla import streetphotos as SP

ROW = {"id": "map_1", "source": "mapillary", "projection": "pinhole", "width": 768, "height": 576}


def pinhole_hfov(focal):
    return math.degrees(2 * math.atan(0.5 / focal))


def gopro():
    # a barrel action camera as Mapillary's SfM gives it (focal 0.5 of the larger side, k1 -0.2, k2 0.03)
    return dict(ROW, hfov=pinhole_hfov(0.5), camera_type="perspective", focal=0.5, k1=-0.2, k2=0.03)


def test_radial_model_inverts_and_folds():
    for kind, k1, k2 in (("perspective", -0.2, 0.03), ("perspective", 0.05, -0.1), ("fisheye", -0.02, 0.001)):
        for r in (0.1, 0.6, 1.2):
            rd = float(L.radial(r, kind, k1, k2))
            assert L.undistort_radius(rd, kind, k1, k2) == pytest.approx(r, abs=1e-6)
    # k2 < 0 makes the perspective model turn back: rays past the fold have no pixel
    fold = L.fold_radius("perspective", 0.0, -0.05)
    assert fold == pytest.approx(math.sqrt(2), abs=0.01)      # d/dr r (1 - 0.05 r^4) = 0
    assert L.fold_radius("perspective", 0.0, 0.0) == 20.0


def test_model_from_row_and_old_rows():
    kind, f, k1, k2 = L.model(gopro())
    assert (kind, k1, k2) == ("perspective", -0.2, 0.03) and f == pytest.approx(0.5 * 768)
    kind, f, k1, k2 = L.model(dict(ROW, hfov=90.0))           # a row from before round 76: pinhole at its hfov
    assert (kind, k1, k2) == ("perspective", 0.0, 0.0) and f == pytest.approx(384.0)
    kind, f, _, _ = L.model(dict(ROW, hfov=180.0, camera_type="fisheye", focal=""))      # equidistant from hfov
    assert kind == "fisheye" and f == pytest.approx(384 / (math.pi / 2))


def test_rule_values():
    assert L.rule("off") is None and L.rule(None) is None and L.rule("") is None
    assert L.rule("on") == {"max_hfov": L.MAX_HFOV} and L.rule("90") == {"max_hfov": 90.0}
    assert L.rule({"max_hfov": 80}) == {"max_hfov": 80.0}
    assert L.rule("400") == {"max_hfov": L.MAX_COMPARE}


def test_compare_view_leaves_plain_and_narrow_photos_alone():
    on = L.rule("on")
    for v in (dict(ROW, hfov=70.0), dict(ROW, hfov=70.0, camera_type="perspective", focal=0.7, k1=0.001, k2=0.0),
              dict(ROW, hfov=90.0, projection="equirect"), dict(ROW, hfov=120.0, source="twin"), dict(ROW, hfov=99.0)):
        assert L.compare_view(v, on) is v
    assert L.compare_view(gopro(), None) is not None and L.compare_view(gopro(), None) == gopro()


def test_a_wide_pinhole_photo_is_cropped_at_its_own_focal_length():
    v = dict(ROW, hfov=123.0)
    cv = L.compare_view(v, L.rule("on"))
    f = 384 / math.tan(math.radians(61.5))
    assert cv["hfov"] == pytest.approx(100.0, abs=0.3)
    assert cv["width"] == pytest.approx(2 * f * math.tan(math.radians(50)), abs=2)
    assert cv["height"] == min(576, cv["width"])           # vertically also at most 100 deg (108 deg here)
    assert (cv["photo_width"], cv["photo_height"], cv["photo_hfov"]) == (768, 576, 123.0)
    assert cv["lens_tag"].startswith("lens")
    assert L.edge_tol(cv) == L.edge_tol(v) == 8           # boundary F keeps the photo's tolerance (same angle)
    # the crop is the photo's middle: the rectified image equals the centre of the photo
    img = (np.arange(576 * 768) % 251).astype(np.uint8).reshape(576, 768)
    out = L.rectify(img, cv, nearest=True)
    y0, x0 = (576 - cv["height"]) // 2, (768 - cv["width"]) // 2
    assert out.shape == (cv["height"], cv["width"])
    assert (out == img[y0:y0 + cv["height"], x0:x0 + cv["width"]]).mean() > 0.99


def test_barrel_photo_is_undistorted_to_the_true_field_of_view():
    v = gopro()
    assert L.border_shift(v) > 50                           # the corners are far from where a pinhole puts them
    cv = L.compare_view(v, L.rule("180"))
    tx = L.undistort_radius(0.5 / 0.5, "perspective", -0.2, 0.03)      # the edge's true direction
    assert cv["hfov"] == pytest.approx(math.degrees(2 * math.atan(tx)), abs=0.3)
    assert cv["hfov"] > v["hfov"] + 5 and cv["width"] > 768
    assert "perspective"[0] in cv["lens_tag"] and cv["lens_tag"] != L.compare_view(v, L.rule("on"))["lens_tag"]


def scene(w, h, f, xs_deg):
    """A label map of a pinhole camera (focal f px) seeing vertical poles at the given azimuths (deg)."""
    out = np.zeros((h, w), np.uint8)
    u = (np.arange(w) + 0.5 - w / 2) / f
    for az in xs_deg:
        out[:, np.abs(np.degrees(np.arctan(u)) - az) < 1.0] = 1
    return out


def test_rectify_undoes_the_distortion():
    v = gopro()
    kind, f, k1, k2 = L.model(v)
    # the distorted photo of a scene: each photo pixel looks along its undistorted ray
    big_f, big_w = f, 4000
    truth = scene(big_w, 3000, big_f, (-45, -30, -15, 0, 15, 30, 45))
    yy, xx = np.mgrid[0:576, 0:768] + 0.5
    xd, yd = (xx - 384) / f, (288 - yy) / f
    rd = np.hypot(xd, yd)
    ru = L.undistort_radius(rd, kind, k1, k2)
    s = np.where(rd > 0, ru / np.maximum(rd, 1e-12), 1.0)
    photo = R._sample(truth, big_w / 2 + big_f * xd * s, 1500 - big_f * yd * s, True)
    cv = L.compare_view(v, L.rule("on"))
    rect = L.rectify(photo, cv, nearest=True)
    want = scene(cv["width"], cv["height"], f, (-45, -30, -15, 0, 15, 30, 45))
    assert (rect == want).mean() > 0.97
    # comparing the photo as if it were pinhole puts the outer poles far off
    naive = scene(768, 576, f, (-45, -30, -15, 0, 15, 30, 45))
    assert (photo == naive).mean() < (rect == want).mean() - 0.02


def test_mapillary_record_keeps_the_camera_model():
    x = {"id": 7, "camera_type": "perspective", "camera_parameters": [0.5, -0.2, 0.03], "width": 4000,
         "height": 3000, "computed_compass_angle": 90.0, "computed_geometry": {"coordinates": [5.0, 51.0]},
         "captured_at": 1.7e12, "thumb_2048_url": "u"}
    r = SP.mapillary_record(x)
    assert (r["camera_type"], r["focal"], r["k1"], r["k2"]) == ("perspective", 0.5, -0.2, 0.03)
    assert r["fov"] == pytest.approx(pinhole_hfov(0.5))
    assert SP.mapillary_record(dict(x, camera_type="fisheye")) is None          # left out unless asked
    fe = SP.mapillary_record(dict(x, camera_type="fisheye", camera_parameters=[0.5, 0.0, 0.0]), fisheye=True)
    assert fe["kind"] == "action" and fe["camera_type"] == "fisheye"
    assert fe["fov"] == pytest.approx(2 * math.degrees(4000 / (2 * 0.5 * 4000)), abs=0.1)   # equidistant
    pano = SP.mapillary_record(dict(x, camera_type="spherical"))
    assert "camera_type" not in pano and pano["projection"] == "equirect"


def test_exif_sources_name_fisheyes_only():
    assert L.from_exif("EF8-15mm f/4L Fisheye USM", None, 100.0, 4000, 3000)["camera_type"] == "fisheye"
    assert L.from_exif("EF8-15mm f/4L Fisheye USM", None, 100.0, 4000, 3000)["focal"] == pytest.approx(
        2000 / math.tan(math.radians(50)) / 4000, abs=1e-5)
    assert L.from_exif("EF-S18-55mm", "Canon EOS 600D") == {"camera_type": "", "focal": "", "k1": "", "k2": ""}


def test_views_csv_keeps_the_lens_and_reads_old_files(tmp_path):
    v = {k: "" for k in R.VIEW_FIELDS}
    v.update(id="map_1", source="mapillary", src_id="1", kind="mapillary", lat=51.0, lon=5.0, heading=10.0,
             pitch=0.0, roll=0.0, hfov=90.0, width=768, height=576, height_m=1.4, projection="pinhole",
             src_heading=10.0, camera_type="perspective", focal=0.5, k1=-0.2, k2=0.03)
    R.write_views(tmp_path / "views.csv", [v])
    back = R.read_views(tmp_path / "views.csv")[0]
    assert L.model(back) == ("perspective", 384.0, -0.2, 0.03)
    old = tmp_path / "old.csv"
    old.write_text(",".join(R.VIEW_FIELDS[:-4]) + "\n" + ",".join(str(v[k]) for k in R.VIEW_FIELDS[:-4]) + "\n")
    o = R.read_views(old)[0]
    assert "camera_type" not in o and L.compare_view(o, L.rule("on")) is o


def test_select_carries_the_lens():
    rec = {"source": "mapillary", "src_id": "1", "lat": 51.0, "lon": 5.0, "heading": 0.0, "fov": 94.0,
           "projection": "pinhole", "kind": "mapillary", "width": 4000, "height": 3000, "time": "2026-06-01T10:00:00Z",
           "camera_type": "perspective", "focal": 0.5, "k1": -0.2, "k2": 0.03}
    v = R.select([rec], [50.9, 4.9, 51.1, 5.1], size=768, log=lambda m: None)[0]
    assert (v["camera_type"], v["focal"], v["k1"], v["k2"]) == ("perspective", 0.5, -0.2, 0.03)


def world(w, h, f, rays=None):
    """Cityscapes ids of a synthetic street seen by a pinhole camera (focal f px), or along given rays (h, w, 3):
    sky above the horizon, road below, building between, trees at fixed azimuths."""
    if rays is None:
        rays = R.pinhole_rays(w, h, math.degrees(2 * math.atan(w / 2 / f)))
    az = np.degrees(np.arctan2(rays[..., 0], rays[..., 2]))
    el = np.degrees(np.arcsin(np.clip(rays[..., 1], -1, 1)))
    lab = np.full(az.shape, 2, np.uint8)                          # building
    lab[el > 20] = 10                                             # sky
    lab[el < -5] = 0                                              # road
    for a in (-55, -40, -25, 0, 25, 40, 55):
        lab[(np.abs(az - a) < 4) & (el > -5)] = 8                 # trees
    return lab


def test_compare_undistorts_a_barrel_photo_end_to_end(tmp_path, monkeypatch):
    pytest.importorskip("PIL")
    import sys
    import types
    from pathlib import Path
    from PIL import Image
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "tools"))
    import realism_check as RC
    v = dict(gopro(), id="map_1", src_id="1", kind="mapillary", lat=51.0, lon=5.0, heading=0.0, pitch=0.0,
             roll=0.0, height_m=1.4, src_heading=0.0, local_time="2026-06-01 12:00", url="u")
    kind, f, k1, k2 = L.model(v)
    # the photo: each pixel looks along its undistorted ray
    yy, xx = np.mgrid[0:576, 0:768] + 0.5
    xd, yd = (xx - 384) / f, (288 - yy) / f
    rd = np.hypot(xd, yd)
    s = np.where(rd > 0, L.undistort_radius(rd, kind, k1, k2) / np.maximum(rd, 1e-12), 1.0)
    d = np.stack([xd * s, yd * s, np.ones_like(xd)], -1)
    photo = world(768, 576, f, d / np.linalg.norm(d, axis=-1, keepdims=True))
    out = tmp_path / "round"
    (out / "renders").mkdir(parents=True)
    R.write_views(out / "views.csv", [v])
    ww, wh, wf = R.wide_size(1000, 700, 104.0, 12, 6)
    wide = world(ww, wh, (ww / 2) / math.tan(math.radians(wf) / 2))
    Image.fromarray(np.repeat(wide[..., None] * 20, 3, -1)).save(out / "renders" / "map_1.png")
    (out / "renders.csv").write_text(f"id,wide_hfov\nmap_1,{wf}\n")
    pp = tmp_path / "photo.png"
    Image.fromarray(np.repeat(photo[..., None] * 20, 3, -1)).save(pp)
    monkeypatch.setattr(RC, "real_image", lambda v, out, sd=False: pp)

    class Labels:
        def __init__(self, *a):
            pass

        def __call__(self, name, rgb, width=None):
            return (rgb[..., 0].astype(int) + 10) // 20

    monkeypatch.setattr(RC, "Labels", Labels)
    res = {}
    for lens in ("off", "on"):
        args = types.SimpleNamespace(out=str(out), model="m", device="cpu", perceptual=False, exclude=None,
                                     align_from=None, sd=False, yaw_margin=12.0, pitch_margin=6.0, pano_yaw=30.0,
                                     lens=lens, dino_model="d")
        RC.cmd_compare(args)
        row = list(__import__("csv").DictReader((out / "compare.csv").open()))[0]
        res[lens] = row
        assert json.loads((out / "summary.json").read_text())["lens"] == L.rule(lens)
    on, off = res["on"], res["off"]
    assert off["lens"] == "" and int(off["cmp_width"]) == 768
    assert on["lens"].startswith("lens") and float(on["cmp_hfov"]) == pytest.approx(100.0, abs=0.5)
    assert float(on["al_miou_coarse"]) > 0.95 > float(off["al_miou_coarse"])
    assert abs(float(on["heading_error"])) < 1e-6 and abs(float(on["pitch_error"])) < 1e-6
    # spots are at the compared size, and the round says so to whoever cuts them (objects, pick pages)
    cv = RC.compared(R.read_views(out / "views.csv")[0], out)
    assert (cv["width"], cv["height"]) == (int(on["cmp_width"]), int(on["cmp_height"]))
    sp = np.asarray(Image.open(out / "spots" / "map_1.jpg"))
    assert sp.shape[1] == 2 * cv["width"] + 4


def test_score_takes_the_lens_rule_of_the_round_it_aligns_to(tmp_path):
    import sys
    import types
    from pathlib import Path
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "tools"))
    import realism_check as RC
    import realism_score as RS
    a = tmp_path / "rA" / "town"
    a.mkdir(parents=True)
    args = types.SimpleNamespace(lens=None)
    assert RS.score_lens(args, None) == RC.DEFAULT_LENS
    assert RS.score_lens(args, a / "compare.csv") == "off"              # scored before round 76: no rule
    (a / "summary.json").write_text(json.dumps({"lens": None}))
    assert RS.score_lens(args, a / "compare.csv") == "off"
    (a / "summary.json").write_text(json.dumps({"lens": {"max_hfov": 90.0}}))
    assert RS.score_lens(args, a / "compare.csv") == "90"
    assert RS.score_lens(types.SimpleNamespace(lens="off"), a / "compare.csv") == "off"
    assert RC.round_lens(a) == {"max_hfov": 90.0}
