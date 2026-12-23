"""No makers' badges on vehicles: the badge table (data/vehicle_badges.json), neutral display names
(coupledcarla/badges.py) and the content check (tools/vehicle_badges.py)."""
import json
import re
from pathlib import Path

import pytest

from coupledcarla import badges, drivers
from tools import vehicle_badges as vb

ROOT = Path(__file__).resolve().parent.parent
MAKERS = re.compile(r"\b(mercedes|sprinter|bmw|audi|tesla|lincoln|mkz|mini|kia|niro|dodge|charger|ford|crown|"
                    r"chevrolet|impala|mustang|fuso|mitsubishi|rosa|carla|cola|actros|harley|davidson|kawasaki|"
                    r"ninja|yamaha|yzf|vespa|gazelle|diamondback|bh|toyota|prius|volkswagen|seat|leon|citroen|"
                    r"jeep|wrangler|nissan|patrol|micra|cybertruck|isetta|tazzari|cooper|crossbike)\b", re.I)


def test_every_carla10_vehicle_and_parked_mesh_is_listed():
    # a new vehicle fails here until someone has looked at it close up (tools/vehicle_closeups.py) and listed it
    listed = set(badges.vehicles())
    bps = set(drivers.sizes("1.0"))
    parked = set(json.loads((ROOT / "coupledcarla" / "data" / "parked_cars.json").read_text())["1.0"])
    assert not sorted(bps - listed)
    assert not sorted(parked - listed)


def test_display_names_never_name_a_maker():
    for vid, e in badges.vehicles().items():
        if vid.startswith("_"):
            continue
        name = e.get("display") or badges.display_name(vid)
        assert name and not MAKERS.search(name), (vid, name)


def test_display_name_falls_back_to_the_stand_in_and_the_kind():
    assert badges.display_name("vehicle.sprinter.mercedes") == badges.vehicles()["vehicle.sprinter.mercedes"]["display"]
    # a 0.9 id: its 1.0 stand-in's name
    assert badges.display_name("vehicle.mercedes.sprinter") == badges.display_name("vehicle.sprinter.mercedes")
    assert badges.display_name("vehicle.taxi.ford#taxi") == badges.display_name("vehicle.taxi.ford")
    assert badges.display_name("vehicle.unknown.thing", base_type="motorcycle") == "motorcycle"
    assert badges.display_name("vehicle.unknown.thing") == "car"


def test_every_badge_entry_says_where_what_and_how():
    for vid, b in vb.fixes():
        assert b["where"] in ("texture", "slot", "component", "mesh"), (vid, b)
        if b["where"] == "mesh":
            assert b["asset"].startswith("/Game/") and b.get("tool") and (ROOT / b["tool"]).exists(), (vid, b)
        assert b.get("what"), (vid, b)
        if b["where"] == "texture":
            assert b["asset"].startswith("/Game/") and b.get("regions"), (vid, b)
            for r in b["regions"]:
                assert len(r) == 4 and 0 <= r[0] < r[2] <= 1 and 0 <= r[1] < r[3] <= 1, (vid, r)
        if b["where"] == "slot":
            assert b.get("material") and b.get("fix_material"), (vid, b)


# --- the check on synthetic inventories ------------------------------------------------------------------------

MI_BADGE = "/Game/Carla/Static/Car/X/MI_X_Logo.MI_X_Logo"
MI_BODY = "/Game/Carla/Static/Car/X/MI_X_Body.MI_X_Body"
TEX = "/Game/Carla/Static/Car/X/T_X_Wheel_d.T_X_Wheel_d"


def inv(override=None, visible=True, extra_bp=None):
    comps = [{"name": "VehicleMesh", "mesh": "/Game/X/SK_X.SK_X", "override_materials": override or [],
              "slots": [{"slot": "Body", "material": MI_BODY}, {"slot": "Logo", "material": MI_BADGE}]},
             {"name": "SM_Emblem", "mesh": "/Game/X/SM_X_Star.SM_X_Star", "slots": [], "visible": visible,
              "hidden_in_game": not visible}]
    d = {"blueprints": {"vehicle.x.y": {"components": comps}},
         "parked": {}, "materials": {MI_BODY: {"textures": {"Diffuse": TEX}}, MI_BADGE: {"textures": {}}}}
    if extra_bp:
        d["blueprints"][extra_bp] = {"components": []}
    return d


TABLE = {"vehicle.x.y": {"display": "car", "badges": [
    {"where": "slot", "material": MI_BADGE, "fix_material": MI_BODY, "what": "maker's roundel", "fix": "body"},
    {"where": "component", "component": "SM_Emblem", "what": "bonnet star", "fix": "hidden"},
    {"where": "texture", "asset": TEX, "regions": [[0.4, 0.4, 0.6, 0.6]], "what": "wheel cap", "fix": "blanked"}]}}


def test_a_new_vehicle_is_flagged_unchecked():
    probs = vb.check(inv(override=[None, MI_BODY], visible=False, extra_bp="vehicle.new.car"), table=TABLE)
    assert ("UNCHECKED", "vehicle.new.car") in [(p[0], p[1]) for p in probs]


def test_a_badge_slot_still_drawn_and_a_visible_part_are_flagged():
    codes = {p[0] for p in vb.check(inv(), table=TABLE)}
    assert {"SLOT", "HIDDEN"} <= codes
    assert not {p[0] for p in vb.check(inv(override=[None, MI_BODY], visible=False), table=TABLE)}


def test_names_that_say_logo_are_suspect_unless_accounted_for():
    table = {"vehicle.x.y": {"display": "car", "badges": []}}
    probs = vb.check(inv(), table=table)
    assert any(p[0] == "SUSPECT" and "MI_X_Logo" in p[2] for p in probs)


def test_texture_regions_must_be_flat(tmp_path):
    pytest.importorskip("PIL")
    from PIL import Image, ImageDraw
    im = Image.new("RGB", (100, 100), (90, 90, 90))
    ImageDraw.Draw(im).ellipse((42, 42, 58, 58), fill=(230, 230, 230))      # a roundel in the region
    (tmp_path / "tex").mkdir()
    im.save(tmp_path / "tex" / "T_X_Wheel_d.png")
    fixed = inv(override=[None, MI_BODY], visible=False)
    assert [p[0] for p in vb.check(fixed, tmp_path / "tex", table=TABLE)] == ["TEXTURE"]
    # blank paints the region over from round it (inpainting with cv2, its ring's median without): then it passes
    vb.blank(tmp_path / "tex" / "T_X_Wheel_d.png", [[0.4, 0.4, 0.6, 0.6]], tmp_path / "tex" / "T_X_Wheel_d.png")
    assert vb.check(fixed, tmp_path / "tex", table=TABLE) == []
    px = Image.open(tmp_path / "tex" / "T_X_Wheel_d.png").getpixel((50, 50))
    assert max(abs(a - 90) for a in px) <= 4


def test_marks_go_and_the_uv_island_crossing_the_region_stays(tmp_path):
    pytest.importorskip("cv2")
    from PIL import Image, ImageDraw
    im = Image.new("RGB", (200, 200), (20, 20, 20))                          # a black tyre band ...
    d = ImageDraw.Draw(im)
    d.rectangle((0, 0, 90, 199), fill=(170, 170, 170))                       # ... next to a grey UV island
    for x in (105, 125, 145):
        d.rectangle((x, 90, x + 10, 110), fill=(170, 170, 170))              # grey letters on the band
    src = tmp_path / "T_Y_d.png"
    im.save(src)
    region = [0.35, 0.35, 0.85, 0.65]                                        # crosses the island's edge
    assert vb.marks_left(src, region) > 0.05
    vb.blank(src, [region], src)
    out = Image.open(src)
    assert vb.marks_left(src, region) <= vb.MARKS_MAX
    assert out.getpixel((80, 100))[0] > 150 and out.getpixel((130, 100))[0] < 60   # island kept, letter gone


def test_clone_lays_a_clean_piece_over_the_mark(tmp_path):
    np = pytest.importorskip("numpy")
    pytest.importorskip("cv2")
    from PIL import Image
    a = np.random.default_rng(1).integers(90, 110, (200, 200, 3)).astype("uint8")
    a[60:90, 40:160] = 240                                                   # lettering on a worn surface
    Image.fromarray(a).save(tmp_path / "a.png")
    vb.blank(tmp_path / "a.png", [[0.15, 0.25, 0.85, 0.5]], tmp_path / "b.png", fill="clone", sample=[0.15, 0.6])
    b = np.array(Image.open(tmp_path / "b.png"))
    assert b.max() < 125 and b[60:90, 40:160].std() > 3                      # gone, and as rough as before
    assert (b[:45] == a[:45]).all()
    with pytest.raises(ValueError):
        vb.blank(tmp_path / "a.png", [[0.1, 0.1, 0.9, 0.9]], tmp_path / "c.png", fill="clone", sample=[0.5, 0.5])


def test_nearest_keeps_an_island_edge_sharp(tmp_path):
    np = pytest.importorskip("numpy")
    pytest.importorskip("cv2")
    from PIL import Image
    a = np.full((100, 100, 3), 40, "uint8")
    a[:, 50:] = 250
    a[45:55, 40:60] = 150                                                    # a mark across the edge
    Image.fromarray(a).save(tmp_path / "a.png")
    vb.blank(tmp_path / "a.png", [[0.3, 0.3, 0.7, 0.7]], tmp_path / "b.png", fill="nearest")
    assert set(np.unique(np.array(Image.open(tmp_path / "b.png")))) == {40, 250}


def test_marks_of_the_base_colour_go_from_another_map(tmp_path):
    np = pytest.importorskip("numpy")
    pytest.importorskip("cv2")
    from PIL import Image
    d, orm = np.full((100, 100, 3), 60, "uint8"), np.full((100, 100, 3), 60, "uint8")
    d[45:55, 45:55], orm[45:55, 45:55] = 220, 75                             # too faint in the ORM map to find there
    Image.fromarray(d).save(tmp_path / "d.png")
    Image.fromarray(orm).save(tmp_path / "orm.png")
    vb.blank(tmp_path / "orm.png", [[0.3, 0.3, 0.7, 0.7]], tmp_path / "o.png", mask_png=tmp_path / "d.png")
    assert np.array(Image.open(tmp_path / "o.png")).max() <= 62


def test_grey_takes_the_colour_and_keeps_the_shade(tmp_path):
    from PIL import Image
    im = Image.new("RGB", (40, 40), (20, 60, 130))
    im.paste((90, 92, 90), (20, 0, 40, 40))
    im.save(tmp_path / "a.png")
    vb.blank(tmp_path / "a.png", [[0, 0, 1, 0.5]], tmp_path / "b.png", fill="grey")
    b = Image.open(tmp_path / "b.png")
    assert len(set(b.getpixel((5, 5)))) == 1 and 50 < b.getpixel((5, 5))[0] < 62
    assert b.getpixel((30, 5)) == (90, 92, 90) and b.getpixel((5, 30)) == (20, 60, 130)


def test_touched_files_are_content_relative():
    assert vb.content_file(TEX) == "Carla/Static/Car/X/T_X_Wheel_d.uasset"
    assert vb.content_file("/Engine/X.X") is None
    files = vb.touched()
    assert all(f.endswith(".uasset") and not f.startswith("/") for f in files)
