"""Per-place camera profiles (look.place_profile / resolve_auto) and tools/install_profiles.py; no CARLA."""
import importlib.util
from pathlib import Path

from coupledcarla import look

TABLE = {"levels": {"TUeCampus": {"profile": "CoupledReal_TUeCampus", "status": "provisional"}},
         "countries": {"NL": {"profile": "CoupledReal", "status": "fitted"}}, "fallback": "Dashcam"}


def _tool():
    p = Path(__file__).resolve().parents[1] / "tools" / "install_profiles.py"
    spec = importlib.util.spec_from_file_location("install_profiles_tool", p)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_place_profile_by_level_then_country_then_fallback():
    assert look.place_profile("TUeCampus", "NL", TABLE) == ("CoupledReal_TUeCampus", "provisional")
    assert look.place_profile("EhvCentre", "nl", TABLE) == ("CoupledReal", "fitted")
    assert look.place_profile("ShibuyaCrossing", "JP", TABLE) == ("Dashcam", "fallback")
    assert look.place_profile(None, None, {}) == ("Dashcam", "fallback")


def test_auto_is_opt_in_and_reaches_every_camera():
    said = []
    tc = {"simulation": {"camera_profile": "Dashcam", "capture": {"profile": None}}, "map": {"carla_level": "TUeCampus"}}
    assert look.resolve_auto(tc, said.append, TABLE) is None and tc["simulation"]["camera_profile"] == "Dashcam"
    tc = {"simulation": {"camera_profile": "auto", "capture": {"profile": "auto"}}, "film": {"camera_profile": "auto"},
          "map": {"carla_level": "TUeCampus"}}
    assert look.resolve_auto(tc, said.append, TABLE) == "CoupledReal_TUeCampus"
    assert tc["simulation"]["camera_profile"] == tc["simulation"]["capture"]["profile"] == "CoupledReal_TUeCampus"
    assert tc["film"]["camera_profile"] == "CoupledReal_TUeCampus"
    assert "provisional" in said[-1]
    tc = {"simulation": {"camera_profile": "auto"}, "map": {}, "city": {"country_code": "nl"}}
    assert look.resolve_auto(tc, said.append, TABLE) == "CoupledReal"
    assert "install_profiles" in said[-1]                    # one of ours: say it must be on the server


def test_ours_and_the_shipped_table():
    assert look.ours("CoupledReal") and look.ours("CoupledClean")
    assert not look.ours("Dashcam") and not look.ours("NoSuchProfile") and not look.ours("")
    name, status = look.place_profile("NoSuchLevel", "XX")      # the shipped places.json falls back to Dashcam
    assert (name, status) == ("Dashcam", "fallback")
    for lvl in ("TUeCampus", "EhvCentre", "SalamancaPlaza", "ShibuyaCrossing"):
        name, status = look.place_profile(lvl)
        assert status in ("provisional", "fitted") and (look.ours(name) or name in look.STOCK), (lvl, name)


def test_install_copies_only_ours_and_never_touches_carlas(tmp_path):
    tool = _tool()
    content = tmp_path / "Content"
    pp = tool.target_dir(content=content)
    pp.mkdir(parents=True)
    (pp / "Dashcam.json").write_text("{}")                     # a stock profile stays as it is
    said = []
    first = tool.install(pp, check=True, log=said.append)
    assert first and set(first.values()) == {"new"} and not (pp / "CoupledReal.json").exists()
    assert tool.install(pp, log=said.append) == first
    assert (pp / "CoupledReal.json").read_bytes() == (look.PROFILES / "CoupledReal.json").read_bytes()
    assert (pp / "Dashcam.json").read_text() == "{}" and not (pp / "places.json").exists()
    assert set(tool.install(pp, log=said.append).values()) == {"same"}
    assert tool.target_dir(package=tmp_path / "Pkg") == tmp_path / "Pkg/CarlaUnreal/Content/Carla/Config/PostProcess"
    assert tool.main(["--content", str(content), "--check"]) == 0


# --- demo-video cameras (film.py) on CARLA 1.0: the clip's profile, never lens effects (2026-11-28) ---------------

def test_film_takes_the_clips_profile_before_the_dashcam_default():
    # twin_salamanca set simulation.camera_profile CoupledReal, yet its film camera rendered with Dashcam
    tc = {"simulation": {"camera_profile": "CoupledReal", "capture": {"profile": None}}, "film": {"camera": {}}}
    assert look.film_profile(tc)[0] == "CoupledReal"
    tc["simulation"]["capture"]["profile"] = "CoupledReal_SalamancaPlaza"
    assert look.film_profile(tc)[0] == "CoupledReal_SalamancaPlaza"
    tc["film"]["capture"] = {"profile": "CoupledClean"}
    assert look.film_profile(tc)[0] == "CoupledClean"
    tc["film"]["camera_profile"] = "Dashcam"           # named on purpose: kept, lens effects and all
    assert look.film_profile(tc) == ("Dashcam", "film.camera_profile")


def test_film_drops_stock_lens_effects():
    for stock in ("Dashcam", "LegacyCCD", "WideHDR8MP", "GoPro"):
        name, why = look.film_profile({"simulation": {"camera_profile": stock}})
        assert name == "CoupledClean" and "lens effects" in why
    assert look.film_profile({})[0] == "CoupledClean"
    assert look.film_profile({"simulation": {"camera_profile": "AutomotiveHDRClean"}})[0] == "AutomotiveHDRClean"
    assert look.ours("CoupledClean")                   # shipped by coupled-carla, installed by install_profiles.py


def test_our_profiles_have_no_lens_effects():
    import json
    for p in sorted(look.PROFILES.glob("Coupled*.json")):
        s = json.loads(p.read_text())["settings"]
        for k, ok in (("SceneFringeIntensity", 0.0), ("FilmGrainIntensity", 0.0), ("VignetteIntensity", 0.0),
                      ("MotionBlurAmount", 0.0)):
            assert s.get("bOverride_" + k) is True, (p.name, k)       # set, so a level's post-process cannot add it
            assert float(s[k[0].lower() + k[1:]]) == ok, (p.name, k)
        assert s.get("bOverride_SceneColorTint") is True and s["sceneColorTint"] == {"r": 1, "g": 1, "b": 1, "a": 1}


def test_run_gives_the_film_its_resolved_profile():
    src = (Path(__file__).resolve().parents[1] / "coupledcarla" / "run.py").read_text()
    assert 'fc["camera_profile"], why = look.film_profile(tc)' in src
    film = (Path(__file__).resolve().parents[1] / "coupledcarla" / "film.py").read_text()
    assert '"Dashcam"), world=self.world' not in film


def test_dashcam_shadow_variants_change_only_the_shadows():
    # round 73: CARLA's Dashcam (the realism pilot's profile, lens effects and all) with lifted canyon shadows, for
    # an A/B against Dashcam itself; installed like ours, never a default
    import json
    a = json.loads((look.PROFILES / "DashcamShadows.json").read_text())["settings"]
    b = json.loads((look.PROFILES / "DashcamShadowsStrong.json").read_text())["settings"]
    assert look.ours("DashcamShadows") and look.ours("DashcamShadowsStrong")
    assert {k for k in a if a[k] != b[k]} == {"lumenSkylightLeaking", "localExposureShadowContrastScale"}
    assert 0 < a["lumenSkylightLeaking"] < b["lumenSkylightLeaking"] <= 0.3
    assert 1 > a["localExposureShadowContrastScale"] > b["localExposureShadowContrastScale"] >= 0.8
    assert a["bOverride_LumenSkylightLeaking"] and a["bOverride_LocalExposureShadowContrastScale"]
    assert a["sceneFringeIntensity"] == 0.8 and a["whiteTemp"] == 6000 and a["autoExposureMethod"] == "AEM_Histogram"
    table = json.loads(look.PLACES.read_text())
    assert not any(e["profile"].startswith("DashcamShadows") for e in table.get("levels", {}).values())


def test_photo_tone_pair_differs_from_its_base_only_in_tone():
    # light77 (round 77): the same tone change on Dashcam (realism renders, lens kept) and CoupledClean (film)
    import json
    tone = {"localExposureHighlightContrastScale", "localExposureShadowContrastScale", "colorContrast", "filmToe", "bloomIntensity", "autoExposureBias",
            "autoExposureSpeedUp", "autoExposureSpeedDown", "whiteTemp", "colorSaturation",
            "lumenSceneLightingUpdateSpeed", "lumenFinalGatherLightingUpdateSpeed"}
    clean = json.loads((look.PROFILES / "CoupledClean.json").read_text())["settings"]
    for name in look.PHOTO_PROFILES:
        s = json.loads((look.PROFILES / f"{name}.json").read_text())["settings"]
        assert look.ours(name)
        assert s["localExposureHighlightContrastScale"] == 0.75 and s["bOverride_LocalExposureHighlightContrastScale"]
        assert s["localExposureShadowContrastScale"] == 0.7 and s["bOverride_LocalExposureShadowContrastScale"]
        assert s["colorContrast"]["x"] > 1.0 and s["filmToe"] == 0.5 and s["whiteTemp"] == 6500
        assert s["colorSaturation"]["x"] == 0.85
        assert s["bloomIntensity"] <= 0.4
        # light77b: 15 % of the sky light into what Lumen leaves unlit (Shibuya's shade: 21 % of pixels black -> 1 %)
        assert s["lumenSkylightLeaking"] == 0.15 and s["bOverride_LumenSkylightLeaking"]
    photo = json.loads((look.PROFILES / "CoupledPhoto.json").read_text())["settings"]
    assert {k for k in photo if photo[k] != clean[k]} <= tone
    dash = json.loads((look.PROFILES / "DashcamPhoto.json").read_text())["settings"]
    assert dash["autoExposureSpeedUp"] == 10.0 and photo["autoExposureSpeedUp"] == clean["autoExposureSpeedUp"]
    assert dash["sceneFringeIntensity"] == 0.8 and dash["vignetteIntensity"] == 0.7     # Dashcam's lens, kept
    assert look.film_profile({"simulation": {"camera_profile": "DashcamPhoto"}})[0] == "CoupledPhoto"
