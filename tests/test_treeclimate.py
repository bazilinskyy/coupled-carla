"""Tree species follow the place's climate: no palms or umbrella pines where winters are cold (Eindhoven's drone clip
showed CARLA's umbrella pines, palms from above, on a Dutch square, 2026-11-28)."""
from coupledcarla import scenery, treeclimate
from coupledcarla.treeclimate import Climate

EHV = Climate(3.4, 51.44, "test")          # Eindhoven: coldest month ~3 C
BCN = Climate(10.1, 41.39, "test")         # Barcelona
SAL = Climate(4.2, 40.96, "test")          # Salamanca: continental
SYD = Climate(13.0, -33.87, "test")


def test_coldest_month_from_daily_means():
    days = [f"2020-{m:02d}-01" for m in range(1, 13)] * 2
    temps = [float(m) for m in range(1, 13)] * 2
    assert treeclimate.coldest_month(days, temps) == 1.0
    assert treeclimate.coldest_month(days[:11], temps[:11]) is None      # a month missing


def test_palms_and_umbrella_pines_only_where_they_grow():
    assert not EHV.palms and not EHV.stone_pines and not EHV.tropical
    assert BCN.palms and BCN.stone_pines and not BCN.tropical
    assert not SAL.palms and not SAL.stone_pines
    assert SYD.palms
    assert Climate(None, 52.0).palms is False and Climate(None, 20.0).palms     # offline: the latitude rule


def test_families_and_meshes_follow_the_climate():
    assert treeclimate.family("palm", EHV) == "ornamental"              # a register's Trachycarpus in Eindhoven
    assert treeclimate.family("palm", BCN) == "palm"
    assert "palm" not in treeclimate.family(["oak", "palm", "cypress"], EHV)
    pines = ["SM_Pine01_L_D", "SM_TreePine01_Lod1", "SM_Pine02_A", "SM_Pine_M_v4"]
    assert treeclimate.meshes("pine", pines, EHV) == ["SM_TreePine01_Lod1", "SM_Pine02_A"]
    assert treeclimate.meshes("pine", pines, BCN) == pines
    assert "SM_Pine01_M_E" in treeclimate.STONE_PINES and "SM_TreePine02_Lod1" not in treeclimate.STONE_PINES
    assert treeclimate.meshes("oak", ["SM_Oak01_L_A"], EHV) == ["SM_Oak01_L_A"]


def test_scenery_tree_family_uses_the_map_climate():
    keep = scenery._CLIMATE[0]
    try:
        scenery._CLIMATE[0] = EHV
        assert scenery._tree_family({"genus": "Trachycarpus"}, 51.44) == "ornamental"
        assert scenery._tree_family({"genus": "Taxus"}, 51.44) == "cypress"      # a yew is no tall pine
        scenery._CLIMATE[0] = Climate(5.5, 33.0)
        assert "palm" not in scenery._tree_family({}, 33.0)                  # subtropical latitude, cool winter
        scenery._CLIMATE[0] = SYD
        assert scenery._tree_family({"genus": "Phoenix"}, -33.9) == "palm"
    finally:
        scenery._CLIMATE[0] = keep


def test_palm_like_broadleaves_are_left_out_and_swapped_everywhere():
    # twin_drones over Eindhoven's station square (2026-11-29): SM_Beech01_A's dark crown on a bare trunk and the
    # brown PlatanusBase01_A/B read as palms from a drone, in every climate
    for clim in (EHV, BCN, None):
        assert treeclimate.meshes("beech", ["SM_Beech01_A"], clim) == []
        # and PlatanusBase01_C's sparse yellow-brown crown read as autumn in summer street views (r77t, trees77)
        assert treeclimate.meshes("plane", ["SM_PlatanusBase01_A", "SM_PlatanusBase01_B", "SM_PlatanusBase01_C"],
                                  clim) == []
    cat = scenery.Catalog("1.0")
    keep = scenery._CLIMATE[0]
    try:
        scenery._CLIMATE[0] = EHV
        for k in range(20):
            for fam in ("beech", "plane"):
                mesh, _ = scenery._tree(cat, fam, 12.0, f"t{k}", crown=9.0 if k % 2 else None)
                broad = [m for f in treeclimate.BROADLEAF for m in cat.m.TREES.get(f, ())]
                assert not treeclimate.is_palm_like(mesh) and mesh in broad
    finally:
        scenery._CLIMATE[0] = keep
    L = "/Game/Carla/Static/Vegetation/00_LegacyAssets/Trees/"
    data = {"catalog": "1.0", "meshes": [L + "SM_Beech01_A.SM_Beech01_A", L + "SM_PlatanusBase01_B.SM_PlatanusBase01_B",
                                         L + "SM_Oak01_L_A.SM_Oak01_L_A"],
            "items": [[0, 1.0, 2.0, 3.0, 10, 1.0, "tree"], [1, 5.0, 2.0, 3.0, 20, 0.9, "tree"],
                      [2, 9.0, 2.0, 3.0, 30, 1.0, "tree"]]}
    assert treeclimate.fix_items(data, cat, BCN) == 2
    names = [data["meshes"][it[0]].rsplit("/", 1)[-1].split(".")[0] for it in data["items"]]
    assert not any(treeclimate.is_palm_like(n) for n in names) and names[2] == "SM_Oak01_L_A"
    assert all(n.split("_")[1].rstrip("0123456789") not in ("Palm", "Pine", "Acer") for n in names)


def test_tree_check_fix_swaps_in_place(tmp_path):
    import json
    import importlib.util
    from pathlib import Path
    spec = importlib.util.spec_from_file_location("tree_check", Path(__file__).resolve().parents[1] / "tools" /
                                                  "tree_check.py")
    tc = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(tc)
    L = "/Game/Carla/Static/Vegetation/00_LegacyAssets/Trees/"
    sc = {"version": 1, "catalog": "1.0", "meshes": [L + "SM_Pine01_M_E.SM_Pine01_M_E",
                                                     L + "SM_PalmTree01_B.SM_PalmTree01_B", L + "SM_Oak01_L_A.SM_Oak01_L_A"],
          "items": [[0, 10.0, 20.0, 17.0, 90, 1.0, "tree"], [1, 30.0, 20.0, 17.2, 45, 0.8, "tree"],
                    [2, 50.0, 20.0, 17.1, 0, 1.0, "tree"]]}
    m = tmp_path / "ehv"
    (m / "real").mkdir(parents=True)
    (m / "scenery.json").write_text(json.dumps(sc))
    (m / "meta.json").write_text(json.dumps({"bbox": [51.43, 5.47, 51.45, 5.49]}))
    (m / "real" / "climate.json").write_text(json.dumps({"lat": 51.44, "lon": 5.48, "coldest_month_c": 3.4}))
    assert not tc.check(m, fetch=False)["ok"]
    assert tc.fix(m, EHV) == 2
    r = tc.check(m, fetch=False)
    assert r["ok"] and r["counts"]["palms"] == 0 and r["counts"]["stone_pines"] == 0
    new = json.loads((m / "scenery.json").read_text())
    assert [it[1:5] for it in new["items"]] == [it[1:5] for it in sc["items"]]      # spots, heights, turns kept
    assert new["items"][2][0] == 2 and (m / "scenery.json.before-treeclimate").exists()


def test_amsterdam_register_heights_and_area():
    from coupledcarla import realworld as rw
    assert rw._ams_height("e. 15 tot 18 m.") == 16.5 and rw._ams_height("a. tot 6 m.") == 4.5
    assert rw._ams_height(None) is None
    names = [m[0] for m in rw.MUNICIPAL]
    assert "amsterdam" in names and rw._in_box((52.370, 4.890, 52.376, 4.898), *rw.MUNICIPAL[names.index("amsterdam")][1])
    assert "amsterdam" in rw.SOURCES


def test_a_cache_without_a_new_register_is_fetched_again(tmp_path, monkeypatch):
    import json
    from coupledcarla import realworld as rw
    p = tmp_path / "municipal.json"
    p.write_text(json.dumps({"elements": [], "sources": [], "version": 3}))     # Amsterdam built before its register
    calls = []
    monkeypatch.setattr(rw, "MUNICIPAL", [("amsterdam", (52.27, 4.72, 52.43, 5.08),
                                           lambda b: calls.append(b) or [], "test")])
    rw.municipal_scenery((52.370, 4.890, 52.376, 4.898), p)
    assert calls                                                       # asked again
    calls.clear()
    rw.municipal_scenery((51.43, 5.47, 51.45, 5.49), tmp_path / "other.json")
    assert not calls                                                   # Eindhoven's box: not Amsterdam's register
