"""Municipal tree registers (treeregisters.py): one table, records in OSM's tree tags, sizes from what a register
measures or the genus's form, and the scenery's rules for register trees (no CARLA, no network)."""
import math
import types

import pytest

from coupledcarla import realworld as rw
from coupledcarla import sceneryfeatures as sf
from coupledcarla import treeregisters as T


def test_every_register_has_a_box_protocol_licence_and_a_municipal_row():
    names = [r["name"] for r in T.REGISTERS]
    assert len(set(names)) == len(names)
    for r in T.REGISTERS:
        s, w, n, e = r["area"]
        assert s < n and w < e and r["protocol"] in T.PROTOCOLS and r["licence"] and r["what"] and r["source"]
        assert r["name"] in rw.SOURCES and rw.SOURCES[r["name"]][1]          # licence recorded per source
    assert [m[0] for m in rw.MUNICIPAL] == ["eindhoven", "nyc_trees", "amsterdam"]     # the default: unchanged
    assert [r["name"] for r in T.covering((35.656, 139.696, 35.663, 139.705))] == ["tokyo"]
    assert [r["name"] for r in T.covering((60.166, 24.945, 60.173, 24.958))] == ["helsinki"]
    assert T.covering((40.96, -5.67, 40.97, -5.66)) == []                   # Salamanca: none published


def test_class_values_and_japanese_names():
    assert T.class_value("12-15") == 13.5 and T.class_value("e. 15 tot 18 m.") == 16.5
    assert T.class_value("a. tot 6 m.") == 4.5 and T.class_value("10 - 20 cm") == 15.0
    assert T.class_value(">24", T.HEIGHT_CLASSES) == 26.0 and T.class_value("yli 70 cm") == 72.0
    assert T.class_value(None) is None and T.class_value("onbekend") is None
    assert rw._ams_height("e. 15 tot 18 m.") == 16.5
    assert T.ja_genus("イチョウ") == "Ginkgo" and T.ja_genus("シダレザクラ") == "Prunus"
    assert T.ja_genus("常緑ヤマボウシ") == "Cornus" and T.ja_genus("イロハモミジ") == "Acer"
    assert T.ja_genus("ナゾノキ") == ""


def test_records_in_osm_tree_tags():
    ehv = T.record(T.by_name("eindhoven"), {"boomsoort": "Quercus robur", "hoogte": "18-24", "plantjaar": "1970"},
                   51.44, 5.47)
    assert ehv["tags"] == {"natural": "tree", "genus": "Quercus", "species": "Quercus robur", "height": "21.0",
                           "start_date": "1970", "source": "eindhoven-bomen"} and ehv["_src"] == "eindhoven"
    nyc = T.record(T.by_name("nyc_forestry"), {"genusspecies": "Acer nigrum - black maple", "dbh": "22"}, 40.7, -73.8)
    assert nyc["tags"]["species"] == "Acer nigrum" and nyc["tags"]["genus"] == "Acer"
    assert float(nyc["tags"]["circumference"]) == pytest.approx(22 * 2.54 * math.pi / 100, abs=0.01)
    hel = T.record(T.by_name("helsinki"), {"suku": "Tilia", "laji": "x europaea", "kokoluokka": "50 - 70 cm"}, 60.17,
                   24.95)
    assert hel["tags"]["species"] == "Tilia x europaea" and float(hel["tags"]["circumference"]) == pytest.approx(
        0.6 * math.pi, abs=0.01)
    lyon = T.record(T.by_name("lyon"), {"genre": "Platanus", "espece": "x hispanica", "hauteurtotale_m": 24,
                                        "diametrecouronne_m": 14, "circonference_cm": 250}, 45.75, 4.83)
    assert lyon["tags"]["height"] == "24.0" and lyon["tags"]["diameter_crown"] == "14.0"
    tok = T.record(T.by_name("tokyo"), {"樹種": "ケヤキ", "樹高(m)": "12", "枝張(m)": "7", "幹周(cm）": "120"}, 35.66,
                   139.70)
    assert tok["tags"]["genus"] == "Zelkova" and tok["tags"]["taxon:ja"] == "ケヤキ" and tok["tags"]["height"] == "12.0"
    ams = T.by_name("amsterdam")
    assert T.record(ams, {"typeSoortnaam": "Heesters", "soortnaam": "Rosa"}, 52.37, 4.89) is None   # shrubs
    assert T.record(ams, {"soortnaam": "Ulmus", "boomhoogteklasseActueel": "c. 9 tot 12 m."}, 52.37, 4.89)[
        "tags"]["height"] == "10.5"
    assert T.record(T.by_name("eindhoven"), {"boomsoort": None}, None, 5.4) is None       # no position


def test_size_measured_else_from_the_genus():
    assert T.size({"height": "24", "diameter_crown": "14"}) == (24.0, 14.0, "")
    h, c, how = T.size({"genus": "Tilia", "height": "10"})
    assert h == 10.0 and c == pytest.approx(7.0) and how == "crown from height"
    h, c, how = T.size({"genus": "Platanus", "circumference": f"{40 * math.pi / 100:.4f}"})    # dbh 40 cm
    assert h == pytest.approx(1.97 * 40 ** 0.57, rel=0.01) and "height from trunk" in how
    h, _c, how = T.size({"start_date": "1900"})
    assert h == T.AGE_HEIGHT[-1][1] and how.startswith("height from age")
    assert T.size({}) == (None, None, "")
    assert T.height_from_age(0) == 5.0 and T.height_from_age(10) == 6.5 and T.height_from_age(-3) is None


def _resp(payload, content=None):
    return types.SimpleNamespace(json=lambda: payload, content=content, raise_for_status=lambda: None)


def test_fetch_protocols_page_and_filter(monkeypatch):
    calls = []

    def get(url, params=None, headers=None, timeout=None):
        calls.append((url, dict(params or {})))
        if "kartta.hel.fi" in url:      # two pages of a WFS
            start = params["startIndex"]
            feats = [{"geometry": {"type": "Point", "coordinates": [24.95, 60.17, 0]},
                      "properties": {"suku": "Acer", "laji": "platanoides"}}] * (2 if start == 0 else 1)
            return _resp({"features": feats})
        if "cityofnewyork" in url:
            return _resp([{"genusspecies": "Ginkgo biloba - ginkgo", "dbh": "10",
                           "location": {"type": "Point", "coordinates": [-73.98, 40.755]}}])
        if "tokyo" in url:
            text = ("樹種,区分,樹高(m),枝張(m),幹周(cm）,経度,緯度\nケヤキ,高木,12,7,120,139.700,35.660\n"
                    "イチョウ,高木,9,4,80,139.800,35.700\n")
            return _resp(None, text.encode("cp932"))
        raise AssertionError(url)
    monkeypatch.setattr(T.requests, "get", get)
    hel = T._wfs(T.by_name("helsinki"), (60.16, 24.94, 60.18, 24.96), page=2)
    assert len(hel) == 3 and [c[1]["startIndex"] for c in calls] == [0, 2]
    assert calls[0][1]["bbox"].endswith("urn:ogc:def:crs:EPSG::4326")
    nyc = T.fetch(T.by_name("nyc_forestry"), (40.75, -73.99, 40.76, -73.97))
    assert len(nyc) == 1 and nyc[0]["tags"]["genus"] == "Ginkgo" and nyc[0]["id"] < -9_000_000
    assert "within_box(location,40.76,-73.99,40.75,-73.97)" in calls[-1][1]["$where"] and "Full" in calls[-1][1]["$where"]
    tok = T.fetch(T.by_name("tokyo"), (35.655, 139.695, 35.664, 139.706))
    assert len(tok) == 1 and tok[0]["tags"]["genus"] == "Zelkova" and tok[0]["tags"]["diameter_crown"] == "7.0"


def test_register_cache_fetches_the_covering_registers_once(tmp_path, monkeypatch):
    path = tmp_path / "real" / "tree_registers.json"
    got = []

    def fake(reg, bbox):
        got.append(reg["name"])
        return [{"type": "node", "id": -9_000_000, "lat": 45.75, "lon": 4.83, "tags": {"natural": "tree"}}]
    monkeypatch.setattr(T, "fetch", fake)
    data = T.cached((45.75, 4.82, 45.76, 4.84), path, log=lambda *a: None)
    assert got == ["lyon"] and data["sources"] == ["lyon"] and data["elements"][0]["_src"] == "lyon"
    assert T.cached((45.75, 4.82, 45.76, 4.84), path) == data and got == ["lyon"]        # from the cache

    def down(reg, bbox):
        raise OSError("down")
    monkeypatch.setattr(T, "fetch", down)
    other = tmp_path / "other.json"
    assert T.cached((45.75, 4.82, 45.76, 4.84), other, log=lambda *a: None)["elements"] == []
    assert not other.exists()                           # a register that was down is asked again next time


def test_trees_feature_is_opt_in():
    f = sf.FEATURES["trees"]
    assert not f["applies"]({}, {}, None) and not f["applies"]({}, {"tree_registers": False}, None)
    assert f["applies"]({}, {"tree_registers": True}, None) and "real/tree_registers.json" in f["needs"]


# --- the scenery's rules -------------------------------------------------------------------------------------------

def test_register_trees_same_near_and_plants():
    pytest.importorskip("shapely")
    from shapely.geometry import box
    from coupledcarla import scenery
    rt = scenery.RegisterTrees([((0.0, 0.0), "Tilia"), ((20.0, 0.0), ""), ((100.0, 100.0), "Acer")])
    assert rt.same((2.0, 0.0), "Quercus")             # within 3 m: the same tree whatever the genus
    assert rt.same((4.0, 0.0), None) and rt.same((4.0, 0.0), "Tilia cordata")
    assert not rt.same((4.0, 0.0), "Quercus")          # 4 m and another genus: another tree
    assert rt.same((24.0, 0.0), "Quercus")             # the register gives no genus
    assert not rt.same((10.0, 0.0), None) and rt.near(103.0, 100.0, 5.0) and not rt.near(50.0, 50.0, 5.0)
    park = box(-10, -10, 30, 10)                       # 800 m2: a park's fill at 16 m would plant ~3
    assert rt.inside(park) == 2 and rt.plants(park, 16.0) and not rt.plants(park, 7.0)


def test_tree_mesh_by_height_and_crown(monkeypatch):
    from coupledcarla import scenery, treeclimate
    cat = scenery.Catalog("1.0")
    scenery._CLIMATE[0] = treeclimate.Climate(4.0, 51.4, "test")
    try:
        assert scenery._tree(cat, "ash", 18.0, 1, crown=6.0) == scenery._tree(cat, "ash", 18.0, 1)   # off by default
        m0, s0 = scenery._tree(cat, "ash", 18.0, 1)
        monkeypatch.setattr(scenery, "CROWN_WEIGHT", 0.6)
        m1, s1 = scenery._tree(cat, "ash", 18.0, 1, crown=6.0)        # a slim ash: 18 m tall, 6 m wide
        for m, s in ((m0, s0), (m1, s1)):
            assert s * cat.size(m)[2] == pytest.approx(18.0, rel=0.02)      # the register's height kept
        L, W, H = cat.size(m1)
        assert (L + W) / 2 / H < 0.6 and (L + W) / 2 * s1 < 9.0
        assert scenery._tree(cat, "ash", None, 1, crown=6.0) == scenery._tree(cat, "ash", None, 1)  # no height
    finally:
        scenery._CLIMATE[0] = None


def _tree_scenery(items, prov, leaf=None):
    L = "/Game/Carla/Static/Vegetation/00_LegacyAssets/Trees/"
    return {"version": 1, "catalog": "1.0", "meshes": [L + "SM_Oak01_L_A.SM_Oak01_L_A", L + "SM_Bush.SM_Bush",
                                                       "/Game/Carla/Static/Static/SM_Bench.SM_Bench",
                                                       L + "SM_Oak01_L_F.SM_Oak01_L_F"],
            "items": items, "prov": prov, "leaf": leaf or [], "counts": {"tree": 2, "tree_osm": 2}}


def test_trees_layer_replaces_every_tree_and_fill_bush_and_carries_leaf_rows():
    old = _tree_scenery([[0, 0.0, 0.0, 10.0, 0, 1.0, "tree"], [2, 5.0, 0.0, 10.3, 0, 1.0, "furniture"],
                         [1, 9.0, 0.0, 10.0, 0, 1.0, "bush"], [0, 30.0, 0.0, 10.0, 0, 1.0, "tree"]],
                        {"keys": [["register", "municipal"], ["register", "osm"], ["generated", "fill_park"],
                                  ["inferred", "canopy_map"]], "items": [0, 1, 2, 3]},
                        leaf=[[0, -1, 0.0, 0, 0, 0, 3, 1.0, 0, 0, 0]])
    new = _tree_scenery([[0, 1.0, 0.0, 9.7, 0, 0.9, "tree"], [2, 5.0, 0.0, 10.0, 0, 1.0, "furniture"],
                         [0, 30.0, 0.0, 9.7, 0, 1.1, "tree"]],
                        {"keys": [["register", "eindhoven"], ["register", "osm"], ["inferred", "canopy_map"]],
                         "items": [0, 1, 2]}, leaf=[[2, -1, 0.0, 0, 0, 0, 3, 1.0, 0, 0, 0]])
    new["counts"] = {"tree": 2, "tree_osm_in_register": 1}
    r = sf.merge_layer(old, new, "trees")
    assert r["removed"] == 3 and r["added"] == 2
    kinds = [(it[6], tuple(old["prov"]["keys"][k])) for it, k in zip(old["items"], old["prov"]["items"])]
    assert kinds == [("furniture", ("register", "osm")), ("tree", ("register", "eindhoven")),
                     ("tree", ("inferred", "canopy_map"))]
    assert old["items"][1][3] == pytest.approx(10.0)          # the bench's +0.3 m snap carried to the new trees
    assert old["leaf"] == [[2, -1, 0.0, 0, 0, 0, old["meshes"].index(new["meshes"][3]), 1.0, 0, 0, 0]]
    assert old["counts"]["tree_osm_in_register"] == 1 and "tree_osm" not in old["counts"]
