"""scenery.json must have the code's scenery features (sceneryfeatures.py): the build's stamp, what an older file
holds, and bringing one up to date before a trial by merging a rebuilt layer (no CARLA, no network)."""
import json

import pytest

from coupledcarla import sceneryfeatures as sf

ST = "/Game/CoupledCarla/Street/"
TREE = "/Game/Carla/Static/Vegetation/00_LegacyAssets/Trees/SM_Oak01_L_A.SM_Oak01_L_A"
SHOPSIGN = ST + "NL/Static/SM_CC_NL_ShopSign_cafe.SM_CC_NL_ShopSign_cafe"
FASCIA = ST + "NL/Static/SM_CC_NL_Fascia_cafe_1.SM_CC_NL_Fascia_cafe_1"
ABOARD = ST + "NL/Static/SM_CC_NL_ABoard_1.SM_CC_NL_ABoard_1"
TWIN = {"map": {"name": "ehv", "carla_level": "EhvCentre", "bbox": [51.43, 5.47, 51.45, 5.49]}}


def _old():
    """A twin's scenery.json of 24 Nov: snapped (trees 1.0 m above where the build put them), the older generic shop
    sign, a regional lamp's night stand-in pointing at the item after it, no stamp, no signage."""
    return {"version": 1, "catalog": "1.0", "cell_m": 100.0, "meshes": [TREE, SHOPSIGN],
            "items": [[0, 10.0, 10.0, 18.0, 0.0, 1.0, "tree"], [1, 12.0, 10.0, 20.2, 90.0, 1.0, "facade"],
                      [0, 40.0, 10.0, 18.5, 0.0, 1.0, "tree"]],
            "prov": {"keys": [["register", "osm"], ["inferred", "shop_signs"]], "items": [0, 1, 0]},
            "counts": {"tree": 2, "facade": 1, "shop_signs": 1}, "lamp_night": [[2, 0, 0.0, 0.0, 0.0, 0.0]],
            "snapped": {"level": "EhvCentre", "items": 2}, "tree_climate": {"coldest_month_c": 4.1, "palm_like": "none",
                                                                                     "sparse_plane": "none"}}


def _new():
    """The same map rebuilt with today's code: the trees at the terrain model's heights, a fascia and an A-board."""
    return {"version": 1, "catalog": "1.0", "cell_m": 100.0, "meshes": [TREE, FASCIA, ABOARD],
            "items": [[0, 10.0, 10.0, 17.0, 0.0, 1.0, "tree"], [0, 40.0, 10.0, 17.5, 0.0, 1.0, "tree"],
                      [1, 12.0, 10.0, 19.9, 90.0, 1.0, "facade"], [2, 13.0, 11.0, 17.0, 0.0, 1.0, "furniture"]],
            "prov": {"keys": [["register", "osm"], ["inferred", "signage"]], "items": [0, 0, 1, 1]},
            "counts": {"tree": 2, "facade": 1, "furniture": 1, "signage_fascia": 1, "signage_aboard": 1},
            "fallbacks": {ABOARD: "/Game/Carla/Static/Static/SM_Board.SM_Board"},
            "features": sf.stamp(), "place": {"iso3": "NLD"}}


def test_stamp_and_what_an_unstamped_file_has():
    assert sf.have({"features": {"signage": 1}}) == {"signage": 1}
    old = _old()
    assert sf.have(old) == {"signage": 0, "parked_bikes": 0, "trees": 0, "tree_climate": 3, "furniture_off_lanes": 2,
                            "on_map": 0, "shark_teeth": 2, "bike_stands": 1,     # no markings or BGT stands
                            "signs_at_kerb": 1, "road_markings": 0,              # no road signs to move
                            "red_cycle_shape": 2,                                # no red strips
                            "grass_blades": 1,                                   # no ground squares
                            "ground_under_ways": 1,                              # nor any to lower
                            "shelters_along_kerb": 1,                            # nor a bus shelter
                            "neutral_names": 1,                                  # no renamed asset
                            "wear_by_surface": 1,                                # no asphalt overlays
                            "poles_off_cycle_paths": 0,                          # two trees, never checked
                            "stall_lines": 0}                                    # added where twin_parking.json is
    assert sf.have(dict(old, tree_climate={"coldest_month_c": 4.1}))["tree_climate"] == 1   # before 29 Nov
    assert sf.have(dict(old, tree_climate={"coldest_month_c": 4.1, "palm_like": "none"}))["tree_climate"] == 2
    assert sf.have(_new())["signage"] == 1
    assert sf.have({"items": [], "counts": {"signage_fascia": 3}})["signage"] == 1     # built after d24c15d
    assert sf.have({"items": []})["tree_climate"] == 3                                 # no trees to get wrong
    assert sf.have({"items": [[0, 0, 0, 0, 0, 1, "tree"]]})["tree_climate"] == 0
    assert set(sf.stamp()) == set(sf.FEATURES) and all(v >= 1 for v in sf.stamp().values())
    for k, f in sf.FEATURES.items():        # every entry says what it is and how to tell / fix it
        assert f["kind"] in ("layer", "in_place") and f["what"] and f["since"] and callable(f["applies"])
        assert f["kind"] != "layer" or f["sources"] or callable(f.get("select"))


def test_status_only_where_the_feature_applies(tmp_path):
    old = dict(_old(), place={"iso3": "NLD"})
    assert [k for k, _h, _w in sf.status(old, TWIN["map"], tmp_path)] == ["signage", "parked_bikes", "poles_off_cycle_paths"]
    opted = dict(TWIN["map"], scenery={"tree_registers": True})       # the register re-plant is opt-in
    assert [k for k, _h, _w in sf.status(old, opted, tmp_path)] == ["signage", "parked_bikes", "trees",
                                                                      "poles_off_cycle_paths"]
    assert [k for k, _h, _w in sf.status(dict(old, items=old["items"] + [[1, 0, 0, 0, 0, 1, "sign"]]),
                                         TWIN["map"], tmp_path)] == ["signage", "parked_bikes", "signs_at_kerb",
                                                                      "poles_off_cycle_paths"]
    osm_map = {"name": "lyon", "bbox": [45.7, 4.8, 45.8, 4.9]}        # generated map: signage is for twins
    assert sf.status(old, osm_map, tmp_path) == [("parked_bikes", 0, sf.FEATURES["parked_bikes"]["version"]),
                                                   ("poles_off_cycle_paths", 0, 2)]     # parked bikes everywhere (thinned)
    off = dict(TWIN["map"], scenery={"signage": False, "screens": False, "parked_bikes": False})
    assert sf.status(old, off, tmp_path) == [("poles_off_cycle_paths", 0, 2)]
    assert sf.status(dict(old, features=sf.stamp()), TWIN["map"], tmp_path) == []
    older = dict(old, features={"signage": 0, "parked_bikes": sf.FEATURES["parked_bikes"]["version"], "tree_climate": 3,
                                "furniture_off_lanes": 2, "shark_teeth": 2, "bike_stands": 1, "neutral_names": 1,
                                "wear_by_surface": 1, "poles_off_cycle_paths": 2, "shelters_along_kerb": 1})
    assert sf.status(older, TWIN["map"], tmp_path) == [("signage", 0, 1), ("signs_at_kerb", 0, 1)]
    assert sf.status(dict(older, features=dict(older["features"], signs_at_kerb=1)), TWIN["map"], tmp_path) == \
        [("signage", 0, 1)]
    msg = sf.describe(sf.status(old, TWIN["map"], tmp_path), old)
    assert "lacks signage" in msg and "2026-11-28" in msg


def test_merge_layer_keeps_the_old_file_and_carries_the_snap():
    old, new = _old(), _new()
    r = sf.merge_layer(old, new, "signage")
    assert r["added"] == 2 and r["removed"] == 1
    names = [old["meshes"][it[0]].rsplit(".", 1)[-1] for it in old["items"]]
    assert names == ["SM_Oak01_L_A", "SM_Oak01_L_A", "SM_CC_NL_Fascia_cafe_1", "SM_CC_NL_ABoard_1"]
    assert [it[3] for it in old["items"][:2]] == [18.0, 18.5]                 # the old snapped trees as they were
    assert old["items"][2][3] == pytest.approx(20.9) and old["items"][3][3] == pytest.approx(18.0)   # +1.0 m
    assert old["lamp_night"] == [[1, 0, 0.0, 0.0, 0.0, 0.0]]                   # renumbered past the removed sign
    assert len(old["prov"]["items"]) == len(old["items"])
    assert [tuple(old["prov"]["keys"][k]) for k in old["prov"]["items"]][2:] == [("inferred", "signage")] * 2
    c = old["counts"]
    assert "shop_signs" not in c and c["signage_fascia"] == 1 and c["facade"] == 1 and c["furniture"] == 1
    assert old["fallbacks"] == {ABOARD: "/Game/Carla/Static/Static/SM_Board.SM_Board"}
    assert sf.have(old)["signage"] == 1


def test_a_rows_items_share_their_height_offset():
    """A rack of bikes stays level: per-item offsets jumped 0.5 m between neighbours where the compared items stood
    on two levels (TU/e rebuild, 2026-12-07)."""
    row = [(0.5 * k, 0.0, 0.5 if k % 3 == 0 else 0.0, False) for k in range(10)]       # one row, 4.5 m long
    far = [(100.0, 0.0, 0.3, False)]                                                   # alone: its own
    flat = [(0.25, 0.0, 0.9, True)]                                                    # a flat thing beside the row
    long_row = [(0.0, 50.0 + k, float(k), False) for k in range(40)]                  # 39 m: longer than LOCAL
    ds = sf.row_offsets(row + far + flat + long_row)
    assert len(set(ds[:10])) == 1 and ds[0] == pytest.approx(0.0)                     # the row's median
    assert ds[10] == pytest.approx(0.3) and ds[11] == pytest.approx(0.9)
    assert ds[12:] == [float(k) for k in range(40)]
    assert sf.row_offsets([]) == []


def test_offsets_local_then_area_then_all():
    o = sf.Offsets([(0.0, 0.0, 1.0, False), (10.0, 0.0, 3.0, False), (500.0, 500.0, -2.0, False),
                    (0.0, 0.0, 0.2, True)])
    assert o.at(5.0, 0.0) == pytest.approx(2.0)               # both neighbours within 30 m
    assert o.at(80.0, 80.0) == pytest.approx(2.0)             # same 100 m square
    assert o.at(5000.0, 5000.0) == pytest.approx(1.0)         # nothing near: the median of all
    assert o.at(1.0, 1.0, flat=True) == pytest.approx(0.2)    # flat things have their own
    assert sf.Offsets([]).at(0, 0) == 0.0


def _but_on_map(features):
    """The features but on_map (no geo.net.xml in these maps), trees (opt-in: map.scenery.tree_registers),
    road_markings (no map.net.xml in these maps), red_cycle_shape (generated maps only, these are twins) and
    stall_lines (no twin_parking.json in these maps)."""
    return {k: v for k, v in features.items()
            if k not in ("on_map", "trees", "road_markings", "red_cycle_shape", "stall_lines")}


def _map(tmp_path, data=None, cached=True):
    m = tmp_path / "ehv"
    (m / "real").mkdir(parents=True)
    (m / "scenery.json").write_text(json.dumps(data or _old()))
    (m / "meta.json").write_text(json.dumps({"bbox": TWIN["map"]["bbox"], "carla_level": "EhvCentre"}))
    (m / "real" / "climate.json").write_text(json.dumps({"lat": 51.44, "lon": 5.48, "coldest_month_c": 4.1}))
    (m / "real" / "crowdpeds_country.json").write_text(json.dumps({"iso2": "NL"}))
    if cached:
        (m / "real" / "osm_streetlife.json").write_text(json.dumps({"elements": []}))
        (m / "real" / "osm_scenery.json").write_text(json.dumps({"elements": []}))
        (m / "real" / "landuse.json").write_text(json.dumps({"version": 3, "bike_parking": [], "polygons": []}))
    return m


def test_ensure_modes(tmp_path):
    m = _map(tmp_path)
    msgs, calls = [], []

    def rebuild(cfg, mdir):
        calls.append(mdir)
        return _new()
    before = (m / "scenery.json").read_text()
    assert sf.ensure({"map": dict(TWIN["map"], stale_scenery="warn")}, m, 1, msgs.append, rebuild) == "stale"
    assert not calls and (m / "scenery.json").read_text() == before and "WARNING" in msgs[0]
    with pytest.raises(SystemExit, match="mapbuild experiments/x.yaml --scenery"):
        sf.ensure({"map": dict(TWIN["map"], stale_scenery="stop"), "_path": "experiments/x.yaml"}, m, 1,
                  msgs.append, rebuild)
    assert sf.ensure(TWIN, m, 1, msgs.append, rebuild) == "updated" and calls == [m]
    got = json.loads((m / "scenery.json").read_text())
    assert _but_on_map(got["features"]) == _but_on_map(sf.stamp())     # no geo.net.xml here: on_map does not apply
    assert got["place"] == {"iso3": "NLD"} and len(got["items"]) == 4
    backups = sorted(m.glob("scenery.json.before-*"))
    assert got["snapped"]["layers_added"] and len(backups) == 1 and "signage" in backups[0].name
    assert backups[0].read_text() == before
    assert any("2 items added" in s for s in msgs)
    assert sf.ensure(TWIN, m, 1, msgs.append, rebuild) == "ok" and len(calls) == 1      # stamped: no second time


def test_ensure_without_cached_data_warns_and_keeps_the_file(tmp_path):
    m = _map(tmp_path, dict(_old(), items=[[1, 12.0, 10.0, 20.2, 90.0, 1.0, "facade"]], prov=None, lamp_night=[]),
             cached=False)       # (no trees: nothing to fix in place)
    msgs = []
    before = (m / "scenery.json").read_text()
    assert sf.ensure(TWIN, m, 1, msgs.append, lambda c, d: pytest.fail("no rebuild without cached data")) == "stale"
    assert (m / "scenery.json").read_text() == before
    assert any("not cached" in s and "osm_streetlife.json" in s for s in msgs)


def test_ensure_fixes_the_tree_climate_in_place(tmp_path):
    L = "/Game/Carla/Static/Vegetation/00_LegacyAssets/Trees/"
    data = {"version": 1, "catalog": "1.0", "meshes": [L + "SM_Pine01_M_E.SM_Pine01_M_E", TREE,
                                                     L + "SM_Beech01_A.SM_Beech01_A"],
            "items": [[0, 10.0, 20.0, 17.0, 90, 1.0, "tree"], [1, 50.0, 20.0, 17.1, 0, 1.0, "tree"],
                      [2, 70.0, 20.0, 17.2, 0, 1.0, "tree"]],
            "counts": {"signage_fascia": 1}}
    m = _map(tmp_path, data)
    msgs = []
    no_bikes = {**TWIN, "map": dict(TWIN["map"], scenery=dict(TWIN["map"].get("scenery") or {}, parked_bikes=False))}
    assert sf.ensure(no_bikes, m, 1, msgs.append, lambda c, d: pytest.fail("no layer to rebuild")) == "updated"
    got = json.loads((m / "scenery.json").read_text())
    assert "SM_Pine01_" not in got["meshes"][got["items"][0][0]] and got["items"][0][1:5] == [10.0, 20.0, 17.0, 90]
    assert "SM_Beech01_A" not in got["meshes"][got["items"][2][0]]          # reads as a palm from a drone
    assert got["tree_climate"]["coldest_month_c"] == 4.1 and got["features"]["tree_climate"] == 3
    assert got["tree_climate"]["palm_like"] == "none" and any("2 trees swapped" in s for s in msgs)


GLASS = "/Game/Carla/Static/Dynamic/00_LegacyAssets/Trash/SM_RecycleGlass.SM_RecycleGlass"
SHELTER = "/Game/Carla/Static/Static/Materials/BusStop/SM_BusStop.SM_BusStop"


def _lanes():
    """A 3.4 m driving lane along y = 0 at height 0, and Route 3's viaduct lane along y = 20, 9 m up."""
    from coupledcarla.placement import LanePoints
    return LanePoints([(x, 0.0, 1.7, 0.0) for x in range(-40, 41, 2)]
                      + [(x, 20.0, 1.7, 9.0) for x in range(-40, 41, 2)])


def _furniture():
    """twin_salamanca 2026-12-05: a glass container (1.0 x 1.8 m) whose point spot was 0.4 m off the lane, its
    footprint 0.5 m into it (a turning BMW drove up it); one at the kerb, overhanging 0.1 m; a bus shelter over the
    lane; a container on the pavement under the viaduct; and a tree whose canopy reaches over the road."""
    return {"version": 1, "catalog": "1.0", "meshes": [GLASS, SHELTER, TREE],
            "items": [[0, 0.0, 2.1, 0.03, 0.0, 1.0, "furniture"], [0, 10.0, 2.5, 0.03, 0.0, 1.0, "furniture"],
                      [1, -20.0, 0.5, 0.0, 0.0, 1.0, "furniture"], [0, 5.0, 20.0, 0.03, 0.0, 1.0, "furniture"],
                      [2, 30.0, 4.0, 0.1, 0.0, 1.0, "tree"]],
            "prov": {"keys": [["register", "osm"]], "items": [0, 0, 0, 0, 0]},
            "lamp_night": [[4, 0, 0.0, 0.0, 0.0, 0.0]],
            "counts": {"furniture": 4, "tree": 1}}


def test_furniture_reaching_into_a_driving_lane_is_taken_out():
    pytest.importorskip("shapely")
    from coupledcarla import scenery
    cat, data = scenery.Catalog("1.0"), _furniture()
    assert [i for i, _d in sf.in_lanes(data, cat, _lanes())] == [0, 2]
    assert dict(sf.in_lanes(data, cat, _lanes()))[0] == pytest.approx(0.49, abs=0.01)
    assert sf.have(data)["furniture_off_lanes"] == 0 and sf.have({"items": []})["furniture_off_lanes"] == 2
    n, names = sf.clear_lanes(data, cat, _lanes())
    assert n == 2 and names == {"SM_RecycleGlass": 1, "SM_BusStop": 1}
    assert [it[1:3] for it in data["items"]] == [[10.0, 2.5], [5.0, 20.0], [30.0, 4.0]]
    assert data["lamp_night"] == [[2, 0, 0.0, 0.0, 0.0, 0.0]] and len(data["prov"]["items"]) == 3
    assert data["counts"]["furniture"] == 2 and data["counts"]["furniture_in_lane"] == 2


def test_ensure_takes_furniture_off_the_lanes_of_an_older_file(tmp_path, monkeypatch):
    pytest.importorskip("shapely")
    data = dict(_furniture(), features={"signage": 1, "parked_bikes": sf.FEATURES["parked_bikes"]["version"],
                                        "tree_climate": 3, "shark_teeth": 2, "bike_stands": 1,
                                        "signs_at_kerb": 1, "grass_blades": 1, "neutral_names": 1,
                                        "wear_by_surface": 1, "poles_off_cycle_paths": 2, "ground_under_ways": 1,
                                        "shelters_along_kerb": 1})
    m = _map(tmp_path, data)
    seen = []
    monkeypatch.setattr(sf, "drive_lanes", lambda mdir, name=None: seen.append(mdir) or _lanes())
    msgs = []
    assert sf.ensure(TWIN, m, 1, msgs.append, lambda c, d: pytest.fail("no layer to rebuild")) == "updated"
    got = json.loads((m / "scenery.json").read_text())
    assert seen == [m] and len(got["items"]) == 3 and _but_on_map(got["features"]) == _but_on_map(sf.stamp())
    assert any("2 items" in s and "SM_RecycleGlass 1" in s for s in msgs)
    assert (m / "scenery.json.before-furniture_off_lanes").exists()


def test_no_network_inside_only():
    requests = pytest.importorskip("requests")
    import urllib.request
    with sf.no_network():
        with pytest.raises(requests.ConnectionError, match="offline"):
            requests.get("http://127.0.0.1:9/never")
        with pytest.raises(OSError, match="offline"):
            urllib.request.urlopen("http://127.0.0.1:9/never")
    assert requests.Session.request.__name__ == "request"


def test_scenery_for_server_runs_the_check(tmp_path, monkeypatch):
    from coupledcarla import mapbuild
    m = _map(tmp_path)
    seen = []
    monkeypatch.setattr(sf, "ensure", lambda cfg, out, major, log: seen.append((out, major)) or "updated")
    assert mapbuild.scenery_for_server(TWIN, m, 1, lambda s: None) is True and seen == [(m, 1)]


def _offmap():
    """TU/e 2026-12-07: OSM's woods are fetched a little beyond the map's box and their fill trees stood on the bare
    plain past the twin's edge. A box of 100 x 100 m (to_carla below): a tree inside, one 1 m past the edge, one 0.5 m
    inside it (within the margin), a bench and a decal outside, a lamp inside whose night row points past the dropped
    items, and a quay wall outside (water and port things reach past the edge on purpose)."""
    return {"version": 1, "catalog": "1.0", "meshes": [TREE, GLASS],
            "items": [[0, 50.0, 50.0, 0.0, 0.0, 1.0, "tree"], [0, 101.0, 50.0, 0.0, 0.0, 1.0, "tree"],
                      [0, 99.5, 50.0, 0.0, 0.0, 1.0, "tree"], [1, -5.0, 10.0, 0.0, 0.0, 1.0, "furniture"],
                      [1, 50.0, -3.0, 0.0, 0.0, 1.0, "wear"], [1, 20.0, 20.0, 0.0, 0.0, 1.0, "lamp"],
                      [1, 130.0, 50.0, 0.0, 0.0, 1.0, "quay"]],
            "prov": {"keys": [["generated", "fill_forest"]], "items": [0, 0, 0, 0, 0, 0, 0]},
            "lamp_night": [[5, 0, 0.0, 0.0, 0.0, 0.0]],
            "counts": {"tree": 3, "furniture": 1, "lamp": 1}}


def _to_carla(lat, lon):
    return lon * 100.0, lat * 100.0


def test_street_items_off_the_map_are_taken_out():
    data = _offmap()
    assert sf.off_map(data, _to_carla, [0.0, 0.0, 1.0, 1.0]) == [1, 2, 3, 4]
    assert sf.have(data)["on_map"] == 0 and sf.have({"items": []})["on_map"] == sf.FEATURES["on_map"]["version"]
    n, kinds = sf.clear_off_map(data, _to_carla, [0.0, 0.0, 1.0, 1.0])
    assert n == 4 and kinds == {"tree": 2, "furniture": 1, "wear": 1}
    assert [it[6] for it in data["items"]] == ["tree", "lamp", "quay"]
    assert data["lamp_night"] == [[1, 0, 0.0, 0.0, 0.0, 0.0]] and len(data["prov"]["items"]) == 3
    assert data["counts"]["tree"] == 1 and data["counts"]["furniture"] == 0 and data["counts"]["off_map"] == 4


def test_shared_bikes_off_the_map_are_taken_out_too():
    """A GBFS dock just outside the box (gbfs.MARGIN_DEG) stood its bikes on the bare plain past the twin's edge."""
    data = {"items": [[0, 50.0, 50.0, 0.0, 0.0, 1.0, "shared"], [0, 50.0, -9.0, 0.0, 0.0, 1.0, "shared"]],
            "meshes": [TREE], "counts": {"shared": 2}}
    assert sf.off_map(data, _to_carla, [0.0, 0.0, 1.0, 1.0]) == [1]
    inside = sf.box_inside(_to_carla, [0.0, 0.0, 1.0, 1.0])
    assert inside(50.0, 50.0) and not inside(50.0, -9.0) and not inside(50.0, 0.5)


def test_ensure_takes_items_off_the_map_out_of_an_older_file(tmp_path, monkeypatch):
    stamp = {k: v for k, v in sf.stamp().items() if k != "on_map"}
    m = _map(tmp_path, dict(_offmap(), features=stamp))
    (m / "meta.json").write_text(json.dumps({"bbox": [0.0, 0.0, 1.0, 1.0], "carla_level": "EhvCentre"}))
    msgs = []
    assert sf.ensure(TWIN, m, 1, msgs.append) == "ok"          # no projection (geo.net.xml): not checked
    (m / "geo.net.xml").write_text("<net/>")

    monkeypatch.setattr(sf, "map_projection", lambda mdir: _to_carla if mdir == m else pytest.fail(str(mdir)))
    cfg = {"map": {"name": "ehv", "carla_level": "EhvCentre"}}  # a twin's experiment: the box from meta.json
    assert sf.ensure(cfg, m, 1, msgs.append, lambda c, d: pytest.fail("no layer to rebuild")) == "updated"
    got = json.loads((m / "scenery.json").read_text())
    assert len(got["items"]) == 3 and got["features"] == sf.stamp()
    assert any("4 outside its box" in s and "tree 2" in s for s in msgs)
    assert (m / "scenery.json.before-on_map").exists()


def test_signs_at_kerb_fixed_in_place(tmp_path, monkeypatch):
    """A file built before the kerb rule: its sign in the walkway moves to the kerb strip, the rest stays."""
    data = {"meshes": ["/Game/Carla/Static/Pole/SM_Pole01.SM_Pole01", "/Game/CoupledCarla/Signs/SM_CC_NL_E1.SM_CC_NL_E1"],
            "items": [[0, 10.0, 8.0, 0.0, 90.0, 1.0, "sign"], [1, 10.0, 7.95, 2.0, 90.0, 1.0, "sign"],
                      [0, 30.0, 4.2, 0.0, 90.0, 1.0, "sign"]],
            "features": {}, "place": {"iso3": "NLD"}}

    def nearest(x, y, z):      # one lane along x, its edge at y = 3.5
        return (x, 1.75, 0.0, 3.5)
    monkeypatch.setattr(sf, "kerb_lookups", lambda mdir, name: (nearest, lambda x, y, z: abs(y - 1.75) < 1.75))
    msg = sf.fix_in_place("signs_at_kerb", data, {"name": "t"}, tmp_path)
    assert "1 posts moved" in msg
    assert abs(data["items"][0][2] - 4.1) < 0.3 and abs(data["items"][1][2] - (data["items"][0][2] - 0.05)) < 1e-6
    assert data["items"][2][2] == 4.2
    assert "no road signs" in sf.fix_in_place("signs_at_kerb", {"items": []}, {"name": "t"}, tmp_path)


def test_red_strips_of_an_older_generated_map_are_rebuilt(tmp_path):
    # a Dutch generated map whose red strips were laid before they followed the path (unstamped: told by the mesh)
    red = ST + "NL/Static/SM_CC_NL_RedAsphalt.SM_CC_NL_RedAsphalt"
    old = {"version": 1, "catalog": "1.0", "meshes": [TREE, red], "place": {"iso3": "NLD"},
           "items": [[0, 10.0, 10.0, 0.0, 0.0, 1.0, "tree"], [1, 20.0, 5.0, 0.0, 30.0, 3.0, "surface"]]}
    gen = {"name": "eindhoven_centre", "bbox": [51.43, 5.47, 51.45, 5.49]}
    assert sf.have(old)["red_cycle_shape"] == 0
    assert ("red_cycle_shape", 0, 2) in sf.status(old, gen, tmp_path)
    assert "red_cycle_shape" not in [k for k, _h, _w in sf.status(old, TWIN["map"], tmp_path)]      # a twin: no
    off = dict(gen, scenery={"red_cycle": False})
    assert "red_cycle_shape" not in [k for k, _h, _w in sf.status(old, off, tmp_path)]
    new = {"version": 1, "catalog": "1.0", "meshes": [TREE, red],
           "items": [[0, 10.0, 10.0, 0.0, 0.0, 1.0, "tree"], [1, 20.0, 5.0, 4.176, 30.0, 1.5, "surface"],
                     [1, 20.0, 6.5, 4.174, 30.0, 1.5, "surface"]],
           "prov": {"keys": [["register", "osm"], ["register", "bgt_fietspad"]], "items": [0, 1, 1]}}
    got = sf.merge_layer(old, new, "red_cycle_shape")
    assert got["added"] == 2 and got["removed"] == 1
    assert sorted(it[5] for it in old["items"] if it is not None and it[6] == "surface") == [1.5, 1.5]
    # the strips' height to the millimetre: in whole centimetres the road came through them (Vestdijk, 2026-12-24)
    assert sorted(it[3] for it in old["items"] if it is not None and it[6] == "surface") == [4.174, 4.176]
    assert sum(1 for it in old["items"] if it is not None and it[6] == "tree") == 1


def test_grass_mats_fit_the_maps_own_ground():
    """fit_grass: a merged grass mat takes the height of the old file's grass piece under it (on its slope) and goes
    where that ground is paving or missing (eindhoven_centre 2026-12-13: mats 0.4 m under the lawn)."""
    import math
    from coupledcarla.scenery import Catalog, GRASS
    cat = Catalog("1.0")
    G = cat.by_name[GRASS][0]
    P = cat.by_name["SideWalkCube"][0]
    MAT = "/Game/CoupledCarla/Street/Any/Terrain/SM_CC_Any_GrassMat_T.SM_CC_Any_GrassMat_T"
    m = cat.by_name[GRASS][1]
    s = 0.25                     # a 20 m green square centred on (0, 0), top at 5.0, rising 0.05 per m along x
    tilt = (math.degrees(math.atan(0.05)), 0.0)
    x, y, z, _yaw = cat.place(GRASS, 0.0, 0.0, 5.0, 0.0, s, 0.0, *tilt, anchor="top")
    data = {"meshes": [G, P, MAT], "items": [
        [0, x, y, z, 0.0, s, "ground", list(tilt), [0.0, 0.0]],
        [1, 30.0, 0.0, 4.5, 0.0, 20.0, "ground"],               # a 20 m paving cube, top at 14.5
        [2, 4.0, 2.0, 4.6, 0.0, 1.0, "grass"],                  # on the grass, 0.6 m low
        [2, 30.0, 0.0, 4.6, 0.0, 1.0, "grass"],                 # on the paving
        [2, 80.0, 0.0, 4.6, 0.0, 1.0, "grass"]]}                # on nothing
    assert sf.fit_grass(data, cat) == (1, 1, 2)
    (it,) = [it for it in data["items"] if it[6] == "grass"]
    assert it[3] == pytest.approx(5.0 + 0.05 * 4.0 + sf.GRASS_LIFT_M, abs=0.02)
    assert m["ext"][0] * s == pytest.approx(10.0)


def test_trees_keep_off_the_canal_bank():
    """DelftCentre's Oude Delft (film80, 2026-12-23): a tree on the quay's edge hung its roots over the canal; a
    trunk within TREE_WATER_M of the water is no free spot for a tree (it moves inland or is left out)."""
    from shapely.geometry import Point, box
    from coupledcarla import scenery
    zone = scenery.bank_zone(box(0, 0, 10, 100))
    assert zone.contains(Point(5, 50)) and zone.contains(Point(10.8, 50))
    assert not zone.contains(Point(10 + scenery.TREE_WATER_M + 0.3, 50))
    assert scenery.bank_zone(None) is None


def test_a_real_tree_on_a_narrow_quay_stays():
    """Room inland: off the bank. None (a lane 1 m from the water): the mapped tree keeps its own spot."""
    from shapely.geometry import Point, box
    from coupledcarla import scenery
    water = box(0, 0, 10, 100)
    zone = scenery.bank_zone(water)

    def free(lane_from):
        return lambda x, y, bank: x < lane_from and not (zone if bank else water).contains(Point(x, y))
    x, y = scenery.tree_spot(10.4, 50.0, free(30.0))
    assert not zone.contains(Point(x, y)) and 0 < x - 10.4 <= max(scenery.TREE_NUDGE_STEPS)
    assert scenery.tree_spot(10.4, 50.0, free(11.0)) == (10.4, 50.0)
    assert scenery.tree_spot(5.0, 50.0, free(30.0)) is None


def test_a_carla_town_gets_no_layers_of_a_twin(tmp_path):
    """Town10 2026-12-25: every trial tried to add road markings, signs and bikes to a town's empty scenery.json, and
    warned that it could not."""
    from coupledcarla import sceneryfeatures as sf
    f = tmp_path / "scenery.json"
    f.write_text('{"version":1,"catalog":"1.0","meshes":[],"items":[],"town":"Town10HD_Opt","snapped":"opendrive"}')
    before, said = f.read_text(), []
    assert sf.ensure({"map": {}}, tmp_path, log=said.append) == "ok" and not said and f.read_text() == before
