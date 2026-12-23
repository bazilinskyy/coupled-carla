"""Render defects of the realism rounds (coupledcarla/renderdefects.py, geo.overhead_from, realism_check's label
check): realism round 75."""
import csv
import sys
import types
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))

from coupledcarla import geo  # noqa: E402
from coupledcarla import renderdefects as RD  # noqa: E402


def street(h=120, w=160, seed=0):
    """A lit street: sky on top, a textured grey road below; labels sky / building / road."""
    rng = np.random.default_rng(seed)
    rgb = np.zeros((h, w, 3), np.uint8)
    rgb[: h // 3] = (150, 180, 220)
    rgb[h // 3: h // 2] = (120, 110, 100)
    rgb[h // 2:] = rng.integers(70, 140, (h - h // 2, w, 1), dtype=np.uint8)
    sem = np.zeros((h, w), np.uint8)
    sem[: h // 3], sem[h // 3: h // 2], sem[h // 2:] = 11, 3, 1
    return rgb, sem


def test_a_normal_street_has_no_flags():
    rgb, sem = street()
    assert RD.flags_of(RD.image_stats(rgb, sem), {"wide_hfov": "94.2", "overhead_m": ""}) == []


def test_black_ground_under_a_lit_sky():
    rgb, sem = street()
    rgb[int(rgb.shape[0] * 0.55):] = 6          # Shibuya r73 map_1314103516759431: the lower half near-black
    st = RD.image_stats(rgb, sem)
    assert "dark_ground" in RD.flags_of(st)
    night = (rgb // 6).astype(np.uint8)          # the whole frame dark (night): no flag
    assert "dark_ground" not in RD.flags_of(RD.image_stats(night, sem))


def test_flat_inside_and_grey_labels():
    rgb, sem = street()
    flat = np.full_like(rgb, 40)
    assert "flat" in RD.flags_of(RD.image_stats(flat, sem))
    inside = np.full(sem.shape, 14, np.uint8)        # a car's labels fill the frame
    assert "inside" in RD.flags_of(RD.image_stats(rgb, inside))
    road = np.full(sem.shape, 1, np.uint8)           # looking down at a road is no defect
    assert "inside" not in RD.flags_of(RD.image_stats(rgb, road))
    grey = (np.arange(sem.size) % 200).reshape(sem.shape).astype(np.uint8)   # a picture saved as labels
    fl = RD.flags_of(RD.image_stats(rgb, grey))
    assert "sem_invalid" in fl and "inside" not in fl


def test_row_flags_and_blocking():
    rgb, sem = street()
    st = RD.image_stats(rgb, sem)
    fl = RD.flags_of(st, {"overhead_m": "-0.23", "wide_hfov": "148.96"})
    assert fl == ["under_surface", "wide_fov"]
    assert RD.blocking(fl) == ["under_surface"]
    assert RD.flags_of(st, {"overhead_m": "5.2"}) == []        # a bridge deck high over the street is fine


def test_place_defects_writes_and_reads(tmp_path):
    from PIL import Image
    out = tmp_path / "town"
    (out / "renders").mkdir(parents=True)
    rgb, sem = street()
    Image.fromarray(rgb).save(out / "renders" / "good.png")
    Image.fromarray(sem).save(out / "renders" / "good_sem.png")
    bad = rgb.copy()
    bad[70:] = 3
    Image.fromarray(bad).save(out / "renders" / "dark.png")
    Image.fromarray(sem).save(out / "renders" / "dark_sem.png")
    with (out / "renders.csv").open("w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["id", "wide_hfov", "overhead_m"])
        w.writerow(["good", "90", ""])
        w.writerow(["dark", "90", "-0.4"])
    d = RD.read_defects(out)            # computed and written on first use
    assert d["good"] == [] and set(d["dark"]) == {"dark_ground", "under_surface"}
    assert (out / "defects.csv").exists() and RD.read_defects(out) == d
    assert RD.read_defects(tmp_path / "nothing") == {}


def test_overhead_from_ray_hits():
    # 1243 (Shibuya): road 25.41, the ground slab at 29.25, camera at 26.81 -> the slab 2.44 m over the camera
    assert geo.overhead_from([29.25, 25.41], 26.81, 25.41) == pytest.approx(2.44)
    # 1314: road 31.81, the slab 32.98 (under the camera at 33.21), the deck at 39.57
    assert geo.overhead_from([39.57, 32.98, 31.81], 33.21, 31.81) == pytest.approx(-0.23)
    assert geo.overhead_from([31.9, 31.81], 33.21, 31.81) is None      # a kerb or marking is the ground itself
    assert geo.overhead_from([], 1.4, 0.0) is None


def test_overhead_ignores_crowns_and_signs():
    class Hit:
        def __init__(self, z, label):
            self.location = types.SimpleNamespace(z=z)
            self.label = f"CityObjectLabel.{label}"

    class World:
        def cast_ray(self, a, b):
            return [Hit(5.0, "Vegetation"), Hit(4.0, "TrafficSigns"), Hit(9.0, "Bridge"), Hit(0.0, "Roads")]

    fake = types.SimpleNamespace(Location=lambda **k: types.SimpleNamespace(**k))
    sys.modules.setdefault("carla", fake)
    try:
        assert geo.overhead(World(), 0.0, 0.0, 0.0, 1.4) == pytest.approx(7.6)
    finally:
        if sys.modules.get("carla") is fake:
            del sys.modules["carla"]


def test_semantic_frame_check():
    import realism_check as RC

    def frame(a):
        h, w = a.shape
        raw = np.zeros((h, w, 4), np.uint8)
        raw[..., 2] = a
        return types.SimpleNamespace(raw_data=raw.tobytes(), height=h, width=w)
    labels = np.zeros((20, 30), np.uint8)
    labels[10:] = 1
    assert RC._labels_ok(frame(labels))
    assert not RC._labels_ok(frame((np.arange(600) % 250).reshape(20, 30).astype(np.uint8)))


def test_moving_cars_stay_on_the_cameras_level():
    import realism_check as RC
    mc = RC.MovingCars.__new__(RC.MovingCars)
    loc = types.SimpleNamespace(x=0.0, y=0.0, z=26.8)      # camera 1.4 m over a street at 25.4
    mc.xy = np.array([[20.0, 0.0], [25.0, 0.0], [60.0, 0.0]])
    mc.z = np.array([25.5, 35.5, 28.0])                      # the street, a viaduct 10 m up, the street up a slope
    spawned = []

    class Bp:
        def has_attribute(self, k):
            return False

    mc.tf = [types.SimpleNamespace(location=types.SimpleNamespace(x=x, y=y, z=z), rotation=types.SimpleNamespace(
        yaw=0.0)) for (x, y), z in zip(mc.xy, mc.z)]
    mc.bps, mc.p, mc.seed, mc.loaded, mc.n = [Bp()], 1.0, 1, {"cars": []}, 0
    mc.carla = types.SimpleNamespace(
        Transform=lambda loc, rot: loc, Location=lambda **k: types.SimpleNamespace(**k),
        Rotation=lambda **k: k,
        command=types.SimpleNamespace(SpawnActor=lambda bp, tf: types.SimpleNamespace(
            then=lambda c: spawned.append(tf) or c), SetSimulatePhysics=lambda a, b: None, FutureActor=None,
            DestroyActor=lambda i: i))
    mc.client = types.SimpleNamespace(apply_batch_sync=lambda cmds, b: [])
    mc.place("v", loc, 0.0, 90.0)
    assert sorted(round(t.x) for t in spawned) == [20, 60]


def test_broken_meshes_have_a_catalogued_stand_in_of_their_size():
    import json
    from coupledcarla import meshes10, scenery
    cat = json.loads((ROOT / "coupledcarla" / "data" / "meshes_1.0.json").read_text())["meshes"]
    for bad, good in scenery.BROKEN_10.items():
        assert bad in cat and good in cat and cat[good]["cat"] == cat[bad]["cat"] == "tree"
        assert 0.8 < cat[good]["ext"][2] / cat[bad]["ext"][2] < 1.25          # about the same height
        name = bad.rsplit(".", 1)[-1]
        assert all(name not in ms for ms in meshes10.TREES.values())          # new builds do not place it
    for thin, to in scenery.THIN_10.items():
        for full, scale in to:
            assert thin in cat and full in cat and full not in scenery.THIN_10
            assert cat[full]["ext"][2] * scale == pytest.approx(cat[thin]["ext"][2], rel=0.03)  # the tree's height kept
    placed = {m for f in ("maple", "oak", "walnut") for m in meshes10.TREES[f]
              if any(s in m for s in ("Maple01", "Oak01", "Wallnut01"))}
    assert placed == {m.rsplit(".", 1)[-1] for m in scenery.THIN_10}      # every maple, oak and walnut a build places


def test_half_bare_trees_vary_by_block_not_within_a_street():
    from coupledcarla import scenery
    thin = next(m for m, to in scenery.THIN_10.items() if len(to) > 1)
    street = {scenery.full_crown(thin, 8.0 * k + 1, 5.0)[0] for k in range(10)}            # one block of an avenue
    town = {scenery.full_crown(thin, 400.0 * i, 400.0 * j)[0] for i in range(6) for j in range(6)}
    assert len(street) == 1 and town == {m for m, _ in scenery.THIN_10[thin]}
    assert scenery.full_crown("/Game/X.X", 0, 0) is None
    meshes, items = scenery.full_crowns([thin, "/Game/X.X"], [[0, 1.0, 2.0, 0.5, 90.0, 0.8, "tree", 7], None,
                                                              [1, 3.0, 2.0, 0.0, 0.0, 1.0, "lamp"]])
    full, scale = scenery.full_crown(thin, 1.0, 2.0)
    assert meshes == [thin, "/Game/X.X", full]
    assert items == [[2, 1.0, 2.0, 0.5, 90.0, round(0.8 * scale, 3), "tree", 7], None, [1, 3.0, 2.0, 0.0, 0.0, 1.0, "lamp"]]


def test_scenery_spawns_the_stand_in_on_carla_10(monkeypatch, tmp_path):
    import json
    from coupledcarla import scenery
    bad, good = next(iter(scenery.BROKEN_10.items()))
    (tmp_path / "scenery.json").write_text(json.dumps({"meshes": [bad, "/Game/X.X"], "items": []}))
    monkeypatch.setattr(scenery, "_server_major", lambda c: 1)
    world = types.SimpleNamespace(get_map=lambda: types.SimpleNamespace(name="x"),
                                  get_blueprint_library=lambda: types.SimpleNamespace(find=lambda n: None))
    sc = scenery.Scenery(None, world, tmp_path, {"radius_m": 0, "kinds": ["tree"]}, log=lambda m: None)
    assert sc.meshes == [good, "/Game/X.X"]
    thin = next(iter(scenery.THIN_10))
    full, scale = scenery.full_crown(thin, 1.0, 2.0)
    items = [[0, 1.0, 2.0, 0.0, 90.0, 0.8, "tree"], [2, 1.0, 9.0, 0.0, 90.0, 0.8, "tree"]]
    (tmp_path / "scenery.json").write_text(json.dumps({"meshes": [thin, bad, "/Game/X.X"], "items": items}))
    sc = scenery.Scenery(None, world, tmp_path, {"radius_m": 0, "kinds": ["tree"]}, log=lambda m: None)
    assert sc.meshes == [thin, good, "/Game/X.X", full]
    assert sorted(it[5] for c in sc.cells.values() for it in c) == [0.8, round(0.8 * scale, 3)]
    (tmp_path / "scenery.json").write_text(json.dumps({"meshes": [bad, "/Game/X.X"], "items": []}))
    monkeypatch.setattr(scenery, "_server_major", lambda c: 0)         # 0.9.x: as built
    assert scenery.Scenery(None, world, tmp_path, {"radius_m": 0, "kinds": ["tree"]}, log=lambda m: None).meshes \
        == [bad, "/Game/X.X"]
