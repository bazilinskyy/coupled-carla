"""Ships and drones in the scene builder and the assistant (waterways.py), and ordering a map (maporder.py). The town of
test_assistant.py with a bay south of it: 1300 m by 460 m, an island in its east. No network, no CARLA."""
import json
import math
import threading
import time
from types import SimpleNamespace as NS

import pytest
import yaml

from coupledcarla import assistant as asst
from coupledcarla import maporder, scenebuilder as sb, validate, waterways
from tests.test_assistant import OFF, PROJ, root as town  # noqa: F401 - the fixture


@pytest.fixture
def root(town):  # noqa: F811
    from pyproj import Transformer
    inv = Transformer.from_crs(PROJ, "EPSG:4326", always_xy=True)
    m = town / "maps" / "toy_town"
    (w, s), (e, n) = (inv.transform(x - OFF[0], y - OFF[1]) for x, y in ((-520, -620), (820, 60)))
    meta = json.loads((m / "meta.json").read_text())
    (m / "meta.json").write_text(json.dumps({**meta, "bbox": [s, w, n, e]}))
    src = town / "experiments" / "places" / "toy_town.yaml"
    doc = yaml.safe_load(src.read_text())
    doc["map"]["bbox"] = [s, w, n, e]
    src.write_text(yaml.safe_dump(doc))
    bay = [[-500, 140], [800, 140], [800, 600], [-500, 600]]                       # CARLA's y runs south
    island = [[600, 330], [660, 330], [660, 420], [600, 420]]
    (m / "scenery.json").write_text(json.dumps({"water": [{"level": 0.0, "rings": [bay, island]},
                                                          {"level": 9.0, "rings": [[[0, 20], [30, 20], [30, 50]]]}]}))
    return town


@pytest.fixture
def b(root):
    b = sb.Builder(root)
    b.choose_map("toy_town")
    return b


def test_fairways_keep_off_the_shores_and_the_island(b):
    w = b.waterways()
    f = w.describe()[0]
    assert f["id"] == "fairway_1" and 850 <= f["length_m"] <= 1300 and set(f["directions"]) == {"east", "west"}
    assert set(f["directions_across"]) == {"north", "south"}
    a, z = w.fairways["fairway_1"]["a"], w.fairways["fairway_1"]["b"]
    pts = [(a[0] + k / 50 * (z[0] - a[0]), a[1] + k / 50 * (z[1] - a[1])) for k in range(51)]
    assert w.room(pts).min() > 20 and w.room([(630, -370), (0, 0), (5000, 0)]).max() < 0


def test_ships_keep_to_starboard_and_cross_from_shore_to_shore(b):
    w = b.waterways()
    east, west = w.lane("fairway_1", "east", 100), w.lane("fairway_1", "west", 100)
    assert east[1][0] > east[0][0] and west[1][0] < west[0][0]
    assert west[1][1] - east[0][1] > 40                          # eastbound on the south side: to starboard of the middle
    over = w.lane("fairway_1", "south", 400, crosses=True)
    assert over[0][1] > -190 and over[1][1] < -540 and abs(over[0][0] - over[1][0]) < 90
    with pytest.raises(ValueError, match="east"):
        w.lane("fairway_1", "south", 400)
    with pytest.raises(ValueError, match="no fairway"):
        w.lane("nope", "east", 0)


def water_scene(b):
    b.add_ship("own", "container feeder", "fairway_1", "east", 50, takes_part=True, button="Hold while you feel in control")
    b.add_ship("inbound", "inland barge", "fairway_1", "west", 50, speed_kn=8)
    b.add_ship("ferry", "tug", "fairway_1", "south", 500, crosses=True, start_s=20)
    b.set_trials(300, [{"name": "seen"}, {"name": "told", "ships_know": "where others will go"}])
    return b


def test_a_ship_scene_is_an_experiment_the_validator_accepts(b, root):
    doc = water_scene(b).document()
    assert not [i for i in b.check() if i[0] == "error"]
    own = doc["participants"][0]
    assert own["kind"] == "ship" and own["hull"] == "feeder" and 60 < own["spawn"]["heading"] < 120 and "station" not in own
    assert [s["id"] for s in doc["ships"]["fleet"]] == ["inbound", "ferry"] and "agents" not in doc
    assert doc["ships"]["colregs"] is True and doc["ships"]["intent"] is None
    assert doc["conditions"]["told"]["ships"] == {"colregs": True, "intent": "share"}
    path = b.save()
    raw, cfg = validate.load(path)
    cfg["_root"] = str(root)
    assert not [i for i in validate.check(raw, cfg, roads=b.streets)[0].items if i[0] == "error"]
    assert "its depth is not known" in path.read_text(encoding="utf-8")
    e = next(x for x in b.summary()["ship_encounters"] if x["ships"] == ["own", "inbound"])
    assert e["how"] == "meet head-on" and 60 < e["nearest_m"] < 130 and 50 < e["nearest_at_s"] < 200


def test_what_does_not_fit_the_water_is_said(b):
    water_scene(b)
    before = json.dumps(b.state)
    for fn, match in ((lambda: b.add_ship("x", "submarine", "fairway_1", "east"), "kind"),
                      (lambda: b.add_ship("x", "tug", "fairway_1", "north"), "towards"),
                      (lambda: b.add_ship("x", "large tanker", "fairway_1", "south", 200, crosses=True), "of water before her"),
                      (lambda: b.add_ship("x", "tug", "fairway_1", "east", speed_kn=80), "speed_kn"),
                      (lambda: b.change_item("own", start_s=5), "from the start"),
                      (lambda: b.add_passenger("p", "ferry"), "from the start"),
                      (lambda: b.set_water(ships_know="all"), "ships_know")):
        with pytest.raises(sb.SceneError, match=match):
            fn()
        assert json.dumps(b.state) == before
    b.add_passenger("p", "inbound")
    assert {k: v for k, v in b.document()["participants"][0].items()} | {"response": 0} == {
        "role": "p", "kind": "ship_passenger", "station": True, "ship": "inbound", "view": "deck", "input": "keyboard",
        "response": 0}
    assert all(p["station"] for p in b.document()["participants"])
    assert b.remove_item("inbound") == ["p"]
    b.remove_item("own")
    b.remove_item("ferry")                                        # the conditions about ships go with the last one
    assert b.document()["conditions"]["told"] == {} and "ships" not in b.document()


def test_small_boats_robots_and_e_scooters(b, root):
    b.add_ship("taxi", "water taxi", "fairway_1", "south", 400, speed_kn=18, crosses=True)
    b.add_ship("sail", "sailing yacht", "fairway_1", "west", 50, speed_kn=5)
    b.add_ship("own", "fast rubber boat", "fairway_1", "east", 50, speed_kn=15, takes_part=True)
    b.set_traffic("light", robots=2, e_scooters=0.2)
    doc = b.document()
    assert {s["hull"] for s in doc["ships"]["fleet"]} == {"water_taxi", "yacht"}
    assert doc["micromobility"] == {"robots": {"count": 2}, "scooters": {"share": 0.2}}
    path = b.save()
    raw, cfg = validate.load(path)
    cfg["_root"] = str(root)
    assert not [i for i in validate.check(raw, cfg, roads=b.streets)[0].items if i[0] == "error"]
    assert b.picture()[:4] == b"\x89PNG"
    for bad, kw in (("oars", {"kind": "rowing boat", "speed_kn": 2, "takes_part": True}),
                    ("fast", {"kind": "rowing boat", "speed_kn": 12})):
        with pytest.raises(sb.SceneError):
            b.add_ship(bad, fairway="fairway_1", towards="east", at_m=200, **kw)
    with pytest.raises(sb.SceneError, match="deck"):
        b.add_passenger("guest", "taxi")
    with pytest.raises(sb.SceneError, match="cyclists"):
        b.set_traffic("none", e_scooters=0.5)


def test_drones(b, root):
    b.add_drone("parcels", "delivers", "10#0", 100, count=3)
    b.add_drone("eye", "hovers", "10#0", 50, height_m=40)
    b.add_drone("pilot", "hovers", "10#0", 120, takes_part=True)
    doc = b.document()
    assert not [i for i in b.check() if i[0] == "error"], b.check()
    assert [m["kind"] for m in doc["drones"]["missions"]] == ["delivery", "hover"]
    assert doc["drones"]["missions"][1]["point"]["height_m"] == 40 and "depot" in doc["drones"]["missions"][0]
    p = doc["participants"][0]
    assert p["kind"] == "drone" and 4 <= len(p["bot"]["path"]) <= 7 and max(q[2] for q in p["bot"]["path"]) == 45
    for bad in (dict(height_m=300), dict(count=99), dict(does="attacks"), dict(radius_m=1)):
        with pytest.raises(sb.SceneError):
            b.change_item("parcels", **bad)
    with pytest.raises(sb.SceneError, match="keep above the roofs"):
        b.change_item("parcels", height_m=50)


def test_the_picture_shows_the_water(b):
    pytest.importorskip("matplotlib")
    from io import BytesIO

    from matplotlib.image import imread
    im = imread(BytesIO(water_scene(b).picture()))
    blue = (abs(im[..., :3] - [0.788, 0.875, 0.941]).max(axis=2) < 0.02).mean()
    assert 0.2 < blue < 0.9


def test_a_map_without_water(town):  # noqa: F811
    b = sb.Builder(town)
    b.choose_map("toy_town")
    assert b.waterways().describe() == []
    with pytest.raises(sb.SceneError, match="no water for ships"):
        b.add_ship("x", "tug", "fairway_1", "east")


def test_the_models_tools_reach_ships_drones_and_water(root):
    a = asst.Assistant(NS(vision=False, by="x", service="claude"), root)
    got, _, bad = a.run_tool("choose_map", {"map": "toy_town"})
    assert not bad and json.loads(got)["fairways_for_ships"][0]["id"] == "fairway_1"
    for name, args in (("add_ship", {"id": "own", "kind": "tug", "fairway": "fairway_1", "towards": "east",
                                     "takes_part": True}),
                       ("add_drone", {"id": "d", "does": "patrols", "road": "10#0", "at_m": 50, "count": 2}),
                       ("set_water", {"give_way": False, "ships_know": "that and help"}),
                       ("change_item", {"id": "own", "view": "bridge wing", "speed_kn": 5}),
                       ("change_item", {"id": "d", "view": "from the ground", "start_s": 9}),
                       ("find_fairways", {})):
        got, _, bad = a.run_tool(name, args)
        assert not bad, got
    assert a.scene.state["ships"]["own"]["speed_kn"] == 5 and a.scene.state["water"]["ships_know"] == "that and help"
    assert a.run_tool("add_ship", {"id": "x", "kind": "submarine", "fairway": "fairway_1", "towards": "east"})[2]


class Maker:
    class MapMakerError(Exception):
        advice = "Try another name."

    def __init__(self, fail=False):
        self.fail, self.go, self.asked = fail, threading.Event(), None

    def search(self, text, limit=5):
        if text == "nowhere":
            raise self.MapMakerError("Nothing found.")
        return [{"name": "Zadar", "full": "Zadar, Croatia", "lat": "44.1", "lon": "15.2"}]

    def estimate_minutes(self, km):
        return round(3 * km)

    def size_km(self, size):
        return {"small": 1.0, "medium": 1.4, "large": 2.0}[size]

    def check_setup(self):
        return []

    def make_map(self, **k):
        self.asked = k
        k["emit"]({"step": "streets", "title": "Streets", "state": "running", "text": "12 found"})
        self.go.wait(5)
        if self.fail:
            raise self.MapMakerError("No roads found here.")
        return NS(stem="zadar")


def wait(fn):
    for _ in range(200):
        if fn():
            return True
        time.sleep(0.02)
    return False


@pytest.mark.parametrize("fail", (False, True))
def test_only_the_person_starts_a_new_map(root, fail):
    a = asst.Assistant(NS(vision=False, by="x", service="claude"), root)
    a.maps = maporder.MapOrder(mk := Maker(fail))
    assert "Nothing found. Try another name." in a.run_tool("find_place", {"query": "nowhere"})[0]
    assert a.run_tool("order_map", {"number": 1})[2]                       # nothing looked up yet
    assert not a.run_tool("find_place", {"query": "Zadar"})[2] and not a.run_tool("order_map", {"number": 1})[2]
    v = a.view()["map_order"]
    assert v["state"] == "asked" and v["order"]["minutes"] == 4 and mk.asked is None
    assert a.build_map(True) and wait(lambda: a.maps.view()["steps"]) and not a.build_map(True)
    assert a.run_tool("order_map", {"number": 1})[2]                       # one at a time
    a.reset()                                                              # Start over does not lose the build
    mk.go.set()
    assert wait(lambda: a.maps.view()["state"] == ("failed" if fail else "ready")) and wait(lambda: a.notes)
    assert mk.asked["twin"] is False and mk.asked["lat"] == 44.1
    assert ("No roads found here" if fail else "zadar is ready") in a.notes[-1]


def test_the_person_can_say_no(root):
    a = asst.Assistant(NS(vision=False, by="x", service="claude"), root)
    a.maps = maporder.MapOrder(mk := Maker())
    a.run_tool("find_place", {"query": "Zadar"})
    a.run_tool("order_map", {"number": 1, "size": "small", "name": "Harbour"})
    assert a.build_map(False) and a.view()["map_order"]["state"] is None and mk.asked is None
    assert "does not want" in a.notes[-1] and not a.build_map(True)


def test_lanes_fit_the_hull(b):
    from coupledcarla import shipmodel
    w = b.waterways()
    way = w.lane("fairway_1", "east", 0)
    assert w.fits(way, shipmodel.preset("tug")) == pytest.approx((0, math.dist(*way)), abs=30)
    assert w.fits([(0, -150), (400, -150)], shipmodel.preset("feeder")) == (0.0, 0.0)              # too near the quay
    assert waterways.CLEAR_M == 30.0
