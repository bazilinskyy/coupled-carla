"""The scene assistant (streetindex.py, scenebuilder.py, assistant.py): streets by name, scenes without coordinates, the
experiment they become, and the conversation with a stand-in for the model. No network, no key, no SUMO, no CARLA.

The map: Main Street runs 300 m east in two stretches (200 m and 100 m, both two-way, 3.2 m lanes), joined at a traffic
light where Side Street leaves to the south (one-way). A crossing lies at 120 m and a station north of it."""
import json
import math
import threading
import urllib.error
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from types import SimpleNamespace as NS

import pytest
import yaml

from coupledcarla import assistant as asst
from coupledcarla import llm
from coupledcarla import scenebuilder as sb
from coupledcarla import settings, streetindex, validate

PROJ = "+proj=utm +zone=31 +ellps=WGS84 +datum=WGS84 +units=m +no_defs"
OFF = (-671000.0, -5701000.0)


def edge(eid, a, b, y, x0, x1, extra=""):
    return f'''<edge id="{eid}" from="{a}" to="{b}" type="highway.tertiary">{extra}
      <lane id="{eid}_1" index="1" disallow="tram ship" speed="13.89" length="{abs(x1 - x0)}" width="3.20"
       shape="{x0},{y},1.0 {x1},{y},1.0"/></edge>'''


@pytest.fixture
def root(tmp_path):
    from pyproj import Transformer
    inv = Transformer.from_crs(PROJ, "EPSG:4326", always_xy=True)

    def ll(x, y):
        lon, lat = inv.transform(x - OFF[0], y - OFF[1])
        return lat, lon
    m = tmp_path / "maps" / "toy_town"
    m.mkdir(parents=True)
    bike = '<lane id="b" index="0" allow="bicycle" speed="5" length="200" width="2.00" shape="0,-4.2,1 200,-4.2,1"/>'
    (m / "geo.net.xml").write_text(f'''<net><location netOffset="{OFF[0]},{OFF[1]}" projParameter="{PROJ}"/>
      <edge id=":n_0" function="internal"><lane id=":n_0_0" index="0" speed="5" length="1" shape="200,0 201,0"/></edge>
      {edge("10#0", "a", "n", -1.6, 0, 200, bike)} {edge("-10#0", "n", "a", 1.6, 200, 0)}
      {edge("10#1", "n", "c", -1.6, 200, 300)} {edge("-10#1", "c", "n", 1.6, 300, 200)}
      <edge id="20" from="n" to="d" type="highway.residential"><lane id="20_0" index="0" speed="8.33" length="90"
        width="3.20" shape="200,-10,1 200,-100,1"/></edge>
      <junction id="a" type="dead_end"/><junction id="n" type="traffic_light"/><junction id="c" type="dead_end"/>
      <connection from="10#0" to="10#1" fromLane="1" toLane="0" dir="s"/>
      <connection from="10#0" to="20" fromLane="1" toLane="0" dir="r"/>
      <connection from="-10#1" to="-10#0" fromLane="0" toLane="0" dir="s"/></net>'''
                                   .replace('id="10#1_1" index="1"', 'id="10#1_0" index="0"'))
    nodes = {1: ll(120, 0), 2: ll(110, 30), 3: ll(0, 0)}
    (m / "map.osm").write_text("<osm>" + f'''
      <node id="1" lat="{nodes[1][0]}" lon="{nodes[1][1]}"><tag k="highway" v="crossing"/></node>
      <node id="2" lat="{nodes[2][0]}" lon="{nodes[2][1]}"><tag k="railway" v="station"/>
        <tag k="name" v="Główny"/><tag k="name:en" v="Central Station"/></node>
      <node id="3" lat="{nodes[3][0]}" lon="{nodes[3][1]}"/>
      <way id="10"><nd ref="3"/><tag k="highway" v="tertiary"/><tag k="name" v="Main Straße"/></way>
      <way id="20"><nd ref="3"/><tag k="highway" v="residential"/><tag k="name" v="Side Street"/></way></osm>''',
                               encoding="utf-8")
    (s, w), (n, e) = ll(-20, -120), ll(320, 60)
    (m / "meta.json").write_text(json.dumps({"bbox": [s, w, n, e], "lefthand": False}))
    (m / "buildings.json").write_text(json.dumps([{"p": [[20, -20], [40, -20], [40, -40]]}]))
    (tmp_path / "experiments" / "places").mkdir(parents=True)
    (tmp_path / "experiments" / "places" / "toy_town.yaml").write_text(yaml.safe_dump(
        {"name": "toy_town", "city": {"name": "Toy Town", "country": "Nowhere"},
         "map": {"name": "toy_town", "bbox": [s, w, n, e], "drop_uturns": True}}))
    twin = tmp_path / "maps" / "toy_twin"                      # no map.osm: not offered
    twin.mkdir()
    (twin / "geo.net.xml").write_text("<net/>")
    return tmp_path


@pytest.fixture
def b(root):
    b = sb.Builder(root)
    b.choose_map("toy_town")
    return b


def scene(b):
    b.add_car("av1", "10#0", 120, before_m=100, after_m=120, ehmi="auto")
    b.add_person("pedestrian", "10#0", 120, "right", takes_part=True, looks_at="av1", button="Hold while safe")
    return b


def test_streets_by_name_landmark_and_length(b):
    s = b.streets
    roads, by = s.find("main strasse")                          # no accents, near enough
    assert by == "street name" and {r["road"] for r in roads} == {"10#0", "10#1"}
    d = roads[0]
    assert d["length_m"] == 200 and d["other_direction"] == "-10#0" and d["drives_towards"] == "east"
    assert d["marked_crossings_at_m"] == [120] and d["ends_at"] == ["Side Street"] and d["traffic_light_at_end"]
    roads, by = s.find("central station")
    assert by == "streets nearest to Central Station (station)" and roads[0]["street"] == "Main Straße"
    assert roads[0]["metres_from_it"] == 28 and roads[0]["road_width_m"] == 8.4
    assert "similar" in s.find("main strase")[1]
    roads, by = s.find("main straße", min_length_m=250)         # never another street instead
    assert roads and "no stretch is as long" in by
    assert s.find("Główny")[0] and s.find("zzzz") == ([], "nothing by that name")
    assert [r["road"] for r in s.find("", two_way=False)[0]] == ["20"]


def test_coordinates_go_there_and_back_and_kerbs_clear_the_road(b):
    s = b.streets
    assert math.dist(s.xy(*s.latlon(120, -1.6)), (120, -1.6)) < 0.05
    assert s.kerb("10#0", 120, "left") == pytest.approx((120, 3.2 + streetindex.KERB_M))
    assert s.kerb("10#0", 120, "right") == pytest.approx((120, -5.2 - streetindex.KERB_M))      # past the cycle lane
    assert s.kerb("-10#0", 80, "right") == pytest.approx(s.kerb("10#0", 120, "left"))
    assert s.distance(*s.latlon(120, -1.6)) == pytest.approx(0, abs=0.05)
    assert s.distance(*s.latlon(120, 5000)) is None
    with pytest.raises(ValueError, match="200 m long"):
        s.on_lane("10#0", 201)
    with pytest.raises(ValueError, match="no road '10#9'"):
        s.road("10#9")


def test_a_car_drives_straight_on_and_only_as_far_as_the_map(b):
    w = b.streets.drive("10#0", 120, 100, 150)
    assert [r[0] for r in w["roads"]] == ["10#0", "10#1"]                 # not into Side Street
    assert w["points"][0] == pytest.approx((20, -1.6)) and w["points"][-1] == pytest.approx((270, -1.6))
    assert w["before_m"] == 100 and w["after_m"] == 150 and w["lights"] == 0
    w = b.streets.drive("-10#0", 80, 500, 500)
    assert w["points"][0] == pytest.approx((300, 1.6)) and w["points"][-1] == pytest.approx((0, 1.6))
    assert w["before_m"] == 180 and w["after_m"] == 120 and w["lights"] == 1
    assert b.streets.reach(w, 120, 1.6) == pytest.approx(180)
    assert b.streets.reach(w, 200, -60) is None


def test_the_scene_becomes_an_experiment_the_validator_accepts(b, root):
    scene(b)
    b.add_person("walker", "10#0", 60, "left", start_s=3)
    b.set_trials(45, [{"name": "message"}, {"name": "none", "weather": "night",
                                           "changes": [{"car": "av1", "ehmi": "off", "yields": False}]}], repeats=2)
    b.describe_study("crossing_study", "Crossing\nserver: {launch: false}", "Do messages help?")
    b.set_assumptions(["the car drives 30 km/h"])
    assert b.check() == []
    path = b.save()
    assert path == root / "experiments" / "assistant" / "crossing_study.yaml"
    raw, cfg = validate.load(path)
    assert "server" not in raw and raw["map"]["drop_uturns"] is True and raw["city"]["name"] == "Toy Town"
    ped = raw["participants"][0]
    assert ped["spawn"]["heading"] == pytest.approx(0, abs=1) or ped["spawn"]["heading"] == pytest.approx(360, abs=1)
    assert ped["station"] and ped["response"] == {"button": "Hold while safe"} and ped["bot"]["look"] == "av1"
    assert ped["crossing_to"] == dict(zip(("lat", "lon"), ped["bot"]["path"][-1]))      # the car stops for them
    assert "yield_side_m" not in raw["agents"][0]
    assert [a["id"] for a in raw["agents"]] == ["av1", "walker"] and raw["agents"][0]["ehmi"] == "auto"
    assert raw["conditions"]["none"] == {"simulation": {"weather": "ClearNight"},
                                         "patch": {"agents": {"av1": {"ehmi": "off", "yield_to_pedestrians": False}}}}
    assert len(validate.study.file_trials(cfg)) == 4
    assert "#   - the car drives 30 km/h" in path.read_text()


def one_way_halves(net, apart=0.0):
    """The two directions of Main Strasse as two one-way roads, `apart` metres between them."""
    other = net.roads["-10#0"]
    other.lanes = [([(x, y + apart) for x, y in pts], w, *rest) for pts, w, *rest in other.lanes]
    other.line = [(x, y + apart) for x, y in other.line]
    net.opposite = lambda r: None
    return other


def test_crossing_half_a_divided_street_is_said(b):
    net = b.streets
    other = one_way_halves(net, apart=4.0)
    assert net.other_half(net.road("10#0"), 100) is other and net.other_half(net.road("20"), 50) is None
    assert net.island(net.road("10#0"), 100)
    assert "ends on the island" in net.describe(net.road("10#0"))["one_half_of_a_divided_street"]
    b.add_person("pedestrian", "10#0", 120, "right", takes_part=True)
    (_, y0), (_, y1) = b.walk("pedestrian")
    assert y0 == pytest.approx(-5.2 - 1, abs=0.1) and y1 == pytest.approx(1, abs=0.1)
    said = [m for _, k, m in b.check() if k == "pedestrian"]
    assert any("ends in the middle" in m for m in said) and not any("traffic lane" in m for m in said)


def test_two_halves_without_an_island_are_crossed_together(b):
    """Stationsplein in CARLA (2026-12-27): the robot ended its crossing on the other half's lane and the car stayed."""
    net = b.streets
    one_way_halves(net)
    assert not net.island(net.road("10#0"), 100)
    assert "crosses both" in net.describe(net.road("10#0"))["one_half_of_a_divided_street"]
    assert "no island" in net.spot("10#0", 120)
    b.add_person("pedestrian", "10#0", 120, "right", takes_part=True)
    (_, y0), (_, y1) = b.walk("pedestrian")
    assert y0 == pytest.approx(-5.2 - 1, abs=0.1) and y1 == pytest.approx(3.2 + 1, abs=0.1)
    assert not [i for i in b.check() if i[1] == "pedestrian"]
    assert net.on_road(120, 1.0).id == "-10#0" and net.on_road(120, 4.2) is None


def test_somebody_on_a_traffic_lane_is_said(b):
    b.add_person("pedestrian", "10#0", 120, "right", takes_part=True)
    b.walk = lambda k: [(120, -6.2), (120, 1.0)]
    assert any("ends on a traffic lane of -10#0" in m for _, k, m in b.check() if k == "pedestrian")


def test_a_car_sees_somebody_at_the_far_kerb(b):
    b.add_car("av1", "-10#0", 80)                         # its lane is at y = 1.6, the kerb at y = -6.1
    b.add_person("pedestrian", "10#0", 120, "right", takes_part=True)
    assert b.document()["agents"][0]["yield_side_m"] == pytest.approx(1.6 + 5.2 + streetindex.KERB_M + 1, abs=0.1)
    assert not [i for i in b.check() if i[0] == "error"]


def test_saving_never_overwrites_another_scene(b, root):
    scene(b).describe_study("mine", "Mine")
    folder = root / "experiments" / "assistant"
    folder.mkdir()
    (folder / "mine.yaml").write_text("name: someone_elses\n")
    assert b.save().name == "mine_2.yaml" and b.save().name == "mine_2.yaml"      # its own file again
    assert (folder / "mine.yaml").read_text() == "name: someone_elses\n"
    assert "experiments/assistant/mine_2.yaml" in (folder / "mine_2.yaml").read_text()


def test_when_car_and_person_meet(b):
    scene(b)
    assert sb.travel_s(100, 30) == pytest.approx(100 / (30 / 3.6) + 30 / 3.6 / 4, abs=0.01)
    assert sb.travel_s(4, 50) == pytest.approx(2.0)
    m, = b.meetings()
    assert m["car_there_at_s"] == round(sb.travel_s(100, 30), 1) and m["person_there_at_s"] == "the participant decides"
    b.add_person("walker", "-10#0", 100, "right", start_s=2, speed_ms=1.0)         # from the other side, at x = 100
    m = b.meetings()[1]
    assert m["car_drives_there_m"] == 80 and m["person_on_road_s"][0] == 2
    b.set_trials(10)
    assert any("reaches pedestrian after" in msg for _, _, msg in b.check())


def test_wrong_values_say_what_to_do_and_change_nothing(b):
    scene(b)
    before, version = b.document(), b.version
    for fn, args, text in ((b.add_car, ("car2", "10#0", 900), "200 m long"),
                           (b.add_car, ("av1", "10#0", 50), "already in the scene"),
                           (b.add_car, ("Car 2", "10#0", 50), "small letters"),
                           (b.add_passenger, ("rider", "car9"), "not one of the cars"),
                           (b.remove_item, ("ghost",), "it has: av1, pedestrian"),
                           (b.set_weather, ("hail",), "choose from: sunny"),
                           (b.choose_map, ("toy_twin",), "choose from: toy_town")):
        with pytest.raises(sb.SceneError, match=text):
            fn(*args)
    with pytest.raises(sb.SceneError, match="has no side"):
        b.change_item("av1", side="left")
    with pytest.raises(sb.SceneError, match="there is no car 'av7'"):
        b.set_trials(30, [{"name": "x", "changes": [{"car": "av7"}]}])
    assert b.document() == before and b.version == version


def test_removing_a_car_takes_what_depends_on_it(b):
    scene(b).add_passenger("rider", "av1", sets_messages=True)
    assert b.document()["agents"][0]["ehmi"] == "manual"
    b.set_trials(30, [{"name": "slow", "changes": [{"car": "av1", "speed_kmh": 20}]}])
    assert b.remove_item("av1") == ["rider"]
    assert b.state["people"]["pedestrian"]["looks_at"] is None and b.state["trials"]["conditions"][0]["changes"] == []
    assert b.undo() and "rider" in b.state["passengers"]


def test_a_driver_alone_needs_no_station(b):
    b.add_driver("driver", "-10#1", 20)
    d, = b.document()["participants"]
    assert "station" not in d and d["input"] == "wheel" and d["spawn"]["heading"] == pytest.approx(270, abs=2)
    b.add_person("pedestrian", "10#0", 50, "left", takes_part=True)
    assert all(p["station"] for p in b.document()["participants"]) and not [i for i in b.check() if i[0] == "error"]


def test_pictures(b):
    for view in ("scene", "map"):
        assert b.picture(view).startswith(b"\x89PNG")                     # also with nothing placed
    scene(b).add_driver("driver", "10#1", 20)
    assert b.picture().startswith(b"\x89PNG")


def test_tool_inputs_are_checked_against_their_schemas():
    for t in asst.TOOLS:
        assert hasattr(asst.Assistant, "_" + t["name"]) and set(t["input_schema"]["required"]) <= \
            set(t["input_schema"]["properties"])
    s = asst.SCHEMAS
    ok = {"id": "a", "road": "10#0", "at_m": 5}
    assert asst.problem(ok, s["add_car"]) is None
    assert "at_m is missing" in asst.problem({"id": "a", "road": "x"}, s["add_car"])
    assert "no 'colr'" in asst.problem(dict(ok, colr="red"), s["add_car"])
    assert "must be number" in asst.problem(dict(ok, at_m="5"), s["add_car"])
    assert "must be number" in asst.problem(dict(ok, at_m=True), s["add_car"])
    assert "between 0" in asst.problem(dict(ok, at_m=float("nan")), s["add_car"])
    assert "one of" in asst.problem(dict(ok, ehmi="manual"), s["add_car"])
    assert "car is missing" in asst.problem({"duration_s": 9, "conditions": [{"name": "a", "changes": [{}]}]},
                                            s["set_trials"])


class Model:
    """Stands in for the Anthropic client: gives the listed replies and keeps every request."""

    def __init__(self, *replies):
        self.replies, self.requests = list(replies), []
        self.beta = NS(messages=NS(create=self.create))

    def create(self, **kw):
        self.requests.append(dict(kw, messages=list(kw["messages"])))
        r = self.replies.pop(0)
        if isinstance(r, Exception):
            raise r
        return r


def text(t, stop="end_turn"):
    return NS(stop_reason=stop, content=[NS(type="text", text=t)],
              usage=NS(input_tokens=1000, output_tokens=100, cache_read_input_tokens=0, cache_creation_input_tokens=0))


def calls(*items, stop="tool_use"):
    return NS(stop_reason=stop, usage=None, content=[NS(type="thinking", thinking="", signature="s")] + [
        NS(type="tool_use", id=f"t{i}", name=n, input=a) for i, (n, a) in enumerate(items)])


def test_slips_of_smaller_models_are_mended():
    s = asst.SCHEMAS
    got = asst.mend({"id": "a", "road": "10#0", "at_m": "5.5", "yields": "True", "ehmi_slots": '["front"]',
                     "colour": None, "odd": None}, s["add_car"])
    assert got == {"id": "a", "road": "10#0", "at_m": 5.5, "yields": True, "ehmi_slots": ["front"], "odd": None}
    assert asst.mend({"level": "light", "pedestrians": 12}, s["set_traffic"])["pedestrians"] == "12"
    assert asst.mend({"duration_s": "x", "repeats": 2.0}, s["set_trials"]) == {"duration_s": "x", "repeats": 2}


def test_the_place_is_told_by_the_map_not_by_the_model(root):
    a = asst.Assistant(None, root)
    a.run_tool("choose_map", {"map": "toy_town"})
    a.run_tool("find_roads", {"query": "central station"})
    got = a.run_tool("add_person", {"id": "p", "road": "10#0", "at_m": 120, "side": "right", "action": "cross"})
    assert not got[2], got
    fact, = a.scene.place_facts()
    assert fact.startswith("p on Main Straße: cars drive both ways") and "at a marked crossing" in fact
    assert fact.endswith("about 30 m from Central Station in a straight line")
    a.scene.set_assumptions(["a one-way street"])
    assert f"# The place, from the map:\n#   - {fact}\n# Assumed" in a.scene.yaml_text()
    a.run_tool("change_item", {"id": "p", "at_m": 80})
    assert "no marked crossing here, the nearest 40 m along" in a.view()["scene"]["place_facts"][0]
    assert "no marked crossing on this stretch" in a.scene.streets.spot("20", 40)
    assert "cars drive one way only" in a.scene.streets.spot("20", 40)
    assert a.scene.streets.describe(a.scene.streets.road("20"))["marked_crossings_at_m"] == "none"


def test_nothing_the_model_says_is_lost(root):
    def busy(t, *tool):
        c = calls(tool or ("get_scene", {}))
        c.content.insert(1, NS(type="text", text=t))
        return c
    a = asst.Assistant(llm.Claude(Model(busy("Let me look."), text("Here."), busy("All there is."), text(""),
                                       busy("No ship.", "suggest_answers", {"answers": ["Fine"]}), text("Ready."))), root)
    a.say("one")
    a.say("two")                                     # everything was said before the last tool call
    assert [(c["who"], c["text"]) for c in a.chat] == [("you", "one"), ("note", "Let me look."), ("assistant", "Here."),
                                                       ("you", "two"), ("assistant", "All there is.")]
    assert a.messages[-1]["text"] == "All there is." and a.messages[-1]["raw"] is None
    a.say("three")                                   # an answer given together with the buttons for a reply
    assert [(c["who"], c["text"]) for c in a.chat[-2:]] == [("assistant", "No ship."), ("assistant", "Ready.")]


def test_a_conversation_builds_a_scene(root):
    m = Model(calls(("list_maps", {}), ("choose_map", {"map": "toy_town"})),
              calls(("add_car", {"id": "av1", "road": "10#0", "at_m": 120}),
                    ("add_car", {"id": "av2", "road": "nope", "at_m": 1}), ("show_picture", {})),
              calls(("suggest_answers", {"answers": ["Yes", "No"]})), text("Here it is. Should it stop?"))
    a = asst.Assistant(llm.Claude(m), root)
    assert a.say("a car on the main street")
    assert [c["who"] for c in a.chat] == ["you", "assistant"] and a.view()["answers"] == ["Yes", "No"]
    assert list(a.scene.state["cars"]) == ["av1"] and a.cost == pytest.approx(0.006)
    res = m.requests[2]["messages"][-1]["content"]
    assert [r["tool_use_id"] for r in res] == ["t0", "t1", "t2"] and "is_error" not in res[0]
    assert res[1]["is_error"] and "no road 'nope'" in res[1]["content"] and res[2]["content"][0]["type"] == "image"
    for x, y in zip(m.requests, m.requests[1:]):                # the history only ever grows
        assert y["messages"][:len(x["messages"])] == x["messages"] and x["system"] == y["system"]
    r = m.requests[0]
    assert r["model"] == "claude-opus-5-6" and r["fallbacks"] == "default" and "tool_choice" not in r
    m.replies = [text("Fine.")]
    assert a.undo() and a.scene.state["cars"] == {} and a.scene.state["map"] is None and not a.undo()
    a.say("no")
    assert m.requests[-1]["messages"][-1]["content"].startswith("[The person pressed Undo")


def test_cut_off_and_refused_replies_run_nothing(root):
    for stop, words in (("max_tokens", "too long"), ("refusal", "declined"), ("other", "stopped early")):
        a = asst.Assistant(llm.Claude(Model(calls(("choose_map", {"map": "toy_town"}), stop=stop), text("ok"))), root)
        a.say("hello")
        assert words in a.chat[-1]["text"] and a.scene.state["map"] is None and len(a.messages) == 1
        a.say("again")
        assert a.chat[-1] == {"who": "assistant", "text": "ok"} and not a.busy


def test_failures_and_endless_work_end_in_plain_words(root, monkeypatch):
    a = asst.Assistant(llm.Claude(Model(OSError("cable"))), root)
    a.say("hello")
    assert "OSError: cable" in a.chat[-1]["text"] and not a.busy
    monkeypatch.setattr(asst, "MAX_ROUNDS", 3)
    a = asst.Assistant(llm.Claude(Model(*[calls(("get_scene", {})) for _ in range(5)])), root)
    a.say("hello")
    assert "very many steps" in a.chat[-1]["text"] and len(a.model.client.requests) == 3


@pytest.fixture
def page(root):
    m = Model(calls(("choose_map", {"map": "toy_town"})), text("Chosen."))
    a = asst.Assistant(llm.Claude(m), root)
    httpd = ThreadingHTTPServer(("127.0.0.1", 0), BaseHTTPRequestHandler)
    port = httpd.server_address[1]
    httpd.RequestHandlerClass = asst.make_handler(a, port)
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    yield a, f"http://127.0.0.1:{port}"
    httpd.shutdown()
    httpd.server_close()


def ask(url, body=None, **headers):
    req = urllib.request.Request(url, None if body is None else json.dumps(body).encode(),
                                 {"Content-Type": "application/json", **headers})
    try:
        with urllib.request.urlopen(req, timeout=20) as r:
            return r.status, r.read()
    except urllib.error.HTTPError as e:
        return e.code, e.read()


def test_the_page(page, root):
    a, url = page
    assert b"Scene assistant" in ask(url + "/")[1]
    assert ask(url + "/api/picture.png")[0] == 404 and ask(url + "/api/save", {})[0] == 409
    assert ask(url + "/api/say", {"text": "toy town please"})[0] == 200
    for _ in range(200):
        st = json.loads(ask(url + "/api/state")[1])
        if not st["busy"] and len(st["chat"]) > 1:
            break
        threading.Event().wait(0.02)
    assert st["chat"][-1]["text"] == "Chosen." and st["scene"]["map"] == "toy_town" and st["can_undo"]
    assert ask(url + "/api/picture.png?view=map")[1].startswith(b"\x89PNG")
    got = json.loads(ask(url + "/api/save", {})[1])
    assert got["errors"] and (root / got["file"]).exists()                 # nobody takes part: saved, but said
    assert ask(url + "/api/new", {})[0] == 200 and a.chat == [] and a.scene.state["map"] is None


def test_save_gives_the_commands_for_every_participants_screen(root):
    a = asst.Assistant(None, root)
    a.scene.choose_map("toy_town")
    a.scene.add_driver("driver", "-10#1", 20)
    got = a.save()
    assert got["stations"] == [] and got["run"].endswith(f"{got['file']} --participant 1")      # drives on the host
    a.scene.add_person("pedestrian", "10#0", 50, "left", takes_part=True)
    assert a.save()["stations"] == ["python -m coupledcarla.station --role pedestrian",
                                    "python -m coupledcarla.station --role driver --input wheel"]


def test_a_model_is_connected_on_the_page(root, tmp_path, monkeypatch):
    monkeypatch.setattr(settings, "ROOT", tmp_path)
    monkeypatch.setattr(llm, "USUAL", {"local": ("http://127.0.0.1:9/v1",), "ollama": ("http://127.0.0.1:9",)})
    for name in settings.ENV.values():
        monkeypatch.delenv(name, raising=False)
    given = []

    def works(service, key="", address="", effort=None):
        given.append((service, key, address))
        if key == "wrong":
            raise llm.Problem("Google did not accept the key.")
        return llm.Chat(service, "m", "http://127.0.0.1:9"), 1.24
    monkeypatch.setattr(llm, "attach", works)
    a = asst.Assistant(None, root)
    httpd = ThreadingHTTPServer(("127.0.0.1", 0), BaseHTTPRequestHandler)
    port = httpd.server_address[1]
    httpd.RequestHandlerClass = asst.make_handler(a, port, llm.NONE + " And more.")
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    url = f"http://127.0.0.1:{port}"
    try:
        st = json.loads(ask(url + "/api/state")[1])
        assert not st["ready"] and st["missing"] is None                   # the page shows its button instead
        assert ask(url + "/api/say", {"text": "x"})[0] == 409
        assert [s["id"] for s in json.loads(ask(url + "/api/services")[1])][:4] == ["ollama", "local", "claude", "gemini"]
        body = {"service": "gemini", "key": "wrong"}
        assert ask(url + "/api/connect", body, Origin="https://evil.example")[0] == 403 and given == []
        code, got = ask(url + "/api/connect", body)
        assert code == 409 and b"did not accept" in got and a.model is None
        code, got = ask(url + "/api/connect", {"service": "gemini", "key": "right"})
        assert code == 200 and json.loads(got) == {"ok": True, "model": "gemini:m", "took_s": 1.2}
        assert json.loads(ask(url + "/api/state")[1])["ready"]
        a.busy = True
        assert ask(url + "/api/forget", {"service": "gemini"})[0] == 409
        a.busy = False
        assert ask(url + "/api/forget", {"service": "gemini"})[0] == 200 and a.model is None
    finally:
        httpd.shutdown()
        httpd.server_close()


def test_connect_in_the_terminal(monkeypatch, capsys):
    monkeypatch.setattr(asst.getpass, "getpass", lambda prompt: "SECRET-KEY")
    monkeypatch.setattr(llm, "attach", lambda *a, **k: (llm.Chat("gemini", "m", "https://x.example"), 0.5))
    assert asst.main(["--connect", "gemini"]) == 0 and asst.main(["--connect", "skynet"]) == 1
    out = capsys.readouterr().out
    assert "gemini:m works" in out and "goes to Google" in out and "SECRET" not in out


def test_the_page_refuses_other_sites(page):
    a, url = page
    assert ask(url + "/api/say", {"text": "x"}, Origin="https://evil.example")[0] == 403
    assert ask(url + "/api/state", Host="evil.example")[0] == 403
    assert ask(url + "/api/say", {"text": "x"}, **{"Content-Type": "text/plain"})[0] == 403
    assert a.chat == []


def test_without_a_model_it_says_how_to_get_one(root, monkeypatch, capsys):
    monkeypatch.setattr(llm, "get_secret", lambda name: (None, None))
    monkeypatch.setattr(llm, "get_config", lambda name, default=None: "")
    monkeypatch.setattr(llm, "USUAL", {"local": ("http://127.0.0.1:9/v1",), "ollama": ("http://127.0.0.1:9",)})
    model, missing = llm.choose()
    assert model is None and "ollama" in missing and "--connect" in missing and "gemini" in missing
    assert asst.Assistant(None, root).view()["ready"] is False and llm.available() == []
    assert asst.main(["--check"]) == 1 and "no language model" in capsys.readouterr().out
    assert asst.main(["--list"]) == 1
