"""The scene assistant: say in your own words what experiment you want, answer a few questions, and get an experiment
file that the simulator can run.

    python -m coupledcarla.assistant                     # the page, http://127.0.0.1:8795/
    python -m coupledcarla.assistant --check             # is everything there: maps, a language model?
    python -m coupledcarla.assistant --list              # the language models that can be used now
    python -m coupledcarla.assistant --connect gemini    # ask for a key or an address, try it and keep it
    python -m coupledcarla.assistant --test              # does the model answer, and can it use tools?
    python -m coupledcarla.assistant --model ollama:qwen3.8:27b

A language model leads the conversation: one on this computer or in the lab (Ollama, vLLM, LM Studio, llama.cpp), or
Claude, OpenAI, Gemini, Mistral or OpenRouter with a key (llm.py). It writes no code and no files: it can only
use the actions in TOOLS, which build the scene with scenebuilder.py, look at a picture of it from above and run the
experiment checks. It never gives coordinates, only a street, metres along it and a side. The person sees the same
picture, can undo, and saves the experiment themselves.

What the model gets: the conversation, the names of the maps and streets, and the pictures of the scene. Never
participants' data or anything from logs/. With a model on this computer nothing leaves it; the page always says where
it goes. Without --model it takes the model chosen on the page last time (`assistant_model` of the project's `config`),
else the first model it finds.
"""
import argparse
import getpass
import json
import threading
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

from . import llm, maporder
from . import scenebuilder as sb
from .settings import set_config

PAGE = Path(__file__).resolve().parent / "data" / "assistant.html"
PORT = 8795
EFFORT = "medium"
MAX_ROUNDS = 40                      # requests to the model for one message of the person
PROMPT = """\
You help researchers set up experiments in Coupled CARLA, a driving simulator for human-factors research in real
places. The people you talk to know their research question but not the simulator, and often no programming. You build
the scene with your tools while you talk; they see it on a map beside the chat and save it themselves.

How to work
- Find out what the study needs: the place, who takes part (someone crossing, someone driving, a passenger in a
  self-driving car, someone who steers a ship, rides on one or flies a drone), what happens, and what is compared. Ask about one or two things at a time, in plain words, and
  only what changes the scene. With each question call suggest_answers so they can click a reply.
- As soon as you know the place and the main event, build a first version and improve it from there. People find it
  easier to react to a scene than to describe one.
- Choices that decide what the study can show are the researcher's: what is compared, how often, how many trials, what
  participants are asked to do. Suggest a value and say why, but ask. Decide the rest yourself (which street, exact
  distances, colours) and record every such choice with set_assumptions. Keep that list true: send it again whenever
  a change makes a line of it wrong.
- Positions: a road id from find_roads is one direction of a street between two junctions. at_m is metres along it in
  that driving direction; left and right are seen in that direction. Never invent a road id. For a car from the other
  side use the stretch's other_direction, where the same spot is at (length_m - at_m).
- A self-driving car starts standing still and accelerates. For a car that should meet a person, give both the same
  road and at_m, and set before_m so that the car arrives at a useful moment; the meetings in the scene tell when each
  gets there. For a participant who crosses, allow about 8 to 15 seconds before the car arrives. A car that stops for
  people starts to brake, and shows its yielding message, about 35 metres before a waiting participant at 30 km/h.
- After building or changing the layout, call show_picture and look: is each car on the intended street, does it come
  from the intended side, is the person at the right kerb? Then call check_experiment, and fix errors before you tell
  the person that the scene is ready. Add only what was asked for or agreed on. Mention a warning only when it matters to them.
- About a place say only what place_facts and find_roads say: whether cars drive one way or both ways, marked crossings,
  distances. Never guess these, and do not repeat them in set_assumptions: the page and the file show place_facts.
- Ships sail on the fairways that find_fairways gives; on a map without one there is no water for them. A ship under way
  needs minutes, not seconds: trials with ships last about 300 seconds. ship_encounters tells how near two ships come when
  nobody acts; for a study in which somebody must act, let them come within about 100 m, 100 to 200 seconds from the start.
- When no ready map is the place they want, look it up with find_place, ask which result they mean if it is not clear, and
  call order_map. Prefer a result marked prepared (our own ports, straits, canals and cities; ports, straits and canals come
  with water of known depth and lanes for ships) when it is the place they mean. This only puts the
  order on the page: they start it with a button, it takes minutes, and you are told when it is ready. Do not say that it is being built before you are told.
- When a wish does not fit the street that was agreed on, say so and ask before you move the scene to another street.

What this version can do: maps that are built and ordering new ones, self-driving cars that keep to one speed and may
stop for people, their message displays, people who cross, walk or stand, participants on foot, driving, or as passengers,
ships on a fairway or across it (steered by a participant or not) and passengers on their decks, drones that hover, patrol,
deliver or fly as a swarm and a participant who flies one, surrounding traffic (cars, buses and cyclists together, as a
level), weather, and comparing conditions. It cannot yet place single cyclists or objects, make a digital twin or 3D
models, or start the simulator. If something is asked that you cannot do, say so plainly, and offer the nearest thing you
can do; never pretend that it is in the scene.

Write short, friendly messages in plain text without markdown, in the language the person uses. Avoid file and
programming terms; talk about streets, seconds and metres, not road ids or tool names. When the scene is ready, sum it
up in a few sentences, name the assumptions worth checking, and say that they can press Save."""

_ID = {"type": "string", "description": "a short name: small letters, digits and _, e.g. av1, pedestrian"}
_ROAD = {"type": "string", "description": "a road id from find_roads"}
_AT = {"type": "number", "minimum": 0, "description": "metres along that road, in its driving direction"}
_BUTTON = {"type": "string", "description": "what holding a button means, shown to the participant, "
                                            "e.g. Hold while you feel safe to cross"}
_SLIDER = {"type": "string", "description": "the question of a 0-100 slider, e.g. How safe do you feel?"}
_WEATHER = {"type": "string", "enum": list(sb.WEATHERS)}
_CAR = {
    "road": _ROAD, "at_m": dict(_AT, description="the point the car should pass, metres along that road"),
    "before_m": {"type": "number", "minimum": 0, "maximum": 1500,
                 "description": "it starts this far before the point (default 100)"},
    "after_m": {"type": "number", "minimum": 5, "maximum": 1500,
                "description": "it drives on this far after the point (default 100)"},
    "speed_kmh": {"type": "number", "minimum": 1, "maximum": 130},
    "yields": {"type": "boolean", "description": "stops for people on its way, and already for a "
               "participant who waits at the kerb to cross (default true)"},
    "ehmi": {"type": "string", "enum": ["off", "auto"],
             "description": "its message display: auto shows the yielding message while it stops for someone and the "
                            "driving message otherwise (default off)"},
    "ehmi_slots": {"type": "array", "items": {"type": "string", "enum": list(sb.SLOTS)},
                   "description": "where it shows messages: front (default), rear, roof, road (projected ahead), "
                                  "eyes (eyes that follow the pedestrian)"},
    "vehicle": {"type": "string", "enum": list(sb.VEHICLES)}, "colour": {"type": "string", "enum": list(sb.COLOURS)}}
_PERSON = {
    "road": _ROAD, "at_m": _AT,
    "side": {"type": "string", "enum": ["left", "right"], "description": "the kerb they start at"},
    "action": {"type": "string", "enum": ["cross", "walk", "stand"]},
    "takes_part": {"type": "boolean", "description": "true: a real participant plays this person; false: an animated "
                                                     "person"},
    "start_s": {"type": "number", "minimum": 0, "description": "when an animated person starts (seconds; default 5); "
                                                                   "for a participant only the test robot's start"},
    "speed_ms": {"type": "number", "minimum": 0.3, "maximum": 4, "description": "walking speed, default 1.4"},
    "walk_m": {"type": "number", "description": "for walk: how far along the road; negative is against its direction"},
    "looks_at": {"type": "string", "description": "for a participant: the id of the car the test robot looks at"},
    "button": _BUTTON, "slider": _SLIDER}
_DRIVER = {"road": _ROAD, "at_m": _AT, "controls": {"type": "string", "enum": ["wheel", "keyboard", "gamepad"]},
           "vehicle": {"type": "string", "enum": list(sb.VEHICLES)}, "button": _BUTTON, "slider": _SLIDER}
_PASSENGER = {"car": {"type": "string", "description": "the id of the self-driving car, or of the ship on whose deck they "
                                                         "stand"},
              "sets_messages": {"type": "boolean", "description": "true: the passenger chooses the car's messages"},
              "button": _BUTTON, "slider": _SLIDER}

_WATER = {"give_way": {"type": "boolean", "description": "ships that nobody steers keep clear by the collision rules "
                                                             "(COLREGs); false: they keep their course"},
          "ships_know": {"type": "string", "enum": list(sb.SHIPS_KNOW),
                         "description": "what ships know of each other: only what they see; where others will go, as every "
                                        "ship sends its planned track (also shown on a participant's radar); or that, and a "
                                        "ship without room asks the other to act too"}}
_SHIP = {
    "kind": {"type": "string", "enum": list(sb.HULLS), "description": "a small boat has no deck for passengers; a "
             "sailing yacht goes as the wind lets her and she and a rowing boat (at most 5 knots) are not steered by a "
             "participant"},
    "fairway": {"type": "string", "description": "an id from find_fairways"},
    "towards": {"type": "string", "description": "the direction she sails, one of the fairway's directions (or "
                                                 "directions_across when she crosses)"},
    "at_m": {"type": "number", "minimum": 0, "description": "where she starts: metres along the fairway in her own direction, "
             "0 (the default) is where she enters it, for every ship; when she crosses: where, metres along it in its first direction"},
    "speed_kn": {"type": "number", "minimum": 1, "maximum": 25, "description": "knots, default 7"},
    "start_s": {"type": "number", "minimum": 0, "description": "she appears after so many seconds (default 0)"},
    "crosses": {"type": "boolean", "description": "true: from shore to shore over the fairway, as a ferry"},
    "takes_part": {"type": "boolean", "description": "true: a real participant steers her"},
    "controls": {"type": "string", "enum": ["keyboard", "gamepad"]},
    "view": {"type": "string", "enum": [v for v in sb.SHIP_VIEWS if v != "deck"]}, "button": _BUTTON, "slider": _SLIDER}
_DRONE = {
    "does": {"type": "string", "enum": list(sb.DRONES), "description": "for a participant's own drone: hovers"},
    "road": _ROAD, "at_m": _AT,
    "radius_m": {"type": "number", "minimum": 20, "maximum": 1000, "description": "how far they go from there (default 150)"},
    "count": {"type": "integer", "minimum": 1, "maximum": 60, "description": "how many drones (default 1)"},
    "height_m": {"type": "number", "minimum": 5, "maximum": 120, "description": "only for hovers: metres above the ground"},
    "start_s": {"type": "number", "minimum": 0},
    "takes_part": {"type": "boolean", "description": "true: a real participant flies it, taking off at the kerb there"},
    "controls": {"type": "string", "enum": ["gamepad", "keyboard", "rc"]},
    "view": {"type": "string", "enum": list(sb.DRONE_VIEWS)}, "button": _BUTTON, "slider": _SLIDER}


def _tool(name, text, props=None, required=()):
    return {"name": name, "description": text,
            "input_schema": {"type": "object", "properties": props or {}, "required": list(required),
                             "additionalProperties": False}}


def _any(*tables):
    """One property table for change_item: where two kinds of items share a name (view, start_s), what either allows."""
    out = {"id": _ID}
    for t in tables:
        for k, v in t.items():
            if k in out and out[k] != v:
                v = {**v, **({"enum": list(dict.fromkeys(out[k]["enum"] + v["enum"]))} if "enum" in v else {})}
                if "minimum" in v and "minimum" in out[k]:
                    v["minimum"] = min(v["minimum"], out[k]["minimum"])
                if "maximum" in v and "maximum" in out[k]:
                    v["maximum"] = max(v["maximum"], out[k]["maximum"])
                else:
                    v.pop("maximum", None)
                v.pop("description", None)
            out[k] = v
    return out


CHANGES = _any(_CAR, _PERSON, _DRIVER, _PASSENGER, _SHIP, _DRONE)
TOOLS = [
    _tool("list_maps", "The places that are ready to use, with their map names."),
    _tool("choose_map", "Choose the place. Choosing another one later removes everything placed so far.",
          {"map": {"type": "string"}}, ["map"]),
    _tool("find_place", "Look up a place that has no map yet, by name or address, to order a map of it.",
          {"query": {"type": "string"}}, ["query"]),
    _tool("order_map", "Put the order for a new map on the page. The person starts it there; you are told when it is ready.",
          {"number": {"type": "integer", "minimum": 1, "description": "the number of the place in find_place's results"},
           "size": {"type": "string", "enum": list(maporder.SIZES), "description": "medium (1.4 km across) suits most "
                                                                                   "studies"},
           "name": {"type": "string", "description": "a short name for the map, e.g. Zadar harbour"}}, ["number"]),
    _tool("find_fairways", "Where ships can sail on the chosen map: straight stretches of open water with their length, "
                           "width and directions."),
    _tool("find_roads", "Stretches of street on the chosen map: by street name, by a landmark (a station, a shop; "
                        "gives the streets nearest to it), or without a query the longest streets. Each stretch runs "
                        "between two junctions and has its length, lanes, speed limit, marked crossings and the "
                        "streets at its ends.",
          {"query": {"type": "string"}, "min_length_m": {"type": "number", "minimum": 0},
           "two_way": {"type": "boolean", "description": "true: only two-way streets, false: only one-way"}}),
    _tool("add_car", "Put a self-driving car in the scene, driving through a point on a road and straight on at "
                     "junctions.", {"id": _ID, **_CAR}, ["id", "road", "at_m"]),
    _tool("add_person", "Put a person at the kerb: an animated one, or the participant's place on foot.",
          {"id": _ID, **_PERSON}, ["id", "road", "at_m", "side", "action"]),
    _tool("add_driver", "Add a participant who drives a car themself.", {"id": _ID, **_DRIVER}, ["id", "road", "at_m"]),
    _tool("add_ship", "Put a ship on a fairway, sailing by itself or steered by a participant.", {"id": _ID, **_SHIP},
          ["id", "kind", "fairway", "towards"]),
    _tool("add_drone", "Put drones over a place on a street, or a participant's own drone.", {"id": _ID, **_DRONE},
          ["id", "does", "road", "at_m"]),
    _tool("set_water", "How all ships behave that nobody steers.", _WATER),
    _tool("add_passenger", "Add a participant who rides in one of the self-driving cars or stands on a ship's deck.",
          {"id": _ID, **_PASSENGER}, ["id", "car"]),
    _tool("change_item", "Change some properties of something that is in the scene; the "
                         "others stay as they are.",
          CHANGES, ["id"]),
    _tool("remove_item", "Take something out of the scene.", {"id": _ID}, ["id"]),
    _tool("set_traffic", "The ordinary traffic around the scene, " + "; ".join(
        f"{k}: {c} cars, {b} cyclists and {u} buses an hour" for k, (c, b, u) in sb.TRAFFIC.items() if c) + \
        ". New scenes have none, which keeps trials alike.",
          {"level": {"type": "string", "enum": list(sb.TRAFFIC)},
           "pedestrians": {"type": "string", "description": "passers-by near the participants: a number from 0 to 80, or "
                                                              "auto for as many as the real place has"},
           "robots": {"type": "integer", "minimum": 0, "maximum": 12, "description": "delivery robots on the pavements near "
                      "the participants, which cross streets and show their state on a small display (default 0)"},
           "e_scooters": {"type": "number", "minimum": 0, "maximum": 1, "description": "the share of the cyclists who ride "
                          "an e-scooter instead (default 0); needs a level with cyclists"}},
          ["level"]),
    _tool("set_weather", "The weather and light of the whole experiment (a condition can have its own).",
          {"weather": _WEATHER}, ["weather"]),
    _tool("set_messages", "The words on the cars' displays, at most 24 characters each, shown in capitals. "
                          "driving and yielding are shown by a car with ehmi auto; go only when a passenger chooses it.",
          {k: {"type": "string"} for k in sb.EHMI}),
    _tool("set_trials", "How long a trial lasts and what is compared. Every participant gets every condition, "
                        "`repeats` times each. This replaces the earlier trials and conditions.",
          {"duration_s": {"type": "number", "minimum": 5, "maximum": 3600},
           "conditions": {"type": "array", "items": {
               "type": "object", "additionalProperties": False, "required": ["name"],
               "properties": {"name": _ID, "weather": _WEATHER, **_WATER, "changes": {"type": "array", "items": {
                   "type": "object", "additionalProperties": False, "required": ["car"],
                   "properties": {"car": {"type": "string"}, "ehmi": _CAR["ehmi"], "yields": _CAR["yields"],
                                  "speed_kmh": _CAR["speed_kmh"]}}}}}},
           "repeats": {"type": "integer", "minimum": 1, "maximum": 50},
           "order": {"type": "string", "enum": ["latin", "random", "none"],
                     "description": "latin: balanced across participants (default)"}}, ["duration_s"]),
    _tool("describe_study", "Name the experiment (used for its file), with a title and the research question.",
          {"name": _ID, "title": {"type": "string"}, "question": {"type": "string"}}, ["name", "title"]),
    _tool("set_assumptions", "The complete list of choices you made for the researcher, one short sentence each. They "
                             "see it next to the scene. Replaces the earlier list.",
          {"items": {"type": "array", "items": {"type": "string"}}}, ["items"]),
    _tool("get_scene", "Everything in the scene now, and when cars and crossing people meet."),
    _tool("show_picture", "Look at the scene from above. scene: around the people and cars; map: the whole map.",
          {"view": {"type": "string", "enum": ["scene", "map"]}}),
    _tool("check_experiment", "Check the experiment as the simulator would before a run. Errors must be fixed."),
    _tool("suggest_answers", "Two to four short replies the person can click, for the question in your message.",
          {"answers": {"type": "array", "items": {"type": "string"}}}, ["answers"]),
]
SCHEMAS = {t["name"]: t["input_schema"] for t in TOOLS}
DOING = {"list_maps": "Looking at the places", "choose_map": "Opening the map", "find_roads": "Looking for streets",
         "add_car": "Adding a car", "add_person": "Adding a person", "add_driver": "Adding a driver",
         "add_passenger": "Adding a passenger", "add_ship": "Adding a ship", "add_drone": "Adding a drone",
         "find_fairways": "Looking at the water", "set_water": "Setting how ships behave",
         "find_place": "Looking the place up", "order_map": "Preparing the order", "change_item": "Changing the scene", "remove_item": "Removing something",
         "set_traffic": "Setting the traffic", "set_weather": "Setting the weather",
         "set_messages": "Setting the messages", "set_trials": "Setting up the trials",
         "show_picture": "Looking at the scene", "check_experiment": "Checking the experiment"}
TYPES = {"string": str, "boolean": bool, "array": list, "object": dict, "integer": int, "number": (int, float)}


def mend(value, schema):
    """A tool input with the slips that smaller models make put right where there is one reading only: a number or true
    written as text, a list or object written as JSON text, null for a property left out. The rest is for problem()."""
    kinds = schema["type"] if isinstance(schema["type"], list) else [schema["type"]]
    if isinstance(value, str) and "string" not in kinds:
        try:
            got = json.loads(value.strip().lower() if "boolean" in kinds else value)
        except ValueError:
            return value
        value = got if any(isinstance(got, TYPES[k]) and (k == "boolean" or not isinstance(got, bool))
                           for k in kinds) else value
    if kinds == ["string"] and isinstance(value, (int, float)) and not isinstance(value, bool):
        value = f"{value:g}"
    if kinds == ["integer"] and isinstance(value, float) and value.is_integer():
        value = int(value)
    if isinstance(value, dict) and "properties" in schema:
        return {k: mend(v, schema["properties"][k]) if k in schema["properties"] else v for k, v in value.items()
                if v is not None or k not in schema["properties"]}
    if isinstance(value, list) and "items" in schema:
        return [mend(v, schema["items"]) for v in value]
    return value


def problem(value, schema, where=""):
    """What is wrong with a tool input against its schema (the parts of JSON Schema that TOOLS uses), or None."""
    kinds = schema["type"] if isinstance(schema["type"], list) else [schema["type"]]
    if not any(isinstance(value, TYPES[k]) and (k == "boolean" or not isinstance(value, bool)) for k in kinds):
        return f"{where or 'the input'} must be {' or '.join(kinds)}"
    if "enum" in schema and value not in schema["enum"]:
        return f"{where} must be one of: {', '.join(schema['enum'])}"
    if isinstance(value, (int, float)) and not isinstance(value, bool):
        if not schema.get("minimum", value) <= value <= schema.get("maximum", value):     # also refuses NaN
            return f"{where} must be between {schema.get('minimum', 'any')} and {schema.get('maximum', 'any')}"
    if isinstance(value, dict):
        for k in schema.get("required", []):
            if k not in value:
                return f"{where + ': ' if where else ''}{k} is missing"
        for k, v in value.items():
            if k not in schema["properties"]:
                return f"{where + ': ' if where else ''}there is no {k!r} here"
            bad = problem(v, schema["properties"][k], k)
            if bad:
                return bad
    if isinstance(value, list):
        for i, v in enumerate(value):
            bad = problem(v, schema["items"], f"{where}[{i}]")
            if bad:
                return bad
    return None


class Assistant:
    """One conversation about one scene. `model` is one of llm.py's (or a stand-in in the tests), or None."""

    def __init__(self, model=None, root=sb.ROOT):
        self.model, self.root = model, root
        self.lock = threading.RLock()            # the scene: the page reads it while the model works
        self.reset()

    def reset(self):
        self.scene = sb.Builder(self.root)
        self.messages = []                       # llm.py's plain form; only ever added to
        self.chat = []                           # what the page shows: {who, text}
        self.answers, self.doing, self.busy = [], "", False
        self.notes, self.undo_to = [], []
        if getattr(self, "maps", None) is None or self.maps.view()["state"] != "building":
            self.maps = maporder.MapOrder()      # a map that is being built goes on being built
        self.cost, self.cost_known = 0.0, True

    # -- the tools

    def run_tool(self, name, args):
        """(text for the model, a picture as PNG or None, is it an error)."""
        if name not in SCHEMAS:
            return f"there is no tool {name!r}; there are: {', '.join(SCHEMAS)}", None, True
        if args is None:
            return "the input was not valid JSON; send it again", None, True
        args = mend(args, SCHEMAS[name])
        bad = problem(args, SCHEMAS[name])
        if bad:
            return bad, None, True
        self.doing = DOING.get(name, self.doing)
        try:
            with self.lock:
                got = getattr(self, "_" + name)(**args)
        except sb.SceneError as e:
            return str(e), None, True
        if isinstance(got, bytes):
            if not self.model.vision:
                return "You cannot see pictures. Check the layout with get_scene and check_experiment instead; the " \
                       "person does see the picture.", None, False
            return "Blue: self-driving cars and their way, starting at the dot. Orange: participants. Green: animated " \
                   "people. Purple: ships, to scale, and their way. Teal: drones. Dashed: where they walk or sail.", got, False
        return got if isinstance(got, str) else json.dumps(got, ensure_ascii=False), None, False

    def _list_maps(self):
        return self.scene.maps() or "No map is built yet. Order one: find_place, then order_map."

    def _find_place(self, query):
        try:
            return self.maps.find(query)
        except ValueError as e:
            raise sb.SceneError(str(e)) from None

    def _order_map(self, number, size="medium", name=None):
        try:
            o = self.maps.propose(number, size, name)
        except ValueError as e:
            raise sb.SceneError(str(e)) from None
        return {"on_the_page": o, "now": "ask the person to look at the order and press Build this map"}

    def build_map(self, go=True):
        """The person's answer to the order on the page."""
        with self.lock:
            if not go:
                self.notes.append("The person does not want the new map that you ordered")
                return self.maps.cancel()

        def done(name, problem):
            with self.lock:
                self.notes.append(f"The new map {name} is ready: choose it with choose_map" if name else
                                  f"The new map could not be built: {problem}")
                self.chat.append({"who": "note", "text": "The new map is ready. Say how to go on." if name else
                                  f"The map could not be built. {problem}"})
        return self.maps.start(done)

    def _find_fairways(self):
        self.scene.need_map()
        return self.scene.waterways().describe() or "This map has no open water of 500 m or more: ships cannot sail here."

    def _choose_map(self, map):  # noqa: A002 - the tool's own word
        dropped = self.scene.choose_map(map)
        s = self.scene.streets
        return {"chosen": map, "drives_on_the_left": s.lefthand, "removed": dropped or [],
                "landmarks": sorted({m[0] for m in s.landmarks})[:40], "longest_streets": s.find(limit=6)[0],
                "fairways_for_ships": self.scene.waterways().describe()}

    def _find_roads(self, query="", min_length_m=60.0, two_way=None):
        roads, by = self.scene.find_roads(query, min_length_m, two_way)
        return {"found_by": by, "roads": roads}

    def _placed(self, item):
        s = self.scene.summary()
        return {"done": item, "now": next((s[k][item] for k in sb.SECTIONS if item in s[k]), None), "meetings": s["meetings"],
                **({"ship_encounters": s["ship_encounters"]} if s.get("ship_encounters") else {}),
                "place_facts": s["place_facts"]}

    def _add(self, fn, args):
        item = args.pop("id")
        fn(item, **args)
        return self._placed(item)

    def _add_car(self, **a):
        return self._add(self.scene.add_car, a)

    def _add_person(self, **a):
        return self._add(self.scene.add_person, a)

    def _add_driver(self, **a):
        return self._add(self.scene.add_driver, a)

    def _add_passenger(self, **a):
        return self._add(self.scene.add_passenger, a)

    def _add_ship(self, **a):
        return self._add(self.scene.add_ship, a)

    def _add_drone(self, **a):
        return self._add(self.scene.add_drone, a)

    def _set_water(self, **a):
        self.scene.set_water(**a)
        return "done"

    def _change_item(self, **a):
        return self._add(self.scene.change_item, a)

    def _remove_item(self, id):  # noqa: A002
        return {"removed": [id] + self.scene.remove_item(id)}

    def _set_traffic(self, level, pedestrians=0):
        if isinstance(pedestrians, str) and pedestrians.isdigit():
            pedestrians = int(pedestrians)
        self.scene.set_traffic(level, pedestrians)
        return "done"

    def _set_weather(self, weather):
        self.scene.set_weather(weather)
        return "done"

    def _set_messages(self, **texts):
        self.scene.set_messages(**texts)
        return "done"

    def _set_trials(self, **a):
        self.scene.set_trials(**a)
        t = self.scene.state["trials"]
        n = max(1, len(t["conditions"])) * t["repeats"]
        return {"trials_per_participant": n, "minutes_per_participant": round(n * t["duration_s"] / 60, 1)}

    def _describe_study(self, name, title, question=""):
        self.scene.describe_study(name, title, question)
        return "done"

    def _set_assumptions(self, items):
        self.scene.set_assumptions(items)
        return "done"

    def _get_scene(self):
        return self.scene.summary()

    def _show_picture(self, view="scene"):
        return self.scene.picture(view)

    def _check_experiment(self):
        got = [{"level": lv, "where": w, "message": m} for lv, w, m in self.scene.check()]
        return {"errors": [g for g in got if g["level"] == "error"],
                "warnings": [g for g in got if g["level"] != "error"], "place_facts": self.scene.place_facts()}

    def _suggest_answers(self, answers):
        self.answers = [" ".join(a.split())[:80] for a in answers if a.strip()][:4]
        return "shown under your message"

    # -- the conversation

    def use(self, model):
        """Another language model from now on; the conversation and the scene stay."""
        with self.lock:
            if self.busy:
                return False
            self.model = model
            return True

    def say(self, text):
        """The person's message: runs the model and its tools until it answers."""
        text = str(text).strip()[:8000]
        with self.lock:
            if self.busy or not text:
                return False
            self.busy, self.doing, self.answers = True, "Thinking", []
            self.chat.append({"who": "you", "text": text})
            note = "".join(f"[{n}]\n" for n in self.notes)
            self.notes = []
            self.messages.append({"role": "user", "text": note + text})
            self.undo_to.append(self.scene.version_mark())
        try:
            self._loop()
        except llm.Problem as e:
            self.chat.append({"who": "problem", "text": str(e)})
        except Exception as e:  # noqa: BLE001 - said on the page in plain words
            self.chat.append({"who": "problem", "text": f"Something went wrong ({type(e).__name__}: {e}). The scene is "
                                                        f"still there; send your message again."})
        finally:
            with self.lock:
                if self.undo_to and self.undo_to[-1] == self.scene.version_mark():
                    self.undo_to.pop()           # this message changed nothing
                self.busy, self.doing = False, ""
        return True

    def _loop(self):
        said = ""
        for _ in range(MAX_ROUNDS):
            got = self.model.ask(PROMPT, TOOLS, self.messages)
            if got.stop == "done" and not got.text and said:      # everything was said before the last tool call
                got.text, got.raw = said, None
                self.chat.pop()                                    # shown again as the answer
            if got.cost is None:
                self.cost_known = False
            else:
                self.cost += got.cost
            if got.stop not in ("done", "calls") or not (got.calls or got.text):
                # an unfinished or refused reply is not kept: its tool calls may be cut off
                self.chat.append({"who": "problem", "text": {
                    "refusal": "The model declined to answer this. Try to put it differently.",
                    "length": "The answer became too long and was stopped. Ask for one thing at a time.",
                    "done": "The model gave an empty answer. Send that again, or choose another model."}.get(
                        got.stop, f"The model stopped early ({got.stop}). Please send that again.")})
                return
            self.messages.append({"role": "assistant", "text": got.text, "calls": got.calls, "by": self.model.by,
                                  "raw": got.raw})
            if got.stop == "done":
                self.chat.append({"who": "assistant", "text": got.text})
                return
            if got.text:                         # said before a tool call: a note, or already the answer
                said = got.text
                answer = any(c.name == "suggest_answers" for c in got.calls)
                self.chat.append({"who": "assistant" if answer else "note", "text": got.text})
            results = []
            for c in got.calls:
                text, png, bad = self.run_tool(c.name, c.input)
                results.append({"id": c.id, "name": c.name, "text": text, "png": png, "error": bad})
            self.messages.append({"role": "tools", "results": results})
            self.doing = "Thinking"
        self.chat.append({"who": "problem", "text": "This took very many steps, so I stopped here. Look at the scene "
                                                    "and say how to go on."})

    # -- the page's own buttons

    def undo(self):
        with self.lock:
            if self.busy or not self.undo_to:
                return False
            ok = self.scene.undo(self.undo_to.pop())
            if ok:
                self.notes.append("The person pressed Undo: everything you changed in your last turn is undone, "
                                  "also what they may want to keep. Look at it with get_scene before you change it")
            return ok

    def save(self):
        with self.lock:
            if self.busy:
                raise sb.SceneError("wait until the assistant is ready")
            errors = [f"{w}: {m}" for lv, w, m in self.scene.check() if lv == "error"]
            path = self.scene.save()
            rel = path.relative_to(self.scene.root).as_posix()
            seats = [f"python -m coupledcarla.station --role {p['role']}"
                     + ("" if p.get("input", "keyboard") == "keyboard" else f" --input {p['input']}")
                     for p in self.scene.document()["participants"] if p.get("station")]
            return {"file": rel, "stations": seats, "errors": errors, "check": f"python -m coupledcarla.validate {rel}",
                    "try": f"python -m coupledcarla.run {rel} --local", "run": f"python -m coupledcarla.run {rel} --participant 1"}

    def view(self):
        """Everything the page shows."""
        with self.lock:
            return {"chat": list(self.chat), "answers": [] if self.busy else self.answers, "busy": self.busy,
                    "doing": self.doing, "scene": self.scene.summary(), "version": self.scene.version,
                    "can_undo": bool(self.undo_to) and not self.busy, "cost": round(self.cost, 2),
                    "cost_known": self.cost_known, "ready": self.model is not None,
                    "model": self.model and self.model.by, "goes_to": self.model and llm.goes_to(self.model),
                    "maps": len(self.scene.maps()) if not self.chat else None, "map_order": self.maps.view()}


def make_handler(assistant, port, missing=None, effort=EFFORT):
    allowed = {f"127.0.0.1:{port}", f"localhost:{port}"}
    if missing and missing.startswith(llm.NONE):
        missing = None                               # the page says it with a button

    def models(path, req):
        """The Models window: (ok, body)."""
        if assistant.busy:
            return False, {"error": "The assistant is still working."}
        try:
            if path == "/api/forget":
                service = str(req.get("service", ""))
                llm.forget(service)
                if assistant.model is not None and assistant.model.service == service:
                    assistant.use(None)
                return True, {"ok": True}
            if path == "/api/connect":
                m, took = llm.attach(*(str(req.get(k) or "") for k in ("service", "key", "address")), effort=effort)
            else:
                m, took = llm.connect(str(req.get("id", "")), effort), None
                set_config("assistant_model", m.by)
        except llm.Problem as e:
            return False, {"error": str(e)}
        except (OSError, SystemExit) as e:           # the files cannot be written, or are not JSON
            return False, {"error": f"config or secret cannot be used: {e}"}
        if not assistant.use(m):
            return False, {"error": "The assistant is still working."}
        return True, {"ok": True, "model": m.by, "took_s": took and round(took, 1)}

    class Handler(BaseHTTPRequestHandler):
        server_version = "coupled-carla-assistant"

        def log_message(self, *a):
            pass

        def _send(self, code, body, kind="application/json"):
            data = body if isinstance(body, bytes) else json.dumps(body, ensure_ascii=False).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("X-Frame-Options", "DENY")
            self.end_headers()
            self.wfile.write(data)

        def _host_ok(self):
            return self.headers.get("Host", "") in allowed       # DNS rebinding: only our own address

        def do_GET(self):  # noqa: N802
            if not self._host_ok():
                return self._send(403, {"error": "forbidden"})
            u = urlparse(self.path)
            if u.path in ("/", "/index.html"):
                return self._send(200, PAGE.read_bytes(), "text/html; charset=utf-8")
            if u.path == "/api/state":
                return self._send(200, dict(assistant.view(), missing=missing))
            if u.path == "/api/models":
                return self._send(200, llm.available())
            if u.path == "/api/services":
                return self._send(200, llm.services())
            if u.path == "/api/picture.png":
                view = parse_qs(u.query).get("view", ["scene"])[0]
                try:
                    with assistant.lock:
                        png = assistant.scene.picture("map" if view == "map" else "scene")
                    return self._send(200, png, "image/png")
                except sb.SceneError as e:
                    return self._send(404, {"error": str(e)})
            return self._send(404, {"error": "not found"})

        def do_POST(self):  # noqa: N802
            origin = self.headers.get("Origin")
            if not self._host_ok() or (origin and origin.split("//", 1)[-1] not in allowed) or \
                    not self.headers.get("Content-Type", "").startswith("application/json"):
                return self._send(403, {"error": "forbidden"})
            try:
                n = min(int(self.headers.get("Content-Length") or 0), 100_000)
                req = json.loads(self.rfile.read(n) or b"{}")
                if not isinstance(req, dict):
                    raise ValueError("not an object")
            except ValueError:
                return self._send(400, {"error": "bad request"})
            path = urlparse(self.path).path
            if path == "/api/say":
                if assistant.model is None:
                    return self._send(409, {"error": missing or "Connect a language model first: press Models."})
                if assistant.busy:
                    return self._send(409, {"error": "The assistant is still working."})
                threading.Thread(target=assistant.say, args=(req.get("text", ""),), daemon=True).start()
                return self._send(200, {"ok": True})
            if path in ("/api/model", "/api/connect", "/api/forget"):
                ok, body = models(path, req)
                return self._send(200 if ok else 409, body)
            if path == "/api/map":
                return self._send(200, {"ok": assistant.build_map(req.get("go") is True)})
            if path == "/api/undo":
                return self._send(200, {"ok": assistant.undo()})
            if path == "/api/save":
                try:
                    return self._send(200, assistant.save())
                except sb.SceneError as e:
                    return self._send(409, {"error": str(e)})
            if path == "/api/new":
                with assistant.lock:
                    if assistant.busy:
                        return self._send(409, {"error": "The assistant is still working."})
                    assistant.reset()
                return self._send(200, {"ok": True})
            return self._send(404, {"error": "not found"})

    return Handler


def serve(assistant, port=PORT, open_browser=True, missing=None, effort=EFFORT):
    for p in range(port, port + 20):
        try:
            httpd = ThreadingHTTPServer(("127.0.0.1", p), make_handler(assistant, p, missing, effort))
            break
        except OSError:
            continue
    else:
        print(f"No free port between {port} and {port + 19}.")
        return 1
    url = f"http://127.0.0.1:{p}/"
    print(f"The scene assistant is open at {url} (only on this computer). Ctrl+C here stops it.")
    if missing:
        print(missing)
    if open_browser:
        threading.Timer(0.8, lambda: webbrowser.open(url)).start()
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print("\nStopped.")
    finally:
        httpd.server_close()
    return 0


def connect(service, effort=EFFORT):
    """--connect: asks in the terminal for the key (not shown) or the address, tries it and keeps it."""
    s = llm.SERVICES.get(service)
    if s is None:
        print(f"{service}: one of {', '.join(llm.SERVICES)}")
        return 1
    key = address = ""
    if s.get("key"):
        print(f"{s['name']}: get a key at {llm.HOW[s['key']]}. {llm.HINTS[service]}")
        key = getpass.getpass("Paste the key (nothing is shown; Enter alone tries the one that is kept): ")
    else:
        address = input(f"Address (Enter alone: {llm.get_config(s['config'], '') or llm.USUAL[service][0]}): ")
        if service == "local":
            key = getpass.getpass("Its key, if it wants one (nothing is shown): ")
    print("Trying it; a model on your own computer may first have to load ...")
    try:
        m, took = llm.attach(service, key, address, effort=effort)
    except llm.Problem as e:
        print(f"{e} Nothing was kept.")
        return 1
    print(f"{m.by} works ({took:.1f} s) and is the assistant's model from now on. What you type goes to "
          f"{llm.goes_to(m) or 'nobody: it stays on this computer'}.")
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0], formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("--port", type=int, default=PORT)
    ap.add_argument("--no-browser", action="store_true", help="do not open a browser")
    ap.add_argument("--model", help="service:model, e.g. ollama:qwen3.8:27b, local, claude, openai (default: "
                                     "assistant_model in config, else the first there is)")
    ap.add_argument("--effort", default=EFFORT, choices=("low", "medium", "high", "xhigh", "max"),
                    help="how long Claude or OpenAI thinks (default medium)")
    ap.add_argument("--list", action="store_true", help="the language models that can be used now, then stop")
    ap.add_argument("--check", action="store_true", help="say what is there and what is missing, then stop")
    ap.add_argument("--connect", metavar="SERVICE", help="ask for the key or address of a service (" +
                    ", ".join(llm.SERVICES) + "),\ntry it and keep it, then stop")
    ap.add_argument("--test", action="store_true", help="ask the model a small question that needs a tool, then stop")
    args = ap.parse_args(argv)
    if args.connect:
        return connect(args.connect, args.effort)
    if args.list:
        got = llm.available()
        for m in got:
            print(f"{m['id']:45} {'nothing leaves this computer' if m['local'] else ''}".rstrip())
        print("" if got else llm.choose()[1] or "", end="" if got else "\n")
        return 0 if got else 1
    try:
        model, missing = llm.choose(args.model, args.effort)
    except llm.Problem as e:                 # an address in config that cannot be one
        model, missing = None, str(e)
    if args.test:
        try:
            print(missing or f"{model.by} works: it used the tool after {llm.trial(model):.1f} s")
        except llm.Problem as e:
            print(e)
            return 1
        return 1 if missing else 0
    a = Assistant(model)
    if args.check:
        maps = a.scene.maps()
        print(f"maps: {', '.join(m['map'] for m in maps) or 'none (python -m coupledcarla.mapmaker --web makes one)'}")
        to = model and (llm.goes_to(model) or "nobody: it stays on this computer")
        print(f"model: {missing or f'{model.by}; what you type goes to {to}'}")
        return 0 if maps and model else 1
    return serve(a, args.port, not args.no_browser, missing, args.effort)


if __name__ == "__main__":
    raise SystemExit(main())
