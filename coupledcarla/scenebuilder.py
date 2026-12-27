"""Building an experiment step by step out of plain actions: choose a map, put a car on a street, let a person cross in
front of it, set the weather, the messages and the trials. The scene assistant (assistant.py) offers these actions to
a language model; they work as well from Python.

    b = Builder()
    b.choose_map("eindhoven_centre")
    b.add_car("av1", road="7157413#0", at_m=200, before_m=120, ehmi="auto")
    b.add_person("pedestrian", road="7157413#0", at_m=200, side="right", action="cross", takes_part=True)
    b.check(); b.save()

A builder never holds coordinates: every item keeps its street, metres along and side, and document() works out the
latitudes and longitudes (streetindex.py) when it writes the experiment. Whatever it writes is an ordinary experiment
file, checked with coupledcarla.validate. A wrong value raises SceneError with a sentence that says what to do.
"""
import copy
import json
import math
import re
import tempfile
import threading
from pathlib import Path

import yaml

from . import streetindex

ROOT = Path(__file__).resolve().parent.parent
FOLDER = "assistant"                 # experiments/assistant/<name>.yaml
NAME_RE = re.compile(r"^[a-z][a-z0-9_]{0,40}$")
WEATHERS = {"sunny": "ClearNoon", "cloudy": "CloudyNoon", "wet road": "WetNoon", "light rain": "SoftRainNoon",
            "heavy rain": "HardRainNoon", "sunset": "ClearSunset", "night": "ClearNight",
            "rainy night": "HardRainNight",
            "fog": {"cloudiness": 80.0, "precipitation": 0.0, "precipitation_deposits": 10.0, "wind_intensity": 5.0,
                    "sun_azimuth_angle": 120.0, "sun_altitude_angle": 35.0, "fog_density": 45.0, "fog_distance": 5.0,
                    "fog_falloff": 0.2, "wetness": 20.0}}
VEHICLES = {"tesla model 3": "vehicle.tesla.model3", "audi a2": "vehicle.audi.a2", "audi tt": "vehicle.audi.tt",
            "bmw grandtourer": "vehicle.bmw.grandtourer", "lincoln mkz": "vehicle.lincoln.mkz_2020",
            "mercedes coupe": "vehicle.mercedes.coupe_2020", "nissan patrol": "vehicle.nissan.patrol_2021",
            "dodge charger": "vehicle.dodge.charger_2020"}
COLOURS = {"blue": "20,60,140", "red": "160,20,20", "white": "235,235,235", "black": "15,15,15",
           "grey": "110,115,120", "green": "20,95,50", "yellow": "220,180,20"}
TRAFFIC = {"none": (0, 0, 0), "light": (600, 300, 4), "normal": (1800, 900, 6), "busy": (3600, 1500, 12)}
EHMI = {"driving": {"text": "DRIVING", "color": [255, 170, 0]},
        "yielding": {"text": "I'M STOPPING", "color": [0, 190, 255]},
        "go": {"text": "GO AHEAD", "color": [0, 230, 120]}}
SLOTS = ("front", "rear", "roof", "road", "eyes")
ACCEL = 2.0                          # m/s2, a scripted car's default
_DRAWING = threading.Lock()


class SceneError(ValueError):
    """What is wrong, in a sentence for the person (or the model) who asked for it."""


def _err(fn, *a):
    try:
        return fn(*a)
    except ValueError as e:
        raise SceneError(str(e)) from None


def one_of(value, table, what):
    if value not in table:
        raise SceneError(f"{what} {value!r} is not available; choose from: {', '.join(table)}")
    return value


def travel_s(metres, kmh, accel=ACCEL):
    """Seconds a car needs for a distance from standstill at an acceleration up to a speed."""
    v = max(0.1, kmh / 3.6)
    ramp = v * v / (2 * accel)
    return math.sqrt(2 * metres / accel) if metres < ramp else v / accel + (metres - ramp) / v


class Builder:
    def __init__(self, root=ROOT):
        self.root = Path(root)
        self.streets = None
        self.state = {"map": None, "name": None, "title": "", "question": "", "cars": {}, "people": {}, "drivers": {},
                      "passengers": {}, "traffic": {"level": "none", "cars_per_hour": 0, "bikes_per_hour": 0,
                                                    "buses_per_hour": 0, "pedestrians": 0},
                      "weather": "cloudy", "ehmi": copy.deepcopy(EHMI),
                      "trials": {"duration_s": 60, "conditions": [], "repeats": 1, "order": "latin"},
                      "assumptions": []}
        self.history = []
        self.version = 0
        self.near = None                # (name, x, y) of the landmark last looked for: distances are told to it
        self.saved = None               # the file this scene was saved to
        self._sources = None

    # -- changes, one undo step each

    def _change(self, new):
        """Replace the state when the new one can be written (every place on it exists)."""
        old = self.state
        self.state = new
        try:
            self.document()
        except (SceneError, ValueError) as e:
            self.state = old
            raise SceneError(str(e)) from None
        self.history.append(old)
        self.version += 1

    def version_mark(self):
        """A mark for undo(): how many changes were made so far."""
        return len(self.history)

    def undo(self, to=None):
        """Back to the state before the last change, or to an earlier version_mark(). False when there is none."""
        n = len(self.history) - 1 if to is None else to
        if not 0 <= n < len(self.history):
            return False
        old_map = self.state["map"]
        self.state = self.history[n]
        del self.history[n:]
        if self.state["map"] != old_map:
            self.streets, self.near = self._streets(self.state["map"]) if self.state["map"] else None, None
        self.version += 1
        return True

    # -- maps

    def _map_sources(self):
        """{map name: the experiment file whose `map` section describes it} (the simplest of each)."""
        if self._sources is None:
            self._sources = {}
            base = self.root / "experiments"
            files = [f for sub in ("places", "cities", ".") for f in sorted((base / sub).glob("*.yaml"))]
            for f in files:
                try:
                    doc = yaml.safe_load(f.read_text(encoding="utf-8"))
                except (OSError, yaml.YAMLError):
                    continue
                if isinstance(doc, dict) and isinstance(doc.get("map"), dict):
                    self._sources.setdefault(doc["map"].get("name") or doc.get("name"), doc)
        return self._sources

    def maps(self):
        """Built maps this can work on: generated ones, with their OpenStreetMap file."""
        self._sources = None
        out = []
        for d in sorted((self.root / "maps").glob("*")):
            if (d / "geo.net.xml").exists() and (d / "map.osm").exists() and (d / "meta.json").exists():
                city = (self._map_sources().get(d.name) or {}).get("city")
                city = city if isinstance(city, dict) else {}
                out.append({"map": d.name, "place": city.get("name") or d.name.replace("_", " ").title(),
                            "country": city.get("country")})
        return out

    def _streets(self, name):
        try:
            return streetindex.Streets(self.root / "maps" / name)
        except (OSError, ValueError, AttributeError, SyntaxError) as e:
            raise SceneError(f"the map {name} cannot be read ({type(e).__name__}: {e})") from None

    def choose_map(self, name):
        one_of(name, [m["map"] for m in self.maps()], "map")
        if name == self.state["map"]:
            return
        new = copy.deepcopy(self.state)
        dropped = [k for sec in ("cars", "people", "drivers", "passengers") for k in new[sec]]
        for sec in ("cars", "people", "drivers", "passengers"):       # their streets are on the old map
            new[sec] = {}
        new["trials"]["conditions"] = [dict(c, changes=[]) for c in new["trials"]["conditions"]]
        new["map"] = name
        old, self.streets = self.streets, self._streets(name)
        try:
            self._change(new)
        except SceneError:
            self.streets = old
            raise
        self.near = None
        return dropped

    def find_roads(self, query="", min_length_m=60.0, two_way=None):
        """streetindex.find; a landmark it went by is kept, to tell distances to it."""
        s = self.need_map()
        got = s.find(query, min_length_m, two_way)
        m = s.landmark(query) if got[1].startswith("streets nearest to ") else None
        if m:
            self.near = (m[0], m[2], m[3])
        return got

    def place_facts(self):
        """What the map says about the places in the scene. Written here, not by the language model, which can be
        wrong about them."""
        if self.streets is None:
            return []
        st, out = self.state, {}
        for k, v in list(st["people"].items()) + list(st["drivers"].items()) or list(st["cars"].items()):
            out.setdefault(self.streets.spot(v["road"], v["at_m"], self.near), []).append(k)
        return [f"{', '.join(ks)} on {t}" for t, ks in out.items()]

    def need_map(self):
        if self.streets is None:
            raise SceneError("choose a map first (list_maps, choose_map)")
        return self.streets

    # -- items

    def _section(self, item):
        for sec in ("cars", "people", "drivers", "passengers"):
            if item in self.state[sec]:
                return sec
        raise SceneError(f"there is no {item!r} in the scene; it has: "
                         f"{', '.join(k for s in ('cars', 'people', 'drivers', 'passengers') for k in self.state[s]) or 'nothing yet'}")

    def _put(self, sec, item, values):
        self.need_map()
        if not NAME_RE.match(item or ""):
            raise SceneError(f"the id {item!r} needs small letters, digits and _ only, starting with a letter")
        for s in ("cars", "people", "drivers", "passengers"):
            if item in self.state[s]:
                raise SceneError(f"{item!r} is already in the scene; use change_item, or another id")
        new = copy.deepcopy(self.state)
        new[sec][item] = values
        self._change(new)

    def add_car(self, item, road, at_m, before_m=100.0, after_m=100.0, speed_kmh=30.0, yields=True, ehmi="off",
                ehmi_slots=("front",), vehicle="tesla model 3", colour="blue"):
        """A car that drives itself through the point at_m on a road, from before_m before it to after_m after it."""
        self._put("cars", item, dict(road=road, at_m=at_m, before_m=before_m, after_m=after_m, speed_kmh=speed_kmh,
                                     yields=yields, ehmi=ehmi, ehmi_slots=list(ehmi_slots), vehicle=vehicle,
                                     colour=colour))

    def add_person(self, item, road, at_m, side, action="cross", takes_part=False, start_s=5.0, speed_ms=1.4,
                   walk_m=30.0, looks_at=None, button=None, slider=None):
        """A person at the kerb: crosses, walks along the road (walk_m, negative: against its direction) or stands.
        takes_part: a real participant plays them (start_s and speed_ms are then only for the test robot)."""
        self._put("people", item, dict(road=road, at_m=at_m, side=side, action=action, takes_part=takes_part,
                                       start_s=start_s, speed_ms=speed_ms, walk_m=walk_m, looks_at=looks_at,
                                       button=button, slider=slider))

    def add_driver(self, item, road, at_m, controls="wheel", vehicle="lincoln mkz", button=None, slider=None):
        """A participant who drives a car themself, starting at_m along a road."""
        self._put("drivers", item, dict(road=road, at_m=at_m, controls=controls, vehicle=vehicle, button=button,
                                        slider=slider))

    def add_passenger(self, item, car, sets_messages=False, button=None, slider=None):
        """A participant who rides in one of the self-driving cars (and may choose its messages)."""
        self._put("passengers", item, dict(car=car, sets_messages=sets_messages, button=button, slider=slider))

    def change_item(self, item, **values):
        sec = self._section(item)
        new = copy.deepcopy(self.state)
        unknown = [k for k in values if k not in new[sec][item]]
        if unknown:
            raise SceneError(f"{item} ({sec}) has no {', '.join(unknown)}; it has: {', '.join(new[sec][item])}")
        new[sec][item].update(values)
        self._change(new)

    def remove_item(self, item):
        sec = self._section(item)
        new = copy.deepcopy(self.state)
        del new[sec][item]
        gone = []
        if sec == "cars":
            for k, p in list(new["passengers"].items()):
                if p["car"] == item:
                    del new["passengers"][k]
                    gone.append(k)
            for p in new["people"].values():
                if p["looks_at"] == item:
                    p["looks_at"] = None
            for c in new["trials"]["conditions"]:
                c["changes"] = [x for x in c["changes"] if x["car"] != item]
        self._change(new)
        return gone

    # -- settings

    def set_traffic(self, level="normal", pedestrians=0, cars_per_hour=None, bikes_per_hour=None,
                    buses_per_hour=None):
        """The traffic around the scene, over the whole map; pedestrians: a number near the participants or "auto"
        (as many as the place's real streets have)."""
        one_of(level, TRAFFIC, "traffic level")
        if pedestrians != "auto" and not (isinstance(pedestrians, int) and 0 <= pedestrians <= 80):
            raise SceneError("pedestrians is a number from 0 to 80, or \"auto\"")
        c, b, u = TRAFFIC[level]
        new = copy.deepcopy(self.state)
        new["traffic"] = {"level": level, "cars_per_hour": c if cars_per_hour is None else cars_per_hour,
                          "bikes_per_hour": b if bikes_per_hour is None else bikes_per_hour,
                          "buses_per_hour": u if buses_per_hour is None else buses_per_hour,
                          "pedestrians": pedestrians}
        self._change(new)

    def set_weather(self, weather):
        new = copy.deepcopy(self.state)
        new["weather"] = one_of(weather, WEATHERS, "weather")
        self._change(new)

    def set_messages(self, **texts):
        """What the cars' displays say: driving, yielding, go -> a text (up to 24 characters)."""
        new = copy.deepcopy(self.state)
        for k, t in texts.items():
            one_of(k, EHMI, "message")
            if len(t) > 24 or any(ord(c) < 32 for c in t):
                raise SceneError(f"the message {t!r} is too long for a car's display (24 characters at most)")
            new["ehmi"][k]["text"] = t.upper()
        self._change(new)

    def set_trials(self, duration_s=60.0, conditions=(), repeats=1, order="latin"):
        """conditions: [{name, weather, changes: [{car, ehmi, yields, speed_kmh}]}]; without any, one trial. Every
        participant gets every condition `repeats` times, ordered per participant (latin: balanced)."""
        new = copy.deepcopy(self.state)
        got = []
        for c in conditions:
            if not NAME_RE.match(c.get("name", "")):
                raise SceneError(f"the condition name {c.get('name')!r} needs small letters, digits and _ only")
            changes = []
            for x in c.get("changes") or []:
                if x.get("car") not in new["cars"]:
                    raise SceneError(f"condition {c['name']}: there is no car {x.get('car')!r}")
                changes.append({k: v for k, v in x.items() if v is not None})
            if c.get("weather"):
                one_of(c["weather"], WEATHERS, "weather")
            got.append({"name": c["name"], "weather": c.get("weather"), "changes": changes})
        if len({c["name"] for c in got}) != len(got):
            raise SceneError("two conditions have the same name")
        new["trials"] = {"duration_s": duration_s, "conditions": got, "repeats": repeats, "order": order}
        self._change(new)

    def describe_study(self, name, title="", question=""):
        if not NAME_RE.match(name or ""):
            raise SceneError(f"the name {name!r} needs small letters, digits and _ only, starting with a letter")
        new = copy.deepcopy(self.state)
        new.update(name=name, title=" ".join(title.split()), question=" ".join(question.split()))
        self._change(new)

    def set_assumptions(self, items):
        new = copy.deepcopy(self.state)
        new["assumptions"] = [" ".join(str(x).split()) for x in items if str(x).strip()]
        self._change(new)

    # -- places

    def way(self, item):
        c = self.state["cars"][item]
        return _err(self.streets.drive, c["road"], c["at_m"], c["before_m"], c["after_m"])

    def walk(self, item):
        """[(x, y), ...]: where a person starts and goes."""
        p, s = self.state["people"][item], self.streets
        other = {"left": "right", "right": "left"}
        a = _err(s.kerb, p["road"], p["at_m"], p["side"])
        if p["action"] == "cross":
            return [a, _err(s.kerb, p["road"], p["at_m"], other[p["side"]])]
        if p["action"] == "walk":
            r = s.road(p["road"])
            end = min(r.length, max(0.0, p["at_m"] + p["walk_m"]))
            n = max(1, int(abs(end - p["at_m"]) // 15))
            return [_err(s.kerb, p["road"], p["at_m"] + (end - p["at_m"]) * i / n, p["side"]) for i in range(n + 1)]
        return [a]

    def _check_items(self):
        st = self.state
        for k, c in st["cars"].items():
            if c["speed_kmh"] <= 0 or c["speed_kmh"] > 130:
                raise SceneError(f"{k}: speed_kmh must be between 1 and 130")
            one_of(c["ehmi"], ("off", "auto"), f"{k}: ehmi")
            one_of(c["vehicle"], VEHICLES, f"{k}: vehicle")
            one_of(c["colour"], COLOURS, f"{k}: colour")
            for x in c["ehmi_slots"]:
                one_of(x, SLOTS, f"{k}: display place")
        for k, p in st["people"].items():
            one_of(p["side"], ("left", "right"), f"{k}: side")
            one_of(p["action"], ("cross", "walk", "stand"), f"{k}: action")
            if not 0.3 <= p["speed_ms"] <= 4.0:
                raise SceneError(f"{k}: speed_ms must be between 0.3 and 4 (walking is about 1.4)")
            if p["looks_at"] and p["looks_at"] not in st["cars"]:
                raise SceneError(f"{k} looks at {p['looks_at']!r}, which is not one of the cars")
        for k, d in st["drivers"].items():
            one_of(d["controls"], ("wheel", "keyboard", "gamepad"), f"{k}: controls")
            one_of(d["vehicle"], VEHICLES, f"{k}: vehicle")
        for k, p in st["passengers"].items():
            if p["car"] not in st["cars"]:
                raise SceneError(f"{k} rides in {p['car']!r}, which is not one of the cars")

    # -- the experiment

    def document(self):
        """The experiment as a dict, ready for YAML."""
        st, s = self.state, self.streets
        if s is None:
            return None
        self._check_items()
        src = self._map_sources().get(st["map"]) or {}
        mp = copy.deepcopy(src.get("map") or {})
        mp["name"] = st["map"]
        if s.bbox:
            mp.setdefault("bbox", list(s.bbox))
        doc = {"name": st["name"] or f"{st['map']}_scene", "map": mp}
        if isinstance(src.get("city"), dict):
            doc["city"] = copy.deepcopy(src["city"])
        tr = st["traffic"]
        doc["simulation"] = {"step": 0.02, "weather": copy.deepcopy(WEATHERS[st["weather"]])}
        doc["traffic"] = {k: tr[k] for k in ("cars_per_hour", "bikes_per_hour", "buses_per_hour")}
        doc["traffic"]["walkers"] = {"count": tr["pedestrians"]}
        ehmi = any(c["ehmi"] != "off" for c in st["cars"].values()) or st["passengers"] or \
            any("ehmi" in x for c in st["trials"]["conditions"] for x in c["changes"])
        if ehmi:
            doc["ehmi"] = {"states": copy.deepcopy(st["ehmi"])}
        setters = {p["car"] for p in st["passengers"].values() if p["sets_messages"]}
        ll = lambda p: list(s.latlon(*p))      # noqa: E731
        parts = []

        def answers(p):
            return {"response": {k: p[k] for k in ("button", "slider") if p[k]}} if p["button"] or p["slider"] else {}
        stations = any(p["takes_part"] for p in st["people"].values()) or bool(st["passengers"])
        for k, p in st["people"].items():
            if p["takes_part"]:
                pts = self.walk(k)
                x, y, ux, uy, _, _ = s.edges(p["road"], p["at_m"])
                to = pts[1] if p["action"] == "walk" and len(pts) > 1 else (x, y)      # else facing the road
                at = ll(pts[0])
                bot = {"path": [ll(q) for q in pts[1:]] or [at], "start_s": p["start_s"], "speed": p["speed_ms"]}
                if p["looks_at"]:
                    bot["look"] = p["looks_at"]
                parts.append({"role": k, "kind": "pedestrian", "station": True,
                              "spawn": {"lat": at[0], "lon": at[1],
                                        "heading": streetindex.heading(to[0] - pts[0][0], to[1] - pts[0][1])},
                              "bot": bot, **answers(p)})
                if p["action"] == "cross":       # cars yield to them at the kerb already (crossgate.crossing)
                    parts[-1]["crossing_to"] = dict(zip(("lat", "lon"), ll(pts[-1])))
        for k, p in st["passengers"].items():
            parts.append({"role": k, "kind": "av_passenger", "station": True, "agent": p["car"],
                          "bot": {"ehmi": "auto"}, **answers(p)})
        for k, d in st["drivers"].items():
            x, y, ux, uy = _err(s.on_lane, d["road"], d["at_m"])
            at = ll((x, y))
            parts.append({"role": k, "kind": "driver", **({"station": True} if stations else {}),
                          "vehicle": VEHICLES[d["vehicle"]], "input": d["controls"],
                          "spawn": {"lat": at[0], "lon": at[1], "heading": streetindex.heading(ux, uy)},
                          **answers(d)})
        doc["participants"] = parts
        if stations:
            doc["coupling"] = {"visual_sync_at_s": [2]}
        agents = []
        for k, c in st["cars"].items():
            agents.append({"id": k, "kind": "car", "vehicle": VEHICLES[c["vehicle"]], "color": COLOURS[c["colour"]],
                           "route": [ll(q) for q in self.way(k)["points"]], "speed_kmh": c["speed_kmh"],
                           "accel": ACCEL, "yield_to_pedestrians": c["yields"],
                           "ehmi": "manual" if k in setters else c["ehmi"], "ehmi_slots": list(c["ehmi_slots"])})
            far = [streetindex.project(self.way(k)["points"], *self.walk(p)[0])[1] for p, q in st["people"].items()
                   if q["takes_part"] and q["action"] == "cross" and s.reach(self.way(k), *self.walk(p)[0]) is not None]
            if far and max(far) > 5.0:           # ai.WAIT_SIDE_M is 5.5 m: not enough for the far kerb of a wide road
                agents[-1]["yield_side_m"] = round(max(far) + 1.0, 1)
        for k, p in st["people"].items():
            if not p["takes_part"]:
                agents.append({"id": k, "kind": "walker", "path": [ll(q) for q in self.walk(k)],
                               "speed": p["speed_ms"], "start_s": p["start_s"]})
        doc["agents"] = agents
        t = st["trials"]
        if t["conditions"]:
            doc["conditions"] = {}
            for c in t["conditions"]:
                over = {}
                if c["weather"]:
                    over["simulation"] = {"weather": copy.deepcopy(WEATHERS[c["weather"]])}
                patch = {}
                for x in c["changes"]:
                    if x.get("ehmi") is not None:
                        one_of(x["ehmi"], ("off", "auto"), f"condition {c['name']}: ehmi")
                    f = {{"yields": "yield_to_pedestrians"}.get(a, a): v for a, v in x.items() if a != "car"}
                    if f.get("ehmi") == "auto" and x["car"] in setters:
                        f["ehmi"] = "manual"
                    if f:
                        patch[x["car"]] = f
                if patch:
                    over["patch"] = {"agents": patch}
                doc["conditions"][c["name"]] = over
            doc["design"] = {"factors": {"condition": [c["name"] for c in t["conditions"]]}, "order": t["order"],
                             "repeat": t["repeats"], "trial": {"duration_s": t["duration_s"]}}
        else:
            doc["trials"] = [{"duration_s": t["duration_s"]} for _ in range(t["repeats"])]
        return doc

    def yaml_text(self):
        st = self.state
        head = [f"# {st['title'] or 'An experiment'}, made with the scene assistant (python -m coupledcarla.assistant)."]
        if st["question"]:
            head.append(f"# Question: {st['question']}")
        if self.place_facts():
            head += ["# The place, from the map:"] + [f"#   - {f}" for f in self.place_facts()]
        if st["assumptions"]:
            head += ["# Assumed, please check:"] + [f"#   - {a}" for a in st["assumptions"]]
        head += ["#", f"#   python -m coupledcarla.validate {self.path_hint()}",
                 f"#   python -m coupledcarla.run {self.path_hint()} --local      # a trial with robots for everyone"]
        return "\n".join(head) + "\n" + yaml.safe_dump(self.document(), sort_keys=False, allow_unicode=True,
                                                         default_flow_style=None, width=118)

    def path_hint(self):
        name = self.saved.stem if self.saved else (self.state["name"] or f"{self.state['map']}_scene")
        return f"experiments/{FOLDER}/{name}.yaml"

    # -- looking at it

    def meetings(self):
        """Where cars and crossing people meet, and when each would be there if neither reacted."""
        out, s, st = [], self.streets, self.state
        for ck, c in st["cars"].items():
            way = self.way(ck)
            for pk, p in st["people"].items():
                if p["action"] != "cross":
                    continue
                a, b = self.walk(pk)
                x, y, ux, uy = _err(s.on_lane, p["road"], p["at_m"])
                m = s.reach(way, x, y)
                if m is None:
                    continue
                e = {"car": ck, "person": pk, "car_drives_there_m": round(m),
                     "car_there_at_s": round(travel_s(m, c["speed_kmh"]), 1),
                     "road_width_m": round(math.dist(a, b) - 2 * streetindex.KERB_M, 1)}
                if p["takes_part"]:
                    e["person_there_at_s"] = "the participant decides"
                else:
                    e["person_on_road_s"] = [round(p["start_s"], 1),
                                             round(p["start_s"] + math.dist(a, b) / p["speed_ms"], 1)]
                e["car_stops_for_them"] = c["yields"]
                if way["lights"]:
                    e["note"] = f"{way['lights']} traffic light(s) on the car's way there can delay it"
                out.append(e)
        return out

    def summary(self):
        """The whole scene for the model and the page."""
        st, s = self.state, self.streets
        out = {k: st[k] for k in ("map", "name", "title", "question", "weather", "traffic", "trials", "assumptions")}
        out["messages"] = {k: v["text"] for k, v in st["ehmi"].items()}
        if s is None:
            return out
        for sec in ("cars", "people", "drivers", "passengers"):
            out[sec] = {}
            for k, v in st[sec].items():
                d = dict(v)
                if sec == "people":              # only what matters for what they do
                    if d["action"] != "walk":
                        d.pop("walk_m")
                    if d["takes_part"]:
                        d["test_robot"] = {"starts_at_s": d.pop("start_s"), "speed_ms": d.pop("speed_ms")}
                if "road" in d:
                    d["street"] = s.label(s.road(d["road"]))
                if sec == "cars":
                    w = self.way(k)
                    d.update(before_m=round(w["before_m"]), after_m=round(w["after_m"]))
                    if w["before_m"] < v["before_m"] - 5:
                        d["note"] = f"asked to start {v['before_m']:g} m before, the map allows {w['before_m']:.0f} m"
                out[sec][k] = d
        out["meetings"] = self.meetings()
        out["place_facts"] = self.place_facts()
        return out

    def check(self):
        """[(level, where, message)] of coupledcarla.validate on the scene as it is, and what it cannot see."""
        from . import validate
        doc = self.document()
        if doc is None:
            return [("error", "map", "no map is chosen yet")]
        items = []
        if not doc["participants"]:
            items.append(("error", "participants", "nobody takes part yet: add a person with takes_part, a driver or "
                                                   "a passenger"))
        with tempfile.TemporaryDirectory() as d:
            f = Path(d) / f"{doc['name']}.yaml"
            f.write_text(yaml.safe_dump(doc, sort_keys=False), encoding="utf-8")
            raw, cfg = validate.load(f)
            cfg["_root"] = str(self.root)
            rep, _ = validate.check(raw, cfg, roads=self.streets)
        items += [tuple(i) for i in rep.items]
        dur = self.state["trials"]["duration_s"]
        for m in self.meetings():
            if m["car_there_at_s"] >= dur:
                items.append(("warning", m["car"], f"reaches {m['person']} after {m['car_there_at_s']} s, but a trial "
                                                   f"lasts {dur:g} s"))
        for k, p in self.state["people"].items():
            r = self.streets.road(p["road"])
            half = p["action"] == "cross" and self.streets.other_half(r, p["at_m"])
            if half and self.streets.island(r, p["at_m"]):
                items.append(("warning", k, f"crosses only one half of a divided street and ends in the middle: "
                                            f"{half.id} ({self.streets.label(half)}) is the other half. A two-way "
                                            f"street without a divide suits a crossing better"))
            w = self.walk(k)
            for what, q in (("starts", w[0]), ("ends", w[-1]))[:len(w)]:
                on = self.streets.on_road(*q)
                if on:
                    items.append(("warning", k, f"{what} on a traffic lane of {on.id} ({self.streets.label(on)}), where "
                                                f"cars stop for them: choose another place along the street"))
        starts = [(k, self.way(k)["points"][0]) for k in self.state["cars"]]
        starts += [(k, _err(self.streets.on_lane, d["road"], d["at_m"])[:2]) for k, d in self.state["drivers"].items()]
        for i, (a, p) in enumerate(starts):
            for b, q in starts[i + 1:]:
                if 4.0 <= math.dist(p, q) < 8.0:
                    items.append(("warning", b, f"starts only {math.dist(p, q):.0f} m from {a}"))
        return items

    def picture(self, view="scene", px=900):
        """PNG bytes of the scene from above: "scene" (around the items) or "map" (all of it)."""
        from io import BytesIO

        from matplotlib.backends.backend_agg import FigureCanvasAgg
        from matplotlib.collections import LineCollection, PolyCollection
        from matplotlib.figure import Figure
        s = self.need_map()
        ways = {k: s.line_of(self.way(k)) for k in self.state["cars"]}
        walks = {k: self.walk(k) for k in self.state["people"]}
        drivers = {k: s.on_lane(d["road"], d["at_m"]) for k, d in self.state["drivers"].items()}
        focus = [p for w in walks.values() for p in w] + [d[:2] for d in drivers.values()]
        focus = focus or [p for w in ways.values() for p in w]
        for k, w in ways.items():                        # a car's start only when that keeps the people visible
            if focus and all(math.dist(w[0], q) < 160 for q in focus):
                focus = focus + [w[0]]
        with _DRAWING:
            fig = Figure(figsize=(px / 100, px / 100), dpi=100)
            ax = fig.add_axes([0, 0, 1, 1])
            if view == "scene" and focus:
                xs, ys = [p[0] for p in focus], [p[1] for p in focus]
                half = max(35.0, (max(xs) - min(xs)) / 2 + 18, (max(ys) - min(ys)) / 2 + 18)
                cx, cy = (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2
            else:
                pts = [p for r in s.roads.values() if r.car for p in (r.line[0], r.line[-1]) if s.inside(*p)] or [(0, 0)]
                xs, ys = [p[0] for p in pts], [p[1] for p in pts]
                half = max(max(xs) - min(xs), max(ys) - min(ys)) / 2 + 30
                cx, cy = (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2
            per_m = px / (2 * half)                      # pixels per metre; 0.72 points per pixel at 100 dpi
            ax.set_xlim(cx - half, cx + half)
            ax.set_ylim(cy - half, cy + half)
            ax.set_facecolor("#f4f2ec")
            f = s.dir / "buildings.json"
            if f.exists():
                polys = [[(q[0], -q[1]) for q in b["p"]] for b in json.loads(f.read_text(encoding="utf-8"))]
                ax.add_collection(PolyCollection(polys, facecolors="#ddd6c8", edgecolors="#c9c0ae", linewidths=0.5))
            for car, colour in ((False, "#d9b8ae"), (True, "#8b929c")):
                lines = [(ln[0], ln[1]) for r in s.roads.values() for ln in r.lanes if ln[2] == car and len(ln[0]) > 1]
                ax.add_collection(LineCollection([a for a, _ in lines], colors=colour, capstyle="round",
                                                 linewidths=[max(0.8, w * per_m * 0.72) for _, w in lines], zorder=2))
            for x, y, _ in s.crossings:
                ax.plot([x], [y], marker="s", color="white", ms=max(2, 2.5 * per_m * 0.72), mec="#666", mew=0.5, zorder=3)
            near = [r for r in s.roads.values() if r.name and r.car and r.length > 40]
            seen = []
            for r in sorted(near, key=lambda r: -r.length):
                x, y, ux, uy = name_spot(r.line, r.length / 2, (cx, cy, half))
                if abs(x - cx) > half * 0.9 or abs(y - cy) > half * 0.9 or \
                        any(n == r.name or math.dist((x, y), q) < half * 0.16 for n, q in seen):
                    continue
                if len(seen) >= 14:
                    break
                seen.append((r.name, (x, y)))
                a = math.degrees(math.atan2(uy, ux))
                a = a - 180 if a > 90 else a + 180 if a < -90 else a
                ax.text(x, y, latin(r.name), rotation=a, ha="center", va="center", fontsize=8, color="#30343a", zorder=4,
                        bbox=dict(boxstyle="round,pad=0.1", fc="#ffffffb0", ec="none"))

            def tag(x, y, text, colour):
                ax.annotate(text, (x, y), xytext=(7, 7), textcoords="offset points", fontsize=10, weight="bold",
                            color=colour, zorder=9, annotation_clip=True,
                            bbox=dict(boxstyle="round,pad=0.2", fc="white", ec=colour, lw=0.8))

            def arrow(a, b, colour):
                ax.annotate("", b, a, zorder=7, annotation_clip=True,
                            arrowprops=dict(arrowstyle="-|>,head_width=0.4,head_length=0.8", color=colour, lw=2))
            for k, w in ways.items():
                ax.plot([p[0] for p in w], [p[1] for p in w], color="#1f5fd0", lw=2.2, alpha=0.75, zorder=6)
                fine = [streetindex.along(w, m) for m in range(0, int(_line(w)) + 1, 2)]
                seen_part = [i for i, q in enumerate(fine) if abs(q[0] - cx) < half * 0.94 and abs(q[1] - cy) < half * 0.94]
                ax.plot(*w[0], marker="o", color="#1f5fd0", ms=9, zorder=8)
                if seen_part:                    # an arrow and the name where it comes into the picture
                    x, y, ux, uy = fine[seen_part[0]]
                    n = half * 0.16
                    arrow((x, y), (x + ux * n, y + uy * n), "#1f5fd0")
                    x, y, ux, uy = fine[seen_part[-1]]
                    arrow((x - ux * n, y - uy * n), (x, y), "#1f5fd0")
                    tag(*fine[seen_part[0]][:2], k, "#1f5fd0")
            for k, w in walks.items():
                colour = "#c2410c" if self.state["people"][k]["takes_part"] else "#15803d"
                if len(w) > 1:
                    ax.plot([p[0] for p in w], [p[1] for p in w], color=colour, lw=1.8, ls="--", zorder=7)
                    arrow(w[-2], w[-1], colour)
                ax.plot(*w[0], marker="o", color=colour, ms=9, zorder=8)
                tag(*w[0], k, colour)
            for k, (x, y, ux, uy) in drivers.items():
                arrow((x, y), (x + ux * 14, y + uy * 14), "#c2410c")
                ax.plot(x, y, marker="s", color="#c2410c", ms=10, zorder=8)
                tag(x, y, k, "#c2410c")
            bar = next(b for b in (500, 200, 100, 50, 20, 10) if b < half * 0.7)
            x0, y0 = cx - half * 0.94, cy - half * 0.93
            ax.plot([x0, x0 + bar], [y0, y0], color="black", lw=3, zorder=10, solid_capstyle="butt")
            ax.text(x0, y0 + half * 0.025, f"{bar} m, north is up. White squares: marked crossings", fontsize=9, zorder=10,
                    bbox=dict(fc="#ffffffc0", ec="none", pad=1.5))
            ax.set_xticks([])
            ax.set_yticks([])
            buf = BytesIO()
            FigureCanvasAgg(fig).print_png(buf)
        return buf.getvalue()

    # -- saving

    def save(self):
        """Writes experiments/assistant/<name>.yaml (a new name when a file of another scene has it): its path."""
        if self.state["map"] is None:
            raise SceneError("there is nothing to save yet")
        folder = self.root / "experiments" / FOLDER
        folder.mkdir(parents=True, exist_ok=True)
        name = self.state["name"] or f"{self.state['map']}_scene"
        path = folder / f"{name}.yaml"
        n = 1
        while path.exists() and path != self.saved:
            n += 1
            path = folder / f"{name}_{n}.yaml"
        self.saved = path
        path.write_text(self.yaml_text(), encoding="utf-8")
        return path


def _line(pts):
    return sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))


def name_spot(line, s, window):
    """streetindex.along, but the point of the line nearest the picture's middle, so that a street crossing the
    picture is named inside it."""
    cx, cy, half = window
    x, y, ux, uy = streetindex.along(line, s)
    if abs(x - cx) > half * 0.8 or abs(y - cy) > half * 0.8:
        t, _, _ = streetindex.project(line, cx, cy)
        x, y, ux, uy = streetindex.along(line, t)
    return x, y, ux, uy


def latin(name):
    """The part of a street's name that the picture's font can draw."""
    m = re.search(r"\(([^)]*)\)\s*$", name)
    return m.group(1) if m and any(ord(c) > 0x24F for c in name) else "".join(c if ord(c) < 0x250 else "?" for c in name)
