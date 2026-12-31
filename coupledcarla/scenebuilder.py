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

from . import smallcraft, streetindex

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
SECTIONS = ("cars", "people", "drivers", "passengers", "ships", "drones")
HULLS = {"container ship": "kcs", "container feeder": "feeder", "coastal tanker": "tanker", "large tanker": "kvlcc2",
         "ferry": "ropax", "cruise ship": "cruise", "inland barge": "barge", "tug": "tug",
         "water taxi": "water_taxi", "fast rubber boat": "rib", "motor yacht": "motor_yacht",
         "sailing yacht": "yacht", "rowing boat": "rowing_boat",
         "uncrewed workboat": "workboat"}
SHIP_VIEWS = {"bridge": "bridge", "bridge wing": "bridge_wing", "behind the ship": "chase", "deck": "deck"}
SHIPS_KNOW = {"what they see": None, "where others will go": "share", "that and help": "agree"}     # shipintent.py
DRONES = {"hovers": "hover", "patrols": "patrol", "delivers": "delivery", "swarm": "swarm"}
DRONE_VIEWS = {"from the drone": "fpv", "from the ground": "los", "behind the drone": "chase"}
FLY_M = 45.0                         # a pilot's test robot flies this high
SLOTS = ("front", "rear", "roof", "road", "eyes")
ACCEL = 2.0                          # m/s2, a scripted car's default
_DRAWING = threading.Lock()


def hull_of(kind):
    """The hull of one of HULLS: a ship's or a small craft's."""
    from . import ships
    return ships.hull_of({"hull": HULLS[kind]})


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
        self.streets, self.water = None, None
        self.state = {"map": None, "name": None, "title": "", "question": "", "cars": {}, "people": {}, "drivers": {},
                      "passengers": {}, "ships": {}, "drones": {},
                      "water": {"give_way": True, "ships_know": "what they see"},
                      "traffic": {"level": "none", "cars_per_hour": 0, "bikes_per_hour": 0, "buses_per_hour": 0,
                                  "pedestrians": 0, "robots": 0, "e_scooters": 0.0},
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
            self.water = None
        self.version += 1
        return True

    # -- maps

    def _map_sources(self):
        """{map name: the experiment file whose `map` section describes it} (the simplest of each)."""
        if self._sources is None:
            self._sources = {}
            base = self.root / "experiments"
            files = [f for sub in ("places", "cities", "ports", ".") for f in sorted((base / sub).glob("*.yaml"))]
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
        dropped = [k for sec in SECTIONS for k in new[sec]]
        for sec in SECTIONS:       # their streets are on the old map
            new[sec] = {}
        new["trials"]["conditions"] = [dict(c, changes=[], give_way=None, ships_know=None) for c in new["trials"]["conditions"]]
        new["map"] = name
        old, self.streets, self.water = (self.streets, self.water), self._streets(name), None
        try:
            self._change(new)
        except SceneError:
            self.streets, self.water = old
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

    def waterways(self):
        """The map's water for ships (waterways.py), looked up once."""
        if self.water is None:
            from . import waterways
            self.water = waterways.Waterways(self.root / "maps" / self.state["map"], self.need_map())
        return self.water

    def place_facts(self):
        """What the map says about the places in the scene. Written here, not by the language model, which can be
        wrong about them."""
        if self.streets is None:
            return []
        st, out = self.state, {}
        for k, v in list(st["people"].items()) + list(st["drivers"].items()) or list(st["cars"].items()):
            out.setdefault(self.streets.spot(v["road"], v["at_m"], self.near), []).append(k)
        for k, v in st["ships"].items():
            f = next(x for x in self.waterways().describe() if x["id"] == v["fairway"])
            out.setdefault(f"{f['id']}: water of about {f['width_m']} m between the shores, {f['length_m']} m long, "
                           f"{' to '.join(f['directions'][::-1])}; {self._depth_fact(k)}", []).append(k)
        return [f"{', '.join(ks)} on {t}" for t, ks in out.items()]

    def _depth_fact(self, ship):
        """The least depth on a ship's way and the speed limit there, where the place's tile (ports.py) knows them."""
        src = self._map_sources().get(self.state["map"]) or {}
        limit = (src.get("port") or {}).get("speed_limit_kmh")
        say = f"; ships may sail {limit:g} km/h ({limit / 1.852:.1f} knots) there" if limit else ""
        folder = Path(str(((src.get("map") or {}).get("scenery") or {}).get("port_tile") or "")).expanduser()
        if not (folder / "water_5m.npz").exists():
            return "its depth is not known" + say
        from . import porttile, worldport
        got = worldport.least_depth(porttile.PortTile(folder), [list(self.streets.latlon(*q)) for q in self.voyage(ship)])
        return (f"at least {got[0]:g} m deep on the ship's way (coarse open data)" if got else
                "its depth is not known") + say

    def need_map(self):
        if self.streets is None:
            raise SceneError("choose a map first (list_maps, choose_map)")
        return self.streets

    # -- items

    def _section(self, item):
        for sec in SECTIONS:
            if item in self.state[sec]:
                return sec
        raise SceneError(f"there is no {item!r} in the scene; it has: "
                         f"{', '.join(k for s in SECTIONS for k in self.state[s]) or 'nothing yet'}")

    def _put(self, sec, item, values):
        self.need_map()
        if not NAME_RE.match(item or ""):
            raise SceneError(f"the id {item!r} needs small letters, digits and _ only, starting with a letter")
        for s in SECTIONS:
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
        """A participant who rides in one of the self-driving cars (and may choose its messages), or on a ship's deck."""
        self._put("passengers", item, dict(car=car, sets_messages=sets_messages, button=button, slider=slider))

    def add_ship(self, item, kind, fairway, towards, at_m=0.0, speed_kn=7.0, start_s=0.0, crosses=False,
                 takes_part=False, controls="keyboard", view="bridge", button=None, slider=None):
        """A ship under way on a fairway, or across it; takes_part: a participant steers her."""
        self._put("ships", item, dict(kind=kind, fairway=fairway, towards=towards, at_m=at_m, speed_kn=speed_kn,
                                      start_s=start_s, crosses=crosses, takes_part=takes_part, controls=controls,
                                      view=view, button=button, slider=slider))

    def set_water(self, give_way=None, ships_know=None):
        """How the ships that nobody steers behave: by the collision rules or straight on, and what they know."""
        new = copy.deepcopy(self.state)
        if give_way is not None:
            new["water"]["give_way"] = bool(give_way)
        if ships_know is not None:
            new["water"]["ships_know"] = one_of(ships_know, SHIPS_KNOW, "ships_know")
        self._change(new)

    def add_drone(self, item, does, road, at_m, radius_m=150.0, count=1, height_m=None, start_s=2.0, takes_part=False,
                  controls="gamepad", view="from the drone", button=None, slider=None):
        """Drones round a place on a street, or a participant's own drone, which takes off beside it."""
        self._put("drones", item, dict(does=does, road=road, at_m=at_m, radius_m=radius_m, count=count,
                                       height_m=height_m, start_s=start_s, takes_part=takes_part, controls=controls,
                                       view=view, button=button, slider=slider))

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
        if sec in ("cars", "ships"):
            for k, p in list(new["passengers"].items()):
                if p["car"] == item:
                    del new["passengers"][k]
                    gone.append(k)
            for p in new["people"].values():
                if p["looks_at"] == item:
                    p["looks_at"] = None
            for c in new["trials"]["conditions"]:
                c["changes"] = [x for x in c["changes"] if x["car"] != item]
                if not new["ships"]:
                    c["give_way"] = c["ships_know"] = None
        self._change(new)
        return gone

    # -- settings

    def set_traffic(self, level="normal", pedestrians=0, cars_per_hour=None, bikes_per_hour=None,
                    buses_per_hour=None, robots=0, e_scooters=0.0):
        """The traffic around the scene, over the whole map; pedestrians: a number near the participants or "auto"
        (as many as the place's real streets have); robots: delivery robots on the pavements near the participants;
        e_scooters: the share of the cyclists that ride one instead (micromobility.py)."""
        one_of(level, TRAFFIC, "traffic level")
        if pedestrians != "auto" and not (isinstance(pedestrians, int) and 0 <= pedestrians <= 80):
            raise SceneError("pedestrians is a number from 0 to 80, or \"auto\"")
        if not (isinstance(robots, int) and 0 <= robots <= 12):
            raise SceneError("robots is a number from 0 to 12")
        c, b, u = TRAFFIC[level]
        if not 0.0 <= e_scooters <= 1.0 or e_scooters and not (b if bikes_per_hour is None else bikes_per_hour):
            raise SceneError("e_scooters is a share of the cyclists, from 0 to 1: it needs a traffic level with cyclists")
        new = copy.deepcopy(self.state)
        new["traffic"] = {"level": level, "cars_per_hour": c if cars_per_hour is None else cars_per_hour,
                          "bikes_per_hour": b if bikes_per_hour is None else bikes_per_hour,
                          "buses_per_hour": u if buses_per_hour is None else buses_per_hour,
                          "pedestrians": pedestrians, "robots": robots, "e_scooters": e_scooters}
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
        """conditions: [{name, weather, changes: [{car, ehmi, yields, speed_kmh}], give_way, ships_know}]; without any, one trial. Every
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
            got.append({"name": c["name"], "weather": c.get("weather"), "changes": changes,
                        "give_way": c.get("give_way"), "ships_know": c.get("ships_know")})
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
            if p["car"] not in st["cars"] and p["car"] not in st["ships"]:
                raise SceneError(f"{k} rides in {p['car']!r}, which is not one of the cars or ships")
            if p["car"] in st["ships"] and p["sets_messages"]:
                raise SceneError(f"{k} is on a ship: ships show no messages that a passenger could choose")
            if p["car"] in st["ships"] and st["ships"][p["car"]]["start_s"] > 0:
                raise SceneError(f"{p['car']} carries {k}, so she must be there from the start: start_s 0")
            if p["car"] in st["ships"] and smallcraft.mine(HULLS.get(st["ships"][p["car"]]["kind"])):
                raise SceneError(f"{k} cannot stand on {p['car']}: a small boat has no deck for a participant; use a ship")
        for k, v in st["ships"].items():
            one_of(v["kind"], HULLS, f"{k}: kind")
            one_of(v["view"], SHIP_VIEWS, f"{k}: view")
            one_of(v["controls"], ("keyboard", "gamepad"), f"{k}: controls")
            if v["takes_part"] and v["view"] == "deck":
                raise SceneError(f"{k}: who steers stands on the bridge; a passenger is added with add_passenger")
            if not 1.0 <= v["speed_kn"] <= 25.0:
                raise SceneError(f"{k}: speed_kn must be between 1 and 25 (7 is usual in a port)")
            if v["takes_part"] and v["start_s"] > 0:
                raise SceneError(f"{k}: a participant's ship is there from the start: start_s 0")
            hull = hull_of(v["kind"])
            if smallcraft.is_craft(hull):
                if v["takes_part"] and hull.propulsion != "power":
                    raise SceneError(f"{k}: a participant can steer a boat with an engine, not a {v['kind']}")
                if v["speed_kn"] > hull.top_kn:
                    raise SceneError(f"{k}: a {v['kind']} makes at most {hull.top_kn:.0f} knots")
            self.voyage(k)
        for k, d in st["drones"].items():
            one_of(d["does"], DRONES, f"{k}: does")
            one_of(d["view"], DRONE_VIEWS, f"{k}: view")
            one_of(d["controls"], ("gamepad", "keyboard", "rc"), f"{k}: controls")
            if not 1 <= d["count"] <= 60:
                raise SceneError(f"{k}: count must be between 1 and 60")
            if d["height_m"] is not None and not 5 <= d["height_m"] <= 120:
                raise SceneError(f"{k}: height_m must be between 5 and 120 (the EU's limit for most flights)")
            if not 20 <= d["radius_m"] <= 1000:
                raise SceneError(f"{k}: radius_m must be between 20 and 1000")

    def voyage(self, item):
        """The way of a ship, [(x, y), ...], checked against the shores."""
        v = self.state["ships"][item]
        w = self.waterways()
        way = _err(w.lane, v["fairway"], v["towards"], v["at_m"], v["crosses"])
        hull = hull_of(v["kind"])
        first, last = w.fits(way, hull)
        free = last - first
        if free < (max(60.0, 2.0 * hull.lpp) if v["crosses"] else 300.0):
            raise SceneError(f"{item}: a {v['kind']} ({hull.lpp:.0f} m long) has only {free:.0f} m of water before her there "
                             f"(the shore or the end of the fairway, not its depth). " + (
                                 "Let her cross somewhere else along the fairway (at_m), or choose a smaller ship"
                                 if v["crosses"] else "at_m counts in her own direction: 0 is where she enters the fairway, "
                                 "for a ship the other way too. Choose a smaller at_m, or a smaller ship"))
        return [streetindex.along(way, first)[:2], streetindex.along(way, last)[:2]]

    def drone_place(self, item):
        d = self.state["drones"][item]
        return _err(self.streets.kerb, d["road"], d["at_m"], "right", 2.0)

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
        if isinstance(src.get("port"), dict) and st["ships"]:       # the waterway's speed limit, for the check
            doc["port"] = copy.deepcopy(src["port"])
        tr = st["traffic"]
        doc["simulation"] = {"step": 0.02, "weather": copy.deepcopy(WEATHERS[st["weather"]])}
        doc["traffic"] = {k: tr[k] for k in ("cars_per_hour", "bikes_per_hour", "buses_per_hour")}
        doc["traffic"]["walkers"] = {"count": tr["pedestrians"]}
        micro = {**({"robots": {"count": tr["robots"]}} if tr.get("robots") else {}),
                 **({"scooters": {"share": tr["e_scooters"]}} if tr.get("e_scooters") else {})}
        if micro:
            doc["micromobility"] = micro
        ehmi = any(c["ehmi"] != "off" for c in st["cars"].values()) or st["passengers"] or \
            any("ehmi" in x for c in st["trials"]["conditions"] for x in c["changes"])
        if ehmi:
            doc["ehmi"] = {"states": copy.deepcopy(st["ehmi"])}
        setters = {p["car"] for p in st["passengers"].values() if p["sets_messages"]}
        ll = lambda p: list(s.latlon(*p))      # noqa: E731
        parts = []

        def answers(p):
            return {"response": {k: p[k] for k in ("button", "slider") if p[k]}} if p["button"] or p["slider"] else {}
        own = [k for sec in ("ships", "drones") for k, v in st[sec].items() if v["takes_part"]]
        stations = any(p["takes_part"] for p in st["people"].values()) or bool(st["passengers"]) or \
            len(own) + (len(st["drivers"]) if own else 0) > 1      # else the host's own window is theirs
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
            if p["car"] in st["ships"]:
                parts.append({"role": k, "kind": "ship_passenger", "station": True, "ship": p["car"], "view": "deck",
                              "input": "keyboard", **answers(p)})
                continue
            parts.append({"role": k, "kind": "av_passenger", "station": True, "agent": p["car"],
                          "bot": {"ehmi": "auto"}, **answers(p)})
        for k, d in st["drivers"].items():
            x, y, ux, uy = _err(s.on_lane, d["road"], d["at_m"])
            at = ll((x, y))
            parts.append({"role": k, "kind": "driver", **({"station": True} if stations else {}),
                          "vehicle": VEHICLES[d["vehicle"]], "input": d["controls"],
                          "spawn": {"lat": at[0], "lon": at[1], "heading": streetindex.heading(ux, uy)},
                          **answers(d)})
        self._water_and_air(doc, parts, ll, answers, stations)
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
        if agents or not (st["ships"] or st["drones"]):
            doc["agents"] = agents
        t = st["trials"]
        if t["conditions"]:
            doc["conditions"] = {}
            for c in t["conditions"]:
                over = {}
                water = {k: c[k] for k in ("give_way", "ships_know") if c.get(k) is not None}
                if water:
                    if not st["ships"]:
                        raise SceneError(f"condition {c['name']} changes how ships behave, but there are none")
                    over["ships"] = self._rules({**st["water"], **water})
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

    @staticmethod
    def _rules(water):
        return {"colregs": bool(water["give_way"]), "intent": one_of(water["ships_know"], SHIPS_KNOW, "ships_know")
                and SHIPS_KNOW[water["ships_know"]]}

    def _water_and_air(self, doc, parts, ll, answers, stations):
        """The ships and drones of the scene, and the participants who steer them."""
        st = self.state
        seat = {"station": True} if stations else {}
        fleet = []
        for k, v in st["ships"].items():
            way = self.voyage(k)
            if v["takes_part"]:
                at = ll(way[0])
                parts.append({"role": k, "kind": "ship", **seat, "hull": HULLS[v["kind"]],
                              "spawn": {"lat": at[0], "lon": at[1], "heading": streetindex.heading(
                                  way[-1][0] - way[0][0], way[-1][1] - way[0][1])},
                              "speed_kn": v["speed_kn"], "input": v["controls"], "view": SHIP_VIEWS[v["view"]],
                              "displays": {"cluster": True, "radar": {"range_m": 1500, "vector_min": 2}},
                              "bot": {"path": [ll(q) for q in way[1:]]}, **answers(v)})
            else:
                fleet.append({"id": k, "hull": HULLS[v["kind"]], "speed_kn": v["speed_kn"],
                              **({"start_s": v["start_s"]} if v["start_s"] else {}), "route": [ll(q) for q in way]})
        if st["ships"]:
            doc["ships"] = {"visual": "auto", "environment": {"wind_mps": "auto"}, **self._rules(st["water"]),
                            "fleet": fleet}
        missions = []
        for k, d in st["drones"].items():
            x, y = self.drone_place(k)[:2]
            at = dict(zip(("lat", "lon"), ll((x, y))))
            r = d["radius_m"]
            if d["takes_part"]:
                h = d["height_m"] or FLY_M
                loop = [(x + r * a, y + r * b) for a, b in ((0.0, 0.5), (0.5, 0.0), (0.0, -0.5), (-0.5, 0.0))]
                loop = [q for q in loop if self.streets.inside(*q)]
                parts.append({"role": k, "kind": "drone", **seat, "airframe": "consumer", "mode": "position",
                              "input": d["controls"], "view": DRONE_VIEWS[d["view"]], "spawn": {**at, "heading": 0},
                              "geofence": {"radius_m": max(100.0, r), "max_altitude_m": 120},
                              "bot": {"path": [[*at.values(), h]] + [[*ll(q), h] for q in loop] +
                                      [[*at.values(), h], [*at.values(), 3]], "speed": 7, "start_s": 4, "land": True},
                              **answers(d)})
                continue
            m = {"kind": DRONES[d["does"]], "id": k, "start_s": d["start_s"]}
            if d["does"] == "hovers":
                m["point"] = {**at, "height_m": d["height_m"] or 30.0}
                if d["count"] > 1:
                    raise SceneError(f"{k}: one drone hovers at a point; add another one for each")
            else:
                m["count"] = d["count"]
                m["radius_m"] = r
                m["depot" if d["does"] == "delivers" else "centre"] = at
                if d["height_m"] is not None:
                    raise SceneError(f"{k}: only a hovering drone or a participant's test flight has a height; the others "
                                     f"keep above the roofs by themselves")
            missions.append(m)
        if missions:
            doc["drones"] = {"missions": missions}

    def encounters(self):
        """How near each two ships come when both keep course and speed, and when."""
        out, ways = [], {}
        for k, v in self.state["ships"].items():
            way = self.voyage(k)
            n = math.dist(*way)
            u = v["speed_kn"] * 0.514444
            d = ((way[1][0] - way[0][0]) / n, (way[1][1] - way[0][1]) / n)
            ways[k] = (way[0], (d[0] * u, d[1] * u), v["start_s"], v["start_s"] + n / u)
        names = list(ways)
        for i, a in enumerate(names):
            for b in names[i + 1:]:
                (p, v, s, e), (q, w, s2, e2) = ways[a], ways[b]
                t0, t1 = max(s, s2), min(e, e2)
                if t1 <= t0:
                    continue
                dx, dy = q[0] + w[0] * (t0 - s2) - p[0] - v[0] * (t0 - s), q[1] + w[1] * (t0 - s2) - p[1] - v[1] * (t0 - s)
                rx, ry = w[0] - v[0], w[1] - v[1]
                rr = rx * rx + ry * ry
                t = 0.0 if rr < 1e-6 else min(t1 - t0, max(0.0, -(dx * rx + dy * ry) / rr))
                turn = abs((math.degrees(math.atan2(w[1], w[0]) - math.atan2(v[1], v[0])) + 180) % 360 - 180)
                out.append({"ships": [a, b], "how": "meet head-on" if turn > 150 else "same direction" if turn < 30 else
                            "cross", "nearest_m": round(math.hypot(dx + rx * t, dy + ry * t)),
                            "nearest_at_s": round(t0 + t), "between_their_middles_if_nobody_acts": True})
        return out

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
        for sec in SECTIONS:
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
        if st["ships"]:
            out["water"], out["ship_encounters"] = st["water"], self.encounters()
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
            items.append(("error", "participants", "nobody takes part yet: add a person with takes_part, a driver, a "
                                                   "passenger, or a ship or drone that somebody steers"))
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
        for e in self.encounters():
            if e["nearest_at_s"] >= dur:
                items.append(("warning", e["ships"][0], f"comes nearest to {e['ships'][1]} after {e['nearest_at_s']} s, "
                                                        f"but a trial lasts {dur:g} s"))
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
        voyages = {k: self.voyage(k) for k in self.state["ships"]}
        flights = {k: self.drone_place(k)[:2] for k in self.state["drones"]}
        for w in voyages.values():                       # with room for the ship herself round where she starts
            focus += [w[1]] + [(w[0][0] + a, w[0][1] + b) for a in (-90, 90) for b in (-90, 90)]
        focus += list(flights.values())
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
                if voyages or self.waterways().shore is not None:       # the water too
                    x0, y0, x1, y1 = self.water.box
                    xs, ys = xs + [x0, x1], ys + [y0, y1]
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
            if self.waterways().shore is not None:
                from matplotlib.path import Path as Outline
                from matplotlib.patches import PathPatch
                pts, codes = [], []
                for ring in self.water.shore.rings:              # rings in rings are islands
                    pts += [(q[0], -q[1]) for q in ring] + [(ring[0][0], -ring[0][1])]
                    codes += [Outline.MOVETO] + [Outline.LINETO] * (len(ring) - 1) + [Outline.CLOSEPOLY]
                ax.add_patch(PathPatch(Outline(pts, codes), fc="#c9dff0", ec="#8fb4d1", lw=0.8, zorder=1))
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
            for k, w in voyages.items():
                v = self.state["ships"][k]
                colour = "#c2410c" if v["takes_part"] else "#6d28d9"
                self._ship_shape(ax, w, hull_of(v["kind"]), colour)
                ax.plot([p[0] for p in w], [p[1] for p in w], color=colour, lw=1.8, ls="--", zorder=6)
                arrow(streetindex.along(w, max(0.0, _line(w) - half * 0.16))[:2], w[-1], colour)
                tag(*w[0], k, colour)
            for k, (x, y) in flights.items():
                d = self.state["drones"][k]
                colour = "#c2410c" if d["takes_part"] else "#0f766e"
                if d["does"] != "hovers" or d["takes_part"]:
                    a = [math.radians(g) for g in range(0, 361, 6)]
                    ax.plot([x + d["radius_m"] * math.cos(g) for g in a], [y + d["radius_m"] * math.sin(g) for g in a],
                            color=colour, lw=1.2, ls=":", zorder=6)
                ax.plot(x, y, marker="X", color=colour, ms=11, zorder=8)
                tag(x, y, k + (f" ({d['count']})" if d["count"] > 1 else ""), colour)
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

    @staticmethod
    def _ship_shape(ax, way, hull, colour):
        """Her outline at the start, to scale."""
        from .shippilot import outline, placed
        ring = placed(outline(hull), way[0][0], -way[0][1],
                      math.degrees(math.atan2(way[0][1] - way[-1][1], way[-1][0] - way[0][0])))
        ax.fill(ring[:, 0], -ring[:, 1], fc=colour, ec="white", lw=0.8, alpha=0.85, zorder=8)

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
