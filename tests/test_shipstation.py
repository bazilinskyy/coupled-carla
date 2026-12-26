"""What a ship's station shows and sounds: the conning panel and the radar (shipdisplay.py, incar.py), her engine and
the whistles (soundscape.py), and a steering wheel as the helm (shipinput.py)."""
import csv
import math
import types
from types import SimpleNamespace as NS

import numpy as np
import pytest
from test_shippilot import bridge
from test_ships import carla_mod, north_east  # noqa: F401
from test_stationux import Actor, Snapshot

from coupledcarla import config, shipdisplay, stationux, validate
from coupledcarla import soundscape as ss
from coupledcarla import shipmodel as sm

BARGE = {"id": "barge1", "hull": "barge", "speed_kn": 6, "route": [north_east(10, 2600), north_east(10, -2600)]}


class Control:
    def __init__(self):
        self.sent = []

    def send(self, role, msg):
        self.sent.append((role, msg))

    def broadcast(self, msg):
        self.sent.append((None, msg))

    def of(self, kind):
        return [m for _, m in self.sent if m["type"] == kind]


def sailing(folder, carla, seconds=20, **kw):
    folder.mkdir(exist_ok=True)
    sw, p, _ = bridge(folder, carla, [BARGE], **kw)
    for i in range(seconds * 5):
        sw.step(i * 0.2, 0.2)
    return sw, p


def hud(sw, p):
    c = Control()
    p.station = True
    sw.broadcast(c, 0)
    m = c.of("ship_hud")[-1]
    return dict(m, conditions=m["values"][1])


def test_the_host_sends_instruments_and_radar(tmp_path, carla_mod):  # noqa: F811
    import json
    sw, p = sailing(tmp_path / "t", carla_mod)
    m = json.loads(json.dumps(hud(sw, p)))                              # it goes over the network
    s = p.ship
    assert float(m["values"][0]["heading"]) == pytest.approx(math.degrees(s.ship.psi) % 360, abs=0.06)
    assert m["values"][0]["cpa_ship"] == "barge1" and m["conditions"]["cpa"]
    assert m["engine"]["rpm"] == pytest.approx(60 * s.ship.n, abs=0.06) and m["engine"]["inside"]
    (o,) = m["radar"]["ships"]
    other = next(x for x in sw.ships if x.name == "barge1")
    assert (o["x"], o["y"]) == pytest.approx(sm.to_carla(other.ship.x, other.ship.y, other.ship.psi)[:2], abs=0.06)
    assert math.hypot(o["vx"], o["vy"]) == pytest.approx(other.ship.speed_over_ground, abs=0.02)
    assert o["vx"] < 0 < m["radar"]["own"][3]                           # the barge comes west, she goes east
    sw.close()


def test_the_chart_is_sent_once_when_the_station_comes_up(tmp_path, carla_mod):  # noqa: F811
    sw, p = sailing(tmp_path / "t", carla_mod, seconds=1)
    c = Control()
    p.station = True
    sw.on_message({"type": "ship_camera", "role": "helm", "camera_id": 5})
    sw.broadcast(c, 0)
    sw.broadcast(c, 5)
    assert len(c.of("ship_chart")) == 1 and c.of("ship_chart")[0]["water"] == sw.shore.rings
    sw.close()


def test_an_island_is_land_and_its_pond_water():
    def box(r):
        return [[-r, -r], [r, -r], [r, r], [-r, r]]
    assert [wet for _, wet in shipdisplay.by_depth([box(10), box(100), box(50)])] == [True, False, True]


RADAR = {"own": [0, 0, 0, 5, 0, 70, 12], "ships": [
    {"id": "a", "x": 750, "y": 0, "yaw": 180, "vx": -3, "vy": 0, "l": 100, "b": 12, "cpa": 40, "tcpa": 90}]}


@pytest.mark.parametrize("orientation, at", [("north_up", (150, 100)), ("head_up", (100, 50))])
def test_radar_places_ships(orientation, at):                           # yaw 0 is east
    r = shipdisplay.Radar({"range_m": 1500, "orientation": orientation, "rect": [0, 0, 0.2]}, (1000, 600))
    r.on_message({"type": "ship_hud", "radar": RADAR})
    assert r.side == 200 and r.screen(750, 0) == pytest.approx(at)
    assert r.alarm(RADAR["ships"][0]) and not r.alarm({"cpa": 40, "tcpa": -5}) and not r.alarm({"cpa": 900, "tcpa": 60})


def station(tmp_path, displays, sound=None):
    ship = Actor(10, "static.prop.mesh", 0.0, 0.0, 0.0, 0.0)
    cmap = types.SimpleNamespace(to_opendrive=lambda: "<OpenDRIVE/>", get_waypoint=lambda loc: None)
    world = types.SimpleNamespace(get_map=lambda: cmap, get_actors=lambda ids: [ship], get_actor=lambda i: ship)
    tc = config._merge(config.DEFAULTS, {"displays": displays, "sound": sound or {}})
    welcome = {"kind": "ship", **stationux.welcome_extras(tc, {"role": "helm", "kind": "ship"}, "ship", tmp_path)}
    ux = stationux.StationUX(welcome, "helm", tmp_path / "helm", (1280, 720), headless=True, log=lambda s: None)
    ux.start(world, ship, ship, 0)
    return ux, ship


@pytest.mark.parametrize("orientation", ["north_up", "head_up"])
def test_beyond_the_map_the_radar_shows_no_land(orientation):
    pygame = pytest.importorskip("pygame")
    r = shipdisplay.Radar({"range_m": 1000, "orientation": orientation, "rect": [0, 0, 0.4]}, (1000, 600))
    r.on_message({"type": "ship_chart", "water": [[[-700, -200], [700, -200], [700, 200], [-700, 200]]],
                  "box": [-700, -700, 700, 700]})
    r.on_message({"type": "ship_hud", "radar": {"own": [-650, 0, 0, 0, 0, 100, 20], "ships": []}})
    surf = pygame.Surface((1000, 600))
    r.draw(surf)

    def shows(x, y):
        u, v = r.screen(x, y)
        got = np.array(surf.get_at((int(u), int(v))))[:3].astype(int)
        return min(("land", "water", "unknown", "hatch", "ring"), key=lambda k: np.abs(got - np.array(
            {"land": shipdisplay.LAND, "water": shipdisplay.WATER, "unknown": shipdisplay.UNKNOWN,
             "hatch": shipdisplay.HATCH, "ring": shipdisplay.RING}[k])).sum())
    assert shows(-400, 380) == "land" and shows(-310, 120) == "water"
    assert {shows(-1100, y) for y in range(-300, 301, 37)} <= {"unknown", "hatch", "ring"}


def test_the_radar_leaves_the_horizon_clear_and_has_a_key(tmp_path, carla_mod):  # noqa: F811
    pygame = pytest.importorskip("pygame")
    ux, ship = station(tmp_path, {"radar": True})
    small, top = ux.radar.side, ux.radar.at[1]
    assert top > 0.55 * 720 and top + small <= 720                          # the horizon is at 0.47 of the height
    press = [NS(type=pygame.KEYDOWN, key=pygame.K_r)]
    for show in ("large", "hidden", "normal"):
        ux.tick(Snapshot([ship]), 1.0, press)
        assert ux.radar.show == show
        assert ux.radar.at[0] + ux.radar.side <= 1280 and ux.radar.at[1] + ux.radar.side <= 720
    assert (ux.radar.side, ux.radar.at[1]) == (small, top)
    ux.stop()
    assert "radar;large" in (tmp_path / "helm_cues.csv").read_text()


def test_the_station_draws_panel_radar_and_messages(tmp_path, carla_mod):  # noqa: F811
    pygame = pytest.importorskip("pygame")
    sw, p = sailing(tmp_path / "t", carla_mod)
    ux, ship = station(tmp_path, {"cluster": True, "radar": True,
                                  "messages": [{"at": 0.0, "seconds": 5, "text": "Ferry ahead"}]})
    ux.on_message({"type": "ship_chart", "water": [[[-900, -900], [900, -900], [900, 900], [-900, 900]]]})
    ux.on_message(hud(sw, p))
    ux.tick(Snapshot([ship]), 0.0)
    assert ux.incar.displays["cluster"]["design"]["name"].startswith("Conning") and ux.wants_frames()
    assert ux.incar.values["heading"] == p.ship.instruments()[0]["heading"]
    assert ux.incar.values["message"] == "Ferry ahead"
    surf = pygame.Surface((1280, 720))
    ux.draw(surf)
    img = pygame.surfarray.array3d(surf)
    x, y, w, h = ux.incar.displays["cluster"]["rect"]
    assert img[x:x + w, y:y + h].max() > 200                            # the panel's text
    (rx, ry), n = ux.radar.at, ux.radar.side
    assert tuple(img[rx + n // 2 + 20, ry + n // 4 + 7])[2] > 30 and img[:200, :200].max() == 0
    ux.stop()
    sw.close()


def test_her_engine_and_the_whistle(tmp_path, carla_mod):  # noqa: F811
    ux, ship = station(tmp_path, {}, {"enabled": True, "environment": False, "places": False})
    levels = {}
    for rpm in (120.0, 60.0, 0.0):
        ux.on_message({"type": "ship_hud", "lines": [], "ears": [0, 0, 20, 0],
                       "engine": {"rpm": rpm, "service_rpm": 120.0, "inside": True}})
        ux.tick(Snapshot([ship]), rpm)
        levels[rpm] = ux.scape.voices_info()["ship"]
    assert levels[120.0]["ship_engine_db"] == 58.0 and levels[60.0]["ship_engine_db"] == pytest.approx(48.97, abs=0.01)
    assert levels[0.0]["ship_engine_db"] is None and levels[0.0]["ship_aux_db"] == 48.0
    ux.on_message({"type": "sound_event", "name": "whistle", "actor_id": 77, "kind": "short", "length": 90.0,
                   "x": 400.0, "y": 0.0, "z": 25.0})
    ux.stop()
    with open(tmp_path / "helm_cues.csv") as f:
        assert any("whistle" in r for r in csv.reader(f, delimiter=";"))


def test_whistles_follow_annex_iii():
    level = {length: next(w for w in ss.WHISTLE if length >= w[0])[1:] for length in (230, 200, 199, 75, 74, 20, 12)}
    assert [level[k][0] for k in level] == [143, 143, 138, 138, 130, 130, 120]
    assert level[230][1] == (70, 200) and level[75][1] == (130, 350)


def test_a_ship_that_gives_way_sounds_her_signal(tmp_path, carla_mod):  # noqa: F811
    from test_ships import make
    fleet = [dict(BARGE, colregs=True), {"id": "b", "hull": "barge", "speed_kn": 6,
                                        "route": [north_east(10, -2600), north_east(10, 2600)]}]
    for on in (False, True):
        sw, _, _ = make(carla_mod, tmp_path, fleet)
        sw.cfg["whistle"] = on
        for i in range(400 * 2):
            sw.step(i * 0.5, 0.5)
        assert any(e[0] == "ship_gives_way" for e in sw.events)
        assert [e["kind"] for e in sw.sound_events][:1] == (["short"] if on else [])
        sw.close()


def test_whistle_keys_and_the_wheel(tmp_path, carla_mod):  # noqa: F811
    from coupledcarla import shipinput as si
    sw, p = sailing(tmp_path / "t", carla_mod, seconds=1)
    sw._ordered(p.ship, si.Helm(events=["blast", "long_blast"]))
    assert [e["kind"] for e in sw.sound_events] == ["short", "long"]
    assert [e[0] for e in sw.events if e[0] == "ship_whistle"] == ["ship_whistle"] * 2
    assert si.WHEEL_AXES["rudder"][0] == 0 and set(si.WHEEL_BUTTONS) == {"ahead", "astern"}
    sw.close()


@pytest.mark.parametrize("radar, problem", [
    (True, None), ({"range_m": 800, "orientation": "head_up"}, None), ({"range_m": 0}, "range_m must be above 0"),
    ({"range": 5}, "unknown key 'range'"), ({"orientation": "south"}, "orientation must be"), (7, "needs true or"),
])
def test_radar_settings_are_checked(radar, problem):
    errors = []
    shipdisplay.check(radar, "displays radar", lambda w, m: errors.append(m))
    assert (not errors) if problem is None else problem in errors[0]


@pytest.mark.parametrize("name", ["hoek_van_holland_bridge", "hoek_van_holland_bridge_takeover",
                                  "hoek_van_holland_bridge_night", "hoek_van_holland_ship_passenger"])
def test_the_bridge_experiments_are_valid(name):
    from pathlib import Path
    raw, cfg = validate.load(Path(__file__).parents[1] / "experiments" / f"{name}.yaml")
    rep, _ = validate.check(raw, cfg, roads=False)
    assert not rep.errors


def test_a_study_with_a_ship_has_conditions_responses_and_screens(tmp_path):
    """The study tools take a ship as they take a car: factors in a Latin square, a response, three screens."""
    from pathlib import Path
    raw, cfg = validate.load(Path(__file__).parents[1] / "experiments" / "hoek_van_holland_bridge_takeover.yaml")
    more = {"conditions": {"rules": {"ships": {"colregs": True}}, "norules": {"ships": {"colregs": False}},
                           "early": {}, "late": {"patch": {"participants": {"helm": {"automation": {
                               "takeover": {"budget_s": 10}}}}}}},
            "design": {"factors": {"conduct": ["rules", "norules"], "notice": ["early", "late"]}, "order": "latin",
                       "trial": {"duration_s": 60}}}
    part = dict(raw["participants"][0], response={"button": True, "slider": True}, screens=3)
    raw = {k: v for k, v in {**raw, **more, "participants": [part]}.items() if k != "trials"}
    cfg = config._merge({k: v for k, v in cfg.items() if k != "trials"}, dict(more, participants=[part]))
    rep, plans = validate.check(raw, cfg, roads=False, participants=[1, 2])
    assert not rep.errors, rep.errors
    w = stationux.welcome_extras(config.trial_config(cfg, {}), part, "ship", tmp_path)
    assert w["cockpit"] == {"fov": None, "screens": 3}
