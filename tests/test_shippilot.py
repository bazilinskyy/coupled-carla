"""A participant at a ship's helm (shipinput.py, shippilot.py): the keys, the bot, her orders in the model, CPA, the
shore and contacts, the cameras, the logs, the station's messages and the config checks. No CARLA, no network."""
import csv
import json
import math
from types import SimpleNamespace as NS

import numpy as np
import pytest
from test_ships import GEO, FakeLogger, FakeWorld, carla_mod, north_east  # noqa: F401

from coupledcarla import shipinput as si
from coupledcarla import shipmodel as sm
from coupledcarla import shippilot as sp

K = NS(**{f"K_{n}": n for n in ("a", "d", "x", "w", "s", "h", "c", "z", "UP", "LEFT", "RIGHT", "ESCAPE", "SPACE", "p")})
CHANNEL = [{"level": 1.5, "rings": [[[-3000, -300], [3000, -300], [3000, 300], [-3000, 300]],
                                    [[500, 100], [600, 100], [600, 200], [500, 200]]]}]      # an island in it


def bridge(tmp_path, carla_mod, fleet=(), water=CHANNEL, env=None, **part):  # noqa: F811
    """A participant heading east along the channel, 0 m north, 0 m east unless told otherwise."""
    cfg = {"role": "helm", "kind": "ship", "hull": "feeder", "input": "bot", "speed_kn": 8.0,
           "spawn": dict(zip(("lat", "lon"), north_east(0.0, 0.0)), heading=90.0), **part}
    tc = {"ships": {"fleet": list(fleet), "visual": "shapes", "environment": env or {"wind_mps": 0.0},
                    "log_every_s": 0.5}, "simulation": {"step": 0.1}, "participants": [cfg],
          "map": {"bbox": north_east(-1000.0, -2900.0) + north_east(1000.0, 2900.0)}}
    (tmp_path / "scenery.json").write_text(json.dumps({"water": water}))
    world = FakeWorld(carla_mod)
    sw = sp.BridgeWorld(world, None, GEO, tc, tmp_path, tmp_path, log=lambda m: None)
    p = NS(cfg=cfg, role="helm", kind="ship", station=bool(cfg.get("station")))
    p.actor = sw.add_pilot(p)
    sent = []
    sw.queue = sent.append
    sw.start()
    return sw, p, sent


def rows(path):
    with open(path) as f:
        return list(csv.DictReader(f, delimiter=";"))


# -- the helm ----------------------------------------------------------------------------------------------------

def test_keys_give_standing_orders():
    kb = si.HelmKeys(telegraph=2)
    none = lambda key: False  # noqa: E731
    assert kb.keys(none, [], K, 0.0).telegraph is None              # nothing rung yet: the ship keeps what she has
    h = kb.keys(none, ["d", "d", "w"], K, 0.1)
    assert (h.rudder_deg, h.telegraph) == (10.0, 3)
    h = kb.keys(none, [], K, 5.0)
    assert (h.rudder_deg, h.telegraph) == (10.0, 3)                 # released keys leave the orders standing
    for k in range(9):
        h = kb.keys(none, ["s"], K, 5.1 + k)
    assert h.telegraph == -4 and si.order_name(h.telegraph) == "full astern"
    assert kb.keys(none, ["x"], K, 20.0).rudder_deg == 0.0
    kb.keys(lambda key: key == "a", ["a"], K, 21.0)
    for k in range(1, 201):
        h = kb.keys(lambda key: key == "a", [], K, 21.0 + 0.05 * k)
    assert h.rudder_deg == -35.0                                    # held: on to hard over, no further
    h = kb.keys(lambda key: key == "RIGHT", ["h"], K, 32.0)
    assert h.autopilot and h.rudder_deg == 0.0 and h.look > 0
    assert kb.keys(none, ["a", "c", "ESCAPE"], K, 32.1).events == ["port", "view", "quit"]


def test_telegraph_orders_by_name_and_step():
    assert si.order_index("Half ahead") == 3 and si.order_index("stop") == 0 and si.order_index(-4) == -4
    for bad in ("flank speed", 5, 1.5, True):
        with pytest.raises(ValueError):
            si.order_index(bad)


def test_the_bot_steers_by_hand_and_back():
    b = si.BotHelm(path=[(0, 0)], engine=[[30, "stop"], [10, "half ahead"]], rudder=[[20, -10], [25, "auto"]])
    assert b.orders(5).telegraph is None and b.orders(5).autopilot
    assert b.orders(12).telegraph == 3 and b.orders(40).telegraph == 0
    assert b.orders(21).rudder_deg == -10 and not b.orders(21).autopilot and b.orders(26).autopilot


def test_the_window_s_keyboard_and_a_station_s_sync(monkeypatch):
    pygame = pytest.importorskip("pygame")
    monkeypatch.setenv("SDL_VIDEODRIVER", "dummy")
    pygame.init()
    pygame.display.set_mode((64, 64))
    try:
        helm = si.PygameHelm("keyboard")
        helm.sync(2, 45.0)                                          # the host's telegraph stands at slow ahead
        for key in (pygame.K_w, pygame.K_d):
            pygame.event.post(pygame.event.Event(pygame.KEYDOWN, key=key))
        h = helm.poll(pygame.event.get())
        assert (h.telegraph, h.rudder_deg) == (3, 5.0)
        assert helm.poll([]).message()["telegraph"] == 3
    finally:
        pygame.quit()


def test_a_message_is_held_to_what_a_ship_can_be_ordered():
    h = si.Helm(12.0, 3, True, 45.0, ["view", "quit"])
    m = h.message()
    assert m["e"] == ["view"]
    back = si.Helm.from_message(m)
    assert (back.rudder_deg, back.telegraph, back.autopilot, back.look) == (12.0, 3, True, 45.0)
    wild = si.Helm.from_message({"rudder": 400, "telegraph": 77, "look": float("nan"), "e": ["sink", "view"]})
    assert (wild.rudder_deg, wild.telegraph, wild.look, wild.events) == (35.0, 4, 0.0, ["view"])


# -- geometry ------------------------------------------------------------------------------------------------------

def test_closest_approach():
    assert sp.closest_approach((0, 0), (5, 0), (1000, 100), (-5, 0)) == pytest.approx((100.0, 100.0))
    assert sp.closest_approach((0, 0), (-5, 0), (1000, 0), (5, 0)) == pytest.approx((1000.0, 0.0))     # opening
    assert sp.closest_approach((0, 0), (5, 0), (30, 40), (5, 0)) == pytest.approx((50.0, 0.0))         # same way


def test_outlines_and_gaps():
    ring = sp.outline(sm.FEEDER)
    assert ring[:, 0].max() == pytest.approx(70.0) and np.abs(ring[:, 1]).max() == pytest.approx(11.25)
    a = sp.placed(ring, 0.0, 0.0, 0.0)
    assert sp.gap(a, sp.placed(ring, 0.0, 50.0, 0.0)) == pytest.approx(50.0 - 22.5)
    assert sp.gap(a, sp.placed(ring, 200.0, 0.0, 0.0)) == pytest.approx(60.0, abs=4.0)     # bow to (narrower) stern
    assert sp.gap(a, sp.placed(ring, 0.0, 10.0, 90.0)) == 0.0                              # across her
    assert sp.gap(a, sp.placed(0.1 * ring, 0.0, 0.0, 0.0)) == 0.0                          # one inside the other


def test_the_shore_is_the_water_s_edge_with_its_islands():
    shore = sp.Shore(CHANNEL, 1.5, ((-2900, -1000), (2900, 1000)))
    pts = np.array([[0.0, 0.0], [550.0, 150.0], [2995.0, 0.0]])       # mid-channel, the island, the map's end
    assert shore.on_land(pts) == 1
    assert shore.distance(pts[:1]) == pytest.approx(300.0)
    assert shore.distance(np.array([[2890.0, 0.0]])) == pytest.approx(300.0)       # not the 110 m to the map's end
    assert not sp.Shore(CHANNEL, 20.0).known and sp.Shore([], 0.0).distance(pts) is None
    bent = [{"level": 0.0, "rings": [[[-3000, -300], [0, -250], [3000, -300], [3000, 300], [-3000, 300]]]}]
    assert sp.Shore(bent, 0.0).distance(np.array([[0.0, -200.0]])) == pytest.approx(50.0, abs=0.1)


@pytest.mark.parametrize("name", sorted(set(sm.PRESETS) - {"kvlcc2_l7"}))
def test_the_eye_stands_clear_of_the_mesh_at_the_wheelhouse_window(name):
    """bridge_eye repeats the formulas of tools/ship_mesh.py: held against the mesh's own bridge."""
    from tools import ship_mesh
    hull = sm.preset(name)
    m, f, info = ship_mesh.build_ship(hull)
    x, z, wing = sp.bridge_eye(hull)
    assert 0.0 < x - info["bridge_x"] < 0.02 * hull.lpp + 1.0
    assert info["bridge_z"] - 3.5 < z < info["bridge_z"]
    assert wing <= hull.beam / 2


# -- under way -------------------------------------------------------------------------------------------------------

def sail(sw, t0, t1, lg=None, dt=0.1):
    lg = lg or FakeLogger()
    for k in range(int(round(t0 / dt)), int(round(t1 / dt))):
        sw.step(k * dt, dt)
        sw.log_frame(lg, k * dt, k)
    return lg


def test_engine_orders_stop_her_and_send_her_astern(carla_mod, tmp_path):  # noqa: F811
    sw, p, sent = bridge(tmp_path, carla_mod, speed_kn=6.0,
                         bot={"engine": [[5, "half ahead"], [30, "stop"], [40, "full astern"]]})
    assert p.ship.telegraph == 1                                  # 6 of 18 kn: nearest dead slow (0.3)
    lg = sail(sw, 0, 40)
    assert p.ship.telegraph == 0 and p.ship.ship.u > 0
    sail(sw, 40, 300, lg)
    sw.close()
    assert p.ship.ship.u < -1.0 and p.ship.ship.n < 0
    assert [d for _, n, d in lg.events if n == "ship_telegraph"] == ["helm half ahead", "helm stop",
                                                                     "helm full astern"]
    r = rows(tmp_path / "ship_bridge.csv")
    assert len(r) == 3000 and list(r[0]) == sp.LOG_COLUMNS        # every tick
    assert min(float(x["surge_kn"]) for x in r) < -2 < 5 < max(float(x["surge_kn"]) for x in r)


def test_the_bot_follows_its_path_and_takes_it_up_again_after_hand_steering(carla_mod, tmp_path):  # noqa: F811
    path = [north_east(0.0, 700.0), north_east(-150.0, 1500.0), north_east(-150.0, 2500.0)]
    sw, p, _ = bridge(tmp_path, carla_mod, bot={"path": path, "rudder": [[250, 5], [260, "auto"]]})
    sail(sw, 0, 251)
    assert p.ship.pilot is None and p.ship.ship.rudder_cmd == pytest.approx(math.radians(5))
    sail(sw, 251, 520)
    assert p.ship.pilot is not None and p.ship.ship.y > 1700
    assert p.ship.pilot.waypoints == p.ship.input.path and len(p.ship.input.path) < 3      # not back to the first
    assert abs(math.degrees(p.ship.ship.psi) - 90.0) < 10.0       # on the last leg, eastward


def test_a_person_steers_by_hand_and_with_the_autopilot(carla_mod, tmp_path):  # noqa: F811
    sw, p, _ = bridge(tmp_path, carla_mod, station=True, input="keyboard", water=[])
    say = lambda **m: sw.on_message({"type": "ship_input", "role": "helm", **m})  # noqa: E731
    assert say(rudder=20, telegraph=2)
    sail(sw, 0, 60)
    s = p.ship
    assert math.degrees(s.ship.delta) == pytest.approx(20) and s.ship.r > 0
    assert math.degrees(s.ship.psi) % 360 > 95                    # to starboard
    say(rudder=0, telegraph=2, autopilot=True)
    held = s.pilot.heading
    say(rudder=0, telegraph=2, autopilot=True, e=["port", "port", "view", "wing"])
    assert s.pilot.heading == pytest.approx(held - math.radians(2)) and (s.view, s.wing) == ("bridge_wing", -1)
    sail(sw, 60, 400)
    assert math.degrees(sm.wrap(s.ship.psi - s.pilot.heading)) == pytest.approx(0.0, abs=0.5)
    assert not sw.on_message({"type": "drone_input"}) and not sw.quit
    assert say(rudder="hard over")                                # nonsense is dropped, the orders stand
    assert s.pilot is not None


def test_cpa_and_contact_with_an_ai_ship(carla_mod, tmp_path):  # noqa: F811
    meet = {"id": "meeting", "hull": "barge", "speed_kn": 8, "route": [north_east(0.0, 1500.0), north_east(0.0, -900.0)]}
    late = {"id": "late", "hull": "tug", "speed_kn": 5, "start_s": 1e6,
            "route": [north_east(200.0, 0.0), north_east(200.0, 900.0)]}
    sw, p, _ = bridge(tmp_path, carla_mod, fleet=[meet, late])
    lg = sail(sw, 0, 240)
    summary = sw.summary()
    sw.close()
    first = rows(tmp_path / "ship_bridge.csv")[0]
    assert first["cpa_ship"] == "meeting" and float(first["cpa_m"]) < 1.0
    assert float(first["tcpa_s"]) == pytest.approx(1500 / (16 * sm.KNOT), rel=0.02)
    assert [d for _, n, d in lg.events if n == "ship_contact"] and p.ship.counts["contacts"] >= 1
    assert summary["participants"]["helm"]["least_gap"]["meeting"]["m"] == 0.0
    cpa = rows(tmp_path / "ship_cpa.csv")
    assert {r["ship"] for r in cpa} == {"meeting"}                # one that has not sailed yet is not watched
    assert float(cpa[0]["relative_bearing_deg"]) == pytest.approx(0.0, abs=0.5)


def test_the_shore_stops_her_and_she_backs_off(carla_mod, tmp_path):  # noqa: F811
    spawn = dict(zip(("lat", "lon"), north_east(0.0, 0.0)), heading=0.0)      # across the channel, to its north side
    sw, p, _ = bridge(tmp_path, carla_mod, spawn=spawn, bot={"engine": [[150, "full astern"]]})
    lg = sail(sw, 0, 150)
    s = p.ship
    assert s.aground and s.ship.speed < 0.05 and s.counts["aground"] == 1
    assert s.ship.x == pytest.approx(300.0 - 70.0, abs=1.0)       # her bow at the bank
    assert "AGROUND" in sw.hud(s)[-1]
    sail(sw, 150, 260, lg)
    assert not s.aground and s.ship.u < 0 and s.ship.x < 229.0
    assert sum(n == "ship_aground" for _, n, _ in lg.events) == 1


def test_the_camera_stands_on_the_bridge(carla_mod, tmp_path):  # noqa: F811
    sw, p, sent = bridge(tmp_path, carla_mod, station=True, input="keyboard",
                         fleet=[{"id": "ai", "hull": "kcs", "route": [north_east(200, -900), north_east(200, 900)]}])
    s = p.ship
    fwd, up, wing = s.eye
    tf = sw.camera_transform(s)
    assert (tf.location.x, tf.location.y, tf.location.z) == pytest.approx((fwd, 0.0, 1.5 + up)) and tf.rotation.yaw == 0
    s.view = "bridge_wing"
    assert sw.camera_transform(s).location.y == pytest.approx(wing + 0.6)       # starboard is south, going east
    s.view = "chase"
    assert sw.camera_transform(s).location.x < -sm.FEEDER.lpp / 2
    sw.on_message({"type": "ship_camera", "role": "helm", "camera_id": 77})
    sail(sw, 0, 0.1)
    assert [c for c in sent if c[1] == 77]
    got = []
    sw.broadcast(NS(send=lambda role, msg: got.append((role, msg))), 5)
    assert got.pop(0) == ("helm", sw.chart())       # once, for the radar
    assert got[0][0] == "helm" and got[0][1]["type"] == "ship_hud" and got[0][1]["telegraph"] == s.telegraph
    text = "\n".join(got[0][1]["lines"])
    for word in ("HDG", "ROT", "SPEED", "RUDDER", "ENGINE", "CPA", "SHORE"):
        assert word in text


def test_records_name_the_participant_s_ship(carla_mod, tmp_path):  # noqa: F811
    sw, p, _ = bridge(tmp_path, carla_mod,
                      fleet=[{"id": "ai", "hull": "kcs", "route": [north_east(200, -900), north_east(200, 900)]}])
    sail(sw, 0, 1)
    assert [(r[0], r[1]) for r in sw.records()] == [("helm", "ship"), ("ai", "ship_ai")]
    assert p.ship.map_pose()[3] == pytest.approx(8 * sm.KNOT, rel=0.05) and sw.speed_kmh(p) > 10


# -- config --------------------------------------------------------------------------------------------------------

def check(**part):
    cfg = {"role": "helm", "kind": "ship", "hull": "feeder", "spawn": {"lat": 51.97, "lon": 4.12}, **part}
    errors, warns = [], []
    sp.check_config({"participants": [cfg]}, "trial 1", 300, lambda w, m: errors.append(f"{w}: {m}"),
                    lambda w, m: warns.append(f"{w}: {m}"), lambda w, pts, kind: None)
    return errors, warns


def test_config_checks():
    from coupledcarla.ships import has_ships
    assert has_ships({"participants": [{"kind": "ship"}]}) and not has_ships({"participants": [{"kind": "driver"}]})
    assert check() == ([], [])
    assert check(water_depth_m=16, telegraph=[0.2, 0.4, 0.6, 1.0], input="wheel", view="chase",
                 bot={"path": [[51.97, 4.12]], "engine": [[1, "stop"]], "rudder": [[5, 10], [9, "auto"]]}) == ([], [])
    for bad, word in (({"hull": "yacht"}, "yacht"), ({"spawn": None}, "spawn"), ({"input": "rc"}, "rc"),
                      ({"view": "fpv"}, "fpv"), ({"speed_kn": -3}, "speed_kn"), ({"water_depth_m": 8.5}, "8.5"),
                      ({"telegraph": [1, 0.5]}, "telegraph"), ({"bot": {"engine": [[3, "warp"]]}}, "warp"),
                      ({"bot": {"rudder": [[3, 60]]}}, "60"), ({"bot": {"sticks": []}}, "sticks"),
                      ({"wing": "left"}, "left")):
        errors, _ = check(**bad)
        assert len(errors) == 1 and word in errors[0], (bad, errors)
    assert check(hull="barge", water_depth_m=5)[1] and check(bot={"engine": [[999, "stop"]]})[1]


def test_the_example_is_valid():
    from pathlib import Path

    import yaml

    from coupledcarla import config, ships
    f = Path(__file__).parents[1] / "experiments" / "hoek_van_holland_bridge.yaml"
    cfg = yaml.safe_load(f.read_text())
    assert ships.has_ships(config._merge(config.DEFAULTS, cfg))
    part = cfg["participants"][0]
    errors, warns = [], []
    sp.check_config(cfg, "", 330, lambda *e: errors.append(e), lambda *e: warns.append(e), lambda *a: None)
    assert part["kind"] == "ship" and not errors and not warns
