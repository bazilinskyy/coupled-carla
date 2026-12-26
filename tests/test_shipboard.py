"""On board: the navigation lights of the other ships (shiplights.py), contacts that move the ships (shipcontact.py), a
passenger (shiprider.py), what the host's own window shows (shippilot.ShipView) and the noise of the other ships."""
import csv
import math
from types import SimpleNamespace as NS

import numpy as np
import pytest
from test_shippilot import CHANNEL, bridge
from test_ships import FakeLogger, FakeWorld, carla_mod, north_east  # noqa: F401
from test_shipstation import Control, station
from test_stationux import Snapshot

from coupledcarla import config, shipcontact, shiplights, shiprider, stationux, takeover
from coupledcarla import shipmodel as sm
from coupledcarla import shippilot as sp

NIGHT = NS(wind_intensity=0.0, sun_altitude_angle=-20.0, fog_density=0.0, precipitation=0.0)
FEEDER = sm.preset("feeder")


# -- navigation lights ------------------------------------------------------------------------------------------------

def ship(hull=FEEDER, x=0.0, y=0.0, yaw=0.0, name="other"):
    fwd, up, _ = sp.bridge_eye(hull)
    return {"id": name, "x": x, "y": y, "z": 0.0, "yaw": yaw, "vx": 0.0, "vy": 0.0, "l": hull.lpp, "b": hull.beam,
            "fb": hull.freeboard, "lights": shiplights.fit(hull.lpp, hull.beam, hull.freeboard, fwd, up)}


@pytest.mark.parametrize("bearing, shown", [
    (0, {"masthead", "masthead aft", "red", "green"}), (10, {"masthead", "masthead aft", "green"}),
    (-10, {"masthead", "masthead aft", "red"}), (100, {"masthead", "masthead aft", "green"}),
    (-100, {"masthead", "masthead aft", "red"}), (130, {"stern"}), (180, {"stern"}), (-130, {"stern"})])
def test_which_lights_show_from_where(bearing, shown):
    a = math.radians(bearing)
    eye = (1500 * math.cos(a), 1500 * math.sin(a), 20.0)                    # yaw 0: ahead is +x, starboard +y
    lights = {n for *_, n in shiplights.seen([ship()], eye)}
    assert lights == shown


def test_the_lights_by_length_follow_the_rules():
    for name in ("KVLCC2", "KCS", "ROPAX", "CRUISE", "FEEDER", "TANKER", "BARGE", "TUG"):
        h = sm.preset(name)
        rows = {r[0]: r for r in ship(h)["lights"]}
        fore = rows["masthead"]
        assert ("masthead aft" in rows) == (h.lpp >= 50)
        assert rows["green"][3] - h.freeboard <= 0.75 * (fore[3] - h.freeboard) + 1e-9
        assert rows["green"][2] > 0 > rows["red"][2]
        if h.lpp >= 50:
            assert fore[7] == 6.0 and rows["stern"][7] == 3.0
            assert h.lpp / 2 - fore[1] <= h.lpp / 4 and fore[3] - h.freeboard >= min(12.0, max(6.0, h.beam))
            aft = rows["masthead aft"]
            assert aft[3] >= fore[3] + 4.5 and fore[1] - aft[1] >= min(100.0, h.lpp / 2) - 1e-9


def test_a_light_is_seen_to_its_range_and_less_far_in_fog():
    assert shiplights.strength(6 * 1852, 6.0) == pytest.approx(1.0)
    assert shiplights.strength(6.1 * 1852, 6.0) < 1.0 < shiplights.strength(5.9 * 1852, 6.0)
    k = shiplights.transmissivity(1000.0)
    assert k ** (1000 / 1852) == pytest.approx(0.05)                        # 5 % is left at the visibility
    assert shiplights.strength(1500, 3.0) > 1 and shiplights.strength(2500, 3.0, k) < 1
    assert shiplights.transmissivity(None) == shiplights.transmissivity(1e6) == 0.8


def test_when_lights_are_on():
    day = NS(sun_altitude_angle=30.0, fog_density=0.0, precipitation=0.0)
    assert shiplights.lit(day) == (False, None) and shiplights.lit(day, True)[0] and shiplights.lit(NIGHT)[0]
    assert not shiplights.lit(NIGHT, False)[0]
    assert shiplights.lit(NS(sun_altitude_angle=30.0, fog_density=90.0, precipitation=0.0))[0]
    assert shiplights.lit(NS(sun_altitude_angle=30.0, fog_density=0.0, precipitation=60.0))[0]


def test_a_hull_hides_the_lights_behind_it():
    far, near = ship(x=2000.0, yaw=90.0), ship(sm.preset("KVLCC2"), x=1000.0, yaw=90.0, name="wall")
    low = (0.0, 0.0, 3.0)
    assert "green" in {n for *_, n in shiplights.seen([far], low)}          # heading south, seen from the west
    assert "green" in {n for *_, i, n in shiplights.seen([far, near], low) if i == "wall"}
    hidden = dict(far, lights=[("low", 0.0, 0.0, 4.0, (255, 255, 255), -180.0, 180.0, 6.0)])
    assert not [1 for *_, i, _ in shiplights.seen([hidden, near], low) if i == "other"]
    assert [1 for *_, i, _ in shiplights.seen([hidden, near], low, own="wall") if i == "other"]


def test_the_lights_are_drawn_where_the_ship_is(tmp_path, carla_mod):  # noqa: F811
    pygame = pytest.importorskip("pygame")
    o = shiplights.Overlay()
    o.on_message({"k": 0.8, "own": "helm", "ships": [ship(x=1000.0, y=100.0, yaw=180.0)]}, 0.0)
    surf = pygame.Surface((1280, 720))
    o.draw(surf, (0.0, 0.0, 25.0, 0.0, 0.0, 0.0), 90.0, 0.0)
    img = pygame.surfarray.array3d(surf).astype(int)
    xs, ys = np.nonzero(img.sum(2))
    assert 640 + 64 - 25 < xs.min() and xs.max() < 640 + 64 + 25 and ys.max() < 380     # 100 m right at 1 km
    assert img[..., 0].max() > 200
    o.on_message({"k": 0.8, "own": "helm", "ships": [ship(x=700.0, yaw=180.0)]}, 0.0)     # head on: both sidelights
    surf.fill((0, 0, 0))
    o.draw(surf, (0.0, 0.0, 25.0, 0.0, 0.0, 0.0), 90.0, 0.0)
    img = pygame.surfarray.array3d(surf).astype(int)
    red, green = (np.nonzero((img[..., c] > 150) & (img[..., 1 - c] < 120))[0].mean() for c in (0, 1))
    assert red > green


# -- contact ----------------------------------------------------------------------------------------------------------

def bodies(a, b):
    ring = {}
    for s in (a, b):
        q = sp.placed(sp.outline(s.hull), *sm.to_carla(s.x, s.y, s.psi))
        ring[id(s)] = np.column_stack([-q[:, 1], q[:, 0]])
    return shipcontact.Body(a, a.hull), shipcontact.Body(b, b.hull), ring[id(a)], ring[id(b)]


def test_ships_that_do_not_touch_are_left_alone():
    a, b = sm.Ship(FEEDER, u=5.0), sm.Ship(FEEDER, y=FEEDER.beam + 0.1, u=5.0)
    assert shipcontact.resolve(*bodies(a, b)) is None and (a.u, b.u, a.y) == (5.0, 5.0, 0.0)


@pytest.mark.parametrize("dx, dy, psi", [(138.0, 0.0, math.pi), (60.0, 12.0, 1.2), (0.0, 20.0, 0.3), (70.0, 0.0, 1.57)])
def test_a_contact_takes_the_closing_speed_and_gives_no_energy(dx, dy, psi):
    def energy(s):
        k = 0.5 * FEEDER.rho * FEEDER.lpp ** 2 * FEEDER.draught
        i = shipcontact.Body(s, FEEDER).inv
        assert i[0] == pytest.approx(1 / (FEEDER.mass + FEEDER.mx * k))
        return 0.5 * (s.u ** 2 / i[0] + s.vm ** 2 / i[1] + s.r ** 2 / i[2])
    a, b = sm.Ship(FEEDER, u=5.0), sm.Ship(FEEDER, x=dx, y=dy, psi=psi, u=2.0)
    assert shipcontact.overlap(*bodies(a, b)[2:]) is not None
    before = energy(a) + energy(b)
    at = a.x, a.y, b.x, b.y
    A, B, ra, rb = bodies(a, b)
    hit = shipcontact.resolve(A, B, ra, rb)
    n, _, p = shipcontact.overlap(ra, rb)
    va, vb = shipcontact.Body(a, FEEDER), shipcontact.Body(b, FEEDER)
    # (the hulls moved apart since: the velocities are taken at the same places on them)
    pa, pb = (p[0] + a.x - at[0], p[1] + a.y - at[1]), (p[0] + b.x - at[2], p[1] + b.y - at[3])
    rel = sum((u - v) * m for u, v, m in zip(va.velocity(pa), vb.velocity(pb), n))
    if hit["closing_mps"] > 0:
        assert rel == pytest.approx(0.0, abs=1e-9)
        assert before - energy(a) - energy(b) == pytest.approx(hit["energy_j"], rel=1e-6)
    else:
        assert before == energy(a) + energy(b)
    assert shipcontact.overlap(ra, rb)[0][0] * (b.x - at[2]) + n[1] * (b.y - at[3]) >= 0       # b away from a


def test_a_fixed_ship_does_not_move():
    a, b = sm.Ship(FEEDER, u=5.0), sm.Ship(FEEDER, x=80.0, psi=math.pi / 2)      # into her side
    A, _, ra, rb = bodies(a, b)
    shipcontact.resolve(A, shipcontact.Body(b, FEEDER, fixed=True), ra, rb)
    assert (b.x, b.y, b.u, b.vm, b.r) == (80.0, 0.0, 0.0, 0.0, 0.0) and a.x < 0.0 and abs(a.u) < 1e-9


def ram(tmp_path, carla_mod, seconds=150, fleet=None, **ships):  # noqa: F811
    """She steams into a barge that comes the other way."""
    tmp_path.mkdir(exist_ok=True)
    fleet = fleet or [{"id": "barge1", "hull": "barge", "speed_kn": 4, "route": [north_east(6, 700), north_east(6, -900)]}]
    sw, p, _ = bridge(tmp_path, carla_mod, fleet)
    sw.contact = ships.get("contact", "participants")
    lg, least = FakeLogger(), 0.0
    for i in range(seconds * 10):
        sw.step(i * 0.1, 0.1)
        rings = [sw._ring_ne(s) for s in sw.ships[:2]]
        hit = shipcontact.overlap(*rings)
        least = max(least, hit[1] if hit else 0.0)
    sw.log_frame(lg, 1.0, 1)
    sw.close()
    return sw, p.ship, [d for _, n, d in lg.events if n == "ship_contact"], least


def test_ships_no_longer_sail_through_each_other(tmp_path, carla_mod):  # noqa: F811
    sw, me, events, depth = ram(tmp_path / "on", carla_mod)
    assert depth < 0.5 and len(events) == me.counts["contacts"] >= 1       # a second blow when they part and meet again
    assert "MJ" in events[0] and "with barge1 at 8" in events[0]
    assert me.ship.speed < 7.5 * sm.KNOT or abs(me.ship.y) > 1
    _, me, events, depth = ram(tmp_path / "off", carla_mod, contact=False)
    assert depth > 5.0 and len(events) == me.counts["contacts"] == 1 and "MJ" not in events[0]      # as before


def test_ai_ships_touch_only_when_asked(tmp_path, carla_mod):  # noqa: F811
    fleet = [{"id": "a", "hull": "barge", "speed_kn": 6, "route": [north_east(-150, -400), north_east(-150, 900)]},
             {"id": "b", "hull": "barge", "speed_kn": 6, "route": [north_east(-147, 400), north_east(-147, -900)]}]
    ends = {}
    for how in ("participants", "all"):
        sw, _, events, _ = ram(tmp_path / how, carla_mod, fleet=fleet, contact=how)
        ends[how] = [(round(s.ship.y), len(events)) for s in sw.ships if s.name in "ab"]
    assert ends["participants"][0][1] == 0 and ends["all"][0][1] == 1
    assert ends["all"][0][0] != ends["participants"][0][0]


# -- a passenger --------------------------------------------------------------------------------------------------------

FERRY = {"id": "ferry", "hull": "ropax", "speed_kn": 10, "route": [north_east(0, -800), north_east(0, 2500)]}


def board(tmp_path, carla_mod, fleet=(FERRY,), helm=False, **cfg):  # noqa: F811
    import json
    from test_ships import GEO
    part = {"role": "guest", "kind": "ship_passenger", "ship": "ferry", **cfg}
    tc = {"ships": {"fleet": list(fleet), "visual": "shapes", "environment": {"wind_mps": 0.0}, "log_every_s": 0.5},
          "simulation": {"step": 0.1}, "participants": [part]}
    (tmp_path / "scenery.json").write_text(json.dumps({"water": CHANNEL}))
    sw = sp.BridgeWorld(FakeWorld(carla_mod), None, GEO, tc, tmp_path, tmp_path, log=lambda m: None)
    p = NS(cfg=part, role="guest", kind="ship_passenger", station=bool(cfg.get("station")))
    p.actor = sw.add_rider(p)
    sw.queue = lambda c: None
    sw.start()
    return sw, p


def test_a_passenger_sails_along(tmp_path, carla_mod):  # noqa: F811
    sw, p = board(tmp_path, carla_mod, input="bot", bot={"look": [[5, 0]]})
    assert [s.name for s in sw.ships] == ["ferry"] and p.actor is sw.ships[0].visual.actor
    s, lg = sw.ships[0], FakeLogger()
    first = sw.camera_transform(p.rider)
    assert first.rotation.yaw == pytest.approx(90.0)                        # out over the starboard side: south
    assert first.location.y == pytest.approx(s.hull.beam / 2 + 0.3) and first.location.z == pytest.approx(
        s.z + s.hull.freeboard + 1.7)
    for i in range(100):
        sw.step(i * 0.1, 0.1)
        sw.log_frame(lg, i * 0.1, i)
    later = sw.camera_transform(p.rider)
    assert later.location.x - first.location.x == pytest.approx(10 * 10 * sm.KNOT, rel=0.02)
    assert later.rotation.yaw == pytest.approx(0.0, abs=0.5)                # the bot looks ahead since t = 5
    assert not sw.pilots and sw.speed_kmh(p) == pytest.approx(18.5, abs=0.5)
    m = sw.hud_message(p.rider)
    assert m["lines"] == [] and "radar" not in m and m["values"][0]["sog"] == "10.0" and not m["engine"]["inside"]
    sw.close()
    with open(tmp_path / "ship_passenger.csv") as f:
        rows = list(csv.DictReader(f, delimiter=";"))
    assert len(rows) == 100 and rows[-1]["ship"] == "ferry" and float(rows[-1]["look_deg"]) == 0.0
    assert [n for _, n, _ in lg.events].count("ship_spawn") == 1 and "ship_boarded" in [n for _, n, _ in lg.events]


def test_a_passenger_with_the_helmsman(tmp_path, carla_mod):  # noqa: F811
    sw, helm, _ = bridge(tmp_path, carla_mod)
    r = NS(cfg={"role": "guest", "ship": "helm", "view": "bridge_wing", "side": "port", "station": True}, role="guest",
           kind="ship_passenger", station=True)
    assert sw.add_rider(r) is helm.actor and r.rider.on is helm.ship
    sw.step(0.0, 0.1)
    sw.on_message({"type": "ship_input", "role": "guest", "rudder": 30, "telegraph": 4, "look": 45, "e": ["starboard"]})
    sw.step(0.1, 0.1)
    assert helm.ship.telegraph != 4 and helm.ship.helm.rudder_deg == 0.0    # a passenger cannot steer her
    assert r.rider.look == pytest.approx(4.5)
    c = Control()
    sw.broadcast(c, 0)
    assert [role for role, _ in c.sent] == ["guest"]
    with pytest.raises(ValueError, match="no ship 'nobody'"):
        sw.add_rider(NS(cfg={"ship": "nobody"}, role="x", kind="ship_passenger", station=False))
    sw.close()


@pytest.mark.parametrize("part, fleet, problem", [
    ({}, {}, None), ({"ship": "none"}, {}, "neither an id of ships.fleet"), ({}, {"start_s": 20}, "comes at 20 s"),
    ({}, {"at_end": "remove"}, "with the passenger on board"), ({"view": "mast"}, {}, "view 'mast'"),
    ({"place": [1, 2]}, {}, "needs [forward"), ({"look": "left"}, {}, "needs degrees"), ({"side": "left"}, {}, "side 'left'"),
    ({"bot": {"look": [[1]]}}, {}, "rows"), ({"input": "wheel"}, {}, "input 'wheel'"),
    ({"automation": {"route": []}}, {}, "steers nothing")])
def test_the_passengers_settings_are_checked(part, fleet, problem):
    errors = []
    p = {"role": "guest", "kind": "ship_passenger", "ship": "ferry", **part}
    shiprider.check_config({"participants": [p]}, "trial", [{**FERRY, **fleet}], lambda w, m: errors.append(m))
    assert (errors == []) if problem is None else problem in errors[0]


# -- the host's own window ------------------------------------------------------------------------------------------------

def host_view(sw, p, tmp_path, window, **displays):
    """A ShipView without a server: its camera is a stand-in."""
    camera = NS(id=7, transform=sw.camera_transform(getattr(p, "rider", p.ship)), listen=lambda f: None,
                stop=lambda: None, destroy=lambda: None)
    camera.get_transform = lambda: camera.transform
    bp = NS(has_attribute=lambda k: k == "post_process_profile", set_attribute=lambda k, v: None)
    w = NS(get_blueprint_library=lambda: NS(find=lambda n: bp), spawn_actor=lambda *a, **k: camera,
           get_weather=sw.world.get_weather, get_actors=lambda ids: [], get_snapshot=lambda: [])
    real, sw.world = sw.world, w
    sw.tc = config._merge(config.DEFAULTS, {**sw.tc, "displays": displays})
    view = sp.ShipView(sw, getattr(p, "rider", p.ship), window=window, save_dir=tmp_path, save_every_s=1.0, trial=0)
    sw.world = real
    return view, camera


@pytest.fixture
def dummy_video(monkeypatch):
    monkeypatch.setenv("SDL_VIDEODRIVER", "dummy")
    monkeypatch.setenv("SDL_AUDIODRIVER", "dummy")
    return pytest.importorskip("pygame")


@pytest.mark.parametrize("displays, cluster", [({}, True), ({"cluster": False, "radar": False}, False)])
def test_the_window_shows_the_panel_and_the_radar(tmp_path, carla_mod, dummy_video, displays, cluster):  # noqa: F811
    pygame = dummy_video
    sw, p, _ = bridge(tmp_path, carla_mod, [{"id": "barge1", "hull": "barge", "speed_kn": 6,
                                             "route": [north_east(10, 2000), north_east(10, -2000)]}])
    view, camera = host_view(sw, p, tmp_path, True, **displays)
    assert (view.ux.radar is not None) == cluster and (view.ux.incar is not None) == cluster
    sw.step(0.0, 0.1)
    view._on_image(NS(raw_data=bytes(1280 * 720 * 4), height=720, width=1280, transform=camera.transform))
    p.actor.get_velocity = lambda: NS(x=0, y=0)
    view.render(["", "t 0.1 s", "", "TAKE OVER"])
    img = pygame.surfarray.array3d(view.screen)
    assert (img[900:, 360:].max() > 0) == cluster                           # the radar, lower right
    assert img[:300, 12:60].max() > 200                                     # the clock and the study's line stay
    assert (img[:300, 90:200].max() > 200) == (not cluster)                 # text lines only without the panel
    if cluster:
        assert view.ux.incar.values["heading"] == "090.0" and view.ux.radar.state["ships"][0]["id"] == "barge1"
    view.destroy()
    sw.close()


def test_saved_frames_carry_the_displays_and_the_lights(tmp_path, carla_mod, dummy_video):  # noqa: F811
    Image = pytest.importorskip("PIL.Image")
    sw, p, _ = bridge(tmp_path, carla_mod, [{"id": "barge1", "hull": "barge", "speed_kn": 6,
                                             "route": [north_east(-60, 900), north_east(-60, -900)]}])
    sw.world.get_weather = lambda: NIGHT
    view, camera = host_view(sw, p, tmp_path, False, radar=True)
    assert view.ux.scape is None
    for i in range(3):
        sw.step(i * 0.1, 0.1)
        view._on_image(NS(raw_data=bytes(1280 * 720 * 4), height=720, width=1280, frame=i, timestamp=float(i),
                          transform=sw.camera_transform(p.ship)))
        view.render([])
    assert sw.shining and ("ship_lights", "", "on") in sw.events
    files = sorted(tmp_path.glob("ship_helm_*.jpg"))
    img = np.asarray(Image.open(files[-1])).astype(int)
    assert len(files) == 3 and img[600:, 1000:].max() > 100                 # the radar
    assert img[250:420, 640:880].max() > 150                                # the barge's lights, a little to starboard
    view.destroy()
    sw.close()


@pytest.mark.parametrize("window", [True, False])
def test_the_take_over_request_is_seen_heard_and_logged(tmp_path, carla_mod, dummy_video, window, monkeypatch):  # noqa: F811
    pygame = dummy_video
    Image = pytest.importorskip("PIL.Image")
    beeps = []
    monkeypatch.setattr(takeover.StationTakeOver, "beep", lambda self: beeps.append(self.state))
    auto = {"route": [north_east(0, 0), north_east(0, 2500)], "speed_kn": 8, "takeover": {"at_s": 0.3, "budget_s": 30}}
    sw, p, _ = bridge(tmp_path, carla_mod, automation=auto)
    tor = takeover.TakeOver("helm", takeover.spec(auto, "ship"), lambda *a: None)
    sw.tors = {"helm": tor}
    view, camera = host_view(sw, p, tmp_path, window)
    view.keep_every = 100.0                                                 # of the usual pictures only the first
    p.actor.get_velocity = lambda: NS(x=0, y=0)
    for i in range(12):
        t = i * 0.1
        tor.tick(t)
        sw.step(t, 0.1)
        view._on_image(NS(raw_data=bytes(1280 * 720 * 4), height=720, width=1280, frame=i, timestamp=t,
                          transform=camera.transform))
        view.render(["", "", ""])
    assert tor.state == takeover.REQUESTED
    if window:
        assert beeps[0] == takeover.AUTOMATED and beeps[-1] == takeover.REQUESTED
        img = pygame.surfarray.array3d(view.screen).swapaxes(0, 1)
    else:
        files = sorted(tmp_path.glob("ship_helm_*.jpg"))
        assert len(files) == 2 and not beeps                                # the first, and one of the warning
        img = np.asarray(Image.open(files[-1]))
    box = img[215:315, 400:880].astype(int)                                 # the red TAKE OVER in the middle
    assert (box[..., 0] - box[..., 1]).max() > 60 and box.min(axis=2).max() > 200
    view.destroy()
    sw.close()
    rows = list(csv.DictReader(open(tmp_path / "host_helm_cues.csv"), delimiter=";"))
    got = [r for r in rows if r["kind"] == "takeover_request"]
    assert len(got) == 1 and float(got[0]["sim_time"]) == pytest.approx(0.3, abs=0.11)
    assert got[0]["detail"] == "budget 30 s, beeps"


def test_a_passenger_at_the_window_sees_no_conning_panel(tmp_path, carla_mod, dummy_video):  # noqa: F811
    sw, p = board(tmp_path, carla_mod)
    view, _ = host_view(sw, p, tmp_path, True)
    assert view.ux.radar is None and view.ux.incar is None and view.ux.lights is not None
    view.destroy()
    sw.close()


# -- sound ----------------------------------------------------------------------------------------------------------------

def source(d, share=1.0, stw=5.0):
    return {"id": 3, "x": 0.0, "y": d, "z": 0.0, "yaw": 0.0, "vx": 0.0, "vy": 0.0, "l": 100.0, "b": 20.0, "fb": 5.0,
            "rpm": 100.0, "share": share, "stw": stw}


def test_other_ships_are_heard_on_board(tmp_path, carla_mod):  # noqa: F811
    ux, actor = station(tmp_path, {}, {"enabled": True, "environment": False, "places": False})

    def level(*sources, t=1.0):
        ux.on_message({"type": "ship_hud", "lines": [], "ears": [0, 0, 6, 0], "sources": list(sources),
                       "engine": {"rpm": 0.0, "service_rpm": 120.0, "inside": False, "above_water": 6.0}})
        ux.tick(Snapshot([actor]), t)
        return ux.scape.voices_info().get(("ship", 3))
    near, far = level(source(200.0)), level(source(800.0), t=2.0)
    assert near["engine_db"] - far["engine_db"] > 10.0 and near["wave_db"] > far["wave_db"]
    still = level(source(200.0, share=0.0, stw=0.0), t=3.0)
    assert "wave_db" not in still and near["engine_db"] - still["engine_db"] == pytest.approx(10.0, abs=0.1)
    assert level(source(1600.0), t=4.0) is None and not [k for k in ux.scape.mixer.keys() if k[0] == "ship"]
    ux.stop()


def test_a_ship_at_25_m_is_as_loud_as_the_limit(tmp_path, carla_mod):  # noqa: F811
    ux, actor = station(tmp_path, {}, {"enabled": True, "environment": False, "places": False})
    o = source(35.0, stw=0.0)
    o["fb"] = -9.0                                                          # the engine at the water's height, abeam
    ux.on_message({"type": "ship_hud", "lines": [], "ears": [-40.0, 0, 1.5, 0], "sources": [o],
                   "engine": {"rpm": 0.0, "service_rpm": 120.0, "inside": False, "above_water": 1.5}})
    ux.tick(Snapshot([actor]), 1.0)
    assert ux.scape.voices_info()[("ship", 3)]["engine_db"] == pytest.approx(70.0, abs=2.5)
    ux.stop()


def test_people_ashore_hear_ships_when_asked(tmp_path, carla_mod):  # noqa: F811
    sw, p, _ = bridge(tmp_path, carla_mod, [dict(FERRY, id="f")])
    sw.step(0.0, 0.1)
    for want, n in (("auto", 0), (True, 1)):
        c = Control()
        sw.tc["sound"] = {"ships": want}
        sw.broadcast(c, 0)
        assert len(c.of("ship_sounds")) == n
    assert {s["id"] for s in c.of("ship_sounds")[0]["sources"]} == {0, 1}
    ux = stationux.StationUX({"kind": "pedestrian"}, "ped", tmp_path / "ped", (640, 360), headless=True, log=lambda s: None)
    ux.on_message(c.of("ship_sounds")[0])
    assert len(ux.others) == 2
    sw.close()


# -- settings -------------------------------------------------------------------------------------------------------------

@pytest.mark.parametrize("more, problem", [
    ({"contact": "all", "lights": True}, None), ({"contact": False, "lights": False}, None),
    ({"contact": "some"}, "contact"), ({"lights": "dim"}, "lights")])
def test_contact_and_lights_settings_are_checked(more, problem):
    from coupledcarla import ships
    errors = []
    ships.check_config({"ships": {"fleet": [], **more}}, "trial", lambda w, m: errors.append(w), lambda w, m: None,
                       lambda *a: None)
    assert (not errors) if problem is None else problem in errors[0]
