"""tools/realism_check.py render against a fake CARLA (no server): camera sizes, placement on the ground, the frame it
keeps after the settle ticks, the files it writes, and that it leaves the server's settings as they were."""
import argparse
import csv
import sys
import types
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "tools"))

NET = """<net version="1.20"><location netOffset="0.00,0.00" convBoundary="-800,-800,800,800"
 origBoundary="0,0,0,0" projParameter="+proj=tmerc +lat_0=51.443 +lon_0=5.4815 +k=1 +x_0=0 +y_0=0 +datum=WGS84
 +units=m +no_defs"/></net>"""


def fake_carla():
    c = types.ModuleType("carla")

    class Location:
        def __init__(self, x=0.0, y=0.0, z=0.0):
            self.x, self.y, self.z = x, y, z

    class Rotation:
        def __init__(self, pitch=0.0, yaw=0.0, roll=0.0):
            self.pitch, self.yaw, self.roll = pitch, yaw, roll

    class Transform:
        def __init__(self, location=None, rotation=None):
            self.location, self.rotation = location or Location(), rotation or Rotation()

    class BP:
        def __init__(self, id_):
            self.id, self.attrs = id_, {}

        def has_attribute(self, k):
            return k in ("image_size_x", "image_size_y", "fov", "post_process_profile")

        def set_attribute(self, k, v):
            self.attrs[k] = v

    class Image:
        def __init__(self, frame, w, h, value):
            self.frame, self.width, self.height = frame, w, h
            self.raw_data = bytes(np.full((h, w, 4), value, np.uint8))

    class Sensor:
        def __init__(self, world, bp, tf):
            self.world, self.bp, self.tf, self.cb, self.alive = world, bp, tf, None, True
            self.w, self.h = int(bp.attrs["image_size_x"]), int(bp.attrs["image_size_y"])

        @property
        def is_listening(self):
            return self.cb is not None

        def listen(self, cb):
            self.cb = cb

        def stop(self):
            self.cb = None

        def set_transform(self, tf):
            self.tf = tf
            self.world.moved_at = self.world.frame

        def destroy(self):
            self.alive = False

    class Map:
        name = "Carla/Maps/Twins/EhvCentre/EhvCentre"

        def get_waypoint(self, loc, project_to_road=True, lane_type=None):
            return types.SimpleNamespace(transform=Transform(Location(loc.x, loc.y, 16.0)))

    class World:
        def __init__(self):
            self.frame, self.moved_at, self.sensors, self.settings = 100, 0, [], types.SimpleNamespace(
                synchronous_mode=False, fixed_delta_seconds=None)
            self.applied = []

        def get_map(self):
            return Map()

        def get_settings(self):
            return types.SimpleNamespace(**vars(self.settings))

        def apply_settings(self, s):
            self.applied.append((s.synchronous_mode, s.fixed_delta_seconds))
            self.settings = s

        def get_blueprint_library(self):
            return types.SimpleNamespace(find=BP)

        def spawn_actor(self, bp, tf):
            s = Sensor(self, bp, tf)
            self.sensors.append(s)
            return s

        def tick(self):
            self.frame += 1
            for s in self.sensors:
                if s.cb:     # RGB: the number of ticks since the last move (auto exposure); labels: tag 3
                    s.cb(Image(self.frame, s.w, s.h, 3 if "semantic" in s.bp.id else min(250, self.frame - self.moved_at)))
            return self.frame

        def get_spectator(self):
            return types.SimpleNamespace(set_transform=lambda tf: None)

        def ground_projection(self, loc, dist):
            return types.SimpleNamespace(location=Location(loc.x, loc.y, 15.5))

        def get_weather(self):
            return types.SimpleNamespace(sun_altitude_angle=30.0, sun_azimuth_angle=180.0, cloudiness=10.0,
                                         fog_density=0.0)

    class Client:
        def __init__(self, host, port):
            self.world = World()
            c.last = self

        def set_timeout(self, t):
            pass

        def get_world(self):
            return self.world

        def apply_batch_sync(self, cmds, sync=False):
            return []

    c.Location, c.Rotation, c.Transform, c.Client = Location, Rotation, Transform, Client
    c.LaneType = types.SimpleNamespace(Any=0)
    c.command = types.SimpleNamespace(DestroyActor=lambda i: ("destroy", i))
    return c


def _render_setup(tmp_path, monkeypatch, carla):
    import realism_check as T
    from coupledcarla import realism as R
    mdir = tmp_path / "map"
    mdir.mkdir()
    (mdir / "geo.net.xml").write_text(NET)
    cfg = {"map": {"carla_level": "EhvCentre", "name": "eindhoven_twin"}, "simulation": {}}
    monkeypatch.setattr(T, "_map", lambda exp: (cfg, mdir, [51.436, 5.47, 51.45, 5.493]))
    out = tmp_path / "out"
    views = []
    for i, (lat, lon, head) in enumerate([(51.443, 5.4815, 90.0), (51.4432, 5.4817, 0.0)]):
        views.append({"id": f"v{i}", "source": "panoramax", "src_id": str(i), "kind": "pano", "lat": lat, "lon": lon,
                      "heading": head, "pitch": 0.0, "roll": 0.0, "hfov": 90.0, "width": 64, "height": 36,
                      "height_m": 2.1, "projection": "equirect", "src_heading": head, "utc": "", "local_time": "",
                      "sun_alt": "", "url": "", "url_sd": "", "page": "", "licence": "", "author": "", "camera": "",
                      "sequence": "", "accuracy_m": ""})
    R.write_views(out / "views.csv", views)
    args = argparse.Namespace(experiment="x", out=str(out), yaw_margin=12.0, pitch_margin=6.0, sd=False,
                              sources="panoramax", refresh=False, spacing=20, pano_offsets="0", max_views=0,
                              action_cams=False, size=64, host="h", port=1, delta=0.05, settle=6, first_settle=9,
                              profile="Dashcam", weather="fixed", budget_min=10, no_scenery=True, no_parked=True,
                              again=False, moving_cars=0, seed=1, look="capture", ev_bias=0.0, camera_attr="",
                              cloud_scale=None)
    return T, R, out, args


def test_render_with_a_fake_server(tmp_path, monkeypatch):
    pytest.importorskip("sumolib")      # Geo reads the net with sumolib
    carla = fake_carla()
    monkeypatch.setitem(sys.modules, "carla", carla)
    T, R, out, args = _render_setup(tmp_path, monkeypatch, carla)
    T.cmd_render(args)
    from PIL import Image
    w, h, f = R.wide_size(64, 36, 90.0, 12.0, 6.0)
    rgb = np.asarray(Image.open(out / "renders" / "v0.png"))
    assert rgb.shape == (h, w, 3)
    assert rgb[0, 0, 0] >= 9                      # the frame after all nine first settle ticks, not an earlier one
    assert np.asarray(Image.open(out / "renders" / "v1.png"))[0, 0, 0] == 6
    assert np.asarray(Image.open(out / "renders" / "v1_sem.png")).max() == 3
    rows = list(csv.DictReader((out / "renders.csv").open()))
    assert [r["id"] for r in rows] == ["v0", "v1"]
    assert float(rows[0]["ground_z"]) == 15.5 and float(rows[0]["cam_z"]) == pytest.approx(17.6)
    assert rows[0]["ground_from"] == "projection" and float(rows[0]["lane_z"]) == 16.0     # no cast_ray here
    assert abs(float(rows[0]["x"])) < 0.5 and float(rows[0]["yaw"]) == 0.0      # heading east = CARLA yaw 0
    world = carla.last.world
    assert world.applied[0] == (True, 0.05) and world.applied[-1] == (False, None)
    assert all(not s.alive for s in world.sensors) and len(world.sensors) == 2
    assert world.sensors[0].bp.attrs["post_process_profile"] == "Dashcam"
    T.cmd_render(args)                            # again: nothing left to render
    assert len(list(csv.DictReader((out / "renders.csv").open()))) == 2


def test_render_waits_until_the_picture_is_still(tmp_path, monkeypatch):
    # the fake camera's picture grows brighter by 1 a tick after a move and stops at 250; 10 levels over 10 ticks count
    # as a change here, so a view is kept only once it has stopped, and says how long that took
    pytest.importorskip("sumolib")
    carla = fake_carla()
    monkeypatch.setitem(sys.modules, "carla", carla)
    T, R, out, args = _render_setup(tmp_path, monkeypatch, carla)
    monkeypatch.setattr(T, "STILL_LEVELS", 5)
    monkeypatch.setattr(T.changed_pct, "__defaults__", (16, 5, 0.4))
    args.still, args.still_max, args.prewalk = 1.0, 400, 2
    T.cmd_render(args)
    from PIL import Image
    assert np.asarray(Image.open(out / "renders" / "v1.png"))[0, 0, 0] == 250
    rows = list(csv.DictReader((out / "renders.csv").open()))
    assert [r["still"] for r in rows] == ["1", "1"] and float(rows[0]["still_ticks"]) > 200
    args.still_max, args.again = 30, True
    T.cmd_render(args)
    rows = list(csv.DictReader((out / "renders.csv").open()))
    assert [r["still"] for r in rows] == ["0", "0"] and float(rows[0]["still_pct"]) == 100.0


def test_render_stands_the_camera_on_the_levels_ground(tmp_path, monkeypatch):
    # a server with cast_ray: the camera stands on the level's surface under the photo point (a pavement 2.2 m above
    # the lane there), found once the ground has streamed in (nothing on the first ray of each view)
    pytest.importorskip("sumolib")
    carla = fake_carla()
    rays = []
    base = carla.Client

    class Client(base):
        def __init__(self, host, port):
            super().__init__(host, port)

            def cast_ray(a, b):
                rays.append(self.world.frame)
                if len(rays) % 2:       # not streamed in yet
                    return []
                return [types.SimpleNamespace(location=carla.Location(a.x, a.y, z), label=f"CityObjectLabel.{lab}")
                        for z, lab in ((24.0, "Vegetation"), (18.2, "Sidewalks"))]
            self.world.cast_ray = cast_ray
    carla.Client = Client
    monkeypatch.setitem(sys.modules, "carla", carla)
    T, R, out, args = _render_setup(tmp_path, monkeypatch, carla)
    T.cmd_render(args)
    rows = list(csv.DictReader((out / "renders.csv").open()))
    assert [r["ground_from"] for r in rows] == ["ray", "ray"]
    assert float(rows[0]["ground_z"]) == 18.2 and float(rows[0]["cam_z"]) == pytest.approx(20.3)
    assert float(rows[0]["lane_z"]) == 16.0
    assert rays[0] < rays[1]         # one tick between a view's empty ray and the next


def test_moving_cars_in_view(monkeypatch):
    # a few cars on the driving lanes in front of the camera, inside its field of view, 8 m apart, removed after it
    carla = fake_carla()
    carla.LaneType = types.SimpleNamespace(Any=0, Driving=1, Sidewalk=2)
    spawned = []

    class Cmd:
        def __init__(self, bp, tf):
            self.bp, self.tf = bp, tf

        def then(self, other):
            return self
    carla.command = types.SimpleNamespace(SpawnActor=Cmd, SetSimulatePhysics=lambda a, b: None, FutureActor=None,
                                          DestroyActor=lambda i: ("destroy", i))
    monkeypatch.setitem(sys.modules, "carla", carla)
    import realism_check as T

    class Attr:
        def __init__(self, v):
            self.v, self.recommended_values = v, ["10,10,10", "200,0,0"]

        def as_int(self):
            return int(self.v)

        def as_str(self):
            return str(self.v)

    class VBP:
        id = "vehicle.x"

        def __init__(self):
            self.attrs = {"number_of_wheels": Attr(4), "base_type": Attr("car"), "color": Attr("")}

        def has_attribute(self, k):
            return k in self.attrs

        def get_attribute(self, k):
            return self.attrs[k]

        def set_attribute(self, k, v):
            self.attrs[k] = Attr(v)
    lane = [types.SimpleNamespace(lane_type=1, transform=carla.Transform(carla.Location(x, 0.0, 1.0)))
            for x in np.arange(-100.0, 100.0, 4.0)]
    walk = [types.SimpleNamespace(lane_type=2, transform=carla.Transform(carla.Location(x, 5.0, 1.0)))
            for x in np.arange(-100.0, 100.0, 4.0)]

    class Client:
        def apply_batch_sync(self, cmds, sync=False):
            if cmds and isinstance(cmds[0], Cmd):
                spawned.append(list(cmds))
                return [types.SimpleNamespace(error="", actor_id=i) for i in range(len(cmds))]
            spawned.append([])
            return []
    world = types.SimpleNamespace(get_blueprint_library=lambda: types.SimpleNamespace(filter=lambda p: [VBP()]))
    cmap = types.SimpleNamespace(generate_waypoints=lambda d: lane + walk)
    mc = T.MovingCars(Client(), world, cmap, cars_per_km=250.0)       # one car per lane point drawn: all that fit
    mc.place("v1", carla.Location(0.0, 0.0, 2.0), 0.0, 90.0)
    xs = sorted(c.tf.location.x for c in spawned[-1])
    assert mc.n == len(xs) >= 5
    assert all(10.0 < x < 80.0 for x in xs)                          # in front (yaw 0 = +x), 10-80 m away
    assert all(b - a >= 8.0 for a, b in zip(xs, xs[1:]))             # 8 m apart
    assert all(c.tf.location.y == 0.0 for c in spawned[-1])          # on the driving lane only
    mc.place("v1", carla.Location(0.0, 0.0, 2.0), 180.0, 90.0)       # the next view: the old cars go first
    assert spawned[-2] == [] and all(c.tf.location.x < 0 for c in spawned[-1])
    mc.clear()
    assert mc.n == 0


def test_render_cut_short_by_a_time_out_keeps_the_rows_of_the_views_it_saved(tmp_path, monkeypatch):
    # round 72: the server stopped answering after 24 of 78 views; the saved images had no renders.csv rows, so the
    # resumed run (which skips views whose image exists) left them out of the score for good
    pytest.importorskip("sumolib")
    carla = fake_carla()
    monkeypatch.setitem(sys.modules, "carla", carla)
    T, R, out, args = _render_setup(tmp_path, monkeypatch, carla)
    dead = {"v1"}

    class Cars:
        n, loaded = 0, {}

        def __init__(self, *a, **k):
            pass

        def place(self, vid, *a):
            if vid in dead:
                raise RuntimeError("time-out of 60000ms while waiting for the simulator")
    monkeypatch.setattr(T, "MovingCars", Cars)
    args.moving_cars = 1
    with pytest.raises(RuntimeError):
        T.cmd_render(args)
    assert [r["id"] for r in csv.DictReader((out / "renders.csv").open())] == ["v0"]
    dead.clear()
    T.cmd_render(args)                            # resumed: v1 only, v0's row kept
    assert [r["id"] for r in csv.DictReader((out / "renders.csv").open())] == ["v0", "v1"]


def test_render_waits_out_a_stalled_server_and_tries_a_missed_view_again(tmp_path, monkeypatch):
    # round 74g (TU/e, 67 of 80): the editor -game server stalled for 62-135 s within one frame and went on by itself,
    # but the client gave up after 60 s each time; views whose frame came late ("no image") were left out until the
    # next server start. Now: a 300 s time-out (--timeout), a missed view once more at the end of the run, and a
    # short time-out for the clean-up after a failed run.
    pytest.importorskip("sumolib")
    carla = fake_carla()
    base = carla.Client
    timeouts = []

    class Client(base):
        def __init__(self, host, port):
            super().__init__(host, port)
            w = self.world
            w.moves = 0             # RGB camera moves = views placed
            tick, spawn = w.tick, w.spawn_actor

            def late_tick():        # the second view's frames never come the first time
                if w.moves == 2:
                    w.frame += 1
                    return w.frame
                return tick()

            def spawn_actor(bp, tf):
                sensor = spawn(bp, tf)
                if "semantic" not in bp.id:
                    move = sensor.set_transform

                    def set_transform(tf_):
                        w.moves += 1
                        move(tf_)
                    sensor.set_transform = set_transform
                return sensor
            w.tick, w.spawn_actor = late_tick, spawn_actor

        def set_timeout(self, t):
            timeouts.append(t)
    carla.Client = Client
    monkeypatch.setitem(sys.modules, "carla", carla)
    T, R, out, args = _render_setup(tmp_path, monkeypatch, carla)
    T.cmd_render(args)
    rows = list(csv.DictReader((out / "renders.csv").open()))
    assert sorted(r["id"] for r in rows) == ["v0", "v1"]           # v1 rendered on its second try
    assert (out / "renders" / "v1.png").exists() and carla.last.world.moves == 3
    assert timeouts == [T.RENDER_TIMEOUT] and T.RENDER_TIMEOUT >= 150
    # a server that stops answering: the run ends, the clean-up waits CLEANUP_TIMEOUT per call, not the full time-out
    timeouts.clear()

    class Cars:
        n, loaded = 0, {}

        def __init__(self, *a, **k):
            pass

        def place(self, vid, *a):
            raise RuntimeError("time-out of 200000ms while waiting for the simulator")
    monkeypatch.setattr(T, "MovingCars", Cars)
    args.moving_cars, args.again, args.timeout = 1, True, 200.0
    with pytest.raises(RuntimeError):
        T.cmd_render(args)
    assert timeouts == [200.0, T.CLEANUP_TIMEOUT]
