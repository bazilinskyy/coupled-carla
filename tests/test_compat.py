"""coupledcarla.compat: CARLA 0.9.16 blueprint names on a CARLA 1.0 blueprint library."""
import fnmatch

from coupledcarla import compat


class Attr:
    def __init__(self, v):
        self.v = v

    def as_str(self):
        return str(self.v)

    def as_int(self):
        return int(self.v)


class BP:
    def __init__(self, id_, **attrs):
        self.id, self.attrs = id_, attrs

    def has_attribute(self, k):
        return k in self.attrs

    def get_attribute(self, k):
        return Attr(self.attrs[k])

    def set_attribute(self, k, v):
        self.attrs[k] = v


class Lib(list):
    def filter(self, pattern):
        return [b for b in self if fnmatch.fnmatch(b.id, pattern)]


LIB10 = Lib([BP("vehicle.lincoln.mkz", base_type="car", number_of_wheels=4),
             BP("vehicle.mini.cooper", base_type="car", number_of_wheels=4),
             BP("vehicle.fuso.mitsubishi", base_type="bus", number_of_wheels=4),
             BP("vehicle.yamaha.yzf", base_type="motorcycle", number_of_wheels=2),
             BP("walker.pedestrian.0015"), BP("walker.pedestrian.0016"), BP("walker.pedestrian.0017")])


def test_exact_and_alias():
    assert compat.blueprint(LIB10, "vehicle.lincoln.mkz").id == "vehicle.lincoln.mkz"
    assert compat.blueprint(LIB10, "vehicle.lincoln.mkz_2020").id == "vehicle.lincoln.mkz"
    assert compat.blueprint(LIB10, "vehicle.audi.a2").id == "vehicle.mini.cooper"
    assert compat.blueprint(LIB10, "vehicle.mitsubishi.fusorosa").id == "vehicle.fuso.mitsubishi"


def test_class_fallback():
    assert compat.blueprint(LIB10, "vehicle.nonexistent.coach", "bus").id == "vehicle.fuso.mitsubishi"
    assert compat.blueprint(LIB10, "vehicle.nonexistent.moped", "moped").id == "vehicle.yamaha.yzf"
    car = compat.blueprint(LIB10, "vehicle.nonexistent.car")
    assert car.attrs["base_type"] == "car"
    assert compat.blueprint(LIB10, "vehicle.nonexistent.car").id == car.id     # the same stand-in every time


def test_walkers_are_stable():
    a = compat.blueprint(LIB10, "walker.pedestrian.0001")
    assert a.id.startswith("walker.pedestrian.00")
    assert compat.blueprint(LIB10, "walker.pedestrian.0001").id == a.id
    assert compat.blueprint(LIB10, "walker.pedestrian.*").id.startswith("walker.pedestrian.")


def test_a_stand_in_walker_is_never_a_held_one(monkeypatch):
    """walker.pedestrian.0001 (missing on CARLA 1.0) became the held 0110 on the TU/e eHMI clip, whose dark hair cards
    swept across its own eye camera; held walkers (data/walker_holds.json) are never a stand-in or a wildcard pick."""
    from coupledcarla import walkerlooks
    monkeypatch.setattr(walkerlooks, "_hold", {f"{k:04d}" for k in range(100, 112)})     # a held batch
    lib = Lib([BP(f"walker.pedestrian.{n:04d}") for n in (15, 16, 100, 101, 102, 103, 104, 105, 106, 107, 108, 109,
                                                           110, 111)])
    picks = {compat.blueprint(lib, f"walker.pedestrian.{n:04d}").id for n in range(1, 60)}
    assert picks <= {"walker.pedestrian.0015", "walker.pedestrian.0016"}
    assert all(compat.blueprint(lib, "walker.pedestrian.*").id in picks | {"walker.pedestrian.0015", "walker.pedestrian.0016"}
               for _ in range(20))
    assert compat.blueprint(lib, "walker.pedestrian.0110").id == "walker.pedestrian.0110"    # asked for by name: kept


def test_a_stand_in_walker_is_a_stock_one_even_when_nothing_is_held(monkeypatch):
    """With the imported walkers no longer held (2026-12-13) a missing walker still gets a stock CARLA 1.0 stand-in, the
    same one as before (the clips' participants keep their look)."""
    from coupledcarla import walkerlooks
    ids = (15, 16, 100, 101, 102, 103, 104, 105, 106, 107, 108, 109, 110, 111)
    lib = Lib([BP(f"walker.pedestrian.{n:04d}") for n in ids])
    monkeypatch.setattr(walkerlooks, "_hold", set())
    picks = {compat.blueprint(lib, f"walker.pedestrian.{n:04d}").id for n in range(1, 60)}
    assert picks == {"walker.pedestrian.0015", "walker.pedestrian.0016"}
    assert compat.blueprint(lib, "walker.pedestrian.0105").id == "walker.pedestrian.0105"    # asked for by name: kept


def test_nothing_fits():
    assert compat.blueprint(Lib([]), "vehicle.audi.a2") is None
    assert compat.blueprint(LIB10, "static.prop.bench") is None


def test_exposure():
    bp = BP("sensor.camera.rgb", exposure_mode="histogram", shutter_speed="200")
    compat.set_manual_exposure(bp, 400)
    assert bp.attrs == {"exposure_mode": "manual", "shutter_speed": "400"}
    compat.set_manual_exposure(BP("sensor.camera.rgb"), 400)      # attributes missing: no error


def test_lanes():
    class WP09:
        def get_left_lane(self):
            return "left09"

        def get_right_lane(self):
            return "right09"

    class WP10:
        def get_left_waypoint(self):
            return "left10"

        def get_right_waypoint(self):
            return "right10"

    assert (compat.left_lane(WP09()), compat.right_lane(WP09())) == ("left09", "right09")
    assert (compat.left_lane(WP10()), compat.right_lane(WP10())) == ("left10", "right10")


class _BP:
    def __init__(self, attrs):
        self.attrs = {a: None for a in attrs}

    def has_attribute(self, a):
        return a in self.attrs

    def set_attribute(self, a, v):
        assert a in self.attrs, a
        self.attrs[a] = v


def test_setup_camera_versions():
    from coupledcarla.compat import setup_camera
    old = _BP(["sensor_tick", "exposure_mode", "shutter_speed"])          # CARLA 0.9.x
    assert setup_camera(old, 2.0, "Dashcam", 400) == 0.0
    assert old.attrs == {"sensor_tick": "2.0", "exposure_mode": "manual", "shutter_speed": "400"}
    new = _BP(["sensor_tick", "post_process_profile"])                     # CARLA 1.0: render every tick, keep 2 s
    assert setup_camera(new, 2.0, "Dashcam", 400) == 2.0
    assert new.attrs == {"sensor_tick": None, "post_process_profile": "Dashcam"}
    live = _BP(["sensor_tick", "post_process_profile"])
    assert setup_camera(live, 0.0, "", 400) == 0.0 and live.attrs["post_process_profile"] is None


class _Cam:
    def __init__(self, err=None):
        self.err, self.cb = err, None

    def listen(self, cb):
        if self.err:
            raise RuntimeError(self.err)
        self.cb = cb


def test_listen_streams_on_a_rendering_server():
    cam, said = _Cam(), []
    assert compat.listen(cam, print, said.append) is True
    assert cam.cb is print and said == []


def test_listen_without_rendering_goes_on_without_images():
    # CARLA 1.0 -nullrhi: spawning works, listen refuses
    cam, said = _Cam("this server cannot render (-nullrhi) and no rendering secondary server is connected to own "
                     "this camera sensor"), []
    assert compat.listen(cam, print, said.append, "film main") is False
    assert len(said) == 1 and said[0].startswith("film main: no images")


def test_listen_other_errors_still_raise():
    import pytest
    with pytest.raises(RuntimeError):
        compat.listen(_Cam("time-out of 5000ms while waiting for the simulator"), print)


def test_traffic_kind_by_sumo_class_on_carla10():
    from types import SimpleNamespace
    bus = SimpleNamespace(value="bus")
    # CARLA 1.0 shows the 0.9 bus vehicle.mitsubishi.fusorosa as vehicle.fuso.mitsubishi
    assert compat.traffic_kind("vehicle.fuso.mitsubishi", bus, [], "vehicle.mitsubishi.fusorosa") == "bus"
    assert compat.traffic_kind("vehicle.bh.crossbike", "bicycle") == "bike"
    assert compat.traffic_kind("vehicle.kia.niro", "passenger") == "car"
    # without a class: the experiment's names, as before
    assert compat.traffic_kind("vehicle.gazelle.omafiets", None, ["vehicle.gazelle.omafiets"], "x") == "bike"
    assert compat.traffic_kind("vehicle.mitsubishi.fusorosa", None, [], "vehicle.mitsubishi.fusorosa") == "bus"


def test_fine_timer_only_on_windows_and_never_fails():
    calls = []

    class Winmm:
        @staticmethod
        def timeBeginPeriod(ms):
            calls.append(ms)
            return 0

    assert compat.fine_timer(windows=False, winmm=Winmm) is False and calls == []
    assert compat.fine_timer(windows=True, winmm=Winmm) is True and calls == [1]
    assert compat.fine_timer(windows=True, winmm=object()) is False        # no such call: go on without
