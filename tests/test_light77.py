"""Realism renders' sun and weather from the photo's instant (light77, round 77). run.py imports carla at the top."""
from datetime import datetime
from types import SimpleNamespace as NS

import pytest

carla = pytest.importorskip("carla")


class FakeWorld:
    def __init__(self):
        self.w = NS(cloudiness=0.0, precipitation=0.0, precipitation_deposits=0.0, wetness=0.0, wind_intensity=0.0,
                    fog_density=0.0, fog_distance=0.0, sun_altitude_angle=0.0, sun_azimuth_angle=0.0)

    def get_weather(self):
        return self.w

    def set_weather(self, w):
        self.w = w


def test_set_weather_takes_the_sun_of_the_photo_instant(monkeypatch):
    """Salamanca, Mapillary photo at 08:22 UTC on 30 March 2016 (10:22 CEST): the sun of that instant; read as the
    clock time 08:00 (its solar local_time) the sun stood ~27 degrees lower (every round before 77)."""
    from coupledcarla import realworld as rw, run
    asked = {}

    def weather_at(lat, lon, when, cache_dir=None, radiation=False):
        asked["when"] = when
        return {"cloud_cover": 0}, when, 7200
    monkeypatch.setattr(rw, "weather_at", weather_at)
    w = FakeWorld()
    info = run.set_weather(w, {"weather": "real", "time": "2016-03-30 08:00", "utc": "2016-03-30T08:22:00Z"},
                           (40.965, -5.664), None, log=lambda m: None)
    assert asked["when"] == datetime(2016, 3, 30, 10, 22)          # the local clock of the instant
    alt, _ = rw.sun_position(40.965, -5.664, datetime(2016, 3, 30, 8, 22, tzinfo=rw.timezone.utc))
    assert info["sun_altitude"] == pytest.approx(alt, abs=0.01) and alt > 20
    old = run.set_weather(FakeWorld(), {"weather": "real", "time": "2016-03-30 08:00"}, (40.965, -5.664), None,
                          log=lambda m: None)
    assert old["sun_altitude"] < alt - 15


def test_local_from_utc_uses_the_zone_and_summer_time():
    from coupledcarla import run
    assert run.local_from_utc(51.44, 5.48, datetime(2026, 7, 1, 12, 0)) == datetime(2026, 7, 1, 14, 0)
    assert run.local_from_utc(51.44, 5.48, datetime(2026, 1, 1, 12, 0)) == datetime(2026, 1, 1, 13, 0)
    assert run.local_from_utc(35.66, 139.70, datetime(2026, 1, 1, 12, 0)) == datetime(2026, 1, 1, 21, 0)


def test_cloud_mode_auto_is_light_on_carla_10_only():
    from coupledcarla import run

    def world(has_profile):
        bp = NS(has_attribute=lambda k: has_profile and k == "post_process_profile")
        return NS(get_blueprint_library=lambda: NS(find=lambda name: bp))
    assert run.cloud_mode(world(True), {}) == "light" and run.cloud_mode(world(False), {}) == "cover"
    assert run.cloud_mode(world(True), {"clouds": "cover"}) == "cover"
    assert run.cloud_mode(FakeWorld(), {"clouds": "auto"}) == "cover"      # no blueprint library: as before
