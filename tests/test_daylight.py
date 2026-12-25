"""The daylight of a new map (daylight.py): the sun's position, the chosen date and time, what the experiment files
get, and that experiment files without it run as before. No network."""
import json
import math
from datetime import date, datetime, timezone
from pathlib import Path
from types import SimpleNamespace

import pytest

pytest.importorskip("numpy")
pytest.importorskip("requests")
pytest.importorskip("yaml")
import yaml  # noqa: E402

from coupledcarla import config, daylight, look, realworld  # noqa: E402

REPO = Path(__file__).resolve().parents[1]
EHV, HEL, KGL = (51.4416, 5.4697), (60.1699, 24.9384), (-1.9441, 30.0619)


def test_sun_at_reads_a_local_clock():
    # NREL Solar Position Algorithm report (Reda & Andreas, NREL/TP-560-34302), appendix example: 17 Oct 2003
    # 12:30:30 at UTC-7, 39.742476 N 105.1786 W: topocentric zenith 50.11162, azimuth 194.34024 deg
    alt, az = realworld.sun_at(39.742476, -105.1786, datetime(2003, 10, 17, 12, 30, 30), -7 * 3600)
    assert alt == pytest.approx(90 - 50.11162, abs=0.1) and az == pytest.approx(194.34024, abs=0.1)
    # without an offset: the place's zone (Amsterdam, summer time) is the same as +2 h given
    assert realworld.sun_at(*EHV, datetime(2026, 6, 21, 14, 0)) == \
        realworld.sun_at(*EHV, datetime(2026, 6, 21, 14, 0), 7200)
    # no zone known: solar time, noon is at 12:00 by the clock
    alt, az = realworld.sun_at(0.0, -40.0, datetime(2026, 3, 20, 12, 0))
    assert alt > 87


@pytest.mark.parametrize("latlon, day", [(EHV, date(2026, 6, 21)), (EHV, date(2026, 12, 21)), (KGL, date(2026, 3, 1)),
                                         (HEL, date(2026, 6, 21)), ((-33.87, 151.21), date(2026, 1, 15))])
def test_an_afternoon_at_two_thirds_of_the_days_height(latlon, day):
    lat, lon = latlon
    light = daylight.setting(lat, lon, day)
    decl = -23.44 * math.cos(2 * math.pi * (day.timetuple().tm_yday + 10) / 365)
    peak = 90 - abs(lat - decl)
    assert light["date"] == day.isoformat() and not light["equinox"]
    assert light["altitude"] == pytest.approx(max(peak * 2 / 3, daylight.MIN_SUN), abs=2.0)
    assert light["altitude"] >= daylight.MIN_SUN
    assert light["time"].startswith(day.isoformat()) and int(light["time"][-2:]) % daylight.STEP_MIN == 0
    assert light["azimuth"] > 180                    # afternoon: the sun has passed the meridian, to the west


def test_a_dark_day_takes_the_last_equinox():
    light = daylight.setting(*HEL, date(2026, 12, 21))           # noon sun 6 deg
    assert light["equinox"] and light["date"] == "2026-09-23" and light["altitude"] >= daylight.MIN_SUN
    assert "equinox" in daylight.header(light)[0]
    assert daylight.setting(78.22, 15.65, date(2026, 1, 10))["date"] == "2025-09-23"      # polar night, new year
    summer = daylight.setting(78.22, 15.65, date(2026, 6, 21))                            # midnight sun: that day
    assert summer["date"] == "2026-06-21" and not summer["equinox"]
    assert daylight.last_equinox(date(2026, 3, 20)) == date(2026, 3, 20)
    assert daylight.last_equinox(date(2026, 3, 19)) == date(2025, 9, 23)


def test_the_zone_of_a_place_outside_the_table():
    calls = []

    def fetch(url, params):
        calls.append(params)
        return {"timezone": "America/Lima"}
    light = daylight.setting(-12.05, -77.04, date(2026, 5, 1), fetch=fetch)
    assert light["zone"] == "America/Lima" and calls[0]["timezone"] == "auto"
    alt, _ = realworld.sun_position(-12.05, -77.04, datetime.strptime(light["time"], "%Y-%m-%d %H:%M")
                                    .replace(hour=int(light["time"][11:13]) + 5, tzinfo=timezone.utc))
    assert alt == pytest.approx(light["altitude"], abs=0.1)

    def offline(url, params):
        raise OSError("offline")
    light = daylight.setting(-12.05, -77.04, date(2026, 5, 1), fetch=offline)
    assert light["zone"] is None and "solar time" in daylight.header(light)[0]
    assert daylight.setting(*EHV, date(2026, 5, 1), fetch=offline)["zone"] == "Europe/Amsterdam"   # no request


# ------------------------------------------------------------------ experiment files without the new keys

def _apply(monkeypatch, sc):
    """run.set_weather on a stand-in carla and world: (applied weather, requests to Open-Meteo)."""
    run = pytest.importorskip("coupledcarla.run")
    preset = SimpleNamespace(sun_altitude_angle=45.0, sun_azimuth_angle=-1.0, precipitation=0.0, fog_density=10.0,
                             cloudiness=60.0)
    monkeypatch.setattr(run, "carla", SimpleNamespace(WeatherParameters=SimpleNamespace(CloudyNoon=preset)),
                        raising=False)
    asked, applied = [], []
    monkeypatch.setattr(run.realworld, "weather_at", lambda *a, **k: asked.append(a))
    world = SimpleNamespace(set_weather=applied.append, get_weather=lambda: preset)
    run.set_weather(world, sc, EHV, log=lambda *a: None)
    return applied[0], asked


def test_an_old_experiment_runs_as_before(tmp_path, monkeypatch):
    old = tmp_path / "old.yaml"
    old.write_text("name: old\nmap: {bbox: [51.43, 5.46, 51.45, 5.48]}\nparticipants: [{role: driver}]\n")
    cfg = config.load(old)
    sim = cfg["simulation"]
    assert sim["time"] is None and sim["weather"] == "CloudyNoon" and sim["camera_profile"] == "Dashcam"
    assert look.resolve_auto(cfg, log=lambda *a: None) is None and sim["camera_profile"] == "Dashcam"
    weather, asked = _apply(monkeypatch, sim)
    assert (weather.sun_altitude_angle, weather.sun_azimuth_angle) == (45.0, -1.0) and not asked   # the preset's sun


def test_auto_at_a_new_place_is_the_same_picture():
    for level in (None, "NewTownPlaza"):
        tc = {"simulation": {"camera_profile": "auto", "capture": {"profile": None}}, "film": {},
              "map": {"carla_level": level}, "city": {"country_code": "RW"}}
        assert look.resolve_auto(tc, log=lambda *a: None) == "Dashcam" == config.DEFAULTS["simulation"]["camera_profile"]
        assert look.film_profile(tc)[0] == look.film_profile({})[0]


def test_every_profile_in_the_table_exists():
    table = json.loads(look.PLACES.read_text())
    names = [table["fallback"]] + [e["profile"] for k in ("levels", "countries") for e in table[k].values()]
    for name in names:
        assert name in look.STOCK or look.ours(name), name


def test_published_clip_experiments_carry_no_new_keys():
    clips = yaml.safe_load((REPO / "experiments" / "videos" / "clips.yaml").read_text())
    for path in {c["experiment"] for c in clips["clips"]}:
        sim = (yaml.safe_load((REPO / path).read_text()) or {}).get("simulation") or {}
        assert sim.get("camera_profile") != "auto", path


def test_reference_day_is_a_spring_working_day_already_past():
    assert daylight.reference_day(51.4, date(2026, 12, 25)) == date(2026, 5, 19)      # third Tuesday of May
    assert daylight.reference_day(51.4, date(2026, 5, 18)) == date(2025, 5, 20)       # this year's is not yet
    assert daylight.reference_day(51.4, date(2026, 5, 19)) == date(2026, 5, 19)
    assert daylight.reference_day(-33.9, date(2026, 12, 25)) == date(2026, 11, 17)    # the south's spring
    for lat, today in ((60.2, date(2027, 1, 3)), (-1.9, date(2026, 2, 28)), (0.0, date(2030, 7, 7))):
        day = daylight.reference_day(lat, today)
        assert day.weekday() == 1 and 15 <= day.day <= 21 and day <= today
    # and at that day the sun is well up at every latitude people live at: no equinox fallback
    for lat in (-45.0, 0.0, 35.0, 60.0, 69.7):
        light = daylight.setting(lat, 10.0, daylight.reference_day(lat, date(2026, 12, 25)))
        assert not light["equinox"] and light["altitude"] >= daylight.MIN_SUN
