"""Sun position, weather mapping, terrain sampling and building fitting (no CARLA, no network)."""
import math
from datetime import datetime, timezone

import numpy as np
import pytest

from coupledcarla import realworld as rw


def test_sun_at_solar_noon_midsummer():
    # Eindhoven, 21 June 2026, solar noon is about 11:38 UTC: the sun due south at 90 - 51.44 + 23.44 deg
    alt, az = rw.sun_position(51.44, 5.48, datetime(2026, 6, 21, 11, 38, tzinfo=timezone.utc))
    assert alt == pytest.approx(62.0, abs=0.4)
    assert az == pytest.approx(180.0, abs=2.0)


def test_sun_morning_east_and_night():
    alt, az = rw.sun_position(51.44, 5.48, datetime(2026, 3, 20, 7, 0, tzinfo=timezone.utc))
    assert 5 < alt < 15 and 95 < az < 115          # equinox morning: low in the east
    alt, _ = rw.sun_position(51.44, 5.48, datetime(2026, 12, 21, 23, 0, tzinfo=timezone.utc))
    assert alt < -50
    alt, az = rw.sun_position(-33.87, 151.21, datetime(2026, 6, 21, 2, 0, tzinfo=timezone.utc))
    assert az == pytest.approx(0.0, abs=15) or az > 345   # Sydney's winter noon sun stands in the north


def test_weather_mapping():
    f = rw.carla_weather_fields({"cloud_cover": 80, "rain": 2.5, "precipitation_3h": 4.0, "wind_speed_10m": 20,
                                 "visibility": 24000}, 30.0, 180.0)
    assert f["cloudiness"] == pytest.approx(48) and f["precipitation"] == 50 and f["precipitation_deposits"] == 60
    assert f["wind_intensity"] == 40 and f["fog_density"] == 0
    assert f["sun_azimuth_angle"] == 270.0          # sun in the south: light travels north (-y), yaw 270
    fog = rw.carla_weather_fields({"visibility": 500}, 10, 90)
    assert fog["fog_density"] > 80 and fog["fog_distance"] == 25


def test_dem_merc_bilinear():
    # a ramp east-west over one zoom-15 tile: elevation follows longitude linearly
    z = np.tile(np.arange(256, dtype=np.float64), (256, 1))
    n = 2 ** 15
    tx, ty = 16882, 10928
    d = rw.Dem(z, "merc", {"zoom": 15, "x0": tx * 256, "y0": ty * 256})
    lon_mid = (tx + 0.5) / n * 360 - 180
    lat_mid = math.degrees(math.atan(math.sinh(math.pi * (1 - 2 * (ty + 0.5) / n))))
    assert d.sample(lat_mid, lon_mid) == pytest.approx(127.5, abs=0.6)
    assert d.sample(np.array([lat_mid]), np.array([lon_mid]))[0] == pytest.approx(127.5, abs=0.6)


def test_terrarium_voids_are_filled_not_blurred_into_trenches(monkeypatch, tmp_path):
    """Port Moresby (2026-12-23): lines of no-data pixels (RGB 0, 0, 0: -32768 m) in the terrain tiles, blurred into
    trenches down to -1956 m; the map's base height became -1441 m."""
    import io
    from types import SimpleNamespace
    from PIL import Image

    def tile(url):
        h = np.full((256, 256), 40.0)                    # 40 m everywhere ...
        h[:, 100:104] = -32768.0                         # ... but a no-data line
        h[:, 200] = -1967.0                              # and a 1-pixel line of pits (Port Moresby)
        v = h + 32768.0
        rgb = np.stack([v // 256, v % 256, np.zeros_like(v)], -1).astype(np.uint8)
        buf = io.BytesIO()
        Image.fromarray(rgb).save(buf, format="PNG")
        return SimpleNamespace(content=buf.getvalue())
    monkeypatch.setattr(rw, "_get_retry", tile)
    d = rw._terrarium((-9.48, 147.14, -9.479, 147.141))
    assert float(d.z.min()) == pytest.approx(40.0) and float(d.z.max()) == pytest.approx(40.0)
    assert d.meta["voids"] == rw.TERRARIUM_VOIDS_VERSION
    # a cache from before: fetched again
    old = rw.Dem(np.full((8, 8), -1956.0), "merc", {"zoom": 15, "x0": 0, "y0": 0, "source": "terrarium"})
    old.save(tmp_path / "dem.npz")
    monkeypatch.setattr(rw, "_terrarium", lambda bbox: rw.Dem(np.full((8, 8), 40.0), "merc", {"zoom": 15, "x0": 0, "y0": 0}))
    monkeypatch.setattr(rw, "in_netherlands", lambda bbox: False)
    d2, src = rw.dem((-9.48, 147.14, -9.479, 147.141), tmp_path / "dem.npz")
    assert src == "terrarium" and float(d2.z.min()) == 40.0


def test_fill_voids_grows_in_from_the_edges():
    z = np.array([[1.0, 2.0, 3.0], [4.0, -32768.0, 6.0], [7.0, 8.0, 9.0]])
    out = rw._fill_voids(z, z < rw.TERRARIUM_VOID_M)
    assert out[1, 1] == pytest.approx(5.0)                       # the mean of its eight neighbours
    z = np.full((4, 4), -32768.0); z[0, 0] = 10.0
    assert np.allclose(rw._fill_voids(z, z < rw.TERRARIUM_VOID_M), 10.0)


def test_fill_holes_and_blur():
    z = np.ones((20, 20)) * 5.0
    z[5:9, 5:9] = np.nan
    f = rw._fill_holes(z)
    assert not np.isnan(f).any() and np.allclose(f, 5.0)
    assert np.allclose(rw._box_blur(np.ones((10, 10)), 2), 1.0)


def test_netherlands_test():
    assert rw.in_netherlands([51.436, 5.47, 51.45, 5.493])        # Eindhoven
    assert not rw.in_netherlands([50.872, 4.69, 50.885, 4.71])     # Leuven
    assert not rw.in_netherlands([45.75, 4.82, 45.76, 4.84])       # Lyon


shapely = pytest.importorskip("shapely")


class FakeCatalog:
    sizes = {"SM_House03": (17.2, 15.9, 8.8), "SM_TerracedHouse_1": (11.8, 10.5, 6.9),
             "SM_Block13NY_v04_Merged": (31.5, 17.0, 24.1), "SM_Skycraper04_2": (15.0, 15.0, 45.0),
             "SM_Factory_v02_Merged": (51.8, 28.4, 15.0)}

    def __contains__(self, name):
        return name in self.sizes

    def size(self, name):
        return self.sizes[name]

    def optimised(self, name):
        return name


def test_split_l_shape():
    from shapely.geometry import Polygon
    from coupledcarla.scenery import split_footprint
    l_shape = Polygon([(0, 0), (40, 0), (40, 10), (10, 10), (10, 40), (0, 40)])
    rects = split_footprint(l_shape)
    assert len(rects) >= 2
    assert sum(r[2] * r[3] for r in rects) == pytest.approx(l_shape.area, rel=0.3)
    square = Polygon([(0, 0), (12, 0), (12, 10), (0, 10)])
    (cx, cy, length, width, _), = split_footprint(square)
    assert (cx, cy, length, width) == pytest.approx((6, 5, 12, 10))


def test_fit_prefers_kind_and_height():
    from coupledcarla.scenery import fit_building
    cat = FakeCatalog()
    house = fit_building(cat, (0, 0, 12, 10.5, 0), 7.0, ["house"], 1)
    assert house[0] == "SM_TerracedHouse_1" and house[1] == 1
    row = fit_building(cat, (0, 0, 48, 10.5, 0), 7.0, ["house"], 1)
    assert row[0] == "SM_TerracedHouse_1" and row[1] == 4          # a terrace of four
    tower = fit_building(cat, (0, 0, 15, 15, 0), 50.0, ["commercial"], 1)
    assert tower[0] == "SM_Skycraper04_2"


def test_place_top_anchor_with_tilt():
    from coupledcarla.scenery import Catalog
    cat = Catalog.__new__(Catalog)
    cat.by_name = {"Cube": ("/x.Cube", {"ext": [0.5, 0.5, 0.5], "off": [0.0, 0.0, 0.0]})}
    x, y, z, _ = cat.place("Cube", 10, 20, 5.0, 0.0, 40.0, anchor="top")
    assert (x, y, z) == pytest.approx((10, 20, -15.0))          # a 40 m cube sunk with its top at 5 m
    x, y, z, _ = cat.place("Cube", 10, 20, 5.0, 0.0, 40.0, pitch=10.0, anchor="top")
    # the top centre is 20 m from the pivot along the tilted up axis
    assert x == pytest.approx(10 + 20 * math.sin(math.radians(10)), abs=1e-6)
    assert z == pytest.approx(5 - 20 * math.cos(math.radians(10)), abs=1e-6)


def test_plateau_buildings_heights_and_kinds(monkeypatch, tmp_path):
    import json
    import sys
    import types
    monkeypatch.setitem(sys.modules, "duckdb", types.ModuleType("duckdb"))
    monkeypatch.setattr(rw, "_jp_municipalities", lambda bbox: ["13113"])
    monkeypatch.setattr(rw, "_plateau_files", lambda codes: [f"https://x/{c}_shibuya-ku_2023_building_lod0.parquet"
                                                             for c in codes])
    sq = lambda x, y: json.dumps({"type": "Polygon", "coordinates": [[[x, y], [x + 1e-4, y], [x + 1e-4, y + 1e-4],
                                                                      [x, y]]]})   # noqa: E731
    rows = [(11.58, 15.5, "商業施設", 3, sq(139.70, 35.66), "a"),     # LOD1 height, measured kept beside it
            (0.0, 9999.0, "住宅", 2, sq(139.701, 35.66), "b"),         # no valid height: from the storeys
            (None, 8.2, "共同住宅", None, sq(139.702, 35.66), "c"),    # measured only
            (None, None, "その他", None, sq(139.703, 35.66), "d")]     # nothing: the scenery guesses
    monkeypatch.setattr(rw, "_plateau_rows", lambda url, bbox: rows)
    out = rw.plateau_buildings([35.652, 139.694, 35.664, 139.709], tmp_path / "plateau.json")
    assert [b["height"] for b in out] == [11.58, 7.9, 8.2, None]
    assert [b["measured"] for b in out] == [15.5, None, 8.2, None]
    assert [b["cls"] for b in out] == ["commercial", "house", "apartments", None]
    assert len(out[0]["ring"]) == 4 and (tmp_path / "plateau.json").exists()
    assert rw.plateau_buildings([51.43, 5.47, 51.45, 5.49], tmp_path / "nl.json") == []   # not Japan: no fetch


def test_open_structure_towers():
    from coupledcarla.realworld import open_structure
    tv = {"building": "yes", "man_made": "tower", "tower:construction": "lattice", "tower:type": "communication",
          "height": "156"}
    assert open_structure(tv)
    assert open_structure({"man_made": "mast"})
    assert not open_structure({"man_made": "tower", "tower:type": "communication", "tower:construction": "concrete"})
    assert not open_structure({"man_made": "tower", "tower:type": "bell_tower"})
    assert not open_structure({"building": "apartments", "height": "52"})


def test_buildings_without_open_towers(tmp_path):
    import json
    from coupledcarla import scenery
    ring = [[31.2889578, 51.4949635], [31.2886834, 51.4948328], [31.2888755, 51.4946845], [31.2891444, 51.4948193],
            [31.2889578, 51.4949635]]
    other = [[31.30, 51.49], [31.3003, 51.49], [31.3003, 51.4902], [31.30, 51.4902], [31.30, 51.49]]
    (tmp_path / "osm_towers.json").write_text(json.dumps({"elements": [
        {"type": "way", "center": {"lat": 51.49482, "lon": 31.28891},
         "tags": {"man_made": "tower", "tower:construction": "lattice", "tower:type": "communication"}}]}))
    recs = [{"ring": ring, "h": 156.0}, {"ring": other, "h": 12.0}]
    keep = scenery._without_open_towers(recs, (51.48, 31.27, 51.50, 31.31), tmp_path, log=lambda m: None)
    assert [r["h"] for r in keep] == [12.0]


def test_cloudiness_from_the_sunlight_that_got_through():
    """clouds "light": CARLA 1.0 dims its sun linearly with cloudiness, so cloudiness falls with the beam share; an
    Eindhoven June noon at 99 % ERA5 cover with 683 W/m2 direct sunlight is nearly clear (light77, 2026-12-12)."""
    assert rw.clear_sky_direct(0.0) == 0.0 and 700 < rw.clear_sky_direct(62.0) < 900
    sunny = {"cloud_cover": 99, "direct_radiation": 683}
    assert rw.carla_weather_fields(sunny, 62.0, 180.0)["cloudiness"] == pytest.approx(59.4)     # old mapping
    assert rw.carla_weather_fields(sunny, 62.0, 180.0, clouds="light")["cloudiness"] < 20
    grey = {"cloud_cover": 100, "direct_radiation": 0}
    assert rw.carla_weather_fields(grey, 30.0, 180.0, clouds="light")["cloudiness"] == 100.0
    # no radiation in the record, or the sun too low to tell: the cover mapping
    assert rw.carla_weather_fields({"cloud_cover": 50}, 30.0, 0.0, clouds="light")["cloudiness"] == 30.0
    assert rw.carla_weather_fields({"cloud_cover": 50, "direct_radiation": 0}, 2.0, 0.0, clouds="light")[
        "cloudiness"] == 30.0


def test_light_cloudiness_closes_the_deck_only_in_real_overcast():
    """The overcast deck (cloudiness 80+) only below DECK_BEAM of the clear-sky beam: at 0.15, where photos are as
    often blue as grey, the sky stays open; continuous and falling with the beam (light77b, 2026-12-12)."""
    assert rw.light_cloudiness(0.0) == 100.0 and rw.light_cloudiness(1.0) == 0.0
    assert rw.light_cloudiness(rw.DECK_BEAM) == 80.0 and rw.light_cloudiness(0.15) < 80.0
    assert rw.light_cloudiness(0.05) == 90.0 and rw.light_cloudiness(-1) == 100.0 and rw.light_cloudiness(2) == 0.0
    vals = [rw.light_cloudiness(b / 100) for b in range(101)]
    assert all(a >= b for a, b in zip(vals, vals[1:]))
    hazy = {"cloud_cover": 100, "direct_radiation": 0.15 * rw.clear_sky_direct(40.0)}
    assert rw.carla_weather_fields(hazy, 40.0, 180.0, clouds="light")["cloudiness"] < 80.0


def test_weather_record_takes_the_radiation_of_the_hour_holding_the_instant(tmp_path):
    """Open-Meteo's radiation is the mean over the hour before its stamp: 14:20 takes the 15:00 value."""
    from datetime import datetime
    import json
    hours = [f"2026-06-19T{h:02d}:00" for h in range(24)]
    data = {"hourly": {"time": hours, "precipitation": [0.0] * 24, "cloud_cover": [50] * 24,
                       "direct_radiation": list(range(24)), "diffuse_radiation": [1] * 24,
                       "sunshine_duration": [3600] * 24}, "utc_offset_seconds": 7200, "timezone": "Europe/Amsterdam"}
    (tmp_path / "weather_51.440_5.480_2026-06-19.json").write_text(json.dumps(data))
    rec, _, _ = rw.weather_at(51.44, 5.48, datetime(2026, 6, 19, 14, 20), tmp_path, radiation=True)
    assert rec["direct_radiation"] == 15 and rec["cloud_cover"] == 50
