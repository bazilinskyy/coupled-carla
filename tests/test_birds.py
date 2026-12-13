"""Flying birds (coupledcarla/birds.py, tools/bird_mesh.py) and what a drone pilot's camera sees of the traffic
(drones.footprint_points, the bridge's view focus): no CARLA needed."""
import importlib.util
import json
import math
import random
from types import SimpleNamespace as NS
from pathlib import Path

import numpy as np

from coupledcarla import birds
from coupledcarla import droneplan as plan
from coupledcarla import drones
from coupledcarla.config import DEFAULTS

ROOT = Path(__file__).resolve().parent.parent


def square(cx, cy, half, top):
    return {"p": [[cx - half, cy - half], [cx + half, cy - half], [cx + half, cy + half], [cx - half, cy + half]],
            "top": top}


def cfg(**kw):
    return {**DEFAULTS["birds"], **kw}


# -- which birds ---------------------------------------------------------------------------------------------------

def test_species_by_region_season_and_hemisphere():
    data = birds.table()
    jun = birds.species_weights("NLD", 6, 51.4, data=data)
    jan = birds.species_weights("NLD", 1, 51.4, data=data)
    assert "swift" in jun and "swift" not in jan          # swifts only in their breeding months
    assert jun["gull"] > 1 and jun["pigeon"] > 1
    jp = birds.species_weights("JPN", 6, 35.7, data=data)
    assert max(jp, key=jp.get) == "crow" and "jackdaw" not in jp
    es = birds.species_weights("ESP", 11, 40.9, data=data)
    assert "stork" in es                                    # Salamanca's storks stay all year
    # the southern hemisphere: December is June
    assert "swift" in birds.species_weights("XYZ", 12, -33.0, data=data)
    assert "swift" not in birds.species_weights("XYZ", 12, 33.0, data=data)
    # place type and override
    pz = birds.species_weights("NLD", 6, 51.4, "pedestrian_zone", data=data)
    assert pz["pigeon"] > jun["pigeon"]
    assert birds.species_weights("NLD", 6, 51.4, override={"gull": 2, "dodo": 1}, data=data) == {"gull": 2.0}


def test_activity_night_rain_wind():
    assert birds.activity(-10.0) == 0.0
    assert birds.activity(30.0) == 1.0
    assert birds.activity(1.0) == 0.5
    assert birds.activity(30.0, precipitation=80) < 0.2
    assert birds.activity(30.0, wind=80) == 0.5


def test_plan_flocks_counts_sizes_and_cap():
    data = birds.table()
    rng = random.Random(3)
    sw = {"pigeon": 1.0, "starling": 1.0}
    fl = birds.plan_flocks(sw, (0.0, 0.0), cfg(density=4.0, max_birds=50), data, rng)
    assert fl and sum(f["n"] for f in fl) <= 50
    assert all(math.hypot(*f["home"]) <= DEFAULTS["birds"]["radius_m"] + 1 for f in fl)
    fl = birds.plan_flocks(sw, (0.0, 0.0), cfg(flock_size=[3, 3]), data, random.Random(1))
    assert all(f["n"] == 3 for f in fl)
    assert birds.plan_flocks(sw, (0, 0), cfg(), data, rng, act=0.0) == []


def test_gulls_live_over_water():
    class Water:
        def level_at(self, x, y):
            return 0.0 if x > 100 else None
    data = birds.table()
    homes = []
    for s in range(20):
        homes += [f["home"] for f in birds.plan_flocks({"gull": 1.0}, (0.0, 0.0), cfg(), data, random.Random(s),
                                                       water=Water())]
    assert np.mean([h[0] > 100 for h in homes]) > 0.6


# -- how they fly ----------------------------------------------------------------------------------------------------

def sim_with(species, n, obs=None, home=(0.0, 0.0), **kw):
    data = birds.table()
    fl = [{"species": species, "n": n, "home": home, "home_r": 120.0, "ground": 0.0}]
    return birds.BirdSim(fl, data, cfg(**kw), obs, seed=2)


def test_birds_never_inside_a_building_and_keep_off_drones():
    # a block of tall buildings (60 m) over the whole home: they climb over, never into them
    obs = plan.Obstacles([square(x, y, 18, 60.0) for x in range(-200, 201, 40) for y in range(-200, 201, 40)])
    s = sim_with("pigeon", 20, obs, height_m=[6, 20])
    drone = (0.0, 0.0, 70.0, 15.0)
    mins = []
    for k in range(1500):            # 30 s
        s.step(0.02, [drone])
        top = s.top(s.p[:, 0], s.p[:, 1], 0.0)
        assert np.all(~np.isfinite(top) | (s.p[:, 2] >= top + 1.0))
        if k > 500:
            mins.append(np.min(np.linalg.norm(s.p - np.array(drone[:3]), axis=1)))
    assert min(mins) > 6.0


def test_birds_fly_round_a_tower_they_cannot_climb():
    # a 150 m tower 120 m east of pigeons flying east at 20-30 m (Shibuya's blocks): round it, not up its wall
    obs = plan.Obstacles([square(160.0, 0.0, 30, 150.0)])
    s = sim_with("pigeon", 12, obs, home=(40.0, 0.0), height_m=[20, 30])
    s.flocks[0]["target"] = np.array([320.0, 0.0])
    s.flocks[0]["home"] = np.array([320.0, 0.0])
    s.v[:, :2] = [14.0, 0.0]
    for _ in range(1500):            # 30 s
        s.step(0.02)
        top = s.top(s.p[:, 0], s.p[:, 1], 0.0)
        assert np.all(~np.isfinite(top) | (s.p[:, 2] >= top + 1.0))
    assert s.floor_hits <= 12        # at most a bird-tick each: the avoidance, not the floor, kept them out
    assert np.median(s.p[:, 0]) > 200.0 and np.median(s.p[:, 2]) < 100.0     # past it, and not over its roof


def test_flock_keeps_speed_height_and_separation():
    s = sim_with("starling", 30, height_m=[20, 30])
    for _ in range(1000):
        s.step(0.02)
    sp = np.linalg.norm(s.v[:, :2], axis=1)
    lo, hi = birds.table()["species"]["starling"]["speed_mps"]
    assert np.all(sp >= 0.7 * lo - 1e-6) and np.all(sp <= 1.3 * hi + 1e-6)
    assert 10.0 < np.median(s.p[:, 2]) < 45.0
    d = np.linalg.norm(s.p[:, None] - s.p[None], axis=2) + np.eye(len(s.p)) * 99
    assert np.min(d) > 0.1                            # no two birds in one place
    assert np.std(s.p[:, :2], axis=0).max() < 60.0     # still a flock
    p, yaw, pitch, roll = s.poses(0.02)
    assert len(yaw) == 30 and np.all(np.abs(roll) <= 61) and np.all(np.abs(pitch) <= 20)


def test_soaring_storks_circle():
    s = sim_with("stork", 3)
    for f in s.flocks:
        f["soar"] = True
    hd = []
    for _ in range(1500):
        s.step(0.02)
        hd.append(math.atan2(s.v[0, 1], s.v[0, 0]))
    turned = np.sum(np.abs(np.diff(np.unwrap(hd))))
    assert turned > 2 * math.pi            # at least one full circle in 30 s


def test_view_flock_meets_a_travelling_camera_without_jumps():
    # a camera flying east at 7 m/s, 40 m up; the pigeons start 220 m off to its side, buildings 30 m tall all round:
    # the followed flock flies (never jumps) to the street ahead and is in the picture, near, most of the time after
    obs = plan.Obstacles([square(x, y, 14, 30.0) for x in range(-400, 801, 40) for y in range(-200, 201, 40)])
    s = sim_with("pigeon", 12, obs, home=(60.0, -220.0), height_m=[6, 30])
    bw = birds.BirdWorld.__new__(birds.BirdWorld)
    bw.sim, bw.cfg, bw.rng = s, cfg(view_ahead_m=70.0), random.Random(1)
    bw.view_ids, bw.followed = [0], 0
    seen, prev = [], s.p.copy()
    for k in range(2000):            # 40 s
        cam = (7.0 * k * 0.02, 0.0, 40.0, (1.0, 0.0, -0.3), 90.0)
        if k % 50 == 1:
            bw.follow_view([cam])
        s.step(0.02, [(cam[0], cam[1], cam[2], 6.0)])
        assert np.max(np.linalg.norm(s.p - prev, axis=1)) < 30.0 * 0.02 * 1.5      # flown, not moved
        prev = s.p.copy()
        top = s.top(s.p[:, 0], s.p[:, 1], 0.0)
        assert np.all(~np.isfinite(top) | (s.p[:, 2] >= top + 1.0))
        if k >= 1250:
            c = s.p.mean(axis=0)
            seen.append(birds.seen_by(cam, c[0], c[1], margin_deg=0.0) and math.hypot(c[0] - cam[0], c[1]) < 175)
    assert bw.followed >= 1 and np.mean(seen) > 0.6
    # without a viewer with a direction nothing changes
    home = s.flocks[0]["home"].copy()
    bw.follow_view([(0.0, 0.0, 2.0, None, 90.0)])
    assert np.allclose(s.flocks[0]["home"], home)


def test_relocated_flock_lands_out_of_view():
    view = (0.0, 0.0, 2.0, (1.0, 0.0, 0.0), 90.0)
    assert birds.seen_by(view, 100.0, 10.0)
    assert not birds.seen_by(view, -100.0, 10.0)
    assert birds.seen_by((0, 0, 0, None, 90.0), -100.0, 0.0)


def test_config_defaults_documented():
    b = DEFAULTS["birds"]
    for k in ("enabled", "density", "species", "flock_size", "height_m", "seed", "max_birds", "drone_distance_m"):
        assert k in b
    text = (ROOT / "coupledcarla" / "config.py").read_text()
    assert '"birds": {' in text and "flying birds" in text


# -- the meshes --------------------------------------------------------------------------------------------------

def load_tool(name):
    spec = importlib.util.spec_from_file_location(name, ROOT / "tools" / f"{name}.py")
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def test_bird_meshes_sizes_and_wing_coordinates(tmp_path):
    bm = load_tool("bird_mesh")
    info = bm.build(tmp_path)
    data = birds.table()
    assert set(info) == {sp["mesh"] for sp in data["species"].values()}
    for name, rec in info.items():
        sp = data["species"][rec["species"]]
        span = rec["max"][1] - rec["min"][1]
        assert abs(span - sp["span_m"]) < 0.04 * sp["span_m"], name
        assert rec["triangles"] < 4000
        glb = (tmp_path / f"SM_CCBird_{name}.glb").read_bytes()
        assert glb[:4] == b"glTF"
        js = json.loads(glb[20:20 + int.from_bytes(glb[12:16], "little")])
        attrs = js["meshes"][0]["primitives"][0]["attributes"]
        assert {"COLOR_0", "TEXCOORD_1"} <= set(attrs)
    # wing coordinates: zero on the body, up to the semi-span at the tips
    m = bm.make(data["species"]["gull"])
    v, n, col, uv1, idx = m.merged()["Feather"]
    body = np.abs(v[:, 1]) < 0.02
    assert np.all(uv1[body, 0] == 0.0)
    assert uv1[:, 1].max() == 1.0 and abs(uv1[:, 0].max() - info["Gull"]["semi_span_m"]) < 0.01
    # gull wing tips black on top, the rest of the upper wing grey
    tip = (uv1[:, 1] > 0.9) & (v[:, 2] > 0.0)
    assert np.median(col[tip].mean(axis=1)) < 0.15


def test_ue_bird_assets_is_valid_python():
    src = (ROOT / "tools" / "ue_bird_assets.py").read_text()
    compile(src, "ue_bird_assets.py", "exec")
    assert "positive_bounds_extension" in src and "WORLD_POSITION_OFFSET" in src


# -- a drone pilot's view of the traffic -----------------------------------------------------------------------------

def test_footprint_covers_what_the_camera_sees():
    near, far = drones.ground_range(50.0, -15.0, 58.7, 700.0)
    assert 45 < near < 60 and far == 700.0
    pts = drones.footprint_points((0.0, 0.0, 50.0), 0.0, -15.0, 50.0, 700.0, 270.0, 90.0, margin_deg=25.0)
    assert 10 <= len(pts) <= 40
    r = 270.0 / 1.35
    # every ground point in the picture out to 700 m lies within r of a footprint point
    for x, y in [(60, 0), (300, 250), (650, -600), (700, 0), (200, 150)]:
        if drones.in_footprint((0, 0, 50), 0.0, -15.0, 50.0, x, y, 700.0):
            assert min(math.hypot(x - px, y - py) for px, py in pts) <= r + 1e-6, (x, y)
    assert not drones.in_footprint((0, 0, 50), 0.0, -15.0, 50.0, -100, 0, 700.0)    # behind
    assert not drones.in_footprint((0, 0, 50), 0.0, -15.0, 50.0, 20, 0, 700.0)      # under the frame
    assert not drones.in_footprint((0, 0, 50), 0.0, -15.0, 50.0, 800, 0, 700.0)     # beyond far


def test_crowd_points_cover_only_the_flight_the_trial_reaches():
    """flown_path: a bot pilot's planned path cut where it will be at the trial's end (take-off at start_s, climb,
    speed), plus FLOWN_MARGIN_S; path_points / path_view_points use it, so a 46 s clip of a 120 s loop does not plan
    its crowd over the half it never flies."""
    bot = NS(path=[(0.0, 0.0, 40.0), (700.0, 0.0, 40.0), (700.0, -700.0, 40.0)], speed=7.0, start_s=4.0, max_climb=6.0)
    w = drones.DroneWorld.__new__(drones.DroneWorld)
    w.pilots = [NS(input=bot, gimbal=-35.0)]
    w.road_z = lambda x, y: 0.0
    w.tc = {"drones": {}, "traffic": {"walkers": {"radius_m": 120}}}
    full = w.flown_path(w.pilots[0])
    assert full == [(0.0, 0.0, 40.0), (700.0, 0.0, 40.0), (700.0, 700.0, 40.0)]       # CARLA y = -path y
    cut = w.flown_path(w.pilots[0], until_s=60.0)
    climb_s = 40.0 / (0.7 * 6.0)
    x_end = 7.0 * (60.0 + w.FLOWN_MARGIN_S - 4.0 - climb_s)
    assert len(cut) == 2 and abs(cut[-1][0] - x_end) < 1e-6 and cut[-1][1] == 0.0
    assert w.flown_path(w.pilots[0], until_s=1.0) == [(0.0, 0.0, 40.0)]               # still on the ground
    pts = w.path_points(until_s=60.0)
    assert pts and max(x for x, _ in pts) <= x_end + 80.0 and max(y for _, y in pts) < 1.0
    assert max(y for _, y in w.path_points()) > 600.0
    seen = w.path_view_points(until_s=60.0, far_m=350.0)
    assert seen and max(x for x, _ in seen) <= x_end + 350.0 + 1e-6


def test_flock_homes_round_every_anchor():
    """Homes round each participant and path point (a drone's flight), not only round their mean."""
    data = birds.table()
    anchors = [(0.0, 0.0), (2000.0, 0.0)]
    homes = []
    for s in range(10):
        homes += [f["home"] for f in birds.plan_flocks({"pigeon": 1.0}, anchors, cfg(radius_m=100.0, density=3.0),
                                                       data, random.Random(s))]
    near = [min(math.hypot(h[0] - a[0], h[1] - a[1]) for a in anchors) for h in homes]
    assert max(near) <= 100.0 + 1e-6
    assert any(h[0] > 1000 for h in homes) and any(h[0] < 1000 for h in homes)
