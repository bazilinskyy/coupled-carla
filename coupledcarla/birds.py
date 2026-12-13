"""Flying birds in a coupled-carla trial: flocks of gulls, pigeons, crows, jackdaws, swifts, starlings and storks over
the participants, chosen by region, season, time of day, weather and place, flown by a boids model on the host.

Which birds (plan_flocks, pure): data/birds.json gives each species' size, cruising speed, wingbeat, flock size and
height band, and species weights per country (ISO3, the crowd's locate()) by month (mirrored south of the equator:
swifts only in their breeding months, starlings in larger flocks on winter dusks) and by the place type around the
route (landuse.py: more pigeons in pedestrian zones and at stations, corvids and starlings on a campus). The number
of flocks in the air is `flocks_per_km2` x the area round the participants (birds.radius_m) x birds.density, none at
night (sun below -4 deg), fewer in rain and strong wind. Each flock gets a home where its species lives: gulls over
the map's water (waterguard), pigeons over open squares and streets, jackdaws over roofs, crows near trees (the
drones' obstacle grid: building footprints with heights, trees).

How they fly (BirdSim, pure numpy): each bird keeps its cruising speed and steers by separation from close
neighbours, alignment and cohesion with its flock (Reynolds 1987, "Flocks, herds and schools", SIGGRAPH; weights per
species: starlings and pigeons tight, gulls and storks loose), towards its flock's target (a wander point within the
home, or a thermal circle for soaring gulls and storks) and back into its height band. Buildings and trees: it looks
1, 2 and 3 s ahead in the obstacle grid and climbs (and slows) where a roof or tree top is within its clearance; a
wall too high to climb in time (a tower) it flies round, turning towards the lowest of four headings; it is never
inside one (a hard floor above the grid, which only a failed avoidance reaches). Drones: every bird keeps
birds.drone_distance_m from every drone (pilots and AI drones), and birds.camera_distance_m from every camera and
participant, so none crosses a lens. Banking follows the turn rate, pitch the climb.

How they look: static meshes /Game/CoupledCarla/Birds/SM_CCBird_<Mesh> (tools/bird_mesh.py, tools/ue_bird_assets.py;
CARLA 1.0's own content has no bird), spawned as static.prop.mesh with a mass (Movable), physics and collisions off,
moved with ApplyTransform in the tick's batch. The wingbeat is in the material (world position offset): no cost on
the host. A bird's size varies +-6 % through the actor's scale, which also sets its wingbeat phase. A flock that has
drifted beyond birds.relocate_m of every participant and camera (a pigeon is under 1.5 px there) is moved to a new
home ahead, out of every camera's view: no bird appears or vanishes in a picture. The birds.view_flocks biggest
flocks keep to where the main camera looks: out of its picture or far from it, such a flock gets a new home
birds.view_ahead_m in front of the camera and flies there (no jump), so a camera that travels meets birds over the
street ahead instead of only far-off specks (twin_drones take 2, 2026-12-13: nearest bird in the picture 125 m, 5 px).

Settings: the `birds` section (config.py). Off without the meshes on the server (0.9.16, a package cooked before
them): logged once. birds.csv: every bird every log_every_s.
"""
import csv
import json
import math
import random
from pathlib import Path

import numpy as np

DATA = Path(__file__).resolve().parent / "data" / "birds.json"
MESH_PATH = "/Game/CoupledCarla/Birds/SM_CCBird_{0}.SM_CCBird_{0}"
G = 9.81


def table():
    return json.loads(DATA.read_text(encoding="utf-8"))


def settings(tc):
    from .config import DEFAULTS
    return {**DEFAULTS["birds"], **(tc.get("birds") or {})}


# -- which birds --------------------------------------------------------------------------------------------------

def _w(v, month):
    """A region's weight entry: a number, or [weight, [months]] (zero outside those months)."""
    if isinstance(v, (list, tuple)):
        return float(v[0]) if month in v[1] else 0.0
    return float(v)


def species_weights(iso3, month, lat=50.0, place_type=None, dusk=False, data=None, override=None):
    """{species: weight} at a place (country ISO3, month 1-12, latitude for the hemisphere), its place type and
    time: the region's weights (default: Europe's for European countries, else the world's), the place type's
    factors, starlings x starling_winter_dusk on autumn and winter dusks. override: {species: weight} (birds.species)
    replaces the region's table."""
    data = data or table()
    m = month if lat >= 0 else (month + 5) % 12 + 1       # the southern hemisphere's seasons
    if override:
        base = {k: float(v) for k, v in override.items() if k in data["species"]}
    else:
        reg = data["regions"].get(iso3 or "") or (data["regions"]["default"] if iso3 in data.get("europe", [])
                                                  else data["regions"]["world"])
        base = {k: _w(v, m) for k, v in reg.items() if k in data["species"]}
    for k, f in (data.get("place_types", {}).get(place_type or "", {}) or {}).items():
        if k in base:
            base[k] *= float(f)
    if dusk and m in (10, 11, 12, 1, 2, 3) and "starling" in base:
        base["starling"] *= float(data.get("starling_winter_dusk", 1.0))
    return {k: v for k, v in base.items() if v > 0}


def activity(sun_altitude, precipitation=0.0, wind=0.0):
    """Share of the birds in the air: none at night (sun below -4 deg), half at twilight, fewer in rain and strong
    wind (CARLA's precipitation and wind_intensity, 0-100)."""
    if sun_altitude is not None and sun_altitude < -4.0:
        return 0.0
    f = 1.0 if sun_altitude is None or sun_altitude > 4.0 else 0.5
    p = float(precipitation or 0.0)
    f *= 1.0 if p < 20 else (0.4 if p < 60 else 0.1)
    f *= 1.0 if float(wind or 0.0) < 60 else 0.5
    return f


HABITATS = ("water", "squares", "streets", "open", "roofs", "trees", "anywhere")


def habitat_of(x, y, obs=None, water=None, tree_r=25.0):
    """{habitat: True} of the CARLA point (x, y): water (in a water body), roofs (over a building or tree top in
    the obstacle grid), open/squares/streets (nothing within 15 m), trees (a tree within tree_r), anywhere."""
    h = {"anywhere": True}
    if water is not None:
        try:
            if water.level_at(x, y) is not None:
                h["water"] = True
        except Exception:  # noqa: BLE001
            pass
    if obs is not None:
        if obs.top_at(x, -y) > -np.inf:
            h["roofs"] = True
        elif obs.top_at(x, -y, 15.0) == -np.inf:
            h["open"] = h["squares"] = h["streets"] = True
        if obs.trees:
            if any((tx - x) ** 2 + (ty + y) ** 2 < tree_r * tree_r for tx, ty, _t, _r in obs.trees[:5000]):
                h["trees"] = True
    else:
        h["open"] = h["streets"] = True
    return h


def plan_flocks(sp_weights, centre, cfg, data, rng, obs=None, water=None, act=1.0):
    """[{species, n, home (x, y), home_r}] of the flocks round centre (CARLA x, y, or a list of such anchors: the
    participants and a drone's flight path, homes round each of them): their number from flocks_per_km2 x the area
    of birds.radius_m x density x activity, species by weight, sizes from the species' range (or
    birds.flock_size), the total capped at birds.max_birds; homes by habitat."""
    if not sp_weights or act <= 0:
        return []
    r = float(cfg["radius_m"])
    lam = float(data.get("flocks_per_km2", 9.0)) * math.pi * r * r / 1e6 * float(cfg["density"]) * act
    n = int(lam) + (1 if rng.random() < lam - int(lam) else 0)
    if float(cfg["density"]) > 0 and act > 0:
        n = max(n, 1)
    keys = sorted(sp_weights)
    ws = [sp_weights[k] for k in keys]
    anchors = [tuple(centre)] if np.ndim(centre) == 1 else [tuple(c) for c in centre] or [(0.0, 0.0)]
    cands = []
    for _ in range(160):
        ax, ay = anchors[rng.randrange(len(anchors))]
        rr, a = r * math.sqrt(rng.random()), rng.random() * 2 * math.pi
        cands.append((ax + rr * math.cos(a), ay + rr * math.sin(a)))
    habs = [habitat_of(x, y, obs, water) for x, y in cands]
    out, total = [], 0
    cap = int(cfg["max_birds"])
    for _ in range(n):
        k = rng.choices(keys, ws)[0]
        sp = data["species"][k]
        lo, hi = cfg["flock_size"] if cfg["flock_size"] != "auto" else sp["flock"]
        lo, hi = max(1, int(lo)), max(1, int(hi))
        size = int(round(math.exp(rng.uniform(math.log(lo), math.log(hi + 0.999))))) if hi > lo else lo
        size = min(size, cap - total)
        if size <= 0:
            break
        hw = sp["habitat"]
        score = [max([float(hw.get(h, 0.0)) for h in hb if hb.get(h)] + [0.05]) for hb in habs]
        home = cands[rng.choices(range(len(cands)), score)[0]]
        out.append({"species": k, "n": size, "home": home, "home_r": min(r, 120.0 + 25.0 * size ** 0.5)})
        total += size
    return out


# -- how they fly --------------------------------------------------------------------------------------------------

class BirdSim:
    """Boids for all flocks (CARLA x, y, z). flocks: plan_flocks' list plus "ground" (street z at the home) per
    flock; obs: the drones' obstacle grid (droneplan.Obstacles, model frame) or None."""

    LOOK_S = (1.0, 2.0, 3.0)

    def __init__(self, flocks, data, cfg, obs=None, seed=7):
        self.data, self.cfg, self.obs = data, cfg, obs
        self.rng = np.random.default_rng(seed)
        self.flocks = []
        pos, vel, f_of = [], [], []
        for fi, f in enumerate(flocks):
            sp = data["species"][f["species"]]
            hz = cfg["height_m"] if cfg["height_m"] != "auto" else sp["height_m"]
            z_lo, z_hi = float(hz[0]), float(hz[1])
            g = float(f.get("ground", 0.0))
            # the flock's height: in its band, above the roofs of its home
            top = self._area_top(f["home"], f["home_r"])
            zc = g + self.rng.uniform(z_lo, z_hi)
            if np.isfinite(top):
                zc = max(zc, top + 8.0)
            v0 = self.rng.uniform(*sp["speed_mps"])
            soar = self.rng.random() < float(sp.get("soar_share", 0.0))
            sr = self.rng.uniform(*sp.get("soar_radius_m", [30, 50]))
            hd = self.rng.uniform(0, 2 * math.pi)
            spread = max(2.0, float(sp["separation_m"]) * f["n"] ** 0.5 * 1.2)
            for _ in range(f["n"]):
                d = self.rng.normal(0, spread, 2)
                pos.append([f["home"][0] + d[0], f["home"][1] + d[1], zc + self.rng.normal(0, spread * 0.25)])
                s = v0 * self.rng.uniform(0.95, 1.05)
                vel.append([s * math.cos(hd), s * math.sin(hd), 0.0])
                f_of.append(fi)
            self.flocks.append({"species": f["species"], "sp": sp, "home": np.array(f["home"], float),
                                "home_r": float(f["home_r"]), "ground": g, "z": zc, "z_band": (z_lo, z_hi),
                                "v0": v0, "soar": soar, "soar_r": sr, "theta": hd,
                                "target": np.array(f["home"], float), "idx": None})
        self.p = np.asarray(pos, float).reshape(-1, 3)
        self.v = np.asarray(vel, float).reshape(-1, 3)
        self.f_of = np.asarray(f_of, int)
        self.v0 = np.array([self.flocks[i]["v0"] for i in self.f_of]) * self.rng.uniform(0.95, 1.05, len(self.f_of)) \
            if len(self.f_of) else np.zeros(0)
        self.roll = np.zeros(len(self.f_of))
        self.yaw_prev = np.degrees(np.arctan2(self.v[:, 1], self.v[:, 0])) if len(self.v) else np.zeros(0)
        for i, fl in enumerate(self.flocks):
            fl["idx"] = np.nonzero(self.f_of == i)[0]
            self._new_target(fl)
        self.floor_hits = 0

    # -- obstacles ----------------------------------------------------------------------------------------------
    def _area_top(self, c, r):
        if self.obs is None:
            return -np.inf
        try:
            return float(self.obs.area_top((c[0], -c[1]), r))
        except Exception:  # noqa: BLE001
            return -np.inf

    def top(self, x, y, radius=0.0):
        """Highest roof or tree top at CARLA (x, y) (arrays), -inf where there is none or no grid."""
        if self.obs is None:
            return np.full(np.shape(x), -np.inf)
        return np.asarray(self.obs.top_at(np.asarray(x), -np.asarray(y), radius), float)

    def _new_target(self, fl):
        r = fl["home_r"]
        a = self.rng.uniform(0, 2 * math.pi)
        d = r * math.sqrt(self.rng.uniform(0.1, 1.0))
        fl["target"] = fl["home"] + np.array([d * math.cos(a), d * math.sin(a)])
        lo, hi = fl["z_band"]
        z = fl["ground"] + self.rng.uniform(lo, hi)
        t = self._area_top(fl["target"], 30.0)
        fl["z"] = max(z, t + 8.0) if np.isfinite(t) else z

    # -- one step -------------------------------------------------------------------------------------------------
    def step(self, dt, avoid=()):
        """Moves every bird by dt; avoid: [(x, y, z, r)] spheres the birds keep out of (drones, cameras)."""
        if not len(self.p):
            return
        acc = np.zeros_like(self.p)
        for fl in self.flocks:
            ix = fl["idx"]
            if not len(ix):
                continue
            acc[ix] += self._flock_acc(fl, ix, dt)
        # obstacles ahead: climb and slow where a roof or tree top is within the clearance; a wall too high to
        # climb in time (a tower: Shibuya's 50-220 m blocks) is flown round, towards the lower side
        clear = float(self.cfg["clearance_m"])
        hs0 = np.linalg.norm(self.v[:, :2], axis=1)
        steep = np.zeros(len(self.p), bool)
        for la in self.LOOK_S:
            q = self.p + self.v * la
            top = self.top(q[:, 0], q[:, 1], 4.0)
            deficit = np.where(np.isfinite(top), top + clear - q[:, 2], -1.0)
            hit = deficit > 0
            if hit.any():
                acc[hit, 2] += np.minimum(8.0, 1.5 * deficit[hit] / la + 2.0)
                h = self.v[hit, :2]
                acc[hit, :2] -= 0.4 * h / np.maximum(1e-6, np.linalg.norm(h, axis=1))[:, None]
                wall = hit & ~steep & (deficit > 0.35 * hs0 * la)
                if wall.any():             # the turn outweighs the pull towards a target beyond the wall
                    acc[wall, :2] = 0.3 * acc[wall, :2] + self._round(wall, la, clear)
                    steep |= wall
        # keep away from drones and cameras
        for x, y, z, r in avoid:
            d = self.p - np.array([x, y, z])
            n = np.linalg.norm(d, axis=1)
            near = n < 2.5 * r
            if near.any():
                k = np.clip((2.5 * r - n[near]) / (1.5 * r), 0, 1) ** 2 * 14.0
                acc[near] += d[near] / np.maximum(1e-6, n[near])[:, None] * k[:, None]
        # limits and integration (harder turns, slower and steeper climbs when a wall is ahead)
        amax = np.array([6.0 if fl["sp"]["length_m"] < 0.4 else 4.0 for fl in self.flocks])[self.f_of]
        amax = np.where(steep, amax * 1.6, amax)
        an = np.linalg.norm(acc, axis=1)
        acc *= np.minimum(1.0, amax / np.maximum(1e-6, an))[:, None]
        self.v += acc * dt
        hs = np.linalg.norm(self.v[:, :2], axis=1)
        lo, hi = np.where(steep, 0.5, 0.7) * self.v0, 1.3 * self.v0
        s = np.clip(hs, lo, hi) / np.maximum(1e-6, hs)
        self.v[:, :2] *= s[:, None]
        hs = np.linalg.norm(self.v[:, :2], axis=1)
        vz = np.where(steep, 0.7, 0.35) * hs
        self.v[:, 2] = np.clip(self.v[:, 2], -0.35 * hs, vz)
        self.p += self.v * dt
        # never inside a building or a tree, never under the street (+3 m)
        top = self.top(self.p[:, 0], self.p[:, 1], 1.0)
        ground = np.array([fl["ground"] for fl in self.flocks])[self.f_of]
        floor = np.maximum(ground + 3.0, np.where(np.isfinite(top), top + 1.5, -np.inf))
        low = self.p[:, 2] < floor
        if low.any():
            self.floor_hits += int(low.sum())
            self.p[low, 2] = floor[low]
            self.v[low, 2] = np.maximum(self.v[low, 2], 0.0)

    def _round(self, m, la, clear):
        """Horizontal acceleration that turns the birds m towards the lowest of four headings (35 and 70 deg to
        either side) la seconds ahead: round a wall they cannot climb in time."""
        p, h = self.p[m], self.v[m, :2]
        hn = np.maximum(1e-6, np.linalg.norm(h, axis=1))
        u = h / hn[:, None]
        best_d, best = None, None
        for ang in (0.6, -0.6, 1.2, -1.2):
            c, s_ = math.cos(ang), math.sin(ang)
            d = np.stack([u[:, 0] * c - u[:, 1] * s_, u[:, 0] * s_ + u[:, 1] * c], axis=1)
            q = p[:, :2] + d * (hn * la)[:, None]
            t = self.top(q[:, 0], q[:, 1], 4.0)
            dfc = np.where(np.isfinite(t), t + clear - p[:, 2], -1.0)
            if best is None:
                best_d, best = dfc, d
            else:
                better = dfc < best_d - 0.5
                best_d = np.where(better, dfc, best_d)
                best = np.where(better[:, None], d, best)
        return 3.0 * (best * hn[:, None] - h)

    def _flock_acc(self, fl, ix, dt):
        sp = fl["sp"]
        p, v = self.p[ix], self.v[ix]
        n = len(ix)
        a = np.zeros((n, 3))
        # target: a thermal circle (soaring) or a wander point
        cen = p.mean(axis=0)
        v0 = self.v0[ix][:, None]
        if fl["soar"]:
            # steer along the thermal circle round home: tangent plus a pull back onto the radius
            rad = p[:, :2] - fl["home"]
            rn = np.maximum(1e-6, np.linalg.norm(rad, axis=1))[:, None]
            ru = rad / rn
            tang = np.stack([-ru[:, 1], ru[:, 0]], axis=1)
            want = tang + np.clip((fl["soar_r"] - rn) / fl["soar_r"], -1.0, 1.0) * ru
        else:
            tgt = fl["target"]
            if np.hypot(*(cen[:2] - tgt)) < 25.0 or self.rng.random() < dt / 40.0:
                self._new_target(fl)
                tgt = fl["target"]
            want = tgt - p[:, :2]
        want = want / np.maximum(1e-6, np.linalg.norm(want, axis=1))[:, None]
        a[:, :2] += (1.2 if fl["soar"] else 0.6) * (want * v0 - v[:, :2])
        erratic = float(sp.get("erratic", 0.0))
        if erratic:
            a[:, :2] += self.rng.normal(0, 2.5 * erratic, (n, 2))
        # height band: a spring towards the flock's height (with a little spread)
        a[:, 2] += 0.5 * (fl["z"] - p[:, 2]) - 0.8 * v[:, 2]
        if n > 1:
            d = p[:, None, :] - p[None, :, :]
            r = np.linalg.norm(d, axis=2) + np.eye(n) * 1e9
            sep = float(sp["separation_m"])
            close = r < sep
            push = (d / r[:, :, None] ** 2 * (sep * sep)) * close[:, :, None]
            a += 2.5 * push.sum(axis=1)
            reach = max(15.0, 6.0 * sep)
            nb = (r < reach).astype(float)
            cnt = np.maximum(1.0, nb.sum(axis=1))[:, None]
            a += float(sp["alignment"]) * 2.0 * ((nb @ v) / cnt - v) * (nb.sum(axis=1) > 0)[:, None]
            a += float(sp["cohesion"]) * 0.25 * ((nb @ p) / cnt - p) * (nb.sum(axis=1) > 0)[:, None]
        # cruising speed
        sp_ = np.maximum(1e-6, np.linalg.norm(v, axis=1))
        a += ((self.v0[ix] - sp_) * 1.2)[:, None] * (v / sp_[:, None])
        return a

    def poses(self, dt):
        """(positions, yaw, pitch, roll) in CARLA degrees; roll from the turn rate (bank = atan(v w / g)), smoothed."""
        if not len(self.p):
            return self.p, np.zeros(0), np.zeros(0), np.zeros(0)
        yaw = np.degrees(np.arctan2(self.v[:, 1], self.v[:, 0]))
        dy = (yaw - self.yaw_prev + 180.0) % 360.0 - 180.0
        self.yaw_prev = yaw
        hs = np.linalg.norm(self.v[:, :2], axis=1)
        w = np.radians(dy) / max(dt, 1e-3)
        maxb = np.array([float(fl["sp"].get("max_bank_deg", 45)) for fl in self.flocks])[self.f_of]
        bank = np.clip(np.degrees(np.arctan(hs * w / G)), -maxb, maxb)
        k = 1.0 - math.exp(-dt / 0.35)
        self.roll += (bank - self.roll) * k
        pitch = np.degrees(np.arctan2(self.v[:, 2], np.maximum(1e-6, hs)))
        return self.p, yaw, pitch, self.roll

    def rehome(self, fi, new_home, home_r=None):
        """Flock fi gets a new home (CARLA x, y) and flies there itself: nothing jumps (birds.view_flocks)."""
        fl = self.flocks[fi]
        fl["home"] = np.array(new_home, float)
        if home_r is not None:
            fl["home_r"] = float(home_r)
        self._new_target(fl)

    def move_flock(self, fi, new_home):
        """Moves flock fi (positions kept relative to its centroid) to a new home (CARLA x, y)."""
        fl = self.flocks[fi]
        ix = fl["idx"]
        cen = self.p[ix].mean(axis=0)
        shift = np.array([new_home[0] - cen[0], new_home[1] - cen[1], 0.0])
        self.p[ix] += shift
        fl["home"] = np.array(new_home, float)
        self._new_target(fl)
        top = self._area_top(new_home, fl["home_r"])
        if np.isfinite(top) and self.p[ix, 2].min() < top + 8.0:
            self.p[ix, 2] += top + 8.0 - self.p[ix, 2].min()


# -- the CARLA side ------------------------------------------------------------------------------------------------

def mesh_available(world, mesh="Pigeon"):
    """Whether the server has the bird meshes (a static.prop.mesh of SM_CCBird_<mesh> gets an extent)."""
    import carla
    try:
        bp = world.get_blueprint_library().find("static.prop.mesh")
        bp.set_attribute("mesh_path", MESH_PATH.format(mesh))
    except (IndexError, RuntimeError):
        return False
    a = world.try_spawn_actor(bp, carla.Transform(carla.Location(z=-600.0)))
    if a is None:
        return False
    try:
        e = a.bounding_box.extent
        return e.x > 0.01 or e.y > 0.01
    finally:
        a.destroy()


class BirdWorld:
    """The trial's birds: plan, spawn, step (before the CARLA tick: their transforms go into the tick's batch),
    log and destroy. viewers() -> [(x, y, z, forward (x, y, z) or None, hfov deg)] of everyone who looks (film
    cameras, drone cameras, participants); avoid() -> [(x, y, z, r)] (drones, cameras)."""

    def __init__(self, world, client, tc, mdir, out, log=print, obstacles=None, iso3=None, centre=((0.0, 0.0),),
                 sun_altitude=None, place_type=None, viewers=None, avoid=None):
        import carla
        self.carla, self.world, self.client, self.tc = carla, world, client, tc
        self.cfg = settings(tc)
        self.mdir, self.out, self.log = Path(mdir), Path(out), log
        self.data = table()
        self.viewers = viewers or (lambda: [])
        self.avoid = avoid or (lambda: [])
        self.queue = None
        self.actors = []
        self.sim = None
        self.rng = random.Random(int(self.cfg["seed"]))
        self.ticks = 0
        self.log_f = None
        self.log_every = max(1, round(float(self.cfg["log_every_s"]) / tc["simulation"]["step"]))
        self.moved = 0
        self.summary_ = {"birds": 0}
        wx = world.get_weather()
        act = activity(sun_altitude if sun_altitude is not None else wx.sun_altitude_angle,
                       wx.precipitation, wx.wind_intensity)
        bbox = tc["map"].get("bbox")
        lat = (bbox[0] + bbox[2]) / 2 if bbox else 50.0
        when = self._when()
        month = when.month if when else 6
        dusk = (sun_altitude is not None and -4.0 <= sun_altitude <= 8.0 and when is not None and when.hour >= 12)
        override = self.cfg["species"] if isinstance(self.cfg["species"], dict) else None
        sw = species_weights(iso3, month, lat, place_type, dusk, self.data, override)
        water = None
        try:
            from . import waterguard
            water = waterguard.of_mapdir(self.mdir)
        except Exception:  # noqa: BLE001
            water = None
        self.obs = obstacles
        flocks = plan_flocks(sw, centre, self.cfg, self.data, self.rng, obstacles, water, act)
        for f in flocks:
            f["ground"] = self._street_z(*f["home"])
        self.sim = BirdSim(flocks, self.data, self.cfg, obstacles, seed=int(self.cfg["seed"]))
        # the biggest flocks keep to where the main camera looks (birds.view_flocks; follow_view)
        k = max(0, int(self.cfg.get("view_flocks", 0) or 0))
        self.view_ids = sorted(range(len(flocks)), key=lambda i: -flocks[i]["n"])[:k]
        self.followed = 0
        self.plan = {"country": iso3, "month": month, "place_type": place_type, "activity": round(act, 2),
                     "weights": {k: round(v, 2) for k, v in sw.items()},
                     "flocks": [(f["species"], f["n"]) for f in flocks]}
        mix = ", ".join(f"{n} {k}" for k, n in self.plan["flocks"]) or "none"
        log(f"birds: {len(self.sim.p)} in {len(flocks)} flocks ({mix}) within {self.cfg['radius_m']:.0f} m; "
            f"{iso3 or 'unknown country'}, month {month}, place {place_type or 'unknown'}, activity {act:.2f}"
            + ("" if obstacles is not None else "; no building heights: birds keep to their bands"))
        self._spawn()

    def _when(self):
        try:
            from . import transit
            bbox = self.tc["map"]["bbox"]
            return transit.trial_time(self.tc["simulation"].get("time"), ((bbox[0] + bbox[2]) / 2,
                                                                          (bbox[1] + bbox[3]) / 2),
                                      self.mdir / "real")
        except Exception:  # noqa: BLE001
            return None

    def _street_z(self, x, y):
        try:
            wp = self.world.get_map().get_waypoint(self.carla.Location(x=x, y=y, z=0.0), project_to_road=True,
                                                   lane_type=self.carla.LaneType.Any)
            return wp.transform.location.z if wp is not None else 0.0
        except RuntimeError:
            return 0.0

    def _spawn(self):
        carla = self.carla
        lib = self.world.get_blueprint_library()
        p, yaw, pitch, roll = self.sim.poses(self.tc["simulation"]["step"])
        ids = []
        for i in range(len(p)):
            fl = self.sim.flocks[self.sim.f_of[i]]
            bp = lib.find("static.prop.mesh")
            bp.set_attribute("mesh_path", MESH_PATH.format(fl["sp"]["mesh"]))
            bp.set_attribute("mass", "1.0")
            # size spread +-6 % (also the wingbeat phase, from the object radius); never two scales alike
            bp.set_attribute("scale", f"{0.94 + 0.12 * self.rng.random() + 1e-4 * (i % 97):.4f}")
            if bp.has_attribute("role_name"):
                bp.set_attribute("role_name", f"bird_{fl['species']}")
            tf = carla.Transform(carla.Location(x=float(p[i, 0]), y=float(p[i, 1]), z=float(p[i, 2])),
                                 carla.Rotation(pitch=float(pitch[i]), yaw=float(yaw[i]), roll=float(roll[i])))
            a = self.world.try_spawn_actor(bp, tf)
            self.actors.append(a)
            if a is not None:
                ids.append(a.id)
        if ids:
            self.client.apply_batch_sync([carla.command.SetSimulatePhysics(i, False) for i in ids], False)
            for a in self.actors:
                if a is not None:
                    try:
                        a.set_collisions(False)
                    except (RuntimeError, AttributeError):
                        pass
        self.summary_["birds"] = len(ids)
        if len(ids) < len(p):
            self.log(f"birds: {len(p) - len(ids)} of {len(p)} not spawned")

    def start(self):
        self.log_f = open(self.out / "birds.csv", "w", newline="")
        self.log_w = csv.writer(self.log_f, delimiter=";")
        self.log_w.writerow(["timestamp", "bird", "species", "flock", "pos_x", "pos_y", "pos_z", "speed_mps"])

    def step(self, t, dt):
        """The flight model, then the birds' transforms into the tick's batch (queue)."""
        if self.sim is None or not len(self.sim.p):
            return
        self.ticks += 1
        try:
            av = list(self.avoid() or [])
        except Exception:  # noqa: BLE001
            av = []
        self.sim.step(dt, av)
        if self.ticks % 100 == 1:
            self._relocate()
        if self.view_ids and self.ticks % max(1, round(1.0 / dt)) == 1:
            try:
                self.follow_view(list(self.viewers() or []))
            except Exception:  # noqa: BLE001
                pass
        p, yaw, pitch, roll = self.sim.poses(dt)
        if self.queue is not None:
            carla = self.carla
            for i, a in enumerate(self.actors):
                if a is None:
                    continue
                self.queue(carla.command.ApplyTransform(a.id, carla.Transform(
                    carla.Location(x=float(p[i, 0]), y=float(p[i, 1]), z=float(p[i, 2])),
                    carla.Rotation(pitch=float(pitch[i]), yaw=float(yaw[i]), roll=float(roll[i])))))
        if self.log_f is not None and self.ticks % self.log_every == 0:
            sp = np.linalg.norm(self.sim.v, axis=1)
            for i, a in enumerate(self.actors):
                fl = self.sim.flocks[self.sim.f_of[i]]
                self.log_w.writerow([f"{t:.3f}", a.id if a is not None else "", fl["species"], int(self.sim.f_of[i]),
                                     f"{p[i, 0]:.2f}", f"{p[i, 1]:.2f}", f"{p[i, 2]:.2f}", f"{sp[i]:.2f}"])

    def _relocate(self):
        """A flock beyond relocate_m of every viewer moves to a new home round them, out of every camera's view."""
        try:
            views = list(self.viewers() or [])
        except Exception:  # noqa: BLE001
            views = []
        if not views:
            return
        far = float(self.cfg["relocate_m"])
        vx = np.array([[v[0], v[1]] for v in views])
        for fi, fl in enumerate(self.sim.flocks):
            if not len(fl["idx"]) or fi in getattr(self, "view_ids", ()):
                continue
            cen = self.sim.p[fl["idx"]].mean(axis=0)
            if np.min(np.hypot(vx[:, 0] - cen[0], vx[:, 1] - cen[1])) <= far:
                continue
            anchor = vx.mean(axis=0)
            for _ in range(40):
                r = float(self.cfg["radius_m"]) * math.sqrt(self.rng.uniform(0.35, 1.0))
                a = self.rng.uniform(0, 2 * math.pi)
                x, y = anchor[0] + r * math.cos(a), anchor[1] + r * math.sin(a)
                if not any(seen_by(v, x, y) for v in views):
                    self.sim.move_flock(fi, (x, y))
                    self.moved += 1
                    break

    def follow_view(self, views):
        """birds.view_flocks: a followed flock out of the main camera's picture, or farther than 2.5 x view_ahead_m
        from it, gets a new home 1.5 x view_ahead_m in front of it (unless its home is still ahead in the picture) and
        flies there (BirdSim.rehome: no jump), so the camera meets birds over the street it looks along instead of
        only far-off specks. The main camera: the first viewer
        with a direction (film cameras come first, then drone pilots' cameras, then participants)."""
        main = next((v for v in views if v[3] is not None and math.hypot(v[3][0], v[3][1]) > 0.2), None)
        if main is None or self.sim is None:
            return
        ahead = float(self.cfg.get("view_ahead_m", 70.0))
        fx, fy = main[3][0], main[3][1]
        n = math.hypot(fx, fy)
        fx, fy = fx / n, fy / n
        lead = 1.5 * ahead                       # the camera comes towards them: longer in the picture
        lx, ly = main[0] + fx * lead, main[1] + fy * lead
        for fi in self.view_ids:
            fl = self.sim.flocks[fi]
            if not len(fl["idx"]):
                continue
            cen = self.sim.p[fl["idx"]].mean(axis=0)
            near = math.hypot(cen[0] - main[0], cen[1] - main[1]) <= 2.5 * ahead
            if near and seen_by(main, cen[0], cen[1], margin_deg=0.0):
                continue
            hd = math.hypot(fl["home"][0] - main[0], fl["home"][1] - main[1])
            if 0.5 * ahead <= hd <= 3.0 * ahead and seen_by(main, fl["home"][0], fl["home"][1], margin_deg=0.0):
                continue                         # on its way to a home still ahead
            side = self.rng.uniform(-0.25, 0.25) * ahead         # not always dead ahead
            self.sim.rehome(fi, (lx - fy * side, ly + fx * side), home_r=max(20.0, 0.4 * ahead))
            self.followed += 1

    def summary(self):
        s = dict(self.summary_)
        if self.sim is not None:
            s.update(flocks=len(self.sim.flocks), plan=self.plan, relocated=self.moved, floor_hits=self.sim.floor_hits,
                     view_flocks=len(self.view_ids), rehomed_ahead=self.followed)
        return s

    def close(self):
        if self.log_f is not None:
            self.log_f.close()
            self.log_f = None
        ids = [a.id for a in self.actors if a is not None]
        if ids:
            try:
                self.client.apply_batch_sync([self.carla.command.DestroyActor(i) for i in ids], False)
            except RuntimeError:
                pass
        self.actors = []


def seen_by(view, x, y, margin_deg=15.0):
    """Whether a viewer (x, y, z, forward or None, hfov) could have the point (x, y) in its picture (horizontally,
    with a margin; a viewer without a forward vector sees all round)."""
    vx, vy, _vz, fwd, hfov = view
    if fwd is None:
        return True
    ang = math.degrees(math.atan2(y - vy, x - vx) - math.atan2(fwd[1], fwd[0]))
    ang = (ang + 180.0) % 360.0 - 180.0
    return abs(ang) <= hfov / 2 + margin_deg
