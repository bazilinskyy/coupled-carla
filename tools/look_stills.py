"""Check stills for the CARLA 1.0 twins' look (internal, not for publishing): fixed camera poses on a running server.

Each shot loads its level, sets the clip's weather, moves the spectator there (World Partition streams around it),
warms the camera up (auto exposure, Lumen) and saves JPEGs. Shots (``--shots``, comma list):

    salamanca_lumen   the dark facades of twin_salamanca 5.8-7.2 s: two cameras (profiles --old-profile and
                      --profile) settle 40 m back, then jump to the clip's pose; frames 1, 3, 6, 12, 25, 50 after
    salamanca_lawn    the plaza lawn of twin_salamanca 14 s
    shibuya_signal    a Japanese and a Dutch car head 9 m ahead with lit lenses (signalfaces.disc_lines) in candidate
                      debug colours, the old six-line disc beside them
    shibuya_plaza     the scramble from twin_shibuya_scramble's orbit start
    ehv_drone         twin_drones' views (the horizon, the hills, the station) and a top-down over the station
    ehv_cycle         twin_eindhoven 9 s and 13 s (the cycle paths)
    ehv_follow        twin_eindhoven 4 s (paving corner) and 19.5 s (red over the junction)
    ehv_horizon       twin_drones' horizon from 66 m and 417 m, clouds 20/0, ring objects on/off
    tree_lineup       the Eindhoven twin's scenery trees side by side on the station's sand area (palm-like ones)

    python tools/look_stills.py --port 2000 --out OUT --shots ehv_drone,ehv_cycle [--profile CoupledReal]

Needs the maps' geo.net.xml for lat/lon (maps/<map>). Writes OUT/<shot>_<view>.jpg and OUT/stills.json.
"""
import argparse
import json
import math
import queue
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import carla  # noqa: E402

LEVELS = {"salamanca": "SalamancaPlaza", "shibuya": "ShibuyaCrossing", "ehv": "EhvCentre"}
MAPS = {"salamanca": "maps/salamanca_twin", "shibuya": "maps/shibuya_twin", "ehv": "maps/eindhoven_twin"}
WEATHER = {   # the clips' weather.json (carla sun angles)
    "salamanca": dict(cloudiness=20, sun_altitude_angle=42.78, sun_azimuth_angle=232.79),
    "shibuya": dict(cloudiness=20, sun_altitude_angle=52.35, sun_azimuth_angle=293.31),
    "ehv": dict(cloudiness=20, sun_altitude_angle=40.30, sun_azimuth_angle=346.77),
    "ehv_noon": dict(cloudiness=20, sun_altitude_angle=38.0, sun_azimuth_angle=270.0),
}


def chase(x, y, z, yaw, back=6.5, up=2.6, pitch=-10.0):
    r = math.radians(yaw)
    return carla.Transform(carla.Location(x=x - back * math.cos(r), y=y - back * math.sin(r), z=z + up),
                           carla.Rotation(pitch=pitch, yaw=yaw))


class Shots:
    def __init__(self, client, out, profile, old_profile, w=1920, h=1080):
        self.client, self.out, self.profile, self.old_profile = client, Path(out), profile, old_profile
        self.w, self.h = w, h
        self.out.mkdir(parents=True, exist_ok=True)
        self.meta = {"views": []}
        self.world = None

    def level(self, key):
        name = LEVELS[key]
        world = self.client.get_world()
        if not world.get_map().name.endswith(name):
            self.client.set_timeout(600)
            world = self.client.load_world(name)
            time.sleep(5)
        s = world.get_settings()
        s.synchronous_mode, s.fixed_delta_seconds = True, 0.05
        world.apply_settings(s)
        world.set_weather(carla.WeatherParameters(precipitation=0, precipitation_deposits=0, wetness=0,
                                                  wind_intensity=10, fog_density=0,
                                                  **WEATHER["ehv_noon" if key == "ehv_noon" else key]))
        self.world = world
        return world

    def camera(self, tf, profile, fov=90):
        bp = self.world.get_blueprint_library().find("sensor.camera.rgb")
        for k, v in (("image_size_x", self.w), ("image_size_y", self.h), ("fov", fov),
                     ("post_process_profile", profile), ("motion_blur_intensity", 0.0)):
            if bp.has_attribute(k):
                bp.set_attribute(k, str(v))
        cam = self.world.spawn_actor(bp, tf)
        q = queue.Queue()
        cam.listen(q.put)
        return cam, q

    def tick(self, n, qs, keep=()):
        """Tick n frames; returns {tick index: [image per queue]} for the ticks in keep (1-based)."""
        got = {}
        for i in range(1, n + 1):
            frame = self.world.tick()
            imgs = []
            for q in qs:
                while True:
                    im = q.get(timeout=60)
                    if im.frame >= frame:
                        break
                imgs.append(im)
            if i in keep:
                got[i] = imgs
        return got

    def save(self, im, name, **info):
        p = self.out / f"{name}.jpg"
        im.save_to_disk(str(p.with_suffix(".png")))
        try:
            from PIL import Image
            Image.open(p.with_suffix(".png")).convert("RGB").save(p, quality=92)
            p.with_suffix(".png").unlink()
        except Exception:  # noqa: BLE001
            p = p.with_suffix(".png")
        self.meta["views"].append({"name": name, "file": p.name, **info})

    def shoot(self, name, tf, profile=None, warm=60, fov=90, draw=None):
        sp = self.world.get_spectator()
        sp.set_transform(tf)
        cam, q = self.camera(tf, profile or self.profile, fov)
        try:
            for i in range(warm):
                if draw:
                    draw()
                self.tick(1, [q])
            if draw:
                draw()
            img = self.tick(1, [q], keep=(1,))[1][0]
            self.save(img, name, pose=[tf.location.x, tf.location.y, tf.location.z, tf.rotation.pitch,
                                       tf.rotation.yaw], profile=profile or self.profile)
        finally:
            cam.stop()
            cam.destroy()

    # ------------------------------------------------------------------ shots
    def salamanca_lumen(self):
        self.level("salamanca")
        x, y, z, yaw = 70.415, 155.025, 792.107, 25.10          # twin_salamanca 6.5 s (the ego)
        b = chase(x, y, z, yaw)
        a = chase(x - 40 * math.cos(math.radians(yaw)), y - 40 * math.sin(math.radians(yaw)), z, yaw + 25)
        self.world.get_spectator().set_transform(b)
        cams = [self.camera(a, p) for p in (self.old_profile, self.profile)]
        try:
            self.tick(40, [q for _, q in cams])
            for c, _ in cams:
                c.set_transform(b)
            keep = (1, 3, 6, 12, 25, 50)
            got = self.tick(50, [q for _, q in cams], keep=keep)
            for k in keep:
                for (prof, im) in zip((self.old_profile, self.profile), got[k]):
                    self.save(im, f"salamanca_lumen_{prof}_t{k:02d}", tick=k, profile=prof)
        finally:
            for c, _ in cams:
                c.stop()
                c.destroy()

    def salamanca_lawn(self):
        self.level("salamanca")
        self.shoot("salamanca_lawn_14s", chase(127.915, 183.473, 786.730, 27.03))
        self.shoot("salamanca_lawn_down", carla.Transform(carla.Location(x=110.0, y=170.0, z=800.0),
                                                          carla.Rotation(pitch=-35.0, yaw=200.0)))

    def shibuya_plaza(self):
        from coupledcarla.geo import Geo
        self.level("shibuya")
        g = Geo(Path(MAPS["shibuya"]) / "geo.net.xml")
        cx, cy = g.to_carla(35.65950, 139.70052)
        z0 = 16.0
        for deg in (210, 300):
            a = math.radians(deg)
            px, py = cx + 46 * math.sin(a), cy - 46 * math.cos(a)
            yaw = math.degrees(math.atan2(cy - py, cx - px))
            pitch = -math.degrees(math.atan2(21.0, 46.0))
            self.shoot(f"shibuya_plaza_{deg}", carla.Transform(carla.Location(x=px, y=py, z=z0 + 22),
                                                               carla.Rotation(pitch=pitch, yaw=yaw)))

    def shibuya_signal(self):
        from coupledcarla import signalfaces as sf
        from coupledcarla import signals
        world = self.level("shibuya")
        x, y, z, yaw = -118.425, 28.757, 16.55, -121.01          # twin_shibuya 10 s
        cam_tf = chase(x, y, z, yaw, back=2.0, up=1.5, pitch=4.0)
        r = math.radians(yaw)
        fx, fy = math.cos(r), math.sin(r)
        lx, ly = -math.sin(r), math.cos(r)
        lib = world.get_blueprint_library()
        actors = []
        colours = {   # candidates: (red, amber, green) per row of heads
            "now": [(230, 20, 0), (255, 160, 0), (0, 220, 60)],
            "pure": [(255, 0, 0), (255, 110, 0), (0, 255, 80)],
            "dim": [(60, 0, 0), (60, 20, 0), (0, 60, 18)],
            "dimmer": [(16, 0, 0), (16, 5, 0), (0, 16, 5)],
        }
        heads = []
        for k, (key, cols) in enumerate(colours.items()):
            for reg_i, reg in enumerate(("JP", "NL")):
                st = signals.regional_style(reg, "car")
                if st is None:
                    continue
                d = 9.0
                off = (k - 1.5) * 2.2
                hx, hy = x + fx * d + lx * off, y + fy * d + ly * off
                hz = z - 1.2 + reg_i * 2.4
                pts = signals.regional_points(hx, hy, hz, yaw, st)      # faces oncoming traffic: the camera
                bp = lib.find("static.prop.mesh")
                bp.set_attribute("mesh_path", st["head"])
                a = world.try_spawn_actor(bp, carla.Transform(carla.Location(*pts["head"]),
                                                              carla.Rotation(yaw=pts["yaw"])))
                if a is not None:
                    actors.append(a)
                heads.append((pts, st, cols, key))
        dbg = world.debug

        def draw(old=False):
            for pts, st, cols, key in heads:
                for row in range(3):
                    lens = signals.lens_of(row, len(st["lenses"]))
                    if lens is None:
                        continue
                    c = carla.Color(*cols[row])
                    if key == "now" and old:
                        rects = sf.disc_rects(st["lens_d"] * sf.LIT_FILL / 2)
                        at = sf._face(pts["lamps"][lens], pts["yaw"])
                        lines = [(at(-w, 0.0), at(w, 0.0), 2 * h) for w, h in rects]
                    else:
                        lines = sf.lit_lines(pts["lamps"][lens], pts["yaw"], st["lens_d"], None)
                    for a_, b_, t in lines:
                        dbg.draw_line(carla.Location(*a_), carla.Location(*b_), thickness=t, color=c, life_time=0.12)
        try:
            self.shoot("shibuya_signal_new", cam_tf, warm=40, fov=50, draw=draw)
            self.shoot("shibuya_signal_old", cam_tf, warm=20, fov=50, draw=lambda: draw(True))
            self.meta["signal_rows"] = list(colours)
        finally:
            for a in actors:
                a.destroy()

    def ehv_drone(self):
        from coupledcarla.geo import Geo
        self.level("ehv")
        self.world.set_weather(carla.WeatherParameters(cloudiness=20, sun_altitude_angle=45.0,
                                                       sun_azimuth_angle=200.0))     # twin_drones: 13:00
        poses = {"d14s": (-175.189, 286.608, 66.109, -11.76, -125.79), "d5s": (-142.548, 330.934, 65.314, -21.28,
                 -143.35), "centre60_n": (0.0, 0.0, 77.3, -8.0, -90.0), "centre400_n": (0.0, 0.0, 417.3, -8.0, -90.0),
                 "west60": (-300.0, 150.0, 77.3, -5.0, 180.0)}
        for k, (px, py, pz, pi, ya) in poses.items():
            self.shoot(f"ehv_drone_{k}", carla.Transform(carla.Location(x=px, y=py, z=pz),
                                                         carla.Rotation(pitch=pi, yaw=ya)), warm=80)
        g = Geo(Path(MAPS["ehv"]) / "geo.net.xml")
        sx, sy = g.to_carla(51.4425, 5.4790)
        self.shoot("ehv_drone_station_down", carla.Transform(carla.Location(x=sx, y=sy, z=260.0),
                                                             carla.Rotation(pitch=-89.0, yaw=-90.0)), warm=80, fov=70)

    def ehv_haze(self):
        """The horizon from a drone under the runtime weather's height fog (fog_density, fog_distance, fog_falloff)."""
        self.level("ehv")
        poses = {"d14s": (-175.189, 286.608, 66.109, -11.76, -125.79), "c60": (0.0, 0.0, 77.3, -8.0, -90.0)}
        for dens, dist, fall in ((0, 0, 0.2), (1, 2000, 0.2), (3, 2000, 0.2), (6, 2000, 0.2), (3, 500, 0.05),
                                 (12, 3000, 0.1)):
            self.world.set_weather(carla.WeatherParameters(cloudiness=20, sun_altitude_angle=45.0, sun_azimuth_angle=200.0,
                                                           fog_density=dens, fog_distance=dist, fog_falloff=fall))
            for k, (px, py, pz, pi, ya) in poses.items():
                self.shoot(f"ehv_haze_{k}_d{dens}_s{dist}_f{fall}", carla.Transform(carla.Location(x=px, y=py, z=pz),
                           carla.Rotation(pitch=pi, yaw=ya)), warm=40)

    def ehv_horizon(self):
        """What the dark strip at the horizon is: clouds on/off, the far ring shown/hidden (environment objects FR_*)."""
        self.level("ehv")
        ring = [o.id for o in self.world.get_environment_objects(carla.CityObjectLabel.Any) if "FR_" in o.name]
        self.meta["ring_objects"] = len(ring)
        poses = {"d14s": (-179.315, 280.930, 66.110, -11.84, -125.79), "c400": (0.0, 0.0, 417.3, -6.0, -90.0)}
        for clouds in (20, 0):
            for shown in (True, False):
                self.world.set_weather(carla.WeatherParameters(cloudiness=clouds, sun_altitude_angle=45.0,
                                                               sun_azimuth_angle=200.0))
                if ring:
                    self.world.enable_environment_objects(ring, shown)
                for k, (px, py, pz, pi, ya) in poses.items():
                    self.shoot(f"ehv_horizon_{k}_c{clouds}_ring{int(shown)}",
                               carla.Transform(carla.Location(x=px, y=py, z=pz), carla.Rotation(pitch=pi, yaw=ya)), warm=40)
        if ring:
            self.world.enable_environment_objects(ring, True)

    def tree_lineup(self):
        """The Eindhoven twin's scenery trees side by side on the station's open sand area (names in stills.json, left
        to right), seen from twin_drones' camera at 14 s and closer: which one reads as a palm."""
        self.level("ehv")
        names = ["SM_Beech01_A", "SM_PlatanusBase01_B", "SM_PlatanusBase01_A", "SM_WhiteAsh01_A", "SM_Ash01_A",
                 "SM_Ash01_B", "SM_TreePine01_Lod1", "SM_TreePine02_Lod1", "SM_Oak01_L_A", "SM_Maple01_L_E",
                 "SM_Sassafras01_C", "SM_QuercusRubra01_D", "SM_Wallnut01_A", "SM_Acer01_B"]
        import json as _json
        import math as _m
        cat = _json.loads((Path("coupledcarla/data/meshes_1.0.json")).read_text())
        paths = {}
        for k, v in (cat.get("meshes") or cat).items():
            nm = k.rsplit(".", 1)[-1].rsplit("/", 1)[-1]
            if nm in names:
                paths[nm] = v.get("path", k) if isinstance(v, dict) else k
        lib = self.world.get_blueprint_library()
        cam = (-179.315, 280.93, 66.11, -11.84, -125.79)          # twin_drones at 14 s
        yaw = _m.radians(cam[4])
        fx, fy, rx, ry = _m.cos(yaw), _m.sin(yaw), -_m.sin(yaw), _m.cos(yaw)
        cx, cy = cam[0] + 160.0 * fx, cam[1] + 160.0 * fy            # the sand area, 160 m ahead
        actors, placed = [], []
        for i, nm in enumerate(names):
            if nm not in paths:
                continue
            off = (i - (len(names) - 1) / 2.0) * 9.0
            x, y = cx + off * rx, cy + off * ry
            g = self.world.ground_projection(carla.Location(x=x, y=y, z=80.0), 200.0)
            z = g.location.z if g is not None else 16.0
            bp = lib.find("static.prop.mesh")
            bp.set_attribute("mesh_path", paths[nm])
            a = self.world.try_spawn_actor(bp, carla.Transform(carla.Location(x=x, y=y, z=z)))
            if a is not None:
                actors.append(a)
                placed.append([nm, round(x, 1), round(y, 1), round(z, 2)])
        self.meta["tree_lineup"] = placed
        try:
            self.shoot("tree_lineup_d14s", carla.Transform(carla.Location(x=cam[0], y=cam[1], z=cam[2]),
                                                           carla.Rotation(pitch=cam[3], yaw=cam[4])), warm=40)
            bx, by = cx - 70.0 * fx, cy - 70.0 * fy
            self.shoot("tree_lineup_drone", carla.Transform(carla.Location(x=bx, y=by, z=45.0),
                                                            carla.Rotation(pitch=-18.0, yaw=cam[4])), warm=30)
            ex, ey = cx - 45.0 * fx, cy - 45.0 * fy
            self.shoot("tree_lineup_eye", carla.Transform(carla.Location(x=ex, y=ey, z=18.0),
                                                          carla.Rotation(pitch=6.0, yaw=cam[4])), warm=20, fov=100)
        finally:
            for a in actors:
                a.destroy()

    def ehv_follow(self):
        """twin_eindhoven's chase camera at 4 s (the paving corner left of the road) and 19.5 s (the junction where the
        red spilled over the carriageway)."""
        self.level("ehv")
        for t, (x, y, z, yaw) in (("4s", (290.3, 151.5, 15.9, 58.2)), ("19s", (403.6, 154.9, 15.9, -6.45))):
            self.shoot(f"ehv_follow_{t}", chase(x, y, z, yaw, back=7.0, up=3.0, pitch=-12.0))

    def ehv_cycle(self):
        self.level("ehv")
        for t, (x, y, z, yaw) in (("9s", (289.228, 149.848, 16.126, 61.42)), ("13s", (310.682, 160.596, 15.936, 2.22))):
            self.shoot(f"ehv_cycle_{t}", chase(x, y, z, yaw, back=7.0, up=3.0, pitch=-12.0))
        self.shoot("ehv_cycle_up", carla.Transform(carla.Location(x=300.0, y=150.0, z=60.0),
                                                   carla.Rotation(pitch=-55.0, yaw=30.0)))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--port", type=int, default=2000)
    ap.add_argument("--out", required=True)
    ap.add_argument("--shots", required=True)
    ap.add_argument("--profile", default="CoupledReal")
    ap.add_argument("--old-profile", default="CoupledRealOld")
    a = ap.parse_args(argv)
    client = carla.Client("127.0.0.1", a.port)
    client.set_timeout(600)
    s = Shots(client, a.out, a.profile, a.old_profile)
    ok = True
    for shot in a.shots.split(","):
        t0 = time.time()
        try:
            getattr(s, shot)()
            print(f"{shot}: ok in {time.time() - t0:.0f} s", flush=True)
        except Exception as exc:  # noqa: BLE001
            ok = False
            print(f"{shot}: FAILED {type(exc).__name__}: {exc}", flush=True)
        (Path(a.out) / "stills.json").write_text(json.dumps(s.meta, indent=1))
    try:
        w = client.get_world()
        st = w.get_settings()
        st.synchronous_mode = False
        w.apply_settings(st)
    except Exception:  # noqa: BLE001
        pass
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
