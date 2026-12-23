"""Close daylight views of vehicles on a running CARLA server, to look for makers' badges, emblems and lettering.

    python tools/vehicle_closeups.py --port 2000 --out OUT [ids ...] [--parked] [--street N] [--map TUeCampus]

Each vehicle blueprint (default: every vehicle.* of the server, two-wheelers included) stands still, lights off and
physics off, on one driving lane of the loaded level (a real twin, so the stills look like a street) and is filmed
from five cameras 1.2 m high: front and rear (2.5 m beyond its bumper), both sides (3 m beyond its flank, wider lens)
and a front three-quarter view at 2 m from the front corner, where grille badges show best. The spot is picked with
World.cast_ray so nothing stands between the cameras and the car and nothing hangs over it.

--detail adds two close views: the grille from 1 m and the rear door from 1.5 m.
--badges films only the badge check's views: front and rear, from 6 m and from 2 m.
--cockpit adds the steering wheel, close (HUBS), or the driver's view (cockpit.actor_eye; blueprints only).
--parked also films the parked-car static meshes (data/parked_cars.json "1.0") as static.prop.mesh.
--street N places N vehicles (every car, van, lorry and bus the server's traffic may show, liveries.py) queued along the lanes in
front of one camera at the kerb, for a street-level still.

Writes OUT/<short>_<view>.jpg, OUT/<short>_sheet.jpg (the five views), OUT/closeups.json and OUT/sheet.jpg (one
row per vehicle). Restores the world's settings and weather afterwards. Exit 0, or 2 when a vehicle did not spawn.
"""
import argparse
import json
import math
import queue
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # coupledcarla, run as a script

ROOT = Path(__file__).resolve().parent.parent
SIZE = (1600, 1000)
CAM_Z = 1.2
AIM_Z = 0.75
# name: (bearing from the vehicle's heading in degrees, extra distance beyond the box (m), fov)
VIEWS = {"front": (0.0, 2.5, 55.0), "rear": (180.0, 2.5, 55.0), "left": (90.0, 3.0, 80.0),
         "right": (-90.0, 3.0, 80.0), "front34": (35.0, 2.0, 60.0)}
# --detail adds close views of where makers put their badges: name: (bearing, extra (m), fov, camera z, aim z)
DETAIL_VIEWS = {"grille": (0.0, 1.0, 40.0, 0.95, 0.85), "rearclose": (180.0, 1.5, 60.0, 1.15, 1.0)}
# --badges: the badge check's views, front and rear square on from 6 m beyond the bumper (3.2 m across the picture),
# and the same two from 2 m, 0.9 m up, where a raised emblem or letters would still be readable
BADGE_VIEWS = {"front6m": (0.0, 6.0, 30.0, 1.2, 0.75), "rear6m": (180.0, 6.0, 30.0, 1.2, 0.75),
               "front2m": (0.0, 2.0, 50.0, 1.2, 0.8), "rear2m": (180.0, 2.0, 50.0, 1.2, 0.85)}
COCKPIT = (65.0, -24.0)     # --cockpit: field of view and pitch, from the driver's eye down onto the wheel's hub
# the steering wheels' hubs (m, vehicle frame: x forward, y right, z up; from the meshes, cars81): there the cockpit
# view stands 0.42 m behind and 0.2 m above the hub and looks at it, as the driver's eye sees over some of them
HUBS = {"vehicle.lincoln.mkz": (0.52, -0.365, 0.925), "vehicle.mini.cooper": (0.287, -0.407, 1.02),
        "vehicle.ue4.mercedes.ccc": (0.414, -0.375, 0.918), "vehicle.dodge.charger": (0.42, -0.38, 1.027),
        "vehicle.carlacola.actors": (3.166, -0.733, 2.304), "vehicle.firetruck.actors": (3.166, -0.733, 2.304),
        "vehicle.fuso.mitsubishi": (2.569, -0.74, 1.93), "vehicle.tesla.model3": (0.413, -0.396, 0.83),
        "vehicle.nissan.patrol": (0.577, -0.455, 1.30), "vehicle.ue4.ford.mustang": (0.241, -0.245, 0.698),
        "vehicle.sprinter.mercedes": (1.678, -0.45, 1.50)}
STREET_NOT = {"vehicle.firetruck.actors", "vehicle.ambulance.ford", "vehicle.dodgecop.charger", "vehicle.ue4.ford.crown"}
CLOSE_VIEWS = {**DETAIL_VIEWS, **BADGE_VIEWS}
NOMINAL = (3.2, 1.2)        # half length, half width (m) used to test a spot's clearance


def short_name(bid):
    return bid.replace("vehicle.", "").replace("/", "_").replace(".", "_")


def cam_transform(carla, centre, yaw, ext, view):
    bearing, extra, _fov, cam_z, aim_z = VIEWS[view] + (CAM_Z, AIM_Z) if view in VIEWS else CLOSE_VIEWS[view]
    b = math.radians(yaw + bearing)
    # distance from the centre to the box's edge along this bearing, plus the extra metres
    cb, sb = abs(math.cos(math.radians(bearing))), abs(math.sin(math.radians(bearing)))
    edge = min(ext[0] / cb if cb > 1e-3 else 1e9, ext[1] / sb if sb > 1e-3 else 1e9)
    d = edge + extra
    c = carla.Location(x=centre.x + d * math.cos(b), y=centre.y + d * math.sin(b), z=centre.z + cam_z)
    pitch = -math.degrees(math.atan2(cam_z - aim_z, d))
    return carla.Transform(c, carla.Rotation(pitch=pitch, yaw=(yaw + bearing + 180.0) % 360))


def cockpit_transform(carla, v):
    from coupledcarla import cockpit
    tf = v.get_transform()
    r = tf.rotation
    if v.type_id in HUBS:
        x, y, z = HUBS[v.type_id]
        return carla.Transform(tf.transform(carla.Location(x=x - 0.42, y=y, z=z + 0.2)),
                               carla.Rotation(pitch=r.pitch - 25.5, yaw=r.yaw, roll=r.roll))
    x, y, z, _pitch = cockpit.actor_eye(v, "driver", False, "1.0")
    return carla.Transform(tf.transform(carla.Location(x=x, y=y, z=z)),
                           carla.Rotation(pitch=r.pitch + COCKPIT[1], yaw=r.yaw, roll=r.roll))


def clear(world, carla, centre, yaw):
    """Nothing between any camera and the nominal car, nothing above the car or the cameras, ground under each."""
    for z in (0.3, 1.0, 1.8, 2.5):
        if world.cast_ray(carla.Location(x=centre.x, y=centre.y, z=centre.z + z),
                          carla.Location(x=centre.x, y=centre.y, z=centre.z + 12.0)):
            return False
    for view in (*VIEWS, "front6m", "rear6m"):
        tf = cam_transform(carla, centre, yaw, NOMINAL, view)
        c = tf.location
        for z in (0.4, 1.0, 1.6):
            hits = world.cast_ray(c, carla.Location(x=centre.x, y=centre.y, z=centre.z + z))
            if any(str(h.label).split(".")[-1].lower() not in ("roads", "roadlines", "ground", "terrain", "sidewalks")
                   for h in hits):
                return False
        if world.cast_ray(c, carla.Location(x=c.x, y=c.y, z=c.z + 8.0)):
            return False
        under = world.cast_ray(c, carla.Location(x=c.x, y=c.y, z=c.z - 3.0))
        if not under or abs(under[0].location.z - centre.z) > 0.5:
            return False
    return True


def find_spot(world, carla, avoid=()):
    pts = world.get_map().get_spawn_points()
    wps = world.get_map().generate_waypoints(6.0)
    cands = [(p.location, p.rotation.yaw) for p in pts] + [(w.transform.location, w.transform.rotation.yaw)
                                                           for w in wps if w.lane_type == carla.LaneType.Driving]
    for loc, yaw in cands:
        if any(loc.distance(a) < 30 for a in avoid):
            continue
        hits = world.cast_ray(carla.Location(x=loc.x, y=loc.y, z=loc.z + 3.0),
                              carla.Location(x=loc.x, y=loc.y, z=loc.z - 3.0))
        if not hits:
            continue
        g = carla.Location(x=loc.x, y=loc.y, z=hits[0].location.z)
        if clear(world, carla, g, yaw):
            return g, yaw
    return None


def parked_meshes():
    d = json.loads((ROOT / "coupledcarla" / "data" / "parked_cars.json").read_text())
    return sorted(d.get("1.0", {}))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("ids", nargs="*", help="blueprint ids or /Game/ static mesh paths (default: every vehicle.*)")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=2000)
    ap.add_argument("--out", required=True)
    ap.add_argument("--map", help="load this level first (default: the loaded one)")
    ap.add_argument("--parked", action="store_true", help="also the parked-car static meshes")
    ap.add_argument("--only-parked", action="store_true")
    ap.add_argument("--detail", action="store_true", help="also close views of the grille and the rear door")
    ap.add_argument("--badges", action="store_true", help="only the badge check's views: front and rear from 6 m and 2 m")
    ap.add_argument("--cockpit", action="store_true", help="also the steering wheel from the driver's eye")
    ap.add_argument("--street", type=int, default=0, help="a street still with N vehicles instead")
    ap.add_argument("--spot", help="x,y,z,yaw instead of searching")
    ap.add_argument("--sun-alt", type=float, default=50.0)
    ap.add_argument("--sun-az", type=float, default=None)
    ap.add_argument("--color", default="200,200,200", help="body colour of vehicles that take one")
    a = ap.parse_args(argv)
    import numpy as np
    import carla
    from PIL import Image
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    client = carla.Client(a.host, a.port)
    client.set_timeout(600.0)
    world = client.get_world()
    if a.map and not world.get_map().name.endswith(a.map):
        world = client.load_world(a.map)
        time.sleep(5)
    client.set_timeout(120.0)
    settings0, weather0 = world.get_settings(), world.get_weather()
    s = world.get_settings()
    s.synchronous_mode, s.fixed_delta_seconds = True, 0.05
    world.apply_settings(s)
    wt = world.get_weather()
    wt.cloudiness, wt.precipitation, wt.precipitation_deposits, wt.wetness, wt.fog_density = 15.0, 0.0, 0.0, 0.0, 0.0
    wt.sun_altitude_angle = a.sun_alt
    if a.sun_az is not None:
        wt.sun_azimuth_angle = a.sun_az
    world.set_weather(wt)
    world.tick()
    lib = world.get_blueprint_library()
    meta = {"map": world.get_map().name, "vehicles": []}
    actors, rc = [], 0

    def snap(transforms_fovs, settle=30):
        # one camera at a time: five 1600x1000 cameras at once ran a 16 GB card out of video memory at Epic
        # (lin5080-2, Shibuya, 2026-12-20)
        if len(transforms_fovs) > 1:
            return [snap1 for tf_fov in transforms_fovs for snap1 in snap([tf_fov], settle)]
        cams, qs = [], []
        for tf, fov in transforms_fovs:
            bp = lib.find("sensor.camera.rgb")
            for k, v in (("image_size_x", SIZE[0]), ("image_size_y", SIZE[1]), ("fov", fov),
                         ("motion_blur_intensity", 0.0)):
                if bp.has_attribute(k):
                    bp.set_attribute(k, str(v))
            cam = world.spawn_actor(bp, tf)
            q = queue.Queue()
            cam.listen(q.put)
            cams.append(cam)
            qs.append(q)
        try:
            got = None
            for _ in range(settle):
                frame = world.tick()
                got = []
                for q in qs:
                    while True:
                        im = q.get(timeout=120)
                        if im.frame >= frame:
                            break
                    got.append(im)
            return [np.frombuffer(im.raw_data, dtype=np.uint8).reshape(im.height, im.width, 4)[:, :, 2::-1].copy()
                    for im in got]
        finally:
            for c in cams:
                c.stop()
                c.destroy()

    try:
        if a.spot:
            x, y, z, yaw = (float(v) for v in a.spot.split(","))
            spot = (carla.Location(x=x, y=y, z=z), yaw)
        else:
            spot = find_spot(world, carla)
        if spot is None:
            print("no clear spot found")
            return 2
        centre, yaw = spot
        meta["spot"] = [round(centre.x, 2), round(centre.y, 2), round(centre.z, 2), round(yaw, 1)]
        print(f"spot {meta['spot']} on {meta['map']}", flush=True)
        if a.street:
            return street(a, world, carla, lib, snap, centre, yaw, out, meta)
        todo = [] if a.only_parked else (a.ids or sorted(b.id for b in lib.filter("vehicle.*")))
        todo = [("mesh", t) if t.startswith("/Game/") else ("bp", t) for t in todo]
        if a.parked or a.only_parked:
            todo += [("mesh", m) for m in parked_meshes()]
        sheet_rows = []
        for kind, name in todo:
            rec = {"id": name, "kind": kind}
            if kind == "bp":
                if not lib.filter(name):
                    rec["error"] = "not in the blueprint library"
                    meta["vehicles"].append(rec)
                    rc = 2
                    continue
                bp = lib.find(name)
                if bp.has_attribute("color"):
                    bp.set_attribute("color", a.color)
                if bp.has_attribute("role_name"):
                    bp.set_attribute("role_name", "closeup")
            else:
                bp = lib.find("static.prop.mesh")
                bp.set_attribute("mesh_path", name)
            tf = carla.Transform(carla.Location(x=centre.x, y=centre.y, z=centre.z + (0.3 if kind == "bp" else 0.0)),
                                 carla.Rotation(yaw=yaw))
            v = world.try_spawn_actor(bp, tf)
            if v is None:
                rec["error"] = "did not spawn"
                meta["vehicles"].append(rec)
                rc = 2
                continue
            try:
                for _ in range(30):
                    world.tick()          # settle on its wheels
                if kind == "bp":
                    v.set_simulate_physics(False)
                    try:
                        v.set_light_state(carla.VehicleLightState.NONE)
                    except Exception:  # noqa: BLE001
                        pass
                bb = v.bounding_box
                ext = (bb.extent.x, bb.extent.y)
                c = v.get_transform().transform(bb.location)
                c = carla.Location(x=c.x, y=c.y, z=centre.z)
                rec["extent"] = [round(bb.extent.x, 2), round(bb.extent.y, 2), round(bb.extent.z, 2)]
                views = list(BADGE_VIEWS) if a.badges else list(VIEWS) + (list(DETAIL_VIEWS) if a.detail else [])
                shots = [(cam_transform(carla, c, yaw, ext, vw), {**VIEWS, **CLOSE_VIEWS}[vw][2]) for vw in views]
                if a.cockpit and kind == "bp":
                    views.append("cockpit")
                    shots.append((cockpit_transform(carla, v), COCKPIT[0]))
                ims = snap(shots)
            finally:
                v.destroy()
                world.tick()
            sn = short_name(name.rsplit("/", 1)[-1].split(".")[0] if kind == "mesh" else name)
            rec["short"] = sn
            for vw, im in zip(views, ims):
                Image.fromarray(im).save(str(out / f"{sn}_{vw}.jpg"), quality=92)
            small = [Image.fromarray(im).resize((400, 250)) for im in ims]
            row = Image.new("RGB", (400 * len(small), 250))
            for i, im in enumerate(small):
                row.paste(im, (400 * i, 0))
            row.save(str(out / f"{sn}_sheet.jpg"), quality=90)
            sheet_rows.append(row)
            meta["vehicles"].append(rec)
            print(json.dumps(rec), flush=True)
        if sheet_rows:
            for k in range(0, len(sheet_rows), 12):
                part = sheet_rows[k:k + 12]
                sh = Image.new("RGB", (part[0].width, 250 * len(part)))
                for i, r in enumerate(part):
                    sh.paste(r, (0, 250 * i))
                sh.save(str(out / f"sheet{k // 12:02d}.jpg"), quality=88)
    finally:
        for c in actors:
            try:
                c.destroy()
            except Exception:  # noqa: BLE001
                pass
        try:
            world.apply_settings(settings0)
            world.set_weather(weather0)
        except Exception:  # noqa: BLE001
            pass
        (out / "closeups.json").write_text(json.dumps(meta, indent=1, default=str))
    return rc


def street(a, world, carla, lib, snap, centre, yaw, out, meta):
    """N vehicles queued along the lane of the spot and its neighbours, filmed from the kerb looking along it."""
    import random
    from PIL import Image
    rng = random.Random(3)
    m = world.get_map()
    wp = m.get_waypoint(centre)
    lanes = [wp]
    for side in ("get_left_lane", "get_right_lane"):
        w = getattr(wp, side)()
        if w is not None and w.lane_type == carla.LaneType.Driving:
            lanes.append(w)
    # the traffic the clips can show on this server: cars, vans, the lorry and the bus, never a blocked livery; every
    # model once before one comes again
    try:
        from coupledcarla import liveries
        liveries.see(lib)
    except Exception:  # noqa: BLE001 - outside the repo: block nothing
        liveries = None
    ids = a.ids or [b.id for b in lib.filter("vehicle.*") if b.has_attribute("base_type")
                    and b.get_attribute("base_type").as_str().lower() in ("car", "van", "truck", "bus")
                    and not (liveries and liveries.is_blocked(b.id)) and b.id not in STREET_NOT]
    order = rng.sample(ids, len(ids))
    colours = ["30,60,140", "175,178,182", "18,18,20", "236,236,234", "120,20,20", "90,90,95", "200,200,200"]
    placed = []
    for i in range(a.street):
        lane = lanes[i % len(lanes)]
        dist = 6.0 + 9.0 * (i // len(lanes)) + rng.uniform(-1.0, 1.0)
        nxt = lane.next(dist) if lane.lane_id * wp.lane_id > 0 else lane.previous(dist)
        if not nxt:
            continue
        tf = nxt[0].transform
        tf.location.z += 0.3
        bp = lib.find(order[len(placed) % len(order)])
        if bp.has_attribute("color"):
            bp.set_attribute("color", rng.choice(colours))
        v = world.try_spawn_actor(bp, tf)
        if v is not None:
            placed.append(v)
    try:
        for _ in range(40):
            world.tick()
        for v in placed:
            v.set_simulate_physics(False)
        # the camera: on the right kerb 2 m beside the lane, looking along it
        r = math.radians(yaw)
        right = (math.cos(r + math.pi / 2), math.sin(r + math.pi / 2))
        half = wp.lane_width / 2 + 2.0
        c = carla.Location(x=centre.x - 4 * math.cos(r) + half * right[0],
                           y=centre.y - 4 * math.sin(r) + half * right[1], z=centre.z + 1.6)
        tf = carla.Transform(c, carla.Rotation(pitch=-4.0, yaw=yaw - 8.0))
        im = snap([(tf, 70.0)], settle=40)[0]
        Image.fromarray(im).save(str(out / "street.jpg"), quality=92)
        meta["street"] = [v.type_id for v in placed]
    finally:
        for v in placed:
            v.destroy()
        (out / "closeups.json").write_text(json.dumps(meta, indent=1, default=str))
    return 0


if __name__ == "__main__":
    sys.exit(main())
