"""Close stills of ridden bicycles on a running CARLA server: the riders' clothes, hands, feet, wheels and legs.

    python tools/rider_check.py --port 2000 --out OUT [ids ...] [--map Town10HD_Opt] [--views front back left right]
                                [--phases 3] [--stand] [--row N]

Each bicycle blueprint (default: every bicycle of the server) is ridden along a straight lane with its physics on, at
RIDE_MS, as the bridge moves SUMO's bikes near a participant (bridge/animate.py: velocity plus throttle, which makes
the rider pedal). The camera is attached to the bike and frames bike and rider at full height: front, back, both
sides, a front three-quarter view, and close views of the jacket (chest, upper back), the hands and the feet.
--phases N takes the side views at N moments 0.2 s apart (the crank turned on: do the legs and wheels move?).
--stand films it standing (one foot down). --row N parks N different bikes side by side for one picture of the mix.

Writes OUT/<short>_<view>[_<phase>].jpg, OUT/<short>_sheet.jpg and OUT/riders.json (per bike: speed kept, tilt,
bounding box, how much the side view changed between two phases below the saddle, as a check that the legs move; and
"contact": how far palms and feet are from grips and pedals, measured on the skeletons, "rig").
Exit 0, or 2 when a bike did not spawn or did not ride. Restores settings and weather.
"""
import argparse
import json
import math
import queue
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

SIZE = (1100, 1400)
RIDE_MS = 4.2         # 15 km/h
DT = 0.05
# view: camera in the bike's frame (x forward, y right, z up from the ground), the point it looks at, fov
VIEWS = {"front": ((3.1, 0.0, 1.25), (0.0, 0.0, 0.95), 42.0), "back": ((-3.1, 0.0, 1.35), (0.0, 0.0, 0.95), 42.0),
         "left": ((0.0, -3.1, 1.15), (0.0, 0.0, 0.92), 42.0), "right": ((0.0, 3.1, 1.15), (0.0, 0.0, 0.92), 42.0),
         "front34": ((2.2, 1.9, 1.5), (0.0, 0.0, 0.95), 44.0), "back34": ((-2.2, -1.9, 1.6), (0.0, 0.0, 0.95), 44.0),
         "back34right": ((-2.2, 1.9, 1.6), (0.0, 0.0, 0.95), 44.0),
         "chest": ((1.35, 0.0, 1.45), (-0.1, 0.0, 1.3), 40.0), "upperback": ((-1.6, 0.0, 1.45), (-0.2, 0.0, 1.3), 40.0),
         "chestleft": ((0.55, -1.35, 1.45), (-0.15, 0.0, 1.3), 40.0),
         "chestright": ((0.55, 1.35, 1.45), (-0.15, 0.0, 1.3), 40.0),
         "hands": ((0.75, -0.95, 1.6), (0.12, 0.0, 1.08), 36.0), "feet": ((0.35, 1.45, 0.45), (-0.1, 0.0, 0.35), 38.0)}
DEFAULT = ("front", "back", "left", "right", "front34", "hands", "feet")


def short_name(bid):
    return bid.replace("vehicle.", "").replace(".", "_")


def look(carla, eye, at):
    dx, dy, dz = at[0] - eye[0], at[1] - eye[1], at[2] - eye[2]
    return carla.Transform(carla.Location(*eye), carla.Rotation(
        pitch=math.degrees(math.atan2(dz, math.hypot(dx, dy))), yaw=math.degrees(math.atan2(dy, dx))))


def straight(world, carla, length=70.0):
    """Start waypoints of straight, level driving lanes at least `length` m long, longest road first."""
    out = []
    for w in world.get_map().generate_waypoints(12.0):
        if w.is_junction or w.lane_type != carla.LaneType.Driving:
            continue
        n = w.next(length)
        if not n:
            continue
        a, b = w.transform, n[0].transform
        d = a.location.distance(b.location)
        head = math.degrees(math.atan2(b.location.y - a.location.y, b.location.x - a.location.x))
        turn = abs((head - a.rotation.yaw + 180) % 360 - 180) + abs((b.rotation.yaw - a.rotation.yaw + 180) % 360 - 180)
        if d > length - 1.0 and turn < 1.5 and abs(a.location.z - b.location.z) < 0.6:
            out.append((turn, w))
    return [w for _t, w in sorted(out, key=lambda x: x[0])]


def rig(v):
    """{bone or socket: [x, y, z]} in the bike's frame (m) of the bicycle's and the rider's skeletons."""
    out = {}
    for names, tfs in ((v.get_bone_names(), v.get_bone_relative_transforms()),
                       (v.get_socket_names(), v.get_socket_relative_transforms())):
        for n, t in zip(names, tfs):
            out.setdefault(n, [round(c, 4) for c in (t.location.x, t.location.y, t.location.z)])
    return out


def contact(rigs):
    """How far (m, the largest over the moments) the rider is from what he should touch: the middle of the curled hand
    from the grip, the ball of the foot from the pedal; with the vector grip -> hand at the first moment."""
    got = {}
    for r in rigs:
        for side, s in (("Left", "L"), ("Right", "R")):
            wrist = r.get(f"crl_hand__{s}")
            grip, pedal = r.get(f"Handler{side}Socket"), r.get(f"{side}PedalSocket") or r.get(f"{side}PedalGeo")
            foot, toe = r.get(f"crl_foot__{s}"), r.get(f"crl_toe__{s}")
            if wrist and grip:
                # a held grip lies in the middle of the curled hand: wrist, knuckle, two finger joints and the tip
                curl = [r[n] for f in ("Middle", "Ring") for n in (f"crl_hand__{s}", f"crl_hand{f}__{s}",
                        f"crl_hand{f}01__{s}", f"crl_hand{f}02__{s}", f"crl_hand{f}End__{s}") if n in r]
                palm = [sum(c[i] for c in curl) / len(curl) for i in range(3)]
                d = [palm[i] - grip[i] for i in range(3)]
                got.setdefault(f"hand_{s}", d)
                got[f"hand_{s}_m"] = max(got.get(f"hand_{s}_m", 0.0), math.hypot(*d))
            if foot and pedal:
                ball = [0.4 * foot[i] + 0.6 * toe[i] for i in range(3)] if toe else foot
                got[f"foot_{s}_m"] = max(got.get(f"foot_{s}_m", 0.0), math.dist(ball, pedal))
    return {k: [round(c, 3) for c in x] if isinstance(x, list) else round(x, 3) for k, x in got.items()}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("ids", nargs="*")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=2000)
    ap.add_argument("--out", required=True)
    ap.add_argument("--map")
    ap.add_argument("--views", nargs="+", default=list(DEFAULT), choices=sorted(VIEWS))
    ap.add_argument("--phases", type=int, default=1)
    ap.add_argument("--settle", type=int, default=16, help="ticks before each still")
    ap.add_argument("--stand", action="store_true")
    ap.add_argument("--row", type=int, default=0)
    ap.add_argument("--start", help="x,y,z,yaw of the lane to ride along instead of searching")
    ap.add_argument("--sun-alt", type=float, default=45.0)
    a = ap.parse_args(argv)
    import carla
    import numpy as np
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
    s.synchronous_mode, s.fixed_delta_seconds = True, DT
    world.apply_settings(s)
    wt = world.get_weather()
    wt.cloudiness, wt.precipitation, wt.precipitation_deposits, wt.wetness, wt.fog_density = 25.0, 0.0, 0.0, 0.0, 0.0
    wt.sun_altitude_angle = a.sun_alt
    lib = world.get_blueprint_library()
    ids = a.ids or sorted(b.id for b in lib.filter("vehicle.*") if b.has_attribute("base_type")
                          and b.get_attribute("base_type").as_str() == "bicycle")
    if a.start:
        x, y, z, yaw = (float(v) for v in a.start.split(","))
        start = carla.Transform(carla.Location(x=x, y=y, z=z), carla.Rotation(yaw=yaw))
    else:
        got = straight(world, carla)
        if not got:
            print("no straight lane on this map")
            return 2
        start = got[0].transform
    wt.sun_azimuth_angle = (start.rotation.yaw + 50.0) % 360
    world.set_weather(wt)
    world.tick()
    fwd = start.get_forward_vector()
    v_ride = carla.Vector3D(fwd.x * RIDE_MS, fwd.y * RIDE_MS, 0.0)
    print(f"{world.get_map().name}: start {start}", flush=True)
    recs, rc = [], 0

    def camera(tf, fov, parent=None):
        bp = lib.find("sensor.camera.rgb")
        for k, v in (("image_size_x", SIZE[0]), ("image_size_y", SIZE[1]), ("fov", fov), ("motion_blur_intensity", 0.0)):
            if bp.has_attribute(k):
                bp.set_attribute(k, str(v))
        cam = world.spawn_actor(bp, tf, attach_to=parent) if parent is not None else world.spawn_actor(bp, tf)
        q = queue.Queue()
        cam.listen(q.put)
        return cam, q

    def image(q, frame):
        while True:
            im = q.get(timeout=120)
            if im.frame >= frame:
                return np.frombuffer(im.raw_data, np.uint8).reshape(im.height, im.width, 4)[:, :, 2::-1].copy()

    def spawn(bid, tf):
        bp = lib.find(bid)
        if bp.has_attribute("role_name"):
            bp.set_attribute("role_name", "ridercheck")
        return world.try_spawn_actor(bp, tf)

    def ride(v, n):
        for _ in range(n):
            if a.stand:
                v.apply_control(carla.VehicleControl(brake=1.0))
            else:
                v.set_target_velocity(v_ride)
                v.set_target_angular_velocity(carla.Vector3D())
                v.apply_control(carla.VehicleControl(throttle=0.3))
            frame = world.tick()
        return frame

    try:
        if a.row:
            return row(a, world, carla, ids, start, spawn, camera, image, out, Image)
        for bid in ids:
            sn = short_name(bid)
            rec = {"id": bid}
            recs.append(rec)
            if not list(lib.filter(bid)):
                rec["error"], rc = "not on this server", 2
                continue
            ims = {}
            tf = carla.Transform(start.location + carla.Location(z=0.15), start.rotation)
            v = spawn(bid, tf)
            if v is None:
                rec["error"], rc = "did not spawn", 2
                continue
            try:
                try:
                    v.set_light_state(carla.VehicleLightState.NONE)
                except RuntimeError:
                    pass
                ride(v, 20)
                rec["rig"] = [rig(v)]
                for i, view in enumerate(a.views):
                    eye, at, fov = VIEWS[view]
                    cam = None
                    try:
                        cam, q = camera(look(carla, eye, at), fov, v)
                        frame = ride(v, a.settle * (2 if i == 0 else 1))    # textures and exposure settle meanwhile
                        im = image(q, frame)
                        for k in range(a.phases if view in ("left", "right", "feet") else 1):
                            if k:
                                frame = ride(v, 4)
                                im = image(q, frame)
                            name = f"{view}_{k}" if k else view
                            ims[name] = im
                            Image.fromarray(im).save(str(out / f"{sn}_{name}.jpg"), quality=92)
                            rec["rig"].append(rig(v))
                    finally:
                        if cam is not None:
                            cam.stop()
                            cam.destroy()
                vel, t = v.get_velocity(), v.get_transform()
                rec["speed"] = round(math.hypot(vel.x, vel.y), 2)
                rec["tilt"] = [round(t.rotation.pitch, 1), round(t.rotation.roll, 1)]
                bb = v.bounding_box
                rec["extent"] = [round(bb.extent.x, 3), round(bb.extent.y, 3), round(bb.extent.z, 3)]
                rec["contact"] = contact(rec["rig"])
            finally:
                v.destroy()
                world.tick()
            if "left" in ims and "left_1" in ims:       # the lower half: legs, crank and wheels
                h = SIZE[1] // 2
                rec["legs_change"] = round(float(np.abs(ims["left"][h:].astype(int) - ims["left_1"][h:]).mean()), 2)
            if ims:
                row_im = Image.new("RGB", (330 * len(ims), 420))
                for i, im in enumerate(ims.values()):
                    row_im.paste(Image.fromarray(im).resize((330, 420)), (330 * i, 0))
                row_im.save(str(out / f"{sn}_sheet.jpg"), quality=90)
            if not a.stand and rec.get("speed", RIDE_MS) < 0.7 * RIDE_MS:
                rec["error"], rc = f"rode at {rec['speed']} m/s only", 2
            print(json.dumps({k: x for k, x in rec.items() if k != "rig"}), flush=True)
    finally:
        world.apply_settings(settings0)
        world.set_weather(weather0)
        (out / "riders.json").write_text(json.dumps(recs, indent=1))
    return rc


def row(a, world, carla, ids, start, spawn, camera, image, out, Image):
    """a.row bikes side by side across the road (standing), one picture per a.row ids."""
    r = start.get_right_vector()
    f = start.get_forward_vector()
    for k in range(0, len(ids), a.row):
        part, vs, cam = ids[k:k + a.row], [], None
        try:
            for i, bid in enumerate(part):
                off = (i - (len(part) - 1) / 2) * 1.15
                loc = start.location + carla.Location(x=r.x * off, y=r.y * off, z=0.15)
                v = spawn(bid, carla.Transform(loc, start.rotation))
                print(f"{bid}: {'ok' if v else 'did not spawn'}", flush=True)
                if v:
                    vs.append(v)
            d = 1.05 * len(part) + 1.5
            loc = start.location + carla.Location(x=f.x * d, y=f.y * d, z=1.5)
            cam, q = camera(carla.Transform(loc, carla.Rotation(pitch=-5.0, yaw=start.rotation.yaw + 180.0)), 60.0)
            for _ in range(50):
                frame = world.tick()
            Image.fromarray(image(q, frame)).save(str(out / f"row{k // a.row:02d}.jpg"), quality=92)
        finally:
            for x in ([cam] if cam else []) + vs:
                x.destroy()
            world.tick()
    return 0


if __name__ == "__main__":
    sys.exit(main())
