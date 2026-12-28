#!/usr/bin/env python3
"""Do Python's other threads keep running while a CARLA client call waits for the server?

    python tools/gil_check.py --port 2000 [--map Town02_Opt] [--hold 0.4] [--json OUT.json] [--expect-free]

A call that waits with Python's lock (the GIL) held stops every other Python thread. When one of them is about to take a
camera image, the server cannot send, does not answer the call either, and both sit until its 10 s limit: the film loses
frames. unreal/patches/PythonAPI_ReleaseGIL.patch lets these calls wait without the lock.

The client talks to the server through a relay (a process of its own) that holds back every answer for `--hold` seconds,
so each call surely waits. Meanwhile a thread notes the time every 2 ms: a gap as long as the wait means that the call
kept the lock. Per call: free, HELD, or "no wait" (it did not ask the server, so it proves nothing). It needs a running
server and no renderer (-nullrhi). It loads --map and spawns a car, a walker and a GNSS sensor, so use a server nobody
else uses."""
import argparse
import json
import multiprocessing
import queue
import socket
import sys
import threading
import time


def _pump(src, dst, hold):
    """Bytes from src to dst, each `hold.value` seconds after it came."""
    q = queue.Queue()

    def send():
        while True:
            due, data = q.get()
            time.sleep(max(0.0, due - time.monotonic()))
            try:
                if not data:
                    dst.shutdown(socket.SHUT_WR)
                    return
                dst.sendall(data)
            except OSError:
                return
    threading.Thread(target=send, daemon=True).start()
    while True:
        try:
            data = src.recv(1 << 16)
        except OSError:
            data = b""
        q.put((time.monotonic() + (hold.value if hold else 0.0), data))
        if not data:
            return


def relay(host, port, hold, ready):
    """Pass a port of our own (sent through `ready`) on to host:port; only the answers are held back."""
    s = socket.create_server(("127.0.0.1", 0))
    ready.put(s.getsockname()[1])
    while True:
        a, _ = s.accept()
        b = socket.create_connection((host, port))
        for x in (a, b):
            x.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        threading.Thread(target=_pump, args=(a, b, None), daemon=True).start()
        threading.Thread(target=_pump, args=(b, a, hold), daemon=True).start()


def start_relay(host, port):
    """(the relay's port, its hold time in seconds as a shared value, its process)"""
    ctx = multiprocessing.get_context("spawn")
    hold, ready = ctx.Value("d", 0.0), ctx.Queue()
    p = ctx.Process(target=relay, args=(host, port, hold, ready), daemon=True)
    p.start()
    return ready.get(timeout=30), hold, p


def longest_gap(call):
    """(seconds the call took, longest time another Python thread stood still during it, what it returned)"""
    beats, end, going = [], threading.Event(), threading.Event()

    def beat():
        while not end.is_set():
            beats.append(time.perf_counter())
            going.set()
            time.sleep(0.002)
    t = threading.Thread(target=beat, daemon=True)
    t.start()
    going.wait()
    a = time.perf_counter()
    try:
        out = call()
    finally:
        b = time.perf_counter()
        end.set()
        t.join()
    marks = [a] + [x for x in beats if a < x < b] + [b]
    return b - a, max(y - x for x, y in zip(marks, marks[1:])), out


def verdict(took, gap, hold):
    return "no wait" if took < 0.5 * hold else "HELD" if gap > 0.5 * hold else "free"


def calls(carla, client, world):
    """(name, call) for the calls that ask the server, and what to destroy afterwards."""
    lib, m = world.get_blueprint_library(), world.get_map()
    spots, made = m.get_spawn_points(), []

    def spawn(bp, tf, parent=None):
        a = world.spawn_actor(bp, tf, attach_to=parent)
        made.append(a)
        return a
    car = spawn(next(b for b in lib.filter("vehicle.*") if b.get_attribute("number_of_wheels").as_int() == 4), spots[0])
    foot = carla.Transform(spots[1].location + carla.Location(z=1.0))
    walker = spawn(lib.filter("walker.pedestrian.*")[0], foot)
    gnss = spawn(lib.find("sensor.other.gnss"), carla.Transform(), car)
    world.wait_for_tick()
    at, up, down = car.get_location(), carla.Location(z=5.0), carla.Vector3D(0, 0, -1)
    wheel, lm, part = carla.VehicleWheelLocation.FL_Wheel, world.get_lightmanager(), car.get_component_names()[0]
    out = [
        ("World.ground_projection", lambda: world.ground_projection(at + up, 50.0)),
        ("World.project_point", lambda: world.project_point(at + up, down, 50.0)),
        ("World.cast_ray", lambda: world.cast_ray(at + up, at - up)),
        ("World.get_vehicles_light_states", world.get_vehicles_light_states),
        ("World.get_level_bbs", lambda: world.get_level_bbs(carla.CityObjectLabel.TrafficLight)),
        ("World.get_environment_objects", lambda: world.get_environment_objects(carla.CityObjectLabel.TrafficLight)),
        ("World.get_names_of_all_objects", world.get_names_of_all_objects),
        ("World.get_actors(ids)", lambda: world.get_actors([car.id, walker.id])),
        ("World.get_weather", world.get_weather),
        ("Client.get_world", client.get_world),
        ("Actor.get_bone_names", walker.get_bone_names),
        ("Actor.get_bone_world_transforms", walker.get_bone_world_transforms),
        ("Actor.get_bone_relative_transforms", walker.get_bone_relative_transforms),
        ("Actor.get_component_names", car.get_component_names),
        ("Actor.get_component_world_transform", lambda: car.get_component_world_transform(part)),
        ("Actor.get_socket_names", car.get_socket_names),
        ("Actor.get_socket_world_transforms", car.get_socket_world_transforms),
        ("Actor.set_simulate_physics", lambda: car.set_simulate_physics(True)),
        ("Actor.set_collisions", lambda: car.set_collisions(True)),
        ("Vehicle.get_physics_control", car.get_physics_control),
        ("Vehicle.get_wheel_steer_angle", lambda: car.get_wheel_steer_angle(wheel)),
        ("Vehicle.get_vehicle_bone_world_transforms", car.get_vehicle_bone_world_transforms),
        ("Walker.get_bones", walker.get_bones),
        ("Sensor.listen", lambda: gnss.listen(lambda _: None)),
        ("LightManager.get_all_lights", lm.get_all_lights),
    ]
    lights = [a for a in world.get_actors() if a.type_id == "traffic.traffic_light"]
    if lights:
        out += [("TrafficLight.get_group_traffic_lights", lights[0].get_group_traffic_lights),
                ("TrafficLight.get_light_boxes", lights[0].get_light_boxes),
                ("TrafficLight.get_stop_waypoints", lights[0].get_stop_waypoints)]
    return out, made


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=2000)
    ap.add_argument("--map", help="load this map first")
    ap.add_argument("--hold", type=float, default=0.4, help="seconds each answer is held back")
    ap.add_argument("--json")
    ap.add_argument("--expect-free", action="store_true", help="exit 1 when a call keeps the lock or fails")
    o = ap.parse_args()
    import carla
    port, hold, proc = start_relay(o.host, o.port)
    made, rows = [], []
    try:
        client = carla.Client("127.0.0.1", port)
        client.set_timeout(300.0)
        world = client.load_world(o.map) if o.map else client.get_world()
        todo, made = calls(carla, client, world)
        for name, f in todo:
            hold.value = o.hold
            try:
                took, gap, _ = longest_gap(f)
                rows.append([name, verdict(took, gap, o.hold), round(took, 3), round(gap, 3)])
            except Exception as err:  # noqa: BLE001 - a call this server does not know must not end the check
                rows.append([name, f"{type(err).__name__}: {err}"[:90], None, None])
            finally:
                hold.value = 0.0
            print("{:45s} {:8s} took {} s, other threads stood still for {} s".format(*rows[-1]), flush=True)
    finally:
        hold.value = 0.0
        for a in reversed(made):
            a.destroy()
        proc.terminate()
    n = {k: sum(r[1] == k for r in rows) for k in ("free", "HELD", "no wait")}
    n["failed"] = len(rows) - sum(n.values())
    print("carla", carla.__file__, "|", ", ".join(f"{v} {k}" for k, v in n.items()))
    if o.json:
        with open(o.json, "w", encoding="utf-8") as f:
            json.dump({"carla": carla.__file__, "hold_s": o.hold, "calls": rows}, f, indent=1)
    return int(o.expect_free and bool(n["HELD"] or n["failed"]))


if __name__ == "__main__":
    sys.exit(main())
