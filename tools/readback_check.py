#!/usr/bin/env python3
"""Do CARLA's camera images stay right, and how fast are they, with carla.Camera.ReadbacksInFlight on and off?

For a server or package built with unreal/patches/ImageUtil_ReadbacksInFlight.patch (README "Performance"). Run it on the
machine of the server, with a level loaded and nobody else using that server:

    python tools/readback_check.py --port 2000 --at X Y Z PITCH YAW [--part sync async lag] [--out result.json]

sync   a rig of rgb, depth, semantic, instance and a second depth camera plus a lidar moves every tick. Every image must
       come, carry the frame number of its tick and the pose of its tick, and match the same tick of the old way
       (setting 0). Only rgb may differ (moving clouds, exposure), and by less than one tick of movement.
async  the rig jumps between two poses; every image must show the pose that its own header names, in order. Skipped
       images are counted: CARLA skips one while the client is still receiving the one before.
lag    time from just before world.tick(), where a driver's input goes in, to the arrival of that tick's image.

Exit code 1 when an image is lost (sync), late, mixed up or different."""
import argparse
import json
import queue
import socket
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
CVAR = "carla.Camera.ReadbacksInFlight"
KINDS = {"rgb": ("camera.rgb", (1280, 720)), "depth": ("camera.depth", (1280, 720)),
         "semantic": ("camera.semantic_segmentation", (1280, 720)),
         "instance": ("camera.instance_segmentation", (1280, 720)), "depth2": ("camera.depth", (640, 360)),
         "lidar": ("lidar.ray_cast_semantic", None)}


def console(host, port, cmd):
    """Unreal console command over CARLA's RPC (msgpack by hand: not every venv has msgpack)."""
    b = cmd.encode()
    s = (bytes([0xa0 | len(b)]) if len(b) < 32 else b"\xd9" + bytes([len(b)])) + b
    name = b"console_command"
    with socket.create_connection((host, port), timeout=10) as sk:
        sk.settimeout(60)
        sk.sendall(b"\x94\x00\x01" + bytes([0xa0 | len(name)]) + name + b"\x92\x91\xc2" + s)
        sk.recv(1 << 16)


def compare(a, b, steps):
    """Two takes {step: bytes} of one sensor: how many steps are the same, the largest mean difference of a step, and
    the mean difference to the NEXT step of b, which is what an image of the wrong tick would give."""
    same, worst, to_next = 0, 0.0, []
    for k in range(steps):
        p, q = a[k], b[k]
        if p.size != q.size:
            return {"identical": 0, "worst": None, "to_next": None}
        d = float(np.abs(p.astype(np.int16) - q.astype(np.int16)).mean())
        same, worst = same + (d == 0.0), max(worst, d)
        if k + 1 < steps and b[k + 1].size == p.size:
            to_next.append(float(np.abs(p.astype(np.int16) - b[k + 1].astype(np.int16)).mean()))
    return {"identical": same, "worst": round(worst, 3), "to_next": round(float(np.mean(to_next)), 3) if to_next else None}


def fits(diff):
    """compare()'s result belongs to the right ticks: nearer to its own tick than to the next one."""
    return diff["worst"] is not None and (diff["worst"] == 0.0 or diff["to_next"] is None
                                          or diff["worst"] < 0.75 * diff["to_next"])


class Check:
    def __init__(self, args):
        import carla
        from coupledcarla.compat import fine_timer
        fine_timer()
        self.carla, self.a, self.bad, self.res = carla, args, [], []
        client = carla.Client(args.host, args.port)
        client.set_timeout(120)
        self.client, self.world = client, client.get_world()
        self.lib = self.world.get_blueprint_library()

    def say(self, **k):
        self.res.append(k)
        print(json.dumps(k), flush=True)

    def flight(self, n):
        console(self.a.host, self.a.port, f"{CVAR} {n}")

    def mode(self, sync, dt=None):
        s = self.world.get_settings()
        s.synchronous_mode, s.fixed_delta_seconds = sync, dt
        self.world.apply_settings(s)

    def pose(self, dx=0.0, dyaw=0.0):
        x, y, z, pitch, yaw = self.a.at
        return self.carla.Transform(self.carla.Location(x + dx, y, z), self.carla.Rotation(pitch=pitch, yaw=yaw + dyaw))

    def turned(self, tf):
        return (tf.rotation.yaw - self.a.at[4] + 180) % 360 - 180

    def spawn(self, name, size=None):
        kind, own = KINDS[name]
        bp, size = self.lib.find("sensor." + kind), size or own
        if own:
            bp.set_attribute("image_size_x", str(size[0]))
            bp.set_attribute("image_size_y", str(size[1]))
        else:
            bp.set_attribute("rotation_frequency", "50")
            bp.set_attribute("points_per_second", "200000")
        return self.world.spawn_actor(bp, self.pose())

    def move(self, sensors, tf):
        """In one confirmed batch: a plain set_transform() is not awaited and can land after the tick that follows it."""
        self.client.apply_batch_sync([self.carla.command.ApplyTransform(s.id, tf) for s in sensors], False)

    @staticmethod
    def end(sensors):
        for s in sensors:
            s.stop()
            s.destroy()
        time.sleep(1)

    def take(self, n, wait, steps=40):
        self.flight(n)
        rig, q = {k: self.spawn(k) for k in KINDS}, {k: queue.Queue() for k in KINDS}
        for k, s in rig.items():
            s.listen(q[k].put)
        for _ in range(40):
            self.world.tick()                   # exposure and histories settle
        time.sleep(2)
        for v in q.values():
            while not v.empty():
                v.get()
        step, got, wrong = {}, {k: {} for k in KINDS}, 0
        t0 = time.perf_counter()

        def keep(k, im):
            i = step.get(im.frame)
            if i is None:
                return 1
            got[k][i] = np.frombuffer(im.raw_data, np.uint8).copy()
            return int(abs(self.turned(im.transform) - 1.5 * i) > 0.05)
        for i in range(steps):
            self.move(rig.values(), self.pose(0.1 * i, 1.5 * i))
            f = self.world.tick()
            step[f] = i
            if wait:
                for k in KINDS:
                    im = q[k].get(timeout=30)
                    wrong += (im.frame != f) + keep(k, im)
        rate = steps / (time.perf_counter() - t0)
        time.sleep(2)
        for k in KINDS:
            while not q[k].empty():
                wrong += keep(k, q[k].get())
        self.end(rig.values())
        lost = sum(steps - len(v) for v in got.values())
        self.say(part="sync", in_flight=n, awaited=wait, ticks_s=round(rate, 1), wrong_frame_or_pose=wrong, lost=lost)
        if wrong or lost:
            self.bad.append(f"sync, {n} in flight: {wrong} images of a wrong tick, {lost} lost")
        return got, lost

    def sync(self, steps=40):
        self.mode(True, 0.02)
        ref, _ = self.take(0, True, steps)
        for n, wait in ((0, True), (2, True), (0, False), (2, False)):
            got, lost = self.take(n, wait, steps)
            if lost:
                continue
            for k in KINDS:
                d = compare(got[k], ref[k], steps)
                self.say(part="sync", in_flight=n, awaited=wait, sensor=k, steps=steps, **d)
                if not fits(d):
                    self.bad.append(f"sync, {n} in flight, {k}: not the picture of its tick ({d})")

    def swing(self, seconds, hold=None):
        kinds = [k for k in KINDS if k not in ("lidar", "depth2")]
        rig, got = {k: self.spawn(k, (960, 540)) for k in kinds}, {k: [] for k in kinds}
        for k, s in rig.items():
            s.listen(lambda im, v=got[k]: v.append((im.frame, int(self.turned(im.transform) > 20),
                                                    np.frombuffer(im.raw_data, np.uint8).reshape(-1, 4)[::4].copy())))
        t0, i = time.time(), 0
        while time.time() - t0 < seconds:
            self.move(rig.values(), self.pose(0.0, 40.0 * (i % 2 if hold is None else hold)))
            time.sleep(0.05)
            i += 1
        self.end(rig.values())
        return got

    def asynchronous(self, seconds=10):
        self.mode(False)
        self.flight(0)
        ref = [{k: v[-1][2].astype(np.int16) for k, v in self.swing(4, hold).items()} for hold in (0, 1)]
        for n in (0, 2, 0, 2):
            self.flight(n)
            for k, v in self.swing(seconds).items():
                v = v[3:]
                fr = [e[0] for e in v]
                wrong = sum(np.abs(a - ref[p][k]).mean() >= np.abs(a - ref[1 - p][k]).mean() for _, p, a in v)
                order = all(p < q for p, q in zip(fr, fr[1:]))
                self.say(part="async", in_flight=n, sensor=k, images=len(v), wrong_content=int(wrong), in_order=order,
                         skipped=fr[-1] - fr[0] + 1 - len(v) if fr else None)
                if wrong or not order or not v:
                    self.bad.append(f"async, {n} in flight, {k}: {wrong} of {len(v)} images wrong, in order: {order}")

    def lag(self, ticks=240):
        self.mode(True, 0.02)
        for hz in (30, 60, 0):
            for n in (0, 2):
                self.flight(n)
                cam, at, sent = self.spawn("rgb", (1920, 1080)), {}, {}
                cam.listen(lambda im, v=at: v.__setitem__(im.frame, time.perf_counter()))
                for _ in range(20):
                    self.world.tick()
                time.sleep(1)
                t0 = due = time.perf_counter()
                for _ in range(ticks):
                    if hz:
                        time.sleep(max(0.0, due - time.perf_counter()))
                        due = max(due + 1 / hz, time.perf_counter() - 1 / hz)
                    t = time.perf_counter()
                    sent[self.world.tick()] = t
                rate = ticks / (time.perf_counter() - t0)
                time.sleep(1)
                self.end([cam])
                v = sorted((at[f] - t) * 1e3 for f, t in sent.items() if f in at)
                self.say(part="lag", paced_hz=hz, in_flight=n, ticks_s=round(rate, 1), images=len(v),
                         lag_ms=round(v[len(v) // 2], 1), lag_ms_p95=round(v[int(len(v) * 0.95)], 1))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=2000)
    ap.add_argument("--at", type=float, nargs=5, required=True, metavar=("X", "Y", "Z", "PITCH", "YAW"))
    ap.add_argument("--part", nargs="+", choices=("sync", "async", "lag"), default=["sync", "async", "lag"])
    ap.add_argument("--leave", type=int, default=2, help="the setting to leave the server with (default 2)")
    ap.add_argument("--out", help="also write the results as JSON")
    args = ap.parse_args(argv)
    c = Check(args)
    try:
        for part in args.part:
            {"sync": c.sync, "async": c.asynchronous, "lag": c.lag}[part]()
    finally:
        c.mode(False)
        c.flight(args.leave)
    if args.out:
        with open(args.out, "w", encoding="utf-8") as f:
            json.dump({"results": c.res, "bad": c.bad}, f, indent=1)
    print("\n".join(["READBACK CHECK FAILED"] + c.bad) if c.bad else "READBACK CHECK OK", flush=True)
    return 1 if c.bad else 0


if __name__ == "__main__":
    sys.exit(main())
