"""The remote page without CARLA (python -m coupledcarla.remote --demo street | bridge): a drawn street or a ship's
bridge on the water that the same page, gateway, link, encoder, virtual input and fail-safe rules drive as in a real
session (remote.py starts it in the place of remotestation.py). For trying the page and for end-to-end tests: simple
shapes and simple motion, no simulation of anything, and no result of a study comes from it.

The picture has a fine grain so that its JPEGs are about as large as those of a CARLA street, the panel at the bottom
shows the response button (B) with a lamp whose colour a test client can look for, and logs/remote_demo/<time>_<role>/
gets events.csv and remote_quality.csv as a trial's folder does.
"""
import argparse
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

from . import remotelog, shipinput
from .remoteinput import CODES, FailSafeDriver, FailSafeHelm, VirtualInput
from .remotelink import StationEnd

HZ = 25.0
LAMP = (0.5, 0.955)                     # the response lamp's place (shares of the picture), green while B is held
LAMP_ON, LAMP_OFF = (50, 215, 80), (120, 60, 60)
FOV = 90.0


class K:
    """The pygame key names shipinput.HelmKeys asks for, without pygame: every name stands for itself."""


for _name in {*CODES.values(), "K_ESCAPE"}:
    setattr(K, _name, _name)


class Control:
    """What carla.VehicleControl has, for FailSafeDriver."""

    def __init__(self):
        self.throttle = self.brake = self.steer = 0.0
        self.hand_brake = self.reverse = False


class Keys:
    """inputs.Keyboard's driving keys (without CARLA)."""

    def __init__(self, vin):
        self.vin, self.ctl, self.steer = vin, Control(), 0.0

    def control(self, _vehicle, events=()):
        on, c = self.vin.pressed, self.ctl
        if "K_q" in events:
            c.reverse = not c.reverse
        c.throttle = float(on("K_w") or on("K_UP"))
        c.brake = float(on("K_s") or on("K_DOWN"))
        want = float(on("K_d") or on("K_RIGHT")) - float(on("K_a") or on("K_LEFT"))
        self.steer += max(-0.05, min(0.05, 0.6 * want - self.steer)) if want else -0.3 * self.steer
        c.steer, c.hand_brake = self.steer, bool(on("K_SPACE"))
        return c


class Helm:
    """PygameHelm's keyboard part (without pygame)."""

    def __init__(self, vin):
        self.vin, self.keyboard = vin, shipinput.HelmKeys()

    def poll(self, events):
        return self.keyboard.keys(self.vin.pressed, events, K, time.monotonic())


def box(x, y, w, d, h, colour, z=0.0):
    """The faces of a box: (corner points, colour)."""
    a, b, c, e = (x, y), (x + w, y), (x + w, y + d), (x, y + d)
    return [([(*p, z), (*q, z), (*q, z + h), (*p, z + h)], tuple(int(k * s) for k in colour))
            for p, q, s in ((a, b, 0.8), (b, c, 0.65), (c, e, 0.8), (e, a, 0.95))] + \
           [([(*p, z + h) for p in (a, b, c, e)], colour)]


class Scene:
    """One person in a drawn place. step(dt, got) moves them; draw() -> a PIL image."""

    def __init__(self, scene, kind, vin, sp, size):
        self.scene, self.kind, self.vin, self.sp, self.size = scene, kind, vin, sp, size
        self.x, self.y, self.heading, self.v = 0.0, 0.0, 0.0, 0.0      # metres, degrees clockwise from +x, m/s
        self.eye = 1.65
        self.ehmi = 0
        self.t = 0.0
        self.presses, self.was = 0, False
        self.look = 0.0
        self.engine = 0.0
        self.rate = 0.0
        self.drive = self.helm = self.orders = None
        if scene == "bridge":
            self.eye, self.v, self.engine = 18.0, 3.0, 0.5
            self.helm = FailSafeHelm(Helm(vin), vin, sp)
            self.hold = None
        elif kind == "pedestrian":
            self.y, self.heading = -5.5, 35.0
        else:
            self.y, self.eye = 1.75 if kind != "cyclist" else 2.9, 1.2 if kind != "cyclist" else 1.6
            self.drive = FailSafeDriver(Keys(vin), vin, sp, speed=lambda _v: self.v)
        rng = np.random.default_rng(4)
        self.houses = [(float(rng.uniform(7, 16)), tuple(int(c) for c in rng.integers(90, 200, 3))) for _ in range(34)]
        self.ships = [(260.0, 70.0, 110.0, 18.0, 14.0, (150, 60, 50)), (520.0, -120.0, 80.0, 12.0, 9.0, (60, 90, 130))]
        w, h = size
        grain = sum(np.kron(rng.normal(0.0, a, (h // n + 1, w // n + 1)), np.ones((n, n)))[:h, :w, None]
                    for n, a in ((1, 4.0), (2, 4.0), (4, 5.0)))
        self.grain = np.clip(128 + grain, 0, 255).astype(np.uint8).repeat(3, axis=2)

    # -- motion -----------------------------------------------------------------------------------------------------
    def step(self, dt, got):
        self.t += dt
        on = self.vin.pressed
        held = on("K_b")
        self.presses += held and not self.was
        self.was = held
        if self.helm is not None:
            return self._sail(dt, got["downs"])
        if self.kind == "pedestrian":
            self.heading += 0.25 * got["look"] + 90.0 * dt * (float(on("K_RIGHT")) - float(on("K_LEFT")))
            f = float(on("K_w") or on("K_UP")) - float(on("K_s") or on("K_DOWN"))
            s = float(on("K_d")) - float(on("K_a"))
            n = math.hypot(f, s)
            self.v = (3.0 if on("K_LSHIFT") or on("K_RSHIFT") else 1.4) if n else 0.0
            a = math.radians(self.heading)
            if n:
                self.x += self.v * dt * (f * math.cos(a) - s * math.sin(a)) / n
                self.y += self.v * dt * (f * math.sin(a) + s * math.cos(a)) / n
            self.y = max(-8.5, min(8.5, self.y))
            return
        if self.kind == "av_passenger":
            self.v += max(-2.0, min(1.5, (8.3 if (self.t % 30.0) < 22.0 else 0.0) - self.v)) * dt
            for k in got["downs"]:
                self.ehmi = int(k[2:]) if k[2:].isdigit() else self.ehmi
        else:
            c = self.drive.control(None, got["downs"])
            top = 5.5 if self.kind == "cyclist" else 14.0
            pull = 3.0 * c.throttle * max(0.0, 1.0 - abs(self.v) / top) * (-0.4 if c.reverse else 1.0)
            slow = (9.0 * max(0.0, c.brake - 0.1) + 6.0 * c.hand_brake + 0.15) * dt
            self.v += pull * dt
            self.v = math.copysign(max(0.0, abs(self.v) - slow), self.v)
            self.heading += math.degrees(self.v / 2.7 * math.tan(0.6 * c.steer)) * dt
        a = math.radians(self.heading)
        self.x += self.v * dt * math.cos(a)
        self.y = max(-7.0, min(7.0, self.y + self.v * dt * math.sin(a)))

    def _sail(self, dt, downs):
        h = self.orders = self.helm.poll(downs)
        self.look = 0.0 if "look_ahead" in h.events else max(-150.0, min(150.0, self.look + h.look * dt))
        if h.telegraph is not None:
            self.engine = h.telegraph / shipinput.MAX_STEP
        self.v += (6.0 * self.engine - self.v) * dt / 60.0             # our choice: slow, as ships are
        if h.autopilot and self.hold is None:
            self.hold = self.heading
        self.hold = self.hold if h.autopilot else None
        rudder = h.rudder_deg if self.hold is None else max(-20.0, min(20.0, 2.0 * (self.hold - self.heading)
                                                                         - 20.0 * self.rate))
        self.rate += (0.03 * rudder * self.v / 3.0 - self.rate) * dt / 8.0      # deg/s, a first-order turn
        self.heading += self.rate * dt
        a = math.radians(self.heading)
        self.x, self.y = self.x + self.v * dt * math.cos(a), self.y + self.v * dt * math.sin(a)

    # -- picture ----------------------------------------------------------------------------------------------------
    def _project(self, points):
        """Pixels of a face's corners, cut off at the near plane; None behind it."""
        a = math.radians(self.heading + self.look)
        c, s, near = math.cos(a), math.sin(a), 0.3
        cam = [((p[0] - self.x) * c + (p[1] - self.y) * s, -(p[0] - self.x) * s + (p[1] - self.y) * c, p[2] - self.eye)
               for p in points]
        cut = []
        for p, q in zip(cam, cam[1:] + cam[:1]):
            if p[0] >= near:
                cut.append(p)
            if (p[0] >= near) != (q[0] >= near):
                k = (near - p[0]) / (q[0] - p[0])
                cut.append(tuple(i + k * (j - i) for i, j in zip(p, q)))
        if len(cut) < 3:
            return None
        w, h = self.size
        f = w / 2.0 / math.tan(math.radians(FOV) / 2.0)
        lim = 20.0 * w
        return [(max(-lim, min(lim, w / 2 + f * y / x)), max(-lim, min(lim, h * 0.47 - f * z / x))) for x, y, z in cut]

    def _faces(self):
        if self.scene == "bridge":
            solid = [f for x, y, w, d, h, c in self.ships for f in
                     box(x, y, w, d, h * 0.5, c) + box(
                         x + 0.75 * w, y + 0.15 * d, 0.15 * w, 0.7 * d, h, (225, 225, 220))]
            return [], solid
        x0 = 20.0 * math.floor(self.x / 20.0)                          # the street repeats every 20 m
        flat = [([(x0 - 100, a, 0.0), (x0 + 220, a, 0.0), (x0 + 220, b, 0.0), (x0 - 100, b, 0.0)], c) for a, b, c in
                ((-9.0, -3.5, (150, 145, 138)), (3.5, 9.0, (150, 145, 138)), (-3.5, 3.5, (72, 74, 78)))]
        flat += [([(x, -0.08, 0.0), (x + 3, -0.08, 0.0), (x + 3, 0.08, 0.0), (x, 0.08, 0.0)], (225, 225, 220))
                 for x in np.arange(x0 - 40, x0 + 120, 9.0)]
        flat += [([(4.0, y, 0.0), (7.0, y, 0.0), (7.0, y + 0.5, 0.0), (4.0, y + 0.5, 0.0)], (235, 235, 230))
                 for y in np.arange(-3.4, 3.4, 1.0)]
        solid = []
        for i in range(-3, 9):
            for side in (0, 1):
                solid += box(x0 + 20.0 * i, 9.0 if side else -21.0, 18.5, 12.0,
                             *self.houses[(2 * (int(x0 // 20) + i) + side) % len(self.houses)])
        for k, (lane, sign) in enumerate(((-1.75, -1), (1.75, 1))):
            at = x0 + 40.0 + sign * ((8.0 * self.t + 37.0 * k) % 160.0 - 80.0)
            if abs(at - self.x) > 5.0 or abs(lane - self.y) > 2.0:
                solid += box(at - 2.2, lane - 0.9, 4.4, 1.8, 0.8, (180, 40 + 90 * k, 40), 0.3) + \
                    box(at - 1.2, lane - 0.8, 2.3, 1.6, 0.6, (40, 48, 60), 1.1)
        return flat, solid

    def draw(self):
        from PIL import Image, ImageChops, ImageDraw
        w, h = self.size
        sea = self.scene == "bridge"
        img = Image.new("RGB", (w, h), (168, 196, 222))
        d = ImageDraw.Draw(img)
        d.rectangle([0, int(0.47 * h), w, h], fill=(52, 84, 100) if sea else (120, 128, 104))
        flat, solid = self._faces()
        near = sorted(solid, key=lambda f: -sum(math.hypot(p[0] - self.x, p[1] - self.y) for p in f[0]) / len(f[0]))
        for pts, colour in flat + near:
            at = self._project(pts)
            if at:
                d.polygon(at, fill=colour)
        if sea:
            a = math.radians(self.look)
            mid = w / 2.0 - w / 2.0 * math.tan(max(-1.4, min(1.4, a)))
            if abs(self.look) < 75.0:                                  # her own bow
                d.polygon([(mid - 0.26 * w, h), (mid - 0.05 * w, 0.66 * h), (mid, 0.62 * h), (mid + 0.05 * w, 0.66 * h),
                           (mid + 0.26 * w, h)], fill=(120, 60, 52))
        img = ImageChops.add(img, Image.fromarray(self.grain), 1.0, -128)
        d = ImageDraw.Draw(img)
        for i, line in enumerate(self.lines()):
            d.text((16, 12 + 24 * i), line, fill=(255, 255, 255), font=self._font())
        x, y = LAMP[0] * w, LAMP[1] * h
        d.rectangle([x - 200, y - 22, x + 200, y + 22], fill=(16, 20, 26))
        d.ellipse([x - 14, y - 14, x + 14, y + 14], fill=LAMP_ON if self.was else LAMP_OFF)
        d.text((x + 26, y - 11), "hold B", fill=(240, 240, 240), font=self._font())
        return img

    def _font(self):
        from PIL import ImageFont
        if not hasattr(self, "font"):
            try:
                self.font = ImageFont.load_default(20)
            except TypeError:                                          # Pillow before 10.1: the small one
                self.font = ImageFont.load_default()
        return self.font

    def lines(self):
        """The text in the picture's corner."""
        out = [f"demo: {self.scene}, {self.kind}   t {self.t:5.1f} s"]
        if self.scene == "bridge":
            o = self.orders
            step = round(self.engine * shipinput.MAX_STEP)
            out += [f"heading {self.heading % 360:5.1f}   speed {self.v * 3600 / 1852:4.1f} kn",
                    f"engine {shipinput.order_name(step)}   rudder {o.rudder_deg if o else 0:+.0f}   "
                    f"autopilot {'on' if o and o.autopilot else 'off'}"]
        else:
            out.append(f"{3.6 * abs(self.v):4.1f} km/h")
            if self.kind == "av_passenger":
                out.append(f"message outside: {self.ehmi or 'off'}   (1 - 9, 0 off)")
        return out


def run(args, end, vin, sp):
    out = Path(args.out) / "remote_demo" / f"{time.strftime('%Y%m%d-%H%M%S')}_{args.role}"
    out.mkdir(parents=True, exist_ok=True)
    events = open(out / "events.csv", "w", buffering=1)
    events.write("timestamp;frame;event;actor_id;detail\n")
    log = remotelog.HostRemote({args.role: sp}, out, lambda t, f, name, a, detail: events.write(
        f"{t:.3f};{f};{name};{a};{detail}\n"), log=lambda m: print(f"[demo] {m}", flush=True))
    size = tuple(int(v) for v in args.size.split("x"))
    scene = Scene(args.scene, args.kind, vin, sp, size)
    t0 = time.monotonic()
    t = frame = 0
    state = {"t": 0.0}
    end.report = lambda msg: log.on_message({**msg, "role": args.role}, state["t"], frame)
    end.link.post(type="info", kind=args.kind)
    end.link.post(type="state", state="running")
    end.begin()
    while t < args.seconds and not end.gone:
        frame += 1
        state["t"] = t = time.monotonic() - t0
        got = vin.take()
        scene.step(1.0 / HZ, got)
        if end.encoder.wants():
            end.encoder.offer(scene.draw(), vin.taken)
        end.watch()
        time.sleep(max(0.0, t0 + frame / HZ - time.monotonic()))
    log.close()
    events.close()
    (out / "summary.json").write_text(json.dumps({
        "sim_s": round(t, 1), "speed": round(scene.v, 3), "presses": scene.presses,
        "encode_ms": round(float(np.median(end.encoder.ms or [0.0])), 2),
        "autopilot": bool(scene.orders and scene.orders.autopilot), "engine": scene.engine,
        remotelog.REMOTE: remotelog.flags(out, roles={args.role: sp})}, indent=1))
    try:
        end.link.send(b'J{"type":"state","state":"over"}')
    except (OSError, ValueError):
        pass
    return 3                               # station.EXIT_HOST_CLOSED: the session is over


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--role", required=True)
    ap.add_argument("--scene", default="street", choices=["street", "bridge"])
    ap.add_argument("--kind", default="pedestrian")
    ap.add_argument("--size", default="1280x720")
    ap.add_argument("--seconds", type=float, default=300.0)
    ap.add_argument("--settings", default="{}")
    ap.add_argument("--out", default="logs")
    args = ap.parse_args(argv)
    if args.scene == "bridge":
        args.kind = "ship"
    sp = remotelog.settings(json.loads(args.settings))
    vin = VirtualInput(args.kind, sp["input_timeout_s"])
    return run(args, StationEnd(args.role, vin), vin, sp)


if __name__ == "__main__":
    sys.exit(main())
