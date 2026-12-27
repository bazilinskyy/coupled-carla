"""A scripted participant for the remote gateway (coupledcarla/remote.py) without a browser: it speaks the page's
messages over a real WebSocket, and Line puts a line with delay, jitter and limited bandwidth in between.

    python tests/remote_client.py --scene street --seconds 20 --delay-ms 30 --jitter-ms 10 --mbps 8

starts a demo gateway as a process of its own, takes part for that long and prints what was measured as JSON. Two
measurements of the delay from input to picture: the page's own (each picture says which input it shows), and, as a check
that does not rely on it, the time from pressing B until the lamp in a decoded picture is green (or grey again).
"""
import argparse
import asyncio
import json
import random
import socket
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from coupledcarla import remotedemo, remotestream, wsserver  # noqa: E402

GOOD = {"rtt_ms": 20, "mbps": 50, "fps": 60, "width": 1920, "height": 1080}


class Line:
    """A TCP relay on this machine: delay_ms each way, up to jitter_ms more for each piece (in order, as TCP
    delivers), and mbps towards the client, with little buffer before the narrow place. cut() drops everything."""

    def __init__(self, port, delay_ms=0.0, jitter_ms=0.0, mbps=None, seed=1):
        self.port, self.delay, self.jitter, self.rate = port, delay_ms / 1e3, jitter_ms / 1e3, mbps and mbps * 1e6 / 8
        self.rng = random.Random(seed)
        self.stalled = False
        self.writers = []

    async def start(self):
        self.server = await asyncio.start_server(self._serve, "127.0.0.1", 0)
        return self.server.sockets[0].getsockname()[1]

    async def _serve(self, reader, writer):
        s = socket.socket()
        s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 32768)
        s.setblocking(False)
        await asyncio.get_running_loop().sock_connect(s, ("127.0.0.1", self.port))
        s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        r2, w2 = await asyncio.open_connection(sock=s, limit=8192)
        self.writers += [writer, w2]
        await asyncio.gather(self._pipe(reader, w2, None), self._pipe(r2, writer, self.rate))

    async def _pipe(self, reader, writer, rate):
        q = asyncio.Queue()

        async def deliver():
            while True:
                at, data = await q.get()
                await asyncio.sleep(max(0.0, at - time.monotonic()))
                while self.stalled:
                    await asyncio.sleep(0.01)
                if data is None:
                    return writer.close()
                if writer.transport.is_closing():
                    return None
                writer.write(data)
        task = asyncio.ensure_future(deliver())
        free = last = 0.0
        try:
            while True:
                data = await reader.read(4096)
                now = time.monotonic()
                if rate:
                    free = max(now, free) + len(data) / rate
                    await asyncio.sleep(max(0.0, free - now))
                last = max(last, max(now, free) + self.delay + self.rng.uniform(0.0, self.jitter))
                q.put_nowait((last, data or None))
                if not data:
                    return await task
        except (OSError, asyncio.CancelledError):
            task.cancel()

    def cut(self):
        for w in self.writers:
            w.transport.abort()
        self.writers = []


class Person:
    """The page's part. keys: the codes held now; press() adds a key press."""

    def __init__(self, port, origin=None, decode=False):
        self.port, self.origin, self.decode = port, origin or f"http://127.0.0.1:{port}", decode
        self.ws = self.token = None
        self.seq, self.sent, self.shown_seq = 0, {}, -1
        self.keys, self.downs, self.look, self.pad = set(), [], 0, None
        self.said, self.lags, self.pictures, self.sounds = [], [], [], 0
        self.lamp_at, self.lamp_ms, self.lamp = None, [], False
        self.sending = True
        self.now = asyncio.Event()
        self.tasks = []
        self.last = None

    async def open(self, first):
        self.ws = await wsserver.connect("127.0.0.1", self.port, origin=self.origin)
        await self.say(**first)
        while True:
            text, data = await self.ws.recv()
            m = json.loads(data)
            self.said.append(m)
            if m["type"] in ("joined", "refused"):
                self.token = m.get("token", self.token)
                return m

    async def say(self, **msg):
        await self.ws.send(json.dumps(msg))

    async def start(self, code, check=GOOD):
        joined = await self.open({"type": "join", "code": code})
        self.run()
        await self.say(type="check", **check)
        await self.until("checked")
        await self.say(type="ready")
        return joined

    async def rejoin(self):
        joined = await self.open({"type": "resume", "token": self.token})
        self.run()
        return joined

    def run(self):
        self.tasks = [asyncio.ensure_future(self._read()), asyncio.ensure_future(self._input())]

    async def stop(self):
        for t in self.tasks:
            t.cancel()
        if self.ws is not None:
            await self.ws.close()

    async def until(self, kind, timeout=10.0, **want):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            for m in self.said:
                if m["type"] == kind and all(m.get(k) == v for k, v in want.items()):
                    return m
            await asyncio.sleep(0.01)
        raise AssertionError(f"no {kind} {want}; got {self.said[-5:]}")

    def press(self, *codes):
        self.keys |= set(codes)
        self.downs += codes
        self.now.set()                  # as the page: a change goes out at once

    def release(self, *codes):
        self.keys -= set(codes)
        self.now.set()

    async def _input(self):
        while not self.ws.closed:
            if self.sending:
                now = time.monotonic()
                self.sent[self.seq] = now
                downs, self.downs = self.downs, []
                look, self.look = self.look, 0
                await self.say(type="input", seq=self.seq, t=1000.0 * now, keys=sorted(self.keys), downs=downs,
                               look=look, pad=self.pad, hidden=False)
                self.seq += 1
            self.now.clear()
            try:
                await asyncio.wait_for(self.now.wait(), 1 / 30)
            except asyncio.TimeoutError:
                pass

    async def _read(self):
        try:
            while True:
                text, data = await self.ws.recv()
                if text:
                    m = json.loads(data)
                    if m["type"] == "ping":
                        await self.say(type="pong", n=m["n"])
                    else:
                        self.said.append(m)
                elif data[0] == remotestream.PICTURE:
                    await self._picture(data)
                elif data[0] == remotestream.SOUND:
                    self.sounds += 1
        except (wsserver.Closed, asyncio.CancelledError):
            pass

    async def _picture(self, data):
        n, iseq, w, h, jpeg = remotestream.open_picture(data)
        if self.decode:
            from io import BytesIO
            from PIL import Image
            image = Image.open(BytesIO(jpeg)).convert("RGB")
            r, g, b = image.getpixel((int(remotedemo.LAMP[0] * w), int(remotedemo.LAMP[1] * h)))
            self.last = image
            lamp = g > 160
            if lamp != self.lamp and self.lamp_at is not None:
                self.lamp_ms.append(1000.0 * (time.monotonic() - self.lamp_at))
                self.lamp_at = None
            self.lamp = lamp
        now, ms = time.monotonic(), None
        if iseq > self.shown_seq:
            if iseq in self.sent:
                ms = round(1000.0 * (now - self.sent[iseq]), 1)
                self.lags.append((now, ms))
            self.shown_seq = iseq
        self.pictures.append((now, len(data), w))
        await self.say(type="ack", n=n, input_ms=ms)


def numbers(person, since):
    """Medians and rates of the pictures after `since` (time.monotonic)."""
    q = remotestream.quantile
    lags = [ms for t, ms in person.lags if t >= since]
    pics = [p for p in person.pictures if p[0] >= since]
    span = max(1e-6, pics[-1][0] - pics[0][0]) if pics else 1.0
    gaps = [1000.0 * (b[0] - a[0]) for a, b in zip(pics, pics[1:])]
    return {"input_to_picture_ms": {"median": q(lags, 0.5), "p95": q(lags, 0.95), "n": len(lags)},
            "lamp_ms": {"median": q(person.lamp_ms, 0.5), "p95": q(person.lamp_ms, 0.95), "n": len(person.lamp_ms)},
            "pictures_per_s": round((len(pics) - 1) / span, 1), "longest_gap_ms": round(max(gaps, default=0.0)),
            "mbit_per_s": round(8e-6 * sum(p[1] for p in pics[1:]) / span, 2),
            "widths": sorted({p[2] for p in pics}), "kB_per_picture": round(sum(p[1] for p in pics) / 1e3 /
                                                                             max(1, len(pics)), 1)}


async def measure(a):
    cmd = [sys.executable, "-u", "-m", "coupledcarla.remote", "--demo", a.scene, "--web-port", "0", "--out", a.out,
           "--demo-seconds", str(a.seconds + 30), *(["--kind", a.kind] if a.kind else [])]
    proc = await asyncio.create_subprocess_exec(*cmd, stdout=asyncio.subprocess.PIPE,
                                                cwd=Path(__file__).resolve().parent.parent)
    port = code = None
    while code is None:
        line = (await proc.stdout.readline()).decode()
        if "page: " in line:
            port = int(line.rsplit(":", 1)[1].strip(" /\n"))
        elif "code for" in line:
            code = line.split(": ")[1].split()[0]
    drain = asyncio.ensure_future(proc.stdout.read())
    line = Line(port, a.delay_ms, a.jitter_ms, a.mbps)
    near = await line.start()
    p = Person(near, decode=True)
    await p.start(code)
    await p.until("state", state="running")
    t0 = time.monotonic()
    rng = random.Random(3)
    down = False
    while time.monotonic() - t0 < a.seconds:
        await asyncio.sleep(rng.uniform(0.7, 1.3))
        if p.lamp_at is None and p.pictures:
            down = not down
            p.lamp_at = time.monotonic()
            p.press("KeyB") if down else p.release("KeyB")
    out = {"line": {"delay_ms_each_way": a.delay_ms, "jitter_ms": a.jitter_ms, "mbps": a.mbps},
           "from_second": a.settle, **numbers(p, t0 + a.settle)}
    if a.picture and p.last is not None:
        p.last.save(a.picture)
    await p.stop()
    proc.terminate()
    await drain
    await proc.wait()
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--scene", default="street", choices=["street", "bridge"])
    ap.add_argument("--kind")
    ap.add_argument("--seconds", type=float, default=20.0)
    ap.add_argument("--settle", type=float, default=0.0, help="leave out the first seconds (the size adapts)")
    ap.add_argument("--delay-ms", type=float, default=0.0)
    ap.add_argument("--jitter-ms", type=float, default=0.0)
    ap.add_argument("--mbps", type=float)
    ap.add_argument("--out", default="logs")
    ap.add_argument("--picture", help="save the last picture here")
    print(json.dumps(asyncio.run(measure(ap.parse_args()))))


if __name__ == "__main__":
    main()
