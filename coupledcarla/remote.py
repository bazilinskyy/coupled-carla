"""Participants who take part from their own computer over the internet, in an ordinary web browser: the gateway.

    python -m coupledcarla.remote --host <host> --role pedestrian                 # in the lab, near the host
    python -m coupledcarla.remote --host <host> --role pedestrian,helm --experiment experiments/x.yaml
    python -m coupledcarla.remote --demo street | bridge [--kind driver|cyclist|...]      # try the page without CARLA
    python -m coupledcarla.remote --check logs/<experiment>                       # which trials to leave out

For each --role the gateway is the station (remotestation.py: station.py's camera, controls, displays, responses,
take-over, conning panel and radar, one process per trial), and serves the picture to one browser: a page
(data/remote.html) over HTTP and one WebSocket (wsserver.py). It prints a one-time code per role; the participant opens
the link, types the code, reads the instructions, passes the connection check and starts. Only then does the station
join, so the host waits for the person as for any station. An experiment marks the role with `station: remote`
(remotelog.py has the settings, the log and the flags; docs/remote.md the whole story).

Safety. It listens on 127.0.0.1 unless --listen says otherwise; opening it to the internet (the lab's own reverse
proxy with HTTPS, a VPN, an SSH tunnel) is the lab's decision, and this program opens nothing by itself. A code comes
from `secrets`, works once, expires, is compared in constant time, and wrong tries are limited; after it the page holds
a random token to rejoin with. The browser may send the messages of MESSAGES and nothing else, each of a limited size
and checked (remoteinput.clean_input); none reaches the host except through the station of that role, and the
experimenter's keys are not among them. No name, address or browser is logged: the addresses are used in memory, to
limit wrong codes, and forgotten.
"""
import argparse
import asyncio
import hashlib
import hmac
import json
import math
import re
import secrets
import signal
import ssl
import subprocess
import sys
import threading
import time
from pathlib import Path

from . import remotelog, responses
from .remoteinput import HELP, KEYS, KINDS, clean_input, kind_of, response_help
from .remotelink import PICTURE_HEAD, Link, LinkServer
from .remotestream import HEAD, PADDING, PICTURE, Adapt, Second
from .wsserver import Closed, Server

PAGE = Path(__file__).parent / "data" / "remote.html"
LOCAL = ("127.0.0.1", "localhost", "::1")
HOSTNAME = re.compile(r"^(\[[0-9a-fA-F:.]+\]|[A-Za-z0-9.-]+)(:\d{1,5})?$")
ALPHABET = "23456789ABCDEFGHJKLMNPQRSTUVWXYZ"     # without 0 O 1 I
CODE_LEN = 8                                      # 32 ** 8, about 10 ** 12 codes
# wrong codes: this many per address, and from everywhere together, within TRY_S (behind a proxy all have one address)
TRIES_EACH, TRIES_ALL, TRY_S = 5, 20, 60.0
MESSAGES = ("join", "resume", "speed", "got", "check", "ready", "input", "ack", "pong", "probe", "sound", "leave")
MAX_MESSAGE, MAX_PER_S = 2048, 200                # bytes; messages a second (the page sends about 80)
SPEED_S, SPEED_BLOCK, SPEED_WINDOW, SPEED_TESTS = 2.0, 16384, 512 * 1024, 5
EXIT_TRIAL_DONE, EXIT_HOST_CLOSED, EXIT_QUIT = 0, 3, 4      # station.py's


class Refused(Exception):
    def __init__(self, why, wait_s=0.0):
        super().__init__(why)
        self.wait_s = wait_s


class Door:
    """The codes and tokens: who may be which role."""

    def __init__(self, code_s=3600.0, token_s=6 * 3600.0, clock=time.monotonic):
        self.code_s, self.token_s, self.clock = code_s, token_s, clock
        self.codes, self.tokens = {}, {}                  # role -> [value, until]
        self.wrong = []                                   # (when, address)

    def new_code(self, role):
        """A new one-time code; the role's old code and token stop working."""
        code = "".join(secrets.choice(ALPHABET) for _ in range(CODE_LEN))
        self.codes[role] = (code, self.clock() + self.code_s)
        self.tokens.pop(role, None)
        return code

    @staticmethod
    def _find(table, given, now):
        """The role whose value is `given`: every one is compared, in constant time."""
        found = None
        for role, (value, until) in table.items():
            if hmac.compare_digest(value.encode(), given.encode("utf-8", "replace")) and now < until:
                found = role
        return found

    def _fail(self, now, peer, why):
        self.wrong.append((now, peer))
        raise Refused(why)

    def join(self, given, peer=""):
        """(role, token) for a code, which is used up; or Refused."""
        now = self.clock()
        self.wrong = [w for w in self.wrong if now - w[0] < TRY_S]
        mine = [w for w in self.wrong if w[1] == peer]
        for tries, limit in ((mine, TRIES_EACH), (self.wrong, TRIES_ALL)):
            if len(tries) >= limit:
                raise Refused("Too many wrong codes. Please wait a minute and try again.", TRY_S - (now - tries[0][0]))
        given = re.sub(r"[\s-]", "", str(given)).upper()
        role = self._find(self.codes, given, now) if len(given) == CODE_LEN else None
        if role is None:
            self._fail(now, peer, "This code is not valid. It may have been used already, or be too old: "
                                  "ask the researcher for a new one.")
        del self.codes[role]
        token = secrets.token_urlsafe(32)
        self.tokens[role] = (token, now + self.token_s)
        return role, token

    def resume(self, token, peer=""):
        """The role of a token (after a lost connection or a reload)."""
        now = self.clock()
        role = self._find(self.tokens, str(token), now)
        if role is None:
            raise Refused("Your place is no longer open. Ask the researcher for a new code.")
        return role

    def revoke(self, role):
        self.codes.pop(role, None)
        self.tokens.pop(role, None)


def judge(msg, need):
    """The connection check's result: (passed, [[what, measured, needed, passed]]). msg: rtt_ms, mbps, fps, width,
    height as the page measured them; need: the `remote.check` settings."""
    def num(name, high):
        v = msg.get(name)
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or v < 0:
            raise ValueError(name)
        return min(float(v), high)
    rtt, mbps, fps = num("rtt_ms", 1e5), num("mbps", 1e5), num("fps", 1000.0)
    w, h = num("width", 1e5), num("height", 1e5)
    rows = [["Round trip", f"{rtt:.0f} ms", f"at most {need['max_rtt_ms']:g} ms", rtt <= need["max_rtt_ms"]],
            ["Bandwidth", f"{mbps:.1f} Mbit/s", f"at least {need['min_mbps']:g} Mbit/s", mbps >= need["min_mbps"]],
            ["Pictures your browser can show", f"{fps:.0f} per second", f"at least {need['min_fps']:g}",
             fps >= need["min_fps"]],
            ["Screen", f"{w:.0f} x {h:.0f}", f"at least {need['min_width']:g} x {need['min_height']:g}",
             w >= need["min_width"] and h >= need["min_height"]]]
    return all(r[3] for r in rows), rows


class Browser:
    """One open WebSocket of a role: a single task sends (texts first, then sound, then the newest picture)."""

    def __init__(self, ws):
        self.ws = ws
        self.texts, self.sounds = [], []
        self.wake = asyncio.Event()
        self.pings = {}
        self.sound_on = False
        self.started = False
        self.passed = None
        self.speed = None                  # the running bandwidth test: bytes the page has confirmed
        self.tests, self.task = 0, None
        self.window = [0.0, 0]

    def say(self, **msg):
        self.texts.append(json.dumps(msg, separators=(",", ":")))
        self.wake.set()

    def too_many(self, now):
        if now - self.window[0] >= 1.0:
            self.window = [now, 0]
        self.window[1] += 1
        return self.window[1] > MAX_PER_S


class Role:
    """One role: its station process, its browser (or none), the stream between them."""

    def __init__(self, gateway, role, kind, settings):
        self.gw, self.role, self.kind, self.settings = gateway, role, kind, settings
        self.response = gateway.args.responses.get(role)       # the button's and the slider's texts, for the page
        self.browser = None
        self.link = None
        self.pending = None                # the newest picture that has not been sent
        self.number = 0
        self.adapt, self.second, self.t_second = Adapt(), Second(), time.monotonic()
        self.state = "waiting"
        self.beep = False
        self.size = (0, 0)
        self.started = asyncio.Event()     # the person pressed Start: the station may join
        self.present = asyncio.Event()     # a browser that has started is connected
        self.left = False
        self.process = None

    # -- the station process ------------------------------------------------------------------------------------------
    def station_up(self, conn):
        """A station process said hello (in the link's thread)."""
        loop = self.gw.loop

        def on_message(kind, body):
            try:
                loop.call_soon_threadsafe(self._from_station, link, kind, body)
            except RuntimeError:           # the gateway is closing
                pass
        link = Link(conn, on_message)
        loop.call_soon_threadsafe(self._attach, link)

    def _attach(self, link):
        self.link = link
        link.post(type="level", n=self.adapt.level)
        self._tell_connection("not connected")

    def _tell_connection(self, why=""):
        if self.link is not None:
            self.link.post(type="connection", up=self.present.is_set(), why=why)

    def _from_station(self, link, kind, body):
        if link is not self.link:
            return
        if kind is None:
            self.link, self.pending = None, None
            self._beep(False)
        elif kind == "P":
            iseq, w, h = PICTURE_HEAD.unpack_from(body)
            self.adapt.offer(self.pending is not None)
            self.second.skipped += self.pending is not None
            self.pending, self.size = (iseq, w, h, body[PICTURE_HEAD.size:]), (w, h)
            self._wake()
        elif kind == "S":
            b = self.browser
            if b is not None and b.sound_on and b.started and self.adapt.level > 0:
                b.sounds = [*b.sounds[-5:], body]      # late sound is dropped, about 0.3 s
                b.wake.set()
        elif body.get("type") == "state":
            self._state(body.get("state"))
        elif body.get("type") == "beep":
            self._beep(bool(body.get("on")))
        elif body.get("type") == "info" and body.get("kind") in KEYS:
            if not (self.kind == "cyclist" and body["kind"] == "driver"):       # for the host a cyclist is a driver
                self.kind = body["kind"]
            self.response = body.get("response") or self.response
            if self.browser is not None:
                self.browser.say(type="info", **self.info())

    def _wake(self):
        if self.browser is not None:
            self.browser.wake.set()

    def _state(self, state):
        self.state = state
        if self.browser is not None:
            self.browser.say(type="state", state=state)

    def _beep(self, on):
        self.beep = on
        if self.browser is not None:
            self.browser.say(type="beep", on=on)

    async def supervise(self):
        """station.py's supervisor: a new process for every trial, until the host closes the session."""
        while True:
            await self.started.wait()
            await self.present.wait()
            self._state("waiting")
            # out of reach of Ctrl-C here: a station that dies in a trial leaves its car with the last pedal; without
            # its gateway it brings the car to a stop, waits for the trial's end and goes by itself
            apart = {"creationflags": subprocess.CREATE_NEW_PROCESS_GROUP} if sys.platform == "win32" else \
                {"start_new_session": True}
            self.process = await asyncio.create_subprocess_exec(
                sys.executable, "-m", self.gw.station_module, *self.gw.station_args(self),
                env=self.gw.environment(), stdin=asyncio.subprocess.DEVNULL, **apart)
            code = await self.process.wait()
            self.process = None
            if code in (EXIT_HOST_CLOSED, EXIT_QUIT):
                self._state("over")
                self.gw.door.revoke(self.role)
                self.gw.say(f"{self.role}: the session is over")
                return
            if code != EXIT_TRIAL_DONE:
                self.gw.say(f"{self.role}: station process ended with code {code}; joining again")
            self._state("between")
            await asyncio.sleep(1.0)

    # -- the browser --------------------------------------------------------------------------------------------------
    def info(self):
        text = self.gw.instructions or self.settings.get("instructions")
        return {"role": self.role, "kind": self.kind, "keys": sorted(KEYS[self.kind]),
                "help": [*HELP[self.kind], *response_help(self.response)],
                "instructions": text or "", "required": bool(self.settings["check"]["required"])}

    async def serve(self, ws, token, resumed):
        b = Browser(ws)
        if self.browser is not None:       # the same person in a new window, or before the old line was seen to be dead
            old, self.browser = self.browser, None
            await old.ws.close(4001, "opened elsewhere")
        self.browser = b
        self.adapt.forget()
        self.left = False
        go_on = resumed and self.started.is_set()
        b.say(type="joined", token=token, resumed=go_on, **self.info())
        b.say(type="state", state=self.state)
        if self.beep:
            b.say(type="beep", on=True)
        self.gw.say(f"{self.role}: {'connected again' if go_on else 'the participant is on the page'}")
        if go_on:
            self._start(b)
        sender = asyncio.ensure_future(self._send(b))
        try:
            await self._receive(b)
        except Closed:
            pass
        finally:
            sender.cancel()
            if self.browser is b:
                self.browser = None
                self.pending = None
                self.adapt.forget()
                if b.started:
                    self.present.clear()
                    self._tell_connection("the participant left" if self.left else "connection closed")
                    self.gw.say(f"{self.role}: " + ("left" if self.left else "connection lost"))

    def _start(self, b):
        b.started = True
        self.present.set()
        self.started.set()
        self._tell_connection()

    async def _send(self, b):
        try:
            while True:
                await b.wake.wait()
                b.wake.clear()
                while b.texts:
                    await b.ws.send(b.texts.pop(0))
                while b.sounds:
                    await b.ws.send(b.sounds.pop(0))
                if b.started and self.pending is not None and self.adapt.may_send():
                    (iseq, w, h, data), self.pending = self.pending, None
                    self.number = (self.number + 1) & 0x7FFFFFFF
                    message = HEAD.pack(PICTURE, self.number, iseq, w, h) + data
                    self.adapt.on_send(time.monotonic(), self.number, len(message))
                    await b.ws.send(message)
        except Closed:
            pass

    async def _receive(self, b):
        while True:
            is_text, data = await b.ws.recv()
            now = time.monotonic()
            try:
                if not is_text:
                    raise ValueError("binary")
                if b.too_many(now):
                    raise ValueError("too many messages")
                msg = json.loads(data)
                if not isinstance(msg, dict) or msg.get("type") not in MESSAGES:
                    raise ValueError("unknown message")
                self._message(b, msg, now)
            except (ValueError, OverflowError, RecursionError) as e:
                self.gw.say(f"{self.role}: closed the connection: a message that is not allowed ({str(e)[:40]})")
                await b.ws.close(1008, "message not allowed")
                raise Closed(1008) from None

    @staticmethod
    def _count(msg, name, high=1 << 31):
        v = msg.get(name)
        if isinstance(v, bool) or not isinstance(v, int) or not 0 <= v < high:
            raise ValueError(name)
        return v

    def _message(self, b, msg, now):
        what = msg["type"]
        if what == "input":
            clean = clean_input(msg, self.kind)
            if b.started and self.link is not None:
                self.link.post(type="input", msg=clean, at=now)
        elif what == "ack":
            got = self.adapt.on_ack(now, self._count(msg, "n"))
            ms = msg.get("input_ms")
            if ms is not None and (isinstance(ms, bool) or not isinstance(ms, (int, float)) or not 0 <= ms < 1e6):
                raise ValueError("input_ms")
            if got is not None:
                self.second.shown += 1
                self.second.bytes += got[1]
                if ms is not None:
                    self.second.inputs.append(float(ms))
            b.wake.set()
        elif what == "pong":
            sent = b.pings.pop(self._count(msg, "n"), None)
            if sent is not None:
                self.adapt.rtt(now, now - sent)
                self.second.rtts.append(1000.0 * (now - sent))
        elif what == "probe":
            b.say(type="probe", n=self._count(msg, "n"))
        elif what == "speed":
            if b.speed is None and not b.started and b.tests < SPEED_TESTS:
                b.tests += 1
                b.speed = 0
                b.task = asyncio.ensure_future(self._speed(b))
        elif what == "got":
            if b.speed is not None:
                b.speed = max(b.speed, self._count(msg, "bytes"))
        elif what == "check":
            ok, rows = judge(msg, self.settings["check"])
            b.passed = ok
            b.say(type="checked", ok=ok, rows=rows, may_start=ok or not self.settings["check"]["required"])
            self.gw.say(f"{self.role}: connection check {'passed' if ok else 'failed'} ("
                        + ", ".join(f"{r[0].lower()} {r[1]}" for r in rows) + ")")
        elif what == "ready":
            if b.passed is None or (not b.passed and self.settings["check"]["required"]):
                raise ValueError("ready before the check")
            if not b.started:
                self.gw.say(f"{self.role}: started")
                self._start(b)
        elif what == "sound":
            b.sound_on = msg.get("on") is True
        elif what == "leave":
            self.left = True
            self.gw.door.revoke(self.role)
            raise Closed(1000)
        # join and resume again: nothing (a page sends them once, first)

    async def _speed(self, b):
        """The bandwidth test: PADDING for SPEED_S, at most SPEED_WINDOW ahead of what the page has confirmed."""
        sent, t0 = 0, time.monotonic()
        block = bytes([PADDING]) + secrets.token_bytes(SPEED_BLOCK - 1)       # random: no line compresses it
        while time.monotonic() - t0 < SPEED_S and not b.ws.closed:
            if sent - b.speed < SPEED_WINDOW and not b.sounds:
                b.sounds.append(block)
                sent += len(block)
                b.wake.set()
            await asyncio.sleep(0)
            if sent - b.speed >= SPEED_WINDOW or b.sounds:
                await asyncio.sleep(0.001)
        b.speed = None
        b.say(type="speed_done", bytes=sent)

    async def every_second(self):
        """Pings, the level, and each second's numbers to the station (which passes them to the host's log)."""
        n = 0
        while True:
            await asyncio.sleep(0.25)
            now, b = time.monotonic(), self.browser
            if b is not None and b.started:
                n = (n + 1) & 0xFFFFFF
                b.pings = {k: t for k, t in b.pings.items() if now - t < 20.0}
                b.pings[n] = now
                b.say(type="ping", n=n)
                old = self.adapt.level
                if self.adapt.step(now) != old and self.link is not None:
                    self.link.post(type="level", n=self.adapt.level)
            if now - self.t_second >= 1.0:
                row = self.second.row(now - self.t_second, self.adapt)
                row["width"], row["height"] = self.size
                self.second, self.t_second = Second(), now
                self.last_row = row
                if self.link is not None:
                    self.link.post(type="second", row=row)


class Gateway:
    def __init__(self, args, roles, settings_of, log=None):
        self.args, self.say = args, log or (lambda m: print(f"[remote] {m}", flush=True))
        self.door = Door(60.0 * args.code_minutes)
        self.instructions = args.instructions
        self.public = (args.public_url or "").split("//")[-1].split("/")[0].lower() or None
        self.local = args.listen in LOCAL
        self.station_module = "coupledcarla.remotedemo" if args.demo else "coupledcarla.remotestation"
        self.tls = None
        if args.cert:
            self.tls = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
            self.tls.minimum_version = ssl.TLSVersion.TLSv1_2
            self.tls.load_cert_chain(args.cert, args.key)
        self.server = Server(self._page, self._socket, self._allowed, max_message=MAX_MESSAGE, log=self.say)
        self.loop = asyncio.get_running_loop()
        self.roles = {r: Role(self, r, kind_of(r, kind), settings_of(r)) for r, kind in roles.items()}
        self.links = LinkServer(self._station)
        self.tasks = []

    def environment(self):
        import os
        return {**os.environ, **self.links.env()}

    def station_args(self, role):
        a = self.args
        out = ["--role", role.role, "--size", a.size, "--out", a.out]
        if a.demo:
            return [*out, "--scene", a.demo, "--kind", role.kind, "--seconds", str(a.demo_seconds),
                    "--settings", json.dumps(role.settings)]
        out += ["--host", a.host, "--control-port", str(a.control_port), "--camera-hz", str(a.camera_hz)]
        for name in ("port", "control_host", "fov", "response"):
            if getattr(a, name) is not None:
                out += [f"--{name.replace('_', '-')}", str(getattr(a, name))]
        return out

    def _station(self, name, conn):
        if name in self.roles:
            self.roles[name].station_up(conn)
        else:
            conn.close()

    # -- HTTP -----------------------------------------------------------------------------------------------------
    def _allowed(self, req):
        """Every request: a local gateway answers only requests addressed to this machine or to --public-url (no DNS
        rebinding); a WebSocket must come from the gateway's own page."""
        host = req.headers.get("host", "").lower()
        if not HOSTNAME.match(host):
            return False
        if self.local and host != self.public and re.sub(r":\d+$", "", host).strip("[]") not in LOCAL:
            return False
        if req.path != self.server.ws_path:
            return True
        origin = req.headers.get("origin", "").lower().split("//")[-1]
        return bool(origin) and origin in (host, self.public)

    def _page(self, req):
        if req.path not in ("/", "/index.html"):
            return (404,)
        nonce = secrets.token_urlsafe(16)
        host = self.public or req.headers["host"]
        body = PAGE.read_text(encoding="utf-8").replace("__NONCE__", nonce)
        csp = (f"default-src 'none'; script-src 'nonce-{nonce}'; style-src 'nonce-{nonce}'; img-src blob:; "
               f"connect-src 'self' ws://{host} wss://{host}; base-uri 'none'; form-action 'none'; "
               f"frame-ancestors 'none'")
        return 200, "text/html", body.encode(), [
            ("Content-Security-Policy", csp), ("Referrer-Policy", "no-referrer"), ("X-Frame-Options", "DENY")]

    async def _socket(self, ws, req):
        # the address only limits wrong codes; hashed with this run's key, so that not even the memory holds it
        peer = hashlib.blake2b(req.peer.encode(), key=self.links.key, digest_size=8).digest()
        try:
            is_text, data = await asyncio.wait_for(ws.recv(), 10.0)
            msg = json.loads(data) if is_text else None
            if not isinstance(msg, dict) or msg.get("type") not in ("join", "resume"):
                raise ValueError
        except (ValueError, RecursionError, asyncio.TimeoutError):
            return await ws.close(1008, "message not allowed")
        try:
            if msg["type"] == "join":
                role, token = self.door.join(msg.get("code"), peer)
            else:
                token = str(msg.get("token"))
                role = self.door.resume(token, peer)
        except Refused as e:
            if msg["type"] == "join":
                self.say("a wrong or used code was refused")
                await asyncio.sleep(0.5)
            await ws.send(json.dumps({"type": "refused", "why": str(e), "wait_s": round(e.wait_s)}))
            return await ws.close(1000)
        await self.roles[role].serve(ws, token, msg["type"] == "resume")

    # -- life -----------------------------------------------------------------------------------------------------
    def new_code(self, role):
        r = self.roles[role]
        code = self.door.new_code(role)
        if r.browser is not None:
            asyncio.ensure_future(r.browser.ws.close(4002, "a new code was made"))
        shown = f"{code[:4]}-{code[4:]}"
        self.say(f"code for {role} ({r.kind}): {shown}   (works once, for {self.args.code_minutes:g} min)")
        return shown

    @property
    def url(self):
        if self.args.public_url:
            return self.args.public_url
        host = "127.0.0.1" if self.args.listen in ("0.0.0.0", "localhost") else self.args.listen
        host = f"[{host}]" if ":" in host else host
        return f"{'https' if self.tls else 'http'}://{host}:{self.server.port}/"

    async def start(self):
        await self.server.start(self.args.listen, self.args.web_port, self.tls)
        self.say(f"page: {self.url}")
        if not self.local:
            self.say(f"listening on {self.args.listen}: other computers can reach the page"
                     + ("" if self.tls or self.args.public_url else
                        "; without HTTPS (--cert, --key) codes and pictures can be read on the way"))
        self.codes = {role: self.new_code(role) for role in self.roles}
        for r in self.roles.values():
            self.tasks += [asyncio.ensure_future(r.supervise()), asyncio.ensure_future(r.every_second())]

    async def finished(self):
        """Every role's session is over."""
        await asyncio.gather(*self.tasks[::2])

    async def stop(self):
        for t in self.tasks:
            t.cancel()
        await self.server.stop()
        for r in self.roles.values():
            r._state("over")
        await asyncio.sleep(0.2)
        for r in self.roles.values():
            if r.browser is not None:
                await r.browser.ws.close(1001, "the gateway stopped")
            if r.link is not None:
                r.link.close()             # the station process sees it (see supervise)
        self.links.close()


def commands(gateway, stream=None):
    """The experimenter's keyboard: `code ROLE` (or only `code` with one role) makes a new code."""
    for line in stream or sys.stdin:
        words = line.split()
        if words and words[0] == "code":
            role = words[1] if len(words) > 1 else next(iter(gateway.roles)) if len(gateway.roles) == 1 else None
            if role in gateway.roles:
                gateway.loop.call_soon_threadsafe(gateway.new_code, role)
                continue
        gateway.say(f"type: code <{' | '.join(gateway.roles)}>")


def experiment_roles(path):
    """({role: kind}, {role: settings}, {role: response spec}, the remote roles) of an experiment's first trial."""
    from . import config
    cfg = config.load(path)
    tc = config.trial_config(cfg, (cfg.get("trials") or [{}])[0])
    kinds = {}
    for p in tc["participants"]:
        kind = p.get("kind", "driver")
        bike = kind == "driver" and re.search(r"crossbike|omafiets|century", str(p.get("vehicle")))
        kinds[p["role"]] = "cyclist" if bike else kind
    every = {p["role"]: remotelog.settings(tc.get("remote"), p.get("remote")) for p in tc["participants"]}
    answers = {p["role"]: responses.spec(p.get("response")) for p in tc["participants"]}
    return kinds, every, answers, [p["role"] for p in tc["participants"] if p.get("station") == remotelog.REMOTE]


def parse(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--host", default="127.0.0.1", help="the CARLA server (as for a station)")
    ap.add_argument("--port", type=int, help="the CARLA server's port (default 2000)")
    ap.add_argument("--control-host", help="the host process, if not on the CARLA server's machine")
    ap.add_argument("--control-port", type=int, default=2100)
    ap.add_argument("--role", help="the remote role(s), comma-separated (default: the experiment's remote ones)")
    ap.add_argument("--kind", choices=KINDS, help="the role's kind, for the page (default: the experiment's, else "
                                                  "from the role's name)")
    ap.add_argument("--experiment", help="the experiment file: kinds, check and instructions for the page")
    ap.add_argument("--instructions", help="a text file shown before the start instead of the experiment's text")
    ap.add_argument("--listen", default="127.0.0.1", help="the address to serve on (default: this machine only)")
    ap.add_argument("--web-port", type=int, default=8795)
    ap.add_argument("--public-url", help="the page's address behind a reverse proxy, e.g. https://study.example.org/")
    ap.add_argument("--cert", help="serve HTTPS with this certificate (PEM, with its chain)")
    ap.add_argument("--key", help="the certificate's private key (PEM)")
    ap.add_argument("--code-minutes", type=float, default=60.0, help="how long a one-time code works")
    ap.add_argument("--size", default="1280x720", help="the camera's picture; what is sent is this or smaller")
    ap.add_argument("--fov", type=float)
    ap.add_argument("--camera-hz", type=float, default=25.0, help="camera images per second")
    ap.add_argument("--response", help="button,slider[,hidden], as for a station")
    ap.add_argument("--out", default="logs")
    ap.add_argument("--demo", choices=["street", "bridge"], help="a drawn scene instead of CARLA and a host")
    ap.add_argument("--demo-seconds", type=float, default=300.0, help="the length of a demo trial")
    ap.add_argument("--check", metavar="DIR", help="print which trials below DIR to leave out, and end")
    args = ap.parse_args(argv)
    if bool(args.cert) != bool(args.key):
        ap.error("--cert and --key go together")
    if args.public_url and not re.match(r"^https?://[A-Za-z0-9.\-\[\]:]+/?$", args.public_url):
        ap.error("--public-url is https://name/ (the page needs a host name of its own, no path)")
    if args.public_url and not args.public_url.endswith("/"):
        args.public_url += "/"
    if not re.match(r"^\d{2,5}x\d{2,5}$", args.size):
        ap.error("--size is WIDTHxHEIGHT")
    if args.instructions:
        args.instructions = Path(args.instructions).read_text(encoding="utf-8")[:4000]
    if not args.check:
        kinds, settings, answers, remote = experiment_roles(args.experiment) if args.experiment else ({}, {}, {}, [])
        names = [r.strip() for r in (args.role or "").split(",") if r.strip()] or remote or \
            ([args.kind or ("helm" if args.demo == "bridge" else "pedestrian")] if args.demo else [])
        if not names:
            ap.error("give --role, or an --experiment with a participant that has station: remote")
        for r in names:
            if args.experiment and r not in kinds:
                ap.error(f"{r} is no participant of {args.experiment}")
        args.roles = {r: args.kind or kinds.get(r) for r in names}
        args.responses = {r: {"button": "turns the lamp at the bottom green"} if args.demo else
                          responses.merge_cli(answers.get(r), args.response) for r in names}
        args.settings_of = lambda r: settings.get(r) or remotelog.settings()
    return args


async def serve(args):
    gw = Gateway(args, args.roles, args.settings_of)
    await gw.start()
    if sys.stdin is not None and sys.stdin.isatty():
        gw.say("type `code` for a new code")
        threading.Thread(target=commands, args=(gw,), daemon=True).start()
    stop = asyncio.Event()
    for s in (signal.SIGINT, signal.SIGTERM):
        try:
            gw.loop.add_signal_handler(s, stop.set)
        except (NotImplementedError, RuntimeError):        # Windows: Ctrl-C raises KeyboardInterrupt
            pass
    over = asyncio.ensure_future(gw.finished())
    await asyncio.wait([over, asyncio.ensure_future(stop.wait())], return_when=asyncio.FIRST_COMPLETED)
    if not stop.is_set():
        await asyncio.sleep(2.0)           # the pages show that it is over
    await gw.stop()


def main(argv=None):
    args = parse(argv)
    if args.check:
        raise SystemExit(1 if remotelog.report(args.check) else 0)
    try:
        asyncio.run(serve(args))
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
