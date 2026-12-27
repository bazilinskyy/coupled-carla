"""The link between the remote gateway (remote.py, one process for the whole session) and a role's station process
(remotestation.py, or remotedemo.py; a new one for every trial, as stations have): multiprocessing.connection on this
machine only (a Unix socket or a named pipe) with a random key, which the station gets in its environment.

Messages are bytes: "J" and a JSON object, "P" and a picture (remotestream.py: !IHH input, width, height, then the
JPEG), "S" and a SOUND message. Gateway -> station: input {msg, at}, connection {up, why}, level {n}, second {row}.
Station -> gateway: hello {role}, state {state}, info {kind, ...}, beep {on}.
"""
import json
import math
import os
import queue
import socket
import struct
import sys
import threading
import time
from multiprocessing.connection import Client, Listener

from .remotelog import REMOTE
from .remotestream import LEVELS, NO_INPUT, Encoder, sound

ENV = "COUPLED_CARLA_REMOTE_LINK"
PICTURE_HEAD = struct.Struct("!IHH")


class Link:
    """One end. on_message(kind, payload) runs in the reader's thread: ("J", dict), ("P", bytes), ("S", bytes), and
    (None, None) once the other end is gone. post() never waits (a full queue drops the oldest message)."""

    def __init__(self, conn, on_message):
        self.conn, self.on_message = conn, on_message
        self.lock = threading.Lock()
        self.out = queue.Queue(maxsize=200)
        self.closed = False
        threading.Thread(target=self._read, name="link-read", daemon=True).start()
        threading.Thread(target=self._write, name="link-write", daemon=True).start()

    def _read(self):
        try:
            while True:
                data = self.conn.recv_bytes()
                kind, body = data[:1].decode("latin-1"), data[1:]
                self.on_message(kind, json.loads(body) if kind == "J" else body)
        except (OSError, EOFError, ValueError):
            pass
        self.closed = True
        self.on_message(None, None)

    def _write(self):
        while not self.closed:
            data = self.out.get()
            if data is None:
                return
            try:
                self.send(data)
            except (OSError, ValueError):
                return

    def send(self, data):
        with self.lock:
            self.conn.send_bytes(data)

    def post(self, **msg):
        data = b"J" + json.dumps(msg, separators=(",", ":")).encode()
        while True:
            try:
                return self.out.put_nowait(data)
            except queue.Full:
                try:
                    self.out.get_nowait()
                except queue.Empty:
                    pass

    def close(self):
        """Hangs up: the other end reads an end of file at once (closing alone does not, while a thread reads here)."""
        self.closed = True
        try:
            self.out.put_nowait(None)
        except queue.Full:
            pass
        try:
            if sys.platform != "win32":
                with socket.socket(fileno=os.dup(self.conn.fileno())) as s:
                    s.shutdown(socket.SHUT_RDWR)
            self.conn.close()
        except OSError:
            pass


class LinkServer:
    """The gateway's end: on_station(role, conn) in a thread for every station process that says hello."""

    def __init__(self, on_station):
        self.key = os.urandom(32)
        self.listener = Listener(None, authkey=self.key)
        self.on_station = on_station
        threading.Thread(target=self._accept, name="link-accept", daemon=True).start()

    def env(self):
        return {ENV: json.dumps({"address": self.listener.address, "key": self.key.hex()})}

    def _accept(self):
        from multiprocessing import AuthenticationError
        while True:
            try:
                conn = self.listener.accept()
                hello = json.loads(conn.recv_bytes(4096)[1:])
                self.on_station(str(hello["role"]), conn)
            except (AuthenticationError, EOFError, ValueError, KeyError):
                continue
            except OSError:
                return

    def close(self):
        self.listener.close()


class StationEnd:
    """The station process's end: feeds the VirtualInput, encodes and sends pictures, and tells the host (report(msg))
    when the person's input stops and comes back, with one quality row per second."""

    def __init__(self, role, vin, report=None, env=None):
        at = json.loads(env or os.environ[ENV])
        self.vin, self.report = vin, report or (lambda msg: None)
        conn = Client(at["address"], authkey=bytes.fromhex(at["key"]))
        conn.send_bytes(b"J" + json.dumps({"role": role}).encode())
        self.encoder = Encoder(self._picture)
        self.lost = False
        self.lost_s, self.t_watch = 0.0, None
        self.watching = False
        self.why = "no input yet"
        self.gone = False
        self.on_gone = lambda: None         # called in the link's thread once the gateway is gone
        self.rows = queue.Queue()
        self.link = Link(conn, self._message)

    def _message(self, kind, msg):
        if kind is None:                   # the gateway is gone: nobody is at the controls
            self.gone, self.why = True, "the gateway stopped"
            self.vin.connection(False)
            self.on_gone()
            return
        what = msg.get("type") if kind == "J" else None
        if what == "input":
            self.vin.feed(msg["msg"], msg["at"])
        elif what == "connection":
            self.why = msg.get("why") or ""
            self.vin.connection(msg["up"])
        elif what == "level":
            self.encoder.level = LEVELS[max(0, min(len(LEVELS) - 1, int(msg["n"])))]
        elif what == "second":
            self.rows.put(msg["row"])

    def _picture(self, iseq, width, height, data):
        self.link.send(b"P" + PICTURE_HEAD.pack(NO_INPUT if iseq < 0 else iseq, width, height) + data)

    def sound(self, block, rate):
        try:
            if not self.gone:
                self.link.send(b"S" + sound(block, rate))
        except (OSError, ValueError):
            pass

    def begin(self):
        """The trial runs: report from here on."""
        self.watching, self.lost, self.lost_s, self.t_watch = True, False, 0.0, time.monotonic()
        self.t_begin = self.t_watch
        while not self.rows.empty():
            self.rows.get_nowait()
        self.report({"type": REMOTE, "event": "joined"})

    def watch(self):
        """Once per tick."""
        if not self.watching:
            return
        now, stale = time.monotonic(), self.vin.stale
        if stale and self.vin.connected and self.vin.age() == math.inf and now - self.t_begin < self.vin.timeout_s:
            stale = False                  # the first input is still on its way to a process that has just started
        if self.lost:
            self.lost_s += now - self.t_watch
        self.t_watch = now
        if stale != self.lost:
            self.lost = stale
            why = "" if not stale else self.why if not self.vin.connected else \
                f"no input for {self.vin.age():.1f} s" if math.isfinite(self.vin.age()) else "no input"
            self.report({"type": REMOTE, "event": "lost" if stale else "back", "why": why})
        while not self.rows.empty():
            row, age = self.rows.get_nowait(), self.vin.age()
            row.update(lost_s=self.lost_s, hidden=int(self.vin.hidden),
                       input_age_ms=1000.0 * age if math.isfinite(age) else None)
            self.lost_s = 0.0
            self.report({"type": REMOTE, "event": "quality", "row": row})
