"""Remote participants (coupledcarla/remote*.py, wsserver.py): the WebSocket server against RFC 6455, the codes, what a
browser may send, the age of its input, the fail-safe controls, the controller of the picture's size on a simulated
line, the log and the flags, the checks of the settings, and the whole chain with the drawn demo over real sockets."""
import asyncio
import json
import math
import os
import shutil
import ssl
import struct
import subprocess
import sys
import time
from pathlib import Path
from types import SimpleNamespace as NS

import pytest
import yaml

from coupledcarla import config, remote, remotelog, remotestream, studytools, takeover, validate, wsserver
from coupledcarla.remoteinput import CODES, KEYS, FailSafeDriver, FailSafeHelm, Pad, VirtualInput, clean_input, kind_of
from coupledcarla.remotestream import LEVELS, Adapt
from coupledcarla.shipinput import HelmKeys

pytest.importorskip("PIL")
from remote_client import GOOD, Line, Person  # noqa: E402

ROOT = Path(__file__).resolve().parent.parent


# -- WebSocket server ----------------------------------------------------------------------------------------

def test_the_handshake_answer_is_the_rfcs_example():
    assert wsserver.accept_key("dGhlIHNhbXBsZSBub25jZQ==") == "s3pPLMBiTxaQ9kYGzzhZRbK+xOo="


def test_pings_that_are_never_read_do_not_fill_the_memory():
    class Stuck:                                   # a writer whose other end reads nothing
        def __init__(self):
            self.data, self.transport = b"", self

        def write(self, data):
            self.data += data

        def get_write_buffer_size(self):
            return len(self.data)

        def is_closing(self):
            return False

    async def go():
        r, w = asyncio.StreamReader(), Stuck()
        r.feed_data(wsserver.frame(wsserver.PING, b"x" * 125, mask=b"\x01\x80\xff\x07") * 2000
                    + wsserver.frame(wsserver.TEXT, b"end", mask=b"\x01\x80\xff\x07"))
        assert await wsserver.WebSocket(r, w).recv() == (True, "end")
        return len(w.data)
    assert 0 < asyncio.run(go()) < 2 * wsserver.MAX_HEADER


@pytest.mark.parametrize("n", [0, 1, 125, 126, 65535, 65536])
def test_frames_of_every_length_come_back(n):
    async def go():
        data = bytes(i % 251 for i in range(n))
        r = asyncio.StreamReader()
        r.feed_data(wsserver.frame(wsserver.BINARY, data, mask=b"\x01\x80\xff\x07"))
        return await wsserver.read_frame(r, 1 << 20) == (True, wsserver.BINARY, data)
    assert asyncio.run(go())


def served(client, max_message=100, allow=lambda req: True):
    """Runs client(port, got) against a server that echoes; returns its result."""
    async def go():
        async def echo(ws, req):
            while True:
                _, data = await ws.recv()
                await ws.send(data)
        s = wsserver.Server(lambda req: (200, "text/html", b"page", []), echo, allow, max_message=max_message)
        port = await s.start("127.0.0.1", 0)
        try:
            return await asyncio.wait_for(client(port), 10)
        finally:
            await s.stop()
    return asyncio.run(go())


def test_echo_fragments_and_pings():
    async def client(port):
        ws = await wsserver.connect("127.0.0.1", port)
        await ws.send("hällo")
        first = await ws.recv()
        m = b"\0\1\2\3"
        # a text in three pieces with a ping between them
        ws.writer.write(wsserver.frame(wsserver.TEXT, b"ab", fin=False, mask=m) + wsserver.frame(9, b"hi", mask=m)
                        + wsserver.frame(0, b"cd", fin=False, mask=m) + wsserver.frame(0, b"ef", mask=m))
        pong = await wsserver.read_frame(ws.reader, 100, masked=False)
        return first, pong, await ws.recv()
    assert served(client) == ((True, "hällo"), (True, wsserver.PONG, b"hi"), (True, "abcdef"))


M = b"\1\2\3\4"
BAD = {
    "unmasked": (wsserver.frame(1, b"x"), 1002),
    "reserved bit": (bytes([0xC1, 0x80]) + M, 1002),
    "unknown opcode": (wsserver.frame(3, b"x", mask=M), 1002),
    "long ping": (wsserver.frame(9, b"x" * 126, mask=M), 1002),
    "ping in pieces": (wsserver.frame(9, b"x", fin=False, mask=M), 1002),
    "continuation without start": (wsserver.frame(0, b"x", mask=M), 1002),
    "start inside a message": (wsserver.frame(1, b"x", fin=False, mask=M) + wsserver.frame(1, b"y", mask=M), 1002),
    "too long": (wsserver.frame(2, b"x" * 101, mask=M), 1009),
    "too long, claimed only": (struct.pack("!BBQ", 0x82, 0xFF, 1 << 60), 1009),
    "too long in pieces": (wsserver.frame(2, b"x" * 60, fin=False, mask=M) + wsserver.frame(0, b"x" * 60, mask=M),
                           1009),
    "endless empty pieces": (wsserver.frame(1, b"x", fin=False, mask=M) + wsserver.frame(0, b"", fin=False, mask=M) * 80,
                             1008),
    "not UTF-8": (wsserver.frame(1, b"\xff\xfe", mask=M), 1007),
}


@pytest.mark.parametrize("name", BAD)
def test_a_broken_client_is_closed_with_the_right_code(name):
    data, code = BAD[name]

    async def client(port):
        ws = await wsserver.connect("127.0.0.1", port)
        ws.writer.write(data)
        with pytest.raises(wsserver.Closed) as e:
            await ws.recv()
        return e.value.code
    assert served(client) == code


async def raw(port, data):
    r, w = await asyncio.open_connection("127.0.0.1", port)
    w.write(data)
    got = await r.read(65536)
    w.close()
    return got.split(b"\r\n")[0].decode()


@pytest.mark.parametrize("data, status", [
    (b"GET / HTTP/1.1\r\nHost: a\r\n\r\n", 200),
    (b"POST / HTTP/1.1\r\nHost: a\r\n\r\n", 405),
    (b"nonsense\r\n\r\n", 400),
    (b"GET / HTTP/1.1\r\nHost: a\r\nHost: b\r\n\r\n", 400),
    (b"GET /ws HTTP/1.1\r\nHost: a\r\n\r\n", 426),
    (b"GET /ws HTTP/1.1\r\nHost: a\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Version: 13\r\n"
     b"Sec-WebSocket-Key: c2hvcnQ=\r\n\r\n", 400),
    (b"GET / HTTP/1.1\r\nHost: a\r\nX: " + b"y" * 9000 + b"\r\n\r\n", 431)])
def test_http_answers(data, status):
    async def client(port):
        return await raw(port, data)
    assert f" {status} " in served(client)


# -- codes ---------------------------------------------------------------------------------------------------

def door(**kw):
    now = [1000.0]
    return remote.Door(clock=lambda: now[0], **kw), now


def test_a_code_works_once_and_the_token_brings_back():
    d, now = door()
    code = d.new_code("pedestrian")
    assert len(code) == 8 and set(code) <= set(remote.ALPHABET)
    role, token = d.join(f" {code[:4].lower()}-{code[4:]} ")
    assert role == "pedestrian" and d.resume(token) == "pedestrian" == d.resume(token)
    with pytest.raises(remote.Refused):
        d.join(code)
    d.new_code("pedestrian")                       # a new code: the old place is closed
    with pytest.raises(remote.Refused):
        d.resume(token)


def test_codes_expire_and_wrong_ones_are_limited():
    d, now = door(code_s=60)
    code = d.new_code("a")
    now[0] += 61
    with pytest.raises(remote.Refused):
        d.join(code)
    code = d.new_code("a")
    for i in range(remote.TRIES_EACH - 1):
        with pytest.raises(remote.Refused, match="not valid"):
            d.join("WRONGCDE", "one")
    with pytest.raises(remote.Refused, match="not valid"):
        d.join(None, "one")
    with pytest.raises(remote.Refused, match="Too many") as e:      # even the right one, from there
        d.join(code, "one")
    assert 0 < e.value.wait_s <= 60
    for i in range(remote.TRIES_ALL):                # from everywhere: the limit for all
        with pytest.raises(remote.Refused):
            d.join("WRONGCDE", f"other{i}")
    with pytest.raises(remote.Refused, match="Too many"):
        d.join(code, "fresh")
    now[0] += 59
    d.new_code("a")
    now[0] += 2
    assert d.join(d.codes["a"][0], "one")[0] == "a"


# -- input ---------------------------------------------------------------------------------------------------

def msg(seq=0, t=0.0, keys=(), downs=(), **kw):
    return {"type": "input", "seq": seq, "t": t, "keys": list(keys), "downs": list(downs), **kw}


def test_only_the_roles_own_keys_pass():
    got = clean_input(msg(keys=["KeyW", "KeyF", "KeyT", "Escape", "F3", "KeyB"], downs=["KeyF"]), "pedestrian")
    assert got["keys"] == ["K_w", "K_b"] and got["downs"] == []
    assert clean_input(msg(keys=["Digit3", "KeyW"]), "av_passenger")["keys"] == ["K_3"]
    for kind, keys in KEYS.items():                    # visual sync, take-over request, calibration, quit
        assert not keys & {"KeyF", "KeyT", "F3", "Escape", "Home"}, kind
        assert keys <= set(CODES), kind


@pytest.mark.parametrize("bad", [
    {"seq": -1}, {"seq": True}, {"seq": 1.5}, {"t": "now"}, {"t": float("nan")}, {"keys": "KeyW"}, {"keys": [1]},
    {"keys": ["KeyW"] * 17}, {"downs": {}}, {"look": float("inf")}, {"look": None}, {"pad": []}, {"pad": {"axes": [0]}},
    {"pad": {"axes": [0, 0, 0, "x"], "buttons": [0] * 17}}, {"pad": {"axes": [0] * 4, "buttons": [0] * 16}}])
def test_malformed_input_is_refused(bad):
    with pytest.raises(ValueError):
        clean_input({**msg(), **bad}, "pedestrian")


def vin_at(kind="driver", timeout=0.5):
    now = [100.0]
    v = VirtualInput(kind, timeout, clock=lambda: now[0])
    v.connection(True)
    return v, now


def feed(v, now, seq, keys=(), sent=None, kind=None, **kw):
    """A message made at `sent` (this clock; default now) that arrives now."""
    t = 1000.0 * ((now[0] if sent is None else sent) + 50.0)         # the browser's clock runs 50 s ahead
    v.feed(clean_input(msg(seq, t, keys, **kw), kind or v.kind), now[0])


def test_keys_are_released_when_the_input_stops():
    v, now = vin_at()
    assert v.stale and v.age() == math.inf
    feed(v, now, 0, ["KeyW"])
    assert v.pressed("K_w") and not v.pressed("K_s")
    now[0] += 0.49
    assert v.pressed("K_w")
    now[0] += 0.02
    assert v.stale and not v.pressed("K_w")
    feed(v, now, 1, ["KeyW"])
    assert v.pressed("K_w")
    v.connection(False)
    assert v.stale and not v.pressed("K_w")


def test_input_that_arrives_steadily_but_late_is_old():
    v, now = vin_at()
    for i in range(60):                              # a good line: 40 ms
        now[0] += 0.033
        feed(v, now, i, ["KeyW"], sent=now[0] - 0.04)
    assert v.age() < 0.01 and not v.stale
    for i in range(60, 120):                         # the line clogs: every message is 1.5 s late, none is missing
        now[0] += 0.033
        feed(v, now, i, ["KeyW"], sent=now[0] - 1.54)
    assert v.age() == pytest.approx(1.5, abs=0.02) and v.stale and not v.pressed("K_w")


def test_a_short_tap_and_the_mouse_are_not_lost():
    v, now = vin_at("pedestrian")
    feed(v, now, 0, ["KeyW"], downs=["KeyW"], look=12)
    feed(v, now, 1, [], look=-2)                     # released before the station's next tick
    got = v.take()
    assert got["downs"] == ["K_w"] and got["look"] == 10 and v.pressed("K_w") and v.taken == 1
    now[0] += 0.02
    assert v.take() == {"downs": [], "buttons": [], "look": 0.0} and not v.pressed("K_w")
    feed(v, now, 0, ["KeyW"])                        # an old message again: ignored
    assert not v.pressed("K_w")


def pad_msg(axes=(0, 0, 0, 0), **buttons):
    b = [0.0] * 17
    for k, x in buttons.items():
        b[int(k[1:])] = x
    return {"axes": list(axes), "buttons": b}


def test_the_browsers_gamepad_looks_like_pygames():
    v, now = vin_at("ship")
    pad = Pad(v)
    assert [pad.get_axis(i) for i in range(6)] == [0, 0, 0, 0, -1, -1] and pad.get_hat() == (0, 0)
    feed(v, now, 0, pad=pad_msg((0.5, -1, 0.25, 0), b5=1, b7=0.75, b9=1, b12=1, b14=1))
    assert [pad.get_axis(i) for i in range(6)] == [0.5, -1, 0.25, 0, -1, 0.5] and pad.get_hat() == (-1, 1)
    assert [i for i in range(pad.get_numbuttons()) if pad.get_button(i)] == [5, 7]
    assert v.take()["buttons"] == [5, 7] and v.take()["buttons"] == []
    now[0] += 1.0
    assert pad.get_axis(0) == 0 and pad.get_axis(5) == -1 and not pad.get_button(5)


def test_a_pedestrian_walks_and_looks_with_the_gamepad():
    v, now = vin_at("pedestrian")
    v.take()
    now[0] += 0.04
    feed(v, now, 0, pad=pad_msg((0, -1, 1, 0), b6=1))
    look = v.take()["look"]
    assert v.pressed("K_w") and v.pressed("K_LSHIFT") and not v.pressed("K_s")
    assert 0.25 * look == pytest.approx(90 * 0.04)      # station._walk: 0.25 deg a pixel; 90 deg/s as with the arrows


# -- fail-safe controls --------------------------------------------------------------------------------------

class Inner:
    reset = False

    def __init__(self):
        self.ctl = NS(throttle=1.0, brake=0.0, steer=0.3, hand_brake=False)

    def control(self, vehicle, events=()):
        self.ctl.throttle, self.ctl.brake = 1.0, 0.0
        return self.ctl


CAR = NS(get_velocity=lambda: NS(x=8.0, y=6.0))


def test_a_car_brakes_gently_when_the_input_stops():
    v, now = vin_at()
    d = FailSafeDriver(Inner(), v, remotelog.settings({"car_decel": 1.5}))
    feed(v, now, 0)
    c = d.control(CAR)
    assert (c.throttle, c.brake, c.steer) == (1.0, 0.0, 0.3)
    now[0] += 1.0
    c = d.control(CAR)
    assert c.throttle == 0 and c.brake == takeover.brake_for(10.0, 1.5) and 0.1 < c.brake < 0.35 and c.steer == 0.3
    feed(v, now, 1)
    assert d.control(CAR).throttle == 1.0
    coast = FailSafeDriver(Inner(), v, remotelog.settings({"car": "coast"}))
    now[0] += 1.0
    assert (coast.control(CAR).throttle, coast.control(CAR).brake) == (0.0, 0.0)
    d.reset = True                                  # what the station sets lands on the real input
    assert d.inner.reset is True


def test_a_lost_connection_is_no_take_over():
    sent = []
    tor = takeover.StationTakeOver(takeover.spec({"route": [[0, 0], [1, 1]]}), sent.append)
    v, now = vin_at()
    d = FailSafeDriver(Inner(), v, remotelog.settings(), manual=lambda: tor.state == takeover.MANUAL)
    d.inner.control = lambda *_a: NS(throttle=0.0, brake=0.0, steer=0.0, hand_brake=False)
    tor.state = takeover.REQUESTED
    tor.shown_at = 0.0
    now[0] += 5.0                                   # nobody there
    assert d.control(CAR) is None and not tor.may_drive(d.control(CAR), False, 1.0) and sent == []
    assert takeover.detect(NS(throttle=0.0, brake=0.32, steer=0.0), tor.sp) == "brake"      # what it would have been


def helm(sp=None, **kw):
    v, now = vin_at("ship")
    keys = HelmKeys(telegraph=3)
    names = NS(**{k: k for k in {*CODES.values(), "K_ESCAPE"}})
    inner = NS(keyboard=keys, poll=lambda ev: keys.keys(v.pressed, ev, names, now[0]))
    return FailSafeHelm(inner, v, remotelog.settings(sp), **kw), v, now


def test_a_ship_keeps_her_orders_then_her_heading_then_stops():
    h, v, now = helm({"ship_timeout_s": 5, "ship_stop_after_s": 20})
    feed(v, now, 0, ["KeyD"])
    got = h.poll(["K_d", "K_w"])
    assert got.rudder_deg == 5 and got.telegraph == 4 and not got.autopilot
    seen = {}
    for _ in range(300):
        now[0] += 0.1
        got = h.poll([])
        seen[round(now[0] - 100.0, 1)] = (got.rudder_deg, got.telegraph, got.autopilot)
    assert seen[4.5][1:] == (4, False) and seen[4.5][0] < 8.0       # a held key does not go on to hard over
    assert seen[6.0] == (0.0, 4, True) and seen[24.0] == (0.0, 4, True) and seen[26.0] == (0.0, 0, True)
    feed(v, now, 1)
    assert h.poll([]).autopilot                                     # back: she is found as she is
    got = h.poll(["K_h", "K_w"])
    assert not got.autopilot and got.telegraph == 1


def test_a_ship_with_keep_goes_on_and_an_automated_one_is_left_alone():
    h, v, now = helm({"ship_engine": "keep"})
    feed(v, now, 0)
    h.poll(["K_w"])
    now[0] += 100
    h.poll([])
    now[0] += 100
    got = h.poll([])
    assert got.telegraph == 4 and got.autopilot
    h, v, now = helm(manual=lambda: False)
    now[0] += 100
    h.poll([])
    now[0] += 100
    got = h.poll([])
    assert not got.autopilot and got.telegraph is None
    assert takeover.detect(got, takeover.spec({"route": [[0, 0], [1, 1]]}, "ship")) is None


def test_kinds():
    assert [kind_of(r) for r in ("pedestrian2", "helm", "av_passenger", "ship_passenger", "driver", "p7")] == \
        ["pedestrian", "ship", "av_passenger", "ship_passenger", "driver", "driver"]
    assert kind_of("p7", "cyclist") == "cyclist"


# -- picture -------------------------------------------------------------------------------------------------

SIZES = (10.8, 11.9, 19.2, 22.1, 33.1, 48.0, 51.0, 98.3, 113.5)      # kB per level: docs/img/ehmi_pedestrian_go.jpg


def simulate(mbps, rtt, seconds, a=None, now=0.0, change=None):
    """Adapt on a line of mbps(t) and rtt s with an endless buffer: [(time sent, delay)], the controller."""
    a = a or Adapt()
    free, acks, out, n, nxt, pending, ping = 0.0, [], [], 0, now, None, now
    end = now + seconds
    while now < end:
        now += 0.005
        while acks and acks[0][0] <= now:
            _, num = acks.pop(0)
            a.on_ack(now, num)
        if now >= ping:
            ping += 0.25
            a.rtt(now, max(0.0, free - now) + rtt)
        if now >= nxt:
            nxt += 1.0 / a.settings[2]
            a.offer(pending is not None)
            pending = 1000.0 * SIZES[a.level]
        if pending is not None and a.may_send():
            n += 1
            a.on_send(now, n, pending)
            free = max(now, free) + 8e-6 * pending / mbps(now)
            acks.append((free + rtt, n))
            out.append((now, free + rtt - now))
            pending = None
        a.step(now)
    return out, a


@pytest.mark.parametrize("mbps, rtt, low, high", [(100, 0.01, 8, 8), (8, 0.06, 3, 6), (3, 0.08, 1, 3),
                                                  (1.2, 0.1, 0, 1)])
def test_the_picture_settles_at_what_the_line_carries(mbps, rtt, low, high):
    out, a = simulate(lambda t: mbps, rtt, 60)
    assert low <= a.level <= high
    late = sorted(d for t, d in out if t > 20)
    assert late[int(0.95 * len(late))] < rtt + 0.35            # no queue builds up, whatever the line
    kbit = 8 * SIZES[a.level] * LEVELS[a.level][2]
    assert kbit < 1300 * mbps


def test_the_picture_gives_way_when_the_line_gets_worse_and_comes_back():
    out, a = simulate(lambda t: 50 if t < 30 or t > 60 else 2, 0.04, 60)
    assert a.level <= 2                                              # 30 s into the bad half minute
    assert max(d for t, d in out if 45 < t < 60) < 0.6
    out, a = simulate(lambda t: 50, 0.04, 90, a, now=60.0)
    assert a.level >= 7


def test_nothing_is_learned_without_pictures():
    a = Adapt()
    for i in range(200):
        a.rtt(0.25 * i, 0.02)
        a.step(0.25 * i)
    assert a.level == remotestream.START


def test_sound_survives_mu_law():
    np = pytest.importorskip("numpy")
    x = np.sin(np.arange(2048) / 20.0)[:, None] * [[0.5, 0.01]]
    data = remotestream.sound(x.astype("f4"), 44100)
    kind, ch, rate = remotestream.SOUND_HEAD.unpack_from(data)
    assert (kind, ch, rate, len(data)) == (remotestream.SOUND, 2, 22050, 4 + 2048)
    back = remotestream.un_mu_law(np.frombuffer(data[4:], "u1")).reshape(-1, 2)
    want = x.reshape(-1, 2, 2).mean(axis=1)
    assert np.abs(back[:, 0] - want[:, 0]).max() < 0.02 and np.abs(back[:, 1] - want[:, 1]).max() < 0.001
    assert abs(remotestream.un_mu_law(remotestream.mu_law([0.0]))[0]) < 1e-3


# -- log and flags -------------------------------------------------------------------------------------------

def row(ms=80.0, fps=25.0, lost=0.0, **kw):
    return {"input_to_picture_ms": ms, "input_to_picture_p95_ms": ms, "rtt_ms": 30, "fps": fps, "kbps": 4000,
            "lost_s": lost, **kw}


def host(tmp_path, role="ped", sp=None):
    events = []
    h = remotelog.HostRemote({role: remotelog.settings(sp)}, tmp_path, lambda *a: events.append(a), log=lambda m: None)
    return h, events


def send_rows(h, rows, role="ped", t=0.0):
    for r in rows:
        t += 1.0
        h.on_message({"type": "remote", "role": role, "event": "quality", "row": r}, t, int(50 * t))


def test_events_rows_and_flags(tmp_path):
    h, events = host(tmp_path)
    assert h.on_message({"type": "stats"}, 0, 0) is False
    assert h.on_message({"type": "remote", "role": "ped", "event": "joined"}, 0.0, 1)
    send_rows(h, [row()] * 20)
    h.on_message({"type": "remote", "role": "ped", "event": "lost", "why": "connection closed"}, 20.0, 1000)
    send_rows(h, [row(None, 0, 1.0)] * 4, t=20.0)
    h.on_message({"type": "remote", "role": "ped", "event": "back"}, 24.2, 1210)
    send_rows(h, [row()] * 16, t=24.0)
    summary = {"sim_s": 40.0}
    h.close(summary)
    assert [e[2] for e in events] == ["remote_joined", "remote_lost", "remote_quality", "remote_back", "remote_quality"]
    assert events[1][4] == "ped connection closed" and events[3][4] == "ped after 4.2 s"
    assert events[2][4].startswith("ped poor") and events[4][4].startswith("ped good")
    f = summary["remote"][0]
    assert not f["ok"] and f["longest_lost_s"] == 4.0 and f["lost_n"] == 1 and f["poor_share"] == 0.1
    assert "lost for 4.0 s" in f["reasons"] and f["input_to_picture_ms"] == 80
    lenient = remotelog.flags(tmp_path, {"max_lost_s": 5})
    assert lenient[0]["ok"] and remotelog.flags(tmp_path, {"max_input_to_picture_ms": 50})[0]["poor_share"] > 0.9


def test_flags_see_missing_data_and_bad_values(tmp_path):
    (tmp_path / "config.yaml").write_text(yaml.safe_dump({"participants": [{"role": "helm", "station": "remote"}]}))
    assert remotelog.flags(tmp_path)[0]["reasons"] == "no remote data"
    h, events = host(tmp_path, "helm")
    send_rows(h, [row(ms="1;2", kbps=float("nan"), fps=True)] + [row()] * 9, role="helm")
    h.close()
    assert remotelog.rows_of(tmp_path)[0]["kbps"] is None
    assert remotelog.flags(tmp_path)[0]["ok"]
    late = remotelog.flags(tmp_path, t_end=30.0)[0]        # the gateway stopped after a third of the trial
    assert not late["ok"] and late["poor_share"] == pytest.approx(0.7, abs=0.03)
    res, tor = studytools.analyse(tmp_path, tmp_path)
    assert (tmp_path / "remote.csv").read_text().startswith("role;ok;reasons")
    said = []
    assert remotelog.report(tmp_path, said.append) == 0 and "helm" in said[0]


def test_the_host_study_logs_remote_messages(tmp_path):
    tc = {"name": "x", "participants": [{"role": "ped", "station": "remote", "remote": {"input_timeout_s": 0.8}},
                                        {"role": "driver", "station": True}], "remote": {"car": "coast"}}
    parts = [NS(role=p["role"], cfg=p, kind="driver", station=True, input=None, actor=None) for p in tc["participants"]]
    study = studytools.HostStudy(tc, {}, parts, tmp_path, log=lambda m: None)
    logged = []
    study.logger = NS(event=lambda *a: logged.append(a))
    assert study.welcome(parts[0])["remote"]["input_timeout_s"] == 0.8
    assert study.welcome(parts[0])["remote"]["car"] == "coast" and study.welcome(parts[1]) == {}
    assert study.on_message({"type": "remote", "role": "ped", "event": "joined"}, 1.0, 50)
    assert logged[0][2] == "remote_joined"
    summary = {"sim_s": 5.0}
    study.close(summary)
    assert summary["remote"][0]["reasons"] == "no remote data"


def test_an_experiment_without_remote_roles_is_as_before(tmp_path):
    study = studytools.HostStudy({"name": "x", "participants": []}, {}, [], tmp_path, log=lambda m: None)
    summary = {}
    study.close(summary)
    assert summary == {} and list(tmp_path.iterdir()) == []


# -- settings ------------------------------------------------------------------------------------------------

def problems(change):
    raw_cfg = yaml.safe_load((ROOT / "experiments" / "eindhoven_remote.yaml").read_text())
    change(raw_cfg)
    path = ROOT / "experiments" / "eindhoven_remote.yaml"
    cfg = config._merge(config.DEFAULTS, raw_cfg)
    cfg["_path"], cfg["_root"] = str(path), str(ROOT)
    cfg["map"]["name"] = "no_such_map"
    got = validate.check(raw_cfg, cfg, roads=False)
    return [f"{where}: {text}" for level, where, text in (got[0] if isinstance(got, tuple) else got).items
            if level == "error"]


@pytest.mark.parametrize("name", ["eindhoven_remote", "hoek_van_holland_bridge_remote"])
def test_the_examples_name_their_remote_role(name):
    kinds, settings, _, roles = remote.experiment_roles(ROOT / "experiments" / f"{name}.yaml")
    assert len(roles) == 1 and settings[roles[0]]["check"]["max_rtt_ms"] == 150
    args = remote.parse(["--experiment", str(ROOT / "experiments" / f"{name}.yaml")])
    assert (args.responses["pedestrian"]["button"] if "pedestrian" in roles else None) in \
        (None, "Hold while you would cross")
    assert list(args.roles) == roles and args.roles[roles[0]] in ("pedestrian", "ship")


@pytest.mark.parametrize("change, says", [
    (lambda c: c["participants"][0].update(station="remotely"), "is not true, false or remote"),
    (lambda c: c["participants"][0].update(view="vr"), "no VR"),
    (lambda c: c["participants"][0].update(input="wheel"), "does not work with station: remote"),
    (lambda c: c["participants"][0].update(remote={"input_timeout": 1}), "unknown key 'input_timeout'"),
    (lambda c: c["remote"].update(input_timeout_s=0), "input_timeout_s must be a number from 0.2 to 10"),
    (lambda c: c["remote"].update(car="stop"), "car must be brake or coast"),
    (lambda c: c["remote"].update(ship_engine="off"), "ship_engine must be keep or a telegraph order"),
    (lambda c: c["remote"].update(chek={}), "unknown key 'chek'"),
    (lambda c: c["remote"]["check"].update(min_mbps="fast"), "min_mbps must be a number"),
    (lambda c: c["remote"]["flag"].update(max_poor_share=5), "is a share"),
    (lambda c: c.update(remote=[1]), "needs a mapping")])
def test_wrong_settings_are_named(change, says):
    try:
        got = problems(change)
    except (AttributeError, TypeError) as e:
        got = [str(e)]
    assert any(says in p for p in got), got


def test_the_unchanged_example_is_right():
    assert problems(lambda c: None) == []


@pytest.mark.parametrize("argv", [["--cert", "x"], [], ["--role", "a", "--public-url", "https://x/path"],
                                  ["--role", "a", "--size", "big"]])
def test_wrong_options_end_the_gateway(argv, capsys):
    with pytest.raises(SystemExit):
        remote.parse(argv)


# -- the whole chain, with the drawn demo --------------------------------------------------------------------

def with_gateway(go, tmp_path, *argv):
    """Runs go(gateway, port, said) with a demo gateway in this process (its station is a process of its own)."""
    async def run():
        said = []
        args = remote.parse(["--web-port", "0", "--out", str(tmp_path), "--size", "640x360", "--demo-seconds", "60",
                             *(argv or ("--demo", "street"))])
        gw = remote.Gateway(args, args.roles, args.settings_of, log=said.append)
        await gw.start()
        try:
            return await asyncio.wait_for(go(gw, gw.server.port, said), 50), said
        finally:
            await gw.stop()
            for r in gw.roles.values():
                if r.process is not None:
                    await r.process.wait()
    return asyncio.run(run())


def folder(tmp_path):
    return next((tmp_path / "remote_demo").iterdir())


def test_take_part_lose_the_line_and_come_back(tmp_path):
    async def go(gw, port, said):
        line = Line(port, delay_ms=20, jitter_ms=5)
        near = await line.start()
        p = Person(near, decode=True)
        joined = await p.start(gw.codes["pedestrian"].replace("-", "").lower())
        assert joined["kind"] == "pedestrian" and "KeyW" in joined["keys"] and "KeyF" not in joined["keys"]
        await p.until("state", state="running")
        await asyncio.sleep(1.5)
        p.lamp_at = time.monotonic()
        p.press("KeyB")
        await asyncio.sleep(1.5)
        assert p.lamp and p.lamp_ms[0] < 1500
        assert len(p.pictures) > 10 and p.lags and min(ms for _, ms in p.lags) >= 40       # twice 20 ms at least
        # 1. the browser goes silent, the line stays: input too old
        p.sending = False
        await asyncio.sleep(1.2)
        assert not p.lamp                                     # the held key counts as released
        p.sending = True
        await asyncio.sleep(1.0)
        # 2. the line breaks
        line.cut()
        await asyncio.sleep(1.5)
        await p.stop()
        back = await p.rejoin()
        assert back["resumed"]
        n = len(p.pictures)
        await asyncio.sleep(2.5)
        assert len(p.pictures) > n + 10
        await p.stop()
    _, said = with_gateway(go, tmp_path)
    events = [e.split(";") for e in (folder(tmp_path) / "events.csv").read_text().splitlines()[1:]]
    names = [e[2] for e in events if e[2] != "remote_quality"]
    assert names[:5] == ["remote_joined", "remote_lost", "remote_back", "remote_lost", "remote_back"]
    assert "no input for" in events[1][4] or "no input for" in events[2][4]
    assert any("connection closed" in e[4] for e in events)
    rows = remotelog.rows_of(folder(tmp_path))
    good = [r for r in rows if not r["lost_s"] and r["input_to_picture_ms"]]
    assert len(rows) >= 7 and good and all(r["input_to_picture_ms"] >= 40 for r in good)
    assert sum(r["lost_s"] for r in rows) > 1.5
    text = " ".join(said) + "".join(f.read_text() for f in folder(tmp_path).iterdir())
    assert "127.0.0.1" not in text.replace(said[0], "")       # no address in any log (only the page's own, line 1)


def test_the_doors_checks(tmp_path):
    async def go(gw, port, said):
        code = gw.codes["pedestrian"]
        for kw in ({"origin": "http://evil.example"}, {"origin": None},
                   {"origin": f"http://127.0.0.1:{port}", "headers": [("Host", "evil.example")]}):
            with pytest.raises(OSError, match="403|400"):
                await wsserver.connect("127.0.0.1", port, **kw)
        assert " 403 " in await raw(port, b"GET / HTTP/1.1\r\nHost: evil.example\r\n\r\n")
        assert " 404 " in await raw(port, f"GET /../remote.py HTTP/1.1\r\nHost: localhost:{port}\r\n\r\n".encode())
        p = Person(port)
        refused = await p.open({"type": "join", "code": "WRONGCDE"})
        assert refused["type"] == "refused" and "not valid" in refused["why"]
        # a first message that is neither join nor resume
        ws = await wsserver.connect("127.0.0.1", port, origin=p.origin)
        await ws.send('{"type":"ready"}')
        with pytest.raises(wsserver.Closed) as e:
            await ws.recv()
        assert e.value.code == 1008
        # started without a passed check: closed, and the token brings the person back to the page
        p = Person(port)
        joined = await p.open({"type": "join", "code": code})
        p.run()
        await p.say(type="check", **{**GOOD, "rtt_ms": 900})
        checked = await p.until("checked")
        assert not checked["ok"] and not checked["may_start"]
        assert [r[3] for r in checked["rows"]] == [False, True, True, True]
        await p.say(type="ready")
        await asyncio.sleep(0.3)
        assert p.ws.closed and gw.roles["pedestrian"].process is None
        assert not (await p.rejoin())["resumed"] and p.token == joined["token"]
        await p.stop()
        used = await Person(port).open({"type": "join", "code": code})
        assert used["type"] == "refused"
        # a page in a second window takes over; a new code closes both
        again = Person(port)
        again.token = joined["token"]
        await again.rejoin()
        gw.new_code("pedestrian")
        with pytest.raises(wsserver.Closed):
            while True:
                await again.ws.recv()
    _, said = with_gateway(go, tmp_path)
    assert any("wrong or used code" in s for s in said) and not any("evil" in s or "127.0.0.1" in s for s in said[1:])


@pytest.mark.parametrize("bad", ['{"type":"sync"}', '{"type":"takeover_request"}', "[]", "nonsense",
                                 '{"type":["input"]}',
                                 '{"type":"input","seq":1' + "0" * 1500 + ',"t":1}', '{"type":"ack","n":1' + "0" * 1500
                                 + "}", '{"type":"ack","n":1,"input_ms":"x"}', "x" * 3000, b"\1\2"])
def test_messages_outside_the_list_close_the_connection(tmp_path, bad):
    async def go(gw, port, said):
        p = Person(port)
        await p.open({"type": "join", "code": gw.codes["pedestrian"]})
        await p.ws.send(bad)
        with pytest.raises(wsserver.Closed) as e:
            while True:
                await p.ws.recv()
        return e.value.code
    code, _ = with_gateway(go, tmp_path)
    assert code in (1008, 1009)


def test_the_bandwidth_test_measures_a_narrow_line(tmp_path):
    async def go(gw, port, said):
        near = await Line(port, delay_ms=10, mbps=6).start()
        p = Person(near)
        await p.open({"type": "join", "code": gw.codes["pedestrian"]})
        await p.say(type="speed")
        first = last = None
        size = got = 0
        while True:
            text, data = await p.ws.recv()
            if text:
                if json.loads(data)["type"] == "speed_done":
                    return 8e-6 * (got - size) / (last - first)
                continue
            assert data[0] == remotestream.PADDING
            last = time.monotonic()
            first, size = first or last, size or len(data)
            got += len(data)
            await p.say(type="got", bytes=got)
    mbps, _ = with_gateway(go, tmp_path)
    assert 4.0 < mbps < 6.6


def test_the_ship_of_someone_who_leaves_holds_her_heading_and_stops(tmp_path):
    sp = remotelog.settings({"ship_timeout_s": 1.0, "ship_stop_after_s": 1.0})

    async def go(gw, port, said):
        gw.roles["helm"].settings = sp
        p = Person(port)
        joined = await p.start(gw.codes["helm"])
        assert joined["kind"] == "ship"
        await p.until("state", state="running")
        p.press("KeyD", "KeyW")
        await asyncio.sleep(0.8)
        await p.say(type="leave")
        await asyncio.sleep(0.5)
        assert (await Person(port).open({"type": "resume", "token": p.token}))["type"] == "refused"
        await gw.roles["helm"].process.wait()
        return True
    with_gateway(go, tmp_path, "--demo", "bridge", "--demo-seconds", "6")
    done = json.loads((folder(tmp_path) / "summary.json").read_text())
    assert done["autopilot"] is True and done["engine"] == 0.0 and not done["remote"][0]["ok"]
    assert "the participant left" in (folder(tmp_path) / "events.csv").read_text()


def test_two_roles_have_their_own_codes_and_stations(tmp_path):
    async def go(gw, port, said):
        a, b = Person(port), Person(port)
        assert gw.codes["driver"] != gw.codes["cyclist1"]
        await asyncio.gather(a.start(gw.codes["driver"]), b.start(gw.codes["cyclist1"]))
        await asyncio.gather(a.until("state", state="running"), b.until("state", state="running"))
        a.press("KeyW")
        await asyncio.sleep(3.0)
        await a.stop()
        await b.stop()
        assert a.pictures and b.pictures
    with_gateway(go, tmp_path, "--demo", "street", "--role", "driver,cyclist1")
    assert len(list((tmp_path / "remote_demo").iterdir())) == 2


@pytest.mark.skipif(shutil.which("openssl") is None, reason="needs openssl to make a certificate")
def test_https(tmp_path):
    subprocess.run(["openssl", "req", "-x509", "-newkey", "rsa:2048", "-nodes", "-keyout", tmp_path / "k.pem", "-out",
                    tmp_path / "c.pem", "-days", "2", "-subj", "/CN=localhost"], check=True, capture_output=True)

    async def go(gw, port, said):
        assert said[0].startswith("page: https://")
        ctx = ssl.create_default_context(cafile=str(tmp_path / "c.pem"))
        ctx.check_hostname = False
        ws = await wsserver.connect("127.0.0.1", port, origin=f"https://127.0.0.1:{port}", ssl=ctx)
        await ws.send(json.dumps({"type": "join", "code": gw.codes["pedestrian"]}))
        return json.loads((await ws.recv())[1])["type"]
    got, _ = with_gateway(go, tmp_path, "--demo", "street", "--cert", str(tmp_path / "c.pem"), "--key",
                          str(tmp_path / "k.pem"))
    assert got == "joined"


def test_the_page_is_self_contained_and_keeps_its_policy(tmp_path):
    async def go(gw, port, said):
        r, w = await asyncio.open_connection("127.0.0.1", port)
        w.write(f"GET / HTTP/1.1\r\nHost: 127.0.0.1:{port}\r\n\r\n".encode())
        got = (await r.read(-1)).decode()
        w.close()
        return got.split("\r\n\r\n", 1)
    (head, body), _ = with_gateway(go, tmp_path)
    nonce = head.split("script-src 'nonce-")[1].split("'")[0]
    assert "default-src 'none'" in head and "frame-ancestors 'none'" in head and "no-referrer" in head
    assert body.count(f'nonce="{nonce}"') == 2 and "__NONCE__" not in body
    assert "http://" not in body and "https://" not in body.replace('"https:"', "") and " style=" not in body
    assert "innerHTML" not in body and "localStorage" not in body and " onclick=" not in body
    for kind in KEYS:                        # what the page sends is on the server's list
        assert KEYS[kind] <= set(CODES)
    import re
    sent = set(re.findall(r'send\(\{type: "(\w+)"', body)) | set(re.findall(r'connect\(\{type: "(\w+)"', body))
    assert sent <= set(remote.MESSAGES) and {"join", "resume", "input", "ack", "pong", "ready"} <= sent


# -- the real station with a stand-in CARLA (needs pygame) ---------------------------------------------------

def test_a_real_station_through_the_gateway(tmp_path):
    """Browser -> gateway -> remotestation.py (station.py) -> the host's control channel and a stand-in CARLA."""
    pytest.importorskip("pygame")
    from coupledcarla.coupling import ControlServer
    events = []
    log = remotelog.HostRemote({"walker": remotelog.settings()}, tmp_path, lambda *a: events.append(a), lambda m: None)
    srv = ControlServer(0, log=lambda m: None)
    port_c = srv.sock.getsockname()[1]
    srv.on_hello = lambda role: {"kind": "pedestrian", "experiment": "x", "step": 0.04,
                                 "response": {"button": "Hold", "slider": None}, **log.welcome(role)}
    others = []

    async def go(gw, port, said):
        gw.station_module = "fake_remote_station"
        gw.environment = lambda: {**os.environ, **gw.links.env(), "FAKE_CARLA_LOG": str(tmp_path / "walk.json"),
                                  "PYTHONPATH": os.pathsep.join([str(ROOT), str(ROOT / "tests"),
                                                                 os.environ.get("PYTHONPATH", "")])}
        p = Person(port, decode=True)
        await p.start(gw.codes["walker"])
        while not srv.connected():
            await asyncio.sleep(0.05)
        t0, frame = time.monotonic(), 0
        srv.send("walker", {"type": "state", "state": "running", "actor_id": 7, "trial": 0})

        async def host_side():
            while True:
                for m in srv.poll():
                    if not log.on_message(m, time.monotonic() - t0, frame):
                        others.append(m)
                await asyncio.sleep(0.02)
        side = asyncio.ensure_future(host_side())
        await p.until("state", 20, state="running")
        told = await p.until("info")                        # the host's response button, which nobody at home knows
        assert ["B", "Hold"] in told["help"] and not any(r[0] == "N M" for r in told["help"])
        p.press("KeyW", "KeyB")
        await asyncio.sleep(3.0)
        n = len(p.pictures)
        p.sending = False                                   # silent: the walker has to stand still
        await asyncio.sleep(1.5)
        p.sending = True
        await asyncio.sleep(1.0)                            # walks again: the key was never let go
        p.release("KeyW")
        await asyncio.sleep(1.0)
        srv.broadcast({"type": "state", "state": "ended"})
        await p.until("state", state="between")
        while srv.connected():                              # this trial's process goes ...
            await asyncio.sleep(0.01)
        while not srv.connected():                          # ... and the next one's comes
            await asyncio.sleep(0.05)
        srv.close()
        await p.until("state", 20, state="over")
        side.cancel()
        assert n > 20 and p.lags
        await p.stop()
    with_gateway(go, tmp_path, "--role", "walker", "--kind", "pedestrian", "--control-port", str(port_c),
                 "--port", str(port_c))
    log.close()
    speeds = json.loads((tmp_path / "walk.json").read_text())
    runs = [v for i, v in enumerate(speeds) if i == 0 or v != speeds[i - 1]]
    assert runs[-3:] == [0.0, 1.4, 0.0] or runs[-4:] == [1.4, 0.0, 1.4, 0.0], runs
    kinds = [e[2] for e in events if e[2] != "remote_quality"]
    assert kinds == ["remote_joined", "remote_lost", "remote_back"]
    assert any(m["type"] == "response" and m["b"] == 1 for m in others)
    assert not any(m["type"] in ("sync", "takeover_request") for m in others)
    assert [r for r in remotelog.rows_of(tmp_path) if r["fps"] > 10 and r["input_to_picture_ms"]]


def test_the_session_dashboard_keeps_a_remote_role_remote():
    """run._set_stations, without importing run.py (it needs CARLA)."""
    import ast
    tree = ast.parse((ROOT / "coupledcarla" / "run.py").read_text())
    names = {}
    exec(compile(ast.Module([n for n in tree.body if getattr(n, "name", "") in ("_set_stations", "_make_local")], []),
                 "run.py", "exec"), names)
    parts = [{"role": "a", "station": "remote"}, {"role": "b"}, {"role": "c", "station": "remote"}]
    names["_set_stations"](parts, ["a", "b"])
    assert [p["station"] for p in parts] == ["remote", True, False]
    assert sys.version_info >= (3, 10)
