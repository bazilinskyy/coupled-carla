"""coupledcarla.multigpu: configuration, checks, command lines, the relay, camera placement and the camera turn of
the control channel (no CARLA, no GPU)."""
import socket
import threading
import time

import pytest

from coupledcarla import config, multigpu
from coupledcarla.coupling import ControlClient, ControlServer


def cfg_with(secondaries, **mg):
    cfg = config._merge(config.DEFAULTS, {
        "name": "mg", "participants": [{"role": "pedestrian", "kind": "pedestrian", "station": True},
                                       {"role": "driver", "kind": "driver", "station": True}],
        "server": {"multigpu": {"secondaries": secondaries, **mg}}})
    return cfg


def free_port():
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    return port


def test_defaults_and_settings():
    assert not multigpu.enabled(config.DEFAULTS["server"])
    assert multigpu.primary_args(config.DEFAULTS["server"]) == []
    assert multigpu.problems(config.DEFAULTS) == []
    sc = cfg_with([{}, {"name": "ped", "host": "10.0.0.9", "roles": ["pedestrian"]}])["server"]
    s = multigpu.settings(sc)
    a, b = s["secondaries"]
    assert (a.name, a.rpc_port, a.streaming_port, a.local, a.launch) == ("s0", 3000, 3001, True, True)
    assert (b.name, b.rpc_port, b.local, b.launch, b.roles) == ("ped", 4000, False, False, ["pedestrian"])
    assert s["secondary_port"] == 2002
    assert multigpu.primary_args(sc) == ["-nullrhi"]
    sc["multigpu"]["primary_renders"] = True
    sc["multigpu"]["secondary_port"] = 2502
    assert multigpu.primary_args(sc) == ["-carla-secondary-port=2502"]


def test_secondary_command_lines():
    sc = cfg_with([{"name": "gpu1", "gpu": 1, "packs": "C:\\cc58\\carla_packs", "os": "windows"},
                   {"name": "ped", "host": "10.0.0.9", "rpc_port": 4000, "os": "linux", "extra_args": ["-x"]}],
                  primary_host="10.0.0.1")["server"]
    gpu1, ped = multigpu.settings(sc)["secondaries"]
    argv = multigpu.secondary_command(sc, gpu1, root="C:\\carla")
    assert argv[0] == "C:\\carla\\CarlaUnreal.exe"
    assert "-carla-rpc-port=3000" in argv and "-carla-primary-host=127.0.0.1" in argv
    assert "-carla-primary-port=2002" in argv and "-graphicsadapter=1" in argv and "-RenderOffScreen" in argv
    assert "-carla-packs=C:\\cc58\\carla_packs" in argv and not any(a == "-nullrhi" for a in argv)
    text = multigpu.command_text(argv, windows=True)
    assert text.startswith("& 'C:\\carla\\CarlaUnreal.exe' -carla-rpc-port=3000")
    argv = multigpu.secondary_command(sc, ped, root="/opt/carla")
    assert argv[0] == "/opt/carla/CarlaUnreal.sh" and "-carla-primary-host=10.0.0.1" in argv and argv[-1] == "-x"
    assert multigpu.command_text(argv, windows=False).startswith("/opt/carla/CarlaUnreal.sh -carla-rpc-port=4000")


def test_problems():
    msgs = lambda c: [m for _l, m in multigpu.problems(c)]      # noqa: E731
    errs = lambda c: [m for lv, m in multigpu.problems(c) if lv == "error"]      # noqa: E731
    assert errs(cfg_with([{}, {"name": "b", "host": "10.0.0.9"}], primary_host="10.0.0.1")) == []
    assert any("used twice" in m for m in errs(cfg_with([{"name": "a"}, {"name": "a", "rpc_port": 5000}])))
    assert any("not a participant" in m for m in errs(cfg_with([{"roles": ["cyclist"]}])))
    assert any("listed by" in m for m in errs(cfg_with([{"roles": ["driver"]}, {"roles": ["driver"]}])))
    assert any("launch is only possible" in m
               for m in errs(cfg_with([{"host": "10.0.0.9", "launch": True}], primary_host="10.0.0.1")))
    # a secondary on the primary's ports, two on one machine sharing ports, and the control channel's port
    assert any("both use port 2001" in m for m in errs(cfg_with([{"rpc_port": 2000}])))
    assert any("both use port" in m for m in errs(cfg_with([{"rpc_port": 3000}, {"rpc_port": 3001}])))
    assert any("streaming port 3001" in m
               for m in errs(cfg_with([{"host": "10.0.0.8"}, {"host": "10.0.0.9", "rpc_port": 3000}],
                                      primary_host="10.0.0.1")))
    assert any("control channel" in m for m in errs(cfg_with([{"rpc_port": 2099}])))
    assert any("primary_host" in m for m in msgs(cfg_with([{"host": "10.0.0.9"}])))
    c = cfg_with([{}])
    c["agents"] = [{"id": "av1", "kind": "car", "ehmi": "manual"}]
    assert any("not mirrored" in m for m in msgs(c))
    c["ehmi"] = {"render": "station"}
    assert not any("not mirrored" in m for m in msgs(c))


def test_validate_reports_multigpu(tmp_path):
    from coupledcarla import validate
    raw = {"name": "mg", "map": {"name": "mg", "bbox": [51.43, 5.47, 51.45, 5.49]},
           "server": {"multigpu": {"secondaries": [{"name": "a", "rpc_port": 2000}], "colour": 1}}}
    cfg = config._merge(config.DEFAULTS, raw)
    cfg["_root"] = str(tmp_path)
    rep, _ = validate.check(raw, cfg, roads=False, participants=[])
    texts = [f"{w}: {m}" for _lv, w, m in rep.items]
    assert any("server.multigpu" in t and "port 2001" in t for t in texts)
    assert any("colour" in t for t in texts)          # unknown key in server.multigpu


def test_welcome():
    sc = cfg_with([{"name": "here"}, {"name": "ped", "host": "10.0.0.9", "roles": ["pedestrian"]}])["server"]
    w = multigpu.welcome(sc, "pedestrian")["multigpu"]
    assert w["own"] == "ped" and w["rpc_port"] == 2000 and w["streaming_port"] == 2001
    assert w["secondaries"] == [{"name": "here", "host": "server", "streaming_port": 3001},
                                {"name": "ped", "host": "10.0.0.9", "streaming_port": 4001}]
    assert multigpu.welcome(sc, "driver")["multigpu"]["own"] is None
    assert multigpu.welcome(config.DEFAULTS["server"], "driver") == {}


class Echo:
    """A TCP server that answers every chunk with its port number and the chunk."""

    def __init__(self):
        self.sock = socket.socket()
        self.sock.bind(("127.0.0.1", 0))
        self.sock.listen(8)
        self.port = self.sock.getsockname()[1]
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while True:
            try:
                c, _ = self.sock.accept()
            except OSError:
                return
            threading.Thread(target=self._echo, args=(c,), daemon=True).start()

    def _echo(self, c):
        while True:
            d = c.recv(65536)
            if not d:
                c.close()
                return
            c.sendall(f"{self.port}:".encode() + d)


def test_relay_forwards_and_counts():
    up = Echo()
    local = free_port()
    relay = multigpu.Relay({local: ("127.0.0.1", up.port)})
    try:
        for _ in range(2):
            c = socket.create_connection(("127.0.0.1", local), timeout=5)
            c.sendall(b"x" * 100000)
            got = b""
            while len(got) < 100000 + len(f"{up.port}:"):
                got += c.recv(1 << 20)
            assert got.startswith(f"{up.port}:".encode())
            c.close()
        time.sleep(0.1)
        assert relay.counts()[local] == 2
    finally:
        relay.close()


def test_relay_process_forwards_while_the_gil_is_held():
    """The relay runs in a child process: it forwards while this process holds the GIL (as CARLA 1.0's client does
    while it waits for get_world's answer), counts the connections and ends with close()."""
    up = Echo()
    local = free_port()
    relay = multigpu.Relay({local: ("127.0.0.1", up.port)})
    try:
        assert relay.proc is not None and relay.proc.is_alive()
        c = socket.create_connection(("127.0.0.1", local), timeout=5)
        c.sendall(b"ping")
        assert c.recv(100) == f"{up.port}:ping".encode()
        c.close()
        deadline = time.time() + 5
        while relay.counts()[local] < 1 and time.time() < deadline:
            time.sleep(0.05)
        assert relay.counts()[local] == 1
    finally:
        relay.close()
    assert relay.proc is None
    with pytest.raises(OSError):        # the port is taken: the child says so and the parent raises
        busy = socket.socket()
        busy.bind(("127.0.0.1", 0))
        busy.listen(1)
        try:
            multigpu.Relay({busy.getsockname()[1]: ("127.0.0.1", up.port)})
        finally:
            busy.close()


def test_station_routing_direct_without_remote_secondaries():
    sc = cfg_with([{"name": "here"}])["server"]
    r = multigpu.StationRouting(multigpu.welcome(sc, "driver")["multigpu"], "10.9.9.9", 2000, log=lambda m: None)
    assert r.relay is None and r.address() == ("10.9.9.9", 2000) and not r.can_place()
    assert multigpu.StationRouting({}, "10.9.9.9", 2000).address() == ("10.9.9.9", 2000)


def test_station_routing_relays_and_places(monkeypatch):
    """A station on its own PC, with its own secondary there: the client goes through 127.0.0.1, the primary's
    ports and the other secondaries are relayed, and a camera that lands elsewhere is spawned again."""
    p_rpc, p_stream, s_other, s_own = free_port(), free_port(), free_port(), free_port()
    own_server = socket.socket()
    own_server.bind(("127.0.0.1", s_own))      # "the own secondary's streaming port" on this machine
    own_server.listen(4)
    plan = {"secondaries": [{"name": "srv", "host": "server", "streaming_port": s_other},
                            {"name": "mine", "host": "10.0.0.50", "streaming_port": s_own}],
            "own": "mine", "rpc_port": p_rpc, "streaming_port": p_stream, "relay": "auto", "placement": True}
    monkeypatch.setattr(multigpu, "_is_local", lambda h: h in multigpu.LOCAL_HOSTS)
    monkeypatch.setattr(multigpu, "RELAY_PROCESS", False)       # its counts are bumped by hand below
    r = multigpu.StationRouting(plan, "10.0.0.1", p_rpc, log=lambda m: None)
    try:
        assert r.relay is not None and r.own_local and r.can_place()
        assert set(r.relay.routes) == {p_rpc, p_stream, s_other}
        assert r.relay.routes[s_other] == ("10.0.0.1", s_other)
        assert r.address() == ("127.0.0.1", p_rpc)
        # first camera: its stream connects to the relayed secondary "srv"; the second gets images directly
        got = threading.Event()
        spawned, destroyed = [], []

        def spawn():
            spawned.append(len(spawned))
            return len(spawned)

        def listen(cam):
            if cam == 1:
                with r.relay.lock:
                    r.relay.connections[s_other] += 1
            else:
                got.set()
        cam = r.place_camera(spawn, listen, destroyed.append, got, timeout=1.0)
        assert cam == 2 and destroyed == [1] and r.placed == "mine"
    finally:
        r.close()
        own_server.close()


def test_place_camera_once_without_placement():
    r = multigpu.StationRouting({}, "127.0.0.1", 2000)
    calls = []
    cam = r.place_camera(lambda: "cam", calls.append, None, threading.Event())
    assert cam == "cam" and calls == ["cam"]


def test_camera_turns_one_at_a_time():
    server = ControlServer(free_port(), log=lambda *a: None)
    got = {}
    clients = {}
    try:
        for role in ("a", "b"):
            ev = threading.Event()
            got[role] = ev
            clients[role] = ControlClient(
                "127.0.0.1", server.port, role, retry_s=5,
                on_message=lambda m, ev=ev: ev.set() if m.get("type") == "camera_go" else None)
        t0 = time.time()
        while server.connected() != {"a", "b"} and time.time() - t0 < 5:
            time.sleep(0.05)
        clients["a"].send({"type": "camera_turn"})
        assert got["a"].wait(5)
        clients["b"].send({"type": "camera_turn"})
        assert not got["b"].wait(0.5)            # a holds the turn
        clients["a"].send({"type": "camera_done"})
        assert got["b"].wait(5)
    finally:
        server.close()


def test_camera_turn_released_when_the_holder_leaves():
    server = ControlServer(free_port(), log=lambda *a: None)
    go_b = threading.Event()
    try:
        a = ControlClient("127.0.0.1", server.port, "a", retry_s=5)
        b = ControlClient("127.0.0.1", server.port, "b", retry_s=5,
                          on_message=lambda m: go_b.set() if m.get("type") == "camera_go" else None)
        t0 = time.time()
        while server.connected() != {"a", "b"} and time.time() - t0 < 5:
            time.sleep(0.05)
        a.send({"type": "camera_turn"})
        time.sleep(0.3)
        b.send({"type": "camera_turn"})
        time.sleep(0.3)
        assert not go_b.is_set()
        a.sock.shutdown(socket.SHUT_RDWR)     # the holder's station dies
        a.sock.close()
        assert go_b.wait(5)
    finally:
        server.close()


def test_camera_turn_context_sends_turn_and_done():
    sent = []
    go = threading.Event()
    go.set()
    with multigpu.CameraTurn(sent.append, go, timeout=1) as turn:
        turn.result["secondary"] = "mine"
    assert sent == [{"type": "camera_turn"}, {"type": "camera_done", "secondary": "mine"}]


def test_supervise_restarts_with_the_primary(monkeypatch):
    """The secondary starts once the primary is up, stops when it goes away, starts again when it is back."""
    up = iter([False, True, True, False, True, True])
    monkeypatch.setattr(multigpu, "_port_open", lambda h, p, timeout=1.0: next(up))
    killed, started = [], []

    class P:
        def __init__(self, argv, **kw):
            self.pid, self.returncode = len(started) + 100, None
            started.append(argv)

        def poll(self):
            return self.returncode

    monkeypatch.setattr(multigpu, "_kill", lambda p: killed.append(p.pid) or setattr(p, "returncode", -9))
    ticks = [0]

    def stop():
        ticks[0] += 1
        return ticks[0] > 6
    multigpu.supervise(["carla"], "10.0.0.1", 2002, log=lambda m: None, poll_s=0, stop=stop, popen=P)
    assert len(started) == 2 and killed[0] == 100


def test_guard_settings():
    class S:
        synchronous_mode, fixed_delta_seconds = True, 0.05

    class W:
        def __init__(self):
            self.s, self.applied = S(), []

        def get_settings(self):
            return self.s

        def apply_settings(self, s):
            self.applied.append((s.synchronous_mode, s.fixed_delta_seconds))
    assert multigpu.guard_settings(config.DEFAULTS["server"], 0.02) is None
    g = multigpu.guard_settings(cfg_with([{}])["server"], 0.02, log=lambda m: None)
    w = W()
    assert g(w, force=True) is True and w.applied == [(True, 0.02)]
    assert g(w) is False                     # checked again only after SETTINGS_EVERY_S
    assert g(w, force=True) is False         # already right


def test_plan_text_and_cli(capsys, tmp_path):
    path = tmp_path / "mg.yaml"
    path.write_text("""name: mg
participants: [{role: pedestrian, kind: pedestrian, station: true}]
server:
  multigpu:
    primary_host: 10.0.0.1
    secondaries:
      - {name: gpu0, gpu: 0}
      - {name: ped, host: 10.0.0.9, rpc_port: 4000, roles: [pedestrian], os: windows}
""")
    assert multigpu.main([str(path), "--windows"]) == 0
    out = capsys.readouterr().out
    assert "-nullrhi" in out and "gpu0" in out and "ped" in out and "--secondary ped" in out
    assert multigpu.main([str(path), "--secondary", "ped", "--root", "C:\\carla", "--dry"]) == 0
    out = capsys.readouterr().out.strip()
    assert "-carla-primary-host=10.0.0.1" in out and "-carla-rpc-port=4000" in out
    assert multigpu.main([str(path), "--secondary", "nope"]) == 2


@pytest.mark.parametrize("host", ["127.0.0.1", "localhost", ""])
def test_local_hosts(host):
    assert multigpu._is_local(host)


def test_carla_street_furniture_is_off_unless_asked_for():
    """CARLA 1.0 scatters its own PCG lamps, trees and signs on generated OpenDRIVE worlds (a tree filled the Hoek van
    Holland dike shot, 2026-12-06): servers start with it off unless server.street_furniture is true."""
    off = '-ExecCmds="carla.OpenDrive.StreetFurniture 0"'
    st = {"lumen": "stock", "clouds": "stock"}
    assert multigpu.furniture_args(st, []) == [off]
    assert multigpu.furniture_args({"street_furniture": False, **st}, ["-x"]) == [off, "-x"]
    assert multigpu.furniture_args({"street_furniture": True, **st}, ["-x"]) == ["-x"]
    got = multigpu.furniture_args(st, ['-ExecCmds="r.MegaLights.Enable 0"', "-y"])
    assert got == ['-ExecCmds="r.MegaLights.Enable 0, carla.OpenDrive.StreetFurniture 0"', "-y"]   # one -ExecCmds
    assert multigpu.furniture_args(st, got) == got                                            # not twice


def test_servers_we_start_light_shade_with_hardware_lumen_by_default():
    """shade78: black shade in dense twins came from Lumen's surface cache (merged building meshes) and radiance cache
    (canyon floors); our servers start with hardware ray tracing, hit lighting and no radiance cache unless
    server.lumen is "stock". The commands join the one -ExecCmds, after the street furniture's."""
    hit = ["r.Lumen.HardwareRayTracing 1", "r.Lumen.HardwareRayTracing.LightingMode 1",
           "r.Lumen.ScreenProbeGather.RadianceCache 0"]
    cl = {"clouds": "stock"}
    assert multigpu.console_commands(cl) == ["carla.OpenDrive.StreetFurniture 0"] + hit
    assert multigpu.console_commands({"street_furniture": True, **cl}) == hit
    assert multigpu.console_commands({"street_furniture": True, "lumen": "stock", **cl}) == []
    assert multigpu.furniture_args({"street_furniture": True, "lumen": "stock", **cl}, ["-x"]) == ["-x"]
    got = multigpu.furniture_args(cl, ['-ExecCmds="r.MegaLights.Enable 0"'])
    assert got == ['-ExecCmds="%s"' % ", ".join(["r.MegaLights.Enable 0", "carla.OpenDrive.StreetFurniture 0"] + hit)]
    assert multigpu.furniture_args(cl, got) == got
    with pytest.raises(ValueError):
        multigpu.console_commands({"lumen": "bright"})
    from coupledcarla import config
    assert config.DEFAULTS["server"]["lumen"] == "hit"


def test_clouds_are_rebuilt_at_half_resolution_unless_stock():
    """fps82: the clouds were the largest item of a frame; half resolution looks the same at full size."""
    half = "r.VolumetricRenderTarget.Mode 0"
    assert config.DEFAULTS["server"]["clouds"] == "half"
    assert multigpu.console_commands({})[-1] == multigpu.console_commands(config.DEFAULTS["server"])[-1] == half
    assert half not in multigpu.console_commands({"clouds": "stock"})
    with pytest.raises(ValueError):
        multigpu.console_commands({"clouds": "full"})


def _rpc_server(answer):
    """A socket that answers one RPC call with these bytes: (port, what it got)."""
    import socket
    import threading
    srv = socket.create_server(("127.0.0.1", 0))
    got = []

    def serve():
        c, _ = srv.accept()
        got.append(c.recv(1 << 16))
        if answer:
            c.sendall(answer)
        c.close()
        srv.close()
    threading.Thread(target=serve, daemon=True).start()
    return srv.getsockname()[1], got


@pytest.mark.parametrize("answer, want", [(b"\x94\x01\x01\xc0\x92\x01\xc3", True), (b"\x94\x01\x01\xc0\x92\x01\xc2", False),
                                          (b"\x94\x01\x01\xa7no call\xc0", None), (b"", None)])
def test_a_console_command_over_the_rpc_port(answer, want):
    from coupledcarla import compat
    port, got = _rpc_server(answer)
    cmd = "carla.OpenDrive.StreetFurniture 0"          # 33 letters: past msgpack's short string
    assert compat.console("127.0.0.1", port, cmd) is want
    assert got[0] == b"\x94\x00\x01\xafconsole_command\x92\x91\xc2\xd9\x21" + cmd.encode()


def test_no_server_no_answer():
    import socket
    from coupledcarla import compat
    with socket.create_server(("127.0.0.1", 0)) as s:
        port = s.getsockname()[1]
    assert compat.console("127.0.0.1", port, "x") is None


def test_any_server_is_told_to_leave_carlas_street_furniture_out():
    """A Shipping package does not read -ExecCmds, and a film server had been started without it: two clips with CARLA's
    US banners among ours (2026-12-26)."""
    calls = []

    def console(host, port, cmd):
        calls.append((host, port, cmd))
        return True
    sc = {"host": "10.0.0.5", "port": 2985}
    assert multigpu.furniture_off(sc, 1, console=console) is True
    assert calls == [("10.0.0.5", 2985, "carla.OpenDrive.StreetFurniture 0")]
    assert multigpu.furniture_off(dict(sc, street_furniture=True), 1, console=console) is False     # wanted
    assert multigpu.furniture_off(sc, 0, console=console) is False and len(calls) == 1              # 0.9 has none


def test_carlas_street_furniture_is_looked_for_in_the_world_itself():
    """The server answers yes to a command it does not know (2026-12-26), so only the world shows whether it worked."""
    class World:
        def __init__(self, names):
            self.names, self.ticks = names, 0

        def wait_for_tick(self, seconds):
            self.ticks += 1

        def get_names_of_all_objects(self):
            return self.names if self.ticks else []     # it comes in the frames after the roads
    said = []
    bare = World(["RoadSurface_clinker_1", "Spectator_C_0", "StaticMeshActor_4"])
    assert multigpu.furniture_left(bare, said.append) == {} and not said
    full = World(bare.names + ["BP_StreetLightODR_C_%d" % i for i in range(3)] + ["BP_BusStop_C_7"])
    assert multigpu.furniture_left(full, said.append) == {"BP_StreetLightODR": 3, "BP_BusStop": 1}
    assert len(said) == 1 and "WARNING" in said[0] and "3 BP_StreetLightODR" in said[0]


@pytest.mark.parametrize("server, names, left", [
    (None, ["Spectator_C_0"], {}), (None, ["BP_BusStop_C_1", "BP_StreetLightODR_C_1"], {"BP_StreetLightODR": 1, "BP_BusStop": 1}),
    ({"port": 2985}, ["Spectator_C_0"], {}), ({"port": 2985}, ["BP_BusStop_C_1"], {"BP_BusStop": 1})])
def test_load_world_without_its_server_still_looks_for_carlas_furniture(tmp_path, monkeypatch, capsys, server, names, left):
    """Scripts outside this repo call run.load_world without server=: no command, one line that says so, the search."""
    import ast
    import json
    import types
    from pathlib import Path
    from coupledcarla import compat, config, multigpu, pavements, placement, roadmarks
    # run.load_world alone, as run.py's own imports (carla, traci, pygame) are not on every test machine
    f = Path(config.__file__).with_name("run.py")
    fn = next(n for n in ast.parse(f.read_text(encoding="utf-8")).body if getattr(n, "name", "") == "load_world")
    ns = {"__package__": "coupledcarla", "__name__": "coupledcarla.run", "json": json, "Path": Path, "placement": placement,
          "compat": compat, "multigpu": multigpu, "carla": types.SimpleNamespace(OpendriveGenerationParameters=dict)}
    exec(compile(ast.Module([fn], []), str(f), "exec"), ns)
    load_world = ns["load_world"]
    (tmp_path / "map.xodr").write_text("<OpenDRIVE/>")
    monkeypatch.setattr(placement, "carla_xodr", lambda text, *a: (text, 0))
    for mod, fn in ((roadmarks, "crosswalks_for"), (roadmarks, "mark_colours_for"), (pavements, "pavements_for")):
        monkeypatch.setattr(mod, fn, lambda mdir, text, mc, **k: (text, 0))
    sent = []
    monkeypatch.setattr(compat, "console", lambda host, port, cmd: sent.append((port, cmd)) or True)
    world = types.SimpleNamespace(wait_for_tick=lambda s: None, get_names_of_all_objects=lambda: names)
    client = types.SimpleNamespace(set_timeout=lambda s: None, get_server_version=lambda: "1.0.0",
                                   generate_opendrive_world=lambda text, params: world)
    mc = dict(config.DEFAULTS["map"], carla=dict(config.DEFAULTS["map"]["carla"], ground=False))
    kw = {} if server is None else {"server": server}
    assert load_world(client, tmp_path / "map.xodr", mc, **kw) is world
    assert load_world.furniture == left
    out = capsys.readouterr().out
    assert out.count("called without server=") == (server is None) and ("WARNING" in out) == bool(left)
    assert sent == ([] if server is None else [(2985, "carla.OpenDrive.StreetFurniture 0")])


def test_a_server_we_start_gets_its_commands_over_rpc_too():
    calls, said = [], []
    n = multigpu.tell({"port": 2000, "clouds": "stock"}, 1, said.append, lambda h, p, c: calls.append(c) or True)
    assert calls == multigpu.console_commands({"clouds": "stock"}) and n == len(calls) == 4 and not said
    assert multigpu.tell({}, 1, said.append, lambda *a: None) == 0 and "answered 0 of" in said[0]
    assert multigpu.tell({}, 0, said.append, lambda *a: None) == 0 and len(said) == 1


def test_every_caller_of_load_world_names_its_server():
    """run.load_world must know the server to tell it (above): no caller of ours may leave it out."""
    import ast
    from pathlib import Path
    root, seen = Path(__file__).resolve().parents[1], 0
    for f in [*(root / "coupledcarla").rglob("*.py"), *(root / "tools").rglob("*.py")]:
        for node in ast.walk(ast.parse(f.read_text(encoding="utf-8"))):
            if not isinstance(node, ast.Call) or len(node.args) < 3:       # carla's own load_world takes a map name
                continue
            if getattr(node.func, "attr", getattr(node.func, "id", "")) != "load_world":
                continue
            seen += 1
            names = {k.arg for k in node.keywords}
            assert "server" in names or None in names, f"{f.relative_to(root)}:{node.lineno}"
    assert seen >= 9
