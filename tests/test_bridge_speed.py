"""The bridge's per-tick savings (CARLA 1.0 real time): traffic-light index, pose-only SUMO subscriptions until a
vehicle enters CARLA, light states from the bridge's own cache, controls in the tick's batch, and the side
connection's socket lookup. No CARLA, SUMO or traci needed: stand-ins replace what is missing."""
import importlib
import math
import os
import socket
import sys
import types

import pytest


class _Vec:
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x, self.y, self.z = x, y, z

    def __add__(self, o):
        return _Vec(self.x + o.x, self.y + o.y, self.z + o.z)

    def distance(self, o):
        return math.dist((self.x, self.y, self.z), (o.x, o.y, o.z))


class _Rot:
    def __init__(self, pitch=0.0, yaw=0.0, roll=0.0):
        self.pitch, self.yaw, self.roll = pitch, yaw, roll


class _Tf:
    def __init__(self, location=None, rotation=None):
        self.location, self.rotation = location or _Vec(), rotation or _Rot()


class _LS(int):
    NONE, Position, LowBeam, HighBeam, Brake, RightBlinker, LeftBlinker = 0, 1, 2, 4, 8, 16, 32
    Reverse, Fog, Interior, Special1, Special2, All = 64, 128, 256, 512, 1024, 0xFFFF


def _fake_carla():
    m = types.ModuleType("carla")
    m.Location = m.Vector3D = _Vec
    m.Rotation, m.Transform, m.VehicleLightState = _Rot, _Tf, _LS
    m.WalkerControl = lambda **kw: ("WalkerControl", kw)
    m.VehicleControl = lambda **kw: ("VehicleControl", kw)
    m.Color = lambda *a: a
    m.command = types.SimpleNamespace(
        ApplyTransform=lambda i, t: ("ApplyTransform", i), SetVehicleLightState=lambda i, ls: ("Lights", i, int(ls)),
        ApplyVehicleControl=lambda i, c: ("VehicleControl", i), ApplyWalkerControl=lambda i, c: ("WalkerControl", i))
    return m


@pytest.fixture
def mods(monkeypatch):
    """Imports the bridge, ai and side modules, with stand-ins for carla/traci/sumolib/lxml where missing, and
    forgets them afterwards so other tests import them afresh."""
    for name in ("carla", "traci", "sumolib", "lxml", "lxml.etree"):
        try:
            importlib.import_module(name)
        except ImportError:
            fake = _fake_carla() if name == "carla" else types.ModuleType(name)
            if name == "traci":
                fake.constants = types.SimpleNamespace(**{k: k for k in (
                    "VAR_TYPE", "VAR_VEHICLECLASS", "VAR_COLOR", "VAR_LENGTH", "VAR_WIDTH", "VAR_HEIGHT",
                    "VAR_POSITION3D", "VAR_ANGLE", "VAR_SLOPE", "VAR_SPEED", "VAR_SPEED_LAT", "VAR_SIGNALS",
                    "TL_CURRENT_PROGRAM", "TL_CURRENT_PHASE")})
                fake.TraCIException = type("TraCIException", (Exception,), {})
            monkeypatch.setitem(sys.modules, name, fake)
    ours = ("coupledcarla.bridge", "coupledcarla.ai", "coupledcarla.side", "coupledcarla.geo")

    def forget():
        # also off their parent package: a stale coupledcarla.geo attribute is what `from coupledcarla import geo`
        # returns, while `from .geo import ...` imports a fresh module, so a test patching the one missed the other
        # (test_clipfix's bike test called the real nearest_waypoint, which imports carla)
        for m in [m for m in sys.modules if m.startswith(ours)]:
            mod = sys.modules.pop(m)
            parent, _, child = m.rpartition(".")
            if getattr(sys.modules.get(parent), child, None) is mod:
                delattr(sys.modules[parent], child)
    forget()
    ns = types.SimpleNamespace(
        carla=sys.modules["carla"],
        ss=importlib.import_module("coupledcarla.bridge.sumo_integration.sumo_simulation"),
        cs=importlib.import_module("coupledcarla.bridge.sumo_integration.carla_simulation"),
        sync=importlib.import_module("coupledcarla.bridge.synchronization"),
        ai=importlib.import_module("coupledcarla.ai"),
        side=importlib.import_module("coupledcarla.side"))
    yield ns
    forget()


# -- traffic lights ---------------------------------------------------------------------------------------------

class _Logic:
    def __init__(self, program, states, params):
        self.programID, self._states, self._params = program, states, params

    def getPhases(self):
        return [types.SimpleNamespace(state=s) for s in self._states]

    def getParameters(self):
        return self._params


def _fake_traci_tls(programs, current):
    """programs: {tlid: [_Logic]}, current: {tlid: [program, phase]} (changed by the test between ticks)."""
    calls = {"getIDList": 0}

    def get_id_list():
        calls["getIDList"] += 1
        return list(programs)
    tl = types.SimpleNamespace(
        getIDList=get_id_list, getAllProgramLogics=lambda t: programs[t], subscribe=lambda *a: None,
        getProgram=lambda t: current[t][0], getPhase=lambda t: current[t][1],
        getSubscriptionResults=lambda t: {"prog": current[t][0], "phase": current[t][1]})
    consts = types.SimpleNamespace(TL_CURRENT_PROGRAM="prog", TL_CURRENT_PHASE="phase")
    return types.SimpleNamespace(trafficlight=tl, constants=consts), calls


def _old_state(mgr, landmark):
    """SumoTLManager.get_state as vendored from CARLA 0.9.16 (every light scanned per landmark)."""
    signals = set()
    for tlid, program in mgr._current_program.items():
        signals.update(mgr._tls[tlid][program].get_associated_signals(landmark))
    states = {mgr._tls[t][mgr._current_program[t]].states[mgr._current_phase[t]][i] for t, i in signals}
    return states.pop() if len(states) == 1 else ("r" if states else None)


def test_traffic_light_index_matches_the_old_scan(mods, monkeypatch):
    programs = {
        "A": [_Logic("0", ["GGrr", "yyrr", "rrGG"], {"linkSignalID:0": "L1", "linkSignalID:1": "L1",
                                                     "linkSignalID:2": "L2", "linkSignalID:3": "L2"})],
        "B": [_Logic("0", ["Gr", "rG"], {"linkSignalID:0": "L3", "linkSignalID:1": "L2"}),
              _Logic("night", ["oo"], {"linkSignalID:0": "L3", "linkSignalID:1": "L4"})],
    }
    current = {"A": ["0", 0], "B": ["0", 0]}
    fake, calls = _fake_traci_tls(programs, current)
    monkeypatch.setattr(mods.ss, "traci", fake)
    mgr = mods.ss.SumoTLManager()
    n_lists = calls["getIDList"]
    for phase_a, phase_b, prog_b in [(0, 0, "0"), (1, 1, "0"), (2, 1, "0"), (2, 0, "night"), (0, 0, "0")]:
        current["A"][1], current["B"] = phase_a, [prog_b, phase_b]
        mgr.tick()
        logic = {t: next(x for x in programs[t] if x.programID == p[0]) for t, p in current.items()}
        assert mgr.get_all_landmarks() == {lm for x in logic.values() for lm in x._params.values()}
        for lm in ("L1", "L2", "L3", "L4", "nope"):
            assert mgr.get_state(lm) == _old_state(mgr, lm), (lm, current)
    assert calls["getIDList"] == n_lists       # no round trip per tick for the list of lights


# -- level of detail: pose-only subscriptions -------------------------------------------------------------------

class _FakeSumo:
    def __init__(self, carla):
        self.carla, self.pos, self.subs, self.speed = carla, {}, {}, {}
        self.spawned_actors, self.destroyed_actors = set(), set()
        self.calls = []

    def tick(self):
        pass

    def subscribe(self, i):
        self.subs[i] = "full"
        self.calls.append(("full", i))

    def subscribe_pose(self, i):
        self.subs[i] = "full" if self.subs.get(i) == "full" else "pose"   # SUMO adds to a subscription
        self.calls.append(("pose", i))

    def unsubscribe(self, i):
        self.subs.pop(i, None)

    def _tf(self, i):
        c = self.carla
        return c.Transform(c.Location(*self.pos[i], 0.0), c.Rotation(0.0, 90.0, 0.0))

    def get_pose(self, i):
        assert i in self.subs
        return self._tf(i), self.carla.Vector3D(2.0, 0.0, 0.0)

    def get_actor(self, i):
        assert self.subs.get(i) == "full", "get_actor needs the full subscription"
        return types.SimpleNamespace(transform=self._tf(i), extent=self.carla.Vector3D(2.0, 1.0, 0.8), signals=8,
                                     type_id="car", color=(1, 2, 3), speed=self.speed.get(i, 0.0))


class _FakeCarlaSim:
    def __init__(self):
        self.next_id, self.alive, self.synced, self.followed = 100, set(), [], []
        self.spawned_actors, self.destroyed_actors, self.traffic_light_ids = set(), set(), set()
        self._physics, self.step_length = set(), 0.02

    def spawn_actor(self, bp, tf):
        self.next_id += 1
        self.alive.add(self.next_id)
        return self.next_id

    def destroy_actor(self, i):
        self.alive.discard(i)

    def current_lights(self, i):
        return 0

    def synchronize_vehicle(self, i, tf, lights=None):
        self.synced.append((i, lights))

    def place_vehicle(self, i, tf, lights=None):
        self._physics.discard(i)
        self.synchronize_vehicle(i, tf, lights)

    def follow_vehicle(self, i, tf, speed, yaw_rate, length, lights=None):
        self._physics.add(i)
        self.followed.append((i, speed))

    def tick(self):
        pass


def _sync(mods, sumo, carla_sim, centre):
    s = object.__new__(mods.sync.SimulationSynchronization)
    s.sumo, s.carla, s.tls_manager = sumo, carla_sim, "none"
    s.sync_vehicle_color, s.sync_vehicle_lights = False, True
    s.focus, s.radius = (lambda: [centre]), 100.0
    s._sumo_live, s._lod_tick, s._common_landmarks = set(), 0, None
    s.sumo2carla_ids, s.carla2sumo_ids = {}, {}
    s.animate_radius, s.velocity, s.poses, s._prev_yaw = 0.0, {}, {}, {}
    s.adopted, s.arrived_adopted = {}, set()
    s.laps = lambda name: None
    return s


def test_vehicles_far_away_are_subscribed_to_their_pose_only(mods, monkeypatch):
    c = mods.carla
    monkeypatch.setattr(mods.sync.BridgeHelper, "offset", (0.0, 0.0))
    monkeypatch.setattr(mods.sync.BridgeHelper, "get_carla_blueprint", staticmethod(lambda a, *_a: "bp"))
    sumo, carla_sim = _FakeSumo(c), _FakeCarlaSim()
    s = _sync(mods, sumo, carla_sim, c.Location(0.0, 0.0, 0.0))
    sumo.pos = {"near": (50.0, 0.0), "far": (500.0, 0.0)}
    sumo.spawned_actors = {"near", "far"}
    s.tick()
    assert sumo.subs == {"near": "full", "far": "pose"}
    assert set(s.sumo2carla_ids) == {"near"} and len(carla_sim.synced) == 1
    sumo.spawned_actors = set()
    sumo.pos["near"], sumo.pos["far"] = (400.0, 0.0), (20.0, 0.0)      # they swap; checked every fifth tick
    for _ in range(4):
        s.tick()
    assert set(s.sumo2carla_ids) == {"far"}
    assert sumo.subs == {"near": "pose", "far": "full"}
    assert len(carla_sim.alive) == 1


def test_near_vehicles_follow_with_physics_and_speeds_reach_carla(mods, monkeypatch):
    """Within animate_radius a SUMO vehicle is moved with physics on (wheels, pedalling; bridge/animate.py), farther
    away placed as before; every vehicle's SUMO speed is in sync.velocity (CARLA reads 0 m/s for a placed one)."""
    c = mods.carla
    monkeypatch.setattr(mods.sync.BridgeHelper, "offset", (0.0, 0.0))
    monkeypatch.setattr(mods.sync.BridgeHelper, "get_carla_blueprint", staticmethod(lambda a, *_a: "bp"))
    sumo, carla_sim = _FakeSumo(c), _FakeCarlaSim()
    s = _sync(mods, sumo, carla_sim, c.Location(0.0, 0.0, 0.0))
    s.animate_radius = 40.0
    sumo.pos = {"near": (20.0, 0.0), "mid": (80.0, 0.0)}
    sumo.speed = {"near": 5.0, "mid": 10.0}
    sumo.spawned_actors = {"near", "mid"}
    s.tick()
    ids = s.sumo2carla_ids
    assert [i for i, _ in carla_sim.followed] == [ids["near"]] and [i for i, _ in carla_sim.synced] == [ids["mid"]]
    assert math.hypot(*s.velocity[ids["mid"]]) == pytest.approx(10.0)
    assert s.poses[ids["near"]][3] == 5.0


def test_vehicles_touching_in_sumo_are_placed_not_pushed(mods, monkeypatch):
    """Two SUMO vehicles whose bodies overlap (a SUMO collision) would push each other round with physics on."""
    c = mods.carla
    monkeypatch.setattr(mods.sync.BridgeHelper, "offset", (0.0, 0.0))
    monkeypatch.setattr(mods.sync.BridgeHelper, "get_carla_blueprint", staticmethod(lambda a, *_a: "bp"))
    sumo, carla_sim = _FakeSumo(c), _FakeCarlaSim()
    s = _sync(mods, sumo, carla_sim, c.Location(0.0, 0.0, 0.0))
    s.animate_radius = 40.0
    sumo.pos = {"a": (10.0, 0.0), "b": (10.0, 1.0), "c": (25.0, 0.0)}     # a and b side by side, 1 m apart
    sumo.spawned_actors = {"a", "b", "c"}
    s.tick()                                   # no poses yet: all followed
    carla_sim.followed, carla_sim.synced = [], []
    sumo.spawned_actors = set()
    s.tick()
    ids = s.sumo2carla_ids
    assert {i for i, _ in carla_sim.followed} == {ids["c"]}
    assert {i for i, _ in carla_sim.synced} == {ids["a"], ids["b"]}


def test_adopted_car_is_driven_by_sumo_never_twinned_or_destroyed(mods, monkeypatch):
    c = mods.carla
    monkeypatch.setattr(mods.sync.BridgeHelper, "offset", (0.0, 0.0))
    sumo, carla_sim = _FakeSumo(c), _FakeCarlaSim()
    s = _sync(mods, sumo, carla_sim, c.Location(0.0, 0.0, 0.0))
    s.animate_radius = 40.0
    s.adopt("ego_driver", 7)
    carla_sim.spawned_actors = {7}                   # the participant's car appears in CARLA: no SUMO twin
    sumo.spawn_actor = lambda *a: pytest.fail("a SUMO twin for an adopted car")
    s.tick()
    assert s.carla2sumo_ids == {} and "ego_driver" not in s.sumo2carla_ids     # not inserted in SUMO yet
    carla_sim.spawned_actors = set()
    sumo.pos, sumo.spawned_actors = {"ego_driver": (300.0, 0.0)}, {"ego_driver"}     # far from the focus
    s.tick()
    assert s.sumo2carla_ids == {"ego_driver": 7} and carla_sim.followed[-1][0] == 7   # always followed
    sumo.spawned_actors, sumo.destroyed_actors = set(), {"ego_driver"}             # its route ended
    carla_sim.destroy_actor = lambda i: pytest.fail("the participant's car destroyed")
    s.tick()
    assert s.arrived_adopted == {"ego_driver"} and "ego_driver" not in s.sumo2carla_ids


# -- CARLA side: light cache and the command queue ----------------------------------------------------------------

def test_lights_asked_once_then_from_the_cache(mods):
    asked = []
    actor = types.SimpleNamespace(get_light_state=lambda: asked.append(1) or mods.carla.VehicleLightState.Position)
    sim = object.__new__(mods.cs.CarlaSimulation)
    sim.world = types.SimpleNamespace(get_actor=lambda i: actor)
    sim._pending, sim._lights = [], {}
    first = sim.current_lights(7)
    assert int(first) == int(mods.carla.VehicleLightState.Position) and sim.current_lights(7) == first
    assert len(asked) == 1
    sim.synchronize_vehicle(7, mods.carla.Transform(), mods.carla.VehicleLightState.Brake)
    assert int(sim.current_lights(7)) == int(mods.carla.VehicleLightState.Brake) and len(asked) == 1
    sim.queue("control")
    assert sim._pending[-1] == "control" and len(sim._pending) == 3    # transform, lights, control: one batch


def test_path_walker_control_goes_through_apply(mods):
    sent = []
    walker = types.SimpleNamespace(apply_control=lambda c: sent.append(("direct", c)),
                                   get_location=lambda: mods.carla.Location(0.0, 0.0, 0.0))
    pw = mods.ai.PathWalker(walker, [mods.carla.Location(10.0, 0.0, 0.0)], speed=1.2)
    pw.apply = lambda c: sent.append(("queued", c))
    pw.step(1.0)
    assert sent and all(kind == "queued" for kind, _ in sent)


# -- the side connection's socket lookup --------------------------------------------------------------------------

@pytest.mark.skipif(os.name == "nt", reason="lists file descriptors (POSIX)")
def test_rpc_sockets_finds_the_connection_and_leaves_it_open(mods):
    srv = socket.socket()
    srv.bind(("127.0.0.1", 0))
    srv.listen(1)
    port = srv.getsockname()[1]
    cli = socket.create_connection(("127.0.0.1", port))
    peer, _ = srv.accept()
    try:
        found = mods.side._rpc_sockets(port)
        assert cli.fileno() in found and peer.fileno() not in found
        found[cli.fileno()].setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        mods.side._detach_all(found)
        assert cli.getsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY)
        cli.sendall(b"still open")
        assert peer.recv(32) == b"still open"
    finally:
        cli.close()
        peer.close()
        srv.close()



# -- vehicle sizes for the walkers ------------------------------------------------------------------------------

def test_poses_carry_the_carla_models_size_when_larger(mods):
    # 2026-12-02, Shibuya: SUMO's car6670 drawn as CARLA's Carlacola truck; walkers kept off the car's discs and
    # walked through the truck's front (clip check: walkers inside car 11088)
    me = mods.sync.model_extent
    assert me(2.25, 0.9, None) == (2.25, 0.9)                     # model not known yet: SUMO's
    assert me(2.25, 0.9, (2.7, 1.3)) == (2.7, 1.3)                # a bigger model: its size
    assert me(2.25, 0.9, (1.9, 0.8)) == (2.25, 0.9)               # a smaller one: SUMO's
    assert me(2.25, 0.9, (40.0, 0.9)) == (4.5, 0.9)               # an odd bounding box: at most twice SUMO's


def test_a_standing_followed_vehicle_is_placed_so_no_crowd_shoves_it(mods, monkeypatch):
    # a truck standing in Shibuya's scramble box with physics on swung 0.9 m and 15 deg among the crowd (2026-12-03)
    cs, c = mods.cs, mods.carla
    cmd = c.command
    monkeypatch.setattr(cmd, "SetSimulatePhysics", lambda i, on: ("physics", i, on), raising=False)
    monkeypatch.setattr(cmd, "ApplyTargetVelocity", lambda i, v: ("velocity", i), raising=False)
    lifts = []
    monkeypatch.setattr(cs, "_lifted", lambda tf, dz=0.15: lifts.append(dz) or tf)
    sim = object.__new__(cs.CarlaSimulation)
    sim._pending, sim._physics, sim._teleports, sim._unstable, sim._glide = [], set(), {}, {}, {}
    sim._still, sim._snapped_still, sim._lights, sim.snapshot = {}, set(), {}, None
    sim.road_z = lambda *a: None
    placed = []

    def place(i, tf, lights=None):
        placed.append(i)
        sim._physics.discard(i)
    sim.place_vehicle = place
    tf = c.Transform(c.Location(1.0, 2.0, 0.0), c.Rotation(yaw=10.0))
    sim.tick_frame = 0
    sim.follow_vehicle(5, tf, 3.0, 0.0, 4.5)                                   # driving: physics on
    assert 5 in sim._physics and not placed
    for f in range(1, 31):
        sim.tick_frame = f
        sim.follow_vehicle(5, tf, 0.0, 0.0, 4.5)
    from coupledcarla.bridge import animate
    assert len(placed) == 30 - animate.STILL_TICKS and 5 not in sim._physics    # standing a while: placed
    assert set(lifts) == {0.15}                         # moved with physics before (no snapshot here: each tick)
    sim.tick_frame = 31
    sim.follow_vehicle(5, tf, 3.0, 0.0, 4.5)                                   # pulls away: physics again,
    assert 5 in sim._physics and lifts[-1] == 0.02 and 5 not in sim._still     # without a drop

    # 2026-12-05, twin_shibuya: the taxi stood at the red, placed for its unstable pause; when the pause ran out it got
    # physics back for STILL_TICKS, dropped 0.73 m and rocked 0.5 s, and the clip took that for pulling away
    placed.clear(), lifts.clear()
    sim._physics.discard(5)
    sim._still.clear(), sim._snapped_still.clear()
    sim._unstable[5] = 40
    for f in range(32, 60):
        sim.tick_frame = f
        sim.follow_vehicle(5, tf, 0.0, 0.0, 4.5)
    assert len(placed) == 28 and not lifts and 5 not in sim._physics            # placed through and after the pause
    sim.tick_frame = 60
    sim.follow_vehicle(5, tf, 3.0, 0.0, 4.5)
    assert 5 in sim._physics and lifts == [0.02]                                # pulls away without a drop
    # a standing car that is animated only now (the participant came near) is placed too, not dropped
    placed.clear(), lifts.clear()
    sim.tick_frame = 61
    sim.follow_vehicle(6, tf, 0.0, 0.0, 4.5)
    assert placed == [6] and not lifts and 6 not in sim._physics


def test_a_vehicle_placed_on_its_pose_gets_physics_without_a_drop(mods, monkeypatch):
    # 2026-12-12, eindhoven_rush_hour: buses placed at the station's stops got physics as the filmed car came within
    # the animate radius, were set 0.15 m up and dropped onto their suspension, in view, one after another
    cs, c = mods.cs, mods.carla
    cmd = c.command
    monkeypatch.setattr(cmd, "SetSimulatePhysics", lambda i, on: ("physics", i, on), raising=False)
    monkeypatch.setattr(cmd, "ApplyTargetVelocity", lambda i, v: ("velocity", i), raising=False)
    lifts = []
    monkeypatch.setattr(cs, "_lifted", lambda tf, dz=0.15: lifts.append(dz) or tf)
    sim = object.__new__(cs.CarlaSimulation)
    sim._pending, sim._physics, sim._teleports, sim._unstable, sim._glide = [], set(), {}, {}, {}
    sim._still, sim._snapped_still, sim._lights, sim.snapshot, sim._shown = {}, set(), {}, None, {}
    sim.road_z = lambda *a: None
    tf = c.Transform(c.Location(1.0, 2.0, 0.0), c.Rotation(yaw=10.0))
    for f in range(5):                                       # out of the animate radius: placed on its pose
        sim.tick_frame = f
        sim.place_vehicle(7, tf)
    sim.tick_frame = 5
    sim.follow_vehicle(7, tf, 4.0, 0.0, 12.0)                # comes within reach, moving: physics on, on the road
    from coupledcarla.bridge import animate
    assert 7 in sim._physics and lifts == [animate.SETTLE_LIFT_M]
    sim.tick_frame = 6
    sim.follow_vehicle(8, tf, 4.0, 0.0, 12.0)                # never shown on its pose (just spawned): the usual lift
    assert lifts[-1] == animate.FIRST_LIFT_M
    sim._physics.discard(7)                                  # placed long ago, not since: the usual lift too
    sim.tick_frame = 6 + animate.SHOWN_TICKS + 1
    sim.follow_vehicle(7, tf, 4.0, 0.0, 12.0)
    assert lifts[-1] == animate.FIRST_LIFT_M


def test_a_vehicle_removed_with_traci_counts_as_arrived(mods, monkeypatch):
    # 2026-12-05, twin_shibuya: traci.vehicle.remove never shows in SUMO's arrived list; the truck and the bus the SUMO
    # driver cleared off its insertion spot kept their CARLA actors, standing on the taxi for the whole trial
    steps = iter([
        dict(dep=["a", "b", "c"], arr=[], live=["a", "b", "c"]),
        dict(dep=[], arr=["c"], live=["a", "b"]),         # c arrives
        dict(dep=[], arr=[], live=["b"]),                 # a taken off with traci.vehicle.remove
        dict(dep=["d"], arr=[], live=["b", "d"]),
    ])
    cur = {}
    fake = types.SimpleNamespace(
        simulationStep=lambda: cur.update(next(steps)),
        simulation=types.SimpleNamespace(getDepartedIDList=lambda: cur["dep"], getArrivedIDList=lambda: cur["arr"]),
        vehicle=types.SimpleNamespace(getIDList=lambda: cur["live"]))
    monkeypatch.setattr(mods.ss, "traci", fake)
    sim = object.__new__(mods.ss.SumoSimulation)
    sim.traffic_light_manager = types.SimpleNamespace(tick=lambda: None)
    got = []
    for _ in range(4):
        sim.tick()
        got.append((sim.spawned_actors, sim.destroyed_actors))
    assert got == [({"a", "b", "c"}, set()), (set(), {"c"}), (set(), {"a"}), ({"d"}, set())]


def test_a_declared_programmes_param_is_not_a_link(mods, monkeypatch):
    # signalprogrammes.py marks a declared programme with <param key="declared">: the bridge read every tlLogic param
    # as "linkSignalID:<index>" and stopped the trial with an IndexError (2026-12-05, Shibuya twin)
    programs = {"A": [_Logic("0", ["GGrr", "rrrr"], {"linkSignalID:0": "L1", "linkSignalID:2": "L2",
                                                     "declared": "shibuya_scramble"})]}
    fake, _calls = _fake_traci_tls(programs, {"A": ["0", 0]})
    monkeypatch.setattr(mods.ss, "traci", fake)
    mgr = mods.ss.SumoTLManager()
    assert mgr.get_all_landmarks() == {"L1", "L2"}


def test_a_route_ending_in_sight_is_driven_on_out_of_sight(mods, monkeypatch):
    # twin_shibuya_scramble 2026-12-05: a Kia's random trip ended at a 1.8 m edge 40 m from the camera and it vanished
    # there (clip QA: jump); half the trips end where the road goes on. Its route is lengthened, straight on where it
    # can, until it ends out of sight
    ends = {"A": (-40.0, 0.0), "B": (10.0, 0.0), "C": (50.0, 0.0), "D": (10.0, -80.0), "E": (110.0, 0.0),
            "F": (300.0, 0.0), "G": (20.0, 0.0)}
    lengths = {"A": 50.0, "B": 2.0, "C": 40.0, "D": 80.0, "E": 60.0, "F": 50.0, "G": 10.0}
    links = {"B": [("C_0", "s"), ("D_0", "r"), ("B_0", "t")], "C": [("E_0", "s")], "E": [("F_0", "s")]}
    routes = {"car1": ["A", "B"], "car2": ["E", "F"], "bus1": ["A", "B"], "ego": ["A", "B"], "car3": ["A", "B"],
              "car4": ["A", "G"]}
    left = {"car1": 15.0, "car2": 10.0, "bus1": 15.0, "ego": 15.0, "car3": 120.0, "car4": 12.0}
    set_routes = {}
    exc = sys.modules["traci"].TraCIException if hasattr(sys.modules["traci"], "TraCIException") else Exception

    def set_route(v, r):
        if v == "car4":
            raise exc("no connection")
        set_routes[v] = r
    fake = types.ModuleType("traci")
    fake.TraCIException = exc
    fake.lane = types.SimpleNamespace(getLength=lambda lane: lengths[lane.rsplit("_", 1)[0]],
                                      getLinks=lambda lane: [(to, 1, 1, 0, ":j", "G", d, 5.0)
                                                             for to, d in links.get(lane.rsplit("_", 1)[0], [])])
    fake.edge = types.SimpleNamespace(getLaneNumber=lambda e: 1)
    fake.simulation = types.SimpleNamespace(convert2D=lambda e, pos: (ends[e][0], -ends[e][1]))
    fake.vehicle = types.SimpleNamespace(
        getRoute=lambda v: tuple(routes[v]), getRouteIndex=lambda v: 0, getSpeed=lambda v: 5.0,
        getDrivingDistance=lambda v, e, p: left[v], getVehicleClass=lambda v: "bus" if v == "bus1" else "passenger",
        getStops=lambda v: (), setRoute=set_route)
    monkeypatch.setitem(sys.modules, "traci", fake)
    monkeypatch.setattr(mods.sync.BridgeHelper, "offset", (0.0, 0.0), raising=False)
    sync = object.__new__(mods.sync.SimulationSynchronization)
    sync.depart_hide_m = 60.0
    sync.focus = lambda: [types.SimpleNamespace(x=0.0, y=0.0)]
    sync.sumo2carla_ids = {v: i for i, v in enumerate(routes)}
    sync.adopted = {"ego": 99}
    for _ in range(sync.ARRIVE_EVERY):
        sync._extend_arrivals_in_sight()
    assert set_routes == {"car1": ["A", "B", "C", "E"]}        # straight on, until its end is out of sight
    assert sync.arrivals_moved == 1
    # a film camera's picture counts too (arrive_block), and each vehicle is lengthened once
    set_routes.clear()
    routes["car2"] = ["C", "E"]
    sync.arrive_block = lambda x, y: x > 100.0
    for _ in range(sync.ARRIVE_EVERY):
        sync._extend_arrivals_in_sight()
    assert set_routes == {"car2": ["C", "E", "F"]}


def test_a_placed_vehicle_changes_height_gradually():
    # 2026-12-12, eindhoven_rush_hour: SUMO's net heights step at junctions (0.47 m onto :351_2_0) and a car switching
    # to CARLA's road height hopped 6 cm while standing at a light, in view
    from coupledcarla.bridge import animate
    assert animate.placed_z(None, (0.0, 0.0, 5.0)) == 5.0
    assert animate.placed_z((0.0, 0.0, 4.50), (0.0, 0.0, 4.56)) == pytest.approx(4.51)          # standing: 1 cm a tick
    # a SUMO height step of 0.47 m: caught up over CATCH_TICKS, not in one tick (tokyo_shibuya 2026-12-13: 0.34 m)
    assert animate.placed_z((0.0, 0.0, 5.38), (0.1, 0.0, 5.85)) == pytest.approx(5.38 + max(0.01 + 0.15 * 0.1, 0.47 / animate.CATCH_TICKS))
    assert animate.placed_z((0.0, 0.0, 5.38), (0.0, 0.0, 6.38)) == pytest.approx(5.38 + 1.0 / animate.CATCH_TICKS)
    assert animate.placed_z((0.0, 0.0, 5.38), (0.1, 0.0, 10.9)) == 10.9                         # another level: at once
    assert animate.placed_z((0.0, 0.0, 5.0), (0.3, 0.0, 5.2)) == pytest.approx(5.0 + 0.01 + 0.15 * 0.3)
    assert animate.placed_z((0.0, 0.0, 5.0), (0.3, 0.0, 5.03)) == pytest.approx(5.03)            # a slope: kept


def test_physics_starts_from_the_pose_shown(mods, monkeypatch):
    # 2026-12-12, eindhoven_rush_hour: a bus placed on its pose got physics at the target pose, 0.11 m on and 0.10 m
    # up from where it was shown, and dropped back in view
    cs, c = mods.cs, mods.carla
    cmd = c.command
    monkeypatch.setattr(cmd, "SetSimulatePhysics", lambda i, on: ("physics", i, on), raising=False)
    monkeypatch.setattr(cmd, "ApplyTargetVelocity", lambda i, v: ("velocity", i), raising=False)
    starts = []
    monkeypatch.setattr(cs, "_lifted", lambda tf, dz=0.15: starts.append((tf.location.x, tf.location.z, dz)) or tf)

    class _Snap:
        def find(self, i):
            return self

        def get_transform(self):
            return c.Transform(c.Location(0.9, 0.0, 4.70), c.Rotation(yaw=0.0))
    sim = object.__new__(cs.CarlaSimulation)
    sim._pending, sim._physics, sim._teleports, sim._unstable, sim._glide = [], set(), {}, {}, {}
    sim._still, sim._snapped_still, sim._lights, sim.snapshot = {}, set(), {}, _Snap()
    sim.road_z = lambda *a: None
    sim._shown, sim.tick_frame = {7: 10}, 11
    sim.follow_vehicle(7, c.Transform(c.Location(1.0, 0.0, 4.80), c.Rotation(yaw=0.0)), 4.0, 0.0, 10.0)
    assert starts == [(pytest.approx(0.9), pytest.approx(4.70), 0.02)]


def test_a_placed_vehicle_takes_carla_s_road_height_only_near_sumo_s(mods):
    # 2026-12-13, eindhoven_rush_hour: bikes placed on a cycle path between two roads 3.2 m apart in height took one
    # road's height, then the other's, every 3 s; a road 5 cm off SUMO's height is still taken (the 6 cm hop)
    cs, c = mods.cs, mods.carla
    sent = []
    sim = object.__new__(cs.CarlaSimulation)
    sim._pending, sim._physics, sim._glide, sim._lights, sim.snapshot = [], set(), {}, {}, None
    sim.synchronize_vehicle = lambda i, tf, lights=None: sent.append(tf.location.z) or True
    for road in (5.70, 2.55):
        sim.road_z = lambda *a, z=road: z
        sim.place_vehicle(1, c.Transform(c.Location(0.0, 0.0, 2.50), c.Rotation(yaw=0.0)))
    assert sent == [pytest.approx(2.50), pytest.approx(2.51)]       # 5.7 m left; 2.55 reached at 1 cm a tick


def test_bridge_view_focus_brings_far_vehicles_in(mods):
    """A drone camera's ground (view_focus) brings SUMO vehicles far from the participants into CARLA."""
    NS = types.SimpleNamespace
    S = mods.sync.SimulationSynchronization
    sync = S.__new__(S)
    sync.radius, sync.view_radius = 250.0, 200.0
    sync.view_focus = lambda: [NS(x=600.0, y=0.0)]
    centres = [NS(x=0.0, y=0.0)]
    views = sync._views()
    assert sync._near_far(NS(x=650.0, y=0.0), centres, views) == (True, False)
    assert sync._near_far(NS(x=650.0, y=0.0), centres, []) == (False, True)
    assert sync._near_far(NS(x=840.0, y=0.0), centres, views) == (False, True)
    assert sync._near_far(NS(x=100.0, y=0.0), centres, views) == (True, False)
    sync.view_focus = None
    assert sync._views() == []


def test_view_vehicles_are_capped(mods):
    """drones.view.max_vehicles: the views bring at most that many SUMO actors into CARLA."""
    S = mods.sync.SimulationSynchronization
    sync = S.__new__(S)
    sync.sumo2carla_ids = {"a": 1, "b": 2, "c": 3}
    sync.view_max, sync._view_ids = 2, {"a", "b", "gone"}
    assert sync._view_full()                   # a and b count; gone left CARLA
    sync.view_max = 3
    assert not sync._view_full()
    sync.view_max = 0
    assert not sync._view_full()


def test_a_glide_up_a_steep_street_keeps_up_without_steps():
    # kigali_hills 2026-12-13: a car gliding back onto its pose up a 14 % street fell behind its rising target at 1 cm
    # a tick and caught up 0.2 m at a time, every 0.5 s, in view
    from coupledcarla.bridge import animate
    shown = (0.0, 0.0, 0.0, 0.0)
    worst = 0.0
    for i in range(1, 150):
        target = (0.5 + 0.125 * i, 0.0, 0.14 * (0.5 + 0.125 * i) - 0.1, 0.0)    # 6 m/s up 14 %, 0.5 m and 0.1 m off
        pose, done = animate.glide(shown, target)
        worst = max(worst, abs(pose[2] - shown[2]))
        shown = pose
        if done:
            break
    assert done and worst < 0.06


def test_road_height_between_checks_follows_sumos_slope(mods, monkeypatch):
    # tokyo_shibuya 2026-12-13: the road height under a car was kept for CHECK_TICKS; down an 18 deg ramp the car
    # moved 0.8 m meanwhile, and its target became a saw tooth it followed in 0.3 m steps every 0.1 s
    from coupledcarla import levels
    cs = mods.cs
    monkeypatch.setattr(mods.carla, "LaneType", types.SimpleNamespace(Driving=1, Any=0), raising=False)
    sim = object.__new__(cs.CarlaSimulation)
    sim.check_level, sim._road_z, sim._lane_heights = True, {}, {}
    asked = []

    class Map:
        def get_waypoint(self, loc, project_to_road=True, lane_type=None):
            asked.append(loc.z)
            return types.SimpleNamespace(transform=types.SimpleNamespace(
                location=types.SimpleNamespace(x=loc.x, y=loc.y, z=loc.z + 0.05)))     # 5 cm above SUMO's
    sim._cmap = Map()

    def tf(x, z):
        return types.SimpleNamespace(location=types.SimpleNamespace(x=x, y=0.0, z=z))
    assert sim.road_z(1, tf(0.0, 10.0), 0) == pytest.approx(10.05)
    for k in range(1, levels.CHECK_TICKS):
        assert sim.road_z(1, tf(0.16 * k, 10.0 - 0.05 * k), k) == pytest.approx(10.05 - 0.05 * k)
    assert len(asked) == 1
    # SUMO's height steps 1 m at a junction (netconvert's): CARLA is asked again, not the step carried along
    assert sim.road_z(1, tf(0.8, 11.0), 1) == pytest.approx(11.05)
    assert len(asked) == 2


def test_a_vehicle_leaving_physics_turns_its_pitch_and_roll_gradually(mods, monkeypatch):
    # kigali_hills 2026-12-13: a car put from physics onto its SUMO pose on a steep junction snapped from 5 to 16 deg
    # pitch and -1 to -11 deg roll in one tick, in view
    cs, c = mods.cs, mods.carla
    from coupledcarla.bridge import animate
    monkeypatch.setattr(c.command, "SetSimulatePhysics", lambda i, on: ("physics", i, on), raising=False)
    sent = []
    shown = c.Transform(c.Location(0.0, 0.0, 1.0), c.Rotation(pitch=5.0, yaw=0.0, roll=-1.0))
    sim = object.__new__(cs.CarlaSimulation)
    sim._pending, sim._physics, sim._glide, sim._lights = [], {1}, {}, {}
    sim.snapshot = types.SimpleNamespace(find=lambda i: types.SimpleNamespace(get_transform=lambda: shown))
    sim.road_z = lambda *a: None
    sim.synchronize_vehicle = lambda i, tf, lights=None: sent.append((tf.rotation.pitch, tf.rotation.roll)) or True
    target = c.Transform(c.Location(0.1, 0.0, 1.0), c.Rotation(pitch=16.0, yaw=0.0, roll=-11.0))
    for _ in range(6):
        sim.place_vehicle(1, target)
    assert sent[0] == (pytest.approx(5.0 + animate.GLIDE_DEG), pytest.approx(-1.0 - animate.GLIDE_DEG))
    assert sent[-1] == (pytest.approx(16.0), pytest.approx(-11.0)) and 1 not in sim._glide


def test_a_car_stopping_where_two_roads_overlap_stays_on_the_upper_one(mods, monkeypatch):
    """eindhoven_rush_hour 2026-12-25: the road shown lay 16 cm over the car's lane: placed, it sank to the lane's
    height, and physics threw it up 0.11 m in one tick as it drove on."""
    cs, c = mods.cs, mods.carla
    monkeypatch.setattr(c.command, "SetSimulatePhysics", lambda i, on: ("physics", i, on), raising=False)
    sent, asked = [], []
    shown = c.Transform(c.Location(0.0, 0.0, 4.64), c.Rotation(yaw=0.0))
    top = [4.64]

    def cast_ray(p, q):
        asked.append(p.x)
        return [types.SimpleNamespace(location=c.Location(p.x, p.y, z), label="Roads") for z in (top[0], 4.48)]

    def sim_():
        sim = object.__new__(cs.CarlaSimulation)
        sim._pending, sim._physics, sim._glide, sim._lights = [], {1}, {}, {}
        sim.snapshot = types.SimpleNamespace(find=lambda i: types.SimpleNamespace(get_transform=lambda: shown))
        sim.world = types.SimpleNamespace(cast_ray=cast_ray)
        sim.road_z = lambda *a: 4.48                                        # the lower road's lane
        sim.synchronize_vehicle = lambda i, tf, lights=None: sent.append(tf.location.z) or True
        return sim
    target = c.Transform(c.Location(0.0, 0.0, 4.48), c.Rotation(yaw=0.0))
    sim = sim_()
    for _ in range(60):
        sim.place_vehicle(1, target)
    assert all(z == pytest.approx(4.64) for z in sent) and len(asked) == 4      # looked at once, not every tick
    sim.place_vehicle(2, target)                                               # placed all along: as before
    assert sent[-1] == pytest.approx(4.48) and len(asked) == 4
    top[0] = 5.48                                                              # a deck above: not lifted onto it
    sim = sim_()
    assert sim.surface_lift.__func__ and sim.place_vehicle(1, target) and sim._seated[1][2] == 0.0


def test_a_car_placed_all_along_is_seated_as_it_stops(mods, monkeypatch):
    """eindhoven_rush_hour 2026-12-25 (c14): a car never driven with physics stopped 0.14 m in the upper of two roads;
    physics threw it up as it drove on. A fast one is not looked at."""
    cs, c = mods.cs, mods.carla
    from coupledcarla.bridge import animate
    sent, asked = [], []

    def cast_ray(p, q):
        asked.append(p.x)
        return [types.SimpleNamespace(location=c.Location(p.x, p.y, z), label="Roads") for z in (4.55, 4.41)]
    sim = object.__new__(cs.CarlaSimulation)
    sim._pending, sim._physics, sim._glide, sim._lights, sim.step_length = [], set(), {}, {}, 0.02
    sim.snapshot, sim.world = None, types.SimpleNamespace(cast_ray=cast_ray)
    sim.road_z = lambda *a: 4.41
    sim.synchronize_vehicle = lambda i, tf, lights=None: sent.append(tf.location.z) or True
    x, v = 0.0, 12.0
    for k in range(400):
        sim.place_vehicle(1, c.Transform(c.Location(x, 0.0, 4.41), c.Rotation(yaw=0.0)))
        if v > cs.SEAT_MPS[0]:
            assert not asked and sent[-1] == pytest.approx(4.41)
        x, v = x + v * 0.02, max(0.0, v - 0.06)
    assert sent[-1] == pytest.approx(4.55) and len(asked) <= 12
    lim = animate.height_step(0.14, cs.SEAT_MPS[0] * 0.02, animate.GLIDE_DZ_M, animate.PLACED_GRADE)
    assert max(abs(b - a) for a, b in zip(sent, sent[1:])) <= lim + 1e-6 < 0.03                # eased up, no hop
    n = len(asked)
    for k in range(200):                                                # and off again: not looked at once it is fast
        x, v = x + v * 0.02, v + 0.1
        sim.place_vehicle(1, c.Transform(c.Location(x, 0.0, 4.41), c.Rotation(yaw=0.0)))
    assert 1 not in sim._seated and len(asked) - n <= 4 * 18


def test_a_server_that_is_gone_is_not_asked_actor_by_actor(mods):
    """lin5080 2026-12-23: the kernel killed the server for its memory; the trial then waited 120 s for each of its
    actors and held the machine's lock for hours."""
    NS, asked, closed = types.SimpleNamespace, [], []

    def gone(*_a):
        asked.append("batch")
        raise RuntimeError("time-out of 120000ms while waiting for the simulator, make sure the simulator is ready")

    def world(*_a):
        raise RuntimeError("time-out of 120000ms while waiting for the simulator")
    mods.carla.command.DestroyActor = lambda i: i
    sim = NS(client=NS(apply_batch_sync=gone, set_timeout=lambda s: asked.append(s)), destroy_actor=asked.append,
             close=world, world=NS(get_settings=world))
    sumo = NS(wait_step=lambda: None, destroy_actor=closed.append, close=lambda: closed.append("sumo"))
    s = _sync(mods, sumo, sim, None)
    s.sumo2carla_ids, s.carla2sumo_ids = {"a": 1, "b": 2}, {7: "ego"}
    s.close()
    assert asked == ["batch", 1.0] and closed == ["ego", "sumo"]
    # a server that refuses the batch but lives: one by one, as before
    asked.clear()

    def refuses(*_a):
        raise RuntimeError("bad batch")
    settings = NS(synchronous_mode=True, fixed_delta_seconds=0.02)
    sim.client.apply_batch_sync, sim.close = refuses, lambda: None
    sim.world = NS(get_settings=lambda: settings, apply_settings=lambda q: asked.append(q.synchronous_mode))
    s.close()
    assert asked == [1, 2, False]


def test_a_snapshot_full_of_scenery_is_not_read_every_tick(mods):
    """A stock server lists every static prop each tick: they are read when an actor came or went, a known vehicle is
    gone, or every SCAN_EVERY ticks; the vehicles that come and go are the same as with a reading every tick."""
    class Snap:
        reads = 0

        def __init__(self, ids):
            self.ids = ids

        def __len__(self):
            return len(self.ids)

        def has_actor(self, i):
            return i in self.ids

        def __iter__(self):
            Snap.reads += 1
            return iter([types.SimpleNamespace(id=i) for i in sorted(self.ids)])

    class World:
        ids = set(range(100, 200)) | {1, 2}         # a hundred props and two cars

        def tick(self):
            return 0

        def get_snapshot(self):
            return Snap(set(self.ids))

        def get_actor(self, i):
            return types.SimpleNamespace(type_id="vehicle.x" if i < 100 else "static.prop.mesh")
    sim = object.__new__(mods.cs.CarlaSimulation)
    sim.world, sim._pending, sim._kinds, sim._active_actors = World(), [], {}, set()
    sim._lights, sim._physics, sim._teleports, sim._unstable, sim._still, sim._snapped_still = {}, set(), {}, {}, {}, set()
    sim._n_scanned, sim._since_scan = None, 0
    sim.tick()
    assert sim.spawned_actors == {1, 2} and Snap.reads == 1
    for _ in range(sim.SCAN_EVERY - 1):
        sim.tick()
        assert not sim.spawned_actors and not sim.destroyed_actors and sim._active_actors == {1, 2}
    assert Snap.reads == 1
    sim.tick()
    assert Snap.reads == 2 and not sim.spawned_actors
    sim.world.ids = sim.world.ids | {3}             # a car comes: seen in that tick
    sim.tick()
    assert sim.spawned_actors == {3} and Snap.reads == 3
    sim.world.ids = (sim.world.ids - {1}) | {4}     # one goes as another comes: the number is the same
    sim.tick()
    assert sim.spawned_actors == {4} and sim.destroyed_actors == {1} and sim._active_actors == {2, 3, 4}
    sim.world.ids = (sim.world.ids - {150}) | {5}   # a prop goes as a car comes: found within SCAN_EVERY ticks
    seen = set()
    for _ in range(sim.SCAN_EVERY):
        sim.tick()
        seen |= sim.spawned_actors
    assert seen == {5} and sim._active_actors == {2, 3, 4, 5}
