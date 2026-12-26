"""Run the same experiments on CARLA 0.9.x (Unreal Engine 4) and CARLA 1.0 (Unreal Engine 5.8).

CARLA 1.0 renamed or dropped many blueprints (vehicle.lincoln.mkz_2020 is vehicle.lincoln.mkz, the Audi A2 is
gone, walkers start at 0015) and renamed a few calls. Experiments name the 0.9 blueprints; `blueprint()` turns
such a name into the closest blueprint the connected server has, and says so once in the log.
"""
import logging
import os
import random
import socket
import zlib

# 0.9.16 id -> 1.0 candidates, closest first (body type and size)
ALIASES = {
    "vehicle.lincoln.mkz_2020": ["vehicle.lincoln.mkz"],
    "vehicle.lincoln.mkz_2017": ["vehicle.lincoln.mkz"],
    "vehicle.audi.a2": ["vehicle.mini.cooper", "vehicle.kia.niro"],
    "vehicle.audi.tt": ["vehicle.ue4.audi.tt"],
    "vehicle.audi.etron": ["vehicle.kia.niro", "vehicle.tesla.model3"],
    "vehicle.bmw.grandtourer": ["vehicle.ue4.bmw.grandtourer", "vehicle.kia.niro"],   # (the CoupledCarla pack)
    "vehicle.chevrolet.impala": ["vehicle.ue4.chevrolet.impala"],
    "vehicle.citroen.c3": ["vehicle.mini.cooper"],
    "vehicle.dodge.charger_2020": ["vehicle.dodge.charger"],
    "vehicle.dodge.charger_police": ["vehicle.dodgecop.charger"],
    "vehicle.dodge.charger_police_2020": ["vehicle.dodgecop.charger"],
    "vehicle.ford.crown": ["vehicle.taxi.ford", "vehicle.ue4.ford.crown"],
    "vehicle.ford.mustang": ["vehicle.ue4.ford.mustang"],
    "vehicle.ford.ambulance": ["vehicle.ambulance.ford"],
    "vehicle.jeep.wrangler_rubicon": ["vehicle.nissan.patrol"],
    "vehicle.mercedes.coupe": ["vehicle.ue4.mercedes.ccc"],
    "vehicle.mercedes.coupe_2020": ["vehicle.ue4.mercedes.ccc"],
    "vehicle.mercedes.sprinter": ["vehicle.sprinter.mercedes"],
    "vehicle.micro.microlino": ["vehicle.mini.cooper"],
    "vehicle.mini.cooper_s": ["vehicle.mini.cooper"],
    "vehicle.mini.cooper_s_2021": ["vehicle.mini.cooper"],
    "vehicle.nissan.micra": ["vehicle.mini.cooper"],
    "vehicle.nissan.patrol_2021": ["vehicle.nissan.patrol"],
    "vehicle.seat.leon": ["vehicle.kia.niro"],
    "vehicle.tesla.cybertruck": ["vehicle.nissan.patrol"],
    "vehicle.toyota.prius": ["vehicle.kia.niro"],
    "vehicle.volkswagen.t2": ["vehicle.sprinter.mercedes"],
    "vehicle.volkswagen.t2_2021": ["vehicle.sprinter.mercedes"],
    "vehicle.carlamotors.carlacola": ["vehicle.carlacola.actors"],
    "vehicle.carlamotors.european_hgv": ["vehicle.carlacola.actors"],
    "vehicle.carlamotors.firetruck": ["vehicle.firetruck.actors"],
    "vehicle.mitsubishi.fusorosa": ["vehicle.fuso.mitsubishi"],
}

# SUMO vehicle class -> blueprint `base_type`s that may stand in for it (when no alias fits)
CLASSES = {
    "passenger": ["car"], "taxi": ["car"], "evehicle": ["car"], "private": ["car"],
    "delivery": ["van", "car"], "emergency": ["van", "car"], "authority": ["car"],
    "bus": ["bus", "truck"], "coach": ["bus", "truck"], "truck": ["truck"], "trailer": ["truck"],
    "motorcycle": ["motorcycle"], "moped": ["motorcycle"], "bicycle": ["bicycle"],
}
WHEELS = {"motorcycle": 2, "moped": 2, "bicycle": 2}

_said = set()


def fine_timer(windows=os.name == "nt", winmm=None):
    """Windows: sleep in steps of 1 ms instead of 15.6 ms, for the rest of this process. True if it did.

    CARLA's client sleeps between looks at the server's frame number in world.tick(), so with the default step a
    synchronous loop made at most 64 ticks/s, however fast the server was. Pygame sets the same when it opens a
    window; a host without one does not."""
    if not windows:
        return False
    try:
        if winmm is None:
            import ctypes
            winmm = ctypes.windll.winmm
        return winmm.timeBeginPeriod(1) == 0
    except (AttributeError, OSError):
        return False


def _ids(lib):
    return {bp.id: bp for bp in lib}


def _base_type(bp):
    if bp.has_attribute("base_type"):
        return bp.get_attribute("base_type").as_str().lower()
    return None


def blueprint(lib, wanted, vclass=None, rng=None):
    """The blueprint named `wanted` on this server, or its closest stand-in, or None.

    `wanted` may be a pattern (walker.pedestrian.*). Stand-ins come from ALIASES, then from blueprints of the
    same `base_type` as the SUMO class, then from the same number of wheels; a logo-liveried model (liveries.py)
    is never returned: its plain stand-ins take its place. Walkers missing on 1.0 map to a
    fixed (per name) walker that exists, so a participant keeps the same look across trials.
    """
    from . import liveries
    ids = _ids(lib)
    if wanted in ids and not liveries.is_blocked(wanted):
        return ids[wanted]
    if "*" in wanted:
        found = [b for b in _not_held(list(lib.filter(wanted))) if not liveries.is_blocked(b.id)]
        if found:
            return (rng or random).choice(found)
    # a logo-liveried model (liveries.py: CARLA 1.0's CARLA-lettered Fuso bus, the CarlaCola lorry) gives way to its
    # plain stand-ins, wanted itself or as an alias
    named = ([wanted] if wanted.startswith("vehicle.") else []) + ALIASES.get(wanted, [])
    pick = next((ids[c] for c in liveries.expand(named) if c in ids and _not_held([ids[c]]) == [ids[c]]), None)
    if pick is None:      # no plain stand-in on this server: the liveried model rather than another kind of vehicle
        pick = next((ids[c] for c in named if c in ids), None)
    if pick is None and wanted.startswith("walker."):
        # never a held walker (walkerlooks: data/walker_holds.json) as the stand-in: tue_campus_ehmi's pedestrian
        # (walker.pedestrian.0001, missing on 1.0) became 0110, whose hair cards swept dark across its own eye
        # camera (frames 129-135, 2026-12-12)
        walkers = _not_held(sorted((bp for bp in lib.filter("walker.pedestrian.*")), key=lambda b: b.id))
        # and a stock CARLA walker: the same stand-in on every 1.0 server, with or without the imported walkers
        # (un-held 2026-12-13), and no Rocketbox hair cards in front of an embodied pedestrian's eye camera
        from . import walkerlooks
        walkers = [b for b in walkers if not walkerlooks.is_imported(b.id)] or walkers
        if walkers:
            pick = walkers[zlib.crc32(wanted.encode()) % len(walkers)]
    if pick is None and wanted.startswith("vehicle."):
        vclass = vclass or "passenger"
        every = sorted(lib.filter("vehicle.*"), key=lambda b: b.id)
        vehicles = [b for b in every if not liveries.is_blocked(b.id)]
        kinds = CLASSES.get(vclass, ["car"])
        same = []
        for kind in kinds:       # the class's own kind first; a liveried one only when it is the kind's only model
            same = [bp for bp in vehicles if _base_type(bp) == kind] or [bp for bp in every if _base_type(bp) == kind]
            if same:
                break
        if not same:
            wheels = WHEELS.get(vclass, 4)
            same = [bp for bp in vehicles if bp.has_attribute("number_of_wheels")
                    and bp.get_attribute("number_of_wheels").as_int() == wheels]
        if same:
            pick = same[zlib.crc32(wanted.encode()) % len(same)]
    if pick is not None and wanted not in _said:
        _said.add(wanted)
        logging.getLogger("coupledcarla").warning("blueprint %s is not on this server; using %s", wanted, pick.id)
    return pick


def _not_held(bps):
    """The walker blueprints of bps that walkerlooks does not hold (all of them if every one is; others untouched)."""
    walkers = [b for b in bps if getattr(b, "id", "").startswith("walker.")]
    if not walkers:
        return bps
    from . import walkerlooks
    ok = set(id(b) for b in walkerlooks.allowed(walkers))
    return [b for b in bps if not getattr(b, "id", "").startswith("walker.") or id(b) in ok]


def find(world, wanted, vclass=None):
    """world.get_blueprint_library().find() that falls back to a stand-in (raises if none exists)."""
    bp = blueprint(world.get_blueprint_library(), wanted, vclass)
    if bp is None:
        raise RuntimeError(f"no blueprint {wanted} (nor a stand-in) on this CARLA server")
    return bp


def traffic_kind(type_id, vclass=None, bike_types=(), bus_type=None):
    """"bike", "bus" or "car" for a SUMO vehicle shown in CARLA (frames.csv, events.csv): by its SUMO vehicle class
    where known, as CARLA 1.0 shows a 0.9 bus or bike under another blueprint (vehicle.mitsubishi.fusorosa is
    vehicle.fuso.mitsubishi), else by the experiment's blueprint names."""
    v = getattr(vclass, "value", vclass)
    if v == "bicycle":
        return "bike"
    if v in ("bus", "coach"):
        return "bus"
    if v is None:
        return "bike" if type_id in (bike_types or ()) else "bus" if type_id == bus_type else "car"
    return "car"


def left_lane(wp):
    return wp.get_left_waypoint() if hasattr(wp, "get_left_waypoint") else wp.get_left_lane()


def right_lane(wp):
    return wp.get_right_waypoint() if hasattr(wp, "get_right_waypoint") else wp.get_right_lane()


def road_lanes(wp, kind=None, limit=8):
    """wp and every lane beside it across the road (both sides, both directions), driving lanes only when kind is
    given (carla.LaneType), in order from the left edge to the right."""
    left, right, seen = [], [], {(wp.road_id, wp.section_id, wp.lane_id)}
    for step, out in ((left_lane, left), (right_lane, right)):
        w = wp
        for _ in range(limit):
            w = step(w)
            if w is None or (w.road_id, w.section_id, w.lane_id) in seen:
                break
            seen.add((w.road_id, w.section_id, w.lane_id))
            out.append(w)
    lanes = left[::-1] + [wp] + right
    return [w for w in lanes if kind is None or w.lane_type == kind]


def console(host, port, cmd, timeout=60.0):
    """An Unreal console command over CARLA's own RPC port (carla.Client has no call for it; msgpack by hand, as not
    every venv has msgpack). True: the server passed it on; None: no answer, or a server without the call; False: it
    could not. CARLA 1.0 also says True to a command it does not know, so look for the effect where it matters
    (multigpu.furniture_left)."""
    b = str(cmd).encode()
    text = (bytes([0xa0 | len(b)]) if len(b) < 32 else b"\xd9" + bytes([len(b)])) + b
    name = b"console_command"
    try:
        with socket.create_connection((host, int(port)), timeout=10) as sk:
            sk.settimeout(timeout)
            sk.sendall(b"\x94\x00\x01" + bytes([0xa0 | len(name)]) + name + b"\x92\x91\xc2" + text)
            got = sk.recv(1 << 16)
    except OSError:
        return None
    # [1 = response, call id, error (nil: none), the answer, whose last byte is the command's bool]
    if len(got) < 5 or got[:4] != b"\x94\x01\x01\xc0":
        return None
    return got[-1:] == b"\xc3"


def server_major(client):
    """0 for CARLA 0.9.x / 0.10.x, 1 for CARLA 1.0 (UE 5.8) and later."""
    try:
        return int(client.get_server_version().split(".")[0].split("-")[0])
    except (ValueError, IndexError):
        return 0


def setup_camera(bp, every_s=0.0, profile="Dashcam", shutter=400, world=None, capture=None):
    """Exposure of an RGB camera; returns the interval at which the caller should keep frames itself (0: all).

    CARLA 0.9.x: a camera that keeps a frame only every few seconds renders only then (sensor_tick) with a fixed
    manual exposure, as auto exposure never adapts between such far-apart frames.
    CARLA 1.0 has no exposure attributes on the RGB camera; exposure comes from a post-process profile
    (Content/Carla/Config/PostProcess), all with histogram auto exposure. Rendered every few seconds it never adapts
    (a cloudy day clipped 25 % of the frame to white, night was 99.7 % black), so it renders every tick and the
    caller keeps every every_s seconds; "Dashcam" was the best of CARLA's profiles at the Eindhoven twin (day mean
    brightness 105-116 of 255 with nothing clipped, night 30 with 1 % crushed; the default profile: 101 and 5).

    capture (simulation.capture, look.py), for a camera whose frames are kept: on 0.9.x no motion blur, bloom 0.3,
    a manual exposure from the sun and clouds of world's weather, and it renders at least capture.render_hz (the
    caller keeps every every_s); on 1.0 capture.profile instead of profile when set. None: as before."""
    from . import look
    cap = look.settings(capture) if capture is not None else None
    if cap is not None and not cap["enabled"]:
        cap = None
    if bp.has_attribute("post_process_profile"):
        prof = (cap or {}).get("profile") or profile
        if prof:
            bp.set_attribute("post_process_profile", str(prof))
        return float(every_s or 0.0)
    if cap is not None:
        look.apply_09(bp, cap, world.get_weather() if world is not None else None, shutter)
        tick = look.render_interval(every_s, cap)
        if tick > 0 and bp.has_attribute("sensor_tick"):
            bp.set_attribute("sensor_tick", str(tick))
        return float(every_s) if 0 < tick < float(every_s or 0) else 0.0
    if every_s and every_s > 0:
        if bp.has_attribute("sensor_tick"):
            bp.set_attribute("sensor_tick", str(every_s))
        set_manual_exposure(bp, shutter)
    return 0.0


NO_RENDER = "cannot render"     # CARLA 1.0's refusal on a -nullrhi server without a rendering secondary


def listen(camera, callback, log=None, what="camera"):
    """camera.listen(callback); True. False, with one log line, when the server cannot render: a CARLA 1.0 server
    started with -nullrhi (no rendering secondary) refuses to stream a camera ("this server cannot render (-nullrhi)
    and no rendering secondary server is connected to own this camera sensor"). The camera actor stays in the world
    (it can be moved; it renders nothing), so a headless run keeps going with its poses and timing but no images."""
    try:
        camera.listen(callback)
        return True
    except RuntimeError as err:
        if NO_RENDER not in str(err):
            raise
        if log is not None:
            log(f"{what}: no images, the server cannot render (-nullrhi)")
        return False


def set_manual_exposure(bp, shutter):
    """Fixed exposure for cameras that save few frames (auto exposure would never adapt between them)."""
    if bp.has_attribute("exposure_mode"):
        bp.set_attribute("exposure_mode", "manual")
    if bp.has_attribute("shutter_speed"):
        bp.set_attribute("shutter_speed", str(shutter))


_MAPS = {}


def cache_maps(carla_module):
    """World.get_map() once per episode instead of once per call. Each call fetches the map's whole OpenDRIVE from the
    server and parses it: on the EhvCity twin (495 MB) 18-35 s, five to seven times before a trial's first tick.
    Keyed by the episode id (a new one after every load_world), so a reloaded or other map is fetched again; only the
    latest map is kept. Idempotent."""
    world_cls = carla_module.World
    if getattr(world_cls, "_coupled_map_cache", False):
        return
    fetch = world_cls.get_map

    def get_map(self):
        key = self.id
        cmap = _MAPS.get(key)
        if cmap is None:
            cmap = fetch(self)
            _MAPS.clear()
            _MAPS[key] = cmap
        return cmap
    world_cls.get_map = get_map
    world_cls._coupled_map_cache = True
