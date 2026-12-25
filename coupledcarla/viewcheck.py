"""View check: stills of fixed street views of a CARLA level, and before/after pairs of two such sets.

A change to a twin's generator (materials, facades, props) has to be seen rendered. The views are fixed
(data/fixed_views.json), so two sets rendered before and after a change show the same places, and only the pictures
that differ are put on the pick page. The stills come from an Unreal editor `-game` server, which needs no cook and no
packaged build; each level gets a fresh server, because a server that changes level keeps the old level's memory.

`carla` and Pillow are imported only inside the functions that need them (CI has neither), and everything that talks to
a server or a process takes it as an argument, so tests run on fakes. The CLI is tools/view_check.py.
"""
import datetime
import hashlib
import json
import math
import os
import queue
import random
import re
import shutil
import signal
import socket
import subprocess
import sys
import threading
import time
import unicodedata
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
FIXED_VIEWS = Path(__file__).resolve().parent / "data" / "fixed_views.json"

# cameras, relative to the snapped driving lane (metres, degrees)
CHASE_BACK_M, CHASE_UP_M, CHASE_PITCH = 7.0, 2.2, -8.0      # what a driver's chase view shows
WALK_UP_M, WALK_BACK_M, WALK_PITCH = 1.6, 3.0, -4.0         # eye height of a pedestrian
WALK_YAW = -3.0             # turned a little to the left, so that the facades on the right stay in the picture
WALK_SIDE_OFFSET_M = -0.4   # to the right of the lane's middle by half its width plus this: the kerb line; further out
                            # clips into facades in narrow streets. Right-hand traffic only
TOP_UP_M, TOP_PITCH = 40.0, -89.9   # a pose with "top": the junction from above (holes); -90 is gimbal lock

# noon, a few clouds, dry: the same in every set, so that only the change differs
WEATHER = {"cloudiness": 20, "precipitation": 0, "precipitation_deposits": 0, "wetness": 0, "wind_intensity": 10,
           "fog_density": 0, "sun_altitude_angle": 45, "sun_azimuth_angle": 210}
STEP_S = 0.05               # fixed time step of the synchronous world
STILL_EVERY = 10            # ticks between the two pictures the steady test compares
STILL_CALM = 2              # comparisons in a row that must be calm: one can be a pause in the streaming
PICTURE_TIMEOUT_S = 60      # one camera frame
MARK_R_M = 150.0            # road markings are spawned within this of any pose: what the cameras can make out

ROAD_MATERIALS = "/Game/CoupledCarla/Paving"
EXEC_CMDS = "carla.OpenDrive.StreetFurniture 0"     # the server's own street furniture would stand in the twin's
STOP_WAIT_S = 15            # from SIGTERM to SIGKILL
READY_POLL_S = 10
FATAL = re.compile(r"Fatal|Out Of Memory", re.IGNORECASE)


class ViewCheckError(RuntimeError):
    """A set of stills that could not be made (port taken, server died or never ready, missing views)."""


# ---- views ------------------------------------------------------------------------------------------------------

def load_views(path=None):
    """{level: [pose, ...]} of a views file (default: the packaged fixed views)."""
    path = Path(path or FIXED_VIEWS)
    levels = json.loads(path.read_text(encoding="utf-8")).get("levels")
    if not levels:
        raise ValueError(f"{path}: no levels")
    return levels


def _slug(text):
    """ASCII, lower case, words joined by _ (accents dropped; a name in another script leaves nothing)."""
    plain = unicodedata.normalize("NFKD", str(text)).encode("ascii", "ignore").decode()
    return re.sub(r"[^a-z0-9]+", "_", plain.lower()).strip("_")


def view_id(pose, i):
    """A pose's file name stem, e.g. 03_r106_antonie_van_hemertstraat; i (its place in the level's list) makes it
    unique."""
    parts = [f"{i:02d}", _slug(pose.get("road", "")), _slug(pose.get("name", ""))[:48].strip("_")]
    return "_".join(p for p in parts if p)


def camera_poses(pose, waypoint_like):
    """The cameras of one pose: [{kind, x, y, z, pitch, yaw, roll}]. waypoint_like: the snapped driving lane as numbers
    {x, y, z, yaw, lane_width}. "chase" and "walk" always, "top" for a pose with "top"."""
    w = waypoint_like
    r = math.radians(w["yaw"])
    fx, fy = math.cos(r), math.sin(r)
    rx, ry = -fy, fx
    side = w["lane_width"] / 2 + WALK_SIDE_OFFSET_M

    def cam(kind, x, y, z, pitch, yaw):
        return {"kind": kind, "x": x, "y": y, "z": z, "pitch": pitch, "yaw": yaw, "roll": 0.0}

    out = [cam("chase", w["x"] - CHASE_BACK_M * fx, w["y"] - CHASE_BACK_M * fy, w["z"] + CHASE_UP_M, CHASE_PITCH,
               w["yaw"]),
           cam("walk", w["x"] + side * rx - WALK_BACK_M * fx, w["y"] + side * ry - WALK_BACK_M * fy,
               w["z"] + WALK_UP_M, WALK_PITCH, w["yaw"] + WALK_YAW)]
    if pose.get("top"):
        out.append(cam("top", pose["x"], pose["y"], w["z"] + TOP_UP_M, TOP_PITCH, w["yaw"]))
    return out


def snap(world_map, pose, carla):
    """The pose's driving lane. The pose is a road centre line point with its heading: on a two-way street the nearest
    lane can be either direction (before and after once faced opposite ways), so project from 1 m right of the heading
    and keep a lane facing that way."""
    a = math.radians(pose.get("yaw", 0.0))
    wp = world_map.get_waypoint(carla.Location(x=pose["x"] - math.sin(a), y=pose["y"] + math.cos(a), z=0.0),
                                project_to_road=True, lane_type=carla.LaneType.Driving)
    if wp is None:
        raise ViewCheckError(f"no driving lane near {pose.get('name') or pose.get('road')}")
    if "yaw" in pose:
        for cand in (wp, wp.get_left_lane(), wp.get_right_lane()):
            if (cand is not None and cand.lane_type == carla.LaneType.Driving
                    and abs((cand.transform.rotation.yaw - pose["yaw"] + 180) % 360 - 180) < 90):
                return cand
    return wp


# ---- steady picture ---------------------------------------------------------------------------------------------

def changed_pct(a, b, block=16, levels=20, top=0.4):
    """Percent of the block x block px squares whose mean colour differs by more than `levels` in any channel, below the
    `top` share of the picture (sky: moving clouds are no change of the place). Block means ignore render noise."""
    def blocks(g):
        g = g[int(len(g) * top):].astype(np.float32)
        h, w = g.shape[0] // block * block, g.shape[1] // block * block
        return g[:h, :w].reshape(h // block, block, w // block, block, -1).mean((1, 3))
    return float((np.abs(blocks(a) - blocks(b)).max(-1) > levels).mean() * 100)


def steady(first, advance, still_pct, max_ticks, every=STILL_EVERY):
    """Waits until the picture changes by at most still_pct % over `every` ticks, twice running, or max_ticks have
    passed: an editor -game server shows placeholder checker textures at first. first: the picture now; advance():
    ticks `every` times and returns the picture. -> (ticks, last picture, last change in %, steady). still_pct <= 0:
    no waiting."""
    n, calm, last, ch = 0, 0, first, 100.0
    while still_pct > 0 and n < max_ticks and calm < STILL_CALM:
        now = advance()
        n += every
        ch = changed_pct(last, now)
        last = now
        calm = calm + 1 if ch <= still_pct else 0
    return n, last, ch, calm >= STILL_CALM or still_pct <= 0


# ---- the editor server ------------------------------------------------------------------------------------------

def editor_args(level, port, editor, uproject, quality="Epic", extra=()):
    """The argv of an editor -game server with one level (RPC port, streaming port+1, secondary port+2)."""
    return [str(editor), str(uproject), level, "-game", "-RenderOffScreen", "-nosound", "-unattended",
            f"-carla-rpc-port={port}", f"-carla-streaming-port={port + 1}", f"-carla-secondary-port={port + 2}",
            f"-quality-level={quality}", f"-carla-road-surface-materials={ROAD_MATERIALS}",
            f"-ExecCmds={EXEC_CMDS}", *extra]


def port_taken(port, host="127.0.0.1"):
    """Whether something listens on the port."""
    with socket.socket() as s:
        s.settimeout(2)
        return s.connect_ex((host, port)) == 0


def _carla_client(host, port):
    import carla
    return carla.Client(host, port)


def map_is(name, level):
    return name.split("/")[-1] == level


class EditorServer:
    """One editor -game server with one level, in its own process group; only that group is ever signalled."""

    def __init__(self, level, port, editor, uproject, log_path, quality="Epic", extra=(), popen=subprocess.Popen,
                 client_factory=_carla_client, sleep=time.sleep, killpg=None, clock=time.monotonic,
                 taken=port_taken):
        self.level, self.port, self.log_path = level, port, Path(log_path)
        self.args = editor_args(level, port, editor, uproject, quality, extra)
        self._popen, self._client_factory, self._sleep = popen, client_factory, sleep
        self._killpg, self._clock, self._taken = killpg or os.killpg, clock, taken
        self.proc = None
        self._stopping = threading.Lock()       # the memory guard's thread may stop the server too

    def start(self):
        busy = [p for p in (self.port, self.port + 1, self.port + 2) if self._taken(p)]
        if busy:
            raise ViewCheckError(f"port {busy[0]} is taken: not starting a server over another one")
        self.log_path.parent.mkdir(parents=True, exist_ok=True)
        env = dict(os.environ, COUPLED_CARLA_MUTE="1", SDL_AUDIODRIVER="dummy")
        with open(self.log_path, "wb") as log:      # the child keeps its own handle
            self.proc = self._popen(self.args, stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
                                    env=env, start_new_session=True)

    def fatal_line(self):
        """The log's first Fatal or Out Of Memory line ("" without one)."""
        try:
            with open(self.log_path, encoding="utf-8", errors="replace") as f:
                return next((line.strip()[:300] for line in f if FATAL.search(line)), "")
        except OSError:
            return ""

    def wait_ready(self, timeout_s):
        """A client once the server answers with this level's world. get_server_version answers while the level is
        still loading, so the map's name is what counts."""
        end = self._clock() + timeout_s
        seen = "no answer"
        while True:
            if self.proc is None or self.proc.poll() is not None:
                code = None if self.proc is None else self.proc.poll()
                raise ViewCheckError(f"{self.level}: the server died (exit {code}): "
                                     f"{self.fatal_line() or 'no Fatal line, see ' + str(self.log_path)}")
            left = end - self._clock()
            if left <= 0:
                raise ViewCheckError(f"{self.level}: server not ready after {timeout_s:.0f} s ({seen}) "
                                     f"{self.fatal_line()}".rstrip())
            try:
                client = self._client_factory("127.0.0.1", self.port)
                client.set_timeout(10.0)
                client.get_server_version()
                client.set_timeout(max(10.0, min(180.0, left)))     # a loading level answers slowly
                name = client.get_world().get_map().name
                if map_is(name, self.level):
                    return client
                seen = f"it has map {name}"
            except RuntimeError as err:                             # carla's time-out and connection errors
                seen = str(err)[:120]
            self._sleep(READY_POLL_S)

    def _alive(self):
        self.proc.poll()                            # reap, so that an ended leader does not count as a member
        try:
            self._killpg(self.proc.pid, 0)
        except OSError:
            return False
        return True

    def _signal(self, sig):
        try:
            self._killpg(self.proc.pid, sig)        # start_new_session: the group's id is the pid
        except OSError:
            pass

    def stop(self):
        """SIGTERM to the server's process group, SIGKILL to what is left after STOP_WAIT_S."""
        with self._stopping:
            if self.proc is None:
                return
            self._signal(signal.SIGTERM)
            end = self._clock() + STOP_WAIT_S
            while self._alive() and self._clock() < end:
                self._sleep(0.5)
            if self._alive():
                self._signal(signal.SIGKILL)
            try:
                self.proc.wait(timeout=STOP_WAIT_S)
            except subprocess.TimeoutExpired:
                pass
            self.proc = None


def mem_available_gb(meminfo="/proc/meminfo"):
    """The memory still available (GB), or None where the system does not say (macOS)."""
    try:
        with open(meminfo, encoding="ascii", errors="replace") as f:
            for line in f:
                if line.startswith("MemAvailable:"):
                    return int(line.split()[1]) / 1048576.0
    except (OSError, ValueError, IndexError):
        pass
    return None


class MemoryGuard:
    """Stops the server when the machine runs out of memory, before the kernel picks a victim itself: an editor with a
    Dutch twin took up to 35 GB on a 60 GB machine that others use (kernel kills on lin5080-2, 2026-12-24). `tripped`
    is the reading that stopped it, None otherwise."""

    def __init__(self, server, min_gb, probe=mem_available_gb, every_s=5.0):
        self.server, self.min_gb, self.probe, self.every_s = server, min_gb, probe, every_s
        self.tripped = None
        self._stop = threading.Event()
        self._thread = None

    def check(self):
        """One look; True when it stopped the server."""
        free = self.probe()
        if free is None or free >= self.min_gb:
            return False
        self.tripped = free
        self.server.stop()
        return True

    def _loop(self):
        while not self._stop.wait(self.every_s):
            if self.check():
                return

    def __enter__(self):
        if self.min_gb and self.min_gb > 0:
            self._thread = threading.Thread(target=self._loop, daemon=True)
            self._thread.start()
        return self

    def __exit__(self, *_):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=self.every_s + 20)


class DeadServerGuard:
    """Ends the work when the server has died under it: a client call to a dead server waits out its whole time-out
    (ten minutes a call while rendering), holding the machine's GPU lock meanwhile (lin5080, 2026-12-25: the card ran
    out of memory 37 s after the start and the tool sat for eleven minutes). When the server's process has ended and
    the work has not ended by itself `grace_s` later, on_dead(exit code) is called, from the guard's thread."""

    def __init__(self, server, on_dead, every_s=2.0, grace_s=15.0):
        self.server, self.on_dead, self.every_s, self.grace_s = server, on_dead, every_s, grace_s
        self.died = None
        self._stop = threading.Event()
        self._thread = None

    def check(self):
        """One look; the server's exit code when it has ended, else None."""
        proc = self.server.proc
        return None if proc is None else proc.poll()

    def _loop(self):
        while not self._stop.wait(self.every_s):
            code = self.check()
            if code is not None:
                self.died = code
                if not self._stop.wait(self.grace_s):
                    self.on_dead(code)
                return

    def __enter__(self):
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()
        return self

    def __exit__(self, *_):
        self._stop.set()


# ---- rendering --------------------------------------------------------------------------------------------------

def level_fingerprint(content_dir, level):
    """What was rendered: the umap's md5 (8 hex), and the number and bytes of the files in the level's folders."""
    c = Path(content_dir)
    folders = [c / "Carla" / "Maps" / "Twins" / level, *sorted(c.glob(f"Carla/Static/*/Twins/{level}")),
               c / "Carla" / "__ExternalActors__" / "Carla" / "Maps" / "Twins" / level,
               c / "Carla" / "__ExternalObjects__" / "Carla" / "Maps" / "Twins" / level]
    umap = folders[0] / f"{level}.umap"
    files = [p for d in folders if d.is_dir() for p in d.rglob("*") if p.is_file()]
    return {"umap_md5": hashlib.md5(umap.read_bytes()).hexdigest()[:8] if umap.is_file() else "",
            "files": len(files), "bytes": sum(p.stat().st_size for p in files)}


def save_jpg(bgr, path):
    """A camera frame (height x width x BGR) as a jpg."""
    from PIL import Image
    Image.fromarray(bgr[..., ::-1]).save(path, quality=92)


def _picture(q, frame):
    while True:
        im = q.get(timeout=PICTURE_TIMEOUT_S)
        if im.frame >= frame:
            return np.frombuffer(im.raw_data, np.uint8).reshape(im.height, im.width, 4)[..., :3].copy()


def _marking_commands(world, scenery, poses, carla):
    """Spawn commands for the road markings trials show (scenery.json items of kind "marking": mesh, x, y, z, yaw,
    scale, kind, (pitch, roll)) near the poses; the bare level has none of them."""
    bp = world.get_blueprint_library().find("static.prop.mesh")
    cmds = []
    for it in scenery["items"]:
        if not it or it[6] != "marking" or it[3] is None:
            continue
        if not any((it[1] - p["x"]) ** 2 + (it[2] - p["y"]) ** 2 < MARK_R_M ** 2 for p in poses):
            continue
        pitch, roll = it[7] if len(it) > 7 and it[7] else (0.0, 0.0)
        bp.set_attribute("mesh_path", scenery["meshes"][it[0]])
        bp.set_attribute("scale", str(it[5]))
        cmds.append(carla.command.SpawnActor(bp, carla.Transform(carla.Location(x=it[1], y=it[2], z=it[3]),
                                                                 carla.Rotation(pitch=pitch, yaw=it[4], roll=roll))))
    return cmds


def render_level(client, level, views, out_dir, profile="CoupledReal", size=(1920, 1080), fov=90, warm=80,
                 prewalk=60, still_pct=0.5, still_max=600, markings=None, log=print, content_dir=None, carla=None,
                 save=None, sleep=time.sleep, scenery=None, scenery_factory=None):
    """Stills of the level's views on a running server -> out_dir/<level>/<view_id>_<kind>.jpg and views.json.
    views: the level's poses, or {level: poses}. markings: a scenery.json (path or dict) whose road markings are
    spawned first. scenery: a built map's folder (with scenery.json): everything static a trial spawns there (trees,
    lamps, furniture, signs, markings), loaded around the views as a trial loads it around its participants; a bare
    level has none of it. still_pct <= 0 takes the picture after `warm` ticks. -> the views.json dict."""
    if carla is None:
        import carla
    if save is None:
        import PIL.Image  # noqa: F401 - fail now, not after the first view's ticks
        save = save_jpg
    poses = views.get(level) if isinstance(views, dict) else views
    if not poses:
        raise ViewCheckError(f"{level}: no views")
    if isinstance(markings, (str, Path)):
        markings = json.loads(Path(markings).read_text(encoding="utf-8"))
    out = Path(out_dir) / level
    out.mkdir(parents=True, exist_ok=True)
    # an earlier run's pictures must not pass for this one's if this one fails halfway
    for old in [out / "views.json"] + [out / f"{view_id(p, i)}_{k}.jpg" for i, p in enumerate(poses)
                                       for k in ("chase", "walk", "top")]:
        old.unlink(missing_ok=True)

    world = client.get_world()
    if not map_is(world.get_map().name, level):
        world = client.load_world(level)
        sleep(5)
    settings = world.get_settings()
    old_step = settings.fixed_delta_seconds
    meta = {"level": level, "map": world.get_map().name, "profile": profile, "weather": dict(WEATHER),
            "time": datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
            "server_version": client.get_server_version(), "size": list(size), "fov": fov, "still_pct": still_pct,
            "markings": 0, "markings_refused": 0, "scenery": str(scenery) if scenery else None,
            "complete": False, "pictures": []}
    if content_dir:
        meta["fingerprint"] = level_fingerprint(content_dir, level)
    marks, placed = [], None
    try:
        settings.synchronous_mode, settings.fixed_delta_seconds = True, STEP_S
        world.apply_settings(settings)
        world.set_weather(carla.WeatherParameters(**WEATHER))
        world_map = world.get_map()
        bp = world.get_blueprint_library().find("sensor.camera.rgb")
        for key, value in (("image_size_x", size[0]), ("image_size_y", size[1]), ("fov", fov),
                           ("post_process_profile", profile), ("motion_blur_intensity", 0.0)):
            if bp.has_attribute(key):
                bp.set_attribute(key, str(value))

        shots = []
        for i, pose in enumerate(poses):
            wp = snap(world_map, pose, carla)
            t = wp.transform
            lane = {"x": t.location.x, "y": t.location.y, "z": t.location.z, "yaw": t.rotation.yaw,
                    "lane_width": wp.lane_width}
            for c in camera_poses(pose, lane):
                tf = carla.Transform(carla.Location(x=c["x"], y=c["y"], z=c["z"]),
                                     carla.Rotation(pitch=c["pitch"], yaw=c["yaw"], roll=c["roll"]))
                shots.append((view_id(pose, i), pose, wp, c, tf))

        if markings:
            for res in client.apply_batch_sync(_marking_commands(world, markings, poses, carla), True):
                if res.error:
                    meta["markings_refused"] += 1
                else:
                    marks.append(res.actor_id)
            meta["markings"] = len(marks)
            log(f"{level}: {len(marks)} markings spawned, {meta['markings_refused']} refused")

        if scenery:
            if scenery_factory is None:
                from .scenery import Scenery as scenery_factory     # needs carla: only here
            placed = scenery_factory(client, world, scenery, {}, log)
            placed.update([tf.location for *_, tf in shots])
            log(f"{level}: scenery of {scenery} loaded around {len(shots)} cameras")

        spectator = world.get_spectator()
        for *_, tf in shots:                    # pre-walk: the server loads each place's textures once
            spectator.set_transform(tf)
            for _ in range(prewalk):
                world.tick()

        for vid, pose, wp, c, tf in shots:
            spectator.set_transform(tf)
            cam = world.spawn_actor(bp, tf)
            try:
                q = queue.Queue()
                cam.listen(q.put)
                for _ in range(max(1, warm)):
                    frame = world.tick()
                first = _picture(q, frame)

                def advance(q=q):
                    for _ in range(STILL_EVERY - 1):
                        world.tick()
                    return _picture(q, world.tick())

                extra, picture, change, still = steady(first, advance, still_pct, still_max)
                name = f"{vid}_{c['kind']}"
                save(picture, out / f"{name}.jpg")
                ticks = max(1, warm) + extra
                meta["pictures"].append({
                    "name": name, "view": vid, "kind": c["kind"], "pose": pose,
                    "camera": {k: round(v, 3) for k, v in c.items() if k != "kind"},
                    "lane_width": round(wp.lane_width, 2), "road": wp.road_id, "ticks": ticks,
                    "last_change_pct": round(change, 2), "steady": still})
                log(f"{level} {name}: {ticks} ticks, last change {change:.2f} %{'' if still else ' (NOT steady)'}")
            finally:
                cam.stop()
                cam.destroy()
        meta["complete"] = True
    finally:
        try:
            if placed is not None:
                placed.destroy()
            if marks:
                client.apply_batch_sync([carla.command.DestroyActor(x) for x in marks], True)
            settings.synchronous_mode, settings.fixed_delta_seconds = False, old_step
            world.apply_settings(settings)
        finally:
            (out / "views.json").write_text(json.dumps(meta, indent=1, ensure_ascii=False), encoding="utf-8")
    return meta


# ---- before/after -----------------------------------------------------------------------------------------------

def _rgb(path):
    from PIL import Image
    with Image.open(path) as im:
        return np.asarray(im.convert("RGB"))


def _sides(n, seed):
    """n left/right assignments (True: a on the left), half each (the odd one random), as realism_pick.sides."""
    rng = random.Random(seed)
    s = [True] * (n // 2) + [False] * (n // 2) + ([rng.random() < 0.5] if n % 2 else [])
    rng.shuffle(s)
    return s


def pair_items(before_dir, after_dir, level, a_name, b_name, min_changed_pct=0.5, seed=85, after_level=None):
    """(items, skipped) of one level: the pictures in both sets whose two versions differ, left/right at random but
    balanced and the same for the same seed; skipped: the names of the unchanged ones. An item's left and right are
    the source files (write_page copies them)."""
    da, db = Path(before_dir) / level, Path(after_dir) / (after_level or level)   # after_level: a variant's name
    changed, skipped = [], []
    for name in sorted({p.name for p in da.glob("*.jpg")} & {p.name for p in db.glob("*.jpg")}):
        a, b = _rgb(da / name), _rgb(db / name)
        if a.shape == b.shape and changed_pct(a, b, top=0.0) < min_changed_pct:
            skipped.append(Path(name).stem)
        else:
            changed.append(name)
    items = []
    for name, a_left in zip(changed, _sides(len(changed), f"{seed}:{level}")):
        pair = [(da / name, a_name), (db / name, b_name)]
        (left, lr), (right, rr) = pair if a_left else pair[::-1]
        items.append({"place": level, "view": Path(name).stem, "left": str(left), "right": str(right),
                      "left_round": lr, "right_round": rr})
    return items, skipped


PAGE_HELP = ('<p class="help">Both pictures show the same spot. Click the one that looks more like a real street: '
             'light, materials, ground, trees, clutter. Keys: <b>1</b> left, <b>2</b> right, <b>0</b> can\'t tell, '
             '<b>&larr;/&rarr;</b> back/next.</p>')
PAGE_CSS = ".row{grid-template-columns:repeat(2,minmax(0,1fr))}.photo,#bm{display:none}"   # no photo column


def write_page(page_dir, items_by_level, a_name, b_name, title, seed=85):
    """A pick page folder of pair_items' items: img/, key.json (tools/realism_pick.py tally and
    coupledcarla/pickjudge.py read it) and index.html (realism_pick's page without the photo). The picture names tell
    the side, not the set. -> the page's items."""
    sys.path.insert(0, str(ROOT / "tools"))
    try:
        import realism_pick
    finally:
        sys.path.remove(str(ROOT / "tools"))
    page = Path(page_dir)
    (page / "img").mkdir(parents=True, exist_ok=True)
    items, digest = [], hashlib.sha1()
    for level, level_items in items_by_level.items():
        for it in level_items:
            names = {}
            for side, tag in (("left", "L"), ("right", "R")):
                names[side] = f"img/{level}_{it['view']}_{tag}.jpg"
                shutil.copyfile(it[side], page / names[side])
                digest.update((page / names[side]).read_bytes())
            items.append({"place": level, "view": it["view"], **names, "left_round": it["left_round"],
                          "right_round": it["right_round"]})
    random.Random(seed).shuffle(items)          # levels mixed
    page_id = f"{a_name}_vs_{b_name}"           # tally reads B from the part after _vs_
    (page / "key.json").write_text(json.dumps({"page": page_id, "a": a_name, "b": b_name, "items": items}, indent=1),
                                   encoding="utf-8")
    text = realism_pick.page_html([{**it, "photo": "", "credit": ""} for it in items], page_id, title)
    text = re.sub(r'<p class="help">.*?</p>', lambda _: PAGE_HELP, text, flags=re.DOTALL)
    text = text.replace("</style>", PAGE_CSS + "\n</style>")
    text = text.replace(realism_pick.html.escape(realism_pick.CREDIT),
                        "Renders: coupled-carla (CARLA digital twins). For internal review only.")
    # the browser keeps choices per key: two pages both called before_vs_after must not share them
    text = text.replace('"realism_pick_" + PAGE;', f'"realism_pick_" + PAGE + "_{digest.hexdigest()[:8]}";')
    (page / "index.html").write_text(text, encoding="utf-8")
    return items
