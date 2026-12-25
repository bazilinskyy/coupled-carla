"""The view check (coupledcarla/viewcheck.py, tools/view_check.py): fake carla, process and server; no network.
Only the tests that read or write pictures need Pillow."""
import json
import re
import signal
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))

import view_check  # noqa: E402

from coupledcarla import pickjudge, viewcheck as vc  # noqa: E402

LEVELS = {"EhvCentre", "DelftCentre", "AmsterdamDam", "TUeCampus", "ZurichHB", "SalamancaPlaza", "HelsinkiSenate",
          "ShibuyaCrossing", "NycMidtown"}
POSES = [{"road": "r1", "name": "Een straat", "x": 10.0, "y": 0.0, "yaw": 0.0},
         {"road": "j9", "name": "junction j9", "x": 50.0, "y": 0.0, "yaw": 0.0, "top": True}]


def test_fixed_views():
    views = vc.load_views()
    assert set(views) == LEVELS and sum(map(len, views.values())) == 58
    for poses in views.values():
        ids = [vc.view_id(p, i) for i, p in enumerate(poses)]
        assert len(set(ids)) == len(ids)
        assert all(re.fullmatch(r"[a-z0-9_]+", i) for i in ids)
    assert vc.view_id({"road": "r106", "name": "Antonie van Hemertstraat"}, 3) == "03_r106_antonie_van_hemertstraat"
    assert vc.view_id({"road": "r12", "name": "夢二通り"}, 1) == "01_r12"


def test_camera_poses():
    lane = {"x": 100.0, "y": 50.0, "z": 2.0, "yaw": 90.0, "lane_width": 3.0}        # heading +y, right is -x
    chase, walk = vc.camera_poses({"x": 0, "y": 0}, lane)
    assert (chase["x"], chase["y"], chase["z"]) == pytest.approx((100.0, 43.0, 4.2))
    assert (chase["yaw"], chase["pitch"], chase["kind"]) == (90.0, -8.0, "chase")
    side = 1.5 + vc.WALK_SIDE_OFFSET_M
    assert (walk["x"], walk["y"], walk["z"]) == pytest.approx((100.0 - side, 47.0, 3.6))
    assert (walk["yaw"], walk["kind"]) == (87.0, "walk")
    top = vc.camera_poses({"x": 1.0, "y": 2.0, "top": True}, lane)[2]
    assert (top["x"], top["y"], top["z"], top["kind"]) == (1.0, 2.0, 42.0, "top")


def frame(value=100, h=64, w=64):
    return np.full((h, w, 3), value, np.uint8)


def test_changed_and_steady():
    a, b = frame(), frame()
    b[:16] = 200                                    # in the top part only
    assert vc.changed_pct(a, b) == 0 and vc.changed_pct(a, b, top=0.0) == 25
    b[48:, :32] = 200
    assert vc.changed_pct(a, b) > 0
    assert vc.changed_pct(a, frame(110), top=0.0) == 0      # within `levels`
    pictures = iter([frame(200), frame(200), frame(200), frame(0)])
    ticks, last, change, still = vc.steady(a, lambda: next(pictures), 0.5, 600)
    assert (ticks, change, still) == (30, 0.0, True) and last[0, 0, 0] == 200
    flip = iter([frame(0), frame(200)] * 10)
    assert vc.steady(a, lambda: next(flip), 0.5, 50)[0::3] == (50, False)
    assert vc.steady(a, None, 0, 600)[0::3] == (0, True)


def test_editor_args():
    assert vc.editor_args("Lvl", 2986, "/e/UnrealEditor", "/p/C.uproject", extra=["-x"]) == [
        "/e/UnrealEditor", "/p/C.uproject", "Lvl", "-game", "-RenderOffScreen", "-nosound", "-unattended",
        "-carla-rpc-port=2986", "-carla-streaming-port=2987", "-carla-secondary-port=2988", "-quality-level=Epic",
        "-carla-road-surface-materials=/Game/CoupledCarla/Paving", "-ExecCmds=carla.OpenDrive.StreetFurniture 0",
        "-x"]


class Proc:
    pid = 4242

    def __init__(self, code=None):
        self.code = code

    def poll(self):
        return self.code

    def wait(self, timeout=None):
        if self.code is None:
            raise subprocess.TimeoutExpired("x", timeout)
        return self.code


class Clock:
    now = 0.0

    def __call__(self):
        return self.now

    def sleep(self, s):
        self.now += s


def server(tmp_path, proc, **kw):
    clock, calls = Clock(), {}

    def popen(args, **options):
        calls.update(options, args=args)
        options["stdout"].write(b"LogInit: hello\nLogRHI: Fatal error: VulkanMemory.cpp\n")
        return proc

    kw.setdefault("taken", lambda p: False)
    s = vc.EditorServer("Lvl", 2986, "ed", "up", tmp_path / "server.log", popen=popen, clock=clock,
                        sleep=clock.sleep, **kw)
    return s, calls


def client_of(names):
    class Client:
        def set_timeout(self, t):
            pass

        def get_server_version(self):
            return "1.0"

        def get_world(self):
            name = names.pop(0)
            if name is None:
                raise RuntimeError("time-out")
            return NS(get_map=lambda: NS(name=name))

    return lambda host, port: Client()


def test_server_start_ready(tmp_path):
    s, calls = server(tmp_path, Proc(), client_factory=client_of([None, "Carla/Maps/Other", "Carla/Maps/Twins/Lvl"]))
    s.start()
    assert calls["start_new_session"] and calls["args"] == s.args
    assert calls["env"]["COUPLED_CARLA_MUTE"] == "1" and calls["env"]["SDL_AUDIODRIVER"] == "dummy"
    assert s.wait_ready(100) is not None
    s, _ = server(tmp_path, Proc(), client_factory=client_of([None] * 100))
    s.start()
    with pytest.raises(vc.ViewCheckError, match="not ready"):
        s.wait_ready(60)


def test_server_refuses_and_dies(tmp_path):
    s, calls = server(tmp_path, Proc(), taken=lambda p: p == 2987)
    with pytest.raises(vc.ViewCheckError, match="2987"):
        s.start()
    assert not calls
    s, _ = server(tmp_path, Proc(code=139))
    s.start()
    with pytest.raises(vc.ViewCheckError, match="Fatal error: VulkanMemory"):
        s.wait_ready(100)


@pytest.mark.parametrize("ignores_term", [False, True])
def test_server_stop(tmp_path, ignores_term):
    proc, sent = Proc(), []

    def killpg(group, sig):
        if proc.code is not None:
            raise ProcessLookupError
        if sig:
            sent.append((group, sig))
            if sig == signal.SIGKILL or not ignores_term:
                proc.code = -sig

    s, _ = server(tmp_path, proc, killpg=killpg)
    s.stop()                                        # never started: nothing signalled
    assert not sent
    s.start()
    s.stop()
    assert sent == [(4242, signal.SIGTERM)] + ([(4242, signal.SIGKILL)] if ignores_term else [])


# ---- a fake carla and server ------------------------------------------------------------------------------------

def transform(location=None, rotation=None):
    return NS(location=location, rotation=rotation)


CARLA = NS(Location=NS, Rotation=NS, Transform=transform, WeatherParameters=NS, LaneType=NS(Driving="driving"),
           command=NS(SpawnActor=lambda bp, tf: ("spawn", tf), DestroyActor=lambda i: ("destroy", i)))


def lane(yaw, left=None):
    return NS(transform=transform(NS(x=10.0, y=0.0, z=0.0), NS(yaw=yaw)), lane_width=3.0, road_id=1,
              lane_type="driving", get_left_lane=lambda: left, get_right_lane=lambda: None)


class Camera:
    def __init__(self, world):
        self.world, self.destroyed, self.put = world, False, None

    def listen(self, put):
        self.put = put

    def stop(self):
        self.put = None

    def destroy(self):
        self.destroyed = True


class World:
    def __init__(self, fail_at=None):
        self.settings = NS(synchronous_mode=False, fixed_delta_seconds=None)
        self.applied, self.cameras, self.frame, self.fail_at = [], [], 0, fail_at

    def get_map(self):
        oncoming = lane(180.0, left=lane(0.0))      # the nearest lane faces the wrong way
        return NS(name="Carla/Maps/Twins/Lvl", get_waypoint=lambda loc, **kw: oncoming)

    def get_settings(self):
        return self.settings

    def apply_settings(self, s):
        self.applied.append((s.synchronous_mode, s.fixed_delta_seconds))

    def set_weather(self, w):
        self.weather = w

    def get_blueprint_library(self):
        return NS(find=lambda name: NS(has_attribute=lambda k: True, set_attribute=lambda k, v: None))

    def get_spectator(self):
        return NS(set_transform=lambda tf: None)

    def spawn_actor(self, bp, tf):
        self.cameras.append(Camera(self))
        return self.cameras[-1]

    def tick(self):
        self.frame += 1
        for cam in self.cameras:
            if cam.put:
                if len(self.cameras) == self.fail_at:
                    raise RuntimeError("camera lost")
                cam.put(NS(frame=self.frame, width=32, height=32, raw_data=bytes(32 * 32 * 4)))
        return self.frame


class Client:
    def __init__(self, world):
        self.world, self.batches = world, []

    def get_world(self):
        return self.world

    def get_server_version(self):
        return "1.0"

    def apply_batch_sync(self, cmds, tick):
        self.batches.append(cmds)
        return [NS(error="", actor_id=7) for _ in cmds]


def render(tmp_path, world, **kw):
    client = Client(world)
    meta = vc.render_level(client, "Lvl", {"Lvl": POSES}, tmp_path, warm=3, prewalk=1, carla=CARLA,
                           save=lambda picture, path: path.write_bytes(b"jpg"), log=lambda s: None, **kw)
    return client, meta


def test_render_level(tmp_path):
    world = World()
    marks = {"meshes": ["/Game/m"], "items": [[0, 11.0, 0.0, 0.0, 0.0, 1.0, "marking"],
                                              [0, 900.0, 0.0, 0.0, 0.0, 1.0, "marking"],
                                              [0, 11.0, 0.0, 0.0, 0.0, 1.0, "tree"]]}
    client, meta = render(tmp_path, world, markings=marks)
    names = sorted(p.name for p in (tmp_path / "Lvl").glob("*.jpg"))
    assert names == ["00_r1_een_straat_chase.jpg", "00_r1_een_straat_walk.jpg", "01_j9_junction_j9_chase.jpg",
                     "01_j9_junction_j9_top.jpg", "01_j9_junction_j9_walk.jpg"]
    assert json.loads((tmp_path / "Lvl" / "views.json").read_text()) == meta
    first = meta["pictures"][0]
    assert (first["kind"], first["ticks"], first["steady"], first["camera"]["yaw"]) == ("chase", 23, True, 0.0)
    assert (meta["server_version"], meta["profile"], meta["complete"], meta["markings"]) == \
        ("1.0", "CoupledReal", True, 1)
    assert world.weather.cloudiness == 20
    assert world.applied == [(True, 0.05), (False, None)]
    assert all(c.destroyed for c in world.cameras) and client.batches[-1] == [("destroy", 7)]


def test_render_level_restores_after_failure(tmp_path):
    world = World(fail_at=2)
    (tmp_path / "Lvl").mkdir()
    stale = tmp_path / "Lvl" / "01_j9_junction_j9_walk.jpg"
    stale.write_bytes(b"old")
    with pytest.raises(RuntimeError, match="camera lost"):
        render(tmp_path, world)
    assert world.applied[-1] == (False, None) and all(c.destroyed for c in world.cameras)
    meta = json.loads((tmp_path / "Lvl" / "views.json").read_text())
    assert not meta["complete"] and len(meta["pictures"]) == 1 and not stale.exists()


def test_fingerprint(tmp_path):
    d = tmp_path / "Carla" / "Maps" / "Twins" / "Lvl"
    d.mkdir(parents=True)
    (d / "Lvl.umap").write_bytes(b"abc")
    s = tmp_path / "Carla" / "Static" / "Road" / "Twins" / "Lvl"
    s.mkdir(parents=True)
    (s / "a.uasset").write_bytes(b"12345")
    assert vc.level_fingerprint(tmp_path, "Lvl") == {"umap_md5": "90015098", "files": 2, "bytes": 8}


# ---- pictures (Pillow) ------------------------------------------------------------------------------------------

def make_sets(tmp_path, n=7):
    image = pytest.importorskip("PIL.Image")
    for side, value in (("before", 50), ("after", 200)):
        d = tmp_path / side / "Lvl"
        d.mkdir(parents=True)
        for i in range(n):
            image.fromarray(frame(value)).save(d / f"v{i}_chase.jpg")
        image.fromarray(frame(90)).save(d / "same_walk.jpg")
    return tmp_path / "before", tmp_path / "after"


def test_pairs_and_page(tmp_path):
    before, after = make_sets(tmp_path)
    items, skipped = vc.pair_items(before, after, "Lvl", "rA", "rB")
    assert len(items) == 7 and skipped == ["same_walk"]
    assert sum(i["left_round"] == "rA" for i in items) in (3, 4)
    assert items == vc.pair_items(before, after, "Lvl", "rA", "rB")[0]
    for it in items:                                # the round goes with its file
        assert ("before" if it["left_round"] == "rA" else "after") in it["left"]
    page = tmp_path / "page"
    vc.write_page(page, {"Lvl": items}, "rA", "rB", "T")
    pid, a, b, got = pickjudge.load_page(page)
    assert (pid, a, b, len(got)) == ("rA_vs_rB", "rA", "rB", 7)
    for it in got:
        assert "photo" not in it and (page / it["left"]).is_file() and (page / it["right"]).is_file()
        assert not re.search("rA|rB", it["left"] + it["right"])
    text = (page / "index.html").read_text()
    assert "picks_" in text and "The photo on the left" not in text and "__" not in text.split("<script>")[0]


def test_cli_list(capsys):
    assert view_check.main(["list"]) == 0
    out = capsys.readouterr().out
    assert all(level in out for level in LEVELS)


def test_cli_page(tmp_path, capsys):
    before, after = make_sets(tmp_path)
    assert view_check.main(["page", str(before), str(after), "--out", str(tmp_path / "pick")]) == 0
    out = capsys.readouterr().out
    assert "7 pairs, 1 skipped as unchanged" in out and "clip_critic.py pick" in out
    assert json.loads((tmp_path / "pick" / "key.json").read_text())["page"] == "before_vs_after"


def test_cli_failed_level_does_not_stop_the_others(capsys):
    def one(level):
        if level == "A":
            raise vc.ViewCheckError("died")
        return {"pictures": []}

    assert view_check._each_level(["A", "B"], one) == 1
    out = capsys.readouterr()
    assert "B: 0 stills" in out.out and "A: FAILED" in out.err


def test_memory_guard_stops_the_server_when_memory_runs_out():
    class Srv:
        stopped = 0

        def stop(self):
            self.stopped += 1

    srv, readings = Srv(), iter([30.0, 3.2])
    guard = vc.MemoryGuard(srv, 4.0, probe=lambda: next(readings))
    assert guard.check() is False and srv.stopped == 0 and guard.tripped is None
    assert guard.check() is True and srv.stopped == 1 and guard.tripped == 3.2
    # a system that does not report its memory never trips; a zero threshold starts no thread
    quiet = vc.MemoryGuard(srv, 4.0, probe=lambda: None)
    assert quiet.check() is False
    with vc.MemoryGuard(srv, 0) as off:
        assert off._thread is None


def test_mem_available_reads_meminfo(tmp_path):
    f = tmp_path / "meminfo"
    f.write_text("MemTotal:       65000000 kB\nMemAvailable:   41943040 kB\n")
    assert vc.mem_available_gb(f) == 40.0
    assert vc.mem_available_gb(tmp_path / "none") is None


def test_pair_items_of_a_variant_level(tmp_path):
    pytest.importorskip("PIL")
    for root, level, grey in (("b", "Place", 40), ("a", "PlaceWin", 200)):
        d = tmp_path / root / level
        d.mkdir(parents=True)
        vc.save_jpg(np.full((64, 96, 3), grey, dtype=np.uint8), d / "00_x_chase.jpg")
    items, skipped = vc.pair_items(tmp_path / "b", tmp_path / "a", "Place", "before", "after", after_level="PlaceWin")
    assert len(items) == 1 and not skipped and items[0]["place"] == "Place"
    assert {Path(items[0]["left"]).parent.name, Path(items[0]["right"]).parent.name} == {"Place", "PlaceWin"}


def test_render_level_with_a_trials_scenery(tmp_path):
    seen = {}

    class Placed:
        def __init__(self, client, world, mdir, sc, log):
            seen.update(mdir=mdir, sc=sc)

        def update(self, points):
            seen["points"] = len(points)

        def destroy(self):
            seen["destroyed"] = True

    _, meta = render(tmp_path, World(), scenery="maps/place", scenery_factory=Placed)
    assert seen == {"mdir": "maps/place", "sc": {}, "points": 5, "destroyed": True}
    assert meta["scenery"] == "maps/place" and meta["complete"]
    # and it is taken away again when a view fails
    seen.clear()
    with pytest.raises(RuntimeError, match="camera lost"):
        render(tmp_path, World(fail_at=2), scenery="maps/place", scenery_factory=Placed)
    assert seen.get("destroyed") is True


def test_dead_server_guard_ends_stuck_work_but_not_work_that_ends_itself():
    import threading
    import time

    class Proc:
        code = None

        def poll(self):
            return self.code

    class Server:
        proc = Proc()

    called = threading.Event()
    codes = []
    with vc.DeadServerGuard(Server, lambda c: (codes.append(c), called.set()), every_s=0.01, grace_s=0.05) as g:
        time.sleep(0.05)
        assert g.died is None and not called.is_set()          # a living server: nothing
        Server.proc.code = -11
        assert called.wait(2.0) and codes == [-11] and g.died == -11

    quiet = []
    Server.proc = Proc()
    with vc.DeadServerGuard(Server, quiet.append, every_s=0.01, grace_s=5.0) as g:
        Server.proc.code = 0
        time.sleep(0.1)                                         # died, and the work ends within the grace time
    time.sleep(0.1)
    assert g.died == 0 and quiet == []

    class NotStarted:
        proc = None

    assert vc.DeadServerGuard(NotStarted, quiet.append).check() is None
