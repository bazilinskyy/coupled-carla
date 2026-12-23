"""tools/frame_ground.py: the check camera's ground (frame48.py's EhvCity void, tiles80 2026-12-23)."""
import importlib.util
from pathlib import Path
from types import SimpleNamespace as NS

_spec = importlib.util.spec_from_file_location(
    "frame_ground", Path(__file__).resolve().parent.parent / "tools" / "frame_ground.py")
_fg = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_fg)
GROUND, ground_share, ray_grid, settle, void_share = (_fg.GROUND, _fg.ground_share, _fg.ray_grid, _fg.settle, _fg.void_share)


class FakeCarla:
    @staticmethod
    def Location(x=0.0, y=0.0, z=0.0):
        return NS(x=x, y=y, z=z)


class FakeWorld:
    """Ground appears once the spectator has been near the camera for `load_after` clock ticks."""

    def __init__(self, load_after):
        self.load_after, self.t, self.spec_at = load_after, 0, None
        spec = NS(set_transform=lambda tf: setattr(self, "spec_at", self.t))
        self.get_spectator = lambda: spec

    def cast_ray(self, a, b):
        loaded = self.spec_at is not None and self.t - self.spec_at >= self.load_after
        return [NS(label="CityObjectLabel.Roads", location=NS(z=0.0))] if loaded else []


def tf(x=0.0, y=0.0, z=2.0, yaw=0.0):
    return NS(location=NS(x=x, y=y, z=z), rotation=NS(yaw=yaw))


def test_ray_grid_lies_in_front_of_the_camera():
    pts = ray_grid(100.0, 50.0, 90.0)
    assert len(pts) == 16 * 13
    assert all(p[1] > 50.0 for p in pts)                    # yaw 90: +y ahead
    assert min(abs(p[0] - 100.0) for p in pts) < 1e-6


def test_ground_share_counts_ground_labels():
    w = FakeWorld(0)
    w.spec_at = 0
    share, labels = ground_share(w, tf(), FakeCarla)
    assert share == 1.0 and labels == {"Roads": 16 * 13}
    assert "Roads" in GROUND and "Buildings" not in GROUND


def test_settle_moves_the_spectator_and_waits_for_the_ground():
    w = FakeWorld(load_after=3)

    def sleep(s):
        w.t += 1

    share, waited, labels = settle(w, tf(), FakeCarla, sleep=sleep, clock=lambda: w.t, timeout=10)
    assert w.spec_at == 0 and share == 1.0 and waited == 3


def test_settle_gives_up_on_a_level_without_ground():
    w = FakeWorld(load_after=99)

    def sleep(s):
        w.t += 5

    share, waited, labels = settle(w, tf(), FakeCarla, sleep=sleep, clock=lambda: w.t, timeout=20)
    assert share == 0.0 and waited == 20 and labels == {"nothing": 16 * 13}


def test_void_share_ignores_buildings_over_the_ground():
    assert void_share({"Roads": 6, "Buildings": 4}) == 0.0
    assert void_share({"Roads": 1, "nothing": 3}) == 0.75
