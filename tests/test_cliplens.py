"""Clip QA `lens`: another road user at the camera or filling the frame right in front of it (clipcheck.py)."""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from coupledcarla import clipcheck  # noqa: E402


def row(kind, typ, x, y, z=1.0, yaw=0.0, role=""):
    return {"kind": kind, "role": role, "type": typ, "x": x, "y": y, "z": z, "yaw": yaw, "speed": 1.3,
            "vx": 0.0, "vy": 0.0}


def eye_cam(x=0.0, y=0.0, z=1.72, yaw=0.0):
    return lambda t: (t, x, y, z, yaw, 0.0)


def test_walker_through_the_eye_camera_is_caught():
    # the eindhoven_pedestrian_ehmi case: a crowd walker crosses the participant's eye camera
    frames, times = {}, []
    for i in range(30):
        t = round(i * 0.1, 2)
        times.append(t)
        frames[t] = {"1": row("participant", "walker.pedestrian.0015", 0.0, 0.0, role="pedestrian"),
                     "9": row("walker", "walker.pedestrian.0030", 1.5 - 0.1 * i, 0.2)}
    hits, nearest = clipcheck.lens_intrusions(frames, times, eye_cam(), 80.0, eye_role="pedestrian", t0=0, t1=3)
    assert hits and all(h[1] == "9" for h in hits)
    assert nearest["min_m"] == 0.0 and nearest["actor"] == "9"
    assert not any(h[1] == "1" for h in hits)               # the camera's own walker


def test_walker_passing_at_a_normal_distance_is_fine():
    frames, times = {}, []
    for i in range(30):
        t = round(i * 0.1, 2)
        times.append(t)
        frames[t] = {"9": row("walker", "walker.pedestrian.0030", 3.0 - 0.2 * i, 1.6)}    # 1.6 m beside
    hits, nearest = clipcheck.lens_intrusions(frames, times, eye_cam(), 80.0, t0=0, t1=3)
    assert not hits and nearest["min_m"] > clipcheck.LENS_M


def test_close_in_front_fills_the_frame_behind_does_not():
    frames = {0.0: {"9": row("walker", "walker.pedestrian.0030", 1.1, 0.0)}}       # 0.8 m from its body, in front
    hits, _ = clipcheck.lens_intrusions(frames, [0.0], eye_cam(), 80.0)
    assert hits and hits[0][2][1] is True
    frames = {0.0: {"9": row("walker", "walker.pedestrian.0030", -1.1, 0.0)}}      # same distance behind
    hits, _ = clipcheck.lens_intrusions(frames, [0.0], eye_cam(), 80.0)
    assert not hits


def test_walker_on_another_level_is_not_at_the_lens():
    frames = {0.0: {"9": row("walker", "walker.pedestrian.0030", 0.2, 0.0, z=6.0)}}   # on a bridge above
    hits, _ = clipcheck.lens_intrusions(frames, [0.0], eye_cam(), 80.0)
    assert not hits


def test_vehicle_box_at_the_lens_and_own_car_left_out():
    sizes = {"vehicle.tesla.model3": {"length": 4.7, "width": 2.1, "centre_x": 0.0}}
    frames = {0.0: {"5": row("vehicle", "vehicle.tesla.model3", 2.6, 0.0, z=0.0),
                    "6": row("participant", "vehicle.tesla.model3", -0.5, 0.0, z=0.0, role="driver")}}
    hits, _ = clipcheck.lens_intrusions(frames, [0.0], eye_cam(z=1.2), 80.0, sizes=sizes, targets={"driver"})
    assert [h[1] for h in hits] == ["5"]                    # 0.25 m from the other car's nose


def test_station_viewers_eyes():
    frames = {0.0: {"1": row("participant", "walker.pedestrian.0015", 0.0, 0.0, role="pedestrian"),
                    "9": row("walker", "walker.pedestrian.0030", 0.3, 0.1)}}
    hits, _ = clipcheck.lens_intrusions(frames, [0.0], lambda t: None, 90.0, viewers=("pedestrian",))
    assert [h[1] for h in hits] == ["9"]


def test_point_box_distance():
    box = (0.0, 0.0, 90.0, 2.0, 1.0)            # 4 m long along y, 2 m wide along x
    assert clipcheck.point_box_distance(0.0, 0.0, box) == 0.0
    assert abs(clipcheck.point_box_distance(2.0, 0.0, box) - 1.0) < 1e-9
    assert abs(clipcheck.point_box_distance(0.0, 3.0, box) - 1.0) < 1e-9
