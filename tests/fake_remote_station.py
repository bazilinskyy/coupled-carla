"""remotestation.py with a stand-in carla module: a walker who moves as told and a camera whose pictures change, 25 ticks
a second. Used by test_remote.py; started by the gateway as a station process. The walking speeds that were
applied go to $FAKE_CARLA_LOG as a JSON list."""
import atexit
import json
import os
import sys
import time
import types

import numpy as np

from test_vr_station import fake_carla

carla = fake_carla()
speeds = []


class Walker:
    id, type_id, attributes = 7, "walker.pedestrian.0001", {}
    x = 0.0

    def get_transform(self):
        return carla.Transform(carla.Location(self.x, 0.0, 1.0), carla.Rotation())

    def get_location(self):
        return carla.Location(self.x, 0.0, 1.0)

    def get_velocity(self):
        return carla.Vector3D(speeds[-1] if speeds else 0.0, 0.0)


walker, world = Walker(), carla.world
world.get_actor = lambda i: walker
carla.WalkerControl = lambda direction=None, speed=0.0: types.SimpleNamespace(direction=direction, speed=speed)
carla.command.ApplyWalkerControl = lambda i, c: ("walk", i, c)


def tick(timeout=None):
    time.sleep(0.04)
    world.frame += 1
    for cmd in (carla.batches.pop() if carla.batches else []):
        if cmd[0] == "walk":
            speeds.append(cmd[2].speed)
            walker.x += 0.04 * cmd[2].speed
    carla.batches.clear()
    stamp = types.SimpleNamespace(elapsed_seconds=0.04 * world.frame)
    for cam in world.spawned:
        if cam.cb is not None:
            w, h = int(cam.bp.attrs["image_size_x"]), int(cam.bp.attrs["image_size_y"])
            a = np.zeros((h, w, 4), np.uint8)
            a[:, :, 1] = (np.arange(w) + int(20 * walker.x)) % 256
            cam.cb(types.SimpleNamespace(frame=world.frame, timestamp=stamp.elapsed_seconds, width=w, height=h,
                                         raw_data=a.tobytes()))
    return types.SimpleNamespace(frame=world.frame, timestamp=stamp)


def save():
    with open(os.environ["FAKE_CARLA_LOG"], "w") as f:
        json.dump(speeds, f)


world.wait_for_tick = tick
leave = os._exit


def exit_now(code):                    # the station ends its process at once when the trial is over
    if speeds:
        save()
    leave(code)


os._exit = exit_now
if __name__ == "__main__":
    atexit.register(lambda: save() if speeds else None)
    sys.modules["carla"] = carla
    from coupledcarla import remotestation
    remotestation.main()
