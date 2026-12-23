"""Ground under a check camera, for the package frame check (frame48.py) and any still taken from a script.

A World Partition level that streams its twin (EhvCity) loads cells only around the streaming sources: the
spectator, vehicles, walkers. A sensor camera is none of them. frame48.py spawned its camera at the middle spawn
point, 800 m from the spectator, and took the frame 3 s later: the level's far HLODs (kerbs, lane marks) floated
over a blue-grey void where the road is (EhvCity in pkg53, pkg54 and pkg55; tiles80, 2026-12-23). ``settle`` moves
the spectator onto the camera first and waits until the ground is there; ``ground_share`` is the check itself: the
share of downward rays on a grid in front of the camera that hit a road or ground surface.

    from tools.frame_ground import settle
    share, waited = settle(world, transform, carla)        # before spawning the camera
"""
import math
import time

# CityObjectLabel names of surfaces a street-level camera should stand on or look at
GROUND = {"Roads", "RoadLines", "Sidewalks", "Ground", "Terrain", "Water", "RailTrack", "GuardRail", "Bridge",
          "Static"}


def ray_grid(x, y, yaw_deg, ahead=(5, 80, 5), aside=(-30, 30, 5)):
    """Points (x, y) in front of a camera at (x, y) looking along yaw: ahead from..to every step m, aside likewise."""
    yaw = math.radians(yaw_deg)
    fx, fy, sx, sy = math.cos(yaw), math.sin(yaw), -math.sin(yaw), math.cos(yaw)
    out = []
    for f in range(ahead[0], ahead[1] + 1, ahead[2]):
        for s in range(aside[0], aside[1] + 1, aside[2]):
            out.append((x + f * fx + s * sx, y + f * fy + s * sy))
    return out


def label_name(label):
    return str(label).split(".")[-1]


def ground_share(world, tf, carla, up=40.0, down=60.0):
    """-> (share of rays whose first hit is a ground surface, {label: count}) on ray_grid around tf."""
    z0 = tf.location.z
    labels = {}
    pts = ray_grid(tf.location.x, tf.location.y, tf.rotation.yaw)
    for px, py in pts:
        hit = world.cast_ray(carla.Location(px, py, z0 + up), carla.Location(px, py, z0 - down))
        k = label_name(hit[0].label) if hit else "nothing"
        labels[k] = labels.get(k, 0) + 1
    ground = sum(v for k, v in labels.items() if k in GROUND)
    return (ground / len(pts) if pts else 0.0), labels


def void_share(labels):
    """Share of rays that hit nothing at all (the void; buildings and trees over the ground are not void)."""
    n = sum(labels.values())
    return labels.get("nothing", 0) / n if n else 1.0


def settle(world, tf, carla, min_share=0.6, max_void=0.05, timeout=90.0, step=5.0, sleep=time.sleep,
           clock=time.time):
    """Move the spectator onto tf (a streaming source: the cells around it load) and wait until the ground is
    there (ground_share >= min_share, or at most max_void of the rays hit nothing: a street between buildings) or
    timeout. -> (last ground share, seconds waited, labels)."""
    world.get_spectator().set_transform(tf)
    t0 = clock()
    while True:
        share, labels = ground_share(world, tf, carla)
        waited = clock() - t0
        if share >= min_share or (share > 0 and void_share(labels) <= max_void) or waited >= timeout:
            return share, round(waited, 1), labels
        sleep(step)
