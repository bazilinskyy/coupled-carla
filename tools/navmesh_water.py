"""How much of a level's walker navigation mesh lies in its water: samples a running CARLA server's
get_random_location_from_navigation and counts the points in the level's water bodies (waterguard.py).

    python tools/navmesh_water.py --port 2000 [--levels EhvCentre AmsterdamDam ...] [-n 4000] [--json out.json]

Each level named is loaded (none: the server's current one). A point counts as wet when it lies in a body's outline
and lower than the body's level + 0.3 m (a bridge deck or quay top over the outline is dry); "outline" counts every
point inside an outline, at any height. The water comes from the level's OpenDRIVE (twinWater, TwinModel's water
step) or, with --mapdir, from that map folder's scenery.json "water". A level baked before carla-digitaltwins kept
the water beds out of its navigation mesh has wet points; after that, none (2026-12-07 measurements: README, "Water").
"""
import argparse
import json
import random
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from coupledcarla import waterguard  # noqa: E402


def sample(world, water, n, seed=1):
    """{"points", "wet", "outline", "none", "by_body": {level: wet}, "examples": [[x, y, z, level], ...]}."""
    world.set_pedestrians_seed(int(seed))
    out = {"points": 0, "wet": 0, "outline": 0, "none": 0, "examples": [], "bbox": None}
    xs, ys = [], []
    for _ in range(int(n)):
        loc = world.get_random_location_from_navigation()
        if loc is None:
            out["none"] += 1
            continue
        out["points"] += 1
        xs.append(loc.x)
        ys.append(loc.y)
        level = water.level_at(loc.x, loc.y) if water is not None else None
        if level is None:
            continue
        out["outline"] += 1
        if loc.z < level + waterguard.WET_ABOVE_M:
            out["wet"] += 1
            if len(out["examples"]) < 10:
                out["examples"].append([round(loc.x, 1), round(loc.y, 1), round(loc.z, 2), round(level, 2)])
    if xs:
        out["bbox"] = [round(min(xs)), round(min(ys)), round(max(xs)), round(max(ys))]
    out["wet_share"] = round(out["wet"] / out["points"], 5) if out["points"] else None
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=2000)
    ap.add_argument("--levels", nargs="*", default=[])
    ap.add_argument("-n", type=int, default=4000, help="navigation points per level")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--mapdir", default=None, help="take the water from this map folder's scenery.json instead")
    ap.add_argument("--json", default=None, help="write the results here")
    ap.add_argument("--timeout", type=float, default=600.0)
    a = ap.parse_args()
    import carla
    client = carla.Client(a.host, a.port)
    client.set_timeout(a.timeout)
    results = {}
    for level in a.levels or [None]:
        t0 = time.time()
        world = client.load_world(level) if level else client.get_world()
        name = level or world.get_map().name.split("/")[-1]
        for _ in range(20):       # let the level settle (World Partition streams its cells in)
            world.wait_for_tick(30.0)
        water = waterguard.of_mapdir(a.mapdir) if a.mapdir else waterguard.of_world(world)
        random.seed(a.seed)
        r = sample(world, water, a.n, a.seed)
        r["bodies"] = len(water) if water is not None else 0
        r["seconds"] = round(time.time() - t0, 1)
        results[name] = r
        print(f"{name}: {r['points']} navigation points, {r['wet']} in the water ({100.0 * (r['wet_share'] or 0):.2f} %), "
              f"{r['outline']} inside a water outline at any height, {r['none']} draws without a point; "
              f"{r['bodies']} water bodies; points' bbox {r['bbox']}", flush=True)
        for ex in r["examples"][:3]:
            print(f"    wet: x {ex[0]} y {ex[1]} z {ex[2]} (water level {ex[3]})", flush=True)
    if a.json:
        Path(a.json).write_text(json.dumps(results, indent=1))


if __name__ == "__main__":
    main()
