"""Walkers stay out of the water: a point test against the map's water bodies.

A twin baked with TwinModel's water step (carla-digitaltwins twinmodel/water.py, 2026-12-05) burns its rivers, canals
and ponds down to a bed and lays an overlap-only water surface over them. The walker navigation mesh that the bake
builds (UE's RecastNavMesh, World Partition navigation data) is made from blocking collision only, so it did not see
the surface and covered the bed: get_random_location_from_navigation gave spots on the canal floor and
WalkerAIController routed walkers across it (2026-12-07, tools/navmesh_water.py: 7.05 % of AmsterdamDam's navigation
points, 4.85 % of ZurichHB's, 0.25 % of EhvCentre's, none of ShibuyaCrossing's narrow channel). carla-digitaltwins'
bake now keeps the bed out of the navigation mesh (bake_level.NAV_EXCLUDED_KINDS; ue/water_navmesh.py for a level
baked before); this module is the guard for levels and packages that still have the old mesh, and for the crowd's
own kerb lines (crowdpeds.kerb_segments), drawn from SUMO's lanes, which ran over the water's edge beside quay roads
(578 of AmsterdamDam's 12,540 kerb samples, 214 of Eindhoven's 26,136, 11 of Shibuya's 11,274).

The water is scenery.json "water" ([{level, rings: [[[x, y], ...], ...]}], CARLA metres: the level's twinWater copied
by levelwater.py, or a generated map's own water bodies from scenery.py), else the map.xodr's twinWater; on a running
server the level's OpenDRIVE (world.get_map().to_opendrive()). A point is in a body when it lies inside an odd number
of the body's rings (outlines and islands), and in the water when it is also lower than the body's level plus
WET_ABOVE_M: a bridge deck over the water and a quay top stand well above it, a bank under the surface does not.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

WET_ABOVE_M = 0.3       # a point up to this far over a body's level is still wet (the shore under the ripples)
CELL_M = 25.0           # grid cell of the ring index


def point_in_ring(x, y, ring):
    """Whether (x, y) is inside the closed ring [[x, y], ...] (even-odd)."""
    inside = False
    j = len(ring) - 1
    for i in range(len(ring)):
        xi, yi = ring[i][0], ring[i][1]
        xj, yj = ring[j][0], ring[j][1]
        if (yi > y) != (yj > y) and x < (xj - xi) * (y - yi) / (yj - yi) + xi:
            inside = not inside
        j = i
    return inside


class Water:
    """The water bodies [{level, rings}] (CARLA x, y, z) with a grid over their rings' bounding boxes."""

    def __init__(self, bodies, cell=CELL_M):
        self.cell = float(cell)
        self.levels, self.rings, self.grid = [], [], {}
        for b in bodies or []:
            try:
                level = float(b["level"])
            except (KeyError, TypeError, ValueError):
                continue
            k = len(self.levels)
            self.levels.append(level)
            for ring in b.get("rings") or []:
                if len(ring) < 3:
                    continue
                xs, ys = [p[0] for p in ring], [p[1] for p in ring]
                box = (min(xs), min(ys), max(xs), max(ys))
                r = len(self.rings)
                self.rings.append((k, box, ring))
                for gx in range(int(math.floor(box[0] / self.cell)), int(math.floor(box[2] / self.cell)) + 1):
                    for gy in range(int(math.floor(box[1] / self.cell)), int(math.floor(box[3] / self.cell)) + 1):
                        self.grid.setdefault((gx, gy), []).append(r)

    def __len__(self):
        return len(self.levels)

    def level_at(self, x, y):
        """The level of the body (x, y) lies in (CARLA x, y), or None on land."""
        hits = {}
        for r in self.grid.get((int(math.floor(x / self.cell)), int(math.floor(y / self.cell))), ()):
            k, (x0, y0, x1, y1), ring = self.rings[r]
            if x0 <= x <= x1 and y0 <= y <= y1 and point_in_ring(x, y, ring):
                hits[k] = hits.get(k, 0) + 1
        inside = [k for k, n in hits.items() if n % 2]
        return max(self.levels[k] for k in inside) if inside else None

    def wet(self, x, y, z=None, above=WET_ABOVE_M):
        """Whether (x, y) (CARLA) is in a water body, and with z also lower than its level + above (z None: the
        outline alone, for a point on the ground whose height is not known)."""
        level = self.level_at(x, y)
        if level is None:
            return False
        return z is None or z < level + above


def of_bodies(bodies):
    """Water of a [{level, rings}] list, or None when it has no ring."""
    w = Water(bodies)
    return w if w.rings else None


def of_mapdir(mdir):
    """The map folder's water: scenery.json "water", else map.xodr's twinWater; None without any."""
    if not mdir:
        return None
    mdir = Path(mdir)
    try:
        bodies = json.loads((mdir / "scenery.json").read_text()).get("water") or []
    except (OSError, ValueError, AttributeError):
        bodies = []
    if not bodies:
        from . import levelwater
        bodies = levelwater.of_mapdir(mdir)
    return of_bodies(bodies)


def of_world(world, mdir=None):
    """The water of the map folder (scenery.json "water", which levelxodr.check keeps in step with the level each
    run), else of the running level's OpenDRIVE (twinWater; a large text, fetched only then); None without."""
    from . import levelwater
    got = of_mapdir(mdir)
    if got is not None:
        return got
    try:
        bodies = levelwater.read(world.get_map().to_opendrive())
    except Exception:       # noqa: BLE001 - a server without the map or a stub world
        bodies = []
    return of_bodies(bodies)


def kerb_test(water, to_carla=None):
    """(x, y) -> bool for SUMO net x, y (CARLA x, -y unless to_carla says otherwise): in a water body's outline (no
    height: the crowd's kerbs are lines on the plan), or None without water. crowdpeds.clean_kerbs keeps a kerb on a
    bridge (its road's middle over the water too) and moves or drops one whose road runs beside the water."""
    if water is None:
        return None
    to_carla = to_carla or (lambda x, y: (x, -y))

    def wet(x, y):
        cx, cy = to_carla(x, y)
        return water.level_at(cx, cy) is not None
    return wet


def dry_location(world, water, tries=20, sample=None):
    """A navigation point (world.get_random_location_from_navigation, or sample()) that is not in the water: up to
    tries draws; None when the level has no navigation mesh or every draw was wet."""
    draw = sample or world.get_random_location_from_navigation
    for _ in range(max(1, int(tries))):
        loc = draw()
        if loc is None:
            return None
        if water is None or not water.wet(loc.x, loc.y, loc.z):
            return loc
    return None
