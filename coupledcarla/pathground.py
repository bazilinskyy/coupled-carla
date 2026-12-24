"""The ground under every way, not only under the car lanes.

carla.Map.generate_waypoints (and so scenery.py's ground squares until 2026-12-24) knows driving lanes only. A cycle path
or footway beside a street is an OpenDRIVE road of its own without one, and a bus lane is of type "restricted", so the
ground squares were kept under the street and lay over the path next to it: 18 of the 21 generated maps measured with
ground squares had ways under them, up to 37 % of a map's cycle paths (Kigali), 17 % in Eindhoven, against almost no
car lane. Here the squares go under every lane the OpenDRIVE has (lane_points): under() at build time, fix_items() once
on an older scenery.json (sceneryfeatures "ground_under_ways"), which takes what stands on a square down with it.
(CARLA's own terrain had the same fault: unreal/patches/OpenDriveGenerator_TerrainUnderPaths.patch.)
"""
import math
from collections import defaultdict

from .odroutline import CARRIAGEWAY, SIDEWALK

WAYS = CARRIAGEWAY | SIDEWALK
CLEAR_M = 0.15      # a square's top lies this far under the way (scenery.ROAD_CLEAR_M)
LOWER_MAX = 0.3     # a square that would sink more is split in four (scenery.LOWER_MAX) ...
TILE_MIN = 10.0     # ... down to this side (scenery.TILE_MIN)
TUNNEL_M = 4.0      # a way deeper than this under the ground runs in a tunnel: the ground stays closed over it
HOUSE_SINK_M = 0.5  # a house goes down this far for ground lowered under one corner only
STANDING = ("tree", "bush", "lamp", "furniture", "sign", "shared", "building", "landmark")
CELL = 20.0


class LaneSurface:
    """Points (x, y, z) on the lanes of a map, CARLA metres: every 2 m along them, their borders and every 1.5 m between."""

    def __init__(self, points):
        import numpy as np
        g = defaultdict(list)
        for p in points:
            g[(int(p[0] // CELL), int(p[1] // CELL))].append(p)
        self.grid = {k: np.array(v, float) for k, v in g.items()}
        self.n = sum(len(v) for v in g.values())

    def near(self, x, y, reach):
        """(n, 3) points within the square of half side `reach` round (x, y)."""
        import numpy as np
        out = [self.grid[(i, j)] for i in range(int((x - reach) // CELL), int((x + reach) // CELL) + 1)
               for j in range(int((y - reach) // CELL), int((y + reach) // CELL) + 1) if (i, j) in self.grid]
        if not out:
            return np.zeros((0, 3))
        p = np.concatenate(out)
        return p[(np.abs(p[:, 0] - x) <= reach) & (np.abs(p[:, 1] - y) <= reach)]


def lane_points(xodr, types=WAYS, step=2.0, version="1.0"):
    """LaneSurface of an OpenDRIVE file (path, text or odroutline roads). version: the catalogue's CARLA: 0.9.x draws no
    surface for a "restricted" lane (placement.paved), so there the ground itself is the footway and stays."""
    from . import odroutline
    if str(version).startswith("0."):
        types = set(types) - {"restricted"}
    return LaneSurface([(x, -y, z) for x, y, z in odroutline.heights(xodr if isinstance(xodr, list) else str(xodr),
                                                                     types, step)])


def under(x, y, T, z, zx, zy, lanes):
    """[(x, y, side, z)]: the ground square (centre, side T, top z there, slopes zx, zy) kept CLEAR_M under the lanes that
    cross it: lowered, or split in four where that would take it down more than LOWER_MAX."""
    p = lanes.near(x, y, T / 2 + 1.0)
    if not len(p):
        return [(x, y, T, z)]
    gap = p[:, 2] - (z + zx * (p[:, 0] - x) + zy * (p[:, 1] - y))
    gap = gap[gap > -TUNNEL_M]
    need = CLEAR_M - float(gap.min()) if len(gap) else 0.0
    if need <= 0.002:
        return [(x, y, T, z)]
    if need > LOWER_MAX and T / 2 >= TILE_MIN:
        return [s for a in (-T / 4, T / 4) for b in (-T / 4, T / 4)
                for s in under(x + a, y + b, T / 2, z + zx * a + zy * b, zx, zy, lanes)]
    return [(x, y, T, z - need)]


def hidden_share(planes, xodr, types=("biking",), step=2.0):
    """(points, points under a ground square) of a map's lanes of these types (planes: scenery.json "ground_planes")."""
    from .placement import GroundSurface
    surf = GroundSurface(planes)
    n = hid = 0
    for cell in lane_points(xodr, set(types), step).grid.values():
        for x, y, z in cell:
            top = surf.z(x, y)
            if top is not None:
                n += 1
                hid += top > z
    return n, hid


def _child_mesh(name, T):
    """The mesh of a quarter of a square: our Dutch paving has one per size, so its pavers keep their size."""
    stem = "SM_CC_NL_Paving_"
    return f"{stem}{int(round(T))}" if name.startswith(stem) else name


def fix_items(data, cat, lanes):
    """Lays the ground squares of a built scenery.json (in place) under the ways, and what stands on them down with them.
    Returns {"lowered", "split", "moved"}."""
    from .placement import GroundSurface
    from .scenery import tile_cover
    from .sceneryfeatures import drop_items, fit_grass, footprint
    planes = [tuple(p) for p in data.get("ground_planes") or ()]
    out = {"lowered": 0, "split": 0, "moved": 0}
    if not planes:
        return out
    old = GroundSurface(planes)
    want = {}
    for k, (x, y, T, z, zx, zy) in enumerate(planes):
        got = under(x, y, T, z, zx, zy, lanes)
        if len(got) > 1 or got[0][3] < z - 0.002:
            want[k] = got
    if not want:
        return out
    items, tiles = data["items"], defaultdict(list)     # square -> its ground items
    for i, it in enumerate(items):
        if it and len(it) > 6 and it[6] == "ground":
            cx, cy = it[8] if len(it) > 8 and it[8] else (it[1], it[2])
            for k in old.grid.get((int(cx // old.CELL), int(cy // old.CELL)), ()):
                px, py, T = planes[k][:3]
                if abs(cx - px) <= T / 2 and abs(cy - py) <= T / 2:
                    tiles[k].append(i)
                    break
    prov = data.get("prov") if isinstance(data.get("prov"), dict) else {}
    prow = prov.get("items") if isinstance(prov.get("items"), list) else None
    index = {m.rsplit(".", 1)[-1]: i for i, m in enumerate(data["meshes"])}
    drop, new, laid = [], [], []
    for k, p in enumerate(planes):
        x, y, T, z, zx, zy = p
        got, mine = want.get(k), tiles.get(k) or []
        name = data["meshes"][items[mine[0]][0]].rsplit(".", 1)[-1] if mine else None
        if got is None or not mine or (len(got) > 1 and any(_child_mesh(name, q[2]) not in cat.by_name for q in got)):
            if got is None or not mine:
                laid.append(p)
                continue
            got = [(x, y, T, min(q[3] - zx * (q[0] - x) - zy * (q[1] - y) for q in got))]
        if len(got) == 1:
            d = got[0][3] - z
            for i in mine:
                items[i][3] = round(items[i][3] + d, 2)
            laid.append((x, y, T, z + d, zx, zy))
            out["lowered"] += 1
            continue
        out["split"] += 1
        tilt = (math.degrees(math.atan(zx)), -math.degrees(math.atan(zy)))
        for qx, qy, qT, qz in got:
            mesh = _child_mesh(name, qT)
            if mesh not in index:
                index[mesh] = len(data["meshes"])
                data["meshes"].append(cat.path(mesh) if hasattr(cat, "path") else cat.by_name[mesh][0])
            for n, ((dx, dy), s) in enumerate(tile_cover(cat.size(mesh), qT)):
                ix, iy, iz, yaw = cat.place(mesh, qx + dx, qy + dy, qz + zx * dx + zy * dy - 0.01 * n, 0.0, s, 0.0, *tilt,
                                            anchor="top")
                new.append(([index[mesh], round(ix, 2), round(iy, 2), round(iz, 2), round(yaw % 360, 1), round(s, 3),
                             "ground", [round(tilt[0], 2), round(tilt[1], 2)], [round(qx + dx, 1), round(qy + dy, 1)]],
                            prow[mine[0]] if prow and mine[0] < len(prow) else None))
            laid.append((qx, qy, qT, qz, zx, zy))
        drop.extend(mine)
    surf = GroundSurface(laid)

    def sunk(x, y):
        a, b = old.z(x, y), surf.z(x, y)
        return (a, b - a) if a is not None and b is not None and b < a - 0.02 else (a, 0.0)

    for it in items:
        if not it or len(it) < 7 or it[6] not in STANDING:
            continue
        x, y = float(it[1]), float(it[2])
        if it[6] == "building":     # with the ground at its middle, as a new build has it (placement.settle), and up to
            poly = footprint(cat, data, it)     # HOUSE_SINK_M for a corner that would hang in the air; not into a cutting
            spots = list(poly.exterior.coords)[:4] if poly is not None else []
            d = min([sunk(x, y)[1]] + [max(sunk(*q)[1], -HOUSE_SINK_M) for q in spots])
        else:
            top, d = sunk(x, y)
            if d and it[6] != "sign":       # (a sign's plate hangs up its post: it goes with the post's spot)
                p = lanes.near(x, y, 0.9)
                on_way = len(p) and abs(float(p[:, 2].min()) - it[3]) < abs(top - it[3])
                if on_way or abs(it[3] - top) > 0.6:
                    d = 0.0
        if d:
            it[3] = round(it[3] + d, 2)
            out["moved"] += 1
    drop_items(data, drop)
    for it, pr in new:
        items_ = data["items"]
        items_.append(it)
        if prow is not None:
            data["prov"]["items"].append(pr)
    data["ground_planes"] = surf.to_list()
    counts = data.setdefault("counts", {})
    counts["ground"] = sum(1 for it in data["items"] if it and len(it) > 6 and it[6] == "ground")
    fit_grass(data, cat)
    return out
