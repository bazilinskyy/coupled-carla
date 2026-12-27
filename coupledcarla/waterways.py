"""Where ships can sail on a built map: fairways by name instead of coordinates, for the scene builder
(scenebuilder.py), as streetindex.py is for streets.

    w = Waterways("maps/halifax", streets)
    w.describe()      -> [{"id": "fairway_1", "length_m": 1430, "width_m": 410, "directions": ["north-west", ...]}]
    w.lane("fairway_1", "north-west", 200)          -> the way of a ship along it, from 200 m on, on her starboard side
    w.lane("fairway_1", "north-east", 700, crosses=True)      -> from shore to shore, 700 m along it

A fairway is the longest straight line through the map's water (scenery.json) with room for a lane either way, each CLEAR_M
from every shore (where the water is too narrow for that: for one lane), and up to two more that lead elsewhere. Ships keep to the starboard side of it, as rule 9 of COLREGs asks in a narrow channel.
The water's depth is not looked at: the map does not know it. Coordinates are those of streetindex.py (metres, y north).
"""
import json
import math
from pathlib import Path

import numpy as np

from .streetindex import compass

GRID_M = 25.0
CLEAR_M = 30.0                # a ship's lane from the nearest shore, everywhere on it
LEAST_M = 500.0               # shorter water is a pond or a dock
SIDES_M = (60.0, 40.0, 20.0, 0.0)          # a ship's lane beside the middle: the first that leaves a fairway LEAST_M long
EDGE_M = 5.0                  # inside the map's edge
OTHERS = 2                    # more fairways than the longest
ELSEWHERE_M, ELSEWHERE_DEG = 250.0, 30.0   # ... which lie this far from it or turn this far away from it


class Waterways:
    def __init__(self, map_dir, streets):
        from .shippilot import Shore
        self.streets, self.fairways, self.shore = streets, {}, None
        try:
            water = json.loads((Path(map_dir) / "scenery.json").read_text(encoding="utf-8")).get("water") or []
        except (OSError, ValueError):
            return
        if not (water and streets.bbox):
            return
        s, w, n, e = streets.bbox
        sw, se, nw, ne = (streets.xy(*c) for c in ((s, w), (s, e), (n, w), (n, e)))
        # what lies inside the map's box of latitudes and longitudes, which is a little turned in metres
        self.box = (max(sw[0], nw[0]) + EDGE_M, max(sw[1], se[1]) + EDGE_M, min(se[0], ne[0]) - EDGE_M,
                    min(nw[1], ne[1]) - EDGE_M)
        size = {}
        for b in water:                              # the level with the most water: the sea or the river
            for r in (b.get("rings") or [])[:1]:
                a = np.asarray([p[:2] for p in r], dtype=float)
                area = abs(np.dot(a[:, 0], np.roll(a[:, 1], -1)) - np.dot(a[:, 1], np.roll(a[:, 0], -1))) / 2
                k = round(float(b.get("level", 0.0)))
                size[k] = size.get(k, 0.0) + area
        if not size:
            return
        level = max(size, key=size.get)
        shore = Shore(water, level, ((min(sw[0], nw[0]), -max(nw[1], ne[1])), (max(se[0], ne[0]), -min(sw[1], se[1]))))
        if shore.known:
            self.shore = shore
            self._find()

    def room(self, points):
        """Metres from each point to the shore, below 0 on land and off the map."""
        p = np.asarray(points, dtype=float).reshape(-1, 2)
        out = self.shore.room(np.column_stack([p[:, 0], -p[:, 1]]))
        off = (p[:, 0] < self.box[0]) | (p[:, 0] > self.box[2]) | (p[:, 1] < self.box[1]) | (p[:, 1] > self.box[3])
        return np.where(off, -1.0, out)

    def _find(self):
        x0, y0, x1, y1 = self.box
        xs, ys = np.arange(x0 + GRID_M / 2, x1, GRID_M), np.arange(y0 + GRID_M / 2, y1, GRID_M)
        gx, gy = np.meshgrid(xs, ys)
        room = self.room(np.column_stack([gx.ravel(), gy.ravel()])).reshape(gx.shape)
        cx, cy, half = (x0 + x1) / 2, (y0 + y1) / 2, math.hypot(x1 - x0, y1 - y0) / 2
        t = np.arange(-half, half, GRID_M)
        for side in SIDES_M:
            self._lines(side, room, (x0, y0, cx, cy), t)
            if self.fairways:
                return

    def _lines(self, side, room, at, t):
        x0, y0, cx, cy = at
        runs, half = [], -t[0]
        for deg in range(0, 180, 5):
            ux, uy = math.cos(math.radians(deg)), math.sin(math.radians(deg))
            for off in np.arange(-half, half, GRID_M):
                px, py = cx + t * ux - off * uy, cy + t * uy + off * ux
                i, j = np.floor((py - y0) / GRID_M).astype(int), np.floor((px - x0) / GRID_M).astype(int)
                on = (i >= 0) & (i < room.shape[0]) & (j >= 0) & (j < room.shape[1])
                for k in (-side, side) if side else ():              # both lanes on the map too
                    sx, sy = px - k * uy, py + k * ux
                    on &= (sx > x0) & (sx < self.box[2]) & (sy > y0) & (sy < self.box[3])
                r = np.full(len(t), -1.0)
                r[on] = room[i[on], j[on]]
                ok = np.concatenate([[False], r >= CLEAR_M + side + GRID_M / 2, [False]])
                turn = np.flatnonzero(ok[1:] != ok[:-1])
                for a, b in zip(turn[::2], turn[1::2]):
                    if (b - a) * GRID_M >= LEAST_M:
                        # of lines about as long as each other, the one with the most water beside it
                        runs.append(((b - a) * GRID_M + min(150.0, float(np.median(r[a:b]))),
                                     (float(px[a]), float(py[a])), (float(px[b - 1]), float(py[b - 1])),
                                     2 * float(np.median(r[a:b])), side))
        runs.sort(key=lambda r: -r[0])
        for _, a, b, width, side in runs:
            if len(self.fairways) > OTHERS:
                break
            if all(self._elsewhere((a, b), (f["a"], f["b"])) for f in self.fairways.values()):
                self.fairways[f"fairway_{len(self.fairways) + 1}"] = {"a": a, "b": b, "width": width, "side": side}

    @staticmethod
    def _elsewhere(p, q):
        def turn(k):
            return math.atan2(k[1][1] - k[0][1], k[1][0] - k[0][0])
        bend = abs(math.degrees(turn(p) - turn(q))) % 180.0
        mid = [((k[0][0] + k[1][0]) / 2, (k[0][1] + k[1][1]) / 2) for k in (p, q)]
        return math.dist(*mid) > ELSEWHERE_M or min(bend, 180.0 - bend) > ELSEWHERE_DEG

    def fairway(self, name):
        if name not in self.fairways:
            raise ValueError(f"there is no fairway {name!r} here; " + (
                f"choose from: {', '.join(self.fairways)}" if self.fairways else "this map has no water for ships"))
        return self.fairways[name]

    def describe(self):
        out = []
        for k, f in self.fairways.items():
            dx, dy = f["b"][0] - f["a"][0], f["b"][1] - f["a"][1]
            out.append({"id": k, "length_m": round(math.hypot(dx, dy)), "width_m": round(f["width"]),
                        "directions": [compass(dx, dy), compass(-dx, -dy)],
                        "directions_across": [compass(-dy, dx), compass(dy, -dx)]})
        return out

    def lane(self, name, towards, at_m, crosses=False):
        """[(x, y), (x, y)]: a ship's way from at_m along the fairway in her direction to its end; crosses: from shore to
        shore over it, at at_m from the fairway's end that lies in its first direction's back."""
        f = self.fairway(name)
        d = next(x for x in self.describe() if x["id"] == name)
        ways = d["directions_across"] if crosses else d["directions"]
        if towards not in ways:
            raise ValueError(f"towards must be {' or '.join(ways)} " + (f"across {name}" if crosses else f"on {name}"))
        a, b = f["a"], f["b"]
        length = math.dist(a, b)
        if not 0.0 <= at_m <= length - 50.0:
            raise ValueError(f"at_m must be between 0 and {length - 50:.0f} on {name}")
        ux, uy = (b[0] - a[0]) / length, (b[1] - a[1]) / length
        if crosses:
            x, y = a[0] + ux * at_m, a[1] + uy * at_m
            vx, vy = (-uy, ux) if towards == ways[0] else (uy, -ux)
            ends = []
            for k in (-1, 1):
                m = np.arange(0.0, 3000.0, 10.0)
                r = self.room(np.column_stack([x + k * m * vx, y + k * m * vy]))
                stop = np.flatnonzero(r < CLEAR_M)
                m = float(m[max(0, stop[0] - 1)]) if len(stop) else 2990.0
                ends.append((x + k * m * vx, y + k * m * vy))
            return ends
        if towards == ways[1]:
            a, b, ux, uy = b, a, -ux, -uy
        off = f["side"]
        sx, sy = uy * off, -ux * off                 # starboard
        return [(a[0] + ux * at_m + sx, a[1] + uy * at_m + sy), (b[0] + sx, b[1] + sy)]

    def fits(self, way, hull, margin_m=10.0):
        """(from, to): the metres of the way that a hull can sail with her whole outline margin_m from the shore: the first
        such stretch, from no further on than her own length; (0, 0): none."""
        from .shippilot import outline, placed
        (ax, ay), (bx, by) = way[0], way[-1]
        length = math.dist(way[0], way[-1])
        if length < 1.0:
            return 0.0, 0.0
        ux, uy = (bx - ax) / length, (by - ay) / length
        m = np.arange(0.0, length + 1.0, GRID_M / 2)
        ring = placed(outline(hull), 0.0, 0.0, math.degrees(math.atan2(-uy, ux)))
        p = (np.column_stack([ax + ux * m, -ay - uy * m])[:, None, :] + ring[None]).reshape(-1, 2)      # CARLA's y
        on = ((p >= self.shore.lo) & (p <= self.shore.hi)).all(axis=1)      # past the map's edge nothing is known
        ok = (~on | (self.shore.room(p) >= margin_m)).reshape(len(m), -1).all(axis=1)
        good = np.flatnonzero(ok[:int(hull.lpp / (GRID_M / 2)) + 2])
        if not len(good):
            return 0.0, 0.0
        bad = np.flatnonzero(~ok[good[0]:])
        return float(m[good[0]]), float(m[good[0] + bad[0] - 1] if len(bad) else length)
