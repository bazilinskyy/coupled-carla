"""A built map's streets by name, for placing things on them without typing coordinates (the scene assistant,
assistant.py): "on Stationsweg, 60 m along, at the left kerb" becomes a latitude and longitude.

    s = Streets("maps/eindhoven_centre")
    s.find("Stationsplein")                # stretches of road: id, street, length, lanes, crossings, side streets
    s.on_lane("7157413#0", 120)            # (x, y, direction) in the middle of the lane, 120 m along
    s.kerb("7157413#0", 120, "left")       # just off the road on that side
    s.drive("7157413#0", 120, 80, 100)     # a car's way: from 80 m before that point to 100 m after it

Roads come from geo.net.xml (an edge is one direction of a street between two junctions), names, crossings and
landmarks from map.osm (an edge's id starts with its OSM way). x, y are the net's metres, y to the north. Needs
pyproj, no SUMO and no CARLA. A digital twin has no map.osm and is not supported yet.
"""
import difflib
import json
import math
import re
import unicodedata
import xml.etree.ElementTree as ET
from pathlib import Path

KERB_M = 1.0              # a person stands this far off the road's edge
ISLAND_M = 2 * KERB_M     # less room than this between the two halves of a divided street: nowhere to stand between them
MIN_START_M = 5.0         # a car starts at least this far from the end of its first stretch
LANDMARK_KEYS = ("railway", "public_transport", "amenity", "shop", "tourism", "leisure", "office", "building",
                 "historic", "place", "man_made")
COMPASS = ("north", "north-east", "east", "south-east", "south", "south-west", "west", "north-west")
TURN_ORDER = {"s": 0, "R": 1, "L": 1, "r": 2, "l": 3, "t": 9}


def plain(text):
    """Lower case without accents: "Plaza de España" and "plaza de espana" match, and "Straße" and "strasse"."""
    t = unicodedata.normalize("NFKD", str(text or ""))
    return " ".join("".join(c for c in t if not unicodedata.combining(c)).casefold().split())


def compass(dx, dy):
    return COMPASS[int(round(math.degrees(math.atan2(dx, dy)) / 45.0)) % 8]


def heading(dx, dy):
    """Compass degrees of a direction (net metres, y north)."""
    return round(math.degrees(math.atan2(dx, dy)) % 360.0, 1)


def _length(pts):
    return sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))


def along(pts, s):
    """(x, y, ux, uy): the point s metres along a polyline and its direction there (clamped to its ends)."""
    s = max(0.0, s)
    segs = [(a, b, math.dist(a, b)) for a, b in zip(pts, pts[1:]) if math.dist(a, b) > 1e-6]
    for i, (a, b, d) in enumerate(segs):
        if s <= d or i == len(segs) - 1:
            u = min(1.0, s / d)
            return a[0] + (b[0] - a[0]) * u, a[1] + (b[1] - a[1]) * u, (b[0] - a[0]) / d, (b[1] - a[1]) / d
        s -= d
    raise ValueError("a road without a length")


def project(pts, x, y):
    """(metres along the polyline, distance to it, signed offset: + is left of its direction) of the nearest point."""
    best, acc = None, 0.0
    for a, b in zip(pts, pts[1:]):
        d = math.dist(a, b)
        if d < 1e-6:
            continue
        ux, uy = (b[0] - a[0]) / d, (b[1] - a[1]) / d
        t = min(d, max(0.0, (x - a[0]) * ux + (y - a[1]) * uy))
        px, py = a[0] + ux * t, a[1] + uy * t
        off = math.hypot(x - px, y - py)
        if best is None or off < best[1]:
            best = (acc + t, off, math.copysign(off, ux * (y - a[1]) - uy * (x - a[0])))
        acc += d
    return best


def _cars(lane):
    allow, dis = lane.get("allow"), lane.get("disallow")
    if allow is not None:
        return bool({"passenger", "all"} & set(allow.split()))
    return not ({"passenger", "all"} & set((dis or "").split()))


def _walk_only(lane):
    return set((lane.get("allow") or "").split()) == {"pedestrian"}


class Road:
    """One direction of a street between two junctions."""

    def __init__(self, el):
        self.id, self.a, self.b = el.get("id"), el.get("from"), el.get("to")
        self.kind = (el.get("type") or "").replace("highway.", "")
        self.lanes = []              # (points, width, cars, only pedestrians), the outermost lane first
        for ln in el.findall("lane"):
            pts = [tuple(float(v) for v in p.split(",")[:2]) for p in ln.get("shape", "").split()]
            self.lanes.append((pts, float(ln.get("width") or 3.2), _cars(ln), _walk_only(ln)))
            if _cars(ln):
                self.speed_kmh = round(float(ln.get("speed", 13.9)) * 3.6)
        car = next((ln for ln in self.lanes if ln[2]), None)
        self.car = car is not None
        self.line = (car or self.lanes[0])[0] if self.lanes else []
        self.length = _length(self.line)
        m = re.match(r"-?(\d+)", self.id)
        self.way = m.group(1) if m else None
        self.name = None

    @property
    def n_cars(self):
        return sum(1 for ln in self.lanes if ln[2])


class Streets:
    def __init__(self, map_dir):
        from pyproj import Transformer
        self.dir = Path(map_dir)
        net = ET.parse(self.dir / "geo.net.xml").getroot()
        loc = net.find("location")
        self.off = tuple(float(v) for v in loc.get("netOffset").split(","))
        proj = loc.get("projParameter")
        self._fwd = Transformer.from_crs("EPSG:4326", proj, always_xy=True)
        self._inv = Transformer.from_crs(proj, "EPSG:4326", always_xy=True)
        self.roads = {}
        for el in net.findall("edge"):
            if el.get("function") in (None, "normal"):
                r = Road(el)
                if r.lanes and r.length > 0.5:
                    self.roads[r.id] = r
        self.lit = {j.get("id") for j in net.findall("junction") if "traffic_light" in (j.get("type") or "")}
        self.next, self.prev = {}, {}
        for c in net.findall("connection"):
            a, b = self.roads.get(c.get("from")), self.roads.get(c.get("to"))
            if not (a and b and a.car and b.car):
                continue
            try:
                if not (a.lanes[int(c.get("fromLane"))][2] and b.lanes[int(c.get("toLane"))][2]):
                    continue
            except (IndexError, TypeError, ValueError):
                continue
            turn = c.get("dir") or "s"
            for table, k, v in ((self.next, a.id, b.id), (self.prev, b.id, a.id)):
                got = table.setdefault(k, {})
                if v not in got or TURN_ORDER.get(turn, 5) < TURN_ORDER.get(got[v], 5):
                    got[v] = turn
        self.at_node = {}
        for r in self.roads.values():
            for n in {r.a, r.b}:
                self.at_node.setdefault(n, []).append(r)
        meta = json.loads((self.dir / "meta.json").read_text(encoding="utf-8")) \
            if (self.dir / "meta.json").exists() else {}
        self.bbox, self.lefthand = meta.get("bbox"), bool(meta.get("lefthand"))
        self.crossings, self.landmarks = [], []
        self._halves_at = {}
        self._osm()

    # -- coordinates

    def xy(self, lat, lon):
        x, y = self._fwd.transform(lon, lat)
        return x + self.off[0], y + self.off[1]

    def latlon(self, x, y):
        lon, lat = self._inv.transform(x - self.off[0], y - self.off[1])
        return round(lat, 7), round(lon, 7)

    def inside(self, x, y):
        if not self.bbox:
            return True
        lat, lon = self.latlon(x, y)
        s, w, n, e = self.bbox
        return s <= lat <= n and w <= lon <= e

    def distance(self, lat, lon, kind="car"):
        """Metres to the nearest lane (validate.check's `roads`), None beyond 200 m."""
        x, y = self.xy(lat, lon)
        best = min((project(ln[0], x, y)[1] for r in self.roads.values() for ln in r.lanes
                    if len(ln[0]) > 1 and (ln[2] or kind != "car")), default=None)
        return best if best is not None and best <= 200.0 else None

    # -- names

    def _osm(self):
        f = self.dir / "map.osm"
        if not f.exists():
            return
        names, nodes, marks = {}, {}, []
        for el in ET.parse(f).getroot():
            if el.tag not in ("node", "way"):
                continue
            tags = {t.get("k"): t.get("v") for t in el.findall("tag")}
            if el.tag == "node":
                nodes[el.get("id")] = (float(el.get("lat")), float(el.get("lon")))
                if tags.get("highway") == "crossing":
                    self.crossings.append((nodes[el.get("id")], tags.get("crossing") == "traffic_signals"))
            name = tags.get("name:en") or tags.get("name")
            if el.tag == "way" and "highway" in tags:
                names[el.get("id")] = tags.get("name") or tags.get("name:en")
                if tags.get("name:en") and tags.get("name") and tags["name:en"] != tags["name"]:
                    names[el.get("id")] = f"{tags['name']} ({tags['name:en']})"
            elif name:
                what = next((tags[k] if tags[k] != "yes" else k for k in LANDMARK_KEYS if k in tags), None)
                refs = [n.get("ref") for n in el.findall("nd")] or [el.get("id")]
                if what:
                    marks.append((name, tags.get("name") or name, what.replace("_", " "), refs))
        for r in self.roads.values():
            r.name = names.get(r.way)
        for en, local, what, refs in marks:
            pts = [self.xy(*nodes[n]) for n in refs if n in nodes]
            if pts:
                self.landmarks.append((en, local, what, sum(p[0] for p in pts) / len(pts),
                                       sum(p[1] for p in pts) / len(pts)))
        self.crossings = [(*self.xy(*p), lit) for p, lit in self.crossings]

    def road(self, road_id):
        r = self.roads.get(str(road_id))
        if r is None:
            near = difflib.get_close_matches(str(road_id), list(self.roads), n=1)
            raise ValueError(f"there is no road {road_id!r} on this map; use a road id that find_roads gave"
                             + (f" (nearest: {near[0]})" if near else ""))
        return r

    def label(self, r):
        return r.name or f"an unnamed {r.kind.replace('_', ' ') or 'road'}"

    def opposite(self, r):
        """The other direction of the same stretch, or None (one-way)."""
        for o in self.at_node.get(r.a, []):
            if o.a == r.b and o.b == r.a and o.way == r.way and o is not r:
                return o
        return None

    def side_streets(self, node, r):
        out = []
        for o in self.at_node.get(node, []):
            if o.car and o.way != r.way and o.name and o.name != r.name and o.name not in out:
                out.append(o.name)
        return out[:3]

    def crossings_on(self, r):
        """[(metres along, has lights)] of the marked crossings on this stretch."""
        out = []
        for x, y, lit in self.crossings:
            s, d, _ = project(r.line, x, y)
            if d < 6.0 and 1.0 < s < r.length - 1.0 and all(abs(s - q) > 4.0 for q, _ in out):
                out.append((round(s), lit))
        return sorted(out)

    def describe(self, r):
        a, b = r.line[0], r.line[-1]
        o = self.opposite(r)
        d = {"road": r.id, "street": self.label(r), "length_m": round(r.length),
             "drives_towards": compass(b[0] - a[0], b[1] - a[1]), "lanes_this_way": r.n_cars,
             "cars_drive": "both ways" if o is not None and o.car else "one way only",
             "other_direction": o.id if o is not None and o.car else None, "speed_limit_kmh": r.speed_kmh,
             "kind": r.kind, "starts_at": self.side_streets(r.a, r), "ends_at": self.side_streets(r.b, r),
             "road_width_m": round(sum(self.edges(r.id, r.length / 2)[4:]), 1), "traffic_light_at_end": r.b in self.lit}
        half = self.other_half(r, r.length / 2)
        if half is not None:
            where = f"the other half is {half.id} ({self.label(half)}): somebody who crosses here "
            d["one_half_of_a_divided_street"] = where + ("ends on the island between the two" if
                                                         self.island(r, r.length / 2) else
                                                         "crosses both, there is no island between them")
        d["marked_crossings_at_m"] = [s for s, _ in self.crossings_on(r)] or "none"
        return d

    def spot(self, road_id, at_m, near=None):
        """The place at_m along a road in words, from the map alone. near: (name, x, y) of a landmark to measure to."""
        r = self.road(road_id)
        x, y, _, _ = along(r.line, at_m)
        o, half = self.opposite(r), self.other_half(r, at_m)
        ways = "cars drive both ways" if o is not None and o.car else "cars drive one way only" if half is None else \
            "one side of a divided street" if self.island(r, at_m) else "cars drive both ways, no island between them"
        cr = [abs(s - at_m) for s, _ in self.crossings_on(r)]
        mark = "no marked crossing on this stretch" if not cr else "at a marked crossing" if min(cr) <= 5 else \
            f"no marked crossing here, the nearest {min(cr):.0f} m along the street"
        out = [ways, f"{sum(self.edges(r.id, at_m)[4:]):.1f} m of road to cross", f"speed limit {r.speed_kmh:g} km/h", mark]
        if near:
            d = math.hypot(near[1] - x, near[2] - y)
            out.append(f"about {round(d, -1):.0f} m from {near[0]} in a straight line")
        return f"{self.label(r)}: " + ", ".join(out)

    def other_half(self, r, at_m, within=20.0):
        """The nearest road beside this one that runs the other way without being its opposite direction (a divided
        street is two one-way roads on the map), or None."""
        x, y, ux, uy = along(r.line, at_m)
        own, best = {r.id, getattr(self.opposite(r), "id", None)}, None
        for q in self.roads.values():
            if not q.car or q.id in own or "link" in q.kind or "service" in q.kind:
                continue
            s, d, _ = project(q.line, x, y)
            if d < within and 1.0 < s < q.length - 1.0 and (best is None or d < best[0]):
                _, _, vx, vy = along(q.line, s)
                if ux * vx + uy * vy < -0.8:
                    best = (d, q)
        return best[1] if best else None

    def landmark(self, query, exact=False):
        """(name, what, x, y) of the best matching landmark, or None."""
        q, best = plain(query), None
        for en, local, what, x, y in self.landmarks:
            for n in (plain(en), plain(local)):
                score = 1.0 if n == q else 0.9 if q in n else 0.7 if plain(what) == q else \
                    difflib.SequenceMatcher(None, q, n).ratio() * 0.9
                if score >= 0.68 and (best is None or score > best[0]):
                    best = (score, en, what, x, y)
        return best[1:] if best and (best[0] == 1.0 or not exact) else None

    def find(self, query="", min_length_m=60.0, two_way=None, limit=8):
        """(stretches [describe()], what the search went by). A street's name first, else a landmark's (its nearest
        streets), else the longest named streets. One direction of each stretch; the other is other_direction."""
        q, near = plain(query), None
        roads = [r for r in self.roads.values() if r.car and "link" not in r.kind
                 and self.inside(*along(r.line, r.length / 2)[:2])]
        every = roads
        roads = [r for r in roads if r.length >= min_length_m]
        if two_way is not None:
            roads = [r for r in roads if (self.opposite(r) is not None and self.opposite(r).car) == two_way]
        by, key = "the longest streets", lambda r: (r.name is None, -r.length)
        if q:
            hits, how = [r for r in roads if r.name and q in plain(r.name)], "street name"
            if not hits:
                hits = [r for r in every if r.name and q in plain(r.name)]
                how = "street name, but no stretch is as long or of the kind you asked for"
            if not hits and not self.landmark(query, exact=True):
                how = "a street with a similar name"
                close = difflib.get_close_matches(q, {plain(r.name) for r in roads if r.name}, n=1, cutoff=0.75)
                hits = [r for r in roads if close and plain(r.name) == close[0]]
            if hits:
                roads, by, key = hits, how, lambda r: -r.length
            else:
                m = self.landmark(query)
                if m is None:
                    return [], "nothing by that name"
                name, what, x, y = m
                roads = [r for r in roads if project(r.line, x, y)[1] < 400.0]
                near = (x, y)
                by, key = f"streets nearest to {name} ({what})", lambda r: project(r.line, x, y)[1]
        out, seen = [], set()
        for r in sorted(roads, key=key):
            o = self.opposite(r)
            if r.id in seen or (o is not None and o.id in seen):
                continue
            seen.add(r.id)
            out.append(self.describe(r))
            if near:
                out[-1]["metres_from_it"] = round(project(r.line, *near)[1])
            if len(out) >= limit:
                break
        return out, by

    # -- places on a road

    def on_lane(self, road_id, at_m):
        r = self.road(road_id)
        if not r.car:
            raise ValueError(f"cars cannot drive on {road_id} ({self.label(r)})")
        self.check_at(r, at_m)
        return along(r.line, at_m)

    def check_at(self, r, at_m):
        if not 0 <= at_m <= r.length:
            raise ValueError(f"{at_m:g} m is off this stretch: {r.id} ({self.label(r)}) is {r.length:.0f} m long")

    def _across(self, roads, x, y, ux, uy):
        """(rightmost, leftmost): how far the lanes of these roads reach beside a point, + to the left, or None."""
        out = []
        for q in roads:
            for pts, w, _, walk in (q.lanes if q is not None else ()):
                if walk or len(pts) < 2:
                    continue
                s, d, _ = project(pts, x, y)
                if d > 30.0:
                    continue
                px, py, _, _ = along(pts, s)
                off = (px - x) * -uy + (py - y) * ux            # + left
                out += [off - w / 2, off + w / 2]
        return (min(out), max(out)) if out else None

    def _halves(self, r, at_m):
        """(reach of this road's lanes, reach of the other half's or None, metres between them) at a place."""
        key = (r.id, round(at_m, 1))
        if key not in self._halves_at:
            x, y, ux, uy = along(r.line, at_m)
            own = self._across((r, self.opposite(r)), x, y, ux, uy) or (0.0, 0.0)
            own = (min(-1.5, own[0]), max(1.5, own[1]))
            h = self.other_half(r, at_m)
            far = h and self._across((h, self.opposite(h)), x, y, ux, uy)
            gap = max(far[0] - own[1], own[0] - far[1]) if far else None
            self._halves_at[key] = own, far or None, gap
        return self._halves_at[key]

    def island(self, r, at_m):
        """Is there room to stand between this road and the other half of its divided street?"""
        gap = self._halves(r, at_m)[2]
        return gap is not None and gap >= ISLAND_M

    def edges(self, road_id, at_m):
        """(x, y, ux, uy, left, right): a point on the lane, its direction, and how far the road reaches to either
        side of it there (both directions' lanes, cycle lanes included, pavements not). The other half of a divided
        street belongs to it unless an island lies between: Eindhoven's Stationsplein is two one-way roads side by side,
        and a crossing of one of them ended on the lane of the other, where the car waited for good (2026-12-27)."""
        r = self.road(road_id)
        self.check_at(r, at_m)
        x, y, ux, uy = along(r.line, at_m)
        own, far, gap = self._halves(r, at_m)
        if far and gap < ISLAND_M:
            own = (min(own[0], far[0]), max(own[1], far[1]))
        return x, y, ux, uy, own[1], -own[0]

    def on_road(self, x, y):
        """The road with car lanes on one of whose lanes a point lies, or None."""
        for r in self.roads.values():
            for pts, w, _, walk in (r.lanes if r.car else ()):
                if not walk and len(pts) > 1 and project(pts, x, y)[1] < w / 2:
                    return r
        return None

    def kerb(self, road_id, at_m, side, extra=0.0):
        """(x, y) just off the road on the left or right side, seen in the road's own direction."""
        x, y, ux, uy, left, right = self.edges(road_id, at_m)
        o = (left + KERB_M + extra) if side == "left" else -(right + KERB_M + extra)
        return x - uy * o, y + ux * o

    # -- a car's way

    def _go(self, table, r, seen):
        """The stretch that goes on straightest (or keeps the street's name), or None."""
        opts = [(TURN_ORDER.get(t, 5), self.roads[i].name != r.name, i) for i, t in table.get(r.id, {}).items()
                if t != "t" and i not in seen]
        return self.roads[min(opts)[2]] if opts else None

    def drive(self, road_id, at_m, before_m, after_m):
        """A way through the point at_m on a road, straight on at junctions: {points [(x, y)], roads [(id, start on
        it, end on it)], before_m, after_m (what the map allows), lights (junctions with traffic lights before the
        point)}."""
        r = self.road(road_id)
        self.on_lane(road_id, at_m)
        legs, seen, lights = [[r, max(0.0, at_m - before_m), min(r.length, at_m + after_m)]], {r.id}, 0
        left = before_m - at_m
        while left > 0:
            p = self._go(self.prev, legs[0][0], seen)
            if p is None or not self.inside(*along(p.line, max(0.0, p.length - left))[:2]):
                break
            lights += p.b in self.lit
            seen.add(p.id)
            legs.insert(0, [p, max(0.0, p.length - left), p.length])
            left -= p.length
        first = legs[0]
        if first[0] is not r and first[2] - first[1] < MIN_START_M:      # too short a bit to start on
            legs.pop(0)
        rest = after_m - (r.length - at_m)
        while rest > 0:
            n = self._go(self.next, legs[-1][0], seen)
            if n is None or not self.inside(*along(n.line, min(n.length, rest))[:2]):
                break
            seen.add(n.id)
            legs.append([n, 0.0, min(n.length, rest)])
            rest -= n.length
        pts = []
        for i, (q, a, b) in enumerate(legs):
            want = [a] if i == 0 else [(a + b) / 2]
            if q is r:
                want = [a, at_m] if i == 0 else [at_m]
            if i == len(legs) - 1:
                want.append(b)
            for s in want:
                x, y = along(q.line, s)[:2]
                if not pts or math.dist(pts[-1], (x, y)) > 2.0:
                    pts.append((x, y))
        k = next(i for i, leg in enumerate(legs) if leg[0] is r)
        return {"points": pts, "roads": [(q.id, a, b) for q, a, b in legs], "lights": lights,
                "before_m": sum(b - a for _, a, b in legs[:k]) + at_m - legs[k][1],
                "after_m": legs[k][2] - at_m + sum(b - a for _, a, b in legs[k + 1:])}

    def reach(self, way, x, y, within=12.0):
        """Metres driven along a drive() until it is abreast of (x, y), or None when it does not pass there."""
        acc, best = 0.0, None
        for rid, a, b in way["roads"]:
            s, d, _ = project(self.roads[rid].line, x, y)
            if d <= within and a <= s <= b and (best is None or d < best[0]):
                best = (d, acc + s - a)
            acc += b - a
        return best[1] if best else None

    def line_of(self, way):
        """The drive's own line, for the picture."""
        out = []
        for rid, a, b in way["roads"]:
            r, acc = self.roads[rid], 0.0
            out.append(along(r.line, a)[:2])
            for p, q in zip(r.line, r.line[1:]):
                acc += math.dist(p, q)
                if a < acc < b:
                    out.append(q)
            out.append(along(r.line, b)[:2])
        return out
