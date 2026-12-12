"""Where the cycle paths are, so that walkers keep off them (cycle77, 2026-12-12).

In the Netherlands, and most places with cycle tracks, the cycle path and the footway are separate: people walk on
the footway and cross the cycle path only at a crossing or to reach a door. The crowd's kerb lines
(crowdpeds.kerb_segments) were drawn 1.5 m beyond the outer car lane of the net, which on a street with a cycle track
beside the carriageway is the cycle track itself: Pavlo's review of twin_eindhoven (Parklaan, 2026-12-12) showed
walkers strolling along the red fietspad, and the re-film from main 1f4384f had 3,118 of 3,475 walker samples near
the car on the twin's sidewalk lane that lies on the BGT fietspad.

The cycle surfaces of a map, in geo.net x, y (CARLA x, -y), from what the map folder already holds:

  bike lanes   map.net.xml's lanes for bikes only: the OpenDRIVE's biking lanes and the OSM cycle tracks
               (cycletracks.py), each its lane width wide
  BGT          the Dutch BGT's wegdeel "fietspad" surfaces (real/bgt.json, bgt.py; the twins' red asphalt is painted
               from the same register); its "voetpad", "voetpad op trap" and "voetgangersgebied" surfaces are the
               walk surfaces a walker pushed off a cycle path goes to when one is in reach

Pure Python + shapely; no CARLA, no SUMO (map.net.xml is read as XML). Nothing here knows a place.
"""
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

MARGIN_M = 0.4           # a walker keeps this far off a cycle path
PUSH_MAX_M = 6.0         # a kerb sample on a cycle path moves at most this far away from its road
PUSH_STEP_M = 0.25
BGT_CYCLE = {"fietspad"}
BGT_WALK = {"voetpad", "voetpad op trap", "voetgangersgebied"}


def _bike_only(allow, disallow):
    if allow:
        a = set(allow.split())
        return "bicycle" in a and not (a & {"passenger", "bus", "taxi", "delivery", "truck"})
    return False


def bike_lanes(net_path, offset=(0.0, 0.0)):
    """[(points, width)] of the bike-only lanes of a SUMO net (not junction-internal), moved by -offset (map.net.xml
    -> geo.net x, y: offset = map.net's location offset minus geo.net's)."""
    out = []
    ox, oy = offset
    for _, el in ET.iterparse(str(net_path)):
        if el.tag != "edge":
            continue
        if el.get("function") != "internal":
            for ln in el.findall("lane"):
                if not _bike_only(ln.get("allow"), ln.get("disallow")):
                    continue
                pts = []
                for p in (ln.get("shape") or "").split():
                    v = p.split(",")
                    pts.append((float(v[0]) - ox, float(v[1]) - oy))
                if len(pts) >= 2:
                    out.append((pts, float(ln.get("width") or 2.0)))
        el.clear()
    return out


def net_offset(net_path):
    """(x, y) netOffset of a SUMO net file's <location>."""
    for _, el in ET.iterparse(str(net_path), events=("start",)):
        if el.tag == "location":
            x, y = (el.get("netOffset") or "0,0").split(",")[:2]
            return float(x), float(y)
    return 0.0, 0.0


def bgt_surfaces(bgt_path, to_xy, kinds):
    """[shapely Polygon] of the BGT surfaces (real/bgt.json) whose function is in `kinds`, in to_xy(lon, lat)."""
    from shapely.geometry import Polygon
    try:
        data = json.loads(Path(bgt_path).read_text())
    except (OSError, ValueError):
        return []
    out = []
    for s in data.get("surfaces") or []:
        if s.get("f") not in kinds or not s.get("r"):
            continue
        rings = [[to_xy(lon, lat) for lon, lat in ring] for ring in s["r"] if len(ring) >= 4]
        if not rings:
            continue
        try:
            poly = Polygon(rings[0], rings[1:]).buffer(0)
        except (ValueError, TypeError):
            continue
        if not poly.is_empty:
            out.append(poly)
    return out


class Surfaces:
    """Cycle surfaces (and, where a register has them, walk surfaces) of a map in geo.net x, y, for point queries."""

    def __init__(self, cycle_polys, walk_polys=(), margin=MARGIN_M):
        from shapely.strtree import STRtree
        self.cycle = [p for p in cycle_polys if not p.is_empty]
        self.walk = [p for p in walk_polys if not p.is_empty]
        self.margin = margin
        self._ct = STRtree(self.cycle) if self.cycle else None
        self._wt = STRtree(self.walk) if self.walk else None
        self.sources = {}

    def __bool__(self):
        return bool(self.cycle)

    def on_cycle(self, x, y, margin=None):
        """Whether (x, y) is on a cycle surface or within margin (default MARGIN_M) of one."""
        if self._ct is None:
            return False
        from shapely.geometry import Point
        m = self.margin if margin is None else margin
        return len(self._ct.query(Point(x, y), predicate="dwithin", distance=m)) > 0

    def on_walk(self, x, y):
        if self._wt is None:
            return False
        from shapely.geometry import Point
        return len(self._wt.query(Point(x, y), predicate="intersects")) > 0

    def push(self, x, y, ux, uy, ok=None, max_m=PUSH_MAX_M, step=PUSH_STEP_M):
        """(x, y) moved along the unit vector (ux, uy) (away from its road) off every cycle surface: the first point
        on a walk surface within max_m when the map has walk surfaces there, else the first point clear of the cycle
        surfaces (by the margin); ok(x, y) -> bool may veto a point (a building, the water, a lane). None when no
        point within max_m will do."""
        first = None
        n = int(max_m / step)
        for k in range(1, n + 1):
            d = k * step
            px, py = x + ux * d, y + uy * d
            if self.on_cycle(px, py) or (ok is not None and not ok(px, py)):
                continue
            if self._wt is None or self.on_walk(px, py):
                return px, py
            if first is None:
                first = (px, py)
        return first


def of_mapdir(mdir, geo_net=None, log=None):
    """The map's Surfaces (see the module doc) for kerbs in geo.net x, y, or None without any cycle surface.
    geo_net: the sumolib geo.net (for the BGT's lon/lat -> x, y and map.net.xml's offset); without it only
    map.net.xml's lanes, assumed in geo x, y."""
    if not mdir:
        return None
    mdir = Path(mdir)
    cycle, walk, src = [], [], {}
    net_path = mdir / "map.net.xml"
    if net_path.exists():
        try:
            from shapely.geometry import LineString
            off = (0.0, 0.0)
            if geo_net is not None:
                mo = net_offset(net_path)
                go = geo_net.getLocationOffset()
                off = (mo[0] - go[0], mo[1] - go[1])
            lanes = bike_lanes(net_path, off)
            for pts, w in lanes:
                cycle.append(LineString(pts).buffer(w / 2.0, cap_style=2))
            src["bike_lanes"] = len(lanes)
        except (OSError, ET.ParseError, ValueError) as err:
            if log:
                log(f"cycle paths: map.net.xml not read ({err})")
    bgt = mdir / "real" / "bgt.json"
    if bgt.exists() and geo_net is not None:
        to_xy = geo_net.convertLonLat2XY
        got = bgt_surfaces(bgt, to_xy, BGT_CYCLE)
        cycle += got
        walk = bgt_surfaces(bgt, to_xy, BGT_WALK)
        src["bgt_fietspad"], src["bgt_walk"] = len(got), len(walk)
    if not cycle:
        return None
    s = Surfaces(cycle, walk)
    s.sources = src
    return s


def unit_away(x, y, ox, oy):
    """Unit vector from (ox, oy) (the kerb across the road) to (x, y): away from the road."""
    d = math.hypot(x - ox, y - oy) or 1.0
    return (x - ox) / d, (y - oy) / d
