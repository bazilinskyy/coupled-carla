"""Ships that lie still in a port: alongside its mapped quays and piers, and at anchor in its mapped anchorages.

`lying` is used by ports.py and passages.py for the generated ships experiments (`lies:` in ships.py). A berth is a
straight side of a quay or pier (OSM man_made=quay|pier; also the lines of seamark:type=berth) at least as long as the
ship, with water on that side wide enough for her whole outline. An anchorage is an area OSM marks as one
(seamark:type=anchorage or anchor_berth): where none is mapped, no ship lies at anchor. Every ship keeps clear of the
lanes the others sail, on beyond their ends as well, and of each other.

Not known here: which ships really lie there (the hulls are the port's own, the largest that fits), and the depth at a
quay, which is dredged and too narrow for the open depth data; at anchor she needs DEPTH_MARGIN times her draught. Ships
at anchor all head the same way, along the fairway (assumed: the stream runs along it).
"""
import json
import math
from pathlib import Path

REACH_M = 700.0         # berths this far past the map's box are seen from its quays
ANCHOR_REACH_M = 2500.0 # ... ships at anchor from further
QUAYS_MAX, ANCHORS_MAX = 3, 2
FENDER_M = 2.0          # between her side and the quay
LANE_CLEAR_M = 30.0     # from her outline to the side of the widest ship on a lane
APART_M = 25.0          # between two ships that lie still
LANE_ON_M = 2000.0      # a ship sails on past her lane's end
SHORE_M = 5.0           # the tile's cell: what of her outline may reach over the edge of its water
SLIDE_M = 20.0


def _lines(geom):
    """The rings and lines of a GeoJSON geometry, as [[(lon, lat), ...], ...]."""
    c, t = geom.get("coordinates") or [], geom.get("type")
    if t == "LineString":
        return [c]
    if t in ("MultiLineString", "Polygon"):
        return c
    return [r for q in c for r in q] if t == "MultiPolygon" else []


def sides(features, xy, at_least):
    """[(length, (x, y), (x, y))], longest first: the straight sides (bends under 2 m left out) of the quays and piers."""
    from shapely.geometry import LineString
    out = []
    for f in features:
        p = f.get("properties") or {}
        if p.get("man_made") not in ("quay", "pier") and p.get("seamark:type") != "berth":
            continue
        for line in _lines(f.get("geometry") or {}):
            if len(line) < 2:
                continue
            pts = list(LineString([xy(*q[:2]) for q in line]).simplify(2.0).coords)
            out += [(math.dist(a, b), a, b) for a, b in zip(pts, pts[1:]) if math.dist(a, b) >= at_least]
    return sorted(out, key=lambda s: (-s[0], s[1]))


def lying(folder, bbox, lanes, hulls, widest_beam):
    """The fleet entries of the ships that lie still: [{id, hull, lies: {at, heading_deg, how}}]. folder: the port's tile;
    bbox: the map's box; lanes: the routes sailed, [[lat, lon], ...] each; hulls: names, largest first; widest_beam: that
    of the ships on the lanes."""
    import numpy as np
    from shapely.affinity import rotate, translate
    from shapely.geometry import LineString, Polygon, box, shape
    from shapely.ops import transform, unary_union

    from . import porttile, ports, shipmodel, worldport
    from .shippilot import outline
    d = Path(folder).expanduser()
    feats = json.loads((d / "osm_port.geojson").read_text())["features"]
    tile = porttile.PortTile(d)
    fr = worldport.Frame(int(tile.crs.split(":")[1]))
    x0, y0, x1, y1 = worldport.inner_box(fr, bbox, 0.0)
    middle = ((x0 + x1) / 2, (y0 + y1) / 2)
    roads = []
    for r in lanes:
        (xa, ya), (xb, yb) = (fr.xy(lon, lat) for lat, lon in (r[0], r[-1]))
        k = LANE_ON_M / max(1.0, math.dist((xa, ya), (xb, yb)))
        roads.append(LineString([(xa - k * (xb - xa), ya - k * (yb - ya)), (xb + k * (xb - xa), yb + k * (yb - ya))]))
    keep_off = unary_union(roads).buffer(widest_beam / 2 + LANE_CLEAR_M) if roads else Polygon()
    decks = []
    for f in feats:
        if (f.get("properties") or {}).get("man_made") in ("pier", "breakwater") and \
                f["geometry"]["type"] in ("Polygon", "MultiPolygon"):
            g = transform(lambda lon, lat: fr.xy(lon, lat), shape(f["geometry"])).buffer(0)
            decks.append(g.buffer(-1.0))
    decks = unary_union(decks) if decks else Polygon()
    depth = -np.asarray(tile.height)
    taken, out = [], []

    def rings(name):
        h = shipmodel.preset(name)
        return h, Polygon([(f, -s) for f, s in outline(h)])         # x along her heading, y to port

    def wet(hull_xy, need=None):
        """Her outline's points, and those inside, on navigable cells (deep enough)."""
        g = hull_xy.buffer(-SHORE_M)
        if g.is_empty:
            g = hull_xy
        bx0, by0, bx1, by1 = g.bounds
        gx, gy = np.meshgrid(np.arange(bx0, bx1 + tile.cell, tile.cell), np.arange(by0, by1 + tile.cell, tile.cell))
        from shapely import contains_xy
        inside = contains_xy(g, gx.ravel(), gy.ravel())
        px, py = gx.ravel()[inside], gy.ravel()[inside]
        if not len(px):
            return False
        j, i = np.floor((px - tile.x0) / tile.cell).astype(int), np.floor((tile.y1 - py) / tile.cell).astype(int)
        if i.min() < 0 or j.min() < 0 or i.max() >= tile.ny or j.max() >= tile.nx or not tile.navigable[i, j].all():
            return False
        return need is None or bool((depth[i, j] >= need).all())

    def free(g):
        return not g.intersects(keep_off) and all(g.distance(q) >= APART_M for q in taken)

    def put(name, g, x, y, angle, how):
        lon, lat = fr.lonlat(x, y)
        (lonb, latb) = fr.lonlat(x + 100.0 * math.cos(angle), y + 100.0 * math.sin(angle))
        east = (float(lonb) - float(lon)) * math.cos(math.radians(float(lat)))
        taken.append(g)
        n = sum(s["lies"]["how"] == how for s in out) + 1
        out.append({"id": f"{'quay' if how == 'moored' else 'anchor'}_{n}", "hull": name, "lies": {
            "at": [round(float(lat), 6), round(float(lon), 6)],
            "heading_deg": round(math.degrees(math.atan2(east, float(latb) - float(lat))) % 360.0, 1), "how": how}})

    names = [n for n in ports.SMALLER if n in hulls] + [n for n in ports.SMALLER if n not in hulls and
                                                        ports.SMALLER.index(n) > min(ports.SMALLER.index(h) for h in hulls)]
    # -- alongside: the berths nearest to the map's middle, each with the largest hull that it takes
    near = box(x0 - REACH_M, y0 - REACH_M, x1 + REACH_M, y1 + REACH_M)
    smallest = min(ports.hull_length(n) for n in names)
    edges = [s for s in sides(feats, fr.xy, smallest) if near.contains(LineString(s[1:]))]
    edges.sort(key=lambda s: (-min(s[0], 300.0) // 50, math.dist(middle, ((s[1][0] + s[2][0]) / 2, (s[1][1] + s[2][1]) / 2))))
    for length, a, b in edges:
        if len(out) >= QUAYS_MAX:
            break
        angle = math.atan2(b[1] - a[1], b[0] - a[0])
        ux, uy = math.cos(angle), math.sin(angle)
        done = False
        for name in names:
            h, ring = rings(name)
            if h.lpp > length:
                continue
            ring = rotate(ring, angle, origin=(0, 0), use_radians=True)
            slack = (length - h.lpp) / 2
            slides = sorted(np.arange(-slack, slack + 0.1, SLIDE_M).tolist() + [0.0], key=abs)
            for side in (1.0, -1.0):
                off = h.beam / 2 + FENDER_M
                for k in slides:
                    x = (a[0] + b[0]) / 2 + k * ux - side * off * uy
                    y = (a[1] + b[1]) / 2 + k * uy + side * off * ux
                    g = translate(ring, x, y)
                    if wet(g) and free(g) and not g.intersects(decks):
                        put(name, g, x, y, angle, "moored")
                        done = True
                        break
                if done:
                    break
            if done:
                break
    # -- at anchor: in the mapped areas, a ship's length of room round her
    if roads:
        (xa, ya), (xb, yb) = roads[0].coords
        angle = math.atan2(yb - ya, xb - xa)
    else:
        angle = 0.0
    far = box(x0 - ANCHOR_REACH_M, y0 - ANCHOR_REACH_M, x1 + ANCHOR_REACH_M, y1 + ANCHOR_REACH_M)
    areas = [transform(lambda lon, lat: fr.xy(lon, lat), shape(f["geometry"])) for f in feats
             if (f.get("properties") or {}).get("seamark:type") in ("anchorage", "anchor_berth")]
    areas = [(g if g.area > 0 else g.buffer(150.0)).buffer(0).intersection(far) for g in areas]
    n = 0
    for g in sorted((g for g in areas if not g.is_empty), key=lambda g: g.centroid.distance(LineString([middle, middle]))):
        bx0, by0, bx1, by1 = g.bounds
        spots = [(x, y) for x in np.arange(bx0, bx1 + 1, 150.0) for y in np.arange(by0, by1 + 1, 150.0)] + \
            [(g.centroid.x, g.centroid.y)]
        for x, y in sorted(spots, key=lambda q: math.dist(q, middle)):
            if n >= ANCHORS_MAX:
                break
            if not g.buffer(1.0).contains(LineString([(x, y), (x + 0.1, y)])):
                continue
            for name in names:
                h, ring = rings(name)
                hull_xy = translate(rotate(ring, angle, origin=(0, 0), use_radians=True), x, y)
                room = hull_xy.buffer(h.lpp / 2)
                if wet(hull_xy.buffer(SHORE_M), ports.DEPTH_MARGIN * h.draught) and free(room):
                    put(name, room, x, y, angle, "anchored")
                    n += 1
                    break
    return out
