"""Road signs at the kerb: a sign post standing out in the walking width is moved to the kerb strip beside the
carriageway it faces (every map, every sign source: the NDW register, OSM, generated signs).

Signs stand where the traffic they regulate reads them: beside its carriageway, at the edge of the footway or in
the verge (NL: 0.60 m to at most 3.60 m from the carriageway's or paved edge, Staatscourant 1997/239 "Uitvoerings-
voorschriften BABW" and CROW; ES norma 8.1-IC: at least 0.5 m from the carriageway's edge in built-up areas; US
MUTCD: 2 ft (0.6 m) from the curb face in business and residential areas; JP 道路標識設置基準: at the road's edge,
beside the carriageway), never in the middle of a pavement. The register places a sign where it is mapped, which is
right, but the twin's kerbs are not the real ones to the metre, and a register sign that fell on a lane is pushed
off it to the other side of a cycle track: Eindhoven's E1 on the Parklaan stood 1.5 m into the walkway beyond the red
cycle path (twin_eindhoven, 2026-12-12). So a post more than STRIP_M past the outermost lane beside it (driving,
cycling, parking, shoulder) whose traffic runs along that lane (within 45 degrees, either way: no-entry signs face
against it) moves straight towards it, to KERB_M past its edge (its plates with it); a spot on another lane on the
way is passed by. Posts farther than REACH_M stand by a path or square of their own and stay; so do posts turned
across the nearest road (a sign for a side street at a corner).

Applied when the scenery is built (scenery.build) and to older scenery.json files before a trial (scenery feature
"signs_at_kerb", sceneryfeatures.py). tools/signal_placement_audit.py counts what is left ("in_walk").
"""
from __future__ import annotations

import math

STRIP_M = 1.5          # a post farther than this past its carriageway's edge stands in the walking width
REACH_M = 12.0         # ... and is moved only when this close: farther, it stands by a path of its own
KERB_M = {"NLD": 0.6, "BEL": 0.6, "ESP": 0.5, "JPN": 0.5, "USA": 0.6}     # the post this far past the edge
KERB_DEFAULT_M = 0.6
PLATE_M = 0.2          # sign items this close to a post (xy) are its plates or its second post
STEP_M = 0.25
APART_M = 0.6          # a moved post keeps this far from another post facing the same way (none stacked)


def kerb_m(iso3):
    return KERB_M.get(str(iso3 or "").upper(), KERB_DEFAULT_M)


def target(x, y, lane, kerb, on_lane, strip=STRIP_M, reach=REACH_M, step=STEP_M):
    """Where a post at (x, y) goes, or None (it stays). lane: (lane centre x, y, lane yaw (deg), lane width) of the
    nearest carriageway lane; kerb: metres past the lane's edge; on_lane(x, y): a carriageway lane is there."""
    lx, ly, lyaw, width = lane
    r = math.radians(lyaw + 90.0)
    rx, ry = math.cos(r), math.sin(r)
    lat = (x - lx) * rx + (y - ly) * ry
    d = abs(lat) - width / 2.0
    if d <= strip or math.hypot(x - lx, y - ly) > reach + width / 2.0:
        return None
    sgn = 1.0 if lat >= 0 else -1.0
    ax, ay = x - lat * rx, y - lat * ry                # the post's foot on the lane's centre line
    t = width / 2.0 + kerb
    while t < abs(lat) - 1e-6:
        px, py = ax + sgn * t * rx, ay + sgn * t * ry
        if not on_lane(px, py):
            return px, py
        t += step
    return None


def parallel(sign_travel_yaw, lane_yaw, tol=45.0):
    """The sign's traffic runs along the lane (either way)."""
    d = abs((sign_travel_yaw - lane_yaw + 180.0) % 360.0 - 180.0)
    return d <= tol or d >= 180.0 - tol


def posts_of(items, meshes):
    """[(post item index, [indices of its other items: plates, a second post])] of scenery items (kind "sign")."""
    def name(it):
        m = it[0]
        return str(meshes[m]) if isinstance(m, int) and 0 <= m < len(meshes) else str(m)
    signs = [i for i, it in enumerate(items) if isinstance(it, list) and len(it) > 6 and it[6] == "sign"]
    cells = {}
    for i in signs:
        cells.setdefault((round(items[i][1] / PLATE_M), round(items[i][2] / PLATE_M)), []).append(i)
    posts, taken = [], set()
    for i in sorted((i for i in signs if "Pole" in name(items[i]).rsplit("/", 1)[-1]), key=lambda i: items[i][3]):
        if i in taken:
            continue
        x, y = items[i][1], items[i][2]
        key = (round(x / PLATE_M), round(y / PLATE_M))
        group = []
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                for j in cells.get((key[0] + dx, key[1] + dy), ()):
                    if j != i and j not in taken and math.hypot(items[j][1] - x, items[j][2] - y) <= PLATE_M:
                        group.append(j)
        taken.add(i)
        taken.update(group)
        posts.append((i, group))
    return posts


def fix_items(data, nearest_lane, on_lane, iso3=None):
    """Moves the posts (and their plates) of scenery data standing in the walking width to the kerb strip (in
    place). nearest_lane(x, y, z) -> (x, y, yaw, width) of the nearest carriageway lane or None; on_lane(x, y, z).
    Returns how many posts moved; counts "sign_to_kerb"."""
    items, meshes = data.get("items") or [], data.get("meshes") or []
    kerb = kerb_m(iso3 or (data.get("place") or {}).get("iso3"))
    n = 0
    posts = posts_of(items, meshes)
    where = {i: (float(items[i][1]), float(items[i][2]), float(items[i][4])) for i, _g in posts}

    def taken(px, py, yaw, me):
        return any(j != me and math.hypot(qx - px, qy - py) < APART_M and
                   abs((qyaw - yaw + 180.0) % 360.0 - 180.0) < 20.0 for j, (qx, qy, qyaw) in where.items())
    for i, group in posts:
        it = items[i]
        x, y, z, yaw = float(it[1]), float(it[2]), float(it[3]), float(it[4])
        lane = nearest_lane(x, y, z)
        if lane is None or not parallel(yaw - 90.0, lane[2]):      # post yaw = its traffic's yaw + 90
            continue
        to = target(x, y, lane, kerb, lambda px, py: on_lane(px, py, z))
        if to is None:
            continue
        if taken(to[0], to[1], yaw, i):     # another post of the same traffic there: beside it along the kerb
            r = math.radians(lane[2])
            spots = [(to[0] + k * APART_M * math.cos(r), to[1] + k * APART_M * math.sin(r))
                     for k in (1, -1, 2, -2, 3, -3)]
            to = next((q for q in spots if not taken(q[0], q[1], yaw, i) and not on_lane(q[0], q[1], z)), None)
            if to is None:
                continue
        where[i] = (to[0], to[1], yaw)
        dx, dy = to[0] - x, to[1] - y
        for j in [i] + group:
            items[j][1] = round(float(items[j][1]) + dx, 2)
            items[j][2] = round(float(items[j][2]) + dy, 2)
        n += 1
    if n:
        c = data.setdefault("counts", {})
        c["sign_to_kerb"] = c.get("sign_to_kerb", 0) + n
    return n


def carla_lookups(cmap, carla):
    """nearest_lane and on_lane of fix_items on a carla.Map (offline or a server's)."""
    from .placement import carriageway
    types = carriageway(carla)

    def loc(x, y, z):
        return carla.Location(x=x, y=y, z=z)

    def nearest_lane(x, y, z):
        wp = cmap.get_waypoint(loc(x, y, z), project_to_road=True, lane_type=types)
        if wp is None:
            return None
        t = wp.transform
        return t.location.x, t.location.y, t.rotation.yaw, wp.lane_width

    def on_lane(x, y, z):
        return cmap.get_waypoint(loc(x, y, z), project_to_road=False, lane_type=types) is not None
    return nearest_lane, on_lane
