"""Smoother junctions for SUMO's net (mapbuild.sumo_net): no sideways jumps inside junctions, slower sharp turns.

Where a road widens (Eindhoven, Fellenoord: 2 lanes become 4 at junction 452), netconvert connects the left lane to
each new lane through the junction, so a vehicle bound for the far one crosses two lanes (8 m sideways) inside an
8.8 m junction: SUMO turns its heading 77 -> 27 -> 74 deg there, and the participant's car on the SUMO driver, which
follows its SUMO twin, swerved at 36 km/h (22 m/s^2 lateral). Such a connection is dropped when the same lane has
another one, at least SPARE_M less sideways, to the same road: the vehicle takes that one and changes lanes on the
road after the junction, where the sublane model spreads the move over tens of metres. A sideways connection
without such an alternative (a lane that merges) is kept, with a speed at which its S-bend stays under A_LAT.
Turns: netconvert limits a turn's speed to an average lateral acceleration of 5.5 m/s^2 by default; urban drivers
turn at about 2-3.5 (Xu et al. 2015, "Establishing style-oriented driver models by imitating human driving
behaviors", lateral acceleration in turns; AASHTO's design side friction at 20-40 km/h, 0.3-0.4 g, is a ceiling, not
the norm), so TURN_ACC (--junctions.limit-turn-speed) is passed with the net's other options.

Junction lanes: mapbuild has netconvert take them from the OpenDRIVE's connecting roads (CARLA's lanes, where its
kerbs are); where netconvert joined those to the roads it cut back with a corner, ease_shape() turns their ends onto
the roads. Others with a kink (netconvert's own shapes, a 120 deg turn drawn as a straight chord) are redrawn as a
cubic Bezier that bends like a circular arc (arc_handle).

The OpenDRIVE (CARLA's roads) is not changed; only map.net.xml. tools/junction_check.py-style numbers: README.
"""
import math
import subprocess
import tempfile
from pathlib import Path

from . import drivermix

VERSION = 8           # of the smoothing (net_source.json "smooth"): a net smoothed before is rebuilt on its next check
                      # (mapbuild.net_status). 2 (2026-12-05): junction lanes from the OpenDRIVE (mapbuild.
                      # JUNCTION_SHAPES, ease_shape), the others redrawn as arcs (arc_handle). 3 (2026-12-05):
                      # junction lanes joined to their lanes (join_junction_lanes). 4 (2026-12-05): every junction
                      # lane gets the speed of its tightest bend (slow_bends), not only the redrawn ones. 5
                      # (2026-12-06): roads without an OpenDRIVE speed at their neighbours' limit
                      # (junctionrules.py). 6 (2026-12-06): a lane running on past the start of the lane after its
                      # junction is trimmed back to it (join_junction_lanes "overshoot"). 7 (2026-12-13): a lane
                      # running on past its edge's end over another road's lane is cut back to that end, and the
                      # junction lanes leaving it are redrawn (overrun_cut; the Eindhoven rush-hour crash). 8
                      # (2026-12-13): bikes keep to the turn speeds of junction lanes (bike_turn_speeds)
TURN_ACC = 3.0        # m/s^2: --junctions.limit-turn-speed (netconvert's default 5.5)
SHIFT_M = 1.6         # sideways more than this (half a lane) within a junction ...
SHIFT_SLOPE = 0.25    # ... and more than this per metre along it: a sharp lane shift
STRAIGHT_DEG = 30.0   # only connections that keep their direction (a turn is not a shift)
SPARE_M = 1.5         # an alternative to the same road must be this much less sideways
A_LAT = 3.0           # m/s^2 at the peak of a kept S-bend (sinusoidal: 2 pi shift v^2 / length^2)
MIN_SPEED = 4.0       # m/s: never slower than this through a kept shift
CURVE_ACC = 3.0       # m/s^2: a lane's speed is cut to sqrt(CURVE_ACC * its tightest radius) (SUMO has no curve
                      # speeds of its own: a car took an 85 deg bend of an OSM road at 49 km/h, 30 m/s^2 lateral)
CURVE_WINDOW = 6.0    # m: the radius over this much of the lane's shape
CURVE_MIN_SPEED = 4.0 # m/s
JUNCTION_WINDOW = 4.0 # m: a junction lane's radius over this much of its shape (as for the redrawn ones)
BIKE_SPEED_FACTOR = drivermix.BIKE_SPEED_FACTOR   # every bike's speedFactor (its own top speed sets its pace) ...
BIKE_TOP = drivermix.EBIKE_KMH[3] / 3.6   # ... up to at most this: turns slower than this get a bike speed limit
BIKE_TURN_MIN = 3.0   # m/s: a bike's turn speed is never set below this
NET_ARGS = ["--junctions.limit-turn-speed", f"{TURN_ACC:g}"]       # turnarounds: turnarounds() below
KINK_DEG = 8.0        # a junction lane with a corner sharper than this (at its ends or inside) is redrawn
BEZIER_STEP = 1.0     # m between the points of a redrawn junction lane
ARC_HANDLES = True    # redrawn junction lanes bend like circular arcs (arc_handle), not with handles of a third
EASE_M = 6.0          # a junction lane with the OpenDRIVE's shape turns onto its lanes over at most this much
ARC_HANDLE_MAX = 0.6  # of the chord at most
JUNCTION_MARGIN_M = 1.0   # a redrawn junction lane stays within the junction's outline and this margin (a 120 deg
                          # turn's curve bulged over the stop line of a road beside it: a bus across a waiting car)
GAP_M = 0.3           # a junction lane that starts or ends farther than this from its lanes is joined to them
MOVE_M = 2.0          # ... by moving its end onto the lane's when it is at most this far off ...
OVERLAP_M = 1.0       # ... or by trimming it where the other lane's end lies within this of it
FILLET_R = 25.0       # m: corners of a road's lane line are rounded with this radius ...
FILLET_MAX_M = 0.5    # ... or a smaller one, so the line moves at most this far from the corner (CARLA's road)
FILLET_MIN_DEG = 4.0  # corners gentler than this are left alone


def shift_of(shape, before, after):
    """(sideways, along, angle_deg) of an internal lane's shape: sideways and along its incoming lane's direction
    (before: the last segment of the incoming lane), angle between that and the outgoing lane's first segment."""
    dx, dy = before[1][0] - before[0][0], before[1][1] - before[0][1]
    n = math.hypot(dx, dy) or 1.0
    ux, uy = dx / n, dy / n
    ex, ey = shape[-1][0] - shape[0][0], shape[-1][1] - shape[0][1]
    side, along = abs(-ex * uy + ey * ux), ex * ux + ey * uy
    ax, ay = after[1][0] - after[0][0], after[1][1] - after[0][1]
    ang = abs((math.degrees(math.atan2(ay, ax) - math.atan2(dy, dx)) + 180.0) % 360.0 - 180.0)
    return side, along, ang


def is_sharp(side, along, ang):
    return ang < STRAIGHT_DEG and side > SHIFT_M and side > SHIFT_SLOPE * max(along, 0.1)


def bend_speed(side, along, a_lat=A_LAT):
    """The speed (m/s) at which a sideways move of `side` over `along` metres peaks at a_lat."""
    if side <= 0:
        return None
    return max(MIN_SPEED, max(along, 1.0) * math.sqrt(a_lat / (2.0 * math.pi * side)))


def resample(shape, step=1.0):
    """Points every `step` metres along a polyline."""
    out = [shape[0]]
    carry = 0.0
    for (x0, y0), (x1, y1) in zip(shape, shape[1:]):
        seg = math.hypot(x1 - x0, y1 - y0)
        d = step - carry
        while d <= seg:
            u = d / seg
            out.append((x0 + u * (x1 - x0), y0 + u * (y1 - y0)))
            d += step
        carry = seg - (d - step)
    if out[-1] != shape[-1]:
        out.append(shape[-1])
    return out


def min_radius(shape, window=CURVE_WINDOW):
    """The tightest radius (m) of a lane's shape: its heading change over `window` metres; None when straight or
    shorter than the window."""
    pts = resample(shape, 1.0)
    n = int(window)
    if len(pts) < n + 2:
        return None
    hd = [math.atan2(b[1] - a[1], b[0] - a[0]) for a, b in zip(pts, pts[1:])]
    best = None
    for i in range(len(hd) - n):
        turn = abs((hd[i + n] - hd[i] + math.pi) % (2 * math.pi) - math.pi)
        if turn > 1e-3:
            r = n / turn
            best = r if best is None or r < best else best
    return best


def curve_speed(radius, speed, a=CURVE_ACC):
    """The lane speed for its tightest radius (None: leave it)."""
    if radius is None:
        return None
    v = max(CURVE_MIN_SPEED, math.sqrt(a * radius))
    return round(v, 2) if v < speed - 0.1 else None


def plan(conns):
    """conns: [{from, to, fromLane, toLane, side, along, angle, speed}] -> (deletes, slowed): the sharp shifts with a
    straighter alternative from the same lane to the same road, and the remaining sharp ones with a new speed."""
    groups = {}
    for c in conns:
        groups.setdefault((c["from"], c["fromLane"], c["to"]), []).append(c)
    deletes, slowed = [], []
    for group in groups.values():
        least = min(c["side"] for c in group)
        for c in group:
            if not is_sharp(c["side"], c["along"], c["angle"]):
                continue
            if c["side"] - least >= SPARE_M:
                deletes.append(c)
            else:
                v = bend_speed(c["side"], c["along"])
                if c.get("speed") is None or v < c["speed"]:
                    slowed.append(dict(c, new_speed=round(v, 2)))
    return deletes, slowed


def connections(net_path):
    """The net's connections with their internal lane's sideways shift (sumolib)."""
    import sumolib
    net = sumolib.net.readNet(str(net_path), withInternal=True, withPedestrianConnections=False)
    out = []
    for e in net.getEdges():
        if e.getFunction() == "internal":
            continue
        for lane in e.getLanes():
            for c in lane.getOutgoing():
                via = c.getViaLaneID()
                if not via:
                    continue
                try:
                    il = net.getLane(via)
                except KeyError:
                    continue
                shape, before, after = il.getShape(), lane.getShape()[-2:], c.getToLane().getShape()[:2]
                if len(shape) < 2 or len(before) < 2 or len(after) < 2:
                    continue
                side, along, ang = shift_of(shape, before, after)
                out.append({"from": e.getID(), "to": c.getTo().getID(), "fromLane": lane.getIndex(),
                            "toLane": c.getToLane().getIndex(), "side": side, "along": along, "angle": ang,
                            "speed": il.getSpeed()})
    return out


def curves(net_path):
    """[(edge, lane index, new speed, radius)] for the normal lanes of a net whose bends need a lower speed."""
    import sumolib
    net = sumolib.net.readNet(str(net_path), withInternal=False, withPedestrianConnections=False)
    out = []
    for e in net.getEdges():
        for lane in e.getLanes():
            r = min_radius(lane.getShape())
            v = curve_speed(r, lane.getSpeed())
            if v is not None:
                out.append((e.getID(), lane.getIndex(), v, round(r, 1)))
    return out


def edge_xml(slow):
    lines = ["<edges>"]
    by_edge = {}
    for eid, idx, v, _ in slow:
        by_edge.setdefault(eid, []).append((idx, v))
    for eid, lanes in by_edge.items():
        lines.append(f'    <edge id="{eid}">')
        lines += [f'        <lane index="{i}" speed="{v}"/>' for i, v in lanes]
        lines.append("    </edge>")
    lines.append("</edges>")
    return "\n".join(lines) + "\n"


def _parse_shape(text):
    return [tuple(float(v) for v in p.split(",")) for p in text.split()]


def _fmt_shape(pts):
    return " ".join(",".join(f"{v:.2f}" for v in p) for p in pts)


def _heading(a, b):
    return math.atan2(b[1] - a[1], b[0] - a[0])


def _angle(a, b):
    return abs(math.degrees((a - b + math.pi) % (2 * math.pi) - math.pi))


def _inside(pt, poly, margin):
    """Whether pt lies in polygon poly or within margin metres of its outline."""
    x, y = pt[0], pt[1]
    inside = False
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i][:2]
        x2, y2 = poly[(i + 1) % n][:2]
        if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
            inside = not inside
    if inside:
        return True
    for i in range(n):
        ax, ay = poly[i][:2]
        bx, by = poly[(i + 1) % n][:2]
        L = (bx - ax) ** 2 + (by - ay) ** 2
        u = 0.0 if L == 0 else max(0.0, min(1.0, ((x - ax) * (bx - ax) + (y - ay) * (by - ay)) / L))
        if math.hypot(x - ax - u * (bx - ax), y - ay - u * (by - ay)) <= margin:
            return True
    return False


def arc_handle(d0, d1):
    """The handle length (a share of the chord) with which a cubic Bezier between directions d0 and d1 (units) that
    turn by theta follows a circular arc: 4/3 tan(theta/4) / (2 sin(theta/2)); a third for a gentle bend, 0.39 for
    a right angle, 0.6 at most (a U-turn's arc: 0.67). With a third of the chord in every turn the curve's middle
    ran flatter than the arc, inside it: a 100 deg left turn's lane cut 1.2 m inside netconvert's own shape and
    CARLA's lane, its centre 0.7 m over the corner pavement (twin_shibuya, 2026-12-05)."""
    theta = math.acos(max(-1.0, min(1.0, d0[0] * d1[0] + d0[1] * d1[1])))
    if theta < 1e-3:
        return 1.0 / 3.0
    return min(ARC_HANDLE_MAX, 4.0 / 3.0 * math.tan(theta / 4.0) / (2.0 * math.sin(theta / 2.0)))


def bezier(p0, d0, p3, d1, step=BEZIER_STEP, handle=1.0 / 3.0):
    """A cubic Bezier from p0 leaving along unit d0 to p3 arriving along unit d1 (3D points: z linear), sampled
    every ~step metres. Its handles are `handle` of the chord (arc_handle(): bending like a circular arc), so the
    curve meets both lanes with their direction (no kink) and bends as evenly as a cubic can."""
    c = math.dist(p0[:2], p3[:2]) * handle
    p1 = (p0[0] + d0[0] * c, p0[1] + d0[1] * c)
    p2 = (p3[0] - d1[0] * c, p3[1] - d1[1] * c)
    n = max(2, int(math.ceil(3.0 * c / step)) + 1)
    z0, z3 = (p0[2] if len(p0) > 2 else None), (p3[2] if len(p3) > 2 else None)
    if z0 is None or z3 is None:    # one end without a height (a shape mixing 3D and 2D points): the other end's
        z0 = z3 = z0 if z0 is not None else z3      # (DelftCentre 2026-12-13: TypeError, and no lane was smoothed)
    out = []
    for i in range(n + 1):
        u = i / n
        a, b, cc, d = (1 - u) ** 3, 3 * u * (1 - u) ** 2, 3 * u * u * (1 - u), u ** 3
        x = a * p0[0] + b * p1[0] + cc * p2[0] + d * p3[0]
        y = a * p0[1] + b * p1[1] + cc * p2[1] + d * p3[1]
        out.append((x, y) if z0 is None else (x, y, z0 + (z3 - z0) * u))
    return out


def polyline_length(pts):
    return sum(math.dist(a[:2], b[:2]) for a, b in zip(pts, pts[1:]))


def fillet(shape, radius=FILLET_R, max_move=FILLET_MAX_M, min_deg=FILLET_MIN_DEG, step=BEZIER_STEP):
    """A polyline with its corners rounded into circular arcs (tangent to both segments). Each arc's radius is
    `radius`, or smaller where the line would move more than max_move from the corner or the arc would need more
    than half of a neighbouring segment. The ends stay where they are. Points may be 2D or 3D (z interpolated)."""
    if len(shape) < 3:
        return list(shape)
    out = [shape[0]]
    for i in range(1, len(shape) - 1):
        a, b, c = shape[i - 1], shape[i], shape[i + 1]
        la, lc = math.dist(a[:2], b[:2]), math.dist(b[:2], c[:2])
        if la < 1e-6 or lc < 1e-6:
            continue
        ua = ((b[0] - a[0]) / la, (b[1] - a[1]) / la)
        uc = ((c[0] - b[0]) / lc, (c[1] - b[1]) / lc)
        turn = math.acos(max(-1.0, min(1.0, ua[0] * uc[0] + ua[1] * uc[1])))
        if math.degrees(turn) < min_deg or turn > math.radians(170):
            out.append(b)
            continue
        half = turn / 2.0
        r = min(radius, max_move / (1.0 / math.cos(half) - 1.0) if half > 1e-6 else radius)
        t = r * math.tan(half)                      # from the corner to where the arc starts
        t_max = 0.5 * min(la, lc)
        if t > t_max:
            t, r = t_max, t_max / math.tan(half)
        if t < 0.05:
            out.append(b)
            continue
        p0 = (b[0] - ua[0] * t, b[1] - ua[1] * t)
        p1 = (b[0] + uc[0] * t, b[1] + uc[1] * t)
        n = max(2, int(math.ceil(r * turn / step)), int(math.ceil(math.degrees(turn) / 10.0)))
        side = 1.0 if ua[0] * uc[1] - ua[1] * uc[0] > 0 else -1.0
        cx, cy = p0[0] - side * ua[1] * r, p0[1] + side * ua[0] * r
        a0 = math.atan2(p0[1] - cy, p0[0] - cx)
        z = b[2] if len(b) > 2 else None
        for k in range(n + 1):
            ang = a0 + side * turn * k / n
            q = (cx + r * math.cos(ang), cy + r * math.sin(ang))
            out.append(q if z is None else (q[0], q[1], z))
    out.append(shape[-1])
    clean = [out[0]]
    for q in out[1:]:                   # SUMO turns a zero-length segment into a NaN heading
        if math.dist(q[:2], clean[-1][:2]) >= 0.05:
            clean.append(q)
    if len(clean) < 2 or math.dist(clean[-1][:2], shape[-1][:2]) > 1e-6:
        clean = clean[:-1] + [shape[-1]] if len(clean) >= 2 else [shape[0], shape[-1]]
    return clean


def round_lane_corners(root):
    """Rounds the corners of every normal lane's shape (fillet()); the lane keeps its length (SUMO scales positions
    onto the shape), so routes, positions and the bridge's lane mapping are unchanged. Returns how many changed."""
    n = 0
    for edge in root.iter("edge"):
        if edge.get("function") in ("internal", "walkingarea", "crossing"):
            continue
        for ln in edge.iter("lane"):
            shape = _parse_shape(ln.get("shape", ""))
            new = fillet(shape)
            if len(new) != len(shape):
                ln.set("shape", _fmt_shape(new))
                n += 1
    return n


def _at_length(pts, s):
    """(point, unit heading, index of the segment it lies on) at arc length s along a polyline."""
    acc = 0.0
    for i, (a, b) in enumerate(zip(pts, pts[1:])):
        L = math.dist(a[:2], b[:2])
        if L < 1e-9:
            continue
        if acc + L >= s or i == len(pts) - 2:
            u = max(0.0, min(1.0, (s - acc) / L))
            q = tuple(a[k] + u * (b[k] - a[k]) for k in range(min(len(a), len(b))))
            return q, ((b[0] - a[0]) / L, (b[1] - a[1]) / L), i
        acc += L
    return pts[-1], (1.0, 0.0), len(pts) - 2


def ease_shape(pts, d0, d1, ease_m=EASE_M):
    """A junction lane's own shape (the OpenDRIVE connecting road's: netconvert --opendrive.internal-shapes) with its
    ends turned onto the lanes before and after it (unit directions d0, d1) over at most ease_m (a cubic Bezier
    each) and its inner corners rounded: where netconvert cut the roads back for the junction, it joined CARLA's
    lane to them with short straight pieces and 10-20 deg corners. None when it is too short to ease."""
    pts = [pts[0]] + [q for a, q in zip(pts, pts[1:]) if math.dist(a[:2], q[:2]) > 0.05]
    total = polyline_length(pts)
    if len(pts) < 2 or total < 2.0:
        return None
    e = min(ease_m, 0.3 * total)
    q0, h0, i0 = _at_length(pts, e)
    q1, h1, i1 = _at_length(pts, total - e)
    start = bezier(pts[0], d0, q0, h0, step=0.5, handle=arc_handle(d0, h0))
    end = bezier(q1, h1, pts[-1], d1, step=0.5, handle=arc_handle(h1, d1))
    middle = pts[i0 + 1:i1 + 1]
    new = start + [p for p in middle if math.dist(p[:2], q0[:2]) > 0.05 and math.dist(p[:2], q1[:2]) > 0.05] + end
    return fillet(new, radius=FILLET_R, max_move=0.3, min_deg=KINK_DEG / 2.0, step=0.25)


def _bridge(a0, a, b, b1):
    """Points from a (reached along a0 -> a) to b (left along b -> b1): a cubic Bezier that bends like an arc between
    the two directions (a road that curves gently over the gap; a chord ran 1.6 m off Shibuya's road 260 over 121
    m), or a straight piece where the directions do not continue each other (more than 60 deg apart, or off the way
    from a to b)."""
    if len(a) != len(b) or math.dist(a[:2], b[:2]) < 1.0:
        return [a, b]
    h0, h1, hc = _heading(a0, a), _heading(b, b1), _heading(a, b)
    if max(_angle(h0, h1), _angle(h0, hc), _angle(hc, h1)) > 60.0:
        return [a, b]
    d0, d1 = (math.cos(h0), math.sin(h0)), (math.cos(h1), math.sin(h1))
    return bezier(a, d0, b, d1, handle=arc_handle(d0, d1))


def _project(road, pt, offset, step=0.5):
    """(s, signed lateral offset, longitudinal miss) of net point pt on an OpenDRIVE road's reference line (net =
    OpenDRIVE + offset)."""
    x, y = pt[0] - offset[0], pt[1] - offset[1]
    best = None
    n = max(1, int(math.ceil(road.length / step)))
    for i in range(n + 1):
        si = road.length * i / n
        rx, ry, h = road.ref(si)
        dx, dy = x - rx, y - ry
        along, lat = dx * math.cos(h) + dy * math.sin(h), -dx * math.sin(h) + dy * math.cos(h)
        if best is None or math.hypot(dx, dy) < best[0]:
            best = (math.hypot(dx, dy), si, along, lat)
    _, si, along, lat = best
    s_ = min(max(si + along, 0.0), road.length)
    return s_, lat, abs(si + along - s_)


def _road_piece(roads, edge, a, b, offset, step=1.0):
    """Points from a to b (net coordinates) along the OpenDRIVE road that SUMO edge `edge` was made from (CARLA's
    road ids: '-272' and '272.1' are road 272), at the lane's distance from the road's reference line (from a's to
    b's): where netconvert cut the road back, the piece runs on CARLA's lane. None without such a road or when a and
    b do not lie on one lane of it."""
    road = roads.get(edge.lstrip("-").split(".")[0]) if roads else None
    if road is None or len(a) != len(b):
        return None
    sa, ta, ma = _project(road, a, offset)
    sb, tb, mb = _project(road, b, offset)
    if max(ma, mb) > 0.5 or abs(ta - tb) > 1.0 or max(abs(ta), abs(tb)) > 20.0 or abs(sb - sa) < 0.5:
        return None
    n = max(1, int(math.ceil(abs(sb - sa) / step)))
    out = [a]
    for i in range(1, n):
        u = i / n
        rx, ry, h = road.ref(sa + (sb - sa) * u)
        t = ta + (tb - ta) * u
        q = (rx - t * math.sin(h) + offset[0], ry + t * math.cos(h) + offset[1])
        out.append(q + ((a[2] + (b[2] - a[2]) * u,) if len(a) > 2 else ()))
    out.append(b)
    if polyline_length(out) > 1.5 * abs(sb - sa) + 2.0:      # not this road after all
        return None
    return out


def _gap_piece(roads, offset, edge, a0, a, b, b1):
    """The piece that fills a gap between lane points a and b on (normal) edge `edge`'s road: on CARLA's lane
    (_road_piece) where the OpenDRIVE has it, else an arc-like curve (_bridge)."""
    return _road_piece(roads, edge, a, b, offset) or _bridge(a0, a, b, b1)


def _locate(pts, p):
    """(arc length along polyline pts of its point nearest p, the distance to it, that point's segment index)."""
    best, acc = None, 0.0
    for i, (a, b) in enumerate(zip(pts, pts[1:])):
        L = math.dist(a[:2], b[:2])
        t = 0.0 if L < 1e-9 else max(0.0, min(1.0, ((p[0] - a[0]) * (b[0] - a[0]) + (p[1] - a[1]) * (b[1] - a[1]))
                                              / (L * L)))
        d = math.hypot(p[0] - a[0] - t * (b[0] - a[0]), p[1] - a[1] - t * (b[1] - a[1]))
        if best is None or d < best[1]:
            best = (acc + t * L, d, i)
        acc += L
    return best


OVERSHOOT_M = 0.3     # the lane after a junction starts more than this behind the end of the lane before ...
OVERSHOOT_SIDE_M = 2.0    # ... and at most this far beside its line: the lane before is trimmed back (overshoot_cut)
OVERSHOOT_BRIDGE_M = 1.0  # ... to this far before that point, so the junction lane across keeps the heading (cut
                          # exactly there, Hoek van Holland's was 0.11 m long and 0.1 m sideways: a 60 deg kink)


def overshoot_cut(ps, ns):
    """The shape of lane ps trimmed back to OVERSHOOT_BRIDGE_M before its point nearest the start of lane ns when ns starts more than
    OVERSHOOT_M behind ps's end (along ps's last heading), within OVERSHOOT_SIDE_M of ps, and heads the same way
    (within 60 deg); None otherwise (also when that would leave ps shorter than 1 m)."""
    if not ps or not ns:
        return None
    a, b = ps[-1], ns[0]
    h = _heading(ps[-2], a)
    along = (b[0] - a[0]) * math.cos(h) + (b[1] - a[1]) * math.sin(h)
    if along > -OVERSHOOT_M or _angle(h, _heading(b, ns[1])) > 60.0:
        return None
    s_, d, i = _locate(ps, b)
    s_ -= OVERSHOOT_BRIDGE_M
    if d > OVERSHOOT_SIDE_M or s_ < 1.0:
        return None
    q, _, k = _at_length(ps, s_)
    q = tuple(q) if len(q) == len(a) else tuple(q) + tuple(a[len(q):])
    return [tuple(p) for p in ps[:k + 1]] + [q]


OVERRUN_M = 3.0       # a lane running on more than this past its edge's end (or starting this far before its start) ...
OVERRUN_NEAR_M = 2.5  # ... with a point of that piece this close to a lane of another road at the junction (cars side
                      # by side 1.8 m wide would touch): the piece is cut off (overrun_cut)


def _overrun_lanes(edges):
    """{junction id: [(edge id, lane points)]} of the non-internal lanes at each junction (both ends)."""
    at = {}
    for eid, frm, to, _, lns in edges:
        for ln in lns:
            ps = _parse_shape(ln.get("shape", ""))
            if len(ps) >= 2:
                for j in (frm, to):
                    at.setdefault(j, []).append((eid, ps))
    return at


def _near_other(q, others, near):
    for _, ops in others:
        for a, b in zip(ops, ops[1:]):
            L2 = (b[0] - a[0]) ** 2 + (b[1] - a[1]) ** 2
            t = 0.0 if L2 < 1e-12 else max(0.0, min(1.0, ((q[0] - a[0]) * (b[0] - a[0]) + (q[1] - a[1]) * (b[1] - a[1]))
                                                     / L2))
            if math.hypot(q[0] - a[0] - t * (b[0] - a[0]), q[1] - a[1] - t * (b[1] - a[1])) < near:
                return True
    return False


def overrun_cut(root, lanes, overrun_m=OVERRUN_M, near_m=OVERRUN_NEAR_M):
    """Cuts back, in place, the non-internal lanes that run on past their edge's end (or start before its start)
    over a lane of another road at that junction, to the edge's end (start). Returns ({lane ids cut at the end},
    {lane ids cut at the start}); the junction lanes leaving (entering) them are then redrawn by join_junction_lanes.

    netconvert's OpenDRIVE import can draw a road's lanes on through its junction: Eindhoven centre's -5933 ended at
    junction 168 (Kennedyplein) but its four lanes ran on 41.8 m, across the start of -5662, and its lane 3's junction
    lanes into -5662 turned back 15 m in a hairpin. SUMO moves vehicles by lane positions, so its ego, waiting at
    the light at the end of -5933_3, stood on the cars queued at the start of -5662, another road to SUMO: in CARLA
    the autopilot car drove into them (2026-12-12 re-film, 114.9 s). A lane running on over no other road's lane is
    left as it is (the joining below handles its junction lanes)."""
    edges = []
    for e in root.iter("edge"):
        if e.get("function") == "internal" or e.get("id", "").startswith(":"):
            continue
        edges.append((e.get("id"), e.get("from"), e.get("to"), e.get("shape"), list(e.findall("lane"))))
    at = _overrun_lanes(edges)
    tails, heads = set(), set()
    for eid, frm, to, shape, lns in edges:
        es = _parse_shape(shape) if shape else []
        if len(es) < 2:
            continue                    # no shape of its own: from junction to junction, cut at their outlines
        twin = eid[1:] if eid.startswith("-") else "-" + eid
        for end, j in (("tail", to), ("head", frm)):
            others = [(oe, ops) for oe, ops in at.get(j, []) if oe not in (eid, twin)]
            if not others:
                continue
            for ln in lns:
                ps = _parse_shape(ln.get("shape", ""))
                if len(ps) < 2:
                    continue
                total = polyline_length(ps)
                s_ref = _locate(ps, es[-1] if end == "tail" else es[0])[0]
                piece = total - s_ref if end == "tail" else s_ref
                if piece <= overrun_m or (s_ref if end == "tail" else total - s_ref) < 1.0:
                    continue
                steps = max(2, int(piece))
                probe = [_at_length(ps, s_ref + piece * k / steps if end == "tail" else piece * k / steps)[0]
                         for k in range(steps + 1)]
                if not any(_near_other(q, others, near_m) for q in probe):
                    continue
                q, _, k = _at_length(ps, s_ref)
                q = tuple(q) if len(q) == len(ps[0]) else tuple(q) + tuple(ps[0][len(q):])
                new = [tuple(p) for p in ps[:k + 1]] + [q] if end == "tail" else [q] + [tuple(p) for p in ps[k + 1:]]
                ln.set("shape", _fmt_shape(new))
                ln.set("length", f"{max(0.1, polyline_length(new)):.2f}")
                (tails if end == "tail" else heads).add(ln.get("id"))
    return tails, heads


def join_junction_lanes(root, lanes, roads=None, offset=(0.0, 0.0)):
    """Joins junction (internal) lanes to the lanes before and after them where they start or end more than GAP_M
    away. Returns {"moved", "filled", "trimmed", "redrawn"} counts. lanes: {lane id: element}; roads: {OpenDRIVE road id:
    odroutline.Road} of the net's map.xodr, offset its netOffset.

    With the OpenDRIVE's connecting roads as junction lanes (mapbuild.JUNCTION_SHAPES) a junction lane starts and
    ends where CARLA's connecting road does, but netconvert cuts its own roads back to its junction outlines, or runs
    them on into the junction: twin_shibuya's :1466_3_0 ended 15.1 m before edge -272 (0.2 m long, cut back to the
    scramble's outline) began, :1435_5_0 began 53.8 m back along the 122.9 m edge -344 that led into it (2026-12-05:
    72 such gaps in twin_shibuya, up to 121 m; 195 in twin_eindhoven, 128 in twin_tue_campus). SUMO moves a vehicle
    by lane positions, so its pose jumped across each gap in one step, and the CARLA vehicle that followed it was
    slid after its pose (place_vehicle's glide, 6.7 m/s): a bus through the crowd waiting at the scramble's north
    corner knocked 41 walkers over. Each gap is closed by the first of:
      moved    at most MOVE_M (mostly a lane's width apart by a few decimetres): its end point moved onto the lane's
               (the eased redraw below turns it onto the lane);
      filled   the next lane begins farther on (or the last one ended short of it): a piece along CARLA's lane of the
               road that was cut back (_road_piece), or an arc-like curve between the two directions (_bridge);
      trimmed  the lane before runs on along the junction lane (or the junction lane runs on along the next lane):
               the junction lane starts (ends) where the other lane does;
      redrawn  neither (the lanes lie side by side, or the directions do not continue each other): the junction lane
               becomes a curve from the lane before to the lane after, as netconvert draws its own."""
    after, before = {}, {}
    for c in root.iter("connection"):
        fl, tl, via = f'{c.get("from")}_{c.get("fromLane")}', f'{c.get("to")}_{c.get("toLane")}', c.get("via")
        if via:
            before[via] = fl
        if c.get("from", "").startswith(":"):
            after[fl] = via or tl
    counts = {"moved": 0, "filled": 0, "trimmed": 0, "redrawn": 0, "overshoot": 0, "overrun": 0}
    cut_tails, cut_heads = overrun_cut(root, lanes)
    counts["overrun"] = len(cut_tails) + len(cut_heads)
    ways_on = {}            # lane -> how many junction lanes leave it (only a lane with one is trimmed: overshoot)
    for via, fl in before.items():
        ways_on[fl] = ways_on.get(fl, 0) + 1
    for lid, ln in lanes.items():
        if not lid.startswith(":") or (lid not in before and lid not in after):
            continue
        pts = _parse_shape(ln.get("shape", ""))
        if len(pts) < 2:
            continue
        prev, nxt = lanes.get(before.get(lid)), lanes.get(after.get(lid))
        ps = _parse_shape(prev.get("shape", "")) if prev is not None else []
        ns = _parse_shape(nxt.get("shape", "")) if nxt is not None else []
        ps, ns = (ps if len(ps) >= 2 else []), (ns if len(ns) >= 2 else [])
        if before.get(lid) in cut_tails or after.get(lid) in cut_heads:
            # its lane was cut back to its edge's end (overrun_cut): a curve from that lane to the next
            if ps and ns:
                d0, d1 = (math.cos(_heading(ps[-2], ps[-1])), math.sin(_heading(ps[-2], ps[-1]))), \
                    (math.cos(_heading(ns[0], ns[1])), math.sin(_heading(ns[0], ns[1])))
                a, b = ps[-1], ns[0]
                pts = bezier(a, d0, b, d1, handle=arc_handle(d0, d1)) if len(a) == len(b) else [a, b]
                ln.set("shape", _fmt_shape(pts))
                ln.set("length", f"{max(0.1, polyline_length(pts)):.2f}")
                counts["redrawn"] += 1
            continue
        cut = overshoot_cut(ps, ns) if ways_on.get(before.get(lid)) == 1 else None
        if cut is not None:
            # the lane before runs on past where the lane after begins (netconvert: Hoek van Holland's -1323 ended
            # 1.15 m beyond the start of the 0.2 m edge -1350, so the junction lane between them ran backwards and
            # SUMO turned a scooter 180 deg and back in 0.6 s, 2026-12-06): it is trimmed back to that point, and
            # the junction lane bridges straight across
            ps = cut
            prev.set("shape", _fmt_shape(ps))
            prev.set("length", f"{max(0.1, polyline_length(ps)):.2f}")
            pts = [ps[-1], ns[0]]
            ln.set("shape", _fmt_shape(pts))
            ln.set("length", f"{max(0.1, polyline_length(pts)):.2f}")
            counts["overshoot"] += 1
            continue
        kinds = []
        if ps and math.dist(ps[-1][:2], pts[0][:2]) > GAP_M:
            a, total = ps[-1], polyline_length(pts)
            s_, d, i = _locate(pts, a)
            h0, hc, hs = _heading(ps[-2], a), _heading(a, pts[0]), _heading(pts[0], pts[1])
            if math.dist(a[:2], pts[0][:2]) <= MOVE_M:
                pts, kind = [a] + pts[1:], "moved"
            elif d <= OVERLAP_M and 0.05 < s_ < total - 1.0:
                pts, kind = [a] + pts[i + 1:], "trimmed"
            elif max(_angle(h0, hc), _angle(hc, hs)) <= 60.0:
                pts, kind = _gap_piece(roads, offset, before[lid].rsplit("_", 1)[0], ps[-2], a, pts[0], pts[1]) + \
                    pts[1:], "filled"
            else:
                kind = "redrawn"
            kinds.append(kind)
        if ns and math.dist(ns[0][:2], pts[-1][:2]) > GAP_M and "redrawn" not in kinds:
            b, total = ns[0], polyline_length(pts)
            s_, d, i = _locate(pts, b)
            h1, hc, he = _heading(b, ns[1]), _heading(pts[-1], b), _heading(pts[-2], pts[-1])
            if math.dist(b[:2], pts[-1][:2]) <= MOVE_M:
                pts, kind = pts[:-1] + [b], "moved"
            elif d <= OVERLAP_M and 1.0 < s_ < total - 0.05:
                pts, kind = pts[:i + 1] + [b], "trimmed"
            elif max(_angle(he, hc), _angle(hc, h1)) <= 60.0:
                pts, kind = pts[:-1] + _gap_piece(roads, offset, after[lid].rsplit("_", 1)[0], pts[-2], pts[-1], b,
                                                  ns[1]), "filled"
            else:
                kind = "redrawn"
            kinds.append(kind)
        if not kinds:
            continue
        if "redrawn" in kinds:
            a = ps[-1] if ps else pts[0]
            b = ns[0] if ns else pts[-1]
            d0 = (math.cos(_heading(ps[-2], a)), math.sin(_heading(ps[-2], a))) if ps else \
                (math.cos(_heading(pts[0], pts[1])), math.sin(_heading(pts[0], pts[1])))
            d1 = (math.cos(_heading(b, ns[1])), math.sin(_heading(b, ns[1]))) if ns else \
                (math.cos(_heading(pts[-2], pts[-1])), math.sin(_heading(pts[-2], pts[-1])))
            pts = bezier(a, d0, b, d1, handle=arc_handle(d0, d1)) if len(a) == len(b) else [a, b]
            counts["redrawn"] += 1
        else:
            counts[kinds[-1]] += 1
        ln.set("shape", _fmt_shape(pts))
        ln.set("length", f"{max(0.1, polyline_length(pts)):.2f}")
    if any(counts.values()):
        for c in root.iter("connection"):       # the connection's shape: its whole chain of junction lanes
            via = c.get("via")
            if not via or not c.get("shape") or c.get("from", "").startswith(":"):
                continue
            chain, seen = [], set()
            while via in lanes and via.startswith(":") and via not in seen:
                seen.add(via)
                chain += [p for p in _parse_shape(lanes[via].get("shape", "")) if not chain or p != chain[-1]]
                via = after.get(via)
            if chain:
                c.set("shape", _fmt_shape(chain))
    return counts


def _kink(pts, h_in, h_out):
    pts = [pts[0]] + [q for a, q in zip(pts, pts[1:]) if math.dist(a[:2], q[:2]) > 0.05]
    hs = [h_in] + [_heading(a, b) for a, b in zip(pts, pts[1:])] + [h_out]
    return max(_angle(a, b) for a, b in zip(hs, hs[1:]))


def _xodr_roads(net_path, root):
    """({road id: odroutline.Road} of the map.xodr beside net_path, or {}), the net's netOffset."""
    loc = root.find("location")
    try:
        offset = tuple(float(v) for v in loc.get("netOffset", "0,0").split(",")[:2]) if loc is not None else (0.0, 0.0)
    except ValueError:
        offset = (0.0, 0.0)
    xodr = Path(net_path).parent / "map.xodr"
    if not xodr.exists():
        return {}, offset
    from . import odroutline
    try:
        return {r.id: r for r in odroutline.parse(str(xodr))[0]}, offset
    except Exception:  # noqa: BLE001 - an OpenDRIVE odroutline cannot read: arc-like pieces instead
        return {}, offset


def redraw_junction_lanes(net_path, log=print):
    """Junction (internal) lanes that meet their lanes with a kink get a smooth cubic Bezier shape, a length to
    match and a speed for their tightest bend (TURN_ACC). netconvert draws some of them as straight chords
    (Eindhoven's station junction: a 120 deg right turn as a 37 m straight line, so a bus's front swung round 120
    deg in one step). Edits the XML in place (netconvert would draw them again); returns how many were redrawn."""
    import xml.etree.ElementTree as ET
    net_path = Path(net_path)
    tree = ET.parse(net_path)
    root = tree.getroot()
    rounded = round_lane_corners(root)
    lanes = {}
    for edge in root.iter("edge"):
        for ln in edge.iter("lane"):
            lanes[ln.get("id")] = ln
    roads, offset = _xodr_roads(net_path, root)
    joined = join_junction_lanes(root, lanes, roads, offset)
    junctions = {j.get("id"): _parse_shape(j.get("shape", "")) for j in root.iter("junction") if j.get("shape")}
    outside = eased = 0
    n = 0
    for c in root.iter("connection"):
        via = c.get("via")
        if not via or via not in lanes:
            continue
        lin, lout = lanes.get(f'{c.get("from")}_{c.get("fromLane")}'), lanes.get(f'{c.get("to")}_{c.get("toLane")}')
        if lin is None or lout is None:
            continue
        vs, ins, outs = (_parse_shape(x.get("shape", "")) for x in (lanes[via], lin, lout))
        if len(vs) < 2 or len(ins) < 2 or len(outs) < 2:
            continue
        h_in, h_out = _heading(ins[-2], ins[-1]), _heading(outs[0], outs[1])
        pts = [vs[0]] + [q for a, q in zip(vs, vs[1:]) if math.dist(a[:2], q[:2]) > 0.05]
        hs = [h_in] + [_heading(a, b) for a, b in zip(pts, pts[1:])] + [h_out]
        kink = max(_angle(a, b) for a, b in zip(hs, hs[1:]))       # at the joins and inside
        if kink <= KINK_DEG or math.dist(vs[0][:2], vs[-1][:2]) < 1.0:
            continue
        poly = junctions.get(via[1:].rsplit("_", 2)[0])
        new = None
        d0, d1 = (math.cos(h_in), math.sin(h_in)), (math.cos(h_out), math.sin(h_out))
        if c.get("shape"):      # the OpenDRIVE connecting road's own shape (CARLA's lane): kept, its ends eased
            cand = ease_shape(vs, d0, d1)
            if cand is not None and _kink(cand, h_in, h_out) <= KINK_DEG:
                new = cand
                eased += 1
        arc = arc_handle(d0, d1) if ARC_HANDLES else 1.0 / 3.0
        for handle in ([] if new else [arc] + [h for h in (1.0 / 3.0, 0.2, 0.1) if h < arc - 1e-6]):
            # a sharp turn's curve bulges: keep it on the junction's area (shorter handles)
            cand = bezier(vs[0], d0, vs[-1], d1, handle=handle)
            if not poly or all(_inside(q, poly, JUNCTION_MARGIN_M) for q in cand):
                new = cand
                break
        if new is None:
            outside += 1
            continue
        ln = lanes[via]
        ln.set("shape", _fmt_shape(new))
        if c.get("shape"):
            c.set("shape", _fmt_shape(new))      # a later netconvert pass draws the lane from it again
        ln.set("length", f"{max(0.1, polyline_length(new)):.2f}")
        r = min_radius([p[:2] for p in new], window=JUNCTION_WINDOW)
        if r is not None:
            v = max(CURVE_MIN_SPEED, math.sqrt(TURN_ACC * r))
            if v < float(ln.get("speed", 99)):
                ln.set("speed", f"{v:.2f}")
        n += 1
    if n or rounded or any(joined.values()):
        tree.write(net_path, encoding="UTF-8", xml_declaration=True)
    log(f"lanes: {rounded} with rounded corners; junctions: junction lanes joined to their lanes (gaps over "
        f"{GAP_M:g} m: {joined['moved']} moved, {joined['filled']} filled, {joined['trimmed']} trimmed, {joined['redrawn']} redrawn; {joined['overshoot']} lanes before trimmed back "
        f"to the next lane's start; {joined['overrun']} lanes running on over another road cut back to their "
        f"edge's end), "
        f"{n} junction lanes redrawn as smooth curves "
        f"(kinks over {KINK_DEG:g} deg; {eased} of them the OpenDRIVE's own shape with eased ends), {outside} left "
        f"as they were (a curve would leave the junction's area)")
    return n


def turnarounds(net_path):
    """The U-turn connections (dir "t") of a net that are not at a dead end: SUMO turns a car round on the spot within
    its own length (Eindhoven rush hour: a car reversed its heading at 33 km/h in front of the camera). Dead ends keep
    theirs, as there is no other way out. netconvert's --no-turnarounds does not remove the connections of a loaded
    net, so they are deleted like the lane shifts. Opt-in (map.drop_uturns): on the 19 maps (300 s, seed 42) SUMO
    teleported 125 vehicles instead of 98 without them (Taipei 9 -> 30: vehicles whose route needed one got stuck),
    Eindhoven's stayed at 1."""
    import sumolib
    net = sumolib.net.readNet(str(net_path), withInternal=False, withPedestrianConnections=False)
    out = []
    for e in net.getEdges():
        node = e.getToNode()
        ways_on = [o for o in node.getOutgoing()
                   if o.getToNode() != e.getFromNode() and any(ln.allows("passenger") or ln.allows("bicycle")
                                                               for ln in o.getLanes())]
        if not ways_on:
            continue                      # a dead end: the turnaround is the only way back
        for lane in e.getLanes():
            for c in lane.getOutgoing():
                if c.getDirection() == "t":
                    out.append({"from": e.getID(), "to": c.getTo().getID(), "fromLane": lane.getIndex(),
                                "toLane": c.getToLane().getIndex()})
    return out


def connection_xml(deletes, slowed):
    lines = ["<connections>"]
    for c in deletes:
        lines.append(f'    <delete from="{c["from"]}" to="{c["to"]}" fromLane="{c["fromLane"]}" toLane="{c["toLane"]}"/>')
    for c in slowed:
        lines.append(f'    <connection from="{c["from"]}" to="{c["to"]}" fromLane="{c["fromLane"]}" '
                     f'toLane="{c["toLane"]}" speed="{c["new_speed"]}"/>')
    lines.append("</connections>")
    return "\n".join(lines) + "\n"


def smooth(net_path, extra=(), log=print, drop_uturns=False, rules=None):
    """Rewrites net_path: sharp lane shifts dropped or slowed (netconvert, with the net's own options `extra`
    applied again; in the same pass the junction rules' patches, rules = (node types, edge speeds) from
    junctionrules.plan), then in the XML: lane corners rounded, kinked junction lanes redrawn, bends slowed (see the
    module doc). Returns the counts."""
    net_path = Path(net_path)
    deletes, slowed = plan(connections(net_path))
    uturns = turnarounds(net_path) if drop_uturns else []
    deletes = deletes + uturns
    with tempfile.TemporaryDirectory() as tmp:
        con = Path(tmp) / "smooth.con.xml"
        con.write_text(connection_xml(deletes, slowed))
        out = Path(tmp) / "smoothed.net.xml"
        from . import junctionrules
        patches = junctionrules.patch_files(tmp, *rules) if rules else []
        subprocess.check_call(["netconvert", "--no-warnings", "--sumo-net-file", str(net_path),
                               "--connection-files", str(con), *patches, *extra, "-o", str(out)])
        net_path.write_bytes(out.read_bytes())
    redrawn = redraw_junction_lanes(net_path, log)
    slow = slow_bends(net_path)
    log(f"junctions: {len(deletes) - len(uturns)} sharp lane shifts dropped (a straighter connection to the same road "
        f"exists), {len(slowed)} slowed to stay under {A_LAT:g} m/s^2, {len(uturns)} U-turns away from dead ends "
        f"dropped; {slow} lanes slowed for their bends")
    return {"deleted": len(deletes) - len(uturns), "uturns": len(uturns), "slowed": len(slowed), "curves": slow,
            "redrawn": redrawn}


def slow_bends(net_path):
    """Lanes get the speed of their tightest bend (curve_speed, on the shapes as they are now); in place. Junction
    lanes too, at TURN_ACC over a JUNCTION_WINDOW: netconvert's turn speed (--junctions.limit-turn-speed) comes from
    the turn's average radius and is not applied to shapes taken from the OpenDRIVE, so a 48 m junction lane with a
    7.9 m bend in it kept the road's 11.1 m/s (Shibuya :1479_7_0, 2026-12-05: a car took it at 8 m/s^2 lateral;
    215 of Shibuya's 1110 junction lanes were faster than their bends allow)."""
    import xml.etree.ElementTree as ET
    tree = ET.parse(net_path)
    n = 0
    for edge in tree.getroot().iter("edge"):
        fn = edge.get("function")
        if fn in ("walkingarea", "crossing"):
            continue
        internal = fn == "internal"
        for ln in edge.iter("lane"):
            shape = [q[:2] for q in _parse_shape(ln.get("shape", ""))]
            if internal:
                v = curve_speed(min_radius(shape, window=JUNCTION_WINDOW), float(ln.get("speed", 99)), a=TURN_ACC)
            else:
                v = curve_speed(min_radius(shape), float(ln.get("speed", 99)))
            if v is not None:
                ln.set("speed", f"{v:.2f}")
                n += 1
    b = bike_turn_speeds(tree.getroot())
    if n or b:
        tree.write(net_path, encoding="UTF-8", xml_declaration=True)
    return n


def _bikes_allowed(ln):
    allow, disallow = (ln.get("allow") or "").split(), (ln.get("disallow") or "").split()
    if allow:
        return "bicycle" in allow or "all" in allow
    return "bicycle" not in disallow and "all" not in disallow


def bike_turn_speeds(root, a=TURN_ACC, factor=BIKE_SPEED_FACTOR, top=BIKE_TOP, least=BIKE_TURN_MIN):
    """Junction lanes that bikes may use and that turn slower than a bike's top speed allows get the bike class a
    speed limit of their turn speed / factor (an edge type with a <restriction>, SUMO's speed per vehicle class), so
    a bike, which drivermix gives speedFactor `factor`, takes the turn at its lane's speed: with the factor on the
    car's limit a bike took junction 1202 of the TU/e twin at 5.6 m/s on a 7.5 m radius (4.1 m/s^2), and its CARLA
    bike swung 2.2 m wide and swerved back at 6.9 m/s^2, in view (twin_tue_campus 2026-12-13). In place; returns
    the junction edges given such a type."""
    import xml.etree.ElementTree as ET
    speeds = {}
    for edge in root.iter("edge"):
        if edge.get("function") != "internal" or (edge.get("type") or "").startswith("cc_bike_turn_"):
            continue
        vs = []
        for ln in edge.iter("lane"):
            if not _bikes_allowed(ln):
                continue
            shape = [q[:2] for q in _parse_shape(ln.get("shape", ""))]
            r = min_radius(shape, window=JUNCTION_WINDOW)
            v = float(ln.get("speed", 99))
            if r is not None:
                v = min(v, math.sqrt(a * r))
            vs.append(max(least, v))
        if vs and min(vs) < top:
            speeds[edge] = round(min(vs) / factor, 1)
    if not speeds:
        return 0
    have = {t.get("id") for t in root.findall("type")}
    kids = list(root)
    at = next((i for i, el in enumerate(kids) if el.tag not in ("location", "type")), len(kids))
    for v in sorted(set(speeds.values()), reverse=True):
        tid = f"cc_bike_turn_{v:.1f}"
        if tid in have:
            continue
        t = ET.Element("type", {"id": tid})
        ET.SubElement(t, "restriction", {"vClass": "bicycle", "speed": f"{v:.2f}"})
        t.tail = "\n\n    "
        root.insert(at, t)
        at += 1
    for edge, v in speeds.items():
        edge.set("type", f"cc_bike_turn_{v:.1f}")
    return len(speeds)
