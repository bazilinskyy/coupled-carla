"""Where signal heads, their poles and road signs stand, measured against the road-design rules (no CARLA, no SUMO).

The rules (README "Signals and signs: where they stand"), from each country's road-design norms:
- a pedestrian (or cyclist) head stands at an end of its crossing, on the kerb or in the verge, facing along the
  crossing towards the people about to cross (far-side heads: NL, JP, ES, UK, US; CROW, 信号機設置の指針, MUTCD
  4E.08);
- a vehicle head stands at its approach's stop line, beside the carriageway on the kerb side, facing the approach;
- a pole stands at the kerb edge or in the verge (the obstacle strip along the kerb), never in the walking width:
  KERB_STRIP_M past the carriageway at most, leaving the free footpath behind it (NL CROW 1.5-1.8 m, ES Orden
  TMA/851/2021 1.8 m, JP 道路構造令 2 m, US PROWAG 1.2 m);
- a sign faces the traffic it regulates and stands on that traffic's kerb side (right, left on left-hand roads),
  near the carriageway (NL: 0.6-3.6 m from the paved edge; ES 8.1-IC: at least 0.5 m; US MUTCD: 2 ft from the curb
  face in towns), not in the middle of a pavement;
- nothing inside a building or facing a wall close in front, no two posts stacked on one spot.

Each check takes plain numbers and callables (kerb distance, buildings, lanes), so tests run without CARLA;
tools/signal_placement_audit.py feeds them from a built map (carla.Map from map.xodr offline, sumolib) and writes
the per-map table.
"""
from __future__ import annotations

import math

AT_CROSSING_M = 2.0      # a pedestrian head farther than this from its crosswalk is not at it
AT_STOP_M = 6.0          # a vehicle head farther than this (along its lane) from its stop line is not at it
FACING_DEG = 30.0        # a head or sign turned more than this from its crossing / approach faces the wrong way
KERB_STRIP_M = 1.2       # a pole farther than this past the carriageway's edge stands in the walking width
SIGN_STRIP_M = 1.5       # a sign post farther than this past the carriageway's (incl. cycle track's) edge, likewise
WALL_M = 1.0             # a building this close in front of a head or sign: it faces a wall
STACK_M = 0.3            # two posts this close: stacked duplicates


def angle(a, b):
    """The absolute difference of two angles in degrees, 0..180."""
    return abs((a - b + 180.0) % 360.0 - 180.0)


def face_of(travel_yaw):
    """A head's face direction (deg): its lenses look against its travel yaw (signals' convention)."""
    return (travel_yaw + 180.0) % 360.0


def point_poly_dist(x, y, poly):
    """Metres from (x, y) to polygon poly [(x, y)] (0 inside)."""
    inside = False
    n = len(poly)
    best = math.inf
    for i in range(n):
        (x0, y0), (x1, y1) = poly[i], poly[(i + 1) % n]
        if (y0 > y) != (y1 > y) and x < (x1 - x0) * (y - y0) / ((y1 - y0) or 1e-12) + x0:
            inside = not inside
        dx, dy = x1 - x0, y1 - y0
        L2 = dx * dx + dy * dy
        u = max(0.0, min(1.0, ((x - x0) * dx + (y - y0) * dy) / L2)) if L2 > 0 else 0.0
        best = min(best, math.hypot(x - x0 - u * dx, y - y0 - u * dy))
    return 0.0 if inside else best


def walking_axis(poly, road_yaw):
    """The direction (deg) people walk over a crosswalk: across the road at its middle (road_yaw, the lane's
    direction there, deg), or None."""
    if road_yaw is None:
        return None
    return (road_yaw + 90.0) % 360.0


def ped_checks(x, y, travel_yaw, poly, road_yaw, kerb_m, in_building=False, wall_ahead=False, cycle_m=0.0):
    """{problem: bool} of a pedestrian head at (x, y) with travel yaw (deg) for crosswalk poly: not_at_crossing
    (more than AT_CROSSING_M from it, not counting cycle_m: the cycle path between them, when the head stands past
    one), facing_off (its face more than FACING_DEG off the walking line, or looking away from the crosswalk),
    in_walk (kerb_m: metres past the traffic's edge, cycle paths included; negative on a lane), on_lane,
    in_building, faces_wall."""
    cx = sum(p[0] for p in poly) / len(poly)
    cy = sum(p[1] for p in poly) / len(poly)
    face = face_of(travel_yaw)
    towards = math.degrees(math.atan2(cy - y, cx - x))
    axis = walking_axis(poly, road_yaw)
    off = angle(face, towards) > 90.0 or (axis is not None and min(angle(face, axis), angle(face, axis + 180.0))
                                          > FACING_DEG)
    return {"not_at_crossing": point_poly_dist(x, y, poly) - cycle_m > AT_CROSSING_M, "facing_off": off,
            "in_walk": kerb_m is not None and kerb_m > KERB_STRIP_M,
            "on_lane": kerb_m is not None and kerb_m < 0.0,
            "in_building": bool(in_building), "faces_wall": bool(wall_ahead)}


def vehicle_checks(dist_to_stop, travel_yaw, lane_yaw, kerb_m, in_building=False, wall_ahead=False):
    """{problem: bool} of a vehicle head: not_at_stop (dist_to_stop: metres from its approach's stop line),
    facing_off (travel yaw vs the approach lane's direction at the stop line), in_walk, on_lane, in_building,
    faces_wall."""
    return {"not_at_stop": dist_to_stop is None or dist_to_stop > AT_STOP_M,
            "facing_off": lane_yaw is not None and angle(travel_yaw, lane_yaw) > FACING_DEG,
            "in_walk": kerb_m is not None and kerb_m > KERB_STRIP_M,
            "on_lane": kerb_m is not None and kerb_m < 0.0,
            "in_building": bool(in_building), "faces_wall": bool(wall_ahead)}


def side_of(x, y, lx, ly, lane_yaw):
    """+1 when (x, y) is right of a lane point (lx, ly) heading lane_yaw (CARLA: y to the south, so right is
    yaw + 90), -1 left."""
    r = math.radians(lane_yaw + 90.0)
    return 1 if (x - lx) * math.cos(r) + (y - ly) * math.sin(r) >= 0 else -1


def sign_checks(x, y, face_yaw, governed, edge_m, lefthand, opposite_between=False, in_building=False,
                wall_ahead=False):
    """{problem: bool} of a sign post at (x, y) whose plates face face_yaw (deg). governed: (lane x, lane y, lane
    yaw) of the nearest carriageway lane whose traffic reads it (travel within 45 deg of face + 180, or of face for
    a no-entry sign facing against a one-way lane), or None: facing_off (no such lane: it is turned across every
    road near it); wrong_side: it stands on the far side of its traffic
    (left of it on right-hand roads) with the other direction's lanes in between (opposite_between); in_walk:
    edge_m (metres past the outermost carriageway or cycle lane beside it) over SIGN_STRIP_M; in_building,
    faces_wall."""
    out = {"facing_off": governed is None, "wrong_side": False,
           "in_walk": edge_m is not None and edge_m > SIGN_STRIP_M,
           "in_building": bool(in_building), "faces_wall": bool(wall_ahead)}
    if governed is not None:
        lx, ly, lyaw = governed
        kerb = -1 if lefthand else 1
        out["wrong_side"] = side_of(x, y, lx, ly, lyaw) != kerb and bool(opposite_between)
    return out


def stacked(points, r=STACK_M):
    """Indices of posts (x, y, yaw) standing within r of an earlier one facing the same way (within 20 deg)."""
    out, cells = set(), {}
    for i, (x, y, yaw) in enumerate(points):
        key = (round(x / r), round(y / r))
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                for j in cells.get((key[0] + dx, key[1] + dy), ()):
                    px, py, pyaw = points[j]
                    if math.hypot(px - x, py - y) < r and angle(pyaw, yaw) < 20.0:
                        out.add(i)
        cells.setdefault(key, []).append(i)
    return sorted(out)


def tally(rows):
    """{problem: count} over rows [{problem: bool}] plus "n"."""
    out = {"n": len(rows)}
    for r in rows:
        for k, v in r.items():
            if isinstance(v, bool):
                out[k] = out.get(k, 0) + int(v)
    return out
