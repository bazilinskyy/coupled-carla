"""Routing on OSM-derived maps: CARLA's GlobalRoutePlanner with a bounded topology walk.

CARLA 0.9.16's GlobalRoutePlanner walks each topology segment with `next()` until it is within one resolution
step of the segment's exit. On OSM-derived OpenDRIVE that walk can branch away from the exit (it always takes
the first successor) and then never ends: it ran out of memory on the Eindhoven map. Here the walk is capped at
a few times the straight-line length of the segment, and a segment whose walk does not reach its exit keeps
only the steps taken so far.

CARLA's planner also adds the loose ends of the map (a lane that ends without a successor) as graph edges with no
direction vectors (net_vector None), and its turn decision takes every other edge leaving a node into np.cross: a
route that turns at a node where such a dead end leaves crashed ("At least one array has zero dimension"; the AV's
right turn from Parklaan into Nachtegaallaan, eindhoven_centre, 2026-12-12). Those edges get their vectors here.

CARLA's trace_route ends a route at its destination only when a lane point comes within two resolution steps of
it, measured in 3D. A destination given at height 0 (a lat/lon point) on a road more than that above 0 was never
"reached": the route ran on to the end of that road, and a route through several points doubled back to each of
them (cars of a gap study turned round after their crossing and drove into each other, eindhoven_centre at 4.7 m,
2026-12-27). trace_route here puts both ends on their lanes first.
"""
import math
import os
import sys

import carla

sys.path.append(os.path.join(os.environ.get("CARLA_ROOT", ""), "PythonAPI", "carla"))
try:
    from agents.navigation.global_route_planner import GlobalRoutePlanner  # noqa: E402
except ModuleNotFoundError as err:   # the carla wheel has no agents: a client machine needs a CARLA tree's PythonAPI
    raise ModuleNotFoundError(
        f"CARLA's navigation agents (PythonAPI/carla/agents) not found ({err}): set CARLA_ROOT to a CARLA folder "
        f"that has PythonAPI/carla/agents (now {os.environ.get('CARLA_ROOT') or 'unset'})") from err

import numpy as np  # noqa: E402


class SafeGlobalRoutePlanner(GlobalRoutePlanner):
    def _build_topology(self):
        self._topology = []
        res = self._sampling_resolution
        for wp1, wp2 in self._wmap.get_topology():
            l1, l2 = wp1.transform.location, wp2.transform.location
            x1, y1, z1, x2, y2, z2 = np.round([l1.x, l1.y, l1.z, l2.x, l2.y, l2.z], 0)
            seg = {"entry": wp1, "exit": wp2, "entryxyz": (x1, y1, z1), "exitxyz": (x2, y2, z2), "path": []}
            if l1.distance(l2) > res:
                limit = int(3 * l1.distance(l2) / res) + 50
                nxt = wp1.next(res)
                w = nxt[0] if nxt else None
                while w is not None and w.transform.location.distance(l2) > res and limit > 0:
                    seg["path"].append(w)
                    # prefer the successor that stays on the segment's road and lane, else the first
                    succ = w.next(res)
                    if not succ:
                        break
                    same = [s for s in succ if s.road_id == wp2.road_id and s.lane_id == wp2.lane_id]
                    w = same[0] if same else min(succ, key=lambda s: s.transform.location.distance(l2))
                    limit -= 1
            else:
                nxt = wp1.next(res)
                if not nxt:
                    continue
                seg["path"].append(nxt[0])
            self._topology.append(seg)


    def trace_route(self, origin, destination):
        """CARLA's trace_route with both ends on their lanes (with the road's height), so that the route ends at
        `destination` on a road at any height, not at the end of its road (see the module text)."""
        return super().trace_route(on_lane(self._wmap, origin), on_lane(self._wmap, destination))

    def _find_loose_ends(self):
        super()._find_loose_ends()
        for _, _, e in self._graph.edges(data=True):
            if e.get("net_vector") is None and e.get("entry_waypoint") is not None and e.get("exit_waypoint") is not None:
                a, b = e["entry_waypoint"].transform, e["exit_waypoint"].transform
                f, g = a.rotation.get_forward_vector(), b.rotation.get_forward_vector()
                d = np.array([b.location.x - a.location.x, b.location.y - a.location.y, b.location.z - a.location.z])
                n = float(np.linalg.norm(d))
                e["net_vector"] = list(d / n) if n > 1e-6 else [g.x, g.y, g.z]
                e["entry_vector"] = np.array([f.x, f.y, f.z])
                e["exit_vector"] = np.array([g.x, g.y, g.z])


def on_lane(world_map, location):
    """`location` on the driving lane nearest to it, as CARLA's planner looks it up: with the road's height."""
    wp = world_map.get_waypoint(location)
    return wp.transform.location if wp is not None else location


def route(world_map, start, end, resolution=2.0, planner=None):
    """[(carla.Waypoint, RoadOption)] from start to end (carla.Location), or [] when there is no route."""
    planner = planner or SafeGlobalRoutePlanner(world_map, resolution)
    try:
        return planner.trace_route(start, end)
    except Exception:  # noqa: BLE001 - networkx raises NetworkXNoPath and friends
        return []


def route_length(plan):
    return sum(a[0].transform.location.distance(b[0].transform.location) for a, b in zip(plan, plan[1:]))


def bearing(a, b):
    return math.degrees(math.atan2(b.y - a.y, b.x - a.x))
