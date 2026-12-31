"""A bridge experiment for a port whose map exists: a participant at a ship's helm on the port's fairway, among the ships
of the port's own ships experiment.

    python -m coupledcarla.shipport experiments/ports/busan_ships.yaml ...      # writes <port>_bridge.yaml beside each
    python -m coupledcarla.shipport experiments/ports/*_ships.yaml --out experiments/ports

From the ships experiment: the map, the first ship (her hull and lane become the participant's) and the second one, who
sails the other way; or, where that lane has no start, the second one's lane against the first ship. The start is searched along the lane and checked against the water of the map (scenery.json), for
the first ship's hull and then for smaller ones (SMALLER) until one passes:
- she lies in the water, inside the map, at least a beam (and CLEAR_M) from the shore and the quays;
- straight ahead there is water as wide as she is and CLEAR_M more for ROOM_LENGTHS ship lengths (and ROOM_M);
- her bot, sailed here with the ship model in calm water, follows the lane without touching the shore or the other ship
  for at least SAIL_S seconds.
The limits are our choice. Every number goes to bridge_starts.json; a port without such a start gets no file, and the
reason is there. The depth is not looked at here: the lanes of the ships experiment lie in water deep enough for its ships
(ports.py). A published speed limit of the waterway (port: speed_limit_kmh) is her speed where it is below SPEED_KN.
"""
import argparse
import copy
import json
import math
import sys
from pathlib import Path

import numpy as np
import yaml

from . import shipmodel as sm
from .shippilot import Shore, clear_start, gap, outline, placed
from .shiproute import Track
from .ships import route_points

SMALLER = ["kvlcc2", "cruise", "kcs", "ropax", "feeder", "tanker", "barge", "tug"]     # largest first
SPEED_KN = 7.0
CLEAR_M, ROOM_LENGTHS, ROOM_M, SAIL_S = 20.0, 2.5, 300.0, 120.0
STEP_M, KEEP_M, MEET_M, DURATION_S = 25.0, 10.0, 20.0, 300.0


class Water:
    def __init__(self, shore):
        self.shore = shore

    def room(self, ring):
        """Metres from a placed outline to the shore; None: on land or off the map."""
        if ((ring < self.shore.lo) | (ring > self.shore.hi)).any() or self.shore.on_land(ring):
            return None
        d = self.shore.distance(ring)
        return 1e9 if d is None else d


def _ring(hull, n, e, psi):
    return placed(outline(hull), *sm.to_carla(n, e, psi))


def free_ahead(water, hull, n, e, psi, most=3000.0):
    """How far (m) she can go straight on with CLEAR_M beside her."""
    m = 0.0
    while m < most:
        r = water.room(_ring(hull, n + (m + STEP_M) * math.cos(psi), e + (m + STEP_M) * math.sin(psi), psi))
        if r is None or r < CLEAR_M:
            break
        m += STEP_M
    return m


def sail(water, hull, start, path, other=None, dt=0.5, speed_kn=SPEED_KN, stop=False):
    """Her bot from start (north, east, heading) along path in calm water, with the other ship (spec, hull, Track) on hers:
    {sailed_s, sailed_m, least_shore_m, least_gap_m}, for a trial's time or until she leaves the map or touches something; with
    stop, until she comes within KEEP_M of the shore once she has sailed SAIL_S (a lane that ends at a quay)."""
    ship = sm.Ship.at_speed(hull, speed_kn, *start)
    ship.autopilot = sm.Autopilot(waypoints=path, reach_m=0.5 * hull.lpp)
    o = None
    out = {"sailed_s": 0.0, "sailed_m": 0.0, "least_shore_m": None, "least_gap_m": None, "touched": None}
    while ship.t < DURATION_S:
        x, y = ship.x, ship.y
        ship.step(dt)
        if other is not None and ship.t >= float(other[0].get("start_s", 0.0)):
            if o is None:
                m0 = clear_start(water.shore, other[1], other[2]) or 0.0       # as shippilot puts her there
                n, e, psi = other[2].pose(m0)
                o = sm.Ship.at_speed(other[1], float(other[0].get("speed_kn") or other[1].service_speed_kn), n, e, psi)
                o.autopilot = sm.Autopilot(waypoints=other[2].ahead(m0), reach_m=0.5 * other[1].lpp)
            elif not o.autopilot.done:
                o.step(dt)
        ring = _ring(hull, ship.x, ship.y, ship.psi)
        if ((ring < water.shore.lo) | (ring > water.shore.hi)).any():
            break
        r = water.room(ring)
        if r is None:
            out["touched"] = "the shore"
            break
        if stop and r < KEEP_M and ship.t > SAIL_S:
            break
        out["least_shore_m"] = r if out["least_shore_m"] is None else min(r, out["least_shore_m"])
        if o is not None:
            if water.shore.on_land(_ring(other[1], o.x, o.y, o.psi)):
                out["touched"] = f"nothing, but {other[0]['id']} touches the land"
                break
            g = gap(ring, _ring(other[1], o.x, o.y, o.psi))
            out["least_gap_m"] = g if out["least_gap_m"] is None else min(g, out["least_gap_m"])
            if g <= 0.0:
                out["touched"] = other[0]["id"]
                break
        out["sailed_s"], out["sailed_m"] = ship.t, out["sailed_m"] + math.hypot(ship.x - x, ship.y - y)
    return out


def find_start(water, hulls, lane, other, speed_kn=SPEED_KN, stop=False):
    """(hull name, start, metres along the lane, the checks' numbers), or (None, why each hull failed)."""
    why = {}
    for name in hulls:
        hull = sm.preset(name)
        need = max(ROOM_M, ROOM_LENGTHS * hull.lpp)
        why[name] = "no place on the lane clear of the shore"
        for m in np.arange(0.5 * hull.lpp + STEP_M, lane.length, STEP_M):
            n, e, psi = lane.pose(m)
            r = water.room(_ring(hull, n, e, psi))
            if r is None or r < max(CLEAR_M, hull.beam):
                continue
            free = free_ahead(water, hull, n, e, psi)
            if free < need:
                why[name] = f"no {need:.0f} m of water straight ahead"
                continue
            run = sail(water, hull, (n, e, psi), lane.ahead(m + 0.5 * hull.lpp), other, speed_kn=speed_kn, stop=stop)
            if run["touched"] or run["sailed_s"] < SAIL_S or run["least_shore_m"] < KEEP_M or \
                    (run["least_gap_m"] is not None and run["least_gap_m"] < MEET_M):
                why[name] = f"her bot touches {run['touched']}" if run["touched"] else \
                    "her bot's voyage is too short or too close to the shore or the other ship"
                continue
            shore = {"shore_m": None if r > 1e8 else round(r, 1), "free_ahead_m": round(free, 0)}
            return name, (n, e, psi), float(m), {**shore, **{
                k: round(v, 1) if isinstance(v, float) else v for k, v in run.items() if k != "touched"}}
    return None, why


def bridge(cfg, geo, mdir):
    """(the bridge experiment or None, the report) of a ships experiment on its built map."""
    b = cfg["map"]["bbox"]
    (x0, y1), (x1, y0) = geo.to_carla(b[0], b[1]), geo.to_carla(b[2], b[3])
    try:
        bodies = json.loads((Path(mdir) / "scenery.json").read_text()).get("water") or []
    except (OSError, ValueError):
        return None, {"start": None, "why": "the map has no scenery.json: its water is not known"}
    if not bodies:
        return None, {"start": None, "why": "the map's scenery.json has no water"}
    level = max(bodies, key=lambda w: sum(len(r) for r in w.get("rings") or []))["level"]
    water = Water(Shore(bodies, level, ((x0, y0), (x1, y1))))
    fleet = cfg["ships"]["fleet"]
    sails = [s for s in fleet if not s.get("lies")]
    limit = (cfg.get("port") or {}).get("speed_limit_kmh")
    kn = min(SPEED_KN, math.floor(limit / 3.6 / sm.KNOT * 10.0) / 10.0) if limit else SPEED_KN
    first, why = sails[0], []
    k = SMALLER.index(first["hull"]) if first["hull"] in SMALLER else 0
    ways = [(sails[0], sails[1:2]), *([(sails[1], sails[:1])] if len(sails) > 1 else [])]
    for stop, (mine, others) in [(stop, way) for stop in (False, True) for way in ways]:
        lane = Track(route_points(geo, mine["route"]))
        other = (others[0], sm.preset(others[0]["hull"]), Track(route_points(geo, others[0]["route"]))) if others else None
        found = find_start(water, SMALLER[k:], lane, other, kn, stop)
        if found[0] is not None:
            break
        why.append({mine["id"]: found[1]})
    if found[0] is None:
        return None, {"start": None, "why": why}
    name, (n, e, psi), m, numbers = found

    def ll(p):
        lat, lon = geo.to_latlon(p[1], -p[0])
        return [round(float(lat), 6), round(float(lon), 6)]
    lat, lon = ll((n, e))
    heading = round(math.degrees(psi) % 360.0, 1)
    out = {k: copy.deepcopy(v) for k, v in cfg.items() if k in ("city", "port", "map", "traffic")}
    out = {"name": f"{cfg['name'].removesuffix('_ships')}_bridge", **out,
           "participants": [{"role": "helm", "kind": "ship", "hull": name,
                             "spawn": {"lat": lat, "lon": lon, "heading": heading}, "speed_kn": kn,
                             "input": "keyboard", "view": "bridge",
                             "bot": {"path": [ll(p) for p in lane.ahead(m + 0.5 * sm.preset(name).lpp)]}}],
           "ships": {"visual": "auto", "environment": {"wind_mps": "auto"}, "fleet": copy.deepcopy(others + [s for s in fleet if s.get("lies")])},
           "trials": [{"duration_s": int(numbers["sailed_s"])}]}     # to where she was checked: the map's edge
    return out, {"start": [lat, lon, heading], "hull": name, "role_hull": first["hull"], "lane": mine["id"], **numbers}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("experiments", nargs="+", help="ships experiments whose maps are built")
    ap.add_argument("--maps", default="maps", help="the folder of the built maps")
    ap.add_argument("--out", help="where to write (default: beside each experiment)")
    args = ap.parse_args(argv)
    from .geo import Geo
    report = {}
    for path in map(Path, args.experiments):
        cfg = yaml.safe_load(path.read_text())
        out = Path(args.out) if args.out else path.parent
        out.mkdir(parents=True, exist_ok=True)
        name, mdir = cfg["name"].removesuffix("_ships"), Path(args.maps) / cfg["map"]["name"]
        if not (mdir / "geo.net.xml").exists():
            exp, rep = None, {"start": None, "why": f"no built map in {mdir}"}
        else:
            exp, rep = bridge(cfg, Geo(mdir / "geo.net.xml"), mdir)
        report[name] = rep
        target = out / f"{name}_bridge.yaml"
        if exp is not None:
            c = cfg.get("city") or {}
            target.write_text(
                f"# {c.get('name', name)}, {c.get('country', '')}: a participant at the helm of a ship on the port's fairway,\n"
                f"# from her bridge. Generated from {path.name} by coupledcarla/shipport.py, which checked the start on the\n"
                f"# map's water (bridge_starts.json). Keys: docs/ships.md. The other ship keeps her route.\n"
                + yaml.safe_dump(exp, sort_keys=False, allow_unicode=True))
        elif target.exists():
            target.unlink()
        print(f"{name:16s} {json.dumps(rep, ensure_ascii=False)}", flush=True)
        done = out / "bridge_starts.json"
        old = json.loads(done.read_text()) if done.exists() else {}
        done.write_text(json.dumps({**old, **{name: rep}}, indent=1, ensure_ascii=False, sort_keys=True) + "\n")
    print(f"{sum(r['start'] is not None for r in report.values())} of {len(report)} ports have a bridge experiment")
    return 0


if __name__ == "__main__":
    sys.exit(main())
