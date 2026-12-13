"""Cycle paths vs walkers and cars in map folders, offline (no CARLA): the numbers behind cycle77 (2026-12-12).

For each map folder:
  kerbs        the crowd's kerb samples (crowdpeds.kerb_segments with the map's buildings and water) and how many
               lie on a cycle path (cyclepaths.of_mapdir: map.net.xml's bike-only lanes, the BGT's fietspaden),
               without and with the cycle-path pass (traffic.walkers.off_cycle_paths)
  bike ends    OpenDRIVE biking lanes that stop at a road<->road link without a lane link (the lane runs into the
               next road's sidewalk)
  car lanes    SUMO edges (map.net.xml) with a bike-only lane whose car lanes still let bikes in, and how many of
               those the bike-lane rule (cycletracks.keep_bikes_on_bike_lanes) closes to bikes
Parked bikes sunk into the paving (and other objects below the visible top of their ground): `python
tools/snap_scenery.py <experiment> --check` (a server, or --export <twin export>/ue).

usage: python tools/cycle_audit.py maps/<name> [maps/<name> ...] [--json out.json]
"""
import argparse
import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))


def kerbs(mdir, geo_net):
    from coupledcarla import crowdpeds
    walls, water = crowdpeds.walls_of(mdir), crowdpeds.water_of(mdir)
    cyc = crowdpeds.cycle_of(mdir, geo_net, print)
    out = {"sources": getattr(cyc, "sources", {})}
    for name, c in (("before", None), ("after", cyc)):
        st = {}
        segs = crowdpeds.kerb_segments(geo_net, walls=walls, water=water, stats=st, cycle=c)
        pts = [p for s in segs for k in (0, 1) if s.walkable[k] for p in s.sides[k]]
        on = sum(1 for x, y in pts if cyc and cyc.on_cycle(x, y, 0.0))
        out[name] = {"samples": len(pts), "on_cycle": on, "share": round(on / len(pts), 4) if pts else None,
                     "km": round(len(pts) * 2.5 / 1000, 2), **{k: v for k, v in st.items() if k.startswith("cycle")}}
    return out


def bike_ends(xodr):
    root = ET.parse(str(xodr)).getroot()
    n, ends = 0, []
    for r in root.iter("road"):
        if r.get("junction") not in (None, "-1"):
            continue
        lk = r.find("link")
        secs = r.findall("lanes/laneSection")
        for k, ls in enumerate(secs):
            for ln in ls.findall("left/lane") + ls.findall("right/lane"):
                if ln.get("type") != "biking":
                    continue
                n += 1
                l2 = ln.find("link")
                for tag, edge in (("predecessor", k == 0), ("successor", k == len(secs) - 1)):
                    rl = lk.find(tag) if lk is not None else None
                    if edge and rl is not None and rl.get("elementType") == "road" and not (
                            l2 is not None and l2.find(tag) is not None):
                        ends.append(f"{r.get('id')}:{ln.get('id')}:{tag}")
    return {"biking_lanes": n, "dead_ends": len(ends), "examples": ends[:10]}


def car_lanes(net_path):
    from coupledcarla import cycletracks
    return cycletracks.bike_lane_plan(net_path, stats_only=True)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("maps", nargs="+")
    ap.add_argument("--json")
    ap.add_argument("--no-kerbs", action="store_true")
    a = ap.parse_args(argv)
    res = {}
    for m in a.maps:
        mdir = Path(m)
        r = res[mdir.name] = {}
        if (mdir / "map.xodr").exists():
            r["bike_ends"] = bike_ends(mdir / "map.xodr")
        if (mdir / "map.net.xml").exists():
            try:
                r["car_lanes"] = car_lanes(mdir / "map.net.xml")
            except Exception as err:  # noqa: BLE001
                r["car_lanes"] = {"error": f"{type(err).__name__}: {err}"}
        if not a.no_kerbs and (mdir / "geo.net.xml").exists():
            import sumolib
            geo_net = sumolib.net.readNet(str(mdir / "geo.net.xml"), withInternal=True,
                                          withPedestrianConnections=False)
            r["kerbs"] = kerbs(mdir, geo_net)
        print(mdir.name, json.dumps(r), flush=True)
    if a.json:
        Path(a.json).write_text(json.dumps(res, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
