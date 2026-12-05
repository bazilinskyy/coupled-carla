"""Vehicles inside a scramble crossing's box while people walk, and how a driver crossed it, from a trial's logs.

The box: the internal lanes of the scramble light's nodes, the edges inside it and the first EXIT_CLEAR_M of its exits
(box_spec, from the trial's net; a vehicle waiting at an entry stop line, before the crosswalk, is not in it); the
driver's pass uses the convex hull of the map's OSM scramble crossings (map.osm, or real/osm_crossings.json). The walk: each "scramble" phase of the junction's light in
sumo/tls_states.xml (the all-red block, its last walk + flashing + clearance s). Vehicles: every SUMO vehicle of
sumo/sumo_fcd.xml.gz (10 Hz, lat/lon). The driver: the participant rows of frames.csv (--role).

    python tools/box_check.py logs/<exp>/<stamp>_trial0 --map maps/shibuya_twin [--window 32 57] [--role driver]

Prints per walk phase the vehicles in the box (and how long each stayed), and for the driver when it entered and
left the box within the window. Exit status 1 when a vehicle stood in the box during a walk, or the driver did not
cross the whole box within the window (when one is given).
"""
import argparse
import csv
import gzip
import json
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from coupledcarla import pedsignals  # noqa: E402

def hull(points):
    """Convex hull (Andrew's monotone chain) of [(x, y)], counter-clockwise."""
    pts = sorted(set(points))
    if len(pts) < 3:
        return pts

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lo, up = [], []
    for p in pts:
        while len(lo) >= 2 and cross(lo[-2], lo[-1], p) <= 0:
            lo.pop()
        lo.append(p)
    for p in reversed(pts):
        while len(up) >= 2 and cross(up[-2], up[-1], p) <= 0:
            up.pop()
        up.append(p)
    return lo[:-1] + up[:-1]


def inside(poly, x, y):
    """Point in a convex counter-clockwise polygon."""
    n = len(poly)
    if n < 3:
        return False
    for i in range(n):
        (ax, ay), (bx, by) = poly[i], poly[(i + 1) % n]
        if (bx - ax) * (y - ay) - (by - ay) * (x - ax) < 0:
            return False
    return True


def box_of(map_dir):
    """The scramble box as a hull of (lon, lat) of the largest cluster of OSM scramble points; [] without one."""
    pts = pedsignals.osm_crossings(Path(map_dir), fetch=False)["scramble"]
    if not pts:
        return []
    cl = pedsignals.clusters(pts, reach=pedsignals.SCRAMBLE_CLUSTER_M / 111000.0)
    cx, cy = cl[0][0], cl[0][1]
    near = [(lo, la) for la, lo in pts if math.hypot(la - cx, (lo - cy) * math.cos(math.radians(cx))) * 111000.0 <= 70]
    return hull(near)


def walk_phases(tls_states, tls_prefix="scramble", timing=None, min_all_red=30.0):
    """[(start, end)] of the walks of a light whose id starts with tls_prefix: SUMO writes a state only when it
    changes, so a walk is an all-red block of at least min_all_red s (all-red clearance, "box-clear" and "scramble"
    in one), its last walk + flashing + clearance seconds (scramble.DEFAULTS; the phase's lead comes first)."""
    from coupledcarla.scramble import DEFAULTS
    tm = timing or DEFAULTS
    tail = tm["walk_s"] + tm["flash_s"] + tm["clear_s"]
    out, start = [], None
    for _, el in ET.iterparse(str(tls_states)):
        if el.tag != "tlsState" or not el.get("id", "").startswith(tls_prefix):
            continue
        t, st = float(el.get("time")), el.get("state") or ""
        if set(st) <= {"r"}:
            if start is None:
                start = t
        elif start is not None:
            if t - start >= min_all_red:
                out.append((max(start, t - tail), t))
            start = None
        el.clear()
    return out


def declared_timing(net_file, tls_prefix="scramble"):
    """The walk timing of a scramble light that runs a declared programme (signalprogrammes.ped_timing), or None."""
    from coupledcarla.signalprogrammes import ped_timing
    if not Path(net_file).exists():
        return None
    for _, el in ET.iterparse(str(net_file), events=("end",)):
        if el.tag == "tlLogic" and (el.get("id") or "").startswith(tls_prefix):
            tm = ped_timing([(float(ph.get("duration")), ph.get("state"), ph.get("name") or "")
                             for ph in el.findall("phase")])
            if tm:
                return tm
        elif el.tag == "junction":
            break
    return None


def box_spec(net_file):
    """(nodes, inner edges, exit edges) of the scramble box of a trial's net (boxguard: the lights scramble<k>):
    a vehicle is in the box on an internal lane of one of the nodes, on an inner edge, or within EXIT_CLEAR_M of an
    exit's start; one waiting at an entry stop line (before the crosswalk, stoplines.py) is not."""
    import sumolib
    from coupledcarla import boxguard
    net = sumolib.net.readNet(str(net_file), withInternal=True)
    ids = [tl.getID() for tl in net.getTrafficLights() if tl.getID().startswith("scramble")]
    if not ids:
        return None
    inner = boxguard.box_inner_edges(net, ids)
    _entries, exits = boxguard.box_lanes(net, ids)
    nodes = set()
    for tl in net.getTrafficLights():
        if tl.getID() in ids:
            for in_lane, _o, _i in tl.getConnections():
                nodes.add(in_lane.getEdge().getToNode().getID())
    for e in inner:
        nodes.add(net.getEdge(e).getToNode().getID())
        nodes.add(net.getEdge(e).getFromNode().getID())
    return nodes, set(inner), set(exits)


def in_box(spec, lane, pos):
    nodes, inner, exits = spec
    if lane.startswith(":"):
        return lane[1:].rsplit("_", 2)[0] in nodes
    edge = lane.rsplit("_", 1)[0]
    if edge in inner:
        return True
    from coupledcarla.boxguard import EXIT_CLEAR_M
    return edge in exits and pos < EXIT_CLEAR_M


def vehicles_in_box(fcd, box, phases, spec=None):
    """{phase index: {vehicle id: [first t, last t, n samples, min speed]}} of FCD vehicles in the box in a walk
    (spec: box_spec, by lane; else the hull box of (lon, lat))."""
    out = {i: {} for i in range(len(phases))}
    t = None
    with gzip.open(fcd) if str(fcd).endswith(".gz") else open(fcd, "rb") as f:
        for ev, el in ET.iterparse(f, events=("start", "end")):
            if el.tag == "timestep":
                if ev == "start":
                    t = float(el.get("time"))
                else:
                    el.clear()
                continue
            if el.tag != "vehicle" or ev != "start" or t is None:
                continue
            k = next((i for i, (a, b) in enumerate(phases) if a <= t < b), None)
            if k is not None and el.get("x"):
                x, y = float(el.get("x")), float(el.get("y"))
                if (in_box(spec, el.get("lane") or "", float(el.get("pos") or 0)) if spec is not None
                        else inside(box, x, y)):
                    r = out[k].setdefault(el.get("id"), [t, t, 0, 1e9])
                    r[1], r[2], r[3] = t, r[2] + 1, min(r[3], float(el.get("speed", 0)))
    return out


def driver_track(frames_csv, role="driver"):
    """[(t, lon, lat)] of the participant with that role."""
    out = []
    with open(frames_csv, newline="") as f:
        for r in csv.DictReader(f, delimiter=";"):
            if r["kind"] == "participant" and (not role or r.get("role") == role):
                try:
                    out.append((float(r["timestamp"]), float(r["lon"]), float(r["lat"])))
                except (TypeError, ValueError):
                    continue
    return out


def crossing(track, box, window=None):
    """(entered, left) times of the driver's first full pass through the box (None when it never left it)."""
    t_in = None
    for t, x, y in track:
        if window and t < window[0] - 30:
            continue
        ins = inside(box, x, y)
        if ins and t_in is None:
            t_in = t
        elif not ins and t_in is not None:
            return t_in, t
    return t_in, None


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("trial")
    ap.add_argument("--map", required=True)
    ap.add_argument("--window", nargs=2, type=float)
    ap.add_argument("--role", default="driver")
    ap.add_argument("--json", action="store_true")
    a = ap.parse_args(argv)
    trial = Path(a.trial)
    box = box_of(a.map)
    if not box:
        print("no scramble crossing on this map")
        return 0
    cfg = ET.parse(trial / "sumo" / "trial.sumocfg").find(".//net-file").get("value")
    net_file = Path(cfg) if Path(cfg).is_absolute() else trial / "sumo" / cfg
    phases = walk_phases(trial / "sumo" / "tls_states.xml", timing=declared_timing(net_file))
    spec = box_spec(net_file) if net_file.exists() else None
    inbox = vehicles_in_box(trial / "sumo" / "sumo_fcd.xml.gz", box, phases, spec)
    res = {"walks": [], "driver": None}
    bad = False
    for i, (s, e) in enumerate(phases):
        vs = {v: {"from": r[0], "to": r[1], "s": round(r[1] - r[0], 1), "min_speed": round(r[3], 2)}
              for v, r in inbox[i].items()}
        stood = {v: d for v, d in vs.items() if d["min_speed"] < 0.5}
        bad |= bool(stood)
        res["walks"].append({"from": s, "to": e, "vehicles": len(vs), "stood": len(stood), "detail": vs})
    track = driver_track(trial / "frames.csv", a.role)
    if track:
        t_in, t_out = crossing(track, box, a.window)
        ok = t_in is not None and t_out is not None and (not a.window or (a.window[0] <= t_in and t_out <= a.window[1]))
        res["driver"] = {"entered": t_in, "left": t_out, "within_window": ok}
        if a.window:
            bad |= not ok
    if a.json:
        print(json.dumps(res, indent=1, default=str))
    else:
        for w in res["walks"]:
            print(f"walk {w['from']:.1f}-{w['to']:.1f} s: {w['vehicles']} vehicles in the box, {w['stood']} stood "
                  f"there" + (": " + ", ".join(f"{v} {d['from']:.1f}-{d['to']:.1f} s" for v, d in w["detail"].items())
                              if w["vehicles"] else ""))
        if res["driver"]:
            d = res["driver"]
            print(f"driver: in the box {d['entered']} s, out {d['left']} s"
                  + (f" (window {a.window[0]:g}-{a.window[1]:g} s: {'ok' if d['within_window'] else 'NOT within'})"
                     if a.window else ""))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
