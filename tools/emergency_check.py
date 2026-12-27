#!/usr/bin/env python3
"""Does the traffic make way, and does it help? SUMO alone, without CARLA: an experiment's emergency vehicle
(coupledcarla/emergency.py) drives its route through the same traffic four times per seed:

    ordinary    without blue lights: an ordinary vehicle of the same size
    alone       with blue lights (faster, through red), but nobody makes way (reaction_m 0)
    way         ... and the traffic makes way (SUMO's bluelight device)
    priority    ... and the lights turn green for it

    python tools/emergency_check.py experiments/eindhoven_emergency.yaml --seeds 1 2 3 4 5 [--jobs 4] [--out DIR]

Prints the travel times, the vehicles it overtook, how far to the side the vehicles in its way moved (the change of
their lateral position in the lane while it was within reaction_m behind them), collisions, and writes them to
DIR/emergency_check.csv."""
import argparse
import copy
import csv
import statistics
import sys
import tempfile
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from coupledcarla import config, drivers, emergency, traffic      # noqa: E402

VARIANTS = ("ordinary", "alone", "way", "priority")
FIELDS = ["seed", "variant", "vehicle", "start_s", "travel_s", "mean_kmh", "stopped_s", "overtaken", "in_way",
          "moved_aside", "median_shift_m", "collisions", "teleported"]


def variant(tc, name):
    tc = copy.deepcopy(tc)
    e = tc["emergency"]
    for v in e["vehicles"]:
        v["lights"], v["priority"] = name != "ordinary", name == "priority"
        if name == "ordinary":
            v["siren"] = False
    if name == "alone":
        e["reaction_m"] = 0
    return tc


def run(args):
    path, seed, name, work, step, limit = args
    import traci
    from sumolib import checkBinary
    cfg = config.load(path)
    tc = variant(config.trial_config(cfg, cfg["trials"][0]), name)
    tc["traffic"]["seed"] = seed
    out = Path(work) / f"{seed}_{name}"
    out.mkdir(parents=True, exist_ok=True)
    cfg_file = traffic.prepare(tc, config.map_dir(tc), out, limit, lambda m: None)
    label = f"{seed}_{name}"
    traci.start([checkBinary("sumo"), "-c", str(cfg_file), "--step-length", str(step), "--no-step-log", "true",
                 "--no-warnings", "true", *drivers.SUMO_ARGS], label=label)
    em = emergency.EmergencyRun(tc, config.map_dir(tc), out, lambda m: None)
    reach = float(config.DEFAULTS["emergency"]["reaction_m"])
    st = {sid: {"n": 0, "stop": 0, "dist": 0.0, "ahead": set(), "over": set(), "lat": {}, "t0": None, "t1": None,
                "tele": 0} for sid in em.specs}
    hits = set()
    for i in range(int(limit / step)):
        t = i * step
        traci.simulationStep()
        em.sumo_step(t)
        hits |= {frozenset((c.collider, c.victim)) for c in traci.simulation.getCollisions()}
        there = set(traci.vehicle.getIDList())
        tele = set(traci.simulation.getStartingTeleportIDList())
        for sid, s in st.items():
            s["tele"] += sid in tele
            if sid not in there:
                if s["t0"] is not None and s["t1"] is None:
                    s["t1"] = t
                continue
            s["t0"] = t if s["t0"] is None else s["t0"]
            s["t1"] = None                               # SUMO had only teleported it
            s["stop"] += traci.vehicle.getSpeed(sid) < 0.5
            s["dist"] = traci.vehicle.getDistance(sid)
            edge, pos = traci.vehicle.getRoadID(sid), traci.vehicle.getLanePosition(sid)
            if edge.startswith(":"):
                continue
            for o in traci.edge.getLastStepVehicleIDs(edge):
                if o == sid or traci.vehicle.getVehicleClass(o) in ("bicycle", "pedestrian"):
                    continue
                gap = traci.vehicle.getLanePosition(o) - pos
                if 0 < gap < reach:
                    s["ahead"].add(o)
                    lane = traci.vehicle.getLaneIndex(o)
                    s["lat"].setdefault((o, lane), []).append(traci.vehicle.getLateralLanePosition(o))
                elif gap < 0 and o in s["ahead"]:
                    s["over"].add(o)
        if len(em.gone) == len(st):                      # ... a tick later than st, as it looks every 0.2 s
            break
    traci.close()
    em.close()
    rows = []
    for sid, s in st.items():
        far = {}
        for (o, _), lat in s["lat"].items():
            far[o] = max(far.get(o, 0.0), max(lat) - min(lat))
        t = None if s["t1"] is None or sid not in em.arrived else s["t1"] - s["t0"]
        rows.append({"seed": seed, "variant": name, "vehicle": sid[len(emergency.PREFIX):],
                     "start_s": s["t0"], "travel_s": None if t is None else round(t, 1),
                     "mean_kmh": None if not t else round(3.6 * s["dist"] / t, 1),
                     "stopped_s": round(s["stop"] * step, 1), "overtaken": len(s["over"]), "in_way": len(far),
                     "moved_aside": sum(v > 0.3 for v in far.values()),
                     "median_shift_m": round(statistics.median(far.values()), 2) if far else None,
                     "collisions": sum(sid in h for h in hits), "teleported": s["tele"]})
    return rows


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("experiment")
    ap.add_argument("--seeds", type=int, nargs="+", default=[1, 2, 3, 4, 5])
    ap.add_argument("--variants", nargs="+", default=list(VARIANTS), choices=VARIANTS)
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--step", type=float, default=0.05)
    ap.add_argument("--limit", type=float, default=600.0, help="longest run (s)")
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    work = Path(a.out or tempfile.mkdtemp(prefix="emergency_check_")).resolve()
    work.mkdir(parents=True, exist_ok=True)
    jobs = [(a.experiment, seed, v, str(work), a.step, a.limit) for seed in a.seeds for v in a.variants]
    with ProcessPoolExecutor(a.jobs) as ex:
        rows = [r for rs in ex.map(run, jobs) for r in rs]
    with open(work / "emergency_check.csv", "w", newline="") as f:
        w = csv.DictWriter(f, FIELDS, delimiter=";")
        w.writeheader()
        w.writerows(rows)
    print(" ".join(f"{k:>14}" for k in FIELDS))
    for r in rows:
        print(" ".join(f"{'' if r[k] is None else r[k]!s:>14}" for k in FIELDS))
    print()
    for vid in sorted({r["vehicle"] for r in rows}):
        for name in a.variants:
            of = [r for r in rows if r["vehicle"] == vid and r["variant"] == name]
            done = [r["travel_s"] for r in of if r["travel_s"] is not None]
            if done:
                mid = statistics.median(done + [float("inf")] * (len(of) - len(done)))
                mid = "over the limit" if mid == float("inf") else f"{mid:.1f} s"
                print(f"{vid} {name}: travel time median {mid} (not arrived = longest), of those that arrived mean "
                      f"{statistics.mean(done):.1f} s (min {min(done):.1f}, max {max(done):.1f}; {len(done)} of "
                      f"{len(of)} arrived), moved aside "
                      f"{sum(r['moved_aside'] for r in of)} of {sum(r['in_way'] for r in of)} vehicles in its way")
            else:
                print(f"{vid} {name}: did not arrive within {a.limit:g} s")
    print(f"written: {work / 'emergency_check.csv'}")


if __name__ == "__main__":
    main()
