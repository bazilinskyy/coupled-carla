"""Trams with and without signal priority (coupledcarla/trampriority.py) in SUMO alone, over several seeds.

    python tools/tram_priority.py experiments/portland_trams.yaml [--seeds 5] [--duration 1800] [--jobs 2] [--out DIR]

For each seed the trial's demand is made once (traffic.prepare) and run twice, with the experiment's own priority
settings and without. Prints, and writes to <out>/tram_priority.json: the trams' and the cars' mean time loss (SUMO's
timeLoss: against driving at the wanted speed; trams without their time at stops), the trams' waiting time and
speed, the difference per seed and its 95 % interval over the seeds, and checks that every stage of every light kept its
order and its amber and all-red times. No CARLA.
"""
import argparse
import copy
import json
import math
import statistics
import sys
import xml.etree.ElementTree as ET
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
T95 = {1: 12.71, 2: 4.30, 3: 3.18, 4: 2.78, 5: 2.57, 6: 2.45, 7: 2.36, 8: 2.31, 9: 2.26, 11: 2.20, 14: 2.14, 19: 2.09}


def trips(path):
    """{"tram" | "car" | "bus" | "bike": {vehicle: tripinfo attributes}}."""
    out = {}
    for _, el in ET.iterparse(str(path)):
        if el.tag == "tripinfo":
            v = el.get("vType", "")
            kind = "tram" if el.get("id").startswith("pt_tram_") else "bus" if el.get("id").startswith("pt") else \
                "bike" if el.get("id").startswith("bike") else "car"
            out.setdefault(kind, {})[el.get("id")] = {**{k: float(el.get(k)) for k in (
                "timeLoss", "waitingTime", "stopTime", "duration", "routeLength")}, "type": v}
            el.clear()
    return out


def check_lights(log, programmes, step=0.1):
    """Problems of the phases that ran ([(t, light, phase)] changes): out of order, or an intermediate phase whose time
    is not the programme's."""
    from coupledcarla.trampriority import is_stage
    bad, last = [], {}
    for t, tls, i in log:
        if tls in last:
            t0, j, first = last[tls]
            n = len(programmes[tls])
            if i != (j + 1) % n:
                bad.append(f"{tls}: phase {i} after {j} at {t:.0f} s")
            d, state = programmes[tls][j]
            if not first and not is_stage(state) and abs((t - t0) - d) > 0.15 + step:
                bad.append(f"{tls}: intermediate phase {j} ran {t - t0:.1f} s, not {d:.1f}")
            last[tls] = (t, i, False)
        else:
            last[tls] = (t, i, True)
    return bad


def run(job):
    cfg_file, duration, opts, seed, tag, step = job
    import sumolib
    import traci
    from coupledcarla import trampriority
    work = Path(cfg_file).parent
    info = work / f"tripinfo_{tag}.xml"
    cmd = [sumolib.checkBinary("sumo"), "-c", str(cfg_file), "--tripinfo-output", str(info),
           "--tripinfo-output.write-unfinished", "true", "--no-step-log", "true", "--no-warnings", "true",
           "--seed", str(seed), "--step-length", str(step), "--stop-output", str(work / f"stops_{tag}.xml"),
           "--collision.action", "warn",
           "--fcd-output", "NUL" if sys.platform == "win32" else "/dev/null"]
    traci.start(cmd, label=f"{tag}{seed}")
    con = traci.getConnection(f"{tag}{seed}")
    prio = trampriority.TramPriority(opts) if opts else None
    ids = con.trafficlight.getIDList()
    programmes = {}
    for k in ids:
        now = con.trafficlight.getProgram(k)
        g = next(g for g in con.trafficlight.getAllProgramLogics(k) if g.programID == now)
        if int(g.type) == 0 and len(g.phases) > 1:
            programmes[k] = [(float(p.duration), p.state) for p in g.phases]
    log, phase, collisions = [], {}, 0
    t = con.simulation.getTime()
    while t < duration:
        con.simulationStep()
        t = con.simulation.getTime()
        for k in programmes:
            i = con.trafficlight.getPhase(k)
            if phase.get(k) != i:
                phase[k] = i
                log.append((t, k, i))
        collisions += con.simulation.getCollidingVehiclesNumber()
        if prio is not None:
            prio.step(t, con, [v for v in con.vehicle.getIDList() if v.startswith("pt_tram_")])
    con.close()
    tr = trips(info)

    def mean(kind, key):
        rows = [v for v in tr.get(kind, {}).values() if v["duration"] >= 60.0]
        return sum(key(v) for v in rows) / len(rows) if rows else float("nan")
    out = {"seed": seed, "priority": bool(opts), "trams": len(tr.get("tram", {})), "cars": len(tr.get("car", {})),
           "collision_steps": collisions, "phase_problems": check_lights(log, programmes, step)[:20],
           "tram_loss_s": mean("tram", lambda v: v["timeLoss"]),
           "tram_wait_s": mean("tram", lambda v: v["waitingTime"]),
           "tram_kmh": 3.6 * sum(v["routeLength"] for v in tr.get("tram", {}).values())
           / max(1.0, sum(v["duration"] for v in tr.get("tram", {}).values())),
           "car_loss_s": mean("car", lambda v: v["timeLoss"]), "bus_loss_s": mean("bus", lambda v: v["timeLoss"]),
           "bike_loss_s": mean("bike", lambda v: v["timeLoss"]),
           "car_km": sum(v["routeLength"] for v in tr.get("car", {}).values()) / 1000.0}
    if prio is not None:
        out["actions"] = prio.summary()
    return out


def prepare(cfg, seed, duration, work):
    from coupledcarla import config, traffic
    c = copy.deepcopy(cfg)
    c["traffic"]["seed"] = seed
    return traffic.prepare(c, config.map_dir(c), Path(work), duration,
                           lambda m: print(f"  seed {seed}: {m}", flush=True))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("experiment")
    ap.add_argument("--seeds", type=int, default=5)
    ap.add_argument("--duration", type=float, default=1800.0)
    ap.add_argument("--jobs", type=int, default=2)
    ap.add_argument("--out", default="logs/tram_priority")
    a = ap.parse_args()
    from coupledcarla import config, trampriority, trams
    cfg = config.load(a.experiment)
    p = trampriority.settings(trams.options(cfg)["priority"])
    p["enabled"] = True
    out, step = Path(a.out), float(cfg["simulation"].get("sumo_step") or 0.1)
    jobs = []
    for seed in range(1, a.seeds + 1):
        f = prepare(cfg, seed, a.duration, (out / f"seed{seed}").resolve())
        jobs += [(str(f), a.duration, None, seed, "without", step), (str(f), a.duration, p, seed, "with", step)]
    with ProcessPoolExecutor(a.jobs) as ex:
        res = list(ex.map(run, jobs))
    pairs = [(res[i], res[i + 1]) for i in range(0, len(res), 2)]
    table = {}
    for key, name in (("tram_loss_s", "tram time loss (s)"), ("tram_wait_s", "tram waiting time (s)"),
                      ("tram_kmh", "tram speed with stops (km/h)"), ("car_loss_s", "car time loss (s)"),
                      ("bus_loss_s", "bus time loss (s)"), ("bike_loss_s", "bicycle time loss (s)")):
        d = [w[key] - o[key] for o, w in pairs]
        n = len(d)
        half = T95.get(n - 1, 1.96) * statistics.stdev(d) / math.sqrt(n) if n > 1 else float("nan")
        table[key] = {"name": name, "without": statistics.mean(o[key] for o, _ in pairs),
                      "with": statistics.mean(w[key] for _, w in pairs), "difference": statistics.mean(d), "ci95": half,
                      "per_seed": d}
        r = table[key]
        print(f"{name}: without priority {r['without']:.1f}, with {r['with']:.1f}, difference {r['difference']:+.1f} "
              f"(95 % interval +/- {half:.1f}, {n} seeds)")
    for o, w in pairs:
        print(f"seed {o['seed']}: trams {o['trams']}, cars {o['cars']}; {w['actions']}; collision steps without "
              f"{o['collision_steps']}, with {w['collision_steps']}; "
              f"phase problems without {len(o['phase_problems'])}, "
              f"with {len(w['phase_problems'])} {w['phase_problems'][:2]}")
    out.mkdir(parents=True, exist_ok=True)
    (out / "tram_priority.json").write_text(json.dumps({"experiment": str(a.experiment), "duration_s": a.duration,
                                                        "settings": p, "table": table, "runs": res}, indent=1))


if __name__ == "__main__":
    main()
