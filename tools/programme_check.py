"""Check a map's declared signal programmes as SUMO runs them, and what the pedestrians see (SUMO only, no CARLA).

    python tools/programme_check.py maps/<map> [--seconds 300] [--json]

Builds the trial's lights as a trial would (pedsignals.prepare / signalplan's net with the declarations of
coupledcarla/data/signal_programmes.json and maps/<map>/signal_programmes.json), runs SUMO without traffic and
samples every declared controller once a second: the phase SUMO runs (its name and state), what a pedestrian head
over the junction shows (signals.Signals.ped_aspect's rule: pedsignals.links_aspect) and the stage the crowd's
walkers act on (scramble.CrossingModel.signal_of with the site's declared timing). Prints the stage sequence with its
times and every second where heads and walkers disagree or a declared stage's length differs from SUMO's.
Exit status 1 on any mismatch.
"""
import argparse
import json
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))


def run(map_dir, seconds=300, log=print):
    import sumolib
    import traci
    from coupledcarla import pedsignals, scramble, signalprogrammes as SPG
    map_dir = Path(map_dir)
    net_file = map_dir / "map.net.xml"
    work = Path(tempfile.mkdtemp(prefix="progcheck_"))
    net, add = pedsignals.prepare(map_dir, net_file, work, log=lambda m: None, cfg={})
    run_net = Path(net or net_file)
    decl = {}
    import xml.etree.ElementTree as ET
    for _, el in ET.iterparse(str(run_net), events=("end",)):
        if el.tag == "tlLogic":
            ph = [(float(p.get("duration")), p.get("state"), p.get("name") or "") for p in el.findall("phase")]
            if SPG.ped_timing(ph):
                decl[el.get("id")] = ph
            el.clear()
        elif el.tag == "junction":
            break
    if not decl:
        return {"map": map_dir.name, "declared": {}, "problems": ["no light runs a declared pedestrian stage"]}
    sumo = Path(sumolib.checkBinary("sumo"))
    cmd = [str(sumo), "-n", str(run_net), "--begin", "0", "--end", str(seconds), "--no-step-log", "true",
           "--no-warnings", "true"] + (["-a", str(work / add)] if add else [])
    traci.start(cmd)
    logic_of = pedsignals.sumo_logic()
    res = {"map": map_dir.name, "declared": {}, "problems": []}
    timing0 = {k: float(scramble.DEFAULTS[k]) for k in ("lead_s", "walk_s", "flash_s", "clear_s", "cycle_s")}
    for tls, ph in decl.items():
        res["declared"][tls] = {"phases": [{"duration": d, "name": n, "state": s} for d, s, n in ph],
                                "timing": SPG.ped_timing(ph), "runs": [], "mismatch": []}
    model_sites = {t: type("S", (), {"timing": SPG.ped_timing(ph), "kind": "scramble"})() for t, ph in decl.items()}
    model = scramble.CrossingModel.__new__(scramble.CrossingModel)
    model.sites, model.timing, model.red_since = list(model_sites.values()), timing0, {}
    model.key = lambda k, lg: (k,)
    last = {}
    try:
        for step in range(int(seconds)):
            traci.simulationStep()
            t = traci.simulation.getTime()
            for si, (tls, ph) in enumerate(decl.items()):
                phases, i, left = logic_of(tls)
                ctl = [(tls, k) for k in range(len(phases[0][1]))]
                head, rem = pedsignals.links_aspect(ctl, logic_of, timing0)
                state = traci.trafficlight.getRedYellowGreenState(tls)
                name = phases[i][2]
                red = all(c in "rR" for c in state)

                def signal(site, lg, red=red, rem=rem, name=name):
                    return red, rem, name
                walker, _ = model.signal_of(si, None, signal, t)
                r = res["declared"][tls]
                if last.get(tls) != name:
                    r["runs"].append([t, name])
                    last[tls] = name
                if head != walker:
                    r["mismatch"].append([t, name, head, walker])
    finally:
        traci.close()
    for tls, r in res["declared"].items():
        runs = r["runs"]
        lengths = {}
        for (t0, n0), (t1, _n1) in zip(runs, runs[1:]):
            lengths.setdefault(n0, []).append(round(t1 - t0, 1))
        want = {}
        for p in r["phases"]:
            want[p["name"]] = want.get(p["name"], 0.0) + p["duration"]
        r["lengths"] = lengths
        for n, ls in lengths.items():
            for x in ls[1:]:      # the first run of each may be cut by the trial's start (the offset)
                if abs(x - want.get(n, x)) > 1.01 and n not in ("amber", "all-red"):
                    res["problems"].append(f"{tls}: {n} ran {x:g} s, declared {want[n]:g} s")
        if r["mismatch"]:
            res["problems"].append(f"{tls}: heads and walkers disagree in {len(r['mismatch'])} s "
                                   f"(first {r['mismatch'][0]})")
    return res


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("map_dir")
    ap.add_argument("--seconds", type=float, default=300.0)
    ap.add_argument("--json", action="store_true")
    a = ap.parse_args(argv)
    res = run(a.map_dir, a.seconds)
    if a.json:
        print(json.dumps(res, indent=1, ensure_ascii=False))
    else:
        for tls, r in res["declared"].items():
            print(f"{res['map']} {tls}: timing {r['timing']}")
            print("  stages as SUMO ran them: " + ", ".join(f"{n} @{t:g}" for t, n in r["runs"][:16]))
            print("  lengths: " + "; ".join(f"{n} {ls}" for n, ls in r["lengths"].items()))
            print(f"  heads vs walkers: {len(r['mismatch'])} s disagree")
        for p in res["problems"]:
            print("PROBLEM", p)
    return 1 if res["problems"] else 0


if __name__ == "__main__":
    sys.exit(main())
