"""Smoke-test every port of experiments/ports.yaml: a short headless autopilot trial on each port map, then one with
its ships (experiments/ports/<slug>_ships.yaml), results written by this tool as a Markdown table and a JSON file.

    python tools/test_ports.py [--duration 40] [--only valletta_port] [--no-launch --server-port 2960]
        [--ensure-server "~/alam/ports/server.sh start"] [--out docs/port_tests.md]

Each trial runs `python -m coupledcarla.run <experiment> --trial 0 --input autopilot --headless --duration D` (as
tools/test_cities.py). A driver trial passes when the run ends normally after D simulated seconds; a ships trial when
it also sails every ship of its fleet (summary.json "ships"). A ships trial lasts D, or longer when a ship of the fleet
sets off late: until SAIL_S after the last one sets off. --reuse-drivers takes the driver trials (and their table
values) from an earlier JSON of this tool instead of running them again, and says so in the table's heading. --merge
joins the result files of several runs (one per place, for example) into one table without running anything. The tile's water and bed sources and the fairway come
from experiments/ports/ports.json (coupledcarla/ports.py), the map's counts from maps/<slug>/meta.json. Every row is
also logged to stderr as it is measured; the JSON (same name, .json) holds every value of the table.
"""
import argparse
import json
import os
import signal
import socket
import subprocess
import sys
import time
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from coupledcarla.cities import flag  # noqa: E402

SAIL_S = 20.0       # a ships trial lasts at least this long after its last ship sets off


def ships_duration(fleet, duration):
    """How long a ships trial runs: D, or SAIL_S after the last ship of the fleet sets off if that is later."""
    return max([duration] + [float(f.get("start_s", 0)) + SAIL_S for f in fleet])

def run_one(exp, log_path, duration, extra):
    with open(log_path, "w") as log_file:   # a file, not a pipe: an orphaned server cannot block us
        proc = subprocess.Popen([sys.executable, "-m", "coupledcarla.run", str(exp), "--trial", "0", "--input",
                                 "autopilot", "--headless", "--duration", str(duration)] + extra, cwd=ROOT,
                                stdout=log_file, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            proc.wait(timeout=duration * 5 + 900)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)
            proc.wait()
            log_file.write("\nTIMEOUT\n")
    return proc.returncode


def last_trial(name):
    trials = sorted((ROOT / "logs" / name).glob("*_trial0"))
    return trials[-1] if trials else None


def read_json(path):
    try:
        return json.loads(Path(path).read_text())
    except (OSError, ValueError):
        return {}


def trial_result(name, rc, duration, started, fleet=None):
    """(ok, summary, events text) of the experiment's newest trial started after `started` (time.time())."""
    t = last_trial(name)
    if t is None or t.stat().st_mtime < started - 5:
        return False, {}, ""
    summary = read_json(t / "summary.json")
    events = (t / "events.csv").read_text(errors="replace") if (t / "events.csv").exists() else ""
    ok = rc == 0 and float(summary.get("sim_s", 0)) >= duration - 0.5
    if fleet is not None:
        sh = summary.get("ships") or {}
        sailed = sh.get("sailed_m") or {}
        still = {f.get("id") for f in fleet if f.get("lies")}      # at a quay or at anchor (berths.py)
        ok = ok and sh.get("ships") == len(fleet) and len(sailed) == len(fleet) and \
            all((v == 0) if k in still else (v > 0) for k, v in sailed.items())
    return ok, summary, events


def bed_shares(water):
    """The navigable water's shares by bed source, as "EMODnet 91 %, GEBCO 1 %, ..." (largest first)."""
    km2 = (water or {}).get("navigable_by_bed_source_km2") or {}
    tot = sum(km2.values())
    short = {"bed EMODnet DTM (LAT)": "EMODnet", "bed GEBCO 2020": "GEBCO",
             "bed estimated (from the measured beds round it)": "estimated", "bed assumed (no measured bed reaches)": "assumed"}
    parts = [(short.get(k, k), v / tot) for k, v in km2.items() if tot > 0 and v > 0]
    return ", ".join(f"{k} {100 * v:.0f} %" for k, v in sorted(parts, key=lambda kv: -kv[1])) or "–"


def server_version(port):
    try:
        import carla
        c = carla.Client("127.0.0.1", port)
        c.set_timeout(10.0)
        return c.get_server_version()
    except Exception:  # noqa: BLE001 - no carla module or no server: unknown
        return None


def table_row(rec):
    """A record's row of the Markdown table (COLUMNS), from the values that the JSON holds."""
    st, m, d, sh = rec.get("tile") or {}, rec["map"], rec["driver"], rec.get("ships")
    ships_cell, ships_ok = "–", "–"
    sexp = ROOT / "experiments" / "ports" / f"{rec['slug']}_ships.yaml"
    if sh:
        fleet = (yaml.safe_load(sexp.read_text()).get("ships") or {}).get("fleet") or []
        sailed = sh.get("sailed_m") or {}
        ships_cell = ", ".join(f"{f['hull']} {sailed.get(f.get('id'), 0):.0f}" for f in fleet if not f.get("lies")) or "–"
        ships_ok = "ok" if sh["ok"] else "FAILED"
    elif not sexp.exists():
        ships_cell = "no fairway"
    fw, water = st.get("fairway") or {}, st.get("water") or {}

    def val(key):
        return "–" if d.get(key) is None else d[key]
    return [(f"{flag(rec['country'])} {rec['name']}".strip()).replace(" ", "&nbsp;"), rec["continent"], rec["size"],
            rec["drive"], rec["role"], f"{water.get('water_km2', '–')} ({water.get('navigable_km2', '–')})",
            bed_shares(water), f"{fw['length_m']:.0f} ({fw['source'].replace('_', ' ')})" if fw else "–",
            m["lane_links"] or "–", m["buildings"] or "–", m["scenery_meshes"], m["harbour_structures"],
            val("sumo_vehicles_spawned"), val("rtf"), val("collisions"), "ok" if d["ok"] else "FAILED", ships_cell,
            ships_ok]


def merge_records(files, order):
    """(records in the order of the slugs `order`, info) of result files of this tool; a later file's place replaces an
    earlier one's. info: the values the files must share (host, server version, durations) and their first/last date."""
    by, infos = {}, []
    for f in files:
        d = json.loads(Path(f).read_text())
        infos.append(d)
        by.update({r["slug"]: r for r in d["ports"]})
    info = {}
    for k in ("host", "server_version", "duration_s"):
        vals = {i.get(k) for i in infos}
        if len(vals) != 1:
            raise SystemExit(f"--merge: the files differ in {k}: {sorted(map(str, vals))}")
        info[k] = vals.pop()
    dates = sorted(i["date"] for i in infos)
    info["date"] = dates[0] if dates[0] == dates[-1] else f"{dates[0]} to {dates[-1]}"
    reused = {json.dumps(i["drivers_reused_from"], sort_keys=True) for i in infos if i.get("drivers_reused_from")}
    if len(reused) > 1:
        raise SystemExit(f"--merge: the files take their driver trials from different runs: {sorted(reused)}")
    info["drivers_reused_from"] = json.loads(reused.pop()) if reused else None
    return [by[s] for s in order if s in by], info


COLUMNS = ["Port", "Continent", "Size", "Traffic", "Role", "Water in tile (km²)", "Bed of the navigable water",
           "Fairway (m)", "Lane links", "Buildings", "Scenery meshes", "Harbour structures", "SUMO vehicles shown",
           "Real-time factor", "Collisions", "Driver trial", "Ships (sailed m)", "Ships trial"]


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--duration", type=float, default=40)
    ap.add_argument("--only", action="append")
    ap.add_argument("--no-ships", action="store_true", help="the driver trials only")
    ap.add_argument("--no-launch", action="store_true", help="use a running CARLA server")
    ap.add_argument("--server-port", type=int)
    ap.add_argument("--ensure-server", help="shell command run before every trial (starts the server if it is down)")
    ap.add_argument("--out", default=str(ROOT / "docs" / "port_tests.md"))
    ap.add_argument("--reuse-drivers", metavar="JSON", help="take the driver trials from this earlier result file")
    ap.add_argument("--merge", nargs="+", metavar="JSON", help="no trials: write --out from these result files of this "
                    "tool (runs with --only); a later file's place replaces an earlier one's")
    ap.add_argument("--host", help="name of the machine to write in the results (default: its host name)")
    args = ap.parse_args()
    reused = {r["slug"]: r for r in read_json(Path(args.reuse_drivers)).get("ports", [])} if args.reuse_drivers else {}
    reused_from = None
    if args.reuse_drivers:
        d = read_json(Path(args.reuse_drivers))
        reused_from = {"date": d.get("date"), "host": d.get("host"), "file": args.reuse_drivers}
    extra = (["--no-launch"] if args.no_launch else []) + \
        (["--server-port", str(args.server_port)] if args.server_port else [])
    cat = yaml.safe_load((ROOT / "experiments" / "ports.yaml").read_text())
    status = read_json(ROOT / "experiments" / "ports" / "ports.json")
    (ROOT / "logs").mkdir(exist_ok=True)
    rows, records = [], []
    if args.merge:
        records, info = merge_records(args.merge, [p["slug"] for p in cat["ports"]])
        rows = [table_row(r) for r in records]
        args.duration = info["duration_s"]
        reused_from = info["drivers_reused_from"]
    for p in [] if args.merge else cat["ports"]:
        slug = p["slug"]
        if args.only and slug not in args.only:
            continue
        st = status.get(slug, {})
        rec = {"slug": slug, "name": p["name"], "country": p["country"], "continent": p["continent"],
               "size": p["size"], "drive": p["drive"], "role": p["role"], "tile": st}
        t0 = time.time()
        exp = ROOT / "experiments" / "ports" / f"{slug}.yaml"
        old = (reused.get(slug) or {}).get("driver")
        for attempt in range(0 if old else 2):  # a server that died between trials: start it and try once more
            if args.ensure_server:
                subprocess.call(args.ensure_server, shell=True)
            started = time.time()
            rc = run_one(exp, ROOT / "logs" / f"test_port_{slug}.log", args.duration, extra)
            ok, summary, events = trial_result(slug, rc, args.duration, started)
            if ok or "waiting for the simulator" not in (ROOT / "logs" / f"test_port_{slug}.log").read_text(errors="replace"):
                break
        meta = read_json(ROOT / "maps" / slug / "meta.json")
        scen = meta.get("scenery") or {}
        if old:
            rec["driver"] = dict(old, reused_from=args.reuse_drivers)
        else:
            rec["driver"] = {"ok": ok, "rc": rc, "sim_s": summary.get("sim_s"), "rtf": summary.get("rtf"),
                             "sumo_vehicles_spawned": summary.get("sumo_vehicles_spawned"),
                             "collisions": summary.get("collisions"), "left_road": events.count(";left_road;"),
                             "stuck": events.count(";stuck;"), "seconds": round(time.time() - t0)}
        rec["map"] = {"lane_links": (meta.get("xodr") or {}).get("lane_links"), "buildings": meta.get("buildings"),
                      "elevation": meta.get("elevation"),
                      "scenery_meshes": sum(v for k, v in scen.items() if k in (
                          "building", "landmark", "tree", "bush", "lamp", "furniture", "sign", "ground", "water")),
                      "harbour_structures": sum(v for k, v in scen.items() if k.startswith("port_")
                                                and isinstance(v, (int, float)))}
        sexp = ROOT / "experiments" / "ports" / f"{slug}_ships.yaml"
        if not args.no_ships and sexp.exists():
            fleet = (yaml.safe_load(sexp.read_text()).get("ships") or {}).get("fleet") or []
            sdur = ships_duration(fleet, args.duration)
            t1 = time.time()
            for attempt in range(2):
                if args.ensure_server:
                    subprocess.call(args.ensure_server, shell=True)
                started = time.time()
                src = run_one(sexp, ROOT / "logs" / f"test_port_{slug}_ships.log", sdur, extra)
                sok, ssum, _ = trial_result(f"{slug}_ships", src, sdur, started, fleet)
                if sok or "waiting for the simulator" not in \
                        (ROOT / "logs" / f"test_port_{slug}_ships.log").read_text(errors="replace"):
                    break
            sh = ssum.get("ships") or {}
            rec["ships"] = {"ok": sok, "rc": src, "fleet": [f["hull"] for f in fleet], "spawned": sh.get("ships"),
                            "looks": sh.get("looks"), "sailed_m": sh.get("sailed_m"), "sim_s": ssum.get("sim_s"),
                            "duration_s": sdur,
                            "seconds": round(time.time() - t1)}
        rows.append(table_row(rec))
        records.append(rec)
        print(f"{slug}: driver {rows[-1][15]}, ships {rows[-1][17]} in {time.time() - t0:.0f} s | "
              f"{json.dumps(rec, ensure_ascii=False)}", file=sys.stderr, flush=True)
    date, host, version = (info["date"], args.host or info["host"], info["server_version"]) if args.merge else \
        (time.strftime("%Y-%m-%d"), args.host or socket.gethostname(), server_version(args.server_port or 2000))
    sdurs = sorted({r["ships"]["duration_s"] for r in records if "ships" in r})
    lines = [f"Smoke test, {date}: a {args.duration:.0f} s headless autopilot trial per port map "
             f"and one with its ships" + (f" ({'/'.join(f'{d:.0f}' for d in sdurs)} s, until {SAIL_S:.0f} s after the "
                                          "last ship sets off)" if sdurs else "") + f", on {host}" +
             (f", CARLA server {version}" if version else "") +
             ", written by tools/test_ports.py. The maps and tiles come from experiments/ports.yaml "
             "(coupledcarla/ports.py, coupledcarla/worldport.py). Water: the tile's water and, in brackets, its "
             "navigable part (sea, rivers, harbours), km² of the 8 km tile; the bed's sources over the navigable "
             "water; the fairway's length in the map and where it comes from." +
             (f" The driver trials were not run again: they are taken from the run of {reused_from['date']} on "
              f"{reused_from['host']} ({Path(reused_from['file']).name})." if reused_from else ""), "",
             "| " + " | ".join(COLUMNS) + " |", "|" + "---|" * len(COLUMNS)]
    lines += ["| " + " | ".join(str(x) for x in r) + " |" for r in rows]
    passed = sum(1 for r in records if r["driver"]["ok"])
    sp = [r for r in records if "ships" in r]
    lines += ["", f"Driver trials passed: {passed} of {len(records)}; ships trials passed: "
                  f"{sum(1 for r in sp if r['ships']['ok'])} of {len(sp)}."]
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text("\n".join(lines) + "\n")
    out.with_suffix(".json").write_text(json.dumps({"date": date, "host": host,
                                                    "server_version": version, "duration_s": args.duration,
                                                    "ships_sail_s": SAIL_S, "drivers_reused_from": reused_from,
                                                    "ports": records}, indent=1, ensure_ascii=False))
    print("\n".join(lines))
    print(f"wrote {out} and {out.with_suffix('.json')}", file=sys.stderr)


if __name__ == "__main__":
    main()
