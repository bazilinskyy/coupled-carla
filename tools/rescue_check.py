#!/usr/bin/env python3
"""Sails an experiment's ships without CARLA: the ship model on the map's own water (scenery.json), as run.py does,
the participants' ships by their bots. For checking a rescue mission (coupledcarla/shiprescue.py) before a trial.

    python tools/rescue_check.py experiments/hoek_van_holland_rescue.yaml --trial 0 [--out DIR] [--plot way.png]

Writes ships.csv, events.csv and analysis/rescues.csv to DIR and prints the rescue craft's and the grounding ships'
events, the least gap between hulls and how much time the simulation took. Needs the built map (geo.net.xml and
scenery.json in maps/<name>), sumolib and pytest (the stand-in for CARLA is that of tests/test_ships.py)."""
import argparse
import csv
import math
import sys
import tempfile
import time
from pathlib import Path
from types import SimpleNamespace as NS

ROOT = Path(__file__).resolve().parent.parent
sys.path[:0] = [str(ROOT), str(ROOT / "tests")]


class Log:
    def __init__(self, path):
        self.f = open(path, "w", newline="")
        self.w = csv.writer(self.f, delimiter=";")
        self.w.writerow(["timestamp", "frame", "event", "actor_id", "detail"])
        self.events = []

    def event(self, t, frame, name, aid="", detail=""):
        self.events.append((t, frame, name, aid, detail))
        self.w.writerow([f"{t:.3f}", frame, name, aid, detail])

    def drone_rows(self, t, frame, records):
        pass


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("experiment")
    ap.add_argument("--trial", type=int, default=0)
    ap.add_argument("--step", type=float, default=0.05)
    ap.add_argument("--out", default=None)
    ap.add_argument("--plot", default=None)
    a = ap.parse_args()
    import test_ships                                       # the stand-ins for CARLA
    sys.modules["carla"] = carla = test_ships.fake_carla()
    from coupledcarla import config, shippilot, shiprescue
    from coupledcarla import shipmodel as sm
    from coupledcarla.geo import Geo
    cfg = config.load(a.experiment)
    tc = config.trial_config(cfg, cfg["trials"][a.trial])
    tc["simulation"]["step"] = a.step
    mdir, out = config.map_dir(tc), Path(a.out or tempfile.mkdtemp(prefix="rescue_check_"))
    out.mkdir(parents=True, exist_ok=True)
    sw = shippilot.BridgeWorld(test_ships.FakeWorld(carla), None, Geo(mdir / "geo.net.xml"), tc, mdir, out)
    for p in sw.pilot_parts():
        part = NS(cfg={**p, "input": "bot"}, role=p["role"], kind="ship", station=False)
        part.actor = sw.add_pilot(part)
    sw.queue = lambda c: None
    sw.start()
    log, ways, least, t0 = Log(out / "events.csv"), {}, {}, time.time()
    n = int(float(cfg["trials"][a.trial]["duration_s"]) / a.step)
    for k in range(n):
        t = k * a.step
        sw.step(t, a.step)
        sw.log_frame(log, t, k)
        if k % 10 == 0:
            up = sw._under_way()
            for s in up:
                ways.setdefault(s.name, []).append((s.ship.y, s.ship.x))
            for i, s in enumerate(up):
                for o in up[i + 1:]:
                    if math.dist((s.ship.x, s.ship.y), (o.ship.x, o.ship.y)) < (s.hull.lpp + o.hull.lpp) / 2 + 60:
                        g = shippilot.gap(sw._ring_ne(s), sw._ring_ne(o))
                        if g < least.get((s.name, o.name), (1e9,))[0]:
                            least[s.name, o.name] = (g, t)
    wall = time.time() - t0
    sw.close()
    log.f.close()
    for t, _, name, _, detail in log.events:
        if name.startswith(("rescue", "ship_makes", "ship_way", "ship_aground", "ship_contact", "ship_gives",
                            "ship_no")):
            print(f"{t:7.1f} s  {name:18s} {detail}")
    for (p, q), (g, t) in sorted(least.items()):
        print(f"least gap {p} - {q}: {g:.1f} m at {t:.0f} s")
    for s in sw.ships:
        print(f"{s.name}: at the end {s.ship.speed_over_ground / sm.KNOT:.1f} kn, sailed {s.sailed_m:.0f} m")
    (out / "analysis").mkdir(exist_ok=True)
    for line in shiprescue.analyse(out, log.events, out / "analysis", a.trial):
        print(line)
    print(f"{n} steps of {a.step:g} s in {wall:.0f} s ({1000 * wall / n:.2f} ms a step); written: {out}")
    if a.plot:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(9, 8))
        for ring in sw.shore.rings:
            ax.plot([p[0] for p in ring] + [ring[0][0]], [-p[1] for p in ring] + [-ring[0][1]], color="0.6", lw=0.6)
        for name, w in ways.items():
            ax.plot(*zip(*w), label=name)
            ax.plot(*w[-1], "o", ms=4, color=ax.lines[-1].get_color())
        xy = [p for w in ways.values() for p in w]
        ax.set_xlim(min(p[0] for p in xy) - 100, max(p[0] for p in xy) + 100)
        ax.set_ylim(min(p[1] for p in xy) - 100, max(p[1] for p in xy) + 100)
        ax.set_aspect("equal")
        ax.set_xlabel("east (m)")
        ax.set_ylabel("north (m)")
        ax.legend()
        fig.savefig(a.plot, dpi=110)


if __name__ == "__main__":
    main()
