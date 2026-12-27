"""One crossing encounter in the streets of many places: the same pedestrian, the same automated vehicle (AV) and the
same eHMI, only the place differs. SUMO only, no CARLA.

    python tools/place_crossings.py run experiments/eindhoven_centre.yaml experiments/cities/*.yaml --out DIR \\
        [--seeds 3] [--duration 1200] [--jobs 12]
    python tools/place_crossings.py report DIR
    python tools/place_crossings.py streets DIR [--other DIR ...]

Per place the sites are chosen by rule: mid-block points (25 m or more from the street's ends) on streets that carry
at least --min-flow motor vehicles an hour in a run without pedestrians, one per street, the --sites nearest to the
map's centre. The traffic is the place's own at the same local hour (cars_per_hour auto: open counts, the road
network and CROWD's density; not the catalogue's volume per size class).

At each site a pedestrian arrives at random times and wants to cross. If the gap is long enough (crowdpeds.gap_ok:
HCM critical gap) they go at once. Else the nearest car that reaches its comfortable braking distance (DECEL) is the AV;
every other driver has priority and keeps it. Conditions (the same traffic, sites and random stream per site; encounters
follow each other, so later arrivals shift with the waits before them):

  none      the AV does not yield; the pedestrian waits for a gap
  yield     the AV yields without an eHMI; the pedestrian goes when it has (almost) stopped and no other car is close
  ehmi      the AV yields and its eHMI says so from the moment it brakes; the pedestrian goes after a reaction time,
            when no other car is close

and, with --conditions, eHMIs that invite the pedestrian to cross only when the other lanes allow it, by the rule that
the AV in CARLA has too (coupledcarla/ehmilink.py). Until then they say only that the AV yields; the pedestrian goes
when no other car is close and the invitation has been up for the reaction time, or the AV has (almost) stopped:

  sense     the AV's own sensors see no other vehicle arriving
  connect   ... and connected vehicles tell it where they are; connect25: a quarter of the vehicles is connected
  coop      ... and connected vehicles that can stop comfortably yield as well (coop, coop50, coop25, coop10)

ASSUMED, not found: how the pedestrian uses the eHMI (reaction time after the cue: normal, REACTION_S, the order of
the published crossing-initiation times) and the implicit cue (AV_STOPPED_MPS). So "the eHMI saves time" is built in.
What the experiment measures is how much of it survives in each place's streets and traffic, and, for the ehmi
condition, what would have happened had the pedestrian gone on the eHMI alone, without checking the other traffic:
  trust_conflict    another motor vehicle would have reached their crossing line while they were on the road
  trust_collision   ... and within COLLISION_M of where they were then (at constant speeds: before anyone reacts)
  other_oncoming    whether that vehicle (the first to arrive) came from the other direction than the AV
  message           whether the AV invited the pedestrian to cross, and message_s how long after it began to brake
  trust_wait_s      how long a pedestrian who trusts the message has waited when they step off
  trust_delay_s     ... and how long the AV has been held up when they are across
  withdrawn, asked  invitations taken back before the pedestrian had gone; other vehicles asked to yield
  cue_to_go_s       how long after the cue the other traffic let the pedestrian go

encounters.csv has one row per pedestrian; report writes places.csv, summary.json and prints both. Confidence
intervals resample the sites (with all their seeds), as encounters at one site are not independent. SUMO's traffic
jams up in some maps over a long run (teleports): report --until 300 keeps the first minutes only.

streets asks what the conflicts depend on: lanes, traffic or the place, and whether the answer changes with the
walking speed, without the most jammed places, in the first minutes, and in other runs (--other). It writes
streets.csv (one row per site), streets.json and the figures streets_lanes and streets_places (.png and .pdf).

strategies compares the eHMIs above: how often the invitation is contradicted, how often it comes at all and what it
costs in time. It writes strategies.csv, strategies.json and the figure strategies (.png and .pdf).
"""
import argparse
import csv
import json
import math
import os
import random
import statistics
import subprocess
import sys
import time
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from coupledcarla import ehmilink  # noqa: E402

CONDITIONS = ("none", "yield", "ehmi")
STRATEGIES = {"sense": ("sense", 0.0), "connect": ("connect", 1.0), "connect50": ("connect", 0.5),
              "connect25": ("connect", 0.25), "connect10": ("connect", 0.1), "coop": ("cooperate", 1.0),
              "coop50": ("cooperate", 0.5), "coop25": ("cooperate", 0.25), "coop10": ("cooperate", 0.1)}
WALK_MPS = 1.34             # CROWD's world median crossing speed (data/crowd_pedestrians.json): the same everywhere
REACTION_S = (1.5, 0.3)     # mean, sd; clipped to 0.8-2.5 s (as the crossing cue of the pedestrian bots, README)
AV_STOPPED_MPS = 0.5        # without an eHMI the pedestrian goes when the AV is slower than this
DECEL = 2.0                 # m/s2: the AV starts to brake (and shows its eHMI) where this stops it ...
DECEL_BAND = (1.6, 2.4)     # ... within this band, as it is looked at every 0.2 s
STOP_SHORT_M = 4.0          # the AV stops this far before the crossing line
COLLISION_M = 1.5           # half a car and half a person
HOLD_S = 20.0               # the AV drives on when the pedestrian has not gone by then
MAX_WAIT_S = 120.0          # then the encounter ends (censored)
MEAN_ARRIVAL_S = 25.0       # mean time from one encounter's end to the next pedestrian at the site
STEP = 0.1
FIELDS = ("place", "seed", "condition", "site", "width_m", "lanes", "flow_vph", "t", "wait_s", "censored", "at_once",
          "av_yields", "av_gave_up", "av_dist_m", "av_speed_kmh", "av_delay_s", "others_at_cue", "other_tta_s",
          "trust_conflict", "trust_collision", "other_oncoming", "cue_to_go_s", "message", "message_s", "trust_wait_s",
          "trust_delay_s", "withdrawn", "asked")


def setup(exp, work, duration, seed, when, local=True):
    """The place's traffic in work/: (path of the .sumocfg, sumolib net, config, map folder, warm-up s)."""
    import sumolib
    from coupledcarla import config, traffic
    cfg = config.load(exp)
    cfg = config.trial_config(cfg, cfg["trials"][0])
    cfg["traffic"].update(cars_per_hour="auto", bikes_per_hour="auto", seed=seed)
    cfg["simulation"]["time"] = when
    if not local:
        cfg["traffic"]["local"] = {"enabled": False}
    mdir = config.map_dir(cfg)
    work.mkdir(parents=True, exist_ok=True)
    log = open(work / "prepare.log", "w")
    path = Path(traffic.prepare(cfg, mdir, work, duration, log=lambda m: print(m, file=log, flush=True)))
    path = path if path.is_absolute() else work / path.name
    import xml.etree.ElementTree as ET
    net_file = ET.parse(path).getroot().find("input/net-file").get("value")
    net = sumolib.net.readNet(str((path.parent / net_file).resolve()), withInternal=False)
    return path, net, cfg, mdir


def start(sumocfg, seed):
    import libsumo
    os.chdir(sumocfg.parent)
    # the trial's own files, without its recordings
    null = {o: "NUL" if os.name == "nt" else "/dev/null" for o in
            ("--fcd-output", "--tripinfo-output", "--stop-output", "--collision-output")}
    libsumo.start(["sumo", "-c", sumocfg.name, "--step-length", str(STEP), "--lateral-resolution", "0.25",
                   "--no-step-log", "--no-warnings", "--device.fcd.period", "1000000", "--seed", str(seed),
                   *[x for kv in null.items() for x in kv]])
    return libsumo


def candidates(cfg, mdir, net, max_m=600.0):
    """Mid-block points on the place's streets: [{id, a, b, width, lanes: {lane id: position}, off}] in the run's
    net, nearest to the map's centre first."""
    import sumolib
    from coupledcarla import crowdpeds
    geo = sumolib.net.readNet(str(mdir / "geo.net.xml"), withInternal=False, withPedestrianConnections=False)
    s, w, n, e = cfg["map"]["bbox"]
    cx, cy = net.convertLonLat2XY((w + e) / 2, (s + n) / 2)
    out = []
    for seg in crowdpeds.kerb_segments(geo, walls=crowdpeds.walls_of(mdir)):
        i = seg.n // 2
        if seg.length < 60.0 or not all(seg.walkable):
            continue
        a, b = (net.convertLonLat2XY(*geo.convertXY2LonLat(*seg.sides[k][i])) for k in (0, 1))
        mid = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)
        off = math.hypot(mid[0] - cx, mid[1] - cy)
        width = math.hypot(a[0] - b[0], a[1] - b[1])
        if off > max_m or not 4.0 <= width <= 40.0:
            continue
        # the run's lanes under the crossing, by position (a built map's net has other edge ids than geo.net.xml)
        lanes, ux, uy = {}, (b[0] - a[0]) / width, (b[1] - a[1]) / width
        for lane, d in net.getNeighboringLanes(*mid, width / 2 + 1.0):
            if not lane.allows("passenger"):
                continue
            pos = lane.getClosestLanePosAndDist(mid)[0]
            (x0, y0), (x1, y1) = (sumolib.geomhelper.positionAtShapeOffset(lane.getShape(), max(0.0, pos + k))[:2]
                                  for k in (-1.0, 1.0))
            n = math.hypot(x1 - x0, y1 - y0) or 1.0
            if abs((x1 - x0) * ux + (y1 - y0) * uy) / n < 0.35 and min(pos, lane.getLength() - pos) >= 25.0:
                lanes[lane.getID()] = pos
        if lanes:
            out.append({"id": seg.id, "name": seg.name or seg.id.split("#")[0], "a": a, "b": b,
                        "width": round(width, 1), "lanes": lanes, "off": round(off, 1)})
    return sorted(out, key=lambda c: c["off"])


def pick_sites(exp, out, duration, when, n_sites, min_flow):
    """The place's sites from a run without pedestrians: flows counted at each candidate's lanes."""
    name = Path(exp).stem
    path = out / "sites" / f"{name}.json"
    if path.exists():
        return json.loads(path.read_text())
    work = out / "work" / f"{name}_sites"
    sumocfg, net, cfg, mdir = setup(exp, work, duration, 100, when)
    cand = candidates(cfg, mdir, net)
    sumo = start(sumocfg, 100)
    before, passed = {}, {c["id"]: set() for c in cand}
    for k in range(int(duration / STEP)):
        sumo.simulationStep()
        if k % 5 == 0:
            for c in cand:
                for lane, pos in c["lanes"].items():
                    for v in sumo.lane.getLastStepVehicleIDs(lane):
                        key, p = (c["id"], v), sumo.vehicle.getLanePosition(v)
                        if before.get(key, pos + 1.0) <= pos < p and motor(sumo, v):
                            passed[c["id"]].add(v)
                        before[key] = p
    sumo.close()
    sites, names = [], set()
    for c in cand:
        c["flow"] = round(3600 * len(passed[c["id"]]) / duration)
        if c["flow"] >= min_flow and c["name"] not in names and len(sites) < n_sites:
            names.add(c["name"])
            sites.append(c)
    res = {"place": name, "candidates": len(cand), "with_flow": sum(c["flow"] >= min_flow for c in cand),
           "sites": sites}
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(res, indent=1))
    return res


def motor(sumo, v):
    return sumo.vehicle.getVehicleClass(v) != "bicycle"


def arrival(a, b, vehicle):
    """(seconds until the vehicle's front reaches the crossing line a-b at its speed, m from a where it does), None
    when it does not."""
    from coupledcarla import crowdpeds
    tta = crowdpeds._next_arrival(a, b, [vehicle])
    if tta is None:
        return None
    x, y, vx, vy = vehicle
    w = math.hypot(b[0] - a[0], b[1] - a[1])
    return tta, ((x + vx * tta - a[0]) * (b[0] - a[0]) + (y + vy * tta - a[1]) * (b[1] - a[1])) / w


class Site:
    """One site during a run: its pedestrian, one after the other, and the AV that yields to them."""

    def __init__(self, sumo, c, condition, rng, t0):
        self.s, self.c, self.cond, self.rng = sumo, c, condition, rng
        self.rows, self.ped, self.av = [], None, None
        self.next = t0 + rng.expovariate(1 / MEAN_ARRIVAL_S)
        self.clear_until = 0.0
        self.edges = {ln.rsplit("_", 1)[0] for ln in c["lanes"]}
        self.link, self.go_t = None, None        # the AV's Link (STRATEGIES) and since when it invites
        self.held = {}                           # vehicles that yield as well: id -> their deceleration

    def dist(self, v):
        """m along the lane from the vehicle's front to the crossing line; None when it is not on the site's street."""
        lane = self.s.vehicle.getLaneID(v)
        pos = self.c["lanes"].get(lane)
        return None if pos is None else pos - self.s.vehicle.getLanePosition(v)

    def find_av(self, cars):
        """The nearest car on the street that is at its comfortable braking distance before the line."""
        best = None
        for lane, pos in self.c["lanes"].items():
            for v in self.s.lane.getLastStepVehicleIDs(lane):
                d = pos - self.s.vehicle.getLanePosition(v)
                if d <= STOP_SHORT_M or v not in cars:
                    continue
                speed = self.s.vehicle.getSpeed(v)
                if speed > 2.0 and DECEL_BAND[0] <= speed * speed / (2 * (d - STOP_SHORT_M)) <= DECEL_BAND[1] and \
                        self.s.vehicle.getVehicleClass(v) == "passenger" and (best is None or d < best[1]):
                    best = (v, d, speed, lane)
        return best

    def hold(self, wanted):
        """The vehicles that agreed to yield (Link.asked) brake to a stop before the line; the others drive on."""
        here = set(self.s.vehicle.getIDList())
        for v in [v for v in self.held if v not in wanted]:
            del self.held[v]
            if v in here:
                self.s.vehicle.setSpeed(v, -1)
        for v, (decel, ahead) in wanted.items():
            self.held[v] = decel
            self.s.vehicle.setSpeed(v, ehmilink.braking_speed(decel, ahead))

    def look(self, t, cars):
        """The message of the AV with a strategy now, and the other vehicles that are to yield too."""
        a, b = self.c["a"], self.c["b"]
        mx, my = (a[0] + b[0]) / 2, (a[1] + b[1]) / 2
        near = {v: ehmilink.Car(v, c[0], c[1], c[2], c[3], *c[6]) for v, c in cars.items()
                if abs(c[0] - mx) < 300.0 and abs(c[1] - my) < 300.0}
        me = near.pop(self.av["id"], None)
        if me is None:
            return False
        state = self.link.step(t, a, b, me, list(near.values()))
        self.hold({v: (d, ehmilink.to_line(a, b, near[v])[0]) for v, d in self.link.asked.items()})
        if state != "go":
            self.go_t = None
        elif self.go_t is None:
            self.go_t = t
        return state == "go"

    def release(self):
        self.hold({})
        self.link = self.go_t = None
        if self.av:
            if self.av["id"] in self.s.vehicle.getIDList():
                self.s.vehicle.setSpeed(self.av["id"], -1)
            self.av = None

    def others(self, cars):
        """The motor vehicles near the site but the AV and those behind it in its lane."""
        (ax, ay), (bx, by) = self.c["a"], self.c["b"]
        mx, my = (ax + bx) / 2, (ay + by) / 2
        near = [(v, c) for v, c in cars.items() if abs(c[0] - mx) < 150.0 and abs(c[1] - my) < 150.0]
        if not self.av:
            return [c for _v, c in near]
        stop = {self.av["lane"]: self.av["d"]}
        for v in self.held:                      # those that yield as well, and whoever is behind them
            d = self.dist(v) if v in cars else None
            if d is not None and d >= 0:
                stop[cars[v][4]] = min(d, stop.get(cars[v][4], math.inf))
        return [c for v, c in near if v != self.av["id"] and v not in self.held and
                not (c[4] in stop and (self.dist(v) or -1.0) > stop[c[4]])]

    def step(self, t, cars):
        from coupledcarla import crowdpeds
        c = self.c
        if self.av and self.av["id"] not in cars:
            self.av = None
            self.release()
        if self.av:
            self.drive_av(t)
        if self.av and self.cond in STRATEGIES:
            self.look(t, cars)
        if self.ped is None:
            if t < self.clear_until:
                return
            self.release()
            if t < self.next:
                return
            self.ped = {"t": t, "gave_up": 0, "row": {}, "react": min(2.5, max(0.8, self.rng.gauss(*REACTION_S))),
                        "side": self.rng.random() < 0.5, "no_av_before": 0.0}
        p = self.ped
        a, b = (c["a"], c["b"]) if p["side"] else (c["b"], c["a"])
        wait = t - p["t"]
        t_c = crowdpeds.critical_gap(c["width"], WALK_MPS, wait)
        others = self.others(cars)
        fronts = [o[:4] for o in others]
        # a vehicle has passed when its rear has: the rears count as well
        free = crowdpeds.gap_ok(a, b, fronts + [(*o[5], o[2], o[3]) for o in others], t_c)
        cross_s = c["width"] / WALK_MPS
        if self.cond != "none" and self.av is None and not free and t >= p["no_av_before"]:
            f = self.find_av(cars)
            if f:
                v, d, speed, lane = f
                self.av = {"id": v, "d": d, "lane": lane, "t": t, "speed": speed,
                           "b": speed * speed / (2 * (d - STOP_SHORT_M)), "judged": False}
                if self.cond in STRATEGIES:
                    self.link, self.go_t = ehmilink.Link(*STRATEGIES[self.cond]), None
                p["row"].update(av_yields=1, av_dist_m=round(d, 1), av_speed_kmh=round(3.6 * speed, 1))
                self.drive_av(t)
                return
        go = free
        if self.av:
            av = self.av
            if self.cond != "yield":
                since = av["t"] if self.cond == "ehmi" else self.go_t
                cue = since is not None and t - since >= p["react"]
                if cue and not av["judged"]:       # had they gone on the eHMI alone
                    av["judged"] = True
                    hits = [(*h, o) for h, o in ((arrival(a, b, o), o) for o in fronts) if h]
                    p["cue_t"] = t
                    if hits and min(hits)[0] < cross_s:
                        o, me = min(hits)[2], cars[av["id"]]
                        p["row"]["other_oncoming"] = int(o[2] * me[2] + o[3] * me[3] < 0)
                    p["row"].update(message=1, message_s=round(since - av["t"], 1), trust_wait_s=round(wait, 1),
                                    trust_delay_s=round(t - av["t"] + cross_s, 1))
                    p["row"].update(others_at_cue=len(hits), other_tta_s=min((h[0] for h in hits), default=None),
                                    trust_conflict=int(any(tta < cross_s for tta, _, _ in hits)),
                                    trust_collision=int(any(tta < cross_s and abs(WALK_MPS * tta - at) < COLLISION_M
                                                            for tta, at, _ in hits)))
            if self.cond != "ehmi":
                cue = (self.cond != "yield" and cue) or self.s.vehicle.getSpeed(av["id"]) < AV_STOPPED_MPS
            go = free and cue
            if self.link:
                p["row"].update(message=p["row"].get("message", 0), withdrawn=self.link.withdrawn,
                                asked=max(len(self.held), p["row"].get("asked", 0)))
            if not go and t - av["t"] > HOLD_S:
                self.release()
                p["gave_up"] += 1
                p["no_av_before"] = t + 5.0
        if go or wait > MAX_WAIT_S:
            self.end(t, wait, not go, cross_s)

    def drive_av(self, t):
        av = self.av
        d = self.dist(av["id"])
        if d is None or d < 0:         # changed to another street or past the line
            self.release()
            return
        av["d"], av["lane"] = d, self.s.vehicle.getLaneID(av["id"])
        self.s.vehicle.setSpeed(av["id"], math.sqrt(max(0.0, 2 * av["b"] * (d - STOP_SHORT_M))))

    def end(self, t, wait, censored, cross_s):
        p, c = self.ped, self.c
        r = {"site": c["id"], "width_m": c["width"], "lanes": len(c["lanes"]), "flow_vph": c["flow"], "t": round(t, 1),
             "wait_s": round(wait, 1), "censored": int(censored), "at_once": int(wait == 0 and not censored),
             "cue_to_go_s": round(t - p["cue_t"], 1) if "cue_t" in p and not censored else None,
             "av_yields": 0, "av_gave_up": p["gave_up"], **p["row"]}
        if self.av:
            r["av_delay_s"] = round(t - self.av["t"] + cross_s, 1)
        if censored:
            self.release()
        self.rows.append(r)
        self.ped = None
        self.clear_until = t if censored else t + cross_s
        self.next = self.clear_until + self.rng.expovariate(1 / MEAN_ARRIVAL_S)


def run_one(exp, out, conditions, seed, duration, when):
    """The place's traffic for a seed, run once per condition: only the pedestrians and the AV differ."""
    name = Path(exp).stem
    done = out / "runs" / f"{name}_{seed}.json"
    if done.exists():
        return "kept"
    t0 = time.time()
    sites = json.loads((out / "sites" / f"{name}.json").read_text())["sites"]
    rows, teleports = [], {}
    if sites:
        sumocfg, _net, _cfg, _mdir = setup(exp, out / "work" / f"{name}_{seed}", duration, seed, when)
    prepared = time.time() - t0
    for condition in conditions if sites else ():
        sumo = start(sumocfg, seed)
        live = [Site(sumo, c, condition, random.Random(f"{name}/{seed}/{c['id']}"), 0.0) for c in sites]
        teleports[condition] = 0
        length = {}
        for k in range(int(duration / STEP)):
            sumo.simulationStep()
            teleports[condition] += sumo.simulation.getStartingTeleportNumber()
            if k % 2:
                continue
            cars = {}
            for v in sumo.vehicle.getIDList():
                if v not in length:
                    length[v] = (sumo.vehicle.getLength(v), sumo.vehicle.getWidth(v)) if motor(sumo, v) else None
                if length[v] is not None:
                    x, y = sumo.vehicle.getPosition(v)
                    a, sp = math.radians(sumo.vehicle.getAngle(v)), sumo.vehicle.getSpeed(v)
                    ux, uy = math.sin(a), math.cos(a)
                    cars[v] = (x, y, sp * ux, sp * uy, sumo.vehicle.getLaneID(v),
                               (x - length[v][0] * ux, y - length[v][0] * uy), (*length[v], (ux, uy)))
            for s in live:
                s.step(k * STEP, cars)
        sumo.close()
        rows += [{"place": name, "seed": seed, "condition": condition, **r} for s in live for r in s.rows]
    done.parent.mkdir(parents=True, exist_ok=True)
    done.write_text(json.dumps({"rows": rows, "teleports": teleports, "wall_s": round(time.time() - t0, 1)}))
    return f"{len(rows)} encounters, teleports {teleports}, prepared in {prepared:.0f} s, all {time.time() - t0:.0f} s"


def worker(args, script=__file__):
    """One task in a process of its own (libsumo holds one simulation per process)."""
    return subprocess.run([sys.executable, str(Path(script).resolve()), "_task", json.dumps(args)],
                          capture_output=True, text=True)


def cmd_run(a):
    out = Path(a.out).resolve()
    out.mkdir(parents=True, exist_ok=True)
    (out / "settings.json").write_text(json.dumps({**vars(a), "func": None, "constants": {
        k: v for k, v in globals().items() if k.isupper() and k not in ("ROOT", "FIELDS")}}, indent=1, default=str))
    exps = [str(Path(e).resolve()) for e in a.experiments]
    failed = []
    with ProcessPoolExecutor(a.jobs) as pool:
        for tasks in ([("sites", e, str(out), None, None, a.duration, a.time, a.sites, a.min_flow) for e in exps],
                      [("run", e, str(out), a.conditions, s, a.duration, a.time, None, None)
                       for s in range(1, a.seeds + 1) for e in exps]):
            futs = {pool.submit(worker, t): t for t in tasks}
            for n, f in enumerate(as_completed(futs), 1):
                r, t = f.result(), futs[f]
                label = f"{t[0]} {Path(t[1]).stem} {t[4] or ''}"
                last = (r.stdout.strip().splitlines() or [""])[-1]
                if r.returncode:
                    failed.append(label)
                    last = "FAILED: " + (r.stderr.strip().splitlines() or ["?"])[-1]
                print(f"[{n}/{len(tasks)}] {label}: {last}", flush=True)
    if failed:
        print("failed:", "; ".join(failed))
    return 1 if failed else 0


def cmd_task(a):
    kind, exp, out, cond, seed, duration, when, n_sites, min_flow = json.loads(a.args)
    out = Path(out)
    if kind == "sites":
        r = pick_sites(exp, out, duration, when, n_sites, min_flow)
        print(f"{len(r['sites'])} sites of {r['with_flow']} streets with traffic ({r['candidates']} candidates)")
    else:
        print(run_one(exp, out, cond, seed, duration, when))
    return 0


# --- report ---------------------------------------------------------------------------------------------------------

def mean(v):
    return sum(v) / len(v) if v else None


def boot(rows, stat, n=2000, seed=1):
    """(value, low, high): stat(rows) with a 95 % interval over resampled sites."""
    groups = {}
    for r in rows:
        groups.setdefault((r["place"], r["site"]), []).append(r)
    keys, rng, vals = sorted(groups), random.Random(seed), []
    if len(keys) < 2:
        return stat(rows), None, None
    for _ in range(n):
        v = stat([r for k in rng.choices(keys, k=len(keys)) for r in groups[k]])
        if v is not None:
            vals.append(v)
    vals.sort()
    return stat(rows), vals[int(0.025 * len(vals))], vals[int(0.975 * len(vals)) - 1]


def saved(rows):
    """Mean wait without an eHMI minus with one, over the pedestrians who could not cross at once."""
    y, e = ([r["wait_s"] for r in rows if r["condition"] == c and not r["at_once"]] for c in ("yield", "ehmi"))
    return mean(y) - mean(e) if y and e else None


def wait_of(cond):
    return lambda rows: mean([r["wait_s"] for r in rows if r["condition"] == cond and not r["at_once"]])


def share(key):
    return lambda rows: mean([r[key] for r in rows if r.get(key) is not None])


def load(out):
    return [r for p in sorted((out / "runs").glob("*.json")) for r in json.loads(p.read_text())["rows"]]


def between_share(rows, key, sel):
    """Share of the variance of the site means of `key` that lies between places (one-way random effects, ANOVA)."""
    sites = {}
    for r in rows:
        if sel(r) and r.get(key) is not None:
            sites.setdefault(r["place"], {}).setdefault(r["site"], []).append(r[key])
    g = [[mean(v) for v in s.values()] for s in sites.values() if len(s) >= 2]
    n, k = sum(map(len, g)), len(g)
    if k < 2 or n <= k:
        return None
    m = mean([x for v in g for x in v])
    msb = sum(len(v) * (mean(v) - m) ** 2 for v in g) / (k - 1)
    msw = sum((x - mean(v)) ** 2 for v in g for x in v) / (n - k)
    n0 = (n - sum(len(v) ** 2 for v in g) / n) / (k - 1)
    var = max(0.0, (msb - msw) / n0)
    return var / (var + msw) if var + msw else None


def cmd_report(a):
    out = Path(a.out).resolve()
    rows = [r for r in load(out) if r["t"] - r["wait_s"] <= a.until]
    teleports = {}
    for p in (out / "runs").glob("*.json"):
        teleports[p.stem.rsplit("_", 1)[0]] = teleports.get(p.stem.rsplit("_", 1)[0], 0) + sum(
            json.loads(p.read_text())["teleports"].values())
    with open(out / "encounters.csv", "w", newline="") as f:
        w = csv.DictWriter(f, FIELDS)
        w.writeheader()
        w.writerows(rows)
    table = []
    for place in sorted({r["place"] for r in rows}):
        rs = [r for r in rows if r["place"] == place]
        sites = {r["site"]: r for r in rs}
        d = {"place": place, "sites": len(sites), "encounters": len(rs),
             "median_width_m": statistics.median(s["width_m"] for s in sites.values()),
             "median_flow_vph": statistics.median(s["flow_vph"] for s in sites.values()),
             "had_to_wait": mean([1 - r["at_once"] for r in rs if r["condition"] == "none"]),
             "censored_none": mean([r["censored"] for r in rs if r["condition"] == "none"])}
        for label, stat in (("wait_none", wait_of("none")), ("wait_yield", wait_of("yield")),
                            ("wait_ehmi", wait_of("ehmi")), ("ehmi_saves", saved),
                            ("trust_conflict", share("trust_conflict")),
                            ("trust_collision", share("trust_collision"))):
            d[label], d[label + "_lo"], d[label + "_hi"] = boot(rs, stat)
        d["n_ehmi_cues"] = sum(r.get("trust_conflict") is not None for r in rs)
        table.append(d)
    with open(out / "places.csv", "w", newline="") as f:
        w = csv.DictWriter(f, list(table[0]))
        w.writeheader()
        w.writerows([{k: round(v, 3) if isinstance(v, float) else v for k, v in d.items()} for d in table])
    total = {"places": len(table), "sites": len({(r["place"], r["site"]) for r in rows}), "encounters": len(rows)}
    for label, stat in (("wait_none", wait_of("none")), ("wait_yield", wait_of("yield")),
                        ("wait_ehmi", wait_of("ehmi")), ("ehmi_saves", saved),
                            ("trust_conflict", share("trust_conflict")),
                            ("trust_collision", share("trust_collision"))):
        total[label] = [None if v is None else round(v, 3) for v in boot(rows, stat, n=500)]
    total["between_places_share_of_site_variance"] = {
        "wait_none": between_share(rows, "wait_s", lambda r: r["condition"] == "none"),
        "wait_ehmi": between_share(rows, "wait_s", lambda r: r["condition"] == "ehmi"),
        "trust_conflict": between_share(rows, "trust_conflict", lambda r: r["condition"] == "ehmi"),
        "trust_collision": between_share(rows, "trust_collision", lambda r: r["condition"] == "ehmi")}
    lanes = {}
    for r in rows:
        if r.get("trust_conflict") is not None:
            lanes.setdefault("1" if r["lanes"] == 1 else "2" if r["lanes"] == 2 else "3 or more", []).append(r)
    total["trust_conflict_by_lanes"] = {k: [len(v), len({(r["place"], r["site"]) for r in v})] + [
        x if x is None else round(x, 3) for x in boot(v, share("trust_conflict"), n=1000)]
        for k, v in sorted(lanes.items())}
    (out / "summary.json").write_text(json.dumps(total, indent=1))

    def ci(d, k, p=1, f=1.0):
        if d[k] is None:
            return "-"
        lo, hi = d[k + "_lo"], d[k + "_hi"]
        return f"{f * d[k]:.{p}f}" + (f" [{f * lo:.{p}f}, {f * hi:.{p}f}]" if lo is not None else "")
    print("Crossing encounters per place (mean wait in s of those who could not cross at once, 95 % interval);"
          " run totals of SUMO teleports (gridlock):", {k: v for k, v in sorted(teleports.items()) if v})
    print("| Place | Sites | Encounters | Width (m) | Vehicles/h | Had to wait (%) | Wait, AV does not yield | "
          "Wait, AV yields | Wait, AV yields + eHMI | eHMI saves (s) | "
          "Conflict if eHMI trusted alone (%) | "
          "Collision course if trusted alone (%) |")
    print("|" + "---|" * 12)
    for d in sorted(table, key=lambda d: -(d["trust_conflict"] or 0)):
        print(f"| {d['place']} | {d['sites']} | {d['encounters']} | {d['median_width_m']:.1f} | "
              f"{d['median_flow_vph']:.0f} | {100 * d['had_to_wait']:.0f} | {ci(d, 'wait_none')} | "
              f"{ci(d, 'wait_yield')} | {ci(d, 'wait_ehmi')} | {ci(d, 'ehmi_saves')} | "
              f"{ci(d, 'trust_conflict', 0, 100)} | {ci(d, 'trust_collision', 0, 100)} |")
    print(json.dumps(total, indent=1))
    return 0


# --- streets --------------------------------------------------------------------------------------------------------

LANE_CLASSES = ("1", "2", "3 or more")
SPEEDS = (1.0, 1.2, WALK_MPS, 1.5)      # m/s: slow (older people) to fast


def lane_class(n):
    return LANE_CLASSES[min(n, 3) - 1]


def conflict_at(row, speed):
    """Whether the first other vehicle reaches the crossing line before the pedestrian has crossed at this speed. (The
    encounter itself was run at WALK_MPS; only the judgement at the cue is repeated.)"""
    return int(row["other_tta_s"] is not None and row["other_tta_s"] < row["width_m"] / speed)


def site_table(rows, sites):
    """One row per site with an eHMI cue. two_way: the crossed lanes belong to more than one edge."""
    groups = {}
    for r in rows:
        if r.get("trust_conflict") is not None:
            groups.setdefault((r["place"], r["site"]), []).append(r)
    out = []
    for (place, site), rs in sorted(groups.items()):
        edges = {ln.rsplit("_", 1)[0] for ln in sites[place, site]["lanes"]}
        out.append({"place": place, "site": site, "lanes": rs[0]["lanes"], "lane_class": lane_class(rs[0]["lanes"]),
                    "two_way": int(len(edges) > 1), "width_m": rs[0]["width_m"], "flow_vph": rs[0]["flow_vph"],
                    "cues": len(rs), "conflict": mean([r["trust_conflict"] for r in rs]),
                    "collision": mean([r["trust_collision"] for r in rs])})
    return out


def explained(table, columns):
    """R2 of the sites' conflict shares on the columns (least squares; text columns as classes), and the residuals."""
    import numpy as np
    y = np.array([d["conflict"] for d in table], float)
    x = [np.ones(len(y))]
    for c in columns:
        v = [d[c] for d in table]
        if isinstance(v[0], str):
            x += [np.array([float(a == k) for a in v]) for k in sorted(set(v))[1:]]
        else:
            x.append(np.array(v, float))
    x = np.column_stack(x)
    res = y - x @ np.linalg.lstsq(x, y, rcond=None)[0]
    r2 = 1 - res @ res / ((y - y.mean()) @ (y - y.mean()))
    n, k = x.shape
    return {"r2": float(r2), "adjusted": float(1 - (1 - r2) * (n - 1) / (n - k))}, [float(v) for v in res]


def cmd_streets(a):
    out = Path(a.out).resolve()
    rows = load(out)
    cued = [r for r in rows if r.get("trust_conflict") is not None]
    sites = {(p.stem, c["id"]): c for p in (out / "sites").glob("*.json") for c in json.loads(p.read_text())["sites"]}
    table = site_table(rows, sites)
    with open(out / "streets.csv", "w", newline="") as f:
        w = csv.DictWriter(f, list(table[0]))
        w.writeheader()
        w.writerows(table)
    conflict, res = share("trust_conflict"), {}

    def row(label, rs, stat=conflict):
        v = boot(rs, stat, n=1000)
        n = len({(r["place"], r["site"]) for r in rs})
        print(f"| {label} | {n} | {len(rs)} | {100 * v[0]:.1f} "
              + (f"[{100 * v[1]:.1f}, {100 * v[2]:.1f}] |" if v[1] is not None else "- |"))
        return {"sites": n, "cues": len(rs), "conflict": v}

    print(f"Conflict if the eHMI is trusted alone: share (%) of the {len(cued)} pedestrians who got the cue, in which"
          " another motor vehicle would have reached their line while they were on the road")
    print("| Streets | Sites | Cues | Conflict (%) [95 % interval, sites resampled] |\n|---|---|---|---|")
    res["all"] = row("all", cued)
    way = {(d["place"], d["site"]): d["two_way"] for d in table}
    flows = sorted(d["flow_vph"] for d in table)
    cut = [flows[len(flows) // 3], flows[2 * len(flows) // 3]]
    for k in LANE_CLASSES:
        rs = [r for r in cued if lane_class(r["lanes"]) == k]
        res[f"lanes {k}"] = row(f"lanes {k}", rs)
        for two in (0, 1):
            q = [r for r in rs if way[r["place"], r["site"]] == two]
            if len({(r["place"], r["site"]) for r in q}) >= 5:
                name = f"lanes {k}, {'two-way' if two else 'one-way'}"
                res[name] = row(name, q)
        for i, name in enumerate((f"under {cut[0]}", f"{cut[0]}-{cut[1] - 1}", f"{cut[1]} or more")):
            q = [r for r in rs if (r["flow_vph"] >= cut[0]) + (r["flow_vph"] >= cut[1]) == i]
            if len({(r["place"], r["site"]) for r in q}) >= 5:
                res[f"lanes {k}, {name} veh/h"] = row(f"lanes {k}, {name} veh/h", q)

    print("\nWhat the differences between the sites' conflict shares go with (R2, adjusted for the number of terms):")
    for name, cols in (("lanes", ["lane_class"]), ("traffic", ["flow_vph"]), ("lanes and traffic", ["lane_class", "flow_vph"]),
                       ("place", ["place"]), ("lanes, traffic and place", ["lane_class", "flow_vph", "place"])):
        res[f"r2 {name}"], left = explained(table, cols)
        print(f"  {name}: {res[f'r2 {name}']['r2']:.2f} (adjusted {res[f'r2 {name}']['adjusted']:.2f})")
        if cols == ["lane_class", "flow_vph"]:
            pseudo = [{"place": d["place"], "site": d["site"], "v": v} for d, v in zip(table, left)]
    raw = [{"place": d["place"], "site": d["site"], "v": d["conflict"]} for d in table]
    res["between places"] = between_share(raw, "v", lambda r: True)
    res["between places, lanes and traffic taken out"] = between_share(pseudo, "v", lambda r: True)
    print(f"Variance between places: {100 * res['between places']:.0f} % of all between the sites; "
          f"{100 * res['between places, lanes and traffic taken out']:.0f} % of what lanes and traffic leave")
    v = sorted(d["conflict"] for d in table)
    res["sites"] = {"n": len(v), "without a cue": len(sites) - len(v), "none": mean([x == 0 for x in v]),
                    "quartiles": [v[int(q * (len(v) - 1))] for q in (0.25, 0.5, 0.75, 0.9)], "max": v[-1]}
    within = [(min(x), max(x)) for x in ([d["conflict"] for d in table if d["place"] == p] for p in {d["place"] for d in table})]
    res["within a place"] = {"lowest site, median place": statistics.median(x[0] for x in within),
                             "highest site, median place": statistics.median(x[1] for x in within)}
    print("Sites:", json.dumps(res["sites"]), "\nWithin a place:", json.dumps(res["within a place"]))

    print("\nDoes it hold? (all streets, then per number of lanes)")
    teleports = {}
    for p in (out / "runs").glob("*.json"):
        place = p.stem.rsplit("_", 1)[0]
        teleports[place] = teleports.get(place, 0) + sum(json.loads(p.read_text())["teleports"].values())
    jammed = sorted(teleports, key=teleports.get)[-10:]
    sets = [(f"walking at {s} m/s", cued, lambda rs, s=s: mean([conflict_at(r, s) for r in rs])) for s in SPEEDS]
    sets += [("first 5 minutes", [r for r in cued if r["t"] - r["wait_s"] <= 300.0], conflict),
             ("without the 10 most jammed places", [r for r in cued if r["place"] not in jammed], conflict),
             ("on a collision course (within 1.5 m)", cued, share("trust_collision"))]
    sets += [(f"other run {Path(o).name}", [r for r in load(Path(o)) if r.get("trust_conflict") is not None], conflict)
             for o in a.other]
    print("| Variant | Sites | Cues | Conflict (%) |\n|---|---|---|---|")
    for name, rs, stat in sets:
        res[name] = {"all": row(name, rs, stat)}
        for k in LANE_CLASSES:
            res[name][k] = row(f"{name}, lanes {k}", [r for r in rs if lane_class(r["lanes"]) == k], stat)
    print("Most jammed (SUMO teleports):", {k: teleports[k] for k in jammed})

    hit = [r for r in cued if r.get("other_oncoming") is not None]
    two = [r for r in hit if way[r["place"], r["site"]]]
    res["oncoming"] = {"all": boot(hit, share("other_oncoming"), 1000), "two-way streets": boot(two, share("other_oncoming"), 1000)}
    later = [r for r in cued if r["trust_conflict"] and r.get("cue_to_go_s") is not None]
    res["cue to go"] = {"conflict": boot(later, share("cue_to_go_s"), 1000) if later else None,
                        "median": statistics.median([r["cue_to_go_s"] for r in later]) if later else None,
                        "no conflict": mean([r["cue_to_go_s"] for r in cued
                                             if not r["trust_conflict"] and r.get("cue_to_go_s") is not None])}
    print("\nThe other vehicle came from the opposite direction (share of the conflicts):", json.dumps(res["oncoming"]))
    print("Seconds from the cue until the other traffic let the pedestrian go:", json.dumps(res["cue to go"]))

    print("\nThe encounters:")
    for c in CONDITIONS:
        rs = [r for r in rows if r["condition"] == c]
        res[f"encounters {c}"] = {"n": len(rs), "at once": mean([r["at_once"] for r in rs]),
                                  "never crossed": mean([r["censored"] for r in rs]),
                                  "AV yielded": mean([r["av_yields"] for r in rs]),
                                  "AV drove on": mean([r["av_gave_up"] > 0 for r in rs if r["av_yields"]])}
        print(f"  {c}:", json.dumps(res[f"encounters {c}"]))
    (out / "streets.json").write_text(json.dumps(res, indent=1))
    street_figures(out, table, rows)
    return 0


def street_figures(out, table, rows):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.size": 8, "font.family": "sans-serif", "axes.spines.top": False, "pdf.fonttype": 42,
                         "axes.spines.right": False, "axes.edgecolor": "#c3c2b7", "text.color": "#0b0b0b",
                         "axes.labelcolor": "#52514e", "xtick.color": "#52514e", "ytick.color": "#0b0b0b"})
    dot, ink, rng = "#86b6ef", "#184f95", random.Random(1)
    cued = [r for r in rows if r.get("trust_conflict") is not None]

    def save(fig, name):
        for ext in ("png", "pdf"):
            fig.savefig(out / f"{name}.{ext}", dpi=300, bbox_inches="tight")
        plt.close(fig)

    fig, ax = plt.subplots(figsize=(3.1, 4.2))
    for i, k in enumerate(LANE_CLASSES):
        ds = [d for d in table if d["lane_class"] == k]
        ax.scatter([i + rng.uniform(-0.25, 0.25) for _ in ds], [100 * d["conflict"] for d in ds], s=12, color=dot,
                   linewidths=0.4, edgecolors="white", zorder=2)
        m, lo, hi = (100 * v for v in boot([r for r in cued if lane_class(r["lanes"]) == k], share("trust_conflict"), 1000))
        ax.errorbar(i, m, [[m - lo], [hi - m]], fmt="o", ms=6, color=ink, lw=2, mec="white", zorder=3)
        ax.annotate(f"{m:.1f}%", (i + 0.31, m), va="center", fontweight="bold", zorder=4)
    ax.set_xticks(range(3), [f"{k}\n({sum(d['lane_class'] == k for d in table)} streets)" for k in LANE_CLASSES])
    ax.set_xlabel("Motor lanes crossed")
    ax.set_ylabel("Another vehicle would arrive (%)")
    ax.set_ylim(-3, 103)
    ax.set_xlim(-0.4, 2.85)
    ax.grid(axis="y", color="#e1e0d9", lw=0.6)
    ax.set_axisbelow(True)
    save(fig, "streets_lanes")

    places = sorted({d["place"] for d in table}, key=lambda p: mean([r["trust_conflict"] for r in cued if r["place"] == p]))
    fig, ax = plt.subplots(figsize=(3.4, 4.2))
    for i, p in enumerate(places):
        ax.scatter([100 * d["conflict"] for d in table if d["place"] == p], [i] * sum(d["place"] == p for d in table),
                   s=11, color=dot, linewidths=0.4, edgecolors="white", zorder=2)
        m, lo, hi = (100 * v for v in boot([r for r in cued if r["place"] == p], share("trust_conflict"), 2000))
        ax.errorbar(m, i, xerr=[[m - lo], [hi - m]], fmt="o", ms=4.5, color=ink, lw=1.5, mec="white", zorder=3)
    m = 100 * mean([r["trust_conflict"] for r in cued])
    ax.axvline(m, color="#898781", lw=0.8, zorder=1)
    ax.annotate(f"all streets {m:.1f}%", (m, len(places) - 0.3), xytext=(3, 0), textcoords="offset points",
                color="#52514e", fontsize=7)
    ax.set_yticks(range(len(places)), [PLACE_NAMES.get(p, p.replace("_", " ").title()) for p in places], fontsize=7)
    ax.set_ylim(-0.7, len(places) + 0.4)
    ax.set_xlim(-3, 103)
    ax.set_xlabel("Another vehicle would arrive (%)")
    ax.grid(axis="x", color="#e1e0d9", lw=0.6)
    ax.set_axisbelow(True)
    save(fig, "streets_places")


# --- strategies -----------------------------------------------------------------------------------------------------

STRATEGY_NAMES = {"ehmi": "Invites as soon as it brakes", "sense": "Waits: own sensors",
                  "connect25": "Waits: 25% connected", "connect50": "Waits: 50% connected",
                  "connect": "Waits: all connected", "coop10": "Asks others: 10% connected",
                  "coop25": "Asks others: 25% connected", "coop50": "Asks others: 50% connected",
                  "coop": "Asks others: all connected"}


def strategy_measures(c):
    """{column: (what it is, function of rows)} for a condition; "yields": encounters in which the AV yielded."""
    def of(sel, value):
        return lambda rows: mean([value(r) for r in rows if r["condition"] == c and sel(r)])

    def yields(r):
        return r["av_yields"] > 0

    def shown(r):
        return yields(r) and r.get("trust_conflict") is not None
    return {"invited": ("AV yields in which it invited the pedestrian to cross", of(yields, lambda r: float(shown(r)))),
            "conflict": ("invitations with another vehicle on its way to the pedestrian", of(shown, lambda r: r["trust_conflict"])),
            "collision": ("invitations with another vehicle on a collision course", of(shown, lambda r: r["trust_collision"])),
            "conflicts_per_yield": ("AV yields with a contradicted invitation",
                                    of(yields, lambda r: float(shown(r) and r["trust_conflict"] > 0))),
            "message_s": ("from the AV's braking to the invitation (s)", of(shown, lambda r: r.get("message_s") or 0.0)),
            "withdrawn": ("AV yields in which an invitation was taken back", of(yields, lambda r: float((r.get("withdrawn") or 0) > 0))),
            "asked": ("other cars asked to yield, per AV yield", of(yields, lambda r: r.get("asked") or 0)),
            "wait_s": ("wait of pedestrians who could not cross at once (s)", of(lambda r: not r["at_once"], lambda r: r["wait_s"])),
            "av_delay_s": ("the AV held up per yield (s)", of(lambda r: yields(r) and r.get("av_delay_s") is not None,
                                                              lambda r: r["av_delay_s"]))}


def cmd_strategies(a):
    out = Path(a.out).resolve()
    rows = [r for r in load(out) if r["t"] - r["wait_s"] <= a.until]
    there = [c for c in STRATEGY_NAMES if any(r["condition"] == c for r in rows)]
    if not there:
        raise SystemExit("no strategies in this run: python tools/place_crossings.py run ... --conditions ehmi sense connect coop")
    few = [r for r in rows if r["av_yields"] or not r["at_once"]]      # the others count in none of the measures
    res = {"places": len({r["place"] for r in rows}), "sites": len({(r["place"], r["site"]) for r in rows}),
           "runs per place": len({r["seed"] for r in rows}), "strategies": {}}
    for c in there:
        rs = [r for r in few if r["condition"] == c]
        res["strategies"][c] = {"AV yields": sum(r["av_yields"] > 0 for r in rs), **{
            k: [None if v is None else round(v, 4) for v in boot(rs, fn, a.samples)]
            for k, (_, fn) in strategy_measures(c).items()}}
    res["by lanes"] = {k: {c: [None if v is None else round(v, 4) for v in boot(
        [r for r in few if r["condition"] == c and lane_class(r["lanes"]) == k], strategy_measures(c)["conflict"][1], a.samples)]
        for c in there} for k in LANE_CLASSES}
    with open(out / "strategies.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["place", "condition", "AV yields", *strategy_measures("ehmi")])
        for p in sorted({r["place"] for r in few}):
            for c in there:
                rs = [r for r in few if r["place"] == p and r["condition"] == c]
                w.writerow([p, c, sum(r["av_yields"] > 0 for r in rs), *(
                    "" if (v := fn(rs)) is None else round(v, 4) for _, fn in strategy_measures(c).values())])
    (out / "strategies.json").write_text(json.dumps(res, indent=1))

    def show(v, f=1.0):
        return "-" if v[0] is None else f"{f * v[0]:.1f}" + (f" [{f * v[1]:.1f}, {f * v[2]:.1f}]" if v[1] is not None else "")
    print(f"What the AV's message says and what it costs: {res['places']} places, {res['sites']} streets, "
          f"{res['runs per place']} runs each (95 % intervals over streets)")
    for k, (text, _) in strategy_measures("ehmi").items():
        print(f"  {k}: {text}" + ("" if k in ("message_s", "asked", "wait_s", "av_delay_s") else " (%)"))
    head = list(strategy_measures("ehmi"))
    print("| Strategy | AV yields | " + " | ".join(head) + " |\n|" + "---|" * (len(head) + 2))
    for c in there:
        d = res["strategies"][c]
        print(f"| {STRATEGY_NAMES[c]} | {d['AV yields']} | " + " | ".join(
            show(d[k], 1 if k in ("message_s", "asked", "wait_s", "av_delay_s") else 100) for k in head) + " |")
    print("Contradicted invitations by motor lanes crossed (%):", {
        k: {c: show(v, 100) for c, v in d.items()} for k, d in res["by lanes"].items()})
    strategy_figure(out, res, there)
    return 0


def strategy_figure(out, res, there):
    import dotpanels

    def column(key, f):
        return [[None if v is None else f * v for v in res["strategies"][c][key]] for c in there]
    dotpanels.save(out, "strategies", [STRATEGY_NAMES[c] for c in there], [
        ("Contradicted invitations (%)", True, column("conflict", 100)),
        ("Yields with an invitation (%)", True, column("invited", 100)), ("Pedestrian's wait (s)", False, column("wait_s", 1))])


PLACE_NAMES = {"bogota": "Bogotá", "burlington_vt": "Burlington", "eindhoven_centre": "Eindhoven",
               "london_westminster": "London", "new_york_midtown": "New York", "noumea": "Nouméa",
               "portland_or": "Portland", "sao_paulo": "São Paulo", "tokyo_shibuya": "Tokyo"}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(required=True)
    r = sub.add_parser("run")
    r.add_argument("experiments", nargs="+")
    r.add_argument("--out", required=True)
    r.add_argument("--seeds", type=int, default=3)
    r.add_argument("--duration", type=float, default=1200.0)
    r.add_argument("--time", default="2026-11-17 12:00", help="the same local date and hour everywhere")
    r.add_argument("--sites", type=int, default=8)
    r.add_argument("--min-flow", type=float, default=60.0, help="motor vehicles an hour")
    r.add_argument("--jobs", type=int, default=4)
    r.add_argument("--conditions", nargs="+", default=list(CONDITIONS),
                   choices=(*CONDITIONS, *STRATEGIES))
    r.set_defaults(func=cmd_run)
    p = sub.add_parser("report")
    p.add_argument("out")
    p.add_argument("--until", type=float, default=math.inf, help="only pedestrians who arrived before this time (s)")
    p.set_defaults(func=cmd_report)
    p = sub.add_parser("streets")
    p.add_argument("out")
    p.add_argument("--other", nargs="*", default=[], help="folders of other runs, for the same table")
    p.set_defaults(func=cmd_streets)
    p = sub.add_parser("strategies")
    p.add_argument("out")
    p.add_argument("--until", type=float, default=math.inf, help="only pedestrians who arrived before this time (s)")
    p.add_argument("--samples", type=int, default=1000, help="resamples for the intervals")
    p.set_defaults(func=cmd_strategies)
    k = sub.add_parser("_task")
    k.add_argument("args")
    k.set_defaults(func=cmd_task)
    a = ap.parse_args()
    return a.func(a)


if __name__ == "__main__":
    sys.exit(main())
