"""Green times for the trial's own traffic, and no more cars than its junctions can pass.

signalplan.design() shares a cycle out by the number of lanes: it runs before the demand exists. On the city maps that
put approaches with 400 to 1,400 cars/h on 5 to 8 s of green in a 90 to 140 s cycle, up to eight times what those
greens pass (2026-12-25), and the queues filled the map within ten minutes: after 15 minutes 60 to 80 % of the
vehicles stood still. A street's signals are timed for its traffic. prepare() (a hook of traffic.prepare, after the
routes are made) does the same with the usual hand calculation:

- the flow of every link (a lane's way over a junction) is counted in the trial's route files. A vehicle is on the
  lanes that take it LOOK_M along its route without a lane change, as SUMO's drivers choose them: a second lane that
  ends two short streets further on carries next to nothing (Trafalgar Square, 2026-12-25: 18 vehicles queued in one
  lane, none in the other);
- capacity: SATURATION x green / cycle under a light; for a movement that yields (at a sign, or on a 'g'), Siegloch's
  gap-acceptance capacity for the flows it yields to (the junction's own <request> matrix), as in the HCM;
- retime(): each light starts at its minimum greens and gives one second at a time to the movement with the highest
  flow / capacity, until every one is at TARGET or the cycle at CYCLE_MAX. Stages, their order, ambers, all-reds and
  pedestrian phases stay; of an actuated light these are the longest greens;
- thin(): where a movement still has more than LIMIT (LIMIT_YIELD where it yields) of its capacity, the cars and
  cyclists through it are thinned at random (by the seed) to that; buses stay. The log says how many went.

- keep_moving(): SUMO lets a vehicle onto a junction only when it fits on the road after it. On a square whose
  junctions lie a few metres apart no vehicle ever fits, and those on the square waited for each other for good
  (Trafalgar Square). Where the road before the junction is itself shorter than SHORT_M, so the vehicle stands
  inside such a group of junctions already, it may move up; those entering the group still wait for room.

Left alone: lights that replay recorded data, declared programmes, scramble junctions and the lights in step with
one (the same cycle: pedsignals.coordinate; boxguard.py keeps the box clear). map.net.xml stays as it is; the trial gets work/timed.net.xml.
"""
import math
import random
import xml.etree.ElementTree as ET
from collections import Counter, defaultdict
from pathlib import Path

SATURATION = 1700.0       # cars/h per lane of green, start-up loss included (HCM: 1,900 before adjustments)
FOLLOW_UP_S = 3.3         # HCM. The gap a yielding driver needs, fitted to what the trials' own SUMO drivers pass at a
                          # T and a crossing with 0 to 1,200 cars/h on the main road (tools/yield_capacity.py): the
                          # turn that joins the near lane (HCM 6.2 s), straight across (6.5) and the far turn (7.1)
CRITICAL_GAP_S = {"near": 6.2, "across": 7.3, "far": 9.3}
TARGET = 0.85             # flow / capacity a signal is timed for
LIMIT = 0.90              # and the most a movement may keep: under a light or with priority, ...
LIMIT_YIELD = 0.60        # ... and where it yields: above this its queue often reaches back over the junction before
                          # it, on blocks of 20 to 50 m (Cairo in 15 minutes: 0.9 lets 2,892 vehicles arrive and
                          # leaves 197 standing; 0.6 lets 2,871 arrive and leaves 100)
BIKE_UNIT = 0.5           # a cyclist among the cars (HCM's 0.5 of a car)
CYCLE_MIN, CYCLE_MAX = 50.0, 120.0         # the range signalplan.py designs in
GREEN_MIN = 5.0
FLOOR = 30.0              # cars/h: what a yielding movement passes at the least
LOOK_M = 200.0            # how far ahead a driver's lane has to lead the right way
SHORT_M = 15.0            # a road between two junctions too short for a bus and the space before it
ROUNDS = 6                # thinning rounds: fewer cars on a main road also free the roads that yield to it


def gap_formula(q, turn):
    """Siegloch: what a yielding lane passes (cars/h) across a flow of q cars/h."""
    return 3600.0 / FOLLOW_UP_S * math.exp(-q * (CRITICAL_GAP_S[turn] - FOLLOW_UP_S / 2) / 3600.0)


class Net:
    """The lanes, movements, junctions and lights of a SUMO net that the calculation needs."""

    def __init__(self, path):
        self.links = defaultdict(list)          # (from edge, to edge) -> links
        self.length, self._ways = {}, {}
        self.lights = {}
        self.left_hand = False
        junctions = {}
        for ev, el in ET.iterparse(str(path), events=("start", "end")):
            if ev == "start":
                self.left_hand |= el.tag == "net" and el.get("lefthand") == "true"
                continue
            if el.tag == "connection" and not el.get("from").startswith(":"):
                self.links[(el.get("from"), el.get("to"))].append(
                    {"id": (el.get("from"), el.get("fromLane"), el.get("to"), el.get("toLane")), "lane": (el.get("from"), el.get("fromLane")), "via": el.get("via"), "tl": el.get("tl"),
                     "turn": el.get("dir") or "s", "k": int(el.get("linkIndex") or 0), "major": el.get("state") == "M", "yields": ()})
            elif el.tag == "edge" and not el.get("id").startswith(":") and el.find("lane") is not None:
                self.length[el.get("id")] = float(el.find("lane").get("length") or 0)
            elif el.tag == "junction":
                junctions[el.get("id")] = ((el.get("intLanes") or "").split(),
                                           [(int(r.get("index")), r.get("response") or "")
                                            for r in el.findall("request")])
            elif el.tag == "tlLogic":
                tl = el.get("id")
                self.lights[tl] = {
                    "type": el.get("type"), "declared": any(p.get("key") == "declared" for p in el.findall("param")),
                    "phases": [{"dur": float(p.get("duration")), "max": float(p.get("maxDur") or 0) or None,
                                "state": p.get("state"), "name": p.get("name") or ""} for p in el.findall("phase")]}
            if el.tag in ("edge", "junction", "connection", "tlLogic"):
                el.clear()
        self._fix_scrambles()
        by_via = {lk["via"]: lk for lks in self.links.values() for lk in lks if lk["via"]}
        for lanes, requests in junctions.values():
            for i, response in requests:
                hit = by_via.get(lanes[i]) if i < len(lanes) else None
                if hit:
                    hit["yields"] = tuple(by_via[lanes[k]]["id"] for k in range(min(len(lanes), len(response)))
                                          if response[-1 - k] == "1" and lanes[k] in by_via)

    def _fix_scrambles(self):
        """Marks the lights that stay as they are: declared, scramble junctions, in step with a scramble junction."""
        def cycle(light):
            return round(sum(p["dur"] for p in light["phases"]), 1)
        steps = {cycle(x) for tl, x in self.lights.items() if tl.startswith("scramble")}
        for light in self.lights.values():
            light["fixed"] = light.pop("declared") or cycle(light) in steps

    def ways(self, edges):
        """[{link id: share}] of a route, one per junction: the links its vehicles take, shared equally."""
        key = tuple(edges)
        if key in self._ways:
            return self._ways[key]
        # backwards: how far each lane leads along the route without a lane change
        ahead, steps = {}, []
        for a, b in reversed(list(zip(edges, edges[1:]))):
            reach = {lk["id"]: min(LOOK_M, self.length.get(b, 0.0) + ahead.get((b, lk["id"][3]), 0.0))
                     for lk in self.links.get((a, b), ())}
            best = [k for k, d in reach.items() if d >= max(reach.values()) - 1.0]
            steps.append({k: 1.0 / len(best) for k in best})
            ahead = {}
            for k, d in reach.items():
                ahead[(a, k[1])] = max(ahead.get((a, k[1]), 0.0), d)
        self._ways[key] = steps[::-1]
        return self._ways[key]

    def gap_capacity(self, flows, lk):
        q = sum(flows.get(k, 0.0) for k in lk["yields"])
        if q < 1.0:
            return SATURATION
        near, far = ("lL", "rR") if self.left_hand else ("rR", "lL")
        turn = "near" if lk["turn"] in near else "far" if lk["turn"] in far + "tT" else "across"
        return max(FLOOR, gap_formula(q, turn))


def green_phases(light):
    """Indices of the phases whose length is a green time: not ambers, clearances or pedestrian phases."""
    from .pedsignals import FIXED_PHASES
    return [i for i, p in enumerate(light["phases"]) if any(c in "Gg" for c in p["state"])
            and not any(c in "yYu" for c in p["state"]) and p["name"] not in FIXED_PHASES
            and (p["name"] or p["dur"] >= GREEN_MIN)]


def loads(net, flows):
    """{lane: [(flow, link)]} for the lanes with traffic."""
    out = defaultdict(list)
    for lks in net.links.values():
        for lk in lks:
            if flows.get(lk["id"], 0.0) > 0:
                out[lk["lane"]].append((flows[lk["id"]], lk))
    return out


def lane_ratio(net, flows, lane, durations=None):
    """Flow / capacity of a lane: the sum over its movements (they share it)."""
    total = 0.0
    for q, lk in lane:
        light = net.lights.get(lk["tl"])
        if light:
            dur = durations or [p["max"] or p["dur"] for p in light["phases"]]
            cycle, cap = sum(dur), 0.0
            for d, p in zip(dur, light["phases"]):
                c = p["state"][lk["k"]] if lk["k"] < len(p["state"]) else "r"
                if c == "G":
                    cap += SATURATION * d / cycle
                elif c == "g":
                    cap += min(SATURATION, net.gap_capacity(flows, lk)) * d / cycle
        else:
            cap = SATURATION if lk["major"] else net.gap_capacity(flows, lk)
        total += q / max(cap, FLOOR)
    return total


def retime(net, flows):
    """{light: [phase durations]} for the lights the flows ask to change (see the module's text)."""
    lanes = defaultdict(list)
    for lane in loads(net, flows).values():
        tls = {lk["tl"] for _q, lk in lane if lk["tl"] in net.lights}
        for tl in tls:
            lanes[tl].append([(q, lk) for q, lk in lane if lk["tl"] == tl])
    out = {}
    for tl, light in net.lights.items():
        greens = green_phases(light)
        if light["fixed"] or len(greens) < 2 or not lanes[tl]:
            continue
        now = [p["max"] or p["dur"] for p in light["phases"]]
        dur = [min(d, GREEN_MIN) if i in greens else d for i, d in enumerate(now)]
        cap = max(CYCLE_MAX, sum(d for i, d in enumerate(now) if i not in greens) + GREEN_MIN * len(greens))
        while sum(dur) + 1.0 <= cap:
            ratio, worst = max(((lane_ratio(net, flows, ln, dur), n) for n, ln in enumerate(lanes[tl])),
                               key=lambda x: x[0])
            if ratio <= TARGET and sum(dur) >= CYCLE_MIN:
                break
            # the phase that serves this lane, and of those the one that serves the most traffic besides
            _q, lk = max(((q, lk) for q, lk in lanes[tl][worst]), key=lambda x: x[0])

            def serves(i, lk):
                s = light["phases"][i]["state"]
                return {"G": 1.0, "g": 0.3}.get(s[lk["k"]] if lk["k"] < len(s) else "r", 0.0)
            best = max(greens, key=lambda i: (serves(i, lk), sum(q * serves(i, k) for ln in lanes[tl] for q, k in ln)))
            if serves(best, lk) == 0.0:
                break                     # green in no phase that may change
            dur[best] += 1.0
        if dur != now:
            out[tl] = dur
    return out


def keep_moving(net):
    """The links (ids) whose vehicles may move up without room beyond the junction (see the module's text)."""
    return {lk["id"] for lks in net.links.values() for lk in lks
            if net.length.get(lk["lane"][0], SHORT_M) < SHORT_M and not net.lights.get(lk["tl"], {}).get("fixed")}


def write_net(src, dst, timing, moving=()):
    """The net with the durations of timing in its lights and keepClear off on the links of moving. Of an actuated light they are
    the longest greens (its detectors end a green early)."""
    tree = ET.parse(str(src))
    for el in tree.getroot().findall("tlLogic"):
        dur = timing.get(el.get("id"))
        if dur:
            for ph, d in zip(el.findall("phase"), dur):
                if ph.get("maxDur"):
                    ph.set("maxDur", f"{d:g}")
                    for k in ("minDur", "duration"):
                        ph.set(k, f"{min(d, float(ph.get(k) or d)):g}")
                elif el.get("type") != "actuated":
                    ph.set("duration", f"{d:g}")
    for el in tree.getroot().findall("connection"):
        if moving and (el.get("from"), el.get("fromLane"), el.get("to"), el.get("toLane")) in moving:
            el.set("keepClear", "0")
    tree.write(str(dst), encoding="UTF-8", xml_declaration=True)


def _vehicles(path):
    """(tree, [(element, route edges, departure s)]) of a route file."""
    tree = ET.parse(str(path))
    root = tree.getroot()
    named = {r.get("id"): r.get("edges", "").split() for r in root.findall("route")}
    out = []
    for v in root:
        if v.tag == "vehicle":
            r = v.find("route")
            edges = r.get("edges", "").split() if r is not None else named.get(v.get("route"), [])
            try:
                dep = float(v.get("depart"))
            except (TypeError, ValueError):
                dep = 0.0
            out.append((v, edges, dep))
    return tree, out


def hourly(net, vehicles, seconds):
    """{link id: vehicles/h} of the vehicles entering after the start (those already on the streets at t = 0 are the
    same flow, further on)."""
    n = Counter()
    for v, edges, dep in vehicles:
        if dep > 0:
            unit = (BIKE_UNIT if v.get("id", "").startswith("bike") else 1.0) * 3600.0 / seconds
            for step in net.ways(edges):
                for k, part in step.items():
                    n[k] += unit * part
    return n


def thin(net, cars, others, seconds, seed=0):
    """The cars and cyclists to take out (indices) so that no movement has more than its limit of the capacity."""
    rng = random.Random(seed)
    draw = [rng.random() for _ in cars]
    keep = [1.0] * len(cars)
    base = hourly(net, others, seconds)
    for _ in range(ROUNDS):
        flows = Counter(base)
        flows.update(hourly(net, [c for c, d, k in zip(cars, draw, keep) if d < k], seconds))
        factor = {}
        for lane in loads(net, flows).values():
            r = lane_ratio(net, flows, lane)
            limit = LIMIT if all(lk["major"] or lk["tl"] in net.lights for _q, lk in lane) else LIMIT_YIELD
            if r > limit * 1.02:
                for _q, lk in lane:
                    factor[lk["id"]] = limit / r
        if not factor:
            break
        keep = [k * min([sum(p * factor.get(i, 1.0) for i, p in step.items()) for step in net.ways(e) if step] or [1.0])
                for k, (_v, e, _d) in zip(keep, cars)]
    return {i for i, (d, k) in enumerate(zip(draw, keep)) if d >= k}


def prepare(net_file, work, routes, seconds, seed=0, log=print):
    """traffic.prepare's hook, after the routes are written: the trial's net with its lights timed for them
    (work/timed.net.xml) or None; the route files lose the cars and cyclists its junctions cannot pass."""
    work = Path(work)
    net = Net(net_file)
    files = {r: _vehicles(work / r) for r in routes}      # cyclists too: a driver yields to them as well
    every = [v for _t, vs in files.values() for v in vs]
    out = None
    flows = hourly(net, every, seconds)
    before = sum(lane_ratio(net, flows, ln) > 1.0 for ln in loads(net, flows).values())
    timing = retime(net, flows)
    moving = keep_moving(net)
    if timing or moving:
        out = work / "timed.net.xml"
        write_net(net_file, out, timing, moving)
    if timing:
        for tl, dur in timing.items():
            for p, d in zip(net.lights[tl]["phases"], dur):
                p["max" if p["max"] else "dur"] = d
    after = sum(lane_ratio(net, flows, ln) > 1.0 for ln in loads(net, flows).values())
    log(f"signal timing: {len(timing)} of {len(net.lights)} lights timed for the trial's traffic; lanes with more "
        f"traffic than they can pass: {before} before, {after} after"
        + f"; {len(moving)} links inside groups of junctions let vehicles move up")
    movers = [(r, v) for r, (_t, vs) in files.items() if Path(r).name.startswith(("car", "bike")) for v in vs]
    others = [v for r, (_t, vs) in files.items() if not Path(r).name.startswith(("car", "bike")) for v in vs]
    gone = thin(net, [v for _r, v in movers], others, seconds, seed)
    count = Counter(movers[i][0] for i in gone)
    for i in gone:
        r, v = movers[i]
        files[r][0].getroot().remove(v[0])
    for r in count:
        files[r][0].write(str(work / r), encoding="UTF-8", xml_declaration=True)
    log("junction capacity: left out where a junction could not pass them: " + (", ".join(
        f"{count[r]} of {len(files[r][1])} in {r}" for r in sorted(count)) or "none"))
    return out
