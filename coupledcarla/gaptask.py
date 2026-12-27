"""A gap-acceptance task for a participant at the kerb, and its analysis: the critical gap.

(Not gapaccept.py, which is how SUMO's vehicles judge gaps at give-way lines.)

  schedule   gap_schedule() and release_plan(): when each car of a stream must pass the participant's crossing line
  offered    trial_gaps(): the gaps a trial really offered, measured from its frames.csv, and which was accepted
  estimate   critical_gap(): logistic regression or Raff's method, and each participant's own bounds
  simulate   write_trial(): synthetic trial logs in the host's format, to try the chain without a simulator

tools/gap_report.py is the command line; README "Gap acceptance" explains the columns.

Times are trial time in seconds (frames.csv), positions CARLA metres (x east, y south). A GAP runs from the REAR of
one car leaving the crossing line to the FRONT of the next reaching it; the headway is front to front. The interval
before the first car is a LAG: the participant did not see it open, so it is marked and normally left out.
"""
import ast
import csv
import math
import random
import re
from pathlib import Path

import numpy as np
import yaml

from . import analysis, responses

SPEED_ORDERS = ("random", "ascending", "descending")
MIN_GAP_S = 1.0                 # the shortest following time a schedule accepts (our choice: about a reaction time)
MIN_CLEAR_M = 2.0               # ... and the least bumper-to-bumper distance, which matters at walking speeds
KERB_ZONE_M = 1.0               # this near the kerb line the participant has "arrived": the lag starts here
THRESHOLD_M = 0.3               # this far over the kerb line is a step onto the carriageway
BRAKE_KMH = 3.0                 # a car that loses more than this before the line had to brake
APPROACH_M = 100.0              # cars farther from the line than this at the decision are not looked at for braking
WIDTH_M = 8.0                   # carriageway width across which a car counts as passing the line
P_LOW, P_HIGH = 0.25, 0.75
FEW_DECISIONS = 30

COLUMNS = ["participant", "session", "trial", "order", "condition", "gap_index", "is_lag", "gap_s", "headway_s",
           "speed_kmh", "accepted", "on_line", "decision", "decision_s", "since_gap_start_s", "safety_margin_s",
           "braked"]
CRITICAL_COLUMNS = ["condition", "method", "critical_gap_s", "ci_low_s", "ci_high_s", "gap_p25_s", "gap_p75_s",
                    "slope_per_s", "decisions", "accepted", "participants", "separated", "bootstrap", "note"]
PARTICIPANT_COLUMNS = ["participant", "condition", "decisions", "accepted", "largest_rejected_s",
                       "smallest_accepted_s", "midpoint_s", "inconsistent"]


# ---------------------------------------------------------------------------------------------- the schedule

def safe_gap_s(speed_kmh):
    """The shortest gap a schedule accepts at this speed: below it the cars tailgate or would overlap."""
    return max(MIN_GAP_S, MIN_CLEAR_M / (speed_kmh / 3.6))


def _positive(name, value):
    if not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
        raise ValueError(f"{name} must be a positive number, not {value!r}")


def gap_schedule(gaps_s, repeats, speed_kmh, seed, order="random", lead_s=5.0, vehicle_length_m=4.5,
                 min_gap_s=None, spread_large=True):
    """The cars of one trial, first to last: {car, arrival_s (front bumper at the crossing line), gap_s,
    headway_s}. Every gap of `gaps_s` occurs `repeats` times, so there is one car more than there are gaps; the
    first car arrives at `lead_s` and has no gap in front of it (that interval is the lag).

    order: random (seeded); ascending / descending: `repeats` staircases, each with every gap once. spread_large
    (random only): the largest gap must not have all its repeats in the first half, where a participant who takes
    the first comfortable gap would be done at once."""
    gaps = [float(g) for g in gaps_s]
    if not gaps:
        raise ValueError("gaps_s is empty: give at least one gap in seconds")
    if not isinstance(repeats, int) or repeats < 1:
        raise ValueError(f"repeats must be a whole number of at least 1, not {repeats!r}")
    _positive("speed_kmh", speed_kmh)
    _positive("vehicle_length_m", vehicle_length_m)
    _positive("lead_s", lead_s)
    if order not in SPEED_ORDERS:
        raise ValueError(f"unknown order {order!r} (one of {', '.join(SPEED_ORDERS)})")
    least = safe_gap_s(speed_kmh) if min_gap_s is None else float(min_gap_s)
    _positive("min_gap_s", least)
    short = [g for g in gaps if not math.isfinite(g) or g < least]
    if short:
        raise ValueError(f"gap(s) {', '.join(f'{g:g}' for g in short)} s are shorter than the safe following time of "
                         f"{least:g} s at {speed_kmh:g} km/h: the cars would tailgate or overlap")
    rng = random.Random(seed)
    if order == "random":
        seq = gaps * repeats
        largest, half = max(gaps), len(seq) // 2
        check = spread_large and len(set(gaps)) > 1
        rng.shuffle(seq)
        for _ in range(1000):
            if not check or largest in seq[half:]:
                break
            rng.shuffle(seq)
    else:
        seq = sorted(gaps, reverse=order == "descending") * repeats
    return _cars(seq, speed_kmh, lead_s, vehicle_length_m)


def _cars(seq, speed_kmh, lead_s, vehicle_length_m):
    pass_s = vehicle_length_m / (speed_kmh / 3.6)          # the car itself takes this long to clear the line
    cars = [{"car": 1, "arrival_s": float(lead_s), "gap_s": None, "headway_s": None, "speed_kmh": float(speed_kmh),
             "length_m": float(vehicle_length_m)}]
    for g in seq:
        cars.append(dict(cars[-1], car=len(cars) + 1, arrival_s=cars[-1]["arrival_s"] + pass_s + g, gap_s=g,
                         headway_s=pass_s + g))
    return cars


def release_plan(schedule, approach_m):
    """What a car at constant speed needs to pass the line at its arrival time: {car, release_s, start_m (front
    bumper before the line), arrival_s, gap_s}. A car due sooner than `approach_m` takes starts at t = 0, nearer."""
    _positive("approach_m", approach_m)
    out = []
    for c in schedule:
        v = c["speed_kmh"] / 3.6
        release = max(0.0, c["arrival_s"] - approach_m / v)
        out.append({"car": c["car"], "release_s": release, "start_m": v * (c["arrival_s"] - release),
                    "arrival_s": c["arrival_s"], "gap_s": c["gap_s"]})
    return out


# ---------------------------------------------------------------------------------------------- cars of a trial

QUEUE_M = 8.0                   # start points of a stream's cars, one behind the other, this far apart
SETTLE_S = 2.0                  # no car is released before this trial time (actors settle after spawning)
CRUISE_S = 3.0                  # every car drives at its speed for at least this long before the line
TAIL_S = 6.0                    # the trial lasts this long after the last car


def ramp_time(distance_m, speed_kmh, accel):
    """Seconds a scripted car (ai.ScriptedCar: its target speed rises by `accel` m/s2 from standstill to
    `speed_kmh`) takes over `distance_m`."""
    v = speed_kmh / 3.6
    ramp_m = v * v / (2 * accel)
    if distance_m <= ramp_m:
        return math.sqrt(2 * max(0.0, distance_m) / accel)
    return v / accel + (distance_m - ramp_m) / v


def gap_orders(gaps_s, orders, seed):
    """`orders` sequences with every gap once: the gaps shuffled (seeded), then the rows of a balanced Latin square
    (study.williams_row), so that over a full set every gap is in every place once and follows every other gap
    once. A full set has as many rows as gaps (twice as many with an odd number); more orders start it again."""
    from .study import williams_row
    gaps = [float(g) for g in gaps_s]
    if len(set(gaps)) != len(gaps):
        raise ValueError("gaps_s holds a gap twice: an order has every gap once")
    if not isinstance(orders, int) or orders < 1:
        raise ValueError(f"orders must be a whole number of at least 1, not {orders!r}")
    random.Random(seed).shuffle(gaps)
    return [[gaps[i] for i in williams_row(len(gaps), r)] for r in range(orders)]


def stream_agents(seq, route, at, speed_kmh=30.0, line_m=150.0, accel=2.0, spacing_m=QUEUE_M, vehicle=None,
                  prefix="gap", vehicle_length_m=None, min_gap_s=None, settle_s=SETTLE_S, cruise_s=CRUISE_S):
    """(agents, cars) for one trial: the `agents` entries of an experiment (ai.ScriptedCar) that offer the gaps
    `seq` in this order at the point `at` ([lat, lon], the participant's crossing), and the schedule they follow.

    The cars share `route` ([[lat, lon], ...] from well before the crossing to well past it). They stand one behind
    the other at its start, `spacing_m` apart, the first to pass in front; each is released so that its front passes
    the crossing at its time (`arrive`), keeps its speed whatever is ahead (follow_vehicles: false,
    yield_to_pedestrians: false) and comes to rest one behind the other at the route's end.

    line_m: about how far along the route the crossing is. It only sets when the stream begins (the first car is
    released at `settle_s`) and is checked against the space the queue and the speed ramp need; the times at the
    crossing come from the route itself when the trial starts. vehicle_length_m: default the blueprint's
    (`vehicle`, else the scripted car's own)."""
    gaps = [float(g) for g in seq]
    if not gaps:
        raise ValueError("no gaps: give at least one gap in seconds")
    if vehicle_length_m is None:        # the blueprint's own length, so that the gaps are rear to front
        vehicle_length_m = 2 * analysis.dims(vehicle or SIM_CAR)[0]
    for name, value in (("speed_kmh", speed_kmh), ("accel", accel), ("line_m", line_m), ("spacing_m", spacing_m)):
        _positive(name, value)
    least = safe_gap_s(speed_kmh) if min_gap_s is None else float(min_gap_s)
    short = [g for g in gaps if not math.isfinite(g) or g < least]
    if short:
        raise ValueError(f"gap(s) {', '.join(f'{g:g}' for g in short)} s are shorter than the safe following time of "
                         f"{least:g} s at {speed_kmh:g} km/h: the cars would tailgate or overlap")
    if len(route) < 2:
        raise ValueError("route needs at least two [lat, lon] points")
    if spacing_m < vehicle_length_m + 1.0:
        raise ValueError(f"spacing_m {spacing_m:g} leaves no room between cars {vehicle_length_m:g} m long")
    v, n = speed_kmh / 3.6, len(gaps) + 1
    queue_m = (n - 1) * spacing_m
    front_m = line_m - queue_m - vehicle_length_m / 2          # the first car's front bumper to the crossing
    need_m = v * v / (2 * accel) + v * cruise_s
    if front_m < need_m:
        raise ValueError(f"line_m {line_m:g}: {n} cars queue over {queue_m:g} m and need {need_m:.0f} m more to "
                         f"reach {speed_kmh:g} km/h and hold it for {cruise_s:g} s: the crossing must be at least "
                         f"{queue_m + need_m + vehicle_length_m / 2:.0f} m along the route")
    cars = _cars(gaps, speed_kmh, settle_s + ramp_time(front_m, speed_kmh, accel), vehicle_length_m)
    for c in cars[1:]:          # a car is released after the one in front of it: each is spacing_m farther away
        if c["headway_s"] - spacing_m / v < 0.2:
            raise ValueError(f"a gap of {c['gap_s']:g} s at {speed_kmh:g} km/h would release a car before the one "
                             f"in front of it has left: use a smaller spacing_m ({spacing_m:g}) or a larger gap")
    agents = []
    for k, c in enumerate(cars):
        a = {"id": f"{prefix}{k + 1}", "kind": "car"}
        if vehicle:
            a["vehicle"] = vehicle
        a.update(route=[[float(p[0]), float(p[1])] for p in route], speed_kmh=float(speed_kmh), accel=float(accel),
                 arrive={"at": [float(at[0]), float(at[1])], "at_s": round(c["arrival_s"], 2)},
                 start_at_m=round((n - 1 - k) * spacing_m, 2), end_before_m=round(k * spacing_m, 2),
                 follow_vehicles=False, yield_to_pedestrians=False)
        agents.append(a)
    return agents, cars


def stream_conditions(gaps_s, orders, route, at, seed=1, name="gaps", tail_s=TAIL_S, **kw):
    """({condition: {agents: [...]}}, design, [(condition, cars)]) for an experiment file: one condition per order
    of the gaps (gap_orders), and a design that gives every participant all of them in a balanced order, after one
    practice trial with the first order. A condition replaces the experiment's `agents`."""
    conditions, plans = {}, []
    for i, seq in enumerate(gap_orders(gaps_s, orders, seed)):
        agents, cars = stream_agents(seq, route, at, **kw)
        conditions[f"{name}_{i + 1}"] = {"agents": agents}
        plans.append((f"{name}_{i + 1}", cars))
    duration = math.ceil(max(cars[-1]["arrival_s"] for _, cars in plans) + tail_s)
    design = {"factors": {name: list(conditions)}, "order": "latin", "trial": {"duration_s": duration},
              "practice": [{"condition": f"{name}_1", "duration_s": duration, "name": "practice"}]}
    return conditions, design, plans


def route_after_m(route, at):
    """Metres of `route` ([[lat, lon], ...]) after the point of it nearest to `at`, along its straight pieces: how
    far the cars can drive on once past the participant (the road itself is a little longer in bends)."""
    lat0 = math.radians(at[0])
    xy = [((lon - at[1]) * math.cos(lat0) * 111320.0, (lat - at[0]) * 110540.0) for lat, lon in route]
    best = None
    for i, ((x1, y1), (x2, y2)) in enumerate(zip(xy, xy[1:])):
        dx, dy = x2 - x1, y2 - y1
        k = 0.0 if dx == dy == 0 else max(0.0, min(1.0, -(x1 * dx + y1 * dy) / (dx * dx + dy * dy)))
        d = math.hypot(x1 + k * dx, y1 + k * dy)
        if best is None or d < best[0]:
            best = (d, i, k)
    _, i, k = best
    legs = [math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(xy, xy[1:])]
    return (1.0 - k) * legs[i] + sum(legs[i + 1:])


def stream_notes(plans, design, route, at, speed_kmh=30.0):
    """Warnings about a stream's route, as sentences: the first car must not reach the route's end, where it stops
    and the others queue behind it in the participant's view, before the trial is over."""
    after = route_after_m(route, at)
    first = min(cars[0]["arrival_s"] for _, cars in plans)
    need = (design["trial"]["duration_s"] - first) * speed_kmh / 3.6
    if after >= need:
        return []
    return [f"the route goes on for about {after:.0f} m after the participant: the first car reaches its end "
            f"{first + after / (speed_kmh / 3.6):.0f} s into the {design['trial']['duration_s']} s trial and stops "
            f"there, the others queue behind it. Add route points until it is about {math.ceil(need / 10) * 10} m."]


def stream_yaml(conditions, design, plans, command="", notes=()):
    """The block for an experiment file, with the gaps of each order as a comment."""
    lines = ["# Cars released one by one so that set time gaps pass the participant (gaptask.py)."]
    if command:
        lines.append(f"# Made by: {command}")
    for note in notes:
        lines.append(f"# WARNING: {note}")
    for name, cars in plans:
        lines.append(f"#   {name}: first car at {cars[0]['arrival_s']:.1f} s, then gaps of "
                     + ", ".join(f"{c['gap_s']:g}" for c in cars[1:]) + " s")
    lines.append("conditions:")
    for name, cond in conditions.items():
        lines.append(f"  {name}:")
        lines.append("    agents:")
        for a in cond["agents"]:
            flow = yaml.safe_dump(a, default_flow_style=True, sort_keys=False, width=100).rstrip().split("\n")
            lines += ["      - " + flow[0]] + ["        " + more.strip() for more in flow[1:]]
    lines.append(yaml.safe_dump({"design": design}, sort_keys=False, default_flow_style=None, width=110).rstrip())
    return "\n".join(lines) + "\n"


# ---------------------------------------------------------------------------------------------- the crossing line

class Line:
    """The crossing line: from the participant's kerb (a) across the carriageway to the far side (b). `u` is the
    distance from the kerb line across the road, `s` the distance along the road from the crossing line."""

    def __init__(self, a, b):
        self.a = (float(a[0]), float(a[1]))
        dx, dy = float(b[0]) - self.a[0], float(b[1]) - self.a[1]
        self.width = math.hypot(dx, dy)
        if self.width < 0.5:
            raise ValueError("the crossing line's two points are less than 0.5 m apart")
        self.d = (dx / self.width, dy / self.width)

    @classmethod
    def from_heading(cls, start, heading_deg, width_m=WIDTH_M):
        """From the participant's start and the compass direction across the road (north = 0, east = 90)."""
        h = math.radians(heading_deg)
        return cls(start, (start[0] + math.sin(h) * width_m, start[1] - math.cos(h) * width_m))

    def u(self, x, y):
        return (x - self.a[0]) * self.d[0] + (y - self.a[1]) * self.d[1]

    def s(self, x, y):
        return -(x - self.a[0]) * self.d[1] + (y - self.a[1]) * self.d[0]


def _first_above(t, v, level, start):
    """The first time at or after `start` that v (sampled at t) exceeds `level`, interpolated; None if never."""
    for i in range(int(np.searchsorted(t, start - 1e-9)), len(t)):
        if v[i] > level:
            if i and v[i - 1] <= level and t[i - 1] >= start - 1e-9:
                return float(t[i - 1] + (level - v[i - 1]) / (v[i] - v[i - 1]) * (t[i] - t[i - 1]))
            return float(t[i])
    return None


def _crossing(track, line, s, u):
    """The first time this end of a car (its s, u samples) crosses the line within the carriageway."""
    hit = ((s[:-1] < 0) & (s[1:] >= 0)) | ((s[:-1] > 0) & (s[1:] <= 0))
    for i in np.flatnonzero(hit):
        if track.t[i + 1] - track.t[i] > 1.0:                 # left the log and came back elsewhere
            continue
        f = s[i] / (s[i] - s[i + 1])
        if -1.0 <= u[i] + f * (u[i + 1] - u[i]) <= line.width + 1.0:
            return float(track.t[i] + f * (track.t[i + 1] - track.t[i]))
    return None


def car_pass(track, line):
    """(front reaches the line, rear leaves it) of one vehicle's track, or None when it never passes. The rear time
    is inf when the car was still on the line at the end of its log."""
    half = analysis.dims(track.type_id, track.kind)[0]
    cx, cy = np.cos(track.yaw) * half, np.sin(track.yaw) * half
    ends = [(line.s(track.x + k * cx, track.y + k * cy), line.u(track.x + k * cx, track.y + k * cy)) for k in (1, -1)]
    times = [_crossing(track, line, s, u) for s, u in ends]
    got = [x for x in times if x is not None]
    if not got:
        return None
    if len(got) == 2:
        return min(got), max(got)
    straddling = ends[0][0][0] * ends[1][0][0] < 0 and 0 <= line.u(track.x[0], track.y[0]) <= line.width
    return (float(track.t[0]), got[0]) if straddling else (got[0], math.inf)


def car_passes(tracks, line):
    """Every vehicle's pass of the line, in order of arrival."""
    out = []
    for tr in tracks.values():
        if tr.is_vehicle and len(tr.t) > 1:
            p = car_pass(tr, line)
            if p:
                out.append({"in": p[0], "out": p[1], "track": tr,
                            "speed_kmh": 3.6 * float(np.interp(p[0], tr.t, tr.speed))})
    return sorted(out, key=lambda c: c["in"])


def _blocks(passes):
    """Cars that are on the line at the same time (two directions) leave no gap between them: one block."""
    out = []
    for c in passes:
        if out and c["in"] <= out[-1]["out"]:
            out[-1]["out"] = max(out[-1]["out"], c["out"])
            out[-1]["last_in"] = c["in"]
        else:
            out.append({"in": c["in"], "out": c["out"], "last_in": c["in"], "first": c})
    return out


def _intervals(blocks, ready):
    """The intervals offered from the moment the participant is ready: the lag, then the gaps. An interval ends
    at the next car's front; the one after the last car has no end (not measured)."""
    blocks = [b for b in blocks if b["out"] > ready]
    out, prev = [], None
    for b in blocks:
        if prev is None:
            if b["in"] > ready:
                out.append({"index": 0, "lag": True, "start": ready, "end": b["in"], "block": None, "next": b})
        else:
            out.append({"index": len(out) if out and out[0]["lag"] else len(out) + 1, "lag": False,
                        "start": prev["out"], "end": b["in"], "block": prev, "next": b})
        prev = b
    if prev is not None and math.isfinite(prev["out"]):
        out.append({"index": len(out) if out and out[0]["lag"] else len(out) + 1, "lag": False,
                    "start": prev["out"], "end": None, "block": prev, "next": None})
    elif prev is None:
        out.append({"index": 0, "lag": True, "start": ready, "end": None, "block": None, "next": None})
    return out


def _braked(tracks, line, t_d, brake_kmh):
    """Whether the nearest car approaching from either direction at the decision slowed before reaching the line
    (a car that stopped for the participant never passes, so it is found by approach, not by its pass)."""
    nearest = {}
    for tr in tracks.values():
        if not tr.is_vehicle or not tr.t[0] <= t_d <= tr.t[-1]:
            continue
        half = analysis.dims(tr.type_id, tr.kind)[0]
        x, y, yaw = (float(np.interp(t_d, tr.t, v)) for v in (tr.x, tr.y, np.unwrap(tr.yaw)))
        fx, fy = x + half * math.cos(yaw), y + half * math.sin(yaw)
        along = -math.cos(yaw) * line.d[1] + math.sin(yaw) * line.d[0]      # heading's share along the road
        if abs(along) < 0.5 or not -1.0 <= line.u(fx, fy) <= line.width + 1.0:
            continue
        way = 1 if along > 0 else -1
        dist = -way * line.s(fx, fy)
        if 0 < dist <= APPROACH_M and (way not in nearest or dist < nearest[way][0]):
            nearest[way] = (dist, tr, way)
    for _, tr, way in nearest.values():
        half = analysis.dims(tr.type_id, tr.kind)[0]
        front = way * line.s(tr.x + half * np.cos(tr.yaw), tr.y + half * np.sin(tr.yaw))
        before = (tr.t > t_d) & (front <= 0)
        if before.any() and 3.6 * (float(np.interp(t_d, tr.t, tr.speed)) - float(tr.speed[before].min())) > brake_kmh:
            return True
    return False


def _margin(ped, line, t_d, nxt):
    """Seconds between the participant leaving the next car's path and its front reaching the line (negative: the
    car got there first). None when the participant did not get past that path."""
    car = nxt["first"]
    tr = car["track"]
    x, y = (float(np.interp(car["in"], tr.t, v)) for v in (tr.x, tr.y))
    clear = line.u(x, y) + analysis.dims(tr.type_id, tr.kind)[1] + analysis.PED_R
    u = line.u(ped.x, ped.y)
    left = _first_above(ped.t, u, clear, t_d)
    return None if left is None else car["in"] - left


def offered_gaps(frames, line, participant="pedestrian", responses=None, decision="step", threshold_m=THRESHOLD_M,
                 brake_kmh=BRAKE_KMH):
    """The gaps one trial offered the participant, one row (dict) each, up to and including the accepted one.

    frames: analysis.load_tracks() of the trial (on the trial's clock); line: a Line; participant: its role in
    frames.csv; responses: the rows of responses.csv (needed for decision="button"). The decision is the first time,
    once the participant is at the kerb, that it is more than `threshold_m` over the kerb line (step) or holds the
    response button (button). Its gap is accepted and all earlier ones rejected; a decision while a car is on the
    line counts as the next gap (on_line). Without a decision every measured gap is rejected."""
    peds = [t for t in frames.values() if t.role == participant and not t.is_vehicle]
    if not peds:
        raise ValueError(f"no walker with role {participant!r} in frames.csv")
    ped = peds[0]
    u = line.u(ped.x, ped.y)
    near = np.flatnonzero(u >= -KERB_ZONE_M)
    if not len(near):
        raise ValueError(f"{participant!r} never came to the kerb line: check the crossing line")
    ready = float(ped.t[near[0]])
    if u[near[0]] > threshold_m:
        raise ValueError(f"{participant!r} starts {u[near[0]]:.1f} m past the kerb line: check the crossing line")
    if decision == "step":
        t_d = _first_above(ped.t, u, threshold_m, ready)
    elif decision == "button":
        rows = [r for r in responses or [] if r.get("role") == participant and r.get("button") not in (None, "")]
        if not rows:
            raise ValueError(f"no response button samples of {participant!r} (responses.csv)")
        t_d = next((float(r["time"]) for r in rows if r["button"] == "1" and float(r["time"]) >= ready), None)
    else:
        raise ValueError(f"decision is step or button, not {decision!r}")

    out = []
    for iv in _intervals(_blocks(car_passes(frames, line)), ready):
        nxt, end = iv["next"], iv["end"]
        accepted = t_d is not None and (end is None or t_d < end)
        # a decision before this interval opened, not taken by an earlier one: a car was on the line
        on_line = accepted and t_d < iv["start"] + (0 if iv["lag"] else 1e-9)
        if end is None and not accepted:
            break                                   # the road stayed empty to the end: neither taken nor measured
        row = {"gap_index": iv["index"], "is_lag": int(iv["lag"]),
               "gap_s": None if end is None else end - iv["start"],
               "headway_s": None if iv["lag"] or nxt is None else nxt["in"] - iv["block"]["last_in"],
               "speed_kmh": None if nxt is None else nxt["first"]["speed_kmh"],
               "accepted": int(accepted), "on_line": int(on_line), "decision": decision,
               "decision_s": t_d if accepted else None,
               "since_gap_start_s": t_d - iv["start"] if accepted else None,
               "safety_margin_s": None, "braked": None}
        if accepted:
            if decision == "step" and nxt is not None:
                row["safety_margin_s"] = _margin(ped, line, t_d, nxt)
            row["braked"] = int(_braked(frames, line, t_d, brake_kmh))
        out.append(row)
        if accepted:
            break
    return out


# ---------------------------------------------------------------------------------------------- trials on disk

def find_trials(folders):
    """Every folder at or under `folders` that holds a frames.csv, in name (time) order."""
    out = set()
    for f in folders:
        f = Path(f)
        if not f.is_dir():
            raise ValueError(f"{f} is not a folder")
        out.update(p.parent for p in f.rglob("frames.csv"))
    return sorted(out)


def read_config(trial_dir):
    p = Path(trial_dir) / "config.yaml"
    return (yaml.safe_load(p.read_text(encoding="utf-8")) or {}) if p.exists() else {}


def read_responses(trial_dir):
    p = Path(trial_dir) / "responses.csv"
    if not p.exists():
        return []
    with open(p, newline="") as f:
        return list(csv.DictReader(f, delimiter=";"))


def is_practice(cfg):
    """Whether a trial's config.yaml is that of a practice trial, which analyses leave out (the participant is still
    learning the task). As study.plan orders them: a trial without a block, run before the first block. The host
    writes the trial's block and position in `study:` and the participant's whole plan in `trials:`; an experiment
    without blocks has no practice trials to recognise."""
    study = cfg.get("study") or {}
    if study.get("block") not in (None, "") or study.get("position") is None:
        return False
    first = next((i for i, t in enumerate(cfg.get("trials") or []) if t.get("_block", t.get("block")) not in
                  (None, "")), None)
    return first is not None and int(study["position"]) < first


def trial_info(trial_dir, cfg, participant=None, condition=None):
    """Who did this trial, in which condition and order: the command line first, then the trial's config.yaml
    (its study block) and folder name (_P07_), then the host's session_P07_<time>.csv beside the trial folders."""
    trial_dir = Path(trial_dir)
    study = cfg.get("study") or {}
    name = re.match(r"(\d{8}-\d{6})?(?:_P(\d+))?(?:_trial(\d+))?", trial_dir.name)
    stamp, folder_p, folder_i = name.groups()
    num = int(study.get("participant") or folder_p or 0)
    index = study.get("index", None if folder_i is None else int(folder_i))
    order, cond, session = study.get("position"), study.get("condition"), ""
    if num:
        files = sorted(trial_dir.parent.glob(f"session_P{num:02d}_*.csv"))
        earlier = [f for f in files if not stamp or f.stem.split("_", 2)[2] <= stamp]
        if earlier:
            session = earlier[-1].stem
            with open(earlier[-1], newline="") as f:
                for r in csv.DictReader(f, delimiter=";"):
                    if str(r.get("trial")) == str(index):
                        order = r.get("position") if order is None else order
                        cond = cond or r.get("condition")
    return {"participant": participant or (f"P{num:02d}" if num else "unknown"), "session": session,
            "trial": trial_dir.name, "order": "" if order is None else order,
            "condition": condition or cond or ""}


def trial_line(tracks, cfg, role, line=None, across=None, width=WIDTH_M):
    """The crossing line: the two points given; else from the participant's start across `across` (compass
    degrees), by default the heading it was spawned with (facing the street) in the trial's config."""
    if line is not None:
        return Line(line[:2], line[2:])
    if across is None:
        part = next((p for p in cfg.get("participants") or [] if p.get("role") == role), {})
        across = (part.get("spawn") or {}).get("heading")
    if across is None:
        raise ValueError("no crossing line: give --line or --across (the config has no spawn heading)")
    ped = next((t for t in tracks.values() if t.role == role and not t.is_vehicle), None)
    if ped is None:
        raise ValueError(f"no walker with role {role!r} in frames.csv")
    return Line.from_heading((float(ped.x[0]), float(ped.y[0])), across, width)


def trial_gaps(trial_dir, line=None, across=None, width=WIDTH_M, role=None, decision="step", participant=None,
               condition=None, **kw):
    """One trial folder's rows of gaps.csv (COLUMNS)."""
    cfg = read_config(trial_dir)
    role = role or next((p.get("role") for p in cfg.get("participants") or [] if p.get("kind") == "pedestrian"),
                        "pedestrian")
    tracks = analysis.load_tracks(trial_dir)
    analysis.retime([], tracks)
    rows = offered_gaps(tracks, trial_line(tracks, cfg, role, line, across, width), role,
                        read_responses(trial_dir), decision, **kw)
    info = trial_info(trial_dir, cfg, participant, condition)
    return [{**info, **r} for r in rows]


# ---------------------------------------------------------------------------------------------- the critical gap

def _usable(rows, include_lags=False):
    """Decisions with a measured gap, as (participant, trial, gap, accepted); rows may come from a CSV file."""
    out = []
    for r in rows:
        if r.get("gap_s") in (None, "") or (not include_lags and int(r.get("is_lag") or 0)):
            continue
        out.append((str(r.get("participant", "")), str(r.get("trial", "")), float(r["gap_s"]), int(r["accepted"])))
    return out


def fit_logit(x, y, ridge=1e-3, iterations=50):
    """(intercept, slope per second) of logistic regression by Newton's method (IRLS). The small ridge term on the
    standardised gap keeps the answer finite when the data are perfectly separated."""
    x, y = np.asarray(x, float), np.asarray(y, float)
    mean, sd = x.mean(), x.std() or 1.0
    X = np.column_stack([np.ones_like(x), (x - mean) / sd])

    def loss(b):
        z = X @ b
        return float(np.sum(np.logaddexp(0.0, z) - y * z) + 0.5 * ridge * b @ b)

    b = np.zeros(2)
    best = loss(b)
    for _ in range(iterations):
        p = 0.5 * (1.0 + np.tanh(0.5 * (X @ b)))
        grad = X.T @ (p - y) + ridge * b
        hess = (X * (p * (1 - p))[:, None]).T @ X + ridge * np.eye(2)
        step = np.linalg.solve(hess, grad)
        for k in range(30):                       # halve an overshooting step
            trial = b - step * 0.5 ** k
            value = loss(trial)
            if value <= best:
                break
        else:
            break
        done = best - value < 1e-10
        b, best = trial, value
        if done:
            break
    return float(b[0] - b[1] * mean / sd), float(b[1] / sd)


def _gap_at(b0, b1, p):
    return (math.log(p / (1 - p)) - b0) / b1


def _logit(data, draws, seed):
    x = np.array([d[2] for d in data])
    y = np.array([d[3] for d in data])
    res = {"critical_gap_s": None, "ci_low_s": None, "ci_high_s": None, "gap_p25_s": None, "gap_p75_s": None,
           "slope_per_s": None, "separated": False, "bootstrap": "", "note": ""}
    if not len(x) or y.min() == y.max():
        res["note"] = "no estimate: needs both accepted and rejected gaps"
        return res
    res["separated"] = bool(x[y == 0].max() <= x[y == 1].min())
    b0, b1 = fit_logit(x, y)
    res["slope_per_s"] = b1
    if b1 <= 1e-6:
        res["note"] = "no estimate: acceptance does not rise with the gap"
        return res
    res.update(critical_gap_s=_gap_at(b0, b1, 0.5), gap_p25_s=_gap_at(b0, b1, P_LOW),
               gap_p75_s=_gap_at(b0, b1, P_HIGH))
    notes = []
    if res["separated"]:
        notes.append("data separated: the slope and the quartiles are set by the ridge term")
    if not x.min() <= res["critical_gap_s"] <= x.max():
        notes.append("outside the offered gaps (extrapolated)")
    # bootstrap over participants: one person's decisions are not independent; with one person, over trials
    unit, label = 0, "participants"
    if len({d[0] for d in data}) < 2:
        unit, label = 1, "trials"
    groups = {}
    for i, d in enumerate(data):
        groups.setdefault(d[:unit + 1], []).append(i)
    groups = [np.array(v) for _, v in sorted(groups.items())]
    if draws and len(groups) > 1:
        rng = np.random.default_rng(seed)
        got = []
        for _ in range(draws):
            idx = np.concatenate([groups[i] for i in rng.integers(0, len(groups), len(groups))])
            if y[idx].min() == y[idx].max():
                continue
            a, b = fit_logit(x[idx], y[idx])
            if b > 1e-6:
                got.append(_gap_at(a, b, 0.5))
        if got:
            res["ci_low_s"], res["ci_high_s"] = (float(v) for v in np.percentile(got, [2.5, 97.5]))
            res["bootstrap"] = f"{len(got)} of {draws} draws over {len(groups)} {label}"
            if label == "trials":
                notes.append("one participant: the interval is over trials")
    else:
        notes.append("no interval: needs at least two participants or trials")
    res["note"] = "; ".join(notes)
    return res


def raff(gaps, accepted):
    """Raff's critical gap: the t where the share of accepted gaps shorter than t equals the share of rejected gaps
    longer than t, interpolated linearly between the observed gaps (the middle of a stretch where they are equal)."""
    a = np.sort([g for g, y in zip(gaps, accepted) if y])
    r = np.sort([g for g, y in zip(gaps, accepted) if not y])
    if not len(a) or not len(r):
        return None
    t = np.unique(np.concatenate([a, r]))
    h = np.searchsorted(a, t, "left") / len(a) - (len(r) - np.searchsorted(r, t, "right")) / len(r)
    zero = np.flatnonzero(np.abs(h) < 1e-12)
    if len(zero):
        return float((t[zero[0]] + t[zero[-1]]) / 2)
    i = int(np.flatnonzero(h > 0)[0])
    if i == 0:
        return float(t[0])
    return float(t[i - 1] - h[i - 1] / (h[i] - h[i - 1]) * (t[i] - t[i - 1]))


def participant_measures(data):
    """Per participant: the largest rejected and smallest accepted gap, their midpoint, and how many rejected gaps
    were longer than the smallest accepted one (inconsistent choices)."""
    out = []
    for p in sorted({d[0] for d in data}):
        mine = [d for d in data if d[0] == p]
        acc = [d[2] for d in mine if d[3]]
        rej = [d[2] for d in mine if not d[3]]
        hi, lo = max(rej, default=None), min(acc, default=None)
        out.append({"participant": p, "decisions": len(mine), "accepted": len(acc), "largest_rejected_s": hi,
                    "smallest_accepted_s": lo, "midpoint_s": None if hi is None or lo is None else (hi + lo) / 2,
                    "inconsistent": 0 if lo is None else sum(g > lo for g in rej)})
    return out


def critical_gap(rows, method="logit", include_lags=False, draws=2000, seed=1):
    """Estimate from rows of gaps.csv (all conditions given are pooled). method: logit or raff (a dict with the
    CRITICAL_COLUMNS' values), or participants (a list, one dict per participant). Lags are left out unless
    include_lags."""
    data = _usable(rows, include_lags)
    if method == "participants":
        return participant_measures(data)
    if method not in ("logit", "raff"):
        raise ValueError(f"unknown method {method!r} (logit, raff or participants)")
    base = {"method": method, "decisions": len(data), "accepted": sum(d[3] for d in data),
            "participants": len({d[0] for d in data})}
    if method == "logit":
        return {**base, **_logit(data, draws, seed)}
    value = raff([d[2] for d in data], [d[3] for d in data])
    return {**base, "critical_gap_s": value,
            "note": "" if value is not None else "no estimate: needs both accepted and rejected gaps"}


# ---------------------------------------------------------------------------------------------- reporting

def _cell(v):
    return "" if v is None else f"{v:.3f}" if isinstance(v, (float, np.floating)) else v


def write_csv(path, columns, rows):
    with open(path, "w", newline="") as f:
        w = csv.writer(f, delimiter=";")
        w.writerow(columns)
        w.writerows([_cell(r.get(c)) for c in columns] for r in rows)


def conditions_of(rows):
    """[(label, rows)]: every decision pooled ("all"), then each condition when there is more than one."""
    names = sorted({str(r.get("condition") or "") for r in rows})
    out = [("all", rows)]
    if len(names) > 1:
        out += [(n or "none", [r for r in rows if str(r.get("condition") or "") == n]) for n in names]
    return out


def summary_text(critical, participants, trials, skipped, include_lags, practice=0):
    """summary.md: what was measured, in words, with the caveats a reader needs."""
    people = {p["participant"] for p in participants}
    lines = ["# Gap acceptance", "",
             f"{len(people)} participant(s), {trials} trial(s), {critical[0]['decisions'] if critical else 0} "
             f"decisions on gaps ({'lags included' if include_lags else 'lags left out'}).",
             f"practice trials left out: {practice}", ""]
    for c in critical:
        if c["method"] != "logit":
            continue
        r = next(x for x in critical if x["method"] == "raff" and x["condition"] == c["condition"])
        fmt = lambda v: "no estimate" if v is None else f"{v:.2f} s"   # noqa: E731
        ci = "" if c["ci_low_s"] is None else f" (95 % interval {c['ci_low_s']:.2f} to {c['ci_high_s']:.2f} s)"
        lines.append(f"- Condition {c['condition']}: {c['participants']} participant(s), {c['decisions']} decisions "
                     f"of which {c['accepted']} accepted. Critical gap by logistic regression "
                     f"{fmt(c['critical_gap_s'])}{ci}; by Raff's method {fmt(r['critical_gap_s'])}.")
        if c["note"]:
            lines.append(f"  Note: {c['note']}.")
        if c["decisions"] < FEW_DECISIONS:
            lines.append(f"  Warning: fewer than {FEW_DECISIONS} decisions, so this estimate is not reliable.")
    if "unknown" in people:
        lines += ["", "Warning: some trials name no participant (give --participant): they count as one person."]
    lines += ["", "The pooled estimates count every rejected gap, so people who wait longer weigh more than quick ones: "
              "when people differ much, expect a somewhat higher value than their average (see participants.csv)."]
    bad = sum(p["inconsistent"] for p in participants if p["condition"] == "all")
    lines += ["", f"Inconsistent choices (a rejected gap longer than an accepted one by the same person): {bad}."]
    if skipped:
        lines += ["", "Trials left out:"] + [f"- {name}: {why}" for name, why in skipped]
    return "\n".join(lines) + "\n"


def report(rows, out_dir, trials=0, skipped=(), include_lags=False, draws=2000, seed=1, practice=0):
    """Writes gaps.csv, critical_gap.csv, participants.csv and summary.md; returns (critical, participants)."""
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    critical, participants = [], []
    for label, sub in conditions_of(rows):
        for method in ("logit", "raff"):
            critical.append({"condition": label, **critical_gap(sub, method, include_lags, draws, seed)})
        participants += [{"condition": label, **p}
                         for p in critical_gap(sub, "participants", include_lags)]
    write_csv(out / "gaps.csv", COLUMNS, rows)
    write_csv(out / "critical_gap.csv", CRITICAL_COLUMNS, critical)
    write_csv(out / "participants.csv", PARTICIPANT_COLUMNS, participants)
    (out / "summary.md").write_text(summary_text(critical, participants, trials, skipped, include_lags, practice),
                                    encoding="utf-8")
    return critical, participants


# ---------------------------------------------------------------------------------------------- synthetic trials

def frame_columns():
    """logger.COLUMNS, read from the source (importing logger needs CARLA), so that synthetic logs cannot drift
    from the real format."""
    src = (Path(__file__).parent / "logger.py").read_text(encoding="utf-8")
    for node in ast.parse(src).body:
        if isinstance(node, ast.Assign) and any(getattr(t, "id", "") == "COLUMNS" for t in node.targets):
            return ast.literal_eval(node.value)
    raise RuntimeError("COLUMNS not found in logger.py")


SIM_CAR = "vehicle.tesla.model3"
SIM_LANE_M = 2.0                  # the lane centre, this far from the kerb
SIM_WALK = 1.4                    # m/s


def write_trial(trial_dir, arrivals, decision_s=None, speed_kmh=30.0, duration_s=None, step=0.02, study=None,
                role="pedestrian", plan=None):
    """One synthetic trial: cars driving east whose fronts reach x = 0 at `arrivals`, a pedestrian at the kerb
    (0, 0) facing south (+y) who passes the step threshold, and holds the button, at `decision_s` (None: never).
    Writes frames.csv, responses.csv and config.yaml as the host does (`plan`: the participant's trials)."""
    out = Path(trial_dir)
    out.mkdir(parents=True, exist_ok=True)
    cols = frame_columns()
    v = speed_kmh / 3.6
    half = analysis.dims(SIM_CAR)[0]
    if duration_s is None:
        duration_s = max(list(arrivals) + [decision_s or 0.0]) + 4.0
    start = None if decision_s is None else decision_s - THRESHOLD_M / SIM_WALK
    with open(out / "frames.csv", "w", newline="") as f, open(out / "responses.csv", "w", newline="") as rf:
        w = csv.writer(f, delimiter=";")
        w.writerow(cols)
        rw = csv.writer(rf, delimiter=";")
        rw.writerow(responses.COLUMNS)

        def row(k, aid, kind, who, type_id, x, y, yaw, vx, vy):
            r = dict.fromkeys(cols, "")
            r.update(timestamp=f"{k * step:.3f}", frame=1000 + k, actor_id=aid, kind=kind, role=who, type_id=type_id,
                     pos_x=f"{x:.3f}", pos_y=f"{y:.3f}", pos_z="0.000", rot_pitch="0.00", rot_yaw=f"{yaw:.2f}",
                     rot_roll="0.00", lat="0.0000000", lon="0.0000000", vel_x=f"{vx:.3f}", vel_y=f"{vy:.3f}",
                     vel_z="0.000", speed_kmh=f"{3.6 * math.hypot(vx, vy):.2f}")
            w.writerow([r[c] for c in cols])

        for k in range(int(round(duration_s / step)) + 1):
            t = k * step
            walked = 0.0 if start is None else min(7.0, max(0.0, (t - start) * SIM_WALK))
            row(k, 1, "participant", role, "walker.pedestrian.0001", 0.0, walked, 90.0, 0.0,
                SIM_WALK if 0.0 < walked < 7.0 else 0.0)
            for i, a in enumerate(arrivals):
                x = v * (t - a) - half
                if -80.0 <= x <= 40.0:
                    row(k, 100 + i, "car", "", SIM_CAR, x, SIM_LANE_M, 0.0, v, 0.0)
            pressed = int(decision_s is not None and t >= decision_s - 1e-9)
            rw.writerow(["", f"{t:.4f}", 1000 + k, pressed, f"{pressed:.3f}", pressed, "", role, 1000 + k, 0])
    (out / "config.yaml").write_text(yaml.safe_dump(
        {"name": "gap_simulation", "participants": [{"role": role, "kind": "pedestrian", "spawn": {"heading": 180}}],
         "trials": plan or [], "study": study or {}}, sort_keys=False), encoding="utf-8")


def simulate(out_dir, n=20, critical_s=4.5, spread_s=0.8, seed=1, trials=8, gaps_s=(2, 3, 4, 5, 6, 8),
             speed_kmh=30.0, noise_s=0.3):
    """Synthetic participants: each has a critical gap drawn from N(critical_s, spread_s) and accepts an offered
    gap with a logistic probability around it (scale noise_s). Each does one practice trial first and then `trials`
    trials. Returns the trial folders."""
    if n < 1 or trials < 1:
        raise ValueError("n and trials must be at least 1")
    _positive("critical_s", critical_s)
    rng = random.Random(seed)
    length = 2 * analysis.dims(SIM_CAR)[0]
    folders = []
    for p in range(1, n + 1):
        own = rng.gauss(critical_s, spread_s)
        plan = [{"_block": None}] + [{"_block": "simulated"}] * trials
        for k, entry in enumerate(plan):
            cars = gap_schedule(gaps_s, 2, speed_kmh, rng.randrange(10 ** 6), vehicle_length_m=length)
            arrivals = [c["arrival_s"] for c in cars]
            decision = None
            for prev, car in zip(cars, cars[1:]):
                z = (car["gap_s"] - own) / max(1e-3, noise_s)
                if rng.random() < 0.5 * (1 + math.tanh(z / 2)):
                    decision = prev["arrival_s"] + length / (speed_kmh / 3.6) + rng.uniform(0.25, 0.6)
                    arrivals = arrivals[:car["car"]]           # the log stops after the next car has passed
                    break
            folder = Path(out_dir) / f"20000101-{k:06d}_P{p:02d}_trial{k}"
            write_trial(folder, arrivals, decision, speed_kmh, max(arrivals[-1], (decision or 0) + 4.0) + 2.0,
                        study={"participant": p, "position": k, "index": k, "block": entry["_block"],
                               "condition": "simulated"}, plan=[dict(t) for t in plan])
            folders.append(folder)
    return folders
