"""Declared signal programmes: a junction's real stage sequence and timings, from public sources.

signalplan.py designs a programme for every signalised junction from its conflicts (stages, ambers, all-reds,
cycle), and pedsignals.py adds a scramble junction's all-pedestrian phase at the end. Where the real programme is
known (a published plan, a measurement, a city's data sheet), a place can declare it instead, per junction:

    {"id": ..., "at": [lat, lon], "reach_m": 40, "pedestrians": "scramble",
     "approaches": {"W": {"bearing": 278}, "E": {"bearing": 95}, ...},
     "stages": [{"name": "pedestrians", "walk_s": 37, "flash_s": 10, "clear_s": 4},
                {"name": "east-west", "green": {"W": ["s", "l"], "E": "all"}, "yield": {"W": ["r"]},
                 "green_s": 44, "amber_s": 3, "all_red_s": 3}, ...],
     "offset_s": 0, "sources": [...]}

in coupledcarla/data/signal_programmes.json (shipped: Shibuya's scramble) or maps/<map>/signal_programmes.json (the
map's own; same id replaces a shipped one). It replaces the designed programme of the controller whose signalised
nodes lie within reach_m of `at`:

- every vehicle link of the controller entering the junction is put on the declared approach whose bearing (the side
  the road comes from, degrees from north) is nearest the start of its incoming lane seen from the junction's centre
  (within tol_deg, default 45), and its turn read from SUMO's link direction (s, l, r, u for a turnaround);
- a vehicle stage is green for the links its "green" lists ('G') and those of "yield" ('g': they go when clear),
  then amber_s amber, then all_red_s all red; links of a multi-node junction's inner stop lines follow the streams
  that feed them and stay green through the amber and all-red (vehicles inside leave);
- a pedestrian stage (walk_s) is three phases with every vehicle link red: "walk" (walk_s), "walk-flash" (flash_s:
  the flashing green, nobody may start) and "walk-clear" (clear_s): pedsignals reads these names, so the crowd's
  walkers (scramble.py) and the pedestrian heads (signals.py) show and do exactly what the programme says;
- links that no stage serves stay red (listed in the log).

A declaration that does not fit the junction (an approach with no link, a link on no approach, a stage that names an
unknown approach) is not used: the designed programme runs and the log says why.
"""
import hashlib
import json
import math
from pathlib import Path

DATA = Path(__file__).resolve().parent / "data" / "signal_programmes.json"
WALK, FLASH, CLEAR = "walk", "walk-flash", "walk-clear"
PED_PHASES = {WALK: "walk", FLASH: "flash", CLEAR: "clear"}     # phase name -> scramble.stage() name
MOVES = {"s": "s", "l": "l", "L": "l", "r": "r", "R": "r", "t": "u"}
TOL_DEG = 45.0
NEAR_START_M = 12.0       # an incoming lane that starts this close to the centre: its direction of travel instead


def _read(path):
    try:
        data = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return []
    progs = data.get("programmes", data) if isinstance(data, dict) else data
    return [p for p in progs if isinstance(p, dict) and p.get("id") and p.get("at") and p.get("stages")]


def load(map_dir=None, cfg=None):
    """The declared programmes for a map: the shipped ones, then the map's own signal_programmes.json and any files
    in traffic.signal_programmes (a later one with the same id wins); [] when traffic.signal_programmes is false."""
    want = ((cfg or {}).get("traffic") or {}).get("signal_programmes", "auto")
    if want in (False, "off", "false", None):
        return []
    files = [DATA]
    if map_dir is not None:
        files.append(Path(map_dir) / "signal_programmes.json")
    if isinstance(want, str) and want not in ("auto", "on", "true"):
        want = [want]
    if isinstance(want, (list, tuple)):
        root = Path((cfg or {}).get("_root") or ".")
        files += [Path(f) if Path(f).is_absolute() else root / f for f in want]
    by_id = {}
    for f in files:
        for p in _read(f):
            by_id[p["id"]] = p
    return list(by_id.values())


def inside(decls, bbox, margin=0.002):
    """The declarations whose junction lies in the map's bbox (s, w, n, e; all of them without a bbox)."""
    if not bbox:
        return list(decls)
    return [d for d in decls if len(d.get("at") or ()) == 2 and bbox[0] - margin <= d["at"][0] <= bbox[2] + margin
            and bbox[1] - margin <= d["at"][1] <= bbox[3] + margin]


def key(decls):
    """A short hash of the declarations (cache keys of the nets that carry them)."""
    raw = json.dumps(sorted(decls, key=lambda d: d["id"]), sort_keys=True, ensure_ascii=False)
    return hashlib.sha1(raw.encode()).hexdigest()[:10]


def problems(decl):
    """What is wrong with a declaration as written (no junction needed): [] when it is usable."""
    out = []
    apps = decl.get("approaches") or {}
    if not apps:
        out.append("no approaches")
    for name, a in apps.items():
        if not isinstance(a, dict) or not isinstance(a.get("bearing"), (int, float)):
            out.append(f"approach {name}: no bearing")
    if len(decl.get("at") or ()) != 2:
        out.append("'at' is not [lat, lon]")
    for i, st in enumerate(decl.get("stages") or []):
        if "walk_s" in st:
            for k in ("walk_s", "flash_s", "clear_s"):
                if not isinstance(st.get(k, 0), (int, float)) or st.get(k, 0) < 0:
                    out.append(f"stage {i}: {k} must be a number >= 0")
            continue
        if not isinstance(st.get("green_s"), (int, float)) or st["green_s"] <= 0:
            out.append(f"stage {i}: no green_s")
        for part in ("green", "yield"):
            for a, mv in (st.get(part) or {}).items():
                if a not in apps:
                    out.append(f"stage {i}: {part} names approach {a!r}, which is not declared")
                if mv != "all" and not (isinstance(mv, list) and set(mv) <= {"s", "l", "r", "u"}):
                    out.append(f"stage {i}: {part} {a}: moves must be 'all' or a list of s, l, r, u")
        if not st.get("green") and not st.get("yield"):
            out.append(f"stage {i}: no green and no walk")
    if not decl.get("stages"):
        out.append("no stages")
    return out


def at_xy(decls, xy_of):
    """[(declaration, (x, y) in the net)] for the usable declarations (xy_of(lat, lon))."""
    out = []
    for d in decls:
        if problems(d):
            continue
        try:
            out.append((d, tuple(xy_of(float(d["at"][0]), float(d["at"][1])))))
        except Exception:  # noqa: BLE001 - outside the projection: not this map's
            continue
    return out


def match(nodes, node_xy, decls_xy):
    """(declaration, (x, y)) for a controller of these nodes ({node: (x, y)}), or None: the nearest declaration
    with one of the nodes within its reach_m."""
    best = None
    for d, (x, y) in decls_xy:
        reach = float(d.get("reach_m", 40.0))
        dist = min((math.hypot(node_xy[n][0] - x, node_xy[n][1] - y) for n in nodes if n in node_xy), default=1e9)
        if dist <= reach and (best is None or dist < best[0]):
            best = (dist, d, (x, y))
    return (best[1], best[2]) if best else None


def _bearing(x0, y0, x1, y1):
    return math.degrees(math.atan2(x1 - x0, y1 - y0)) % 360.0


def _diff(a, b):
    return abs((a - b + 180.0) % 360.0 - 180.0)


def approach_bearing(link, net, centre):
    """Where a link's traffic comes from, seen from the junction's centre (deg from north): the start of its incoming
    lane, or (a lane starting within NEAR_START_M) the reverse of its direction of travel."""
    shp = (net.lanes.get(link["from"]) or {}).get("shape") or []
    if shp and math.hypot(shp[0][0] - centre[0], shp[0][1] - centre[1]) > NEAR_START_M:
        return _bearing(centre[0], centre[1], shp[0][0], shp[0][1])
    return (float(link.get("bearing", 0.0)) + 180.0) % 360.0


def assign(links, decl, net, centre, inner=()):
    """({k: (approach, move)} for the entering links, [problems])."""
    apps = decl["approaches"]
    tol = float(decl.get("tol_deg", TOL_DEG))
    out, bad = {}, []
    for lk in links:
        if lk["k"] in inner:
            continue
        b = approach_bearing(lk, net, centre)
        name, d = min(((a, _diff(b, float(v["bearing"]))) for a, v in apps.items()), key=lambda t: t[1])
        if d > tol:
            bad.append(f"link {lk['k']} ({lk['from']} -> {lk['to']}) comes from {b:.0f} deg: no declared approach "
                       f"within {tol:g} deg")
            continue
        out[lk["k"]] = (name, MOVES.get(lk.get("dir") or "s", "s"))
    used = {a for a, _ in out.values()}
    for a in apps:
        if a not in used:
            bad.append(f"approach {a} ({apps[a].get('road', '')}) has no link in the junction")
    return out, bad


def _serves(spec, app, move):
    mv = (spec or {}).get(app)
    return mv is not None and (mv == "all" or move in mv)


def build(prog, decl, net, centre, log=print):
    """The controller programme `prog` (signalplan.design: links in link-index order) running the declared stages,
    or None (with the reason in the log) when the declaration does not fit the junction."""
    from . import signalplan as SP
    bad = problems(decl)
    links = prog.get("links") or []
    if bad or not links:
        log(f"signal programme {decl.get('id')}: not used ({'; '.join(bad) or 'no links'})")
        return None
    ahead = SP.links_ahead(net, links)
    fed_by = {}
    for k, ks in ahead.items():
        for k2 in ks:
            fed_by.setdefault(k2, set()).add(k)
    inner = {lk["k"] for lk in links if lk.get("internal_from")} | set(fed_by)
    where, bad = assign(links, decl, net, centre, inner)
    if bad:
        log(f"signal programme {decl['id']}: not used at {prog['id']} ({'; '.join(bad[:4])}"
            + (f"; {len(bad) - 4} more" if len(bad) > 4 else "") + ")")
        return None
    n = len(links)
    phases, served, stage_names = [], set(), []

    def inner_of(states):
        """Inner links green where a link feeding them is: 'G' behind a 'G', else 'g' (repeated: chains)."""
        st = list(states)
        for _ in range(4):
            for k in sorted(inner):
                feed = [st[f] for f in fed_by.get(k, ()) if st[f] in "Gg"]
                if feed and st[k] not in "G":
                    st[k] = "G" if "G" in feed else "g"
        return st
    for st in decl["stages"]:
        stage_names.append(st.get("name") or "stage")
        if "walk_s" in st:
            for name, dur in ((WALK, st.get("walk_s", 0)), (FLASH, st.get("flash_s", 0)), (CLEAR, st.get("clear_s", 0))):
                if dur > 0:
                    phases.append({"duration": float(dur), "state": "r" * n, "name": name})
            continue
        green = ["r"] * n
        for k, (app, move) in where.items():
            if _serves(st.get("green"), app, move):
                green[k] = "G"
            elif _serves(st.get("yield"), app, move):
                green[k] = "g"
        served |= {k for k in range(n) if green[k] in "Gg"}
        green = inner_of(green)
        label = st.get("name") or "stage"
        phases.append({"duration": float(st["green_s"]), "state": "".join(green), "name": label})
        amber = ["y" if (c in "Gg" and k not in inner) else c for k, c in enumerate(green)]
        if st.get("amber_s", 0) > 0:
            phases.append({"duration": float(st["amber_s"]), "state": "".join(amber), "name": "amber"})
        red = ["r" if (c in "Ggy" and k not in inner) else c for k, c in enumerate(amber)]
        if st.get("all_red_s", 0) > 0:
            phases.append({"duration": float(st["all_red_s"]), "state": "".join(red), "name": "all-red"})
    never = [k for k in range(n) if k not in served and k not in inner]
    if never:
        log(f"signal programme {decl['id']}: links never green at {prog['id']}: "
            + ", ".join(f"{links[k]['from']}->{links[k]['to']}" for k in never))
    cycle = round(sum(p["duration"] for p in phases), 1)
    log(f"signal programme {decl['id']} at {prog['id']}: " + " | ".join(stage_names)
        + f", cycle {cycle:g} s (declared, {len(where)} entering links on {len(decl['approaches'])} approaches)")
    return {**prog, "type": "static", "offset": float(decl.get("offset_s", 0.0)), "cycle": cycle,
            "max_cycle": cycle, "declared": decl["id"], "stages": stage_names,
            "phases": [{**p, "minDur": None, "maxDur": None} for p in phases]}


def apply(progs, net, decls_xy, node_xy, log=print):
    """Replace, in place, the programme of the controller each declaration belongs to (the one with a node nearest
    its junction, within reach_m: one controller per declaration); returns the ids replaced."""
    done = []
    for d, xy in decls_xy or ():
        best = None
        for i, p in enumerate(progs):
            m = match(p.get("nodes") or [], node_xy, [(d, xy)])
            if m is None:
                continue
            dist = min(math.hypot(node_xy[n][0] - xy[0], node_xy[n][1] - xy[1]) for n in p["nodes"] if n in node_xy)
            if best is None or dist < best[0]:
                best = (dist, i)
        if best is None:
            continue
        p = progs[best[1]]
        if p.get("declared"):
            continue
        q = build(p, d, net, xy, log)
        if q is not None:
            progs[best[1]] = q
            done.append(p["id"])
    return done


# --- what the pedestrians see ------------------------------------------------------------------------------------

def _ph(p):
    """(duration, state, name) of a phase given as a tuple or a dict."""
    if isinstance(p, dict):
        return float(p["duration"]), p["state"], p.get("name") or ""
    return float(p[0]), p[1], (p[2] if len(p) > 2 else "") or ""


def ped_timing(phases):
    """{lead_s, walk_s, flash_s, clear_s, cycle_s} of a programme with declared pedestrian phases (walk,
    walk-flash, walk-clear), or None: lead is the all-red just before the walk."""
    ph = [_ph(p) for p in phases or ()]
    names = [n for _, _, n in ph]
    if WALK not in names:
        return None
    i = names.index(WALK)
    lead, j = 0.0, i
    for _ in range(len(ph) - 1):
        j = (j - 1) % len(ph)
        d, st, n = ph[j]
        if n in PED_PHASES or not all(c in "rR" for c in st):
            break
        lead += d
    return {"lead_s": lead, "walk_s": sum(d for d, _, n in ph if n == WALK),
            "flash_s": sum(d for d, _, n in ph if n == FLASH), "clear_s": sum(d for d, _, n in ph if n == CLEAR),
            "cycle_s": sum(d for d, _, _ in ph)}
