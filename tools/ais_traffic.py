"""Generated ship traffic from the AIS recording (tools/ais_record.py): a traffic model fitted at a gate across a
waterway (tools/ais_stats.py's gates), then any number of fleets drawn from it, each a `ships.fleet` of ships sailed
by the MMG model (coupledcarla/ships.py, `route` entries) rather than replayed (tools/ais_tracks.py). As in AIS-based
port traffic simulation (Xiao, van Gelder & Ligteringen 2015; docs/rotterdam_port.md):

- arrivals at the gate: a Poisson process per direction whose rate follows the hour of day (crossings per hour of
  day over the hours of that hour the recording covers, shrunk towards the overall rate where the recording is thin),
  with a minimum headway between ships going the same way;
- each arrival takes a real crossing of the same direction at random (bootstrap): its look (hull preset), its speed at
  the gate and its path through the area (the AIS track, simplified to waypoints), so looks, speeds, lanes and the
  routes into the harbours keep their real shares and their real relations (a ferry keeps a ferry's path and speed).

    python tools/ais_traffic.py fit ais/hoek_van_holland --gate nieuwe_waterweg --from 2026-12-02T15:00:00Z \\
        --to 2026-12-09T14:41:47Z --water ~/port-twin/maasmond/water_5m.npz --out ais/traffic_nieuwe_waterweg.json \\
        [--figure docs/img/ais_traffic]
    python tools/ais_traffic.py fleet ais/traffic_nieuwe_waterweg.json --hour 14.5 --minutes 20 --seed 1 \\
        --bbox 51.96921 4.11479 51.98179 4.13521 --out ais/hoek_van_holland_traffic.yaml

A ship's track pieces (split at feed gaps by tools/ais_tracks.py) are joined again for its path where the chord
across the gap lies on navigable water (`--water`), so crossings inside a gap count too: the counts can be a little
higher than tools/ais_stats.py's. `fleet` clips each path to `--bbox` (the map's box: ship routes must lie in it),
keeping the part through the gate, sails it once with the MMG model (a path its hull cannot follow within max(40 m,
half a length) is left out) and times each ship so it crosses the gate at its drawn time: ships already under way at
trial time 0 start with `advance_s` (sailed that long before the trial), later ones with `start_s`; all are removed
at their path's end. The model holds real tracks, so it stays out of git (`ais/`), like the replays. The anonymous
feed is thinned: counts are a lower bound (`--scale` raises the rate), and a path still begins or ends inside the
area where the ship berthed there or a gap could not be bridged.
"""
import argparse
import json
import math
import random
import sys
from datetime import timedelta
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(1, str(Path(__file__).resolve().parents[1]))
import ais_stats as st    # noqa: E402
import ais_tracks as at   # noqa: E402
from coupledcarla import shipmodel as sm   # noqa: E402

KNOT = 0.514444
SIMPLIFY_M = 15.0          # waypoints: Douglas-Peucker tolerance
MIN_PATH_M = 600.0         # a crossing's path shorter than this (in the area) is not used
SOG_KN = (3.0, 22.0)       # speeds at the gate outside this are clipped (a slow fix pair, a jump)
PRIOR_H = 2.0              # hourly rates are shrunk towards the overall rate as if seen PRIOR_H more hours
HEADWAY_S = 120.0          # minimum time between two ships crossing the gate the same way
TILE_BBOX = [51.94, 4.02, 52.00, 4.16]
OFF_PATH_M = 40.0          # a path the hull cannot follow closer than max(this, half its length) is not used


# -- geometry ----------------------------------------------------------------------------------------------------

def _m(lat0):
    return 111320.0, 111320.0 * math.cos(math.radians(lat0))


def path_length(path):
    if len(path) < 2:
        return 0.0
    ky, kx = _m(path[0][0])
    return sum(math.hypot((b[0] - a[0]) * ky, (b[1] - a[1]) * kx) for a, b in zip(path, path[1:]))


def simplify(path, tol_m=SIMPLIFY_M, keep=()):
    """Douglas-Peucker on [[lat, lon], ...] in metres; indices in `keep` stay."""
    if len(path) < 3:
        return [list(p) for p in path]
    ky, kx = _m(path[0][0])
    xy = [(p[1] * kx, p[0] * ky) for p in path]
    keep_set = set(keep) | {0, len(path) - 1}

    def rec(i, j):
        (x0, y0), (x1, y1) = xy[i], xy[j]
        dx, dy = x1 - x0, y1 - y0
        d2 = dx * dx + dy * dy
        best, bi = -1.0, None
        for k in range(i + 1, j):
            x, y = xy[k]
            if d2 == 0:
                d = math.hypot(x - x0, y - y0)
            else:
                d = abs(dy * (x - x0) - dx * (y - y0)) / math.sqrt(d2)
            if k in keep_set:
                d = float("inf")
            if d > best:
                best, bi = d, k
        if bi is not None and best > tol_m:
            return rec(i, bi)[:-1] + rec(bi, j)
        return [i, j]

    return [list(path[k]) for k in rec(0, len(path) - 1)]


def _inside(p, bbox):
    return bbox[0] <= p[0] <= bbox[2] and bbox[1] <= p[1] <= bbox[3]


def _edge(a, b, bbox):
    """The point where segment a (inside) -> b (outside) leaves the box."""
    lo, hi = 0.0, 1.0
    for _ in range(40):
        mid = (lo + hi) / 2
        q = [a[0] + mid * (b[0] - a[0]), a[1] + mid * (b[1] - a[1])]
        lo, hi = (mid, hi) if _inside(q, bbox) else (lo, mid)
    return [a[0] + lo * (b[0] - a[0]), a[1] + lo * (b[1] - a[1])]


def clip_through(path, gate_at, bbox):
    """The part of a path ([[lat, lon], ...] with the gate crossing at index `gate_at`, a point on the path) that lies
    in the box and contains the gate crossing, cut at the box's edge; returns (path, new gate index) or None."""
    if not _inside(path[gate_at], bbox):
        return None
    i = gate_at
    while i > 0 and _inside(path[i - 1], bbox):
        i -= 1
    j = gate_at
    while j < len(path) - 1 and _inside(path[j + 1], bbox):
        j += 1
    out = [list(p) for p in path[i:j + 1]]
    g = gate_at - i
    if i > 0:
        out.insert(0, _edge(path[i], path[i - 1], bbox))
        g += 1
    if j < len(path) - 1:
        out.append(_edge(path[j], path[j + 1], bbox))
    return out, g


def sail(path, gate_at, hull_name, speed_kn, dt=1.0):
    """Sail a path with the MMG model as coupledcarla/ships.py does (start on the first leg at speed, the autopilot
    through the rest, reach half a length): (seconds to the gate point, seconds to the end, the largest distance
    off the path in m), or None if it never gets there."""
    hull = sm.preset(hull_name)
    lat0, lon0 = path[0]
    ky, kx = _m(lat0)
    pts = [((p[0] - lat0) * ky, (p[1] - lon0) * kx) for p in path]
    (n0, e0), (n1, e1) = pts[0], pts[1]
    ship = sm.Ship.at_speed(hull, speed_kn, x=n0, y=e0, psi=math.atan2(e1 - e0, n1 - n0))
    ship.autopilot = sm.Autopilot(waypoints=pts[1:], reach_m=0.5 * hull.lpp)
    gn, ge = pts[gate_at]
    if gate_at + 1 < len(pts):
        un, ue = pts[gate_at + 1][0] - gn, pts[gate_at + 1][1] - ge
    else:
        un, ue = gn - pts[gate_at - 1][0], ge - pts[gate_at - 1][1]
    t, t_gate, off = 0.0, None, 0.0
    limit = 3.0 * path_length(path) / max(speed_kn * KNOT, 0.5) + 120.0
    side = (n0 - gn) * un + (e0 - ge) * ue
    while not ship.autopilot.done:
        if t > limit:
            return None
        ship.step(dt)
        t += dt
        off = max(off, min(_seg_dist((ship.x, ship.y), a, b) for a, b in zip(pts, pts[1:])))
        now = (ship.x - gn) * un + (ship.y - ge) * ue
        if t_gate is None and (now >= 0) != (side >= 0):
            t_gate = t - dt * now / (now - side) if now != side else t
        side = now
    return (t_gate if t_gate is not None else 0.0), t, off


def _seg_dist(p, a, b):
    (x, y), (x0, y0), (x1, y1) = p, a, b
    dx, dy = x1 - x0, y1 - y0
    d2 = dx * dx + dy * dy
    f = 0.0 if d2 == 0 else max(0.0, min(1.0, ((x - x0) * dx + (y - y0) * dy) / d2))
    return math.hypot(x - x0 - f * dx, y - y0 - f * dy)


# -- fitting -----------------------------------------------------------------------------------------------------

def passages(ts, gate, t0):
    """Every gate crossing with its path: the track's positions with the crossing point inserted (index `gate_at`)."""
    out = []
    for s in ts:
        tr = s["track"]
        for i, f, direction, along, sog in st.gate_passes(tr, gate):
            a, b = tr[i], tr[i + 1]
            t = a[0] + f * (b[0] - a[0])
            cross = [a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2])]
            raw = [[p[1], p[2]] for p in tr[:i + 1]] + [cross] + [[p[1], p[2]] for p in tr[i + 1:]]
            path = simplify(raw, keep=(i + 1,))
            g = next(k for k, p in enumerate(path) if p == cross)
            out.append({"time": (t0 + timedelta(seconds=t)).isoformat(), "direction": direction, "hull": s["hull"],
                        "length": s.get("length"), "type": s.get("type"), "sog_kn": round(sog, 2),
                        "lateral_m": round(along, 1), "path": [[round(p[0], 6), round(p[1], 6)] for p in path],
                        "gate_at": g})
    out.sort(key=lambda c: c["time"])
    return out


def hour_exposure(t0, t1):
    """Hours of each hour of day (UTC) between t0 and t1."""
    exp = [0.0] * 24
    t = t0
    while t < t1:
        nxt = min(t1, (t.replace(minute=0, second=0, microsecond=0) + timedelta(hours=1)))
        exp[t.hour] += (nxt - t).total_seconds() / 3600
        t = nxt
    return exp


def hourly_rates(times, t0, t1, prior_h=PRIOR_H):
    """Crossings per hour for each hour of day (UTC), shrunk towards the overall rate: (n_h + prior_h * mean) /
    (exposure_h + prior_h)."""
    exp = hour_exposure(t0, t1)
    n = [0] * 24
    for t in times:
        n[t.hour] += 1
    mean = len(times) / max(sum(exp), 1e-9)
    return [round((n[h] + prior_h * mean) / (exp[h] + prior_h), 4) for h in range(24)], [round(e, 3) for e in exp], n


def fit(ts, gate_name, t0, t1):
    from datetime import datetime
    gate = st.GATES[gate_name]
    ps = passages(ts, gate, t0)
    model = {"gate": gate_name, "gate_ends": gate, "from": t0.isoformat(), "to": t1.isoformat(),
             "hours": round((t1 - t0).total_seconds() / 3600, 2), "headway_s": HEADWAY_S, "directions": {},
             "credits": "AIS via Open Waters (aisstream.io, AISHub, volunteer receivers)"}
    for d in ("in", "out"):
        c = [p for p in ps if p["direction"] == d]
        rates, exp, n = hourly_rates([datetime.fromisoformat(p["time"]) for p in c], t0, t1)
        pool = [p for p in c if path_length(p["path"]) >= MIN_PATH_M]
        model["directions"][d] = {"crossings": len(c), "rate_per_hour_utc": rates, "exposure_h": exp,
                                  "crossings_by_hour_utc": n, "crossing_times": [p["time"] for p in c],
                                  "passages": pool}
    return model


# -- drawing a fleet -----------------------------------------------------------------------------------------------

def arrivals(rates, hour0, t_lo, t_hi, rng, scale=1.0, headway_s=HEADWAY_S):
    """Crossing times (s from trial start, which is hour `hour0` UTC as a float) of a Poisson process with the hourly
    rates (thinning), at least headway_s apart."""
    top = max(rates) * scale
    if top <= 0:
        return []
    out, t = [], t_lo
    while True:
        t += rng.expovariate(top / 3600.0)
        if t > t_hi:
            return out
        h = int(math.floor(hour0 + t / 3600.0)) % 24
        if rng.random() * top <= rates[h] * scale:
            if out and t - out[-1] < headway_s:
                t = out[-1] + headway_s
                if t > t_hi:
                    return out
            out.append(t)


def fleet(model, hour0, duration_s, seed=0, bbox=None, scale=1.0, directions=("in", "out")):
    """Draw a fleet: [{id, hull, speed_kn, route, start_s | advance_s, at_end}], sorted by when it appears."""
    rng = random.Random(seed)
    bbox = bbox or TILE_BBOX
    ships = []
    for d in directions:
        dm = model["directions"].get(d) or {}
        pool = []
        for p in dm.get("passages", []):
            c = clip_through(p["path"], p["gate_at"], bbox)
            if not c or path_length(c[0]) < 2 * SIMPLIFY_M:
                continue
            sog = min(max(p["sog_kn"], SOG_KN[0]), min(SOG_KN[1], 1.15 * sm.preset(p["hull"]).service_speed_kn))
            sailed = sail(c[0], c[1], p["hull"], sog)          # the MMG ship on this path: when at the gate, the end
            if sailed is None or sailed[2] > max(OFF_PATH_M, 0.5 * sm.preset(p["hull"]).lpp):
                continue                                         # this hull cannot follow it (a tug's tight turns)
            pool.append((p, c[0], sailed[0], sailed[1], sog * KNOT))
        if not pool:
            continue
        lead = max(tg for _, _, tg, _, _ in pool)
        tail = max(te - tg for _, _, tg, te, _ in pool)
        for tc in arrivals(dm["rate_per_hour_utc"], hour0, -tail, duration_s + lead, rng, scale,
                           model.get("headway_s", HEADWAY_S)):
            p, path, t_gate, t_path, v = pool[rng.randrange(len(pool))]
            t_start, t_end = tc - t_gate, tc - t_gate + t_path
            if t_end <= 0 or t_start >= duration_s:
                continue                                            # not on the map during the trial
            e = {"hull": p["hull"], "speed_kn": round(v / KNOT, 1), "route": path, "at_end": "remove",
                 "_cross_s": round(tc, 1), "_direction": d}
            if t_start < 0:
                e["start_s"], e["advance_s"] = 0.0, round(-t_start, 1)
            else:
                e["start_s"] = round(t_start, 1)
            ships.append(e)
    ships.sort(key=lambda e: (e["start_s"], -e.get("advance_s", 0.0)))
    for k, e in enumerate(ships):
        e["id"] = f"{e['_direction']}{k:02d}_{e['hull']}"
    return ships


def public(entry):
    """A fleet entry without the generator's own fields."""
    keys = ("id", "hull", "speed_kn", "start_s", "advance_s", "at_end", "route")
    return {k: entry[k] for k in keys if k in entry}


# -- figure -------------------------------------------------------------------------------------------------------

def figure(model, out_base, days=200, seed=0, title=None):
    """Observed vs generated: crossings per hour of day (observed counts over exposure; generated: the mean of `days`
    simulated days), the time between ships, and the paths of the pool."""
    import plotly.graph_objects as go
    from plotly.subplots import make_subplots
    cols = {"in": "#2b7bba", "out": "#e8590c"}
    fig = make_subplots(rows=1, cols=3, horizontal_spacing=0.07, column_widths=[0.36, 0.28, 0.36],
                        subplot_titles=("Crossings per hour by hour of day (UTC)", "Minutes between ships, same way",
                                        "Paths the generator draws from"))
    rng = random.Random(seed)
    for d in ("in", "out"):
        dm = model["directions"][d]
        exp, n = dm["exposure_h"], dm["crossings_by_hour_utc"]
        obs = [n[h] / exp[h] if exp[h] > 0 else None for h in range(24)]
        gen = [0] * 24
        gaps_gen = []
        for _ in range(days):
            ts = arrivals(dm["rate_per_hour_utc"], 0.0, 0.0, 86400.0, rng, 1.0, model.get("headway_s", HEADWAY_S))
            for t in ts:
                gen[int(t // 3600) % 24] += 1
            gaps_gen += [(b - a) / 60 for a, b in zip(ts, ts[1:])]
        fig.add_trace(go.Bar(x=list(range(24)), y=obs, name=f"{d}: observed ({dm['crossings']})", marker_color=cols[d],
                             opacity=0.55), row=1, col=1)
        fig.add_trace(go.Scatter(x=list(range(24)), y=[g / days for g in gen], name=f"{d}: generated ({days} days)",
                                 mode="lines+markers", line=dict(color=cols[d], width=2)), row=1, col=1)
        from datetime import datetime
        times = sorted(datetime.fromisoformat(t) for t in dm["crossing_times"])      # every crossing, not only the pool
        gaps = [(b - a).total_seconds() / 60 for a, b in zip(times, times[1:])]
        fig.add_trace(go.Histogram(x=gaps, xbins=dict(start=0, end=180, size=10), histnorm="probability",
                                   marker_color=cols[d], opacity=0.55, showlegend=False), row=1, col=2)
        fig.add_trace(go.Histogram(x=gaps_gen, xbins=dict(start=0, end=180, size=10), histnorm="probability",
                                   marker_color="rgba(0,0,0,0)", marker_line=dict(color=cols[d], width=1.5),
                                   showlegend=False), row=1, col=2)
        for p in dm["passages"]:
            fig.add_trace(go.Scattergl(x=[q[1] for q in p["path"]], y=[q[0] for q in p["path"]], mode="lines",
                                       line=dict(color=cols[d], width=1), opacity=0.35, showlegend=False,
                                       hovertext=f"{p['hull']} {p['sog_kn']} kn", hoverinfo="text"), row=1, col=3)
    (a, b) = model["gate_ends"]
    fig.add_trace(go.Scatter(x=[a[1], b[1]], y=[a[0], b[0]], mode="lines", line=dict(color="#111", width=3),
                             name="gate"), row=1, col=3)
    fig.update_yaxes(scaleanchor="x3", scaleratio=1 / math.cos(math.radians(a[0])), row=1, col=3)
    fig.update_layout(barmode="group", title=dict(text=title or "", x=0.01, font=dict(size=15)),
                      paper_bgcolor="#fcfcfb", plot_bgcolor="#fcfcfb", height=500, width=1500,
                      margin=dict(l=40, r=20, t=70, b=70), font=dict(family="Helvetica, Arial"),
                      legend=dict(orientation="h", x=0.0, y=-0.12))
    out = Path(out_base)
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.write_html(str(out) + ".html", include_plotlyjs=True, full_html=True)
    fig.write_image(str(out) + ".png", scale=1.5)
    print(f"wrote {out}.{{png,html}}")


# -- command line -------------------------------------------------------------------------------------------------

def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    f = sub.add_parser("fit", help="fit the traffic model at a gate from the recording")
    f.add_argument("folder")
    f.add_argument("--gate", choices=sorted(st.GATES), default="nieuwe_waterweg")
    f.add_argument("--from", dest="t_from", required=True)
    f.add_argument("--to", dest="t_to", required=True)
    f.add_argument("--bbox", nargs=4, type=float, default=TILE_BBOX, help="the area the paths come from")
    f.add_argument("--water", help="a tile's water layer (fixes on land dropped)")
    f.add_argument("--out", required=True)
    f.add_argument("--figure")
    g = sub.add_parser("fleet", help="draw a fleet from a fitted model")
    g.add_argument("model")
    g.add_argument("--hour", type=float, required=True, help="trial start, hour of day in UTC (14.5 = 14:30)")
    g.add_argument("--minutes", type=float, required=True)
    g.add_argument("--seed", type=int, default=0)
    g.add_argument("--scale", type=float, default=1.0, help="times the fitted rate (the feed's counts are a floor)")
    g.add_argument("--bbox", nargs=4, type=float, help="the map's box (default: tile 1)")
    g.add_argument("--out", required=True)
    a = ap.parse_args(argv)
    if a.cmd == "fit":
        t0, t1 = at.parse_time(a.t_from), at.parse_time(a.t_to)
        on_water = at.water_test(a.water)
        ts = at.join_pieces(at.tracks(a.folder, t0, t1, a.bbox, 10.0, 2, on_water), on_water)
        model = fit(ts, a.gate, t0, t1)
        Path(a.out).parent.mkdir(parents=True, exist_ok=True)
        Path(a.out).write_text(json.dumps(model, indent=1))
        print(json.dumps({d: {"crossings": m["crossings"], "paths": len(m["passages"]),
                              "mean_per_hour": round(m["crossings"] / max(model["hours"], 1e-9), 2)}
                          for d, m in model["directions"].items()}))
        if a.figure:
            figure(model, a.figure, title=f"Generated ship traffic at the {a.gate.replace('_', ' ').title()} vs the "
                                          f"AIS recording, {t0:%Y-%m-%d %H:%M} to {t1:%Y-%m-%d %H:%M} UTC "
                                          f"({model['hours']:.0f} h; AIS via Open Waters: aisstream.io, AISHub, "
                                          "volunteers)")
        return 0
    import yaml
    model = json.loads(Path(a.model).read_text())
    ships = fleet(model, a.hour, a.minutes * 60, a.seed, a.bbox, a.scale)
    hh, mm = int(a.hour) % 24, int(round((a.hour % 1) * 60))
    head = (f"# Generated ship traffic (tools/ais_traffic.py, seed {a.seed}, scale {a.scale}) from the traffic model "
            f"{Path(a.model).name}\n# (gate {model['gate']}, AIS {model['from'][:16]} to {model['to'][:16]} UTC): "
            f"{a.minutes:g} minutes from {hh:02d}:{mm:02d} UTC, {len(ships)} ships.\n"
            "# AIS via Open Waters (aisstream.io, AISHub, volunteer receivers).\n")
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    Path(a.out).write_text(head + yaml.safe_dump({"ships": {"fleet": [public(e) for e in ships]}},
                                                 sort_keys=False, default_flow_style=None, width=120))
    by = {}
    for e in ships:
        by[e["hull"]] = by.get(e["hull"], 0) + 1
    print(f"wrote {a.out}: {len(ships)} ships ({', '.join(f'{k} {v}' for k, v in sorted(by.items()))}); "
          f"{sum(1 for e in ships if 'advance_s' in e)} under way at the start")
    return 0


if __name__ == "__main__":
    sys.exit(main())
