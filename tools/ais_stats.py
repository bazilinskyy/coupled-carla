"""Traffic statistics from the AIS recording (tools/ais_record.py) at a gate line across a waterway: every crossing
with its direction, time, the ship's look and length, its speed and where in the channel it crossed, the input for
generated traffic (Xiao, van Gelder & Ligteringen 2015: AIS-based traffic per route; docs/rotterdam_port.md).

    python tools/ais_stats.py ais/hoek_van_holland --gate nieuwe_waterweg --from 2026-12-02T15:00:00Z \\
        --to 2026-12-09T14:41:47Z --out ais/stats_nieuwe_waterweg.json --figure docs/img/ais_stats

A crossing is a ship's track (tools/ais_tracks.py: thinned, bad jumps dropped, split at gaps; with `--water` the
pieces joined again where the chord across a gap lies on navigable water) passing the gate's segment between two
fixes; its time, speed and lateral position are interpolated there. Directions: `in` towards
the port (east), `out` to sea. Writes the crossings and per direction: crossings per hour of day, the share by look
(hull preset) and length, speed over ground (median and quartiles), the lateral position across the gate (metres
from the gate's first end) and the time between ships. The anonymous feed is thinned, so a ship that passes in a
gap between fixes far from the gate can be missed (without `--water` most such gaps are): counts are a lower bound.
"""
import argparse
import json
import math
import sys
from datetime import timedelta
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import ais_tracks as at   # noqa: E402

GATES = {   # (first end (lat, lon), second end), across the channel; `in` = crossing towards the port
    "nieuwe_waterweg": ((51.9772, 4.1250), (51.9705, 4.1250)),     # at Hoek van Holland, north bank to the south dam
    "calandkanaal": ((51.9655, 4.0950), (51.9590, 4.0950)),       # the canal's mouth (Europoort)
    # the port's fairways in the corridor recording (tools/ais_record.py --corridor rotterdam_port), 2026-12-14: placed
    # across the channel where the recorded tracks pass, the banks from the tile's water layer where it covers them
    "maassluis": ((51.9150, 4.2500), (51.9087, 4.2500)),          # the Nieuwe Waterweg at Maassluis (tile 2's banks;
                                                                   # the moored ships of its harbour to the north kept out)
    "vlaardingen": ((51.8985, 4.3400), (51.8890, 4.3400)),        # the Nieuwe Maas at Vlaardingen
    "beerkanaal": ((51.9500, 4.0920), (51.9500, 4.0580)),         # the Beerkanaal (Europoort), east end first: `in` =
                                                                   # southwards, into the port
}
PLACES = {"nieuwe_waterweg": "the Nieuwe Waterweg at Hoek van Holland", "calandkanaal": "the Calandkanaal",
          "maassluis": "the Nieuwe Waterweg at Maassluis", "vlaardingen": "the Nieuwe Maas at Vlaardingen",
          "beerkanaal": "the Beerkanaal"}


def _xy(lat, lon, lat0):
    return lon * 111320.0 * math.cos(math.radians(lat0)), lat * 111320.0


def gate_frame(gate):
    """A gate's local frame: its first end (x, y in m), unit vectors along it and normal to it (+ = east for a
    north-south gate), its length and reference latitude."""
    (alat, alon), (blat, blon) = gate
    lat0 = (alat + blat) / 2
    ax, ay = _xy(alat, alon, lat0)
    bx, by = _xy(blat, blon, lat0)
    gx, gy = bx - ax, by - ay
    glen = math.hypot(gx, gy)
    return (ax, ay), (gx / glen, gy / glen), (-gy / glen, gx / glen), glen, lat0


def gate_passes(track, gate):
    """Where a track ([[t, lat, lon, ...], ...]) passes a gate's segment: (fix index i, fraction f between fix i and
    i + 1, direction "in"/"out", metres along the gate from its first end, speed over ground in kn)."""
    (ax, ay), (ux, uy), (nx, ny), glen, lat0 = gate_frame(gate)
    for i, (a, b) in enumerate(zip(track, track[1:])):
        pa, pb = _xy(a[1], a[2], lat0), _xy(b[1], b[2], lat0)
        da = (pa[0] - ax) * nx + (pa[1] - ay) * ny
        db = (pb[0] - ax) * nx + (pb[1] - ay) * ny
        if da == db or (da > 0) == (db > 0):
            continue
        f = da / (da - db)
        px, py = pa[0] + f * (pb[0] - pa[0]), pa[1] + f * (pb[1] - pa[1])
        along = (px - ax) * ux + (py - ay) * uy
        if not 0 <= along <= glen:
            continue
        dt = b[0] - a[0]
        sog = math.hypot(pb[0] - pa[0], pb[1] - pa[1]) / max(dt, 1e-3) / 0.514444
        yield i, f, "in" if db > da else "out", along, sog


def crossings(ts, gate, t0):
    out = []
    for s in ts:
        tr = s["track"]
        for i, f, direction, along, sog in gate_passes(tr, gate):
            t = tr[i][0] + f * (tr[i + 1][0] - tr[i][0])
            out.append({"time": (t0 + timedelta(seconds=t)).isoformat(), "mmsi": s["mmsi"], "name": s["name"],
                        "hull": s["hull"], "length": s.get("length"), "type": s.get("type"),
                        "direction": direction, "sog_kn": round(sog, 2), "lateral_m": round(along, 1)})
    out.sort(key=lambda c: c["time"])
    return out


def _quart(v):
    v = sorted(v)
    if not v:
        return None
    q = lambda p: v[min(len(v) - 1, int(p * (len(v) - 1) + 0.5))]   # noqa: E731
    return {"n": len(v), "q1": round(q(0.25), 2), "median": round(q(0.5), 2), "q3": round(q(0.75), 2)}


def summarise(cx, hours):
    from datetime import datetime
    out = {}
    for d in ("in", "out"):
        c = [x for x in cx if x["direction"] == d]
        by_hour = [0] * 24
        for x in c:
            by_hour[datetime.fromisoformat(x["time"]).hour] += 1
        times = sorted(datetime.fromisoformat(x["time"]) for x in c)
        gaps = [(b - a).total_seconds() / 60 for a, b in zip(times, times[1:])]
        looks = {}
        for x in c:
            looks[x["hull"]] = looks.get(x["hull"], 0) + 1
        out[d] = {"crossings": len(c), "per_hour_mean": round(len(c) / max(hours, 1e-6), 2),
                  "by_hour_utc": by_hour, "looks": dict(sorted(looks.items(), key=lambda kv: -kv[1])),
                  "length_m": _quart([x["length"] for x in c if x["length"]]),
                  "sog_kn": _quart([x["sog_kn"] for x in c]), "lateral_m": _quart([x["lateral_m"] for x in c]),
                  "minutes_between": _quart(gaps), "ships": len({x["mmsi"] for x in c}),
                  "sog_kn_by_look": {h: _quart([x["sog_kn"] for x in c if x["hull"] == h])["median"] for h in looks}}
    out["ships"] = len({x["mmsi"] for x in cx})
    return out


def figure(cx, summary, gate_name, glen, out_base, title):
    import plotly.graph_objects as go
    from plotly.subplots import make_subplots
    fig = make_subplots(rows=1, cols=3, subplot_titles=("Crossings by hour of day (UTC)", "Where they cross (m from the north bank)",
                                                        "Speed over ground (kn) by look"), horizontal_spacing=0.07)
    cols = {"in": "#2b7bba", "out": "#e8590c"}
    for d in ("in", "out"):
        fig.add_trace(go.Bar(x=list(range(24)), y=summary[d]["by_hour_utc"], name=f"{d} ({summary[d]['crossings']})",
                             marker_color=cols[d]), row=1, col=1)
        fig.add_trace(go.Histogram(x=[x["lateral_m"] for x in cx if x["direction"] == d], xbins=dict(start=0, end=glen, size=25),
                                   marker_color=cols[d], opacity=0.7, showlegend=False), row=1, col=2)
    for d in ("in", "out"):
        fig.add_trace(go.Box(x=[x["hull"] for x in cx if x["direction"] == d], y=[x["sog_kn"] for x in cx if x["direction"] == d],
                             marker_color=cols[d], showlegend=False, boxpoints="all", jitter=0.4, pointpos=0), row=1, col=3)
    fig.update_layout(barmode="stack", boxmode="group", title=dict(text=title, x=0.01, font=dict(size=15)),
                      paper_bgcolor="#fcfcfb", plot_bgcolor="#fcfcfb", height=480, width=1500,
                      margin=dict(l=40, r=20, t=70, b=70), font=dict(family="Helvetica, Arial"),
                      legend=dict(orientation="h", x=0.0, y=-0.12))
    out = Path(out_base)
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.write_html(str(out) + ".html", include_plotlyjs=True, full_html=True)
    fig.write_image(str(out) + ".png", scale=1.5)
    print(f"wrote {out}.{{png,html}}")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("folder")
    ap.add_argument("--gate", choices=sorted(GATES), default="nieuwe_waterweg")
    ap.add_argument("--from", dest="t_from", required=True)
    ap.add_argument("--to", dest="t_to", required=True)
    ap.add_argument("--bbox", nargs=4, type=float, default=[51.955, 4.06, 51.995, 4.19])
    ap.add_argument("--water", help="a tile's water layer (fixes on land dropped)")
    ap.add_argument("--out", required=True)
    ap.add_argument("--figure")
    a = ap.parse_args(argv)
    t0, t1 = at.parse_time(a.t_from), at.parse_time(a.t_to)
    on_water = at.water_test(a.water)
    ts = at.join_pieces(at.tracks(a.folder, t0, t1, a.bbox, 10.0, 2, on_water), on_water)
    gate = GATES[a.gate]
    cx = crossings(ts, gate, t0)
    hours = (t1 - t0).total_seconds() / 3600
    summ = summarise(cx, hours)
    glen = gate_frame(gate)[3]
    doc = {"gate": a.gate, "gate_ends": gate, "gate_m": round(glen, 1), "from": t0.isoformat(), "to": t1.isoformat(),
           "hours": round(hours, 2), "summary": summ, "crossings": cx,
           "credits": "AIS via Open Waters (aisstream.io, AISHub, volunteer receivers)"}
    Path(a.out).write_text(json.dumps(doc, indent=1))
    print(json.dumps({"hours": round(hours, 1), "ships": summ["ships"],
                      **{d: {k: summ[d][k] for k in ("crossings", "ships", "per_hour_mean", "looks", "sog_kn",
                                                     "sog_kn_by_look", "lateral_m", "minutes_between")}
                         for d in ("in", "out")}}, indent=1))
    if a.figure:
        figure(cx, summ, a.gate, glen, a.figure, f"Ships crossing {PLACES.get(a.gate, a.gate)}, "
                                                  f"{t0:%Y-%m-%d %H:%M} to {t1:%Y-%m-%d %H:%M} UTC ({hours:.0f} h; "
                                                  "AIS via Open Waters: aisstream.io, AISHub, volunteers)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
