"""Real ships of the AIS recording (tools/ais_record.py) as a `ships.fleet` for replay: each ship seen in a time
window and a box becomes a fleet entry with its track, [[t_s, lat, lon, heading_deg, sog_kn], ...] in trial time
(t_s = 0 at the window's start), played by coupledcarla/ships.py's TrackPlayer as it happened.

    python tools/ais_tracks.py ~/port-twin/ais --start 2026-12-03T12:00:00Z --minutes 10 \\
        --bbox 51.955 4.06 51.995 4.19 --out experiments/hoek_van_holland_replay_fleet.yaml

Reads the recorder's day files (<UTC day>.jsonl.gz). Position reports (AIS messages 1-3, 18, 19 and 27) give the
fixes, with the time Open Waters received them (`time`, UTC); static messages (5, 24) the name, type and dimensions.
A ship needs --min-fixes fixes in the window and the box; fixes closer than --every-s seconds are thinned; a jump
faster than 40 kn between fixes is dropped (a bad position), and with --water (a tile's water layer) a fix with no
navigable water within 30 m; a gap of more than 120 s splits a track into pieces (each its own fleet entry: the ship
leaves and comes back rather than crossing land on a straight chord). Its look (`hull`) is the preset nearest its type and
length: passenger ships the ro-pax ferry (or the cruise ship from 250 m), tugs, pilot boats and port tenders the
tug, inland-sized ships (under 135 m and 12 m wide) the barge, tankers under 250 m the product tanker, the rest by
length: feeder (to 180 m), KCS (to 280 m), KVLCC2. There is no bulker mesh yet: bulk carriers look like the feeder
or KCS by length. Credits: every event
carries its source and licence (aisstream.io, AISHub, volunteer receivers via Open Waters); a figure or video made
from a replay credits them.
"""
import argparse
import gzip
import json
import math
import sys
from datetime import datetime, timedelta, timezone
from pathlib import Path

POSITION = {"PositionReport", "StandardClassBPositionReport", "ExtendedClassBPositionReport",
            "LongRangeAisBroadcastMessage", 1, 2, 3, 18, 19, 27}      # the recorder names them; AIS numbers them
STATIC = {"ShipStaticData", "StaticDataReport", 5, 24}
MAX_KN = 40.0


def parse_time(s):
    s = s.replace("Z", "+00:00")
    if "." in s:                                          # Open Waters writes nanoseconds: Python takes microseconds
        head, frac = s.split(".", 1)
        tz = ""
        for sep in ("+", "-"):
            if sep in frac:
                frac, tz = frac.split(sep, 1)
                tz = sep + tz
                break
        s = f"{head}.{frac[:6]}{tz}"
    return datetime.fromisoformat(s)


def body(e):
    """The decoded message as a flat dict (Open Waters nests it under `message`, sometimes one level deeper)."""
    m = e.get("message") or {}
    if isinstance(m, dict) and len(m) == 1 and isinstance(next(iter(m.values())), dict):
        m = next(iter(m.values()))
    return m


def pick_hull(ship_type, length, beam):
    """The preset whose look fits a real ship best (see the module's docstring)."""
    t = int(ship_type or 0)
    length, beam = float(length or 0), float(beam or 0)
    if 60 <= t <= 69:
        return "cruise" if length >= 250 else "ropax"
    if t in (31, 32, 52, 50, 53) or (0 < length <= 40):
        return "tug"
    if 0 < length < 135 and 0 < beam < 12:
        return "barge"
    if 80 <= t <= 89 and length < 250:
        return "tanker"
    if length <= 180:
        return "feeder"
    if length <= 280:
        return "kcs"
    return "kvlcc2"


def read_events(folder, t0, t1):
    days = sorted({(t0 + timedelta(days=k)).strftime("%Y-%m-%d") for k in range((t1 - t0).days + 2)})
    for day in days:
        p = Path(folder).expanduser() / f"{day}.jsonl.gz"
        if not p.exists():
            continue
        with gzip.open(p, "rt", encoding="utf-8") as fh:
            for line in fh:
                try:
                    yield json.loads(line)
                except json.JSONDecodeError:
                    continue                                # a partly written last line


GAP_S = 120.0       # a track is split where fixes are further apart (the feed is thinned; a straight chord through a
                    # longer gap cuts across quays and land)
LAND_M = 30.0       # with a water layer: a fix with no navigable water this close is dropped (a bad position)


def water_test(npz):
    """on_water(lat, lon): navigable water within LAND_M of the point, from tools/port_water.py's layer; None
    without one."""
    if not npz:
        return None
    import numpy as np
    from pyproj import Transformer
    z = np.load(Path(npz).expanduser())
    nav, x0, y1, cell = z["navigable"], float(z["x0"]), float(z["y1"]), float(z["cell"])
    rd = Transformer.from_crs("EPSG:4326", "EPSG:28992", always_xy=True)
    k = int(LAND_M / cell)

    def on_water(lat, lon):
        x, y = rd.transform(lon, lat)
        c, r = int((x - x0) / cell), int((y1 - y) / cell)
        if not (0 <= r < nav.shape[0] and 0 <= c < nav.shape[1]):
            return True                              # outside the layer: not judged
        return bool(nav[max(r - k, 0):r + k + 1, max(c - k, 0):c + k + 1].any())
    return on_water


def tracks(folder, t0, t1, bbox, every_s=10.0, min_fixes=3, on_water=None):
    lat0, lon0, lat1, lon1 = bbox
    pos, static = {}, {}
    for e in read_events(folder, t0 - timedelta(hours=6), t1):   # static messages come every few minutes: look back
        mmsi, mt = e.get("mmsi"), e.get("msg_type")
        if not mmsi or not e.get("time"):
            continue
        b = body(e)
        if mt in STATIC:
            st = static.setdefault(mmsi, {})
            ra, rb = b.get("ReportA") or {}, b.get("ReportB") or {}      # class B (message 24): two parts
            name = b.get("Name") or b.get("ShipName") or (ra.get("Name") if ra.get("Valid", True) else None)
            if name:
                st["name"] = name.strip("@ ").strip()
            typ = b.get("Type") if b.get("Type") is not None else (rb.get("ShipType") if rb.get("Valid", True) else None)
            if typ:
                st["type"] = typ
            dim = b.get("Dimension") or (rb.get("Dimension") if rb.get("Valid", True) else None) or {}
            if dim:
                st["length"] = (dim.get("A") or 0) + (dim.get("B") or 0)
                st["beam"] = (dim.get("C") or 0) + (dim.get("D") or 0)
            continue
        if mt not in POSITION:
            continue
        t = parse_time(e["time"])
        if not t0 <= t <= t1:
            continue
        lat, lon = e.get("lat", b.get("Latitude")), e.get("lon", b.get("Longitude"))
        if lat is None or lon is None or not (lat0 <= lat <= lat1 and lon0 <= lon <= lon1):
            continue
        hdg = b.get("TrueHeading")
        pos.setdefault(mmsi, []).append(((t - t0).total_seconds(), float(lat), float(lon),
                                         None if hdg is None or hdg >= 360 else float(hdg),
                                         None if b.get("Sog") is None or b.get("Sog") >= 102.3 else float(b["Sog"])))
    out = []
    for mmsi, fx in pos.items():
        fx.sort()
        pieces, kept = [], []
        for f in fx:
            if on_water is not None and not on_water(f[1], f[2]):
                continue                                      # on land: a bad position
            if kept:
                dt = f[0] - kept[-1][0]
                if dt < every_s:
                    continue
                dn = (f[1] - kept[-1][1]) * 111320.0
                de = (f[2] - kept[-1][2]) * 111320.0 * math.cos(math.radians(f[1]))
                if math.hypot(dn, de) / max(dt, 1e-3) > MAX_KN * 0.514444:
                    continue                                  # a bad position
                if dt > GAP_S:                                # a gap: this piece ends, another begins
                    pieces.append(kept)
                    kept = []
            kept.append(f)
        pieces.append(kept)
        st = static.get(mmsi, {})
        for j, kept in enumerate(p for p in pieces if len(p) >= min_fixes):
            out.append(_entry(mmsi, st, kept, j))
    out.sort(key=lambda s: s["track"][0][0])
    return out


def _entry(mmsi, st, kept, piece):
    """A fleet-ready record of one track piece: name, type, dimensions, look, how far it moved, the fixes."""
    moved = max(math.hypot((a[1] - kept[0][1]) * 111320.0,
                           (a[2] - kept[0][2]) * 111320.0 * math.cos(math.radians(a[1]))) for a in kept)
    return {"mmsi": mmsi, "piece": piece, "name": st.get("name") or str(mmsi), "type": st.get("type"),
            "length": st.get("length"), "beam": st.get("beam"),
            "hull": pick_hull(st.get("type"), st.get("length"), st.get("beam")), "moved_m": round(moved, 1),
            "track": [[round(f[0], 1), round(f[1], 6), round(f[2], 6), f[3], f[4]] for f in kept]}


JOIN_GAP_S = 900.0  # a ship's track pieces this close in time are joined where the chord between them is on water
CHORD_STEP_M = 25.0


def join_pieces(ts, on_water, max_gap_s=JOIN_GAP_S):
    """A ship's track pieces (tools/ais_tracks.py splits them at feed gaps of > 120 s, so a chord does not cut across
    a quay) joined again where the gap is shorter than max_gap_s, the chord between them lies on navigable water all
    along (on_water, sampled every CHORD_STEP_M) and its speed is plausible: paths then run through the area instead of
    ending at each gap, and a ship that passes a gate inside a gap is counted (tools/ais_stats.py,
    tools/ais_traffic.py; not for replays, which keep the pieces). Without a water layer nothing is joined."""
    if on_water is None:
        return ts
    by = {}
    for s in ts:
        by.setdefault(s["mmsi"], []).append(s)
    out = []
    for pieces in by.values():
        pieces.sort(key=lambda s: s["track"][0][0])
        cur = dict(pieces[0], track=list(pieces[0]["track"]))
        for nxt in pieces[1:]:
            a, b = cur["track"][-1], nxt["track"][0]
            dt = b[0] - a[0]
            dist = math.hypot((b[1] - a[1]) * 111320.0, (b[2] - a[2]) * 111320.0 * math.cos(math.radians(a[1])))
            n = max(1, int(dist / CHORD_STEP_M))
            ok = 0 < dt <= max_gap_s and dist / dt <= MAX_KN * 0.514444 and all(
                on_water(a[1] + (b[1] - a[1]) * k / n, a[2] + (b[2] - a[2]) * k / n) for k in range(1, n))
            if ok:
                cur["track"] += nxt["track"]
            else:
                out.append(cur)
                cur = dict(nxt, track=list(nxt["track"]))
        out.append(cur)
    out.sort(key=lambda s: s["track"][0][0])
    return out


HULL_COLOURS = {"ropax": "#ff4d4d", "cruise": "#ff9f1c", "kcs": "#2ec4b6", "feeder": "#4dabf7", "kvlcc2": "#9b5de5",
                "barge": "#f9c74f", "tug": "#ffffff"}


def figure(ts, tile_dir, out_base, title):
    """The tracks drawn over a port tile's aerial photo (tools/port_tile_data.py), coloured by the look each ship
    gets, as a PNG and an interactive HTML with Plotly embedded."""
    import base64
    import plotly.graph_objects as go
    from pyproj import Transformer
    rd = Transformer.from_crs("EPSG:4326", "EPSG:28992", always_xy=True)
    d = Path(tile_dir).expanduser()
    cov = json.loads((d / "coverage.json").read_text())
    x0, y0, x1, y1 = cov["box_rd"]
    fig = go.Figure()
    img = base64.b64encode((d / "photo_overview.jpg").read_bytes()).decode()
    fig.add_layout_image(dict(source=f"data:image/jpeg;base64,{img}", xref="x", yref="y", x=x0, y=y1, sizex=x1 - x0,
                              sizey=y1 - y0, sizing="stretch", layer="below"))
    seen = set()
    for s in ts:
        xs, ys = zip(*(rd.transform(f[2], f[1]) for f in s["track"]))
        col = HULL_COLOURS.get(s["hull"], "#cccccc")
        fig.add_trace(go.Scatter(x=xs, y=ys, mode="lines+markers", line=dict(color=col, width=2),
                                 marker=dict(size=3, color=col), name=s["hull"], legendgroup=s["hull"],
                                 showlegend=s["hull"] not in seen,
                                 hovertext=f"{s['name']} ({s['hull']}, {s.get('length') or '?'} m)", hoverinfo="text"))
        seen.add(s["hull"])
    fig.update_xaxes(range=[x0, x1], showticklabels=False, showgrid=False, zeroline=False)
    fig.update_yaxes(range=[y0, y1], showticklabels=False, showgrid=False, zeroline=False, scaleanchor="x")
    fig.update_layout(title=dict(text=title, x=0.01, font=dict(size=15)), paper_bgcolor="#fcfcfb", plot_bgcolor="#fcfcfb",
                      height=760, width=1100, margin=dict(l=10, r=10, t=60, b=10), font=dict(family="Helvetica, Arial"),
                      legend=dict(title="look in the replay", bgcolor="rgba(255,255,255,0.8)", x=0.01, y=0.01))
    out = Path(out_base)
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.write_html(str(out) + ".html", include_plotlyjs=True, full_html=True)
    fig.write_image(str(out) + ".png", scale=1.5)
    print(f"wrote {out}.{{png,html}}")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("folder", help="the recorder's output folder (its day files)")
    ap.add_argument("--start", required=True, help="the window's start, UTC (ISO 8601)")
    ap.add_argument("--minutes", type=float, default=10.0)
    ap.add_argument("--bbox", nargs=4, type=float, required=True, metavar=("MIN_LAT", "MIN_LON", "MAX_LAT", "MAX_LON"))
    ap.add_argument("--every-s", type=float, default=10.0)
    ap.add_argument("--min-fixes", type=int, default=3)
    ap.add_argument("--moving", type=float, default=50.0, help="leave out ships that moved less than this (m)")
    ap.add_argument("--water", help="a tile's water layer (tools/port_water.py water_5m.npz): fixes on land are dropped")
    ap.add_argument("--out", required=True, help="a YAML file with the `ships:` section (fleet) for an experiment")
    ap.add_argument("--figure", help="also draw the tracks: the output's base name (e.g. docs/img/ais_replay)")
    ap.add_argument("--tile", help="the port tile folder whose aerial photo --figure draws on (tools/port_tile_data.py)")
    a = ap.parse_args(argv)
    t0 = parse_time(a.start)
    if t0.tzinfo is None:
        t0 = t0.replace(tzinfo=timezone.utc)
    t1 = t0 + timedelta(minutes=a.minutes)
    ts = [s for s in tracks(a.folder, t0, t1, a.bbox, a.every_s, a.min_fixes, water_test(a.water))
          if s["moved_m"] >= a.moving]
    import yaml
    fleet = [{"id": (s["name"] or str(s["mmsi"])).replace(" ", "_")[:22] + (f"_{s['piece'] + 1}" if s["piece"] else ""),
              "mmsi": s["mmsi"], "name": s["name"],
              "hull": s["hull"], "at_end": "remove", "track": s["track"]} for s in ts]
    doc = {"ships": {"visual": "auto", "fleet": fleet}}
    header = (f"# AIS replay: {len(fleet)} ships seen between {t0.isoformat()} and {t1.isoformat()} (UTC) in "
              f"{a.bbox}, from {Path(a.folder).name} (tools/ais_record.py, Open Waters AIS: aisstream.io, AISHub,\n"
              f"# volunteer receivers). Trial time 0 = the window's start. Written by tools/ais_tracks.py.\n")
    Path(a.out).write_text(header + yaml.safe_dump(doc, sort_keys=False, allow_unicode=True, width=200))
    by_hull = {}
    for s in ts:
        by_hull[s["hull"]] = by_hull.get(s["hull"], 0) + 1
    print(f"{len(fleet)} ships ({', '.join(f'{k} {v}' for k, v in sorted(by_hull.items()))}), "
          f"{sum(len(s['track']) for s in ts)} fixes -> {a.out}")
    if a.figure and a.tile:
        figure(ts, a.tile, a.figure, f"AIS replay: {len(ts)} moving ships, {t0:%Y-%m-%d %H:%M}-{t1:%H:%M} UTC "
                                     f"(tools/ais_tracks.py; AIS via Open Waters: aisstream.io, AISHub, volunteer receivers)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
