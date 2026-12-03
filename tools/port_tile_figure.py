"""The coverage figure of a port twin tile (docs/rotterdam_port.md) from what tools/port_tile_data.py pulled: the aerial
photo with the port objects (OSM cranes and storage tanks, Rijkswaterstaat buoys and beacons, BGT quays and
jetties), and the ground and bed heights (AHN on land, Rijkswaterstaat's bed levels in the water), as a PNG and an
interactive HTML with Plotly embedded (htmlpreview renders only embedded Plotly).

    python tools/port_tile_figure.py ~/port-twin/maasmond --out docs/img --name port_maasmond

Heights in NAP: AHN, the 1 m inland-water grids in NAP and the 20 m coast grid; the sea access channel's LAT grid is
left out (another datum). Needs numpy, tifffile, pillow, pyproj, plotly and kaleido.
"""
import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np
import plotly.graph_objects as go
from plotly.subplots import make_subplots
from pyproj import Transformer

RD = Transformer.from_crs("EPSG:4326", "EPSG:28992", always_xy=True)
INK, INK2, GRID, SURFACE = "#0b0b0b", "#52514e", "#e4e3df", "#fcfcfb"


def read_grid(path):
    import tifffile
    a = tifffile.imread(path).astype("float64")
    if a.ndim > 2:
        a = a[..., 0] if a.shape[-1] < 8 else a[0]
    bad = ~np.isfinite(a) | (np.abs(a) > 1e30) | (a == -9999) | (a == 3.4028234663852886e38)
    a[bad] = np.nan
    return a


def resample(a, shape):
    """Nearest-neighbour resample of a grid covering the same box to `shape`."""
    ys = (np.arange(shape[0]) * a.shape[0] / shape[0]).astype(int)
    xs = (np.arange(shape[1]) * a.shape[1] / shape[1]).astype(int)
    return a[np.ix_(ys, xs)]


def centroid(g):
    c = g["coordinates"]
    if g["type"] == "Point":
        return c
    pts = c[0] if g["type"] == "Polygon" else c
    if g["type"] == "MultiPolygon":
        pts = c[0][0]
    return [sum(p[0] for p in pts) / len(pts), sum(p[1] for p in pts) / len(pts)]


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("data")
    ap.add_argument("--out", default="docs/img")
    ap.add_argument("--name", default="port_maasmond")
    a = ap.parse_args(argv)
    d = Path(a.data).expanduser()
    cov = json.loads((d / "coverage.json").read_text())
    x0, y0, x1, y1 = cov["box_rd"]
    # heights: AHN on land, then the NAP bed grids (1 m regions first, the 20 m coast grid last) where AHN has none
    h = read_grid(d / "ahn_dtm_5m.tif")
    beds = sorted(d.glob("bathy_*NAP*_5m.tif"))
    coast = sorted(d.glob("bathy_bodemhoogte_20mtr*_5m.tif"))
    beds += [p for p in coast if p.name == "bathy_bodemhoogte_20mtr_5m.tif"] or coast[-1:]
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from port_water import onto
    for p in beds:
        g = onto(p, (x0, y0, x1, y1), h.shape)
        h = np.where(np.isnan(h), g, h)
    step = max(1, round(h.shape[1] / 700))
    hs = h[::step, ::step]
    ny, nx = hs.shape
    xs = np.linspace(x0, x1, nx)
    ys = np.linspace(y1, y0, ny)              # row 0 is the north edge
    known = float(np.isfinite(h).mean())
    fig = make_subplots(rows=1, cols=2, horizontal_spacing=0.04,
                        subplot_titles=("Aerial photo (PDOK) with the port objects",
                                        f"Ground and bed height, m NAP (AHN + Rijkswaterstaat): {100 * known:.0f}% of the box"))
    # left: the photo as a background image in RD metres
    import base64
    img = base64.b64encode((d / "photo_overview.jpg").read_bytes()).decode()
    fig.add_layout_image(dict(source=f"data:image/jpeg;base64,{img}", xref="x", yref="y", x=x0, y=y1,
                              sizex=x1 - x0, sizey=y1 - y0, sizing="stretch", layer="below"))
    osm = json.loads((d / "osm_port.geojson").read_text())["features"]
    marks = json.loads((d / "marks.geojson").read_text())["features"]

    def pts(feats, pred):
        out = [RD.transform(*centroid(f["geometry"])) for f in feats if f.get("geometry") and pred(f["properties"])]
        return [p[0] for p in out], [p[1] for p in out]

    layers = [("Gantry cranes (OSM)", pts(osm, lambda p: p.get("man_made") == "crane"), "#f2b705", "triangle-up", 7),
              ("Storage tanks (OSM)", pts(osm, lambda p: p.get("man_made") == "storage_tank"), "#e8e8e8", "circle", 4),
              ("Wind turbines (OSM)", pts(osm, lambda p: p.get("power") == "generator"), "#7fd1ff", "star", 8)]
    mx, my = [], []
    for f in marks:
        g = f.get("geometry")
        if g and g.get("type") in ("Point", "MultiPoint"):
            c = g["coordinates"] if g["type"] == "Point" else g["coordinates"][0]
            if abs(c[0]) <= 180:           # CRS84 from the OGC API
                c = RD.transform(c[0], c[1])
            mx.append(c[0]), my.append(c[1])
    layers.append(("Buoys and beacons (Rijkswaterstaat)", (mx, my), "#ff4d4d", "diamond", 7))
    for name, (px, py), col, sym, size in layers:
        fig.add_trace(go.Scattergl(x=px, y=py, mode="markers", name=f"{name}: {len(px)}",
                                   marker=dict(color=col, symbol=sym, size=size, line=dict(color=INK, width=0.6))),
                      row=1, col=1)
    # BGT: quay walls and sheet piles, bank protection (scheiding lines), jetties, pontoons and breakwaters (outlines)
    def lines(path, keep):
        lx, ly = [], []
        for f in json.loads((d / path).read_text())["features"]:
            g = f.get("geometry") or {}
            if not keep(f["properties"]):
                continue
            t_ = g.get("type")
            parts = [g["coordinates"]] if t_ == "LineString" else g.get("coordinates", []) if t_ == "MultiLineString" \
                else [g["coordinates"][0]] if t_ == "Polygon" else [pp[0] for pp in g.get("coordinates", [])] \
                if t_ == "MultiPolygon" else []
            for line in parts:
                for c in line:
                    q = RD.transform(c[0], c[1]) if abs(c[0]) <= 180 else c
                    lx.append(q[0]), ly.append(q[1])
                lx.append(None), ly.append(None)
        return lx, ly
    for name, path, keep, col, width in (
            ("Bank protection (BGT)", "bgt_scheiding_lijn.geojson", lambda p: p.get("type") == "walbescherming",
             "#c9c4b8", 1.0),
            ("Quay walls and sheet piles (BGT)", "bgt_scheiding_lijn.geojson",
             lambda p: p.get("type") in ("kademuur", "damwand"), "#ff9f1c", 2.2),
            ("Jetties, pontoons, breakwaters (BGT)", "bgt_kunstwerkdeel_vlak.geojson",
             lambda p: p.get("type") in ("steiger", "strekdam") or p.get("plus_type") == "ponton", "#ff4dd2", 1.4)):
        if (d / path).exists():
            lx, ly = lines(path, keep)
            fig.add_trace(go.Scattergl(x=lx, y=ly, mode="lines", line=dict(color=col, width=width), name=name),
                          row=1, col=1)
    # right: heights
    fig.add_trace(go.Heatmap(x=xs, y=ys, z=hs, zmin=-25, zmax=15, colorscale=[
        [0.0, "#08306b"], [0.35, "#2171b5"], [0.55, "#9ecae1"], [0.62, "#f7f4e9"], [0.75, "#a1d99b"],
        [0.9, "#41ab5d"], [1.0, "#7f5539"]], colorbar=dict(title="m NAP", x=1.0, len=0.8),
        hovertemplate="x %{x:.0f}  y %{y:.0f}<br>%{z:.1f} m NAP<extra></extra>", name="height"), row=1, col=2)
    for c in (1, 2):
        fig.update_xaxes(range=[x0, x1], showgrid=False, zeroline=False, showticklabels=False, row=1, col=c)
        fig.update_yaxes(range=[y0, y1], showgrid=False, zeroline=False, showticklabels=False,
                         scaleanchor="x" if c == 1 else "x2", scaleratio=1, row=1, col=c)
    fig.update_layout(title=dict(text=f"Port twin tile {cov['tile']}: the open data in its box "
                                      f"({cov['box_km2']:.0f} km2, pulled {cov['pulled'][:10]})", x=0.01),
                      paper_bgcolor=SURFACE, plot_bgcolor=SURFACE, font=dict(family="Helvetica, Arial", color=INK),
                      height=640, width=1500, margin=dict(l=10, r=10, t=70, b=10),
                      legend=dict(orientation="h", y=-0.02, x=0.0, bgcolor="rgba(0,0,0,0)"))
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    fig.write_html(out / f"{a.name}.html", include_plotlyjs=True, full_html=True)
    fig.write_image(out / f"{a.name}.png", scale=1.5)
    print(f"wrote {out / a.name}.{{png,html}}; heights known in {100 * known:.0f}% of the box")
    return 0


if __name__ == "__main__":
    sys.exit(main())
