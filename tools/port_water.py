"""The water layer of a port twin tile (docs/rotterdam_port.md): where the water is, how deep it is, and where that
depth comes from, on the tile's 5 m grid, from what tools/port_tile_data.py pulled.

    python tools/port_water.py ~/port-twin/maasmond [--figure docs/img]

A tile pulled from global open data (coverage.json kind "world": a port of experiments/ports.yaml) gets its layer from
coupledcarla/worldport.py instead (OSM water and the sea from the coastline, the terrain tiles, the EMODnet or GEBCO
bed; the same water_5m.npz in its UTM zone, heights above mean sea level, with `crs` and `sea_level`).

Why a step of its own: carla-digitaltwins' TwinModel fills AHN's empty cells (water, buildings) from their
neighbours (twinmodel/ingest/elevation.py, _ahn_wcs), so a tile exported as it is would lay interpolated land
over the river and the basins. This gives the export the water to keep clear and the bed under it.

Writes into the tile folder:
  water.geojson      the water areas (BGT waterdeel, RD New), each with its BGT type (zee, rivier, waterloop, ...)
  water_5m.npz       on the AHN grid (north up, 5 m): `height` (m NAP: AHN on land, the bed in the water), `source`
                     (0 none: small water such as ditches and ponds, 1 AHN, 2 bed 1 m NAP, 3 bed 1 m LAT converted
                     to NAP, 4 bed 20 m, 5 bed estimated), `navigable` (bool: sea, river, harbours, port basins),
                     `water` (bool), `x0`, `y1`, `cell` (RD New of the north-west corner, metres)
  water.json         areas and shares by source, the LAT to NAP offset used, the bed's range
The bed sources in priority order: the 1 m inland-water grids in NAP, the 1 m sea access channel in LAT (shifted
by the median NAP - LAT where it overlaps an NAP grid), the 20 m coast grid. Water left without a measured bed
(the port basins: the port authority sounds them, not Rijkswaterstaat) gets the nearest measured bed, marked
`5`: an estimate, to replace with the port's soundings or the basins' design depths. Only navigable water (the
sea, the river, harbours, watercourses of 0.02 km2 or more) gets an estimate; ditches, ponds and lakes keep their
outline without a bed.
Needs numpy, tifffile, pillow and pyproj (and plotly + kaleido for --figure).
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw
from pyproj import Transformer

TO_RD = Transformer.from_crs("EPSG:4326", "EPSG:28992", always_xy=True)
SOURCES = {0: "none (small water: ditch, pond)", 1: "AHN", 2: "bed 1 m (NAP)", 3: "bed 1 m (LAT to NAP)",
           4: "bed 20 m (NAP)", 5: "bed estimated (nearest measured)"}


def read_grid(path):
    import tifffile
    a = tifffile.imread(path).astype("float64")
    if a.ndim > 2:
        a = a[..., 0] if a.shape[-1] < 8 else a[0]
    a[~np.isfinite(a) | (np.abs(a) > 1e30) | (a == -9999)] = np.nan
    return a


def georef(path):
    """(x of the west edge, y of the north edge, cell width, cell height) of a north-up GeoTIFF, from its
    ModelTransformation tag or its tie point and pixel scale (Rijkswaterstaat's WCS writes the first, PDOK's the
    second). A WCS answer covers only where the coverage and the box overlap, so a grid is placed by these, not
    stretched over the box."""
    import tifffile
    with tifffile.TiffFile(path) as tf:
        tags = {tg.code: tg.value for tg in tf.pages[0].tags.values()}
    if 34264 in tags:
        m = tags[34264]
        return float(m[3]), float(m[7]), float(m[0]), float(-m[5])
    sc, tp = tags[33550], tags[33922]
    return float(tp[3] - tp[0] * sc[0]), float(tp[4] + tp[1] * sc[1]), float(sc[0]), float(sc[1])


def onto(path, box, shape):
    """The grid in `path` sampled (nearest cell) onto the box's north-up grid of `shape`; NaN outside it."""
    a = read_grid(path)
    gx0, gy1, sx, sy = georef(path)
    h, w = shape
    cw, ch = (box[2] - box[0]) / w, (box[3] - box[1]) / h
    xs = box[0] + (np.arange(w) + 0.5) * cw
    ys = box[3] - (np.arange(h) + 0.5) * ch
    ci = np.floor((xs - gx0) / sx).astype(int)
    ri = np.floor((gy1 - ys) / sy).astype(int)
    out = np.full(shape, np.nan)
    okc, okr = (ci >= 0) & (ci < a.shape[1]), (ri >= 0) & (ri < a.shape[0])
    out[np.ix_(okr, okc)] = a[np.ix_(ri[okr], ci[okc])]
    return out


def rasterize(features, box, shape):
    """Boolean grid (north up) of the polygons' interiors (holes cut out); coordinates CRS84 or RD."""
    x0, y0, x1, y1 = box
    h, w = shape
    img = Image.new("1", (w, h), 0)
    d = ImageDraw.Draw(img)

    def px(ring):
        out = []
        for c in ring:
            x, y = TO_RD.transform(c[0], c[1]) if abs(c[0]) <= 180 else (c[0], c[1])
            out.append(((x - x0) / (x1 - x0) * w, (y1 - y) / (y1 - y0) * h))
        return out

    for f in features:
        g = f.get("geometry") or {}
        polys = [g["coordinates"]] if g.get("type") == "Polygon" else g.get("coordinates", []) \
            if g.get("type") == "MultiPolygon" else []
        for poly in polys:
            if len(poly[0]) >= 3:
                d.polygon(px(poly[0]), fill=1)
            for hole in poly[1:]:
                if len(hole) >= 3:
                    d.polygon(px(hole), fill=0)
    return np.array(img, dtype=bool)


NAVIGABLE_MIN_KM2 = 0.02       # a watercourse (BGT waterloop without a finer class) at least this big is a port basin


def ring_area(ring):
    pts = [TO_RD.transform(c[0], c[1]) if abs(c[0]) <= 180 else c for c in ring]
    return abs(sum(x0 * y1 - x1 * y0 for (x0, y0), (x1, y1) in zip(pts, pts[1:] + pts[:1]))) / 2.0


def is_navigable(f):
    """The sea, the river, harbours and big watercourses (port basins), not ditches, ponds or lakes: only these get
    an estimated bed where none was measured."""
    p = f.get("properties", {})
    t, plus = p.get("type"), p.get("plus_type")
    if t == "zee" or plus in ("rivier", "haven"):
        return True
    if t != "waterloop" or plus:
        return False
    g = f.get("geometry") or {}
    polys = [g["coordinates"]] if g.get("type") == "Polygon" else g.get("coordinates", []) \
        if g.get("type") == "MultiPolygon" else []
    return sum(ring_area(poly[0]) for poly in polys if poly) / 1e6 >= NAVIGABLE_MIN_KM2


EST_SMOOTH_M = 400.0    # estimated beds are smoothed over about this much (two box passes), within the water: the
                        # nearest measured bed of a basin cut off from the river varies along the bank (-3 to -10 m)
                        # and drew bands across it at 50 m


def fill_nearest(z, where, max_iter=4000):
    """Fills the NaN cells of z inside `where` with the value of their nearest known cell (Euclidean, as far as rings
    of 8-neighbours carry the seeds: each cell takes, of its filled neighbours' seeds, the nearest). Ring by ring
    from 4-neighbours in a fixed order copied each edge cell straight along its column: an estimated basin bed was
    streaked north to south (Nieuwe Waterweg tile, 2026-12-05)."""
    z = z.copy()
    ny, nx = z.shape
    yy, xx = np.mgrid[0:ny, 0:nx]
    known = ~np.isnan(z)
    sy, sx = np.where(known, yy, -1), np.where(known, xx, -1)
    todo = where & ~known
    for _ in range(max_iter):
        if not todo.any():
            break
        best_d = np.full(z.shape, np.inf)
        by, bx = np.full(z.shape, -1), np.full(z.shape, -1)
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                if not dy and not dx:
                    continue
                cy = np.roll(sy, (dy, dx), axis=(0, 1))
                cx = np.roll(sx, (dy, dx), axis=(0, 1))
                ok = cy >= 0
                if dy == 1:
                    ok[0, :] = False
                elif dy == -1:
                    ok[-1, :] = False
                if dx == 1:
                    ok[:, 0] = False
                elif dx == -1:
                    ok[:, -1] = False
                d2 = np.where(ok & todo, (cy - yy) ** 2 + (cx - xx) ** 2, np.inf)
                take = d2 < best_d
                best_d[take], by[take], bx[take] = d2[take], cy[take], cx[take]
        newly = todo & np.isfinite(best_d)
        if not newly.any():
            break
        sy[newly], sx[newly] = by[newly], bx[newly]
        z[newly] = z[by[newly], bx[newly]]
        todo &= ~newly
    return z


def _box(a, r):
    """The sum of a over a (2r+1) x (2r+1) window round every cell (zeros beyond the edge)."""
    for ax in (0, 1):
        pad = [(0, 0), (0, 0)]
        pad[ax] = (r + 1, r)
        c = np.cumsum(np.pad(a, pad), axis=ax)
        n = c.shape[ax]
        hi, lo = [slice(None)] * 2, [slice(None)] * 2
        hi[ax], lo[ax] = slice(2 * r + 1, n), slice(0, n - 2 * r - 1)
        a = c[tuple(hi)] - c[tuple(lo)]
    return a


def smooth_estimate(height, est, wet, cell, over_m=EST_SMOOTH_M):
    """height with its estimated cells (est) replaced by the mean over about over_m of the wet cells round them (two
    box passes: a pyramid weight), measured beds included, so an estimate runs smoothly out of the measured bed
    beside it; measured cells unchanged."""
    r = max(1, int(round(over_m / 2 / cell)))
    h = np.where(wet & np.isfinite(height), height, 0.0).astype(float)
    w = (wet & np.isfinite(height)).astype(float)
    num, den = _box(_box(h, r), r), _box(_box(w, r), r)
    out = height.copy()
    ok = est & (den > 0)
    out[ok] = num[ok] / den[ok]
    return out


def figure(d, out, name):
    """Two panels: where each height comes from, and the height (estimated beds hatched by a lighter tone), as a
    PNG and an interactive HTML with Plotly embedded."""
    import plotly.graph_objects as go
    from plotly.subplots import make_subplots
    z = np.load(d / "water_5m.npz")
    st = json.loads((d / "water.json").read_text())
    h, s = z["height"], z["source"]
    step = max(1, round(h.shape[1] / 700))
    h, s = h[::step, ::step].astype("float64"), s[::step, ::step]
    x0, y1, cell = float(z["x0"]), float(z["y1"]), float(z["cell"]) * step
    xs = x0 + np.arange(h.shape[1]) * cell
    ys = y1 - np.arange(h.shape[0]) * cell
    cols = ["#fcfcfb", "#b9b4a7", "#08519c", "#4292c6", "#9ecae1", "#f16913"]
    scale = []
    for k, c in enumerate(cols):
        scale += [[k / len(cols), c], [(k + 1) / len(cols), c]]
    wk = st["water_by_bed_source_km2"]
    labels = [f"{SOURCES[k]}" + ("" if k == 1 else f": {wk[SOURCES[k]]:.1f} km2 of water") for k in range(len(cols))]
    fig = make_subplots(rows=1, cols=2, horizontal_spacing=0.05,
                        subplot_titles=(f"Where each height comes from ({st['water_km2']:.1f} km2 of water)",
                                        "Ground and bed height, m NAP (estimated beds included)"))
    fig.add_trace(go.Heatmap(x=xs, y=ys, z=np.where(s == 0, np.nan, s), zmin=-0.5, zmax=len(cols) - 0.5,
                             colorscale=scale, showscale=False, customdata=np.vectorize(lambda k: SOURCES[int(k)])(s),
                             hovertemplate="%{customdata}<extra></extra>"), row=1, col=1)
    for k in range(1, len(cols)):
        fig.add_trace(go.Scatter(x=[None], y=[None], mode="markers", marker=dict(size=12, color=cols[k], symbol="square"),
                                 name=labels[k]), row=1, col=1)
    fig.add_trace(go.Heatmap(x=xs, y=ys, z=h, zmin=-25, zmax=15, colorscale=[
        [0.0, "#08306b"], [0.35, "#2171b5"], [0.55, "#9ecae1"], [0.62, "#f7f4e9"], [0.75, "#a1d99b"],
        [0.9, "#41ab5d"], [1.0, "#7f5539"]], colorbar=dict(title="m NAP", x=1.0, len=0.8),
        hovertemplate="%{z:.1f} m NAP<extra></extra>", showlegend=False), row=1, col=2)
    for c in (1, 2):
        fig.update_xaxes(showgrid=False, zeroline=False, showticklabels=False, row=1, col=c)
        fig.update_yaxes(showgrid=False, zeroline=False, showticklabels=False, scaleanchor="x" if c == 1 else "x2",
                         row=1, col=c)
    off = st.get("lat_to_nap_offset_m")      # None on a tile without the sea access channel's LAT grid (tile 2)
    lat = f"; the sea access channel's LAT shifted by {off:+.2f} m to NAP" if off is not None else ""
    fig.update_layout(title=dict(text=f"Port twin tile {st['tile']}: the water layer (tools/port_water.py){lat}", x=0.01),
                      paper_bgcolor="#fcfcfb", plot_bgcolor="#fcfcfb", font=dict(family="Helvetica, Arial", color="#0b0b0b"),
                      height=640, width=1500, margin=dict(l=10, r=10, t=70, b=10),
                      legend=dict(orientation="h", y=-0.02, x=0.0))
    out.mkdir(parents=True, exist_ok=True)
    fig.write_html(out / f"{name}.html", include_plotlyjs=True, full_html=True)
    fig.write_image(out / f"{name}.png", scale=1.5)
    print(f"wrote {out / name}.{{png,html}}")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("tile_dir")
    ap.add_argument("--figure", help="also draw the layer into this folder (e.g. docs/img), as port_<tile>_water")
    a = ap.parse_args(argv)
    d = Path(a.tile_dir).expanduser()
    cov = json.loads((d / "coverage.json").read_text())
    if cov.get("kind") == "world":
        sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
        from coupledcarla import worldport
        worldport.build_water(d)
        return 0
    box = cov["box_rd"]
    shape = read_grid(d / "ahn_dtm_5m.tif").shape
    ahn = onto(d / "ahn_dtm_5m.tif", box, shape)
    cell = (box[2] - box[0]) / shape[1]
    feats = json.loads((d / "bgt_waterdeel.geojson").read_text())["features"]
    water = rasterize(feats, box, shape)
    navigable = rasterize([f for f in feats if is_navigable(f)], box, shape)
    # the bed, in priority order
    nap1 = [onto(p, box, shape) for p in sorted(d.glob("bathy_*_NAP_5m.tif"))]
    lat1 = [onto(p, box, shape) for p in sorted(d.glob("bathy_*_LAT_5m.tif"))]
    coast = [onto(p, box, shape) for p in sorted(d.glob("bathy_bodemhoogte_20mtr_5m.tif"))]
    bed, src = np.full(shape, np.nan), np.zeros(shape, np.uint8)
    for g in nap1:
        take = np.isnan(bed) & np.isfinite(g)
        bed[take], src[take] = g[take], 2
    offset = None
    for g in lat1:
        ref = bed.copy()
        for c in coast:
            ref = np.where(np.isnan(ref), c, ref)
        both = np.isfinite(ref) & np.isfinite(g)
        offset = float(np.median(ref[both] - g[both])) if both.sum() > 100 else 0.0
        take = np.isnan(bed) & np.isfinite(g)
        bed[take], src[take] = g[take] + offset, 3
    for g in coast:
        take = np.isnan(bed) & np.isfinite(g)
        bed[take], src[take] = g[take], 4
    # height: AHN on dry land, the bed in the water (and where AHN has nothing but a bed was measured)
    height, hsrc = np.full(shape, np.nan), np.zeros(shape, np.uint8)
    land = ~water & np.isfinite(ahn)
    height[land], hsrc[land] = ahn[land], 1
    wet = (water | np.isnan(ahn)) & np.isfinite(bed)
    height[wet], hsrc[wet] = bed[wet], src[wet]
    # water without a measured bed: the nearest measured bed, marked as estimated
    bed_only = np.where((src > 0) & water, bed, np.nan)    # only beds measured in the water (the 20 m grid has the dunes too)
    est = fill_nearest(bed_only, navigable & np.isnan(height))
    gap = navigable & np.isnan(height) & np.isfinite(est)
    height[gap], hsrc[gap] = est[gap], 5
    left = navigable & np.isnan(height)             # basins cut off from any measured water within the BGT outlines:
    if left.any():                                  # the nearest measured bed across the land between
        est2 = fill_nearest(bed_only, np.ones(shape, bool))
        take = left & np.isfinite(est2)
        height[take], hsrc[take] = est2[take], 5
    est_cells = hsrc == 5
    if est_cells.any():
        height = smooth_estimate(height, est_cells, water | est_cells, cell)
    np.savez_compressed(d / "water_5m.npz", height=height.astype("float32"), source=hsrc, water=water, navigable=navigable,
                        x0=box[0], y1=box[3], cell=cell)
    # water areas as GeoJSON in RD New
    out = []
    for f in feats:
        g = f.get("geometry") or {}
        def rd(ring):
            return [list(TO_RD.transform(c[0], c[1])) if abs(c[0]) <= 180 else c for c in ring]
        if g.get("type") == "Polygon":
            geom = {"type": "Polygon", "coordinates": [rd(r) for r in g["coordinates"]]}
        elif g.get("type") == "MultiPolygon":
            geom = {"type": "MultiPolygon", "coordinates": [[rd(r) for r in p] for p in g["coordinates"]]}
        else:
            continue
        out.append({"type": "Feature", "properties": {"type": f["properties"].get("type"),
                                                      "lokaal_id": f["properties"].get("lokaal_id")},
                    "geometry": geom})
    (d / "water.geojson").write_text(json.dumps({"type": "FeatureCollection",
                                                 "crs": {"type": "name", "properties": {"name": "EPSG:28992"}},
                                                 "features": out}))
    a_cell = cell * cell / 1e6
    wsrc = {SOURCES[k]: round(float(((hsrc == k) & water).sum()) * a_cell, 2) for k in SOURCES}
    stats = {"tile": cov["tile"], "grid": {"shape": list(shape), "cell_m": round(cell, 3)},
             "water_km2": round(float(water.sum()) * a_cell, 2), "box_km2": cov["box_km2"],
             "navigable_km2": round(float(navigable.sum()) * a_cell, 2),
             "water_by_bed_source_km2": wsrc, "lat_to_nap_offset_m": None if offset is None else round(offset, 3),
             "bed_range_m_nap": [round(float(np.nanmin(height[water])), 2), round(float(np.nanmax(height[water])), 2)],
             "height_known_share": round(float(np.isfinite(height).mean()), 4),
             "water_types": {}}
    for f in feats:
        t = f["properties"].get("type") or "?"
        stats["water_types"][t] = stats["water_types"].get(t, 0) + 1
    (d / "water.json").write_text(json.dumps(stats, indent=1))
    print(json.dumps(stats, indent=1))
    if a.figure:
        figure(d, Path(a.figure), f"port_{cov['tile']}_water")
    return 0


if __name__ == "__main__":
    sys.exit(main())
