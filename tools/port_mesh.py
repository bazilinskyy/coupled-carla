"""Meshes of the port objects (tools/port_objects.py) as glTF, made with numpy (no third-party model): the fairway
buoys in their IALA shapes and colours, and a storage tank to be scaled per tank.

    python -m tools.port_mesh ~/port-twin/maasmond/port_objects.json OUT_DIR [--figure docs/img]

Writes OUT_DIR/SM_CCPort_Buoy_<Shape>_<Colours>.glb (one per shape and colour pattern in the catalogue),
SM_CCPort_Tank.glb (diameter 1 m, height 1 m: scaled by each tank's diameter and height) and port_meshes.json
(which mesh each catalogue entry uses). Origin on the waterline (buoys) or on the ground (tank), x forward, y left,
z up, metres (as tools/ship_mesh.py). Buoy sizes are generic Dutch fairway buoys, not measured: a can or conical
float 2.4 m across and about 2.5 m above the water with its lantern on a short frame, a spar 0.9 m across and 6 m
tall, a spherical buoy 2 m across, a pillar buoy with a 4 m pillar on a 2.4 m float; IALA region A (red to port,
green to starboard inbound). Material slots: Buoy<Colour> (Red, Green, Yellow, Black, White), BuoyFrame, Lantern,
Light<Colour> (emissive), TankShell, TankRoof, TankStair.
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from tools.drone_mesh import Mesh, box, sphere, tube, write_glb  # noqa: E402

COLOURS = {      # previews (Unreal gets materials): sRGB 0-1
    "BuoyRed": (0.78, 0.10, 0.08), "BuoyGreen": (0.05, 0.50, 0.20), "BuoyYellow": (0.95, 0.80, 0.05),
    "BuoyBlack": (0.06, 0.06, 0.07), "BuoyWhite": (0.94, 0.94, 0.92), "BuoyFrame": (0.30, 0.30, 0.32),
    "Lantern": (0.15, 0.15, 0.16), "LightRed": (1.0, 0.2, 0.15), "LightGreen": (0.2, 1.0, 0.35),
    "LightWhite": (1.0, 0.97, 0.85), "LightYellow": (1.0, 0.85, 0.2),
    "TankShell": (0.88, 0.88, 0.86), "TankRoof": (0.74, 0.74, 0.72), "TankStair": (0.40, 0.40, 0.42)}
SHAPES = ("can", "conical", "spar", "spherical", "pillar")


def _bands(colours, n):
    """The colour of each of n horizontal bands, bottom up, repeating the pattern; Rijkswaterstaat lists a pattern top
    first ("Zwart/geel", a north cardinal mark: black over yellow), so the list is read from its end."""
    cs = list(reversed(colours or ["yellow"]))
    return [f"Buoy{cs[k % len(cs)].capitalize()}" for k in range(n)]


def buoy(shape, colours, light="white", topmark=None):
    """A buoy of the given shape with horizontal colour bands, a lantern frame and the light on top."""
    m = Mesh()
    lantern_z = 0.0
    if shape in ("can", "conical", "pillar"):
        r = 1.2
        tube(m, "BuoyBlack", (0, 0, -1.0), (0, 0, 0.0), r, r, seg=28)          # the float's skirt under water
        body_h = 1.4 if shape == "pillar" else 2.0
        bands = _bands(colours, 2 if len(colours) > 1 else 1)
        step = body_h / len(bands)
        for k, mat in enumerate(bands):
            z0, z1 = k * step, (k + 1) * step
            if shape == "conical":
                r0, r1 = r * (1 - 0.85 * z0 / body_h), r * (1 - 0.85 * z1 / body_h)
            else:
                r0 = r1 = r
            tube(m, mat, (0, 0, z0), (0, 0, z1), r0, r1, seg=28)
        top = body_h
        if shape == "pillar":
            pb = _bands(colours, 3 if len(colours) > 1 else 1)
            for k, mat in enumerate(pb):
                tube(m, mat, (0, 0, top + k * 4.0 / len(pb)), (0, 0, top + (k + 1) * 4.0 / len(pb)), 0.35, seg=16)
            top += 4.0
        else:
            for dx, dy in ((0.35, 0.35), (-0.35, 0.35), (-0.35, -0.35), (0.35, -0.35)):   # the lantern frame
                tube(m, "BuoyFrame", (dx, dy, top - 0.05), (dx * 0.4, dy * 0.4, top + 1.2), 0.04, seg=6)
            top += 1.2
        lantern_z = top
    elif shape == "spar":
        tube(m, "BuoyBlack", (0, 0, -1.5), (0, 0, 0.0), 0.45, seg=16)
        bands = _bands(colours, 4 if len(colours) > 1 else 1)
        for k, mat in enumerate(bands):
            tube(m, mat, (0, 0, k * 6.0 / len(bands)), (0, 0, (k + 1) * 6.0 / len(bands)), 0.45, 0.4, seg=16)
        lantern_z = 6.0
    else:                                                                   # spherical
        top_colour = f"Buoy{(colours or ['yellow'])[0].capitalize()}"   # a preferred-channel mark shows its top colour
        sphere(m, top_colour, (0, 0, 0.6), 1.0, nu=24, nv=14)
        tube(m, "BuoyFrame", (0, 0, 1.5), (0, 0, 2.6), 0.08, seg=8)
        lantern_z = 2.6
    if light:
        tube(m, "Lantern", (0, 0, lantern_z), (0, 0, lantern_z + 0.25), 0.18, seg=12)
        tube(m, f"Light{light.capitalize()}", (0, 0, lantern_z + 0.25), (0, 0, lantern_z + 0.55), 0.14, seg=12)
        lantern_z += 0.55
    if topmark:
        t0 = topmark.lower()                     # cardinal topmarks are black; others take the mark's top colour
        tm = "BuoyBlack" if "2 kegels" in t0 else f"Buoy{(colours or ['yellow'])[0].capitalize()}"
        z = lantern_z + 0.15
        t = topmark.lower()
        if "2 kegels" in t:            # cardinal marks: both up (N), both down (S), together (W: ▼ over ▲), apart (E)
            if "elkaar af" in t or "van elkaar" in t:
                lower_up, upper_up = False, True
            elif "elkaar" in t:
                lower_up, upper_up = True, False
            else:
                lower_up = upper_up = "boven" in t
            for z0, up in ((z, lower_up), (z + 0.6, upper_up)):
                tube(m, tm, (0, 0, z0), (0, 0, z0 + 0.5), 0.3 if up else 0.01, 0.01 if up else 0.3, seg=12)
        elif "kegel" in t:
            tube(m, tm, (0, 0, z), (0, 0, z + 0.55), 0.32, 0.01, seg=12)
        elif "cilinder" in t:
            tube(m, tm, (0, 0, z), (0, 0, z + 0.55), 0.25, seg=12)
        elif "bol" in t:
            sphere(m, tm, (0, 0, z + 0.3), 0.3, nu=12, nv=8)
    return m


def tank(seg=48):
    """A fixed-roof storage tank of diameter 1 and height 1 (scaled per tank): shell, a low cone roof, a wind girder
    ring and a spiral stair."""
    m = Mesh()
    tube(m, "TankShell", (0, 0, 0), (0, 0, 1.0), 0.5, seg=seg, caps=False)
    tube(m, "TankRoof", (0, 0, 1.0), (0, 0, 1.06), 0.5, 0.01, seg=seg)
    tube(m, "TankShell", (0, 0, 0.96), (0, 0, 0.975), 0.507, 0.507, seg=seg)
    for k in range(18):                                                   # the stair round the shell
        a0, a1 = math.radians(k * 10), math.radians((k + 1) * 10)
        z0, z1 = k / 18, (k + 1) / 18
        p0 = (0.515 * math.cos(a0), 0.515 * math.sin(a0), z0)
        p1 = (0.515 * math.cos(a1), 0.515 * math.sin(a1), z1)
        tube(m, "TankStair", p0, p1, 0.006, seg=6)
    return m


def build(catalogue, out_dir):
    cat = json.loads(Path(catalogue).expanduser().read_text())
    out = Path(out_dir).expanduser()
    out.mkdir(parents=True, exist_ok=True)
    info, used = {}, {}
    for mk in cat["marks"]:
        if mk["kind"] != "buoy":
            continue
        cols = mk["colours"] or ["yellow"]
        light = (mk.get("light") or {}).get("colour")
        name = f"SM_CCPort_Buoy_{mk['shape'].capitalize()}_{''.join(c.capitalize() for c in cols)}"
        used[mk["id"]] = name
        if name not in info:
            mesh = buoy(mk["shape"], cols, light if light in ("red", "green", "white", "yellow") else "white",
                        mk.get("topmark"))
            info[name] = {"kind": "buoy", "shape": mk["shape"], "colours": cols,
                          "triangles": write_glb(mesh, out / f"{name}.glb")}
    info["SM_CCPort_Tank"] = {"kind": "tank", "unit": "diameter 1 m, height 1 m",
                              "triangles": write_glb(tank(), out / "SM_CCPort_Tank.glb")}
    for t in cat["tanks"]:
        used[t["id"]] = "SM_CCPort_Tank"
    (out / "port_meshes.json").write_text(json.dumps({"meshes": info, "uses": used}, indent=1))
    for k, v in info.items():
        print(f"{k}: {v['triangles']} triangles")
    return info


def figure(catalogue, out_dir, name="port_objects"):
    """The tile's buoys in a row at one scale (one of each shape and colour pattern), as a PNG and an interactive HTML
    with Plotly embedded (htmlpreview renders only embedded Plotly)."""
    import plotly.graph_objects as go
    cat = json.loads(Path(catalogue).expanduser().read_text())
    seen, traces, notes, x = set(), [], [], 0.0
    for mk in cat["marks"]:
        if mk["kind"] != "buoy":
            continue
        key = (mk["shape"], tuple(mk["colours"]))
        if key in seen:
            continue
        seen.add(key)
        light = (mk.get("light") or {}).get("colour")
        m = buoy(mk["shape"], mk["colours"] or ["yellow"], light if light in ("red", "green", "white", "yellow")
                 else "white", mk.get("topmark"))
        traces += _traces(m, (x, 0, 0), (1, 1, 1))
        n = sum(1 for o in cat["marks"] if o["kind"] == "buoy" and (o["shape"], tuple(o["colours"])) == key)
        notes.append(dict(x=x, y=0, z=-3.4, text=f"{mk['shape']}<br>{'/'.join(mk['colours'])}<br>x{n}",
                          showarrow=False, font=dict(size=12, color="#0b0b0b")))
        x += 6.0
    traces.append(go.Mesh3d(x=[-3, x - 3, x - 3, -3], y=[-3, -3, 3, 3], z=[0, 0, 0, 0], i=[0, 0], j=[1, 2], k=[2, 3],
                            color="rgb(70,120,160)", opacity=0.25, hoverinfo="skip"))
    tk = [t for t in cat["tanks"] if t["height_m"]]
    dia = float(np.median([t["diameter_m"] for t in tk]))
    hgt = float(np.median([t["height_m"] for t in tk]))
    nb = sum(1 for o in cat["marks"] if o["kind"] == "buoy")
    fig = go.Figure(traces)
    fig.update_layout(title=dict(text=f"Fairway buoys of tile {cat['tile']} (tools/port_mesh.py, Rijkswaterstaat's "
                                      f"marks): {nb} buoys in {len(seen)} kinds, IALA region A. Tanks: one mesh "
                                      f"scaled per tank ({len(tk)}, median {dia:.0f} m across, {hgt:.0f} m high)",
                                 x=0.01, font=dict(size=15)),
                      scene=dict(aspectmode="data", xaxis_visible=False, yaxis_visible=False, zaxis_visible=False,
                                 camera=dict(eye=dict(x=0.0, y=-0.32, z=0.05), center=dict(x=0, y=0, z=-0.02),
                                             projection=dict(type="orthographic")),
                                 annotations=notes, bgcolor="#fcfcfb"),
                      paper_bgcolor="#fcfcfb", showlegend=False, height=520, width=1500,
                      margin=dict(l=0, r=0, t=50, b=0), font=dict(family="Helvetica, Arial"))
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    fig.write_html(out / f"{name}.html", include_plotlyjs=True, full_html=True)
    fig.write_image(out / f"{name}.png", scale=1.5)
    print(f"wrote {out / name}.{{png,html}}")


def _traces(m, offset, scale):
    import plotly.graph_objects as go
    out = []
    for mat, (v, n, uv, idx) in sorted(m.merged().items()):
        r, g, b = (int(255 * c) for c in COLOURS[mat])
        v = v * np.asarray(scale) + np.asarray(offset)
        t = idx.reshape(-1, 3)
        out.append(go.Mesh3d(x=v[:, 0], y=v[:, 1], z=v[:, 2], i=t[:, 0], j=t[:, 1], k=t[:, 2], color=f"rgb({r},{g},{b})",
                             flatshading=True, name=mat, hoverinfo="name",
                             lighting=dict(ambient=0.55, diffuse=0.8, specular=0.05, roughness=0.9)))
    return out


if __name__ == "__main__":
    if len(sys.argv) > 3 and sys.argv[3] == "--figure":
        figure(sys.argv[1], sys.argv[4] if len(sys.argv) > 4 else "docs/img")
    build(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else "build/port")
