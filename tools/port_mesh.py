"""Meshes of the port objects (tools/port_objects.py) as glTF, made with numpy (no third-party model): the fairway
buoys in their IALA shapes and colours, and a storage tank to be scaled per tank.

    python -m tools.port_mesh ~/port-twin/maasmond/port_objects.json OUT_DIR [--figure docs/img]

Writes OUT_DIR/SM_CCPort_Buoy_<Shape>_<Colours>.glb (one per shape and colour pattern in the catalogue),
SM_CCPort_Tank.glb (diameter 1 m, height 1 m: scaled by each tank's diameter and height), the cranes
SM_CCPort_CraneSTS.glb (container ship-to-shore, boom at 50 m), SM_CCPort_CraneYard.glb (rail-mounted yard gantry,
span 30 m, 25 m high) and SM_CCPort_CraneBulk.glb (a bulk machine on rails, 40 m), the container stacks SM_CCPort_Stack<rows>_<variant>.glb
(a 50 m segment of an automated stacking block: four 40 ft bays, 2-12 rows, stacks 0-5 high), the fixed light
structures SM_CCPort_LightTower_<Colours>.glb (10 m, scaled per structure) with their lights
SM_CCPort_LightPoint_<Colour>.glb, and port_meshes.json (which mesh
each catalogue entry uses, and each crane's placement: position, yaw = the boom's or span's compass bearing, scale). Origin on the waterline (buoys) or on the ground (tank), x forward, y left,
z up, metres (as tools/ship_mesh.py). Buoy sizes are generic Dutch fairway buoys, not measured: a can or conical
float 2.4 m across and about 2.5 m above the water with its lantern on a short frame, a spar 0.9 m across and 6 m
tall, a spherical buoy 2 m across, a pillar buoy with a 4 m pillar on a 2.4 m float; IALA region A (red to port,
green to starboard inbound). Material slots: Buoy<Colour> (Red, Green, Yellow, Black, White), BuoyFrame, Lantern,
Light<Colour> (emissive), TankShell, TankRoof, TankStair, CraneSteel, CraneHouse, CraneDark, CraneYellow,
LightAviation (emissive), Box<Colour> (the ships' container slots). The cranes are generic, not particular machines;
the stacks' heights and colours are drawn at random (assumed: a busy block).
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
    "TankShell": (0.88, 0.88, 0.86), "TankRoof": (0.74, 0.74, 0.72), "TankStair": (0.40, 0.40, 0.42),
    "CraneSteel": (0.55, 0.68, 0.80), "CraneHouse": (0.93, 0.93, 0.91), "CraneDark": (0.16, 0.16, 0.18),
    "CraneYellow": (0.93, 0.74, 0.10), "LightAviation": (1.0, 0.12, 0.08),
    "BoxRed": (0.62, 0.16, 0.12), "BoxBlue": (0.12, 0.28, 0.55), "BoxGreen": (0.18, 0.42, 0.25),
    "BoxGrey": (0.55, 0.56, 0.57), "BoxWhite": (0.86, 0.86, 0.84), "BoxOrange": (0.85, 0.45, 0.12)}
BOXES = ["BoxRed", "BoxBlue", "BoxGreen", "BoxGrey", "BoxWhite", "BoxOrange"]   # the ships' container slots
BOX_L, BOX_W, BOX_H, BAY_GAP, ROW_GAP = 12.19, 2.44, 2.59, 0.4, 0.30
TIER_P = [0.08, 0.10, 0.15, 0.24, 0.26, 0.17]    # stack height 0-5: assumed, a busy automated block
STS_BOOM_M, YARD_SPAN_M, YARD_HEIGHT_M, BULK_HEIGHT_M = 50.0, 30.0, 25.0, 40.0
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


def _beam(m, mat, a, b, w, h=None):
    """A box beam from a to b (w wide, h deep; h = w by default)."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    d = b - a
    length = float(np.linalg.norm(d))
    if length < 1e-6:
        return
    yaw = math.atan2(d[1], d[0])
    if abs(d[2]) / length > 0.9:                     # a leg: a tube reads better
        tube(m, mat, a, b, w / 2, seg=8)
        return
    if abs(d[2]) > 1e-6:                             # inclined: a tube
        tube(m, mat, a, b, w / 2, seg=8)
        return
    box(m, mat, (a + b) / 2, (length, w, h or w), rot_z=yaw)


def sts_crane(boom_z=STS_BOOM_M):
    """A container ship-to-shore crane: x along the boom (+x over the water), y along the rails, z up, origin at the
    portal's centre on the ground. Portal 30 m between the rails (gauge) and 18 m between the legs along them, the
    boom at boom_z from 25 m behind (backreach) to 65 m out (outreach), the A-frame and its stays, the machinery
    house, the trolley and the spreader, an aviation light on the apex. Generic, not a particular crane."""
    m = Mesh()
    g2, l2 = 15.0, 9.0
    for sx in (-1, 1):
        for sy in (-1, 1):
            _beam(m, "CraneSteel", (sx * g2, sy * l2, 1.5), (sx * g2, sy * l2, boom_z - 2), 2.2)
            box(m, "CraneDark", (sx * g2, sy * l2, 0.75), (4.0, 3.0, 1.5))            # the bogies
        _beam(m, "CraneSteel", (sx * g2, -l2, 13.0), (sx * g2, l2, 13.0), 1.6)          # sill beams
        _beam(m, "CraneSteel", (sx * g2, -l2, boom_z - 2), (sx * g2, l2, boom_z - 2), 2.0)
    for sy in (-1, 1):
        _beam(m, "CraneSteel", (-g2, sy * l2, boom_z - 2), (g2, sy * l2, boom_z - 2), 2.0)
        _beam(m, "CraneSteel", (-g2, sy * l2, 13.0), (g2, sy * l2, 13.0), 1.4)
    for sy in (-2.6, 2.6):                                                              # the boom's two girders
        box(m, "CraneSteel", (20.0, sy, boom_z + 1.0), (90.0, 1.4, 3.0))
    for x in range(-24, 66, 6):
        box(m, "CraneSteel", (x, 0, boom_z + 2.4), (0.5, 5.2, 0.4))
    apex = np.array([-g2 + 3.0, 0, boom_z + 30.0])
    for sy in (-l2, l2):
        _beam(m, "CraneSteel", (-g2, sy, boom_z - 2), apex, 1.6)
        _beam(m, "CraneSteel", (g2 - 6, sy, boom_z - 2), apex, 1.4)
    for x_end in (64.0, 35.0, -24.0):                                                   # the stays
        _beam(m, "CraneSteel", apex, (x_end, 0, boom_z + 2.5), 0.5)
    box(m, "CraneHouse", (-17.0, 0, boom_z + 6.0), (12.0, 8.0, 5.0))                    # machinery house
    box(m, "CraneHouse", (28.0, 0, boom_z - 2.0), (6.0, 6.0, 3.0))                      # the trolley ...
    box(m, "CraneHouse", (26.0, 3.5, boom_z - 4.5), (3.0, 2.5, 2.5))                    # ... and its cabin
    for sy in (-1.2, 1.2):
        _beam(m, "CraneDark", (28.0, sy, boom_z - 3.5), (28.0, sy, boom_z - 26.0), 0.12)
    box(m, "CraneYellow", (28.0, 0, boom_z - 26.5), (12.2, 2.4, 1.0))                   # spreader
    sphere(m, "LightAviation", apex + np.array([0, 0, 1.0]), 0.6, nu=10, nv=6)
    return m


def yard_crane(span=YARD_SPAN_M, height=YARD_HEIGHT_M):
    """A rail-mounted yard gantry over a container block: x across the block (the span), y along the rails, origin at
    the centre on the ground; two portal frames 14 m apart along the rails, the girders, the trolley and its cabin."""
    m = Mesh()
    s2, l2 = span / 2, 7.0
    for sy in (-l2, l2):
        for sx in (-s2, s2):
            _beam(m, "CraneSteel", (sx, sy - 2.5, 1.0), (sx, sy, height - 1.5), 1.2)
            _beam(m, "CraneSteel", (sx, sy + 2.5, 1.0), (sx, sy, height - 1.5), 1.2)
            box(m, "CraneDark", (sx, sy, 0.5), (2.0, 7.0, 1.0))
        _beam(m, "CraneSteel", (-s2 - 3, sy, height - 1.0), (s2 + 3, sy, height - 1.0), 1.6, 2.4)
    for sx in (-s2, s2):
        _beam(m, "CraneSteel", (sx, -l2, height - 1.0), (sx, l2, height - 1.0), 1.4)
    box(m, "CraneHouse", (s2 * 0.3, 0, height - 2.6), (5.0, 2 * l2 + 1.5, 2.0))       # the trolley
    box(m, "CraneHouse", (s2 * 0.3 + 3.0, l2 - 1.5, height - 5.0), (2.5, 2.5, 2.5))
    box(m, "CraneYellow", (s2 * 0.3, 0, height * 0.45), (2.4, 12.2, 0.8))
    for sy in (-1.5, 1.5):
        _beam(m, "CraneDark", (s2 * 0.3, sy, height - 3.6), (s2 * 0.3, sy, height * 0.45 + 0.4), 0.1)
    return m


def bulk_crane(height=BULK_HEIGHT_M):
    """A bulk machine on rails (a stacker-reclaimer, or an unloader at a quay): x along the boom, y along the rails;
    a portal on the rails, a slewing tower, a boom 45 m out at `height` and a counterweight arm."""
    m = Mesh()
    for sx in (-5, 5):
        for sy in (-6, 6):
            _beam(m, "CraneSteel", (sx, sy, 1.0), (0.6 * sx, 0.6 * sy, 9.0), 1.0)
            box(m, "CraneDark", (sx, sy, 0.5), (2.0, 4.0, 1.0))
    box(m, "CraneSteel", (0, 0, 9.5), (9.0, 9.0, 1.4))
    tube(m, "CraneSteel", (0, 0, 10), (0, 0, height * 0.55), 2.2, seg=12)
    box(m, "CraneHouse", (0, 0, height * 0.55 + 2.0), (8.0, 6.0, 4.0))
    _beam(m, "CraneSteel", (2.0, 0, height * 0.55 + 1.0), (45.0, 0, height * 0.75), 1.6)
    _beam(m, "CraneSteel", (0, 0, height * 0.55 + 4.0), (0, 0, height), 1.0)
    _beam(m, "CraneSteel", (0, 0, height), (45.0, 0, height * 0.75 + 0.5), 0.35)
    _beam(m, "CraneSteel", (-2.0, 0, height * 0.55 + 1.0), (-18.0, 0, height * 0.6), 1.2)
    box(m, "CraneDark", (-18.0, 0, height * 0.6), (4.0, 4.0, 4.0))
    tube(m, "CraneYellow", (45.0, 0, height * 0.75 - 1.0), (47.0, 0, height * 0.75 - 1.0), 3.0, seg=14)  # bucket wheel
    sphere(m, "LightAviation", (0, 0, height + 0.6), 0.5, nu=10, nv=6)
    return m


TOWER_UNIT_M = 10.0      # a light tower's mesh is 10 m high; placements scale it to the structure's height


def light_tower(colours):
    """A light tower or beacon 10 m high (scaled per structure): a tapered column in horizontal daymark bands (top
    colour first, as Rijkswaterstaat lists them; six bands for two colours, else one), a gallery and the lantern
    housing on top; its lights are separate meshes placed at their heights."""
    m = Mesh()
    cs = colours or ["white"]
    n = 6 if len(cs) > 1 else 1
    bands = [f"Buoy{cs[(n - 1 - k) % len(cs)].capitalize()}" for k in range(n)]   # bottom up; top band = colours[0]
    h = TOWER_UNIT_M - 1.2
    for k, mat in enumerate(bands):
        z0, z1 = k * h / n, (k + 1) * h / n
        tube(m, mat, (0, 0, z0), (0, 0, z1), 0.9 - 0.35 * z0 / h, 0.9 - 0.35 * z1 / h, seg=16)
    tube(m, "BuoyFrame", (0, 0, h), (0, 0, h + 0.12), 0.95, seg=16)                    # the gallery
    tube(m, "Lantern", (0, 0, h + 0.12), (0, 0, h + 1.0), 0.4, seg=12)
    tube(m, "Lantern", (0, 0, h + 1.0), (0, 0, h + 1.2), 0.45, 0.05, seg=12)
    box(m, "CraneDark", (0, 0, -0.25), (2.4, 2.4, 0.5))
    return m


def light_point(colour):
    """A light as a small emissive sphere (0.4 m) for placing at its height on its structure."""
    m = Mesh()
    sphere(m, f"Light{colour.capitalize()}", (0, 0, 0), 0.4, nu=12, nv=8)
    return m


def container_segment(rows, seed):
    """A 50 m segment of an automated stacking block: four 40 ft bays along x (the rails), `rows` rows across y, each
    stack 0-5 containers high (TIER_P), colours from the ships' palette; origin at the segment's centre on the
    ground. Variants by seed."""
    rng = np.random.default_rng(1000 + 37 * rows + seed)
    m = Mesh()
    for bay in range(4):
        x = (bay - 1.5) * (BOX_L + BAY_GAP)
        for r in range(rows):
            y = (r - (rows - 1) / 2) * (BOX_W + ROW_GAP)
            tiers = int(rng.choice(6, p=TIER_P))
            for k in range(tiers):
                box(m, BOXES[int(rng.integers(len(BOXES)))], (x, y, BOX_H * (k + 0.5)),
                    (BOX_L - 0.06, BOX_W - 0.04, BOX_H - 0.04))
    return m


def segment_name(rows, seed):
    return f"SM_CCPort_Stack{rows:02d}_{seed}"


CRANES = {"sts": ("SM_CCPort_CraneSTS", sts_crane, {"boom_z": STS_BOOM_M}),
          "yard": ("SM_CCPort_CraneYard", yard_crane, {"span": YARD_SPAN_M, "height": YARD_HEIGHT_M}),
          "bulk": ("SM_CCPort_CraneBulk", bulk_crane, {"height": BULK_HEIGHT_M})}


# CARLA scales a static mesh prop by one factor (static.prop.mesh's scale): a placement's stretch (a tank's height to its
# diameter, a light tower's height to its width, a crane's height to its span) is built into a variant of the mesh,
# in steps of STRETCH_STEP (about 7 %), and the placement keeps one factor
STRETCH_STEP = 1.07


def stretched(mesh, sx, sy, sz):
    """A copy of mesh with its vertices scaled by (sx, sy, sz) (normals by the inverse, renormalised)."""
    out = Mesh()
    s = np.array([sx, sy, sz], np.float32)
    for mat, (vs, ns, uvs, ids, _) in mesh.parts.items():
        for v, n, uv, ix in zip(vs, ns, uvs, ids):
            nn = n / s
            nn = nn / np.maximum(np.linalg.norm(nn, axis=1, keepdims=True), 1e-9)
            out.add(mat, v * s, nn, uv, ix - ix.min() if len(ix) else ix)
    return out


def quantise(r):
    """r rounded to a power of STRETCH_STEP (1.0 stays 1.0)."""
    return round(STRETCH_STEP ** round(math.log(r) / math.log(STRETCH_STEP)), 3) if r > 0 else 1.0


def uniform(name, scale):
    """(variant name, (rx, ry, rz) built into it, the placement's one scale factor) for a stretched placement
    (sx, sy, sz): the factor is sx, the rest is built in (quantised)."""
    sx, sy, sz = (float(v) for v in scale)
    r = (1.0, quantise(sy / sx), quantise(sz / sx))
    if r == (1.0, 1.0, 1.0):
        return name, r, sx
    return f"{name}_y{round(r[1] * 100)}_z{round(r[2] * 100)}", r, sx


def crane_scale(inst):
    """The instance's scale (x, y, z) on its mesh: yard gantries stretched to their runway's span; heights by z."""
    if inst["mesh"] == "sts":
        return (1.0, 1.0, round(inst["height_m"] / STS_BOOM_M, 3))
    if inst["mesh"] == "yard":
        return (round(inst["span_m"] / YARD_SPAN_M, 3), 1.0, round(inst["height_m"] / YARD_HEIGHT_M, 3))
    return (1.0, 1.0, round(inst["height_m"] / BULK_HEIGHT_M, 3))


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
    base = {"SM_CCPort_Tank": tank()}

    def variant(name, scale, kind):
        """The variant of a base mesh for a stretched placement (written once); (its name, the one scale factor)."""
        vname, r, u = uniform(name, scale)
        if vname not in info:
            info[vname] = {"kind": kind, "of": name, "stretch": r,
                           "triangles": write_glb(stretched(base[name], *r), out / f"{vname}.glb")}
        return vname, u
    tanks = []
    for t in cat["tanks"]:
        d, h = float(t["diameter_m"]), float(t.get("height_m") or 10.0)
        vname, u = variant("SM_CCPort_Tank", (d, d, h), "tank")
        used[t["id"]] = vname
        tanks.append({"mesh": vname, "x": t["x"], "y": t["y"], "z": 0.0, "yaw_deg": 0.0, "scale": u,
                      "ground_m_nap": t.get("ground_m_nap"), "source": t["id"]})
    placements = []
    for kind, (name, fn, kw) in CRANES.items():
        base[name] = fn(**kw)
        info[name] = {"kind": f"crane_{kind}", "defaults": kw, "triangles": write_glb(base[name], out / f"{name}.glb")}
    stacks = []
    for seg in cat.get("container_blocks", []):
        name = segment_name(seg["rows"], seg["seed"])
        if name not in info:
            info[name] = {"kind": "container_stack", "rows": seg["rows"], "seed": seg["seed"],
                          "triangles": write_glb(container_segment(seg["rows"], seg["seed"]), out / f"{name}.glb")}
        stacks.append({"mesh": name, "x": seg["x"], "y": seg["y"], "yaw_deg": seg["yaw_deg"], "source": seg["source"]})
    lights = []
    for s in cat.get("light_structures", []):
        name = f"SM_CCPort_LightTower_{''.join(c.capitalize() for c in (s['colours'] or ['white']))}"
        if name not in info:
            base[name] = light_tower(s["colours"])
            info[name] = {"kind": "light_tower", "colours": s["colours"], "unit_height_m": TOWER_UNIT_M,
                          "triangles": write_glb(base[name], out / f"{name}.glb")}
        w = round(min(2.5, max(0.6, s["height_m"] / 20.0)), 3)
        vname, u = variant(name, (w, w, round(s["height_m"] / TOWER_UNIT_M, 3)), "light_tower")
        lights.append({"mesh": vname, "x": s["x"], "y": s["y"], "z": 0.0, "yaw_deg": 0.0,
                       "scale": u, "source": s["id"]})
        for li in s["lights"]:
            col = li["colour"] if li["colour"] in ("red", "green", "white", "yellow") else "white"
            pname = f"SM_CCPort_LightPoint_{col.capitalize()}"
            if pname not in info:
                info[pname] = {"kind": "light", "colour": col, "triangles": write_glb(light_point(col), out / f"{pname}.glb")}
            z = li["height_m"] if li["height_m"] else s["height_m"] - 0.6     # no height: on the top
            lights.append({"mesh": pname, "x": s["x"], "y": s["y"], "z": round(z, 2), "yaw_deg": li["bearing_deg"] or 0.0,
                           "scale": 1.0, "source": s["id"], "light": li})
    for inst in cat.get("crane_instances", []):
        vname, u = variant(CRANES[inst["mesh"]][0], crane_scale(inst), "crane_" + inst["mesh"])
        placements.append({"mesh": vname, "x": inst["x"], "y": inst["y"],
                           "yaw_deg": inst["yaw_deg"], "scale": u, "source": inst["source"],
                           "assumed": inst["assumed"]})
    (out / "port_meshes.json").write_text(json.dumps({"meshes": info, "uses": used, "crane_placements": placements,
                                                     "stack_placements": stacks, "light_placements": lights,
                                                     "tank_placements": tanks},
                                                    indent=1))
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


def figure_lights(catalogue, out_dir, name="port_lights"):
    """The tile's fixed light structures at their heights, one of each kind and height, with their lights, as a PNG
    and an interactive HTML with Plotly embedded."""
    import plotly.graph_objects as go
    cat = json.loads(Path(catalogue).expanduser().read_text())
    seen, traces, notes, x = set(), [], [], 0.0
    for s in sorted(cat["light_structures"], key=lambda s: -s["height_m"]):
        key = (s["kind"], tuple(s["colours"]), s["height_m"])
        if key in seen:
            continue
        seen.add(key)
        w = min(2.5, max(0.6, s["height_m"] / 20.0))
        traces += _traces(light_tower(s["colours"]), (x, 0, 0), (w, w, s["height_m"] / TOWER_UNIT_M))
        for li in s["lights"]:
            col = li["colour"] if li["colour"] in ("red", "green", "white", "yellow") else "white"
            z = li["height_m"] if li["height_m"] else s["height_m"] - 0.6
            traces += _traces(light_point(col), (x + 1.4 * w, 0, z), (1.6, 1.6, 1.6))
        brg = next((li["bearing_deg"] for li in s["lights"] if li["bearing_deg"]), None)
        notes.append(dict(x=x, y=0, z=-7.5, text=f"{s['kind'].replace('_', ' ')}<br>{s['height_m']:.0f} m"
                          + (f"<br>{brg:.0f}°" if brg else ""), showarrow=False, font=dict(size=11, color="#0b0b0b")))
        x += 9.0
    fig = go.Figure(traces)
    k = 1.0
    fig.update_layout(title=dict(text=f"Fixed lights of tile {cat['tile']} (Rijkswaterstaat's marks, tools/port_mesh.py): "
                                      f"{len(cat['light_structures'])} structures, their daymarks and lights at "
                                      "their heights (leading lines with their bearings)", x=0.01, font=dict(size=15)),
                      scene=dict(aspectmode="data", xaxis_visible=False, yaxis_visible=False, zaxis_visible=False,
                                 camera=dict(eye=dict(x=0.0, y=-0.55, z=0.1), center=dict(x=0, y=0, z=-0.05),
                                             projection=dict(type="orthographic")),
                                 annotations=notes, bgcolor="#fcfcfb"),
                      paper_bgcolor="#fcfcfb", showlegend=False, height=600, width=1500,
                      margin=dict(l=0, r=0, t=50, b=0), font=dict(family="Helvetica, Arial"))
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    fig.write_html(out / f"{name}.html", include_plotlyjs=True, full_html=True)
    fig.write_image(out / f"{name}.png", scale=1.5)
    print(f"wrote {out / name}.{{png,html}}")


def figure_cranes(out_dir, name="port_cranes"):
    """The three crane meshes at one scale, the ship-to-shore crane with the KCS container ship (230 m) alongside, as
    a PNG and an interactive HTML with Plotly embedded."""
    import plotly.graph_objects as go
    from coupledcarla import shipmodel as sm
    from tools import ship_mesh
    traces = []
    traces += _traces(sts_crane(), (0, 0, 0), (1, 1, 1))
    ship, f, info = ship_mesh.build_ship(sm.KCS)
    turned = Mesh()
    turned.extend(ship, offset=(52.0, -20.0, 0.0), rot_z=math.pi / 2)        # moored along the quay, under the boom
    colours = {**COLOURS, **ship_mesh.COLOURS}
    for mat, (v, n, uv, idx) in sorted(turned.merged().items()):
        r, g, b = (int(255 * c) for c in colours[mat])
        tri = idx.reshape(-1, 3)
        traces.append(go.Mesh3d(x=v[:, 0], y=v[:, 1], z=v[:, 2], i=tri[:, 0], j=tri[:, 1], k=tri[:, 2],
                                color=f"rgb({r},{g},{b})", flatshading=True, hoverinfo="skip",
                                lighting=dict(ambient=0.55, diffuse=0.8, specular=0.05, roughness=0.9)))
    traces += _traces(yard_crane(), (-75.0, 0, 0), (1, 1, 1))
    traces += _traces(bulk_crane(), (-150.0, 0, 0), (1, 1, 1))
    traces.append(go.Mesh3d(x=[22, 120, 120, 22], y=[-150, -150, 110, 110], z=[0] * 4, i=[0, 0], j=[1, 2], k=[2, 3],
                            color="rgb(70,120,160)", opacity=0.3, hoverinfo="skip"))
    traces.append(go.Mesh3d(x=[-200, 22, 22, -200], y=[-150, -150, 110, 110], z=[0] * 4, i=[0, 0], j=[1, 2],
                            k=[2, 3], color="rgb(190,186,176)", opacity=0.5, hoverinfo="skip"))
    notes = [dict(x=0, y=0, z=95, text="ship-to-shore crane<br>(boom at 50 m, 65 m outreach)", showarrow=False),
             dict(x=-75, y=0, z=38, text="yard gantry<br>(span 30 m, 25 m)", showarrow=False),
             dict(x=-150, y=0, z=52, text="bulk machine on rails<br>(40 m)", showarrow=False),
             dict(x=60, y=-130, z=30, text="KCS, 230 m", showarrow=False)]
    for nt in notes:
        nt["font"] = dict(size=12, color="#0b0b0b")
    fig = go.Figure(traces)
    k = 1.55                       # orthographic: the scene box's size, not the camera's distance, sets the zoom
    fig.update_layout(title=dict(text="Port cranes for the twin (tools/port_mesh.py), with a 230 m container ship for "
                                      "scale; generic machines, placed from OSM", x=0.01, font=dict(size=15)),
                      scene=dict(aspectmode="manual", aspectratio=dict(x=320 / 200 * k, y=260 / 200 * k, z=95 / 200 * k), xaxis_visible=False, yaxis_visible=False, zaxis_visible=False,
                                 camera=dict(eye=dict(x=0.36, y=-0.5, z=0.3), center=dict(x=0, y=0, z=-0.05),
                                             projection=dict(type="orthographic")),
                                 annotations=notes, bgcolor="#fcfcfb"),
                      paper_bgcolor="#fcfcfb", showlegend=False, height=640, width=1500,
                      margin=dict(l=0, r=0, t=50, b=0), font=dict(family="Helvetica, Arial"))
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    fig.write_html(out / f"{name}.html", include_plotlyjs=True, full_html=True)
    fig.write_image(out / f"{name}.png", scale=1.5)
    print(f"wrote {out / name}.{{png,html}}")


def figure_stacks(tile_dir, out_dir, name="port_stacks"):
    """Where the container stacks and cranes go: (left) the segments and yard gantries drawn over the aerial photo of
    the container terminals, to check that they land on the real blocks; (right) one block in 3D, six segments with
    its two gantries. PNG and interactive HTML with Plotly embedded."""
    import base64
    import plotly.graph_objects as go
    from plotly.subplots import make_subplots
    d = Path(tile_dir).expanduser()
    cat = json.loads((d / "port_objects.json").read_text())
    cov = json.loads((d / "coverage.json").read_text())
    x0, y0, x1, y1 = cov["box_rd"]
    segs = cat["container_blocks"]
    fig = make_subplots(rows=1, cols=2, column_widths=[0.55, 0.45], horizontal_spacing=0.02,
                        specs=[[{"type": "xy"}, {"type": "scene"}]],
                        subplot_titles=(f"{len(segs)} stack segments (orange) and {sum(i['mesh'] == 'yard' for i in cat['crane_instances'])} "
                                        "yard gantries (blue) on the aerial photo", "One block in 3D: six segments, two gantries"))
    img = base64.b64encode((d / "photo_overview.jpg").read_bytes()).decode()
    fig.add_layout_image(dict(source=f"data:image/jpeg;base64,{img}", xref="x", yref="y", x=x0, y=y1, sizex=x1 - x0,
                              sizey=y1 - y0, sizing="stretch", layer="below"), row=1, col=1)

    def outline(x, y, yaw, length, width):
        u = np.array([math.sin(math.radians(yaw)), math.cos(math.radians(yaw))])
        v = np.array([u[1], -u[0]])
        c = np.array([x, y])
        pts = [c + u * sl * length / 2 + v * sw * width / 2 for sl, sw in ((-1, -1), (1, -1), (1, 1), (-1, 1), (-1, -1))]
        return [p[0] for p in pts] + [None], [p[1] for p in pts] + [None]
    sx, sy = [], []
    for s in segs:
        a, b = outline(s["x"], s["y"], s["yaw_deg"], 4 * (BOX_L + BAY_GAP), s["rows"] * (BOX_W + ROW_GAP))
        sx += a
        sy += b
    fig.add_trace(go.Scattergl(x=sx, y=sy, mode="lines", line=dict(color="#ff8c1a", width=1), fill="toself",
                               fillcolor="rgba(255,140,26,0.35)", name="stack segments"), row=1, col=1)
    yd = [i for i in cat["crane_instances"] if i["mesh"] == "yard"]
    fig.add_trace(go.Scattergl(x=[i["x"] for i in yd], y=[i["y"] for i in yd], mode="markers", name="yard gantries",
                               marker=dict(color="#4da6ff", size=5, line=dict(color="#0b0b0b", width=0.5))), row=1, col=1)
    xs = [s["x"] for s in segs]
    ys = [s["y"] for s in segs]
    pad = 150
    fig.update_xaxes(range=[min(xs) - pad, max(xs) + pad], showticklabels=False, showgrid=False, zeroline=False,
                     row=1, col=1)
    fig.update_yaxes(range=[min(ys) - pad, max(ys) + pad], showticklabels=False, showgrid=False, zeroline=False,
                     scaleanchor="x", row=1, col=1)
    # right: a 10-row block of six segments with two gantries over it
    rows, n = 10, 6
    seg_len = 4 * (BOX_L + BAY_GAP)
    for k in range(n):
        for tr in _traces(container_segment(rows, k % 4), ((k - (n - 1) / 2) * seg_len, 0, 0), (1, 1, 1)):
            fig.add_trace(tr, row=1, col=2)
    span = rows * (BOX_W + ROW_GAP) + 2 * CRANE_LEG_M_MESH
    for xg in (-seg_len * 1.2, seg_len * 1.3):
        g = yard_crane(span=span, height=YARD_HEIGHT_M)
        turned = Mesh()
        turned.extend(g, offset=(xg, 0, 0), rot_z=math.pi / 2)          # the span across the rows
        for tr in _traces(turned, (0, 0, 0), (1, 1, 1)):
            fig.add_trace(tr, row=1, col=2)
    fig.update_layout(scene=dict(aspectmode="data", xaxis_visible=False, yaxis_visible=False, zaxis_visible=False,
                                 camera=dict(eye=dict(x=0.75, y=-1.55, z=1.0)), bgcolor="#fcfcfb"),
                      title=dict(text=f"Container stacks of tile {cat['tile']} (tools/port_objects.py, tools/port_mesh.py): "
                                      "automated stacking blocks under the yard crane runways", x=0.01, font=dict(size=15)),
                      paper_bgcolor="#fcfcfb", plot_bgcolor="#fcfcfb", height=640, width=1500, showlegend=False,
                      margin=dict(l=10, r=10, t=70, b=10), font=dict(family="Helvetica, Arial"))
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    fig.write_html(out / f"{name}.html", include_plotlyjs=True, full_html=True)
    fig.write_image(out / f"{name}.png", scale=1.5)
    print(f"wrote {out / name}.{{png,html}}")


CRANE_LEG_M_MESH = 1.6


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
        figure_cranes(sys.argv[4] if len(sys.argv) > 4 else "docs/img")
        figure_lights(sys.argv[1], sys.argv[4] if len(sys.argv) > 4 else "docs/img")
        figure_stacks(Path(sys.argv[1]).expanduser().parent, sys.argv[4] if len(sys.argv) > 4 else "docs/img")
    build(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else "build/port")
