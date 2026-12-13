"""The coupled-carla flying birds as glTF meshes, made with numpy (no third-party model, so licence-clean): one mesh
per species of coupledcarla/data/birds.json (herring gull, feral pigeon, carrion crow, jackdaw, common swift,
common starling, white stork), wings spread, legs tucked (the stork's trailing).

    python tools/bird_mesh.py OUT_DIR          # writes SM_CCBird_<Mesh>.glb and birds_meshes.json

Each mesh: a lofted body (elliptical sections from the tail base to the crown), a bill, eyes, a tail plate and two
wings (cambered airfoil plates, tapered and swept per species; the crow's and stork's with five separated primaries,
"fingers"). Sizes are the species' length and wingspan of birds.json (field-guide means), x forward, y left, z up in
metres, origin on the wings' hinge line at the shoulders (the flight model's position). The plumage is painted into
vertex colours (COLOR_0, linear): gull wing tips black with white mirrors, the pigeon's two wing bars and dark tail
band, the stork's black flight feathers, the jackdaw's grey nape. Material slots: Feather (vertex colour) and Eye.

The wingbeat is not in the mesh: the material (tools/ue_bird_assets.py) turns every wing vertex about the shoulder
hinge in its world position offset. For that each vertex carries TEXCOORD_1 = (s, u): s its distance from the hinge
along the span in metres (0 off the wings), u = s / semi-span (0 at the shoulder, 1 at the tip).
"""
import json
import math
import struct
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
BIRDS = ROOT / "coupledcarla" / "data" / "birds.json"


def lin(rgb):
    """sRGB 0-1 -> linear."""
    c = np.asarray(rgb, float)
    return np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4)


class Mesh:
    """Triangles grouped by material slot, with vertex colours and the wing coordinates (TEXCOORD_1)."""

    def __init__(self):
        self.parts = {}

    def add(self, mat, v, n, col, uv1, idx):
        p = self.parts.setdefault(mat, [[], [], [], [], [], 0])
        v = np.asarray(v, np.float32)
        p[0].append(v)
        p[1].append(np.asarray(n, np.float32))
        p[2].append(np.asarray(col, np.float32).reshape(-1, 3))
        p[3].append(np.asarray(uv1, np.float32).reshape(-1, 2))
        p[4].append(np.asarray(idx, np.uint32) + p[5])
        p[5] += len(v)

    def merged(self):
        return {m: tuple(np.concatenate(x) for x in p[:5]) for m, p in self.parts.items()}

    def triangles(self):
        return sum(sum(len(i) for i in p[4]) // 3 for p in self.parts.values())


def grid_normals(P):
    """Per-vertex normals of a (nu, nv, 3) grid surface (counter-clockwise u x v)."""
    du = np.gradient(P, axis=0)
    dv = np.gradient(P, axis=1)
    n = np.cross(du, dv)
    return n / np.maximum(1e-9, np.linalg.norm(n, axis=2, keepdims=True))


def grid_faces(nu, nv, flip=False, wrap_v=False):
    idx = []
    cols = nv if wrap_v else nv - 1
    for i in range(nu - 1):
        for j in range(cols):
            a, b = i * nv + j, i * nv + (j + 1) % nv
            c, d = (i + 1) * nv + j, (i + 1) * nv + (j + 1) % nv
            idx += [a, c, b, b, c, d] if not flip else [a, b, c, b, d, c]
    return np.asarray(idx, np.uint32)


def add_grid(m, mat, P, colours, uv1=None, flip=False, wrap_v=False):
    nu, nv = P.shape[:2]
    n = grid_normals(P)
    if flip:
        n = -n
    uv = np.zeros((nu * nv, 2)) if uv1 is None else uv1.reshape(-1, 2)
    m.add(mat, P.reshape(-1, 3), n.reshape(-1, 3), colours.reshape(-1, 3), uv, grid_faces(nu, nv, flip, wrap_v))


def sphere(m, mat, c, r, col, nu=8, nv=10):
    th = np.linspace(0, math.pi, nu)
    ph = np.linspace(0, 2 * math.pi, nv, endpoint=False)
    T, H = np.meshgrid(th, ph, indexing="ij")
    P = np.stack([np.sin(T) * np.cos(H), np.sin(T) * np.sin(H), np.cos(T)], axis=2) * r + np.asarray(c)
    add_grid(m, mat, P, np.broadcast_to(lin(col), P.shape).copy(), wrap_v=True, flip=True)


# -- the parts ------------------------------------------------------------------------------------------------

def body(m, sp, paint):
    """Loft along x: (x, half width, half height, centre z) stations from sp["body"] (fractions of the length)."""
    L = sp["length_m"]
    st = np.asarray(sp["body"], float)            # [[x/L, w/L, h/L, z/L], ...] tail base .. crown
    nx, nr = 26, 16
    xs = np.linspace(st[0, 0], st[-1, 0], nx)
    w = np.interp(xs, st[:, 0], st[:, 1])
    h = np.interp(xs, st[:, 0], st[:, 2])
    zc = np.interp(xs, st[:, 0], st[:, 3])
    a = np.linspace(0, 2 * math.pi, nr, endpoint=False)
    P = np.zeros((nx, nr, 3))
    P[:, :, 0] = xs[:, None] * L
    P[:, :, 1] = (w[:, None] * L) * np.cos(a)[None, :]
    P[:, :, 2] = (zc[:, None] + h[:, None] * np.sin(a)[None, :]) * L
    # close both ends with a point
    tip0 = np.array([xs[0] * L - 0.004, 0, zc[0] * L])
    tip1 = np.array([xs[-1] * L + 0.25 * h[-1] * L, 0, zc[-1] * L])
    P = np.concatenate([np.repeat(tip0[None, None], nr, 1), P, np.repeat(tip1[None, None], nr, 1)], 0)
    C = np.zeros_like(P)
    for i in range(P.shape[0]):
        for j in range(nr):
            C[i, j] = paint("body", P[i, j])
    add_grid(m, "Feather", P, C, wrap_v=True, flip=True)
    # bill: a cone from the face forwards
    bx = xs[-1] * L + 0.15 * h[-1] * L
    bl, bw, bz = sp["bill"]["length"] * L, sp["bill"]["width"] * L, zc[-1] * L - 0.25 * h[-1] * L
    nb = 8
    rings = []
    for k, t in enumerate(np.linspace(0, 1, 5)):
        r = bw * (1 - t) ** 0.8 + 0.0008
        rings.append([[bx + t * bl, r * math.cos(q), bz - 0.15 * bl * t ** 2 * sp["bill"].get("hook", 0.0)
                       + r * 0.75 * math.sin(q)] for q in np.linspace(0, 2 * math.pi, nb, endpoint=False)])
    P = np.asarray(rings)
    C = np.broadcast_to(lin(sp["colours"]["bill"]), P.shape).copy()
    add_grid(m, "Feather", P, C, wrap_v=True, flip=True)
    # eyes
    ex = xs[-1] * L - 0.35 * h[-1] * L
    ez = zc[-1] * L + 0.25 * h[-1] * L
    ew = np.interp(xs[-1] - 0.35 * h[-1], xs, w) * L
    for s in (1, -1):
        sphere(m, "Eye", (ex, s * ew * 0.92, ez), max(0.0025, 0.012 * L), sp["colours"].get("eye", (0.02, 0.02, 0.02)))


def planform(sp, u):
    """(leading edge x, trailing edge x, z of the chord line) at span fraction u of one wing (metres)."""
    wg = sp["wing"]
    span2 = sp["span_m"] / 2
    c0 = wg["root_chord"] * sp["span_m"]
    le = np.interp(u, wg["le_u"], np.asarray(wg["le_x"]) * span2)
    te = np.interp(u, wg["te_u"], np.asarray(wg["te_x"]) * span2)
    te = np.minimum(te, le - 0.01 * c0)
    return le, te


def wing(m, sp, paint, side):
    """One wing as two cambered surfaces (upper, lower) on a (span, chord) grid; side +1 left, -1 right."""
    wg = sp["wing"]
    L = sp["length_m"]
    root_y = wg["root_y"] * L
    semi = sp["span_m"] / 2 - root_y
    u_end = 1.0 if not wg.get("fingers") else wg["fingers"]["from_u"] + 0.02
    nu, nc = 18, 13
    us = np.linspace(0.0, u_end, nu) ** 1.0
    ps = 0.5 - 0.5 * np.cos(np.linspace(0, math.pi, nc))          # cosine spacing: dense at both edges
    up = np.zeros((nu, nc, 3))
    lo = np.zeros((nu, nc, 3))
    uv = np.zeros((nu, nc, 2))
    for i, u in enumerate(us):
        le, te = planform(sp, u)
        chord = le - te
        y = root_y + u * semi
        thick = (wg["thickness"][0] * (1 - u) + wg["thickness"][1] * u) * chord
        camber = wg["camber"] * chord * (1 - 0.6 * u)
        dz = wg.get("dihedral_deg", 0.0)
        z0 = math.tan(math.radians(dz)) * u * semi
        for j, p in enumerate(ps):
            x = le - p * chord
            yc = camber * 4 * p * (1 - p)
            t = thick * 2.6 * math.sqrt(max(p, 0.0)) * (1 - p) ** 1.4
            up[i, j] = (x, side * y, z0 + yc + 0.5 * t)
            lo[i, j] = (x, side * y, z0 + yc - 0.12 * t)
            uv[i, j] = (u * semi, u)
    Cu = np.array([[paint("wing_top", up[i, j], us[i], ps[j]) for j in range(nc)] for i in range(nu)])
    Cl = np.array([[paint("wing_under", lo[i, j], us[i], ps[j]) for j in range(nc)] for i in range(nu)])
    # winding: the upper surface faces +z
    add_grid(m, "Feather", up, Cu, uv, flip=(side < 0))
    add_grid(m, "Feather", lo, Cl, uv, flip=(side > 0))
    if wg.get("fingers"):
        fingers(m, sp, paint, side, root_y, semi)


def fingers(m, sp, paint, side, root_y, semi):
    """The separated outer primaries of broad-winged birds (crow, stork): n tapered feathers fanning out from the
    hand's tip, each a thin cambered strip."""
    f = sp["wing"]["fingers"]
    u0 = f["from_u"]
    le0, te0 = planform(sp, u0)
    n = int(f["n"])
    for k in range(n):
        t = (k + 0.5) / n                       # along the hand's tip chord, leading to trailing
        x0 = le0 - t * (le0 - te0) * 0.9
        length = semi * (1 - u0) * (1.0 - 0.35 * abs(t - 0.35) ** 1.2) * f.get("length", 1.0)
        ang = math.radians(f["spread_deg"] * (t - 0.3))      # fan: the front ones forwards, the back ones back
        width = (le0 - te0) / n * 0.95
        ns, nw = 7, 3
        P = np.zeros((ns, nw, 3))
        Q = np.zeros((ns, nw, 3))
        uv = np.zeros((ns, nw, 2))
        for i, s in enumerate(np.linspace(0, 1, ns)):
            wdt = width * (1 - 0.65 * s ** 1.5)
            y = root_y + u0 * semi + s * length * math.cos(ang)
            xc = x0 + s * length * math.sin(ang)
            zc = math.tan(math.radians(sp["wing"].get("dihedral_deg", 0.0))) * (y - root_y) + \
                f.get("curl", 0.04) * length * s ** 2
            for j, q in enumerate(np.linspace(-0.5, 0.5, nw)):
                P[i, j] = (xc + q * wdt, side * y, zc + 0.002 * (1 - abs(q) * 2))
                Q[i, j] = (xc + q * wdt, side * y, zc - 0.001)
                us = (y - root_y) / semi
                uv[i, j] = ((y - root_y), min(1.0, us))
        Cu = np.array([[paint("wing_top", P[i, j], 1.0, 0.5) for j in range(nw)] for i in range(ns)])
        Cl = np.array([[paint("wing_under", Q[i, j], 1.0, 0.5) for j in range(nw)] for i in range(ns)])
        add_grid(m, "Feather", P, Cu, uv, flip=(side > 0))
        add_grid(m, "Feather", Q, Cl, uv, flip=(side < 0))


def tail(m, sp, paint):
    """A thin plate from the tail base backwards: square, rounded, fan, fork or wedge (sp["tail"])."""
    tl = sp["tail"]
    L = sp["length_m"]
    x0 = sp["body"][0][0] * L + 0.02 * L
    z0 = sp["body"][0][3] * L
    length = tl["length"] * L
    w0, w1 = tl["base_w"] * L, tl["end_w"] * L
    nl, nw = 7, 9
    P = np.zeros((nl, nw, 3))
    Q = np.zeros((nl, nw, 3))
    for i, s in enumerate(np.linspace(0, 1, nl)):
        half = w0 + (w1 - w0) * s
        for j, q in enumerate(np.linspace(-1, 1, nw)):
            shape = tl["shape"]
            if shape == "fork":
                ext = tl.get("fork", 0.35) * abs(q) ** 1.5
            elif shape == "round":
                ext = -0.18 * q * q
            elif shape == "wedge":
                ext = -0.3 * abs(q)
            else:
                ext = 0.0
            x = x0 - length * s * (1 + ext * s)
            z = z0 - 0.04 * length * s
            P[i, j] = (x, q * half, z + 0.0025)
            Q[i, j] = (x, q * half, z - 0.0015)
    Cu = np.array([[paint("tail_top", P[i, j], i / (nl - 1), (j / (nw - 1))) for j in range(nw)] for i in range(nl)])
    Cl = np.array([[paint("tail_under", Q[i, j], i / (nl - 1), (j / (nw - 1))) for j in range(nw)] for i in range(nl)])
    add_grid(m, "Feather", P, Cu, flip=True)
    add_grid(m, "Feather", Q, Cl, flip=False)


def legs(m, sp):
    """Legs trailing behind the tail (storks fly with them stretched back)."""
    lg = sp.get("legs")
    if not lg:
        return
    L = sp["length_m"]
    col = lin(sp["colours"]["legs"])
    for s in (1, -1):
        a = np.array([sp["body"][1][0] * L, s * 0.03 * L, sp["body"][1][3] * L - 0.05 * L])
        b = a + np.array([-lg["length"] * L, 0.0, -0.01 * L])
        nseg, nr = 6, 6
        P = np.zeros((nseg, nr, 3))
        for i, t in enumerate(np.linspace(0, 1, nseg)):
            c = a + (b - a) * t
            r = lg["r"] * L * (1.0 - 0.4 * t)
            for j, q in enumerate(np.linspace(0, 2 * math.pi, nr, endpoint=False)):
                P[i, j] = c + np.array([0.0, r * math.cos(q), r * math.sin(q)])
        add_grid(m, "Feather", P, np.broadcast_to(col, P.shape).copy(), wrap_v=True, flip=True)


# -- plumage ------------------------------------------------------------------------------------------------------

def painter(sp):
    """paint(region, point, u, p) -> linear RGB: the species' plumage (sp["colours"], sp["pattern"])."""
    c = {k: lin(v) for k, v in sp["colours"].items()}
    pat = sp.get("pattern") or {}
    L = sp["length_m"]
    xs = [s[0] for s in sp["body"]]

    def paint(region, pt, u=0.0, p=0.0):
        x, y, z = pt
        if region == "body":
            fx = (x / L - xs[0]) / (xs[-1] - xs[0])          # 0 tail base .. 1 crown
            col = c["back"] if z > 0.01 * L else c["belly"]
            if fx > pat.get("head_from", 0.82):
                col = c.get("head", col)
            if "nape" in c and pat.get("nape") and pat["nape"][0] < fx < pat["nape"][1] and z > -0.01 * L:
                col = c["nape"]
            if "throat" in c and fx > 0.8 and z < 0.0:
                col = c["throat"]
            if "neck" in c and pat.get("neck") and pat["neck"][0] < fx < pat["neck"][1]:
                col = c["neck"]
            if "rump" in c and fx < 0.12 and z > 0:
                col = c["rump"]
            return col
        if region in ("wing_top", "wing_under"):
            top = region == "wing_top"
            col = c["wing_top"] if top else c["wing_under"]
            rem = pat.get("remiges")          # flight feathers (trailing part of the wing) of their own colour
            if rem and p > rem["from_p"] - (0.25 * u if rem.get("widen") else 0.0):
                col = c["remiges_top" if top else "remiges_under"]
            tip = pat.get("tip")
            if tip and u >= tip["from_u"]:
                col = c["tip_top" if top else "tip_under"]
                for mu in tip.get("mirrors", []):      # white spots in the black tip (gulls)
                    if abs(u - mu) < 0.035 and 0.2 < p < 0.75:
                        col = c["mirror"]
            for bar in pat.get("bars", []) if top else []:     # the pigeon's two dark bars on the inner wing
                if bar["u"][0] <= u <= bar["u"][1] and abs(p - bar["p"]) < bar["w"]:
                    col = c["bar"]
            if pat.get("trailing") and p > 0.86 and top:
                col = c["trailing"]
            return col
        if region in ("tail_top", "tail_under"):
            col = c["tail_top" if region == "tail_top" else "tail_under"]
            band = pat.get("tail_band")
            if band and u > band:
                col = c["tail_band"]
            return col
        return c["back"]
    return paint


def make(sp):
    m = Mesh()
    paint = painter(sp)
    body(m, sp, paint)
    tail(m, sp, paint)
    wing(m, sp, paint, 1)
    wing(m, sp, paint, -1)
    legs(m, sp)
    return m


# -- glTF ------------------------------------------------------------------------------------------------------

def to_gltf_frame(v):
    """Model (x forward, y left, z up) -> glTF (x, z, -y): Unreal's glTF import then has x forward, y right, z up
    (as tools/drone_mesh.py, whose axis check tools/ue_drone_assets.py runs)."""
    v = np.asarray(v, np.float32)
    return np.stack([v[:, 0], v[:, 2], -v[:, 1]], axis=1)


def write_glb(mesh, path):
    parts = mesh.merged()
    blobs, views, accessors, prims, mats = [], [], [], [], []
    off = 0

    def push(arr, target, comp, typ, minmax=False):
        nonlocal off
        b = arr.tobytes()
        pad = (-len(b)) % 4
        blobs.append(b + b"\0" * pad)
        views.append({"buffer": 0, "byteOffset": off, "byteLength": len(b), **({"target": target} if target else {})})
        acc = {"bufferView": len(views) - 1, "componentType": comp, "count": len(arr), "type": typ}
        if minmax:
            acc["min"] = arr.min(axis=0).tolist()
            acc["max"] = arr.max(axis=0).tolist()
        accessors.append(acc)
        off += len(b) + pad
        return len(accessors) - 1
    for k, (mat, (v, n, col, uv1, idx)) in enumerate(sorted(parts.items())):
        vv, nn = to_gltf_frame(v), to_gltf_frame(n)
        nn = nn / np.maximum(1e-9, np.linalg.norm(nn, axis=1, keepdims=True))
        uv0 = np.stack([v[:, 0], v[:, 1]], axis=1).astype(np.float32)     # planar (unused by the material)
        a_pos = push(vv.astype(np.float32), 34962, 5126, "VEC3", True)
        a_nrm = push(nn.astype(np.float32), 34962, 5126, "VEC3")
        a_uv0 = push(uv0, 34962, 5126, "VEC2")
        a_uv1 = push(uv1.astype(np.float32), 34962, 5126, "VEC2")
        a_col = push(np.clip(col, 0, 1).astype(np.float32), 34962, 5126, "VEC3")
        a_idx = push(idx.astype(np.uint32), 34963, 5125, "SCALAR")
        mats.append({"name": mat, "pbrMetallicRoughness": {"baseColorFactor": [0.5, 0.5, 0.5, 1.0]}})
        prims.append({"attributes": {"POSITION": a_pos, "NORMAL": a_nrm, "TEXCOORD_0": a_uv0, "TEXCOORD_1": a_uv1,
                                     "COLOR_0": a_col}, "indices": a_idx, "material": k})
    name = Path(path).stem
    gltf = {"asset": {"version": "2.0", "generator": "coupled-carla tools/bird_mesh.py"},
            "scene": 0, "scenes": [{"nodes": [0]}], "nodes": [{"mesh": 0, "name": name}],
            "meshes": [{"name": name, "primitives": prims}], "materials": mats,
            "buffers": [{"byteLength": off}], "bufferViews": views, "accessors": accessors}
    js = json.dumps(gltf, separators=(",", ":")).encode()
    js += b" " * ((-len(js)) % 4)
    binb = b"".join(blobs)
    with open(path, "wb") as f:
        f.write(struct.pack("<III", 0x46546C67, 2, 12 + 8 + len(js) + 8 + len(binb)))
        f.write(struct.pack("<II", len(js), 0x4E4F534A) + js)
        f.write(struct.pack("<II", len(binb), 0x004E4942) + binb)
    return mesh.triangles()


def bounds(mesh):
    v = np.concatenate([p[0] for p in mesh.merged().values()])
    return v.min(axis=0), v.max(axis=0)


def build(out_dir, species=None):
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    data = json.loads(BIRDS.read_text())
    info = {}
    for key, sp in data["species"].items():
        mesh_name = sp["mesh"]
        if species and key not in species:
            continue
        m = make(sp)
        tris = write_glb(m, out / f"SM_CCBird_{mesh_name}.glb")
        lo, hi = bounds(m)
        info[mesh_name] = {"species": key, "triangles": tris, "min": lo.round(3).tolist(), "max": hi.round(3).tolist(),
                           "semi_span_m": round(sp["span_m"] / 2 - sp["wing"]["root_y"] * sp["length_m"], 3)}
        print(f"{mesh_name}: {tris} triangles, {hi[1] - lo[1]:.2f} m span, {hi[0] - lo[0]:.2f} m long")
    (out / "birds_meshes.json").write_text(json.dumps(info, indent=1))
    return info


if __name__ == "__main__":
    build(sys.argv[1] if len(sys.argv) > 1 else "build/birds", sys.argv[2:] or None)
