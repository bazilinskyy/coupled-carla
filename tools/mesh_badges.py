"""Pick the triangles of the Sprinter's raised badges from tools/ue_mesh_badges.py dumps, and where the disc goes.

    python -m tools.mesh_badges DUMP_DIR T_MercedesSprinter_Details03_d.png > DUMP_DIR/edit.json

The badges are separate shells (connected components) of the mesh, found by their UV island in the Details03
material and by where they sit: the star inside its chrome ring at the front, the eight letters at the rear. Any
other count stops it (a changed asset needs a look first). The disc: the star's own plane (its least-variance axis),
1.1 cm in front of the star's centre (just proud of the ring's inner edge), 9.05 cm radius (the ring's inner edge is
8.9 cm), coloured by the UV of a grille slat next to it, same material section. Needs numpy, scipy, pillow.
"""
import json
import sys
from pathlib import Path

import numpy as np

STAR_UV = (0.905, 0.335, 0.995, 0.43)     # star island in T_MercedesSprinter_Details03_*
RING_UV = (0.77, 0.31, 0.835, 0.37)       # its chrome ring
LETTERS_UV = (0.19, 0.65, 0.41, 0.69)     # the rear-door model name


def load(p):
    b = Path(p).read_bytes()
    nv, nt = np.frombuffer(b[:8], "<i4")
    o = 8
    V = np.frombuffer(b[o:o + 12 * nv], "<f4").reshape(nv, 3).astype(float)
    o += 12 * nv
    T = np.frombuffer(b[o:o + 12 * nt], "<i4").reshape(nt, 3)
    o += 12 * nt
    M = np.frombuffer(b[o:o + 4 * nt], "<i4")
    o += 4 * nt
    U = np.frombuffer(b[o:o + 24 * nt], "<f4").reshape(nt, 3, 2)
    return V, T, M, U


def inside(u0, u1, box):
    return u0[0] >= box[0] and u0[1] >= box[1] and u1[0] <= box[2] and u1[1] <= box[3]


def plan(path):
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    V, T, M, U = load(path)
    nv = len(V)
    r = np.concatenate([T[:, 0], T[:, 1], T[:, 2]])
    c = np.concatenate([T[:, 1], T[:, 2], T[:, 0]])
    _n, lab = connected_components(coo_matrix((np.ones(len(r)), (r, c)), shape=(nv, nv)), directed=False)
    tl = lab[T[:, 0]]
    lo, hi = V.min(0), V.max(0)
    star, ring, lets = [], [], []
    for k in np.unique(tl):
        s = np.where(tl == k)[0]
        uu = U[s].reshape(-1, 2)
        u0, u1 = uu.min(0), uu.max(0)
        cx = V[np.unique(T[s])][:, 0].mean()
        if inside(u0, u1, STAR_UV) and cx > hi[0] - 40:
            star.append(s)
        elif inside(u0, u1, RING_UV) and cx > hi[0] - 40:
            ring.append(s)
        elif inside(u0, u1, LETTERS_UV) and cx < lo[0] + 20 and len(s) < 2000:
            lets.append(s)
    if (len(star), len(ring), len(lets)) != (1, 1, 8):
        raise SystemExit(f"{path}: star {len(star)} ring {len(ring)} letters {len(lets)} shells, expected 1 1 8")
    P = V[np.unique(T[star[0]])]
    C = P.mean(0)
    _w, vec = np.linalg.eigh(np.cov((P - C).T))
    nrm = vec[:, 0] if vec[0, 0] > 0 else -vec[:, 0]           # facing forward (+x)
    rv = np.unique(T[ring[0]])
    mat = int(np.bincount(M[star[0]]).argmax())
    cand = []
    for k in np.unique(tl):
        s = np.where(tl == k)[0]
        if len(s) > 12 or M[s[0]] != mat:
            continue
        Q = V[np.unique(T[s])]
        uu = U[s].reshape(-1, 2)
        if Q[:, 0].min() > hi[0] - 25 and abs(Q[:, 1].mean()) < 5 and 0.40 < uu[:, 0].min() and \
                uu[:, 0].max() < 0.56 and uu[:, 1].min() > 0.5:
            a = np.cross(V[T[s, 1]] - V[T[s, 0]], V[T[s, 2]] - V[T[s, 0]])
            i = s[np.argmax(np.linalg.norm(a, axis=1))]
            cand.append((float(np.linalg.norm(Q.mean(0)[1:] - C[1:])), U[i].mean(0).tolist()))
    cand.sort(key=lambda x: x[0])
    return {"delete": sorted(int(i) for s in star + lets for i in s), "star_tris": int(len(star[0])),
            "letter_tris": int(sum(len(s) for s in lets)), "n_tris": int(len(T)), "n_verts": int(nv),
            "normal": nrm.tolist(), "disc_centre": (C + nrm * 1.1).tolist(), "disc_radius": 9.05,
            "ring_vertex": int(rv[0]), "mat": mat, "grille_uv": cand[0][1]}


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    d = Path(argv[0])
    out = {k: plan(d / f"{k}_lod0.bin") for k in ("sk", "sm")}
    if len(argv) > 1:   # the disc's colour: the base colour under its UV should be the grille's dark
        from PIL import Image
        im = np.asarray(Image.open(argv[1]).convert("RGB")).astype(int)
        for k, e in out.items():
            x, y = int(e["grille_uv"][0] * im.shape[1]), int(e["grille_uv"][1] * im.shape[0])
            col = im[y - 2:y + 3, x - 2:x + 3].reshape(-1, 3).mean(0)
            print(f"{k}: disc base colour {col.round().tolist()}", file=sys.stderr)
    print(json.dumps(out))
    return 0


if __name__ == "__main__":
    sys.exit(main())
