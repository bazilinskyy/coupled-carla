"""Find makers' badges that are modelled into vehicle meshes, for tools/ue_mesh_badges.py to delete.

    python -m tools.mesh_badges pick DUMP_DIR > DUMP_DIR/edit.json      # the triangles to delete, per mesh and LOD
    python -m tools.mesh_badges shells DUMP.bin VIEW U0,V0,U1,V1 [DEPTH] # list the shells inside a box (new entries)

An emblem or a raised letter is nearly always its own shell (connected component) of the mesh, laid on a closed
surface: deleting the shell leaves the surface, never a hole. data/mesh_badges.json lists them per mesh, each as
boxes in the mesh's own frame (cm; x forward, y right, z up): a shell that lies wholly inside a box is part of the
badge ("largest": only the biggest shell in each box). "shells" and "tris" are what the boxes
must find in LOD 0: a mesh with any other count is left alone (a changed asset needs a look first), and none at all
means it is already clean. The coarser LODs are the same car with fewer
triangles and moved vertices: there a shell goes when it lies in a box grown by 0.6 cm and is nearer to the shells
that went from LOD 0 than to anything that stayed. "disc" (the large van's grille ring, open
behind its star) adds a plain disc in place of what went.

VIEW is front | rear | left | right, seen from outside; U to the viewer's right, V up. Needs numpy and scipy.
"""
import json
import sys
from pathlib import Path

import numpy as np

DATA = Path(__file__).resolve().parent.parent / "coupledcarla" / "data" / "mesh_badges.json"
LOD_PAD = 0.6          # cm
AXES = {"front": (-1, 1, 1, 0), "rear": (1, 1, -1, 0), "left": (-1, 0, -1, 1), "right": (1, 0, 1, 1)}
# view: sign and axis of U, sign and axis towards the viewer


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


def shells(V, T):
    """(shell number of each triangle, lowest corner of each shell, highest corner)"""
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    r, c = np.concatenate([T[:, 0], T[:, 1]]), np.concatenate([T[:, 1], T[:, 2]])
    _n, lab = connected_components(coo_matrix((np.ones(len(r)), (r, c)), shape=(len(V), len(V))), directed=False)
    _u, tl = np.unique(lab[T[:, 0]], return_inverse=True)
    tl = tl.reshape(-1)
    k = int(tl.max()) + 1 if len(tl) else 0
    lo, hi = np.full((k, 3), np.inf), np.full((k, 3), -np.inf)
    for i in range(3):
        np.minimum.at(lo, tl, V[T[:, i]])
        np.maximum.at(hi, tl, V[T[:, i]])
    return tl, lo, hi


def inside(lo, hi, boxes, pad=0.0, largest=False):
    """Which shells lie wholly inside one of the boxes; largest: only the biggest one of each box (a cross laid
    over the frame and the plate that stay)."""
    ok = np.zeros(len(lo), bool)
    for b in boxes:
        k = (lo >= np.array(b[:3]) - pad).all(1) & (hi <= np.array(b[3:]) + pad).all(1)
        if largest and k.any():
            size = np.where(k, np.linalg.norm(hi - lo, axis=1), -1.0)
            k = np.arange(len(lo)) == int(size.argmax())
        ok |= k
    return ok


def points(V, T, rows):
    return np.concatenate([V[np.unique(T[rows])], V[T[rows]].mean(1)])


def coarse(path, lod0, edits, gone):
    """plan() for a coarser LOD: gone, the triangles that went from the LOD 0 dump lod0."""
    from scipy.spatial import cKDTree
    V0, T0, _m, _u = load(lod0)
    kept = np.setdiff1d(np.arange(len(T0)), gone)
    was, stays = cKDTree(points(V0, T0, gone)), cKDTree(points(V0, T0, kept))
    V, T, _m, _u = load(path)
    tl, lo, hi = shells(V, T)
    out, what = [], {}
    for e in edits:
        n = 0
        for i in np.where(inside(lo, hi, e["boxes"], LOD_PAD))[0]:
            s = np.where(tl == i)[0]
            p = points(V, T, s)
            if was.query(p)[0].mean() < stays.query(p)[0].mean():
                out += s.tolist()
                n += len(s)
        what[e["what"]] = n
    if not out:
        return None
    return {"delete": sorted(set(out)), "n_tris": int(len(T)), "n_verts": int(len(V)), "what": what}


def plan(path, edits):
    """The edit of a dumped LOD 0: {"delete": [...], "n_tris", "n_verts", "what": {...}, "disc"?} or None when the
    mesh holds none of the badges any more."""
    V, T, _M, _U = load(path)
    tl, lo, hi = shells(V, T)
    out, what, wrong = [], {}, []
    for e in edits:
        ok = inside(lo, hi, e["boxes"], largest=bool(e.get("largest")))
        s = np.where(ok[tl])[0]
        what[e["what"]] = len(s)
        if (int(ok.sum()), len(s)) != (e["shells"], e["tris"]):
            wrong.append(f"{e['what']}: {int(ok.sum())} shells {len(s)} triangles, expected {e['shells']} {e['tris']}")
        out.append(s)
    if not sum(what[e["what"]] for e in edits if not e.get("largest")):
        return None    # clean ("largest" always finds something: the plate or frame that stayed)
    if wrong:
        raise ValueError("; ".join(wrong))
    r = {"delete": sorted({int(i) for s in out for i in s}), "n_tris": int(len(T)), "n_verts": int(len(V)),
         "what": what}
    for e in edits:
        if e.get("disc"):
            d = dict(e["disc"])
            keep = np.setdiff1d(np.arange(len(T)), np.array(r["delete"], int))
            v = np.unique(T[keep])
            d["bone_vertex"] = int(v[np.argmin(np.linalg.norm(V[v] - np.array(d["bones_at"]), axis=1))])
            r["disc"] = d
    return r


def pick(dump_dir, data=None):
    data = data or json.loads(DATA.read_text(encoding="utf-8"))
    d, out = Path(dump_dir), {}
    for path, m in data["meshes"].items():
        n = path.rsplit("/", 1)[-1]
        lods, lod0 = {int(p.stem.rsplit("lod", 1)[1]): p for p in d.glob(f"{n}_lod*.bin")}, None
        for lod, p in sorted(lods.items()):
            if lod == 0:
                try:
                    r = lod0 = plan(p, m["edits"])
                except ValueError as err:
                    print(f"WRONG {n}: {err}; left alone, look at it", file=sys.stderr)
                    break
            else:
                r = coarse(p, lods[0], m["edits"], np.array(lod0["delete"])) if lod0 else None
            print(f"{n} LOD{lod}: {'already clean' if r is None else r['what']}", file=sys.stderr)
            if r:
                out.setdefault(path, {})[str(lod)] = r
        if not lods:
            print(f"{n}: not dumped", file=sys.stderr)
    return out


def list_shells(path, view, box, depth=60.0):
    V, T, M, _U = load(path)
    tl, lo, hi = shells(V, T)
    su, au, sd, ad = AXES[view]
    u0, u1 = (lo[:, au], hi[:, au]) if su > 0 else (-hi[:, au], -lo[:, au])
    front = hi[:, ad] if sd > 0 else -lo[:, ad]
    ok = (u0 >= box[0]) & (u1 <= box[2]) & (lo[:, 2] >= box[1]) & (hi[:, 2] <= box[3]) & (front > front.max() - depth)
    for i in np.where(ok)[0]:
        s = tl == i
        print(f"{int(s.sum()):6d} triangles, slot {int(np.bincount(M[s]).argmax())}, box "
              f"{[round(float(x) - 0.05, 2) for x in lo[i]] + [round(float(x) + 0.05, 2) for x in hi[i]]}")


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if len(argv) == 2 and argv[0] == "pick":
        print(json.dumps(pick(argv[1])))
    elif len(argv) in (4, 5) and argv[0] == "shells":
        list_shells(argv[1], argv[2], [float(x) for x in argv[3].split(",")], *map(float, argv[4:]))
    else:
        print(__doc__)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
