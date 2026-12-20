"""Check a built map's parked bikes as they will stand, from scenery.json and the real meshes (no CARLA server).

    python tools/parked_bike_audit.py maps/tue_campus_twin maps/eindhoven_twin [--json out.json]
    python tools/parked_bike_audit.py maps/x --props OTHER/tools      # the bike mesh of another checkout

For every parked bike (our Dutch bikes, CARLA's SM_Ebike / SM_RoadBike) it reports:
  clip_pairs      pairs of bikes whose surfaces share a 2 cm voxel at 5 or more points (they touch or cross): the
                  Dutch bike's real mesh (tools/street_props.dutch_bike, sampled every ~1 cm and voxelised), CARLA's
                  bikes as their bounding boxes (coupledcarla/data/parked_bike_meshes.json); independent of the
                  boxes streetlife.BikeSpace places them by
  stand_clips     bikes whose mesh goes into a bike stand's hoop (street_props.nietjes, the same way)
  wall_clips      bikes with 5 or more mesh points inside a building footprint (twin_buildings.json, else
                  buildings.json), below 2.5 m
  tight_pitch     side-by-side neighbours (yaw within 20 degrees, lateral offset < 1 m, along < 0.5 m) closer than
                  0.65 m, the Dutch one-level rack minimum (CROW, Fietsparkeren 2010, V3/V4: hart-op-hart 65 cm)
  outside_box     bikes outside the map's box (meta.json bbox) or within 3 m of its edge
  far_from_map    bikes with no other scenery item within 25 m (a bike park on a bare plain)
  row_steps       side-by-side neighbours whose heights differ by more than 8 cm (one floating or sunk, as snapped)
  same_in_row     share of neighbours in a row (side by side, as tight_pitch but < 1.2 m) with the very same mesh
                  (model and colour), and the longest run of one mesh
  lean            per Dutch frame: the side the bike leans to and the side its kickstand is on (Unreal +y/-y)
Exit status 0; the numbers are for before/after comparisons.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
VOX = 0.02          # m
HITS = 5            # points in another bike's voxels to count a clip
CROW_PITCH = 0.65   # m
STEP = 0.08         # m: two bikes side by side in a row whose feet differ more than this (one floats or is sunk)


def _props(props_dir):
    sys.path.insert(0, str(props_dir))
    sys.path.insert(1, str(Path(props_dir).parent))
    import street_props  # noqa: E402
    return street_props


def surface_points(mesh, spacing=0.01, seed=0):
    """Points on a street_props Mesh's triangles about spacing apart, in Unreal's frame (x, -y, z)."""
    rng = np.random.default_rng(seed)
    out = []
    for V, _N, _UV, I in mesh.merged().values():
        V = V.astype(float)
        tri = V[I.reshape(-1, 3)]
        area = 0.5 * np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1)
        n = np.maximum(1, np.ceil(area / spacing ** 2)).astype(int)
        idx = np.repeat(np.arange(len(tri)), n)
        a, b = rng.random(len(idx)), rng.random(len(idx))
        flip = a + b > 1
        a[flip], b[flip] = 1 - a[flip], 1 - b[flip]
        t = tri[idx]
        out.append(t[:, 0] + (t[:, 1] - t[:, 0]) * a[:, None] + (t[:, 2] - t[:, 0]) * b[:, None])
        out.append(V)
    P = np.concatenate(out)
    P[:, 1] *= -1
    return P


def box_points(ext, off, step=0.02):
    """The surface of a bounding box (half extents ext about off, from the ground up) as points."""
    lo, hi = np.array(off) - np.array(ext), np.array(off) + np.array(ext)
    axes = [np.arange(lo[k], hi[k] + 1e-9, step) for k in range(3)]
    g = np.stack(np.meshgrid(*axes, indexing="ij"), -1).reshape(-1, 3)
    edge = np.zeros(len(g), bool)
    for k in range(3):
        edge |= (np.abs(g[:, k] - lo[k]) < step / 2) | (np.abs(g[:, k] - hi[k]) < step / 2)
    return g[edge]


class Shape:
    """A mesh's points and a dilated voxel set of them (local frame: Unreal x forward, y right, z up, pivot 0)."""

    def __init__(self, pts, dilate=0):
        self.pts = pts
        q = np.floor(pts / VOX).astype(np.int64)
        self.lo = q.min(0) - dilate
        dims = q.max(0) - self.lo + 1 + dilate
        occ = np.zeros(dims, bool)
        for dx in range(-dilate, dilate + 1):
            for dy in range(-dilate, dilate + 1):
                for dz in range(-dilate, dilate + 1):
                    k = q - self.lo + (dx, dy, dz)
                    occ[k[:, 0], k[:, 1], k[:, 2]] = True
        self.occ, self.dims = occ, dims
        self.r = float(np.hypot(np.abs(pts[:, 0]).max(), np.abs(pts[:, 1]).max()))

    def hits(self, pts_local):
        q = np.floor(pts_local / VOX).astype(np.int64) - self.lo
        ok = np.all((q >= 0) & (q < self.dims), axis=1)
        q = q[ok]
        return int(self.occ[q[:, 0], q[:, 1], q[:, 2]].sum())


def to_world(pts, x, y, z, yaw):
    r = math.radians(yaw)
    c, s = math.cos(r), math.sin(r)
    return np.column_stack((x + c * pts[:, 0] - s * pts[:, 1], y + s * pts[:, 0] + c * pts[:, 1], z + pts[:, 2]))


def to_local(pts, x, y, z, yaw):
    r = math.radians(yaw)
    c, s = math.cos(r), math.sin(r)
    dx, dy = pts[:, 0] - x, pts[:, 1] - y
    return np.column_stack((c * dx + s * dy, -s * dx + c * dy, pts[:, 2] - z))


def shapes(sp):
    """{mesh name prefix: Shape} of the bikes and stands the audit knows."""
    out = {}
    for men in (False, True):
        m, _ = sp.dutch_bike("FrameBlack", not men)
        out["SM_CC_NL_BikeMen_" if men else "SM_CC_NL_Bike_"] = Shape(surface_points(m))
    try:
        m, _ = sp.dutch_bike("FrameBlack", True, ebike=True)
        out["SM_CC_NL_Bike_E_"] = Shape(surface_points(m))
    except TypeError:       # a street_props without e-bikes
        pass
    for name, n in (("SM_CC_NL_Nietje_x1", 1), ("SM_CC_NL_Nietje_x3", 3), ("SM_CC_NL_Nietje_x6", 6)):
        m, _ = sp.nietjes(n)
        out[name] = Shape(surface_points(m), dilate=0)
    try:
        data = json.loads((ROOT / "coupledcarla" / "data" / "parked_bike_meshes.json").read_text())
        for mesh, e in data.get("meshes", {}).items():
            if e.get("1.0"):
                out[mesh] = Shape(box_points(e["1.0"]["ext"], [e["1.0"]["off"][0], e["1.0"]["off"][1],
                                                               e["1.0"]["off"][2]]))
    except (OSError, ValueError, KeyError):
        pass
    for k in out:
        if k.startswith("SM_CC_NL_Bike"):       # tests' and the after-check's points: a lighter sample
            out[k].sub = out[k].pts[np.random.default_rng(1).choice(len(out[k].pts), min(6000, len(out[k].pts)),
                                                                     replace=False)]
        else:
            out[k].sub = out[k].pts[::max(1, len(out[k].pts) // 6000)]
    return out


def shape_of(name, sh):
    for k in sorted(sh, key=len, reverse=True):
        if name.startswith(k) or name == k:
            return sh[k]
    return None


def lean_sides(sp):
    """{frame: (lean side, kickstand side)}: +1 = Unreal +y (the bike's right), -1 = Unreal -y (its left)."""
    out = {}
    for men in (False, True):
        m, _ = sp.dutch_bike("FrameBlack", not men)
        P = surface_points(m, 0.02)
        top = P[P[:, 2] > 0.85]
        V = m.parts["Chrome"][0]
        foot = None
        for v in V:     # the kickstand's foot: the lowest chrome vertex behind the bottom bracket, off the centre
            v = np.asarray(v, float)
            low = v[(v[:, 2] < 0.04) & (v[:, 0] < -0.15) & (v[:, 0] > -0.4)]
            if len(low):
                foot = low.mean(0)
        lean = int(np.sign(top[:, 1].mean()))
        stand = int(np.sign(-foot[1])) if foot is not None else 0       # model y -> Unreal -y
        out["men" if men else "step-through"] = {"lean": lean, "kickstand": stand, "lean_m": float(top[:, 1].mean())}
    return out


def audit(mdir, sh, sp=None):
    mdir = Path(mdir)
    sc = json.loads((mdir / "scenery.json").read_text())
    names = [m.rsplit(".", 1)[-1] for m in sc["meshes"]]
    items = [it for it in sc["items"] if it]
    bikes, stands, others = [], [], []
    for it in items:
        n = names[it[0]]
        if "_NL_Bike" in n or n in ("SM_Ebike", "SM_RoadBike"):     # SM_CC_NL_Bike_E_*: the e-bikes
            bikes.append((n, float(it[1]), float(it[2]), float(it[3]), float(it[4])))
        elif n.startswith("SM_CC_NL_Nietje"):
            stands.append((n, float(it[1]), float(it[2]), float(it[3]), float(it[4])))
        else:
            others.append((float(it[1]), float(it[2])))
    rep = {"map": mdir.name, "bikes": len(bikes)}
    grid = {}
    for i, b in enumerate(bikes):
        grid.setdefault((int(b[1] // 3), int(b[2] // 3)), []).append(i)

    def near(x, y, r):
        for a in range(int((x - r) // 3), int((x + r) // 3) + 1):
            for c in range(int((y - r) // 3), int((y + r) // 3) + 1):
                yield from grid.get((a, c), ())
    clips, clipped = 0, set()
    tight, row_pairs, row_same, steps = 0, 0, 0, 0
    nxt = {}
    for i, (n, x, y, z, yaw) in enumerate(bikes):
        si = shape_of(n, sh)
        for j in near(x, y, 2.6):
            if j <= i:
                continue
            m, x2, y2, z2, yaw2 = bikes[j]
            d = math.hypot(x2 - x, y2 - y)
            sj = shape_of(m, sh)
            if si is None or sj is None or d > si.r + sj.r + 0.05:
                continue
            if si.hits(to_local(to_world(sj.sub, x2, y2, z2, yaw2), x, y, z, yaw)) >= HITS:
                clips += 1
                clipped.update((i, j))
            dyaw = abs((yaw2 - yaw + 180) % 360 - 180)
            if dyaw < 20:
                r = math.radians(yaw)
                along = abs((x2 - x) * math.cos(r) + (y2 - y) * math.sin(r))
                lat = abs(-(x2 - x) * math.sin(r) + (y2 - y) * math.cos(r))
                if along < 0.5 and lat < 1.0 and lat < CROW_PITCH:
                    tight += 1
                if along < 0.5 and lat < 1.2:
                    row_pairs += 1
                    steps += abs(z2 - z) > STEP
                    row_same += n == m
                    nxt.setdefault(i, []).append(j)
    # longest run of one mesh along rows (chains of side-by-side neighbours)
    longest = 1
    for i in nxt:
        run, cur, seen = 1, i, {i}
        while True:
            same = [j for j in nxt.get(cur, ()) if bikes[j][0] == bikes[i][0] and j not in seen]
            if not same:
                break
            cur = same[0]
            seen.add(cur)
            run += 1
        longest = max(longest, run)
    # stands
    s_clip = 0
    sgrid = {}
    for k, s in enumerate(stands):
        sgrid.setdefault((int(s[1] // 3), int(s[2] // 3)), []).append(k)
    for n, x, y, z, yaw in bikes:
        sb = shape_of(n, sh)
        if sb is None:
            continue
        wp = to_world(sb.sub, x, y, z, yaw)
        hit = False
        for a in (-1, 0, 1):
            for c in (-1, 0, 1):
                for k in sgrid.get((int(x // 3) + a, int(y // 3) + c), ()):
                    sn, sx, sy, sz, syaw = stands[k]
                    ss = shape_of(sn, sh)
                    if ss is not None and math.hypot(sx - x, sy - y) < ss.r + sb.r and \
                            ss.hits(to_local(wp, sx, sy, sz, syaw)) >= HITS:
                        hit = True
        s_clip += hit
    # walls
    w_clip = 0
    try:
        from shapely.geometry import MultiPoint, Polygon
        from shapely.prepared import prep
        from shapely.strtree import STRtree
        sys.path.insert(0, str(ROOT))
        from coupledcarla import clipcheck, inbuildings
        src = inbuildings.footprints_path(mdir) or mdir / "buildings.json"
        polys = []
        for *_b, ring in clipcheck.load_buildings(src) if src.exists() else []:
            g = Polygon(ring)
            polys.append(g if g.is_valid else g.buffer(0))
        tree = STRtree(polys) if polys else None
        for n, x, y, z, yaw in bikes:
            sb = shape_of(n, sh)
            if tree is None or sb is None:
                break
            wp = to_world(sb.sub[sb.sub[:, 2] < 2.5], x, y, z, yaw)
            mp = MultiPoint(wp[:, :2])
            cand = [polys[k] for k in tree.query(mp.envelope)]
            if cand and sum(sum(1 for p in mp.geoms if prep(g).contains(p)) for g in cand) >= HITS:
                w_clip += 1
        rep["walls_from"] = src.name if src.exists() else None
    except ImportError:
        rep["walls_from"] = None
    # the map's box and its other scenery
    out_box = far = 0
    meta = json.loads((mdir / "meta.json").read_text()) if (mdir / "meta.json").exists() else {}
    bbox = meta.get("bbox")
    corners = None
    if bbox:
        try:
            sys.path.insert(0, str(ROOT))
            from coupledcarla.geo import Geo
            g = Geo(str(mdir / "geo.net.xml"))
        except Exception:  # noqa: BLE001
            g = None
        if g is not None:
            corners = [g.to_carla(la, lo) for la, lo in ((bbox[0], bbox[1]), (bbox[0], bbox[3]), (bbox[2], bbox[3]),
                                                         (bbox[2], bbox[1]))]
    ogrid = {}
    for x, y in others:
        ogrid.setdefault((int(x // 25), int(y // 25)), []).append((x, y))
    for n, x, y, z, yaw in bikes:
        if corners:
            from shapely.geometry import Point, Polygon
            if not Polygon(corners).buffer(-3.0).contains(Point(x, y)):
                out_box += 1
        if not any(math.hypot(ox - x, oy - y) <= 25 for a in (-1, 0, 1) for c in (-1, 0, 1)
                   for ox, oy in ogrid.get((int(x // 25) + a, int(y // 25) + c), ())):
            far += 1
    meshes = {}
    for b in bikes:
        meshes[b[0]] = meshes.get(b[0], 0) + 1
    rep.update({"clip_pairs": clips, "clipped_bikes": len(clipped), "stand_clips": s_clip, "wall_clips": w_clip,
                "tight_pitch": tight, "row_pairs": row_pairs, "row_steps": steps,
                "same_in_row": round(row_same / row_pairs, 3) if row_pairs else None, "longest_run": longest,
                "outside_box": out_box if corners else None, "far_from_map": far, "stands": len(stands),
                "meshes": dict(sorted(meshes.items(), key=lambda kv: -kv[1]))})
    if sp is not None:
        rep["lean"] = lean_sides(sp)
    return rep


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("maps", nargs="+")
    ap.add_argument("--props", default=str(ROOT / "tools"), help="folder of the street_props.py whose meshes to use")
    ap.add_argument("--json")
    a = ap.parse_args(argv)
    sp = _props(a.props)
    sh = shapes(sp)
    reps = []
    for m in a.maps:
        if not (Path(m) / "scenery.json").exists():
            continue
        r = audit(m, sh, sp)
        reps.append(r)
        print(json.dumps({k: v for k, v in r.items() if k != "meshes"}))
    if a.json:
        Path(a.json).write_text(json.dumps(reps, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
