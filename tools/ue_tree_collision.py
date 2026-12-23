"""How far a tree's collision reaches at walking height, and trunk-sized collision for the trees where it is a crown.

Several of CARLA 1.0's legacy trees carry one generated hull or box over trunk and crown (SM_Pine01_B and SM_Ash01_B
7.7 m from the trunk at a walker's height, SM_QuercusRubra01_D 6.2 m): invisible walls across pavements and lanes, which
walkers and cars press into (2026-12-23: a quarter to a half of the trees of every twin reached over 1 m). In the
editor (a -nullrhi commandlet will do), with the project's content:

    UnrealEditor-Cmd CarlaUnreal.uproject -run=pythonscript -script="tools/ue_tree_collision.py list OUT.json"
    UnrealEditor-Cmd CarlaUnreal.uproject -run=pythonscript -script="tools/ue_tree_collision.py fix OUT.json [--save]"
    (--only=/Game/A/B.B,/Game/C.C: those meshes, in the catalogue or not)

list writes coupledcarla/data/tree_collision_1.0.json (scenery.tree_body reads it): {mesh: [[z, cx, cy, hx, hy], ...]},
the middle and half sides (m, at scale 1) of what its simple collision covers from the ground up to z. fix gives every
tree whose body is wider than FIX_RATIO of its height to a side a box round its trunk instead (its own surface at 0.7-1.4 m), and
leaves alone and names a tree whose trunk it cannot read (credible),
saves the assets only with --save; --boxes=FILE ({mesh: [centre x, y, half width, ...]} in m) writes these approved
boxes, each only where the trunk measured there is the same; run list again afterwards, and copy the assets to every
tree that packages.

    ... "tools/ue_tree_collision.py table OUT.json [--only=...]"

table compares, for every mesh the maps' sceneries, our data files, the CoupledCarla content and the twins' levels name,
what the simple collision covers between 0.3 and 1.8 m with what the mesh itself shows there, and prints those whose
body stands out more than EXCESS_M on a side (an invisible wall).

    ... "tools/ue_tree_collision.py visible OUT.json [--save] [--only=...]"

visible makes the meshes of VISIBLE (buildings and a fountain whose body stands 2-13 m out) collide with their own
triangles instead.
"""
import json
import math
import re
import sys

HEIGHTS = (1.85, 3.0, 4.5, 7.0)      # m of the mesh at scale 1: a walker's height on trees at scale 1, 0.62, 0.41, 0.26
FROM_M = 0.05
FIX_RATIO = 0.04                     # half a body's width at walking height over the tree's height: trunks are under it
KEEP = ("Cypress",)                  # leaves to the ground: their wide body is what is there
TRUNK = 0.010                        # a trunk's radius over its height, at least
OFF_M, HALF_M = 0.30, 0.60           # a trunk stands at its pivot and is no thicker: another reading is no trunk
EXCESS_M = 0.25                      # table: a body farther out than the mesh by this is an invisible wall
_B = "/Game/Carla/Static/Building/"
VISIBLE = (_B + "Buildings/BuildingComplete/00_LegacyAssets/00_IndividualComponents/Apt01/SM_Apt01_C.SM_Apt01_C",
           _B + "Buildings/BuildingComplete/00_LegacyAssets/SM_Apt28_A.SM_Apt28_A",
           _B + "Buildings/BuildingComplete/00_LegacyAssets/SM_Apt28_C.SM_Apt28_C",
           _B + "Buildings/BuildingComplete/00_LegacyAssets/SM_Skysc12.SM_Skysc12",
           _B + "Houses/00_LegacyAssets/SM_Mansion03.SM_Mansion03",
           _B + "SpecialBuildings/University/Medicine/SM_medicineBuilding02.SM_medicineBuilding02",
           "/Game/Carla/Static/Static/00_LegacyAssets/SM_Fountain_03.SM_Fountain_03")
N = r"(-?[\d.]+(?:e-?\d+)?)"


def shapes(text):
    """[("box", x, y, z, X, Y, Z) or ("convex", [(x, y, z), ...]) or ("capsule", x, y, z, R, L)] in m, from a
    KAggregateGeom's export_text (a box's own turn is left out: these are upright)."""
    out = []
    part = re.search(r"BoxElems=\((.*?)\),SphylElems=", text)
    for q in re.findall(rf"\(Center=\(X={N},Y={N},Z={N}\)(?:,Rotation=\([^)]*\))?,X={N},Y={N},Z={N}",
                        part.group(1) if part else ""):
        out.append(("box",) + tuple(float(v) / 100.0 for v in q))
    part = re.search(r"SphylElems=\((.*?)\),ConvexElems=", text)
    for q in re.findall(rf"\(Center=\(X={N},Y={N},Z={N}\).*?Radius={N},Length={N}", part.group(1) if part else ""):
        out.append(("capsule",) + tuple(float(v) / 100.0 for v in q))
    part = re.search(r"ConvexElems=\((.*)\),TaperedCapsuleElems=", text)
    for vs in re.findall(r"VertexData=\((.*?)\)\)", part.group(1) if part else ""):
        out.append(("convex", [tuple(float(v) / 100.0 for v in q)
                               for q in re.findall(rf"X={N},Y={N},Z={N}", vs + ")")]))
    return out


def cover(shs, top, low=FROM_M):
    """(cx, cy, hx, hy): the box (x, y; m) round what the shapes cover between low and top, or None."""
    xs, ys = [], []
    for s in shs:
        if s[0] == "convex":
            pts = [(x, y) for x, y, z in s[1] if low <= z <= top]
            for zc in (low, top):               # where the hull's edges cross the slice (all pairs: a hull's are among)
                for a in s[1]:
                    for b in s[1]:
                        if a[2] >= zc > b[2]:
                            t = (zc - b[2]) / (a[2] - b[2])
                            pts.append((b[0] + t * (a[0] - b[0]), b[1] + t * (a[1] - b[1])))
            xs += [p[0] for p in pts]
            ys += [p[1] for p in pts]
            continue
        _k, x, y, z, a, b = s[:6]
        hx, hy, hz = (a / 2, b / 2, s[6] / 2) if s[0] == "box" else (a, a, b / 2 + a)
        if z - hz < top and z + hz > low:
            xs += [x - hx, x + hx]
            ys += [y - hy, y + hy]
    if not xs:
        return None
    return ((min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2, (max(xs) - min(xs)) / 2, (max(ys) - min(ys)) / 2)


def solids(text):
    """shapes() with every box as the convex of its eight corners, turned as the box is (props stand askew in theirs)."""
    out = [s for s in shapes(text) if s[0] != "box"]
    part = re.search(r"BoxElems=\((.*?)\),SphylElems=", text)
    for q in re.findall(rf"\(Center=\(X={N},Y={N},Z={N}\)(?:,Rotation=\(Pitch={N},Yaw={N},Roll={N}\))?,X={N},Y={N},Z={N}",
                        part.group(1) if part else ""):
        x, y, z, pitch, yaw, roll, a, b, c = (float(v or 0.0) for v in q)
        (sp, cp), (sy, cy), (sr, cr) = ((math.sin(math.radians(v)), math.cos(math.radians(v))) for v in (pitch, yaw, roll))
        ax = ((cp * cy, cp * sy, sp), (sr * sp * cy - cr * sy, sr * sp * sy + cr * cy, -sr * cp),
              (-(cr * sp * cy + sr * sy), cy * sr - cr * sp * sy, cr * cp))          # FRotationMatrix's rows
        out.append(("convex", [tuple((o + sum(k * h / 2 * u[i] for k, h, u in zip(sg, (a, b, c), ax))) / 100.0
                                     for i, o in enumerate((x, y, z)))
                               for sg in ((i, j, k) for i in (-1, 1) for j in (-1, 1) for k in (-1, 1))]))
    part = re.search(r"SphereElems=\((.*?)\),BoxElems=", text)
    for q in re.findall(rf"\(Center=\(X={N},Y={N},Z={N}\),Radius={N}", part.group(1) if part else ""):
        x, y, z, rad = (float(v) / 100.0 for v in q)
        out.append(("capsule", x, y, z, rad, 0.0))
    return out


def seen(verts, tris, low, top):
    """(cx, cy, hx, hy): the box (x, y) round what a mesh's triangles show between low and top (m), or None."""
    x0 = y0 = 1e9
    x1 = y1 = -1e9
    for k in range(0, len(tris) - 2, 3):
        t = [verts[i] for i in tris[k:k + 3]]
        zs = [p[2] for p in t]
        if min(zs) > top or max(zs) < low:
            continue
        pts = [p for p in t if low <= p[2] <= top]
        for a, b in ((t[0], t[1]), (t[1], t[2]), (t[2], t[0])):
            for zc in (low, top):
                if (a[2] - zc) * (b[2] - zc) < 0:
                    u = (zc - a[2]) / (b[2] - a[2])
                    pts.append((a[0] + u * (b[0] - a[0]), a[1] + u * (b[1] - a[1])))
        for p in pts:
            x0, x1, y0, y1 = min(x0, p[0]), max(x1, p[0]), min(y0, p[1]), max(y1, p[1])
    return ((x0 + x1) / 2, (y0 + y1) / 2, (x1 - x0) / 2, (y1 - y0) / 2) if x1 >= x0 else None


def excess(body, mesh):
    """How far (m) the box body stands out beyond the box mesh on its worst side."""
    return max(abs(body[k] - mesh[k]) + body[k + 2] - mesh[k + 2] for k in (0, 1))


def profile(text):
    """[[z, cx, cy, hx, hy], ...] of HEIGHTS (cm precision), one row where they are all alike; [] without any."""
    rows = [[z] + [round(v, 2) for v in c] for z in HEIGHTS for c in [cover(shapes(text), z)] if c is not None]
    return rows[:1] if rows and all(r[1:] == rows[0][1:] for r in rows) else rows


def too_wide(name, rows, height):
    """Whether a tree's body (profile's rows) is a crown's, not a trunk's."""
    return bool(rows) and max(max(r[3:]) for r in rows) > FIX_RATIO * height and not any(k in name for k in KEEP)


def slice_points(verts, tris, heights, step=0.04):
    """[(x, y)] every step m along the cuts of a mesh's triangles (m) at these heights (SM_Ash01_B's trunk has six
    faces: the ends of its cuts alone are too few to tell it from the leaves round it)."""
    out = []
    for k in range(0, len(tris) - 2, 3):
        t = [verts[i] for i in tris[k:k + 3]]
        lo, hi = min(p[2] for p in t), max(p[2] for p in t)
        for zc in heights:
            if lo < zc < hi:
                cut = []
                for a, b in ((t[0], t[1]), (t[1], t[2]), (t[2], t[0])):
                    if (a[2] - zc) * (b[2] - zc) < 0:
                        u = (zc - a[2]) / (b[2] - a[2])
                        cut.append((a[0] + u * (b[0] - a[0]), a[1] + u * (b[1] - a[1])))
                if len(cut) == 2:
                    (ax, ay), (bx, by) = cut
                    n = max(2, math.ceil(math.hypot(bx - ax, by - ay) / step))
                    out += [(ax + (bx - ax) * i / n, ay + (by - ay) * i / n) for i in range(n + 1)]
    return out


def trunk(points, height):
    """(cx, cy, r) of a trunk from the points [(x, y)] of slices at breast height: what lies nearest to its middle in
    each of 12 directions is its surface, leaves and low branches lie farther out (SM_Ash01_B: 0.3 m, read as 0.74 m
    from all points within 1.5 m, 2026-12-23). At least TRUNK of the tree's height; credible() judges the rest."""
    lo = TRUNK * height
    near = [p for p in points if math.hypot(*p) < 1.5]
    near = near[::max(1, len(near) // 2000)]
    best = None
    for sx, sy in ((0.2 * i, 0.2 * j) for i in range(-3, 4) for j in range(-3, 4)):     # (a trunk may stand off its pivot)
        cx, cy = sx, sy
        for _ in range(4):
            ring = {}
            for x, y in near:
                d = math.hypot(x - cx, y - cy)
                k = int((math.atan2(y - cy, x - cx) + math.pi) / (2 * math.pi) * 12) % 12
                if k not in ring or d < ring[k][0]:
                    ring[k] = (d, x, y)
            if len(ring) < 7:
                break
            mid = sorted(v[0] for v in ring.values())[len(ring) // 2]
            own = [v for v in ring.values() if v[0] <= 1.8 * mid]
            cx, cy = ((min(v[k] for v in own) + max(v[k] for v in own)) / 2 for k in (1, 2))
            r = sorted(v[0] for v in own)[int(0.8 * (len(own) - 1))]
            # the roundest and fullest ring wins, near the pivot rather than far from it
            odd = sum(abs(v[0] - mid) for v in own) / len(own) / max(mid, 0.05) + 0.15 * (12 - len(own)) + 0.3 * math.hypot(cx, cy)
            if mid > 0.05 and (best is None or odd < best[0]):
                best = (odd, cx, cy, r)
    if best is None:
        return 0.0, 0.0, max(0.12, lo)
    _odd, cx, cy, r = best
    return cx, cy, max(0.12, lo, r)


SAME_M = 0.05               # --boxes: a trunk measured this close to the approved box is that trunk


def credible(cx, cy, r):
    """Whether that can be a tree's trunk: at its pivot, and not a ring of leaves or a branch."""
    return math.hypot(cx, cy) <= OFF_M and r <= HALF_M


def _editor(mode, path, save, only=(), boxes=None):
    import unreal
    here = __file__.replace("\\", "/").rsplit("/tools/", 1)[0]
    with open(here + "/coupledcarla/data/meshes_1.0.json", encoding="utf-8") as f:
        cat = json.load(f)["meshes"]
    if only:
        cat = {n: cat.get(n) or {"cat": "tree"} for n in only}
    out, done, left = {}, [], []
    for name, m in sorted(cat.items()):
        if m["cat"] != "tree":
            continue
        mesh = unreal.load_asset(name)
        body = mesh.get_editor_property("body_setup") if isinstance(mesh, unreal.StaticMesh) else None
        if body is None:
            continue
        h = 2.0 * m["ext"][2] if "ext" in m else mesh.get_bounds().box_extent.z / 50.0
        rows = profile(body.get_editor_property("agg_geom").export_text())
        if mode == "fix" and too_wide(name, rows, h):
            pts = []
            for k in range(mesh.get_num_sections(0)):
                vs, ts = unreal.ProceduralMeshLibrary.get_section_from_static_mesh(mesh, 0, k)[:2]
                pts += slice_points([(v.x / 100.0, v.y / 100.0, v.z / 100.0) for v in vs], list(ts), (0.7, 1.0, 1.4))
            cx, cy, r = trunk(pts, h)
            if not pts or not credible(cx, cy, r):
                left.append(name)
                print(f"TREECOLL {name.rsplit('.', 1)[-1]}: LEFT AS IT IS: no credible trunk ({cx:.2f}, {cy:.2f}, half "
                      f"{r:.2f} m from {len(pts)} points)")
                out[name] = rows
                continue
            if boxes is not None:          # the approved box itself: another machine's build lists the triangles in
                want = boxes.get(name)     # another order, which moved three pines' centres 1-3 cm (2026-12-23)
                if want is None or max(abs(a - b) for a, b in zip((cx, cy, r), want[:3])) > SAME_M:
                    left.append(name)
                    print(f"TREECOLL {name.rsplit('.', 1)[-1]}: LEFT AS IT IS: measured ({cx:.2f}, {cy:.2f}, half "
                          f"{r:.2f} m), approved {want}")
                    out[name] = rows
                    continue
                cx, cy, r = want[:3]
            geom = unreal.KAggregateGeom()
            geom.import_text(f"(BoxElems=((Center=(X={cx * 100:.3f},Y={cy * 100:.3f},Z={h * 50:.3f}),X={r * 200:.3f},"
                             f"Y={r * 200:.3f},Z={h * 100:.3f})))")
            body.modify()
            body.set_editor_property("agg_geom", geom)
            new = profile(body.get_editor_property("agg_geom").export_text())
            if save:
                mesh.modify()
                unreal.EditorAssetLibrary.save_loaded_asset(mesh, only_if_is_dirty=False)
            done.append(name)
            print(f"TREECOLL {name.rsplit('.', 1)[-1]}: {h:.1f} m tall, {rows[0][1:]} -> {new[0][1:] if new else None}"
                  f" from {len(pts)} points{', saved' if save else ''}")
            rows = new
        out[name] = rows
    with open(path, "w", encoding="utf-8") as f:
        f.write('{"carla": "1.0", "meshes": {\n' + ",\n".join(f"{json.dumps(k)}: {json.dumps(v)}"
                                                              for k, v in out.items()) + "\n}}\n")
    print(f"TREECOLL DONE {len(out)} trees, {len(done)} given a trunk, left as they are (no credible trunk): {left or 'none'}")


def _names(here):
    """Every static mesh the maps' sceneries, our data and code, the CoupledCarla content and the levels name."""
    import glob
    import unreal
    got = set()
    for f in glob.glob(here + "/maps/*/scenery.json") + glob.glob(here + "/coupledcarla/data/*.json") + \
            glob.glob(here + "/coupledcarla/*.py") + glob.glob(here + "/used*.json"):
        with open(f, encoding="utf-8", errors="ignore") as h:
            got |= set(re.findall(r"/Game/(?:Carla|CoupledCarla)/[\w/]+(?:\.\w+)?", h.read()))
    got = {g.split(".")[0] for g in got}
    reg = unreal.AssetRegistryHelpers.get_asset_registry()
    reg.search_all_assets(True)
    opt = unreal.AssetRegistryDependencyOptions(include_soft_package_references=False)
    for a in reg.get_assets_by_path("/Game/CoupledCarla", recursive=True):
        if str(a.asset_class_path.asset_name) == "StaticMesh":
            got.add(str(a.package_name))
    levels = set()
    for a in reg.get_assets_by_path("/Game/Carla/Maps/Twins", recursive=True):
        kind = str(a.asset_class_path.asset_name)
        if kind == "StaticMesh":
            got.add(str(a.package_name))
        elif kind == "World":
            levels.add(str(a.package_name))
    for lv in levels:
        got |= {str(d) for d in reg.get_dependencies(lv, opt) or [] if str(d).startswith("/Game/")}
    out = []
    for g in sorted(got):
        for a in reg.get_assets_by_package_name(g):
            if str(a.asset_class_path.asset_name) == "StaticMesh":
                out.append(f"{g}.{a.asset_name}")
    return out, len(levels)


def _table(path, only):
    import unreal
    here = __file__.replace("\\", "/").rsplit("/tools/", 1)[0]
    names, levels = (only, 0) if only else _names(here)
    print(f"BODYTABLE {len(names)} meshes, {levels} levels", flush=True)
    out = {}
    for n in names:
        try:
            mesh = unreal.load_asset(n)
            body = mesh.get_editor_property("body_setup")
            if body is None:
                out[n] = {"body": None}
                continue
            flag = str(body.get_editor_property("collision_trace_flag"))
            e = {"flag": flag.rsplit(".", 1)[-1].split(":")[0]}
            if "COMPLEX_AS_SIMPLE" in flag:           # collides with its own triangles
                out[n] = e
                continue
            c = cover(solids(body.get_editor_property("agg_geom").export_text()), 1.8, 0.3)
            e["body"] = c and [round(v, 2) for v in c]
            b = mesh.get_bounds()
            e["height"] = round((b.origin.z + b.box_extent.z) / 100.0, 2)
            if c is not None and max(c[2:]) > 0.1:
                lod = 0
                while lod < mesh.get_num_lods() - 1 and mesh.get_num_triangles(lod) > 60000:
                    lod += 1
                v = None
                for s in range(mesh.get_num_sections(lod)):
                    vs, ts = unreal.ProceduralMeshLibrary.get_section_from_static_mesh(mesh, lod, s)[:2]
                    q = seen([(p.x / 100.0, p.y / 100.0, p.z / 100.0) for p in vs], list(ts), 0.3, 1.8)
                    if q is not None:
                        v = q if v is None else _join(v, q)
                e["seen"], e["lod"] = v and [round(k, 2) for k in v], lod
                e["excess"] = round(excess(c, v), 2) if v else round(max(c[2:]), 2)
            out[n] = e
        except Exception as err:  # noqa: BLE001 - one odd mesh: named in the table
            out[n] = {"err": str(err)[:160]}
    with open(path, "w", encoding="utf-8") as f:
        json.dump(out, f)
    bad = sorted(((e["excess"], n) for n, e in out.items() if e.get("excess", 0) > EXCESS_M), reverse=True)
    for x, n in bad:
        print(f"BODYTABLE {x:.2f} m out: {n} body {out[n]['body']} seen {out[n]['seen']}")
    print(f"BODYTABLE DONE {len(out)} meshes, {len(bad)} with an invisible wall, "
          f"{sum('err' in e for e in out.values())} unread", flush=True)


def _visible(path, save, only):
    import unreal
    out = {}
    for n in only or VISIBLE:
        mesh = unreal.load_asset(n)
        body = mesh.get_editor_property("body_setup")
        was = str(body.get_editor_property("collision_trace_flag"))
        body.modify()
        body.set_editor_property("collision_trace_flag", unreal.CollisionTraceFlag.CTF_USE_COMPLEX_AS_SIMPLE)
        if save:
            mesh.modify()
            unreal.EditorAssetLibrary.save_loaded_asset(mesh, only_if_is_dirty=False)
        out[n] = [was, str(body.get_editor_property("collision_trace_flag")), mesh.get_num_triangles(0)]
        print(f"TREECOLL visible {n}: {out[n]}{' saved' if save else ''}", flush=True)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(out, f)
    print(f"TREECOLL VISIBLE DONE {len(out)}", flush=True)


def _join(a, b):
    lo = [min(a[k] - a[k + 2], b[k] - b[k + 2]) for k in (0, 1)]
    hi = [max(a[k] + a[k + 2], b[k] + b[k + 2]) for k in (0, 1)]
    return (lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, (hi[0] - lo[0]) / 2, (hi[1] - lo[1]) / 2


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    meshes = [m for a in sys.argv[1:] if a.startswith("--only=") for m in a[7:].split(",")]
    if args[0] == "table":
        _table(args[1], meshes)
    elif args[0] == "visible":
        _visible(args[1], "--save" in sys.argv, meshes)
    else:
        given = [a[8:] for a in sys.argv[1:] if a.startswith("--boxes=")]
        boxes = json.load(open(given[0], encoding="utf-8")) if given else None
        _editor(args[0], args[1], "--save" in sys.argv, meshes, boxes)
