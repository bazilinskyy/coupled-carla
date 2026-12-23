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
tree whose body is wider than FIX_RATIO of its height to a side a box round its trunk instead (its own vertices between 0.5 and 1.5 m), and
saves the assets only with --save; run list again afterwards, and copy the assets to every tree that packages.
"""
import json
import math
import re
import sys

HEIGHTS = (1.85, 3.0, 4.5, 7.0)      # m of the mesh at scale 1: a walker's height on trees at scale 1, 0.62, 0.41, 0.26
FROM_M = 0.05
FIX_RATIO = 0.04                     # half a body's width at walking height over the tree's height: trunks are under it
KEEP = ("Cypress",)                  # leaves to the ground: their wide body is what is there
TRUNK = (0.010, 0.025)               # a trunk's radius over its height, at least and at most (or 0.35 m: dwarf palms)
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


def profile(text):
    """[[z, cx, cy, hx, hy], ...] of HEIGHTS (cm precision), one row where they are all alike; [] without any."""
    rows = [[z] + [round(v, 2) for v in c] for z in HEIGHTS for c in [cover(shapes(text), z)] if c is not None]
    return rows[:1] if rows and all(r[1:] == rows[0][1:] for r in rows) else rows


def too_wide(name, rows, height):
    """Whether a tree's body (profile's rows) is a crown's, not a trunk's."""
    return bool(rows) and max(max(r[3:]) for r in rows) > FIX_RATIO * height and not any(k in name for k in KEEP)


def trunk(points, height):
    """(cx, cy, r) of a trunk from mesh points [(x, y)] at breast height: their middle within 1.5 m of the pivot, the
    radius most of them lie in, within TRUNK of the tree's height."""
    lo, hi = TRUNK[0] * height, max(0.35, TRUNK[1] * height)
    near = sorted((math.hypot(x, y), x, y) for x, y in points if math.hypot(x, y) < 1.5)
    if len(near) < 8:
        return 0.0, 0.0, max(0.12, lo)
    near = near[:max(8, len(near) // 2)]
    cx, cy = (sorted(p[k] for p in near)[len(near) // 2] for k in (1, 2))
    d = sorted(math.hypot(p[1] - cx, p[2] - cy) for p in near)
    return cx, cy, max(0.12, min(hi, max(lo, d[int(0.8 * (len(d) - 1))])))


def _editor(mode, path, save, only=()):
    import unreal
    here = __file__.replace("\\", "/").rsplit("/tools/", 1)[0]
    with open(here + "/coupledcarla/data/meshes_1.0.json", encoding="utf-8") as f:
        cat = json.load(f)["meshes"]
    if only:
        cat = {n: cat.get(n) or {"cat": "tree"} for n in only}
    out, done = {}, []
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
            for s in range(mesh.get_num_sections(0)):
                vs = unreal.ProceduralMeshLibrary.get_section_from_static_mesh(mesh, 0, s)[0]
                pts += [(v.x / 100.0, v.y / 100.0) for v in vs if 50.0 <= v.z <= 150.0]
            cx, cy, r = trunk(pts, h)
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
    print(f"TREECOLL DONE {len(out)} trees, {len(done)} given a trunk")


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    _editor(args[0], args[1], "--save" in sys.argv,
            [m for a in sys.argv[1:] if a.startswith("--only=") for m in a[7:].split(",")])
