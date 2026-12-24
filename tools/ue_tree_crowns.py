"""How low and how far the leaves and branches of CARLA 1.0's tree meshes reach: data/tree_crowns_1.0.json.

treecrowns.py picks from it the tree that clears a road or path. In the editor (a -nullrhi commandlet will do), with the
project's content, about a minute; run it again when the tree meshes of the content change:

    UnrealEditor-Cmd CarlaUnreal.uproject -run=pythonscript -script="tools/ue_tree_crowns.py coupledcarla/data"

reads DATA/meshes_1.0.json for the trees and writes DATA/tree_crowns_1.0.json: per mesh its height (m) and, per
hundredth of it up to TOP, how far (m) any triangle of LOD 0 reaches from the pivot in TURNS directions, from the mesh's
+x to its +y.
"""
import json
import math
import sys
from pathlib import Path

LEVELS, TURNS = 80, 24
TOP = LEVELS / 100.0


def reach(sections, height):
    """[level][direction]: how far (m) the triangles reach. sections: [([(x, y, z), ...], [i, j, k, ...]), ...] in m.
    Points along each edge stand for the triangle: they are smaller than the grid they are used on."""
    out = [[0.0] * TURNS for _ in range(LEVELS)]
    for v, tri in sections:
        for i in range(0, len(tri) - 2, 3):
            a, b, c = v[tri[i]], v[tri[i + 1]], v[tri[i + 2]]
            if min(a[2], b[2], c[2]) > TOP * height:
                continue
            for p, q in ((a, b), (b, c), (c, a)):
                m = 1 + int(abs(p[2] - q[2]) / (height / 100.0) + math.hypot(p[0] - q[0], p[1] - q[1]) / 0.5)
                m = min(m, 12)
                for j in range(m):
                    x, y, z = (p[k] + (q[k] - p[k]) * j / m for k in range(3))
                    h = int(z / height * 100)
                    if 0 <= h < LEVELS:
                        d = int((math.atan2(y, x) % (2 * math.pi)) / (2 * math.pi) * TURNS) % TURNS
                        out[h][d] = max(out[h][d], math.hypot(x, y))
    return [[round(r, 1) for r in row] for row in out]


def main(folder):
    import unreal
    folder = Path(folder)
    cat = json.loads((folder / "meshes_1.0.json").read_text())["meshes"]
    out = {}
    for n in sorted(n for n, m in cat.items() if m["cat"] == "tree"):
        mesh = unreal.load_asset(n)
        if not isinstance(mesh, unreal.StaticMesh):
            continue
        b = mesh.get_bounds()
        height = (b.origin.z + b.box_extent.z) / 100.0
        if height <= 0:
            continue
        sections = []
        for k in range(mesh.get_num_sections(0)):
            v, tri = unreal.ProceduralMeshLibrary.get_section_from_static_mesh(mesh, 0, k)[:2]
            sections.append(([(p.x / 100.0, p.y / 100.0, p.z / 100.0) for p in v], list(tri)))
        out[n] = {"h": round(height, 3), "reach": reach(sections, height)}
    (folder / "tree_crowns_1.0.json").write_text(json.dumps(
        {"about": "tools/ue_tree_crowns.py: per tree mesh its height (m) and, per 1/100 of it, how far (m) leaves and "
                  "branches reach from the pivot in 24 directions from the mesh's +x to its +y", "meshes": out},
        separators=(",", ":")))
    print(f"tree crowns: {len(out)} meshes")


if __name__ == "__main__":
    main(sys.argv[1])
