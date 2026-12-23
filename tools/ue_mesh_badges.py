"""Remove makers' badges modelled into the vehicle meshes themselves (Editor Python, headless, Geometry Script).

    UnrealEditor-Cmd <CarlaUnreal.uproject> -run=pythonscript \\
        -script="<abs>/tools/ue_mesh_badges.py dump OUT_DIR [NAME,NAME...]"     # every LOD of the listed meshes
    python -m tools.mesh_badges pick OUT_DIR > OUT_DIR/edit.json               # which triangles
    ... -script="<abs>/tools/ue_mesh_badges.py check|write OUT_DIR/edit.json"

The meshes and their badges are data (coupledcarla/data/mesh_badges.json); NAME,NAME... limits a dump to those
meshes. write deletes the picked shells in every LOD (and lays a plain disc where the entry asks for one: the large
van's open grille ring). Nothing else of a mesh changes: material slots, the other UVs, normals (no recompute), skin
weights, physics asset / collision, the blueprint and its glass are untouched; Nanite data is built again from the
edited LOD 0 on save, and so are the LODs the engine reduces from LOD 0. write refuses a mesh whose vertex/triangle counts differ from the dump that picked the
triangles, and one whose material slots changed. Back the .uasset files up first (tools/vehicle_badges.py backup
lists them). Logs "[mbadges] ..." lines and a last "[mbadges] done MODE".
"""
import json
import os
import struct
import sys

import unreal

DATA = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(sys.argv[0]))), "coupledcarla", "data",
                    "mesh_badges.json")
EAL = unreal.EditorAssetLibrary
GL, Q, AU = unreal.GeometryScript_List, unreal.GeometryScript_MeshQueries, unreal.GeometryScript_AssetUtils
BW = unreal.GeometryScript_BoneWeights


def log(m):
    unreal.log_warning("[mbadges] " + str(m))


def first(ret, typ):
    for x in (ret if isinstance(ret, tuple) else (ret,)):
        if isinstance(x, typ):
            return x
    raise RuntimeError(f"no {typ} in {ret}")


def arr(lst, fn):
    r = getattr(GL, fn)(lst)
    return list(r[-1] if isinstance(r, tuple) else r)


def positions(dm):
    return arr(first(Q.get_all_vertex_positions(dm, False), unreal.GeometryScriptVectorList),
               "convert_vector_list_to_array")


def triangles(dm):
    return arr(first(Q.get_all_triangle_indices(dm, False), unreal.GeometryScriptTriangleList),
               "convert_triangle_list_to_array")


def index_ids(ret):
    return arr(first(ret, unreal.GeometryScriptIndexList), "convert_index_list_to_array")


def tv(t):
    return (t.x, t.y, t.z) if hasattr(t, "x") else (t.a, t.b, t.c)


def slots(a):
    attr = "materials" if isinstance(a, unreal.SkeletalMesh) else "static_materials"
    return " | ".join(f"{m.material_slot_name}={m.material_interface.get_name() if m.material_interface else None}"
                      for m in a.get_editor_property(attr))


def read(asset, lod=0):
    dm, rd = unreal.DynamicMesh(), unreal.GeometryScriptMeshReadLOD()
    rd.lod_index = lod
    opts = unreal.GeometryScriptCopyMeshFromAssetOptions()
    if isinstance(asset, unreal.SkeletalMesh):
        AU.copy_mesh_from_skeletal_mesh(asset, dm, opts, rd)
    else:
        AU.copy_mesh_from_static_mesh(asset, dm, opts, rd)
    return dm


def lod_count(asset):
    if isinstance(asset, unreal.SkeletalMesh):
        return unreal.get_editor_subsystem(unreal.SkeletalMeshEditorSubsystem).get_lod_count(asset)
    return asset.get_num_lods()


def dump(dm, path):
    """<ii nverts ntris> <fff>*nverts <iii>*ntris <i material id>*ntris <ffffff UV0 of the 3 corners>*ntris"""
    P, T = positions(dm), triangles(dm)
    M = arr(first(unreal.GeometryScript_Materials.get_all_triangle_material_i_ds(dm), unreal.GeometryScriptIndexList),
            "convert_index_list_to_array")
    VI, TI = index_ids(Q.get_all_vertex_i_ds(dm)), index_ids(Q.get_all_triangle_i_ds(dm))
    if VI != list(range(len(P))) or TI != list(range(len(T))):      # the picked rows are used as triangle ids
        raise RuntimeError(f"{path}: the mesh has gaps in its ids")
    out = bytearray(struct.pack("<ii", len(P), len(T)))
    for v in P:
        out += struct.pack("<fff", v.x, v.y, v.z)
    for t in T:
        out += struct.pack("<iii", *tv(t))
    out += struct.pack(f"<{len(M)}i", *M)
    for i in range(len(T)):
        u = [x for x in Q.get_triangle_u_vs(dm, 0, i) if isinstance(x, unreal.Vector2D)]
        u = (u + [unreal.Vector2D(-1, -1)] * 3)[:3]
        out += struct.pack("<ffffff", u[0].x, u[0].y, u[1].x, u[1].y, u[2].x, u[2].y)
    with open(path, "wb") as f:
        f.write(out)
    log(f"dumped {path}: {len(P)} verts {len(T)} tris")


def bone_weights(dm, vertex):
    r = BW.get_vertex_bone_weights(dm, vertex)
    bw = [x for x in (r if isinstance(r, tuple) else (r,)) if isinstance(x, (list, unreal.Array))]
    bw = [b for b in (bw[0] if bw else []) if b.weight > 0]
    if not bw:
        raise RuntimeError(f"no bone weights on vertex {vertex}")
    return bw


def add_disc(dm, d, tag, bw):
    """A plain disc (both sides) in material section d["mat"], all of it on one UV, on the bones bw."""
    ids_t0, ids_v0 = set(index_ids(Q.get_all_triangle_i_ds(dm))), set(index_ids(Q.get_all_vertex_i_ds(dm)))
    disc = unreal.DynamicMesh()
    c, nrm = unreal.Vector(*d["centre"]), unreal.Vector(*d["normal"])
    rot = unreal.MathLibrary.make_rot_from_z(nrm)
    for flip, off in ((False, 0.0), (True, -0.05)):       # a back face too: seen from no angle, but never a hole
        po = unreal.GeometryScriptPrimitiveOptions()
        po.material_id, po.flip_orientation = d["mat"], flip
        xf = unreal.Transform(location=c + nrm * off, rotation=rot, scale=unreal.Vector(1, 1, 1))
        unreal.GeometryScript_Primitives.append_disc(disc, po, xf, radius=d["radius"], angle_steps=48,
                                                     spoke_steps=2)
    unreal.GeometryScript_MeshEdits.append_mesh(dm, disc, unreal.Transform())
    # the mesh hands out the deleted triangles' and vertices' ids again: the new ones are the ids not there before
    newt = sorted(set(index_ids(Q.get_all_triangle_i_ds(dm))) - ids_t0)
    newv = sorted(set(index_ids(Q.get_all_vertex_i_ds(dm))) - ids_v0)
    g = unreal.Vector2D(*d["uv"])
    for t in newt:
        u = unreal.GeometryScriptUVTriangle()
        u.uv0 = u.uv1 = u.uv2 = g
        unreal.GeometryScript_UVs.set_mesh_triangle_u_vs(dm, 0, t, u)
        unreal.GeometryScript_Materials.set_triangle_material_id(dm, t, d["mat"])
    for v in newv if bw else ():
        BW.set_vertex_bone_weights(dm, v, bw)
    if not newt or not newv:
        raise RuntimeError(f"{tag}: the disc did not arrive ({len(newt)} tris {len(newv)} verts)")
    P2 = positions(dm)
    far = max(abs(P2[v].x - c.x) + abs(P2[v].y - c.y) + abs(P2[v].z - c.z) for v in newv)
    if far > 3 * d["radius"]:
        raise RuntimeError(f"{tag}: a new vertex lies {far:.1f} from the disc centre")
    log(f"{tag}: disc r={d['radius']} added: {len(newt)} tris {len(newv)} verts")


def edit(dm, e, tag, skinned, write):
    n = (int(Q.get_vertex_count(dm)), int(Q.get_num_triangle_i_ds(dm)))
    if n != (e["n_verts"], e["n_tris"]):
        raise RuntimeError(f"{tag}: {n[0]} verts {n[1]} tris, the dump had {e['n_verts']} {e['n_tris']}")
    log(f"{tag}: deleting {len(e['delete'])} of {n[1]} tris: {e['what']}")
    d = e.get("disc")
    bw = bone_weights(dm, d["bone_vertex"]) if d and skinned else None
    if not write:
        return
    il = first(GL.convert_array_to_index_list(e["delete"]), unreal.GeometryScriptIndexList)
    unreal.GeometryScript_MeshEdits.delete_triangles_from_mesh(dm, il)
    if d:
        add_disc(dm, d, tag, bw)


def main():
    mode, arg = sys.argv[1], sys.argv[2]
    wl = unreal.GeometryScriptMeshWriteLOD()
    if mode == "dump":
        os.makedirs(arg, exist_ok=True)
        only = sys.argv[3].split(",") if len(sys.argv) > 3 else None
        todo = [p for p in json.load(open(DATA, encoding="utf-8"))["meshes"]
                if not only or p.rsplit("/", 1)[-1] in only]
        for path in todo:
            a, key = EAL.load_asset(path), path.rsplit("/", 1)[-1]
            if a is None:
                log(f"{key}: not in this content")
                continue
            for lod in range(lod_count(a)):
                dump(read(a, lod), f"{arg}/{key}_lod{lod}.bin")
        log("done dump")
        return
    failed = []
    for path, lods in json.load(open(arg)).items():
        a, key = EAL.load_asset(path), path.rsplit("/", 1)[-1]
        skinned, before = isinstance(a, unreal.SkeletalMesh), slots(a)
        try:
            for lod, e in sorted(lods.items()):
                dm = read(a, int(lod))
                if mode == "write" and int(lod) and int(Q.get_num_triangle_i_ds(dm)) != e["n_tris"]:
                    # a LOD the engine makes from LOD 0 was made again from the edited one
                    log(f"{key} LOD{lod}: built again from LOD 0, {int(Q.get_num_triangle_i_ds(dm))} tris")
                    continue
                edit(dm, e, f"{key} LOD{lod}", skinned, mode == "write")
                if mode != "write":
                    continue
                opts = unreal.GeometryScriptCopyMeshToAssetOptions()   # normals and tangents kept, materials kept
                wl.lod_index = int(lod)
                if skinned:
                    r = AU.copy_mesh_to_skeletal_mesh(dm, a, opts, wl)
                else:
                    r = AU.copy_mesh_to_static_mesh(dm, a, opts, wl, use_section_materials=True)
                if "SUCCESS" not in str(r).upper():
                    raise RuntimeError(f"LOD{lod} write: {r}")
            if slots(a) != before:
                raise RuntimeError(f"material slots changed: {before} -> {slots(a)}")
            if mode == "write":
                log(f"{key}: saved {EAL.save_asset(path, only_if_is_dirty=False)}, {lod_count(a)} LODs")
        except RuntimeError as err:
            failed.append(key)
            log(f"FAILED {key} (not saved): {err}")
    log(f"done {mode}, {len(failed)} failed {failed}")


main()
