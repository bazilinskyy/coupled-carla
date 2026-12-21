"""Remove makers' badges modelled into a vehicle mesh itself (Editor Python, headless, Geometry Script plugin).

    UnrealEditor-Cmd <CarlaUnreal.uproject> -run=pythonscript \\
        -script="<abs>/tools/ue_mesh_badges.py dump OUT_DIR"          # LOD0 geometry of the meshes below
    python -m tools.mesh_badges OUT_DIR TEXTURE_D.png > OUT_DIR/edit.json   # which triangles, where the disc goes
    ... -script="<abs>/tools/ue_mesh_badges.py check|write OUT_DIR/edit.json"

Done for the Sprinter van (2026-12-21, Pavlo's decision): its raised grille star becomes a plain matte disc of the
same size (the grille's own material section and UV, the ring's bone) and the raised rear-door letters go, the door
surface under them stays. SK_MercedesSprinter (the drivable van, one LOD) and SM_MercedesSprinter_Parked (one LOD).
Nothing else of either mesh changes: material slots, the other UVs, normals (no recompute), skin weights, physics
asset / collision, the blueprint and its glass (Shadab's 2026-12-19 fix) are untouched. write refuses to edit a
mesh whose vertex/triangle counts differ from the dump that picked the triangles. Back the two .uasset files up
first (tools/vehicle_badges.py backup lists them). Logs "[mbadges] ..." lines and a last "[mbadges] done MODE".
"""
import json
import struct
import sys

import unreal

MESHES = {"sk": "/Game/Carla/Static/Truck/MercedesSprinter/SK_MercedesSprinter",
          "sm": "/Game/Carla/Static/Truck/MercedesSprinter/Parked/SM_MercedesSprinter_Parked"}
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


def read(asset):
    dm, rd = unreal.DynamicMesh(), unreal.GeometryScriptMeshReadLOD()
    rd.lod_index = 0
    opts = unreal.GeometryScriptCopyMeshFromAssetOptions()
    if isinstance(asset, unreal.SkeletalMesh):
        AU.copy_mesh_from_skeletal_mesh(asset, dm, opts, rd)
    else:
        AU.copy_mesh_from_static_mesh(asset, dm, opts, rd)
    return dm


def dump(dm, path):
    """<ii nverts ntris> <fff>*nverts <iii>*ntris <i material id>*ntris <ffffff UV0 of the 3 corners>*ntris"""
    P, T = positions(dm), triangles(dm)
    M = arr(first(unreal.GeometryScript_Materials.get_all_triangle_material_i_ds(dm), unreal.GeometryScriptIndexList),
            "convert_index_list_to_array")
    with open(path, "wb") as f:
        f.write(struct.pack("<ii", len(P), len(T)))
        for v in P:
            f.write(struct.pack("<fff", v.x, v.y, v.z))
        for t in T:
            f.write(struct.pack("<iii", *tv(t)))
        for m in M:
            f.write(struct.pack("<i", m))
        for i in range(len(T)):
            u = [x for x in Q.get_triangle_u_vs(dm, 0, i) if isinstance(x, unreal.Vector2D)]
            u = (u + [unreal.Vector2D(-1, -1)] * 3)[:3]
            f.write(struct.pack("<ffffff", u[0].x, u[0].y, u[1].x, u[1].y, u[2].x, u[2].y))
    log(f"dumped {path}: {len(P)} verts {len(T)} tris")


def edit(dm, e, tag, skinned, write):
    P, T = positions(dm), triangles(dm)
    if len(T) != e["n_tris"] or len(P) != e["n_verts"]:
        raise RuntimeError(f"{tag}: {len(P)} verts {len(T)} tris, the dump had {e['n_verts']} {e['n_tris']}")
    log(f"{tag}: deleting {len(e['delete'])} tris (star {e['star_tris']}, letters {e['letter_tris']})")
    bw = None
    if skinned:
        r = BW.get_vertex_bone_weights(dm, e["ring_vertex"])
        bw = [x for x in (r if isinstance(r, tuple) else (r,)) if isinstance(x, (list, unreal.Array))]
        bw = [b for b in (bw[0] if bw else []) if b.weight > 0]
        if not bw:
            raise RuntimeError("no bone weights on the ring vertex")
        log(f"{tag}: ring bone weights {[(b.bone_index, round(b.weight, 3)) for b in bw]}")
    if not write:
        return False
    il = first(GL.convert_array_to_index_list(e["delete"]), unreal.GeometryScriptIndexList)
    r = unreal.GeometryScript_MeshEdits.delete_triangles_from_mesh(dm, il)
    log(f"{tag}: deleted {r[-1] if isinstance(r, tuple) else r}")
    ids_t0, ids_v0 = set(index_ids(Q.get_all_triangle_i_ds(dm))), set(index_ids(Q.get_all_vertex_i_ds(dm)))
    disc = unreal.DynamicMesh()
    c, nrm = unreal.Vector(*e["disc_centre"]), unreal.Vector(*e["normal"])
    rot = unreal.MathLibrary.make_rot_from_z(nrm)
    for flip, off in ((False, 0.0), (True, -0.05)):       # a back face too: seen from no angle, but never a hole
        po = unreal.GeometryScriptPrimitiveOptions()
        po.material_id, po.flip_orientation = e["mat"], flip
        xf = unreal.Transform(location=c + nrm * off, rotation=rot, scale=unreal.Vector(1, 1, 1))
        unreal.GeometryScript_Primitives.append_disc(disc, po, xf, radius=e["disc_radius"], angle_steps=48,
                                                     spoke_steps=2)
    unreal.GeometryScript_MeshEdits.append_mesh(dm, disc, unreal.Transform())
    # the mesh hands out the deleted triangles' and vertices' ids again: the new ones are the ids not there before
    newt = sorted(set(index_ids(Q.get_all_triangle_i_ds(dm))) - ids_t0)
    newv = sorted(set(index_ids(Q.get_all_vertex_i_ds(dm))) - ids_v0)
    g = unreal.Vector2D(*e["grille_uv"])
    for t in newt:
        u = unreal.GeometryScriptUVTriangle()
        u.uv0 = u.uv1 = u.uv2 = g
        unreal.GeometryScript_UVs.set_mesh_triangle_u_vs(dm, 0, t, u)
        unreal.GeometryScript_Materials.set_triangle_material_id(dm, t, e["mat"])
    if skinned:
        for v in newv:
            BW.set_vertex_bone_weights(dm, v, bw)
    if not newt or not newv:
        raise RuntimeError(f"{tag}: the disc did not arrive ({len(newt)} tris {len(newv)} verts)")
    P2 = positions(dm)
    far = max(abs(P2[v].x - c.x) + abs(P2[v].y - c.y) + abs(P2[v].z - c.z) for v in newv)
    if far > 3 * e["disc_radius"]:
        raise RuntimeError(f"{tag}: a new vertex lies {far:.1f} from the disc centre")
    log(f"{tag}: disc r={e['disc_radius']} added: {len(newt)} tris {len(newv)} verts (UV {e['grille_uv']}, "
        f"section {e['mat']})")
    return True


def main():
    mode, arg = sys.argv[1], sys.argv[2]
    edits = json.load(open(arg)) if mode in ("check", "write") else None
    wl = unreal.GeometryScriptMeshWriteLOD()
    wl.lod_index = 0
    for key, path in MESHES.items():
        a = EAL.load_asset(path)
        skinned = isinstance(a, unreal.SkeletalMesh)
        log(f"{key} before: {slots(a)}")
        dm = read(a)
        if mode == "dump":
            dump(dm, f"{arg}/{key}_lod0.bin")
            continue
        if not edit(dm, edits[key], key, skinned, mode == "write"):
            continue
        opts = unreal.GeometryScriptCopyMeshToAssetOptions()      # no recompute of normals/tangents, materials kept
        if skinned:
            log(f"write {key} {AU.copy_mesh_to_skeletal_mesh(dm, a, opts, wl)}")
        else:
            log(f"write {key} {AU.copy_mesh_to_static_mesh(dm, a, opts, wl, use_section_materials=True)}")
        log(f"save {key} {EAL.save_asset(path, only_if_is_dirty=False)}")
        log(f"{key} after: {slots(a)}")
    log(f"done {mode}")


main()
