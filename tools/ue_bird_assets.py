"""Builds the coupled-carla flying birds as Unreal assets in a CARLA 1.0 (UE 5.8) tree, headless:

    python tools/bird_mesh.py /tmp/birds          # the glTF meshes (numpy)
    UnrealEditor-Cmd <tree>/Unreal/CarlaUnreal/CarlaUnreal.uproject \\
        -ExecutePythonScript="<repo>/tools/ue_bird_assets.py --src /tmp/birds --birds <repo>/coupledcarla/data/birds.json" \\
        -unattended -nosplash -nullrhi -nosound

A full editor (-ExecutePythonScript; it quits at the end), not a -run=pythonscript commandlet: only the editor has
the StaticMeshEditorSubsystem, which turns off the lightmap UVs that Unreal otherwise builds INTO UV channel 1 (its
default destination), overwriting the wing coordinates the wingbeat needs (2026-12-12: in the first import the wings
turned about the wrong hinges and the birds showed as specks). Without the subsystem the script stops.

Writes /Game/CoupledCarla/Birds (CARLA 1.0's content has no bird or animal mesh or animation, checked 2026-12-12 on
win5090's C:\\cc58\\carla: 138,389 assets):
  SM_CCBird_<Mesh>      Gull, Pigeon, Crow, Jackdaw, Swift, Starling, Stork: static meshes, no collision, no Nanite,
                        bounds extended by the semi-span up and down (the beating wings never leave them: no
                        culling pop); spawned by coupledcarla/birds.py as static.prop.mesh with a mass (Movable) and
                        moved with ApplyTransform
  M_CCBird_Feather      the plumage (the mesh's vertex colours) and the wingbeat: every wing vertex turns about the
                        shoulder hinge in the world position offset (TEXCOORD_1 = distance from the hinge along the
                        span, span fraction): FlapHz, FlapAmpDeg, TipAmpDeg (the hand lags the arm), a flap-glide
                        cycle (GlideShare of GlideCycleS spent gliding with the wings at GlideDihedralDeg), Fold (the
                        span shortens on the upstroke). Each bird's phase comes from its object radius, which birds.py
                        varies through the actor's scale (size spread), so no two neighbours beat together.
  M_CCBird_Eye          glossy dark eyes
  MI_CCBird_<Mesh>      per species: the wingbeat parameters of birds.json (flap_hz is already capped at 8 Hz)
"""
import argparse
import json
import os
import shlex
import sys

import unreal

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from tools import ue_sweep  # noqa: E402

DEST = "/Game/CoupledCarla/Birds"
EAL = unreal.EditorAssetLibrary
MEL = unreal.MaterialEditingLibrary

WINGBEAT_HLSL = r"""
float side = Pos.y >= 0.0 ? 1.0 : -1.0;
float dy = UV.x * 100.0;
if (dy <= 0.01) { return float3(0.0, 0.0, 0.0); }
float u = saturate(UV.y);
float ph = frac(R * 0.137) * 6.2831853;
float w = 6.2831853 * Hz;
float env = 1.0;
if (Glide > 0.001) {
    float c = frac(T / max(GlideS, 0.1) + frac(R * 0.071));
    float f = 1.0 - Glide;
    env = smoothstep(0.0, 0.1, c) * (1.0 - smoothstep(max(0.0, f - 0.1), f, c));
}
float s1 = sin(w * T + ph);
float a = radians(Dih) * (1.0 - env)
        + env * (radians(Amp) * (s1 + 0.12) + radians(Tip) * smoothstep(0.35, 1.0, u) * sin(w * T + ph - 1.1));
float fold = 1.0 - Fold * env * u * saturate(cos(w * T + ph));
float d = dy * fold;
float ny = d * cos(a) - Pos.z * sin(a);
float nz = d * sin(a) + Pos.z * cos(a);
return float3(0.0, side * (ny - dy), nz - Pos.z);
"""


def log(msg):
    unreal.log_warning("[birds] " + str(msg))


def tools():
    return unreal.AssetToolsHelpers.get_asset_tools()


def load(path):
    return EAL.load_asset(path) if EAL.does_asset_exist(path) else None


def import_glb(src, name):
    t = unreal.AssetImportTask()
    t.set_editor_property("filename", src)
    t.set_editor_property("destination_path", DEST)
    t.set_editor_property("destination_name", name)
    t.set_editor_property("automated", True)
    t.set_editor_property("replace_existing", True)
    t.set_editor_property("save", False)
    try:
        pipe = unreal.InterchangeGenericAssetsPipeline()
        mp = pipe.get_editor_property("mesh_pipeline")
        mp.set_editor_property("import_static_meshes", True)
        mp.set_editor_property("import_skeletal_meshes", False)
        mp.set_editor_property("build_nanite", False)
        try:
            mp.set_editor_property("collision", False)
        except Exception:
            pass
        mat = pipe.get_editor_property("material_pipeline")
        mat.set_editor_property("import_materials", False)
        common = pipe.get_editor_property("common_meshes_properties")
        try:
            common.set_editor_property("force_all_mesh_as_type", unreal.InterchangeForceMeshType.IFMT_STATIC_MESH)
        except Exception:
            pass
        try:
            common.set_editor_property("vertex_color_import_option",
                                       unreal.InterchangeVertexColorImportOption.IVCIO_REPLACE)
        except Exception as exc:  # noqa: BLE001
            log("vertex colour option: %s" % exc)
        t.set_editor_property("options", pipe)
    except Exception as exc:  # noqa: BLE001 - older engines: the default pipeline
        log("interchange options: %s" % exc)
    tools().import_asset_tasks([t])
    got = [str(p) for p in (t.get_editor_property("imported_object_paths") or [])]
    meshes = [m for m in (unreal.load_object(None, p) for p in got) if isinstance(m, unreal.StaticMesh)]
    if not meshes:
        found = [p for p in EAL.list_assets(DEST, recursive=False) if name in p.split("/")[-1]]
        meshes = [m for m in (EAL.load_asset(p.split(".")[0]) for p in found) if isinstance(m, unreal.StaticMesh)]
    if not meshes:
        raise RuntimeError("import of %s gave nothing (%s)" % (src, got))
    mesh = meshes[0]
    path = mesh.get_path_name().split(".")[0]
    if path != "%s/%s" % (DEST, name):
        if EAL.does_asset_exist("%s/%s" % (DEST, name)):
            EAL.delete_asset("%s/%s" % (DEST, name))
        EAL.rename_asset(path, "%s/%s" % (DEST, name))
        mesh = EAL.load_asset("%s/%s" % (DEST, name))
    try:
        ns = mesh.get_editor_property("nanite_settings")
        ns.set_editor_property("enabled", False)
        mesh.set_editor_property("nanite_settings", ns)
    except Exception as exc:  # noqa: BLE001
        log("nanite off: %s" % exc)
    return mesh


def new_material(name):
    path = "%s/%s" % (DEST, name)
    if EAL.does_asset_exist(path):
        EAL.delete_asset(path)
    return tools().create_asset(name, DEST, unreal.Material, unreal.MaterialFactoryNew())


def expr(m, cls, x, y, **props):
    e = MEL.create_material_expression(m, cls, x, y)
    for k, v in props.items():
        e.set_editor_property(k, v)
    return e


def link(a, out, b, inp):
    if not MEL.connect_material_expressions(a, out, b, inp):
        log("could not connect %s.%s -> %s.%s" % (a.get_name(), out, b.get_name(), inp))


def prop(e, out, p):
    if not MEL.connect_material_property(e, out, p):
        log("could not connect %s.%s -> %s" % (e.get_name(), out, p))


def sparam(m, name, v, x, y):
    return expr(m, unreal.MaterialExpressionScalarParameter, x, y, parameter_name=name, default_value=float(v))


def custom_input(name):
    c = unreal.CustomInput()          # a struct without keyword construction
    c.set_editor_property("input_name", name)
    return c


def m_feather():
    m = new_material("M_CCBird_Feather")
    mp = unreal.MaterialProperty
    vc = expr(m, unreal.MaterialExpressionVertexColor, -700, -300)
    tint = expr(m, unreal.MaterialExpressionVectorParameter, -700, -150, parameter_name="Tint",
                default_value=unreal.LinearColor(1.0, 1.0, 1.0, 1.0))
    mul = expr(m, unreal.MaterialExpressionMultiply, -450, -250)
    link(vc, "", mul, "A")
    link(tint, "", mul, "B")
    prop(mul, "", mp.MP_BASE_COLOR)
    prop(sparam(m, "Roughness", 0.78, -450, -80), "", mp.MP_ROUGHNESS)
    prop(sparam(m, "Specular", 0.3, -450, 20), "", mp.MP_SPECULAR)
    cu = expr(m, unreal.MaterialExpressionCustom, -500, 300, code=WINGBEAT_HLSL,
              output_type=unreal.CustomMaterialOutputType.CMOT_FLOAT3, description="Wingbeat")
    names = ["Pos", "UV", "T", "R", "Hz", "Amp", "Tip", "Glide", "GlideS", "Dih", "Fold"]
    cu.set_editor_property("inputs", [custom_input(n) for n in names])
    try:
        pos = expr(m, unreal.MaterialExpressionPreSkinnedPosition, -900, 200)
    except Exception:  # noqa: BLE001
        pos = expr(m, unreal.MaterialExpressionLocalPosition, -900, 200)
    link(pos, "", cu, "Pos")
    link(expr(m, unreal.MaterialExpressionTextureCoordinate, -900, 260, coordinate_index=1), "", cu, "UV")
    link(expr(m, unreal.MaterialExpressionTime, -900, 320), "", cu, "T")
    link(expr(m, unreal.MaterialExpressionObjectRadius, -900, 380), "", cu, "R")
    for k, (n, v) in enumerate((("FlapHz", 4.0), ("FlapAmpDeg", 35.0), ("TipAmpDeg", 15.0), ("GlideShare", 0.2),
                               ("GlideCycleS", 4.0), ("GlideDihedralDeg", 3.0), ("Fold", 0.15))):
        link(sparam(m, n, v, -900, 440 + 60 * k), "", cu, names[4 + k])
    tw = expr(m, unreal.MaterialExpressionTransform, -200, 300,
              transform_source_type=unreal.MaterialVectorCoordTransformSource.TRANSFORMSOURCE_LOCAL,
              transform_type=unreal.MaterialVectorCoordTransform.TRANSFORM_WORLD)
    link(cu, "", tw, "")
    prop(tw, "", mp.MP_WORLD_POSITION_OFFSET)
    MEL.recompile_material(m)
    EAL.save_asset(m.get_path_name().split(".")[0], only_if_is_dirty=False)
    return m


def m_eye():
    m = new_material("M_CCBird_Eye")
    mp = unreal.MaterialProperty
    prop(expr(m, unreal.MaterialExpressionVectorParameter, -400, 0, parameter_name="BaseColor",
              default_value=unreal.LinearColor(0.01, 0.01, 0.01, 1.0)), "", mp.MP_BASE_COLOR)
    prop(expr(m, unreal.MaterialExpressionConstant, -400, 150, r=0.08), "", mp.MP_ROUGHNESS)
    prop(expr(m, unreal.MaterialExpressionConstant, -400, 250, r=0.8), "", mp.MP_SPECULAR)
    MEL.recompile_material(m)
    EAL.save_asset(m.get_path_name().split(".")[0], only_if_is_dirty=False)
    return m


def mi(name, parent, scalars):
    path = "%s/%s" % (DEST, name)
    inst = load(path) or tools().create_asset(name, DEST, unreal.MaterialInstanceConstant,
                                              unreal.MaterialInstanceConstantFactoryNew())
    MEL.set_material_instance_parent(inst, parent)
    for k, v in scalars.items():
        MEL.set_material_instance_scalar_parameter_value(inst, k, float(v))
    MEL.update_material_instance(inst)
    EAL.save_asset(path, only_if_is_dirty=False)
    return inst


def fix_build_settings(mesh, name):
    """LOD 0: no generated lightmap UVs (they would replace UV channel 1, the wing coordinates), full-precision UVs
    (the span fraction near 1 needs more than half floats), the imported normals kept."""
    sub = unreal.get_editor_subsystem(unreal.StaticMeshEditorSubsystem)
    bs = sub.get_lod_build_settings(mesh, 0)
    before = {k: bs.get_editor_property(k) for k in ("generate_lightmap_u_vs", "dst_lightmap_index",
                                                       "use_full_precision_u_vs", "recompute_normals")}
    bs.set_editor_property("generate_lightmap_u_vs", False)
    bs.set_editor_property("use_full_precision_u_vs", True)
    bs.set_editor_property("recompute_normals", False)
    bs.set_editor_property("recompute_tangents", True)
    sub.set_lod_build_settings(mesh, 0, bs)
    after = sub.get_lod_build_settings(mesh, 0)
    log("%s build settings: before %s; now generate_lightmap_u_vs %s, full precision UVs %s, UV channels %d" % (
        name, before, after.get_editor_property("generate_lightmap_u_vs"),
        after.get_editor_property("use_full_precision_u_vs"), sub.get_num_uv_channels(mesh, 0)))


def main(argv):
    ap = argparse.ArgumentParser()
    ap.add_argument("--src", required=True, help="folder with tools/bird_mesh.py's output")
    ap.add_argument("--birds", required=True, help="coupledcarla/data/birds.json")
    a = ap.parse_args(argv)
    folder = ue_sweep.folder_of(unreal, DEST)
    before = ue_sweep.files(folder)
    if unreal.get_editor_subsystem(unreal.StaticMeshEditorSubsystem) is None:
        log("FAILED: no StaticMeshEditorSubsystem (a -run=pythonscript commandlet): run it with -ExecutePythonScript")
        return
    EAL.make_directory(DEST)
    data = json.load(open(a.birds))
    info = json.load(open(os.path.join(a.src, "birds_meshes.json")))
    cap = float(data.get("visual_flap_hz_max", 8.0))
    feather, eye = m_feather(), m_eye()
    for mesh_name, mi_info in info.items():
        sp = data["species"][mi_info["species"]]
        inst = mi("MI_CCBird_%s" % mesh_name, feather, {
            "FlapHz": min(cap, float(sp["flap_hz"])), "FlapAmpDeg": sp["flap_amp_deg"], "TipAmpDeg": sp["tip_amp_deg"],
            "GlideShare": sp["glide_share"], "GlideCycleS": sp["glide_cycle_s"],
            "GlideDihedralDeg": sp["glide_dihedral_deg"], "Fold": sp["fold"]})
        mesh = import_glb(os.path.join(a.src, "SM_CCBird_%s.glb" % mesh_name), "SM_CCBird_%s" % mesh_name)
        for k, sm in enumerate(mesh.get_editor_property("static_materials")):
            slot = str(sm.get_editor_property("material_slot_name"))
            mesh.set_material(k, eye if slot.startswith("Eye") else inst)
        fix_build_settings(mesh, mesh_name)
        ext = float(mi_info["semi_span_m"]) * 100.0 * 1.05
        try:
            mesh.set_editor_property("positive_bounds_extension", unreal.Vector(0.0, 0.0, ext))
            mesh.set_editor_property("negative_bounds_extension", unreal.Vector(0.0, 0.0, ext))
        except Exception as exc:  # noqa: BLE001
            log("bounds extension of %s: %s" % (mesh_name, exc))
        bb = mesh.get_bounding_box()
        EAL.save_asset(mesh.get_path_name().split(".")[0], only_if_is_dirty=False)
        log("%s: bounds (%.1f, %.1f, %.1f) .. (%.1f, %.1f, %.1f) cm, slots %s" % (
            mesh_name, bb.min.x, bb.min.y, bb.min.z, bb.max.x, bb.max.y, bb.max.z,
            [str(s.get_editor_property("material_slot_name")) for s in mesh.get_editor_property("static_materials")]))
    ue_sweep.sweep(EAL, DEST, before, ("M_CCBird", "MI_CCBird", "SM_CCBird"))      # Interchange's placeholder materials
    unreal.EditorLoadingAndSavingUtils.save_dirty_packages(True, True)
    ue_sweep.check(before, folder)
    log("done: %s" % ", ".join(sorted(p.split("/")[-1].split(".")[0] for p in EAL.list_assets(DEST))))


if __name__ == "__main__":
    args = sys.argv[1:]
    if len(args) == 1 and " " in args[0]:
        args = shlex.split(args[0])
    try:
        main(args)
    finally:
        if unreal.get_editor_subsystem(unreal.StaticMeshEditorSubsystem) is not None:
            unreal.SystemLibrary.quit_editor()
