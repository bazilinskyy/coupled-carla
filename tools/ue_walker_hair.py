"""Fixes the look of walkers imported with tools/import_walkers.py (CARLA 1.0, UE 5.8): runs in an Unreal commandlet
(UnrealEditor-Cmd <uproject> -run=pythonscript -script=tools/ue_walker_hair.py -nullrhi -unattended), job JSON in
CC_WALKER_HAIR_JOB:

  {"result": "<json>", "blueprints": "/Game/Carla/Blueprints/Walkers/BP_CC_*", "meshes": "/Game/Carla/Static/Pedestrian",
   "prefix": "CC_RB_", "inspect_only": false, "donor_check": "/Game/Carla/Blueprints/Walkers/BP_AfroG01_A_G3"}

The 12 walkers of 2026-11-28 rendered dark fuzzy blobs above the head (pkg45 first render). Two causes, two fixes:

  1. the donor's hair   register (tools/ue_walker_export.py) duplicates a stock walker blueprint and swaps its body
                        mesh; components the donor's blueprint adds itself (a hair mesh or groom on its head: the
                        AfroG01 girl's two puffs) stayed and showed on every new walker. Every mesh or groom component
                        of a BP_CC_* blueprint's own construction script other than the body (the inherited
                        CharacterMesh0) is removed, and the blueprint compiled and saved.
  2. hair cards         Rocketbox puts hair, eyelashes and a scarf's fringe on cards that take their shape from the
                        alpha of <id>_opacity_color.png; the FBX import made that material opaque, so the cards
                        showed as dark sheets. Each mesh slot whose material is a Rocketbox opacity material gets an
                        instance of M_CC_WalkerCards (masked, two-sided, base colour = the texture's RGB, opacity mask =
                        its alpha, clip 0.33, used with skeletal meshes), in /Game/Carla/Static/Pedestrian/CC_RB_Shared.

  3. semantic tag     CARLA's tagger labels a skeletal mesh component by the folder of its PHYSICS ASSET
                        (ATagger::TagActor: GetLabelByPath(Component->GetPhysicsAsset())); the Rocketbox meshes were
                        imported without one, so all 11 rendered as tag 0 (unlabelled) in every semantic camera, not
                        12 (pedestrian) (tools/walker_lineup.py, 2026-12-12). A mesh without a physics asset gets the
                        donor walker's ("physics_from", default the donor_check blueprint's body mesh's; the same
                        Skel_Pedestrian_G3 bones), which lives in /Game/Carla/Static/Pedestrian.

Writes the result JSON after every step: per blueprint the components found and removed, per mesh the slots changed
and the physics asset set.
"""
import json
import os
import traceback

import unreal

JOB = json.load(open(os.environ["CC_WALKER_HAIR_JOB"]))
state = {"steps": [], "blueprints": {}, "meshes": {}}
EAL = unreal.EditorAssetLibrary
MEL = unreal.MaterialEditingLibrary
SHARED = JOB.get("shared", "/Game/Carla/Static/Pedestrian/CC_RB_Shared")
MASTER = SHARED + "/M_CC_WalkerCards"
VISUAL = ("SkeletalMeshComponent", "StaticMeshComponent", "GroomComponent", "PoseableMeshComponent")


def mark(step, **kw):
    state["steps"].append(dict(step=step, **kw))
    with open(JOB["result"], "w") as f:
        json.dump(state, f, indent=2)


def subobjects(bp):
    """[(handle, data, object, name, inherited)] of a blueprint's components."""
    sub = unreal.get_engine_subsystem(unreal.SubobjectDataSubsystem)
    lib = unreal.SubobjectDataBlueprintFunctionLibrary
    out = []
    for h in sub.k2_gather_subobject_data_for_blueprint(bp):
        d = lib.get_data(h)
        obj = lib.get_object(d)
        name = str(lib.get_variable_name(d))
        inh = bool(lib.is_inherited_component(d)) if hasattr(lib, "is_inherited_component") else False
        out.append((h, d, obj, name, inh))
    return out


def describe(obj):
    rec = {"class": obj.get_class().get_name() if obj else None}
    for prop in ("skeletal_mesh", "skeletal_mesh_asset", "static_mesh", "groom_asset"):
        try:
            v = obj.get_editor_property(prop)
        except Exception:
            continue
        rec[prop] = v.get_path_name() if v else None
    try:
        rec["attach"] = str(obj.get_editor_property("attach_socket_name"))
    except Exception:
        pass
    return rec


def fix_blueprint(path, inspect_only):
    bp = unreal.load_asset(path)
    items = subobjects(bp)
    rec = {"components": [], "removed": []}
    extra = []
    for h, d, obj, name, inh in items:
        info = describe(obj)
        info.update(name=name, inherited=inh)
        rec["components"].append(info)
        if obj is None or inh or info["class"] not in VISUAL:
            continue
        if name in ("Mesh", "CharacterMesh0"):
            continue
        extra.append((h, name))
    if extra and not inspect_only:
        sub = unreal.get_engine_subsystem(unreal.SubobjectDataSubsystem)
        n = sub.delete_subobjects(items[0][0], [h for h, _ in extra], bp)
        rec["removed"] = [name for _, name in extra]
        rec["deleted_count"] = int(n) if n is not None else None
        unreal.BlueprintEditorLibrary.compile_blueprint(bp)
        EAL.save_asset(path, only_if_is_dirty=False)
    elif extra:
        rec["would_remove"] = [name for _, name in extra]
    state["blueprints"][path] = rec
    mark("blueprint", path=path, removed=rec.get("removed", rec.get("would_remove")))


def master():
    if EAL.does_asset_exist(MASTER):
        return unreal.load_asset(MASTER)
    if not EAL.does_directory_exist(SHARED):
        EAL.make_directory(SHARED)
    tools = unreal.AssetToolsHelpers.get_asset_tools()
    mat = tools.create_asset("M_CC_WalkerCards", SHARED, unreal.Material, unreal.MaterialFactoryNew())
    tex = MEL.create_material_expression(mat, unreal.MaterialExpressionTextureSampleParameter2D, -500, 0)
    tex.set_editor_property("parameter_name", "Color")
    MEL.connect_material_property(tex, "RGB", unreal.MaterialProperty.MP_BASE_COLOR)
    MEL.connect_material_property(tex, "A", unreal.MaterialProperty.MP_OPACITY_MASK)
    rough = MEL.create_material_expression(mat, unreal.MaterialExpressionConstant, -300, 200)
    rough.set_editor_property("r", 0.75)
    MEL.connect_material_property(rough, "", unreal.MaterialProperty.MP_ROUGHNESS)
    spec = MEL.create_material_expression(mat, unreal.MaterialExpressionConstant, -300, 300)
    spec.set_editor_property("r", 0.25)
    MEL.connect_material_property(spec, "", unreal.MaterialProperty.MP_SPECULAR)
    mat.set_editor_property("blend_mode", unreal.BlendMode.BLEND_MASKED)
    mat.set_editor_property("two_sided", True)
    mat.set_editor_property("opacity_mask_clip_value", 0.33)
    mat.set_editor_property("used_with_skeletal_mesh", True)
    MEL.recompile_material(mat)
    EAL.save_asset(MASTER, only_if_is_dirty=False)
    mark("master", path=MASTER)
    return mat


def card_texture(mat):
    """The colour texture of a Rocketbox opacity material (its base colour sample, else any *_opacity_color in its
    folder)."""
    try:
        node = MEL.get_material_property_input_node(mat, unreal.MaterialProperty.MP_BASE_COLOR)
        tex = node.get_editor_property("texture") if node is not None else None
        if tex:
            return tex
    except Exception:
        pass
    try:
        for t in MEL.get_used_textures(mat):
            if "opacity" in t.get_name().lower():
                return t
    except Exception:
        pass
    folder = mat.get_path_name().rsplit("/", 1)[0]
    for a in EAL.list_assets(folder, recursive=False):
        if "opacity_color" in a.lower():
            return unreal.load_asset(a.split(".")[0])
    return None


def fix_mesh(path, inspect_only):
    sk = unreal.load_asset(path)
    rec = {"slots": []}
    mats = list(sk.get_editor_property("materials"))
    changed = False
    for i, sm in enumerate(mats):
        mi = sm.get_editor_property("material_interface")
        name = mi.get_name() if mi else ""
        slot = {"slot": i, "name": str(sm.get_editor_property("material_slot_name")), "material": name}
        if mi is not None and isinstance(mi, unreal.Material):
            slot["blend"] = str(mi.get_editor_property("blend_mode"))
            slot["two_sided"] = bool(mi.get_editor_property("two_sided"))
        if "opacity" in name.lower() and not name.startswith("MI_CC_Cards"):
            tex = card_texture(mi)
            slot["texture"] = tex.get_path_name() if tex else None
            if tex is not None:
                slot["texture_compression"] = str(tex.get_editor_property("compression_settings"))
            if tex is not None and not inspect_only:
                folder = path.rsplit("/", 1)[0]
                mi_name = "MI_CC_Cards_" + name
                mi_path = folder + "/" + mi_name
                if EAL.does_asset_exist(mi_path):
                    inst = unreal.load_asset(mi_path)
                else:
                    inst = unreal.AssetToolsHelpers.get_asset_tools().create_asset(
                        mi_name, folder, unreal.MaterialInstanceConstant, unreal.MaterialInstanceConstantFactoryNew())
                MEL.set_material_instance_parent(inst, master())
                MEL.set_material_instance_texture_parameter_value(inst, "Color", tex)
                EAL.save_asset(mi_path, only_if_is_dirty=False)
                sm.set_editor_property("material_interface", inst)
                mats[i] = sm
                slot["now"] = mi_path
                changed = True
        rec["slots"].append(slot)
    if changed:
        sk.set_editor_property("materials", mats)
    pa = sk.get_editor_property("physics_asset")
    rec["physics_asset"] = pa.get_path_name() if pa else None
    donor = donor_physics()
    if pa is None and donor is not None:
        rec["physics_asset_from"] = donor.get_path_name()
        if not inspect_only:
            sk.set_editor_property("physics_asset", donor)
            rec["physics_asset"] = donor.get_path_name()
            changed = True
    if changed:
        EAL.save_asset(path, only_if_is_dirty=False)
    state["meshes"][path] = rec
    mark("mesh", path=path, changed=changed)


_DONOR_PA = []


def donor_physics():
    """The physics asset a walker mesh without one gets: JOB["physics_from"] (a PhysicsAsset or a walker blueprint),
    default the donor_check blueprint's body mesh's. None when not found."""
    if _DONOR_PA:
        return _DONOR_PA[0]
    pa = None
    src = JOB.get("physics_from") or JOB.get("donor_check") or "/Game/Carla/Blueprints/Walkers/BP_AfroG01_A_G3"
    try:
        a = unreal.load_asset(src)
        if isinstance(a, unreal.PhysicsAsset):
            pa = a
        elif a is not None:
            cdo = unreal.get_default_object(a.generated_class())
            comp = cdo.get_editor_property("mesh")         # ACharacter's body (CharacterMesh0)
            mesh = comp.get_editor_property("skeletal_mesh") if comp else None
            pa = (comp.get_editor_property("physics_asset_override") if comp else None) or \
                (mesh.get_editor_property("physics_asset") if mesh else None)
    except Exception:
        mark("physics_from_error", source=src, error=traceback.format_exc())
    _DONOR_PA.append(pa)
    mark("physics_from", source=src, asset=pa.get_path_name() if pa else None)
    return pa


try:
    mark("start", engine=str(unreal.SystemLibrary.get_engine_version()))
    insp = bool(JOB.get("inspect_only"))
    if JOB.get("donor_check"):
        fix_blueprint(JOB["donor_check"], True)
    bdir = JOB.get("blueprints_dir", "/Game/Carla/Blueprints/Walkers")
    bps = sorted(a.split(".")[0] for a in EAL.list_assets(bdir, recursive=False)
                 if a.rsplit("/", 1)[1].startswith(JOB.get("bp_prefix", "BP_CC_")))
    for b in bps:
        try:
            fix_blueprint(b, insp)
        except Exception:
            mark("blueprint_error", path=b, error=traceback.format_exc())
    mdir = JOB.get("meshes", "/Game/Carla/Static/Pedestrian")
    prefix = JOB.get("prefix", "CC_RB_")
    for sub in sorted(EAL.list_assets(mdir, recursive=True)):
        p = sub.split(".")[0]
        parts = p.rsplit("/", 2)
        if len(parts) < 3 or not parts[1].startswith(prefix) or parts[2] != parts[1]:
            continue                       # the skeletal mesh is named like its folder (CC_RB_x/CC_RB_x)
        try:
            fix_mesh(p, insp)
        except Exception:
            mark("mesh_error", path=p, error=traceback.format_exc())
    mark("done")
except Exception:
    state["error"] = traceback.format_exc()
    mark("ERROR")
