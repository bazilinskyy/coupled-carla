"""Neutralise the makers' badges of CARLA 1.0's vehicles in an editor tree, from data/vehicle_badges.json.

Editor Python (headless; back the touched .uasset files up first, tools/vehicle_badges.py backup lists them):
    UnrealEditor-Cmd <CarlaUnreal.uproject> -run=pythonscript \
        -script="<abs>/tools/ue_vehicle_badges.py <blanked PNG dir> [--dry-run]"

Per badge entry with a fix:
  texture   the texture is re-imported from <blanked PNG dir>/<texture name>.png (tools/vehicle_badges.py blank:
            the editor's own PNG export with the badge regions filled from their surroundings), keeping every
            setting it had (sRGB, compression, LOD group, streaming, address modes, mips); same size, same UVs
  slot      the blueprint component's (or the mesh's) slot gets fix_material (the body paint or chrome next to it)
  component the blueprint component is hidden in game (a badge modelled as its own part)
  mesh      not here: tools/ue_mesh_badges.py edits the mesh (a badge modelled into the body mesh itself)
Nothing else changes here: meshes, shapes, plates, glass (the Sprinter's glass fix of 2026-12-19 stays). Idempotent.
Logs lines "[badges] ..." and a last "[badges] done N changes".
"""
import json
import os
import sys

import unreal

EAL = unreal.EditorAssetLibrary
HERE = os.path.dirname(os.path.abspath(__file__))
TABLE = os.path.join(os.path.dirname(HERE), "coupledcarla", "data", "vehicle_badges.json")
KEEP = ("srgb", "compression_settings", "lod_group", "never_stream", "mip_gen_settings", "address_x", "address_y",
        "filter", "adjust_brightness", "adjust_saturation", "flip_green_channel", "compression_no_alpha",
        "virtual_texture_streaming", "max_texture_size")


def log(msg):
    unreal.log_warning(f"[badges] {msg}")  # Log verbosity does not reach a commandlet's log


def reimport_texture(asset, png, dry):
    tex = EAL.load_asset(asset.rsplit(".", 1)[0])
    if not isinstance(tex, unreal.Texture2D):
        log(f"SKIP {asset}: not a Texture2D")
        return 0
    if not os.path.exists(png):
        log(f"SKIP {asset}: no {png}")
        return 0
    keep = {}
    for k in KEEP:
        try:
            keep[k] = tex.get_editor_property(k)
        except Exception:  # noqa: BLE001
            pass
    if dry:
        log(f"would re-import {asset} from {png}")
        return 1
    path = asset.rsplit(".", 1)[0]
    task = unreal.AssetImportTask()
    task.filename = png
    task.destination_path = path.rsplit("/", 1)[0]
    task.destination_name = path.rsplit("/", 1)[1]
    task.replace_existing = True
    task.replace_existing_settings = False
    task.automated = True
    task.save = False
    unreal.AssetToolsHelpers.get_asset_tools().import_asset_tasks([task])
    tex = EAL.load_asset(path)
    for k, v in keep.items():
        try:
            tex.set_editor_property(k, v)
        except Exception:  # noqa: BLE001
            pass
    EAL.save_loaded_asset(tex, only_if_is_dirty=False)
    log(f"re-imported {asset} ({tex.blueprint_get_size_x()}x{tex.blueprint_get_size_y()})")
    return 1


def blueprint_components(bp):
    sub = unreal.get_engine_subsystem(unreal.SubobjectDataSubsystem)
    for h in sub.k2_gather_subobject_data_for_blueprint(bp):
        d = sub.k2_find_subobject_data_from_handle(h)
        o = unreal.SubobjectDataBlueprintFunctionLibrary.get_object_for_blueprint(d, bp)
        if isinstance(o, unreal.MeshComponent):
            yield o


def fix_slot(bp_class, b, dry):
    """bp_class: the blueprint's class path (or a mesh path for parked cars)."""
    mat = EAL.load_asset(b["fix_material"].rsplit(".", 1)[0])
    if mat is None:
        log(f"SKIP slot: no {b['fix_material']}")
        return 0
    bad = b["material"].rsplit("/", 1)[-1].split(".")[0]
    obj = EAL.load_asset(bp_class.rsplit(".", 1)[0])
    n = 0
    if isinstance(obj, unreal.Blueprint):
        for c in blueprint_components(obj):
            if b.get("component") and c.get_name() != b["component"]:
                continue
            mats = c.get_materials()
            ov = list(c.get_editor_property("override_materials"))
            for i, m in enumerate(mats):
                if m and m.get_name() == bad and (b.get("slot") is None or b["slot"] == i):
                    while len(ov) <= i:
                        ov.append(None)
                    ov[i] = mat
                    n += 1
                    log(f"{'would set' if dry else 'set'} {obj.get_name()}.{c.get_name()} slot {i}: {bad} -> "
                        f"{mat.get_name()}")
            if n and not dry:
                c.modify()
                c.set_editor_property("override_materials", ov)
        if n and not dry:
            unreal.BlueprintEditorLibrary.compile_blueprint(obj)
            EAL.save_loaded_asset(obj, only_if_is_dirty=False)
    elif isinstance(obj, unreal.StaticMesh):
        sm = list(obj.get_editor_property("static_materials"))
        for i, s in enumerate(sm):
            m = s.get_editor_property("material_interface")
            if m and m.get_name() == bad and (b.get("slot") is None or b["slot"] == i):
                n += 1
                log(f"{'would set' if dry else 'set'} {obj.get_name()} slot {i}: {bad} -> {mat.get_name()}")
                if not dry:
                    obj.set_material(i, mat)
        if n and not dry:
            EAL.save_loaded_asset(obj, only_if_is_dirty=False)
    return n


def hide_component(bp_class, b, dry):
    obj = EAL.load_asset(bp_class.rsplit(".", 1)[0])
    if not isinstance(obj, unreal.Blueprint):
        return 0
    n = 0
    for c in blueprint_components(obj):
        if c.get_name() == b["component"] and not c.get_editor_property("hidden_in_game"):
            n += 1
            log(f"{'would hide' if dry else 'hid'} {obj.get_name()}.{c.get_name()}")
            if not dry:
                c.modify()
                c.set_editor_property("hidden_in_game", True)
                c.set_editor_property("visible", False)
    if n and not dry:
        unreal.BlueprintEditorLibrary.compile_blueprint(obj)
        EAL.save_loaded_asset(obj, only_if_is_dirty=False)
    return n


def main():
    args = sys.argv[1:]
    dry = "--dry-run" in args
    args = [a for a in args if a != "--dry-run"]
    png_dir = args[0] if args else ""
    table = json.load(open(TABLE, encoding="utf-8")).get("vehicles", {})
    vp = os.path.join(unreal.Paths.project_content_dir(), "Carla", "Config", "VehicleParameters.json")
    classes = {}
    for f in [vp] + args[1:]:
        try:
            for v in json.load(open(f, encoding="utf-8")).get("Vehicles", []):
                classes[f"vehicle.{v['Make'].lower()}.{v['Model'].lower()}".replace(" ", "_")] = v["Class"]
        except (OSError, ValueError, KeyError):
            pass
    done, textures = 0, set()
    for vid, e in sorted(table.items()):
        for b in e.get("badges") or []:
            fix = b.get("fix")
            if not fix or fix == "none":
                continue
            if b["where"] == "texture":
                for t in [b["asset"]] + list(b.get("maps") or []):
                    if t not in textures:
                        textures.add(t)
                        done += reimport_texture(t, os.path.join(png_dir, t.rsplit(".", 1)[-1] + ".png"), dry)
            elif b["where"] == "slot":
                target = b.get("blueprint") or classes.get(vid) or vid
                done += fix_slot(target, b, dry)
            elif b["where"] == "component":
                target = b.get("blueprint") or classes.get(vid)
                if target:
                    done += hide_component(target, b, dry)
    log(f"done {done} changes{' (dry run)' if dry else ''}")


main()
