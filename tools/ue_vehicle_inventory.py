"""Read-only inventory of every spawnable vehicle's look in a CARLA 1.0 project: for each vehicle blueprint (CARLA's
and the packs' VehicleParameters.json) and each parked-car static mesh (data/parked_cars.json "1.0"), the mesh
components with their mesh, material slots (slot name, material, override) and each material instance's parent,
texture and vector parameters. Optionally exports the textures to PNG so badges can be looked for in them.

Editor Python (headless, -nullrhi; changes nothing):
    UnrealEditor-Cmd <CarlaUnreal.uproject> -run=pythonscript \
        -script="<abs>/tools/ue_vehicle_inventory.py <out dir> [--export d|all|none] [--packs <dir>]"

Writes <out dir>/vehicle_inventory.json and, with --export, <out dir>/tex/<texture name>.png (d: base-colour
textures only, by parameter or name; all: every texture). tools/vehicle_badges.py reads the JSON.
"""
import json
import os
import sys

import unreal

EAL = unreal.EditorAssetLibrary
CONTENT_DIR = unreal.Paths.project_content_dir()
TABLE_MARK = "(badge table)"  # a texture named in coupledcarla/data/vehicle_badges.json: always exported
NOT_COLOUR = {"n", "orm", "ormh", "h", "msk", "mask", "ao", "depth", "root", "id", "rch", "dmask", "r", "m", "e"}
BASE_WORDS = ("basecolor", "base color", "diffuse", "albedo", "color", "colour", "_d")


def arg_list():
    a = sys.argv[1:]
    out = a[0] if a and not a[0].startswith("--") else os.path.join(unreal.Paths.project_saved_dir(), "brands78")
    opts = {"--export": "d", "--packs": ""}
    for i, x in enumerate(a):
        if x in opts and i + 1 < len(a):
            opts[x] = a[i + 1]
    return out, opts["--export"], opts["--packs"]


def vehicle_classes(packs):
    files = [os.path.join(CONTENT_DIR, "Carla", "Config", "VehicleParameters.json")]
    if packs and os.path.isdir(packs):
        for root, _dirs, names in os.walk(packs):
            files += [os.path.join(root, n) for n in names if n == "VehicleParameters.json"]
    out = {}
    for f in files:
        try:
            d = json.load(open(f, encoding="utf-8"))
        except (OSError, ValueError):
            continue
        for v in d.get("Vehicles", []):
            bid = f"vehicle.{v.get('Make', '').lower()}.{v.get('Model', '').lower()}".replace(" ", "_")
            out[bid] = v.get("Class", "")
    return out


def path_of(o):
    return o.get_path_name() if o else None


def material_info(m, seen, textures):
    p = path_of(m)
    if not p or p in seen:
        return p
    r = {"class": m.get_class().get_name()}
    seen[p] = r
    if isinstance(m, unreal.MaterialInstance):
        r["parent"] = path_of(m.get_editor_property("parent"))
        tps = {}
        for t in m.get_editor_property("texture_parameter_values") or []:
            name = str(t.get_editor_property("parameter_info").get_editor_property("name"))
            tex = t.get_editor_property("parameter_value")
            tps[name] = path_of(tex)
            if tex:
                textures.setdefault(path_of(tex), set()).add(name)
        r["textures"] = tps
        vps = {}
        for v in m.get_editor_property("vector_parameter_values") or []:
            name = str(v.get_editor_property("parameter_info").get_editor_property("name"))
            c = v.get_editor_property("parameter_value")
            vps[name] = [round(c.r, 4), round(c.g, 4), round(c.b, 4), round(c.a, 4)]
        r["vectors"] = vps
        sps = {}
        for v in m.get_editor_property("scalar_parameter_values") or []:
            name = str(v.get_editor_property("parameter_info").get_editor_property("name"))
            sps[name] = round(float(v.get_editor_property("parameter_value")), 4)
        r["scalars"] = sps
        if r["parent"]:
            material_info(m.get_editor_property("parent"), seen, textures)
    # every texture the material's package depends on (a base material's own texture samples have no
    # parameter; get_used_textures returns nothing in a commandlet without compiled shaders)
    r["used_textures"] = dependency_textures(p)
    for t in r["used_textures"]:
        textures.setdefault(t, set())
    return p


def dependency_textures(asset_path):
    reg = unreal.AssetRegistryHelpers.get_asset_registry()
    opts = unreal.AssetRegistryDependencyOptions(include_soft_package_references=True,
                                                 include_hard_package_references=True)
    out = []
    try:
        deps = reg.get_dependencies(asset_path.rsplit(".", 1)[0], opts) or []
    except Exception:  # noqa: BLE001
        return out
    for d in deps:
        for a in reg.get_assets_by_package_name(d) or []:
            cls = str(a.asset_class_path.asset_name) if hasattr(a, "asset_class_path") else str(a.asset_class)
            if cls == "Texture2D" and str(a.package_name).startswith("/Game/"):
                out.append(f"{a.package_name}.{a.asset_name}")
    return sorted(set(out))


def mesh_slots(mesh):
    out = []
    if isinstance(mesh, unreal.StaticMesh):
        for s in mesh.get_editor_property("static_materials"):
            out.append({"slot": str(s.get_editor_property("material_slot_name")),
                        "material": path_of(s.get_editor_property("material_interface"))})
    elif isinstance(mesh, unreal.SkeletalMesh):
        for s in mesh.get_editor_property("materials"):
            out.append({"slot": str(s.get_editor_property("material_slot_name")),
                        "material": path_of(s.get_editor_property("material_interface"))})
    return out


def component(o, seen, textures):
    r = {"class": o.get_class().get_name(), "name": o.get_name()}
    mesh = None
    for prop in ("static_mesh", "skeletal_mesh_asset", "skeletal_mesh"):
        try:
            mesh = o.get_editor_property(prop)
            if mesh:
                break
        except Exception:  # noqa: BLE001
            continue
    r["mesh"] = path_of(mesh)
    r["slots"] = mesh_slots(mesh) if mesh else []
    try:
        r["override_materials"] = [path_of(m) for m in o.get_editor_property("override_materials")]
    except Exception:  # noqa: BLE001
        r["override_materials"] = []
    try:
        r["visible"] = bool(o.get_editor_property("visible"))
        r["hidden_in_game"] = bool(o.get_editor_property("hidden_in_game"))
    except Exception:  # noqa: BLE001
        pass
    for s in r["slots"]:
        material_info(EAL.load_asset(s["material"]) if s["material"] else None, seen, textures)
    for m in r["override_materials"]:
        if m:
            material_info(EAL.load_asset(m), seen, textures)
    return r


def blueprint_components(bp, seen, textures):
    out = []
    sub = unreal.get_engine_subsystem(unreal.SubobjectDataSubsystem)
    for h in sub.k2_gather_subobject_data_for_blueprint(bp):
        d = sub.k2_find_subobject_data_from_handle(h)
        o = unreal.SubobjectDataBlueprintFunctionLibrary.get_object_for_blueprint(d, bp)
        if isinstance(o, unreal.MeshComponent):
            out.append(component(o, seen, textures))
    return out


def export_textures(textures, out, mode):
    if mode == "none":
        return {}
    os.makedirs(os.path.join(out, "tex"), exist_ok=True)
    done = {}
    for p, params in sorted(textures.items()):
        if not p:
            continue
        name = p.rsplit(".", 1)[-1]
        low = name.lower()
        # a colour texture: by its name or its parameter, or any texture without a non-colour suffix (normal,
        # ORM, masks, ...): a base material's own samples have no parameter, and some packs name them T_Image_3
        is_base = (low.endswith("_d") or any(w in " ".join(params).lower() for w in BASE_WORDS[:6])
                   or any(w in low for w in ("basecolor", "diffuse", "albedo"))
                   or not low.rsplit("_", 1)[-1] in NOT_COLOUR and "normal" not in low and "roughness" not in low)
        if mode == "d" and not is_base and TABLE_MARK not in params:
            continue
        tex = EAL.load_asset(p)
        if not isinstance(tex, unreal.Texture2D) or not p.startswith("/Game/"):
            continue
        # the PNG exporter asserts (and takes the editor down) on float sources: skip HDR textures
        cs = str(tex.get_editor_property("compression_settings")).upper()
        if any(w in cs for w in ("HDR", "FLOAT", "F32")):
            continue
        fn = os.path.join(out, "tex", name + ".png")
        with open(os.path.join(out, "export_progress.txt"), "a", encoding="utf-8") as f:   # names the culprit of a crash
            f.write(f"{p} {cs}\n")
        task = unreal.AssetExportTask()
        task.object = tex
        task.filename = fn
        task.automated = True
        task.prompt = False
        task.replace_identical = True
        task.exporter = unreal.TextureExporterPNG()
        ok = unreal.Exporter.run_asset_export_task(task)
        done[p] = {"png": os.path.basename(fn) if ok else None, "size": [tex.blueprint_get_size_x(),
                                                                          tex.blueprint_get_size_y()]}
    return done


def main():
    out, mode, packs = arg_list()
    os.makedirs(out, exist_ok=True)
    seen, textures, rep = {}, {}, {"blueprints": {}, "parked": {}}
    for bid, cls in sorted(vehicle_classes(packs).items()):
        bp_path = cls.rsplit(".", 1)[0] if cls else ""
        bp = EAL.load_asset(bp_path) if bp_path else None
        if not isinstance(bp, unreal.Blueprint):
            rep["blueprints"][bid] = {"class": cls, "error": "not loaded"}
            continue
        rep["blueprints"][bid] = {"class": cls, "components": blueprint_components(bp, seen, textures)}
        unreal.log_warning(f"[inv] {bid}: {len(rep['blueprints'][bid]['components'])} mesh components")
    parked = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "coupledcarla", "data",
                          "parked_cars.json")
    try:
        meshes = list(json.load(open(parked, encoding="utf-8")).get("1.0", {}))
    except (OSError, ValueError):
        meshes = []
    for mp in meshes:
        for p in [mp] + [mp.replace("_Parked.", "_Glass_Parked.")]:
            m = EAL.load_asset(p.rsplit(".", 1)[0]) if EAL.does_asset_exist(p.rsplit(".", 1)[0]) else None
            if m is None:
                continue
            slots = mesh_slots(m)
            for s in slots:
                material_info(EAL.load_asset(s["material"]) if s["material"] else None, seen, textures)
            rep["parked"][p] = {"slots": slots}
    rep["materials"] = seen
    # the textures the badge table names, so a check can always look at them
    table = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "coupledcarla", "data",
                         "vehicle_badges.json")
    try:
        for e in json.load(open(table, encoding="utf-8")).get("vehicles", {}).values():
            for b in e.get("badges", []):
                if b.get("where") == "texture":
                    for t in [b["asset"]] + list(b.get("maps") or []):
                        if EAL.does_asset_exist(t.rsplit(".", 1)[0]):
                            textures.setdefault(t, set()).add(TABLE_MARK)
    except (OSError, ValueError):
        pass
    rep["textures"] = {p: sorted(v) for p, v in textures.items() if p}
    rep["exported"] = export_textures(textures, out, mode)
    with open(os.path.join(out, "vehicle_inventory.json"), "w", encoding="utf-8") as f:
        json.dump(rep, f, indent=1, sort_keys=True)
    unreal.log_warning(f"[inv] done {len(rep['blueprints'])} blueprints, {len(rep['parked'])} parked meshes, "
               f"{len(seen)} materials, {len(rep['exported'])} textures exported -> {out}")


main()
