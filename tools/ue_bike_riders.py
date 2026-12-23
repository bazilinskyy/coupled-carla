"""Builds the riders and bicycles of data/bike_riders.json in a CARLA 1.0 editor content tree.

Editor Python (headless; back up first: Content/Carla/Config/VehicleParameters.json and, with --grip, the three bike
meshes SK_LeisureBike, SK_RoadBike and SK_CrossBike):
    UnrealEditor-Cmd <CarlaUnreal.uproject> -run=pythonscript \\
        -script="<abs>/tools/ue_bike_riders.py [--only ID ...] [--grip] [--register-only]"

Per type: a copy of its bicycle's blueprint in the table's folder with
  the rider   the mesh and the materials of the walker blueprint named by "rider" (read from CARLA's own registry,
              WalkerParameters.json), "clothes" laid over them by slot name; the rider's animation, place and seat
              stay the bicycle's (every rider shares the skeleton Skel_Pedestrian_G2)
  the frame   the bicycle's "paint" slots (and "guards": mudguards and chain case) in one material instance per
              colour, a child of the bicycle's own paint with only its colour changed
and an entry in VehicleParameters.json, copied from the stock bicycle's. --grip moves the points CARLA's rider
animation puts the wrists on (the bikes' HandlerLeftSocket and HandlerRightSocket) by the table's "grip", so that the
palm lies on the grip and not the wrist. Idempotent. Logs "[riders] ..." lines and a last "[riders] done N types, E
errors". The server learns of the new content from the marker prop: run tools/content_marker.py afterwards.
"""
import json
import os
import sys

import unreal

HERE = os.path.dirname(os.path.abspath(__file__))
_b = {"__file__": os.path.join(HERE, "ue_vehicle_badges.py"), "__name__": "ue_vehicle_badges"}
_src = open(_b["__file__"], encoding="utf-8").read()
exec(compile(_src.rsplit("\nmain()", 1)[0], "ue_vehicle_badges.py", "exec"), _b)      # its helpers, not its main
components = _b["blueprint_components"]
TABLE = os.path.join(os.path.dirname(HERE), "coupledcarla", "data", "bike_riders.json")
EAL = unreal.EditorAssetLibrary
MEL = unreal.MaterialEditingLibrary
CONFIG = os.path.join(unreal.Paths.convert_relative_path_to_full(unreal.Paths.project_content_dir()), "Carla", "Config")


def log(msg):
    unreal.log_warning(f"[riders] {msg}")


def leaf(path):
    return str(path).rsplit("/", 1)[-1].split(".")[0]


def registry(name):
    raw = open(os.path.join(CONFIG, name), "rb").read()
    bom = raw.startswith(b"\xef\xbb\xbf")
    d = json.loads(raw.decode("utf-8-sig"))
    return d, next(k for k, v in d.items() if isinstance(v, list)), bom


def walker_classes():
    d, key, _ = registry("WalkerParameters.json")
    return {f"walker.pedestrian.{str(e.get('Id') or e.get('id')).split('.')[-1]}": e.get("Class") or e.get("class")
            for e in d[key]}


def rider_of(cls):
    """(skeletal mesh, materials) of a walker blueprint."""
    c = unreal.load_class(None, cls)
    mesh = unreal.get_default_object(c).get_editor_property("mesh")
    return mesh.get_skeletal_mesh_asset(), list(mesh.get_materials())


def clothes(mesh, mats, want):
    """mats with the materials `want` {slot name prefix: material name} laid over the mesh's slots of that name."""
    if not want:
        return mats
    reg = unreal.AssetRegistryHelpers.get_asset_registry()
    found = {}
    for a in reg.get_assets_by_path("/Game/Carla/Static/Pedestrian", True):
        if str(a.asset_name) in want.values():
            found[str(a.asset_name)] = a.get_asset()
    slots = [str(m.get_editor_property("material_slot_name")) for m in mesh.get_editor_property("materials")]
    for pre, name in want.items():
        at = [i for i, s in enumerate(slots) if s.startswith(pre)]
        if not at or name not in found:
            raise ValueError(f"{mesh.get_name()}: no slot {pre} or no material {name} (slots {slots})")
        # the exact name first: "phong27" is the jacket, "phong27_soloCe..." the eyebrows
        at = [i for i in at if slots[i] == pre] or at
        for i in at:
            mats[i] = found[name]
    return mats


def paint(folder, parent, colour, rgb, parameter):
    """The bicycle paint `parent` in another colour: a child material instance, made once."""
    name = f"MI_CC_{parent.get_name().removeprefix('MI_')}_{colour}"
    path = f"{folder}/{name}"
    mi = EAL.load_asset(path) if EAL.does_asset_exist(path) else None
    if mi is None:
        mi = unreal.AssetToolsHelpers.get_asset_tools().create_asset(
            name, folder, unreal.MaterialInstanceConstant, unreal.MaterialInstanceConstantFactoryNew())
    MEL.set_material_instance_parent(mi, parent)
    MEL.set_material_instance_vector_parameter_value(mi, parameter, unreal.LinearColor(*rgb, 1.0))
    MEL.update_material_instance(mi)
    EAL.save_loaded_asset(mi, only_if_is_dirty=False)
    return mi


def build(t, table, classes):
    bike = table["bikes"][t["bike"]]
    name = "BP_" + "_".join(t["id"].split(".")[1:])
    path = f"{table['folder']}/{name}"
    if not EAL.does_asset_exist(path) and EAL.duplicate_asset(bike["blueprint"], path) is None:
        raise ValueError(f"cannot copy {bike['blueprint']}")
    bp = EAL.load_asset(path)
    mesh, mats = rider_of(classes[t["rider"]])
    mats = clothes(mesh, mats, t.get("clothes"))
    seen = set()
    for c in list(components(bp)):
        n = c.get_name()
        if not isinstance(c, unreal.SkeletalMeshComponent) or n in seen:
            continue
        seen.add(n)
        c.modify()
        if n.startswith("SkeletalMesh"):
            c.set_skeletal_mesh_asset(mesh)
            c.set_editor_property("override_materials", mats)
        elif n.startswith("VehicleMesh"):
            own = list(c.get_skeletal_mesh_asset().get_editor_property("materials"))
            ov = []
            for m in own:
                m = m.get_editor_property("material_interface")
                if m and m.get_name() in bike["paint"] + bike["guards"]:
                    parent = next(x.get_editor_property("material_interface") for x in own
                                  if x.get_editor_property("material_interface").get_name() == bike["paint"][0])
                    ov.append(paint(table["materials"], parent, t["frame"], table["frames"][t["frame"]],
                                    bike["parameter"]))
                else:
                    ov.append(None)
            c.set_editor_property("override_materials", ov)
    if len(seen) != 2:
        raise ValueError(f"{name}: found the components {sorted(seen)}, not a rider and a bicycle")
    unreal.BlueprintEditorLibrary.compile_blueprint(bp)
    EAL.save_loaded_asset(bp, only_if_is_dirty=False)
    return f"{path}.{name}_C"


def register(table, done):
    d, key, bom = registry("VehicleParameters.json")
    ident = {f"vehicle.{e['Make']}.{e['Model']}".lower(): e for e in d[key]}
    ours = {t["id"] for t in table["types"]}
    entries = [e for e in d[key] if f"vehicle.{e['Make']}.{e['Model']}".lower() not in ours]
    for t in table["types"]:
        if t["id"] not in done:
            continue
        e = dict(ident[table["bikes"][t["bike"]]["stock"]])
        _v, e["Make"], e["Model"] = t["id"].split(".")
        e["Class"] = done[t["id"]]
        entries.append(e)
    d[key] = entries
    text = json.dumps(d, indent="\t", ensure_ascii=False)
    with open(os.path.join(CONFIG, "VehicleParameters.json"), "wb") as f:
        f.write((b"\xef\xbb\xbf" if bom else b"") + text.encode("utf-8"))
    log(f"VehicleParameters.json: {len(entries)} vehicles, {len(done)} of them ours")


def grips(table):
    """Logs, and with a nonzero table entry sets, the wrists' points of each bicycle."""
    for k, b in table["bikes"].items():
        bp = EAL.load_asset(b["blueprint"])
        mesh = next(c.get_skeletal_mesh_asset() for c in components(bp) if c.get_name().startswith("VehicleMesh"))
        x, y, z = table["grip"][k]
        for side, s in (("Left", -1.0), ("Right", 1.0)):
            sock = mesh.find_socket(f"Handler{side}Socket")
            if sock is None:
                log(f"grip {k} {side}: no socket")
                continue
            log(f"grip {k} {side}: {sock.get_path_name()} bone {sock.get_editor_property('bone_name')} at "
                f"{sock.get_editor_property('relative_location')} {sock.get_editor_property('relative_rotation')}")


def main():
    a = [x for x in sys.argv[1:] if x]
    if len(a) == 1:
        a = a[0].split()
    table = json.load(open(TABLE, encoding="utf-8"))
    only = a[a.index("--only") + 1:] if "--only" in a else []
    if "--grip" in a or "--sockets" in a:
        grips(table)
    classes, done, errors = walker_classes(), {}, 0
    for t in table["types"]:
        if only and t["id"] not in only:
            continue
        try:
            done[t["id"]] = build(t, table, classes)
            log(f"{t['id']}: ok")
        except Exception as err:  # noqa: BLE001 - the others still get built
            errors += 1
            log(f"ERROR {t['id']}: {type(err).__name__}: {err}")
    if not only:
        register(table, done)
    log(f"done {len(done)} types, {errors} errors")


main()
