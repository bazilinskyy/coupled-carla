"""Builds the riders and bicycles of data/bike_riders.json in a CARLA 1.0 editor content tree.

Editor Python (headless; back up first: Content/Carla/Config/VehicleParameters.json, the table's "both_sides" and, with
--grip, the three bike meshes SK_LeisureBike, SK_RoadBike and SK_CrossBike):
    UnrealEditor-Cmd <CarlaUnreal.uproject> -run=pythonscript \\
        -script="<abs>/tools/ue_bike_riders.py [--grip] [--only ID ...]"

Per type: a copy of its bicycle's blueprint in the table's folder with
  the rider   the mesh and the materials of the walker blueprint named by "rider" (read from CARLA's own registry,
              WalkerParameters.json), "clothes" laid over them by slot name; the rider's animation, place and seat
              stay the bicycle's (every rider shares the skeleton Skel_Pedestrian_G2)
  the frame   the bicycle's "paint" slots (and "guards": mudguards and chain case) in one material instance per
              colour, a child of the bicycle's own paint (or of "paint_like") with only its colour changed
  the luggage a crate or panniers on the rear rack where the type has one ("luggage": import tools/street_props.py's
              SM_CC_NL_BikeCrate_* and SM_CC_NL_BikePanniers_* with tools/ue_street_props.py first)
and an entry in VehicleParameters.json, copied from the stock bicycle's. The table's "both_sides" materials (hair that
CARLA draws from one side only) become two-sided. --grip puts the points that CARLA's rider animation sends the wrists
to (the bikes' HandlerLeftSocket and HandlerRightSocket) where the table's "grip" says, so that the palm lies on the
grip and not the wrist. Idempotent; types and paints the table no longer has are deleted. Logs "[riders] ..." lines
and a last "[riders] done N types, E errors". The server learns of the new content from the marker prop: run
tools/content_marker.py afterwards.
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
LUGGAGE = "/Game/CoupledCarla/Street/NL/Bicycle"
MADE = set()        # the paints of this run
CONTENT = unreal.Paths.convert_relative_path_to_full(unreal.Paths.project_content_dir())
CONFIG = os.path.join(CONTENT, "Carla", "Config")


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
    got = MEL.get_material_instance_vector_parameter_value(mi, parameter)
    if abs(got.r - rgb[0]) + abs(got.g - rgb[1]) + abs(got.b - rgb[2]) > 1e-3:
        raise ValueError(f"{name}: '{parameter}' is not a colour of {parent.get_name()}")
    EAL.save_loaded_asset(mi, only_if_is_dirty=False)
    MADE.add(path)
    return mi


def both_sides(materials):
    """CARLA's own hair materials of the table ({path: scalar parameters to set}) drawn from both sides: saved, and
    read back."""
    for p, scalars in materials.items():
        mi = EAL.load_asset(p)
        o = mi.get_editor_property("base_property_overrides")
        right = o.get_editor_property("override_two_sided") and o.get_editor_property("two_sided") and \
            all(abs(MEL.get_material_instance_scalar_parameter_value(mi, k) - v) < 1e-4 for k, v in scalars.items())
        if not right:
            o.set_editor_property("override_two_sided", True)
            o.set_editor_property("two_sided", True)
            mi.set_editor_property("base_property_overrides", o)
            for k, v in scalars.items():
                MEL.set_material_instance_scalar_parameter_value(mi, k, v)
            MEL.update_material_instance(mi)
            EAL.save_loaded_asset(mi, only_if_is_dirty=False)
        o = mi.get_editor_property("base_property_overrides")
        log(f"{p}: two-sided {o.get_editor_property('override_two_sided') and o.get_editor_property('two_sided')} "
            + " ".join(f"{k} {MEL.get_material_instance_scalar_parameter_value(mi, k):.3g}" for k in scalars))


def luggage(bp, bike, name):
    """What the rear rack carries (one of tools/street_props.py's meshes): a component fixed to the bicycle's frame."""
    sub = unreal.get_engine_subsystem(unreal.SubobjectDataSubsystem)
    lib = unreal.SubobjectDataBlueprintFunctionLibrary
    frame = have = None
    for h in sub.k2_gather_subobject_data_for_blueprint(bp):
        o = lib.get_object_for_blueprint(sub.k2_find_subobject_data_from_handle(h), bp)
        n = o.get_name() if o else ""
        frame = h if n.startswith("VehicleMesh") else frame
        have = o if n.startswith("Luggage") else have
    if have is None:
        new, why = sub.add_new_subobject(unreal.AddNewSubobjectParams(
            parent_handle=frame, new_class=unreal.StaticMeshComponent, blueprint_context=bp))
        if not lib.is_handle_valid(new):
            raise ValueError(f"no luggage component: {why}")
        sub.rename_subobject(new, unreal.Text("Luggage"))
        have = lib.get_object_for_blueprint(sub.k2_find_subobject_data_from_handle(new), bp)
    mesh = EAL.load_asset(f"{LUGGAGE}/{name}")
    if mesh is None:
        raise ValueError(f"no {LUGGAGE}/{name}: import tools/street_props.py's {name} first")
    have.modify()
    have.set_editor_property("static_mesh", mesh)
    have.set_editor_property("relative_location", unreal.Vector(*bike["rack"]))
    have.set_editor_property("relative_rotation", unreal.Rotator(roll=0, pitch=bike.get("rack_pitch", 0), yaw=0))
    have.set_collision_profile_name("NoCollision")
    have.set_editor_property("generate_overlap_events", False)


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
            c.set_editor_property("forced_lod_model", 1 if t.get("near") else 0)       # 1: the nearest mesh, 0: free
        elif n.startswith("VehicleMesh"):
            own = list(c.get_skeletal_mesh_asset().get_editor_property("materials"))
            ov = []
            for m in own:
                m = m.get_editor_property("material_interface")
                if m and m.get_name() in bike["paint"] + bike["guards"]:
                    parent = EAL.load_asset(bike["paint_like"]) if bike.get("paint_like") else next(
                        x.get_editor_property("material_interface") for x in own
                        if x.get_editor_property("material_interface").get_name() == bike["paint"][0])
                    ov.append(paint(table["materials"], parent, t["frame"], table["frames"][t["frame"]],
                                    bike["parameter"]))
                else:
                    ov.append(None)
            c.set_editor_property("override_materials", ov)
    if len(seen) != 2:
        raise ValueError(f"{name}: found the components {sorted(seen)}, not a rider and a bicycle")
    if t.get("luggage"):
        luggage(bp, bike, t["luggage"])
    lean(bp, bike["lean"])
    unreal.BlueprintEditorLibrary.compile_blueprint(bp)
    EAL.save_loaded_asset(bp, only_if_is_dirty=False)
    return f"{path}.{name}_C"


def register(table, done):
    d, key, bom = registry("VehicleParameters.json")
    ident = {f"vehicle.{e['Make']}.{e['Model']}".lower(): e for e in d[key]}
    entries = [e for e in d[key] if not e["Class"].startswith(table["folder"] + "/")]     # dropped types go too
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


def lean(bp, degrees):
    """How far the rider's body leans forward from the saddle (CARLA's own value for every bicycle: 15)."""
    o = unreal.get_default_object(bp.generated_class())
    r = o.get_editor_property("rider_seat_relative_rotation_offset")
    if abs(r.roll - degrees) > 1e-3:
        o.modify()
        o.set_editor_property("rider_seat_relative_rotation_offset",
                              unreal.Rotator(roll=degrees, pitch=r.pitch, yaw=r.yaw))


def grips(table, write):
    """Logs the points of each bicycle that the riders' wrists are put on and, with write, sets those the table's
    "grip" gives: {bicycle: {"Left": [x, y, z], "Right": [x, y, z]}}, the socket's place on its bone (cm). CARLA's
    sockets sit on the skeleton that all two-wheelers share, so a bicycle gets sockets of the same name on its own
    mesh, which go before the skeleton's; the stock blueprint gets the bicycle's "lean" too."""
    for k, b in table["bikes"].items():
        bp = EAL.load_asset(b["blueprint"])
        mesh = next(c.get_skeletal_mesh_asset() for c in components(bp) if c.get_name().startswith("VehicleMesh"))
        n = 0
        for side in ("Left", "Right"):
            sock = mesh.find_socket(f"Handler{side}Socket")
            if sock is None:
                log(f"grip {k} {side}: no socket on {mesh.get_path_name()}")
                continue
            want = (table["grip"].get(k) or {}).get(side)
            at = sock.get_editor_property("relative_location")
            if write and want and max(abs(at.x - want[0]), abs(at.y - want[1]), abs(at.z - want[2])) > 1e-3:
                if sock.get_outer() != mesh:
                    own = unreal.SystemLibrary.duplicate_object(sock, mesh)
                    mesh.modify()
                    mesh.add_socket(own)
                    sock = mesh.find_socket(f"Handler{side}Socket")
                    if sock.get_outer() != mesh:
                        raise ValueError(f"{mesh.get_name()}: its own Handler{side}Socket does not go first")
                sock.modify()
                sock.set_editor_property("relative_location", unreal.Vector(*want))
                n += 1
            log(f"grip {k} {side}: {sock.get_path_name()} on bone {sock.get_editor_property('bone_name')} at "
                f"{at} -> {sock.get_editor_property('relative_location')}")
        if n:
            EAL.save_loaded_asset(mesh, only_if_is_dirty=False)
            log(f"grip {k}: saved {mesh.get_path_name()}")
        if write:
            lean(bp, b["lean"])
            unreal.BlueprintEditorLibrary.compile_blueprint(bp)
            EAL.save_loaded_asset(bp, only_if_is_dirty=False)


def tidy(table):
    """Blueprints and paints of an earlier table that this one no longer has."""
    keep = MADE | {f"{table['folder']}/BP_{'_'.join(t['id'].split('.')[1:])}" for t in table["types"]}
    for kind, folder in (("BP_", table["folder"]), ("MI_CC_", table["materials"])):
        for p in EAL.list_assets(folder, recursive=False):
            p = str(p).split(".")[0]
            if p.rsplit("/", 1)[1].startswith(kind) and p not in keep:
                EAL.delete_asset(p)             # says yes for a blueprint whose file it leaves on disk
                f = os.path.join(CONTENT, *p.split("/")[2:]) + ".uasset"
                if os.path.exists(f):
                    os.remove(f)
                log(f"{p}: deleted")


def main():
    a = [x for x in sys.argv[1:] if x]
    if len(a) == 1:
        a = a[0].split()
    table = json.load(open(TABLE, encoding="utf-8"))
    only = a[a.index("--only") + 1:] if "--only" in a else []
    grips(table, "--grip" in a)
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
        both_sides(table.get("both_sides", {}))
        register(table, done)
        if not errors:
            tidy(table)
    log(f"done {len(done)} types, {errors} errors")


main()
