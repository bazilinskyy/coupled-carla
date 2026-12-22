"""Read-only look at the textures of static meshes our scenery spawns (CARLA's own props): material slots, material
instances and their textures, exported to PNG, so maker names, logos and real adverts can be looked for in them.

Editor Python (headless, -nullrhi; changes nothing):
    UnrealEditor-Cmd <CarlaUnreal.uproject> -run=pythonscript \\
        -script="<abs>/tools/ue_prop_textures.py <out dir> <mesh path> [<mesh path> ...] [--export d|all]"

Writes <out dir>/prop_textures.json ({mesh: [{slot, material}]}, materials, textures) and <out dir>/tex/<name>.png.
The helpers are tools/ue_vehicle_inventory.py's (material_info, mesh_slots, export_textures), so a prop is read the
same way as a vehicle. Logs "[props] ..." lines and a last "[props] done ...".
"""
import json
import os
import sys

import unreal

_inv = {}
_src = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "ue_vehicle_inventory.py"), encoding="utf-8").read()
exec(compile(_src.rsplit("\nmain()", 1)[0], "ue_vehicle_inventory.py", "exec"), _inv)    # its helpers, not its main
EAL = unreal.EditorAssetLibrary


def main():
    a = [x for x in sys.argv[1:] if x]
    if len(a) == 1:
        a = a[0].split()
    mode = "d"
    if "--export" in a:
        i = a.index("--export")
        mode = a[i + 1]
        a = a[:i] + a[i + 2:]
    out, meshes = a[0], a[1:]
    os.makedirs(out, exist_ok=True)
    seen, textures, rep = {}, {}, {"meshes": {}}
    for mp in meshes:
        pkg = mp.rsplit(".", 1)[0]
        m = EAL.load_asset(pkg) if EAL.does_asset_exist(pkg) else None
        if m is None:
            rep["meshes"][mp] = {"error": "missing"}
            unreal.log_warning(f"[props] missing {mp}")
            continue
        slots = _inv["mesh_slots"](m)
        for s in slots:
            _inv["material_info"](EAL.load_asset(s["material"]) if s["material"] else None, seen, textures)
        rep["meshes"][mp] = {"slots": slots}
        unreal.log_warning(f"[props] {mp}: {len(slots)} slots")
    rep["materials"] = seen
    rep["textures"] = {p: sorted(v) for p, v in textures.items() if p}
    rep["exported"] = _inv["export_textures"](textures, out, mode)
    with open(os.path.join(out, "prop_textures.json"), "w", encoding="utf-8") as f:
        json.dump(rep, f, indent=1, sort_keys=True)
    unreal.log_warning(f"[props] done {len(rep['meshes'])} meshes, {len(seen)} materials, "
                       f"{len(rep['exported'])} textures exported -> {out}")


main()
