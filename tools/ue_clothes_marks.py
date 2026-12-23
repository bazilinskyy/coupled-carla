"""Editor side of tools/clothes_marks.py: exports the clothes textures it paints, or puts the painted ones back.

Editor Python (headless; back the files up first, `python tools/clothes_marks.py backup` lists them):
    UnrealEditor-Cmd <CarlaUnreal.uproject> -run=pythonscript -script="<abs>/tools/ue_clothes_marks.py --export DIR"
    UnrealEditor-Cmd <CarlaUnreal.uproject> -run=pythonscript -script="<abs>/tools/ue_clothes_marks.py --import DIR"

Export from a content tree that is not painted yet: the paint is laid over what is exported.
DIR of --import holds manifest.json ({asset: png name}). Every setting of a texture (sRGB, compression, mips, ...) is
kept, as in tools/ue_vehicle_badges.py, whose helper does the import. Idempotent. Logs "[badges] ..." per texture and
a last "[clothes] done N".
"""
import json
import os
import sys

import unreal

HERE = os.path.dirname(os.path.abspath(__file__))
_b = {"__file__": os.path.join(HERE, "ue_vehicle_badges.py"), "__name__": "ue_vehicle_badges"}
_src = open(_b["__file__"], encoding="utf-8").read()
exec(compile(_src.rsplit("\nmain()", 1)[0], "ue_vehicle_badges.py", "exec"), _b)      # its helpers, not its main
_c = {"__file__": os.path.join(HERE, "clothes_marks.py"), "__name__": "clothes_marks"}
exec(compile(open(_c["__file__"], encoding="utf-8").read(), "clothes_marks.py", "exec"), _c)
EAL = unreal.EditorAssetLibrary


def export(folder):
    os.makedirs(folder, exist_ok=True)
    n = 0
    for asset in _c["work"]():
        path = asset.rsplit(".", 1)[0]
        if not EAL.does_asset_exist(path):
            continue                    # a texture set without this map
        task = unreal.AssetExportTask()
        task.object = EAL.load_asset(path)
        task.filename = os.path.join(folder, path.rsplit("/", 1)[1] + ".png")
        task.automated, task.prompt, task.replace_identical = True, False, True
        task.exporter = unreal.TextureExporterPNG()
        n += bool(unreal.Exporter.run_asset_export_task(task))
    return n


def main():
    a = [x for x in sys.argv[1:] if x]
    if len(a) == 1:
        a = a[0].split()
    if a[0] == "--export":
        n = export(a[1])
    else:
        todo = json.load(open(os.path.join(a[1], "manifest.json"), encoding="utf-8"))
        n = sum(_b["reimport_texture"](t, os.path.join(a[1], png), False) for t, png in sorted(todo.items()))
    unreal.log_warning(f"[clothes] done {n}")


main()
