"""Renames our own assets in a CARLA 1.0 (UE 5.8) editor tree to the names of coupledcarla/data/asset_renames.json.

    UnrealEditor-Cmd <tree>/Unreal/CarlaUnreal/CarlaUnreal.uproject \\
        -ExecutePythonScript="<repo>/tools/ue_rename_assets.py check|rename <repo>/coupledcarla/data/asset_renames.json" \\
        -unattended -nosplash -nullrhi -nosound

A full editor (-ExecutePythonScript), as tools/ue_street_props.py: the rename goes through AssetTools, which loads
and re-saves every referencer (levels' external actors, blueprints, materials) so they point at the new name, then
the redirectors left at the old names are fixed up and deleted. Nothing else changes: the mesh, its LODs, slots and
collision move as they are.

check   for each entry: whether the old and the new asset exist, its referencers, and each material slot with the
        textures its material instance uses (a real brand's look shows there: a logo texture, lettering)
rename  check, then rename, fix up the redirectors, save, scan again and verify: old gone (no redirector either),
        new present, every old referencer now refers to the new name. An entry already done (old gone, new there)
        is skipped, so the script can run again on a tree that has it.

Back the .uasset files up first (old names and their referencers, which `check` lists). Logs "[rename] ..." lines
and a last "[rename] done MODE problems=N"; the script quits the editor at the end.
"""
import json
import shlex
import sys

import unreal

EAL = unreal.EditorAssetLibrary
AR = unreal.AssetRegistryHelpers.get_asset_registry()
AT = unreal.AssetToolsHelpers.get_asset_tools()


def log(msg):
    unreal.log_warning("[rename] " + str(msg))


def referencers(pkg):
    opts = unreal.AssetRegistryDependencyOptions(
        include_soft_package_references=True, include_hard_package_references=True,
        include_searchable_names=False, include_soft_management_references=False,
        include_hard_management_references=False)
    return sorted(str(p) for p in (AR.get_referencers(pkg, opts) or []) if str(p) != pkg)


def exists(pkg):
    """The asset exists and is not a redirector."""
    if not EAL.does_asset_exist(pkg):
        return False
    a = EAL.find_asset_data(pkg)
    return str(a.asset_class_path.asset_name) != "ObjectRedirector"


def slots(pkg):
    """[(slot, material, [texture paths])] of a static mesh."""
    out = []
    mesh = EAL.load_asset(pkg)
    for s in getattr(mesh, "static_materials", None) or []:
        mi = s.material_interface
        tex = []
        if isinstance(mi, unreal.MaterialInstanceConstant):
            for tv in mi.texture_parameter_values or []:
                if tv.parameter_value:
                    tex.append(tv.parameter_value.get_path_name())
        out.append((str(s.material_slot_name), mi.get_path_name() if mi else None, tex))
    return out


def check(table):
    problems, todo = 0, []
    for old, new in table.items():
        o, n = exists(old), exists(new)
        refs = referencers(old) if EAL.does_asset_exist(old) else []
        log(f"{old} exists={o} -> {new} exists={n}; referencers {len(refs)}: {refs[:40]}")
        if o and n:
            log(f"PROBLEM both {old} and {new} exist")
            problems += 1
        elif o:
            todo.append((old, new))
        elif n:
            log(f"already renamed: {new}")
        else:
            log(f"PROBLEM neither {old} nor {new} exists")
            problems += 1
        for name, mat, tex in slots(old if o else new) if (o or n) else []:
            log(f"  slot {name}: {mat} textures {tex}")
    return problems, todo


def rename(table):
    problems, todo = check(table)
    if problems or not todo:
        return problems
    before = {old: referencers(old) for old, _ in todo}
    data = []
    for old, new in todo:
        d, name = new.rsplit("/", 1)
        data.append(unreal.AssetRenameData(EAL.load_asset(old), d, name))
    ok = AT.rename_assets(data)
    log(f"rename_assets -> {ok}")
    reds = [EAL.load_asset(old) for old, _ in todo if EAL.does_asset_exist(old)]
    reds = [r for r in reds if isinstance(r, unreal.ObjectRedirector)]
    if reds:
        try:
            AT.fixup_referencers(reds, False)
        except TypeError:
            AT.fixup_referencers(reds)
        log(f"fixed up {len(reds)} redirectors")
    for _old, new in todo:
        EAL.save_asset(new, only_if_is_dirty=False)
    unreal.EditorLoadingAndSavingUtils.save_dirty_packages(True, True)
    AR.scan_paths_synchronous(sorted({p.rsplit("/", 1)[0] for pair in todo for p in pair}), True)
    for old, new in todo:
        if EAL.does_asset_exist(old):
            log(f"PROBLEM {old} still there (redirector?)")
            problems += 1
        if not exists(new):
            log(f"PROBLEM {new} missing after the rename")
            problems += 1
        now = referencers(new)
        lost = [r for r in before[old] if r not in now]
        if lost:
            log(f"PROBLEM referencers of {old} that do not refer to {new}: {lost}")
            problems += 1
        log(f"renamed {old} -> {new}; referencers {len(now)}")
    return problems


def main():
    args = [a for a in sys.argv[1:] if a]
    if len(args) == 1:      # -ExecutePythonScript="script mode table" may pass the arguments as one string
        args = shlex.split(args[0])
    mode, path = args[0], args[1]
    table = json.load(open(path))["renamed"]
    AR.search_all_assets(True)
    if mode == "check":
        problems = check(table)[0]
    elif mode == "rename":
        problems = rename(table)
    else:
        raise SystemExit("mode: check|rename")
    log(f"done {mode} problems={problems}")


try:
    main()
except Exception as err:  # noqa: BLE001 - say it in the log, then quit the editor
    log(f"PROBLEM {type(err).__name__}: {err}")
    log("done error problems=1")
finally:
    unreal.SystemLibrary.quit_editor()
