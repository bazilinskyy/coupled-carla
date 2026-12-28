"""Clean-up after an import into a CARLA 1.0 tree, shared by the tools/ue_*_assets.py scripts and ue_street_props.py.

Interchange makes placeholder materials for a glTF's slots even with import_materials off. The scripts used to delete
every asset in their folder that did not carry one of their own names, so ue_street_props.py also deleted the eight lamp
blueprints of ue_lamp_lights.py (Street/Lights/BP_CC_*), three times in 2026: servers and packages then had no regional
lamp that lights as itself. Now only what this run added can go, and a file that was there before and is gone afterwards
is an error.

    before = ue_sweep.files(folder)                      # first thing in main()
    ...imports...
    ue_sweep.sweep(EAL, root, before, own)               # own: prefixes of the names this script makes
    ...save...
    ue_sweep.check(before, folder)                       # raises when a file is gone
"""
from pathlib import Path


def folder_of(unreal, root):
    """The folder on disk of a /Game/... path."""
    return Path(str(unreal.SystemLibrary.get_project_content_directory())) / root[len("/Game/"):]


def files(folder):
    """The assets on disk below `folder`, as paths relative to it without the ending."""
    folder = Path(folder)
    return {p.relative_to(folder).with_suffix("").as_posix() for p in folder.rglob("*")
            if p.suffix in (".uasset", ".umap")} if folder.is_dir() else set()


def sweep(eal, root, before, own):
    """Delete the assets below `root` that this run added and that none of the `own` prefixes names; returns them."""
    gone = []
    for p in eal.list_assets(root, recursive=True):
        path = str(p).split(".")[0]
        rel = path[len(root):].strip("/")
        if rel not in before and not rel.split("/")[-1].startswith(tuple(own)):
            eal.delete_asset(path)
            gone.append(path)
    return gone


def check(before, folder):
    """Raise when an asset of `before` is no longer on disk."""
    lost = sorted(set(before) - files(folder))
    if lost:
        raise RuntimeError("%d assets that were in %s before this import are GONE, put them back: %s" % (
            len(lost), folder, ", ".join(lost)))
