"""Builds the port objects' meshes (tools/port_mesh.py) as Unreal assets in a CARLA 1.0 (UE 5.8) tree, headless:

    python -m tools.port_mesh ~/port-twin/maasmond/port_objects.json /tmp/port     # the glTF meshes (numpy)
    UnrealEditor-Cmd <tree>/Unreal/CarlaUnreal/CarlaUnreal.uproject -run=pythonscript \\
        -script="<repo>/tools/ue_port_assets.py --src /tmp/port" -unattended -nosplash -nullrhi -nosound

Writes /Game/CoupledCarla/Port: every SM_CCPort_*.glb in --src as a static mesh of the same name (no collision), and
M_CCPort_Lit, M_CCPort_Light and MI_CCPort_<slot> instances for port_mesh.py's material slots (buoy colours, frames,
lanterns, tank shell and roof, crane steel, container colours: lit; Light<Colour> and LightAviation: emissive).
The import and material helpers are tools/ue_ship_assets.py's; tools/content_pack.py packs /Game/CoupledCarla.
"""
import argparse
import glob
import os
import shlex
import sys

import unreal

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from tools import ue_ship_assets as S  # noqa: E402
from tools import ue_sweep  # noqa: E402

DEST = "/Game/CoupledCarla/Port"
S.DEST = DEST                     # the ships' helpers import into and make materials in this folder
EAL = unreal.EditorAssetLibrary
MEL = unreal.MaterialEditingLibrary

# port_mesh.COLOURS (sRGB previews) as linear base colours, roughness, metallic; light slots as emissive colours
SRGB = {
    "BuoyRed": (0.78, 0.10, 0.08), "BuoyGreen": (0.05, 0.50, 0.20), "BuoyYellow": (0.95, 0.80, 0.05),
    "BuoyBlack": (0.06, 0.06, 0.07), "BuoyWhite": (0.94, 0.94, 0.92), "BuoyFrame": (0.30, 0.30, 0.32),
    "Lantern": (0.15, 0.15, 0.16),
    "TankShell": (0.88, 0.88, 0.86), "TankRoof": (0.74, 0.74, 0.72), "TankStair": (0.40, 0.40, 0.42),
    "CraneSteel": (0.55, 0.68, 0.80), "CraneHouse": (0.93, 0.93, 0.91), "CraneDark": (0.16, 0.16, 0.18),
    "CraneYellow": (0.93, 0.74, 0.10),
    "BoxRed": (0.62, 0.16, 0.12), "BoxBlue": (0.12, 0.28, 0.55), "BoxGreen": (0.18, 0.42, 0.25),
    "BoxGrey": (0.55, 0.56, 0.57), "BoxWhite": (0.86, 0.86, 0.84), "BoxOrange": (0.85, 0.45, 0.12)}
ROUGH = {"Buoy": 0.45, "Lantern": 0.4, "Tank": 0.55, "Crane": 0.5, "Box": 0.6}
METAL = {"Crane": 0.3, "Box": 0.3, "BuoyFrame": 0.5, "TankStair": 0.5}
LIGHTS = {"LightRed": ((1.0, 0.03, 0.01), 60.0), "LightGreen": ((0.02, 1.0, 0.06), 60.0),
          "LightWhite": ((1.0, 0.95, 0.85), 80.0), "LightYellow": ((1.0, 0.7, 0.03), 60.0),
          "LightAviation": ((1.0, 0.02, 0.01), 60.0)}


def linear(c):
    return tuple(round(v ** 2.2, 4) for v in c)


def pick(table, slot, default):
    key = next((k for k in sorted(table, key=len, reverse=True) if slot.startswith(k)), None)
    return table[key] if key else default


def materials():
    lit = S.new_material("M_CCPort_Lit")
    mp = unreal.MaterialProperty
    MEL.connect_material_property(S.vparam(lit, "BaseColor", (0.5, 0.5, 0.5), -400, 0), "", mp.MP_BASE_COLOR)
    MEL.connect_material_property(S.sparam(lit, "Metallic", 0.0, -400, 150), "", mp.MP_METALLIC)
    MEL.connect_material_property(S.sparam(lit, "Roughness", 0.5, -400, 250), "", mp.MP_ROUGHNESS)
    MEL.recompile_material(lit)
    light = S.new_material("M_CCPort_Light")
    col = S.vparam(light, "Color", (1.0, 1.0, 1.0), -600, 0)
    inten = S.sparam(light, "Intensity", 60.0, -600, 150)
    mul = S.expr(light, unreal.MaterialExpressionMultiply, -300, 50)
    MEL.connect_material_expressions(col, "", mul, "A")
    MEL.connect_material_expressions(inten, "", mul, "B")
    MEL.connect_material_property(mul, "", mp.MP_EMISSIVE_COLOR)
    MEL.connect_material_property(col, "", mp.MP_BASE_COLOR)
    MEL.recompile_material(light)
    for m in (lit, light):
        EAL.save_asset(m.get_path_name().split(".")[0], only_if_is_dirty=False)
    out = {k: S.mi("MI_CCPort_" + k, lit, {"BaseColor": linear(c)},
                   {"Roughness": pick(ROUGH, k, 0.5), "Metallic": pick(METAL, k, 0.0)}) for k, c in SRGB.items()}
    out.update({k: S.mi("MI_CCPort_" + k, light, {"Color": c}, {"Intensity": i}) for k, (c, i) in LIGHTS.items()})
    return out


def main(argv):
    ap = argparse.ArgumentParser()
    ap.add_argument("--src", required=True)
    a = ap.parse_args(argv)
    folder = ue_sweep.folder_of(unreal, DEST)
    before = ue_sweep.files(folder)
    if not EAL.does_directory_exist(DEST):
        EAL.make_directory(DEST)
    mats = materials()
    names = sorted(os.path.basename(p)[:-4] for p in glob.glob(os.path.join(a.src, "SM_CCPort_*.glb")))
    for name in names:
        mesh = S.import_glb(os.path.join(a.src, name + ".glb"), name)
        S.assign(mesh, mats)
        EAL.save_asset("%s/%s" % (DEST, name), only_if_is_dirty=False)
    ue_sweep.sweep(EAL, DEST, before, ("M_CCPort", "MI_CCPort", "SM_CCPort"))      # Interchange's placeholder materials
    unreal.EditorLoadingAndSavingUtils.save_dirty_packages(True, True)
    ue_sweep.check(before, folder)
    S.log("port done: %d meshes" % len(names))


if __name__ == "__main__":
    args = sys.argv[1:]
    if len(args) == 1 and " " in args[0]:        # -script="file --src x" arrives as one string on some builds
        args = shlex.split(args[0])
    main(args)
