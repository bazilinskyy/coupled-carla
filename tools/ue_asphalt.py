"""Asphalt with a real texture for the generated maps' carriageways on CARLA 1.0 (realism round 77, look77).

Pavlo (eindhoven_pedestrian_ehmi, 2026-12-12): the road "has no real texture". A generated map's lanes are built by
the server (OpenDriveGenerator) in MI_RoadAsphalt_Town15, whose UV-mapped maps sample the procedural lane mesh's
vertex-index UVs (0..3 across a lane, one step per vertex along it): from the driver's seat a flat, uniform grey.
coupledcarla/road_surfaces.py now gives every car lane an OpenDRIVE <material surface="asphalt*">, and this tool
makes the materials the server then picks (/Game/CoupledCarla/Paving/MI_Surface_<surface>, the folder the paved
lanes' clinker/pavers/sett already use; server option -carla-road-surface-materials):

    M_CoupledAsphalt     a master sampling a scanned CC0 asphalt (ambientCG Asphalt031: colour, normal, roughness) in
                         world space, two samples (one turned and larger) mixed by a macro noise against the repeat,
                         graded to a variant's colour, plus
                           - macro variation of brightness (tens of metres),
                           - repair patches (darker, smoother binder where a noise passes Patch Share),
                           - wheel tracks and the oil streak between them, from the lane mesh's UV x (vertex index
                             across the lane / Lane UV Width; CARLA's vertex_width_resolution 4 -> 0..3): tracks at
                             27 % and 73 % of the lane, darker and smoother (Track Tone < 1) or lighter where the
                             binder wore off porous asphalt (> 1); meshes without UVs (smoothed junctions) get none,
                           - rain: darker and glossier with CARLA's WeatherMaterialParameters Precipitation.
    MI_Surface_asphalt          dense asphalt, mid grey, some patches (most roads)
    MI_Surface_asphalt_porous   porous asphalt (Dutch ZOAB on main roads): darker, coarser, light wheel tracks
    MI_Surface_asphalt_worn     old residential asphalt: lighter (oxidised), many patches, dark wheel tracks

Usage:
    python tools/ue_asphalt.py --maps DIR             # outside the editor: fetch the maps (CC0), macro noise, asphalt.json
    UnrealEditor-Cmd <CarlaUnreal.uproject> -run=pythonscript -script="<abs>/tools/ue_asphalt.py --maps DIR"

Idempotent (the master is rebuilt in place, instances keep their paths). Cook /Game/CoupledCarla/Paving into
packages. A server without these assets draws such lanes in its RoadMaterial (the old grey), nothing breaks.
"""
import json
import os
import sys

ROOT = "/Game/CoupledCarla/Paving"
MASTER = "M_CoupledAsphalt"
WEATHER_MPC = "/Game/Carla/Blueprints/Weather/Materials/WeatherMaterialParameters"
ASSET, RES = "Asphalt031", "2K"
URL = "https://ambientcg.com/get?file={asset}_{res}-JPG.zip"
MAPS = {"d": "Color", "n": "NormalDX", "r": "Roughness"}
UA = {"User-Agent": "coupledcarla-asphalt-fetch/0.1"}
GRAIN_TILE_M = 2.0        # ambientCG's Asphalt031 covers about 2 m
# variant -> scalar and colour parameters (colour: linear albedo of the binder + stone mix)
VARIANTS = {
    "asphalt": {"Colour": (0.080, 0.080, 0.078), "Grain Contrast": 0.9, "Patch Share": 0.12, "Patch Tone": 0.72,
                "Track Amount": 0.5, "Track Tone": 0.82, "Oil Amount": 0.35, "Macro Var": 0.12, "Roughness": 0.9},
    "asphalt_porous": {"Colour": (0.055, 0.055, 0.056), "Grain Contrast": 1.3, "Patch Share": 0.04,
                       "Patch Tone": 0.8, "Track Amount": 0.55, "Track Tone": 1.25, "Oil Amount": 0.15,
                       "Macro Var": 0.08, "Roughness": 0.95},
    "asphalt_worn": {"Colour": (0.115, 0.113, 0.108), "Grain Contrast": 1.0, "Patch Share": 0.32,
                     "Patch Tone": 0.6, "Track Amount": 0.7, "Track Tone": 0.75, "Oil Amount": 0.5,
                     "Macro Var": 0.18, "Roughness": 0.92},
}
SCALARS = {"Grain Tile M": GRAIN_TILE_M, "Grain Luma": 0.2, "Macro M": 23.0, "Macro B M": 61.0, "Patch M": 9.0,
           "Lane UV Width": 3.0, "Normal Strength": 0.8, "Wet Darken": 0.55, "Wet Roughness": 0.15}


def macro_noise(px=512, seed=11, octaves=(8, 16, 32)):
    """A tiling grey value-noise image (px x px uint8): smooth-stepped lattice noise per octave, wrapped."""
    import numpy as np
    rng = np.random.default_rng(seed)
    acc = np.zeros((px, px), np.float32)
    amp, tot = 1.0, 0.0
    for o in octaves:
        g = rng.random((o, o)).astype(np.float32)
        x = np.arange(px, dtype=np.float32) * o / px
        i0 = np.floor(x).astype(int) % o
        i1 = (i0 + 1) % o
        f = x - np.floor(x)
        f = f * f * (3 - 2 * f)
        rows = g[i0][:, i0] * (1 - f)[None, :] + g[i0][:, i1] * f[None, :]
        rows1 = g[i1][:, i0] * (1 - f)[None, :] + g[i1][:, i1] * f[None, :]
        acc += amp * (rows * (1 - f)[:, None] + rows1 * f[:, None])
        tot += amp
        amp *= 0.5
    acc /= tot
    lo, hi = np.percentile(acc, (1, 99))
    return np.clip((acc - lo) / max(hi - lo, 1e-6) * 255.0, 0, 255).astype(np.uint8)


def linear_luma(rgb):
    import numpy as np
    f = np.asarray(rgb, np.float32) / 255.0
    lin = np.where(f <= 0.04045, f / 12.92, ((f + 0.055) / 1.055) ** 2.4)
    return float((lin @ np.array([0.2126, 0.7152, 0.0722], np.float32)).mean())


def make_maps(d, session=None):
    """Outside the editor: Asphalt031's maps (downloaded once), a macro noise and asphalt.json into d."""
    import io
    import zipfile
    from pathlib import Path
    from PIL import Image
    d = Path(d)
    d.mkdir(parents=True, exist_ok=True)
    want = {k: d / f"T_Asphalt_{k}.jpg" for k in MAPS}
    if not all(p.exists() and p.stat().st_size > 1000 for p in want.values()):
        import requests
        s = session or requests.Session()
        r = s.get(URL.format(asset=ASSET, res=RES), headers=UA, timeout=300)
        r.raise_for_status()
        with zipfile.ZipFile(io.BytesIO(r.content)) as z:
            for k, m in MAPS.items():
                member = next((n for n in z.namelist() if n.endswith(f"_{m}.jpg")), None)
                if member is None:
                    raise RuntimeError(f"{ASSET}: no {m} map")
                want[k].write_bytes(z.read(member))
    macro = d / "T_Asphalt_macro.png"
    if not macro.exists():
        Image.fromarray(macro_noise(), "L").save(macro)
    luma = linear_luma(Image.open(want["d"]).convert("RGB").resize((256, 256)))
    entry = {"d": want["d"].name, "n": want["n"].name, "r": want["r"].name, "macro": macro.name,
             "grain_luma": round(luma, 4), "source": f"ambientCG {ASSET} (CC0 1.0)"}
    (d / "asphalt.json").write_text(json.dumps(entry, indent=1))
    print("asphalt maps in %s: %s" % (d, json.dumps(entry)))
    return entry


# --------------------------------------------------------------------------- editor side

def _import(unreal, path, name, srgb, comp):
    eal = unreal.EditorAssetLibrary
    t = unreal.AssetImportTask()
    t.set_editor_property("filename", path)
    t.set_editor_property("destination_path", ROOT)
    t.set_editor_property("destination_name", name)
    t.set_editor_property("automated", True)
    t.set_editor_property("replace_existing", True)
    t.set_editor_property("save", False)
    unreal.AssetToolsHelpers.get_asset_tools().import_asset_tasks([t])
    tex = eal.load_asset("%s/%s" % (ROOT, name))
    if tex is None:
        raise RuntimeError("not imported: " + path)
    tex.set_editor_property("srgb", srgb)
    tex.set_editor_property("compression_settings", getattr(unreal.TextureCompressionSettings, comp))
    tex.set_editor_property("lod_group", unreal.TextureGroup.TEXTUREGROUP_WORLD)
    eal.save_asset("%s/%s" % (ROOT, name), only_if_is_dirty=False)
    return tex


def build_master(unreal, texs, scalars):
    eal = unreal.EditorAssetLibrary
    mel = unreal.MaterialEditingLibrary
    path = "%s/%s" % (ROOT, MASTER)
    if eal.does_asset_exist(path):
        mat = eal.load_asset(path)
        mel.delete_all_material_expressions(mat)
    else:
        mat = unreal.AssetToolsHelpers.get_asset_tools().create_asset(MASTER, ROOT, unreal.Material,
                                                                      unreal.MaterialFactoryNew())
    pos = [0]

    def node(cls, **props):
        pos[0] += 1
        n = mel.create_material_expression(mat, cls, -3000 + 160 * (pos[0] % 18), -1500 + 90 * (pos[0] // 18))
        for k, v in props.items():
            n.set_editor_property(k, v)
        return n

    alias = {"": ("", "Input"), "UVs": ("UVs", "Coordinates"), "Tex": ("Tex", "Texture", "TextureObject")}

    def link(a, a_out, b, b_in):
        for nm in alias.get(b_in, (b_in,)):
            if mel.connect_material_expressions(a, a_out, b, nm):
                return
        raise RuntimeError("cannot connect %s.%s -> %s.%s" % (a.get_name(), a_out, b.get_name(), b_in))

    def scalar(pname):
        return node(unreal.MaterialExpressionScalarParameter, parameter_name=pname,
                    default_value=float(scalars[pname]))

    def const(v):
        return node(unreal.MaterialExpressionConstant, r=float(v))

    def op(cls, a, b, a_out="", b_out=""):
        n = node(cls)
        link(a, a_out, n, "A")
        link(b, b_out, n, "B")
        return n

    def lerp(a, b, alpha, a_out="", b_out="", alpha_out=""):
        n = node(unreal.MaterialExpressionLinearInterpolate)
        link(a, a_out, n, "A")
        link(b, b_out, n, "B")
        link(alpha, alpha_out, n, "Alpha")
        return n

    def sat(x, x_out=""):
        n = node(unreal.MaterialExpressionSaturate)
        link(x, x_out, n, "")
        return n

    def mask(x, ch):
        n = node(unreal.MaterialExpressionComponentMask, r=ch == "r", g=ch == "g", b=False, a=False)
        link(x, "", n, "")
        return n

    def tex_obj(key, pname, st):
        return node(unreal.MaterialExpressionTextureObjectParameter, parameter_name=pname, texture=texs[key],
                    sampler_type=getattr(unreal.MaterialSamplerType, st))

    def sample(obj, uv, st):
        s = node(unreal.MaterialExpressionTextureSample, sampler_type=getattr(unreal.MaterialSamplerType, st))
        link(obj, "", s, "Tex")
        link(uv, "", s, "UVs")
        return s

    def world_uv(pname, offset=None):
        uv = op(unreal.MaterialExpressionDivide, xy, op(unreal.MaterialExpressionMultiply, scalar(pname), const(100)))
        if offset:
            uv = op(unreal.MaterialExpressionAdd, uv,
                    node(unreal.MaterialExpressionConstant2Vector, r=offset[0], g=offset[1]))
        return uv

    wp = node(unreal.MaterialExpressionWorldPosition)
    xy = node(unreal.MaterialExpressionComponentMask, r=True, g=True, b=False, a=False)
    link(wp, "", xy, "")
    uva = world_uv("Grain Tile M")
    uvb = op(unreal.MaterialExpressionMultiply, op(unreal.MaterialExpressionAppendVector, mask(uva, "g"),
                                                   mask(uva, "r")), const(0.43))
    uvb = op(unreal.MaterialExpressionAdd, uvb, node(unreal.MaterialExpressionConstant2Vector, r=0.31, g=0.67))
    grain = tex_obj("d", "Grain Albedo", "SAMPLERTYPE_COLOR")
    mac = tex_obj("macro", "Asphalt Macro", "SAMPLERTYPE_MASKS")
    m1 = sample(mac, world_uv("Macro M"), "SAMPLERTYPE_MASKS")
    pick = sat(op(unreal.MaterialExpressionMultiply, op(unreal.MaterialExpressionSubtract, m1, const(0.35),
                                                         a_out="R"), const(3.0)))
    g = lerp(sample(grain, uva, "SAMPLERTYPE_COLOR"), sample(grain, uvb, "SAMPLERTYPE_COLOR"), pick,
             a_out="RGB", b_out="RGB")
    luma_w = node(unreal.MaterialExpressionConstant3Vector, constant=unreal.LinearColor(0.2126, 0.7152, 0.0722, 1))
    gl = op(unreal.MaterialExpressionDivide, op(unreal.MaterialExpressionDotProduct, g, luma_w), scalar("Grain Luma"))
    pattern = lerp(const(1.0), gl, scalar("Grain Contrast"))
    colour = node(unreal.MaterialExpressionVectorParameter, parameter_name="Colour",
                  default_value=unreal.LinearColor(0.08, 0.08, 0.078, 1.0))
    col = op(unreal.MaterialExpressionMultiply, colour, pattern, a_out="RGB")
    # brightness over tens of metres
    m2 = sample(mac, world_uv("Macro B M", (0.5, 0.2)), "SAMPLERTYPE_MASKS")
    mv = scalar("Macro Var")
    lo = op(unreal.MaterialExpressionSubtract, const(1.0), mv)
    hi = op(unreal.MaterialExpressionAdd, const(1.0), mv)
    col = op(unreal.MaterialExpressionMultiply, col, lerp(lo, hi, m2, alpha_out="R"))
    # repair patches
    pn = sample(mac, world_uv("Patch M", (0.13, 0.71)), "SAMPLERTYPE_MASKS")
    thr = op(unreal.MaterialExpressionSubtract, const(1.0), scalar("Patch Share"))
    patch = sat(op(unreal.MaterialExpressionMultiply, op(unreal.MaterialExpressionSubtract, pn, thr, a_out="R"),
                   const(25.0)))
    col = lerp(col, op(unreal.MaterialExpressionMultiply, col, scalar("Patch Tone")), patch)
    # wheel tracks and the oil streak from the lane mesh's UV x
    tc = node(unreal.MaterialExpressionTextureCoordinate, coordinate_index=0)
    u = op(unreal.MaterialExpressionDivide, mask(tc, "r"), scalar("Lane UV Width"))

    def band(centre, half):
        d = node(unreal.MaterialExpressionAbs)
        link(op(unreal.MaterialExpressionSubtract, u, const(centre)), "", d, "")
        t = sat(op(unreal.MaterialExpressionSubtract, const(1.0), op(unreal.MaterialExpressionDivide, d,
                                                                       const(half))))
        return op(unreal.MaterialExpressionMultiply, t, t)
    m3 = sample(mac, world_uv("Patch M", (0.83, 0.37)), "SAMPLERTYPE_MASKS")
    vary = lerp(const(0.6), const(1.0), m3, alpha_out="R")
    tracks = op(unreal.MaterialExpressionMultiply, op(unreal.MaterialExpressionMultiply,
                                                      op(unreal.MaterialExpressionAdd, band(0.27, 0.11),
                                                         band(0.73, 0.11)), scalar("Track Amount")), vary)
    col = lerp(col, op(unreal.MaterialExpressionMultiply, col, scalar("Track Tone")), sat(tracks))
    oil = op(unreal.MaterialExpressionMultiply, band(0.5, 0.07), scalar("Oil Amount"))
    col = lerp(col, op(unreal.MaterialExpressionMultiply, col, const(0.7)), sat(oil))
    # roughness: the scan's, smoother in patches and tracks
    rgh = sample(tex_obj("r", "Grain Roughness", "SAMPLERTYPE_MASKS"), uva, "SAMPLERTYPE_MASKS")
    rough = op(unreal.MaterialExpressionMultiply, rgh, scalar("Roughness"), a_out="R")
    rough = lerp(rough, op(unreal.MaterialExpressionMultiply, rough, const(0.8)),
                 sat(op(unreal.MaterialExpressionAdd, patch, tracks)))
    # rain (CARLA's weather sets Precipitation 0..100 in this collection)
    wet = None
    mpc = unreal.EditorAssetLibrary.load_asset(WEATHER_MPC)
    if mpc is not None:
        names = [p.get_editor_property("parameter_name") for p in mpc.get_editor_property("scalar_parameters")]
        pname = next((n for n in names if str(n) == "Precipitation"), None)
        if pname is not None:
            cp = node(unreal.MaterialExpressionCollectionParameter, collection=mpc, parameter_name=pname)
            wet = sat(op(unreal.MaterialExpressionDivide, cp, const(40.0)))
            col = lerp(col, op(unreal.MaterialExpressionMultiply, col, scalar("Wet Darken")), wet)
            rough = lerp(rough, scalar("Wet Roughness"), wet)
    nrm = sample(tex_obj("n", "Grain Normal", "SAMPLERTYPE_NORMAL"), uva, "SAMPLERTYPE_NORMAL")
    flat = node(unreal.MaterialExpressionConstant3Vector, constant=unreal.LinearColor(0, 0, 1, 1))
    normal = lerp(flat, nrm, scalar("Normal Strength"), b_out="RGB")
    for n, prop in ((col, "MP_BASE_COLOR"), (rough, "MP_ROUGHNESS"), (normal, "MP_NORMAL")):
        if not mel.connect_material_property(n, "", getattr(unreal.MaterialProperty, prop)):
            raise RuntimeError("cannot connect " + prop)
    mel.recompile_material(mat)
    eal.save_asset(path, only_if_is_dirty=False)
    unreal.log("[ue_asphalt] %s: %d expressions, rain %s" % (path, mel.get_num_material_expressions(mat),
                                                             "on" if wet is not None else "off"))
    return mat


def in_editor(d):
    import unreal
    eal = unreal.EditorAssetLibrary
    mel = unreal.MaterialEditingLibrary
    entry = json.load(open(os.path.join(d, "asphalt.json")))
    eal.make_directory(ROOT)
    texs = {"d": _import(unreal, os.path.join(d, entry["d"]), "T_Asphalt_d", True, "TC_DEFAULT"),
            "n": _import(unreal, os.path.join(d, entry["n"]), "T_Asphalt_n", False, "TC_NORMALMAP"),
            "r": _import(unreal, os.path.join(d, entry["r"]), "T_Asphalt_r", False, "TC_MASKS"),
            "macro": _import(unreal, os.path.join(d, entry["macro"]), "T_Asphalt_macro", False, "TC_MASKS")}
    scalars = dict(SCALARS)
    scalars["Grain Luma"] = float(entry.get("grain_luma") or SCALARS["Grain Luma"])
    for v in VARIANTS.values():
        for k, val in v.items():
            if k != "Colour":
                scalars.setdefault(k, float(val))
    master = build_master(unreal, texs, scalars)
    tools = unreal.AssetToolsHelpers.get_asset_tools()
    made = []
    for name, params in VARIANTS.items():
        mi_name = "MI_Surface_%s" % name
        path = "%s/%s" % (ROOT, mi_name)
        mi = eal.load_asset(path) if eal.does_asset_exist(path) else tools.create_asset(
            mi_name, ROOT, unreal.MaterialInstanceConstant, unreal.MaterialInstanceConstantFactoryNew())
        mel.set_material_instance_parent(mi, master)
        for k, val in params.items():
            if k == "Colour":
                mel.set_material_instance_vector_parameter_value(mi, "Colour", unreal.LinearColor(*val, 1.0))
            else:
                mel.set_material_instance_scalar_parameter_value(mi, k, float(val))
        mel.update_material_instance(mi)
        eal.save_asset(path, only_if_is_dirty=False)
        made.append(mi_name)
    unreal.log("ASPHALTDONE %s" % ", ".join(made))


def main(argv):
    d = argv[argv.index("--maps") + 1] if "--maps" in argv else None
    if not d:
        raise SystemExit("--maps DIR is needed")
    try:
        import unreal  # noqa: F401
    except ImportError:
        make_maps(d)
        return
    in_editor(d)


if __name__ == "__main__":
    main(sys.argv[1:])
