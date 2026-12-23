"""Mark a CARLA 1.0 content tree as having the vehicles without makers' emblems (coupledcarla/liveries.py, clean_in).

    python -m tools.content_marker CONTENT_DIR            # add the marker prop(s) of data/vehicle_liveries.json
    python -m tools.content_marker CONTENT_DIR --check    # exit 0 when they are there, 3 otherwise
    python -m tools.content_marker CONTENT_DIR --remove   # e.g. after putting the old meshes back

CONTENT_DIR is .../Unreal/CarlaUnreal/Content. The marker is an entry in Carla/Config/PropParameters.json, so it is
cooked into the package with the edited meshes and every client sees it in the blueprint library
(static.prop.unbranded_vehicles_1); its mesh is the stock dumpster, as a prop needs one. Run it only after
tools/ue_mesh_badges.py and tools/ue_vehicle_badges.py have been applied to the same tree. Stdlib.
"""
import argparse
import json
import sys
from pathlib import Path

DATA = Path(__file__).resolve().parent.parent / "coupledcarla" / "data" / "vehicle_liveries.json"
MESH = "/Game/Carla/Static/Dynamic/00_LegacyAssets/Trash/SM_Dumpster.SM_Dumpster"


def names():
    return [m.rsplit(".", 1)[-1] for m in json.loads(DATA.read_text(encoding="utf-8"))["clean_in"]]


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("content")
    ap.add_argument("--check", action="store_true")
    ap.add_argument("--remove", action="store_true")
    a = ap.parse_args(argv)
    p = Path(a.content) / "Carla" / "Config" / "PropParameters.json"
    raw = p.read_bytes()
    bom = b"\xef\xbb\xbf" if raw.startswith(b"\xef\xbb\xbf") else b""
    d = json.loads(raw.decode("utf-8-sig"))
    key = next(k for k, v in d.items() if isinstance(v, list))
    have = {e["Name"].lower() for e in d[key]}
    if a.check:
        missing = [n for n in names() if n not in have]
        print(f"{p}: " + (f"no {', '.join(missing)}" if missing else "marked"))
        return 3 if missing else 0
    if a.remove:
        d[key] = [e for e in d[key] if e["Name"].lower() not in names()]
    else:
        d[key] += [{"Name": n, "Mesh": MESH, "Size": "Medium", "BaseType": "containers", "SubType": "bins"}
                   for n in names() if n not in have]
    text = json.dumps(d, indent=4, ensure_ascii=False) + "\n"
    p.write_bytes(bom + text.replace("\n", "\r\n" if b"\r\n" in raw else "\n").encode("utf-8"))
    print(f"{p}: {'without' if a.remove else 'with'} {', '.join(names())}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
