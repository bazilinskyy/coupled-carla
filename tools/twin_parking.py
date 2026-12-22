"""Write a baked twin's parking surfaces into its map folder (twin_parking.json), for the stall lines (stalllines.py).

    python tools/twin_parking.py ~/twins/europoort_port/EuropoortPort.twin/surfaces.geojson maps/europoort_port_twin
    python tools/twin_parking.py ~/twins/europoort_port/EuropoortPort.twin maps/europoort_port_twin

The first argument is a carla-digitaltwins twin's surfaces.geojson (in its <Name>.twin folder, next to the exported
OpenDRIVE), or that folder. The map's next trial adds the stall lines to its scenery (sceneryfeatures "stall_lines").
"""
import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from coupledcarla import stalllines  # noqa: E402


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("surfaces", help="<Name>.twin/surfaces.geojson, or the <Name>.twin folder")
    ap.add_argument("map_dir")
    a = ap.parse_args(argv)
    src = Path(a.surfaces).expanduser()
    if src.is_dir():
        src = src / "surfaces.geojson"
    rings = stalllines.surfaces_from_geojson(src)
    f = stalllines.write(a.map_dir, rings, src)
    print(f"{f}: {len(rings)} parking surfaces from {src}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
