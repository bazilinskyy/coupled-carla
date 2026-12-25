"""How complete are a built map's road markings? Per map: the lanes approaching a signal and how many get a stop
line, lanes of multi-lane approaches and how many get an arrow, markings inside junctions, on cycle lanes or footways,
or on a crosswalk (coupledcarla/markaudit.py; roadmarks.plan).

    python tools/marking_audit.py maps/*                                  # a table, one row per map
    python tools/marking_audit.py maps/shibuya_twin --country JPN         # and the worst examples of each gap
    python tools/marking_audit.py maps/* --json out.json

A map folder needs map.net.xml (and, where it has them, map.xodr, geo.net.xml and map.osm). OSM turn:lanes are read
from map.osm or real/osm_lanes.json; the country from scenery.json unless --country is given.
"""
import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from coupledcarla import markaudit, roadmarks  # noqa: E402


def turn_ways(mdir):
    """The map's OSM turn:lanes ways as the run reads them, [] without them or without the map's projection."""
    if not (mdir / "geo.net.xml").exists():
        return []
    from coupledcarla.signalplan import _xy_of
    return roadmarks.osm_lane_ways(mdir, _xy_of(mdir / "geo.net.xml"))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("maps", nargs="+", type=Path, help="built map folders")
    ap.add_argument("--country", help="ISO 3166 alpha-3 for all the maps (default: each map's own)")
    ap.add_argument("--json", type=Path, help="write the results here")
    args = ap.parse_args()
    results = []
    for mdir in args.maps:
        if not (mdir / "map.net.xml").exists():
            print(f"{mdir}: no map.net.xml, skipped")
            continue
        iso3 = args.country or roadmarks._iso3_of(mdir, {})
        results.append(markaudit.audit(mdir, iso3, osm_ways=turn_ways(mdir), log=lambda *a: None))
    if not results:
        sys.exit("no built maps")
    print(markaudit.table(results))
    for r in results:
        for gap, examples in r["examples"].items():
            print(f"\n{r['map']}: {gap} ({r['gaps'][gap]})")
            for e in examples:
                print(f"  road {e['road']} lane {e['lane']}  x {e['x']}  y {e['y']}  {e.get('marking', '')}".rstrip())
        if r["crossings"]:
            print(f"\n{r['map']}: OSM crossings by paint: {r['crossings']}")
    if args.json:
        args.json.write_text(json.dumps(results, indent=1))


if __name__ == "__main__":
    main()
