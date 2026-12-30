"""Pull every port of experiments/ports.yaml, write its experiments and build its map.

    python -m coupledcarla.ports                  # tiles, experiments/ports/*.yaml and every map
    python -m coupledcarla.ports --only valletta_port  # one port
    python -m coupledcarla.ports --no-build       # tiles and experiment files only
    python -m coupledcarla.ports --no-fetch       # reuse the tiles (no network for them)

Per port: its tile from global open data (worldport.fetch + build_water: tile_root/<slug>, out of git), the fairway
across the map (worldport.fairway: an OSM recommended track or navigation line, else the channel's centreline), then
experiments/ports/<slug>.yaml (a driver on the port map, map.scenery.port_tile set) and <slug>_ships.yaml (the same
map and ships of the port's role sailing both ways along the fairway, ships.py; each one's whole outline in the
tile's water for the trial's length, in_water), and the map (mapbuild). Every
port's outcome goes to experiments/ports/ports.json (tile, water, bed sources, fairway, map) for the smoke test
(tools/test_ports.py).
"""
import argparse
import json
import math
import time
import traceback
from pathlib import Path

import yaml

from . import cities

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / "experiments" / "ports"
SHIP_SPEED_KN = 7.0
SHIP_MIN_KN = 4.0           # a short lane is sailed slower, to last the trial, down to this; then a smaller hull
TRIAL_S = 300
SHIP_GAP_S = 45.0           # the second ship sets off this long after the first
DEPTH_MARGIN = 1.2          # straits and canals: water at least this many times the ship's draught deep
FIT_LENGTHS = 2.5           # a hull sails a fairway at least this many of its lengths long (else a smaller one)
SMALLER = ["kvlcc2", "cruise", "kcs", "ropax", "feeder", "tanker", "barge", "tug"]     # largest first


def tile_dir(p, cat):
    return f"{cat.get('tile_root', '~/port-twin').rstrip('/')}/{p['slug']}"


def city_block(p):
    return {k: p[k] for k in ("name", "country", "continent", "size", "population", "lat", "lon", "drive")}


def experiment(p, cat):
    """The driver experiment of a port (as cities.experiment, with the port's tile and the terrain floor)."""
    traffic = dict(cat["defaults"]["traffic"])
    traffic.update(cat["size_traffic"].get(p["size"], {}))
    traffic.update(p.get("traffic", {}))
    m = {"name": p["slug"], "bbox": cities.bbox(p["lat"], p["lon"], cat["size_km"]), "lefthand": p["drive"] == "left",
         "elevation_floor_m": cat.get("elevation_floor_m"), "scenery": {"port_tile": tile_dir(p, cat)}}
    m.update(p.get("map", {}))
    return {"name": p["slug"], "city": city_block(p), "port": {"role": p["role"], "tile": tile_dir(p, cat)},
            "map": m, "traffic": traffic,
            "participants": [{"role": "driver", "vehicle": "vehicle.lincoln.mkz_2020", "input": "keyboard",
                              "view": "driver"}],
            "trials": [{"duration_s": TRIAL_S}]}


def hull_length(name):
    from . import shipmodel
    return float(shipmodel.preset(name).lpp)


def fit_hull(name, fairway_m):
    """The hull, or the next smaller one (SMALLER) that fits a fairway this long (FIT_LENGTHS of its length)."""
    names = SMALLER[SMALLER.index(name):] if name in SMALLER else [name] + SMALLER
    for n in names:
        if hull_length(n) * FIT_LENGTHS <= fairway_m:
            return n
    return "tug"


def deep_fairway(p, cat, folder):
    """(fairway, hulls) of a strait or canal: the largest of its ships with water DEPTH_MARGIN times her draught deep
    over a line long enough for her (FIT_LENGTHS), else a smaller one; the hulls that draw no more sail it with her."""
    from . import shipmodel, worldport
    box = cities.bbox(p["lat"], p["lon"], cat["size_km"])
    hulls = list(p.get("ships") or cat["role_ships"][p["role"]])
    draught = {n: shipmodel.preset(n).draught for n in hulls + SMALLER}
    for n in hulls + [x for x in SMALLER if x not in hulls]:
        fw = worldport.fairway(folder, box, min_depth_m=DEPTH_MARGIN * draught[n])
        if fw is not None and fw["length_m"] >= FIT_LENGTHS * hull_length(n):
            fw["min_depth_m"] = round(DEPTH_MARGIN * draught[n], 1)
            return fw, [n] + [x for x in hulls if x != n and draught[x] <= draught[n]]
    return None, hulls


def fleet(p, cat, fw):
    """Two ships of the port's role on the fairway, one each way on its own lane (keeping right, or left where the
    port drives left: a ship keeps to the starboard side of a channel everywhere, COLREG rule 9, so always the
    right), the second SHIP_GAP_S later; on a fairway too narrow for two lanes both go the same way. In a strait or
    canal they also go the same way (a convoy) where they would meet with less than half the wider ship's beam
    between their sides, or with `one_way`; the second then sets off once the first is a ship's length clear of her."""
    hulls = list(p.get("ships") or cat["role_ships"][p["role"]])
    a, b = fit_hull(hulls[0], fw["length_m"]), fit_hull(hulls[1 if len(hulls) > 1 else 0], fw["length_m"])
    two_way = fw["offset_m"] > 0
    gap = SHIP_GAP_S
    if p.get("waterway"):
        from . import shipmodel
        beams = [float(shipmodel.preset(n).beam) for n in (a, b)]
        two_way = 2 * fw["offset_m"] >= sum(beams) / 2 + max(beams) / 2 and not p.get("one_way")
        if not two_way:
            clear = (hull_length(a) + hull_length(b)) / 2 + max(hull_length(a), hull_length(b))
            gap = float(math.ceil(clear / (SHIP_SPEED_KN * shipmodel.KNOT)))
    return [{"id": "first", "hull": a, "speed_kn": SHIP_SPEED_KN, "route": fw["a_to_b"]},
            {"id": "second", "hull": b, "speed_kn": SHIP_SPEED_KN, "start_s": gap,
             "route": fw["b_to_a"] if two_way else fw["a_to_b"]}]


def in_water(ships, folder):
    """The fleet with every ship's whole outline in the tile's water while the trial lasts: a lane whose end lies too
    close to the shore for her starts further on, is sailed slower or by the next smaller hull; the others stay."""
    from . import shipmodel, worldport
    from .shippilot import outline
    out = []
    for s in ships:
        seconds = TRIAL_S - s.get("start_s", 0.0)
        for hull in SMALLER[SMALLER.index(s["hull"]):]:
            got = worldport.lane_in_water(folder, s["route"], outline(shipmodel.preset(hull)),
                                          s["speed_kn"] * shipmodel.KNOT, seconds, SHIP_MIN_KN * shipmodel.KNOT)
            if got is not None:
                break
        else:
            raise ValueError(f"no hull stays in the water on the lane of ship {s['id']}")
        route, speed = got
        kn = s["speed_kn"] if route is s["route"] and speed == s["speed_kn"] * shipmodel.KNOT else \
            math.floor(speed / shipmodel.KNOT * 10.0 + 1e-6) / 10.0
        out.append({**s, "hull": hull, "speed_kn": kn, "route": route})
    return out


def ships_experiment(p, cat, fw):
    e = experiment(p, cat)
    e["name"] = f"{p['slug']}_ships"
    e["traffic"] = dict(e["traffic"], cars_per_hour=min(e["traffic"]["cars_per_hour"], 600))
    e["ships"] = {"visual": "auto", "environment": {"wind_mps": "auto"}, "fleet": in_water(fleet(p, cat, fw), tile_dir(p, cat))}
    return e


def write(path, head, exp):
    path.write_text(head + yaml.safe_dump(exp, sort_keys=False, allow_unicode=True))


def head(p, what):
    return (f"# {p['name']}, {p['country']} ({p['continent']}, {p['size']}, ~{p['population']:,} people, "
            f"{p['drive']}-hand traffic, {p['role']} port): {what}. Generated from experiments/ports.yaml by "
            f"coupledcarla/ports.py.\n")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--only", action="append")
    ap.add_argument("--no-build", action="store_true", help="tiles and experiments only")
    ap.add_argument("--no-fetch", action="store_true", help="reuse the tiles already pulled")
    ap.add_argument("--force", action="store_true", help="rebuild the maps")
    args = ap.parse_args()
    from . import config, mapbuild, worldport
    cat = yaml.safe_load((ROOT / "experiments" / "ports.yaml").read_text())
    OUT.mkdir(exist_ok=True)
    status_path = OUT / "ports.json"
    status = json.loads(status_path.read_text()) if status_path.exists() else {}
    for p in cat["ports"]:
        if args.only and p["slug"] not in args.only:
            continue
        st = {"name": p["name"], "updated": time.strftime("%Y-%m-%dT%H:%M:%S%z")}
        tdir = Path(tile_dir(p, cat)).expanduser()
        try:
            if not args.no_fetch or not (tdir / "coverage.json").exists():
                worldport.fetch(p["lat"], p["lon"], cat["tile_km"], tdir, p["slug"])
                time.sleep(5)       # be gentle with the public Overpass servers
            water = worldport.build_water(tdir, dredged_m=p.get("dredged_m"))
            cov = json.loads((tdir / "coverage.json").read_text())
            st["tile"] = {"crs": cov["crs"], "osm_port_objects": cov["sources"].get("osm", {}).get("port_objects"),
                          "bed": [k for k in ("emodnet", "gebco") if k in cov["sources"]]}
            st["water"] = {k: water[k] for k in ("water_km2", "navigable_km2", "sea_km2", "navigable_by_bed_source_km2",
                                                 "land_raised_to_floor_share")}
            if p.get("waterway"):
                fw, hulls = deep_fairway(p, cat, tdir)
                p = {**p, "ships": hulls}
            else:
                fw = worldport.fairway(tdir, cities.bbox(p["lat"], p["lon"], cat["size_km"]))
            st["fairway"] = None if fw is None else {k: fw[k] for k in ("source", "length_m", "offset_m", "min_depth_m")
                                                     if k in fw}
        except Exception as err:  # noqa: BLE001 - one port failing should not stop the others
            traceback.print_exc()
            st["tile_error"] = f"{type(err).__name__}: {err}"
            fw = None
        path = OUT / f"{p['slug']}.yaml"
        write(path, head(p, "a driver on the port map"), experiment(p, cat))
        ships_path = OUT / f"{p['slug']}_ships.yaml"
        if fw is not None:
            exp = ships_experiment(p, cat, fw)
            write(ships_path, head(p, f"ships on the fairway ({fw['source'].replace('_', ' ')}, "
                                      f"{fw['length_m']:.0f} m)"), exp)
            st["ships"] = [s["hull"] for s in exp["ships"]["fleet"]]
        elif ships_path.exists():
            ships_path.unlink()
        if not args.no_build:
            try:
                mapbuild.build(config.load(path), force=args.force)
                st["map"] = "ok"
            except Exception as err:  # noqa: BLE001
                traceback.print_exc()
                st["map"] = f"FAILED: {type(err).__name__}: {err}"
        elif "map" in status.get(p["slug"], {}):
            st["map"] = status[p["slug"]]["map"]                    # not built now: what it was
        status[p["slug"]] = st
        status_path.write_text(json.dumps(status, indent=1, ensure_ascii=False))
        print(f"{p['slug']:16s} {json.dumps({k: v for k, v in st.items() if k != 'updated'}, ensure_ascii=False)}",
              flush=True)


if __name__ == "__main__":
    main()
