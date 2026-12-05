"""The water a baked level brings with it (a carla-digitaltwins twin exported with TwinModel's water step, 2026-12-05).

TwinModel's export now burns the twin's rivers, canals, harbours and ponds into its terrain and lays their surfaces at
each body's level (twinmodel/water.py in carla-digitaltwins), and writes the bodies into the level's OpenDRIVE as
<userData code="twinWater">: one line per ring, "<body> <level> x,y x,y ...", CARLA metres -- the same line format as
coupled-carla's own <userData code="coupledcarla.water"> (placement.water_userdata).

For a map on such a level (map.carla_level) mapbuild copies the bodies into scenery.json "water", where ships.py reads
the waterline (ships.scenery_level) and the realism checks find the water, so nothing of coupled-carla's own water
(the scenery's water squares, a port tile's water: map.scenery.port_tile) is laid over the level's: those belong to
the ground scenery a baked level never gets (mapbuild.build_scenery). A level baked before the water step has no
such element: then nothing changes.
"""
from __future__ import annotations

import json
import re
from pathlib import Path

CODES = ("twinWater", "coupledcarla.water")


def read(text):
    """[{"level", "rings": [[[x, y], ...], ...]}] from an OpenDRIVE text's water <userData> (twinWater first, then
    coupledcarla.water), one entry per body, in the order the bodies first appear."""
    for code in CODES:
        m = re.search(r'<userData code="%s">(.*?)</userData>' % re.escape(code), text or "", re.S)
        if not m:
            continue
        bodies = {}
        for line in m.group(1).strip().splitlines():
            parts = line.split()
            if len(parts) < 5:
                continue
            try:
                k, level = parts[0], float(parts[1])
                ring = [[float(a) for a in p.split(",")[:2]] for p in parts[2:]]
            except ValueError:
                continue
            bodies.setdefault(k, {"level": round(level, 3), "rings": []})["rings"].append(ring)
        if bodies:
            return list(bodies.values())
    return []


def of_mapdir(mdir):
    """The water bodies of a map folder's map.xodr (the level's own OpenDRIVE on a map.carla_level map)."""
    p = Path(mdir) / "map.xodr"
    if not p.exists():
        return []
    return read(p.read_text(encoding="utf-8", errors="ignore"))


def has_twin_water(text):
    return '<userData code="twinWater">' in (text or "")


def into_scenery(mdir, log=print):
    """Puts the level's water bodies (map.xodr's twinWater) into scenery.json "water" when it has none of its own.
    Returns how many bodies were written (0: no twin water, or the scenery has its water already)."""
    mdir = Path(mdir)
    xodr = mdir / "map.xodr"
    if not xodr.exists() or not has_twin_water(xodr.read_text(encoding="utf-8", errors="ignore")):
        return 0
    sj = mdir / "scenery.json"
    try:
        data = json.loads(sj.read_text())
    except (OSError, ValueError):
        data = {}
    if data.get("water"):
        return 0
    water = of_mapdir(mdir)
    if not water:
        return 0
    data["water"] = water
    data["water_source"] = "level (twinWater)"
    sj.write_text(json.dumps(data, separators=(",", ":")))
    log(f"scenery: the level's own water: {len(water)} bodies (OpenDRIVE twinWater) -> scenery.json water "
        f"(ships float on it; no scenery water is laid over it)")
    return len(water)
