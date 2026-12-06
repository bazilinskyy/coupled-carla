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
import os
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


LEVEL_SOURCE = "level (twinWater)"
ELEMENT = re.compile(r'<userData code="twinWater">.*?</userData>(?:\r?\n)?', re.S)


def element(text):
    """The OpenDRIVE text's twinWater element (with its newline, line ends as "\\n"), or ""."""
    m = ELEMENT.search(text or "")
    return m.group(0).replace("\r\n", "\n") if m else ""


def with_element(text, elem):
    """``text`` with its twinWater element replaced by ``elem`` ("" removes it), put before </OpenDRIVE> as TwinModel
    writes it (twinmodel.water.write_userdata); everything else byte for byte."""
    new = ELEMENT.sub("", text)
    if elem and "</OpenDRIVE>" in new:
        i = new.rindex("</OpenDRIVE>")
        new = new[:i] + (elem if elem.endswith("\n") else elem + "\n") + new[i:]
    return new


def into_scenery(mdir, log=print):
    """Puts the level's water bodies (map.xodr's twinWater) into scenery.json "water" when it has none of its own, or
    replaces the level's water put there before (a re-baked level's). Returns how many bodies were written (0: no twin
    water, the same water as before, or the scenery has water of its own)."""
    mdir = Path(mdir)
    xodr = mdir / "map.xodr"
    if not xodr.exists() or not has_twin_water(xodr.read_text(encoding="utf-8", errors="ignore")):
        return 0
    sj = mdir / "scenery.json"
    try:
        data = json.loads(sj.read_text())
    except (OSError, ValueError):
        data = {}
    if data.get("water") and data.get("water_source") != LEVEL_SOURCE:
        return 0
    water = of_mapdir(mdir)
    if not water or data.get("water") == water:
        return 0
    data["water"] = water
    data["water_source"] = LEVEL_SOURCE
    sj.write_text(json.dumps(data, separators=(",", ":")))
    log(f"scenery: the level's own water: {len(water)} bodies (OpenDRIVE twinWater) -> scenery.json water "
        f"(ships float on it; no scenery water is laid over it)")
    return len(water)


def drop_from_scenery(mdir, log=print):
    """Takes the level's water out of scenery.json again (the level has none now); the scenery's own water stays."""
    sj = Path(mdir) / "scenery.json"
    try:
        data = json.loads(sj.read_text())
    except (OSError, ValueError):
        return False
    if data.get("water_source") != LEVEL_SOURCE:
        return False
    data.pop("water", None)
    data.pop("water_source", None)
    sj.write_text(json.dumps(data, separators=(",", ":")))
    log("scenery: the level has no water of its own (twinWater): scenery.json water taken out")
    return True


def sync(mdir, level_text, log=print):
    """After the level was loaded and its roads matched map.xodr (levelxodr.check): map.xodr's twinWater element
    becomes the level's (a level re-baked with TwinModel's water step differs from its map.xodr only there), and
    scenery.json "water" follows it. The signature (roads, junctions, paving) does not see the element, so SUMO's net
    stamp and xodr_signature.json stay valid; map.xodr keeps its file time (net_status' fallback for maps without a
    net stamp compares it with the net's). Returns how many water bodies the map has now, None when unchanged."""
    mdir = Path(mdir)
    xodr = mdir / "map.xodr"
    if not xodr.exists() or level_text is None:
        return None
    text = xodr.read_text(encoding="utf-8")
    want = element(level_text)
    if element(text) == want:
        n = into_scenery(mdir, log) if want else 0      # a scenery built before the element came in
        return n or None
    st = xodr.stat()
    xodr.write_text(with_element(text, want), encoding="utf-8")
    os.utime(xodr, (st.st_atime, st.st_mtime))
    sig = mdir / "xodr_signature.json"
    try:          # the same signature (the element is no road): only the size it is kept for changes
        d = json.loads(sig.read_text())
        if d.get("size") == st.st_size:
            d["size"] = xodr.stat().st_size
            sig.write_text(json.dumps(d))
    except (OSError, ValueError):
        pass
    if want:
        n = into_scenery(mdir, log)
        log(f"map.xodr: the level's water (twinWater, {len(read(want))} bodies) copied in"
            + (f"; scenery.json water updated ({n} bodies)" if n else ""))
        return len(read(want))
    drop_from_scenery(mdir, log)
    log("map.xodr: the level has no twinWater: taken out of map.xodr")
    return 0
