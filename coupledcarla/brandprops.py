"""CARLA's own static meshes that show a real brand stay out of our scenery (data/branded_props.json).

Pavlo's rule: no real brands anywhere. Some of CARLA's props carry one in their textures: the CarlaCola vending
machine (a parody of a real drink brand's lettering, as the lorries liveries.py blocks), a road bike with a real
component maker's name on its crank, poster boards with a real university's campaign or a named real landmark.
CARLA's assets are not changed in place; instead
  - scenery.Catalog leaves the blocked meshes out, so no OSM feature (FURNITURE), shared bike (gbfs.py) or parked
    bike (streetlife.carla_bikes) picks one, and
  - Scenery replaces them in a scenery.json built before this table with the entry's "instead" (our own mesh) or
    leaves them out, and drops fallbacks that would spawn one (scrub()).
"""
import json
from functools import lru_cache
from pathlib import Path

DATA = Path(__file__).resolve().parent / "data"


@lru_cache(maxsize=None)
def table():
    """{mesh name: {path, texture, why, instead}} ({} without the file)."""
    try:
        return dict(json.loads((DATA / "branded_props.json").read_text(encoding="utf-8")).get("blocked") or {})
    except (OSError, ValueError):
        return {}


@lru_cache(maxsize=None)
def _paths():
    return {e["path"]: e for e in table().values()}


def blocked(name_or_path):
    """True for a blocked mesh, by its name ("SM_CarlaCola"), its path or its catalogue key under Static."""
    s = str(name_or_path or "")
    if s in _paths():
        return True
    return s.rsplit("/", 1)[-1].split(".", 1)[0] in table()


def instead(path):
    """Our mesh path standing in for a blocked one, or None (left out)."""
    e = _paths().get(path) or table().get(str(path).rsplit("/", 1)[-1].split(".", 1)[0])
    return (e or {}).get("instead")


def scrub(meshes, items, fallbacks=None):
    """A scenery.json's (meshes, items, fallbacks) without the blocked meshes: a blocked mesh's items take its
    "instead" mesh (appended to the list) or are left out (None), and fallbacks to a blocked mesh go. Returns
    (meshes, items, fallbacks, {mesh name: items replaced or left out})."""
    bad = {i: m for i, m in enumerate(meshes) if blocked(m)}
    fb = {k: v for k, v in (fallbacks or {}).items() if not blocked(v)}
    if not bad:
        return meshes, items, fb, {}
    meshes = list(meshes)
    to = {}
    for i, m in bad.items():
        alt = instead(m)
        if alt:
            if alt not in meshes:
                meshes.append(alt)
            to[i] = meshes.index(alt)
        else:
            to[i] = None
    out, n = [], {}
    for it in items:
        if it is not None and it[0] in bad:
            name = bad[it[0]].rsplit(".", 1)[-1]
            n[name] = n.get(name, 0) + 1
            if to[it[0]] is None:
                it = None
            else:
                it = list(it)
                it[0] = to[it[0]]
        out.append(it)
    return meshes, out, fb, n
