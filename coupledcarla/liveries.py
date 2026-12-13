"""Vehicles with a logo livery stay out of traffic (data/vehicle_liveries.json).

CARLA ships a few models painted as adverts for itself: CARLA 1.0's Mitsubishi Fuso Rosa minibus carries a large
CARLA logo along its side, and its lorry (and 0.9's) the CarlaCola script, a parody of a real drink brand. No real
street has them, and the project shows no brands, so every spawner that turns a wanted model into a server blueprint
(compat.blueprint, crowdtraffic.for_server, the SUMO bridge) skips a blocked one and uses its plain stand-ins.

traffic.liveries: block (default: the file's list) | allow (spawn them, e.g. to film CARLA's own models) |
[blueprint ids] (block these instead). Set per trial by setup() (run.py); the default holds without it.
"""
import json
from functools import lru_cache
from pathlib import Path

DATA = Path(__file__).resolve().parent / "data"
_active = None        # blueprint ids blocked this trial (None: the file's list)


@lru_cache(maxsize=None)
def table():
    """{blueprint id: {why, plain, carla}} of data/vehicle_liveries.json ({} without it)."""
    try:
        return dict(json.loads((DATA / "vehicle_liveries.json").read_text(encoding="utf-8")).get("blocked") or {})
    except (OSError, ValueError):
        return {}


def blocked_ids(tc=None):
    """The blueprint ids traffic.liveries blocks (see the module doc)."""
    want = (((tc or {}).get("traffic") or {}).get("liveries", "block"))
    if want in (None, False, "allow", "off", "none", []):
        return set()
    if isinstance(want, (list, tuple, set)):
        return {str(x) for x in want}
    return set(table())


def setup(tc, log=None):
    """This trial's blocked models (traffic.liveries); returns them."""
    global _active
    _active = blocked_ids(tc)
    if log and _active:
        log(f"liveries: {len(_active)} logo-liveried vehicle models kept out of traffic (data/vehicle_liveries.json): "
            + ", ".join(sorted(_active)))
    return _active


def is_blocked(bp_id, blocked=None):
    blocked = (_active if _active is not None else set(table())) if blocked is None else blocked
    return str(bp_id).split("#")[0] in blocked


def plain(bp_id):
    """The stand-ins of a blocked model, closest first ([] for a model that is not in the file)."""
    return list((table().get(str(bp_id).split("#")[0]) or {}).get("plain") or [])


def expand(names, blocked=None):
    """names with every blocked one replaced by its plain stand-ins (order kept, no repeats, none blocked)."""
    out = []
    for n in names:
        for c in (plain(n) if is_blocked(n, blocked) else [n]):
            if c not in out and not is_blocked(c, blocked):
                out.append(c)
    return out
