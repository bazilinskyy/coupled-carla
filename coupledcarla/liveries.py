"""Vehicles with a logo livery stay out of traffic (data/vehicle_liveries.json).

CARLA ships a few models painted as adverts for itself: CARLA 1.0's Mitsubishi Fuso Rosa minibus carries a large
CARLA logo along its side, and its lorry (and 0.9's) the CarlaCola script, a parody of a real drink brand. No real
street has them, and the project shows no brands, so every spawner that turns a wanted model into a server blueprint
(compat.blueprint, crowdtraffic.for_server, the SUMO bridge) skips a blocked one and uses its plain stand-ins.

Maker's emblems (film80, 2026-12-23; Pavlo: no real brands anywhere): most of CARLA 1.0's cars carry their maker's
emblem or name as raised geometry (rings, chevrons, a star, letters), which the painted-out textures of badges.py
do not touch. Those models are in the same list, and the parked-car meshes with one under "parked": parking.py gives
their stalls a plain car.

Bicycles bring their rider with them (part of the blueprint's mesh): the omafiets' wears a jacket with a logo, so it is
in the list too, and its share of traffic.bike_types goes evenly to the other bikes (spread).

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


@lru_cache(maxsize=None)
def _file():
    try:
        return json.loads((DATA / "vehicle_liveries.json").read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}


def allowed(tc):
    """True when this trial shows CARLA's cars as they are (traffic.liveries: allow)."""
    want = ((tc or {}).get("traffic") or {}).get("liveries", "block")
    return want in (None, False, "allow", "off", "none", [])


def parked_blocked():
    """{parked-car mesh name: which emblem} of the file's "parked"."""
    return dict(_file().get("parked") or {})


def parked_plain():
    """The parked-car mesh names without an emblem that stand in for those, closest first."""
    return list(_file().get("parked_plain") or [])


def blocked_ids(tc=None):
    """The blueprint ids traffic.liveries blocks (see the module doc)."""
    if allowed(tc):
        return set()
    want = ((tc or {}).get("traffic") or {}).get("liveries", "block")
    if isinstance(want, (list, tuple, set)):
        return {str(x) for x in want}
    return set(table())


def setup(tc, log=None):
    """This trial's blocked models (traffic.liveries); returns them."""
    global _active
    _active = blocked_ids(tc)
    if log and _active:
        log(f"liveries: {len(_active)} vehicle models with a logo or a maker's emblem kept out of traffic (data/vehicle_liveries.json): "
            + ", ".join(sorted(_active)))
    bikes = ((tc or {}).get("traffic") or {}).get("bike_types")
    if isinstance(bikes, dict) and any(is_blocked(b) for b in bikes):
        tc["traffic"]["bike_types"] = spread(bikes)      # SUMO's types, the bike window and the stills draw from it
    return _active


def spread(weights, blocked=None):
    """{blueprint id: weight} with every blocked model's weight shared evenly over its plain stand-ins ({} stays {}):
    traffic.bike_types' omafiets, 4 of 6 bikes, would otherwise all become the first stand-in's rider."""
    out = {}
    for bp, w in (weights or {}).items():
        to = [c for c in plain(bp) if not is_blocked(c, blocked)] if is_blocked(bp, blocked) else []
        for c in to or [bp]:
            out[c] = out.get(c, 0) + w / len(to or [bp])
    return out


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
