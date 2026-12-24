"""Vehicles with a logo livery stay out of traffic (data/vehicle_liveries.json).

CARLA ships a few models painted as adverts for itself: CARLA 1.0's Mitsubishi Fuso Rosa minibus carries a large
CARLA logo along its side, and its lorry (and 0.9's) the CarlaCola script, a parody of a real drink brand. No real
street has them, and the project shows no brands, so every spawner that turns a wanted model into a server blueprint
(compat.blueprint, crowdtraffic.for_server, the SUMO bridge) skips a blocked one and uses its plain stand-ins.

Maker's emblems (film80, 2026-12-23; Pavlo: no real brands anywhere): most of CARLA 1.0's cars carry their maker's
emblem or name as raised geometry (rings, chevrons, a star, letters), which the painted-out textures of badges.py
do not touch. Those models are in the same list, and the parked-car meshes with one under "parked": parking.py gives
their stalls a plain car.

Bicycles bring their rider with them (part of the blueprint's mesh): the hybrid bicycle's wears a jacket with a real
organisation's emblem (cyc82, 2026-12-23), so it is in the list too, and its share of traffic.bike_types goes to its
stand-in (spread), the city bicycle, whose rider's jacket shows CARLA's own letter only. Content with the clothes
cleaned (data/clothes_marks.json) has its own marker, and with it come many more riders (bikeriders.py). The same
marker frees the walkers held for their clothes ("walkers"; data/walker_holds.json).

Cleaned content (cars81, 2026-12-23): the emblems, the lorry's script and the bus's lettering are out of the meshes
and textures (data/mesh_badges.json, data/vehicle_badges.json), but only in a CARLA 1.0 package built since. Such a
server says so itself: its prop registry has an extra prop (the file's "clean_in" names it), which see() looks for in
the server's blueprint library. The models listed there are free on such a server; on any other, and as long as no
server was asked, they stay blocked.

traffic.liveries: block (default: the file's list) | allow (spawn them, e.g. to film CARLA's own models) |
[blueprint ids] (block these instead). Set per trial by setup() (run.py); the default holds without it.
"""
import json
import time
from functools import lru_cache
from pathlib import Path

DATA = Path(__file__).resolve().parent / "data"
_active = None        # blueprint ids blocked this trial (None: the file's list)
_clean = frozenset()  # markers of cleaned content the server has (see())
_asked = False        # whether a server told its content yet
_old = False          # ... and whether it numbers its walkers as CARLA 0.9 does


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


def markers():
    """The props that tell cleaned content: {blueprint id: {"blocked": [...], "parked": [...]}} it makes free."""
    return dict(_file().get("clean_in") or {})


def see(lib):
    """Take the server's word for its content: lib, its blueprint library (None: no server, everything stays
    blocked). Returns the markers it has. setup() afterwards applies them to the trial."""
    global _clean, _asked, _old
    want = markers()
    _asked = lib is not None
    _old = _asked and any(b.id == "walker.pedestrian.0001" for b in lib)      # CARLA 1.0 starts at 0015
    _clean = frozenset(b.id for b in lib if b.id in want) if lib is not None and want else frozenset()
    return _clean


def seen():
    """The markers of the server see() asked last (none without one)."""
    return _clean


def old_numbers():
    """True when the server seen last numbers its walkers as CARLA 0.9 does."""
    return _old


def probe(host, port, log=None, timeout=20.0, patience=180.0, clock=time.monotonic):
    """see() a server that already runs, before the demand is drawn (run.py makes it before it starts its own
    server; that one is asked once it is up). No server: everything stays blocked. One that listens but does not
    answer yet (it is still opening its level) is asked again for `patience` s: a clip's own car became its stand-in
    because a server of a large twin took longer than 20 s (2026-12-23)."""
    see(None)
    import socket
    end, err = clock() + patience, None
    while True:
        try:
            socket.create_connection((host, port), timeout=2).close()
        except OSError:
            return _clean
        try:
            import carla
            client = carla.Client(host, port)
            client.set_timeout(timeout)
            return see(client.get_world().get_blueprint_library())
        except (OSError, RuntimeError) as e:
            err = e
        if clock() >= end:
            if log:
                log(f"liveries: the server did not tell its content ({err}): models with an emblem stay out")
            return _clean


def ask_again(lib, tc, own, log=None):
    """Once the trial is connected: the content of a server that was started here (own), or that did not answer
    probe(), is known only now. The blocked models follow it (the demand is drawn without it)."""
    before = _clean
    if see(lib) != before or own:
        setup(tc, log)


def freed(kind):
    """The names ("blocked": blueprint ids, "parked": mesh names, "walkers") this server's content has without emblems."""
    return {n for m in _clean for n in markers()[m].get(kind) or []}


def parked_blocked():
    """{parked-car mesh name: which emblem} of the file's "parked" (less those the server has clean)."""
    free = freed("parked")
    return {k: v for k, v in (_file().get("parked") or {}).items() if k not in free}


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
    return set(table()) - freed("blocked")


def setup(tc, log=None):
    """This trial's blocked models (traffic.liveries); returns them."""
    global _active
    _active = blocked_ids(tc)
    if log and _active:
        log(f"liveries: {len(_active)} vehicle models with a logo or a maker's emblem kept out of traffic "
            "(data/vehicle_liveries.json): "
            + ", ".join(sorted(_active)))
    if log and _clean:
        log(f"liveries: this server's content has {len(freed('blocked'))} models and {len(freed('parked'))} parked cars "
            "without their makers' emblems: they drive and park again")
    bikes = ((tc or {}).get("traffic") or {}).get("bike_types")
    # without a server's word a blocked bike stays in the demand: compat.blueprint shows its stand-in if it must
    if _asked and isinstance(bikes, dict) and any(is_blocked(b) for b in bikes):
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
    blocked = (_active if _active is not None else blocked_ids()) if blocked is None else blocked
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
