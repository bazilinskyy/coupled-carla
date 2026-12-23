"""Who rides the bicycles: many riders on many bikes instead of CARLA's one person per bicycle model.

A CARLA bicycle comes with its rider in one blueprint, and CARLA 1.0 has three bicycles, so every cyclist of a street
was one of three people. data/bike_riders.json lists more: CARLA's own bicycles in the frame colours of the parked ones
(streetlife.BIKE_COLOUR_SHARE), ridden by CARLA's own pedestrians in their own clothes (tools/ue_bike_riders.py builds
them in the content). A server that has them says so by a prop (the table's "marker", see liveries.see).

SUMO keeps CARLA's three bicycles as its vehicle types on every server: they say how a cyclist rides, how long the
bike is and which kind it is, so the demand, the logs and the results do not depend on the content. Only the
blueprint shown is another: for_vehicle() gives each cyclist, once and for the trial, a rider of that kind of bike.
The riders fit the place and the season as the pedestrians do (walkerlooks: the street mix, women and men, no outfit
over its share), and of the bikes with that rider the least used one is taken. Cyclists who come into the scene near each
other or one after the other get different people where the mix has them (near()): until 2026-12-24 the same man in the
same waistcoat rode 13 m behind himself in Delft.

    traffic.bike_riders: auto (default) | stock (CARLA's own three riders)

Kinds of bicycle: traffic.bike_types. When an experiment leaves the default, the server has the riders and the map is
in the Netherlands, NL_COUNT gives the shares instead (shares()); elsewhere the default stands, for want of a count.
On an older server the default stands too: with nearly every bike a city bike, nearly every cyclist would be the one
rider that bike has there.
"""
import json
import math
import random
from functools import lru_cache
from pathlib import Path

DATA = Path(__file__).resolve().parent / "data" / "bike_riders.json"
STOCK_RIDER = {"vehicle.gazelle.omafiets": "walker.pedestrian.0048",     # whose outfit CARLA 1.0's own riders wear
               "vehicle.bh.crossbike": "walker.pedestrian.0017",
               "vehicle.diamondback.century": "walker.pedestrian.0038"}
# Kinds of bicycle ridden in the Netherlands, cyclists counted. FROM A SEARCH EXTRACT, NOT CHECKED IN THE REPORT:
# Goudappel's 2025 field count of bicycle lights for the Dutch ministry
# (https://open.overheid.nl/documenten/bf013808-e10d-4540-a05f-0f1577dbf34b/file). The three named kinds add up to
# 8,474 of the 9,121; the other 647 are of another or an unknown kind and are kept apart as such: the hybrid bicycle
# stands for them here, which is our choice and not a count. A count of lights is probably made in the dark or at
# chosen sites, when fewer sporting cyclists ride: also not checked.
NL_COUNT = {"ordinary": 5425, "e-bike": 2814, "racing or mountain bike": 235, "other or unknown": 647}
NL_KIND = {"ordinary": "vehicle.gazelle.omafiets", "e-bike": "vehicle.gazelle.omafiets",
           "racing or mountain bike": "vehicle.diamondback.century", "other or unknown": "vehicle.bh.crossbike"}

_wanted = True       # traffic.bike_riders of this trial
_seed = 1
_given = {}          # SUMO vehicle -> its blueprint, for the trial
_used = {}           # blueprint -> how many cyclists got it
_where = []          # (blueprint, x, y) of the cyclists given one, in that order
NEAR_M = 80.0        # a cyclist who came into the scene within this of a new one, among the last NEAR_LAST, may ride in
NEAR_LAST = 60       # the same view: the nearest NEAR_N are avoided (replayed on Delft's centre over 24 seeds, pairs
NEAR_N = 14          # within 30 m of each other: the same rider about 3 % -> 1.2 %, the same person about 7.7 % -> 5 %)
_looks = {}          # kind of bicycle -> walkerlooks.Looks over its riders


@lru_cache(maxsize=None)
def table():
    try:
        return json.loads(DATA.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}


@lru_cache(maxsize=None)
def types():
    """{blueprint id: its row of data/bike_riders.json}."""
    return {t["id"]: t for t in table().get("types") or []}


def rider_of(bp_id):
    """The walker blueprint whose body and clothes a bicycle's rider has (None: not known)."""
    t = types().get(bp_id)
    return t["rider"] if t else STOCK_RIDER.get(bp_id)


def stock_of(bp_id):
    """CARLA's own bicycle that a blueprint of ours is made from (any other blueprint: itself)."""
    t = types().get(bp_id)
    return table()["bikes"][t["bike"]]["stock"] if t else bp_id


def setup(tc):
    """A new trial: nobody has a bike yet."""
    global _wanted, _seed
    want = ((tc or {}).get("traffic") or {}).get("bike_riders", "auto")
    _wanted = want not in ("stock", None, False, "none", "off")
    _seed = ((tc or {}).get("traffic") or {}).get("seed", 1)
    for d in (_given, _used, _looks, _where):
        d.clear()


def active():
    """True when this trial's server has the riders and the trial wants them."""
    from . import liveries
    return _wanted and table().get("marker") in liveries.seen()


def shares(bike_types, iso3):
    """traffic.bike_types for a map in country iso3 (see the module doc); bike_types itself where no count is known."""
    if iso3 != "NLD":
        return bike_types
    out = {}
    for kind, n in NL_COUNT.items():
        out[NL_KIND[kind]] = out.get(NL_KIND[kind], 0) + n
    return out


def count(tc, iso3, log=None):
    """The counted kinds of bicycle into traffic.bike_types, when the experiment left the default and the server has
    the riders (module doc)."""
    from . import config
    t = (tc or {}).get("traffic") or {}
    default = config.DEFAULTS["traffic"]["bike_types"]
    if not active() or t.get("bike_types") != default:
        return
    t["bike_types"] = dict(shares(default, iso3))
    if log and t["bike_types"] != default:
        tot = sum(NL_COUNT.values())
        log("bicycles: the kinds counted in the Netherlands (bikeriders.NL_COUNT): "
            + ", ".join(f"{k} {n / tot * 100:.0f} %" for k, n in NL_COUNT.items()))


def _of_kind(stock, lib):
    kind = next((k for k, b in (table().get("bikes") or {}).items() if b["stock"] == stock), None)
    have = {b.id for b in lib.filter("vehicle.*")} if kind else set()
    return [t for t in types().values() if t["bike"] == kind and t["id"] in have]


def _looks_for(stock, lib):
    """The riders of one kind of bicycle as a walkerlooks.Looks of the trial's street, or None with looks off."""
    if stock not in _looks:
        from . import walkerlooks
        base = walkerlooks.for_library(lib)
        lk = None
        if base is not None:
            known = {e["id"]: e for e in walkerlooks.entries_for(walkerlooks.library_walkers(lib, held=()))[0]}
            entries = []
            for t in _of_kind(stock, lib):
                e = known.get(t["rider"])
                if e is not None and not e["child"]:
                    own = t.get("looks") or {}         # clothes of its own: another outfit than the walker's
                    entries.append(dict(e, id=t["id"], **own))
            if entries:
                lk = walkerlooks.Looks(entries, base.street, dict(base.cfg, seed=None), seed=f"{_seed}:{stock}")
        _looks[stock] = lk
    return _looks[stock]


def draw(stock, lib, rng=None, avoid=()):
    """A blueprint id for one more cyclist on this kind of bicycle (stock: CARLA's own blueprint of it), counted;
    stock itself when the server has no riders for it. avoid: blueprint ids already in view."""
    have = _of_kind(stock, lib)
    if not have:
        return stock
    lk = _looks_for(stock, lib)
    if lk is not None:
        faces = tuple({lk.mesh_of(b) for b in avoid} - {None})      # not the same man in another jacket either
        got = lk.pick(rng=rng) if not avoid else lk.choose(lk.draw_group(False, rng), rng=rng, avoid=tuple(avoid) + faces)
        rider, outfit = rider_of(got), lk.outfit_of(got)
        same = [t["id"] for t in have if rider_of(t["id"]) == rider and lk.outfit_of(t["id"]) == outfit]
        same = [i for i in same if i not in avoid] or same
    else:
        same = [t["id"] for t in have if t["id"] not in avoid] or [t["id"] for t in have]
    low = min(_used.get(i, 0) for i in same)
    pick = (rng or random.Random(f"{_seed}:{stock}:{sum(_used.values())}")).choice(
        [i for i in same if _used.get(i, 0) == low])
    _used[pick] = _used.get(pick, 0) + 1
    return pick


def near(xy=None):
    """The blueprints of the cyclists a new one at xy may be seen with: the NEAR_N nearest of those who came in within
    NEAR_M of it (of the last NEAR_LAST); without xy the last NEAR_N."""
    if xy is None:
        return tuple(dict.fromkeys(b for b, _x, _y in _where[-NEAR_N:]))
    d = sorted((math.hypot(x - xy[0], y - xy[1]), b) for b, x, y in _where[-NEAR_LAST:] if x is not None)
    return tuple(dict.fromkeys(b for m, b in d if m < NEAR_M))[:NEAR_N]


def for_vehicle(vid, stock, lib, xy=None):
    """The blueprint id a SUMO vehicle of type `stock` is shown as: for one of CARLA's bicycles its own rider, the
    same one whenever it comes back into view; anything else, or a server without the riders: stock. xy: where it comes
    into the scene, to give it another rider than those around it."""
    if vid is None or stock not in STOCK_RIDER or not active():
        return stock
    if vid not in _given:
        _given[vid] = draw(stock, lib, avoid=near(xy))
        _where.append((_given[vid], *(xy or (None, None))))
    return _given[vid]
