"""Who rides the bicycles: many riders on many bikes instead of CARLA's one person per bicycle model.

A CARLA bicycle comes with its rider in one blueprint, and CARLA 1.0 has three bicycles, so every cyclist of a street
was one of three people. data/bike_riders.json lists more: CARLA's own bicycles in the frame colours of the parked ones
(streetlife.BIKE_COLOUR_SHARE), ridden by CARLA's own pedestrians in their own clothes (tools/ue_bike_riders.py builds
them in the content). A server that has them says so by a prop (the table's "marker", see liveries.see).

SUMO keeps CARLA's three bicycles as its vehicle types on every server: they say how a cyclist rides, how long the
bike is and which kind it is, so the demand, the logs and the results do not depend on the content. Only the
blueprint shown is another: for_vehicle() gives each cyclist, once and for the trial, a rider of that kind of bike.
The riders fit the place and the season as the pedestrians do (walkerlooks: the street mix, women and men, no outfit
over its share). The mix says who comes; which of the riders who are that depends on the cyclists who came into the
scene nearby: one unlike them, and of equal ones the least used (_least_seen). Until 2026-12-24 the same man in the
same jacket rode 10 m behind himself in Delft. Replayed on that street's traffic (24 seeds; pairs of cyclists within 30
m of each other): the same rider 3.1 % -> 1.2 %, the same walker, so the same clothes, 8.8 % -> 3.8 %, the same body
18.5 % -> 12.9 %. CARLA has 13 grown-up bodies here, four of them white, so in a Dutch street the last one cannot get
much lower.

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
NEAR_M = 30.0        # how fast a cyclist who came into the scene elsewhere stops counting for a new one (near()),
NEAR_LAST = 60       # of the last so many
SAME_RIDER, SAME_WALKER, SAME_BODY, SAME_FRAME = 4.0, 2.0, 1.0, 0.2          # what a repeat counts (_least_seen)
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


@lru_cache(maxsize=None)
def _bodies():
    from . import walkerlooks
    return {r["blueprint"]: r.get("mesh") for r in walkerlooks.catalogue() if r["carla"] == "1.0"}


def person_of(bp_id):
    """Whose face a bicycle's rider has: CARLA's walkers share bodies (0045 and 0046 are one man), so the body's mesh,
    or the walker where the catalogue does not know it."""
    rider = rider_of(bp_id)
    return _bodies().get(rider) or rider


def _least_seen(pool, around, rng):
    """Of the riders in pool the one least like those around [(blueprint id, how near: 1 next to it, towards 0 far
    away)]: SAME_* say what a repeat of the same rider, walker (person and clothes), body (the person in other
    clothes) and of that person's frame colour counts, added up; then the walker and rider least used in the trial."""
    def key(b):
        cost = 0.0
        for a, w in around:
            if person_of(a) == person_of(b):
                cost += w * (SAME_BODY + SAME_FRAME * (_frame(a) == _frame(b)) + SAME_WALKER *
                             (rider_of(a) == rider_of(b)) + SAME_RIDER * (a == b))
        return (round(cost, 6), sum(n for a, n in _used.items() if rider_of(a) == rider_of(b)), _used.get(b, 0))
    keys = {b: key(b) for b in pool}
    low = min(keys.values())
    return rng.choice([b for b in pool if keys[b] == low])


def _frame(bp_id):
    return (types().get(bp_id) or {}).get("frame")


def draw(stock, lib, rng=None, avoid=(), around=None):
    """A blueprint id for one more cyclist on this kind of bicycle (stock: CARLA's own blueprint of it), counted;
    stock itself when the server has no riders for it. avoid: blueprint ids already in view (around: with how near
    each is, see _least_seen). The street's mix says who comes
    (group, woman or man); which of the riders who are that, _least_seen."""
    have = _of_kind(stock, lib)
    if not have:
        return stock
    around = [(b, 1.0) for b in avoid] if around is None else around
    own = rng or random.Random(f"{_seed}:{stock}:{sum(_used.values())}")
    lk = _looks_for(stock, lib)
    if lk is not None:
        got = lk.pick(rng=rng)
        pick = _least_seen([e["id"] for e in lk.alike(got, lk.drawn[-1])], around, own)
        lk.swapped(got, pick)
    else:
        pick = _least_seen([t["id"] for t in have], around, own)
    _used[pick] = _used.get(pick, 0) + 1
    return pick


def near(xy=None):
    """[(blueprint id, how near)] of the last NEAR_LAST cyclists who came into the scene, for a new one at xy: 1 for
    one who came in on the same spot, a third at NEAR_M; without xy they all count the same."""
    return [(b, math.exp(-math.hypot(x - xy[0], y - xy[1]) / NEAR_M) if xy is not None and x is not None else 1.0)
            for b, x, y in _where[-NEAR_LAST:]]


def for_vehicle(vid, stock, lib, xy=None):
    """The blueprint id a SUMO vehicle of type `stock` is shown as: for one of CARLA's bicycles its own rider, the
    same one whenever it comes back into view; anything else, or a server without the riders: stock. xy: where it comes
    into the scene, to give it another rider than those around it."""
    if vid is None or stock not in STOCK_RIDER or not active():
        return stock
    if vid not in _given:
        _given[vid] = draw(stock, lib, around=near(xy))
        _where.append((_given[vid], *(xy or (None, None))))
    return _given[vid]
