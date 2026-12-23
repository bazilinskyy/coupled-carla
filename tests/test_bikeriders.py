"""Many riders on many bicycles (coupledcarla/bikeriders.py, data/bike_riders.json)."""
import random

import pytest

from coupledcarla import bikeriders as br, config, liveries, streetlife, walkerlooks as wl
from tests.test_compat import BP, Lib

STOCK = list(br.STOCK_RIDER)
WALKERS = [BP(r["blueprint"], age=r["carla_age"], gender=r["carla_gender"]) for r in wl.catalogue() if r["carla"] == "1.0"]
OLD = Lib([BP(b, base_type="bicycle", number_of_wheels=2) for b in STOCK] + WALKERS)
NEW = Lib(list(OLD) + [BP(t, base_type="bicycle", number_of_wheels=2) for t in br.types()] + [BP(br.table()["marker"])])


@pytest.fixture(autouse=True)
def _clean():
    def reset():
        liveries.see(None)
        liveries.setup(None)
        wl._street, wl._cfg, wl._hold = None, dict(wl.DEFAULTS), None
        wl._bound.clear()
        br.setup(None)
    reset()
    yield
    reset()


def test_the_table_is_whole():
    known = {r["blueprint"]: r for r in wl.catalogue() if r["carla"] == "1.0"}
    d = br.table()
    assert d["marker"] in liveries.markers()
    assert len(br.types()) == len(d["types"]) >= 40
    for t in d["types"]:
        assert t["bike"] in d["bikes"] and t["frame"] in d["frames"]
        assert known[t["rider"]]["age_group"] != "child" and known[t["rider"]]["special"] != "police"
        assert "bike" in t["id"]                                  # what tells a bicycle from its id elsewhere
        assert not t.get("clothes") or t.get("looks")             # other clothes: another outfit in the catalogue's terms
    assert {b["stock"] for b in d["bikes"].values()} == set(STOCK)
    city = [t["frame"] for t in d["types"] if t["bike"] == "city"]
    for colour, share in zip(streetlife.BIKE_COLOURS, streetlife.BIKE_COLOUR_SHARE):
        assert abs(city.count(colour) / len(city) - share) < 0.05


def test_an_older_server_shows_carlas_own_bicycles():
    liveries.see(OLD)
    assert not br.active()
    assert [br.for_vehicle(f"b{i}", STOCK[0], OLD) for i in range(3)] == [STOCK[0]] * 3
    tc = {"traffic": {"bike_types": dict(config.DEFAULTS["traffic"]["bike_types"])}}
    br.count(tc, "NLD")
    assert tc["traffic"]["bike_types"] == config.DEFAULTS["traffic"]["bike_types"]


def test_a_cyclist_keeps_its_rider_and_a_street_has_many():
    liveries.see(NEW)
    wl._street = wl.street("eindhoven")
    got = {i: br.for_vehicle(f"b{i}", STOCK[0], NEW) for i in range(60)}
    assert got == {i: br.for_vehicle(f"b{i}", STOCK[0], NEW) for i in range(60)}
    assert all(br.types()[b]["bike"] == "city" for b in got.values())
    riders = [br.rider_of(b) for b in got.values()]
    assert len(set(riders)) >= 12 and max(riders.count(r) for r in set(riders)) <= 0.25 * 60
    assert br.for_vehicle("car1", "vehicle.kia.niro", NEW) == "vehicle.kia.niro"
    br.setup({"traffic": {"seed": 1}})
    assert got == {i: br.for_vehicle(f"b{i}", STOCK[0], NEW) for i in range(60)}      # the same trial again
    br.setup({"traffic": {"bike_riders": "stock"}})
    assert br.for_vehicle("b1", STOCK[0], NEW) == STOCK[0]


def test_cyclists_who_come_in_together_are_different_people():
    liveries.see(NEW)
    wl._street = wl.street("eindhoven")
    got = [br.for_vehicle(f"b{i}", STOCK[0], NEW, (5.0 * i, 0.0)) for i in range(60)]
    assert got == [br.for_vehicle(f"b{i}", STOCK[0], NEW) for i in range(60)]        # and keep that rider
    assert not [i for i in range(60) if got[i] in got[max(0, i - 6):i]]              # none again within 30 m
    walkers = [br.rider_of(b) for b in got]
    assert len([i for i in range(60) if walkers[i] in walkers[max(0, i - 3):i]]) <= 1
    assert br.near((0.0, 0.0))[0][1] == 1.0 > br.near((0.0, 0.0))[-1][1]


def test_of_one_person_another_outfit_and_frame_comes_first():
    men = [t for t in br.types() if br.person_of(t) == "EuroM01"]
    assert {br.rider_of(t)[-4:] for t in men} == {"0045", "0046"}                    # CARLA's one balding man
    for first in men:
        nxt = br._least_seen(men, [(first, 1.0)], random.Random(1))
        assert br.rider_of(nxt) != br.rider_of(first)
        others = [t for t in men if br.rider_of(t) != br.rider_of(first)]
        assert br._frame(nxt) != br._frame(first) or all(br._frame(t) == br._frame(first) for t in others)
    free = men[-1]
    assert br._least_seen(men, [(t, 1.0) for t in men[:-1]] * 3 + [(free, 0.5)], random.Random(1)) == free


@pytest.mark.parametrize("place", ["eindhoven", "country:USA", "country:JPN", "country:BRA"])
def test_the_mix_of_the_street_stays_whoever_is_around(place):
    who = {r["blueprint"]: (r["group"], r["presentation"]) for r in wl.catalogue() if r["carla"] == "1.0"}
    liveries.see(NEW)
    wl._street = wl.street(place)
    n = 3000
    got = [who[br.rider_of(br.for_vehicle(f"b{i}", STOCK[0], NEW, (5.0 * (i % 40), 0.0)))] for i in range(n)]
    lk = br._looks_for(STOCK[0], NEW)
    want = dict.fromkeys(set(who.values()), 0.0)
    mix = wl._street["residents"] or wl._street["mix"]
    for g in wl.GROUPS:
        cands = lk._for_season(lk.candidates(g))
        for e, w in cands:
            want[who[br.rider_of(e["id"])]] += mix[g] * w / sum(x for _e, x in cands)
    wl._bound.clear()
    br.setup(None)
    lk = br._looks_for(STOCK[0], NEW)                         # the crowd's own picks, which look at nobody around
    plain = [who[br.rider_of(lk.pick())] for _ in range(n)]   # (few outfits for a place: some give way, over())
    for k, share in want.items():
        off = abs(got.count(k) / n - share)
        assert off < max(0.03, abs(plain.count(k) / n - share) + 0.03), (k, off, plain.count(k) / n, share)


def test_without_looks_every_rider_is_as_likely_and_a_view_repeats_none():
    liveries.see(NEW)
    seen = []
    for _ in range(12):
        seen.append(br.draw(STOCK[0], NEW, random.Random(3), avoid=tuple(seen)))
    assert len(set(seen)) == 12


def test_the_dutch_count_says_what_it_does_not_know():
    n = br.NL_COUNT
    assert sum(n.values()) == 9121 and n["other or unknown"] == 9121 - 8474
    mix = br.shares({"x": 1}, "NLD")
    assert set(mix) == set(STOCK) and mix["vehicle.bh.crossbike"] == n["other or unknown"]
    assert br.shares({"x": 1}, "JPN") == {"x": 1} == br.shares({"x": 1}, None)
    liveries.see(NEW)
    tc = {"traffic": {"bike_types": dict(config.DEFAULTS["traffic"]["bike_types"])}}
    br.count(tc, "NLD")
    assert tc["traffic"]["bike_types"] == mix
    own = {"traffic": {"bike_types": {"vehicle.diamondback.century": 1}}}
    br.count(own, "NLD")
    assert own["traffic"]["bike_types"] == {"vehicle.diamondback.century": 1}


def test_a_clip_that_wants_an_omafiets_takes_one_with_another_rider():
    ours = next(t["id"] for t in br.table()["types"] if t["bike"] == "city")
    assert "omafiets" not in ours and br.stock_of(ours) == "vehicle.gazelle.omafiets"
    assert br.stock_of("vehicle.kia.niro") == "vehicle.kia.niro"
