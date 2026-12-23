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
    again = [i for i in range(60) if got[i] in got[max(0, i - 6):i]]
    assert len(again) <= 3                                    # a group of the mix with one or two people repeats them
    br.setup(None)
    apart = [br.for_vehicle(f"b{i}", STOCK[0], NEW, (1000.0 * i, 0.0)) for i in range(60)]
    assert len(br.near((59000.0, 0.0))) <= br.NEAR_N and len(set(apart)) >= 12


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
