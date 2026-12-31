"""Places of our own catalogues in the assistant's map orders (maporder.py). No network, no SUMO."""
import time
from pathlib import Path

import pytest

from coupledcarla import maporder


class Maker:
    class MapMakerError(Exception):
        pass

    def __init__(self, places=()):
        self.places = list(places)

    def search(self, query, limit=5):
        if not self.places:
            raise self.MapMakerError("not found")
        return list(self.places)

    def size_km(self, size):
        return 1.4

    def estimate_minutes(self, km):
        return 5

    def check_setup(self):
        return []

    def make_map(self, **kw):
        return Path("experiments/places/elsewhere.yaml")


@pytest.mark.parametrize("asked, slugs", [
    ("Suez Canal", {"suez_canal", "port_said"}), ("the Bosphorus", {"istanbul_bosphorus"}), ("Bosporus strait", {"istanbul_bosphorus"}),
    ("Dardanelles", {"canakkale"}), ("Strait of Gibraltar", {"tarifa"}), ("Hormuz", {"hormuz_island"}),
    ("Oresund", {"helsingor"}), ("Helsingør", {"helsingor"}), ("Kiel canal Germany", {"kiel_canal"}), ("Panama canal", {"panama_balboa"}),
    ("Delft", {"delft"}), ("Amsterdam canals", {"amsterdam_canals"}), ("Bergen Norway", {"bergen_vagen"}),
    ("Turkey", set()), ("a harbour", set()), ("Cairo museum", set()), ("", set())])
def test_prepared_places_are_found_by_name(asked, slugs):
    assert {p["slug"] for p in maporder.catalogue(asked)} == slugs


def wait(o):
    t0 = time.time()
    while o.view()["state"] == "building" and time.time() - t0 < 10:
        time.sleep(0.01)
    return o.view()


def test_a_prepared_place_is_built_from_its_catalogue(tmp_path):
    built, told = [], []
    o = maporder.MapOrder(Maker(), prepare=lambda kind, slug, root: built.append((kind, slug)) or slug)
    got = o.find("Hormuz")
    assert "lanes for ships" in got[0]["prepared"] and got[0]["number"] == 1
    order = o.propose(1, "large", "mine")
    assert order["slug"] == "hormuz_island" and order["size"] == "medium" and not built
    assert o.start(lambda name, problem: told.append((name, problem)))
    assert wait(o)["state"] == "ready" and built == [("ports", "hormuz_island")] and told == [("hormuz_island", None)]


def test_a_place_of_the_same_name_elsewhere_stays_on_offer():
    o = maporder.MapOrder(Maker([{"name": "Halifax", "full": "Halifax, England", "lat": 53.7, "lon": -1.9}]))
    got = o.find("Halifax")
    assert "prepared" in got[0] and got[-1]["place"] == "Halifax, England" and "prepared" not in got[-1]
    o.propose(len(got), "small")
    assert o.start() and wait(o)["text"] == "elsewhere"
    with pytest.raises(ValueError, match="not found"):
        maporder.MapOrder(Maker()).find("Atlantis")


def test_a_failed_build_is_told():
    def fail(kind, slug, root):
        raise RuntimeError("no server answered")
    o = maporder.MapOrder(Maker(), prepare=fail)
    o.find("Kiel canal")
    o.propose(1)
    o.start()
    assert wait(o)["state"] == "failed" and "no server" in o.view()["text"]
