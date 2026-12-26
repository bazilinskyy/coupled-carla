"""Cities whose SUMO is busy (`vehicles` in experiments/cities.yaml, measured, from busy_from up) run SUMO every few ticks, in a thread, asked only
about what is near; their generated experiment files carry those switches and the others none."""
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent


def catalogue():
    return yaml.safe_load((ROOT / "experiments" / "cities.yaml").read_text())


def test_the_measured_number_of_vehicles_gives_a_city_the_sumo_switches():
    from coupledcarla.cities import experiment
    cat = catalogue()
    first = {k: v for k, v in cat["cities"][0].items() if k != "vehicles"}
    at = cat["busy_from"]
    assert experiment({**first, "vehicles": at}, cat)["simulation"] == {"sumo_step": 0.1, "sumo_thread": True,
                                                                       "sumo_near": True}
    assert "simulation" not in experiment({**first, "vehicles": at - 1}, cat)
    assert "simulation" not in experiment(first, cat)                               # a city nobody measured yet


def test_the_committed_city_files_match_the_catalogue():
    cat = catalogue()
    assert not [c["slug"] for c in cat["cities"] if "busy" in c or not c.get("vehicles")]     # numbers, no names
    busy = {c["slug"] for c in cat["cities"] if c["vehicles"] >= cat["busy_from"]}
    assert busy and len(busy) < len(cat["cities"]) / 2
    for c in cat["cities"]:
        exp = yaml.safe_load((ROOT / "experiments" / "cities" / f"{c['slug']}.yaml").read_text())
        assert exp.get("simulation") == (cat["busy_sumo"] if c["slug"] in busy else None), c["slug"]
