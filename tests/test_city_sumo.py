"""Cities whose SUMO is busy (busy: true in experiments/cities.yaml) run SUMO every few ticks, in a thread, asked only
about what is near; their generated experiment files carry those switches and the others none."""
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent


def catalogue():
    return yaml.safe_load((ROOT / "experiments" / "cities.yaml").read_text())


def test_a_busy_city_gets_the_sumo_switches_and_a_quiet_one_none():
    from coupledcarla.cities import experiment
    cat = catalogue()
    busy = {**cat["cities"][0], "slug": "x", "busy": True}
    quiet = {**cat["cities"][0], "slug": "y"}
    quiet.pop("busy", None)
    assert experiment(busy, cat)["simulation"] == {"sumo_step": 0.1, "sumo_thread": True, "sumo_near": True}
    assert "simulation" not in experiment(quiet, cat)


def test_the_committed_city_files_match_the_catalogue():
    cat = catalogue()
    busy = {c["slug"] for c in cat["cities"] if c.get("busy")}
    assert busy == {"london_westminster", "lyon", "new_york_midtown", "portland_or", "auckland",
                    "tokyo_shibuya", "taipei", "sydney"}
    for c in cat["cities"]:
        exp = yaml.safe_load((ROOT / "experiments" / "cities" / f"{c['slug']}.yaml").read_text())
        assert exp.get("simulation") == (cat["busy_sumo"] if c["slug"] in busy else None), c["slug"]
