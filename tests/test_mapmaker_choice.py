"""Which map the map maker makes, a digital twin or a generated map (twinmaker.choice), and what happens when a twin
cannot be finished. No network, no toolchain, no carla: the twin builder and the map build are faked."""
import json
import sys
import time
from pathlib import Path

import pytest
import yaml

from coupledcarla import mapmaker as mm
from coupledcarla import mapmaker_web as web
from coupledcarla import twinmaker as tm

REPO = Path(__file__).resolve().parent.parent
PHOTO = {"ortho": ["ign_es", "osm_tiles"]}
NO_PHOTO = {"ortho": ["osm_tiles"]}
TWIN = "experiments/places/plaza_mayor_salamanca_twin.yaml"
GENERATED = "experiments/places/plaza_mayor_salamanca.yaml"


def place(**kw):
    p = {"name": "Plaza Mayor, Salamanca", "full": "Plaza Mayor, Salamanca, Spain", "lat": 40.965, "lon": -5.664,
         "country": "Spain", "country_code": "ES", "settlement": "Salamanca", "kind": "road", "population": 144000,
         "source": "OpenStreetMap Nominatim"}
    p.update(kw)
    return p


@pytest.fixture
def proj(tmp_path, monkeypatch):
    root = tmp_path / "proj"
    (root / "experiments" / "cities").mkdir(parents=True)
    (root / "experiments" / "cities.yaml").write_text((REPO / "experiments" / "cities.yaml").read_text())
    monkeypatch.setattr(mm, "ROOT", root)
    monkeypatch.setattr(mm, "PLACES", root / "experiments" / "places")
    monkeypatch.setattr(mm, "CACHE", tmp_path / "cache" / "geocode.json")
    monkeypatch.setattr(tm, "PLACES", root / "experiments" / "places")
    monkeypatch.setattr(tm, "TWINS", root / "twins")
    monkeypatch.setattr(tm, "_region_plans", {})
    monkeypatch.setenv("COUPLED_CARLA_TWIN_CONFIG", str(tmp_path / "twin.json"))     # absent: no toolchain
    monkeypatch.setattr(mm, "search", lambda q, limit=1: [place()])
    monkeypatch.setattr(mm, "settlement_population", lambda pl: 144000)
    monkeypatch.setattr(mm, "check_setup", lambda: [])

    def no_network(url, params, timeout=20):
        raise AssertionError(f"unexpected request to {url}")
    monkeypatch.setattr(mm, "_fetch_json", no_network)
    return root


@pytest.fixture
def built(monkeypatch):
    calls = []
    monkeypatch.setattr(mm, "build", lambda exp, emit=None, force=False, check=True: calls.append(Path(exp)) or {})
    return calls


def toolchain(tmp_path, bake=True, plan=PHOTO, monkeypatch=None):
    """A configured toolchain of empty files; the builder's region plan answers `plan`."""
    dt = tmp_path / "cdt"
    (dt / "TwinModel" / "twinmodel").mkdir(parents=True, exist_ok=True)
    (dt / "TwinModel" / "twinmodel" / "twin.py").write_text("")
    cfg = {"digitaltwins": str(dt), "python": sys.executable, "builds": str(tmp_path / "builds")}
    if bake:
        root = tmp_path / "carla"
        (root / "Unreal" / "CarlaUnreal").mkdir(parents=True, exist_ok=True)
        (root / "Unreal" / "CarlaUnreal" / "CarlaUnreal.uproject").write_text("{}")
        cfg.update(carla_root=str(root), engine=str(tmp_path / "ue"))
    (tmp_path / "twin.json").write_text(json.dumps(cfg))
    if monkeypatch:
        monkeypatch.setattr(tm, "region_plan", lambda cc, bbox, c: plan)
    return cfg


def twin_run(monkeypatch, fail=False):
    def run(cmd, cfg, log_path, on_line):
        if fail:
            on_line("[twin] start build: x\n")
            on_line("[twin] failed twin: The road network could not be built.\n")
            return 2
        name, out = cmd[cmd.index("--name") + 1], Path(cmd[cmd.index("--out") + 1])
        (out / f"{name}.xodr").write_text("<OpenDRIVE/>")
        return 0
    monkeypatch.setattr(tm, "_run", run)


def decide(cc="ES"):
    return tm.choice({"country_code": cc, "country": "Spain", "bbox": [40.96, -5.67, 40.97, -5.66]})


def test_choice_table(tmp_path, proj, monkeypatch):
    assert decide() == ("generated", "no digital-twin toolchain is set up on this computer")
    assert tm.choice({}, "generated") == ("generated", "you asked for it")
    toolchain(tmp_path, monkeypatch=monkeypatch)
    kind, why = decide()
    assert kind == "twin" and "Spain" in why
    assert tm.choice({}, "twin") == ("twin", "you asked for it")
    assert decide(cc=None) == ("generated", "the country of this place is not known")
    toolchain(tmp_path, plan=NO_PHOTO, monkeypatch=monkeypatch)
    assert decide() == ("generated", "there is no open aerial photo of this place in Spain yet")
    toolchain(tmp_path, plan=None, monkeypatch=monkeypatch)
    assert decide() == ("generated", "the twin builder could not say which data it has for Spain")
    (tmp_path / "twin.json").unlink()
    toolchain(tmp_path, bake=False, monkeypatch=monkeypatch)
    (tmp_path / "carla" / "Unreal" / "CarlaUnreal" / "CarlaUnreal.uproject").unlink(missing_ok=True)
    assert decide() == ("generated", "this computer has no Unreal editor build")
    assert tm.choice({}, "twin")[0] == "twin"            # asked for: the level is baked later
    (tmp_path / "cdt" / "TwinModel" / "twinmodel" / "twin.py").unlink()
    for want in ("auto", "twin"):
        kind, why = tm.choice({}, want)
        assert kind == "generated" and why.startswith("the digital-twin toolchain here is not complete (")


def test_region_plan_asks_the_builders_python(tmp_path, proj):
    cfg = toolchain(tmp_path)
    assert tm.region_plan("ES", [1, 2, 3, 4], cfg) is None           # a checkout without regions: cannot tell
    pkg = tmp_path / "cdt" / "TwinModel" / "twinmodel"
    (pkg / "__init__.py").write_text("")
    (pkg / "regions.py").write_text(
        "class P:\n    def __init__(self, a): self.a = a\n    def as_dict(self): return self.a\n"
        "def plan_for(cc, box):\n    return P({'ortho': [cc.lower()], 'box': box})\n")
    assert tm.region_plan("ES", [1, 2, 3, 4], cfg) == {"ortho": ["es"], "box": [1, 2, 3, 4]}


def test_without_a_toolchain_only_one_line_is_new(tmp_path, proj, built, monkeypatch, capsys):
    def no_process(*a, **k):
        raise AssertionError("no process may start")
    monkeypatch.setattr(tm.subprocess, "run", no_process)
    monkeypatch.setattr(tm.subprocess, "Popen", no_process)
    monkeypatch.setattr(mm.time, "time", lambda: 1000.0)
    assert mm.main(["Plaza Mayor, Salamanca", "--size", "small"]) == 0
    lines = capsys.readouterr().out.splitlines()
    new = [x for x in lines if x.startswith("Making a")]
    assert new == ["Making a generated map: no digital-twin toolchain is set up on this computer (--twin insists on "
                   "a digital twin; docs/make_a_map.md says what it needs)."]
    p = mm.plan(size="small", found=place())
    assert p["kind"] == "generated" and p["experiment"] == GENERATED and p["minutes"] == mm.estimate_minutes(1.0)
    cmd = mm.shown_command(mm.drive_command(proj / GENERATED))
    assert [x for x in lines if x not in new] == [
        "Finding the place…", f"    {place()['full']}",
        f"    right-hand traffic (Spain); {mm.TOWN_WORDS[p['town']]} ({p['town_why']}): "
        f"{p['traffic']['cars_per_hour']} cars an hour; a 1 km square",
        f"    experiment file: {GENERATED}", f"Building takes about {p['minutes']} minutes the first time.",
        "", "Ready in 0.0 minutes.", f"Drive it: {cmd}"]
    exp = yaml.safe_load((proj / GENERATED).read_text(encoding="utf-8"))
    assert exp["map"] == {"bbox": p["bbox"], "lefthand": False}      # as before this choice existed
    assert built == [proj / GENERATED]


def test_cli_makes_a_twin_where_it_can(tmp_path, proj, built, monkeypatch, capsys):
    toolchain(tmp_path, monkeypatch=monkeypatch)
    twin_run(monkeypatch)
    assert mm.main(["Plaza Mayor, Salamanca"]) == 0
    assert "Making a digital twin: this computer can bake it" in capsys.readouterr().out
    assert built == [proj / TWIN] and not (proj / GENERATED).exists()
    assert yaml.safe_load((proj / TWIN).read_text(encoding="utf-8"))["map"]["carla_level"] == "PlazaMayorSalamanca"


@pytest.mark.parametrize("args", [["--no-twin"], ["--no-build"]])
def test_cli_generated_although_a_twin_is_possible(tmp_path, proj, built, monkeypatch, capsys, args):
    toolchain(tmp_path, monkeypatch=monkeypatch)
    twin_run(monkeypatch, fail=True)
    assert mm.main(["Plaza Mayor, Salamanca", *args]) == 0
    assert "Making a generated map" in capsys.readouterr().out
    assert (proj / GENERATED).exists() and not (proj / TWIN).exists()


def test_cli_impossible_twin_and_contradicting_flags(tmp_path, proj, built, capsys):
    assert mm.main(["Plaza Mayor, Salamanca", "--twin"]) == 2
    assert "Cannot make a digital twin here: No digital-twin toolchain is set up." in capsys.readouterr().out
    assert not built and not (proj / "experiments" / "places").exists()
    for other in ("--twin", "--realistic"):
        with pytest.raises(SystemExit):
            mm.main(["x", other, "--no-twin"])


def failing_net_build(monkeypatch):
    """The twin pipeline succeeds (its experiment is written), then the twin's SUMO net fails."""
    calls = []

    def build(exp, emit=None, force=False, check=True):
        calls.append(Path(exp))
        if Path(exp).stem.endswith("_twin"):
            raise mm.MapMakerError("No net.", "See build.log.")
        return {}
    monkeypatch.setattr(mm, "build", build)
    return calls


@pytest.mark.parametrize("stage", ["pipeline", "net"])
def test_failed_twin_in_auto_gives_the_generated_map(tmp_path, proj, built, monkeypatch, capsys, stage):
    toolchain(tmp_path, monkeypatch=monkeypatch)
    twin_run(monkeypatch, fail=stage == "pipeline")
    calls = built if stage == "pipeline" else failing_net_build(monkeypatch)
    assert mm.main(["Plaza Mayor, Salamanca"]) == 0
    out = capsys.readouterr().out
    line = next(x for x in out.splitlines() if x.startswith("The digital twin could not be made: "))
    assert ("road network" if stage == "pipeline" else "See build.log") in line
    assert line.endswith("Building the generated map instead.")
    if stage == "pipeline":
        assert "mapmaker_twin.log" in line
    assert calls[-1] == proj / GENERATED and (proj / GENERATED).exists()
    assert not (proj / TWIN).exists()            # nothing half-built stays listed


def test_failed_twin_keeps_an_older_one(tmp_path, proj, built, monkeypatch):
    toolchain(tmp_path, monkeypatch=monkeypatch)
    (proj / "experiments" / "places").mkdir()
    (proj / TWIN).write_text("name: older\n")
    time.sleep(0.01)
    twin_run(monkeypatch, fail=True)
    assert mm.main(["Plaza Mayor, Salamanca", "--force"]) == 0
    assert (proj / TWIN).read_text() == "name: older\n"


def test_failed_explicit_twin_stays_an_error(tmp_path, proj, built, monkeypatch, capsys):
    toolchain(tmp_path, monkeypatch=monkeypatch)
    twin_run(monkeypatch, fail=True)
    assert mm.main(["Plaza Mayor, Salamanca", "--twin"]) == 2
    assert "road network" in capsys.readouterr().out
    assert not built and not (proj / GENERATED).exists()
    with pytest.raises(mm.MapMakerError):
        mm.make_map("Plaza Mayor, Salamanca", twin=True)


def test_make_map_chooses_too(tmp_path, proj, built, monkeypatch):
    assert mm.make_map("Plaza Mayor, Salamanca", emit=lambda ev: None) == proj / GENERATED
    toolchain(tmp_path, monkeypatch=monkeypatch)
    twin_run(monkeypatch)
    assert mm.make_map("Plaza Mayor, Salamanca", emit=lambda ev: None) == proj / TWIN
    twin_run(monkeypatch, fail=True)
    events = []
    assert mm.make_map("Plaza Mayor, Salamanca", emit=events.append, force=True).name == Path(GENERATED).name
    assert any("could not be made" in e["text"] for e in events)


def finish(jobs):
    for _ in range(500):
        if jobs.view()["state"] != "running":
            return jobs.view()
        time.sleep(0.01)
    raise AssertionError("the job did not finish")


def test_web_choice(tmp_path, proj, built, monkeypatch):
    p = web.make_plan({"found": place()})
    assert p["kind"] == "generated" and "no digital-twin toolchain" in p["kind_reason"]
    toolchain(tmp_path, monkeypatch=monkeypatch)
    p = web.make_plan({"found": place()})
    assert p["kind"] == "twin" and p["experiment"] == TWIN and "Spain" in p["kind_reason"]
    p = web.make_plan({"found": place(), "generated": True})
    assert p["kind"] == "generated" and p["experiment"] == GENERATED and p["kind_reason"] == "you asked for it"


@pytest.mark.parametrize("fail", [False, True])
def test_web_build(tmp_path, proj, built, monkeypatch, fail):
    toolchain(tmp_path, monkeypatch=monkeypatch)
    twin_run(monkeypatch, fail=fail)
    monkeypatch.setattr(mm, "summary", lambda mdir, cfg=None: {})
    jobs = web.Jobs()
    jobs.start({"found": place()})
    job = finish(jobs)
    assert job["state"] == "done", job["error"]
    assert job["plan"]["kind"] == ("generated" if fail else "twin")
    assert job["plan"]["slug"] == "plaza_mayor_salamanca" + ("" if fail else "_twin")
    assert built[-1] == proj / (GENERATED if fail else TWIN)
    assert any("Building the generated map instead" in n for n in job["notes"]) == fail
    states = {s["step"]: s["state"] for s in job["steps"]}
    if fail:
        assert states["twin_build"] == "failed" and states["twin_bake"] == "skipped" and states["streets"] == "pending"


def test_web_explicit_twin_failure(tmp_path, proj, built, monkeypatch):
    toolchain(tmp_path, monkeypatch=monkeypatch)
    twin_run(monkeypatch, fail=True)
    jobs = web.Jobs()
    jobs.start({"found": place(), "twin": True})
    job = finish(jobs)
    assert job["state"] == "failed" and "road network" in job["error"] and not built
