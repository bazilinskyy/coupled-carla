"""Walker appearance per place (coupledcarla/walkerlooks.py, data/walker_looks.csv, data/walker_demographics.yaml)."""
import json
import random
from collections import Counter

import pytest

from coupledcarla import walkerlooks as wl


# --- a blueprint library without CARLA -------------------------------------------------------------------------

class _Attr:
    def __init__(self, v):
        self.v = v

    def as_str(self):
        return self.v


class _BP:
    def __init__(self, bid, age="adult", gender="female", wheel=False):
        self.id, self.attrs = bid, {"age": age, "gender": gender, "can_use_wheelchair": "true" if wheel else "false"}

    def has_attribute(self, k):
        return k in self.attrs

    def get_attribute(self, k):
        return _Attr(self.attrs[k])


class _Lib:
    def __init__(self, bps):
        self.bps = {b.id: b for b in bps}

    def filter(self, pattern):
        assert pattern == "walker.pedestrian.*"
        return list(self.bps.values())

    def find(self, bid):
        return self.bps[bid]


def _lib(version):
    rows = [r for r in wl.catalogue() if r["carla"] == version]
    return _Lib([_BP(r["blueprint"], r["carla_age"], r["carla_gender"] or r["presentation"],
                     r["wheelchair"] == "true") for r in rows])


@pytest.fixture(autouse=True)
def _reset():
    yield
    wl._street, wl._cfg, wl._hold = None, dict(wl.DEFAULTS), None
    wl._bound.clear()


# --- the data ----------------------------------------------------------------------------------------------------

def test_catalogue_rows_are_valid():
    rows = wl.catalogue()
    by_ver = Counter(r["carla"] for r in rows)
    assert by_ver["1.0"] == 37 and by_ver["0.9.16"] == 49        # every stock walker of both versions
    for ver in by_ver:
        ids = [r["blueprint"] for r in rows if r["carla"] == ver]
        assert len(ids) == len(set(ids))
    for r in rows:
        assert r["group"] in wl.GROUPS, r
        assert all(g in wl.GROUPS and g != r["group"] for g in r["also_reads_as"]), r
        assert r["skin_tone"] in (1, 2, 3, 4, 5), r
        assert r["age_group"] in ("child", "adult", "older_adult"), r
        assert r["clothing"] in ("casual", "business", "workwear", "uniform", "tourist"), r
        assert r["presentation"] in ("female", "male"), r
        assert (r["age_group"] == "child") == (r["carla_age"] == "child"), r
        assert r["crowd_weight"] > 0


def test_every_place_resolves_and_cites_sources():
    data = wl.demographics()
    assert {"tokyo_shibuya", "eindhoven", "amsterdam", "salamanca", "zurich", "helsinki", "new_york_manhattan",
            "lyon", "kigali", "chernihiv"} <= set(data["places"])
    for key, p in data["places"].items():
        s = wl.street(key)
        assert abs(sum(s["mix"].values()) - 1.0) < 1e-9, key
        assert 0.0 <= s["visitor_share"] <= wl.MAX_VISITOR_SHARE, key
        assert p["residents"].get("sources"), key           # every place names where its residents come from
        for src in p["residents"]["sources"] + (p.get("visitors") or {}).get("sources", []):
            assert src["name"] and src["url"].startswith("http") and int(src["year"]) >= 2001, (key, src)
    for name in list(data["countries"]) + list(data["regions"]) + list(data["mixes"]):
        assert abs(sum(wl.resolve(name).values()) - 1.0) < 1e-9, name


def test_place_mixes_are_plausible():
    tokyo, ehv, nyc = (wl.street(k)["mix"] for k in ("tokyo_shibuya", "eindhoven", "new_york_manhattan"))
    assert tokyo["east_asian"] > 0.9                         # mostly East Asian, with a share of others
    assert 0.03 < 1 - tokyo["east_asian"] < 0.1
    assert 0.6 < ehv["white"] < 0.8 and ehv["mena"] > 0.05
    assert 0.15 < nyc["latin_american"] < 0.3 and 0.4 < nyc["white"] < 0.6
    assert wl.street("chernihiv")["mix"]["white"] > 0.95
    assert wl.street("kigali")["mix"]["black"] > 0.95


def test_visitor_share_formula():
    v = wl.visitor_share({"foreign_nights_per_year": 365 * 100, "population": 900, "hotspot_factor": 2})
    assert v == pytest.approx(100 / 1000 * 2)
    assert wl.visitor_share({"foreign_visitors_per_year": 365, "nights": 4, "population": 1}) == wl.MAX_VISITOR_SHARE
    assert wl.visitor_share({"visitor_share": 0.3}) == 0.3
    assert wl.visitor_share(None) == 0.0


def test_unknown_group_or_origin_fails_loudly():
    with pytest.raises(ValueError):
        wl.normalise({"martian": 1.0})
    with pytest.raises(KeyError):
        wl.resolve("Atlantis")


# --- where a map is ----------------------------------------------------------------------------------------------

def test_place_at():
    assert wl.place_at(35.6595, 139.7005, "JPN")[0] == "tokyo_shibuya"
    assert wl.place_at(51.4486, 5.4907, "NLD")[0] == "eindhoven"          # TU/e campus
    assert wl.place_at(52.37, 4.89, "NLD")[0] == "amsterdam"
    assert wl.place_at(48.14, 11.58, "DEU")[0] == "country:DEU"           # Munich: Germany's mix
    assert wl.place_at(-1.29, 36.82, "KEN")[0] == "region:sub_saharan_africa"
    assert wl.place_at(0.0, -160.0, None)[0] == "generic"


def test_street_for_config_and_towns():
    assert wl.street_for({"map": {"carla_town": "Town10HD_Opt"}})["key"] == "generic"
    assert wl.street_for({"traffic": {"walkers": {"looks": {"place": "lyon"}}}})["key"] == "lyon"
    assert wl.street_for({"traffic": {"walkers": {"looks": {"place": "fra"}}}})["key"] == "country:FRA"
    got = wl.street_for({"traffic": {"walkers": {"looks": {"mix": {"white": 1, "black": 1}}}}})
    assert got["mix"]["white"] == 0.5 and got["mix"]["east_asian"] == 0.0
    tc = {"map": {"bbox": [35.655, 139.695, 35.664, 139.706]}, "city": {"country": "Japan"}}
    assert wl.street_for(tc)["key"] == "tokyo_shibuya"
    assert wl.settings({"traffic": {"walkers": {"looks": False}}})["enabled"] is False


# --- the walkers a server offers ---------------------------------------------------------------------------------

def test_catalogue_version_from_the_library():
    for ver in ("1.0", "0.9.16"):
        entries, got, untagged = wl.entries_for(wl.library_walkers(_lib(ver)))
        assert got == ver and not untagged
    lib = _lib("1.0")
    lib.bps["walker.pedestrian.0090"] = _BP("walker.pedestrian.0090")      # an imported walker nobody tagged
    entries, got, untagged = wl.entries_for(wl.library_walkers(lib))
    assert got == "1.0" and untagged == ["walker.pedestrian.0090"]
    assert [e for e in entries if e["id"] == "walker.pedestrian.0090"][0]["group"] == "mixed_unclear"


def _synthetic():
    """Two adults (female, male), one child and one wheelchair walker per group except a child for east_asian."""
    out = []
    for g in wl.GROUPS:
        out.append({"id": f"{g}_f", "group": g, "also": (), "weight": 1.0, "child": False, "wheelchair": g == "black",
                    "presentation": "female", "clothing": "casual", "special": ""})
        out.append({"id": f"{g}_m", "group": g, "also": (), "weight": 1.0, "child": False, "wheelchair": False,
                    "presentation": "male", "clothing": "casual", "special": ""})
        if g != "east_asian":
            out.append({"id": f"{g}_c", "group": g, "also": (), "weight": 1.0, "child": True, "wheelchair": False,
                        "presentation": "female", "clothing": "casual", "special": ""})
    return out


def _plans(n_units, size=1, child=False):
    walkers = []
    for _ in range(n_units):
        lead = len(walkers)
        walkers.append({"legs": []})
        for j in range(size - 1):
            m = {"legs": [], "follow": (lead, 0.75, 0.0)}
            if child and j == 0:
                m["child"], m["bp"] = True, "carla_child"
            walkers.append(m)
    return walkers


@pytest.mark.parametrize("place", ["tokyo_shibuya", "eindhoven", "new_york_manhattan", "salamanca"])
def test_sampling_meets_the_target(place):
    st = wl.street(place)
    lk = wl.Looks(_synthetic(), st, {"outfit_share_max": None}, seed=3)    # one outfit per group and presentation
    lk.dress(_plans(6000))
    real, n = lk.realised()
    assert n == 6000
    for g in wl.GROUPS:
        assert abs(real[g] - st["mix"][g]) < 0.02, (g, real[g], st["mix"][g])


def test_groups_share_a_plausible_mix():
    st = wl.street("new_york_manhattan")
    lk = wl.Looks(_synthetic(), st, {"family_same_group": 0.9}, seed=5)
    walkers = lk.dress(_plans(2000, size=3))
    same = [w["look"] == walkers[w["follow"][0]]["look"] for w in walkers if "follow" in w]
    assert 0.9 <= sum(same) / len(same) <= 0.96       # 90 % same group, plus re-draws that land on it anyway
    vis = [w["visitor"] == walkers[w["follow"][0]]["visitor"] for w in walkers if "follow" in w]
    assert all(vis)                                    # a tourist group is a tourist group
    assert 0.25 < sum(w["visitor"] for w in walkers) / len(walkers) < 0.35


def test_children_without_a_child_walker_of_their_group_walk_as_adults():
    lk = wl.Looks(_synthetic(), wl.street("country:CHN"), {"family_same_group": 1.0, "outfit_share_max": None}, seed=1)
    walkers = lk.dress(_plans(300, size=2, child=True))
    kids = [w for w in walkers if "follow" in w]
    east = [w for w in kids if w["look"] == "east_asian"]
    assert east and all(not w["child"] and w["bp"].startswith("east_asian_") and not w["bp"].endswith("_c")
                        for w in east)
    assert lk.gaps["child"] == len(east)
    others = [w for w in kids if w["look"] != "east_asian"]
    assert all(w["child"] and w["bp"].endswith("_c") for w in others)


def test_wheelchair_users_need_a_wheelchair_walker_of_their_group():
    lk = wl.Looks(_synthetic(), wl.street("kigali"), seed=2)
    walkers = [{"legs": [], "wheelchair": True, "bp": "carla_wheel", "speed_factor": 0.8} for _ in range(200)]
    lk.dress(walkers)
    for w in walkers:
        if w["look"] == "black":
            assert w["wheelchair"] and w["bp"] == "black_f"
        else:
            assert not w["wheelchair"] and "speed_factor" not in w


def test_explicit_blueprints_are_kept_and_sampling_is_repeatable():
    st = wl.street("zurich")
    a = wl.Looks(_synthetic(), st, seed=9).dress(_plans(50) + [{"legs": [], "bp": "walker.pedestrian.0030"}])
    b = wl.Looks(_synthetic(), st, seed=9).dress(_plans(50) + [{"legs": [], "bp": "walker.pedestrian.0030"}])
    assert [w["bp"] for w in a] == [w["bp"] for w in b]
    assert a[-1]["bp"] == "walker.pedestrian.0030" and "look" not in a[-1]


def test_also_reads_as_fills_a_group_without_walkers():
    entries, _, _ = wl.entries_for(wl.library_walkers(_lib("1.0")))
    lk = wl.Looks(entries, wl.street("country:TUR"), seed=4)      # mena: no 1.0 walker is tagged mena first
    lk.dress(_plans(500))
    picked = Counter(lk.group_of(b) for b in lk.picked)
    assert not lk.gaps["group"]                                     # passers-for, not mixed_unclear stand-ins
    assert picked["south_asian"] + picked["latin_american"] + picked["white"] > 400


def test_stock_1_0_catalogue_tokyo_coverage():
    """CARLA 1.0's stock walkers: Tokyo's crowd is 2 East Asian faces in 5 blueprints, 3 outfits (0036-0038 are one
    checked shirt with braces), and no East Asian child (README: coverage gaps). Without the outfit cap the crowd is
    90 % East Asian and 45 % that one man; with it no outfit is over 25 % and the walkers that pass for East Asian
    (0034/0035, CARLA's AsiaM01) keep the crowd mostly East Asian."""
    entries, _, _ = wl.entries_for(wl.library_walkers(_lib("1.0")))
    east = {e["id"] for e in entries if e["group"] == "east_asian"}
    assert len(east) == 5 and not [e for e in entries if e["group"] == "east_asian" and e["child"]]
    assert len({wl.outfit(e) for e in entries if e["group"] == "east_asian"}) == 3
    lk = wl.Looks(entries, wl.street("tokyo_shibuya"), {"outfit_share_max": None}, seed=1)
    lk.dress(_plans(1000))
    real, _ = lk.realised()
    assert real["east_asian"] > 0.85
    fits = Counter(lk.outfit_of(b) for b in lk.picked)
    assert fits["checked_shirt_braces"] / 1000 > 0.35
    lk = wl.Looks(entries, wl.street("tokyo_shibuya"), seed=1)
    lk.dress(_plans(1000))
    fits = Counter(lk.outfit_of(b) for b in lk.picked)
    assert max(fits.values()) / 1000 <= wl.OUTFIT_SHARE_CEILING + 0.01
    looks_east = sum(1 for b in lk.picked if "east_asian" in (lk.by_id[b]["group"],) + lk.by_id[b]["also"])
    assert looks_east / 1000 > 0.75


# --- the trial's looks -------------------------------------------------------------------------------------------

def test_choose_blueprint_uniform_without_setup_and_local_with_it():
    lib = _lib("1.0")
    rng = random.Random(1)
    ids = Counter(wl.choose_blueprint(lib, rng).id for _ in range(400))
    assert len(ids) > 25                                             # uniform over the library, as before
    wl.setup({"map": {"bbox": [35.655, 139.695, 35.664, 139.706]}, "city": {"country": "Japan"}}, None,
             log=lambda m: None)
    lk = wl.for_library(lib)
    got = [lk.by_id[wl.choose_blueprint(lib, rng).id] for _ in range(400)]
    assert sum(1 for e in got if e["group"] == "east_asian" or "east_asian" in e["also"]) > 300
    k1, k2 = wl.choose_blueprint(lib, None, key="ped_1").id, wl.choose_blueprint(lib, None, key="ped_1").id
    assert k1 == k2


def test_setup_off_and_report():
    msgs = []
    assert wl.setup({"traffic": {"walkers": {"looks": False}}}, None, log=msgs.append) is None
    assert wl.for_library(_lib("1.0")) is None and "off" in msgs[-1]
    wl.setup({"map": {"carla_town": "Town10HD_Opt"}}, None, log=msgs.append)
    lib = _lib("1.0")
    lk = wl.for_library(lib)

    class A:
        def __init__(self, t):
            self.type_id = t
    lk.pick()
    real, n = wl.report([A("walker.pedestrian.0036"), A("walker.pedestrian.0039")], log=msgs.append)
    assert n == 2 and real["east_asian"] == 0.5 and "target" in msgs[-1]


def test_every_walker_spawner_goes_through_walkerlooks():
    """A uniform rng.choice over the walker blueprints anywhere but walkerlooks.py would bypass the place's look."""
    import re
    from pathlib import Path
    pkg = Path(wl.__file__).resolve().parent
    bad = []
    for f in sorted(pkg.rglob("*.py")):
        if f.name == "walkerlooks.py":
            continue
        for i, line in enumerate(f.read_text(encoding="utf-8").splitlines(), 1):
            if re.search(r"\.choice\((self\.)?(bps|walker_bps|walkers_bps)\)", line):
                bad.append(f"{f.name}:{i}: {line.strip()}")
    assert not bad, bad


def test_check_tool_counts_a_trial(tmp_path, capsys):
    """tools/walker_looks_check.py on a trial folder: the right CARLA version's tags (0032 is an East Asian woman on
    1.0 but a police officer on 0.9.16)."""
    import importlib.util
    from pathlib import Path
    spec = importlib.util.spec_from_file_location(
        "walker_looks_check", Path(wl.__file__).resolve().parents[1] / "tools" / "walker_looks_check.py")
    tool = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(tool)
    assert tool.version_of(["walker.pedestrian.0032", "walker.pedestrian.0051"]) == "1.0"
    assert tool.version_of(["walker.pedestrian.0032", "walker.pedestrian.0003"]) == "0.9.16"
    assert tool.version_of(["walker.pedestrian.0032"], default="1.0") == "1.0"
    (tmp_path / "config.yaml").write_text("map: {carla_town: Town10HD_Opt}\n")
    rows = ["timestamp;frame;actor_id;kind;role;type_id"]
    rows += [f"0.0;1;{i};walker;crowd;walker.pedestrian.{b}" for i, b in enumerate(["0032", "0033", "0036", "0039"])]
    rows += ["0.0;1;99;participant;driver;vehicle.lincoln.mkz_2020"]
    (tmp_path / "frames.csv").write_text("\n".join(rows) + "\n")
    st, real, n = tool.trial(tmp_path)
    assert n == 4 and real["east_asian"] == 0.75 and real["white"] == 0.25


def test_imported_walkers_join_the_stock_catalogue():
    """walker.pedestrian.0100-0111 (carla = cc rows) are used on a server that has them, besides 1.0's stock."""
    rows = [r for r in wl.catalogue() if r["carla"] == "cc"]
    assert len(rows) == 12 and {r["blueprint"][-4:] for r in rows} == {f"{i:04d}" for i in range(100, 112)}
    lib = _lib("1.0")
    for r in rows:
        lib.bps[r["blueprint"]] = _BP(r["blueprint"], r["carla_age"], r["carla_gender"])
    wl._hold = wl.held_ids({"traffic": {"walkers": {"hold": "none"}}})      # a server with their fixed content
    entries, version, untagged = wl.entries_for(wl.library_walkers(lib))
    assert version == "1.0" and not untagged
    groups = Counter(e["group"] for e in entries if not e["child"])
    assert groups["east_asian"] == 9 and groups["mena"] == 4 and groups["south_asian"] == 5
    assert [e for e in entries if e["group"] == "mena" and e["child"]]          # a girl for MENA families
    lk = wl.Looks(entries, wl.street("tokyo_shibuya"), seed=2)
    lk.dress(_plans(3000))
    used = Counter(lk.picked)
    assert max(used.values()) / 3000 < 0.2                                     # no walker in a fifth of the crowd
    on_stock_only, _, _ = wl.entries_for(wl.library_walkers(_lib("1.0")))
    assert not [e for e in on_stock_only if e["id"].endswith(("0100", "0105"))]  # absent where the server lacks them


def test_held_walkers_are_never_spawned_unless_the_trial_lets_them(tmp_path, monkeypatch):
    """data/walker_holds.json holds 0048 since 2026-12-23 (a logo on its hoodie), and 0017, 0020, 0031, 0102 and 0110
    (emblems and prints), 0026 and 0034 (a jacket that changes colour with distance) and 0018 (hair drawn as a halo);
    the other imported 0100-0111 are out of it since 2026-12-13 (they looked right close up on win5090's editor
    content, tools/walker_lineup.py). A held walker is left out of the looks' catalogue and of every uniform pick;
    traffic.walkers.hold none or a list overrides the file."""
    rows = [r for r in wl.catalogue() if r["carla"] == "cc"]
    lib = _lib("1.0")
    for r in rows:
        lib.bps[r["blueprint"]] = _BP(r["blueprint"], r["carla_age"], r["carla_gender"])
    assert set(wl.holds_from_file()) == {f"walker.pedestrian.{k}" for k in (
        "0017", "0018", "0020", "0026", "0031", "0034", "0048", "0102", "0110")}
    wl._hold = wl.held_ids({})                                                   # auto: the file's
    assert len({w["id"] for w in wl.library_walkers(lib)}) == 30 + 10
    f = tmp_path / "walker_holds.json"                                           # the mechanism, with a held batch
    f.write_text(json.dumps({"held": {f"walker.pedestrian.{k:04d}": "test" for k in range(100, 112)}}))
    monkeypatch.setattr(wl, "HOLDS", f)
    assert len(wl.holds_from_file()) == 12
    wl._hold = wl.held_ids({})
    ids = {w["id"] for w in wl.library_walkers(lib)}
    assert not [i for i in ids if i[-4:] in {f"{k:04d}" for k in range(100, 112)}] and len(ids) == 37
    rng = random.Random(1)
    picks = {wl.choose_blueprint(lib, rng).id for _ in range(400)}                # looks off: uniform, held out
    assert not [p for p in picks if p.endswith(("0100", "0104", "0111"))]
    assert wl.held_ids({"traffic": {"walkers": {"hold": "none"}}}) == set()
    assert wl.held_ids({"traffic": {"walkers": {"hold": ["0105"]}}}) == {"0105"}
    wl._hold = {"0105"}
    assert wl.is_held("walker.pedestrian.0105") and not wl.is_held("walker.pedestrian.0100")
    assert len(wl.allowed(list(lib.bps.values()))) == 37 + 11
    wl._hold = None
    assert wl.is_imported("walker.pedestrian.0101") and wl.is_imported("0110") and not wl.is_imported("0015")


def test_choose_avoids_the_neighbours_blueprints():
    """No identical clones side by side: choose(avoid=...) takes another walker (and another mesh) of the group when
    the group has one."""
    entries, _, _ = wl.entries_for(wl.library_walkers(_lib("1.0")))
    lk = wl.Looks(entries, wl.street("tokyo_shibuya"), seed=3)
    rng = random.Random(4)
    for _ in range(50):
        a = lk.choose("east_asian", rng=rng)
        b = lk.choose("east_asian", rng=rng, avoid={a, lk.mesh_of(a)})
        assert b != a and lk.outfit_of(b) != lk.outfit_of(a)
        # another face too where the presentation has one (CARLA 1.0 has one East Asian woman: the presentation
        # is kept, in her other outfit, rather than a man drawn for her; 2026-12-13)
        if lk.by_id[a]["presentation"] == "male":
            assert lk.mesh_of(b) != lk.mesh_of(a) or lk.by_id[b]["presentation"] == "female"


def test_avoiding_neighbours_does_not_hand_the_crowd_to_also_walkers():
    """With the neighbours' walkers avoided, walkers tagged with the group stay the picks (0101's hi-vis vest took
    over the Shibuya scramble crowd in the first film of the avoid rule, 2026-11-29)."""
    rows = [r for r in wl.catalogue() if r["carla"] == "cc"]
    lib = _lib("1.0")
    for r in rows:
        lib.bps[r["blueprint"]] = _BP(r["blueprint"], r["carla_age"], r["carla_gender"])
    wl._hold = set()
    entries, _, _ = wl.entries_for(wl.library_walkers(lib))
    lk = wl.Looks(entries, wl.street("tokyo_shibuya"), seed=5)
    rng, recent, picks = random.Random(6), [], []
    for _ in range(600):
        b = lk.choose("east_asian", rng=rng, avoid=set(recent[-3:]) | {lk.mesh_of(x) for x in recent[-3:]})
        recent.append(b)
        picks.append(b)
    groups = Counter(lk.group_of(b) for b in picks)
    # the group's own walkers (and with the outfit cap others of their presentation), never the hi-vis vest
    assert groups["east_asian"] > 0.6 * 600 and picks.count("walker.pedestrian.0101") < 0.05 * 600


# --- one view dressed as a whole (round 76, crowd76) -------------------------------------------------------------

def _stock_1_0(hold=True):
    rows = [r for r in wl.catalogue() if r["carla"] in ("1.0", "cc")]
    walkers = [{"id": r["blueprint"], "age": r["carla_age"], "gender": r["carla_gender"],
                "wheelchair": r["wheelchair"] == "true"} for r in rows]
    entries = wl.entries_for(walkers)[0]
    return [e for e in entries if not (hold and wl.is_held(e["id"], set(wl.holds_from_file())))]


def test_1_0_catalogue_has_colour_and_warmth():
    rows = [r for r in wl.catalogue() if r["carla"] == "1.0"]
    assert rows and all(r.get("colour") and r.get("warmth") in ("light", "mid", "warm") for r in rows)
    # round 73's "same red jacket": the bright red of 0043 and 0048 (the omafiets rider's), the maroon of 0045, 0047
    red = {r["blueprint"][-4:] for r in rows if r["colour"] == "red"}
    assert red == {"0043", "0048"}
    assert {"0045", "0047"} <= {r["blueprint"][-4:] for r in rows if r["colour"] == "maroon"}


def test_season_by_month_and_hemisphere():
    assert wl.season("2024-12-11 10:00", 51.4) == "winter"
    assert wl.season("2024-07-01 10:00", 51.4) == "summer"
    assert wl.season("2024-07-01 10:00", -34.6) == "winter"
    assert wl.season("2024-04-01 10:00", 51.4) == "spring" and wl.season("2024-10-01", 51.4) == "autumn"
    assert wl.season("2024-01-15 10:00", -1.95) == "summer"         # Kigali: no winter clothes
    assert wl.season("", 51.4) is None and wl.season("n/a", 51.4) is None


def _old_view(lk, n, rng):
    """Round 73: each walker drawn on its own (no outfit cap either)."""
    old = wl.Looks(lk.entries, lk.street, {"outfit_share_max": None, "colour_share_max": None})
    return [old.pick(rng=rng) for _ in range(n)]


def _repeats(ids):
    c = Counter(b for b in ids if b)
    return sum(k - 1 for k in c.values() if k > 1)


def test_no_outfit_twice_in_a_view_while_the_pool_has_another():
    ents = _stock_1_0()
    st = wl.street("eindhoven")
    old = new = 0
    for k in range(300):
        lk = wl.Looks(ents, st, seed=k)
        old += _repeats(_old_view(lk, 8, random.Random(k)))
        ids = [b for u in lk.dress_view([[None]] * 8, random.Random(k)) for b in u]
        assert len(ids) == 8 and all(ids)
        new += _repeats(ids)
    assert old / 300 > 1.0            # round 73: each walker on its own, 9 white outfits for 70 % of the walkers
    assert new / 300 < 0.15           # a repeat only where a small group's pool runs out


def test_a_view_bigger_than_the_pool_repeats_far_from_the_copies():
    ents = [e for e in _stock_1_0() if e["group"] == "white" and not e["child"]]
    st = {"mix": {g: 1.0 if g == "white" else 0.0 for g in wl.GROUPS}, "residents": None, "visitors": None,
          "visitor_share": 0.0}
    st["residents"] = st["mix"]
    lk = wl.Looks(ents, st, seed=1)
    fit = {e["id"]: wl.outfit(e) for e in ents}
    k = len(set(fit.values()))              # 0039/0040 are one knitted dress
    view = wl.InView()
    xy = [(i * 40.0, 0.0) for i in range(k)] + [(0.5, 0.0)]
    ids = [b for u in lk.dress_view([[p] for p in xy], random.Random(3), view=view) for b in u]
    outfits = [fit[b] for b in ids]
    assert _repeats(outfits[:k]) == 0 and _repeats(outfits) == 1
    # the last walker stands next to the first one: its outfit is not the first one's
    assert outfits[-1] != outfits[0]


def test_a_close_clone_gives_way_to_another_groups_walker_within_the_cap():
    ents = _stock_1_0()
    st = wl.street("eindhoven")
    close = 0
    groups = Counter()
    for k in range(200):
        lk = wl.Looks(ents, st, seed=k)
        view = wl.InView()
        ids = [b for u in lk.dress_view([[(i * 1.0, 0.0)] for i in range(14)], random.Random(k), view=view) for b in u]
        c = Counter(ids)
        close += sum(n - 1 for n in c.values() if n > 1)
        # close clones within STAND_IN_MAX, and outfits past their cap (8 white outfits for ~10 white walkers)
        assert view.stand_ins <= 0.5 * 14
        groups.update(lk.group_of(b) for b in ids)
    white = groups["white"] / sum(groups.values())
    assert 0.45 < white < 0.75                # the place's mix still shows (target 70 %; 0048 held)


def test_bike_riders_count_as_people_of_the_view():
    ents = _stock_1_0(hold=False)
    st = wl.street("eindhoven")
    rider = next(e for e in ents if e["id"] == "walker.pedestrian.0048")
    for k in range(100):
        lk = wl.Looks(ents, st, seed=k)
        view = wl.InView()
        view.add(rider)
        ids = [b for u in lk.dress_view([[None]] * 5, random.Random(k), view=view) for b in u]
        assert "walker.pedestrian.0048" not in ids


def test_colours_bodies_and_presentations_spread_in_a_view():
    ents = _stock_1_0(hold=False)           # with the held red hoodie: two bright red outfits
    st = wl.street("eindhoven")
    two_red_old = two_red_new = women = n = 0
    colour = {e["id"]: e["colour"] for e in ents}
    pres = {e["id"]: e["presentation"] for e in ents}
    for k in range(300):
        lk = wl.Looks(ents, st, seed=k)
        o = _old_view(lk, 6, random.Random(k))
        w = [b for u in wl.Looks(ents, st, seed=k).dress_view([[None]] * 6, random.Random(k)) for b in u]
        two_red_old += sum(colour[b] == "red" for b in o) >= 2
        two_red_new += sum(colour[b] == "red" for b in w) >= 2
        women += sum(pres[b] == "female" for b in w)
        n += 6
    assert two_red_new < 0.7 * two_red_old          # two bright red jackets in one view of six
    assert 0.4 < women / n < 0.6


def test_warmth_follows_the_season():
    ents = _stock_1_0()
    st = wl.street("eindhoven")
    warmth = {e["id"]: e["warmth"] for e in ents}

    def light_share(season_name):
        got = []
        for k in range(300):
            lk = wl.Looks(ents, st, seed=k)
            got += [b for u in lk.dress_view([[None]] * 4, random.Random(k), season_name) for b in u]
        return sum(warmth[b] == "light" for b in got) / len(got)
    assert light_share("winter") < 0.6 * light_share("summer")


def test_view_weights_keep_to_unshown_outfits():
    ents = [e for e in _stock_1_0() if e["group"] == "white" and not e["child"]]
    view = wl.InView()
    view.add(ents[0])
    ws = wl.view_weights([(e, 1.0) for e in ents], view)
    twins = [e for e in ents if wl.outfit(e) == wl.outfit(ents[0])]      # 0039 and 0040: one knitted dress
    assert len(twins) == 2
    assert not {e["id"] for e in twins} & {e["id"] for e, _ in ws} and len(ws) == len(ents) - len(twins)
    same_body = [w for e, w in ws if e["mesh"] == ents[0]["mesh"]]
    other = [w for e, w in ws if e["mesh"] != ents[0]["mesh"] and e["colour"] != ents[0]["colour"]
             and e["presentation"] != ents[0]["presentation"]]
    assert same_body and other and max(same_body) < min(other)


def test_no_striking_colour_takes_over_the_crowd():
    """twin_tue_campus 2026-12-23: every outfit within its cap, yet 41 % of the walkers in red or maroon."""
    street = wl.street("eindhoven") if "eindhoven" in wl.demographics()["places"] else wl.street("country:NLD")
    rows = {r["blueprint"]: r for r in wl.catalogue() if r["carla"] in ("1.0", "cc")}

    def reds(cfg, seed=3):
        lk = wl.Looks(_stock_1_0(), street, cfg, seed=seed)
        ids = [lk.pick() for _ in range(400)]
        assert "walker.pedestrian.0048" not in ids                  # the logo jacket is held
        return sum(rows[i]["colour"] in ("red", "maroon") for i in ids) / len(ids), ids
    capped, ids = reds({"season": "summer"})
    assert capped <= 0.21 < reds({"colour_share_max": None})[0]
    warm = {s: sum(rows[i]["warmth"] == "warm" for seed in range(8) for i in reds({"season": s}, seed)[1])
            for s in ("summer", "winter")}                          # several crowds: one of 400 varies by a third
    assert warm["summer"] < 0.75 * warm["winter"]                   # few puffer jackets in June
    assert wl.trial_season({"simulation": {"time": "2026-06-17 16:30"}, "map": {"bbox": [52, 4, 52.1, 4.1]}}) == "summer"
    assert wl.trial_season({"simulation": {"time": "16:30"}}) is None and wl.trial_season({}) is None
