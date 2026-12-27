"""No real brand in our own asset names (Pavlo 2026-12-20: "No real brands anywhere"): the renamed assets of
data/asset_renames.json are gone from the catalogues and docs, our /Game/CoupledCarla names carry no brand word, and
older scenery.json files get the new names (sceneryfeatures neutral_names). No network, no CARLA."""
import json
import re
from pathlib import Path

from coupledcarla import scenery, sceneryfeatures, streetlife

REPO = Path(__file__).resolve().parents[1]
DATA = REPO / "coupledcarla" / "data"
RENAMES = json.loads((DATA / "asset_renames.json").read_text())

# Brand words that must not name one of our assets (bike makers and rental schemes, shops and chains, fuel,
# parcel services, drinks, carmakers). CARLA's own blueprint ids and stock asset names are not ours (brands78:
# blueprint ids stay, display names are neutral) and are not checked here.
BRAND_WORDS = (
    "swapfiets", "gazelle", "batavus", "sparta", "cortina", "vanmoof", "babboe", "ovfiets", "ov_fiets", "mobike",
    "felyx", "donkey", "heijn", "jumbo", "hema", "mcdonald", "starbucks", "ikea", "lidl", "aldi", "kruidvat",
    "blokker", "esso", "texaco", "shell_", "postnl", "dhl", "fedex", "amazon", "adidas", "nike", "uniqlo", "lawson",
    "familymart", "heineken", "cocacola", "coca_cola", "pepsi", "redbull", "jcdecaux", "primark", "zara",
    "mediamarkt", "coolblue", "audi", "bmw", "mercedes", "toyota", "nissan", "tesla", "volkswagen", "ford",
    "honda", "yamaha", "kawasaki", "harley", "vespa", "fiat", "renault", "peugeot", "citroen",
)


def _our_names():
    props = json.loads((DATA / "street_props.json").read_text())["meshes"]
    cat = json.loads((DATA / "meshes_1.0.json").read_text())["meshes"]
    names = set(props) | {p for p in cat if p.startswith("/Game/CoupledCarla/")}
    names |= {s.get("role") or "" for s in props.values()}
    return names


def test_renamed_assets_gone_from_catalogues_and_docs():
    old = [o.rsplit("/", 1)[-1] for o in RENAMES["renamed"]]
    new = [n.rsplit("/", 1)[-1] for n in RENAMES["renamed"].values()]
    for f in ("coupledcarla/data/street_props.json", "coupledcarla/data/meshes_1.0.json",
              "unreal/StreetProps/SOURCES.md", "coupledcarla/streetlife.py", "tools/street_props.py", "README.md",
              "docs/street_furniture.md", "docs/traffic.md", "docs/pedestrian_looks.md", "docs/crossings.md",
              "docs/realism_pilot.md"):
        text = (REPO / f).read_text()
        assert not [o for o in old if o in text], f
    props = json.loads((DATA / "street_props.json").read_text())["meshes"]
    assert all(n in props for n in new)
    for o, n in RENAMES["renamed"].items():
        assert o.rsplit("/", 1)[0] == n.rsplit("/", 1)[0]       # renamed in place: same folder (semantic tag)


def test_no_brand_word_in_our_asset_names():
    bad = sorted(n for n in _our_names() for w in BRAND_WORDS if w in re.sub(r"[^a-z_]", "", n.lower()))
    assert not bad, bad


def test_bikes_get_new_names():
    cat = scenery.Catalog("1.0")
    names = {streetlife.bike_mesh(cat, i, j) for i in range(60) for j in range(50)}
    assert "SM_CC_NL_Bike_BlueTyre" in names and "SM_CC_NL_BikeMen_BlueTyre" in names
    assert not any("wapfiets" in (n or "") for n in names)


def test_old_scenery_gets_new_names():
    root = "/Game/CoupledCarla/Street/NL/Static/"
    old = [root + "SM_CC_NL_Bike_Swap" + "fiets.SM_CC_NL_Bike_Swap" + "fiets",
           root + "SM_CC_NL_BikeMen_Swap" + "fiets.SM_CC_NL_BikeMen_Swap" + "fiets", root + "SM_CC_NL_Bike_Black.SM_CC_NL_Bike_Black"]
    data = {"meshes": list(old), "items": [[0, 1.0, 2.0, 0.0, 1.0, 0.0, "furniture"]],
            "counts": {"bikes_swap" + "fiets": 7, "bikes_stands": 3},
            "features": {k: f["version"] for k, f in sceneryfeatures.FEATURES.items() if k != "neutral_names"}}
    assert sceneryfeatures._names_infer(data, set()) == 0
    n = sceneryfeatures.rename_assets(data)
    assert n == 3
    assert data["meshes"] == [root + "SM_CC_NL_Bike_BlueTyre.SM_CC_NL_Bike_BlueTyre",
                              root + "SM_CC_NL_BikeMen_BlueTyre.SM_CC_NL_BikeMen_BlueTyre", old[2]]
    assert data["counts"] == {"bikes_bluetyre": 7, "bikes_stands": 3}
    assert data["fallbacks"] == {data["meshes"][0]: old[0], data["meshes"][1]: old[1]}    # a package from before
    assert sceneryfeatures._names_infer(data, set()) == sceneryfeatures.FEATURES["neutral_names"]["version"]
    assert sceneryfeatures.rename_assets(data) == 0                                         # again: nothing


def test_neutral_names_runs_before_a_trial(tmp_path):
    """A stamped scenery.json without the feature gets it in place (update, as ensure does before a trial)."""
    root = "/Game/CoupledCarla/Street/NL/Static/"
    data = {"catalog": "1.0", "meshes": [root + "SM_CC_NL_Bike_Swap" + "fiets.SM_CC_NL_Bike_Swap" + "fiets"],
            "items": [], "counts": {}, "features": {k: f["version"] for k, f in sceneryfeatures.FEATURES.items()
                                                    if k != "neutral_names"}}
    (tmp_path / "scenery.json").write_text(json.dumps(data))
    cfg = {"map": {"name": "t", "scenery": {}}}
    missing = [m for m in sceneryfeatures.status(data, cfg["map"], tmp_path) if m[0] == "neutral_names"]
    assert missing == [("neutral_names", 0, 1)]
    done, said = sceneryfeatures.update(cfg, tmp_path, missing)
    assert done == ["neutral_names"] and "1 names renamed" in said[0]
    out = json.loads((tmp_path / "scenery.json").read_text())
    assert out["meshes"] == [root + "SM_CC_NL_Bike_BlueTyre.SM_CC_NL_Bike_BlueTyre"]
    assert out["features"]["neutral_names"] == 1
