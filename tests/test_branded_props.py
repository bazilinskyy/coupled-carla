"""CARLA's own props that show a real brand stay out of our scenery (data/branded_props.json, coupledcarla/brandprops.py;
brand80b 2026-12-22): the catalogue leaves them out, no table or fallback names one, vending machines are our neutral
ones, shared and parked bikes are CARLA's e-bike, and an older scenery.json gets ours or none. No network, no CARLA."""
import json
from pathlib import Path

from coupledcarla import brandprops, gbfs, meshes10, scenery, streetlife, streetlook

REPO = Path(__file__).resolve().parents[1]
DATA = REPO / "coupledcarla" / "data"
TABLE = json.loads((DATA / "branded_props.json").read_text())["blocked"]
COLA = TABLE["SM_CarlaCola"]["path"]
VEND = "/Game/CoupledCarla/Street/Any/Static/SM_CC_Any_VendingMachine.SM_CC_Any_VendingMachine"


def test_table_entries_say_why_and_replace_only_with_ours():
    assert {"SM_CarlaCola", "SM_RoadBike", "SM_AdvertisingPost", "SM_Billboard1"} <= set(TABLE)
    for name, e in TABLE.items():
        assert e["path"].rsplit(".", 1)[-1] == name and e["path"].startswith("/Game/Carla/")
        assert e["why"] and e["texture"].startswith("T_")
        assert e["instead"] is None or e["instead"].startswith("/Game/CoupledCarla/")
    assert TABLE["SM_CarlaCola"]["instead"] == VEND
    assert brandprops.blocked("SM_CarlaCola") and brandprops.blocked(COLA)
    assert brandprops.blocked("Static/00_LegacyAssets/SM_CarlaCola")       # CARLA 1.0's key under Static
    assert not brandprops.blocked("SM_Vespa") and not brandprops.blocked("SM_StreetAD01")


def test_catalogue_and_tables_offer_none():
    for version in ("0.9.16", "1.0"):
        cat = scenery.Catalog(version)
        assert not [n for n in cat.by_name if brandprops.blocked(n)], version
    for table in (meshes10.FURNITURE, scenery.FURNITURE):
        for kv, names in table.items():
            assert not [n for n in names if brandprops.blocked(n)], kv
    for mesh, choices in gbfs.MESHES.items():
        assert not [m for m, _ in choices or [] if brandprops.blocked(m)], mesh
    props = json.loads((DATA / "street_props.json").read_text())["meshes"]
    assert not [n for n, s in props.items() if brandprops.blocked(s.get("fallback"))]


def test_vending_machines_are_ours():
    cat = scenery.Catalog("1.0")
    look = streetlook.Chooser(cat, "NLD", (51.43, 5.47, 51.45, 5.49))
    assert look.furniture("amenity", "vending_machine", {"vending": "drinks"}) == "SM_CC_Any_VendingMachine"
    assert look.furniture("amenity", "vending_machine", {"vending": "parking_tickets"}) == "SM_CC_Any_ParkingMeter"
    assert streetlook.Chooser(cat, "ESP", (40.9, -5.7, 41.0, -5.6)).furniture(
        "amenity", "vending_machine", {}) == "SM_CC_Any_VendingMachine"     # any country
    del cat.by_name["SM_CC_Any_VendingMachine"]       # a server without ours: none rather than CARLA's
    assert look.furniture("amenity", "vending_machine", {}) is None
    assert meshes10.FURNITURE[("amenity", "vending_machine")] == []
    props = json.loads((DATA / "street_props.json").read_text())["meshes"]
    for n in ("SM_CC_Any_VendingMachine", "SM_CC_Any_ParkingMeter"):
        e = props[n]["ext"]
        assert props[n]["fallback"] is None and 0.7 < 2 * e[2] < 2.0 and props[n]["folder"] == "Static"


def test_bikes_are_carlas_ebike():
    cat = scenery.Catalog("1.0")
    gbfs.ensure_meshes(cat)
    assert gbfs.mesh_for(cat, "bicycle")[0] == "SM_Ebike" and "SM_RoadBike" not in cat
    assert "parked/SM_RoadBike" not in streetlife.carla_bikes(cat)


def test_older_scenery_gets_ours_or_none():
    road = TABLE["SM_RoadBike"]["path"]
    ad = "/Game/CoupledCarla/Street/Any/Static/SM_CC_Any_AdColumn_A.SM_CC_Any_AdColumn_A"
    meshes = ["/Game/Carla/Static/Static/SM_Bench01.SM_Bench01", COLA, road, ad]
    items = [[0, 1, 2, 0, 0, 1, "furniture"], [1, 3, 4, 0, 0, 1, "furniture"], [2, 5, 6, 0, 0, 1, "bike"], None,
             [3, 7, 8, 0, 0, 1, "furniture"]]
    fb = {ad: TABLE["SM_Billboard1"]["path"], "/x/SM_CC_NL_Bollard": "/Game/Carla/Static/SM_Bollard_Grey"}
    m2, it2, fb2, n = brandprops.scrub(meshes, items, fb)
    assert n == {"SM_CarlaCola": 1, "SM_RoadBike": 1}
    assert m2[it2[1][0]] == VEND and it2[1][1:3] == [3, 4]      # same place, our machine
    assert it2[2] is None and it2[3] is None and it2[0] == items[0] and it2[4] == items[4]
    assert fb2 == {"/x/SM_CC_NL_Bollard": "/Game/Carla/Static/SM_Bollard_Grey"}   # no fallback to a branded one
    assert meshes[1] == COLA and items[1][0] == 1                 # the input is not changed
    same = brandprops.scrub(meshes[:1], items[:1], {})
    assert same[0] == meshes[:1] and same[1] == items[:1] and same[3] == {}


def test_post_boxes_are_ours():
    cat = scenery.Catalog("1.0")
    for iso3, bbox in (("NLD", (51.43, 5.47, 51.45, 5.49)), ("ESP", (40.9, -5.7, 41.0, -5.6))):
        assert streetlook.Chooser(cat, iso3, bbox).furniture("amenity", "post_box", {}) == "SM_CC_Any_PostBox"
    assert brandprops.blocked("SM_MailBox") and "SM_MailBox" not in cat
    assert brandprops.instead(TABLE["SM_MailBox"]["path"]).endswith("SM_CC_Any_PostBox.SM_CC_Any_PostBox")
    assert meshes10.FURNITURE[("amenity", "post_box")] == []
    props = json.loads((DATA / "street_props.json").read_text())["meshes"]
    assert props["SM_CC_Any_PostBox"]["fallback"] is None
    assert not brandprops.blocked("SM_BusStop")       # kept: a known gap (branded_props.json "checked")


def test_road_bike_crank_name_is_covered():
    badges = json.loads((DATA / "vehicle_badges.json").read_text())["vehicles"]["vehicle.diamondback.century"]["badges"]
    crank = [b for b in badges if b["asset"].endswith("T_RoadBike_Wheels_d")]
    assert crank and all(b["fix"] == "blanked" and b["where"] == "texture" for b in crank)
    for b in crank:
        for x0, y0, x1, y1 in b["regions"]:
            assert 0.8 < x0 < x1 < 1 and 0.8 < y0 < y1 < 1        # the crank set's corner of the atlas


def _street_props():
    import sys
    import pytest
    sys.path.insert(0, str(REPO / "tools"))
    return pytest.importorskip("street_props")


def test_detailed_small_props_read_as_real_objects():
    """brand80d: the vending machine, parking meter and post box are no longer grey boxes: worn paint, glass where a
    real one has it, seams and locks, plain goods; nothing brighter than a 0.7 base colour and nothing lit by day;
    in the triangle range of our other street props (with LODs), at their old size and origin."""
    import numpy as np
    sp = _street_props()
    props = json.loads((DATA / "street_props.json").read_text())["meshes"]
    for name, make, glass in (("SM_CC_Any_VendingMachine", sp.vending_machine, True),
                              ("SM_CC_Any_ParkingMeter", sp.parking_meter, True),
                              ("SM_CC_Any_PostBox", sp.post_box, False)):
        m, extra = make()
        slots = set(m.parts)
        assert any(sp.PALETTE[s][3:4] == ("@worn",) for s in slots), name
        assert ("PropGlass" in slots) == glass, name
        assert {"Seam", "Chrome"} <= slots, name                      # gaps and a lock
        for s in slots:
            spec = sp.PALETTE[s]
            assert max(spec[0]) <= 0.7, (name, s)
            assert len(spec) <= 4 or str(spec[3]).startswith("@"), (name, s)     # no emissive (glow) slot
        merged = m.merged()
        tris = sum(len(i) for _, _, _, i in merged.values()) // 3
        assert 400 <= tris <= 7000 and props[name]["triangles"] == tris, name
        assert extra.get("lods") == sp.SMALL_PROP_LODS
        for mat, (V, N, _, I) in merged.items():                     # faces outward (the importer culls back faces)
            t = I.reshape(-1, 3)
            g = np.cross(V[t[:, 1]] - V[t[:, 0]], V[t[:, 2]] - V[t[:, 0]])
            assert ((g * N[t].sum(axis=1)).sum(axis=1) >= -1e-12).all(), (name, mat)
        V = np.concatenate([v for v, _, _, _ in merged.values()])
        assert abs(V[:, 2].min()) < 1e-6 and abs(V[:, 0].max() + V[:, 0].min()) < 0.01, name    # origin at the foot
    sizes = {n: [2 * e for e in props[n]["ext"]] for n in ("SM_CC_Any_VendingMachine", "SM_CC_Any_ParkingMeter",
                                                            "SM_CC_Any_PostBox")}
    assert all(abs(a - b) < 0.06 for a, b in zip(sizes["SM_CC_Any_VendingMachine"], (0.92, 0.806, 1.86)))
    assert all(abs(a - b) < 0.06 for a, b in zip(sizes["SM_CC_Any_ParkingMeter"], (0.44, 0.38, 1.58)))
    assert all(abs(a - b) < 0.06 for a, b in zip(sizes["SM_CC_Any_PostBox"], (0.46, 0.386, 1.326)))


def test_procedural_material_slots_are_well_formed():
    sp = _street_props()
    for slot, spec in sp.PALETTE.items():
        if spec[3:4] == ("@worn",):
            assert len(spec) == 8 and 0 <= spec[4] <= 0.3 and 0 <= spec[5] <= 1 and 0 < spec[6] < 1, slot
        elif spec[3:4] == ("@glass",):
            assert len(spec) == 5 and 0 < spec[4] < 0.5, slot
