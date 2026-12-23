"""Logo-liveried vehicles stay out of traffic (coupledcarla/liveries.py, data/vehicle_liveries.json)."""
import pytest

from coupledcarla import compat, crowdtraffic as ct, drivers, liveries
from tests.test_compat import BP, Lib

LIB10 = Lib([BP("vehicle.kia.niro", base_type="car", number_of_wheels=4),
             BP("vehicle.fuso.mitsubishi", base_type="bus", number_of_wheels=4),
             BP("vehicle.carlacola.actors", base_type="truck", number_of_wheels=4),
             BP("vehicle.firetruck.actors", base_type="truck", number_of_wheels=4),
             BP("vehicle.sprinter.mercedes", base_type="van", number_of_wheels=4)])


MARK = "static.prop.unbranded_vehicles_1"


@pytest.fixture(autouse=True)
def _default():
    liveries.see(None)
    liveries.setup(None)
    yield
    liveries.see(None)
    liveries.setup(None)


def test_the_file_names_the_carla_bus_and_the_carlacola_lorry():
    t = liveries.table()
    assert {"vehicle.fuso.mitsubishi", "vehicle.carlacola.actors", "vehicle.carlamotors.carlacola"} <= set(t)
    assert all(e["why"] and e["plain"] for e in t.values())
    assert not [p for e in t.values() for p in e["plain"] if p in t]        # stand-ins are plain themselves


def test_blocked_models_give_way_to_their_plain_stand_ins():
    # wanted by name, through an alias (a 0.9 name), or as a class stand-in: never the liveried model
    assert compat.blueprint(LIB10, "vehicle.fuso.mitsubishi").id == "vehicle.sprinter.mercedes"
    assert compat.blueprint(LIB10, "vehicle.mitsubishi.fusorosa", "bus").id == "vehicle.sprinter.mercedes"
    assert compat.blueprint(LIB10, "vehicle.carlamotors.european_hgv", "truck").id == "vehicle.sprinter.mercedes"
    assert compat.blueprint(LIB10, "vehicle.carlamotors.carlacola", "delivery").id == "vehicle.sprinter.mercedes"
    assert compat.blueprint(LIB10, "vehicle.*").id != "vehicle.fuso.mitsubishi"
    assert compat.blueprint(LIB10, "vehicle.kia.niro").id == "vehicle.kia.niro"


def test_without_a_plain_stand_in_the_liveried_model_rather_than_a_car():
    lib = Lib([b for b in LIB10 if b.id != "vehicle.sprinter.mercedes"])
    assert compat.blueprint(lib, "vehicle.mitsubishi.fusorosa").id == "vehicle.fuso.mitsubishi"
    assert compat.blueprint(lib, "vehicle.nonexistent.coach", "bus").id == "vehicle.fuso.mitsubishi"


def test_allow_and_an_own_list():
    liveries.setup({"traffic": {"liveries": "allow"}})
    assert compat.blueprint(LIB10, "vehicle.mitsubishi.fusorosa").id == "vehicle.fuso.mitsubishi"
    assert ct.for_server("vehicle.carlamotors.european_hgv", 1) == "vehicle.carlacola.actors"
    liveries.setup({"traffic": {"liveries": ["vehicle.kia.niro"]}})
    assert liveries.is_blocked("vehicle.kia.niro") and not liveries.is_blocked("vehicle.fuso.mitsubishi")


def test_the_sumo_bus_is_sized_as_the_model_the_server_shows():
    model = ct.for_server("vehicle.mitsubishi.fusorosa", 1)
    xml = drivers.bus("vehicle.mitsubishi.fusorosa", "EIDM", model)
    s = drivers.sizes("1.0")["vehicle.sprinter.mercedes"]
    assert 'id="vehicle.mitsubishi.fusorosa"' in xml and 'vClass="bus"' in xml
    assert f'length="{s["length"]:.2f}"' in xml
    assert drivers.bus("vehicle.mitsubishi.fusorosa", "EIDM") != xml          # 0.9: its own size, as before


def test_place_mixes_on_carla_10_have_no_liveried_models():
    for region, reg in ct.vehicles_table()["regions"].items():
        pv = ct.place_vehicles(reg["countries"][0] if reg.get("countries") else None)
        for table in ("lorries", "vans", "service", "motorcycles"):
            for bp in pv.get(table) or {}:
                assert not liveries.is_blocked(ct.for_server(bp, 1)), (region, table, bp)


def test_cars_with_a_makers_emblem_give_way_to_plain_ones():
    lib = Lib(LIB10 + [BP(i, base_type="car", number_of_wheels=4) for i in
                       ("vehicle.mini.cooper", "vehicle.tesla.model3", "vehicle.ue4.audi.tt",
                        "vehicle.ue4.bmw.grandtourer")])
    for wanted in ("vehicle.mini.cooper", "vehicle.tesla.model3", "vehicle.ue4.audi.tt", "vehicle.audi.tt",
                   "vehicle.audi.a2"):
        assert compat.blueprint(lib, wanted).id in ("vehicle.kia.niro", "vehicle.ue4.bmw.grandtourer"), wanted
    # a server without a plain car (0.9) keeps its own
    lib09 = Lib([BP("vehicle.tesla.model3", base_type="car", number_of_wheels=4)])
    assert compat.blueprint(lib09, "vehicle.tesla.model3").id == "vehicle.tesla.model3"


def test_the_parked_list_names_measured_meshes_and_plain_stand_ins():
    from coupledcarla import parking
    bad, plain = liveries.parked_blocked(), liveries.parked_plain()
    names = {p.rsplit(".", 1)[-1] for p in parking.catalogue_sizes("1.0")}
    assert bad and plain and set(bad) <= names and set(plain) <= names and not set(bad) & set(plain)
    assert set(bad) <= set(parking.CARS_10)


def test_the_bike_with_a_real_emblem_gives_way_to_the_city_bike_and_its_walker_is_held():
    # the hybrid bicycle's rider has a real organisation's emblem on the back (cyc82, 2026-12-23)
    from coupledcarla import walkerlooks
    tc = {"traffic": {"bike_types": {"vehicle.gazelle.omafiets": 4, "vehicle.bh.crossbike": 1,
                                     "vehicle.diamondback.century": 1}}}
    liveries.setup(tc)
    assert tc["traffic"]["bike_types"]["vehicle.bh.crossbike"] == 1       # no server asked: the bridge swaps it
    liveries.see(LIB10)
    liveries.setup(tc)
    try:
        assert tc["traffic"]["bike_types"] == {"vehicle.gazelle.omafiets": 5, "vehicle.diamondback.century": 1}
        assert liveries.spread(tc["traffic"]["bike_types"]) == tc["traffic"]["bike_types"]
        keep = {"traffic": {"liveries": "allow", "bike_types": {"vehicle.gazelle.omafiets": 4}}}
        liveries.setup(keep)
        assert keep["traffic"]["bike_types"] == {"vehicle.gazelle.omafiets": 4}
    finally:
        liveries.setup(None)
    held = set(walkerlooks.holds_from_file())
    assert walkerlooks.is_held("walker.pedestrian.0017", held) and walkerlooks.is_held("walker.pedestrian.0048", held)


def test_the_marker_of_the_clean_clothes_frees_the_bike_and_the_walkers():
    from coupledcarla import walkerlooks
    walkerlooks._hold = walkerlooks.AUTO
    try:
        assert walkerlooks.is_held("walker.pedestrian.0017")
        liveries.see(Lib([BP("static.prop.bike_riders_1")]))
        liveries.setup(None)
        assert not liveries.is_blocked("vehicle.bh.crossbike") and not walkerlooks.is_held("walker.pedestrian.0017")
        assert liveries.is_blocked("vehicle.mini.cooper")                  # the other marker's
        liveries.see(Lib([BP("walker.pedestrian.0001"), BP("walker.pedestrian.0041")]))     # a 0.9 server's numbers
        assert walkerlooks.is_held("walker.pedestrian.0041") and not walkerlooks.is_held("walker.pedestrian.0017")
    finally:
        walkerlooks._hold = None


def test_a_server_with_cleaned_content_has_its_models_back():
    lib = Lib(list(LIB10) + [BP("vehicle.mini.cooper", base_type="car", number_of_wheels=4), BP(MARK)])
    assert liveries.is_blocked("vehicle.mini.cooper")                       # before the server was asked
    assert liveries.see(lib) == {MARK}
    said = []
    liveries.setup({}, said.append)
    free = liveries.markers()[MARK]
    assert not [b for b in free["blocked"] if liveries.is_blocked(b)]
    assert liveries.is_blocked("vehicle.carlamotors.carlacola")             # 0.9's lorry is not in that content
    assert compat.blueprint(lib, "vehicle.mini.cooper").id == "vehicle.mini.cooper"
    assert compat.blueprint(lib, "vehicle.carlamotors.european_hgv", "truck").id == "vehicle.carlacola.actors"
    assert ct.for_server("vehicle.mitsubishi.fusorosa", 1) == "vehicle.fuso.mitsubishi"
    assert not set(liveries.parked_blocked()) & set(free["parked"])
    assert any("without their makers' emblems" in x for x in said)


def test_an_older_package_keeps_them_blocked():
    assert liveries.see(LIB10) == frozenset()
    liveries.setup({})
    assert liveries.is_blocked("vehicle.mini.cooper") and "SM_AudiA2" in liveries.parked_blocked()
    # a clean server first, then an older one: nothing is left over from the first
    liveries.see(Lib([BP(MARK)]))
    liveries.setup({})
    liveries.see(LIB10)
    liveries.setup({})
    assert liveries.is_blocked("vehicle.mini.cooper")


def test_no_server_to_ask_keeps_them_blocked():
    import socket
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        port = s.getsockname()[1]
    liveries.see(Lib([BP(MARK)]))
    assert liveries.probe("127.0.0.1", port) == frozenset()


def test_a_server_still_opening_its_level_is_asked_again(monkeypatch):
    """The first answer took longer than 20 s on a large twin: every cleaned car stayed out of that trial."""
    import socket
    import sys
    import types
    calls = []

    class Client:
        def __init__(self, host, port):
            pass

        def set_timeout(self, s):
            pass

        def get_world(self):
            calls.append(1)
            if len(calls) < 3:
                raise RuntimeError("time-out of 20000ms")
            return types.SimpleNamespace(get_blueprint_library=lambda: Lib([BP(MARK)]))

    monkeypatch.setitem(sys.modules, "carla", types.SimpleNamespace(Client=Client))
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        s.listen(8)
        port = s.getsockname()[1]
        assert liveries.probe("127.0.0.1", port) == {MARK} and len(calls) == 3
        # one that never answers: given up after `patience`, said once, everything stays blocked
        said, now = [], iter(range(0, 1000, 100))
        monkeypatch.setattr(Client, "get_world", lambda self: (_ for _ in ()).throw(RuntimeError("time-out")))
        assert liveries.probe("127.0.0.1", port, said.append, clock=lambda: next(now)) == frozenset()
        assert len(said) == 1 and "did not tell its content" in said[0]


def test_a_silent_server_is_heard_once_the_trial_is_connected():
    liveries.see(None)
    liveries.setup({})
    assert liveries.is_blocked("vehicle.lincoln.mkz")
    liveries.ask_again(Lib([BP(MARK)]), {}, own=False)
    assert not liveries.is_blocked("vehicle.lincoln.mkz")
    liveries.ask_again(LIB10, {}, own=True)
    assert liveries.is_blocked("vehicle.lincoln.mkz")


def test_an_own_list_blocks_also_on_cleaned_content():
    liveries.see(Lib([BP(MARK)]))
    liveries.setup({"traffic": {"liveries": ["vehicle.mini.cooper"]}})
    assert liveries.is_blocked("vehicle.mini.cooper") and not liveries.is_blocked("vehicle.nissan.patrol")


def test_the_cleaned_models_are_listed_ones():
    for m in liveries.markers().values():
        assert set(m["blocked"]) <= set(liveries.table())
        assert set(m["parked"]) <= set(liveries._file()["parked"])


def test_the_marker_tool_adds_checks_and_removes(tmp_path):
    import json
    from tools import content_marker
    f = tmp_path / "Carla" / "Config" / "PropParameters.json"
    f.parent.mkdir(parents=True)
    f.write_text(json.dumps({"Props": [{"Name": "Dumpster", "Mesh": "/Game/X.X"}]}))
    args = [str(tmp_path)]
    assert content_marker.main(args + ["--check"]) == 3
    assert content_marker.main(args) == 0 and content_marker.main(args) == 0        # twice: one entry
    names = [e["Name"] for e in json.loads(f.read_text())["Props"]]
    assert names == ["Dumpster"] + [m.rsplit(".", 1)[-1] for m in liveries.markers()] and content_marker.main(args + ["--check"]) == 0
    assert content_marker.main(args + ["--remove"]) == 0 and content_marker.main(args + ["--check"]) == 3
