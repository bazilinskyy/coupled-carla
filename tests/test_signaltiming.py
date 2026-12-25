"""signaltiming and bikeroom: green times from the trial's own flows, no more cars than a junction passes, bike lanes
as wide as SUMO's cyclists (no SUMO run, no CARLA)."""
import re
import xml.etree.ElementTree as ET

import pytest

from coupledcarla import bikeroom, drivers
from coupledcarla import signaltiming as st

NET = """<net{left}>
    <edge id="A" from="a" to="J"><lane id="A_0" index="0" speed="13.9" length="100" shape="0,0 100,0"/></edge>
    <edge id="B" from="b" to="J"><lane id="B_0" index="0" speed="13.9" length="100" shape="0,0 100,0"/></edge>
    <tlLogic id="t" type="{kind}" programID="dutch" offset="0">
        <phase duration="20" state="Gr" name="fc01"{act}/>
        <phase duration="3" state="yr" name="amber"/>
        <phase duration="2" state="rr" name="all-red"/>
        <phase duration="20" state="rG" name="fc02"{act}/>
        <phase duration="3" state="ry" name="amber"/>
        <phase duration="12" state="rr" name="pedestrians"/>
    </tlLogic>
    <junction id="J" type="traffic_light" intLanes=":J_0_0 :J_1_0">
        <request index="0" response="00" foes="10" cont="0"/>
        <request index="1" response="01" foes="01" cont="0"/>
    </junction>
    <connection from="A" to="C" fromLane="0" toLane="0" via=":J_0_0" {tl0} dir="s" state="{s0}"/>
    <connection from="B" to="C" fromLane="0" toLane="0" via=":J_1_0" {tl1} dir="{turn}" state="{s1}"/>
</net>"""


A, B = ("A", "0", "C", "0"), ("B", "0", "C", "0")       # the two links


def _net(tmp_path, lights=True, kind="static", turn="r", left=False):
    p = tmp_path / "n.net.xml"
    p.write_text(NET.format(
        kind=kind, turn=turn, left=' lefthand="true"' if left else "",
        act=' minDur="6" maxDur="36"' if kind == "actuated" else "",
        tl0='tl="t" linkIndex="0"' if lights else "", tl1='tl="t" linkIndex="1"' if lights else "",
        s0="o" if lights else "M", s1="o" if lights else "m"))
    return p


def _routes(tmp_path, **flows):
    """One route file per name with [(from, to, vehicles)] spread over an hour."""
    for name, rows in flows.items():
        out = [f'<vehicle id="{name}{i}_{k}" depart="{(k + 0.5) * 3600 / n:.2f}"><route edges="{a} {b}"/></vehicle>'
               for i, (a, b, n) in enumerate(rows) for k in range(n)]
        (tmp_path / f"{name}.rou.xml").write_text("<routes>" + "".join(out) + "</routes>")
    return [f"{n}.rou.xml" for n in flows]


def _count(path):
    return len(re.findall("<vehicle ", path.read_text()))


def test_the_busy_approach_gets_the_green(tmp_path):
    net = st.Net(_net(tmp_path))
    dur = st.retime(net, {A: 900.0, B: 100.0})["t"]
    assert dur[0] > 3 * dur[3] and dur[3] >= st.GREEN_MIN
    assert dur[1:3] == [3, 2] and dur[4:] == [3, 12]             # ambers, clearance and the pedestrians' red stay
    assert st.CYCLE_MIN <= sum(dur) <= st.CYCLE_MAX
    for lane in st.loads(net, {A: 900.0, B: 100.0}).values():
        assert st.lane_ratio(net, {A: 900.0, B: 100.0}, lane, dur) <= st.TARGET


def test_an_actuated_light_gets_its_longest_greens(tmp_path):
    src = _net(tmp_path, kind="actuated")
    net = st.Net(src)
    timing = st.retime(net, {A: 900.0, B: 60.0})
    st.write_net(src, tmp_path / "o.net.xml", timing)
    ph = ET.parse(tmp_path / "o.net.xml").getroot().find("tlLogic").findall("phase")
    assert [float(ph[i].get("maxDur")) for i in (0, 3)] == [timing["t"][0], timing["t"][3]]
    assert all(float(p.get("minDur")) <= float(p.get("duration")) <= float(p.get("maxDur")) for p in (ph[0], ph[3]))
    assert ph[1].get("duration") == "3"


def test_a_declared_programme_and_a_scramble_stay(tmp_path):
    net = st.Net(_net(tmp_path))
    net.lights["t"]["fixed"] = True
    assert st.retime(net, {A: 900.0, B: 100.0}) == {}
    p = _net(tmp_path)
    p.write_text(p.read_text().replace('"t"', '"scramble0"'))
    routes = _routes(tmp_path, car=[("A", "C", 900), ("B", "C", 50)])
    assert st.prepare(p, tmp_path, routes, 3600, log=lambda *a: None) is None


def test_only_the_lights_in_step_with_a_scramble_stay(tmp_path):
    p = _net(tmp_path)
    text = p.read_text()
    light = text[text.index("    <tlLogic"):text.index("    <junction")]
    p.write_text(text.replace(light, light.replace('"t"', '"scramble0"') + light))
    assert st.Net(p).lights["t"]["fixed"]                                              # the same 60 s cycle
    p.write_text(text.replace(light, light.replace('"t"', '"scramble0"').replace('"12"', '"47"') + light))
    lights = st.Net(p).lights
    assert lights["scramble0"]["fixed"] and not lights["t"]["fixed"]


def test_cars_beyond_the_capacity_are_left_out_and_buses_stay(tmp_path):
    routes = _routes(tmp_path, car=[("A", "C", 1800), ("B", "C", 900)], pt=[("A", "C", 12)])
    log = []
    out = st.prepare(_net(tmp_path), tmp_path, routes, 3600, log=log.append)
    assert out == tmp_path / "timed.net.xml" and _count(tmp_path / "pt.rou.xml") == 12
    left = _count(tmp_path / "car.rou.xml")
    assert 900 < left < 1700 and any(f"{2700 - left} of 2700 in car.rou.xml" in m for m in log)
    net = st.Net(out)
    flows = st.hourly(net, [v for r in routes for v in st._vehicles(tmp_path / r)[1]], 3600)
    assert all(st.lane_ratio(net, flows, ln) < st.LIMIT * 1.1 for ln in st.loads(net, flows).values())


def test_light_traffic_loses_no_car_and_the_same_seed_the_same_ones(tmp_path):
    routes = _routes(tmp_path, car=[("A", "C", 200), ("B", "C", 100)], bike=[("B", "C", 40)])
    st.prepare(_net(tmp_path), tmp_path, routes, 3600, log=lambda *a: None)
    assert _count(tmp_path / "car.rou.xml") == 300 and _count(tmp_path / "bike.rou.xml") == 40
    net = st.Net(_net(tmp_path))
    _routes(tmp_path, car=[("A", "C", 3000)])
    cars = st._vehicles(tmp_path / "car.rou.xml")[1]
    assert st.thin(net, cars, [], 3600, 7) == st.thin(net, cars, [], 3600, 7) != st.thin(net, cars, [], 3600, 8)


@pytest.mark.parametrize("turn, left, kind", [("r", False, "near"), ("l", False, "far"), ("s", False, "across"),
                                              ("l", True, "near"), ("r", True, "far")])
def test_a_yielding_road_passes_less_the_busier_the_main_road(tmp_path, turn, left, kind):
    net = st.Net(_net(tmp_path, lights=False, turn=turn, left=left))
    lk = net.links[("B", "C")][0]
    assert net.gap_capacity({}, lk) == st.SATURATION
    assert net.gap_capacity({A: 600.0}, lk) == pytest.approx(st.gap_formula(600.0, kind))
    assert net.gap_capacity({A: 5000.0}, lk) >= st.FLOOR
    assert net.gap_capacity({B: 600.0}, net.links[("A", "C")][0]) == st.SATURATION     # the main road


def test_a_yielding_road_keeps_to_its_lower_limit(tmp_path):
    p = _net(tmp_path, lights=False, turn="l")
    routes = _routes(tmp_path, car=[("A", "C", 600), ("B", "C", 600)])
    assert st.prepare(p, tmp_path, routes, 3600, log=lambda *a: None) is None        # no light: the net as it was
    flows = st.hourly(st.Net(p), st._vehicles(tmp_path / "car.rou.xml")[1], 3600)
    assert flows[A] == 600
    assert flows[B] == pytest.approx(st.LIMIT_YIELD * st.gap_formula(600.0, "far"), rel=0.25)


LANES = """<net>
    <edge id="A"><lane id="A_0" index="0" length="100"/><lane id="A_1" index="1" length="100"/></edge>
    <edge id="B"><lane id="B_0" index="0" length="9"/><lane id="B_1" index="1" length="9"/></edge>
    <edge id="C"><lane id="C_0" index="0" length="300"/></edge>
    <edge id="D"><lane id="D_0" index="0" length="300"/></edge>
    <junction id="j" intLanes=""/><junction id="k" intLanes=""/>
    <connection from="A" to="B" fromLane="0" toLane="0" dir="s" state="M"/>
    <connection from="A" to="B" fromLane="1" toLane="1" dir="s" state="M"/>
    <connection from="B" to="C" fromLane="0" toLane="0" dir="s" state="M"/>
    <connection from="B" to="D" fromLane="1" toLane="0" dir="l" state="M"/>
</net>"""


def test_cars_are_on_the_lane_that_leads_their_way(tmp_path):
    p = tmp_path / "l.net.xml"
    p.write_text(LANES)
    net = st.Net(p)
    assert net.ways(["A", "B"]) == [{("A", "0", "B", "0"): 0.5, ("A", "1", "B", "1"): 0.5}]
    assert net.ways(["A", "B", "C"]) == [{("A", "0", "B", "0"): 1.0}, {("B", "0", "C", "0"): 1.0}]
    assert net.ways(["A", "B", "D"])[0] == {("A", "1", "B", "1"): 1.0}


def test_only_vehicles_inside_a_group_of_junctions_move_up(tmp_path):
    p = tmp_path / "l.net.xml"
    p.write_text(LANES)
    net = st.Net(p)
    assert st.keep_moving(net) == {("B", "0", "C", "0"), ("B", "1", "D", "0")}
    st.write_net(p, tmp_path / "o.net.xml", {}, st.keep_moving(net))
    kc = {c.get("from"): c.get("keepClear") for c in ET.parse(tmp_path / "o.net.xml").getroot().iter("connection")}
    assert kc == {"A": None, "B": "0"}


def test_narrow_bike_lanes_get_room_and_nothing_else_changes(tmp_path):
    lanes = ('<lane id="a_0" index="0" allow="bicycle" speed="5" length="9" width="1.00" shape="0,0 9,0"/>',
             '<lane id=":j_0" index="0" allow="pedestrian bicycle" speed="5" width="1.50" length="2"/>',
             '<lane id="c_0" index="0" allow="bicycle" speed="5" length="9" width="2.50"/>',
             '<lane id="d_0" index="0" allow="bicycle passenger" speed="5" length="9" width="1.00"/>',
             '<lane id="e_0" index="0" disallow="tram" speed="5" length="9" width="1.00"/>',
             '<lane id="f_0" index="0" allow="bicycle" speed="5" length="9"/>')
    src = "<net>" + "\n".join(lanes) + "</net>"
    text, n = bikeroom.widen(src)
    assert n == 2
    assert text == src.replace(lanes[0], lanes[0].replace("1.00", "1.85")).replace(
        lanes[1], lanes[1].replace("1.50", "1.85"))
    p = tmp_path / "n.net.xml"
    p.write_text(text)
    assert bikeroom.prepare(p, tmp_path, log=lambda *a: None) is None


def test_the_room_covers_the_widest_cyclist():
    assert bikeroom.ROOM_M >= drivers.MAX_WIDTH["bicycle"] + 2 * drivers.BIKE_SIDE_M
