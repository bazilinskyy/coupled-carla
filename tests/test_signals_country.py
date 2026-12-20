"""Signal heads per country (signals.region_for, regional_style), far-side arms (signalmount, signals.plan_mounts),
the US countdown and Japan's wait bars (signalfaces, pedsignals.wait_ahead). No SUMO, no server."""
import json
import math
import sys
import types
from pathlib import Path

import pytest

from coupledcarla import pedsignals, signalfaces as sf, signalmount as SM

ROOT = Path(__file__).resolve().parent.parent
MESHES = json.loads((ROOT / "coupledcarla" / "data" / "street_props.json").read_text())["meshes"]


def test_region_for_country():
    signals = pytest.importorskip("coupledcarla.signals")
    assert [signals.region_for(c) for c in ("NLD", "gbr", "JPN", "USA", "CAN")] == ["NL", "UK", "JP", "US", "US"]
    assert [signals.region_for(c) for c in ("ESP", "CHE", "FIN", "UKR", "RWA")] == ["EU"] * 5
    assert signals.region_for(None) is None and signals.region_for("") is None


def test_styles_per_country():
    signals = pytest.importorskip("coupledcarla.signals")
    jp = signals.regional_style("JP", "car")
    assert jp["head"].endswith("SM_CC_JP_SignalCar250") and jp["mount"] == "arm"
    assert [m[0] for m in jp["masts"]] == [2.0, 3.5] and all(m[2] > 5.1 + 0.19 for m in jp["masts"])
    assert jp["lenses"][0][0] > 0 > jp["lenses"][2][0]          # red on the viewer's right (Unreal +x)
    assert jp["rgb"][2] == signals.GO_JP and jp["rgb"][2][2] > 150     # blue-green
    assert jp["alt"]["head"].endswith("SM_CC_JP_SignalCar") and jp["alt"]["lenses"][0][0] > 0   # drawn mirrored
    jped = signals.regional_style("JP", "ped")
    assert jped["head"].endswith("SM_CC_JP_SignalPedWait") and jped["bars"]["n"] == 10
    assert jped["head_z"] == signals.PED_HEAD_Z["JP"] and jped["head_z"] - 0.31 >= 2.5      # bottom >= 2.5 m
    assert jped["alt"]["head"].endswith("SM_CC_JP_SignalPed") and jped["alt"]["alt"]["head"].endswith("Any_SignalPed")
    us = signals.regional_style("US", "car")
    assert us["head"].endswith("SM_CC_US_SignalCar") and us["mount"] == "mast" and us["hang"][2] > 0.5
    assert [round(m[0], 1) for m in us["masts"]] == [6.1, 9.1, 12.2]
    # housing bottom >= 15 ft: arm axis - hanger - half the housing
    plate_h = MESHES["SM_CC_US_SignalCar"]["plate"][1]
    assert all(m[2] - 0.06 - us["hang"][2] - plate_h / 2 >= 4.57 for m in us["masts"])
    assert us["alt"]["head"].endswith("SM_CC_UK_SignalCar200") and us["alt"]["mount"] == "kerb"
    uped = signals.regional_style("US", "ped")
    assert uped["faces"] == ["hand", "ped_walk"] and uped["countdown"] and uped["rgb"][0] == signals.HAND_US
    assert uped["pole"].endswith("SM_CC_JP_SignalPole")
    eu = signals.regional_style("EU", "car")
    assert eu["head"].endswith("SM_CC_UK_SignalCar200") and eu["pole"].endswith("SM_CC_JP_SignalPole")
    assert eu["mount"] == "kerb" and signals.regional_style("EU", "bike")["head"] == eu["head"]
    assert signals.regional_style("EU", "ped")["head"].endswith("SM_CC_Any_SignalPed")
    nped = signals.regional_style("NL", "ped")
    assert nped["head"].endswith("SM_CC_NL_SignalPedBare") and nped["button"]["head"].endswith("NL_SignalButton")
    assert nped["alt"]["head"].endswith("SM_CC_NL_SignalPed")
    assert signals.regional_style("UK", "ped")["button"] is None


def test_mesh_manifest_far_side_parts():
    for name in ("SM_CC_JP_SignalMast20", "SM_CC_JP_SignalMast35", "SM_CC_US_SignalMast20", "SM_CC_US_SignalMast40"):
        m = MESHES[name]
        assert m["role"] == "signal_mast" and m["off"][0] > 0                  # the arm along +x
        assert m["ext"][0] * 2 == pytest.approx(m["arm"] + 0.21, abs=0.05)
    feet = {20: 6.1, 30: 9.1, 40: 12.2}
    for ft, arm in feet.items():
        assert MESHES[f"SM_CC_US_SignalMast{ft}"]["arm"] == pytest.approx(arm) == pytest.approx(ft * 0.3048, abs=0.05)
    us = MESHES["SM_CC_US_SignalCar"]
    assert us["lens_d"] == pytest.approx(0.3) and "SignalFedYellow" in us["slots"]
    jp = MESHES["SM_CC_JP_SignalCar250"]
    assert jp["ext"][1] * 2 < 0.12 and "SignalGreyJP" in jp["slots"]                    # flat, light grey
    assert MESHES["SM_CC_NL_SignalPedBare"]["plate"][0] < 0.4                          # no back plate


def test_ray_exit_and_far_pole():
    sq = [(0, -10), (14, -10), (14, 10), (0, 10)]
    assert SM.ray_exit(-2, -4, 1, 0, sq) == pytest.approx(16.0)
    assert SM.ray_exit(-2, 40, 1, 0, sq) is None
    road = lambda x, y: (0 <= x <= 14) or abs(y) <= 3.2      # noqa: E731 - a crossroads, roads 6.4 m wide
    x, y, d, o = SM.far_pole(0, -3.2, 1, 0, 0, -1, 14.0, lambda x, y: not road(x, y))
    assert x == pytest.approx(15.0) and y == pytest.approx(-3.8) and o == pytest.approx(0.6)
    assert SM.far_pole(0, -3.2, 1, 0, 0, -1, 14.0, lambda x, y: False) is None


def test_arm_choice_and_head_spots():
    arms = [(2.0, "a"), (3.5, "b")]
    assert SM.pick_arm(1.9, arms)[1] == "a" and SM.pick_arm(3.0, arms)[1] == "b" and SM.pick_arm(9, arms)[1] == "b"
    spots = SM.jp_heads([2.2, 2.4, 2.6], 3.5)
    assert spots[0][1] == spots[1][1] == 0 and spots[1][0] >= spots[0][0] + SM.JP_HEAD_W     # side by side
    assert spots[2] == (spots[0][0], 1)                                         # no room: a row under
    assert all(SM.JP_HEAD_W / 2 < p <= 3.5 - SM.JP_HEAD_W / 2 for p, _ in spots)
    assert SM.jp_heads([1.5], 2.0) == [(min(1.5, 2.0 - SM.JP_HEAD_W / 2 - SM.END_KEEP_M), 0)]
    assert SM.us_heads([2.2, 5.4, 8.6], 6.1) == [(0, 2.2), (1, 5.4)]           # the arm reaches two lanes


class _Lane:
    def __init__(self, edge, index, y, width=3.2, length=50.0):
        self.edge, self.index, self.y, self.width, self.length = edge, index, y, width, length

    def getID(self):
        return f"{self.edge.id}_{self.index}"

    def getIndex(self):
        return self.index

    def getWidth(self):
        return self.width

    def getLength(self):
        return self.length

    def getShape(self):
        return [(-self.length, self.y), (0.0, self.y)]

    def getIncoming(self):
        return []

    def getEdge(self):
        return self.edge


class _Edge:
    def __init__(self, lefthand=False):
        self.id = "in"
        k = -1.0 if lefthand else 1.0           # lane 0 at the kerb: the right of travel (+x), or the left
        self.lanes = [_Lane(self, 0, -1.6 * k), _Lane(self, 1, 1.6 * k)]
        node = types.SimpleNamespace(getShape=lambda: [(0, -10), (14, -10), (14, 10), (0, 10)])
        self.getToNode = lambda: node

    def getID(self):
        return self.id

    def getLanes(self):
        return self.lanes


def test_plan_mounts_us_and_japan():
    signals = pytest.importorskip("coupledcarla.signals")
    carla = signals.carla
    edge = _Edge()
    net = types.SimpleNamespace(getLane=lambda i: edge.lanes[int(i.rsplit("_", 1)[1])], getEdge=lambda e: edge)

    class Map:      # the carriageway: the crossroads (SUMO y = -CARLA y, offset 0)
        def get_waypoint(self, loc, project_to_road=True, lane_type=None):
            if project_to_road:
                return types.SimpleNamespace(transform=types.SimpleNamespace(location=carla.Location(z=0.0)))
            on = (0 <= loc.x <= 14) or abs(loc.y) <= 3.2
            return object() if on else None
    plan = {"heads": [("t", [0], carla.Location(x=0, y=1.6), 0.0), ("t", [1], carla.Location(x=0, y=-1.6), 0.0)],
            "head_lanes": [["in_0"], ["in_1"]]}
    us = signals.regional_style("US", "car")
    out = signals.plan_mounts(Map(), net, (0.0, 0.0), plan, "mast", us["masts"], hang=us["hang"])
    assert len(out["masts"]) == 1
    path, foot, arm_yaw, hs = out["masts"][0]
    assert path.endswith("SM_CC_US_SignalMast20") and hs == [0, 1]          # 6.1 m reaches both lanes
    assert foot[0] == pytest.approx(15.0) and foot[1] == pytest.approx(3.8)   # far side, kerb (right) side
    assert arm_yaw == pytest.approx(-90.0)                                    # over the lanes (CARLA -y)
    # each head's hanger hangs under the arm over its lane's centre (CARLA y = -1.6 * SUMO's)
    for h, lane_y in ((0, 1.6), (1, -1.6)):
        (ox, oy, oz), = out["heads"][h]
        myaw = math.radians(90.0)
        hx = ox + (us["hang"][0] * math.cos(myaw) - us["hang"][1] * math.sin(myaw))
        hy = oy + (us["hang"][0] * math.sin(myaw) + us["hang"][1] * math.cos(myaw))
        assert hx == pytest.approx(15.0) and hy == pytest.approx(lane_y)
        assert oz + us["hang"][2] == pytest.approx(us["masts"][0][2] - 0.06)
    jp = signals.regional_style("JP", "car")
    edge = _Edge(lefthand=True)
    net = types.SimpleNamespace(getLane=lambda i: edge.lanes[int(i.rsplit("_", 1)[1])], getEdge=lambda e: edge)
    out = signals.plan_mounts(Map(), net, (0.0, 0.0), plan, "arm", jp["masts"], lefthand=True)
    path, foot, arm_yaw, hs = out["masts"][0]
    assert foot[1] == pytest.approx(-3.8) and arm_yaw == pytest.approx(90.0)     # left kerb, arm to the right
    assert path.endswith("SM_CC_JP_SignalMast35")
    xs = [out["heads"][h][0] for h in (0, 1)]
    assert all(o[0] == pytest.approx(15.0) and o[2] == pytest.approx(5.45) for o in xs)
    assert abs(xs[1][1] - xs[0][1]) >= SM.JP_HEAD_W                                 # side by side on the arm


def test_countdown_and_bars():
    yaw = 0.0
    assert sf.countdown_lines((0, 0, 0), yaw, 0.23, None) == [] and sf.countdown_lines((0, 0, 0), yaw, 0.23, -1) == []
    assert len(sf.countdown_lines((0, 0, 0), yaw, 0.23, 7.2)) == len(sf.DIGIT_SEGMENTS["8"])     # ceil: "8"
    assert len(sf.countdown_lines((0, 0, 0), yaw, 0.23, 12)) == 2 + 5
    cells = sf.covered(sf.countdown_lines((0, 0, 0), yaw, 0.23, 8), (0, 0, 0), yaw, 0.004)
    zs = [c[1] * 0.004 for c in cells]
    assert max(zs) - min(zs) == pytest.approx(0.23, abs=0.03)                   # as tall as asked
    assert len(sf.bar_lines((0, 0, 0), yaw, 0.18, -0.28, -0.01, 10, 4)) == 4
    assert sf.bar_lines((0, 0, 0), yaw, 0.18, -0.28, -0.01, 10, 0) == []
    assert "hand" in sf.PICTOGRAMS and sf.pictogram_lines((0, 0, 0), yaw, 0.3, "hand")


def test_wait_ahead():
    t = {"lead_s": 2.0, "walk_s": 10.0, "flash_s": 5.0}
    phases = [(30.0, "GGrr"), (3.0, "yyrr"), (30.0, "rrGG"), (3.0, "rryy")]
    assert pedsignals.wait_ahead(phases, 2, 12.0, [0, 1], t) == (0.0, 0.0)       # walking now
    left, total = pedsignals.wait_ahead(phases, 0, 10.0, [0, 1], t)
    assert left == pytest.approx(10 + 3 + 2) and total == pytest.approx(66 - 15)
    declared = [(40.0, "GGrr", ""), (3.0, "yyrr", ""), (37.0, "rrrr", "walk"), (10.0, "rrrr", "walk-flash"),
                (4.0, "rrrr", "walk-clear")]
    left, total = pedsignals.wait_ahead(declared, 1, 2.0, [0, 1], t)
    assert left == pytest.approx(2.0) and total == pytest.approx(94 - 47)
    logic = {"a": (phases, 0, 10.0), "b": (phases, 3, 1.0)}
    assert pedsignals.links_wait([("a", 0), ("b", 1)], logic.get, t)[0] == pytest.approx(15.0)
    assert pedsignals.wait_ahead([], 0, 0, [0], t) == (0.0, 0.0)


def test_plan_mounts_keeps_a_head_far_back_at_its_kerb():
    signals = pytest.importorskip("coupledcarla.signals")
    carla = signals.carla
    edge = _Edge()
    net = types.SimpleNamespace(getLane=lambda i: edge.lanes[int(i.rsplit("_", 1)[1])], getEdge=lambda e: edge)

    class Map:
        def get_waypoint(self, loc, project_to_road=True, lane_type=None):
            if project_to_road:
                return types.SimpleNamespace(transform=types.SimpleNamespace(location=carla.Location(z=0.0)))
            return object() if (0 <= loc.x <= 14) or abs(loc.y) <= 3.2 else None
    # its stop line 70 m before the junction (a crosswalk far ahead of it): the far side is not its far side
    plan = {"heads": [("t", [0], carla.Location(x=-70, y=1.6), 0.0)], "head_lanes": [["in_0"]]}
    us = signals.regional_style("US", "car")
    why = {}
    out = signals.plan_mounts(Map(), net, (0.0, 0.0), plan, "mast", us["masts"], hang=us["hang"], why=why)
    assert out == {"masts": [], "heads": {}} and why == {"too_far": [0]}
