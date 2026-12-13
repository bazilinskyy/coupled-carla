from shapely.geometry import LineString

from coupledcarla import road_surfaces as rs

XODR = """<?xml version="1.0"?>
<OpenDRIVE><header name="T"/>
<road id="1" length="10" junction="-1"><lanes><laneSection s="0"><center><lane id="0" type="none"/></center>
<right><lane id="-1" type="driving"><link/><width sOffset="0" a="3" b="0" c="0" d="0"/><roadMark sOffset="0"/>
<speed sOffset="0" max="8"/></lane><lane id="-2" type="sidewalk"><width sOffset="0" a="2" b="0" c="0" d="0"/></lane>
</right></laneSection></lanes></road>
<road id="2" length="10" junction="-1"><lanes><laneSection s="0"><right><lane id="-1" type="driving">
<material sOffset="0" surface="clinker"/></lane></right></laneSection></lanes></road>
</OpenDRIVE>"""


def test_style_of():
    assert rs.style_of({"surface": "paving_stones"}, "NL") == "clinker"
    assert rs.style_of({"surface": "paving_stones"}, "ES") == "pavers"
    assert rs.style_of({"surface": "cobblestone"}, "") == "sett"
    assert rs.style_of({"surface": "asphalt"}, "NL") is None


def test_write_materials_puts_one_material_on_car_lanes(tmp_path):
    x = tmp_path / "map.xodr"
    x.write_text(XODR)
    n = rs.write_materials(x, {1: "sett"})
    text = x.read_text()
    assert n == 1
    assert text.count("<material") == 1 and 'surface="sett"' in text       # road 2's stale material removed
    lane = text[text.index('<lane id="-1" type="driving">'):text.index("</lane>")]
    assert lane.index("<material") < lane.index("<speed")                    # OpenDRIVE order: before speed


def test_main_road_wins_inside_its_carriageway():
    roads = [{"line": LineString([(0, -50), (0, 50)]), "style": None, "rank": 7, "half": 5.0, "layer": 0},
             {"line": LineString([(0, 0), (60, 0)]), "style": "clinker", "rank": 4, "half": 3.2, "layer": 0}]
    c = rs.Classifier(roads)
    assert c(2.0, 1.0) is None          # in the junction, inside the primary's carriageway: asphalt
    assert c(20.0, 1.0) == "clinker"    # along the side street
    assert c(200.0, 0.0) is None        # no road near


class _World:
    def __init__(self, names):
        self.names = names

    def get_names_of_all_objects(self):
        return self.names


def test_server_paints_surfaces():
    assert rs.server_paints_surfaces(_World(["SM_X", "RoadSurface_clinker"]))
    assert not rs.server_paints_surfaces(_World(["SM_X"]))


def test_dutch_biking_lanes_get_red_asphalt(tmp_path):
    x = tmp_path / "m.xodr"
    x.write_text('<OpenDRIVE><road id="1" length="10"><lanes><laneSection s="0"><right>'
                 '<lane id="-1" type="driving"><width sOffset="0" a="3" b="0" c="0" d="0"/></lane>'
                 '<lane id="-2" type="biking"><width sOffset="0" a="2" b="0" c="0" d="0"/></lane>'
                 '<lane id="-3" type="sidewalk"><width sOffset="0" a="2" b="0" c="0" d="0"/></lane>'
                 '</right></laneSection></lanes></road></OpenDRIVE>')
    assert rs.write_materials(x, {}, bike="red_asphalt") == 1
    t = x.read_text()
    assert t.count('surface="red_asphalt"') == 1 and "clinker" not in t
    assert rs.write_materials(x, {1: "clinker"}, bike=None) == 1       # outside NL: no red, car lane paved
    assert 'surface="red_asphalt"' not in x.read_text()


def test_asphalt_kinds_by_class_country_and_smoothness():
    assert rs.asphalt_style("primary", {}, "NL") == "asphalt_porous"
    assert rs.asphalt_style("secondary", {}, "NL") == "asphalt_porous"
    assert rs.asphalt_style("primary", {}, "ES") == "asphalt"
    assert rs.asphalt_style("residential", {}, "NL") == "asphalt"
    assert rs.asphalt_style("service", {}, "JP") == "asphalt_worn"
    assert rs.asphalt_style("primary", {"smoothness": "bad"}, "NL") == "asphalt_worn"
    assert set(rs.ASPHALT) <= set(rs.FRICTION)


def test_add_asphalt_keeps_paved_lanes_and_sidewalks():
    text, n = rs.add_asphalt(XODR, {1: "asphalt_worn", 2: "asphalt"})
    assert n == 1                                    # road 1's driving lane; road 2 is already clinker
    assert text.count('surface="asphalt_worn"') == 1 and 'surface="clinker"' in text
    assert 'surface="asphalt"' not in text
    lane = text[text.index('<lane id="-1" type="driving">'):]
    lane = lane[:lane.index("</lane>")]
    assert lane.index("<material") < lane.index("<speed")
    same, k = rs.add_asphalt(XODR, {1: "clinker"})   # paving styles are written by annotate, not here
    assert k == 0 and same == XODR


def test_carla_text_leaves_twins_and_failures_alone(tmp_path):
    assert rs.carla_text(XODR, tmp_path) == XODR      # no map.osm: a twin
    assert rs.lane_styles(tmp_path) is None


def test_asphalt_lanes_do_not_count_as_server_paving():
    assert not rs.server_paints_surfaces(_World(["RoadSurface_asphalt_worn", "RoadSurface_asphalt"]))
    assert rs.server_paints_surfaces(_World(["RoadSurface_asphalt", "RoadSurface_sett"]))


def test_ue_asphalt_variants_match_the_lane_kinds():
    import importlib.util
    from pathlib import Path
    spec = importlib.util.spec_from_file_location("ue_asphalt", Path(__file__).resolve().parents[1] / "tools" /
                                                  "ue_asphalt.py")
    ua = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(ua)
    assert set(ua.VARIANTS) == set(rs.ASPHALT)
    for v in ua.VARIANTS.values():
        assert 0.03 < sum(v["Colour"]) / 3 < 0.2 and 0 <= v["Patch Share"] < 0.5
    assert ua.VARIANTS["asphalt_porous"]["Track Tone"] > 1 > ua.VARIANTS["asphalt_worn"]["Track Tone"]
    m = ua.macro_noise(px=64, octaves=(4, 8))
    assert m.shape == (64, 64) and m.min() == 0 and m.max() == 255
    assert abs(int(m[0].astype(int).mean()) - int(m[-1].astype(int).mean())) < 60      # tiles (no edge seam)
    import numpy as np
    assert ua.linear_luma(np.full((2, 2, 3), 255, np.uint8)) == 1.0


def test_asphalt_kinds_are_opt_in():
    # r77ga against r77gb (2026-12-13): the asphalt material was pale and glossy, so map.asphalt_surfaces is off
    import inspect
    from coupledcarla import config
    assert config.DEFAULTS["map"]["asphalt_surfaces"] is False
    assert inspect.signature(rs.annotate).parameters["asphalt"].default is False
