"""OSM `width` tags in generated maps (mapbuild.floor_osm_widths, floor79 2026-12-21): netconvert splits a way's width
over its lanes with no floor; minor streets keep their real width down to 2.25 m a lane, other roads map.lane_width."""
import xml.etree.ElementTree as ET

from coupledcarla import mapbuild

OSM = """<?xml version="1.0" encoding="UTF-8"?>
<osm version="0.6">
 <node id="1" lat="52.0" lon="4.35"/><node id="2" lat="52.0" lon="4.353"/>
 <way id="10"><nd ref="1"/><nd ref="2"/><tag k="highway" v="residential"/><tag k="width" v="2"/></way>
 <way id="11"><nd ref="1"/><nd ref="2"/><tag k="highway" v="residential"/><tag k="width" v="5.4"/></way>
 <way id="12"><nd ref="1"/><nd ref="2"/><tag k="highway" v="living_street"/><tag k="oneway" v="yes"/><tag k="width" v="1.5 m"/></way>
 <way id="13"><nd ref="1"/><nd ref="2"/><tag k="highway" v="tertiary"/><tag k="lanes" v="2"/><tag k="width" v="5"/></way>
 <way id="14"><nd ref="1"/><nd ref="2"/><tag k="highway" v="residential"/><tag k="width" v="narrow"/></way>
 <way id="15"><nd ref="1"/><nd ref="2"/><tag k="building" v="yes"/><tag k="width" v="1"/></way>
</osm>
"""


def _widths(path):
    return {w.get("id"): {t.get("k"): t.get("v") for t in w.findall("tag")}.get("width")
            for w in ET.parse(path).getroot().iter("way")}


def test_widths_below_the_lane_floor_are_raised(tmp_path):
    src, dst = tmp_path / "map.osm", tmp_path / "map_w.osm"
    src.write_text(OSM)
    assert mapbuild.floor_osm_widths(src, dst, 3.2) == 3
    w = _widths(dst)
    assert w["10"] == "4.50"           # two-way residential: 2 x 2.25 m
    assert w["11"] == "5.4"            # wide enough: kept (2 x 2.7 m)
    assert w["12"] == "2.25"           # one-way living street: one 2.25 m lane
    assert w["13"] == "6.40"           # a through road keeps map.lane_width per lane
    assert w["14"] == "narrow" and w["15"] == "1"


def test_nothing_to_raise_writes_nothing(tmp_path):
    src, dst = tmp_path / "map.osm", tmp_path / "map_w.osm"
    src.write_text(OSM.replace('k="width" v="2"', 'k="width" v="6"').replace('v="1.5 m"', 'v="3"')
                   .replace('k="width" v="5"', 'k="width" v="7"'))
    assert mapbuild.floor_osm_widths(src, dst, 3.2) == 0 and not dst.exists()
