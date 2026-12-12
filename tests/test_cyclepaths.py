"""coupledcarla/cyclepaths.py: cycle and walk surfaces of a map for point queries (shapely)."""
import json

import pytest

shapely = pytest.importorskip("shapely")
from shapely.geometry import box  # noqa: E402

from coupledcarla import cyclepaths as cy  # noqa: E402


def test_on_cycle_margin_and_push():
    s = cy.Surfaces([box(0, 0, 10, 2)])
    assert s and s.on_cycle(5, 1) and s.on_cycle(5, 2.3) and not s.on_cycle(5, 2.5)
    assert s.push(5, 1, 0, 1) == pytest.approx((5, 2.5))                 # first point > margin off the path
    assert s.push(5, 1, 0, 1, ok=lambda x, y: y > 3.1) == pytest.approx((5, 3.25))     # vetoed points skipped
    assert s.push(5, 1, 0, 1, ok=lambda x, y: False) is None
    w = cy.Surfaces([box(0, 0, 10, 2)], [box(0, 3, 10, 5)])
    assert w.push(5, 1, 0, 1) == pytest.approx((5, 3.0))                 # onto the footway
    assert not cy.Surfaces([])


def test_bgt_surfaces_and_bike_lanes(tmp_path):
    bgt = {"surfaces": [{"c": "wegdeel", "f": "fietspad", "r": [[[0, 0], [1, 0], [1, 1], [0, 1], [0, 0]]]},
                        {"c": "wegdeel", "f": "voetpad", "r": [[[2, 0], [3, 0], [3, 1], [2, 1], [2, 0]]]},
                        {"c": "wegdeel", "f": "rijbaan lokale weg", "r": [[[4, 0], [5, 0], [5, 1], [4, 1]]]}]}
    p = tmp_path / "bgt.json"
    p.write_text(json.dumps(bgt))
    cyc = cy.bgt_surfaces(p, lambda lon, lat: (lon * 10, lat * 10), cy.BGT_CYCLE)
    walk = cy.bgt_surfaces(p, lambda lon, lat: (lon * 10, lat * 10), cy.BGT_WALK)
    assert len(cyc) == 1 and len(walk) == 1 and cyc[0].area == pytest.approx(100)
    net = tmp_path / "map.net.xml"
    net.write_text('<net><location netOffset="10.00,20.00"/>'
                   '<edge id="e"><lane id="e_0" index="0" allow="bicycle" width="1.5" shape="10,20 30,20"/>'
                   '<lane id="e_1" index="1" shape="10,23 30,23"/></edge></net>')
    lanes = cy.bike_lanes(net, cy.net_offset(net))
    assert lanes == [([(0.0, 0.0), (20.0, 0.0)], 1.5)]          # only the bike lane, in geo x, y
