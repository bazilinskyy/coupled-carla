"""Pedestrian heads at the signalised crossings: both ends, on the kerb, facing across (pedsignals.crossing_heads);
the bar and pedestrian pictograms and head meshes (no CARLA, no SUMO)."""
import json
import math
from pathlib import Path

import pytest

from coupledcarla import pedsignals, signalfaces as sf

ROOT = Path(__file__).resolve().parent.parent


def _road(x, y):
    return abs(y) <= 3.5 and -100 <= x <= 100          # a two-lane road along x


CROSSING = [(48.0, -4.0), (52.0, -4.0), (52.0, 4.0), (48.0, 4.0)]


def test_heads_at_both_ends_facing_across():
    links = [("tl1", 0, (47.0, -1.75), (1.0, 0.0)), ("tl1", 1, (53.0, 1.75), (-1.0, 0.0))]
    heads = pedsignals.crossing_heads([CROSSING], links, _road)
    assert len(heads) == 2
    for x, y, yaw, ctl in heads:
        # beside the crosswalk (not in the walkers' landing), on its approach's side (the stop line at x 47)
        assert x == pytest.approx(48.0 - pedsignals.ASIDE_M)
        assert 3.5 < abs(y) <= 3.5 + 0.25 + pedsignals.HEAD_BEYOND_M + 1e-6
        assert not _road(x, y)                                         # on the kerb, not the road
        # lenses face away from the travel yaw: back across the road, towards the people at the other end
        face = (-math.cos(math.radians(yaw)), -math.sin(math.radians(yaw)))
        assert face[1] * y < 0 and abs(face[0]) < 1e-9
        assert ctl == [("tl1", 0), ("tl1", 1)]


def test_a_head_on_a_cycle_path_moves_past_it():
    """A cycle path the OpenDRIVE lacks (the BGT fietspad) right beyond the south kerb: the head there stands past
    it, on the footway, not on the red asphalt; the north head stays at its kerb."""
    links = [("tl1", 0, (47.0, -1.75), (1.0, 0.0)), ("tl1", 1, (53.0, 1.75), (-1.0, 0.0))]

    def on_cycle(x, y):
        return 3.5 < y <= 6.0
    heads = pedsignals.crossing_heads([CROSSING], links, _road, on_cycle=on_cycle)
    assert len(heads) == 2
    south = [h for h in heads if h[1] > 0][0]
    north = [h for h in heads if h[1] < 0][0]
    assert not on_cycle(south[0], south[1]) and 6.0 < south[1] < 6.0 + 2 * pedsignals.ASIDE_M + 0.3
    assert -3.5 - 0.25 - pedsignals.HEAD_BEYOND_M - 1e-6 <= north[1] < -3.5


def _junction(x, y):
    """A main road along x (|y| <= 3.5) and a one-lane side street running south from it (y > 0, 0 <= x <= 3.5)."""
    return (abs(y) <= 3.5 and -100 <= x <= 100) or (0.0 <= x <= 3.5 and 0 <= y <= 60)


def test_side_street_crossing_heads_stand_at_its_own_kerbs():
    """The crosswalk across a side street's mouth (Shibuya, 2026-12-12): the nearest stop line is the main road's,
    whose lane runs along the crosswalk's line. Its heads stand at the side street's two kerbs, beside the zebra,
    facing across it, not 6-20 m down the street or across the main road facing along it."""
    zebra = [(0.0, 5.0), (3.5, 5.0), (3.5, 9.0), (0.0, 9.0)]       # 3.5 m across the street, 4 m along it
    links = [("tl1", 0, (-2.0, 1.75), (1.0, 0.0)),                     # the main road's stop line, 5 m away
             ("tl1", 1, (1.75, 12.0), (0.0, -1.0))]                    # the side street's own, northbound
    heads = pedsignals.crossing_heads([zebra], links, _junction)
    assert len(heads) == 2
    xs = sorted(round(h[0], 2) for h in heads)
    assert xs[0] < 0.0 < 3.5 < xs[1] and xs[1] - xs[0] < 3.5 + 2 * (0.25 + pedsignals.HEAD_BEYOND_M) + 0.01
    for x, y, yaw, ctl in heads:
        assert 5.0 - 1.0 < y < 9.0 + 1.0 and not _junction(x, y)       # at the zebra's ends, on the kerb
        face = (-math.cos(math.radians(yaw)), -math.sin(math.radians(yaw)))
        assert abs(face[1]) < 1e-9 and face[0] * (x - 1.75) < 0         # across the street, towards the other end
        assert ctl == [("tl1", 1)]


def test_an_end_without_a_kerb_near_the_crosswalk_gets_no_head():
    """A crosswalk whose one end runs on into a wide paved area (a junction box) gets no head there: none stands
    END_SLACK_M or more past the crosswalk's end."""
    def road(x, y):
        return abs(y) <= 3.5 and -100 <= x <= 100 or (40 <= x <= 60 and -30 <= y <= 0)
    links = [("tl1", 0, (47.0, -1.75), (1.0, 0.0))]
    heads = pedsignals.crossing_heads([CROSSING], links, road)
    assert len(heads) == 1 and heads[0][1] > 3.5


def test_unsignalised_crossings_get_none():
    assert pedsignals.crossing_heads([CROSSING], [], _road) == []
    far = [("tl1", 0, (10.0, -1.75), (1.0, 0.0))]                        # its stop line 40 m away
    assert pedsignals.crossing_heads([CROSSING], far, _road) == []
    side = [("tl1", 0, (50.0, -10.0), (0.0, 1.0))]                       # a stream along the crossing's line
    heads = pedsignals.crossing_heads([CROSSING], side, _road)
    assert heads == []                      # its own lane runs along the crossing, so it does not control it


def test_overlapping_crosswalks_share_heads():
    links = [("tl1", 0, (47.0, -1.75), (1.0, 0.0))]
    twice = [CROSSING, [(x + 0.3, y) for x, y in CROSSING]]
    assert len(pedsignals.crossing_heads(twice, links, _road)) == 2


def test_bar_signal_pictograms():
    assert sf.faces_for("bus", 3) == ["bar_stop", "bar_dot", "bar_go"]
    st = sf.covered(sf.pictogram_lines((0, 0, 0), 0.0, 0.2, "bar_stop"), (0, 0, 0), 0.0, 0.002)
    go = sf.covered(sf.pictogram_lines((0, 0, 0), 0.0, 0.2, "bar_go"), (0, 0, 0), 0.0, 0.002)
    width = lambda cells, k: max(c[k] for c in cells) - min(c[k] for c in cells)   # noqa: E731
    assert width(st, 0) > 2 * width(st, 1) and width(go, 1) > 2 * width(go, 0)      # horizontal, vertical bar


def test_pedestrian_and_bus_head_meshes():
    meshes = json.loads((ROOT / "coupledcarla" / "data" / "street_props.json").read_text())["meshes"]
    by = {(v["region"], v["role"]): v for v in meshes.values()}
    for region in ("NL", "UK", "JP", "Any"):
        ped = by[(region, "signal_ped")]
        assert ped["faces"] == ["ped_stand", "ped_walk"] and len(ped["lenses"]) == 2, region
        assert (region, "signal_pole") in by, region
    bus = by[("NL", "signal_bus")]
    assert bus["faces"] == ["bar_stop", "bar_dot", "bar_go"] and set(bus["slots"]) >= {"LensWhite", "SignalBlack"}
