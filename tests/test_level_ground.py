"""geo.level_ground / pick_ground: the ground under a point is the level's own surface found by a vertical ray (one
surface: that one; a bridge: the one nearest the lane height), on a map far above sea level too; and no code asks
CARLA for the nearest lane at z = 0 any more (realism pilot round 41b: 21 of SalamancaPlaza's 39 street cameras
stood 2-9 m under the level's ground, placed on a lower street that a lookup at z = 0 returned)."""
import math
import re
import sys
import types
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent


@pytest.fixture
def fake_carla(monkeypatch):
    m = types.ModuleType("carla")

    class Location:
        def __init__(self, x=0.0, y=0.0, z=0.0):
            self.x, self.y, self.z = x, y, z

    m.Location = Location
    m.LaneType = types.SimpleNamespace(Driving=1, Any=-1, Sidewalk=2)
    monkeypatch.setitem(sys.modules, "carla", m)
    return m


class Hillside:
    """Salamanca-like: the street at the point is at 793 m (lane 1 m away in plan); a lower street at 788 m runs 60 m
    away. CARLA measures the lookup distance in 3D, so asked at z = 0 it returns the lower street."""

    def __init__(self, carla):
        self.carla = carla
        self.lanes = [("near", 1.0, 793.0), ("far", 60.0, 788.0)]

    def get_waypoint(self, loc, project_to_road=True, lane_type=None):
        name, d, z = min(self.lanes, key=lambda l: math.hypot(l[1], l[2] - loc.z))
        return types.SimpleNamespace(name=name, transform=types.SimpleNamespace(
            location=self.carla.Location(loc.x + d, loc.y, z)))


def hit(carla, z, label):
    return types.SimpleNamespace(location=carla.Location(0.0, 0.0, z), label=f"CityObjectLabel.{label}")


def test_pick_ground_layers():
    from coupledcarla.geo import pick_ground
    assert pick_ground([], 10.0) is None
    assert pick_ground([(20.0, "buildings"), (12.0, "vegetation"), (5.0, "car")], 10.0) is None
    # road and its kerb (15 cm) are one surface, at its top; one surface wins however far from the lane height
    assert pick_ground([(793.0, "roads"), (793.15, "sidewalks")], 788.0) == pytest.approx(793.15)
    # a roof and a tree over the street are not ground
    assert pick_ground([(812.0, "buildings"), (800.0, "vegetation"), (793.2, "terrain")], 788.0) == 793.2
    # an expressway deck over a street: the surface nearest the lane height
    deck = [(39.6, "roads"), (25.4, "roads"), (25.55, "sidewalks")]
    assert pick_ground(deck, 26.0) == pytest.approx(25.55)
    assert pick_ground(deck, 39.0) == pytest.approx(39.6)


def test_hit_label():
    from coupledcarla.geo import hit_label
    assert hit_label(types.SimpleNamespace(label="CityObjectLabel.Sidewalks")) == "sidewalks"
    assert hit_label(types.SimpleNamespace(label="Roads")) == "roads"


def test_level_ground_on_a_hillside(fake_carla):
    from coupledcarla.geo import level_ground
    cmap = Hillside(fake_carla)
    assert cmap.get_waypoint(fake_carla.Location(0, 0, 0)).name == "far"      # the old lookup's answer

    class World:
        def __init__(self):
            self.rays = []

        def cast_ray(self, a, b):
            self.rays.append((a.z, b.z))
            return [hit(fake_carla, 812.0, "Buildings"), hit(fake_carla, 793.3, "Ground"),
                    hit(fake_carla, 793.15, "Sidewalks")]
    w = World()
    z, src, lane = level_ground(w, cmap, 0.0, 0.0)
    assert (src, lane) == ("ray", 793.0) and z == pytest.approx(793.3)
    top, bottom = w.rays[0]
    assert top > 793.0 + 20 and bottom < 793.0 - 20        # the ray spans the lane height both ways

    class OldWorld:        # no cast_ray: ground_projection under the (right) lane height
        def ground_projection(self, loc, dist):
            assert loc.z == pytest.approx(794.5)
            return types.SimpleNamespace(location=fake_carla.Location(loc.x, loc.y, 793.1))
    assert level_ground(OldWorld(), cmap, 0.0, 0.0) == (pytest.approx(793.1), "projection", 793.0)

    class Streaming:       # nothing streamed in yet: the lane height, never the lower street's
        def cast_ray(self, a, b):
            return []

        def ground_projection(self, loc, dist):
            return None
    assert level_ground(Streaming(), cmap, 0.0, 0.0) == (793.0, "lane", 793.0)


ZLESS = re.compile(r"get_waypoint\(\s*(?:carla|c)\.Location\(\s*(?:x=)?[^,()]+,\s*(?:y=)?[^,()]+?"
                   r"(?:,\s*0(?:\.0)?)?\s*\)\s*,\s*project_to_road=True")


def test_no_lane_lookup_at_sea_level():
    """Every nearest-lane lookup from a plan position goes through geo.nearest_waypoint (at the road's height)."""
    bad = []
    for folder in ("coupledcarla", "tools"):
        for f in sorted((ROOT / folder).rglob("*.py")):
            text = f.read_text(encoding="utf-8", errors="replace")
            for m in ZLESS.finditer(text):
                bad.append(f"{f.relative_to(ROOT)}:{text[:m.start()].count(chr(10)) + 1}")
    assert not bad, "lane lookups at z = 0 (use geo.nearest_waypoint): " + ", ".join(bad)


def test_pattern_catches_the_old_forms():
    for src in ("cmap.get_waypoint(carla.Location(x=x, y=y), project_to_road=True)",
                "self.cmap.get_waypoint(carla.Location(x=x, y=y), project_to_road=True, lane_type=carla.LaneType.Any)",
                "cmap.get_waypoint(carla.Location(x=x, y=-y), project_to_road=True,\n lane_type=LT.Sidewalk)",
                "cmap.get_waypoint(carla.Location(x, y, 0.0), project_to_road=True)",
                "self.cmap.get_waypoint(c.Location(x=x, y=y), project_to_road=True, lane_type=c.LaneType.Driving)"):
        assert ZLESS.search(src), src
    for src in ("cmap.get_waypoint(carla.Location(x=x, y=y, z=z0), project_to_road=True)",
                "cmap.get_waypoint(loc, project_to_road=True)",
                "cmap.get_waypoint(carla.Location(x=x, y=y), project_to_road=False, lane_type=t)"):
        assert not ZLESS.search(src), src


class Poles:
    """A level with round fixtures [(x, y, radius, label)]: a horizontal ray hits one where it enters it (a ray that
    starts inside a mesh misses it, as CARLA's does)."""

    def __init__(self, carla, poles):
        self.carla, self.poles = carla, poles

    def cast_ray(self, a, b):
        out = []
        dx, dy = b.x - a.x, b.y - a.y
        n2 = dx * dx + dy * dy
        for px, py, r, label in self.poles:
            if (a.x - px) ** 2 + (a.y - py) ** 2 <= r * r:
                continue
            t = max(0.0, min(1.0, ((px - a.x) * dx + (py - a.y) * dy) / n2))
            if math.hypot(a.x + dx * t - px, a.y + dy * t - py) <= r:
                out.append(types.SimpleNamespace(location=self.carla.Location(a.x + dx * t, a.y + dy * t, a.z),
                                                 label=f"CityObjectLabel.{label}"))
        return out


def test_a_fixture_within_reach_of_a_spot_is_found(fake_carla):
    """A waiting spot 0.24 m from a traffic light's pole (twin_shibuya 2026-12-17: the walker queued there stood
    against it through the whole walk) is not clear; poles out of reach, the ground, people and cars do not count."""
    from coupledcarla.geo import prop_near

    def near(*poles, x=0.0, y=0.0):
        return prop_near(Poles(fake_carla, list(poles)), x, y, 15.2, 0.45)
    assert near((0.0, -0.34, 0.1, "TrafficLight"))                   # the Shibuya spot: its surface 0.24 m away
    assert near((0.0, 0.0, 0.1, "Poles"))                            # right under the spot
    a = math.radians(10.0)                                           # between two of the rays
    assert near((0.4 * math.cos(a), 0.4 * math.sin(a), 0.08, "TrafficSigns"))
    assert near((0.42, 0.0, 0.1, "Static"))                          # one ray starts inside it: the other side's finds it
    assert near((10.3, 4.0, 0.1, "Poles"), x=10.0, y=4.0)
    assert not near((0.0, -0.6, 0.1, "TrafficLight"))                # out of reach
    assert not near()
    for label in ("Pedestrians", "Car", "Bus", "Sidewalks", "Roads", "Terrain"):
        assert not near((0.2, 0.0, 0.15, label)), label
    assert not prop_near(types.SimpleNamespace(), 0.0, 0.0, 15.2, 0.45)     # no cast_ray: nothing found


class Shapes(Poles):
    """Poles plus axis-aligned boxes [(x0, y0, x1, y1, label)] (a facade): a ray hits each where it enters it."""

    def __init__(self, carla, poles, boxes=()):
        super().__init__(carla, poles)
        self.boxes = list(boxes)

    def cast_ray(self, a, b):
        out = super().cast_ray(a, b)
        for x0, y0, x1, y1, label in self.boxes:
            if x0 <= a.x <= x1 and y0 <= a.y <= y1:
                continue
            for k in range(1, 401):              # march along the ray: the entry point
                t = k / 400.0
                x, y = a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t
                if x0 <= x <= x1 and y0 <= y <= y1:
                    out.append(types.SimpleNamespace(location=self.carla.Location(x, y, a.z),
                                                     label=f"CityObjectLabel.{label}"))
                    break
        return out


def test_fixtures_finds_poles_and_leaves_facades_out(fake_carla):
    """The poles at Shibuya's corners that walkers walked into (twin_shibuya 2026-12-17) are found as small discs;
    a facade is no fixture (the walls keep walkers off it); people and cars are not either."""
    from coupledcarla.geo import fixtures
    world = Shapes(fake_carla, [(17.4, -13.9, 0.12, "TrafficLight"), (10.6, 14.45, 0.1, "Poles"),
                                (3.0, 3.0, 0.3, "Pedestrians"), (-4.0, 6.0, 0.25, "Vegetation")],
                   [(-10.0, 10.0, 10.0, 14.0, "Buildings")])
    got = sorted(fixtures(world, -12.0, -16.0, 20.0, 16.0, 15.2))
    assert len(got) == 3, got
    for (x, y, r), (ex, ey, er) in zip(got, sorted([(-4.0, 6.0, 0.25), (10.6, 14.45, 0.1), (17.4, -13.9, 0.12)])):
        assert x == pytest.approx(ex, abs=0.06) and y == pytest.approx(ey, abs=0.06)
        assert er - 0.02 <= r <= er + 0.15
    assert fixtures(types.SimpleNamespace(), 0.0, 0.0, 5.0, 5.0, 15.2) == []


class Pit:
    """A pavement at 15.26 with a sunken patch of terrain at 14.76 for x < 0 (Shibuya's S corner, 2026-12-17), a
    hole with no ground at all in the box (x0, y0, x1, y1) and a kerb (road 0.13 m lower) for y > 5; vertical rays
    only, each hit labelled as CARLA would."""

    def __init__(self, carla, hole=(20.0, 20.0, 21.0, 21.0), planter=(30.0, 30.0, 31.0, 31.0)):
        self.carla, self.hole, self.planter = carla, hole, planter

    def cast_ray(self, a, b):
        x, y = a.x, a.y
        if self.hole[0] <= x <= self.hole[2] and self.hole[1] <= y <= self.hole[3]:
            return []
        if self.planter[0] <= x <= self.planter[2] and self.planter[1] <= y <= self.planter[3]:
            z, label = 15.86, "Terrain"                   # a raised planter, 0.6 m over the pavement
        elif x < 0.0:
            z, label = 14.76, "Terrain"
        elif y > 5.0:
            z, label = 15.13, "Roads"
        else:
            z, label = 15.26, "Sidewalks"
        hits = [(17.1, "None"), (z, label), (z - 0.4, "Terrain")]
        return [types.SimpleNamespace(location=self.carla.Location(x, y, hz), label=f"CityObjectLabel.{lb}")
                for hz, lb in hits if min(a.z, b.z) <= hz <= max(a.z, b.z)]


def test_drops_finds_the_edge_of_a_sunken_patch_and_not_a_kerb(fake_carla):
    """The low side of the 0.5 m fall off Shibuya's S corner pavement (twin_shibuya 2026-12-17: a walker stepped into
    the sunken patch and pushed 7 s against its side) is found along its edge; a 0.13 m kerb is no fall; a hole
    with no ground is one."""
    from coupledcarla.geo import DROP_STEP_M, drops
    world = Pit(fake_carla)
    got = drops(world, [(1.0, 0.0)], 15.26, around=2.0)
    assert got
    assert all(-DROP_STEP_M - 1e-6 <= x < 0.0 for x, y in got)       # the row just inside the patch
    assert {round(y, 2) for x, y in got} >= {round(-1.0 + 0.25 * k, 2) for k in range(9)}
    assert drops(world, [(2.5, 5.0)], 15.26, around=1.5) == []        # across the kerb: no fall
    holed = drops(Pit(fake_carla, hole=(2.0, -0.5, 2.6, 0.5)), [(3.0, 0.0)], 15.26, around=1.5)
    assert holed and all(2.0 - 1e-6 <= x <= 2.6 + 1e-6 for x, y in holed)
    # the pavement round a raised planter (the W corner, 2026-12-18) is no fall
    assert drops(Pit(fake_carla, planter=(3.0, -0.5, 3.6, 0.5)), [(2.5, 0.0), (4.2, 0.0)], 15.26, around=1.2) == []
    assert drops(types.SimpleNamespace(), [(0.0, 0.0)], 15.2) == []
    assert drops(world, [], 15.2) == []


def test_a_waiting_spot_at_the_edge_of_a_fall_is_found(fake_carla):
    from coupledcarla.geo import drop_near
    world = Pit(fake_carla)
    assert drop_near(world, 0.3, 0.0, 15.26, 0.5)            # 0.3 m from the edge
    assert not drop_near(world, 0.8, 0.0, 15.26, 0.5)
    assert not drop_near(world, 2.0, 5.2, 15.13, 0.5)        # on the road beside the kerb (the pavement is higher)
    assert not drop_near(types.SimpleNamespace(), 0.0, 0.0, 15.2, 0.5)
