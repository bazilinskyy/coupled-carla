# Street furniture that looks like the place (CARLA 1.0)

The props, paving, pavements, street life and signs that a map gets with the CoupledCarla content. An overview is in the [README](../README.md#street-furniture-that-looks-like-the-place-carla-10).

- [Lamp posts, benches, bike stands, red cycle paths and paving](#lamp-posts-benches-bike-stands-red-cycle-paths-and-paving)
- [Pavements, kerbs, paths and bus shelters](#pavements-kerbs-paths-and-bus-shelters)
- [Street life: street works, terraces, bins and other things on the pavement](#street-life-street-works-terraces-bins-and-other-things-on-the-pavement)
- [Big screens and shop signs: what is real and what is made up](#big-screens-and-shop-signs-what-is-real-and-what-is-made-up)

## Lamp posts, benches, bike stands, red cycle paths and paving

With the CoupledCarla content cooked into the server (`/Game/CoupledCarla/Street`, made by `tools/street_props.py`
and `tools/ue_street_props.py`), the scenery uses a country's own props instead of CARLA's generic ones. In the
Netherlands, lamp posts follow the street-light register's mast type and height (Eindhoven: 4 m post-top lamps, 6 m
top-LED masts, 9 and 12 m arms, double arms, cast-iron lanterns). The scenery also places "Model Eindhoven" benches
and bins in the register's colours (places with their own furniture use theirs, `coupledcarla/data/furniture_areas.json`:
the TU/e campus's anthracite post bins), flagpoles where OSM maps them, steel bollards (Amsterdammertjes in
Amsterdam), rows of bike stands by capacity (the BGT's bike stands where the municipality registered them: a stand
in a row of them, as Eindhoven's centre registers each hoop, is one hoop at its own spot turned along its row;
`bgt.row_yaws`), shark-teeth give-way lines at the NDW register's B6 signs (on the lane of the traffic the sign
faces, a cycle path's too, provenance `register`/`ndw_b6`) and at OSM's `highway=give_way` nodes (`inferred`), red asphalt on BGT cycle paths and cycle lanes (following their shape: a bend, fork or crossing piece over a verge
is cut into straight bits with narrower strips side by side, and on a cycle lane's bend the strips narrow until they
follow it within 8 degrees; round 3: one 3 x 18 m strip lay as a wedge across the verge at the Nachtegaallaan
zebra; scenery feature `red_cycle_shape` re-lays them on a generated Dutch map's older scenery.json before its next
trial; provenance `register`/`bgt_fietspad` and `inferred`/`cycle_lane`), and grey concrete pavers
on BGT open paving. **Red cycle paths are part of the road surface wherever the level can have them there**
(2026-11-29; the overlay strips lay as big flat slabs at wrong angles across the carriageway of the Eindhoven twin
and, from a drone, as a jagged staircase): a twin baked with carla-digitaltwins `tools/cycle_paths.py` has its BGT
cycle paths and OpenDRIVE biking lanes cut into its own surface meshes, flush, and its OpenDRIVE says
`twinPaving ... red_asphalt`; the scenery then lays no strips (at build time, and at spawn time for a scenery.json
built before the re-bake: `scenery.red_in_surface` reads the server's OpenDRIVE). Generated maps get
`<material surface="red_asphalt">` on their Dutch biking lanes with `map.red_cycle_surface: true` (off until the
server's content has `MI_Surface_red_asphalt`, `tools/ue_paving.py`). Elsewhere the strips stay as a fallback, now
turned with each piece of a path, at most 3 m wide and only where they lie within it. Each strip has the
road's slope, shorter ones where the road bends (`streetlook.lay_red`, 2026-12-24: they lay level, and on
`eindhoven_centre` 48 % of the red was under the road, seen as grey rectangles across Vestdijk's cycle track. Where the
road is the top surface, red now shows at 98 % of the path, 60 % before), and markings, leaves and puddles are lifted onto the red at spawn (`streetlook.over_red`). Each
is as wide as the path or the road's own cycle lane is there, with smaller ones at bends, forks and ends (path without
red on `eindhoven_centre`: 4.6 % before, 0.6 % now; red past the paths' edges: 4,600 m2 before, 2,000 m2 now).
On a generated map the red lies only where the map has a road surface (2026-12-26, `red_cycle_shape` 3): the register's
path takes its own way round corners and islands, over the generated map's grass, and lay there as loose rectangles
with a dark gap under their edges. The map's own cycle lane within 2.5 m of the path is red instead, and a strip that
sticks out over the grass gives way to smaller ones, down to 0.3 m wide, with no corner more than 0.12 m over it.
The strips lie along the map's cycle lane under them, so that a path's edges and its end at a side road are straight. On
`eindhoven_centre` 13,234 of 115,833 m2 of red lay beside the roads before, 288 of 113,330 m2 now; strips with a corner
more than 0.15 m over the grass 5,683 before, 11 now; cycle lanes without red 5.9 % before, 3.7 % now (28,555 strips,
20,463 before). Red that runs into a carriageway and stops there ends at its edge: the register's path ends at the real
kerb, a metre or two into the generated street. Where a cycle lane crosses a carriageway beside a registered path, the
register alone says whether the crossing is red. Pieces of red that stop on the asphalt: 145 (708 m2) before, 89 (385 m2)
now; the rest are mostly cycle lanes of the map that end there themselves.
Lamp posts and trees that a register puts on a cycle path or its edge move to 0.35 m beside it, 1 m at most and never
onto a carriageway, a walking line or into a building; those without such a spot stay and are named in the log (`trackside.py`, scenery feature `poles_off_cycle_paths`, once per map:
113 moved on `eindhoven_centre`, median 0.3 m, 13 stayed). **Asphalt kinds on generated maps' carriageways (opt-in, `map.asphalt_surfaces: true`)** (CARLA 1.0,
2026-12-12, realism round 77; Pavlo: the road "has no real texture"). Off by default: in round r77ga against r77gb
(the same views without it) the material came out pale, glossy and too smooth next to CARLA's own Town15 asphalt
(cracks, grit), its repair patches pale blotches; it needs a matt roughness and darker patches before it is turned
on. With it on, each driving, parking and bidirectional lane without one gets `<material surface="asphalt">`,
`asphalt_porous` (Dutch roads from secondary up: ZOAB, darker and open) or `asphalt_worn` (living streets,
service roads, tracks, and OSM `smoothness` bad or worse) from its OSM road class and country (`road_surfaces.asphalt_style`;
the lanes' roads from `map.osm` and `geo.net.xml`, cached in `road_styles.json`), when the world is loaded (the
server's OpenDRIVE text; maps need no rebuild) and in new maps'
`map.xodr` at build time. Clinker and setts stay where OSM or the BGT say so. The materials are
`tools/ue_asphalt.py`'s (`/Game/CoupledCarla/Paving/M_CoupledAsphalt`, `MI_Surface_asphalt{,_porous,_worn}`:
ambientCG Asphalt031, CC0, in world space with two samples mixed by a 61 m macro noise, repair patches, two wheel
tracks per lane from the lane's own UV (CARLA's lane meshes run 0..3 across), an oil band between them, and rain
from CARLA's weather parameters darkening it and making it glossy). A server without them draws the default grey,
as before; CARLA 0.9.16 has no surface materials. Twins keep their own road meshes. The UK and Japan get their own lamp columns, and the UK cast litter bins. Everywhere there are
cracks, repair patches, potholes (more where OSM tags a bad smoothness), oil spots in parking, autumn leaves under
deciduous trees, and AC units and bulkheads on flat measured roofs of baked twins. OSM give-way and speed signs in
Vienna-convention countries show the Dutch faces (the same design). **Grass blades on the verges** (CARLA 1.0,
2026-12-13, realism round 78; Pavlo: the lawn is "a flat green carpet" up close): `tools/street_props.py` makes
2 x 2 m grass mats of single blades (`SM_CC_Any_GrassMat_T`, a green lawn of 5-11 cm, and `_D`, a dry-summer one of
4-10 cm with straw and olive blades; 2,500 blades per m2, 30,000 triangles, Nanite), and `streetlook.grass_mats`
lays them on the green ground squares within 8 m of a carriageway, off every lane and pavement (the dry mat where the
map lies in a dry-summer or arid climate). They load only within the scenery's `near_radius_m` (80 m), so their
cost stays bounded however much verge a map has; built maps get them before their next trial (scenery feature
`grass_blades`), each mat moved onto the map's own grass piece under it at its height and left out where that
ground is paving (`sceneryfeatures.fit_grass`: the offline rebuild's green squares need not be the old file's). **Road markings from the map's own traffic data**
(2026-12-12, `coupledcarla/roadmarks.py`; Pavlo on eindhoven_rush_hour: "no road marking make things look not
realistic"): a **stop line** across every lane that waits at a signal or a stop sign in SUMO's net, at the lane's own
stop position (`stoplines.py`'s, so the paint is where SUMO's cars stop), and **lane arrows** on approaches of two lanes
or more, from OSM's `turn:lanes` where the way has them (`none` = no arrow; cached in `real/osm_lanes.json` for twins,
`map.osm` for generated maps), else at signals from the lanes' SUMO connections; one arrow before the stop line and a
second further back where the lane is long enough. Depth and lengths follow each country's rules (`roadmarks.STYLES`:
RVV/CROW in the Netherlands 0.30 m stop lines, Germany's RMS 0.50 m, Japan 0.45 m, MUTCD's 0.6 m stop lines and 2.5 m
arrows in the US, approximate). **Maps generated from OSM also get their painted crossings**: OSM zebras become
OpenDRIVE crosswalk objects in the text CARLA generates the world from (CARLA 1.0's generator paints their bars, one
object across every carriageway of the street), signalised Dutch, German and British crossings two rows of blocks or
dashes as OSM's `crossing:markings` or the country's default says. Provenance `inferred`: `sumo_signals`,
`osm_turn_lanes`, `lane_connections`, `osm_crossing`. Built maps get them before their next trial (scenery feature
`road_markings`). Every OSM zebra whose street is in the map gets its object (2026-12-13, ehmi77's Nachtegaallaan
zebra had none): on a one-lane street or a cycle path too (down to 1.6 m across: on netconvert's 1 m cycle lanes CARLA drew a single bar that read as a lane dash, round 3), on a busway, at the road's end in the
junction's mouth (the whole crossing kept on the road) or on the junction road when the node lies inside a wide
junction, and on whichever way through the node a road of the map runs along; as wide along the road as mapped
(`crossing:width`, else the country's zebra width: 4 m in the Netherlands, BABW), its bars across the road in CARLA
1.0's mesh. A zebra gets no stop line and, in the Netherlands, no haaientanden (the BABW has neither for a zebrapad,
used on 30 and 50 km/h streets; haaientanden mean B6, give way at a junction, and come from OSM `give_way` and NDW B6
signs as before). Zebras with crosswalk objects before / after (2026-12-13; the rest lie on streets the map build
prunes or has no road within 8 m of): eindhoven_centre 20 / 32 of 46 (all 32 whose carriageway is in the map),
tokyo_shibuya 220 / 336 of 407, lyon 215 / 515 of 639, new_york_midtown 334 / 491 of 605, chernihiv 115 / 153 of 243,
kigali 12 / 22 of 27 (`crosswalk_objects(..., why=)` names each skip). Measured (2026-12-12): eindhoven_centre 74 stop
lines, 145 arrows (143 from OSM turn:lanes); EhvCentre twin 118 / 174 (156 OSM); TUeCampus 82 / 139; SalamancaPlaza 123 / 98; ShibuyaCrossing
144 / 113. **How complete they are** (`python tools/marking_audit.py maps/* [--json out.json]`: approach lanes at
signals with a stop line, lanes of multi-lane approaches with an arrow, markings inside a junction, on a cycle lane or
on a zebra, with the three worst places of each). On the eight city twins (2026-12-25, nets rebuilt from their
OpenDRIVE with SUMO 1.20, so near but not equal to the run's): all 1,306 approach lanes at signals have a stop line; arrows
853 → 923 of 990 lanes, the other 67 with no room for one behind the line. An approach netconvert cuts into short edges now gets its arrows,
and a stop line set back further than the last edge follows the street's bends. A cycle lane or track gets a stop line
only where a light controls it, and a zebra no longer reaches onto a separate cycle track beside the street unless OSM
maps a crossing on the track too. Up to 27 markings a twin still lie inside a junction (SUMO's lane ends past the road's
end). The meshes (`SM_CC_Any_StopLine30..60`, `SM_CC_Any_Arrow_*`) need the CARLA 1.0 content; CARLA 0.9.16 cannot
load them. **Lane-mark colours by country** (2026-12-12, rush77's CARLA 1.0 still of eindhoven_centre: a solid
yellow left edge): CARLA 1.0's generator paints every centre-lane mark yellow and netconvert makes that mark the
left edge of each carriageway (each direction is a road of its own), so generated maps got US-style yellow left
edges everywhere. `roadmarks.mark_colours` now names every roadMark's colour in the text CARLA gets: white, and
the line between opposing traffic and a one-way carriageway's left edge yellow only where the country paints it
so (`roadmarks.YELLOW_CENTRE`: the US (MUTCD 3A.05), Canada, Mexico, Brazil, Argentina, Colombia, Norway,
Finland, South Korea; approximate). The Netherlands, Germany, Spain, the UK and Japan stay white (yellow there is
for road works). The server must carry `unreal/patches/MeshFactory_LaneMarkColour.patch` to use the colour
("standard" keeps CARLA's default, so other OpenDRIVE files look as before); a server without it still paints
the left edge yellow. The patch also gives each mark its own colour (2026-12-20). Stock CARLA pushes a colour for
every lane but a mesh only for marked lanes, so after the first lane without marks (eindhoven_centre: 293 of 2012)
the colours slide onto other marks: some edge lines come out yellow and some centre lines white, in different places
on Windows and Linux. The patch header says how to build it: it changes LibCarla, so check that the editor plugin
was relinked. Baked twins take their colours from carla-digitaltwins' country profiles.
**Raised pavements on maps generated from OSM** (2026-12-12, `coupledcarla/pavements.py`; ehmi77: walkers
at the kerb looked sunk, the ground beside a generated road lying 0.15-0.5 m under it): each kerb of a road gets a
CARLA sidewalk lane (drawn 0.1524 m above the road, walkers stand on it in CARLA 1.0) where the map's data say a
pavement runs: the street's OSM `sidewalk=both|left|right` (2.0 m), a footway OSM maps beside the street (the pavement
reaches to its far edge), in the Netherlands the BGT voetpad that starts at the kerb (its width), and at both ends of
every mapped crossing (2026-12-13: a crossing never ends in a verge). A landing is as deep as the crossing plus 0.5 m
each side and joins the nearest walking surface within 8 m, so the crossing's end reads as one with it: the edge of
the next road (the cycle path beside the street), a pavement laid for another kerb (0.3 m over it) or a building's
wall; with nothing to join it is a small kerbed refuge of 1.5 m (round 3: a 2 m slab floated in the grass). **Junction
corners** (round 3): CARLA draws no pavement in a junction, so walkers waiting at a corner stood on the ground under
the road. Where two arms of a junction both have a pavement at their kerb's end, the two are joined round the corner
(the kerb a walker follows: same side, turning towards it, or straight on where a street just continues past a side
road) by a pavement road of its own: a link-less OpenDRIVE road with one sidewalk lane along a cubic curve tangent
to both kerbs, as wide as the two pavements (linear between them), its elevation linear between the two road ends.
A corner that would cover more than 8 % of its area of carriageway or cycle path (a cycle crossing round the corner,
a side road's mouth) or any building or water is left out. Provenance `junction_corner`. Where a cycle path runs beside
the street (the Dutch pavement | cycle path | verge | carriageway), the cycle path's outer side gets the pavement
(from the same evidence and the crossings 2-20 m beside it) and the verge a landing up to the cycle path. It stops 0.15 m
before another road (a footway road, the other carriageway), a building or water, is left out where narrower than
1.2 m, wider than 4.5 m is cut to that, and its edge is smoothed over 15 m. It goes into the text CARLA generates
the world from, not into map.xodr or SUMO's net; scenery standing where a pavement now lies (lamps, trees, signs,
furniture) is lifted onto it at spawn. **Not where nobody walks** (round 3: at Kennedyplein OSM's `sidewalk=right`
laid a strip between the map's road and its cycle path, where the BGT has carriageway and bus lane, and crowd walkers
stood trapped on it while bikes crept behind them): a pavement from OSM's tags or footways that a cycle path or
another carriageway squeezes is a separator, not a pavement, and is left out (any country); in the Netherlands a
pavement from OSM whose middle lies on a BGT surface nobody walks along (carriageway, bus lane, cycle path, parking
bay, rails, verge or island, green, water: `pavements.NOT_WALKED`) is left out too, the real one lying beyond (the
map's road is narrower than the street). The BGT voetpad, crossing landings and corners are laid as before.
**Moved, not dropped** (round 4): such a pavement is laid where the real one runs, the first walkway within 8 m of the
kerb on the same side (`pavements.MOVE_REACH_M`), before another road, a building or water: a BGT voetpad,
voetgangersgebied, woonerf or inrit, else a yard (erf), at its real width (1.2-4.5 m); outside the BGT, or where it
maps no walkway, the OSM footway line there (`highway=footway`, e.g. a `sidewalk=separate` street's sidewalk) at its
`width` tag or 2 m. The moved pavement is a road of its own ("pavement strip": one sidewalk lane along the walkway's
inner edge), so the parking bay or verge between stays ground (BGT bricks or grass, cars in the bays), and it is
joined to the kerb's pavement before and after the bay and to the junction at a road's end by a 2 m kerb extension
across the bay, so walkers can walk on and reach the crossings. Only where nothing walkable lies in reach is it
dropped. Provenance `inferred`; the trial's provenance.json lists its m2 per source
(`pavements`: `osm_sidewalk_tag`, `osm_footway`, `bgt_voetpad`, `crossing_landing`, `junction_corner`, `moved_bgt`,
`moved_osm_footway`, `moved_join`). **Cut where a cycle path runs** (2026-12-24, `pavements.cut_paths`): the path wins,
the pavement gives way. Every planned pavement, corner and moved strip is held against the BGT's cycle paths and the
bike lanes of the map's other roads every 0.25 m; what is left beside or beyond the path at least 0.5 m wide is laid as
pavement strips of its own, the rest not at all (the kerb may stand up to 15 cm over the BGT's outline, never over a lane).

## Pavements, kerbs, paths and bus shelters

**Paved up to the buildings in built-up areas** (2026-12-26, `map.scenery.building_fronts`, on by default; CARLA 1.0).
The lawn between pavement and towers in Midtown Manhattan was CARLA's own terrain: its OpenDRIVE generator lays one
grass mesh over the whole map at the height of the roads, on top of the scenery's paving. Three things change when the
map loads; a built map needs no new build:
1. In a dense street (buildings cover 30 % of the ground within 50 m) a kerb's pavement runs up to the buildings' front
   (at most 12 m; 3.5 m where the front is further away). It stops before a home's front garden and before a park, lawn
   or garden of OSM, and is left out on service roads and living streets. In the Netherlands the BGT says where the
   pavement is.
2. What stays open behind the pavements is paved, or not, by the place (`forecourts.ground_of`): ground the data map
   as green or bare earth stays so, tree pits too; ground the BGT has as paved, pedestrian areas and shopping or
   office land are paved (from 20 % buildings); for the rest the nearest building decides: beside a home (its kind in
   the data, else at most 250 m2 and 10 m high, unless half its neighbours or more are 15 m or higher) it is a garden,
   beside a shop, an office or a tower it is paved (from 30 %). The BGT's `erf` (a private yard) says neither, so
   there the building decides too. Ground nobody maps as paved stays green where the canopy height map
   (`real/canopy.npz`) shows tree crowns over 40 % of it: the yards between Chernihiv's blocks of flats. The paving is
   laid in squares of 10 to 1.25 m (`coupledcarla/forecourts.py`): up to 3 m from the kerbs at the pavement's height,
   or flush with a street that has none, from there to 15 m down to 5 cm over CARLA's own lawn. How high that lies
   `coupledcarla/lawn.py` works out before a server runs (more than 10 m from a road, 99 of 100 points right to 0.04
   to 0.13 m against rays on four maps). None is laid where the ground is steeper than 15 %, and no loose ones in a
   verge. The squares go 8 m under a block of shops or offices, whose models stand back inside their footprints and
   show the ground through their glass; never under a home.
   Everything green is CARLA's own lawn. In a green patch enclosed by paving that is what is seen; where it lies lower
   than the paving a mesh in the same material is put over it, level with the paving (`forecourts.lawn_meshes`,
   `World.spawn_custom_mesh`). The same mesh takes the lawn up to the paving's other edges, 1.25 m wide, not over
   water, and beside a lane only where it stays 2 cm or more under that (`forecourts.over_lanes`): their dark sides stood
   a median 5 to 7 cm high along every open edge, now 2 to 2.5 cm. A server without that call shows CARLA's lawn as it lies.
3. CARLA's terrain is lowered under the middle of the paving, and along its edges where it would come through, there no
   further than that takes (`forecourts.apron`), by the outlines the server already reads for water
   ([`unreal/patches/OpenDriveGenerator_WaterTerrain.patch`](../unreal/patches/OpenDriveGenerator_WaterTerrain.patch)); a
   server built without that patch may show its lawn through it.
   The server never lowers the lawn's points under a road, a pavement or the sheet it fills its junctions with
   (`Map::GenerateJunctionFill`; `lawn.junction_fills` works that out). Where such a point holds the lawn up, the paving
   goes up instead (`forecourts.raised`): at most 4 cm, 1 cm over the lawn, spread at 2.5 cm a metre so that no step
   between two squares grows by 1 cm, and never over the kerb or the lane beside it. What stands there goes up with it.
   All this needs the place of the lawn's grid, which starts at the lowest corner of CARLA's whole road mesh. It is
   worked out from the OpenDRIVE (to 2 cm on four maps, `tests/test_forecourts.py`) and checked after each load with
   up to 400 rays (`pavements.check_lawn`, 0.1 to 0.2 s). Where fewer than 80 % find the lawn within 3 cm of the plan,
   the log says so, and from the next load on this map gets only the dip under the paving's middle: nothing is raised,
   and nothing lowered along edges, by a grid that is not CARLA's.
4. What stands there stands on it (`pavements.lift_for`): street furniture, trees and lamps at the pavement's height at
   that spot, a sign's plates with their post, no grass blades, and the houses beside it. Those stood on the scenery's own
   ground, which lies under CARLA's lawn: of New York's 2,625 houses 1,229
   stood over 1 m deep in it, now 36; eindhoven_centre 348 of 4,853, now 73; Chernihiv 1,278 of 2,187, now 802;
   Burlington 1,173 of 2,713, now 904. Houses with no paving beside them stay as they were.

The plan is worked out at a map's first load, on all cores, and kept in `~/.cache/coupled-carla/pavements` until the
map, its options or this code change. On win5090's WSL that first load took 35 s in Chernihiv (20 s without the
paving), 42 s in Burlington (24 s), 95 s in New York (40 s) and 85 s in eindhoven_centre (28 s), a later load of
eindhoven_centre 14 s. Raising the paving, added after these times were taken, makes a first load 4 to 21 s longer:
on lin5080 the plan alone takes 26 s for Burlington, 26 for Chernihiv, 66 for New York and 97 for eindhoven_centre
(22, 21, 50 and 76 before). Later loads take 2 to 4 s for it, nearly all for the raised lawn. In eindhoven_centre a
frame takes 0.1 to 0.4 ms longer (9.3 to 9.9 ms before, a 1600x900 camera, four views). Known gaps: along roads and at
junctions CARLA's lawn still covers 0.1 to 0.4 % of the paving within 8 m of a lane: 17 m2 in Burlington, 13 in
Chernihiv, 289 in New York and 210 in eindhoven_centre (33, 72, 585 and 1,098 before the paving was raised). More than
3 m2 in a square of 5 m it covers in 9 places in New York and 11 in eindhoven_centre, mostly where 4 cm is not enough
or a kerb is in the way (at most 15.4 m2, up to 24 cm high, in New York at CARLA x, y (1505, -620)). Three quarters of
New York's lies under the junctions' sheet: rays hit that, pictures do not show it, so counts by plain rays miss it.
Further, a corner between a street's
pavement and one beyond a cycle path has no kerb piece, so the paving there lies at the street's height (New York,
CARLA x, y (708.7, -390.1)); the paving's outline runs in steps of 1.25 m along a slanted front; and each square is
flat, so where the ground twists, neighbours meet at the middle of an edge but not at its ends: over 4 cm on 0.1 to
0.3 % of the edges' length on the four maps, over 8 cm on 0 to 6 m of 72 to 320 km, at most 13 cm (Burlington, at a
road's end beside a higher one).
Open country keeps its grass. A painted zebra now follows its street's slope, and is raised (at most 0.25 m) over the
neighbouring roads it crosses: CARLA lays it level, so that on a street climbing 2 % one side of it lay 4 cm under the road.

**Every way lies on top of its ground** (2026-12-24, `coupledcarla/pathground.py`; on 18 of the 21 generated maps
measured, part of the cycle paths, bus lanes or footways lay under the ground). The ground squares of the scenery and
CARLA's own terrain were fitted to the lanes cars drive on, and a cycle path beside a street, often lower than it, is a
road of its own without such a lane. The squares now go 0.15 m under every lane that crosses them, and are split into
smaller ones where only a part has to go down by more than 0.3 m; a way more than 4 m below the ground is a tunnel and
stays closed. No grass mat lies on such a lane either. Built maps are put right once before their next trial (scenery
feature `ground_under_ways`), with what stands on a lowered square. The terrain needs a CARLA server built with
[`unreal/patches/OpenDriveGenerator_TerrainUnderPaths.patch`](../unreal/patches/OpenDriveGenerator_TerrainUnderPaths.patch);
which also keeps each of the terrain's 2.5 m triangles under every road, path and pavement it spans; without it grass
covers paths that lie lower than the street beside them, and wedges of it cut through some carriageways.
eindhoven_centre (2026-12-13, round 4): 875 sidewalk lanes and pavement roads, about 76,000 m2 of pavement (66 % sized
by the BGT voetpad, 14 % moved pavements on 160 strips, 3 % their kerb extensions, 7 % OSM footways, 6 % OSM sidewalk
tags, 3 % crossing landings, 2 % corners; round 3's BGT check had taken out about 13,800 m2 laid from OSM on parking
bays, verges and carriageway; of the 12.3 km of kerb it vetoes, 3.8 km now has its pavement moved to the walkway
beyond, 7.0 km has the walkway beyond another road of the map (whose own kerb lays it), 1.2 km has no walkway within
30 m; with the crosswalks 10-30 s at load). `map.scenery.pavements`: `auto` (default: CARLA 1.0 only, as walkers fall through CARLA
0.9.16's generated sidewalks), `true`, `false`; a map with `map.sidewalks: true` keeps netconvert's, and a kerb that
already has a sidewalk lane keeps it. Also measured (2026-12-13, round 3): tokyo_shibuya 561 lanes (13 corners, 76,000 m2), lyon 963 (245 corners,
125,000 m2), new_york_midtown 737 (227 corners, 214,000 m2). A junction's carriageway gets none (people cross there). Options in `map.scenery`: `street_props`, `shark_teeth`,
`red_cycle`, `road_wear`, `leaf_litter`, `roof_clutter`, `road_markings`, `grass_blades` (all on), `pavements` (auto). A server without the content spawns
CARLA's props in their place; CARLA 0.9.16 keeps CARLA's props. At night the regional lamps light as themselves:
`tools/ue_lamp_lights.py` makes a street-light blueprint per lamp (`/Game/CoupledCarla/Street/Lights/BP_CC_<...>`,
CARLA's lit lamp BP_StreetLight06_A with our mesh, its spot light moved to our luminaire, a second one on the double
arm, CARLA's lamp glass on our glass), listed in the content pack as `blueprint.cc_nl_lamparm9` and so on; they light
at the register's colour and lumens like CARLA's lamps ([night and rain](../README.md#night-and-rain)). On a -nullrhi server all
eight spawn and register as street lights, on at night. A server without these blueprints gets CARLA's lit lamp in
a regional lamp's place, as before. All meshes are procedural (MIT;
`unreal/StreetProps/SOURCES.md`). Ideas from [BeamNG.Earth](https://github.com/TecnaGamer/BeamNG.Earth) (MIT,
TecnaGamer).

**Pavements have kerbs** (2026-12-24, same patch): CARLA draws the pavement of a generated map as a sheet without sides,
15 cm over the road, so from the road or a cycle path beside it one looked under it, onto the grass. Every open edge now
has a kerb face in CARLA's concrete kerb material (no collision, so nothing walks or drives differently).

**Bus shelters stand along the kerb, open to the road** (2026-12-24, `coupledcarla/shelters.py`): CARLA 1.0's
`SM_BusStop` is 0.9.16's turned by 90 degrees, so on every map built for 1.0 the shelters stood across the pavement, one
of them 0.7 m from the middle of a bus lane, where it pushed passing cars aside; on 0.9.16 they stood along the kerb with
their backs to the road. They are turned at build time and once on older maps, and one that would reach over a lane, a cycle path, a building or a post moves to the nearest clear spot;
one that finds no place off the lanes and cycle paths is taken out (9 of about 350 on the 18 maps).
The rule that takes furniture out of driving lanes now holds for bus lanes too (OpenDRIVE says only "restricted" for a
bus lane, a footway and a pedestrian street alike; the map's SUMO net tells them apart).

## Street life: street works, terraces, bins and other things on the pavement

**Street life (CARLA 1.0, the Netherlands first).** Roads the BGT lists as open paving and OSM roads tagged with
bricks or paving stones get red-brown clay clinkers in herringbone (setts for `sett`/`cobblestone`, any country), as
strips across the carriageway at the stones' real size. Gutters get a dirt band, more on shopping streets, only where the driving lane ends at a kerb
(beside a parking or cycle lane it lay as a dark strip along the white line) and, like every overlay made for asphalt
(cracks, patches, potholes, oil, puddles), never on bricks or setts: `streetlook.stone_paved` knows them from OSM's
`surface` and the BGT's open paving (on Delft's clinkers oil stains read as ragged patches of asphalt). Maps built
before 2026-12-23 lose the misplaced ones before their next trial (feature `wear_by_surface`: 2,464 on DelftCentre,
2,344 on TUeCampus). Flat things on the road (markings, strips, litter, leaves, puddles) have no collision body, so cars on
CARLA's physics do not climb them. They lie on their road's slope since 2026-12-27 (`coupledcarla/onslope.py`, at load, so
built maps need no new build): laid level, a strip of gutter grime on a 2 % street had one end 4 cm in the air, and in
Burlington 2,000 of 5,594 flat things had an edge more than 5 cm over or under the road (New York 470 of 10,557,
Chernihiv 1,111 of 4,756, eindhoven_centre 105 of 8,403). Litter and
gum stains lie around bins, benches, cafes and stations; puddles stand in the gutters only when the road is wet. Dutch
city bikes (step-through and diamond frames, five colours, 12 % subscription bikes with a plain blue front tyre, 18 % city e-bikes
with the battery in the rack (about 4.2 million of the Netherlands' 23 million bikes in 2024), 6 % CARLA 1.0's own
e-bike and road bike; never three of the same model and colour side by side) stand in the bike stands, in rows against facades near shops, cafes, stations and campus
buildings (parallel to the wall, angled with the front wheel to it, or nose-in), and against lamp posts (at most
6,000 per map, half of them in bike parks). OSM's bike parks (`amenity=bicycle_parking`) are filled to their
`capacity` (10 where untagged, at most 150 shown per park) by their context: stations 90 % (NS station bike parks run 80-95 % full on weekdays),
campuses 80 %, shops 60 %, homes 45 %, in pairs of rows of 12 nose to nose along the park's long side, never on a
lane: a bike every 0.70 m, each a few centimetres forward or back as pushed in by hand (CROW, *Fietsparkeren*, 2010,
after the Fietsparkeur requirements: 65 cm centre to centre at one level; only a high/low rack that lifts every other
bike packs them 37.5 cm apart, which ours cannot; until 2026-12-20 a bike every 0.5 m with every other one 0.35 m
forward, whose bars wove into each other), 1.8 m aisles between the pairs;
bike parks no street sees (`bicycle_parking=building`, a Dutch "fietsenstalling", underground, lockers, a negative
`layer`) are left out. No bike stands in a crosswalk (its polygon plus 1.5 m), a door (OSM `entrance` nodes and the
facade point nearest each shop, cafe and station, 1.2 m), a cycle track (`real/cycletracks.json`, 1.4 m either side)
or a lane, and a bike against a facade only where 0.9 m of walkway stays free beside it. No two bikes clip: each is
checked against those already there as five boxes at their heights (wheels, pedals, rack, saddle, bars:
`streetlife.BIKE_PARTS`, which the mesh must stay inside; a bar may reach over a neighbour's wheel, not into its
saddle), nor into a bike stand's hoop (`streetlife.HOOP_PARTS`) or a building (the scenery's footprints and, on a twin,
its own `twin_buildings.json`). A stand's two bikes per hoop face opposite ways, each leaning onto the hoop as close as
its parts allow (moved forward or back where its pedals would meet the next hoop's bike), and nose-in rows stand
0.75 m apart. `tools/parked_bike_audit.py maps/<map>` checks a built map's bikes from the real mesh (touching pairs,
bikes in hoops or walls, rows closer than 65 cm, height steps in a row, the same bike in a row, bikes off the map); on
the three Dutch twins' rebuilds (2026-12-20, snapped) it found, before/after, pairs closer than 65 cm TU/e 1,521/0,
Eindhoven 1,321/15 (at BGT's own hoops, 0.55-0.65 m apart), Amsterdam 42/0; bikes in a hoop 40/2, 191/2, 39/0; bikes
in a wall 149/0, 287/0, 183/1; no two bikes touching on any of them. A CARLA bike in a row stands by its wheels: our bikes'
boxes lie 0.12 m to their lean side of the wheels, so it moves by that (`streetlife.wheel_shift`). Bikes stand only on the map's ground: inside its box (3 m in; OSM's bike parks are fetched 0.003 degrees around
it) and within 25-50 m of its other scenery (`streetlife.ground_cover`); before, 627 of the TU/e twin's 5,128 bikes
stood on the bare plain past its edge. The bikes themselves (`tools/street_props.dutch_bike`) stand on their kickstand
(left, the chain guard right) leaning 7 degrees onto it (until 2026-12-20 they leant away from it), with bars 0.60 m
wide (CROW: a touring bike's 50-60 cm), 48-sided tyres and rims, a domed saddle on springs, a rounded chain guard and
round rack tubes, and keep their full mesh to about 20 m
(LODs at screen sizes 0.1 and 0.035; on a server once `tools/ue_street_props.py` imports them again, in a full
editor started with `-ExecutePythonScript`: a `-run=pythonscript` commandlet has no editor subsystems, so props
imported that way have a single LOD). Each country
has a profile (`streetlife.BIKE_PROFILES`): the Netherlands as above; Japan's station areas are no-parking zones (放置禁止区域,
which cities designate under the 1980 bicycle parking law; Shibuya's covers the whole station area), so its bikes
stand in the station bike parks (filled whatever the place's cycling), in front of shops and homes in nose-in rows,
mostly step-through "mamachari" in silver and black, none on lamp posts; elsewhere fewer loose bikes and more sport
and e-bikes (35 % CARLA's e-bike), blue-tyre subscription bikes only where they are rented (Belgium, Germany, Denmark, France, the UK: 1-3 %).
Outside the Netherlands all of it is thinned by the place's cycling: CROWD's bicycles per motor vehicle / a
Dutch city's 0.2 (Spain about 0.1 of the Dutch numbers). CARLA's bikes are spawned under names of their own
(`coupledcarla/data/parked_bike_meshes.json`, sizes measured on the 1.0 server), so the catalogue and the shared bikes
of `gbfs.py` keep their choices; `tools/cook_catalog_dirs.py` cooks them too. Maps built before get all this at their
next trial (`sceneryfeatures.py`: parked_bikes version 7; `real/landuse.json` version 4 adds the bike parks' tags and
the entrances), and the trial's `parked.csv` lists them for `tools/traffic_seen.py`,
which compares moving plus parked bicycles in a camera's view with CROWD's bicycle tracks (which count parked bikes
too). OSM's
advertising columns become Morris columns with posters, and on baked twins each shop and cafe gets a fascia sign with
its trade in Dutch. Options in `map.scenery`: `stone_roads`, `grime`, `parked_bikes`, `shop_signs`. All procedural
(MIT), from OSM and the BGT; nothing from Street View.

## Big screens and shop signs: what is real and what is made up

**Big screens and vertical shop signs (baked twins).** Places known for big screens on their facades
(`coupledcarla/data/screen_places.json`: the Shibuya scramble crossing, Times Square) get them on the tall walls
around them that face the place and look over open space: up to 6 in Shibuya, 12 at Times Square, 6-18 m wide, in
the upper part of the building; OSM's `advertising=screen` adds mapped ones anywhere. In Japanese twins each named
shop, cafe, bar or restaurant gets a vertical sign (tategaki) on its facade at the floor OSM gives, with a common word
for its kind (居酒屋, ラーメン, カフェ, くすり, ...; at most 800 a map). The screens show slowly scrolling generic
content (colour, shapes, common words) and both glow (an emissive material, readable by day, lit at night). No brand,
logo, name or real advertisement is used. They are items of kind `facade`: `tools/snap_scenery.py` moves them with
the ground of their area (never onto it). Option `map.scenery.screens` (`auto`: on baked twins; `false`: off). The
props come with the street props (`tools/street_props.py`; the Japanese sign faces are rendered with Noto Sans CJK, SIL
OFL, and kept in `unreal/StreetProps/textures`) and are imported by `tools/ue_street_props.py`.

**Generated signage: what is real and what is made up (baked twins, 2026-11-28).** Shop signs and advertising make
a street read as a place, so every twin gets them in its own language and style; but only their positions are real.

| Real (open data, facts) | Generated (`tools/signage_art.py`, MIT) |
|---|---|
| where each shop, cafe, bar and restaurant is, its trade and its floor (OSM) | every shop name on every sign: invented ("De Korenschoof", "麺屋 とりあかり", "Rise & Crumb") |
| the facade it hangs on (the twin's measured buildings) | every advertisement, brand, product, film, show and slogan (HOSHIBA SODA, NOVARELL, ALPENKLAR, ...) |
| mapped advertising columns, poster cases, billboards and screens (OSM `advertising=*`) | what those show: local-language posters and ads, laid out procedurally |
| the places known for big screens and billboards (`data/screen_places.json`: Shibuya, Times Square) | the screens' content (invented ads, slowly scrolling) |
| the kind of signage a place has, its density, sizes and colours (looked at in open street photos) | the typography: open fonts only (Noto Sans / Serif CJK JP, SIL OFL; DejaVu and STIX) |

- **Shibuya and other Japanese twins:** a lit signboard (kanban) over every shopfront, at the shop's floor for upstairs
  shops (a band of signs up the lower floors); multi-tenant vertical signs listing the floors (2F 居酒屋, 3F カラオケ,
  ...) on the corners of blocks with several or upstairs shops; cloth banners (nobori: 営業中, ランチ, 生ビール, ...) and
  lit stand signs on the pavement; wall billboards on the tall walls of dense streets (10 more around the scramble)
  and rooftop billboards on mid-rise blocks; the screens show Japanese ads. The single-word vertical signs stay.
- **The Netherlands, Spain, Switzerland (German), Finland (Finnish over Swedish) and the US:** a fascia board on every
  shop with its trade and an invented name in the local language (a green cross on pharmacies), an A-board at some
  cafes and restaurants, the mapped columns, poster cases and billboards with local posters; Times Square also gets
  24 wall billboards and its screens English ads. European old towns get no wall or roof billboards.
- **Why not real ads.** Real advertisements, brand names, logos and trademarks are not used, also not from openly
  licensed photos (CC BY-SA, Mapillary): the photos' licence covers the photo, not the brands in it, and brand imagery
  in a public repository and in published videos is a legal risk. Open street photos served only as a style
  reference. If licensed ad imagery is supplied later, it can replace the generated set (one texture per item in
  `catalog()`). `tests/test_signage.py` guards against well-known brand names and missing glyphs (the Japanese font
  subsets in `unreal/StreetProps/fonts`, made by `tools/signage_fonts.py`, must cover every character drawn).
- Placement: `coupledcarla/signage.py` (option `map.scenery.signage`: `auto` on baked twins, `true`, `false`); the
  props (254 meshes, their faces drawn at build time, nothing large in git) come with `tools/street_props.py` and
  are imported by `tools/ue_street_props.py`; a server without them keeps the older generic Dutch boards. Rooftop
  billboards are items of kind `roof`, so `tools/snap_scenery.py` stands them on the level's own roofs like the
  rooftop units (Shibuya 2026-11-29: as facade items they kept the record's roof height, 17 m in the roof to 28 m
  above it). A map built before generated signage gets it at its next trial
  ([older scenery](../README.md#scenery-on-carla-10-and-on-baked-levels): `map.stale_scenery`).
