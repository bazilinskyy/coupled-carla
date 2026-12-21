# A twin of the port of Rotterdam (plan)

Status: plan, 2026-12-03 (Shadab). Tile 1's open data pulled and checked, its water layer and port-object catalogue made
(below), tile 2's likewise (2026-12-05); the first two twins exported and baked on 2026-12-14 (below, "The first port
twins"). Builds on the ships work (`docs/ships.md`), the AIS recording
(README, *Real ship traffic*) and Pavlo's twin pipeline (carla-digitaltwins, branch `citytwin`/`campus-landmarks`).

## Goal

A 1:1 twin of the port of Rotterdam from the North Sea to the city: Maasmond, Nieuwe Waterweg, Europoort,
Maasvlakte, Botlek and the river up to Waalhaven. Roads, terminals, quays and cranes as they are; real ship
traffic on real channels; drivers, cyclists and pedestrians on shore, and a ship's bridge or passenger deck at sea.
Good enough that people who simulate this area for a living (TU Delft ME, Maritime and Transport Technology) would
use it: channel widths, depths, quays, buoys and traffic that match the charts and the AIS.

## Size

The area is about 40 x 27 km (51.84-52.08 N, 3.95-4.55 E), roughly 15 times EhvCity (7.8 x 9.0 km), the largest
twin so far: one World Partition level, baked in chunks (carla-digitaltwins `ue/bake_city.py`, blocks of 6 x 6
tiles), streaming around the participants. So the port is built as **tiles of about EhvCity's size**, each its own
level with the neighbours as its far ring (carla-digitaltwins `tools/far_ring.py`), in this order:

| # | Tile | Box (approx.) | Why this order |
|---|---|---|---|
| 1 | **Maasmond**: Hoek van Holland, the port entrance, the mouths of the Nieuwe Waterweg and the Calandkanaal | 51.94-52.00 N, 4.02-4.16 E (6.7 x 9.6 km) | every ship to or from Rotterdam passes; the station, the Stena terminal and the dikes are already in the Hoek van Holland map and clips; our AIS box covers it |
| 2 | Nieuwe Waterweg to Maassluis | 51.90-51.97 N, 4.14-4.27 E | the river channel: inland shipping, ferries, the Maeslantkering |
| 3 | Europoort and Rozenburg (Calandkanaal, Beerkanaal) | 51.90-51.97 N, 4.02-4.20 E | tankers, the refineries, the Calandbrug |
| 4 | Maasvlakte (container terminals) | 51.93-52.00 N, 3.96-4.06 E | the largest ships (366 m), automated terminals |
| 5 | Botlek, Vlaardingen, Schiedam, Pernis, Waalhaven | 51.86-51.93 N, 4.26-4.48 E | chemical industry, the city's edge, the A4/A15 |

Tile 1 is the first deliverable. The rest follow only if tile 1 holds up against the checks below.

## Data (all open unless said otherwise)

| What | Source | Notes |
|---|---|---|
| Buildings | 3DBAG (LoD 1.3/2.2) | as in EhvCity; covers port buildings, not tanks or cranes |
| Terrain | AHN4/AHN5 | dikes, dunes, the Maasvlakte's raised ground |
| Ground photo | PDOK luchtfoto (8-25 cm) | as in the Dutch twins |
| Roads, water areas, piers, quays | BGT (PDOK), OSM | BGT `waterdeel` for the water bodies; quay walls from BGT `kunstwerkdeel` and OSM (to check) |
| Channel depths | Rijkswaterstaat bathymetry, 1 m inland waters and the Rotterdam sea access channel; 20 m coast (CC0, WMS/WCS) | the sea access channel is in LAT, the others in NAP: convert before use; feeds the ship model's water depth (shallow-water squat and turning) |
| Buoys and beacons | Rijkswaterstaat *Vaarwegmarkeringen Nederland* (PDOK, CC0, daily; WFS, OGC API) | floating and fixed marks with type, colour and light character |
| Cranes, tanks, berths | OSM: in the port mouth alone 357 cranes (333 gantry cranes), 984 storage tanks, 322 piers, 54 breakwaters, 569 moorings, 201 berths (Overpass, 2026-12-03) | crane heights are not tagged: types and sizes from the terminals' public specs; tank heights from AHN |
| Berths and terminal names | Port of Rotterdam (via Portbase API) | not open data; the names standard is public. Ask the port authority before relying on it |
| Ship traffic | AIS: our recorder (Open Waters, anonymous) | the anonymous box is capped (two connections, about 100 km2 each): enough for tiles 1-3; the whole port needs a registered account or another source |

Everything gets an `ATTRIBUTION.md` entry as the existing twins do; AIS figures and videos credit the AIS sources.

## What is new compared with a city twin

1. **Water as the main surface.** Water bodies from BGT at their real level (the water-terrain patch already lowers
   CARLA's terrain under them), the bed from the bathymetry so the ship model knows the depth, and the quay edges,
   breakwaters and piers as solid meshes. The look of open water and wakes is still open (`docs/ships.md`).
2. **Port objects.** Gantry cranes (ship-to-shore and yard), storage tanks, container stacks, silos, wind turbines on
   the Maasvlakte, lighthouses, buoys and beacons with their lights. Most are procedural from footprints and types
   (cylinders for tanks; boxes for container stacks in the terminal areas); the cranes need a few real meshes.
3. **Ships from the AIS.** Two uses of the recording:
   - *replay*: the recorded tracks played back as they happened (the reference for validation; no model needed);
   - *generate*: traffic drawn from the recording's statistics per route and direction (types, lengths, speeds,
     times, lateral positions), sailed by the MMG model (`shipmodel.py`), as in AIS-based port traffic simulation
     (Xiao, van Gelder & Ligteringen 2015, a Rotterdam channel).
   The hull library needs the ships that dominate the recording: product tankers and bulkers about 135 m, big
   container ships to 366 m, LNG carriers (presets from `estimate_hull` with meshes from `tools/ship_mesh.py`).
4. **Port roads and trucks.** The A15 and N15, the terminal gates, truck demand to the terminals (SUMO).
5. **Not planned:** trains (CARLA has none: the Hoekse Lijn metro and the Betuweroute stay out), tides (one water
   level per tile for now), weather on the water beyond CARLA's wind and waves.

## Checks before a tile counts as done

- Channel widths, quay lines and buoy positions against the charts (BGT, Rijkswaterstaat marks): within a few metres.
- Depths along the channels against the bathymetry.
- Replayed AIS ships stay on water and pass the buoys on the right side; generated traffic matches the recording's
  counts per hour and direction, its types and its speeds.
- Views from known spots against real photos (`tools/realism_score.py`, as for the city twins); the clip QA and the
  realism guard on every demo clip.
- Runs in real time with a driver on shore and ships in view on win5090 (the tick budget as in EhvCity).

## Tile 1 (Maasmond): steps

1. Data pull for the box (3DBAG, AHN, photo, BGT, OSM port objects, bathymetry, marks) and a check of what each
   covers there.
2. Export with TwinModel as for EhvCity (with Pavlo: it is his pipeline), plus the water: water bodies, bed, quays.
3. Port objects: buoys and beacons first (positions and types are exact), then tanks and container stacks, then
   cranes.
4. Bake on win5090 (chunked, outside working hours as the other bakes).
5. Ships: AIS replay first (one recorded day), then generated traffic from the week's statistics.
6. Checks above; a demo clip (the port entrance from the Noorderdam, a ship's bridge entering the Maasmond).

## Tile 1: what the open data covers (2026-12-03)

`tools/port_tile_data.py maasmond --out ~/port-twin/maasmond` (67 km2), figure `docs/img/port_maasmond.png`
(`tools/port_tile_figure.py`):

| Source | In the box |
|---|---|
| 3DBAG | 13,860 buildings |
| AHN (5 m sample of the 0.5 m terrain) | the land: 49 % of the box |
| Rijkswaterstaat bed levels | the river, the port entrance and the sea: 1 m grids `WNZ_noord_NAP` (14 % of the box, to -32.9 m NAP), `ZD_zeetoegangsgeul_Rotterdam_LAT` (9 %, LAT), `ZD_noordzee_zuid_NAP`; the 20 m coast grid (31 %). With AHN, heights known for 77 % of the box |
| Rijkswaterstaat fairway marks | 57 (27 floating, 30 fixed), as MultiPoints with name, colour and light |
| BGT | water parts 1,136 (sea, river, ditches); jetties 275, pontoons 52, breakwaters 20 (`kunstwerkdeel_vlak`); storage tanks 834 and wind turbines 46 (`overigbouwwerk`); quay walls 113 lines + 70 areas, sheet piles 98, bank protection 1,714 (`scheiding`, field `type`) |
| OSM | 269 gantry cranes, 601 storage tanks, 252 piers, 31 breakwaters, 17 wind turbines, 345 moorings, 129 berths, buoys and beacons (no crane heights) |
| PDOK aerial photo | the whole box |

Gaps: (1) the port basins (Europoort's docks, the Calandkanaal's harbours) have no open bed levels: the port
authority sounds them, Rijkswaterstaat only the river and the sea access; ask the port, or use design depths;
(2) BGT draws quay walls only in places: most terminal quays must come from the edge of the water parts;
(3) the sea access channel's grid is in LAT (convert to NAP before merging); (4) OSM and BGT disagree on tanks
(601 vs 834) and wind turbines (17 vs 46): BGT is the register, OSM adds the crane types.

## Tile 1: the water layer (2026-12-03)

carla-digitaltwins' TwinModel has no water step: it fills AHN's empty cells (water and buildings) from their
neighbours (`twinmodel/ingest/elevation.py`, `_ahn_wcs`), so the river and the basins would come out as
interpolated land. `tools/port_water.py ~/port-twin/maasmond --figure docs/img` makes the water layer instead, on the
tile's 5 m grid (`water_5m.npz`: height in m NAP, its source, the water and navigable masks; `water.geojson`: the
BGT water areas; `water.json`: the numbers), figure `docs/img/port_maasmond_water.png`:

| | km2 |
|---|---|
| Water (BGT) | 32.6, of it navigable (sea, river, harbours, watercourses of 0.02 km2 or more) 31.8 |
| Bed measured, 1 m NAP (Nieuwe Waterweg region) | 9.9 |
| Bed measured, 1 m LAT (sea access channel), shifted to NAP | 2.0 |
| Bed measured, 20 m (coast) | 7.2 |
| Bed estimated (nearest measured: the port basins) | 12.8 |
| No bed (ditches, ponds, lakes) | 0.7 |

The LAT-to-NAP shift is measured, not assumed: the median difference where the LAT grid overlaps an NAP grid,
-1.10 m (LAT lies 1.1 m below NAP at Hoek van Holland). Heights are now known for 96 % of the box (77 % before).
Measured beds: the Nieuwe Waterweg's median -17.6 m NAP, the sea access channel's -24.9 m. The basins' estimates
(median -7.7 m) come from the nearest shallower water and are surely too shallow for Europoort's docks: they are
placeholders until the port's soundings or the basins' design depths replace them. (Built before the fill was smoothed, 2026-12-05;
a rebuild smooths them too.)

For the export: the twin takes `height` where the source is AHN, keeps the navigable water free of terrain and lays
a water surface over it at one level (NAP 0 for now; tides later), with the bed from `height` under it, as coupled-carla
does for its OpenDRIVE maps (`unreal/patches/OpenDriveGenerator_WaterTerrain.patch`). How that goes into TwinModel's
export is Pavlo's call.

## Tile 1: the port objects (2026-12-03)

`tools/port_objects.py ~/port-twin/maasmond` makes the catalogue `port_objects.json` (positions in RD New and WGS84,
sizes, looks, sources), with heights from AHN's surface model (0.5 m `dsm_05m`, sampled at 2 m in 2 km tiles) minus
the ground around each object; `python -m tools.port_mesh ~/port-twin/maasmond/port_objects.json <dir> --figure
docs/img` makes the meshes (glTF) and `docs/img/port_objects.png`:

| Objects | In the Maasmond |
|---|---|
| Fairway buoys (Rijkswaterstaat) | 27 in 9 kinds of shape and colour (9 conical green, 6 can red, 9 spar incl. 3 cardinal marks, 2 spherical preferred-channel marks, 1 pillar); IALA region A, with topmarks and lights (colour, rhythm, period). One mesh per kind |
| Fixed marks | 30 lights (leading lines, harbour lights, aviation lights on structures): positions and light heights, no mesh yet |
| Storage tanks (BGT) | 831; height from AHN for 716 (median 12 m, up to 66 m: silos), median 15 m across. One unit mesh scaled per tank |
| Cranes (OSM) | 269 features: 58 ship-to-shore points, 189 yard runways, 20 crane rails; placed as 547 cranes (below). AHN rarely hits a boom, so most carry a typical height for their role, marked assumed |
| Wind turbines (BGT) | 46; the height AHN sees is a lower bound |
| Lighthouses (OSM) | 6 |

Learned: OSM's tank heights in the box are all 20.0 m (a blanket value, no check); a tank footprint can catch a
chimney (169 m: above 100 m is now unknown); Rijkswaterstaat writes colour patterns top first ("Zwart/geel": black
over yellow, a north cardinal) and its second colour in lower case.

### Cranes (2026-12-03)

OSM maps the port's cranes in three ways, so the catalogue's `crane_instances` places them in three ways:

| OSM | What it is | Placed |
|---|---|---|
| 58 points (seamark cranes) | ship-to-shore cranes at the quays | one each, the boom towards the most navigable water within 20-90 m (`tools/port_objects.py`, `water_direction`) |
| 189 outlines, ~300 x 20-32 m | yard crane runways over container blocks, not single cranes | two yard gantries per runway (assumed), spanning its width |
| 20 lines, 0.3-2.3 km | crane rails | one crane every 200 m (assumed): a ship-to-shore crane where water lies within 90 m (68), else a bulk machine with its boom across the rail (a stacker-reclaimer in a stockyard) |

In the Maasmond that gives 126 ship-to-shore cranes, 378 yard gantries and 43 bulk machines. Meshes
(`tools/port_mesh.py`, generic, not particular machines): `SM_CCPort_CraneSTS` (portal 30 m between the rails, boom
at 50 m from 25 m behind to 65 m out, A-frame and stays, machinery house, trolley and spreader, an aviation light),
`SM_CCPort_CraneYard` (span 30 m, 25 m high, stretched to each runway's span) and `SM_CCPort_CraneBulk` (40 m, a
45 m boom); each placement in `port_meshes.json` has the mesh, position, yaw (the boom's or span's compass bearing)
and scale. Figure: `docs/img/port_cranes.png`, with KCS (230 m) moored under the ship-to-shore crane for scale.
Open: the crane counts on the rails and runways are assumed (the aerial photo or the terminals' published equipment
lists would give the real ones).

### Container stacks (2026-12-03)

The container terminals in the tile are ECT Delta, Delta 2 and Euromax (OSM `landuse=port`, 400 ha with P&O's ferry
terminal). Their automated stacking blocks lie under the yard crane runways (130 ha), so `container_blocks` in the
catalogue fills each runway with 50 m segments of four 40 ft bays, leaving 12 m transfer zones at both ends, as many
rows as fit between the crane's legs: 901 segments on the 189 runways (627 of 6 rows, 260 of 10, 14 of 12).
`tools/port_mesh.py` draws 12 segment meshes (rows x 4 variants; 720-2,016 triangles), each stack 0-5 containers
high and coloured from the ships' container palette (heights and colours assumed: a busy block), and writes each
segment's placement to `port_meshes.json`. `docs/img/port_stacks.png` checks the placements on the aerial photo:
they lie on the real blocks of Euromax and ECT Delta. Not covered: stacks outside the runways (ECT Delta's
straddle-carrier yard, empty-container depots), which need the aerial photo or OSM outlines.

### Fixed lights (2026-12-03)

Rijkswaterstaat's 30 fixed marks are lights on 17 structures (marks within 2 m are one structure; fixed marks keep
their light colour in `licht_kl` and a leading line's direction in `licht_rich`): 6 leading-line towers in pairs
(front 32 m, rear 46-49.5 m, red/white or black/white, lines at 107°, 112° and 116°), 9 harbour and bank lights
(7-28 m, the pier heads with aviation, helipad and emergency lights), 2 groyne beacons. `light_structures` in the
catalogue gives each its height (highest light + 2 m), daymark colours and lights (colour, height, rhythm, period,
bearing); `tools/port_mesh.py` draws a banded tower (10 m, scaled per structure), a small emissive sphere per light
colour, their placements in `port_meshes.json` (lights at their heights; lights without a height on the top) and
`docs/img/port_lights.png`.

## Ships: the AIS replay (2026-12-03)

`tools/ais_tracks.py` turns a window of the recording into a replay fleet (`track` entries, played by
`ships.py`'s `TrackPlayer`); `experiments/hoek_van_holland_replay.yaml` reads it through `ships.fleet_file` (the tracks
stay out of git, in `ais/`). Learned from the first day: the anonymous feed is thinned (a moving ship every 30-60 s,
moored ones every few minutes), so a ship needs 3 fixes in the window, a gap of more than 120 s splits its track
(straight chords through longer gaps cut across quays), and fixes without navigable water within 30 m (the water
layer) are dropped. 08:00-09:00 UTC on 3 December: 32 moving ships in the tile (`docs/img/ais_replay.png`). The looks
come from the AIS type and length; there is no small tanker or bulker mesh yet (a 135 m tanker looks like the feeder).
`tools/ais_stats.py` counts gate crossings (Nieuwe Waterweg at Hoek van Holland; Calandkanaal mouth). With the water
layer it joins a ship's track pieces across feed gaps where the chord stays on navigable water (`ais_tracks.join_pieces`),
which doubled the count: the first 38 hours (to 4 December 05:00 UTC) give 140 in and 143 out by 201 ships, about
3.7 an hour each way, outbound in the north half and inbound in the south half (keep right), feeders 8.5 kn in and
10 kn out (median). The replay clip was rendered on win5090 on 3 December (main 3deba58).
On the whole week (2 December 15:00 to 9 December 14:41 UTC, 167.7 h; run 21 December): 568 in and 545 out by 606
ships, 3.4 and 3.3 an hour, median 11.3 and 11.6 minutes between ships; outbound across 355-514 m from the north
bank (quartiles), inbound 499-607 m; feeders 8.8 kn in and 10.6 kn out (median). Output `ais/stats_nieuwe_waterweg.json`
(out of git) and `docs/img/ais_stats.*`; the command is in the README.

## Ships: generated traffic (2026-12-04)

`tools/ais_traffic.py fit` makes the traffic model at a gate (`ais/traffic_nieuwe_waterweg.json`, out of git): per
direction the crossings per hour of day over the hours the recording covers (shrunk towards the overall rate as if
2 more hours had been seen), and every crossing's look, speed at the gate and path (simplified to 15 m, with the
crossing point kept). `tools/ais_traffic.py fleet` draws a fleet for an hour, length and seed: arrivals at the gate
as a thinned Poisson process at least 120 s apart; each takes a random real crossing of its direction (bootstrap:
look, speed and path together); the path is clipped to the map's box and sailed once by the hull's MMG model, which
drops paths the hull cannot follow (more than max(40 m, half a length) off) and times the ship from the run; ships
already under way start with `advance_s`; all are removed at the end. On 38 hours: 136 inbound and 139 outbound
paths; 40 drawn fleets for the station map (230 ships) all reach their ends, at most 63 m off the path (median 15 m),
at the gate within a second of the drawn time; figure `docs/img/ais_traffic.png` (hourly rates and headways against
the recording, the paths).

**Fitted on the full week (2026-12-09).** The recording ended on 9 December 14:41:47 UTC (257,144 events). The model
on 2 December 15:00 to 9 December 14:41 UTC (167.7 h), against the 38-hour draft:

| | 38 hours | week |
|---|---|---|
| crossings in / out | 140 / 143 | 563 / 539 |
| an hour, in / out | 3.68 / 3.76 | 3.36 / 3.21 |
| paths in / out | 136 / 139 | 548 / 530 |
| of them sailable on the station map | 93 / 98 | 361 / 329 |
| hourly rate, lowest to highest, in | 2.3 to 6.1 | 2.1 to 4.7 |
| hourly rate, lowest to highest, out | 1.9 to 6.2 | 1.5 to 4.8 |
| minutes between ships, median, in / out | 9.7 / 9.8 | 11.6 / 11.8 |
| minutes between ships, mean, in / out | 16.0 / 15.7 | 17.9 / 18.6 |
| speed at the gate, median, in / out | 8.2 / 10.2 kn | 8.4 / 10.0 kn |

The draft's hours (Wednesday afternoon to Friday morning) were busier than the week: crossings in / out by UTC day are
Thu 97 / 100, Fri 82 / 89, Sat 70 / 66, Sun 70 / 57, Mon 78 / 78, Tue 91 / 74. Each hour of day now has 7 hours
behind it (6.7 for 14:00 UTC) instead of 1 or 2, so the hourly rates no longer jump: inbound peaks 06:00-10:00 UTC,
outbound 13:00-17:00 UTC and again in the evening, both lowest at night. Looks, in / out: feeder 40 / 40 %, tanker 22 / 25 %, tug 20 / 19 %,
barge 8 / 7 %, KCS 6 / 6 %, ro-pax 4 / 4 % (was 2 %), cruise 1 %. The longest time without a crossing one way is
170 minutes, as in the draft.

The 40-fleet check was run again by script (the tool has no command for it; the draft's hour and length were not
kept, so the 230 ships cannot be compared): seeds 1 to 40, ten minutes from 13:00 UTC, the station map's box, each
ship sailed again from the fleet entry as written (speed to 0.1 kn, start to 0.1 s). Week model: 84 ships, all reach
their ends, at most 61 m off the path (median 14 m), at the gate within 4.5 s. The same check on the 38-hour model:
110 ships, 60 m (median 15 m), 5.6 s. The clip's own call (`--hour 11 --minutes 5 --seed 38`) now draws a ro-pax
inbound from 162 s and a feeder outbound from 233 s, after the clip's window (60-84 s); the 38-hour model gave a
feeder under way and a tanker from 14 s (kept as `ais/hoek_van_holland_traffic.38h.yaml`, the model as
`ais/traffic_nieuwe_waterweg.38h.json`). Re-rendered on 2026-12-14 with seed 112 (seeds 1-120 scanned for an early
ship each way; 112's tanker crosses the gate at 60.1 s, as the window opens): QA clean, 5.8 MB, without CARLA's own
street furniture.

Learned on the way (both fixed in `coupledcarla/shipmodel.py`): the tug spun on the spot under the autopilot: at
C_b B/L 0.21 it lies beyond Kijima's fitted range (to about 0.16), where N'_rr turns positive and the rudder's inflow
terms collapse; `estimate_hull` now takes C_b B/L at most 0.16 (tug tactical diameter 1.8 lengths). And every hull
circled a waypoint that lay inside its turning circle (a 60 deg bend at 8 kn); the autopilot now also takes a
waypoint once past it. The clip `hoek_van_holland_traffic` (experiments/videos/ships.yaml, rendered 2026-12-04 on
win5090, 6.8 MB, QA clean for the ships; re-rendered with the station camera at 25 m and the crane at 40-70 m, both with
40 deg lenses, after the first take had the feeder behind the terminal's roofs and as a speck from the crane) shows the fleet of hour 11 UTC, seed 38: the feeder outbound 360-400 m off
the station, the product tanker coming in from the west. Next: refit on the full week after 9 December.

## The first port twins (2026-12-14)

Two baked CARLA 1.0 levels, made with the map maker's `--twin` and its new `--port-tile` (twinmodel's `--water-tile`:
the tile's water bodies and its measured and estimated beds go into the export):

| Level | Square (1.4 km) | Buildings | Water | Bake (lin5080) | Experiment |
|---|---|---|---|---|---|
| `HoekVanHollandPort` | the generated map's box (51.9755, 4.1250), tile 1 | 2,025 from 3DBAG | 7 bodies, 116.6 ha | 16 chunks, 844 actors, 14 min | `experiments/places/hoek_van_holland_port_twin.yaml` |
| `MaassluisPort` | the Maassluis riverfront (51.9160, 4.2500), tile 2 | 3,292 from 3DBAG | 26 bodies, 84.5 ha | 16 chunks, 1,252 actors, 16 min | `experiments/places/maassluis_port_twin.yaml` |

Both with AHN terrain, the PDOK aerial photo, Dutch signs (NDW) and timetabled buses, and copied into win5090's
editor content (sign_check: 0 problems). The level is `HoekVanHollandPort`, not `HoekVanHolland`: that name holds the
generated map's far ring assets. Test drive on Hoek van Holland's (60 s headless, from the station): 27 SUMO vehicles
round the driver, 0 collisions, the driver at 20-22 km/h; on Maassluis' (from the streets north of the harbour): 17
SUMO vehicles, 0 collisions, 13-29 km/h along the quays. A random start had put the first drive on a dead end at the
box's edge, so both experiments start the driver in town.

Found on the way (carla-digitaltwins, a patch for Pavlo: Shadab has no push access): 3DBAG's API answers a tile with
no buildings (open water) without its "metadata" block, and the provider's KeyError dropped 3DBAG for the whole box
(the twin fell back to Overture); one 502 from the API did the same. Pages without features now end a tile's fetch and
server errors are retried. The seven
ship clips are filmed on these twins (2026-12-17). Past the twin's square the far ring carries on: open water with the
twin's own material, and real trees in the woods within 1.2 km, which `season.far_trees` shows green, in autumn colour or
bare by the trial's date.

## Ships: the port's fairways (2026-12-14)

The corridor recording (5 Dec 08:15 to 12 Dec 08:15 CET, 2,274,856 events; `tools/ais_record.py --corridor
rotterdam_port`, kept on the mini and in `ais/rotterdam_port`, out of git) fitted at three new gates of
`tools/ais_stats.py` (167 h from 5 Dec 08:00 UTC): Maassluis 614 in / 494 out (3.7 / 3.0 an hour; tracks joined across
gaps on tile 2's water, 217 / 197 without), Vlaardingen 382 / 389 (2.3 / 2.3), the Beerkanaal 213 / 209 (1.3 / 1.3).
Where the gates were placed: across the channel at the recorded tracks' 5-95 % spread; at Maassluis between tile 2's
banks (51.9087-51.9150 N at 4.25 E), which keeps out the moored ships of Maassluis' harbour that most fixes there come
from. Vlaardingen and the Beerkanaal have no tile water layer: their counts are lower bounds. The Calandkanaal gate
lies at the boxes' edge (36 crossings in the week, not fitted); the sea approach and the Maasmond are outside the
boxes. Maassluis agrees with the Hoek van Holland week (3.4 / 3.2 an hour). Figures and commands: README, "The port's
fairways"; models `ais/traffic_port_<gate>.json`, statistics `ais/stats_port_<gate>.json` (out of git).

## Tile 1: breakwaters, piers and the land around the map (2026-12-04)

The first traffic clip showed flat grey slabs across the channel: beyond the map's 1.4 km box the scenery carried the
river on in 320 m water squares (they covered the Nieuwe Noorderdam and the Splitsingsdam), and the rest was the run's
20 km paving slab. With `map.scenery.port_tile` (`coupledcarla/porttile.py`, decision Shadab) the scenery reads the
tile instead: for 3 km past the edge, water where `water_5m.npz` marks navigable water (ditches and ponds count as
land, so they do not split it), grass at the median AHN height elsewhere, in squares of 320 m split to 40 m along the
banks and aligned with the map's own ground grid. The breakwaters, groynes and jetties come from BGT (strekdam,
steiger) and OSM (`man_made`, lines widened to 12, 8 and 4 m; an OSM area mostly covered by BGT is dropped). CARLA's
props scale only evenly, so each structure is cut into rectangles along its length and built as rows of
`SideWalkCube` cubes as wide as it is, tops at the crest and sunk below the water, breakwaters and groynes with a
concrete top. The crest is AHN's 90th percentile where AHN covers at least half of it (30 of the 183 placed); the
others stand 3.5 m (breakwater), 1.2 m (groyne) or 3.0 m (jetty) over the water (assumed). Jetties more than
1.5 km past the map are left out (230).

For Hoek van Holland: 1232 water and 2282 land squares, 3715 cubes; about 9,400 pieces stay loaded all trial (670
before). The traffic clip re-rendered with it (win5090, 2026-12-04) shows the Splitsingsdam, Rozenburg and the
breakwaters as land across the channel; the trial took 3912 s against 3425 s (+14 %). Limits: the cubes have the
paving look and vertical sides, not sloped stone; past the tile's own edge (52.00 N, 4.16 E) and 3 km out the grey
slab remains (a far ring from carla-digitaltwins would replace it).

The far bank smoothed (2026-12-04, decision Shadab): each land square sat flat at its own AHN median, and neighbours
stood up to 15 m apart (dunes, dikes, the raised Maasvlakte) with open gaps under the higher one, a patchwork of steps
from the station. Now each square is the plane best fitting AHN smoothed over 160 m (land cells only, two box passes,
numpy only; `PortTile.surface`, `land_plane`), its slopes at most 0.2 and its centre within the land's range, split in
four while the plane misses the smoothed land along its edge by more than 0.5 m; a square the tile covers less than
90 % of stays flat. The jump where neighbours meet (`porttile.edge_steps`, logged by the build): median 0.36 -> 0.04 m,
95 % 4.68 -> 0.28 m, max 15.2 -> 0.78 m, with 2939 land squares instead of 2282. Tried: an 80 m window needed 4568
squares for a 95 % of 0.31 m and kept 1.6 m steps. The traffic clip re-rendered with it (win5090, 2026-12-04
14:57-15:42, trial 2642 s on a warm server, QA 0 blocking) shows the far bank as one surface.

Where the tile's land meets the map's own ground grid (the map's terrain model against AHN smoothed over 160 m) the
steps were median 0.47 m, 95 % 2.80 m, max 3.52 m; `porttile.EdgeBlend` now adds to the tile's land the difference
along the grid's edge (sampled every 10 m, averaged over +-40 m along it, none where the map has water there), fading
out over 160 m: median 0.11 m, 95 % 0.45 m, max 2.32 m (the largest where the map's own tiles change 4.5 m in 40 m).

Rubble flanks (2026-12-04): breakwaters and groynes get CARLA's own rocks (SM_Rock01-04, A-H, measured into
`meshes_1.0.json` with `tools/mesh_catalog.py`'s new rock group) along both sides, a third of a rock outside the edge,
1.3 rock heights apart, each rock 1.6 times the crest's height over the water (2.5-8 m), sunk to 45 % of its height,
turned and sized at random (seeded by place): from the water up to the crest like a rubble mound, the cubes as its
core. Hoek van Holland: 6048 rocks (10062 at 0.8 heights apart and from 1.5 m). Since 2026-12-05 the rocks (and the
buoys) are kind "harbour_near": they load by cell within the scenery's radius_m of the cameras and participants, not
all trial (`scenery.HARBOUR_NEAR`); a scenery.json built before keeps them loaded until it is rebuilt.
Rocks at the waterline (2026-12-05): the tile's land squares are at least 40 m, so a narrower dam's flanks lay
under its square's grass and the breakwater clip showed a few rocks with water between. A flank rock that falls on a
laid land square now moves out along its side's normal to the square's edge (`porttile.push_out`, up to
`ROCK_PUSH_M` 45 m), or is left out when it stays on land that far; and they stand 0.9 rock heights apart. Hoek van
Holland: 6785 rocks, 3275 of them moved out, 1793 left out inland: a closed rubble line along the dams' waterline,
which also hides the land squares' cut edges.

Port objects in the map (2026-12-04): `tools/port_mesh.py`'s meshes are imported as `/Game/CoupledCarla/Port`
(`tools/ue_port_assets.py`, the ships' import and material helpers; lin5080, copied to win5090) and measured into the
catalogue. CARLA scales a prop by one factor only, so each stretched placement (a tank's height to its diameter, a
light tower's height to its width, a crane's height to its span) gets a variant of its mesh with that stretch built in,
in steps of 7 % (125 meshes from 34). `scenery.place_port_objects` puts them in within the port tile's reach, kind
"harbour" (loaded all trial; the buoys "harbour_near", streamed by cell like the rocks): buoys on the water, tanks on their catalogue ground height, cranes, container stacks and
light towers on AHN's ground (else a quay 3 m over the water), lights at their heights; compass bearings turned into
the map's frame. Hoek van Holland: 22 buoys, 598 tanks (Europoort), 64 cranes, 69 stack segments, 39 light parts.

Far ring (2026-12-04): carla-digitaltwins' `tools/far_ring.py` built the land to the horizon around the map's 3 km of
port scenery (lin4080, 457 s: 50 meshes, 965,632 triangles, 31,734 3DBAG buildings, 14 textures, ~157 MB on the
GPU), baked with `ue/bake_far_ring.py --assets-only` as `/Game/Carla/Static/<Semantic>/FarRing/HoekVanHolland` and
`/Game/CoupledCarla/FarRing/HoekVanHolland` (lin5080, 88 s), copied to win5090's content; `coupledcarla/farring.py`
spawns it instead of the grey slab. A package needs both folders cooked.

The traffic clip rendered with the seam blend, the rock flanks, the port objects and the ring (win5090, 2026-12-04
15:57-16:47; trial 2956 s against 2642 s, +12 %; 24,812 meshes loaded around the cameras in 15 s; QA 0 blocking)
shows a skyline to the horizon and the Europoort tanks across the channel; the rocks are too far from its cameras to
make out one by one.

The tanker, fleet and station clips re-rendered the same way (win5090, 2026-12-04 18:21-20:25; trials 2916 s, 1713 s and
2671 s; QA 0 blocking) now show the far bank, the breakwaters and the ring from the aerial camera where the grey slab and
the stepped bank were. The replay clip's first try (trial 5539 s) stopped on QA: a pedestrian walks into a parked Mini by the
station for half a second in the station camera's view (t 125.5 s). The second (22:08-23:00, trial 3165 s) has no such
overlap; QA flagged a car moving 4.6 m in one tick at the window's first tick (120.04 s), which does not show in the
frames (hidden behind the trees), so it was encoded with `--force` and published.

## Tile 2 (Nieuwe Waterweg): the open data, water and objects (2026-12-05)

The open-data steps tile 1 had on its first day, done for tile 2 (51.90-51.97 N, 4.14-4.27 E, 71.9 km2: the river
from the Maasmond's end to Maassluis, Rozenburg's north shore, the Maeslantkering); export and bake wait for tile 1's
checks and the TwinModel water step as the plan says. `tools/port_tile_data.py nieuwe_waterweg --out
~/port-twin/nieuwe_waterweg` (8.7 min), `tools/port_water.py` and `tools/port_objects.py` on it; figures
`docs/img/port_nieuwe_waterweg.png` and `docs/img/port_nieuwe_waterweg_water.png`.

| Source | In the box |
|---|---|
| 3DBAG | 45,176 buildings (Maassluis, Maasland, Rozenburg, the greenhouses) |
| AHN (5 m) | the land: 68 % of the box, -10.0 to 21.0 m NAP |
| Rijkswaterstaat bed levels | only the 1 m river grid `WNZ_noord_NAP` (10 % of the box, to -27.4 m NAP): no sea grids this far in. With AHN, heights known for 78 % of the box |
| Rijkswaterstaat fairway marks | 52 (9 floating: 4 can, 4 conical, 1 spar; 43 fixed lights: 5 leading lines, 30 harbour lights, 4 beacons) |
| BGT | water parts 6,832 (mostly ditches); jetties 881, groynes (strekdam) 60, locks 5 (`kunstwerkdeel_vlak`); storage tanks 2,030 (`overigbouwwerk`) |
| OSM | 606 storage tanks, 287 moorings, 219 piers, 73 bridges, 30 groynes, 23 wind turbines, 3 lighthouses; no cranes |
| PDOK aerial photo | the whole box |

Water layer: 20.4 km2 of water, 14.5 km2 of it navigable; the river's bed measured (6.8 km2), the harbour basins on
Rozenburg's side estimated from the nearest measured bed (7.7 km2: no open soundings, as in tile 1), ditches and
ponds without a bed (5.9 km2). The fill first copied each measured edge cell straight down its column (streaks
north to south across the wide basins), then, Euclidean, drew bands across the basins cut off from the river (the
nearest bank's bed varies, -3 to -10 m); the estimate now takes each cell's nearest measured bed and is smoothed over
400 m within the water (`EST_SMOOTH_M`), measured beds unchanged (2026-12-05). It is still too shallow (about -2 to
-5 m), a placeholder like tile 1's. Objects: 9
buoys, 43 fixed lights, 2,004 tanks from BGT (median 5.3 m high, to 43.7 m: many are small farm and greenhouse tanks
north of the river, unlike Europoort's), no cranes, 59 wind turbines (all with a height), 3 lighthouses. Tile 1's
gaps hold here too; new here: the greenhouse tanks would need a filter (by height or land use) before the tanks are
placed, and the Maeslantkering is in OSM only as a seamark gate line across the river (flood barrage, 360 m
clearance), not in BGT's structure layers: its two arms and their docks would have to be modelled from drawings.

## Open questions (for Shadab and Pavlo)

Where each stands (2026-12-04, Shadab's queue):

- Pipeline (Pavlo): answered 2026-12-05: yes, and done the same day. TwinModel's export has a water step
  (carla-digitaltwins `twinmodel/water.py`, `twinmodel/ingest/water_data.py`, `twinmodel/export/water_mesh.py`):
  the water bodies from OSM everywhere and the BGT's waterdeel in the Netherlands (or a port tile's `water.geojson`
  with `bake-export --water-tile <tile>`), burnt into the terrain down to the bed (Rijkswaterstaat's bodemhoogte
  where it was measured, a tile's `water_5m.npz` beds, else an estimate by kind and width: natural banks at 1:1.5 to the waterline, 1:2.5 under it,
  quay walls straight down), a water surface at each body's level (a tile's navigable water and the sea at NAP 0),
  bridges kept over it and culverts left dry. The level's OpenDRIVE carries the bodies as `<userData
  code="twinWater">` (the line format of `coupledcarla.water`); a map on the level copies them into scenery.json
  "water" (`coupledcarla/levelwater.py`), so the ships float on the level's water and no scenery or port-tile water
  is laid over it (a baked level gets no ground scenery). Generated maps keep taking the tile's water, land and
  structures through `map.scenery.port_tile` (`coupledcarla/porttile.py`), unchanged.
- AIS for the whole port: the recorder (`tools/ais_record.py`) uses Open Waters' anonymous access, which allows two
  connections with a capped box area. The port from the Maasvlakte to Waalhaven (about 51.85-52.02 N, 3.95-4.50 E)
  is likely beyond one box: either two boxes on the two anonymous connections, or a free key from aisstream.io (free
  registration, a WebSocket with bounding boxes; its rate limits are not published) kept out of git and the notes.
  Registering is Shadab's step (an account and a key); the recorder then needs a source option.
  Without a key (2026-12-05): the anonymous cap is 100 km2 of boxes a connection (the welcome frame's `limits.area`),
  and one subscription may hold several boxes, so `tools/ais_record.py --corridor rotterdam_port` lays three along the
  fairways (the Nieuwe Waterweg from Maassluis to Rotterdam and Waalhaven, the Calandkanaal and Beerkanaal into
  Europoort: 96 km2) on the second connection, beside the Hoek van Holland box on the first. A 100 s test: 1,412
  events from 589 vessels, all three boxes reporting. A 7-day recording of it runs on the Mac mini from 2026-12-05
  (to 12 December). The Maasvlakte's outer basins and the Botlek's side harbours stay outside it; a key would cover
  them.
- Port authority data: no open berth or quay-wall depth data set was found (2026-12-04). The Port of Rotterdam
  publishes its survey depths and tides on its site within a day of a survey (with Rijkswaterstaat), and a quay-wall
  data platform with TU Delft was announced in 2022; berth depths and quay levels would have to come from the port's
  hydrography department on request, or from Portbase (the port community system, berth data for its members).
  Until then the basins keep the nearest measured bed as a marked placeholder.

## Sources

- Rijkswaterstaat bathymetry on data.overheid.nl: [inland waters 1 m](https://data.overheid.nl/en/dataset/58187-bathymetrie-nederland---binnenwateren-1-mtr--nederland---maart-2025),
  [Rotterdam sea access channel 1 m](https://data.overheid.nl/dataset/54524-bathymetrie-nederland---binnenwateren-1-mtr--rws-zee-en-delta-zeetoegangsgeul-rotterdam),
  [coast 20 m](https://data.overheid.nl/en/dataset/61446-bathymetrie-nederland---kust-en-vaklodingen-20-mtr)
- [Vaarwegmarkeringen Nederland (PDOK)](https://www.pdok.nl/introductie/-/article/noordzee-vaarwegmarkeringen-),
  [OGC API](https://api.pdok.nl/rws/vaarwegmarkeringen-nederland/ogc/v1)
- [Port of Rotterdam berth data via Portbase](https://portbase.com/de/?p=13197); [Rotterdam Open Data](https://dataportals.org/portal/rotterdam)
- OpenStreetMap via Overpass (cranes, tanks, piers, seamarks), 2026-12-03
- [Port of Rotterdam hydro-meteo data](https://portofrotterdam.com/en/operational-information/hydrometeo-data);
  [TU Delft and the Port of Rotterdam Authority on a data platform](https://www.tudelft.nl/en/2022/citg/tu-delft-ceg-and-port-of-rotterdam-authority-are-developing-a-data-platform)
- [aisstream.io documentation](https://aisstream.io/documentation)
