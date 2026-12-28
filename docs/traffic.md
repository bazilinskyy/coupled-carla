# Traffic

How SUMO's cars, buses and cyclists behave in Coupled CARLA, how many there are and of which kind, and how a clip's traffic is checked. An overview is in the [README](../README.md#traffic).

- [Driving behaviour, give-way, signal timing and vehicle animation](#driving-behaviour-give-way-signal-timing-and-vehicle-animation)
- [Vehicle models, fleet and demand](#vehicle-models-fleet-and-demand)
- [Traffic of the place, from CROWD](#traffic-of-the-place-from-crowd)
- [No logos or brands: vehicles, cyclists, clothes and props](#no-logos-or-brands-vehicles-cyclists-clothes-and-props)
- [Warm-up and cyclists: demand, cycle tracks and one-way streets](#warm-up-and-cyclists-demand-cycle-tracks-and-one-way-streets)
- [Speed limits, the participant's car and level of detail](#speed-limits-the-participants-car-and-level-of-detail)
- [Road users of the place](#road-users-of-the-place)
  - [The city, the street, how it is applied, and walkers near the camera](#the-city-the-street-how-it-is-applied-and-walkers-near-the-camera)
- [Smooth traffic and clip QA](#smooth-traffic-and-clip-qa)
  - [How the driven path is smoothed, and what is checked between frames](#how-the-driven-path-is-smoothed-and-what-is-checked-between-frames)
  - [Checks on the filmed car and on near misses](#checks-on-the-filmed-car-and-on-near-misses)

## Driving behaviour, give-way, signal timing and vehicle animation

- **Driving behaviour** (`coupledcarla/drivers.py`): EIDM (Salles et al. 2020) for cars, buses and bikes (Krauss's
  random dawdling at the 0.02 s step gave bikes a new acceleration 50 times a second: jerk p95 6.8 → 1.0 m/s³);
  planned deceleration 3.4 m/s² for cars (AASHTO), 2.0 for buses (standing passengers), 2.5 for bikes; tau 1.2 s,
  minGap 2 m (Treiber & Kesting); no pushing into junctions (impatience 0). Vehicle sizes are the CARLA bodies'. A
  SUMO collision is logged, not teleported; buses start their line from standstill. `python tools/traffic_check.py`
  measures teleports, collisions, emergency braking, red-light entries, accelerations, jerk, time gaps and speeds per
  vehicle class; `tools/drive_check.py <trial>` measures a CARLA trial (the ego's events, jerk, overlapping vehicles,
  walker contacts, heading jumps). With SUMO driving the autopilot, the ego got stuck 0 times in 8 runs of 150 s
  (before: 3-31 times per run).
- **Stop lines before crosswalks** (`traffic.stop_lines`, default true): vehicles wait before a crosswalk at a
  junction, not on it ([Traffic lights](../README.md#traffic-lights)).
- **Cyclists wait on their own road** (`traffic.bike_queues`, default true; `coupledcarla/bikequeue.py`): a bike-only
  road shorter than one bike (under 3 m) that ends at a light left its stop line no room, so SUMO's cyclists waited
  inside the junction before it, in the way of the cyclists crossing it (Eindhoven's junction 134 at Vestdijk:
  0.2 m). Such a road, when only bike lanes lead onto it, gets a bicycle-only stop line (`<stopOffset>`) reaching
  back over the junction before it, in the trial's net. Junctions, lights, programmes, lanes and map.xodr are
  unchanged; the signal heads stay at the light. `tools/traffic_check.py` counts bikes riding through each other and
  bikes standing inside a junction (`fcd.bike_conflicts`).
- **Bike lanes with room for the cyclists** (`traffic.bike_room`, default true; `coupledcarla/bikeroom.py`): SUMO's
  cyclists carry the space a driver leaves beside them (1.58-1.8 m in all), and netconvert's bike lanes and the
  junction lanes between them are 1.0 m wide. SUMO's sublane model let such a cyclist stop at the end of a junction
  lane with nothing in the way, for good, with the cars queueing behind. The trial's net gets 1.85 m for every
  narrower bike-only lane (SUMO's width number only: no line, length, junction or light changes).
- **Green times for the traffic, and traffic the junctions can pass** (`traffic.fit_signals`, default true;
  `coupledcarla/signaltiming.py`): the signal programmes are designed before the demand exists, by lanes, so
  approaches with 400-1,400 cars/h got 5-8 s of green, and the queues filled the city maps within ten minutes. When
  the routes are made, each light's cycle (50-120 s) is shared out again by flow / capacity (stages, ambers,
  all-reds and pedestrian phases stay); then the cars and cyclists that a junction still cannot pass are left out
  (at most 90 % of a signal's or main road's capacity, 60 % of a yielding movement's); buses stay. The capacity of
  a yielding movement is the usual gap formula with gaps fitted to SUMO's own drivers
  (`python tools/yield_capacity.py`). `prepare.log` says how many lights changed and how many cars and cyclists
  went, also on counted streets: there the trial carries less than was counted. Lights of recorded or declared
  programmes, scramble junctions and the lights in step with one keep their timing. Two things made central London
  jam: cars are now counted on the lane that leads their way for the next 200 m (a second lane that ends soon carries
  next to nothing), and a vehicle standing on a road under 15 m between two junctions may move up without room beyond
  the next one (SUMO's `keepClear`; on Trafalgar Square the vehicles on the square waited for each other for good).
- **Teleport after 2.5 cycles**: SUMO's `time-to-teleport` is 120 s or 2.5 x the longest signal cycle of the
  trial's net, on every net (before: on nets with redesigned lights outside the Netherlands), so waiting at a red
  light is not taken for a jam.
- **The two directions of one street** (`crowdpeds.opposites`): netconvert names a road joined from pieces after the
  first piece each direction meets ("5#0" and "-5#3"). Only names that differ by the minus sign alone were taken for
  one street, so most two-way streets counted as two one-way roads with a kerb in the middle, and nobody crossed them
  mid-block. Edges between the same two junctions that lie side by side now count as well.
- **Junctions without internal stops** (`map.internal_junctions`, default false). `tools/junction_check.py` found
  that most SUMO collisions hit a vehicle waiting at an internal junction (a turning vehicle's waiting point inside
  the junction). On junctions rebuilt from OpenDRIVE that point often lies within a neighbouring lane its path does
  not cross. SUMO's vehicles only watch lanes that cross theirs, so they drove into it (NYC: a cyclist waiting to
  turn 1 m from a car lane's centre, hit 7 times in 4 runs). SUMO's net is now built without internal junctions, so
  vehicles wait at the stop line; the OpenDRIVE, lanes and signal programs are unchanged. On the 19 maps (300 s, two
  seeds): collisions 179 → 57, vehicles standing > 5 s inside a junction 1,521 → 845, teleports 189 → 179,
  emergency braking 564 → 582, trip times unchanged. A map built before this change gets the new net with
  `python -m coupledcarla.mapbuild <experiment> --sumo-net` (also rebuilds transit.json).
- **Gaps at give-way lines judged where the paths cross** (`traffic.gap_acceptance`, default true;
  `coupledcarla/gapaccept.py`). Without internal junctions SUMO lets a vehicle at a give-way or stop line go only when
  nobody it must yield to reaches the junction before it has left the *whole* junction, with its leave time taken
  from the mean of its start and curve speeds. On the twins' big junctions a turning lane is 30-45 m long, so a car
  starting at the line asked for ~20 s and a cyclist for 25-30 s: on the TU/e campus (De Zaale x De Lampendriessen) a
  car turning left stood 48 s and a cyclist 45 s through 10-15 s gaps with the junction empty, and the followed car
  of twin_tue_campus stood 14 s behind that cyclist. Now a vehicle that has stood 1 s at such a line is let go when
  everyone it must yield to has passed their conflict area, or reaches it at least SUMO's jmTimegapMinor (1 s) after
  this one has left it. The conflict area comes from the two junction lanes' shapes: a crossing's from entry to exit;
  where both paths lead into the same lane, the point where they meet (one already past it is ahead in the shared
  lane and is simply followed: at the same TU/e junction a cyclist turning right crawled 14 s through the 25 m it
  shares with the left turn and held a left-turning cyclist 36 s, the followed car 14 s behind it). Without shapes SUMO's own
  conflict areas (`getJunctionFoes`) are used, else the whole junction. For a car turning left across one lane from standstill that is
  7.1 s, the Highway Capacity Manual's critical headway for that move. Priorities stay SUMO's; a vehicle let go still
  yields to vehicles in the junction, red lights and walkers.
- **Red lights after a late lane change** (`traffic.red_hold`, default true; `coupledcarla/redhold.py`). SUMO lets a
  vehicle that is past its lane's stop line go on through red. A vehicle that needs another lane for its turn plans
  to the end of the lane it is on, not to the light of the lane it needs. If it changes over past the stop line,
  SUMO treats it as already in the junction. On the TU/e campus (Dominee Theodor Fliednerstraat: a 17.7 m approach,
  stop line 12.1 m back before the crosswalk, right turners entering on the left lane) cars drove into the junction
  10-50 s after their light turned red. Now such a *late* vehicle (past the line on a lane its link does not leave, or
  changed lanes past it) stops at the end of its lane if it can at 3 m/s², and waits there for its light. Vehicles
  that may go on are left alone: one that reached the line on its own lane (a right turner on its own turn lane
  included), one already in the junction, one that cannot stop in time, and emergency vehicles.
  `tools/traffic_check.py` lists every red entry (`red_lights.json`) with its seconds since red, speed and speed mode,
  and every collision with its place (`collisions.json`). It also counts collision incidents: repeated hits on one
  stuck vehicle count once.
- **Animation**: within `simulation.animate_radius_m` (60 m) of a participant, SUMO vehicles move with physics on,
  following their SUMO pose by velocity, so wheels roll and steer and cyclists pedal (+0.1 ms per tick).
  A vehicle that gets physics where CARLA already showed it on its SUMO pose (placed until then, as every vehicle
  farther out is) is set 2 cm above it, no longer 0.15 m: the 0.15 m drop onto the wheels made every bus and car
  bounce as the driver came within 60 m (eindhoven_rush_hour: five standing buses in a row, 2026-12-12), and a vehicle
  placed back onto its pose glides there by at most 1 cm of height per tick. Placed vehicles stand on CARLA's road
  as followed ones do (no longer at SUMO's net height, which steps at junctions: a car hopped 6 cm when the driver
  came near), their height changes by at most 1 cm per tick plus a 15 % grade of their move, and physics starts from
  the pose shown, not the target (a bus moved 0.11 m and rose 0.10 m in a tick). The clip QA reports such drops as `jump`
  (a vehicle rising or sinking over 6 cm in one tick beyond what a 15 % grade explains). A gliding vehicle's height
  also follows that grade (up a steep street a car fell behind at 1 cm a tick and caught up 0.2 m at a time every
  0.5 s, kigali_hills), a height gap of up to 2 m is caught up over half a second instead of in one tick (a scooter
  rose 0.34 m where SUMO's lane height stepped, tokyo_shibuya), and between the 0.1 s checks of CARLA's road the
  road's height above SUMO's is kept rather than the height itself (down an 18° ramp a taxi went in 0.3 m steps),
  asked again at once when SUMO's height moves 0.3 m (its steps at junctions). A vehicle slid back from physics
  turns its pitch and roll at most 4° a tick as well (they snapped 5° -> 16° on a steep junction).
  A placed car that comes to a stop, or stops following with physics, is seated on the road CARLA shows under its wheels
  when that lies 0.02-0.3 m above its lane (`CarlaSimulation.surface_lift`; two roads of a generated map overlapping):
  it stood in the upper road, and physics threw it up 0.11 m as it drove on (eindhoven_rush_hour, 2026-12-25).
  A followed car more than 0.5 m above CARLA's road under its SUMO pose, or rolled over 15°, is climbing a kerb, a
  bank or a parked car: it is placed and slid back like one off its pose (kigali_hills: a car turning beside a steep
  junction climbed its bank, rose 1.2 m, rolled 37° and fell back 1.4 m before the 3 m / 40° limits put it back).
  A SUMO-driven participant whose CARLA spawn lane runs a way no SUMO lane allows (the far side of a one-way street)
  starts on the nearest SUMO lane it may use instead of being left to CARLA's BasicAgent (lyon_night_rain: the
  BasicAgent drove 1.7 m over the kerb for 6 s, past a walker).
  Crossing-crowd walkers moved without physics far from every viewer (`scramble.py`, level of detail) get physics
  back only from rest and at least 0.7 m from every other walker and clear of vehicles; until then they stay moved
  without physics where they are shown, step away from walkers too near them (never into them), and after 2 s
  slide at walking pace, at most 0.35 m, to a clear spot (twin_shibuya: physics switched on inside a queue neighbour
  threw walkers out at 15-23 km/h, one into a standing car; put there in one tick, 30 queued walkers jumped in view).
  Walkers moved without physics turn at most 180 deg/s and keep their heading when barely moving.
- **Pedestrians**: SUMO vehicles brake for every walker in or entering their path, using SUMO's own speeds (CARLA
  reads 0 m/s for a vehicle placed with physics off), comfortably when possible and as an emergency stop otherwise
  (`yielding.py`). Crowd walkers cross at signals only when the cars crossing them have red; OSM scramble crossings get
  an all-pedestrian phase with crowds that wait and cross in waves ([Busy and scramble
  crossings](crossings.md)). Tokyo, 2 runs: vehicle-walker contacts 25 → 0.

## Vehicle models, fleet and demand

- **Models.** SUMO's Extended IDM (EIDM) for car following (human-like reaction and drive-off) with
  `tau = 1.2 s`, `minGap = 2 m`, speed factor N(1.0, 0.1); the sublane model (`--lateral-resolution 0.25`)
  for lane changing, which lets cyclists ride at the right edge and cars overtake them.
- **Fleet.** Where an open vehicle register covers the map (`traffic.fleet: auto`, `coupledcarla/fleet.py`),
  the car body types and colours are the register's: the RDW's 9.9 M insured Dutch passenger cars (hatchback
  38%, estate 31%, MPV 22%; grey, black, white, blue) and the NY DMV's Manhattan registrations (SUV 67%, sedan
  22%, 3% yellow cabs), Waka Kotahi's Motor Vehicle Register for New Zealand (Auckland: 1.4 M light vehicles, SUV
  30%, hatchback 31%, utes 8.5%; station wagons split into SUV, MPV and estate by model) and Senatran's monthly
  fleet for São Paulo, Rio and Brasília (car 81%, SUV 8%, pickup 7%; colours of all vehicles). Body types are spread over the CARLA models that look like them; each SUMO car gets a
  colour drawn from the register's shares and the bridge gives it to the CARLA car. A register counts the fleet
  that is registered, not the mix on the street. Elsewhere a weighted mix of compact European-style CARLA models
  with a world colour mix. Dutch city, hybrid and road bikes (`vehicle.gazelle.omafiets`, `vehicle.bh.crossbike`, `vehicle.diamondback.century`) (cyclists at about 5 m/s with
  spread), with many riders on them (see **Many cyclists** below); buses in their line's OSM colour.
- **Demand.** Random trips (`randomTrips.py --validate`) per class and hour, with a fringe factor so traffic
  enters at the edges of the map. Buses run the real lines (see [Public transport](../README.md#public-transport)).
- **Measured counts.** Where open traffic counts cover the map (`traffic.counts: auto`, `coupledcarla/counts.py`),
  the cars follow them: each counter is matched to the SUMO edge it counts (position, direction, OSM name or road
  number), its count becomes the flow of the trial's local hour and day type, and SUMO's `routeSampler` picks car
  routes from many random candidates so that the counted edges carry those flows, then tops up to `cars_per_hour`
  with routes that pass no counter. Daily totals are spread over the day with a typical urban profile (after DfT
  TRA0307; within 0.5 percentage points per hour of Montevideo's weekday detectors). Cached in `real/counts.json`;
  `python tools/counts_check.py <experiment>` measures the fit in a SUMO-only run. At 08:00 on a weekday:

  | Map | Counts (source) | Counters matched | Median GEH, random trips -> counts |
  |---|---|---|---|
  | Montevideo | Intendencia video detectors | 19 of 25 | 25.5 -> 2.2 |
  | Burlington, Vermont | VTrans AADT stations | 62 of 101 | 15.0 -> 2.2 |
  | Portland, Oregon | PBOT counts | 149 of 278 | 19.4 -> 3.6 |
  | Auckland | Auckland Transport counts | 452 of 661 | 13.3 -> 4.6 |
  | Lyon | Criter loops | 27 of 34 | 20.4 -> 6.2 |
  | London (Westminster) | DfT AADF by direction | 34 of 42 | 22.7 -> 6.9 |
  | New York (Midtown) | NYC DOT automated counts | 16 of 20 | 38.6 -> 9.6 |

  New York and London stay higher because a trial starts with empty streets and the inner counters fill in its
  first minutes. None open for Eindhoven (NDW's nearest site is 3.6 km away), Leuven (motorway loops only),
  Tokyo, Taipei (live feed only), São Paulo (PDF reports) or Sydney (needs a key).
- **Published figures** (`coupledcarla/data/published_counts.json`, counts.py's `published` source, used where no
  open feed covers the box). Many cities publish their streets' volumes only in documents: council notes,
  zoning-plan and mobility reports, traffic-model tables. The file holds such figures, each with its document, page,
  the value as published and how it was carried to the year (add a city by adding lines, no code). They are matched
  and fitted like counters; the main roads they miss keep their class's typical flow. Eindhoven (2026-12-13): the
  municipality's note on the District-E zoning plan (December 2020) gives the Vestdijktunnel 23,372, the Stationsweg
  10,817 and (derived from its +13 % for 1,702 vehicles) the Vestdijk ~13,100 motor vehicles a day in 2030 from 2017
  counts, Fellenoord 28,010 and the Prof. Dr. Dorgelolaan 17,210 in the BBMA model; back to 2026 at its 1 % a year,
  the Vestdijk carries ~950 cars/h at 17:00 on a weekday, 2.4 times a tertiary road's typical flow (402). Checked and
  not usable without an account or not near: NDW (Dexter needs an account; its open speed feed has no Eindhoven
  sites), Fietstelweek (its download portal is gone), Rijkswaterstaat INWEVA (national roads only; none in the
  centre's box, the A2/N2 is 3 km west), data.eindhoven.nl (no counts).
- **Demand without counts.** `traffic.cars_per_hour: auto` derives the cars per hour from the map: lane-km by road
  class x the median daily flow per lane measured on the counted maps (primary 3,400, secondary and tertiary
  2,600, other 1,000 cars) x the hour's share / the mean trip length, capped at 5,000 cars/h (above that random
  trips jam SUMO's junctions). `auto` is the default everywhere: the config, the map maker, the twin maker and the
  50 city files, scaled by the place's density from CROWD (next). Until 2026-12-26 the map maker and the city files
  wrote one number per size class (900, 2,000 or 3,000 cars an hour over the whole map), which left a small city's
  main avenue without a single car in view (Chernihiv, prospekt Myru). A number in an experiment still wins: the
  studies and the CARLA towns keep theirs, so that their trials stay comparable. On a weekday at
  17:00 (SUMO only, 300 s, 17 maps) the vehicles on the map at once went from 41 to 187 in Chernihiv, 35 to 178 in
  Stellenbosch, 107 to 238 in Cairo and 269 to 655 in Tokyo, at the same mean speed (no jam); maps with open counts
  (New York, London, Lyon, Burlington, Portland, Auckland, Montevideo) hardly change, their counts already set the cars.
  After 10 minutes the first 30 cities hold 131 (Mexico City) to 1,039 vehicles (Tokyo) at a mean trip speed of 15-34 km/h,
  with at most 9 teleports a run. The fullest keep filling after that, as more cars come in than their junctions clear:
  at 20 minutes Mumbai went from 504 to 1,025 vehicles and Athens from 389 to 624, with 40 and 16 teleports. A trial of
  the city files lasts 5 minutes; for a long session there, give a number. The 20 cities added on 2026-12-28 hold 195
  (Casablanca) to 704 vehicles (Tallinn). With `auto` and no counts in reach,
  the main roads carry their class's typical flow (`traffic.class_flows`, `counts.class_flows`): every primary,
  secondary and tertiary edge gets the median daily flow per lane above at the hour's share (x the place's density)
  and SUMO's `routeSampler` routes the cars to match, as on the counted maps; random trips alone spread them evenly
  over every street, so a city centre's arterials looked half empty. A twin's net, built from its OpenDRIVE, has no
  road classes: they come from OSM (Overpass, cached in `real/osm_roads.json`) by position and direction. Eindhoven
  twin at 17:00: 242 main-road edges at ~420 cars/h each, cars on the map at once 285 -> 456.

## Traffic of the place, from CROWD

- **Traffic of the place, from CROWD** (`coupledcarla/crowdtraffic.py`, `traffic.crowd`, data
  `coupledcarla/data/crowd_traffic.json` built by `tools/crowd_traffic.py`). The CROWD dashcam dataset counts the
  unique cars, trucks, buses, motorcycles, bicycles and persons that YOLO tracks in each minute of over 33,000 hours
  of driving footage in about 3,500 localities, by day and by night. Every trial takes from the nearest CROWD
  locality (within 25 km), shrunk towards its country, continent and the world (a locality's tracks plus a few
  minutes at the next level's rate: 5 for bicycles, 10 for persons and buses, 20 for cars and motorcycles, 60 for
  trucks, from leave-one-video-out cross-validation over 76,557 CROWD videos, `tools/crowd_prior_cv.py`; it was 120
  minutes for every class, which predicted held-out footage worse for every class and took Münster's 50 minutes of
  footage, 0.54 bicycles per motor vehicle, down to Germany's level, 0.16; now 0.46):
  - **the mix of the car stream** (`cars_per_hour`: every motor vehicle but the buses): cars, vans and lorries
    (CROWD's "truck" class, 70% vans), motorcycles and scooters in the place's shares, plus 0.4% ambulances,
    police cars and fire engines (`service_share`; COCO has no such class, so this one is not measured);
  - **the cyclists**: `bikes_per_hour: auto` (the default now) is the car stream x CROWD's bicycles per motor
    vehicle of the place (the ratio of tracks is taken as the ratio of flows); open bike counters still win;
  - **random buses** on maps without OSM lines: `buses_per_hour: auto` = the car stream x buses per motor vehicle;
  - **the density**: `cars_per_hour: auto` x (the place's motor vehicles per minute / the median CROWD locality's)
    ^ 0.5, clipped to 0.7-1.4; the hourly profile stays counts.py's (CROWD only tells day from night: the night
    rates apply from 20:00 to 06:00).

  The pedestrians per minute were already CROWD's (`traffic.walkers`, crowdpeds.py). At midday on a weekday (shares
  of the vehicles seen; crowd_traffic.json of crowd-dataset/crowd 354ea3b6, 2026-11-27; `tools/crowd_traffic.py`):

  | Place | CROWD source (footage, segments) | Cars | Trucks/vans | Buses | Motorcycles | Bicycles | Persons/min | Density |
  |---|---|---|---|---|---|---|---|---|
  | Eindhoven (EhvCentre, TU/e) | locality Eindhoven, 171 h, 408 | 71% | 7% | 1.6% | 2.5% | 18.4% | 16.3 | x0.92 |
  | Amsterdam (Dam) | locality Amsterdam, 112 h, 246 | 47% | 6% | 2.3% | 5.9% | 38.3% | 40.4 | x0.90 |
  | Tokyo (Shibuya) | locality Tokyo, 170 h, 347 | 66% | 21% | 6.1% | 2.4% | 5.0% | 24.5 | x0.93 |
  | Salamanca | locality Salamanca, 1 h, 3 (+ Spain, 230 h) | 81% | 8% | 2.8% | 6.5% | 1.7% | 21.4 | x1.02 |
  | Zurich (HB) | locality Zürich, 40 h, 90 | 74% | 10% | 3.5% | 4.5% | 8.4% | 24.3 | x0.90 |
  | Helsinki | locality Helsinki, 197 h, 555 | 83% | 10% | 3.5% | 0.4% | 2.6% | 13.2 | x0.93 |
  | New York (Midtown) | locality New York, 1,902 h, 3,379 | 83% | 12% | 2.5% | 1.0% | 1.9% | 22.4 | x1.19 |
  | Kigali | locality Kigali, 3 h, 5 (+ Rwanda) | 48% | 12% | 2.4% | 33.2% | 3.7% | 74.9 | x1.14 |
  | Chernihiv | locality Chernihiv, 4 h, 27 (+ Ukraine, 460 h) | 80% | 13% | 4.8% | 0.7% | 1.3% | 13.0 | x0.95 |
  | Lyon | locality Lyon, 13 h, 38 | 79% | 10% | 1.9% | 3.0% | 6.0% | 17.7 | x0.97 |
  | London (Westminster) | locality London, 1,181 h, 1,775 | 70% | 13% | 6.1% | 3.8% | 6.7% | 37.4 | x0.94 |
  | Taipei | locality Taipei, 20 h, 49 | 62% | 8% | 3.1% | 25.5% | 2.0% | 23.1 | x1.14 |
  | Ho Chi Minh City | locality Ho Chi Minh City, 75 h, 183 | 27% | 7% | 2.2% | 63.4% | 1.1% | 63.4 | x1.32 |
  | São Paulo | locality Sao Paulo, 250 h, 648 | 79% | 10% | 2.1% | 7.2% | 1.3% | 20.5 | x1.10 |
  | Cairo | locality Cairo, 39 h, 113 | 84% | 10% | 3.7% | 2.6% | 0.2% | 27.3 | x1.40 |
  | Sydney | locality Sydney, 682 h, 1,586 | 83% | 13% | 2.0% | 1.0% | 0.9% | 10.1 | x1.21 |

  **Limits.** A dashcam count is a proxy for flow, not a flow: parked cars and bikes are tracked too (a Dutch
  street's parked bikes count as cyclists), a slow or stuck dashcam sees more of everything, YOLO's "truck" also
  takes vans and pickups and its "motorcycle" scooters and mopeds, and the footage follows main roads and highways
  that a twin's streets are not. Footage of every viewpoint counts, as in CROWD's own tables (Eindhoven's is partly
  filmed from a bicycle on the cycle paths, which sees more cyclists; `--viewpoints 0,1,2` builds a car-dashcam-only
  table: Eindhoven 7% bicycles instead of 18%). So the mix is taken as the visible mix, the density only within
  0.7-1.4 and only where cars_per_hour is `auto`, and the hour's profile is not CROWD's. Rebuild the table after a
  CROWD release with `python tools/crowd_traffic.py --mapping <crowd>/mapping.csv --detections
  <crowd>/analysis_data/detection_counts.csv.gz --crowd-version "..."`.
- **Which vehicles** (`coupledcarla/data/place_vehicles.json`). CROWD says how many cars, trucks and two-wheelers;
  this file says which CARLA models stand in for them, per region (Europe, eastern Europe, Japan, east, south-east
  and south Asia, North America, Africa, Latin America, the world), per country (the taxis of DE, ES, NL, GB, FR,
  CH, FI, RW, VN) and per listed place (Manhattan's yellow cabs, a quarter of its cars; central Tokyo's taxis, a
  fifth): the car body mix where no open register is read (Japan: compact and kei-sized cars and minivans; the US:
  SUVs, pickups, sedans; Africa: SUVs, pickups and minibuses), the taxis and their livery colour, the motorcycles
  and scooters (scooters in Asia and southern Europe, cruisers in the US, commuter bikes for Kigali's moto-taxis), the
  vans, lorries and service vehicles. On CARLA 1.0 every one becomes the closest model that drives there
  (`crowdtraffic.for_server`: the large van, the fire engine, the ambulance, the police car, the four
  motorcycles). A taxi model that is also a private car is its own SUMO type (`<model>#taxi`) and
  gets the livery colour. The demo clips' own cars are chosen to show the range: an electric saloon in Eindhoven, a
  compact crossover in Salamanca, a dark blue Tokyo taxi in Shibuya, a compact hybrid in Eindhoven's rush hour, a yellow
  cab in New York (with service vehicles turned up to 3% to show them), a compact hatchback in Chernihiv, a large SUV in
  Kigali, a small hatchback in Lyon, a full-size and a classic saloon in the CARLA towns. Vehicles are named by kind,
  never by maker (`badges.display_name`; see **No makers' badges** below).

## No logos or brands: vehicles, cyclists, clothes and props

- **No logo liveries** (`coupledcarla/liveries.py`, `data/vehicle_liveries.json`, `traffic.liveries: block`, the
  default; `allow` spawns them, or list blueprint ids to block instead). CARLA paints some models as adverts for
  itself: CARLA 1.0's minibus (`vehicle.fuso.mitsubishi`) carries a large CARLA logo along its left side (seen in
  twin_shibuya and eindhoven_rush_hour, 2026-12-13), and the 1.0 and 0.9 lorries the CarlaCola script, a parody of a
  real drink brand. No real street has them and no brands are shown, so every way a model is chosen (the SUMO
  bridge, `compat.blueprint`'s stand-ins, `crowdtraffic.for_server`'s place mix, the living city's delivery vans)
  skips a listed model for its plain stand-in. That minibus's colour attribute only tints its body (one bodywork texture
  holds the lettering), and CARLA 1.0 has no other bus or lorry, so on 1.0 bus lines run as a plain white passenger
  minibus (the large van with side windows, `vehicle.sprinter.mercedes`, as small-bus services use; the SUMO bus is sized as it) and
  lorries as plain vans. A server without the stand-in keeps the listed model rather than a vehicle of another kind.
  The same list holds the CARLA 1.0 cars whose maker's emblem or name is raised geometry of the body (rings, stars,
  letters: nine of the traffic cars, seen front and rear on the package of 2026-12-22), which the painted-out textures
  below do not reach: `fleet.car_types` gives their share, and their size in SUMO, to the plain compact crossover and
  people carrier. Its `parked` list names the 16 parked-car meshes with one (see [Parked cars](../README.md#parked-cars)).
  **Content without the emblems** (2026-12-23): the emblems, letters and model names are out of those meshes, and the
  lorry's script, the minibus's lettering, the steering wheels' emblems and the "CARLA" plates out of the textures
  (next item), but only in a CARLA 1.0 package built since. Blueprint ids and mesh names stay the same, so the server
  has to say which content it has: that package's prop registry holds one extra prop
  (`static.prop.unbranded_vehicles_1`; the file's `clean_in` names it and the models it frees). `run.py` asks a
  running server before the demand is drawn (`liveries.probe`): with the prop the listed cars, the lorry and the
  minibus drive and park again; without it (an older package, 0.9, no server yet) everything stays blocked. A server
  that a trial starts itself is asked once it is up: its parked cars and stand-ins then use the freed models, the
  traffic drawn before keeps the plain ones. After editing a content tree, `python -m tools.content_marker CONTENT_DIR`
  adds the prop (`--check`, `--remove`), so it is cooked with the meshes. A model is named under `clean_in` only when
  a render showed it clean, front and rear.
- **Many cyclists** (`coupledcarla/bikeriders.py`, `data/bike_riders.json`, `traffic.bike_riders: auto`, the default;
  `stock` keeps CARLA's own three; cyc82, 2026-12-23). A CARLA bicycle comes with its rider in one blueprint, and
  CARLA 1.0 has three, so every cyclist was one of three people. CARLA's pedestrians share the riders' skeleton, so
  `tools/ue_bike_riders.py` (in the editor) puts them, in their own clothes, on the three bicycles in the frame
  colours of the parked ones (black, navy, grey, green, red): 53 bicycles with rider (37 city, 9 racing, 7 hybrid), 29
  people, 37 outfits, 13 of the city bicycles with a crate or panniers (a share we chose, not a count). SUMO keeps
  CARLA's three bicycles as its vehicle types, so demand, logs and results do not depend on the content; only the
  blueprint shown changes. A cyclist gets a rider when it first comes into view and keeps it for the trial; the mix of
  the place says who comes (group, woman or man), and of the riders who are that a new cyclist gets the one least like
  those who came in nearby, then the least used (`bikeriders._least_seen`). Riders follow the place's street mix,
  women and men, the season and the outfit cap, as the walkers do (see [Who the pedestrians
  are](pedestrian_looks.md)), on every map. Ordinary clothes, no helmets, adults only (CARLA's two children are
  too short for these bicycles).
  - *Repeats.* CARLA has 13 grown-up bodies here, four of them white; the 29 people are those bodies in other clothes, some
    with other hair. So a busy Dutch street does repeat them. On Delft's centre with 75 cyclists (24 seeds), of the pairs
    within 30 m of each other 1.2 % are the same rider, 3.8 % wear the same clothes and 12.9 % are the same body.
  - *Which package.* A CARLA 1.0 package built after 2026-12-23 has them and says so by the prop
    `static.prop.bike_riders_1`. An older package shows CARLA's three riders less the hybrid bicycle's, whose jacket has
    a real organisation's emblem on the back: the city bicycle takes its place, so five in six cyclists are the city
    bicycle's one rider there.
  - *Kinds of bicycle in the Netherlands* (`bikeriders.NL_COUNT`), when an experiment leaves `traffic.bike_types` at its
    default: 5,425 ordinary, 2,814 electric and 235 racing or mountain bicycles of 9,121 counted cyclists. **From a
    search extract, not checked in the report** (Goudappel's 2025 field count of
    [bicycle lights](https://open.overheid.nl/documenten/bf013808-e10d-4540-a05f-0f1577dbf34b/file) for the Dutch
    ministry). The other 647 cyclists are of another or an unknown kind: the hybrid bicycle stands for them, which is a
    choice, not a count. A count of lights is probably made in the dark or at chosen sites, when fewer sporting cyclists
    ride; that is not checked either. Electric bicycles are shown as city bicycles (CARLA has no electric one with a
    rider). Other countries keep `traffic.bike_types`, for want of a count.
  - *Hands on the bars.* CARLA steers the riders' wrists to two points on a skeleton that all its two-wheelers share,
    so the hands hung off the bars. Each bicycle's own mesh now has the two points where its grips are (`grip` in the
    table) and its rider the lean that lets the arms reach them (`lean`: nearly upright on the city bicycle, 26
    degrees on the racing one). The farthest the middle of the curled hand gets from its grip during a ride
    (`tools/rider_check.py`) went from 4.2 to 1.9 cm in the median and from 6.6 to 3.5 cm in the worst case. The
    fingers do not close round the city bicycle's grips: they point along the frame and CARLA's hands curl across it,
    so the palms lie on them.
  - *Far away.* CARLA's coarser versions of the walker meshes draw the jacket with the trousers' material, so clothes
    are only exchanged as whole outfits. The yellow jacket of `0026` and `0034` turns dark brown and orange at about
    15 m and is yellow again at 30 m: riders in it keep the full mesh (`near`), and on foot the two are held on every
    package (`data/walker_holds.json`).
  - *Hair.* The balding man's hair (`0045`, `0046`) faces inwards in CARLA's mesh: one looked through its near side at
    the bare head and saw the far side from within; of `0015` and `0016` the far fringe was missing from behind, and
    the sun put white specks on their hair that flickered as they turned. A package with the riders draws both from
    both sides, the second one rougher (no specks), on foot too. The loose hair of `0018` stays a pale halo round her
    head, so she does not ride and is held on every package.
  - `tools/rider_check.py` films every rider close up from all sides on a running server and measures, on the
    skeletons, how far palms and feet are from grips and pedals.
- **No emblems on clothes** (`data/clothes_marks.json`, `tools/clothes_marks.py`, `tools/ue_clothes_marks.py`; cyc82,
  2026-12-23). Every texture of every walker's clothes in the CARLA 1.0 content was exported and looked at. Marks found:
  a real organisation's emblem on the back of a teal jacket (walker `0017`, the hybrid bicycle's rider), police patches
  much like a real city's (`0020`, `0031`), a maker's name on the insoles of `0022`-`0024`, CARLA's own lettering
  (`0021`, `0045`) and letter C, printed and embossed (`0048`, the city bicycle's rider), stars on shoes, and on two of
  the imported walkers a cartoon figure close to a known game's (`0102`) and a maker's name (`0110`). They are
  painted over in the colour and in the normal, roughness and mask maps, where a logo otherwise stays as an embossed
  shape. Packages from before hold `0017`, `0020`, `0031`, `0048`, `0102` and `0110` (`data/walker_holds.json`); CARLA's
  own lettering still walks there on `0021` and `0045`.
- **No makers' badges** (`coupledcarla/badges.py`, `data/vehicle_badges.json`; Pavlo, 2026-12-20: "no real brands").
  CARLA 1.0's vehicles are modelled on real cars, with their makers' ovals, roundels, stars and lettering in the
  textures: on the grilles, boot lids, wheel caps, steering wheels, tyre sidewalls, police door shields, motorcycle
  fairings and bicycle frames. The table lists every blueprint the clips can spawn (all of
  `blueprint_sizes_1.0.json`) and every parked-car mesh (`parked_cars.json`), 60 in all, with a neutral name
  ("large saloon", "small SUV", "taxi") and each badge found on it: 213 in 48 of them, in 60 textures
  (118 texture assets with their normal and ORM maps), plus one badge material slot; one photo-sourced wheel
  cap also carried a parts shop's watermark, painted out the same way. Raised emblems and letters modelled into the
  mesh are taken out of the mesh itself: `data/mesh_badges.json` lists them for 40 meshes (the van first, Pavlo
  2026-12-21; the lorry, minibus, fire engine, nine cars, the taxi, the police car and 17 parked meshes 2026-12-23) as boxes in
  the mesh's own centimetres. An emblem is nearly always its own loose shell laid on a closed body, so `python -m tools.mesh_badges
  pick` finds the shells that lie wholly in a box, with the count they must have, and `tools/ue_mesh_badges.py`
  (in the editor: `dump`, `check`, `write`) deletes just those triangles in every LOD: no hole opens, and slots, UVs,
  normals, skin weights, collision and glass stay. Only the van's grille is open behind its star and gets a plain disc
  there. A mesh whose counts differ is left alone and named; `shells DUMP VIEW BOX` lists the shells of a new one.
  The shape of a car stays as it is. Each badge is painted out in the CARLA 1.0 content itself, so every map and
  every client sees the plain car: in the base colour and its normal and ORM maps (an embossed badge stays in the normal map otherwise),
  only the marks inside the badge's box are found (its colours clustered, and each patch of one colour that does
  not reach the box's edge is a mark, so the UV islands next to it stay) and inpainted from round them (OpenCV
  Telea; `fill` in the table chooses another way where that shows: `clone` lays a clean piece of the same worn panel
  over a large script, `nearest` keeps the edge of two UV islands sharp, `flat` fills with one tone, `grey` takes the
  maker's blue out of a blank oval); a badge material slot gets the plain chrome next to it. Number plates (the place's, randomised) and
  generic TAXI, POLICE and PARAMEDIC wording stay. Code and captions name vehicles by kind: `badges.display_name(id)`
  (the table's name, else the stand-in's, else the kind from the blueprint's size class); blueprint ids are kept.
  Tools, from the repo's top folder:
  `tools/ue_vehicle_inventory.py` (in the editor: every spawnable vehicle's mesh parts, material slots, materials and
  their textures, exported to PNG), `python -m tools.vehicle_badges check INV_DIR` (a vehicle not in the table is
  UNCHECKED; a part, slot or texture named like a logo, badge or emblem that the table does not account for is
  SUSPECT; a badge still drawn is SLOT, HIDDEN or TEXTURE), `tools/texture_wordmarks.py` (tesseract over the exported
  textures in all eight orientations for makers' names), `blank INV_DIR OUT_DIR` (the painted-out PNGs), `backup`
  (the asset files the fixes change) and `tools/ue_vehicle_badges.py OUT_DIR [--dry-run]` (in the editor: re-imports
  those PNGs over the same textures, keeping their settings, and sets the slots). A new vehicle fails the check until
  it is filmed close up (`tools/vehicle_closeups.py`: front, rear, both sides and three-quarter at 2-3 m in daylight,
  `--detail` adds the grille from 1 m and the rear door from 1.5 m, `--badges` films front and rear from 6 m and 2 m,
  `--cockpit` the steering wheel)
  and listed.
- **No brand in our asset names** (Pavlo, 2026-12-20; 2026-12-22). Our own props are named by what they show, never
  after a company: the Dutch subscription bike with a plain blue front tyre is `SM_CC_NL_Bike_BlueTyre` /
  `SM_CC_NL_BikeMen_BlueTyre`. A rename is listed in `data/asset_renames.json` and done in an editor tree by
  `tools/ue_rename_assets.py check|rename` (full editor, `-ExecutePythonScript`: AssetTools renames, every referencer
  is re-saved, the redirectors are fixed up and deleted; `check` also lists each material slot's textures). Scenery
  files built before get the new names before their next trial (scenery feature `neutral_names`, in place); until
  every package has the new names, a server that refuses one spawns the old name (scenery.json `fallbacks`).
  `tests/test_brand_names.py` fails when one of our catalogue names carries a brand word.
- **No CARLA prop that shows a real brand** (brand80b, 2026-12-22). `tools/ue_prop_textures.py` (editor
  commandlet, `-nullrhi`, no render) exports the textures of the CARLA props our scenery spawns to PNG; looked at in
  RGB, seven show a real brand, maker or organisation and are listed in `coupledcarla/data/branded_props.json` with
  why: the CarlaCola vending machine (a parody of a real drink brand, as the lorries above), the road bike (a real
  maker's name on its crank), the advertising post and `SM_Billboard` (a real university's posters) and
  `SM_Billboard1-3` (a poster naming a real landmark tower). `coupledcarla/brandprops.py` keeps them out:
  `scenery.Catalog` leaves them out, so no OSM feature, shared or parked bike picks one; a scenery.json built before
  gets ours in their place (`instead`) or none, and loses fallbacks to them. Vending machines are our own neutral
  `SM_CC_Any_VendingMachine` (plain-coloured goods behind a dark window, no label) and, for OSM
  `vending=parking_tickets`, `SM_CC_Any_ParkingMeter`; a server without them shows none. Shared and parked CARLA bikes
  are its e-bike only (CARLA 0.9 has none, so it places no shared bikes); poster boxes without our local ads use the
  invented posters of `SM_StreetAD02/03`; our ad columns have no stock fallback. CARLA's assets are not changed. The
  textures checked and kept (Vespa, e-bike, street ads, kiosks, ATM) are in the file's `checked`. Post boxes
  (brand80c): CARLA's `SM_MailBox` (an eagle emblem after a real postal service's) is out too; ours is the plain
  `SM_CC_Any_PostBox` (anthracite, blank plate, no postal colours), none without it. CARLA's bus shelter `SM_BusStop`
  keeps its CARLA logo posters as a known gap: `static.prop.mesh` takes no material at spawn time and we have no
  shelter of our own, and a missing shelter is worse. The cyclist `vehicle.diamondback.century` has the crank's maker
  name and stripe blanked through `data/vehicle_badges.json` (its texture `T_RoadBike_Wheels_d`, shared with
  `SM_RoadBike`). `tests/test_branded_props.py`.

## Warm-up and cyclists: demand, cycle tracks and one-way streets

- **Warm-up** (`coupledcarla/warmup.py`, `traffic.warmup_s: auto` = 600 s). SUMO used to start empty: trips entered
  from t = 0 and took minutes to reach the middle of the map, so the first minute of every trial had almost no
  traffic (the Eindhoven drone clip, filmed at 25-45 s: 11 cars and 6 bikes on the whole twin at 30 s, none in
  view). The demand is now made for [0, end + 600 s] and shifted 600 s earlier; a vehicle that would have left
  before t = 0 starts where it would be at t = 0 (the route edge it would have reached at 60% of the limits, a cyclist
  at 4.5 m/s; `departEdge`, a random free place on it), or is left out when it would have arrived. Buses keep their
  timetable. `warmup_s: 0` restores the empty start.
- **Cyclists** (`coupledcarla/cycling.py`, `traffic.cycling`). Bike trips follow the real cycle network: OSM
  bicycle route relations (LCN/RCN/NCN, the Dutch and Belgian knooppunten) and cycle tracks, lanes and cycle
  streets are laid on the SUMO net's bike lanes (cached as `cycling.json`). 70% of bike trips start and end on
  that network, and every cyclist prefers cycle routes and tracks when choosing a route; the rest are random
  trips, so side streets keep their cyclists. Where open bike counters lie in or near the box, `bikes_per_hour` is
  fitted to their typical count for the trial's day type and hour (capped at `max_bikes_per_hour`, 3000: a
  cyclist costs CARLA about 3 ms per tick). Bike edges within 30 m of a shared-bike dock draw three times the trip
  starts and ends (`dock_weight`: Lyon 21 -> 41% of trips starting near a dock, London 18 -> 40%, Taipei 25 -> 48%).

  | Map | Cycle routes matched | Bike-km on cycle routes (random -> cycling) | Counters | Bikes/h at 08:00 weekday |
  |---|---|---|---|---|
  | Eindhoven | 19 (11 knooppunten) | 22% -> 34% | none keyless (NDW needs an account) | 1200 (as set; since 2026-11-28 `auto`: 0.23 per car, ~1,000 on the twin at 17:00) |
  | Lyon | 9 | 11% -> 21% | 6 (Métropole de Lyon) | 3000 (counted 4277, capped) |
  | New York | 14 | 49% -> 70% | 1 (NYC DOT, 8th Ave) | 300, 107 of them entering on 8th Ave |
  | Sydney | 8 | 13% -> 45% | 13 (City of Sydney) | 1503 |
  | Leuven | 9 (5 knooppunten) | 22% -> 27% | 2 nearby (AWV), outside the net | 1200 (as set) |
  | Münster | | 8% planned on cycle routes, 44% on all cycle infrastructure | 10 (Stadt Münster: Promenade 1517/h, Neutor 1081/h, ...) | 3000 at 17:00 (counted 6120, capped; CROWD alone 924) |

- **Cyclists where the driver sees them** (`coupledcarla/bikewindow.py`, `traffic.cycling.window`, on when a
  participant drives). Over the map the bikes are the place's share, but they ride the cycle network everywhere, so
  a driver's few hundred metres can lack them: the Eindhoven twin clip (bikes 20% of the vehicles on the map) had
  no cyclist in its 20 s chase view. Every 2 s the window counts the SUMO vehicles within 40 m of the driver's
  route from 30 m behind to 250 m ahead (or within 150 m of a driver without a planned route) and, when the bikes
  fall short of CROWD's bicycles per motor vehicle times the motor vehicles there, adds SUMO bikes on the bike lanes
  70-250 m ahead, out of every participant's and camera's sight, cycle tracks three times as often as shared lanes,
  each riding to a bike edge 300-1,500 m away; its bikes are taken off again 320 m from everyone (at most 40). A
  lane with no route on from it gets no bike (until 2026-11-29 such a bike rode its lane alone, and SUMO took it off
  at the lane's end: in the TU/e take one vanished at the junction 30 m in front of the car).
- **The real cycle tracks** (`coupledcarla/cycletracks.py`, `map.cycle_tracks: auto`). A twin's net comes from its
  OpenDRIVE, which has the roads but few of the paths beside them (TUeCampus: 3 lanes for bikes only, EhvCentre:
  19), so SUMO's cyclists rode the carriageway. Every SUMO net build now adds OSM's cycle network as bike-only edges:
  highway=cycleway and paths with bicycle=designated (both ways unless oneway), and tracks mapped on their road
  (cycleway[:left|:right|:both]=track) as one-way edges half the road's width + 2.5 m beside it. An end within 14 m
  of a junction whose roads let bikes through is joined to it, so tracks meet the roads at junctions and crossings
  and SUMO's bikes and cars see each other there; netconvert keeps every existing connection of the net (TUeCampus:
  1,096 of 1,096) and guesses the new edges' own. Heights come from the nearest road lane (a track runs beside its
  road), so the bridge draws the bikes on the ground. A two-way track's directions ride 0.6 m either side of its
  centre line, each keeping to the traffic's side (on the one line, oncoming bikes passed 3-9 cm apart, Delft
  2026-12-13). Left out (2026-12-21): tunnels (OSM tunnel=yes and the like; a track's bikes ride at the height of
  the road beside it, so a cycle tunnel came up on the surface), every part inside a baked twin's solid building
  footprints (`twin_buildings.json`, 0.4 m clear: the twin builds Eindhoven station's canopy down to the ground, and
  three bikes rode 2-4 s through it on OSM's Stationsplein cycleway) and every part running on top of a lane the
  OpenDRIVE already has for 6 m or more (SUMO's bikes rode through that lane's cars or oncoming bikes unseen);
  crossings stay. EhvCentre: 14 tunnel ways, 153 m in buildings, 972 m on lanes; TUeCampus: 9, 160 m, 160 m.
  A map-maker twin gets its twin's footprints too (twinmaker copies `<Name>.buildings.json` beside the OpenDRIVE;
  DelftCentre had none, and every check used OSM's `buildings.json`). TUeCampus: 297 tracks, 14.9 km, joined at 41
  junctions; lanes for bikes only 3 -> 484. A net built without them is rebuilt once at the next trial (its build stamp,
  `net_source.json`). The Dutch BGT's cycle paths are surfaces (red asphalt in the scenery), not centre lines, so
  they are not added; OSM maps the Dutch separate cycle paths as their own ways. The bike window and the cycling
  demand (cycling.py's cycle infrastructure) use them like any lane for bikes only.
- **Bikes keep to their bike lanes** (`cycletracks.keep_bikes_on_bike_lanes`, every SUMO net build). A twin's
  OpenDRIVE junctions connect its driving lanes only, so its biking lanes had no way in or out, and the car lanes
  beside them let bikes in too: SUMO's cyclists rode the carriageway next to the red lane (twin_eindhoven, Parklaan,
  2026-12-12). The build now connects each bike lane to every edge its car lanes take bikes to (onto that edge's bike
  lane, else its rightmost lane for bikes) and from every edge that sends bikes onto them, then closes an edge's car
  lanes to bikes where its bike lane goes on to every such edge and every edge feeding bikes onto the car lanes also
  feeds the bike lane; a bike lane that stops keeps its car lanes open. Each step is kept only when the largest
  connected part of the bike graph stays as large. EhvCentre: 76 connections, 29 car lanes on 24 of 645 edges with a
  bike lane closed to bikes, bike routes 568 -> 568 edges. Biking lanes that stopped at a split of the OSM way (the
  Parklaan's ran into the pavement) now run on to the next junction in the twin export (carla-digitaltwins
  `lanegraph._continue_bike_lanes`; EhvCentre 13 -> 6 dead ends, TUeCampus 3 -> 0).
- **Cyclists on their cycle paths** (`coupledcarla/sidepaths.py`, each SUMO net build, after the cycle tracks
  and the bike lanes above). A net made from OpenDRIVE connects driving lanes only, so a separate cycle path stopped at every junction,
  a bike lane inside a road ended where its car lanes went on, and no road led into an OSM cycle track: on Eindhoven
  centre all 621 cycle track edges and 157 OpenDRIVE cycle roads were outside the bike network, and SUMO's cyclists
  rode the carriageway. Each junction now gets the missing bike connections (from a bike-only lane, else the
  rightmost lane bikes may use, into the other edge's; no U-turns, no hairpins between road and path): Eindhoven
  centre's bike network 661 -> 1,289 edges. Then the car lanes of roads OSM tags `bicycle=use_sidepath` or
  `bicycle=no` (the compulsory cycle path beside the road, the Dutch round blue sign) are closed to bikes; the
  OpenDRIVE had lost that (the net from OSM banned bikes on 182 car edges, the net from the OpenDRIVE on none). OSM's
  ways come from the map's `map.osm`, or Overpass for a twin (`real/osm_sidepaths.json`); a car edge matches when its
  middle lane runs along a banned way (within 7 m and 30 degrees) for 60 % of it. An edge is closed only when no bike
  edge drops out of the bike network's largest strongly connected part (where the path beside it does not go
  through, the road stays open), checked once more on the patched net. Eindhoven centre: 235 car lanes on 146 edges
  (7.4 km: Fellenoord, John F. Kennedylaan, Boschdijk, Mathildelaan) closed, 24 edges kept open; the Eindhoven twin:
  bike network 568 -> 1,270 edges, 263 car lanes on 149 edges closed. A net built before is rebuilt once.
  Bus lanes that OSM says bikes share (`cycleway[:side]=share_busway`, the French couloir bus-velo) are opened to
  bikes first, matched by side and direction (the OpenDRIVE's restricted lanes had lost that: Lyon's net from OSM
  let bikes into 79 bus lanes, the one from the OpenDRIVE into none, so SUMO's cyclists rode the car lane beside
  the empty bus lane), then the car lanes beside such a bus lane are closed to bikes, with the same route check
  (Lyon: 64 bus lanes opened, car lanes closed on 49 edges; bikes on car lanes near `lyon_night_rain` 65 % ->
  3 % over five seeds, Münster 93 % -> 34 %, the rest on one-lane streets with no bike lane).
  `tools/traffic_mix_check.py` reports the share of bikes on car lanes near a clip (`bikes_on_car_lanes`).
- **Cyclists both ways on one-way streets** (`coupledcarla/contraflow.py`, each SUMO net build, after the cycle
  tracks). OSM tags a one-way street that cyclists may ride both ways `oneway=yes` + `oneway:bicycle=no` (the Dutch
  "uitgezonderd fietsers" under the no-entry sign, very common in old centres), older data `cycleway=opposite[_lane]`,
  a painted contraflow lane `cycleway:<side>=lane` + `cycleway:<side>:oneway=-1`. A twin's OpenDRIVE has only the
  cars' direction, so SUMO had no way back for bikes there and no cyclist came towards the camera (delft77: Oude
  Delft). Each one-way car edge that runs along such a way in the cars' direction (its middle lane within 6 m and
  30 degrees for 60 % of it; ways from `map.osm` or Overpass, `real/osm_contraflow.json`) and has no bike edge back
  gets one, for bicycles only (`cf_<edge>`): from its end junction to its start, 0.75 m in from the carriageway's
  left edge (the cyclist's right), heights from the road, joined to the same junctions, so bikes and cars see each
  other where they meet there. A way whose contraflow cyclists ride a track or a separately mapped path is left to
  the cycle tracks. Along the street the two edges are tied (`contraflow.json`: car edge, bike edge, carriageway
  width) and a runner hook (`contraflow.Passing`, also in `tools/traffic_check.py`) makes a car meeting an oncoming
  bike keep right and slow to 15 km/h where the free width between them is under 1 m (CROW: 0.85-1 m to pass a
  cyclist at 30 km/h), or stop 6 m before it where it is under 0.3 m, until the bike is past. SUMO's own
  bidirectional edges (sublane model) were tried first and stopped a car and a bike nose to nose for good on 3.0 and
  3.5 m streets, which most of these are. A generated map's net from OSM has these bike edges already (netconvert
  reads the tag): they are paired, not doubled. DelftCentre: 45 bike edges (3.8 km) on 35 of the 46 OSM contraflow
  streets in the box (the other 11 have no car edge in the twin: Oude Delft's middle, Voorstraat's west end, streets
  across the box edge, one two-way in the twin); its bike network grew from 248 to 309 of 597 edges, past half, so
  the cycling demand along the cycle network runs there instead of random bike trips. Eindhoven centre (generated):
  49 of 71 ways have their bike edge back already, 22 are not in the net. Nets built before are rebuilt once at the
  next trial (`net_source.json`).

## Speed limits, the participant's car and level of detail

- **Speed limits and driving style** (`coupledcarla/urbanspeeds.py`, `coupledcarla/speeds.py`). Where OSM gives a
  road no `maxspeed`, netconvert would use its rural defaults (100 km/h on trunk, primary and secondary roads, 80 on
  tertiary: 61 edges of Midtown Manhattan, 218 around Taipei Main Station, 189 in Cairo). The map build gives these
  roads the country's legal urban default instead, in SUMO's net and CARLA's OpenDRIVE alike (`map.urban_speeds:
  auto`; `urban.typ.xml` in the map folder): 50 km/h in NL, BE, FR, NC, AU, NZ and elsewhere, 30 mph in the UK,
  25 mph in US cities, 60 in ZA and EG, 40 in RW, 45 in UY, Brazil and Argentina by road function, Japan 60 and
  Taiwan 50 with 30 on residential streets. Mapped limits stay as tagged; speeds are only lowered. A road a twin's
  OpenDRIVE gives no speed (TwinModel writes one only where OSM tags a `maxspeed`; a Dutch 30 zone is signed at its
  entrances) takes in SUMO's net the highest limit of the tagged roads it meets (`coupledcarla/junctionrules.py`, in
  netsmooth's pass; only lowered, and parking lanes and footways keep theirs): the TU/e campus service road De
  Lampendriessen went from 50 to 30 km/h, 86 roads there, 155 in Eindhoven, 19 in Salamanca, 233 in Shibuya.
  Right-before-left junctions for equal roads are planned there too but off: in SUMO-only runs Salamanca's
  deadlocked (teleports 2 -> 28) and Shibuya's left-before-right crashed SUMO 1.28. Maps built
  before get the same limits per trial through variable speed signs (`traffic.speed_limits: auto`). CARLA's own
  drivers read limits only from speed-limit signals, which netconvert does not write. Where open speed
  measurements cover the map (`traffic.speed_factor: auto`), the cars' speed factor is fitted in SUMO-only runs so
  that simulated spot speeds match them (`tools/speeds_check.py --calibrate`, `data/speed_calibration.json`):
  Portland (PBOT speed counts, factor 0.91, MAPE 36.6 -> 32.7%), Taipei (live detectors, 1.06, 44.2 -> 30.1%),
  Montevideo (video detectors, 0.80, 24.4 -> 13.1% at night; daytime congestion SUMO does not make). Eindhoven's
  NDW floating-car speeds check the default (median simulated / measured 1.01). Elsewhere N(1.0, 0.1) in [0.8, 1.2].
- **Interaction.** The participant's car is mirrored into SUMO each tick (`moveToXY`), so SUMO vehicles brake
  for it, queue behind it and yield to it.
- **Level of detail.** SUMO simulates the whole map; a SUMO vehicle exists in CARLA only within
  `simulation.lod_radius_m` (250 m) of a participant and is removed beyond 280 m. A drone pilot's camera looks far
  beyond that from 50 m up: the ground point its gimbal ray meets (30-220 m ahead, `drones.look_points`) counts as
  a participant too, for SUMO's vehicles, the parked cars and the frame log, and a bot pilot's crowd is planned
  along its flight and where its camera will look (`drones.path_points`).

## Road users of the place

### The city, the street, how it is applied, and walkers near the camera

1. **The city.** CROWD counts the unique persons, cars, trucks, buses, motorcycles and bicycles that YOLO tracks in
   each minute of dashcam footage of each locality, by day and night (`tools/crowd_traffic.py` ->
   `data/crowd_traffic.json`; pedestrians' speeds, crossings and jaywalking: `data/crowd_pedestrians.json`). A trial
   takes the nearest locality's rates, shrunk towards its country, continent and the world where footage is short
   (see "Traffic of the place, from CROWD" above).
2. **The street.** CROWD's segments carry no position, so they cannot tell a campus from a ring road in the same
   city. `coupledcarla/landuse.py` therefore looks at OpenStreetMap around the participants' spawns, routes (every
   80 m) and drone flights (Overpass, cached in `maps/<name>/real/landuse.json`) and gives each point a place type,
   first match in this order; the trial takes the most common one (`traffic.local.type` fixes one):

   | Place type | OSM evidence | Walkers | Cyclists | Motor vehicles | Buses | Lorries | Basis |
   |---|---|---|---|---|---|---|---|
   | campus | inside amenity=university/college, landuse=education | x2.5 | x2.5 | x0.3 | x1.0 | x0.5 | [1], [3], [4] |
   | pedestrian_zone | highway=pedestrian (area or 30% of the streets within 150 m), place=square | x3.0 | x1.0 | x0.1 | x0.5 | x0.3 | [2], [4] |
   | station | a railway or metro station within 250 m | x2.5 | x1.5 | x0.9 | x2.0 | x0.6 | [1], [2], [3] |
   | shopping | 150+ shops per km2 within 150 m, or landuse=retail | x2.0 | x1.2 | x0.8 | x1.0 | x1.0 | [1], [2] |
   | industrial | landuse=industrial | x0.3 | x0.5 | x0.9 | x0.3 | x2.5 | assumption |
   | residential | landuse=residential, off main roads | x0.6 | x0.8 | x0.5 | x0.5 | x0.5 | [1] |
   | arterial | within 30 m of a trunk, primary or secondary road | x0.5 | x0.6 | x1.4 | x1.2 | x1.3 | assumption |
   | urban | anything else: CROWD's city mix as it is (its footage is mostly of central streets) | x1 | x1 | x1 | x1 | x1 | reference |

   [1] Ewing & Cervero (2010), Travel and the built environment: a meta-analysis, J. Am. Planning Assoc. 76(3);
   [2] Schneider, Arnold & Ragland (2009), Pilot model for estimating pedestrian intersection crossing volumes,
   TRR 2140; [3] KiM (2023), Fietsfeiten: nieuwe inzichten; [4] CROW (2016), Ontwerpwijzer fietsverkeer. The
   multipliers follow the direction and rough size these sources report; they are not measured for each place, so
   a place's own pedestrian or bike counts (where open: NYC DOT, City of Sydney, the bike counters of cycling.py)
   win. Table: `coupledcarla/data/landuse_mix.json`.
3. **Applied.** Walkers: the crowd's walkers per km of kerb (crowdpeds.py, 14 at the world's CROWD rate x the city's
   rate) x the walkers' multiplier (and its max_count up to twice). Cyclists: the bike window keeps CROWD's bicycles
   per motor vehicle x the cyclists' multiplier around each driver, and at least the bikes per km of
   route that go with the crowd's walkers at CROWD's bicycles per person x the cyclists' multiplier. Motor vehicles:
   the main roads inside a campus or pedestrian zone carry their class flow x the motor multiplier
   (counts.class_flows); SUMO's demand elsewhere is the city's.
4. **Near the camera.** The crowd window plans its walkers along the route from 50 m behind to 300 m ahead. Its near
   field (50 m behind to 120 m ahead, `traffic.walkers.window.near_m`) is filled first: when it holds fewer walkers
   than its kerbs call for at the local density, walkers from farther away (out of every window, then far ahead in
   one) are moved into it, but only to spots where neither a participant nor a film camera sees them (livingcity's
   hidden(): the camera's frustum to 110 m, 45 m around participants), so they walk into the picture from beside or
   behind it or round a corner instead of popping up. Other new walkers appear from 120 m ahead (was 200 m), just
   beyond the picture. The bike window adds its bikes the same way, wherever nobody sees them, from 20 m, on cycle
   tracks first, and fills its own near field first (`traffic.cycling.window.field_m`): bikes on lanes that run along
   the route, placed out of sight beside or behind the camera and routed 250-450 m on along it, so they ride past the
   camera into its picture, as cyclists overtake a car. Half of its other bikes (`oncoming_share`) start ahead on a
   lane running against the route and are routed back to a bike lane 150 m behind the driver (`back_m`), so cyclists
   also come towards the camera and pass it; before 2026-12-12 they all rode random trips, and the Delft canal take
   had 12 bikes in its window and none on its own street in 20 s. The near field gets the same share of oncoming
   bikes where a lane on the driver's own street runs against the route (a contraflow street's bike edge, below):
   they start on the piece of that lane in the field that nobody sees and ride back past the camera (to a lane
   75 m or 40 m behind when nothing lies 150 m behind). In a SUMO-only replay of the Delft canal clip's ride (no
   CARLA) 5 bikes came down Oude Delft towards the cyclist and passed it in 20 s; before, none. Before 2026-11-29 the TU/e clip had its campus crowd 180 m and more ahead of the car.

   Checked without rendering on lin5080 (CARLA 1.0, `-nullrhi`; 40 s of each clip's drive, its chase camera's
   frustum up to 50 m, unique road users per minute; `tools/traffic_seen.py --max-m 50`), against CROWD's persons and
   bicycles per minute of the city x the place type's multipliers (a dashcam's tracks are a rough reference for what
   a camera near the road sees):

   | Clip | Place type (evidence) | Walkers/min: target, before -> after | Cyclists/min: target, before -> after |
   |---|---|---|---|
   | twin_tue_campus | campus (inside the TU/e university area) | 41 (16.3 x 2.5), 12 -> 31.5 | 28 (11.3 x 2.5), 0 -> 7.5 |
   | twin_eindhoven | urban (Kennedylaan and Parklaan are tertiary through streets) | 16 (16.3 x 1), 16.5 -> 18 | 11 (11.3 x 1), 4.5 -> 10.5 |
   | twin_salamanca | pedestrian_zone (2.5 km of pedestrian streets within 150 m) | 64 (21.4 x 3), 12 -> 93 | 1 (1.1 x 1), 0 -> 0 |

   The campus's cyclists stay short of their target near the camera. With the OSM cycle tracks in SUMO's net (above)
   and the bike window's near field, TU/e's bikes ride the tracks beside De Zaale (on the ground: their height within
   0.0 m of the car's, none appearing inside the camera's picture), but a 40 s window still counts 3-7.5 moving cyclists
   a minute within 50 m (28.5 in the whole picture). CROWD's 28 a minute for a Dutch campus counts every tracked bicycle,
   parked ones included (a campus has thousands in its racks); moving bikes alone at that rate past one camera would
   take some 1,700 an hour on one path, a lecture-change peak rather than the hour's mean.

## Smooth traffic and clip QA

### How the driven path is smoothed, and what is checked between frames

SUMO moves each vehicle's front bumper along its lane's centre line, and netconvert's lanes have kinks, junction lanes
drawn as straight chords and sideways jumps where a road widens, so CARLA vehicles copying that pose jerked (83 % of
SUMO vehicles in 19 cities had a moment over 4 m/s²). `map.smooth_net` (netsmooth.py, map.net.xml only) redraws
junction lanes as curves inside the junction, joins each junction lane to the lanes before and after it (where
netconvert had cut a road back, the OpenDRIVE junction lanes ended up to 121 m short of it and SUMO's pose jumped the
gap: on CARLA's lane of the cut-back road), rounds lane corners (≤ 0.5 m), drops sharp lane shifts that have a
straighter alternative, and slows turns and bends to about 3 m/s²; a lane that netconvert ran on past the start of
the lane after its junction is trimmed back to 1 m before it (Hoek van Holland's edge -1323 ended 1.15 m beyond the
0.2 m edge -1350, and SUMO swung a scooter 180° and back there in 0.6 s), and a lane that runs on past its own
edge's end over another road's lane is cut back to that end, with its junction lanes redrawn from there (Eindhoven
centre's -5933 ran on 41.8 m through Kennedyplein over the start of -5662: SUMO's ego, waiting at the light at its
end, stood on the cars queued there, and in CARLA the autopilot car drove into them). Bikes ride at their own top
speed (drivermix's speedFactor 1.5 on the road's limit), so junction lanes that turn slower than 25 km/h give the
bike class a limit of the turn's speed / 1.5 (an edge type with a `<restriction>`): on the TU/e twin a bike took
junction 1202's 4.2 m/s left turn at 5.6 m/s (4.1 m/s² on its 7.5 m radius) and its CARLA bike swung 2.2 m wide
and swerved back at 6.9 m/s²; over two minutes of that trial the bikes' 99th percentile lateral acceleration in
junctions fell from 7.4 to 4.5 m/s² (95th 3.6 -> 2.9). `python -m coupledcarla.mapbuild <experiment>
--sumo-net` rebuilds a net. `simulation.smooth_paths` drives cars and bikes in CARLA along a smoothed copy of their
SUMO path (a bicycle model aiming 0.6 s ahead on the lanes they will take); the participant on the SUMO driver gets
gentler limits (in the Eindhoven rush hour clip its peak lateral acceleration fell from 22.2 to 1.4 m/s²). Buses keep
SUMO's pose, with CARLA's measured 3.18 m width in SUMO. `traffic.driver_mix` gives every SUMO driver their own time
gap, gaps, acceleration and lane-change eagerness, and Dutch bikes e-bike speeds (27 % e-bikes, KiM 2023).
`tools/traffic_check.py` reports a SUMO-only run against targets from the literature; `tools/crowd_validate.py`
compares the crowd's crossings with CROWD's. Demo clips are checked before encoding (`tools/clip_check.py`, also run by
`make_videos.py`, `--force` to override): overlapping bodies, vehicles in buildings, swerves, jumps and pop-ins in
view, SUMO teleports and collisions, camera shake, and camera frames that never came (each repeats the one before
and is logged; over 1 % of the clip or three in a row stop the encode). It leaves out bodies more than 3 m apart in
height (an expressway over the street) and walkers passing a standing vehicle (only touching it counts). The **lens** check blocks a clip in which another road
user comes within 0.5 m of the camera, or within 1 m in front of it where its body fills the picture (a crowd walker
stepping across a pedestrian's eye camera; the rider's own vehicle does not count). Follow cameras steady their target's position and view direction
(`pos_smooth_s`, `turn_smooth_s`). Bicycles may turn tighter than cars (1.7 m radius against 4.5 m), and a body that
starts again at SUMO's pose while SUMO's own vehicle did not jump glides over within 0.8 s (2026-12-23: at a corner of
0.2-0.4 m long edges in Delft bikes left SUMO's path 3 m wide and hopped back in one tick, up to 3.8 m; replayed over the
two clips' SUMO tracks 47 such hops became 2). A SUMO vehicle held back by something in CARLA (a kerb, a pole, another body) is placed with physics off for a
while and slides back onto its SUMO pose (at most 0.2 m and 4° per tick) instead of jumping. Cars and bikes whose trip
starts within `simulation.depart_hide_m` (60 m) of a participant or free camera are left out, so nothing appears out
of nowhere in front of them. The clip QA counts a vehicle as inside a building only where the scenery shows one, holds
a drone's own camera to 0.3° (it turns with the drone), and reports SUMO's collisions without blocking (their visible
part is an overlap, which blocks). Jumps out of view are not checked, but `tools/pose_jump.py <trial> --jumps` lists
every one-tick jump of a SUMO vehicle in `frames.csv` beside SUMO's own track (`sumo/sumo_fcd.xml.gz`, 10 Hz), step by
step, and says whether SUMO moved or only the step into CARLA did. It found a car and three bikes in the Hoek van
Holland replay turned round by 150-170° in one tick just onto a junction lane: crawling at 0.1 m/s, SUMO's front
drifted 0.6 m backwards against its heading and the smoothed body took that for its direction of travel; below 0.5
m/s it no longer does (2026-12-05). A clip cut between cameras (`edit: cut`) is checked one shot at a time, each camera
over the part of the window it is on screen (2026-12-14; checked as one take, every cut was a pop and an exposure step,
a calm shot between moving ones counted as frozen, and the whole window was judged by the first camera). "In view" also
means inside the frame's top and bottom edges where a body's height is known: a camera 18 m up and a few degrees down
does not see the ground under it. The realism guard is applied to every film camera: once CARLA's own street furniture
was switched off, the Hoek van Holland station camera (10 m up) showed 46 % sky, 21 % grass and 17 % road, an empty
world to the guard, and was raised (18 m and a 70° lens; 25 m and 55° for the replay).

**What the renderer does between frames** (`coupledcarla/clipframes.py`, run by `make_videos.py` on the frames it
encodes and by `tools/clip_check.py <clip> --frames [--sheets DIR]`; numpy and Pillow, no CARLA): the logs cannot
show a level of detail or a prop popping in, a texture streaming in sharp, a shadow or lamp flickering, an
auto-exposure jump or a frame the server delivered twice, so the frames are checked too. Each frame is cut into
blocks (40 px of a 1280 px frame) and each block is searched for, coarse to fine, in the two frames before and after
it. A block found in neither frame before but in both after (or the reverse) where the motion around it is smooth
and the block is otherwise calm is a **pop** (an object or detail appearing or vanishing, a car or walker
teleporting, which pops out in one place and in at another); a block whose brightness steps away from both
neighbours the same way while they agree is a one-frame **flicker**, and spikes of alternating sign frame after frame
in one place a **shimmer**; the whole picture's brightness changing by more than about 3.5 % in one frame while the
frames around it change slowly is an **exposure** jump; frames equal to the one before in a moving picture are
**frozen** (blocking as for camera frames that never came: over 1 % of the clip or three in a row; a pop just after
frozen frames is the freeze's). Uncovering the background behind a moving car, a lamp post or tree trunk passing in
front of a facade, near branches and periodic facades find a block on one side only too, so blocks on an occlusion
edge or in places that keep changing are not judged. The limits come from the CARLA 1.0 clips filmed on 2026-12-05
(all pass) and from pops, flicker, shimmer, exposure steps and frozen frames injected into windows of them (18
windows, 9 clips): blocking pops score from 50 (an object of 140 px in a 1080p frame is caught 12-15 times in 18,
one of 80 px is reported 13 times in 18 and blocks 4-5 times), a 10 % darker region for one frame 18/18, shimmer
14-18/18, exposure steps of 6 % and more 18/18, frozen frames 18/18, and nothing blocks in the clean windows except
real repeated frames. `qa.json` holds both reports with frame numbers (log problems too), `work/<clip>/frame_qa/` a
contact sheet per frame problem (frames k-2 .. k+2 with the region outlined, and a zoom of k-1, k, k+1);
`--no-frame-qa` skips it. Small pops (a walker 0.3 m up at 40 m) stay for the log checks. Where a change on screen
is intended, a clip leaves that place out of the pop and flicker checks only: `frame_qa: {ignore_regions: [...]}`
in `clips.yaml`, each a box `[x0, y0, x1, y1]` in fractions of the frame, or `{view: av_passenger, box: [...]}` in
fractions of one station view, placed by the grid layout. The AV's roof eHMI pulsing in its passenger's view
(`crossing_four_views`, `robotaxi_passenger`, `town10_four_views`) is the case it was made for. A view box may add
`t: [t0, t1]` (trial seconds) to be left out only then: the AV's front light bar in the pedestrian's view while it
stands in front of her (`crossing_four_views`). Everything outside the boxes, and exposure and frozen frames
everywhere, are judged as before.

### Checks on the filmed car and on near misses

The filmed car itself is checked too (2026-11-29: a clip passed QA with its car 29 m under the road for all 20 s): the
QA fails a clip whose camera's car is underground, never moves, stands still for more than half the window
(`qa: {max_still_share}` per clip) or left its road. The SUMO driver's car waits for its `hold` under its spawn and
SUMO inserts it only where it fits, so the driver clears its insertion spot of SUMO's own vehicles first and, while it
is still pending, a longer stretch, then lets SUMO pick a free place or lane (`coupledcarla/egostart.py`); a camera on
a vehicle starts only once that vehicle is on its road and has moved (the clip then starts up to `film.max_wait_s`
later; `film.json` and the QA use the real start). Chase cameras follow a car's measured velocity (a car the bridge
places reports none: the camera bounced 27 cm every 0.5 s in Salamanca), keep the scenery's trees (trunk and crown
from each mesh's size) off their boom by a smooth dolly in and down, and see walls 0.6 s ahead so the boom pulls in
smoothly. A drone bot turns at most 25°/s (`bot.max_yaw_deg_s`). Every clip has a local time (its `time`, else the
clock time or word in its `when`), and the sun is computed in the place's own time zone. Left-hand twins (OpenDRIVE
`rule="LHT"`) get a SUMO net built with `--lefthand`: netconvert reads OpenDRIVE as right-hand traffic otherwise, and
SUMO's cars drove on the right in Shibuya. A trial's clean-up runs while the server is still synchronous (actors
destroyed in one batch): an asynchronous server answers one call per rendered frame, and the busy Shibuya twin hung
16 minutes after the trial.

**Near misses between road users** (`clipcheck.interactions`, QA check `conflict`, `tools/interaction_check.py` over
trial logs, `tools/sumo_conflicts.py` over a SUMO-only run): a car, bus or bike passing another road user with less
body clearance than the pair's limit (car-bike 0.5 m, car-walker 0.4 m, car-car 0.3 m, less past one standing) at a
relative speed over 2.5 m/s, or on a collision course (the bodies moved on at their velocities touch within 0.7 s);
queues, slow passing, traffic meeting in its own lanes and road users on different levels are not conflicts.
Velocities come from positions 0.2 s apart (a walker's animation moves it in small jumps that read as 20 km/h from one
tick to the next). The QA
fails a clip with one in view, and its body checks now know CARLA 1.0's vehicle sizes. The first case: in the TU/e
clip a car merged past a cyclist at 30 km/h with 0.2 m to spare. SUMO's sublane model lets a car pass a bike, or
merge beside it at a junction, whenever the two bodies fit in the lane (minGapLat changes nothing there), so a SUMO
bike is now 0.5 m wider on each side than its body (`drivers.BIKE_SIDE_M`): cars stay behind a cyclist in a lane they
share unless there is room for that space. SUMO-only, 120 s: car-bike near misses 143 -> 4 on the TU/e net, 133 -> 15
in Eindhoven, 31 -> 7 in Shibuya.

**The filmed car's own checks** (`clipcheck.ego_problems`). "Underground" compares the car with the road users around
it, but never with drones or birds. In crossing_four_views, av1 and the pilot's drone 26.6 m up were the only two
actors within 40 m, and the median of the two put the driver "22 m below the road". A car standing within 60 m of a red
or amber light (frames' `next_tl_state`) is waiting, not stranded, so "stands still" and "never moves" leave it out.
`tools/behaviour_audit.py --clip NAME --trial DIR` audits a clip's behaviour from its trial logs without a server:
the clip QA plus walkers stuck, overlapping or walking on the road outside crossings, walkers below the surface,
bouncing vehicles, and vehicles stranded behind walkers.
