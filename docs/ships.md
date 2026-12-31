# Ships in Coupled CARLA (design)

Status: AI ships on routes, AIS replay and generated ship traffic are in (since 2026-11-27); a participant steering a ship
from her bridge has a first version (2026-12-26, "Steering a ship" below). The ship passenger is still to do.

Decision (Shadab, 2026-11-27): the first use is **ships seen from the shore**. Participants stay on land (driver,
pedestrian, cyclist, AV passenger) and the ships are AI. Steering a ship from its bridge came second (Shadab,
December 2026).

## Goal

Ships as a new kind of actor, sailing on the water of a map, the way drones fly above it:

- AI ships sail routes past the participants, with realistic manoeuvring, lights and sound;
- several hull types, starting with the two standard research hulls **KVLCC2** and **KCS**, with more added as
  parameter sets;
- every ship is logged like the drones are (its own CSV next to `frames.csv`), and in `frames.csv` while near a
  participant, so the analysis sees it;
- later: a participant steers one from a station (helm and engine telegraph, a view from the bridge).

## Why it fits: the drone pattern

Drones (`drones.py`, `dronemodel.py`, `droneinput.py`, `droneplan.py`) already solve the hard parts:

| Drones today | Ships would do the same |
|---|---|
| Motion from an engine-free numpy model (`dronemodel.Fleet`), not CARLA physics | `shipmodel.py`: an MMG manoeuvring model, vectorised over all ships |
| Integrated on the host; each tick the pose goes into the tick's batch as `ApplyTransform` | Same: `ShipWorld.step()` before `sync.tick()`, pose queued with `carla_sim.queue` |
| Three looks: content-pack blueprint, `static.prop.mesh` with a mass (kinematic), simple shapes on 0.9.16 | Same three, with hull meshes generated from public hull geometry |
| Participant kind `drone`; station sends sticks, host moves the station's camera | Participant kind `ship`; station sends helm and telegraph, host moves the bridge camera |
| AI drones on missions (`drones.missions`) | AI ships on routes (`ships.routes`) |
| `drones.csv`, `drones.check_config` in the validator | `ships.csv`, `ships.check_config` |

A moving `static.prop.mesh` needs a mass to be movable after spawning (README, Lessons learned); `drones.visual`
already does this with physics and collisions switched off. A 320 m hull works the same way.

## Ship motion model (`coupledcarla/shipmodel.py`)

The MMG standard method (Yasukawa & Yoshimura 2015, *Introduction of MMG standard method for ship maneuvering
predictions*, J. Mar. Sci. Technol. 20(1), 37-52): three degrees of freedom (surge, sway, yaw), with the forces
split into hull, propeller and rudder parts.

- **State per ship:** position and heading in the earth frame, surge u, sway v, yaw rate r, rudder angle,
  propeller revolutions.
- **Hull:** resistance and the manoeuvring derivatives (X'vv, Y'v, Y'r, N'v, N'r, ... up to third order).
- **Propeller:** thrust from the open-water curve K_T(J), with the wake fraction and thrust deduction.
- **Rudder:** normal force from the effective inflow (flow straightening, propeller race), with the hull-rudder
  interaction factors (t_R, a_H, x'_H).
- **Actuators:** the rudder turns at a limited rate (2.32 deg/s, the SOLAS 35-to-30 degrees in 28 s rule) up to
  +-35 deg; revolutions follow the telegraph with a first-order lag.
- **Integration:** RK4 at the host tick (0.02 s) or a few sub-steps; ships are slow, so this is cheap.
- **Environment:** deep water with a uniform current, wind and the mean wave drift (done 2026-11-27); see
  "Wind, waves and current" below. Shallow water, bank and ship-ship interaction: later, if a
  study needs them.

Hull types are dataclasses like `dronemodel.Airframe`, with a `PRESETS` dict:

| | KVLCC2 (tanker) | KCS (container ship) |
|---|---|---|
| Lpp | 320.0 m | 230.0 m |
| Beam | 58.0 m | 32.2 m |
| Draught | 20.8 m | 10.8 m |
| Block coefficient | 0.810 | 0.651 |
| Design speed | 15.5 kn | 24 kn |
| MMG coefficients | Yasukawa & Yoshimura (2015), full set | to be sourced (published MMG sets from SIMMAN captive tests) |

The particulars come from the SIMMAN workshop pages; the coefficients must be copied from the papers with their
reference in the code, not typed from memory. A third hull (for example a ferry or an inland barge) is one more
preset, once its coefficients are published.

**Status of step 1 (2026-11-27):** `coupledcarla/shipmodel.py` and `tests/test_shipmodel.py` (38 tests with
current, wind and waves, 2 s, no CARLA). KVLCC2 coefficients are copied from the paper's Tables 1 and 3 and Sect. 5.1. The propeller position
x'_P is printed only in a figure, so it comes from the MIT-licensed shipmmg project's KVLCC2 example (-0.690).
Against the paper's own calculation for the 7 m model (Tables 4 and 5): turning advance and tactical diameter
4-8 % smaller, zig-zag overshoot angles within 1.6 deg, the same port/starboard asymmetry. Full scale meets the
IMO criteria, but turns about 17 % tighter than the paper's full-scale run (3.0 vs 3.6 L). That is because the
paper's full-scale resistance (Schoenherr extrapolation) is not published, so the model's R'_0 = 0.022 is kept.
The ships are a small list of scalar models, not a vectorised fleet: there are few of them.

### More ship types (wanted: catamarans, cruise ships, ...)

Each type needs a full set of MMG coefficients. Two routes:

1. **Published sets** (best): KCS and KVLCC1 (SIMMAN), the ONR tumblehome, and others in the literature. Few
   exist for catamarans or cruise ships, and catamarans have two hulls, two propellers and two rudders, which
   needs the twin-propeller, twin-rudder form of MMG.
2. **Estimated from main particulars:** empirical regressions give the hull derivatives from L, B, d and C_b
   (for example Kijima et al. 1990 for the linear and nonlinear derivatives, Clarke et al. 1983 for the linear
   ones). That gives any hull a plausible behaviour, including a cruise ship, at the cost of accuracy. Such hulls
   would be marked "estimated" in the preset's source and in the logs, as the scenery marks generated objects.

What each candidate needs, to be sourced before coding (papers, with the tables copied, not values from memory):

| Type | Example | Route | Notes |
|---|---|---|---|
| Container ship | KCS (230 m) | published (SIMMAN captive tests) | single screw, like KVLCC2 |
| Cruise ship | a generic 300 m cruise ship | estimated, unless a published set is found | twin screw, twin rudder, large windage |
| Catamaran | a fast ferry (40-100 m) | published twin-hull sets are rare: search first | twin hulls; waterjets on many fast ferries |
| Ferry / RoPax | a published RoPax set, if any | published or estimated | twin screw; also the ship passenger's first ride |
| Inland barge | for canal scenes | published inland-vessel sets exist (shallow water) | shallow water matters on canals |

Looks for each type come from the same mesh tool (step 5): hull and superstructure from the main particulars.

### Wind, waves and current

What can be added to the MMG model, in order of cost:

- **Current** (done 2026-11-27): `Environment(current_mps, current_to_deg)`. The ship's u, v_m are through the
  water, so the hull, propeller and rudder forces are unchanged and the current only adds to the track over the
  ground: exact for a uniform, steady current, and tested that way. A field along a river (speed varying with
  position) is a later extension.
- **Wind** (done 2026-11-27): `Environment(wind_mps, wind_from_deg)`, wind at 10 m from the meteorological
  direction, like Open-Meteo's `wind_speed_10m` / `wind_direction_10m`. Forces from Blendermann (1994), whose
  parameters cover 17 ship types (tanker, container ship, ferry, passenger liner, speed boat, ...), as tabulated in
  Fossen's MIT-licensed MSS toolbox; each hull carries a `Windage` (frontal and lateral areas, length overall,
  centroid of the lateral area). KVLCC2 uses the areas reported for it by Yasukawa et al. (2018) (frontal 1161 m²,
  lateral 4258 m², superstructure estimated; their full text is paywalled, so these were checked only against the
  hull's freeboard of 9.2 m plus an aft accommodation block); Loa and the centroid are estimated. The relative wind
  uses the ship's velocity over the ground. In Beaufort 9 (22.7 m/s) a head wind costs about 0.8 kn at fixed
  revolutions, and a beam wind gives about 0.4 deg of drift with about 2 deg of check helm. The autopilot has an
  integral term so it holds its heading in steady wind. Wind from the trial's own weather: `wind_mps: auto`
  (`ships.py`, Open-Meteo's values as `set_weather`).
- **Gusts** (done 2026-12-05): `Environment(gusts=True, gust_seed=...)`, or `gusts: true` under a ship config's
  `environment`. The wind's speed varies about `wind_mps` (taken as the 1-hour mean at 10 m) after the NPD (Frøya)
  spectrum of DNV-RP-C205 2.3.4.10, as a seeded sum of 160 sinusoids between 1/600 and 0.5 Hz (Shinozuka's
  method), along the mean wind only, in time only (each ship on its own clock). Turbulence intensity 7 % at 5 m/s,
  9 % at 10 m/s and 11 % at 20 m/s; the strongest 3-s gust in an hour about 1.25 times the mean. In a 20 m/s beam
  wind the KVLCC2's heading then wanders by a few tenths of a degree about the autopilot's course instead of
  holding it. Off by default. Checked against KNMI's hourly data for Hoek van Holland (station 330, 10 m, 51,408
  hours 2021-2026): the hour's highest 3-s gust is 1.38-1.40 times its mean from 5 to 15 m/s (1.44-1.50 with the
  wind from the sea, 1.29-1.40 from the land), and the NPD spectrum's 1.20-1.31 is too calm there below 15 m/s (it
  was fitted to strong winds offshore; at 20 m/s 1.34 against 1.32). `gust_ti` scales the gust to a turbulence
  intensity, the spectrum's shape kept: 0.134 (`GUST_TI_HOEK_VAN_HOLLAND`) gives 1.40 at 5, 10 and 15 m/s. The
  fleet clip's experiment has gusts on at that intensity (2026-12-05).
- **Waves, effect on the course** (done 2026-11-27): the mean wave drift in a long-crested JONSWAP sea (peak
  factor 3.3), `Environment(wave_hs, wave_tp, wave_from_deg)` with Open-Meteo marine's conventions. Along the ship:
  the added resistance in regular waves of IMO MEPC.1/Circ.850/Rev.3 (2021, appendix to appendix 2; the SNNM
  method of Liu & Papanikolaou), a motion part (head to beam seas) and a reflection part per waterline segment,
  integrated over the spectrum. Checks: the head-sea curve peaks at a wave length of about one ship length and
  levels off at about 2 in short waves, as KVLCC2 tank tests show; in head seas x 1.3 (IMO's allowance for
  spreading) it is within 10 % of IMO's simple formula at Beaufort 7-9. Across the ship: an estimate, not from
  IMO: full reflection on the side (1/2 rho g A^2 per metre) in short waves, with IMO's draught factor; it is an
  upper bound, and gives KVLCC2 about 3 deg of drift in Hs 5.5 m beam seas. Estimated for KVLCC2: the waterline
  entrance and run lengths (0.2 and 0.25 Lpp) and the pitch gyration (0.25 Lpp). Not modelled: a yaw moment from
  waves, spreading (short-crested seas), and the ship's oscillations (next bullet).
- **Waves, motions** (expensive): heave, roll and pitch need a seakeeping model (response amplitude operators per
  hull, or a strip-theory solution). Seen from the shore, a ship's roll and pitch in swell is visible, so a simple
  RAO-based motion per hull may be worth it later.
- **Waves, looks:** CARLA's water is flat tiles. Moving water needs a water material or plug-in on CARLA 1.0
  (UE 5's water system); that is a rendering task separate from the ship dynamics.

**Tests (`tests/test_shipmodel.py`), no CARLA needed**, as `test_dronemodel.py` does:

- straight run at the design revolutions reaches the design speed;
- 35 deg turning circle: advance and tactical diameter close to the published free-running results, and within
  the IMO criteria (MSC.137(76): advance < 4.5 L, tactical diameter < 5 L);
- 10/10 and 20/20 zig-zag: first and second overshoot angles close to the published results;
- rudder rate and angle limits hold; zero rudder keeps a straight course.

## Frames

MMG works in an earth frame x north, y east, heading psi clockwise from north; body x forward, y starboard.
CARLA is x east, y south, yaw clockwise from east. So `carla_x = y_east`, `carla_y = -x_north`,
`carla_yaw = psi - 90 deg`. One pair of functions, tested both ways, as `drones.to_carla` / `from_carla`.

## Water and maps

What exists: `scenery.py` lays water tiles (`SM_TileLake`) 0.5 m below the ground where OSM has `natural=water`,
`landuse=basin|reservoir` or `waterway=riverbank`. The water is flat and has no collision role for anything.

What ships need:

1. **Navigable area:** the same OSM water polygons, saved at map build time (`ships_water.json`), so the model
   can tell water from land without CARLA. Leaving it is a grounding (logged, the ship stops), like a drone's
   crash check. Water mapped only as a `waterway=river` line has no area: such maps need the area mapped, or a
   buffer around the line as a fallback.
2. **Fairways (optional):** OSM `waterway=fairway` and buoys (`seamark:*`) for AI routes and for the scenery.
3. **Water level:** one height per map (the water tiles' top), which is the ship's waterline.
4. **A port map:** KVLCC2 and KCS do not fit Eindhoven's canals. A first test map with deep water and real
   traffic, for example the Nieuwe Waterweg / Maasvlakte (Rotterdam) or the Scheldt near Antwerp. The map maker
   would need a "water" check that warns when a hull is too large for the map's water.
5. **Sight distance:** a 300 m ship is visible from the shore kilometres away, while SUMO vehicles appear only
   within `lod_radius_m` (250 m) and scenery within `radius_m` (400 m). Ships get their own, larger radius
   (`ships.visible_m`, for example 3 km): there are few of them, so all ships within it can exist in CARLA.
   The far shore itself stays outside the scenery radius; a cheap far-away look (buildings only) is a later
   step. (From a bridge, in the later ship participant, the same applies more strongly.)
6. **Maps with almost no roads:** `mapbuild.prune()` keeps the largest connected road network; a map of open
   water may have very few roads. To check: what happens to a map whose road network is tiny.

## Looks

- **Meshes:** `tools/ship_mesh.py`, like `tools/drone_mesh.py`: a glTF hull from the published hull geometry
  (SIMMAN offsets/IGES), plus a simple superstructure, funnel, deck cargo for KCS, navigation lights (red port,
  green starboard, white masthead and stern). Origin at the waterline amidships.
- **Content pack:** `BP_CCShip_KVLCC2`, `BP_CCShip_KCS` through `tools/ue_drone_assets.py`'s route (a
  `tools/ue_ship_assets.py`), listed in `BlueprintParameters.json` as `cc_ship_kvlcc2`, `cc_ship_kcs`.
- **Fallbacks:** `static.prop.mesh` with the mesh and a mass (kinematic); on 0.9.16 a box hull of the right length,
  beam and freeboard. `ships.visual: auto | blueprint | mesh | shapes | none`, as for drones.
- **Not in version 1:** waves, wake, spray, ship motions in waves (heave, roll, pitch).

## Seen from the shore (first use)

What a participant on land needs from a passing ship:

- **Placement in sight:** routes are planned so ships pass the participants when the study needs them:
  `start_s` or a trigger (a participant reaches a point, as coupled-sim-style triggers do for AI cars), so a ship
  is in view at the moment of interest rather than somewhere on its route.
- **Night:** navigation lights (masthead, sidelights, stern) drawn near participants, like the drones' lights,
  and deck lights on CARLA 1.0.
- **Sound:** engine and propeller hum, and the horn (sound signals for manoeuvres: one short blast for altering
  to starboard, etc.) through `soundscape.py` as `sound_event`s, as the living city's horns are.
- **Logging and analysis:** ship rows in `frames.csv` within `logging.radius_m` of a participant (kind `ship`),
  events `ship_in_view` / `ship_passed` with the closest distance, and the ships in the trial viewer.
- **Scenes worth a first map:** a quay or dyke road along a busy fairway (Nieuwe Waterweg at Maassluis or Hoek
  van Holland, where KVLCC2- and KCS-sized ships pass close to the road), and a canal with inland barges and a
  movable bridge (needs an inland hull; see Open questions).

## Ship passenger (like the AV passenger; built 2026-12-26)

Asked for by Shadab (2026-11-27): a participant who rides on a ship without steering it, as `av_passenger` rides
in a scripted AV. Built as `shiprider.py` (README, "A passenger on board"); what differs from the plan below: the places are
`view: deck | bridge | bridge_wing | chase` with `side`, or `place: [forward, starboard, up]`, the log is
`ship_passenger.csv`, and they look round with keys or a gamepad, not yet with a mouse or a headset. The plan was:

- **Kind `ship_passenger`**, with `ship: <AI ship id>` and a place on board (`deck: bridge | bow | stern |
  promenade` or an explicit `{x, y, z}` in the ship's frame).
- The AI ship sails its route; the host moves the passenger's camera with the ship every tick, as it moves a
  drone pilot's camera (`ApplyTransform` in the tick's batch, so camera and ship never disagree).
- The passenger looks around (mouse or VR head tracking); walking on deck could follow later (a walker moved in
  the ship's frame).
- With wave motions (above), the passenger feels them in VR; without, the deck is steady.
- Logging: the passenger's view direction and position on board, the ship's state, as `av_passenger` is logged.

## Steering a ship (first version, 2026-12-26)

How to use it, its keys, logs and limits are in the README ("Steering a ship"). How it is made:

- **`shipinput.py`**: `Helm` (rudder and telegraph orders, autopilot, look, events) from the keyboard, a gamepad or a bot,
  and the station's message `ship_input {rudder, telegraph, autopilot, look, e}`. Orders stand until changed, as on a
  bridge. A telegraph that has not been touched sends no order, so a ship under way keeps her revolutions.
- **`shippilot.py`**: `BridgeWorld(ShipWorld)` holds the participants' ships among the AI ships and steps both. A helm
  comes from the host's window or from a station; either way the host sails the ship and moves the camera (`ShipView`,
  the drones' view class).
- **Views**: `bridge` (behind the wheelhouse window, from the same formulas as the mesh in `tools/ship_mesh.py`; a test
  holds them together), `bridge_wing`, `chase`.
- **CPA** is that of two points keeping course and speed; the **gap** is between the hull outlines at the waterline.
- **Shore**: the water bodies of the map's `scenery.json` at the ship's level. An outline on land, or an edge of it
  crossing the shore, is a grounding.

### Automation, give-way and analysis (2026-12-26)

What the car participant had and the ship did not, built on the car's own modules:

- **Take-over** (`takeover.py`, `studytools.py`): the same state machine, CSV, station warning and dashboard button.
  `takeover.SHIP_DEFAULTS` holds what differs. `shiproute.AutomatedShip` is the ship's counterpart of `ai.ScriptedCar`:
  it sails a `shiproute.Voyage` and hands over the rudder and revolutions as they stand. `takeover.detect` reads a helm:
  an order counts against where the automation holds the wheel. The host ignores a station's orders while the automation
  has her; only the look and the view pass.
- **Give-way** (`colregs.GiveWay`): once a second the ship looks at the CPA she would have on the course she wants to
  steer. The kind of encounter is set at the first sign of risk and kept until past and clear (rule 13). Among the
  alterations of 20 to 70 deg she takes the smallest that gives the wanted CPA to every ship ahead and keeps `shore_m`
  of water, found by sailing a copy of her ahead (`Voyage.foresee`, 2 s steps) over a 4 m grid of distances to the shore
  (`Shore.room`). With no such course she slows down and at last stops her engine (`ship_no_room`). In a channel too narrow
  for the wanted CPA she does not move over to the starboard side of it, as rule 9 would have her. She returns when her own course clears the others
  with a quarter to spare; until then she holds the course she altered to, while the course back to her route turns.
  Nearly opposite courses count as head-on also when each ship has the other a little to port: by rule 15 alone both
  would stand on. With two equal feeders, tankers, KCS or barges the least hull-to-hull gap was 314 to 546 m
  head-on, 339 to 421 m crossing and 447 to 546 m overtaking, against contact without the rules (simulated without
  CARLA, 26 December 2026; `tests/test_shipconduct.py` holds the feeder's three cases).
- **When the ship that stands on acts**: 300 s before the CPA. In the same runs, with a ship that never gives way, two
  equal ships still touched when she waited until 180 s.
- **Analysis** (`shipanalysis.py`): the encounter kinds come from the same function as the ships' conduct, so an AI
  ship and the table agree on who gives way.

### Take-over by the rules (2026-12-28)

- **What a request is about** (`colregs.meeting`): the ship of the trigger, else the one with the soonest close approach. The kind
  of encounter and who gives way come from the same functions as the AI ships' conduct (`colregs.encounter`, `smallcraft.conduct`).
  `colregs.says` words it for the warning, by `takeover.explain`; `TakeOver.message` carries the lines to a station and to the
  host's window. `events.csv` has ship, kind, gives_way and rule in `takeover_request`; `summary.json` has them in `takeovers`.
- **Triggers** take `meets` and `gives_way` besides `cpa_m`, `tcpa_s` and `ship`.
- **Conduct** (`shipanalysis.judge`): from the later of the first risk and the take-over, up to the closest approach. The encounter's
  kind is the one the request named. While nobody took over there is no conduct. Standing on counts as kept until
  `stand_on_s` before the CPA (45 s for small craft): after that rule 17 lets her act, though not to port for a ship on her port side.
- **Private motor yacht** (`smallcraft.CRAFT["motor_yacht"]`): 13 m, 18 kn, first-order model as the other craft, with our own round numbers.
- **Checked** without CARLA on the map of Hoek van Holland (28 December 2026): 14 runs of the example, the four with the right conduct and ten
  others (nothing, too late, the wrong way), were all judged as they were scripted.
  The four of the example were then run in CARLA 1.0 on the Hoek van Holland twin (RTX 5090, Epic, not held to real time): all kept to
  the rule, at 56.4, 41.8, 43.7 and 34.0 m between the hulls (57.3, 41.8, 43.1 and 34.6 m without CARLA), at 0.41 to 0.47 of real time.

### Displays and sound on the bridge (2026-12-26)

- The host sends `ship_hud` every fifth tick with the conning values, the engine and the ships for the radar, and
  `ship_chart` (the water's rings of `scenery.json` and the map's edges, beyond which the radar shows nothing known) once, when the station's camera is up. `incar.InCar` draws the panel
  from `data/incar/conning.json` like any car design; `shipdisplay.Radar` draws the radar.
- Whistle: COLREGs Annex III gives the least level at 1 m by length (143 dB from 200 m, 138 from 75 m, 130 from 20 m,
  120 below) in one 1/3-octave band, and the fundamental's range. Our choices: a whistle that just meets it, a pitch in
  the middle of the range, 5 dB less when A-weighted, 1 s for a short blast and 5 s for a prolonged one (rule 32: about
  one second; four to six seconds).
- Engine: `synth.EngineVoice` as a six-cylinder two-stroke turning with the propeller, its level with the cube of the
  revolutions. The spectrum and both levels are our choices; no measurement of these ships was found.
- Read in the documents on 26 December 2026: Annex III in the US edition (33 CFR 86.01), whose numbers for ships from 20 m
  equal those of the IMO text as reprinted by cultofsea.com; the IMO noise code MSC.337(91), section 4.2 (65 dB(A) on the
  navigating bridge, 70 on its wings); ES-TRIN 2025/1 article 8.10, French edition (70 dB(A) under way and 60 lying still
  at 25 m; 75 and 65 only as a transitional rule for older vessels).
- Other ships: the engine at the funnel, its level set by ES-TRIN's two limits and in between with the cube of the
  revolutions; the bow wave as noise at the bow, 50 dB(A) at 25 m at 10 knots with 60 lg of the speed. Our choices.
- A steering wheel (`input: wheel`) orders the rudder; its paddles step the telegraph. Not tried with a real wheel.

### Window, lights, contact and ports (2026-12-26)

- **The host's window** uses the station's own drawing code (`stationux.StationUX`): panel, radar, messages, lights and
  sound. Frames saved without a window get the same overlays.
- **Lights** (`shiplights.py`): the arcs of rule 21, the ranges of rule 22, and Annex I's intensity
  I = 3.43e6 T D² K^-D with T = 2e-7 lux and K = 0.8. A light shows where its illuminance is at least T. In fog
  K = 0.05^(1/V), V the visibility in nautical miles. A sidelight shows 2 deg past dead ahead (Annex I section 9 and 33 CFR
  84.15: cut off between 1 and 3 deg). Our choices: the after masthead light 4.5 m above the forward one, the limits for fog
  and rain, the size of a light in the picture, every lamp just as bright as the rule asks. The host sends the ships'
  lights with their speeds; the overlay projects them into the picture, so CARLA's own fog does not dim them
  twice. Rain switches them on but does not shorten their reach.
- **Contact** (`shipcontact.py`): when two waterlines overlap, an impulse along the contact's normal removes the closing
  speed there, with the mass, sway mass and yaw inertia of the ship model including the added masses; then the ships are
  moved apart by their inverse masses. No restitution and no friction. A ship aground or replayed from AIS does not move.
  Only for ships that a participant steers, unless `ships.contact: all`.
- **AI ships and land**: with somebody on a ship they ground as the participants' ships do, and a start on land is moved
  along the route; other trials keep their tracks, and the log says `ship_on_land`.
- **Ports** (`shipport.py`): the start is the first place along the fairway lane that passes the checks in the module's
  docstring; a hull too large for the port gives way to the next smaller one. It needs `<port>_ships.yaml` and the
  built map (`ports.py`). `ports.in_water` keeps the ships of `<port>_ships.yaml` off the land for the trial's length, on the
  tile's 5 m grid (`worldport.lane_in_water`).

### Going astern and stopping

`Ship.all_quadrants` (on for participants, off for AI ships, whose tracks do not change). `forces` blends the MMG forces
with an all-quadrant set by speed and drift angle:

| Part | Source |
|---|---|
| Propeller thrust and torque in four quadrants | Wageningen B4-70, Fourier coefficients in Smogeli (2006), *Control of marine propellers*, PhD thesis NTNU, Table A.3; bollard values checked against his Table A.1 |
| Hull at low speed and any drift angle | Yoshimura, Nakao & Ishibashi (2009), *Unified mathematical model for ocean and harbour manoeuvring*, MARSIM ([hdl.handle.net/2115/42969](https://hdl.handle.net/2115/42969)), eqs. 9 and 19-21 |
| Thrust deduction, wake and rudder inflow astern | Miyauchi et al. (2022): none astern, rudder angle of attack from the full inflow angle |
| Check of the stopping distance | IMO MSC/Circ.1053, Appendix 3 |
| Shallow water | Kim et al. (2017), with factors as in [pymaneuvering](https://github.com/nikpau/pymaneuvering) (MIT) |

Our own choices, to be replaced when data are found: 85 % of the ahead power astern; the resistance astern equal to that
ahead; blending between 20 and 40 degrees of drift; the telegraph's shares of revolutions.

Tried on CARLA 1.0 (level `HoekVanHollandPort`, lin5080-2, 2026-12-26): the example with its bot from start to end, key
presses at the host's window and at a station, the bot at a station, and the wing and chase views. The key presses were
simulated; nobody has steered with a real keyboard or gamepad yet. The look on CARLA 0.9.16 (`shapes`) is untested.

The later parts, there too and on the same day, with bots: night, fog and rain with the navigation lights, a contact, a passenger, the
take-over request (at the host's window with its warning and beeps logged, headless with a picture of it), ships that
give way without crossing land, a station at real time with the panel and radar (20 images a second), and 60 s of
Busan's bridge experiment (0.4 of real time). Nobody has listened to the sound, and no real wheel or headset was tried.

Still open: propeller walk (no published coefficients found), bank effects and squat, thrusters, a depth map, fog signals,
the lights of ships at anchor or towing, lights in the views from the shore, wheel and telegraph hardware.

## AI ships

`ships.routes`: `[{hull, path: [[lat, lon], ...], speed_kn, start_s}]`, sailed by the same model with the bot
autopilot. Later, real tracks: open historical AIS (for example the Danish Maritime Authority's, or NOAA's
MarineCadastre for US waters) replayed as routes, as the buses replay GTFS, and live AIS (aisstream.io, an API
with a free key) for `time: now`, as the buses use GTFS-Realtime. (aiboatapp.com, suggested 2026-11-27, is a
closed consumer app with nothing reusable; its AIS comes from aisstream.io.)

A ship can also lie still, at anchor or made fast: `lies: {at: [lat, lon], heading_deg: 80, how: anchored}` (or `moored`) in
place of a route. At anchor she shows the lights of rule 30; at a quay none, as the rules ask for none there. The generated ports use it:
[waterways.md](waterways.md).

## Code changes (where)

| File | Change |
|---|---|
| `coupledcarla/shipmodel.py` (new) | MMG model, hulls, autopilot, standard manoeuvres, current, wind and wave drift (done) |
| `coupledcarla/ships.py` (new) | `ShipWorld`: spawn looks, step, grounding checks, camera, HUD, `ships.csv`, `check_config` |
| `coupledcarla/shipinput.py` (new) | keyboard/gamepad helm and telegraph, bot |
| `coupledcarla/run.py` | create `ShipWorld` beside `DroneWorld`; `add_pilot` for kind `ship`; step before `sync.tick()`; messages, logging, summary, close |
| `coupledcarla/station.py` | kind `ship`: send `ship_camera`, `ship_input`; show the HUD |
| `coupledcarla/config.py` | a `ships` section with defaults |
| `coupledcarla/validate.py` | kind `ship`, `ships.check_config` |
| `coupledcarla/mapbuild.py` / `scenery.py` | save the navigable water polygons and water level |
| `coupledcarla/logger.py` | ship rows, or `ships.csv` written by `ships.py` as `drones.csv` is |
| `tools/ship_mesh.py`, `tools/ue_ship_assets.py` (new) | meshes and content-pack blueprints |
| `tests/test_shipmodel.py`, `tests/test_ships.py` (new) | model tests; config, frames, grounding tests |
| `coupledcarla/shippilot.py` (new) | a participant's ship: helm, views, CPA, shore, logs |
| `experiments/hoek_van_holland_bridge.yaml` (new) | a port map with one ship participant and AI ships |
| `README.md` | a Ships section |

## Steps

1. `shipmodel.py` with KVLCC2 and its tests (turning circle, zig-zag). No CARLA. **Done.** Its forces by component
   (`Ship.force_breakdown()`) feed the README's force figure.
2. More hulls (KCS first, then cruise ship, catamaran, ferry), once their coefficients are sourced. 2026-11-27:
   no open-access full MMG set for KCS was found (the complete one, Okuda, Yasukawa & Matsuda 2023, Ocean Eng.
   284, 115174, is paywalled; ScienceDirect and Taylor & Francis refuse automated reading). Decision (Shadab): the
   estimation route meanwhile. `shipmodel.estimate_hull` (Kijima et al. 1990 via Kim, Lee & Lee 2021, JMSE 9(6)
   569, open; added masses after Clarke and Brix via VesselManoeuvringModels, MIT) gives a hull from its
   particulars; on KVLCC2 it turns 15-31 % wider than the measured coefficients. KCS is a preset with its SIMMAN
   particulars and estimated coefficients (it turns wider than IMO's limit to port: too wide), and a mesh
   (container style). Wanted from the TU/e library: the Okuda et al. paper (KCS) and the twin-propeller
   twin-rudder ferry set (Yasukawa & Hirata 2013, via Applied Ocean Research 2018/2019). Current, wind
   and wave drift in the model: **done** (2026-11-27); README figures from `tools/ship_figures.py`.
3. `ships.py`: AI ships on routes, `ships.csv` and ship rows in `frames.csv`, a port map (Hoek van Holland on the
   Nieuwe Waterweg, `experiments/hoek_van_holland_ships.yaml`). **Done** (2026-11-27), with the mesh look of step 5:
   `tools/ship_mesh.py` (the hull from its particulars, numpy) and `tools/ue_ship_assets.py` (headless import into
   `/Game/CoupledCarla/Ships`). Tested headless on lin5080's CARLA 1.0 editor server; the `shapes` look on 0.9.16
   is untested. Found on the way:
   - CARLA 1.0 lays a terrain fitted to the road heights over a generated map, also over water (1.3-5.9 m over the
     channel, water at 1.1 m), with no client setting to hide it. Decision (Shadab, 2026-11-27): patch CARLA.
     `unreal/patches/OpenDriveGenerator_WaterTerrain.patch` lowers the terrain under the water bodies that
     coupled-carla now sends with the OpenDRIVE (`<userData code="coupledcarla.water">`); the scenery lays its water
     tiles flat at one level per water body over the whole water in the map and writes the bodies to
     `scenery.json` "water", which the ships use for their waterline. Built and checked on lin5080; win5090's
     package still needs the patch and the street content pack rebuilt with the ship assets.
   - `main` crashed at every trial's start (a local `from . import look` in run_trial shadowed the module used
     earlier); fixed on this branch.
   - Rendered on win5090 (2026-11-30; ship meshes and the water patch added to its editor tree): the ships look
     right; the faults it showed (water beyond 400 m not loaded, slanted water plates along the banks, the shore
     camera behind the Berghaven pier, only the first camera in the video) are fixed and rendered again the same
     day. The five generic hulls (ropax, barge, tug, feeder, cruise) were imported on win5090 and rendered in the clip
     `hoek_van_holland_fleet` (2026-12-03; a ships trial needs about an hour on win5090). The clip `hoek_van_holland_station` (2026-12-03) adds road
     traffic at Hoek van Holland Haven with ships of the AIS recording's mix behind; its camera spots were checked against
     the scenery's buildings and trees (on CARLA 1.0 trees are unlabelled: look.py rejects a view more than 60 % unlabelled). Water reaching the map's edge goes on 1.5 km beyond it (2026-12-02); still open: the grey ground slab on land beyond the scenery tiles and past those 1.5 km, `ships.visible_m` (CARLA's own view distance has not been measured for 300 m
     ships), and KVLCC2 as a stand-in: a laden VLCC would not use the Nieuwe Waterweg.
4. Seen from the shore: triggers, navigation lights, sound, `ship_in_view` / `ship_passed` events, the trial viewer.
   Then the ship passenger.
5. Meshes: the KVLCC2 mesh is done (step 3); still to do: a blueprint with lit navigation lights at night, the
   content pack rebuilt, meshes for the next hulls.
6. A participant at the helm: **first version done** (2026-12-26), host or station.
7. Later: a current field along a river, an inland hull for canals.

## Open questions

- **KCS coefficients:** which published MMG set to use.
- **First scene:** a fairway quay (Nieuwe Waterweg) for KVLCC2 and KCS, or a city canal, which needs an inland
  hull with published MMG coefficients instead.
- **Interaction with roads:** movable bridges and ferries touch SUMO traffic; out of scope for now?
- **Pavlo:** does this fit the project's roadmap, and should it live in this repository or as a plug-in beside it?
