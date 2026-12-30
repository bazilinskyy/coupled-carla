# Small road and water users

Delivery robots and e-scooters on the street (`coupledcarla/micromobility.py`), and water taxi, RIB, private motor yacht, sailing yacht, rowing
boat and an uncrewed workboat on the water (`coupledcarla/smallcraft.py`). All of it is off unless the experiment asks for
it. Examples: `experiments/eindhoven_robots_scooters.yaml` and `experiments/hoek_van_holland_small_craft.yaml`.

## Delivery robots

```yaml
micromobility:
  visual: auto                 # auto | shapes | none (only in the logs)
  robots:
    speed_kmh: 6               # at most 6
    count: 3                   # on random ways over the pavements ...
    radius_m: 150              # ... that start this near to a participant
    seed: 1
    display: true              # the robot's own eHMI
    fleet:
      - {id: courier, route: [[lat, lon], [lat, lon]], speed_kmh: 5, start_s: 5, at_end: return}   # stop | return | remove
```

A robot is a box of 0.7 x 0.6 x 0.6 m on six wheels with a flag. It keeps to its route; where the route lies on the
carriageway, that part is a crossing.

| State (display) | What it does |
|---|---|
| `driving` (bar only) | Keeps its speed; passes people in its way at 60 % of it, up to 1.5 m beside its route, never on the carriageway or through a facade |
| `waiting` (WAITING) | Stands before the kerb for 1 s at least. With a pedestrian signal it goes when the green is long enough, else when no vehicle arrives within the critical gap (`crowdpeds.critical_gap`). It does not accept smaller gaps the longer it waits |
| `crossing` (CROSSING) | Goes on at its speed; holds only where going on would put it under a vehicle and standing would not |
| `after_you` (AFTER YOU) | Stops for somebody who crosses its way or stands within 1 m of its front; after 3 s it goes round them if there is room |
| `arrived` (ARRIVED) | Stands at the end of its route |

SUMO's vehicles and the scripted cars yield to a robot on a crossing as to a pedestrian there, and not to one that waits
at the kerb. The crowd walks round robots. A route that starts, ends or runs along the carriageway (more than 30 m) is
left out, with a line in the log and the event `micro_failed`. Random ways cross nothing wider than 10 m: on a wide busy
road without a signal a robot can wait for a gap until the trial ends, and so can one of `fleet`.

In CARLA it is built from the engine's own cubes and cylinders (11 actors, no content pack); the flag, the light bar and
the word are debug lines like the cars' eHMI. It has no collision body: a vehicle that touches it is the event `robot_hit`.

## E-scooters

```yaml
micromobility:
  scooters:
    share: 0.15                # of SUMO's bicycle traffic
    speed_kmh: 25
    blueprint: auto            # auto: the most frequent bicycle
    fleet:                     # scripted ones, driven by SUMO along a route
      - {id: commuter, route: [[lat, lon], [lat, lon]], start_s: 20, triggers: [{at_m: 120, speed_kmh: 12}]}
```

They use the cyclists' network (cycle paths and lanes, else the right edge of the road) with a SUMO type of their own:
their top speed, acceleration 1.5 m/s2, a body of 1.2 x 0.6 m. Riders' own top speeds are a little below `speed_kmh`.
They do not run red lights.

**What they look like: a bicycle with a seated rider.** CARLA has no kick scooter and no standing rider. Speed,
acceleration, size in SUMO and the kind in the logs are a scooter's; the picture is not. A study about how people see
scooters needs a mesh first, which `blueprint` can then name.

## Small craft

```yaml
ships:
  colregs: {narrow_channel: true}
  environment: {wind_mps: 7, wind_from_deg: 300}
  fleet:
    - {id: taxi, hull: water_taxi, speed_kn: 20, route: [...]}     # rib, motor_yacht, yacht, rowing_boat, workboat
    - {id: sail, hull: {craft: {type: yacht, tack_m: 45}}, route: [...]}
```

They are entries of the ships' fleet, so routes, triggers, contacts, radar, lights, sound and logs work as in
[ships.md](ships.md). A participant can steer the powered ones, also with automation and take-over requests
([ships.md](ships.md), "Take-over by the rules").

- **Motion.** The ship model does not hold for boats of 5 to 10 m. They use a first-order model (`CraftShip`) with our own
  round numbers: it is plausible from the shore, not a prediction for a boat.
- **Sailing.** The yacht's speed depends on the angle to the trial's wind. She does not steer nearer to it than 45 degrees and
  tacks when her route leads into it.
- **COLREGs.** Power gives way to sail (rule 18), two yachts follow rule 12, and by our choice power gives way to oars.
  `narrow_channel` (off by default) makes small craft keep clear of ships of 20 m and more, everywhere on the map.
- **Looks.** Each type has a mesh made from its particulars ([`tools/craft_mesh.py`](../tools/craft_mesh.py), 1,200 to 2,500
  triangles, no third-party model). `python -m tools.ship_mesh OUT craft` writes them and
  [`tools/ue_ship_assets.py`](../tools/ue_ship_assets.py) imports them into a CARLA 1.0 editor tree, like the ships. Sails, oars and
  the workboat's status text are debug lines, as they move. Without the meshes (CARLA 0.9.16, a server without the import, a
  craft with particulars of its own) the hull is made of cubes, and those only look right on a boat that lies still: CARLA sets
  a prop's scale back to 1 when it moves it, so under way they shrink to cubes of 1 m.
- **Sound.** The limits of Directive 2013/53/EU at 25 m, not measurements.

## Logs

| File | What |
|---|---|
| `frames.csv` | kind `robot` (type `robot.delivery`, the display's state in `ehmi`), kind `scooter`; small craft as the ships |
| `events.csv` | `robot_spawn`, `robot_waits`, `robot_crosses`, `robot_crossed`, `robot_after_you`, `robot_passes`, `robot_holds`, `robot_hit`, `robot_arrived`, `scooter_start`, `scooter_speed`, `scooter_arrived`, `micro_failed`, `craft_tack`, `craft_status` |
| `smallcraft.csv` | what only small craft have (wind angle, tack, status) |
| `summary.json` | `micromobility`: distance and crossings of each robot, state of each scripted scooter |

## Limits

- Robots: a vehicle that SUMO inserts on top of one (a bus at its first stop) cannot be avoided. No kerb heights, stairs, sensors, mistakes or falls. `analysis.py` does not count them among the walkers or
  vehicles.
- Small craft: no waves, wash, heel or apparent wind. A participant's own craft has a ship bridge's engine sound.
  `shipanalysis.py` does not look at `narrow_channel`.
- Sizes, speeds and thresholds without a named source are our choice; the module docstrings list them.

## How it was tested

`tests/test_micromobility.py` and `tests/test_smallcraft.py` need no CARLA and no SUMO.
The street example was also run with SUMO alone (no CARLA, no crowd, 1500 cars and 1200 bicycles per hour asked for, 600 s):
29 of 206 cyclists departed as scooters (14 %, for a share of 15 %), with a median top speed of 23.1 km/h against 17.5 for
the cyclists; five robots drove 4.0 km and crossed 22 times. One was touched, by a bus that SUMO put into the net at its first
stop, on top of the robot. The water example was run on the real map with a stand-in for CARLA (330 s): seven vessels, no
grounding or contact of the participant's ship, four tacks, 2.4 ms per tick on average and up to 0.2 s when the COLREGs
look-ahead runs.

**In CARLA** (2026-12-27, without rendering): 90 s of the street example, four robot crossings and the e-scooter started, no
robot hit; 230 s of the water example, with three tacks by the yacht and the water taxi at her stop after 791 m, no collision
or grounding. CARLA kept up with the clock on the water (0.99 of real time).

**Seen by eye** (2026-12-28): the six craft side by side in CARLA 1.0 on the Hoek van Holland port twin. Shapes, sizes and
waterlines are right. The side lights stood a little off the cabins; the mesh tool now sets them against the sides, and
the meshes imported before that day still have the old place.

Not yet seen by eye: the look of the robots, and the display's legibility.
