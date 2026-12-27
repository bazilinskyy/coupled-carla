# Trams, and ferries on a timetable

Both are off by default: an experiment without `map.trams` or `timetable:` runs as before.

- [Trams](#trams): tracks, lines and timetables from open data, driven by SUMO, shown in CARLA as bending boxes.
- [Ferries](#ferries-on-a-timetable): a ship of the fleet that leaves a berth, sails, comes alongside and goes back.

## Trams

```yaml
map:
  trams: auto                 # false (default) | auto | osm | gtfs
traffic:
  trams:
    dwell_s: 20               # at every stop
    default_headway_min: 10   # lines without a timetable
    length_m: 30.0
    sections: 5
    priority: false           # signal priority: true, or {extend_s: 10, ...}
```

Example: `experiments/portland_trams.yaml`. A map that exists already gets its trams, without a new CARLA level, by

    python -m coupledcarla.mapbuild experiments/portland_trams.yaml --sumo-net

### Where the lines come from

`osm` reads OpenStreetMap's `route=tram` and `light_rail` relations (their `railway=tram` ways and stops) from Overpass,
once, into `real/osm_trams.json`. `gtfs` takes the tram routes of the timetable feeds that the map's buses use already:
the shape most trips follow, the stops, the trips an hour. `auto` takes the first that has any.

### The tracks in SUMO's net

`map.xodr`, and so the CARLA level, is not touched. `coupledcarla/tramnet.py` adds to `map.net.xml`:

- in the street: a lane whose middle the track follows is opened to trams, together with the cars;
- on its own track: new edges for trams alone, through the junctions they pass, so that the lights there hold for trams;
- where an own track crosses a road between two junctions, the road is split by a new junction and the track has the
  higher priority;
- movements the lines need and the net lacks are added for trams alone.

If the patched net would cut off any edge for cars, buses or cyclists, the pass is not used and the log says so.
The lines are in `trams.json`.

### Driving

SUMO drives the trams (class `tram`), with a stop of `dwell_s` at each stop and the trial hour's frequency. SUMO's own rule
at a junction without lights is the right of way by road priority, not by vehicle class: that is why own track gets a
higher priority than any road. In the street a tram has the right of way of its lane. A tram brakes for walkers on its
track, rings its bell at them, and once when it leaves a stop.

### Signal priority

`traffic.trams.priority` (`coupledcarla/trampriority.py`): a tram that comes within `ahead_m` (150 m) of a light with no
stop before it has its green held by at most `extend_s` (10 s), or the other stage's green ended sooner. Only the length
of greens changes: no stage is skipped, and the amber and all-red times stay the programme's. A cut green lasts at least
`min_green_s` (6 s) and at least `clear_s` (8 s) after the decision. After a cut a light takes no other for one cycle, and
it gives back the time it is off step in later greens. Lights with a fixed-time programme only. The numbers are our choice.

`tools/tram_priority.py` runs the same demand with and without priority and prints the effect:

    python tools/tram_priority.py experiments/portland_trams.yaml --seeds 5 --duration 1800

Portland, weekday 08:00, 5 seeds of 30 minutes, SUMO alone; the mean per vehicle, and the difference with its 95 %
interval over the seeds:

| | full traffic: without | difference | light traffic: without | difference |
|---|---|---|---|---|
| tram time loss (s) | 264.0 | -0.6 +/- 18.3 | 88.1 | -17.7 +/- 3.8 |
| tram waiting time (s) | 208.4 | -1.3 +/- 20.0 | 37.8 | -14.3 +/- 2.7 |
| tram speed with stops (km/h) | 8.9 | +0.1 +/- 0.4 | 14.8 | +0.8 +/- 0.2 |
| car time loss (s) | 291.1 | +5.5 +/- 12.3 | 87.4 | +0.6 +/- 1.0 |
| bus time loss (s) | 483.7 | -1.2 +/- 27.4 | 188.8 | -1.4 +/- 3.2 |
| bicycle time loss (s) | 288.9 | +13.8 +/- 25.9 | 177.5 | -1.3 +/- 13.6 |

**In the example's own traffic (fitted to Portland's counts) priority has no measurable effect.** The likely reason is that
trams in shared lanes stand in the cars' queues, where a longer green does not reach them. The light traffic
(`cars_per_hour: 1500`, `counts: false`) was run afterwards to test that: there trams lose a fifth less time and cars
lose nothing measurable. No run had a collision, a skipped stage or a changed intermediate time.

### In CARLA

There is no tram model. A tram is `sections` stiff boxes made of the engine's cubes, as the ships' `visual: shapes`; both
ends of each lie on the line the front has run along, so it bends in curves. The `max_shown` (6) trams nearest to the
participants, within `show_m` (300 m), get boxes. The stations hear each tram's running noise and bell from its place
(`sound.trams`, `tram_db`, `tram_still_db`, `tram_distance_m`, `max_trams`; the levels are our choice).

### Logs

`frames.csv` has a row per shown tram with kind `tram`; `trams.csv` has every tram twice a second; `events.csv` has
`tram_arrives`, `tram_departs` and `tram_yields`.

### Limits

- Nobody gets on or off (the buses have no boarding either).
- No rails and no overhead wire in the picture: the level has none, and the street content has no mesh for them. The boxes
  have no paint, windows or doors.
- The boxes are not solid: a participant's car can drive through them. SUMO's tram does brake for it.
- One line on a single track in both directions gets two edges on the same ground; SUMO does not hold one back.
- Tracks that no line uses are left out. A track over or under a road becomes a level crossing if the net has the road
  there, unless OSM marks the way as a tunnel.
- A tram ends where its line leaves the map or ends; it does not turn back.
- Priority does not look at delay: every tram asks.

## Ferries on a timetable

```yaml
ships:
  whistle: true                  # one prolonged blast on leaving a berth
  colregs: true                  # she gives way
  fleet:
  - id: ferry
    hull: ropax
    speed_kn: 12                 # the most she makes up time with
    timetable:
      berths:                    # two or more, in this order and round again
      - {name: north, at: [51.9756, 4.1222], heading_deg: 292, via: [[51.9745, 4.1230]]}
      - {name: south, at: [51.9708, 4.1262], heading_deg: 112}
      interval_s: 1800           # from one departure of hers to the next
      first_s: 30
      dwell_s: 120
      double_ended: false        # true: she sails either way and never turns
```

A small craft ([small_users.md](small_users.md)) can keep a timetable too, such as a water taxi (`hull: water_taxi`); a yacht
cannot, as she goes where the wind lets her.

Example: `experiments/halifax_ferry.yaml`. Its service, berths and ferry are made up.

| setting | default | |
|---|---|---|
| `at`, `heading_deg` | | where her middle lies alongside, and her heading there |
| `via` | none | the way to the next berth; with two berths the way back is the same reversed |
| `side` | `auto` | the side at the quay: `port`, `starboard`, or `bow` for a ramp; auto: the one away from the way out |
| `interval_s` or `departures` | | seconds, or a list of seconds or clock times `"08:05"` (then set `simulation.time`) |
| `first_s`, `dwell_s` | 0, 120 | the first departure; the time planned at a berth |
| `min_dwell_s` | half of `dwell_s` | a late ferry lies there at least this long |
| `min_kn` | 3 | she sails no slower to wait for her time |
| `assist_kn`, `assist_m` | 4, 1.5 lengths (at least 100 m) | speed and distance at which the assisted control takes over |
| `clear_m` | room to turn | the point off the quay where she turns |

`route`, `track`, `triggers`, `start_s`, `advance_s` and `at_end` do not go with a timetable.

### How she moves

1. Between the berths she is a ship like any other: the manoeuvring model along her route, giving way by `colregs`.
2. Every 2 s her engine order becomes the speed that brings her in on time (she aims 30 s early), between `min_kn` and
   `speed_kn`, and never more than she can take off in the water left, by a run of her own model with the engine astern.
3. **At the berths she is assisted.** The model has no thrusters and no tugs. From `assist_m` before the berth, and until
   she is clear of it and points along her way, a simple control moves her with bounded speeds and accelerations: 0.6 m/s
   sideways, 0.1 m/s over the last 2 m, turning at most 1 deg/s and so that her ends move at most 0.5 m/s. Wind and current
   do not move her meanwhile, and she does not give way. These numbers are our choice, not a real ship's.

She is alongside within 0.3 m and 1 degree of the berth. A departure waits while another ship is about to pass close to
the berth (`ferry_waits`). The blast on leaving follows the US inland rule 34(g); the international rules have none there.

### Logs

`ferries.csv` has every departure and arrival: planned time, delay, and on arrival how far off the berth and how fast she
was. `events.csv` has `ferry_departed`, `ferry_arrived` and `ferry_waits`; the trial's summary has the mean delay.

### Limits

- Road traffic for a car ferry (cars that queue at the slip, drive on and off) is left out, as are passengers, mooring
  lines, ramps and doors.
- Leaving, gathering way and berthing take about 5 to 6 minutes for the 40 m example ferry; plan the interval for it.
  `validate` warns when the timetable is clearly too tight.
- She does not check that a berth or the way to it lies in water, or that there is room for her to turn.

## How it was tested

**In CARLA** (2026-12-27, without rendering): in 120 s of `portland_trams.yaml` two MAX trams were shown and logged, the nearest
72 m from the driver; one stopped for 20 s and left, and trams braked for walkers four times. The Halifax ferry left on time;
that trial (260 s) was too short to see her arrive. Without CARLA, over the whole timetable, she arrives 3.4 s after plan.
How the trams look and sound has not been judged yet.

- **Maps without trams**: the nets of Portland and Lyon, built by the code before and after this change from the same
  files (`PYTHONHASHSEED=0`), are byte-identical, 62 and 65 files; only the build time in the stamp differs.
- **Portland with trams** (TriMet's timetable feed): 11 lines in the box, 31 stops; 6.15 km in 94 road lanes, 2.92 km of
  own track, 1 road split, no road cut off. OpenStreetMap as the source has not been tried live.
- **Right of way**: in a small net a track crosses a street without lights. Ten trams never waited while a car, or a
  cyclist, came every 4 s; the cars and cyclists waited, and nobody collided (`tests/test_tramnet.py`).
- **A walker on the track**, in SUMO on the Portland map: the tram at 8.1 m/s, 60 m away, stopped 1.7 m before him, stood
  while he stood, and went on. The sections' ends stayed within 0.15 m of each other in every step of 300 s.
- **The example ferry** in Halifax harbour's real outline, beside the participant's ship: on time to within 11 s, 0.30 m
  off the berth at 0.10 m/s, never on land. A 215 m ferry on 5 km was 23 to 53 s early.
- Unit tests: `tests/test_tramnet.py`, `test_trams.py`, `test_trampriority.py`, `test_ferry.py`.
