# Emergency vehicles, on the road and on the water

An ambulance, a police car or a fire engine that drives through the traffic with blue lights and siren, and a lifeboat, a
police boat or a fire boat that is called to a ship in trouble. The others make way. Everything here is off by default.

- [On the road](#on-the-road)
- [On the water](#on-the-water)
- [How it was tested](#how-it-was-tested)
- [Limits](#limits)

## On the road

```yaml
emergency:
  vehicles:
  - {id: ambulance1, kind: ambulance, start_s: 60, from: [51.4447, 5.4712], to: [51.4391, 5.4853]}
  - {id: engine1, kind: fire, start_s: 90, route: [[lat, lon], [lat, lon], [lat, lon]], siren: false, priority: true}
  priority: {enabled: false}     # lights turn green ahead of all of them (or per vehicle: priority)

agents:
- {id: av1, route: [...], ehmi: auto, make_way: true}      # this scripted car makes way
```

`experiments/eindhoven_emergency.yaml` has an ambulance on Fellenoord and Vestdijk in Eindhoven, a participant who drives
and an automated car that makes way; trial 1 with priority at the lights, trial 2 without.

| Setting | Default | What it does |
|---|---|---|
| `kind` | `ambulance` | `ambulance`, `police` or `fire`; `vehicle` names another blueprint |
| `lights`, `siren` | true | `lights: false` is the same vehicle as an ordinary road user |
| `reaction_m` | 40 | vehicles ahead within this make way (SUMO's bluelight device); 0: nobody does |
| `speed_factor` | 1.4 | times the speed limit |
| `red_kmh` | 20 | how fast it crosses a red light |
| `priority` | off | `ahead_s` 25, `min_green_s` 5, `max_hold_s` 60 |
| `walkers_wait_s` | 8 | people of the crowd stay on the kerb when it would be there within this |
| `audible_db`, `near_m` | 45, 50 | when the log says that a participant can hear it, or has it near |

**Traffic.** Each vehicle is a SUMO vehicle of class `emergency` that departs at `start_s` of the trial. SUMO's bluelight
device moves the vehicles ahead to the sides of their lanes (a rescue lane). It drives on through red. It gives way at
junctions without lights as other vehicles do.

**Priority at the lights** cuts the phases of the light's own programme short, but never below `min_green_s`, runs every
amber and clearance phase in full, and holds the vehicle's green until it has passed (at most `max_hold_s`). Lights
whose states come from real data are left alone.

**A scripted car with `make_way`** pulls to the side of its lane, stops, shows `MAKING WAY` on its eHMI (state
`making_way`, with `ehmi: auto`), and drives on 1.5 s after the vehicle is past. It stops as well for one that crosses its
way ahead. `make_way: {hear_m, stop_m, slow_kmh, offset_m, clear_m, wait_s, cross_s, give_up_s, state}` changes it.

**Light and sound.** In CARLA the vehicle has `Special1` on and `Special2` flashing at 2 Hz. The siren is the soundscape's
(a source at the vehicle with Doppler, buildings and the cabin; two-tone, or a wail in North America, Australia and New
Zealand).

**Logs.** `emergency.csv` has each vehicle every 0.2 s with its distance and siren level at each participant. Events:
`emergency_starts`, `emergency_arrives` (`emergency_removed` when SUMO took it out of a jam), `siren_audible`, `emergency_near`, `emergency_closest`, `emergency_priority`,
`agent_makes_way`, `agent_way_made`, `agent_drives_on`. The analysis writes `emergency_reactions.csv`: per participant and
vehicle when the siren was first audible, when it was near and closest, the speed before and the reduction, the first
brake and how long after the siren, and the move to the side.

## On the water

```yaml
ships:
  make_way: true                   # AI ships on a route give rescue craft room (or per ship)
  fleet:
  - id: lifeboat
    hull: lifeboat                 # lifeboat | police_boat | fire_boat
    route: [[51.9768, 4.1245], [51.9761, 4.1243]]      # her berth, and a point ahead of her
    mission: {to_ship: helm, when: aground, delay_s: 15}
```

`experiments/hoek_van_holland_rescue.yaml`: trial 1, the participant's ship runs aground and the lifeboat comes; trial 2,
the lifeboat passes on her way to a place and a police boat comes alongside the moving ship and leaves again.

| `mission` | Default | What it does |
|---|---|---|
| `to` or `to_ship` | - | a place, or a ship's id or a participant's role |
| `when` | `start` | `start`, or once that ship is `aground`, in `contact`, or either (`trouble`) |
| `start_s`, `delay_s` | 0, 20 | not called before; from the call to leaving the berth |
| `speed_kn` | the hull's | 22 (lifeboat), 20 (police boat), 14 (fire boat) |
| `beside_m`, `slow_mps2` | 6, 0.15 | room between the hulls on station; how she slows down |
| `stay_s` | null | then she goes home; null: she stays |
| `light`, `siren` | true | blue flashing light, siren while under way |
| `colregs` | 60 m, 45 s | the distances at which she avoids other ships |

She finds her way over the water of the map and round the ship she goes to, and looks at it again as the ship moves.

**Other ships** with `make_way` that sail a route and see her come close move to the starboard side of their route
(two beams, as far as there is water) and slow to 0.6 of their speed until she is past; the collision regulations come first.
A big ship is slow to answer: in the test a 140 m feeder that sees the lifeboat at 1.5 km is about 10 m aside when she
passes, and 37 m at most. `make_way: {within_m, cpa_m, tcpa_s, aside_m, slow, clear_m}` changes it. Without
the setting ships sail as before.

**On the bridge** the participant sees the blue light (by day too), hears the siren, and has the craft on the radar with a
blue ring and her name.

**Logs.** Events `rescue_called`, `rescue_under_way`, `rescue_slows`, `rescue_on_station`, `rescue_leaves`, `rescue_home`,
`rescue_no_way`, `ship_makes_way`, `ship_way_made`; her track is in `ships.csv`; the analysis writes `rescues.csv`
(time from the call to her place, distance, top speed).

## How it was tested

**SUMO on its own**, the Eindhoven example's ambulance (about 2 km) through the same traffic, 10 seeds, at most 840 s
from its start (`python tools/emergency_check.py experiments/eindhoven_emergency.yaml --seeds 1 2 3 4 5 6 7 8 9 10
--limit 900`):

| | arrived | travel time, median (not arrived = longest) | vehicles in its way that moved aside over 0.3 m |
|---|---|---|---|
| ordinary vehicle | 3 of 10 | over 840 s | 27 of 333 |
| blue lights, nobody makes way | 9 of 10 | 449 s | 19 of 139 |
| ... and the traffic makes way | 9 of 10 | 387 s | 63 of 115 |
| ... and priority at the lights | 10 of 10 | 317 s | 77 of 119 |

More vehicles move aside, but the arrival is **not sooner for every seed**. Against blue lights alone, making
way was more than 10 s faster in 5 of 10 seeds (in one of them after SUMO teleported it out of a jam), more than 10 s
slower or without arrival in 3, and about the same in 2. With
priority as well it was faster in 6, slower in 3 and about the same in 1. The reason is the junction by the station, where
the buses and the cars block each other in this traffic with or without the ambulance: it can stand there for minutes. In
4 of the 20 runs in which the traffic made way (with or without priority) SUMO reported one collision with it. These are two
seeds, each with and without priority: a touch with a bus and one with a car, inside a jammed junction, at 0 to 26 km/h. With
nobody making way it touched a bus at the same junction in one other seed. Look at `collisions` in the table before using a
route.

**On a single junction** (a test with a real SUMO run; two lanes, 30 cars queued at the light) the ambulance took 95 s with
nobody making way, 77 s with, and 80 s with priority as well; 16 cars moved over within their lane instead of 1.

**The ships**, without CARLA (`python tools/rescue_check.py experiments/hoek_van_holland_rescue.yaml --trial 0`): the
participant's ship grounds at 290 s, the lifeboat leaves 15 s later and is on station 118 s after the call, after 681 m at
up to 21.4 kn, never nearer than 5.9 m. In trial 1 she reaches her place 143 s after the call, and the police boat is
beside the moving ship after 127 s and leaves 60 s later, never nearer than 8.6 m. No ship touches another.

**In CARLA** (2026-12-27, without rendering): in 150 s of the street example the ambulance got its green at five lights. The
automated car, waiting at a red light, made way while the ambulance was 119 m behind it, showed `making_way` until it had
passed, and drove on; the driver could hear the siren from 100 s and the ambulance passed at 9 m. In trial 1 of the water
example the lifeboat was at her place 143 s after the call and the police boat beside the ship after 127 s, as without
CARLA, and one AI ship made way.

`tests/test_emergency.py` and `tests/test_shiprescue.py` test the parts, among them the ambers kept, the car that pulls over,
the reactions table, the way round an island, and that nothing changes when the settings are off.

## Limits

- **Not yet seen or heard** by a person: the blue lights and the siren (the CARLA runs were without rendering and sound).
- SUMO lets the emergency vehicle use other lanes, but it does not drive against the traffic, stop at a scene, or
  leave the road. Walkers already on the road do not hurry off it.
- "Audible" is a level at the ear from distance, buildings and the cabin; the noise around the listener is not in it.
- A water taxi, a RIB or a workboat ([small_users.md](small_users.md)) can go on a mission too. With shared tracks
  ([connected.md](connected.md)) a rescue craft sends hers while she is on her way, not at a berth or beside a ship. A ship
  that makes way sends the track of her route at her lower speed, without the metres she is aside.
- The three hulls are generic craft with coefficients estimated as for ships that do not plane. Real rescue boats are
  faster and lift out of the water.
- Beside the ship the craft is held in place by setting her velocity (up to 1.5 m/s over the ship's), as if she had
  thrusters. There are no lines, towing, or people taken on board.
- The numbers without a source are our choices; they are listed in `emergency.py` and `shiprescue.py`.
