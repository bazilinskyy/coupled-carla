# Cars and ships that tell each other

Vehicles that exchange what they are about to do, on the road and on the water. Both are off unless an experiment
switches them on.

- [On the road: when may a car invite somebody to cross?](#on-the-road-when-may-a-car-invite-somebody-to-cross)
- [On the water: ships that send their tracks](#on-the-water-ships-that-send-their-tracks)

## On the road: when may a car invite somebody to cross?

An automated vehicle (AV) that stops for a pedestrian can say "go ahead" on its external display (eHMI). It speaks for
itself only: in the next lane another car may still be coming. With `ehmi_strategy` the AV holds the invitation back until
the other lanes allow it. Until then, and again when a car turns up later, it says only what is true in any case: that it
is stopping.

```yaml
agents:
- id: av1
  yield_to_pedestrians: true
  ehmi: auto
  ehmi_strategy: cooperate                              # now | sense | connect | cooperate
  # ehmi_strategy: {strategy: connect, share: 0.5}      # half of the other cars are connected
ehmi:
  states:
    yielding: {text: "I'M STOPPING", color: [0, 190, 255]}
    go: {text: "GO AHEAD", color: [0, 230, 120]}
```

| Strategy | The invitation comes |
|---|---|
| `now` | as soon as the AV brakes, whatever the others do |
| `sense` | when the AV's own sensors (100 m, not through other vehicles) see no car that would arrive while the pedestrian is on the road |
| `connect` | the same, and connected cars tell it where they are, also those that it cannot see |
| `cooperate` | the same, and connected cars that can stop comfortably (2.5 m/s²) are asked to yield too |

More keys: `share` (the part of the other vehicles that is connected, 0 to 1), `range_m` (the sensors), `walk_mps` and
`start_s` (the walking speed and the time to set off that the AV allows for: 1.2 m/s and 2 s).

Cars are asked to yield only in the SUMO traffic: a scripted car or a participant is never asked. `events.csv` gets
`yield_asked` when a car is asked and `ehmi_withdrawn` when an invitation is taken back; the message itself is logged as
every eHMI change is.

**Example:** [`experiments/eindhoven_ehmi_link.yaml`](../experiments/eindhoven_ehmi_link.yaml), the four strategies on a
two-way street in Eindhoven.

**Assumed:** perfect positions and speeds, no radio delay or loss, cars that are asked always agree, a car keeps its speed,
and buildings hide nobody.

### What it does in 31 cities

SUMO only, no CARLA. The same pedestrian and the same AV in the streets of 31 places (Eindhoven and the first 30 cities of
`experiments/cities.yaml`, without the 20 added on 2026-12-28); what differs is the message:

```bash
python tools/place_crossings.py run experiments/eindhoven_centre.yaml experiments/cities/*.yaml --out DIR --seeds 4 \
    --conditions ehmi sense connect25 connect50 connect coop10 coop25 coop50 coop
python tools/place_crossings.py strategies DIR        # strategies.csv, strategies.json, the figure
```

[![When the car invites somebody to cross](img/strategies.png)](https://htmlpreview.github.io/?https://github.com/bazilinskyy/coupled-carla/blob/main/docs/img/strategies.html)

*Click the figure for the interactive version. Lines: 95% intervals over the streets.*

31 places, 248 streets, 4 runs of 20 minutes each. "Contradicted": another vehicle would have reached the pedestrian's path while they were on the road, had they trusted the message alone.

| Strategy | Contradicted invitations (%) | Yields with an invitation (%) | Invitation after (s) | Taken back (% of yields) | Cars asked per yield | Pedestrian's wait (s) | AV held up (s) |
|---|---|---|---|---|---|---|---|
| `now` | 29.5 [26.4, 32.6] | 100 [100, 100] | 0.0 [0.0, 0.0] | 0 [0, 0] | 0.0 [0.0, 0.0] | 8.0 [7.1, 8.9] | 11.6 [11.0, 12.1] |
| `sense` | 7.3 [5.7, 8.9] | 64 [61, 66] | 1.3 [1.2, 1.4] | 16 [15, 18] | 0.0 [0.0, 0.0] | 8.6 [7.7, 9.7] | 12.5 [12.0, 13.1] |
| `connect`, 25% connected | 5.6 [4.4, 6.9] | 62 [59, 65] | 1.1 [1.1, 1.2] | 16 [14, 17] | 0.0 [0.0, 0.0] | 8.7 [7.7, 9.7] | 12.6 [12.1, 13.2] |
| `connect`, 50% | 4.7 [3.7, 6.0] | 61 [58, 64] | 1.1 [1.1, 1.2] | 15 [13, 17] | 0.0 [0.0, 0.0] | 8.7 [7.7, 9.7] | 12.6 [12.1, 13.2] |
| `connect`, all | 3.2 [2.4, 4.2] | 58 [55, 62] | 1.0 [1.0, 1.1] | 14 [13, 16] | 0.0 [0.0, 0.0] | 8.6 [7.7, 9.6] | 12.6 [12.1, 13.2] |
| `cooperate`, 10% connected | 6.8 [5.3, 8.5] | 66 [63, 68] | 1.3 [1.2, 1.4] | 15 [13, 16] | 0.2 [0.2, 0.2] | 8.5 [7.5, 9.4] | 12.5 [11.9, 13.0] |
| `cooperate`, 25% | 6.3 [4.7, 8.1] | 69 [66, 71] | 1.2 [1.1, 1.3] | 13 [12, 15] | 0.4 [0.4, 0.5] | 7.8 [7.0, 8.6] | 12.2 [11.7, 12.8] |
| `cooperate`, 50% | 4.5 [3.4, 5.7] | 74 [71, 76] | 1.1 [1.0, 1.2] | 10 [9, 12] | 0.8 [0.7, 1.0] | 7.4 [6.6, 8.2] | 11.8 [11.3, 12.4] |
| `cooperate`, all | 0.0 [0.0, 0.1] | 88 [86, 90] | 0.9 [0.9, 0.9] | 1 [0, 1] | 1.3 [1.1, 1.5] | 6.5 [5.8, 7.2] | 10.7 [10.3, 11.2] |

By motor lanes crossed, contradicted invitations (%):

| Strategy | 1 lane | 2 lanes | 3 or more |
|---|---|---|---|
| `now` | 4.0 [2.0, 6.3] | 25.6 [23.1, 28.2] | 51.8 [45.8, 57.2] |
| `sense` | 1.3 [0.2, 3.4] | 5.7 [4.2, 7.3] | 17.4 [12.8, 22.9] |
| `connect`, all | 0.9 [0.2, 2.1] | 3.0 [2.0, 4.0] | 7.1 [3.8, 10.9] |
| `cooperate`, all | 0.0 [0.0, 0.0] | 0.0 [0.0, 0.1] | 0.0 [0.0, 0.0] |

The traffic, and so these shares, are simulated: SUMO's drivers never look at the pedestrian, and a real pedestrian looks too.

## On the water: ships that send their tracks

A ship judges another by the course and speed it has now. In a bend that is misleading: two ships that each follow their
own side of the channel point at each other for a while. With `ships.intent` equipped ships send where they are going to
sail, and judge each other by that.

```yaml
ships:
  colregs: true                                         # who gives way stays with the collision rules
  intent: share                                         # share | agree | {strategy: share, share: 0.5, minutes: 8}
```

| Strategy | What happens |
|---|---|
| `share` | an equipped ship sends her track for the next `minutes`: along her route, or the course she has altered to and then back. The others that are equipped judge her by it |
| `agree` | the same, and a ship that must give way but has no room asks the one that stands on, who then acts at once |

`share` is the part of the ships that is equipped, fixed per ship's name; `intent: true` or `false` on a ship of the fleet
decides for her. The track is sailed ahead in the ship's own motion model, so it has her real turns, and is made again every
10 s or when she changes her mind. What a ship sees still counts when it promises a danger close by (within half the wanted
distance in less than 45 s), and once she has altered her course.

**On a participant's bridge** the radar shows the sent tracks as dotted lines and what the others say, such as "altering to
starboard, course 120" or "needs room". Under automation the participant's ship sends her own route; steered by hand she
sends nothing. `events.csv` gets `ship_agrees` when a ship that stands on acts because she was asked.

**Example:** [`experiments/hoek_van_holland_intent.yaml`](../experiments/hoek_van_holland_intent.yaml): the participant steers
through a bend of the Nieuwe Waterweg with nothing sent, tracks sent, and tracks and help.

A ferry on a timetable ([trams_ferries.md](trams_ferries.md)) sends her track while she sails, and none at her berth.

**Assumed:** no delay, no loss, and nobody sends a wrong track. Today's AIS sends positions, not tracks.

### What it does on model waterways

The ship model and the collision rules, no CARLA. Each trial draws a channel with two bends, two ships that meet on it and
in half of the trials a ferry that crosses; the same trials are sailed under every condition:

```bash
python tools/ship_intent.py run --out DIR --trials 400 --jobs 8       # intent.csv, intent.json, the figure
```

[![Ships that send their tracks](img/ship_intent.png)](https://htmlpreview.github.io/?https://github.com/bazilinskyy/coupled-carla/blob/main/docs/img/ship_intent.html)

*Click the figure for the interactive version. Lines: 95% intervals over the trials.*

400 trials; without any rules the ships would have come nearer than wanted in 205 and touched in 82.

| Condition | A manoeuvre that was not needed (% of the trials without danger) | Kept the wanted distance (% of the trials with danger) | Contacts (% of trials) | Manoeuvres per trial | Delay per ship (s) |
|---|---|---|---|---|---|
| Collision rules only | 53 [46, 60] | 82 [78, 88] | 1.75 [0.50, 3.00] | 9.1 [7.8, 10.4] | 36 [31, 41] |
| 25% send tracks | 39 [32, 46] | 89 [85, 93] | 0.75 [0.00, 1.75] | 7.0 [5.9, 8.2] | 32 [28, 37] |
| 50% send tracks | 27 [21, 34] | 92 [88, 96] | 0.75 [0.00, 1.75] | 5.1 [4.2, 6.0] | 29 [24, 34] |
| All send tracks | 5 [2, 8] | 99 [98, 100] | 0.25 [0.00, 0.75] | 1.7 [1.4, 2.1] | 20 [15, 25] |
| All send tracks and help when asked | 5 [2, 8] | 99 [98, 100] | 0.25 [0.00, 0.75] | 1.7 [1.4, 2.1] | 20 [15, 25] |

Asking for help changed nothing measurable here: once every ship sends its track, hardly any ship runs out of room.

These channels are made up, and a ship may leave them: the land beside them is left out. shipintent.py's constants were set
on other channels (numbers 1 to 1000) than those of this table.

## In CARLA

2026-12-27, without rendering: with `cooperate` and every car connected, the automated car in `eindhoven_ehmi_link.yaml` showed
`yielding` and 0.4 s later `go`; the pedestrian stepped off 1.8 s after that and walked the whole 13 m across. No other car was
near at that moment. In another run the car asked one that was 107 m from the crossing to yield. In 120 s of
`hoek_van_holland_intent.yaml` the inbound ship agreed twice to act too, for a barge with no room.
