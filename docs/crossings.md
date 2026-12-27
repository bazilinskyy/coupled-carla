# Busy and scramble crossings

How crowds wait and cross at signalised and scramble junctions, what was measured, and what was fixed. An overview is in the [README](../README.md#busy-and-scramble-crossings).

- [How the crossings work: signal phases, waiting, crowd density and logs](#how-the-crossings-work-signal-phases-waiting-crowd-density-and-logs)
- [Measurements in Shibuya](#measurements-in-shibuya)
- [Walkers that fell, bumped into each other or got stuck, and how that was fixed](#walkers-that-fell-bumped-into-each-other-or-got-stuck-and-how-that-was-fixed)

<a id="declared-signal-programmes"></a>

## How the crossings work: signal phases, waiting, crowd density and logs

- **The all-pedestrian phase.** The scramble junction's SUMO nodes become one controller (signalplan.py's stages
  for the cars), then all red for 2 s lead + 35 s walk + 7 s flashing + 3 s clearance, in a 120 s cycle, every light
  of the junction in step (LIVE JAPAN: the green "averages about 40-50 s"; Wikipedia: a green every 2 minutes). A
  junction with a declared programme runs that instead ([declared signal programmes](#declared-signal-programmes):
  Shibuya's measured 140 s cycle, the walk 37 s, flashing 10 s, clearance 4 s). The
  OpenDRIVE nets have one light per OpenDRIVE signal, all green together (42 s green, 3 s amber, 3 s red); a crossing
  at a signalised junction outside the Netherlands never had its cars stopped for more than 3 s, and at Shibuya only
  5 of the junction's links had a light at all. With `busy_lights: auto` such nets get signalplan.py's junction
  controllers everywhere (static: walkers read the phases ahead).
- **Stages without conflicts, a box that clears** (2026-11-29; a minibus turning on its yielding green held the
  taxi inside Shibuya's box, and minibuses stood in it through the walk). These controllers are designed
  `strict`: no two streams whose paths cross or that are SUMO foes share a stage, not even a turn that would yield
  ('g'); streams merging into one lane keep their right of way. In a junction of several nodes the inner streams
  (also over short lanes through nodes without a choice, e.g. Shibuya's south approach: a stop line 3.6 m in front
  of the junction's own) are green wherever the streams feeding them are and stay green after them until a car that
  entered on amber is through ("inner-clear"). Before the scramble's walk every approach is red for "box-clear"
  (the box's span plus a car at 6 m/s: 8 s at Shibuya) while the inner streams drive out; the walkers wait for it.
  A vehicle whose exit lane beyond the box (the lane its link leads to, less the vehicles still crossing the box to
  it) has no room for it and one more car beyond the crosswalk stops at the entry stop line on its green
  (`boxguard.py`; SUMO keeps a junction clear only within one node, and 1465's own stop line for the south approach
  lies on the crosswalk); the guard also watches the 40 m before a short entry lane, through the junction before it
  (Shibuya's -272_1 is 0.2 m long behind a 27 m internal lane of junction 1466), and holds a car still before that
  junction at its stop line; a car at an entry stop line on red is held there (SUMO let a car
  standing at its stop offset drive into the box on red after half a minute); nobody departs inside the box or on
  an exit's first 12 m. SUMO's time-to-teleport is 2.5 x the longest cycle, and at a scramble net a vehicle that
  waited too long is taken off instead (SUMO put such cars onto the next edge: into the box, during the walk).
  SUMO alone (seed 43): vehicles standing in the box during the walks 4, 2 and 4 before (three walks, counted in the
  crosswalks' hull), 0, 0, 0 and 1 now (four walks, by lane; the one: a car that entered behind a crawling exit
  queue, 8 s on the exit's first metres). `python tools/stage_check.py maps/<map>` lists conflicting
  greens and box traps (a stream green into the middle of a junction whose way on is red) of the lights a trial
  would run; `python tools/box_check.py <trial> --map maps/<map> [--window A B]` the vehicles in the box during
  each walk and how the driver crossed it. Shibuya twin: 236 conflicting greens in 47 of 74 lights before, 0 now;
  box traps 61 in 10 lights before, 9 in 2 lights 400 m from the crossing now (a feeder whose two inner streams
  cross: no stage serves both); Salamanca 0 and 0, New York 0 conflicts and 8 traps in one light. The strict
  stages make more of them (Shibuya's scramble: 5 vehicle stages, a 131.5 s cycle, the walk 86.5-121.5 s, before its
  measured programme was declared).
- **Declared signal programmes** (2026-12-05). A junction's real stage
  sequence and timings, from public sources, can be declared (`coupledcarla/data/signal_programmes.json`, shipped;
  `maps/<map>/signal_programmes.json` for any twin or generated map, same format, a later entry with the same id
  wins; `traffic.signal_programmes: false` turns them off). Each declaration names the junction's position, its
  approaches by bearing (where each road comes from) and its stages: vehicle stages list the approaches and turns
  (`s`, `l`, `r`, `u` or `all`) that are green, or may go when clear (`yield`), with green, amber and all-red
  seconds; a pedestrian stage has `walk_s`, `flash_s` and `clear_s` (every vehicle link red). `signalprogrammes.py`
  puts every link of the nearest signalised controller within `reach_m` on the approach whose bearing is nearest its
  incoming lane (refusing, with the reason in the log, a junction the declaration does not fit), keeps the inner
  streams of a multi-node junction green behind their feeders through amber and all-red, and writes SUMO phases
  named after the stages (`walk`, `walk-flash`, `walk-clear` for the pedestrians) at the declared offset. The
  pedestrian heads show the walking figure on `walk`, the walking figure flashing at 1 Hz on `walk-flash` and the
  standing figure otherwise (Japan's rule: flashing green, do not start; those on the crossing finish or turn back);
  the crowd's walkers act on the same phase names (`scramble.CrossingModel.signal_of`: they start only on walk), and
  the neighbours' coordination takes the declared cycle. Shipped: **Shibuya's scramble** (signal 331-06), the
  evening programme measured on 2020-08-25 ([shingou-saikuru.com](https://www.shingou-saikuru.com/2019/01/shibuya-sta.html)):
  pedestrians 37 s walk + 10 s flashing + 4 s all red; east-west (旧大山街道 and 道玄坂) 44 + 3 + 3 s;
  north-south (神宮通り) 33 + 3 + 3 s; 140 s cycle; flashing-green meaning from the Road Traffic Act Enforcement
  Order, art. 2 ([e-Gov](https://laws.e-gov.go.jp/law/335CO0000000270)); other reports give a 40-50 s green and a
  120 s cycle ([渋谷新聞](https://shibuya-shimbun.com/archives/190)): the programme varies by time of day.
  Checked again against the sources on 2026-12-12 (Pavlo: "time the crossing to be accurate to actual timing of the
  green light for pedestrians"): the measurement (a Tuesday at about 18:00, two identical cycles timed) also says the
  cycle is 140 s by day ("日中は140秒") and gives the order pedestrians, east-west, north-south, no right turns by day;
  it is the only source with each stage timed. The 120 s of local guides ([渋谷新聞](https://shibuya-shimbun.com/archives/190),
  2021; [しぶてな](https://shibutena.com/local_information/2215/), 2021) and Wikipedia's "about every 2 minutes"
  ([渋谷スクランブル交差点](https://ja.wikipedia.org/wiki/渋谷スクランブル交差点)) are rounded or another time of day;
  [LIVE JAPAN](https://livejapan.com/en/in-shibuya/article-a0002128)'s "about 40-50 s" of green fits 37 s walking + 10 s flashing. The programme is unchanged. The painting:
  one diagonal band, north-west to south-east, not an X ([JAF Mate](https://jafmate.jp/essay/road_trivia_20231225.html), 2023-12-25; OSM way
  754454449, the only diagonal footway=crossing, zebra), so the crowd walks the painted diagonal more than the
  other (below). The
  offset (not published) puts the walk at 129-166 s of a trial, the east-west green at 40-84 s and north-south at
  90-123 s. Dogenzaka's right turn (banned by day, allowed at night) may go on the east-west green when clear, as
  SUMO's routes use it. `python tools/programme_check.py maps/<map>` runs the trial's lights in SUMO alone and
  prints each declared controller's stages as run, their lengths and every second where heads and walkers
  disagree (Shibuya: walk 37, flash 10, clear 4, east-west 44, north-south 33 s; 0 s disagree); `tools/stage_check.py`
  lists a declared yield apart from conflicting greens. The heads log what they show to `ped_heads.csv` with the
  traffic-light log. Where a declared light and another one both control a crosswalk (Shibuya's south crosswalk is
  also crossed from tls1466, a stop line 3.6 m before the junction), the declared light decides the head, as the
  walkers follow the scramble. No-render trial (lin5080, CARLA 1.0 -nullrhi, 200 s): the scramble's heads showed
  walk 0-26 and 129-166 s, flashing 26-36 and 166-176 s (lit in half of each second), then don't walk, as declared,
  except the six on the south crosswalk, held at don't walk by tls1466 (fixed by the rule above: a SUMO replay of
  the trial's 14 heads, 408 samples off the programme before, 0 after); 311 of 323 crossings started on the walk,
  9 on the flashing (late runners), 3 later.
- **The lights next to a scramble in step with it** (2026-12-01; the light 70 m before Shibuya's crossing ran 78 s
  beside its 131.5 s, so a car it let go met the scramble's red or its walk at random, and the twin_shibuya clip's
  taxi only crossed in its window by luck). A controller with a stream that reaches a scramble controller's stop line
  within 200 m, or that a scramble stream reaches, with no other light between, takes the scramble's cycle divided
  by 1, 2 or 3 (the one nearest its own that keeps its ambers, all-reds, pedestrian phase and 5 s greens) and the
  offset that lets the most of those streams through on green: a platoon it lets go meets the scramble's green, a
  platoon the scramble lets go meets its own (a queue at its red backs into the box); platoons at 80 % of the speed
  limit after 2 s (`pedsignals.coordinate`, `traffic.walkers.crossings.coordinate`). Shibuya: four neighbours,
  tls1457 78 -> 65.75 s (with the declared 140 s programme: tls1447 and tls1479 140 s, tls1461 and tls1466 70 s).
- **Walkers and cars that wait for each other** (2026-12-01; a bus stood 200 s in Shibuya's box, its front bumper
  ringed by walkers who waited for it while it waited for them: `yielding.py` holds a SUMO vehicle for a walker in its
  path, and the crowd stood still at a car's side, where CARLA 1.0 kills a walker when the car moves). A walker at a
  standing vehicle's front steps sideways out of its path at 0.8 m/s, to the side of its goal (`scramble.steer_many`);
  at a vehicle's side, or in front of a moving one, it still waits. The bus itself waited for the crowd on the kerb:
  standing halfway along its curved path through the junction, its look-ahead (an arc at its turn rate) was a
  straight line into the waiting crowd 15 m ahead; below 2 m/s a vehicle now looks along its SUMO lanes ahead
  (`yielding.SumoYield._lane_path`). Those lanes still crossed the corner where the crowd waited (SUMO's internal
  lane cuts it; some walkers stood on a mapped lane), so a vehicle that has stood 5 s for walkers in its path now
  asks them out: the crossings' walkers who wait inside that path step square out of it (`SumoYield.keepout`,
  `scramble.keep_out_step`). The cause: waiting spots kept 1.2 m off the lanes of `geo.net.xml`, which for a twin is
  OSM's net, not the OpenDRIVE net SUMO's vehicles drive; they now keep off `map.net.xml`'s lanes too, its paths
  across junctions included (at Shibuya the bus line's path crossed the north-west corner's waiting rows). The
  crossings' crowd vanishes and reappears only
  out of every viewer's sight, film cameras included (the living city's rule, `livingcity.unseen`; its check was never
  wired, so four walkers jumped 10 m in the scramble clip's picture).
- **Where they wait.** A site's kerb ends are the junction ends of the crowd's kerbs within 40 m; consecutive ends of
  different roads are one block corner. A scramble site joins every pair of corners (side crossings and diagonals),
  a busy site crosses each approach road. Walkers arrive along the pavements and take the free spot nearest their
  leg's kerb end: rows 0.95 m apart along 18 m of kerb, 4 deep, so the crowd builds from the crossing outward.
- **The wave.** On walk each starts after a reaction time (lognormal, median 0.7 s for commuters to 1.8 s for
  people on their phone) plus 0.45 s per row behind the kerb and 0.04 s per metre along it. They cross with a lane
  offset inside the leg's width (5 m, diagonals 7 m), step to the traffic's side (left in left-hand countries) for
  someone coming the other way, keep their distance (social-force steering), slow behind a slower walker and keep
  a third of their pace through a crowd; groups walk side by side.
- **Bands, densities and the painted diagonal** (2026-12-12, Pavlo on twin_shibuya: "pedestrians are likely to bump
  into each other during such a crossing; avoid that and make all pedestrians move realistically"). Counter-flows
  on a wide crosswalk separate into bands at once (Yamori 1998, Psychological Review 105: 530-557; the side
  preference: Moussaid et al. 2009): 88 % of the crossers take the keep side of their leg's middle (left in
  left-hand countries) at an offset scattered over that half, the rest the other half (`scramble.keep_lane`), and a
  walker who starts away from its band line (the far end of the waiting crowd) drifts into it over the crossing,
  aiming 3 m + 5 m per metre off ahead (at most ~11 deg off the line) instead of cutting across the others at the
  kerb. Its pace falls with the density of strangers within 1.5 m (its own group left out) by Weidmann (1993)'s
  speed-density relation, v / v0 = 1 - exp(-1.913 (1 / rho - 1 / 5.4)) (0.97 at 0.5 per m2, 0.79 at 1, 0.45 at 2).
  The two diagonals cross each other and the side flows in the box with the shared avoidance (`walkerspace.avoid`,
  "Walkers that bumped into each other or got stuck" below). A leg along an OSM
  `footway=crossing` way is painted (`pedsignals.osm_crossings` "ways"): a diagonal is picked 0.8 times as often as
  a side crossing, an unpainted diagonal where the other one is painted 0.45 times (Shibuya paints one band,
  north-west to south-east; people still cross the other way on the all-pedestrian phase, fewer). A walker behind
  a slower one walks at its pace plus the gap beyond 0.15 m over 0.5 s (`walkerspace.FOLLOW_GAP_M`,
  `FOLLOW_HEADWAY_S`; matching the pace from 0.6 m chained through the box, and the crowd crept at 0.65 m/s). Who
  starts, and who hurries on the flashing green, is judged at the pace the crowd on the road gets on now (the median
  progress along the leg of the crossers there, against their own pace): a crosser behind schedule asks for the
  speed it needs divided by that share. A walker kept from its waiting spot by the crowd for 4 s waits where it is.
  A painted leg is walked on its band, not on the line between the closest kerb ends of its two corners: a painted
  OSM way about as long and parallel, with its ends within 22 m of the leg's, gives the line walked from corner to
  corner, and the leg's walkers wait nearest its end (the Shibuya crowd had crossed 2-5 m beside the side bands and
  16 m beside the painted diagonal; the trial log lists each leg's kerbs and walked line), and a famous crossing's measured band widths spread the crowd over the paint
  (`data/busy_crossings.json` `band_m`; Shibuya from the GSI aerial photo: sides about 7 m, the diagonal about 10 m;
  elsewhere 5 m sides and 7 m diagonals). The first walkers of a walk wait for a car still driving across their leg
  (one clearing the box after its amber), as at any crossing on its green (`crowdpeds.gap_ok`, moving vehicles
  only: a standing one is walked round). A waiting walker whose spot someone else already stands on waits short of
  it (within 1.3 m) instead of pressing into them; one arriving at a corner and kept from it by the crowd for 4 s
  joins the crowd's back there, one leaving a corner (or coming in) held up by its crowd for 4 s waits 3 s and
  tries again, one whose line across would pass a car standing at the band's edge (the twin's stop lines lie at
  the outer edge of Shibuya's measured bands) takes the nearest clear line, a friend kept from its place beside a standing leader for 4 s stands where it is, a crosser
  pushed more than 0.5 m off its band heads straight back onto it (not on a long slant past a car at the stop line),
  and a crosser no closer to its far kerb for 4 s tries another line across the leg's
  width (it had pushed into a corner's crowd for 35 s on one line). Each second the trial's `walker_states.csv`
  records every scramble walker's state, leg, distance to its far kerb and command (clip QA's `walker_stuck` says
  who, this says why). Cars extrapolate a walker's motion at its velocity smoothed over 1 s (`yielding.walker_velocity`): two pairs
  passing on Shibuya's pavement sidestepped towards the road at 1.3 m/s and the taxi beside them stood 8 s for them.
  A walker off the carriageway (CARLA's map.xodr carriageway, else its driving lanes) that will not be on it within
  1 s at its velocity holds no car, standing at the kerb or walking along the pavement, and a car's corridor ends at
  the carriageway's edge beyond its own sweep (half its width + 0.3 m: a car cutting a corner over the kerb still
  stops for whoever stands there): drivers drive past people on the pavement; walkers on the carriageway or stepping
  onto it still hold them (`yielding.ONTO_S`; Shibuya's taxi, in the lane beside the kerb, had a corridor reaching
  0.6-0.9 m onto the pavement, and people walking along the kerb held it through its whole green). Waiting spots keep
  1.2 m off every lane.
  Pavement paths at a corner (to leave, to a waiting spot, between a corner's two kerb ends, which can lie 20 m apart
  along its kerb) keep 1 m off SUMO's lanes and CARLA's map.xodr carriageway (0.4 m where a building stands closer):
  walkers who have crossed walk on the pavement by points every metre, not along the road's edge round a corner's
  waiting crowd; a side street between a corner's kerb ends is crossed straight (`scramble.CrossingModel._paved`).
  Walkers who are not crossing (to a spot, queueing, leaving, the kerb crowd's walks) never step onto CARLA's
  carriageway: after the avoidance step a walk that would bring a walker within 0.3 m of map.xodr's carriageway,
  closer than it is, is turned along the edge or stopped (`walkerspace.RoadWall`, in both crowds' steering, every
  map with a map.xodr). Crossers are exempt from their spot to the far kerb, an approaching walker in its last
  2 m to its kerb end, and a walker whose planned way crosses a side street at its corner (at most 10 m of
  carriageway within 20 m of the site's kerb ends: people cross there, and a car turning in gives way; walkers
  leaving Shibuya's corner over its 6.5 m side street had stood at its edge for good). A walker off a crossing who is
  on the carriageway (pushed out, thrown by physics, a group member walking to its leader) heads off it first (at
  least 0.6 of its walk towards the nearest pavement point, the avoidance's sidestep kept), and one queueing there
  steps off. A walker held from its spot by the corner's crowd steps
  back onto the pavement before it waits. A walk turned along the edge that would bring its walker within 0.5 m of
  someone else waits instead (the wall takes away the sidestep the avoidance found: five walkers slid into one pocket
  of Shibuya's kerb and stood 0.1-0.3 m apart). Kinematically (the four-way, spots 1.2 m off its roads as on the maps,
  six seeds) the wall cost nothing: pairs closer than 0.3 m 457 without it, 301 with it (the wait rule: 346 -> 323
  over six other seeds).
  Crossing walkers spawn only where a surface lies within 3 m of the site's own height (the nearest lane asked at
  z = 0 lay 22 m under Shibuya's raised twin: three walkers walked under the map and fell through it); a walker moved
  by teleport, or taken off physics far away, keeps its height only when it is within 3 m of the ground there (an
  actor not yet placed reads z = 0: three walkers were moved at that height under the twin and fell), and far,
  unseen walkers moved without physics (`LOD_M`) wait at a vehicle's box instead of walking into it.
  Measured kinematically (a four-way junction with 16 m roads, 360 walkers, two walk phases, seeds 2 and 7; walker
  centres sampled every 0.24 s; before = main of 2026-12-12, peds77 = its shared avoidance):

  | | main | peds77 | now |
  |---|---|---|---|
  | crossing speed (leg / time), median m/s | 0.61-0.63 | 0.73-0.76 | 0.82-0.88 |
  | progress along the leg, mean m/s | 0.54-0.56 | 0.66-0.69 | 0.71-0.76 |
  | walkers on the road when the cars get green | 93-109 | 28-34 | 8-14 |
  | pairs of walkers closer than 0.3 m (centres) | 21-25 | 60-62 | 119-141 (six seeds: 63-141, median 103) |
  | share of pairs within 1.5 m closer than 0.5 m | 0.0040-0.0045 | 0.0104-0.0105 | 0.0140-0.0143 |

  Still slower than Weidmann's relation at the same density (about 1.1 m/s at 0.5 per m2): the avoidance's
  sideways moves cost a fifth of the pace. Half of "now"'s close pairs were group members walking through each
  other; with the stronger close-range push and no pushing into one's own group (2026-12-13, six seeds, 360
  walkers): pairs closer than 0.3 m 76 (main 129, before 414; 40 of them group members, 36 strangers), at a median
  crossing speed of 0.83 m/s (main 0.64), and 1,263 pairs among the kerb crowds waiting at the corners (main 15,080).
- **Speed against density, as a number.** `python tools/crowd_flow.py model` runs the crossing model on its own
  (a four-way junction with 16 m roads, two walk phases, no simulator) and `crowd_flow.py trial <trial>` reads a
  trial's logs; both give, per density band, the crossers' speed over one second, its share of their own free speed
  and the **pace ratio**: speed over what Weidmann's relation gives at that density (1.00 = as the relation says;
  `--reference table.csv` judges against a measured table instead, `--min-ratio` fails a run under a limit;
  `coupledcarla/crowdflow.py` says how density and speed are taken). Density is the other people per m2 within
  1.5 m of a walker. Main of 2026-12-26, crowds of 120 to 600 walkers, seeds 2 and 7, walkers not told to hurry:

  | walkers in the crowd | 120 | 240 | 360 | 480 | 600 |
  |---|---|---|---|---|---|
  | mean density around a crosser, per m2 | 0.26 | 0.41 | 0.51 | 0.66 | 0.81 |
  | median speed, m/s | 1.09 | 1.02 | 1.02 | 0.96 | 0.92 |
  | pace ratio | 0.91 | 0.86 | 0.85 | 0.83 | 0.82 |
  | samples of walkers told to hurry | 17 % | 38 % | 45 % | 58 % | 65 % |

  By density, all crowds together: pace ratio 0.95 under 0.25 per m2, 0.85 at 0.25-0.5, 0.80 at 0.5-1, 0.77 at
  1-1.5, 0.75 at 1.5-2, 0.72 at 2-3 (14 % of those samples standing); 0.84 over all. So the crowd walks about a
  sixth slower than the relation it is given, more so the denser it is, and from 240 walkers on more than a third
  of the time on the road is spent by walkers the model has told to go faster than 1.25 times their own pace to get
  across in the walk (they manage 0.84 of their free speed). Weidmann's curve sums up mostly one-way flows, so a
  ratio a little under 1 is expected where flows cross; no measured two-way table is in the repository yet. In the
  simulator walkers also have bodies, so a trial's ratio is its own number.
- **The end of the green.** Nobody starts on the flashing green (Japan's rule; one in five late arrivals runs for
  it if it can make it); who cannot get across before the cars' green at a brisk pace does not start; a walker
  whose distance left will not fit in the red left speeds up, to a run (2.6 m/s; older people 1.4 m/s). Cars
  wait at their red and, on green, yield to whoever is still on the road (`yielding.py`, walkers checked by grid).
- **On red.** CROWD measures no red-light crossing; a walker arriving on red crosses a side leg anyway with the
  country's CROWD share of crossings without a crosswalk or pedestrian light (Japan 0.45 %), after 4-12 s and only
  when no car is within the HCM critical gap.
- **Who.** Groups of friends (Moussaid 2010's sizes at moderate density), commuters, tourists (15 % at a scramble
  crossing, 3 % elsewhere), families with a child, older people (10 % of those alone, 0.75 x the pace, HCM),
  people on their phone (Thompson 2013), cyclists walking a bicycle and delivery riders (a CARLA bicycle moved
  beside them every tick; attached to the walker it stayed where it was spawned), umbrellas in rain (no umbrella
  mesh: they keep 1.25 m and walk a little slower). Tourists stop mid-crossing for a photo, 2.5-6 s, so that the
  crowd's share of people who stop matches CROWD's share who stopped mid-crossing at a marking in the country
  (crowd-jaywalking's `crossing_movement.csv`: Japan 3.8 %, 16 countries 5.6 %). Their looks come from
  `walkerlooks.py`.
- **How many.** Crossers per cycle: a published count where `data/busy_crossings.json` has the crossing (Shibuya:
  1,000-2,000 a green, up to 3,000), else 6 per leg x legs x CROWD's density factor of the place x the places
  around the junction against the map's other junctions. A site keeps about that many walkers alive (one crosses
  about once a cycle), up to `site_max` (scramble) or `busy_site_max`, and `max_walkers` in all. Walkers who reach a
  corner go on across another of its legs at the next walk, or leave along a pavement and come back unseen (where
  nobody sees them, else they turn back on the pavement), so a crowd watched by a camera at the crossing does not
  drain away.
- **Logs.** `crossings.csv` (one row per crossing: leg, kind of walker, time, ran, red, photo) and
  `crossing_phases.csv` (per walk phase and site: waiting at its start per corner, crossers, diagonal crossers,
  crossers on the road in view of the first camera or participant, crossing times, late runners, red-light
  crossers); `python tools/crossing_report.py <trial>` sums them.

## Measurements in Shibuya

**Measured** (Shibuya twin, lin5080, `-nullrhi`, 260 s with the driver on autopilot, 2026-11-28; before: 16
walkers in the whole drive). The scramble site has 4 corners and 6 legs (sides 6-16 m, diagonals 28-30 m), 572
waiting spots and 360 walkers (the published 1,500 a green, capped), 3 busy junctions near the route 60 more.

| Walk phase | Waiting at its start | Crossers (diagonal) | On the road in the driver's view, max / mean |
|---|---|---|---|
| 75-110 s | 315 | 331 (94) | 153 / 125 |
| 195-230 s | 228 | 212 (78) | 276 / 210 |

Crossing times (from the kerb line): side legs (16 m) p10 10.5 s, median 20.3 s, p90 35.3 s; diagonals (30 m) 27.3,
38.7, 52.1 s; 72 of 249 crossers ran at the end; 6 photo stops; 0 red-light crossers (Japan's 0.45 % is about one
in 220 arrivals). Some walkers stayed on the road into the next phase (in view 276 against 212 crossers): blocked by
cars, which the walkers did not steer around. Since then cars are discs in the steering (a walker waits at a car's
side instead of pushing into it) and a walker on the road for over 3 x its leg's walking time + 15 s is counted as
`stuck` and moves on; legs no light controls (the minor junctions' approaches, where the run counted only 4
crossings) are crossed on gap acceptance. Not measured on the server again yet.

## Walkers that fell, bumped into each other or got stuck, and how that was fixed

**Walkers that fell, walkers in cars (fixed 2026-11-29).** The first scramble clip on CARLA 1.0 showed dozens of
walkers lying flat on the road and twelve inside a car. Causes, each generic, and what does it now:

- *Kerbs on the carriageway.* `crowdpeds.kerb_segments` puts a kerb 1.5 m beyond a road's outer lane; for one
  carriageway of a dual carriageway (or a road beside another) that is the other road: 15.6 % of the Shibuya twin's
  kerb samples lay on a lane (Eindhoven 1.6 %, Salamanca 0.5 %, TU/e 2.8 %), so walkers waited and walked on the
  road and SUMO's cars, which know nothing of them, drove into them. `crowdpeds.clean_kerbs` (every kerb, every map,
  with or without a server): a side with 30 % of its samples on a lane is not walkable (nobody starts, waits or
  crosses to there: crowd, crowd window, living city, crossing crowds), kerb ends inside a junction are trimmed, and a
  kerb sample in or against a building (`twin_buildings.json` / `buildings.json`) moves towards the road.
- *Walkers on the cycle path.* Dutch streets have a separate cycle path between the carriageway and the footway, and
  the kerb line 1.5 m beyond the outer lane lay on it: walkers walked and waited on the red asphalt as on a shared
  path (Pavlo's review of twin_eindhoven, 2026-12-12). `clean_kerbs` now also moves every kerb sample on a cycle path
  away from its road, off it (0.4 m clear) and onto the footway where the register has one, never into a building,
  the water or a lane (at most 6 m; a side mostly left on the path is not walkable). The cycle surfaces
  (`coupledcarla/cyclepaths.py`) are the map's lanes for bikes only (map.net.xml: OpenDRIVE biking lanes and OSM's
  cycle tracks) and, in the Netherlands, the BGT's fietspad surfaces (`real/bgt.json`, its voetpad surfaces as the
  footway); the crowd, the crowd window, still people and the scramble crowd use them. Walkers still cross a cycle
  path where they cross the street. Kerb samples on a cycle path (`tools/cycle_audit.py maps/<name>`): EhvCentre
  1,171 of 25,327 (4.6 %) -> 0 (1,522 moved, 204 left out), TUeCampus 260 of 16,377 (1.6 %) -> 0. Off with
  `traffic.walkers.off_cycle_paths: false`.
- *Waiting spots in walls and on each other.* The rows behind the kerb ran into the facades of narrow pavements
  (four identical men pressed against a Shibuya wall) and a corner's two arms put spots on top of each other. Spots
  now only where there is pavement (not on a lane, not within 0.4 m of a building), kerb-side rows first, 0.85 m
  apart across arms.
- *Capsules that tip over.* CARLA 1.0's walker capsules tip over when pushed (people pressing in a waiting crowd, a
  pushed bicycle swept into them every tick, a car). Turning walkers by teleport had hidden it (each teleport set
  them upright); the creep turn of 2026-11-28 did not. Every crowd now stands a tipped walker up at once
  (`crowdpeds.upright`, pitch or roll over 8 deg), creeps round for at most 2 s, and pushed bicycles have no
  collision (`set_collisions(False)`; a lin5080 test: 7 of 26 walkers in a waiting crowd knocked over by one).
- *Killed by cars.* CARLA 1.0 kills a walker (it falls and takes no more control) when a vehicle moving 0.5 m/s or
  more comes within its capsule + 50 cm (`WalkerBase.cpp`; with deterministic ragdolls the actor stays upright and
  plays a death animation, lying on the road until its life span ends). Walkers keep 0.9 m off a vehicle's side (the
  crossing crowd's steering, the crowd's look-ahead) and wait 1.2 m off every lane and junction area (turning cars
  cut across a junction's corner: `crowdpeds.LaneIndex` includes the net's junction shapes). A walker whose control
  comes back "Walker is already dead" (the bridge reads the tick batch's replies) or that tips over again twice
  within 3 s of being stood up is replaced at once (crossing crowds) or removed (crowd). Stock CARLA 1.0 answers a
  dead walker's control with Success (only `SetWalkerState` checks): the server needs
  [`unreal/patches/WalkerActor_DeadControl.patch`](../unreal/patches/WalkerActor_DeadControl.patch) for that reply.
  Without it the crowds find the killed from CARLA's own rule (`scramble.kill_suspects`: a vehicle at 0.5 m/s or more
  passed within 0.95 m) once they stand still while told to walk. Nobody appears (re-plan,
  replacement) within 0.8 m of a vehicle, and no SUMO trip starts within 8 m of a walker (a Mini inserted on the
  scramble's corner had killed 15 waiting walkers).
- *Pops and jumps in the film.* Walkers re-planned or replaced 75-88 m away jumped in an orbiting film camera's
  picture (`livingcity.hidden` only knew distances up to 45 m). Now a film camera's horizontal field of view (+15 deg)
  up to 110 m counts as seen, for every re-plan, recycle and replacement and for SUMO departures; a dead walker in
  view is replaced or removed only once nobody sees it.
- *Crossing on the cars' green.* A signalised crosswalk was controlled only by the stop lines near it; traffic that
  turns or drives straight out of the junction over the crosswalk was not asked (Shibuya: walkers crossed the west
  arm while the east approach had green, and stood on the east crosswalk). `pedsignals` now adds the links whose
  outgoing lane starts within 8 m of the crosswalk, and a walker starts only when the red lasts long enough to cross.
- *A second light inside the scramble.* Signalised nodes within 32 m of a scramble's centre join its controller
  whatever their number of edges (Shibuya: the mid-block light at node 9.380 ran its own programme beside the
  all-pedestrian phase; cached scramble nets are rebuilt: `SCRAMBLE_VERSION` 2).

Shibuya twin, lin5080 `-nullrhi`, 60 s, the clip's settings: walkers that lay down (pitch or roll over 30 deg at
some moment) 51 of 457 before, 1 of 460 after (momentarily, then stood up); walkers inside a vehicle 1 before,
0 after; walkers stood up again 8 times, 4 killed by vehicles (beside a bus stop, a delivery van and at the start) and
replaced within about a second.

**Server cost.** 440 walkers made the CARLA tick 69 ms (RTF 0.23 against about 0.5 without them, no rendering).
Alone a walker costs about 0.09 ms per tick (400 spread, walking: 44 ms), more when they press into each other (400
at 0.75 m walking through each other: 114 ms), hence the 0.95 m spacing. Turning a standing walker by teleport
(ApplyTransform) cost about 1 ms per walker per tick inside a trial (240 walkers: 264 ms against 33 ms), so a
standing walker turns to face its leg with a short creep in that direction. Clips render on the simulation-time
grid, so a busy crossing only makes them slower to film; for a study in real time lower `site_max` and
`max_walkers` (120 crossing walkers: about +20 ms per tick).

**Walkers that bumped into each other or got stuck (fixed 2026-12-12).** In twin_salamanca a group's bodies
overlapped and another walker walked into it; in twin_shibuya three or four walkers stood pressed against a shop wall
for the whole clip. The kerb crowd steered nobody round anybody (CARLA's capsules pushed each other apart, so bodies
touched and slid), the crossing crowds and the kerb crowd ignored each other, group members stood on their leader's
kerb point, a walker turned back on the spot at the end of every kerb, and two groups sent to the same kerb point at a
facade pushed against it for the rest of the trial. Now, for every crowd on every map (`coupledcarla/walkerspace.py`):

- *Personal space and anticipation.* Each walker has a body ellipse (an adult about 0.46 x 0.28 m, a child smaller)
  and keeps a personal space round it (Helbing's social force, stronger ahead than behind); walkers it would meet
  within 3 s (time to contact, Karamouzas 2014) are passed with a sidestep to the keep side of the map (left in
  left-hand maps), not a brake. A slower walker going the same way is followed or overtaken; a standing one is walked
  round, and nobody pushes on into a body right in front of it (not even in a dense crossing crowd). The same steering serves the kerb crowd, the crossing crowds (dense two-way and diagonal flows of a scramble)
  and both of them against each other. Close up the push away from a body reaches 4 m/s (0.9 m/s x
  e^((R - d) / 0.3 m), the crossing crowd's own values before it shared this step; 0.6, 0.25 m and 2.5 m/s let a
  dense crowd's bodies into each other), and in the crossing crowd nobody pushes into a member of its own group
  either (`avoid(member_touch=True)`: a follower whose place swung round its leader walked through it).
- *Smooth.* Turning at most 120 deg/s, speeding up at 1.2 and slowing at 2.0 m/s^2, slower in a sharp turn: no
  sudden turns or sliding.
- *Groups.* Two walk abreast 0.75 m apart, three abreast or in a V, four and five two by two; in a crowd (or when a
  member is held up) they close into a line within 1.5 s and spread again after. Members spawn at their places.
  Still people's groups (`stillpeople`) use the same formations when walking and stand face to face in a circle
  (F-formation) when standing; nobody stands within 0.7 m of another group's person.
- *Participants.* A participant on foot (and their camera) is an obstacle of 0.9 m radius for the crowd, and no crowd
  walker appears within 2.5 m of one.
- *Corners and stuck walkers.* At a kerb's end in a junction a walker carries on round the corner to the next kerb
  or walks on along its road onto the next stretch (`crowdpeds.corner_next`, `link_corners`: walks checked clear of
  road lanes and buildings) instead of turning back on the spot; at a dead end it stops for 1-3 s first, and it
  crosses at the crossing ahead rather than turning back to one just behind. A route point that brings no progress for
  3 s (within 4 m; 6 s further off) or that is passed is given up. A walker that CARLA holds while it is told to walk
  (a bench, an A-board, a building's corner: things the crowd does not see) feels its way round (`crowdpeds._feel`:
  70 deg either side, then 110, for 1 s each); when no way works it turns back (below). Crossing
  walkers no longer start on top of each other at a short arm's end. A walker kept 1.5 s by a vehicle standing in its
  way (one that stopped for it on the crossing) walks round it, by the end that gives the shorter walk and 1.3 m off
  its side (`crowdpeds.round_way`), instead of waiting for it while it waits for them: the car then finishes crossing
  once its path has been clear for 1 s (yielding). A moving vehicle is still waited for.
- *Narrow pavements (2026-12-23).* Where the room between a facade and the carriageway is under 1.95 m
  (`crowdpeds._narrow`) a group walks in a line, not abreast: in delft_canal the friend on the road side pushed the
  leader along the facade into the next house, 0.2 m farther out, where it walked on the spot. Kerb samples that no pull
  towards the road brings out of a building are no pavement (`clean_kerbs`: a tenth of DelftCentre's lay in houses whose
  fronts stand at the road's edge, and a walker roamed in one), and nobody spawns in or against a facade. A walker
  whose way lies against the houses walks 0.6 m off them, or in the middle of a narrower pavement
  (`kerbs_off_facades`, `_off_facade`).
- *Walls, kerbs and remembered spots (2026-12-13).* The kerb crowd keeps its centre 0.6 m off CARLA's vehicle
  lanes (map.xodr's driving, bus, parking, cycle and shoulder lanes, and netconvert's "restricted" lanes at 30 km/h
  or more, its bus-only lanes; the slower ones are shared foot and cycle paths): a walk that would take it closer is turned along the edge or waits. Its kerb
  points are checked against the same lanes when the
  crowd is planned (`crowdpeds.kerbs_off_lanes`): a point on a lane, or on a strip between two of them (the pavement
  strip CARLA lays between a cycle track and the road), moves to the nearest point 0.6 m off every lane within 8 m,
  across no driving lane and outside buildings; points that cannot are left out of walks, and a kerb side with 30 %
  of its points so (a dual carriageway's median) is no kerb (audit77: walkers walked along bike lanes in twin_drones
  for 41 s and a parking lane in tue_campus_ehmi, and six stood held on Eindhoven's new strip at (1119.5, -1156)).
  A walk whose straight way runs over a vehicle lane for more than 0.5 m (a junction's mouth, a side street, a
  corner of cycle tracks) is a crossing: the walker waits at the kerb for a gap and its light, then crosses
  (`crowd_crosses ... across`). A walker going to a point on a lane (a car's door) is free of the wall in its last
  4 m. A walker that CARLA holds (moving under 0.3 m in 1 s while told to walk: by distance, as a held capsule
  jitters 2 cm a tick) tries three other ways for 1 s each, the next at once when one fails, then turns back once
  along the points it passed (`crowd_turns`) and goes once unseen at its end; one still held stands and goes once
  unseen, and one that has not moved 0.5 m in 12 s goes too (audit77: crowd walkers held 20 s in clumps at the same
  corners were the most common problem of the demo clips, 43 blocking items in 11). A spot where two walkers were
  held by something the crowd cannot see (a bench, an A-board, a facade standing out of its footprint: in
  twin_salamanca CARLA held three walkers at one facade's corner in every take, 0.4 m outside its footprint)
  becomes a body every walker steers round, and route points within 1.2 m of it are given up (`crowd_held_spot` in
  the events). OSM footprints are no wall for the crowd: 11-50% of the kerb crowd's positions lie within 0.25 m of
  one on most maps (outlines reach over the pavement), and walking them as walls left 12 of 120 walkers on
  eindhoven_centre. A twin's own footprints (`twin_buildings.json`, its meshes are built from them) are: the kerb
  crowd keeps 0.6 m off them (the facades stand ~0.3 m out), passes a walker in its way on the side away from a
  facade, holds on to a block's corner point until the way on clears the corner, and spawns on its walk when its
  place lies behind one (`crowdpeds.building_walls`; twin_salamanca 2026-12-19: walkers walked face first into a
  facade for 6 s, and one slid along the road side of a 0.3 m wide footprint for 22 m). The scenery's furniture, lamp
  posts, signs and tree trunks (`scenery.json`) are bodies the kerb crowd walks round, and route points on them are
  given up (`crowdpeds.scenery_props`; a walker pushed into a vending machine 9 s in view). On a generated map the
  building meshes its scenery puts down are the walls (`crowdpeds.mesh_boxes`; 290 of eindhoven_centre's 28,056 kerb
  points lie in one). The crossing crowds keep off the same walls and pieces (`scramble.CrossingModel._off_walls`,
  `props_along`), their ways along the pavement too. A crossing-crowd walker told to walk that CARLA holds for 1.2 s tries the kerb crowd's five
  other ways; after all of them one going to its waiting spot takes the nearest other free spot (none: it waits
  where it is), one on its way in or out gives that path point up, a group member waits 3 s
  (`scramble.CrossingModel._held`, `crossing_held` events; a walker walked 23 s into something on twin_shibuya, and
  walkers walked on the spot 6-13 s at the scramble's corners).
- *Logs and checks.* `walker_intents.csv` (every 0.5 s: what each crowd walker was told). Clip QA (`clip_check`)
  blocks a clip with 3 or more walkers in view that are told to walk but cover under 0.8 m in 4 s for 6 s or more
  (`walker_stuck`), with 2 or more episodes of bodies overlapping in view (`walker_overlap`), or with a walker in
  view told to walk that makes under 35% of its pace in the direction it faces, nobody within 1 m in front, for 3 s
  or more (`walker_wall`: pressing into a building, named from the map's footprints, or into something else it cannot
  pass; `walkerspace.pressing`). A walker a vehicle killed is a finding of the clip QA and of `behaviour_audit`
  (`walker_dead`: its place, time, vehicle and that vehicle's distance; CARLA kills walkers it passes without touching
  them): it blocks while the body is in the picture, else it is a note, and both count the deaths of the whole trial.
  `python -m tools.walker_spacing <trials> --film-only` measures a trial: overlaps, walkers passing through each
  other or through parked bikes and furniture, nearest-neighbour distances, group spacing, sliding, sudden turns,
  U-turns and stuck walkers.
