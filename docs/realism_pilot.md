# Realism pilot: a score per place

How maps are scored against real photos of the same places, and what moved the score. An overview is in the [README](../README.md#realism-pilot-a-score-per-place).

- [How the score works and how rounds are compared](#how-the-score-works-and-how-rounds-are-compared)
- [Scale of the index, and what rounds 72 to 76 changed](#scale-of-the-index-and-what-rounds-72-to-76-changed)
- [Human check, photo poses, broken renders and lenses](#human-check-photo-poses-broken-renders-and-lenses)
- [People, street-level views and held-out photos (rounds 76 and 77)](#people-street-level-views-and-held-out-photos-rounds-76-and-77)

## How the score works and how rounds are compared

`tools/realism_score.py` scores maps against the real world over a frozen set of places
(`experiments/pilot/realism_pilot.yaml`: five places to tune the rules on and three held out): 80 street-level
views per place against real photos (the street-photo comparison and its realism index,
[docs/street_photos.md](street_photos.md)), and nine 200 m squares rendered straight down against the open
aerial photo of the same square (`coupledcarla/aerial.py`: PDOK in the Netherlands, PNOA in Spain, IGN in France,
Geobasis NRW, GSI in Japan; vegetation cover IoU, colour and DINOv2 similarity). `freeze` draws the views and
squares once, `render` and `score` run a round, `table` puts rounds side by side. `render` spawns the scenery once
and, between views of another leaf state, replaces only the props that differ (`Scenery.adopt`: Eindhoven 36,738
actor spawns and removals for a round instead of 259,900), and parked cars only within 250 m of the views
(`--parked-radius`, 0 for all; two thirds of Eindhoven's). A view set that loses its server (a time-out) exits with
75, and `render` then stops the place instead of waiting out the next sets. A rule change counts as an
improvement only when the tuning places improve and the held-out places do not get worse. Only open data is a
target: Google's 3D tiles and Street View are never used to tune anything.

Two rounds are compared on the same views, not on their indices. The index is a median over 30-80 views and moves
by about 0.05 between two rounds of the same world, and each round picks every view's alignment (its heading and
pitch offset against the photo) anew, so a re-picked alignment can pass for a change of the world. `score B
--align-from A` keeps round A's alignment for every view, and `compare A B` gives per place the mean change of the
spot score over the views both rounds share with a 95 % bootstrap interval, in index points too, how many views
were aligned differently, and the change on the views aligned the same. Reference photos that are not street
views are left out of the summary, the index and `compare`: those listed with a reason in
`experiments/pilot/excluded_views.yaml` (indoors, a close-up of one object, people filling the frame, a view from
high up, sky only; looked at one by one) and any photo whose own labels show no ground and no sky.

Before a gap gets fixed, `tools/realism_whatif.py` measures how much closing it would move the score. It makes a
round B from round A's renders, changed in one respect and with nothing rendered again, and B is then scored with
`--align-from A` and compared:
- `grade`: the light and colour graded onto the real photos, per view (an upper bound), per place or for all
  places; tone or colour alone with `--parts`.
- `ground`: street-scale clinker paving projected onto the twin's photo ground.
- `lawn`: the twins' grass texture on the twin's photo ground wherever the BGT maps planted ground (the map's
  `real/bgt.json`; Dutch places only), in the render's own light: what carla-digitaltwins' measured-green lawns
  (`tools/ground_green.py`, round 77) would change before the levels get their new lawn masks. Round 77 (r76b,
  grass on 19 % of TU/e's frames, 3 % of EhvCentre's): spot score TU/e -0.0010 [-0.0059, +0.0036], EhvCentre
  +0.0007 [-0.0013, +0.0026]; "road too wide" 43 -> 43 and 36 -> 35. The segmenter still calls 48-68 % of that
  grass road (before: road, or sidewalk 21-25 %): flat ground under a street camera reads as road even when green.
- `facade`: a generic window grid on the buildings.
- `shadows`: only the darkest part of the luma brightened below a knee, colour kept: a toe lift (black raised) or
  with `--shape gain` a shadow gain (the darks multiplied, black kept). One setting per place, as a camera profile
  could do: a fixed `--lift` for every place, or `--lift fit`, per place the setting that brings its renders'
  near-black share to its photos'.

## Scale of the index, and what rounds 72 to 76 changed

**The index's scale per place.** The street index puts a place's median spot score between two real photos of
random places (0) and two real photos of the same street (1). Most places have too few panoramas to measure that
scale, so they used Eindhoven's. But some places' photos are harder to match than Eindhoven's: two random Shibuya
photos score 0.220 against each other, two random Eindhoven photos 0.250. On Eindhoven's scale that part counted as
a twin deficit. `score` now moves such a place's zero by its own random photo pairs against Eindhoven's
(`random-pairs`: each street photo against three others of the place, no panoramas needed) and keeps Eindhoven's
span. `score.json` and `table` give this index and, beside it, the one on Eindhoven's unmoved scale as reported up to
round 72, plus the mean view next to the median ([docs/street_photos.md](street_photos.md#what-the-scores-mean)).
On round 72's renders this moves Shibuya from -0.22 to -0.07 (r72a; r72g -0.17 to -0.02), TU/e from 0.17 to
0.06 and Salamanca from 0.32 to 0.22 (their photos are easier than Eindhoven's), Kigali from -0.22 to -0.12;
Eindhoven and Lyon (own panorama scale) stay as they were.

Rounds 72 and 73 (Dec 2026, 8 places) ranked the gaps this way:
- The renders are washed out: blacks 30-45 levels too high, highlights 25-55 levels short, and on most twins a
  blue cast. Yet grading them onto the photos lowered the spot score almost everywhere, and a clean camera
  profile scored lower than Dashcam (TU/e -0.005, Salamanca -0.006).
- Paving detail on the photo ground was the only edit that was positive on all four twins.
- Its real version, the lawn master's paving detail (carla-digitaltwins `ue/twin_ground_detail.py`), raised
  EhvCentre by +0.0028 [+0.0005, +0.0053] and DINO similarity on all four twins.
- Round 73's `shadows` what-if (r72a and r72g renders, 8 places): no post-process brightening of the darks moved the
  score. Shibuya's own fit (toe lift 18 levels: near-black 11.2 % to 2.6 % of its renders, photos 3.2 %) gave
  +0.0003 [-0.0014, +0.0019] (r72g -0.0005); the strongest shadow gain -0.0011 [-0.0049, +0.0027]. The same lift
  on every map lowered EhvCentre (8 levels -0.0008 [-0.0017, -0.0002]) and a gain lowered Salamanca
  (-0.0019 [-0.0043, -0.0001]), so no generic shadow floor. The dark canyons lack light and detail, which a tone
  curve cannot add: the real test is a render with more light in the shadows (profile `DashcamShadows`, Lumen
  sky-light leaking, for Shibuya).

**People in the renders (`render --people`).** Round 72's photos show 2-4 people a view on every place (1-3 % of
the pixels; TU/e's campus photos fewer, 0.7) and up to 1.4 riders (Kigali), the renders none. With `--people`
(`realism_score.py render --render-args "... --people"`), each street view gets the pedestrians and cyclists a
trial would have there (`coupledcarla/stillpeople.py`), never taken from the photo it is compared with:
- walkers on the crowd's own kerb lines (off the lanes, out of buildings and water) at the crowd's walkers per km of
  kerb (CROWD's pedestrians per minute of the place, its night rate from 20:00 to 06:00 local time), times the
  kerb's attraction (shops, food, stations, stops, pedestrian counts) and the place type around the camera
  (`landuse.py`); in groups of 1-5, 30 % of the groups standing, the others mid-stride along the pavement at the
  place's walking speed, dressed as the place's people (`walkerlooks.py`);
- cyclists on the lanes bikes may use at the bike window's bikes per km of road (at least CROWD's bicycles per
  motor vehicle times the view's moving cars), at the outer edge of a shared lane, riding its way; cycle tracks
  three times as likely;
- only inside the field of view, 3-60 m from the camera, standing on the level's own ground; a Poisson draw seeded
  by the view's id, so every round sees the same people. `--people-scale` scales the expected numbers.
A person CARLA refuses to spawn (a parked car or a tree in the way) is left out, never the view, and
`renders.csv` records each view's walkers, cyclists and expected numbers. Off by default until an A/B round shows
it helps; the top-down tiles never get people. Squares away from any road get no walkers, as in a trial.

*How many, where and who, fitted on the photos (round 76).* Round 73's people (r73p) were off in both directions
and looked cloned: on TU/e the objects score found 0.6 people and 0.5 cyclists per view in the renders against 0.5
and 0.2 in the photos, in Eindhoven's centre, Salamanca and Shibuya 3-7 times fewer people than the photos; three of
the four white men's outfits of CARLA 1.0 (0045, 0047, 0048) and the omafiets rider (walker 0048's red jacket, 4 of
6 bikes) are red, and walkers stood evenly spread on the kerb samples' 2.5 m grid, many behind buildings. Now:
- *how many*: only the kerb and lanes the camera sees past the map's buildings count (`stillpeople.visible`: of
  r73p's kerb in the field of view 28 % was hidden in Eindhoven's centre, 30 % in Salamanca, 49 % in Shibuya), times
  a factor from `coupledcarla/data/people_calibration.json` (`peoplecal.py`): photo people over render people, as the
  objects score's detector counts them, boxes at least 4 % of the image high (it misses far CARLA walkers more than
  far real people), shrunk towards its prior by 5 people. A view inside a place with photos takes that place's
  factor (the twin and any generated map of the same streets), any other view its place type's (`landuse.py`),
  else the global one. Fitted on r73p (231 views): walkers TU/e x0.55, Eindhoven x2.3, Salamanca x4.8,
  Shibuya x4.2; cyclists x0.46-1.3; by type campus x0.60, arterial x1.7, station x2.8, shopping x2.2, pedestrian
  zone x3.6. Refit after a round with people: `python tools/people_calibrate.py --root ~/cc-tuner10/logs/pilot
  --rounds r76p --maps <maps>` (`renders.csv` now records each view's `people_factor`, `bike_factor`,
  `place_type`, `kerb_visible`, `outfit_repeats`). `--people-calibration off` renders round 73's numbers.
- *where*: walking units gather in clusters (about 3 units each, centres drawn by attraction and 1 + 4 x nearness to
  OSM building entrances, crosswalks and stops, units within about 5 m of their centre), off the samples' grid;
  `--people-rows` restores round 73's spread.
- *who*: each view is dressed as a whole (`walkerlooks.Looks.dress_view`): no outfit twice while the drawn group has
  one the view does not show, then the least shown ones far from their copies; within 15 m of a copy another
  group's walker stands in (for at most 20 % of the view's walkers); a body, a colour or the presentation the view
  already has more of weigh less, and the outfit's warmth follows the season of the view (`walker_looks.csv`
  `colour`, `warmth`). Bikes are drawn alike (each brings its rider), none twice in a view, and their riders count
  as people of the view. The imported walkers 0100-0111 are no longer held (2026-12-13), so Shibuya's crowds have
  their four extra East Asian outfits; `--walker-hold auto` (default) leaves out whatever `walker_holds.json` lists.
- `tools/people_plan_check.py --round r73p` plans every view of a round without a server, the round-73 way against
  the current one (numbers, visible kerb, outfit repeats, colours, women, Clark-Evans spacing).

**Lawn colour (`tools/lawn_colour.py`).** The index sees a lawn as a few per cent of a view. `lawn_colour.py ROUNDS
ROUND --places a,b` reads a round's `spots/` sheets and compares the grass in each photo with the grass in its
render: pixels the scorer's segmentation calls terrain or vegetation in the lower 45 % of the frame (street lawns
come out as vegetation), away from the class edges. Per view it measures brightness against the paving in the same
image, CIELAB lightness, a* (green-red), b* (blue-yellow), chroma and hue, and fine detail (the spread of the log
luminance after a 3 px blur is taken off). Per place it gives the photo and render medians, the paired differences
over views with both, with bootstrap 95 % intervals, and the change of the lawn scalars that would close a
significant gap (`--json` for scripts). Round 78: TU/e's render grass is less green and less yellow than the photos
(a* +4.3 [0.2, 6.7], b* -3.7 [-7.8, -1.2] over 60 views) and EhvCentre's half as detailed; Salamanca and Shibuya
have too few grass views to say.

**Street objects (`realism_score.py objects`).** The index compares layouts, DINOv2 features and edges, and leaves
people and two-wheelers out of both images; a tree, a lamp post or a parked car is a few per cent of the pixels at
most. In round 73, street trees and poles (Shibuya), kerb parking and people all moved it by less than 0.005.
`objects ROUND` counts nine classes in each photo and in its aligned render: people, cyclists, bicycles, cars,
trees, poles, traffic lights, signs and street furniture. Both images are cut from `spots/`, the crop the index
sees. The counts come from an open-vocabulary detector (OWLv2, a few prompts and a minimum score per class), the
area shares from the scorer's Cityscapes segmentation (`coupledcarla/objectscore.py`). The step takes about 2 GB
of GPU and 1 min per round. The photos' detections are cached per alignment, so both rounds of an A/B count the
same photos. It writes two scores per place, and `compare` adds both when both rounds were counted:
- **Per view**: the mean over the classes of |log((render + 1) / (photo + 1))|, each term capped at 10 against 0,
  against the same distance between random photos of the place. The object index is 1 - render / random: 0 means
  as far from the photo as a random photo of the place, 1 means the photo's own counts. This index suits objects
  that stay put (trees, poles, signs, parked cars).
- **Density**: per class the mean log ratio over all the views (the bias: > 0 means too many). The density index is
  1 - sum |bias| / the bias of renders with none of the objects. 0 means as far off as a world without them, below
  0 means further off. People are wherever they happen to be when the photo was taken, so this score, not the
  per-view one, says whether a place has the right number of them.

`compare` also counts the views whose scored render changed at all (more than 0.1 % of the pixels by more than 40
levels), with their counts. Round 73, B against A on the same views, density index points [95 %]:

| A/B | place | views (changed) | density index points | what moved (bias A -> B; per view render, photo) |
|---|---|---|---|---|
| r73p people | EhvCentre | 79 (21) | **+0.056 [+0.030, +0.087]** | people -0.64 -> -0.37 (0 -> 0.63, photos 1.89) |
| r73p people | Salamanca | 37 (10) | **+0.042 [+0.016, +0.072]** | people -0.97 -> -0.73 (0 -> 0.43, photos 2.97) |
| r73p people | Shibuya (vs r73f) | 26 (4) | **+0.083 [+0.019, +0.158]** | people -0.74 -> -0.44 (0 -> 0.54, photos 2.31) |
| r73p people | TU/e | 80 (33) | +0.033 [-0.083, +0.093] | people -0.27 -> +0.01; cyclists -0.12 -> +0.15 (0.51, photos 0.20); bicycles -0.10 -> +0.26 (1.01, photos 0.42) |
| r73k parking | Salamanca | 37 (12) | +0.012 [-0.006, +0.031] | cars in the changed views 2.25 -> 2.33 (photos 7.67) |
| r73k parking | TU/e | 80 (13) | -0.015 [-0.038, +0.009] | none |
| r73j JP props | Shibuya | 26 (6) | +0.008 [-0.059, +0.024] | trees in the changed views 0.17 -> 0.83 (photos 0.17), poles 0.67 -> 0.50 (2.17) |
| r73f facades | Shibuya | 26 (26) | -0.043 [-0.082, +0.016] | fewer poles and signs found (0.62 -> 0.50, 0.12 -> 0.04) |

- The people round moves the density index clearly on three of the four twins: the change in |bias| for people
  is -0.24 to -0.29, and every interval excludes 0.
- On TU/e the people are right (0.64 a view against 0.55), but the cyclists and bicycles now overshoot. The
  per-view object index falls by 0.085 [0.041, 0.131] there, because people and cyclists stand in views whose
  photos have none.
- Kerb parking and the Japanese props barely reach the scored crops, which are the photos' framing, not the wider
  render. Only 12 of Salamanca's 37 views, 13 of TU/e's 80 and 6 of Shibuya's 26 changed at all, and 2, 4 and 4
  of them by more than 2 % of the pixels. No score of these views can show such changes. They need views that look
  along parking lanes and planted pavements.
- The detector sees fewer trees in the photos than in the renders. A photo's canopy merges into one green mass, so
  the tree class reads "too many" on every twin (TU/e 4.4 against 1.0 a view). Read tree changes as changes, not
  as levels.

## Human check, photo poses, broken renders and lenses

**A human check (`tools/realism_pick.py`).** `page A B --places ... --out DIR` writes a static page (index.html
and img/). Per view it shows the real photo and the two rounds' aligned renders, left and right at random
(balanced). The viewer clicks the render that looks more like a real street, or "can't tell" (keys 1, 2, 0). Views
whose two renders do not differ are left out, as are the excluded reference photos. Each photo's credit from
ATTRIBUTION.csv is shown under it, and the sources and licences are in the footer. The page is for internal review
and is served nowhere. Choices stay in the browser (localStorage) until "Download CSV". `tally picks*.csv` gives
round B's win rate over the decided views per place and overall, with a Wilson 95 % interval and a sign test.

**Better photo poses (`tools/realism_pose.py`, `coupledcarla/posefit.py`).** A photo's GPS position and compass
heading are often off by metres and degrees, and its pitch is not known: then the render shows another scene than
the photo and the view tells nothing about the twin. The check's own heading/pitch search (coarse layout IoU, 3 deg
steps, +-12 / +-6 deg) ended at the edge of its range for about half of round 73's views: with nothing holding it
near the stated pose, the turn made up for differences of the twin. `refine ROUND` searches the turn again inside
the existing wide renders (no CARLA) at 1.5 deg steps with the spot score's own parts (layout IoU and boundary F,
then DINOv2's patch similarity on the six best layout candidates) minus a pose prior (8 deg heading, 4 deg pitch at
1 sigma), and writes `pose.csv` and `pose_align.csv`; `realism_check.py compare --align-from .../pose_align.csv`
scores any round with that turn. `usable` counts the views whose photo and render show the same scene (the pick
page's rule, `posefit.mismatched`), and `realism_score.py compare A B --same-scene` leaves the others out of an A/B.
Views still mismatched get position candidates: `candidates` moves each by a few metres along and across its
heading (4 and 8 m forward/back, 3 m left/right) plus a control at the stated position (`c0`), as frozen view sets
with ids `<id>~<offset>` that render as one round with a wider margin (+-20 / +-8 deg); `score` splits that round
per offset and compares each, and `pick` keeps a move only when its photo and render show the same scene, the
camera did not land on a roof, and its spot score beats the control's by 0.03; it writes `views_posefit.csv`, the
view set with the corrected poses, for later rounds.

**Broken renders (`coupledcarla/renderdefects.py`).** `realism_score.py score` writes `<place>/defects.csv` per round
(also `realism_score.py defects ROUND`), one row per view with its flags: `dark_ground` (the lower part nearly black
under a lit sky: a surface over the camera, such as a ground slab under a viaduct), `inside` (one non-open class fills
the labels: the camera in a building or vehicle), `flat` (one colour), `sem_invalid` (the `_sem.png` is a picture,
not labels), `under_surface` (renders.csv `overhead_m` under 3 m: something solid just over the camera, from a ray
cast at render time) and `wide_fov` (render wider than 130 degrees, information only). `realism_pick.py page` leaves
out views with a blocking flag in either round. The render also waits for the semantic camera's first labels, and its
moving cars stay on the camera's own level (no cars on a deck over it). On CARLA 1.0 the scenery spawns a stand-in for
meshes that render broken (`scenery.BROKEN_10`: the sugar maple SM_Acer01_B's crown of shards) and, for CARLA 1.0's
maples and oaks, which stand half bare in summer with neon-green or yellow-green leaves, and walnuts, whose leaves are
black-brown in June (`scenery.THIN_10`: 57 % of the TU/e twin's 8,476 trees, 44 % of DelftCentre's 2,374), full-crowned
broadleaves of the same height: oaks become red oaks at a smaller size, maples sassafras or red oaks, walnuts sassafras,
one choice per species and 80 m block (`full_crown`: an avenue is one species, a town is not). The mix becomes, on
TUeCampus, red oak 43 %, sassafras 37 %, white ash 16 %, ash 4 %; on DelftCentre sassafras 42 %, red oak 39 %, white ash
20 %.

**Trees with a crown for a trunk.** About 15 of CARLA 1.0's legacy trees carry one generated collision box or hull over
trunk and crown (`data/tree_collision_1.0.json`): at a walker's height SM_QuercusRubra01_D's reaches 6 m from the trunk,
SM_Ash01_B's 8 m. Nothing shows it, but walkers and cars stop at it: 16-56 % of the trees of every twin reached over
1 m, and Salamanca's walkers pressed into thin air 2-4 m from the oaks' stand-ins for up to 20 s (2026-12-23). Such a tree now
spawns as the same species' slim-bodied mesh at the same height (`scenery.slim_trunks`), the crowd walks round what
the spawned tree's collision really covers (`scenery.tree_body`), and `tools/ue_tree_collision.py fix OUT.json --save`
gives the assets themselves a box round the trunk in an editor tree, for the next package (`list` measures them again).
Which of the two a server has is measured, not assumed: each such tree is put up once high over the map and rays are
shot at it (`scenery.measure_trees`; a ray meets the same simple collision as a walker, while a walker spawned inside it
is moved out, not refused); with a trunk-sized body it stays its own species. An editor server builds the body of a mesh it
loads for the first time a few ticks later, so the measuring waits for every tree to answer (40 ticks or 20 s at
most); one that never does counts as wide. `ue_tree_collision.py table OUT.json` lists every other mesh the maps place whose body stands out from it.

**Nobody starts inside a house.** 3-4 of Salamanca's 110 walkers did, 0.5-2.5 m in, and pressed against the walls from
inside (2026-12-23). Friends spawned beside a leader who had just been moved out of a facade: they now take its other side
or walk in a line with it. Doors came on the next wall behind a facade nearer than 2 m: 16-37 % of the door points of
five maps lay inside houses, now none (`livingcity.door_ways`). A place in a footprint is left for the walk's first
point outdoors (`CrowdSim._out_of_wall`; a crossing's walkers: `CrossingModel.outdoors`), except in a passage the road
runs through as well; a walker with no such place is not spawned.

**Round a post, not up to it.** A walker whose way leads into a post, bin or trunk turns by the smallest angle that clears
it, and never towards a kerb or a facade with no room (`walkerspace.round_things`, in both crowds). Things push nobody and
are never waited for; only people are. A wide obstacle, or a row no walker fits between, is
passed as one piece, at its end with room (`walkerspace._past_wide`): Salamanca's crossing walkers turned back and forth
for 18 s before a 3.9 m bus shelter across the pavement whose other end stands at the kerb.
The crossing crowd now knows every scenery piece along its way with its real size too (before, a wide one was a few poles
in a row to it), and leaves out points of its way that lie inside one.

**Photo lenses (`coupledcarla/lens.py`).** The renders are pinhole images, but many street photos are not: action
cameras, dash cameras and some phones record with barrel distortion, and ultra-wide phone photos reach 120 degrees.
Compared as they were, a distorted photo's outer third sat up to 45 % of its radius away from where the render put
the same ray, and a 120-degree view spent half of its pixels (in photo and render alike) on the few degrees next to
the camera, where the render's edge is stretched 4x and a tree 3 m away fills the frame. Mapillary gives each
image's camera model from its structure-from-motion (`camera_type` perspective / fisheye / spherical, focal length,
k1, k2, OpenSfM's models); views.csv keeps it in four columns (`camera_type`, `focal`, `k1`, `k2`; blank: a
pinhole photo at its `hfov`, as for older files and for Panoramax/KartaView/Commons, whose EXIF gives the focal length
only; a lens or camera named fisheye there is taken as an equidistant fisheye). `realism_check.py compare --lens`
(default `on`) compares each photo in one projection: a photo whose border lies more than 2 % of its width from
where a pinhole camera would put it is undistorted to a pinhole camera with its own focal length, cropped to the
largest centred rectangle it covers, and every pinhole photo is cropped to at most `lens.MAX_HFOV` (100 degrees)
wide and high (`--lens 90` another maximum, `--lens off` the old way). The render is cut at the same focal length,
so no new render is needed; other photos keep their row and their numbers. compare.csv says per view what was
compared (`cmp_width`, `cmp_height`, `cmp_hfov`, `lens`) and summary.json the rule; `realism_score.py score
--align-from A` takes A's rule (rounds scored before this: `off`), so an A/B compares both rounds' photos the same
way, and `compare` warns when two rounds differ. `realism_score.py lens [--round R] [--write] [--fetch]` fills the
camera models into older views.csv from the photo folder's Mapillary cache (or the graph API) and lists the views
the rule changes. `realism_check.py render --lens on` sizes the wide renders for the compared photo instead of the
row's hfov (a narrower render for a wide photo; leave it off while A/B rounds are compared with older baselines).

## People, street-level views and held-out photos (rounds 76 and 77)

**A/B rounds that change people, and the turn they are scored at (round 76).** Two things made an A/B look worse
for B than it was. (1) Each round's spot score leaves out its own people and cyclists (the IoU and the edges of the
boundary F skip unlabelled pixels), so a round with walkers is judged on fewer, other pixels than its baseline:
walkers stand on the ground line, where photo and render agree best, and the segmenter labels a fringe around them
as building, pole or vehicle (it also misses a fifth to a half of CARLA's walker pixels). `realism_check.py compare
--align-from A --pair-with <A's place folder>` (what `realism_score.py score --align-from A` does unless `--no-pair`)
therefore also cuts A's render at the same turn and scores both rounds over the same pixels: the union of both
renders' people (CARLA's own semantic tags) and the photo's, grown by `streetphotos.PEOPLE_HALO` (2) x the edge
tolerance, is left out of the IoU, of the boundary F (an edge outside the mask may still match inside it) and of
DINO patch (patches more than a quarter covered); the coarse IoU counts the same classes for both (a sliver
crossing the 0.5 % class threshold in one render only made a third of its IoU jump), and views more than half masked
are left out. compare.csv gets `pair_*` (B) and `pair_a_*` (A) columns and `pair_masked`; `realism_score.py compare` adds a column "change, shared pixels (paired)". Round 76, r73p vs r73a on TU/e: -0.0027 [-0.0046,
-0.0012] per round, -0.0006 [-0.0015, +0.0003] on shared pixels. Leaving people out of each round on its own does
not help: it makes B's pixels harder still (TU/e r73p: -0.0057 instead of -0.0027).
(2) A turn fitted on A's render alone (A's own search or `realism_pose.py refine A`) favours A at every view where
the fit hesitates between turns: r73p vs r73a on TU/e is -0.0027 at r73a's refined turn and -0.0006 at r73p's.
`realism_pose.py refine A --with B` fits one turn on both rounds' renders (`pose_align_with_B.csv`); score A and B
with `--align-from A --align-csv pose_align_with_B.csv`. compare.csv also says how much of each image is people
(`real_people_share`, `render_people_share`); whether a place has too many or too few people is
`realism_score.py objects`' question (counts per view, photo against render), not the spot score's.

**Street-level views (`realism_score.py freeze-street`).** The frozen views are framed on the photos, and most photos
are dashcams and car-roof panoramas in the middle of the road looking along it. Facades stand 15-40 m away at the
sides, and parked cars and props are a few pixels. Round 73's parking, Japanese props and facade detail therefore
scored flat, and 12 of Pavlo's 14 facade picks were "can't tell". `freeze-street` adds a set of views taken where a
pedestrian stands, looking at something close, from the same photo sources (`coupledcarla/streetset.py`):
1. Candidates: every daytime photo in the box, one per 10 m, source and heading sector. Each panorama gives eight
   cuts, every 45 degrees and 10 degrees up, so a panorama on the road also gives the views along its kerb. Photo
   sequences that move faster than 10 km/h are left out: a camera on a car or a bike has its bonnet, roof, helmet
   or handlebars in the frame, which no render has and the segmentation calls road.
2. Geometry, from the map the views are rendered in: for a twin its OpenDRIVE lanes, footprints, parked-car slots
   and props. The camera must not stand in a footprint or against a wall, nor over the map's water off its lanes
   (a quay photo whose position fell into the canal is rendered from the canal bed; the photo-framed `freeze` leaves
   those out too). A lane on a bridge or along the quay edge counts as a lane. Its view must reach a facade within 25 m,
   or parked cars, or props. A frame that would be mostly wall is left out, since the score cannot align it. The
   pavement, an open square and the kerb rank above the middle of the road.
3. Content, from the photo's own segmentation: it must show pavement or cars, and a building or cars. It must not be
   mostly road or sky, and its building share must agree with the geometry's (a position off by a street). A frame
   whose bottom rows are vehicle or rider (the camera's own mount), or which people and bikes fill, is left out.
4. The set: the best 40 by score, spread over the box, one per photo.
5. Poses without a photo (source `twin`, `--sample`, default 10, more where the photos fall short of 40): points on
   the twin's pavement lanes, at least 25 m apart, looking along the pavement or a little off it, kept by the same
   geometry rules. They have no realism index (no photo); the pick pages show their two renders side by side and ask
   which looks more like a real street. A place where few people walked with a camera (a campus) still gets views
   at the kerb.

The set lands in `frozen/<place>/street/` (views.csv, run.json, ATTRIBUTION.csv, street.csv with each view's
geometry and photo shares, selection.json with what each step kept). `render ROUND --top-sets top,top150,street`
renders it as the street views are, with the same `--render-args` (people, profile, season). `score` scores it into
score.json's `street` entry, and `compare A B --set street`, `objects ROUND --set street` and
`realism_pick.py page A B --set street` work on it (the views without a photo only on the pick pages). An A/B
needs the set rendered in both rounds.

**Held-out photos and a second measure (round 77).** Every A/B decision rested on one photo per view and one
score built on two models (SegFormer labels, which also pick the turn each view is scored at, and DINOv2 patches).
A change could then fit those photos' accidents, or those models' blind spots, rather than the street. Two checks
report beside the spot score:
1. **Held-out photos (`realism_score.py freeze-heldout`, `coupledcarla/heldout.py`).** Up to three more photos per
   rendered view from other rides: within 8 m of the camera, another sequence and another day than the view's own
   photo, in daylight, no action cam or fisheye, and no photo of any frozen set. A panorama is cut at the render's
   heading; a framed photo must look within 20 degrees of it and the wide render must cover 75 % of its width; the
   turn goes into the view as `yaw_offset`, and `realism_check compare` searches the alignment around it. The set is
   drawn once from the photo caches (Mapillary's unthinned image search included) into `frozen/<place>/heldout/`
   (street views) and `heldout_street/` (the street-level set), with its own photo folder, and no tuning step uses
   it. It has no renders of its own: `score-heldout ROUND [--align-from A]` links the round's renders of each
   photo's view into `rounds/<round>/<place>/heldout/` and scores them, and `compare A B --set heldout` gives the
   A/B, counting the photos of one render as one view in the interval. Coverage at the four tuning places (8 m,
   base r76b): Eindhoven 28 of 80 views (57 photos), TU/e 27 of 80 (68), Salamanca 11 of 39 (24), Shibuya 6 of 32
   (10); street-level set 19/50, 4/40, 8/50 and 12/50.
2. **A second measure (`realism_score.py embed`, `coupledcarla/embedscore.py`).** SigLIP 2 (`google/siglip2-base-patch16-256`,
   Apache 2.0; not trained on Cityscapes, not a DINO, not the CLIP inside OWLv2) embeds the photo as compared and the
   render cut at the view's stated pose (no alignment). Per view: the cosine of photo and render; per place: an
   index between a random render of the place (0: the photo against three other views' renders) and a second photo
   of the same spot (1: the photo against its held-out photo), and the kernel inception distance (KID, unbiased MMD
   with the cubic kernel) between the renders and the photos, with the held-out photos (same spots) and the other
   places' photos as its reference points. KID and not the Frechet distance: 30-80 views against 768 dimensions
   leave FD's covariance singular. `embed ROUND [--set street|heldout|heldout_street]` writes `embed.csv` and
   `embed_summary.json`; `compare A B` then adds the change of the cosine and of KID with 95 % intervals. CPU is
   enough (about 0.1 s an image; the model is downloaded once, about 1.5 GB).

Each round from now on: `score-heldout B --align-from A` and `embed B` (plus `--set street`, `--set heldout`) after
`score` and `objects`, and `compare A B`, `compare A B --set heldout`. Keep a change when the spot score does not
drop on the held-out photos either, and read the second measure beside it. The second measure sees what the paired
spot score leaves out (people) and how far the rendered look is from a photo.

What the check found when it re-scored rounds 73-76 (report `pilot/tuner/round-77-logs/scorecheck77`):
- **The kept changes hold up.** None of them turns round on the held-out photos. The spot score's A/B changes were
  all under 0.003, and nearly all were inside noise on both photo sets.
- **The renders score lower on the held-out photos, but not because of tuning.** They score 0.02-0.035 lower there
  at Salamanca and TU/e, and r73a, before those rounds, had the same gap. So the gap is a difference between the
  photo sets.
- **The second measure sees people and parking.** People lower KID at all four places (4-5 % of its distance), and
  kerb parking raises the cosine.
- **The renders are still far from the photos.** On SigLIP the renders stay only 0.09-0.23 of the way from a
  random render to a second photo of the spot. The four places' renders are nearer each other than to the photos.
