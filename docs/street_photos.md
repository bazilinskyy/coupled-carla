# Street photos: how close is a map to the real street?

`tools/realism_check.py` puts real street-level photos next to CARLA renders taken from the same place, height,
heading and field of view. It scores how alike they are and says in words where they differ. A second part checks
the map's street objects against what the photos show: lamps, signs, benches, bins and the like. It reports what a
correction would change, and it can apply the changes. The code is in `coupledcarla/realism.py` (sources, views,
layout metrics) and `coupledcarla/streetphotos.py` (Mapillary, the extra metrics, the objects and the corrections).

## Sources

| Source | Key | Licence | What it gives |
|---|---|---|---|
| [Panoramax](https://panoramax.xyz) | none | CC BY-SA 4.0 (per picture, read from its metadata) | 360° panoramas and action-cam photos with position, heading and camera |
| [KartaView](https://kartaview.org) | none | CC BY-SA 4.0 | phone and dashcam photos (the keyless v2 API lists at most 500 m around a point) |
| [Wikimedia Commons](https://commons.wikimedia.org) | none | per file (CC BY, CC BY-SA, CC0, PD) | geotagged photos with a camera heading |
| [Mapillary](https://www.mapillary.com) | `mapillary_token` | CC BY-SA 4.0 | photos and panoramas, and *map features*: street lights, signs, poles, bins, benches, hydrants and more, placed from many photos |

Coverage of the boxes used so far (2026-11-16; `realism_check.py sources <experiment>` writes it to
`maps/<name>/real/streetphotos/coverage.json`):

| Box | Panoramax | KartaView | Commons (with heading) | Mapillary photos (panoramas) | Mapillary map features |
|---|---|---|---|---|---|
| 🇳🇱&nbsp;Eindhoven centre (`eindhoven_centre`, 1.6 x 1.6 km) | 1,727 (846 panoramas, 2024-25) | 85 | 218 | 64,219 (19,901), 2009-2026 | 28,121 |
| 🇳🇱&nbsp;TU/e campus (51.4453-51.4524 N, 5.4813-5.4991 E) | 791 (188 panoramas, 2022-26) | 6 | 1 | 11,738 (1,758) | 3,883 |
| 🇺🇦&nbsp;Chernihiv (`chernihiv`, 1.4 x 1.4 km) | 0 | 0 | 71 (22 dated in daylight) | 11,993 (4,868), 2018-2022 | 4,721 |

Requests are spaced per host (Mapillary tiles 0.2 s, graph 0.1 s, Panoramax 0.5 s) and retried with backoff on
429 and 5xx. Mapillary's published limits are far above that (forum figures: 50,000 graph requests per minute,
50,000 tile requests per day). Everything is cached under the map folder, which is not in git:

- `real/streetview_<source>.json`: the photo metadata.
- `real/streetphotos/`: photos (`real/`), panoramas (`panos/`), their labels (`seg/`), Mapillary tiles and image
  records (`mapillary/`), coverage and the street-object evidence.

Mapillary tiles are fetched again after 30 days. Each run credits the photographers in `ATTRIBUTION.csv`, on every
contact sheet and on every spot image.

### Getting a Mapillary token

1. Log in at mapillary.com (a free account), open **Dashboard > Developers** and **Register application**. Any
   name will do. Tick **Read** under what the application may do: without it the graph API refuses every image
   (see below).
2. Copy the application's **client token**. It starts with `MLY|`.
3. Put it in the project's `secret` file as `"mapillary_token"`. `python -m coupledcarla.settings --set
   mapillary_token` asks for it without echo. It can also go in `$MAPILLARY_TOKEN`, or in the older
   `~/.config/coupled-carla/mapillary_token` (mode 600). `python -m coupledcarla.settings` shows whether it is set,
   without printing it.

Never paste the token into a chat, a commit, an issue or a log. The code sends it only to Mapillary. The tiles
take it in the URL, so the HTTP client's error messages never include the URL.

**What the token unlocks.**

- *Map features*, from the tiles: positions and classes of lamps, signs, poles and furniture. This works with the
  current token, on every map.
- *Photos and panoramas*, from the graph API, with a client token whose application has read access (the
  first token of 2026-11-16 had none; the second, 19:37, works). Its image search (`graph.mapillary.com/images`)
  gives the camera, the heading corrected by structure from motion and a signed thumbnail URL (2048 px). Looking an
  image up by its id gives everything but the URL, so a fresh URL is found by searching a 60 m box around the
  image. Dense boxes answer HTTP 500 ("reduce the amount of data"), so the box is searched in 0.002° tiles and a
  tile that still fails, or fills the 2,000-image page, is split in four. Searches are cached for 30 days.
- Images are left out, and counted, when:
  - Mapillary serves no image file for them. That is every image in Ukraine in 2026, so Chernihiv has no
    Mapillary photos either: the search finds 11,269 in its box (the tiles 11,993), all withheld.
  - They come from a fisheye camera.
  - Both headings are exactly 0. That means none was recorded, as for the GoPro Fusion panoramas of Chernihiv.
- Mapillary panoramas are taken at 2.2 m (car roofs) and its other photos at 1.4 m (dashcams, phones), like the
  other sources' views.

## Running it

```bash
export COUPLED_CARLA_MUTE=1 SDL_AUDIODRIVER=dummy           # nothing on the speakers
python tools/realism_check.py sources  experiments/chernihiv.yaml                      # what each source has
python tools/realism_check.py prepare  experiments/eindhoven_centre.yaml --out logs/sp --labels [--box s,w,n,e]
python tools/realism_check.py render   experiments/eindhoven_centre.yaml --out logs/sp --port 2500   # CARLA, GPU
python tools/realism_check.py pairs    experiments/eindhoven_centre.yaml --out logs/sp   # real-vs-real baseline
python tools/realism_check.py compare  --out logs/sp                                     # metrics, sheets, spots
python tools/realism_check.py objects  experiments/chernihiv.yaml --evidence mapillary   # street objects
python tools/realism_check.py objects  experiments/eindhoven_centre.yaml --evidence mapillary_panos --validate lamp
python tools/realism_check.py table    logs/sp_before logs/sp_after                     # runs side by side
```

- **prepare** picks the views: one per 20 m, direction and source; daylight only; no handlebar action cams.
  Panoramas are cut to a 90° view. `--box` keeps only part of the map (for example the TU/e campus inside
  `eindhoven_centre`). `--labels` segments the photos now, so that compare only has the renders left.
- **render** works on CARLA 0.9.16 (an OpenDRIVE map with its scenery) and on CARLA 1.0 levels
  (`map.carla_level`). It renders each view wider than the photo, so that photo heading errors can be searched
  (±12° yaw, ±6° pitch; panoramas ±30°). The camera is set at the source's typical height:
  - 2.1 m: Panoramax panoramas, from a pole on a cyclist's backpack
  - 2.2 m: Mapillary panoramas, mostly car roofs
  - 1.4 m: dashcams
  - 1.5 to 1.6 m: phones and Commons photos

  Weather and sun are set from the photo's hour.
- **compare** segments both images with SegFormer-B2 (Cityscapes; NVIDIA's research licence). With
  `--no-perceptual` it skips DINOv2-base (Apache 2.0). Every model runs on CPU too.
- **objects** is described under "Street objects" below.

Outputs in `--out`:

- `compare.csv`: one row per spot.
- `summary.json`: medians, the map score, the most frequent differences, the worst spots and the realism index.
- `sheets/twin_NN.jpg`: contact sheets, best spot first.
- `spots/<id>.jpg`: each spot side by side: photo, render, both layouts, scores, differences and credit.

## What the scores mean

Before anything is measured, each photo is put in the render's projection (`--lens`, default on;
`coupledcarla/lens.py`): a photo with lens distortion (Mapillary's camera model in views.csv: `camera_type`,
`focal`, `k1`, `k2`) is undistorted to a pinhole camera with its own focal length and cropped to what it covers,
and any photo wider or taller than 100 degrees is cropped to 100. The render is cut at the same size. compare.csv's
`cmp_width`, `cmp_height`, `cmp_hfov` and `lens` say what was compared.

All scores compare the photo and the render after the alignment search.

| Score | Meaning |
|---|---|
| `al_miou_coarse` | IoU of where ground, buildings, vegetation and sky are (0-1). Road and pavement are merged, because Dutch red cycle paths and brick pavements swap between them in the model. |
| `boundary_f` | Boundary F-score (0-1): the share of each image's outlines (ground/building/vegetation/sky edges, poles, cars) within 1 % of the width of the other's. Tests whether the street's edges, kerbs and skyline line up, which area overlap misses for thin strips. |
| `al_skyline_mae_deg` | Mean difference, in degrees, of the highest non-sky pixel per column. |
| `dino_global` | Cosine similarity of the two images' DINOv2 image tokens. Answers "is it the same kind of place?"; a perceptual measure that reacts to looks as well as to layout. |
| `dino_patch` | Mean cosine similarity of DINOv2 patch tokens at the same places. Answers "do the same things appear in the same parts of the view?" |
| `colour_hist_sim` and image statistics | Colour, contrast, saturation and fine detail (see the README). |
| `spot_score` | Mean of `al_miou_coarse`, `boundary_f` and `dino_patch`, one number per spot (0-1). |
| map score | Median spot score × 100. |
| realism index | Per measure: where the map's median lies between real photos of random places (0) and a second real photo of the same street 10-25 m on (1). The scale comes from `pairs`. Maps without enough panoramas use Eindhoven's scale, with its zero moved to the place's own random photo pairs in the realism pilot (below). |

The real-vs-real scale (Eindhoven, 100 pairs of Panoramax panoramas):

| Pair | Coarse IoU | Boundary F | DINO global | DINO patch | Spot score | Skyline (°) |
|---|---|---|---|---|---|---|
| Same place, another ride | 0.544 | 0.445 | 0.781 | 0.477 | 0.467 | 2.4 |
| Same street, 10-25 m on | 0.536 | 0.431 | 0.849 | 0.525 | 0.498 | 3.8 |
| Random place in the box | 0.328 | 0.298 | 0.376 | 0.335 | 0.305 | 6.6 |

So a map score of about 50 means "as alike as two photos of the same street", and about 30 means "as alike as a
photo of somewhere else".

**A place's own zero** (`tools/realism_score.py`, since Dec 2026). Some places' photos are harder to match than
Eindhoven's: busy scenes with little sky or ground. Two random Shibuya photos score 0.220, two random Eindhoven photos
0.250. On Eindhoven's scale that difference shows up as a twin deficit. A place without 30 neighbour and 30 random
panorama pairs of its own therefore gets its own zero: `realism_score.py random-pairs` compares each of its street
photos with three others of the same place, drawn at random and scaled to the same size, with no alignment, and
measures the coarse IoU, the boundary F, the DINOv2 patch and global similarity, and their spot score. No panorama
is needed. Eindhoven's random photo pairs are measured the same way. The place's zero is then Eindhoven's random
end moved by the difference of the two means (place minus Eindhoven), and its same-street end moves with it, so the
span stays Eindhoven's: too few neighbour pairs exist elsewhere to measure one. The pairs are cached beside the frozen
views (`random_pairs_<n>_<hash>.json/.csv`, one per set of views: a twin's box can hold fewer views than the
0.9.16 map's). `score` writes both indices into `score.json`, `street_index` on the place's own scale and
`street_index_ref` on Eindhoven's as reported before, and both again for the mean view (`street_index_mean`,
`street_index_ref_mean`) next to the median; `table` shows them side by side.

**Differences in words** (`differences` in `compare.csv`; the map's counts are in `summary.json`). Each image is
cut into thirds (left, middle, right) and a lower half (the street). A difference is reported when a class's share
differs by more than these limits (in percentage points):

- **missing building / a building where the photo has none** (left, middle, right): building share differs by more
  than 12.
- **missing trees / trees or greenery where the photo has none**: vegetation share differs by more than 10.
- **road too wide / too narrow**: road share of the lower half differs by more than 12.
- **pavement missing or too narrow / more pavement than the photo**: pavement share of the lower half differs by
  more than 8.
- **cars in the photo, few or none in the render**: cars cover more than 3 % of the photo and under a third of
  that in the render.
- **poles, lamps or signs missing**: the photo has more than one percentage point more of them, and more than
  twice the render's share.
- **skyline N° too low / too high**: the mean skyline difference is more than 3°.
- **more open sky than the photo**: sky share differs by more than 10, when the skyline rule did not fire.

The four largest are kept per spot, largest first. They describe the view, not the cause. A tree in the photo in
front of a building reads as "missing trees"; it can also come from the photo's position (the GPS is off by 2-5 m).
Use them to find the spots worth a look, then look at the spot image.

## Held-out photos and a second measure (round 77)

The spot score above is what the realism pilot's rounds were tuned on, with one photo per view. Two checks guard
against tuning to that photo or to the score's models rather than to the street (`tools/realism_score.py`; README,
"Held-out photos and a second measure"):

- **Held-out photos** (`coupledcarla/heldout.py`, `realism_score.py freeze-heldout`, `score-heldout`): up to three more
  photos per rendered view, within 8 m, from other rides and days, never in a frozen set; scored against the same
  renders with the same compare (a framed photo that looks off the render's heading carries `yaw_offset`, and the
  alignment is searched around it).
- **SigLIP 2 embeddings** (`coupledcarla/embedscore.py`, `realism_score.py embed`): photo-render cosine at the stated
  pose, on a scale per place from a random render of the place (0) to a second photo of the same spot (1), and KID
  between the place's renders and photos. It shares no model with the spot score (SegFormer, DINOv2) or the object
  score (OWLv2).

## Vision-model critique (optional)

`realism_check.py critique --out <run>` shows a vision-language model each spot's photo and its aligned render. The
model lists what a person would notice as JSON: category (materials, objects, buildings, greenery, wear, lighting,
sky, layout, other), what, where in the image, and severity 1-3. Per run, the differences are grouped into themes
(a category and a word several differences share, for example *materials: brick*) and ranked by the summed
severity of the spots naming them: "what makes it look fake". It writes:

- `critique/<id>.json`: one file per spot, with the model's raw answer.
- `critique_summary.json`: the ranked themes.
- `summary.json`'s `critique`: the top themes, next to the scores.

It is off by default: only this command runs it. Two backends:

- **Claude** (`--backend claude`, or `auto` when the key is set): it needs `anthropic_api_key` in the project's
  `secret` file, or `$COUPLED_CARLA_ANTHROPIC_API_KEY`. The tool never uses an ambient `ANTHROPIC_API_KEY`. Model
  `claude-opus-5-5` at effort `medium`, with the JSON schema enforced and server-side fallback on refusals. Without
  the key the command is skipped with a note.
- **A local open model** (`--backend local`, or `auto` without a key): Qwen2.5-VL-7B-Instruct (Apache 2.0, 16.6 GB
  download), loaded in 4 bits with bitsandbytes so it needs about 6 GB of GPU memory. Run it under
  `~/cc-carla.lock` on lin4080, so no CARLA server shares the GPU.

`--max-spots` (default 40) spreads the critiqued spots from the worst score to the best. The spot images are
real photos, so only the open sources' photos go to the model; Google Street View is never used (its terms
forbid it).

**First results with the local model** (2026-11-16, Qwen2.5-VL-7B in 4 bits on lin4080, 30 spots per run spread
over the scores, about 9 s per spot). The top themes per run, by summed severity:

| Run | 1 | 2 | 3 | 4 | 5 |
|---|---|---|---|---|---|
| `eindhoven_centre` 0.9.16 | trees (22 spots) | ground smoother and more uniform (12) | plants (13) | flat lighting, no shadows (12) | sky a solid colour, no clouds (13) |
| EhvCentre twin | trees missing (29) | ground surface missing or smoother (17) | ground smoother, more uniform (16) | no clouds (14) | even, less dynamic lighting (13) |
| Campus, Mapillary views | trees, "no leaves" (24) | grass uniform and bright green (23) | asphalt road surface (15) | road (11) | trees' leaves (13) |
| `eindhoven_centre`, Mapillary views | trees (23) | sky a solid colour (14) | brick texture (10) | ground smoother (9) | ground uniform (9) |

The model agrees with the layout scores (trees first everywhere). It adds what the layout cannot see: ground
surfaces too smooth and uniform (no bricks, joints or wear), a cloudless solid-colour sky, flat light without
shadows, and dirt and wear missing.

It is a coarse critic, though:
- Its items are short and generic ("trees", "plants").
- Severity is 2 or 3 for 98 % of items.
- It misses gross errors. On one campus spot the render stands on grass where the photo shows a four-lane road,
  and the model wrote about the trees' branches.

A first prompt that gave an example sentence and a list of objects was copied into its answers: the example
appeared in 90 of 120 answers. The prompt now has neither, and `parse_critique` drops items copied from the
prompt (none in the 120 new answers). Claude was not tried: no `anthropic_api_key` is set. Example spots with
their critiques are in each run's `critique/`.

## Street objects

`objects` compares the photos' evidence with what `scenery.json` places:

- lamps
- signs (a post and its plates count as one)
- benches, bins, bike racks, hydrants, post boxes and billboards, by their mesh

Two kinds of evidence:

- **Mapillary map features** (token; `--evidence mapillary`), from the tiles. A feature is placed by Mapillary from
  many photos. Signs seen from the front and the back are merged within 1.5 m.
- **Poles in panoramas**: Panoramax's (no key; `--evidence panoramax`) or Mapillary's (`--evidence
  mapillary_panos`, camera height 2.2 m). The Cityscapes model labels each panorama, and
  every pole whose foot is seen on the ground gets a direction and a distance (camera height 2.1 m over the angle
  of the foot below the horizon). It counts when two or more panoramas put it within 2.5 m. It is a lamp when it
  is taller than 5 m or leaves the image at the top, a sign when a sign touches it, else a pole.

Objects are matched one-to-one within 6 m (lamps), 5 m (signs) or 4 m (furniture). From the matches come the
proposed corrections:

- **move**: matched more than 1.5 m apart, the evidence seen on two dates or more;
- **add**: evidence with no scenery object of its class within twice the match radius, seen on two dates or more
  (lamps, benches, bins, bike racks, hydrants, post boxes);
- **remove**: a scenery object with no evidence of its class within 10 m, although 20 or more photos on 3 or more
  days were taken within 20 m of it.

Classes whose positions come from an official register are never corrected: a city's lighting register
(`real/municipal.json`, Eindhoven) and the Dutch NDW sign register.

`--apply` writes the corrections into `scenery.json`; the old file stays as `scenery.before_photos.json`. It applies
`--actions add,remove` by default; `move` must be asked for. Added objects copy the mesh, turn and height above
ground of the nearest object of their class. With `carla` installed, none is put on a driving lane. To have
`mapbuild` apply the saved evidence after every scenery build, set `map.scenery.photo_corrections:
[mapillary]`. It is off by default.

**Validated against Eindhoven's lighting register** (`--validate lamp`). The register (2,311 lamps in the box) is
spoiled the way guessed or OSM positions are: each lamp shifted, 30 % left out, 30 % made-up lamps added. The
corrections are then made from Mapillary's lamps and the result is compared with the register:

| Spoiled by | Lamps within 4 m of a register lamp | Moves that came closer | Removals that hit a made-up lamp | Adds at a register lamp |
|---|---|---|---|---|
| up to 3 m, 30 % / 30 % | 1,610 -> 1,544 | 84 of 404 | 117 of 218 | 129 of 643 |
| up to 6 m, 30 % / 30 % | 1,110 -> 1,156 | 158 of 369 | 117 of 218 | 127 of 643 |
| up to 10 m, 50 % / 50 % | 493 -> 658 | 94 of 240 | 195 of 287 | 204 of 751 |
| up to 16 m, 60 % / 80 % (a guess) | 306 -> 527 | 50 of 185 | 300 of 398 | 270 of 815 |

Mapillary's lamps lie a median 2.6 m from the register's. Moving an object that is already within a few metres
makes it worse. Removals are right two times in three, and right three times in four where the map's lamps are
guesses. Only a third of the adds land on a register lamp. Some of the others are real lamps the city does not
own (station, campus, facades), but most are not. Stricter rules (moves only beyond 4.5 m, evidence seen 180+
days apart, adds only 3 match radii from any lamp) did not change the picture.

So the correction pass stays off by default, with moves off even when it is on. It helps where the map's own
positions are guesses, as in Chernihiv: 723 lamps placed every 32 m along the kerbs, of which only 63 match one of
Mapillary's 562. There it would add 92 lamps and remove 154. On maps with registers it should not be used for
lamps or signs.

## Results

### Views

Results from 2026-11-16, made on lin4080 with `pairs` giving Eindhoven's real-vs-real scale. All figures are
medians over the spots:

- Map score: median spot score × 100, leaving out the spots whose render stands in or against a building
  (counted in "in a wall": the photo's position is off by a few metres).
- Index: the realism index of the spot score (0 = a random real place, 1 = the same street).

| Map | CARLA, renders | Views (sources) | In a wall | Map score | Index | Coarse IoU | Boundary F | Skyline (°) | DINO global | DINO patch |
|---|---|---|---|---|---|---|---|---|---|---|
| `eindhoven_centre` | 0.9.16, lin4080 (renders of 2026-11-15, re-scored) | 350 (Panoramax 196, Commons 90, KartaView 64) | 23 | 36.2 | 0.27 | 0.420 | 0.333 | 4.0 | 0.124 | 0.316 |
| `eindhoven_centre`, Mapillary views | 0.9.16, lin4080 | 250 (Mapillary: 154 photos, 96 panoramas) | 20 | 33.7 | 0.11 | 0.419 | 0.290 | 4.2 | 0.090 | 0.290 |
| EhvCentre twin (`eindhoven_twin`) | 1.0, win5090 package, `CoupledReal` (renders of 2026-11-16, re-scored) | the same 350 as the first row | 11 | 38.2 | 0.37 | 0.435 | 0.334 | 3.8 | 0.182 | 0.336 |
| TU/e campus, south part (`eindhoven_centre --box`) | 0.9.16, lin4080 | 250 (Mapillary 221, Panoramax 23, KartaView 6) | 0 | 32.4 | 0.10 | 0.366 | 0.300 | 2.7 | 0.124 | 0.302 |
| the same, open sources only (first run) | 0.9.16, lin4080 | 34 (Panoramax 28, KartaView 6) | 0 | 32.6 | 0.11 | 0.331 | 0.317 | 4.6 | 0.162 | 0.318 |
| TUeCampus twin | 1.0 | not rendered: needs a win5090 GPU window (lin5080's GPU is the crowd workers') | | | | | | | | |
| `chernihiv` | 0.9.16, lin4080 | 17 (Commons only: Mapillary withholds Ukraine's images) | 0 | 24.4 | -0.32 | 0.282 | 0.148 | 8.0 | 0.017 | 0.251 |

**Layout.** In the two Eindhoven maps, where things are (coarse IoU 0.42-0.44, index 0.44-0.51) and the skyline
(index 0.9-1.0, as good as a second photo) are halfway or better between a random place and the same street.

**Edges and look.** Edges line up less well (index 0.26-0.27). The look is the largest gap. DINOv2's image
similarity between render and photo (0.12-0.18) is lower than between two photos of *different* places (0.38),
so the renders read as "not a real street" before anything else.

**Twin and campus.** The twin beats the 0.9.16 map on every measure except colour.

The campus sample is small. Its photos are 74 % vegetation against 50 % in the renders, and the renders have
twice the road.

**Mapillary views.** On the same 0.9.16 map they score lower than the open sources' views (33.7 against 36.2).
Its photos come from many people and cameras (dashcams behind windscreens, phones, 2015-2026), and 2.5 % of each
view is parked cars against 0.2 % in the renders. Their headings are better than Panoramax's: the alignment search
moves them a median 9°, against 24° for the campus panoramas.

On the campus, 250 views (221 from Mapillary) confirm the first small run: map score 32.4 against 32.6. They
also give the main differences:

- missing trees, named 249 times;
- trees or greenery where the photo has none, 215 times: the campus trees stand in the wrong places;
- road too wide, 112 times.

A spot can name a difference more than once (on the left and in the middle), so these are counts of mentions,
not of spots.

**Chernihiv.** The figure rests on 17 Commons photos of landmarks taken from squares, which score lowest
everywhere (Commons spot score 0.25 in Eindhoven too). It is a weak sample. Mapillary has 11,993 photos and 4,868
panoramas there, but in 2026 it serves no image file for any of them: it withholds Ukraine's imagery. Better
Chernihiv figures need another source.

**By source** (Eindhoven centre, 0.9.16):

| Source | Views | Spot score |
|---|---|---|
| Panoramax | 196 | 0.39 |
| KartaView | 64 | 0.38 |
| Commons | 90 | 0.26 |

**Most frequent differences** (mentions over all spots; a spot can name one on the left and in the middle):

| Difference | `eindhoven_centre` 0.9.16 | EhvCentre twin | Campus (34) | Chernihiv (17) |
|---|---|---|---|---|
| missing trees | 221 | 307 | 52 | 9 |
| road too wide | 166 | 188 | 24 | 12 |
| missing building | 156 | 171 | | 20 |
| a building where the photo has none | 155 | 121 | 5 | |
| trees or greenery where the photo has none | 133 | 65 | 8 | 13 |
| pavement missing or too narrow / more pavement than the photo | 88 / | 70 / 85 | | 2 / |
| skyline too low / too high | 61 / 59 | 79 / | 11 / 4 | 3 / 4 |

**Read with care.** "Road too wide" is partly the model. On the renders it labels CARLA's flat grass and paving
tiles as road: against CARLA's own labels of the same renders it reaches a coarse IoU of only 0.64 (0.9.16), 0.49
(twin) and 0.47 (campus). The trees are real: street trees are smaller and sparser than in the photos (vegetation
17-20 % of the view against 22 %), and on the campus it is 50 % against 74 %. "Missing building" and "a building
where the photo has none" come in equal numbers, which is what 2-5 m photo position errors look like next to
narrow streets.

### Vision-model critique (optional)

`realism_check.py critique --out <run>` shows a vision-language model each spot's photo and its aligned render. The
model lists what a person would notice as JSON: category (materials, objects, buildings, greenery, wear, lighting,
sky, layout, other), what, where in the image, and severity 1-3. Per run, the differences are grouped into themes
(a category and a word several differences share, for example *materials: brick*) and ranked by the summed
severity of the spots naming them: "what makes it look fake". It writes:

- `critique/<id>.json`: one file per spot, with the model's raw answer.
- `critique_summary.json`: the ranked themes.
- `summary.json`'s `critique`: the top themes, next to the scores.

It is off by default: only this command runs it. Two backends:

- **Claude** (`--backend claude`, or `auto` when the key is set): it needs `anthropic_api_key` in the project's
  `secret` file, or `$COUPLED_CARLA_ANTHROPIC_API_KEY`. The tool never uses an ambient `ANTHROPIC_API_KEY`. Model
  `claude-opus-5-5` at effort `medium`, with the JSON schema enforced and server-side fallback on refusals. Without
  the key the command is skipped with a note.
- **A local open model** (`--backend local`, or `auto` without a key): Qwen2.5-VL-7B-Instruct (Apache 2.0, 16.6 GB
  download), loaded in 4 bits with bitsandbytes so it needs about 6 GB of GPU memory. Run it under
  `~/cc-carla.lock` on lin4080, so no CARLA server shares the GPU.

`--max-spots` (default 40) spreads the critiqued spots from the worst score to the best. The spot images are
real photos, so only the open sources' photos go to the model; Google Street View is never used (its terms
forbid it).

**First results with the local model** (2026-11-16, Qwen2.5-VL-7B in 4 bits on lin4080, 30 spots per run spread
over the scores, about 9 s per spot). The top themes per run, by summed severity:

| Run | 1 | 2 | 3 | 4 | 5 |
|---|---|---|---|---|---|
| `eindhoven_centre` 0.9.16 | trees (22 spots) | ground smoother and more uniform (12) | plants (13) | flat lighting, no shadows (12) | sky a solid colour, no clouds (13) |
| EhvCentre twin | trees missing (29) | ground surface missing or smoother (17) | ground smoother, more uniform (16) | no clouds (14) | even, less dynamic lighting (13) |
| Campus, Mapillary views | trees, "no leaves" (24) | grass uniform and bright green (23) | asphalt road surface (15) | road (11) | trees' leaves (13) |
| `eindhoven_centre`, Mapillary views | trees (23) | sky a solid colour (14) | brick texture (10) | ground smoother (9) | ground uniform (9) |

The model agrees with the layout scores (trees first everywhere). It adds what the layout cannot see: ground
surfaces too smooth and uniform (no bricks, joints or wear), a cloudless solid-colour sky, flat light without
shadows, and dirt and wear missing.

It is a coarse critic, though:
- Its items are short and generic ("trees", "plants").
- Severity is 2 or 3 for 98 % of items.
- It misses gross errors. On one campus spot the render stands on grass where the photo shows a four-lane road,
  and the model wrote about the trees' branches.

A first prompt that gave an example sentence and a list of objects was copied into its answers: the example
appeared in 90 of 120 answers. The prompt now has neither, and `parse_critique` drops items copied from the
prompt (none in the 120 new answers). Claude was not tried: no `anthropic_api_key` is set. Example spots with
their critiques are in each run's `critique/`.

## Street objects

From the Mapillary map features. "Photographed" counts the scenery objects with a Mapillary photo within 20 m.

| Map | Class | Mapillary | Scenery (photographed) | Matched | Median offset | Would add | Would remove |
|---|---|---|---|---|---|---|---|
| `eindhoven_centre` | lamp | 3,720 | 2,311 (1,931) | 1,220 | 2.6 m | protected | protected |
| | sign | 5,993 | 30 (30) | 27 | 1.2 m | protected | protected |
| | bin | 1,017 | 378 (287) | 84 | 1.9 m | 168 | 43 |
| | bench | 358 | 225 (172) | 45 | 1.9 m | 30 | 26 |
| EhvCentre twin | lamp | 3,744 | 2,135 (1,807) | 1,114 | 2.5 m | protected | protected |
| | sign | 6,032 | 1,203 (1,053) | 831 | 2.0 m | protected | protected |
| | bin | 1,027 | 364 (275) | 80 | 1.9 m | 170 | 40 |
| `chernihiv` | lamp | 562 | 723 (495) | 63 | 4.0 m | 92 | 154 |
| | sign | 865 | 4 (3) | 3 | 3.6 m | | |
| | bench | 150 | 111 (17) | 4 | 2.7 m | 27 | 0 |

**Signs on 0.9.16.** Eindhoven's 0.9.16 map places 30 signs where the NDW register has 1,314 sign posts in the
box. 0.9.16 has meshes for only a few sign kinds; the twin on CARLA 1.0 places 1,203. Mapillary finds a sign
within 4 m of 76 % of the photographed NDW posts.

**Chernihiv's lamps** are placed every 32 m along the kerbs, because OSM maps few lamps there. Only 63 of them
match a Mapillary lamp, which is the case the correction pass is for.

**Poles in panoramas as evidence.** Both sources tested against Eindhoven's lamp and NDW sign registers:

| Panoramas | Searched | Poles seen in 2+ panoramas | Within 4 m of a register lamp or sign post | Photographed register objects found |
|---|---|---|---|---|
| Panoramax (2024, backpack pole) | 408 | 124 (15 lamps, 41 signs, 68 poles) | 51 % (lamps 73 %) | 15 % |
| Mapillary (2026 and older, mostly car roofs) | 800 | 424 (95 lamps, 96 signs, 233 poles) | 39 % (lamps 43 %) | 27 % |

Mapillary's panoramas find more but place them worse: camera heights differ from rig to rig, and some
headings are off. Neither is good enough to correct with. A correction pass on the spoiled register made almost
no changes with either, and the changes it made were mostly wrong (Mapillary panoramas: 12-19 adds, 1-3 at a
register lamp).

Earlier findings (Panoramax only): 408 Eindhoven panoramas gave 1,006 pole sightings and 124 poles seen twice or more
(15 lamps, 41 signs, 68 other poles). The lamps lie a median 2.1 m from the register's, and 73 % are within 4 m.
But they find only 4 % of the photographed register lamps, because the detector needs the pole's foot on the
ground, unhidden. That is too few to correct anything yet. The detector would need the pole's top (lamp heads),
more panoramas (all 846 rather than one per 6 m) and pairs of panoramas to triangulate.
