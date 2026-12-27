# Who the pedestrians are

How the mix of appearances and outfits of a place's walkers is made, its limits, and the walkers held back or imported. An overview is in the [README](../README.md#who-the-pedestrians-are).

- [How the mix is made and sampled](#how-the-mix-is-made-and-sampled)
- [Varied outfits, and what a trial realised](#varied-outfits-and-what-a-trial-realised)
- [Target mix per place, and its limits](#target-mix-per-place-and-its-limits)
- [Gaps in CARLA's walkers, held walkers and imported walkers](#gaps-in-carlas-walkers-held-walkers-and-imported-walkers)

## How the mix is made and sampled

**How the mix is made** (data and sources: `coupledcarla/data/walker_demographics.yaml`).

1. *The place.* The nearest place in the file whose radius holds the map's centre; else the map's country
   (`crowdpeds.locate`: the experiment's `city.country`, CROWD's localities, OSM Nominatim) from the file's
   `countries`, else its region (UN M49 sub-regions, grouped coarsely). A CARLA town or a place with no known country
   gets the world mix (`generic`). Maps of any place built with the map maker get their place or country this way,
   so they need no setup.
2. *Residents.* Official counts of the residents by nationality (Tokyo), country of origin (CBS for Eindhoven and
   Amsterdam), country of birth (INE for Salamanca), nationality (Zurich), background country (Statistics Finland for
   Helsinki), or race and Hispanic origin (US Census ACS for Manhattan). Each count becomes appearance groups through
   the origin's own mix: a Chinese national counts as `east_asian`, a US resident as the US mix (ACS), a Surinamese
   resident of Amsterdam as Suriname's mix (census 2012: Hindustani, Maroon, Creole, Javanese, mixed), Japan's or
   Switzerland's nationals as a mostly single-group mix with a small allowance for naturalised and mixed citizens.
3. *Visitors.* The share of people on the street who are foreign visitors:
   `v = present / (population + present) x hotspot_factor` (at most 0.6), with `present` = foreign visitor nights
   per year / 365 from the tourism statistics (TMG and JNTO for Tokyo, CBS hotel guests for Amsterdam and
   Noord-Brabant, NYC Tourism + Conventions). `hotspot_factor` (a judgment, per place) says how much denser visitors
   are where the twin is (Shibuya crossing 6, Dam square 5, Eindhoven centre 3) than city-wide. The visitors' mix
   comes from their countries of residence, each turned into groups as above. Domestic visitors count as residents.
4. *The street mix* is `(1 - v) x residents + v x visitors`.

**Sampling.** `coupledcarla/data/walker_looks.csv` tags every walker blueprint of CARLA 0.9.16 (49) and 1.0 (37)
with a broad appearance group, the groups it can also pass for, a coarse perceived skin tone (1-5), age group,
gender presentation and clothing, by eye from CARLA's own catalogue stills (`Docs/img/catalogue/pedestrians` in
the CARLA repo): appearance only, nothing else is inferred. The server's library decides which version's tags
apply (the two versions number the same people differently); a walker the file does not know counts as
`mixed_unclear`. Each walking unit (a single walker, or a living-city group) is a resident or a visitor (with the
visitor share), its leader's group is drawn from that component's mix, and each member shares the leader's group
(`family_same_group`, 0.9) or draws again from the same component: families stay together, a tourist group is a
tourist group. Within a group, women and men get equal halves; walkers that only *also* pass for a group stand in
for it at `also_weight` (0.25) of a tagged one, or alone when no walker is tagged with it. A child is a child walker
of the family's group; when the catalogue has none, the member walks as an adult of that group. A wheelchair user is
a walker of its group that can use one, else it walks. A police walker is rare (weight 0.1).

```yaml
traffic:
  walkers:
    looks:
      enabled: true          # false: every walker blueprint equally likely (as before 2026-11-28)
      place: auto            # or a place key (tokyo_shibuya, eindhoven, ...), an ISO3 code, generic, uniform
      mix: null              # or your own {group: share}, e.g. {east_asian: 0.8, white: 0.2}
      family_same_group: 0.9
      also_weight: 0.25
      outfit_share_max: 0.12 # an adult outfit's largest share of the crowd (null: no cap); see "Varied outfits"
      colour_share_max: 0.2  # a striking colour's (red with maroon, orange, yellow); null: no cap
```

## Varied outfits, and what a trial realised

**No crowd in one colour, no logo jacket** (2026-12-23). In the TU/e and Delft clips nearly every cyclist and two in five
walkers wore red. Three causes, all fixed in the data or the draw: a CARLA bicycle brings its rider in its own mesh, and
4 of 6 bikes were the omafiets, whose rider wears walker `0048`'s red jacket with a letter C logo; of the 10 outfits of the
Netherlands' largest group four are red or maroon; and only the still views, not the crowd, followed the season (a red
puffer jacket in June). Now the letter is off the jacket and there are many riders (**Many cyclists** under [Traffic](traffic.md)), on a package
from before `0048` is held (`data/walker_holds.json`),
a striking colour takes at most `colour_share_max` (20 %) of the crowd, and the crowd's outfits follow the season of
`simulation.time`.

**Varied outfits** (2026-12-13). CARLA 1.0 numbers near-copies as separate walkers: `0036`, `0037` and `0038` are
one man in one checked shirt with braces (only the trousers' tint differs), `0026`/`0034` wear the same yellow puffer,
`0025`/`0046` the same blue shirt and patched chinos, `0039`/`0040` one knitted dress, `0021`/`0045` one maroon bomber.
`walker_looks.csv`'s `outfit` column groups them, and the sampler counts outfits, not blueprints: within a group and
presentation every outfit weighs the same, a group's members and neighbours at a corner share an outfit only when their presentation has no other, a view
of still people shows each outfit once while it has another, and no adult outfit takes more than `outfit_share_max`
(12 %, about three times the fair share of 1.0's 25 adult outfits) of a trial's crowd. Where the place's mix needs more
of a group than its outfits give at 12 %, an outfit may take its even share of that group (at most 25 %): an outfit
that is full gives way to another of the same group and presentation, or one that also passes for the group, then
to another group's walker of the same presentation by the place's mix. Neighbour avoidance keeps each presentation's
share: with all of a presentation's outfits on the neighbours it repeats an outfit rather than drawing the other sex.
Twin Shibuya's crowd had been about half that one man in braces (Tokyo's 94 % East Asian on two women's outfits and
the men's side all `AsiaM02`). Measured with `python tools/outfit_share.py <trial> --start S --duration 25` (the share
of the most common outfit among the walkers within 60 m in the clip camera's view, each second, mean and maximum over
the clip), on no-render trials of the clips (CARLA 1.0, lin5080 `-nullrhi`, 2026-12-13) and offline with
`--place <place>` (25 random views of 25 walkers of a 400-walker crowd):

| Crowd | most common outfit in view, before | after | East Asian looking | women |
|---|---|---|---|---|
| twin_shibuya clip (trial) | 50 % mean, 54 % max (braces) | 25 %, 33 % (the two women's outfits at 22-24 % each) | 94 % -> 85 % | 44 % -> 52 % |
| eindhoven_rush_hour clip (trial, ~7-15 walkers in view) | 22 %, 33 % | 17 %, 33 % (pooled 23 % -> 15 %) | | 60 % -> 44 % |
| Shibuya, offline, stock walkers | 46 % (crowd: 46 %) | 28 % (crowd: 23 %) | 93 % -> 86 % | 50 % -> 47 % |
| Shibuya, offline, imported walkers not held | 27 % (crowd: 23 %) | 23 % (crowd: 15 %) | 93 % -> 93 % | 49 % -> 48 % |
| Eindhoven, offline | 18 % (crowd: 12 %) | 18 % (crowd: 11 %) | | 46 % -> 46 % |

With so few walkers in view, a 10 % outfit still tops a view of 25 at ~18 % by chance, and one of 7 at 14 %. East
Asian looking counts the walkers that pass for East Asian too: on stock CARLA 1.0 the men's side has one outfit of its
own, so `0034`/`0035` (CARLA's `AsiaM01` body, tagged `south_asian`, also passing for `east_asian`) take part of it.
The imported East Asian walkers `0100`-`0104` (held for now, below) would give Tokyo 9 East Asian outfits.

The trial log says which place and mix it used and the realised mix of the spawned crowd ("walker looks: ...").
`python tools/walker_looks_check.py logs/<experiment>/<stamp>_trial0` counts every walker of a trial by group
against the target; `--place tokyo_shibuya --carla 1.0` samples offline; `--table` prints the table below.
Measured on CARLA 1.0 (lin5080, `-nullrhi`, 150 s drives, 2026-11-28): the Shibuya twin's trial spawned 34
walkers, 91 % East Asian against a 94 % target (2 stood in by a walker that also passes for the group, 1
white); the Eindhoven twin's 50 walkers were 76 % white (target 70 %), 6 % East Asian (5 %), with its 10 %
Middle Eastern / North African share stood in by Latin American and mixed walkers (12 % and 6 %). Offline, 5,000
walkers on 1.0's catalogue meet every place's target within 1 percentage point by the group they were drawn
for (`tests/test_walkerlooks.py` requires 2 points).

## Target mix per place, and its limits

**Target mix per place** (share of the people on the street, %; v = visitors):

| Place | v | east_asian | south_asian | black | white | mena | latin_american | mixed_unclear | Residents (year) | Visitors (year) |
|---|---|---|---|---|---|---|---|---|---|---|
| Tokyo, Shibuya | 11 | 94 | <1 | <1 | 3 | <1 | <1 | 2 | TMG foreign residents by municipality and nationality; Shibuya resident register (2025) | TMG tourism survey, 24.79 M foreign visitors; JNTO arrivals by country (2024) |
| Eindhoven | 2 | 5 | 5 | 6 | 70 | 10 | 2 | 3 | CBS 85458NED, origin (2025) | CBS 82061NED hotel guests, Noord-Brabant (2024) |
| Amsterdam (Dam) | 25 | 6 | 4 | 9 | 62 | 12 | 4 | 3 | CBS 85458NED (2025) | CBS 82061NED, Amsterdam: 17.7 M foreign hotel nights (2024) |
| Salamanca | 7 | 2 | <1 | 2 | 82 | 2 | 10 | 1 | INE 68547, country of birth (2026) | INE hotel occupancy survey (2024, approx.) |
| Zurich | 5 | 3 | 3 | 3 | 85 | 4 | 2 | 1 | Statistik Stadt Zürich BEV336OD3361, nationality (2025) | Stadt Zürich hotel nights (2023, approx.) |
| Helsinki | 3 | 3 | 3 | 4 | 86 | 3 | 1 | 1 | Statistics Finland 11rv, background country (2024) | Statistics Finland accommodation (2024, approx.) |
| New York, Manhattan | 30 | 10 | 2 | 12 | 50 | <1 | 23 | 3 | US Census QuickFacts, ACS 2019-2023 | NYC Tourism + Conventions (2024) |
| Lyon | 2 | 2 | 1 | 6 | 78 | 10 | 1 | 2 | INSEE census, immigrants 14.4 % (2022) with France's origins (2021) | INSEE hotel nights (approx.) |
| Kigali | 4 | 1 | 1 | 98 | 1 | <1 | <1 | <1 | NISR census (2022, approx.) | RDB (approx.) |
| Chernihiv | 0.5 | <1 | <1 | <1 | 99 | <1 | 0 | 1 | Ukrainian census (2001) | judgment (wartime) |
| Generic (world) | 0 | 30 | 25 | 15 | 14 | 7 | 8 | 1 | modelled from UN WPP 2024 regional populations | |

Every other place uses its country's mix (US, Canada, UK, Australia, Brazil, South Africa, Singapore and others from
their census, many European countries modelled from their migration statistics) or its region's (modelled).

**Limits.** The groups are a simplification; real people do not sort into seven boxes, and appearance and
nationality differ (a Dutch citizen of Moroccan origin, a Japanese citizen of mixed parentage). Registries count
residents, not who is on a given street at a given hour: commuters, students and visitors who stay with friends are
missing, and the hotspot factors are judgments. Turning a nationality or origin into appearance needs an assumed mix
per origin: where a country publishes race or ethnicity (US, UK, Canada, South Africa, Brazil, Singapore) that is
used; elsewhere (France, Germany, the Netherlands' and Switzerland's own nationals, regions) the mix is a judgment,
marked `checked: false` in the YAML with its source. Numbers marked `checked: true` were read from the cited
table on 2026-11-28; the others are rounded and should be checked before being quoted. The tags in
`walker_looks.csv` are one person's reading of CARLA's renders.

## Gaps in CARLA's walkers, held walkers and imported walkers

**Coverage gaps in CARLA's stock walkers.** CARLA 1.0 has 33 adults (13 tagged `black`, 9 `white`, 5 `east_asian`,
4 `latin_american`, 2 `south_asian`; on 13 distinct bodies), 4 children (white, mixed, 2 black), and only black and
Latin American walkers can use a wheelchair. 0.9.16 adds 14 first-generation white walkers (8 children) and has no
wheelchair attribute values in the docs. So:

- Tokyo's 94 % `east_asian` are 5 blueprints, two faces, 3 outfits (a woman in 2, a man in one checked shirt with
  braces whose 3 blueprints differ only in the trousers' tint): without the outfit cap that man was ~45 % of the crowd. There is no East Asian child (children of Tokyo families walk as adults) and no East Asian wheelchair
  user.
- No walker reads clearly as Middle Eastern / North African: Eindhoven's, Amsterdam's and Lyon's 10-12 % `mena`
  are stood in for by walkers that also pass for it (the South Asian, Latin American and two light-skinned
  walkers). No South Asian woman, no East Asian or South Asian child.

**Held walkers.** `coupledcarla/data/walker_holds.json` lists walkers no trial spawns for now, with or without
looks (`traffic.walkers.hold: auto`, the default); `traffic.walkers.hold: none` spawns them anyway, a list holds those
ids instead. Since 2026-12-23 it holds four of CARLA's own for the emblems on their clothes, unless the server's content
has them clean (a marker prop, `clean_in` in `data/vehicle_liveries.json`), with their CARLA 0.9 numbers under
`held_0.9`. The twelve imported walkers below, whose first render on the pkg45 content
(2026-11-28) showed dark fuzzy blobs above every head, look right close up on win5090's editor content and on the
pkg49 package (`tools/walker_lineup.py`, step 6 below; contact sheets in the pilot's round-77 lineup77 report).
List a walker there again when its content is wrong on a server in use.
A participant's walker that the server lacks (0.9.16's `walker.pedestrian.0001` on CARLA 1.0) gets a stand-in that is
never a held one either (the TU/e eHMI clip's pedestrian had become 0110, whose dark hair cards swept across its own
eye camera when it started walking; 2026-12-12); a walker named in the experiment is kept. The blobs were the donor blueprint's own groom (`BP_AfroG01_A_G3`'s
afro puffs, kept by the duplicate in every `BP_CC_*`) plus opaque Rocketbox hair cards: `tools/ue_walker_hair.py`
(an Unreal commandlet) removes such donor components and gives the cards a masked, two-sided material; the import
(`ue_walker_export.py` register) now drops donor components itself.
The Rocketbox meshes were also imported without a physics asset, and CARLA's tagger labels a skeletal mesh by the
folder of its physics asset, so 0100 and 0102-0111 were tag 0 (unlabelled) in every semantic and instance camera
instead of 12 (pedestrian). `tools/ue_walker_hair.py` now gives such a mesh the donor walker's physics asset (same
`Skel_Pedestrian_G3` bones; register does it for new imports): win5090's editor content since 2026-12-12 (all twelve
tag 12). The pkg49 package, built before, still labels those eleven 0 until the next package build; the realism score
is not affected (it labels both images with its own segmenter), semantic ground truth from pkg49 is.
Crowds also avoid putting the same blueprint (or the same face) side by side: a group's members and the last three
walkers given at a crossing corner differ when the place's group has another walker (`Looks.choose(avoid=...)`).

**Imported walkers (CARLA 1.0, 2026-11-28).** Twelve walkers fill the largest gaps, `walker.pedestrian.0100`-`0111`
on a server whose content has them (win5090's editor content and its Shipping package since pkg46; the sampler uses
them wherever the blueprint library has them and does without elsewhere; a participant's missing walker still gets a
stock stand-in, so clips keep their look):

| Id | Source | Group (tag) | Presentation, clothing |
|---|---|---|---|
| 0100 | Rocketbox Female_Adult_03 | east_asian | woman, casual |
| 0101 | CARLA's unused `SK_AsiaM03_G3` | south_asian (also MENA, Latin American; bald, medium-brown skin in its first render, 2026-11-29) | man, hi-vis vest (weight 0.3) |
| 0102 | Rocketbox Male_Adult_09 | east_asian | man, casual |
| 0103 | Rocketbox Male_Adult_10 | east_asian | man, track jacket |
| 0104 | Rocketbox Business_Male_02 | east_asian | man, suit |
| 0105 | Rocketbox Female_Adult_06 | mena | woman, headscarf |
| 0106 | Rocketbox Female_Adult_10 | mena | woman, abaya |
| 0107 | Rocketbox Female_Child_02 | mena | girl, headscarf (age Child) |
| 0108 | Rocketbox Male_Adult_15 | mena | man, thobe and cap |
| 0109 | Rocketbox Male_Adult_19 | mena | man, thobe and keffiyeh (weight 0.5) |
| 0110 | Rocketbox Male_Adult_17 | south_asian | man, hoodie |
| 0111 | Rocketbox Business_Female_01 | south_asian | woman, suit |

With them Tokyo's crowd has 9 East Asian blueprints on 7 faces (the most used walker is in 17 % of the crowd instead
of 24 %), and Eindhoven's, Amsterdam's and Lyon's Middle Eastern / North African share is mostly drawn from walkers
tagged with it (offline: `python tools/walker_looks_check.py --place amsterdam --imported`). Still missing: an East
Asian child, a South Asian child, and wheelchair users outside the black and Latin American walkers.

How they were made (all scripts in `tools/`, rerunnable; assets never in git):

1. `fetch_walker_assets.py <dir>` fetches the 11 [Microsoft Rocketbox](https://github.com/microsoft/Microsoft-Rocketbox)
   avatars (MIT; pinned commit, 942 MB, with `LICENSE.md` and `ATTRIBUTION.md`); attribution: [ATTRIBUTION.md](../ATTRIBUTION.md).
2. The reference is CARLA's GEN3 skeleton (`Skel_Pedestrian_G3`: 26 bones, no fingers or face; the animation blueprint
   `ABP_GEN3`), taken from a GEN3 walk animation exported to FBX by `ue_walker_export.py` in an Unreal commandlet
   (`-nullrhi`; a skeletal mesh export asserts there, an animation does not).
3. `blender_reskin_walker.py` (Blender 4.5 LTS, background) re-poses each avatar's 3ds Max Biped rig to CARLA's T pose
   segment by segment, renames and merges its skin weights onto CARLA's bones, and, because GEN3 takes every bone's
   translation from the animation (`Animation` retargeting on all 26 bones), bakes CARLA's exact joint positions into
   the mesh after the least-squares uniform scale that brings the avatar's joints closest to CARLA's (`--conform`);
   the walker blueprint scales the mesh back to the avatar's height (`bp_scale`, 0.96-0.99 for adults, 0.79 for the
   girl). `blender_walker_preview.py` renders each one in its rest pose and driven by CARLA's walk (Cycles on the CPU).
4. `import_walkers.py <spec.json>` imports them in one Unreal commandlet (`-nullrhi`), bound to the shared GEN3
   skeleton (the skill refuses a private one: it would not animate), duplicates the GEN3 blueprint `BP_AfroG01_A_G3`
   (a child blueprint: the mesh component's scale 0.65 is replaced by the walker's own, with a capsule as tall as the
   mesh), and registers the ids in `WalkerParameters.json` (backed up first).
5. `walker_spawn_check.py --port P <ids>` on a `-nullrhi` server: every new walker is in the blueprint library, spawns
   at its height (adults 1.79-1.88 m, the girl 1.46 m), walks at the commanded 1.4 m/s under `WalkerControl`, and a
   `controller.ai.walker` takes it 12.6 m across Town10 (stock walkers: 11.2-12.6 m). Bone animation cannot be read
   on a `-nullrhi` server (stock walkers read 0 too); it rests on the shared-skeleton binding and the Blender renders
   with CARLA's walk.
6. `walker_lineup.py --port P --out DIR <ids> [--map Town10HD_Opt] [--ref 0015,0030,0048] [--profile Dashcam]` on a
   rendering server: a close-up of each walker standing 3.5 m in front of a camera at eye height in daylight, front
   and three-quarter back (hair cards and grooms show best from behind), on a walkable spot of the loaded level that
   `cast_ray` finds clear (nothing between camera and walker, nothing overhead). `DIR/lineup_sheet.jpg` has one row per
   walker (front, back, both heads enlarged); `DIR/lineup.json` the head test per view from the walker's own pixels
   (a semantic camera beside each one; the change against the empty spot when they are untagged): head width over
   the walker's height, height over its box, dark pixels round the head that are not tagged pedestrian, and the
   semantic tag itself. Calibrated on the pkg45 package (all twelve imported walkers with the donor's afro puffs:
   head width 0.173-0.189 of the height) against the fixed content (at most 0.142): flagged above 0.155. A flag
   means: look at the sheet. `--rescore` repeats the test on a run's saved frames. Exit 3 when a view is flagged, 2
   when a walker did not spawn.

[MakeHuman](http://www.makehumancommunity.org) / MPFB 2 for Blender (CC0 models) could add East and South Asian
children the same way; not done yet.
