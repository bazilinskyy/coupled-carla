<h1 align="center"><img src="docs/logo.svg" width="48" alt="" align="top">&nbsp;Coupled CARLA</h1>

<p align="center">
  <b>A human-factors driving simulator for real places.</b><br>
  Type a place, get a drivable world built from open data, and put drivers, pedestrians, cyclists, AV passengers
  and drone pilots in it together, with ships sailing its rivers and ports, one of them steered from her bridge.
</p>

<p align="center">
  <a href="https://github.com/bazilinskyy/coupled-carla/actions/workflows/tests.yml"><img alt="tests" src="https://github.com/bazilinskyy/coupled-carla/actions/workflows/tests.yml/badge.svg"></a>
  <a href="LICENSE"><img alt="License: MIT" src="https://img.shields.io/badge/license-MIT-22c55e"></a>
  <img alt="Python 3.12" src="https://img.shields.io/badge/python-3.12-3776AB?logo=python&logoColor=white">
  <img alt="CARLA 0.9.16 and 1.0" src="https://img.shields.io/badge/CARLA-0.9.16%20%7C%201.0-0f172a">
  <img alt="SUMO traffic" src="https://img.shields.io/badge/traffic-SUMO-38bdf8">
  <img alt="Built from open data" src="https://img.shields.io/badge/maps-open%20data-7EBC6F?logo=openstreetmap&logoColor=white">
  <img alt="Linux and Windows" src="https://img.shields.io/badge/platform-Linux%20%7C%20Windows-94a3b8">
  <a href="https://github.com/bazilinskyy/coupled-carla/releases"><img alt="Latest release" src="https://img.shields.io/github/v/release/bazilinskyy/coupled-carla?color=64748b"></a>
  <a href="https://github.com/sponsors/bazilinskyy"><img alt="Sponsor on GitHub" src="https://img.shields.io/badge/sponsor-GitHub-ea4aaa?logo=githubsponsors&logoColor=white"></a>
  <a href="https://ko-fi.com/bazilinskyy"><img alt="Support on Ko-fi" src="https://img.shields.io/badge/support-Ko--fi-ff5e5b?logo=kofi&logoColor=white"></a>
</p>

<p align="center">
  <a href="https://bazilinskyy.github.io/coupled-carla/">Project page</a> ·
  <a href="#quick-start">Quick start</a> ·
  <a href="#make-a-map-of-any-place">Make a map</a> ·
  <a href="#scene-assistant-describe-the-experiment-in-words">Scene assistant</a> ·
  <a href="#videos">Videos</a> ·
  <a href="#how-it-works">How it works</a> ·
  <a href="#coupled-experiments-phase-2">Coupled experiments</a> ·
  <a href="#session-dashboard">Session dashboard</a> ·
  <a href="#phase-3-carla-10-and-the-eindhoven-digital-twin">Digital twin</a> ·
  <a href="#drones">Drones</a> ·
  <a href="#ships">Ships</a> ·
  <a href="docs/lab_guide.md">Lab guide</a> ·
  <a href="#support-coupled-carla">Support</a>
</p>

Coupled CARLA builds a drivable [CARLA](https://carla.org)
world for any bounding box on Earth from OpenStreetMap, fills it with traffic from [SUMO](https://eclipse.dev/sumo/)
(cars, cyclists, buses with proper car-following and lane-change models), puts a participant at the wheel
(keyboard, Logitech G25 with force feedback, or an autopilot for tests) and logs every trial at 50 Hz in the
spirit of [coupled-sim](https://github.com/bazilinskyy/coupled-sim). Eindhoven is the reference city; 18 more
cities, three per inhabited continent from megacity to small town, are ready to drive.

**Phase 1** brought one human (or autopilot) and SUMO traffic to any city. **Phase 2** adds coupled
experiments in coupled-sim's sense: 2+ humans at their own stations (driver, pedestrian, AV passenger with
eHMI controls) and n AI participants (scripted cars with coupled-sim-style triggers and eHMIs, scripted
walkers) in the same world, with visual sync, latency logging and stations on other machines (see
[Coupled experiments](#coupled-experiments-phase-2)). **Phase 3** (in progress) moves to CARLA 1.0 on Unreal
Engine 5.8 with a Dutch digital twin of Eindhoven: AHN terrain, 8 cm aerial photos and 3DBAG buildings with
real roof shapes (see [Phase 3](#phase-3-carla-10-and-the-eindhoven-digital-twin)); the code is ready for both
CARLA 0.9.16 and 1.0.

**Ships** sail in the same worlds: tankers, container ships, ferries, barges, tugs and cruise ships, each moved by a
ship-manoeuvring model (MMG, with current, wind and waves) and drawn as a mesh made from its dimensions, seen by the
people on shore. A participant can steer one from her bridge ([Steering a ship](#steering-a-ship)). Their traffic comes from real AIS records of the place (a week recorded at Hoek van Holland, and a
week along the port's fairways), and the first two tiles of a twin of the port of Rotterdam are baked: Hoek van
Holland and the Maassluis riverfront (see [Ships](#ships)).

<table>
<tr>
<td width="50%" valign="top"><a href="https://github.com/bazilinskyy/coupled-carla/releases/download/demo-videos/hoek_van_holland_station.mp4"><img src="docs/img/videos/hoek_van_holland_station.jpg" alt="Cars and cyclists at Hoek van Holland Haven with a ferry and a container feeder passing behind"></a><br><sub><b>Traffic at Hoek van Holland Haven, ships behind</b> (CARLA 1.0): cars and cyclists at the station's roundabout, a ro-pax ferry and a container feeder on the Nieuwe Waterweg. Click for the video.</sub></td>
<td width="50%" valign="top"><a href="https://github.com/bazilinskyy/coupled-carla/releases/download/demo-videos/hoek_van_holland_fleet.mp4"><img src="docs/img/videos/hoek_van_holland_fleet.jpg" alt="Five kinds of ship on the Nieuwe Waterweg seen from the air"></a><br><sub><b>Five kinds of ship pass Hoek van Holland</b> (CARLA 1.0): a ferry, a container feeder, a barge, a tug and a cruise ship, sailed by the ship model in an ebb current. Click for the video.</sub></td>
</tr>
</table>

![Eindhoven centre in the trial viewer: OSM buildings, roads, cycleways (red), the participant (red) and SUMO cars (blue)](docs/img/eindhoven_overview_127.png)

*Eindhoven city centre, replayed in the browser trial viewer (three.js) from a logged trial: 3,758 OSM buildings,
the drivable road network, cycleways in red, the participant in red and SUMO traffic in blue.*

---

## Contents
The details are folded: click a line with a triangle to open it. The longest parts are pages of their own in
[`docs/`](docs), linked from their sections.

- [Citation](#citation) · [License](#license) · [Support](#support-coupled-carla)
- [What you get](#what-you-get) · [Videos](#videos) · [Screenshots](#screenshots) · [How it works](#how-it-works)
- [Quick start](#quick-start) · [Make a map of any place](#make-a-map-of-any-place) · [Describe an experiment in words](#scene-assistant-describe-the-experiment-in-words) (for first-time users, no programming)
- [Maps](#cities): [19 cities](#cities), [real-world scenery, terrain and weather](#real-world-scenery-terrain-and-weather), [parked cars](#parked-cars), [night and rain](#night-and-rain), [scenery on CARLA 1.0](#scenery-on-carla-10-and-on-baked-levels), [public transport](#public-transport), [standard CARLA maps](#standard-carla-maps)
- [Experiments](#experiment-files): [experiment files](#experiment-files), [scene assistant](#scene-assistant-describe-the-experiment-in-words), [participants, inputs and views](#participants-inputs-and-views), [coupled experiments](#coupled-experiments-phase-2), [the Eindhoven crossing](#running-the-eindhoven-crossing), [study tools](#study-tools), [simulated humans](#simulated-humans-optional), [session dashboard](#session-dashboard), [VR stations](docs/lab_guide.md#vr-stations), [sound, in-car displays and eHMIs](#sound-in-car-displays-and-designed-ehmis), [drones](#drones), [ships](#ships)
- [CARLA 1.0 and the digital twin](#phase-3-carla-10-and-the-eindhoven-digital-twin): [running on CARLA 1.0](#running-on-carla-10), [the Eindhoven twin](#the-eindhoven-digital-twin)
- [Ships](#ships): [the ship model](#how-a-ship-moves), [steering a ship](#steering-a-ship), [a passenger on board](#a-passenger-on-board), [how ships look](#how-a-ship-looks), [real ship traffic (AIS)](#real-ship-traffic-an-ais-recording), [a twin of the port of Rotterdam](#a-twin-of-the-port-of-rotterdam) · [Drones](#drones) · [Birds](#birds)
- [Traffic](#traffic) · [Who the pedestrians are](#who-the-pedestrians-are) · [Traffic lights](#traffic-lights)
- [Data](#logging-and-data): [logging](#logging-and-data), [analysis](#analysis), [trial viewer](#trial-viewer)
- [Performance](#performance) · [coupled-sim features](#coupled-sim-features-in-coupled-carla) · [Known limits](#known-limits) · [Roadmap](#roadmap)
- [Lessons learned](#lessons-learned-gotchas) · [Project layout](#project-layout)
- [Credits, data and licences](#credits-data-and-licences)

## Citation
If you use Coupled CARLA for academic work, please cite the software (GitHub's "Cite this repository" button gives
it in APA and BibTeX, from [`CITATION.cff`](CITATION.cff)):

> Bazilinskyy, P. (2026). Coupled CARLA: a human-factors driving simulator for real places [Computer software].
> https://github.com/bazilinskyy/coupled-carla

and the coupled simulator it builds on:

> Bazilinskyy, P., Kooijman, L., Dodou, D., & De Winter, J. C. F. (2020). Coupled simulator for research on the
> interaction between pedestrians and (automated) vehicles. 19th Driving Simulation Conference (DSC). Antibes, France.

## License

The source code of Coupled CARLA is released under the [MIT License](LICENSE). Third-party code and data used by
it are not covered by this license and remain under the licenses of their developers: the SUMO bridge vendored in
`coupledcarla/bridge` (CARLA, MIT, © CVC), CARLA and Eclipse SUMO themselves (MIT, EPL-2.0), and the map and
city data (OpenStreetMap under the ODbL, so built maps are derived databases under the ODbL; the other sources
under CC0, CC BY 4.0, Licence Ouverte, ODbL or their open data terms). See
[Credits, data and licences](#credits-data-and-licences) for each.

## What you get

| | |
|---|---|
| **Any place** | `map.bbox: [south, west, north, east]` -> OSM download -> pruned road graph -> OpenDRIVE for CARLA + matching SUMO network, in seconds (2.6 s for 1.6 km of central Eindhoven, plus the download). Left- and right-hand traffic. |
| **Real-world scenery** | Every map is filled from free open data: real terrain on the roads (AHN lidar in the Netherlands, AWS Terrain Tiles elsewhere), buildings at their real footprints and heights (3DBAG, IGN BD TOPO, NYC Open Data, PLATEAU, Overture Maps), OSM street trees by species and height (sized from Meta/WRI canopy heights where OSM has none), on CARLA 1.0 the ones among its trees whose crowns hang least over the road (4.5 m free) and the paths (2.5 m), the Dutch BGT's ground surfaces and street furniture, parks, water, lamps, benches, bus shelters, bollards and road signs, and the weather and sun of a real place and time (Open-Meteo) ([Real-world scenery](#real-world-scenery-terrain-and-weather)). |
| **51 cities** | Eindhoven plus 50 cities in 48 more countries on six continents, from Tokyo and Dhaka to Luang Prabang and Apia ([Cities](#cities)). |
| **CARLA's towns** | Town01-Town07 and Town10HD (CARLA 0.9.16; the 1.0 towns are not tested yet) with every feature: SUMO traffic that runs the towns' own traffic lights, parked cars, crowds and CARLA's AI walkers, stations, eHMIs, drones, sound, night lights (`map: {carla_town: Town10HD_Opt}`; [Standard CARLA maps](#standard-carla-maps)). |
| **Traffic models** | SUMO drives everything that is not a participant: EIDM car following, the sublane lane-change model (cyclists and cars share and overtake), a Dutch-flavoured fleet with upright city bikes and buses, car demand fitted to open traffic counts where cities publish them (7 maps, SUMO's routeSampler), cyclists on the real cycle network at counted volumes. The participant's car is mirrored into SUMO, so traffic reacts to them. |
| **Real public transport** | The bus lines of OpenStreetMap run on their real streets and stop at their real stops (16 of the 19 maps have OSM bus lines); where the city publishes a GTFS timetable (10 maps) they come as often as that timetable says for the trial's hour and day; at `time: now` the real buses start where they are at that moment (GTFS-Realtime, e.g. all of the Netherlands) ([Public transport](#public-transport)). |
| **Real car fleet** | Car body types and colours from open vehicle registers (RDW for the Netherlands, NY DMV for Manhattan with its yellow cabs, Waka Kotahi for New Zealand, Senatran for Brazil), mapped onto CARLA's models; each SUMO car's colour is the CARLA car's ([Traffic](#traffic)). |
| **City-scale, real time** | SUMO simulates the whole map; only actors within 250 m of a participant exist in CARLA (level of detail), which keeps a city real time on one GPU. |
| **Participants** | Keyboard, Logitech G25 wheel with force feedback, or autopilot; driver, hood or chase view. |
| **Logging** | coupled-sim-style per-frame CSV at 50 Hz (participants always, AI actors near them), events, live JSON over UDP 40131, SUMO's trajectory output for the whole network, CARLA's recorder for replay. |
| **Trial viewer** | Browser replay of any trial in 3D with the OSM buildings, timeline, follow camera, light state and events. |
| **Experiment files** | YAML: map, server, simulation, traffic, participants, points of interest, logging, a trial sequence with per-trial overrides. |
| **Scene assistant** | Describe an experiment in your own words; a language model asks what it needs to know and builds the scene and the experiment file with you ([Scene assistant](#scene-assistant-describe-the-experiment-in-words)). |
| **Coupled experiments** | Stations for a driver, a pedestrian and an AV passenger on any machine of the LAN; scripted AI cars (routes, coupled-sim-style triggers, eHMI on the front, rear, roof, road or as "eyes") and walkers; a pedestrian crowd; SUMO traffic yields to pedestrians; eye-contact events; visual sync; round trips and frame latency logged. |
| **Two CARLA generations** | The same experiment files for CARLA 0.9.16 (UE 4.26) and CARLA 1.0 (UE 5.8): renamed blueprints are mapped to their closest stand-ins, and the scenery has a mesh catalogue per version. |
| **Study tools** | Counterbalanced trial plans per participant, an experiment validator, continuous responses (hold button, slider), take-over requests in automated driving, a session dashboard to run a whole experiment from a browser, station sound (vehicles, AVAS, spoken eHMIs), in-car displays, haptic cues and eHMIs from design files: coupled-sim's study tools on CARLA ([Study tools](#study-tools)). |
| **Eindhoven digital twin** | Central Eindhoven baked into a CARLA 1.0 level from Dutch open data (AHN terrain, 3DBAG buildings, OSM roads with lane markings, kerbs and sidewalks), driven with SUMO traffic on its own OpenDRIVE ([The Eindhoven digital twin](#the-eindhoven-digital-twin)). |
| **Ships** | AI ships on routes or replayed from real AIS tracks, seen from the shore, and a participant steering one from her bridge (keyboard, gamepad, wheel), by hand or after a take-over request, by day, at night and in fog; a passenger on board; AI ships that give way by the collision regulations' rules: an MMG manoeuvring model with current, wind and waves; eight hulls (a VLCC tanker and a product tanker, container ships large and small, a ro-pax ferry, an inland barge, a tug, a cruise ship) or any ship from its dimensions; meshes made from the hulls for CARLA 1.0; traffic from a recorded week of real AIS at Hoek van Holland ([Ships](#ships)). |

## Make a map of any place

It is easier than ever to drive through a real place in a simulator. Modelling a city's streets, buildings and
traffic by hand used to keep a team of 3D artists busy for months. Today most of it is open data that anyone may
download: OpenStreetMap's streets, lanes, signs and trees, mapped by volunteers; building footprints and heights
from national registers (3DBAG, BD TOPO, PLATEAU, NYC) and Overture Maps; terrain from lidar and global elevation
models; the weather and the sun of a real day; bus timetables; open traffic counts. Free, open simulators, CARLA
for the 3D world and SUMO for the traffic, turn it into a world you can drive. Coupled CARLA puts these together,
and the map maker reduces it to typing a place and pressing a button. It is meant for people who do not program:
researchers in psychology and human factors, designers, students, city planners.

![The map maker in the browser: Chernihiv, Ukraine, built from the page, with its square, preview and summary](docs/img/mapmaker_page.jpg)

**Set up once** (a computer with an internet connection; to drive, a Windows or Linux PC with a gaming graphics
card):

1. Download Coupled CARLA (the green Code button, Download ZIP) and unpack it.
2. Install [uv](https://docs.astral.sh/uv/getting-started/installation/), then, in the `coupled-carla` folder:
   `uv venv --python 3.12 .venv` and `uv pip install -r requirements.txt`.
3. To drive: unpack [CARLA 0.9.16](https://github.com/carla-simulator/carla/releases/tag/0.9.16) as a folder
   `CARLA_0.9.16` next to the `coupled-carla` folder.

**What you get.** Where the computer has the digital-twin toolchain and the place has an open aerial photo, the map
maker makes a **digital twin** ([below](#a-digital-twin-where-the-computer-and-the-place-allow-it)). Everywhere else,
which includes a computer set up with the steps here, it makes a **generated map** for CARLA 0.9.16, described in
this section. It says which one it is making, and why, before it starts.

**Every day:** double-click `make_map.bat` (Windows), `Make a map.command` (macOS) or `make_map.sh` (Linux). The
browser opens a world map. Type a place (a town, a square, an address, coordinates; any language) or click on the
map, choose small (about 1 km), medium (1.4 km) or large (2 km), press **Build this map**, then **Drive it**. The launchers take the map maker's options (e.g. `./make_map.sh --no-browser --port 8790`) and were tested on Windows 11, Ubuntu 22.04 and macOS 15 ([make_a_map.md](docs/make_a_map.md)).

<details><summary><b>What it fills in for you, and the five places it was tested on</b></summary>

The map maker fills in what you would otherwise have to know: the driving side from the country, how busy the
traffic is from the size of the town (OSM's population figures; a big city nearby counts), a readable name, and a
commented experiment file (`experiments/places/<name>.yaml`) with the same city block as the 19 cities; from
that city and country the pedestrians get the place's look ([who the pedestrians are](#who-the-pedestrians-are)). While it
builds, it says what it is doing in plain words; the technical log goes to `maps/<name>/build.log`. At the end it
draws the map from above (`preview.png`) and lists what is in it and which open data it came from, with their
licences (`summary.txt`). The experiment file also gets the daylight of the place
([sun of the place](#real-world-scenery-terrain-and-weather)) and `camera_profile: auto`
([camera look](#camera-look-per-place)). Step by step, with troubleshooting: [docs/make_a_map.md](docs/make_a_map.md).

**Tested** on five places that are not among the 19 cities (2026-11-15, lin4080): typed as shown (or clicked on the
page), built with the map maker, then a 40 s headless autopilot drive on CARLA 0.9.16 (Epic, RTX 4080 SUPER). Build
times are from pressing Enter to the summary, most of it spent waiting for the open data services (Overpass mirrors
answered 502 and 504 several times and the map maker moved on to the next).

| Typed | Found | What it tests | Size | Build | Roads | Buildings | Trees | Bus lines (timetable) | Hills | Drive: real-time factor, collisions |
|---|---|---|---|---|---|---|---|---|---|---|
| `명동, 서울` | 🇰🇷&nbsp;Myeong-dong, Seoul, South Korea | Korean script; big city (9.5 M), right-hand | medium | 4.5 min | 40.5 km | 2,527 | 58,728 (Namsan's forest) | 45 (0) | 131 m | 0.980, 0 |
| `Connaught Place, New Delhi` | 🇮🇳&nbsp;New Delhi, India | a left-hand country not yet covered; big city | medium | 3.1 min | 31.4 km | 1,227 | 236 | 40 (0) | 46 m | 0.993, 0 |
| `Hallstatt` | 🇦🇹&nbsp;Hallstatt, Austria | a village of 388 people between a lake and a mountain | small | 2.8 min | 0.8 km | 235 | 39 | none | 516 m | 0.990, 0 (stuck 5 times, put back) |
| `Plaza Mayor, Salamanca` | 🇪🇸&nbsp;Salamanca, Spain | a town | medium | 4.5 min | 26.1 km | 2,328 | 4,204 | 28 (15) | 56 m | 0.981, 0 |
| (a click on the page) | 🇮🇪&nbsp;Kinsale, Ireland | a left-hand small town, built through the web page | small | 3.4 min | 20.2 km | 1,274 | 1,781 | 3 (3) | 64 m | 0.995, 0 |

| 🇰🇷&nbsp;Myeong-dong, Seoul | 🇮🇳&nbsp;Connaught Place, New Delhi |
|---|---|
| ![Preview of Myeong-dong, Seoul](docs/img/mapmaker_seoul.png) | ![Preview of Connaught Place, New Delhi](docs/img/mapmaker_delhi.png) |
| 🇪🇸&nbsp;**Plaza Mayor, Salamanca** | 🇦🇹&nbsp;**Hallstatt** |
| ![Preview of Plaza Mayor, Salamanca](docs/img/mapmaker_salamanca.png) | ![Preview of Hallstatt](docs/img/mapmaker_hallstatt.png) |

<img src="docs/img/mapmaker_drives.jpg" width="100%" alt="Chase-camera frames of the test drives: Seoul, New Delhi (left-hand), Hallstatt, Salamanca">

*The test drives in CARLA (chase camera): Seoul and New Delhi (left-hand traffic, buses) above, Hallstatt and
Salamanca below.*

The first run found three problems, now handled: OSM's "New Delhi" is only the NDMC district (0.25 M people), so the
place was taken for a town (now the largest city whose reach covers a place counts: Delhi, or Tokyo for Shibuya); for
"Hallstatt" Nominatim gave the centre of the municipality's boundary, 4 km away in the mountains, and the build
stopped with "No roads found here" (now a town found as its boundary is centred on its own place node); and a square
in the sea showed no error on the page. Hallstatt's 1 km square cuts its one lakeside road at both ends, so only a
0.8 km loop in the centre stays drivable (dead ends are removed so that a car can always drive on); the summary now
says so when less than 2 km of road is left.

**Next: an experiment on your map.** The [scene assistant](#scene-assistant-describe-the-experiment-in-words) builds one with
you in a chat, also without programming: `python -m coupledcarla.assistant`.

</details>

<details><summary><b>Limits of the generated map</b></summary>

**Limits of the generated map.** The buildings are CARLA's stand-in models at the real footprints and heights, not the real facades
(only digital twins have those). Road markings come from the map's data: lane lines from CARLA's OpenDRIVE
generator and, on CARLA 1.0 with the CoupledCarla street content, zebras, block or dashed crossings, stop lines and lane
arrows (CARLA 0.9.16 cannot load the stop-line and arrow meshes). The map is as good as
OpenStreetMap is in that place: detailed in most cities, thin in some towns. Traffic volumes are a guess from the
town's size unless the city publishes counts. Building needs an internet connection and a few minutes (most of it
waiting for the open data services); driving needs a PC with a good graphics card and CARLA 0.9.16 (it does not run
on a Mac: maps made on a Mac can be driven on a PC). The place search sends the typed place to OpenStreetMap's
Nominatim (or Photon); nothing about the user is sent, and the page runs on 127.0.0.1 only.

</details>

<details><summary><b>From a terminal or from Python</b></summary>

From a terminal or from Python:

```bash
.venv/bin/python -m coupledcarla.mapmaker "Markt, Eindhoven"                # find, build, summarise
.venv/bin/python -m coupledcarla.mapmaker "51.4416, 5.4697" --size large --open
.venv/bin/python -m coupledcarla.mapmaker "Plaza Mayor, Salamanca" --drive   # then drive it
.venv/bin/python -m coupledcarla.mapmaker "Markt, Eindhoven" --no-twin      # the generated map, always
.venv/bin/python -m coupledcarla.mapmaker --web                             # the page (port 8777)
```

```python
from coupledcarla.mapmaker import make_map
exp = make_map("Shibuya crossing", size="small")   # -> experiments/places/<name>.yaml; map in maps/<name>/
```

Options: `--size small|medium|large|<km>` (above 2.5 km it warns that it gets slow; 4 km at most), `--name`,
`--pedestrians` (a crowd on the pavements, `traffic.walkers.count: auto`), `--open`, `--drive`, `--force`,
`--no-build`, `--build <experiment>`, `--twin` (must be a digital twin) and `--no-twin` (the generated map), both
below. Without arguments in a terminal it asks for the place. `make_map` makes the same choice (`twin=True` or
`twin=False` decides it).

</details>

### A digital twin where the computer and the place allow it

A digital twin is a level baked into CARLA 1.0: real building shapes with facade styles, the aerial photo on the
ground and roofs, the national terrain, CARLA's road materials with lane markings, from the best open data of the
country ([A twin of any place](#a-twin-of-any-place)). Every twin also gets the buildings' entrances, doors and steps
from OSM, its road and pavement meshes closed where they left gaps (no dark slots across the street), and brick and
cobblestone streets paved in the road surface itself. It looks much more like the place than the generated map and
takes much longer to make (about half an hour or more for 1 km).

<details><summary><b>When it makes a twin, and what happens if one cannot be finished</b></summary>

The map maker makes one without being asked when all of these hold:

- a digital-twin toolchain is set up: a CARLA 1.0 source build **with the Unreal editor** and carla-digitaltwins,
  named in `~/.config/coupled-carla/twin.json` ([docs/make_a_map.md](docs/make_a_map.md#a-digital-twin-carla-10));
- the twin builder has an open aerial photo of the square (now parts of the Netherlands, Spain, France, Flanders,
  Switzerland, the United States and Japan; it is asked for each place).

Otherwise it makes the generated map and says why. The page shows the same before you press the button, with a
checkbox "Make the quicker, simpler generated map instead" where a twin would be made. From a terminal:

- `--twin`: must be a digital twin. Stops with the reason when the toolchain cannot run. It also works where there
  is no open aerial photo (CARLA's materials on the ground) and without the Unreal editor (the level is then not
  baked yet).
- `--no-twin`: the generated map.

**When a twin cannot be finished.** A twin the map maker chose by itself and that fails part-way is replaced by the
generated map: one line says what failed and names the log, which is kept. With `--twin` it is an error.

A twin is written as `experiments/places/<name>_twin.yaml` (`map.opendrive`, `map.carla_level`; a generated map's
file has no `carla_level`) with the level `/Game/Carla/Maps/Twins/<Name>/<Name>` in the CARLA 1.0 tree
(`coupledcarla/twinmaker.py`).

</details>

## Videos

Short clips of what a session looks and sounds like, with sound (9-25 s; the CARLA 0.9.16 clips in full HD, 1920x1080, 15-48 MB; click a picture to play or
download). They are made headless by [`tools/make_videos.py`](tools/make_videos.py) from the clip list
[`experiments/videos/clips.yaml`](experiments/videos/clips.yaml), on CARLA 0.9.16 at Epic quality: frames kept at 25
fps of simulation time, so even a run slower than real time gives a smooth clip; first-person clips carry what the
participant hears (`--record-audio`), outside cameras what can be heard where the camera is. All files:
[release demo-videos](https://github.com/bazilinskyy/coupled-carla/releases/tag/demo-videos). The first six are on CARLA 1.0 digital twins (Eindhoven, the TU/e campus, Salamanca, Shibuya), with each country's road signs and number plates; brick and sett streets are paved in the road surface itself. Watch them in the browser on the [project page](https://bazilinskyy.github.io/coupled-carla/).

<table>
<tr>
<td width="50%" valign="top"><a href="https://github.com/bazilinskyy/coupled-carla/releases/download/demo-videos/twin_eindhoven.mp4"><img src="docs/img/videos/twin_eindhoven.jpg" alt="The Eindhoven digital twin"></a><br>🇳🇱&nbsp;<b>The Eindhoven digital twin</b><br><sub>Eindhoven centre, CARLA 1.0 twin · driver (autopilot), chase camera · 20 s, 54.3 MB<br>3DBAG buildings with real roofs and facade styles, aerial-photo ground, CARLA road markings, trees and street furniture from open data</sub></td>
<td width="50%" valign="top"><a href="https://github.com/bazilinskyy/coupled-carla/releases/download/demo-videos/twin_tue_campus.mp4"><img src="docs/img/videos/twin_tue_campus.jpg" alt="De Zaale past Atlas, TU/e campus"></a><br>🇳🇱&nbsp;<b>De Zaale past Atlas, TU/e campus</b><br><sub>TU/e campus, Eindhoven, CARLA 1.0 twin · driver (autopilot), chase camera · 25 s, 29.8 MB<br>through the passage under Atlas and past its glass curtain wall; brick streets in herringbone in the road surface itself, Dutch signs and number plates</sub></td>
</tr>
<tr>
<td width="50%" valign="top"><a href="https://github.com/bazilinskyy/coupled-carla/releases/download/demo-videos/twin_drones.mp4"><img src="docs/img/videos/twin_drones.jpg" alt="Drones over the Eindhoven twin"></a><br>🇳🇱&nbsp;<b>Drones over the Eindhoven twin</b><br><sub>Eindhoven centre, CARLA 1.0 twin · drone pilot (FPV) · 20 s, 25.1 MB<br>the pilot films the Vestdijk's evening peak (17:00) from 32-38 m as a survey drone would, down to the station junction</sub></td>
<td width="50%" valign="top"><a href="https://github.com/bazilinskyy/coupled-carla/releases/download/demo-videos/twin_salamanca.mp4"><img src="docs/img/videos/twin_salamanca.jpg" alt="Plaza Mayor, Salamanca"></a><br>🇪🇸&nbsp;<b>Plaza Mayor, Salamanca</b><br><sub>Salamanca, Spain, CARLA 1.0 twin · driver (autopilot), chase camera · 20 s, 44.9 MB<br>a twin of any place from Spain's open data: Catastro buildings with their floors, PNOA aerial photo, MDT05 terrain</sub></td>
</tr>
<tr>
<td width="50%" valign="top"><a href="https://github.com/bazilinskyy/coupled-carla/releases/download/demo-videos/twin_shibuya.mp4"><img src="docs/img/videos/twin_shibuya.jpg" alt="Shibuya crossing twin"></a><br>🇯🇵&nbsp;<b>Shibuya crossing twin</b><br><sub>Tokyo, Japan, CARLA 1.0 twin (left-hand) · driver (autopilot), chase camera · 25 s, 31.7 MB<br>across the scramble crossing in a twin from Japan's open data: PLATEAU buildings with their photo textures, GSI photo and terrain</sub></td>
<td width="50%" valign="top"><a href="https://github.com/bazilinskyy/coupled-carla/releases/download/demo-videos/twin_shibuya_scramble.mp4"><img src="docs/img/videos/twin_shibuya_scramble.jpg" alt="The Shibuya scramble"></a><br>🇯🇵&nbsp;<b>The Shibuya scramble</b><br><sub>Tokyo, Japan, CARLA 1.0 twin (left-hand) · orbiting camera above the crossing · 25 s, 30.6 MB<br>the all-pedestrian phase of the real 140 s signal programme: the crowd waits at the kerbs, then crosses in every direction and on both diagonals, groups, tourists stopping for a photo, stragglers running at the end, while the cars wait at their red</sub></td>
</tr>
<tr>
<td width="50%" valign="top"><a href="https://github.com/bazilinskyy/coupled-carla/releases/download/demo-videos/eindhoven_rush_hour.mp4"><img src="docs/img/videos/eindhoven_rush_hour.jpg" alt="Rush hour in Eindhoven"></a><br>🇳🇱&nbsp;<b>Rush hour in Eindhoven</b><br><sub>Eindhoven centre, Netherlands · driver (autopilot), chase camera · 20 s, 30.3 MB<br>dense mixed traffic around the station, buses of the real lines, cyclists sharing the road</sub></td>
<td width="50%" valign="top"><a href="https://github.com/bazilinskyy/coupled-carla/releases/download/demo-videos/eindhoven_pedestrian_ehmi.mp4"><img src="docs/img/videos/eindhoven_pedestrian_ehmi.jpg" alt="Crossing in front of an automated car"></a><br><b>Crossing in front of an automated car</b><br><sub>Eindhoven, east of the station · pedestrian · 9.5 s, 15.0 MB<br>the AV slows, shows I'M STOPPING, then GO AHEAD; its eyes follow the pedestrian</sub></td>
</tr>
<tr>
<td width="50%" valign="top"><a href="https://github.com/bazilinskyy/coupled-carla/releases/download/demo-videos/crossing_four_views.mp4"><img src="docs/img/videos/crossing_four_views.jpg" alt="Four people, one street"></a><br><b>Four people, one street</b><br><sub>Eindhoven, east of the station · pedestrian, AV passenger, driver, drone pilot (four bot stations) · 20 s, 31.6 MB<br>the same moment from four stations, frame-locked in simulation time</sub></td>
<td width="50%" valign="top"><a href="https://github.com/bazilinskyy/coupled-carla/releases/download/demo-videos/robotaxi_passenger.mp4"><img src="docs/img/videos/robotaxi_passenger.jpg" alt="Riding in a robotaxi"></a><br><b>Riding in a robotaxi</b><br><sub>Eindhoven, east of the station · AV passenger (bot station) · 18 s, 47.3 MB<br>the centre screen's message and the eHMI as the AV stops and lets the pedestrian cross</sub></td>
</tr>
<tr>
<td width="50%" valign="top"><a href="https://github.com/bazilinskyy/coupled-carla/releases/download/demo-videos/delft_canal.mp4"><img src="docs/img/videos/delft_canal.jpg" alt="Cycling along a Delft canal"></a><br>🇳🇱&nbsp;<b>Cycling along a Delft canal</b><br><sub>Delft, Oude Delft (CARLA 1.0 twin) · chase camera on a SUMO cyclist · 20 s, 60.9 MB<br>north along Delft's oldest canal: its water and brick quay walls, plane trees, parked bikes, 3DBAG houses</sub></td>
<td width="50%" valign="top"><a href="https://github.com/bazilinskyy/coupled-carla/releases/download/demo-videos/tokyo_shibuya.mp4"><img src="docs/img/videos/tokyo_shibuya.jpg" alt="Shibuya crossing, left-hand traffic"></a><br>🇯🇵&nbsp;<b>Shibuya crossing, left-hand traffic</b><br><sub>Tokyo (Shibuya), Japan · orbiting camera above the crossing · 20 s, 19.3 MB<br>traffic keeps left, Toei buses, pedestrians crossing at the junction (80 walkers calibrated for Tokyo)</sub></td>
</tr>
<tr>
<td width="50%" valign="top"><a href="https://github.com/bazilinskyy/coupled-carla/releases/download/demo-videos/new_york_avenue.mp4"><img src="docs/img/videos/new_york_avenue.jpg" alt="Up Sixth Avenue"></a><br>🇺🇸&nbsp;<b>Up Sixth Avenue</b><br><sub>New York (Midtown), USA · automated driver, chase camera · 20 s, 25.7 MB<br>Midtown's towers at their real heights (NYC Open Data), the avenue's five lanes</sub></td>
<td width="50%" valign="top"><a href="https://github.com/bazilinskyy/coupled-carla/releases/download/demo-videos/kigali_hills.mp4"><img src="docs/img/videos/kigali_hills.jpg" alt="Kigali's hills"></a><br>🇷🇼&nbsp;<b>Kigali's hills</b><br><sub>Kigali, Rwanda · crane camera over the road · 20 s, 21.6 MB<br>the roads climb and fall with the real terrain (AWS Terrain Tiles); Overture buildings on the slopes</sub></td>
</tr>
<tr>
<td width="50%" valign="top"><a href="https://github.com/bazilinskyy/coupled-carla/releases/download/demo-videos/lyon_night_rain.mp4"><img src="docs/img/videos/lyon_night_rain.jpg" alt="Rainy night in Lyon"></a><br>🇫🇷&nbsp;<b>Rainy night in Lyon</b><br><sub>Lyon (Bellecour), France · driver, chase camera · 20 s, 33.1 MB<br>night after sunset with rain, headlights and lit shop windows (0.9.16's street lamps give no light)</sub></td>
<td width="50%" valign="top"><a href="https://github.com/bazilinskyy/coupled-carla/releases/download/demo-videos/eindhoven_drones.mp4"><img src="docs/img/videos/eindhoven_drones.jpg" alt="Drones over Eindhoven"></a><br>🇳🇱&nbsp;<b>Drones over Eindhoven</b><br><sub>Eindhoven centre · drone pilot (FPV) · 20 s, 26.9 MB<br>the pilot's gimbal camera climbing out of a square over the roofs to the skyline (coupled-sim's flight model)</sub></td>
</tr>
<tr>
<td width="50%" valign="top"><a href="https://github.com/bazilinskyy/coupled-carla/releases/download/demo-videos/chernihiv_avenue.mp4"><img src="docs/img/videos/chernihiv_avenue.jpg" alt="Down prospekt Myru, Chernihiv"></a><br>🇺🇦&nbsp;<b>Down prospekt Myru, Chernihiv</b><br><sub>Chernihiv, Ukraine (made with the map maker) · driver (autopilot), chase camera · 20 s, 22.0 MB<br>a map made by typing "Chernihiv" into the map maker; prospekt Myru towards the centre, a bus stopping, people boarding</sub></td>
<td width="50%" valign="top"><a href="https://github.com/bazilinskyy/coupled-carla/releases/download/demo-videos/hoek_van_holland_ships.mp4"><img src="docs/img/videos/hoek_van_holland_ships.jpg" alt="A tanker passes Hoek van Holland"></a><br>🇳🇱&nbsp;<b>A tanker passes Hoek van Holland</b><br><sub>Nieuwe Waterweg, Netherlands, CARLA 1.0 (baked twin) · tripod cameras on the shore, the dike and in the air · 24 s, 21.1 MB<br>a KVLCC2 tanker inbound and a KCS container ship outbound, sailed by the ship model in an ebb current (<a href="#ships">Ships</a>)</sub></td>
</tr>
<tr>
<td width="50%" valign="top"><a href="https://github.com/bazilinskyy/coupled-carla/releases/download/demo-videos/hoek_van_holland_fleet.mp4"><img src="docs/img/videos/hoek_van_holland_fleet.jpg" alt="Five kinds of ship pass Hoek van Holland"></a><br>🇳🇱&nbsp;<b>Five kinds of ship pass Hoek van Holland</b><br><sub>Nieuwe Waterweg, Netherlands, CARLA 1.0 (baked twin) · tripod cameras on the shore, the dike and in the air · 24 s, 21.1 MB<br>a container feeder and a river barge inbound, a ro-pax ferry, a tug and a cruise ship outbound: the five generic hulls, in gusts as strong as measured at Hoek van Holland (KNMI) (<a href="#ships">Ships</a>)</sub></td>
<td width="50%" valign="top"><a href="https://github.com/bazilinskyy/coupled-carla/releases/download/demo-videos/hoek_van_holland_station.mp4"><img src="docs/img/videos/hoek_van_holland_station.jpg" alt="Traffic at Hoek van Holland Haven, ships behind"></a><br>🇳🇱&nbsp;<b>Traffic at Hoek van Holland Haven, ships behind</b><br><sub>Hoek van Holland Haven, Netherlands, CARLA 1.0 (baked twin) · cameras over the roundabout, by the Stena terminal, on a crane · 24 s, 13.2 MB<br>cars, buses and cyclists at the station; a ro-pax ferry, a tug, a pilot boat, a feeder and a barge on the Nieuwe Waterweg, the mix of the AIS recording's first day</sub></td>
</tr>
<tr>
<td width="50%" valign="top"><a href="https://github.com/bazilinskyy/coupled-carla/releases/download/demo-videos/hoek_van_holland_replay.mp4"><img src="docs/img/videos/hoek_van_holland_replay.jpg" alt="Real ships at Hoek van Holland, replayed from AIS"></a><br>🇳🇱&nbsp;<b>Real ships at Hoek van Holland, replayed from AIS</b><br><sub>Hoek van Holland Haven, Netherlands, CARLA 1.0 (baked twin) · cameras over the roundabout, by the Stena terminal, on a crane · 24 s, 13.5 MB<br>the ships that were there at 14:31 CET on 3 December 2026, each on its recorded AIS track (the feeder Tranquilo passing the terminal), with the station's road traffic</sub></td>
<td width="50%" valign="top"><a href="https://github.com/bazilinskyy/coupled-carla/releases/download/demo-videos/hoek_van_holland_traffic.mp4"><img src="docs/img/videos/hoek_van_holland_traffic.jpg" alt="Generated ship traffic at Hoek van Holland, from the AIS statistics"></a><br>🇳🇱&nbsp;<b>Generated ship traffic at Hoek van Holland, from the AIS statistics</b><br><sub>Hoek van Holland Haven, Netherlands, CARLA 1.0 (baked twin) · cameras over the roundabout, by the Stena terminal, on a crane · 24 s, 8.3 MB<br>ships drawn from the traffic model of the AIS week (<code>tools/ais_traffic.py</code>, 11:00 UTC, seed 112) and sailed by the ship model: a product tanker inbound past the station, a feeder outbound already out at sea</sub></td>
</tr>
<tr>
<td width="50%" valign="top"><a href="https://github.com/bazilinskyy/coupled-carla/releases/download/demo-videos/hoek_van_holland_breakwater.mp4"><img src="docs/img/videos/hoek_van_holland_breakwater.jpg" alt="The breakwater at Hoek van Holland, its rubble flanks"></a><br>🇳🇱&nbsp;<b>The breakwater at Hoek van Holland, its rubble flanks</b><br><sub>Nieuwe Waterweg, Netherlands, CARLA 1.0 (baked twin) · tripod cameras on the water by the dam's head, at its landward end and in the air · 24 s, 25.3 MB<br>the port tile's dam with CARLA's rocks along its flanks at the waterline and at its head (<code>rock_flank</code> and <code>push_out</code> in <code>coupledcarla/porttile.py</code>), and the tanker clip's ships passing</sub></td>
<td width="50%" valign="top"><a href="https://github.com/bazilinskyy/coupled-carla/releases/download/demo-videos/maassluis_traffic.mp4"><img src="docs/img/videos/maassluis_traffic.jpg" alt="A tanker passes Maassluis, from the port's AIS"></a><br>🇳🇱&nbsp;<b>A tanker passes Maassluis, from the port's AIS</b><br><sub>Nieuwe Waterweg at Maassluis, Netherlands, CARLA 1.0 (baked twin) · tripod cameras on the quay, the bank and in the air · 24 s, 14.3 MB<br>a product tanker inbound, drawn from the traffic model fitted at the Maassluis gate (seed 34) and sailed by the ship model, in the twin <code>MaassluisPort</code></sub></td>
</tr>
</table>

<details><summary><b>Re-render a clip or cut your own</b></summary>

Re-render a clip (or `--all`), or put new sound on one without re-encoding the picture:

```bash
python tools/make_videos.py render tokyo_shibuya            # --no-launch --port 2000 against a running server
python tools/make_videos.py remux tokyo_shibuya
```

**Cuts, and a car timed to its red** (2026-12-12). A clip can show stretches of one take: `segments: [[90, 99.5],
[128, 140], [176, 184]]` (trial seconds) films only those and joins them with hard cuts, marked "+N s" in the top
right corner for 2.5 s after each cut (`skip_label: false` leaves the mark out); the sound is spliced with a 40 ms
fade, the trial runs once to the last segment's end, and the clip QA and the frame QA judge only the seconds shown.
A participant's hold can name its next light: `hold: {driver: {arrive: red, after_s: 3, not_before_s: 60}}` puts a
SUMO-driven car on the road at the moment that brings it to the first light on its route 3 s after that light turns
red (the programme SUMO runs, read ahead, and the drive from standstill at its vehicle type's acceleration, braking
and the lanes' speed limit: `egostart.arrival_release`). It stops at the stop line and stands there until its green
(`egostart.stop_hold`: SUMO's car-following otherwise rolls a stopped car on to the line at walking pace).
`twin_shibuya` uses both: the taxi drives up to the scramble crossing, stops at its red, waits through the
all-pedestrian phase and goes on its green; 29.5 s of a 94 s wait and drive.

</details>

## Screenshots

**The trial viewer** (browser, three.js), same trial as above: oblique view around the participant and the
follow camera with the HUD (speed, next traffic light, time).

| Oblique | Follow camera |
|---|---|
| ![viewer oblique](docs/img/eindhoven_oblique_127.png) | ![viewer follow](docs/img/eindhoven_follow_127.png) |

<details><summary><b>New York, a coupled experiment and all 19 maps</b></summary>

**New York (Midtown)** in the viewer: OSM building heights give Midtown's towers; the participant drives
the street grid with SUMO traffic.

| Overview | Oblique |
|---|---|
| ![viewer New York overview](docs/img/new_york_overview_30.png) | ![viewer New York oblique](docs/img/new_york_oblique_30.png) |

**Coupled experiment (phase 2)**, Eindhoven: a pedestrian crosses while an automated vehicle approaches; the
AV yields and its passenger switches the eHMI from "I'M STOPPING" (cyan) to "GO AHEAD" (green); a manual
driver follows. Each view below was rendered by a separate station process (here four bot stations on one machine).

| Pedestrian station: the AV stops, "I'M STOPPING" | Pedestrian station: "GO AHEAD" on its front, roof and the road |
|---|---|
| ![pedestrian sees I'M STOPPING](docs/img/ehmi_pedestrian_stopping.jpg) | ![pedestrian sees GO AHEAD on the AV's front, roof and the road](docs/img/ehmi_pedestrian_go.jpg) |

<img src="docs/img/stations_four_views.jpg" width="100%" alt="Four stations in one trial at the same moment, east of Eindhoven station: the pedestrian, the AV passenger with the in-car display, a driver and a drone pilot">

The same moment in the trial viewer: the pedestrian (red) crossing, the AV (dark blue) stopped with its cyan
eHMI bar, an AI walker further down the street; the event list shows the AV stopping, the passenger's eHMI
command and the stations' frame rates and round trips.

![viewer: the crossing](docs/img/crossing_close_15.png)

**The 51 city maps** (drivable roads, cycleways, OSM buildings; 1.4 km squares, north up):

![All maps](docs/img/cities.png)

</details>

## How it works

```mermaid
flowchart LR
  OSM[("OpenStreetMap<br>Overpass")] --> NC["netconvert<br>OSM → SUMO net"]
  NC --> PR["prune: no dead ends,<br>largest strongly<br>connected graph"]
  PR --> XODR["OpenDRIVE<br>map.xodr"]
  XODR --> NCC["CARLA netconvert_carla<br>→ map.net.xml"]
  OSM --> BLD["buildings.json"]
  subgraph LOOP["Trial loop, one process, 50 Hz"]
    IN["participant input<br>keyboard / G25 / autopilot"] --> CAR["CARLA server<br>world from map.xodr"]
    SUMO["SUMO<br>map.net.xml + demand"] <-->|"bridge, level of detail"| CAR
    CAR --> LOG["frames.csv, events.csv,<br>UDP 40131, recorder"]
    SUMO --> FCD["sumo_fcd.xml.gz"]
  end
  XODR --> CAR
  NCC --> SUMO
  LOG --> VIEW["export_trial → trial viewer"]
  BLD --> VIEW
```

1. **Map** (`coupledcarla/mapbuild.py`). Overpass gives the OSM ways with `highway=*` in the box (cached).
   SUMO's `netconvert` turns them into a network keeping the configured road types and cycleways, guessing
   ramps, roundabouts and signals. Lanes are `map.lane_width` (3.2 m) wide, or a way's OSM `width` shared over its
   lanes; a width below the lanes' floor is raised to it first (2.25 m a lane on residential, living, service,
   unclassified and pedestrian streets, where two cars pass at walking pace on 4.5 m; `map.lane_width` on other
   roads), as the twins do: netconvert alone gave a two-way street tagged `width=2` 1.0 m lanes. The road graph is then **pruned**: dead-end chains are removed and only
   the largest strongly connected part is kept, so a car can always go on (at the cut edge of the box, roads
   would otherwise end in the void). The pruned network is written as OpenDRIVE (`map.xodr`, signals named
   so CARLA's tools keep them) and converted back with CARLA's `netconvert_carla.py` into a SUMO network
   with the same road ids (`map.net.xml`). OSM building footprints with heights go to `buildings.json`.
2. **World.** CARLA builds road meshes from the OpenDRIVE at load time (`generate_opendrive_world`, about
   10 s); a large plane 0.3 m below the roads catches anything that leaves them.
3. **Traffic** (`coupledcarla/traffic.py`). SUMO vehicle types named after CARLA blueprints, random trips
   for cars, bikes and buses, a `.sumocfg` per trial.
4. **Trial loop** (`coupledcarla/run.py`), one process: read each participant's input and apply it; step
   SUMO and CARLA together through the bridge (`coupledcarla/bridge`, vendored from CARLA 0.9.16's
   `Co-Simulation/Sumo` with fixes); draw the traffic lights; log the frame; draw the view; sleep to stay in
   real time.

## Quick start

Needs CARLA 0.9.16 (the release package; the UE 5 line has no SUMO co-simulation), Python 3.12, a GPU.

```bash
git clone https://github.com/bazilinskyy/coupled-carla.git && cd coupled-carla
uv venv --python 3.12 .venv && uv pip install --python .venv/bin/python -r requirements.txt
export CARLA_ROOT=~/carla-eindhoven/CARLA_0.9.16          # the extracted CARLA 0.9.16 release
export SUMO_HOME=$(.venv/bin/python -c "import sumo; print(sumo.SUMO_HOME)")
export PATH=$SUMO_HOME/bin:$PATH PROJ_LIB=$SUMO_HOME/data/proj
```

### The `config` and `secret` files

The machine's own settings and API keys live in two JSON files in the root of the project, `config` and `secret`.
Both are ignored by git, so they are never committed; the templates `default.config` and `default.secret` are. Copy
them once and fill in only what you use (every entry may stay empty; a feature that needs a key says so):

```bash
cp default.config config && cp default.secret secret && chmod 600 secret
.venv/bin/python -m coupledcarla.settings          # which keys are set (names and lengths only, never the keys)
```

| `secret` entry | Used for | Free key from |
|---|---|---|
| `google_maps_api_key` | Google Photorealistic 3D Tiles ([Photorealistic tiles](#photorealistic-tiles-optional)) | console.cloud.google.com (billing on; 1,000 tile sessions a month free) |
| `mapillary_token` | street photos and their detected signs, poles and lamps, to compare and correct the twins | mapillary.com/dashboard/developers |
| `sketchfab_api_token` | openly licensed 3D models of street furniture | sketchfab.com, Settings, Password & API |
| `freesound_api_key` | recordings for the soundscape (engines, horns, rain, city ambience) | freesound.org/apiv2/apply |
| `opentopography_api_key` | elevation outside the countries with national data (Copernicus 30 m, lidar) | portal.opentopography.org |
| `tomtom_api_key` | traffic speeds where no open counts exist | developer.tomtom.com |
| `openai_api_key`, `gemini_api_key`, `mistral_api_key`, `openrouter_api_key` | other language models for the [scene assistant](#scene-assistant-describe-the-experiment-in-words), which also works without any key | the service's own site |
| `assistant_server_api_key` | the assistant's own model server (`assistant_server` in `config`), if it wants a key | whoever runs it |
| `anthropic_api_key` | the [scene assistant](#scene-assistant-describe-the-experiment-in-words), and optional Claude critiques of street-photo spots (`realism_check.py critique`) | platform.claude.com |

An environment variable with the entry's name in capitals (`GOOGLE_MAPS_API_KEY`, `MAPILLARY_TOKEN`, ...) wins over
`secret`. The CARLA server's photorealistic-tiles plugin runs inside the server and reads its key on the server
machine from `GOOGLE_MAPS_API_KEY` or `~/.config/coupled-carla/google_maps_key` (Windows:
`%USERPROFILE%\.config\coupled-carla\google_maps_key`). `config` holds `mute_sound` (true: nothing is played on
the speakers, as `COUPLED_CARLA_MUTE=1`; recordings still work), `config_dir` (where the tiles ledger and credits
live), and `assistant_model`, `assistant_ollama` and `assistant_server` for the scene assistant.

Build a map once, then run its trials:

```bash
.venv/bin/python -m coupledcarla.mapbuild experiments/eindhoven_centre.yaml
.venv/bin/python -m coupledcarla.run experiments/eindhoven_centre.yaml                    # all trials, keyboard
.venv/bin/python -m coupledcarla.run experiments/eindhoven_centre.yaml --trial 0 --input wheel
```

To make an experiment of your own without writing its file, describe it to the
[scene assistant](#scene-assistant-describe-the-experiment-in-words): `.venv/bin/python -m coupledcarla.assistant`.

<details><summary><b>Headless test drive, building all cities, replay and command-line options</b></summary>

Headless test drive (autopilot, saves a chase-camera frame every 10 s):

```bash
.venv/bin/python -m coupledcarla.run experiments/eindhoven_centre.yaml --input autopilot --headless --view chase --duration 120 --frames-every 10
```

The figure and screenshot tools need `requirements-tools.txt` as well. The unit tests need no CARLA or SUMO:
`pip install numpy pyyaml pytest && python -m pytest tests`.

The cities: write their experiment files and build every map (Overpass is slow, a few minutes per city), then
smoke-test them all:

```bash
.venv/bin/python -m coupledcarla.cities
.venv/bin/python tools/test_cities.py --duration 40 > docs/city_tests.md
```

Replay a trial in the browser:

```bash
.venv/bin/python -m coupledcarla.export_trial logs/eindhoven_centre/<time>_trial0
python3 -m http.server 8765        # then open http://localhost:8765/viewer/?file=/logs/eindhoven_centre/<time>_trial0/trial.json
```

Command-line options of `coupledcarla.run`: `--trial N` (repeatable), `--input autopilot|keyboard|wheel`,
`--headless`, `--view driver|chase|hood`, `--duration S`, `--frames-every S`, `--quality Low|Epic`,
`--step S`.

</details>

## Cities

Five or more per inhabited continent, from megacity to small town, each a 1.4 km square around a central point
([`experiments/cities.yaml`](experiments/cities.yaml); `python -m coupledcarla.cities` writes
`experiments/cities/<slug>.yaml`): 50 cities in 48 countries, 19 of them with left-hand traffic (20 were added on 2026-12-28). Their car traffic
is `cars_per_hour: auto`, as on every map the map maker makes: the map's own roads by class, the trial's hour and
open counts where they exist ("Demand without counts" under [Traffic](#traffic)); the size class only sets the
random buses where OSM has no lines. A city whose SUMO held 500 or more vehicles at once when it was measured
(`vehicles` and `busy_from` in the catalogue, not a list of names; now Tokyo, Taipei, Auckland, Portland, Sydney,
Georgetown, São Paulo, New York, Mumbai, Tallinn, La Paz, Havana, Windhoek, Bangkok, Lima and Bucharest) runs SUMO every 5th tick, in a thread, asked only about the vehicles near
the participants (the catalogue's `busy_sumo`: `simulation.sumo_step: 0.1`, `sumo_thread`, `sumo_near`; "Real time on a
city-sized map" in [The Eindhoven digital twin](#the-eindhoven-digital-twin)).
New York, 40 s at Epic on lin5080-2 (2026-12-24, still on the software Vulkan driver, see
[Performance](#performance)): real-time factor 0.34 without, 0.46 with them; the CARLA tick (~21 ms) is then the limit.

| Continent | Large | Medium | Small |
|---|---|---|---|
| Africa | 🇪🇬&nbsp;Cairo (Tahrir), ~22 M<br>🇳🇬&nbsp;Lagos (Lagos Island), ~15 M<br>🇰🇪&nbsp;Nairobi (CBD), ~4.4 M (left-hand)<br>🇹🇿&nbsp;Dar es Salaam (Kariakoo), ~7.4 M (left-hand)<br>🇪🇹&nbsp;Addis Ababa (Piassa), ~5.7 M<br>🇲🇦&nbsp;Casablanca (Centre), ~3.7 M | 🇷🇼&nbsp;Kigali, ~1.7 M<br>🇬🇭&nbsp;Accra (Makola), ~2.6 M<br>🇳🇦&nbsp;Windhoek, ~0.49 M (left-hand) | 🇿🇦&nbsp;Stellenbosch, ~0.2 M (left-hand) |
| Asia | 🇯🇵&nbsp;Tokyo (Shibuya), ~37 M (left-hand)<br>🇮🇳&nbsp;Mumbai (Fort), ~21 M (left-hand)<br>🇧🇩&nbsp;Dhaka (Motijheel), ~23 M (left-hand)<br>🇹🇭&nbsp;Bangkok (Silom), ~11 M (left-hand)<br>🇻🇳&nbsp;Hanoi (Hoàn Kiếm), ~8.4 M<br>🇸🇬&nbsp;Singapore (Downtown Core), ~5.9 M (left-hand)<br>🇦🇪&nbsp;Dubai (Deira), ~3.7 M | 🇹🇼&nbsp;Taipei (Main Station), ~2.6 M<br>🇰🇿&nbsp;Almaty, ~2.2 M<br>🇳🇵&nbsp;Kathmandu (Ratna Park), ~1.6 M (left-hand) | 🇱🇦&nbsp;Luang Prabang, ~0.06 M |
| Europe | 🇬🇧&nbsp;London (Westminster), ~9 M (left-hand)<br>🇬🇷&nbsp;Athens (Syntagma), ~3.6 M | 🇫🇷&nbsp;Lyon (Bellecour), ~0.52 M<br>🇵🇱&nbsp;Warsaw (Śródmieście), ~1.9 M<br>🇷🇴&nbsp;Bucharest (University Square), ~1.8 M<br>🇪🇪&nbsp;Tallinn (Old Town), ~0.45 M | 🇧🇪&nbsp;Leuven, ~0.1 M<br>🇲🇹&nbsp;Valletta, ~0.006 M (left-hand)<br>🇧🇦&nbsp;Sarajevo, ~0.28 M |
| North America | 🇲🇽&nbsp;Mexico City (Zócalo), ~22 M<br>🇺🇸&nbsp;New York (Midtown), ~8.3 M | 🇯🇲&nbsp;Kingston (Downtown), ~1.2 M (left-hand)<br>🇺🇸&nbsp;Portland, Oregon, ~0.65 M<br>🇨🇺&nbsp;Havana (Centro), ~2.1 M<br>🇵🇦&nbsp;Panama City (Bella Vista), ~2 M | 🇺🇸&nbsp;Burlington, Vermont, ~0.045 M |
| South America | 🇧🇷&nbsp;São Paulo (Sé), ~12 M<br>🇨🇴&nbsp;Bogotá (La Candelaria), ~11 M<br>🇵🇪&nbsp;Lima (Centre), ~11 M | 🇺🇾&nbsp;Montevideo, ~1.3 M<br>🇧🇴&nbsp;La Paz (San Francisco), ~0.8 M | 🇬🇾&nbsp;Georgetown, ~0.2 M (left-hand)<br>🇦🇷&nbsp;Ushuaia, ~0.08 M |
| Oceania | 🇦🇺&nbsp;Sydney (CBD), ~5.3 M (left-hand) | 🇳🇿&nbsp;Auckland (CBD), ~1.7 M (left-hand)<br>🇵🇬&nbsp;Port Moresby (Town), ~0.4 M (left-hand) | 🇫🇯&nbsp;Suva, ~0.18 M (left-hand)<br>🇳🇨&nbsp;Nouméa, ~0.1 M<br>🇼🇸&nbsp;Apia, ~0.04 M (left-hand) |

Plus **Eindhoven** (city centre, station to the TU/e campus edge, 1.6 km), the reference use case
([`experiments/eindhoven_centre.yaml`](experiments/eindhoven_centre.yaml)). Populations are approximate and
only order the cities by size.

Left-hand traffic works end to end: the map builder passes `--lefthand` to netconvert, and in Stellenbosch the
autopilot followed the left-hand OSM lanes' direction in 14 of 15 checked samples (the odd one at a junction).

<details><summary><b>Smoke test of all 51 maps</b></summary>

**Smoke test** of the first 31 maps (40 s headless autopilot trial each, a view saved every 10 s; the same table in
[`docs/city_tests.md`](docs/city_tests.md)), the run of 2026-12-25 and 26:

Smoke test, 2026-12-25 and 26: 40 s headless autopilot trial per map, CARLA 0.9.16 at Epic, 50 Hz, on lin5080-2 (RTX 5080), with the real-world scenery, terrain and bus lines; a view saved every 10 s by a light camera (--light-frames).

| Map | Continent | Size | Traffic | Lane links | Buildings | Building heights | Relief (m) | Scenery meshes | Bus lines (with timetable) | SUMO vehicles shown | Real-time factor | Left road | Stuck | Put back on lane | Collisions | Result |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 🇳🇱&nbsp;Eindhoven | Europe | medium | right | 2320 | 2977 | 3dbag | 11 | 21757 | 50 (38) | 71 | 0.744 | 0 | 0 | 0 | 0 | ok |
| 🇪🇬&nbsp;Cairo&nbsp;(Tahrir) | Africa | large | right | 3776 | 1288 | overture | 66 | 12066 | – | 5 | 0.901 | 5 | 0 | 0 | 0 | ok |
| 🇷🇼&nbsp;Kigali | Africa | medium | right | 1510 | 2956 | overture | 188 | 17783 | 18 (0) | 11 | 0.982 | 0 | 0 | 0 | 0 | ok |
| 🇿🇦&nbsp;Stellenbosch | Africa | small | left | 1740 | 1692 | overture | 32 | 12769 | – | 12 | 0.986 | 0 | 0 | 0 | 0 | ok |
| 🇳🇬&nbsp;Lagos&nbsp;(Lagos&nbsp;Island) | Africa | large | right | 3335 | 3698 | overture | 48 | 8778 | – | 5 | 0.929 | 0 | 0 | 0 | 0 | ok |
| 🇰🇪&nbsp;Nairobi&nbsp;(CBD) | Africa | large | left | 1460 | 1207 | overture | 77 | 17324 | 19 (0) | 8 | 0.98 | 0 | 0 | 0 | 0 | ok |
| 🇯🇵&nbsp;Tokyo&nbsp;(Shibuya) | Asia | large | left | 5062 | 3982 | plateau | 87 | 16873 | 41 (10) | 17 | 0.934 | 0 | 0 | 0 | 0 | ok |
| 🇹🇼&nbsp;Taipei&nbsp;(Main&nbsp;Station) | Asia | medium | right | 2923 | 2676 | overture | 48 | 17089 | 150 (0) | 26 | 0.783 | 0 | 0 | 0 | 0 | ok |
| 🇱🇦&nbsp;Luang&nbsp;Prabang | Asia | small | right | 1410 | 3593 | overture | 87 | 14398 | – | 7 | 0.99 | 0 | 0 | 0 | 0 | ok |
| 🇮🇳&nbsp;Mumbai&nbsp;(Fort) | Asia | large | left | 1856 | 1413 | overture | 42 | 11509 | 49 (27) | 47 | 0.838 | 0 | 0 | 0 | 0 | ok |
| 🇰🇿&nbsp;Almaty | Asia | medium | right | 531 | 524 | overture | 86 | 22129 | 17 (0) | 6 | 0.992 | 0 | 0 | 0 | 0 | ok |
| 🇬🇧&nbsp;London&nbsp;(Westminster) | Europe | large | left | 2776 | 2059 | overture | 30 | 11725 | 46 (1) | 22 | 0.879 | 0 | 0 | 0 | 0 | ok |
| 🇫🇷&nbsp;Lyon&nbsp;(Bellecour) | Europe | medium | right | 2284 | 2518 | bdtopo | 135 | 18558 | 21 (20) | 24 | 0.916 | 0 | 0 | 0 | 0 | ok |
| 🇧🇪&nbsp;Leuven | Europe | small | right | 1550 | 5053 | overture | 26 | 20657 | 26 (15) | 5 | 0.956 | 1 | 4 | 14 | 0 | ok |
| 🇬🇷&nbsp;Athens&nbsp;(Syntagma) | Europe | large | right | 1702 | 3217 | overture | 164 | 19910 | 40 (0) | 23 | 0.921 | 0 | 0 | 0 | 0 | ok |
| 🇲🇹&nbsp;Valletta | Europe | small | left | 981 | 512 | overture | 68 | 8636 | 6 (0) | 8 | 0.988 | 0 | 0 | 0 | 0 | ok |
| 🇺🇸&nbsp;New&nbsp;York&nbsp;(Midtown) | North America | large | right | 2231 | 1405 | nyc | 14 | 8330 | 73 (60) | 22 | 0.701 | 0 | 0 | 0 | 0 | ok |
| 🇺🇸&nbsp;Portland,&nbsp;Oregon | North America | medium | right | 4370 | 711 | overture | 50 | 15785 | 27 (25) | 26 | 0.885 | 0 | 0 | 0 | 0 | ok |
| 🇺🇸&nbsp;Burlington,&nbsp;Vermont | North America | small | right | 2025 | 1983 | overture | 83 | 17281 | 10 (2) | 9 | 0.981 | 0 | 0 | 0 | 0 | ok |
| 🇲🇽&nbsp;Mexico&nbsp;City&nbsp;(Zócalo) | North America | large | right | 1135 | 2372 | overture | 31 | 7759 | 1 (0) | 25 | 0.971 | 0 | 0 | 0 | 0 | ok |
| 🇯🇲&nbsp;Kingston&nbsp;(Downtown) | North America | medium | left | 3629 | 4568 | overture | 36 | 11838 | – | 12 | 0.974 | 0 | 0 | 0 | 0 | ok |
| 🇧🇷&nbsp;São&nbsp;Paulo&nbsp;(Sé) | South America | large | right | 2158 | 3186 | overture | 85 | 18382 | 66 (58) | 11 | 0.851 | 0 | 0 | 0 | 0 | ok |
| 🇺🇾&nbsp;Montevideo | South America | medium | right | 1919 | 2393 | overture | 64 | 13693 | 3 (0) | 10 | 0.887 | 0 | 0 | 0 | 0 | ok |
| 🇦🇷&nbsp;Ushuaia | South America | small | right | 2256 | 2267 | overture | 129 | 13411 | 2 (0) | 13 | 0.962 | 0 | 0 | 0 | 0 | ok |
| 🇨🇴&nbsp;Bogotá&nbsp;(La&nbsp;Candelaria) | South America | large | right | 708 | 3442 | overture | 112 | 14097 | 47 (20) | 23 | 0.748 | 0 | 0 | 0 | 0 | ok |
| 🇬🇾&nbsp;Georgetown | South America | small | left | 3972 | 4384 | overture | 9 | 10449 | 7 (0) | 10 | 0.972 | 0 | 0 | 0 | 0 | ok |
| 🇦🇺&nbsp;Sydney&nbsp;(CBD) | Oceania | large | left | 2584 | 997 | overture | 111 | 15496 | 46 (45) | 19 | 0.935 | 0 | 0 | 0 | 0 | ok |
| 🇳🇿&nbsp;Auckland&nbsp;(CBD) | Oceania | medium | left | 3924 | 1139 | overture | 47 | 15420 | 54 (36) | 54 | 0.836 | 0 | 0 | 0 | 0 | ok |
| 🇳🇨&nbsp;Nouméa | Oceania | small | right | 1782 | 2465 | overture | 67 | 18542 | – | 12 | 0.992 | 0 | 0 | 0 | 0 | ok |
| 🇵🇬&nbsp;Port&nbsp;Moresby&nbsp;(Town) | Oceania | medium | left | 414 | 430 | overture | 158 | 13262 | 1 (0) | 14 | 0.992 | 0 | 0 | 0 | 0 | ok |
| 🇫🇯&nbsp;Suva | Oceania | small | left | 742 | 1431 | overture | 69 | 21237 | – | 3 | 0.993 | 0 | 0 | 0 | 0 | ok |

All 31 maps load and drive with their scenery. "Scenery meshes" counts the placements on the whole map (only
those near the car are loaded at a time); "Relief" is the terrain's height range within the box; "Bus lines"
counts the OSM line numbers matched onto the map and, in brackets, those with a GTFS timetable (Nouméa's three
lines have no numbers; see [Public transport](#public-transport)). "SUMO vehicles shown"
counts the SUMO vehicles that came within the level-of-detail radius of the ego during the 40 s (demand starts at
the map edges, so the first 40 s are sparse). "Stuck" and "Put back on lane" are autopilot recoveries (it follows
random lanes). The real-time factor is 0.70-0.99 (median 0.94): 21 maps run at 0.90 or faster and 27 at 0.80 or faster.
The slowest are New York (0.70), Eindhoven (0.74; without the busy cities' switches), Bogotá (0.75) and
Taipei (0.78). New York is held back by its pedestrians: two further 40 s trials ran at 0.58 and 0.70 with the
crowds (CARLA tick 15-19 ms) and one at 0.99 without them (`living_city.crowd: false`; 3 ms). No other job used
the GPU much during these trials. `traffic.fit_signals` and `traffic.bike_room` ([Traffic](#traffic)) left out cars that
the junctions cannot pass; before they existed (2026-12-25), the maps ran at 0.44-0.99 (median 0.90), with New York at
0.45 and Eindhoven at 0.44. On 2026-11-14,
with less scenery and traffic and on lin4080, the 19 maps then ran at 0.98-0.995; see [Performance](#performance).

**The 20 maps added on 2026-12-28**, tested the same day in the same way:

| Map | Continent | Size | Traffic | Lane links | Buildings | Building heights | Relief (m) | Scenery meshes | Bus lines (with timetable) | SUMO vehicles shown | Real-time factor | Left road | Stuck | Put back on lane | Collisions | Result |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 🇬🇭&nbsp;Accra&nbsp;(Makola) | Africa | medium | right | 1104 | 3477 | overture | 32 | 9054 | 46 (0) | 14 | 0.859 | 0 | 0 | 0 | 0 | ok |
| 🇪🇹&nbsp;Addis&nbsp;Ababa&nbsp;(Piassa) | Africa | large | right | 2276 | 4930 | overture | 103 | 19622 | 94 (53) | 17 | 0.873 | 0 | 0 | 0 | 0 | ok |
| 🇲🇦&nbsp;Casablanca&nbsp;(Centre) | Africa | large | right | 2947 | 1693 | overture | 40 | 7266 | 19 (0) | 7 | 0.822 | 0 | 0 | 0 | 0 | ok |
| 🇳🇦&nbsp;Windhoek | Africa | medium | left | 1765 | 1943 | overture | 72 | 17227 | 7 (0) | 43 | 0.707 | 0 | 0 | 0 | 0 | ok |
| 🇹🇿&nbsp;Dar&nbsp;es&nbsp;Salaam&nbsp;(Kariakoo) | Africa | large | left | 6831 | 3797 | overture | 20 | 11045 | 37 (0) | 15 | 0.779 | 0 | 0 | 0 | 0 | ok |
| 🇧🇩&nbsp;Dhaka&nbsp;(Motijheel) | Asia | large | left | 4352 | 2671 | overture | 31 | 9080 | 1 (0) | 17 | 0.805 | 0 | 0 | 0 | 0 | ok |
| 🇳🇵&nbsp;Kathmandu&nbsp;(Ratna&nbsp;Park) | Asia | medium | left | 1907 | 8079 | overture | 38 | 14671 | 9 (0) | 26 | 0.835 | 0 | 0 | 0 | 0 | ok |
| 🇦🇪&nbsp;Dubai&nbsp;(Deira) | Asia | large | right | 1662 | 842 | overture | 40 | 5147 | 6 (0) | 12 | 0.918 | 0 | 0 | 0 | 0 | ok |
| 🇸🇬&nbsp;Singapore&nbsp;(Downtown&nbsp;Core) | Asia | large | left | 2755 | 2113 | overture | 122 | 17115 | 76 (76) | 43 | 0.835 | 0 | 0 | 0 | 0 | ok |
| 🇻🇳&nbsp;Hanoi&nbsp;(Hoàn&nbsp;Kiếm) | Asia | large | right | 2989 | 9709 | overture | 31 | 24321 | 35 (0) | 23 | 0.666 | 0 | 0 | 0 | 0 | ok |
| 🇹🇭&nbsp;Bangkok&nbsp;(Silom) | Asia | large | left | 1840 | 3212 | overture | 50 | 12349 | 47 (5) | 2 | 0.899 | 0 | 0 | 0 | 0 | ok |
| 🇵🇱&nbsp;Warsaw&nbsp;(Śródmieście) | Europe | medium | right | 1972 | 1069 | overture | 18 | 14612 | 59 (53) | 8 | 0.791 | 0 | 0 | 0 | 0 | ok |
| 🇷🇴&nbsp;Bucharest&nbsp;(University&nbsp;Square) | Europe | medium | right | 2647 | 1878 | overture | 21 | 9807 | 25 (23) | 24 | 0.865 | 0 | 0 | 0 | 0 | ok |
| 🇪🇪&nbsp;Tallinn&nbsp;(Old&nbsp;Town) | Europe | medium | right | 1759 | 1560 | overture | 53 | 16213 | 85 (30) | 44 | 0.889 | 0 | 0 | 0 | 0 | ok |
| 🇧🇦&nbsp;Sarajevo | Europe | small | right | 1714 | 3010 | overture | 113 | 20532 | 11 (0) | 9 | 0.877 | 0 | 0 | 0 | 0 | ok |
| 🇵🇦&nbsp;Panama&nbsp;City&nbsp;(Bella&nbsp;Vista) | North America | medium | right | 1376 | 1681 | overture | 67 | 15834 | 5 (0) | 5 | 0.88 | 0 | 0 | 0 | 0 | ok |
| 🇨🇺&nbsp;Havana&nbsp;(Centro) | North America | medium | right | 4024 | 3415 | overture | 32 | 11487 | 30 (0) | 26 | 0.627 | 0 | 0 | 0 | 0 | ok |
| 🇵🇪&nbsp;Lima&nbsp;(Centre) | South America | large | right | 2400 | 2627 | overture | 42 | 8678 | 95 (0) | 36 | 0.872 | 0 | 0 | 0 | 0 | ok |
| 🇧🇴&nbsp;La&nbsp;Paz&nbsp;(San&nbsp;Francisco) | South America | medium | right | 2382 | 5447 | overture | 162 | 19207 | 64 (0) | 27 | 0.836 | 0 | 0 | 0 | 0 | ok |
| 🇼🇸&nbsp;Apia | Oceania | small | left | 1031 | 1131 | overture | 52 | 14372 | – | 14 | 0.876 | 1 | 0 | 0 | 0 | ok |

All 20 load and drive with their scenery, without collisions, stuck cars or hand edits. The autopilot left the road once, in Apia.
The real-time factor is 0.63-0.92 (median 0.85). It is not comparable with the first table: other jobs used the machine's processor and
graphics card, CARLA ran on the software Vulkan driver, and the busy cities' switches were not yet set (Havana, the slowest,
has them now).

</details>

## Real-world scenery, terrain and weather

CARLA builds only the roads of an OpenDRIVE map. Coupled CARLA fills every map with CARLA's own meshes, placed
from real-world data that free services give without an account or key, and runs a trial at the weather and
sun of a real place and time. Everything is fetched once at map build time and cached in `maps/<name>/real/`;
`meta.json` lists the sources a map was built from.

| | |
|---|---|
| ![Eindhoven: station square from above, 3DBAG buildings, OSM trees, lamps and bus shelters](docs/img/scenery_eindhoven_centre_station.jpg) | ![Lyon: Bellecour and the Fourvière hill, BD TOPO heights and real terrain](docs/img/scenery_lyon_bellecour.jpg) |
| 🇳🇱&nbsp;Eindhoven centre, 13 November 14:30 with that hour's weather: 3DBAG heights, 1,827 OSM street trees, lamps, bus shelters | 🇫🇷&nbsp;Lyon: Place Bellecour, the Saône and the Fourvière hill (135 m of relief), IGN BD TOPO heights |
| ![Eindhoven at street level](docs/img/scenery_eindhoven_centre_street.jpg) | ![Kigali on its hills](docs/img/scenery_kigali_centre.jpg) |
| 🇳🇱&nbsp;Eindhoven at street level, sun where it stood at 14:30 | 🇷🇼&nbsp;Kigali: 188 m of relief, Overture (ML) footprints, OSM tree rows |
| ![Tokyo Shibuya](docs/img/scenery_tokyo_shibuya.jpg) | ![New York Midtown](docs/img/scenery_new_york_midtown_midtown.jpg) |
| 🇯🇵&nbsp;Tokyo Shibuya: left-hand traffic and Toei buses at the crossing, PLATEAU heights | 🇺🇸&nbsp;New York Midtown with NYC Open Data roof heights |

<details><summary><b>Data sources, settings and the sun of a new map</b></summary>

| What | Source (free, no key) | Used for |
|---|---|---|
| Roads, lanes, speed limits, signals | OpenStreetMap via Overpass | OpenDRIVE and SUMO net (as before) |
| Terrain | [AHN4](https://www.ahn.nl) 0.5 m DTM via PDOK (Netherlands); [AWS Terrain Tiles](https://registry.opendata.aws/terrain-tiles/) (worldwide: SRTM, USGS 3DEP, national lidar) | road heights in the OpenDRIVE and the SUMO net, ground, building and tree bases |
| Building footprints | [Overture Maps](https://overturemaps.org) (OSM, Microsoft and Google ML buildings, Esri), GeoParquet on S3 read with DuckDB | building stand-ins, the trial viewer |
| Building heights | [3DBAG](https://3dbag.nl) (Netherlands, lidar), [IGN BD TOPO](https://geoservices.ign.fr/bdtopo) (France), [NYC Open Data](https://data.cityofnewyork.us) (New York City), [MLIT PLATEAU](https://www.mlit.go.jp/plateau/) (Japan, via Pacific Spatial Solutions' GeoParquet on Source Cooperative); else Overture/OSM heights and floors; else a height by building kind | the height of each stand-in |
| Trees | OSM `natural=tree` with genus, species, leaf type and height; `tree_row`; parks, gardens, woods | a matching CARLA tree (plane, lime, oak, pine, palm, ...) at the mapped size; planting at a density per kind of green |
| Street furniture | OSM lamps, benches, bins, bus shelters, bollards, post boxes, bicycle racks, hydrants, fountains, ad columns, cabinets, flagpoles | the matching prop at the mapped spot, parallel to the road; moved up to 1.5 m to the nearest free spot where the mapped one falls on a lane (Lyon: 268 more pieces) |
| Road signs | OSM `highway=stop/give_way`, `traffic_sign` (NL, DE, FR, US codes; speed limits) | a sign on a post at the edge of the lane it governs, facing its traffic |
| Ground cover | OSM landuse, leisure, natural, water | grass, water or paving tiles |
| Ground cover (NL) | [BGT](https://www.pdok.nl/introductie/-/article/basisregistratie-grootschalige-topografie-bgt-) via PDOK's OGC API (CC0) | what covers the ground beside the roads: grass, bricks or tiles, asphalt or concrete, gravel or sand, water; mixed 40 m tiles split in four |
| Street furniture (NL) | BGT plus objects (IMGeo, from the municipalities) | benches, bicycle racks, bins, waste containers, bollards, cabinets, parking meters, boards, play equipment, and lamps and trees where the city has no register; they replace OSM objects of the same kind within 3-8 m |
| Road signs (NL) | [NDW Verkeersborden](https://docs.ndw.nu/en/data-uitwisseling/interface-beschrijvingen/verkeersborden-api/), the national traffic sign register (CC0); sign faces: the RVV drawings on [Wikimedia Commons](https://commons.wikimedia.org/wiki/Category:Diagrams_of_road_signs_of_the_Netherlands) (public domain / CC0, 13 CC BY-SA 4.0) | every official sign at its position, facing the traffic it governs, plates stacked on posts: CARLA's own stop, give-way and no-entry meshes; on CARLA 1.0 every other sign with its Dutch face on a plate of its shape (248 designs; Eindhoven: 779 of 955 plates), else a blank plate; OSM signs of the same kind within 8 m are dropped |
| Shared bikes and scooters | [GBFS](https://gbfs.org) feeds from [MobilityData's systems catalogue](https://github.com/MobilityData/gbfs/blob/master/systems.csv) (CC BY 3.0), TfL BikePoint, Taipei's YouBike | the bikes at each dock and free-floating bikes, scooters and mopeds where they stand (CARLA 1.0's e-bike and scooter meshes); a trial at `time: now` takes a fresh snapshot (9 maps have a system) |
| Tree heights | [Meta/WRI 1 m canopy height map](https://registry.opendata.aws/dataforgood-fb-forests/) (Tolan et al. 2024) | the size of trees without a mapped height (OSM nodes and rows, park planting), corrected against Eindhoven's register |
| City registers | Eindhoven's open data ([bomen](https://data.eindhoven.nl/explore/dataset/bomen/): 127,911 trees with species and height class; [openbare verlichting](https://data.eindhoven.nl/explore/dataset/data-openbare-verlichting/): 58,507 lights with mast, arm, lamp, wattage and lumens); NYC's [2015 Street Tree Census](https://data.cityofnewyork.us/d/uvpi-gqnh); opt-in ([tree registers](#real-world-scenery-terrain-and-weather)): Amsterdam ([Bomenbestand](https://api.data.amsterdam.nl/v1/bomen/), data.amsterdam.nl terms), New York ([Forestry Tree Points](https://data.cityofnewyork.us/d/hn5i-inap), NYC Open Data terms), Helsinki ([Puurekisteri](https://hri.fi/data/en_GB/dataset/helsingin-kaupungin-puurekisteri), CC BY 4.0), Lyon ([arbres d'alignement](https://data.grandlyon.com/), Licence Ouverte 2.0), Tokyo ([街路樹](https://www.opendata.metro.tokyo.lg.jp/), CC BY 4.0) | every public tree and street light where the city lists them (OSM trees within 3 m of one are dropped; register lamps replace OSM and guessed ones; lights on walls, under canopies, on span wires or in the paving get no pole; [night lights](#night-and-rain)) |
| Weather | [Open-Meteo](https://open-meteo.com) forecast and ERA5 archive (back to 1940) | clouds, rain, wet roads, wind and fog of that hour |
| Sun | computed (NOAA solar position) | the sun's altitude and direction for the place and local time; headlights on after dark ([night and rain](#night-and-rain)) |

```yaml
map:
  elevation: true            # real terrain on the roads (default)
  scenery: {buildings: true, trees: true, furniture: true, signs: true, guess_lamps: true, ground: true}
simulation:
  weather: real              # Open-Meteo's weather for the map's place and the time below
  time: "2026-11-13 16:55"   # local time at the place ("HH:MM" today, or "now"); without weather: real only the sun
  scenery: {radius_m: 400}   # scenery cells within this distance of the participants (0: all at once)
```

```bash
python -m coupledcarla.mapbuild experiments/cities/lyon.yaml --force     # roads with terrain, then scenery
python -m coupledcarla.mapbuild experiments/cities/lyon.yaml --scenery   # redo only the scenery (seconds)
```

**The sun of a new map.** Without `simulation.time` a preset weather (default `CloudyNoon`) has the same sun
everywhere. The map maker therefore writes `simulation.time` for each new map (and twin): a working day in late spring
(the third Tuesday of May north of the equator, of November south of it, the latest one already past), in the
afternoon, when the sun is at two thirds of that day's highest altitude (at least 10°), as a round five minutes on the
place's clock (`coupledcarla/daylight.py`). Not the day the map happens to be made on, because the time also sets the
traffic, the timetables, the parked cars, the leaves and the clothes: a map made on a Sunday in December would get
Sunday traffic and bare trees. Examples for maps made in December 2026: Eindhoven (51.44° N, 5.47° E) gets
`time: "2026-05-19 17:00"`, the sun 39° up at azimuth 251° (west-south-west); Helsinki `2026-05-19 17:05`, 33° up;
Kigali `2026-11-17 14:15`, 49° up. A day on which the sun stays at or below 10° (which no late-spring day is where
people live) falls back to the last equinox. Sky and rain stay the preset's. For another season or hour change the
time in the file; for live weather and the time of now set `weather: real` and `time: "now"`. Experiment files
without `time` run as before (the preset's sun). The time zone is the built-in table's, else Open-Meteo's; offline and
outside the table it is solar time, and the file says so.

</details>

<details><summary><b>How everything is placed: terrain, buildings, ground, trees, weather</b></summary>

How it is placed (`coupledcarla/scenery.py`, `coupledcarla/realworld.py`):

- **Terrain.** Every road node of the OSM extract gets its ground height before netconvert (`--osm.elevation`),
  relative to the lowest point of the box, so the OpenDRIVE, the SUMO net and CARLA's road meshes climb and
  fall as the streets do (Kigali: 187 m of relief in the box, Lyon 135 m). Bridges and tunnels keep a straight
  grade between their ends instead of following the river or the hill, and bridges over roads are raised by
  their OSM layer. SUMO vehicles, walkers and the drawn traffic lights all take their height from the road.
- **Buildings.** Each footprint is split into rectangles until they cover it well; each rectangle gets the
  CARLA building whose proportions, height and kind (house, apartment block, commercial, tower, industrial,
  church) fit best (a known roof shape, 3DBAG's or OSM's `roof:shape`, picks pitched or flat-roofed
  kinds; church meshes only where the data says church), turned to the footprint, scaled (0.6 to 1.5) and repeated along long blocks, standing on
  the terrain. Positions, footprints and heights are the real ones; the facades are CARLA's (mostly North
  American towns). Exact geometry and textures are the job of the UE 5.8 digital twin (phase 3).
- **Dutch ground (BGT).** In the Netherlands each ground tile takes the kind of surface that covers most of it
  beside the roads, from the BGT: grass, bricks or tiles (CARLA's sidewalk paving: the 0.9.16 catalogue has no
  brick ground mesh), asphalt or concrete, gravel or sand, water. Tiles with mixed ground are split into four 20 m
  tiles. In central Eindhoven 582 of 2,538 tiles changed kind, and 1,654 pieces of BGT street furniture joined
  OSM's 480, replacing 237 OSM objects. The first build fetches the BGT in about 25 s and caches it in
  `real/bgt.json`; later scenery builds take 4.4 s instead of 3.4 s. `map.scenery.bgt: false` turns it off.
- **Ground tiles meet.** Each ground tile is tilted to the heights at its corners, which its neighbours share:
  the terrain at the corners of the 40 m grid (20 m on hilly maps), sunk 15 cm under any road within a tile's
  width (rising back at 10 % beyond), and bilinear between them for smaller tiles. Tiles tilted from their own
  centre and lowered whole under the lowest road on them met with steps and wedge-shaped gaps, through which the
  slab under the map showed as dark or grey holes in the lawn (eindhoven_rush_hour, 2026-12-12). Steps between
  land tiles outside the roads, over 10 / 30 / 50 cm, km before -> after: central Eindhoven 124 / 56 / 32 ->
  22 / 4.4 / 1.1 (tiles lowered whole 1,464 -> 82, split 477 -> 10; 3,310 land tiles instead of 4,711), Hoek van
  Holland 48 / 24 / 14 -> 14 / 4.5 / 2.1, Münster 49 / 6.3 / 1.8 -> 20 / 2.5 / 0.6, Chernihiv 148 / 75 / 33 ->
  70 / 18 / 4.5, Salamanca 127 / 60 / 29 -> 67 / 24 / 9.8, Lyon 120 / 53 / 35 -> 70 / 24 / 14, Tokyo Shibuya
  267 / 126 / 69 -> 149 / 50 / 20, Kigali 193 / 66 / 31 -> 129 / 39 / 17 (on hills what is left is the
  tiles' twist). A road in a cutting or on a tunnel ramp now lies in a slope of ground tiles instead of a pit of 10 m
  tiles with open walls up to 3 m high (beside Eindhoven station).
- **Tree sizes.** Where OSM gives no height, a tree takes its size from Meta and WRI's 1 m canopy height map at
  its spot, read from AWS open data (only the needed rows, by HTTP range requests; cached in `real/canopy.npz`).
  The map reads urban trees about 6.5 m low and misses most under 8 m, so its values are corrected with a line
  fitted to Eindhoven's tree register (6 m + 1.1 x canopy, r = 0.34: a rough guide, unproven outside Europe).
  Where it sees no tree, the size stays a guess. `map.scenery.canopy: false` turns it off.
- **Fewer cloned trees.** A row of one family and height used to take one mesh at one size. Each tree now takes, by a
  hash of its id, one of the family's meshes whose height is within 20 % of the best fit (scaled to the tree's height),
  one that no placed tree within 15 m shows where there is one. Mapped and register heights vary by 3 %, default and
  canopy-map heights by 12 %; families are not mixed, and a tree row stays one species. Two measures
  (`python tools/tree_check.py --clones maps/X` prints the first): the share of trees with another within 15 m of the
  same mesh, a size within 5 % and a turn within 15 degrees, and the share whose nearest neighbour within 15 m shows the
  same mesh at any size. On two twins' real data, scenery rebuilt with the code before and after (CARLA 1.0's meshes,
  as a trial shows them): Plaza Mayor in Salamanca (1,970 trees) 1.7 -> 0.8 % and 21 -> 9 %; Delft's centre (3,166
  trees) 0.6 -> 0.5 % and 20 -> 16 %. On synthetic rows of one family the first measure falls from 10-16 % to 0-1.3 %.
  What stays is the size of CARLA 1.0's tree set: 11 meshes carry all of Delft's trees and one maple 29 % of them, and
  the full-crowned stand-ins for thin maples and oaks are two meshes, so more variety needs more tree meshes, not
  another rule. A map built before needs `--scenery` again.
- **Tree registers (opt-in, off by default).** `map.scenery.tree_registers: true` re-plants a map's trees from
  the city's full tree register: Eindhoven, Amsterdam, New York (Forestry Tree Points), Helsinki, Lyon and Tokyo's
  metropolitan street trees, one entry each in `coupledcarla/treeregisters.py` (`REGISTERS`: box, protocol, field
  names, licence; a new city is one more entry; `python -m tools.tree_registers list` prints the table). A register
  tree's height is the measured one, else its height class, else one from its trunk diameter (per-genus fit on Lyon's
  103,124 measured trees), else from its planting year; its crown width is measured or from the genus's crown/height
  ratio. OSM trees within 3 m of a register tree (5 m with the same or no genus) are dropped, tree rows skip points
  within 5 m of one, and green areas whose register trees already give half the fill's planting get no fill.
  `python -m tools.tree_registers fetch maps/X` caches the registers in `real/tree_registers.json`; with the option
  set, the `trees` scenery feature re-plants the map at its next trial (backup `scenery.json.before-trees`).
  `python -m tools.tree_registers audit maps/X` counts trees per source and checks them against the canopy map.
  Without the option a map is planted as before (`realworld.MUNICIPAL`'s trees replace OSM's within 3 m).
  Why it is off (rounds r77t-r77w against r76b, trees77, December 2026): the register positions are right (93-94 %
  of trunks under AHN vegetation; register trees within 1 m of their record: Eindhoven centre 81.6 % -> 82.0 %,
  TU/e 76.1 % -> 79.5 %), but the renders scored lower against the street photos: the final variant (r77w) was
  level on Eindhoven's tuning photos (-0.0020 [-0.0049, +0.0009]) and lower on the TU/e set (-0.0055 [-0.0102,
  -0.0010]) and on Eindhoven's held-out photos (-0.0072 [-0.0145, -0.0011]; held-out street -0.0072), with the
  SigLIP measure neutral. Choosing the mesh by the register's crown width (`scenery.CROWN_WEIGHT`, off) chose
  narrower meshes and cost vegetation (0.141 -> 0.130 of the image, photos 0.176). Shibuya gains 83 street trees from
  Tokyo's register (level score). Salamanca has no open register. What moved in the re-plant
  (offline, TU/e): the register trees themselves moved little (median 0.4-0.6 m), but each got a new mesh variant
  and turn (its node id changed, and the id seeds both: 55 % other meshes, all turns), the park and wood fill drew its
  jitter from one random stream, so a park left to the register moved every later park's trees (median 2.6 m, 64 %
  more than 2 m), and the canopy-map trees then filled other gaps (17 % moved more than 2 m). The TU/e views whose
  change was mostly canopy or fill trees carry about 80 % of its drop; Eindhoven's held-out drop sits in views of
  re-rolled register trees. A next try should keep the old ids' look and give each park its own seed.
- **Trees nobody maps.** Registers and OSM list public trees; gardens, courtyards and private ground hold many more.
  In central Eindhoven only 44.7 % of the canopy map's cover over 3 m outside buildings had a placed tree within 5 m
  (street-photo comparisons found "missing trees" at 221-307 of 350 spots). The canopy map's crowns (the tallest
  pixel of each 5 m square over 3 m) now get a tree where none stands within 6 m (`map.scenery.canopy_trees`,
  `canopy_tree_gap_m`), sized by the same calibration; over 18 m an oak, beech or ash, under 10 m a small maple or
  sassafras, between the place's usual mix. Eindhoven centre on 0.9.16: 2,511 trees added (6,062 -> 8,573), cover
  44.7 % -> 82.9 %; the twin's scenery with CARLA 1.0's meshes: 2,467 added (5,883 -> 8,350), 43.1 % -> 80.6 %. Cost
  on a headless 0.9.16 trial (90 s, two runs each): 4,510 -> 5,176 meshes within 400 m, 12.1 -> 13.4 ms per tick in
  the bridge's sync, real-time factor 1.47 -> 1.34. In parks without OSM planting (the Dommel valley north of the
  station) the canopy now makes a wood where there was lawn; a tree may stand on a park path (paths are not lanes).
- **Nothing on the lanes.** Every placement is checked against CARLA's map: nothing stands on a lane that is
  driven, ridden, parked or walked; a building that would reach into one is shrunk or dropped.
- **Ground.** 40 m tiles (20 m on maps with more than 40 m of relief), tilted to the terrain and kept under
  the road surface: grass in parks and green landuse, water on rivers and lakes, paving elsewhere.
- **Streaming.** CARLA sends every actor's state to every client on every tick, so the scenery is spawned in
  100 m cells within `radius_m` of the participants and removed behind them, as the SUMO traffic is;
  buildings taller than 40 m stay loaded as the skyline. About 2,000-2,700 meshes are loaded at a time. With
  the spectator parked and the optimised building meshes they cost little: Stellenbosch ran at 0.97 of real
  time with them and 0.99 without ([Performance](#performance)).
- **Weather.** On CARLA 1.0 the cloudiness follows the sunlight that got through that hour (`simulation.clouds:
  auto`, "light"), from the beam share b = Open-Meteo's direct radiation / the clear-sky direct sunlight at that
  sun height: cloudiness falls from 80 at b = 0.1 to 0 in full sun, as CARLA 1.0 dims its sun with cloudiness, and
  CARLA's white overcast deck (80 to 100) closes only below b = 0.1. Under 0.1 the street photos were overcast; between
  0.1 and 0.2 almost half had a blue sky, as an hourly modelled value cannot tell a sunny spell from a grey one
  (round r77l2). Cloud cover says
  little about the light: ERA5's cover counts thin high cloud (an Eindhoven June noon at 80-99 % cover had full
  sunshine and 683 W/m2 direct). On CARLA 0.9.x, or for an hour without radiation, cloud cover 0 to 100 % maps
  to CARLA cloudiness 0 to 60 (`simulation.clouds: cover`; higher values turn the sky of an
  OpenDRIVE world dark grey to black: sky brightness 66, 18 and 1 of 255 at 60, 80 and 90); rain 1 mm/h to
  precipitation 20; rain over the last three hours to puddles and wet roads; wind 1 km/h to intensity 2;
  visibility under 10 km to fog. CARLA's sun azimuth is the direction the light travels (compass + 90°,
  checked with a pole's shadow). Each trial writes what it applied to `weather.json`.

</details>

<details><summary><b>Numbers of four test maps, and street lamps where the map has few</b></summary>

Built from these sources (the test maps of central Eindhoven, Lyon, Kigali and New York):

| Map | Buildings (heights from) | Trees (OSM street trees) | Lamps (OSM) | Furniture | Signs | Relief |
|---|---|---|---|---|---|---|
| 🇳🇱&nbsp;Eindhoven centre | 3,654 (3DBAG lidar) | 4,091 (1,827) | 1,079 (101) | 480 | 24 | 11 m (AHN) |
| 🇫🇷&nbsp;Lyon (Bellecour) | 2,675 (IGN BD TOPO) | 5,548 (1,268) | 500 | 2,097 | 38 | 135 m |
| 🇷🇼&nbsp;Kigali | 3,027 (Overture, ML footprints) | 1,449 (401) | 1,247 (26) | 4 | 0 | 187 m |
| 🇺🇸&nbsp;New York (Midtown) | 1,406 (NYC Open Data) | 801 (719) | 1,153 (103) | 339 | 2 | 14 m |

Where OSM maps few street lamps, lamps line the roads every 32 m (on by default, `guess_lamps`). The lamp
meshes give no light at night on CARLA 0.9.16, which cannot add lights at run time ([night and rain](#night-and-rain)).

</details>

<details><summary><b>Seasons and street lamps at night</b></summary>

**Seasons.** With `simulation.time` set, deciduous trees follow the date at the place (`coupledcarla/season.py`):
in leaf, in autumn colour (a growing share take CARLA's autumn sugar maple and red Japanese maples) or bare. A bare
tree uses CARLA's leafless meshes (its maples and oaks v6, and 1.0's white ash `_B`) at the tree's own height; for
other families it is the same kind at half size (`simulation.scenery.bare: small`, or `drop`, `keep`). Those
leafless meshes are never used for trees in leaf: before, 22 % of the Eindhoven twin's trees stood bare in summer.
A mapped tree that falls on a lane moves up to 1.5 m to a free spot instead of being dropped, and on a baked level
street trees may stand in parking lanes (the tree pits between the bays). In the Eindhoven twin 2,867 of the
register's 3,071 trees are placed now, up from 2,452. The dates come from latitude: leaf-out on 23 April and leaf fall on 1 November at 50°, later and earlier
towards the poles, half a year apart in the south, none within 25° of the equator (latitude alone misses continental
climates: Burlington leafs out about four weeks early). Evergreen genera and species stay as they are. `leaves:
modis` uses MODIS MCD12Q2 dates (keyless) where they agree with the model; in city centres they mostly measure
lawns. CARLA cannot show snow; Open-Meteo's snow depth is logged.

**Street lamps at night (CARLA 1.0).** A small content pack (`coupledcarla/data/carla_packs`) puts CARLA's
street-light blueprints in the blueprint library (Coupled CARLA adds `-carla-packs=` when it starts the server);
at night the scenery lamps within `lights_radius_m` (200 m) of a participant are spawned as those blueprints and
the server lights them when the sun sets. Headless: 225 lit lamps add 0.2 ms per tick, 781 add 0.7 ms (the cost to
rendering is not measured). CARLA 1.0's OpenDRIVE worlds also bring generic lamps of their own along every road.
The lamps are spawned where they stand: the blueprints' root mesh is Static, so CARLA cannot move them after the
spawn (spawned 100 m up and moved down, they stayed up there with their lights and the street stayed dark). Each
gives 27,000 lm with a 70 m reach (CARLA's light defaults). On the packaged server at the twin, 198 lamps light up
at night, and a lamp lit in front of the camera makes the lower half of the picture 8.8 times brighter.
`tools/lamp_check.py` checks this on a running server: it spawns lamps at night, prints the light manager's view of
each and saves camera frames with the street lights off and on.

</details>

<details><summary><b>Camera image quality and the demo-video cameras</b></summary>

**Camera image quality.** Cameras that save frames (`--frames-every`, stations' frames, film cameras,
`tools/scenery_shots.py`) follow `simulation.capture` (`coupledcarla/look.py`): rendered at 2x and downscaled, no
motion blur or lens flare, bloom 0.3, and on CARLA 0.9.x a manual exposure from the sun's altitude and the cloudiness
(EV 11 at a clear noon, 6.2 at night), rendered at 10 Hz so anti-aliasing has history. Measured in Eindhoven: about
twice the sharpness, a grey road instead of a white one, readable dusk. Three headless stations: real-time factor
0.94 → 0.82; set `capture: false` or `supersample: 1` for timing-critical runs. `python tools/look_check.py` measures
camera variants; `python -m coupledcarla.look FRAMES` and the shot tools reject empty worlds (with a
semantic-segmentation camera: too little building, tree, pole, vehicle or water in view) and dark, blown-out or
glaring frames. CARLA labels a mesh by its folder (`/Game/Carla/Static/<Label>/`), so on CARLA 1.0 coupled-carla's own
meshes (`/Game/CoupledCarla/...`: Dutch street furniture and signs, regional props, ships) and, on win5090's build, the
spawned trees come out unlabelled; there unlabelled pixels count as scenery (2026-12-02: the dike shot of the ships
clip, 35 % unlabelled trees and lamps, was rejected as an empty world). Each film camera writes the shares of the
labels it saw to `film.json` (`semantic_tags`). On CARLA 0.9.16 the roads generated from OpenDRIVE stay plain grey: their meshes cannot be reached by the
texture API. SUMO's traffic lights show as signal heads on kerb poles (CARLA's own pole and backboard meshes), one
per approach, with the lit lamp in SUMO's colour (`simulation.traffic_lights.style: head`; `marker` for the old
glowing points). On CARLA 1.0 use the `CoupledClean` post-process profile (`coupledcarla/data/postprocess`).

**Demo-video cameras on CARLA 1.0 (2026-11-28).** CARLA 1.0's RGB camera has no lens attributes; its look is the
post-process profile. Until now the film cameras (`film.py`) always asked for CARLA's `Dashcam`, whatever the clip
set: colour fringes 0.8 that smear every edge away from the centre, film grain, a 0.7 vignette, bloom 1.2 and a
6000 K white balance that turns the picture blue (twin_salamanca.mp4: the soft bench, trunk and facades at the edge
of the frame). The film camera now takes the clip's profile (`film.camera_profile`, else `film.capture.profile`,
else the trial's `simulation.capture.profile` / `simulation.camera_profile`, so the twin clips' `CoupledReal`
applies) and swaps a stock profile with lens effects (`Dashcam`, `LegacyCCD`, `WideHDR8MP`, `GoPro`) for
`CoupledClean` unless `film.camera_profile` names it on purpose (`look.film_profile`). Our profiles override fringe,
grain, vignette, motion blur and the scene tint to neutral, so a level's own post-process volume cannot add them
back; the server needs them installed (`tools/install_profiles.py`). What was measured on the 24 Nov Salamanca clip:
the encode is not the blur (1080p, CRF 20, 11.9 Mb/s: a kept frame against its encoded frame 37 dB PSNR, the same
sharpness); the lawn was the aerial photo itself (12 cm per texel, now a grass material: carla-digitaltwins
`twinmodel/export/lawn.py`), and the lawn's texels looked 3-4 times coarser still at 5-10 m, so the texture streaming
of the twin's ground is suspected too: render servers for clips may raise `r.Streaming.PoolSize` (4000 MB in CARLA
1.0's DefaultEngine.ini; `r.Streaming.PoolSize 12000` and `r.MaxAnisotropy 16` on a 32 GB card, capped by
`r.Streaming.LimitPoolSizeToVRAM`; an editor server reads them from `-ExecCmds`, a package only over its RPC port:
`compat.console(host, port, "r.Streaming.PoolSize 12000")`).

</details>

<details><summary><b>Placement audit</b></summary>

**Placement audit.** `python tools/placement_audit.py <experiment> --port <p> [--radius 300] [--frames 12]` checks
placement on a running server: it spawns the map's scenery, parked stalls and SUMO's signal heads around a point and
flags objects that float or are sunk (box bottom against the ground under it), tilted, duplicated, standing on a lane
or in a junction, inside a building, parked cars in each other, and signs facing away from their traffic; rays down
onto every driving lane find what stands on the road, and it measures how far the ground falls beside the roads.
Output: counts per kind and problem, the worst examples and camera frames in `logs/placement_audit/<map>/`. Within
300 m of the centre it found and the fixes removed, in Eindhoven: 168 of CARLA's own traffic lights hanging at 5 m
(0 left), 45 duplicate signal heads (0), 867 floating objects (20), 35 signs, lamps or poles on a lane or in a
junction (7); New York and Tokyo alike.

</details>

#### Street furniture that looks like the place (CARLA 1.0)

With the CoupledCarla content on the server, the scenery uses a country's own props instead of CARLA's generic ones: in
the Netherlands lamp posts by the street-light register's mast type and height, benches, bins, bollards, bike stands and
red cycle paths. Pavements get kerbs and reach the buildings in built-up areas, and streets get life: parked bikes,
litter, puddles when the road is wet. Shop signs and adverts are generated; no real brands are used.

**All details: [docs/street_furniture.md](docs/street_furniture.md)**.

### Road signs and number plates of the place

Every map shows its own country's road signs and every vehicle its country's number plates (Pavlo, 2026-11-28: "traffic
signs are US. make them local, also same for all videos ... make them spanish").

<details><summary><b>Signs, where they stand, number plates and how to check them</b></summary>

- **Signs.** At load a CARLA server spawns a stock sign actor at every stop, give-way and speed-limit signal of the
  level's OpenDRIVE (`traffic.stop`, `traffic.yield`, `traffic.speed_limit.<v>`). Their plates are North American
  (MUTCD): the white "SPEED LIMIT 30" rectangle, the triangle with YIELD on it, the octagon (and CARLA's DO NOT ENTER
  plate). Twin levels leave those signals out of the server's copy of their OpenDRIVE (carla-digitaltwins
  `server_signs.py`, `stage_sidecars.py`); every trial also replaces whatever stock sign the server still spawned
  (`coupledcarla/localsigns.py`, generated maps and the map of any place included): where the design is not the
  country's, the actor is removed and, on CARLA 1.0 with the CoupledCarla sign faces, the same sign stands there in
  the Vienna Convention's design (red speed roundel A1 with the number, the plain give-way triangle B6; the stop
  octagon fits everywhere but Japan). Where no face fits (Japan's 止まれ and 徐行) the sign is left out rather than
  shown in another country's design. The US, its territories and Canada keep CARLA's plates, and so do CARLA's own
  towns (North American). The scenery's OSM and NDW signs follow the same rule (`placement.sign_fits`): CARLA's speed
  and no-entry plates no longer stand in Eindhoven. `simulation.stock_signs`: `auto` (default), `keep`, `remove`.
- **Where they stand.** A sign stands in the strip beside the carriageway it faces, not out in the walking width
  and not on a cycle path: a post more than 1.5 m past the traffic's edge (its lanes, and the cycle paths the
  OpenDRIVE lacks: the Dutch BGT fietspad and the net's bike-only lanes, `cyclepaths.py`) moves straight towards it,
  to the country's kerb clearance past that edge, beyond the cycle path where there is one (NL 0.6 m: the Staatscourant 1997/239 guideline, 0.60-3.60 m from the paved edge, 2.50 m headroom over
  footways; ES 0.5 m in towns, Norma 8.1-IC; JP 0.5 m; US 2 ft, MUTCD Fig. 2A-2), with its plates, and beside another
  moved post of the same traffic rather than on it (`coupledcarla/signkerb.py`; scenery feature `signs_at_kerb`, so
  built maps get it in place before their next trial). Register and OSM positions are where the sign was mapped,
  and the twin's carriageway is not the real one to the metre, so a post can land deep in the pavement of the twin.
  Pavlo's case on twin_eindhoven (an E1 no-parking sign "in the walkway", 2026-12-12) is not one of them: it is the
  NDW spot 0.3 m past the BGT fietspad's outer edge, the real place, and stays. On 16 maps 5,361 of
  21,026 posts stood in the walking width and 512 on a cycle path; 904 and 127 still do (posts more than 12 m
  from their road, or turned across it, which the rule leaves alone). `python tools/signal_placement_audit.py maps/*
  --out DIR` measures, without a server, every pedestrian head (at its crossing's end, facing along it), vehicle
  head (at its stop line, off the lanes), the level's own signals and every sign post (facing its traffic, its side,
  walking width, inside a building, facing a wall, stacked), writes per-map JSON, a Markdown table and sketches of
  the worst ones. Sign facing is reported, not changed: the NDW register gives only N/E/S/W, so about a third of
  Eindhoven's signs are 45-135 deg off their nearest lane (some rightly: they face a side street).
- **Plates.** `coupledcarla/plates.py` sets the vehicle attribute `license_plate` (our CARLA 1.0 server code,
  `unreal/patches/LicensePlates_BodySpots.patch` on top of the plate commit) to the map's country; the server mounts a
  plate of the country's format and real size (`tools/plate_faces.py`, imported by `tools/ue_plates.py` into
  `/Game/CoupledCarla/Plates`). Formats: NL yellow EU plate (XX-999-X ...); ES white EU plate with the blue E band,
  9999 BBB; FI white, black rim, FIN; DE white, D, district code; FR white with the blue bands; CH short front and
  long rear plate with the arms; JP small white plate with green characters (品川 300 あ 12-34); US New York's plate
  (also on CARLA's towns); UA white with the flag band and UA, Chernihiv's CB/IB codes most; RW black on white in front,
  on yellow at the back (RAB 272H). Vehicles whose meshes carry CARLA's plate material get the plate there; CARLA
  1.0's newer vehicles (the large saloon, the compact crossover, the small SUV, the minibus, the large van, ...) have none, so the server finds where
  their body is flat and upright at the usual plate height (rear 52 cm, front 45 cm above the ground) on the centre
  line, front and back, and logs the spot; `tools/plate_spots.py` collects those into
  `coupledcarla/data/plate_spots.json`, which travels with the country (`ES;rear=...;front=...`) to packaged servers
  that cannot read their meshes. CARLA 1.0's electric saloon (`vehicle.tesla.model3`) is a UE 5.8 parts vehicle (an undrawn template rig with the
  body, trunk and bumpers as static meshes), so the server found no triangles and it drove with a blank white plate
  (twin_eindhoven's ego, 2026-11-29): its spots were measured on its Blender master (`Util/VehicleAuthoring/
  TeslaModel3`: rear = its own plate panel 69-84 cm up, tilted 15 deg; front = the flat of the bumper) and are in
  `plate_spots.json`; `unreal/patches/LicensePlates_BodySpots.patch` now also reads a vehicle's drawn static mesh
  parts (and skips an undrawn rig), for the next such vehicle.
- **Check.** `python tools/sign_check.py content <Content dir> --towns` lists per level the stock sign signals an
  editor and a packaged server would turn into actors, the `.xodr` file each reads, and stock sign meshes in the level
  files; `server --levels A,B --replace` does it on a running server. On 2026-11-28 it found why the twin clips showed
  US plates: CARLA's editor server reads the first `*.xodr` of a level's `OpenDrive` folder, and a full backup copy
  kept beside the level's own (`<N>.prebake_signs.xodr`) sorted first (fixed: nothing but the level's copy in that
  folder, and `unreal/patches/OpenDrive_OwnXodrFirst.patch` makes the server prefer `<N>.xodr`).

</details>

## Night and rain

`coupledcarla/nightlights.py` gives the street lamps the light their city lists, drives cars with the lights the Dutch
rules ask for and sends fewer cyclists out in the rain.

<details><summary><b>Lamps, vehicle lights, wet roads and fewer cyclists in rain</b></summary>

**Lamps from the register.** Eindhoven's lighting register lists per light point its mast or bracket, its arm, the
height of the light, the lamp (`SON-T PIA PLUS 150W`, `CorePro LED Urban PLL Mains 13W 830`), its wattage and its
lumens. In the centre (3,129 lights in the map's box) 1,013 are not on a pole of their own: on the walls of the
road tunnels and underpasses (about 350: Kruisstraat, Vestdijk, Boschdijk, Dommel, Elisabeth), in car parks, on facades and
columns, under canopies (the station's), on span wires over shopping streets or set in the paving. Each of them used
to stand as a street lamp on its own pole, rows of them on the streets above the tunnels; now only lamps on masts are
placed (2,343 lamp poles before, 1,816 now). Each placed lamp keeps its colour temperature and flux in `scenery.json` (`lamp_specs`):
the colour from the lamp model's code (LED `830` = 3,000 K, `740` = 4,000 K, `3000K`, `WW`), else from the kind of
lamp (high-pressure sodium 2,000 K, low-pressure sodium 1,800 K, CosmoPolis 2,800 K, ceramic metal halide 3,000 K,
fluorescent and mercury 4,000 K, LED 3,000 K), else the colour word (geel, oranje); the flux from the listed lumens
(median 3,500 lm; 10-90 % 1,800-17,000 lm), else watts times the kind's efficacy, capped at 40,000 lm. In the
centre's lamps: 910 at 3,000 K, 481 sodium at 2,000 K, 347 at 4,000 K, 75 at 2,800 K. OSM lamps with `lamp_type`
(sodium, LED, mercury) and `support` (wall_mounted, suspended, ceiling, ground) are read the same way elsewhere.

On CARLA 1.0 the lit lamps get that colour and flux through the LightManager (`simulation.scenery.lamp_colours`,
`lamp_lumen_scale`, default 1: the real lumens). This needs a fix in CARLA: ue58-dev applies a client's
`set_intensity`/`set_color` to its own record only, not to the light (the lamp blueprints' `UpdateLights` graphs
never reach their light components; only on/off was enforced), so without it every lamp keeps CARLA's 27,000 lm
and warm white. The fix is three lines in `UCarlaLight::SetLightState`:
[`unreal/patches/CarlaLight_SetLightState.patch`](unreal/patches/CarlaLight_SetLightState.patch) (built into the
lin5080 editor since 2026-11-26 and win5090's editor and package since their builds of 2026-11-28 and -30). Lamps under 1,000 lm are sent as 1,000: CARLA reads smaller
street-light values as kilolumens. Why the lamps were dark before: they were spawned 100 m up and moved down, which
a Static root mesh ignores (fixed by spawning them in place, above); CARLA's own fixes in ue58-dev made old
UE4-unit lamps, switched-off light components, light-masking IES profiles and lamp heads that shadowed their own
light render. CARLA 0.9.16 cannot add lights: its lamps stay dark poles, and night there is lit by headlights,
lit shop windows and the sky.

**Vehicle lights** (`simulation.headlights: auto`), after the Dutch traffic rules (RVV 1990): dipped beam at night
and by day when visibility is seriously impaired (art. 32(1)), rear lights whenever the dipped beam is on (art.
32(3)), the rear fog light only in fog or snow under 50 m (art. 34(2)), never for rain. The law gives no number for
seriously impaired; here it is visibility under 1 km (fog) or rain from 2.5 mm/h (the start of moderate rain). Night
is the sun below 3°, as before. This holds for the participants' cars, scripted cars and every SUMO car (before,
SUMO cars at night drove with headlights but dark rear lights: the bridge switched the rear lights only for open
doors). The autopilot driver and scripted cars now light their brake lights while braking (keyboard and wheel did
already; SUMO cars follow SUMO's brake signal). `weather.json` says which lights and why.

**Wet roads and rain.** Rain of the real hour sets CARLA's precipitation (1 mm/h = 20), the rain of the last three hours
its wetness and puddles ([weather](#real-world-scenery-terrain-and-weather) above). CARLA 1.0 also puts rain
on the camera lens and around every camera and makes the roads look wet; 0.9.16 darkens and mirrors wet roads.
Neither CARLA has spray behind vehicles, wipers (no vehicle has a wiper mesh or animation, so the cabin view shows
none; a drawn overlay is not used) or umbrellas (no hand-held umbrella mesh, and walkers cannot hold props through
the API), and its cyclists have no rain gear.

**Fewer cyclists in rain** (`traffic.cycling.weather: auto`). Bike demand (counted or set) is multiplied by the hourly factors of
[Wessel (2020)](https://www.wiwi.uni-muenster.de/ivm/sites/ivm/files/documents/forschung/diskussionspapiere/workingpaper32v2.pdf) from 188 German counting stations: drizzle under 0.5 mm/h 0.85, 0.5-1 mm/h 0.82, 1-2 mm/h
0.77, 2-5 mm/h 0.74, 5 mm/h and more 0.75, times 0.79 when it rained in the three hours before. The rain comes from
Open-Meteo with `weather: real`, else from the preset or the weather's precipitation (MidRainy: 3 mm/h, x 0.74).

`tools/scenery_shots.py --chase NAME:LAT,LON,HEADING --ahead 3 --brake --lights rules|old` renders a car with three
cars ahead in its lane, lit as the rules say or as before (`--scenery-json` spawns another scenery.json, e.g. one
built before a change); `tools/lamp_check.py --scenery MAPDIR` reports the lit lamps and their colour and lumens on
a CARLA 1.0 server.

</details>

### Parked cars

<details><summary><b>How parked cars are placed</b></summary>

Streets have parked cars (`coupledcarla/parking.py`), placed when the scenery is built (`parked.json`) and filled at
the trial's local hour. Where: OSM parking tags (`parking:left/right/both` with orientation, and the older
`parking:lane:*`), BGT "parkeervlak" strips in the Netherlands and OSM street-side parking areas (their depth gives
parallel, diagonal or perpendicular), else a default share of road sides by road class (residential 0.8,
unclassified 0.5, tertiary 0.4, secondary 0.15 in Europe, the Americas and Oceania; none on primary roads, on sides
with two lanes in one direction, or in Japan), and OSM/BGT car parks as rows of stalls. Never within 5 m of a
junction or crossing, 10 m of signals, 12 m of a bus stop or 5 m of a fire hydrant, nor across a driveway (the
first and last 12 m of each `service=driveway`/untagged service way), beside a bus lane or on a lane. A trial also leaves
empty the stalls that a participant's or scripted walker's own way goes through (`parking.off_walks`). The bus stops are
OSM's and, on every map, the stops the trial's buses serve (`transit.json` on the SUMO net): baked twins have no
OSM extract, and until 2026-12-06 their stalls knew no stops, so a delivery van parked in one at Shibuya's stop11
and the bus serving it drove through the van. A trial leaves those stalls empty in any `parked.json`, and living
city's vans do not use them (`parking.bus_stop_zones`; Shibuya 64 of 510 kerb stalls). Each stall is taken
when its random number is below its zone's occupancy (residential, centre or mixed, from the buildings within 60 m)
at the local hour, an assumption in the spirit of CROW's presence percentages (`simulation.parked.occupancy`
overrides it). The cars are CARLA's static car meshes (23 in 0.9.16), streamed within 250 m: 300 cost the server
0.8 ms per tick, against 11 ms as vehicle actors. A static mesh keeps its paint, so the register sets the body types
and favours the meshes whose paint is common in it; where no open register is read, the body mix of the place's
region (`data/place_vehicles.json`, as for its traffic). A car parallel in a parking lane keeps its box (mirrors
included) 0.1 m inside the lane's traffic edge, so no SUMO car (the sublane model drives along the lane's edge)
touches it; one wider than that stands closer to the kerb, its kerb-side mirror over the pavement by at most 0.2 m,
and one wider still gives way to a narrower model by the same weights (Salamanca's parking lanes are 2.0 m, CARLA
1.0's car boxes 1.8-2.5 m: before this half its stalls stayed empty). Eindhoven centre: 5,307 stalls (1,460 at the kerb, 929 of
those from the BGT), 3,180 taken at 03:00 and 3,541 at 14:00 on a weekday; every car off the lanes, RTF 0.991 ->
0.988. CARLA 1.0 has its own measured set (`data/parked_cars.json` "1.0", made by `tools/parked_catalog.py` on a
running server): 23 parked-car meshes, their paint read from each mesh's car-paint material, and the window glass
that 13 of them keep in a second mesh, placed with the car. Sixteen of the 23 show their maker's emblem or name and
nearly all have a plate that reads "CARLA", and `static.prop.mesh` can change neither, so on 1.0
(`simulation.parked.cars`): a trial that films parks plain cars as vehicle actors without physics, in the register's
colours and with the country's number plates (`parking.ParkedCars`; every run the same car in the same stall, a stall
with a van keeps a van, and a stall with the black saloon whose plate is blank keeps it) within 60 m of the
participants' routes, and keeps the static meshes farther off, where an emblem is 3 pixels wide (TU/e campus: 199
actors film at 30.1 GB of a 32 GB card shared with other jobs, 430 ran it out of memory); a live trial, where 430 such
actors would cost the server about 20 ms a tick, keeps static meshes but only those without an emblem
(`parking.plain_stalls`, `data/vehicle_liveries.json`). `cars: vehicle` or `mesh` chooses one, and `traffic.liveries:
allow` keeps all of CARLA's cars. On a baked level (`map.carla_level`) the level's
OpenDRIVE reaches the real kerbs and has its pavements as sidewalk lanes, so kerb cars stand only in its parking
lanes (the Eindhoven twin has 10.7 km of them), on a shoulder 2.1-3.4 m wide where OSM tags parking on that side or
the region's default has it, and in lay-bys beyond the kerb (BGT parkeervlak, OSM `parking=street_side` areas) where
the whole car is off every lane, with its crosswalks and traffic signals as no-parking zones. A baked level has no
map.osm: the streets' parking tags, bus stops, hydrants and driveways come from Overpass (`real/osm_streets.json`),
so a parking lane OSM tags `no` stays empty and a tagged orientation is used where the lane is wide enough for it; in
a region without kerb parking unless signed (Japan) the twin's untagged parking lanes (its export makes them from a
street canyon's leftover width) stay empty. What the counts say (`parked.json` "counts", 2026-12-08): on Salamanca
the 269 road sides without a parking lane are 220 tagged `parking:*=no` in OSM, 48 untagged and 1 tagged with
parking, so the twin already has a parking lane wherever OSM has kerb parking; on the Dutch twins most untagged
sides (Eindhoven 842, TU/e 524) have neither a parking lane nor a lay-by in the level. Kerb parking there needs
parking lanes in the twin's own OpenDRIVE and a re-bake: carla-digitaltwins' lane graph makes them in untagged
residential, unclassified and tertiary street canyons of the European profiles (branch parking74, 2026-12-09; not in
any level yet), and since a lay-by car must stand off every lane, a BGT bay such a lane covers gets no second row.
The last step of the build checks every kerb car against the OpenDRIVE's own lane outlines (`parking.lane_conflicts`,
read offline with `odroutline`): a car more than 0.10 m into a driving, cycle, bus or tram lane is dropped, and so is
one beside a reference line that bends more than 15° along the car's length (a folded or kinked road in the export,
where CARLA's waypoints give a wrong heading) or that stands at an angle that is neither parallel, diagonal (60°) nor
perpendicular to the kerb (12° tolerance). Before the check, 22 of Eindhoven's 4,708 cars and 10 of TU/e's 2,224 stood
at 26-38° to the kerb beside such roads (one 0.40 m into the driving lane); Salamanca and Shibuya had none.
The same step keeps every car off the real cycle paths, footways and crossings, whatever the OpenDRIVE says
(`parking.path_conflicts`): the OpenDRIVE's biking, sidewalk and walking lanes and crosswalks, OSM's cycleways,
designated cycle paths, footways, pedestrian areas and crossing ways (map.osm, real/osm_streets.json,
real/osm_cycling.json) and, in the Netherlands, the BGT's fietspaden and voetpaden. A car with more than a quarter of
its footprint on a cycle path, a twentieth on a crossing or half on a footway is dropped; cars of OSM-tagged parking
may stand on a footway (on_kerb, half_on_kerb), and kerb cars are held to the OpenDRIVE's and OSM's footways only
(the twin's street is drawn from OSM's centre lines, 2-3 m off the BGT's). The twins' street canyons had made parking
lanes from the leftover beside the carriageway on top of cycle tracks OSM maps as ways of their own (carla-digitaltwins
parking74 now makes those biking lanes): in the r74k maps 152 of EhvCentre's 4,686 cars stood on a cycle path and 64
on a footway, TU/e 3 and 25 of 2,214, Salamanca 1 of 375 on a crossing, Shibuya and NYC none; EhvCity 982 and 545 of
67,369.
`python tools/check_parked.py maps/<twin>... [--drop]` runs the same check on installed parked.json files (seconds,
no server): it lists the conflicts (exit 1), and `--drop` removes them, keeps the snapped heights and the rest, and
backs the file up as `parked.json.before-check-<date>`.
`python tools/snap_scenery.py <experiment>` stands them on the level's ground with the rest of the scenery and takes
out cars on uneven or obstructed ground; `python tools/parked_check.py <experiment>` checks them on a headless
server. Eindhoven twin: 4,541 stalls (1,275 in parking lanes), none on a driving, cycle or sidewalk lane, bottoms
within 7 mm of the ground for 90% of cars; RTF 1.31 with parked cars and 1.30 without (60 s, headless).

</details>

![Parked cars at both kerbs of an Eindhoven street, facing along the road](docs/img/parked_eindhoven.jpg)

### Scenery on CARLA 1.0 and on baked levels

CARLA 1.0 (Unreal Engine 5.8) renamed and moved most of the meshes the scenery uses (738 of the 969 in the 0.9.16
catalogue), so each CARLA version has its own mesh catalogue (`coupledcarla/data/meshes_0.9.16.json`,
`meshes_1.0.json`, made by `tools/mesh_catalog.py` on a running server), and `coupledcarla/meshes10.py` holds 1.0's
choices: the same trees, lamps, signs and furniture where 1.0 still has them (most under new names, with identical
sizes), plus 1.0's own closed buildings (narrow town houses, new houses and blocks). `map.scenery.catalog: auto`
builds with the catalogue of the CARLA in use; a trial on the other version rebuilds `scenery.json` first (seconds,
from the cached data in `real/`). 0.9.16's scenery is byte for byte what it was. The new UE5 trees are left out
(millions of triangles, 10-170 s each to build on first use).

<details><summary><b>Baked levels and water</b></summary>

On a baked level (`map.carla_level`, e.g. the Eindhoven twin) the scenery adds only trees, bushes, lamps, street
furniture and signs (9,578 in the twin), at the terrain model's absolute heights (AHN, base 0).
`python tools/snap_scenery.py <experiment>` then stands them on the level's own ground (needs a server with the
level, or `--export <twin export>/ue` to cast the rays at the export the level was baked from; run it again after
`mapbuild --scenery`). An object with one ground surface under it goes onto it however far the terrain model put it
(Salamanca's is 4-20 m off: 398 objects were left floating or buried); under a bridge or a deck its neighbours'
offset decides. Wear, puddles and leaves that float are put down too (Eindhoven 1,409 bits of litter and stains
0.3-0.8 m over the ground), and a tree under an arcade or an overhang is left out (TU/e 23, Eindhoven 50). The red
asphalt strips on Dutch cycle paths come from the OpenDRIVE's lane heights, and a twin's baked road lies elsewhere:
they go onto the level's road, 1 cm over it (TU/e 413 of 608 strips and Eindhoven 823 of 1,427 were more than
0.1 m above or in the road; after: none). Flat things, strips and every other object go on the top of what is under
them, not on the ground plane hidden 0.4-0.6 m under a road or a paved area: the nearest ground hit had often been
that plane, so parked bikes beside the TU/e Atlas stood sunk to their saddles in the paving (Pavlo's review of
twin_tue_campus, 2026-12-12). A top more than 0.2 m over that hit must also be met by four rays 0.15 m around the
object, and the lowest counts: at the foot of a step a vertical ray can meet the riser, and a bike there stood 0.5 m
in the air in the next take (on the TUeCampus export 22 trees and benches by kerbs and planters). A scenery layer
merged into a snapped scenery.json just before a trial (sceneryfeatures.py: new parked bikes, bike stands, shark
teeth) came only with its neighbours' median offset, so the Atlas bikes were still 0.6 m in the paving after the snap;
the trial now snaps the file again on its own level before spawning it, once per merge (`snapped.resnapped`). `--check` counts the objects standing below the visible top of their ground and changes
nothing; on the bake46 exports EhvCentre 2,215 (676 parked bikes, 1,144 trees, 214 lamps), TUeCampus 2,046 (788 bikes),
Salamanca 131 and Shibuya 258, median 0.5 m down; after a snap with this rule none. `python tools/scenery_check.py <experiment>` checks scenery
heights on a headless (`-nullrhi`) server: meshes the server refuses, and how far each mesh stands from the ground.
Measured headless on lin5080: every mesh within 1 cm of its planned place; RTF 0.69 with and 1.10 without
scenery on `eindhoven_centre` (no real-time sleep), 0.49 / 0.69 on the twin. Still visible in the numbers:
furniture on Eindhoven station's platforms stands at platform height (about 4 m) with no platform under it, and
objects beside lowered ground tiles at sunken roads float.

**Water on CARLA 1.0.** CARLA 1.0 lays a terrain fitted to the road heights over every map it generates from
OpenDRIVE, and over a river or a harbour that terrain spreads at the banks' height: at Hoek van Holland 1.3-5.9 m over
water at 1.1 m, and no client setting hides it. The scenery lays its water tiles flat at one level per water body (a
low percentile of the terrain model inside it; before, they were tilted to the slope beside the banks and rose metres
above the waterline) over the whole water body in the map (160 m squares away from the roads, 40 m tiles along the
banks: at Hoek van Holland 218 more water pieces, 1.1 % of the scenery), writes the bodies to `scenery.json`
("water") and sends them with the OpenDRIVE (`<userData code="coupledcarla.water">`, placement.py);
[`unreal/patches/OpenDriveGenerator_WaterTerrain.patch`](unreal/patches/OpenDriveGenerator_WaterTerrain.patch) makes
CARLA lower its terrain 3 m under them. On lin5080 (2026-11-27) it lowered 100,520 of 411,635 terrain vertices; rays
over the channel then met the terrain at -1.9 m under water at 1.1 m, and the land stayed as it was. A server without
the patch ignores the userData. Two fixes after the first render (win5090, 2026-11-30): the water stays loaded all
trial (streamed by cell like the rest of the scenery, the river beyond `radius_m` of the participants was left bare and
ships sailed over the grey ground slab), and a water tile outside the water bodies (the BGT's water along their banks)
lies flat at the nearest body's level within 80 m, else at the lowest terrain under it (tilted to the terrain, 24 such
tiles stood up to 4.6 m above the river as slanted plates). A water body that reaches the map's edge goes on straight
out for 1.5 km in 320 m squares (`scenery.water_beyond_edge`; Hoek van Holland: 84 squares), also lowering CARLA's
terrain under them; it does not follow the real coast beyond the map (at Hoek van Holland it also covers the
Rozenburg land tongue south of the channel).

</details>

<details><summary><b>Rendering settings: street furniture, lighting, distance fields and clouds</b></summary>

**CARLA's own street furniture off.** CARLA 1.0 scatters procedural lamps, trees, signs and banners along the roads of
every world it generates from OpenDRIVE, on top of the scenery's real ones; the API does not list them
(`world.get_environment_objects` returns nothing on such a world), so no camera check sees them (one filled the Hoek
van Holland dike shot from 3 m). Servers we start get `-ExecCmds="carla.OpenDrive.StreetFurniture 0"`
(`server.street_furniture: false`, the default; true keeps them; a multi-GPU secondary gets it as a start option only,
which an editor server reads and a package does not). A Shipping package does not
read `-ExecCmds` at all, and a server somebody else started may lack it, so `run.load_world` also sends the command over
the server's RPC port right before it generates a world (`multigpu.furniture_off`, `compat.console`), and a server we
start gets all our console commands (Lumen, clouds) that way too (`multigpu.tell`). The server says yes to any command,
known or not, so the new world is then searched for CARLA's lamps and bus shelters (`multigpu.furniture_left`): when any
stand there, the trial names them in `summary.json` and the clip QA blocks the clip (`carla_furniture`). Baked levels are
unaffected (2026-12-06; the package 2026-12-26, after two clips with US banners).

**Shade lit like the photos: hardware Lumen with hit lighting, no radiance cache.** In dense twins the shade between
buildings rendered near black where real photos show a bright, sky-lit street (Shibuya's 10 darkest realism views with
`DashcamPhoto`: 22 % of pixels under 16, the photos 1.7 %). Two parts of CARLA 1.0's default Lumen (software tracing,
surface cache, world-space radiance cache) caused it. Walls: a twin's buildings are merged per 250 m tile into
meshes up to 400 m wide, which get too few surface-cache cards, so a ray that hits such a wall reads no light (hit
lighting, which lights the hit point itself, took the buildings' pixels under 16 from 11.5 % to 0.1 %). Canyon floors:
the radiance cache gave them almost no sky, though physics rays from those points find 20-60 % of their sky open
(screen probes tracing the whole way took the ground's median from 6 to 58). Mesh distance fields, short-range AO and
screen traces made no difference. So servers we start get `-ExecCmds="r.Lumen.HardwareRayTracing 1,
r.Lumen.HardwareRayTracing.LightingMode 1, r.Lumen.ScreenProbeGather.RadianceCache 0"` (`server.lumen: hit`, the
default; `stock` keeps the server's own ini). Since 2026-12-21 the same three values are the default in the
`DefaultEngine.ini` of our CARLA 1.0 editor trees and of the packages from pkg54 on
([`unreal/patches/DefaultEngine_LumenShade.patch`](unreal/patches/DefaultEngine_LumenShade.patch)), so every server started from them,
by coupled-carla or by hand, renders the shade this way, and `stock` gives the same result there. Stock CARLA and older
packages keep hardware Lumen off in their ini, because hardware ray tracing in the view and CARLA's path-traced
sensors (`rt_lens`) re-cache the scene every frame; coupled-carla uses no path-traced sensor, and `hit` stays the
default so that servers from those builds get the fix too (a server started some other way from them needs the same
commands; a package takes them only over its RPC port, which coupled-carla does since 2026-12-26: until then `hit` had
no effect on a package, and pkg54 and later had the fix from their ini alone). With them Shibuya's dark views have 0.6 % black pixels, 5th
percentile 35 (photos 30). Over all realism views (lin5080-2, `DashcamPhoto`, base vs fix) the spot score rises at
Shibuya by +0.009 [+0.002, +0.017], Eindhoven centre +0.011 [+0.004, +0.018] and TU/e campus +0.005 [+0.001,
+0.010]; at Eindhoven the shade comes out a little lighter than the photos (5th percentile 44 against 23), TU/e
barely changes. No fps cost measurable at 1080p on the RTX 5080.
With the fix the profiles' 15 % leak lifts the shade above the photos (`CoupledReal`'s 5th percentile 35-60), so it
should go once every server renders this way (shade78, 2026-12-20).

**No mesh distance fields.** With hardware ray tracing, as above, nothing in our levels reads Unreal's mesh distance
fields, but CARLA still built and uploaded them. `r.DistanceFields.SupportEvenIfHardwareRayTracingSupported=0` leaves
them out: about 0.8 GB less GPU memory in the engine's own list (0.3 GB on the card's meter), a faster start, and the
same picture (TUeCampus, EhvCity and Town10). It is read when the engine starts, so it has to be in the
`DefaultEngine.ini` a package is made from or an editor tree runs with
([`unreal/patches/DefaultEngine_DistanceFields.patch`](unreal/patches/DefaultEngine_DistanceFields.patch)). Servers
with `server.lumen: stock` on a tree without the hit-lighting patch need the fields, so apply both or neither.

**Clouds rebuilt at half resolution.** The volumetric clouds are the largest single cost on the GPU, 3 to 4.4 ms of an
11 ms frame. Servers we start get `r.VolumetricRenderTarget.Mode 0`, Unreal's own default, instead of CARLA Epic's 2
(`server.clouds: half`; `stock` keeps CARLA's): 1.5 ms less on TUeCampus, 1.1 and 3.6 ms at two places of Town10. The
clouds are a little softer when enlarged; roof lines and leaves against the sky have no halos, standing or turning.
Until 2026-12-26 this never reached a package (it does not read `-ExecCmds`), so packages drew CARLA's clouds; now it is
sent over the RPC port. Compared there on pkg56 (RTX 5090, 1080p, three twins, stock again at the end as a check):
1.5 ms less per frame on TUeCampus (10.3 to 8.7), 2.0 on SalamancaPlaza (9.8 to 7.8), 3.0 on EhvCentre (11.1 to 8.1);
the clouds lose about a fifth of their finest detail and with it the dotted grain at their edges, everything below the
sky is the same within the noise. `server.lumen: hit` changes nothing on pkg54 and later, whose ini has those values.
Video clips keep `stock` (`CLIP_DEFAULTS` in `tools/make_videos.py`): they do not run in real time.

</details>

<details><summary><b>Trees that fit the climate, older scenery and the landscape to the horizon</b></summary>

**Trees that fit the climate.** A tree's family comes from the city's register (Eindhoven's bomen, NYC's street tree
census and, since 2026-11-28, Amsterdam's bomen register: 366 trees with species and height class around the Dam,
mostly elms) or OSM's genus/species, but CARLA's catalogue has palms and old town pines whose tufted crowns read as
palms from a drone (the Eindhoven twin_drones clip showed them on a Dutch square). `coupledcarla/treeclimate.py` takes
the coldest month at the map's centre (ten years of Open-Meteo/ERA5 daily means, cached in `real/climate.json`):
palms only from 8 C (the Mediterranean coast, subtropics and tropics; a register's Trachycarpus in a cold place
becomes a small ornamental tree), the umbrella-crowned pines (0.9.16 `SM_Pine_*_vN`, 1.0 `SM_Pine01_*`) only from 5 C
(elsewhere the spruce-like `SM_TreePine*` / `SM_Pine02_*`), tropical trees from 15 C; a yew (Taxus) is a cypress, not
a tall pine. `python tools/tree_check.py maps/*` lists each map's palms and umbrella pines against its climate;
`--fix` swaps the offending trees in place (same spot, height and turn, so a twin's snapped heights stay). Checked
2026-11-28 on every copy of the maps (lin4080, lin5080, wsl5090): umbrella pines in Eindhoven centre (75 of 8,575
trees), its twin (69), the TU/e twin (24-26), the Salamanca twin (13: Salamanca's coldest month is 4.0 C), the
EhvCity twin (719-788 of 300,007) and Chernihiv (1); one tropical tree each in Auckland and Stellenbosch; no palm
outside a warm climate. All were swapped in place (the old file stays as `scenery.json.before-treeclimate`); a map
built from now on gets the rule from the scenery build itself. CARLA 1.0's plane trees (`SM_PlatanusBase01_A/B/C`) and its beech
`SM_Beech01_A` are left out everywhere: their sparse, brown crowns read as palms from a drone and as autumn or bare
trees in summer street views (once a re-plant from the tree register made every Eindhoven plane a
`PlatanusBase01_C`, the summer views whose vegetation is more red than green went from 4 % to 23 %, round r77t); a
plane or beech is another broadleaf (oak, maple, ash, sassafras) of its height.
The scenery feature `tree_climate` (version 3) swaps them in older maps at their next trial. Rendered alone (round
r77y, December 2026: 146 trees swapped in the Eindhoven twin, 50 in the TU/e twin) it is level with before on the
street photos, the held-out photos and the SigLIP measure (Eindhoven -0.0001 [-0.0005, +0.0003], held-out -0.0002
[-0.0006, +0.0001]; TU/e -0.0007 [-0.0024, +0.0004], held-out -0.0003 [-0.0007, +0.0001]).

**Scenery built with older code is brought up to date before each trial** (`coupledcarla/sceneryfeatures.py`,
`map.stale_scenery`). `scenery.json` is written once, when the map is built, and travels with the map folder; on
2026-11-29 the re-filmed Shibuya, Salamanca and Eindhoven twins showed plain facades although the package had the
generated signs cooked in, because their `scenery.json` dated from 24 Nov, four days before generated signage, and
nothing said so. Now every scenery build stamps the features it ran (`"features"`, with the map's country under
`"place"` and the build time); before each trial the run compares that stamp with the code's list (a file built
before stamps is judged by what it holds: signage counts, the tree-climate record) and, for each feature the map
lacks and would get, by default adds it in place from an offline rebuild of the scenery: only the map's cached data
in `real/`, no downloads (a layer whose data is not cached is left out with a WARNING and the command that fixes
it). A placement layer (generated signage: the signs, screens and vertical signs, which replace the older generic
Dutch shop boards) is taken from the rebuild and put into the old file, which keeps everything else as it was
(snapped heights, the tree-climate swap, corrections, parked cars); the new items take the height offset that their
unchanged neighbours were snapped by. Checked on the three twins: 2,713 signs added in Shibuya, 1,129 in Salamanca and
660 in Eindhoven (542 old boards out) in 4-32 s, their heights within 0.9 m (95 %) of a full rebuild snapped on the
export (median 0.0 m); for exact heights of the pavement items and rooftop billboards run `tools/snap_scenery.py`
again. The tree climate is fixed in place (`treeclimate.fix_items`), and so are street items off the map's ground:
trees, bushes, lamps, furniture, signs, shared bikes and ground decals outside the map's box (1 m in) are taken out at
build time and from older files (`sceneryfeatures.clear_off_map`; OSM's parks and woods are fetched a little beyond the
box, and 180 of the TU/e twin's forest fill trees stood on the bare plain past its edge; GBFS docks count up to 100 m
past it for the cyclists, and one 90 m south of the Amsterdam twin stood 20 shared bikes on the plain); water, quays and port structures
reach past it on purpose. The old file stays as
`scenery.json.before-<features>`; `"warn"` only logs, `"stop"` stops with the fix (`mapbuild --scenery`, then
`tools/snap_scenery.py`). `python tools/scenery_features.py maps/*` lists every map folder's missing features
without CARLA (`--fix` adds them as a trial would). When a scenery change needs every built map to get it, add or
bump its entry in `sceneryfeatures.FEATURES`.

**The landscape to the horizon (far ring).** A twin ends at its last tile and a generated map at its scenery's ground
tiles; aerial and long views used to see a black ground plane (twins) or a grey paving slab to the horizon (generated
maps). carla-digitaltwins' `tools/far_ring.py` builds the real land around them, open data only: the national terrain
model (else the AWS Terrain Tiles) with the Earth's curvature, the national aerial photo (else Sentinel-2 cloudless
2016, CC BY 4.0) at about 1 m/px to 2.5 km, 5 m/px to 20 km and 30 m/px to 60 km, LoD1 buildings to 3 km (3DBAG in
the Netherlands, else Overture or OSM) with photo roofs, and an ESA WorldCover forest canopy to 8 km; it meets the
twin 0.5 m under its edge, and an aerial-perspective setting fades it into the sky (details and numbers in the
carla-digitaltwins README). Every twin gets one in its bake (`twinmodel twin`, step `farring`;
`ue/bake_far_ring.py` adds it to a baked level). For a generated map the map maker builds it into
`maps/<name>/far_ring/` when the twin toolchain is configured (`coupledcarla/farring.py` reads the map's
geoReference, ground tiles and terrain base); after `bake_far_ring.py --assets-only` has cooked it into the CARLA 1.0
server, the run spawns it instead of the slab (a server without it keeps the slab):

```bash
python -c "from coupledcarla import farring; farring.build('maps/lyon', '<carla-digitaltwins>/TwinModel')"
UnrealEditor-Cmd <CarlaUnreal.uproject> -run=pythonscript -nullrhi \
    -script="<carla-digitaltwins>/TwinModel/ue/bake_far_ring.py --far-ring $PWD/maps/lyon/far_ring/far_ring.json --name Lyon --assets-only"
```

</details>

### Where each object comes from (provenance)

Every placement in `scenery.json` carries a provenance tag and its source (`coupledcarla/provenance.py`), so an
analysis can tell measured scenery from invented detail:

<details><summary><b>The tags, and what each trial writes</b></summary>

| Tag | Meaning | Examples |
|---|---|---|
| measured | geometry measured by an instrument | 3DBAG, PLATEAU, Catastro, BD TOPO and NYC buildings; AHN terrain; aerial-photo ground |
| register | an object recorded at its own position in a public register or map | the city's tree and lamp registers, NDW signs, BGT surfaces, OSM-mapped trees, lamps, benches and signs, shared bikes |
| inferred | position or form derived by rules from mapped or measured data | OSM or Overture footprints with guessed heights, lamps every 32 m along kerbs, trees from the canopy-height map, tree rows, shop signs |
| generated | invented detail with no evidence at its position | trees and bushes filling parks, parked cars and bikes, road wear, leaves, roof clutter |

Each trial writes `provenance.json` beside its log: counts per tag, kind and source, the share of generated
placements within 50 m of the participants at the start, and for a baked twin its layers (terrain, buildings,
facades, ground photo, roads) with their tags.

</details>

### Realism pilot: a score per place

`tools/realism_score.py` scores maps against the real world over a frozen set of places, five to tune the rules on and
three held out: street-level views against real street photos, and 200 m squares seen from above against open aerial
photos. A rule change counts as an improvement only when the tuning places improve and the held-out places do not get
worse. Only open data is a target; Google's 3D tiles and Street View are never used to tune anything.

**All details: [docs/realism_pilot.md](docs/realism_pilot.md)** (how rounds are compared, what changed the score, the human check, photo poses, held-out photos).

## Public transport

Buses follow the real lines (`coupledcarla/transit.py`), built with the map:

| Step | Source (free, no key) | What happens |
|---|---|---|
| Lines and stops | OSM route relations (`route=bus/trolleybus/minibus/share_taxi`) via Overpass, clipped to the box | each line's track is laid on the SUMO net (the edge under each track point that runs the line's way; gaps closed by short bus paths); its stop positions, else platforms, become SUMO bus stops |
| Bus-only roads and lanes | OSM `highway=busway`, bus lanes | kept in the map; their OpenDRIVE lanes (`restricted`) are open to buses, taxis and emergency vehicles in SUMO |
| Frequencies | the city's GTFS feed, found in the [Mobility Database](https://mobilitydatabase.org) catalogue by the box (the Dutch national OVapi feed for the Netherlands) | trips of each line entering the box, per hour, for a weekday, a Saturday and a Sunday |

<details><summary><b>Timetables, the lines per map and the settings</b></summary>

In a trial each line runs at its timetable's frequency for the local hour of `simulation.time` (08:00 on a
weekday when unset), at the OSM `interval` tag where there is no timetable, else every
`default_headway_min`; a line the timetable does not run at that hour has no buses. Buses are already spread
along their line at t = 0 and stop `dwell_s` at each stop; SUMO's `sumo_stops.xml` logs every stop. A line
that starts or ends inside the map (a terminus in the box, such as Shibuya station's bus terminal) gets up to 300 m
of road before and after it, straight on along lanes that lead on, or to the map's edge: its buses drive in to the
first stop (leaving earlier by that distance at 6 m/s) and out of sight after the last, instead of appearing and
vanishing there (a minibus popped up 61 m in front of the scramble's camera; on the twins 48 of 87 Shibuya, 45 of 74
Eindhoven, 29 of 42 TU/e and 13 of 34 Salamanca lines start inside the map). On maps
without OSM bus lines the old random bus trips run instead. At 08:00 on a weekday a two-minute Eindhoven trial has
106 of its 107 line sections running and 33 buses; a one-minute Taipei trial (150 line numbers, no free
timetable, so every 10 min each) has 186.

| Map | Lines (numbers) | Stops | Timetable |
|---|---|---|---|
| Eindhoven | 51 | 19 | OVapi (NL): 45 lines |
| Lyon | 21 | 40 | SYTRAL Mobilités: 20 |
| Leuven | 26 | 17 | De Lijn: 26 |
| New York | 67 | 34 | MTA (five borough feeds): 54 |
| São Paulo | 64 | 47 | SPTrans: 56 |
| Sydney | 32 | 8 | Transport for NSW: 31 |
| Auckland | 31 | 31 | Auckland Transport: 29 |
| Portland | 27 | 74 | TriMet: 25 |
| Tokyo | 31 | 24 | Toei Bus: 10 (the rest are private operators) |
| London, Taipei, Kigali, Montevideo, ... | | | none free (TfL publishes no GTFS); OSM interval or default |

```yaml
map:
  transit: true                       # build the bus lines with the map (default)
traffic:
  public_transport: {enabled: true, dwell_s: 20, default_headway_min: 10, live: auto}   # live: auto = at time "now"
  fleet: auto                         # body types and colours from the vehicle register where there is one
simulation:
  time: "2026-11-16 17:30"            # the timetable of that day type and hour
```

```bash
python -m coupledcarla.mapbuild experiments/cities/lyon.yaml --transit   # redo only the bus lines (seconds)
```

</details>

<details><summary><b>Live buses, and bus lanes against the cars</b></summary>

**Live buses.** With `simulation.time: now` (or `public_transport.live: true`), the lines whose agency publishes
GTFS-Realtime vehicle positions without a key (the Mobility Database lists 1,606 such feeds; OVapi covers all of
the Netherlands) start with their buses where the real ones are at that moment: on their line when within 40 m of
it, else from the nearest bus road (a bus waiting at the station) along the shortest way onto it. The snapshot is
saved as `sumo/pt_live.json`. Timetabled departures follow. "now" is the local time at the place (its UTC offset
from Open-Meteo), so a trial of Auckland run in Eindhoven gets Auckland's hour. On a Saturday at 13:16 the
Eindhoven box had 11 live buses, 9 of them placed (the other two off the matched lines); Leuven, Auckland and
Sydney publish real-time feeds only with a key.

Trains are left out, and trams come only when an experiment asks for them ([Trams and ferries](#trams-and-ferries)); a line that leaves and
re-enters the box runs as separate sections; GTFS frequencies are per line and hour, averaged over its
directions.

**Bus lanes against the cars** (`coupledcarla/buscontraflow.py`, each SUMO net build). A one-way street often has a
bus lane the other way (OSM `oneway:bus=no`, `oneway:psv=no`, `busway:*=opposite_lane`, `lanes:bus:backward`), and a
map's OpenDRIVE often keeps only the cars' direction: the Eindhoven twin's Vestdijk had its two car lanes north and no
lane south, so the 11 lines that run south from the station matched 317 m of their 1.4 km, were cut there and never
drove the Vestdijk. Each one-way car edge along such a way, or along an OSM bus route's own track running against
the cars where buses have no edge of their own (OSM's routes are mapped where the buses run, its lane tags often are
not; only a route mapped per direction of travel, `public_transport:version=2`, counts: the others' direction is a
guess that sent buses over the grass of Chernihiv's prospekt Myru), gets a bus-only edge back (`bcf_<edge>`, 3.2 m) beside its inner car lane, where the real lane lies, with its
connections in and out; where the OpenDRIVE put a cycle track or sidewalk there instead (it drew the street without
the bus lane's width) and the street has two car lanes or more, the buses take the inner car lane, closed to cars,
its turns moved to the lane beside it. Neither the buses' nor the cars' network may lose an edge, else the net stays
as it was. transit.json is rebuilt with the net. On the twin: 29 bus edges (1.5 km; 16 on the inner car lane, the
Vestdijk's red two-way cycle path lying beside it), the southbound lines matched over 812 m of the 1.4 km (the rest
is the bus station and beyond the box), 59.6 km of line in all (45.5 before); in a SUMO-only run all 93 line pieces
drive through without a teleport. A bus line is shown as a plain minibus on CARLA 1.0 (its only bus carries the CARLA logo,
`data/vehicle_liveries.json`).

</details>

## Standard CARLA maps

Coupled CARLA also drives CARLA's own towns, which many CARLA users know: Town01-Town07 and Town10HD with their
`_Opt` (layered) variants on CARLA 0.9.16, and the `_Opt` towns on CARLA 1.0 (which also ships Mine_01). One line
picks a town:

```yaml
map:
  carla_town: Town10HD_Opt
```

The run loads the town's level and builds SUMO's net from the town's own OpenDRIVE, cached in `maps/<town>/` (from
`CARLA_ROOT`, or, as a CARLA 1.0 package keeps its OpenDRIVE inside the pak, from the server's
`get_map().to_opendrive()`; a server is started once for it when none runs). Everything else works as on a real place;
what each feature means in a town ([`coupledcarla/towns.py`](coupledcarla/towns.py) sets the defaults, and anything
the experiment sets itself wins):

<details><summary><b>What works in a town, and the smoke test</b></summary>

| Feature | In a town | |
|---|---|---|
| SUMO traffic | cars, cyclists and buses on the town's lanes; cars per hour by town (Town01 500 ... Town04 2,400), few cyclists (the towns are North American); random buses (the towns have no bus lines or stops) | works |
| Traffic lights | the town's own CARLA traffic-light actors show SUMO's signal states, synced by OpenDRIVE id as in CARLA's SUMO co-simulation; no lights guessed, none drawn | works |
| Parked cars | Coupled CARLA's parked cars in the OpenDRIVE's parking lanes (Town03, Town05) and on 2-3 m kerb shoulders of town streets (Town03, Town04's lakeside road, Town05, Town10HD), clear of crosswalks, signals and junctions; the `_Opt` towns' own parked cars (ParkedVehicles layer) where Coupled CARLA places none (`simulation.parked.town_layer`) | adapted |
| Crowd and AI walkers | the calibrated crowd on the kerbs (`city.country: USA` by default), plus `traffic.walkers.ai`: CARLA's AI walkers (WalkerAIController) on the town's navigation mesh, crossing at the crosswalks, never spawned at or sent to a point in the water (`waterguard.py`); SUMO and scripted cars yield to both | works |
| Participants and stations | driver, pedestrian, AV passenger and drone pilot, host-local or at stations; points as `{lat, lon}` or the town's CARLA coordinates, `{x, y}` dicts and `route_xy` / `path_xy` / `at_xy` lists | works |
| eHMIs and scripted AVs | as anywhere; [`town03_crossing.yaml`](experiments/towns/town03_crossing.yaml) puts the crossing at a town crosswalk | works |
| Weather and sun | presets; real weather (`weather: real`) and the sun of `map.place` at `simulation.time` (default: the towns' geoReference, 0° N 0° E in the Gulf of Guinea, where the sun sets at about 18:00 all year) | adapted |
| Night | the town's own street and building lights (CARLA's LightManager), on after dark (`simulation.town_lights`) | works |
| Sound | building occlusion and facade reflections from the town's buildings (the level's environment objects' boxes, `buildings.json`, written on the first trial) | adapted |
| Drones | roofs from the same `buildings.json`, tree tops from the vegetation boxes (`trees.json`) | adapted |
| Film cameras, videos, logging, analysis, viewer | as anywhere | works |
| Real-world scenery and data | off: the town has its own buildings, trees, furniture, signs and ground, and no real place for OSM, terrain, bus lines, counts, register fleets, cycle routes or urban speed limits | off |

```bash
python -m coupledcarla.run experiments/towns/town10_driver.yaml               # Town10HD at rush hour, keyboard
python -m coupledcarla.run experiments/towns/town03_crossing.yaml --local --headless
python -m coupledcarla.towns list                                             # the towns
python -m coupledcarla.towns latlon Town03_Opt 150.5 -13.3                    # CARLA x, y -> lat, lon
python -m coupledcarla.towns crosswalks Town10HD_Opt                          # crosswalks, for scenarios
python tools/test_towns.py --duration 40 > docs/town_tests.md                 # the smoke test
```

Examples in [`experiments/towns/`](experiments/towns): `town10_driver.yaml` (a driver in Town10HD's rush hour with
traffic, parked cars, a crowd and AI walkers), `town03_crossing.yaml` (a pedestrian and an AV with an eHMI at a
Town03 crosswalk, two stations), `town10_coupled.yaml` (four stations: pedestrian, AV passenger, driver, drone
pilot), `town05_drones.yaml` (a pilot, deliveries, a swarm and a patrol over Town05's roofs), `town01_night_rain.yaml`
(Town01 at night in heavy rain with its street lights).

**Smoke test** (2026-11-15, lin4080, CARLA 0.9.16 at Epic, 50 Hz; 40 s headless autopilot trial per town with SUMO
traffic, the town's lights run by SUMO, parked cars, a crowd of 20 and 20 CARLA AI walkers; full notes in
[`docs/town_tests.md`](docs/town_tests.md)):

| Town | Lane links | Traffic lights run by SUMO | Parking stalls | Parked cars shown | Buildings (sound, drones) | SUMO vehicles shown | Real-time factor | Collisions | Result |
|---|---|---|---|---|---|---|---|---|---|
| Town01_Opt | 160 | 36 of 36 | 0 (the level's own) | 0 | 373 | 7 | 0.908 | 0 | ok |
| Town02_Opt | 112 | 24 of 24 | 0 (the level's own) | 0 | 445 | 7 | 0.905 | 0 | ok |
| Town03_Opt | 503 | 38 of 38 | 335 | 163 | 726 | 19 | 0.985 | 0 | ok |
| Town04_Opt | 559 | 43 of 43 | 77 | 0 | 118 | 19 | 0.982 | 0 | ok |
| Town05_Opt | 604 | 54 of 54 | 107 | 48 | 719 | 17 | 0.975 | 0 | ok |
| Town10HD_Opt | 200 | 15 of 15 | 120 | 61 | 324 | 14 | 0.993 | 0 | ok |

Every town drove its 40 s (the SUMO-driven autopilot) with no collision, no car leaving the road and no recovery, all
20 AI walkers walking; earlier runs with CARLA's BasicAgent gave the same counts.
Town06 and Town07 come with CARLA's AdditionalMaps package, which the test machine does not have: their maps build
and their SUMO traffic runs (167 and 35 vehicles in 300 s SUMO-only runs), and the run says which levels a server
has. CARLA 1.0 is not tested yet: its towns' OpenDRIVE comes from the server, as the package keeps it in the pak.

**Videos of the towns** (made like the [Videos](#videos) above by `tools/make_videos.py` from the `town*` clips of
[`experiments/videos/clips.yaml`](experiments/videos/clips.yaml), on CARLA 0.9.16 at Epic; click a picture to play or
download):

<table>
<tr>
<td width="50%" valign="top"><a href="https://github.com/bazilinskyy/coupled-carla/releases/download/demo-videos/town10_rush_hour.mp4"><img src="docs/img/videos/town10_rush_hour.jpg" alt="Downtown traffic in Town10"></a><br><b>Downtown traffic in Town10</b><br><sub>Town10HD (CARLA's downtown) · driver (autopilot), chase camera · 20 s, 3.8 MB<br>SUMO traffic in a CARLA town, stopping at the town's own traffic lights; parked cars at the kerbs</sub></td>
<td width="50%" valign="top"><a href="https://github.com/bazilinskyy/coupled-carla/releases/download/demo-videos/town03_pedestrian_ehmi.mp4"><img src="docs/img/videos/town03_pedestrian_ehmi.jpg" alt="Crossing in front of an automated car in Town03"></a><br><b>Crossing in front of an automated car in Town03</b><br><sub>Town03, a crosswalk among houses · pedestrian · 15 s, 2.0 MB<br>the AV comes down the hill, shows I'M STOPPING and stops at the crosswalk, then GO AHEAD</sub></td>
</tr>
<tr>
<td width="50%" valign="top"><a href="https://github.com/bazilinskyy/coupled-carla/releases/download/demo-videos/town10_four_views.mp4"><img src="docs/img/videos/town10_four_views.jpg" alt="Four people in Town10"></a><br><b>Four people in Town10</b><br><sub>Town10HD, the avenue · pedestrian, AV passenger, driver, drone pilot (four bot stations) · 20 s, 2.9 MB<br>the same moment from four stations in a CARLA town, frame-locked in simulation time</sub></td>
<td width="50%" valign="top"><a href="https://github.com/bazilinskyy/coupled-carla/releases/download/demo-videos/town05_drones.mp4"><img src="docs/img/videos/town05_drones.jpg" alt="Drones over Town05"></a><br><b>Drones over Town05</b><br><sub>Town05 (CARLA's grid town) · drone pilot (FPV) · 20 s, 3.9 MB<br>the pilot's gimbal camera climbing from a junction over the grid's roofs (coupled-sim's flight model)</sub></td>
</tr>
<tr>
<td width="50%" valign="top"><a href="https://github.com/bazilinskyy/coupled-carla/releases/download/demo-videos/town01_night_rain.mp4"><img src="docs/img/videos/town01_night_rain.jpg" alt="Rainy night in Town01"></a><br><b>Rainy night in Town01</b><br><sub>Town01 (CARLA's river town) · driver, chase camera · 20 s, 5.6 MB<br>night with the town's own street lights on (LightManager), wet roads, headlights</sub></td>
</tr>
</table>

In the four-view clip the driver's view inside the car is dark (the avenue lies in the towers' shade), and the AV
passenger sees the eHMI mirrored through the windshield, as on every map ([Known limits](#known-limits)).

</details>

## Experiment files

An experiment is one YAML file; anything left out takes the default from
[`coupledcarla/config.py`](coupledcarla/config.py).

```yaml
name: eindhoven_centre
map:
  bbox: [51.4360, 5.4700, 51.4500, 5.4930]   # south, west, north, east
  # road_types: [motorway, ..., residential, living_street]
  # cycleways: true        # keep highway=cycleway (SUMO cyclists ride them)
  # trim_dead_ends: true   # prune dead ends, keep the largest strongly connected road graph
  # lefthand: false        # left-hand traffic
  # carla: {wall_height: 0.0, ground: true, ...}   # OpenDRIVE mesh options, ground plane
  # elevation: true, scenery: {...}, overture: true, national_buildings: true   # real-world data
server:
  quality: Epic            # Epic | Low
  # host: 127.0.0.1, port: 2000, tm_port: 8100, launch: true, offscreen: true
simulation:
  step: 0.02               # 50 Hz, like coupled-sim's fixed-time log
  weather: CloudyNoon      # a carla.WeatherParameters preset, a dict of its fields, or real (Open-Meteo)
  # time: "2026-11-13 08:30" (the sun at that local time), sun_altitude: 4, real_time: true,
  # tls_manager: sumo, lod_radius_m: 250, scenery: {radius_m: 400}
traffic:
  cars_per_hour: 2400
  bikes_per_hour: 1200
  buses_per_hour: 12
  # car_following: EIDM, car_types: {blueprint: weight}, bike_types: {...}, bus_type: ..., seed: 42
participants:
  - role: driver
    vehicle: vehicle.lincoln.mkz_2020
    input: keyboard        # keyboard | wheel | autopilot
    view: driver           # driver | chase | hood
    spawn: {lat: 51.44453, lon: 5.47883}   # optional; also heading (compass degrees); else a random lane
pois:
  - {name: eindhoven_centraal, lat: 51.4433, lon: 5.4797, heading: 0, radius_m: 10}   # heading, radius: optional
logging:
  radius_m: 150            # AI actors within this distance of a participant are logged every frame
  # udp: {host: 127.0.0.1, port: 40131, interval: 0.2}, carla_recorder: true, frames_every_s: 0
trials:                    # run in order; each may override simulation, traffic, participants, logging
  - {duration_s: 300}
  - {duration_s: 300, simulation: {weather: WetCloudySunset, sun_altitude: 4}, traffic: {cars_per_hour: 3600}}
```

Every trial writes its merged configuration to `config.yaml` next to its logs, so a trial can always be traced
back to the exact settings it ran with.

## Scene assistant: describe the experiment in words

For people who know their research question but not the simulator. You chat with a language model on a page in your
browser: say what you want to find out, answer its questions, and watch the scene appear on a map of the real street
beside the chat. **Save** gives an ordinary [experiment file](#experiment-files), which you run like any other. You
write no code and no YAML.

**Use it** to set up a study on a street (people crossing in front of a self-driving car, driving, or riding along), on the
water ([steering a ship](#steering-a-ship), standing on a ship's deck) or with [drones](#drones), with conditions to compare.
If your place has no map yet, it orders one for you. **Do not use it yet** for the
[digital twins](#the-eindhoven-digital-twin); for those, start from one of the files in [`experiments/`](experiments).

**Where it runs.** The page needs no graphics card and no CARLA, so you can prepare an experiment on a laptop (Windows,
Linux or macOS). Running the experiment needs the PC with CARLA ([Quick start](#quick-start)).

### Set it up (once)

1. Install Coupled CARLA: [set up once](docs/make_a_map.md#set-up-once), steps 1 to 3.
2. Open a terminal in the `coupled-carla` folder and switch its Python on, in every new terminal:
   `source .venv/bin/activate` (Windows: `.venv\Scripts\activate`). The commands below assume this.
3. Have a map of your place, or let the assistant order one: name the place, look at the order that appears on the page and
   press *Build this map*. It takes some minutes. `python -m coupledcarla.mapmaker --web` does the same without the
   assistant ([Make a map of any place](#make-a-map-of-any-place)). Twins are not offered.
4. Give it a language model. Start the assistant (next step), press **Models** at the top of the page and choose:
   - **A company's, with your key:** Claude, Gemini, OpenAI, Mistral or OpenRouter. The window says where to get a key.
     Paste it and press *Try and keep*.
   - **Your own, free and without a key.** Install [Ollama](https://ollama.com), get a model that can use tools
     (`ollama pull qwen3.8:27b`: 19 GB, for a graphics card with 24 GB; there are smaller ones, which make more
     mistakes) and press *Use*. For LM Studio, vLLM or llama.cpp, fill in the address of your server.

   Either way it first asks the model a small question that needs a tool, and keeps the key or address only when that
   works. Without the page: `python -m coupledcarla.assistant --connect gemini` (or another name from
   [the table below](#choose-a-language-model)).
5. `python -m coupledcarla.assistant --check` says which maps and which language model it found, and what is missing.

### Use it

```bash
python -m coupledcarla.assistant        # opens http://127.0.0.1:8795 in your browser; Ctrl+C in the terminal stops it
```

1. **Describe the experiment** in your own words, for example: *"I want to know if people cross earlier when a
   self-driving car shows a message that it stops. Somewhere in Eindhoven near the station."*
2. **Answer its questions**, by typing or by clicking one of the suggested answers. It picks the street, places the car
   and the participant so that they meet, and sets up the conditions.
3. **Look at the scene** on the right: the picture from above (*Close-up* or *Whole map*), the list of what is in it,
   the facts about the place, and what the assistant assumed for you.
4. **Change it by saying so**: *"Make the car blue"*, *"at night in rain"*, *"add trials where the car does not
   stop"*, *"leave the traffic out"*. *Undo* takes back its last turn, *Start over* empties the scene.
5. **Press Save.** The page shows the file, `experiments/assistant/<name>.yaml`, and the commands to run it.

<p align="center"><img src="docs/img/assistant_scene.png" width="420" alt="A street from above: the car av1 drives along Stationsplein, the participant ped1 crosses in front of it"></p>

*The scene from above, as the page shows it, from a conversation with Qwen3.8 27B on our own machine: the self-driving
car `av1` and the participant `ped1` on Stationsplein, Eindhoven. Map data © OpenStreetMap contributors.*

### Run what it made

On the PC with CARLA. If you prepared it on another computer, copy the experiment file and the map's folder
`maps/<map>/` to the same places there.

```bash
python -m coupledcarla.validate experiments/assistant/<name>.yaml               # check the file
python -m coupledcarla.run experiments/assistant/<name>.yaml --local            # first a trial run: robots play the participants
python -m coupledcarla.run experiments/assistant/<name>.yaml --participant 1    # then participant 1, in their own trial order
python -m coupledcarla.station --role ped1                                      # their screen, in a second terminal
```

Everyone who takes part on foot or as a passenger sits at a *station*, started with the last command and the name they have
in the scene; on another computer add `--host <address of the CARLA PC>` ([Coupled experiments](#coupled-experiments-phase-2)).
Somebody who drives alone needs no station: they drive in the window that `run` opens. The results are in `logs/`
([Logging and data](#logging-and-data)).

### What it can do

| It can | It cannot yet |
|---|---|
| use every map that is [already built](#make-a-map-of-any-place), and order a new one, which you start with a button | make a digital twin |
| self-driving cars at one speed that may stop for people, with message displays | cars that turn off at a junction or change speed on the way |
| people who cross, walk or stand; participants on foot, driving, or as passengers | place single cyclists or objects |
| ships along a harbour's fairway or across it, steered by a participant or not, by the collision rules or not, [sending their tracks](docs/connected.md#on-the-water-ships-that-send-their-tracks) or not; passengers on deck | know how deep the water is |
| small boats (water taxi, rubber boat, motor yacht, sailing yacht, rowing boat, uncrewed workboat), [delivery robots and e-scooters](#delivery-robots-e-scooters-and-small-craft) | give each robot a route of its own |
| drones that hover, patrol, deliver or fly as a swarm; a participant who flies one | plan a drone's route point by point |
| surrounding traffic, weather, conditions, repeats and their order | start the simulator, or look at the scene in CARLA |

You can always go on by hand: the saved file is plain YAML ([Experiment files](#experiment-files)).

### Choose a language model

**On the page:** *Models* connects a service or your own model, tries it, and takes keys away again (*Forget*). The menu
beside it lists the models that can be used now and switches between them, also halfway through a conversation. Your
choice is kept for the next time.

**In the terminal:** `--connect SERVICE` asks for the key (nothing is shown) or the address, `--test` asks the model a small
question that needs a tool, `--list` prints what can be used now, and `--model` picks one for this time, e.g.
`--model ollama:qwen3.8:27b` or `--model openai`.

| Service | What | What you need |
|---|---|---|
| `ollama` | a model on this computer, with [Ollama](https://ollama.com) | a model that can use tools, better one that also sees pictures. Ollama on another machine: its address as `assistant_ollama` in `config` |
| `local` | any server with the OpenAI chat API: vLLM, LM Studio, llama.cpp | the server with tool calling on; its address as `assistant_server` in `config`, e.g. `http://127.0.0.1:8000/v1` (the usual ports on this computer are tried without it) |
| `claude` | Anthropic | a key from [platform.claude.com](https://platform.claude.com) (`anthropic_api_key`). In an environment from before 2026-12-27 also `uv pip install "anthropic>=2.25"` |
| `openai` | OpenAI | a key from [platform.openai.com](https://platform.openai.com) (`openai_api_key`) |
| `gemini` | Google | a key from [aistudio.google.com](https://aistudio.google.com/apikey) (`gemini_api_key`). There is a free tier; what you send on it may be used to improve Google's products |
| `mistral` | Mistral | a key from [console.mistral.ai](https://console.mistral.ai) (`mistral_api_key`) |
| `openrouter` | OpenRouter: many companies' models with one key | a key from [openrouter.ai](https://openrouter.ai) (`openrouter_api_key`) |

Keys are kept in [`secret`](#the-config-and-secret-files) on this computer (never in git), are sent to their own service
only, and are never shown again. The name in brackets is the key's entry there, if you prefer to fill in the file.

Add a name for one model of a service: `openai:gpt-6.2-sol`. Without `--model` it takes `assistant_model` of `config`,
else the first service with a key, else a model on this computer. Tried so far with a real model: Qwen3.8 27B on vLLM,
connected on the page. Claude, Gemini, OpenAI, Mistral and OpenRouter have answered this program, but only to turn down a
made-up key: no conversation with them has been tried yet, nor one with Ollama (2026-12-27).

### Good to know

- **Check what it tells you.** It can misunderstand you, and it can be wrong about a place: Qwen3.8 27B once called a
  one-way street two-way. The box "The place, from the map" and the same lines in the saved file are written by the program
  itself; trust those over the conversation. Read the list of assumptions too, and do the trial run before you invite
  participants.
- **What it may do.** The language model writes no code and no files. It can only call the 25 actions
  in `assistant.py` (find a street, add a car, set the weather, ...), each of which is checked; positions come from
  the map's own streets and water, not from the model. A new map is built only when you press the button. The experiment
  goes through `coupledcarla.validate`, and Save says so when an error is left.
- **What is sent.** With a model on this computer nothing leaves it. Otherwise your messages, the scene and its pictures
  go to the service or machine you chose, and its rules on keeping them apply (Anthropic keeps them for 30 days with
  Claude Opus 5.6); the page says at the bottom who gets them. Nothing that participants do is sent; do not type their
  personal data. The page itself listens on this computer only.
- **Looking up a place** for a new map sends its name to OpenStreetMap's search, and building it downloads open data of the
  place, as the map maker always does.
- **Cost.** A model of your own costs nothing to ask. For Claude the page shows what the conversation has cost so far;
  the other services show it on your account with them.

| Problem | What to do |
|---|---|
| The page says it needs a language model | press *Models*, or `python -m coupledcarla.assistant --connect` with a service's name |
| "Did not use the tool it was asked to use" | the model cannot build scenes: choose another, or switch tool calling on in your server (vLLM: `--enable-auto-tool-choice` and a `--tool-call-parser`) |
| Your place is not found | it has no map yet, or only a twin: ask the assistant to order a map of it ([step 3](#set-it-up-once)) |
| The model stops halfway or gives odd answers | say it again in simpler words, press *Undo*, or choose a larger model in the menu |
| "Saved, but it cannot run yet" | the page lists the errors; paste them into the chat and ask it to fix them |

## Participants, inputs and views

| Input | What it does |
|---|---|
| `keyboard` | W/S or arrows to drive, A/D to steer (rate-limited), Q reverse, Space hand brake, Z/X blinkers, R puts the car back on the nearest lane, Esc ends the trial. |
| `wheel` | Logitech G25 (or a similar wheel) via [`steering_wheel.py`](coupledcarla/inputs/steering_wheel.py): steering with a 7:1 ratio, pedals, shifter, and force feedback modelled on a real car (aligning torque from tyre slip, speed-dependent power steering, road rumble, collision jolts). The keyboard keys above still work. |
| `autopilot` | SUMO drives the car (`simulation.autopilot: sumo`, the default; `sumodriver.py`) with the traffic's rules, along `route: [[lat, lon], ...]` or to `destination: {lat, lon}`, else to random destinations; the bridge moves the CARLA car. A bicycle blueprint (`vehicle.gazelle.omafiets`, `vehicle.bh.crossbike`, `vehicle.diamondback.century`) rides as a SUMO cyclist: bike lanes, cycle tracks and contraflow bike lanes, routes for bikes, the traffic's cyclist type (the Delft clip follows one); `speed_kmh` caps the participant's speed (a cyclist at the place's measured pace). `autopilot: carla` keeps CARLA's BasicAgent on random lanes (take-over bots always use it). |

Views: `driver` (left-hand-drive seat, eye height), `hood`, `chase`. With a window (keyboard, wheel) the view is
shown in a pygame window with a HUD (speed, time, next light).

<details><summary><b>Spawning and VR</b></summary>

Spawning: a `spawn: {lat, lon}` snaps to the nearest driving lane (1.5 m off for the Eindhoven example);
without it a random driving lane outside junctions is used. A car that leaves the road (falls onto the ground
plane) is logged (`left_road`) and, for the autopilot, put back on the nearest lane (`reset_to_lane`).

**VR.** `view: vr` (or `--display vr` at the station) shows a station's view in a headset through OpenXR
(`pip install -e ".[vr]"`; `python -m coupledcarla.vrxr` checks the headset). The station renders two cameras at the
participant's eyes, 63 mm apart (`vr.ipd_mm`), moved every tick from the head pose on the seat's eye point and
predicted ahead by the measured latency; in-car displays are drawn in each eye, the station's text on a panel 1.5 m
ahead, and head pose and motion-to-photon are logged per frame. CARLA renders each eye as a camera, so expect about
45 Hz images that the runtime reprojects to the headset's rate (on CARLA 0.9.16 two 960x1056 eyes cost 13 ms of
server time; pose to images 30-70 ms). Tested with a simulated headset (Monado); a real headset is still to be
tried. Install per headset and numbers: [lab guide, VR stations](docs/lab_guide.md#vr-stations).

</details>

## Coupled experiments (phase 2)

Several humans and AI participants share one world, as in coupled-sim. The **host**
(`python -m coupledcarla.run`) owns the CARLA world, SUMO, the AI agents and the log; each human sits at a
**station** (`python -m coupledcarla.station`) on any machine of the LAN.

```mermaid
flowchart LR
  subgraph HOSTM["Host machine"]
    HOST["host: coupledcarla.run<br>world, SUMO, AI agents,<br>eHMI, yielding, log"]
    CS[("CARLA server<br>2000-2002")]
    HOST <--> CS
  end
  ST1["pedestrian station"] -- "control 2100" --> HOST
  ST2["AV passenger station"] -- "control 2100" --> HOST
  ST3["driver station<br>G25 wheel"] -- "control 2100" --> HOST
  ST1 -- "own camera + controls" --> CS
  ST2 -- "own camera" --> CS
  ST3 -- "own camera + controls" --> CS
```

<details><summary><b>Stations, roles, AI participants, eHMI, the crowd, latency and logging</b></summary>

- **Stations** connect twice: to the CARLA server, to render their own camera and apply their own controls
  directly (no detour through the host), and to the host's **control channel** (TCP, JSON lines, port 2100) for
  everything else: their role and actor, trial start and end, visual-sync flashes, eHMI commands, round trips.
  The host waits for every `station: true` participant before a trial starts; stations stay connected across
  the trial sequence (each trial runs in a fresh child process, see [Lessons learned](#lessons-learned-gotchas)).
- **Roles** (`participants[].kind`): `driver` (a manual car: keyboard or G25 wheel, R puts the car back on its
  lane), `pedestrian` (a walker: W/S/A/D, mouse or arrows to look, Shift to run; camera at eye height) and
  `av_passenger` (rides in a scripted AV, front passenger seat; keys 1-9 choose the eHMI message, 0 switches it
  off). Pilots of [drones](#drones), and a [ship's](#steering-a-ship) helm (`ship`) and
  [passenger](#a-passenger-on-board) (`ship_passenger`) are kinds too. Every station has F for a visual sync and Esc to leave.
- **AI participants** (`agents`, [`coupledcarla/ai.py`](coupledcarla/ai.py)):
  - `kind: car`: follows a route through lat/lon points, planned on the lanes, at a speed profile set by
    **triggers** along the route, after coupled-sim's SpeedSettings: `{at: [lat, lon] | at_m: metres,
    speed_kmh, accel, yield_s, blinker: left|right|hazard, ehmi: state}`. It stops for SUMO red lights and, with
    `yield_to_pedestrians`, for pedestrians (human or AI) in its path, braking to rest ~4 m short and holding
    until the path has been clear for 0.8 s. Its eHMI is `manual` (set by an AV-passenger station or by
    triggers), `auto` ("I'M STOPPING" while it yields, "DRIVING" otherwise) or `off`.
    Cars released at set times (`start_s` or `arrive`, `start_at_m`, `end_before_m`, `follow_vehicles`): see
    [Gap acceptance](#gap-acceptance-controlled-gaps-and-the-critical-gap).
  - `kind: walker`: walks a path of lat/lon points (`speed`, `start_s`, `loop`) with direct walker control,
    so it needs no CARLA navigation mesh.
- **eHMI** states and colours are configurable (`ehmi.states`), and so is where a car shows them
  (`ehmi.slots` for every car, `agents[].ehmi_slots` per car; coupled-sim had top and hood slots):

  | Slot | What | Read by |
  |---|---|---|
  | `front` (default) | light bar across the front, the text above it | someone in front of the car |
  | `rear` | the same on the back | a cyclist or driver behind |
  | `roof` | a light ring round the roof, the text on all four sides | anyone around the car |
  | `road` | the text projected on the road 3 m ahead | a pedestrian about to cross |
  | `eyes` | two eyes on the front whose pupils follow the nearest pedestrian (within 40 m), in the state's colour | eye contact with the AV ("eyes on a car") |

  CARLA renders debug *text* only in the spectator view, so the text is drawn with debug *lines* in a small
  line font, which every camera sees. The Eindhoven crossing's AV uses `[front, roof, road, eyes]`.
- **Eye contact** (`eye_contact: {angle_deg: 20, distance_m: 30}`): the host logs `eye_contact_start` and
  `eye_contact_end` whenever a pedestrian and a vehicle face each other within the angle and distance, with
  both angles. A pedestrian station sends where its camera looks; a vehicle faces along its heading (no head
  tracking yet, so for a driver this is "the car points at the pedestrian").
- **Pedestrian crowd** (`traffic.walkers`, `coupledcarla/crowdpeds.py`, [`experiments/eindhoven_crowd.yaml`](experiments/eindhoven_crowd.yaml)):
  pedestrians near the participants who behave like the real pedestrians of the map's country, calibrated with
  [CROWD](https://github.com/crowd-dataset/crowd) (dashcam videos from 238 countries with automatic pedestrian
  tracks). `count: auto` gives `walkers_per_km` (14) per km of kerb, scaled by CROWD's pedestrians per minute of the
  city (else country, continent, world: 18.1) and its night/day ratio. 14 makes a car at an urban 25 km/h meet about
  as many walkers a minute as CROWD's dashcams count (with 8 the re-filmed twin clips saw about half: Eindhoven 8.7
  against 15.8 a minute); `tools/crowd_seen.py` measures a trial's rate against CROWD. When a participant drives,
  the crowd follows it in a rolling window (`traffic.walkers.window`, `coupledcarla/crowdwindow.py`, on by default):
  walkers at that density only on the kerbs within 50 m of its route from 50 m behind the car to 300 m ahead (a
  person at the wheel, without a route: within `radius_m`), and a walker left behind, out of everyone's sight, is
  planned anew in the window's last 100 m (at least 60 m from any participant), groups together. The cap
  `max_count` (80) bounds the cost (about 0.4 ms per walker per tick); spread over the whole route it left the
  driver too few to meet (Eindhoven twin, 110 s drive: 80 walkers over 18 kerb-km, 10.0 met a minute against
  CROWD's 15.8); the window spends it where the car is (17 walkers on 1.4 kerb-km: 18.9 a minute at the drive's
  33 km/h, as the 2 x density x speed estimate above predicts; 17.4 on a 300 s drive; Shibuya 22.4 against Tokyo's
  25.4). Kerbs are added along the route when it runs past the prepared ones (a SUMO driver's next random
  destination). Walkers near a participant on foot stay put;
  `window: {enabled: false}` plans once along the route as before. The walkers look like the people of the place
  (residents and visitors, from census and tourism data; [who the pedestrians are](#who-the-pedestrians-are)).
  Speeds are the place's median crossing speed
  and quartiles (crowd-city). Walkers cross `crossings_per_km` (2.0) times per km, scaled by the share of tracked
  pedestrians that crossed; a crossing is mid-block with the country's measured share (crowd-jaywalking: Japan
  0.45%, France 1.5%, Netherlands 7.1%, Vietnam 30%, Bangladesh 77%; modelled from pedestrians per minute
  elsewhere, a weak fit), else at the nearest OSM crossing, else at the junction. At the kerb a walker waits for the
  HCM critical gap (width / speed + 2 s, shrinking to 60% after a minute); at a marked crossing it also steps out
  when every approaching car can still stop. On the road, SUMO traffic and scripted cars yield to them
  (`crowd_crosses` events). Walkers start where Overture places, bus stops and open pedestrian counts (NYC DOT,
  City of Sydney) are dense. `behaviour: off` keeps the old crowd that never crosses. Not CARLA's walker AI:
  CARLA 0.9.16 serves no navigation mesh for an OpenDRIVE world. `python tools/crowdpeds_check.py <experiment>
  [--sumo]` shows a map's plan:

  | Map | Walkers | Speed (m/s) | Crossings/km | Mid-block share |
  |---|---|---|---|---|
  | Eindhoven | 41 | 1.35 | 2.2 | 7.1% (measured) |
  | New York (Midtown) | 67 | 1.29 | 4.3 | 0.6% (modelled) |
  | Cairo (Tahrir) | 76 | 1.36 | 1.2 | 4.7% (modelled) |
  | Tokyo (Shibuya) | 80 | 1.30 | 6.1 | 0.45% (measured) |
  | Sydney (CBD) | 28 | 1.40 | 1.6 | 0.5% (modelled) |

- **SUMO traffic yields to pedestrians**: SUMO vehicles near a pedestrian brake for one in their path and drive
  on when it is clear (`sumo_yields` events). SUMO itself only yields to persons on crossings, and CARLA
  pedestrians are not in SUMO.
- **Visual sync**: `coupling.visual_sync_at_s` (or F at any station) shows a red bar on every station for 1 s
  and logs `visual_sync` with the frame, to align screen recordings, eye trackers or physiology afterwards.
- **Latency**: the host sends every tick's frame number and wall time to the stations; each station estimates
  the clock offset to the host from its pings (the shortest round trip, as NTP does) and measures, on the
  host's clock, when it saw that frame's world snapshot (`tick_to_station_ms`) and when that frame's camera
  image arrived (`tick_to_image_ms`). Per frame in the station CSV, as median and 95th percentile in the
  `station_stats` events and in `summary.json`. Display lag (monitor, VR headset) comes on top; a photodiode
  on the visual-sync bar measures it.
- **Logging**: agents get rows every frame (`kind = agent`, with an `ehmi` column), and the events include
  `station_joined`, `station_left`, `station_stats` (round trip to the host and rendered fps, every 5 s),
  `ehmi` (with who set it), `trigger`, `agent_stops` / `agent_goes` (with the reason), `agent_starts` (a car
  released at its time), `sumo_yields`,
  `visual_sync`, and `collision` for every participant and agent. Each station also writes
  `logs/stations/<role>_<time>.csv`: one row per rendered frame with wall-clock time, CARLA frame, simulation
  time, round trip, visual-sync flag, speed and eHMI.

</details>

### Busy and scramble crossings

`traffic.walkers.crossings` (`coupledcarla/scramble.py`, `pedsignals.py`; on whenever the crowd is): every
signalised junction near the participants and their routes is a crossing site with a crowd of its own, which waits
at the kerbs while the cars have green and crosses in waves on the walk signal. A scramble junction (OSM
`crossing:scramble=yes`, as at Shibuya; a twin without `map.osm` asks Overpass once and caches
`real/osm_crossings.json`; or a light whose programme has an all-red phase of 15 s or more) is crossed in every
direction at once, both diagonals included.

**All details: [docs/crossings.md](docs/crossings.md)** (signal phases, crowd density, logs, measurements in Shibuya, walkers that fell or got stuck).

### Cars and ships that tell each other

A yielding automated vehicle speaks for itself only: its display can invite somebody to cross while another car still comes
in the next lane. With `ehmi_strategy` on a car (`now`, `sense`, `connect` or `cooperate`) it holds the invitation back until
the other lanes allow it, or asks connected cars to stop too. On the water `ships: {intent: share}` lets ships send the
track that they are going to sail, so that they stop giving way to meetings that a bend only suggests. In SUMO, in 248
streets of 31 cities, another vehicle contradicted 29.5% of the invitations of a car that invites as soon as it brakes, 7.3%
when it watches the other lanes with its own sensors, and 0.0% when all cars are connected and stop when asked. Try
[`eindhoven_ehmi_link.yaml`](experiments/eindhoven_ehmi_link.yaml) and
[`hoek_van_holland_intent.yaml`](experiments/hoek_van_holland_intent.yaml).

**All details: [docs/connected.md](docs/connected.md)** (settings, what is assumed, results in 31 cities and on 400 waterways).

### Emergency vehicles and rescue craft

An ambulance, police car or fire engine can drive through the traffic with blue lights and siren (`emergency:`). SUMO's
traffic moves aside, lights can turn green ahead of it, people wait at the kerb, and a scripted automated car can pull over
and show MAKING WAY. On the water a lifeboat, police boat or fire boat can be called to a place or to a ship that has run
aground, and keeps station beside her while other ships give her room. The log and the analysis show when each participant
could hear and see it and how they reacted. All of it is off by default. Examples:
[`eindhoven_emergency.yaml`](experiments/eindhoven_emergency.yaml),
[`hoek_van_holland_rescue.yaml`](experiments/hoek_van_holland_rescue.yaml).

**All details: [docs/emergency.md](docs/emergency.md)** (settings, how others make way, what was measured and what is assumed).

### Delivery robots, e-scooters and small craft

Small road and water users can join a trial. Delivery robots drive on the pavements, wait at the kerb for a gap or a green
light, let people pass and show their state on a small display. E-scooters ride among SUMO's cyclists, as a share of them or
scripted; CARLA has no scooter mesh, so they look like bicycles. On the water there are a water taxi, a RIB, a private motor yacht, a sailing yacht
that tacks, a rowing boat and an uncrewed workboat, with the collision rules, lights, sound and logs like the ships. All are
off by default. Examples: [`eindhoven_robots_scooters.yaml`](experiments/eindhoven_robots_scooters.yaml),
[`hoek_van_holland_small_craft.yaml`](experiments/hoek_van_holland_small_craft.yaml).

**All details: [docs/small_users.md](docs/small_users.md)** (settings, how they move and give way, what is assumed).

### Trams and ferries

With `map.trams: auto` a generated map gets its real tram lines from OpenStreetMap or the city's timetable feed: in the
street and on their own track, with stops, dwell times and the hour's frequency, optional priority at traffic lights, a bell,
and a body that bends in curves (boxes: there is no tram model, and no rails). A ship of the fleet with a `timetable:` is a
ferry: she leaves her berth on time, sails, gives way, comes alongside and goes back, and logs every delay. Examples:
[`portland_trams.yaml`](experiments/portland_trams.yaml), [`halifax_ferry.yaml`](experiments/halifax_ferry.yaml).

**All details: [docs/trams_ferries.md](docs/trams_ferries.md)** (settings, where the lines come from, what signal priority gains, limits).

### Remote participants in a web browser

A pedestrian, driver, cyclist, AV passenger or ship's helm can take part from home in an ordinary web browser, with nothing
to install: `station: remote` in the experiment. A gateway in the lab (`python -m coupledcarla.remote`) acts as their
station, sends its picture and sound, and adapts to the line. One-time codes, a connection check and fail-safe controls are
built in, and every second's delay is logged so that bad trials can be left out. Try the page without CARLA:
`python -m coupledcarla.remote --demo street` (or `bridge`). So far tested with the demo and a stand-in for CARLA.

**All details: [docs/remote.md](docs/remote.md)** (how to reach the page from outside, settings, lost connections, logs, privacy, measured delays).

### Running the Eindhoven crossing

[`experiments/eindhoven_crossing.yaml`](experiments/eindhoven_crossing.yaml): a straight two-way street east of
the station (OSM way 7157413, 392 m, no lights). The AV starts 130 m before the crossing at 30 km/h; the
pedestrian waits at the north kerb; the driver starts 38 m behind the AV; an oncoming AI car with an automatic
eHMI, two AI walkers and SUMO traffic fill the street; two trials (day, dusk).

```bash
# host (the machine with the GPU)
.venv/bin/python -m coupledcarla.run experiments/eindhoven_crossing.yaml
# one station per human, on any machine of the LAN (needs only the carla client, pygame, numpy)
.venv/bin/python -m coupledcarla.station --host <host ip> --role pedestrian
.venv/bin/python -m coupledcarla.station --host <host ip> --role av_passenger
.venv/bin/python -m coupledcarla.station --host <host ip> --role driver --input wheel
```

<details><summary><b>Stations on Windows, bots that wait for a car, and crosswalks</b></summary>

**A station on the Windows PC that runs the server: run it on Windows itself, not in WSL.** The camera images come
from the server raw; WSL's network bridge carries about 140 MB/s, which is 17-18 fps at 1920x1080 and 38 fps at
1280x720, while a client on Windows itself got 69 fps at 1920x1080 and 77 fps at 1280x720 from the same server (CARLA
1.0 package, Epic, RTX 5090, 2026-11-20, `tools/camera_stream_test.py`). The station shows each frame straight from
the camera's buffer (no copy per frame). Setup once (everything under `C:\cc58`, nothing system-wide: a Python 3.10
for the package's cp310 wheel, a venv with it, pygame, numpy, pyyaml, requests, pillow; needs uv), then run:

```bat
tools\station_win_setup.cmd
tools\station_win.cmd --role driver --input wheel --size 1920x1080 --fullscreen
```

The host (`python -m coupledcarla.run ...`) may stay in WSL on the same PC: with mirrored networking both reach
127.0.0.1. Keys (`secret`, or `%USERPROFILE%\.config\coupled-carla`) and `COUPLED_CARLA_MUTE` work the same.

`--input bot` runs a station without a human (the experiment's `bot` entry: the pedestrian's path and gaze
target, the passenger's eHMI schedule, the driver on autopilot), with `--headless --frames-every 0.5` to save
its view; `run ... --local` runs every station role as a bot on the host, for a quick test without stations.

**A pedestrian bot that waits for the car.** A fixed `start_s` makes a bot pedestrian step out at a set time,
whatever the car is doing. With `bot: {start: ...}` it waits at the kerb and steps off only once a watched car
says and shows that it yields, plus a human reaction time:

```yaml
bot: {path: [[lat, lon]], speed: 1.4, look: av1,
      start: {of: av1,                     # an agent id, or a participant's role
              ehmi: [yielding, go],        # eHMI states that count as "I yield" (any eHMI design or state names)
              decelerating: true,          # and the car slows (>= 0.4 m/s2 over 0.5 s) or stands
              reaction_s: [1.5, 0.3],      # reaction time after both cues: mean, sd (drawn, 0.8-2.5 s), or a number
              max_wait_s: 40}}             # crosses anyway after this long (logged)
```

A cue lost before the reaction time is over starts the wait again. The gate logs `crossing_cue`,
`crossing_cue_lost` and `crossing_start` (with the reason) to `events.csv`; it works for host bots (`--local`) and
station bots alike. The reaction time is the order of the crossing-initiation times measured for pedestrians
facing a yielding car with an eHMI in VR, test-track and Wizard-of-Oz studies (roughly 1-2 s after the car's
signal), not one study's value. A car with `yield_to_pedestrians` yields to such a waiting pedestrian too
(`yield_to_waiting`, default on): a pedestrian at the kerb within 5.5 m beside its route, within its braking reach
along the route (so a zebra just round a corner is seen), makes it brake gently (about 2 m/s²) to stop 2.5 m short
of the crossing point; `ehmi_when_stopped: go` shows GO AHEAD while it stands.

A real participant does not announce that they want to cross. Give their place `crossing_to: {lat, lon}`, the far
side of the road, and cars that yield treat them as waiting from the start of the trial until they have crossed:
the car brakes, and an `auto` eHMI says so, while they still stand at the kerb. Without it a car reacts only once they
step into its path. For somebody at the far kerb of a wide road give the car `yield_side_m`, a little more than the
distance from its lane to that kerb (default 5.5).

A bot AV passenger with
`bot: {ehmi: auto}` leaves the car's eHMI to the automation (yielding while it yields) instead of a schedule.
`experiments/eindhoven_crowd.yaml` and `eindhoven_station_ux.yaml` use it at the real zebra across Nachtegaallaan
at Parklaan, Eindhoven (OSM `crossing:markings=zebra`, a separate red cycle path beside it); the AV turns right off
Parklaan onto the one-way street and meets the zebra 13 m after the turn.

**Crossers use the placed crosswalk** (`coupledcarla/crosswalks.py`). A pedestrian bot (host or station) or a
walker agent whose first leg crosses a street walks on the crosswalk the map placed there, not on the raw points:
it waits on the landing just beyond the crosswalk's near end and walks to the landing beyond its far end; the rest
of its path is kept. The crosswalks are `carla.Map.get_crosswalks()`: the crosswalk objects `roadmarks.py` adds at
every mapped zebra on generated maps, the level's own on towns and twins. One matches when it runs across the walk
(within 35°), with the spawn at its near end and the first path point at its far end (within 6 m); the nearest
wins. An OSM crossing node is where a mapper clicked: the Nachtegaallaan node lies 1.4 m inside netconvert's
Parklaan junction, and the zebra 3.5 m down the street, with raised landings at both ends, while the pedestrian
spawned at the node in a junction corner with no pavement. `crossing: auto` (default) snaps when one matches,
`true` also warns when none does, `false` keeps the raw points (bot entry, or a walker agent's own key).

</details>

<details><summary><b>Test run and network</b></summary>

**Test run** (13 Nov 2026): host and CARLA on lin4080 (RTX 4080 SUPER, shared with another job); driver and AV
passenger stations on lin4080; the pedestrian station on a different PC (wsl5090, wired LAN), all as bots;
both trials:

| | |
|---|---|
| Stations | all three joined in ~3 s, rejoined for trial 2, left cleanly at the end |
| Round trip to the host | 0.3-20 ms (local stations), 12-23 ms (other PC) |
| Station frame rate | ~35 fps each (the host's tick rate) |
| Real-time factor | 0.69-0.70 (host plus three cameras at 50 Hz on the shared GPU) |
| AV | stopped for the pedestrian at 14.9 s, drove on at 19.5 s; eHMI yielding 13.0 s, go 16.0 s, driving 21.0 s (passenger station) |
| Oncoming AI car | stopped for AI walker 1 at 9.1 s, drove on at 11.8 s; its automatic eHMI followed |
| Collisions | 0 in both trials |
| Latency (rerun with the latency log, all stations local) | tick to station snapshot 0.1 ms; tick to camera image 106-197 ms median (CARLA renders and reads back a camera 4-6 frames after its tick) |
| Eye contact | pedestrian and AV from 29.5 m to 13.5 m; pedestrian and driver from 29.6 m to 20.3 m |

**Network**: stations need the host's ports 2000-2002 (CARLA) and 2100 (control) on a wired LAN. A station on
Wi-Fi (lin5080) could talk to the host but received no camera frames: its path dropped packets above ~1,350
bytes without telling the sender (a path-MTU black hole), so CARLA's image stream stalled. A remote station
receives its camera as raw images over the network (960x540 at 35 fps is about 70 MB/s), so gigabit Ethernet
carries about one full-HD remote station; CARLA's multi-GPU secondary servers, rendering on the station's own
GPU, are the next step for more.

</details>

## Phase 3: CARLA 1.0 and the Eindhoven digital twin

Phase 3 brings real looks: CARLA 1.0 on Unreal Engine 5.8 (Lumen, World Partition, the Digital Twin baker)
and Eindhoven built from Dutch national open data instead of OSM alone.

### Running on CARLA 1.0

Coupled CARLA takes the same experiment files on CARLA 0.9.16 and CARLA 1.0. CARLA 1.0 renamed or dropped
most vehicle blueprints; [`compat.py`](coupledcarla/compat.py) maps every 0.9 name used here to the closest 1.0
blueprint (by body type and size, then by `base_type`, then by wheel count) and logs each substitution once.
The SUMO conversion script that CARLA 1.0 no longer ships is vendored in `bridge/util/`. Set up a second
environment next to the 0.9.16 one:

```bash
# the CARLA 1.0 release package (CARLA_1.0.tar.gz, 14.1 GB; see the content pack section below), extracted
uv venv --python 3.12 .venv10
grep -v '^carla' requirements.txt > /tmp/req10.txt
VIRTUAL_ENV=.venv10 uv pip install -r /tmp/req10.txt <package>/PythonAPI/carla/dist/carla-1.0-cp312-cp312-linux_x86_64.whl
# env10.sh: CARLA_ROOT=<package>, SUMO_HOME, PATH and PROJ_LIB as in env.sh
bash tools/run_coupled_test.sh experiments/eindhoven_crossing.yaml env10.sh .venv10/bin/python
```

<details><summary><b>Graphics driver and source build</b></summary>

The 1.0 server needs a recent NVIDIA driver. With driver 560 (lin4080) it stops at start-up ("Vulkan device
could not be created at the project's supported feature levels"), even with only the NVIDIA Vulkan driver
visible; lin5080 (driver 595, RTX 5080) is the 1.0 machine.

**Source build (2026-11-14).** CARLA `ue58-dev` (38b72cc52) builds on lin5080 with the CMake presets in
about 15 minutes once the UE 5.8 engine fork is built (`cmake --preset Release`, then the `carla-server`,
`carla-client`, `carla-python-api-install`, `carla-unreal` and `carla-unreal-editor` targets; the venv needs
`build` installed). The server is the editor binary in `-game` mode; the first start spends a few minutes building
derived data. The first Coupled CARLA run on it: `eindhoven_centre.yaml`, 40 s, autopilot driver with SUMO traffic,
RTF 0.82, 0 collisions, every 0.9 blueprint mapped to a 1.0 stand-in. That run used `-nullrhi` (no rendering, so no
cameras or stations), because the RTX 5080 was full with other jobs. The real-world scenery has its own 1.0 mesh
catalogue ([Scenery on CARLA 1.0](#scenery-on-carla-10-and-on-baked-levels)). Install the 1.0 wheel after
`requirements.txt`, which pins `carla==0.9.16`.

</details>

### CARLA 1.0 release + content pack

CARLA 1.0 was released on 2026-11-17 (tag `1.0`). Its package
([`CARLA_1.0.tar.gz`](https://downloads.carlasim.com/Linux/CARLA_1.0.tar.gz), 14.1 GB; Windows: `CARLA_1.0.zip`)
ships Python wheels for 3.10 to 3.15 in `PythonAPI/carla/dist/` and installs [content
packs](https://carla-ue5.readthedocs.io/en/latest/content_authoring_packs/): cooked maps and assets that a package of
the same release mounts without being rebuilt. Coupled CARLA's own CARLA 1.0 content comes as packs, so the
official package is all you need to download besides them: one with the street content, which every map uses, and
one per baked twin, each with its OpenDRIVE, Traffic Manager cache and `Config/<Twin>-ATTRIBUTION.md`:

| Pack | What is in it | Size |
|---|---|---|
| `CoupledCarlaStreet` | everything under `/Game/CoupledCarla`: the Dutch sign faces, the regional street furniture, signal heads and paving that [street furniture](#street-furniture-that-looks-like-the-place-carla-10) places, the UK and Japanese signal poles, the lit regional lamps and CARLA's street lights as `blueprint.cc_*`, the quadrotor drones; by default also the CARLA meshes that Coupled CARLA places and the package lacks (below) | 1.21 GB (24 MB with `--carla-assets lamps`) |
| `CoupledCarlaEhvCentre` | the `EhvCentre` twin (Eindhoven city centre) | 1.83 GB |
| `CoupledCarlaTUeCampus` | the `TUeCampus` twin (the TU/e campus) | 0.70 GB |
| `CoupledCarlaShibuyaCrossing` | the `ShibuyaCrossing` twin (the Shibuya scramble crossing, Tokyo) | 0.83 GB |
| `CoupledCarlaZurichHB` | the `ZurichHB` twin (Zürich main station) | 0.81 GB |
| `CoupledCarlaSalamancaPlaza` | the `SalamancaPlaza` twin (Plaza Mayor, Salamanca) | 0.97 GB |
| `CoupledCarlaHelsinkiSenate` | the `HelsinkiSenate` twin (Senate Square, Helsinki) | 0.66 GB |
| `CoupledCarlaAmsterdamDam` | the `AmsterdamDam` twin (Dam Square, Amsterdam) | 1.22 GB |
| `CoupledCarlaNycMidtown` | the `NycMidtown` twin (Midtown Manhattan) | 1.51 GB |

```bash
# the official package, unpacked, and a client environment with its wheel
mkdir ~/carla-1.0 && tar xzf CARLA_1.0.tar.gz -C ~/carla-1.0 --strip-components=1
uv venv --python 3.10 .venv10 && grep -v '^carla' requirements.txt > /tmp/req10.txt
VIRTUAL_ENV=.venv10 uv pip install -r /tmp/req10.txt ~/carla-1.0/PythonAPI/carla/dist/carla-1.0-cp310-cp310-linux_x86_64.whl
# the packs (checksums, platform and base release are checked), then start the server as usual
.venv10/bin/python -m tools.content_pack install CoupledCarlaStreet-1.0.0-carla-1.0-Linux.tar.gz \
    CoupledCarlaEhvCentre-1.0.0-carla-1.0-Linux.tar.gz --server ~/carla-1.0
CARLA_ROOT=~/carla-1.0 .venv10/bin/python -m coupledcarla.run experiments/eindhoven_twin.yaml
```

<details><summary><b>How the packs are built and tested, and what they cannot carry</b></summary>

The packs are built on a CARLA 1.0 source build (tag `1.0`, with the editor) against the release's metadata
(`CARLA_1.0_release-metadata.tar.gz`, 2.5 MB, next to the package on the download page):
`python -m tools.content_pack build --carla <tree> --base CARLA_1.0_release-metadata.tar.gz`
([`tools/content_pack.py`](tools/content_pack.py); `--dry-run` prints each step). Nothing in a map refers to the
street content (Coupled CARLA spawns it by path at runtime), so the build first writes a holder level into the
street pack ([`tools/ue_pack_holder.py`](tools/ue_pack_holder.py)) that the cook follows. A pack fits only the
release it was cooked against: CARLA 1.0.1 means building them again. They are meant as assets of a GitHub
release of this repository (GitHub allows 2 GB per file); they are not published yet.

What a pack cannot carry is code, so three things need a CARLA build of your own: the `CoupledPhotoreal` plugin
(`map.photoreal`, Google's Photorealistic 3D Tiles; without it the twin is shown as baked, and the log says so),
the CarlaLight patch (`unreal/patches/`; without it lamps keep CARLA's default intensity instead of the
register's lumens) and the water-terrain patch (`unreal/patches/OpenDriveGenerator_WaterTerrain.patch`; without it
CARLA 1.0's generated terrain covers rivers and harbours, see [Scenery on CARLA 1.0](#scenery-on-carla-10-and-on-baked-levels))
and the lane-mark colour patch (`unreal/patches/MeshFactory_LaneMarkColour.patch`; without it a generated map's
carriageways get CARLA's yellow left edge line in every country). Without the street pack, CARLA's own lamps stand in for the regional ones and the regional
furniture is left out (`blueprint.cc_nl_*`, the drones and `/Game/CoupledCarla` meshes do not spawn on the bare
package).

The official package cooks only what its default maps (Town10HD, Town12, Town15) use: of the 1,557 CARLA meshes
Coupled CARLA's scenery catalogue and fallbacks name, 1,272 are not in it, among them most of CARLA's trees (on the
TU/e campus 4,496 of 9,310 placements, nearly all trees; in central Eindhoven 6,447 of 39,930). The street pack
therefore holds every CARLA asset Coupled CARLA spawns by path that the release did not cook (1,145 meshes found in
the 1.0 tree; the cook skips what the base already has), which makes it 1.21 GB. With CARLA's own `AdditionalMaps`
pack installed (the classic towns, 6.8 GB) 430 of the 1,272 come back; of the 842 still missing, 759 are 0.9 names
that CARLA 1.0 does not have and 83 are in the 1.0 tree (legacy trees such as `SM_PlatanusBase01`,
`SM_QuercusRubra01`, `SM_TreePine01_Lod1`, and two trash cans). With AdditionalMaps installed, build the street pack
with `--carla-assets additionalmaps` (0.37 GB: those 83 and what they use). Placements on missing meshes, measured
on lin4080: TU/e campus 4,496 of 9,310 on the bare package, 90 with AdditionalMaps; central Eindhoven 6,447 and 476
of 39,930; Shibuya 51 and 1 of 806. The scenery log line and the trial summary count the placements a server
refuses (`scenery_refused`, and `scenery_refused.json` in the trial folder names the meshes). CARLA 1.0 has no stand-alone traffic-light pole
(0.9's `SM_TrafficLight__VPole_Main` is gone), so the UK and Japanese heads bring their own poles, like the Dutch
ones.

**Tested on 2026-11-17** (lin4080, RTX 4080 SUPER): the official package installed both kinds of pack in under a second
(street) and 5.4 s (TUeCampus, 0.70 GB), checksums included, and its server came up in 10 s and reported client and
server 1.0. With driver 560 it stops at start-up like the source build above, so the trials below ran without
rendering (`-nullrhi`) until lin4080 got driver 580: then it renders (`-RenderOffScreen`, Epic). With
AdditionalMaps, the street pack and the redirector fix, 60 s trials with a driver camera (1280x720, a still every
15 s): TU/e campus RTF 0.546, Shibuya 0.471, 0 collisions, 0 scenery placements refused (4,996 and 645 placed).
60 s trials, autopilot driver with SUMO traffic: `Town10HD_Opt` RTF 0.995 and 0.996 (without and with the street
pack), 0 collisions; `TUeCampus` from its pack RTF 0.993, 0 collisions, Dutch signal programmes on 12 controllers,
1,613 scenery meshes near the participant. With the street pack 27 of the 29 `blueprint.cc_*` and street meshes spawn
on the official package (without it only CARLA's own lamps: 8 of 29); the two that do not are
`cc_photoreal_google` (code) and CARLA's `BP_StreetLight06_C`. With it the TU/e campus shows its 51 Dutch signal
heads and the Dutch sign faces (1,638 scenery meshes, RTF 0.987, 0 collisions); without it 55 sign meshes fall back
to CARLA's blank plates. With the UK and Japanese poles in the street pack, Shibuya's 129 heads are all Japanese ones
(they fell back to drawn heads before: CARLA 1.0 has no pole of its own); 60 s, RTF 0.829 (0.918 before, with drawn
heads; lin4080 was also busy, load 16), 0 collisions. `BP_StreetLight06_C` is in the release's own asset registry,
so a pack cannot replace it, yet the packaged server refuses it ("invalid actor description"); Coupled CARLA does not
use it (its lit lamps are 06_A, 03 and the regional ones). The packs were cooked on lin5080 in 35-42 s (street, 24 MB:
347 meshes, 352 materials, 22 blueprints; 3 min and 1.21 GB with CARLA's meshes) and
1-14 min per twin, 10-17 GB of memory each; all eight twins in one cook needed over 30 GB.

</details>

### Tested on CARLA 1.0

`python tools/test_carla10.py --port <port>` runs the features first built on 0.9.16 against a 1.0 server, one
short trial each, and prints a table ([results](docs/carla10_tests.md); `--launch CMD` starts and restarts the server
itself under a memory watchdog). On lin5080 (`ue58-dev` editor server, `-nullrhi`, 60 s trials, 2026-11-15) all 13
passed: the Eindhoven twin with `--local` bots, SUMO traffic, parked cars, snapped scenery, signals and CROWD
pedestrians (RTF 1.15 without real-time sleep, `carla_to_sumo` 0.9 ms per tick), `generate_opendrive_world` maps
(`eindhoven_centre` and a map-maker map), `--record-audio` for a driver and a pedestrian (exactly one step of
samples per tick), drones (3 deliveries, 4.4 ms per tick), real weather, night lights, winter trees, film cameras and
bot stations. A `-nullrhi` server refuses to stream cameras ("this server cannot render"); Coupled CARLA's cameras then
go on without images, so film keeps its camera path, timing grid and sound, and stations run and report why they
have no images. What needs frames (film images, station image rate and latency, drone FPV, night and winter
frames) runs on a rendering server with `bash tools/render_checks_carla10.sh`.

### The Eindhoven digital twin

The twin is built with CARLA's [Digital Twin pipeline](https://github.com/carla-simulator/carla-digitaltwins)
(`ue58-twins`), extended with Dutch open data in the fork
[bazilinskyy/carla-digitaltwins](https://github.com/bazilinskyy/carla-digitaltwins/tree/nl-data) (branch
`nl-data`; offered upstream as carla-simulator/carla-digitaltwins#122):

| Layer | Source | Resolution |
|---|---|---|
| Road network, signs, crossings | OpenStreetMap via Overpass (fetched in quarters when a server times out) | |
| Terrain | [AHN](https://www.ahn.nl) DTM via the PDOK WCS, heights in NAP | 0.5 m |
| Aerial photo (road surfaces, refinement, ground texture) | [PDOK Luchtfoto](https://www.pdok.nl/introductie/-/article/pdok-luchtfoto-rgb-open-) RGB, current year | 8 cm, resampled to 25 cm |
| Buildings | [3DBAG](https://3dbag.nl) LoD 2.2 (BAG footprints with AHN lidar roofs) | per building |

```bash
python -m twinmodel build --bbox 51.4360 5.4700 51.4500 5.4930 --name EhvCentre --out build/ehv_centre --profile nl_urban
python -m twinmodel bake-export build/ehv_centre EhvCentre
python TwinModel/tools/threedbag_buildings.py build/ehv_centre      # OSM boxes -> 3DBAG roofs
```

![Eindhoven centre twin: roads, junctions, signs and crossings over the PDOK aerial photo](docs/img/twin_eindhoven_centre.jpg)

*The Eindhoven centre twin (1.6 x 1.6 km, the same area as `eindhoven_centre.yaml`): 2,094 roads, 242
junctions and 1,578 signals over the 8 cm PDOK aerial photo; terrain from AHN (12.1-23.9 m NAP); the OpenDRIVE
validates in CARLA (98,920 waypoints). Bake input: 623 meshes, 0.9 M triangles.*

![The same blocks from OSM and from 3DBAG](docs/img/osm_vs_3dbag.png)

*Buildings near the Eindhoven crossing: OSM footprints extruded to a guessed height (left) and 3DBAG LoD 2.2
with the real roof shapes (right). The centre twin has 3,654 3DBAG buildings (274k triangles in 63 tiles).*

**Baked into a CARLA 1.0 level (2026-11-14).** Stage 3 of the pipeline imports the bake input into the UE 5.8
source tree as the World Partition level `/Game/Carla/Maps/Twins/EhvCentre/EhvCentre`, headless on lin5080 in
7 minutes: 623 Nanite meshes (roads, lane markings, kerbs and risers, sidewalks, crossings, parking, islands,
3DBAG buildings, ground) with CARLA's road, sidewalk, marking and facade materials, 400 vehicle spawn points, the
OpenDRIVE and the Traffic Manager cache next to the level; 65 MB of content.

```bash
UnrealEditor-Cmd <carla>/Unreal/CarlaUnreal/CarlaUnreal.uproject -run=pythonscript -unattended -nosplash -nullrhi \
    -script="<carla-digitaltwins>/TwinModel/ue/bake_level.py --manifest <abs>/build/ehv_centre/ue/manifest.json \
             --name EhvCentre --python-bin <venv with the carla 1.0 wheel>/bin/python"
```

<details><summary><b>Using the baked level, and why the map and SUMO's net come from its own OpenDRIVE</b></summary>

The baked level's folders (`Content/Carla/Maps/Twins/EhvCentre`, `Content/Carla/Static/*/Twins/EhvCentre` and the
level's `__ExternalActors__`) are plain uasset files: copied into another CARLA 1.0 tree (win5090) the level loads
there too, and `-DCARLA_MAPS_TO_COOK=.../Twins/EhvCentre/EhvCentre` cooks it into a package.

Coupled CARLA drives it with [`experiments/eindhoven_twin.yaml`](experiments/eindhoven_twin.yaml):
`map.opendrive` names the twin's OpenDRIVE (copy `build/ehv_centre/EhvCentre.xodr` to `twins/`) and
`map.carla_level` the level. `mapbuild` then makes the SUMO net from that same OpenDRIVE (so SUMO and the level
share their roads; the real bus lines and GTFS timetables are matched onto it as on any map), and the trial
loads the level by name instead of generating an OpenDRIVE-only world. First run, headless on lin5080 (no
GPU): 90 s, 35 SUMO vehicles shown in CARLA, 0 collisions, RTF 0.72 with the machine's other jobs running.

**The map must be built from the level's own OpenDRIVE.** Everything coupled-carla adds to a baked level (SUMO's
net, surface tiles, paving, parked cars, signs) comes from `maps/<name>/map.xodr`; the level drives on its own copy.
When the level is rebaked or carla-digitaltwins marks its paving afterwards, `twins/<Name>.xodr` goes stale (on
2026-11-24 a clinker tile stood 13 m up across the De Zaale passage, placed on a road the level no longer has).
After loading a level the run compares the server's OpenDRIVE with `map.xodr` (roads, lanes, junctions and the
paving mark; not the sign signals the bake drops) and stops on a difference, saving the level's copy as
`maps/<name>/level.xodr` (`map.level_xodr: warn` runs anyway). `python tools/level_xodr.py <experiment> --from
<the bake's input, e.g. EhvCentre_pave.xodr>` (or without `--from`: from a running server) replaces `twins/<Name>.xodr`
(old file kept as `.before-xodr-refresh`) and rebuilds the map; then run `tools/snap_scenery.py`. A package needs the
same file as `Content/Carla/Maps/Twins/<Name>/OpenDrive/<Name>.xodr` and `Content/Carla/Maps/OpenDrive/<Name>.xodr`.

**SUMO's net must be built from that same `map.xodr`** (`mapbuild.net_status`, `map.stale_net`). On 2026-11-28 the
twin maps of a render host paired 16-17 Nov SUMO nets with a 24 Nov `map.xodr` (copied in by hand): in the old
TU/e net De Zaale ended 21 m short, so SUMO planned 2,219 m (37 edges) for the clip's 326 m route and the car turned
round; the level check compares only the OpenDRIVE. Now every SUMO net build records the signature of the
`map.xodr` it came from (`net_source.json`); before each trial the run compares it (maps built before: the file
times) and, by default, rebuilds `geo.net.xml` (OpenDRIVE maps), `map.net.xml` and `transit.json` (`"warn"`,
`"stop"`: as named). `mapbuild --sumo-net` now rebuilds `transit.json` too (it names the net's edges; a stale one
stopped a retake on edge -85); lines and stops of a `transit.json` on edges the net lacks are left out with a
warning instead of failing the trial. Nets and `map.xodr` lose any `+geoidgrids=`/`+vunits=` in their PROJ string
(a hand-copied twin OpenDRIVE names `egm96_15.gtx`, which pyproj lacks offline; x, y do not need the vertical datum).
The SUMO driver's detour warning (route over twice the distance between its points) names a stale net as a cause. The check sits in `traffic.prepare`, so the SUMO-only tools (`traffic_check`, `signal_check`,
`counts_check`, ...) see the same net as a trial: until 2026-12-06 they ran on whatever net the map folder held, and a
Shibuya net from before netsmooth joined its junction lanes (a junction lane ending 56 m from its next lane) put a bus
56 m off its lane and crashed SUMO 1.28 at 216 s (`MSVehicle::getBackPositionOnLane`).
The same holds for `scenery.json`: one built before a scenery feature of the code (generated signage, 2026-11-28)
gets it before the trial (`map.stale_scenery`, [Scenery on CARLA 1.0](#scenery-on-carla-10-and-on-baked-levels)).
Checked on wsl5090's stale copies: the TU/e route 2,219 m / 37 edges -> 335 m / 4 edges; all four twins' nets and
transit rebuilt in under a minute each.

**Rendered on Windows (2026-11-14).** CARLA 1.0 also builds natively on Windows 11 (win5090: VS 2022, the
engine fork with `GenerateProjectFiles` and msbuild, CARLA with CMake and Ninja) and packages: a Shipping
server cooked with `-DCARLA_MAPS_TO_COOK=.../Town10HD_Opt+.../OpenDriveMap+.../TestMaps/EmptyMap+.../Twins/EhvCentre/EhvCentre`
(9.9 GB; copy the twin's `OpenDrive/` and `TM/` folders next to the package's `Content/Carla/Maps/Twins/EhvCentre/`,
since the cook stages only CARLA's own towns' OpenDRIVE). The packaged server starts in 30 s and uses 9.7 GB of RAM
and 2.6 GB of GPU memory (the editor in `-game` mode: 21.6 GB and 7.5 GB); at the twin it ticks in 15 ms, 16 ms with
a 1280x720 camera. A coupled trial with the client in WSL on the same machine (`server.host: 127.0.0.1`, mirrored
networking): 120 s, SUMO traffic on the twin, 0 collisions, but RTF 0.32: the server takes 16 ms of the 55 ms per
tick and the SUMO bridge's calls over the CARLA 1.0 API the rest (the same loop runs at 0.99 on 0.9.16), so the
bridge needs profiling on 1.0.

![The Eindhoven twin rendered by the packaged CARLA 1.0 server, with SUMO traffic](docs/img/twin_render_crossing.jpg)

*The baked Eindhoven twin in CARLA 1.0 on win5090: lane markings, a zebra crossing, yield signs, a CARLA traffic
light, snapped scenery, SUMO's bus, 3DBAG buildings with CARLA's plain facade material (the twin's facades are
slabs; `--buildings procedural` would use the modular facade generator).*

</details>

<details><summary><b>Styled buildings, real time, exposure and lit windows</b></summary>

**Styled buildings and the photo ground (2026-11-15).** `EhvCentre` is the styled twin: every 3DBAG building has a
facade style from its BAG construction year and use (brick of three periods, render, concrete and glass offices,
industrial cladding, shopfront ground floors, plain party walls) and a roof from the PDOK aerial photo. The ground
(open lots, courtyards, gardens, block interiors) carries the 8 cm photo too, one 2048 px texture per 250 m tile,
while roads, sidewalks and markings keep CARLA's materials. Trees and other objects standing more than 2 m above
the AHN terrain are replaced by the ground around them (the scenery places the trees in 3D), and cast shadows are
brightened (carla-digitaltwins `tools/ground_photo.py`, reusing coupled-sim's PDOK aerial-photo code). Baked in 5
minutes (peak 18 GB) with `bake_level.py --no-nav-build` and the two navigation builders run separately afterwards:
1,348 actors, 143 textured materials, 230 MB of content; [`experiments/eindhoven_twin.yaml`](experiments/eindhoven_twin.yaml)
drives it. A packaged server needs the scenery's folders in the cook (`+DirectoriesToAlwaysCook` for
`/Game/Carla/Static/Vegetation`, `StreetLight`, `Static`, `TrafficSign`, `Pole`, `Bicycle`, `Motorcycle`, and
`/Game/CoupledCarla` for the Dutch sign faces): without them trees render as black leaf cards and the lamp
blueprints do not exist. The procedural-facade variant (`--buildings procedural`) also bakes, but needs the
digitaltwins content (8.8 GB) in the tree that cooks it.

![The styled Eindhoven twin rendered by the packaged CARLA 1.0 server: brick and office facades, real trees, a zebra crossing and a yield sign](docs/img/twin_facades_trees.jpg)

**Real time on CARLA 1.0.** CARLA 1.0 builds rpclib without TCP_NODELAY (0.9.16's rpclib set it on both ends):
two fire-and-forget calls in a row (debug draws, `apply_control`, `set_light_state`) then hold up the next
blocking call (`world.tick()`) by about 40 ms, a delayed ACK. So the runner sends debug drawings, traffic-light
states and the spectator over a second connection (`coupledcarla/side.py`), and controls and light states of
participants, agents and crowds go with the bridge's one batch per tick. The bridge also caches its traffic-light
index and the light states it sets, subscribes SUMO vehicles outside CARLA to their position only, and snaps
CARLA-driven cars to SUMO lanes with its own lane index (`coupledcarla/lanesnap.py`: the same point as SUMO's
`convertRoad`, checked on 104,000 points, without its 1.6 ms scan). `simulation.profile: true` prints the
milliseconds per tick of each part of the loop. Eindhoven twin on lin5080 (`-nullrhi`, 60 s, headless): 18.9 ->
7.7 ms per tick, the client's own 15.0 -> 4.5 ms; RTF 1.06 -> 2.59. On Windows (win5090, the packaged server
rendering, client in WSL) a fire-and-forget batch before the tick still waited for the delayed ACK (43 ms per tick
against the server's 17 ms), so the bridge sends its batch with `apply_batch_sync`: the Eindhoven twin with
styled buildings and a 1280x720 camera then runs in real time, 13-14 ms per tick (the server 6-7 ms of it).

The rpclib stall is reported upstream as carla-simulator/carla#10305, with the two-line fix in
carla-simulator/rpclib#2 (tested in a CARLA ue58-dev build: 41 ms -> 0.2-0.4 ms; the server side alone is enough).

**Stations on the rendering server (2026-11-15).** The crossing study (`eindhoven_crossing_study.yaml`) with the host
in WSL and three bot stations (pedestrian, AV passenger, driver) against the packaged server on win5090: all three
joined within a second, ran the practice trial with responses and left cleanly.

**Camera exposure on CARLA 1.0 (2026-11-15).** CARLA 1.0's RGB camera has no exposure attributes: exposure comes
from a post-process profile (`Content/Carla/Config/PostProcess`), and every profile uses histogram auto exposure,
which adapts over consecutive frames. Cameras that rendered only every few seconds never adapted (a cloudy day
clipped 25 % of the frame to white, night was 99.7 % black). On 1.0 Coupled CARLA's cameras now render every tick
and keep frames at the requested interval, with `simulation.camera_profile` (default `Dashcam`, the best of CARLA's
profiles at the twin: day mean brightness 105-116 of 255 with nothing clipped, night 30 with 1 % crushed).

**Lit windows at night.** The twin's facades light their windows at night: CARLA's weather sets `NightFactor` (0 by
day, 1 by night, from the sun's altitude) in a material parameter collection, and the facade material
(`/Game/CoupledCarla/Materials/M_TwinFacadeNight`, a copy of CARLA's `M_GeneralMaster`) lights a window when its rank
in a night mask is below the lit share of its building's use times `NightFactor`, so windows come on one by one at
dusk and none are lit by day. The masks are drawn per facade style by carla-digitaltwins (8 x 8 windows, shifted per
building and wall); the shares by use are a plausible Dutch weekday evening, not measured (20:00: homes 52 %,
offices 12 %, shop windows 60 %, industry 8 %; `bake_level.py --window-hour H`). `tools/window_lights_check.py`
saves day, dusk and night frames to check it.

</details>

<details><summary><b>How close is the twin to the real street?</b></summary>

**How close is the twin to the real street? (`tools/realism_check.py`)** Real street-level photos with position and
heading from open sources that need no key: Panoramax (1,734 in the twin's box, CC BY-SA 4.0, mostly 360°
panoramas from a cyclist), KartaView (87, CC BY-SA 4.0) and Wikimedia Commons (218 with a camera heading, per-file
CC licences); 350 daytime views are kept. Each is rendered in CARLA at the same place, height, heading and field of
view under the real weather and sun of the photo's hour, both images are segmented (SegFormer-B2, Cityscapes), and
the layouts are compared (coarse and fine IoU, class areas, skyline) along with simple image statistics; photo
headings are often off by up to about 20°, so each view is also scored at its best alignment. The same metrics
between real photos set the scale: two photos of the same street 10-25 m apart reach a coarse IoU of 0.54 and a
skyline error of 3.8°, photos of random places 0.26 and 9.1°. CROWD's Eindhoven videos have no positions inside
the box (their GPS overlays stay on the ring roads), so they are not used. Photographers are credited in
`ATTRIBUTION.csv` next to the views.

```bash
python tools/realism_check.py prepare experiments/eindhoven_twin.yaml --labels   # photos (internet)
python tools/realism_check.py render  experiments/eindhoven_twin.yaml            # CARLA server, GPU
python tools/realism_check.py compare                                            # CPU: compare.csv, summary.json, sheets/
python tools/realism_check.py pairs   experiments/eindhoven_twin.yaml            # real-vs-real baseline
```

Results (2026-11-15, EhvCentre on the Windows package, 201 of the 350 views rendered; `logs/realism/summary.json`).
On a scale where 0 is a photo of a random place and 1 a second photo of the same street:

| Measure (best alignment) | Twin vs photo | Same street | Random place | Scale |
|---|---|---|---|---|
| Coarse IoU (road, sidewalk, building, vegetation, sky, ...) | 0.451 | 0.54 | 0.26 | 0.69 |
| Coarse pixel accuracy | 0.678 | | | 0.73 |
| Skyline error | 3.5° | 3.8° | 9.1° | 1.07 |
| Colour histogram similarity | 0.28 | | | -0.3 |

The layout of the street (where road, buildings, trees and sky are) is close to that of a real photo of the same
street, and the skyline as close as two real photos. What gives the twin away is the look: renders have half the
contrast (luminance spread 35 against 62) and a third of the fine detail (edge density 0.04 against 0.13), more road
and less greenery in view (33 % against 21 % road, 15 % against 22 % vegetation: street trees are smaller than the
real ones), and no parked or moving cars (0 % against 1 %: the render tool spawns none). KartaView's car-mounted
views score best (coarse IoU 0.50), Commons photos worst (0.28; often taken from squares and parks).

**Second round (2026-11-16, `tools/realism_window.sh`).** Each change was rendered at the same 349 views on the
Windows package and compared against the photos. Three changes went in:

- Trees in leaf: no leafless meshes for trees in summer (see Seasons).
- Cars in view: the render tool spawns parked cars and 20 moving cars per km of lane. At that rate 45 % of renders
  have more than 0.5 % car in view, against 58 % of photos.
- `CoupledReal`: a CARLA 1.0 camera profile fitted to the photos (`coupledcarla/lookfit.py` models the part of
  Unreal 5's tone mapping a profile controls; `tools/look_fit.py` fits it on half the views and scores it on the
  other half).

| Measure | Photos | Before | + trees in leaf | + cars | + `CoupledReal` | + overcast sky |
|---|---|---|---|---|---|---|
| Coarse IoU | | 0.440 | 0.441 | 0.439 | 0.435 | 0.429 |
| Skyline error (°) | | 3.73 | 3.63 | 3.67 | 3.77 | 3.83 |
| Colour histogram similarity | | 0.280 | 0.282 | 0.284 | **0.387** | 0.336 |
| Luminance mean | 105 | 119 | 119 | 118 | 88 | 83 |
| Luminance spread | 62.5 | 35.1 | 35.1 | 35.3 | 32.8 | 39.0 |
| Saturation | 0.235 | 0.182 | 0.191 | 0.186 | **0.238** | 0.285 |
| Edge density | 0.130 | 0.039 | 0.038 | 0.040 | 0.068 | 0.065 |
| Vegetation share | 0.216 | 0.137 | 0.150 | 0.151 | 0.167 | 0.176 |
| Vehicle share | 0.008 | 0.000 | 0.000 | **0.009** | 0.009 | 0.006 |

What each change did:

- The layout scores stay at the level of two real photos of the same street.
- Trees in leaf and cars bring greenery and vehicles closer to the photos. Cars now match.
- `CoupledReal` gives the biggest gain: the colours become clearly closer to the photos (0.28 → 0.39), saturation
  matches, and fine detail rises by 70 %. The fit predicted 0.43, and the renders came out darker than predicted
  (88 against the photos' 105).
- An overcast sky (`simulation.cloud_scale` 1.0) made it worse.
- Still missing: the contrast between sky and ground (spread 33 against 62), which no tone curve can add.
- Fitting again on all 349 views, from either set of renders, reaches the same colour score (0.38-0.39) only by
  giving up saturation for brightness, so `CoupledReal` stays as fitted.

Use it on CARLA 1.0 by installing the profiles on the server, `python tools/install_profiles.py --content
<CarlaUnreal/Content>` (or `--package <package folder>`), then setting `simulation.camera_profile: CoupledReal`.
CARLA reads a profile from `Content/Carla/Config/PostProcess/<name>.json` and, when the file is missing, keeps the
camera's built-in settings without a warning: until 2026-11-25 win5090's server had neither `CoupledReal` nor
`CoupledClean`, so cameras that asked for them rendered with no profile. A run that uses one of ours says so in its
log. Film cameras (demo videos) take `film.camera_profile`, not `simulation.camera_profile` (default Dashcam).
Our profiles let Lumen converge four times faster (scene lighting and final gather update speed 4) and leak 15 % of
the sky light into occluded corners (2026-11-29: after each turn of the camera the shaded facades of
twin_salamanca's narrow streets stayed near-black for about a second, until Lumen's surface cache caught up). The
package reads them as loose files: `install_profiles.py --package` is enough, no rebuild.

</details>

#### Camera look per place

<details><summary><b>Camera profiles and photo tone</b></summary>

**Provisional.** `simulation.camera_profile: auto` picks the profile fitted to the place's real photos
(`coupledcarla/data/postprocess/places.json`, by level, then country, else Dashcam, the same picture as without
`auto`). Experiment files the map maker writes ask for `auto`; the global default stays Dashcam. A fitted profile must
be installed on the server (`tools/install_profiles.py`). Measured on 40 frames of the 24 Nov twin clips (Dashcam) against the realism
pilot's real photos of each place, the renders are, at every place, flatter than the photos (95th percentile of
luminance 170-187 against 220-233, spread 35-48 against 58-60), lifted in the shadows (5th percentile 32-48 against
23-33), more saturated (0.24-0.32 against 0.16-0.25) and bluer (blue/green 1.02-1.21 against 0.93-1.00; Shibuya the
most). Fitted without a GPU (`lookfit`, unpaired: each frame against the place's pooled per-class statistics), the
profiles remove the blue cast and the extra saturation but not the missing highlights; on frames they were not
fitted to, the colour loss falls 15-20 % (Eindhoven, Salamanca) and 64 % (Shibuya). TUeCampus uses the Eindhoven
fit (its own ended on the fit's bounds). They are confirmed or replaced by `tools/colour_sweep.sh` (renders of the
frozen views with each profile, scored and compared with a baseline round on the same views and alignment).

**Photo tone for the realism renders (round 77).** `tools/realism_check.py render` uses `--profile DashcamPhoto` by
default (rounds up to 76: `Dashcam`). On round 76b's 220 street views the Dashcam renders were flat against the photos
at every place: luminance spread 37 against 60, 5th percentile 61 against 26, 95th 189 against 227, the sky 165 against
229 and three times as saturated, bluer overall (blue/green +0.10). The causes are in the profile: local exposure
(highlight contrast 0.5) holds the sky and bright facades down, colour contrast 0.9 with film toe 0.4 and bloom 1.2 lift
the blacks, and its 6000 K white balance turns daylight blue. `DashcamPhoto` keeps Dashcam's lens (fringe, grain,
vignette) and changes the tone: highlight contrast 0.75 (brighter sky and sunlit facades), shadow contrast 0.7 (a
phone's local tone mapping; without it the shaded canyons of ShibuyaCrossing went black), colour contrast 1.1, toe 0.5,
saturation 0.85, bloom 0.3 and 6500 K; its auto exposure adapts at 10 EV/s (Dashcam 2), as each still jumps to a new
view with 30 ticks to settle. `CoupledPhoto` is the same tone on `CoupledClean` (no lens effects, auto exposure at 2
EV/s so video does not pump), and film cameras get it when `simulation.camera_profile` is `DashcamPhoto`. Install both
with `tools/install_profiles.py`. Weather: on CARLA 1.0 the cloudiness now follows the measured sunlight
([weather](#real-world-scenery-terrain-and-weather)), so an overcast hour gets CARLA's grey overcast deck instead of a
flat, blue, skylight-lit scene. The renders also take the sun of the photo's own instant (Mapillary and Panoramax carry
it; KartaView and Commons only a local clock, now read in the place's time zone): until round 77 a time outside the
Netherlands went through solar time, which put the sun of Salamanca's KartaView photos 2.4 h off. Round r77l (all three
changes, the 220 r76b views of four twins): the median luminance spread went from 37 to 52 (photos 60), the 5th
percentile from 61 to 32 (26), the 95th from 189 to 207 (227), the sky from 168 to 191 (231) with its saturation halved,
and the colour-histogram similarity to the photo rose on every place (+0.05 to +0.11, intervals above 0). The spot score
stayed within noise except TU/e's photo set (-0.0037 [-0.0072, -0.0005]): the segmenter and DINO read the darker, more
contrasted frames slightly differently. Not solved: the highlights stay 20 levels short, nothing clips white the way
phones do, and the shade of ShibuyaCrossing's narrow streets now goes black on about a third of its views (photos: no
black areas).

</details>

<details><summary><b>Street photos and a score per spot</b></summary>

**Street photos: Mapillary, a score per spot and street objects ([docs/street_photos.md](docs/street_photos.md)).**
The check takes Mapillary as a fourth source when the `mapillary_token` key is set: its photos, and its map
features (lamps, signs, poles, bins, benches) placed from many photos. It scores every spot:

- an edge alignment (boundary F-score of road, building, tree and sky outlines);
- a perceptual similarity (DINOv2, the whole view and patch by patch);
- a spot score from those and the layout IoU;
- the main differences in words, such as "missing building on the left", "road too wide" or "skyline 6° too low".
  With the render's CARLA labels an excess of road says where it comes from (round 77): "road too wide" only when
  CARLA's lanes alone are wider than the photo's road, else "open ground reads as road" (the twin's aerial-photo
  ground, lawns, squares) or "pavement reads as road" (CARLA's sidewalks); a missing pavement whose place the
  render fills with road-looking ground says "pavement missing: the ground there reads as road". On r76b's 341
  spots 132 of the 164 "road too wide" were ground beside lanes no wider than the photo's road.

Each spot gets a side-by-side image in `spots/`. Each map gets a score (median spot score × 100: about 50 is as
alike as two photos of the same street, about 30 as a photo of somewhere else). `realism_check.py objects`
matches the map's lamps, signs and furniture with Mapillary's features, or with poles found in Panoramax
panoramas. It reports what a correction would move, add or remove, and `--apply` (or
`map.scenery.photo_corrections`) does it. Registers (city lamps, NDW signs) are never touched.

Tested against Eindhoven's lighting register, the photo evidence (Mapillary lamps lie a median 2.6 m from the
register's) makes good positions worse. It helps only where the map's lamps are guesses, as in Chernihiv, so the
corrections are off by default. Results per map are in the doc.

</details>

<details><summary><b>New York, the whole city of Eindhoven, and real time on a large map</b></summary>

**New York twin (`experiments/nyc_twin.yaml`).** The same pipeline baked NycMidtown, the box of
`experiments/cities/new_york_midtown.yaml`: the NYC 3D Building Model's 1,761 buildings with facade styles from
their PLUTO construction year and use, USGS 3DEP ground under the NYS orthophoto, and OSM roads with US lane
markings, kerbs and sidewalks; SUMO drives on the twin's own OpenDRIVE. A 40 s trial on the Windows package ran at
RTF 0.75 with 707 parked cars and 1,004 scenery meshes around the participant.

**The whole city: EhvCity (`experiments/eindhoven_city_twin.yaml`, `eindhoven_city_real.yaml`).** One World
Partition level for everything inside Eindhoven's Ring plus Veldhoven (51.395-51.465 N, 5.380-5.509 E, about
7.8 x 9.0 km): the centre, the TU/e campus, Strijp-S, the PSV stadium, Meerhoven and Veldhoven with ASML. It is the
carla-digitaltwins city twin (branch `citytwin`): the same data as EhvCentre, with distance-based detail (the
centre and the campus get 2048 px photo ground tiles, 12 cm, the rest 1024 px; 3DBAG LoD 2.2 inside the Ring and
LoD 1.3 blocks outside it), building geometry cut clear of the driving lanes and sidewalks (passages with a soffit,
slivers trimmed to the kerb), and a chunked bake (`ue/bake_city.py`: one editor run per block of 6 x 6 tiles,
memory-watched and resumable). Its trials start the driver by the station, on the campus (De Zaale) and in
Veldhoven (De Run by ASML). The level's OpenDRIVE goes to `twins/EhvCity.xodr` (not in git). The Ring phase
(51.416-51.465 N, 5.434-5.509 E) was built first: 25,923 roads, 2,792 junctions, 74,959 3DBAG buildings, 11,277
meshes; its map here has 119,229 trees, 16,313 street lamps from the city's register, 11,469 pieces of furniture
and 32,540 parking stalls streamed around the participants.

**A quick stand-in world (`map.standin`, `experiments/eindhoven_city_quick.yaml`).** A baked city level takes
minutes to load and CARLA's OpenDRIVE-only world of a whole city builds meshes for every road. `map.standin:
{radius_m: 800}` generates only the roads within that distance of the first participant from the map's own
OpenDRIVE (`coupledcarla/standin.py`, an idea from BeamNG.Earth's quick world after a teleport): same road and lane
ids as the full map, so SUMO's traffic and the logs line up. On the Ring twin (CARLA 0.9.16,
lin4080): 1,861 of 25,923 roads around the station and 1,568 around the campus, two 60 s trials at RTF 0.98 and
0.975 with no collisions.

**Real time on a city-sized map.** On EhvCity the plain bridge ran at RTF 0.22-0.26 (win5090, 60 s trials): SUMO
simulates the whole city (at 20,000 cars and 6,000 bikes an hour it fills by ~400 vehicles a minute, and a 0.02 s
step costs ~0.021 ms per vehicle with the sublane model: 78 ms at 3,700 vehicles), and TraCI reports every vehicle and
every traffic light each tick. The city experiments therefore turn on four switches (all off by default, so the
other maps run as before):
`traffic.crop_radius_m` (SUMO on the roads within 1.5 km of the participants' starts, the city's demand cut to them
with SUMO's cutRoutes.py so that trips enter at the cut edge when they would have reached it; `coupledcarla/
sumocrop.py`; "auto" crops maps of 25 km2 or more), `simulation.sumo_step: 0.1` (SUMO every 5th tick, its cars
interpolated between two SUMO steps and shown 0.1 s late), `simulation.sumo_thread` (that step runs in a thread while
CARLA ticks; every TraCI call happens at the step boundary or waits for the step, so the results are the same with or
without the thread) and `simulation.sumo_near` (one context subscription per participant instead of one per vehicle,
and only the traffic lights near the participants), plus `simulation.scenery.radius_m: 200`
(`coupledcarla/bridge/pipeline.py`). `tools/bridge_bench.py` measures the SUMO side without a server (lin4080,
300 s, a stand-in CARLA tick of 12.4 ms, win5090's empty EhvCity tick): whole city plain 60.0 ms per tick (SUMO step
44.3 ms), cropped 21.2, cropped at 0.1 s 14.8, plus near 13.9, plus the thread 12.8 ms (SUMO's share 0.4 ms).
`tools/tick_probe.py` measures what the scenery's actors cost the server's tick.

</details>

#### Photorealistic tiles (optional)

`map.photoreal: google` ([`experiments/eindhoven_twin_photoreal.yaml`](experiments/eindhoven_twin_photoreal.yaml))
streams Google's Photorealistic 3D Tiles into a baked level with [Cesium for
Unreal](https://github.com/CesiumGS/cesium-unreal) (v2.31.0, Apache 2.0) and the `CoupledPhotoreal` plugin
([`unreal/`](unreal/)), after the approach of the open-source flight simulator
[FableFlight](https://github.com/Rolandjg/fableflight). The photogrammetry mesh replaces the twin's buildings and
ground on screen; CARLA's roads (smooth surface, lane markings) stay, as the mesh is clipped above the twin's
carriageway cut from its OpenDRIVE. Collision, LiDAR and navigation keep the twin's geometry, so cars drive on CARLA's
roads and walkers on its sidewalks. At night the twin's buildings with their lit windows come back inside a cut along
their footprints, and CARLA's street lamps light the photo streets. Heights are NAP + NLGEO2018 (43.93 m at
Eindhoven) plus the ETRS89 → ITRF drift (0.90 m north-east in 2026).

<details><summary><b>The key, costs, limits and present status</b></summary>

It needs your own Google Maps Platform key with billing, on the server machine only (`GOOGLE_MAPS_API_KEY` or
`~/.config/coupled-carla/google_maps_key`, mode 600; never stored in a file of ours, a log or content). Photorealistic
3D Tiles is an Enterprise SKU: 1,000 billable root requests a month are free, then USD 6.00 per 1,000, each opening a
session of up to three hours (Google's pricing, November 2026). Each level load sends one root request; the server
counts them (`~/.config/coupled-carla/google_tiles_usage.json`) and stops at `day_cap` (50) and `month_cap` (1,000).
Also set a Cloud quota cap of about 50 root requests a day so a bug cannot run up a bill. Tiles stream and are never
stored beyond their Cache-Control lifetime, baked into packages or content packs, or redistributed; saved frames
carry Google's attribution. Limits: it is photogrammetry (parked cars and people baked into the streets, no semantic
labels for sensors, sun and shadows baked in, so they double when relit by day). Without a key, the plugin or the
level data the trial runs on the normal twin. Status (2026-11-16, with a key on the Windows package): the
Development and Shipping builds load the tiles and a full trial runs with them. From the air (drone and overview
cameras) the city looks real. At street level it does not yet beat the plain twin: the mesh is soft close up,
blue holes show where the twin is hidden before its tiles arrive, and the mesh sits a little too high (a drone
on the ground sees under it). Cesium loads tiles for the spectator's view, so the spectator follows the active
camera; with that, a drone's camera gets the tiles as soon as it climbs. Streaming them is costly: a drone flight
ran at a real-time factor of 0.05 and a street-level trial at 0.24, so for now use it for recorded aerial and
drone views rather than live studies.

![A drone's camera over Eindhoven's centre with Google's Photorealistic 3D Tiles (imagery: Google)](docs/img/photoreal_eindhoven_drone.jpg)

*A drone's camera over Eindhoven's centre with `map.photoreal: google` (CARLA 1.0, Windows package). Imagery © Google.* Shareable open alternatives:
[PLATEAU](https://www.mlit.go.jp/plateau/)'s textured LoD2 buildings for Japan (used by the twin of any place),
[Helsinki's reality mesh](https://hel.fi/3d) and Espoo's (CC BY 4.0), [Rotterdam 3D](https://data.overheid.nl/dataset/10230-rotterdam-3d)
(public domain, LoD2 textured from aerial photos).

</details>

#### A twin of any place

The same pipeline now makes a twin of any place, with the best open data of its country (carla-digitaltwins branch
[`anytwin`](https://github.com/bazilinskyy/carla-digitaltwins/tree/anytwin), `twinmodel/regions.py`): national aerial photos, terrain models and building registers where they are open and need
no key (PDOK/AHN/3DBAG in the Netherlands; PNOA, MDT05 and the Catastro's buildings with their floors, year and use in
Spain; BD ORTHO, RGE ALTI and BD TOPO in France; the Flemish orthophoto; SWISSIMAGE and swissALTI3D; NAIP and 3DEP in
the US; GSI's photo and DEM and PLATEAU in Japan), Overture Maps' buildings and the AWS Terrain Tiles elsewhere (there
is no open global aerial photo at street scale, so there the ground keeps CARLA's materials). Footprint buildings get
roof shapes where the data has them and facade styles by region (sandstone and warm render in southern Europe).
Left-hand countries get left-hand twins: the lane graph is built in the mirror image of the place and mirrored back,
and the OpenDRIVE says `rule="LHT"`, which CARLA 1.0 reads. SUMO's netconvert reads every OpenDRIVE as right-hand
traffic, and its `--lefthand` mirrors each road's lanes across the reference line, which is right only on two-way
roads with the same lanes on both sides. So SUMO's net is built from a copy with each road's left and right lanes swapped
(`coupledcarla/lhtxodr.py`), which `--lefthand` then mirrors back: on Shibuya all 675 car lanes lie on CARLA's lanes in
CARLA's direction (before: 234 off them, 82 running 3-74 m through buildings, one-way streets driven the wrong way).
A net built the old way is rebuilt at the next trial. One command makes the twin and, on a machine with the CARLA
1.0 editor, bakes it; the map maker's `--twin` runs it and writes the experiment
([Make a map of any place](#make-a-map-of-any-place)):

```bash
python -m twinmodel twin "Plaza Mayor, Salamanca" --name SalamancaPlaza --bake \
    --carla-root ~/carla58/carla --engine ~/carla58/UnrealEngine5_carla --carla-python ~/carla58/venv/bin/python
python -m coupledcarla.mapmaker "Plaza Mayor, Salamanca" --twin --size small     # the same from the map maker
```

<details><summary><b>Tested places, roads clear of buildings and water</b></summary>

Tested on two places (2026-11-15, lin5080, 1 km and 0.9 km squares, baked headless with `-nullrhi`):

| Twin | Data | Roads | Buildings | Textures | Python stages | Bake (peak RAM) | Content | 60 s trial (`--local`, headless) |
|---|---|---|---|---|---|---|---|---|
| 🇪🇸&nbsp;`SalamancaPlaza` (Plaza Mayor, Salamanca) | IGN PNOA 25 cm photo, IGN MDT05 terrain, Catastro buildings | 568 | 1,221 (5,615 parts; 1,215 with their year: 252 sandstone, 830 render, ...) | 82 (50 MB) | 9 min | 5 min, 7.8 GB | 90 MB | RTF 1.16, 0 collisions, 33 SUMO vehicles, 371 spawn points |
| 🇯🇵&nbsp;`ShibuyaCrossing` (the scramble crossing, Tokyo) | GSI photo and 5 m DEM, PLATEAU LoD 2 with its photo textures, left-hand | 1,399 | 1,648 (54,501 photo-textured surfaces in 18 atlases) | 54 (72 MB) | 38 min (5 with the downloads cached) | 3 min, 7.5 GB | 117 MB | RTF 1.18, 0 collisions, 46 SUMO vehicles, 400 spawn points; the driver kept left for 34 s, then left the lanes on the stacked roads by the station |

The levels load in a CARLA 1.0 server and drive with SUMO traffic; what they look like must still be checked on a
rendering server (`-nullrhi` renders nothing): the PLATEAU photo facades (taken from oblique aerial photos: right in
colour and layout, soft at street level), the scramble's zebras (drawn along OSM's crossing ways: the five legs and
one diagonal), Shibuya's stacked roads and plazas (the autopilot left the lanes there and circled on a paved area),
and the scenery, which stands at the AWS Terrain Tiles' heights until `tools/snap_scenery.py` puts it on the level's
ground. The map maker ran the whole chain with `--twin` for a third place (Grote Markt, Leuven, 0.5 km, without the
bake): the Flemish orthophoto, 849 Overture buildings, the experiment and its SUMO net in 29 minutes. Shibuya's large video screens and billboards (Q-Front, the 109 tower's signs) are not in any
open data: PLATEAU models them as part of the facade photo at best. The twin has generated ones instead (screens with
invented Japanese ads around the scramble, billboards, kanban: "Generated signage" above); the real ones' content is
never copied.

**Roads clear of buildings.** Open building models are solids down to the ground, so where a street runs under a
building (Shibuya's bus terminal, station halls, the Park Avenue viaduct) or a footprint overlaps the carriageway,
the baked walls stood on the lanes and SUMO's buses drove through them. The twin tool now cuts the building meshes
clear of every driving lane (4.6 m, or OSM `maxheight`) and sidewalk lane (2.5 m), closes the cuts as passages
(ceiling and side walls in the building's own wall material) or trims slivers back to the kerb, and checks CARLA's
lane samples before the bake (carla-digitaltwins `tools/road_clearance.py`, results per twin in its README). It
also writes `<Name>.buildings.json`, the solid footprints minus the passages: copy it next to the twin's OpenDRIVE in
`twins/`; the map build copies it to `maps/<name>/twin_buildings.json`. Before publishing a clip, check its trial:

```bash
python tools/trial_buildings.py logs/shibuya_twin/<trial> [--start 30 --duration 20]   # exit 1: actors inside
```

It tests every vehicle (two corners of its body, shrunk by 0.3 m) and walker (its centre, 0.2 m inside) of
`frames.csv` against those footprints (`buildings.json` for maps without them) and lists each stay with its time and
place (`coupledcarla/inbuildings.py`; `footprints_path()` gives the clip checks the same file). A road that the twin builds
through a building after that cut (the landmarks step's passages: De Zaale under Atlas on the TU/e campus) is still
inside the footprint in that file, so both read a twin's footprints with the lanes of `map.xodr` cut out where they
run at the building's street level (`inbuildings.footprint_records`): the clearance check fails a twin with a lane
blocked by a building, so a footprint over one of its lanes is a passage. 2026-11-29: the TU/e clip's car, cars and a
cyclist in the Atlas passage counted as inside Atlas once the clip QA knew CARLA 1.0's vehicle sizes.

**Water.** Terrain models leave water empty (AHN has no data on it at all) and the twin tool used to fill those
cells from their neighbours, so a twin's rivers, canals and harbours were land at the height of their banks. Since
2026-12-05 the twin export has a water step (carla-digitaltwins `twinmodel/water.py`): the water bodies from
OpenStreetMap everywhere (`natural=water`, `waterway=riverbank`, `water=*`, the coastline's sea, wide waterways) and
the BGT's waterdeel with its quay walls in the Netherlands, merged into one body per river or pond; the terrain under
them goes down to the bed (Rijkswaterstaat's measured bed levels where they exist, else an estimate by kind and
width, recorded as such in the export's `water/water.json`: natural banks at 1:1.5 to the waterline and 1:2.5 under it, quay walls and walled channels
straight down), and a water surface (CARLA's river or lake water) stands at each body's level: the sea and a port
tile's navigable water at NAP 0, else the terrain model's own water surface where it measured one, else the banks
less a freeboard by kind (a river 0.8 m under its banks; estimates are lowered under the lowest bank). Bridges stay
over the water, culverts (OSM `tunnel=culvert`) stay dry, roads and pavements on the water's edge stay where they are.
Vehicles fall through the surface to the bed; `world.cast_ray` sees it, labelled Water. The level's OpenDRIVE lists
the bodies as `<userData code="twinWater">`, which the map build copies into `scenery.json` "water"
(`coupledcarla/levelwater.py`): the [ships](#ships) float on it, and no scenery water is laid over it. Walkers keep
out of it (2026-12-07): the walker navigation mesh is built from blocking collision, which the surface is not, so it
lay on the beds under the water (7.05 % of AmsterdamDam's `get_random_location_from_navigation` points, 4.85 % of
ZurichHB's, 0.25 % of EhvCentre's, 0 of ShibuyaCrossing's): the bake now gives the bed meshes no navigation data
(carla-digitaltwins `bake_level.NAV_EXCLUDED_KINDS`, `ue/water_navmesh.py` for a level baked before; after it 0 %
on all four). For levels and packages with the old mesh, and for every map with water, `coupledcarla/waterguard.py`
keeps CARLA's AI walkers (`traffic.walkers.ai`) from spawning at or walking to a navigation point under the water
(a point inside a body's outline and lower than its level + 0.3 m: bridges and quay tops stay), and the crowd's kerb
lines out of it (`crowdpeds.clean_kerbs`: a kerb sample in the water moves towards its road, a side mostly in the
water is no pavement, a kerb is cut where water is left in it; kerbs on a bridge stay): before, 578 of AmsterdamDam's
12,540 kerb samples, 214 of Eindhoven's and 11 of Shibuya's lay in the water beside a quay road; after, none
walkable. `python tools/navmesh_water.py --port 2000 --levels <Level>` counts a running level's navigation points in
the water. EhvCentre
was re-exported and baked with it as a check (26 bodies, 5.4 ha: the Dommel, the Eindhovensch Kanaal, ponds; lane
holes and surface defects unchanged); the twins in the release and the package still have their land fill until
they are re-exported and re-baked.

**Download the Eindhoven twin.** The release
[twin-eindhoven-2026-11-15](https://github.com/bazilinskyy/coupled-carla/releases/tag/twin-eindhoven-2026-11-15)
has EhvCentre as a CARLA content pack for Linux and Windows (about 1.7 GB each; release assets, not in git), cooked
against CARLA's official weekly build of 2026-11-13 (`a1770de89`). Install it with the package's own tool
(`python Tools/carla_pack.py install EindhovenTwin-...tar.gz --server <package>`, which checks checksums, platform
and base release) and load `EhvCentre`; a pack works only with the CARLA build it was cooked against. The release
notes list the exact package downloads.

**Still to do in phase 3:** realistic contrast and detail in the twin's look (see the results above), human stations
at the rendering server (see the [lab guide](docs/lab_guide.md)), multi-GPU secondaries on real GPUs, VR.

</details>

## Study tools

Tools for running studies with participants, ported from coupled-sim (#80, #88, #92, #94, #130); the example
[`experiments/eindhoven_crossing_study.yaml`](experiments/eindhoven_crossing_study.yaml) uses all of them.

<details><summary><b>Trial plans, validator, responses, take-over requests, dashboard and running sessions</b></summary>

- **Trial plans and counterbalancing** (`coupledcarla/study.py`). Conditions are named once and used by trials
  (`condition:` / `conditions:`), or crossed into a full factorial by `design.factors`; `design.order` is `latin`
  (a balanced Williams Latin square with the same rows as coupled-sim, so participant N gets the same order in both
  simulators), `full`, `random` (repeatable per participant) or `none`, with practice trials first and `after:` trials
  last. `python -m coupledcarla.run exp.yaml --participant 7` runs participant 7's order; logs go to
  `logs/<experiment>/<time>_P07_trial<i>`, each `config.yaml` gets a `study:` block, and `session_P07_<time>.csv`
  lists the order.
- **Validator** (`python -m coupledcarla.validate exp.yaml [--participants 1-12]`): unknown keys (with the nearest
  known one), whether the map is built, spawn, route and POI points inside the map and near a lane, cars starting
  within 4 m of each other, roles, agents, eHMI states used but undefined, durations and schedules, the design; it
  prints every participant's plan and exits 1 on errors. `run` prints the same problems at its start.
- **Continuous responses** (`response:` on a participant, `coupledcarla/responses.py`): a hold-to-respond button and
  a 0-100 slider sampled every frame (keys B and N/M, a gamepad's shoulder button and d-pad, a wheel's buttons and
  paddles), shown as a small panel; `<trial>/responses.csv` has coupled-sim's columns
  (`utc;time;frame;button;button_value;presses;slider`) plus role, station frame and sample age.
- **Automated driving and take-over requests** (`automation:` on a driver, or on a [ship](#steering-a-ship), `coupledcarla/takeover.py`): the car
  drives itself along a route; a take-over request (at a time, on a route trigger, from T at the station or the
  dashboard) shows a flashing TAKE OVER with beeps; the driver takes over by steering, braking, throttle or Enter,
  or the car brakes to a stop without a reaction. `<trial>/takeover.csv` uses coupled-sim's TakeOver columns.
- **Experimenter dashboard** (`--dashboard`, `coupledcarla/dashboard.py`): a dependency-free page at
  http://127.0.0.1:8780/ with the plan, the trial's state and real-time factor, every participant (station, speed,
  round trip, responses, automation), collisions and events; buttons Start trial, Pause, End trial, Stop session,
  Visual sync and Take-over request. Localhost only unless `--dashboard-host` (then with a token in the link). It
  watches one host run; the [session dashboard](#session-dashboard) runs a whole session, stations and live map
  included.
- **Running sessions with people** ([docs/lab_guide.md](docs/lab_guide.md), [docs/session_checklist.md](docs/session_checklist.md)):
  machines, what a station PC needs (Python 3.10, the carla 1.0 wheel of the server's build, pygame, a wired link),
  ports and Windows firewall rules, start order, calibration, what to watch, where the data goes, troubleshooting.
  `tools/station_dryrun.py` runs a short trial with bot stations (here, over ssh, or on another PC) and checks each
  station: time to join and to its first image, round trip, loop and camera rates, tick-to-image latency, missed
  ticks and images, and whether sound, displays and station-drawn eHMIs are on; exit 1 when a threshold is missed,
  `--report <trial>` checks a real session. New station options: `--display N --fullscreen`, `--audio-device`,
  `--list-devices`, `--camera-hz`. A remote station's camera crosses the LAN as raw pixels: 1280x720 at 50 Hz is
  184 MB/s against 117 MB/s measured from win5090 to lin4080, so remote stations need `--camera-hz 25` or a smaller
  `--size`. Stations send their controls, lights and camera moves in one batch per tick (CARLA 1.0's RPC stall).
- **Multi-GPU secondaries (CARLA 1.0)** (`server.multigpu`, `coupledcarla/multigpu.py`): secondary
  servers render the cameras of a `-nullrhi` primary, on another GPU or on a station's own PC. CARLA hands cameras
  to secondaries in turn and gives stream tokens no address, so a station takes a camera turn and respawns its camera
  until it lands on its own secondary, and reaches secondaries on other machines through a relay on 127.0.0.1.
  Debug drawings are not mirrored: use `ehmi.render: station` with secondaries.
  Tested on win5090 (2026-11-16, `tools/multigpu_win5090.ps1`): a `-nullrhi` primary and one rendering
  secondary on the same RTX 5090, three bot stations at 1280x720, 40 s of the crossing study. The protocol works:
  the secondary switches the primary to synchronous 0.05 s, and `guard_settings` puts 0.02 s back. The trial
  ran at a real-time factor of 0.75 against 0.36 on the single server, but only because rendering no longer held
  the tick back. The secondary could not keep up on the same GPU: the stations got 44 % of their images, a median of
  4.4 s late (single server: all images, 90 ms). So a secondary helps only on a GPU of its own (another card, or a
  station's PC); that is not yet tested.
- **Analysis**: `python -m coupledcarla.analysis` also summarises responses and take-overs per trial and writes
  `study_responses.csv` and `study_takeovers.csv` per experiment; the viewer shows the responses.

</details>

### Online realism study: photo or simulation?

A small online study with many participants of how close the renders come to the street photos they are posed at
(`coupledcarla/realismstudy.py`, `tools/realism_study.py`). Part 1: one image at a time, "photograph or computer
simulation?" on a six-point scale; a participant sees each view once, as its photo or as one render, and **half of the
images are photographs**, half renders (spread over the rounds), in every participant list. It gives the share of
renders judged a photograph and d' per round and place. Part 2: the photo and two rounds' renders of the same view,
"which looks more like the photograph?". It gives the preference share per view and round pair. Attention checks (an
instructed answer, badly blurred images) and repeated images are built in.

```bash
# the input is pick pages (tools/realism_pick.py page ... --width 960), or --items list.json with {round: path} renders
python tools/realism_study.py build pick/r73a_r73p pick/r73p_r74q --out ~/studies/s1 --config my_study.yaml \
    --exclude leave_out.txt
# before recruiting: how wide will the 95 % intervals be with 30, 60 or 120 participants?
python tools/realism_study.py plan --site ~/studies/s1/site --n 30 60 120
# afterwards: the answer files in one folder (or one JSON-lines file)
python tools/realism_study.py analyse answers/ --key ~/studies/s1/private/key.json --out results/
```

<details><summary><b>What build and analyse write, and the licences of the photos</b></summary>

`build` writes `site/` (host this folder on any static web host; `index.html` also opens from disk) and `private/`
(never host it: `key.json` says which file is what, `credits.html` lists the photo credits). Image names are salted
hashes, all images have one size (3:2, 960 px; `--aspect`, `--width`, `--crop-bottom` to cut off a car's bonnet) and no
metadata. `leave_out.txt` holds `place/view` ids. Texts and settings (consent, contact, completion code, `submit_url`,
trial numbers, number of participant lists, exclusion limits) are in
[`coupledcarla/data/realism_study.yaml`](coupledcarla/data/realism_study.yaml): copy it, edit the copy, pass it with
`--config`. By default `build` makes as many lists (2 to 12) as it takes to show every image, prints how many images
each number of lists shows, and warns when input images are narrower than the target width (enlarged images look soft).
With `credits_url` set, the last screen links to the photo credits, which you host after checking them. Participant id and list can be given in the
URL (`?pid=...&list=0`; Prolific and MTurk parameter names work too). `simulate` writes made-up answers (`--dprime`,
`--prefer r73p=0.65`, `--careless 0.1`) to try the analysis.

`analyse` writes `summary.md` (main numbers, participants used and left out, split-half reliability),
`participants.csv` (d', area under the ROC curve, reason for exclusion), `images.csv` and `rounds.csv` (shares with
Wilson or participant-bootstrap intervals), `pairs.csv` (preferences, with a sign test over views) and `labels.csv`
(`place, view, round_a, round_b, n, share_b`, for later scoring). Intervals are over participants for these views.

</details>

**What the kit does not do:** recruit anyone, host the page, receive the answers (give a `submit_url` of your own that
accepts a JSON POST and allows the page's origin; without one, participants download a file and send it), or obtain
ethics approval and data-protection clearance.

**The photos are other people's work** (CC BY-SA 4.0 from Mapillary, KartaView or Panoramax, or a per-file Wikimedia
Commons licence). They are comparison material, not part of this repository: `build` refuses an output folder inside
it. Before a study, check each photo's licence, remove photos with recognisable people or number plates
(`--exclude`), and show participants the credits (`private/credits.html`) after the task. Never use Google Street View
images.

### Gap acceptance: controlled gaps and the critical gap

A participant stands at the kerb, cars pass with chosen time gaps, and the participant steps out (or holds the
response button) in the first gap that seems large enough. From many such decisions follows the **critical gap**, the
gap accepted with probability 0.5. A **gap** runs from the rear of one car leaving the crossing line to the front of
the next reaching it; the headway is front to front. The interval before the first car is a **lag**, not a gap.
(`coupledcarla/gapaccept.py` is unrelated: it is how SUMO vehicles accept gaps at give-way junctions.)

```bash
# 1. the cars of an experiment: one condition per order of the gaps, as a block for its file
python tools/gap_report.py experiment --gaps 2 3 4 5 6 8 --speed 30 --at 51.4428727 5.4889750 --line-m 130 \
    --route 51.4430915 5.4908132 51.4428289 5.4889912 51.4424551 5.4863984 51.4419599 5.4825313 \
    --out gaps_block.yaml
python -m coupledcarla.run experiments/eindhoven_gap_study.yaml --participant 3      # the example made this way
# 2. the gaps the trials really offered, and the critical gap
python tools/gap_report.py analyse logs/my_gap_study --out out/gaps          # --decision button: the held button
# try the whole chain without a simulator
python tools/gap_report.py simulate --n 20 --critical 4.5 --spread 0.8 --seed 1 --out out/sim
python tools/gap_report.py analyse out/sim --out out/sim_report
```

<details><summary><b>Setting up the cars, the crossing line and the route</b></summary>

**The cars of a trial.** `experiment` writes `conditions` and `design` for an experiment file
([`experiments/eindhoven_gap_study.yaml`](experiments/eindhoven_gap_study.yaml) is made this way: 2 to 8 s at
30 km/h, six orders, a practice trial). Every condition is one order of the gaps, each gap once, as a stream of
scripted cars (`agents`); the orders are the rows of a balanced Latin square, so over `--orders` equal to the number
of gaps every gap is in every place once and follows every other gap once, and the design gives each participant all
orders in a balanced sequence. One trial yields at most one accepted gap, hence several short trials instead of one
long stream. The cars share `--route`, which must run from well before the crossing (`--at`, the participant's
place) to well past it. They stand one behind the other at its start, 8 m apart (`--spacing`), the first to pass in
front, are released one by one, keep their speed whatever is ahead of them, do not yield, and come to rest one behind
the other at the route's end. `--line-m` is about how far along the route the crossing is: it sets when the stream
begins (the first car is released 2 s into the trial) and the tool refuses a road too short for the queue plus the
run up to speed and 3 s at speed. A shorter run brings the first car sooner; a longer one puts the queue farther out
of the participant's sight. A condition replaces the experiment's `agents`, and other traffic would change the gaps
(`traffic: {cars_per_hour: 0, ...}`). Tell participants to let the first car pass: the wait for it is a lag.
`schedule` prints a plain table of arrival times for a stream with repeats, for other simulators.

A car of such a stream is a scripted car with four more keys, which any experiment can use:

| Key | Meaning |
|---|---|
| `arrive: {at: [lat, lon], at_s: T}` | The car is released so that its front passes the point of its route abreast of `at` at trial time T: from the route's own length to there, the car's length and its speed ramp (`accel` up to `speed_kmh`). The trial stops with a message when T is too soon to get there. Triggers that change its speed before that point make it late. |
| `start_s` | Instead of `arrive`: it stands with the brake on until this trial time. |
| `start_at_m`, `end_before_m` | It stands this far along its route and stops this far before its end, so that cars of one route queue at both ends. |
| `follow_vehicles: false` | It does not brake for vehicles ahead (CARLA's agent otherwise brakes hard within 5 m plus 1 m per m/s). With `arrive` this holds up to that point: once its rear is 2 m past it, the car follows the one ahead again, so a stream queues at a red light further on instead of driving into itself. |

Run in CARLA 1.0 (two trials of the example, 14 cars, 2026-12-27) every car reached the line within 0.01 s of its
planned time and no car slowed on its way there (lowest speed after the ramp 29.9 km/h), so the gaps offered were
the planned ones to 0.02 s. The plan is an ideal speed ramp plus 0.06 s, the lag those cars had behind it
(`RAMP_LAG_S` in `ai.py`, measured for a Tesla Model 3 to 30 km/h at 2 m/s²; another car or speed may differ by a few
hundredths). The analysis below measures the gaps that were really offered from the log, whatever the plan, and
works with any stream of cars.

**Let the route go on past the participant.** A scripted car stops at its route's end, and the cars of a stream
queue there: the route must be long enough that the first car is still driving when the trial ends (its speed times
the trial's length after its arrival; about 390 m for the example). The tool warns when it is shorter, on screen and
in the block it writes. In the example the first car stands still 300 m past the participant from 52 s on: the pole
of a sign beside a bend of its lane stops it (a defect of that map, on the backlog), and the cars behind it queue.

**The crossing line** runs from the participant's kerb across the road: `--line X1 Y1 X2 Y2` in CARLA metres (kerb
first), else from the participant's first position along `--across` degrees (compass), else along the spawn heading
in the trial's `config.yaml`, over `--width` metres (8). The **decision** is the first moment the participant is more
than 0.3 m (`--threshold`) over the kerb line (`--decision step`), or holds the button (`--decision button`). Its gap
is accepted, all earlier ones rejected, later ones were not offered. One trial gives at most one accepted gap, so run
several short trials per participant. Practice trials (without a block, before the first block) are left out and
counted in `summary.md`; `--include-practice` keeps them.

</details>

<details><summary><b>The result files: gaps.csv and critical_gap.csv</b></summary>

`gaps.csv` (semicolon-separated, one row per offered gap):

| Column | Meaning |
|---|---|
| `participant`, `session`, `trial`, `order`, `condition` | From `--participant` / `--condition`, else the trial's `config.yaml` and folder name and the host's `session_P..csv`. |
| `gap_index`, `is_lag` | 0 is the lag, 1 the first gap. |
| `gap_s`, `headway_s` | Measured, rear to front and front to front. `gap_s` is empty when no further car passed. |
| `speed_kmh` | Speed of the car closing the gap, at the line. |
| `accepted`, `on_line` | 1 for the accepted gap; `on_line`: decided while a car was still on the line, counted as the next gap. |
| `decision`, `decision_s`, `since_gap_start_s` | Step or button, its trial time, and the time since the gap opened (negative when `on_line`). |
| `safety_margin_s` | Step only: from the participant leaving the next car's path to its front reaching the line; negative: the car came first. |
| `braked` | 1 when a car approaching at the decision lost more than 3 km/h (`--brake`) before the line. |

`critical_gap.csv`, for all decisions and per condition, lags left out (`--include-lags`), by two methods:
`logit`, a logistic regression of accepted on gap (`critical_gap_s` at p = 0.5, `gap_p25_s`, `gap_p75_s`,
`slope_per_s`; `ci_low_s` to `ci_high_s` is a 95 % bootstrap interval over participants, over trials with one
participant; `separated`: every rejected gap was shorter than every accepted one, so the slope is set by a small
ridge term), and `raff`, Raff's method (the gap where the share of accepted gaps shorter than t equals the share of
rejected gaps longer than t). `participants.csv` gives each person's `largest_rejected_s`, `smallest_accepted_s`,
their `midpoint_s` and `inconsistent` (rejected gaps longer than the smallest accepted one). `summary.md` says the
same in words and warns under 30 decisions. The pooled estimates count every rejected gap, so people who wait longer
weigh more: when people differ much, they come out above the average person's critical gap (with `simulate`'s
model, 4.5 s and a spread of 0.8 s, by about 0.2 s).

</details>

## Session dashboard

`python -m coupledcarla.session` serves one page from which the experimenter runs a whole session with several
participants, in a browser on the host machine or (with `--host 0.0.0.0`) on a tablet or another PC of the lab
network: Coupled CARLA's counterpart of coupled-sim's experimenter dashboard. Unlike `run --dashboard`, which watches
one host run, it stays up for the whole session. Every trial still runs in its own host process, so a trial that
crashes does not take the dashboard or the stations with it.

```bash
python -m coupledcarla.session --experiment experiments/eindhoven_session.yaml       # opens http://127.0.0.1:8790/
python -m coupledcarla.station --host <dashboard machine>     # on every station PC, without --role
```

![The session dashboard during a live trial of eindhoven_session.yaml: four bot stations (pedestrian, AV passenger, driver, drone pilot) connected and ready, ringed on the live map over the PDOK aerial photo with the map's own roads and buildings, the AI drones with their height, the crowd, the AV with its eHMI state, the agents table and the events](docs/img/session_dashboard.jpg)

*The dashboard 42 s into a trial of [`experiments/eindhoven_session.yaml`](experiments/eindhoven_session.yaml) on
lin4080: the pedestrian crosses in front of the stopped AV while the driver waits behind it, the drone pilot flies
35 m up, two AI drones circle, the crowd walks the pavements.*

<details><summary><b>What the page does before, during and after a trial</b></summary>

**Before the trial (Session):**
- choose the experiment (`experiments/`, the cities, places made with the map maker, the twins), or make a map of any
  place: type a name, an address or `lat,lon[,radius in m]` and the map maker builds it with its steps shown; the new
  place is then chosen;
- the participant number gives that participant's counterbalanced trial plan ([study tools](#study-tools)); the
  experiment is checked (`validate.py`) and its problems are listed in plain words;
- the CARLA server: a fresh one started here for every trial (`CARLA_ROOT` or `--carla-root`), or one that is already
  running (`--attach host:port`); quality, real time, a window on the host, the trial length;
- stations started without `--role` join a lobby (up to 8) and are listed with their machine, address, input devices
  (keyboard, wheel, gamepad), GPU and round trip; give each a role from the experiment's participants (pedestrian,
  AV passenger, driver, drone pilot, ...) by dropdown; a station is ready when it waits for the trial. Roles without a
  station run as bots on the host (or the host waits for them). Stations started with `--role` still work and show
  up with their role fixed. `Add a bot station` starts a station without a human on this machine, for tests;
- `Initialise` loads the trial (CARLA world, SUMO, agents) and waits for the stations, `Start` starts it on every
  station at once, `Next trial` ends the current trial (if one runs) and loads the next; with "go on to the next
  trial by itself" the plan runs without pressing.

**During the trial:**
- a live map from above, updated five times a second: the map's own roads (cycleways in red) and buildings over an
  open aerial photo (PDOK in the Netherlands, IGN in France, USGS in the US, GSI in Japan; OpenStreetMap elsewhere),
  with every participant ringed and labelled with their speed (a drone pilot with their height), AVs with their eHMI
  state, scripted cars and walkers, SUMO cars, bicycles and buses, the pedestrian crowd, AI drones with their height
  and the state of every traffic light; click on anything for its details;
- the agents table: kind, name, speed and position, and for participants whether the station is connected, its round
  trip, frame rate, image lag, responses and automation state; the header shows the state, the map, trial n of N,
  simulation time, real-time factor and frame rate;
- eHMI: every AV at once (off and each state the experiment defines) or one car; a take-over request per automated
  driver; the weather (CARLA's presets) and the time of day (the sun at that place and hour) for everyone at once;
  visual sync; the latest events and collisions; Pause, End trial, Stop session.

**After the trial:** every finished trial with its numbers (simulation time, real-time factor, collisions, SUMO
vehicles, stations), opened in the [trial viewer](#trial-viewer) (exported when asked) or downloaded as a zip of its
log folder; earlier trials of the experiment are listed too.

</details>

<details><summary><b>How it works, and the test run</b></summary>

How it works: the stations connect to the dashboard (port 2100, `--stations-port`) instead of to a host, and stay
connected across trials and participants (`coupledcarla/hub.py`). A station without `--role` says hello without a
role and waits in the lobby (`coupledcarla/lobby.py`); once it has a role it runs each trial in a child process with
that role, as a station started with `--role` does. Each trial's host is `run --trial N --control-relay ...`, which
attaches to the dashboard over a loopback link instead of listening for stations; the dashboard passes the messages
both ways, sends the experimenter's commands and gets back the trial's state and the positions for the map
(`coupledcarla/livemap.py`). A plain `run` answers a station without `--role` with a message to start it with one.
Security as `run --dashboard`: it listens on 127.0.0.1 unless `--host` says otherwise, and then every request needs
the token in the link it prints (kept in a SameSite cookie for the viewer and zip links); commands are POSTs with a
custom header, which a page on another site cannot send; a local dashboard answers only requests addressed to
localhost. The page needs the internet for Leaflet and the map tiles; the logs are in `logs/sessions/`.

**Test run** (15 Nov 2026, lin4080, CARLA 0.9.16 at Low quality on a GPU shared with three other CARLA servers; the
dashboard driven by Playwright in headless Chromium, as an experimenter would click):

| | |
|---|---|
| Stations | four bot stations added on the page as pedestrian, AV passenger, driver and drone pilot; in the lobby and ready within 5 s; round trip 0.1-0.2 ms; 31-35 fps each |
| Trials | participant 1's plan (day, dusk): trial 1 loaded in 15-20 s (server attached), ended early with Next trial at 22.8 s, which loaded trial 2; trial 2 ran its 40 s; both trials with all four stations, 0 collisions |
| Real-time factor | 0.61-0.73 (host plus four station cameras on the shared GPU) |
| Commands applied | eHMI "yielding" on both AVs (6.4 s), weather WetCloudySunset at 19:30 (7.0 s, sun -25 deg), visual sync (7.7 s), End trial, Next trial; each logged in events.csv |
| Live map | 38-39 things five times a second (participants, AVs, AI walkers, SUMO cars and bicycles, 29 crowd walkers, two AI drones) and 210 signal heads |
| After the trial | viewer export 1 s (trial.json 1.1 MB), zip 2.0 MB |

Not yet: the page cannot edit an experiment file or a station's options (screen, sound device), a station's role
can change only between trials, live weather leaves the cars' headlights as they were at the start, and without
internet the page has no map tiles or Leaflet.

</details>

## Simulated humans (optional)

Two optional models from Mark Colley's open-source projects put simulated humans into a trial. Both need extra
packages on the host only (best in a separate venv); without them a trial runs as before, with one log line.
[`experiments/eindhoven_myosuite.yaml`](experiments/eindhoven_myosuite.yaml) uses both.

<details><summary><b>The two models</b></summary>

- **A musculoskeletal driver** (`input: myosuite`, `coupledcarla/myodriver.py`), built on
  [myosuite-carla](https://github.com/M-Colley/myosuite-carla): MyoSuite's seated full body (`preset: fast` keeps
  the 114 muscles that drive; `full`: all 416) presses spring-loaded pedals and turns a steering wheel; what they
  measure becomes the car's controls, and the car's acceleration loads the body. Its reflex driver (two-point
  steering, Salvucci & Gray 2004; the Intelligent Driver Model, Treiber et al. 2000) gets the lane ahead, the SUMO
  car ahead and red lights, and slows for bends. `myodriver.csv` has intent, measured controls, mechanism travel and
  contact forces per tick, `myodriver_muscles.csv` every driving muscle's activation and force,
  `myodriver_summary.json` lane and speed keeping. Measured (15 Nov 2026, Eindhoven, 150 s, SUMO traffic): lane RMS
  0.05 m on a straight street, 30.0 km/h for 30, 0 collisions on CARLA 1.0 and 0.9.16; the muscles cost 4-5 ms per
  tick (real-time factor 0.99). It sees only SUMO traffic, keeps its lane, goes straight on at junctions and needs
  bends of 15 m radius or more. Install: MyoSuite's dev branch, `myosuite-carla` and `mujoco>=3.7,<4`.
- **Crowd walkers that cross on what they see** (`traffic.walkers.perception: {model: embodied}`,
  `coupledcarla/embodiedped.py`), with [embodied-human](https://github.com/M-Colley/embodied-human)'s eyes
  (saccade latency and duration), peripheral vision (noisier away from the gaze) and reaction times: each walker
  looks both ways and judges a car's time to arrival from its looming (above 0.003 rad/s, Hoffmann & Mortimer
  1994), a far car's from its distance and an assumed speed, then applies the crowd's own critical gap. Replayed
  through the same SUMO traffic (`python tools/embodiedped_check.py`, 4 maps), these walkers accept shorter gaps
  from faster cars, as people do (Lobjois & Cavallo 2007), where the crowd's rule on true positions shows no such
  effect; their overall risk level is not calibrated (in 45 of 130 replayed crossings a car would have had to brake),
  so treat it as a research option. `crowd_gaze.csv` has where each walker at the kerb looks, its believed and the
  true gap. Install: `embodied-human` (numpy and scipy only).

[embodied-ui](https://github.com/M-Colley/embodied-ui) (simulated controls for MuJoCo bodies) is not used: the
stations have real controls.

</details>

## Sound, in-car displays and designed eHMIs

Ported from coupled-sim (#95, #131, #133, #135, #157) into the stations; all off unless an experiment turns them on
([`experiments/eindhoven_station_ux.yaml`](experiments/eindhoven_station_ux.yaml) is a demo).

<details><summary><b>Sound, sound for videos, in-car displays, haptics and designed eHMIs</b></summary>

- **Sound** (`sound`, `coupledcarla/soundscape.py`, models in `acoustics.py`, sources in `synth.py`): what a
  participant hears, in calibrated dB SPL, from published acoustic models. Each vehicle has the CNOSSOS-EU sound
  power per octave band (63 Hz-8 kHz; Directive (EU) 2015/996 as amended in 2021) for its category (car, van,
  bus/truck, moped, motorbike): rolling noise with the road surface (`road_surface`, e.g. Dutch paving blocks), air
  temperature and, on wet roads, IMAGINE's wet-road increase, and propulsion noise with the acceleration and the
  engine speed of a gearbox model (idling when stopped). The engine is heard from recordings of real engines, the
  game-audio way (`engine_sound: recorded`, `coupledcarla/soundsamples.py`): a few steady-rpm loops per engine type
  (petrol for cars, diesel for vans, buses and trucks, a twin for motorbikes; `data/sounds/engines`, cut by
  `tools/sound_samples.py`), the two around the wanted engine speed resampled to it and cross-faded, each split into
  the octave bands so that it plays at exactly CNOSSOS's band levels (the recording gives the timbre only); a
  cruising or coasting engine is up to 6 dB quieter than CNOSSOS's average (`engine_part_load_db`), so steady urban
  traffic is mostly tyres. `engine_sound: synth` keeps the older additive model (firing orders, formants, jitter,
  after Pieren et al. 2016 and Baldan et al. 2015), also the fallback when the loops cannot be decoded. A car at
  50 km/h measures 72.9 dB(A) at 7.5 m (measured pass-bys 70-73). Electric cars have tyres and an AVAS (on by default: UN R138, 56 dB(A) at 2 m up to 20
  km/h); bicycles a freewheel and now and then a bell; emergency vehicles a siren with their special lights; buses
  an air hiss at stops; `horn: true` makes a car braking hard before a pedestrian sound its horn.
  Every source reaches the ears by a direct path and two first-order reflections off the nearest facades, each
  attenuated per band by spherical spreading, ISO 9613-1 air absorption at the trial's temperature and humidity,
  the ISO 9613-2 ground effect and, with the map's real buildings, the ISO 9613-2 barrier over the roofs and round
  the sides; a reverberant tail is sized by the street canyon around the listener. Output is panned stereo, or
  binaural for headphones (`spatial: binaural`: MIT KEMAR HRTFs, fetched once; else a spherical head model). A
  limiter keeps the sum from clipping.
  Inside a car (driver, AV passenger) the own tyres and engine come through the cabin's insertion loss (about 50
  dB(A) at idle, 60 at 50 km/h, 70 at 100 km/h), with wind noise, the recorded indicator relay (also for the hazard
  lights), rain on the roof and windscreen (a recording in a parked car under the synthesised drops) and the wipers
  while it rains (intermittent below 1 mm/h, 45 sweeps a minute, 65 above 4 mm/h; `wipers: off`). An **electric own
  car** (e.g. `vehicle: vehicle.tesla.model3`, [`experiments/eindhoven_ev_driver.yaml`](experiments/eindhoven_ev_driver.yaml))
  has no engine: the traction motor and reduction gear whine at orders of the motor speed (72 rpm per km/h), rising
  with speed and louder when accelerating (`ev_motor_db`, 38 dB(A) at 50 km/h), tyres and wind, and its own AVAS
  faintly through the cabin below 20 km/h; its cluster shows a power meter (`cluster_ev`) instead of the rev counter.
  Pedestrians hear recorded footsteps (`footsteps`: shoes, trainers or grass; heel and toe, a random step each time
  with a little pitch and level variation; about 60 dB(A) at the ears with hard soles), rain on their umbrella
  (`umbrella: true`) and accessible pedestrian signals at signalised crossings (ticking once a second while red,
  eight a second while green, as Dutch and German signals do). Wet roads add IMAGINE's tyre hiss (up to +12 dB above
  2 kHz).
- **Sound events** (`Soundscape.event(name, body_id, kind=...)`): what other parts of the simulator ask for, heard
  from where that actor is: `horn` (short, long, double, or `seconds=`; recorded car horns, one per car, bus horns
  and a truck's air horn, 95-108 dB(A) at 7 m; `body_id` None is the participant's own horn in the cabin), `bell` (a
  bicycle's, recorded), `shout` (a pedestrian's "hey!"), `hazard` (on/off: the own car's relay ticks) and
  `indicator` (left/right/off). Each is logged as a `sound_event` cue.
- **The city's own sounds** (`coupledcarla/soundplaces.py`, `places: true`): recordings at real places of the map,
  through the same propagation (occlusion, reflections, the street's reverb): voices and cutlery at the nearest cafe
  terrace (Overture places, 8-23 h), people talking around a pedestrian (by the walkers near), construction at OSM
  construction sites (working days 7-17 h), fountains, church bells striking the hour from the nearest church (7-22
  h), crickets on warm summer nights and cicadas on hot days near green, leaves in the wind among trees, and a long
  echo inside tunnels and passages under buildings. Places are cached in `maps/<name>/sound_places.json`. The ambience follows the trial's real conditions (`weather:
  real`, `time`): birds by dawn, season and the trees around, wind in the leaves, rain from the rain rate, the far
  traffic as a distant hum. Bird, rain and bicycle-bell recordings come from Wikimedia Commons (CC0, public domain,
  CC BY, CC BY-SA; fetched at run time and cached, never in the repository, credited in `audio_credits.txt`);
  offline everything is synthesised. Drones: blade-passing tones over broadband noise at their EU 2019/945 sound
  power. Auditory eHMIs, the 1 kHz calibration tone (F3, `reference_db`) and spoken messages are as before. On
  lin4080 the sound costs 5-7 ms per 50 ms tick. Models, recordings and licences: [sound
  credits](coupledcarla/data/sound_credits.md).

  <img src="docs/img/sound_ped_crossing.jpg" width="100%" alt="What a pedestrian waiting at the Fellenoord crossing in Eindhoven hears: pass-bys, idling queues and the crossing signal (spectrogram and A-weighted level)">
- **Audio for videos** (`run --record-audio`, or `sound.record: true`): the host renders the first participant's
  soundscape (the driver in the car, the AV passenger, the pedestrian's head, the drone pilot's camera) in
  simulation time and writes `audio.wav` (44.1 kHz stereo) to the trial's folder. Sample 0 is simulation time 0 and
  each tick renders exactly its own step, so sound and saved frames stay together however slowly the run goes
  (`audio.json` has the frame rule). `python -m coupledcarla.soundrec <trial>` renders a finished trial's sound
  again from its `frames.csv` without CARLA; `python tools/sound_check.py <wav>` draws the spectrogram and the
  A-weighted level over time.
- **In-car displays** (`displays`, `coupledcarla/incar.py`): an instrument cluster (speed, revs, gear, the speed limit
  from the map's OpenDRIVE, turn signals), a HUD and a centre screen over a driver's or AV passenger's view, from
  design files in coupled-sim's format (`data/incar/`), timed messages, and the take-over state of `takeover.py`.
- **Haptic cues** (`haptics`, `coupledcarla/haptics.py`): take-over requests, messages and configured cues as wheel
  vibration (G25), gamepad rumble or a UDP datagram to an external device.
- **The AV's own eHMI from inside** (`ehmi.inside`, `coupledcarla/ehmi_inside.py`): debug lines have no back face, so
  an AV passenger used to read the car's own message mirrored over the hood. Panels the front seats see from behind
  (designed front, hood, windshield and roof panels; the plain eHMI's front and roof text) are now drawn by the
  stations: everyone outside sees them as before, the passenger by `inside: hide` (default, the back of an opaque
  display), `dim` (a see-through display at a quarter of the light) or `mirror` (as before). `ehmi.indicator`
  (default on) shows the passenger the eHMI the right way round on a strip at the top of the view.
- **Designed eHMIs** (`ehmi.design`, `coupledcarla/ehmi_design.py`): eHMIs from design files (coupled-sim's format:
  light bars, shapes, arrows, text, pulse/blink/sweep animations) on the front, rear, roof, windshield, bumper or
  projected on the road, drawn in the world or over each station's camera image; examples in `data/ehmi/`.

</details>

<details><summary><b>In-car views and right-hand drive</b></summary>

**In-car views (driver and AV passenger).** Every car has its own seat: `coupledcarla/data/driver_eyes.json` holds
the driver's and the front passenger's eye point for each CARLA 0.9.16 car, measured by `tools/cabin_measure.py`
(depth cameras find the steering wheel, the seat cushion and the roof lining; the eye goes where SAE J941/J1100 put
it, about 0.635 m above the seat's hip point and 0.65 m behind the wheel's centre); 32 of 34 cars measured, the rest
scaled defaults. On left-hand-traffic maps both seats change sides (CARLA's cars are all left-hand drive, so a
right-hand-drive driver sees the wheel on the passenger's side). The view is 90 degrees wide unless a participant sets
`fov` or `screens`. The cluster and the centre screen are drawn on the car's own panels (`displays.style: dashboard`),
warped into perspective and hidden where the wheel's rim or the dashboard stands in front; the HUD is light on the
windscreen, a virtual image 2.5 m ahead. CARLA 0.9.16's cars have no steering-wheel bone, so the station turns the
wheel's pixels with the steering (7:1 like the G25, up to 450 degrees). Cabin views on 0.9.x use an exposure one stop
brighter than the street's, plus the car's measured glass tint (at most 2.5 EV), so the dashboard reads and the
windscreen keeps its detail. `displays.style: overlay` keeps the old flat panels; `python tools/cockpit_shots.py`
renders before/after frames.

<img src="docs/img/cockpit_before_after.jpg" width="100%" alt="The driver's view before (a flat cluster rectangle over the dashboard, no steering wheel, dark cabin) and after (the car's own eye point, the steering wheel in view, the cluster in the instrument panel, a light HUD)">

**Right-hand drive** (`displays.rhd: mirror`, `coupledcarla/rhd.py`, left-hand-traffic maps): CARLA's cars are all
left-hand drive. The station renders a second camera at the mirrored seat and takes its cabin mirrored, and the street
through the glass from the real seat (which pixels are glass is found once at the start from 25 depth cameras round
the car); the wheel turns and the cluster sits behind it. It costs a second camera per frame, and the cabin's light
and the lettering on the mesh's own screens are mirrored too.

<img src="docs/img/rhd_before_after.jpg" width="100%" alt="London: the right seat of CARLA's left-hand-drive saloon before, and the mirrored right-hand-drive cabin with the street the right way round after (the large saloon and the electric saloon)">

</details>

## Drones

A participant can fly a quadrotor (`kind: drone`) and AI drones fly missions (`drones:`), all with coupled-sim's
drone model ported to numpy ([`dronemodel.py`](coupledcarla/dronemodel.py)): a rigid body with rotor thrust and
torque ∝ ω², motor lag, drag and gyroscopic terms; a PX4-style cascade (position → velocity PI with anti-windup →
geometric attitude after Lee, Leok & McClamroch 2010 → rates → mixer) at 500 Hz, vectorised over the fleet (1.2 ms
per 50 Hz tick on lin5080 for 1, 8 or 30 drones); Consumer (0.9 kg) and Industrial (6.3 kg) airframes; Dryden
turbulence (MIL-F-8785C) from the wind (Open-Meteo's with `weather: real`); a battery from momentum theory with a
figure of merit (Leishman 2006; about 33 and 51 min hover). The host integrates every drone and moves a pilot
station's camera in the same tick's batch, so picture and drone always agree.

```yaml
participants:
  - role: pilot
    kind: drone
    input: gamepad            # keyboard | gamepad | rc (a transmitter as a joystick) | bot
    airframe: consumer        # consumer | industrial
    mode: position            # position (sticks set the velocity, release holds) | attitude (sticks tilt it)
    view: fpv                 # fpv (level gimbal camera under the nose, ahead of the front rotors) | los (from the pilot's eyes) | chase
    spawn: {lat: 51.43898, lon: 5.47870, heading: 0}
    geofence: {radius_m: 600, max_altitude_m: 120}
    bot: {path: [[lat, lon, height_m], ...], speed: 7, land: true}   # headless runs fly this
drones:
  missions:
    - {kind: delivery, count: 3, airframe: industrial, drop: winch}   # depot → homes (3DBAG/OSM buildings) → depot
    - {kind: swarm, count: 8, flocking: vasarhelyi2018}               # or coupled_sim, or your own parameters
    - {kind: patrol}                                                  # a loop above the roofs (route: [[lat, lon]])
    - {kind: hover, point: {lat, lon, height_m: 50}, look: {lat, lon}, orbit_speed: 2.5}
  cameras: [{name: square, lat, lon, height_m: 1.7, look: nearest}]   # observers saving frames
```

<details><summary><b>Take-off, keys and flight routes</b></summary>

Every drone takes off from clear ground (`DroneWorld.takeoff_spot`): a ray straight down through the take-off point
and a ring round its rotors must hit open ground (road, pavement, grass), level, with nothing above it, and the map's
buildings and trees (buildings.json, scenery) must leave the ring free. A spawn inside or on a building, under a tree
or against a wall moves to the nearest such spot within 40 m, said in the log and as a `drone_spawn_moved` event. In
town10_four_views the pilot's drone had sat on a building's ledge 15.6 m up, hit it in the first tick and stayed
there for the whole clip.

| Keys (mode 2) | |
|---|---|
| W/S, A/D | forward/back, sideways (right stick) |
| ↑/↓ (Space/Shift), ←/→ (Q/E) | climb/descend, turn (left stick) |
| I/K, C, M, H | gimbal up/down, view, position/attitude mode, return to home |

Delivery and patrol drones cruise in a fixed band, 40-60 m above the ground by default (`drones.routing.band_m`;
Wing cruises at about 45 m, Manna at 50-80 m, Amazon's MK30 at 55-115 m, all under the EU's 120 m), in a layer by
their heading so that opposite directions never meet (Doole et al. 2021, Aerospace 8(2) 38), and descend to land or
lower the parcel on a winch. Buildings and trees that reach into the band are kept at SORA's operational-volume
clearances (GNSS, position-hold and map errors, the reaction distance and the stopping distance; FOCA GM SORA
13.3.2): 34 m sideways and 16.5 m above for the industrial drone at 12 m/s. Routes go round them (A* on a 4 m grid,
smoothed into arcs flown at √(a·r)) and climb over only when the battery model says the way round costs more;
no-fly polygons and OSM aerodromes, helipads and military land can be added (`no_fly`, `no_fly_osm`). On Eindhoven's
3DBAG heights this keeps every cruise at 40-60 m (before: up to 122 m), with routes 2 % longer and 8 % less energy
([`tools/drone_routes.py`](tools/drone_routes.py)). `routing: {mode: over}` keeps the old way: 20 m above the
highest roof under a straight route.

<img src="docs/img/drone_routes.png" width="100%" alt="Delivery routes over Eindhoven's building heights: around the tall buildings inside the 40-60 m band, with the areas kept clear at 40 m shaded">

</details>

<details><summary><b>Swarms, looks and traffic seen from the air</b></summary>

Swarms flock by Vásárhelyi et al. (2018,
Science Robotics 3(20)): `coupled_sim` (6 m/s, 15 m apart) or `vasarhelyi2018` (the authors'
[robotsim](https://github.com/csviragh/robotsim) parameter set, 4 m/s, 26 m apart); buildings that reach up to them
act through shill agents. AI drones keep 10 m from each other and from the pilots' drones. A pilot crashes into what
CARLA's `cast_ray` hits (building, tree, pole) or a vehicle's or walker's box, and hard landings (over 3 m/s) count
too: rotors off, it falls, and it can fly again from the ground. Position mode slows the descent below 5 m, as
consumer drones' downward sensors do. Logs: `drones.csv` (pilots every frame, AI every 0.1 s: pose, height above
ground, rotors, blade-passing frequency, thrust, power, battery, sticks, view), `frames.csv` rows (`kind` drone /
drone_ai) and `drone_*` events (spawn, phase, delivery, crash, landed, geofence, battery, rth, view, mode). Stations
with sound hear the rotors: the blade-passing tone with harmonics and broadband noise at the sound power limits of
EU Delegated Regulation 2019/945 (81 dB(A) for a C1 drone, about 59 dB(A) at 5 m in hover), rising with the thrust;
the industrial drone's 96.6 dB(A) extends the C2 mass law to 6.3 kg (an extrapolation, not a measurement).

Looks: on CARLA 1.0 with the content pack, `blueprint.cc_drone_consumer` / `_industrial`
(`/Game/CoupledCarla/Drones`, made headless by `tools/drone_mesh.py` and `tools/ue_drone_assets.py`): navigation
lights, a strobe, spinning blades and blur discs, still props when landed. CARLA has no drone, and 0.9.16 cannot move
a mesh prop, so 0.9.16 gets basic shapes (a static.prop.mesh spawned with a mass, physics then off) and debug-line
arms and rotor discs. [`experiments/eindhoven_drones.yaml`](experiments/eindhoven_drones.yaml) flies them all over the
Eindhoven twin: on lin5080 (CARLA 1.0, `-nullrhi`, 120 s) 14 drones cost 3.1 ms per tick, 3 parcels were delivered,
every AI drone stayed 19-43 m above the roofs, and the pilot bot flew 587 m and landed at 0.5 m/s. Not yet checked:
the rendered looks and views, the rotor sound by ear, a station pilot with a real camera, and the 0.9.16 fallback on
a 0.9.16 server.

**Traffic seen from the air.** CARLA holds only the SUMO traffic within `simulation.lod_radius_m` (250 m) of the
participants, but a drone camera 50 m up sees the streets 700 m ahead: in the first `twin_drones` take SUMO had about
110 motor vehicles in the camera's view within 800 m and CARLA showed about 8, so the city looked empty. Now the
ground a pilot's camera sees (its frustum on the ground, out to `drones.view.far_m`, with a margin for turns)
is a focus of the level of detail too: SUMO vehicles within `radius_m` of points spread over that footprint come into
CARLA ([`drones.footprint_points`](coupledcarla/drones.py)); parked cars fill the same ground to `parked_far_m` and
along the bot's path; the crowd is planned over the footprint to `walkers_far_m`; and trips neither start nor end
where the camera sees the street (`hide_far_m`), so nothing pops in. The crowd, the parked cars and the birds go along
the part of a bot's flight the trial reaches (take-off, climb and speed to the trial's end, plus 10 s), so a short
clip of a long flight keeps its walkers where it films. All of it follows the place's own demand (SUMO, CROWD), for
any drone participant on any map. How much of it reads in the picture is the flight's doing: from 45-50 m with the
gimbal 15 deg down the ground is 170-350 m away and road users are 5-15 px (the first `twin_drones` flight: the
detector found about 1.5 cars and 1.5 people per frame); `twin_drones` now flies along the Vestdijk at 32-38 m with
the gimbal 35 deg down, as a survey drone would (a car mid-picture is ~65 px), at the weekday evening peak (17:00:
cars from the city's published figures, buses on the timetable, the sun of that hour):

```yaml
drones:
  view:
    far_m: 700          # the ground a pilot's camera sees, as a level-of-detail focus (0: the participants' radius only)
    radius_m: 200       # round each footprint point
    margin_deg: 25      # wider than the 90 deg picture (turns)
    walkers_far_m: 350  # the crowd over the camera's ground
    parked_far_m: 400   # parked cars over it and along the bot's path
    hide_far_m: 150     # no SUMO departures or arrivals in the camera's view nearer than this
    max_vehicles: 250   # at most this many SUMO vehicles in CARLA for the views alone (frame time)
```

</details>

## Birds

Flocks of birds fly over every map in every view (participants, film cameras, drone cameras), on CARLA 1.0 with the
bird meshes ([`birds.py`](coupledcarla/birds.py), [`data/birds.json`](coupledcarla/data/birds.json)). Which birds
fly depends on the place and time:

<details><summary><b>Species by country and season, how they fly and how they look</b></summary>

- **Country and season.** The weights come from the country (the crowd's `locate`), with Europe's table for
  European countries and a world table for the rest. Swifts fly only in their breeding months, and the seasons are
  mirrored south of the equator.
- **Place type.** More pigeons fly in pedestrian zones and at stations, more corvids and starlings on a campus.
- **Habitat.** Each flock gets a home where its species lives: gulls over the map's water, pigeons over open squares
  and streets, jackdaws over roofs, crows near trees.
- **Time and weather.** Starlings gather in big flocks on winter dusks. No birds fly at night, fewer in rain and
  strong wind.

Seven species are modelled: herring gull, feral pigeon, carrion crow, jackdaw, common swift, starling and white
stork. Their lengths and spans, cruising speeds, flock sizes and height bands are published values (sources in the
json's `about`). Wingbeats are capped at 8 Hz so they do not alias in 20-30 fps video.

**How they fly.** Each bird keeps its species' speed and steers by:

- separation, alignment and cohesion within its flock (Reynolds 1987);
- its flock's wander point, or a thermal circle for soaring gulls and storks;
- its height band.

It looks 1, 2 and 3 s ahead in the roof and tree-top grid that the drones use and climbs over what it would hit; a
wall too high to climb in time (a tower) it flies round, towards the lower side, so no bird flies through a building or
a tree. Birds keep `drone_distance_m` from every drone and `camera_distance_m` from
every camera and participant, so none crosses a lens. A flock that drifts out of sight (beyond `relocate_m` of
everyone) moves to a new home round the participants, and only out of every camera's view, so no bird appears or
vanishes in a picture. The biggest flock (`view_flocks`) keeps to where the main camera looks (the first film
camera, else a drone pilot's, else a participant's): when it is out of the picture, it flies (no jump) to a new home
about 1.5 x `view_ahead_m` in front of the camera, so a travelling camera meets birds over the street ahead.

**How they look.** The meshes are made by [`tools/bird_mesh.py`](tools/bird_mesh.py), each about 3k triangles with
plumage in vertex colours (a gull's black wing tips, a pigeon's wing bars). Every bird is one moving prop. The
wingbeat is in the material, M_CCBird_Feather, made by [`tools/ue_bird_assets.py`](tools/ue_bird_assets.py), so it
costs nothing on the host:

- the wing turns about the shoulder, and the hand lags the arm;
- the span folds on the upstroke;
- birds flap and glide in turn;
- each bird has its own phase.

CARLA 1.0's content has no bird, so the meshes live in `/Game/CoupledCarla/Birds`. They must be cooked into the
package (or the content pack's `CoupledCarlaStreet`); without them, and on 0.9.16, there are no birds and the log
says so once.

</details>

<details><summary><b>Settings</b></summary>

How to control them, per experiment or per clip (`set:` in `experiments/videos/*.yaml`):

```yaml
birds:
  enabled: auto            # auto (on when the server has the meshes) | true | false
  density: 1.0             # x the flocks in the air (0: none)
  species: auto            # or a table of weights: {gull: 3, pigeon: 1, swift: 2}
  flock_size: auto         # or [min, max] birds per flock
  height_m: auto           # or [min, max] above the street (always over the roofs and tree tops)
  max_birds: 80            # at most this many (one actor each)
  radius_m: 350            # flocks start within this of the participants
  relocate_m: 700          # a flock farther than this from everyone moves, out of view
  view_flocks: 1           # this many flocks keep to where the main camera looks (0: all keep to their homes)
  view_ahead_m: 70         # ... about 1.5 x this ahead of it
  clearance_m: 6           # above roofs and tree tops
  drone_distance_m: 15     # from every drone
  camera_distance_m: 6     # from every camera and participant
  seed: 7                  # the same flocks and flights for the same seed
```

All the keys, with comments, are in `config.py`'s `DEFAULTS["birds"]`. The log has `birds.csv` (every bird every
`log_every_s`), and the summary has a `birds` entry (the species mix, flocks, relocations). For example,
`{birds: {density: 0}}` turns the birds off; `{birds: {species: {gull: 1}, density: 2}}` gives twice the flocks,
all gulls.

</details>


## Ships

AI ships sail in a trial, to be seen from the shore ([`ships.py`](coupledcarla/ships.py)): drivers, cyclists and
pedestrians on the quays and dikes see real-sized ships pass, sailed by a ship-manoeuvring model. A participant can also
steer a ship from her bridge among them ([Steering a ship](#steering-a-ship)), or ride on one
([A passenger on board](#a-passenger-on-board)).

<table>
<tr>
<td width="50%" valign="top"><a href="https://github.com/bazilinskyy/coupled-carla/releases/download/demo-videos/hoek_van_holland_station.mp4"><img src="docs/img/videos/hoek_van_holland_station.jpg" alt="Traffic at Hoek van Holland Haven with ships behind"></a><br><sub><b>Traffic at Hoek van Holland Haven, ships behind</b>: road traffic at the station, a ferry, a tug, a pilot boat, a feeder and a barge in the mix of the AIS recording's first day (<code>experiments/hoek_van_holland_station.yaml</code>)</sub></td>
<td width="50%" valign="top"><a href="https://github.com/bazilinskyy/coupled-carla/releases/download/demo-videos/hoek_van_holland_ships.mp4"><img src="docs/img/videos/hoek_van_holland_ships.jpg" alt="A tanker passes Hoek van Holland"></a><br><sub><b>A tanker passes Hoek van Holland</b>: KVLCC2 inbound and KCS outbound in an ebb current, from the shore, the dike and the air (<code>experiments/hoek_van_holland_ships.yaml</code>)</sub></td>
</tr>
</table>
The design is in [docs/ships.md](docs/ships.md).
Like the drones, the ships are not CARLA physics: the host steps a ship model every tick
([`shipmodel.py`](coupledcarla/shipmodel.py)) and sends each ship's pose in the tick's batch.

```yaml
ships:
  visual: auto                 # mesh (CARLA 1.0 with the ship assets) | shapes (any server) | none
  environment:                 # uniform over the map
    wind_mps: auto             # the trial's real wind (Open-Meteo, weather real), as for the drones
    gusts: false               # true: gusts about that mean (NPD spectrum, DNV-RP-C205; gust_seed)
    gust_ti: null              # their turbulence intensity (null: NPD's own; 0.134 as measured at Hoek van Holland)
    current_mps: 0.4           # and current_to_deg; wave_hs, wave_tp, wave_from_deg for waves
    current_to_deg: 290
  fleet:
  - {id: inbound, hull: kvlcc2, speed_kn: 8, route: [[51.9744, 4.1160], [51.9721, 4.1230], [51.9697, 4.1330]]}
  - {id: outbound, hull: kcs, speed_kn: 8, start_s: 60, at_end: stop, route: [...]}      # stop | loop | remove
  - {id: ferry, hull: {estimate: {lpp: 180, beam: 28, draught: 6.3, cb: 0.58, service_speed_kn: 21, d_prop: 5,
                                  a_rudder: 30}}, speed_kn: 15, route: [...]}          # a hull from its particulars
```

A ship follows its route with the model's autopilot at the ordered speed, from `start_s` (or already under way:
`advance_s`), and at the end stops her engine, loops or leaves. The waterline is one height for the map (`water_z`, or
the median of what a ray hits under the routes' points). Logs: `ships.csv` every 0.5 s (position, heading, speed through the water and over the
ground, course, drift, rudder, revolutions, the wind on board, the wave forces), a `frames.csv` row per ship and
tick (kind `ship_ai`), and `ship_spawn` / `ship_arrived` events. [`experiments/hoek_van_holland_ships.yaml`](experiments/hoek_van_holland_ships.yaml)
sails a tanker and a container ship past Hoek van Holland on the Nieuwe Waterweg (map: `python -m coupledcarla.mapmaker "51.9755,
4.1250" --size medium --name hoek_van_holland`).

### How a ship moves

([`shipmodel.py`](coupledcarla/shipmodel.py), no CARLA)

<details><summary><b>Manoeuvring, wind, waves, current and water</b></summary>

- **Manoeuvring:** the MMG standard method (Yasukawa & Yoshimura 2015, J. Mar. Sci. Technol. 20(1) 37-52) in
  surge, sway and yaw, with hull, propeller and rudder forces, a rate-limited rudder, lagged engine orders and an
  autopilot (heading or waypoints, with an integral term against steady wind). Hulls are presets; the first is the
  KVLCC2 tanker (320 m), with the paper's coefficients. Against the paper's own calculation for its 7 m model,
  turning is 4-8 % tighter and the zig-zag overshoots are within 1.6°; full scale meets the IMO criteria.
- **Hulls:** KVLCC2 (tanker, 320 m) with the paper's measured coefficients; KCS (container ship, 230 m) with its
  SIMMAN particulars and its coefficients *estimated*; and any ship from its particulars (`hull: {estimate: ...}`,
  `shipmodel.estimate_hull`): the hull forces and interaction after Kijima et al. (1990, J. SNAJ 168, as reproduced
  open access in Kim, Lee & Lee 2021, JMSE 9(6) 569), the added masses after Clarke and Brix (as in the MIT-licensed
  VesselManoeuvringModels), the rest assumed and listed in its docstring. On KVLCC2, whose own coefficients are
  known, the estimate turns 15-31 % wider (tactical diameter) and gives the same 20/20 overshoot within 0.2°; the
  estimated KCS turns wider than the IMO limit to port, which the real ship does not, so read estimated hulls as
  roughly right. KCS's own coefficients (Okuda, Yasukawa & Matsuda 2023) are not open access. Twin-screw ships
  (ferries, cruise ships) and catamarans need model extensions; an estimate treats them as single-screw.
  Five generic ships of a waterway like the Nieuwe Waterweg are presets too (estimated from typical particulars, not
  particular ships; 2026-12-02): `ropax` (a North Sea ro-ro passenger ferry, 230 m), `barge` (a CEMT class Va inland
  motor cargo vessel, 110 x 11.45 m), `tug` (a harbour tug, 32 m), `feeder` (a container feeder, 150 m, three tiers)
  and `cruise` (a cruise ship, 290 m). They hold their speed and answer the rudder, but on tight bends the barge and
  the cruise ship turn about twice as wide as real ones (tactical diameter 8 lengths: the estimate makes full shallow
  hulls too steady). The tug (L/B 2.4, C_b B/L 0.21) lies beyond the range Kijima's formulas were fitted on (C_b B/L
  up to about 0.16): there its yaw damping turned destabilising and the rudder lost its grip, so under the autopilot
  it spun on the spot; the estimate now takes C_b B/L at most 0.16 (2026-12-04), which gives the tug a tactical
  diameter of 1.8 lengths, about a harbour tug's. The autopilot also takes a waypoint once the ship is past it, not
  only within reach, so a bend tighter than the ship's turning circle no longer makes it circle the waypoint.
  A sixth, `tanker` (a product / chemical tanker, 142 m, 2026-12-03), came from the AIS recording, where tankers of
  about 135 m are the second most common ships after cargo ships; its tactical diameter is 3.4 lengths.
  All five sail in the clip *Five kinds of ship pass Hoek van Holland* (`experiments/hoek_van_holland_fleet.yaml`,
  rendered on win5090 on 2026-12-03, with the meshes imported into the editor tree the same day).
- **Current:** uniform and steady; it moves the track over the ground and leaves the ship's handling through the
  water unchanged.
- **Wind:** Blendermann (1994) with his parameters for 17 ship types (from Fossen's MSS toolbox) on each hull's
  windage, from the same convention as Open-Meteo's wind. In Beaufort 9 a head wind costs KVLCC2 about 0.8 kn, and a
  beam wind gives about 0.4° of drift.
- **Waves:** the mean wave drift in a JONSWAP sea. Along the ship, the added resistance of IMO
  MEPC.1/Circ.850/Rev.3 (the SNNM method); in long-crested head seas it agrees with IMO's simple formula within
  10 %. Across the ship, an estimate: full reflection on the ship's side in short waves. Waves do not yet rock the
  ship (no heave, roll or pitch), and the water in CARLA stays flat.

**Water** comes from the scenery, which on CARLA 1.0 needs the water-terrain patch
([Scenery on CARLA 1.0](#scenery-on-carla-10-and-on-baked-levels)); ships take its water level (`scenery.json`
"water").

</details>

### Steering a ship

A participant of kind `ship` stands on the bridge and gives rudder and engine orders; the AI and AIS ships sail around
her ([`shippilot.py`](coupledcarla/shippilot.py), [`shipinput.py`](coupledcarla/shipinput.py)). First version
(2026-12-26). [`experiments/hoek_van_holland_bridge.yaml`](experiments/hoek_van_holland_bridge.yaml) puts the
participant on a 150 m feeder leaving Hoek van Holland, with a tanker and a barge coming in and a container ship astern:

```bash
python -m coupledcarla.mapmaker "51.9755, 4.1250" --size medium --name hoek_van_holland
```

```bash
python -m coupledcarla.run experiments/hoek_van_holland_bridge.yaml
```

With `--headless` nobody has to steer: her `bot` follows a path and works the engine.

<img src="docs/img/ship_bridge.jpg" width="100%" alt="The view from the bridge of a container feeder leaving Hoek van Holland: containers ahead, a tanker coming in, the quay to starboard, and the conning display with heading, speed, rudder, engine, CPA and distance to the shore">

*The host's window on CARLA 1.0, on the Hoek van Holland port twin, engine just rung to full ahead.*

```yaml
participants:
- role: helm
  kind: ship
  hull: feeder                 # any preset, or {estimate: {...}}
  spawn: {lat: 51.9717, lon: 4.1325, heading: 300}
  speed_kn: 8                  # at the start (0: stopped)
  input: keyboard              # keyboard | gamepad | bot; station: true for a station of its own
  view: bridge                 # bridge | bridge_wing | chase
  water_depth_m: 16            # one depth for the whole map, for the shallow-water corrections (left out: deep water)
  telegraph: [0.3, 0.5, 0.7, 1.0]    # dead slow, slow, half, full: shares of the service revolutions
  bot:                         # without a person (headless, or input: bot)
    path: [[51.9738, 4.1240], [51.9762, 4.1155]]
    engine: [[20, half ahead], [190, stop], [200, half astern]]
    rudder: [[60, -10], [80, auto]]  # by hand, then the autopilot again
```

| Keyboard | Gamepad | |
|---|---|---|
| A / D | left stick | rudder to port / starboard in steps of 5°, held: 10° a second; the order stands when released |
| X | B | rudder midships |
| W / S | RB / LB | engine telegraph one step ahead / astern (four steps each way and stop) |
| H | X | heading autopilot on or off; with it on, A / D change the heading by 1° |
| Left / Right, Up | right stick | look around, look ahead |
| C, Z | Y | next view; the other bridge wing |
| Space, P | Back (short) | a short or a prolonged blast of her whistle |
| R | | the radar larger, hidden, and back |
| F | | the flash and beep to synchronise recordings, as for every participant |
| Esc | | ends the trial |

<details><summary><b>Wheel and conning panel, and automation with take-over requests</b></summary>

With `input: wheel` (`--input wheel` at a station) a car's steering wheel orders the rudder and its paddles step the
telegraph; the keys do the rest.

The host's window shows a conning panel (heading, rate of turn, speed through the water and over the ground, rudder ordered
and actual, engine ordered and actual revolutions, the closest point of approach (CPA) of the ship that comes nearest and
the distance to the shore) and a radar, without any setting; `displays: {cluster: false, radar: false}` takes them away. At
a station and in the frames of a headless run they are there when `displays` asks for them.

**Automation with take-over requests** works as for the car ([Study tools](#study-tools)): with `automation` she sails a
route by herself until a request hands her over, at a time, on a trigger, from T at the station or from the dashboard.
[`experiments/hoek_van_holland_bridge_takeover.yaml`](experiments/hoek_van_holland_bridge_takeover.yaml) asks when a barge
would pass too close:

```yaml
  automation:
    route: [[51.9717, 4.1325], [51.9738, 4.1240], [51.9762, 4.1155]]   # she starts at the first point; no spawn needed
    speed_kn: 8
    colregs: true              # gives way to other ships while automated (left out: she does not)
    triggers:
    - {cpa_m: 120, tcpa_s: 120, takeover: true}    # a ship would pass within 120 m in under 2 min: a request
    - {at_m: 900, speed_kn: 5}                     # 900 m along the route: 5 kn
    takeover: {at_s: 60, budget_s: 30, no_reaction: brake}
```

The person takes the helm with a rudder order, the telegraph, H or Enter (gamepad: Start); Enter hands her back, and she
picks up the route from its nearest point. Until then the wheel and the telegraph follow the automation, so she is taken
over as she sails. The request shows a flashing TAKE OVER box and beeps, at a station and at the host's window alike; it is
in `takeover.csv`, `events.csv` and the displays' `cues.csv` (`takeover_request`), and a headless run saves a picture at that
moment. Without a reaction in `budget_s` the engine stops her (`brake`: half astern until she lies still;
`stop`: engine stopped, she runs on) or the automation goes on (`keep`). `takeover.csv` has the car's columns. The budget
of 30 s, half astern and the bot's 5 s are our choices.

</details>

<details><summary><b>Take-over by the collision regulations, also on a private motor yacht</b></summary>

A request can say what it is about and what the collision regulations (COLREGs) ask of the person, and the analysis says
whether they did it. [`experiments/hoek_van_holland_yacht_takeover.yaml`](experiments/hoek_van_holland_yacht_takeover.yaml) puts the
participant at the helm of a 13 m private motor yacht that steers herself, with one encounter per trial:

| Trial | The other vessel | What the rules ask |
|---|---|---|
| `crossing_from_starboard` | crosses from starboard | rule 15: give way, do not cross ahead of her |
| `head_on` | comes on the opposite course | rule 14: alter course to starboard |
| `crossing_from_port` | crosses from port and gives way | rule 17: keep course and speed |
| `overtaking` | sails ahead, slower | rule 13: keep clear of her |

```yaml
  hull: motor_yacht            # or water_taxi, rib, workboat, or a ship (feeder, tanker, ...)
  automation:
    triggers:
    - {cpa_m: 40, tcpa_s: 70, takeover: true}      # any vessel that would pass within 40 m in under 70 s
    - {cpa_m: 40, tcpa_s: 70, meets: crossing, gives_way: true, takeover: true}    # only one that crosses and has priority
    takeover: {budget_s: 15, explain: rule}        # none | situation | rule
```

- **`explain`** sets what stands under TAKE OVER: nothing (`none`, as before), what comes from where (`situation`: "Vessel
  crossing, to starboard, 1.2 min"), or also the duty (`rule`: "Give way, do not cross ahead of her (rule 15)"). It can differ
  per trial or condition. The encounter is logged in every case.
- **`meets`** is `head_on`, `crossing`, `overtaking`, `overtaken`, `stopped`, `sail` or `oars`; **`gives_way`** is `true` or `false`.
- **What the person did** is in `ship_encounters.csv`: `rule`, `conduct`, `turn_deg` (largest alteration, + to starboard) and `tcpa_turn_s` (how
  long before the closest point it began), counted from the moment they took the helm. `conduct` is `kept`, `late`, `no action`, `turned to port`,
  `crossed ahead`, `did not stand on` or `contact`.
- **Without a person** the example's bot does what the rule asks; `bot: {from_takeover: true, rudder: [[0, 20], [6, 0], [40, auto]]}`
  counts its orders from the take-over.

The thresholds are ours, not the regulations': an alteration counts from 10° (5° when overtaking) or a fifth of the speed, and is late with less than
60 s to the closest point (20 s for small craft). It is a simple reading of rules 13 to 18, not a legal judgement.

</details>

<details><summary><b>Ships that react, bridge displays, sound, lights and contact</b></summary>

**Ships that react.** The AI ships keep their routes unless told otherwise. `ships.colregs: true`, or `colregs` on one
ship, makes them give way by the collision regulations' rules for head-on, crossing and overtaking
([`colregs.py`](coupledcarla/colregs.py)): to starboard, 20° or more, and back to the route when clear. She sails each alteration ahead in her own
ship model first and takes only one that keeps `shore_m` (20 m, our choice) of water beside her; where there is none she slows
down or stops her engine, and the log says so (`ship_no_room`). The ship that stands on acts when the other does not. `triggers` on a ship change her
speed or course, stop her or send her back to her route, at a place, a time or a CPA
([`shiproute.py`](coupledcarla/shiproute.py)). Ships replayed from AIS never react.

```yaml
ships:
  colregs: true                # or {cpa_m: 300, tcpa_s: 480, min_alter_deg: 20, max_alter_deg: 70, stand_on_s: 300, shore_m: 20}
  fleet:
  - {id: inbound, hull: tanker, route: [...], triggers: [{at_m: 700, speed_kn: 5}, {at_s: 120, course_deg: 100}]}
```

The rules give no distances: 300 m, 480 s, 20° and the rest are our choices. In a channel a ship needs less: with 300 m
she keeps far out and slow, so the example uses `{cpa_m: 220, tcpa_s: 240}`. Fairway rules, traffic lanes, fog, sound signals
and VHF are left out, so this gives plausible and repeatable ships, not a rule-proof pilot.

**Her bridge's displays** are drawn by the station and the host's window, with the car's designs and timed messages
([In-car displays](#sound-in-car-displays-and-designed-ehmis)): `cluster: true` is a conning panel (heading, rate of turn, speeds,
rudder and its order, engine, CPA, distance to the shore) and `radar` shows the ships around her with vectors over the
map's water ([`shipdisplay.py`](coupledcarla/shipdisplay.py)). `fov` or `screens: 3` widens the view.

```yaml
displays:
  cluster: true
  radar: {range_m: 1500, vector_min: 3, orientation: north_up, chart: true, cpa_alarm_m: 200}   # or head_up
  # radar: {show: large}       # normal | large | hidden: how it starts; `rect: [x, y, width]` places it
  messages: [{at: 5, seconds: 8, text: "Inbound tanker ahead"}]
```

The radar shows true positions, without clutter, shadows or errors, and the chart has no depths, buoys or fairway lines.
It stands below the horizon, so that it hides no ship ahead. Hatched grey is beyond the map, where nothing is known; brown is land.

**Sound** (`sound: {enabled: true}`): her engine by its revolutions and her generators, on top of the place's own sounds,
muffled inside the wheelhouse. Space gives a short blast of her whistle and P a prolonged one; with `ships.whistle: true`
a ship that gives way sounds rule 34's signal. Whistles follow the
collision regulations' Annex III in level and pitch by the ship's length (read in the
[US edition, 33 CFR 86.01](https://www.law.cornell.edu/cfr/text/33/86.01)). The engine's 58 dB(A) and the generators' 48 dB(A)
are our choices, under the 65 dB(A) limit for a navigating bridge (70 dB(A) on its wings) in section 4.2 of the
[IMO noise code](https://wwwcdn.imo.org/localresources/en/KnowledgeCentre/IndexofIMOResolutions/Documents/MSC%20-%20Maritime%20Safety/337%2891%29.pdf).
On board one also hears the other ships within 1.5 km (`sound.ships`; `true`: on the quay too): their engines, as loud
as [ES-TRIN 2025/1](https://www.cesni.eu/wp-content/uploads/2024/11/ES_TRIN_2025_signed_fr.pdf) article 8.10 allows an
inland vessel (70 dB(A) under way and 60 dB(A) lying still, at 25 m from her side), and their bow waves. That is a limit, not
a measurement, and we found no level for sea-going ships or for a bow wave, so both are our choices.

**Navigation lights** ([`shiplights.py`](coupledcarla/shiplights.py)). From sunset to sunrise, in fog (visibility under 1 km)
and in heavy rain every ship shows the lights of the collision regulations: white masthead lights (two from 50 m of
length), a green sidelight to starboard, a red one to port and a white sternlight, each over its own arc. They reach as far as
rule 22 asks for her length (6 nautical miles for the masthead lights and 3 for the others from 50 m), and less far in fog,
by Annex I's formula. `ships.lights` is `auto`, `true` or `false`. They are drawn over the picture on board a ship (at the
host's window, at a station, in saved frames), not in the pictures of people on shore or in the film cameras.
[`experiments/hoek_van_holland_bridge_night.yaml`](experiments/hoek_van_holland_bridge_night.yaml) has a trial on a clear
night and one in fog.

**Contact** ([`shipcontact.py`](coupledcarla/shipcontact.py)). A ship that a participant steers no longer sails through
others: at a contact the two lose the speed at which they close, push each other aside by their masses (with the water that
moves along, from the ship model) and slide past. The event says how fast they met and how much energy went into it.
`ships.contact: all` does the same between AI ships, whose trials otherwise stay as they were; `false` switches it off. It
does not rebound, there is no friction and no damage; an AI ship goes on with her route afterwards.

</details>

<details><summary><b>Other ports, analysis and logs</b></summary>

**Other ports, straits and canals.** [`experiments/ports`](experiments/ports) has a bridge experiment (`<port>_bridge.yaml`)
for all 32 [ports, straits and canals](#ports-worldwide), from Antwerp to the Suez Canal.
[`shipport.py`](coupledcarla/shipport.py) makes them from a port's ships experiment and its built map, and checks each start:
the ship lies in the map's water, clear of the shore, with room ahead, and her bot sails on without touching anything until
the trial or her lane ends (in Durban, where the lane ends at a quay, until she would come close to it).
[`bridge_starts.json`](experiments/ports/bridge_starts.json) has the numbers: replayed without CARLA for 191 to 300 s, no
ship came within 10 m of the shore or 22 m of the other ship. In 9 of the 32 a smaller ship than the port's usual one is
steered, as that one had no room. The lanes are those of the ships experiment, deep enough for its ships. Build a port's map
first (`python -m coupledcarla.ports --only <port>`). Four were run in CARLA 1.0 for 60 s with the bot at the helm (Durban,
Istanbul, the Kiel Canal, Los Angeles; 2026-12-30): no contact or grounding, at 0.96 to 1.00 of real time.

**Analysis.** After the trial, and with `python -m coupledcarla.analysis`, [`shipanalysis.py`](coupledcarla/shipanalysis.py)
writes `ship_encounters.csv` (per other ship: kind of encounter and who gives way, or `no risk`, least gap, CPA and time to it, PET, her
first action and how long before the CPA, contact), `ship_voyages.csv` (distance, speeds, orders, groundings, contacts)
and `ship_timeline.png`, and for an experiment `study_ship_encounters.csv` and `study_ship_voyages.csv`. The browser viewer
shows the water and each ship's outline.

**Logs.** `ship_bridge.csv` has one row per tick: the orders, the ship's state, the nearest CPA and its time, the least gap
to another ship and the distance to the shore. `ship_cpa.csv` has range, bearing, CPA, time to CPA and hull-to-hull gap for
every other ship, twice a second. `events.csv` gets `ship_telegraph`, `ship_autopilot`, `ship_aground` and
`ship_contact` (with the closing speed and the energy), for AI ships `ship_gives_way`, `ship_no_room` and `ship_start_moved`, and `ship_lights` when the lights go on or off; `summary.json` the least gap to each ship and the number of groundings and contacts. The participant's
ship is also in `ships.csv` and `frames.csv` (kind `ship`).

</details>

<details><summary><b>Stopping, shallow water and limits</b></summary>

**Stopping and going astern** need more than the MMG model, which holds for a ship going ahead. For a participant's ship
([`shipmodel.py`](coupledcarla/shipmodel.py), `all_quadrants`) an approximation takes over when the engine is stopped or
astern, when she goes astern, at large drift angles and when she turns almost on the spot; otherwise her forces are the
MMG model's own:

- the propeller in all four quadrants: the Wageningen B4-70 series coefficients (Smogeli 2006, PhD thesis NTNU, Table
  A.3), scaled to the hull's own thrust ahead; astern the engine gives 85 % of its power;
- the hull at low speed: the unified model of Yoshimura, Nakao & Ishibashi (2009, MARSIM), with their regressions;
- the rudder and the interaction factors going astern after Miyauchi et al. (2022).

`shipmodel.crash_stop` gives the stopping distance from full ahead to full astern. The tests hold six of the hulls against
the estimate and the 15-length criterion of IMO MSC/Circ.1053, within 35 %.

**Shallow water** (`water_depth_m`) scales the hull's coefficients after Kim et al. (2017). The turn widens as in their
KVLCC2 results, but less: at a depth of 1.2 draughts the model's tactical diameter is about half of theirs.

**Limits.**

- No propeller walk, bank effect, squat, forces between ships that pass close by, thrusters, tugs, anchors or mooring lines.
- The depth is one number for the whole map: she grounds at the water's edge, not on shoals. Where the map's water ends at
  the map's edge there is no shore. A grounded ship stops where she touched and can leave under her own power. With somebody on a ship the AI ships
  ground too, and one whose route starts on land starts at the first clear place along it (`ship_start_moved`). In other
  trials they sail as before, and `ship_on_land` says when one crosses the shore.
- A contact is two rigid bodies in the plane, over in one tick: no damage, no heel.
- The lights are hidden by other ships' hulls, not by buildings, quays or the ships' own superstructures. No lights for
  anchoring, towing or pilots, and an inland barge shows a sea-going ship's. No fog signals (rule 35).
- AI ships give way only with `colregs`, by the simple rules above.
- The shares of revolutions on the telegraph, 85 % power astern and the drift angles and turning rates between which
  the low-speed model takes over are our choices, not measurements. KVLCC2 stops shorter than real tankers of her size, as
  her published resistance is that of a 7 m model.

</details>

### A passenger on board

A participant of kind `ship_passenger` rides on a ship that others sail, as `av_passenger` rides in an agent's car
([`shiprider.py`](coupledcarla/shiprider.py)): an AI or AIS ship of `ships.fleet`, or the ship another participant steers.
[`experiments/hoek_van_holland_ship_passenger.yaml`](experiments/hoek_van_holland_ship_passenger.yaml) puts one on a ferry
that meets a tanker:

```yaml
participants:
- role: passenger
  kind: ship_passenger
  ship: ferry                  # an id of ships.fleet, or the role of a participant who steers a ship
  view: deck                   # deck | bridge | bridge_wing | chase
  side: port                   # the rail they stand at
  look: -90                    # degrees from ahead, + to starboard (left out: over the rail on deck, else ahead)
  input: keyboard              # Left/Right: look round, Up: back; station: true for a station of its own
  response: {button: true, slider: true}
  bot: {look: [[20, -45], [60, -90]]}    # without a person: faces these directions from these times
```

They steer nothing; the answers (`response`), sound and displays work as at other stations. `place: [forward, starboard,
up]` stands them elsewhere on board, in metres from amidships on the waterline. `ship_passenger.csv` has every tick where they
stood and looked, the ship's heading, turn and speed, and the nearest other ship. They cannot walk about, and the deck is steady: the
ships do not heave, roll or pitch.

### How a ship looks

<details><summary><b>How the meshes are made</b></summary>

On CARLA 1.0, a mesh made from the hull's particulars by [`tools/ship_mesh.py`](tools/ship_mesh.py)
(numpy, no third-party model: a generic VLCC of KVLCC2's size, a container ship of KCS's with 40 ft containers
four tiers high, and since 2026-12-03 the five generic ships, each in its own style: the ferry and the cruise ship
with their decks of windows and lifeboats, the barge with hatch covers, the feeder with three tiers, the tug; 11,600
to 19,400 triangles each, with navigation lights; the seven of 2 December imported on win5090's CARLA 1.0 tree on
2026-12-03; the product tanker, added the same day, not yet) and
imported headless by [`tools/ue_ship_assets.py`](tools/ue_ship_assets.py) into `/Game/CoupledCarla/Ships` (an editor
server reads it there; the release package needs the street content pack built again, not done yet). Tested headless on lin5080
(CARLA 1.0 editor server, `-nullrhi`, 2026-11-27): both tankers of the Hoek van Holland experiment sailed with the mesh
at 0.1 ms per tick for the two, with the current slowing the inbound one to 7.2 kn over the ground and speeding the
outbound one to 8.8 kn. First rendered on win5090's CARLA 1.0 editor server (2026-11-30, the clip
`hoek_van_holland_ships` in [`experiments/videos/ships.yaml`](experiments/videos/ships.yaml)): both ships on their
meshes, the tanker at her waterline with her reflection. That render showed three faults, now fixed: the river beyond
400 m of the participants was not loaded (a grey plane), water tiles along the banks stood as slanted plates (both in
[Water on CARLA 1.0](#scenery-on-carla-10-and-on-baked-levels)), and the shore camera stood by the Berghaven, whose
pier hid the tanker's hull (it now stands on the channel's bank west of it). The clip now cuts between its three
cameras (shore, dike, air; `edit: cut` in [`tools/make_videos.py`](tools/make_videos.py), 8 s each); before, a film
clip showed only its first camera. Rendered again with the fixes (2026-11-30): the river is reflective across the
map and the shore camera sees the tanker's whole hull. Rendered a third time (2026-12-02) with the water carried on
past the map's edge and the realism guard reading water and CARLA 1.0's unlabelled meshes: from the air the river goes
on to the horizon's haze, with the grey ground slab left on land beyond the map's edge (the Rozenburg land tongue)
and past the 1.5 km; the guard passed the dike and air cameras and rejected the shore one, whose sky and grass filled
80 % of the frame. Rendered a fourth time (2026-12-02 16:05) with the shore camera 1 m from the water's edge (water 44 %
of its frame, grass 4 %): the guard passes all three cameras. Land beyond the roads' reach inside the map now gets
ground tiles too (Hoek van Holland: 43), and a cut clip's sound follows its cameras. Any other server gets `shapes`: boxes a beam wide along the hull, a deckhouse and a funnel (CARLA's basic shapes scale only uniformly).
CARLA sets a prop's scale back to 1 whenever it moves it, so on a ship under way these boxes shrink to 1 m: use the meshes.

The small craft (motor yacht, water taxi, RIB, sailing yacht, rowing boat, workboat) have meshes too, from
[`tools/craft_mesh.py`](tools/craft_mesh.py) (2026-12-28; 1,200 to 2,500 triangles each), built and imported by the same two
commands: `python -m tools.ship_mesh OUT craft`, then `tools/ue_ship_assets.py --src OUT`.

</details>

Figures are clickable: each opens an interactive version (the ship can be turned round).

[![The eight ships at one scale: KVLCC2, the cruise ship, KCS, the ro-pax ferry, the feeder, the product tanker, the barge and the tug](docs/img/ships_fleet.png)](https://htmlpreview.github.io/?https://github.com/bazilinskyy/coupled-carla/blob/main/docs/img/ships_fleet.html)

[![The KVLCC2 tanker and KCS container ship meshes: red antifouling below the waterline, the accommodation and funnel aft, containers on the KCS](docs/img/ships_look.png)](https://htmlpreview.github.io/?https://github.com/bazilinskyy/coupled-carla/blob/main/docs/img/ships_look.html)

[![The forces on KVLCC2 holding her course in wind and waves, drawn where they act](docs/img/ships_forces.png)](https://htmlpreview.github.io/?https://github.com/bazilinskyy/coupled-carla/blob/main/docs/img/ships_forces.html)

[![35° turns of KVLCC2 with measured and with estimated coefficients, and of the estimated KCS](docs/img/ships_estimate.png)](https://htmlpreview.github.io/?https://github.com/bazilinskyy/coupled-carla/blob/main/docs/img/ships_estimate.html)

[![KVLCC2 turning circles in still water, current, wind and waves](docs/img/ships_turning.png)](https://htmlpreview.github.io/?https://github.com/bazilinskyy/coupled-carla/blob/main/docs/img/ships_turning.html)

[![The 7 m KVLCC2 model against the paper's turning and zig-zag results](docs/img/ships_validation.png)](https://htmlpreview.github.io/?https://github.com/bazilinskyy/coupled-carla/blob/main/docs/img/ships_validation.html)

[![KVLCC2's added resistance in regular waves by wave direction](docs/img/ships_waves.png)](https://htmlpreview.github.io/?https://github.com/bazilinskyy/coupled-carla/blob/main/docs/img/ships_waves.html)

```bash
python -m pytest tests/test_shipmodel.py tests/test_ships.py   # the model and the trial side (no CARLA)
python -m tools.ship_figures                                    # these figures (plotly, kaleido)
python -m tools.ship_mesh build/ships                           # the ship meshes (glTF), then tools/ue_ship_assets.py
```

### Real ship traffic: an AIS recording

Studies that simulate realistic ship traffic build it from
historical AIS records turned into statistics per route: ships per hour and the time between them, ship types and
dimensions, speeds, courses and lateral positions (Xiao, van Gelder & Ligteringen 2015, Ocean Engineering, for a
Rotterdam port channel; also a published procedure for marine traffic simulation with AIS data, and replayed AIS
in bridge simulators). Density
maps such as EMODnet's vessel density (AIS hours per km², 1 km grid) cover only sea waters, not rivers, and give no
routes or timings. As no open historical AIS covers the Nieuwe Waterweg, coupled-carla records its own:

| | |
|---|---|
| Place | Hoek van Holland and the Nieuwe Waterweg: 51.955-51.995 N, 4.06-4.19 E |
| Period | 2026-12-02 15:41:47 to 2026-12-09 15:41:47 CET (14:41:47 UTC both), seven days; a first run of five minutes before it (14:34-14:39 UTC, 327 events) is kept apart |
| Source | [Open Waters AIS](https://openwaters.io/ais/) (anonymous WebSocket, no key; free for non-commercial use), which merges the aisstream.io feed, AISHub and volunteer receivers |
| Recorder | [`tools/ais_record.py`](tools/ais_record.py), on the lab's Mac mini |
| First minute | 178 messages from 82 ships |
| First day | 41,162 messages by 2026-12-03 15:32 CET; 313 ships on 3 December up to then (cargo ships and tankers about 135 m at about 8 kn, tugs, pilot boats, the Stena ferries at about 12 kn); six dropped connections, each taken up again within seconds |

<details><summary><b>The recording, and replaying real ships</b></summary>

Each line of the recording is one AIS event with two times, both UTC: `time`, when Open Waters received the message
(ISO 8601, nanoseconds), and `recv_utc`, when the recorder received it (ISO 8601, microseconds); the decoded message
adds the AIS second of the minute (`Timestamp`). Position reports carry position, speed and course over ground and the
heading; static messages the name, ship type and dimensions. One gzip file per UTC day of reception, appended once a
minute in closed blocks, so it can be read while recording and a crash loses at most a minute; `status.json` gives
the events and ships so far and the first and last event's time. The recording is not in this repository (it stays on
the lab machine). Every event names its source and licence: a figure or video made from it credits aisstream.io,
AISHub and the volunteer receivers as Open Waters asks. Next: the statistics per direction and time of day from the
week, and a generator that draws a trial's ships from them onto the hulls above.

```bash
pip install websockets
python tools/ais_record.py --bbox 51.955 4.06 51.995 4.19 --out ais/hoek_van_holland --days 7
```

**Replaying real ships.** A fleet entry can carry a `track` instead of a `route`: a ship's recorded AIS positions,
`[[t_s, lat, lon, heading_deg, sog_kn], ...]` in trial time, which [`ships.py`](coupledcarla/ships.py) plays back as
it happened (`TrackPlayer`: positions interpolated between the fixes, the AIS heading or else the course, no model;
the ship appears at her first fix and stays or leaves at her last). [`tools/ais_tracks.py`](tools/ais_tracks.py) turns
a time window of the recording into such a fleet: every ship that moved, with a look picked from its AIS type and
length; fixes on land (with a port tile's water layer) and impossible jumps are dropped, and a track is split where the
feed leaves a gap of more than two minutes, so that no ship crosses a quay on a straight line. The anonymous feed is
thinned (a moving ship every 30-60 s), so tracks are coarse. The tracks stay out of git: an experiment points at them
with `ships.fleet_file` ([`experiments/hoek_van_holland_replay.yaml`](experiments/hoek_van_holland_replay.yaml)).
Between 08:00 and 09:00 UTC on 3 December 2026, 32 moving ships in the Maasmond tile: feeders and cargo ships, tugs
and the boatmen's launches, two large ro-ro ships.
The clip *Real ships at Hoek van Holland, replayed from AIS* shows eight ships of 14:29-14:33 CET on 3 December on
their tracks; its cameras were aimed from the run's own `ships.csv` (a first try, aimed like the staged clips, showed
empty water: the real ships were 0.5-3.6 km off, out of view).

[![An hour of real ship tracks at the port entrance, drawn over the aerial photo and coloured by their look in the replay](docs/img/ais_replay.png)](https://htmlpreview.github.io/?https://github.com/bazilinskyy/coupled-carla/blob/main/docs/img/ais_replay.html)

```bash
python tools/ais_tracks.py ais/hoek_van_holland --start 2026-12-03T08:00:00Z --minutes 60 --bbox 51.94 4.02 52.00 4.16 \
    --water ~/port-twin/maasmond/water_5m.npz --out ais/hoek_van_holland_replay.yaml --figure docs/img/ais_replay --tile ~/port-twin/maasmond
```

</details>

<details><summary><b>Traffic statistics</b></summary>

**Traffic statistics.** [`tools/ais_stats.py`](tools/ais_stats.py) counts the ships crossing a gate line across the
channel and gives, per direction, crossings per hour of day, the looks and lengths, speeds, where in the channel they
cross and the time between ships: the input for generated traffic. With the water layer, a ship's track pieces are
joined again across a feed gap where the straight line between them stays on navigable water, so a ship that passes
the gate inside a gap is counted too (without it, the first day's count was half as high). Over the recorded week
at Hoek van Holland (2 December 15:00 to 9 December 14:41 UTC, 167.7 hours): 568 crossings in and 545 out by 606
ships, 3.4 and 3.3 an hour, a median 11 to 12 minutes between ships in each direction. Ships keep right: outbound
ones mostly cross 355-515 m from the north bank (middle half; median 413 m), inbound ones 500-605 m (median 554 m),
and the boatmen's launches run along the north bank. Feeders, the most common look (222 in, 215 out), sail at a
median 8.8 kn in and 10.6 kn out; tugs and barges are slowest (6.5-8.2 kn). The thinned feed can still miss a ship,
so counts are a lower bound. The first 38 hours (to 4 December 05:00 UTC), a Wednesday afternoon to a Friday
morning, were busier: 140 in and 143 out, about 3.7 an hour each way.

[![Ships crossing the Nieuwe Waterweg at Hoek van Holland: crossings by hour, where in the channel they cross, and speeds by look](docs/img/ais_stats.png)](https://htmlpreview.github.io/?https://github.com/bazilinskyy/coupled-carla/blob/main/docs/img/ais_stats.html)

```bash
python tools/ais_stats.py ais/hoek_van_holland --gate nieuwe_waterweg --from 2026-12-02T15:00:00Z --to 2026-12-09T14:41:47Z \
    --water ~/port-twin/maasmond/water_5m.npz --out ais/stats_nieuwe_waterweg.json --figure docs/img/ais_stats
```

</details>

<details><summary><b>Generated traffic, and the port's fairways</b></summary>

**Generated traffic.** [`tools/ais_traffic.py`](tools/ais_traffic.py) fits a traffic model at the gate and draws
fleets from it for any hour, length and seed, sailed by the MMG model rather than replayed (as in AIS-based port
traffic simulation, Xiao, van Gelder & Ligteringen 2015). Ships arrive at the gate as a Poisson process per
direction whose rate follows the hour of day, at least two minutes apart; each arrival takes a real crossing of the
same direction at random, with its look, its speed at the gate and its path through the area, so looks, speeds,
lanes and the routes into the harbours keep their real shares and belong together (a tug keeps a tug's path). The
paths are clipped to the map's box and sailed once by the hull's MMG model: a path the hull cannot follow is left
out, and each ship is timed from that run so it passes the gate when drawn, with ships already under way at the
start set ahead (`advance_s`). The figure checks the model against the recording: crossings per hour of day and the
time between ships. Like the replays, the model and the fleets stay out of git
([`experiments/hoek_van_holland_traffic.yaml`](experiments/hoek_van_holland_traffic.yaml) reads one through
`ships.fleet_file`).

Fitted on the full week on 9 December 2026 (2 December 15:00 to 9 December 14:41 UTC, 167.7 hours): 563 crossings
in and 539 out, 3.4 and 3.2 an hour, with 548 inbound and 530 outbound paths to draw from (361 and 329 of them can
be sailed on the station map). The 38-hour draft of 4 December had 140 in and 143 out, about 3.7 an hour each way,
and 136 and 139 paths: its hours, a Wednesday afternoon to a Friday morning, were busier than the week (Thursday had
97 in and 100 out, Saturday 70 and 66, Sunday 70 and 57). With seven days behind every hour of the day instead of
one or two, the hourly rates are steadier: 2.1 to 4.7 an hour inbound and 1.5 to 4.8 outbound (the draft: 2.3 to
6.1 and 1.9 to 6.2), with the fewest ships at night and the most from 06:00 to 10:00 UTC inbound and from
13:00 to 17:00 UTC and in the evening outbound. The median time between ships going the same way is 11.6 minutes in and 11.8 out (the draft:
9.7 and 9.8). The looks are shared out much as before (feeders 40 %, tankers 22-25 %, tugs and launches 19-20 %,
inbound 25 % in the draft); ro-pax ferries went from 2 % to 4 %. Across 40 drawn fleets for the station map (seeds 1 to 40, ten minutes from 13:00
UTC, 84 ships) every ship reached the end of its route, at most 61 m off its path (median 14 m), and passed the
gate within 5 s of its drawn time when sailed again from the fleet file's rounded speed and start. The clip
*Generated ship traffic at Hoek van Holland* was re-rendered on the week's model on 14 December 2026: seed 38 at 11:00 now draws
ships that enter after the clip's window, so the clip uses seed 112, whose product tanker crosses the station's gate as the window opens
(60 s), the feeder outbound already past it.

[![Generated ship traffic against the AIS recording: crossings per hour of day, minutes between ships and the paths the generator draws from](docs/img/ais_traffic.png)](https://htmlpreview.github.io/?https://github.com/bazilinskyy/coupled-carla/blob/main/docs/img/ais_traffic.html)

```bash
python tools/ais_traffic.py fit ais/hoek_van_holland --gate nieuwe_waterweg --from 2026-12-02T15:00:00Z \
    --to 2026-12-09T14:41:47Z --water ~/port-twin/maasmond/water_5m.npz --out ais/traffic_nieuwe_waterweg.json \
    --figure docs/img/ais_traffic
python tools/ais_traffic.py fleet ais/traffic_nieuwe_waterweg.json --hour 13 --minutes 10 --seed 1 \
    --bbox 51.96921 4.11479 51.98179 4.13521 --out ais/hoek_van_holland_traffic.yaml
```

**The port's fairways (14 December 2026).** A second anonymous recording (5 to 12 December, `tools/ais_record.py
--corridor rotterdam_port`: three boxes along the Nieuwe Waterweg and the Nieuwe Maas to Waalhaven and over Europoort's
canals, 96 km2) gives the traffic further into the port. `tools/ais_stats.py` has gates there, each placed across the
channel where the recorded tracks pass (the banks from the port tile's water layer where it covers them), and the
traffic model is fitted at each, 167 hours from 5 December 08:00 UTC:

| Gate | In | Out | An hour each way | Paths in / out |
|---|---|---|---|---|
| `maassluis`: the Nieuwe Waterweg at Maassluis | 614 | 494 | 3.7 / 3.0 | 612 / 492 |
| `vlaardingen`: the Nieuwe Maas at Vlaardingen | 382 | 389 | 2.3 / 2.3 | 233 / 234 |
| `beerkanaal`: the Beerkanaal (Europoort) | 213 | 209 | 1.3 / 1.3 | 87 / 107 |

At Maassluis the tracks are joined across gaps where the chord lies on tile 2's water (`--water`), as at Hoek van
Holland: without it the same week counts 217 in and 197 out there. Vlaardingen and the Beerkanaal lie outside both
tiles' water layers, so their tracks are not joined and their counts are lower bounds, as all of these are (the
anonymous feed is thinned, more so with three boxes on one connection). Maassluis matches the week at Hoek van
Holland (3.4 and 3.2 an hour): the ships that enter the Nieuwe Waterweg sail on past Maassluis. The Calandkanaal's
gate lies at the edge of the recorded boxes (36 crossings in the week) and is not fitted. Not covered: the sea
approach and the Maasmond, which the recording's boxes leave out (the 100 km2 cap). Figures (clickable):

[![Generated ship traffic at Maassluis against the AIS recording](docs/img/ais_traffic_maassluis.png)](https://htmlpreview.github.io/?https://github.com/bazilinskyy/coupled-carla/blob/main/docs/img/ais_traffic_maassluis.html)
[![Generated ship traffic at Vlaardingen against the AIS recording](docs/img/ais_traffic_vlaardingen.png)](https://htmlpreview.github.io/?https://github.com/bazilinskyy/coupled-carla/blob/main/docs/img/ais_traffic_vlaardingen.html)
[![Generated ship traffic in the Beerkanaal against the AIS recording](docs/img/ais_traffic_beerkanaal.png)](https://htmlpreview.github.io/?https://github.com/bazilinskyy/coupled-carla/blob/main/docs/img/ais_traffic_beerkanaal.html)

```bash
python tools/ais_traffic.py fit ais/rotterdam_port --gate maassluis --from 2026-12-05T08:00:00Z \
    --to 2026-12-12T07:00:00Z --bbox 51.88 3.99 51.97 4.51 --water ~/port-twin/nieuwe_waterweg/water_5m.npz \
    --out ais/traffic_port_maassluis.json --figure docs/img/ais_traffic_maassluis
```

</details>

### A twin of the port of Rotterdam

The next step is a 1:1 twin of the port of Rotterdam, from the North Sea to the city: the Maasmond, the Nieuwe
Waterweg, Europoort, the Maasvlakte, the Botlek and the river up to Waalhaven, with its roads, terminals, quays and
cranes, real ship traffic on its real channels, and people on shore and on board. The area is about 40 x 27 km,
roughly 15 times the Eindhoven city twin, so it is built as tiles of the city twin's size, the first being the
Maasmond (Hoek van Holland and the port entrance). The plan, the data and the checks a tile must pass are in
[docs/rotterdam_port.md](docs/rotterdam_port.md). The first two twins are baked (2026-12-14): `HoekVanHollandPort` on
the station map's square and `MaassluisPort` on the Maassluis riverfront, each a 1.4 km square with 3DBAG buildings and
its tile's water (`python -m coupledcarla.mapmaker "51.9755, 4.1250" --twin --size medium --port-tile
~/port-twin/maasmond`; docs/rotterdam_port.md, "The first port twins"). Ship traffic for the port's fairways (Maassluis,
Vlaardingen, the Beerkanaal) is fitted on a week of AIS ([Real ship traffic](#real-ship-traffic-an-ais-recording),
"The port's fairways"). From the test drives (60 s on each, win5090):

<table>
<tr>
<td width="50%" valign="top"><img src="docs/img/port_twin_hoek_van_holland.jpg" alt="Driving through Hoek van Holland in the HoekVanHollandPort twin: brick houses, a red cycle path, the river behind"><br><sub><b>HoekVanHollandPort</b>: by the station, 2,025 3DBAG buildings, the river behind; 27 SUMO vehicles round the driver, 0 collisions</sub></td>
<td width="50%" valign="top"><img src="docs/img/port_twin_maassluis.jpg" alt="Driving along a quay in the MaassluisPort twin: brick fronts, parked bikes, the harbour"><br><sub><b>MaassluisPort</b>: along the harbour quays, 3,292 3DBAG buildings, 26 water bodies of tile 2; 17 SUMO vehicles, 0 collisions</sub></td>
</tr>
</table>

<details><summary><b>Data, water and port objects of the tiles</b></summary>

[`tools/port_tile_data.py`](tools/port_tile_data.py) pulls a tile's open data and reports what each source covers;
[`tools/port_tile_figure.py`](tools/port_tile_figure.py) draws it. For the Maasmond tile (67 km², 2026-12-03):
13,860 3DBAG buildings; AHN terrain over the land; Rijkswaterstaat's bed levels over the river, the port entrance and
the sea (1 m and 20 m grids, CC0), so heights are known for 77 % of the box; 57 buoys and beacons (Rijkswaterstaat,
CC0); in BGT 275 jetties, 52 pontoons, 20 breakwaters, 834 storage tanks and 46 wind turbines, quay walls and sheet
piles in places; in OpenStreetMap 269 gantry cranes and 601 storage tanks. Two gaps: the port's own basins have no
open depths (the white areas on the right; the port authority keeps them), and most terminal quays are not drawn as
quay walls in BGT, so their edges come from the water's edge.

[![The Maasmond tile: the aerial photo with cranes, tanks, buoys, jetties and quay walls, and the ground and bed heights from AHN and Rijkswaterstaat](docs/img/port_maasmond.png)](https://htmlpreview.github.io/?https://github.com/bazilinskyy/coupled-carla/blob/main/docs/img/port_maasmond.html)

Twins built with carla-digitaltwins have no water: AHN leaves the water empty and the pipeline fills it from the land
around it. [`tools/port_water.py`](tools/port_water.py) makes a tile's water layer for the export: the BGT water areas,
and under them one bed in NAP from Rijkswaterstaat's grids (the sea access channel's LAT grid shifted by the -1.10 m
measured where it overlaps an NAP grid). In the Maasmond tile 19 of the 32.6 km² of water have a measured bed (the
Nieuwe Waterweg at a median -17.6 m NAP, the sea access channel at -24.9 m); the port basins, 12.8 km², get the
nearest measured bed as a marked placeholder until the port's soundings or design depths replace it; ditches and
ponds keep their outline without a bed. With it, heights are known for 96 % of the tile.

[![The Maasmond tile's water layer: where each height comes from (AHN, the 1 m and 20 m bed grids, estimated basins) and the ground and bed heights](docs/img/port_maasmond_water.png)](https://htmlpreview.github.io/?https://github.com/bazilinskyy/coupled-carla/blob/main/docs/img/port_maasmond_water.html)

Tile 2, the Nieuwe Waterweg to Maassluis (51.90-51.97 N, 4.14-4.27 E), has the same open-data steps done
(2026-12-05): 45,176 buildings, 52 fairway marks, 20.4 km² of water of which the river's 6.8 km² have a measured bed
(to -27.4 m NAP) and Rozenburg's basins, 7.7 km², the placeholder; no sea grids this far in, no cranes, and BGT's
2,030 tanks include many small greenhouse tanks (see [docs/rotterdam_port.md](docs/rotterdam_port.md)).

[![Tile 2 (Nieuwe Waterweg): where each height comes from and the ground and bed heights](docs/img/port_nieuwe_waterweg_water.png)](https://htmlpreview.github.io/?https://github.com/bazilinskyy/coupled-carla/blob/main/docs/img/port_nieuwe_waterweg_water.html)

A generated map near the port can take its surroundings from a tile: `map.scenery.port_tile: ~/port-twin/maasmond`
under the place's `map:` ([`coupledcarla/porttile.py`](coupledcarla/porttile.py), as in
[`experiments/places/hoek_van_holland.yaml`](experiments/places/hoek_van_holland.yaml)). For 3 km past the map's edge
the scenery then lays water only where the tile's water layer has navigable water and grass elsewhere (320 m squares,
split to 40 m along the banks), each land square a plane on AHN smoothed over 160 m and split further where the plane
misses it by more than 0.5 m, so neighbouring squares meet without steps, and bent into the map's own ground over
the first 160 m; and it builds the breakwaters, groynes and jetties from OSM
and BGT as rows of cubes as wide as the structure, their crests from AHN where it measured them (else an assumed
height above the water; jetties more than 1.5 km out are left out). The land and structures stay loaded all trial,
like the water, so the far bank shows instead of the run's grey ground slab. The tile's files must be on the machine
that builds the scenery (`python -m coupledcarla.mapbuild <place> --scenery`); without them it falls back to
carrying the river on past the edge. The breakwaters and groynes get rubble flanks of CARLA's rocks, and the tile's
port objects stand in the map too: buoys, storage tanks, cranes, container stacks and light towers, from
[`tools/port_mesh.py`](tools/port_mesh.py) imported with [`tools/ue_port_assets.py`](tools/ue_port_assets.py) as
`/Game/CoupledCarla/Port` (`map.scenery.port_rocks: false` or `port_objects: false` leave them out). The rocks and
buoys (kind `harbour_near`) come and go with the cells near the cameras and participants like the street furniture;
the rest of the port stays loaded. Beyond the 3 km
of port scenery, carla-digitaltwins' far ring (`coupledcarla/farring.py`) carries the land on to the horizon.

The port's objects come into one catalogue ([`tools/port_objects.py`](tools/port_objects.py)): in the Maasmond 27
fairway buoys and 30 fixed lights from Rijkswaterstaat (shape, colours, topmark, light and its rhythm), 831 storage
tanks from BGT with their heights from AHN's surface model (716 measured, median 12 m), 269 cranes from OSM (60
ship-to-shore, 189 yard gantries; lidar rarely hits a boom, so most get a typical height for their role, marked as
assumed), 46 wind turbines and 6 lighthouses. [`tools/port_mesh.py`](tools/port_mesh.py) makes their meshes: the
buoys in IALA region A's shapes and colours, cardinal marks with their black topmarks, and a tank scaled per tank.
For the cranes, OSM's 58 seamark points are ship-to-shore cranes, its ~300 m outlines are yard crane runways and its
long lines are crane rails, so the catalogue places 126 ship-to-shore cranes (booms towards the nearest navigable
water), 378 yard gantries and 43 bulk machines, with generic meshes for each (counts on runways and rails assumed).
The automated stacking blocks under the yard runways get container stacks: 901 segments of four 40 ft bays, 6-12 rows
wide, stacks 0-5 high in mixed colours (heights and colours assumed); on the aerial photo they fall on the real
blocks of ECT Delta and Euromax. The 30 fixed lights stand on 17 structures: three pairs of leading-line towers (32 m
in front, up to 49.5 m behind, red/white and black/white, lines at 107°, 112° and 116°), harbour and bank lights and
two groyne beacons, each with its lights at their heights.

[![The Maasmond's fixed light structures at their heights: leading-line towers, harbour lights and beacons with their lights](docs/img/port_lights.png)](https://htmlpreview.github.io/?https://github.com/bazilinskyy/coupled-carla/blob/main/docs/img/port_lights.html)

[![Container stacks: the segments and yard gantries drawn over the aerial photo of ECT Delta and Euromax, and one block in 3D](docs/img/port_stacks.png)](https://htmlpreview.github.io/?https://github.com/bazilinskyy/coupled-carla/blob/main/docs/img/port_stacks.html)

[![Port cranes for the twin: a ship-to-shore crane over a 230 m container ship, a yard gantry and a bulk machine on rails, at one scale](docs/img/port_cranes.png)](https://htmlpreview.github.io/?https://github.com/bazilinskyy/coupled-carla/blob/main/docs/img/port_cranes.html)

[![The Maasmond's fairway buoys at one scale: conical green, can red, spars, cardinal marks, preferred-channel spheres and a pillar buoy](docs/img/port_objects.png)](https://htmlpreview.github.io/?https://github.com/bazilinskyy/coupled-carla/blob/main/docs/img/port_objects.html)

```bash
python tools/port_tile_data.py maasmond --out ~/port-twin/maasmond     # the open data of a tile (outside git)
python tools/port_tile_figure.py ~/port-twin/maasmond --out docs/img   # its coverage figure (plotly, kaleido)
python tools/port_water.py ~/port-twin/maasmond --figure docs/img     # its water layer: water areas, bed in NAP, sources
python tools/port_objects.py ~/port-twin/maasmond                    # its port objects: marks, tanks, cranes, turbines
python -m tools.port_mesh ~/port-twin/maasmond/port_objects.json build/port --figure docs/img   # their meshes
```

</details>

### Ports worldwide

Eighteen generated port maps, three per inhabited continent (a large, a medium and a small port), each a 1.4 km
square on the waterfront, with a driver experiment and one with ships
([`experiments/ports.yaml`](experiments/ports.yaml); `python -m coupledcarla.ports` writes
`experiments/ports/<slug>.yaml` and `<slug>_ships.yaml` and builds the maps):

| Continent | Large | Medium | Small |
|---|---|---|---|
| Africa | 🇿🇦&nbsp;Durban (Victoria Embankment), left-hand | 🇰🇪&nbsp;Mombasa (Kilindini), left-hand | 🇸🇳&nbsp;Dakar (port) |
| Asia | 🇨🇳&nbsp;Shanghai (Huangpu, the Bund) | 🇰🇷&nbsp;Busan (North Port) | 🇮🇳&nbsp;Kochi (Mattancherry), left-hand |
| Europe | 🇩🇪&nbsp;Hamburg (Landungsbrücken) | 🇧🇪&nbsp;Antwerp (Scheldt quays) | 🇲🇹&nbsp;Valletta (Grand Harbour), left-hand |
| North America | 🇺🇸&nbsp;Los Angeles (San Pedro) | 🇨🇦&nbsp;Halifax (harbour) | 🇺🇸&nbsp;Juneau (cruise docks) |
| South America | 🇧🇷&nbsp;Santos (port) | 🇨🇱&nbsp;Valparaíso (port) | 🇦🇷&nbsp;Ushuaia (port) |
| Oceania | 🇦🇺&nbsp;Sydney (Port Botany), left-hand | 🇳🇿&nbsp;Auckland (Waitematā), left-hand | 🇳🇨&nbsp;Nouméa (Grande Rade) |

**Straits and canals.** Fourteen more waterfronts of the same kind, on the water that much of the world's shipping passes:

| Kind | Places |
|---|---|
| Straits | 🇹🇷&nbsp;Istanbul (Bosphorus), 🇹🇷&nbsp;Çanakkale (Dardanelles), 🇮🇷&nbsp;Hormuz Island, 🇸🇬&nbsp;Singapore (Marina South), 🇭🇰&nbsp;Hong Kong (Victoria Harbour), 🇩🇰&nbsp;Helsingør (Øresund), 🇮🇹&nbsp;Messina, 🇪🇸&nbsp;Tarifa (Gibraltar), 🇯🇵&nbsp;Shimonoseki (Kanmon) |
| Canals and rivers | 🇪🇬&nbsp;Suez Canal (El Qantara), 🇪🇬&nbsp;Port Said, 🇵🇦&nbsp;Panama Canal (Balboa), 🇩🇪&nbsp;Kiel Canal (Rendsburg), 🇳🇱&nbsp;Rotterdam (Nieuwe Maas) |

![Twelve places on the water with a ship or boat under way: Istanbul, Çanakkale, the Suez Canal, the Kiel Canal, the Panama Canal, Singapore, Hong Kong, Rotterdam, Bergen, Delft, Amsterdam and Copenhagen](docs/img/waterways.jpg)

*Frames from CARLA 1.0, each of a ship or boat of the place's own experiment (`tools/waterway_shots.py`).*

`python -m coupledcarla.ports --only suez_canal` builds one. Each port, strait and canal comes with these experiments in
`experiments/ports/`:

| File | What happens |
|---|---|
| `<slug>.yaml` | you drive along the waterfront |
| `<slug>_ships.yaml` | two ships pass, others lie at the quays or at anchor where the map has berths |
| `<slug>_bridge.yaml` | you stand at the helm of the port's ship |
| `<slug>_traffic.yaml` | an hour of ships at the real rate and mix of types (Istanbul, Suez, Port Said, Panama; IMF PortWatch) |

Each was driven and sailed in CARLA 1.0, with the ships' distances, collisions and speed in
[`docs/waterway_tests.md`](docs/waterway_tests.md). A map with much scenery runs well below real time there: see the
real-time factors before you plan a study with a participant. They are from a shared machine and do not rank the places.
`server.omit_static_actors: true` makes these maps two to three times faster to drive, where the server has it
([docs/waterways.md](docs/waterways.md#speed)).

<details><summary><b>Where water, terrain and buildings come from, and the smoke test</b></summary>

The Dutch port tiles come from Dutch registers (BGT water, AHN terrain, Rijkswaterstaat bed levels); these come from
global open data ([`coupledcarla/worldport.py`](coupledcarla/worldport.py)), into the same tile form, so
`map.scenery.port_tile` and the ships work on them unchanged:

- **water**: OpenStreetMap. OSM has no polygon for the sea: it is cut from the box along `natural=coastline` (land on
  the way's left, the sea on its right), with `natural=water` and `waterway=riverbank|dock` areas. The navigable part
  (the sea, rivers, harbours, docks, and untyped water of 0.02 km² or more joined to them) is also the map's own water,
  laid at the sea's level;
- **land**: the AWS Terrain Tiles, as the city maps, raised to at least 1 m above the sea (they carry the sea's coarse
  bed onto the quays; `map.elevation_floor_m`);
- **bed**: EMODnet's bathymetry in European seas, else GEBCO 2020; where a coarse cell covers the shore (shallower
  than 3 m) the bed is smoothed from the deeper ones round it, and where none reaches it is assumed (12 m). Every cell
  of the tile says where its height came from, and `water.json` gives the shares;
- **port objects**: OSM's piers, breakwaters, groynes, cranes, tanks and seamarks; breakwaters' crests are assumed (the
  terrain tiles cannot measure them);
- **fairway**: an OSM recommended track or navigation line across the map where there is one, else the longest
  straight line through the map's water that keeps 30 m from the banks; two ships of the port's role sail it, one each
  way on lanes either side (keeping to starboard), each hull fitted to the fairway's length. Her whole outline stays in the
  tile's water for the trial's 300 s: where a lane's end lies too close to the shore for her she starts further on, 10 m
  clear, and where the lane is then too short for 7 knots she sails slower (4 knots at least). In a longer trial a ship that
  has reached her lane's end runs on, and in some ports onto the shore.
- **depth**: ships use only water at least 1.2 times their draught deep, and a smaller ship sails where there is no such lane
  for the larger one. Two ships meet only with room between them; otherwise, and in the Suez Canal, they sail as a convoy.
  The open bed data has cells of about 100 to 450 m and does not show dredged channels: nine ports, Suez and Kiel
  have a published depth or largest draught (`channel_m` and `dredged_m` in `ports.yaml`, with the sources). Hormuz Island has tugs
  only, as the sea by the town is shallow and the tankers' route is out of the map.

```bash
python -m coupledcarla.ports                       # tiles in ~/port-twin/<slug>, experiments, maps
python tools/test_ports.py --duration 40           # smoke test: writes docs/port_tests.md and docs/port_tests.json
```

The smoke test runs a driver trial and a ships trial on every map; all 64 passed without collisions
([`docs/port_tests.md`](docs/port_tests.md), [`docs/waterway_tests.md`](docs/waterway_tests.md)). The ships trials are of
2026-12-30, those of the 16 hilliest maps of 2026-12-31 (after their hillsides were laid again), with the ships lying still
too, on a server that leaves static scenery out. The driver trials were not repeated on those hillsides: those of the 18
ports are of 2026-12-22, Shanghai's without its scenery, which was built later; those of the 14 straits and canals are of
2026-12-30. The four canal cities each ran for 60 s with their boats.

</details>

**Cities with canals.** 🇳🇱&nbsp;Delft, 🇳🇱&nbsp;Amsterdam, 🇩🇰&nbsp;Copenhagen and 🇳🇴&nbsp;Bergen have boats on their canals or in
their harbour, as many an hour as CROWD's dashcam footage shows there: `python -m coupledcarla.canals --only delft` builds the
map, `experiments/canals/delft_boats.yaml` is the experiment.

**All details: [docs/waterways.md](docs/waterways.md)** (depth, real rates, ships lying still, speed limits, canal cities, what is
assumed).

## Traffic

SUMO drives everything that is not a participant: cars, buses and cyclists, with the Extended IDM for car following and
the sublane model for overtaking. How many there are follows open traffic counts where a city has them, and otherwise the
map's roads and the CROWD dataset; car types and colours follow open vehicle registers where there is one. Cyclists
ride on the real cycle network, and roads without a tagged speed limit get the country's urban default. The participant's car is mirrored into
SUMO on every tick, so traffic brakes for it, queues behind it and yields to it. SUMO simulates the whole map; a vehicle
exists in CARLA only near a participant.

**All details: [docs/traffic.md](docs/traffic.md)** (driving behaviour, signal timing, fleet, demand, brands, cyclists, speed limits).

### Who the pedestrians are

The walkers look like the people on the street of the map's place: mostly East Asian in Tokyo, a European mix with
the city's own share of other appearances in Eindhoven, Amsterdam, Salamanca, Zurich, Helsinki and Lyon, New York's
mix in Manhattan, with a share of visitors from the place's tourism statistics (`coupledcarla/walkerlooks.py`,
`traffic.walkers.looks`, on by default). It applies to every walker coupled-carla spawns on its own: the CROWD
crowd, the crowd window's walkers, the living city's groups, children, wheelchair users and door and bus walkers,
the walkers beside the roads (`behaviour: off`), CARLA-town AI walkers and scripted walkers whose `blueprint` is
the pattern `walker.pedestrian.*`. A participant's own avatar (`blueprint`) is never changed.

**Appearance is not nationality.** Nothing here says who a person is. The groups are broad and coarse on purpose:
`east_asian` (East and Southeast Asian), `south_asian`, `black`, `white`, `mena` (Middle Eastern / North African),
`latin_american` and `mixed_unclear` (mixed, Pacific, Indigenous or no clear group). The numbers are approximate. The
goal is a crowd that looks plausible for the place, not a census.

**All details: [docs/pedestrian_looks.md](docs/pedestrian_looks.md)** (data and sources, outfits, the mix per place, its limits, held and imported walkers).

### Road users of the place: CROWD and the street around the route

How many walkers, cyclists and motor vehicles a trial puts around its participants, and in what mix, comes from the
CROWD dataset ([github.com/crowd-dataset/crowd](https://github.com/crowd-dataset/crowd); data CC BY 4.0), refined by
the land use of the street the route runs on. Please cite CROWD when you use these numbers:

> Alam, M. S., Bazilinska, O., & Bazilinskyy, P. (2026). A global dataset of continuous urban dashcam driving. arXiv
> preprint arXiv:2604.01044. Under review. Available at https://arxiv.org/abs/2604.01044 (doi
> 10.48550/arXiv.2604.01044)

**All details: [docs/traffic.md](docs/traffic.md#road-users-of-the-place)** (the city, the street, how it is applied, walkers near the camera).

### Smooth traffic and clip QA

SUMO's lanes have kinks and sideways jumps that made vehicles jerk in CARLA. `map.smooth_net` redraws those lanes,
`simulation.smooth_paths` drives cars and bikes along a smoothed path, and `traffic.driver_mix` gives every driver their
own style. Demo clips are checked before encoding (`tools/clip_check.py`): overlapping bodies, vehicles in buildings,
swerves, jumps, near misses and missing camera frames.

**All details: [docs/traffic.md](docs/traffic.md#smooth-traffic-and-clip-qa)**.

### The clip critic: a viewer's eye before a person looks

The checks above read logs and compare frames. None of them sees what a viewer sees at once: a CARLA plate, a
maker's badge, a hole in the road with a second ground under it, a street with no markings, a pedestrian walking
lower than the road. Those were found by a person watching each published clip. The clip critic
(`tools/clip_critic.py`, `coupledcarla/clipcritic.py`) looks first, so that a person's time goes to what a model
cannot judge.

<details><summary><b>How to use it, how good it is, and the scorecard</b></summary>

```sh
python tools/clip_critic.py review twin_eindhoven twin_shibuya     # videos/out/<clip>.mp4 -> videos/critic/<clip>/
python tools/clip_critic.py review take.mp4 --no-confirm           # any mp4, the screening model only
python tools/clip_critic.py calibrate experiments/videos/critic/labels.yaml --reports videos/critic
python tools/clip_critic.py pick pick/r73a_vs_r73p --human picks_pavlo.csv
python tools/clip_critic.py scorecard videos/critic --picks model=picks_sonnet.csv pavlo=picks_pavlo.csv
```

`review` cuts a clip into stills (one every 2 s, at most 12) and motion strips (four frames 0.5 s apart in one
picture, one strip per 3 s of clip) and shows them to a vision model through the Claude Code CLI (`claude`, which
must be installed and signed in; ffmpeg; no CARLA). The model gets the clip's place, time and road users from
`clips.yaml`, what the real place has (`local:` in the checklist: yellow Dutch plates, red cycle tracks, left-hand
traffic in Japan, ...) and the checklist `coupledcarla/data/critic_checklist.yaml`: 22 classes of defect, each with
a severity, whether it is judged on a still or on motion, what to look for, and the words of a past review that
reported it. A second, stronger model then opens each frame with a serious finding and confirms or rejects it
(blocking findings from confidence 0.3, major ones from 0.5). The report (`report.json`, `report.md`, the frames)
lists the findings with their time and place in the frame, what most gives the picture away, a 1 to 5 realism
mark, and **defects per minute** (blocking 3, major 1, minor 0.25; one defect seen in several frames counts once).
A clip with a confirmed blocking finding is **blocking**, and the tool exits 1. Traffic that is too thin for the
place and hour is a major finding, not a blocking one: it is the most common finding and a matter of degree.

**How good it is** (`calibrate`, 2026-12-25). `experiments/videos/critic/labels.yaml` holds the defects Pavlo
reported in five published clips, against the files that were published then (release `demo-videos`, uploads of
11-16 and 12-06). Screened by Sonnet and confirmed by Opus:

- All five clips are blocked, each for a defect that was reported: readable brands and CARLA liveries (5 of 5
  labels), the CARLA plate, the holes in the ground of the rush-hour clip, the roads without markings, the
  pedestrian below the road, pedestrians on the cycle track, too few cyclists at rush hour.
- Of the 22 reported defects, 19 are matched by a confirmed finding of their class, but read pair by pair only 12
  findings name the defect itself. For 7 the critic found another fault of the same class in that clip (a tree
  trunk on the cycle track, not the no-parking sign on the pavement), and 2 it missed. What it does not see:
  things small in the frame (a group of walkers stuck at a far corner, 15 px high in a strip), events of about a
  second (a walker passing in front of the camera), and faults that need knowledge of the exact spot (a bicycle
  half inside the pavement, a pedestrian signal facing the wrong way). With Opus as the screening model too
  (`--screen-model opus`) it named the missing diagonal zebra of the Shibuya scramble, which Sonnet did not.
- Of three newer clips with no complaint on record, two pass (delft_canal, twin_drones; their confirmed findings are
  flat facades without doors and smeared roof textures, both true). In the third, twin_salamanca, it found a
  pedestrian standing pressed against a wall for seconds: a real defect nobody had reported, now a label.
- The verdict was the same in every repeat. Defects per minute moves by 7 to 9 between two runs of one clip (Delft
  9.0 and 0.0, Shibuya 22.8 and 15.6), so it is a number for a set of clips, not for one. Over the eight clips it
  is 40.8 (the scorecard below).
- A review of a 20 s clip is 7 to 20 model calls and takes 5 to 10 minutes.

The critic does not replace the person's look. It decides which clips are not worth showing yet.

**A model's blind pick** (`pick`, `coupledcarla/pickjudge.py`). The pick page of `tools/realism_pick.py` asks a
person which of two renders of a spot looks more like a real street. `pick` asks a vision model the same on the
same page, each view twice with the renders in both orders (a pick that changes with the order counts as "same"),
and writes its picks as the page's CSV, so `realism_pick.py tally` reads them. On the round-73 page (people in the
street: r73a against r73p, 64 views in Eindhoven, on the TU/e campus and in Salamanca) Pavlo picked r73p in 32 of
his 39 decided views and Sonnet in 41 of its 43. On the 27 views both decided, they picked the same render in 26
(96 %); the model could not tell on 12 views he decided. The photo score agreed with human picks on 46 % of views
and SigLIP on 57 % (round 77; chance is 50 %). This is one page and one kind of change: `--human` repeats the
comparison on every page a person has picked on, and until a kind of change (facades, light, ground) has such a
comparison, the model's picks on it are an indication, not a decision.

**The scorecard** (`scorecard`) puts a round's numbers on one page: critic defects per minute per clip and over
all clips (by clip length), the blocked clips, the classes found most, the blind-pick rate per judge and the frame
rate of the views (`--fps`, from `tools/vr_bench.py --out` or any `{view: fps}` file); `--before` an earlier
scorecard adds the change. The first one, over the eight clips above: 40.8 defects per minute, six clips blocked,
most frequent classes brands (11 confirmed findings), facades (9), ground defects (8), sparse traffic (7) and
textures (6).

</details>

### The view check: see a change without building a package

A packaged build of the CARLA 1.0 tree takes about four hours, so a round of changes that is judged on a package gets
one look a day. Most changes do not need one: run-time Python needs nothing rebuilt, and a re-baked level or new
content can be looked at on the editor build itself, started as a server (`UnrealEditor <project> <Level> -game
-RenderOffScreen`). The view check (`tools/view_check.py`, `coupledcarla/viewcheck.py`) makes that one command: the
same fixed street views of a twin every time (`coupledcarla/data/fixed_views.json`: 58 spots in nine twins, each as a
view from behind a car in the lane, a pedestrian's view from the kerb and, where marked, a view from above), rendered
before and after a change, and a page of the pairs that differ.

<details><summary><b>How to run it</b></summary>

```bash
python tools/view_check.py list                                    # the levels and their views
export CARLA_EDITOR=~/UnrealEngine5_carla/Engine/Binaries/Linux/UnrealEditor
export CARLA_UPROJECT=~/carla/Unreal/CarlaUnreal/CarlaUnreal.uproject
python tools/view_check.py run --level DelftCentre EhvCentre --out ~/views/before
#   ... re-bake the levels or change the content, then the same again with --out ~/views/after
python tools/view_check.py page ~/views/before ~/views/after --out pick
python tools/clip_critic.py pick pick                              # a model's blind picks; or open pick/index.html
```

`run` starts a fresh editor server per level (a server that changes level keeps the old level's memory), waits until
it answers with that level's map (it answers its version long before the level is loaded), renders and stops it; it
only ever signals the process group it started. An editor server shows placeholder checker textures at first, so
every view is kept only once two pictures ten ticks apart no longer differ, and `views.json` says which views never
became steady. `--min-avail-gb` (4) stops the server before the machine runs out of memory. A server that dies while in use (the card out of memory) ends `run` within seconds, with the log's fatal line. `render` does the same on
a server that already runs. `--scenery LEVEL=maps/<name>` adds what a trial spawns from that built map's
`scenery.json` (trees, lamps, street furniture, signs, markings), loaded around the views as a trial loads it around
its participants; `--markings LEVEL=scenery.json` adds the road markings alone; without either the views show the
bare level. `page` leaves
out the pairs that did not change, mixes left and right, and writes the same `key.json` and CSV columns as
`tools/realism_pick.py`, so a person's picks, the model's (`clip_critic.py pick`) and `realism_pick.py tally` all
read it. `--views-of` and `page --pair A=B` compare a variant of a level under another name. What still needs a
package: the cooked Shipping build's own behaviour (frame rate, the film camera on the packaged content) and
everything a participant station runs.

</details>

### The job queue: one line for a machine

Bakes, stills and films are long jobs on machines that several people and several Claude sessions share. `tools/jobq.py`
(one file, standard library, Python 3.9+) is a queue per machine in `~/jobq`: one runner in tmux takes the jobs in
order and runs each under the machine's own lock script, so it also waits for jobs that do not use the queue.

<details><summary><b>How to use it</b></summary>

```bash
python3 ~/jobq/jobq.py run                                         # the runner, in tmux; `touch ~/jobq/STOP` ends it
ssh host python3 jobq/jobq.py submit --name views-delft --need-vram 9500 --need-ram 40 --timeout 3300 \
    -- ~/views_job.sh DelftCentre after                             # prints the job's id
ssh host python3 jobq/jobq.py wait views-delft                     # silent until it ends; exit 0 done, 1 failed
ssh host python3 jobq/jobq.py list --all                           # why a job waits is in its line
ssh host python3 jobq/jobq.py log views-delft -f
```

A job names what it needs (free video memory, free memory, free disk); `config.json` names the machine's lock
wrapper, a command that says someone with priority is working (`busy_cmd`) and disk floors. All of that is checked
before the job takes the lock and again inside it, because the wait for the lock can be long: a job whose needs are
gone by then goes back in the queue instead of failing. `--after` makes a chain (a film after its bake; cancelled when
the bake fails), `--timeout` ends a job that hangs, `cancel` stops only the process group the queue started, and only
the job's owner may cancel. `wait` is what a session blocks on instead of reading logs in a loop.

</details>

## Traffic lights

SUMO runs the signal programs (`simulation.tls_manager: sumo`). CARLA's own traffic-light actors are unusable
in a world built from OpenDRIVE: they have no OpenDRIVE id, so they cannot be linked to SUMO, and
`set_state()` does not change them (they stay red). SUMO is therefore the only source of truth:

<details><summary><b>Light heads, pedestrian heads, stop lines and the next light</b></summary>

- each signalled lane's light is **drawn in the world** at its stop line (a pole with a lamp, right of the
  lane), coloured from SUMO, for lights near a participant; the drawing shows in every camera, so the driver
  sees it. On CARLA 1.0 with the street content (`map.scenery.street_props`), the heads are the country's, picked
  from the map's country (`signals.region_for`: NL, UK and Ireland, JP, US and Canada, every other country EU), from
  published specifications and street photos (sources in `tools/street_props.py` and `unreal/StreetProps/SOURCES.md`):
  - **Netherlands**: the black-and-white banded pole with a car head of 200 mm lenses on a black back plate with a
    thin white border; over a cycle lane the cyclist head and at a crossing the pedestrian head, both without a back
    plate; a yellow push-button box (black button, amber "wacht" ring) on every pedestrian pole, 1.2 m up;
  - **Japan** (道路交通法施行令 art. 3, NPA specifications): flat 250 mm LED heads, light grey, no visors, green,
    amber and red from the driver's left, the blue-green "go" lens; hung over the lanes on overhanging arms (2.0 or
    3.5 m) of a galvanised pole on the **far side** of the junction, the head's bottom 5.3 m up (law: at least
    5.1 m), one head over each signal group's lanes, side by side or one under the other where the arm is full.
    Pedestrian heads 2.95 m up: the red standing figure over the green walking one, with the wait indicator's bars
    beside them (red bars counting down to the walk, green ones to the flashing);
  - **USA** (NYC DOT specifications, MUTCD 11th edition): 12 in (300 mm) heads in Federal Yellow hung from a
    galvanised **mast arm** (20, 30 or 40 ft) on the far side, one head over each lane the arm reaches (a one-way
    street's other lanes from a second pole on its other side), the housing's bottom at least 15 ft (4.6 m) over
    the road. Pedestrian heads 2.6 m up: the Portland-orange upraised hand, the white walking person and a
    countdown of the seconds left during the flashing hand;
  - **UK**: its 200 mm car head on its own pole; **EU** (Spain, Switzerland, Finland, ...): the black 200 mm head
    with a white-bordered back plate on a galvanised pole at the kerb, as the specifications of Palencia, Bern and
    Traficom show; pedestrian heads region-free.
  A far-side head stays at its kerb where the far side has no free ground (off every carriageway lane and cycle
  path) or lies more than 55 m past the stop line (merged junctions, a plaza): `python tools/signal_mount_check.py
  maps/<map> --region JP|US` counts them offline (2026-12-20: shibuya_twin 119 of 145 heads on far-side arms;
  nyc_twin 600 of 700 on mast arms). Servers whose content predates a head spawn the one it replaces (Japan's older
  300 mm horizontal head, drawn with its lit lenses mirrored into the Japanese order; the Dutch heads with yellow
  plates; the kerb pole where a mast is missing). The lit aspect is drawn on the mesh's own lens: a **round** lens (nine thin
  horizontal debug lines whose ends lie on its circle; until 2026-11-28 one square line, which showed as a flat
  rectangle; until 2026-11-29 six thick lines, which Unreal draws with a square cap of their thickness at each end,
  so Shibuya's red lens was an orange blob 1.6 times wider than tall), and on a cyclist or pedestrian lens only the **pictogram**, lit on the black mask over the lens as the
  real LED heads do (`coupledcarla/signalfaces.py`; the meshes carry the same pictograms, faint when unlit). A server
  whose content predates the 200 mm car heads spawns the older 300 mm ones with their own lens positions. On
  eindhoven_centre all 148 heads were Dutch (70 for cyclists; lin5080, CARLA 1.0 -nullrhi). CARLA 0.9.16 and servers
  without the content keep CARLA's pole and backboard, with the same round lit lens. Bus-only lanes get the region's
  bus head (in the Netherlands the white bar signal, "OV-licht": horizontal bar, dot, vertical bar), else its car
  head (trams: none, CARLA has no tram);
- **pedestrian heads** at every signalised crossing (a crosswalk that a signalised stream crosses,
  `pedsignals.crossing_heads`): one at each end, on the kerb (or a refuge island at least 1.5 m wide), 0.6 m back
  from the kerb edge and 0.3 m beside the crosswalk (on its stop line's side, not round a corner), facing across to
  the people waiting at the other end, as far-side heads are. The walking line is the crosswalk's own: of its two
  axes (and the nearest SUMO link's), the one with a kerb at both ends within 3 m of the zebra's end; an end with no
  kerb there gets no head. Until 2026-12-12 the line came from the nearest SUMO link alone, which at a side street's
  mouth runs along the street: Shibuya's heads then stood 6-20 m from their zebra on the shop-front pavement, facing
  across it (Pavlo, 2026-12-12; 18 of 206 heads, 419 of 3,235 on 16 maps; now 1 and 67, mostly crosswalks whose
  far end the map gives no kerb). Vehicle heads stand on the kerb side of the stop line, off every lane CARLA drives or parks on (parking,
  shoulder and restricted lanes included: until 2026-12-12 they stood on Shibuya's and New York's parking strips,
  905 of 3,182 heads, now 213), and no head stands on a cycle path the OpenDRIVE lacks (the Dutch BGT fietspad, the
  net's bike-only lanes: `signkerb.cycle_lookup`): it moves past it (vehicle heads 154 -> 2, pedestrian heads
  316 -> 124; the rest have no free ground within 4 m); the walking figure is lit while every stream crossing
  it shows red (the rule by which the crowd's walkers cross), flashing at 1 Hz in a declared programme's
  flashing-walk stage ([declared signal programmes](docs/crossings.md#declared-signal-programmes)), else the standing one. The region's head (NL, UK, JP, US),
  else a region-free one, also where the vehicle heads stay CARLA's (until 2026-12-20 a CARLA 1.0 twin outside NL, UK
  and Japan drew all its heads as debug boxes: 0 of Salamanca's 109 pedestrian heads were meshes); drawn where the
  server has no mesh for it;
- **the level's own traffic lights hidden** where our heads stand for the same junction (within 35 m): a twin's
  level carries CARLA's big generic heads on mast arms, baked from its OpenDRIVE signals, which showed next to the
  local heads. Only their meshes are hidden (`world.enable_environment_objects`); the traffic-light actors, their
  states, trigger volumes and stop waypoints stay for CARLA's Traffic Manager and agents;
- **stop lines before the crosswalks** (`traffic.stop_lines`, default true; `coupledcarla/stoplines.py`): SUMO
  stopped a vehicle that must wait with its front at the end of its lane, and the nets have no crossings, so a car
  waiting at a red light stood on the zebra painted across the approach (the Eindhoven twin clip, 2026-11-28). Each
  approach lane where a waiting car would stand on a crosswalk now gets a SUMO stop line (`<stopOffset>`) 1 m before
  it (and before the next one back while the car would cover that), followed back over SUMO's short edges in front
  of a signal; the heads stand there and the participants' next-light distance ends there. Crosswalks: the
  OpenDRIVE's crosswalk objects (twins, towns) or OSM's crossing nodes (maps from OSM). The trial's net gets them at
  start (no rebuild). `python tools/stopline_check.py maps/*` lists, per map, where a waiting car would stand on a
  crosswalk without and with them (2026-11-28: on 9 twins 2,161 → 29 approach lanes, 936 → 12 at signals; on the
  21 OSM maps 4,100 → 145; the rest have no room for a car between the crosswalk and the junction before it). At a
  signal the junction's own crosswalk (ending within 8 m of SUMO's line) gets the line before it even where a car
  would stand clear past it, in the junction's mouth (2026-12-05: at Shibuya's scramble the first car on the north
  approach waited 7 m past the crosswalk, where the walk starts from the corner, and the crowd walked into it), and
  crosswalks on SUMO's junction lanes count, with those lanes' lengths on the way back (as SUMO measures the offset);
- each participant's **next light** (id, distance, state) comes from the lane their SUMO twin is on; it drives
  the autopilot, the HUD, the per-frame log (`next_tl*` columns) and a `next_light` event whenever it changes.

</details>

<details><summary><b>Signal programmes and checks</b></summary>

**Programmes** (`traffic.signals`, `coupledcarla/signalplan.py`; details, sources and formats in
[docs/signals.md](docs/signals.md)):

| `traffic.signals` | What runs |
|---|---|
| `dutch` (`auto` in the Netherlands) | one controller per junction, matched to the city's list of signalised junctions (Eindhoven: the 180 of [`locaties-verkeerlichten`](https://data.eindhoven.nl/explore/dataset/locaties-verkeerlichten/), public domain, with the VRI numbers of the Nota Verkeerslichten 2024); Dutch signal groups (a protected left from its own lane, through and right, cyclists, buses), conflict-free stages from SUMO's own conflict matrix (a turning stream may share a green it yields in, as a 'g'), CROW 2022 amber (3.5 s at 50 km/h to 5.0 s at 80, turning and cyclists 3.0 s), all-red from the paths' distances to the conflict point (rounded up to 0.5 s), vehicle-actuated greens within the Nota's cycles (at most 90 s inside the Ring, 120 s on main roads) |
| `real` (`auto` when `traffic.signal_data` is set) | recorded phases of a chosen date and hour (a phase log of state changes plus the junction's signal groups): per junction its cycle, splits and offset, actuated where the cycles vary, or every recorded state at its time (`replay: exact`); or a live feed of the same rows through TraCI. Junctions without data run `dutch` |
| `sumo` (`auto` elsewhere) | netconvert's: one light per OpenDRIVE signal, 42 s green, 3 s amber, 3 s red, all in step (every stream of a junction green together) |

**Real data.** None is open for Eindhoven: the city publishes where its 180 signals are, not their timings, and
none of the 13 Eindhoven iVRIs (all on the Ring; 2 at the TU/e campus, none in `eindhoven_centre`) streams openly.
Recorded phases (V-Log) and control programmes (CCOL) are the municipality's (ask data@eindhoven.nl; a Woo request
is the formal route); live SPaT/MAP comes through UDAP (Talking Traffic) with the municipality's permission and an
account from the Ministerie van IenW (info@talking-traffic.com). Exactly what to ask for: [docs/signals.md](docs/signals.md#what-you-would-have-to-request-nothing-has-been-requested).
Nothing has been requested.

**Checks on `eindhoven_centre`** (weekday 08:00, 2,400 cars and 1,200 bikes an hour). SUMO only
(`tools/signal_check.py`), 900 s after a 120 s warm-up, mean of seeds 42, 7, 1 and 3:

| | `sumo` (before) | `dutch` (after) |
|---|---|---|
| Lights / signalised approach lanes | 210 one-link lights / 76 | 18 junctions (13 matched to the city's list, 2 added from it, 3 OSM-only; 14 of the 16 listed in the box) / 178 |
| Crossing links green at once, neither yielding | 10 | 0 |
| Halting vehicles per signalised lane: mean, 95th pct, longest queue | 0.45, 1.25, 34 | 0.31, 2, 17 |
| Stops at a red or amber light; mean wait per stop | 101; 26 s | 1,481; 31 s |
| Waiting time per trip: car, bike, bus | 34 s, 25 s, 22 s | 74 s, 50 s, 39 s |
| Trips ended (cars) | 302 | 244 |
| Red-light entries; amber entries | 0; 6.5 | 0; 26.5 |
| SUMO teleports; collisions; emergency braking | 38.5; 15.5; 134 | 62.8; 13.5; 162 |

Before, the lights barely stopped anyone (every stream green 42 of 48 s, sorted out by right of way); now the
traffic waits at reds as in the city: 31 s per stop, inside the Nota's targets of 20-45 s per junction, the longest
queue halved, no conflicting greens. The price is SUMO's: more teleports (vehicles waiting over 120 s, mostly at
unsignalised junctions behind the queues and at the net's known spots), as the signals cut the network's capacity.
A round trip of the real-data path (the Dutch run's own record of its lights turned into a phase log and replayed as
`real`, seed 3) gave the same traffic (stops 1,558 against 1,537, car wait 71 s against 67 s, teleports 52 against
57).

With CARLA (lin4080, CARLA 0.9.16, 300 s each, the driver on SUMO's autopilot through five signalised junctions,
`simulation.traffic_lights.log: true`): before, 0 teleports, 2 SUMO collisions, 21 emergency brakes, 17 red-light
stops, mean wait per car trip 5.5 s; after, 0 teleports, 2 SUMO collisions, 3 emergency brakes, 258 red-light stops,
16.5 s; the participant had no collision in either. Every drawn head showed SUMO's state for its links
(`tools/signal_heads.py` against SUMO's own record `tls_states.xml`: 16,483 of 16,483 and 32,941 of 32,941 samples;
61 and 219 of them drawn at the very step their light switched, showing the step before).

</details>

## Logging and data

Each trial writes to `logs/<experiment>/<YYYYmmdd-HHMMSS>_trial<k>/`:

| File | Content |
|---|---|
| `config.yaml` | The merged configuration of this trial. |
| `frames.csv` | Semicolon-separated like coupled-sim's CSV; one row per actor per frame at the simulation rate (50 Hz). Participants and scripted agents every frame; SUMO vehicles, cyclists, buses and crowd walkers every frame while within `logging.radius_m` of a participant. |
| `events.csv` | `trial_start`, `spawn` (with SUMO id), `next_light`, `collision`, `left_road`, `reset_to_lane`, `trial_end` (with a summary). Line-buffered, so it survives a crash. |
| `summary.json` | Ticks, simulated and wall time, real-time factor, rows, collisions, SUMO vehicles shown. |
| `analysis/` | Encounter measures, POI passes and a timeline plot, written after the trial (see [Analysis](#analysis)). |
| `sumo/` | The trial's demand and SUMO config, `sumo_fcd.xml.gz` (**every** vehicle on the map at 10 Hz with lat/lon and signals), `sumo_tripinfo.xml`, `sumo.log`. |
| `view_*.jpg` | Snapshots of the first participant's view when `--frames-every` is set. |
| CARLA recorder | `coupledcarla_<experiment>_<time>_trial<k>.log` on the server machine, for replay from any viewpoint with CARLA's replayer. |
| UDP 40131 | Every 0.2 s a JSON frame shaped like coupled-sim's live data (`Driver [i]`, `Pedestrian [i]`, `CarLight [id]` entries with position, rotation, lat/lon, speed, lights). |

<details><summary><b>Columns and conventions</b></summary>

Both CSV files time rows in seconds of trial time (0 at the first tick), so a frame and an event line up by
`timestamp` or by `frame`. (Logs before 2026-11-14 wrote CARLA's server time in `frames.csv`; the analysis
lines them up by frame.)

`frames.csv` columns: `timestamp; frame; actor_id; kind` (participant, car, bike, bus, walker)`; role; type_id;
pos_x; pos_y; pos_z` (CARLA metres: x east, y south, z up)`; rot_pitch; rot_yaw; rot_roll; lat; lon; vel_x;
vel_y; vel_z; speed_kmh; acc_x; acc_y; acc_z; blinkers` (0 none, 1 left, 2 right, 3 hazard)`; front_lights;
stop_lights; throttle; steer; brake; reverse; hand_brake` (participants)`; next_tl; next_tl_dist;
next_tl_state` (participants and agents)`; ehmi` (agents). `kind` is `agent` for scripted AI cars and walkers,
logged every frame like participants.

Unlike coupled-sim's wide CSV (one column block per agent, fixed agents), this is a long table: SUMO spawns
and removes hundreds of vehicles, so one row per actor per frame is the shape that works (and loads directly
into pandas or R).

</details>

## Experiments without CARLA

Four tools run trials without CARLA (three in SUMO alone, one with the ship model), so they need no graphics card. Each explains its rules, its
assumptions and its limits at the top of the file.

<details><summary><b>The commands, and how conflicts are counted</b></summary>

```bash
# the same pedestrian, automated vehicle and eHMI in eight streets of every city: how often would other traffic have
# reached a pedestrian who crossed on the eHMI alone?
python tools/place_crossings.py run experiments/eindhoven_centre.yaml experiments/cities/*.yaml --out DIR --jobs 12
python tools/place_crossings.py report DIR     # places.csv, summary.json; prints both
python tools/place_crossings.py streets DIR    # by lanes, traffic and city: streets.csv, streets.json, two figures

# do the crowd and the traffic of a place follow from CROWD when its own footage is left out?
python tools/crowd_heldout.py tables --out DIR
python tools/crowd_heldout.py dashcam experiments/eindhoven_centre.yaml experiments/cities/*.yaml --out DIR
python tools/crowd_heldout.py report DIR

# when should a yielding car invite somebody to cross, and what do ships gain by sending their tracks? (docs/connected.md)
python tools/place_crossings.py strategies DIR
python tools/ship_intent.py run --out DIR --jobs 8

# how many cars a yielding road passes in SUMO (the gaps in signaltiming.py are fitted to it)
python tools/yield_capacity.py
```

`experiments/cities/*.yaml` now also holds the 20 cities added on 2026-12-28; the results in these pages are of Eindhoven and the
first 30 cities of [`experiments/cities.yaml`](experiments/cities.yaml).

The conflicts are counted in simulated traffic. For 28 cities with an hour of footage or more, what virtual dashcams
see follows the real order of the cities for pedestrians, bicycles and motorcycles, but not for motor vehicles, so
differences in motor traffic between the simulated cities are not those of the real ones.

</details>

## Analysis

After every trial the host measures each encounter between a pedestrian (the participant's and the scripted
walkers) and a vehicle (the driver, scripted cars, SUMO traffic) that came within 30 m, and writes
`analysis/encounters.csv`, `analysis/poi.csv` and `analysis/timeline.png` next to the logs. The same runs by hand
on one trial or on a whole experiment, which also collects every trial in `logs/<experiment>/analysis.csv`:

```bash
.venv/bin/python -m coupledcarla.analysis logs/eindhoven_crossing
.venv/bin/python -m coupledcarla.analysis logs/eindhoven_crowd/<time>_trial0 --all-walkers --poi-frames
```

| Column | Meaning |
|---|---|
| `min_gap_m`, `t_min_gap` | Closest distance between the pedestrian (a 0.3 m disc) and the vehicle's box (size by blueprint: car, van, bus, bicycle). |
| `min_ttc_s`, `t_min_ttc` | Shortest time to collision, both keeping their velocity, while the vehicle moves (under 10 s, else empty). |
| `pet_s`, `first` | Post-encroachment time: the shortest time between the pedestrian being at a spot and the vehicle's box covering it (10 Hz); who was there first. |
| `t_in_path`, `veh_speed_in_path_kmh`, `veh_dist_in_path_m`, `ehmi_in_path` | When the pedestrian first stepped into the vehicle's path (its width plus 0.5 m, ahead, within 60 m), and the vehicle's speed, distance and eHMI then: the gap the pedestrian accepted. |
| `stopped`, `t_stop`, `stop_gap_m` | Whether the vehicle came to a stop with the pedestrian ahead, when, and how far away. |
| `eye_contact_s`, `t_eye_contact` | Total eye contact (the `eye_contact_*` events) and when it began. |
| `ehmi_states`, `collision` | The vehicle's eHMI changes (`time:state`), and whether the two collided. |

<details><summary><b>Points of interest and an example</b></summary>

`poi.csv` gives, for every participant and scripted agent, its closest distance to each point of interest and
the first time within the POI's radius (`radius_m`, default 10 m); with `--poi-frames`, `frames_poi.csv` has
the participants' positions in each POI's reference frame (x forward along its `heading`, compass degrees,
y to its left), as coupled-sim's reference frames.

From the coupled test of the Eindhoven crossing (trial 1): when the participant pedestrian stepped into av1's
path, av1 was 21.9 m away at 28.8 km/h with its eHMI on "yielding"; it stopped 10.2 m before the pedestrian,
who crossed first (PET 5.6 s, shortest time to collision 4.97 s), after 5.2 s of eye contact. The pedestrian
also crossed before the human-driven car (PET 7.6 s), which stopped 18.8 m away.

![Analysis timeline: gap, time to collision and speeds per encounter, with eHMI changes, stops and eye contact](docs/img/analysis_timeline.png)

*`analysis/timeline.png`: one panel per conflict, the gap (blue), time to collision (red), the vehicle's and the
pedestrian's speed, eHMI changes (orange), the scripted car's stop and go (dotted) and eye contact (yellow).*

</details>

## Trial viewer

[`viewer/index.html`](viewer/index.html) replays a trial in the browser with three.js (inspired by the
browser-built cities shared in the project channel, e.g. mrdoob's procedurally generated New York and the
OSM-massed Berlin demo): roads as ribbons, cycleways in red, OSM buildings extruded to their tagged height
(or 3.2 m per level), actors as boxes coloured by kind, a timeline with play/speed, free / follow / top
cameras, the participant's speed and next light, and the events so far.

```bash
.venv/bin/python -m coupledcarla.export_trial logs/eindhoven_centre/<time>_trial0   # -> trial.json
python3 -m http.server 8765
# open http://localhost:8765/viewer/?file=/logs/eindhoven_centre/<time>_trial0/trial.json
```

Three demo trials are included: `http://localhost:8765/viewer/?file=data/eindhoven_centre.json` (180 s),
`?file=data/new_york_midtown.json` (40 s) and `?file=data/eindhoven_crossing.json` (the coupled crossing,
45 s: agents in dark blue with their eHMI bar, AI walkers in purple). A file can also be
dropped onto the page. `window.viewer.renderAt(t, camera)` renders a given moment;
[`tools/viewer_shots.py`](tools/viewer_shots.py) uses it to make the screenshots in this README in headless
Chromium.

## Performance

Measured on lin4080 (RTX 4080 SUPER 16 GB, **shared with another job using ~60 % of the GPU** unless noted),
CARLA 0.9.16 at Epic, 50 Hz. The rows before 2026-11-14 ran with the spectator rendering (see below):

| Setup | Real-time factor |
|---|---|
| Eindhoven, 180 s, level of detail 250 m, ~5-10 SUMO actors in CARLA at a time | 0.78 |
| Same, no level of detail (all ~100 SUMO vehicles in CARLA) | 0.26 |
| 20 Hz, cars only (no cyclists), all in CARLA | 1.00 |
| The 19 maps, 40 s each, before the spectator was parked (2026-11-13) | 0.55-0.99 (small towns fastest) |
| The 19 maps with full scenery, spectator parked (2026-11-14, GPU not shared at the time) | 0.98-0.995 |
| The 31 maps, 40 s each, a view saved every 10 s with `--light-frames` (2026-12-25 and 26, lin5080-2, RTX 5080) | 0.70-0.99, median 0.94 (busy maps slowest) |
| New York, 40 s, with / without the pedestrian crowds (2026-12-26, lin5080-2) | 0.58-0.70 / 0.99 |
| Pedestrian and driver stations with 1280x720 cameras at 50 Hz on the host's machine, 60 s (2026-12-26, lin5080-2) | Suva 0.99, Stellenbosch 0.94, Cairo 0.68, Eindhoven 0.48, Tokyo 0.43, Taipei 0.40 |
| Coupled crossing: host + 3 stations with 50 Hz cameras + 4 agents | 0.69-0.70 |

<details><summary><b>Rendering on the graphics card, the spectator and the cost per vehicle</b></summary>

**Check that CARLA renders on the graphics card.** On a Linux machine with Mesa's software Vulkan driver installed, CARLA
0.9.16 may take that one: `nvidia-smi` then shows CarlaUE4 with a few MiB instead of 4-6 GB. Start the server with
`VK_ICD_FILENAMES=/usr/share/vulkan/icd.d/nvidia_icd.json` (the path of the NVIDIA driver's file on Ubuntu 24.04). For
headless trials the difference was small: the 31 maps changed by -0.07 to +0.14.

**The spectator.** An off-screen CARLA server still renders its spectator view, and in our worlds it looked at the
whole map from its start position. The host now parks it in the sky looking up (when `server.offscreen`).
Stellenbosch, 40 s, same GPU: 0.70 without scenery before, **0.99** after; with its 2,379 scenery meshes 0.40
before (buildings alone 0.39), **0.97** after. The full Town buildings would cost even with that fixed, so the
scenery uses CARLA's optimised (`_Opt`) versions where they exist (64 of 70).

Each SUMO vehicle in CARLA costs server time every tick: about 0.4 ms for a car and **about 3 ms for a
cyclist** (the bike carries an animated rider), which is why the level of detail matters. The base frame time at
Epic is about 20 ms, which is the whole budget at 50 Hz; on an unshared GPU (or at `--quality Low`) the trial
runs in real time. Map building takes 2-4 s per city plus the Overpass downloads.

</details>

<details><summary><b>Faster frames on CARLA 1.0</b></summary>

**The render thread no longer waits for the GPU (CARLA 1.0).**
- **The cost.** At the end of every tick with a camera, CARLA's render thread stopped until the GPU had finished that
  tick's images. A frame therefore took the render thread's time plus the GPU's, although the two can work side by
  side: on TUeCampus 13-16 ms of every 25 ms were spent waiting, on a GPU that needed 7 ms.
- **The change.** [`unreal/patches/ImageUtil_ReadbacksInFlight.patch`](unreal/patches/ImageUtil_ReadbacksInFlight.patch)
  lets the render thread go on with the next tick while the GPU works on at most two
  (`carla.Camera.ReadbacksInFlight 2`; 0 is the old behaviour). Every image is still delivered, complete, in order
  and with the frame number of its own tick; in synchronous mode the image of tick k arrives without asking for tick
  k+1. It is part of the server, so it needs a server or package built with the patch.
- **Measured** with one 1920x1080 camera at Epic, one server switched back and forth, client on the same machine,
  other jobs on the cards (2026-12-23). "Synchronous" is a host that ticks without waiting for each image, as
  `coupledcarla.run` and the film cameras do; every image arrives.

  | Level, machine | Server fps, asynchronous | Images/s at the client | Ticks and images/s, synchronous |
  |---|---|---|---|
  | TUeCampus, win5090 (RTX 5090, Windows) | 58-63 -> 104-115 | 58-63 -> 59-99 | 58-61 -> 100-105 |
  | EhvCity, two streets, win5090 | 59-61 -> 110-117 | 59-61 -> 69-76 | 53-57 -> 76-77 |
  | EhvCity, a third street, win5090 | 46-49 -> 71-77 | 19-33 -> 16-32 | 25-31 -> 34-36 |
  | TUeCampus, lin5080-2 (RTX 5080, Linux) | 26-32 -> 46 | 26-32 -> 46 | 26-27 -> 46 |
- **Less gain** when the client is the limit: one that kept every raw image in memory went from 54 to 63 ticks/s on
  TUeCampus and from 56 to 60 on EhvCity. Three 1080p cameras on win5090 took the server from 28 to 39 fps, while the
  client got 26 images a second of each instead of 28; on the RTX 5080 12 -> 15 fps, all received.
- **What it does not speed up.** A script that waits for the image of every tick before the next one (the stills
  tools) stays as fast as it was, 39-41 ticks/s on TUeCampus: about 4 ms tick, 5 render thread, 9 GPU, 2 copy and 5
  transfer. In asynchronous mode CARLA skips an image while the client still receives the one before (8 MB each), so
  above 60-100 images a second the connection is the limit, and at EhvCity's third street already at 20-30.
- **Driver input lag**, from just before `world.tick()` to the arrival of that tick's 1080p image. EhvCity on win5090:
  31 -> 31 ms at 30 ticks/s, 33 -> 42 ms at 50, 34-44 -> 40 ms at 60. TUeCampus on the RTX 5080: 113-116 -> 36 ms at
  30 ticks/s, which the old server could not always hold; asked for more than it can do (60), 92-117 -> 107 ms, or
  86 ms with `carla.Camera.ReadbacksInFlight 1`, which is as fast.
- **Check a server or package** with [`tools/readback_check.py`](tools/readback_check.py) (about 5 minutes): rgb,
  depth, semantic, instance and lidar must show the tick in their header, and depth, semantic and lidar must be
  bit-identical with the setting on and off.
- **Windows hosts: at most 64 ticks/s.** CARLA's client sleeps while it waits for a tick, and Windows rounds a sleep up
  to 15.6 ms unless the program asks for 1 ms: an empty synchronous loop made 64 ticks/s, and 435-476 with the 1 ms
  timer. The host now asks for it (`compat.fine_timer`); a script of your own can call
  `ctypes.windll.winmm.timeBeginPeriod(1)`.

**Client calls that stop Python while they wait (CARLA 1.0).**
- **The cost.** Some calls of CARLA's Python client (`ground_projection`, `cast_ray`, `get_bones` and others) keep
  Python's lock until the server answers. If a camera image arrives at that moment, the image waits for the lock, the
  server waits for the image to be taken and the call waits for the server, until a 10 s limit ends it: a film loses
  frames. Measured with every answer held back 0.4 s (2026-12-28): 23 of the 28 calls tried stopped every Python
  thread for as long as they waited; with the patched client none did (at most 0.005 s).
- **The change.** [`unreal/patches/PythonAPI_ReleaseGIL.patch`](unreal/patches/PythonAPI_ReleaseGIL.patch) frees the
  lock in the calls that wait for the server. It is part of the client only: build a new wheel, no server or package.
- **Check a client** with [`tools/gil_check.py`](tools/gil_check.py) (under a minute, needs a server but no renderer).

**Static scenery and CARLA's per-tick world state (CARLA 1.0).**
- **The cost.** Every scenery mesh is a CARLA actor, and a stock server sends every actor to every client on every
  tick. On TUeCampus, 7,971 actors within 400 m cost about 8 ms per tick, mostly in sending and parsing that state.
- **Upstream since 24 Nov 2026.** CARLA's `ue58-dev` from commit f5fb36aed
  ([carla-simulator/carla#10381](https://github.com/carla-simulator/carla/pull/10381), built on our
  [carla-simulator/carla#10377](https://github.com/carla-simulator/carla/pull/10377)) always leaves static actors
  out: `static.prop.mesh` without `mass` (our scenery) and traffic signs. There is no flag; its client wheel lists
  them with `world.get_static_actors()` and in `world.get_actors()`.
- **Our own tree.** A server built from the `cc-static-snapshot` change of win5090's CARLA tree does the same only
  when started with `-carla-omit-static-actors`: `server.omit_static_actors: true` (off by default) adds the flag to
  the server we launch. A server from upstream ignores the flag.
- **Measured** on win5090, 2026-11-21:
  - a synchronous tick with 7,971 actors: 9.2 → 1.8 ms;
  - a 60 Hz TUeCampus trial with the native station: real-time factor 0.54 → 0.93.
- **Client and server from the same tree.** The two versions say which static actors changed in different ways,
  and a stock client sees none of them.
  - With the setting on, a stock client wheel stops the run at start-up with a message that says which wheel to
    install.
  - Whatever the setting, a server that leaves the props out while this client's `world.get_actors()` does not list
    them stops the run after the first scenery spawn (`coupledcarla/staticactors.py`).
- **What changes.** `world.get_actors()`, provenance and toggling keep working. Only `world.get_snapshot()` no longer
  lists static props (and, upstream, traffic signs): code that follows a static actor reads `actor.get_transform()`
  (a film's `look_at` does).

</details>

## coupled-sim features in Coupled CARLA

<details><summary><b>The full comparison</b></summary>

| coupled-sim | Coupled CARLA | Status |
|---|---|---|
| Roles: manual driver, AV passenger, pedestrian | `participants` with kind driver / av_passenger / pedestrian, each host-local or at a station | done |
| Experiment definitions, trial sequence, run automatically | YAML experiment, `trials` with overrides, run in order | done |
| Input: keyboard, steering wheel | keyboard, G25 with force feedback | done |
| Input: Xsens motion suit | walker bone control | to do |
| Output: screen | pygame window, driver/hood/chase | done |
| Output: HMD (VR) | OpenXR / DReyeVR-style | phase 3 |
| AI cars on waypoint circuits with speed/yield triggers | scripted agents on lat/lon routes with triggers (speed, accel, yield, blinker, eHMI) + SUMO traffic | done |
| AI pedestrians on waypoint circuits | scripted walkers on lat/lon paths (no navigation mesh needed) | done; SUMO persons as walkers: to do |
| eHMI on the AV (top, windshield, hood) | light bar + line-font text on the front or rear, a roof ring, text projected on the road, or "eyes" that look at the nearest pedestrian; set by passenger, triggers or automatically | done |
| Traffic lights, switchable | SUMO signal programs, drawn in the world | done (Dutch programmes per junction; real phase data when available) |
| Day/night | weather presets, sun altitude | done |
| Networking host + 3 clients | host + one station per human on the LAN, no fixed limit | done; multi-GPU secondaries: to do |
| Binary log 50 Hz + CSV conversion | `frames.csv` at 50 Hz directly | done |
| Live data UDP 40131 | JSON frames on UDP 40131 | done |
| Driver eye contact | `eye_contact_start` / `_end` events when a pedestrian and a vehicle face each other (vehicle heading; no head tracking yet) | done |
| Round-trip time in the log | `station_stats` events + per-frame station logs, with tick-to-station and tick-to-image latency | done |
| Points of interest as CSV reference frames | `pois` in lat/lon with `heading` and `radius_m`; passes in `poi.csv`, positions per POI frame in `frames_poi.csv` | done |
| Analysis scripts | `coupledcarla.analysis` after every trial: gaps, time to collision, PET, accepted gaps, stops, eye contact per encounter, timeline plot | done |
| Visual sync (red bar) | red bar on every station, scheduled or on F, logged with the frame | done |
| Video recording | CARLA recorder + re-render from any viewpoint | recorder done |
| A small fictional US town | any place on Earth, 19 cities ready | done |
| Trial files, counterbalancing, validator (#80, #92) | conditions, factorial designs, Latin-square orders per participant, `coupledcarla.validate` | done |
| Experimenter dashboard (#88, #200) | session dashboard: experiment and place, station lobby with roles, live map over aerial photos, eHMI, weather, take-over, trials with viewer and zip | done |
| Take-over requests (#94) | automated driving with scheduled or triggered take-over requests, reaction times | done |
| Continuous responses (#130) | hold button and slider per frame, coupled-sim's CSV columns | done |
| Soundscape, AVAS, auditory eHMIs (#95, #135) | station soundscape from the CARLA world, synthesised sounds, spoken cues | done |
| In-car displays, timed messages, haptics (#133, #157) | cluster / HUD / centre screen, messages, wheel/gamepad/UDP cues | done |
| eHMI designer (#131) | design files drawn on the car or the road (world or station overlay) | done |
| Real 3D buildings, facades by building age, aerial photos (#108, #120, #152) | the Eindhoven twin: 3DBAG with facade styles, photo roofs and ground | done (Eindhoven) |

</details>

## Known limits

<details><summary><b>What does not work yet, or only partly</b></summary>

- **Stacked roads** (`coupledcarla/levels.py`): a SUMO-driven car is put back when more than 3 m off CARLA's road on
  its SUMO level or tipped beyond 40 degrees, and lanes and route points are picked by height as well (on when SUMO's
  heights match CARLA's). On the Shibuya twin the time off the road fell from 19 % to 2 % in a 150 s trial; that
  level's terrain still rises above some roads.
- **Looks:** the scenery uses CARLA 0.9.16's own meshes: real positions, footprints and heights, but CARLA's
  facades, tree models and props, and flat or tilted ground tiles (small steps between tiles on steep maps). On OSM
  maps lamps give no light on 0.9.16 (on CARLA 1.0 they do). Exact buildings and aerial-photo ground need the UE 5.8
  digital twin (phase 3).
- **Road markings:** OSM maps and twins get them from the map's data ([above](#coupled-sim-features-in-coupled-carla):
  stop lines, lane arrows, crossings). CARLA 0.9.16 gets no stop lines or arrows (it cannot load their meshes), and
  there are no bicycle symbols. A stop line or arrow can lie a few metres inside a junction where SUMO's lane runs
  past the end of the OpenDRIVE road (`tools/marking_audit.py`, column "in junction").
- **Walker looks** ([who the pedestrians are](#who-the-pedestrians-are)): with CARLA's stock walkers Tokyo's crowd is
  two East Asian faces in five outfits and no walker reads as Middle Eastern / North African. Twelve imported walkers
  (0100-0111: Rocketbox avatars re-skinned to CARLA's GEN3 skeleton, CARLA's unused AsiaM03 mesh) fill most of that
  on lin5080's tree; win5090's package gets them with its next content rebuild. Still no East or South Asian child,
  and they have not been seen in a CARLA render yet.
- **Pedestrians:** human pedestrians, scripted AI walkers and the crowd walk by direct control (no navigation
  mesh). Crowd walkers keep to one street, cross at OSM crossings, junctions or mid-block, and ignore pedestrian lights. Walkers off the road walk on the ground plane,
  0.3 m below the road surface, except on the raised pavements CARLA 1.0 gets on generated maps
  (`map.scenery.pavements`, from OSM / BGT). `map.sidewalks: true` puts a guessed 2 m sidewalk lane on every edge
  into the OpenDRIVE (not into SUMO's net, where they crash SUMO), but walkers fall through CARLA 0.9.16's generated
  sidewalk meshes, so it stays off. SUMO persons are not mirrored: SUMO needs sidewalks for them.
- **eHMI:** drawn with debug lines, so it glows (bloom) and the passenger sees it mirrored through the
  windshield.
- **CARLA 1.0** needs a recent NVIDIA driver: on lin4080 (driver 560) the UE 5.8 package stops at start-up with
  "Vulkan device could not be created at the project's supported feature levels"; lin5080 (595) is the 1.0
  machine.
- **Remote stations** receive their camera as raw images (about one full-HD station per gigabit link) and need a
  wired LAN; multi-GPU secondaries are not used yet.
- **Signal programs:** Dutch maps run a Dutch programme per junction ([Traffic lights](#traffic-lights)); real
  timings need the municipality's data (none is open). Not modelled: green waves on the Ring, public-transport
  priority, a second green for cyclists, night programmes, skipping a stage without demand. Other countries run
  CARLA's converter defaults (per approach green 42 s, yellow 3 s, red 3 s).
- **Public transport** is buses only (no trams or trains), with frequencies per hour rather than the exact
  departures; cities without a free GTFS feed (London, Taipei, Kigali, ...) use OSM intervals or a default.
- **Traffic:** SUMO still logs junction collisions at a few junctions with faulty internal lanes from netconvert's
  OpenDRIVE import; vehicles that SUMO inserts at speed inside the level-of-detail radius can come too close to a
  walker to stop.
- **CARLA towns:** Town06 and Town07 need CARLA 0.9.16's AdditionalMaps package; the towns on CARLA 1.0 are not
  tested yet. The towns have no bus lines or stops (random buses), and real weather comes from a place you choose
  (`map.place`), since their geoReference lies in the sea.
- **CARLA 0.9.16 only:** the UE 5 line (0.10 / ue58-dev) has no SUMO co-simulation; porting the vendored
  bridge is part of phase 3.

</details>

## Roadmap

1. **Phase 1 (done):** any OSM area, single driver, SUMO traffic, logging, viewer, 19 cities.
2. **Phase 2 (done):** coupled experiments: stations for driver, pedestrian and AV passenger on any machine
   of the LAN, scripted AI cars and walkers with coupled-sim-style triggers, eHMI, SUMO traffic yielding to
   pedestrians, visual sync, round-trip logging; then eHMI slots (front, rear, roof, road, eyes), eye-contact
   events, tick-to-station and tick-to-image latency, a pedestrian crowd. **Still open from phase 2:** CARLA
   multi-GPU secondaries for station rendering, Xsens suit, SUMO persons, head tracking for the driver's gaze,
   a human (not bot) pilot study.
3. **Phase 3, looks (in progress):** CARLA 1.0 on UE 5.8: Coupled CARLA runs on it with scenery (its own mesh
   catalogue), the Eindhoven digital twin (AHN terrain, PDOK aerial photos, 3DBAG buildings) is baked into a
   CARLA 1.0 level and driven with the SUMO bridge on its own OpenDRIVE, and CARLA 1.0 builds and renders on
   Windows (win5090), where a packaged server renders the styled twin (facades, photo ground, Dutch sign faces,
   lit lamps at night) in real time with SUMO traffic and bot stations. Next: camera exposure on 1.0, human
   stations at the rendering server, VR.
4. **Phase 4, more real data:** done: real bus lines at timetable frequencies, live bus positions (GTFS-RT),
   register fleets (NL, NYC, NZ, Brazil), municipal trees and lights, BGT ground and street furniture (NL), PLATEAU
   buildings (Tokyo), canopy tree heights, cyclists on the real cycle network with counted volumes, car demand
   fitted to open counts with `routeSampler` (7 cities). Next, from a survey of free sources (2026-11-14): NDW and
   Telraam (token) for counts in NL and Leuven, JARTIC once a counter falls inside the Tokyo box, an archive of
   Taipei's live detectors, Overture's roof and facade attributes, leaf state by date (Copernicus HR-VPP), GBFS
   bike-share docks, night radiance (NASA Black Marble), a brick ground mesh for Dutch klinkers. Real signal timings
   (SPaT) are not open in the Netherlands or Flanders (UDAP and Mobilidata admit certified parties only).

## Lessons learned (gotchas)

What cost time while building phases 1 and 2, so it does not again:

<details><summary><b>About 50 lessons on CARLA, SUMO, OpenDRIVE and Unreal</b></summary>

- A CARLA editor `-game` server reads the first `*.xodr` of a level's `OpenDrive` folder: keep nothing else there.
  A full backup copy beside a twin's own (`<N>.prebake_signs.xodr`) sorted first on Windows and put CARLA's stock US
  signs back into every twin clip for four days (2026-11-28; `tools/sign_check.py content` finds it).
- `carla.Osm2Odr.convert` segfaults in CARLA 0.9.16 on real city extracts (Linux and Windows); call SUMO's
  `netconvert` directly (it is what Osm2Odr wraps).
- `carla.Client("localhost")` hangs on Windows (it tries `::1`; CARLA listens on IPv4): use `127.0.0.1`. A
  client created before the server listens never recovers: wait for the port first.
- Port 8000 (Traffic Manager default) is often taken; the bridge's TM port is configurable here.
- netconvert writes OpenDRIVE `<signal>`s without a name and CARLA's `netconvert_carla.py` skips unnamed
  signals, so SUMO gets no traffic lights; name them.
- An OpenDRIVE with a UTM georeference makes `map.net.xml`'s `netOffset` the whole UTM shift, and CARLA's bridge
  then puts every SUMO vehicle ~5,700 km away (and moving the ego there crashes SUMO). The real shift is the
  difference between the two networks' offsets.
- CARLA's traffic-light actors in OpenDRIVE-generated worlds are inert (no OpenDRIVE id, `set_state` ignored).
- A SUMO cyclist costs CARLA ~3 ms per tick; level of detail is essential at city scale.
- `moveToXY` far from any lane, or on a network with guessed sidewalks, crashes SUMO.
- Creating CARLA's Traffic Manager builds its own map of the network and segfaulted on Luang Prabang; it is
  off unless `simulation.traffic_manager: true` (SUMO drives the traffic anyway).
- A camera that renders every few seconds never adapts its auto-exposure (dark frames): use manual exposure.
- CARLA's spawn points in OpenDRIVE-generated worlds do not always face along the lane.
- CARLA's GlobalRoutePlanner walks each topology segment until it reaches the segment's exit, always taking the
  first successor; on OSM maps that walk can branch away and never end (out of memory). `routing.py` bounds it.
- The bridge names the SUMO type of a CARLA-driven car after its blueprint, which clashes (fatally) with SUMO's
  own fleet types of the same name; CARLA-driven cars get `carla:<blueprint>` types.
- `world.debug.draw_string` shows only in the spectator view, never in camera sensors; draw text with lines.
- A CARLA client whose server goes away (the host restarts the server for every trial) can hang or abort the
  whole process; stations run each trial in a child process that exits as soon as the trial ends.
- CARLA 1.0 (UE 5.8) renamed or dropped most vehicle blueprints (`vehicle.lincoln.mkz_2020` is
  `vehicle.lincoln.mkz`, `vehicle.audi.a2` is gone, walkers start at 0015) and no longer ships `Co-Simulation/`;
  `compat.py` maps the old names and `bridge/util/netconvert_carla.py` is vendored.
- CARLA 0.9.16 writes an OpenDRIVE world's navigation mesh (`OpenDriveMap.bin`) but never serves it: 
  `get_random_location_from_navigation()` stays `None`, even after loading the world again. And a client keeps
  the empty mesh it got on its first request. Walkers also fall through the generated sidewalk meshes.
- Public Overpass servers time out (504) on a 1.6 km city centre with buildings; four quarters, merged, work.
  The 3DBAG API returns at most 50 buildings a page and repeats buildings across pages (its `numberMatched`
  counts each about twice): keep each building once, by id.
- A station on Wi-Fi received no camera frames: a path-MTU black hole (packets above ~1,350 bytes dropped
  silently) stalls CARLA's image stream while the small RPC packets still pass. Use wired stations.
- A scripted car that stops for a pedestrian only while the pedestrian is within its (speed-dependent)
  look-ahead flickers stop/go; hold the stop until the path has been clear for a moment.

- Scenery: `static.prop.mesh` actors cannot be moved after spawning (`set_transform` is ignored), so every
  placement is computed in advance from measured mesh sizes, including the pivot offset (many CARLA meshes are
  not centred) and, for tilted ground tiles, the rotation about the pivot.
- An actor's location reads (0, 0, 0) until the first tick after its spawn: load anything around the
  participants after that tick.
- CARLA's `sun_azimuth_angle` is the direction the light travels, not where the sun stands (compass + 90°), and
  cloudiness above about 60 turns an OpenDRIVE world's sky black.
- Ground meshes of the Town maps (`Ground/Town03`) are cooked without their materials (checkerboard); the
  `SideWalkCube` scaled and sunk works as paving, `Terrain/Town03/SM_Square_60` as grass.
- `sumolib`'s `lane.getShape(True)` includes junctions; the 3D shape is `getShape3D()`.
- `pkill -f "CarlaUE4...port=2000"` inside `ssh host '...'` matches the ssh command line itself and kills it.
- SUMO 1.27/1.28 segfaults (`MSVehicle::getBackPositionOnLane`, found with a debug build and a replayed TraCI
  trace) when a vehicle placed with `moveToXY` straddles two lanes under the sublane model: it gets a shadow
  lane but no further lanes, and the next vehicle that looks at it across a junction crashes SUMO. CARLA's
  junction paths are not SUMO's internal lanes, so the participant's car did straddle them (Taipei, and
  Leuven). The bridge now keeps CARLA-driven vehicles within 0.6 m of their SUMO lane's centre.
- `moveToXY(..., keepRoute=2)` (CARLA's bridge default) ignores lane permissions: where the nearest lane is
  closed to cars (an internal bike or bus lane), SUMO lists the car but puts it on no lane, and the next query or
  FCD record dereferences the missing lane (Leuven segfaulted at the first step; it was built flat for this until
  now). The bridge maps with `keepRoute=0` first and falls back to 2 only off the road.
  `COUPLED_SUMO_TRACE=1` records a trial's (or `tools/traffic_check.py`'s) TraCI calls, which replay without CARLA, for such hunts.
- netconvert writes OSM bus-only lanes as OpenDRIVE `restricted`, and SUMO's OpenDRIVE import closes those to
  everything, buses included; the vendored type map opens them to buses.
- SUMO's OpenDRIVE type map opened parking lanes to every vehicle (at 5 km/h): on a one-way street the left parking
  lane became a lane in the other direction that SUMO's cars could drive (2026-12-12 audit: NYC twin 71 of 254
  one-ways, DelftCentre 25 parking-only contraflow edges). The vendored type map closes them (`disallow="all"`, the
  lanes kept so no lane shape moves); nets built before get it when rebuilt (`mapbuild --sumo-net`).
- Overpass `out geom(bbox)` returns `null` for the points of a way outside the box: split the way there.
- GTFS line names need Unicode folding to match OSM (Tokyo writes `都０１（Ｔ０１）`, OSM `都01(T01)`), and the
  Mobility Database files some feeds under a wrong country or box (OVapi's gtfs-nl as AT; Sydney's box covers
  Taipei): sort feeds by box size and count a feed only when it has stops inside the map.
- netconvert reads OpenDRIVE as right-hand traffic: the SUMO net it re-made from a left-hand map's OpenDRIVE fell
  apart (Auckland's largest strongly connected part: 8 of 582 car edges; London 21 of 530), so those maps got
  almost no SUMO cars (24 of 400 trips passed validation). CARLA's own graph of the same file was fine. Left-hand
  maps now run SUMO on `geo.net.xml`, the net the OpenDRIVE was written from.
- netconvert joins junction ids into OpenDRIVE signal ids of up to 158 characters; CARLA 1.0 warns about every id
  over 32 characters on every lookup (2.7 GB of server log in 20 minutes). Signals get short ids now.
- A CARLA 1.0 package cook on a content checkout with LFS pointers (maps whose content was never pulled: Town11-15,
  the content repo's demo twins) reports each pointer as an unloadable package (527,000 errors) and fails on the
  count: move those `__ExternalActors__` folders out of the tree. On Windows it also compiles D3D11 SM5 shaders,
  where CARLA's `M_RoadMaster` exceeds 16 samplers; the server runs D3D12 SM6, so drop
  `D3D11TargetedShaderFormats=PCD3D_SM5`.
- A baked World Partition level streams its cells (ground and roads with their collision) around the spectator;
  the off-screen run loop parked it over the origin, so it now follows the first participant.
- CARLA 1.0's rpclib (branch `carla`) lacks TCP_NODELAY: two fire-and-forget calls in a row stall the next blocking
  call by ~40 ms (200 ms is Windows' usual delayed ACK). Send one batch per tick and debug drawings over a second
  connection.
- An OSM road without `maxspeed` gets netconvert's rural default (100 km/h on a city primary road).
- CARLA's `get_waypoint` with driving and bike lane types together picks the nearest bike lane: a point on a
  driving lane beside a cycle lane then counts as free. Ask for each lane type separately.
- Shortening OpenDRIVE signal ids must rename the `<control signalId>` and `<signalReference id>` entries that point
  at them too, or the CARLA 0.9.16 server aborts while loading the map (`unordered_map::at`).
- A package cook can treat newly copied uassets as missing ("depends on a package which does not exist") when their
  file times are older than the cook's cached asset registry (tar keeps the source's times): delete
  `Intermediate/CachedAssetRegistry*.bin` and touch the files.
- Light blueprints spawned with CARLA cannot be moved afterwards (their root mesh is Static): spawn them in place.
- A CARLA 1.0 editor server (`-game`) grows with every world it loads: one reached 40.9 GB and was OOM-killed.
  Restart it between maps, or watch it.
- A drone's ground is the highest *landable* surface below it (ground, road, roof) from `cast_ray`, not
  `ground_projection`, which stops on tree canopies; on a World Partition level both find nothing in unloaded cells.
- Unreal's glTF import turns glTF (x, y, z) into Unreal (x, z, y): write the model's (x forward, y left, z up) as
  glTF (x, z, -y). Interchange also makes placeholder material assets for glTF slots even with materials off.
- CARLA 0.9.16 builds its own traffic-light actors from an OpenDRIVE's dynamic signals: hung at the signal's zOffset
  (netconvert writes 5 m), a pole only for the first head of a group, red forever. `run.load_world` leaves them out
  of the xodr CARLA gets.
- `debug.draw_point` keeps its size on screen: a lamp 100 m away is a glowing block. Draw world-sized things with a
  short thick `draw_line`.
- On 0.9.16 a static mesh's `bounding_box` is not its own box turned with it; use the catalogue's boxes.
- A generated map paves its junctions all over: objects mapped on real islands stand in the cars' path. The scenery
  counts a junction's paved area as road.
- Ground tiles lie under the roads, so objects must stand on the tiles (`ground_planes` in `scenery.json`), not on
  the terrain model.
- CARLA 0.9.16 reports 0 m/s for a vehicle placed with physics off, and its wheels and a bike's pedals do not move;
  take speeds from SUMO, and to animate a vehicle drive it with physics on (a target velocity plus throttle).
- Without `departSpeed`, SUMO inserts a vehicle at the lane's speed, also in the middle of the map.

</details>

## Project layout

<details><summary><b>The files and folders</b></summary>

```
coupledcarla/
  config.py          experiment files and defaults
  mapbuild.py        OSM (+ terrain heights) -> pruned SUMO net -> OpenDRIVE -> CARLA-consistent SUMO net
  realworld.py       real-world data: OSM features, Overture, 3DBAG, BD TOPO, NYC, AHN, Terrain Tiles, Open-Meteo, sun
  scenery.py         buildings, trees, furniture, signs and ground placed from it; streamed in at run time
  transit.py         bus lines and stops from OSM on the SUMO net, GTFS frequencies (Mobility Database), live positions
  fleet.py           car body types and colours from open vehicle registers (RDW, NY DMV, Waka Kotahi, Senatran)
  counts.py          open traffic counts -> SUMO edges -> routeSampler car routes; demand estimate without counts
  cycling.py         cyclists on the OSM cycle network, fitted to open bike counters
  bgt.py             the Dutch BGT: ground surfaces and municipal street furniture
  canopy.py          tree heights from Meta/WRI's 1 m canopy height map
  meshes10.py        CARLA 1.0's mesh choices for scenery.py
  crowdpeds.py       the pedestrian crowd calibrated with CROWD per country (speeds, crossings, gaps, places)
  crowdflow.py       a crossing crowd's speed against its density, as a pace ratio (tools/crowd_flow.py)
  bikeriders.py      who rides the bicycles: the place's people on bikes of many colours (data/bike_riders.json)
  walkerlooks.py     who the walkers are: blueprints sampled from the place's resident and visitor mix
  crowdtraffic.py    the place's vehicle mix, cyclists and density from CROWD; its models (data/place_vehicles.json)
  bikewindow.py      cyclists around the drivers at the place's bikes per motor vehicle (SUMO bikes added ahead)
  warmup.py          SUMO's demand as if it had run 600 s: streets busy at t = 0
  parking.py         parked cars at the kerbs and on car parks
  ndwsigns.py        the Dutch national traffic sign register (NDW) and Rijkswaterstaat's speed limits
  localsigns.py      the place's own road signs instead of CARLA's stock (US) sign actors
  plates.py          the place's number plates on every vehicle (vehicle attribute license_plate)
  badges.py          vehicles' neutral names and their makers' badges (data/vehicle_badges.json)
  season.py          leaf state by date and place; lit street lamps on CARLA 1.0
  speeds.py          urban speed limits and speed factors fitted to open speed data
  gbfs.py            shared bikes and scooters (GBFS)
  side.py            a second CARLA connection for drawings (CARLA 1.0's rpclib stalls)
  lanesnap.py        SUMO lane snapping without convertRoad
  towns.py           CARLA's standard maps (map.carla_town): OpenDRIVE, defaults per feature, AI walkers, lights
  urbanspeeds.py     urban default speeds per country for netconvert (urban.typ.xml)
  junctionrules.py   speeds of roads a twin's OpenDRIVE gives none (SUMO net); junction rules per country (off)
  study.py           trial plans: conditions, factorial designs, Latin-square/full/random orders per participant
  realismstudy.py    the online "photo or simulation?" study: static page, participant lists, analysis
  validate.py        experiment validator (python -m coupledcarla.validate)
  assistant.py       the scene assistant: a chat page that builds an experiment (data/assistant.html); scenebuilder.py:
                     its scene and the YAML it becomes; streetindex.py: a built map's streets by name, without SUMO;
                     llm.py: the language models it can use, local or with a key
  responses.py       continuous participant responses (hold button, slider)
  takeover.py        automated driving with take-over requests
  gaptask.py         gap-acceptance task: car schedule, offered and accepted gaps from logs, critical gap
  dashboard.py       experimenter dashboard (local web page) for one host run
  session.py         session dashboard: run a whole experiment from a browser (hub.py stations and trial host,
                     lobby.py stations without --role, livemap.py the live map and live commands)
  soundscape.py      station sound: vehicles, own car, ambience, AVAS, auditory eHMIs (audio.py synthesises)
  incar.py           cluster, HUD, centre screen, timed messages; haptics.py: wheel/gamepad/UDP cues
  ehmi_design.py     eHMIs from design files (designs.py loads coupled-sim's format)
  realism.py         street-level photos (Panoramax, KartaView, Commons, Mapillary), view matching and layout metrics
  streetphotos.py    Mapillary (tiles, map features), edge/perceptual scores, differences, street objects + corrections
  labcheck.py        station readiness numbers and thresholds; multigpu.py: CARLA 1.0 secondaries
  data/              meshes_0.9.16.json, meshes_1.0.json: sizes of the CARLA meshes scenery.py places (tools/mesh_catalog.py)
  cities.py          experiment files and maps for experiments/cities.yaml
  ports.py           tiles, experiment files and maps for experiments/ports.yaml
  worldport.py       a port tile anywhere from global open data (water, bed, port objects, fairway)
  mapmaker.py        make a map of any place: place search, guesses, experiment file, build with plain progress
  mapmaker_web.py    the map maker's local web page (data/mapmaker.html); preview.py: pictures of built maps
  traffic.py         SUMO vehicle types and demand per trial
  run.py             the host: trial loop, participants, agents, stations
  dronemodel.py      drone flight model (coupled-sim port): rigid body, PX4 cascade, flocking, Dryden, battery
  droneinput.py      drone sticks (keyboard, gamepad, RC), bot pilot, pilot commands
  droneplan.py       drone obstacles (roofs, trees) and missions (delivery, patrol, swarm, hover)
  drones.py          the drones on the host: flight, crashes, views, HUD, logs
  shipmodel.py       ship manoeuvring model (MMG; stopping, astern, shallow water; wind, waves, current), hulls
  ships.py           the AI and AIS ships on the host: routes, tracks, looks, logs
  shipinput.py       a ship's helm and engine telegraph (keyboard, gamepad), bot helm
  shippilot.py       a participant's ship: orders, bridge views, conning display, CPA, shore, logs
  shipdisplay.py     the radar and chart on the bridge of a participant's ship
  shiproute.py       a ship that sails a route by herself: triggers, a participant's automation
  colregs.py         who gives way when two ships meet, and how an AI ship does it
  shipanalysis.py    ship encounters and voyages of a trial
  station.py         a participant's station (driver, pedestrian, AV passenger; keyboard, wheel or bot)
  coupling.py        host <-> station control channel (TCP, JSON lines)
  ai.py              scripted AI cars and walkers, eHMI slots, eye contact, the crowd, SUMO yielding
  compat.py          CARLA 0.9.x and 1.0: blueprint stand-ins, renamed calls
  routing.py         CARLA's route planner with a bounded topology walk
  server.py          start / attach to the CARLA server
  bridge/            SUMO <-> CARLA bridge, vendored from CARLA 0.9.16 (MIT) with fixes (batching,
                     level of detail, traffic lights, offsets, TM port); util/netconvert_carla.py
  signals.py         SUMO traffic lights drawn in CARLA, next light per participant
  signalfaces.py     a lit lens drawn round, cyclist and pedestrian pictograms (debug lines and the head meshes)
  stoplines.py       SUMO stop lines before the crosswalks at junctions (lane stopOffset)
  bikequeue.py       cyclists wait for a light on their own road: short bike roads' stop lines moved back
  signalplan.py      a programme per junction: controllers matched to the city's signals, Dutch timings
  signaldata.py      real signal data: phase logs replayed (programme or exact), live feeds through TraCI
  inputs/            keyboard, G25 wheel (steering_wheel.py), autopilot
  display.py         participant view (pygame window or saved frames)
  logger.py          frames.csv, events.csv, UDP
  analysis.py        encounter measures (gap, TTC, PET, stops, eye contact), POI passes, timeline plot
  geo.py             WGS84 <-> CARLA coordinates
  export_trial.py    trial -> trial.json for the viewer
experiments/         eindhoven_centre.yaml, eindhoven_crossing.yaml and eindhoven_crowd.yaml (coupled), eindhoven_twin.yaml,
                     eindhoven_gap_study.yaml (gap acceptance: cars released at set times),
                     cities.yaml, cities/<slug>.yaml, places/<name>.yaml (made by the map maker), ports.yaml, ports/<slug>.yaml, towns/ (CARLA towns)
viewer/              index.html (three.js trial viewer), data/ (demo trials)
tools/               test_cities.py, test_towns.py, run_coupled_test.sh, mesh_catalog.py, plot_maps.py, viewer_shots.py,
                     render_twin_buildings.py, counts_check.py, scenery_check.py, snap_scenery.py,
                     crowdpeds_check.py, crowd_table.py, crowd_traffic.py (CROWD -> data/crowd_traffic.json),
                     crowd_flow.py (a crossing crowd's speed against its density, model or trial),
                     gap_report.py (gap acceptance: schedule, analyse, simulate),
                     traffic_seen.py (vehicles and walkers in a clip camera's view), traffic_mix_check.py (a clip's
                     SUMO traffic without CARLA), speeds_check.py, signal_check.py, signal_heads.py,
                     realism_study.py (build, simulate and analyse the online realism study)
docs/                city_tests.md, town_tests.md, make_a_map.md (the map maker, step by step), street_photos.md, signals.md, img/
make_map.bat, make_map.sh, "Make a map.command"   double-click launchers of the map maker (Windows, Linux, macOS)
tests/               unit tests (pytest; no CARLA needed), run by GitHub Actions
maps/, logs/         built maps and trial logs (not in git)
```

</details>

## Support Coupled CARLA

Coupled CARLA is free and stays free. If it is useful to you and you would like to give something back, you can
[sponsor it on GitHub](https://github.com/sponsors/bazilinskyy) (monthly or once) or
[buy me a coffee on Ko-fi](https://ko-fi.com/bazilinskyy). Bug reports, ideas, new cities and pull requests help
just as much; how to report bugs, propose features and run the tests: [CONTRIBUTING.md](CONTRIBUTING.md). If you use it in research, please cite it (the "Cite this repository" button on GitHub, from
[`CITATION.cff`](CITATION.cff)).

## Credits, data and licences

<details><summary><b>All sources and licences</b></summary>

- Simulated humans: Mark Colley's [myosuite-carla](https://github.com/M-Colley/myosuite-carla) (Apache-2.0) with
  [MyoSuite](https://github.com/MyoHub/myosuite) (Apache-2.0) on [MuJoCo](https://mujoco.org) (Apache-2.0), and
  [embodied-human](https://github.com/M-Colley/embodied-human) (Apache-2.0 AND MIT), used as separately installed packages.
- Coupled CARLA's own code is released under the [MIT License](LICENSE).
- Recorded sounds in `coupledcarla/data/sounds/` (engines, footsteps, horns, bells, wipers, rain in a car, city
  ambience; 3.8 MB): openly licensed recordings from [Freesound](https://freesound.org), CC0 or CC BY. The CC BY ones:
  Soundholder (Renault Master 2.8 dTi engine, CC BY 3.0), klankbeeld (pedestrian area, cafe terrace, construction
  site, wind in trees, a shout; CC BY 4.0), arundasstp (bus horns, CC BY 4.0), dibko (a belfry's strike, CC BY
  4.0). Every file, its source, author, licence and cut: [SOURCES.md](coupledcarla/data/sounds/SOURCES.md).

- Map data © [OpenStreetMap](https://www.openstreetmap.org/copyright) contributors, ODbL. Built maps and
  `buildings.json` are derived databases under the ODbL.
- [CARLA](https://github.com/carla-simulator/carla) (MIT); the SUMO bridge in `coupledcarla/bridge` is
  vendored from CARLA 0.9.16 `Co-Simulation/Sumo` (MIT, © CVC) and modified.
- [Eclipse SUMO](https://eclipse.dev/sumo/) (EPL-2.0), used as a separate program and through TraCI.
- Vehicle registers: [RDW open data](https://opendata.rdw.nl) (CC0), [NY DMV registrations](https://data.ny.gov/d/w4pv-hbkt)
  (NY Open Data). City registers: [Gemeente Eindhoven open data](https://data.eindhoven.nl) (public domain; trees,
  street lights, signalised junctions),
  [NYC 2015 Street Tree Census](https://data.cityofnewyork.us/d/uvpi-gqnh) (NYC Open Data).
- More registers: [Waka Kotahi Motor Vehicle Register](https://opendata-nzta.opendata.arcgis.com) (CC BY 4.0),
  [Senatran frota de veículos](https://www.gov.br/transportes/pt-br/assuntos/transito/conteudo-Senatran) (gov.br,
  CC BY-ND 3.0 site terms; only aggregate counts are used, nothing is redistributed).
- Traffic lights: Gemeente Eindhoven, Nota Verkeerslichten 2024 (VRI numbers, cycle times, maximum waits); CROW,
  Handboek verkeerslichtenregelingen 2022 (amber times); the iVRI list of [map.udap.nl](https://map.udap.nl) (UDAP,
  NDW / Ministerie van IenW; no licence stated, used only to mark which junctions publish SPaT).
- Traffic counts: [NYC DOT Automated Traffic Volume Counts](https://data.cityofnewyork.us/d/7ym2-wayt) (NYC Open
  Data), [DfT road traffic statistics](https://roadtraffic.dft.gov.uk) (OGL v3.0), [Métropole de Lyon
  Criter](https://data.grandlyon.com) (Licence Ouverte 2.0), [Intendencia de Montevideo](https://catalogodatos.gub.uy)
  (Licencia de Datos Abiertos de Uruguay), Auckland Transport traffic counts (CC BY 4.0), City of Portland PBOT
  counts, VTrans AADT stations; figures cities publish in documents, each cited in
  `coupledcarla/data/published_counts.json` (Eindhoven: Nota van zienswijzen bestemmingsplan Stationsplein Zuid
  (District-E), Gemeente Eindhoven, 2020).
- Bicycle counts: [Métropole de Lyon](https://data.grandlyon.com) comptages (ODbL), [NYC DOT Bicycle and
  Pedestrian Counts](https://data.cityofnewyork.us/d/ct66-47at) (NYC Open Data), [TfL Active Travel Counts
  Programme](https://cycling.data.tfl.gov.uk) (TfL Open Data), [AWV fietstellingen](https://opendata.apps.mow.vlaanderen.be/fietstellingen/)
  (Modellicentie Gratis Hergebruik v1.0), [City of Sydney cycling counts](https://data.cityofsydney.nsw.gov.au) (CC BY 4.0),
  [Stadt Münster Radverkehr-Zählstellen](https://opendata.stadt-muenster.de/dataset/verkehrsz%C3%A4hlung-fahrradverkehr-tagesaktuelle-daten)
  (Amt für Mobilität und Tiefbau; Datenlizenz Deutschland - Namensnennung - Version 2.0).
- Pedestrian behaviour and the road-user mix: CROWD (Alam, Bazilinska & Bazilinskyy 2026, arXiv:2604.01044,
  https://github.com/crowd-dataset/crowd; CC BY 4.0), with crowd-city
  crossing speeds and crowd-jaywalking crossing checks; [Overture Maps](https://overturemaps.org) places (CDLA
  Permissive 2.0); [NYC DOT Bi-Annual Pedestrian Counts](https://data.cityofnewyork.us/d/cqsj-cfgu); [City of Sydney
  walking counts](https://data.cityofsydney.nsw.gov.au) (CC BY 4.0).
- Walker looks (`coupledcarla/data/walker_demographics.yaml`, every figure with its source and year): Tokyo
  Metropolitan Government foreign-resident and tourism statistics, JNTO visitor arrivals, CBS StatLine 85458NED
  and 82061NED, INE (Estadística Continua de Población), Statistik Stadt Zürich open data, Statistics Finland
  StatFin, US Census Bureau QuickFacts / ACS, NYC Tourism + Conventions, INSEE, NISR, and national censuses named
  in the file; walker tags from CARLA's catalogue stills (MIT). Imported walkers 0100 and 0102-0111: [Microsoft
  Rocketbox](https://github.com/microsoft/Microsoft-Rocketbox) avatars (MIT, © 2020 Microsoft), re-skinned; fetched,
  never redistributed in this repository ([ATTRIBUTION.md](ATTRIBUTION.md)).
- Signs and speeds (NL): [NDW Verkeersborden](https://docs.ndw.nu) (CC0), Rijkswaterstaat Wegkenmerkendatabase
  maximum speeds (CC0), NDW floating-car speeds. Speeds elsewhere: PBOT speed counts (Portland), Taipei Traffic
  Control Center detectors (Taiwan OGDL 1.0), Intendencia de Montevideo.
- Shared mobility: GBFS feeds via MobilityData's systems catalogue (CC BY 3.0) under each operator's terms (Citi
  Bike, BIKETOWN, Dott, Felyx and Bike Itaú state none), TfL BikePoint, YouBike (Taiwan OGDL 1.0), Vélo'v (JCDecaux
  open licence), docomo and Flamingo (CC BY 4.0), OV-fiets (CC BY-SA 3.0 NL). Phenology: Rötzer & Chmielewski
  (2001), MODIS MCD12Q2 (NASA, public domain).
- More scenery data: [BGT](https://www.pdok.nl) via PDOK (CC0), PLATEAU (MLIT, PLATEAU terms of use) via
  [Flateau](https://source.coop/pacificspatial/flateau) by Pacific Spatial Solutions (CC BY 4.0), [Meta/WRI canopy
  heights](https://registry.opendata.aws/dataforgood-fb-forests/) (CC BY 4.0).
- Live bus positions: GTFS-Realtime feeds of the agencies (OVapi for the Netherlands).
- Public transport: the GTFS feeds of the transit agencies (each feed's licence is recorded in the map's
  `transit.json`), found through the [Mobility Database](https://mobilitydatabase.org) catalogue (MobilityData).
- Scenery data: [Overture Maps](https://overturemaps.org) buildings (ODbL / CDLA Permissive 2.0),
  [IGN BD TOPO](https://geoservices.ign.fr/bdtopo) (Licence Ouverte 2.0), [NYC Open Data](https://data.cityofnewyork.us)
  building footprints, [AWS Terrain Tiles](https://registry.opendata.aws/terrain-tiles/) (Mapzen; SRTM, USGS 3DEP and
  others, see their attribution), [Open-Meteo](https://open-meteo.com) (CC BY 4.0).
- Digital twin and scenery data for the Netherlands: [AHN](https://www.ahn.nl) (CC0), [PDOK Luchtfoto](https://www.pdok.nl) (Beeldmateriaal
  Nederland, CC BY 4.0), [3DBAG](https://3dbag.nl) (3D geoinformation group, TU Delft, CC BY 4.0).
- [three.js](https://threejs.org) (MIT), loaded from a CDN by the viewer.
- The map maker: place search by [Nominatim](https://nominatim.org) (OpenStreetMap data, ODbL; used within the
  [usage policy](https://operations.osmfoundation.org/policies/nominatim/): at most one request a second, cached)
  and [Photon](https://photon.komoot.io) by Komoot as a fallback; its page uses [Leaflet](https://leafletjs.com)
  (BSD-2-Clause, from unpkg) and OpenStreetMap's standard tiles.
- Successor of [coupled-sim](https://github.com/bazilinskyy/coupled-sim): Bazilinskyy, P., Kooijman, L.,
  Dodou, D., & De Winter, J. C. F. (2020). Coupled simulator for research on the interaction between pedestrians
  and (automated) vehicles. 19th Driving Simulation Conference (DSC), Antibes, France.

</details>
