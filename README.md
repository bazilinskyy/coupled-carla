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
| **31 cities** | Eindhoven plus 30 cities in 28 more countries on six continents, from Tokyo and Lagos to Luang Prabang and Suva ([Cities](#cities)). |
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

**Limits of the generated map.** The buildings are CARLA's stand-in models at the real footprints and heights, not the real facades
(only digital twins have those). Road markings come from the map's data: lane lines from CARLA's OpenDRIVE
generator and, on CARLA 1.0 with the CoupledCarla street content, zebras, block or dashed crossings, stop lines and lane
arrows (CARLA 0.9.16 cannot load the stop-line and arrow meshes). The map is as good as
OpenStreetMap is in that place: detailed in most cities, thin in some towns. Traffic volumes are a guess from the
town's size unless the city publishes counts. Building needs an internet connection and a few minutes (most of it
waiting for the open data services); driving needs a PC with a good graphics card and CARLA 0.9.16 (it does not run
on a Mac: maps made on a Mac can be driven on a PC). The place search sends the typed place to OpenStreetMap's
Nominatim (or Photon); nothing about the user is sent, and the page runs on 127.0.0.1 only.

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

### A digital twin where the computer and the place allow it

A digital twin is a level baked into CARLA 1.0: real building shapes with facade styles, the aerial photo on the
ground and roofs, the national terrain, CARLA's road materials with lane markings, from the best open data of the
country ([A twin of any place](#a-twin-of-any-place)). Every twin also gets the buildings' entrances, doors and steps
from OSM, its road and pavement meshes closed where they left gaps (no dark slots across the street), and brick and
cobblestone streets paved in the road surface itself. It looks much more like the place than the generated map and
takes much longer to make (about half an hour or more for 1 km).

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

## Screenshots

**The trial viewer** (browser, three.js), same trial as above: oblique view around the participant and the
follow camera with the HUD (speed, next traffic light, time).

| Oblique | Follow camera |
|---|---|
| ![viewer oblique](docs/img/eindhoven_oblique_127.png) | ![viewer follow](docs/img/eindhoven_follow_127.png) |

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

**All 19 maps** (drivable roads, cycleways, OSM buildings; 1.4 km squares, north up):

![All maps](docs/img/cities.png)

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

## Cities

Five per inhabited continent, from megacity to small town, each a 1.4 km square around a central point
([`experiments/cities.yaml`](experiments/cities.yaml); `python -m coupledcarla.cities` writes
`experiments/cities/<slug>.yaml`): 30 cities in 28 countries, 12 of them with left-hand traffic. Their car traffic
is `cars_per_hour: auto`, as on every map the map maker makes: the map's own roads by class, the trial's hour and
open counts where they exist ("Demand without counts" under [Traffic](#traffic)); the size class only sets the
random buses where OSM has no lines. A city whose SUMO held 500 or more vehicles at once when it was measured
(`vehicles` and `busy_from` in the catalogue, not a list of names; now Tokyo, Taipei, Auckland, Portland, Sydney,
Georgetown, São Paulo, New York and Mumbai) runs SUMO every 5th tick, in a thread, asked only about the vehicles near
the participants (the catalogue's `busy_sumo`: `simulation.sumo_step: 0.1`, `sumo_thread`, `sumo_near`; "Real time on a
city-sized map" in [The Eindhoven digital twin](#the-eindhoven-digital-twin)).
New York, 40 s at Epic on lin5080-2 (2026-12-24, still on the software Vulkan driver, see
[Performance](#performance)): real-time factor 0.34 without, 0.46 with them; the CARLA tick (~21 ms) is then the limit.

| Continent | Large | Medium | Small |
|---|---|---|---|
| Africa | 🇪🇬&nbsp;Cairo (Tahrir), ~22 M<br>🇳🇬&nbsp;Lagos (Lagos Island), ~15 M<br>🇰🇪&nbsp;Nairobi (CBD), ~4.4 M (left-hand) | 🇷🇼&nbsp;Kigali, ~1.7 M | 🇿🇦&nbsp;Stellenbosch, ~0.2 M (left-hand) |
| Asia | 🇯🇵&nbsp;Tokyo (Shibuya), ~37 M (left-hand)<br>🇮🇳&nbsp;Mumbai (Fort), ~21 M (left-hand) | 🇹🇼&nbsp;Taipei (Main Station), ~2.6 M<br>🇰🇿&nbsp;Almaty, ~2.2 M | 🇱🇦&nbsp;Luang Prabang, ~0.06 M |
| Europe | 🇬🇧&nbsp;London (Westminster), ~9 M (left-hand)<br>🇬🇷&nbsp;Athens (Syntagma), ~3.6 M | 🇫🇷&nbsp;Lyon (Bellecour), ~0.52 M | 🇧🇪&nbsp;Leuven, ~0.1 M<br>🇲🇹&nbsp;Valletta, ~0.006 M (left-hand) |
| North America | 🇲🇽&nbsp;Mexico City (Zócalo), ~22 M<br>🇺🇸&nbsp;New York (Midtown), ~8.3 M | 🇯🇲&nbsp;Kingston (Downtown), ~1.2 M (left-hand)<br>🇺🇸&nbsp;Portland, Oregon, ~0.65 M | 🇺🇸&nbsp;Burlington, Vermont, ~0.045 M |
| South America | 🇧🇷&nbsp;São Paulo (Sé), ~12 M<br>🇨🇴&nbsp;Bogotá (La Candelaria), ~11 M | 🇺🇾&nbsp;Montevideo, ~1.3 M | 🇬🇾&nbsp;Georgetown, ~0.2 M (left-hand)<br>🇦🇷&nbsp;Ushuaia, ~0.08 M |
| Oceania | 🇦🇺&nbsp;Sydney (CBD), ~5.3 M (left-hand) | 🇳🇿&nbsp;Auckland (CBD), ~1.7 M (left-hand)<br>🇵🇬&nbsp;Port Moresby (Town), ~0.4 M (left-hand) | 🇫🇯&nbsp;Suva, ~0.18 M (left-hand)<br>🇳🇨&nbsp;Nouméa, ~0.1 M |

Plus **Eindhoven** (city centre, station to the TU/e campus edge, 1.6 km), the reference use case
([`experiments/eindhoven_centre.yaml`](experiments/eindhoven_centre.yaml)). Populations are approximate and
only order the cities by size.

Left-hand traffic works end to end: the map builder passes `--lefthand` to netconvert, and in Stellenbosch the
autopilot followed the left-hand OSM lanes' direction in 14 of 15 checked samples (the odd one at a junction).

**Smoke test** of every map (40 s headless autopilot trial each, a view saved every 10 s; the same table in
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

Built from these sources (the test maps of central Eindhoven, Lyon, Kigali and New York):

| Map | Buildings (heights from) | Trees (OSM street trees) | Lamps (OSM) | Furniture | Signs | Relief |
|---|---|---|---|---|---|---|
| 🇳🇱&nbsp;Eindhoven centre | 3,654 (3DBAG lidar) | 4,091 (1,827) | 1,079 (101) | 480 | 24 | 11 m (AHN) |
| 🇫🇷&nbsp;Lyon (Bellecour) | 2,675 (IGN BD TOPO) | 5,548 (1,268) | 500 | 2,097 | 38 | 135 m |
| 🇷🇼&nbsp;Kigali | 3,027 (Overture, ML footprints) | 1,449 (401) | 1,247 (26) | 4 | 0 | 187 m |
| 🇺🇸&nbsp;New York (Midtown) | 1,406 (NYC Open Data) | 801 (719) | 1,153 (103) | 339 | 2 | 14 m |

Where OSM maps few street lamps, lamps line the roads every 32 m (on by default, `guess_lamps`). The lamp
meshes give no light at night on CARLA 0.9.16, which cannot add lights at run time ([night and rain](#night-and-rain)).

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

**Placement audit.** `python tools/placement_audit.py <experiment> --port <p> [--radius 300] [--frames 12]` checks
placement on a running server: it spawns the map's scenery, parked stalls and SUMO's signal heads around a point and
flags objects that float or are sunk (box bottom against the ground under it), tilted, duplicated, standing on a lane
or in a junction, inside a building, parked cars in each other, and signs facing away from their traffic; rays down
onto every driving lane find what stands on the road, and it measures how far the ground falls beside the roads.
Output: counts per kind and problem, the worst examples and camera frames in `logs/placement_audit/<map>/`. Within
300 m of the centre it found and the fixes removed, in Eindhoven: 168 of CARLA's own traffic lights hanging at 5 m
(0 left), 45 duplicate signal heads (0), 867 floating objects (20), 35 signs, lamps or poles on a lane or in a
junction (7); New York and Tokyo alike.

#### Street furniture that looks like the place (CARLA 1.0)

With the CoupledCarla content cooked into the server (`/Game/CoupledCarla/Street`, made by `tools/street_props.py`
and `tools/ue_street_props.py`), the scenery uses a country's own props instead of CARLA's generic ones. In the
Netherlands, lamp posts follow the street-light register's mast type and height (Eindhoven: 4 m post-top lamps, 6 m
top-LED masts, 9 and 12 m arms, double arms, cast-iron lanterns). The scenery also places "Model Eindhoven" benches
and bins in the register's colours (places with their own furniture use theirs, `coupledcarla/data/furniture_areas.json`:
the TU/e campus's anthracite post bins), flagpoles where OSM maps them, steel bollards (Amsterdammertjes in
Amsterdam), rows of bike stands by capacity (the BGT's bike stands where the municipality registered them: a stand
in a row of them, as Eindhoven's centre registers each hoop, is one hoop at its own spot turned along its row;
`bgt.row_yaws`), shark-teeth give-way lines at the NDW register's B6 signs (on the lane of the traffic the sign
faces, a cycle path's too, provenance `register`/`ndw_b6`) and at OSM's `highway=give_way` nodes (`inferred`), red asphalt on BGT cycle paths and cycle lanes (following their shape: a bend, fork or crossing piece over a verge
is cut into straight bits with narrower strips side by side, and on a cycle lane's bend the strips narrow until they
follow it within 8 degrees; round 3: one 3 x 18 m strip lay as a wedge across the verge at the Nachtegaallaan
zebra; scenery feature `red_cycle_shape` re-lays them on a generated Dutch map's older scenery.json before its next
trial; provenance `register`/`bgt_fietspad` and `inferred`/`cycle_lane`), and grey concrete pavers
on BGT open paving. **Red cycle paths are part of the road surface wherever the level can have them there**
(2026-11-29; the overlay strips lay as big flat slabs at wrong angles across the carriageway of the Eindhoven twin
and, from a drone, as a jagged staircase): a twin baked with carla-digitaltwins `tools/cycle_paths.py` has its BGT
cycle paths and OpenDRIVE biking lanes cut into its own surface meshes, flush, and its OpenDRIVE says
`twinPaving ... red_asphalt`; the scenery then lays no strips (at build time, and at spawn time for a scenery.json
built before the re-bake: `scenery.red_in_surface` reads the server's OpenDRIVE). Generated maps get
`<material surface="red_asphalt">` on their Dutch biking lanes with `map.red_cycle_surface: true` (off until the
server's content has `MI_Surface_red_asphalt`, `tools/ue_paving.py`). Elsewhere the strips stay as a fallback, now
turned with each piece of a path, at most 3 m wide and only where they lie within it. Each strip has the
road's slope, shorter ones where the road bends (`streetlook.lay_red`, 2026-12-24: they lay level, and on
`eindhoven_centre` 48 % of the red was under the road, seen as grey rectangles across Vestdijk's cycle track. Where the
road is the top surface, red now shows at 98 % of the path, 60 % before), and markings, leaves and puddles are lifted onto the red at spawn (`streetlook.over_red`). Each
is as wide as the path or the road's own cycle lane is there, with smaller ones at bends, forks and ends (path without
red on `eindhoven_centre`: 4.6 % before, 0.6 % now; red past the paths' edges: 4,600 m2 before, 2,000 m2 now).
On a generated map the red lies only where the map has a road surface (2026-12-26, `red_cycle_shape` 3): the register's
path takes its own way round corners and islands, over the generated map's grass, and lay there as loose rectangles
with a dark gap under their edges. The map's own cycle lane within 2.5 m of the path is red instead, and a strip that
sticks out over the grass gives way to smaller ones, down to 0.3 m wide, with no corner more than 0.12 m over it.
The strips lie along the map's cycle lane under them, so that a path's edges and its end at a side road are straight. On
`eindhoven_centre` 13,234 of 115,833 m2 of red lay beside the roads before, 288 of 113,330 m2 now; strips with a corner
more than 0.15 m over the grass 5,683 before, 11 now; cycle lanes without red 5.9 % before, 3.7 % now (28,555 strips,
20,463 before). Red that runs into a carriageway and stops there ends at its edge: the register's path ends at the real
kerb, a metre or two into the generated street. Where a cycle lane crosses a carriageway beside a registered path, the
register alone says whether the crossing is red. Pieces of red that stop on the asphalt: 145 (708 m2) before, 89 (385 m2)
now; the rest are mostly cycle lanes of the map that end there themselves.
Lamp posts and trees that a register puts on a cycle path or its edge move to 0.35 m beside it, 1 m at most and never
onto a carriageway, a walking line or into a building; those without such a spot stay and are named in the log (`trackside.py`, scenery feature `poles_off_cycle_paths`, once per map:
113 moved on `eindhoven_centre`, median 0.3 m, 13 stayed). **Asphalt kinds on generated maps' carriageways (opt-in, `map.asphalt_surfaces: true`)** (CARLA 1.0,
2026-12-12, realism round 77; Pavlo: the road "has no real texture"). Off by default: in round r77ga against r77gb
(the same views without it) the material came out pale, glossy and too smooth next to CARLA's own Town15 asphalt
(cracks, grit), its repair patches pale blotches; it needs a matt roughness and darker patches before it is turned
on. With it on, each driving, parking and bidirectional lane without one gets `<material surface="asphalt">`,
`asphalt_porous` (Dutch roads from secondary up: ZOAB, darker and open) or `asphalt_worn` (living streets,
service roads, tracks, and OSM `smoothness` bad or worse) from its OSM road class and country (`road_surfaces.asphalt_style`;
the lanes' roads from `map.osm` and `geo.net.xml`, cached in `road_styles.json`), when the world is loaded (the
server's OpenDRIVE text; maps need no rebuild) and in new maps'
`map.xodr` at build time. Clinker and setts stay where OSM or the BGT say so. The materials are
`tools/ue_asphalt.py`'s (`/Game/CoupledCarla/Paving/M_CoupledAsphalt`, `MI_Surface_asphalt{,_porous,_worn}`:
ambientCG Asphalt031, CC0, in world space with two samples mixed by a 61 m macro noise, repair patches, two wheel
tracks per lane from the lane's own UV (CARLA's lane meshes run 0..3 across), an oil band between them, and rain
from CARLA's weather parameters darkening it and making it glossy). A server without them draws the default grey,
as before; CARLA 0.9.16 has no surface materials. Twins keep their own road meshes. The UK and Japan get their own lamp columns, and the UK cast litter bins. Everywhere there are
cracks, repair patches, potholes (more where OSM tags a bad smoothness), oil spots in parking, autumn leaves under
deciduous trees, and AC units and bulkheads on flat measured roofs of baked twins. OSM give-way and speed signs in
Vienna-convention countries show the Dutch faces (the same design). **Grass blades on the verges** (CARLA 1.0,
2026-12-13, realism round 78; Pavlo: the lawn is "a flat green carpet" up close): `tools/street_props.py` makes
2 x 2 m grass mats of single blades (`SM_CC_Any_GrassMat_T`, a green lawn of 5-11 cm, and `_D`, a dry-summer one of
4-10 cm with straw and olive blades; 2,500 blades per m2, 30,000 triangles, Nanite), and `streetlook.grass_mats`
lays them on the green ground squares within 8 m of a carriageway, off every lane and pavement (the dry mat where the
map lies in a dry-summer or arid climate). They load only within the scenery's `near_radius_m` (80 m), so their
cost stays bounded however much verge a map has; built maps get them before their next trial (scenery feature
`grass_blades`), each mat moved onto the map's own grass piece under it at its height and left out where that
ground is paving (`sceneryfeatures.fit_grass`: the offline rebuild's green squares need not be the old file's). **Road markings from the map's own traffic data**
(2026-12-12, `coupledcarla/roadmarks.py`; Pavlo on eindhoven_rush_hour: "no road marking make things look not
realistic"): a **stop line** across every lane that waits at a signal or a stop sign in SUMO's net, at the lane's own
stop position (`stoplines.py`'s, so the paint is where SUMO's cars stop), and **lane arrows** on approaches of two lanes
or more, from OSM's `turn:lanes` where the way has them (`none` = no arrow; cached in `real/osm_lanes.json` for twins,
`map.osm` for generated maps), else at signals from the lanes' SUMO connections; one arrow before the stop line and a
second further back where the lane is long enough. Depth and lengths follow each country's rules (`roadmarks.STYLES`:
RVV/CROW in the Netherlands 0.30 m stop lines, Germany's RMS 0.50 m, Japan 0.45 m, MUTCD's 0.6 m stop lines and 2.5 m
arrows in the US, approximate). **Maps generated from OSM also get their painted crossings**: OSM zebras become
OpenDRIVE crosswalk objects in the text CARLA generates the world from (CARLA 1.0's generator paints their bars, one
object across every carriageway of the street), signalised Dutch, German and British crossings two rows of blocks or
dashes as OSM's `crossing:markings` or the country's default says. Provenance `inferred`: `sumo_signals`,
`osm_turn_lanes`, `lane_connections`, `osm_crossing`. Built maps get them before their next trial (scenery feature
`road_markings`). Every OSM zebra whose street is in the map gets its object (2026-12-13, ehmi77's Nachtegaallaan
zebra had none): on a one-lane street or a cycle path too (down to 1.6 m across: on netconvert's 1 m cycle lanes CARLA drew a single bar that read as a lane dash, round 3), on a busway, at the road's end in the
junction's mouth (the whole crossing kept on the road) or on the junction road when the node lies inside a wide
junction, and on whichever way through the node a road of the map runs along; as wide along the road as mapped
(`crossing:width`, else the country's zebra width: 4 m in the Netherlands, BABW), its bars across the road in CARLA
1.0's mesh. A zebra gets no stop line and, in the Netherlands, no haaientanden (the BABW has neither for a zebrapad,
used on 30 and 50 km/h streets; haaientanden mean B6, give way at a junction, and come from OSM `give_way` and NDW B6
signs as before). Zebras with crosswalk objects before / after (2026-12-13; the rest lie on streets the map build
prunes or has no road within 8 m of): eindhoven_centre 20 / 32 of 46 (all 32 whose carriageway is in the map),
tokyo_shibuya 220 / 336 of 407, lyon 215 / 515 of 639, new_york_midtown 334 / 491 of 605, chernihiv 115 / 153 of 243,
kigali 12 / 22 of 27 (`crosswalk_objects(..., why=)` names each skip). Measured (2026-12-12): eindhoven_centre 74 stop
lines, 145 arrows (143 from OSM turn:lanes); EhvCentre twin 118 / 174 (156 OSM); TUeCampus 82 / 139; SalamancaPlaza 123 / 98; ShibuyaCrossing
144 / 113. **How complete they are** (`python tools/marking_audit.py maps/* [--json out.json]`: approach lanes at
signals with a stop line, lanes of multi-lane approaches with an arrow, markings inside a junction, on a cycle lane or
on a zebra, with the three worst places of each). On the eight city twins (2026-12-25, nets rebuilt from their
OpenDRIVE with SUMO 1.20, so near but not equal to the run's): all 1,306 approach lanes at signals have a stop line; arrows
853 → 923 of 990 lanes, the other 67 with no room for one behind the line. An approach netconvert cuts into short edges now gets its arrows,
and a stop line set back further than the last edge follows the street's bends. A cycle lane or track gets a stop line
only where a light controls it, and a zebra no longer reaches onto a separate cycle track beside the street unless OSM
maps a crossing on the track too. Up to 27 markings a twin still lie inside a junction (SUMO's lane ends past the road's
end). The meshes (`SM_CC_Any_StopLine30..60`, `SM_CC_Any_Arrow_*`) need the CARLA 1.0 content; CARLA 0.9.16 cannot
load them. **Lane-mark colours by country** (2026-12-12, rush77's CARLA 1.0 still of eindhoven_centre: a solid
yellow left edge): CARLA 1.0's generator paints every centre-lane mark yellow and netconvert makes that mark the
left edge of each carriageway (each direction is a road of its own), so generated maps got US-style yellow left
edges everywhere. `roadmarks.mark_colours` now names every roadMark's colour in the text CARLA gets: white, and
the line between opposing traffic and a one-way carriageway's left edge yellow only where the country paints it
so (`roadmarks.YELLOW_CENTRE`: the US (MUTCD 3A.05), Canada, Mexico, Brazil, Argentina, Colombia, Norway,
Finland, South Korea; approximate). The Netherlands, Germany, Spain, the UK and Japan stay white (yellow there is
for road works). The server must carry `unreal/patches/MeshFactory_LaneMarkColour.patch` to use the colour
("standard" keeps CARLA's default, so other OpenDRIVE files look as before); a server without it still paints
the left edge yellow. The patch also gives each mark its own colour (2026-12-20). Stock CARLA pushes a colour for
every lane but a mesh only for marked lanes, so after the first lane without marks (eindhoven_centre: 293 of 2012)
the colours slide onto other marks: some edge lines come out yellow and some centre lines white, in different places
on Windows and Linux. The patch header says how to build it: it changes LibCarla, so check that the editor plugin
was relinked. Baked twins take their colours from carla-digitaltwins' country profiles.
**Raised pavements on maps generated from OSM** (2026-12-12, `coupledcarla/pavements.py`; ehmi77: walkers
at the kerb looked sunk, the ground beside a generated road lying 0.15-0.5 m under it): each kerb of a road gets a
CARLA sidewalk lane (drawn 0.1524 m above the road, walkers stand on it in CARLA 1.0) where the map's data say a
pavement runs: the street's OSM `sidewalk=both|left|right` (2.0 m), a footway OSM maps beside the street (the pavement
reaches to its far edge), in the Netherlands the BGT voetpad that starts at the kerb (its width), and at both ends of
every mapped crossing (2026-12-13: a crossing never ends in a verge). A landing is as deep as the crossing plus 0.5 m
each side and joins the nearest walking surface within 8 m, so the crossing's end reads as one with it: the edge of
the next road (the cycle path beside the street), a pavement laid for another kerb (0.3 m over it) or a building's
wall; with nothing to join it is a small kerbed refuge of 1.5 m (round 3: a 2 m slab floated in the grass). **Junction
corners** (round 3): CARLA draws no pavement in a junction, so walkers waiting at a corner stood on the ground under
the road. Where two arms of a junction both have a pavement at their kerb's end, the two are joined round the corner
(the kerb a walker follows: same side, turning towards it, or straight on where a street just continues past a side
road) by a pavement road of its own: a link-less OpenDRIVE road with one sidewalk lane along a cubic curve tangent
to both kerbs, as wide as the two pavements (linear between them), its elevation linear between the two road ends.
A corner that would cover more than 8 % of its area of carriageway or cycle path (a cycle crossing round the corner,
a side road's mouth) or any building or water is left out. Provenance `junction_corner`. Where a cycle path runs beside
the street (the Dutch pavement | cycle path | verge | carriageway), the cycle path's outer side gets the pavement
(from the same evidence and the crossings 2-20 m beside it) and the verge a landing up to the cycle path. It stops 0.15 m
before another road (a footway road, the other carriageway), a building or water, is left out where narrower than
1.2 m, wider than 4.5 m is cut to that, and its edge is smoothed over 15 m. It goes into the text CARLA generates
the world from, not into map.xodr or SUMO's net; scenery standing where a pavement now lies (lamps, trees, signs,
furniture) is lifted onto it at spawn. **Not where nobody walks** (round 3: at Kennedyplein OSM's `sidewalk=right`
laid a strip between the map's road and its cycle path, where the BGT has carriageway and bus lane, and crowd walkers
stood trapped on it while bikes crept behind them): a pavement from OSM's tags or footways that a cycle path or
another carriageway squeezes is a separator, not a pavement, and is left out (any country); in the Netherlands a
pavement from OSM whose middle lies on a BGT surface nobody walks along (carriageway, bus lane, cycle path, parking
bay, rails, verge or island, green, water: `pavements.NOT_WALKED`) is left out too, the real one lying beyond (the
map's road is narrower than the street). The BGT voetpad, crossing landings and corners are laid as before.
**Moved, not dropped** (round 4): such a pavement is laid where the real one runs, the first walkway within 8 m of the
kerb on the same side (`pavements.MOVE_REACH_M`), before another road, a building or water: a BGT voetpad,
voetgangersgebied, woonerf or inrit, else a yard (erf), at its real width (1.2-4.5 m); outside the BGT, or where it
maps no walkway, the OSM footway line there (`highway=footway`, e.g. a `sidewalk=separate` street's sidewalk) at its
`width` tag or 2 m. The moved pavement is a road of its own ("pavement strip": one sidewalk lane along the walkway's
inner edge), so the parking bay or verge between stays ground (BGT bricks or grass, cars in the bays), and it is
joined to the kerb's pavement before and after the bay and to the junction at a road's end by a 2 m kerb extension
across the bay, so walkers can walk on and reach the crossings. Only where nothing walkable lies in reach is it
dropped. Provenance `inferred`; the trial's provenance.json lists its m2 per source
(`pavements`: `osm_sidewalk_tag`, `osm_footway`, `bgt_voetpad`, `crossing_landing`, `junction_corner`, `moved_bgt`,
`moved_osm_footway`, `moved_join`). **Cut where a cycle path runs** (2026-12-24, `pavements.cut_paths`): the path wins,
the pavement gives way. Every planned pavement, corner and moved strip is held against the BGT's cycle paths and the
bike lanes of the map's other roads every 0.25 m; what is left beside or beyond the path at least 0.5 m wide is laid as
pavement strips of its own, the rest not at all (the kerb may stand up to 15 cm over the BGT's outline, never over a lane).

**Paved up to the buildings in built-up areas** (2026-12-26, `map.scenery.building_fronts`, on by default; CARLA 1.0).
The lawn between pavement and towers in Midtown Manhattan was CARLA's own terrain: its OpenDRIVE generator lays one
grass mesh over the whole map at the height of the roads, on top of the scenery's paving. Three things change when the
map loads; a built map needs no new build:
1. In a dense street (buildings cover 30 % of the ground within 50 m) a kerb's pavement runs up to the buildings' front
   (at most 12 m; 3.5 m where the front is further away). It stops before a home's front garden and before a park, lawn
   or garden of OSM, and is left out on service roads and living streets. In the Netherlands the BGT says where the
   pavement is.
2. What stays open behind the pavements is paved, or not, by the place (`forecourts.ground_of`): ground the data map
   as green or bare earth stays so, tree pits too; ground the BGT has as paved, pedestrian areas and shopping or
   office land are paved (from 20 % buildings); for the rest the nearest building decides: beside a home (its kind in
   the data, else at most 250 m2 and 10 m high, unless half its neighbours or more are 15 m or higher) it is a garden,
   beside a shop, an office or a tower it is paved (from 30 %). The BGT's `erf` (a private yard) says neither, so
   there the building decides too. Ground nobody maps as paved stays green where the canopy height map
   (`real/canopy.npz`) shows tree crowns over 40 % of it: the yards between Chernihiv's blocks of flats. The paving is
   laid in squares of 10 to 1.25 m (`coupledcarla/forecourts.py`): up to 3 m from the kerbs at the pavement's height,
   or flush with a street that has none, from there to 15 m down to 5 cm over CARLA's own lawn. How high that lies
   `coupledcarla/lawn.py` works out before a server runs (more than 10 m from a road, 99 of 100 points right to 0.04
   to 0.13 m against rays on four maps). None is laid where the ground is steeper than 15 %, and no loose ones in a
   verge. The squares go 8 m under a block of shops or offices, whose models stand back inside their footprints and
   show the ground through their glass; never under a home.
   Everything green is CARLA's own lawn. In a green patch enclosed by paving that is what is seen; where it lies lower
   than the paving a mesh in the same material is put over it, level with the paving (`forecourts.lawn_meshes`,
   `World.spawn_custom_mesh`). The same mesh takes the lawn up to the paving's other edges, 1.25 m wide, not over
   water, and beside a lane only where it stays 2 cm or more under that (`forecourts.over_lanes`): their dark sides stood
   a median 5 to 7 cm high along every open edge, now 2 to 2.5 cm. A server without that call shows CARLA's lawn as it lies.
3. CARLA's terrain is lowered under the middle of the paving, and along its edges where it would come through, there no
   further than that takes (`forecourts.apron`), by the outlines the server already reads for water
   ([`unreal/patches/OpenDriveGenerator_WaterTerrain.patch`](unreal/patches/OpenDriveGenerator_WaterTerrain.patch)); a
   server built without that patch may show its lawn through it.
   The server never lowers the lawn's points under a road, a pavement or the sheet it fills its junctions with
   (`Map::GenerateJunctionFill`; `lawn.junction_fills` works that out). Where such a point holds the lawn up, the paving
   goes up instead (`forecourts.raised`): at most 4 cm, 1 cm over the lawn, spread at 2.5 cm a metre so that no step
   between two squares grows by 1 cm, and never over the kerb or the lane beside it. What stands there goes up with it.
   All this needs the place of the lawn's grid, which starts at the lowest corner of CARLA's whole road mesh. It is
   worked out from the OpenDRIVE (to 2 cm on four maps, `tests/test_forecourts.py`) and checked after each load with
   up to 400 rays (`pavements.check_lawn`, 0.1 to 0.2 s). Where fewer than 80 % find the lawn within 3 cm of the plan,
   the log says so, and from the next load on this map gets only the dip under the paving's middle: nothing is raised,
   and nothing lowered along edges, by a grid that is not CARLA's.
4. What stands there stands on it (`pavements.lift_for`): street furniture, trees and lamps at the pavement's height at
   that spot, a sign's plates with their post, no grass blades, and the houses beside it. Those stood on the scenery's own
   ground, which lies under CARLA's lawn: of New York's 2,625 houses 1,229
   stood over 1 m deep in it, now 36; eindhoven_centre 348 of 4,853, now 73; Chernihiv 1,278 of 2,187, now 802;
   Burlington 1,173 of 2,713, now 904. Houses with no paving beside them stay as they were.

The plan is worked out at a map's first load, on all cores, and kept in `~/.cache/coupled-carla/pavements` until the
map, its options or this code change. On win5090's WSL that first load took 35 s in Chernihiv (20 s without the
paving), 42 s in Burlington (24 s), 95 s in New York (40 s) and 85 s in eindhoven_centre (28 s), a later load of
eindhoven_centre 14 s. Raising the paving, added after these times were taken, makes a first load 4 to 21 s longer:
on lin5080 the plan alone takes 26 s for Burlington, 26 for Chernihiv, 66 for New York and 97 for eindhoven_centre
(22, 21, 50 and 76 before). Later loads take 2 to 4 s for it, nearly all for the raised lawn. In eindhoven_centre a
frame takes 0.1 to 0.4 ms longer (9.3 to 9.9 ms before, a 1600x900 camera, four views). Known gaps: along roads and at
junctions CARLA's lawn still covers 0.1 to 0.4 % of the paving within 8 m of a lane: 17 m2 in Burlington, 13 in
Chernihiv, 289 in New York and 210 in eindhoven_centre (33, 72, 585 and 1,098 before the paving was raised). More than
3 m2 in a square of 5 m it covers in 9 places in New York and 11 in eindhoven_centre, mostly where 4 cm is not enough
or a kerb is in the way (at most 15.4 m2, up to 24 cm high, in New York at CARLA x, y (1505, -620)). Three quarters of
New York's lies under the junctions' sheet: rays hit that, pictures do not show it, so counts by plain rays miss it.
Further, a corner between a street's
pavement and one beyond a cycle path has no kerb piece, so the paving there lies at the street's height (New York,
CARLA x, y (708.7, -390.1)); the paving's outline runs in steps of 1.25 m along a slanted front; and each square is
flat, so where the ground twists, neighbours meet at the middle of an edge but not at its ends: over 4 cm on 0.1 to
0.3 % of the edges' length on the four maps, over 8 cm on 0 to 6 m of 72 to 320 km, at most 13 cm (Burlington, at a
road's end beside a higher one).
Open country keeps its grass. A painted zebra now follows its street's slope, and is raised (at most 0.25 m) over the
neighbouring roads it crosses: CARLA lays it level, so that on a street climbing 2 % one side of it lay 4 cm under the road.

**Every way lies on top of its ground** (2026-12-24, `coupledcarla/pathground.py`; on 18 of the 21 generated maps
measured, part of the cycle paths, bus lanes or footways lay under the ground). The ground squares of the scenery and
CARLA's own terrain were fitted to the lanes cars drive on, and a cycle path beside a street, often lower than it, is a
road of its own without such a lane. The squares now go 0.15 m under every lane that crosses them, and are split into
smaller ones where only a part has to go down by more than 0.3 m; a way more than 4 m below the ground is a tunnel and
stays closed. No grass mat lies on such a lane either. Built maps are put right once before their next trial (scenery
feature `ground_under_ways`), with what stands on a lowered square. The terrain needs a CARLA server built with
[`unreal/patches/OpenDriveGenerator_TerrainUnderPaths.patch`](unreal/patches/OpenDriveGenerator_TerrainUnderPaths.patch);
which also keeps each of the terrain's 2.5 m triangles under every road, path and pavement it spans; without it grass
covers paths that lie lower than the street beside them, and wedges of it cut through some carriageways.
eindhoven_centre (2026-12-13, round 4): 875 sidewalk lanes and pavement roads, about 76,000 m2 of pavement (66 % sized
by the BGT voetpad, 14 % moved pavements on 160 strips, 3 % their kerb extensions, 7 % OSM footways, 6 % OSM sidewalk
tags, 3 % crossing landings, 2 % corners; round 3's BGT check had taken out about 13,800 m2 laid from OSM on parking
bays, verges and carriageway; of the 12.3 km of kerb it vetoes, 3.8 km now has its pavement moved to the walkway
beyond, 7.0 km has the walkway beyond another road of the map (whose own kerb lays it), 1.2 km has no walkway within
30 m; with the crosswalks 10-30 s at load). `map.scenery.pavements`: `auto` (default: CARLA 1.0 only, as walkers fall through CARLA
0.9.16's generated sidewalks), `true`, `false`; a map with `map.sidewalks: true` keeps netconvert's, and a kerb that
already has a sidewalk lane keeps it. Also measured (2026-12-13, round 3): tokyo_shibuya 561 lanes (13 corners, 76,000 m2), lyon 963 (245 corners,
125,000 m2), new_york_midtown 737 (227 corners, 214,000 m2). A junction's carriageway gets none (people cross there). Options in `map.scenery`: `street_props`, `shark_teeth`,
`red_cycle`, `road_wear`, `leaf_litter`, `roof_clutter`, `road_markings`, `grass_blades` (all on), `pavements` (auto). A server without the content spawns
CARLA's props in their place; CARLA 0.9.16 keeps CARLA's props. At night the regional lamps light as themselves:
`tools/ue_lamp_lights.py` makes a street-light blueprint per lamp (`/Game/CoupledCarla/Street/Lights/BP_CC_<...>`,
CARLA's lit lamp BP_StreetLight06_A with our mesh, its spot light moved to our luminaire, a second one on the double
arm, CARLA's lamp glass on our glass), listed in the content pack as `blueprint.cc_nl_lamparm9` and so on; they light
at the register's colour and lumens like CARLA's lamps ([night and rain](#night-and-rain)). On a -nullrhi server all
eight spawn and register as street lights, on at night. A server without these blueprints gets CARLA's lit lamp in
a regional lamp's place, as before. All meshes are procedural (MIT;
`unreal/StreetProps/SOURCES.md`). Ideas from [BeamNG.Earth](https://github.com/TecnaGamer/BeamNG.Earth) (MIT,
TecnaGamer).

**Pavements have kerbs** (2026-12-24, same patch): CARLA draws the pavement of a generated map as a sheet without sides,
15 cm over the road, so from the road or a cycle path beside it one looked under it, onto the grass. Every open edge now
has a kerb face in CARLA's concrete kerb material (no collision, so nothing walks or drives differently).

**Bus shelters stand along the kerb, open to the road** (2026-12-24, `coupledcarla/shelters.py`): CARLA 1.0's
`SM_BusStop` is 0.9.16's turned by 90 degrees, so on every map built for 1.0 the shelters stood across the pavement, one
of them 0.7 m from the middle of a bus lane, where it pushed passing cars aside; on 0.9.16 they stood along the kerb with
their backs to the road. They are turned at build time and once on older maps, and one that would reach over a lane, a cycle path, a building or a post moves to the nearest clear spot;
one that finds no place off the lanes and cycle paths is taken out (9 of about 350 on the 18 maps).
The rule that takes furniture out of driving lanes now holds for bus lanes too (OpenDRIVE says only "restricted" for a
bus lane, a footway and a pedestrian street alike; the map's SUMO net tells them apart).


**Street life (CARLA 1.0, the Netherlands first).** Roads the BGT lists as open paving and OSM roads tagged with
bricks or paving stones get red-brown clay clinkers in herringbone (setts for `sett`/`cobblestone`, any country), as
strips across the carriageway at the stones' real size. Gutters get a dirt band, more on shopping streets, only where the driving lane ends at a kerb
(beside a parking or cycle lane it lay as a dark strip along the white line) and, like every overlay made for asphalt
(cracks, patches, potholes, oil, puddles), never on bricks or setts: `streetlook.stone_paved` knows them from OSM's
`surface` and the BGT's open paving (on Delft's clinkers oil stains read as ragged patches of asphalt). Maps built
before 2026-12-23 lose the misplaced ones before their next trial (feature `wear_by_surface`: 2,464 on DelftCentre,
2,344 on TUeCampus). Flat things on the road (markings, strips, litter, leaves, puddles) have no collision body, so cars on
CARLA's physics do not climb them. They lie on their road's slope since 2026-12-27 (`coupledcarla/onslope.py`, at load, so
built maps need no new build): laid level, a strip of gutter grime on a 2 % street had one end 4 cm in the air, and in
Burlington 2,000 of 5,594 flat things had an edge more than 5 cm over or under the road (New York 470 of 10,557,
Chernihiv 1,111 of 4,756, eindhoven_centre 105 of 8,403). Litter and
gum stains lie around bins, benches, cafes and stations; puddles stand in the gutters only when the road is wet. Dutch
city bikes (step-through and diamond frames, five colours, 12 % subscription bikes with a plain blue front tyre, 18 % city e-bikes
with the battery in the rack (about 4.2 million of the Netherlands' 23 million bikes in 2024), 6 % CARLA 1.0's own
e-bike and road bike; never three of the same model and colour side by side) stand in the bike stands, in rows against facades near shops, cafes, stations and campus
buildings (parallel to the wall, angled with the front wheel to it, or nose-in), and against lamp posts (at most
6,000 per map, half of them in bike parks). OSM's bike parks (`amenity=bicycle_parking`) are filled to their
`capacity` (10 where untagged, at most 150 shown per park) by their context: stations 90 % (NS station bike parks run 80-95 % full on weekdays),
campuses 80 %, shops 60 %, homes 45 %, in pairs of rows of 12 nose to nose along the park's long side, never on a
lane: a bike every 0.70 m, each a few centimetres forward or back as pushed in by hand (CROW, *Fietsparkeren*, 2010,
after the Fietsparkeur requirements: 65 cm centre to centre at one level; only a high/low rack that lifts every other
bike packs them 37.5 cm apart, which ours cannot; until 2026-12-20 a bike every 0.5 m with every other one 0.35 m
forward, whose bars wove into each other), 1.8 m aisles between the pairs;
bike parks no street sees (`bicycle_parking=building`, a Dutch "fietsenstalling", underground, lockers, a negative
`layer`) are left out. No bike stands in a crosswalk (its polygon plus 1.5 m), a door (OSM `entrance` nodes and the
facade point nearest each shop, cafe and station, 1.2 m), a cycle track (`real/cycletracks.json`, 1.4 m either side)
or a lane, and a bike against a facade only where 0.9 m of walkway stays free beside it. No two bikes clip: each is
checked against those already there as five boxes at their heights (wheels, pedals, rack, saddle, bars:
`streetlife.BIKE_PARTS`, which the mesh must stay inside; a bar may reach over a neighbour's wheel, not into its
saddle), nor into a bike stand's hoop (`streetlife.HOOP_PARTS`) or a building (the scenery's footprints and, on a twin,
its own `twin_buildings.json`). A stand's two bikes per hoop face opposite ways, each leaning onto the hoop as close as
its parts allow (moved forward or back where its pedals would meet the next hoop's bike), and nose-in rows stand
0.75 m apart. `tools/parked_bike_audit.py maps/<map>` checks a built map's bikes from the real mesh (touching pairs,
bikes in hoops or walls, rows closer than 65 cm, height steps in a row, the same bike in a row, bikes off the map); on
the three Dutch twins' rebuilds (2026-12-20, snapped) it found, before/after, pairs closer than 65 cm TU/e 1,521/0,
Eindhoven 1,321/15 (at BGT's own hoops, 0.55-0.65 m apart), Amsterdam 42/0; bikes in a hoop 40/2, 191/2, 39/0; bikes
in a wall 149/0, 287/0, 183/1; no two bikes touching on any of them. A CARLA bike in a row stands by its wheels: our bikes'
boxes lie 0.12 m to their lean side of the wheels, so it moves by that (`streetlife.wheel_shift`). Bikes stand only on the map's ground: inside its box (3 m in; OSM's bike parks are fetched 0.003 degrees around
it) and within 25-50 m of its other scenery (`streetlife.ground_cover`); before, 627 of the TU/e twin's 5,128 bikes
stood on the bare plain past its edge. The bikes themselves (`tools/street_props.dutch_bike`) stand on their kickstand
(left, the chain guard right) leaning 7 degrees onto it (until 2026-12-20 they leant away from it), with bars 0.60 m
wide (CROW: a touring bike's 50-60 cm), 48-sided tyres and rims, a domed saddle on springs, a rounded chain guard and
round rack tubes, and keep their full mesh to about 20 m
(LODs at screen sizes 0.1 and 0.035; on a server once `tools/ue_street_props.py` imports them again, in a full
editor started with `-ExecutePythonScript`: a `-run=pythonscript` commandlet has no editor subsystems, so props
imported that way have a single LOD). Each country
has a profile (`streetlife.BIKE_PROFILES`): the Netherlands as above; Japan's station areas are no-parking zones (放置禁止区域,
which cities designate under the 1980 bicycle parking law; Shibuya's covers the whole station area), so its bikes
stand in the station bike parks (filled whatever the place's cycling), in front of shops and homes in nose-in rows,
mostly step-through "mamachari" in silver and black, none on lamp posts; elsewhere fewer loose bikes and more sport
and e-bikes (35 % CARLA's e-bike), blue-tyre subscription bikes only where they are rented (Belgium, Germany, Denmark, France, the UK: 1-3 %).
Outside the Netherlands all of it is thinned by the place's cycling: CROWD's bicycles per motor vehicle / a
Dutch city's 0.2 (Spain about 0.1 of the Dutch numbers). CARLA's bikes are spawned under names of their own
(`coupledcarla/data/parked_bike_meshes.json`, sizes measured on the 1.0 server), so the catalogue and the shared bikes
of `gbfs.py` keep their choices; `tools/cook_catalog_dirs.py` cooks them too. Maps built before get all this at their
next trial (`sceneryfeatures.py`: parked_bikes version 7; `real/landuse.json` version 4 adds the bike parks' tags and
the entrances), and the trial's `parked.csv` lists them for `tools/traffic_seen.py`,
which compares moving plus parked bicycles in a camera's view with CROWD's bicycle tracks (which count parked bikes
too). OSM's
advertising columns become Morris columns with posters, and on baked twins each shop and cafe gets a fascia sign with
its trade in Dutch. Options in `map.scenery`: `stone_roads`, `grime`, `parked_bikes`, `shop_signs`. All procedural
(MIT), from OSM and the BGT; nothing from Street View.

**Big screens and vertical shop signs (baked twins).** Places known for big screens on their facades
(`coupledcarla/data/screen_places.json`: the Shibuya scramble crossing, Times Square) get them on the tall walls
around them that face the place and look over open space: up to 6 in Shibuya, 12 at Times Square, 6-18 m wide, in
the upper part of the building; OSM's `advertising=screen` adds mapped ones anywhere. In Japanese twins each named
shop, cafe, bar or restaurant gets a vertical sign (tategaki) on its facade at the floor OSM gives, with a common word
for its kind (居酒屋, ラーメン, カフェ, くすり, ...; at most 800 a map). The screens show slowly scrolling generic
content (colour, shapes, common words) and both glow (an emissive material, readable by day, lit at night). No brand,
logo, name or real advertisement is used. They are items of kind `facade`: `tools/snap_scenery.py` moves them with
the ground of their area (never onto it). Option `map.scenery.screens` (`auto`: on baked twins; `false`: off). The
props come with the street props (`tools/street_props.py`; the Japanese sign faces are rendered with Noto Sans CJK, SIL
OFL, and kept in `unreal/StreetProps/textures`) and are imported by `tools/ue_street_props.py`.

**Generated signage: what is real and what is made up (baked twins, 2026-11-28).** Shop signs and advertising make
a street read as a place, so every twin gets them in its own language and style; but only their positions are real.

| Real (open data, facts) | Generated (`tools/signage_art.py`, MIT) |
|---|---|
| where each shop, cafe, bar and restaurant is, its trade and its floor (OSM) | every shop name on every sign: invented ("De Korenschoof", "麺屋 とりあかり", "Rise & Crumb") |
| the facade it hangs on (the twin's measured buildings) | every advertisement, brand, product, film, show and slogan (HOSHIBA SODA, NOVARELL, ALPENKLAR, ...) |
| mapped advertising columns, poster cases, billboards and screens (OSM `advertising=*`) | what those show: local-language posters and ads, laid out procedurally |
| the places known for big screens and billboards (`data/screen_places.json`: Shibuya, Times Square) | the screens' content (invented ads, slowly scrolling) |
| the kind of signage a place has, its density, sizes and colours (looked at in open street photos) | the typography: open fonts only (Noto Sans / Serif CJK JP, SIL OFL; DejaVu and STIX) |

- **Shibuya and other Japanese twins:** a lit signboard (kanban) over every shopfront, at the shop's floor for upstairs
  shops (a band of signs up the lower floors); multi-tenant vertical signs listing the floors (2F 居酒屋, 3F カラオケ,
  ...) on the corners of blocks with several or upstairs shops; cloth banners (nobori: 営業中, ランチ, 生ビール, ...) and
  lit stand signs on the pavement; wall billboards on the tall walls of dense streets (10 more around the scramble)
  and rooftop billboards on mid-rise blocks; the screens show Japanese ads. The single-word vertical signs stay.
- **The Netherlands, Spain, Switzerland (German), Finland (Finnish over Swedish) and the US:** a fascia board on every
  shop with its trade and an invented name in the local language (a green cross on pharmacies), an A-board at some
  cafes and restaurants, the mapped columns, poster cases and billboards with local posters; Times Square also gets
  24 wall billboards and its screens English ads. European old towns get no wall or roof billboards.
- **Why not real ads.** Real advertisements, brand names, logos and trademarks are not used, also not from openly
  licensed photos (CC BY-SA, Mapillary): the photos' licence covers the photo, not the brands in it, and brand imagery
  in a public repository and in published videos is a legal risk. Open street photos served only as a style
  reference. If licensed ad imagery is supplied later, it can replace the generated set (one texture per item in
  `catalog()`). `tests/test_signage.py` guards against well-known brand names and missing glyphs (the Japanese font
  subsets in `unreal/StreetProps/fonts`, made by `tools/signage_fonts.py`, must cover every character drawn).
- Placement: `coupledcarla/signage.py` (option `map.scenery.signage`: `auto` on baked twins, `true`, `false`); the
  props (254 meshes, their faces drawn at build time, nothing large in git) come with `tools/street_props.py` and
  are imported by `tools/ue_street_props.py`; a server without them keeps the older generic Dutch boards. Rooftop
  billboards are items of kind `roof`, so `tools/snap_scenery.py` stands them on the level's own roofs like the
  rooftop units (Shibuya 2026-11-29: as facade items they kept the record's roof height, 17 m in the roof to 28 m
  above it). A map built before generated signage gets it at its next trial
  ([older scenery](#scenery-on-carla-10-and-on-baked-levels): `map.stale_scenery`).

### Road signs and number plates of the place

Every map shows its own country's road signs and every vehicle its country's number plates (Pavlo, 2026-11-28: "traffic
signs are US. make them local, also same for all videos ... make them spanish").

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

## Night and rain

`coupledcarla/nightlights.py` gives the street lamps the light their city lists, drives cars with the lights the Dutch
rules ask for and sends fewer cyclists out in the rain.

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

### Parked cars

Streets have parked cars (`coupledcarla/parking.py`), placed when the scenery is built (`parked.json`) and filled at
the trial's local hour. Where: OSM parking tags (`parking:left/right/both` with orientation, and the older
`parking:lane:*`), BGT "parkeervlak" strips in the Netherlands and OSM street-side parking areas (their depth gives
parallel, diagonal or perpendicular), else a default share of road sides by road class (residential 0.8,
unclassified 0.5, tertiary 0.4, secondary 0.15 in Europe, the Americas and Oceania; none on primary roads, on sides
with two lanes in one direction, or in Japan), and OSM/BGT car parks as rows of stalls. Never within 5 m of a
junction or crossing, 10 m of signals, 12 m of a bus stop or 5 m of a fire hydrant, nor across a driveway (the
first and last 12 m of each `service=driveway`/untagged service way), beside a bus lane or on a lane. The bus stops are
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

### Where each object comes from (provenance)

Every placement in `scenery.json` carries a provenance tag and its source (`coupledcarla/provenance.py`), so an
analysis can tell measured scenery from invented detail:

| Tag | Meaning | Examples |
|---|---|---|
| measured | geometry measured by an instrument | 3DBAG, PLATEAU, Catastro, BD TOPO and NYC buildings; AHN terrain; aerial-photo ground |
| register | an object recorded at its own position in a public register or map | the city's tree and lamp registers, NDW signs, BGT surfaces, OSM-mapped trees, lamps, benches and signs, shared bikes |
| inferred | position or form derived by rules from mapped or measured data | OSM or Overture footprints with guessed heights, lamps every 32 m along kerbs, trees from the canopy-height map, tree rows, shop signs |
| generated | invented detail with no evidence at its position | trees and bushes filling parks, parked cars and bikes, road wear, leaves, roof clutter |

Each trial writes `provenance.json` beside its log: counts per tag, kind and source, the share of generated
placements within 50 m of the participants at the start, and for a baked twin its layers (terrain, buildings,
facades, ground photo, roads) with their tags.

### Realism pilot: a score per place

`tools/realism_score.py` scores maps against the real world over a frozen set of places
(`experiments/pilot/realism_pilot.yaml`: five places to tune the rules on and three held out): 80 street-level
views per place against real photos (the street-photo comparison and its realism index,
[docs/street_photos.md](docs/street_photos.md)), and nine 200 m squares rendered straight down against the open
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

**The index's scale per place.** The street index puts a place's median spot score between two real photos of
random places (0) and two real photos of the same street (1). Most places have too few panoramas to measure that
scale, so they used Eindhoven's. But some places' photos are harder to match than Eindhoven's: two random Shibuya
photos score 0.220 against each other, two random Eindhoven photos 0.250. On Eindhoven's scale that part counted as
a twin deficit. `score` now moves such a place's zero by its own random photo pairs against Eindhoven's
(`random-pairs`: each street photo against three others of the place, no panoramas needed) and keeps Eindhoven's
span. `score.json` and `table` give this index and, beside it, the one on Eindhoven's unmoved scale as reported up to
round 72, plus the mean view next to the median ([docs/street_photos.md](docs/street_photos.md#what-the-scores-mean)).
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

## Public transport

Buses follow the real lines (`coupledcarla/transit.py`), built with the map:

| Step | Source (free, no key) | What happens |
|---|---|---|
| Lines and stops | OSM route relations (`route=bus/trolleybus/minibus/share_taxi`) via Overpass, clipped to the box | each line's track is laid on the SUMO net (the edge under each track point that runs the line's way; gaps closed by short bus paths); its stop positions, else platforms, become SUMO bus stops |
| Bus-only roads and lanes | OSM `highway=busway`, bus lanes | kept in the map; their OpenDRIVE lanes (`restricted`) are open to buses, taxis and emergency vehicles in SUMO |
| Frequencies | the city's GTFS feed, found in the [Mobility Database](https://mobilitydatabase.org) catalogue by the box (the Dutch national OVapi feed for the Netherlands) | trips of each line entering the box, per hour, for a weekday, a Saturday and a Sunday |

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

**Live buses.** With `simulation.time: now` (or `public_transport.live: true`), the lines whose agency publishes
GTFS-Realtime vehicle positions without a key (the Mobility Database lists 1,606 such feeds; OVapi covers all of
the Netherlands) start with their buses where the real ones are at that moment: on their line when within 40 m of
it, else from the nearest bus road (a bus waiting at the station) along the shortest way onto it. The snapshot is
saved as `sumo/pt_live.json`. Timetabled departures follow. "now" is the local time at the place (its UTC offset
from Open-Meteo), so a trial of Auckland run in Eindhoven gets Auckland's hour. On a Saturday at 13:16 the
Eindhoven box had 11 live buses, 9 of them placed (the other two off the matched lines); Leuven, Auckland and
Sydney publish real-time feeds only with a key.

Trams and trains are left out (CARLA has no tram and the maps have no rails); a line that leaves and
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

**Use it** to set up a study on a street: people crossing in front of a (self-driving) car, driving, or riding along, with
conditions to compare. **Do not use it yet** for [ships](#ships), [drones](#drones), the [digital twins](#the-eindhoven-digital-twin)
or a place without a map; for those, start from one of the files in [`experiments/`](experiments).

**Where it runs.** The page needs no graphics card and no CARLA, so you can prepare an experiment on a laptop (Windows,
Linux or macOS). Running the experiment needs the PC with CARLA ([Quick start](#quick-start)).

### Set it up (once)

1. Install Coupled CARLA: [set up once](docs/make_a_map.md#set-up-once), steps 1 to 3.
2. Open a terminal in the `coupled-carla` folder and switch its Python on, in every new terminal:
   `source .venv/bin/activate` (Windows: `.venv\Scripts\activate`). The commands below assume this.
3. Have a map of your place. `python -m coupledcarla.mapmaker --web` makes one in a few minutes
   ([Make a map of any place](#make-a-map-of-any-place)). It must be a generated map, not a twin.
4. Give it a language model, one of these two:
   - **Your own, free and without a key.** Install [Ollama](https://ollama.com) and get a model that can use tools:
     `ollama pull qwen3.8:27b` (19 GB, for a graphics card with 24 GB; there are smaller ones, which make more
     mistakes).
   - **A company's, with your key.** `python -m coupledcarla.settings --set openai_api_key` asks for the key and keeps
     it in [`secret`](#the-config-and-secret-files); the other names are in the table below. You pay the company for use.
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
| use every map that is [already built](#make-a-map-of-any-place) (not the twins) | build a new map |
| self-driving cars at one speed that may stop for people, with message displays | cars that turn off at a junction or change speed on the way |
| people who cross, walk or stand; participants on foot, driving, or as passengers | place ships, drones, single cyclists or objects |
| surrounding traffic, weather, conditions, repeats and their order | start the simulator, or look at the scene in CARLA |

You can always go on by hand: the saved file is plain YAML ([Experiment files](#experiment-files)).

### Choose a language model

The menu at the top of the page lists the models it can use now and switches between them, also halfway. In the terminal,
`--list` prints them and `--model` picks one, e.g. `--model ollama:qwen3.8:27b` or `--model openai`.

| `--model` | What | What you need |
|---|---|---|
| `ollama` | a model on this computer, with [Ollama](https://ollama.com) | a model that can use tools, better one that also sees pictures. Ollama on another machine: its address as `assistant_ollama` in `config` |
| `local` | any server with the OpenAI chat API: vLLM, LM Studio, llama.cpp | the server with tool calling on; its address as `assistant_server` in `config`, e.g. `http://127.0.0.1:8000/v1` (the usual ports on this computer are tried without it) |
| `claude` | Anthropic | `anthropic_api_key`, and `uv pip install "anthropic>=2.25"` |
| `openai` | OpenAI | `openai_api_key` |
| `gemini` | Google | `gemini_api_key` |
| `mistral` | Mistral | `mistral_api_key` |
| `openrouter` | OpenRouter: many companies' models with one key | `openrouter_api_key` |

Add a name for one model of a service: `openai:gpt-6.2-sol`. Without `--model` it takes `assistant_model` of `config`,
else the first service with a key, else a model on this computer. Tried so far with a real model: Qwen3.8 27B on vLLM.
Ollama and the companies' services have been tested against stand-in servers or not at all (2026-12-27).

### Good to know

- **Check what it tells you.** It can misunderstand you, and it can be wrong about a place: Qwen3.8 27B once called a
  one-way street two-way. The box "The place, from the map" and the same lines in the saved file are written by the program
  itself; trust those over the conversation. Read the list of assumptions too, and do the trial run before you invite
  participants.
- **What it may do.** The language model writes no code and no files. It can only call the 19 actions
  in `assistant.py` (find a street, add a car, set the weather, ...), each of which is checked; positions come from
  the map's own streets, not from the model. The experiment goes through `coupledcarla.validate`, and Save says so when
  an error is left.
- **What is sent.** With a model on this computer nothing leaves it. Otherwise your messages, the scene and its pictures
  go to the service or machine you chose, and its rules on keeping them apply (Anthropic keeps them for 30 days with
  Claude Opus 5.6); the page says at the bottom who gets them. Nothing that participants do is sent; do not type their
  personal data. The page itself listens on this computer only.
- **Cost.** A model of your own costs nothing to ask. For Claude the page shows what the conversation has cost so far;
  the other services show it on your account with them.

| Problem | What to do |
|---|---|
| The page says there is no language model | `python -m coupledcarla.assistant --check`; start Ollama or your model server, or set a key |
| Your place is not found | it has no map yet, or only a twin: make a generated map ([step 3](#set-it-up-once)) and start over |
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

### Busy and scramble crossings

`traffic.walkers.crossings` (`coupledcarla/scramble.py`, `pedsignals.py`; on whenever the crowd is): every
signalised junction near the participants and their routes is a crossing site with a crowd of its own, which waits
at the kerbs while the cars have green and crosses in waves on the walk signal. A scramble junction (OSM
`crossing:scramble=yes`, as at Shibuya; a twin without `map.osm` asks Overpass once and caches
`real/osm_crossings.json`; or a light whose programme has an all-red phase of 15 s or more) is crossed in every
direction at once, both diagonals included.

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
- **Declared signal programmes** (2026-12-05).<a id="declared-signal-programmes"></a> A junction's real stage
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
  [`unreal/patches/WalkerActor_DeadControl.patch`](unreal/patches/WalkerActor_DeadControl.patch) for that reply.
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

#### Camera look per place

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

## Study tools

Tools for running studies with participants, ported from coupled-sim (#80, #88, #92, #94, #130); the example
[`experiments/eindhoven_crossing_study.yaml`](experiments/eindhoven_crossing_study.yaml) uses all of them.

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

## Simulated humans (optional)

Two optional models from Mark Colley's open-source projects put simulated humans into a trial. Both need extra
packages on the host only (best in a separate venv); without them a trial runs as before, with one log line.
[`experiments/eindhoven_myosuite.yaml`](experiments/eindhoven_myosuite.yaml) uses both.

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

## Sound, in-car displays and designed eHMIs

Ported from coupled-sim (#95, #131, #133, #135, #157) into the stations; all off unless an experiment turns them on
([`experiments/eindhoven_station_ux.yaml`](experiments/eindhoven_station_ux.yaml) is a demo).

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

## Birds

Flocks of birds fly over every map in every view (participants, film cameras, drone cameras), on CARLA 1.0 with the
bird meshes ([`birds.py`](coupledcarla/birds.py), [`data/birds.json`](coupledcarla/data/birds.json)). Which birds
fly depends on the place and time:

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

**Other ports.** [`experiments/ports`](experiments/ports) has a bridge experiment (`<port>_bridge.yaml`) for 16 of the 18
[ports worldwide](#ports-worldwide), from Antwerp to Valparaíso. [`shipport.py`](coupledcarla/shipport.py) makes them from a
port's ships experiment and its built map, and checks each start: the ship lies in the map's water, clear of the shore, with
room ahead, and her bot sails on for at least two minutes without touching anything.
[`bridge_starts.json`](experiments/ports/bridge_starts.json) has the numbers, and why Los Angeles and Valletta have none (no
room ahead). Build a port's map first (`python -m coupledcarla.ports --only <port>`). No depths were checked. Only
Busan's was run in CARLA (60 s, 2026-12-26, at 0.4 of real time); replayed without it, no ship of the 16 touched land or
the other ship.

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

```bash
python -m coupledcarla.ports                       # tiles in ~/port-twin/<slug>, experiments, maps
python tools/test_ports.py --duration 40           # smoke test: writes docs/port_tests.md and docs/port_tests.json
```

The smoke test runs a driver trial and a ships trial on every port map; its results are in
[`docs/port_tests.md`](docs/port_tests.md). Shanghai was tested with its roads and ships only: the
OpenStreetMap server did not answer when its scenery was built. The scenery has been built since (2026-12-26), but the smoke
test was not repeated with it. Nor was it repeated after the ships of ten ports got new starts or speeds (2026-12-26): in
the tested files nine ports had a ship that started or ended on land.

## Traffic

- **Driving behaviour** (`coupledcarla/drivers.py`): EIDM (Salles et al. 2020) for cars, buses and bikes (Krauss's
  random dawdling at the 0.02 s step gave bikes a new acceleration 50 times a second: jerk p95 6.8 → 1.0 m/s³);
  planned deceleration 3.4 m/s² for cars (AASHTO), 2.0 for buses (standing passengers), 2.5 for bikes; tau 1.2 s,
  minGap 2 m (Treiber & Kesting); no pushing into junctions (impatience 0). Vehicle sizes are the CARLA bodies'. A
  SUMO collision is logged, not teleported; buses start their line from standstill. `python tools/traffic_check.py`
  measures teleports, collisions, emergency braking, red-light entries, accelerations, jerk, time gaps and speeds per
  vehicle class; `tools/drive_check.py <trial>` measures a CARLA trial (the ego's events, jerk, overlapping vehicles,
  walker contacts, heading jumps). With SUMO driving the autopilot, the ego got stuck 0 times in 8 runs of 150 s
  (before: 3-31 times per run).
- **Stop lines before crosswalks** (`traffic.stop_lines`, default true): vehicles wait before a crosswalk at a
  junction, not on it ([Traffic lights](#traffic-lights)).
- **Cyclists wait on their own road** (`traffic.bike_queues`, default true; `coupledcarla/bikequeue.py`): a bike-only
  road shorter than one bike (under 3 m) that ends at a light left its stop line no room, so SUMO's cyclists waited
  inside the junction before it, in the way of the cyclists crossing it (Eindhoven's junction 134 at Vestdijk:
  0.2 m). Such a road, when only bike lanes lead onto it, gets a bicycle-only stop line (`<stopOffset>`) reaching
  back over the junction before it, in the trial's net. Junctions, lights, programmes, lanes and map.xodr are
  unchanged; the signal heads stay at the light. `tools/traffic_check.py` counts bikes riding through each other and
  bikes standing inside a junction (`fcd.bike_conflicts`).
- **Bike lanes with room for the cyclists** (`traffic.bike_room`, default true; `coupledcarla/bikeroom.py`): SUMO's
  cyclists carry the space a driver leaves beside them (1.58-1.8 m in all), and netconvert's bike lanes and the
  junction lanes between them are 1.0 m wide. SUMO's sublane model let such a cyclist stop at the end of a junction
  lane with nothing in the way, for good, with the cars queueing behind. The trial's net gets 1.85 m for every
  narrower bike-only lane (SUMO's width number only: no line, length, junction or light changes).
- **Green times for the traffic, and traffic the junctions can pass** (`traffic.fit_signals`, default true;
  `coupledcarla/signaltiming.py`): the signal programmes are designed before the demand exists, by lanes, so
  approaches with 400-1,400 cars/h got 5-8 s of green, and the queues filled the city maps within ten minutes. When
  the routes are made, each light's cycle (50-120 s) is shared out again by flow / capacity (stages, ambers,
  all-reds and pedestrian phases stay); then the cars and cyclists that a junction still cannot pass are left out
  (at most 90 % of a signal's or main road's capacity, 60 % of a yielding movement's); buses stay. The capacity of
  a yielding movement is the usual gap formula with gaps fitted to SUMO's own drivers
  (`python tools/yield_capacity.py`). `prepare.log` says how many lights changed and how many cars and cyclists
  went, also on counted streets: there the trial carries less than was counted. Lights of recorded or declared
  programmes, scramble junctions and the lights in step with one keep their timing. Two things made central London
  jam: cars are now counted on the lane that leads their way for the next 200 m (a second lane that ends soon carries
  next to nothing), and a vehicle standing on a road under 15 m between two junctions may move up without room beyond
  the next one (SUMO's `keepClear`; on Trafalgar Square the vehicles on the square waited for each other for good).
- **Teleport after 2.5 cycles**: SUMO's `time-to-teleport` is 120 s or 2.5 x the longest signal cycle of the
  trial's net, on every net (before: on nets with redesigned lights outside the Netherlands), so waiting at a red
  light is not taken for a jam.
- **The two directions of one street** (`crowdpeds.opposites`): netconvert names a road joined from pieces after the
  first piece each direction meets ("5#0" and "-5#3"). Only names that differ by the minus sign alone were taken for
  one street, so most two-way streets counted as two one-way roads with a kerb in the middle, and nobody crossed them
  mid-block. Edges between the same two junctions that lie side by side now count as well.
- **Junctions without internal stops** (`map.internal_junctions`, default false). `tools/junction_check.py` found
  that most SUMO collisions hit a vehicle waiting at an internal junction (a turning vehicle's waiting point inside
  the junction). On junctions rebuilt from OpenDRIVE that point often lies within a neighbouring lane its path does
  not cross. SUMO's vehicles only watch lanes that cross theirs, so they drove into it (NYC: a cyclist waiting to
  turn 1 m from a car lane's centre, hit 7 times in 4 runs). SUMO's net is now built without internal junctions, so
  vehicles wait at the stop line; the OpenDRIVE, lanes and signal programs are unchanged. On the 19 maps (300 s, two
  seeds): collisions 179 → 57, vehicles standing > 5 s inside a junction 1,521 → 845, teleports 189 → 179,
  emergency braking 564 → 582, trip times unchanged. A map built before this change gets the new net with
  `python -m coupledcarla.mapbuild <experiment> --sumo-net` (also rebuilds transit.json).
- **Gaps at give-way lines judged where the paths cross** (`traffic.gap_acceptance`, default true;
  `coupledcarla/gapaccept.py`). Without internal junctions SUMO lets a vehicle at a give-way or stop line go only when
  nobody it must yield to reaches the junction before it has left the *whole* junction, with its leave time taken
  from the mean of its start and curve speeds. On the twins' big junctions a turning lane is 30-45 m long, so a car
  starting at the line asked for ~20 s and a cyclist for 25-30 s: on the TU/e campus (De Zaale x De Lampendriessen) a
  car turning left stood 48 s and a cyclist 45 s through 10-15 s gaps with the junction empty, and the followed car
  of twin_tue_campus stood 14 s behind that cyclist. Now a vehicle that has stood 1 s at such a line is let go when
  everyone it must yield to has passed their conflict area, or reaches it at least SUMO's jmTimegapMinor (1 s) after
  this one has left it. The conflict area comes from the two junction lanes' shapes: a crossing's from entry to exit;
  where both paths lead into the same lane, the point where they meet (one already past it is ahead in the shared
  lane and is simply followed: at the same TU/e junction a cyclist turning right crawled 14 s through the 25 m it
  shares with the left turn and held a left-turning cyclist 36 s, the followed car 14 s behind it). Without shapes SUMO's own
  conflict areas (`getJunctionFoes`) are used, else the whole junction. For a car turning left across one lane from standstill that is
  7.1 s, the Highway Capacity Manual's critical headway for that move. Priorities stay SUMO's; a vehicle let go still
  yields to vehicles in the junction, red lights and walkers.
- **Red lights after a late lane change** (`traffic.red_hold`, default true; `coupledcarla/redhold.py`). SUMO lets a
  vehicle that is past its lane's stop line go on through red. A vehicle that needs another lane for its turn plans
  to the end of the lane it is on, not to the light of the lane it needs. If it changes over past the stop line,
  SUMO treats it as already in the junction. On the TU/e campus (Dominee Theodor Fliednerstraat: a 17.7 m approach,
  stop line 12.1 m back before the crosswalk, right turners entering on the left lane) cars drove into the junction
  10-50 s after their light turned red. Now such a *late* vehicle (past the line on a lane its link does not leave, or
  changed lanes past it) stops at the end of its lane if it can at 3 m/s², and waits there for its light. Vehicles
  that may go on are left alone: one that reached the line on its own lane (a right turner on its own turn lane
  included), one already in the junction, one that cannot stop in time, and emergency vehicles.
  `tools/traffic_check.py` lists every red entry (`red_lights.json`) with its seconds since red, speed and speed mode,
  and every collision with its place (`collisions.json`). It also counts collision incidents: repeated hits on one
  stuck vehicle count once.
- **Animation**: within `simulation.animate_radius_m` (60 m) of a participant, SUMO vehicles move with physics on,
  following their SUMO pose by velocity, so wheels roll and steer and cyclists pedal (+0.1 ms per tick).
  A vehicle that gets physics where CARLA already showed it on its SUMO pose (placed until then, as every vehicle
  farther out is) is set 2 cm above it, no longer 0.15 m: the 0.15 m drop onto the wheels made every bus and car
  bounce as the driver came within 60 m (eindhoven_rush_hour: five standing buses in a row, 2026-12-12), and a vehicle
  placed back onto its pose glides there by at most 1 cm of height per tick. Placed vehicles stand on CARLA's road
  as followed ones do (no longer at SUMO's net height, which steps at junctions: a car hopped 6 cm when the driver
  came near), their height changes by at most 1 cm per tick plus a 15 % grade of their move, and physics starts from
  the pose shown, not the target (a bus moved 0.11 m and rose 0.10 m in a tick). The clip QA reports such drops as `jump`
  (a vehicle rising or sinking over 6 cm in one tick beyond what a 15 % grade explains). A gliding vehicle's height
  also follows that grade (up a steep street a car fell behind at 1 cm a tick and caught up 0.2 m at a time every
  0.5 s, kigali_hills), a height gap of up to 2 m is caught up over half a second instead of in one tick (a scooter
  rose 0.34 m where SUMO's lane height stepped, tokyo_shibuya), and between the 0.1 s checks of CARLA's road the
  road's height above SUMO's is kept rather than the height itself (down an 18° ramp a taxi went in 0.3 m steps),
  asked again at once when SUMO's height moves 0.3 m (its steps at junctions). A vehicle slid back from physics
  turns its pitch and roll at most 4° a tick as well (they snapped 5° -> 16° on a steep junction).
  A placed car that comes to a stop, or stops following with physics, is seated on the road CARLA shows under its wheels
  when that lies 0.02-0.3 m above its lane (`CarlaSimulation.surface_lift`; two roads of a generated map overlapping):
  it stood in the upper road, and physics threw it up 0.11 m as it drove on (eindhoven_rush_hour, 2026-12-25).
  A followed car more than 0.5 m above CARLA's road under its SUMO pose, or rolled over 15°, is climbing a kerb, a
  bank or a parked car: it is placed and slid back like one off its pose (kigali_hills: a car turning beside a steep
  junction climbed its bank, rose 1.2 m, rolled 37° and fell back 1.4 m before the 3 m / 40° limits put it back).
  A SUMO-driven participant whose CARLA spawn lane runs a way no SUMO lane allows (the far side of a one-way street)
  starts on the nearest SUMO lane it may use instead of being left to CARLA's BasicAgent (lyon_night_rain: the
  BasicAgent drove 1.7 m over the kerb for 6 s, past a walker).
  Crossing-crowd walkers moved without physics far from every viewer (`scramble.py`, level of detail) get physics
  back only from rest and at least 0.7 m from every other walker and clear of vehicles; until then they stay moved
  without physics where they are shown, step away from walkers too near them (never into them), and after 2 s
  slide at walking pace, at most 0.35 m, to a clear spot (twin_shibuya: physics switched on inside a queue neighbour
  threw walkers out at 15-23 km/h, one into a standing car; put there in one tick, 30 queued walkers jumped in view).
  Walkers moved without physics turn at most 180 deg/s and keep their heading when barely moving.
- **Pedestrians**: SUMO vehicles brake for every walker in or entering their path, using SUMO's own speeds (CARLA
  reads 0 m/s for a vehicle placed with physics off), comfortably when possible and as an emergency stop otherwise
  (`yielding.py`). Crowd walkers cross at signals only when the cars crossing them have red; OSM scramble crossings get
  an all-pedestrian phase with crowds that wait and cross in waves ([Busy and scramble
  crossings](#busy-and-scramble-crossings)). Tokyo, 2 runs: vehicle-walker contacts 25 → 0.

- **Models.** SUMO's Extended IDM (EIDM) for car following (human-like reaction and drive-off) with
  `tau = 1.2 s`, `minGap = 2 m`, speed factor N(1.0, 0.1); the sublane model (`--lateral-resolution 0.25`)
  for lane changing, which lets cyclists ride at the right edge and cars overtake them.
- **Fleet.** Where an open vehicle register covers the map (`traffic.fleet: auto`, `coupledcarla/fleet.py`),
  the car body types and colours are the register's: the RDW's 9.9 M insured Dutch passenger cars (hatchback
  38%, estate 31%, MPV 22%; grey, black, white, blue) and the NY DMV's Manhattan registrations (SUV 67%, sedan
  22%, 3% yellow cabs), Waka Kotahi's Motor Vehicle Register for New Zealand (Auckland: 1.4 M light vehicles, SUV
  30%, hatchback 31%, utes 8.5%; station wagons split into SUV, MPV and estate by model) and Senatran's monthly
  fleet for São Paulo, Rio and Brasília (car 81%, SUV 8%, pickup 7%; colours of all vehicles). Body types are spread over the CARLA models that look like them; each SUMO car gets a
  colour drawn from the register's shares and the bridge gives it to the CARLA car. A register counts the fleet
  that is registered, not the mix on the street. Elsewhere a weighted mix of compact European-style CARLA models
  with a world colour mix. Dutch city, hybrid and road bikes (`vehicle.gazelle.omafiets`, `vehicle.bh.crossbike`, `vehicle.diamondback.century`) (cyclists at about 5 m/s with
  spread), with many riders on them (see **Many cyclists** below); buses in their line's OSM colour.
- **Demand.** Random trips (`randomTrips.py --validate`) per class and hour, with a fringe factor so traffic
  enters at the edges of the map. Buses run the real lines (see [Public transport](#public-transport)).
- **Measured counts.** Where open traffic counts cover the map (`traffic.counts: auto`, `coupledcarla/counts.py`),
  the cars follow them: each counter is matched to the SUMO edge it counts (position, direction, OSM name or road
  number), its count becomes the flow of the trial's local hour and day type, and SUMO's `routeSampler` picks car
  routes from many random candidates so that the counted edges carry those flows, then tops up to `cars_per_hour`
  with routes that pass no counter. Daily totals are spread over the day with a typical urban profile (after DfT
  TRA0307; within 0.5 percentage points per hour of Montevideo's weekday detectors). Cached in `real/counts.json`;
  `python tools/counts_check.py <experiment>` measures the fit in a SUMO-only run. At 08:00 on a weekday:

  | Map | Counts (source) | Counters matched | Median GEH, random trips -> counts |
  |---|---|---|---|
  | Montevideo | Intendencia video detectors | 19 of 25 | 25.5 -> 2.2 |
  | Burlington, Vermont | VTrans AADT stations | 62 of 101 | 15.0 -> 2.2 |
  | Portland, Oregon | PBOT counts | 149 of 278 | 19.4 -> 3.6 |
  | Auckland | Auckland Transport counts | 452 of 661 | 13.3 -> 4.6 |
  | Lyon | Criter loops | 27 of 34 | 20.4 -> 6.2 |
  | London (Westminster) | DfT AADF by direction | 34 of 42 | 22.7 -> 6.9 |
  | New York (Midtown) | NYC DOT automated counts | 16 of 20 | 38.6 -> 9.6 |

  New York and London stay higher because a trial starts with empty streets and the inner counters fill in its
  first minutes. None open for Eindhoven (NDW's nearest site is 3.6 km away), Leuven (motorway loops only),
  Tokyo, Taipei (live feed only), São Paulo (PDF reports) or Sydney (needs a key).
- **Published figures** (`coupledcarla/data/published_counts.json`, counts.py's `published` source, used where no
  open feed covers the box). Many cities publish their streets' volumes only in documents: council notes,
  zoning-plan and mobility reports, traffic-model tables. The file holds such figures, each with its document, page,
  the value as published and how it was carried to the year (add a city by adding lines, no code). They are matched
  and fitted like counters; the main roads they miss keep their class's typical flow. Eindhoven (2026-12-13): the
  municipality's note on the District-E zoning plan (December 2020) gives the Vestdijktunnel 23,372, the Stationsweg
  10,817 and (derived from its +13 % for 1,702 vehicles) the Vestdijk ~13,100 motor vehicles a day in 2030 from 2017
  counts, Fellenoord 28,010 and the Prof. Dr. Dorgelolaan 17,210 in the BBMA model; back to 2026 at its 1 % a year,
  the Vestdijk carries ~950 cars/h at 17:00 on a weekday, 2.4 times a tertiary road's typical flow (402). Checked and
  not usable without an account or not near: NDW (Dexter needs an account; its open speed feed has no Eindhoven
  sites), Fietstelweek (its download portal is gone), Rijkswaterstaat INWEVA (national roads only; none in the
  centre's box, the A2/N2 is 3 km west), data.eindhoven.nl (no counts).
- **Demand without counts.** `traffic.cars_per_hour: auto` derives the cars per hour from the map: lane-km by road
  class x the median daily flow per lane measured on the counted maps (primary 3,400, secondary and tertiary
  2,600, other 1,000 cars) x the hour's share / the mean trip length, capped at 5,000 cars/h (above that random
  trips jam SUMO's junctions). `auto` is the default everywhere: the config, the map maker, the twin maker and the
  30 city files, scaled by the place's density from CROWD (next). Until 2026-12-26 the map maker and the city files
  wrote one number per size class (900, 2,000 or 3,000 cars an hour over the whole map), which left a small city's
  main avenue without a single car in view (Chernihiv, prospekt Myru). A number in an experiment still wins: the
  studies and the CARLA towns keep theirs, so that their trials stay comparable. On a weekday at
  17:00 (SUMO only, 300 s, 17 maps) the vehicles on the map at once went from 41 to 187 in Chernihiv, 35 to 178 in
  Stellenbosch, 107 to 238 in Cairo and 269 to 655 in Tokyo, at the same mean speed (no jam); maps with open counts
  (New York, London, Lyon, Burlington, Portland, Auckland, Montevideo) hardly change, their counts already set the cars.
  After 10 minutes the 30 cities hold 131 (Mexico City) to 1,039 vehicles (Tokyo) at a mean trip speed of 15-34 km/h,
  with at most 9 teleports a run. The fullest keep filling after that, as more cars come in than their junctions clear:
  at 20 minutes Mumbai went from 504 to 1,025 vehicles and Athens from 389 to 624, with 40 and 16 teleports. A trial of
  the city files lasts 5 minutes; for a long session there, give a number. With `auto` and no counts in reach,
  the main roads carry their class's typical flow (`traffic.class_flows`, `counts.class_flows`): every primary,
  secondary and tertiary edge gets the median daily flow per lane above at the hour's share (x the place's density)
  and SUMO's `routeSampler` routes the cars to match, as on the counted maps; random trips alone spread them evenly
  over every street, so a city centre's arterials looked half empty. A twin's net, built from its OpenDRIVE, has no
  road classes: they come from OSM (Overpass, cached in `real/osm_roads.json`) by position and direction. Eindhoven
  twin at 17:00: 242 main-road edges at ~420 cars/h each, cars on the map at once 285 -> 456.
- **Traffic of the place, from CROWD** (`coupledcarla/crowdtraffic.py`, `traffic.crowd`, data
  `coupledcarla/data/crowd_traffic.json` built by `tools/crowd_traffic.py`). The CROWD dashcam dataset counts the
  unique cars, trucks, buses, motorcycles, bicycles and persons that YOLO tracks in each minute of over 33,000 hours
  of driving footage in about 3,500 localities, by day and by night. Every trial takes from the nearest CROWD
  locality (within 25 km), shrunk towards its country, continent and the world (a locality's tracks plus a few
  minutes at the next level's rate: 5 for bicycles, 10 for persons and buses, 20 for cars and motorcycles, 60 for
  trucks, from leave-one-video-out cross-validation over 76,557 CROWD videos, `tools/crowd_prior_cv.py`; it was 120
  minutes for every class, which predicted held-out footage worse for every class and took Münster's 50 minutes of
  footage, 0.54 bicycles per motor vehicle, down to Germany's level, 0.16; now 0.46):
  - **the mix of the car stream** (`cars_per_hour`: every motor vehicle but the buses): cars, vans and lorries
    (CROWD's "truck" class, 70% vans), motorcycles and scooters in the place's shares, plus 0.4% ambulances,
    police cars and fire engines (`service_share`; COCO has no such class, so this one is not measured);
  - **the cyclists**: `bikes_per_hour: auto` (the default now) is the car stream x CROWD's bicycles per motor
    vehicle of the place (the ratio of tracks is taken as the ratio of flows); open bike counters still win;
  - **random buses** on maps without OSM lines: `buses_per_hour: auto` = the car stream x buses per motor vehicle;
  - **the density**: `cars_per_hour: auto` x (the place's motor vehicles per minute / the median CROWD locality's)
    ^ 0.5, clipped to 0.7-1.4; the hourly profile stays counts.py's (CROWD only tells day from night: the night
    rates apply from 20:00 to 06:00).

  The pedestrians per minute were already CROWD's (`traffic.walkers`, crowdpeds.py). At midday on a weekday (shares
  of the vehicles seen; crowd_traffic.json of crowd-dataset/crowd 354ea3b6, 2026-11-27; `tools/crowd_traffic.py`):

  | Place | CROWD source (footage, segments) | Cars | Trucks/vans | Buses | Motorcycles | Bicycles | Persons/min | Density |
  |---|---|---|---|---|---|---|---|---|
  | Eindhoven (EhvCentre, TU/e) | locality Eindhoven, 171 h, 408 | 71% | 7% | 1.6% | 2.5% | 18.4% | 16.3 | x0.92 |
  | Amsterdam (Dam) | locality Amsterdam, 112 h, 246 | 47% | 6% | 2.3% | 5.9% | 38.3% | 40.4 | x0.90 |
  | Tokyo (Shibuya) | locality Tokyo, 170 h, 347 | 66% | 21% | 6.1% | 2.4% | 5.0% | 24.5 | x0.93 |
  | Salamanca | locality Salamanca, 1 h, 3 (+ Spain, 230 h) | 81% | 8% | 2.8% | 6.5% | 1.7% | 21.4 | x1.02 |
  | Zurich (HB) | locality Zürich, 40 h, 90 | 74% | 10% | 3.5% | 4.5% | 8.4% | 24.3 | x0.90 |
  | Helsinki | locality Helsinki, 197 h, 555 | 83% | 10% | 3.5% | 0.4% | 2.6% | 13.2 | x0.93 |
  | New York (Midtown) | locality New York, 1,902 h, 3,379 | 83% | 12% | 2.5% | 1.0% | 1.9% | 22.4 | x1.19 |
  | Kigali | locality Kigali, 3 h, 5 (+ Rwanda) | 48% | 12% | 2.4% | 33.2% | 3.7% | 74.9 | x1.14 |
  | Chernihiv | locality Chernihiv, 4 h, 27 (+ Ukraine, 460 h) | 80% | 13% | 4.8% | 0.7% | 1.3% | 13.0 | x0.95 |
  | Lyon | locality Lyon, 13 h, 38 | 79% | 10% | 1.9% | 3.0% | 6.0% | 17.7 | x0.97 |
  | London (Westminster) | locality London, 1,181 h, 1,775 | 70% | 13% | 6.1% | 3.8% | 6.7% | 37.4 | x0.94 |
  | Taipei | locality Taipei, 20 h, 49 | 62% | 8% | 3.1% | 25.5% | 2.0% | 23.1 | x1.14 |
  | Ho Chi Minh City | locality Ho Chi Minh City, 75 h, 183 | 27% | 7% | 2.2% | 63.4% | 1.1% | 63.4 | x1.32 |
  | São Paulo | locality Sao Paulo, 250 h, 648 | 79% | 10% | 2.1% | 7.2% | 1.3% | 20.5 | x1.10 |
  | Cairo | locality Cairo, 39 h, 113 | 84% | 10% | 3.7% | 2.6% | 0.2% | 27.3 | x1.40 |
  | Sydney | locality Sydney, 682 h, 1,586 | 83% | 13% | 2.0% | 1.0% | 0.9% | 10.1 | x1.21 |

  **Limits.** A dashcam count is a proxy for flow, not a flow: parked cars and bikes are tracked too (a Dutch
  street's parked bikes count as cyclists), a slow or stuck dashcam sees more of everything, YOLO's "truck" also
  takes vans and pickups and its "motorcycle" scooters and mopeds, and the footage follows main roads and highways
  that a twin's streets are not. Footage of every viewpoint counts, as in CROWD's own tables (Eindhoven's is partly
  filmed from a bicycle on the cycle paths, which sees more cyclists; `--viewpoints 0,1,2` builds a car-dashcam-only
  table: Eindhoven 7% bicycles instead of 18%). So the mix is taken as the visible mix, the density only within
  0.7-1.4 and only where cars_per_hour is `auto`, and the hour's profile is not CROWD's. Rebuild the table after a
  CROWD release with `python tools/crowd_traffic.py --mapping <crowd>/mapping.csv --detections
  <crowd>/analysis_data/detection_counts.csv.gz --crowd-version "..."`.
- **Which vehicles** (`coupledcarla/data/place_vehicles.json`). CROWD says how many cars, trucks and two-wheelers;
  this file says which CARLA models stand in for them, per region (Europe, eastern Europe, Japan, east, south-east
  and south Asia, North America, Africa, Latin America, the world), per country (the taxis of DE, ES, NL, GB, FR,
  CH, FI, RW, VN) and per listed place (Manhattan's yellow cabs, a quarter of its cars; central Tokyo's taxis, a
  fifth): the car body mix where no open register is read (Japan: compact and kei-sized cars and minivans; the US:
  SUVs, pickups, sedans; Africa: SUVs, pickups and minibuses), the taxis and their livery colour, the motorcycles
  and scooters (scooters in Asia and southern Europe, cruisers in the US, commuter bikes for Kigali's moto-taxis), the
  vans, lorries and service vehicles. On CARLA 1.0 every one becomes the closest model that drives there
  (`crowdtraffic.for_server`: the large van, the fire engine, the ambulance, the police car, the four
  motorcycles). A taxi model that is also a private car is its own SUMO type (`<model>#taxi`) and
  gets the livery colour. The demo clips' own cars are chosen to show the range: an electric saloon in Eindhoven, a
  compact crossover in Salamanca, a dark blue Tokyo taxi in Shibuya, a compact hybrid in Eindhoven's rush hour, a yellow
  cab in New York (with service vehicles turned up to 3% to show them), a compact hatchback in Chernihiv, a large SUV in
  Kigali, a small hatchback in Lyon, a full-size and a classic saloon in the CARLA towns. Vehicles are named by kind,
  never by maker (`badges.display_name`; see **No makers' badges** below).
- **No logo liveries** (`coupledcarla/liveries.py`, `data/vehicle_liveries.json`, `traffic.liveries: block`, the
  default; `allow` spawns them, or list blueprint ids to block instead). CARLA paints some models as adverts for
  itself: CARLA 1.0's minibus (`vehicle.fuso.mitsubishi`) carries a large CARLA logo along its left side (seen in
  twin_shibuya and eindhoven_rush_hour, 2026-12-13), and the 1.0 and 0.9 lorries the CarlaCola script, a parody of a
  real drink brand. No real street has them and no brands are shown, so every way a model is chosen (the SUMO
  bridge, `compat.blueprint`'s stand-ins, `crowdtraffic.for_server`'s place mix, the living city's delivery vans)
  skips a listed model for its plain stand-in. That minibus's colour attribute only tints its body (one bodywork texture
  holds the lettering), and CARLA 1.0 has no other bus or lorry, so on 1.0 bus lines run as a plain white passenger
  minibus (the large van with side windows, `vehicle.sprinter.mercedes`, as small-bus services use; the SUMO bus is sized as it) and
  lorries as plain vans. A server without the stand-in keeps the listed model rather than a vehicle of another kind.
  The same list holds the CARLA 1.0 cars whose maker's emblem or name is raised geometry of the body (rings, stars,
  letters: nine of the traffic cars, seen front and rear on the package of 2026-12-22), which the painted-out textures
  below do not reach: `fleet.car_types` gives their share, and their size in SUMO, to the plain compact crossover and
  people carrier. Its `parked` list names the 16 parked-car meshes with one (see [Parked cars](#parked-cars)).
  **Content without the emblems** (2026-12-23): the emblems, letters and model names are out of those meshes, and the
  lorry's script, the minibus's lettering, the steering wheels' emblems and the "CARLA" plates out of the textures
  (next item), but only in a CARLA 1.0 package built since. Blueprint ids and mesh names stay the same, so the server
  has to say which content it has: that package's prop registry holds one extra prop
  (`static.prop.unbranded_vehicles_1`; the file's `clean_in` names it and the models it frees). `run.py` asks a
  running server before the demand is drawn (`liveries.probe`): with the prop the listed cars, the lorry and the
  minibus drive and park again; without it (an older package, 0.9, no server yet) everything stays blocked. A server
  that a trial starts itself is asked once it is up: its parked cars and stand-ins then use the freed models, the
  traffic drawn before keeps the plain ones. After editing a content tree, `python -m tools.content_marker CONTENT_DIR`
  adds the prop (`--check`, `--remove`), so it is cooked with the meshes. A model is named under `clean_in` only when
  a render showed it clean, front and rear.
- **Many cyclists** (`coupledcarla/bikeriders.py`, `data/bike_riders.json`, `traffic.bike_riders: auto`, the default;
  `stock` keeps CARLA's own three; cyc82, 2026-12-23). A CARLA bicycle comes with its rider in one blueprint, and
  CARLA 1.0 has three, so every cyclist was one of three people. CARLA's pedestrians share the riders' skeleton, so
  `tools/ue_bike_riders.py` (in the editor) puts them, in their own clothes, on the three bicycles in the frame
  colours of the parked ones (black, navy, grey, green, red): 53 bicycles with rider (37 city, 9 racing, 7 hybrid), 29
  people, 37 outfits, 13 of the city bicycles with a crate or panniers (a share we chose, not a count). SUMO keeps
  CARLA's three bicycles as its vehicle types, so demand, logs and results do not depend on the content; only the
  blueprint shown changes. A cyclist gets a rider when it first comes into view and keeps it for the trial; the mix of
  the place says who comes (group, woman or man), and of the riders who are that a new cyclist gets the one least like
  those who came in nearby, then the least used (`bikeriders._least_seen`). Riders follow the place's street mix,
  women and men, the season and the outfit cap, as the walkers do (see [Who the pedestrians
  are](#who-the-pedestrians-are)), on every map. Ordinary clothes, no helmets, adults only (CARLA's two children are
  too short for these bicycles).
  - *Repeats.* CARLA has 13 grown-up bodies here, four of them white; the 29 people are those bodies in other clothes, some
    with other hair. So a busy Dutch street does repeat them. On Delft's centre with 75 cyclists (24 seeds), of the pairs
    within 30 m of each other 1.2 % are the same rider, 3.8 % wear the same clothes and 12.9 % are the same body.
  - *Which package.* A CARLA 1.0 package built after 2026-12-23 has them and says so by the prop
    `static.prop.bike_riders_1`. An older package shows CARLA's three riders less the hybrid bicycle's, whose jacket has
    a real organisation's emblem on the back: the city bicycle takes its place, so five in six cyclists are the city
    bicycle's one rider there.
  - *Kinds of bicycle in the Netherlands* (`bikeriders.NL_COUNT`), when an experiment leaves `traffic.bike_types` at its
    default: 5,425 ordinary, 2,814 electric and 235 racing or mountain bicycles of 9,121 counted cyclists. **From a
    search extract, not checked in the report** (Goudappel's 2025 field count of
    [bicycle lights](https://open.overheid.nl/documenten/bf013808-e10d-4540-a05f-0f1577dbf34b/file) for the Dutch
    ministry). The other 647 cyclists are of another or an unknown kind: the hybrid bicycle stands for them, which is a
    choice, not a count. A count of lights is probably made in the dark or at chosen sites, when fewer sporting cyclists
    ride; that is not checked either. Electric bicycles are shown as city bicycles (CARLA has no electric one with a
    rider). Other countries keep `traffic.bike_types`, for want of a count.
  - *Hands on the bars.* CARLA steers the riders' wrists to two points on a skeleton that all its two-wheelers share,
    so the hands hung off the bars. Each bicycle's own mesh now has the two points where its grips are (`grip` in the
    table) and its rider the lean that lets the arms reach them (`lean`: nearly upright on the city bicycle, 26
    degrees on the racing one). The farthest the middle of the curled hand gets from its grip during a ride
    (`tools/rider_check.py`) went from 4.2 to 1.9 cm in the median and from 6.6 to 3.5 cm in the worst case. The
    fingers do not close round the city bicycle's grips: they point along the frame and CARLA's hands curl across it,
    so the palms lie on them.
  - *Far away.* CARLA's coarser versions of the walker meshes draw the jacket with the trousers' material, so clothes
    are only exchanged as whole outfits. The yellow jacket of `0026` and `0034` turns dark brown and orange at about
    15 m and is yellow again at 30 m: riders in it keep the full mesh (`near`), and on foot the two are held on every
    package (`data/walker_holds.json`).
  - *Hair.* The balding man's hair (`0045`, `0046`) faces inwards in CARLA's mesh: one looked through its near side at
    the bare head and saw the far side from within; of `0015` and `0016` the far fringe was missing from behind, and
    the sun put white specks on their hair that flickered as they turned. A package with the riders draws both from
    both sides, the second one rougher (no specks), on foot too. The loose hair of `0018` stays a pale halo round her
    head, so she does not ride and is held on every package.
  - `tools/rider_check.py` films every rider close up from all sides on a running server and measures, on the
    skeletons, how far palms and feet are from grips and pedals.
- **No emblems on clothes** (`data/clothes_marks.json`, `tools/clothes_marks.py`, `tools/ue_clothes_marks.py`; cyc82,
  2026-12-23). Every texture of every walker's clothes in the CARLA 1.0 content was exported and looked at. Marks found:
  a real organisation's emblem on the back of a teal jacket (walker `0017`, the hybrid bicycle's rider), police patches
  much like a real city's (`0020`, `0031`), a maker's name on the insoles of `0022`-`0024`, CARLA's own lettering
  (`0021`, `0045`) and letter C, printed and embossed (`0048`, the city bicycle's rider), stars on shoes, and on two of
  the imported walkers a cartoon figure close to a known game's (`0102`) and a maker's name (`0110`). They are
  painted over in the colour and in the normal, roughness and mask maps, where a logo otherwise stays as an embossed
  shape. Packages from before hold `0017`, `0020`, `0031`, `0048`, `0102` and `0110` (`data/walker_holds.json`); CARLA's
  own lettering still walks there on `0021` and `0045`.
- **No makers' badges** (`coupledcarla/badges.py`, `data/vehicle_badges.json`; Pavlo, 2026-12-20: "no real brands").
  CARLA 1.0's vehicles are modelled on real cars, with their makers' ovals, roundels, stars and lettering in the
  textures: on the grilles, boot lids, wheel caps, steering wheels, tyre sidewalls, police door shields, motorcycle
  fairings and bicycle frames. The table lists every blueprint the clips can spawn (all of
  `blueprint_sizes_1.0.json`) and every parked-car mesh (`parked_cars.json`), 60 in all, with a neutral name
  ("large saloon", "small SUV", "taxi") and each badge found on it: 213 in 48 of them, in 60 textures
  (118 texture assets with their normal and ORM maps), plus one badge material slot; one photo-sourced wheel
  cap also carried a parts shop's watermark, painted out the same way. Raised emblems and letters modelled into the
  mesh are taken out of the mesh itself: `data/mesh_badges.json` lists them for 40 meshes (the van first, Pavlo
  2026-12-21; the lorry, minibus, fire engine, nine cars, the taxi, the police car and 17 parked meshes 2026-12-23) as boxes in
  the mesh's own centimetres. An emblem is nearly always its own loose shell laid on a closed body, so `python -m tools.mesh_badges
  pick` finds the shells that lie wholly in a box, with the count they must have, and `tools/ue_mesh_badges.py`
  (in the editor: `dump`, `check`, `write`) deletes just those triangles in every LOD: no hole opens, and slots, UVs,
  normals, skin weights, collision and glass stay. Only the van's grille is open behind its star and gets a plain disc
  there. A mesh whose counts differ is left alone and named; `shells DUMP VIEW BOX` lists the shells of a new one.
  The shape of a car stays as it is. Each badge is painted out in the CARLA 1.0 content itself, so every map and
  every client sees the plain car: in the base colour and its normal and ORM maps (an embossed badge stays in the normal map otherwise),
  only the marks inside the badge's box are found (its colours clustered, and each patch of one colour that does
  not reach the box's edge is a mark, so the UV islands next to it stay) and inpainted from round them (OpenCV
  Telea; `fill` in the table chooses another way where that shows: `clone` lays a clean piece of the same worn panel
  over a large script, `nearest` keeps the edge of two UV islands sharp, `flat` fills with one tone, `grey` takes the
  maker's blue out of a blank oval); a badge material slot gets the plain chrome next to it. Number plates (the place's, randomised) and
  generic TAXI, POLICE and PARAMEDIC wording stay. Code and captions name vehicles by kind: `badges.display_name(id)`
  (the table's name, else the stand-in's, else the kind from the blueprint's size class); blueprint ids are kept.
  Tools, from the repo's top folder:
  `tools/ue_vehicle_inventory.py` (in the editor: every spawnable vehicle's mesh parts, material slots, materials and
  their textures, exported to PNG), `python -m tools.vehicle_badges check INV_DIR` (a vehicle not in the table is
  UNCHECKED; a part, slot or texture named like a logo, badge or emblem that the table does not account for is
  SUSPECT; a badge still drawn is SLOT, HIDDEN or TEXTURE), `tools/texture_wordmarks.py` (tesseract over the exported
  textures in all eight orientations for makers' names), `blank INV_DIR OUT_DIR` (the painted-out PNGs), `backup`
  (the asset files the fixes change) and `tools/ue_vehicle_badges.py OUT_DIR [--dry-run]` (in the editor: re-imports
  those PNGs over the same textures, keeping their settings, and sets the slots). A new vehicle fails the check until
  it is filmed close up (`tools/vehicle_closeups.py`: front, rear, both sides and three-quarter at 2-3 m in daylight,
  `--detail` adds the grille from 1 m and the rear door from 1.5 m, `--badges` films front and rear from 6 m and 2 m,
  `--cockpit` the steering wheel)
  and listed.
- **No brand in our asset names** (Pavlo, 2026-12-20; 2026-12-22). Our own props are named by what they show, never
  after a company: the Dutch subscription bike with a plain blue front tyre is `SM_CC_NL_Bike_BlueTyre` /
  `SM_CC_NL_BikeMen_BlueTyre`. A rename is listed in `data/asset_renames.json` and done in an editor tree by
  `tools/ue_rename_assets.py check|rename` (full editor, `-ExecutePythonScript`: AssetTools renames, every referencer
  is re-saved, the redirectors are fixed up and deleted; `check` also lists each material slot's textures). Scenery
  files built before get the new names before their next trial (scenery feature `neutral_names`, in place); until
  every package has the new names, a server that refuses one spawns the old name (scenery.json `fallbacks`).
  `tests/test_brand_names.py` fails when one of our catalogue names carries a brand word.
- **No CARLA prop that shows a real brand** (brand80b, 2026-12-22). `tools/ue_prop_textures.py` (editor
  commandlet, `-nullrhi`, no render) exports the textures of the CARLA props our scenery spawns to PNG; looked at in
  RGB, seven show a real brand, maker or organisation and are listed in `coupledcarla/data/branded_props.json` with
  why: the CarlaCola vending machine (a parody of a real drink brand, as the lorries above), the road bike (a real
  maker's name on its crank), the advertising post and `SM_Billboard` (a real university's posters) and
  `SM_Billboard1-3` (a poster naming a real landmark tower). `coupledcarla/brandprops.py` keeps them out:
  `scenery.Catalog` leaves them out, so no OSM feature, shared or parked bike picks one; a scenery.json built before
  gets ours in their place (`instead`) or none, and loses fallbacks to them. Vending machines are our own neutral
  `SM_CC_Any_VendingMachine` (plain-coloured goods behind a dark window, no label) and, for OSM
  `vending=parking_tickets`, `SM_CC_Any_ParkingMeter`; a server without them shows none. Shared and parked CARLA bikes
  are its e-bike only (CARLA 0.9 has none, so it places no shared bikes); poster boxes without our local ads use the
  invented posters of `SM_StreetAD02/03`; our ad columns have no stock fallback. CARLA's assets are not changed. The
  textures checked and kept (Vespa, e-bike, street ads, kiosks, ATM) are in the file's `checked`. Post boxes
  (brand80c): CARLA's `SM_MailBox` (an eagle emblem after a real postal service's) is out too; ours is the plain
  `SM_CC_Any_PostBox` (anthracite, blank plate, no postal colours), none without it. CARLA's bus shelter `SM_BusStop`
  keeps its CARLA logo posters as a known gap: `static.prop.mesh` takes no material at spawn time and we have no
  shelter of our own, and a missing shelter is worse. The cyclist `vehicle.diamondback.century` has the crank's maker
  name and stripe blanked through `data/vehicle_badges.json` (its texture `T_RoadBike_Wheels_d`, shared with
  `SM_RoadBike`). `tests/test_branded_props.py`.
- **Warm-up** (`coupledcarla/warmup.py`, `traffic.warmup_s: auto` = 600 s). SUMO used to start empty: trips entered
  from t = 0 and took minutes to reach the middle of the map, so the first minute of every trial had almost no
  traffic (the Eindhoven drone clip, filmed at 25-45 s: 11 cars and 6 bikes on the whole twin at 30 s, none in
  view). The demand is now made for [0, end + 600 s] and shifted 600 s earlier; a vehicle that would have left
  before t = 0 starts where it would be at t = 0 (the route edge it would have reached at 60% of the limits, a cyclist
  at 4.5 m/s; `departEdge`, a random free place on it), or is left out when it would have arrived. Buses keep their
  timetable. `warmup_s: 0` restores the empty start.
- **Cyclists** (`coupledcarla/cycling.py`, `traffic.cycling`). Bike trips follow the real cycle network: OSM
  bicycle route relations (LCN/RCN/NCN, the Dutch and Belgian knooppunten) and cycle tracks, lanes and cycle
  streets are laid on the SUMO net's bike lanes (cached as `cycling.json`). 70% of bike trips start and end on
  that network, and every cyclist prefers cycle routes and tracks when choosing a route; the rest are random
  trips, so side streets keep their cyclists. Where open bike counters lie in or near the box, `bikes_per_hour` is
  fitted to their typical count for the trial's day type and hour (capped at `max_bikes_per_hour`, 3000: a
  cyclist costs CARLA about 3 ms per tick). Bike edges within 30 m of a shared-bike dock draw three times the trip
  starts and ends (`dock_weight`: Lyon 21 -> 41% of trips starting near a dock, London 18 -> 40%, Taipei 25 -> 48%).

  | Map | Cycle routes matched | Bike-km on cycle routes (random -> cycling) | Counters | Bikes/h at 08:00 weekday |
  |---|---|---|---|---|
  | Eindhoven | 19 (11 knooppunten) | 22% -> 34% | none keyless (NDW needs an account) | 1200 (as set; since 2026-11-28 `auto`: 0.23 per car, ~1,000 on the twin at 17:00) |
  | Lyon | 9 | 11% -> 21% | 6 (Métropole de Lyon) | 3000 (counted 4277, capped) |
  | New York | 14 | 49% -> 70% | 1 (NYC DOT, 8th Ave) | 300, 107 of them entering on 8th Ave |
  | Sydney | 8 | 13% -> 45% | 13 (City of Sydney) | 1503 |
  | Leuven | 9 (5 knooppunten) | 22% -> 27% | 2 nearby (AWV), outside the net | 1200 (as set) |
  | Münster | | 8% planned on cycle routes, 44% on all cycle infrastructure | 10 (Stadt Münster: Promenade 1517/h, Neutor 1081/h, ...) | 3000 at 17:00 (counted 6120, capped; CROWD alone 924) |

- **Cyclists where the driver sees them** (`coupledcarla/bikewindow.py`, `traffic.cycling.window`, on when a
  participant drives). Over the map the bikes are the place's share, but they ride the cycle network everywhere, so
  a driver's few hundred metres can lack them: the Eindhoven twin clip (bikes 20% of the vehicles on the map) had
  no cyclist in its 20 s chase view. Every 2 s the window counts the SUMO vehicles within 40 m of the driver's
  route from 30 m behind to 250 m ahead (or within 150 m of a driver without a planned route) and, when the bikes
  fall short of CROWD's bicycles per motor vehicle times the motor vehicles there, adds SUMO bikes on the bike lanes
  70-250 m ahead, out of every participant's and camera's sight, cycle tracks three times as often as shared lanes,
  each riding to a bike edge 300-1,500 m away; its bikes are taken off again 320 m from everyone (at most 40). A
  lane with no route on from it gets no bike (until 2026-11-29 such a bike rode its lane alone, and SUMO took it off
  at the lane's end: in the TU/e take one vanished at the junction 30 m in front of the car).
- **The real cycle tracks** (`coupledcarla/cycletracks.py`, `map.cycle_tracks: auto`). A twin's net comes from its
  OpenDRIVE, which has the roads but few of the paths beside them (TUeCampus: 3 lanes for bikes only, EhvCentre:
  19), so SUMO's cyclists rode the carriageway. Every SUMO net build now adds OSM's cycle network as bike-only edges:
  highway=cycleway and paths with bicycle=designated (both ways unless oneway), and tracks mapped on their road
  (cycleway[:left|:right|:both]=track) as one-way edges half the road's width + 2.5 m beside it. An end within 14 m
  of a junction whose roads let bikes through is joined to it, so tracks meet the roads at junctions and crossings
  and SUMO's bikes and cars see each other there; netconvert keeps every existing connection of the net (TUeCampus:
  1,096 of 1,096) and guesses the new edges' own. Heights come from the nearest road lane (a track runs beside its
  road), so the bridge draws the bikes on the ground. A two-way track's directions ride 0.6 m either side of its
  centre line, each keeping to the traffic's side (on the one line, oncoming bikes passed 3-9 cm apart, Delft
  2026-12-13). Left out (2026-12-21): tunnels (OSM tunnel=yes and the like; a track's bikes ride at the height of
  the road beside it, so a cycle tunnel came up on the surface), every part inside a baked twin's solid building
  footprints (`twin_buildings.json`, 0.4 m clear: the twin builds Eindhoven station's canopy down to the ground, and
  three bikes rode 2-4 s through it on OSM's Stationsplein cycleway) and every part running on top of a lane the
  OpenDRIVE already has for 6 m or more (SUMO's bikes rode through that lane's cars or oncoming bikes unseen);
  crossings stay. EhvCentre: 14 tunnel ways, 153 m in buildings, 972 m on lanes; TUeCampus: 9, 160 m, 160 m.
  A map-maker twin gets its twin's footprints too (twinmaker copies `<Name>.buildings.json` beside the OpenDRIVE;
  DelftCentre had none, and every check used OSM's `buildings.json`). TUeCampus: 297 tracks, 14.9 km, joined at 41
  junctions; lanes for bikes only 3 -> 484. A net built without them is rebuilt once at the next trial (its build stamp,
  `net_source.json`). The Dutch BGT's cycle paths are surfaces (red asphalt in the scenery), not centre lines, so
  they are not added; OSM maps the Dutch separate cycle paths as their own ways. The bike window and the cycling
  demand (cycling.py's cycle infrastructure) use them like any lane for bikes only.
- **Bikes keep to their bike lanes** (`cycletracks.keep_bikes_on_bike_lanes`, every SUMO net build). A twin's
  OpenDRIVE junctions connect its driving lanes only, so its biking lanes had no way in or out, and the car lanes
  beside them let bikes in too: SUMO's cyclists rode the carriageway next to the red lane (twin_eindhoven, Parklaan,
  2026-12-12). The build now connects each bike lane to every edge its car lanes take bikes to (onto that edge's bike
  lane, else its rightmost lane for bikes) and from every edge that sends bikes onto them, then closes an edge's car
  lanes to bikes where its bike lane goes on to every such edge and every edge feeding bikes onto the car lanes also
  feeds the bike lane; a bike lane that stops keeps its car lanes open. Each step is kept only when the largest
  connected part of the bike graph stays as large. EhvCentre: 76 connections, 29 car lanes on 24 of 645 edges with a
  bike lane closed to bikes, bike routes 568 -> 568 edges. Biking lanes that stopped at a split of the OSM way (the
  Parklaan's ran into the pavement) now run on to the next junction in the twin export (carla-digitaltwins
  `lanegraph._continue_bike_lanes`; EhvCentre 13 -> 6 dead ends, TUeCampus 3 -> 0).
- **Cyclists on their cycle paths** (`coupledcarla/sidepaths.py`, each SUMO net build, after the cycle tracks
  and the bike lanes above). A net made from OpenDRIVE connects driving lanes only, so a separate cycle path stopped at every junction,
  a bike lane inside a road ended where its car lanes went on, and no road led into an OSM cycle track: on Eindhoven
  centre all 621 cycle track edges and 157 OpenDRIVE cycle roads were outside the bike network, and SUMO's cyclists
  rode the carriageway. Each junction now gets the missing bike connections (from a bike-only lane, else the
  rightmost lane bikes may use, into the other edge's; no U-turns, no hairpins between road and path): Eindhoven
  centre's bike network 661 -> 1,289 edges. Then the car lanes of roads OSM tags `bicycle=use_sidepath` or
  `bicycle=no` (the compulsory cycle path beside the road, the Dutch round blue sign) are closed to bikes; the
  OpenDRIVE had lost that (the net from OSM banned bikes on 182 car edges, the net from the OpenDRIVE on none). OSM's
  ways come from the map's `map.osm`, or Overpass for a twin (`real/osm_sidepaths.json`); a car edge matches when its
  middle lane runs along a banned way (within 7 m and 30 degrees) for 60 % of it. An edge is closed only when no bike
  edge drops out of the bike network's largest strongly connected part (where the path beside it does not go
  through, the road stays open), checked once more on the patched net. Eindhoven centre: 235 car lanes on 146 edges
  (7.4 km: Fellenoord, John F. Kennedylaan, Boschdijk, Mathildelaan) closed, 24 edges kept open; the Eindhoven twin:
  bike network 568 -> 1,270 edges, 263 car lanes on 149 edges closed. A net built before is rebuilt once.
  Bus lanes that OSM says bikes share (`cycleway[:side]=share_busway`, the French couloir bus-velo) are opened to
  bikes first, matched by side and direction (the OpenDRIVE's restricted lanes had lost that: Lyon's net from OSM
  let bikes into 79 bus lanes, the one from the OpenDRIVE into none, so SUMO's cyclists rode the car lane beside
  the empty bus lane), then the car lanes beside such a bus lane are closed to bikes, with the same route check
  (Lyon: 64 bus lanes opened, car lanes closed on 49 edges; bikes on car lanes near `lyon_night_rain` 65 % ->
  3 % over five seeds, Münster 93 % -> 34 %, the rest on one-lane streets with no bike lane).
  `tools/traffic_mix_check.py` reports the share of bikes on car lanes near a clip (`bikes_on_car_lanes`).
- **Cyclists both ways on one-way streets** (`coupledcarla/contraflow.py`, each SUMO net build, after the cycle
  tracks). OSM tags a one-way street that cyclists may ride both ways `oneway=yes` + `oneway:bicycle=no` (the Dutch
  "uitgezonderd fietsers" under the no-entry sign, very common in old centres), older data `cycleway=opposite[_lane]`,
  a painted contraflow lane `cycleway:<side>=lane` + `cycleway:<side>:oneway=-1`. A twin's OpenDRIVE has only the
  cars' direction, so SUMO had no way back for bikes there and no cyclist came towards the camera (delft77: Oude
  Delft). Each one-way car edge that runs along such a way in the cars' direction (its middle lane within 6 m and
  30 degrees for 60 % of it; ways from `map.osm` or Overpass, `real/osm_contraflow.json`) and has no bike edge back
  gets one, for bicycles only (`cf_<edge>`): from its end junction to its start, 0.75 m in from the carriageway's
  left edge (the cyclist's right), heights from the road, joined to the same junctions, so bikes and cars see each
  other where they meet there. A way whose contraflow cyclists ride a track or a separately mapped path is left to
  the cycle tracks. Along the street the two edges are tied (`contraflow.json`: car edge, bike edge, carriageway
  width) and a runner hook (`contraflow.Passing`, also in `tools/traffic_check.py`) makes a car meeting an oncoming
  bike keep right and slow to 15 km/h where the free width between them is under 1 m (CROW: 0.85-1 m to pass a
  cyclist at 30 km/h), or stop 6 m before it where it is under 0.3 m, until the bike is past. SUMO's own
  bidirectional edges (sublane model) were tried first and stopped a car and a bike nose to nose for good on 3.0 and
  3.5 m streets, which most of these are. A generated map's net from OSM has these bike edges already (netconvert
  reads the tag): they are paired, not doubled. DelftCentre: 45 bike edges (3.8 km) on 35 of the 46 OSM contraflow
  streets in the box (the other 11 have no car edge in the twin: Oude Delft's middle, Voorstraat's west end, streets
  across the box edge, one two-way in the twin); its bike network grew from 248 to 309 of 597 edges, past half, so
  the cycling demand along the cycle network runs there instead of random bike trips. Eindhoven centre (generated):
  49 of 71 ways have their bike edge back already, 22 are not in the net. Nets built before are rebuilt once at the
  next trial (`net_source.json`).
- **Speed limits and driving style** (`coupledcarla/urbanspeeds.py`, `coupledcarla/speeds.py`). Where OSM gives a
  road no `maxspeed`, netconvert would use its rural defaults (100 km/h on trunk, primary and secondary roads, 80 on
  tertiary: 61 edges of Midtown Manhattan, 218 around Taipei Main Station, 189 in Cairo). The map build gives these
  roads the country's legal urban default instead, in SUMO's net and CARLA's OpenDRIVE alike (`map.urban_speeds:
  auto`; `urban.typ.xml` in the map folder): 50 km/h in NL, BE, FR, NC, AU, NZ and elsewhere, 30 mph in the UK,
  25 mph in US cities, 60 in ZA and EG, 40 in RW, 45 in UY, Brazil and Argentina by road function, Japan 60 and
  Taiwan 50 with 30 on residential streets. Mapped limits stay as tagged; speeds are only lowered. A road a twin's
  OpenDRIVE gives no speed (TwinModel writes one only where OSM tags a `maxspeed`; a Dutch 30 zone is signed at its
  entrances) takes in SUMO's net the highest limit of the tagged roads it meets (`coupledcarla/junctionrules.py`, in
  netsmooth's pass; only lowered, and parking lanes and footways keep theirs): the TU/e campus service road De
  Lampendriessen went from 50 to 30 km/h, 86 roads there, 155 in Eindhoven, 19 in Salamanca, 233 in Shibuya.
  Right-before-left junctions for equal roads are planned there too but off: in SUMO-only runs Salamanca's
  deadlocked (teleports 2 -> 28) and Shibuya's left-before-right crashed SUMO 1.28. Maps built
  before get the same limits per trial through variable speed signs (`traffic.speed_limits: auto`). CARLA's own
  drivers read limits only from speed-limit signals, which netconvert does not write. Where open speed
  measurements cover the map (`traffic.speed_factor: auto`), the cars' speed factor is fitted in SUMO-only runs so
  that simulated spot speeds match them (`tools/speeds_check.py --calibrate`, `data/speed_calibration.json`):
  Portland (PBOT speed counts, factor 0.91, MAPE 36.6 -> 32.7%), Taipei (live detectors, 1.06, 44.2 -> 30.1%),
  Montevideo (video detectors, 0.80, 24.4 -> 13.1% at night; daytime congestion SUMO does not make). Eindhoven's
  NDW floating-car speeds check the default (median simulated / measured 1.01). Elsewhere N(1.0, 0.1) in [0.8, 1.2].
- **Interaction.** The participant's car is mirrored into SUMO each tick (`moveToXY`), so SUMO vehicles brake
  for it, queue behind it and yield to it.
- **Level of detail.** SUMO simulates the whole map; a SUMO vehicle exists in CARLA only within
  `simulation.lod_radius_m` (250 m) of a participant and is removed beyond 280 m. A drone pilot's camera looks far
  beyond that from 50 m up: the ground point its gimbal ray meets (30-220 m ahead, `drones.look_points`) counts as
  a participant too, for SUMO's vehicles, the parked cars and the frame log, and a bot pilot's crowd is planned
  along its flight and where its camera will look (`drones.path_points`).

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

**No crowd in one colour, no logo jacket** (2026-12-23). In the TU/e and Delft clips nearly every cyclist and two in five
walkers wore red. Three causes, all fixed in the data or the draw: a CARLA bicycle brings its rider in its own mesh, and
4 of 6 bikes were the omafiets, whose rider wears walker `0048`'s red jacket with a letter C logo; of the 10 outfits of the
Netherlands' largest group four are red or maroon; and only the still views, not the crowd, followed the season (a red
puffer jacket in June). Now the letter is off the jacket and there are many riders (**Many cyclists** under [Traffic](#traffic)), on a package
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
   avatars (MIT; pinned commit, 942 MB, with `LICENSE.md` and `ATTRIBUTION.md`); attribution: [ATTRIBUTION.md](ATTRIBUTION.md).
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

### Road users of the place: CROWD and the street around the route

How many walkers, cyclists and motor vehicles a trial puts around its participants, and in what mix, comes from the
CROWD dataset ([github.com/crowd-dataset/crowd](https://github.com/crowd-dataset/crowd); data CC BY 4.0), refined by
the land use of the street the route runs on. Please cite CROWD when you use these numbers:

> Alam, M. S., Bazilinska, O., & Bazilinskyy, P. (2026). A global dataset of continuous urban dashcam driving. arXiv
> preprint arXiv:2604.01044. Under review. Available at https://arxiv.org/abs/2604.01044 (doi
> 10.48550/arXiv.2604.01044)

1. **The city.** CROWD counts the unique persons, cars, trucks, buses, motorcycles and bicycles that YOLO tracks in
   each minute of dashcam footage of each locality, by day and night (`tools/crowd_traffic.py` ->
   `data/crowd_traffic.json`; pedestrians' speeds, crossings and jaywalking: `data/crowd_pedestrians.json`). A trial
   takes the nearest locality's rates, shrunk towards its country, continent and the world where footage is short
   (see "Traffic of the place, from CROWD" above).
2. **The street.** CROWD's segments carry no position, so they cannot tell a campus from a ring road in the same
   city. `coupledcarla/landuse.py` therefore looks at OpenStreetMap around the participants' spawns, routes (every
   80 m) and drone flights (Overpass, cached in `maps/<name>/real/landuse.json`) and gives each point a place type,
   first match in this order; the trial takes the most common one (`traffic.local.type` fixes one):

   | Place type | OSM evidence | Walkers | Cyclists | Motor vehicles | Buses | Lorries | Basis |
   |---|---|---|---|---|---|---|---|
   | campus | inside amenity=university/college, landuse=education | x2.5 | x2.5 | x0.3 | x1.0 | x0.5 | [1], [3], [4] |
   | pedestrian_zone | highway=pedestrian (area or 30% of the streets within 150 m), place=square | x3.0 | x1.0 | x0.1 | x0.5 | x0.3 | [2], [4] |
   | station | a railway or metro station within 250 m | x2.5 | x1.5 | x0.9 | x2.0 | x0.6 | [1], [2], [3] |
   | shopping | 150+ shops per km2 within 150 m, or landuse=retail | x2.0 | x1.2 | x0.8 | x1.0 | x1.0 | [1], [2] |
   | industrial | landuse=industrial | x0.3 | x0.5 | x0.9 | x0.3 | x2.5 | assumption |
   | residential | landuse=residential, off main roads | x0.6 | x0.8 | x0.5 | x0.5 | x0.5 | [1] |
   | arterial | within 30 m of a trunk, primary or secondary road | x0.5 | x0.6 | x1.4 | x1.2 | x1.3 | assumption |
   | urban | anything else: CROWD's city mix as it is (its footage is mostly of central streets) | x1 | x1 | x1 | x1 | x1 | reference |

   [1] Ewing & Cervero (2010), Travel and the built environment: a meta-analysis, J. Am. Planning Assoc. 76(3);
   [2] Schneider, Arnold & Ragland (2009), Pilot model for estimating pedestrian intersection crossing volumes,
   TRR 2140; [3] KiM (2023), Fietsfeiten: nieuwe inzichten; [4] CROW (2016), Ontwerpwijzer fietsverkeer. The
   multipliers follow the direction and rough size these sources report; they are not measured for each place, so
   a place's own pedestrian or bike counts (where open: NYC DOT, City of Sydney, the bike counters of cycling.py)
   win. Table: `coupledcarla/data/landuse_mix.json`.
3. **Applied.** Walkers: the crowd's walkers per km of kerb (crowdpeds.py, 14 at the world's CROWD rate x the city's
   rate) x the walkers' multiplier (and its max_count up to twice). Cyclists: the bike window keeps CROWD's bicycles
   per motor vehicle x the cyclists' multiplier around each driver, and at least the bikes per km of
   route that go with the crowd's walkers at CROWD's bicycles per person x the cyclists' multiplier. Motor vehicles:
   the main roads inside a campus or pedestrian zone carry their class flow x the motor multiplier
   (counts.class_flows); SUMO's demand elsewhere is the city's.
4. **Near the camera.** The crowd window plans its walkers along the route from 50 m behind to 300 m ahead. Its near
   field (50 m behind to 120 m ahead, `traffic.walkers.window.near_m`) is filled first: when it holds fewer walkers
   than its kerbs call for at the local density, walkers from farther away (out of every window, then far ahead in
   one) are moved into it, but only to spots where neither a participant nor a film camera sees them (livingcity's
   hidden(): the camera's frustum to 110 m, 45 m around participants), so they walk into the picture from beside or
   behind it or round a corner instead of popping up. Other new walkers appear from 120 m ahead (was 200 m), just
   beyond the picture. The bike window adds its bikes the same way, wherever nobody sees them, from 20 m, on cycle
   tracks first, and fills its own near field first (`traffic.cycling.window.field_m`): bikes on lanes that run along
   the route, placed out of sight beside or behind the camera and routed 250-450 m on along it, so they ride past the
   camera into its picture, as cyclists overtake a car. Half of its other bikes (`oncoming_share`) start ahead on a
   lane running against the route and are routed back to a bike lane 150 m behind the driver (`back_m`), so cyclists
   also come towards the camera and pass it; before 2026-12-12 they all rode random trips, and the Delft canal take
   had 12 bikes in its window and none on its own street in 20 s. The near field gets the same share of oncoming
   bikes where a lane on the driver's own street runs against the route (a contraflow street's bike edge, below):
   they start on the piece of that lane in the field that nobody sees and ride back past the camera (to a lane
   75 m or 40 m behind when nothing lies 150 m behind). In a SUMO-only replay of the Delft canal clip's ride (no
   CARLA) 5 bikes came down Oude Delft towards the cyclist and passed it in 20 s; before, none. Before 2026-11-29 the TU/e clip had its campus crowd 180 m and more ahead of the car.

   Checked without rendering on lin5080 (CARLA 1.0, `-nullrhi`; 40 s of each clip's drive, its chase camera's
   frustum up to 50 m, unique road users per minute; `tools/traffic_seen.py --max-m 50`), against CROWD's persons and
   bicycles per minute of the city x the place type's multipliers (a dashcam's tracks are a rough reference for what
   a camera near the road sees):

   | Clip | Place type (evidence) | Walkers/min: target, before -> after | Cyclists/min: target, before -> after |
   |---|---|---|---|
   | twin_tue_campus | campus (inside the TU/e university area) | 41 (16.3 x 2.5), 12 -> 31.5 | 28 (11.3 x 2.5), 0 -> 7.5 |
   | twin_eindhoven | urban (Kennedylaan and Parklaan are tertiary through streets) | 16 (16.3 x 1), 16.5 -> 18 | 11 (11.3 x 1), 4.5 -> 10.5 |
   | twin_salamanca | pedestrian_zone (2.5 km of pedestrian streets within 150 m) | 64 (21.4 x 3), 12 -> 93 | 1 (1.1 x 1), 0 -> 0 |

   The campus's cyclists stay short of their target near the camera. With the OSM cycle tracks in SUMO's net (above)
   and the bike window's near field, TU/e's bikes ride the tracks beside De Zaale (on the ground: their height within
   0.0 m of the car's, none appearing inside the camera's picture), but a 40 s window still counts 3-7.5 moving cyclists
   a minute within 50 m (28.5 in the whole picture). CROWD's 28 a minute for a Dutch campus counts every tracked bicycle,
   parked ones included (a campus has thousands in its racks); moving bikes alone at that rate past one camera would
   take some 1,700 an hour on one path, a lecture-change peak rather than the hour's mean.

### Smooth traffic and clip QA

SUMO moves each vehicle's front bumper along its lane's centre line, and netconvert's lanes have kinks, junction lanes
drawn as straight chords and sideways jumps where a road widens, so CARLA vehicles copying that pose jerked (83 % of
SUMO vehicles in 19 cities had a moment over 4 m/s²). `map.smooth_net` (netsmooth.py, map.net.xml only) redraws
junction lanes as curves inside the junction, joins each junction lane to the lanes before and after it (where
netconvert had cut a road back, the OpenDRIVE junction lanes ended up to 121 m short of it and SUMO's pose jumped the
gap: on CARLA's lane of the cut-back road), rounds lane corners (≤ 0.5 m), drops sharp lane shifts that have a
straighter alternative, and slows turns and bends to about 3 m/s²; a lane that netconvert ran on past the start of
the lane after its junction is trimmed back to 1 m before it (Hoek van Holland's edge -1323 ended 1.15 m beyond the
0.2 m edge -1350, and SUMO swung a scooter 180° and back there in 0.6 s), and a lane that runs on past its own
edge's end over another road's lane is cut back to that end, with its junction lanes redrawn from there (Eindhoven
centre's -5933 ran on 41.8 m through Kennedyplein over the start of -5662: SUMO's ego, waiting at the light at its
end, stood on the cars queued there, and in CARLA the autopilot car drove into them). Bikes ride at their own top
speed (drivermix's speedFactor 1.5 on the road's limit), so junction lanes that turn slower than 25 km/h give the
bike class a limit of the turn's speed / 1.5 (an edge type with a `<restriction>`): on the TU/e twin a bike took
junction 1202's 4.2 m/s left turn at 5.6 m/s (4.1 m/s² on its 7.5 m radius) and its CARLA bike swung 2.2 m wide
and swerved back at 6.9 m/s²; over two minutes of that trial the bikes' 99th percentile lateral acceleration in
junctions fell from 7.4 to 4.5 m/s² (95th 3.6 -> 2.9). `python -m coupledcarla.mapbuild <experiment>
--sumo-net` rebuilds a net. `simulation.smooth_paths` drives cars and bikes in CARLA along a smoothed copy of their
SUMO path (a bicycle model aiming 0.6 s ahead on the lanes they will take); the participant on the SUMO driver gets
gentler limits (in the Eindhoven rush hour clip its peak lateral acceleration fell from 22.2 to 1.4 m/s²). Buses keep
SUMO's pose, with CARLA's measured 3.18 m width in SUMO. `traffic.driver_mix` gives every SUMO driver their own time
gap, gaps, acceleration and lane-change eagerness, and Dutch bikes e-bike speeds (27 % e-bikes, KiM 2023).
`tools/traffic_check.py` reports a SUMO-only run against targets from the literature; `tools/crowd_validate.py`
compares the crowd's crossings with CROWD's. Demo clips are checked before encoding (`tools/clip_check.py`, also run by
`make_videos.py`, `--force` to override): overlapping bodies, vehicles in buildings, swerves, jumps and pop-ins in
view, SUMO teleports and collisions, camera shake, and camera frames that never came (each repeats the one before
and is logged; over 1 % of the clip or three in a row stop the encode). It leaves out bodies more than 3 m apart in
height (an expressway over the street) and walkers passing a standing vehicle (only touching it counts). The **lens** check blocks a clip in which another road
user comes within 0.5 m of the camera, or within 1 m in front of it where its body fills the picture (a crowd walker
stepping across a pedestrian's eye camera; the rider's own vehicle does not count). Follow cameras steady their target's position and view direction
(`pos_smooth_s`, `turn_smooth_s`). Bicycles may turn tighter than cars (1.7 m radius against 4.5 m), and a body that
starts again at SUMO's pose while SUMO's own vehicle did not jump glides over within 0.8 s (2026-12-23: at a corner of
0.2-0.4 m long edges in Delft bikes left SUMO's path 3 m wide and hopped back in one tick, up to 3.8 m; replayed over the
two clips' SUMO tracks 47 such hops became 2). A SUMO vehicle held back by something in CARLA (a kerb, a pole, another body) is placed with physics off for a
while and slides back onto its SUMO pose (at most 0.2 m and 4° per tick) instead of jumping. Cars and bikes whose trip
starts within `simulation.depart_hide_m` (60 m) of a participant or free camera are left out, so nothing appears out
of nowhere in front of them. The clip QA counts a vehicle as inside a building only where the scenery shows one, holds
a drone's own camera to 0.3° (it turns with the drone), and reports SUMO's collisions without blocking (their visible
part is an overlap, which blocks). Jumps out of view are not checked, but `tools/pose_jump.py <trial> --jumps` lists
every one-tick jump of a SUMO vehicle in `frames.csv` beside SUMO's own track (`sumo/sumo_fcd.xml.gz`, 10 Hz), step by
step, and says whether SUMO moved or only the step into CARLA did. It found a car and three bikes in the Hoek van
Holland replay turned round by 150-170° in one tick just onto a junction lane: crawling at 0.1 m/s, SUMO's front
drifted 0.6 m backwards against its heading and the smoothed body took that for its direction of travel; below 0.5
m/s it no longer does (2026-12-05). A clip cut between cameras (`edit: cut`) is checked one shot at a time, each camera
over the part of the window it is on screen (2026-12-14; checked as one take, every cut was a pop and an exposure step,
a calm shot between moving ones counted as frozen, and the whole window was judged by the first camera). "In view" also
means inside the frame's top and bottom edges where a body's height is known: a camera 18 m up and a few degrees down
does not see the ground under it. The realism guard is applied to every film camera: once CARLA's own street furniture
was switched off, the Hoek van Holland station camera (10 m up) showed 46 % sky, 21 % grass and 17 % road, an empty
world to the guard, and was raised (18 m and a 70° lens; 25 m and 55° for the replay).

**What the renderer does between frames** (`coupledcarla/clipframes.py`, run by `make_videos.py` on the frames it
encodes and by `tools/clip_check.py <clip> --frames [--sheets DIR]`; numpy and Pillow, no CARLA): the logs cannot
show a level of detail or a prop popping in, a texture streaming in sharp, a shadow or lamp flickering, an
auto-exposure jump or a frame the server delivered twice, so the frames are checked too. Each frame is cut into
blocks (40 px of a 1280 px frame) and each block is searched for, coarse to fine, in the two frames before and after
it. A block found in neither frame before but in both after (or the reverse) where the motion around it is smooth
and the block is otherwise calm is a **pop** (an object or detail appearing or vanishing, a car or walker
teleporting, which pops out in one place and in at another); a block whose brightness steps away from both
neighbours the same way while they agree is a one-frame **flicker**, and spikes of alternating sign frame after frame
in one place a **shimmer**; the whole picture's brightness changing by more than about 3.5 % in one frame while the
frames around it change slowly is an **exposure** jump; frames equal to the one before in a moving picture are
**frozen** (blocking as for camera frames that never came: over 1 % of the clip or three in a row; a pop just after
frozen frames is the freeze's). Uncovering the background behind a moving car, a lamp post or tree trunk passing in
front of a facade, near branches and periodic facades find a block on one side only too, so blocks on an occlusion
edge or in places that keep changing are not judged. The limits come from the CARLA 1.0 clips filmed on 2026-12-05
(all pass) and from pops, flicker, shimmer, exposure steps and frozen frames injected into windows of them (18
windows, 9 clips): blocking pops score from 50 (an object of 140 px in a 1080p frame is caught 12-15 times in 18,
one of 80 px is reported 13 times in 18 and blocks 4-5 times), a 10 % darker region for one frame 18/18, shimmer
14-18/18, exposure steps of 6 % and more 18/18, frozen frames 18/18, and nothing blocks in the clean windows except
real repeated frames. `qa.json` holds both reports with frame numbers (log problems too), `work/<clip>/frame_qa/` a
contact sheet per frame problem (frames k-2 .. k+2 with the region outlined, and a zoom of k-1, k, k+1);
`--no-frame-qa` skips it. Small pops (a walker 0.3 m up at 40 m) stay for the log checks. Where a change on screen
is intended, a clip leaves that place out of the pop and flicker checks only: `frame_qa: {ignore_regions: [...]}`
in `clips.yaml`, each a box `[x0, y0, x1, y1]` in fractions of the frame, or `{view: av_passenger, box: [...]}` in
fractions of one station view, placed by the grid layout. The AV's roof eHMI pulsing in its passenger's view
(`crossing_four_views`, `robotaxi_passenger`, `town10_four_views`) is the case it was made for. A view box may add
`t: [t0, t1]` (trial seconds) to be left out only then: the AV's front light bar in the pedestrian's view while it
stands in front of her (`crossing_four_views`). Everything outside the boxes, and exposure and frozen frames
everywhere, are judged as before.

The filmed car itself is checked too (2026-11-29: a clip passed QA with its car 29 m under the road for all 20 s): the
QA fails a clip whose camera's car is underground, never moves, stands still for more than half the window
(`qa: {max_still_share}` per clip) or left its road. The SUMO driver's car waits for its `hold` under its spawn and
SUMO inserts it only where it fits, so the driver clears its insertion spot of SUMO's own vehicles first and, while it
is still pending, a longer stretch, then lets SUMO pick a free place or lane (`coupledcarla/egostart.py`); a camera on
a vehicle starts only once that vehicle is on its road and has moved (the clip then starts up to `film.max_wait_s`
later; `film.json` and the QA use the real start). Chase cameras follow a car's measured velocity (a car the bridge
places reports none: the camera bounced 27 cm every 0.5 s in Salamanca), keep the scenery's trees (trunk and crown
from each mesh's size) off their boom by a smooth dolly in and down, and see walls 0.6 s ahead so the boom pulls in
smoothly. A drone bot turns at most 25°/s (`bot.max_yaw_deg_s`). Every clip has a local time (its `time`, else the
clock time or word in its `when`), and the sun is computed in the place's own time zone. Left-hand twins (OpenDRIVE
`rule="LHT"`) get a SUMO net built with `--lefthand`: netconvert reads OpenDRIVE as right-hand traffic otherwise, and
SUMO's cars drove on the right in Shibuya. A trial's clean-up runs while the server is still synchronous (actors
destroyed in one batch): an asynchronous server answers one call per rendered frame, and the busy Shibuya twin hung
16 minutes after the trial.

**Near misses between road users** (`clipcheck.interactions`, QA check `conflict`, `tools/interaction_check.py` over
trial logs, `tools/sumo_conflicts.py` over a SUMO-only run): a car, bus or bike passing another road user with less
body clearance than the pair's limit (car-bike 0.5 m, car-walker 0.4 m, car-car 0.3 m, less past one standing) at a
relative speed over 2.5 m/s, or on a collision course (the bodies moved on at their velocities touch within 0.7 s);
queues, slow passing, traffic meeting in its own lanes and road users on different levels are not conflicts.
Velocities come from positions 0.2 s apart (a walker's animation moves it in small jumps that read as 20 km/h from one
tick to the next). The QA
fails a clip with one in view, and its body checks now know CARLA 1.0's vehicle sizes. The first case: in the TU/e
clip a car merged past a cyclist at 30 km/h with 0.2 m to spare. SUMO's sublane model lets a car pass a bike, or
merge beside it at a junction, whenever the two bodies fit in the lane (minGapLat changes nothing there), so a SUMO
bike is now 0.5 m wider on each side than its body (`drivers.BIKE_SIDE_M`): cars stay behind a cyclist in a lane they
share unless there is room for that space. SUMO-only, 120 s: car-bike near misses 143 -> 4 on the TU/e net, 133 -> 15
in Eindhoven, 31 -> 7 in Shibuya.

**The filmed car's own checks** (`clipcheck.ego_problems`). "Underground" compares the car with the road users around
it, but never with drones or birds. In crossing_four_views, av1 and the pilot's drone 26.6 m up were the only two
actors within 40 m, and the median of the two put the driver "22 m below the road". A car standing within 60 m of a red
or amber light (frames' `next_tl_state`) is waiting, not stranded, so "stands still" and "never moves" leave it out.
`tools/behaviour_audit.py --clip NAME --trial DIR` audits a clip's behaviour from its trial logs without a server:
the clip QA plus walkers stuck, overlapping or walking on the road outside crossings, walkers below the surface,
bouncing vehicles, and vehicles stranded behind walkers.

### The clip critic: a viewer's eye before a person looks

The checks above read logs and compare frames. None of them sees what a viewer sees at once: a CARLA plate, a
maker's badge, a hole in the road with a second ground under it, a street with no markings, a pedestrian walking
lower than the road. Those were found by a person watching each published clip. The clip critic
(`tools/clip_critic.py`, `coupledcarla/clipcritic.py`) looks first, so that a person's time goes to what a model
cannot judge.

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

### The view check: see a change without building a package

A packaged build of the CARLA 1.0 tree takes about four hours, so a round of changes that is judged on a package gets
one look a day. Most changes do not need one: run-time Python needs nothing rebuilt, and a re-baked level or new
content can be looked at on the editor build itself, started as a server (`UnrealEditor <project> <Level> -game
-RenderOffScreen`). The view check (`tools/view_check.py`, `coupledcarla/viewcheck.py`) makes that one command: the
same fixed street views of a twin every time (`coupledcarla/data/fixed_views.json`: 58 spots in nine twins, each as a
view from behind a car in the lane, a pedestrian's view from the kerb and, where marked, a view from above), rendered
before and after a change, and a page of the pairs that differ.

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

### The job queue: one line for a machine

Bakes, stills and films are long jobs on machines that several people and several Claude sessions share. `tools/jobq.py`
(one file, standard library, Python 3.9+) is a queue per machine in `~/jobq`: one runner in tmux takes the jobs in
order and runs each under the machine's own lock script, so it also waits for jobs that do not use the queue.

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

## Traffic lights

SUMO runs the signal programs (`simulation.tls_manager: sumo`). CARLA's own traffic-light actors are unusable
in a world built from OpenDRIVE: they have no OpenDRIVE id, so they cannot be linked to SUMO, and
`set_state()` does not change them (they stay red). SUMO is therefore the only source of truth:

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
  flashing-walk stage ([declared signal programmes](#declared-signal-programmes)), else the standing one. The region's head (NL, UK, JP, US),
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

## Experiments without CARLA

Three tools run the trials' traffic in SUMO alone, so they need no graphics card. Each explains its rules, its
assumptions and its limits at the top of the file.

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

# how many cars a yielding road passes in SUMO (the gaps in signaltiming.py are fitted to it)
python tools/yield_capacity.py
```

The conflicts are counted in simulated traffic. For 28 cities with an hour of footage or more, what virtual dashcams
see follows the real order of the cities for pedestrians, bicycles and motorcycles, but not for motor vehicles, so
differences in motor traffic between the simulated cities are not those of the real ones.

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

## coupled-sim features in Coupled CARLA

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

## Known limits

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

## Project layout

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

## Support Coupled CARLA

Coupled CARLA is free and stays free. If it is useful to you and you would like to give something back, you can
[sponsor it on GitHub](https://github.com/sponsors/bazilinskyy) (monthly or once) or
[buy me a coffee on Ko-fi](https://ko-fi.com/bazilinskyy). Bug reports, ideas, new cities and pull requests help
just as much; how to report bugs, propose features and run the tests: [CONTRIBUTING.md](CONTRIBUTING.md). If you use it in research, please cite it (the "Cite this repository" button on GitHub, from
[`CITATION.cff`](CITATION.cff)).

## Credits, data and licences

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
