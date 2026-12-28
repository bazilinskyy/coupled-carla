"""Experiment configuration: a YAML file merged over the defaults below."""
import copy
from pathlib import Path

import yaml

DEFAULTS = {
    "name": "experiment",
    "map": {
        "name": None,                # folder under maps/; defaults to the experiment name
        "bbox": None,                # [south, west, north, east] in degrees
        "road_types": ["motorway", "motorway_link", "trunk", "trunk_link", "primary", "primary_link",
                       "secondary", "secondary_link", "tertiary", "tertiary_link", "unclassified",
                       "residential", "living_street", "busway"],   # busway: bus-only roads (restricted lanes)
        "cycleways": True,           # keep highway=cycleway (SUMO cyclists ride them)
        "sidewalks": False,          # guessed sidewalks in the OpenDRIVE (CARLA walkers, traffic.walkers); the
                                     # SUMO net never has them (SUMO crashes on moveToXY with sidewalks)
        "trim_dead_ends": True,      # drop dead-end chains and keep the largest strongly connected road graph
        "lefthand": False,           # left-hand traffic (UK, Japan, Australia, ...)
        "internal_junctions": False,  # SUMO's net with netconvert's internal junctions (turning vehicles wait inside
                                     # the junction); off: they wait at the stop line, as the waiting points of the
                                     # re-made junctions lay in other lanes (mapbuild.NO_INTERNAL_JUNCTIONS)
        "smooth_net": True,          # SUMO's net without sideways jumps and kinks: sharp lane shifts in junctions
                                     # dropped or slowed, junction lanes redrawn as smooth curves, lane corners
                                     # rounded (<= 0.5 m), turns and bends slowed to ~3 m/s^2 (netsmooth.py)
        "drop_uturns": False,        # with smooth_net: no U-turns on the spot away from dead ends (more teleports
                                     # where routes need them: netsmooth.turnarounds)
        "buildings": True,           # also fetch building footprints (trial viewer, figures)
        "elevation": True,           # real terrain heights on the roads (AHN in NL, AWS Terrain Tiles elsewhere)
        "elevation_floor_m": None,   # terrain below this (m) is raised to it (assumed): ports, where the terrain
                                     # tiles carry the sea's coarse bed onto the quays (experiments/ports.yaml)
        "overture": True,            # Overture Maps buildings (needs duckdb), else OSM
        "national_buildings": True,  # measured heights: 3DBAG (NL), IGN BD TOPO (FR), NYC Open Data, PLATEAU (JP)
        "transit": True,             # the real bus lines and stops of OSM, with GTFS frequencies (transit.py)
        "scenery": {                 # CARLA meshes placed from real-world data (coupledcarla/scenery.py)
            "enabled": True, "buildings": True, "trees": True, "furniture": True, "guess_lamps": True, "signs": True,
            "municipal": True,       # city tree and street-light registers (realworld.MUNICIPAL) where they exist
            "tree_registers": False,  # true: re-plant from the full tree registers (treeregisters.py; README)
            "ground": True,
            "building_fronts": True,     # in a dense built-up area the pavement runs from the kerb to the buildings, and
                                         # CARLA's lawn goes under the paving between them (pavements.py); false: off
            "catalog": "auto",       # mesh catalogue (data/meshes_<v>.json): "auto" = the CARLA version in use
                                     # (0.9.16 or 1.0; at run time a scenery built for the other one is rebuilt)
            "bgt": "auto",           # the Dutch BGT (bgt.py): ground surfaces (grass, bricks/tiles, asphalt,
                                     # gravel) and municipal street furniture, for maps in the Netherlands; false: off
            "canopy": True,          # trees without a mapped height: sized by Meta/WRI's 1 m canopy height map
            "canopy_trees": True,    # ... and a tree at each crown of that map with no tree within
            "canopy_tree_gap_m": 6.0,    # this distance (gardens, courtyards: trees no register or OSM lists)
            "ndw_signs": "auto",     # the Dutch national traffic sign register (NDW, ndwsigns.py): every official
                                     # sign at its position, for maps in the Netherlands; false: OSM's signs only
            "ndw_faces": True,       # CARLA 1.0: register signs show their Dutch design (data/nl_sign_faces.json,
                                     # meshes in /Game/CoupledCarla/Signs/NL, cooked into the server); a server
                                     # without them spawns the blank plate; false: blank plates as before
            "parked": True,          # parking stalls at the kerbs (OSM parking tags, BGT parkeervlak, a default by
                                     # road class) and on car parks, with a car each (parking.py -> parked.json)
            "shared": True,          # shared bikes and scooters at their GBFS positions (gbfs.py); a trial at
                                     # simulation.time "now" puts them where they are at its start
            "shared_per_station": 10,    # at most this many bikes shown per dock
            "photo_corrections": False,  # street photos' evidence of lamps, signs and furniture (a list of sources,
                                         # e.g. ["mapillary"]: real/streetphotos/evidence_<source>.json, saved by
                                         # tools/realism_check.py objects) moves and adds them after the scenery is
                                         # built; registers (city lamps, NDW signs) are never moved. Off: unvalidated
            "park_shoulders_m": None,    # [min, max]: OpenDRIVE shoulders this wide count as parking strips (the
                                         # CARLA towns: [2.0, 3.0], their kerb shoulders; highways' are 3.5 m)
            # CARLA 1.0 with the CoupledCarla content (/Game/CoupledCarla/Street, streetlook.py); CARLA's own
            # props where the server lacks it (or on 0.9.16):
            "street_props": "auto",      # the country's lamp posts (NL: by the register's mast type), benches,
                                         # bins, bollards, bike stands (NL, UK, JP); false: CARLA's props
            "shark_teeth": "auto",       # NL: give-way triangles at NDW B6 signs and OSM give-way points
            "red_cycle": "auto",         # NL: red asphalt on the OpenDRIVE's cycle lanes
            "road_wear": "auto",         # cracks, repair patches, potholes (more on roads OSM tags with a bad
                                         # smoothness) and oil spots; a number scales the amount (1 = auto)
            "leaf_litter": "auto",       # leaves under deciduous street trees, shown only in autumn trials
            "roof_clutter": "auto",      # AC units, bulkheads, vents on flat measured roofs: "auto" on baked
                                         # twins (map.carla_level) only; true: also over CARLA's building meshes
            "port_tile": None,           # a port twin tile's folder (tools/port_tile_data.py, out of git): its water
                                         # and land past the map's edge, its dams, buoys, tanks, cranes, container
                                         # stacks and lights (scenery.py, porttile.py); None: none
        },
        "asphalt_surfaces": False,   # generated maps on CARLA 1.0: car lanes in tools/ue_asphalt.py's asphalt by road class (off: too glossy and pale in r77ga, 2026-12-13)
                                     # and country (road_surfaces.py, tools/ue_asphalt.py; false: the server's
                                     # flat RoadMaterial)
        "opendrive": None,           # build the map from this OpenDRIVE file instead of OSM (a baked level's own,
                                     # e.g. a carla-digitaltwins twin); SUMO's net is made from it too
        "standin": False,            # {radius_m: 800}: a quick stand-in world, the OpenDRIVE's roads within that
                                     # distance of the first participant generated in seconds instead of the
                                     # level or the whole map (standin.py)
        "carla_level": None,         # load this CARLA level (by name) instead of generating an OpenDRIVE-only world
        "level_xodr": "stop",        # map.xodr is not the loaded level's own OpenDRIVE (levelxodr.py): "stop" the run,
                                     # or "warn" and run on (scenery, paving, parked cars may stand on other roads)
        "cycle_tracks": "auto",      # OSM's cycle tracks added to SUMO's net as bike-only edges, joined to the roads at
                                     # junctions (coupledcarla/cycletracks.py); false: bikes on the roads' lanes only
        "trams": False,              # tram tracks and lines from open data in SUMO's net (tramnet.py; needs a rebuild
                                     # of the net: mapbuild --sumo-net): auto (OSM's tram routes, else the buses'
                                     # timetable's tram routes) | osm | gtfs
        "stale_net": "rebuild",      # map.net.xml not built from the map's map.xodr (mapbuild.net_status: build stamp,
                                     # else file times): "rebuild" it and transit.json before the trial, "warn", "stop"
        "stale_scenery": "rebuild",  # scenery.json built before one of the code's scenery features (sceneryfeatures.py:
                                     # its "features" stamp, else its contents; e.g. generated signage, 2026-11-28):
                                     # "rebuild" adds them before the trial from an offline rebuild (cached data only),
                                     # keeping snapped heights; "warn" (log and run on), "stop"
        "carla_town": None,          # a CARLA standard map (Town01..Town07, Town10HD, their _Opt variants; on 1.0 the
                                     # _Opt towns, Mine_01): its level, its OpenDRIVE for SUMO (maps/<town>/) and
                                     # per-feature defaults for a town (coupledcarla/towns.py)
        "place": None,               # [lat, lon] whose real weather and sun a map without a real place takes (a
                                     # CARLA town; default: the map's centre, for the towns their geoReference 0, 0)
        "photoreal": False,          # "google": Google's Photorealistic 3D Tiles over a baked level, under its own roads
                                     # (photoreal.py; needs the server's own key and billing, the Cesium plugins and
                                     # `photoreal prepare`); or a mapping of photoreal.DEFAULTS; false: off
        "urban_speeds": "auto",      # "auto": roads without an OSM maxspeed get the country's urban default limit
                                     # (speeds.URBAN_KMH) in the net and OpenDRIVE instead of netconvert's rural
                                     # defaults (100 km/h on primary roads): urban.typ.xml (urbanspeeds.py); false: off
        "lane_width": 3.2,
        "carla": {"vertex_distance": 2.0, "max_road_length": 500.0, "wall_height": 0.0,
                  "additional_width": 0.6, "smooth_junctions": True, "pedestrian_navigation": True,
                  "ground": True},   # a large slab under the roads, so nothing drives off into the void
    },
    "server": {
        "host": "127.0.0.1",         # not "localhost": Windows tries ::1 and CARLA listens on IPv4 only
        "port": 2000,
        "tm_port": 8100,             # 8000 is often taken
        "launch": True,              # start CarlaUE4 ourselves (only when host is this machine)
        "quality": "Epic",
        "offscreen": True,
        "extra_args": [],
        "street_furniture": False,   # CARLA 1.0 scatters its own PCG street furniture (lamps, trees, signs, banners)
                                     # on every world it generates from OpenDRIVE, on top of the scenery's real ones
                                     # and unseen by the cameras' tree checks (a tree filled the Hoek van Holland
                                     # dike shot, 2026-12-06). False: our servers start with
                                     # -ExecCmds="carla.OpenDrive.StreetFurniture 0" (server.furniture_args; baked
                                     # levels are unaffected). Shadab's decision, 2026-12-06
        "lumen": "hit",              # Lumen in the servers we start (multigpu.LUMEN): "hit" = hardware ray tracing
                                     # with hit lighting and no radiance cache (shade in dense twins lit like the
                                     # photos, not black; shade78 2026-12-20), "stock" = the server's own ini
                                     # (our trees and pkg54+ carry the same values there since shade79,
                                     # 2026-12-21; older packages and stock CARLA do not)
        "clouds": "half",            # volumetric clouds in the servers we start (multigpu.CLOUDS): "half" = rebuilt at
                                     # half resolution (1.1-3.6 ms per frame less, the same picture at full size;
                                     # fps82 2026-12-23), "stock" = CARLA's Epic setting, for close-ups of the sky
        "omit_static_actors": False, # True: start our server with -carla-omit-static-actors, which leaves static
                                     # props out of the per-tick world state on a cc-static-snapshot build (needs
                                     # its client wheel, checked: staticactors.py). A server from upstream ue58-dev
                                     # since f5fb36aed (24 Nov 2026) always does that, whatever this says
        "multigpu": {                # CARLA 1.0 multi-GPU (multigpu.py): secondaries render the cameras
            "secondaries": [],       # {name, host, rpc_port (3000, 4000, ...), gpu, launch, roles: [station roles
                                     # whose camera it renders], root, packs, os, extra_args}; []: one server
            "primary_renders": False,    # False: the primary runs with -nullrhi (no GPU, no cameras of its own)
            "secondary_port": None,  # where the primary listens for secondaries (default port + 2)
            "primary_host": None,    # the primary's LAN address, for secondaries on other machines
            "relay": "auto",         # stations relay streams of secondaries on other machines (off: never)
            "placement": True,       # a station retries until its camera is on its role's own secondary
            "wait_s": 180,           # how long the host waits for the secondaries' ports at start-up
        },
    },
    "simulation": {
        "step": 0.02,                # 50 Hz, as coupled-sim's fixed-time log
        "real_time": True,           # sleep so that simulated time follows the wall clock
        "profile": False,            # print ms per tick by part of the loop every 10 s (the trial's in summary.json)
        "weather": "CloudyNoon",     # a carla.WeatherParameters preset name, a dict of its fields, or "real"
        "cloud_scale": 0.6,          # weather "real": CARLA cloudiness per % of cloud cover (0.6: overcast = 60;
                                     # above ~60 CARLA 0.9.16 draws an OpenDRIVE world's sky dark grey to black)
        "clouds": "auto",            # weather "real": CARLA cloudiness from the cloud cover (x cloud_scale), "light":
                                     # from the share of clear-sky sunlight that got through (Open-Meteo direct
                                     # radiation; realworld.sun_beam), the way CARLA 1.0 dims its sun by cloudiness;
                                     # "auto": light on CARLA 1.0, cover on 0.9.x (run.cloud_mode)
        "sun_altitude": None,
        "tls_manager": "sumo",       # who runs the traffic lights: sumo | carla | none
        "traffic_lights": {"style": "head",    # how SUMO's lights show in CARLA (signals.py): "head" (a signal
                                     # head on a kerb pole per approach, CARLA's meshes, the lit lamp drawn) or
                                     # "marker" (a line pole and a big glowing point per lane, as before)
                           "log": False},   # true: every drawn head's state to signal_heads.csv (tools/signal_heads.py)
        "lod_radius_m": 250.0,       # SUMO actors exist in CARLA only within this distance of a participant
        "animate_radius_m": 60.0,    # ... and within this distance move with physics on (bridge/animate.py): wheels
                                     # roll and steer, cyclists pedal; 0: all placed with physics off as before
        "depart_hide_m": 60.0,       # a car or bike whose trip SUMO starts this close to a participant or free camera
                                     # is dropped (it would appear out of nowhere in front of them); 0: off
        "smooth_paths": True,        # SUMO vehicles in CARLA drive a smoothed copy of their SUMO path (lateral
                                     # acceleration and steering rate of a human driver, bridge/animate.py
                                     # PathSmoother): a kink in a SUMO junction lane is a curve, not a swerve
        # city-sized maps (bridge/pipeline.py); all off: SUMO steps with every CARLA tick, as on the other maps
        "sumo_step": None,           # SUMO's step (s), a multiple of step: e.g. 0.1 = SUMO every 5th tick at 0.02 s,
                                     # its vehicles' cars interpolated between (shown 0.1 s late); None: = step
        "sumo_thread": False,        # run each SUMO step in a thread while CARLA ticks (same results either way)
        "sumo_near": False,          # ask SUMO only about vehicles near the participants (context subscriptions)
                                     # and run only the traffic lights within sumo_near_m (None: lod_radius_m + 50)
        "sumo_near_m": None,
        "autopilot": "sumo",         # input autopilot: "sumo" (SUMO drives the car with the traffic's rules,
                                     # sumodriver.py; route: [[lat, lon], ...] or destination: {lat, lon} on the
                                     # participant) or "carla" (CARLA's BasicAgent on random lanes); a participant's
                                     # own autopilot: wins. A bike blueprint rides as a SUMO cyclist (bike lanes and
                                     # routes); the participant's speed_kmh caps its speed
        "traffic_manager": False,    # start CARLA's Traffic Manager (only for CARLA-driven autopilot cars)
        "camera_profile": "Dashcam", # CARLA 1.0: the post-process profile of every camera (exposure; CARLA's
                                     # Content/Carla/Config/PostProcess: Dashcam, AutomotiveHDR, Cinematic, ...;
                                     # "" for the server's default; "auto": the place's profile fitted to its real
                                     # photos, look.place_profile, installed by tools/install_profiles.py).
                                     # CARLA 0.9.x ignores it
        "capture": {                 # cameras whose frames are kept (--frames-every, stations' --frames-every,
                                     # drone observers, tools/scenery_shots.py): coupledcarla/look.py
            "enabled": True,         # 0.9.x: no motion blur, bloom 0.3, no lens flare, a manual exposure from
                                     # the sun's altitude and the cloudiness; false: the cameras as before
            "supersample": 2,        # render at this multiple of the frame size and downscale (Lanczos); 1: off
            "render_hz": 10.0,       # 0.9.x: a camera that keeps a frame every few s still renders this often
                                     # (temporal anti-aliasing needs recent frames; at 1 Hz leaves and paint dither)
            "ev_bias": 0.0,          # added to the exposure (EV; +1 = one stop darker)
            "profile": None,         # CARLA 1.0: post-process profile of these cameras (e.g. "CoupledClean", or
                                     # "CoupledReal" fitted to Eindhoven photos by tools/look_fit.py; both in
                                     # coupledcarla/data/postprocess); None: camera_profile
        },
        "time": None,                # local time at the place, "YYYY-MM-DD HH:MM", "HH:MM" (today) or "now":
                                     # the sun stands where it did; with weather: real, Open-Meteo's weather
        "scenery": {"radius_m": 400.0,   # scenery cells within this distance of participants (0: all at once)
                    "kinds": ["building", "tree", "bush", "lamp", "furniture", "sign", "ground", "water",
                              "shared"],
                    "leaves": "auto",    # deciduous trees by the date of simulation.time (season.py): "auto"
                                         # (leaf dates from latitude; no time: in leaf), "modis" (MODIS MCD12Q2
                                         # dates where plausible), "leaf", "autumn", "bare", or false (in leaf)
                    "bare": "small",     # deciduous trees out of leaf (CARLA has no bare tree): "small" (half
                                         # size), "drop" (left out) or "keep" (in leaf)
                    "lamp_lights": "auto",   # CARLA 1.0: lamps spawned as street lights, which the server lights
                                             # when the sun is at or below the horizon; true: always; false: never
                    "lights_radius_m": 200.0,   # ... only within this distance of a participant (0: all)
                    "lamp_colours": True,       # CARLA 1.0: lit lamps take the colour temperature of their lamp
                                                # (city register or OSM lamp_type; nightlights.py)
                    "lamp_lumen_scale": 1.0},   # ... and its lumens times this (register lamps; the rest keep
                                                # CARLA's 27,000 lm)
        "parked": {"enabled": True,  # parked cars (map.scenery.parked) in the stalls taken at the trial's hour
                   "radius_m": 250.0,     # streamed within this distance of the participants
                   "occupancy": "auto",   # "auto": by zone and local hour (parking.PRESENCE), or a share 0-1
                   "cars": "auto",        # "vehicle": plain cars with the country's number plates in the register's
                                          # colours where the server mounts plates, within 60 m of the routes
                                          # (parking.ACTOR_M; about 20 ms a server tick for 430 of them); "mesh": CARLA's static car meshes
                                          # without a maker's emblem (their plates read "CARLA"); "auto": vehicle in
                                          # a trial that films, else mesh
                   "town_layer": "auto"},  # CARLA towns' own parked cars: "auto" places Coupled CARLA's where the
                                          # map has stalls (unloading an _Opt town's ParkedVehicles layer; a full
                                          # level with cars of its own keeps them); true: the level's only; false: ours
        "town_lights": "auto",       # CARLA towns: street and building lights on at night (LightManager); "on",
                                     # "off", or false (left to the server)
        "headlights": "auto",        # cars' dipped beam and rear lights (nightlights.py, RVV 1990 art. 32/34):
                                     # "auto" at night, in fog under 1 km and rain from 2.5 mm/h (rear fog light
                                     # under 50 m of fog), "on", or "off"
    },
    "traffic": {
        "driver_mix": True,          # every SUMO driver and rider their own time gap, gaps, acceleration, lane
                                     # changing; e-bikes and red-light running cyclists (drivermix.py)
        "cyclist_red_running": "auto",   # a quarter of the cyclists ride on through red when clear: auto = in the
                                     # Netherlands only (SWOV's observations; drivermix.py)
        "seed": 42,
        "gap_acceptance": True,      # vehicles at a give-way or stop line judge their gap where their path crosses
                                     # the others' (gapaccept.py), not over the whole junction as SUMO does without
                                     # internal junctions
        "red_hold": True,            # a vehicle that reaches its light's lane past the stop line (a late lane change)
                                     # still stops for red; SUMO drives it on (redhold.py)
        "stop_lines": True,          # vehicles wait before a crosswalk at a junction, not on it: SUMO stop lines
                                     # (lane stopOffset) before the map's crosswalks (stoplines.py)
        "fit_signals": True,         # green times for the trial's own traffic, and no more cars than its junctions
                                     # can pass (signaltiming.py)
        "bike_room": True,           # SUMO's bike lanes at least as wide as its cyclists with their side space, who
                                     # otherwise stop on a 1 m lane for good (bikeroom.py)
        "bike_queues": True,         # cyclists wait for a light on their own road, not inside the junction before it
                                     # (a bike road under 3 m before the light: its stop line moved back, bikequeue.py)
        "crop_radius_m": "auto",     # SUMO runs only the roads within this distance of the participants' starts,
                                     # the map's demand cut to them (sumocrop.py); "auto": 1500 m on maps of 25 km2
                                     # or more (city twins), else the whole map; 0: always the whole map
        "cars_per_hour": "auto",     # cars entering per hour, or "auto": from the map's lane-km by road class and
                                     # the trial's hour (coupledcarla/counts.py)
        "counts": "auto",            # "auto": fit the cars to open traffic counts where they cover the map
                                     # (NYC DOT, DfT, Lyon, Montevideo, Auckland, Portland, VTrans) with SUMO's
                                     # routeSampler, topped up to cars_per_hour; false: random trips only
        "local": {                   # the place type around the route from OSM (coupledcarla/landuse.py, data/
            "enabled": True,         # landuse_mix.json): campus, pedestrian zone, station, shopping, industrial,
            "type": "auto",          # residential, arterial, urban; its multipliers scale the city's CROWD walkers,
        },                           # bikes and the main roads' cars there; type: a fixed one of the table
        "class_flows": True,         # where no counts reach and cars_per_hour is "auto": the primary, secondary and
                                     # tertiary roads (OSM; Overpass for a twin's net) carry their class's median
                                     # flow per lane at the hour (counts.class_flows), routed with routeSampler
        "bikes_per_hour": "auto",    # bikes entering per hour, or "auto": the car stream x CROWD's bicycles per
                                     # motor vehicle of the place (crowdtraffic.py; 1200 without CROWD); open bike
                                     # counters still set it where they reach (traffic.cycling.counts)
        "buses_per_hour": "auto",    # random bus trips, only on maps without OSM bus lines; "auto": the car stream x
                                     # CROWD's buses per motor vehicle of the place (12 without CROWD)
        "warmup_s": "auto",          # the streets as if SUMO had run this long before t = 0 (warmup.py; "auto":
                                     # 600 s; 0: SUMO starts empty, as before 2026-11-28)
        "crowd": {                   # the place's traffic from the CROWD dashcam dataset (coupledcarla/crowdtraffic.py)
            "enabled": True,         # mix, cyclists and density of the place; false: car_types and the rates only
            "mix": True,             # the car stream: cars, taxis, motorcycles/scooters, vans, lorries in CROWD's
                                     # shares, models per region (data/place_vehicles.json), plus service vehicles
            "density": True,         # cars_per_hour "auto" x (place's motor vehicles per minute / median CROWD
            "density_power": 0.5,    # locality's) ** density_power, clipped to density_range
            "density_range": [0.7, 1.4],
            "prior_min": "auto",     # a locality's rates lean on its country's as if this many minutes of footage;
                                     # auto: per class, cross-validated on CROWD (crowdtraffic.DEFAULTS)
            "van_share": 0.7,        # of CROWD's trucks (COCO's class also takes vans and pickups): vans
            "service_share": 0.004,  # ambulances, police cars, fire engines in the car stream (not in CROWD)
            "bike_flow": 1.0,        # bikes_per_hour auto = car stream x bicycles per motor vehicle x this
            "night": "auto",         # night rates from 20:00 to 06:00 (simulation.time); true / false
        },
        "bus_min_distance_m": 1000,  # ... each at least this long (CARLA towns: 300, they are small)
        "public_transport": {        # the map's real bus lines (map.transit): at their GTFS frequency for the
            "enabled": True,         # trial's local hour (simulation.time, else 08:00 on a weekday), else the OSM
            "dwell_s": 20,           # interval tag, else default_headway_min
            "default_headway_min": 10,
            "live": "auto",          # start with the real buses where they are now (GTFS-Realtime): "auto" when
        },                           # simulation.time is "now", true, or false
        "trams": {                   # with map.trams: the trams of those lines (coupledcarla/trams.py)
            "enabled": True,         # false: tracks in the net, no trams
            "dwell_s": 20,           # at every stop
            "default_headway_min": 10,   # lines with neither a timetable nor OSM's interval tag
            "length_m": 30.0,        # one tram: `sections` stiff parts that bend in curves (our choice, as the sizes)
            "sections": 5,
            "width_m": 2.65,
            "height_m": 3.4,
            "max_speed_kmh": 50.0,
            "priority": False,       # signal priority (trampriority.py): true, or {extend_s: 10, ahead_m: 150, ...}
            "visual": "shapes",      # boxes of the engine's cubes (there is no tram model) | none
            "max_shown": 6,          # trams shown in CARLA at once, the nearest to the participants ...
            "show_m": 300.0,         # ... within this distance
            "yield_to_walkers": True,    # they brake for walkers on the track
            "bell": True,            # they ring at walkers in the way and when they leave a stop
        },
        "cycling": {                 # where and how many cyclists ride (coupledcarla/cycling.py)
            "routes": "auto",        # "auto": bike trips follow the OSM cycle routes (LCN/RCN/NCN, knooppunten) and
                                     # cycle tracks and lanes of the map; false: uniform random trips only
            "counts": "auto",        # "auto": bikes_per_hour from open bike counters in or near the box (Lyon, NYC,
                                     # London, Flanders, Sydney) at the trial's hour and day type; false: as set
            "route_share": 0.7,      # share of bike trips that start and end on the cycle network (the rest: random)
            "od_weight": 10,         # how much more a cycle-route edge draws those trips' ends than a street
            "prefer_route": 0.5,     # cyclists' perceived travel time on a cycle route, relative to the real one
            "prefer_infra": 0.7,     # the same on other cycle tracks and lanes
            "max_bikes_per_hour": 3000,   # cap on the counted demand (a cyclist in CARLA costs ~3 ms per tick)
            "dock_weight": 2.0,      # bike edges within 30 m of a shared-bike dock (GBFS, gbfs.py) draw 1 + this
                                     # times the trip starts and ends; 0: off
            "window": {              # cyclists where a driver sees them (coupledcarla/bikewindow.py): SUMO bikes
                "enabled": "auto",   # added on the cycle tracks ahead whenever the drivers' windows hold fewer than
                "ahead_m": 250.0, "behind_m": 30.0, "band_m": 40.0,    # the place's bikes per motor vehicle
                "radius_m": 150.0, "spawn_min_m": 70.0, "check_s": 2.0,   # (CROWD) x the motor vehicles there; "auto":
                "max_bikes": 40, "drop_m": 320.0, "track_weight": 3.0,   # on when a participant drives
                "near_m": 20.0, "field_m": 120.0, "per_km": "auto",      # the near field filled first, unseen
                "oncoming_share": 0.5, "back_m": 150.0,   # half the far bikes ride against the route, back to a
                "ratio": "auto",                          # lane 150 m behind the driver: they come towards it
            },
            "weather": "auto",       # "auto": fewer cyclists in rain (the hour's and the 3 hours before, from the
                                     # weather or Open-Meteo; Wessel 2020, nightlights.bike_rain_factor); false: off
        },
        "fleet": "auto",             # "auto": car body types and colours from the open vehicle register where
                                     # there is one (fleet.py: RDW for NL, NY DMV for New York, Waka Kotahi
                                     # for New Zealand, Senatran for Brazilian cities); else car_types
        "signals": "auto",           # traffic-light programmes (signalplan.py): "dutch" (a controller per junction,
                                     # matched to the city's list of signalised junctions; CROW 2022 amber, all-red
                                     # from the conflict distances, Nota Verkeerslichten 2024 cycles, vehicle-
                                     # actuated), "real" (recorded phases or a live feed: signal_data; Dutch where
                                     # it has none), "sumo" (netconvert's, one light per OpenDRIVE signal, all in
                                     # step), "auto": real where signal_data is set, dutch in NL, else sumo
        "signal_data": {             # real phase data for "real" (signaldata.py; none is open for Eindhoven: README)
            "log": None,             # phase log: CSV time,controller,signal_group,state (or NDJSON), file or folder
            "groups": None,          # JSON {controller: {signal_group: {from: bearing, turns: "lsr", mode}}}
            "replay": "program",     # "program": each junction's programme of the recorded hour (cycle, splits,
                                     # offset; actuated when the cycles vary); "exact": every state at its time
            "date": None,            # recorded day "YYYY-MM-DD" and hour (0-23.99) to replay; else simulation.time
            "hour": None,
            "live": None,            # a live feed of the same rows: NDJSON file, http(s) stream or tcp://host:port
        },
        "car_following": "EIDM",
        "speed_limits": "auto",      # "auto": roads without an OSM maxspeed (netconvert gives them 80-100 km/h)
                                     # get the country's urban default limit (speeds.py); false: as built
        "speed_factor": "auto",      # cars' desired speed / limit: "auto" = from open speed measurements where they
                                     # cover the map (speeds.py: PBOT Portland, Montevideo, Taipei), else
                                     # normc(1.0,0.1,0.8,1.2); a SUMO distribution string; false: that default
        "car_types": {               # CARLA blueprint -> share of the car fleet
            "vehicle.toyota.prius": 3, "vehicle.volkswagen.t2_2021": 1, "vehicle.audi.a2": 2,
            "vehicle.citroen.c3": 3, "vehicle.mini.cooper_s_2021": 2, "vehicle.nissan.micra": 2,
            "vehicle.seat.leon": 3, "vehicle.bmw.grandtourer": 1, "vehicle.mercedes.coupe_2020": 1,
            "vehicle.tesla.model3": 2, "vehicle.ford.crown": 1, "vehicle.mercedes.sprinter": 1,
        },
        "bike_types": {"vehicle.gazelle.omafiets": 4, "vehicle.bh.crossbike": 1,
                       "vehicle.diamondback.century": 1},     # a blocked one's weight goes to its stand-ins (liveries)
                                     # left as it is, a map in the Netherlands gets the kinds of bicycle counted there
                                     # on a server that has the riders below (bikeriders.NL_COUNT)
        "bike_riders": "auto",       # many riders and frame colours where the server has them (bikeriders.py);
                                     # "stock": CARLA's own three
        "bus_type": "vehicle.mitsubishi.fusorosa",
        "liveries": "block",         # logo-liveried models (CARLA 1.0's CARLA-lettered Fuso bus, the CarlaCola
                                     # lorries: data/vehicle_liveries.json) give way to plain stand-ins (liveries.py);
                                     # "allow": spawn them; or a list of blueprint ids to block instead
        "walkers": {                 # the pedestrian crowd near the participants (coupledcarla/crowdpeds.py)
            "count": 0,              # walkers, or "auto": walkers_per_km x the kerb length within radius_m, scaled by
                                     # CROWD's pedestrians per minute of the place against the world's (and at night)
            "radius_m": 120, "seed": 1,
            "behaviour": "auto",     # "auto": speeds, crossings (how often, where: marked crossing, junction or
                                     # mid-block) and gap acceptance of the map's country from the CROWD dashcam
                                     # dataset; "off": walk up and down beside the roads, never crossing (ai.Crowd)
            "places": "auto",        # walkers start where Overture/OSM places, transit stops and open pedestrian
                                     # counts (NYC DOT, City of Sydney) are; false: evenly along the kerbs
            "walkers_per_km": 14,    # count "auto": walkers per km of kerb at CROWD's world pedestrian rate (was 8:
                                     # the twin clips saw half their CROWD rate; crowdpeds.DEFAULTS says why)
            "max_count": 80,         # cap on count "auto" (30 walkers cost the server ~12 ms per tick)
            "crossings_per_km": 2.0, # crossings per km walked where CROWD's crossing share is the median city's
            "speed_mps": "auto",     # median walking speed, or "auto": the place's CROWD crossing speed
            "jaywalk_share": "auto", # share of crossings mid-block, or "auto": the country's in CROWD
            "off_cycle_paths": True, # the crowd's kerbs keep off the cycle paths (coupledcarla/cyclepaths.py: the
                                     # net's bike-only lanes, the Dutch BGT's fietspaden; walkers cross them only to
                                     # cross the street); false: the kerb 1.5 m past the outer car lane as before
            "looks": {               # who the walkers are (coupledcarla/walkerlooks.py: the place's street mix);
                                     # false: any walker blueprint
                "enabled": True, "place": "auto", "mix": None, "family_same_group": 0.9, "also_weight": 0.25,
                "seed": None,
                "outfit_share_max": 0.12,    # an adult outfit's largest share of the crowd (data/walker_looks.csv
                                             # `outfit`: near-copies count as one); null: no cap
                "colour_share_max": 0.2,     # ... and a striking colour's (red with maroon, yellow, orange)
            },
            "window": {              # the crowd where a driver sees it (coupledcarla/crowdwindow.py): walkers at
                                     # walkers_per_km along the drivers' routes, those left behind reappear ahead
                "enabled": "auto",   # "auto": on when a participant drives (driver, av_passenger); false: planned
                                     # once around the start and along the route, max_count spread over it all
                "ahead_m": 300, "behind_m": 50, "band_m": 50,   # route ahead, around the car, either side of the
                                     # route (no route, e.g. a person at the wheel: radius_m around the car)
                "spawn_band_m": 180, "spawn_min_m": 60,   # new walkers in the window's last 180 m, unseen, >= 60 m
                "check_s": 1.0, "route_max_m": 6000,      # from any participant; kerbs prepared along 6 km of route
                "near_fill": True, "near_m": 120.0,   # the near field (behind_m .. near_m ahead) filled first, unseen
            },
            "perception": {          # how walkers judge gaps at the kerb (coupledcarla/embodiedped.py)
                "model": "off",      # "off": every car's true position and speed (HCM critical gap); "embodied":
                                     # only what each walker has seen, with embodied-human's eyes (saccades),
                                     # peripheral vision and reaction times (needs embodied-human installed)
                "seed": 1,
                "distance_weber": 0.10, "tta_weber": 0.15,   # foveal SD of a seen distance and time to arrival
                "looming_threshold": 0.003,  # rad/s: a car's time to arrival is seen only above this expansion
                "prior_speed_kmh": 30.0,     # speed assumed for a car whose approach is not seen yet
                "prior_sd": 0.2, "max_rel_sd": 0.35, "recheck_s": 1.5, "fixation_s": 0.3, "side_gaze_deg": 85.0, "reach_m": 150.0,
                "log_gaze": True,    # <trial>/crowd_gaze.csv: gaze, believed and true gap of walkers at the kerb
            },
            "ai": {"count": 0,       # CARLA's AI walkers (WalkerAIController) on the level's navigation mesh: CARLA
                   "radius_m": 150,  # towns and baked levels only (towns.NavWalkers); spawned within radius_m of the
                   "speed_mps": 1.35, "run_share": 0.05,   # participants, walking to random destinations,
                   "cross_share": 0.05, "seed": 3},        # crossing at crosswalks (and cross_share elsewhere)
            "crossings": {           # crowds at busy and scramble crossings (coupledcarla/scramble.py, README "Busy
                                     # and scramble crossings"): waiting at the kerbs, crossing in waves on the walk
                "enabled": True,     # signal, stragglers running, kinds of people; needs the crowd (count != 0)
                "scramble": True,    # OSM crossing:scramble=yes junctions get the all-pedestrian phase (Shibuya)
                "busy": True,        # crowds at the other signalised junctions near the participants
                "busy_lights": "auto",   # one light per junction where SUMO's per-signal lights give walkers no time
                "fetch": True,       # a twin (no map.osm) asks Overpass for its crossings once
                "lead_s": 2.0, "walk_s": 35.0, "flash_s": 7.0, "clear_s": 3.0,   # the all-pedestrian phase: all
                "cycle_s": 120.0,    # red, walk, flashing green, clearance (LIVE JAPAN: 40-50 s; every 2 min)
                "coordinate": True,  # the lights next to a scramble junction take its cycle and a green-wave offset
                "max_walkers": 420, "site_max": 360, "busy_site_max": 24,   # walkers (server cost: README)
                "busy_sites": 10, "reach_m": 150.0,  # busy junctions this close to the participants / routes
                "rows": 4,           # rows of waiting walkers behind the kerb
                "tourist_share": "auto", "older_share": 0.10, "bike_share": 0.02, "delivery_share": 0.012,
                "seed": 5,
            },
        },
    },
    "participants": [],
    "remote": {                      # participants with station: remote: in a web browser over the internet (remote.py,
                                     # remotelog.py); every number our choice; a participant's own `remote` overrides
        "input_timeout_s": 0.5,      # input older than this: the keys count as released, a walker stands still
        "car": "brake",              # ... and a car brakes to a stop (brake) or only rolls out (coast)
        "car_decel": 2.0,            # m/s2 of that braking
        "ship_timeout_s": 5.0,       # a ship keeps her last orders this long, then holds her heading (autopilot)
        "ship_engine": "stop",       # ... and ship_stop_after_s later gets this telegraph order (keep: none)
        "ship_stop_after_s": 20.0,
        "instructions": None,        # text on the page before the start, above the role's keys
        "check": {                   # the connection check before joining
            "required": True,        # false: a failed check only warns
            "max_rtt_ms": 150.0, "min_mbps": 3.0, "min_fps": 25.0, "min_width": 1000, "min_height": 560},
        "flag": {                    # remotelog.flags(): which trials to leave out
            "max_input_to_picture_ms": 250.0,    # a second whose median is above this, or with fewer pictures than
            "min_fps": 12.0,                     # this, or lost in part, is a poor one
            "max_poor_share": 0.10,  # more poor seconds than this share of the trial
            "max_lost_s": 2.0},      # or the connection lost for this long in one go
    },
    "agents": [],                    # scripted AI cars and walkers (coupledcarla/ai.py)
    "emergency": {                   # ambulances, police cars and fire engines with blue lights (emergency.py,
                                     # docs/emergency.md)
        "vehicles": [],              # {id, kind (ambulance | police | fire), start_s, from and to ([lat, lon]) or
                                     # route: [[lat, lon], ...], lights (true), siren (true), priority, vehicle, color}
        "reaction_m": 40.0,          # vehicles this near ahead make way (SUMO's bluelight device; 0: nobody does)
        "speed_factor": 1.4,         # x the speed limit, with blue lights
        "red_kmh": 20.0,             # at most this fast through a red light
        "priority": {"enabled": False,       # green ahead for it (default of the vehicles' own `priority`) ...
                     "ahead_s": 25.0,        # ... asked for this long before it is there,
                     "min_green_s": 5.0,     # ... other streams keep this much green,
                     "max_hold_s": 60.0},    # ... and its own green is held at most this long
        "walkers_wait_s": 8.0,       # people of the crowd stay on the kerb for one that would be there within this
        "audible_db": 45.0,          # dB(A) at the ear from which the log counts the siren as heard
        "near_m": 50.0,              # emergency_near and the reactions table: within this of a participant
        "log_every_s": 0.2,          # emergency.csv
    },
    "drones": {                      # AI drones and the look of all drones (coupledcarla/drones.py); a participant
                                     # of kind `drone` flies one (input keyboard | gamepad | rc | bot)
        "missions": [],              # {kind: delivery | patrol | swarm | hover, id, count, airframe (consumer |
                                     # industrial), start_s, speed, clearance_m, ...}; see drones.py and the README
        "visual": "auto",            # auto | blueprint (CARLA 1.0 content pack) | mesh | shapes (0.9.16) | none
        "wireframe": False,          # also draw arms, rotor discs and lights with debug lines (on with shapes)
        "wireframe_radius_m": 120.0, # ... for drones within this distance of a pilot or observer camera
        "wind_mps": "auto",          # mean wind at 10 m: "auto" = Open-Meteo's with weather real, else CARLA's
                                     # wind_intensity / 10; Dryden gusts (MIL-F-8785C) on top
        "wind_from_deg": 270,        # compass direction the wind comes from (Open-Meteo's with weather real)
        "separation_m": 10.0,        # AI drones keep this far from each other and from the pilots' drones
        "log_every_s": 0.1,          # AI drones in drones.csv (pilots every frame; frames.csv has all every frame)
        "cameras": [],               # observer cameras saving frames: {name, lat, lon, height_m, look: drone name |
                                     # {lat, lon, height_m} | nearest, every_s, fov, size}
        "centre": None,              # {lat, lon} missions plan round (default: the first pilot, participant, box)
        "seed": 1,
        "view": {                    # what a pilot's camera sees from above (drones.footprint_points): the place's
                                     # traffic, crowd and parked cars over the ground in its picture, not only
                                     # near the drone (simulation.lod_radius_m)
            "far_m": 700.0,          # SUMO's vehicles in CARLA out to this far (horizontal) in the picture: a car
                                     # is about 6 px long there in a 1920 px wide 90 deg view; 0 = off
            "radius_m": 200.0,       # ... within this of points spread over that ground (rings 1.35 x apart)
            "margin_deg": 25.0,      # ... and this much either side of the picture (a turning camera, at most
                                     # 25 deg/s for the bot, finds the traffic there already)
            "walkers_far_m": 350.0,  # the crowd of a bot pilot is planned over the ground its camera will see
                                     # along the flight out to this far (a walker is about 5 px tall there)
            "parked_far_m": 400.0,   # parked cars (simulation.parked) over the picture out to this far
            "hide_far_m": 150.0,     # no SUMO trip starts or ends where a pilot's camera sees it within this far
                                     # (no car appears from nothing mid-street near the camera; farther a car is
                                     # under 30 px; 450 m held back the local trips: in twin_drones SUMO had 6x
                                     # fewer bikes within 250 m of the camera); 0: only near the participants
                                     # (simulation.depart_hide_m)
            "max_vehicles": 250,     # at most this many SUMO vehicles in CARLA for the camera views alone (each costs
                                     # server and bridge time; twin_drones had ~210 at 700 m); 0: no limit
            "fov_deg": 90.0,         # the pilot camera's horizontal field of view these are worked out for
        },
        "routing": {                 # delivery and patrol routes in 3D (droneplan.Router); a mission's `routing`
                                     # overrides these keys for that mission
            "mode": "band",          # band: cruise in a fixed height band and fly round what reaches into it |
                                     # over: the old way, cruise clearance_m above everything under the route
            "band_m": [40.0, 60.0],  # cruise band above the ground (m): Wing cruises at about 45 m, Manna 50-80 m,
                                     # Amazon's MK30 55-85 m out and 85-115 m back; all under the EU's 120 m
            "layer_m": 4.0,          # layers within the band, by the route's heading (Doole et al. 2021,
            "layers": "heading",     # Aerospace 8(2) 38) | drone (one per drone, as before)
            "max_altitude_m": 120.0, # never cruise higher (EU 2019/947 open category, U-space airspace)
            "lateral_clearance_m": "auto",   # from buildings and trees reaching into the band: auto = SORA's
            "vertical_clearance_m": "auto",  # operational volume (flight geography half-width + contingency volume:
                                     # GNSS, position hold, map error, reaction distance, stopping distance), from
                                     # the airframe and speed (FOCA GM SORA 13.3.2); about 34 m and 17 m for the
                                     # industrial drone at 12 m/s
            "reaction_s": 1.0,       # ... its reaction time
            "gnss_m": 3.0,           # ... GNSS error (SORA's default; RTK: less)
            "position_hold_m": 3.0,  # ... position-holding error
            "map_error_m": 1.0,      # ... map and path-definition error
            "altimeter_m": 1.0,      # ... height error (barometric; 4 m for GNSS heights)
            "climb_over": True,      # climb above the band over a tall building when that costs less energy (the
                                     # battery model) than flying round it
            "over_penalty": 1.0,     # ... only when its energy times this is still less (> 1: stay in the band)
            "over_step_m": 10.0,     # ... heights tried above the band, this far apart
            "turn_accel_mps2": 2.0,  # sideways acceleration in turns: corners become arcs of v^2 / a, slower when
                                     # tighter (the industrial drone's tilt limit allows 5.6 m/s^2)
            "cell_m": 4.0,           # planning grid (A* with line-of-sight smoothing)
            "no_fly": [],            # areas never flown over: [[[lat, lon], ...], ...]
            "no_fly_osm": False,     # also OSM's aerodromes, heliports, helipads and military land (Overpass,
                                     # cached in real/osm_nofly.json)
            "no_fly_buffer_m": "auto",   # around them: auto = the lateral clearance
        },
    },
    "ships": {                       # AI ships (coupledcarla/ships.py, shipmodel.py); a participant of kind `ship`
                                     # steers one from her bridge (shippilot.py: input keyboard | gamepad | bot)
        "fleet": [],                 # {id, hull (kvlcc2), route: [[lat, lon], ...], speed_kn (default the hull's
                                     # service speed), start_s, advance_s (already under way: sailed this long
                                     # before the trial starts), at_end: stop | loop | remove}
                                     # or track: [[t_s, lat, lon, heading_deg, sog_kn], ...] (a replayed AIS
                                     # track, no route; tools/ais_tracks.py)
                                     # or timetable: {berths: [{name, at, heading_deg, via, side}, ...], interval_s |
                                     # departures, first_s, dwell_s, double_ended, ...}: a ferry (ferry.py)
                                     # small craft (smallcraft.py): hull water_taxi | rib | motor_yacht | yacht | rowing_boat |
                                     # workboat, or {craft: {type, lpp, beam, service_speed_kn, tack_m, ...}}
        "fleet_file": None,          # a YAML file whose ships.fleet is added to fleet (a replay from the AIS
                                     # recording, which stays out of git), relative to the current folder
                                     # triggers: [{at_m | at | at_s | cpa_m, tcpa_s, ship; speed_kn | course_deg |
                                     # stop | resume}] (shiproute.py); colregs: her own instead of the one below
        "whistle": False,            # with colregs: a ship that gives way sounds rule 34's signal (one short blast: to
                                     # starboard, two: to port), heard at the stations with sound
        "colregs": False,            # the routed ships give way by the collision regulations' rules for head-on,
                                     # crossing and overtaking (colregs.py): true, or {cpa_m, tcpa_s, ...}; a replayed
                                      # track never does; narrow_channel: true: small craft keep clear of the ships
        "intent": None,              # ships send each other their tracks (shipintent.py): share | agree, or {strategy,
                                     # share: the part of the ships that is equipped, minutes}; intent: true | false on
                                     # a ship decides for her
        "make_way": False,           # routed ships give rescue craft under way with a blue light room (shiprescue.py,
                                     # docs/emergency.md): true, or {within_m, aside_m, slow, ...}; a fleet entry's
                                     # `mission: {to_ship | to, when, ...}` makes her such a craft
        "lights": "auto",            # the ships' navigation lights as seen from a participant's ship (shiplights.py): auto
                                     # (from sunset to sunrise and in restricted visibility) | true | false
        "contact": "participants",   # ships that touch push each other away (shipcontact.py): participants (contacts of
                                     # a participant's ship) | all (AI ships among each other too) | false
        "visual": "auto",            # auto | mesh (tools/ship_mesh.py in the content pack) | shapes | none
        "water_z": "auto",           # the waterline's CARLA height: auto = the Water surface under the ship
        "environment": {             # uniform for the whole map
            "current_mps": 0.0, "current_to_deg": 0.0,      # the current, and where it sets towards
            "wind_mps": "auto",      # wind at 10 m: auto = Open-Meteo's with weather real, else CARLA's / 10
            "wind_from_deg": 270.0,  # ... where it comes from (Open-Meteo's with weather real)
            "wave_hs": 0.0, "wave_tp": 0.0,   # significant wave height (m) and peak period (s): 0 = calm
            "wave_from_deg": 270.0,  # where the waves come from
            "gusts": False,          # gusts about wind_mps (shipmodel.Gust: the NPD spectrum), seeded by gust_seed,
            "gust_seed": 0,          # ... scaled to the turbulence intensity gust_ti (None: NPD's own; 0.134 as
            "gust_ti": None,         # measured at Hoek van Holland, shipmodel.GUST_TI_HOEK_VAN_HOLLAND)
        },
        "log_every_s": 0.5,          # ships.csv (frames.csv has every frame)
    },
    "micromobility": {               # delivery robots and e-scooters (coupledcarla/micromobility.py); off as it is here
        "visual": "auto",            # the robots: auto | shapes (cubes and wheels) | none (log only)
        "robots": {
            "fleet": [],             # {id, route: [[lat, lon], ...] over pavements and across roads, speed_kmh, start_s,
                                     # at_end: stop | return | remove}
            "count": 0,              # and this many on random ways over the pavements ...
            "radius_m": 150,         # ... that start this near to a participant ...
            "seed": 1,               # ... drawn with this
            "speed_kmh": 6.0,        # at most 6
            "display": True,         # its own eHMI: waiting, crossing, after you, ...
        },
        "scooters": {
            "share": 0.0,            # of SUMO's bicycle traffic
            "speed_kmh": 25.0,       # their top speed (a rider's own is a little lower)
            "blueprint": "auto",     # what they are shown as: auto = the most frequent bicycle (CARLA has no scooter)
            "fleet": [],             # scripted: {id, route: [[lat, lon], ...], speed_kmh, start_s,
                                     # triggers: [{at_m | at_s, speed_kmh}]}
        },
    },
    "birds": {                       # flying birds over the participants (coupledcarla/birds.py, data/birds.json;
                                     # meshes tools/bird_mesh.py + tools/ue_bird_assets.py, CARLA 1.0 only)
        "enabled": "auto",           # auto: on when the server has the bird meshes (/Game/CoupledCarla/Birds) | true |
                                     # false
        "density": 1.0,              # x the flocks in the air (data/birds.json flocks_per_km2 x the area of radius_m);
                                     # none at night, fewer in rain and strong wind
        "species": "auto",           # auto: by country, month, time of day and place type (data/birds.json) | a
                                     # {species: weight} table, e.g. {gull: 3, pigeon: 1} (gull, pigeon, crow,
                                     # jackdaw, swift, starling, stork)
        "flock_size": "auto",        # auto: the species' range (pigeons 6-30, starlings 10-60, gulls 1-6, ...) |
                                     # [min, max]
        "height_m": "auto",          # auto: the species' band above the street (swifts 20-90 m, pigeons 6-35 m, ...)
                                     # | [min, max]; always above the roofs and tree tops of their home
        "max_birds": 80,             # at most this many birds (one actor each, moved every tick)
        "radius_m": 350.0,           # flocks live within this of the participants at the start
        "relocate_m": 700.0,         # a flock farther than this from every participant and camera moves to a new home
                                     # within radius_m of them, out of every camera's view
        "view_flocks": 1,            # this many flocks keep to where the main camera looks (the first film camera, else
                                     # a drone pilot's, else a participant's): when out of its picture or far away, the
                                     # flock flies (no jump) to a new home view_ahead_m in front of it; 0 = all flocks
                                     # keep to their homes
        "view_ahead_m": 70.0,        # ... that far ahead of the main camera (over the street it looks along)
        "clearance_m": 6.0,         # above roofs and tree tops they fly over (look-ahead 1 and 2 s)
        "drone_distance_m": 15.0,    # birds keep at least this far from every drone
        "camera_distance_m": 6.0,    # ... and from every camera and participant (none crosses a lens)
        "log_every_s": 0.5,          # birds.csv
        "seed": 7,
    },
    "coupling": {"port": 2100, "wait_for_stations_s": 600, "visual_sync_at_s": []},
    "ehmi": {},                      # {states: {name: {text, color}}, slots}; default in coupledcarla/ai.py; design:
                                     # a designed eHMI (data/ehmi/<name>, a path or a dict; ehmi_design.py) with
                                     # placement and render: world | station | both; inside: what an AV passenger
                                     # sees of its own car's eHMI from behind: hide (default) | dim | mirror;
                                     # indicator: true (default) shows the passenger the eHMI the right way round
                                     # (ehmi_inside.py)
    # What the stations add (stationux.py), all off unless set; a participant's own `sound`, `displays` or
    # `haptics` is merged over these. Sound files and speech are made on the station.
    "sound": {                       # soundscape.py, calibrated in dB SPL (README: Sound)
        "enabled": False,
        "reference_db": 94.0,        # dB SPL at the ears of the full-scale 1 kHz tone (F3 at a station plays it)
        "vehicles": True,            # the nearest max_vehicles within max_distance_m one by one, the rest as a hum
        "max_vehicles": 16, "max_distance_m": 150.0,
        "model": "cnossos",          # vehicle sound power: cnossos (CNOSSOS-EU as amended 2021) | cnossos2015
        "road_surface": "DEF",       # CNOSSOS surface: DEF (dense asphalt/SMA), NL01 (porous), NL05 (SMA 8),
                                     # NL10 / NL11 (paving blocks, herring-bone / not)
        "diesel_cars": 0.2,          # share of combustion cars with a diesel (by actor id)
        "engine_sound": "recorded",  # recorded: loops of real engines resampled to the rpm (data/sounds/engines:
                                     # petrol, diesel for vans, buses and trucks, motorbike); synth: the additive model
        "engine_part_load_db": 6.0,  # engines up to this much quieter than CNOSSOS's average when cruising or
                                     # coasting (load under 0.4), so steady urban traffic is mostly tyres; 0: off
        "own_diesel": False,         # the participant's own combustion car has a diesel (else petrol)
        "ev_motor_db": 38.0,         # an electric own car's motor whine at the driver's ears at 50 km/h, dB(A)
                                     # (+20 lg v, louder with torque); 0: none
        "ev_motor_rpm_per_kmh": 72.0,    # its motor speed per km/h (the single fixed gear; a Tesla Model 3)
        "electric": "auto",          # electric cars (no engine): "auto" (CARLA's EVs and the scripted agents),
                                     # true, false, a share 0-1, or blueprint patterns
        "doppler": 1.0,              # 0: none, 1: physical
        "buildings": True,           # occlusion and facade reflections from maps/<name>/buildings.json
        "reflections": 2,            # first-order reflections (image sources) per source, 0-2
        "reverb": True,              # the street canyon's reverberant tail (street: {width_m, height_m} without
                                     # buildings)
        "ground": "auto",            # ISO 9613-2 ground factor G: auto (0: hard, in town) or 0..1
        "spatial": "stereo",         # stereo (panning) | binaural (HRTFs, for headphones)
        "hrtf": "kemar",             # binaural: kemar (MIT KEMAR, fetched once) | sphere (Brown & Duda model)
        "environment": True,         # birds, wind, rain and distant traffic from the trial's time and weather
        "weather": {},               # overrides of what the sound takes from the weather: rain (mm/h), wind (m/s),
                                     # temperature (C), humidity (%), wet (0..1)
        "recordings": True,          # fetch open recordings (birds, rain, bicycle bells) from Wikimedia Commons,
                                     # cached in ~/.cache/coupled-carla/sounds (else synthesised)
        "distant_traffic_db": 50.0,  # the city beyond the map at the peak hour, dB(A) (follows the hour)
        "birds_dawn_db": 58.0, "birds_day_db": 47.0,   # in spring among trees; scaled by season, trees, rain, wind
        "walkers": True, "footstep_db": 61.0,          # footsteps: dB(A) at 1 m of a step's loudest 100 ms with hard
                                     # soles on paving (~60 dB(A) at the walker's own ears; trainers 9 dB, grass 6 dB less)
        "footsteps": "shoes",        # recorded steps (data/sounds/footsteps): shoes | trainers | grass; synth: modelled
        "aps": True, "aps_db": 65.0, # accessible pedestrian signals near a pedestrian (dB(A) at 1 m per tick)
        "bicycles": {"bells": 0.03}, # bell rate (per second, when a pedestrian is ahead)
        "sirens": "lights",          # emergency vehicles: lights (with their special lights) | always | off
        "horn": False,               # a vehicle braking hard with a pedestrian ahead sounds its horn
        "own_vehicle": True,         # a driver's or passenger's car from inside: tyres, engine, wind, blinker
        "wind_db_at_100": 60.0, "blinker_db": 58.0,    # interior wind noise dB(A) at 100 km/h (+60 lg v)
        "interior_offset_db": 0.0,   # added to the own car's tyres and engine inside (a quieter or noisier car)
        "ambience": {"kind": "city", "db": 0.0, "file": None},   # a fixed bed: city | rural | a sound file; 0: none
        "avas": {"enabled": True, "db": 56.0, "until_kmh": 20.0, "vehicles": "electric"},   # db at 2 m (UN R138)
        "auditory_ehmi": {"enabled": False, "db": 65.0, "cues": []},   # cues: {ehmi: state | on: braking,
                                     # stopped, driving_off, pedestrian_ahead, at; sound | say | file; db; repeat_s}
        "ship_engine_db": 58.0,      # a participant's ship: dB(A) of the main engine on her bridge at the service
        "ship_aux_db": 48.0,         # revolutions, and of the generators, always (our choices, under the 65 dB(A)
                                     # limit for a bridge, IMO MSC.337(91) 4.2)
        "ships": "auto",             # the other ships' engines and bow waves: auto (heard on board a ship) | true (at
                                     # every station, on the quay too) | false
        "ship_db": 70.0,             # an engine at the service revolutions, dB(A) at 25 m from the ship's side; the most
        "ship_moored_db": 60.0,      # ES-TRIN allows a new inland vessel under way, and lying still (art. 8.10)
        "ship_wave_db": 50.0,        # the bow wave at 25 m from the bow at 10 knots, + 60 lg of the speed (our choices)
        "ship_distance_m": 1500.0,   # ships are heard within this, at most `max_ships` of them
        "max_ships": 6,
        "trams": True,               # trams within `tram_distance_m`, at most `max_trams`: wheels on rails at 7.5 m and
        "tram_db": 78.0,             # 40 km/h, + 30 lg of the speed, and fans and converters at 7.5 m (our choices)
        "tram_still_db": 55.0,
        "tram_distance_m": 300.0,
        "max_trams": 4,
        "takeover_db": 72.0,         # the take-over alarm in the car
        "record": False,             # host: write the first participant's soundscape to <trial>/audio.wav in
                                     # simulation time (as --record-audio); stations: also what they play
        "record_own_drone": True,    # a drone pilot's recording hears its own rotors at the camera
        "drone_sound": True,         # false: no drone rotors in the mix (demo videos not about drones)
        "record_reference_db": 100.0,    # the host's audio.wav: dB SPL of a full-scale 1 kHz sine (headroom)
    },
    "displays": {                    # in-car displays over a driver's or AV passenger's view (incar.py)
        "cluster": None,             # a design (data/incar/<name>, a path or a dict), true for the default, or
        "hud": None,                 # {design, rect: [x, y, w(, h)]} (screen fractions)
        "centre": None,
        "radar": None,               # on a ship's bridge: true or {range_m, vector_min, orientation, chart, cpa_alarm_m,
                                     # rect} (shipdisplay.py); her `cluster: true` is the conning panel
        "messages": [],              # {at | at_m | on_state, seconds, display, text, color, takeover, sound, say,
                                     # haptic}
        "messages_file": None,       # the same as coupled-sim's CSV (at;seconds;display;text;color;atDistance;...)
        "style": "dashboard",        # dashboard: cluster and centre screen on the car's own panels, perspective-correct
                                     # and behind the wheel, the HUD as light on the windscreen (cockpit.py); overlay:
                                     # flat panels at the screen's edges (as before). A display with a rect is flat.
        "wheel": "auto",             # turn the steering wheel in driver and AV-passenger views (the meshes' does not):
                                     # auto when the station draws anything else (displays, sound, haptics), true
                                     # always (a per-frame image step), false never
        "hud_distance_m": 2.5,       # the HUD's virtual image: distance, width (deg) and centre below the line of sight
        "hud_fov_deg": 20.0,
        "hud_down_deg": 5.0,
        "cabin_ev_bias": -1.0,       # CARLA 0.9.x cabin views: exposure this many EV off the street's (look.py)
        "rhd": False,                # left-hand-traffic maps: "mirror" makes CARLA's left-hand-drive cabins right-hand
                                     # drive (rhd.py: a second camera at the mirrored seat, its cabin mirrored and
                                     # the street from the real seat; about halves the station's frame rate)
                                     # The seat comes from data/driver_eyes.json; a participant's `fov` (deg) or
                                     # `screens` (1: 90 deg, 3: 180) sets the view's width unless --fov is given.
    },
    "vr": {                          # VR stations (vr.py, vrxr.py): a participant with view: vr, or a station started
                                     # with --display vr, sees the world in a headset (OpenXR); a participant's own
                                     # `vr` block overrides these
        "ipd_mm": 63.0,              # eye distance; null: the runtime's eye positions (the headset's IPD setting)
        "scale": 0.5,                # per-eye render size as a share of the headset's recommended size (each axis)
        "max_size": [1600, 1600],    # cap on the per-eye render size (w, h)
        "size": None,                # [w, h]: a fixed per-eye render size instead of scale
        "overscan": 0.10,            # extra field of view around each eye for the runtime's reprojection
        "predict_ms": "auto",        # head-pose prediction: auto = the measured pose-to-image latency, or ms
        "max_predict_ms": 80.0,      # cap on the prediction (the runtime's reprojection corrects the rest)
        "smooth": 0.5,               # angular-velocity smoothing for the prediction (0 none .. 0.9 heavy)
        "reference": "local",        # OpenXR space: local (seated; origin where the head starts) | stage
        "recenter": "trial",         # the head at the trial start is the seat's eye point (Home recentres again)
        "runtime": "openxr",         # openxr: a headset | sim: a scripted head without headset (tests)
        "sim_motion": "look",        # runtime sim: look (yaw +-35 deg, pitch +-10 deg) | still
        "fov_deg": [100, 100],       # runtime sim: per-eye field of view (h, v)
        "sim_hz": 90.0,              # runtime sim: display rate
        "mirror": True,              # the station's window mirrors the left eye
        "panel_distance_m": 1.5,     # head-locked panel (station text, prompts, visual-sync bar): distance, width
        "panel_width_deg": 50.0,
        "displays_in_eyes": True,    # in-car displays on the car's panels in each eye (dashboard style)
    },
    "haptics": {                     # haptics.py: take-over requests and cues on the wheel, gamepads, UDP devices
        "enabled": False, "wheel": True, "gamepad": True,
        "udp": [],                   # ["host:port"]: a JSON datagram per cue
        "cues": [],                  # {at | on: over_limit, takeover, message, "ehmi:<state>"; pattern, intensity,
                                     # duration}
    },
    "film": {                        # demo-video cameras (film.py; tools/make_videos.py writes this section): frames
                                     # kept on a grid of simulation time from start_s for duration_s at fps
        "start_s": 30.0, "duration_s": 20.0, "fps": 25.0, "size": [1280, 720], "fov": 90.0, "settle_s": 2.0,
        "jpeg_quality": 93, "attributes": {},
        "camera": None,              # {kind: attach | follow | tripod | orbit | path | drone, target, ...} (film.py)
        "cameras": [],               # more cameras, each {name, kind, ...}
        "hold": {},                  # {role: until_s | {arrive: red, after_s}}: a host-local driver waits with the
                                     # hand brake on until then (arrive: released to reach its next signal that long
                                     # after it turns red; egostart.arrival_release)
        "max_wait_s": 30.0,          # a camera on a vehicle waits at most this long for it to be on its road ...
        "start_moving": True,        # ... and driving (false: on its road is enough) (film.py, egostart.py)
        "segments": None,            # [[t0, t1], ...]: trial-time spans shown one after the other (jump cuts)
    },
    "living_city": {                 # what people and vehicles do besides walking and driving (livingcity.py,
                                     # reactions.py; README "Living city"); every rate has its source there
        "enabled": "auto",           # auto: on for city drives, off for controlled studies (scripted agents or
                                     # design conditions); true/false
        "seed": 11,                  # every behaviour draws from its own generator seeded by this and its name
        "radius_m": 150,             # around the participants
        "crowd": "auto",             # auto: traffic.walkers.count "auto" when the experiment has no crowd
        "max_extra_walkers": 30,     # sitters, bus passengers, couriers, drivers at once (~0.4 ms per tick each)
        "poses": True,               # bone poses on people standing still: sitting, a phone, waving, head turns
        "activities": {"enabled": True, "groups": True, "children": True, "phones": True, "wheelchairs": True,
                       "shops": True, "doors": True, "benches": True, "stops": True, "bikes": True},
        "kerbside": {"enabled": True, "deliveries": True, "pickups": True, "buses": True, "parking": True},
        "reactions": {"enabled": True, "yield_to_participants": True, "horns": True, "courtesy": True,
                      "looks": True, "hurry": True, "bells": True, "near_misses": True},
        "rates": {},                 # {name: value} over livingcity.RATES and reactions.RATES (e.g. honk_p12: 0.5)
    },
    "pois": [],
    "logging": {
        "dir": "logs",
        "radius_m": 150.0,           # AI actors within this distance of a participant are logged every frame
        "udp": {"host": "127.0.0.1", "port": 40131, "interval": 0.2},
        "carla_recorder": True,      # CARLA's own .log for replay (written on the server machine)
        "frames_every_s": 0.0,       # >0: save the driver camera every so many seconds (headless checks)
        "analyse": True,             # encounter measures in <trial>/analysis/ after each trial (coupledcarla/analysis.py)
    },
    "trials": [{"duration_s": 300}],
    # study tools (coupledcarla/study.py, studytools.py, dashboard.py; check a file with python -m coupledcarla.validate)
    "conditions": {},                # name -> overrides of a trial, used by trials (condition: / conditions: [..])
    "design": {                      # trials generated from conditions, ordered per participant (run --participant N)
        "factors": {},               # factor -> [condition names]: every combination is a condition (full factorial)
        "order": "latin",            # blocks per participant: latin (balanced Latin square) | full (every
                                     # permutation) | random | none
        "repeat": 1,                 # each combination this many times, within its block
        "block_by": None,            # a factor whose levels form the blocks (default: each combination is a block)
        "trial": {},                 # merged into every generated trial (e.g. duration_s)
        "practice": [],              # trials run first, in this order
        "after": [],                 # trials run last, in this order
    },
    "dashboard": {                   # experimenter dashboard (coupledcarla/dashboard.py), also run --dashboard
        "enabled": False,
        "host": "127.0.0.1",         # where it listens; anything but localhost needs the token it prints
        "port": 8780,
        "gate_trials": True,         # each trial waits for "Start trial" on the dashboard once it is loaded
    },
}


def _merge(base, over):
    out = copy.deepcopy(base)
    for k, v in (over or {}).items():
        if isinstance(v, dict) and isinstance(out.get(k), dict) and k not in ("car_types", "bike_types"):
            out[k] = _merge(out[k], v)
        else:
            out[k] = copy.deepcopy(v)
    return out


def _scenery_switches(cfg):
    """`map.scenery: false` (or `simulation.scenery: false`) means no scenery: the merge keeps the bare false, and
    code reading `.get("scenery") or {}` took it as an empty dict, i.e. everything on."""
    for sect, off in (("map", {"enabled": False}), ("simulation", {"kinds": []})):
        if cfg.get(sect, {}).get("scenery") in (False, None):
            cfg[sect]["scenery"] = dict(DEFAULTS[sect]["scenery"], **off)
    return cfg


def load(path):
    from . import towns
    path = Path(path)
    raw = yaml.safe_load(path.read_text()) or {}
    # a CARLA town (map.carla_town): the town's defaults under the file's own settings (towns.overrides)
    cfg = _scenery_switches(_merge(_merge(DEFAULTS, towns.overrides(raw)), raw))
    cfg["map"]["name"] = cfg["map"]["name"] or cfg["name"]
    cfg["_path"] = str(path.resolve())
    cfg["_root"] = str(Path(__file__).resolve().parent.parent)   # the project folder (maps/, logs/)
    return cfg


def trial_config(cfg, trial):
    """The experiment config with one trial's overrides merged in."""
    over = {k: v for k, v in trial.items() if k in ("simulation", "traffic", "participants", "agents", "logging",
                                                      "coupling", "ehmi", "eye_contact", "sound", "displays",
                                                       "haptics", "drones", "ships", "micromobility",
                                                       "emergency")}
    out = _merge(cfg, over)
    # patch: {agents: {id: {...}}, participants: {role: {...}}} changes one agent or participant (a condition can
    # switch av1's eHMI without repeating the whole agents list)
    for section, key in (("agents", "id"), ("participants", "role")):
        for name, fields in ((trial.get("patch") or {}).get(section) or {}).items():
            out[section] = [_merge(item, fields) if item.get(key) == name else item for item in out.get(section) or []]
    return _scenery_switches(out)


def map_dir(cfg):
    return Path(cfg["_root"]) / "maps" / cfg["map"]["name"]


def place(cfg, bbox=None):
    """(lat, lon) of the map's place for weather and sun: map.place, else the centre of the box."""
    p = (cfg.get("map") or {}).get("place")
    if p:
        return float(p[0]), float(p[1])
    bb = bbox or cfg["map"]["bbox"]
    return (bb[0] + bb[2]) / 2, (bb[1] + bb[3]) / 2
