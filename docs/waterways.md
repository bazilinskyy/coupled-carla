# Ships on real waters: ports, straits, canals and canal cities

What the generated places on the water do, where their numbers come from and what is assumed. The ship model itself is in
[ships.md](ships.md); the Dutch port twins are in [rotterdam_port.md](rotterdam_port.md).

| Command | Writes |
|---|---|
| `python -m coupledcarla.ports [--only suez_canal]` | the port's tile and map, `experiments/ports/<slug>.yaml` (a driver) and `<slug>_ships.yaml` (two ships under way, others lying still) |
| `python -m coupledcarla.passages [istanbul_bosphorus]` | `<slug>_traffic.yaml`: ships at the passage's real rate |
| `python -m coupledcarla.shipport experiments/ports/<slug>_ships.yaml` | `<slug>_bridge.yaml`: you at the helm of the port's ship |
| `python -m coupledcarla.canals [--only delft]` | `experiments/canals/<slug>.yaml` (a driver) and `<slug>_boats.yaml` (boats on the canals) |

## Deep enough

Every ship sails on water at least 1.2 times her draught deep, in all 32 places of
[`experiments/ports.yaml`](../experiments/ports.yaml). Where the port's largest ship finds no such lane, the next smaller
one sails. Two ships meet only where there is room between them; otherwise they follow each other.

The open bed data has cells of about 100 to 450 m and does not see a dredged channel. Where a port publishes its channel's
depth, that depth is laid along the lanes (`channel_m`, or `dredged_m` for a whole canal; the sources are in the file's
head). `python -m coupledcarla.validate` warns when a route of your own crosses water too shallow for its ship, or when a ship is
ordered faster than the canal allows. It needs the port's tile on the machine.

**Speed limits** (`speed_limit_kmh`): 16 km/h in the Suez Canal, 12 km/h in the Kiel Canal.

## Ships at the real rate

`passages.py` sends ships through at the mean number per day that [IMF PortWatch](https://portwatch.imf.org) counts from
AIS, by type, for 2019 or 2025 (`--year`): the Bosphorus, the Suez Canal (at El Qantara and Port Said) and the Panama Canal.
The other straits are left out because their ships pass out at sea, off the map.
Sources: Kpler; UN Global Platform; IMF PortWatch (portwatch.imf.org).

Assumed: random arrivals at the same rate all day, half of them each way (all one way in Suez, as a convoy). PortWatch counts cargo
ships and tankers only: no ferries, fishing boats or yachts. The hulls are our models, not the real ships' sizes.

The trials last an hour, as real traffic has gaps: with the seed we ship, the first one sets off after 454 s in Istanbul and after
1413 to 2060 s at Port Said, Suez and Panama. For a short trial take another `--seed`, or the `_ships.yaml` experiment.

## Ships lying still

Up to three ships lie along the port's mapped quays and piers, and up to two at anchor where OpenStreetMap has an anchorage
([`berths.py`](../coupledcarla/berths.py)). A ship at anchor shows
her anchor lights (rule 30); one at a quay shows none. In an experiment:

```yaml
ships:
  fleet:
    - {id: at_quay, hull: feeder, lies: {at: [53.5432, 9.9701], heading_deg: 80, how: moored}}    # or anchored
```

Not checked: the depth at the quay, and whether a ship really lies there. Set `lying: false` for a port in `ports.yaml` to have none.

## Cities with canals

[`experiments/canals.yaml`](../experiments/canals.yaml) has Delft, Amsterdam, Copenhagen and Bergen. The boats sail along the
middle of the map's own water, at the published speed limit where there is one, each on her own side where the canal is wide enough.

How many: the boats per hour of dashcam footage in that city in the CROWD dataset
([`crowd_boats.json`](../coupledcarla/data/crowd_boats.json), [`tools/crowd_boats.py`](../tools/crowd_boats.py)). This is a
stand-in for a count, which nobody publishes: it is how many boats a driver comes to see, moored ones too, in a sample of 4 to 14
hours of footage a city. Use `--rate 30` for a number of your own, such as a summer afternoon's. The kinds of boat are our choice.

## Speed

These maps are slow on a CARLA server as it starts by default, because it sends every scenery mesh to every client on every
tick: 49,000 of them at Port Said. Start the server without them, with `server: {omit_static_actors: true}` in the experiment.
That needs the server and the client wheel of the `cc-static-snapshot` change, or CARLA's `ue58-dev` since 24 November 2026,
which always works that way (README, *Static scenery and CARLA's per-tick world state*).

Simulated over wall-clock time on win5090 (RTX 5090), a 40 s car trial on the autopilot, headless, on each of the 32 maps
([ports](port_tests.md), [waterways](waterway_tests.md)):

| Place | Before: scenery sent every tick (2026-12-31) | Now: static scenery left out (2027-01-01) |
|---|---|---|
| Auckland, the slowest | 0.08 | 0.49 |
| Port Said | 0.13 | 0.60 |
| Tarifa | 0.17 | 0.91 |
| Hormuz Island, the fastest before | 0.64 | 0.97 |
| Valletta, the fastest now | 0.35 | 1.00 |
| Median of the 32 maps | 0.26 | 0.84 |

One run each, on a machine shared with other work, with the same traffic (one vehicle fewer in Kochi). Two changes make the
difference. One is the setting above. The other is always on: the crowd used to ask the server for every actor at each step to
find the vehicles, and now asks only about the new ones (`coupledcarla/vehiclefinder.py`). With the scenery left out in both, in a
30 s drive, that alone took Port Said from 0.35 to 0.48 and Tarifa from 0.56 to 0.69 (run under a profiler, which slows both).

What remains at Port Said is mostly CARLA's own tick, about 24 ms where 50 Hz allows 20. A minute at the helm ran at 0.96 to
1.00 (Durban, Istanbul, the Kiel Canal, Los Angeles; 2026-12-30), while the canal cities gained little by car: 0.30 to 0.37
(0.25 to 0.33 before), too slow to drive with a participant. Ten of the 32 maps reach 0.90 by car; for a study on one of the
others, try a lighter crowd and less traffic first. A station's own window costs more on top; these trials had none.

The first load of a dense city takes a few minutes longer than later ones: the ground between the buildings is worked out then (Delft
and Amsterdam: 3 to 4 minutes on a busy machine) and kept in `~/.cache/coupled-carla/pavements` until the map or the code changes.

CARLA's replay recording is off in these experiments (`logging: {carla_recorder: false}`): it took up to 22 GB a trial on the server's
disk. The simulator's own logs, which the analysis reads, are written as always.

## Known limits

The ground is laid in tiles of 40 m (10 or 20 m where the land register or a road asks for it), and a tile takes the kind of
ground that covers most of it. Banks and quays are therefore stepped, and here and there a paved tile reaches some metres over a
canal, as in Delft. The boats' routes keep to the mapped water, so they are not affected. The water is drawn flat, at one
height for each mapped body.

Hillsides are laid in the same square tiles, so a steep one looks faceted. Until 2026-12-31 its tiles did not meet, with more
than a third of the steepest ground bare in the worst map, and unmapped slopes were paved. Its squares also stood at
different heights, so that one looked in under them from below, and single paved squares lay on slopes far from any road. Now
the grass reaches under the square above it, except where it would come out above the ground there, so a few thin slits
remain on the steepest hills. A map built before then needs its scenery again:
`python -m coupledcarla.mapbuild experiments/ports/juneau.yaml --scenery`.
