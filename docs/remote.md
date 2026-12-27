# Remote participants in a web browser

A participant can take part from their own computer over the internet: in the street (pedestrian, driver, cyclist, the
passenger of an automated car) and on a ship (the helm, a passenger), without installing anything. A gateway in the lab
is their station; an ordinary web browser shows its picture and sends the keys, the mouse and a gamepad back.

- [How it works](#how-it-works)
- [Try it without CARLA](#try-it-without-carla)
- [Run an experiment with a remote role](#run-an-experiment-with-a-remote-role)
- [Reaching the page from outside](#reaching-the-page-from-outside)
- [Settings](#settings)
- [When the connection is bad or lost](#when-the-connection-is-bad-or-lost)
- [Logs, and which trials to leave out](#logs-and-which-trials-to-leave-out)
- [Safety and privacy](#safety-and-privacy)
- [What was measured](#what-was-measured)
- [Limits](#limits)

## How it works

```
 participant's browser  <-- HTTP(S), one WebSocket -->  gateway  <-->  station process  <-->  CARLA and the host
 data/remote.html                                       remote.py      remotestation.py       as for any station
```

- For each remote role the gateway runs the normal station (`station.py`) in a process of its own, without a window:
  camera, controls, in-car displays, conning panel, radar, eHMIs, messages, the response button and slider, the
  take-over request. All of it is in the picture that the browser gets.
- The picture is sent as JPEG images (motion JPEG) over the WebSocket. Nine steps from 480 pixels wide at 10 images/s
  to 1280 pixels at 25 images/s; the gateway chooses the step from the delay and the acknowledgements of the
  images, and never has more images on the way than fit in a round trip, so a slow line gets a coarser picture and not a
  late one.
- The experiment's sound (`sound:`) is sent too, in telephone-like quality (8-bit mu-law at half the mixer's rate). The
  take-over beeps are made by the page.
- The page: one-time code, instructions and keys, connection check (round trip, bandwidth, frames per second, screen
  size, each with its limit and a pass or fail), start in full screen, a screen for a lost connection that connects
  again by itself, and the end.
- It needs nothing beyond the project's own packages: Pillow, and for a real station the CARLA client and pygame. The
  WebSocket server (`wsserver.py`) is part of the project.

## Try it without CARLA

```bash
python -m coupledcarla.remote --demo street          # or: --demo bridge; --kind driver, cyclist, ...
```

Open the printed address on the same machine and type the printed code. A simple street or a ship's bridge is drawn
instead of CARLA; keys, response lamp, connection check, loss and rejoin work as in an experiment.

## Run an experiment with a remote role

Mark the role in the experiment file:

```yaml
participants:
  - role: pedestrian
    kind: pedestrian
    station: remote            # instead of true
```

Then, near the host (the machine needs what a station needs, except for a monitor):

```bash
python -m coupledcarla.run experiments/eindhoven_remote.yaml
python -m coupledcarla.remote --host <host> --experiment experiments/eindhoven_remote.yaml
```

The gateway prints the page's address and a code for each remote role. The station joins only when the participant has
passed the check and pressed Start, so the host waits for the person as for any other station. `code` (or `code ROLE`)
typed in the gateway's terminal makes a new code and closes the old place. Examples:
`experiments/eindhoven_remote.yaml` (street) and `experiments/hoek_van_holland_bridge_remote.yaml` (helm).

| Option | What it does |
|---|---|
| `--role a,b`, `--kind` | the roles, without an experiment file |
| `--port`, `--control-host`, `--control-port` | CARLA's port, and the host process's address, as for a station |
| `--listen`, `--web-port` | address (default 127.0.0.1) and port (8795) of the page |
| `--public-url` | the page's address behind a reverse proxy |
| `--cert`, `--key` | serve HTTPS with this certificate |
| `--code-minutes` | how long a code works (60) |
| `--size`, `--fov`, `--camera-hz`, `--response` | the camera (1280x720, 25/s) and responses, as for a station |
| `--instructions` | a text file instead of `remote.instructions` |
| `--check DIR` | print which trials to leave out |

The keys are those of the stations (see the README) and are listed on the page, the response button (B) and slider
(N, M) too. The mouse looks round for a pedestrian after a click on the picture. Gamepads work through the browser's
Gamepad API when the browser knows their layout ("standard" mapping).

## Reaching the page from outside

The gateway listens on its own machine only, and opens no port, tunnel or firewall. Whether and how it is reachable from
the internet is the lab's decision, to be taken with its IT department. In order of preference:

1. **The lab's own reverse proxy** with HTTPS and a host name for the study. The proxy must pass WebSockets on (`/ws`,
   the `Upgrade` and `Connection` headers) and not buffer. Start the gateway with
   `--public-url https://<name>/`. If the proxy runs on another machine, also use `--listen <address on the lab network>`
   and let the firewall admit only the proxy. The page needs a host name of its own, not a path below one.
2. **A VPN** that the participant already has (for instance staff or students): `--listen <address in the VPN>`,
   with `--cert` and `--key`.
3. **An SSH tunnel** for tests between colleagues; the gateway stays on 127.0.0.1.

Do not serve it over plain HTTP on a network that others use: the code and the key presses would be readable, and browsers
give gamepads only to pages from HTTPS or from the own machine.

## Settings

All defaults are our own choices, not taken from a standard or a study; test them in a pilot. A participant's own
`remote:` overrides the experiment's.

```yaml
remote:
  input_timeout_s: 0.5         # input older than this: the keys count as released, a walker stands still
  car: brake                   # brake to a stop, or coast
  car_decel: 2.0               # m/s2 of that braking
  ship_timeout_s: 5            # a ship keeps her orders this long, then holds her heading by the autopilot
  ship_engine: stop            # and ship_stop_after_s later gets this telegraph order (keep: none)
  ship_stop_after_s: 20
  instructions: |              # shown before the start
    ...
  check: {required: true, max_rtt_ms: 150, min_mbps: 3, min_fps: 25, min_width: 1000, min_height: 560}
  flag: {max_input_to_picture_ms: 250, min_fps: 12, max_poor_share: 0.1, max_lost_s: 2}
```

With `check.required: false` a failed check only warns. `python -m coupledcarla.validate` checks every setting.

## When the connection is bad or lost

The age of the input counts, not only its absence: messages that arrive regularly but a second late are old too. Input
older than `input_timeout_s`, or a closed connection, does this:

| Role | What happens |
|---|---|
| pedestrian | stands still |
| driver, cyclist | brakes at `car_decel` with the steering held (`coast`: only the pedal is released) |
| automated car (before a take-over) | the automation drives on; a lost connection does not count as a take-over |
| ship's helm | orders kept for `ship_timeout_s`, then heading autopilot, then `ship_engine` after `ship_stop_after_s` |
| drone | hovers (its controls are released) |
| passengers | nothing to do |

The page notices a silent line after 5 seconds and tries again every 1 to 5 seconds; the place is kept. After a return the
person has the controls at once; a ship is found with the autopilot on (H gives the rudder back). If the gateway itself is
stopped in a trial, the station process stays until the trial ends and does the same.

## Logs, and which trials to leave out

- `events.csv`: `remote_joined`, `remote_lost` (with the reason), `remote_back` (after how long) and `remote_quality`
  (the connection was poor, or good again, for 3 s in a row).
- `remote_quality.csv`, one row per second and role: `time`, `frame`, `role`, `lost_s`, `input_to_picture_ms` (median),
  `input_to_picture_p95_ms`, `rtt_ms`, `fps`, `kbps`, `skipped`, `width`, `height`, `jpeg_quality`, `input_age_ms`,
  `hidden` (1: the page was in the background).
- `summary.json` has `remote`, the analysis writes `analysis/remote.csv`: one row per role, with `ok` and the reasons
  against it. In Python: `remotelog.flags(trial_dir, thresholds)`.
- `python -m coupledcarla.remote --check logs/<experiment>` prints it for all trials; the exit code is 1 with a bad one.

`input_to_picture_ms` is the time from an input in the browser until the browser draws the first picture that shows its
effect, on the browser's own clock. It leaves out the keyboard's and the monitor's own delays. **Reaction and take-over
times of a remote participant contain this delay**; it is logged so that an analysis can report it or correct for it.

## Safety and privacy

- 127.0.0.1 unless `--listen` is given; there, requests with a host name other than this machine's or `--public-url`'s
  are refused. A WebSocket from another site's page is always refused.
- Codes: 8 characters from `secrets`, valid once and for `--code-minutes`, compared in constant time; 5 wrong ones per
  minute from one address and 20 in all, then a wait. Behind a reverse proxy everyone has the proxy's address, so there
  the limit of 5 holds for all together.
- After the code the page holds a random pass in the tab's session storage, to come back after a loss or a reload.
- The browser can send twelve kinds of message, each at most 2048 bytes and checked, at most 200 a second; anything else
  closes the connection. The experimenter's keys (visual sync, take-over request, quit) are not among them, and there
  is no way from the page to the host beyond the role.
- The page is one file without external scripts, fonts or tracking, under a strict content security policy.
- No name, IP address or browser type is written to a log: only role, connection quality and times. A reverse proxy keeps
  its own logs; that is the lab's to settle, as is what the ethics application says about remote participants.

## What was measured

All on one Linux machine (32 cores, load average 44 to 54 from other work), with the drawn demo and a scripted
WebSocket client that adds delay, jitter and a bandwidth limit (`tests/remote_client.py`). 40 s per run, the first 10 s
left out. The lamp column is a check that does not trust the page's own figure: from pressing B until the lamp in the
decoded picture changes (39 presses per run). Medians, 95th percentile in brackets.

| Line (delay each way, jitter, bandwidth) | Scene | Input to picture (ms) | Lamp (ms) | Images/s | Longest gap (ms) | Mbit/s | Width |
|---|---|---|---|---|---|---|---|
| loopback | street | 33 (49) | 39 (54) | 25.0 | 56 | 24.6 | 1280 |
| loopback | bridge | 32 (48) | 37 (53) | 25.0 | 54 | 22.5 | 1280 |
| 20 ms, 5 ms, 20 Mbit/s | street | 110 (213) | 117 (191) | 22.0 | 92 | 8.8 | 960-1280 |
| 20 ms, 5 ms, 20 Mbit/s | bridge | 105 (180) | 116 (165) | 22.1 | 90 | 8.0 | 960-1280 |
| 30 ms, 10 ms, 8 Mbit/s | street | 143 (161) | 148 (200) | 20.0 | 97 | 4.7 | 800 |
| 30 ms, 10 ms, 8 Mbit/s | bridge | 165 (189) | 174 (197) | 20.0 | 80 | 6.5 | 960 |
| 50 ms, 10 ms, 3 Mbit/s | street | 189 (207) | 207 (244) | 15.0 | 97 | 1.8 | 640 |
| 50 ms, 10 ms, 3 Mbit/s | bridge | 198 (218) | 205 (236) | 20.0 | 77 | 2.6 | 640 |
| 80 ms, 20 ms, 1.5 Mbit/s | street | 254 (277) | 294 (350) | 10.0 | 141 | 0.6 | 480 |
| 80 ms, 20 ms, 1.5 Mbit/s | bridge | 245 (267) | 279 (349) | 10.0 | 138 | 0.4 | 480 |

CARLA adds its own time (the tick, the camera, the way from the server), which these numbers do not contain. The demo's
images are about as large as CARLA's: at the largest step 112 to 123 kB, against 60 to 114 kB for four CARLA pictures
of this project.

The page was used in Firefox 161 (headless, WebDriver) with 15 ms delay each way and 5 ms jitter: a wrong code, the
check, full screen, keys, lamp, a cut line (back after about 1 s), a line that went silent (noticed after 5.1 to 5.5 s),
reload and leaving, in the street and on the bridge; 25 images/s and 67 to 76 ms from input to picture by the page's own
figure. The station itself was tested with a stand-in for CARLA: walking, standing still without input, the response, the
next trial, the end.

## Limits

- **Not tried with a CARLA server**, nor over a real internet connection, nor with a real participant.
- **Not tried in Chrome, Edge or Safari**, nor with a real gamepad, nor listened to. The page uses only functions that these
  browsers document.
- Which tick a picture shows is known from the station's own order of work; for ships and drones one more tick is assumed
  because the host moves their camera.
- Motion JPEG needs more bandwidth than H.264, which is not included.
- No VR, steering wheels, gamepad rumble or touch screens. The role is given when the gateway starts, not in the session
  dashboard's lobby.
- On a ship the right shoulder button of a gamepad steps the telegraph and is also the response button; use the
  keyboard's B, or set `joystick` in the response.
- If the station's process or its machine fails in a trial, CARLA keeps the car's last control until the trial ends, as
  with a station in the lab.
- After five connection checks the page must be loaded again.
- How the experimenter knows that the person at the other end is the invited one, sits alone and has understood the
  instructions is a matter for the study's procedure.
