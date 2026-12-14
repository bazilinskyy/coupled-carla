"""Records live AIS for an area from Open Waters AIS (openwaters.io/ais, no account or key needed), so that a place's
real ship traffic can be turned into statistics (ships per hour by direction and time of day, types, lengths, speeds,
lateral positions), as in AIS-based traffic simulation (Xiao, van Gelder & Ligteringen, Ocean Eng. 2015: a Rotterdam
port channel).

    python tools/ais_record.py --bbox 51.955 4.06 51.995 4.19 --out ais/hoek_van_holland --days 7
    python tools/ais_record.py --corridor rotterdam_port --out ais/rotterdam_port --days 7

Several boxes on one connection (--bbox again, or --corridor NAME of CORRIDORS): Open Waters' anonymous access caps
the boxes' area (100 km2 in all, its welcome frame's `limits.area`, 2026-12-04) and allows two connections, so the
whole port of Rotterdam (51.85-52.02 N, 3.95-4.50 E, about 715 km2) cannot be one box; CORRIDORS lays boxes along its
fairways instead (`rotterdam_port`: the Nieuwe Waterweg from Maassluis to the city and Waalhaven, and the
Calandkanaal and Beerkanaal into Europoort, 96 km2; the Maasmond itself is the Hoek van Holland box above, on the
other connection). Over the cap the recorder stops with the box areas rather than be refused.

Writes <out>/<YYYY-MM-DD>.jsonl.gz, one file per UTC day of reception, one event a line as Open Waters sends it
(`time`: when Open Waters received the message, UTC, ISO 8601 with nanoseconds; mmsi, msg_type, lat, lon, source,
license, attribution and the decoded message, whose `Timestamp` is the AIS second of the minute) plus `recv_utc`, this
recorder's own clock (UTC, ISO 8601, microseconds) when the line arrived. The lines are appended once a minute as a
closed gzip member, so the files can be read while recording and a crash loses at most that minute. <out>/status.json
once a minute: events and vessels today, reconnects, the first and the last event's time. Reconnects with a growing
pause when the stream drops; stops after --days. Needs `websockets` (pip install websockets).

Each event keeps its source's licence and attribution (Open Waters re-serves every feed under its own terms: the
aisstream.io feed, AISHub, volunteer receivers): a figure or video made from the data credits them. Open Waters asks
every client to name itself in the User-Agent (an app, its version and a URL); anonymous access is free for
non-commercial use within its limits (two connections, a capped box area).
"""
import argparse
import asyncio
import gzip
import json
import signal
import time
from datetime import datetime, timezone
from pathlib import Path

URL = "wss://ais.openwaters.io/v1/stream"
AREA_CAP_KM2 = 100.0     # Open Waters' anonymous limit on the subscribed boxes' area (welcome frame, 2026-12-04)
# boxes (min_lat, min_lon, max_lat, max_lon) along a port's fairways, each within one connection's AREA_CAP_KM2
CORRIDORS = {
    "rotterdam_port": [
        (51.895, 4.19, 51.93, 4.30),     # Nieuwe Waterweg: Maassluis to Vlaardingen
        (51.885, 4.30, 51.91, 4.50),     # Nieuwe Maas: Vlaardingen, Schiedam, Waalhaven, Rotterdam
        (51.94, 4.00, 51.965, 4.15),     # Calandkanaal and Beerkanaal: Europoort
    ],
    # the sea approach (Maasgeul / Eurogeul) and the Maasmond between the Noorderdam and the Maasvlakte, which the
    # port's corridor left out (2026-12-14): where the ships enter and leave the port
    "maasmond_approach": [
        (51.965, 3.95, 52.02, 4.12),
    ],
}


def box_km2(b):
    """The area of a box (min_lat, min_lon, max_lat, max_lon) in km2."""
    import math
    lat = math.radians(0.5 * (b[0] + b[2]))
    return (b[2] - b[0]) * 111.32 * (b[3] - b[1]) * 111.32 * math.cos(lat)
USER_AGENT = "coupled-carla-ais-record/1.0 (https://github.com/bazilinskyy/coupled-carla)"


def day_file(out, t):
    return Path(out) / (datetime.fromtimestamp(t, timezone.utc).strftime("%Y-%m-%d") + ".jsonl.gz")


class Recorder:
    def __init__(self, out, bbox, days, user_agent=USER_AGENT, log=print):
        # bbox: one box (min_lat, min_lon, max_lat, max_lon) or a list of them
        boxes = [list(bbox)] if bbox and not isinstance(bbox[0], (list, tuple)) else [list(b) for b in bbox]
        self.out, self.boxes, self.user_agent, self.log = Path(out), boxes, user_agent, log
        self.bbox = boxes[0] if len(boxes) == 1 else boxes
        self.out.mkdir(parents=True, exist_ok=True)
        self.end = time.time() + days * 86400.0
        self.buf, self.fh_path = {}, None    # path -> lines not yet written
        self.events = self.reconnects = 0
        self.day_events, self.day_vessels, self.first_event, self.last_event = 0, set(), None, None
        self.started = time.time()

    def write(self, ev):
        now = time.time()
        path = day_file(self.out, now)
        if path != self.fh_path:            # a new day (UTC): a new file
            self.fh_path = path
            self.day_events, self.day_vessels = 0, set()
        ev["recv_utc"] = datetime.fromtimestamp(now, timezone.utc).isoformat(timespec="microseconds")
        self.buf.setdefault(path, []).append(json.dumps(ev, separators=(",", ":")))
        self.events += 1
        self.day_events += 1
        if ev.get("mmsi"):
            self.day_vessels.add(ev["mmsi"])
        self.first_event = self.first_event or ev.get("time")
        self.last_event = ev.get("time")

    def flush(self):
        """Appends the lines received since the last flush as one closed gzip member per day file."""
        for path, lines in self.buf.items():
            if lines:
                with gzip.open(path, "at", encoding="utf-8") as fh:
                    fh.write("\n".join(lines) + "\n")
        self.buf = {}

    def status(self, state):
        self.flush()
        (self.out / "status.json").write_text(json.dumps({
            "state": state, "now": datetime.now(timezone.utc).isoformat(timespec="seconds"),
            "started": datetime.fromtimestamp(self.started, timezone.utc).isoformat(timespec="seconds"),
            "ends": datetime.fromtimestamp(self.end, timezone.utc).isoformat(timespec="seconds"),
            "bbox": self.bbox, "events": self.events, "events_today": self.day_events,
            "vessels_today": len(self.day_vessels), "reconnects": self.reconnects, "first_event": self.first_event,
            "last_event": self.last_event,
            "file": str(self.fh_path) if self.fh_path else None}, indent=1))

    async def session(self, first):
        import websockets
        async with websockets.connect(URL, additional_headers={"User-Agent": self.user_agent}, open_timeout=30,
                                      ping_interval=30, ping_timeout=60, max_size=2 ** 22) as ws:
            await ws.send(json.dumps({"type": "subscribe", "bbox": self.boxes, "snapshot": bool(first)}))
            last_status = 0.0
            while time.time() < self.end:
                try:
                    raw = await asyncio.wait_for(ws.recv(), timeout=60)
                except asyncio.TimeoutError:
                    raw = None
                if raw is not None:
                    ev = json.loads(raw)
                    if ev.get("type") == "event":
                        self.write(ev)
                    elif ev.get("type") == "error":
                        self.log(f"ais: error frame: {ev}")
                    elif ev.get("type") == "welcome":
                        self.log(f"ais: connected as {ev.get('role')}, limits {ev.get('limits')}")
                if time.time() - last_status >= 60.0:
                    self.status("recording")
                    last_status = time.time()

    async def run(self):
        try:
            await self._run()
        finally:                            # a stop (kill, Ctrl-C) keeps the lines of the last minute
            self.flush()

    async def _run(self):
        first, pause = True, 5.0
        while time.time() < self.end:
            t0 = time.time()
            try:
                await self.session(first)
            except Exception as exc:  # noqa: BLE001 - any drop: reconnect
                self.log(f"ais: stream dropped ({type(exc).__name__}: {exc}); again in {pause:.0f} s")
            first = False
            if time.time() >= self.end:
                break
            self.reconnects += 1
            self.status("reconnecting")
            if time.time() - t0 > 600:      # it had run a while: start the pause again
                pause = 5.0
            await asyncio.sleep(pause)
            pause = min(pause * 2.0, 600.0)
        self.status("done")
        self.log(f"ais: done, {self.events} events")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--bbox", nargs=4, type=float, action="append", metavar=("MIN_LAT", "MIN_LON", "MAX_LAT", "MAX_LON"),
                    help="a box; again for more boxes on the one connection")
    ap.add_argument("--corridor", choices=sorted(CORRIDORS), help="the boxes along a port's fairways (CORRIDORS)")
    ap.add_argument("--out", required=True)
    ap.add_argument("--days", type=float, default=7.0)
    ap.add_argument("--user-agent", default=USER_AGENT)
    a = ap.parse_args(argv)
    boxes = list(a.bbox or []) + [list(b) for b in CORRIDORS.get(a.corridor, [])]
    if not boxes:
        ap.error("give --bbox or --corridor")
    if not all(b[0] < b[2] and b[1] < b[3] for b in boxes):
        ap.error("--bbox is MIN_LAT MIN_LON MAX_LAT MAX_LON")
    area = sum(box_km2(b) for b in boxes)
    if area > AREA_CAP_KM2:
        ap.error(f"the boxes cover {area:.0f} km2 ({', '.join(f'{box_km2(b):.0f}' for b in boxes)}); Open Waters' "
                 f"anonymous cap is {AREA_CAP_KM2:.0f} km2 a connection")
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(SystemExit(0)))     # kill: flush, then exit
    asyncio.run(Recorder(a.out, boxes if len(boxes) > 1 else boxes[0], a.days, a.user_agent,
                         log=lambda m: print(f"{datetime.now().isoformat(timespec='seconds')} {m}", flush=True)).run())


if __name__ == "__main__":
    main()
