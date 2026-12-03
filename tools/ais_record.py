"""Records live AIS for an area from Open Waters AIS (openwaters.io/ais, no account or key needed), so that a place's
real ship traffic can be turned into statistics (ships per hour by direction and time of day, types, lengths, speeds,
lateral positions), as in AIS-based traffic simulation (Xiao, van Gelder & Ligteringen, Ocean Eng. 2015: a Rotterdam
port channel).

    python tools/ais_record.py --bbox 51.955 4.06 51.995 4.19 --out ais/hoek_van_holland --days 7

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
USER_AGENT = "coupled-carla-ais-record/1.0 (https://github.com/bazilinskyy/coupled-carla)"


def day_file(out, t):
    return Path(out) / (datetime.fromtimestamp(t, timezone.utc).strftime("%Y-%m-%d") + ".jsonl.gz")


class Recorder:
    def __init__(self, out, bbox, days, user_agent=USER_AGENT, log=print):
        self.out, self.bbox, self.user_agent, self.log = Path(out), list(bbox), user_agent, log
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
            await ws.send(json.dumps({"type": "subscribe", "bbox": [self.bbox], "snapshot": bool(first)}))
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
    ap.add_argument("--bbox", nargs=4, type=float, required=True, metavar=("MIN_LAT", "MIN_LON", "MAX_LAT", "MAX_LON"))
    ap.add_argument("--out", required=True)
    ap.add_argument("--days", type=float, default=7.0)
    ap.add_argument("--user-agent", default=USER_AGENT)
    a = ap.parse_args(argv)
    if not (a.bbox[0] < a.bbox[2] and a.bbox[1] < a.bbox[3]):
        ap.error("--bbox is MIN_LAT MIN_LON MAX_LAT MAX_LON")
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(SystemExit(0)))     # kill: flush, then exit
    asyncio.run(Recorder(a.out, a.bbox, a.days, a.user_agent,
                         log=lambda m: print(f"{datetime.now().isoformat(timespec='seconds')} {m}", flush=True)).run())


if __name__ == "__main__":
    main()
