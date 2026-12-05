"""tools/ais_record.py without a connection: box areas, the port corridor within Open Waters' anonymous cap, the
boxes it subscribes to."""
import asyncio
import importlib.util
import json
import sys
import types
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("ais_record", ROOT / "tools" / "ais_record.py")
rec = importlib.util.module_from_spec(spec)
spec.loader.exec_module(rec)


def test_box_area_and_the_corridor_fits_one_anonymous_connection():
    assert rec.box_km2((51.955, 4.06, 51.995, 4.19)) == pytest.approx(39.7, abs=0.2)     # the Hoek van Holland box
    boxes = rec.CORRIDORS["rotterdam_port"]
    assert sum(rec.box_km2(b) for b in boxes) <= rec.AREA_CAP_KM2
    assert all(b[0] < b[2] and b[1] < b[3] for b in boxes)


def test_over_the_cap_stops_before_connecting(tmp_path):
    with pytest.raises(SystemExit):
        rec.main(["--bbox", "51.85", "3.95", "52.02", "4.50", "--out", str(tmp_path)])
    with pytest.raises(SystemExit):
        rec.main(["--out", str(tmp_path)])                    # no box at all


def test_one_box_or_several_are_subscribed_as_a_list(tmp_path, monkeypatch):
    sent = []

    class WS:
        async def __aenter__(self):
            return self

        async def __aexit__(self, *a):
            return False

        async def send(self, msg):
            sent.append(json.loads(msg))

        async def recv(self):
            raise asyncio.TimeoutError

    monkeypatch.setitem(sys.modules, "websockets", types.SimpleNamespace(connect=lambda *a, **k: WS()))
    for bbox, want in (((51.9, 4.1, 52.0, 4.2), [[51.9, 4.1, 52.0, 4.2]]),
                       (rec.CORRIDORS["rotterdam_port"], [list(b) for b in rec.CORRIDORS["rotterdam_port"]])):
        r = rec.Recorder(tmp_path, bbox, days=0.0, log=lambda m: None)
        asyncio.run(r.session(True))
        assert sent[-1]["bbox"] == want and sent[-1]["snapshot"] is True
